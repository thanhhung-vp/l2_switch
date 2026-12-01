# Phase 3 — AXI4-Stream Interface

Tài liệu này mô tả giao diện AXI4-Stream (AXIS) dùng trong toàn bộ data plane của switch, các module của Phase 3 và kết quả kiểm thử. Toàn bộ RTL và testbench viết bằng Verilog-2001 (thêm `$clog2` của Verilog-2005).

Module trong phase này:

| File | Module | Vai trò |
|---|---|---|
| `rtl/common/axis_skid_buffer.v` | `axis_skid_buffer` | Register slice 2 entry: không mất dữ liệu khi `TREADY=0`, cắt đường timing |
| `rtl/common/sync_fifo.v` | `sync_fifo` | FIFO đồng bộ valid/ready, LUTRAM (dùng cho descriptor ở các phase sau) |
| `rtl/common/async_fifo.v` | `async_fifo` | FIFO 2 clock domain, con trỏ Gray |
| `rtl/port/ethernet_rx.v` | `ethernet_rx` | Adapter TEMAC RX → AXIS 8-bit, CDC, chính sách tràn |
| `rtl/port/axis_rx.v` | `axis_rx` | AXIS 8-bit → 32-bit, tạo `TKEEP`, đếm độ dài, phát hiện runt/oversize |
| `rtl/port/axis_tx.v` | `axis_tx` | AXIS 32-bit → 8-bit theo `TKEEP` |
| `rtl/port/ethernet_tx.v` | `ethernet_tx` | Adapter AXIS 8-bit → TEMAC TX, bảo vệ underrun |

---

## 1. Các tín hiệu AXI4-Stream

| Tín hiệu | Hướng | Chức năng | Quy ước trong dự án |
|---|---|---|---|
| `TDATA` | Master → Slave | Dữ liệu của một beat | 8 bit ở giao diện TEMAC, 32 bit bên trong switch. Byte đến sớm nhất trên dây nằm ở lane 0 (`TDATA[7:0]`) |
| `TVALID` | Master → Slave | Master đang có một beat hợp lệ | Không được chờ `TREADY` rồi mới bật `TVALID`. Đã bật thì phải giữ nguyên beat cho đến khi handshake |
| `TREADY` | Slave → Master | Slave nhận được beat | Slave được phép chờ `TVALID` rồi mới bật `TREADY` |
| `TLAST` | Master → Slave | Beat cuối của gói (frame) | Ranh giới frame duy nhất — không có tín hiệu "start of frame" riêng: beat đầu tiên sau `TLAST` là đầu frame mới |
| `TKEEP` | Master → Slave | Byte nào trong beat là hợp lệ | Chỉ beat `TLAST` được khác `1111`; luôn liên tục từ LSB (`0001`, `0011`, `0111`, `1111`); lane không hợp lệ có `TDATA = 0` |
| `TUSER` | Master → Slave | Thông tin phụ (sideband) | Chỉ có nghĩa ở beat `TLAST`, các beat khác bằng 0. Ý nghĩa theo từng liên kết, xem §5 |

**Handshake.** Một beat được truyền tại cạnh lên của clock khi và chỉ khi `TVALID && TREADY` (cả hai là 1 ngay trước cạnh đó).

```
cycle        0     1     2     3     4     5     6
TVALID     __/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\_____
TDATA      --< D0  >< D1              >< D2  >-----
TREADY     ‾‾‾‾‾‾‾‾‾‾‾‾‾\_____________/‾‾‾‾‾‾‾‾‾‾‾‾
transfer          D0                 D1    D2
                        <- D1 bị giữ ->   (backpressure: master giữ nguyên D1)
```

Hai lỗi giao thức hay gặp nhất, và `tb/common/axis_checker.v` bắt cả hai trên mọi liên kết được kiểm thử:
1. Hạ `TVALID` trước khi handshake (tức là "rút lại" dữ liệu).
2. Đổi `TDATA/TKEEP/TLAST/TUSER` trong lúc `TVALID=1, TREADY=0`.

---

## 2. Backpressure và không mất dữ liệu khi `TREADY = 0`

### 2.1 Vì sao cần skid buffer

Cách nối đơn giản nhất là cho `s_tready = m_tready` đi thẳng qua (tổ hợp). Cách này không làm mất dữ liệu, nhưng `TREADY` sẽ đi xuyên qua nhiều module thành một đường tổ hợp dài, gây vi phạm timing ở 125 MHz khi pipeline dài ra.

Nếu chỉ thêm **một** thanh ghi cho `TREADY` thì lại mất dữ liệu: khi downstream hạ `TREADY` ở chu kỳ *n*, upstream chỉ thấy điều đó ở chu kỳ *n+1*, nhưng ở cạnh *n* nó đã đẩy thêm một beat (vì `s_tready` đã đăng ký là 1). Beat "đang bay" này cần một chỗ chứa — đó chính là thanh ghi **skid**.

### 2.2 `axis_skid_buffer`

```
            s_axis_*                                  m_axis_*
 upstream ──────────┬──────────────►[ OUT REG ]──────────► downstream
                    │                    ▲
                    └──►[ SKID REG ]─────┘ (ưu tiên xả skid trước)
 s_axis_tready = ~skid_valid      (output của flip-flop)
```

| Trạng thái | Điều kiện | Hành động |
|---|---|---|
| Out rảnh hoặc đang được nhận (`~m_tvalid \| m_tready`) | skid rỗng | Out ← input (nếu `s_tvalid`) |
| như trên | skid đầy | Out ← skid, skid rỗng |
| Out đang kẹt (`m_tvalid & ~m_tready`) | skid rỗng, `s_tvalid` | Skid ← input, `s_tready` → 0 ở chu kỳ sau |
| Out kẹt | skid đầy | Không nhận (`s_tready = 0`) |

Ví dụ một chu kỳ "bắt" beat đang bay:

| cycle | s_tvalid/s_tdata | s_tready | OUT (m_tdata) | m_tready | SKID | Sự kiện tại cạnh cuối chu kỳ |
|---|---|---|---|---|---|---|
| 0 | 1 / A | 1 | – | 1 | – | A → OUT |
| 1 | 1 / B | 1 | A | **0** | – | OUT kẹt; B → SKID |
| 2 | 1 / C | **0** | A | 1 | B | A đi; OUT ← B (từ skid) |
| 3 | 1 / C | 1 | B | 1 | – | B đi; C → OUT |

Tính chất (đã kiểm thử): mọi output đều là flip-flop, throughput 1 beat/chu kỳ khi không có backpressure (1000 beat trong đúng 1000 chu kỳ), không mất hay lặp beat với mọi kiểu `TVALID/TREADY`.

### 2.3 Backpressure end-to-end

| Đoạn | Có backpressure? | Xử lý |
|---|---|---|
| TEMAC RX → `ethernet_rx` | **Không** (TEMAC RX không có `tready`) | Async FIFO 64 entry; tràn thì bỏ frame (§4.1) |
| `ethernet_rx` → `axis_rx` → ingress FIFO | Có (`TREADY`) | Skid buffer; ingress `frame_buffer` (Phase 8) sẽ bỏ cả frame khi đầy, không giữ `TREADY=0` lâu |
| Egress FIFO → `axis_tx` → `ethernet_tx` → TEMAC TX | Có (TEMAC `tready`) | Truyền ngược về egress FIFO; `egress_scheduler` không cấp grant khi egress hết chỗ |

Ethernet trên dây không có cơ chế dừng bên gửi (trừ PAUSE 802.3x, không dùng ở đây). Vì vậy backpressure trong switch cuối cùng phải dừng lại ở một bộ đệm, và khi bộ đệm đó đầy thì **bỏ nguyên cả frame**. Đây là hành vi chuẩn của switch thương mại.

---

## 3. `TKEEP`, `TLAST` và frame không chia hết cho 4 byte

Thứ tự byte trong beat 32-bit: byte *k* của frame nằm ở beat `k / 4`, lane `k % 4`.

```
           TDATA[31:24] TDATA[23:16] TDATA[15:8] TDATA[7:0]   TKEEP  TLAST
beat 0       DA[3]        DA[2]        DA[1]       DA[0]       1111    0
beat 1       SA[1]        SA[0]        DA[5]       DA[4]       1111    0
beat 2       SA[5]        SA[4]        SA[3]       SA[2]       1111    0
beat 3       payload[1]   payload[0]   EType lo    EType hi    1111    0
...
```

Ví dụ:

| Độ dài frame | Số beat | Beat cuối chứa | `TKEEP` beat cuối |
|---|---|---|---|
| 60 B (tối thiểu, không FCS) | 15 | 4 byte | `1111` |
| 61 B | 16 | 1 byte (byte 60 ở lane 0) | `0001` |
| 62 B | 16 | 2 byte | `0011` |
| 63 B | 16 | 3 byte | `0111` |
| 1514 B | 379 | 2 byte | `0011` |
| 1518 B (có 802.1Q) | 380 | 2 byte | `0011` |

- `axis_rx` (pack): ghép byte vào lane `idx`; khi đủ 4 byte **hoặc** gặp `TLAST` thì phát beat với `TKEEP = nbytes_to_keep(idx+1)`, các lane còn lại bằng 0.
- `axis_tx` (unpack): xuất lần lượt `keep_to_nbytes(TKEEP)` byte của beat. `TLAST` 8-bit chỉ bật ở byte cuối của beat `TLAST`. Khi byte cuối của beat đang được nhận, beat kế tiếp được nạp **trong cùng chu kỳ**, nên luồng byte liên tục, không có bubble (đã kiểm thử: 0 bubble).
- Trong bộ nhớ frame buffer (Phase 8), `TKEEP` sẽ được nén thành 2 bit `nbytes-1` cộng 1 bit `TLAST`, để mỗi word 36 bit vừa đúng một BRAM36 cấu hình 1K×36.

---

## 4. Luồng dữ liệu RX và TX

### 4.1 Ethernet RX → Switch Core

```
 rx_clk domain (PHY)              │ core clk 125 MHz
                                  │
 TEMAC ──rx_axis_mac (8b)──► ethernet_rx ──AXIS 8b──► axis_rx ──AXIS 32b──► ingress frame_buffer (P8)
       tdata,tvalid,tlast,tuser   │ async FIFO 64    tready     pack, TKEEP   │   + ethernet_parser (P4)
       (không tready)             │ Gray, 2FF sync              len, err      └──► hdr_desc → switch_core
```

1. **TEMAC** đã bỏ preamble/SFD, kiểm FCS rồi bỏ FCS. Frame lỗi được báo bằng `tuser=1` ở `tlast`.
2. **`ethernet_rx`** ghi `{tuser, tlast, tdata}` vào async FIFO để chuyển sang core clock. Vì không thể backpressure TEMAC, chính sách tràn là **không bao giờ giao ra một frame "tốt" mà bị cắt**:
   - (a) Đầu frame mà FIFO không còn chỗ → bỏ cả frame, không ghi byte nào.
   - (b) Giữa frame mà FIFO hết chỗ → ghi một beat kết thúc `{tlast=1, tuser=1}` vào slot dự trữ (luôn để trống sẵn 1 slot), rồi bỏ phần còn lại của frame.
   - Mỗi frame bị bỏ hoặc cắt tạo đúng 1 xung `rx_overflow`.
   - Ở tải bình thường FIFO chỉ cần hấp thụ chênh lệch tần số giữa clock PHY và clock core (±100 ppm, testbench thử tới 1,25 %).
3. **`axis_rx`** đóng gói 8→32 bit, đếm độ dài, đặt `err` nếu: lỗi MAC, runt (< 60 B) hoặc oversize (> 1518 B). `TUSER = {len[10:0], err}` ở beat `TLAST`. Độ dài này về sau dùng cho descriptor và cho việc kiểm tra chỗ trống ở egress.
4. *(Phase 4, 8)* Ingress `frame_buffer` lưu frame và commit/rollback tại `TLAST` theo `err`. `ethernet_parser` đọc song song luồng 32-bit để tạo `hdr_desc` gửi tới Switch Core.

### 4.2 Switch Core → Ethernet TX

```
 core clk 125 MHz (= TEMAC tx_mac_aclk)
 egress frame_buffer (P8) ──AXIS 32b──► axis_tx ──AXIS 8b──► ethernet_tx ──tx_axis_mac (8b)──► TEMAC
   chỉ bắt đầu khi có trọn frame         skid in    unpack    underrun guard  tready ◄── backpressure
```

1. *(Phase 8)* Egress `frame_buffer` chỉ bắt đầu đẩy một frame khi đã có trọn frame trong bộ đệm (store-and-forward).
2. **`axis_tx`** tách 32→8 bit theo `TKEEP`, không có bubble.
3. **`ethernet_tx`** chuyển thẳng (pass-through) tới TEMAC. TEMAC TX yêu cầu `tvalid` liên tục từ byte đầu đến `tlast`: nếu upstream để trống giữa frame (underrun), `ethernet_tx` chủ động kết thúc frame bằng `{tlast=1, tuser=1}` (TEMAC sẽ phát frame kèm mã lỗi để bên nhận hủy), đếm `stat_tx_underrun`, rồi bỏ phần còn lại của frame upstream. Trong switch hoàn chỉnh điều này không xảy ra nhờ bước 1; đây là lớp bảo vệ cuối cùng.
4. **TEMAC** thêm preamble/SFD, FCS, IFG và phát ra PHY.

---

## 5. Bảng giao diện theo từng liên kết

| Liên kết | Độ rộng | Clock | `TREADY` | `TKEEP` | `TUSER` (ở `TLAST`) |
|---|---|---|---|---|---|
| TEMAC RX → `ethernet_rx` | 8 | `rx_clk` | không có | – | `[0]` frame lỗi (FCS…) |
| `ethernet_rx` → `axis_rx` | 8 | `clk` | có | – | `[0]` err (FCS lỗi hoặc bị cắt do tràn) |
| `axis_rx` → ingress FIFO / parser | 32 | `clk` | có | 4 bit | `[0]` err, `[11:1]` độ dài frame |
| egress FIFO → `axis_tx` | 32 | `clk` | có | 4 bit | `[0]` abort |
| `axis_tx` → `ethernet_tx` | 8 | `clk` | có | – | `[0]` abort |
| `ethernet_tx` → TEMAC TX | 8 | `clk` | có | – | `[0]` underrun/abort |

So với Phase 1–2: `TUSER` của `axis_rx` được mở rộng thêm trường độ dài frame. Phía sau đã cần độ dài ngay tại `TLAST`, nên không phải đếm lại ở parser hay ở frame buffer.

---

## 6. Cổng (port) của từng module

**`axis_skid_buffer #(DATA_W, KEEP_W, USER_W)`**: `s_axis_*` (tdata, tkeep, tlast, tuser, tvalid, tready), `m_axis_*` tương ứng.

**`sync_fifo #(WIDTH, AW)`** (DEPTH = 2^AW): `s_data/s_valid/s_ready`, `m_data/m_valid/m_ready` (first-word fall-through), `level`.

**`async_fifo #(WIDTH, AW)`**: phía ghi `wr_clk, wr_rst_n, wr_data, wr_en, wr_full, wr_level`; phía đọc `rd_clk, rd_rst_n, rd_data, rd_valid, rd_ready`.

**`ethernet_rx #(FIFO_AW=6)`**
| Port | Domain | Mô tả |
|---|---|---|
| `rx_axis_mac_tdata[7:0], _tvalid, _tlast, _tuser` | rx_clk | Từ TEMAC |
| `rx_overflow` | rx_clk | Xung: 1 frame bị bỏ/cắt |
| `m_axis_tdata[7:0], _tvalid, _tready, _tlast, _tuser` | clk | AXIS 8-bit ra core |

**`axis_rx`**: `s_axis_*` 8-bit (tdata, tvalid, tready, tlast, tuser), `m_axis_*` 32-bit (tdata, tkeep, tvalid, tready, tlast, `tuser[11:0]`), các xung thống kê `stat_frame, stat_err_mac, stat_runt, stat_oversize`.

**`axis_tx #(USER_W=1)`**: `s_axis_*` 32-bit, `m_axis_*` 8-bit.

**`ethernet_tx`**: `s_axis_*` 8-bit; `tx_axis_mac_tdata[7:0], _tvalid, _tready, _tlast, _tuser` tới TEMAC; xung `stat_tx_frame, stat_tx_underrun`.

Các module dùng tham số chung (`axis_rx`, `axis_tx`) `` `include "l2_switch_params.vh" `` trong thân module và khai báo port theo kiểu non-ANSI, vì danh sách port ANSI đứng trước file include nên không dùng được các `localparam` trong đó.

Reset: `rst_n` đồng bộ, tích cực mức thấp. `ethernet_rx` có reset riêng cho từng domain; cả hai phải được assert cùng lúc.

---

## 7. Kiểm thử

### 7.1 Hạ tầng
- `tb/common/tb_utils.vh` (`` `include `` trong testbench): `urand`, `rand_len` (ưu tiên giá trị biên), `frame_byte(id, i)`, `report`.
  - **Nội dung frame tất định:** byte thứ *i* của frame mang mã số *id* là `frame_byte(id, i)`: DA cố định, SA = `02:AA:<id>`, EtherType 0x0800, payload giả ngẫu nhiên theo `(id, i)`. Phía gửi và phía kiểm tra gọi cùng một hàm, nên testbench không cần lưu frame (Verilog không có queue/struct). Phía nhận đọc lại *id* từ SA để nhận diện frame kể cả khi có frame bị bỏ.
- `tb/common/axis_checker.v`: kiểm tra giao thức AXIS, gắn vào các liên kết input/output của DUT.
- **Quy ước timing của testbench:** stimulus chỉ đổi ở cạnh xuống (gán blocking), DUT và monitor lấy mẫu ở cạnh lên, source đọc `TREADY` 1 ns sau cạnh xuống. Quy ước này loại bỏ race giữa testbench và DUT trên mọi simulator (đã gặp race thật khi testbench gán NBA ngay tại cạnh lên). Phép đo thời gian dùng `$time` thay vì một bộ đếm `always` khác, vì thứ tự giữa các khối `always` cùng cạnh clock không được chuẩn quy định.

### 7.2 Kết quả (Icarus Verilog 12 và Verilator 5.020, cả 7 testbench PASS trên cả hai)

| Testbench | Nội dung | Kết quả |
|---|---|---|
| `tb_axis_skid_buffer` | Throughput 1000 beat/1000 chu kỳ; `TVALID` gap 30 % / `TREADY` stall 30–85 % / toggle; 12 000 beat | PASS |
| `tb_sync_fifo` | So với mô hình tham chiếu (mảng vòng); ép đầy/rỗng; push+pop cùng chu kỳ | PASS (~4800 push/pop) |
| `tb_async_fifo` | Ghi nhanh/đọc chậm và ngược lại, clock 8.0/8.6/12.2 ns, stall đọc 90 % | PASS (~6300 word) |
| `tb_axis_rx` | Độ dài biên 1…5, 13–15, 58–65, 127–129, 1513–1520, 1600; 300 frame ngẫu nhiên; gap/stall; lỗi MAC | PASS (420 frame; runt 84, oversize 6, lỗi MAC khớp kỳ vọng) |
| `tb_axis_tx` | Độ dài 1…64 (mọi phần dư khi chia cho 4); kiểm tra 0 bubble; 300 frame ngẫu nhiên với abort; stall 90 % | PASS (434 frame, 0 bubble) |
| `tb_ethernet_rx` | CDC rx/core lệch tần số ±1,25 %; lỗi FCS; tràn do cắt giữa frame và do bỏ cả frame; phục hồi sau tràn | PASS (bất biến: frame lỗi = tiền tố; số frame mất = số xung overflow) |
| `tb_ethernet_tx` | TEMAC `tready` ngẫu nhiên; abort; underrun khi TEMAC ready và khi stall 50 % | PASS (280 frame, 30 underrun đúng kỳ vọng) |

### 7.3 Mutation test — testbench có thật sự bắt được lỗi?

Cố ý cài từng lỗi vào RTL rồi chạy lại testbench tương ứng. Cả 8 lỗi đều bị phát hiện:

| Lỗi cài vào | Testbench phát hiện |
|---|---|
| Skid buffer không bắt beat đang bay | `tb_axis_skid_buffer`: mất beat |
| `axis_rx` sinh `TKEEP` lệch 1 | `tb_axis_rx`: nội dung frame sai |
| `axis_rx` không phát hiện runt | `tb_axis_rx`: cờ err sai |
| `axis_tx` nhận beat mới trước khi xuất hết byte | `tb_axis_tx`: frame sai |
| `ethernet_rx` không dự trữ slot cho beat kết thúc | `tb_ethernet_rx`: frame "tốt" bị hỏng |
| `ethernet_tx` không xử lý underrun | `tb_ethernet_tx`: `TVALID` về 0 giữa frame phía TEMAC |
| `sync_fifo` nhận ghi khi đầy | `tb_sync_fifo`: `s_ready` sai so với mô hình |
| `async_fifo` không báo full | `tb_async_fifo`: `wr_full` sai |

### 7.4 Cách chạy

```bash
scripts/sim.sh tb_axis_rx xsim          # Vivado xsim (xvlog/xelab/xsim trong PATH)
scripts/sim.sh tb_axis_rx iverilog      # Icarus Verilog (-g2005)
scripts/sim.sh tb_axis_rx verilator     # Verilator >= 5.0 (--timing)
scripts/run_all.sh xsim                 # toàn bộ regression
```

Danh sách file RTL nằm ở `scripts/rtl_files.f`, file testbench dùng chung ở `scripts/tb_files.f`. Include path: `rtl/` và `tb/common/`. Khi tạo project Vivado GUI, thêm `rtl/l2_switch_params.vh` vào project (Vivado tự nhận diện là Verilog Header). Kết quả mô phỏng được ghi vào `build/<simulator>/<tb>/`.
