# Phase 5 — MAC Address Table, MAC Learning và Aging

| File | Module | Vai trò |
|---|---|---|
| `rtl/core/mac_table.v` | `mac_table` | Bộ nhớ BRAM true-dual-port chứa bảng MAC (FDB) |
| `rtl/core/mac_learning.v` | `mac_learning` | Học SA, station move, aging, cấu hình, xóa bảng khi khởi động |
| `tb/tb_mac_table.v` | — | Kiểm thử BRAM 2 port |
| `tb/tb_mac_learning.v` | — | Kiểm thử learning/aging/cấu hình + bất biến |

---

## 1. MAC Address Table (FDB) khác ARP Table

| | **MAC Address Table / FDB** (dự án này) | **ARP Table** (không có trong switch L2) |
|---|---|---|
| Ánh xạ | MAC → **cổng** của switch | IPv4 → MAC |
| Tầng | L2 | L3 ↔ L2 (thuộc host/router) |
| Nguồn học | **SA** của mọi frame tốt đi vào switch | Trường SHA/SPA trong gói ARP |
| Dùng để | Quyết định forward unicast hay flood | Điền DA khi host gửi gói IP |
| Hết hạn | Aging (mặc định 300 s, IEEE 802.1D) | Timeout của hệ điều hành host |

Switch L2 không biết địa chỉ IP. Nó chỉ cần biết "MAC này đang ở sau cổng nào".

---

## 2. Tổ chức bảng

### 2.1 Hash 2-way set-associative

```
             mac_hash(MAC) = XOR-fold 48 → 9 bit
  MAC ──────────────────────────────► set index (0..511)
                                          │
                     ┌────────────────────┴───────────────────┐
  set i:             │   way 0 (56 bit)   │   way 1 (56 bit)  │   = 1 word BRAM 112 bit
                     └────────────────────┴───────────────────┘
```

- **512 set × 2 way = 1024 entry.** Một lần đọc BRAM lấy được cả 2 way, rồi so khớp MAC song song.
- **Vì sao không dùng CAM?** CAM 1024 × 48 bit trên FPGA tốn hàng chục nghìn LUT. Hash cộng BRAM chỉ tốn 2 BRAM36 và vài trăm LUT.
- **Vì sao 2-way?** Với 1-way (direct-mapped), hai MAC cùng hash sẽ đá nhau liên tục. 2-way giảm mạnh xung đột mà vẫn chỉ cần một lần đọc.
- **Hash XOR-fold:** bit *i* của MAC góp vào bit `i mod 9` của index. Rẻ (cây XOR 6 đầu vào cho mỗi bit, 2 tầng LUT) và trộn được cả phần OUI lẫn phần NIC của MAC.

### 2.2 Bố trí entry (56 bit, `l2_switch_params.vh`)

| Bit | Trường | Ý nghĩa |
|---|---|---|
| [55] | `valid` | Entry có hiệu lực |
| [54] | `static` | Entry cấu hình tay: không bị learn ghi đè, không bị aging |
| [53:52] | `age` | 0..3, tăng mỗi lượt aging, về 0 khi học lại |
| [51:4] | `mac` | Địa chỉ MAC |
| [3:0] | `port_mask` | Cổng đích. Entry động: one-hot. Entry static multicast: nhiều bit. Mask = 0: lọc bỏ frame |

Dùng `port_mask` (thay vì số hiệu cổng) để unicast và multicast tĩnh có chung một định dạng, giúp Phase 6 chỉ cần `dest_mask = port_mask & ~src`.

### 2.3 BRAM true-dual-port (`mac_table`)

| Port | Chế độ | Người dùng |
|---|---|---|
| A | Chỉ đọc, trễ 1 chu kỳ | `mac_lookup` (Phase 6): tra DA |
| B | Đọc/ghi, **READ_FIRST** | `mac_learning`: learn / aging / cấu hình |

- Lookup và learn chạy song song mà không tranh nhau port.
- **Va chạm** (A đọc cùng set mà B đang ghi, trong cùng chu kỳ): hai port dùng chung clock và port ghi ở chế độ READ_FIRST, nên A đọc ra dữ liệu cũ. Đã kiểm thử 630 lần va chạm. Hậu quả xấu nhất là một frame bị flood thay vì unicast, vô hại.
- **Tài nguyên dự kiến:** 512 × 112 bit được suy ra thành 2 × RAMB36 (cấu hình 512 × 72). Sẽ xác nhận ở Phase 11.
- BRAM không có reset, nên `mac_learning` ghi 0 cả 512 set sau mỗi lần reset.

---

## 3. `mac_learning` — một FSM sở hữu port B

### 3.1 Vì sao một FSM duy nhất?

Learn, aging và cấu hình đều phải đọc set → sửa → ghi lại. Nếu hai khối cùng ghi port B, chúng có thể đọc cùng một set rồi ghi đè lên nhau, làm mất thay đổi của bên kia. Gom mọi thao tác vào một FSM khiến mỗi lần read-modify-write là **nguyên tử**. Đây cũng là lý do aging nằm trong `mac_learning` thay vì tách thành module riêng.

### 3.2 Chu trình read-modify-write 3 chu kỳ

```
            ┌──────────┐  chọn yêu cầu, phát lệnh đọc set
   reset ──►│  S_INIT  │──(512 chu kỳ ghi 0)──┐
            └──────────┘                      ▼
                                       ┌──────────┐
             ┌────────────────────────►│  S_IDLE  │  ưu tiên: cfg > learn ⇄ aging (xen kẽ)
             │                         └────┬─────┘
             │                              │ b_en=1, b_addr=hash(MAC) hoặc scan_idx
             │                         ┌────▼─────┐
             │                         │  S_CMP   │  b_dout hợp lệ: chốt set, so MAC 2 way
             │                         └────┬─────┘  (có thanh ghi → đường timing ngắn)
             │                         ┌────▼─────┐
             └─────────────────────────│  S_WR    │  tính set mới, ghi; xuất kết quả
                                       └──────────┘
```

- Thao tác kế tiếp chỉ đọc **sau** khi lần ghi trước đã hoàn tất, nên không có RAW hazard, kể cả khi hai frame liên tiếp có cùng SA.
- Thông lượng là 1 thao tác / 3 chu kỳ. Nhu cầu tệ nhất là 4 frame 64 B trong 84 chu kỳ, tức 1 learn / 21 chu kỳ, nên dư khoảng 7 lần.
- **Learn và aging xen kẽ** (`scan_turn`) để một luồng learn liên tục không làm aging bị "đói".

### 3.3 Bảng quyết định learn

| Tình huống | Kết quả (`res_code`) | Hành động |
|---|---|---|
| SA multicast (I/G = 1) hoặc SA = 0 | `LRN_SKIP` | Không truy cập bảng (SA không hợp lệ) |
| SA có trong bảng, entry static | `LRN_STATIC` | Giữ nguyên: cấu hình tay luôn thắng |
| SA có, cùng cổng | `LRN_REFRESH` | `age = 0` |
| SA có, **khác cổng** | `LRN_MOVE` | **Station move**: cập nhật `port_mask`, `age = 0` |
| SA chưa có, set còn way trống | `LRN_NEW` | Ghi vào way trống đầu tiên |
| SA chưa có, set đầy | `LRN_EVICT` | Thay entry **động** có `age` lớn nhất (hòa thì way 0) |
| SA chưa có, cả 2 way static | `LRN_FULL` | Không học. Frame tới MAC này sẽ được flood, nên chức năng vẫn đúng |

Station move xảy ra khi máy tính được cắm sang cổng khác, hoặc khi VM được migrate. Switch phải cập nhật ngay, nếu không thì frame sẽ bị gửi về cổng cũ ("black hole").

### 3.4 Aging

```
 learn ─► age=0 ──tick──► 1 ──tick──► 2 ──tick──► 3 ──tick──► xóa
               ▲                                     │
               └──────── học lại (refresh) ──────────┘
```

- Bộ chia tần 2 tầng: `CLK_PER_MS` (tham số, 125 000 ở 125 MHz) tạo tick 1 ms; `cfg_age_ms` (cấu hình lúc chạy) tạo `age_tick`. `cfg_age_ms = 0` thì tắt aging.
- Mỗi `age_tick` khởi động **một lượt quét** 512 set, mỗi set 3 chu kỳ (khoảng 1536 chu kỳ ≈ 12 µs). Entry động: `age == 3` thì xóa, ngược lại `age + 1`. Entry static không bị đụng tới.
- Entry không được làm mới sẽ bị xóa ở tick thứ 4, tức sau khoảng thời gian trong đoạn **[3T, 4T]** với T = `cfg_age_ms`.
- **Cấu hình khuyến nghị:** T = A/3, với A là aging time mong muốn. Entry sống trong khoảng [A, 4A/3] và không bao giờ bị xóa trước A. Ví dụ A = 300 s (mặc định 802.1D) thì `cfg_age_ms = 100000`.
- Nếu có tick mới trong lúc đang quét (chỉ xảy ra khi T rất nhỏ), lượt quét đó được ghi nhận và chạy ngay sau lượt hiện tại.

### 3.5 Cấu hình (management)

| `cfg_op` | Lệnh | `cfg_ok` |
|---|---|---|
| `CFG_ADD_STATIC` (0) | Thêm/ghi đè entry static `{cfg_mac, cfg_mask}`. Có thể thay entry động nếu set đầy | 0 nếu set đã có 2 static khác |
| `CFG_DELETE` (1) | Xóa entry theo MAC (static hoặc động) | 0 nếu không tìm thấy |
| `CFG_FLUSH_DYN` (2) | Xóa mọi entry động (quét cả bảng) | 1 |
| `CFG_FLUSH_ALL` (3) | Xóa toàn bộ bảng (ghi 0 liên tiếp, 512 chu kỳ) | 1 |

Handshake: `cfg_valid/cfg_ready`, kết thúc bằng xung `cfg_done`. Mỗi lúc chỉ có một lệnh, phải chờ `cfg_done` rồi mới gửi lệnh tiếp. Một số ứng dụng của entry static:
- Multicast tĩnh, ví dụ `01:00:5E:00:00:FB` (mDNS) với mask `0101`.
- Gắn cố định một MAC vào một cổng (port security).
- Mask = 0 để chặn mọi frame tới một MAC.

### 3.6 Giao diện `mac_learning`

| Nhóm | Port | Ghi chú |
|---|---|---|
| Learn | `learn_valid`, `learn_ready`, `learn_mac[47:0]`, `learn_port[1:0]` | 1 yêu cầu / frame tốt (Phase 7) |
| Kết quả | `res_valid`, `res_code[2:0]` | `LRN_*` trong `l2_switch_params.vh` |
| Cấu hình | `cfg_valid`, `cfg_ready`, `cfg_op[1:0]`, `cfg_mac`, `cfg_mask[3:0]`, `cfg_done`, `cfg_ok`, `cfg_age_ms[31:0]` | |
| Trạng thái | `init_done`, `num_entries[10:0]`, `scan_busy`, `stat_aged[1:0]` | `num_entries` = số entry valid |
| BRAM | `b_en`, `b_we`, `b_addr[8:0]`, `b_din[111:0]`, `b_dout[111:0]` | Nối port B của `mac_table` |
| Tham số | `CLK_PER_MS` | 125 000 cho 125 MHz |

---

## 4. Kiểm thử

### 4.1 `tb_mac_table`
30 000 chu kỳ đọc/ghi ngẫu nhiên trên cả hai port, so với mảng mô hình. Một nửa thời gian dồn địa chỉ vào 4 set để tạo va chạm (khoảng 630 lần A đọc / B ghi cùng địa chỉ). Kiểm tra: port A trễ 1 chu kỳ, port B READ_FIRST, `dout` giữ nguyên khi `en = 0`.

### 4.2 `tb_mac_learning`
Testbench đọc bảng qua **port A** (đóng vai lookup). MAC cùng hash được tạo bằng cách lật cặp bit *b* và *b + 9* (hai bit này cùng góp vào một bit của XOR-fold nên triệt tiêu nhau).

| # | Kịch bản | Kiểm tra |
|---|---|---|
| 1 | Nạp rác (valid = 1) vào BRAM trước reset | Sau init: 0 entry, `num_entries = 0` |
| 2 | Learn mới, learn lại | NEW → mask `0010`; REFRESH |
| 3 | Học lại ở cổng khác | MOVE, mask `1000`, số entry không đổi |
| 4 | SA multicast/broadcast/0 | SKIP, bảng không đổi |
| 5 | 3 MAC cùng set, 1 lượt aging, refresh 1 MAC | EVICT đúng entry cũ nhất; hòa thì way 0 |
| 6 | Set 2 static; set 1 static + 1 động | FULL; STATIC không bị ghi đè; ADD thứ 3 thất bại; EVICT thay entry **động** |
| 7 | Aging từng lượt | Còn sau 3 lượt, mất ở lượt 4; refresh kéo dài; static (kể cả chung set với entry động) không bao giờ mất |
| 8 | Cấu hình | ADD multicast mask `0101`, DELETE (ok = 1, rồi ok = 0), FLUSH_DYN giữ static, FLUSH_ALL |
| 9 | Stress: 3000 learn trên 400 MAC × 4 cổng (¼ số MAC cùng hash với MAC khác), aging chạy song song; sau 1000 lần chỉ học lại nửa pool | Xem bất biến bên dưới |

**Bất biến cuối bài stress** (kiểm tra toàn bộ 512 set):
- Mọi MAC còn trong bảng trỏ **đúng cổng học gần nhất**, không bao giờ trỏ về cổng cũ.
- Không có MAC trùng trong một set; mọi entry nằm đúng set `mac_hash(mac)`.
- `num_entries` = số entry valid thực tế = số lần NEW − số entry bị aging xóa.
- Một lần chạy: 184 entry, khoảng 320 NEW, khoảng 1750 MOVE, 306 EVICT, khoảng 140 entry bị aging xóa, 19 lượt quét.

Kết quả: **PASS trên Icarus Verilog 12 và Verilator 5.020.**

> Bài học trong lúc làm: monitor ban đầu cộng dồn `stat_aged` cả khi chưa reset (giá trị X). Trên Icarus, biến đếm thành X và mọi phép so sánh `if (x != ...)` đều được coi là sai, khiến các kiểm tra aging bị vô hiệu hóa một cách âm thầm. Verilator chỉ có 2 trạng thái nên không lộ lỗi này. Đã sửa: chỉ đếm sau reset, và dùng `!==` cho các so sánh quan trọng.

### 4.3 Mutation test (10/10 lỗi bị phát hiện)

| Lỗi cài vào | Bị phát hiện bởi |
|---|---|
| Không xử lý station move | [3] `res_code` = REFRESH |
| Evict cả entry static | [6] static bị mất |
| Aging cả entry static | [7] static chung set bị mất |
| Không reset age khi học | [7] age sai sau 2 lượt |
| Learn ghi nhầm set | [2] learn lại báo NEW |
| Không xóa bảng khi init | [1] entry rác nằm sai set |
| Aging không giảm `num_entries` | [7] `stat_aged` sai |
| Học cả SA multicast | [4] không SKIP |
| FLUSH_DYN xóa cả static | [8] mất static |
| `mac_table` port B WRITE_FIRST | `tb_mac_table` |

Lúc đầu có 2 lỗi sống sót ("evict static" và "aging static") do thiếu kịch bản set trộn static với entry động. Tôi đã bổ sung kịch bản vào [6] và [7].

### 4.4 Chạy

```bash
scripts/sim.sh tb_mac_table iverilog
scripts/sim.sh tb_mac_learning iverilog      # hoặc xsim / verilator
```
