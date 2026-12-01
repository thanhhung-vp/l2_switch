# FPGA Layer 2 Ethernet Switch — Phase 1 & 2: Kiến trúc hệ thống

## Context
Mục tiêu: một L2 Ethernet Switch viết bằng **Verilog-2001** (dùng thêm `$clog2` của Verilog-2005), mô phỏng và tổng hợp được trên Vivado, phát triển theo từng phase. Các thông số đã chốt:
- **4 cổng** (tham số `NUM_PORTS`), **1 Gb/s/cổng**.
- Ethernet PHY/MAC: **Xilinx Tri-Mode Ethernet MAC (TEMAC) IP** → `ethernet_rx/tx` là adapter cho giao diện client AXIS 8-bit của IP.
- AXI4-Stream nội bộ **32-bit, TKEEP 4-bit**, một clock core **125 MHz**.

Tài liệu này là sản phẩm của Phase 1–2 (đã duyệt). Các tham số, bố trí bit của descriptor và hàm tiện ích chung nằm trong `rtl/l2_switch_params.vh`.

---

## 1. Phân tích yêu cầu → quyết định kiến trúc

| Vấn đề | Quyết định | Lý do (phần cứng / mạng) |
|---|---|---|
| Kiểu switch | **Store-and-forward** | TEMAC chỉ báo lỗi FCS ở `tlast` (`rx_axis_mac_tuser`). Phải nhận đủ frame mới biết frame tốt → không bao giờ forward / học MAC từ frame lỗi. |
| Kiến trúc chuyển mạch | **Ingress FIFO/cổng + bus fabric chia sẻ 32-bit + Egress FIFO/cổng** (output-queued qua bus TDM) | Bus 32b×125 MHz = 4 Gb/s ≥ tổng ingress 4×1 Gb/s. Một frame được ghi **đồng thời** vào mọi egress FIFO trong `dest_mask` → broadcast/multicast/flood "miễn phí", không cần đếm tham chiếu (refcount) như shared-memory. |
| Tranh chấp egress | Round-robin ở `egress_scheduler`, chỉ grant khi **tất cả** egress đích còn đủ chỗ cho cả frame | Grant nguyên tử (atomic) → không có cấp phát nửa vời → **không deadlock**, không mất dữ liệu bên trong switch. |
| Backpressure | AXIS `tready` bên trong; tại wire **không thể** backpressure (TEMAC RX không có `tready`) → drop **cả frame** tại ingress khi đầy | Đúng hành vi switch thực (không dùng PAUSE). Drop nguyên frame, không bao giờ cắt cụt. |
| Egress phải store-and-forward | Chỉ bắt đầu gửi khi egress FIFO đã có trọn frame | TEMAC TX yêu cầu `tvalid` liên tục từ đầu đến `tlast`; khoảng trống giữa frame = **underrun** → frame hỏng. |
| Clock | Core = `gtx_clk` 125 MHz; `ethernet_rx` có **async FIFO** (Gray code) vì `rx_mac_aclk` của TEMAC lấy từ PHY | CDC an toàn; TX dùng chung clock với core (tham số hoá để bật async FIFO khi cần). |
| Reset | `aresetn` đồng bộ, active-low | Chuẩn AXI. |
| MAC table | Hash **2-way set-associative**, 512 set × 2 way = 1024 entry, trong **BRAM true-dual-port** | Port A: lookup DA; Port B: learn SA / aging (read-modify-write). 2-way giảm xung đột hash. |
| Lookup/learn | Xử lý **tuần tự 1 descriptor / ~6 chu kỳ** (không pipeline) | Đủ băng thông (worst case 4 frame/84 chu kỳ = 1 frame/21 chu kỳ) và **loại bỏ hoàn toàn RAW hazard** khi 2 frame liên tiếp cùng SA. |

**Kiểm tra băng thông bus** (frame lưu không có FCS; trên dây thêm FCS 4 + preamble/SFD 8 + IFG 12 byte; 1 Gb/s = 1 byte/chu kỳ @125 MHz):
- Frame 60 B: 15 beat/frame; 4 cổng cần 60 chu kỳ trong 84 chu kỳ → 71 %.
- Frame 1514 B: 379 beat; 4 cổng cần 1516 / 1538 chu kỳ → 98.6 % → scheduler **phải tính grant kế tiếp trong lúc đang truyền** (back-to-back, 0 chu kỳ chết). Nếu muốn thêm biên: `CORE_CLK` 156.25/200 MHz hoặc fabric 64-bit (đã tham số hoá).

**Hạn chế chấp nhận được (có giải thích):** Head-of-line blocking trong từng ingress FIFO (frame đầu bị kẹt vì egress đầy thì frame sau cùng cổng phải chờ). Scheduler bỏ qua ingress bị kẹt và phục vụ ingress khác → không chặn toàn cục. Nâng cấp sau: VOQ.

---

## 2. Block Diagram (luồng dữ liệu chính xác)

```
          clk_rx[i] (PHY)  │                 core clk 125 MHz (gtx_clk)
                           │
 ┌──────── TEMAC IP i ─────┼──────────────────────────────────── l2_switch_top ──────────────────────────────────────────┐
 │ GMII/RGMII ◄─► MAC      │  INGRESS PORT i  (x4)                                                                       │
 │ rx_axis_mac_*  ─AXIS 8b─┼─► ethernet_rx ──► axis_rx ──AXIS 32b──► frame_buffer (INGRESS FIFO, 4 KB BRAM) ═══╗          │
 │ (no tready, tuser=bad)  │   (async FIFO   (8→32 pack, TKEEP,  │   commit on good tlast / rollback on err   ║          │
 │                         │    CDC)          len, runt/oversize)│                                            ║ data     │
 │                         │                                     └─(snoop)─► ethernet_parser ─► arp_parser    ║          │
 │                         │                                                   │ hdr_desc{DA,SA,EType,len,  ║          │
 │                         │                                                   ▼          is_arp,src_port}  ║          │
 │                         │  ┌──────────────────────── SWITCH CORE (control plane) ─────────────────────┐   ║          │
 │                         │  │  rr_arbiter (4 hdr_desc FIFOs) ──► mac_learning ──portB──► mac_table      │   ║          │
 │                         │  │                     │              (SA,src_port, move,   (BRAM TDP,      │   ║          │
 │                         │  │                     │               aging scanner)        2-way hash)    │   ║          │
 │                         │  │                     └────────────► mac_lookup ──portA───►     ▲          │   ║          │
 │                         │  │                                        │ hit/miss, port_mask           │   ║          │
 │                         │  │      flood_engine ──flood_mask──► forwarding_engine                     │   ║          │
 │                         │  │                                        │ fwd_desc{dest_mask,len}        │   ║          │
 │                         │  └────────────────────────────────────────┼───────────────────────────────┘   ║          │
 │                         │                                           ▼ (fwd_desc FIFO per ingress)        ║          │
 │                         │   buffer_manager ◄── free space ──► egress_scheduler (rr_arbiter + crossbar)◄═╝          │
 │                         │   (admission, credits, drop counters)    ║  SHARED FABRIC BUS, AXIS 32b                     │
 │                         │                                           ║  1 frame/lúc, tvalid → mọi egress có bit dest   │
 │                         │  EGRESS PORT j (x4)                      ▼                                                   │
 │ tx_axis_mac_*  ◄─AXIS 8b┼── ethernet_tx ◄── axis_tx ◄──AXIS 32b── frame_buffer (EGRESS FIFO, 4 KB BRAM)            │
 │ (tready, tuser=abort)   │                   (32→8 theo TKEEP)       start TX chỉ khi đã có trọn frame               │
 └─────────────────────────┴───────────────────────────────────────────────────────────────────────────────────────────┘
   ║ = đường dữ liệu frame (data plane)      ─ = đường điều khiển / descriptor (control plane)
```

**Vị trí Switch Core:** nằm ở *control plane* — nó **không chạm vào payload**, chỉ nhận header descriptor và trả về `dest_mask`. Payload nằm yên trong ingress FIFO cho đến khi `egress_scheduler` chuyển nó qua fabric. Tách control/data plane giúp Switch Core nhỏ, timing dễ đạt, và cho phép thay thuật toán forwarding mà không đụng datapath.

**Vị trí AXI4-Stream:** là "ngôn ngữ chung" của toàn bộ data plane: TEMAC↔ethernet_rx/tx (8-bit, chuẩn của IP), và mọi liên kết nội bộ (32-bit). Descriptor cũng dùng handshake valid/ready cùng quy tắc.

### Ethernet Interface ≠ AXI4-Stream Interface
| | Ethernet Interface (wire/PHY, trong TEMAC) | AXI4-Stream (on-chip) |
|---|---|---|
| Lớp | PHY + MAC (L1/L2 framing) | Giao thức truyền dữ liệu giữa các khối RTL |
| Nội dung | Preamble, SFD, FCS, IFG, mã hoá line | Chỉ các byte frame (DA…payload), không FCS |
| Điều khiển luồng | Không có (trừ PAUSE 802.3x) | `TVALID/TREADY` từng beat |
| Ai lo | TEMAC IP | Thiết kế của chúng ta |

---

## 3. Luồng dữ liệu chi tiết

**Ethernet RX → Switch Core**
1. TEMAC bỏ preamble/SFD, kiểm FCS, xuất byte trên `rx_axis_mac_tdata[7:0]`; `tuser=1` ở `tlast` nếu frame lỗi. Không có `tready` → phải nhận mọi byte.
2. `ethernet_rx`: ghi vào async FIFO nhỏ (CDC sang core clk). Nếu FIFO sắp đầy lúc **bắt đầu** frame → bỏ cả frame (đánh dấu lỗi), không bao giờ cắt giữa frame.
3. `axis_rx`: gom 4 byte → 1 beat 32-bit, byte đầu tiên trên dây ở `TDATA[7:0]`; beat cuối có `TKEEP ∈ {0001,0011,0111,1111}`; đếm độ dài; `TUSER[0]=err` nếu FCS lỗi / runt < 60 B / oversize > 1518 B.
4. `frame_buffer` (ingress): ghi bằng *write pointer tạm*; tại `tlast`: tốt → **commit** (cập nhật con trỏ thật + đẩy độ dài vào length FIFO), lỗi → **rollback**. Hết chỗ giữa chừng → rollback + đếm `drop_overflow`.
5. `ethernet_parser` "nghe trộm" cùng luồng (không làm chậm luồng): bắt DA/SA/EtherType (bỏ qua tag 802.1Q nếu có), `arp_parser` nhận dạng ARP. Khi frame commit → đẩy `hdr_desc` vào FIFO descriptor của cổng; frame bị rollback → huỷ descriptor.
6. Switch Core: `rr_arbiter` chọn 1 trong 4 FIFO descriptor → learn SA + lookup DA → `forwarding_engine` sinh `dest_mask` → đẩy `fwd_desc` vào FIFO kết quả của đúng ingress port (giữ thứ tự frame theo cổng).

**Switch Core → Ethernet TX**
7. `egress_scheduler`: ingress i *eligible* khi có `fwd_desc` ở đầu FIFO **và** `buffer_manager` xác nhận mọi egress trong `dest_mask` còn ≥ `len` byte. Round-robin chọn i, giữ grant đến `tlast`.
8. Fabric bus: dữ liệu ingress i đi lên bus; mỗi egress FIFO có bit trong `dest_mask` ghi beat đó. `dest_mask=0` (filter/drop) → ingress FIFO bỏ frame bằng nhảy con trỏ đọc, không tốn băng thông bus.
9. `frame_buffer` (egress) commit tại `tlast` → báo "có frame hoàn chỉnh".
10. `axis_tx`: tách 32→8 dựa vào `TKEEP` (chỉ xuất các byte hợp lệ ở beat cuối) → `ethernet_tx` → TEMAC thêm preamble/SFD/FCS/IFG và phát ra dây.

---

## 4. AXI4-Stream (sẽ chi tiết hoá + code ở Phase 3)

| Tín hiệu | Hướng | Ý nghĩa trong dự án |
|---|---|---|
| `TDATA[31:0]` | M→S | 4 byte frame; byte lane 0 (`[7:0]`) = byte đến sớm nhất trên dây |
| `TVALID` | M→S | Master có beat hợp lệ. **Không được** chờ `TREADY` mới bật `TVALID`; đã bật thì giữ nguyên dữ liệu đến khi handshake |
| `TREADY` | S→M | Slave nhận được. Transfer xảy ra tại cạnh lên khi `TVALID && TREADY` |
| `TLAST` | M→S | Beat cuối của frame — ranh giới frame duy nhất |
| `TKEEP[3:0]` | M→S | Byte hợp lệ; chỉ beat cuối được khác `1111`, luôn liên tục từ LSB (vd 61 B → 15 beat đủ + beat cuối `0001`) |
| `TUSER` | M→S | RX: `[0]=error` (ở `tlast`); ingress→fabric: `src_port[1:0]`; egress→TEMAC: `abort` |

- **Không mất dữ liệu khi `TREADY=0`:** mỗi module dùng **skid buffer 2 entry** (`axis_skid_buffer`) — `TREADY` ra ngoài là thanh ghi (cắt đường tổ hợp dài, giúp timing), entry phụ giữ beat đang bay khi downstream vừa hạ `TREADY`.
- **Frame không chia hết cho 4:** xử lý bằng `TKEEP` ở `axis_rx` (pack) và `axis_tx` (unpack). Lưu trong BRAM dạng 36-bit: 32 data + `tlast` + `nbytes-1` (2 bit) → vừa khít 1 BRAM36 (1K×36) cho mỗi FIFO 4 KB.
- **Testbench AXIS:** BFM master (khoảng trống `TVALID` ngẫu nhiên), BFM slave (`TREADY` ngẫu nhiên), checker giao thức (dữ liệu ổn định khi `TVALID && !TREADY`, `TKEEP` hợp lệ), scoreboard so từng byte.

---

## 5. Switch Core — thiết kế chức năng

**MAC table entry (56 bit):** `valid | static | age[1:0] | mac[47:0] | port_mask[3:0]`. Một set = 2 way = 112 bit. Index = hash XOR-fold 48→9 bit. Dùng `port_mask` (không phải port index) để unicast (one-hot) và multicast tĩnh (nhiều bit) dùng chung một định dạng.

**MAC Learning** (chỉ với frame **tốt**, SA unicast — SA có bit I/G=1 thì không học):
- SA có trong set, cùng port → refresh `age=0`.
- SA có, **khác port** → **station move**: cập nhật `port_mask`, đếm `mac_move` (entry static thì không đổi).
- SA chưa có → ghi vào way trống; set đầy → thay entry non-static có `age` lớn nhất; tất cả static → không học (frame vẫn flood được, đúng chức năng).
- **Aging:** bộ chia tần sinh `age_tick` mỗi `AGING_TIME/3` (mặc định 300 s theo 802.1D; tham số nhỏ cho mô phỏng). Scanner quét từng set qua port B khi learning rảnh: `age++`; `age==3` → xoá. Learning ưu tiên hơn aging.

**MAC Lookup / Forwarding / Flood** (`dest_mask` cuối cùng luôn `& ~(1<<src_port) & port_enable`):
| DA | Hành động |
|---|---|
| `FF:FF:FF:FF:FF:FF` (broadcast, gồm ARP Request) | Flood |
| `01:80:C2:00:00:0x` (STP/PAUSE/LACP, link-local) | **Drop** — 802.1D cấm switch chuyển tiếp |
| Multicast (bit I/G = 1), có entry static | `port_mask` của entry |
| Multicast, không có entry | Flood (unregistered multicast) |
| Unicast hit | `port_mask` của entry; nếu = ingress port → **drop** (filter) |
| Unicast miss (unknown unicast) | Flood |

`flood_engine` = `ALL_PORTS & port_enable & ~src_port`. Nhiều frame đến đồng thời: 4 ingress độc lập lưu song song; descriptor được serialize bằng round-robin vào core (đủ nhanh, xem §1).

---

## 6. ARP — thuộc về đâu?

**Cấu trúc ARP (EtherType 0x0806, 28 byte, pad tới 46 byte payload):**
`HTYPE(2)=1 | PTYPE(2)=0x0800 | HLEN(1)=6 | PLEN(1)=4 | OPER(2): 1=Request, 2=Reply | SHA(6) | SPA(4) | THA(6) | TPA(4)`
Vị trí trên beat 32-bit: EtherType = byte 12–13 (beat 3), `OPER` = byte 20–21 (beat 5), SHA 22–27, SPA 28–31, THA 32–37, TPA 38–41 (beat 5–10).

**Quan hệ ARP–Ethernet:** ARP là payload của Ethernet frame, dùng để ánh xạ IPv4 → MAC. Request gửi DA = broadcast → switch **flood**; Reply gửi DA unicast = MAC của người hỏi → switch **forward unicast** (vì đã học SA của người hỏi từ chính Request). Đây là kịch bản kiểm thử tự nhiên nhất cho learning + forwarding.

| Chức năng | Layer 2 Switch (dự án này) | ARP endpoint (host/router) |
|---|---|---|
| Bảng | **MAC Address Table (FDB): MAC → port**, học từ SA | **ARP Table: IPv4 → MAC**, học từ SPA/SHA |
| Xử lý ARP | Trong suốt: flood Request, forward Reply như mọi frame | Trả lời Request có TPA = IP của mình, sinh Reply |
| `arp_parser` | Chỉ nhận dạng / đếm thống kê (Req/Reply), không đổi hành vi forwarding | — |

ARP Table + ARP Reply Generator chỉ có nghĩa nếu switch có **IP quản lý riêng** (một "CPU port" nội bộ thứ 5). Đây là phần tuỳ chọn ở Phase 9, tách biệt hoàn toàn khỏi `mac_table`.

---

## 7. Danh sách module (đã điều chỉnh, có lý do)

| Module | Vai trò | I/O chính |
|---|---|---|
| `l2_switch_params.vh` | Header `` `include `` trong từng module: tham số, vị trí bit của `hdr_desc`/`fwd_desc`/MAC entry (vector phẳng), hằng số EtherType, hàm tiện ích | — |
| `axis_skid_buffer` *(mới)* | Register slice chống mất dữ liệu khi `TREADY=0`, cắt đường timing | AXIS in/out |
| `sync_fifo`, `async_fifo` *(mới)* | FIFO primitive (BRAM/LUTRAM), async dùng Gray code | wr/rd |
| `arbiter` (`rr_arbiter`) | Round-robin tổng quát, dùng ở Switch Core **và** egress_scheduler | `req[N]`, `grant[N]` one-hot |
| `ethernet_rx` | Adapter TEMAC RX (8b, không tready) + CDC | TEMAC rx_axis → AXIS 8b |
| `axis_rx` | Pack 8→32, sinh TKEEP, đếm len, phát hiện runt/oversize | AXIS 8b → AXIS 32b + `err` |
| `ethernet_parser` | Trích DA/SA/EtherType/VLAN, phân loại bcast/mcast/ucast | snoop AXIS 32b → `hdr_desc` |
| `arp_parser` *(optional)* | Nhận dạng ARP Req/Reply, trích SPA/TPA | snoop AXIS 32b → flags |
| `frame_buffer` | Packet FIFO store-and-forward, commit/rollback/skip; dùng cho **ingress và egress** | AXIS in/out, `frame_avail`, `free_words` |
| `mac_table` | BRAM TDP 2-way, port A read, port B RMW | addr/data 2 port |
| `mac_learning` | Learn, station move, aging scanner | `hdr_desc` → port B |
| `mac_lookup` | Tra DA, hit/miss, `port_mask` | DA → port A |
| `flood_engine` | Tạo flood mask | `src_port`, `port_enable` |
| `forwarding_engine` | Quyết định theo bảng §5 | lookup result → `dest_mask` |
| `switch_core` | Bọc rr_arbiter + 5 module trên + cổng cấu hình (static entry, port_enable, aging) | `hdr_desc[4]` → `fwd_desc[4]` |
| `buffer_manager` | Theo dõi free space, admission control, credit egress, bộ đếm drop/stat | free_words ↔ scheduler |
| `egress_scheduler` | Round-robin chọn ingress eligible, mux crossbar lên fabric bus, fan-out theo `dest_mask` | AXIS 32b ×4 in → ×4 out |
| `axis_tx` | Unpack 32→8 theo TKEEP | AXIS 32b → AXIS 8b |
| `ethernet_tx` | Adapter TEMAC TX, chỉ phát khi đủ frame, không gap | AXIS 8b → TEMAC tx_axis |
| `ingress_port`, `egress_port` *(mới)* | Wrapper ghép các khối theo cổng → top gọn, generate ×4 | |
| `l2_switch_top` | Tích hợp | 4× TEMAC client + cfg |

Lý do điều chỉnh: thêm primitive tái sử dụng (skid, FIFO, arbiter) để mỗi module chức năng nhỏ và kiểm thử độc lập; `egress_scheduler` ở đây là **fabric scheduler** (quyết định frame nào đi qua bus), còn hàng đợi theo từng egress chỉ là `frame_buffer` (1 queue/cổng, chưa có QoS).

---

## 8. Cấu trúc dự án dự kiến (`/home/user/l2_switch/`)
```
docs/          01_architecture.md, 02_axis.md, ...   (mỗi phase 1 tài liệu)
rtl/common/    axis_skid_buffer.v sync_fifo.v async_fifo.v rr_arbiter.v
rtl/port/      ethernet_rx.v axis_rx.v ethernet_parser.v arp_parser.v axis_tx.v ethernet_tx.v ingress_port.v egress_port.v
rtl/core/      mac_table.v mac_learning.v mac_lookup.v flood_engine.v forwarding_engine.v switch_core.v
rtl/buffer/    frame_buffer.v buffer_manager.v egress_scheduler.v
rtl/           l2_switch_params.vh l2_switch_top.v
tb/common/     tb_utils.vh (sinh frame tất định, random)  axis_checker.v (kiểm tra giao thức AXIS)
tb/            tb_<module>.v (1 testbench tự kiểm tra cho mỗi module), tb_l2_switch_top.v
scripts/       sim.sh / run_all.sh (xsim, Icarus Verilog, Verilator), synth.tcl, l2_switch.xdc
```
TEMAC không cần có trong mô phỏng: testbench tự mô phỏng giao diện client AXIS của IP. Phase 11: synth out-of-context `l2_switch_top` trên part 7-series (mặc định `xc7a100t`, đổi được), sau đó tuỳ chọn ghép TEMAC IP (cần license/evaluation).

## 9. Roadmap phase (mỗi phase: RTL + testbench riêng + tài liệu, rồi chờ xác nhận)
3 AXIS (skid, FIFO, axis_rx/tx, ethernet_rx/tx, BFM) → 4 Parser + ARP parser → 5 mac_table + mac_learning (+aging) → 6 mac_lookup + forwarding/flood → 7 switch_core → 8 frame_buffer, buffer_manager, rr_arbiter, egress_scheduler → 9 ARP endpoint tuỳ chọn → 10 top + full verification (learning, unicast, unknown unicast/broadcast flood, ARP req/reply, handshake/backpressure, ingress đồng thời, contention, integrity, overflow) → 11 Vivado synth/impl/timing.
