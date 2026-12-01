# Phase 4 — Ethernet Parser và ARP Parser

| File | Module | Vai trò |
|---|---|---|
| `rtl/port/ethernet_parser.v` | `ethernet_parser` | Trích DA/SA/EtherType, nhận biết tag 802.1Q, tạo `hdr_desc` cho Switch Core |
| `rtl/port/arp_parser.v` | `arp_parser` (tùy chọn) | Nhận diện ARP Request/Reply, trích SHA/SPA/THA/TPA |
| `tb/common/eth_frame.vh` | — | Bộ dựng frame tùy ý + mô hình tham chiếu cho testbench |
| `tb/tb_ethernet_parser.v` | — | Testbench tự kiểm tra |

---

## 1. Cấu trúc Ethernet frame (trong switch, không có FCS)

```
 byte:  0        6        12          14 (hoặc 18 nếu có tag)                 len-1
       +--------+--------+-----------+--------------------------------------------+
       |   DA   |   SA   | EtherType |                 Payload                    |
       +--------+--------+-----------+--------------------------------------------+
        6 byte   6 byte    2 byte            46..1500 byte (đã padding)

 Có tag 802.1Q:
       |   DA   |   SA   | 0x8100 | TCI (PCP/DEI/VID) | EtherType | Payload ...
                           TPID      2 byte
```

| Trường | Ý nghĩa | Switch dùng để |
|---|---|---|
| **DA** (Destination MAC) | Địa chỉ đích. Bit I/G (bit thấp nhất của byte đầu tiên) = 1 nghĩa là multicast; `FF:FF:FF:FF:FF:FF` là broadcast | Tra bảng MAC → quyết định forward/flood |
| **SA** (Source MAC) | Địa chỉ nguồn, luôn là unicast hợp lệ | **MAC learning**: SA → cổng vào |
| **EtherType** | Giao thức tầng trên: 0x0800 IPv4, 0x0806 ARP, 0x86DD IPv6; 0x8100 là TPID của tag VLAN | Phân loại, thống kê, nhận diện ARP |
| **Payload** | Dữ liệu tầng trên | Không xử lý (switch L2 trong suốt) |
| **Độ dài** | 60..1514 byte (không tag), tối đa 1518 có tag; tính không FCS | Kiểm tra runt/oversize (`axis_rx`), tính chỗ trống egress |

Phân loại theo DA:

| Loại | Điều kiện | Ví dụ |
|---|---|---|
| Broadcast | DA = `FF:FF:FF:FF:FF:FF` | ARP Request, DHCP Discover |
| Multicast | `DA[40]` = 1 (bit I/G), trừ broadcast | `01:00:5E:xx:xx:xx` (IPv4 mcast), `33:33:...` (IPv6) |
| Link-local (một dạng multicast) | `01:80:C2:00:00:00`–`0F` | STP BPDU, PAUSE, LACP: switch **không được** forward (Phase 6) |
| Unicast | `DA[40]` = 0 | Lưu lượng thông thường, ARP Reply |

> Vì sao là `DA[40]`? Byte được truyền theo thứ tự DA[47:40] trước, và trong mỗi byte thì bit thấp nhất được truyền trước. Bit I/G là bit đầu tiên xuất hiện trên dây, tức bit 0 của octet đầu tiên, là `DA[40]` khi DA được lưu dạng `[47:0]` big-endian.

---

## 2. Vị trí byte trên beat AXIS 32-bit

Byte *k* của frame nằm ở beat `k/4`, lane `k%4`; lane 0 = `TDATA[7:0]`.

| beat | lane 0 | lane 1 | lane 2 | lane 3 |
|---|---|---|---|---|
| 0 | DA[47:40] | DA[39:32] | DA[31:24] | DA[23:16] |
| 1 | DA[15:8] | DA[7:0] | SA[47:40] | SA[39:32] |
| 2 | SA[31:24] | SA[23:16] | SA[15:8] | SA[7:0] |
| 3 | EtherType / TPID hi | EtherType / TPID lo | payload / TCI hi | payload / TCI lo |
| 4 | EtherType hi (có tag) | EtherType lo (có tag) | payload | payload |

**Nhận xét thiết kế quan trọng:** tag 802.1Q dài đúng 4 byte, bằng đúng **1 beat**. Mọi trường nằm sau tag trong frame có tag nằm ở **cùng lane, beat + 1** so với frame không tag. Parser chỉ cần một bộ đếm beat và một bit `vlan`: không cần barrel shifter hay bộ đệm dịch byte, nên tiết kiệm LUT và không làm dài đường timing.

---

## 3. `ethernet_parser`

### 3.1 Snoop thay vì nằm trên đường dữ liệu

```
 axis_rx ──AXIS 32b──┬──────────────────────────► ingress frame_buffer (Phase 8)
                     │ (chỉ quan sát TVALID & TREADY)
                     └──► ethernet_parser ──► hdr_desc ──► Switch Core
                               └── arp_parser
```

Parser **không** điều khiển `TREADY`: nó chỉ quan sát các beat đã handshake. Datapath không bị chậm lại, và không cần bộ đệm dữ liệu trong parser. Header được chốt ngay khi các beat đi qua; payload chỉ "chảy qua" bên cạnh.

### 3.2 Hoạt động

- `beat_cnt` đếm beat trong frame (bão hòa ở 15, vì header và ARP chỉ cần đến beat 11), về 0 sau `TLAST`.
- Beat 0–2: chốt DA, SA. Beat 3: chốt EtherType/TPID và quyết định `vlan = (TPID == 0x8100)`. Beat 4: nếu `vlan` thì ghi đè EtherType thật.
- Tại beat `TLAST`: chốt `len` và `err` từ `TUSER = {len, err}` (do `axis_rx` tạo ở Phase 3).
- **Pipeline xuất descriptor (2 chu kỳ sau beat `TLAST`):**

```
 cạnh t   : beat TLAST handshake → thanh ghi header nhận giá trị cuối; done_q ← 1
 cạnh t+1 : m_hdr ← {da, sa, ...} (lấy từ thanh ghi); m_hdr_valid ← 1
            (nếu frame kế tiếp bắt đầu ngay chu kỳ này, beat 0 của nó ghi vào DA
             tại CÙNG cạnh t+1 → descriptor vẫn lấy giá trị cũ, đúng)
```

  Nhờ vậy parser chịu được frame đến liên tục ở full rate, kể cả frame chỉ 1 beat (đã kiểm thử).

### 3.3 Giao diện

| Port | Hướng | Mô tả |
|---|---|---|
| `s_axis_tdata/tkeep/tvalid/tready/tlast` | in | Liên kết được snoop (tất cả là input) |
| `s_axis_tuser[11:0]` | in | `{len, err}` ở `TLAST` |
| `m_hdr_valid` | out | Xung 1 chu kỳ / frame, không có ready (bên nhận phải luôn nhận) |
| `m_hdr[128:0]` | out | `hdr_desc` (bố trí bên dưới) |
| `m_hdr_err` | out | 1 = frame lỗi (FCS/runt/oversize/bị cắt), bên nhận hủy |
| `m_arp_sha/spa/tha/tpa` | out | Trường ARP, hợp lệ khi `is_arp = 1` |
| `stat_bcast/mcast/ucast/vlan/arp_req/arp_rep` | out | Xung thống kê, chỉ tính frame không lỗi |
| Tham số `PORT_ID` | — | Số hiệu cổng → `src_port` |
| Tham số `ENABLE_ARP` | — | 0 = không instance `arp_parser` (`is_arp` luôn 0) |

### 3.4 `hdr_desc` (vector 129 bit, định nghĩa trong `l2_switch_params.vh`)

| Bit | Trường | Localparam |
|---|---|---|
| [1:0] | `src_port` | `HD_SRC_LSB` |
| [12:2] | `len` | `HD_LEN_LSB` |
| [13] | `arp_rep` | `HD_ARPREP` |
| [14] | `arp_req` | `HD_ARPREQ` |
| [15] | `is_arp` | `HD_ISARP` |
| [16] | `vlan` | `HD_VLAN` |
| [32:17] | `ethertype` (thật, sau tag) | `HD_ETYPE_LSB` |
| [80:33] | `sa` | `HD_SA_LSB` |
| [128:81] | `da` | `HD_DA_LSB` |

Cách lấy một trường: `m_hdr[HD_SA_LSB +: 48]`.

---

## 4. ARP

### 4.1 Cấu trúc gói ARP (RFC 826, Ethernet/IPv4)

ARP nằm trong payload của Ethernet frame với EtherType = 0x0806. Gói dài 28 byte và được padding thêm 18 byte để frame đạt tối thiểu 60 byte.

| Offset | Trường | Kích thước | Giá trị cho Ethernet/IPv4 |
|---|---|---|---|
| 0 | HTYPE (Hardware type) | 2 | 0x0001 (Ethernet) |
| 2 | PTYPE (Protocol type) | 2 | 0x0800 (IPv4) |
| 4 | HLEN | 1 | 6 (độ dài MAC) |
| 5 | PLEN | 1 | 4 (độ dài IPv4) |
| 6 | OPER | 2 | 1 = Request, 2 = Reply |
| 8 | SHA (Sender MAC) | 6 | MAC người gửi |
| 14 | SPA (Sender IP) | 4 | IP người gửi |
| 18 | THA (Target MAC) | 6 | Request: 0 (chưa biết); Reply: MAC người hỏi |
| 24 | TPA (Target IP) | 4 | IP cần phân giải |

Vị trí trên beat 32-bit (frame không tag; frame có tag thì cộng thêm 1 beat):

| beat | lane 0 | lane 1 | lane 2 | lane 3 |
|---|---|---|---|---|
| 3 | EtherType | EtherType | HTYPE hi | HTYPE lo |
| 4 | PTYPE hi | PTYPE lo | HLEN | PLEN |
| 5 | OPER hi | OPER lo | SHA[47:40] | SHA[39:32] |
| 6 | SHA[31:24] | SHA[23:16] | SHA[15:8] | SHA[7:0] |
| 7 | SPA[31:24] | SPA[23:16] | SPA[15:8] | SPA[7:0] |
| 8 | THA[47:40] | THA[39:32] | THA[31:24] | THA[23:16] |
| 9 | THA[15:8] | THA[7:0] | TPA[31:24] | TPA[23:16] |
| 10 | TPA[15:8] | TPA[7:0] | padding | padding |

`arp_parser` tính `abs_beat = beat_cnt − vlan` rồi giải mã theo bảng trên. `is_arp` chỉ bằng 1 khi **đồng thời** thỏa mãn: EtherType = 0x0806, HTYPE = 1, PTYPE = 0x0800, HLEN = 6, PLEN = 4, và đã nhận đủ 28 byte ARP. Khi đó `arp_req = (OPER == 1)`, `arp_rep = (OPER == 2)`. Các OPER khác (ví dụ RARP 3/4) cho `is_arp = 1` nhưng không phải Request hay Reply.

### 4.2 Quan hệ ARP – Ethernet và luồng qua switch

```
 Host A (10.0.0.1, MAC aa)            SWITCH                Host B (10.0.0.2, MAC bb)
   │  "10.0.0.2 là ai?"                                            │
   │  Ethernet: DA=FF..FF SA=aa  EType 0x0806                      │
   │  ARP: OPER=1 SHA=aa SPA=10.0.0.1 THA=0 TPA=10.0.0.2           │
   ├────────────────────► học SA aa → cổng A                       │
   │                      DA broadcast → FLOOD mọi cổng trừ A ─────►│
   │                                                               │ B nhận ra TPA là mình
   │                                                               │ trả lời unicast:
   │                      học SA bb → cổng B ◄─────────────────────┤ DA=aa SA=bb OPER=2
   │◄──────────────────── tra DA aa → cổng A (đã học) → UNICAST     │ SHA=bb SPA=10.0.0.2
```

Một cặp ARP Request/Reply kiểm tra đúng các chức năng cốt lõi của switch L2: flood broadcast, learning, rồi forward unicast nhờ địa chỉ vừa học. Đây sẽ là kịch bản kiểm thử tích hợp ở Phase 10.

Lưu ý hai địa chỉ khác nhau: **SA của Ethernet** (header L2, switch dùng để học) và **SHA trong ARP** (payload, host dùng để điền ARP table). Thông thường chúng trùng nhau, nhưng switch L2 chỉ dùng SA.

### 4.3 Chức năng nào thuộc về ai

| Chức năng | Layer 2 Switch (dự án này) | ARP endpoint (host, router, hoặc CPU port tùy chọn) |
|---|---|---|
| Bảng | **MAC Address Table / FDB: MAC → cổng** (Phase 5) | **ARP Table: IPv4 → MAC** |
| Học từ | **SA** của mọi frame tốt | **SHA/SPA** trong gói ARP |
| Xử lý ARP Request | Flood (vì DA broadcast) | Trả lời nếu TPA = IP của mình |
| Xử lý ARP Reply | Forward unicast theo bảng MAC | Cập nhật ARP table |
| Đọc nội dung ARP | Không cần cho forwarding; `arp_parser` chỉ phục vụ thống kê và debug | Bắt buộc |
| Sinh gói ARP | Không | ARP Reply Generator |

`arp_parser` **không** thay đổi quyết định forwarding. ARP Table và ARP Reply Generator chỉ cần khi switch có địa chỉ IP quản lý riêng (Phase 9, tùy chọn), và chúng tách biệt hoàn toàn với `mac_table`.

---

## 5. Giới hạn hiện tại

- Chỉ nhận diện một tag 802.1Q (TPID 0x8100). Q-in-Q (0x88A8) được báo là `ethertype = 0x88A8`, frame vẫn được chuyển tiếp bình thường.
- Switch không xử lý VLAN: không lọc theo VID và không thêm hay bỏ tag; frame được chuyển nguyên vẹn.
- Với frame ngắn hơn 18 byte, các trường header không có nghĩa. Frame đó luôn có `err = 1` (runt) nên bị hủy.

---

## 6. Kiểm thử

### 6.1 Phương pháp
- `tb/common/eth_frame.vh`: dựng frame tùy ý trong `fbuf[]` (header có hoặc không tag, gói ARP đủ trường, padding, cắt ngắn).
- **Mô hình tham chiếu `ref_parse`** đọc trực tiếp các byte của `fbuf` (ví dụ EtherType = `fbuf[12..13]`, hoặc `fbuf[16..17]` nếu có tag) để tính descriptor kỳ vọng. Mô hình này hoàn toàn độc lập với cách RTL chia beat/lane, nên lỗi map lane trong RTL không thể bị "che" bởi cùng lỗi trong testbench.
- Testbench đóng vai `frame_buffer` với `TREADY` ngẫu nhiên; parser snoop liên kết đó.

### 6.2 Kịch bản và kết quả (Icarus Verilog 12 và Verilator 5.020: PASS)

| # | Kịch bản |
|---|---|
| 1 | Unicast, broadcast, multicast (01:00:5E, 33:33), link-local 01:80:C2:00:00:00; độ dài 60, 61, 62, 64, 1518 |
| 2 | Frame có tag 802.1Q: IPv4, broadcast, 1518 byte |
| 3 | ARP Request (DA broadcast, THA = 0) / Reply (DA unicast), có và không tag |
| 4 | ARP sai định dạng: HTYPE = 6, PTYPE = 0x86DD, HLEN = 8, OPER = 3; ARP bị cắt (41 / 45 byte); ARP vừa đủ 42 / 46 byte (TPA nằm ở beat `TLAST`) |
| 5 | Frame lỗi (err), frame ngắn 1..17 byte |
| 6 | Full rate: 40 frame 1 beat liên tiếp, 40 frame 60 B liên tiếp |
| 7 | 600 frame ngẫu nhiên (mọi loại DA, tag, IPv4/ARP/ARP lỗi/IPv6), `TVALID` gap 20 %, `TREADY` stall 40 %, 5 % frame lỗi |

Mỗi frame phải sinh đúng một descriptor, đúng thứ tự. Các bộ đếm thống kê (bcast/mcast/ucast/vlan/arp_req/arp_rep) khớp với mô hình (ví dụ một lần chạy trên Icarus: 722 descriptor; bcast 201/201, mcast 188/188, ucast 230/230, vlan 240/240, ARP req 112/112, ARP rep 106/106).

### 6.3 Mutation test (8/8 lỗi bị phát hiện)

| Lỗi cài vào | Bị phát hiện bởi |
|---|---|
| `arp_parser` không trừ offset VLAN | ARP có tag không được nhận diện |
| Không ghi đè EtherType ở beat 4 khi có tag | EtherType = 0x8100 thay vì EtherType thật |
| Đảo thứ tự byte DA | DA sai |
| Bỏ kiểm tra "đủ 28 byte ARP" | ARP bị cắt bị nhận nhầm là ARP |
| Bỏ kiểm tra HLEN/PLEN | ARP HLEN = 8 bị nhận nhầm |
| Xuất descriptor sớm 1 chu kỳ (bỏ pipeline) | `len` = 0 (chưa chốt) |
| Dùng sai bit I/G (`DA[0]` thay vì `DA[40]`) | Bộ đếm unicast sai |
| Coi mọi OPER ≠ Reply là Request | OPER = 3 bị đếm là Request |

### 6.4 Chạy

```bash
scripts/sim.sh tb_ethernet_parser xsim
scripts/sim.sh tb_ethernet_parser iverilog
```
