# FPGA Layer 2 Ethernet Switch

Layer 2 Ethernet Switch viết bằng Verilog-2001, mô phỏng và tổng hợp trên Xilinx Vivado.

| Thông số | Giá trị |
|---|---|
| Số cổng | 4 (`NUM_PORTS`, tham số hoá) |
| Tốc độ | 1 Gb/s mỗi cổng, qua Xilinx Tri-Mode Ethernet MAC (TEMAC) IP |
| Datapath nội bộ | AXI4-Stream 32-bit (`TKEEP` 4-bit), clock 125 MHz |
| Kiểu chuyển mạch | Store-and-forward, ingress/egress FIFO + bus fabric chia sẻ |
| MAC table | Hash 2-way set-associative, 1024 entry (BRAM), learning + aging |

Kiến trúc chi tiết, block diagram và luồng dữ liệu: [docs/01_architecture.md](docs/01_architecture.md).

## Mô phỏng

```bash
scripts/sim.sh tb_axis_rx xsim        # Vivado xsim
scripts/sim.sh tb_axis_rx iverilog    # Icarus Verilog
scripts/sim.sh tb_axis_rx verilator   # Verilator >= 5.0
scripts/run_all.sh xsim               # chạy toàn bộ testbench
```

## Cấu trúc thư mục

```
docs/          Tài liệu thiết kế theo từng phase
rtl/           l2_switch_params.vh (tham số chung), l2_switch_top.v
rtl/common/    Primitive dùng chung (skid buffer, FIFO, round-robin arbiter)
rtl/port/      ethernet_rx/tx, axis_rx/tx, ethernet_parser, arp_parser
rtl/core/      mac_table, mac_learning, mac_lookup, forwarding/flood engine, switch_core
rtl/buffer/    frame_buffer, buffer_manager, egress_scheduler
tb/            Testbench tự kiểm tra cho từng module và toàn hệ thống
scripts/       Script mô phỏng (xsim) và tổng hợp (Vivado)
```

## Tiến độ

- [x] Phase 1–2: Phân tích yêu cầu, kiến trúc, block diagram, package tham số chung
- [x] Phase 3: AXI4-Stream interface — [docs/02_axis.md](docs/02_axis.md)
- [x] Phase 4: Ethernet parser (+ ARP parser) — [docs/03_parser.md](docs/03_parser.md)
- [x] Phase 5: MAC table + MAC learning + aging — [docs/04_mac_table.md](docs/04_mac_table.md)
- [ ] Phase 6: MAC lookup + forwarding engine
- [ ] Phase 7: Switch core
- [ ] Phase 8: Buffer + arbitration
- [ ] Phase 9: ARP processing (tuỳ chọn)
- [ ] Phase 10: Tích hợp hệ thống + verification
- [ ] Phase 11: Synthesis, implementation, timing trên Vivado
