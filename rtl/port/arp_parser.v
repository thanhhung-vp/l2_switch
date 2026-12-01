//==============================================================================
// arp_parser.v  (tuy chon - duoc ethernet_parser instance khi ENABLE_ARP = 1)
// Nhan dien goi ARP trong luong AXIS 32-bit va trich cac truong ARP.
//
// Cau truc ARP (RFC 826) cho Ethernet/IPv4 - 28 byte, bat dau o offset P:
//   P+0  HTYPE(2) = 0x0001     P+2  PTYPE(2) = 0x0800
//   P+4  HLEN (1) = 6          P+5  PLEN (1) = 4
//   P+6  OPER (2) : 1 = Request, 2 = Reply
//   P+8  SHA  (6)  P+14 SPA (4)  P+18 THA (6)  P+24 TPA (4)
//   P = 14 (khong tag), P = 18 (co tag 802.1Q).
//
// Vi tri tren beat 32-bit (khong tag). Tag VLAN dai dung 4 byte = 1 beat, nen
// frame co tag chi dich di 1 beat, giu nguyen lane -> dung "beat tuyet doi"
// abs = beat_cnt - vlan.
//
//   abs | lane0      lane1      lane2      lane3
//   ----+-------------------------------------------
//    3  | EType[15:8] EType[7:0] HTYPE[15:8] HTYPE[7:0]
//    4  | PTYPE[15:8] PTYPE[7:0] HLEN       PLEN
//    5  | OPER[15:8]  OPER[7:0]  SHA[47:40]  SHA[39:32]
//    6  | SHA[31:24]  SHA[23:16] SHA[15:8]   SHA[7:0]
//    7  | SPA[31:24]  SPA[23:16] SPA[15:8]   SPA[7:0]
//    8  | THA[47:40]  THA[39:32] THA[31:24]  THA[23:16]
//    9  | THA[15:8]   THA[7:0]   TPA[31:24]  TPA[23:16]
//   10  | TPA[15:8]   TPA[7:0]   (padding)
//
// Module chi QUAN SAT (snoop) luong du lieu, khong anh huong forwarding: switch
// L2 chuyen tiep ARP nhu moi frame khac. Ket qua dung cho thong ke va cho
// ARP endpoint tuy chon (Phase 9).
//==============================================================================
`timescale 1ns/1ps
module arp_parser (
  clk, rst_n,
  beat, beat_cnt, vlan, tdata, tkeep,
  arp_fmt_ok, arp_oper, arp_sha, arp_spa, arp_tha, arp_tpa
);

  `include "l2_switch_params.vh"

  input  wire              clk;
  input  wire              rst_n;
  input  wire              beat;          // handshake tren lien ket duoc snoop
  input  wire [3:0]        beat_cnt;      // so thu tu beat trong frame (bao hoa 15)
  input  wire              vlan;          // frame co tag 802.1Q (hop le tu beat 3)
  input  wire [DATA_W-1:0] tdata;
  /* verilator lint_off UNUSEDSIGNAL */
  input  wire [KEEP_W-1:0] tkeep;         // chi dung lane 1 va 3
  /* verilator lint_on UNUSEDSIGNAL */

  // Gia tri cua frame vua ket thuc (on dinh sau beat TLAST cho den beat 0 ke tiep)
  output wire              arp_fmt_ok;    // EType=0x0806, HTYPE=1, PTYPE=0x0800,
                                          // HLEN=6, PLEN=4 va du 28 byte ARP
  output reg  [15:0]       arp_oper;
  output reg  [47:0]       arp_sha;
  output reg  [31:0]       arp_spa;
  output reg  [47:0]       arp_tha;
  output reg  [31:0]       arp_tpa;

  wire [7:0] b0 = tdata[7:0];
  wire [7:0] b1 = tdata[15:8];
  wire [7:0] b2 = tdata[23:16];
  wire [7:0] b3 = tdata[31:24];

  wire [3:0] abs_beat = beat_cnt - {3'b000, vlan};

  reg etype_ok, htype_ok, ptype_ok, len_ok, complete;

  assign arp_fmt_ok = etype_ok & htype_ok & ptype_ok & len_ok & complete;

  always @(posedge clk) begin
    if (!rst_n) begin
      etype_ok <= 1'b0;
      htype_ok <= 1'b0;
      ptype_ok <= 1'b0;
      len_ok   <= 1'b0;
      complete <= 1'b0;
      arp_oper <= 16'h0000;
      arp_sha  <= 48'h0;
      arp_spa  <= 32'h0;
      arp_tha  <= 48'h0;
      arp_tpa  <= 32'h0;
    end else if (beat) begin
      // Dau frame: xoa ket qua cua frame truoc
      if (beat_cnt == 4'd0) begin
        etype_ok <= 1'b0;
        htype_ok <= 1'b0;
        ptype_ok <= 1'b0;
        len_ok   <= 1'b0;
        complete <= 1'b0;
      end
      // Bo qua beat 0..2 (DA/SA) va beat 3 cua frame co tag (TPID/TCI):
      // trong ca 2 truong hop abs_beat < 3 hoac >= 11 (tran khi tru).
      if (beat_cnt >= 4'd3) begin
        case (abs_beat)
          4'd3: begin
            etype_ok <= ({b0, b1} == ETYPE_ARP);
            htype_ok <= ({b2, b3} == ARP_HTYPE_ETH) & tkeep[3];
          end
          4'd4: begin
            ptype_ok <= ({b0, b1} == ETYPE_IPV4);
            len_ok   <= (b2 == 8'd6) & (b3 == 8'd4) & tkeep[3];
          end
          4'd5: begin
            arp_oper        <= {b0, b1};
            arp_sha[47:32]  <= {b2, b3};
          end
          4'd6:  arp_sha[31:0]  <= {b0, b1, b2, b3};
          4'd7:  arp_spa        <= {b0, b1, b2, b3};
          4'd8:  arp_tha[47:16] <= {b0, b1, b2, b3};
          4'd9: begin
            arp_tha[15:0]   <= {b0, b1};
            arp_tpa[31:16]  <= {b2, b3};
          end
          4'd10: begin
            arp_tpa[15:0]   <= {b0, b1};
            complete        <= tkeep[1];   // da nhan du byte cuoi cua TPA
          end
          default: ;
        endcase
      end
    end
  end

endmodule
