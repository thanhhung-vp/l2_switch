//==============================================================================
// ethernet_parser.v
// Trich header Ethernet tu luong AXIS 32-bit (output cua axis_rx) va tao
// header descriptor (hdr_desc) cho Switch Core.
//
// SNOOP: module chi quan sat handshake (TVALID & TREADY) cua lien ket
// axis_rx -> ingress frame_buffer, KHONG dieu khien TREADY -> khong lam cham
// datapath, khong can bo dem du lieu.
//
// Vi tri byte tren beat 32-bit (byte k o beat k/4, lane k%4, lane 0 = TDATA[7:0]):
//   beat | lane0        lane1        lane2        lane3
//   -----+-------------------------------------------------------
//    0   | DA[47:40]    DA[39:32]    DA[31:24]    DA[23:16]
//    1   | DA[15:8]     DA[7:0]      SA[47:40]    SA[39:32]
//    2   | SA[31:24]    SA[23:16]    SA[15:8]     SA[7:0]
//    3   | EType/TPID   EType/TPID   payload/TCI  payload/TCI
//    4   | EType (neu co tag 802.1Q, TPID = 0x8100)
//
// Descriptor (bo tri bit trong l2_switch_params.vh):
//   {da, sa, ethertype, vlan, is_arp, arp_req, arp_rep, len, src_port}
//   - ethertype: EtherType THAT (sau tag neu co).
//   - len, err : lay tu TUSER = {len, err} o beat TLAST (do axis_rx tao).
//   m_hdr_valid la xung 1 chu ky, tre 2 chu ky sau beat TLAST. Ben nhan
//   (ingress_port, Phase 8) phai luon nhan duoc (khong co ready) - toi da
//   1 descriptor / frame va frame ngan nhat la 1 beat.
//   m_hdr_err = 1: frame loi (FCS/runt/oversize/bi cat) -> ben nhan huy.
//==============================================================================
`timescale 1ns/1ps
module ethernet_parser (
  clk, rst_n,
  s_axis_tdata, s_axis_tkeep, s_axis_tvalid, s_axis_tready, s_axis_tlast, s_axis_tuser,
  m_hdr_valid, m_hdr, m_hdr_err,
  m_arp_sha, m_arp_spa, m_arp_tha, m_arp_tpa,
  stat_bcast, stat_mcast, stat_ucast, stat_vlan, stat_arp_req, stat_arp_rep
);

  `include "l2_switch_params.vh"

  parameter PORT_ID    = 0;               // so hieu cong vao -> hdr_desc.src_port
  parameter ENABLE_ARP = 1;               // 0: bo arp_parser, is_arp = 0

  input  wire              clk;
  input  wire              rst_n;

  // Lien ket duoc snoop (tat ca la input)
  input  wire [DATA_W-1:0] s_axis_tdata;
  input  wire [KEEP_W-1:0] s_axis_tkeep;
  input  wire              s_axis_tvalid;
  input  wire              s_axis_tready;
  input  wire              s_axis_tlast;
  input  wire [LEN_W:0]    s_axis_tuser;  // {len, err} @ tlast

  // Header descriptor
  output reg               m_hdr_valid;
  output reg  [HDR_W-1:0]  m_hdr;
  output reg               m_hdr_err;

  // Truong ARP (hop le cung m_hdr_valid khi is_arp = 1)
  output reg  [47:0]       m_arp_sha;
  output reg  [31:0]       m_arp_spa;
  output reg  [47:0]       m_arp_tha;
  output reg  [31:0]       m_arp_tpa;

  // Thong ke (xung, cung luc m_hdr_valid, chi frame khong loi)
  output reg               stat_bcast;
  output reg               stat_mcast;    // multicast, khong tinh broadcast
  output reg               stat_ucast;
  output reg               stat_vlan;
  output reg               stat_arp_req;
  output reg               stat_arp_rep;

  wire beat = s_axis_tvalid & s_axis_tready;

  wire [7:0] b0 = s_axis_tdata[7:0];
  wire [7:0] b1 = s_axis_tdata[15:8];
  wire [7:0] b2 = s_axis_tdata[23:16];
  wire [7:0] b3 = s_axis_tdata[31:24];

  //--------------------------------------------------------------------------
  // Bat header
  //--------------------------------------------------------------------------
  reg [3:0]  beat_cnt;                    // bao hoa o 15 (header chi can 11 beat)
  reg [47:0] da, sa;
  reg [15:0] etype;
  reg        vlan;

  // vlan cua frame hien tai: quyet dinh tai beat 3, giu cho cac beat sau
  wire vlan_now = (beat_cnt == 4'd3) ? ({b0, b1} == ETYPE_VLAN) : vlan;

  always @(posedge clk) begin
    if (!rst_n) begin
      beat_cnt <= 4'd0;
      da       <= 48'h0;
      sa       <= 48'h0;
      etype    <= 16'h0;
      vlan     <= 1'b0;
    end else if (beat) begin
      case (beat_cnt)
        4'd0: begin
          da[47:16] <= {b0, b1, b2, b3};
          vlan      <= 1'b0;
          etype     <= 16'h0;
        end
        4'd1: begin
          da[15:0]  <= {b0, b1};
          sa[47:32] <= {b2, b3};
        end
        4'd2: sa[31:0] <= {b0, b1, b2, b3};
        4'd3: begin
          etype <= {b0, b1};              // TPID neu co tag, se bi ghi de o beat 4
          vlan  <= vlan_now;
        end
        4'd4: if (vlan) etype <= {b0, b1};
        default: ;
      endcase
      if (s_axis_tlast)            beat_cnt <= 4'd0;
      else if (beat_cnt != 4'hF)   beat_cnt <= beat_cnt + 4'd1;
    end
  end

  //--------------------------------------------------------------------------
  // ARP parser (tuy chon)
  //--------------------------------------------------------------------------
  wire        arp_fmt_ok;
  wire [15:0] arp_oper;
  wire [47:0] arp_sha, arp_tha;
  wire [31:0] arp_spa, arp_tpa;

  generate
    if (ENABLE_ARP) begin : g_arp
      arp_parser u_arp (
        .clk        (clk),
        .rst_n      (rst_n),
        .beat       (beat),
        .beat_cnt   (beat_cnt),
        .vlan       (vlan_now),
        .tdata      (s_axis_tdata),
        .tkeep      (s_axis_tkeep),
        .arp_fmt_ok (arp_fmt_ok),
        .arp_oper   (arp_oper),
        .arp_sha    (arp_sha),
        .arp_spa    (arp_spa),
        .arp_tha    (arp_tha),
        .arp_tpa    (arp_tpa)
      );
    end else begin : g_no_arp
      assign arp_fmt_ok = 1'b0;
      assign arp_oper   = 16'h0;
      assign arp_sha    = 48'h0;
      assign arp_spa    = 32'h0;
      assign arp_tha    = 48'h0;
      assign arp_tpa    = 32'h0;
    end
  endgenerate

  //--------------------------------------------------------------------------
  // Xuat descriptor: 1 chu ky sau beat TLAST cac thanh ghi header da chot.
  // Neu frame ke tiep bat dau ngay chu ky do, beat 0 cua no ghi vao thanh ghi
  // CUNG canh clock ma descriptor lay mau -> descriptor van lay gia tri cu.
  //--------------------------------------------------------------------------
  reg             done_q;
  reg [LEN_W-1:0] len_q;
  reg             err_q;

  always @(posedge clk) begin
    if (!rst_n) begin
      done_q <= 1'b0;
      len_q  <= {LEN_W{1'b0}};
      err_q  <= 1'b0;
    end else begin
      done_q <= beat & s_axis_tlast;
      if (beat & s_axis_tlast) begin
        len_q <= s_axis_tuser[LEN_W:1];
        err_q <= s_axis_tuser[0];
      end
    end
  end

  wire is_arp  = arp_fmt_ok;
  wire arp_req = is_arp & (arp_oper == ARP_OPER_REQ);
  wire arp_rep = is_arp & (arp_oper == ARP_OPER_REP);
  wire [PORT_W-1:0] src_port = PORT_ID;

  always @(posedge clk) begin
    if (!rst_n) begin
      m_hdr_valid  <= 1'b0;
      m_hdr        <= {HDR_W{1'b0}};
      m_hdr_err    <= 1'b0;
      m_arp_sha    <= 48'h0;
      m_arp_spa    <= 32'h0;
      m_arp_tha    <= 48'h0;
      m_arp_tpa    <= 32'h0;
      stat_bcast   <= 1'b0;
      stat_mcast   <= 1'b0;
      stat_ucast   <= 1'b0;
      stat_vlan    <= 1'b0;
      stat_arp_req <= 1'b0;
      stat_arp_rep <= 1'b0;
    end else begin
      m_hdr_valid <= done_q;
      if (done_q) begin
        m_hdr     <= {da, sa, etype, vlan, is_arp, arp_req, arp_rep, len_q, src_port};
        m_hdr_err <= err_q;
        m_arp_sha <= arp_sha;
        m_arp_spa <= arp_spa;
        m_arp_tha <= arp_tha;
        m_arp_tpa <= arp_tpa;
      end
      stat_bcast   <= done_q & ~err_q &  is_bcast(da);
      stat_mcast   <= done_q & ~err_q &  is_mcast(da) & ~is_bcast(da);
      stat_ucast   <= done_q & ~err_q & ~is_mcast(da);
      stat_vlan    <= done_q & ~err_q &  vlan;
      stat_arp_req <= done_q & ~err_q &  arp_req;
      stat_arp_rep <= done_q & ~err_q &  arp_rep;
    end
  end

endmodule
