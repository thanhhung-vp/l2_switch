//==============================================================================
// tb_ethernet_parser.v
// Kiem tra ethernet_parser + arp_parser: luong AXIS 32-bit (dinh dang output
// cua axis_rx: TUSER = {len, err} o TLAST) duoc snoop; moi frame phai tao
// dung 1 descriptor, so sanh voi mo hinh tham chieu ref_parse (eth_frame.vh).
//
//  [1] Unicast / broadcast / multicast / link-local, khong tag
//  [2] Frame co tag 802.1Q (IPv4 va ARP)
//  [3] ARP Request (DA broadcast) va ARP Reply (DA unicast), co/khong tag
//  [4] ARP sai dinh dang (HTYPE, PTYPE, HLEN/PLEN, OPER la) va ARP bi cat
//  [5] Frame loi (err) va frame ngan 1..17 byte
//  [6] Frame 1 beat lien tiep + frame 60 B lien tiep, full rate (pipeline)
//  [7] 600 frame ngau nhien, TVALID gap / TREADY stall ngau nhien
//==============================================================================
`timescale 1ns/1ps
module tb_ethernet_parser;

  `include "l2_switch_params.vh"
  `include "tb_utils.vh"
  `include "eth_frame.vh"

  localparam PORT_ID = 2;
  localparam MAXF    = 2048;

  reg clk = 1'b0, rst_n = 1'b0;
  always #4 clk = ~clk;

  reg  [DATA_W-1:0] s_tdata = 0;
  reg  [KEEP_W-1:0] s_tkeep = 0;
  reg               s_tvalid = 0, s_tlast = 0;
  reg               s_tready = 0;           // TB dong vai frame_buffer
  reg  [LEN_W:0]    s_tuser = 0;

  wire              m_hdr_valid, m_hdr_err;
  wire [HDR_W-1:0]  m_hdr;
  wire [47:0]       m_arp_sha, m_arp_tha;
  wire [31:0]       m_arp_spa, m_arp_tpa;
  wire stat_bcast, stat_mcast, stat_ucast, stat_vlan, stat_arp_req, stat_arp_rep;

  ethernet_parser #(.PORT_ID(PORT_ID), .ENABLE_ARP(1)) dut (
    .clk(clk), .rst_n(rst_n),
    .s_axis_tdata(s_tdata), .s_axis_tkeep(s_tkeep), .s_axis_tvalid(s_tvalid),
    .s_axis_tready(s_tready), .s_axis_tlast(s_tlast), .s_axis_tuser(s_tuser),
    .m_hdr_valid(m_hdr_valid), .m_hdr(m_hdr), .m_hdr_err(m_hdr_err),
    .m_arp_sha(m_arp_sha), .m_arp_spa(m_arp_spa), .m_arp_tha(m_arp_tha), .m_arp_tpa(m_arp_tpa),
    .stat_bcast(stat_bcast), .stat_mcast(stat_mcast), .stat_ucast(stat_ucast),
    .stat_vlan(stat_vlan), .stat_arp_req(stat_arp_req), .stat_arp_rep(stat_arp_rep));

  // Giai ma descriptor
  wire [47:0]       d_da     = m_hdr[HD_DA_LSB    +: 48];
  wire [47:0]       d_sa     = m_hdr[HD_SA_LSB    +: 48];
  wire [15:0]       d_etype  = m_hdr[HD_ETYPE_LSB +: 16];
  wire              d_vlan   = m_hdr[HD_VLAN];
  wire              d_is_arp = m_hdr[HD_ISARP];
  wire              d_req    = m_hdr[HD_ARPREQ];
  wire              d_rep    = m_hdr[HD_ARPREP];
  wire [LEN_W-1:0]  d_len    = m_hdr[HD_LEN_LSB   +: LEN_W];
  wire [PORT_W-1:0] d_src    = m_hdr[HD_SRC_LSB   +: PORT_W];

  //--------------------------------------------------------------------------
  // Ky vong (theo so thu tu frame)
  //--------------------------------------------------------------------------
  reg [47:0] e_da [0:MAXF-1];  reg [47:0] e_sa  [0:MAXF-1];
  reg [15:0] e_et [0:MAXF-1];  reg        e_vl  [0:MAXF-1];
  reg        e_ar [0:MAXF-1];  reg        e_rq  [0:MAXF-1];  reg e_rp [0:MAXF-1];
  reg [47:0] e_sha[0:MAXF-1];  reg [31:0] e_spa [0:MAXF-1];
  reg [47:0] e_tha[0:MAXF-1];  reg [31:0] e_tpa [0:MAXF-1];
  integer    e_len[0:MAXF-1];  reg        e_err [0:MAXF-1];  reg e_hok[0:MAXF-1];

  integer errors = 0, n_sent = 0, n_recv = 0;
  integer src_gap_pct = 0, sink_stall_pct = 0;
  integer x_bc = 0, x_mc = 0, x_uc = 0, x_vl = 0, x_rq = 0, x_rp = 0;   // ky vong
  integer c_bc = 0, c_mc = 0, c_uc = 0, c_vl = 0, c_rq = 0, c_rp = 0;   // DUT
  integer i, k, kind;

  always @(negedge clk) s_tready = (urand(100) >= sink_stall_pct);

  always @(posedge clk) if (rst_n) begin
    c_bc = c_bc + stat_bcast;  c_mc = c_mc + stat_mcast;  c_uc = c_uc + stat_ucast;
    c_vl = c_vl + stat_vlan;   c_rq = c_rq + stat_arp_req; c_rp = c_rp + stat_arp_rep;
  end

  // Monitor descriptor
  always @(posedge clk) if (rst_n && m_hdr_valid) begin
    if (n_recv >= n_sent) begin
      errors = errors + 1; $display("ERROR: descriptor thua");
    end else begin
      k = n_recv;
      if (m_hdr_err !== e_err[k] || d_len !== e_len[k] || d_src !== PORT_ID) begin
        errors = errors + 1;
        $display("ERROR: frame %0d err/len/src = %b/%0d/%0d exp %b/%0d/%0d",
                 k, m_hdr_err, d_len, d_src, e_err[k], e_len[k], PORT_ID);
      end
      if (e_hok[k]) begin
        if (d_da !== e_da[k] || d_sa !== e_sa[k] || d_etype !== e_et[k] || d_vlan !== e_vl[k]) begin
          errors = errors + 1;
          $display("ERROR: frame %0d header: da=%h sa=%h et=%h vlan=%b | exp da=%h sa=%h et=%h vlan=%b",
                   k, d_da, d_sa, d_etype, d_vlan, e_da[k], e_sa[k], e_et[k], e_vl[k]);
        end
      end
      if (d_is_arp !== e_ar[k] || d_req !== e_rq[k] || d_rep !== e_rp[k]) begin
        errors = errors + 1;
        $display("ERROR: frame %0d arp/req/rep = %b%b%b exp %b%b%b",
                 k, d_is_arp, d_req, d_rep, e_ar[k], e_rq[k], e_rp[k]);
      end
      if (e_ar[k] && (m_arp_sha !== e_sha[k] || m_arp_spa !== e_spa[k] ||
                      m_arp_tha !== e_tha[k] || m_arp_tpa !== e_tpa[k])) begin
        errors = errors + 1;
        $display("ERROR: frame %0d truong ARP sai: sha=%h spa=%h tha=%h tpa=%h", k,
                 m_arp_sha, m_arp_spa, m_arp_tha, m_arp_tpa);
      end
    end
    n_recv = n_recv + 1;
  end

  //--------------------------------------------------------------------------
  // Gui frame trong fbuf (dinh dang output cua axis_rx)
  //--------------------------------------------------------------------------
  task send_frame;
    input inject_err;
    integer nbeats, b, l, lsat;
    reg     err;
    begin
      lsat = (flen > MAX_FRAME_BYTES) ? MAX_FRAME_BYTES + 1 : flen;
      err  = inject_err || (flen < MIN_FRAME_BYTES) || (flen > MAX_FRAME_BYTES);
      ref_parse();
      k = n_sent;
      e_da[k] = ref_da;  e_sa[k] = ref_sa;  e_et[k] = ref_etype;  e_vl[k] = ref_vlan;
      e_ar[k] = ref_is_arp;  e_rq[k] = ref_arp_req;  e_rp[k] = ref_arp_rep;
      e_sha[k] = ref_sha; e_spa[k] = ref_spa; e_tha[k] = ref_tha; e_tpa[k] = ref_tpa;
      e_len[k] = lsat;  e_err[k] = err;  e_hok[k] = ref_hdr_ok;
      if (!err && ref_hdr_ok) begin
        if (ref_da == 48'hFFFFFFFFFFFF) x_bc = x_bc + 1;
        else if (ref_da[40])            x_mc = x_mc + 1;
        if (!ref_da[40])                x_uc = x_uc + 1;
        x_vl = x_vl + ref_vlan;
        x_rq = x_rq + ref_arp_req;
        x_rp = x_rp + ref_arp_rep;
      end
      n_sent = n_sent + 1;

      nbeats = (flen + KEEP_W - 1) / KEEP_W;
      for (b = 0; b < nbeats; b = b + 1) begin
        while (urand(100) < src_gap_pct) begin s_tvalid = 1'b0; @(negedge clk); end
        s_tdata = 0; s_tkeep = 0;
        for (l = 0; l < KEEP_W; l = l + 1)
          if (b*KEEP_W + l < flen) begin
            s_tdata[l*8 +: 8] = fbuf[b*KEEP_W + l];
            s_tkeep[l] = 1'b1;
          end
        s_tvalid = 1'b1;
        s_tlast  = (b == nbeats - 1);
        s_tuser  = s_tlast ? {lsat[LEN_W-1:0], err} : 0;
        #1;
        while (!s_tready) begin @(negedge clk); #1; end
        @(negedge clk);
      end
      s_tvalid = 1'b0; s_tlast = 1'b0; s_tuser = 0;
    end
  endtask

  task wait_drain;
    integer guard;
    begin
      guard = 0;
      while (n_recv != n_sent && guard < 10000) begin @(negedge clk); guard = guard + 1; end
      repeat (4) @(negedge clk);
      if (n_recv != n_sent) begin errors = errors + 1; $display("ERROR: sent=%0d desc=%0d", n_sent, n_recv); end
    end
  endtask

  //--------------------------------------------------------------------------
  // Frame mau
  //--------------------------------------------------------------------------
  task mk_ipv4;
    input [47:0] da;
    input        vlan;
    input integer len;
    begin
      eth_begin(da, rand_mac_ucast(0), vlan, $random, 16'h0800);
      eth_rand_bytes(len - flen);
    end
  endtask

  task mk_arp;
    input        vlan;
    input [15:0] oper;
    begin
      if (oper == 16'h0001)        // Request: DA broadcast, THA = 0
        eth_begin(48'hFFFFFFFFFFFF, rand_mac_ucast(0), vlan, $random, 16'h0806);
      else                         // Reply: DA unicast
        eth_begin(rand_mac_ucast(0), rand_mac_ucast(0), vlan, $random, 16'h0806);
      eth_arp(16'h0001, 16'h0800, 8'd6, 8'd4, oper, rand_mac_ucast(0), $random,
              (oper == 16'h0001) ? 48'h0 : rand_mac_ucast(0), $random);
      eth_pad(60);
    end
  endtask

  // Frame ngau nhien cho phase [7]
  task mk_random;
    integer r;
    reg [47:0] da;
    reg [31:0] rnd;
    begin
      r = urand(4);
      rnd = $random;
      da = (r == 0) ? 48'hFFFFFFFFFFFF :
           (r == 1) ? {24'h01005E, 1'b0, rnd[22:0]} :
           (r == 2) ? 48'h0180C2000000 : rand_mac_ucast(0);
      case (urand(6))
        0, 1: mk_ipv4(da, urand(3) == 0, rand_len(60, 1518));
        2:    mk_arp(urand(3) == 0, 16'h0001);
        3:    mk_arp(urand(3) == 0, 16'h0002);
        4: begin                                   // ARP sai dinh dang
          eth_begin(da, rand_mac_ucast(0), urand(2), $random, 16'h0806);
          eth_arp(urand(2) ? 16'h0001 : 16'h0006, urand(2) ? 16'h0800 : 16'h86DD,
                  urand(2) ? 8'd6 : 8'd8, 8'd4, urand(4), {$random, $random}, $random,
                  {$random, $random}, $random);
          eth_pad(60);
        end
        default: begin                              // EtherType khac
          eth_begin(da, rand_mac_ucast(0), urand(2), $random, 16'h86DD);
          eth_rand_bytes(rand_len(60, 1518) - flen);
        end
      endcase
    end
  endtask

  initial begin
    repeat (5) @(negedge clk);
    rst_n = 1'b1;
    @(negedge clk);

    $display("[1] Unicast / broadcast / multicast / link-local (khong tag)");
    mk_ipv4(48'h001122334455, 0, 60);   send_frame(0);
    mk_ipv4(48'hFFFFFFFFFFFF, 0, 64);   send_frame(0);
    mk_ipv4(48'h01005E000001, 0, 61);   send_frame(0);
    mk_ipv4(48'h0180C2000000, 0, 62);   send_frame(0);
    mk_ipv4(48'h3333FF000001, 0, 1518); send_frame(0);
    wait_drain();

    $display("[2] Frame co tag 802.1Q");
    mk_ipv4(48'h00AABBCCDDEE, 1, 64);   send_frame(0);
    mk_ipv4(48'hFFFFFFFFFFFF, 1, 1518); send_frame(0);
    wait_drain();

    $display("[3] ARP Request / Reply, co va khong tag");
    for (i = 0; i < 8; i = i + 1) begin
      mk_arp(i[1], (i[0]) ? 16'h0002 : 16'h0001);
      send_frame(0);
    end
    wait_drain();

    $display("[4] ARP sai dinh dang / bi cat");
    eth_begin(48'hFFFFFFFFFFFF, 48'h020000000001, 0, 0, 16'h0806);   // HTYPE sai
    eth_arp(16'h0006, 16'h0800, 6, 4, 1, 48'h1, 32'h1, 48'h0, 32'h2); eth_pad(60); send_frame(0);
    eth_begin(48'hFFFFFFFFFFFF, 48'h020000000001, 0, 0, 16'h0806);   // PTYPE IPv6
    eth_arp(16'h0001, 16'h86DD, 6, 4, 1, 48'h1, 32'h1, 48'h0, 32'h2); eth_pad(60); send_frame(0);
    eth_begin(48'hFFFFFFFFFFFF, 48'h020000000001, 1, 7, 16'h0806);   // HLEN sai, co tag
    eth_arp(16'h0001, 16'h0800, 8, 4, 1, 48'h1, 32'h1, 48'h0, 32'h2); eth_pad(60); send_frame(0);
    eth_begin(48'h020000000002, 48'h020000000001, 0, 0, 16'h0806);   // OPER = 3 (RARP)
    eth_arp(16'h0001, 16'h0800, 6, 4, 3, 48'h1, 32'h1, 48'h0, 32'h2); eth_pad(60); send_frame(0);
    eth_begin(48'hFFFFFFFFFFFF, 48'h020000000001, 0, 0, 16'h0806);   // ARP cat o 41 byte
    eth_arp(16'h0001, 16'h0800, 6, 4, 1, 48'h1, 32'h1, 48'h0, 32'h2); eth_truncate(41); send_frame(0);
    eth_begin(48'hFFFFFFFFFFFF, 48'h020000000001, 1, 0, 16'h0806);   // co tag, cat o 45 byte
    eth_arp(16'h0001, 16'h0800, 6, 4, 1, 48'h1, 32'h1, 48'h0, 32'h2); eth_truncate(45); send_frame(0);
    // ARP vua du 28 byte: TPA nam o beat TLAST (frame runt -> err, nhung van nhan dien ARP)
    eth_begin(48'hFFFFFFFFFFFF, 48'h020000000001, 0, 0, 16'h0806);   // 42 byte, khong tag
    eth_arp(16'h0001, 16'h0800, 6, 4, 1, 48'h0A0B0C0D0E0F, 32'hC0A80001, 48'h0, 32'hC0A800FE); send_frame(0);
    eth_begin(48'hFFFFFFFFFFFF, 48'h020000000001, 1, 5, 16'h0806);   // 46 byte, co tag
    eth_arp(16'h0001, 16'h0800, 6, 4, 2, 48'h0A0B0C0D0E0F, 32'hC0A80001, 48'h112233445566, 32'hC0A800FE); send_frame(0);
    wait_drain();

    $display("[5] Frame loi va frame ngan 1..17 byte");
    mk_ipv4(48'h001122334455, 0, 100); send_frame(1);
    mk_arp(0, 16'h0001);               send_frame(1);
    for (i = 1; i <= 17; i = i + 1) begin
      mk_ipv4(48'h001122334455, 0, 60); eth_truncate(i); send_frame(0);
    end
    wait_drain();

    $display("[6] Full rate: 40 frame 1..4 byte lien tiep, 40 frame 60 B lien tiep");
    src_gap_pct = 0; sink_stall_pct = 0;
    for (i = 0; i < 40; i = i + 1) begin
      mk_ipv4(48'h001122334455, 0, 60); eth_truncate(1 + (i % 4)); send_frame(0);
    end
    for (i = 0; i < 40; i = i + 1) begin
      if (i % 3 == 0) mk_arp(i[0], 16'h0001); else mk_ipv4(rand_mac_ucast(0), i[1], 60);
      send_frame(0);
    end
    wait_drain();

    $display("[7] 600 frame ngau nhien, TVALID gap 20%%, TREADY stall 40%%");
    src_gap_pct = 20; sink_stall_pct = 40;
    for (i = 0; i < 600; i = i + 1) begin
      mk_random();
      send_frame(urand(20) == 0);
    end
    wait_drain();

    $display("descriptors=%0d  bcast %0d/%0d mcast %0d/%0d ucast %0d/%0d vlan %0d/%0d arp_req %0d/%0d arp_rep %0d/%0d (dut/exp)",
             n_recv, c_bc, x_bc, c_mc, x_mc, c_uc, x_uc, c_vl, x_vl, c_rq, x_rq, c_rp, x_rp);
    if (c_bc != x_bc || c_mc != x_mc || c_uc != x_uc || c_vl != x_vl || c_rq != x_rq || c_rp != x_rp) begin
      errors = errors + 1; $display("ERROR: bo dem thong ke sai");
    end
    report("tb_ethernet_parser", errors);
    $finish;
  end

endmodule
