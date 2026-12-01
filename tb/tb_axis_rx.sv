//==============================================================================
// tb_axis_rx.sv
// Kiem tra axis_rx (8-bit -> 32-bit):
//  - Dong goi byte dung lane (byte dau o TDATA[7:0]), TKEEP dung o beat cuoi
//    cho moi do dai (len mod 4 = 0,1,2,3), lane khong hop le = 0.
//  - TLAST dung vi tri; TUSER = {len, err} o TLAST, = 0 o beat khac.
//  - Phat hien runt (<60), oversize (>1518), loi MAC (tuser input).
//  - TVALID gap ngau nhien phia vao, TREADY backpressure ngau nhien phia ra.
//  - Giao thuc AXIS tren output (axis_checker).
//==============================================================================
`timescale 1ns/1ps
module tb_axis_rx;
  import tb_pkg::*;
  import l2_switch_pkg::*;

  logic clk = 0, rst_n = 0;
  always #4 clk = ~clk;

  // DUT I/O
  logic [7:0]        s_tdata = '0;
  logic              s_tvalid = 0, s_tready, s_tlast = 0, s_tuser = 0;
  logic [DATA_W-1:0] m_tdata;
  logic [KEEP_W-1:0] m_tkeep;
  logic              m_tvalid, m_tready = 0, m_tlast;
  logic [LEN_W:0]    m_tuser;
  logic              stat_frame, stat_err_mac, stat_runt, stat_oversize;

  axis_rx dut (
    .clk, .rst_n,
    .s_axis_tdata(s_tdata), .s_axis_tvalid(s_tvalid), .s_axis_tready(s_tready),
    .s_axis_tlast(s_tlast), .s_axis_tuser(s_tuser),
    .m_axis_tdata(m_tdata), .m_axis_tkeep(m_tkeep), .m_axis_tvalid(m_tvalid),
    .m_axis_tready(m_tready), .m_axis_tlast(m_tlast), .m_axis_tuser(m_tuser),
    .stat_frame, .stat_err_mac, .stat_runt, .stat_oversize);

  int chk_err;
  axis_checker #(.DATA_W(DATA_W), .USER_W(LEN_W+1), .CHECK_KEEP(1), .NAME("axis_rx_out")) chk (
    .clk, .rst_n, .tdata(m_tdata), .tkeep(m_tkeep), .tvalid(m_tvalid), .tready(m_tready),
    .tlast(m_tlast), .tuser(m_tuser), .errors(chk_err));

  //--------------------------------------------------------------------------
  // Scoreboard
  //--------------------------------------------------------------------------
  typedef struct {
    bytes_t data;
    bit     err;
    int     len;
  } exp_t;

  exp_t   exp_q[$];
  bytes_t rx_bytes;
  int errors = 0, n_sent = 0, n_recv = 0;
  int n_stat_frame = 0, n_stat_err = 0, n_stat_runt = 0, n_stat_over = 0;
  int exp_err_mac = 0, exp_runt = 0, exp_over = 0;
  int src_gap_pct = 0, sink_stall_pct = 0;

  always @(negedge clk) m_tready = ($urandom_range(99) >= sink_stall_pct);

  always @(posedge clk) if (rst_n) begin
    n_stat_frame += stat_frame;
    n_stat_err   += stat_err_mac;
    n_stat_runt  += stat_runt;
    n_stat_over  += stat_oversize;
  end

  // Monitor: tai tao byte tu TDATA/TKEEP
  always @(posedge clk) if (rst_n && m_tvalid && m_tready) begin
    for (int i = 0; i < KEEP_W; i++)
      if (m_tkeep[i]) rx_bytes.push_back(m_tdata[i*8 +: 8]);
    if (!m_tlast && m_tuser != '0) begin
      errors++; $display("ERROR: TUSER != 0 o beat khong phai TLAST");
    end
    if (m_tlast) begin
      exp_t e;
      if (exp_q.size() == 0) begin
        errors++; $display("ERROR: nhan frame khong mong doi");
      end else begin
        e = exp_q.pop_front();
        if (!bytes_equal(rx_bytes, e.data)) begin
          errors++;
          $display("ERROR: frame %0d noi dung sai (len exp %0d got %0d)", n_recv, e.data.size(), rx_bytes.size());
        end
        if (m_tuser[0] !== e.err) begin
          errors++; $display("ERROR: frame %0d err=%b exp %b (len %0d)", n_recv, m_tuser[0], e.err, e.len);
        end
        if (int'(m_tuser[LEN_W:1]) != e.len) begin
          errors++; $display("ERROR: frame %0d len=%0d exp %0d", n_recv, m_tuser[LEN_W:1], e.len);
        end
      end
      rx_bytes.delete();
      n_recv++;
    end
  end

  //--------------------------------------------------------------------------
  // Source BFM (8-bit), stimulus o canh xuong
  //--------------------------------------------------------------------------
  task automatic send_frame(bytes_t f, bit mac_err);
    exp_t e;
    int   len_sat;
    len_sat = (f.size() > MAX_FRAME_BYTES) ? MAX_FRAME_BYTES + 1 : f.size();
    e.data = f;
    e.len  = len_sat;
    e.err  = mac_err || (f.size() < MIN_FRAME_BYTES) || (f.size() > MAX_FRAME_BYTES);
    exp_q.push_back(e);
    exp_err_mac += mac_err;
    exp_runt    += (f.size() < MIN_FRAME_BYTES);
    exp_over    += (f.size() > MAX_FRAME_BYTES);

    foreach (f[i]) begin
      while ($urandom_range(99) < src_gap_pct) begin
        s_tvalid = 0; @(negedge clk);
      end
      s_tvalid = 1;
      s_tdata  = f[i];
      s_tlast  = (i == f.size() - 1);
      s_tuser  = s_tlast && mac_err;
      #1;
      while (!s_tready) begin @(negedge clk); #1; end
      @(negedge clk);
    end
    s_tvalid = 0; s_tlast = 0; s_tuser = 0;
    n_sent++;
  endtask

  task automatic wait_drain();
    int guard = 0;
    while (n_recv != n_sent && guard < 200000) begin @(negedge clk); guard++; end
    if (n_recv != n_sent) begin errors++; $display("ERROR: sent=%0d recv=%0d", n_sent, n_recv); end
  endtask

  // Tat ca do dai bien + mod 4
  int edge_lens[] = '{1, 2, 3, 4, 5, 13, 14, 15, 58, 59, 60, 61, 62, 63, 64, 65,
                      127, 128, 129, 1513, 1514, 1515, 1516, 1517, 1518, 1519, 1520, 1600};

  initial begin
    repeat (5) @(negedge clk);
    rst_n = 1;
    @(negedge clk);

    $display("[1] Do dai bien, khong gap/stall");
    foreach (edge_lens[i]) send_frame(make_id_frame(i, edge_lens[i]), 0);
    wait_drain();

    $display("[2] Do dai bien, TVALID gap 30%%, TREADY stall 50%%");
    src_gap_pct = 30; sink_stall_pct = 50;
    foreach (edge_lens[i]) send_frame(make_id_frame(100 + i, edge_lens[i]), 0);
    wait_drain();

    $display("[3] 300 frame ngau nhien 60..1518, 10%% loi MAC, stall 70%%");
    src_gap_pct = 10; sink_stall_pct = 70;
    for (int i = 0; i < 300; i++)
      send_frame(make_id_frame(1000 + i, rand_len(MIN_FRAME_BYTES, MAX_FRAME_BYTES)),
                 ($urandom_range(9) == 0));
    wait_drain();

    $display("[4] Frame ngan lien tiep (1..8 byte), full rate");
    src_gap_pct = 0; sink_stall_pct = 0;
    for (int i = 0; i < 64; i++) send_frame(make_id_frame(2000 + i, 1 + (i % 8)), 0);
    wait_drain();

    repeat (5) @(negedge clk);
    if (n_stat_frame != n_sent) begin errors++; $display("ERROR: stat_frame=%0d sent=%0d", n_stat_frame, n_sent); end
    if (n_stat_err  != exp_err_mac) begin errors++; $display("ERROR: stat_err_mac=%0d exp %0d", n_stat_err, exp_err_mac); end
    if (n_stat_runt != exp_runt) begin errors++; $display("ERROR: stat_runt=%0d exp %0d", n_stat_runt, exp_runt); end
    if (n_stat_over != exp_over) begin errors++; $display("ERROR: stat_oversize=%0d exp %0d", n_stat_over, exp_over); end

    errors += chk_err;
    $display("frames=%0d mac_err=%0d/%0d runt=%0d/%0d oversize=%0d/%0d (dut/exp)", n_recv, n_stat_err, exp_err_mac, n_stat_runt, exp_runt, n_stat_over, exp_over);
    report("tb_axis_rx", errors);
    $finish;
  end

endmodule
