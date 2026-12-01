//==============================================================================
// tb_axis_tx.sv
// Kiem tra axis_tx (32-bit -> 8-bit):
//  - Tach byte theo TKEEP cho moi do dai (mod 4 = 0..3), TLAST o byte cuoi.
//  - TUSER (abort) chi xuat hien o byte cuoi.
//  - Backpressure ngau nhien ca 2 phia, giao thuc AXIS ca input va output.
//  - Khi upstream khong ngat quang va TEMAC luon san sang: luong byte lien tuc,
//    khong co chu ky TVALID=0 trong frame (dieu kien tranh underrun TEMAC).
//==============================================================================
`timescale 1ns/1ps
module tb_axis_tx;
  import tb_pkg::*;
  import l2_switch_pkg::*;

  logic clk = 0, rst_n = 0;
  always #4 clk = ~clk;

  logic [DATA_W-1:0] s_tdata = '0;
  logic [KEEP_W-1:0] s_tkeep = '0;
  logic              s_tvalid = 0, s_tready, s_tlast = 0;
  logic [0:0]        s_tuser = '0;
  logic [7:0]        m_tdata;
  logic              m_tvalid, m_tready = 0, m_tlast;
  logic [0:0]        m_tuser;

  axis_tx #(.USER_W(1)) dut (
    .clk, .rst_n,
    .s_axis_tdata(s_tdata), .s_axis_tkeep(s_tkeep), .s_axis_tvalid(s_tvalid),
    .s_axis_tready(s_tready), .s_axis_tlast(s_tlast), .s_axis_tuser(s_tuser),
    .m_axis_tdata(m_tdata), .m_axis_tvalid(m_tvalid), .m_axis_tready(m_tready),
    .m_axis_tlast(m_tlast), .m_axis_tuser(m_tuser));

  int chk_in_err, chk_out_err;
  axis_checker #(.DATA_W(DATA_W), .USER_W(1), .CHECK_KEEP(1), .NAME("axis_tx_in")) chk_in (
    .clk, .rst_n, .tdata(s_tdata), .tkeep(s_tkeep), .tvalid(s_tvalid), .tready(s_tready),
    .tlast(s_tlast), .tuser(s_tuser), .errors(chk_in_err));
  axis_checker #(.DATA_W(8), .USER_W(1), .CHECK_KEEP(0), .NAME("axis_tx_out")) chk_out (
    .clk, .rst_n, .tdata(m_tdata), .tkeep(1'b1), .tvalid(m_tvalid), .tready(m_tready),
    .tlast(m_tlast), .tuser(m_tuser), .errors(chk_out_err));

  typedef struct { bytes_t data; bit abort; } exp_t;
  exp_t   exp_q[$];
  bytes_t rx_bytes;
  int errors = 0, n_sent = 0, n_recv = 0;
  int src_gap_pct = 0, sink_stall_pct = 0;
  bit check_continuous = 0;
  bit in_frame = 0;
  int n_bubbles = 0;

  always @(negedge clk) m_tready = ($urandom_range(99) >= sink_stall_pct);

  // Monitor output 8-bit
  always @(posedge clk) if (rst_n) begin
    if (check_continuous && in_frame && !m_tvalid) n_bubbles++;
    if (m_tvalid && m_tready) begin
      rx_bytes.push_back(m_tdata);
      if (!m_tlast && m_tuser) begin errors++; $display("ERROR: TUSER o byte khong phai cuoi"); end
      in_frame = !m_tlast;
      if (m_tlast) begin
        exp_t e;
        if (exp_q.size() == 0) begin
          errors++; $display("ERROR: frame khong mong doi");
        end else begin
          e = exp_q.pop_front();
          if (!bytes_equal(rx_bytes, e.data)) begin
            errors++; $display("ERROR: frame %0d sai (len exp %0d got %0d)", n_recv, e.data.size(), rx_bytes.size());
          end
          if (m_tuser[0] !== e.abort) begin
            errors++; $display("ERROR: frame %0d tuser=%b exp %b", n_recv, m_tuser, e.abort);
          end
        end
        rx_bytes.delete();
        n_recv++;
      end
    end
  end

  // Source 32-bit: dong goi frame thanh beat, lane khong dung = 0
  task automatic send_frame(bytes_t f, bit abort);
    int nbeats = (f.size() + KEEP_W - 1) / KEEP_W;
    exp_t e;
    e.data = f; e.abort = abort;
    exp_q.push_back(e);
    for (int b = 0; b < nbeats; b++) begin
      while ($urandom_range(99) < src_gap_pct) begin s_tvalid = 0; @(negedge clk); end
      s_tdata = '0; s_tkeep = '0;
      for (int l = 0; l < KEEP_W; l++)
        if (b*KEEP_W + l < f.size()) begin
          s_tdata[l*8 +: 8] = f[b*KEEP_W + l];
          s_tkeep[l]        = 1'b1;
        end
      s_tvalid = 1;
      s_tlast  = (b == nbeats - 1);
      s_tuser  = s_tlast && abort;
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

  initial begin
    repeat (5) @(negedge clk);
    rst_n = 1;
    @(negedge clk);

    $display("[1] Do dai 1..64 (moi gia tri mod 4), khong gap/stall, kiem tra lien tuc");
    check_continuous = 1;
    for (int len = 1; len <= 64; len++) send_frame(make_id_frame(len, len), 0);
    for (int i = 0; i < 20; i++) send_frame(make_id_frame(100 + i, rand_len(60, 1518)), 0);
    wait_drain();
    check_continuous = 0;
    if (n_bubbles != 0) begin errors++; $display("ERROR: %0d chu ky TVALID=0 giua frame", n_bubbles); end
    else $display("    luong byte lien tuc: 0 bubble trong frame");

    $display("[2] 300 frame ngau nhien, TVALID gap 30%%, TREADY stall 40%%, 10%% abort");
    src_gap_pct = 30; sink_stall_pct = 40;
    for (int i = 0; i < 300; i++)
      send_frame(make_id_frame(1000 + i, rand_len(1, 1518)), ($urandom_range(9) == 0));
    wait_drain();

    $display("[3] Backpressure nang: TREADY stall 90%%");
    src_gap_pct = 0; sink_stall_pct = 90;
    for (int i = 0; i < 50; i++) send_frame(make_id_frame(2000 + i, rand_len(60, 300)), 0);
    wait_drain();

    errors += chk_in_err + chk_out_err;
    $display("frames sent=%0d recv=%0d", n_sent, n_recv);
    report("tb_axis_tx", errors);
    $finish;
  end

endmodule
