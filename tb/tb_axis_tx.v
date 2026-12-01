//==============================================================================
// tb_axis_tx.v
// Kiem tra axis_tx (32-bit -> 8-bit):
//  - Tach byte theo TKEEP cho moi do dai (mod 4 = 0..3), TLAST o byte cuoi.
//  - TUSER (abort) chi xuat hien o byte cuoi.
//  - Backpressure ngau nhien ca 2 phia, giao thuc AXIS ca input va output.
//  - Khi upstream khong ngat quang va TEMAC luon san sang: luong byte lien tuc,
//    khong co chu ky TVALID=0 trong frame (dieu kien tranh underrun TEMAC).
//==============================================================================
`timescale 1ns/1ps
module tb_axis_tx;

  `include "l2_switch_params.vh"
  `include "tb_utils.vh"

  reg clk = 1'b0, rst_n = 1'b0;
  always #4 clk = ~clk;

  reg  [DATA_W-1:0] s_tdata = 0;
  reg  [KEEP_W-1:0] s_tkeep = 0;
  reg               s_tvalid = 0, s_tlast = 0;
  reg  [0:0]        s_tuser = 0;
  wire              s_tready;
  wire [7:0]        m_tdata;
  wire              m_tvalid, m_tlast;
  reg               m_tready = 0;
  wire [0:0]        m_tuser;

  axis_tx #(.USER_W(1)) dut (
    .clk(clk), .rst_n(rst_n),
    .s_axis_tdata(s_tdata), .s_axis_tkeep(s_tkeep), .s_axis_tvalid(s_tvalid),
    .s_axis_tready(s_tready), .s_axis_tlast(s_tlast), .s_axis_tuser(s_tuser),
    .m_axis_tdata(m_tdata), .m_axis_tvalid(m_tvalid), .m_axis_tready(m_tready),
    .m_axis_tlast(m_tlast), .m_axis_tuser(m_tuser));

  wire [31:0] chk_in_err, chk_out_err;
  axis_checker #(.DATA_W(DATA_W), .USER_W(1), .CHECK_KEEP(1), .NAME("axis_tx_in")) chk_in (
    .clk(clk), .rst_n(rst_n), .tdata(s_tdata), .tkeep(s_tkeep), .tvalid(s_tvalid),
    .tready(s_tready), .tlast(s_tlast), .tuser(s_tuser), .errors(chk_in_err));
  axis_checker #(.DATA_W(8), .USER_W(1), .CHECK_KEEP(0), .NAME("axis_tx_out")) chk_out (
    .clk(clk), .rst_n(rst_n), .tdata(m_tdata), .tkeep(1'b1), .tvalid(m_tvalid),
    .tready(m_tready), .tlast(m_tlast), .tuser(m_tuser), .errors(chk_out_err));

  integer exp_id    [0:1023];
  integer exp_size  [0:1023];
  reg     exp_abort [0:1023];

  integer errors = 0, n_sent = 0, n_recv = 0;
  integer rx_pos = 0, rx_bad = 0;
  integer src_gap_pct = 0, sink_stall_pct = 0;
  reg     check_continuous = 1'b0;
  reg     in_frame = 1'b0;
  integer n_bubbles = 0;
  integer i, len;

  always @(negedge clk) m_tready = (urand(100) >= sink_stall_pct);

  // Monitor output 8-bit
  always @(posedge clk) if (rst_n) begin
    if (check_continuous && in_frame && !m_tvalid) n_bubbles = n_bubbles + 1;
    if (m_tvalid && m_tready) begin
      if (m_tdata !== frame_byte(exp_id[n_recv], rx_pos)) rx_bad = rx_bad + 1;
      rx_pos = rx_pos + 1;
      if (!m_tlast && m_tuser) begin errors = errors + 1; $display("ERROR: TUSER o byte khong phai cuoi"); end
      in_frame = !m_tlast;
      if (m_tlast) begin
        if (n_recv >= n_sent) begin
          errors = errors + 1; $display("ERROR: frame khong mong doi");
        end else begin
          if (rx_bad != 0 || rx_pos != exp_size[n_recv]) begin
            errors = errors + 1;
            $display("ERROR: frame %0d sai (len exp %0d got %0d, %0d byte sai)", n_recv, exp_size[n_recv], rx_pos, rx_bad);
          end
          if (m_tuser[0] !== exp_abort[n_recv]) begin
            errors = errors + 1; $display("ERROR: frame %0d tuser=%b exp %b", n_recv, m_tuser, exp_abort[n_recv]);
          end
        end
        rx_pos = 0; rx_bad = 0;
        n_recv = n_recv + 1;
      end
    end
  end

  // Source 32-bit: dong goi frame thanh beat, lane khong dung = 0
  task send_frame;
    input integer id;
    input integer flen;
    input         abort;
    integer nbeats, b, l;
    begin
      exp_id[n_sent] = id; exp_size[n_sent] = flen; exp_abort[n_sent] = abort;
      n_sent = n_sent + 1;
      nbeats = (flen + KEEP_W - 1) / KEEP_W;
      for (b = 0; b < nbeats; b = b + 1) begin
        while (urand(100) < src_gap_pct) begin s_tvalid = 1'b0; @(negedge clk); end
        s_tdata = 0; s_tkeep = 0;
        for (l = 0; l < KEEP_W; l = l + 1)
          if (b*KEEP_W + l < flen) begin
            s_tdata[l*8 +: 8] = frame_byte(id, b*KEEP_W + l);
            s_tkeep[l]        = 1'b1;
          end
        s_tvalid = 1'b1;
        s_tlast  = (b == nbeats - 1);
        s_tuser  = s_tlast && abort;
        #1;
        while (!s_tready) begin @(negedge clk); #1; end
        @(negedge clk);
      end
      s_tvalid = 1'b0; s_tlast = 1'b0; s_tuser = 1'b0;
    end
  endtask

  task wait_drain;
    integer guard;
    begin
      guard = 0;
      while (n_recv != n_sent && guard < 200000) begin @(negedge clk); guard = guard + 1; end
      if (n_recv != n_sent) begin errors = errors + 1; $display("ERROR: sent=%0d recv=%0d", n_sent, n_recv); end
    end
  endtask

  initial begin
    repeat (5) @(negedge clk);
    rst_n = 1'b1;
    @(negedge clk);

    $display("[1] Do dai 1..64 (moi gia tri mod 4), khong gap/stall, kiem tra lien tuc");
    check_continuous = 1'b1;
    for (len = 1; len <= 64; len = len + 1) send_frame(len, len, 1'b0);
    for (i = 0; i < 20; i = i + 1) send_frame(100 + i, rand_len(60, 1518), 1'b0);
    wait_drain();
    check_continuous = 1'b0;
    if (n_bubbles != 0) begin errors = errors + 1; $display("ERROR: %0d chu ky TVALID=0 giua frame", n_bubbles); end
    else $display("    luong byte lien tuc: 0 bubble trong frame");

    $display("[2] 300 frame ngau nhien, TVALID gap 30%%, TREADY stall 40%%, 10%% abort");
    src_gap_pct = 30; sink_stall_pct = 40;
    for (i = 0; i < 300; i = i + 1)
      send_frame(1000 + i, rand_len(1, 1518), (urand(10) == 0));
    wait_drain();

    $display("[3] Backpressure nang: TREADY stall 90%%");
    src_gap_pct = 0; sink_stall_pct = 90;
    for (i = 0; i < 50; i = i + 1) send_frame(2000 + i, rand_len(60, 300), 1'b0);
    wait_drain();

    errors = errors + chk_in_err + chk_out_err;
    $display("frames sent=%0d recv=%0d", n_sent, n_recv);
    report("tb_axis_tx", errors);
    $finish;
  end

endmodule
