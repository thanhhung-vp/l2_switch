//==============================================================================
// tb_axis_skid_buffer.v
// Kiem tra: thu tu & toan ven du lieu, khong mat beat khi TREADY=0,
// throughput 1 beat/chu ky khi khong co backpressure, giao thuc AXIS.
// Beat thu n mang: tdata = n, tkeep = n[3:0], tlast = (n%7==6), tuser = n[0].
//==============================================================================
`timescale 1ns/1ps
module tb_axis_skid_buffer;

  `include "tb_utils.vh"

  localparam DATA_W = 32;
  localparam KEEP_W = 4;
  localparam USER_W = 1;

  reg clk = 1'b0, rst_n = 1'b0;
  always #4 clk = ~clk;

  reg  [DATA_W-1:0] s_tdata = 0;
  reg  [KEEP_W-1:0] s_tkeep = 0;
  reg               s_tlast = 0;
  reg  [USER_W-1:0] s_tuser = 0;
  reg               s_tvalid = 0;
  wire              s_tready;
  wire [DATA_W-1:0] m_tdata;
  wire [KEEP_W-1:0] m_tkeep;
  wire              m_tlast;
  wire [USER_W-1:0] m_tuser;
  wire              m_tvalid;
  reg               m_tready = 0;

  axis_skid_buffer #(.DATA_W(DATA_W), .KEEP_W(KEEP_W), .USER_W(USER_W)) dut (
    .clk(clk), .rst_n(rst_n),
    .s_axis_tdata(s_tdata), .s_axis_tkeep(s_tkeep), .s_axis_tlast(s_tlast),
    .s_axis_tuser(s_tuser), .s_axis_tvalid(s_tvalid), .s_axis_tready(s_tready),
    .m_axis_tdata(m_tdata), .m_axis_tkeep(m_tkeep), .m_axis_tlast(m_tlast),
    .m_axis_tuser(m_tuser), .m_axis_tvalid(m_tvalid), .m_axis_tready(m_tready));

  wire [31:0] chk_in_err, chk_out_err;
  axis_checker #(.DATA_W(DATA_W), .USER_W(USER_W), .CHECK_KEEP(0), .NAME("skid_in")) chk_in (
    .clk(clk), .rst_n(rst_n), .tdata(s_tdata), .tkeep(s_tkeep), .tvalid(s_tvalid),
    .tready(s_tready), .tlast(s_tlast), .tuser(s_tuser), .errors(chk_in_err));
  axis_checker #(.DATA_W(DATA_W), .USER_W(USER_W), .CHECK_KEEP(0), .NAME("skid_out")) chk_out (
    .clk(clk), .rst_n(rst_n), .tdata(m_tdata), .tkeep(m_tkeep), .tvalid(m_tvalid),
    .tready(m_tready), .tlast(m_tlast), .tuser(m_tuser), .errors(chk_out_err));

  integer errors = 0;
  integer sink_stall_pct = 0;     // % chu ky m_tready = 0
  integer n_sent = 0, n_recv = 0;
  time    first_t = 0, last_t = 0;     // do bang $time: khong phu thuoc thu tu always
  integer i, base;

  // Sink: TREADY ngau nhien (doi o canh xuong)
  always @(negedge clk)
    m_tready = (urand(100) >= sink_stall_pct);

  // Monitor: beat thu n phai mang gia tri n
  always @(posedge clk) begin
    if (rst_n && m_tvalid && m_tready) begin
      if (m_tdata !== n_recv || m_tlast !== (n_recv % 7 == 6) ||
          m_tuser !== n_recv[0] || m_tkeep !== n_recv[3:0]) begin
        errors = errors + 1;
        $display("ERROR: beat %0d sai: data=%0d last=%b", n_recv, m_tdata, m_tlast);
      end
      if (n_recv == base) first_t = $time;
      last_t = $time;
      n_recv = n_recv + 1;
    end
  end

  // Source: gui n beat, khoang trong TVALID ngau nhien gap_pct %
  task send;
    input integer n;
    input integer gap_pct;
    integer k;
    begin
      @(negedge clk);
      for (k = 0; k < n; k = k + 1) begin
        while (urand(100) < gap_pct) begin
          s_tvalid = 1'b0;
          @(negedge clk);
        end
        s_tvalid = 1'b1;
        s_tdata  = n_sent;
        s_tkeep  = n_sent[3:0];
        s_tlast  = (n_sent % 7 == 6);
        s_tuser  = n_sent[0];
        #1;
        while (!s_tready) begin @(negedge clk); #1; end
        @(negedge clk);             // handshake da xay ra o canh len vua qua
        n_sent = n_sent + 1;
      end
      s_tvalid = 1'b0;
    end
  endtask

  task wait_drain;
    integer guard;
    begin
      guard = 0;
      while (n_recv != n_sent && guard < 100000) begin @(negedge clk); guard = guard + 1; end
      if (n_recv != n_sent) begin
        errors = errors + 1;
        $display("ERROR: Mat beat: sent=%0d recv=%0d", n_sent, n_recv);
      end
    end
  endtask

  initial begin
    base = -1;
    repeat (5) @(negedge clk);
    rst_n = 1'b1;
    repeat (2) @(negedge clk);

    $display("[1] Throughput: khong gap, khong stall");
    sink_stall_pct = 0;
    base = n_recv;
    send(1000, 0);
    wait_drain();
    if ((last_t - first_t) / 8 != 999) begin
      errors = errors + 1;
      $display("ERROR: 1000 beat ton %0d chu ky (mong doi 1000)", (last_t - first_t) / 8 + 1);
    end else
      $display("    1000 beats / %0d cycles", (last_t - first_t) / 8 + 1);
    base = -1;

    $display("[2] TVALID gap 30%% / TREADY stall 30%%");
    sink_stall_pct = 30;
    send(5000, 30);
    wait_drain();

    $display("[3] Backpressure nang: TREADY stall 85%%, source full rate");
    sink_stall_pct = 85;
    send(3000, 0);
    wait_drain();

    $display("[4] TREADY 50%%, TVALID gap 10%%");
    sink_stall_pct = 50;
    send(3000, 10);
    wait_drain();

    errors = errors + chk_in_err + chk_out_err;
    $display("Sent=%0d Recv=%0d", n_sent, n_recv);
    report("tb_axis_skid_buffer", errors);
    $finish;
  end

endmodule
