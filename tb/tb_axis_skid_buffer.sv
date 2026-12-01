//==============================================================================
// tb_axis_skid_buffer.sv
// Kiem tra: thu tu & toan ven du lieu, khong mat beat khi TREADY=0,
// throughput 1 beat/chu ky khi khong co backpressure, giao thuc AXIS.
//==============================================================================
`timescale 1ns/1ps
module tb_axis_skid_buffer;
  import tb_pkg::*;

  localparam int DATA_W = 32;
  localparam int KEEP_W = 4;
  localparam int USER_W = 1;

  logic clk = 0, rst_n = 0;
  always #4 clk = ~clk;

  logic [DATA_W-1:0] s_tdata, m_tdata;
  logic [KEEP_W-1:0] s_tkeep, m_tkeep;
  logic              s_tlast, m_tlast;
  logic [USER_W-1:0] s_tuser, m_tuser;
  logic              s_tvalid = 0, s_tready;
  logic              m_tvalid, m_tready = 0;

  axis_skid_buffer #(.DATA_W(DATA_W), .KEEP_W(KEEP_W), .USER_W(USER_W)) dut (
    .clk, .rst_n,
    .s_axis_tdata(s_tdata), .s_axis_tkeep(s_tkeep), .s_axis_tlast(s_tlast),
    .s_axis_tuser(s_tuser), .s_axis_tvalid(s_tvalid), .s_axis_tready(s_tready),
    .m_axis_tdata(m_tdata), .m_axis_tkeep(m_tkeep), .m_axis_tlast(m_tlast),
    .m_axis_tuser(m_tuser), .m_axis_tvalid(m_tvalid), .m_axis_tready(m_tready));

  int chk_in_err, chk_out_err;
  axis_checker #(.DATA_W(DATA_W), .USER_W(USER_W), .CHECK_KEEP(0), .NAME("skid_in")) chk_in (
    .clk, .rst_n, .tdata(s_tdata), .tkeep(s_tkeep), .tvalid(s_tvalid), .tready(s_tready),
    .tlast(s_tlast), .tuser(s_tuser), .errors(chk_in_err));
  axis_checker #(.DATA_W(DATA_W), .USER_W(USER_W), .CHECK_KEEP(0), .NAME("skid_out")) chk_out (
    .clk, .rst_n, .tdata(m_tdata), .tkeep(m_tkeep), .tvalid(m_tvalid), .tready(m_tready),
    .tlast(m_tlast), .tuser(m_tuser), .errors(chk_out_err));

  int errors = 0;
  int sink_stall_pct = 0;     // % chu ky m_tready = 0
  int n_sent = 0, n_recv = 0;
  longint cyc = 0, first_cyc, last_cyc;

  always @(posedge clk) cyc++;

  // Sink: TREADY ngau nhien (doi o canh xuong - xem quy uoc trong tb_pkg)
  always @(negedge clk)
    m_tready = ($urandom_range(99) >= sink_stall_pct);

  // Monitor: beat thu n phai mang gia tri n
  always @(posedge clk) begin
    if (rst_n && m_tvalid && m_tready) begin
      if (m_tdata !== DATA_W'(n_recv) || m_tlast !== (n_recv % 7 == 6) ||
          m_tuser !== USER_W'(n_recv & 1) || m_tkeep !== KEEP_W'(n_recv)) begin
        errors++;
        $display("ERROR: beat %0d sai: data=%0d last=%b", n_recv, m_tdata, m_tlast);
      end
      if (n_recv == 0 || cyc < first_cyc) first_cyc = cyc;
      last_cyc = cyc;
      n_recv++;
    end
  end

  // Source: gui n beat, khoang trong TVALID ngau nhien gap_pct %.
  // Stimulus doi o canh xuong; TREADY lay mau sau canh xuong 1 ns (on dinh
  // den canh len) -> biet chac handshake co xay ra o canh len ke tiep hay khong.
  task automatic send(int n, int gap_pct);
    @(negedge clk);
    for (int i = 0; i < n; i++) begin
      while ($urandom_range(99) < gap_pct) begin
        s_tvalid = 1'b0;
        @(negedge clk);
      end
      s_tvalid = 1'b1;
      s_tdata  = DATA_W'(n_sent);
      s_tkeep  = KEEP_W'(n_sent);
      s_tlast  = (n_sent % 7 == 6);
      s_tuser  = USER_W'(n_sent & 1);
      #1;
      while (!s_tready) begin @(negedge clk); #1; end
      @(negedge clk);              // handshake da xay ra o canh len vua qua
      n_sent++;
    end
    s_tvalid = 1'b0;
  endtask

  task automatic wait_drain();
    int guard = 0;
    while (n_recv != n_sent && guard < 100000) begin @(posedge clk); guard++; end
    if (n_recv != n_sent) begin errors++; $display("ERROR: Mat beat: sent=%0d recv=%0d", n_sent, n_recv); end
  endtask

  initial begin
    repeat (5) @(negedge clk);
    rst_n = 1'b1;
    repeat (2) @(posedge clk);

    // 1) Throughput: khong gap, khong stall -> N beat trong N chu ky
    $display("[1] Throughput test");
    sink_stall_pct = 0;
    @(posedge clk);
    first_cyc = cyc + 1000000;
    begin
      int base = n_recv;
      send(1000, 0);
      wait_drain();
      if (last_cyc - first_cyc != 999) begin
        errors++;
        $display("ERROR: Throughput: 1000 beat ton %0d chu ky (mong doi 1000)", last_cyc - first_cyc + 1);
      end else $display("    1000 beats / %0d cycles", last_cyc - first_cyc + 1);
      if (n_recv - base != 1000) errors++;
    end

    // 2) Random valid + random ready
    $display("[2] Random TVALID 30%% gap / TREADY 30%% stall");
    sink_stall_pct = 30;
    send(5000, 30);
    wait_drain();

    // 3) Backpressure nang
    $display("[3] Heavy backpressure: TREADY 85%% stall, source full rate");
    sink_stall_pct = 85;
    send(3000, 0);
    wait_drain();

    // 4) Backpressure dao lien tuc (ready toggle moi chu ky)
    $display("[4] TREADY toggle 50%%");
    sink_stall_pct = 50;
    send(3000, 10);
    wait_drain();

    errors += chk_in_err + chk_out_err;
    $display("Sent=%0d Recv=%0d", n_sent, n_recv);
    report("tb_axis_skid_buffer", errors);
    $finish;
  end

endmodule
