//==============================================================================
// tb_axis_rx.v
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

  `include "l2_switch_params.vh"
  `include "tb_utils.vh"

  reg clk = 1'b0, rst_n = 1'b0;
  always #4 clk = ~clk;

  // DUT I/O
  reg  [7:0]        s_tdata = 0;
  reg               s_tvalid = 0, s_tlast = 0, s_tuser = 0;
  wire              s_tready;
  wire [DATA_W-1:0] m_tdata;
  wire [KEEP_W-1:0] m_tkeep;
  wire              m_tvalid, m_tlast;
  reg               m_tready = 0;
  wire [LEN_W:0]    m_tuser;
  wire              stat_frame, stat_err_mac, stat_runt, stat_oversize;

  axis_rx dut (
    .clk(clk), .rst_n(rst_n),
    .s_axis_tdata(s_tdata), .s_axis_tvalid(s_tvalid), .s_axis_tready(s_tready),
    .s_axis_tlast(s_tlast), .s_axis_tuser(s_tuser),
    .m_axis_tdata(m_tdata), .m_axis_tkeep(m_tkeep), .m_axis_tvalid(m_tvalid),
    .m_axis_tready(m_tready), .m_axis_tlast(m_tlast), .m_axis_tuser(m_tuser),
    .stat_frame(stat_frame), .stat_err_mac(stat_err_mac),
    .stat_runt(stat_runt), .stat_oversize(stat_oversize));

  wire [31:0] chk_err;
  axis_checker #(.DATA_W(DATA_W), .USER_W(LEN_W+1), .CHECK_KEEP(1), .NAME("axis_rx_out")) chk (
    .clk(clk), .rst_n(rst_n), .tdata(m_tdata), .tkeep(m_tkeep), .tvalid(m_tvalid),
    .tready(m_tready), .tlast(m_tlast), .tuser(m_tuser), .errors(chk_err));

  //--------------------------------------------------------------------------
  // Scoreboard: ky vong theo so thu tu frame
  //--------------------------------------------------------------------------
  integer exp_id   [0:1023];
  integer exp_size [0:1023];
  reg     exp_err  [0:1023];

  integer errors = 0, n_sent = 0, n_recv = 0;
  integer rx_pos = 0, rx_bad = 0;
  integer n_stat_frame = 0, n_stat_err = 0, n_stat_runt = 0, n_stat_over = 0;
  integer exp_err_mac = 0, exp_runt = 0, exp_over = 0;
  integer src_gap_pct = 0, sink_stall_pct = 0;
  integer i, k, exp_len;

  always @(negedge clk) m_tready = (urand(100) >= sink_stall_pct);

  always @(posedge clk) if (rst_n) begin
    n_stat_frame = n_stat_frame + stat_frame;
    n_stat_err   = n_stat_err   + stat_err_mac;
    n_stat_runt  = n_stat_runt  + stat_runt;
    n_stat_over  = n_stat_over  + stat_oversize;
  end

  // Monitor: so tung byte hop le voi frame_byte(id, vi tri)
  always @(posedge clk) if (rst_n && m_tvalid && m_tready) begin
    for (k = 0; k < KEEP_W; k = k + 1)
      if (m_tkeep[k]) begin
        if (m_tdata[k*8 +: 8] !== frame_byte(exp_id[n_recv], rx_pos)) rx_bad = rx_bad + 1;
        rx_pos = rx_pos + 1;
      end
    if (!m_tlast && m_tuser != 0) begin
      errors = errors + 1; $display("ERROR: TUSER != 0 o beat khong phai TLAST");
    end
    if (m_tlast) begin
      exp_len = (exp_size[n_recv] > MAX_FRAME_BYTES) ? MAX_FRAME_BYTES + 1 : exp_size[n_recv];
      if (n_recv >= n_sent) begin
        errors = errors + 1; $display("ERROR: nhan frame khong mong doi");
      end else begin
        if (rx_bad != 0 || rx_pos != exp_size[n_recv]) begin
          errors = errors + 1;
          $display("ERROR: frame %0d noi dung sai (len exp %0d got %0d, %0d byte sai)",
                   n_recv, exp_size[n_recv], rx_pos, rx_bad);
        end
        if (m_tuser[0] !== exp_err[n_recv]) begin
          errors = errors + 1;
          $display("ERROR: frame %0d err=%b exp %b (len %0d)", n_recv, m_tuser[0], exp_err[n_recv], exp_size[n_recv]);
        end
        if (m_tuser[LEN_W:1] != exp_len) begin
          errors = errors + 1;
          $display("ERROR: frame %0d len=%0d exp %0d", n_recv, m_tuser[LEN_W:1], exp_len);
        end
      end
      rx_pos = 0; rx_bad = 0;
      n_recv = n_recv + 1;
    end
  end

  //--------------------------------------------------------------------------
  // Source BFM (8-bit), stimulus o canh xuong
  //--------------------------------------------------------------------------
  task send_frame;
    input integer id;
    input integer len;
    input         mac_err;
    integer b;
    begin
      exp_id[n_sent]   = id;
      exp_size[n_sent] = len;
      exp_err[n_sent]  = mac_err || (len < MIN_FRAME_BYTES) || (len > MAX_FRAME_BYTES);
      exp_err_mac = exp_err_mac + mac_err;
      exp_runt    = exp_runt + (len < MIN_FRAME_BYTES);
      exp_over    = exp_over + (len > MAX_FRAME_BYTES);
      n_sent = n_sent + 1;
      for (b = 0; b < len; b = b + 1) begin
        while (urand(100) < src_gap_pct) begin
          s_tvalid = 1'b0; @(negedge clk);
        end
        s_tvalid = 1'b1;
        s_tdata  = frame_byte(id, b);
        s_tlast  = (b == len - 1);
        s_tuser  = s_tlast && mac_err;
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
      if (n_recv != n_sent) begin
        errors = errors + 1; $display("ERROR: sent=%0d recv=%0d", n_sent, n_recv);
      end
    end
  endtask

  // Do dai bien (moi gia tri mod 4, quanh 60 / 1518)
  function integer edge_len;
    input integer n;
    begin
      case (n)
        0: edge_len = 1;     1: edge_len = 2;     2: edge_len = 3;     3: edge_len = 4;
        4: edge_len = 5;     5: edge_len = 13;    6: edge_len = 14;    7: edge_len = 15;
        8: edge_len = 58;    9: edge_len = 59;   10: edge_len = 60;   11: edge_len = 61;
       12: edge_len = 62;   13: edge_len = 63;   14: edge_len = 64;   15: edge_len = 65;
       16: edge_len = 127;  17: edge_len = 128;  18: edge_len = 129;  19: edge_len = 1513;
       20: edge_len = 1514; 21: edge_len = 1515; 22: edge_len = 1516; 23: edge_len = 1517;
       24: edge_len = 1518; 25: edge_len = 1519; 26: edge_len = 1520; default: edge_len = 1600;
      endcase
    end
  endfunction
  localparam N_EDGE = 28;

  initial begin
    repeat (5) @(negedge clk);
    rst_n = 1'b1;
    @(negedge clk);

    $display("[1] Do dai bien, khong gap/stall");
    for (i = 0; i < N_EDGE; i = i + 1) send_frame(i, edge_len(i), 1'b0);
    wait_drain();

    $display("[2] Do dai bien, TVALID gap 30%%, TREADY stall 50%%");
    src_gap_pct = 30; sink_stall_pct = 50;
    for (i = 0; i < N_EDGE; i = i + 1) send_frame(100 + i, edge_len(i), 1'b0);
    wait_drain();

    $display("[3] 300 frame ngau nhien 60..1518, 10%% loi MAC, stall 70%%");
    src_gap_pct = 10; sink_stall_pct = 70;
    for (i = 0; i < 300; i = i + 1)
      send_frame(1000 + i, rand_len(MIN_FRAME_BYTES, MAX_FRAME_BYTES), (urand(10) == 0));
    wait_drain();

    $display("[4] Frame ngan lien tiep (1..8 byte), full rate");
    src_gap_pct = 0; sink_stall_pct = 0;
    for (i = 0; i < 64; i = i + 1) send_frame(2000 + i, 1 + (i % 8), 1'b0);
    wait_drain();

    repeat (5) @(negedge clk);
    if (n_stat_frame != n_sent)     begin errors = errors + 1; $display("ERROR: stat_frame=%0d sent=%0d", n_stat_frame, n_sent); end
    if (n_stat_err  != exp_err_mac) begin errors = errors + 1; $display("ERROR: stat_err_mac=%0d exp %0d", n_stat_err, exp_err_mac); end
    if (n_stat_runt != exp_runt)    begin errors = errors + 1; $display("ERROR: stat_runt=%0d exp %0d", n_stat_runt, exp_runt); end
    if (n_stat_over != exp_over)    begin errors = errors + 1; $display("ERROR: stat_oversize=%0d exp %0d", n_stat_over, exp_over); end

    errors = errors + chk_err;
    $display("frames=%0d mac_err=%0d/%0d runt=%0d/%0d oversize=%0d/%0d (dut/exp)",
             n_recv, n_stat_err, exp_err_mac, n_stat_runt, exp_runt, n_stat_over, exp_over);
    report("tb_axis_rx", errors);
    $finish;
  end

endmodule
