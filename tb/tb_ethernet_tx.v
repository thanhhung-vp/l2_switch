//==============================================================================
// tb_ethernet_tx.v
// Source AXIS 8-bit -> ethernet_tx -> mo hinh TEMAC TX (tready ngau nhien).
//
//  [1] Frame binh thuong, TEMAC tready ngau nhien: du lieu nguyen ven, tuser=0.
//  [2] Upstream abort (tuser o tlast) -> TEMAC thay tuser=1 o byte cuoi.
//  [3] Underrun: upstream ngat TVALID giua frame -> ethernet_tx ket thuc frame
//      bang {tlast=1,tuser=1}, dem 1 underrun, bo phan con lai, frame sau OK.
//  [4] Underrun khi TEMAC tready ngau nhien (trang thai S_ABORT giu on dinh).
//  Phia TEMAC: TVALID khong bao gio ve 0 giua frame (axis_checker + monitor).
//==============================================================================
`timescale 1ns/1ps
module tb_ethernet_tx;

  `include "tb_utils.vh"

  reg clk = 1'b0, rst_n = 1'b0;
  always #4 clk = ~clk;

  reg  [7:0] s_tdata = 0;
  reg        s_tvalid = 0, s_tlast = 0, s_tuser = 0;
  wire       s_tready;
  wire [7:0] tx_tdata;
  wire       tx_tvalid, tx_tlast, tx_tuser;
  reg        tx_tready = 0;
  wire       stat_tx_frame, stat_tx_underrun;

  ethernet_tx dut (
    .clk(clk), .rst_n(rst_n),
    .s_axis_tdata(s_tdata), .s_axis_tvalid(s_tvalid), .s_axis_tready(s_tready),
    .s_axis_tlast(s_tlast), .s_axis_tuser(s_tuser),
    .tx_axis_mac_tdata(tx_tdata), .tx_axis_mac_tvalid(tx_tvalid),
    .tx_axis_mac_tready(tx_tready), .tx_axis_mac_tlast(tx_tlast),
    .tx_axis_mac_tuser(tx_tuser),
    .stat_tx_frame(stat_tx_frame), .stat_tx_underrun(stat_tx_underrun));

  wire [31:0] chk_err;
  axis_checker #(.DATA_W(8), .USER_W(1), .CHECK_KEEP(0), .NAME("temac_tx")) chk (
    .clk(clk), .rst_n(rst_n), .tdata(tx_tdata), .tkeep(1'b1), .tvalid(tx_tvalid),
    .tready(tx_tready), .tlast(tx_tlast), .tuser(tx_tuser), .errors(chk_err));

  // Ky vong phia TEMAC, theo so thu tu frame
  integer exp_id    [0:1023];
  integer exp_size  [0:1023];
  reg     exp_err   [0:1023];
  reg     exp_trunc [0:1023];

  reg [7:0] rx_buf [0:2047];
  integer rx_n = 0;
  integer errors = 0, n_recv = 0, n_exp = 0;
  integer n_stat_frame = 0, n_stat_underrun = 0, exp_underrun = 0;
  integer temac_stall_pct = 0;
  reg     tx_in_frame = 1'b0;
  integer i, j, bad;

  always @(negedge clk) tx_tready = (urand(100) >= temac_stall_pct);

  always @(posedge clk) if (rst_n) begin
    n_stat_frame    = n_stat_frame    + stat_tx_frame;
    n_stat_underrun = n_stat_underrun + stat_tx_underrun;
    // TEMAC: trong frame, TVALID khong duoc ve 0
    if (tx_in_frame && !tx_tvalid) begin
      errors = errors + 1;
      $display("ERROR: t=%0t TVALID ve 0 giua frame (TEMAC underrun khong duoc bao)", $time);
    end
    if (tx_tvalid && tx_tready) begin
      if (rx_n < 2048) rx_buf[rx_n] = tx_tdata;
      rx_n = rx_n + 1;
      tx_in_frame = !tx_tlast;
      if (!tx_tlast && tx_tuser) begin errors = errors + 1; $display("ERROR: tuser truoc tlast"); end
      if (tx_tlast) begin
        if (n_recv >= n_exp) begin
          errors = errors + 1; $display("ERROR: frame TEMAC khong mong doi");
        end else begin
          bad = 0;
          if (exp_trunc[n_recv]) begin
            // Frame underrun: (rx_n-1) byte dau la tien to ngan hon frame goc
            for (j = 0; j < rx_n - 1; j = j + 1)
              if (rx_buf[j] !== frame_byte(exp_id[n_recv], j)) bad = bad + 1;
            if (bad != 0 || rx_n - 1 >= exp_size[n_recv]) begin
              errors = errors + 1; $display("ERROR: frame underrun %0d khong phai tien to", n_recv);
            end
          end else begin
            for (j = 0; j < rx_n; j = j + 1)
              if (rx_buf[j] !== frame_byte(exp_id[n_recv], j)) bad = bad + 1;
            if (bad != 0 || rx_n != exp_size[n_recv]) begin
              errors = errors + 1;
              $display("ERROR: frame %0d sai (len exp %0d got %0d, %0d byte sai)", n_recv, exp_size[n_recv], rx_n, bad);
            end
          end
          if (tx_tuser !== exp_err[n_recv]) begin
            errors = errors + 1; $display("ERROR: frame %0d tuser=%b exp %b", n_recv, tx_tuser, exp_err[n_recv]);
          end
        end
        rx_n = 0;
        n_recv = n_recv + 1;
      end
    end
  end

  // Source: lien tuc trong frame; gap_at > 0 -> chen gap_len chu ky TVALID=0
  // truoc byte thu gap_at (tao underrun)
  task send_frame;
    input integer id;
    input integer flen;
    input         abort;
    input integer gap_at;
    input integer gap_len;
    integer b;
    begin
      exp_id[n_exp]    = id;
      exp_size[n_exp]  = flen;
      exp_trunc[n_exp] = (gap_at > 0 && gap_at < flen);
      exp_err[n_exp]   = abort || exp_trunc[n_exp];
      n_exp = n_exp + 1;
      for (b = 0; b < flen; b = b + 1) begin
        if (b == gap_at && gap_at > 0) begin
          s_tvalid = 1'b0;
          repeat (gap_len) @(negedge clk);
        end
        s_tvalid = 1'b1;
        s_tdata  = frame_byte(id, b);
        s_tlast  = (b == flen - 1);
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
      while (n_recv != n_exp && guard < 100000) begin @(negedge clk); guard = guard + 1; end
      if (n_recv != n_exp) begin errors = errors + 1; $display("ERROR: exp=%0d recv=%0d", n_exp, n_recv); end
    end
  endtask

  initial begin
    repeat (5) @(negedge clk);
    rst_n = 1'b1;
    @(negedge clk);

    $display("[1] 200 frame, TEMAC tready stall 20%%");
    temac_stall_pct = 20;
    for (i = 0; i < 200; i = i + 1) send_frame(i, rand_len(60, 1518), 1'b0, -1, 0);
    wait_drain();

    $display("[2] Abort tu upstream (tuser @ tlast)");
    for (i = 0; i < 20; i = i + 1) send_frame(300 + i, rand_len(60, 200), (i % 2 == 0), -1, 0);
    wait_drain();

    $display("[3] Underrun giua frame, TEMAC luon ready");
    temac_stall_pct = 0;
    for (i = 0; i < 10; i = i + 1) begin
      send_frame(400 + i, 100, 1'b0, 10 + 7 * i, 1 + (i % 4));
      exp_underrun = exp_underrun + 1;
      send_frame(500 + i, 80, 1'b0, -1, 0);      // frame sau phai nguyen ven
    end
    wait_drain();

    $display("[4] Underrun khi TEMAC tready ngau nhien 50%%");
    temac_stall_pct = 50;
    for (i = 0; i < 20; i = i + 1) begin
      send_frame(600 + i, 120, 1'b0, 30 + i, 3);
      exp_underrun = exp_underrun + 1;
      send_frame(700 + i, 64, 1'b0, -1, 0);
    end
    wait_drain();

    repeat (5) @(negedge clk);
    if (n_stat_underrun != exp_underrun) begin
      errors = errors + 1; $display("ERROR: stat_underrun=%0d exp %0d", n_stat_underrun, exp_underrun);
    end
    if (n_stat_frame != n_recv) begin
      errors = errors + 1; $display("ERROR: stat_tx_frame=%0d recv %0d", n_stat_frame, n_recv);
    end
    errors = errors + chk_err;
    $display("frames=%0d underrun=%0d", n_recv, n_stat_underrun);
    report("tb_ethernet_tx", errors);
    $finish;
  end

endmodule
