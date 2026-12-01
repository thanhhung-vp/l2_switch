//==============================================================================
// tb_ethernet_tx.sv
// Source AXIS 8-bit -> ethernet_tx -> mo hinh TEMAC TX (tready ngau nhien).
//
//  [1] Frame binh thuong, TEMAC tready ngau nhien: du lieu nguyen ven, tuser=0.
//  [2] Upstream abort (tuser o tlast) -> TEMAC thay tuser=1 o byte cuoi.
//  [3] Underrun: upstream ngat TVALID giua frame -> ethernet_tx ket thuc frame
//      bang {tlast=1,tuser=1}, dem 1 underrun, bo phan con lai, frame sau OK.
//  [4] Underrun dung luc TEMAC tready=0 (trang thai S_ABORT giu on dinh).
//  Phia TEMAC: TVALID khong bao gio ve 0 giua frame (axis_checker + monitor).
//==============================================================================
`timescale 1ns/1ps
module tb_ethernet_tx;
  import tb_pkg::*;
  import l2_switch_pkg::*;

  logic clk = 0, rst_n = 0;
  always #4 clk = ~clk;

  logic [7:0] s_tdata = '0;
  logic       s_tvalid = 0, s_tready, s_tlast = 0, s_tuser = 0;
  logic [7:0] tx_tdata;
  logic       tx_tvalid, tx_tready = 0, tx_tlast, tx_tuser;
  logic       stat_tx_frame, stat_tx_underrun;

  ethernet_tx dut (
    .clk, .rst_n,
    .s_axis_tdata(s_tdata), .s_axis_tvalid(s_tvalid), .s_axis_tready(s_tready),
    .s_axis_tlast(s_tlast), .s_axis_tuser(s_tuser),
    .tx_axis_mac_tdata(tx_tdata), .tx_axis_mac_tvalid(tx_tvalid),
    .tx_axis_mac_tready(tx_tready), .tx_axis_mac_tlast(tx_tlast),
    .tx_axis_mac_tuser(tx_tuser),
    .stat_tx_frame, .stat_tx_underrun);

  int chk_err;
  axis_checker #(.DATA_W(8), .USER_W(1), .CHECK_KEEP(0), .NAME("temac_tx")) chk (
    .clk, .rst_n, .tdata(tx_tdata), .tkeep(1'b1), .tvalid(tx_tvalid), .tready(tx_tready),
    .tlast(tx_tlast), .tuser(tx_tuser), .errors(chk_err));

  // Ket qua mong doi o phia TEMAC
  typedef struct { bytes_t data; bit err; bit truncated; } exp_t;
  exp_t   exp_q[$];
  bytes_t rx_bytes;
  int errors = 0, n_recv = 0, n_exp = 0;
  int n_stat_frame = 0, n_stat_underrun = 0;
  int temac_stall_pct = 0;
  bit tx_in_frame = 0;

  always @(negedge clk) tx_tready = ($urandom_range(99) >= temac_stall_pct);

  always @(posedge clk) if (rst_n) begin
    n_stat_frame    += stat_tx_frame;
    n_stat_underrun += stat_tx_underrun;
    // TEMAC: trong frame, TVALID khong duoc ve 0
    if (tx_in_frame && !tx_tvalid) begin
      errors++; $display("ERROR: t=%0t TVALID ve 0 giua frame (TEMAC underrun khong duoc bao)", $time);
    end
    if (tx_tvalid && tx_tready) begin
      rx_bytes.push_back(tx_tdata);
      tx_in_frame = !tx_tlast;
      if (!tx_tlast && tx_tuser) begin errors++; $display("ERROR: tuser truoc tlast"); end
      if (tx_tlast) begin
        exp_t e;
        if (exp_q.size() == 0) begin
          errors++; $display("ERROR: frame TEMAC khong mong doi");
        end else begin
          e = exp_q.pop_front();
          if (e.truncated) begin
            bytes_t pre = rx_bytes;
            void'(pre.pop_back());
            if (!is_prefix(pre, e.data) || pre.size() == e.data.size()) begin
              errors++; $display("ERROR: frame underrun %0d khong phai tien to", n_recv);
            end
          end else if (!bytes_equal(rx_bytes, e.data)) begin
            errors++; $display("ERROR: frame %0d sai (len exp %0d got %0d)", n_recv, e.data.size(), rx_bytes.size());
          end
          if (tx_tuser !== e.err) begin
            errors++; $display("ERROR: frame %0d tuser=%b exp %b", n_recv, tx_tuser, e.err);
          end
        end
        rx_bytes.delete();
        n_recv++;
      end
    end
  end

  // Source: lien tuc trong frame; gap_at >= 0 -> chen gap_len chu ky TVALID=0
  // truoc byte thu gap_at (tao underrun)
  task automatic send_frame(bytes_t f, bit abort, int gap_at = -1, int gap_len = 0);
    exp_t e;
    e.data = f;
    e.truncated = (gap_at > 0 && gap_at < f.size());
    e.err = abort || e.truncated;
    exp_q.push_back(e);
    n_exp++;
    foreach (f[i]) begin
      if (i == gap_at && gap_at > 0) begin
        s_tvalid = 0;
        repeat (gap_len) @(negedge clk);
      end
      s_tvalid = 1;
      s_tdata  = f[i];
      s_tlast  = (i == f.size() - 1);
      s_tuser  = s_tlast && abort;
      #1;
      while (!s_tready) begin @(negedge clk); #1; end
      @(negedge clk);
    end
    s_tvalid = 0; s_tlast = 0; s_tuser = 0;
  endtask

  task automatic wait_drain();
    int guard = 0;
    while (n_recv != n_exp && guard < 100000) begin @(negedge clk); guard++; end
    if (n_recv != n_exp) begin errors++; $display("ERROR: exp=%0d recv=%0d", n_exp, n_recv); end
  endtask

  initial begin
    int exp_underrun = 0;
    repeat (5) @(negedge clk);
    rst_n = 1;
    @(negedge clk);

    $display("[1] 200 frame, TEMAC tready stall 20%%");
    temac_stall_pct = 20;
    for (int i = 0; i < 200; i++) send_frame(make_id_frame(i, rand_len(60, 1518)), 0);
    wait_drain();

    $display("[2] Abort tu upstream (tuser @ tlast)");
    for (int i = 0; i < 20; i++) send_frame(make_id_frame(300 + i, rand_len(60, 200)), (i % 2 == 0));
    wait_drain();

    $display("[3] Underrun giua frame, TEMAC luon ready");
    temac_stall_pct = 0;
    for (int i = 0; i < 10; i++) begin
      send_frame(make_id_frame(400 + i, 100), 0, 10 + 7 * i, 1 + (i % 4));
      exp_underrun++;
      send_frame(make_id_frame(500 + i, 80), 0);   // frame sau phai nguyen ven
    end
    wait_drain();

    $display("[4] Underrun khi TEMAC tready ngau nhien 50%%");
    temac_stall_pct = 50;
    for (int i = 0; i < 20; i++) begin
      send_frame(make_id_frame(600 + i, 120), 0, 30 + i, 3);
      exp_underrun++;
      send_frame(make_id_frame(700 + i, 64), 0);
    end
    wait_drain();

    repeat (5) @(negedge clk);
    if (n_stat_underrun != exp_underrun) begin
      errors++; $display("ERROR: stat_underrun=%0d exp %0d", n_stat_underrun, exp_underrun);
    end
    if (n_stat_frame != n_recv) begin
      errors++; $display("ERROR: stat_tx_frame=%0d recv %0d", n_stat_frame, n_recv);
    end
    errors += chk_err;
    $display("frames=%0d underrun=%0d", n_recv, n_stat_underrun);
    report("tb_ethernet_tx", errors);
    $finish;
  end

endmodule
