//==============================================================================
// tb_ethernet_rx.v
// Mo hinh TEMAC RX (rx_clk rieng, khong co tready, byte lien tuc + IFG)
// -> ethernet_rx -> sink AXIS 8-bit o core clk.
//
//  [1]  rx_clk cham hon core, sink luon san sang: moi frame ra nguyen ven,
//       frame loi FCS (tuser) ra voi err=1 va du noi dung, khong overflow.
//  [2]  rx_clk NHANH hon core (+1.25%), frame 1518 B lien tiep, IFG toi thieu:
//       FIFO hap thu chenh lech tan so, khong overflow.
//  [3]  Sink backpressure 70% -> overflow (cat giua frame). Bat bien:
//       - Frame ra voi err=0 luon nguyen ven va dung thu tu.
//       - Frame ra voi err=1 la tien to cua frame goc (+1 byte ket thuc).
//       - So frame mat/cat = so pulse rx_overflow.
//  [3b] Sink chan hoan toan -> bo ca frame tu dau.
//  [4]  Phuc hoi binh thuong sau overflow.
//==============================================================================
`timescale 1ns/1ps
module tb_ethernet_rx;

  `include "l2_switch_params.vh"
  `include "tb_utils.vh"

  localparam WIRE_OVERHEAD = 24;   // FCS 4 + preamble/SFD 8 + IFG 12 (byte time)
  localparam MAX_ID        = 1024;

  real rx_half = 4.0, core_half = 4.0;
  reg  rx_clk = 1'b0, clk = 1'b0;
  always #(rx_half)   rx_clk = ~rx_clk;
  always #(core_half) clk    = ~clk;
  reg  rx_rst_n = 1'b0, rst_n = 1'b0;

  reg  [7:0] rx_tdata = 0;
  reg        rx_tvalid = 0, rx_tlast = 0, rx_tuser = 0;
  wire       rx_overflow;
  wire [7:0] m_tdata;
  wire       m_tvalid, m_tlast, m_tuser;
  reg        m_tready = 0;

  ethernet_rx #(.FIFO_AW(6)) dut (
    .rx_clk(rx_clk), .rx_rst_n(rx_rst_n),
    .rx_axis_mac_tdata(rx_tdata), .rx_axis_mac_tvalid(rx_tvalid),
    .rx_axis_mac_tlast(rx_tlast), .rx_axis_mac_tuser(rx_tuser),
    .rx_overflow(rx_overflow),
    .clk(clk), .rst_n(rst_n),
    .m_axis_tdata(m_tdata), .m_axis_tvalid(m_tvalid), .m_axis_tready(m_tready),
    .m_axis_tlast(m_tlast), .m_axis_tuser(m_tuser));

  wire [31:0] chk_err;
  axis_checker #(.DATA_W(8), .USER_W(1), .CHECK_KEEP(0), .NAME("eth_rx_out")) chk (
    .clk(clk), .rst_n(rst_n), .tdata(m_tdata), .tkeep(1'b1), .tvalid(m_tvalid),
    .tready(m_tready), .tlast(m_tlast), .tuser(m_tuser), .errors(chk_err));

  //--------------------------------------------------------------------------
  // Scoreboard
  //--------------------------------------------------------------------------
  integer sent_len [0:MAX_ID-1];
  reg     sent_fcs [0:MAX_ID-1];
  reg [7:0] rx_buf [0:2047];
  integer rx_n = 0;
  integer errors = 0, next_id = 0, last_good_id = -1;
  // dem theo phase
  integer p_sent = 0, p_good = 0, p_err_out = 0, p_fcs_err_out = 0, p_ovf = 0, p_unknown = 0;
  integer sink_stall_pct = 0;
  integer id, j, bad, n_fcs, i;
  reg [31:0] idv;

  always @(negedge clk) m_tready = (urand(100) >= sink_stall_pct);

  always @(posedge rx_clk) if (rx_rst_n) p_ovf = p_ovf + rx_overflow;

  always @(posedge clk) if (rst_n && m_tvalid && m_tready) begin
    if (rx_n < 2048) rx_buf[rx_n] = m_tdata;
    rx_n = rx_n + 1;
    if (m_tlast) begin
      // Nhan dien frame qua id trong SA (byte 8..11)
      if (rx_n >= 12) begin
        idv = {rx_buf[8], rx_buf[9], rx_buf[10], rx_buf[11]};
        id  = (idv < next_id) ? idv : -1;
      end else
        id = -1;

      if (!m_tuser) begin
        // Frame tot: phai ton tai, nguyen ven, dung thu tu, khong phai frame loi FCS
        if (id < 0) begin
          errors = errors + 1; $display("ERROR: frame tot khong nhan dien duoc (len %0d)", rx_n);
        end else begin
          bad = 0;
          for (j = 0; j < rx_n; j = j + 1) if (rx_buf[j] !== frame_byte(id, j)) bad = bad + 1;
          if (bad != 0 || rx_n != sent_len[id]) begin
            errors = errors + 1;
            $display("ERROR: frame id %0d bi hong (len %0d/%0d, %0d byte sai)", id, rx_n, sent_len[id], bad);
          end
          if (sent_fcs[id]) begin
            errors = errors + 1; $display("ERROR: frame id %0d loi FCS nhung ra err=0", id);
          end
          if (id <= last_good_id) begin
            errors = errors + 1; $display("ERROR: sai thu tu id %0d <= %0d", id, last_good_id);
          end
          last_good_id = id;
        end
        p_good = p_good + 1;
      end else begin
        // Frame loi: (rx_n - 1) byte dau phai la tien to cua frame goc
        p_err_out = p_err_out + 1;
        if (id < 0) begin
          p_unknown = p_unknown + 1;
        end else begin
          bad = 0;
          for (j = 0; j < rx_n - 1; j = j + 1) if (rx_buf[j] !== frame_byte(id, j)) bad = bad + 1;
          if (bad != 0 || rx_n - 1 > sent_len[id]) begin
            errors = errors + 1; $display("ERROR: frame loi id %0d khong phai tien to frame goc", id);
          end
          if (sent_fcs[id]) p_fcs_err_out = p_fcs_err_out + 1;
        end
      end
      rx_n = 0;
    end
  end

  //--------------------------------------------------------------------------
  // TEMAC RX model: byte lien tuc, khong tready, IFG giua frame
  //--------------------------------------------------------------------------
  task temac_send;
    input integer len;
    input         fcs_err;
    input integer ifg;
    integer fid, b;
    begin
      fid = next_id;
      sent_len[fid] = len;
      sent_fcs[fid] = fcs_err;
      next_id = next_id + 1;
      for (b = 0; b < len; b = b + 1) begin
        @(negedge rx_clk);
        rx_tvalid = 1'b1;
        rx_tdata  = frame_byte(fid, b);
        rx_tlast  = (b == len - 1);
        rx_tuser  = rx_tlast && fcs_err;
      end
      @(negedge rx_clk);
      rx_tvalid = 1'b0; rx_tlast = 1'b0; rx_tuser = 1'b0;
      repeat (ifg - 1) @(negedge rx_clk);
      p_sent = p_sent + 1;
    end
  endtask

  task drain_and_reset_counters;
    begin
      sink_stall_pct = 0;
      #5000;
      p_sent = 0; p_good = 0; p_err_out = 0; p_fcs_err_out = 0; p_ovf = 0; p_unknown = 0;
    end
  endtask

  initial begin
    #40; rx_rst_n = 1'b1; rst_n = 1'b1;
    #40;

    //------------------------------------------------------------------
    $display("[1] rx_clk 8.0 ns, core 7.9 ns, sink luon ready, 10%% loi FCS");
    rx_half = 4.0; core_half = 3.95;
    n_fcs = 0;
    for (i = 0; i < 150; i = i + 1) begin
      bad = (urand(10) == 0);
      n_fcs = n_fcs + bad;
      temac_send(rand_len(60, 1518), bad, WIRE_OVERHEAD);
    end
    #5000;
    $display("    sent=%0d good=%0d err_out=%0d (fcs %0d) ovf=%0d", p_sent, p_good, p_err_out, p_fcs_err_out, p_ovf);
    if (p_good != p_sent - n_fcs || p_fcs_err_out != n_fcs || p_ovf != 0) begin
      errors = errors + 1; $display("ERROR: phase 1 mat frame hoac overflow");
    end
    drain_and_reset_counters();

    //------------------------------------------------------------------
    $display("[2] rx_clk 8.0 ns NHANH hon core 8.1 ns, frame 1518 B lien tiep, IFG toi thieu");
    rx_half = 4.0; core_half = 4.05;
    for (i = 0; i < 40; i = i + 1) temac_send(MAX_FRAME_BYTES, 1'b0, WIRE_OVERHEAD);
    #5000;
    $display("    sent=%0d good=%0d ovf=%0d", p_sent, p_good, p_ovf);
    if (p_good != p_sent || p_ovf != 0) begin errors = errors + 1; $display("ERROR: phase 2 overflow"); end
    drain_and_reset_counters();

    //------------------------------------------------------------------
    $display("[3] Sink backpressure 70%% -> overflow, kiem tra bat bien");
    rx_half = 4.0; core_half = 4.0;
    sink_stall_pct = 70;
    for (i = 0; i < 200; i = i + 1) temac_send(rand_len(60, 600), 1'b0, WIRE_OVERHEAD);
    sink_stall_pct = 0;
    #20000;
    $display("    sent=%0d good=%0d truncated=%0d (unidentified %0d) ovf=%0d",
             p_sent, p_good, p_err_out, p_unknown, p_ovf);
    if (p_ovf == 0) begin errors = errors + 1; $display("ERROR: phase 3 khong tao duoc overflow"); end
    if (p_sent - p_good != p_ovf) begin
      errors = errors + 1; $display("ERROR: so frame mat (%0d) != so overflow (%0d)", p_sent - p_good, p_ovf);
    end
    if (p_err_out > p_ovf) begin errors = errors + 1; $display("ERROR: frame cat nhieu hon so overflow"); end
    drain_and_reset_counters();

    //------------------------------------------------------------------
    $display("[3b] Sink chan hoan toan (TREADY=0) -> bo ca frame tu dau");
    sink_stall_pct = 100;
    for (i = 0; i < 20; i = i + 1) temac_send(rand_len(60, 200), 1'b0, WIRE_OVERHEAD);
    sink_stall_pct = 0;
    #20000;
    $display("    sent=%0d good=%0d truncated=%0d dropped_whole=%0d ovf=%0d",
             p_sent, p_good, p_err_out, p_ovf - p_err_out, p_ovf);
    if (p_sent - p_good != p_ovf) begin
      errors = errors + 1; $display("ERROR: so frame mat (%0d) != so overflow (%0d)", p_sent - p_good, p_ovf);
    end
    if (p_ovf - p_err_out < 10) begin errors = errors + 1; $display("ERROR: khong co frame bi bo nguyen ven"); end
    drain_and_reset_counters();

    //------------------------------------------------------------------
    $display("[4] Sau overflow: hoat dong lai binh thuong");
    for (i = 0; i < 30; i = i + 1) temac_send(rand_len(60, 1518), 1'b0, WIRE_OVERHEAD);
    #5000;
    $display("    sent=%0d good=%0d ovf=%0d", p_sent, p_good, p_ovf);
    if (p_good != p_sent || p_ovf != 0) begin errors = errors + 1; $display("ERROR: phase 4 khong phuc hoi"); end

    errors = errors + chk_err;
    report("tb_ethernet_rx", errors);
    $finish;
  end

endmodule
