//==============================================================================
// tb_ethernet_rx.sv
// Mo hinh TEMAC RX (rx_clk rieng, khong co tready, byte lien tuc + IFG)
// -> ethernet_rx -> sink AXIS 8-bit o core clk.
//
// Kiem tra:
//  [1] rx_clk cham hon core, sink luon san sang: moi frame ra nguyen ven,
//      frame loi FCS (tuser) ra voi err=1 va du noi dung, khong overflow.
//  [2] rx_clk NHANH hon core (+1.25%), frame dai lien tiep, IFG toi thieu:
//      FIFO hap thu chenh lech tan so, khong overflow.
//  [3] Sink backpressure nang -> overflow. Bat bien:
//      - Frame ra voi err=0 luon nguyen ven va dung thu tu.
//      - Frame ra voi err=1 la tien to cua frame goc (+1 byte ket thuc).
//      - So frame mat/cat = so pulse rx_overflow.
//==============================================================================
`timescale 1ns/1ps
module tb_ethernet_rx;
  import tb_pkg::*;
  import l2_switch_pkg::*;

  localparam int WIRE_OVERHEAD = 24;   // FCS 4 + preamble/SFD 8 + IFG 12 (byte time)

  real rx_half = 4.0, core_half = 4.0;
  logic rx_clk = 0, clk = 0;
  always #(rx_half)   rx_clk = ~rx_clk;
  always #(core_half) clk    = ~clk;
  logic rx_rst_n = 0, rst_n = 0;

  logic [7:0] rx_tdata = '0;
  logic       rx_tvalid = 0, rx_tlast = 0, rx_tuser = 0;
  logic       rx_overflow;
  logic [7:0] m_tdata;
  logic       m_tvalid, m_tready = 0, m_tlast, m_tuser;

  ethernet_rx #(.FIFO_AW(6)) dut (
    .rx_clk, .rx_rst_n,
    .rx_axis_mac_tdata(rx_tdata), .rx_axis_mac_tvalid(rx_tvalid),
    .rx_axis_mac_tlast(rx_tlast), .rx_axis_mac_tuser(rx_tuser),
    .rx_overflow,
    .clk, .rst_n,
    .m_axis_tdata(m_tdata), .m_axis_tvalid(m_tvalid), .m_axis_tready(m_tready),
    .m_axis_tlast(m_tlast), .m_axis_tuser(m_tuser));

  int chk_err;
  axis_checker #(.DATA_W(8), .USER_W(1), .CHECK_KEEP(0), .NAME("eth_rx_out")) chk (
    .clk, .rst_n, .tdata(m_tdata), .tkeep(1'b1), .tvalid(m_tvalid), .tready(m_tready),
    .tlast(m_tlast), .tuser(m_tuser), .errors(chk_err));

  //--------------------------------------------------------------------------
  // Scoreboard
  //--------------------------------------------------------------------------
  bytes_t sent_by_id[int];
  bit     fcs_err_by_id[int];
  bytes_t rx_bytes;
  int errors = 0;
  int last_good_id = -1;
  // dem theo phase
  int p_sent = 0, p_good = 0, p_err_out = 0, p_fcs_err_out = 0, p_ovf = 0, p_unknown = 0;
  int sink_stall_pct = 0;
  int next_id = 0;

  always @(negedge clk) m_tready = ($urandom_range(99) >= sink_stall_pct);

  always @(posedge rx_clk) if (rx_rst_n) p_ovf += rx_overflow;

  always @(posedge clk) if (rst_n && m_tvalid && m_tready) begin
    rx_bytes.push_back(m_tdata);
    if (m_tlast) begin
      int id = get_id(rx_bytes);
      if (!m_tuser) begin
        // Frame tot: phai ton tai, nguyen ven, dung thu tu
        if (!sent_by_id.exists(id)) begin
          errors++; $display("ERROR: frame tot co id la %0d", id);
        end else begin
          if (!bytes_equal(rx_bytes, sent_by_id[id])) begin
            errors++; $display("ERROR: frame id %0d bi hong (len %0d/%0d)", id, rx_bytes.size(), sent_by_id[id].size());
          end
          if (fcs_err_by_id[id]) begin
            errors++; $display("ERROR: frame id %0d loi FCS nhung ra err=0", id);
          end
          if (id <= last_good_id) begin
            errors++; $display("ERROR: sai thu tu id %0d <= %0d", id, last_good_id);
          end
          last_good_id = id;
        end
        p_good++;
      end else begin
        // Frame loi: tien to cua frame goc (bo byte cuoi = byte ket thuc / byte cuoi goc)
        p_err_out++;
        if (id < 0 || !sent_by_id.exists(id)) begin
          p_unknown++;
        end else begin
          bytes_t pre = rx_bytes;
          void'(pre.pop_back());
          if (!is_prefix(pre, sent_by_id[id])) begin
            errors++; $display("ERROR: frame loi id %0d khong phai tien to frame goc", id);
          end
          if (fcs_err_by_id[id]) p_fcs_err_out++;
        end
      end
      rx_bytes.delete();
    end
  end

  //--------------------------------------------------------------------------
  // TEMAC RX model: byte lien tuc, khong tready, IFG giua frame
  //--------------------------------------------------------------------------
  task automatic temac_send(int len, bit fcs_err, int ifg);
    int id = next_id++;
    bytes_t f = make_id_frame(id, len);
    sent_by_id[id]    = f;
    fcs_err_by_id[id] = fcs_err;
    foreach (f[i]) begin
      @(negedge rx_clk);
      rx_tvalid = 1;
      rx_tdata  = f[i];
      rx_tlast  = (i == f.size() - 1);
      rx_tuser  = rx_tlast && fcs_err;
    end
    @(negedge rx_clk);
    rx_tvalid = 0; rx_tlast = 0; rx_tuser = 0;
    repeat (ifg - 1) @(negedge rx_clk);
    p_sent++;
  endtask

  task automatic drain_and_reset_counters();
    sink_stall_pct = 0;
    #5000;
    p_sent = 0; p_good = 0; p_err_out = 0; p_fcs_err_out = 0; p_ovf = 0; p_unknown = 0;
  endtask

  initial begin
    int n_fcs;
    #40; rx_rst_n = 1; rst_n = 1;
    #40;

    //------------------------------------------------------------------
    $display("[1] rx_clk 8.0 ns, core 7.9 ns, sink luon ready, 10%% loi FCS");
    rx_half = 4.0; core_half = 3.95;
    n_fcs = 0;
    for (int i = 0; i < 150; i++) begin
      bit e = ($urandom_range(9) == 0);
      n_fcs += e;
      temac_send(rand_len(60, 1518), e, WIRE_OVERHEAD);
    end
    #5000;
    $display("    sent=%0d good=%0d err_out=%0d (fcs %0d) ovf=%0d", p_sent, p_good, p_err_out, p_fcs_err_out, p_ovf);
    if (p_good != p_sent - n_fcs || p_fcs_err_out != n_fcs || p_ovf != 0) begin
      errors++; $display("ERROR: phase 1 mat frame hoac overflow");
    end
    drain_and_reset_counters();

    //------------------------------------------------------------------
    $display("[2] rx_clk 8.0 ns NHANH hon core 8.1 ns, frame 1518 B lien tiep, IFG toi thieu");
    rx_half = 4.0; core_half = 4.05;
    for (int i = 0; i < 40; i++) temac_send(MAX_FRAME_BYTES, 0, WIRE_OVERHEAD);
    #5000;
    $display("    sent=%0d good=%0d ovf=%0d", p_sent, p_good, p_ovf);
    if (p_good != p_sent || p_ovf != 0) begin errors++; $display("ERROR: phase 2 overflow"); end
    drain_and_reset_counters();

    //------------------------------------------------------------------
    $display("[3] Sink backpressure 70%% -> overflow, kiem tra bat bien");
    rx_half = 4.0; core_half = 4.0;
    sink_stall_pct = 70;
    for (int i = 0; i < 200; i++) temac_send(rand_len(60, 600), 0, WIRE_OVERHEAD);
    sink_stall_pct = 0;
    #20000;
    $display("    sent=%0d good=%0d truncated=%0d (unidentified %0d) ovf=%0d",
             p_sent, p_good, p_err_out, p_unknown, p_ovf);
    if (p_ovf == 0) begin errors++; $display("ERROR: phase 3 khong tao duoc overflow"); end
    if (p_sent - p_good != p_ovf) begin
      errors++; $display("ERROR: so frame mat (%0d) != so overflow (%0d)", p_sent - p_good, p_ovf);
    end
    if (p_err_out > p_ovf) begin errors++; $display("ERROR: frame cat nhieu hon so overflow"); end
    drain_and_reset_counters();

    //------------------------------------------------------------------
    $display("[3b] Sink chan hoan toan (TREADY=0) -> bo ca frame tu dau");
    sink_stall_pct = 100;
    for (int i = 0; i < 20; i++) temac_send(rand_len(60, 200), 0, WIRE_OVERHEAD);
    sink_stall_pct = 0;
    #20000;
    $display("    sent=%0d good=%0d truncated=%0d dropped_whole=%0d ovf=%0d",
             p_sent, p_good, p_err_out, p_ovf - p_err_out, p_ovf);
    if (p_sent - p_good != p_ovf) begin
      errors++; $display("ERROR: so frame mat (%0d) != so overflow (%0d)", p_sent - p_good, p_ovf);
    end
    if (p_ovf - p_err_out < 10) begin errors++; $display("ERROR: khong co frame bi bo nguyen ven"); end
    drain_and_reset_counters();

    //------------------------------------------------------------------
    $display("[4] Sau overflow: hoat dong lai binh thuong");
    for (int i = 0; i < 30; i++) temac_send(rand_len(60, 1518), 0, WIRE_OVERHEAD);
    #5000;
    $display("    sent=%0d good=%0d ovf=%0d", p_sent, p_good, p_ovf);
    if (p_good != p_sent || p_ovf != 0) begin errors++; $display("ERROR: phase 4 khong phuc hoi"); end

    errors += chk_err;
    report("tb_ethernet_rx", errors);
    $finish;
  end

endmodule
