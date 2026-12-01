//==============================================================================
// tb_async_fifo.sv
// async_fifo voi 2 clock khac tan so/pha. Du lieu la chuoi tang dan ->
// kiem tra khong mat / lap / dao thu tu khi qua CDC, wr_full / wr_level dung,
// va ca 2 chieu: ghi nhanh hon doc va doc nhanh hon ghi.
//==============================================================================
`timescale 1ns/1ps
module tb_async_fifo;
  import tb_pkg::*;

  localparam int WIDTH = 16;
  localparam int AW    = 4;
  localparam int DEPTH = 1 << AW;

  real wr_half = 4.0, rd_half = 4.3;
  logic wr_clk = 0, rd_clk = 0;
  logic wr_rst_n = 0, rd_rst_n = 0;
  always #(wr_half) wr_clk = ~wr_clk;
  always #(rd_half) rd_clk = ~rd_clk;

  logic [WIDTH-1:0] wr_data = '0, rd_data;
  logic             wr_en = 0, wr_full, rd_valid, rd_ready = 0;
  logic [AW:0]      wr_level;

  async_fifo #(.WIDTH(WIDTH), .AW(AW)) dut (
    .wr_clk, .wr_rst_n, .wr_data, .wr_en, .wr_full, .wr_level,
    .rd_clk, .rd_rst_n, .rd_data, .rd_valid, .rd_ready);

  int errors = 0;
  int wr_pct = 50, rd_pct = 50;
  int n_wr = 0, n_rd = 0, n_full = 0;
  bit stop_wr = 0;

  // Writer: stimulus o canh xuong wr_clk, dem ghi o canh len
  always @(negedge wr_clk) begin
    wr_en   = !stop_wr && ($urandom_range(99) < wr_pct);
    wr_data = WIDTH'(n_wr);
  end
  always @(posedge wr_clk) if (wr_rst_n) begin
    if (wr_level > (AW+1)'(DEPTH)) begin errors++; $display("ERROR: wr_level=%0d > DEPTH", wr_level); end
    if (wr_full !== (wr_level == (AW+1)'(DEPTH))) begin errors++; $display("ERROR: wr_full sai"); end
    if (wr_full) n_full++;
    if (wr_en && !wr_full) n_wr++;
  end

  // Reader
  always @(negedge rd_clk) rd_ready = ($urandom_range(99) < rd_pct);
  always @(posedge rd_clk) if (rd_rst_n && rd_valid && rd_ready) begin
    if (rd_data !== WIDTH'(n_rd)) begin
      errors++; $display("ERROR: doc %0d: got %0d", n_rd, rd_data);
    end
    n_rd++;
  end

  task automatic phase(string name, real wh, real rh, int wp, int rp, int ns);
    $display("[%s] wr_clk %.1f ns, rd_clk %.1f ns, wr %0d%% rd %0d%%", name, 2*wh, 2*rh, wp, rp);
    wr_half = wh; rd_half = rh; wr_pct = wp; rd_pct = rp;
    #(ns);
  endtask

  initial begin
    #50; wr_rst_n = 1; rd_rst_n = 1;
    phase("wr nhanh, rd cham",   4.0, 6.1, 100, 100, 20000);
    phase("wr cham, rd nhanh",   6.1, 4.0, 100, 100, 20000);
    phase("ngau nhien",          4.0, 4.3,  60,  60, 40000);
    phase("rd stall nang",       4.3, 4.0, 100,  10, 20000);
    // Xa het
    stop_wr = 1; rd_pct = 100;
    #2000;
    $display("written=%0d read=%0d full_cycles=%0d", n_wr, n_rd, n_full);
    if (n_wr != n_rd) begin errors++; $display("ERROR: mat du lieu: wr=%0d rd=%0d", n_wr, n_rd); end
    if (n_full == 0)  begin errors++; $display("ERROR: chua bao gio full"); end
    report("tb_async_fifo", errors);
    $finish;
  end

endmodule
