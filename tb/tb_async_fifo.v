//==============================================================================
// tb_async_fifo.v
// async_fifo voi 2 clock khac tan so/pha. Du lieu la chuoi tang dan ->
// kiem tra khong mat / lap / dao thu tu khi qua CDC, wr_full / wr_level dung,
// ca 2 chieu: ghi nhanh hon doc va doc nhanh hon ghi.
//==============================================================================
`timescale 1ns/1ps
module tb_async_fifo;

  `include "tb_utils.vh"

  localparam WIDTH = 16;
  localparam AW    = 4;
  localparam DEPTH = 1 << AW;

  real wr_half = 4.0, rd_half = 4.3;
  reg wr_clk = 1'b0, rd_clk = 1'b0;
  reg wr_rst_n = 1'b0, rd_rst_n = 1'b0;
  always #(wr_half) wr_clk = ~wr_clk;
  always #(rd_half) rd_clk = ~rd_clk;

  reg  [WIDTH-1:0] wr_data = 0;
  reg              wr_en = 0, rd_ready = 0;
  wire             wr_full, rd_valid;
  wire [WIDTH-1:0] rd_data;
  wire [AW:0]      wr_level;

  async_fifo #(.WIDTH(WIDTH), .AW(AW)) dut (
    .wr_clk(wr_clk), .wr_rst_n(wr_rst_n), .wr_data(wr_data), .wr_en(wr_en),
    .wr_full(wr_full), .wr_level(wr_level),
    .rd_clk(rd_clk), .rd_rst_n(rd_rst_n), .rd_data(rd_data), .rd_valid(rd_valid),
    .rd_ready(rd_ready));

  integer errors = 0;
  integer wr_pct = 50, rd_pct = 50;
  integer n_wr = 0, n_rd = 0, n_full = 0;
  reg     stop_wr = 1'b0;

  // Writer: stimulus o canh xuong wr_clk, dem ghi o canh len
  always @(negedge wr_clk) begin
    wr_en   = !stop_wr && (urand(100) < wr_pct);
    wr_data = n_wr;
  end
  always @(posedge wr_clk) if (wr_rst_n) begin
    if (wr_level > DEPTH) begin errors = errors + 1; $display("ERROR: wr_level=%0d > DEPTH", wr_level); end
    if (wr_full !== (wr_level == DEPTH)) begin errors = errors + 1; $display("ERROR: wr_full sai"); end
    if (wr_full) n_full = n_full + 1;
    if (wr_en && !wr_full) n_wr = n_wr + 1;
  end

  // Reader
  always @(negedge rd_clk) rd_ready = (urand(100) < rd_pct);
  always @(posedge rd_clk) if (rd_rst_n && rd_valid && rd_ready) begin
    if (rd_data !== n_rd[WIDTH-1:0]) begin
      errors = errors + 1; $display("ERROR: doc %0d: got %0d", n_rd, rd_data);
    end
    n_rd = n_rd + 1;
  end

  task phase;
    input [8*24-1:0] name;
    input real    wh;
    input real    rh;
    input integer wp;
    input integer rp;
    input integer t_ns;
    begin
      $display("[%0s] wr_clk %.1f ns, rd_clk %.1f ns, wr %0d%% rd %0d%%", name, 2*wh, 2*rh, wp, rp);
      wr_half = wh; rd_half = rh; wr_pct = wp; rd_pct = rp;
      #(t_ns);
    end
  endtask

  initial begin
    #50; wr_rst_n = 1'b1; rd_rst_n = 1'b1;
    phase("wr nhanh, rd cham", 4.0, 6.1, 100, 100, 20000);
    phase("wr cham, rd nhanh", 6.1, 4.0, 100, 100, 20000);
    phase("ngau nhien",        4.0, 4.3,  60,  60, 40000);
    phase("rd stall nang",     4.3, 4.0, 100,  10, 20000);
    // Xa het
    stop_wr = 1'b1; rd_pct = 100;
    #2000;
    $display("written=%0d read=%0d full_cycles=%0d", n_wr, n_rd, n_full);
    if (n_wr != n_rd) begin errors = errors + 1; $display("ERROR: mat du lieu: wr=%0d rd=%0d", n_wr, n_rd); end
    if (n_full == 0)  begin errors = errors + 1; $display("ERROR: chua bao gio full"); end
    report("tb_async_fifo", errors);
    $finish;
  end

endmodule
