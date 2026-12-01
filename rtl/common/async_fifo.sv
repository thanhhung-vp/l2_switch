//==============================================================================
// async_fifo.sv
// FIFO bat dong bo (2 clock domain) - con tro ma Gray + dong bo 2 flip-flop.
//
//  - Con tro Gray: moi lan tang chi doi 1 bit -> khi lay mau o domain kia,
//    gia tri nhan duoc luon la gia tri cu hoac moi, khong bao gio la gia tri rac.
//  - full  tinh o domain ghi  bang con tro doc da dong bo (bi tre -> bi quan, an toan).
//  - empty tinh o domain doc bang con tro ghi da dong bo (bi tre -> bi quan, an toan).
//  - wr_level: so entry dang chiem (nhin tu phia ghi, co the lon hon thuc te).
//  - Bo nho LUTRAM, doc bat dong bo (first-word fall-through) o domain doc.
//  - Reset 2 domain phai duoc assert cung luc (giu >= vai chu ky ca 2 clock).
//==============================================================================
module async_fifo #(
  parameter int WIDTH = 10,
  parameter int AW    = 6,              // DEPTH = 2**AW
  localparam int DEPTH = 1 << AW
) (
  // Write domain
  input  logic             wr_clk,
  input  logic             wr_rst_n,
  input  logic [WIDTH-1:0] wr_data,
  input  logic             wr_en,
  output logic             wr_full,
  output logic [AW:0]      wr_level,

  // Read domain (valid/ready)
  input  logic             rd_clk,
  input  logic             rd_rst_n,
  output logic [WIDTH-1:0] rd_data,
  output logic             rd_valid,
  input  logic             rd_ready
);

  (* ram_style = "distributed" *)
  logic [WIDTH-1:0] mem [DEPTH];

  function automatic logic [AW:0] bin2gray(input logic [AW:0] b);
    return b ^ (b >> 1);
  endfunction

  function automatic logic [AW:0] gray2bin(input logic [AW:0] g);
    logic [AW:0] b;
    b[AW] = g[AW];
    for (int i = AW - 1; i >= 0; i--)
      b[i] = b[i+1] ^ g[i];
    return b;
  endfunction

  //--------------------------------------------------------------------------
  // Write domain
  //--------------------------------------------------------------------------
  logic [AW:0] wr_bin, wr_gray;
  (* ASYNC_REG = "TRUE" *) logic [AW:0] rd_gray_s1, rd_gray_s2;

  wire [AW:0] rd_bin_wsync = gray2bin(rd_gray_s2);

  assign wr_level = wr_bin - rd_bin_wsync;
  assign wr_full  = (wr_level == (AW+1)'(DEPTH));

  wire do_wr = wr_en & ~wr_full;

  always_ff @(posedge wr_clk) begin
    if (do_wr)
      mem[wr_bin[AW-1:0]] <= wr_data;
  end

  always_ff @(posedge wr_clk) begin
    if (!wr_rst_n) begin
      wr_bin     <= '0;
      wr_gray    <= '0;
      rd_gray_s1 <= '0;
      rd_gray_s2 <= '0;
    end else begin
      rd_gray_s1 <= rd_gray;
      rd_gray_s2 <= rd_gray_s1;
      if (do_wr) begin
        wr_bin  <= wr_bin + 1'b1;
        wr_gray <= bin2gray(wr_bin + 1'b1);
      end
    end
  end

  //--------------------------------------------------------------------------
  // Read domain
  //--------------------------------------------------------------------------
  logic [AW:0] rd_bin, rd_gray;
  (* ASYNC_REG = "TRUE" *) logic [AW:0] wr_gray_s1, wr_gray_s2;

  wire empty = (rd_gray == wr_gray_s2);
  assign rd_valid = ~empty;
  assign rd_data  = mem[rd_bin[AW-1:0]];

  wire do_rd = rd_ready & ~empty;

  always_ff @(posedge rd_clk) begin
    if (!rd_rst_n) begin
      rd_bin     <= '0;
      rd_gray    <= '0;
      wr_gray_s1 <= '0;
      wr_gray_s2 <= '0;
    end else begin
      wr_gray_s1 <= wr_gray;
      wr_gray_s2 <= wr_gray_s1;
      if (do_rd) begin
        rd_bin  <= rd_bin + 1'b1;
        rd_gray <= bin2gray(rd_bin + 1'b1);
      end
    end
  end

endmodule
