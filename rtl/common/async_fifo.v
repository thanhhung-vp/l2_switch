//==============================================================================
// async_fifo.v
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
`timescale 1ns/1ps
module async_fifo #(
  parameter WIDTH = 10,
  parameter AW    = 6                   // DEPTH = 2**AW
) (
  // Write domain
  input  wire             wr_clk,
  input  wire             wr_rst_n,
  input  wire [WIDTH-1:0] wr_data,
  input  wire             wr_en,
  output wire             wr_full,
  output wire [AW:0]      wr_level,

  // Read domain (valid/ready)
  input  wire             rd_clk,
  input  wire             rd_rst_n,
  output wire [WIDTH-1:0] rd_data,
  output wire             rd_valid,
  input  wire             rd_ready
);

  localparam DEPTH = 1 << AW;

  (* ram_style = "distributed" *)
  reg [WIDTH-1:0] mem [0:DEPTH-1];

  function [AW:0] bin2gray;
    input [AW:0] b;
    begin
      bin2gray = b ^ (b >> 1);
    end
  endfunction

  function [AW:0] gray2bin;
    input [AW:0] g;
    integer i;
    begin
      gray2bin[AW] = g[AW];
      for (i = AW - 1; i >= 0; i = i - 1)
        gray2bin[i] = gray2bin[i+1] ^ g[i];
    end
  endfunction

  //--------------------------------------------------------------------------
  // Write domain
  //--------------------------------------------------------------------------
  reg [AW:0] wr_bin, wr_gray;
  reg [AW:0] rd_gray;                   // (thuoc read domain, khai bao truoc)
  (* ASYNC_REG = "TRUE" *) reg [AW:0] rd_gray_s1;
  (* ASYNC_REG = "TRUE" *) reg [AW:0] rd_gray_s2;

  wire [AW:0] rd_bin_wsync = gray2bin(rd_gray_s2);

  assign wr_level = wr_bin - rd_bin_wsync;
  assign wr_full  = (wr_level == DEPTH);

  wire        do_wr       = wr_en & ~wr_full;
  wire [AW:0] wr_bin_next = wr_bin + 1'b1;

  always @(posedge wr_clk) begin
    if (do_wr)
      mem[wr_bin[AW-1:0]] <= wr_data;
  end

  always @(posedge wr_clk) begin
    if (!wr_rst_n) begin
      wr_bin     <= {(AW+1){1'b0}};
      wr_gray    <= {(AW+1){1'b0}};
      rd_gray_s1 <= {(AW+1){1'b0}};
      rd_gray_s2 <= {(AW+1){1'b0}};
    end else begin
      rd_gray_s1 <= rd_gray;
      rd_gray_s2 <= rd_gray_s1;
      if (do_wr) begin
        wr_bin  <= wr_bin_next;
        wr_gray <= bin2gray(wr_bin_next);
      end
    end
  end

  //--------------------------------------------------------------------------
  // Read domain
  //--------------------------------------------------------------------------
  reg [AW:0] rd_bin;
  (* ASYNC_REG = "TRUE" *) reg [AW:0] wr_gray_s1;
  (* ASYNC_REG = "TRUE" *) reg [AW:0] wr_gray_s2;

  wire empty = (rd_gray == wr_gray_s2);
  assign rd_valid = ~empty;
  assign rd_data  = mem[rd_bin[AW-1:0]];

  wire        do_rd       = rd_ready & ~empty;
  wire [AW:0] rd_bin_next = rd_bin + 1'b1;

  always @(posedge rd_clk) begin
    if (!rd_rst_n) begin
      rd_bin     <= {(AW+1){1'b0}};
      rd_gray    <= {(AW+1){1'b0}};
      wr_gray_s1 <= {(AW+1){1'b0}};
      wr_gray_s2 <= {(AW+1){1'b0}};
    end else begin
      wr_gray_s1 <= wr_gray;
      wr_gray_s2 <= wr_gray_s1;
      if (do_rd) begin
        rd_bin  <= rd_bin_next;
        rd_gray <= bin2gray(rd_bin_next);
      end
    end
  end

endmodule
