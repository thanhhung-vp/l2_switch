//==============================================================================
// sync_fifo.v
// FIFO dong bo, giao dien valid/ready (kieu AXI4-Stream), first-word
// fall-through: m_data hop le ngay khi m_valid = 1.
//
//  - Bo nho doc bat dong bo -> Vivado suy ra LUTRAM (distributed RAM).
//    Dung cho FIFO nho: descriptor, header... Frame buffer lon dung BRAM rieng.
//  - DEPTH = 2**AW. Con tro AW+1 bit (bit MSB phan biet full/empty).
//==============================================================================
`timescale 1ns/1ps
module sync_fifo #(
  parameter WIDTH = 8,
  parameter AW    = 4                   // DEPTH = 16
) (
  input  wire             clk,
  input  wire             rst_n,

  input  wire [WIDTH-1:0] s_data,
  input  wire             s_valid,
  output wire             s_ready,      // = !full

  output wire [WIDTH-1:0] m_data,
  output wire             m_valid,      // = !empty
  input  wire             m_ready,

  output wire [AW:0]      level         // so entry dang chua
);

  localparam DEPTH = 1 << AW;

  (* ram_style = "distributed" *)
  reg [WIDTH-1:0] mem [0:DEPTH-1];

  reg [AW:0] wr_ptr, rd_ptr;

  wire full  = (wr_ptr[AW] != rd_ptr[AW]) && (wr_ptr[AW-1:0] == rd_ptr[AW-1:0]);
  wire empty = (wr_ptr == rd_ptr);

  assign s_ready = ~full;
  assign m_valid = ~empty;
  assign m_data  = mem[rd_ptr[AW-1:0]];
  assign level   = wr_ptr - rd_ptr;

  wire do_wr = s_valid & ~full;
  wire do_rd = m_ready & ~empty;

  always @(posedge clk) begin
    if (do_wr)
      mem[wr_ptr[AW-1:0]] <= s_data;
  end

  always @(posedge clk) begin
    if (!rst_n) begin
      wr_ptr <= {(AW+1){1'b0}};
      rd_ptr <= {(AW+1){1'b0}};
    end else begin
      if (do_wr) wr_ptr <= wr_ptr + 1'b1;
      if (do_rd) rd_ptr <= rd_ptr + 1'b1;
    end
  end

endmodule
