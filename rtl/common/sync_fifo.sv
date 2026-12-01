//==============================================================================
// sync_fifo.sv
// FIFO dong bo, giao dien valid/ready (kieu AXI4-Stream), first-word
// fall-through: m_data hop le ngay khi m_valid = 1.
//
//  - Bo nho doc bat dong bo -> Vivado suy ra LUTRAM (distributed RAM).
//    Dung cho FIFO nho: descriptor, header... Frame buffer lon dung BRAM rieng.
//  - DEPTH phai la luy thua cua 2. Con tro AW+1 bit (bit MSB phan biet full/empty).
//==============================================================================
module sync_fifo #(
  parameter int WIDTH = 8,
  parameter int DEPTH = 16,
  localparam int AW   = $clog2(DEPTH)
) (
  input  logic             clk,
  input  logic             rst_n,

  input  logic [WIDTH-1:0] s_data,
  input  logic             s_valid,
  output logic             s_ready,     // = !full

  output logic [WIDTH-1:0] m_data,
  output logic             m_valid,     // = !empty
  input  logic             m_ready,

  output logic [AW:0]      level        // so entry dang chua
);

  (* ram_style = "distributed" *)
  logic [WIDTH-1:0] mem [DEPTH];

  logic [AW:0] wr_ptr, rd_ptr;

  wire full  = (wr_ptr[AW] != rd_ptr[AW]) && (wr_ptr[AW-1:0] == rd_ptr[AW-1:0]);
  wire empty = (wr_ptr == rd_ptr);

  assign s_ready = ~full;
  assign m_valid = ~empty;
  assign m_data  = mem[rd_ptr[AW-1:0]];
  assign level   = wr_ptr - rd_ptr;

  wire do_wr = s_valid & ~full;
  wire do_rd = m_ready & ~empty;

  always_ff @(posedge clk) begin
    if (do_wr)
      mem[wr_ptr[AW-1:0]] <= s_data;
  end

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      wr_ptr <= '0;
      rd_ptr <= '0;
    end else begin
      if (do_wr) wr_ptr <= wr_ptr + 1'b1;
      if (do_rd) rd_ptr <= rd_ptr + 1'b1;
    end
  end

endmodule
