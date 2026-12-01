//==============================================================================
// axis_checker.sv
// Bo kiem tra giao thuc AXI4-Stream (gan song song vao 1 lien ket bat ky).
//
// Kiem tra:
//  1. Khi TVALID=1 & TREADY=0 o chu ky n, thi o chu ky n+1:
//     TVALID van = 1 va TDATA/TKEEP/TLAST/TUSER khong doi.
//  2. (CHECK_KEEP) TKEEP != 0 va lien tuc tu LSB (0001/0011/0111/1111).
//  3. (CHECK_KEEP) Beat khong phai TLAST phai co TKEEP = tat ca 1.
//  4. (CHECK_KEEP) Byte co TKEEP = 0 phai bang 0 (quy uoc cua du an).
//==============================================================================
module axis_checker #(
  parameter int    DATA_W     = 32,
  parameter int    KEEP_W     = (DATA_W + 7) / 8,
  parameter int    USER_W     = 1,
  parameter bit    CHECK_KEEP = 1,
  parameter string NAME       = "axis"
) (
  input  logic              clk,
  input  logic              rst_n,
  input  logic [DATA_W-1:0] tdata,
  input  logic [KEEP_W-1:0] tkeep,
  input  logic              tvalid,
  input  logic              tready,
  input  logic              tlast,
  input  logic [USER_W-1:0] tuser,
  output int                errors
);

  localparam int W = DATA_W + KEEP_W + 1 + USER_W;

  logic         stall_q;
  logic [W-1:0] bus_q;
  wire  [W-1:0] bus = {tuser, tlast, tkeep, tdata};

  initial errors = 0;

  always @(posedge clk) begin
    if (!rst_n) begin
      stall_q <= 1'b0;
    end else begin
      if (stall_q) begin
        if (!tvalid) begin
          errors++;
          $display("ERROR: [%s] t=%0t: TVALID bi ha khi chua co handshake", NAME, $time);
        end else if (bus !== bus_q) begin
          errors++;
          $display("ERROR: [%s] t=%0t: payload thay doi khi TVALID=1 & TREADY=0", NAME, $time);
        end
      end
      if (tvalid && CHECK_KEEP) begin
        if (tkeep == '0 || ((tkeep & (tkeep + 1'b1)) != '0)) begin
          errors++;
          $display("ERROR: [%s] t=%0t: TKEEP=%b khong lien tuc tu LSB", NAME, $time, tkeep);
        end
        if (!tlast && tkeep != '1) begin
          errors++;
          $display("ERROR: [%s] t=%0t: beat khong TLAST co TKEEP=%b", NAME, $time, tkeep);
        end
        for (int i = 0; i < KEEP_W; i++)
          if (!tkeep[i] && tdata[i*8 +: 8] != 8'h00) begin
            errors++;
            $display("ERROR: [%s] t=%0t: lane %0d TKEEP=0 nhung TDATA!=0", NAME, $time, i);
          end
      end
      stall_q <= tvalid & ~tready;
      bus_q   <= bus;
    end
  end

endmodule
