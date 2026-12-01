//==============================================================================
// tb_mac_table.v
// BRAM true-dual-port cua MAC table, so voi mang mo hinh:
//  - Port A (chi doc): du lieu ra sau 1 chu ky, giu nguyen khi a_en = 0.
//  - Port B: READ_FIRST (b_dout = gia tri cu khi ghi), giu nguyen khi b_en = 0.
//  - Va cham A doc / B ghi cung dia chi: A doc ra gia tri CU.
//  Dia chi duoc don vao vung nho mot nua so chu ky de tao va cham thuong xuyen.
//==============================================================================
`timescale 1ns/1ps
module tb_mac_table;

  `include "tb_utils.vh"

  localparam AW = 9;
  localparam W  = 112;
  localparam N  = 1 << AW;

  reg clk = 1'b0;
  always #4 clk = ~clk;

  reg           a_en = 0, b_en = 0, b_we = 0;
  reg  [AW-1:0] a_addr = 0, b_addr = 0;
  reg  [W-1:0]  b_din = 0;
  wire [W-1:0]  a_dout, b_dout;

  mac_table #(.AW(AW), .W(W)) dut (
    .clk(clk), .a_en(a_en), .a_addr(a_addr), .a_dout(a_dout),
    .b_en(b_en), .b_we(b_we), .b_addr(b_addr), .b_din(b_din), .b_dout(b_dout));

  reg [W-1:0] model [0:N-1];
  reg [W-1:0] exp_a, exp_b;
  reg         chk_a = 0, chk_b = 0;
  integer errors = 0, n_cyc = 0, n_coll = 0, n_rd_a = 0, n_wr_b = 0, i;
  reg     small_range = 0;

  // Stimulus o canh xuong
  always @(negedge clk) begin
    a_en   = (urand(100) < 70);
    b_en   = (urand(100) < 70);
    b_we   = (urand(100) < 50);
    a_addr = small_range ? urand(4) : urand(N);
    b_addr = small_range ? urand(4) : urand(N);
    b_din  = {$random, $random, $random, $random};
  end

  // Kiem tra o canh len
  always @(posedge clk) begin
    // Ket qua cua chu ky truoc
    if (chk_a && a_dout !== exp_a) begin
      errors = errors + 1; $display("ERROR: port A sai tai cyc %0d", n_cyc);
    end
    if (chk_b && b_dout !== exp_b) begin
      errors = errors + 1; $display("ERROR: port B sai tai cyc %0d", n_cyc);
    end
    // Gia tri ky vong cho chu ky nay (doc TRUOC khi ghi = READ_FIRST)
    if (a_en) begin exp_a = model[a_addr]; n_rd_a = n_rd_a + 1; end
    if (b_en) exp_b = model[b_addr];
    chk_a = 1'b1;                       // khi en = 0, dout phai giu nguyen
    chk_b = 1'b1;
    if (a_en && b_en && b_we && a_addr == b_addr) n_coll = n_coll + 1;
    if (b_en && b_we) begin model[b_addr] = b_din; n_wr_b = n_wr_b + 1; end
    n_cyc = n_cyc + 1;
  end

  initial begin
    for (i = 0; i < N; i = i + 1) model[i] = {W{1'b0}};
    exp_a = {W{1'b0}};
    exp_b = {W{1'b0}};
    small_range = 0;
    repeat (20000) @(negedge clk);
    small_range = 1;
    repeat (10000) @(negedge clk);
    $display("cycles=%0d portA reads=%0d portB writes=%0d A/B collisions=%0d", n_cyc, n_rd_a, n_wr_b, n_coll);
    if (n_coll < 100) begin errors = errors + 1; $display("ERROR: qua it va cham"); end
    report("tb_mac_table", errors);
    $finish;
  end

endmodule
