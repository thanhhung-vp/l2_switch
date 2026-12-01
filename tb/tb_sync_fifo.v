//==============================================================================
// tb_sync_fifo.v
// So sanh sync_fifo voi mo hinh tham chieu (mang vong), push/pop ngau nhien.
// Kiem tra: thu tu du lieu, level, full/empty, khong ghi khi full,
// khong doc khi empty, fall-through.
//==============================================================================
`timescale 1ns/1ps
module tb_sync_fifo;

  `include "tb_utils.vh"

  localparam WIDTH = 16;
  localparam AW    = 4;
  localparam DEPTH = 1 << AW;

  reg clk = 1'b0, rst_n = 1'b0;
  always #4 clk = ~clk;

  reg  [WIDTH-1:0] s_data = 0;
  reg              s_valid = 0, m_ready = 0;
  wire             s_ready, m_valid;
  wire [WIDTH-1:0] m_data;
  wire [AW:0]      level;

  sync_fifo #(.WIDTH(WIDTH), .AW(AW)) dut (
    .clk(clk), .rst_n(rst_n), .s_data(s_data), .s_valid(s_valid), .s_ready(s_ready),
    .m_data(m_data), .m_valid(m_valid), .m_ready(m_ready), .level(level));

  // Mo hinh tham chieu: mang vong
  reg [WIDTH-1:0] model [0:DEPTH-1];
  integer m_wr = 0, m_rd = 0, m_cnt = 0;

  integer errors = 0;
  integer push_pct = 50, pop_pct = 50;
  integer n_push = 0, n_pop = 0, n_full = 0, n_empty = 0;

  // Stimulus o canh xuong
  always @(negedge clk) begin
    s_valid = (urand(100) < push_pct);
    s_data  = $random;
    m_ready = (urand(100) < pop_pct);
  end

  // Kiem tra o canh len, voi trang thai truoc canh
  always @(posedge clk) if (rst_n) begin
    if (level !== m_cnt) begin
      errors = errors + 1; $display("ERROR: level=%0d model=%0d", level, m_cnt);
    end
    if (s_ready !== (m_cnt < DEPTH)) begin
      errors = errors + 1; $display("ERROR: s_ready=%b model=%0d", s_ready, m_cnt);
    end
    if (m_valid !== (m_cnt != 0)) begin
      errors = errors + 1; $display("ERROR: m_valid=%b model=%0d", m_valid, m_cnt);
    end
    if (m_cnt == DEPTH) n_full  = n_full + 1;
    if (m_cnt == 0)     n_empty = n_empty + 1;
    // Pop truoc (du lieu dau hang), roi push
    if (m_valid && m_ready) begin
      if (m_data !== model[m_rd]) begin
        errors = errors + 1; $display("ERROR: pop %0d: got %h exp %h", n_pop, m_data, model[m_rd]);
      end
      m_rd  = (m_rd + 1) % DEPTH;
      m_cnt = m_cnt - 1;
      n_pop = n_pop + 1;
    end
    if (s_valid && s_ready) begin
      model[m_wr] = s_data;
      m_wr   = (m_wr + 1) % DEPTH;
      m_cnt  = m_cnt + 1;
      n_push = n_push + 1;
    end
  end

  task phase;
    input [8*16-1:0] name;
    input integer push;
    input integer pop;
    input integer cycles;
    begin
      $display("[%0s] push %0d%% pop %0d%%", name, push, pop);
      push_pct = push; pop_pct = pop;
      repeat (cycles) @(negedge clk);
    end
  endtask

  initial begin
    repeat (5) @(negedge clk);
    rst_n = 1'b1;
    phase("balanced",  50,  50, 5000);
    phase("fill",      90,  10, 2000);   // ep full
    phase("drain",     10,  90, 2000);   // ep empty
    phase("full-rate", 100, 100, 2000);  // push+pop cung chu ky
    phase("drain2",    0,  100, 100);
    $display("push=%0d pop=%0d cycles_full=%0d cycles_empty=%0d", n_push, n_pop, n_full, n_empty);
    if (n_full == 0 || n_empty == 0) begin
      errors = errors + 1; $display("ERROR: khong dat duoc trang thai full/empty");
    end
    report("tb_sync_fifo", errors);
    $finish;
  end

endmodule
