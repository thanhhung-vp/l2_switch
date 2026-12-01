//==============================================================================
// tb_sync_fifo.sv
// So sanh sync_fifo voi mo hinh hang doi tham chieu, push/pop ngau nhien.
// Kiem tra: thu tu du lieu, level, full/empty, khong ghi khi full,
// khong doc khi empty, fall-through.
//==============================================================================
`timescale 1ns/1ps
module tb_sync_fifo;
  import tb_pkg::*;

  localparam int WIDTH = 16;
  localparam int DEPTH = 16;

  logic clk = 0, rst_n = 0;
  always #4 clk = ~clk;

  logic [WIDTH-1:0] s_data = '0, m_data;
  logic             s_valid = 0, s_ready, m_valid, m_ready = 0;
  logic [$clog2(DEPTH):0] level;

  sync_fifo #(.WIDTH(WIDTH), .DEPTH(DEPTH)) dut (
    .clk, .rst_n, .s_data, .s_valid, .s_ready, .m_data, .m_valid, .m_ready, .level);

  int errors = 0;
  int push_pct = 50, pop_pct = 50;
  int n_push = 0, n_pop = 0, n_full = 0, n_empty = 0;
  logic [WIDTH-1:0] model[$];

  // Stimulus o canh xuong
  always @(negedge clk) begin
    s_valid = ($urandom_range(99) < push_pct);
    s_data  = WIDTH'($urandom);
    m_ready = ($urandom_range(99) < pop_pct);
  end

  // Kiem tra o canh len, voi trang thai truoc canh
  always @(posedge clk) if (rst_n) begin
    if (level !== ($clog2(DEPTH)+1)'(model.size())) begin
      errors++; $display("ERROR: level=%0d model=%0d", level, model.size());
    end
    if (s_ready !== (model.size() < DEPTH)) begin
      errors++; $display("ERROR: s_ready=%b model=%0d", s_ready, model.size());
    end
    if (m_valid !== (model.size() != 0)) begin
      errors++; $display("ERROR: m_valid=%b model=%0d", m_valid, model.size());
    end
    if (model.size() == DEPTH) n_full++;
    if (model.size() == 0)     n_empty++;
    // Pop truoc (du lieu dau hang), roi push
    if (m_valid && m_ready) begin
      logic [WIDTH-1:0] exp = model.pop_front();
      if (m_data !== exp) begin
        errors++; $display("ERROR: pop %0d: got %h exp %h", n_pop, m_data, exp);
      end
      n_pop++;
    end
    if (s_valid && s_ready) begin
      model.push_back(s_data);
      n_push++;
    end
  end

  task automatic phase(string name, int push, int pop, int cycles);
    $display("[%s] push %0d%% pop %0d%%", name, push, pop);
    push_pct = push; pop_pct = pop;
    repeat (cycles) @(negedge clk);
  endtask

  initial begin
    repeat (5) @(negedge clk);
    rst_n = 1'b1;
    phase("balanced",  50, 50, 5000);
    phase("fill",      90, 10, 2000);   // ep full
    phase("drain",     10, 90, 2000);   // ep empty
    phase("full-rate", 100, 100, 2000); // push+pop cung chu ky
    phase("drain2",    0, 100, 100);
    $display("push=%0d pop=%0d cycles_full=%0d cycles_empty=%0d", n_push, n_pop, n_full, n_empty);
    if (n_full == 0 || n_empty == 0) begin
      errors++; $display("ERROR: khong dat duoc trang thai full/empty");
    end
    report("tb_sync_fifo", errors);
    $finish;
  end

endmodule
