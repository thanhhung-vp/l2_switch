//==============================================================================
// tb_mac_learning.v
// mac_learning + mac_table. TB doc bang qua port A (dong vai MAC lookup).
//
//  [1] Init: BRAM chua rac -> sau reset toan bo invalid, num_entries = 0
//  [2] Learn moi (NEW) / learn lai cung cong (REFRESH)
//  [3] Station move sang cong khac (MOVE)
//  [4] SA multicast / SA = 0 -> SKIP, bang khong doi
//  [5] 3 MAC cung set -> EVICT entry co age lon nhat
//  [6] Entry static: khong bi learn ghi de, set 2 static -> FULL, ADD thu 3 that bai
//  [7] Aging: entry dong bi xoa sau dung 4 luot quet (con o luot 3), entry
//      duoc refresh song lau hon, entry static khong bao gio bi xoa
//  [8] Cau hinh: ADD_STATIC multicast (mask 0101), DELETE, FLUSH_DYN, FLUSH_ALL
//  [9] Stress: 3000 learn ngau nhien tren 400 MAC x 4 cong, aging chay song song.
//      Bat bien: MAC trong bang luon tro cong hoc GAN NHAT; khong trung MAC trong
//      set; entry nam dung set mac_hash(mac); num_entries = so entry valid.
//==============================================================================
`timescale 1ns/1ps
module tb_mac_learning;

  `include "l2_switch_params.vh"
  `include "tb_utils.vh"

  localparam CLK_PER_MS = 4000;          // 1 "ms" = 4000 chu ky (>= 2 luot quet)
  localparam NPOOL      = 400;

  reg clk = 1'b0, rst_n = 1'b0;
  always #4 clk = ~clk;

  // DUT I/O
  reg                   learn_valid = 0;
  wire                  learn_ready;
  reg  [47:0]           learn_mac = 0;
  reg  [PORT_W-1:0]     learn_port = 0;
  wire                  res_valid;
  wire [2:0]            res_code;
  reg                   cfg_valid = 0;
  wire                  cfg_ready;
  reg  [1:0]            cfg_op = 0;
  reg  [47:0]           cfg_mac = 0;
  reg  [NUM_PORTS-1:0]  cfg_mask = 0;
  wire                  cfg_done, cfg_ok;
  reg  [31:0]           cfg_age_ms = 0;
  wire                  init_done, scan_busy;
  wire [10:0]           num_entries;
  wire [1:0]            stat_aged;

  wire                  b_en, b_we;
  wire [MAC_IDX_W-1:0]  b_addr;
  wire [MAC_SET_W-1:0]  b_din, b_dout;
  reg                   a_en = 0;
  reg  [MAC_IDX_W-1:0]  a_addr = 0;
  wire [MAC_SET_W-1:0]  a_dout;

  mac_learning #(.CLK_PER_MS(CLK_PER_MS)) dut (
    .clk(clk), .rst_n(rst_n),
    .learn_valid(learn_valid), .learn_ready(learn_ready), .learn_mac(learn_mac), .learn_port(learn_port),
    .res_valid(res_valid), .res_code(res_code),
    .cfg_valid(cfg_valid), .cfg_ready(cfg_ready), .cfg_op(cfg_op), .cfg_mac(cfg_mac),
    .cfg_mask(cfg_mask), .cfg_done(cfg_done), .cfg_ok(cfg_ok), .cfg_age_ms(cfg_age_ms),
    .init_done(init_done), .num_entries(num_entries), .scan_busy(scan_busy), .stat_aged(stat_aged),
    .b_en(b_en), .b_we(b_we), .b_addr(b_addr), .b_din(b_din), .b_dout(b_dout));

  mac_table #(.AW(MAC_IDX_W), .W(MAC_SET_W)) tbl (
    .clk(clk), .a_en(a_en), .a_addr(a_addr), .a_dout(a_dout),
    .b_en(b_en), .b_we(b_we), .b_addr(b_addr), .b_din(b_din), .b_dout(b_dout));

  //--------------------------------------------------------------------------
  // Monitor ket qua
  //--------------------------------------------------------------------------
  integer errors = 0;
  integer n_res = 0, n_cfg = 0, n_sweep = 0, n_aged = 0;
  integer cnt_res [0:7];
  reg [2:0] last_res;
  reg       last_cfg_ok;
  reg       scan_busy_q = 0;
  integer i, j, k;

  always @(posedge clk) if (rst_n) begin
    if (res_valid) begin
      n_res = n_res + 1; last_res = res_code; cnt_res[res_code] = cnt_res[res_code] + 1;
    end
    if (cfg_done) begin n_cfg = n_cfg + 1; last_cfg_ok = cfg_ok; end
    if (scan_busy_q && !scan_busy) n_sweep = n_sweep + 1;
    scan_busy_q = scan_busy;
    n_aged = n_aged + stat_aged;
  end

  //--------------------------------------------------------------------------
  // Tac vu
  //--------------------------------------------------------------------------
  task do_learn;
    input [47:0]       mac;
    input [PORT_W-1:0] port;
    integer c0;
    begin
      c0 = n_res;
      learn_valid = 1'b1; learn_mac = mac; learn_port = port;
      #1;
      while (!learn_ready) begin @(negedge clk); #1; end
      @(negedge clk);
      learn_valid = 1'b0;
      while (n_res == c0) @(negedge clk);
    end
  endtask

  task do_cfg;
    input [1:0]           op;
    input [47:0]          mac;
    input [NUM_PORTS-1:0] mask;
    integer c0;
    begin
      c0 = n_cfg;
      cfg_valid = 1'b1; cfg_op = op; cfg_mac = mac; cfg_mask = mask;
      #1;
      while (!cfg_ready) begin @(negedge clk); #1; end
      @(negedge clk);
      cfg_valid = 1'b0;
      while (n_cfg == c0) @(negedge clk);
    end
  endtask

  // Doc 1 set qua port A
  reg [MAC_SET_W-1:0] rd_set;
  task read_set;
    input [MAC_IDX_W-1:0] idx;
    begin
      @(negedge clk);
      a_en = 1'b1; a_addr = idx;
      @(negedge clk);
      a_en = 1'b0;
      rd_set = a_dout;
    end
  endtask

  // Tra MAC: lk_hit, lk_mask, lk_static, lk_age
  reg                 lk_hit, lk_static;
  reg [NUM_PORTS-1:0] lk_mask;
  reg [AGE_W-1:0]     lk_age;
  reg [MAC_ENTRY_W-1:0] we;
  task lookup;
    input [47:0] mac;
    integer w;
    begin
      read_set(mac_hash(mac));
      lk_hit = 1'b0; lk_mask = 0; lk_static = 1'b0; lk_age = 0;
      for (w = 0; w < MAC_WAYS; w = w + 1) begin
        we = rd_set[w*MAC_ENTRY_W +: MAC_ENTRY_W];
        if (we[ME_VALID] && we[ME_MAC_LSB +: 48] == mac) begin
          lk_hit    = 1'b1;
          lk_mask   = we[ME_MASK_LSB +: NUM_PORTS];
          lk_static = we[ME_STATIC];
          lk_age    = we[ME_AGE_LSB +: AGE_W];
        end
      end
    end
  endtask

  task expect_res;
    input [2:0]    code;
    input [8*24-1:0] what;
    begin
      if (last_res !== code) begin
        errors = errors + 1; $display("ERROR: %0s: res_code=%0d, ky vong %0d", what, last_res, code);
      end
    end
  endtask

  task expect_entry;
    input [47:0]          mac;
    input                 hit;
    input [NUM_PORTS-1:0] mask;
    input                 st;
    input [8*24-1:0]      what;
    begin
      lookup(mac);
      if (lk_hit !== hit || (hit && (lk_mask !== mask || lk_static !== st))) begin
        errors = errors + 1;
        $display("ERROR: %0s: mac %h hit=%b mask=%b static=%b, ky vong hit=%b mask=%b static=%b",
                 what, mac, lk_hit, lk_mask, lk_static, hit, mask, st);
      end
    end
  endtask

  // Chay dung n luot quet aging roi tat aging
  task run_sweeps;
    input integer n;
    integer s0;
    begin
      s0 = n_sweep;
      cfg_age_ms = 1;
      while (n_sweep < s0 + n) @(negedge clk);
      cfg_age_ms = 0;
      @(negedge clk);
      if (scan_busy) begin errors = errors + 1; $display("ERROR: con luot quet ngoai y muon"); end
    end
  endtask

  // Quet toan bang: kiem tra bat bien, tra ve so entry valid
  integer tbl_valid;
  task check_table_invariants;
    integer s, w;
    reg [MAC_ENTRY_W-1:0] e0, e1;
    begin
      tbl_valid = 0;
      for (s = 0; s < MAC_SETS; s = s + 1) begin
        read_set(s);
        e0 = rd_set[0 +: MAC_ENTRY_W];
        e1 = rd_set[MAC_ENTRY_W +: MAC_ENTRY_W];
        for (w = 0; w < 2; w = w + 1) begin
          we = w ? e1 : e0;
          if (we[ME_VALID]) begin
            tbl_valid = tbl_valid + 1;
            if (mac_hash(we[ME_MAC_LSB +: 48]) != s) begin
              errors = errors + 1; $display("ERROR: entry %h nam sai set %0d", we[ME_MAC_LSB +: 48], s);
            end
          end
        end
        if (e0[ME_VALID] && e1[ME_VALID] && e0[ME_MAC_LSB +: 48] == e1[ME_MAC_LSB +: 48]) begin
          errors = errors + 1; $display("ERROR: MAC trung trong set %0d", s);
        end
      end
      if (tbl_valid !== num_entries) begin
        errors = errors + 1; $display("ERROR: num_entries=%0d, thuc te %0d", num_entries, tbl_valid);
      end
    end
  endtask

  // MAC cung hash: lat bit b va b+9 (XOR-fold 9 bit)
  function [47:0] same_hash;
    input [47:0]  m;
    input integer b;
    begin
      same_hash = m ^ ((48'h1 << b) | (48'h1 << (b + 9)));
    end
  endfunction

  function [NUM_PORTS-1:0] onehot;
    input integer p;
    begin
      onehot = 1 << p;
    end
  endfunction

  //--------------------------------------------------------------------------
  // Kich ban
  //--------------------------------------------------------------------------
  reg [47:0] A, X0, X1, X2, S0, S1, S2, S3, S4, Y1, Y2, D1, D2, M1;
  reg [47:0] pool [0:NPOOL-1];
  integer    last_port [0:NPOOL-1];
  integer    base_new, base_aged, p, n_found;
  reg [31:0] h;

  initial begin
    for (i = 0; i < 8; i = i + 1) cnt_res[i] = 0;

    //------------------------------------------------------------------
    $display("[1] Init: nap rac vao BRAM truoc khi reset");
    #1;
    for (i = 0; i < MAC_SETS; i = i + 1)
      tbl.mem[i] = {$random, $random, $random, $random} | {1'b1, {(MAC_ENTRY_W-1){1'b0}}, 1'b1, {(MAC_ENTRY_W-1){1'b0}}};
    repeat (5) @(negedge clk);
    rst_n = 1'b1;
    while (!init_done) @(negedge clk);
    check_table_invariants();
    if (tbl_valid != 0) begin errors = errors + 1; $display("ERROR: init chua xoa het: %0d entry", tbl_valid); end

    //------------------------------------------------------------------
    $display("[2] Learn NEW / REFRESH");
    A = 48'h02_11_22_33_44_55;
    do_learn(A, 1);  expect_res(LRN_NEW, "learn moi");
    expect_entry(A, 1, 4'b0010, 0, "sau learn");
    do_learn(A, 1);  expect_res(LRN_REFRESH, "learn lai");
    if (num_entries !== 1) begin errors = errors + 1; $display("ERROR: num_entries=%0d", num_entries); end

    //------------------------------------------------------------------
    $display("[3] Station move");
    do_learn(A, 3);  expect_res(LRN_MOVE, "move");
    expect_entry(A, 1, 4'b1000, 0, "sau move");
    if (num_entries !== 1) begin errors = errors + 1; $display("ERROR: move lam doi num_entries"); end

    //------------------------------------------------------------------
    $display("[4] SA multicast / SA = 0 -> SKIP");
    do_learn(48'h01_00_5E_00_00_01, 0); expect_res(LRN_SKIP, "SA multicast");
    do_learn(48'hFF_FF_FF_FF_FF_FF, 0); expect_res(LRN_SKIP, "SA broadcast");
    do_learn(48'h0, 0);                 expect_res(LRN_SKIP, "SA = 0");
    expect_entry(48'h01_00_5E_00_00_01, 0, 0, 0, "mcast khong duoc hoc");
    if (num_entries !== 1) begin errors = errors + 1; $display("ERROR: SKIP lam doi num_entries"); end

    //------------------------------------------------------------------
    $display("[5] 3 MAC cung set -> EVICT entry cu nhat");
    do_cfg(CFG_FLUSH_ALL, 0, 0);
    X0 = 48'h02_00_00_00_10_00;
    X1 = same_hash(X0, 0);
    X2 = same_hash(X0, 1);
    if (mac_hash(X1) != mac_hash(X0) || mac_hash(X2) != mac_hash(X0)) begin
      errors = errors + 1; $display("ERROR: TB tao MAC cung hash sai");
    end
    do_learn(X0, 0); expect_res(LRN_NEW, "X0");
    do_learn(X1, 1); expect_res(LRN_NEW, "X1");
    run_sweeps(1);                       // X0, X1: age 1
    do_learn(X1, 1); expect_res(LRN_REFRESH, "X1 refresh");   // X1: age 0
    do_learn(X2, 2); expect_res(LRN_EVICT, "X2 evict");
    expect_entry(X0, 0, 0, 0, "X0 bi thay");
    expect_entry(X1, 1, 4'b0010, 0, "X1 con");
    expect_entry(X2, 1, 4'b0100, 0, "X2 moi");
    // Hoa age -> thay way 0 (tat dinh)
    do_learn(X0, 3); expect_res(LRN_EVICT, "X0 evict lai");
    lookup(X0); if (!lk_hit) begin errors = errors + 1; $display("ERROR: X0 khong duoc hoc lai"); end
    if (num_entries !== 2) begin errors = errors + 1; $display("ERROR: evict lam doi num_entries=%0d", num_entries); end

    //------------------------------------------------------------------
    $display("[6] Entry static");
    do_cfg(CFG_FLUSH_ALL, 0, 0);
    S0 = 48'h02_00_00_00_20_00;
    S1 = same_hash(S0, 2);
    S2 = same_hash(S0, 3);
    do_cfg(CFG_ADD_STATIC, S0, 4'b0001); if (!last_cfg_ok) begin errors = errors + 1; $display("ERROR: ADD S0"); end
    do_cfg(CFG_ADD_STATIC, S1, 4'b0010); if (!last_cfg_ok) begin errors = errors + 1; $display("ERROR: ADD S1"); end
    do_learn(S2, 2); expect_res(LRN_FULL, "set toan static");
    expect_entry(S2, 0, 0, 0, "S2 khong duoc hoc");
    do_learn(S0, 3); expect_res(LRN_STATIC, "learn trung static");
    expect_entry(S0, 1, 4'b0001, 1, "static giu nguyen");
    do_cfg(CFG_ADD_STATIC, S2, 4'b0100);
    if (last_cfg_ok) begin errors = errors + 1; $display("ERROR: ADD vao set day static phai that bai"); end
    do_cfg(CFG_ADD_STATIC, S0, 4'b1001);  // ghi de static da co
    expect_entry(S0, 1, 4'b1001, 1, "ghi de static");
    // Set gom 1 static (way 0) + 1 dong (way 1): EVICT phai thay entry DONG
    S4 = 48'h02_00_00_00_40_00;
    Y1 = same_hash(S4, 5);
    Y2 = same_hash(S4, 6);
    do_cfg(CFG_ADD_STATIC, S4, 4'b0001);
    do_learn(Y1, 1); expect_res(LRN_NEW, "Y1");
    do_learn(Y2, 2); expect_res(LRN_EVICT, "Y2 evict");
    expect_entry(S4, 1, 4'b0001, 1, "static khong bi evict");
    expect_entry(Y1, 0, 0, 0, "Y1 (dong) bi thay");
    expect_entry(Y2, 1, 4'b0100, 0, "Y2 moi");

    //------------------------------------------------------------------
    $display("[7] Aging");
    do_cfg(CFG_FLUSH_ALL, 0, 0);
    D1 = 48'h02_00_00_00_30_01;
    D2 = 48'h02_00_00_00_30_02;
    S0 = 48'h02_00_00_00_30_03;
    base_aged = n_aged;
    S3 = same_hash(D1, 4);                // static chung set voi D1, nam o way 0
    do_cfg(CFG_ADD_STATIC, S3, 4'b1000);
    do_learn(D1, 0);
    do_learn(D2, 1);
    do_cfg(CFG_ADD_STATIC, S0, 4'b0100);
    run_sweeps(2);
    lookup(D1); if (lk_age != 2) begin errors = errors + 1; $display("ERROR: D1 age=%0d sau 2 luot", lk_age); end
    do_learn(D2, 1);                      // refresh D2
    lookup(D2); if (lk_age != 0) begin errors = errors + 1; $display("ERROR: refresh khong dua age ve 0"); end
    run_sweeps(1);
    expect_entry(D1, 1, 4'b0001, 0, "D1 con sau 3 luot");
    run_sweeps(1);
    expect_entry(D1, 0, 0, 0, "D1 bi xoa sau 4 luot");
    expect_entry(D2, 1, 4'b0010, 0, "D2 (refresh) con");
    run_sweeps(6);
    expect_entry(D2, 0, 0, 0, "D2 het han");
    expect_entry(S0, 1, 4'b0100, 1, "static khong bi aging");
    expect_entry(S3, 1, 4'b1000, 1, "static chung set khong bi aging");
    if (n_aged - base_aged !== 2) begin errors = errors + 1; $display("ERROR: stat_aged=%0d, ky vong 2", n_aged - base_aged); end
    if (num_entries !== 2) begin errors = errors + 1; $display("ERROR: num_entries=%0d sau aging", num_entries); end

    //------------------------------------------------------------------
    $display("[8] Cau hinh: ADD multicast, DELETE, FLUSH_DYN, FLUSH_ALL");
    do_cfg(CFG_FLUSH_ALL, 0, 0);
    M1 = 48'h01_00_5E_00_00_FB;
    do_cfg(CFG_ADD_STATIC, M1, 4'b0101);
    expect_entry(M1, 1, 4'b0101, 1, "static multicast");
    do_cfg(CFG_DELETE, M1, 0);
    if (!last_cfg_ok) begin errors = errors + 1; $display("ERROR: DELETE that bai"); end
    expect_entry(M1, 0, 0, 0, "sau DELETE");
    do_cfg(CFG_DELETE, M1, 0);
    if (last_cfg_ok) begin errors = errors + 1; $display("ERROR: DELETE MAC khong ton tai phai tra ok=0"); end
    for (i = 0; i < 20; i = i + 1) do_learn({16'h0200, 24'h00AA00, i[7:0]}, i % 4);
    do_cfg(CFG_ADD_STATIC, 48'h02_00_00_BB_00_01, 4'b0001);
    do_cfg(CFG_ADD_STATIC, 48'h02_00_00_BB_00_02, 4'b0010);
    if (num_entries !== 22) begin errors = errors + 1; $display("ERROR: num_entries=%0d truoc flush", num_entries); end
    do_cfg(CFG_FLUSH_DYN, 0, 0);
    if (num_entries !== 2) begin errors = errors + 1; $display("ERROR: FLUSH_DYN con %0d entry", num_entries); end
    expect_entry(48'h02_00_00_BB_00_01, 1, 4'b0001, 1, "static con sau FLUSH_DYN");
    expect_entry({16'h0200, 24'h00AA00, 8'd5}, 0, 0, 0, "dong bi FLUSH_DYN");
    do_cfg(CFG_FLUSH_ALL, 0, 0);
    check_table_invariants();
    if (tbl_valid != 0) begin errors = errors + 1; $display("ERROR: FLUSH_ALL con %0d entry", tbl_valid); end

    //------------------------------------------------------------------
    $display("[9] Stress: 3000 learn / %0d MAC / 4 cong, aging song song", NPOOL);
    for (k = 0; k < NPOOL; k = k + 1) begin
      h = k * 32'd2654435761;
      // 1/4 so MAC co chung hash voi MAC truoc -> nhieu xung dot set
      pool[k] = (k % 4 == 3) ? same_hash(pool[k-1], k % 30) : {8'h02, 8'h00, h};
      last_port[k] = -1;
    end
    base_new = cnt_res[LRN_NEW]; base_aged = n_aged;
    cfg_age_ms = 1;
    // Sau 1000 learn dau chi hoc lai nua dau pool -> nua sau phai bi aging xoa
    for (i = 0; i < 3000; i = i + 1) begin
      k = (i < 1000) ? urand(NPOOL) : urand(NPOOL / 2);
      p = urand(NUM_PORTS);
      do_learn(pool[k], p);
      last_port[k] = p;
      repeat (urand(12)) @(negedge clk);
    end
    cfg_age_ms = 0;
    while (scan_busy) @(negedge clk);
    repeat (5) @(negedge clk);
    check_table_invariants();
    // Moi MAC con trong bang phai tro cong hoc gan nhat
    n_found = 0;
    for (k = 0; k < NPOOL; k = k + 1) begin
      lookup(pool[k]);
      if (lk_hit) begin
        n_found = n_found + 1;
        if (last_port[k] < 0 || lk_mask !== onehot(last_port[k])) begin
          errors = errors + 1;
          $display("ERROR: MAC %h tro mask %b, cong hoc gan nhat %0d", pool[k], lk_mask, last_port[k]);
        end
      end
    end
    if (n_found != tbl_valid) begin errors = errors + 1; $display("ERROR: bang co MAC la"); end
    if (num_entries !== (cnt_res[LRN_NEW] - base_new) - (n_aged - base_aged)) begin
      errors = errors + 1;
      $display("ERROR: num_entries=%0d != NEW(%0d) - aged(%0d)", num_entries,
               cnt_res[LRN_NEW] - base_new, n_aged - base_aged);
    end
    $display("    entries=%0d  NEW=%0d REFRESH=%0d MOVE=%0d EVICT=%0d aged=%0d sweeps=%0d",
             num_entries, cnt_res[LRN_NEW] - base_new, cnt_res[LRN_REFRESH], cnt_res[LRN_MOVE],
             cnt_res[LRN_EVICT], n_aged - base_aged, n_sweep);
    if (cnt_res[LRN_EVICT] < 5 || n_aged - base_aged < 5) begin
      errors = errors + 1; $display("ERROR: stress chua tao du EVICT / aging");
    end

    report("tb_mac_learning", errors);
    $finish;
  end

endmodule
