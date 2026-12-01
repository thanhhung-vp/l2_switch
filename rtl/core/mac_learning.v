//==============================================================================
// mac_learning.v
// MAC Learning + Aging + cau hinh bang MAC. So huu DUY NHAT port B cua
// mac_table -> moi thao tac sua bang duoc tuan tu hoa, khong co xung dot ghi.
//
// Moi thao tac tren 1 set la read-modify-write NGUYEN TU 3 chu ky:
//   S_IDLE : chon yeu cau (uu tien cfg > learn <-> aging xen ke), phat lenh doc
//   S_CMP  : b_dout hop le -> chot set, so khop MAC voi 2 way (co thanh ghi)
//   S_WR   : tinh set moi tu gia tri da chot, ghi lai
// Thao tac ke tiep chi doc sau khi lan ghi truoc da xong -> khong RAW hazard.
//
// LEARN (learn_valid/learn_ready): hoc SA tu frame TOT.
//   SA multicast/0  -> SKIP     (khong truy cap bang)
//   hit, static     -> STATIC   (khong sua: entry tinh luon thang)
//   hit, cung cong  -> REFRESH  (age = 0)
//   hit, khac cong  -> MOVE     (station move: cap nhat cong, age = 0)
//   miss, con trong -> NEW
//   miss, set day   -> EVICT    (thay entry dong co age lon nhat, hoa -> way 0)
//   miss, 2 static  -> FULL     (khong hoc; frame van duoc flood)
//
// AGING: moi cfg_age_ms mili-giay quet ca bang (1 set / 3 chu ky, xen ke voi
//   learn). Entry dong: age == 3 -> xoa, nguoc lai age + 1. Learn hit -> age=0.
//   Entry khong duoc lam moi bi xoa sau [3, 4] chu ky tick
//   => voi cfg_age_ms = A/3, thoi gian song nam trong [A, 4A/3].
//   cfg_age_ms = 0: tat aging.
//
// CAU HINH (cfg_valid/cfg_ready -> cfg_done, cfg_ok):
//   CFG_ADD_STATIC : them/ghi de entry tinh {cfg_mac, cfg_mask} (mask nhieu bit
//                    cho multicast; mask = 0 = loc bo frame toi MAC do)
//   CFG_DELETE     : xoa entry theo MAC (ok = 0 neu khong co)
//   CFG_FLUSH_DYN  : xoa moi entry dong (quet ca bang)
//   CFG_FLUSH_ALL  : xoa toan bo bang (ghi 0 lien tiep)
//   Chi 1 lenh cau hinh tai 1 thoi diem: cho cfg_done truoc lenh ke tiep.
//
// INIT: sau reset ghi 0 toan bo 512 set (BRAM khong co reset), init_done = 1.
//==============================================================================
`timescale 1ns/1ps
module mac_learning (
  clk, rst_n,
  learn_valid, learn_ready, learn_mac, learn_port,
  res_valid, res_code,
  cfg_valid, cfg_ready, cfg_op, cfg_mac, cfg_mask, cfg_done, cfg_ok,
  cfg_age_ms,
  init_done, num_entries, scan_busy, stat_aged,
  b_en, b_we, b_addr, b_din, b_dout
);

  `include "l2_switch_params.vh"

  parameter CLK_PER_MS = 125000;         // so chu ky clk trong 1 ms (125 MHz)

  localparam CNT_W = $clog2(MAC_SETS * MAC_WAYS + 1);   // 11 bit: 0..1024

  input  wire                    clk;
  input  wire                    rst_n;

  // Yeu cau learn (tu switch_core, 1 lan / frame tot)
  input  wire                    learn_valid;
  output wire                    learn_ready;
  input  wire [47:0]             learn_mac;
  input  wire [PORT_W-1:0]       learn_port;

  // Ket qua learn (xung)
  output reg                     res_valid;
  output reg  [2:0]              res_code;     // LRN_*

  // Cau hinh
  input  wire                    cfg_valid;
  output wire                    cfg_ready;
  input  wire [1:0]              cfg_op;       // CFG_*
  input  wire [47:0]             cfg_mac;
  input  wire [NUM_PORTS-1:0]    cfg_mask;
  output reg                     cfg_done;     // xung khi lenh hoan tat
  output reg                     cfg_ok;
  input  wire [31:0]             cfg_age_ms;   // chu ky tick aging (ms), 0 = tat

  // Trang thai
  output reg                     init_done;
  output reg  [CNT_W-1:0]        num_entries;
  output wire                    scan_busy;
  output reg  [1:0]              stat_aged;    // so entry bi aging xoa (xung)

  // mac_table port B
  output reg                     b_en;
  output reg                     b_we;
  output reg  [MAC_IDX_W-1:0]    b_addr;
  output reg  [MAC_SET_W-1:0]    b_din;
  input  wire [MAC_SET_W-1:0]    b_dout;

  //--------------------------------------------------------------------------
  // Trang thai FSM va loai thao tac
  //--------------------------------------------------------------------------
  localparam [1:0] S_INIT = 2'd0, S_IDLE = 2'd1, S_CMP = 2'd2, S_WR = 2'd3;
  localparam [2:0] OP_LEARN = 3'd0, OP_ADD = 3'd1, OP_DEL = 3'd2,
                   OP_AGE   = 3'd3, OP_FLUSHD = 3'd4;
  localparam [MAC_IDX_W-1:0] LAST_SET = {MAC_IDX_W{1'b1}};   // MAC_SETS - 1 (luy thua 2)

  reg [1:0]            state;
  reg [2:0]            op_q;
  reg [47:0]           mac_q;
  reg [NUM_PORTS-1:0]  mask_q;
  reg [MAC_IDX_W-1:0]  addr_q;
  reg [MAC_SET_W-1:0]  set_q;
  reg                  hit0_q, hit1_q;

  reg [MAC_IDX_W-1:0]  init_idx;
  reg                  clear_is_cfg;     // S_INIT do lenh FLUSH_ALL
  reg                  scan_active;
  reg                  scan_flush;       // 1: quet FLUSH_DYN, 0: quet aging
  reg                  age_pending;
  reg                  scan_turn;        // xen ke learn / aging
  reg [MAC_IDX_W-1:0]  scan_idx;
  reg                  age_tick;

  assign scan_busy = scan_active;

  //--------------------------------------------------------------------------
  // Giai ma entry
  //--------------------------------------------------------------------------
  function [MAC_ENTRY_W-1:0] mk_entry;
    input                 st;
    input [47:0]          mac;
    input [NUM_PORTS-1:0] mask;
    begin
      mk_entry = {1'b1, st, {AGE_W{1'b0}}, mac, mask};
    end
  endfunction

  wire [MAC_ENTRY_W-1:0] w0 = set_q[0 +: MAC_ENTRY_W];
  wire [MAC_ENTRY_W-1:0] w1 = set_q[MAC_ENTRY_W +: MAC_ENTRY_W];
  wire                   v0 = w0[ME_VALID],  v1 = w1[ME_VALID];
  wire                   st0 = w0[ME_STATIC], st1 = w1[ME_STATIC];
  wire [AGE_W-1:0]       age0 = w0[ME_AGE_LSB +: AGE_W];
  wire [AGE_W-1:0]       age1 = w1[ME_AGE_LSB +: AGE_W];

  // So khop o S_CMP (tu b_dout truc tiep)
  wire [MAC_ENTRY_W-1:0] r0 = b_dout[0 +: MAC_ENTRY_W];
  wire [MAC_ENTRY_W-1:0] r1 = b_dout[MAC_ENTRY_W +: MAC_ENTRY_W];
  wire hit0_now = r0[ME_VALID] && (r0[ME_MAC_LSB +: 48] == mac_q);
  wire hit1_now = r1[ME_VALID] && (r1[ME_MAC_LSB +: 48] == mac_q);

  // Way bi thay khi set day: tranh static, chon age lon nhat, hoa -> way 0
  wire victim = st0 ? 1'b1 : st1 ? 1'b0 : (age1 > age0);

  //--------------------------------------------------------------------------
  // Chon yeu cau o S_IDLE
  //--------------------------------------------------------------------------
  wire cfg_busy      = scan_active & scan_flush;      // FLUSH_DYN chua xong
  wire cfg_is_flushd = (cfg_op == CFG_FLUSH_DYN);
  assign cfg_ready   = (state == S_IDLE) && !cfg_busy && !(cfg_is_flushd && scan_active);
  wire cfg_fire      = cfg_valid && cfg_ready;

  assign learn_ready = (state == S_IDLE) && !cfg_valid && !(scan_active && scan_turn);
  wire learn_fire    = learn_valid && learn_ready;
  wire learn_skip    = is_mcast(learn_mac) || (learn_mac == 48'h0);

  wire scan_fire     = (state == S_IDLE) && !cfg_valid && scan_active &&
                       (scan_turn || !learn_valid);

  wire [NUM_PORTS-1:0] learn_onehot = {{(NUM_PORTS-1){1'b0}}, 1'b1} << learn_port;

  //--------------------------------------------------------------------------
  // Tinh set moi o S_WR (to hop, tu gia tri da chot)
  //--------------------------------------------------------------------------
  reg [MAC_SET_W-1:0]   new_set;
  reg                   do_write;
  reg [2:0]             rcode;
  reg                   c_ok;
  reg                   inc;
  reg [1:0]             dec;

  always @* begin
    new_set  = set_q;
    do_write = 1'b0;
    rcode    = LRN_SKIP;
    c_ok     = 1'b0;
    inc      = 1'b0;
    dec      = 2'd0;
    case (op_q)
      OP_LEARN: begin
        if (hit0_q || hit1_q) begin
          if (hit0_q ? st0 : st1) begin
            rcode = LRN_STATIC;
          end else begin
            rcode = ((hit0_q ? w0[ME_MASK_LSB +: NUM_PORTS] : w1[ME_MASK_LSB +: NUM_PORTS]) == mask_q)
                    ? LRN_REFRESH : LRN_MOVE;
            do_write = 1'b1;
            if (hit0_q) new_set[0 +: MAC_ENTRY_W]           = mk_entry(1'b0, mac_q, mask_q);
            else        new_set[MAC_ENTRY_W +: MAC_ENTRY_W] = mk_entry(1'b0, mac_q, mask_q);
          end
        end else if (!v0) begin
          rcode = LRN_NEW; inc = 1'b1; do_write = 1'b1;
          new_set[0 +: MAC_ENTRY_W] = mk_entry(1'b0, mac_q, mask_q);
        end else if (!v1) begin
          rcode = LRN_NEW; inc = 1'b1; do_write = 1'b1;
          new_set[MAC_ENTRY_W +: MAC_ENTRY_W] = mk_entry(1'b0, mac_q, mask_q);
        end else if (st0 && st1) begin
          rcode = LRN_FULL;
        end else begin
          rcode = LRN_EVICT; do_write = 1'b1;
          if (victim) new_set[MAC_ENTRY_W +: MAC_ENTRY_W] = mk_entry(1'b0, mac_q, mask_q);
          else        new_set[0 +: MAC_ENTRY_W]           = mk_entry(1'b0, mac_q, mask_q);
        end
      end

      OP_ADD: begin
        c_ok = 1'b1; do_write = 1'b1;
        if (hit0_q)       new_set[0 +: MAC_ENTRY_W]           = mk_entry(1'b1, mac_q, mask_q);
        else if (hit1_q)  new_set[MAC_ENTRY_W +: MAC_ENTRY_W] = mk_entry(1'b1, mac_q, mask_q);
        else if (!v0) begin
          inc = 1'b1;     new_set[0 +: MAC_ENTRY_W]           = mk_entry(1'b1, mac_q, mask_q);
        end else if (!v1) begin
          inc = 1'b1;     new_set[MAC_ENTRY_W +: MAC_ENTRY_W] = mk_entry(1'b1, mac_q, mask_q);
        end else if (st0 && st1) begin
          c_ok = 1'b0; do_write = 1'b0;                     // khong con cho
        end else if (victim)
                          new_set[MAC_ENTRY_W +: MAC_ENTRY_W] = mk_entry(1'b1, mac_q, mask_q);
        else              new_set[0 +: MAC_ENTRY_W]           = mk_entry(1'b1, mac_q, mask_q);
      end

      OP_DEL: begin
        if (hit0_q || hit1_q) begin
          c_ok = 1'b1; do_write = 1'b1; dec = 2'd1;
          if (hit0_q) new_set[0 +: MAC_ENTRY_W]           = {MAC_ENTRY_W{1'b0}};
          else        new_set[MAC_ENTRY_W +: MAC_ENTRY_W] = {MAC_ENTRY_W{1'b0}};
        end
      end

      OP_AGE: begin
        do_write = (v0 && !st0) || (v1 && !st1);
        if (v0 && !st0) begin
          if (age0 == {AGE_W{1'b1}}) begin
            new_set[0 +: MAC_ENTRY_W] = {MAC_ENTRY_W{1'b0}}; dec = dec + 2'd1;
          end else
            new_set[ME_AGE_LSB +: AGE_W] = age0 + 1'b1;
        end
        if (v1 && !st1) begin
          if (age1 == {AGE_W{1'b1}}) begin
            new_set[MAC_ENTRY_W +: MAC_ENTRY_W] = {MAC_ENTRY_W{1'b0}}; dec = dec + 2'd1;
          end else
            new_set[MAC_ENTRY_W + ME_AGE_LSB +: AGE_W] = age1 + 1'b1;
        end
      end

      default: begin // OP_FLUSHD
        do_write = (v0 && !st0) || (v1 && !st1);
        if (v0 && !st0) begin new_set[0 +: MAC_ENTRY_W]           = {MAC_ENTRY_W{1'b0}}; dec = dec + 2'd1; end
        if (v1 && !st1) begin new_set[MAC_ENTRY_W +: MAC_ENTRY_W] = {MAC_ENTRY_W{1'b0}}; dec = dec + 2'd1; end
      end
    endcase
  end

  //--------------------------------------------------------------------------
  // Port B (to hop theo trang thai)
  //--------------------------------------------------------------------------
  always @* begin
    b_en   = 1'b0;
    b_we   = 1'b0;
    b_addr = addr_q;
    b_din  = new_set;
    case (state)
      S_INIT: begin
        b_en = 1'b1; b_we = 1'b1; b_addr = init_idx; b_din = {MAC_SET_W{1'b0}};
      end
      S_IDLE: begin
        if (cfg_fire && (cfg_op == CFG_ADD_STATIC || cfg_op == CFG_DELETE)) begin
          b_en = 1'b1; b_addr = mac_hash(cfg_mac);
        end else if (learn_fire && !learn_skip) begin
          b_en = 1'b1; b_addr = mac_hash(learn_mac);
        end else if (scan_fire) begin
          b_en = 1'b1; b_addr = scan_idx;
        end
      end
      S_WR: begin
        b_en = do_write; b_we = do_write;
      end
      default: ;
    endcase
  end

  //--------------------------------------------------------------------------
  // Bo chia tan aging: ms_tick -> age_tick moi cfg_age_ms ms
  //--------------------------------------------------------------------------
  reg [31:0] ms_cnt, age_cnt;

  always @(posedge clk) begin
    if (!rst_n) begin
      ms_cnt   <= 32'd0;
      age_cnt  <= 32'd0;
      age_tick <= 1'b0;
    end else begin
      age_tick <= 1'b0;
      if (ms_cnt == CLK_PER_MS - 1) begin
        ms_cnt <= 32'd0;
        if (cfg_age_ms == 32'd0)
          age_cnt <= 32'd0;
        else if (age_cnt >= cfg_age_ms - 1) begin
          age_cnt  <= 32'd0;
          age_tick <= 1'b1;
        end else
          age_cnt <= age_cnt + 32'd1;
      end else
        ms_cnt <= ms_cnt + 32'd1;
    end
  end

  //--------------------------------------------------------------------------
  // FSM chinh
  //--------------------------------------------------------------------------
  always @(posedge clk) begin
    if (!rst_n) begin
      state        <= S_INIT;
      init_idx     <= {MAC_IDX_W{1'b0}};
      init_done    <= 1'b0;
      clear_is_cfg <= 1'b0;
      op_q         <= OP_LEARN;
      mac_q        <= 48'h0;
      mask_q       <= {NUM_PORTS{1'b0}};
      addr_q       <= {MAC_IDX_W{1'b0}};
      set_q        <= {MAC_SET_W{1'b0}};
      hit0_q       <= 1'b0;
      hit1_q       <= 1'b0;
      scan_active  <= 1'b0;
      scan_flush   <= 1'b0;
      scan_idx     <= {MAC_IDX_W{1'b0}};
      age_pending  <= 1'b0;
      scan_turn    <= 1'b0;
      num_entries  <= {CNT_W{1'b0}};
      res_valid    <= 1'b0;
      res_code     <= LRN_SKIP;
      cfg_done     <= 1'b0;
      cfg_ok       <= 1'b0;
      stat_aged    <= 2'd0;
    end else begin
      res_valid <= 1'b0;
      cfg_done  <= 1'b0;
      stat_aged <= 2'd0;

      case (state)
        //------------------------------------------------------------------
        S_INIT: begin
          init_idx <= init_idx + 1'b1;
          if (init_idx == LAST_SET) begin
            state       <= S_IDLE;
            init_done   <= 1'b1;
            num_entries <= {CNT_W{1'b0}};
            if (clear_is_cfg) begin
              cfg_done     <= 1'b1;
              cfg_ok       <= 1'b1;
              clear_is_cfg <= 1'b0;
            end
          end
        end

        //------------------------------------------------------------------
        S_IDLE: begin
          if (cfg_fire) begin
            case (cfg_op)
              CFG_ADD_STATIC, CFG_DELETE: begin
                op_q   <= (cfg_op == CFG_ADD_STATIC) ? OP_ADD : OP_DEL;
                mac_q  <= cfg_mac;
                mask_q <= cfg_mask;
                addr_q <= mac_hash(cfg_mac);
                state  <= S_CMP;
              end
              CFG_FLUSH_DYN: begin
                scan_active <= 1'b1;
                scan_flush  <= 1'b1;
                scan_idx    <= {MAC_IDX_W{1'b0}};
              end
              default: begin  // CFG_FLUSH_ALL
                state        <= S_INIT;
                init_idx     <= {MAC_IDX_W{1'b0}};
                clear_is_cfg <= 1'b1;
                scan_active  <= 1'b0;
                scan_flush   <= 1'b0;
                age_pending  <= 1'b0;
              end
            endcase
          end else if (learn_fire) begin
            if (learn_skip) begin
              res_valid <= 1'b1;
              res_code  <= LRN_SKIP;
            end else begin
              op_q   <= OP_LEARN;
              mac_q  <= learn_mac;
              mask_q <= learn_onehot;
              addr_q <= mac_hash(learn_mac);
              state  <= S_CMP;
            end
          end else if (scan_fire) begin
            op_q   <= scan_flush ? OP_FLUSHD : OP_AGE;
            addr_q <= scan_idx;
            state  <= S_CMP;
          end
        end

        //------------------------------------------------------------------
        S_CMP: begin
          set_q  <= b_dout;
          hit0_q <= hit0_now;
          hit1_q <= hit1_now;
          state  <= S_WR;
        end

        //------------------------------------------------------------------
        S_WR: begin
          state       <= S_IDLE;
          num_entries <= num_entries + {{(CNT_W-1){1'b0}}, inc} - {{(CNT_W-2){1'b0}}, dec};
          case (op_q)
            OP_LEARN: begin
              res_valid <= 1'b1;
              res_code  <= rcode;
              scan_turn <= 1'b1;
            end
            OP_ADD, OP_DEL: begin
              cfg_done <= 1'b1;
              cfg_ok   <= c_ok;
            end
            default: begin  // OP_AGE / OP_FLUSHD
              scan_turn <= 1'b0;
              if (op_q == OP_AGE) stat_aged <= dec;
              scan_idx  <= scan_idx + 1'b1;
              if (scan_idx == LAST_SET) begin
                if (scan_flush) begin
                  cfg_done <= 1'b1;
                  cfg_ok   <= 1'b1;
                end
                scan_flush <= 1'b0;
                if (age_pending) begin
                  scan_active <= 1'b1;            // luot aging dang cho
                  scan_idx    <= {MAC_IDX_W{1'b0}};
                  age_pending <= 1'b0;
                end else
                  scan_active <= 1'b0;
              end
            end
          endcase
        end
      endcase

      //--------------------------------------------------------------------
      // Tick aging: bat dau quet neu ranh, nguoc lai ghi nhan 1 luot cho
      //--------------------------------------------------------------------
      if (age_tick && state != S_INIT) begin
        if (!scan_active && !(cfg_fire && (cfg_is_flushd || cfg_op == CFG_FLUSH_ALL))) begin
          scan_active <= 1'b1;
          scan_flush  <= 1'b0;
          scan_idx    <= {MAC_IDX_W{1'b0}};
        end else
          age_pending <= 1'b1;
      end
    end
  end

endmodule
