//==============================================================================
// axis_rx.sv
// AXI4-Stream RX: chuyen luong byte 8-bit (tu ethernet_rx) thanh luong 32-bit
// noi bo cua switch.
//
//  - Dong goi (pack) 4 byte/beat. Byte den truoc nam o lane thap:
//    byte 0 -> TDATA[7:0], byte 1 -> TDATA[15:8], ...
//  - Beat cuoi co the chua 1..4 byte: TKEEP = 0001 / 0011 / 0111 / 1111.
//    Cac byte khong hop le duoc dat ve 0.
//  - Dem do dai frame, phat hien:
//      * loi tu MAC (s_axis_tuser o tlast)
//      * runt     : len < MIN_FRAME_BYTES (60)
//      * oversize : len > MAX_FRAME_BYTES (1518)  (bo dem bao hoa o MAX+1)
//  - TUSER cua output (chi co nghia o beat TLAST):
//      m_axis_tuser[0]         = err
//      m_axis_tuser[LEN_W:1]   = do dai frame (byte)
//    Beat khong phai TLAST: TUSER = 0.
//  - Output di qua axis_skid_buffer -> TVALID/TREADY ra ngoai deu registered.
//==============================================================================
module axis_rx
  import l2_switch_pkg::*;
(
  input  logic                clk,
  input  logic                rst_n,

  // AXIS 8-bit in
  input  logic [7:0]          s_axis_tdata,
  input  logic                s_axis_tvalid,
  output logic                s_axis_tready,
  input  logic                s_axis_tlast,
  input  logic                s_axis_tuser,     // err @ tlast

  // AXIS 32-bit out
  output logic [DATA_W-1:0]   m_axis_tdata,
  output logic [KEEP_W-1:0]   m_axis_tkeep,
  output logic                m_axis_tvalid,
  input  logic                m_axis_tready,
  output logic                m_axis_tlast,
  output logic [LEN_W:0]      m_axis_tuser,     // {len, err} @ tlast

  // Thong ke (pulse 1 chu ky, cung luc frame ket thuc o input)
  output logic                stat_frame,
  output logic                stat_err_mac,
  output logic                stat_runt,
  output logic                stat_oversize
);

  localparam int IDX_W = $clog2(KEEP_W);

  //--------------------------------------------------------------------------
  // Thanh ghi dong goi + output noi bo (truoc skid buffer)
  //--------------------------------------------------------------------------
  logic [IDX_W-1:0]  idx;          // lane se ghi byte tiep theo
  logic [DATA_W-1:0] acc;          // beat dang gom
  logic [LEN_W-1:0]  len_cnt;      // so byte da nhan cua frame hien tai

  logic [DATA_W-1:0] o_data;
  logic [KEEP_W-1:0] o_keep;
  logic              o_last;
  logic [LEN_W:0]    o_user;
  logic              o_valid;
  logic              o_ready;

  // Chi nhan byte khi output noi bo con cho (o_ready den tu flop cua skid)
  assign s_axis_tready = ~o_valid | o_ready;
  wire   s_hs          = s_axis_tvalid & s_axis_tready;

  // Beat sau khi ghep byte hien tai
  logic [DATA_W-1:0] acc_next;
  always_comb begin
    acc_next = acc;
    acc_next[idx*8 +: 8] = s_axis_tdata;
  end

  // Do dai sau byte hien tai (bao hoa o MAX+1 de khong tran bo dem)
  wire [LEN_W-1:0] len_next = (len_cnt > LEN_W'(MAX_FRAME_BYTES)) ? len_cnt
                                                                  : len_cnt + 1'b1;

  wire runt     = (len_next < LEN_W'(MIN_FRAME_BYTES));
  wire oversize = (len_next > LEN_W'(MAX_FRAME_BYTES));
  wire err      = s_axis_tuser | runt | oversize;

  wire emit     = s_hs & ((idx == IDX_W'(KEEP_W - 1)) | s_axis_tlast);

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      idx     <= '0;
      acc     <= '0;
      len_cnt <= '0;
      o_valid <= 1'b0;
      o_data  <= '0;
      o_keep  <= '0;
      o_last  <= 1'b0;
      o_user  <= '0;
    end else begin
      if (o_valid && o_ready)
        o_valid <= 1'b0;

      if (s_hs) begin
        if (emit) begin
          o_valid <= 1'b1;
          o_data  <= acc_next;
          o_keep  <= nbytes_to_keep({1'b0, idx} + 1'b1);
          o_last  <= s_axis_tlast;
          o_user  <= s_axis_tlast ? {len_next, err} : '0;
          acc     <= '0;
          idx     <= '0;
        end else begin
          acc     <= acc_next;
          idx     <= idx + 1'b1;
        end
        len_cnt <= s_axis_tlast ? '0 : len_next;
      end
    end
  end

  // Thong ke
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      stat_frame    <= 1'b0;
      stat_err_mac  <= 1'b0;
      stat_runt     <= 1'b0;
      stat_oversize <= 1'b0;
    end else begin
      stat_frame    <= s_hs & s_axis_tlast;
      stat_err_mac  <= s_hs & s_axis_tlast & s_axis_tuser;
      stat_runt     <= s_hs & s_axis_tlast & runt;
      stat_oversize <= s_hs & s_axis_tlast & oversize;
    end
  end

  //--------------------------------------------------------------------------
  // Output register slice
  //--------------------------------------------------------------------------
  axis_skid_buffer #(
    .DATA_W (DATA_W),
    .KEEP_W (KEEP_W),
    .USER_W (LEN_W + 1)
  ) u_out_skid (
    .clk           (clk),
    .rst_n         (rst_n),
    .s_axis_tdata  (o_data),
    .s_axis_tkeep  (o_keep),
    .s_axis_tlast  (o_last),
    .s_axis_tuser  (o_user),
    .s_axis_tvalid (o_valid),
    .s_axis_tready (o_ready),
    .m_axis_tdata  (m_axis_tdata),
    .m_axis_tkeep  (m_axis_tkeep),
    .m_axis_tlast  (m_axis_tlast),
    .m_axis_tuser  (m_axis_tuser),
    .m_axis_tvalid (m_axis_tvalid),
    .m_axis_tready (m_axis_tready)
  );

endmodule
