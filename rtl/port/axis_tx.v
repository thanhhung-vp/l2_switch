//==============================================================================
// axis_tx.v
// AXI4-Stream TX: chuyen luong 32-bit noi bo thanh luong byte 8-bit cho
// ethernet_tx / TEMAC.
//
//  - Input di qua axis_skid_buffer -> s_axis_tready registered.
//  - Moi beat 32-bit duoc tach thanh N byte, N = so bit 1 trong TKEEP
//    (TKEEP lien tuc tu LSB, chi beat TLAST duoc khac 1111).
//  - Byte cuoi cua beat cuoi mang TLAST; TUSER (abort/err) chi xuat o byte do.
//  - Khi byte cuoi cua beat dang duoc nhan, beat ke tiep duoc nap cung chu ky
//    -> luong byte lien tuc (khong bubble), quan trong vi TEMAC TX khong cho
//    phep TVALID ngat quang giua frame (underrun).
//==============================================================================
`timescale 1ns/1ps
module axis_tx (
  clk, rst_n,
  s_axis_tdata, s_axis_tkeep, s_axis_tvalid, s_axis_tready, s_axis_tlast, s_axis_tuser,
  m_axis_tdata, m_axis_tvalid, m_axis_tready, m_axis_tlast, m_axis_tuser
);

  `include "l2_switch_params.vh"

  parameter USER_W = 1;

  input  wire              clk;
  input  wire              rst_n;

  // AXIS 32-bit in
  input  wire [DATA_W-1:0] s_axis_tdata;
  input  wire [KEEP_W-1:0] s_axis_tkeep;
  input  wire              s_axis_tvalid;
  output wire              s_axis_tready;
  input  wire              s_axis_tlast;
  input  wire [USER_W-1:0] s_axis_tuser;

  // AXIS 8-bit out
  output wire [7:0]        m_axis_tdata;
  output wire              m_axis_tvalid;
  input  wire              m_axis_tready;
  output wire              m_axis_tlast;
  output wire [USER_W-1:0] m_axis_tuser;

  //--------------------------------------------------------------------------
  // Input register slice
  //--------------------------------------------------------------------------
  wire [DATA_W-1:0] k_data;
  wire [KEEP_W-1:0] k_keep;
  wire              k_last;
  wire [USER_W-1:0] k_user;
  wire              k_valid;
  wire              k_ready;

  axis_skid_buffer #(
    .DATA_W (DATA_W),
    .KEEP_W (KEEP_W),
    .USER_W (USER_W)
  ) u_in_skid (
    .clk           (clk),
    .rst_n         (rst_n),
    .s_axis_tdata  (s_axis_tdata),
    .s_axis_tkeep  (s_axis_tkeep),
    .s_axis_tlast  (s_axis_tlast),
    .s_axis_tuser  (s_axis_tuser),
    .s_axis_tvalid (s_axis_tvalid),
    .s_axis_tready (s_axis_tready),
    .m_axis_tdata  (k_data),
    .m_axis_tkeep  (k_keep),
    .m_axis_tlast  (k_last),
    .m_axis_tuser  (k_user),
    .m_axis_tvalid (k_valid),
    .m_axis_tready (k_ready)
  );

  //--------------------------------------------------------------------------
  // Beat dang duoc tach byte
  //--------------------------------------------------------------------------
  reg [DATA_W-1:0]     b_data;
  reg [KEEP_W-1:0]     b_keep;
  reg                  b_last;
  reg [USER_W-1:0]     b_user;
  reg                  b_valid;
  reg [KEEP_IDX_W-1:0] idx;

  // Byte cuoi cua beat: idx + 1 >= so byte hop le
  // (TKEEP = 0 la vi pham quy uoc; ">=" dam bao khong treo neu gap)
  wire [KEEP_IDX_W:0] nbytes    = keep_to_nbytes(b_keep);
  wire                last_byte = (({1'b0, idx} + 1'b1) >= nbytes);

  assign m_axis_tdata  = b_data[idx*8 +: 8];
  assign m_axis_tvalid = b_valid;
  assign m_axis_tlast  = b_last & last_byte;
  assign m_axis_tuser  = (b_last & last_byte) ? b_user : {USER_W{1'b0}};

  wire m_hs = m_axis_tvalid & m_axis_tready;

  // Nhan beat moi khi chua co beat, hoac byte cuoi dang duoc gui di
  assign k_ready = ~b_valid | (m_axis_tready & last_byte);

  always @(posedge clk) begin
    if (!rst_n) begin
      b_valid <= 1'b0;
      idx     <= {KEEP_IDX_W{1'b0}};
    end else if (k_valid && k_ready) begin
      b_valid <= 1'b1;
      idx     <= {KEEP_IDX_W{1'b0}};
    end else if (m_hs) begin
      if (last_byte) b_valid <= 1'b0;
      else           idx     <= idx + 1'b1;
    end
  end

  always @(posedge clk) begin
    if (k_valid && k_ready) begin
      b_data <= k_data;
      b_keep <= k_keep;
      b_last <= k_last;
      b_user <= k_user;
    end
  end

endmodule
