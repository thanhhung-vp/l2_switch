//==============================================================================
// axis_tx.sv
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
module axis_tx
  import l2_switch_pkg::*;
#(
  parameter int USER_W = 1
) (
  input  logic              clk,
  input  logic              rst_n,

  // AXIS 32-bit in
  input  logic [DATA_W-1:0] s_axis_tdata,
  input  logic [KEEP_W-1:0] s_axis_tkeep,
  input  logic              s_axis_tvalid,
  output logic              s_axis_tready,
  input  logic              s_axis_tlast,
  input  logic [USER_W-1:0] s_axis_tuser,

  // AXIS 8-bit out
  output logic [7:0]        m_axis_tdata,
  output logic              m_axis_tvalid,
  input  logic              m_axis_tready,
  output logic              m_axis_tlast,
  output logic [USER_W-1:0] m_axis_tuser
);

  localparam int IDX_W = $clog2(KEEP_W);

  //--------------------------------------------------------------------------
  // Input register slice
  //--------------------------------------------------------------------------
  logic [DATA_W-1:0] k_data;
  logic [KEEP_W-1:0] k_keep;
  logic              k_last;
  logic [USER_W-1:0] k_user;
  logic              k_valid;
  logic              k_ready;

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
  logic [DATA_W-1:0] b_data;
  logic [KEEP_W-1:0] b_keep;
  logic              b_last;
  logic [USER_W-1:0] b_user;
  logic              b_valid;
  logic [IDX_W-1:0]  idx;

  // Byte cuoi cua beat: idx + 1 >= so byte hop le
  // (TKEEP = 0 la vi pham quy uoc; ">=" dam bao khong treo neu gap)
  wire [IDX_W:0] nbytes    = keep_to_nbytes(b_keep);
  wire           last_byte = (({1'b0, idx} + 1'b1) >= nbytes);

  assign m_axis_tdata  = b_data[idx*8 +: 8];
  assign m_axis_tvalid = b_valid;
  assign m_axis_tlast  = b_last & last_byte;
  assign m_axis_tuser  = (b_last & last_byte) ? b_user : '0;

  wire m_hs = m_axis_tvalid & m_axis_tready;

  // Nhan beat moi khi chua co beat, hoac byte cuoi dang duoc gui di
  assign k_ready = ~b_valid | (m_axis_tready & last_byte);

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      b_valid <= 1'b0;
      idx     <= '0;
    end else if (k_valid && k_ready) begin
      b_valid <= 1'b1;
      idx     <= '0;
    end else if (m_hs) begin
      if (last_byte) b_valid <= 1'b0;
      else           idx     <= idx + 1'b1;
    end
  end

  always_ff @(posedge clk) begin
    if (k_valid && k_ready) begin
      b_data <= k_data;
      b_keep <= k_keep;
      b_last <= k_last;
      b_user <= k_user;
    end
  end

endmodule
