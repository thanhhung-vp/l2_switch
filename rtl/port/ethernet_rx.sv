//==============================================================================
// ethernet_rx.sv
// Adapter giua giao dien client RX cua Xilinx Tri-Mode Ethernet MAC (TEMAC)
// va datapath noi bo cua switch.
//
// Phia TEMAC (domain rx_clk = rx_mac_aclk, lay tu PHY):
//   rx_axis_mac_tdata[7:0], tvalid, tlast, tuser
//   - KHONG co tready: MAC khong the bi backpressure, moi byte phai duoc nhan.
//   - tuser = 1 cung luc voi tlast -> frame loi (FCS sai, alignment, ...).
//   - Preamble/SFD da bi TEMAC bo; FCS duoc TEMAC kiem tra va bo.
//
// Phia core (domain clk, 125 MHz): AXI4-Stream 8-bit co tready.
//   m_axis_tuser = 1 o beat tlast -> frame loi, downstream phai huy frame.
//
// CDC: async_fifo (Gray code). Chinh sach tran (overflow) - khong bao gio
// cat cut mot frame "tot":
//   (a) Bat dau frame ma FIFO khong con cho -> bo ca frame (khong ghi gi).
//   (b) Dang giua frame ma FIFO het cho -> ghi 1 beat ket thuc
//       {tlast=1, tuser=1} vao slot du tru, roi bo phan con lai cua frame.
//   Mot slot luon duoc du tru cho beat ket thuc o truong hop (b).
//==============================================================================
module ethernet_rx #(
  parameter int FIFO_AW = 6             // async FIFO 64 entry
) (
  // ---------------- TEMAC RX client (rx_clk domain) ----------------
  input  logic       rx_clk,
  input  logic       rx_rst_n,
  input  logic [7:0] rx_axis_mac_tdata,
  input  logic       rx_axis_mac_tvalid,
  input  logic       rx_axis_mac_tlast,
  input  logic       rx_axis_mac_tuser,
  output logic       rx_overflow,       // pulse (rx_clk): 1 frame bi bo/cat do tran

  // ---------------- Core (clk domain) ----------------
  input  logic       clk,
  input  logic       rst_n,
  output logic [7:0] m_axis_tdata,
  output logic       m_axis_tvalid,
  input  logic       m_axis_tready,
  output logic       m_axis_tlast,
  output logic       m_axis_tuser       // 1 o tlast = frame loi
);

  localparam int DEPTH = 1 << FIFO_AW;

  logic [9:0]       wr_data;
  logic             wr_en;
  logic             wr_full;
  logic [FIFO_AW:0] wr_level;
  logic [9:0]       rd_data;

  // Con cho cho 1 byte du lieu, van giu lai 1 slot cho beat ket thuc
  wire room_data = (wr_level < (FIFO_AW+1)'(DEPTH - 1));

  logic in_frame;   // da ghi it nhat 1 byte cua frame hien tai
  logic discard;    // dang bo phan con lai cua frame

  //--------------------------------------------------------------------------
  // Quyet dinh ghi (to hop)
  //--------------------------------------------------------------------------
  always_comb begin
    wr_en   = 1'b0;
    wr_data = {rx_axis_mac_tuser & rx_axis_mac_tlast, rx_axis_mac_tlast, rx_axis_mac_tdata};
    if (rx_axis_mac_tvalid && !discard) begin
      if (room_data) begin
        wr_en = 1'b1;                       // ghi byte binh thuong
      end else if (in_frame) begin
        wr_en   = 1'b1;                     // (b) beat ket thuc loi
        wr_data = {1'b1, 1'b1, 8'h00};
      end
      // (a) !in_frame && !room_data -> khong ghi, bo ca frame
    end
  end

  //--------------------------------------------------------------------------
  // Trang thai frame (rx_clk)
  //--------------------------------------------------------------------------
  always_ff @(posedge rx_clk) begin
    if (!rx_rst_n) begin
      in_frame    <= 1'b0;
      discard     <= 1'b0;
      rx_overflow <= 1'b0;
    end else begin
      rx_overflow <= 1'b0;
      if (rx_axis_mac_tvalid) begin
        if (discard) begin
          if (rx_axis_mac_tlast) discard <= 1'b0;
        end else if (room_data) begin
          in_frame <= ~rx_axis_mac_tlast;
        end else begin
          rx_overflow <= 1'b1;
          in_frame    <= 1'b0;
          discard     <= ~rx_axis_mac_tlast;
        end
      end
    end
  end

  //--------------------------------------------------------------------------
  // CDC FIFO
  //--------------------------------------------------------------------------
  async_fifo #(
    .WIDTH (10),
    .AW    (FIFO_AW)
  ) u_cdc_fifo (
    .wr_clk   (rx_clk),
    .wr_rst_n (rx_rst_n),
    .wr_data  (wr_data),
    .wr_en    (wr_en),
    .wr_full  (wr_full),
    .wr_level (wr_level),
    .rd_clk   (clk),
    .rd_rst_n (rst_n),
    .rd_data  (rd_data),
    .rd_valid (m_axis_tvalid),
    .rd_ready (m_axis_tready)
  );

  assign m_axis_tdata = rd_data[7:0];
  assign m_axis_tlast = rd_data[8];
  assign m_axis_tuser = rd_data[9];

  // wr_full khong bao gio duoc dat toi khi dang ghi (xem chinh sach tren)
  wire unused_ok = wr_full;

endmodule
