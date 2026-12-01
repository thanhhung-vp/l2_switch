//==============================================================================
// ethernet_tx.sv
// Adapter giua datapath 8-bit cua switch va giao dien client TX cua
// Xilinx Tri-Mode Ethernet MAC (TEMAC).
//
// Phia TEMAC: tx_axis_mac_tdata[7:0], tvalid, tready, tlast, tuser
//   - TEMAC them preamble/SFD, FCS va IFG.
//   - Khi frame da bat dau, tvalid PHAI giu 1 lien tuc den tlast. Neu tvalid
//     ve 0 giua frame -> underrun; client bao bang tuser = 1, MAC se phat
//     frame voi ma loi (ben nhan se huy frame).
//
// Chinh sach:
//   - Binh thuong: pass-through (tready cua TEMAC di thang ve upstream).
//   - Upstream de trong (tvalid=0) giua frame -> chu dong ket thuc frame bang
//     1 beat {tlast=1, tuser=1}, dem underrun, roi bo phan con lai cua frame
//     upstream (FLUSH) den tlast.
//   - Upstream bao abort (s_axis_tuser=1 o tlast) -> chuyen thang thanh tuser
//     cua TEMAC.
// Trong switch hoan chinh, egress frame_buffer chi bat dau gui khi da co tron
// frame nen underrun khong xay ra; logic nay la lop bao ve cuoi cung.
//==============================================================================
module ethernet_tx (
  input  logic       clk,
  input  logic       rst_n,

  // AXIS 8-bit in (tu axis_tx)
  input  logic [7:0] s_axis_tdata,
  input  logic       s_axis_tvalid,
  output logic       s_axis_tready,
  input  logic       s_axis_tlast,
  input  logic       s_axis_tuser,      // abort @ tlast

  // TEMAC TX client
  output logic [7:0] tx_axis_mac_tdata,
  output logic       tx_axis_mac_tvalid,
  input  logic       tx_axis_mac_tready,
  output logic       tx_axis_mac_tlast,
  output logic       tx_axis_mac_tuser,

  // Thong ke (pulse)
  output logic       stat_tx_frame,
  output logic       stat_tx_underrun
);

  typedef enum logic [1:0] {
    S_IDLE  = 2'd0,   // giua 2 frame
    S_FRAME = 2'd1,   // dang truyen frame
    S_ABORT = 2'd2,   // phat beat ket thuc loi do underrun
    S_FLUSH = 2'd3    // bo phan con lai cua frame upstream
  } state_e;

  state_e state, state_nx;

  always_comb begin
    // Mac dinh: pass-through
    tx_axis_mac_tdata  = s_axis_tdata;
    tx_axis_mac_tvalid = s_axis_tvalid;
    tx_axis_mac_tlast  = s_axis_tlast;
    tx_axis_mac_tuser  = s_axis_tuser & s_axis_tlast;
    s_axis_tready      = tx_axis_mac_tready;
    state_nx           = state;

    case (state)
      S_IDLE: begin
        if (s_axis_tvalid && tx_axis_mac_tready && !s_axis_tlast)
          state_nx = S_FRAME;
      end
      S_FRAME: begin
        if (!s_axis_tvalid) begin
          // Underrun: ket thuc frame ngay trong chu ky nay
          tx_axis_mac_tvalid = 1'b1;
          tx_axis_mac_tdata  = 8'h00;
          tx_axis_mac_tlast  = 1'b1;
          tx_axis_mac_tuser  = 1'b1;
          s_axis_tready      = 1'b0;
          state_nx           = tx_axis_mac_tready ? S_FLUSH : S_ABORT;
        end else if (tx_axis_mac_tready && s_axis_tlast) begin
          state_nx = S_IDLE;
        end
      end
      S_ABORT: begin
        // Giu beat loi on dinh den khi TEMAC nhan (quy tac AXIS)
        tx_axis_mac_tvalid = 1'b1;
        tx_axis_mac_tdata  = 8'h00;
        tx_axis_mac_tlast  = 1'b1;
        tx_axis_mac_tuser  = 1'b1;
        s_axis_tready      = 1'b0;
        if (tx_axis_mac_tready) state_nx = S_FLUSH;
      end
      S_FLUSH: begin
        tx_axis_mac_tvalid = 1'b0;
        tx_axis_mac_tlast  = 1'b0;
        tx_axis_mac_tuser  = 1'b0;
        s_axis_tready      = 1'b1;
        if (s_axis_tvalid && s_axis_tlast) state_nx = S_IDLE;
      end
      default: state_nx = S_IDLE;
    endcase
  end

  wire underrun_ev = (state == S_FRAME) && !s_axis_tvalid;

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      state            <= S_IDLE;
      stat_tx_frame    <= 1'b0;
      stat_tx_underrun <= 1'b0;
    end else begin
      state            <= state_nx;
      stat_tx_frame    <= tx_axis_mac_tvalid & tx_axis_mac_tready & tx_axis_mac_tlast;
      stat_tx_underrun <= underrun_ev;   // chi 1 pulse: lan sau state != S_FRAME
    end
  end

endmodule
