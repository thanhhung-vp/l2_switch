//==============================================================================
// axis_skid_buffer.sv
// AXI4-Stream register slice 2 entry ("skid buffer").
//
//  - Moi tin hieu ra (m_axis_*) va s_axis_tready deu la output cua flip-flop
//    -> cat duong to hop TREADY/TVALID dai giua cac module, giup dat timing.
//  - Khong mat du lieu khi m_axis_tready = 0: neu output register dang bi giu
//    (TVALID=1, TREADY=0) ma upstream van day 1 beat (vi s_axis_tready da la 1
//    o chu ky truoc), beat do duoc cat vao thanh ghi "skid".
//  - Throughput 100%: khi downstream luon san sang, 1 beat/chu ky.
//
// Quy tac AXI4-Stream duoc dam bao o phia master (m_axis):
//  - Khi TVALID=1 va TREADY=0, TDATA/TKEEP/TLAST/TUSER giu nguyen.
//  - TVALID khong phu thuoc to hop vao TREADY.
//==============================================================================
module axis_skid_buffer #(
  parameter int DATA_W = 32,
  parameter int KEEP_W = (DATA_W + 7) / 8,
  parameter int USER_W = 1
) (
  input  logic              clk,
  input  logic              rst_n,

  // Slave (upstream)
  input  logic [DATA_W-1:0] s_axis_tdata,
  input  logic [KEEP_W-1:0] s_axis_tkeep,
  input  logic              s_axis_tlast,
  input  logic [USER_W-1:0] s_axis_tuser,
  input  logic              s_axis_tvalid,
  output logic              s_axis_tready,

  // Master (downstream)
  output logic [DATA_W-1:0] m_axis_tdata,
  output logic [KEEP_W-1:0] m_axis_tkeep,
  output logic              m_axis_tlast,
  output logic [USER_W-1:0] m_axis_tuser,
  output logic              m_axis_tvalid,
  input  logic              m_axis_tready
);

  localparam int W = USER_W + 1 + KEEP_W + DATA_W;

  logic [W-1:0] s_bus;
  logic [W-1:0] m_bus;
  logic [W-1:0] skid_bus;
  logic         skid_valid;

  assign s_bus = {s_axis_tuser, s_axis_tlast, s_axis_tkeep, s_axis_tdata};
  assign {m_axis_tuser, m_axis_tlast, m_axis_tkeep, m_axis_tdata} = m_bus;

  // Nhan du lieu moi khi skid trong (skid_valid la flop -> tready registered)
  assign s_axis_tready = ~skid_valid;

  // Output register duoc nap khi dang rong hoac beat hien tai vua duoc nhan
  wire load_out = ~m_axis_tvalid | m_axis_tready;

  // Control path (co reset)
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      m_axis_tvalid <= 1'b0;
      skid_valid    <= 1'b0;
    end else if (load_out) begin
      if (skid_valid) begin
        m_axis_tvalid <= 1'b1;          // xa skid ra output
        skid_valid    <= 1'b0;
      end else begin
        m_axis_tvalid <= s_axis_tvalid; // pass-through 1 tang thanh ghi
      end
    end else if (s_axis_tvalid && !skid_valid) begin
      skid_valid <= 1'b1;               // output dang ket -> cat vao skid
    end
  end

  // Data path (khong can reset -> it tai nguyen, timing tot hon)
  always_ff @(posedge clk) begin
    if (load_out)
      m_bus <= skid_valid ? skid_bus : s_bus;
    if (!skid_valid)
      skid_bus <= s_bus;
  end

endmodule
