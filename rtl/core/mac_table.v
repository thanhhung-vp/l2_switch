//==============================================================================
// mac_table.v
// MAC Address Table (Forwarding DataBase - FDB): bo nho BRAM true-dual-port.
//
//   Moi dia chi = 1 set gom MAC_WAYS entry (mac table hash 2-way set-assoc.)
//   Entry (56 bit, bo tri trong l2_switch_params.vh):
//     [valid | static | age(2) | mac(48) | port_mask(NUM_PORTS)]
//   Mac dinh 512 set x 112 bit -> Vivado suy ra 2 x RAMB36 (512 x 72).
//
//   Port A: chi doc  - danh cho MAC lookup (tra DA), tre 1 chu ky.
//   Port B: doc/ghi  - danh cho MAC learning / aging / cau hinh,
//           che do READ_FIRST (b_dout = gia tri TRUOC khi ghi).
//
// Va cham: port A doc cung dia chi port B dang ghi trong cung chu ky. Cung
// clock + port ghi o READ_FIRST -> port A doc ra du lieu cu. Ket qua xau nhat
// la 1 frame bi flood thay vi unicast (vo hai). Switch core (Phase 7) xu ly
// tuan tu tung descriptor nen hiem khi xay ra.
//
// BRAM khong co reset: noi dung duoc xoa boi mac_learning sau moi reset.
// Khoi initial chi dat gia tri luc nap bitstream / bat dau mo phong.
//==============================================================================
`timescale 1ns/1ps
module mac_table #(
  parameter AW = 9,                    // log2(so set)
  parameter W  = 112                   // bit / set
) (
  input  wire          clk,

  // Port A: lookup (chi doc)
  input  wire          a_en,
  input  wire [AW-1:0] a_addr,
  output reg  [W-1:0]  a_dout,

  // Port B: learning / aging / cau hinh (doc-ghi, READ_FIRST)
  input  wire          b_en,
  input  wire          b_we,
  input  wire [AW-1:0] b_addr,
  input  wire [W-1:0]  b_din,
  output reg  [W-1:0]  b_dout
);

  (* ram_style = "block" *)
  reg [W-1:0] mem [0:(1<<AW)-1];

  integer i;
  initial begin
    for (i = 0; i < (1 << AW); i = i + 1)
      mem[i] = {W{1'b0}};
    a_dout = {W{1'b0}};
    b_dout = {W{1'b0}};
  end

  always @(posedge clk) begin
    if (a_en)
      a_dout <= mem[a_addr];
  end

  always @(posedge clk) begin
    if (b_en) begin
      b_dout <= mem[b_addr];           // READ_FIRST
      if (b_we)
        mem[b_addr] <= b_din;
    end
  end

endmodule
