//==============================================================================
// tb_utils.vh
// Ham tien ich dung chung cho testbench (Verilog-2001).
// `include "tb_utils.vh" BEN TRONG module testbench.
//
// NOI DUNG FRAME TAT DINH: byte thu i cua frame co ma so id duoc tinh bang
// frame_byte(id, i). Phia gui va phia kiem tra deu goi cung ham nay, nen
// testbench khong can luu frame (Verilog khong co queue/struct).
//   byte 0..5  : DA  = 02:00:00:00:00:01
//   byte 6..11 : SA  = 02:AA:<id 32 bit>   -> phia nhan doc lai id tu SA
//   byte 12..13: EtherType = 0x0800
//   byte 14..  : payload gia ngau nhien theo (id, i)
//
// QUY UOC TIMING (tranh race giua TB va DUT tren moi simulator):
//   - Stimulus do TB lai (TVALID/TDATA/TREADY/reset) chi doi O CANH XUONG,
//     bang phep gan blocking.
//   - DUT va monitor lay mau o CANH LEN.
//   - Source doc TREADY 1 ns sau canh xuong: gia tri nay giu nguyen den canh
//     len ke tiep, nen biet chac handshake co xay ra hay khong.
//   - Loi: $display("ERROR: ...") va tang bien dem, khong dung $stop/$fatal.
//==============================================================================

  // So nguyen ngau nhien 0..n-1
  function integer urand;
    input integer n;
    begin
      urand = ($random & 32'h7FFF_FFFF) % n;
    end
  endfunction

  // Do dai ngau nhien trong [lo, hi], uu tien gia tri bien
  function integer rand_len;
    input integer lo;
    input integer hi;
    integer r;
    begin
      r = urand(10);
      if      (r == 0) rand_len = lo;
      else if (r == 1) rand_len = hi;
      else if (r == 2) rand_len = lo + 1;
      else if (r == 3) rand_len = hi - 1;
      else             rand_len = lo + urand(hi - lo + 1);
    end
  endfunction

  // Byte thu i cua frame co ma so id
  function [7:0] frame_byte;
    input integer id;
    input integer i;
    reg [31:0] idv;
    reg [31:0] h;
    begin
      idv = id;
      if      (i == 0)  frame_byte = 8'h02;
      else if (i <  5)  frame_byte = 8'h00;
      else if (i == 5)  frame_byte = 8'h01;
      else if (i == 6)  frame_byte = 8'h02;
      else if (i == 7)  frame_byte = 8'hAA;
      else if (i == 8)  frame_byte = idv[31:24];
      else if (i == 9)  frame_byte = idv[23:16];
      else if (i == 10) frame_byte = idv[15:8];
      else if (i == 11) frame_byte = idv[7:0];
      else if (i == 12) frame_byte = 8'h08;
      else if (i == 13) frame_byte = 8'h00;
      else begin
        h = idv * 32'd2654435761 + i * 32'd40503;
        frame_byte = h[23:16] ^ h[7:0];
      end
    end
  endfunction

  // In ket qua cuoi cung (chuoi duoc so sanh boi scripts/sim.sh)
  task report;
    input [8*32-1:0] name;
    input integer    errors;
    begin
      if (errors == 0) $display("\n*** %0s: PASS ***\n", name);
      else             $display("\n*** %0s: FAIL (%0d errors) ***\n", name, errors);
    end
  endtask
