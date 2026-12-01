//==============================================================================
// tb_pkg.sv
// Tien ich dung chung cho testbench: kieu frame (hang doi byte), tao frame,
// so sanh, in ket qua.
//
// QUY UOC TIMING CUA TESTBENCH (tranh race giua TB va DUT tren moi simulator):
//   - Stimulus (TVALID/TDATA/TREADY/reset do TB lai) chi duoc DOI O CANH XUONG,
//     bang phep gan blocking.
//   - DUT va monitor lay mau o CANH LEN.
//   - Source kiem tra TREADY 1 ns sau canh xuong: gia tri nay giu nguyen den
//     canh len ke tiep, nen biet chac handshake co xay ra hay khong.
//   - Loi duoc in bang $display("ERROR: ...") va dem, khong dung $error
//     (Verilator dung mo phong ngay khi gap $error).
//==============================================================================
`ifndef TB_PKG_SV
`define TB_PKG_SV

package tb_pkg;

  typedef logic [7:0] bytes_t[$];

  //--------------------------------------------------------------------------
  // Tao Ethernet frame (khong FCS): DA | SA | EtherType | payload
  // len < 14 -> chi tao byte ngau nhien (dung de thu runt).
  //--------------------------------------------------------------------------
  function automatic bytes_t make_frame(int len, logic [47:0] da, logic [47:0] sa,
                                        logic [15:0] etype);
    bytes_t f;
    f.delete();   // xoa tuong minh: mot so simulator giu lai queue cuc bo giua cac lan goi
    for (int i = 0; i < len; i++) begin
      if      (i < 6)  f.push_back(da[47 - 8*i -: 8]);
      else if (i < 12) f.push_back(sa[47 - 8*(i-6) -: 8]);
      else if (i == 12) f.push_back(etype[15:8]);
      else if (i == 13) f.push_back(etype[7:0]);
      else             f.push_back(8'($urandom));
    end
    return f;
  endfunction

  // Frame co ma so (id) nhung trong SA -> nhan dien duoc frame o phia nhan
  function automatic bytes_t make_id_frame(int id, int len);
    return make_frame(len, 48'h02_00_00_00_00_01, {16'h02AA, 32'(id)}, 16'h0800);
  endfunction

  // Doc id tu SA (byte 8..11). Frame ngan hon 12 byte -> -1
  function automatic int get_id(bytes_t f);
    if (f.size() < 12) return -1;
    return int'({f[8], f[9], f[10], f[11]});
  endfunction

  function automatic bit bytes_equal(bytes_t a, bytes_t b);
    if (a.size() != b.size()) return 0;
    foreach (a[i]) if (a[i] !== b[i]) return 0;
    return 1;
  endfunction

  // a la tien to (prefix) cua b?
  function automatic bit is_prefix(bytes_t a, bytes_t b);
    if (a.size() > b.size()) return 0;
    foreach (a[i]) if (a[i] !== b[i]) return 0;
    return 1;
  endfunction

  // Do dai ngau nhien trong khoang hop le, uu tien cac do dai bien
  function automatic int rand_len(int lo, int hi);
    case ($urandom_range(9))
      0: return lo;
      1: return hi;
      2: return lo + 1;
      3: return hi - 1;
      default: return $urandom_range(hi, lo);
    endcase
  endfunction

  function automatic void report(string name, int errors);
    if (errors == 0) $display("\n*** %s: PASS ***\n", name);
    else             $display("\n*** %s: FAIL (%0d errors) ***\n", name, errors);
  endfunction

endpackage

`endif
