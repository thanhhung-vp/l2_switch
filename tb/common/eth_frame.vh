//==============================================================================
// eth_frame.vh
// Bo dung Ethernet frame tuy y trong testbench (Verilog-2001).
// `include sau "tb_utils.vh", BEN TRONG module testbench.
//
// Frame dang dung nam trong fbuf[0 .. flen-1] (khong FCS).
//   eth_begin(da, sa, vlan, tci, etype)    : header (14 hoac 18 byte)
//   eth_arp(htype, ptype, hlen, plen, oper, sha, spa, tha, tpa) : 28 byte ARP
//   eth_rand_bytes(n)                      : them n byte ngau nhien
//   eth_pad(min_len)                       : dem 0 den min_len byte
//
// Mo hinh tham chieu (ref_*): doc truc tiep fbuf de tinh descriptor ky vong,
// doc lap voi cach RTL chia beat/lane.
//==============================================================================

  reg [7:0] fbuf [0:4095];
  integer   flen;

  task eth_push;
    input [7:0] b;
    begin
      fbuf[flen] = b;
      flen = flen + 1;
    end
  endtask

  task eth_push16;
    input [15:0] v;
    begin
      eth_push(v[15:8]); eth_push(v[7:0]);
    end
  endtask

  task eth_push32;
    input [31:0] v;
    begin
      eth_push16(v[31:16]); eth_push16(v[15:0]);
    end
  endtask

  task eth_push48;
    input [47:0] v;
    begin
      eth_push16(v[47:32]); eth_push32(v[31:0]);
    end
  endtask

  task eth_begin;
    input [47:0] da;
    input [47:0] sa;
    input        vlan;
    input [15:0] tci;
    input [15:0] etype;
    begin
      flen = 0;
      eth_push48(da);
      eth_push48(sa);
      if (vlan) begin
        eth_push16(16'h8100);
        eth_push16(tci);
      end
      eth_push16(etype);
    end
  endtask

  task eth_arp;
    input [15:0] htype;
    input [15:0] ptype;
    input [7:0]  hlen;
    input [7:0]  plen;
    input [15:0] oper;
    input [47:0] sha;
    input [31:0] spa;
    input [47:0] tha;
    input [31:0] tpa;
    begin
      eth_push16(htype); eth_push16(ptype);
      eth_push(hlen);    eth_push(plen);
      eth_push16(oper);
      eth_push48(sha);   eth_push32(spa);
      eth_push48(tha);   eth_push32(tpa);
    end
  endtask

  task eth_rand_bytes;
    input integer n;
    integer k;
    begin
      for (k = 0; k < n; k = k + 1) eth_push($random);
    end
  endtask

  task eth_pad;
    input integer min_len;
    begin
      while (flen < min_len) eth_push(8'h00);
    end
  endtask

  // Cat frame con n byte (tao frame ngan / ARP thieu)
  task eth_truncate;
    input integer n;
    begin
      if (n < flen) flen = n;
    end
  endtask

  function [47:0] rand_mac_ucast;
    input dummy;
    reg [47:0] m;
    begin
      m = {$random, $random};
      m[40] = 1'b0;                 // I/G = 0: unicast
      rand_mac_ucast = m;
    end
  endfunction

  //--------------------------------------------------------------------------
  // Mo hinh tham chieu
  //--------------------------------------------------------------------------
  function [15:0] fb16;
    input integer o;
    begin
      fb16 = {fbuf[o], fbuf[o+1]};
    end
  endfunction

  function [31:0] fb32;
    input integer o;
    begin
      fb32 = {fbuf[o], fbuf[o+1], fbuf[o+2], fbuf[o+3]};
    end
  endfunction

  function [47:0] fb48;
    input integer o;
    begin
      fb48 = {fbuf[o], fbuf[o+1], fbuf[o+2], fbuf[o+3], fbuf[o+4], fbuf[o+5]};
    end
  endfunction

  reg [47:0] ref_da, ref_sa, ref_sha, ref_tha;
  reg [31:0] ref_spa, ref_tpa;
  reg [15:0] ref_etype, ref_oper;
  reg        ref_vlan, ref_is_arp, ref_arp_req, ref_arp_rep, ref_hdr_ok;

  task ref_parse;
    integer p;
    begin
      ref_hdr_ok  = (flen >= 18);   // du byte cho moi truong hop (co/khong tag)
      ref_da      = fb48(0);
      ref_sa      = fb48(6);
      ref_vlan    = (flen >= 14) && (fb16(12) == 16'h8100);
      ref_etype   = ref_vlan ? fb16(16) : fb16(12);
      p           = ref_vlan ? 18 : 14;
      ref_is_arp  = (flen >= p + 28) && (ref_etype == 16'h0806) &&
                    (fb16(p) == 16'h0001) && (fb16(p+2) == 16'h0800) &&
                    (fbuf[p+4] == 8'd6) && (fbuf[p+5] == 8'd4);
      ref_oper    = fb16(p+6);
      ref_sha     = fb48(p+8);
      ref_spa     = fb32(p+14);
      ref_tha     = fb48(p+18);
      ref_tpa     = fb32(p+24);
      ref_arp_req = ref_is_arp && (ref_oper == 16'h0001);
      ref_arp_rep = ref_is_arp && (ref_oper == 16'h0002);
    end
  endtask
