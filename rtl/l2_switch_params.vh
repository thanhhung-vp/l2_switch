//==============================================================================
// l2_switch_params.vh
// Tham so toan cuc, bo tri bit cua descriptor va ham tien ich cho
// L2 Ethernet Switch (Verilog-2001, dung them $clog2 cua Verilog-2005).
//
// Cach dung: `include "l2_switch_params.vh" BEN TRONG than module (sau dong
// khai bao port). Moi module co ban sao localparam/function rieng - day la
// cach thay the "package" cua SystemVerilog trong Verilog-2001.
// Them thu muc rtl/ vao include path (xvlog -i rtl, iverilog -I rtl, ...).
//
// Quy uoc byte order (AXI4-Stream 32-bit):
//   TDATA[7:0] = byte den som nhat tren day. Byte 0 cua frame = DA[47:40].
//   => Bit I/G (unicast/multicast) cua DA = LSB cua byte dau tien = da[40].
//==============================================================================

  //--------------------------------------------------------------------------
  // Kich thuoc he thong
  //--------------------------------------------------------------------------
  localparam NUM_PORTS       = 4;
  localparam PORT_W          = (NUM_PORTS > 1) ? $clog2(NUM_PORTS) : 1;

  // AXI4-Stream noi bo
  localparam DATA_W          = 32;                        // TDATA
  localparam KEEP_W          = DATA_W / 8;                // TKEEP (4)
  localparam KEEP_IDX_W      = $clog2(KEEP_W);            // 2

  // Gioi han frame (khong tinh FCS - TEMAC da kiem va bo FCS)
  localparam MIN_FRAME_BYTES = 60;                        // 64 - FCS
  localparam MAX_FRAME_BYTES = 1518;                      // 1514 + 802.1Q tag
  localparam LEN_W           = $clog2(MAX_FRAME_BYTES + 1); // 11

  // Frame buffer (1 BRAM36 o che do 1K x 36 cho moi FIFO)
  localparam FB_ADDR_W       = 10;                        // 1024 word = 4 KB

  // MAC Address Table: hash 2-way set-associative
  localparam MAC_SETS        = 512;
  localparam MAC_WAYS        = 2;
  localparam MAC_IDX_W       = $clog2(MAC_SETS);          // 9
  localparam AGE_W           = 2;                         // age 0..3, 3 = het han

  //--------------------------------------------------------------------------
  // Hang so Ethernet / ARP
  //--------------------------------------------------------------------------
  localparam [15:0] ETYPE_IPV4      = 16'h0800;
  localparam [15:0] ETYPE_ARP       = 16'h0806;
  localparam [15:0] ETYPE_VLAN      = 16'h8100;           // 802.1Q TPID
  localparam [47:0] MAC_BCAST       = 48'hFF_FF_FF_FF_FF_FF;
  localparam [43:0] MAC_RSVD_PREFIX = 44'h0180C200000;    // 01:80:C2:00:00:0x
  localparam [15:0] ARP_HTYPE_ETH   = 16'h0001;
  localparam [15:0] ARP_OPER_REQ    = 16'h0001;
  localparam [15:0] ARP_OPER_REP    = 16'h0002;

  //--------------------------------------------------------------------------
  // hdr_desc: Ingress (parser) -> Switch Core. Vector phang, LSB truoc.
  //   [src_port | len | arp_rep | arp_req | is_arp | vlan | ethertype | sa | da]
  //--------------------------------------------------------------------------
  localparam HD_SRC_LSB   = 0;
  localparam HD_LEN_LSB   = HD_SRC_LSB   + PORT_W;
  localparam HD_ARPREP    = HD_LEN_LSB   + LEN_W;
  localparam HD_ARPREQ    = HD_ARPREP    + 1;
  localparam HD_ISARP     = HD_ARPREQ    + 1;
  localparam HD_VLAN      = HD_ISARP     + 1;
  localparam HD_ETYPE_LSB = HD_VLAN      + 1;
  localparam HD_SA_LSB    = HD_ETYPE_LSB + 16;
  localparam HD_DA_LSB    = HD_SA_LSB    + 48;
  localparam HDR_W        = HD_DA_LSB    + 48;            // 129 bit

  //--------------------------------------------------------------------------
  // fwd_desc: Switch Core -> Egress Scheduler.
  //   [reason | src_port | len | dest_mask]
  //--------------------------------------------------------------------------
  localparam FD_REASON_LSB = 0;
  localparam FD_SRC_LSB    = FD_REASON_LSB + 3;
  localparam FD_LEN_LSB    = FD_SRC_LSB    + PORT_W;
  localparam FD_MASK_LSB   = FD_LEN_LSB    + LEN_W;
  localparam FWD_W         = FD_MASK_LSB   + NUM_PORTS;   // 20 bit

  // Ly do forwarding (thong ke / debug)
  localparam [2:0] FWD_UNICAST   = 3'd0;  // tra bang hit
  localparam [2:0] FWD_FLOOD_UNK = 3'd1;  // unknown unicast -> flood
  localparam [2:0] FWD_FLOOD_BC  = 3'd2;  // broadcast -> flood
  localparam [2:0] FWD_MCAST     = 3'd3;  // multicast: static entry hoac flood
  localparam [2:0] FWD_DROP_SAME = 3'd4;  // dich = cong vao -> filter
  localparam [2:0] FWD_DROP_RSVD = 3'd5;  // link-local 01:80:C2:00:00:0x

  //--------------------------------------------------------------------------
  // MAC table entry (56 bit): [port_mask | mac | age | static | valid]
  //--------------------------------------------------------------------------
  localparam ME_MASK_LSB  = 0;
  localparam ME_MAC_LSB   = ME_MASK_LSB + NUM_PORTS;
  localparam ME_AGE_LSB   = ME_MAC_LSB  + 48;
  localparam ME_STATIC    = ME_AGE_LSB  + AGE_W;
  localparam ME_VALID     = ME_STATIC   + 1;
  localparam MAC_ENTRY_W  = ME_VALID    + 1;              // 56 bit
  localparam MAC_SET_W    = MAC_WAYS * MAC_ENTRY_W;       // 112 bit / set

  // Ket qua cua 1 lan learn (mac_learning.res_code)
  localparam [2:0] LRN_NEW     = 3'd0;  // MAC moi, ghi vao way trong
  localparam [2:0] LRN_REFRESH = 3'd1;  // da co, cung cong -> age = 0
  localparam [2:0] LRN_MOVE    = 3'd2;  // da co, khac cong -> station move
  localparam [2:0] LRN_EVICT   = 3'd3;  // set day -> thay entry cu nhat
  localparam [2:0] LRN_FULL    = 3'd4;  // set day toan entry static -> khong hoc
  localparam [2:0] LRN_STATIC  = 3'd5;  // trung entry static -> giu nguyen
  localparam [2:0] LRN_SKIP    = 3'd6;  // SA multicast hoac 0 -> khong hoc

  // Lenh cau hinh bang MAC (mac_learning.cfg_op)
  localparam [1:0] CFG_ADD_STATIC = 2'd0;
  localparam [1:0] CFG_DELETE     = 2'd1;
  localparam [1:0] CFG_FLUSH_DYN  = 2'd2;
  localparam [1:0] CFG_FLUSH_ALL  = 2'd3;

  //--------------------------------------------------------------------------
  // Ham tien ich
  //--------------------------------------------------------------------------
  function is_bcast;
    input [47:0] mac;
    begin
      is_bcast = (mac == MAC_BCAST);
    end
  endfunction

  // Bit I/G = LSB cua octet dau tien
  /* verilator lint_off UNUSEDSIGNAL */
  function is_mcast;
    input [47:0] mac;
    begin
      is_mcast = mac[40];
    end
  endfunction

  function is_reserved;
    input [47:0] mac;
    begin
      is_reserved = (mac[47:4] == MAC_RSVD_PREFIX);
    end
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

  // Hash XOR-fold 48 -> MAC_IDX_W bit
  function [MAC_IDX_W-1:0] mac_hash;
    input [47:0] mac;
    integer i;
    begin
      mac_hash = {MAC_IDX_W{1'b0}};
      for (i = 0; i < 48; i = i + 1)
        mac_hash[i % MAC_IDX_W] = mac_hash[i % MAC_IDX_W] ^ mac[i];
    end
  endfunction

  // TKEEP lien tuc tu LSB -> so byte hop le (0..KEEP_W)
  function [KEEP_IDX_W:0] keep_to_nbytes;
    input [KEEP_W-1:0] keep;
    integer i;
    begin
      keep_to_nbytes = {(KEEP_IDX_W+1){1'b0}};
      for (i = 0; i < KEEP_W; i = i + 1)
        keep_to_nbytes = keep_to_nbytes + {{KEEP_IDX_W{1'b0}}, keep[i]};
    end
  endfunction

  // So byte (1..KEEP_W) -> TKEEP lien tuc tu LSB
  function [KEEP_W-1:0] nbytes_to_keep;
    input [KEEP_IDX_W:0] n;
    integer i;
    begin
      for (i = 0; i < KEEP_W; i = i + 1)
        nbytes_to_keep[i] = (i < n);
    end
  endfunction
