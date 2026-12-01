//==============================================================================
// l2_switch_pkg.sv
// Tham so toan cuc, kieu du lieu va ham tien ich dung chung cho L2 Ethernet Switch.
//
// Quy uoc byte order (AXI4-Stream 32-bit):
//   TDATA[7:0] = byte den som nhat tren day. Byte 0 cua frame = DA[47:40].
//   => Bit I/G (unicast/multicast) cua DA = LSB cua byte dau tien = da[40].
//==============================================================================
`ifndef L2_SWITCH_PKG_SV
`define L2_SWITCH_PKG_SV

package l2_switch_pkg;

  //--------------------------------------------------------------------------
  // Kich thuoc he thong
  //--------------------------------------------------------------------------
  localparam int NUM_PORTS   = 4;                         // so cong Ethernet
  localparam int PORT_W      = (NUM_PORTS > 1) ? $clog2(NUM_PORTS) : 1;

  // AXI4-Stream noi bo
  localparam int DATA_W      = 32;                        // TDATA
  localparam int KEEP_W      = DATA_W / 8;                // TKEEP (4)
  localparam int MAC_DATA_W  = 8;                         // TEMAC client AXIS (1G)

  // Gioi han frame (khong tinh FCS - TEMAC da kiem va bo FCS)
  localparam int MIN_FRAME_BYTES = 60;                    // 64 - FCS
  localparam int MAX_FRAME_BYTES = 1518;                  // 1514 + 802.1Q tag
  localparam int LEN_W           = $clog2(MAX_FRAME_BYTES + 1); // 11 bit
  localparam int MAX_FRAME_BEATS = (MAX_FRAME_BYTES + KEEP_W - 1) / KEEP_W; // 380

  // Frame buffer (1 BRAM36 o che do 1K x 36 cho moi FIFO)
  localparam int FB_DEPTH_WORDS  = 1024;                  // 4 KB du lieu
  localparam int FB_ADDR_W       = $clog2(FB_DEPTH_WORDS);

  // MAC Address Table: hash 2-way set-associative
  localparam int MAC_SETS        = 512;
  localparam int MAC_WAYS        = 2;
  localparam int MAC_IDX_W       = $clog2(MAC_SETS);      // 9 bit
  localparam int AGE_W           = 2;                     // age 0..3, 3 = het han

  //--------------------------------------------------------------------------
  // Hang so Ethernet
  //--------------------------------------------------------------------------
  localparam logic [15:0] ETYPE_IPV4 = 16'h0800;
  localparam logic [15:0] ETYPE_ARP  = 16'h0806;
  localparam logic [15:0] ETYPE_VLAN = 16'h8100;          // 802.1Q TPID

  localparam logic [47:0] MAC_BCAST  = 48'hFF_FF_FF_FF_FF_FF;
  // 01:80:C2:00:00:00 .. 01:80:C2:00:00:0F : link-local (STP, PAUSE, LACP...)
  localparam logic [43:0] MAC_RSVD_PREFIX = 44'h0180C200000;

  // ARP
  localparam logic [15:0] ARP_HTYPE_ETH = 16'h0001;
  localparam logic [15:0] ARP_OPER_REQ  = 16'h0001;
  localparam logic [15:0] ARP_OPER_REP  = 16'h0002;

  //--------------------------------------------------------------------------
  // Descriptor: Ingress (parser) -> Switch Core
  //--------------------------------------------------------------------------
  typedef struct packed {
    logic [47:0]       da;
    logic [47:0]       sa;
    logic [15:0]       ethertype;     // EtherType thuc (sau tag VLAN neu co)
    logic              vlan_tagged;
    logic              is_arp;
    logic              arp_req;
    logic              arp_rep;
    logic [LEN_W-1:0]  len;           // do dai frame (byte, khong FCS)
    logic [PORT_W-1:0] src_port;
  } hdr_desc_t;

  //--------------------------------------------------------------------------
  // Descriptor: Switch Core -> Egress Scheduler (1 FIFO / ingress port)
  //--------------------------------------------------------------------------
  typedef enum logic [2:0] {
    FWD_UNICAST   = 3'd0,  // tra bang hit
    FWD_FLOOD_UNK = 3'd1,  // unknown unicast -> flood
    FWD_FLOOD_BC  = 3'd2,  // broadcast -> flood
    FWD_MCAST     = 3'd3,  // multicast: static entry hoac flood
    FWD_DROP_SAME = 3'd4,  // dich = cong vao -> filter
    FWD_DROP_RSVD = 3'd5   // link-local 01:80:C2:00:00:0x
  } fwd_reason_e;

  typedef struct packed {
    logic [NUM_PORTS-1:0] dest_mask;  // 0 = drop
    logic [LEN_W-1:0]     len;
    logic [PORT_W-1:0]    src_port;
    fwd_reason_e          reason;     // phuc vu thong ke / debug
  } fwd_desc_t;

  //--------------------------------------------------------------------------
  // MAC table entry (56 bit), 1 set = MAC_WAYS entry
  //--------------------------------------------------------------------------
  typedef struct packed {
    logic                 valid;
    logic                 is_static;
    logic [AGE_W-1:0]     age;
    logic [47:0]          mac;
    logic [NUM_PORTS-1:0] port_mask;  // unicast: one-hot; multicast tinh: nhieu bit
  } mac_entry_t;

  localparam int MAC_ENTRY_W = $bits(mac_entry_t);

  //--------------------------------------------------------------------------
  // Ham tien ich
  //--------------------------------------------------------------------------
  function automatic logic is_bcast(input logic [47:0] mac);
    return (mac == MAC_BCAST);
  endfunction

  // Bit I/G = LSB cua octet dau tien
  /* verilator lint_off UNUSEDSIGNAL */
  function automatic logic is_mcast(input logic [47:0] mac);
    return mac[40];
  endfunction

  function automatic logic is_reserved(input logic [47:0] mac);
    return (mac[47:4] == MAC_RSVD_PREFIX);
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

  // Hash XOR-fold 48 -> MAC_IDX_W bit
  function automatic logic [MAC_IDX_W-1:0] mac_hash(input logic [47:0] mac);
    logic [MAC_IDX_W-1:0] h;
    h = '0;
    for (int i = 0; i < 48; i++)
      h[i % MAC_IDX_W] = h[i % MAC_IDX_W] ^ mac[i];
    return h;
  endfunction

  // TKEEP lien tuc tu LSB -> so byte hop le (1..KEEP_W)
  function automatic logic [$clog2(KEEP_W):0] keep_to_nbytes(input logic [KEEP_W-1:0] keep);
    logic [$clog2(KEEP_W):0] n;
    n = '0;
    for (int i = 0; i < KEEP_W; i++)
      n = n + {{$clog2(KEEP_W){1'b0}}, keep[i]};
    return n;
  endfunction

  // So byte (1..KEEP_W) -> TKEEP lien tuc tu LSB
  function automatic logic [KEEP_W-1:0] nbytes_to_keep(input logic [$clog2(KEEP_W):0] n);
    logic [KEEP_W-1:0] k;
    for (int i = 0; i < KEEP_W; i++)
      k[i] = (i < n);
    return k;
  endfunction

endpackage

`endif
