// ============================================================================
// f2h_axi_test.v
//
// Drop-in for your user_design: In-System Sources & Probes + the AXI test
// master. Export the m_axi_* ports up to your top level and wire them to the
// HPS f2h_axi_slave. Plain Verilog-2001.
//
// ---------------------------------------------------------------------------
// ISSP IP to generate (IP Catalog: "In-System Sources and Probes"):
//   Entity name      : f2h_issp       (or change the instance below)
//   Instance ID      : F2HT
//   Probe width      : 160
//   Source width     : 172
//   Source clock     : enabled, driven by clk  (port: source_clk)
//   Initial source   : 0
//
// Everything is nibble-aligned so the hex values read naturally.
//
// SOURCE (172 bits = 43 hex digits), MSB..LSB:
//   [171:44] wdata    (32 hex digits)
//   [ 43: 4] addr     (10 hex digits; upper 2 bits ignored, addr is 38-bit)
//   [  3: 0] control  bit0 = start_wr, bit1 = start_rd
//
//   To write:  set wdata/addr with control = 0, then control = 1, then 0.
//   To read:   set addr with control = 0, then control = 2, then 0.
//   (Each 0 -> 1 edge on a start bit fires exactly one transaction.)
//
// PROBE (160 bits = 40 hex digits), MSB..LSB:
//   [159:156] 0xA marker   (proves you're looking at this block)
//   [155:152] {rresp[1:0], bresp[1:0]}  (0 = both OKAY)
//   [151:148] {timeout, rd_match, rd_done, wr_done}
//   [147:144] {1'b0, state[2:0]}  0 idle,1 write,2 wait_b,3 raddr,4 wait_r
//   [143:136] wr_count
//   [135:128] rd_count
//   [127:  0] rdata      (last read data)
//
//   e.g. probe = A0 3 0 01 01 <rdata>  -> OKAY/OKAY, wr+rd done, data matched,
//        idle, one write, one read.
//        A0 8 2 01 00 ...              -> timeout while waiting for B:
//                                        bridge probably still in reset or
//                                        no write response coming back.
// ============================================================================
`timescale 1ns/1ps

module f2h_axi_test #(
    parameter ADDR_W   = 38,
    parameter DATA_W   = 128,
    parameter ID_W     = 4,
    parameter USER_W   = 8,
    parameter [2:0] AXPROT   = 3'b001,
    parameter [3:0] AXCACHE  = 4'b0011,
    parameter [7:0] AXUSER   = 8'h04,
    parameter [1:0] AXDOMAIN = 2'b01,
    parameter TIMEOUT_CYC    = 1000000
)(
    input  wire                 clk,     // same clock as HPS f2h_axi_clock
    input  wire                 rst_n,
    output wire [ID_W-1:0]       m_axi_awid,
    output wire [ADDR_W-1:0]     m_axi_awaddr,
    output wire [7:0]            m_axi_awlen,
    output wire [2:0]            m_axi_awsize,
    output wire [1:0]            m_axi_awburst,
    output wire                  m_axi_awlock,
    output wire [3:0]            m_axi_awcache,
    output wire [2:0]            m_axi_awprot,
    output wire [3:0]            m_axi_awqos,
    output wire [USER_W-1:0]     m_axi_awuser,
    output wire [1:0]            m_axi_awdomain,
    output wire [2:0]            m_axi_awsnoop,
    output wire [1:0]            m_axi_awbar,
    output wire                  m_axi_awvalid,
    input  wire                  m_axi_awready,
    output wire [DATA_W-1:0]     m_axi_wdata,
    output wire [DATA_W/8-1:0]   m_axi_wstrb,
    output wire                  m_axi_wlast,
    output wire                  m_axi_wvalid,
    input  wire                  m_axi_wready,
    input  wire [ID_W-1:0]       m_axi_bid,
    input  wire [1:0]            m_axi_bresp,
    input  wire                  m_axi_bvalid,
    output wire                  m_axi_bready,
    output wire [ID_W-1:0]       m_axi_arid,
    output wire [ADDR_W-1:0]     m_axi_araddr,
    output wire [7:0]            m_axi_arlen,
    output wire [2:0]            m_axi_arsize,
    output wire [1:0]            m_axi_arburst,
    output wire                  m_axi_arlock,
    output wire [3:0]            m_axi_arcache,
    output wire [2:0]            m_axi_arprot,
    output wire [3:0]            m_axi_arqos,
    output wire [USER_W-1:0]     m_axi_aruser,
    output wire [1:0]            m_axi_ardomain,
    output wire [3:0]            m_axi_arsnoop,
    output wire [1:0]            m_axi_arbar,
    output wire                  m_axi_arvalid,
    input  wire                  m_axi_arready,
    input  wire [ID_W-1:0]       m_axi_rid,
    input  wire [DATA_W-1:0]     m_axi_rdata,
    input  wire [1:0]            m_axi_rresp,
    input  wire                  m_axi_rlast,
    input  wire                  m_axi_rvalid,
    output wire                  m_axi_rready
);

    wire [171:0] src;
    wire [159:0] prb;

    wire                start_wr = src[0];
    wire                start_rd = src[1];
    wire [ADDR_W-1:0]   addr     = src[ADDR_W+3:4];
    wire [DATA_W-1:0]   wdata    = src[171:44];

    wire                busy, wr_done, rd_done, timeout, rd_match;
    wire [2:0]          state;
    wire [1:0]          bresp, rresp;
    wire [7:0]          wr_count, rd_count;
    wire [DATA_W-1:0]   rdata;

    assign prb = { 4'hA,
                   rresp, bresp,
                   timeout, rd_match, rd_done, wr_done,
                   1'b0, state,
                   wr_count,
                   rd_count,
                   rdata };

    f2h_issp u_issp (
        .source_clk (clk),
        .source     (src),
        .probe      (prb)
    );

    f2h_axi_test_master #(
        .ADDR_W      (ADDR_W),
        .DATA_W      (DATA_W),
        .ID_W        (ID_W),
        .USER_W      (USER_W),
        .AXPROT      (AXPROT),
        .AXCACHE     (AXCACHE),
        .AXUSER      (AXUSER),
        .AXDOMAIN    (AXDOMAIN),
        .TIMEOUT_CYC (TIMEOUT_CYC)
    ) u_master (
        .clk        (clk),
        .rst_n      (rst_n),
        .start_wr   (start_wr),
        .start_rd   (start_rd),
        .addr       (addr),
        .wdata      (wdata),
        .busy       (busy),
        .state_o    (state),
        .wr_done    (wr_done),
        .rd_done    (rd_done),
        .timeout    (timeout),
        .bresp_o    (bresp),
        .rresp_o    (rresp),
        .rdata_o    (rdata),
        .rd_match   (rd_match),
        .wr_count   (wr_count),
        .rd_count   (rd_count),
        .m_axi_awid      (m_axi_awid),
        .m_axi_awaddr    (m_axi_awaddr),
        .m_axi_awlen     (m_axi_awlen),
        .m_axi_awsize    (m_axi_awsize),
        .m_axi_awburst   (m_axi_awburst),
        .m_axi_awlock    (m_axi_awlock),
        .m_axi_awcache   (m_axi_awcache),
        .m_axi_awprot    (m_axi_awprot),
        .m_axi_awqos     (m_axi_awqos),
        .m_axi_awuser    (m_axi_awuser),
        .m_axi_awdomain  (m_axi_awdomain),
        .m_axi_awsnoop   (m_axi_awsnoop),
        .m_axi_awbar     (m_axi_awbar),
        .m_axi_awvalid   (m_axi_awvalid),
        .m_axi_awready   (m_axi_awready),
        .m_axi_wdata     (m_axi_wdata),
        .m_axi_wstrb     (m_axi_wstrb),
        .m_axi_wlast     (m_axi_wlast),
        .m_axi_wvalid    (m_axi_wvalid),
        .m_axi_wready    (m_axi_wready),
        .m_axi_bid       (m_axi_bid),
        .m_axi_bresp     (m_axi_bresp),
        .m_axi_bvalid    (m_axi_bvalid),
        .m_axi_bready    (m_axi_bready),
        .m_axi_arid      (m_axi_arid),
        .m_axi_araddr    (m_axi_araddr),
        .m_axi_arlen     (m_axi_arlen),
        .m_axi_arsize    (m_axi_arsize),
        .m_axi_arburst   (m_axi_arburst),
        .m_axi_arlock    (m_axi_arlock),
        .m_axi_arcache   (m_axi_arcache),
        .m_axi_arprot    (m_axi_arprot),
        .m_axi_arqos     (m_axi_arqos),
        .m_axi_aruser    (m_axi_aruser),
        .m_axi_ardomain  (m_axi_ardomain),
        .m_axi_arsnoop   (m_axi_arsnoop),
        .m_axi_arbar     (m_axi_arbar),
        .m_axi_arvalid   (m_axi_arvalid),
        .m_axi_arready   (m_axi_arready),
        .m_axi_rid       (m_axi_rid),
        .m_axi_rdata     (m_axi_rdata),
        .m_axi_rresp     (m_axi_rresp),
        .m_axi_rlast     (m_axi_rlast),
        .m_axi_rvalid    (m_axi_rvalid),
        .m_axi_rready    (m_axi_rready)
    );

endmodule