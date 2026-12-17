// ============================================================================
// f2h_axi_test_master.v
//
// Minimal single-beat AXI4 / ACE5-Lite master for poking the Agilex 7
// FPGA-to-HPS (f2h_axi_slave) bridge from the fabric.
//
//   * start_wr rising edge -> one 128-bit write  (AW + W, then wait on B)
//   * start_rd rising edge -> one 128-bit read   (AR, then wait on R)
//
// Everything else is reported on status outputs, intended to be wired to
// In-System Sources & Probes (see f2h_axi_test.v).
//
// Plain Verilog-2001. No SystemVerilog.
// ============================================================================
`timescale 1ns/1ps

module f2h_axi_test_master #(
    parameter ADDR_W      = 38,
    parameter DATA_W      = 128,
    parameter ID_W        = 4,
    parameter USER_W      = 8,

    // ---- Sideband constants: CHECK THESE against the "FPGA-to-HPS Example
    // ---- Transactions" table in the Agilex 7 HPS Technical Reference Manual.
    parameter [2:0] AXPROT   = 3'b001,  // data, secure, privileged (TRM examples)
    parameter [3:0] AXCACHE  = 4'b0011, // normal, non-cacheable, bufferable
    parameter [7:0] AXUSER   = 8'h04,   // 0x04 = to CCU, 0xE0 = SDRAM direct
                                        // (only used if HPS dest = "Custom")
    parameter [1:0] AXDOMAIN = 2'b01,   // ACE-Lite only: inner shareable
    parameter [ID_W-1:0] AXID = 0,

    // Cycles in any non-idle state before the sticky 'timeout' flag sets.
    // The FSM keeps waiting (dropping VALID early would break AXI rules);
    // the flag just tells you it is stuck and where (see 'state').
    parameter TIMEOUT_CYC = 1000000
)(
    input  wire                 clk,        // same clock as f2h_axi_clock
    input  wire                 rst_n,

    // ---------------- control ----------------
    input  wire                 start_wr,   // level; rising edge starts a write
    input  wire                 start_rd,   // level; rising edge starts a read
    input  wire [ADDR_W-1:0]    addr,       // byte address, keep 16-byte aligned
    input  wire [DATA_W-1:0]    wdata,      // write pattern / compare value

    // ---------------- status -----------------
    output wire                 busy,
    output wire [2:0]           state_o,
    output reg                  wr_done,    // sticky until next start
    output reg                  rd_done,    // sticky until next start
    output reg                  timeout,    // sticky until next start
    output reg  [1:0]           bresp_o,
    output reg  [1:0]           rresp_o,
    output reg  [DATA_W-1:0]    rdata_o,
    output reg                  rd_match,   // rdata_o == wdata at capture time
    output reg  [7:0]           wr_count,
    output reg  [7:0]           rd_count,

    // ---------------- AXI write address ----------------
    output wire [ID_W-1:0]      m_axi_awid,
    output reg  [ADDR_W-1:0]    m_axi_awaddr,
    output wire [7:0]           m_axi_awlen,
    output wire [2:0]           m_axi_awsize,
    output wire [1:0]           m_axi_awburst,
    output wire                 m_axi_awlock,
    output wire [3:0]           m_axi_awcache,
    output wire [2:0]           m_axi_awprot,
    output wire [3:0]           m_axi_awqos,
    output wire [USER_W-1:0]    m_axi_awuser,
    output wire [1:0]           m_axi_awdomain, // ACE-Lite
    output wire [2:0]           m_axi_awsnoop,  // ACE-Lite
    output wire [1:0]           m_axi_awbar,    // ACE-Lite
    output reg                  m_axi_awvalid,
    input  wire                 m_axi_awready,

    // ---------------- AXI write data ----------------
    output reg  [DATA_W-1:0]    m_axi_wdata,
    output wire [DATA_W/8-1:0]  m_axi_wstrb,
    output wire                 m_axi_wlast,
    output reg                  m_axi_wvalid,
    input  wire                 m_axi_wready,

    // ---------------- AXI write response ----------------
    input  wire [ID_W-1:0]      m_axi_bid,
    input  wire [1:0]           m_axi_bresp,
    input  wire                 m_axi_bvalid,
    output wire                 m_axi_bready,

    // ---------------- AXI read address ----------------
    output wire [ID_W-1:0]      m_axi_arid,
    output reg  [ADDR_W-1:0]    m_axi_araddr,
    output wire [7:0]           m_axi_arlen,
    output wire [2:0]           m_axi_arsize,
    output wire [1:0]           m_axi_arburst,
    output wire                 m_axi_arlock,
    output wire [3:0]           m_axi_arcache,
    output wire [2:0]           m_axi_arprot,
    output wire [3:0]           m_axi_arqos,
    output wire [USER_W-1:0]    m_axi_aruser,
    output wire [1:0]           m_axi_ardomain, // ACE-Lite
    output wire [3:0]           m_axi_arsnoop,  // ACE-Lite
    output wire [1:0]           m_axi_arbar,    // ACE-Lite
    output reg                  m_axi_arvalid,
    input  wire                 m_axi_arready,

    // ---------------- AXI read data ----------------
    input  wire [ID_W-1:0]      m_axi_rid,
    input  wire [DATA_W-1:0]    m_axi_rdata,
    input  wire [1:0]           m_axi_rresp,
    input  wire                 m_axi_rlast,
    input  wire                 m_axi_rvalid,
    output wire                 m_axi_rready
);

    // ------------------------------------------------------------------
    // log2 as a constant function ($clog2 is Verilog-2005)
    // ------------------------------------------------------------------
    function integer clog2;
        input integer value;
        integer v;
        begin
            v = value - 1;
            for (clog2 = 0; v > 0; clog2 = clog2 + 1)
                v = v >> 1;
        end
    endfunction

    localparam [2:0] AXSIZE = clog2(DATA_W/8);   // 128-bit -> 3'b100

    // ------------------------------------------------------------------
    // Fixed fields: single beat, full-width, INCR
    // ------------------------------------------------------------------
    assign m_axi_awid     = AXID;
    assign m_axi_awlen    = 8'd0;
    assign m_axi_awsize   = AXSIZE;
    assign m_axi_awburst  = 2'b01;          // INCR
    assign m_axi_awlock   = 1'b0;
    assign m_axi_awcache  = AXCACHE;
    assign m_axi_awprot   = AXPROT;
    assign m_axi_awqos    = 4'd0;
    assign m_axi_awuser   = AXUSER;
    assign m_axi_awdomain = AXDOMAIN;
    assign m_axi_awsnoop  = 3'b000;         // WriteNoSnoop / WriteUnique
    assign m_axi_awbar    = 2'b00;

    assign m_axi_wstrb    = {(DATA_W/8){1'b1}};
    assign m_axi_wlast    = 1'b1;           // only one beat

    assign m_axi_arid     = AXID;
    assign m_axi_arlen    = 8'd0;
    assign m_axi_arsize   = AXSIZE;
    assign m_axi_arburst  = 2'b01;
    assign m_axi_arlock   = 1'b0;
    assign m_axi_arcache  = AXCACHE;
    assign m_axi_arprot   = AXPROT;
    assign m_axi_arqos    = 4'd0;
    assign m_axi_aruser   = AXUSER;
    assign m_axi_ardomain = AXDOMAIN;
    assign m_axi_arsnoop  = 4'b0000;        // ReadNoSnoop / ReadOnce
    assign m_axi_arbar    = 2'b00;

    // ------------------------------------------------------------------
    // Start inputs: 2-FF sync + rising-edge detect.
    // (Harmless even if the ISSP sources are already synchronized.)
    // addr/wdata are treated as quasi-static: set them, then click start.
    // ------------------------------------------------------------------
    reg [2:0] wr_sync, rd_sync;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_sync <= 3'b000;
            rd_sync <= 3'b000;
        end else begin
            wr_sync <= {wr_sync[1:0], start_wr};
            rd_sync <= {rd_sync[1:0], start_rd};
        end
    end
    wire wr_pulse = wr_sync[1] & ~wr_sync[2];
    wire rd_pulse = rd_sync[1] & ~rd_sync[2];

    // ------------------------------------------------------------------
    // State machine
    // ------------------------------------------------------------------
    localparam [2:0] S_IDLE   = 3'd0,
                     S_WRITE  = 3'd1,   // AW and W in flight
                     S_WAIT_B = 3'd2,   // waiting for write response
                     S_RADDR  = 3'd3,   // AR in flight
                     S_WAIT_R = 3'd4;   // waiting for read data

    reg [2:0]  state;
    reg [31:0] wait_cnt;

    assign state_o      = state;
    assign busy         = (state != S_IDLE);

    // READY on response channels is simply "we're in the waiting state".
    assign m_axi_bready = (state == S_WAIT_B);
    assign m_axi_rready = (state == S_WAIT_R);

    // A handshake completes on any clock edge where VALID && READY.
    // An AW or W is "finished" if it was already accepted (VALID low)
    // or is being accepted right now.
    wire aw_finished = ~m_axi_awvalid | m_axi_awready;
    wire w_finished  = ~m_axi_wvalid  | m_axi_wready;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= S_IDLE;
            wait_cnt      <= 32'd0;
            m_axi_awvalid <= 1'b0;
            m_axi_wvalid  <= 1'b0;
            m_axi_arvalid <= 1'b0;
            m_axi_awaddr  <= {ADDR_W{1'b0}};
            m_axi_araddr  <= {ADDR_W{1'b0}};
            m_axi_wdata   <= {DATA_W{1'b0}};
            wr_done       <= 1'b0;
            rd_done       <= 1'b0;
            timeout       <= 1'b0;
            bresp_o       <= 2'b00;
            rresp_o       <= 2'b00;
            rdata_o       <= {DATA_W{1'b0}};
            rd_match      <= 1'b0;
            wr_count      <= 8'd0;
            rd_count      <= 8'd0;
        end else begin

            // ---- stuck detector (counts while not idle) ----
            if (state == S_IDLE)
                wait_cnt <= 32'd0;
            else if (wait_cnt != TIMEOUT_CYC) begin
                wait_cnt <= wait_cnt + 32'd1;
                if (wait_cnt == TIMEOUT_CYC - 1)
                    timeout <= 1'b1;
            end

            case (state)
            // ----------------------------------------------------------
            S_IDLE: begin
                if (wr_pulse) begin
                    m_axi_awaddr  <= addr;      // latch so payload is stable
                    m_axi_wdata   <= wdata;
                    m_axi_awvalid <= 1'b1;      // raise VALID; don't wait
                    m_axi_wvalid  <= 1'b1;      // for READY first
                    wr_done       <= 1'b0;
                    timeout       <= 1'b0;
                    state         <= S_WRITE;
                end else if (rd_pulse) begin
                    m_axi_araddr  <= addr;
                    m_axi_arvalid <= 1'b1;
                    rd_done       <= 1'b0;
                    timeout       <= 1'b0;
                    state         <= S_RADDR;
                end
            end

            // ----------------------------------------------------------
            // AW and W are independent: either can be accepted first.
            // Drop each VALID once its own handshake happens, and move on
            // only when both are done.
            S_WRITE: begin
                if (m_axi_awvalid && m_axi_awready) m_axi_awvalid <= 1'b0;
                if (m_axi_wvalid  && m_axi_wready ) m_axi_wvalid  <= 1'b0;
                if (aw_finished && w_finished)
                    state <= S_WAIT_B;
            end

            // ----------------------------------------------------------
            S_WAIT_B: begin
                if (m_axi_bvalid) begin           // bready is high here
                    bresp_o  <= m_axi_bresp;      // 00=OKAY 10=SLVERR 11=DECERR
                    wr_done  <= 1'b1;
                    wr_count <= wr_count + 8'd1;
                    state    <= S_IDLE;
                end
            end

            // ----------------------------------------------------------
            S_RADDR: begin
                if (m_axi_arready) begin          // arvalid is high here
                    m_axi_arvalid <= 1'b0;
                    state         <= S_WAIT_R;
                end
            end

            // ----------------------------------------------------------
            S_WAIT_R: begin
                if (m_axi_rvalid) begin           // rready is high here
                    rdata_o  <= m_axi_rdata;
                    rresp_o  <= m_axi_rresp;
                    rd_match <= (m_axi_rdata == wdata);
                    if (m_axi_rlast) begin        // single beat: always last
                        rd_done  <= 1'b1;
                        rd_count <= rd_count + 8'd1;
                        state    <= S_IDLE;
                    end
                end
            end

            default: state <= S_IDLE;
            endcase
        end
    end

endmodule