// ============================================================================
// tb_f2h_axi_test_master.v
//
// Self-checking testbench for f2h_axi_test_master.v with a small AXI slave
// model (behavioral memory) that inserts random READY / VALID delays and
// accepts AW and W in either order, like a real interconnect may.
//
// Icarus:   iverilog -g2005 -o sim tb_f2h_axi_test_master.v f2h_axi_test_master.v
//           vvp sim            (writes tb.vcd for GTKWave)
// Questa:   vlog *.v ; vsim -c tb_f2h_axi_test_master -do "run -all"
// ============================================================================
`timescale 1ns/1ps

module tb_f2h_axi_test_master;

    localparam ADDR_W = 38, DATA_W = 128, ID_W = 4, USER_W = 8;

    reg clk = 0, rst_n = 0;
    always #2.5 clk = ~clk;                     // 200 MHz

    reg               start_wr = 0, start_rd = 0;
    reg  [ADDR_W-1:0] addr  = 0;
    reg  [DATA_W-1:0] wdata = 0;

    wire              busy, wr_done, rd_done, timeout, rd_match;
    wire [2:0]        state;
    wire [1:0]        bresp, rresp;
    wire [DATA_W-1:0] rdata;
    wire [7:0]        wr_count, rd_count;

    // AXI wires
    wire [ID_W-1:0]   awid, arid;
    wire [ADDR_W-1:0] awaddr, araddr;
    wire [7:0]        awlen, arlen;
    wire [2:0]        awsize, arsize, awprot, arprot, awsnoop;
    wire [1:0]        awburst, arburst, awdomain, ardomain, awbar, arbar;
    wire              awlock, arlock, awvalid, arvalid, wvalid, wlast;
    wire [3:0]        awcache, arcache, awqos, arqos, arsnoop;
    wire [USER_W-1:0] awuser, aruser;
    wire [DATA_W-1:0] wdata_ax;
    wire [DATA_W/8-1:0] wstrb;
    wire              bready, rready;

    reg               awready = 0, wready = 0, arready = 0;
    reg               bvalid = 0, rvalid = 0, rlast = 0;
    reg  [1:0]        bresp_s = 0, rresp_s = 0;
    reg  [DATA_W-1:0] rdata_s = 0;
    reg  [ID_W-1:0]   bid = 0, rid = 0;

    f2h_axi_test_master #(.TIMEOUT_CYC(200)) dut (
        .clk(clk), .rst_n(rst_n),
        .start_wr(start_wr), .start_rd(start_rd), .addr(addr), .wdata(wdata),
        .busy(busy), .state_o(state), .wr_done(wr_done), .rd_done(rd_done),
        .timeout(timeout), .bresp_o(bresp), .rresp_o(rresp), .rdata_o(rdata),
        .rd_match(rd_match), .wr_count(wr_count), .rd_count(rd_count),

        .m_axi_awid(awid), .m_axi_awaddr(awaddr), .m_axi_awlen(awlen),
        .m_axi_awsize(awsize), .m_axi_awburst(awburst), .m_axi_awlock(awlock),
        .m_axi_awcache(awcache), .m_axi_awprot(awprot), .m_axi_awqos(awqos),
        .m_axi_awuser(awuser), .m_axi_awdomain(awdomain),
        .m_axi_awsnoop(awsnoop), .m_axi_awbar(awbar),
        .m_axi_awvalid(awvalid), .m_axi_awready(awready),

        .m_axi_wdata(wdata_ax), .m_axi_wstrb(wstrb), .m_axi_wlast(wlast),
        .m_axi_wvalid(wvalid), .m_axi_wready(wready),

        .m_axi_bid(bid), .m_axi_bresp(bresp_s), .m_axi_bvalid(bvalid),
        .m_axi_bready(bready),

        .m_axi_arid(arid), .m_axi_araddr(araddr), .m_axi_arlen(arlen),
        .m_axi_arsize(arsize), .m_axi_arburst(arburst), .m_axi_arlock(arlock),
        .m_axi_arcache(arcache), .m_axi_arprot(arprot), .m_axi_arqos(arqos),
        .m_axi_aruser(aruser), .m_axi_ardomain(ardomain),
        .m_axi_arsnoop(arsnoop), .m_axi_arbar(arbar),
        .m_axi_arvalid(arvalid), .m_axi_arready(arready),

        .m_axi_rid(rid), .m_axi_rdata(rdata_s), .m_axi_rresp(rresp_s),
        .m_axi_rlast(rlast), .m_axi_rvalid(rvalid), .m_axi_rready(rready)
    );

    // ------------------------------------------------------------------
    // AXI slave model: 256 x 128-bit memory indexed by addr[11:4]
    // ------------------------------------------------------------------
    reg [DATA_W-1:0] mem [0:255];
    reg              slave_hang = 0;   // when 1, never raise AWREADY
    reg              slave_err  = 0;   // when 1, answer SLVERR

    reg              got_aw = 0, got_w = 0;
    reg [ADDR_W-1:0] aw_q;
    reg [DATA_W-1:0] w_q;
    reg              got_ar = 0;
    reg [ADDR_W-1:0] ar_q;
    integer i;

    always @(posedge clk) begin
        // random READY on address/data channels
        awready <= !slave_hang && !got_aw && ($random % 3 == 0);
        wready  <= !got_w  && ($random % 3 == 0);
        arready <= !got_ar && ($random % 3 == 0);

        if (awvalid && awready) begin
            got_aw <= 1; aw_q <= awaddr;
            if (awlen != 0 || awsize != 3'b100 || awburst != 2'b01)
                $display("%t ERROR: bad AW attributes", $time);
        end
        if (wvalid && wready) begin
            got_w <= 1; w_q <= wdata_ax;
            if (!wlast || wstrb != 16'hFFFF)
                $display("%t ERROR: bad W beat", $time);
        end

        // write response after both AW and W, with a random delay
        if (got_aw && got_w && !bvalid && ($random % 4 == 0)) begin
            mem[aw_q[11:4]] <= w_q;
            bvalid  <= 1;
            bresp_s <= slave_err ? 2'b10 : 2'b00;
            bid     <= awid;
        end
        if (bvalid && bready) begin
            bvalid <= 0; got_aw <= 0; got_w <= 0;
        end

        if (arvalid && arready) begin
            got_ar <= 1; ar_q <= araddr;
        end
        if (got_ar && !rvalid && ($random % 4 == 0)) begin
            rvalid  <= 1; rlast <= 1;
            rdata_s <= mem[ar_q[11:4]];
            rresp_s <= slave_err ? 2'b10 : 2'b00;
            rid     <= arid;
        end
        if (rvalid && rready) begin
            rvalid <= 0; rlast <= 0; got_ar <= 0;
        end
    end

    // ------------------------------------------------------------------
    // AXI rule checker: once VALID is high it must stay high, with a
    // stable payload, until READY.
    // ------------------------------------------------------------------
    reg              awv_d = 0, wv_d = 0, arv_d = 0;
    reg [ADDR_W-1:0] awa_d, ara_d;
    reg [DATA_W-1:0] wd_d;
    integer errors = 0;
    reg awready_d = 0, wready_d = 0, arready_d = 0;

    always @(posedge clk) begin
        if (awv_d && !awready_d && (!awvalid || awaddr != awa_d)) begin
            $display("%t ERROR: AWVALID/AWADDR changed before AWREADY", $time);
            errors = errors + 1;
        end
        if (wv_d && !wready_d && (!wvalid || wdata_ax != wd_d)) begin
            $display("%t ERROR: WVALID/WDATA changed before WREADY", $time);
            errors = errors + 1;
        end
        if (arv_d && !arready_d && (!arvalid || araddr != ara_d)) begin
            $display("%t ERROR: ARVALID/ARADDR changed before ARREADY", $time);
            errors = errors + 1;
        end
        awv_d <= awvalid; awa_d <= awaddr;
        wv_d  <= wvalid;  wd_d  <= wdata_ax;
        arv_d <= arvalid; ara_d <= araddr;
    end
    always @(posedge clk) begin
        awready_d <= awready; wready_d <= wready; arready_d <= arready;
    end

    // ------------------------------------------------------------------
    // Tasks that mimic clicking ISSP sources
    // ------------------------------------------------------------------
    task do_write(input [ADDR_W-1:0] a, input [DATA_W-1:0] d);
        begin
            addr = a; wdata = d;
            repeat (3) @(posedge clk);
            start_wr = 1; repeat (4) @(posedge clk); start_wr = 0;
            wait ((!busy && wr_done) || timeout);
            repeat (2) @(posedge clk);
        end
    endtask

    task do_read(input [ADDR_W-1:0] a, input [DATA_W-1:0] expect);
        begin
            addr = a; wdata = expect;      // wdata doubles as compare value
            repeat (3) @(posedge clk);
            start_rd = 1; repeat (4) @(posedge clk); start_rd = 0;
            wait ((!busy && rd_done) || timeout);
            repeat (2) @(posedge clk);
        end
    endtask

    task check(input cond, input [8*48-1:0] msg);
        begin
            if (cond) $display("  PASS  %0s", msg);
            else begin $display("  FAIL  %0s", msg); errors = errors + 1; end
        end
    endtask

    // ------------------------------------------------------------------
    // Test sequence
    // ------------------------------------------------------------------
    localparam [DATA_W-1:0] P1 = 128'hDEADBEEF_CAFEF00D_01234567_89ABCDEF;
    localparam [DATA_W-1:0] P2 = 128'h11112222_33334444_55556666_77778888;

    initial begin
        $dumpfile("tb.vcd");
        $dumpvars(0, tb_f2h_axi_test_master);
        for (i = 0; i < 256; i = i + 1) mem[i] = 0;

        repeat (5) @(posedge clk); rst_n = 1;
        repeat (5) @(posedge clk);

        $display("Test 1: write P1 @0x1000, read back");
        do_write(38'h0_0000_1000, P1);
        check(wr_done && bresp == 2'b00, "write completed, BRESP=OKAY");
        do_read (38'h0_0000_1000, P1);
        check(rd_done && rresp == 2'b00, "read completed, RRESP=OKAY");
        check(rdata == P1 && rd_match,   "read data matches P1");

        $display("Test 2: write P2 @0x1010, check both locations");
        do_write(38'h0_0000_1010, P2);
        do_read (38'h0_0000_1010, P2);
        check(rdata == P2 && rd_match,   "0x1010 reads P2");
        do_read (38'h0_0000_1000, P1);
        check(rdata == P1 && rd_match,   "0x1000 still reads P1");

        $display("Test 3: many back-to-back write/read pairs");
        for (i = 0; i < 20; i = i + 1) begin
            do_write(38'h0_0000_2000 + (i << 4), {4{$random}});
            do_read (38'h0_0000_2000 + (i << 4), mem[(38'h2000 + (i << 4)) >> 4 & 8'hFF]);
            if (!rd_match) begin
                $display("  FAIL  pair %0d mismatch", i); errors = errors + 1;
            end
        end
        check(wr_count == 8'd22 && rd_count == 8'd23, "transaction counters");

        $display("Test 4: slave returns SLVERR (like a firewall block)");
        slave_err = 1;
        do_write(38'h0_0000_1000, P2);
        check(bresp == 2'b10, "BRESP=SLVERR reported");
        do_read (38'h0_0000_1000, P2);
        check(rresp == 2'b10, "RRESP=SLVERR reported");
        slave_err = 0;

        $display("Test 5: slave never raises AWREADY (bridge in reset)");
        slave_hang = 1;
        do_write(38'h0_0000_1000, P1);
        check(timeout && state == 3'd1 && awvalid,
              "timeout flagged, still in WRITE, AWVALID held");

        $display("");
        if (errors == 0) $display("ALL TESTS PASSED");
        else             $display("%0d ERROR(S)", errors);
        $finish;
    end

    initial begin
        #2_000_000 $display("GLOBAL TIMEOUT"); $finish;
    end

endmodule