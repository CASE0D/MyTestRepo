`timescale 1ns / 1ps
// ============================================================================
// phase_tagger.v  -  Time-tagging phase meter: unwrapped phase of B relative to A
//
// On every rising edge of B, outputs
//
//     phase = (B edges counted) - (A edges counted + fraction of A period elapsed)
//
// as a signed fixed-point number in CYCLES, Q(IW.F):
//     integer part = whole-cycle (fringe) count, fraction = phase within a cycle.
//
// Method
//   * A free-running counter time-tags edges (units of clk periods).
//   * A's period is estimated from the time span of its last 2^K periods.
//   * A background divider keeps  recip = 2^(F+K+S) / span  up to date, so each
//     B edge costs only a multiply:  frac = (dt * recip) >> S,
//     where dt = clocks since the most recent A edge.
//
// Notes
//   * Counts wrap (two's complement). The integer offset at start-up is
//     arbitrary: zero it, or work with differences of phase_out.
//   * A missed or extra edge on A or B gives a permanent +/-1 cycle step.
//   * Supports A periods of 2 .. 2^DTW-1 clocks.
//   * Synchronizer latency is identical for A and B, so it cancels.
// ============================================================================
module phase_tagger #(
    parameter TW  = 32,   // timestamp counter width
    parameter IW  = 32,   // integer bits of phase_out
    parameter F   = 16,   // fraction bits of phase_out
    parameter K   = 4,    // A period averaged over 2^K periods
    parameter S   = 12,   // extra reciprocal precision bits
    parameter DTW = 16    // width of A period / time-since-A-edge [clocks]
)(
    input  wire                   clk,
    input  wire                   rst,         // synchronous, active high
    input  wire                   a_in,        // reference signal (asynchronous)
    input  wire                   b_in,        // measurement signal (asynchronous)
    output reg  signed [IW+F-1:0] phase_out,   // B - A [cycles], Q(IW.F)
    output reg  [TW-1:0]          tstamp_out,  // clk count at the B edge
    output reg                    valid_out,   // 1-clk strobe per B edge
    output wire                   ready        // A period estimate available
);
    localparam NH   = (1 << K) + 1;        // A timestamps kept (spans 2^K periods)
    localparam SPW  = DTW + K;             // span width
    localparam RW   = F + S;               // reciprocal width
    localparam DIVW = F + K + S + 1;       // dividend width (dividend = 2^(F+K+S))

    // ------------------------------------------------------------------------
    // Synchronizers + rising-edge detect
    // ------------------------------------------------------------------------
    (* ASYNC_REG = "TRUE" *) reg [1:0] a_sync, b_sync;
    reg a_d, b_d;
    always @(posedge clk) begin
        a_sync <= {a_sync[0], a_in};
        b_sync <= {b_sync[0], b_in};
        a_d    <= a_sync[1];
        b_d    <= b_sync[1];
    end
    wire a_edge = a_sync[1] & ~a_d;
    wire b_edge = b_sync[1] & ~b_d;

    // ------------------------------------------------------------------------
    // Free-running timestamp counter
    // ------------------------------------------------------------------------
    reg [TW-1:0] tcnt;
    always @(posedge clk)
        tcnt <= rst ? {TW{1'b0}} : tcnt + 1'b1;

    // ------------------------------------------------------------------------
    // A: edge count + timestamp history (ts[0] = newest)
    // ------------------------------------------------------------------------
    reg [IW-1:0] nA;
    reg [TW-1:0] ts [0:NH-1];
    reg [K+1:0]  nhist;                    // A edges seen, saturates at NH
    wire         hist_full = (nhist == NH);
    integer i;

    always @(posedge clk) begin
        if (rst) begin
            nA    <= 0;
            nhist <= 0;
        end else if (a_edge) begin
            nA    <= nA + 1'b1;
            if (!hist_full) nhist <= nhist + 1'b1;
        end
    end

    // Timestamp shift register. No reset, so it can map to SRLs
    // (the loop unrolls into NH parallel register assignments).
    always @(posedge clk) begin
        if (a_edge) begin
            ts[0] <= tcnt;
            for (i = 1; i < NH; i = i + 1) ts[i] <= ts[i-1];
        end
    end

    wire [TW-1:0]  span_full = ts[0] - ts[NH-1];   // 2^K A periods [clocks]
    wire [SPW-1:0] span      = span_full[SPW-1:0];

    // ------------------------------------------------------------------------
    // Reciprocal: recip = 2^(F+K+S) / span   (restoring divider, 1 bit/clk,
    // runs back to back in the background, DIVW clocks per result)
    // ------------------------------------------------------------------------
    reg            dv_busy;
    reg [DIVW-1:0] dv_n;                   // dividend bits, MSB shifted out first
    reg [DIVW-1:0] dv_q;                   // quotient, shifted in LSB first
    reg [SPW-1:0]  dv_r;                   // partial remainder
    reg [SPW-1:0]  dv_d;                   // divisor (latched span)
    reg [7:0]      dv_cnt;
    reg [RW-1:0]   recip;
    reg            recip_ok;

    wire [SPW:0]    r_sh  = {dv_r, dv_n[DIVW-1]};
    wire            r_ge  = (r_sh >= {1'b0, dv_d});
    wire [SPW:0]    r_sub = r_sh - {1'b0, dv_d};
    wire [DIVW-1:0] q_nxt = {dv_q[DIVW-2:0], r_ge};

    always @(posedge clk) begin
        if (rst) begin
            dv_busy  <= 1'b0;
            recip_ok <= 1'b0;
        end else if (!dv_busy) begin
            if (hist_full) begin
                dv_busy <= 1'b1;
                dv_n    <= {1'b1, {(DIVW-1){1'b0}}};
                dv_q    <= 0;
                dv_r    <= 0;
                dv_d    <= span;
                dv_cnt  <= DIVW;
            end
        end else begin
            dv_n   <= dv_n << 1;
            dv_q   <= q_nxt;
            dv_r   <= r_ge ? r_sub[SPW-1:0] : r_sh[SPW-1:0];
            dv_cnt <= dv_cnt - 1'b1;
            if (dv_cnt == 1) begin
                dv_busy  <= 1'b0;
                recip    <= q_nxt[RW-1:0];
                recip_ok <= 1'b1;
            end
        end
    end
    assign ready = recip_ok;

    // ------------------------------------------------------------------------
    // B: on each edge, phase = (nB - nA) - dt/P_A     (3-stage pipeline)
    // ------------------------------------------------------------------------
    reg  [IW-1:0]  nB;
    wire [IW-1:0]  nA_now  = a_edge ? nA + 1'b1 : nA;   // include an A edge
    wire [TW-1:0]  tA_now  = a_edge ? tcnt : ts[0];     // on the same clock
    wire [TW-1:0]  dt_full = tcnt - tA_now;
    wire [DTW-1:0] dt      = (|dt_full[TW-1:DTW]) ? {DTW{1'b1}} : dt_full[DTW-1:0];

    reg [DTW-1:0]    s1_dt;  reg [RW-1:0] s1_r;
    reg [IW-1:0]     s1_n,   s2_n;
    reg [TW-1:0]     s1_t,   s2_t;
    reg              s1_v,   s2_v;
    reg [DTW+RW-1:0] s2_p;

    always @(posedge clk) begin
        if (rst) begin
            nB <= 0;  s1_v <= 1'b0;  s2_v <= 1'b0;  valid_out <= 1'b0;
        end else begin
            if (b_edge) nB <= nB + 1'b1;

            // Stage 1: capture count difference, time since A edge, reciprocal
            s1_v  <= b_edge & recip_ok;
            s1_n  <= nB + 1'b1 - nA_now;
            s1_dt <= dt;
            s1_r  <= recip;
            s1_t  <= tcnt;

            // Stage 2: fraction of A period (multiply -> DSP48)
            s2_v  <= s1_v;
            s2_p  <= s1_dt * s1_r;
            s2_n  <= s1_n;
            s2_t  <= s1_t;

            // Stage 3: phase = count difference - fraction
            valid_out  <= s2_v;
            phase_out  <= {s2_n, {F{1'b0}}} - s2_p[DTW+RW-1:S];
            tstamp_out <= s2_t;
        end
    end
endmodule
