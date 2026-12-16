`timescale 1ns / 1fs
// Testbench for phase_tagger: A and B are asynchronous square waves with a
// constant frequency difference, so the B-A phase slides through many cycles.
// Writes one line per output to phase_tagger_out.csv:
//     tstamp, phase_out (raw integer, divide by 2^F), true B-A phase [cycles]
module tb_phase_tagger;
    localparam F = 16;

    real fA   = 1.015e6;          // A frequency [Hz]
    real dfB  = 1.0e3;            // B - A frequency [Hz]
    real lagB = 60.0;             // B starts this many degrees behind A
    real Tsim = 10.0e6;           // [ns]

    reg clk = 0, rst = 1, a_in = 0, b_in = 0;
    always #5 clk = ~clk;         // 100 MHz

    wire signed [32+F-1:0] phase_out;
    wire [31:0] tstamp_out;
    wire valid_out, ready;

    phase_tagger #(.F(F)) dut (
        .clk(clk), .rst(rst), .a_in(a_in), .b_in(b_in),
        .phase_out(phase_out), .tstamp_out(tstamp_out),
        .valid_out(valid_out), .ready(ready));

    // --- Input signals: rising edges of A at tA0 + k/fA, B at tB0 + k/fB
    real fB, tA0, tB0;
    initial begin
        fB  = fA + dfB;
        tA0 = 1000.0 + 3.3;                       // first A rising edge [ns]
        tB0 = tA0 + (lagB/360.0)*1e9/fA;          // first B rising edge [ns]
    end
    initial begin
        #(tA0); forever begin a_in = 1; #(0.5e9/fA); a_in = 0; #(0.5e9/fA); end
    end
    initial begin
        #(tB0); forever begin b_in = 1; #(0.5e9/fB); b_in = 0; #(0.5e9/fB); end
    end

    // True B-A phase [cycles] at time t [ns]
    function real true_ba(input real t);
        true_ba = fB*(t - tB0)*1e-9 - fA*(t - tA0)*1e-9;
    endfunction

    // --- Log outputs. The B edge was ~5.5 clocks before valid_out.
    integer fd;
    initial begin
        fd = $fopen("phase_tagger_out.csv", "w");
        $fdisplay(fd, "tstamp,phase_raw,true_cycles");
        #100 rst = 0;
        #(Tsim);
        $fclose(fd);
        $finish;
    end
    always @(posedge clk)
        if (valid_out)
            $fdisplay(fd, "%0d,%0d,%.9f", tstamp_out, phase_out, true_ba($realtime - 55.0));
endmodule
