// SPDX-License-Identifier: CERN-OHL-W-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// bootstrap_detector_stubs.v — formal-only stand-ins for udiv_seq.v and
// cordic.v (bootstrap_detector)
//
// bootstrap_detector_formal.v checks the detector's history taps, term
// gating, divide guard, arming, holdoff, reported index and handshake,
// none of which depends on a quotient, angle or magnitude. Both cores are
// proved on their own (udiv_seq.sby, cordic.sby), so here each is
// replaced by a module with the same ports that obeys the handshake
// contract in its header -- start sampled only while !busy, busy from
// that edge until done, done one cycle long, outputs held between
// results, reset clears all -- with arbitrary outputs and an arbitrary
// latency of at least one cycle, chosen per operation and per instance.
// That is a superset of the real cores' behaviour (fixed latencies, the
// four dividers finishing together), so a property proved with the stubs
// holds with the real cores.
//
// Verification-only. Not synthesized, not part of rtl/.

module udiv_seq #(
    parameter WIDTH = 64,
    parameter CNT_WIDTH = 7
) (
    input  wire             clk,
    input  wire             rst,
    input  wire             start,
    input  wire [WIDTH-1:0] dividend,
    input  wire [WIDTH-1:0] divisor,
    output reg              busy,
    output reg              done,
    output reg  [WIDTH-1:0] quotient
);
    (* anyseq *) wire [WIDTH-1:0] free_q;
    (* anyseq *) wire             finish;

    always @(posedge clk) begin
        if (rst) begin
            busy     <= 1'b0;
            done     <= 1'b0;
            quotient <= {WIDTH{1'b0}};
        end else begin
            done <= 1'b0;
            if (!busy) begin
                if (start) busy <= 1'b1;
            end else if (finish) begin
                busy     <= 1'b0;
                done     <= 1'b1;
                quotient <= free_q;
            end
        end
    end

    // The caller contract udiv_seq.v documents: never a zero divisor.
    always @(*) begin
        if (!rst && start && !busy) assert (divisor != {WIDTH{1'b0}});
    end

    wire unused_ok = &{1'b0, dividend, 1'b0};
endmodule

module cordic (
    input  wire               clk,
    input  wire               rst,
    input  wire               start,
    input  wire               mode,
    input  wire signed [15:0] in_a,
    input  wire signed [15:0] in_b,
    output reg                busy,
    output reg                done,
    output reg  signed [15:0] out_a,
    output reg  signed [31:0] out_b
);
    (* anyseq *) wire signed [15:0] free_a;
    (* anyseq *) wire signed [31:0] free_b;
    (* anyseq *) wire               finish;

    always @(posedge clk) begin
        if (rst) begin
            busy  <= 1'b0;
            done  <= 1'b0;
            out_a <= 16'sd0;
            out_b <= 32'sd0;
        end else begin
            done <= 1'b0;
            if (!busy) begin
                if (start) busy <= 1'b1;
            end else if (finish) begin
                busy  <= 1'b0;
                done  <= 1'b1;
                out_a <= free_a;
                out_b <= free_b;
            end
        end
    end

    wire unused_ok = &{1'b0, mode, in_a, in_b, 1'b0};
endmodule
