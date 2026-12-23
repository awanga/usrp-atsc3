// SPDX-License-Identifier: CERN-OHL-W-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// fft_engine_stub.v — formal-only stand-in for fft_engine.v (line_excisor)
//
// line_excisor_formal.v checks the excisor's ring, hop scheduling,
// output order and handshakes, none of which depends on a bin value.
// fft_engine.v is proved on its own (fft_engine.sby), so here it is
// replaced by a module with the same parameters and ports that obeys the
// contract in fft_engine.v's header -- size validated and latched at
// reset (invalid falls back to 2^MIN_LOG2), s_axis_tready only while
// loading, exactly N beats in, then N beats out with TLAST on the last,
// m_axis_tvalid/tdata/tlast held until accepted -- with arbitrary output
// data and arbitrary timing: input stalls while loading, the compute time
// and the gap before each output beat are all free choices. That is a
// superset of the real engine's behaviour, so a property proved with the
// stub holds with the real engine.
//
// Verification-only. Not synthesized, not part of rtl/.

`include "axi4s_types.vh"

module fft_engine #(
    parameter TWIDDLE_HEX = "fft_twiddles.hex",
    parameter MIN_LOG2    = 13,
    parameter MAX_LOG2    = 15,
    parameter INVERSE     = 0,
    parameter NORMALIZE   = 0,
    parameter DC_CENTER   = 1
) (
    input  wire         clk,
    input  wire         rst,
    input  wire [17:0]  cfg_fft_size,
    output reg          cfg_fft_size_invalid,

    `AXI4S_SLAVE(s_axis, `ATSC3_SAMPLE_WIDTH),
    `AXI4S_MASTER(m_axis, `ATSC3_SAMPLE_WIDTH)
);
    localparam AW = MAX_LOG2;

    (* anyseq *) wire [`ATSC3_SAMPLE_WIDTH-1:0] free_data;
    (* anyseq *) wire                           free_ready;  // load stall
    (* anyseq *) wire                           free_issue;  // next output beat

    reg       valid_now;
    reg [3:0] cfg_log2;
    integer   li;
    always @(*) begin
        valid_now = 1'b0;
        cfg_log2  = MIN_LOG2[3:0];
        for (li = MIN_LOG2; li <= MAX_LOG2; li = li + 1) begin
            if (cfg_fft_size == (18'd1 << li)) begin
                valid_now = 1'b1;
                cfg_log2  = li[3:0];
            end
        end
    end

    localparam PH_LOAD = 2'd0, PH_WAIT = 2'd1, PH_OUT = 2'd2;

    reg [1:0]    phase;
    reg [3:0]    log2_n;
    reg [AW-1:0] cnt;
    wire [AW:0]  last = ({{AW{1'b0}}, 1'b1} << log2_n) - 1'b1;

    always @(posedge clk) begin
        if (rst) begin
            cfg_fft_size_invalid <= !valid_now;
            log2_n        <= cfg_log2;
            cnt           <= {AW{1'b0}};
            phase         <= PH_LOAD;
            s_axis_tready <= 1'b0;
            m_axis_tvalid <= 1'b0;
            m_axis_tdata  <= {`ATSC3_SAMPLE_WIDTH{1'b0}};
            m_axis_tlast  <= 1'b0;
        end else begin
            case (phase)
                PH_LOAD: begin
                    s_axis_tready <= free_ready;
                    if (`AXI4S_FIRE(s_axis)) begin
                        cnt <= cnt + 1'b1;
                        if ({1'b0, cnt} == last) begin
                            cnt           <= {AW{1'b0}};
                            s_axis_tready <= 1'b0;
                            phase         <= PH_WAIT;
                        end
                    end
                end
                // Compute time, and the gap before each later beat.
                PH_WAIT: begin
                    if (free_issue) begin
                        m_axis_tvalid <= 1'b1;
                        m_axis_tdata  <= free_data;
                        m_axis_tlast  <= ({1'b0, cnt} == last);
                        phase         <= PH_OUT;
                    end
                end
                default: begin
                    // After a beat: the next one back to back or after a
                    // gap, or the next load once the last has gone.
                    if (m_axis_tready) begin
                        cnt <= cnt + 1'b1;
                        if ({1'b0, cnt} == last) begin
                            cnt           <= {AW{1'b0}};
                            m_axis_tvalid <= 1'b0;
                            m_axis_tlast  <= 1'b0;
                            phase         <= PH_LOAD;
                        end else if (free_issue) begin
                            m_axis_tdata <= free_data;
                            m_axis_tlast <= ({1'b0, cnt} + 1'b1 == last);
                        end else begin
                            m_axis_tvalid <= 1'b0;
                            m_axis_tlast  <= 1'b0;
                            phase         <= PH_WAIT;
                        end
                    end
                end
            endcase
        end
    end

    wire unused_ok = &{1'b0, s_axis_tdata, s_axis_tlast, 1'b0};
endmodule
