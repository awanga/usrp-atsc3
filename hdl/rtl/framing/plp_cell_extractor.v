// SPDX-License-Identifier: CERN-OHL-W-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// plp_cell_extractor.v — one non-dispersed PLP's cells from a Subframe's
// data cells (A/322 Section 9.3, L1D_plp_start / L1D_plp_size)
//
// Port of the routing in lib/framing/frame_receiver.cc
// (FrameReceiver::route) for one selected PLP: a Subframe's data cells,
// indexed from 0 in the order the frequency de-interleaver delivers them
// (in the first Subframe the Preamble's payload cells come first,
// 7.2.6.1), and the PLP's cells are those with index start .. start +
// size - 1. Dispersed PLPs (subslices), several PLPs at once and the
// other PlpDecoder limits are not handled here; FrameReceiver only routes
// PLPs that plp_decoder_config() accepts.
//
// Interface contract:
//   - s_begin (valid/ready with the begin_* fields) opens a Subframe:
//     begin_plp_present says the PLP is in it (the L1D_plp_id loop holds
//     it), begin_plp_start / begin_plp_size are its L1D_plp_start and
//     L1D_plp_size, and begin_payload is passed on unchanged on m_begin
//     (the time de-interleaver's per-Subframe L1-Detail fields). The
//     producer presents it after the previous Subframe's last cell and
//     before the Subframe's first; while s_begin_tvalid is high no cell
//     is accepted. It is accepted once every cell of the previous
//     Subframe has left on m_axis and its m_begin has been accepted, so
//     the consumer always sees a Subframe's m_begin before its first cell.
//     Fields are sampled on the handshake.
//   - m_begin is offered only for a Subframe that holds the PLP, and held
//     with its payload until accepted; no cell is accepted meanwhile.
//   - Cells before the first begin, outside the range, or in a Subframe
//     without the PLP are accepted and discarded. m_axis_tlast marks the
//     PLP's last cell of the Subframe (index start + size - 1);
//     s_axis_tlast is not used. A begin arriving before the previous
//     Subframe delivered all of its range sets subframe_short (sticky).
//   - m_axis_tdata/tlast hold while m_axis_tvalid is high and unaccepted.
//     One cell per cycle; s_axis_tready follows m_axis_tready
//     combinationally while the output register is full.
//
// AXI4-S: TDATA=cell (DATA_W bits, untouched) TVALID TREADY in;
// TDATA=cell TVALID TREADY TLAST(the PLP's last cell of the Subframe) out.

`include "axi4s_types.vh"

module plp_cell_extractor #(
    parameter DATA_W  = 64,
    parameter BEGIN_W = 1,
    parameter CNT_W   = 24  // L1D_plp_start / L1D_plp_size width
) (
    input  wire               clk,
    input  wire               rst,  // synchronous, active-high

    input  wire               s_begin_tvalid,
    output reg                s_begin_tready,
    input  wire               begin_plp_present,
    input  wire [CNT_W-1:0]   begin_plp_start,
    input  wire [CNT_W-1:0]   begin_plp_size,
    input  wire [BEGIN_W-1:0] begin_payload,

    output reg                m_begin_tvalid,
    input  wire               m_begin_tready,
    output reg  [BEGIN_W-1:0] m_begin_payload,

    output reg                subframe_short,

    `AXI4S_SLAVE(s_axis, DATA_W),
    `AXI4S_MASTER(m_axis, DATA_W)
);

    reg              active;   // a Subframe holding the PLP is open
    reg [CNT_W:0]    idx;      // index of the next cell in
    reg [CNT_W:0]    first, stop;  // the PLP's range, start .. stop - 1

    reg [DATA_W-1:0] out_data;
    reg              out_valid, out_last;

    wire out_free = !out_valid || m_axis_tready;
    wire in_range = active && idx >= first && idx < stop;

    always @(*) begin
        s_begin_tready = !out_valid && !m_begin_tvalid;
        s_axis_tready  = !s_begin_tvalid && !m_begin_tvalid && out_free;
        m_axis_tvalid  = out_valid;
        m_axis_tdata   = out_data;
        m_axis_tlast   = out_last;
    end

    always @(posedge clk) begin
        if (rst) begin
            active          <= 1'b0;
            idx             <= {(CNT_W + 1){1'b0}};
            first           <= {(CNT_W + 1){1'b0}};
            stop            <= {(CNT_W + 1){1'b0}};
            m_begin_tvalid  <= 1'b0;
            m_begin_payload <= {BEGIN_W{1'b0}};
            subframe_short  <= 1'b0;
            out_valid       <= 1'b0;
            out_last        <= 1'b0;
            out_data        <= {DATA_W{1'b0}};
        end else begin
            if (m_begin_tvalid && m_begin_tready) begin
                m_begin_tvalid <= 1'b0;
            end
            if (out_valid && m_axis_tready) begin
                out_valid <= 1'b0;
                out_last  <= 1'b0;
            end

            if (s_begin_tvalid && s_begin_tready) begin
                if (active && idx < stop) begin
                    subframe_short <= 1'b1;
                end
                active          <= begin_plp_present;
                idx             <= {(CNT_W + 1){1'b0}};
                first           <= {1'b0, begin_plp_start};
                stop            <= {1'b0, begin_plp_start} + {1'b0, begin_plp_size};
                m_begin_tvalid  <= begin_plp_present;
                m_begin_payload <= begin_payload;
            end else if (s_axis_tvalid && s_axis_tready) begin
                // idx stops at stop: nothing past the range is kept.
                if (active && idx < stop) begin
                    idx <= idx + 1'b1;
                end
                if (in_range) begin
                    out_data  <= s_axis_tdata;
                    out_valid <= 1'b1;
                    out_last  <= (idx + 1'b1 == stop);
                end
            end
        end
    end

    wire unused_tlast = s_axis_tlast;

endmodule
