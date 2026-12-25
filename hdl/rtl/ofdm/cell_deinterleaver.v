// SPDX-License-Identifier: CERN-OHL-W-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// cell_deinterleaver.v — inverse of the A/322 Section 7.1.5.2 Cell
// Interleaver (first stage of the Hybrid Time Interleaver), one FEC Block
// at a time
//
// Port of lib/ofdm/cell_deinterleaver.h/.cc (CellDeinterleaver). The
// interleaver reads FEC Block r of a TI Block as d[q] = g[L_r(q)],
//   L_r(q) = (L_0(q) + P(r)) mod Ncells,
// L_0 the values (i mod 2) 2^(Nd-1) + S_i below Ncells, S_i an (Nd-1)-bit
// LFSR (0 for i < 2, 1 at i = 2, then shifted with the taps for Nd),
// and P(r) the (r+1)-th value of the Nd-bit bit reversal of k = 0, 1, ...
// that is below Ncells; Nd = ceil(log2 Ncells). This block writes cell q
// to address L_r(q) and reads the FEC Block out in order. The permutation
// does not touch TDATA.
//
// Interface contract:
//   - cfg_num_cells (Ncells) is validated and LATCHED while rst is high.
//     Ncells outside 1025..MAX_CELLS (Nd outside 11..15; every Table 6.14
//     FEC Block size is inside) sets cfg_num_cells_invalid and the block
//     passes cells straight through, TLAST included (the C++ refuses the
//     configuration).
//   - A FEC Block is exactly Ncells beats; s_axis_tlast is not used.
//     s_axis_tuser on a FEC Block's first beat marks the first FEC Block
//     of a TI Block (r = 0); otherwise r counts on from the previous one.
//   - All Ncells cells are accepted before the first is emitted.
//     m_axis_tdata/tlast hold while m_axis_tvalid is high and unaccepted;
//     TLAST marks the FEC Block's last cell.
//   - Cycles per FEC Block: a few for P(r), about 2^Nd address candidates
//     plus 1-3 per cell (throughput is budgeted later).
//
// AXI4-S: TDATA=cell (DATA_W bits, untouched) TUSER(first FEC Block of a
// TI Block) TVALID TREADY in; TDATA=cell TVALID TREADY TLAST(FEC Block) out.

`include "axi4s_types.vh"

module cell_deinterleaver #(
    parameter DATA_W    = 64,
    parameter MAX_CELLS = 32768  // RAM depth, <= 32768
) (
    input  wire              clk,
    input  wire              rst,  // synchronous, active-high

    input  wire [15:0]       cfg_num_cells,
    output reg               cfg_num_cells_invalid,

    `AXI4S_SLAVE(s_axis, DATA_W),
    input  wire              s_axis_tuser,
    `AXI4S_MASTER(m_axis, DATA_W)
);

    localparam [2:0] ST_IDLE = 3'd0, ST_SHIFT = 3'd1, ST_IN = 3'd2, ST_OUT_ADDR = 3'd3,
                     ST_OUT_RD = 3'd4, ST_OUT_HOLD = 3'd5;

    //--------------------------------------------------------------------
    // Latched Ncells and Nd
    //--------------------------------------------------------------------
    reg [2:0] nd_now;  // Nd - 11
    always @(*) begin
        if (cfg_num_cells <= 16'd2048)       nd_now = 3'd0;
        else if (cfg_num_cells <= 16'd4096)  nd_now = 3'd1;
        else if (cfg_num_cells <= 16'd8192)  nd_now = 3'd2;
        else if (cfg_num_cells <= 16'd16384) nd_now = 3'd3;
        else                                 nd_now = 3'd4;
    end
    wire valid_now = (cfg_num_cells > 16'd1024) &&
                     ({1'b0, cfg_num_cells} <= MAX_CELLS[16:0]);

    reg        bypass;
    reg [15:0] ncells;
    reg [2:0]  nd;       // Nd - 11
    reg [13:0] s_taps;   // feedback taps into S bit Nd-2
    reg [14:0] toggle;   // 2^(Nd-1)

    reg [13:0] taps_now;
    always @(*) begin
        case (nd_now)
            3'd0:    taps_now = 14'h0009;  // Nd 11: bits 0, 3
            3'd1:    taps_now = 14'h0005;  // Nd 12: bits 0, 2
            3'd2:    taps_now = 14'h0053;  // Nd 13: bits 0, 1, 4, 6
            3'd3:    taps_now = 14'h0A33;  // Nd 14: bits 0, 1, 4, 5, 9, 11
            default: taps_now = 14'h1007;  // Nd 15: bits 0, 1, 2, 12
        endcase
    end

    //--------------------------------------------------------------------
    // FEC Block state
    //--------------------------------------------------------------------
    reg [2:0]  state;
    reg [15:0] q;        // cells taken in / sent out
    reg [14:0] k;        // bit-reversal counter for P(r)
    reg [14:0] shift;    // P(r)

    reg [15:0] i;        // L_0 candidate index
    reg [13:0] s;        // S_i
    reg [14:0] h;        // L_r(q), valid while h_ok
    reg        h_ok;

    reg [DATA_W-1:0] mem [0:MAX_CELLS-1];
    reg [14:0]       rd_addr;

    function [14:0] rev15;
        input [14:0] v;
        integer b;
        begin
            for (b = 0; b < 15; b = b + 1) rev15[b] = v[14 - b];
        end
    endfunction

    // Nd-bit reversal of k: the 15-bit reversal shifted down by 15 - Nd.
    wire [14:0] k_rev    = rev15(k) >> (3'd4 - nd);
    wire        shift_ok = {1'b0, k_rev} < ncells;

    wire [14:0] l0       = (i[0] ? toggle : 15'd0) | {1'b0, s};
    wire        l0_ok    = {1'b0, l0} < ncells;
    // L_0 + P < 2 Ncells, so one subtraction reduces it, and the result
    // is below Ncells <= 32768: bit 15 is always 0.
    wire [15:0] sum      = {1'b0, l0} + {1'b0, shift};
    wire [15:0] addr     = (sum >= ncells) ? sum - ncells : sum;
    wire        unused_addr_msb = addr[15];
    wire        s_fb     = ^(s & s_taps);
    wire [13:0] s_step   = (s >> 1) | (s_fb ? toggle[14:1] : 14'd0);
    wire [13:0] s_next   = (i == 16'd1) ? 14'd1 : (i == 16'd0) ? 14'd0 : s_step;

    wire gen_run = (state == ST_IN) && !h_ok;
    wire last_q  = (q == ncells - 1'b1);

    reg [DATA_W-1:0] out_data;
    reg              out_valid, out_last;
    always @(*) begin
        if (bypass) begin
            s_axis_tready = m_axis_tready;
            m_axis_tvalid = s_axis_tvalid;
            m_axis_tdata  = s_axis_tdata;
            m_axis_tlast  = s_axis_tlast;
        end else begin
            s_axis_tready = (state == ST_IN) && h_ok;
            m_axis_tvalid = out_valid;
            m_axis_tdata  = out_data;
            m_axis_tlast  = out_last;
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            cfg_num_cells_invalid <= !valid_now;
            bypass    <= !valid_now;
            ncells    <= cfg_num_cells;
            nd        <= nd_now;
            s_taps    <= taps_now;
            toggle    <= 15'h0400 << nd_now;
            state     <= ST_IDLE;
            q         <= 16'd0;
            k         <= 15'd0;
            shift     <= 15'd0;
            i         <= 16'd0;
            s         <= 14'd0;
            h         <= 15'd0;
            h_ok      <= 1'b0;
            rd_addr   <= 15'd0;
            out_valid <= 1'b0;
            out_last  <= 1'b0;
            out_data  <= {DATA_W{1'b0}};
        end else if (!bypass) begin
            if (gen_run) begin
                if (l0_ok) begin
                    h    <= addr[14:0];
                    h_ok <= 1'b1;
                end
                i <= i + 1'b1;
                s <= s_next;
            end

            case (state)
                ST_IDLE: begin
                    if (s_axis_tvalid) begin
                        if (s_axis_tuser) begin
                            k <= 15'd0;
                        end
                        state <= ST_SHIFT;
                    end
                end

                ST_SHIFT: begin
                    k <= k + 1'b1;
                    if (shift_ok) begin
                        shift <= k_rev;
                        q     <= 16'd0;
                        i     <= 16'd0;
                        s     <= 14'd0;
                        h_ok  <= 1'b0;
                        state <= ST_IN;
                    end
                end

                ST_IN: begin
                    if (s_axis_tvalid && s_axis_tready) begin
                        mem[h] <= s_axis_tdata;
                        h_ok   <= 1'b0;
                        if (last_q) begin
                            q     <= 16'd0;
                            state <= ST_OUT_ADDR;
                        end else begin
                            q <= q + 1'b1;
                        end
                    end
                end

                ST_OUT_ADDR: begin
                    rd_addr <= q[14:0];
                    state   <= ST_OUT_RD;
                end

                ST_OUT_RD: begin
                    out_data  <= mem[rd_addr];
                    out_valid <= 1'b1;
                    out_last  <= last_q;
                    state     <= ST_OUT_HOLD;
                end

                ST_OUT_HOLD: begin
                    if (m_axis_tready) begin
                        out_valid <= 1'b0;
                        out_last  <= 1'b0;
                        if (last_q) begin
                            state <= ST_IDLE;
                        end else begin
                            q     <= q + 1'b1;
                            state <= ST_OUT_ADDR;
                        end
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
