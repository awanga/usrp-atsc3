// SPDX-License-Identifier: CERN-OHL-W-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// freq_deinterleaver.v — inverse of the A/322 Section 7.3 frequency
// interleaver, one OFDM symbol at a time
//
// Port of lib/ofdm/freq_deinterleaver.h/.cc (FreqDeinterleaver). The
// interleaver permutes a symbol's num_cells data cells with the address
// sequence H_l(p): candidates (i mod 2) 2^(Nr-1) + R_i XOR G_k, i = 0, 1,
// ..., Mmax-1, kept when below num_cells (the address check), with
//   - R'_i an (Nr-1)-bit LFSR (0 for i < 2, 1 at i = 2, then shifted with
//     the Table 7.11 taps), wired to R_i by Tables 7.12-7.14 (8K and 16K:
//     separate wirings for even and odd l; 32K: one wiring),
//   - G_k an Nr-bit LFSR, all ones at k = 0, stepped once per k = l / 2,
// and Nr = log2(Mmax), Mmax the FFT size. The transmitter writes
// a[p] = x[H(p)] (8K, 16K, odd 32K symbols: this block scatters cell p to
// address H(p)) or a[H(p)] = x[p] (even 32K symbols: this block gathers
// output p from address H(p)). The permutation does not touch TDATA, so
// any cell payload works ({cell, weight} downstream of the equalizer).
//
// Interface contract:
//   - cfg_fft_size (8192, 16384 or 32768) is validated and LATCHED while
//     rst is high, as in cp_removal.v; any other value uses 8K and sets
//     cfg_fft_size_invalid.
//   - s_axis_tuser = {l[15:0], num_cells[15:0]} is sampled on each symbol's
//     first beat: l counts the Subframe's symbols as
//     FreqDeinterleaver::set_symbol_index() does. G_k is kept from the
//     previous symbol, so consecutive l cost one step; a smaller l
//     restarts G from k = 0.
//   - A symbol is exactly num_cells beats; s_axis_tlast is not used for
//     framing, except that a symbol with num_cells = 0 or above the FFT
//     size is dropped through its TLAST beat, nothing is emitted for it
//     and symbol_invalid (sticky until reset) is set. The C++ copies
//     nothing for such a symbol.
//   - All num_cells cells are accepted before the first is emitted; the
//     next symbol is accepted only after the last cell has left (TLAST).
//     m_axis_tdata/tlast hold while m_axis_tvalid is high and unaccepted.
//   - Cycles per symbol: about Mmax address candidates plus 1-3 per cell
//     (throughput is budgeted later).
//
// AXI4-S: TDATA=cell (DATA_W bits, untouched) TUSER={l, num_cells} TVALID
// TREADY in; TDATA=cell TVALID TREADY TLAST(symbol) out.

`include "axi4s_types.vh"

module freq_deinterleaver #(
    parameter DATA_W = 64
) (
    input  wire              clk,
    input  wire              rst,  // synchronous, active-high

    input  wire [17:0]       cfg_fft_size,  // literal: 8192/16384/32768
    output reg               cfg_fft_size_invalid,
    output reg               symbol_invalid,

    `AXI4S_SLAVE(s_axis, DATA_W),
    input  wire [31:0]       s_axis_tuser,
    `AXI4S_MASTER(m_axis, DATA_W)
);

    localparam MMAX = 32768;

    localparam [2:0] ST_IDLE = 3'd0, ST_SEEK = 3'd1, ST_IN = 3'd2, ST_OUT_ADDR = 3'd3,
                     ST_OUT_RD = 3'd4, ST_OUT_HOLD = 3'd5, ST_DROP = 3'd6;

    //--------------------------------------------------------------------
    // Latched FFT size: 0 = 8K (Nr 13), 1 = 16K (Nr 14), 2 = 32K (Nr 15)
    //--------------------------------------------------------------------
    wire size_valid_now = (cfg_fft_size == `ATSC3_FFT_8K) ||
                          (cfg_fft_size == `ATSC3_FFT_16K) ||
                          (cfg_fft_size == `ATSC3_FFT_32K);
    reg  [1:0]  size_sel;
    reg  [16:0] mmax;      // Mmax
    reg  [14:0] nr_mask;   // Nr ones
    reg  [14:0] toggle;    // 2^(Nr-1)

    // Table 7.11 feedback taps (bit positions of R'_{i-1} and G_{k-1}).
    reg  [13:0] r_taps;
    reg  [14:0] g_taps;
    always @(*) begin
        case (size_sel)
            2'd1:    begin r_taps = 14'h0A33; g_taps = 15'h1007; end  // 16K
            2'd2:    begin r_taps = 14'h1007; g_taps = 15'h0003; end  // 32K
            default: begin r_taps = 14'h0053; g_taps = 15'h0A33; end  // 8K
        endcase
    end

    function [13:0] wire_8k_even;
        input [11:0] rp;
        begin
            wire_8k_even = 14'd0;
            wire_8k_even[5] = rp[11];
            wire_8k_even[11] = rp[10];
            wire_8k_even[3] = rp[9];
            wire_8k_even[0] = rp[8];
            wire_8k_even[10] = rp[7];
            wire_8k_even[8] = rp[6];
            wire_8k_even[6] = rp[5];
            wire_8k_even[9] = rp[4];
            wire_8k_even[2] = rp[3];
            wire_8k_even[4] = rp[2];
            wire_8k_even[1] = rp[1];
            wire_8k_even[7] = rp[0];
        end
    endfunction

    function [13:0] wire_8k_odd;
        input [11:0] rp;
        begin
            wire_8k_odd = 14'd0;
            wire_8k_odd[8] = rp[11];
            wire_8k_odd[10] = rp[10];
            wire_8k_odd[7] = rp[9];
            wire_8k_odd[6] = rp[8];
            wire_8k_odd[0] = rp[7];
            wire_8k_odd[5] = rp[6];
            wire_8k_odd[2] = rp[5];
            wire_8k_odd[1] = rp[4];
            wire_8k_odd[3] = rp[3];
            wire_8k_odd[9] = rp[2];
            wire_8k_odd[4] = rp[1];
            wire_8k_odd[11] = rp[0];
        end
    endfunction

    function [13:0] wire_16k_even;
        input [12:0] rp;
        begin
            wire_16k_even = 14'd0;
            wire_16k_even[8] = rp[12];
            wire_16k_even[4] = rp[11];
            wire_16k_even[3] = rp[10];
            wire_16k_even[2] = rp[9];
            wire_16k_even[0] = rp[8];
            wire_16k_even[11] = rp[7];
            wire_16k_even[1] = rp[6];
            wire_16k_even[5] = rp[5];
            wire_16k_even[12] = rp[4];
            wire_16k_even[10] = rp[3];
            wire_16k_even[6] = rp[2];
            wire_16k_even[7] = rp[1];
            wire_16k_even[9] = rp[0];
        end
    endfunction

    function [13:0] wire_16k_odd;
        input [12:0] rp;
        begin
            wire_16k_odd = 14'd0;
            wire_16k_odd[7] = rp[12];
            wire_16k_odd[9] = rp[11];
            wire_16k_odd[5] = rp[10];
            wire_16k_odd[3] = rp[9];
            wire_16k_odd[11] = rp[8];
            wire_16k_odd[1] = rp[7];
            wire_16k_odd[4] = rp[6];
            wire_16k_odd[0] = rp[5];
            wire_16k_odd[2] = rp[4];
            wire_16k_odd[12] = rp[3];
            wire_16k_odd[10] = rp[2];
            wire_16k_odd[8] = rp[1];
            wire_16k_odd[6] = rp[0];
        end
    endfunction

    function [13:0] wire_32k;
        input [13:0] rp;
        begin
            wire_32k = 14'd0;
            wire_32k[6] = rp[13];
            wire_32k[5] = rp[12];
            wire_32k[0] = rp[11];
            wire_32k[10] = rp[10];
            wire_32k[8] = rp[9];
            wire_32k[1] = rp[8];
            wire_32k[11] = rp[7];
            wire_32k[12] = rp[6];
            wire_32k[2] = rp[5];
            wire_32k[9] = rp[4];
            wire_32k[4] = rp[3];
            wire_32k[3] = rp[2];
            wire_32k[13] = rp[1];
            wire_32k[7] = rp[0];
        end
    endfunction

    //--------------------------------------------------------------------
    // Symbol state
    //--------------------------------------------------------------------
    reg [2:0]  state;
    reg [15:0] num_cells;
    reg [14:0] k_want;    // l / 2
    reg        odd;       // l mod 2
    reg        gather;    // even 32K symbol: out[p] = in[H(p)]
    reg [15:0] p;         // cells taken in / sent out

    reg [14:0] g;         // G_k
    reg [14:0] g_k;

    reg [15:0] i;         // candidate index
    reg [13:0] rp;        // R'_i
    reg [14:0] h;         // H(p), valid while h_ok
    reg        h_ok;

    reg [DATA_W-1:0] mem [0:MMAX-1];
    reg [14:0]       rd_addr;

    // R_i through the wiring for this size and symbol parity.
    reg [13:0] r_wired;
    always @(*) begin
        case (size_sel)
            2'd1:    r_wired = odd ? wire_16k_odd(rp[12:0]) : wire_16k_even(rp[12:0]);
            2'd2:    r_wired = wire_32k(rp);
            default: r_wired = odd ? wire_8k_odd(rp[11:0]) : wire_8k_even(rp[11:0]);
        endcase
    end
    wire [14:0] cand     = ((i[0] ? toggle : 15'd0) | {1'b0, r_wired}) ^ g;
    wire        cand_ok  = {1'b0, cand} < num_cells;
    // R'_{i+1}: 0 before i = 2, 1 at i = 2, then the LFSR step (the
    // feedback enters bit Nr-2, which is toggle >> 1).
    wire        r_fb     = ^(rp & r_taps);
    wire [13:0] rp_step  = (rp >> 1) | (r_fb ? toggle[14:1] : 14'd0);
    wire [13:0] rp_next  = (i == 16'd1) ? 14'd1 : (i == 16'd0) ? 14'd0 : rp_step;
    wire        g_fb     = ^(g & g_taps);
    wire [14:0] g_step   = (g >> 1) | (g_fb ? toggle : 15'd0);

    wire gen_run = !h_ok && ((state == ST_IN && !gather) ||
                             (gather && (state == ST_OUT_ADDR || state == ST_OUT_RD ||
                                         state == ST_OUT_HOLD)));

    wire [15:0] n_now   = s_axis_tuser[15:0];
    wire        last_in = (p == num_cells - 1'b1);

    always @(*) begin
        case (state)
            ST_IN:   s_axis_tready = gather || h_ok;
            ST_DROP: s_axis_tready = 1'b1;
            default: s_axis_tready = 1'b0;
        endcase
    end

    always @(posedge clk) begin
        if (rst) begin
            cfg_fft_size_invalid <= !size_valid_now;
            case (size_valid_now ? cfg_fft_size : `ATSC3_FFT_8K)
                `ATSC3_FFT_16K: begin
                    size_sel <= 2'd1; mmax <= 17'd16384; nr_mask <= 15'h3FFF; toggle <= 15'h2000;
                    g <= 15'h3FFF;
                end
                `ATSC3_FFT_32K: begin
                    size_sel <= 2'd2; mmax <= 17'd32768; nr_mask <= 15'h7FFF; toggle <= 15'h4000;
                    g <= 15'h7FFF;
                end
                default: begin
                    size_sel <= 2'd0; mmax <= 17'd8192; nr_mask <= 15'h1FFF; toggle <= 15'h1000;
                    g <= 15'h1FFF;
                end
            endcase
            g_k            <= 15'd0;
            symbol_invalid <= 1'b0;
            state          <= ST_IDLE;
            num_cells      <= 16'd0;
            k_want         <= 15'd0;
            odd            <= 1'b0;
            gather         <= 1'b0;
            p              <= 16'd0;
            i              <= 16'd0;
            rp             <= 14'd0;
            h              <= 15'd0;
            h_ok           <= 1'b0;
            rd_addr        <= 15'd0;
            m_axis_tvalid  <= 1'b0;
            m_axis_tlast   <= 1'b0;
            m_axis_tdata   <= {DATA_W{1'b0}};
        end else begin
            if (gen_run) begin
                if (cand_ok) begin
                    h    <= cand;
                    h_ok <= 1'b1;
                end
                i  <= i + 1'b1;
                rp <= rp_next;
            end

            case (state)
                ST_IDLE: begin
                    if (s_axis_tvalid) begin
                        if (n_now == 16'd0 || {1'b0, n_now} > mmax) begin
                            symbol_invalid <= 1'b1;
                            state          <= ST_DROP;
                        end else begin
                            num_cells <= n_now;
                            k_want    <= s_axis_tuser[31:17];
                            odd       <= s_axis_tuser[16];
                            gather    <= (size_sel == 2'd2) && !s_axis_tuser[16];
                            state     <= ST_SEEK;
                        end
                    end
                end

                ST_SEEK: begin
                    if (k_want < g_k) begin
                        g   <= nr_mask;
                        g_k <= 15'd0;
                    end else if (k_want != g_k) begin
                        g   <= g_step;
                        g_k <= g_k + 1'b1;
                    end else begin
                        p     <= 16'd0;
                        i     <= 16'd0;
                        rp    <= 14'd0;
                        h_ok  <= 1'b0;
                        state <= ST_IN;
                    end
                end

                ST_IN: begin
                    if (s_axis_tvalid && s_axis_tready) begin
                        mem[gather ? p[14:0] : h] <= s_axis_tdata;
                        h_ok <= 1'b0;
                        if (last_in) begin
                            p     <= 16'd0;
                            i     <= 16'd0;
                            rp    <= 14'd0;
                            state <= ST_OUT_ADDR;
                        end else begin
                            p <= p + 1'b1;
                        end
                    end
                end

                ST_OUT_ADDR: begin
                    if (!gather || h_ok) begin
                        rd_addr <= gather ? h : p[14:0];
                        h_ok    <= 1'b0;
                        state   <= ST_OUT_RD;
                    end
                end

                ST_OUT_RD: begin
                    m_axis_tdata  <= mem[rd_addr];
                    m_axis_tvalid <= 1'b1;
                    m_axis_tlast  <= last_in;
                    state         <= ST_OUT_HOLD;
                end

                ST_OUT_HOLD: begin
                    if (m_axis_tready) begin
                        m_axis_tvalid <= 1'b0;
                        m_axis_tlast  <= 1'b0;
                        if (last_in) begin
                            state <= ST_IDLE;
                        end else begin
                            p     <= p + 1'b1;
                            state <= ST_OUT_ADDR;
                        end
                    end
                end

                ST_DROP: begin
                    if (s_axis_tvalid && s_axis_tlast) begin
                        state <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
