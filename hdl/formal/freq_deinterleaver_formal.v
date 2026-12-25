// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// freq_deinterleaver_formal.v — Formal harness for freq_deinterleaver
//
// Main property (framing vs a ghost symbol model): a symbol accepted with
// TUSER = {l, num_cells}, 1 <= num_cells <= Mmax, takes exactly num_cells
// input beats, then emits exactly num_cells output beats with TLAST on the
// last and only the last, accepts nothing while emitting, and returns to
// idle; a symbol with num_cells = 0 or above Mmax is consumed through its
// TLAST with nothing emitted and symbol_invalid set (sticky). Every RAM
// write and read address is below num_cells; G is stepped to k = l / 2
// before the first cell is taken. Supplementary: latched FFT size against
// the three allowed values with the invalid flag, reset, output stability.
//
// Not proved here: that H_l is a permutation of 0..num_cells-1 and the
// cell values. Nr is 13..15 by the FFT size, so the address generator
// cannot be shrunk; test_freq_deinterleaver.py checks every output cell
// bit-exact against lib/ofdm/freq_deinterleaver.cc for all three sizes,
// both parities and k jumps/restarts.
//
// Assumptions, each encoding a caller contract:
//   - cfg_fft_size is stable while not in reset (latched at reset).
//   - The first cycle is a reset.
//   - AXI4-S producer rule: an offered beat (TDATA/TLAST/TUSER) is held
//     until accepted; the ghost samples TUSER on the symbol's first beat.
//
// Depth 20 k-induction (unbounded). Covered: a symbol's first cell taken
// (an even 32K symbol, which needs no address search) and a bad symbol
// dropped through its TLAST. A whole symbol out is beyond BMC reach (the
// address search can take up to Mmax candidates per cell), so non-vacuity
// of the output framing comes from the committed mutants in hdl/mutants
// and the sims.
//
// Run: hdl/formal/run_formal.sh freq_deinterleaver

`include "axi4s_types.vh"

module freq_deinterleaver_formal (
    input wire clk,
    input wire rst
);

    localparam [2:0] ST_IDLE = 3'd0, ST_SEEK = 3'd1, ST_IN = 3'd2, ST_OUT_ADDR = 3'd3,
                     ST_OUT_RD = 3'd4, ST_OUT_HOLD = 3'd5, ST_DROP = 3'd6;

    (* anyseq *) reg [17:0] cfg_fft_size;
    (* anyseq *) reg [0:0]  s_axis_tdata;
    (* anyseq *) reg        s_axis_tvalid;
    (* anyseq *) reg        s_axis_tlast;
    (* anyseq *) reg [31:0] s_axis_tuser;
    (* anyseq *) reg        m_axis_tready;

    wire        cfg_fft_size_invalid, symbol_invalid;
    wire        s_axis_tready, m_axis_tvalid, m_axis_tlast;
    wire [0:0]  m_axis_tdata;

    wire [2:0]  state_p;
    wire [15:0] num_cells_p, p_p;
    wire [14:0] h_p, rd_addr_p, nr_mask_p, toggle_p, k_want_p, g_k_p;
    wire        h_ok_p, gather_p, odd_p;
    wire [16:0] mmax_p;
    wire [1:0]  size_sel_p;

    freq_deinterleaver_bare dut_top (
        .clk(clk), .rst(rst),
        .cfg_fft_size(cfg_fft_size), .cfg_fft_size_invalid(cfg_fft_size_invalid),
        .symbol_invalid(symbol_invalid),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .s_axis_tlast(s_axis_tlast),
        .s_axis_tuser(s_axis_tuser),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready), .m_axis_tlast(m_axis_tlast),
        .\dut.state (state_p), .\dut.num_cells (num_cells_p), .\dut.p (p_p),
        .\dut.h (h_p), .\dut.h_ok (h_ok_p), .\dut.rd_addr (rd_addr_p),
        .\dut.mmax (mmax_p), .\dut.nr_mask (nr_mask_p), .\dut.toggle (toggle_p),
        .\dut.size_sel (size_sel_p), .\dut.k_want (k_want_p), .\dut.g_k (g_k_p),
        .\dut.gather (gather_p), .\dut.odd (odd_p)
    );

    reg past_valid = 1'b0;
    always @(posedge clk) past_valid <= 1'b1;
    always @(*) if (!past_valid) assume (rst);

    reg        prev_rst;
    reg [17:0] prev_cfg;
    reg        prev_s_valid, prev_s_ready, prev_s_last;
    reg [31:0] prev_s_user;
    reg [0:0]  prev_s_data;
    reg        prev_m_valid, prev_m_ready, prev_m_last;
    reg [0:0]  prev_m_data;
    reg        prev_symbol_invalid, prev_cfg_invalid;
    always @(posedge clk) begin
        prev_rst            <= rst;
        prev_cfg            <= cfg_fft_size;
        prev_s_valid        <= s_axis_tvalid;
        prev_s_ready        <= s_axis_tready;
        prev_s_last         <= s_axis_tlast;
        prev_s_user         <= s_axis_tuser;
        prev_s_data         <= s_axis_tdata;
        prev_m_valid        <= m_axis_tvalid;
        prev_m_ready        <= m_axis_tready;
        prev_m_last         <= m_axis_tlast;
        prev_m_data         <= m_axis_tdata;
        prev_symbol_invalid <= symbol_invalid;
        prev_cfg_invalid    <= cfg_fft_size_invalid;
    end

    always @(*) begin
        if (past_valid && !rst && !prev_rst) begin
            assume (cfg_fft_size == prev_cfg);
            if (prev_s_valid && !prev_s_ready) begin
                assume (s_axis_tvalid);
                assume (s_axis_tdata == prev_s_data);
                assume (s_axis_tlast == prev_s_last);
                assume (s_axis_tuser == prev_s_user);
            end
        end
    end

    wire in_fire  = s_axis_tvalid && s_axis_tready;
    wire out_fire = m_axis_tvalid && m_axis_tready;

    //--------------------------------------------------------------------
    // Ghost symbol: phase 0 idle, 1 taking cells, 2 emitting, 3 dropping.
    //--------------------------------------------------------------------
    reg [1:0]  g_phase = 2'd0;
    reg [15:0] g_n = 16'd0, g_in = 16'd0, g_out = 16'd0;
    reg [14:0] g_k_want = 15'd0;
    wire [15:0] n_now = s_axis_tuser[15:0];
    wire        n_bad = (n_now == 16'd0) || ({1'b0, n_now} > mmax_p);
    always @(posedge clk) begin
        if (rst) begin
            g_phase <= 2'd0;
        end else begin
            case (g_phase)
                2'd0: if (s_axis_tvalid && state_p == ST_IDLE) begin
                    g_phase  <= n_bad ? 2'd3 : 2'd1;
                    g_n      <= n_now;
                    g_k_want <= s_axis_tuser[31:17];
                    g_in     <= 16'd0;
                    g_out    <= 16'd0;
                end
                2'd1: if (in_fire) begin
                    g_in <= g_in + 16'd1;
                    if (g_in + 16'd1 == g_n) g_phase <= 2'd2;
                end
                2'd2: if (out_fire) begin
                    g_out <= g_out + 16'd1;
                    if (g_out + 16'd1 == g_n) g_phase <= 2'd0;
                end
                default: if (in_fire && s_axis_tlast) g_phase <= 2'd0;
            endcase
        end
    end

    wire dut_out = (state_p == ST_OUT_ADDR) || (state_p == ST_OUT_RD) ||
                   (state_p == ST_OUT_HOLD);

    always @(*) begin
        if (past_valid && !rst) begin
            assert (state_p <= ST_DROP);
            assert (mmax_p == 17'd8192 || mmax_p == 17'd16384 || mmax_p == 17'd32768);
            assert (nr_mask_p == mmax_p[14:0] - 15'd1);  // Nr ones
            assert ({toggle_p, 1'b0} == mmax_p[15:0]);
            assert (size_sel_p == (mmax_p == 17'd8192 ? 2'd0 : mmax_p == 17'd16384 ? 2'd1 : 2'd2));
            if (g_phase == 2'd1 || g_phase == 2'd2) begin
                assert (gather_p == (size_sel_p == 2'd2 && !odd_p));
            end

            // Phases line up with the FSM.
            assert ((g_phase == 2'd0) == (state_p == ST_IDLE));
            assert ((g_phase == 2'd1) == (state_p == ST_SEEK || state_p == ST_IN));
            assert ((g_phase == 2'd2) == dut_out);
            assert ((g_phase == 2'd3) == (state_p == ST_DROP));

            // Beat counts and framing.
            if (g_phase == 2'd1 || g_phase == 2'd2) begin
                assert (g_n == num_cells_p);
                assert (g_n != 16'd0 && {1'b0, g_n} <= mmax_p);
            end
            if (g_phase == 2'd1) begin
                assert (g_in < g_n);
                if (state_p == ST_IN) assert (p_p == g_in);
                if (state_p == ST_SEEK) assert (g_in == 16'd0);
                assert (g_out == 16'd0);
            end
            if (g_phase == 2'd2) begin
                assert (g_out < g_n && p_p == g_out);
                if (state_p == ST_OUT_HOLD) begin
                    assert (m_axis_tvalid && m_axis_tlast == (p_p == num_cells_p - 16'd1));
                end
                if (out_fire) assert (m_axis_tlast == (g_out + 16'd1 == g_n));
            end
            assert (!(in_fire && g_phase == 2'd2));
            assert (!(in_fire && g_phase == 2'd0));
            assert (!(m_axis_tvalid && g_phase != 2'd2));
            if (m_axis_tvalid) assert (state_p == ST_OUT_HOLD);

            // RAM addresses stay inside the symbol.
            if (h_ok_p && (state_p == ST_IN || dut_out)) assert ({1'b0, h_p} < num_cells_p);
            if (state_p == ST_OUT_RD) assert ({1'b0, rd_addr_p} < num_cells_p);

            // G has reached k = l / 2 before the first cell.
            if (state_p == ST_SEEK || state_p == ST_IN || dut_out) begin
                assert (k_want_p == g_k_want);
            end
            if (state_p == ST_IN || dut_out) assert (g_k_p == g_k_want);
        end
        if (past_valid && !rst && !prev_rst) begin
            if (prev_m_valid && !prev_m_ready) begin
                assert (m_axis_tvalid && m_axis_tdata == prev_m_data &&
                        m_axis_tlast == prev_m_last);
            end
            if (prev_symbol_invalid) assert (symbol_invalid);
            assert (cfg_fft_size_invalid == prev_cfg_invalid);
        end
        if (past_valid && prev_rst) begin
            assert (state_p == ST_IDLE && !symbol_invalid && !m_axis_tvalid);
            assert (cfg_fft_size_invalid == !(prev_cfg == `ATSC3_FFT_8K ||
                                              prev_cfg == `ATSC3_FFT_16K ||
                                              prev_cfg == `ATSC3_FFT_32K));
            assert (mmax_p == (prev_cfg == `ATSC3_FFT_16K ? 17'd16384 :
                               prev_cfg == `ATSC3_FFT_32K ? 17'd32768 : 17'd8192));
        end
    end

    // symbol_invalid rises exactly when a bad symbol is seen.
    reg prev_bad_start;
    always @(posedge clk) prev_bad_start <= !rst && g_phase == 2'd0 && s_axis_tvalid &&
                                            state_p == ST_IDLE && n_bad;
    always @(*) begin
        if (past_valid && !rst && !prev_rst && !prev_symbol_invalid) begin
            assert (symbol_invalid == prev_bad_start);
        end
    end

    //--------------------------------------------------------------------
    // Cover: a first cell taken, and a dropped symbol.
    //--------------------------------------------------------------------
    always @(posedge clk) begin
        if (past_valid && !rst) begin
            cover (in_fire && g_phase == 2'd1 && g_in == 16'd0);
            cover (g_phase == 2'd3 && in_fire && s_axis_tlast);
        end
    end

endmodule
