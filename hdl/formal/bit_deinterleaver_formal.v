// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// bit_deinterleaver_formal.v — Formal harness for bit_deinterleaver
//
// Main property (data integrity): LLR j of a FEC Block is written to RAM
// word j, and the LLR emitted as codeword bit k is read from word q(k),
// where q is the lib's own formula (lib/fec/bit_deinterleaver.cc, its
// divisions and remainders written out here as quotient/remainder
// certificates, see below) for the group position the
// ROM returns. With a plain RAM this makes output k equal input q(k), so
// the RAM and the ROM are cut (free values) in the .sby. Framing: only a
// FEC Block of exactly Ninner beats is emitted, as exactly Ninner beats
// with TLAST on the last and only there; any other length sets
// block_length_error and nothing comes out. Supplementary: an undefined
// configuration discards everything and raises cfg_invalid, the derived
// constants (N1, Ngroup mod eta, Nr1, Nr2, c N1, c Nr2) match their
// definitions, the AXI hold rule, reset.
//
// The formula is checked for every combination of the latched eta,
// Ngroup, Nouter / 360 and code / block-interleaver types that satisfy
// A/322's structure (eta even 2..12, Ngroup 180 or 45 with eta <= 8 for
// 45, Nouter / 360 below Ngroup), a superset of the 120 defined codes.
// Not proved here: the Table 6.4/6.8/6.9 lookups from cfg_code_rate and
// cfg_modulation to those values, and the ROM contents; the sim
// (test_bit_deinterleaver.py, every configuration with HDL_FULL=1) checks
// both bit-exactly against the lib.
//
// Assumptions, each encoding a caller contract:
//   - The configuration inputs are stable while not in reset (latched at
//     reset).
//   - The first cycle is a reset.
//   - AXI4-S producer rule: an offered beat is held until accepted.
//   - The ROM's group positions are below Ngroup (each table is a
//     permutation of 0..Ngroup-1; bit_deinterleaver_gen checks it).
//
// Unbounded, in the three jobs below, every assertion's cone proved on its
// own by prove_pdr.sh (k-induction or ABC PDR); smtbmc k-induction of the
// whole model did not finish in 30 minutes. Covered (smtbmc, depth 40,
// with the first job): the configuration
// finished, a wrong-length block flagged. A whole FEC Block (16200 beats)
// is beyond BMC reach, so no output beat is covered; the sims and the
// committed mutants give the output checks their non-vacuity.
//
// Run: hdl/formal/run_formal.sh bit_deinterleaver bit_deinterleaver_io bit_deinterleaver_q

// Assume-guarantee in three jobs over this one harness, each assuming
// what the ones before it proved (sound: a proved invariant holds in every
// reachable state, so assuming it removes none):
//   bit_deinterleaver.sby      the configuration, handshake and reset
//                              checks (CFG_CHECK);
//   bit_deinterleaver_io.sby   (BDI_IO) the input and output framing
//                              (IO_CHECK), which need the configuration
//                              constants a per-cone proof would not get;
//   bit_deinterleaver_q.sby    (BDI_Q) the read address against the lib's
//                              q(k) (Q_CHECK), which needs the framing.
`ifdef BDI_Q
`define CFG_CHECK(x) assume (x)
`define IO_CHECK(x)  assume (x)
`define Q_CHECK(x)   assert (x)
`elsif BDI_IO
`define CFG_CHECK(x) assume (x)
`define IO_CHECK(x)  assert (x)
`define Q_CHECK(x)
`else
`define CFG_CHECK(x) assert (x)
`define IO_CHECK(x)
`define Q_CHECK(x)
`endif

module bit_deinterleaver_formal (
    input wire clk,
    input wire rst
);

    localparam [3:0] ST_CFG_DIV = 4'd0, ST_CFG_MUL = 4'd1, ST_CFG_MULT = 4'd2, ST_IN = 4'd3,
                     ST_OUT_G = 4'd4, ST_OUT_Q = 4'd5, ST_OUT_RD = 4'd6, ST_OUT_HOLD = 4'd7,
                     ST_DEAD = 4'd8, ST_CFG_NR2 = 4'd9;

    (* anyseq *) reg [3:0] cfg_code_rate;
    (* anyseq *) reg [3:0] cfg_modulation;
    (* anyseq *) reg       cfg_short;
    (* anyseq *) reg [0:0] s_axis_tdata;
    (* anyseq *) reg       s_axis_tvalid;
    (* anyseq *) reg       s_axis_tlast;
    (* anyseq *) reg       m_axis_tready;

    wire        cfg_invalid, block_length_error;
    wire        s_axis_tready, m_axis_tvalid, m_axis_tlast;
    wire [0:0]  m_axis_tdata;

    wire [3:0]   state_p, eta_p, c_idx_p;
    wire [15:0]  wr_p, k_p, rd_addr_p, ninner_p, nouter_p;
    wire         over_p, ldpc_a_p, block_b_p;
    wire [7:0]   g_p, t_p, gp_p, ngroup_p, kg_p, qldpc_p, n1_p, rem_p, eta_n1_p;
    wire [8:0]   w_p, s_p;
    wire [3:0]   col1_p, col2_p;
    wire [15:0]  row1_p, row2_p;
    wire [14:0]  nr1_p;
    wire [11:0]  nr2_p;
    wire [95:0]  mn1_p;
    wire [143:0] mnr2_p;

    bit_deinterleaver_bare dut_top (
        .clk(clk), .rst(rst),
        .cfg_code_rate(cfg_code_rate), .cfg_modulation(cfg_modulation),
        .cfg_short(cfg_short), .cfg_invalid(cfg_invalid),
        .block_length_error(block_length_error),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .s_axis_tlast(s_axis_tlast),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready), .m_axis_tlast(m_axis_tlast),
        .\dut.state (state_p), .\dut.wr (wr_p), .\dut.over (over_p), .\dut.k (k_p),
        .\dut.g (g_p), .\dut.w (w_p), .\dut.t (t_p), .\dut.s (s_p), .\dut.gp (gp_p),
        .\dut.rd_addr (rd_addr_p), .\dut.eta (eta_p), .\dut.ldpc_a (ldpc_a_p),
        .\dut.block_b (block_b_p), .\dut.ngroup (ngroup_p), .\dut.kg (kg_p),
        .\dut.qldpc (qldpc_p), .\dut.ninner (ninner_p), .\dut.nouter (nouter_p),
        .\dut.n1 (n1_p), .\dut.rem (rem_p), .\dut.eta_n1 (eta_n1_p), .\dut.nr1 (nr1_p),
        .\dut.nr2 (nr2_p), .\dut.mn1 (mn1_p), .\dut.mnr2 (mnr2_p), .\dut.c_idx (c_idx_p),
        .\dut.col1 (col1_p), .\dut.col2 (col2_p), .\dut.row1 (row1_p), .\dut.row2 (row2_p)
    );

    reg past_valid = 1'b0;
    always @(posedge clk) past_valid <= 1'b1;
    always @(*) if (!past_valid) assume (rst);

    reg       prev_rst, prev_short;
    reg [3:0] prev_rate, prev_mod;
    reg       prev_s_valid, prev_s_ready, prev_s_last;
    reg [0:0] prev_s_data;
    reg       prev_m_valid, prev_m_ready, prev_m_last;
    reg [0:0] prev_m_data;
    reg       prev_cfg_invalid;
    always @(posedge clk) begin
        prev_rst         <= rst;
        prev_rate        <= cfg_code_rate;
        prev_mod         <= cfg_modulation;
        prev_short       <= cfg_short;
        prev_s_valid     <= s_axis_tvalid;
        prev_s_ready     <= s_axis_tready;
        prev_s_last      <= s_axis_tlast;
        prev_s_data      <= s_axis_tdata;
        prev_m_valid     <= m_axis_tvalid;
        prev_m_ready     <= m_axis_tready;
        prev_m_last      <= m_axis_tlast;
        prev_m_data      <= m_axis_tdata;
        prev_cfg_invalid <= cfg_invalid;
    end

    always @(*) begin
        if (past_valid && !rst && !prev_rst) begin
            assume (cfg_code_rate == prev_rate && cfg_modulation == prev_mod &&
                    cfg_short == prev_short);
            if (prev_s_valid && !prev_s_ready) begin
                assume (s_axis_tvalid && s_axis_tdata == prev_s_data &&
                        s_axis_tlast == prev_s_last);
            end
        end
        if (state_p == ST_OUT_Q || state_p == ST_OUT_RD || state_p == ST_OUT_HOLD) begin
            assume (gp_p < ngroup_p);
        end
    end

    wire in_fire  = s_axis_tvalid && s_axis_tready;
    wire out_fire = m_axis_tvalid && m_axis_tready;
    wire dead     = state_p == ST_DEAD;
    wire cfg_done = state_p == ST_IN || state_p == ST_OUT_G || state_p == ST_OUT_Q ||
                    state_p == ST_OUT_RD || state_p == ST_OUT_HOLD;
    wire out_st   = state_p == ST_OUT_G || state_p == ST_OUT_Q || state_p == ST_OUT_RD ||
                    state_p == ST_OUT_HOLD;

    //--------------------------------------------------------------------
    // The lib's arithmetic (17-bit: every value is below 2 * 64800)
    //--------------------------------------------------------------------
    wire [16:0] e17   = {13'd0, eta_p};
    wire [16:0] ng17  = {9'd0, ngroup_p};
    wire [16:0] n_17  = {1'b0, ninner_p};
    wire [16:0] no17  = {1'b0, nouter_p};
    wire [16:0] q17   = {9'd0, qldpc_p};
    wire [16:0] k17   = {1'b0, k_p};
    // Divisions are stated as certificates: x == a d + r with r < d pins
    // a = x / d and r = x % d, so the checks need only narrow multiplies
    // (17-bit dividers with symbolic divisors kept k-induction from
    // closing). The witnesses are the DUT's own column / row / counter
    // values; a wrong witness fails its certificate.
    wire [7:0]  n1_8    = ngroup_p / {4'd0, eta_p};
    wire [7:0]  rem_8   = ngroup_p % {4'd0, eta_p};
    wire [8:0]  per_col = 9'd360 / {5'd0, eta_p};          // 360 / eta, exact
    wire [16:0] n1_g    = {9'd0, n1_8};
    wire [16:0] nr1_g   = n1_g * 17'd360;
    // N / eta = Ngroup (360 / eta): 360 is a multiple of every eta.
    wire [16:0] nr2_g   = ng17 * {8'd0, per_col} - nr1_g;

    // Codeword bit k -> group g, position w (parity interleaver past
    // Nouter). The ghost numbers the bits as A/322 6.2 does, by counting:
    // w fastest, wrapping at 360 into g, so k = 360 g + w; past Nouter,
    // the parity bit p = k - Nouter = Qldpc s + t of the interleaver's
    // input is group Kldpc/360 + t, position s, with t fastest, wrapping
    // at Qldpc into s. The products 360 g and Qldpc s are accumulated
    // (gh_base, gh_sq), so an induction step needs at most the 9 x 8-bit
    // identity (s + 1) Qldpc = s Qldpc + Qldpc: stated as k = 360 g + w and
    // p = Qldpc s + t, neither PDR nor k-induction closed in 30 minutes.
    wire        par  = !ldpc_a_p && k17 >= no17;
    wire [16:0] p17  = k17 - no17;
    reg  [7:0]  gh_g = 8'd0, gh_t = 8'd0;
    reg  [8:0]  gh_w = 9'd0, gh_s = 9'd0;
    reg  [16:0] gh_base = 17'd0, gh_sq = 17'd0;
    wire        gw_ok = par ? ({9'd0, gh_t} < q17 && p17 == gh_sq + {9'd0, gh_t} &&
                               gh_s < 9'd360 && gh_sq == {8'd0, gh_s} * q17 &&
                               g_p == kg_p + gh_t && w_p == gh_s &&
                               t_p == gh_t && s_p == gh_s)
                            : (gh_w < 9'd360 && gh_base == {9'd0, gh_g} * 17'd360 &&
                               k17 == gh_base + {8'd0, gh_w} &&
                               g_p == gh_g && w_p == gh_w && t_p == 8'd0 && s_p == 9'd0 &&
                               gh_t == 8'd0 && gh_s == 9'd0 && gh_sq == 17'd0);
    wire        gh_zero = gh_g == 8'd0 && gh_w == 9'd0 && gh_t == 8'd0 && gh_s == 9'd0 &&
                          gh_base == 17'd0 && gh_sq == 17'd0;

    // The lib's q(v), v = 360 G(g) + w
    wire [16:0] v17  = {9'd0, gp_p} * 17'd360 + {8'd0, w_p};
    wire [16:0] e360 = e17 * 17'd360;
    wire [16:0] c1   = {13'd0, col1_p};
    wire [16:0] c2   = {13'd0, col2_p};
    wire [16:0] r1   = {1'b0, row1_p};
    wire [16:0] v2   = v17 - e17 * nr1_g;
    wire [16:0] r2   = {1'b0, row2_p} - nr1_g;
    wire [7:0]  qd_8 = gp_p / {4'd0, eta_p};               // v / (360 eta), w < 360
    wire [16:0] qd   = {9'd0, qd_8};
    wire [16:0] ww   = v17 - qd * e360;                     // v % (360 eta)
    wire [16:0] jbw  = {9'd0, gp_p} - qd * e17;             // ww / 360
    reg  [16:0] q_lib;
    reg         q_ok;
    always @(*) begin
        if (!block_b_p) begin
            if (v17 < e17 * nr1_g) begin   // (v % Nr1) eta + v / Nr1
                q_ok  = v17 == c1 * nr1_g + r1 && r1 < nr1_g;
                q_lib = r1 * e17 + c1;
            end else begin                 // (Nr1 + v2 % Nr2) eta + v2 / Nr2
                q_ok  = v2 == c2 * nr2_g + r2 && r2 < nr2_g;
                q_lib = (nr1_g + r2) * e17 + c2;
            end
        end else begin
            if (v17 < n1_g * e360) begin   // (v / 360eta) 360eta + (ww % 360) eta + ww / 360
                q_ok  = ww < e360 && ww == jbw * 17'd360 + {8'd0, w_p} && w_p < 9'd360;
                q_lib = qd * e360 + {8'd0, w_p} * e17 + jbw;
            end else begin
                q_ok  = 1'b1;
                q_lib = v17;
            end
        end
    end

    //--------------------------------------------------------------------
    // Ghost framing
    //--------------------------------------------------------------------
    reg [16:0] g_cnt = 17'd0;   // beats of the block being taken
    reg [16:0] g_out = 17'd0;   // beats emitted of the block going out
    reg        g_err = 1'b0;
    always @(posedge clk) begin
        if (rst) begin
            g_cnt <= 17'd0;
            g_out <= 17'd0;
            g_err <= 1'b0;
            gh_g  <= 8'd0;
            gh_w  <= 9'd0;
            gh_t  <= 8'd0;
            gh_s  <= 9'd0;
            gh_base <= 17'd0;
            gh_sq   <= 17'd0;
        end else begin
            if (in_fire && !dead) begin
                if (s_axis_tlast) begin
                    g_cnt <= 17'd0;
                    if (g_cnt + 17'd1 != n_17) g_err <= 1'b1;
                end else if (g_cnt != n_17) begin
                    g_cnt <= g_cnt + 17'd1;
                end
            end
            if (out_fire) g_out <= (m_axis_tlast ? 17'd0 : g_out + 17'd1);
            if (out_fire && m_axis_tlast) begin
                gh_g    <= 8'd0;
                gh_w    <= 9'd0;
                gh_t    <= 8'd0;
                gh_s    <= 9'd0;
                gh_base <= 17'd0;
                gh_sq   <= 17'd0;
            end else if (out_fire) begin
                if (!ldpc_a_p && g_out + 17'd1 >= no17) begin
                    if (g_out + 17'd1 == no17) begin
                        gh_t  <= 8'd0;
                        gh_s  <= 9'd0;
                        gh_sq <= 17'd0;
                    end else if ({9'd0, gh_t} + 17'd1 == q17) begin
                        gh_t  <= 8'd0;
                        gh_s  <= gh_s + 9'd1;
                        gh_sq <= gh_sq + q17;
                    end else begin
                        gh_t <= gh_t + 8'd1;
                    end
                end else if (gh_w == 9'd359) begin
                    gh_w    <= 9'd0;
                    gh_g    <= gh_g + 8'd1;
                    gh_base <= gh_base + 17'd360;
                end else begin
                    gh_w <= gh_w + 9'd1;
                end
            end
        end
    end

    // The input and output framing invariants (see IO_CHECK)
    wire in_inv = (state_p == ST_IN ?
                   g_cnt <= n_17 && over_p == (g_cnt == n_17) &&
                   {1'b0, wr_p} == (over_p ? n_17 - 17'd1 : g_cnt) &&
                   !m_axis_tvalid && g_out == 17'd0 :
                   g_cnt == 17'd0 && wr_p == 16'd0 && !over_p) &&
                  block_length_error == g_err;
    wire rd_st   = state_p == ST_OUT_RD || state_p == ST_OUT_HOLD;
    wire out_inv = (out_st ?
                    k17 < n_17 && g_out == k17 && gw_ok &&
                    m_axis_tvalid == (state_p == ST_OUT_HOLD) :
                    !m_axis_tvalid && g_out == 17'd0 && gh_zero) &&
                   (!m_axis_tvalid || m_axis_tlast == (k17 == n_17 - 17'd1));
    wire q_inv   = !rd_st || (q_ok && {1'b0, rd_addr_p} == q_lib && q_lib < n_17);

    integer c;
    always @(*) begin
        if (past_valid && !rst) begin
            `CFG_CHECK(state_p <= ST_CFG_NR2);
            `CFG_CHECK(dead == cfg_invalid);
            if (dead) begin
                `CFG_CHECK(s_axis_tready && !m_axis_tvalid && !block_length_error);
            end else begin
                // A/322 structure of the latched configuration.
                `CFG_CHECK(eta_p >= 4'd2 && eta_p <= 4'd12 && !eta_p[0]);
                `CFG_CHECK(ngroup_p == 8'd180 || (ngroup_p == 8'd45 && eta_p <= 4'd8));
                `CFG_CHECK(n_17 == ng17 * 17'd360 && no17 == {9'd0, kg_p} * 17'd360);
                `CFG_CHECK(kg_p < ngroup_p && qldpc_p == ngroup_p - kg_p);

                // The derived constants.
                if (state_p == ST_CFG_DIV) begin
                    `CFG_CHECK({9'd0, n1_p} * e17 + {9'd0, rem_p} == ng17);
                end else begin
                    `CFG_CHECK(n1_p == n1_8 && rem_p == rem_8);
                end
                if (state_p == ST_CFG_NR2) begin
                    `CFG_CHECK(c_idx_p <= rem_p[3:0] && rem_p < {4'd0, eta_p});
                    `CFG_CHECK({5'd0, nr2_p} == {13'd0, c_idx_p} * {8'd0, per_col});
                end
                if (state_p == ST_CFG_MULT || cfg_done) begin
                    `CFG_CHECK({5'd0, nr2_p} == nr2_g);
                end
                if (state_p == ST_CFG_NR2 || state_p == ST_CFG_MULT || cfg_done) begin
                    `CFG_CHECK({1'b0, eta_n1_p} == ngroup_p - rem_p);
                    `CFG_CHECK({2'd0, nr1_p} == nr1_g);
                end
                if (state_p == ST_CFG_MULT) `CFG_CHECK(c_idx_p >= 4'd1 && c_idx_p <= 4'd11);
                // Word 0 (c = 0) is cleared at reset and never written.
                `CFG_CHECK(mn1_p[7:0] == 8'd0 && mnr2_p[11:0] == 12'd0);
                for (c = 0; c < 12; c = c + 1) begin
                    if ((state_p == ST_CFG_MULT && c < c_idx_p) || cfg_done) begin
                        if (c < eta_p) `CFG_CHECK({9'd0, mn1_p[c*8 +: 8]} == c * n1_g);
                        `CFG_CHECK({5'd0, mnr2_p[c*12 +: 12]} == c * nr2_g);
                    end
                end
                if (!cfg_done) `CFG_CHECK(!m_axis_tvalid && !s_axis_tready);

                // Input: beat j goes to word j; past Ninner nothing is kept.
                // Output: bit k from word q(k). Each is one conjunction:
                // proved cone by cone, a part would lack the others as
                // support and not be inductive alone.
                `IO_CHECK(in_inv);
                `IO_CHECK(out_inv);
                `Q_CHECK(q_inv);
            end
        end
        if (past_valid && !rst && !prev_rst) begin
            `CFG_CHECK(cfg_invalid == prev_cfg_invalid);
            if (prev_m_valid && !prev_m_ready) begin
                `CFG_CHECK(m_axis_tvalid && m_axis_tdata == prev_m_data &&
                        m_axis_tlast == prev_m_last);
            end
        end
        if (past_valid && prev_rst) begin
            `CFG_CHECK(!m_axis_tvalid && !block_length_error);
            `CFG_CHECK(cfg_invalid == !(prev_rate < 4'd12 && prev_mod < 4'd12 &&
                                     !(prev_short && (prev_mod % 4'd6) > 4'd3)));
        end
    end

    always @(*) begin
        if (past_valid && !rst) begin
            cover (state_p == ST_IN);
            cover (block_length_error);
        end
    end

endmodule
