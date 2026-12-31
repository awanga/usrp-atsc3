// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// ldpc_decoder_formal.v — Formal harness for ldpc_decoder
//
// The APP and CN memories are cut (every read is a free value), so the
// harness proves each write is the lib's function of the reads it follows
// (lib/fec/ldpc_decoder.cc, min_sum_iteration_fxp, written out here):
//   - Load: beat j writes APP[j] = the LLR, sign-extended.
//   - Row j, pass 1: edge i reads APP[col_i] and CN[e_j + i], where e_j is
//     the sum of the earlier rows' degrees and col_i is H's column from
//     the class/entry ROMs: 360 g + ((h - xh) mod 360) for entry i, then
//     the parity columns (Type B: K + j, K + j - 1; Type A:
//     K [+ M1] + 360 c + h, and row j - 1's in part 1), with
//     j - [M1] = h Q + c. The class read is class_base [+ Q1] + c, entry
//     reads start .. end - 1, the degree (end - start) + 1 + [j > 0 and
//     not Type A part 2].
//   - Pass 2, for a pinned edge P: CN[e_j + P] gets (parity of the other
//     edges' signs) ? -s : s, s = (q m + 2) >> 2, m = min over the other
//     edges of |sat(APP - CN)| (CN = 0 in iteration 0), and APP[col_P]
//     gets sat(t_P + CN). The min is tracked as the lib does (min1 with
//     its first index, min2).
//   - Check pass: a row whose hard decisions (APP < 0) XOR to 1 ends the
//     iteration unconverged; converged only after every row passed. The
//     output is APP[k] < 0 for k < K, then the block takes the next
//     codeword; TUSER = {converged, iterations}, iterations <= max_iter,
//     equal to it unless converged.
// With plain RAMs, and every read of a row after the previous row's
// writes (the states are sequential and a column appears once per row),
// this makes the decoder the lib's. Framing as bit_deinterleaver: only a
// codeword of exactly Ninner beats is decoded, other lengths set
// block_length_error; invalid configurations discard everything. AXI hold
// rule, reset.
//
// Not proved here: the ROM contents (ldpc_decoder_gen checks them against
// the lib's H for every code) and the 16200/64800 sizes. The sim
// (test_ldpc_decoder.py) checks both bit-exactly against the lib.
//
// Assumptions, each encoding a caller contract or a ROM property that
// ldpc_decoder_gen checks:
//   - First cycle is a reset; configuration stable outside reset.
//   - AXI4-S producer rule: an offered beat is held until accepted.
//   - Code parameters: 1 <= K < Ninner, M = Ninner - K, Q1 (and for
//     Type A Q2) in 1 .. 5 (at most M, as in a real code), 1 <= M1 < M
//     for Type A.
//   - Class ranges: start <= end, at most DEG_MAX - 2 entries (the
//     shrunk row buffer); entry xh <= 359.
//
// Shrunk (ldpc_decoder_bare.v): APP_W = 8, Ninner 4 / 6, degree <= 4.
// BOUNDED ONLY, depth 36 (ABC bmc3): the ghost row state has too many
// relations to the walk for k-induction to close without a long list of
// invariants. The deepest cover, the last output bit of a decoded
// codeword, is reached at step 32 (Ninner 4), so a whole decode (load,
// every row update, the check pass, the output) is inside the bound.
// Longer runs (several iterations, 16200/64800 sizes) are the sim's.
//
// Run: hdl/formal/run_formal.sh ldpc_decoder

module ldpc_decoder_formal (
    input wire clk,
    input wire rst
);

    localparam W = 8;  // APP_W in ldpc_decoder_bare.v
    localparam DEG_MAX = 4;
    localparam [4:0] ST_META = 5'd0, ST_META2 = 5'd1, ST_LOAD = 5'd2, ST_ITER = 5'd3,
                     ST_ROW = 5'd4, ST_RANGE = 5'd5, ST_ISSUE = 5'd6, ST_PASS2 = 5'd7,
                     ST_NEXT = 5'd8, ST_ITER_END = 5'd9, ST_OUT_A = 5'd10, ST_OUT_D = 5'd11,
                     ST_OUT_HOLD = 5'd12, ST_DEAD = 5'd13;
    localparam [1:0] PH_ENT = 2'd0;
    localparam signed [W+2:0] MAXV = (1 <<< (W - 1)) - 1;

    (* anyseq *)   reg [3:0] cfg_code_rate;
    (* anyseq *)   reg       cfg_short;
    (* anyseq *)   reg [2:0] cfg_scale_q2;
    (* anyseq *)   reg [7:0] cfg_max_iter;
    (* anyseq *)   reg [7:0] s_axis_tdata;
    (* anyseq *)   reg       s_axis_tvalid;
    (* anyseq *)   reg       s_axis_tlast;
    (* anyseq *)   reg       m_axis_tready;
    (* anyconst *) reg [6:0] pin;  // the pinned edge index

    wire       cfg_invalid, block_length_error;
    wire       s_axis_tready, m_axis_tvalid, m_axis_tlast;
    wire [0:0] m_axis_tdata;
    wire [8:0] m_axis_tuser;

    wire [4:0]  state_p;
    wire [7:0]  iter_p, max_iter_p, q1_p, q2_p, c_p;
    wire [2:0]  scale_p;
    wire        syn_p, type_a_p, short_p, over_p, conv_p, part_p;
    wire        s1_valid_p, s1_ent_p, s2_valid_p, s2_last_p, p2_valid_p;
    wire [15:0] k_p, m_p, m1_p, ninner_p, cnt_p, j_p;
    wire [11:0] class_base_p, class_addr_p;
    wire [8:0]  h_p;
    wire [18:0] e_base_p, cn_waddr_p, cn_raddr_p;
    wire [1:0]  phase_p;
    wire [13:0] pp_p;
    wire [6:0]  iss_idx_p, s1_idx_p, s2_idx_p, deg_p, p2_wr_idx_p;
    wire [79:0] meta_rd_p;
    wire [27:0] class_rd_p;
    wire [24:0] entry_rd_p;
    wire [W-1:0] app_rd_p, cn_rd_p, app_wdata_p, cn_wdata_p;
    wire        app_we_p, cn_we_p;
    wire [15:0] app_waddr_p, app_raddr_p;

    ldpc_decoder_bare dut_top (
        .clk(clk), .rst(rst),
        .cfg_code_rate(cfg_code_rate), .cfg_short(cfg_short),
        .cfg_scale_q2(cfg_scale_q2), .cfg_max_iter(cfg_max_iter),
        .cfg_invalid(cfg_invalid), .block_length_error(block_length_error),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .s_axis_tlast(s_axis_tlast),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready), .m_axis_tlast(m_axis_tlast),
        .m_axis_tuser(m_axis_tuser),
        .\dut.state (state_p), .\dut.iter (iter_p), .\dut.syn (syn_p),
        .\dut.scale (scale_p), .\dut.max_iter (max_iter_p), .\dut.k_info (k_p),
        .\dut.m_rows (m_p), .\dut.m1_rows (m1_p), .\dut.q1 (q1_p), .\dut.q2 (q2_p),
        .\dut.type_a (type_a_p), .\dut.class_base (class_base_p), .\dut.short_cw (short_p),
        .\dut.ninner (ninner_p), .\dut.cnt (cnt_p), .\dut.over (over_p),
        .\dut.converged (conv_p), .\dut.j (j_p), .\dut.part (part_p), .\dut.c (c_p),
        .\dut.h (h_p), .\dut.e_base (e_base_p), .\dut.phase (phase_p), .\dut.p (pp_p),
        .\dut.iss_idx (iss_idx_p), .\dut.s1_valid (s1_valid_p), .\dut.s1_idx (s1_idx_p),
        .\dut.s1_ent (s1_ent_p), .\dut.s2_valid (s2_valid_p), .\dut.s2_idx (s2_idx_p),
        .\dut.s2_last (s2_last_p), .\dut.deg (deg_p), .\dut.p2_valid (p2_valid_p),
        .\dut.p2_wr_idx (p2_wr_idx_p), .\dut.meta_rd (meta_rd_p),
        .\dut.class_rd (class_rd_p), .\dut.entry_rd (entry_rd_p), .\dut.app_rd (app_rd_p),
        .\dut.cn_rd (cn_rd_p), .\dut.app_we (app_we_p), .\dut.app_waddr (app_waddr_p),
        .\dut.app_wdata (app_wdata_p), .\dut.app_raddr (app_raddr_p), .\dut.cn_we (cn_we_p),
        .\dut.cn_waddr (cn_waddr_p), .\dut.cn_wdata (cn_wdata_p),
        .\dut.cn_raddr (cn_raddr_p), .\dut.class_addr (class_addr_p)
    );

    reg past_valid = 1'b0;
    always @(posedge clk) past_valid <= 1'b1;
    always @(*) if (!past_valid) assume (rst);

    reg       prev_rst, prev_short;
    reg [3:0] prev_rate;
    reg [2:0] prev_scale;
    reg [7:0] prev_max;
    reg       prev_s_valid, prev_s_ready, prev_s_last;
    reg [7:0] prev_s_data;
    reg       prev_m_valid, prev_m_ready, prev_m_last;
    reg [0:0] prev_m_data;
    reg [8:0] prev_m_user;
    reg       prev_cfg_invalid;
    always @(posedge clk) begin
        prev_rst         <= rst;
        prev_rate        <= cfg_code_rate;
        prev_short       <= cfg_short;
        prev_scale       <= cfg_scale_q2;
        prev_max         <= cfg_max_iter;
        prev_s_valid     <= s_axis_tvalid;
        prev_s_ready     <= s_axis_tready;
        prev_s_last      <= s_axis_tlast;
        prev_s_data      <= s_axis_tdata;
        prev_m_valid     <= m_axis_tvalid;
        prev_m_ready     <= m_axis_tready;
        prev_m_last      <= m_axis_tlast;
        prev_m_data      <= m_axis_tdata;
        prev_m_user      <= m_axis_tuser;
        prev_cfg_invalid <= cfg_invalid;
    end

    wire [15:0] n_spec = short_p ? 16'd4 : 16'd6;
    wire [13:0] c_start = class_rd_p[27:14];
    wire [13:0] c_end   = class_rd_p[13:0];
    wire [8:0]  xh      = entry_rd_p[8:0];

    always @(*) begin
        assume (pin < DEG_MAX);
        if (past_valid && !rst && !prev_rst) begin
            assume (cfg_code_rate == prev_rate && cfg_short == prev_short &&
                    cfg_scale_q2 == prev_scale && cfg_max_iter == prev_max);
            if (prev_s_valid && !prev_s_ready) begin
                assume (s_axis_tvalid && s_axis_tdata == prev_s_data &&
                        s_axis_tlast == prev_s_last);
            end
        end
        if (state_p == ST_META2) begin
            assume (meta_rd_p[15:0] >= 16'd1 && meta_rd_p[15:0] < n_spec);
            assume (meta_rd_p[31:16] == n_spec - meta_rd_p[15:0]);
            assume (meta_rd_p[55:48] != 8'd0 && meta_rd_p[55:48] <= 8'd5);
            if (meta_rd_p[76]) begin
                assume (meta_rd_p[63:56] != 8'd0 && meta_rd_p[63:56] <= 8'd5);
                assume (meta_rd_p[47:32] >= 16'd1 && meta_rd_p[47:32] < meta_rd_p[31:16]);
            end
        end
        if (state_p == ST_RANGE || state_p == ST_ISSUE || state_p == ST_PASS2) begin
            assume (c_start <= c_end && c_end - c_start <= DEG_MAX - 2);
        end
        if (state_p == ST_ISSUE && s1_valid_p && s1_ent_p) assume (xh <= 9'd359);
    end

    wire in_fire  = s_axis_tvalid && s_axis_tready;
    wire out_fire = m_axis_tvalid && m_axis_tready;
    wire dead     = state_p == ST_DEAD;
    wire cfg_done = state_p != ST_META && state_p != ST_META2 && !dead;
    wire in_row   = state_p == ST_ROW || state_p == ST_RANGE || state_p == ST_ISSUE ||
                    state_p == ST_PASS2 || state_p == ST_NEXT;

    //--------------------------------------------------------------------
    // The lib's arithmetic
    //--------------------------------------------------------------------
    function signed [W+2:0] sat;
        input signed [W+2:0] x;
        sat = (x > MAXV) ? MAXV : (x < -MAXV) ? -MAXV : x;
    endfunction

    wire signed [W+2:0] app_x = {{3{app_rd_p[W-1]}}, app_rd_p};
    wire signed [W+2:0] cn_x  = (iter_p == 8'd0) ? 0 : {{3{cn_rd_p[W-1]}}, cn_rd_p};
    wire signed [W+2:0] t_now = app_x - cn_x;
    wire signed [W+2:0] v_now = sat(t_now);
    wire [W+2:0]        mag_now = v_now[W+2] ? -v_now : v_now;

    // Row structure
    wire [15:0] jj      = j_p - (part_p ? m1_p : 16'd0);
    wire [7:0]  qp      = part_p ? q2_p : q1_p;
    wire        dd      = j_p != 16'd0 && (!type_a_p || !part_p);
    wire [13:0] nent    = c_end - c_start;
    wire [6:0]  deg_spec = nent[6:0] + 7'd1 + {6'd0, dd};
    wire [15:0] par_spec = !type_a_p ? k_p + j_p :
                           k_p + (part_p ? m1_p : 16'd0) + 16'd360 * {8'd0, c_p} + {7'd0, h_p};
    wire [15:0] prev_par = !type_a_p ? k_p + j_p - 16'd1 :
                           (c_p != 8'd0) ? k_p + 16'd360 * ({8'd0, c_p} - 16'd1) + {7'd0, h_p}
                                         : k_p + 16'd360 * ({8'd0, q1_p} - 16'd1) +
                                           {7'd0, h_p} - 16'd1;
    // (h - xh) mod 360 for h < 6 (asserted below), xh <= 359: one wrap at most.
    wire [9:0]  hx_wrap = {1'b0, h_p} + 10'd360 - {1'b0, xh};
    wire [15:0] ent_col = entry_rd_p[24:9] +
                          {6'd0, (hx_wrap >= 10'd360) ? hx_wrap - 10'd360 : hx_wrap};

    //--------------------------------------------------------------------
    // Ghost state
    //--------------------------------------------------------------------
    reg [15:0] g_cnt = 16'd0;          // load beats taken
    reg        g_err = 1'b0;
    reg [18:0] g_ebase = 19'd0;        // first edge of the current row
    reg [6:0]  g_n = 7'd0;             // pass-1 edges of the row seen
    reg [W+2:0] g_m1 = 0, g_m2 = 0;    // |v| min1, min2
    reg [6:0]  g_m1i = 7'd0;
    reg        g_neg = 1'b0;           // XOR of the signs seen
    reg [15:0] g_col = 16'd0;          // pinned edge: APP column read
    reg signed [W+2:0] g_t = 0;        //              t
    reg [6:0]  g_w = 7'd0;             // pass-2 writes done
    reg        g_ok = 1'b0;            // check pass: every row so far passed
    reg        g_fail_now = 1'b0;      // check pass: the row just ended failed
    reg        g_row_end = 1'b0;
    reg [7:0]  g_iter = 8'd0;          // iterations finished
    reg [15:0] g_out = 16'd0;          // output beats of the codeword
    reg        g_bit = 1'b0;

    // Pass 2 for the pinned edge
    wire [W+2:0]        m_pin  = (pin == g_m1i) ? g_m2 : g_m1;
    wire [W+4:0]        s_pin  = ({2'd0, m_pin} * {{(W+2){1'b0}}, scale_p} + 2) >> 2;
    wire                neg_pin = g_neg ^ g_t[W+2];
    wire signed [W+2:0] cn_pin = neg_pin ? -s_pin[W+2:0] : s_pin[W+2:0];
    wire signed [W+2:0] app_pin = sat(g_t + cn_pin);

    always @(posedge clk) begin
        g_row_end  <= 1'b0;
        g_fail_now <= 1'b0;
        if (rst) begin
            g_cnt  <= 16'd0;
            g_err  <= 1'b0;
            g_iter <= 8'd0;
            g_out  <= 16'd0;
        end else begin
            if (in_fire && !dead) begin
                if (s_axis_tlast) begin
                    g_cnt <= 16'd0;
                    if (g_cnt + 16'd1 != ninner_p) g_err <= 1'b1;
                end else if (g_cnt != ninner_p) begin
                    g_cnt <= g_cnt + 16'd1;
                end
            end
            if (state_p == ST_LOAD) g_iter <= 8'd0;
            if (state_p == ST_ITER && !syn_p) g_ebase <= 19'd0;
            if (state_p == ST_ITER && syn_p) begin
                g_ebase <= 19'd0;
                g_ok    <= 1'b1;
            end
            if (state_p == ST_RANGE) begin
                g_n   <= 7'd0;
                g_m1  <= MAXV;
                g_m2  <= MAXV;
                g_m1i <= 7'd0;
                g_neg <= 1'b0;
            end
            if (state_p == ST_ISSUE && s1_valid_p && s1_idx_p == pin) g_col <= app_raddr_p;
            if (state_p == ST_ISSUE && s2_valid_p) begin
                g_n   <= g_n + 7'd1;
                g_neg <= g_neg ^ (syn_p ? app_rd_p[W-1] : t_now[W+2]);
                if (mag_now < g_m1) begin
                    g_m2  <= g_m1;
                    g_m1  <= mag_now;
                    g_m1i <= s2_idx_p;
                end else if (mag_now < g_m2) begin
                    g_m2 <= mag_now;
                end
                if (s2_idx_p == pin) g_t <= t_now;
                if (s2_last_p && syn_p) begin
                    g_row_end  <= 1'b1;
                    g_fail_now <= g_neg ^ app_rd_p[W-1];
                    if (g_neg ^ app_rd_p[W-1]) g_ok <= 1'b0;
                end
                if (s2_last_p) g_w <= 7'd0;
            end
            if (state_p == ST_PASS2 && cn_we_p) g_w <= g_w + 7'd1;
            if (state_p == ST_NEXT) g_ebase <= g_ebase + {12'd0, g_n};
            if (state_p == ST_ITER_END) g_iter <= g_iter + 8'd1;
            if (state_p == ST_OUT_D) g_bit <= app_rd_p[W-1];
            if (out_fire) g_out <= m_axis_tlast ? 16'd0 : g_out + 16'd1;
        end
    end

    //--------------------------------------------------------------------
    // Properties
    //--------------------------------------------------------------------
    always @(*) begin
        if (past_valid && !rst) begin
            assert (state_p <= ST_DEAD);
            assert (dead == cfg_invalid);
            if (dead) assert (s_axis_tready && !m_axis_tvalid && !block_length_error);
            if (cfg_done && state_p != ST_LOAD) assert (ninner_p == n_spec);
            if (state_p == ST_META || state_p == ST_META2) assert (!m_axis_tvalid && !s_axis_tready);
            assert (block_length_error == g_err);
            assert (s_axis_tready == (state_p == ST_LOAD || dead));
            assert (m_axis_tvalid == (state_p == ST_OUT_HOLD));

            // Load
            if (state_p == ST_LOAD) begin
                assert (over_p == (g_cnt == ninner_p) && (over_p || cnt_p == g_cnt));
                if (s_axis_tvalid && !over_p) begin
                    assert (app_we_p && app_waddr_p == g_cnt);
                    assert (app_wdata_p == s_axis_tdata);
                end
            end else begin
                assert (g_cnt == 16'd0);
            end
            if (app_we_p) assert (state_p == ST_LOAD || state_p == ST_PASS2);
            if (cn_we_p) assert (state_p == ST_PASS2 && !syn_p);

            // Row walk
            if (in_row) begin
                assert (j_p < m_p && part_p == (type_a_p && j_p >= m1_p));
                // j' = h Q + c, on narrow operands: j' < M <= 5, so h < 6.
                assert (h_p < 9'd6 && c_p < qp);
                assert ({10'd0, {3'd0, h_p[2:0]} * {3'd0, qp[2:0]}} + {13'd0, c_p[2:0]} == jj);
                assert (e_base_p == g_ebase);
            end
            if (state_p == ST_ROW) begin
                assert (class_addr_p == class_base_p + (part_p ? {4'd0, q1_p} : 12'd0) +
                        {4'd0, c_p});
            end
            if (state_p == ST_ISSUE) begin
                if (phase_p == PH_ENT) assert (pp_p == c_start + {7'd0, iss_idx_p});
                if (s1_valid_p) begin
                    assert (s1_idx_p < deg_spec);
                    assert (s1_ent_p == ({7'd0, s1_idx_p} < nent));
                    assert (cn_raddr_p == g_ebase + {12'd0, s1_idx_p});
                    if (s1_ent_p)                         assert (app_raddr_p == ent_col);
                    else if ({7'd0, s1_idx_p} == nent)    assert (app_raddr_p == par_spec);
                    else                                  assert (app_raddr_p == prev_par);
                end
                if (s2_valid_p) begin
                    assert (s2_idx_p == g_n);
                    assert (s2_last_p == (s2_idx_p + 7'd1 == deg_spec));
                end
            end

            // Pass 2
            if (state_p == ST_PASS2) begin
                assert (!syn_p && deg_p == deg_spec && g_n == deg_spec && g_w <= deg_p);
                assert (cn_we_p == p2_valid_p && app_we_p == p2_valid_p);
                if (p2_valid_p) begin
                    assert (p2_wr_idx_p == g_w && g_w < deg_p);
                    assert (cn_waddr_p == g_ebase + {12'd0, p2_wr_idx_p});
                    if (p2_wr_idx_p == pin) begin
                        assert (app_waddr_p == g_col);
                        assert ($signed(cn_wdata_p) == cn_pin);
                        assert ($signed(app_wdata_p) == app_pin);
                    end
                end
            end
            if (state_p == ST_NEXT && !syn_p) assert (g_w == deg_p);

            // Check pass and iterations
            if (g_row_end) begin
                assert (state_p == (g_fail_now ? ST_ITER_END : ST_NEXT));
            end
            if (state_p == ST_ITER_END) begin
                assert (syn_p && conv_p == g_ok);
                if (conv_p) assert (j_p == m_p);
            end
            if (cfg_done && state_p != ST_LOAD) assert (iter_p == g_iter);
            if (state_p == ST_ITER || in_row || state_p == ST_ITER_END) begin
                assert (g_iter < max_iter_p);
            end

            // Output: bit k = APP[k] < 0, k < K
            if (state_p == ST_OUT_A || state_p == ST_OUT_D || state_p == ST_OUT_HOLD) begin
                assert (cnt_p == g_out && g_out < k_p);
                assert (m_axis_tuser[7:0] == g_iter && g_iter <= max_iter_p);
                assert (m_axis_tuser[8] || g_iter == max_iter_p);
                assert (g_iter != 8'd0);
            end
            if (state_p == ST_OUT_A) assert (app_raddr_p == g_out);
            if (m_axis_tvalid) begin
                assert (m_axis_tdata == g_bit);
                assert (m_axis_tlast == (g_out == k_p - 16'd1));
            end
            if (state_p != ST_OUT_A && state_p != ST_OUT_D && state_p != ST_OUT_HOLD) begin
                assert (g_out == 16'd0);
            end
        end
        if (past_valid && !rst && !prev_rst) begin
            assert (cfg_invalid == prev_cfg_invalid);
            if (prev_m_valid && !prev_m_ready) begin
                assert (m_axis_tvalid && m_axis_tdata == prev_m_data &&
                        m_axis_tlast == prev_m_last && m_axis_tuser == prev_m_user);
            end
        end
        if (past_valid && prev_rst) begin
            assert (!m_axis_tvalid && !block_length_error);
            assert (cfg_invalid == !(prev_rate < 4'd12 && prev_scale >= 3'd1 &&
                                     prev_scale <= 3'd4 && prev_max != 8'd0));
        end
    end

    always @(*) begin
        if (past_valid && !rst) begin
            cover (state_p == ST_PASS2 && p2_valid_p && p2_wr_idx_p == pin && pin == 7'd2);
            cover (g_row_end && g_fail_now);
            cover (state_p == ST_ITER_END && conv_p);
            cover (m_axis_tvalid && m_axis_tlast && m_axis_tuser[8]);
            cover (m_axis_tvalid && m_axis_tlast && !m_axis_tuser[8]);
            cover (block_length_error);
            cover (state_p == ST_PASS2 && p2_valid_p && p2_wr_idx_p == pin &&
                   $signed(app_wdata_p) == MAXV);
        end
    end

endmodule
