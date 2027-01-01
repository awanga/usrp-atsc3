// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// bch_decoder_formal.v — Formal harness for bch_decoder
//
// Main property (data integrity vs a ghost codeword): a codeword of
// exactly Nouter beats is decoded, one of any other length is discarded
// whole and sets block_length_error; the decoded codeword comes out as
// exactly Kpayload beats, TLAST on the last only, TUSER's pass-through
// field equal to s_axis_tuser on the codeword's TLAST beat. The ghost
// pins one payload index (any constant) and records the input bit there:
// the output bit at that index is it, flipped exactly when the decode
// succeeded and the Chien search reported a root there as one of its
// first t. The status is bch_ok = decode enabled and (every syndrome zero,
// or L <= t and exactly L roots), errors = L when bch_ok and some
// syndrome was nonzero, else 0. Supplementary: the stored root count
// never exceeds t; the Chien search visits every position once, in
// order; AXI hold rule on the output; tready only while loading; reset
// values; an invalid rate accepts everything and emits nothing.
//
// Cut (bch_decoder.sby): the registers of field values the control reads
// (syndromes, discrepancy, locator) are free each cycle, so the three
// decisions made from them (syn_zero at the check, delta_nz per
// Berlekamp-Massey step, chien_root per position; read here through
// exposed ports) are free and the GF(2^m) datapath is out of every cone:
// the properties hold for any syndromes, discrepancies and roots. That
// those decisions are right is cocotb's job (bit-exact against the lib on
// 0..13 and 40 errors, both fields): no tractable formal oracle.
//
// Shrunk: t = 2; rates 0 and 1 (plus the invalid 12..15) with Nouter =
// (rate + 2) 2 or 3 (4, 6 or 9), Kpayload = Nouter - 1 or 2; 2-bit TUSER;
// a 9-bit codeword buffer mapped to registers so the ghost's bit can be
// followed through it. The control logic is generic in Nouter; the sim
// runs every A/322 length.
//
// Assumptions, each encoding a caller contract (or the shrink):
//   - The first cycle is a reset; configuration is latched at reset.
//   - Shrink: the rate at reset is 0, 1 or 12..15.
//   No input handshake assumption: the block samples s_axis only on an
//   accepted beat, so any producer is covered.
//
// Proved unbounded, per assertion cone (prove_pdr.sh). Covered (sby
// cover): a two-error decode's last payload bit out with the pinned bit
// flipped, a wrong-length codeword.
//
// Run: hdl/formal/run_formal.sh bch_decoder

module bch_decoder_formal (
    input wire clk,
    input wire rst
);

    localparam [3:0] ST_LOAD = 4'd0, ST_CHECK = 4'd2, ST_CHIEN = 4'd8, ST_DECIDE = 4'd9;
    localparam [2:0] T = 3'd2;

    (* anyseq *) reg [3:0] cfg_code_rate;
    (* anyseq *) reg       cfg_short;
    (* anyseq *) reg [0:0] s_axis_tdata;
    (* anyseq *) reg       s_axis_tvalid;
    (* anyseq *) reg       s_axis_tlast;
    (* anyseq *) reg [1:0] s_axis_tuser;
    (* anyseq *) reg       m_axis_tready;
    (* anyconst *) reg [3:0] g_pin;

    wire       cfg_invalid, block_length_error, s_axis_tready;
    wire [0:0] m_axis_tdata;
    wire       m_axis_tvalid, m_axis_tlast;
    wire [6:0] m_axis_tuser;
    wire [3:0] state_p;
    wire [3:0] cnt_p;
    wire [5:0] ell_p;
    wire [4:0] nroots_p;
    wire       syn_zero_c, delta_nz_c, chien_root_c;  // cut: free each cycle

    bch_decoder_bare dut_top (
        .clk(clk), .rst(rst),
        .cfg_code_rate(cfg_code_rate), .cfg_short(cfg_short),
        .cfg_invalid(cfg_invalid), .block_length_error(block_length_error),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .s_axis_tlast(s_axis_tlast),
        .s_axis_tuser(s_axis_tuser),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready), .m_axis_tlast(m_axis_tlast),
        .m_axis_tuser(m_axis_tuser),
        .\dut.syn_zero (syn_zero_c), .\dut.delta_nz (delta_nz_c),
        .\dut.chien_root (chien_root_c),
        .\dut.state (state_p), .\dut.cnt (cnt_p), .\dut.ell (ell_p),
        .\dut.nroots (nroots_p)
    );

    reg past_valid = 1'b0;
    always @(posedge clk) past_valid <= 1'b1;
    always @(*) if (!past_valid) assume (rst);
    always @(*) if (rst) assume (cfg_code_rate <= 4'd1 || cfg_code_rate >= 4'd12);

    wire in_fire  = s_axis_tvalid && s_axis_tready;
    wire out_fire = m_axis_tvalid && m_axis_tready;

    //--------------------------------------------------------------------
    // Ghost codeword
    //--------------------------------------------------------------------
    reg       g_valid = 1'b0;      // rate 0..11 at the last reset
    reg [5:0] g_n = 6'd0, g_k = 6'd0;
    reg [6:0] g_in = 7'd0;         // beats of the codeword so far, saturating
    reg       g_bit = 1'b0;        // input bit at g_pin
    reg       g_busy = 1'b0;       // a codeword accepted, payload not all out
    reg [1:0] g_user = 2'd0;
    reg [5:0] g_out = 6'd0;        // payload beats out
    reg       g_zero = 1'b0;       // syn_zero at the check
    reg [2:0] g_roots = 3'd0;      // roots reported, saturating at t + 1
    reg       g_flip = 1'b0;       // one of the first t roots was at g_pin
    reg [5:0] g_pos = 6'd0;        // Chien search positions visited
    reg       g_len_err = 1'b0;

    wire [5:0] n_cfg = ({2'd0, cfg_code_rate} + 6'd2) * (cfg_short ? 6'd2 : 6'd3);

    always @(posedge clk) begin
        if (rst) begin
            g_valid   <= cfg_code_rate < 4'd12;
            g_n       <= n_cfg;
            g_k       <= n_cfg - (cfg_short ? 6'd1 : 6'd2);
            g_in      <= 7'd0;
            g_busy    <= 1'b0;
            g_len_err <= 1'b0;
        end else begin
            if (in_fire && g_valid) begin
                if (g_in == {3'd0, g_pin}) g_bit <= s_axis_tdata[0];
                if (s_axis_tlast) begin
                    g_in <= 7'd0;
                    if (g_in + 7'd1 == {1'b0, g_n}) begin
                        g_busy  <= 1'b1;
                        g_user  <= s_axis_tuser;
                        g_out   <= 6'd0;
                    end else begin
                        g_len_err <= 1'b1;
                    end
                end else if (g_in != 7'd127) begin
                    g_in <= g_in + 7'd1;
                end
            end
            if (state_p == ST_CHECK) begin
                g_zero  <= syn_zero_c;
                g_roots <= 3'd0;
                g_flip  <= 1'b0;
                g_pos   <= 6'd0;
            end
            if (state_p == ST_CHIEN) g_pos <= g_pos + 6'd1;
            if (state_p == ST_CHIEN && chien_root_c) begin
                if (g_roots != T + 3'd1) g_roots <= g_roots + 3'd1;
                if (cnt_p == g_pin && g_roots < T) g_flip <= 1'b1;
            end
            if (out_fire) begin
                g_out <= g_out + 6'd1;
                if (g_out + 6'd1 == g_k) g_busy <= 1'b0;
            end
        end
    end

    wire       ok   = m_axis_tuser[4];
    wire [3:0] nerr = m_axis_tuser[3:0];
    wire       g_ok = g_user[1] && (g_zero || (ell_p <= {3'd0, T} && {3'd0, g_roots} == ell_p));

    reg       prev_rst = 1'b1, prev_valid = 1'b0, prev_ready = 1'b0;
    reg [0:0] prev_data = 1'b0;
    reg       prev_last = 1'b0;
    reg [6:0] prev_user = 7'd0;
    always @(posedge clk) begin
        prev_rst   <= rst;
        prev_valid <= m_axis_tvalid;
        prev_ready <= m_axis_tready;
        prev_data  <= m_axis_tdata;
        prev_last  <= m_axis_tlast;
        prev_user  <= m_axis_tuser;
    end

    always @(*) begin
        if (past_valid && !rst) begin
            assert (cfg_invalid == !g_valid);
            assert (block_length_error == g_len_err);
            assert (nroots_p <= {2'd0, T});
            // The Chien search visits positions 0 .. Nouter - 1 in order.
            if (state_p == ST_CHIEN) assert ({2'd0, cnt_p} == g_pos && g_pos < g_n);
            if (state_p == ST_DECIDE) assert (g_pos == g_n);
            if (!g_valid) begin
                assert (s_axis_tready && !m_axis_tvalid);
            end else begin
                assert (s_axis_tready == !g_busy);
                assert (g_busy == (state_p != ST_LOAD));
            end
            if (m_axis_tvalid) begin
                assert (g_busy && g_out < g_k);
                assert (m_axis_tlast == (g_out + 6'd1 == g_k));
                assert (m_axis_tuser[6:5] == g_user);
                assert (ok == g_ok);
                assert (nerr == ((ok && !g_zero) ? ell_p[3:0] : 4'd0));
                if (g_out == {2'd0, g_pin}) assert (m_axis_tdata[0] == (g_bit ^ (ok && g_flip)));
            end
        end
        if (past_valid && !rst && !prev_rst && prev_valid && !prev_ready) begin
            assert (m_axis_tvalid && m_axis_tdata == prev_data && m_axis_tlast == prev_last &&
                    m_axis_tuser == prev_user);
        end
        if (past_valid && !rst && prev_rst) begin
            assert (!m_axis_tvalid && !block_length_error);
        end
    end

    always @(*) begin
        if (past_valid && !rst) begin
            cover (out_fire && m_axis_tlast && ok && nerr == 4'd2 && g_flip && {2'd0, g_pin} < g_k);
            cover (block_length_error);
        end
    end

endmodule
