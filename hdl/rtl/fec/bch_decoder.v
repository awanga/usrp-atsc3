// SPDX-License-Identifier: CERN-OHL-W-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// bch_decoder.v — decoder for the A/322 BCH outer code (Section 6.1.2.1,
// Tables 6.1-6.3): t = 12, GF(2^16) for 64800-bit LDPC codes, GF(2^14)
// for 16200-bit ones, with the outer-code step of the receiver's FEC
// Block decode around it
//
// Bit-exact with PlpDecoder::decode_block()'s use of lib/fec/
// bch_decoder.cc (BchDecoder::decode): the codeword is decoded only if
// the LDPC decode converged (s_axis_tuser's MSB); the payload is the
// corrected first Kpayload bits when BCH succeeds, else the codeword's
// first Kpayload bits unchanged. BCH succeeds when every syndrome is zero
// (0 errors), or when the error locator has degree L <= t and exactly L
// roots among the Nouter positions (L errors, flipped there).
//
// Algorithm (the C++'s results, not its steps):
//   - Syndromes: bit i of the codeword is the coefficient of x^(N-1-i)
//     (N = Nouter), so S_j = r(alpha^j) is Horner's rule over the bits
//     in arrival order: the t odd S_j update in parallel on every input
//     beat; after the codeword, S_2j = S_j^2 (binary code).
//   - Error locator: inversion-free Berlekamp-Massey over the 2t
//     syndromes (Lambda <- gamma Lambda + delta x B; on a length change
//     B <- Lambda, L <- r - L, gamma <- delta). Its Lambda is a nonzero
//     multiple of the C++'s sigma at every step, so the discrepancies are
//     zero at the same steps and L and the roots are the same. Lambda and
//     B keep t + 1 coefficients: deg Lambda <= L throughout, so a term
//     past x^t only ever enters Lambda when L > t, and that decode fails
//     (L never decreases).
//   - Chien search over every codeword position, first to last: position
//     i is a root of Lambda at alpha^-(N-1-i) = beta alpha^i, with
//     beta = alpha^(2^m - N) (square-and-multiply); Lambda_k is scaled
//     by beta^k once, then by alpha^k per position. Roots come out in
//     increasing i; at most t are stored, a further root fails the decode
//     (a degree-L polynomial has at most L roots among distinct points,
//     so the count matches the C++'s early-stopping search). A locator
//     with L > t skips the search: at most t roots are stored, so the
//     count could not match L anyway.
//
// Interface contract:
//   - cfg_code_rate (0..11) and cfg_short (16200-bit LDPC code, else
//     64800) are validated and LATCHED while rst is high. A rate of 12..15
//     sets cfg_invalid; the block then accepts and discards everything.
//   - A codeword is the input beats up to and including TLAST; one of
//     exactly Nouter beats (Kldpc, Tables 6.1/6.2) is decoded, any other
//     length is discarded whole and sets block_length_error (sticky until
//     reset). s_axis_tuser is sampled on the TLAST beat; its MSB enables
//     the decode.
//   - The whole codeword is accepted, then decoded, then its Kpayload
//     payload bits are emitted (m_axis_tdata[0] = payload bit k, TLAST on
//     bit Kpayload - 1); the next codeword is accepted after the last bit
//     left. m_axis_tuser = {s_axis_tuser, bch_ok, errors corrected (0 if
//     not bch_ok)} is constant over the payload's bits; all of m_axis
//     hold while m_axis_tvalid is high and unaccepted.
//   - Cycles: Nouter to load; t to square; 2t (2t + 2) + 2 for the
//     locator; 16 + t to set up and Nouter for the Chien search (both
//     skipped when the decode is disabled, every syndrome is zero or
//     L > t); 3 per output bit (throughput is budgeted later).
//   - Memory: an N_MAX x 1 codeword buffer.
//
// T, UNIT_* and PAR_* are formal-harness shrink parameters (T <= 15):
// Nouter = (rate + 2) UNIT, Kpayload = Nouter - PAR. The field stays
// GF(2^14) / GF(2^16) whatever they are.
//
// AXI4-S: TDATA=bit(codeword order) TUSER={decode, ...} TVALID TREADY
// TLAST(codeword) in; TDATA=bit TUSER={s_axis_tuser, bch_ok, errors}
// TVALID TREADY TLAST(last payload bit) out.

`include "axi4s_types.vh"

module bch_decoder #(
    parameter        T          = 12,
    parameter        USER_W     = 9,
    parameter        N_MAX      = 56160,
    parameter        AW         = 16,       // holds N_MAX - 1
    parameter [15:0] UNIT_SHORT = 16'd1080, // Ninner / 15
    parameter [15:0] UNIT_LONG  = 16'd4320,
    parameter [15:0] PAR_SHORT  = 14 * T,   // Mouter = m t
    parameter [15:0] PAR_LONG   = 16 * T
) (
    input  wire              clk,
    input  wire              rst,  // synchronous, active-high

    input  wire [3:0]        cfg_code_rate,
    input  wire              cfg_short,
    output reg               cfg_invalid,
    output reg               block_length_error,

    `AXI4S_SLAVE(s_axis, `ATSC3_BIT_WIDTH),
    input  wire [USER_W-1:0] s_axis_tuser,
    `AXI4S_MASTER(m_axis, `ATSC3_BIT_WIDTH),
    output reg  [USER_W+4:0] m_axis_tuser
);

    localparam [3:0] ST_LOAD = 4'd0, ST_EVEN = 4'd1, ST_CHECK = 4'd2, ST_DELTA = 4'd3,
                     ST_UPD = 4'd4, ST_LCHK = 4'd5, ST_POW = 4'd6, ST_SCALE = 4'd7,
                     ST_CHIEN = 4'd8, ST_DECIDE = 4'd9, ST_OUT_A = 4'd10, ST_OUT_D = 4'd11,
                     ST_OUT_HOLD = 4'd12, ST_DEAD = 4'd13;
    localparam [16:0] POLY16 = 17'h1002D;  // x^16 + x^5 + x^3 + x^2 + 1 (Table 6.3 g1)
    localparam [16:0] POLY14 = 17'h0402B;  // x^14 + x^5 + x^3 + x + 1
    localparam [4:0]  T5     = T;
    localparam [5:0]  TWO_T  = 2 * T;

    //--------------------------------------------------------------------
    // GF(2^m) arithmetic; elements are 16 bits, the top two 0 in GF(2^14)
    //--------------------------------------------------------------------
    function [15:0] gf_x;  // a * alpha
        input [15:0] a;
        input        f14;
        reg   [16:0] p;
        begin
            p = {a, 1'b0};
            if (f14 && p[14]) p = p ^ POLY14;
            if (!f14 && p[16]) p = p ^ POLY16;
            gf_x = p[15:0];
        end
    endfunction

    function [15:0] gf_mul;  // a * b, MSB-first shift-and-add
        input [15:0] a, b;
        input        f14;
        integer      i;
        reg   [15:0] p;
        begin
            p = 16'd0;
            for (i = 15; i >= 0; i = i - 1) begin
                p = gf_x(p, f14);
                if (b[i]) p = p ^ a;
            end
            gf_mul = p;
        end
    endfunction

    function [15:0] gf_alpha;  // alpha^e, e < 64 (constant arguments only)
        input integer e;
        input         f14;
        integer       i;
        reg    [15:0] p;
        begin
            p = 16'd1;
            for (i = 0; i < 64; i = i + 1) begin
                if (i < e) p = gf_x(p, f14);
            end
            gf_alpha = p;
        end
    endfunction

    //--------------------------------------------------------------------
    // Configuration
    //--------------------------------------------------------------------
    wire        valid_now = cfg_code_rate < 4'd12;
    wire [15:0] n_cfg     = ({12'd0, cfg_code_rate} + 16'd2) *
                            (cfg_short ? UNIT_SHORT : UNIT_LONG);
    // 2^m - Nouter, in 16 bits (2^16 is 0 there; Nouter >= 1)
    wire [15:0] expo_cfg  = (cfg_short ? 16'h4000 : 16'h0000) - n_cfg;

    reg        f14;          // GF(2^14)
    reg [15:0] nouter, kpay;
    reg [15:0] expo;         // 2^m - Nouter: beta = alpha^expo

    //--------------------------------------------------------------------
    // State
    //--------------------------------------------------------------------
    reg [3:0]        state;
    reg [AW-1:0]     cnt;        // load / Chien / output index
    reg              over;       // load: more than Nouter beats
    reg              first;      // next beat starts a codeword
    reg [USER_W-1:0] user_l;

    reg [32*T-1:0]   syn;        // S_1 .. S_2t, S_j at [16 (j - 1) +: 16]
    reg [16*T+15:0]  lam;        // Lambda_0 .. Lambda_t
    reg [16*T+15:0]  bb;         // B_0 .. B_t
    reg [AW*T-1:0]   pos;        // error positions, increasing

    reg [4:0]        idx;        // coefficient / syndrome / exponent bit
    reg [5:0]        r;          // Berlekamp-Massey step 1 .. 2t
    reg [5:0]        ell;        // L
    reg [15:0]       gamma, delta, acc;
    reg [15:0]       pw, beta;
    reg [4:0]        nroots;
    reg              ovf;        // more than t roots
    reg              ok;
    reg [3:0]        nerr;
    reg [4:0]        ptr;        // next error position to flip

    reg              buf_mem [0:N_MAX-1];
    reg              buf_rd;

    reg              out_valid, out_last, out_bit;

    always @(posedge clk) begin
        if (state == ST_LOAD && s_axis_tvalid && !over) buf_mem[cnt] <= s_axis_tdata[0];
        buf_rd <= buf_mem[cnt];
    end

    //--------------------------------------------------------------------
    // Datapath
    //--------------------------------------------------------------------
    // Load: S_j <- S_j alpha^j + bit for the odd j, in parallel.
    wire [32*T-1:0] syn_load;
    // Chien: Lambda_k <- Lambda_k alpha^k.
    wire [16*T+15:0] lam_step;
    genvar gj;
    generate
        for (gj = 0; gj < 2 * T; gj = gj + 1) begin : g_syn
            if (gj % 2 == 0) begin : g_odd
                wire [15:0] s    = first ? 16'd0 : syn[16*gj +: 16];
                wire [15:0] prod = f14 ? gf_mul(s, gf_alpha(gj + 1, 1'b1), 1'b1)
                                       : gf_mul(s, gf_alpha(gj + 1, 1'b0), 1'b0);
                assign syn_load[16*gj +: 16] = prod ^ {15'd0, s_axis_tdata[0]};
            end else begin : g_even
                assign syn_load[16*gj +: 16] = syn[16*gj +: 16];
            end
        end
        assign lam_step[15:0] = lam[15:0];
        for (gj = 1; gj <= T; gj = gj + 1) begin : g_chien
            wire [15:0] l = lam[16*gj +: 16];
            assign lam_step[16*gj +: 16] = f14 ? gf_mul(l, gf_alpha(gj, 1'b1), 1'b1)
                                               : gf_mul(l, gf_alpha(gj, 1'b0), 1'b0);
        end
    endgenerate

    // The decisions that depend on field values; named for the formal
    // harness, which cuts them.
    wire        syn_zero = ~|syn;
    wire        delta_nz = |delta;
    reg  [15:0] chien_sum;
    integer     ci;
    always @(*) begin
        chien_sum = 16'd0;
        for (ci = 0; ci <= T; ci = ci + 1) chien_sum = chien_sum ^ lam[16*ci +: 16];
    end
    wire        chien_root = chien_sum == 16'd0;

    wire        jump  = delta_nz && ({ell, 1'b0} < {1'b0, r});  // 2 L <= r - 1
    wire [5:0]  s_sel = r - {1'b0, idx};                        // j of S_(r - i)
    wire [4:0]  ptr_c = (ptr < T5) ? ptr : 5'd0;
    wire        flip  = ok && (ptr < nroots) && (pos[AW*ptr_c +: AW] == cnt);

    reg  [15:0] ma_x, ma_y, mb_x, mb_y;
    always @(*) begin
        ma_x = lam[16*idx +: 16];
        ma_y = 16'd0;
        mb_x = delta;
        mb_y = 16'd0;
        case (state)
            ST_EVEN: begin
                ma_x = syn[16*(idx-5'd1) +: 16];
                ma_y = syn[16*(idx-5'd1) +: 16];
            end
            ST_DELTA: ma_y = (s_sel != 6'd0) ? syn[16*(s_sel-6'd1) +: 16] : 16'd0;
            ST_UPD: begin
                ma_x = gamma;
                ma_y = lam[16*idx +: 16];
                mb_y = (idx != 5'd0) ? bb[16*(idx-5'd1) +: 16] : 16'd0;
            end
            ST_POW: begin
                ma_x = pw;
                ma_y = pw;
            end
            ST_SCALE: begin
                ma_y = pw;
                mb_x = pw;
                mb_y = beta;
            end
            default: ;
        endcase
    end
    wire [15:0] mul_a  = gf_mul(ma_x, ma_y, f14);
    wire [15:0] mul_b  = gf_mul(mb_x, mb_y, f14);
    wire [15:0] pow_nx = expo[idx[3:0]] ? gf_x(mul_a, f14) : mul_a;

    always @(*) begin
        s_axis_tready = (state == ST_LOAD) || (state == ST_DEAD);
        m_axis_tvalid = out_valid;
        m_axis_tdata  = out_bit;
        m_axis_tlast  = out_last;
        m_axis_tuser  = {user_l, ok, nerr};
    end

    always @(posedge clk) begin
        if (rst) begin
            cfg_invalid        <= !valid_now;
            block_length_error <= 1'b0;
            f14       <= cfg_short;
            nouter    <= n_cfg;
            kpay      <= n_cfg - (cfg_short ? PAR_SHORT : PAR_LONG);
            expo      <= expo_cfg;
            state     <= valid_now ? ST_LOAD : ST_DEAD;
            cnt       <= {AW{1'b0}};
            over      <= 1'b0;
            first     <= 1'b1;
            user_l    <= {USER_W{1'b0}};
            ok        <= 1'b0;
            nerr      <= 4'd0;
            nroots    <= 5'd0;
            ptr       <= 5'd0;
            out_valid <= 1'b0;
            out_last  <= 1'b0;
            out_bit   <= 1'b0;
        end else begin
            case (state)
                ST_LOAD: begin
                    if (s_axis_tvalid) begin
                        syn   <= syn_load;
                        first <= 1'b0;
                        if (s_axis_tlast) begin
                            cnt   <= {AW{1'b0}};
                            over  <= 1'b0;
                            first <= 1'b1;
                            if (!over && cnt == nouter[AW-1:0] - 1'b1) begin
                                user_l <= s_axis_tuser;
                                idx    <= 5'd1;
                                state  <= ST_EVEN;
                            end else begin
                                block_length_error <= 1'b1;
                            end
                        end else if (cnt == nouter[AW-1:0] - 1'b1) begin
                            over <= 1'b1;
                        end else if (!over) begin
                            cnt <= cnt + 1'b1;
                        end
                    end
                end

                ST_EVEN: begin  // S_2i = S_i^2, i = 1 .. t
                    syn[16*(2*idx-6'd1) +: 16] <= mul_a;
                    idx <= idx + 1'b1;
                    if (idx == T5) state <= ST_CHECK;
                end

                ST_CHECK: begin
                    ok     <= 1'b0;
                    nerr   <= 4'd0;
                    nroots <= 5'd0;
                    ptr    <= 5'd0;
                    cnt    <= {AW{1'b0}};
                    if (!user_l[USER_W-1]) begin
                        state <= ST_OUT_A;          // LDPC did not converge
                    end else if (syn_zero) begin
                        ok    <= 1'b1;
                        state <= ST_OUT_A;
                    end else begin
                        lam   <= {{(16*T){1'b0}}, 16'd1};
                        bb    <= {{(16*T){1'b0}}, 16'd1};
                        gamma <= 16'd1;
                        ell   <= 6'd0;
                        r     <= 6'd1;
                        idx   <= 5'd0;
                        acc   <= 16'd0;
                        state <= ST_DELTA;
                    end
                end

                ST_DELTA: begin  // delta = sum_i Lambda_i S_(r - i)
                    acc <= acc ^ mul_a;
                    if (idx == T5) begin
                        delta <= acc ^ mul_a;
                        state <= ST_UPD;
                    end else begin
                        idx <= idx + 1'b1;
                    end
                end

                ST_UPD: begin  // i = t .. 0, so B_(i-1) is still the old one
                    lam[16*idx +: 16] <= mul_a ^ mul_b;
                    bb[16*idx +: 16]  <= jump ? lam[16*idx +: 16] :
                                         (idx != 5'd0) ? bb[16*(idx-5'd1) +: 16] : 16'd0;
                    if (idx != 5'd0) begin
                        idx <= idx - 1'b1;
                    end else begin
                        if (jump) begin
                            ell   <= r - ell;
                            gamma <= delta;
                        end
                        acc <= 16'd0;
                        if (r == TWO_T) begin
                            state <= ST_LCHK;
                        end else begin
                            r     <= r + 1'b1;
                            state <= ST_DELTA;
                        end
                    end
                end

                ST_LCHK: begin
                    pw  <= 16'd1;
                    idx <= 5'd15;
                    state <= (ell > {1'b0, T5}) ? ST_OUT_A : ST_POW;  // ok stays 0
                end

                ST_POW: begin  // beta = alpha^expo, exponent MSB first
                    pw <= pow_nx;
                    if (idx == 5'd0) begin
                        beta  <= pow_nx;
                        idx   <= 5'd1;
                        state <= ST_SCALE;
                    end else begin
                        idx <= idx - 1'b1;
                    end
                end

                ST_SCALE: begin  // Lambda_k <- Lambda_k beta^k
                    lam[16*idx +: 16] <= mul_a;
                    pw  <= mul_b;
                    idx <= idx + 1'b1;
                    if (idx == T5) begin
                        ovf   <= 1'b0;
                        state <= ST_CHIEN;
                    end
                end

                ST_CHIEN: begin
                    lam <= lam_step;
                    if (chien_root) begin
                        if (nroots == T5) begin
                            ovf <= 1'b1;
                        end else begin
                            pos[AW*nroots +: AW] <= cnt;
                            nroots <= nroots + 1'b1;
                        end
                    end
                    if (cnt == nouter[AW-1:0] - 1'b1) begin
                        cnt   <= {AW{1'b0}};
                        state <= ST_DECIDE;
                    end else begin
                        cnt <= cnt + 1'b1;
                    end
                end

                ST_DECIDE: begin
                    ok    <= !ovf && {1'b0, nroots} == ell;
                    nerr  <= (!ovf && {1'b0, nroots} == ell) ? ell[3:0] : 4'd0;
                    state <= ST_OUT_A;
                end

                ST_OUT_A: state <= ST_OUT_D;  // read the buffer at cnt

                ST_OUT_D: begin
                    out_bit   <= buf_rd ^ flip;
                    out_last  <= cnt == kpay[AW-1:0] - 1'b1;
                    out_valid <= 1'b1;
                    if (flip) ptr <= ptr + 1'b1;
                    state     <= ST_OUT_HOLD;
                end

                ST_OUT_HOLD: begin
                    if (m_axis_tready) begin
                        out_valid <= 1'b0;
                        out_last  <= 1'b0;
                        if (out_last) begin
                            cnt   <= {AW{1'b0}};
                            state <= ST_LOAD;
                        end else begin
                            cnt   <= cnt + 1'b1;
                            state <= ST_OUT_A;
                        end
                    end
                end

                ST_DEAD: ;  // invalid configuration: accept and discard

                default: state <= ST_LOAD;
            endcase
        end
    end

endmodule
