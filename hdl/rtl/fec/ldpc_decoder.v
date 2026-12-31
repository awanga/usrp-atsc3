// SPDX-License-Identifier: CERN-OHL-W-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// ldpc_decoder.v — layered min-sum decoder for the A/322 LDPC codes
// (Section 6.1.3, Annex A), 64800- and 16200-bit, rates 2/15 .. 13/15
//
// Bit-exact port of lib/fec/ldpc_decoder.cc decode() with
// use_fixed_point = true (min_sum_iteration_fxp): the APP LLRs start as the
// int8 inputs, the check-to-variable messages at 0. Each iteration visits
// the check rows 0 .. M-1 in order; for row j with columns C(j):
//   pass 1, per edge:  t = APP[col] - CN[edge]   (17-bit, kept unsaturated)
//                      v = sat(t), |v| tracked as min1 (first index) and
//                      min2, the signs of t XORed;
//   pass 2, per edge:  m = (edge == min1's ? min2 : min1),
//                      s = (q m + 2) >> 2, q = cfg_scale_q2 (the C++'s
//                      lround(4 min_sum_scale)),
//                      CN[edge] = (parity of the other signs) ? -s : s,
//                      APP[col] = sat(t + CN[edge]);
// sat() is the C++'s symmetric clamp to +/-(2^(APP_W-1) - 1). The order of
// the columns within a row does not change the result (each column occurs
// once per row; ties for min1 give every edge the same magnitude). After
// each iteration the hard decisions (APP < 0) are checked against every
// row; the decoder stops at the first iteration that satisfies them all,
// or after cfg_max_iter. Its output is the Nouter information bits.
//
// C(j) is generated, not stored: ldpc_classes.hex / ldpc_entries.hex hold
// the Annex A addresses sorted by row class (see
// hdl/sim/golden/ldpc_decoder_gen.cc, which checks the layout against the
// lib's H for every code): row j' = h Q + c of a part takes column
// 360 g + ((h - xh) mod 360) for each entry {360 g, xh} of class c, then
// its parity columns (Type A: Nouter [+ M1] + 360 c + h for the M1 / M2
// part, and row j - 1's for 0 < j < M1; Type B: Nouter + j and
// Nouter + j - 1). ldpc_meta.hex holds K, M, M1, Q1, Q2 per code.
//
// Not ported: num_unsatisfied_checks (the check pass stops at the first
// failing row; the C++'s callers use only converged and iterations), the
// early_term_threshold path (off by default, float).
//
// Interface contract:
//   - cfg_code_rate (0..11), cfg_short (16200, else 64800), cfg_scale_q2
//     (1..4) and cfg_max_iter (1..255) are validated and LATCHED while rst
//     is high. Any other value sets cfg_invalid; the block then accepts
//     and discards everything. About 3 cycles after reset read the code's
//     parameters.
//   - A codeword is the input beats up to and including TLAST. One of
//     exactly Ninner beats is decoded; any other length is discarded whole
//     and sets block_length_error (sticky until reset).
//   - The whole codeword is accepted, then decoded, then its Nouter bits
//     are emitted (m_axis_tdata[0] = codeword bit k, TLAST on bit
//     Nouter - 1); the next codeword is accepted after the last bit left.
//     m_axis_tuser = {converged, iterations used} is constant over the
//     codeword's bits; all of m_axis hold while m_axis_tvalid is high and
//     unaccepted.
//   - Cycles: Ninner to load; per iteration about 2 E + 6 M (rows) plus the
//     check pass (up to E + 4 M), E = edges of H (45k..311k); 3 per output
//     bit (throughput is budgeted later).
//   - Memories: APP Ninner x APP_W, CN messages E_MAX x APP_W (64800-bit
//     7/15 has the most edges, 311039), a row buffer of DEG_MAX entries.
//
// AXI4-S: TDATA=int8(LLR, codeword order) TVALID TREADY TLAST(codeword)
// in; TDATA=bit TUSER={converged, iterations} TVALID TREADY TLAST(last
// information bit) out.

`include "axi4s_types.vh"

module ldpc_decoder #(
    parameter META_HEX    = "ldpc_meta.hex",
    parameter CLASS_HEX   = "ldpc_classes.hex",
    parameter ENTRY_HEX   = "ldpc_entries.hex",
    parameter APP_W       = 16,
    parameter ITER_W      = 8,
    parameter N_MAX       = 64800,
    // Ninner of the 16200- and 64800-bit codes: other values only for the
    // formal harness, which shrinks the codeword to reach a decode.
    parameter [15:0] NINNER_SHORT = 16'd16200,
    parameter [15:0] NINNER_LONG  = 16'd64800,
    parameter E_MAX       = 311040,
    parameter E_AW        = 19,      // holds E_MAX - 1
    parameter DEG_MAX     = 88,
    parameter CLASS_WORDS = 1350,
    parameter CLASS_AW    = 11,      // holds CLASS_WORDS - 1
    parameter ENTRY_WORDS = 9684
) (
    input  wire              clk,
    input  wire              rst,  // synchronous, active-high

    input  wire [3:0]        cfg_code_rate,
    input  wire              cfg_short,
    input  wire [2:0]        cfg_scale_q2,
    input  wire [ITER_W-1:0] cfg_max_iter,
    output reg               cfg_invalid,
    output reg               block_length_error,

    `AXI4S_SLAVE(s_axis, `ATSC3_LLR_WIDTH),
    `AXI4S_MASTER(m_axis, 1),
    output reg  [ITER_W:0]   m_axis_tuser
);

    localparam [4:0] ST_META = 5'd0, ST_META2 = 5'd1, ST_LOAD = 5'd2, ST_ITER = 5'd3,
                     ST_ROW = 5'd4, ST_RANGE = 5'd5, ST_ISSUE = 5'd6, ST_PASS2 = 5'd7,
                     ST_NEXT = 5'd8, ST_ITER_END = 5'd9, ST_OUT_A = 5'd10, ST_OUT_D = 5'd11,
                     ST_OUT_HOLD = 5'd12, ST_DEAD = 5'd13;
    localparam [1:0] PH_ENT = 2'd0, PH_PAR1 = 2'd1, PH_PAR2 = 2'd2, PH_DONE = 2'd3;
    localparam signed [APP_W+1:0] SAT_HI = (1 <<< (APP_W - 1)) - 1;
    localparam signed [APP_W+1:0] SAT_LO = -((1 <<< (APP_W - 1)) - 1);
    localparam [APP_W-2:0] MAG_MAX = {(APP_W - 1){1'b1}};

    //--------------------------------------------------------------------
    // Configuration
    //--------------------------------------------------------------------
    wire valid_now = (cfg_code_rate < 4'd12) && (cfg_scale_q2 >= 3'd1) &&
                     (cfg_scale_q2 <= 3'd4) && (cfg_max_iter != {ITER_W{1'b0}});

    reg [4:0]        code;      // 12 short + rate
    reg              short_cw;
    reg [2:0]        scale;
    reg [ITER_W-1:0] max_iter;
    reg [15:0]       ninner, k_info, m_rows, m1_rows;
    reg [7:0]        q1, q2;
    reg              type_a;
    reg [11:0]       class_base;

    //--------------------------------------------------------------------
    // Memories and ROMs
    //--------------------------------------------------------------------
    reg [79:0] meta_rom  [0:23];
    reg [27:0] class_rom [0:CLASS_WORDS-1];
    reg [24:0] entry_rom [0:ENTRY_WORDS-1];
    initial begin
        $readmemh(META_HEX, meta_rom);
        $readmemh(CLASS_HEX, class_rom);
        $readmemh(ENTRY_HEX, entry_rom);
    end
    reg [79:0] meta_rd;
    reg [27:0] class_rd;
    reg [24:0] entry_rd;

    reg [APP_W-1:0] app_mem [0:N_MAX-1];
    reg [APP_W-1:0] cn_mem  [0:E_MAX-1];
    reg [15:0]      rb_col  [0:DEG_MAX-1];
    reg [APP_W:0]   rb_t    [0:DEG_MAX-1];

    reg             app_we;
    reg [15:0]      app_waddr, app_raddr;
    reg [APP_W-1:0] app_wdata, app_rd;
    reg             cn_we;
    reg [E_AW-1:0]  cn_waddr, cn_raddr;
    reg [APP_W-1:0] cn_wdata, cn_rd;
    reg             rb_we;
    reg [6:0]       rb_waddr, rb_raddr;
    reg [15:0]      rb_wcol, rb_col_rd;
    reg [APP_W:0]   rb_wt, rb_t_rd;

    always @(posedge clk) begin
        if (app_we) app_mem[app_waddr] <= app_wdata;
        app_rd <= app_mem[app_raddr];
    end
    always @(posedge clk) begin
        if (cn_we) cn_mem[cn_waddr] <= cn_wdata;
        cn_rd <= cn_mem[cn_raddr];
    end
    always @(posedge clk) begin
        if (rb_we) begin
            rb_col[rb_waddr] <= rb_wcol;
            rb_t[rb_waddr]   <= rb_wt;
        end
        rb_col_rd <= rb_col[rb_raddr];
        rb_t_rd   <= rb_t[rb_raddr];
    end

    //--------------------------------------------------------------------
    // State
    //--------------------------------------------------------------------
    reg [4:0]        state;
    reg [15:0]       cnt;        // load / output index
    reg              over;       // load: more than Ninner beats
    reg              syn;        // check pass (else min-sum pass)
    reg [ITER_W-1:0] iter;       // iterations finished
    reg              converged;

    // Row walk
    reg [15:0]       j;          // row
    reg              part;
    reg [7:0]        c;          // class j' mod Q
    reg [8:0]        h;          // j' div Q
    reg [15:0]       c360;       // 360 c
    reg [15:0]       par_prev;   // row j - 1's parity column
    reg [E_AW-1:0]   e_base;     // first edge of row j

    // Edge issue (stage 0) and pipeline (stages 1, 2)
    reg [1:0]        phase;
    reg [13:0]       p, p_end;
    reg [6:0]        iss_idx;
    reg              s1_valid, s1_ent, s1_last;
    reg [15:0]       s1_col;
    reg [6:0]        s1_idx;
    reg              s2_valid, s2_last;
    reg [15:0]       s2_col;
    reg [6:0]        s2_idx;

    // Row accumulators
    reg [APP_W-2:0]  min1, min2;
    reg [6:0]        min1_idx;
    reg              neg_par;
    reg [6:0]        deg;

    // Pass 2
    reg [6:0]        p2_idx;
    reg              p2_valid;
    reg [6:0]        p2_wr_idx;  // index of rb_*_rd

    reg              out_valid, out_last, out_bit;

    wire [7:0]  qp      = part ? q2 : q1;
    wire [11:0] class_addr = class_base + (part ? {4'd0, q1} : 12'd0) + {4'd0, c};
    wire        unused_bits = ^{meta_rd[79:77], class_addr[11:CLASS_AW]};
    wire        dd_row  = (j != 16'd0) && (type_a ? !part : 1'b1);  // has row j-1's parity
    wire [15:0] par_col = !type_a ? k_info + j
                                  : k_info + (part ? m1_rows : 16'd0) + c360 + {7'd0, h};

    // Stage 1: entry {360 g, xh} -> 360 g + ((h - xh) mod 360)
    wire [9:0]  hx      = {1'b0, h} - {1'b0, entry_rd[8:0]};
    wire [8:0]  m_off   = hx[9] ? hx[8:0] + 9'd360 : hx[8:0];
    wire [15:0] col1    = s1_ent ? entry_rd[24:9] + {7'd0, m_off} : s1_col;

    // Stage 2: t = APP - CN (CN taken as 0 in the first iteration)
    wire signed [APP_W:0]   app_s = {app_rd[APP_W-1], app_rd};
    wire signed [APP_W:0]   cn_s  = (iter == {ITER_W{1'b0}}) ? {(APP_W + 1){1'b0}}
                                                             : {cn_rd[APP_W-1], cn_rd};
    wire signed [APP_W:0]   t2    = app_s - cn_s;
    wire signed [APP_W+1:0] t2x   = {t2[APP_W], t2};
    wire [APP_W-2:0]        mag2  = (t2x > SAT_HI) ? MAG_MAX :
                                    (t2x < SAT_LO) ? MAG_MAX :
                                    t2[APP_W] ? (~t2[APP_W-2:0] + 1'b1) : t2[APP_W-2:0];

    // Pass 2: scaled magnitude and the update
    wire [APP_W-2:0]  mag_p2   = (p2_wr_idx == min1_idx) ? min2 : min1;
    wire [APP_W+1:0]  mag_q    = (scale == 3'd1) ? {3'd0, mag_p2} :
                                 (scale == 3'd2) ? {2'd0, mag_p2, 1'b0} :
                                 (scale == 3'd3) ? {2'd0, mag_p2, 1'b0} + {3'd0, mag_p2} :
                                                   {1'b0, mag_p2, 2'b0};
    wire [APP_W+1:0]  s_full   = (mag_q + {{APP_W{1'b0}}, 2'd2}) >> 2;
    wire [APP_W-2:0]  s_mag    = s_full[APP_W-2:0];   // <= 2^(APP_W-1) - 1
    wire              neg_out  = neg_par ^ rb_t_rd[APP_W];
    wire signed [APP_W-1:0] new_cn = neg_out ? -$signed({1'b0, s_mag}) : $signed({1'b0, s_mag});
    wire signed [APP_W+1:0] app_sum = {rb_t_rd[APP_W], rb_t_rd} +
                                      {{2{new_cn[APP_W-1]}}, new_cn};
    wire [APP_W-1:0]  app_new  = (app_sum > SAT_HI) ? SAT_HI[APP_W-1:0] :
                                 (app_sum < SAT_LO) ? SAT_LO[APP_W-1:0] : app_sum[APP_W-1:0];
    wire unused_s_full = ^s_full[APP_W+1:APP_W-1];

    always @(*) begin
        s_axis_tready = (state == ST_LOAD) || (state == ST_DEAD);
        m_axis_tvalid = out_valid;
        m_axis_tdata  = out_bit;
        m_axis_tlast  = out_last;
    end

    // Memory ports
    always @(*) begin
        app_we    = 1'b0;
        app_waddr = cnt;
        app_wdata = {{(APP_W - 8){s_axis_tdata[7]}}, s_axis_tdata};
        app_raddr = (state == ST_OUT_A) ? cnt : col1;
        cn_we     = 1'b0;
        cn_waddr  = e_base + {{(E_AW - 7){1'b0}}, p2_wr_idx};
        cn_wdata  = new_cn;
        cn_raddr  = e_base + {{(E_AW - 7){1'b0}}, s1_idx};
        rb_we     = 1'b0;
        rb_waddr  = s2_idx;
        rb_wcol   = s2_col;
        rb_wt     = t2;
        rb_raddr  = p2_idx;
        if (state == ST_LOAD && s_axis_tvalid && !over) app_we = 1'b1;
        if (state == ST_ISSUE && s2_valid && !syn) rb_we = 1'b1;
        if (state == ST_PASS2 && p2_valid) begin
            app_we    = 1'b1;
            app_waddr = rb_col_rd;
            app_wdata = app_new;
            cn_we     = 1'b1;
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            cfg_invalid        <= !valid_now;
            block_length_error <= 1'b0;
            code       <= (cfg_short ? 5'd12 : 5'd0) + {1'b0, valid_now ? cfg_code_rate : 4'd0};
            short_cw   <= cfg_short;
            scale      <= cfg_scale_q2;
            max_iter   <= cfg_max_iter;
            state      <= valid_now ? ST_META : ST_DEAD;
            cnt        <= 16'd0;
            over       <= 1'b0;
            syn        <= 1'b0;
            iter       <= {ITER_W{1'b0}};
            converged  <= 1'b0;
            phase      <= PH_DONE;
            s1_valid   <= 1'b0;
            s2_valid   <= 1'b0;
            p2_valid   <= 1'b0;
            out_valid  <= 1'b0;
            out_last   <= 1'b0;
            out_bit    <= 1'b0;
            m_axis_tuser <= {(ITER_W + 1){1'b0}};
        end else begin
            case (state)
                ST_META: begin
                    meta_rd <= meta_rom[code];
                    state   <= ST_META2;
                end

                ST_META2: begin
                    k_info     <= meta_rd[15:0];
                    m_rows     <= meta_rd[31:16];
                    m1_rows    <= meta_rd[47:32];
                    q1         <= meta_rd[55:48];
                    q2         <= meta_rd[63:56];
                    class_base <= meta_rd[75:64];
                    type_a     <= meta_rd[76];
                    ninner     <= short_cw ? NINNER_SHORT : NINNER_LONG;
                    state      <= ST_LOAD;
                end

                ST_LOAD: begin
                    if (s_axis_tvalid) begin
                        if (s_axis_tlast) begin
                            cnt  <= 16'd0;
                            over <= 1'b0;
                            if (!over && cnt == ninner - 1'b1) begin
                                iter  <= {ITER_W{1'b0}};
                                syn   <= 1'b0;
                                state <= ST_ITER;
                            end else begin
                                block_length_error <= 1'b1;
                            end
                        end else if (cnt == ninner - 1'b1) begin
                            over <= 1'b1;
                        end else if (!over) begin
                            cnt <= cnt + 1'b1;
                        end
                    end
                end

                ST_ITER: begin  // start a pass over the rows
                    j        <= 16'd0;
                    part     <= 1'b0;
                    c        <= 8'd0;
                    h        <= 9'd0;
                    c360     <= 16'd0;
                    par_prev <= 16'd0;
                    e_base   <= {E_AW{1'b0}};
                    state    <= ST_ROW;
                end

                ST_ROW: begin
                    class_rd <= class_rom[class_addr[CLASS_AW-1:0]];
                    state    <= ST_RANGE;
                end

                ST_RANGE: begin
                    p        <= class_rd[27:14];
                    p_end    <= class_rd[13:0];
                    phase    <= (class_rd[27:14] == class_rd[13:0]) ? PH_PAR1 : PH_ENT;
                    iss_idx  <= 7'd0;
                    min1     <= MAG_MAX;
                    min2     <= MAG_MAX;
                    min1_idx <= 7'd0;
                    neg_par  <= 1'b0;
                    state    <= ST_ISSUE;
                end

                ST_ISSUE: begin
                    // Stage 0: issue the next edge of row j.
                    s1_valid <= phase != PH_DONE;
                    s1_idx   <= iss_idx;
                    case (phase)
                        PH_ENT: begin
                            entry_rd <= entry_rom[p];
                            s1_ent   <= 1'b1;
                            s1_last  <= 1'b0;
                            p        <= p + 1'b1;
                            if (p + 1'b1 == p_end) phase <= PH_PAR1;
                        end
                        PH_PAR1: begin
                            s1_ent  <= 1'b0;
                            s1_col  <= par_col;
                            s1_last <= !dd_row;
                            phase   <= dd_row ? PH_PAR2 : PH_DONE;
                        end
                        PH_PAR2: begin
                            s1_ent  <= 1'b0;
                            s1_col  <= par_prev;
                            s1_last <= 1'b1;
                            phase   <= PH_DONE;
                        end
                        default: ;
                    endcase
                    if (phase != PH_DONE) iss_idx <= iss_idx + 1'b1;

                    // Stage 1: the reads (addresses in the port logic).
                    s2_valid <= s1_valid;
                    s2_last  <= s1_valid && s1_last;
                    s2_col   <= col1;
                    s2_idx   <= s1_idx;

                    // Stage 2: accumulate the row.
                    if (s2_valid) begin
                        neg_par <= neg_par ^ (syn ? app_rd[APP_W-1] : t2[APP_W]);
                        if (mag2 < min1) begin
                            min2     <= min1;
                            min1     <= mag2;
                            min1_idx <= s2_idx;
                        end else if (mag2 < min2) begin
                            min2 <= mag2;
                        end
                        if (s2_last) begin
                            s1_valid <= 1'b0;
                            s2_valid <= 1'b0;
                            deg      <= s2_idx + 1'b1;
                            if (syn) begin
                                if (neg_par ^ app_rd[APP_W-1]) begin
                                    converged <= 1'b0;   // a check fails
                                    state     <= ST_ITER_END;
                                end else begin
                                    state <= ST_NEXT;
                                end
                            end else begin
                                p2_idx   <= 7'd0;
                                p2_valid <= 1'b0;
                                state    <= ST_PASS2;
                            end
                        end
                    end
                end

                ST_PASS2: begin
                    // rb_*_rd holds entry p2_wr_idx; write it back updated.
                    p2_valid  <= p2_idx != deg;
                    p2_wr_idx <= p2_idx;
                    if (p2_idx != deg) p2_idx <= p2_idx + 1'b1;
                    if (p2_valid && p2_wr_idx + 1'b1 == deg) begin
                        p2_valid <= 1'b0;
                        state    <= ST_NEXT;
                    end
                end

                ST_NEXT: begin
                    e_base   <= e_base + {{(E_AW - 7){1'b0}}, deg};
                    par_prev <= par_col;
                    j        <= j + 1'b1;
                    if (j + 1'b1 == m_rows) begin
                        if (syn) begin
                            converged <= 1'b1;
                            state     <= ST_ITER_END;
                        end else begin
                            syn   <= 1'b1;
                            state <= ST_ITER;
                        end
                    end else begin
                        if (type_a && !part && j + 1'b1 == m1_rows) begin
                            part <= 1'b1;
                            c    <= 8'd0;
                            h    <= 9'd0;
                            c360 <= 16'd0;
                        end else if (c + 1'b1 == qp) begin
                            c    <= 8'd0;
                            h    <= h + 1'b1;
                            c360 <= 16'd0;
                        end else begin
                            c    <= c + 1'b1;
                            c360 <= c360 + 16'd360;
                        end
                        state <= ST_ROW;
                    end
                end

                ST_ITER_END: begin
                    iter <= iter + 1'b1;
                    syn  <= 1'b0;
                    if (converged || iter + 1'b1 == max_iter) begin
                        m_axis_tuser <= {converged, iter + 1'b1};
                        cnt          <= 16'd0;
                        state        <= ST_OUT_A;
                    end else begin
                        state <= ST_ITER;
                    end
                end

                ST_OUT_A: state <= ST_OUT_D;  // read APP[cnt]

                ST_OUT_D: begin
                    out_bit   <= app_rd[APP_W-1];
                    out_last  <= cnt == k_info - 1'b1;
                    out_valid <= 1'b1;
                    state     <= ST_OUT_HOLD;
                end

                ST_OUT_HOLD: begin
                    if (m_axis_tready) begin
                        out_valid <= 1'b0;
                        out_last  <= 1'b0;
                        if (cnt == k_info - 1'b1) begin
                            cnt   <= 16'd0;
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
