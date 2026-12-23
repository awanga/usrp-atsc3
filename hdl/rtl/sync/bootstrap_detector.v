// SPDX-License-Identifier: CERN-OHL-W-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// bootstrap_detector.v — A/321 bootstrap detection and fractional CFO
//
// Bit-exact port of lib/sync/bootstrap_detector.cc's ATSC3_FIXED_POINT
// path (see that header for the method). Per input sample u:
//
//   1. Correlator terms from the sample history (A/321 5.4.1 CAB):
//        c_in  = x[u-504]  conj(x[u-2552])            (part C vs end of A)
//        c_out = the same, 520 samples earlier        (window WIN_C)
//        b_in  = x[u] conj(x[u-504]) w[u mod 2048]    (part B, 3 kHz removed)
//        b_out = the same, 504 samples earlier        (window WIN_B)
//      with w[i] = exp(-j 2 pi i / 2048) in Q1.15 and the B terms
//      rescaled >>> 15; each term also carries |x_a|^2 + |x_b|^2. The
//      sliding sums P_C, R_C, P_B, R_B add the in term and drop the out
//      term, as the C++ does, so they cancel exactly.
//   2. Below the near-silence floor (R_C or R_B < 2^16) the normalized
//      vectors are 0; otherwise n = saturate16((2 P 32768) / R) per rail,
//      truncating toward zero (magnitudes divided, sign restored).
//   3. m_C = |n_C|^2 >> 15, m_B = |n_B|^2 >> 15, metric = m_C m_B >> 15.
//   4. Monitor CFO: CORDIC vectoring angle of n_C, cfo = angle Fs >>> 27.
//   5. Detection: arm when metric > threshold and u is past the holdoff,
//      track the peak (metric, m_C, n_C, u), report when metric falls
//      below (peak 26214) >>> 15; the reported index is the start of
//      symbol 0 (peak - PEAK_TO_START) unless that would be negative, and
//      arming waits HOLDOFF samples from it. The CFO reported is the
//      CORDIC angle of the peak's n_C.
//
// A term is left out (zero, energy included) until u reaches its oldest
// tap, as terms_c()/terms_b() do for a negative index, so the history
// never needs clearing. It needs 2^HIST_LOG2 > LAG_B + WIN_C + LAG_C.
//
// One signed 34 x 18 multiplier is shared by every product (40 for the
// four terms, 5 for the metric, the CFO and fall-threshold products);
// four udiv_seq instances divide in parallel; one cordic.v serves the
// monitor and the detection. Arithmetic widths mirror the C++ int64_t
// sums. Sequential, correctness first: about 150 cycles per sample at
// the input (plus a CORDIC run per detection), against 16.3 available at
// 100 MHz and 6.144 MS/s; a pipelined datapath is throughput work.
//
// AXI4-S: TDATA=ci16 {re[15:0], im[15:0]} TVALID TREADY in (TLAST
// ignored). Out: one BootstrapDetection status word (status_words.vh) per
// detection, TLAST always 1, held until accepted; no input is accepted
// while it is pending.
//
// Monitor: mon_valid pulses once per processed sample with that sample's
// metric (Q1.15 as an int32) and CFO in Hz, the RTL counterparts of
// get_current_metric() x 32768 and get_current_cfo_hz().
//
// cfg_threshold_q15 is read live (the C++ reads config_ per sample).
// s_axis_tready rises on the first cycle after reset.

`include "axi4s_types.vh"
`include "cordic_types.vh"
`include "status_words.vh"

module bootstrap_detector #(
    parameter LAG_C         = 2048,   // part C repeats the end of part A
    parameter LAG_B         = 504,    // part B repeats the end of part A
    parameter WIN_C         = 520,    // part C length
    parameter WIN_B         = 504,    // part B length
    parameter HIST_LOG2     = 12,     // history depth, > LAG_B + WIN_C + LAG_C
    parameter NCO_LOG2      = 11,     // NCO period 2^11 = 2048 (one subcarrier)
    parameter PEAK_TO_START = 3071,   // symbol length - 1
    parameter HOLDOFF       = 15360,  // (4 symbols + 1) x 3072
    // $readmemh image of the NCO ROM ({cos, sin} Q1.15 per line), from
    // hdl/sim/golden/bootstrap_nco_gen. Pass an absolute path in tools
    // that resolve it from their own working directory.
    parameter NCO_HEX       = "bootstrap_nco.hex"
) (
    input  wire               clk,
    input  wire               rst,  // synchronous, active-high

    input  wire signed [15:0] cfg_threshold_q15,

    `AXI4S_SLAVE(s_axis, `ATSC3_SAMPLE_WIDTH),
    `AXI4S_MASTER(m_axis, `BOOTSTRAP_DETECTION_WIDTH),

    output reg                mon_valid,
    output reg  [31:0]        mon_metric,
    output reg  signed [31:0] mon_cfo_hz
);

    localparam HIST = 1 << HIST_LOG2;
    localparam NCO  = 1 << NCO_LOG2;

    // History taps, as distances back from the current sample u.
    localparam [HIST_LOG2-1:0] TAP_CA = LAG_B;                  // c_in a
    localparam [HIST_LOG2-1:0] TAP_CB = LAG_B + LAG_C;          // c_in b
    localparam [HIST_LOG2-1:0] TAP_DA = WIN_C + LAG_B;          // c_out a
    localparam [HIST_LOG2-1:0] TAP_DB = WIN_C + LAG_B + LAG_C;  // c_out b
    localparam [HIST_LOG2-1:0] TAP_EA = WIN_B;                  // b_out a
    localparam [HIST_LOG2-1:0] TAP_EB = WIN_B + LAG_B;          // b_out b

    localparam signed [63:0] MIN_ENERGY = 64'sd65536;  // kMinCorrelatorEnergyQ30
    localparam signed [17:0] FALL_Q15   = 18'sd26214;  // float_to_q15(0.8f)
    localparam signed [33:0] FS_HZ      = 34'sd6144000;  // A/321 5.1

    localparam [3:0] ST_IDLE   = 4'd1,
                     ST_READ   = 4'd2,
                     ST_TERM   = 4'd3,
                     ST_APPLY  = 4'd4,
                     ST_DIV    = 4'd5,
                     ST_METRIC = 4'd6,
                     ST_MON    = 4'd7,
                     ST_ARM    = 4'd8,
                     ST_FALL   = 4'd9,
                     ST_PEAK   = 4'd10,
                     ST_EMIT   = 4'd11;

    reg [3:0] state;
    reg [5:0] step;  // sub-step within a state

    //--------------------------------------------------------------------------
    // History RAM and NCO ROM
    //--------------------------------------------------------------------------

    reg [31:0] hist_mem [0:HIST-1];
    reg [31:0] nco_rom  [0:NCO-1];
    initial $readmemh(NCO_HEX, nco_rom);

    reg [47:0]          u;  // index of the sample in flight = samples before it

    reg  [31:0]          hist_q;
    reg  [HIST_LOG2-1:0] rd_tap;
    wire [HIST_LOG2-1:0] rd_addr = u[HIST_LOG2-1:0] - rd_tap;

    wire hist_we = `AXI4S_FIRE(s_axis);

    reg  [31:0]         nco_q;
    reg                 nco_out;  // 0: w[u], 1: w[u - WIN_B]
    wire [NCO_LOG2-1:0] nco_addr = nco_out ? u[NCO_LOG2-1:0] - WIN_B[NCO_LOG2-1:0]
                                           : u[NCO_LOG2-1:0];

    always @(posedge clk) begin
        if (hist_we)
            hist_mem[u[HIST_LOG2-1:0]] <= s_axis_tdata;
        hist_q <= hist_mem[rd_addr];
        nco_q  <= nco_rom[nco_addr];
    end

    //--------------------------------------------------------------------------
    // Shared multiplier
    //--------------------------------------------------------------------------

    reg  signed [33:0] mul_a;
    reg  signed [17:0] mul_b;
    wire signed [51:0] mul_p = mul_a * mul_b;
    wire signed [63:0] mul_p64 = {{12{mul_p[51]}}, mul_p};

    function signed [33:0] op_a;
        input signed [15:0] v;
        begin
            op_a = {{18{v[15]}}, v};
        end
    endfunction

    function signed [17:0] op_b;
        input signed [15:0] v;
        begin
            op_b = {{2{v[15]}}, v};
        end
    endfunction

    //--------------------------------------------------------------------------
    // Datapath state
    //--------------------------------------------------------------------------

    // Samples: x0 = x[u]; taps in TAP_* order.
    reg signed [15:0] x0_re, x0_im;
    reg signed [15:0] ca_re, ca_im, cb_re, cb_im, da_re, da_im;
    reg signed [15:0] db_re, db_im, ea_re, ea_im, eb_re, eb_im;

    // Term operands, selected per term.
    reg [1:0]         term;  // 0 c_in, 1 c_out, 2 b_in, 3 b_out
    reg signed [15:0] ta_re, ta_im, tb_re, tb_im;
    always @(*) begin
        case (term)
            2'd0: begin ta_re = ca_re; ta_im = ca_im; tb_re = cb_re; tb_im = cb_im; end
            2'd1: begin ta_re = da_re; ta_im = da_im; tb_re = db_re; tb_im = db_im; end
            2'd2: begin ta_re = x0_re; ta_im = x0_im; tb_re = ca_re; tb_im = ca_im; end
            default: begin ta_re = ea_re; ta_im = ea_im; tb_re = eb_re; tb_im = eb_im; end
        endcase
    end
    wire signed [15:0] w_re = nco_q[31:16];
    wire signed [15:0] w_im = nco_q[15:0];

    // Oldest tap of each term; the term counts once u reaches it.
    reg [HIST_LOG2-1:0] term_oldest;
    always @(*) begin
        case (term)
            2'd0:    term_oldest = TAP_CB;
            2'd1:    term_oldest = TAP_DB;
            2'd2:    term_oldest = TAP_CA;
            default: term_oldest = TAP_EB;
        endcase
    end
    wire term_valid = u >= {{(48-HIST_LOG2){1'b0}}, term_oldest};

    reg signed [63:0] t_re, t_im, t_en;  // a conj(b), |a|^2 + |b|^2
    reg signed [63:0] r_re, r_im;        // rotated by w, before >>> 15

    reg signed [63:0] pc_re, pc_im, rc;
    reg signed [63:0] pb_re, pb_im, rb;

    reg               neg_c_re, neg_c_im, neg_b_re, neg_b_im;
    reg signed [15:0] nc_re, nc_im, nb_re, nb_im;
    reg signed [63:0] m_acc;
    reg signed [31:0] mc, metric;

    reg               in_det;
    reg [47:0]        holdoff_end;
    reg signed [31:0] peak_metric;
    reg [47:0]        peak_sample;
    reg signed [15:0] peak_nc_re, peak_nc_im;

    function signed [15:0] saturate_i16;
        input signed [63:0] v;
        begin
            if (v > 64'sd32767)
                saturate_i16 = 16'sd32767;
            else if (v < -64'sd32767)
                saturate_i16 = -16'sd32767;
            else
                saturate_i16 = v[15:0];
        end
    endfunction

    function [63:0] magnitude64;
        input signed [63:0] v;
        begin
            magnitude64 = v[63] ? -v : v;
        end
    endfunction

    //--------------------------------------------------------------------------
    // Dividers: |2 P 32768| / R; |P| < 2^41, so |P| << 16 fits 64 bits.
    //--------------------------------------------------------------------------

    reg         div_start;
    wire [63:0] q_c_re, q_c_im, q_b_re, q_b_im;
    wire        div_done, d_busy0, d_busy1, d_busy2, d_busy3, d_done1, d_done2, d_done3;

    udiv_seq #(.WIDTH(64), .CNT_WIDTH(7)) div_c_re (
        .clk(clk), .rst(rst), .start(div_start),
        .dividend(magnitude64(pc_re) << 16), .divisor(rc),
        .busy(d_busy0), .done(div_done), .quotient(q_c_re));
    udiv_seq #(.WIDTH(64), .CNT_WIDTH(7)) div_c_im (
        .clk(clk), .rst(rst), .start(div_start),
        .dividend(magnitude64(pc_im) << 16), .divisor(rc),
        .busy(d_busy1), .done(d_done1), .quotient(q_c_im));
    udiv_seq #(.WIDTH(64), .CNT_WIDTH(7)) div_b_re (
        .clk(clk), .rst(rst), .start(div_start),
        .dividend(magnitude64(pb_re) << 16), .divisor(rb),
        .busy(d_busy2), .done(d_done2), .quotient(q_b_re));
    udiv_seq #(.WIDTH(64), .CNT_WIDTH(7)) div_b_im (
        .clk(clk), .rst(rst), .start(div_start),
        .dividend(magnitude64(pb_im) << 16), .divisor(rb),
        .busy(d_busy3), .done(d_done3), .quotient(q_b_im));

    function signed [15:0] signed_quotient;
        input        neg;
        input [63:0] q;
        begin
            signed_quotient = saturate_i16(neg ? -$signed(q) : $signed(q));
        end
    endfunction

    //--------------------------------------------------------------------------
    // CORDIC: vectoring angle of n_C (monitor) or the peak's (detection)
    //--------------------------------------------------------------------------

    reg                cordic_start;
    reg                cordic_peak;
    wire               cordic_busy, cordic_done;
    wire signed [15:0] cordic_angle;
    wire signed [31:0] cordic_mag;

    cordic u_cordic (
        .clk   (clk),
        .rst   (rst),
        .start (cordic_start),
        .mode  (`CORDIC_MODE_VECTOR),
        .in_a  (cordic_peak ? peak_nc_re : nc_re),
        .in_b  (cordic_peak ? peak_nc_im : nc_im),
        .busy  (cordic_busy),
        .done  (cordic_done),
        .out_a (cordic_angle),
        .out_b (cordic_mag)
    );

    // |n|^2 >> 15 (m_acc holds the first square) and the metric product
    // >> 15; both results are at most 65534, so fit the 18-bit operand.
    wire signed [63:0] sq_shr  = (m_acc + mul_p64) >>> 15;
    wire signed [63:0] prd_shr = mul_p64 >>> 15;

    // cfo = (angle Fs) >>> 27; |result| < 2^21 fits int32.
    wire signed [51:0] cfo_shr = mul_p >>> 27;

    // check_detection(): an idle detector arms only past the holdoff and
    // above the threshold; arming restarts the peak at 0.
    wire signed [31:0] threshold  = {{16{cfg_threshold_q15[15]}}, cfg_threshold_q15};
    wire               stay_idle  = !in_det && (u < holdoff_end || !(metric > threshold));
    wire signed [31:0] peak_base  = in_det ? peak_metric : 32'sd0;
    wire               take_peak  = metric > peak_base;
    wire signed [31:0] peak_after = take_peak ? metric : peak_base;

    //--------------------------------------------------------------------------
    // Control
    //--------------------------------------------------------------------------

    always @(posedge clk) begin
        if (rst) begin
            state         <= ST_IDLE;
            step          <= 6'd0;
            u             <= 48'd0;
            rd_tap        <= {HIST_LOG2{1'b0}};
            nco_out       <= 1'b0;
            term          <= 2'd0;
            mul_a         <= 34'sd0;
            mul_b         <= 18'sd0;
            x0_re <= 16'sd0; x0_im <= 16'sd0;
            ca_re <= 16'sd0; ca_im <= 16'sd0; cb_re <= 16'sd0; cb_im <= 16'sd0;
            da_re <= 16'sd0; da_im <= 16'sd0; db_re <= 16'sd0; db_im <= 16'sd0;
            ea_re <= 16'sd0; ea_im <= 16'sd0; eb_re <= 16'sd0; eb_im <= 16'sd0;
            t_re <= 64'sd0; t_im <= 64'sd0; t_en <= 64'sd0;
            r_re <= 64'sd0; r_im <= 64'sd0;
            pc_re <= 64'sd0; pc_im <= 64'sd0; rc <= 64'sd0;
            pb_re <= 64'sd0; pb_im <= 64'sd0; rb <= 64'sd0;
            neg_c_re <= 1'b0; neg_c_im <= 1'b0; neg_b_re <= 1'b0; neg_b_im <= 1'b0;
            nc_re <= 16'sd0; nc_im <= 16'sd0; nb_re <= 16'sd0; nb_im <= 16'sd0;
            m_acc  <= 64'sd0;
            mc     <= 32'sd0;
            metric <= 32'sd0;
            in_det      <= 1'b0;
            holdoff_end <= 48'd0;
            peak_metric <= 32'sd0;
            peak_sample <= 48'd0;
            peak_nc_re  <= 16'sd0;
            peak_nc_im  <= 16'sd0;
            div_start    <= 1'b0;
            cordic_start <= 1'b0;
            cordic_peak  <= 1'b0;
            s_axis_tready <= 1'b0;
            m_axis_tvalid <= 1'b0;
            m_axis_tdata  <= {`BOOTSTRAP_DETECTION_WIDTH{1'b0}};
            m_axis_tlast  <= 1'b0;
            mon_valid  <= 1'b0;
            mon_metric <= 32'd0;
            mon_cfo_hz <= 32'sd0;
        end else begin
            div_start    <= 1'b0;
            cordic_start <= 1'b0;
            mon_valid    <= 1'b0;

            case (state)
                ST_IDLE: begin
                    // The RAM write of x[u] happens on this handshake edge.
                    // tready is low here only on the first cycle after reset.
                    s_axis_tready <= 1'b1;
                    if (`AXI4S_FIRE(s_axis)) begin
                        s_axis_tready <= 1'b0;
                        x0_re  <= s_axis_tdata[31:16];
                        x0_im  <= s_axis_tdata[15:0];
                        rd_tap <= TAP_CA;
                        step   <= 6'd0;
                        state  <= ST_READ;
                    end
                end

                // Issue one tap address per cycle; each read lands a cycle
                // later in hist_q.
                ST_READ: begin
                    step <= step + 1'b1;
                    case (step)
                        6'd0: rd_tap <= TAP_CB;
                        6'd1: begin rd_tap <= TAP_DA; ca_re <= hist_q[31:16]; ca_im <= hist_q[15:0]; end
                        6'd2: begin rd_tap <= TAP_DB; cb_re <= hist_q[31:16]; cb_im <= hist_q[15:0]; end
                        6'd3: begin rd_tap <= TAP_EA; da_re <= hist_q[31:16]; da_im <= hist_q[15:0]; end
                        6'd4: begin rd_tap <= TAP_EB; db_re <= hist_q[31:16]; db_im <= hist_q[15:0]; end
                        6'd5: begin ea_re <= hist_q[31:16]; ea_im <= hist_q[15:0]; end
                        default: begin
                            eb_re <= hist_q[31:16];
                            eb_im <= hist_q[15:0];
                            term  <= 2'd0;
                            step  <= 6'd0;
                            state <= ST_TERM;
                        end
                    endcase
                end

                // One product per cycle: mul_a/mul_b are set for step s and
                // the product is consumed at step s + 1.
                ST_TERM: begin
                    step <= step + 1'b1;
                    case (step)
                        6'd0: begin mul_a <= op_a(ta_re); mul_b <= op_b(tb_re); end
                        6'd1: begin t_re <= mul_p64;          mul_a <= op_a(ta_im); mul_b <= op_b(tb_im); end
                        6'd2: begin t_re <= t_re + mul_p64;   mul_a <= op_a(ta_im); mul_b <= op_b(tb_re); end
                        6'd3: begin t_im <= mul_p64;          mul_a <= op_a(ta_re); mul_b <= op_b(tb_im); end
                        6'd4: begin t_im <= t_im - mul_p64;   mul_a <= op_a(ta_re); mul_b <= op_b(ta_re); end
                        6'd5: begin t_en <= mul_p64;          mul_a <= op_a(ta_im); mul_b <= op_b(ta_im); end
                        6'd6: begin t_en <= t_en + mul_p64;   mul_a <= op_a(tb_re); mul_b <= op_b(tb_re); end
                        6'd7: begin t_en <= t_en + mul_p64;   mul_a <= op_a(tb_im); mul_b <= op_b(tb_im); end
                        6'd8: begin
                            t_en <= t_en + mul_p64;
                            if (term[1]) begin
                                mul_a <= t_re[33:0];  // |t_re| <= 2^31
                                mul_b <= op_b(w_re);
                            end else begin
                                step  <= 6'd0;
                                state <= ST_APPLY;
                            end
                        end
                        6'd9:  begin r_re <= mul_p64;          mul_a <= t_im[33:0]; mul_b <= op_b(w_im); end
                        6'd10: begin r_re <= r_re - mul_p64;   mul_a <= t_re[33:0]; mul_b <= op_b(w_im); end
                        6'd11: begin r_im <= mul_p64;          mul_a <= t_im[33:0]; mul_b <= op_b(w_re); end
                        default: begin
                            r_im  <= r_im + mul_p64;
                            step  <= 6'd0;
                            state <= ST_APPLY;
                        end
                    endcase
                end

                ST_APPLY: begin
                    if (term_valid) case (term)
                        2'd0: begin
                            pc_re <= pc_re + t_re;
                            pc_im <= pc_im + t_im;
                            rc    <= rc + t_en;
                        end
                        2'd1: begin
                            pc_re <= pc_re - t_re;
                            pc_im <= pc_im - t_im;
                            rc    <= rc - t_en;
                        end
                        2'd2: begin
                            pb_re <= pb_re + (r_re >>> 15);
                            pb_im <= pb_im + (r_im >>> 15);
                            rb    <= rb + t_en;
                        end
                        default: begin
                            pb_re <= pb_re - (r_re >>> 15);
                            pb_im <= pb_im - (r_im >>> 15);
                            rb    <= rb - t_en;
                        end
                    endcase
                    term    <= term + 1'b1;
                    nco_out <= (term == 2'd2);  // w[u] for b_in, then w[u - WIN_B]
                    state   <= (term == 2'd3) ? ST_DIV : ST_TERM;
                end

                ST_DIV: begin
                    nco_out <= 1'b0;
                    if (step == 6'd0) begin
                        step <= 6'd1;
                        if (rc >= MIN_ENERGY && rb >= MIN_ENERGY) begin
                            neg_c_re  <= pc_re[63];
                            neg_c_im  <= pc_im[63];
                            neg_b_re  <= pb_re[63];
                            neg_b_im  <= pb_im[63];
                            div_start <= 1'b1;
                        end else begin
                            nc_re <= 16'sd0; nc_im <= 16'sd0;
                            nb_re <= 16'sd0; nb_im <= 16'sd0;
                            step  <= 6'd0;
                            state <= ST_METRIC;
                        end
                    end else if (div_done) begin
                        // All four start together with the same width.
                        nc_re <= signed_quotient(neg_c_re, q_c_re);
                        nc_im <= signed_quotient(neg_c_im, q_c_im);
                        nb_re <= signed_quotient(neg_b_re, q_b_re);
                        nb_im <= signed_quotient(neg_b_im, q_b_im);
                        step  <= 6'd0;
                        state <= ST_METRIC;
                    end
                end

                ST_METRIC: begin
                    step <= step + 1'b1;
                    case (step)
                        6'd0: begin mul_a <= op_a(nc_re); mul_b <= op_b(nc_re); end
                        6'd1: begin m_acc <= mul_p64;           mul_a <= op_a(nc_im); mul_b <= op_b(nc_im); end
                        6'd2: begin mc <= sq_shr[31:0]; mul_a <= op_a(nb_re); mul_b <= op_b(nb_re); end
                        6'd3: begin m_acc <= mul_p64;           mul_a <= op_a(nb_im); mul_b <= op_b(nb_im); end
                        6'd4: begin
                            mul_a <= {{2{mc[31]}}, mc};
                            mul_b <= sq_shr[17:0];  // m_B
                        end
                        default: begin
                            metric       <= prd_shr[31:0];
                            cordic_peak  <= 1'b0;
                            cordic_start <= 1'b1;
                            step         <= 6'd0;
                            state        <= ST_MON;
                        end
                    endcase
                end

                ST_MON: begin
                    if (step == 6'd0) begin
                        if (cordic_done) begin
                            mul_a <= FS_HZ;
                            mul_b <= op_b(cordic_angle);
                            step  <= 6'd1;
                        end
                    end else begin
                        mon_valid  <= 1'b1;
                        mon_metric <= metric;
                        mon_cfo_hz <= cfo_shr[31:0];
                        step       <= 6'd0;
                        state      <= ST_ARM;
                    end
                end

                ST_ARM: begin
                    if (stay_idle) begin
                        u             <= u + 48'd1;
                        s_axis_tready <= 1'b1;
                        state         <= ST_IDLE;
                    end else begin
                        in_det      <= 1'b1;
                        peak_metric <= peak_after;
                        if (take_peak) begin
                            peak_sample <= u;
                            peak_nc_re  <= nc_re;
                            peak_nc_im  <= nc_im;
                        end
                        mul_a <= {{2{peak_after[31]}}, peak_after};
                        mul_b <= FALL_Q15;
                        state <= ST_FALL;
                    end
                end

                ST_FALL: begin
                    if ($signed({{32{metric[31]}}, metric}) < prd_shr) begin
                        in_det <= 1'b0;
                        if (peak_sample >= PEAK_TO_START) begin
                            holdoff_end  <= peak_sample - PEAK_TO_START + HOLDOFF;
                            cordic_peak  <= 1'b1;
                            cordic_start <= 1'b1;
                            step         <= 6'd0;
                            state        <= ST_PEAK;
                        end else begin
                            u             <= u + 48'd1;
                            s_axis_tready <= 1'b1;
                            state         <= ST_IDLE;
                        end
                    end else begin
                        u             <= u + 48'd1;
                        s_axis_tready <= 1'b1;
                        state         <= ST_IDLE;
                    end
                end

                ST_PEAK: begin
                    if (step == 6'd0) begin
                        if (cordic_done) begin
                            mul_a <= FS_HZ;
                            mul_b <= op_b(cordic_angle);
                            step  <= 6'd1;
                        end
                    end else begin
                        m_axis_tdata <= {`BOOTSTRAP_DETECTION_WIDTH{1'b0}};
                        m_axis_tdata[`BOOTSTRAP_DETECTION_DETECTED_BIT] <= 1'b1;
                        m_axis_tdata[`BOOTSTRAP_DETECTION_SAMPLE_INDEX_HI:
                                     `BOOTSTRAP_DETECTION_SAMPLE_INDEX_LO] <= peak_sample - PEAK_TO_START;
                        m_axis_tdata[`BOOTSTRAP_DETECTION_CFO_HZ_HI:
                                     `BOOTSTRAP_DETECTION_CFO_HZ_LO] <= cfo_shr[31:0];
                        m_axis_tdata[`BOOTSTRAP_DETECTION_METRIC_HI:
                                     `BOOTSTRAP_DETECTION_METRIC_LO] <= peak_metric;
                        m_axis_tvalid <= 1'b1;
                        m_axis_tlast  <= 1'b1;
                        step          <= 6'd0;
                        state         <= ST_EMIT;
                    end
                end

                ST_EMIT: begin
                    if (m_axis_tready) begin
                        m_axis_tvalid <= 1'b0;
                        m_axis_tlast  <= 1'b0;
                        u             <= u + 48'd1;
                        s_axis_tready <= 1'b1;
                        state         <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

    // Unused by design: the golden model has no input framing; busy flags
    // are implied by the FSM waiting on done; the other dividers finish
    // with div_c_re; the CORDIC magnitude is not part of the metric; the
    // CFO product's and the >> 15 results' high bits are sign bits of
    // values known to fit their destinations.
    wire unused_ok = &{1'b0, s_axis_tlast, d_busy0, d_busy1, d_busy2, d_busy3, d_done1,
                       d_done2, d_done3, cordic_busy, cordic_mag, cfo_shr[51:32],
                       sq_shr[63:32], prd_shr[63:32], 1'b0};

endmodule
