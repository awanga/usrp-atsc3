// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// bootstrap_detector_formal.v — Formal harness for
// hdl/rtl/sync/bootstrap_detector.v
//
// Main properties (data integrity vs ghost models):
//   * the sample counter u, the source of every reported index, equals a
//     ghost count of accepted beats (compared mod 256, which still
//     catches any skipped or repeated count), and each accepted beat
//     produces exactly one monitor update before the next is accepted;
//   * every history tap the correlators read for sample u, with u >= TAP,
//     holds exactly the beat accepted TAP samples earlier (the ghost
//     records the beats whose index is K mod 256 for a solver-chosen K).
//     Shrunk to one data bit per rail (bit 0 of I and of Q): every RAM
//     bit shares the same address and write enable, so any addressing,
//     ordering or write bug shows in those bits, and with the multipliers
//     cut the other 30 bits of each entry leave the cone of influence.
//     The full width is checked bit-exact in simulation.
//     Taps with u < TAP read stale RAM; the RTL leaves their terms out,
//     which test_bootstrap_detector.py checks bit-exact from sample 0.
// The correlator, metric and CFO values are not proved: there is no
// tractable independent formal oracle for them (and the multipliers are
// cut), so they are checked bit-exact against
// lib/sync/bootstrap_detector.cc in test_bootstrap_detector.py.
//
// Supplementary: FSM legality; the P/R divides start only when both
// energies are at or above the near-silence floor (so never by zero);
// arming only at or past the holdoff; a reported index is the peak
// minus PEAK_TO_START, never from a peak before it, and restarts the
// holdoff from it; AXI4-S input/output exclusivity, TLAST on the status
// word and output stability while stalled.
//
// Assumptions: only that the first cycle is a reset. Every input is
// otherwise free each cycle (the threshold is read live by the RTL, so
// it needs no stability assumption).
//
// Runs at the bootstrap_detector_bare.v sizes with the multipliers cut
// and the dividers and CORDIC replaced by free-result, free-latency stubs
// (bootstrap_detector_stubs.v; both cores are proved alone). The history
// RAM is mapped to registers so that an explicit invariant (ram_ok) can
// state where each beat sits, with the counter and read-pipeline links
// that make it inductive; each tap check is conjoined with it and stated
// unconditionally, because prove_pdr.sh proves each assertion in its own
// cone with only that assertion as the inductive hypothesis. All
// assertions proved unbounded (ABC PDR, the slowest about 17 min; the
// arming check by 3-induction). PDR gives no cover, and a detection is
// hundreds of cycles deep even with the stubs, so non-vacuity comes from
// the committed mutants in hdl/mutants: a report from a truncated peak
// is caught here with bounded BMC (prove_pdr.sh --mutant); the others
// are killed in simulation.
//
// Run: hdl/formal/run_formal.sh bootstrap_detector

`include "status_words.vh"

module bootstrap_detector_formal (
    input wire clk,
    input wire rst
);

    // bootstrap_detector_bare.v's sizes
    localparam LAG_C = 4, LAG_B = 2, WIN_C = 3, WIN_B = 2;
    localparam PEAK_TO_START = 3, HOLDOFF = 8, HIST = 16;
    localparam [7:0] TAP_CA = LAG_B, TAP_CB = LAG_B + LAG_C, TAP_DA = WIN_C + LAG_B,
                     TAP_DB = WIN_C + LAG_B + LAG_C, TAP_EA = WIN_B, TAP_EB = WIN_B + LAG_B;

    localparam [3:0] ST_IDLE = 4'd1, ST_READ = 4'd2, ST_TERM = 4'd3, ST_EMIT = 4'd11;
    localparam signed [63:0] MIN_ENERGY = 64'sd65536;

    // Free stimulus (no driver: the solver picks a new value every cycle).
    reg signed [15:0] cfg_threshold_q15;
    reg [31:0]        s_axis_tdata;
    reg               s_axis_tvalid;
    reg               s_axis_tlast;
    reg               m_axis_tready;

    wire                                  s_axis_tready;
    wire [`BOOTSTRAP_DETECTION_WIDTH-1:0] m_axis_tdata;
    wire                                  m_axis_tvalid;
    wire                                  m_axis_tlast;
    wire                                  mon_valid;
    wire [31:0]                           mon_metric;
    wire signed [31:0]                    mon_cfo_hz;

    // Exposed internal registers (see bootstrap_detector.sby)
    wire [3:0]         state_p;
    wire [5:0]         step_p;
    wire [1:0]         term_p;
    wire [47:0]        u_p;
    wire [31:0] hm_0_p;
    wire [31:0] hm_1_p;
    wire [31:0] hm_2_p;
    wire [31:0] hm_3_p;
    wire [31:0] hm_4_p;
    wire [31:0] hm_5_p;
    wire [31:0] hm_6_p;
    wire [31:0] hm_7_p;
    wire [31:0] hm_8_p;
    wire [31:0] hm_9_p;
    wire [31:0] hm_10_p;
    wire [31:0] hm_11_p;
    wire [31:0] hm_12_p;
    wire [31:0] hm_13_p;
    wire [31:0] hm_14_p;
    wire [31:0] hm_15_p;
    wire [31:0]        hist_q_p;
    wire [3:0]         rd_tap_p;
    wire               in_det_p;
    wire [47:0]        holdoff_end_p;
    wire [47:0]        peak_sample_p;
    wire               div_start_p;
    wire signed [63:0] rc_p, rb_p;
    wire signed [15:0] ca_re_p, ca_im_p, cb_re_p, cb_im_p, da_re_p, da_im_p;
    wire signed [15:0] db_re_p, db_im_p, ea_re_p, ea_im_p, eb_re_p, eb_im_p;

    bootstrap_detector_bare dut_top (
        .clk               (clk),
        .rst               (rst),
        .cfg_threshold_q15 (cfg_threshold_q15),
        .s_axis_tdata      (s_axis_tdata),
        .s_axis_tvalid     (s_axis_tvalid),
        .s_axis_tready     (s_axis_tready),
        .s_axis_tlast      (s_axis_tlast),
        .m_axis_tdata      (m_axis_tdata),
        .m_axis_tvalid     (m_axis_tvalid),
        .m_axis_tready     (m_axis_tready),
        .m_axis_tlast      (m_axis_tlast),
        .mon_valid         (mon_valid),
        .mon_metric        (mon_metric),
        .mon_cfo_hz        (mon_cfo_hz),
        .\dut.state        (state_p),
        .\dut.step         (step_p),
        .\dut.term         (term_p),
        .\dut.u            (u_p),
        .\dut.in_det       (in_det_p),
        .\dut.holdoff_end  (holdoff_end_p),
        .\dut.peak_sample  (peak_sample_p),
        .\dut.div_start    (div_start_p),
        .\dut.rc           (rc_p),
        .\dut.rb           (rb_p),
        .\dut.ca_re (ca_re_p), .\dut.ca_im (ca_im_p),
        .\dut.cb_re (cb_re_p), .\dut.cb_im (cb_im_p),
        .\dut.da_re (da_re_p), .\dut.da_im (da_im_p),
        .\dut.db_re (db_re_p), .\dut.db_im (db_im_p),
        .\dut.ea_re (ea_re_p), .\dut.ea_im (ea_im_p),
        .\dut.eb_re (eb_re_p), .\dut.eb_im (eb_im_p),
        .\dut.hist_q (hist_q_p), .\dut.rd_tap (rd_tap_p),
        .\dut.hist_mem[0] (hm_0_p),
        .\dut.hist_mem[1] (hm_1_p),
        .\dut.hist_mem[2] (hm_2_p),
        .\dut.hist_mem[3] (hm_3_p),
        .\dut.hist_mem[4] (hm_4_p),
        .\dut.hist_mem[5] (hm_5_p),
        .\dut.hist_mem[6] (hm_6_p),
        .\dut.hist_mem[7] (hm_7_p),
        .\dut.hist_mem[8] (hm_8_p),
        .\dut.hist_mem[9] (hm_9_p),
        .\dut.hist_mem[10] (hm_10_p),
        .\dut.hist_mem[11] (hm_11_p),
        .\dut.hist_mem[12] (hm_12_p),
        .\dut.hist_mem[13] (hm_13_p),
        .\dut.hist_mem[14] (hm_14_p),
        .\dut.hist_mem[15] (hm_15_p)
    );

    reg past_valid;
    initial past_valid = 1'b0;
    always @(posedge clk) past_valid <= 1'b1;

    // Reset on the first cycle; free thereafter.
    always @(*) begin
        if (!past_valid) begin
            assume (rst);
        end
    end

    //--------------------------------------------------------------------
    // Ghost model: beat count, monitor debt, and the beats at index K
    //--------------------------------------------------------------------
    (* anyconst *) reg [7:0] g_k;

    wire       in_fire = s_axis_tvalid && s_axis_tready;
    reg  [7:0] g_count;  // beats accepted, mod 256
    reg  [7:0] g_sat;    // beats accepted, saturating at 255
    reg        g_mon_owed;
    reg        g_have;   // a beat with index == g_k (mod 256) was accepted
    reg [1:0]  g_data;   // the latest such beat, bit 0 of I and of Q

    always @(posedge clk) begin
        if (rst) begin
            g_count    <= 8'd0;
            g_sat      <= 8'd0;
            g_mon_owed <= 1'b0;
            g_have     <= 1'b0;
        end else begin
            if (in_fire) begin
                g_count    <= g_count + 8'd1;
                g_sat      <= (g_sat == 8'd255) ? g_sat : g_sat + 8'd1;
                g_mon_owed <= 1'b1;
                if (g_count == g_k) begin
                    g_have <= 1'b1;
                    g_data <= {s_axis_tdata[16], s_axis_tdata[0]};
                end
            end else if (mon_valid) begin
                g_mon_owed <= 1'b0;
            end
        end
    end

    // The tap at distance t back from sample u (whose beat makes the
    // ghost count u + 1) is the beat at index u - t when u >= t. That is
    // at most HIST-1 < 256 back, so the latest index == g_k beat is it.
    function tap_ok;
        input [7:0]  t;
        input [31:0] tap;
        begin
            if (g_sat > t && u_p[7:0] - t == g_k && g_have)
                tap_ok = ({tap[16], tap[0]} == g_data);
            else
                tap_ok = 1'b1;
        end
    endfunction

    // Invariant (inductive strengthening): beat K sits in RAM slot K mod
    // HIST from its accepting edge until beat K + HIST overwrites it, so
    // while 1 <= g_count - K <= HIST the slot holds the ghost's bits. Each
    // tap assertion is conjoined with it: prove_pdr.sh proves every
    // assertion in its own cone, where no other assertion can serve as a
    // lemma.
    reg [1:0] g_slot;
    always @(*) begin
        case (g_k[3:0])
            4'd0: g_slot = {hm_0_p[16], hm_0_p[0]};
            4'd1: g_slot = {hm_1_p[16], hm_1_p[0]};
            4'd2: g_slot = {hm_2_p[16], hm_2_p[0]};
            4'd3: g_slot = {hm_3_p[16], hm_3_p[0]};
            4'd4: g_slot = {hm_4_p[16], hm_4_p[0]};
            4'd5: g_slot = {hm_5_p[16], hm_5_p[0]};
            4'd6: g_slot = {hm_6_p[16], hm_6_p[0]};
            4'd7: g_slot = {hm_7_p[16], hm_7_p[0]};
            4'd8: g_slot = {hm_8_p[16], hm_8_p[0]};
            4'd9: g_slot = {hm_9_p[16], hm_9_p[0]};
            4'd10: g_slot = {hm_10_p[16], hm_10_p[0]};
            4'd11: g_slot = {hm_11_p[16], hm_11_p[0]};
            4'd12: g_slot = {hm_12_p[16], hm_12_p[0]};
            4'd13: g_slot = {hm_13_p[16], hm_13_p[0]};
            4'd14: g_slot = {hm_14_p[16], hm_14_p[0]};
            4'd15: g_slot = {hm_15_p[16], hm_15_p[0]};
            default: g_slot = 2'b00;
        endcase
    end
    wire [7:0] g_age  = g_count - g_k;
    wire       slot_ok = !(g_have && g_age >= 8'd1 && g_age <= HIST) || (g_slot == g_data);

    // The links that make the conjunction inductive: beats are written to
    // slot u mod HIST with u tracking the ghost count (and only in idle),
    // and during ST_READ the read pipeline (hist_q, then each tap
    // register) holds the RAM slot at u - TAP for the tap of each step.
    function [1:0] slot_bits;
        input [3:0] a;
        begin
            case (a)
                4'd0: slot_bits = {hm_0_p[16], hm_0_p[0]};
                4'd1: slot_bits = {hm_1_p[16], hm_1_p[0]};
                4'd2: slot_bits = {hm_2_p[16], hm_2_p[0]};
                4'd3: slot_bits = {hm_3_p[16], hm_3_p[0]};
                4'd4: slot_bits = {hm_4_p[16], hm_4_p[0]};
                4'd5: slot_bits = {hm_5_p[16], hm_5_p[0]};
                4'd6: slot_bits = {hm_6_p[16], hm_6_p[0]};
                4'd7: slot_bits = {hm_7_p[16], hm_7_p[0]};
                4'd8: slot_bits = {hm_8_p[16], hm_8_p[0]};
                4'd9: slot_bits = {hm_9_p[16], hm_9_p[0]};
                4'd10: slot_bits = {hm_10_p[16], hm_10_p[0]};
                4'd11: slot_bits = {hm_11_p[16], hm_11_p[0]};
                4'd12: slot_bits = {hm_12_p[16], hm_12_p[0]};
                4'd13: slot_bits = {hm_13_p[16], hm_13_p[0]};
                4'd14: slot_bits = {hm_14_p[16], hm_14_p[0]};
                4'd15: slot_bits = {hm_15_p[16], hm_15_p[0]};
                default: slot_bits = 2'b00;
            endcase
        end
    endfunction
    function [3:0] tap_of_step;  // the tap rd_tap holds at READ step s
        input [5:0] s;
        begin
            case (s)
                6'd0: tap_of_step = TAP_CA[3:0];
                6'd1: tap_of_step = TAP_CB[3:0];
                6'd2: tap_of_step = TAP_DA[3:0];
                6'd3: tap_of_step = TAP_DB[3:0];
                6'd4: tap_of_step = TAP_EA[3:0];
                default: tap_of_step = TAP_EB[3:0];
            endcase
        end
    endfunction
    function reg_ok;  // tap register bits match the slot at u - t
        input [7:0]  t;
        input [31:0] r;
        begin
            reg_ok = ({r[16], r[0]} == slot_bits(u_p[3:0] - t[3:0]));
        end
    endfunction
    wire u_ok   = (state_p == ST_IDLE) ? (u_p[7:0] == g_count) : (u_p[7:0] == g_count - 8'd1);
    wire in_read = (state_p == ST_READ);
    wire read_ok = !in_read ||
        ((step_p > 6'd6 || rd_tap_p == tap_of_step(step_p)) &&
         (step_p == 6'd0 ||
          {hist_q_p[16], hist_q_p[0]} == slot_bits(u_p[3:0] - tap_of_step(step_p - 6'd1))) &&
         (step_p < 6'd2 || reg_ok(TAP_CA, {ca_re_p, ca_im_p})) &&
         (step_p < 6'd3 || reg_ok(TAP_CB, {cb_re_p, cb_im_p})) &&
         (step_p < 6'd4 || reg_ok(TAP_DA, {da_re_p, da_im_p})) &&
         (step_p < 6'd5 || reg_ok(TAP_DB, {db_re_p, db_im_p})) &&
         (step_p < 6'd6 || reg_ok(TAP_EA, {ea_re_p, ea_im_p})) &&
         step_p <= 6'd6);
    wire taps_loaded = (state_p == ST_TERM) && (step_p == 6'd0) && (term_p == 2'd0);
    // ...and at the check point, the cycle after ST_READ, every tap
    // register holds its slot.
    wire loaded_ok = !taps_loaded ||
        (reg_ok(TAP_CA, {ca_re_p, ca_im_p}) && reg_ok(TAP_CB, {cb_re_p, cb_im_p}) &&
         reg_ok(TAP_DA, {da_re_p, da_im_p}) && reg_ok(TAP_DB, {db_re_p, db_im_p}) &&
         reg_ok(TAP_EA, {ea_re_p, ea_im_p}) && reg_ok(TAP_EB, {eb_re_p, eb_im_p}));
    wire ram_ok = slot_ok && u_ok && read_ok && loaded_ok &&
                  (!s_axis_tready || state_p == ST_IDLE);


    always @(*) begin
        if (past_valid && !rst) begin
            // u advances when the sample's processing ends, back to idle.
            if (state_p == ST_IDLE)
                assert (u_p[7:0] == g_count);
            else
                assert (u_p[7:0] == g_count - 8'd1);

            // One monitor update per beat, before the next beat.
            if (in_fire) assert (!g_mon_owed);
            if (mon_valid) assert (g_mon_owed);

            // Stated unconditionally: the conjoined invariant is then PDR's
            // inductive hypothesis in every state, not only at the check.
            assert (ram_ok && (!taps_loaded || tap_ok(TAP_CA, {ca_re_p, ca_im_p})));
            assert (ram_ok && (!taps_loaded || tap_ok(TAP_CB, {cb_re_p, cb_im_p})));
            assert (ram_ok && (!taps_loaded || tap_ok(TAP_DA, {da_re_p, da_im_p})));
            assert (ram_ok && (!taps_loaded || tap_ok(TAP_DB, {db_re_p, db_im_p})));
            assert (ram_ok && (!taps_loaded || tap_ok(TAP_EA, {ea_re_p, ea_im_p})));
            assert (ram_ok && (!taps_loaded || tap_ok(TAP_EB, {eb_re_p, eb_im_p})));
            assert (ram_ok);
        end
    end

    //--------------------------------------------------------------------
    // Supplementary checks
    //--------------------------------------------------------------------
    reg                                  prev_rst;
    reg                                  prev_in_det;
    reg                                  prev_m_stall;
    reg [`BOOTSTRAP_DETECTION_WIDTH-1:0] prev_m_tdata;

    always @(posedge clk) begin
        prev_rst     <= rst;
        prev_in_det  <= in_det_p;
        prev_m_stall <= m_axis_tvalid && !m_axis_tready;
        prev_m_tdata <= m_axis_tdata;
    end

    wire [47:0] det_index = m_axis_tdata[`BOOTSTRAP_DETECTION_SAMPLE_INDEX_HI:
                                         `BOOTSTRAP_DETECTION_SAMPLE_INDEX_LO];

    always @(posedge clk) begin
        if (past_valid && !rst) begin
            assert (state_p <= ST_EMIT);

            // Both energies are at or above the floor whenever the P/R
            // divides start, so no divisor is ever zero.
            if (div_start_p) begin
                assert (rc_p >= MIN_ENERGY);
                assert (rb_p >= MIN_ENERGY);
            end

            // Arming (in_det rising) only at or past the holdoff; neither
            // u nor holdoff_end moves on the arming edge.
            if (in_det_p && !prev_in_det && !prev_rst) begin
                assert (u_p >= holdoff_end_p);
            end

            // Input is accepted only when idle; a detection is presented
            // only from ST_EMIT, carries TLAST, comes from a peak at or
            // past PEAK_TO_START, and restarts the holdoff from its index.
            if (s_axis_tready) begin
                assert (state_p == ST_IDLE);
            end
            if (m_axis_tvalid) begin
                assert (state_p == ST_EMIT);
                assert (m_axis_tlast);
                assert (m_axis_tdata[`BOOTSTRAP_DETECTION_DETECTED_BIT]);
                assert (peak_sample_p >= PEAK_TO_START);
                assert (det_index == peak_sample_p - PEAK_TO_START);
                assert (holdoff_end_p == det_index + HOLDOFF);
                assert (!in_det_p);
            end
            assert (!(s_axis_tready && m_axis_tvalid));

            // AXI4-S master: once presented, a status word is held stable
            // until accepted. Gated on !prev_rst: the shadow registers
            // sample the DUT's outputs on the reset cycle.
            if (prev_m_stall && !prev_rst) begin
                assert (m_axis_tvalid);
                assert (m_axis_tdata == prev_m_tdata);
            end
        end
    end

endmodule
