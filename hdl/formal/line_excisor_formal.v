// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// line_excisor_formal.v — Formal harness for hdl/rtl/sync/line_excisor.v
//
// Main properties (data integrity vs ghost models):
//   * exactly one output per input, in order: each input is accepted
//     only once every earlier output has been, and each output only after
//     its input;
//   * the ring sample each output is computed from is exactly the input
//     accepted N samples earlier, or zero for the first N outputs (the
//     cleared ring standing in for the C++'s zero history). The ghost
//     records the inputs whose index is K mod 256 for a solver-chosen K,
//     shrunk to one data bit per rail (bit 0 of I and of Q): every ring
//     bit shares the same address and write enable, so any addressing,
//     ordering or write bug shows in those bits; the full width is checked
//     bit-exact in simulation;
//   * a frame is processed after exactly every N/2 inputs: never between
//     hops, never skipped.
// The line values themselves (window, FFTs, averages, marking, acc) are
// not proved: the multipliers and every RAM but the ring are cut, so
// they are free here, and they are checked bit-exact against
// lib/sync/line_excisor.cc in test_line_excisor.py.
//
// Supplementary: AXI4-S input/output only in their states, TLAST out 0,
// output stability while stalled; the frame report never exceeds the
// cap, and a capped frame reports exactly the cap.
//
// Assumptions: only that the first cycle is a reset. Every input is
// otherwise free each cycle (the threshold is latched at reset).
//
// Runs at line_excisor_bare.v's N = 8 with the multipliers and the
// non-ring RAMs cut and both FFTs replaced by free-timing stubs
// (fft_engine_stub.v; fft_engine.v is proved alone). The ring is mapped
// to registers so that an explicit invariant can state where each input
// sits (ring_ok, with the write-pointer, pending-write and read links that
// make it inductive); the ring check is conjoined with it and stated
// unconditionally, because prove_pdr.sh proves each assertion in its own
// cone with only that assertion as the inductive hypothesis. All
// assertions proved unbounded with ABC PDR (the slowest in under 3 min).
// PDR gives no cover; non-vacuity comes from the committed mutants in
// hdl/mutants, two of them caught here with bounded BMC (prove_pdr.sh
// --mutant): a hop every N/4 inputs, and a ring left uncleared at reset.
//
// Run: hdl/formal/run_formal.sh line_excisor

module line_excisor_formal (
    input wire clk,
    input wire rst
);

    localparam N = 8, HOP_BITS = 2, MAX_EXCISED = 2;
    localparam [4:0] ST_IDLE = 5'd1, ST_OUT = 5'd2, ST_EMIT = 5'd3, ST_A_FEED = 5'd4;

    // Free stimulus (no driver: the solver picks a new value every cycle).
    reg [15:0] cfg_threshold_q4;
    reg [31:0] s_axis_tdata;
    reg        s_axis_tvalid;
    reg        s_axis_tlast;
    reg        m_axis_tready;

    wire        cfg_threshold_invalid;
    wire        s_axis_tready;
    wire [31:0] m_axis_tdata;
    wire        m_axis_tvalid;
    wire        m_axis_tlast;
    wire        mon_valid;
    wire [7:0]  mon_excised;
    wire        mon_capped;

    // Exposed internal registers (see line_excisor.sby)
    wire [4:0]  state_p;
    wire [2:0]  step_p;
    wire [31:0] ring_q_p;
    wire        ring_we_p;
    wire [2:0]  pos_p, ring_addr_p;
    wire [31:0] ring_wd_p;
    wire [15:0] x_re_p, x_im_p;
    wire [31:0] rm_0_p;
    wire [31:0] rm_1_p;
    wire [31:0] rm_2_p;
    wire [31:0] rm_3_p;
    wire [31:0] rm_4_p;
    wire [31:0] rm_5_p;
    wire [31:0] rm_6_p;
    wire [31:0] rm_7_p;

    line_excisor_bare dut_top (
        .clk                   (clk),
        .rst                   (rst),
        .cfg_threshold_q4      (cfg_threshold_q4),
        .cfg_threshold_invalid (cfg_threshold_invalid),
        .s_axis_tdata          (s_axis_tdata),
        .s_axis_tvalid         (s_axis_tvalid),
        .s_axis_tready         (s_axis_tready),
        .s_axis_tlast          (s_axis_tlast),
        .m_axis_tdata          (m_axis_tdata),
        .m_axis_tvalid         (m_axis_tvalid),
        .m_axis_tready         (m_axis_tready),
        .m_axis_tlast          (m_axis_tlast),
        .mon_valid             (mon_valid),
        .mon_excised           (mon_excised),
        .mon_capped            (mon_capped),
        .\dut.state            (state_p),
        .\dut.step             (step_p),
        .\dut.ring_q           (ring_q_p),
        .\dut.ring_we          (ring_we_p),
        .\dut.pos              (pos_p),
        .\dut.ring_addr        (ring_addr_p),
        .\dut.ring_wd          (ring_wd_p),
        .\dut.x_re             (x_re_p),
        .\dut.x_im             (x_im_p),
        .\dut.ring_mem[0]     (rm_0_p),
        .\dut.ring_mem[1]     (rm_1_p),
        .\dut.ring_mem[2]     (rm_2_p),
        .\dut.ring_mem[3]     (rm_3_p),
        .\dut.ring_mem[4]     (rm_4_p),
        .\dut.ring_mem[5]     (rm_5_p),
        .\dut.ring_mem[6]     (rm_6_p),
        .\dut.ring_mem[7]     (rm_7_p)
    );

    reg past_valid;
    initial past_valid = 1'b0;
    always @(posedge clk) past_valid <= 1'b1;

    always @(*) begin
        if (!past_valid) begin
            assume (rst);
        end
    end

    //--------------------------------------------------------------------
    // Ghost model
    //--------------------------------------------------------------------
    (* anyconst *) reg [7:0] g_k;

    wire       in_fire  = s_axis_tvalid && s_axis_tready;
    wire       out_fire = m_axis_tvalid && m_axis_tready;
    reg  [7:0] g_in, g_out;  // accepted, mod 256
    reg  [7:0] g_sat;        // inputs accepted, saturating at 255
    reg  [1:0] g_last;       // the latest input, bit 0 of I and Q
    reg        g_have;
    reg [1:0]  g_data;       // latest input with index == g_k (mod 256), bit 0 of I and Q

    always @(posedge clk) begin
        if (rst) begin
            g_in   <= 8'd0;
            g_out  <= 8'd0;
            g_sat  <= 8'd0;
            g_have <= 1'b0;
        end else begin
            if (in_fire) begin
                g_in  <= g_in + 8'd1;
                g_sat <= (g_sat == 8'd255) ? g_sat : g_sat + 8'd1;
                g_last <= {s_axis_tdata[16], s_axis_tdata[0]};
                if (g_in == g_k) begin
                    g_have <= 1'b1;
                    g_data <= {s_axis_tdata[16], s_axis_tdata[0]};
                end
            end
            if (out_fire)
                g_out <= g_out + 8'd1;
        end
    end

    reg       prev_rst;
    reg [4:0] prev_state;
    reg       prev_m_stall;
    reg [31:0] prev_m_tdata;

    always @(posedge clk) begin
        prev_rst     <= rst;
        prev_state   <= state_p;
        prev_m_stall <= m_axis_tvalid && !m_axis_tready;
        prev_m_tdata <= m_axis_tdata;
    end

    // The output being computed is for input u = g_in - 1, from ring slot
    // u mod N, which holds input u - N (or the cleared zero when u < N).
    wire [7:0] u_idx = g_in - 8'd1;
    wire       computing = (state_p == ST_OUT) && (step_p == 3'd1);

    // Invariant (inductive strengthening): input K is written to ring
    // slot K mod N one cycle after its ST_OUT (ring_we is registered) and
    // stays until input K + N's write lands; meanwhile the slot holds the
    // ghost's bits. Conjoined with the ring check: prove_pdr.sh proves
    // every assertion in its own cone, where no other assertion can serve
    // as a lemma.
    function [1:0] slot_bits;
        input [2:0] a;
        begin
            case (a)
                3'd0: slot_bits = {rm_0_p[16], rm_0_p[0]};
                3'd1: slot_bits = {rm_1_p[16], rm_1_p[0]};
                3'd2: slot_bits = {rm_2_p[16], rm_2_p[0]};
                3'd3: slot_bits = {rm_3_p[16], rm_3_p[0]};
                3'd4: slot_bits = {rm_4_p[16], rm_4_p[0]};
                3'd5: slot_bits = {rm_5_p[16], rm_5_p[0]};
                3'd6: slot_bits = {rm_6_p[16], rm_6_p[0]};
                3'd7: slot_bits = {rm_7_p[16], rm_7_p[0]};
                default: slot_bits = 2'b00;
            endcase
        end
    endfunction

    reg [1:0] g_slot;
    always @(*) begin
        case (g_k[2:0])
            3'd0: g_slot = {rm_0_p[16], rm_0_p[0]};
            3'd1: g_slot = {rm_1_p[16], rm_1_p[0]};
            3'd2: g_slot = {rm_2_p[16], rm_2_p[0]};
            3'd3: g_slot = {rm_3_p[16], rm_3_p[0]};
            3'd4: g_slot = {rm_4_p[16], rm_4_p[0]};
            3'd5: g_slot = {rm_5_p[16], rm_5_p[0]};
            3'd6: g_slot = {rm_6_p[16], rm_6_p[0]};
            3'd7: g_slot = {rm_7_p[16], rm_7_p[0]};
            default: g_slot = 2'b00;
        endcase
    end
    wire [7:0] g_age    = g_in - g_k;
    wire       pending  = (state_p == ST_OUT) || ring_we_p;  // latest input not yet written
    wire       in_slot  = g_have && ((g_age == 8'd1 && !pending) ||
                                     (g_age >= 8'd2 && g_age <= N) ||
                                     (g_age == N + 1 && pending));
    // The links from the ghost to that slot, so that the conjunction is
    // inductive: the write pointer tracks the input count, a pending write
    // carries the latest input to its slot, and the ST_OUT read returns
    // the slot at pos.
    wire [2:0] g_now    = g_in[2:0];
    wire       pos_ok   = (state_p == ST_OUT) ? (pos_p == g_now - 3'd1) : (pos_p == g_now);
    wire       wr_ok    = !(g_sat != 8'd0 && (state_p == ST_OUT || ring_we_p)) ||
                          (ring_addr_p == g_now - 3'd1 &&
                           (state_p == ST_OUT ? {x_re_p[0], x_im_p[0]}
                                              : {ring_wd_p[16], ring_wd_p[0]}) == g_last);
    wire       last_ok  = !(g_have && g_age == 8'd1) || (g_last == g_data);
    wire       rq_ok    = !computing || ({ring_q_p[16], ring_q_p[0]} == slot_bits(pos_p));
    wire       ring_ok  = (!in_slot || (g_slot == g_data)) && pos_ok && wr_ok && last_ok && rq_ok;

    always @(*) begin
        if (past_valid && !rst) begin
            if (in_fire)  assert (g_out == g_in);
            if (out_fire) assert (g_out + 8'd1 == g_in);

            // Stated unconditionally: the conjoined invariant is then PDR's
            // inductive hypothesis in every state, not only when computing.
            assert (!(computing && g_sat <= N) || {ring_q_p[16], ring_q_p[0]} == 2'b00);
            assert (ring_ok && (!(computing && g_sat > N && u_idx - N == g_k && g_have) ||
                                {ring_q_p[16], ring_q_p[0]} == g_data));

            assert (ring_ok);
            if (s_axis_tready) assert (state_p == ST_IDLE);
            if (m_axis_tvalid) assert (state_p == ST_EMIT);
            assert (!m_axis_tlast);
            assert (!(s_axis_tready && m_axis_tvalid));

            if (mon_valid) begin
                assert (mon_excised <= MAX_EXCISED);
                if (mon_capped) assert (mon_excised == MAX_EXCISED);
            end
        end
    end

    always @(posedge clk) begin
        if (past_valid && !rst && !prev_rst) begin
            // A frame starts exactly at a hop (N/2 inputs since the last).
            if (state_p == ST_A_FEED && prev_state != ST_A_FEED)
                assert (g_in[HOP_BITS-1:0] == 0 && g_sat != 8'd0);
            if (prev_state == ST_EMIT && state_p == ST_IDLE)
                assert (g_in[HOP_BITS-1:0] != 0);

            if (prev_m_stall) begin
                assert (m_axis_tvalid);
                assert (m_axis_tdata == prev_m_tdata);
            end
        end
    end

endmodule
