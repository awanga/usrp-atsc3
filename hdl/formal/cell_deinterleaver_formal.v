// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// cell_deinterleaver_formal.v — Formal harness for cell_deinterleaver
//
// Main property (framing vs a ghost FEC Block model): with a valid Ncells
// each FEC Block takes exactly Ncells input beats, then emits exactly
// Ncells output beats with TLAST on the last and only the last, accepting
// nothing while emitting; the first FEC Block of a TI Block (TUSER) uses
// P(0) = 0 (7.1.5.2: the bit reversal of k = 0); P(r) and every write and
// read address are below Ncells. With an invalid Ncells the block is a
// wire: TDATA, TVALID, TLAST forward and TREADY back. Supplementary:
// latched Ncells and its flag (1025..32768), reset, output stability.
//
// Not proved here: that L_r is a permutation and P(r) beyond r = 0. Nd is
// 11..15 by Ncells, so the generators cannot be shrunk;
// test_cell_deinterleaver.py checks every output cell bit-exact against
// lib/ofdm/cell_deinterleaver.cc for one size per Nd over several FEC
// Blocks per TI Block.
//
// Assumptions, each encoding a caller contract:
//   - cfg_num_cells is stable while not in reset (latched at reset).
//   - The first cycle is a reset.
//   - AXI4-S producer rule: an offered beat is held until accepted; the
//     ghost samples TUSER on the FEC Block's first beat.
//
// Depth 20 k-induction (unbounded). Covered: a FEC Block's first cell
// taken, and a bypassed beat. A whole FEC Block (at least 1025 cells) is
// beyond BMC reach, so non-vacuity of the output framing comes from the
// committed mutants in hdl/mutants and the sims.
//
// Run: hdl/formal/run_formal.sh cell_deinterleaver

module cell_deinterleaver_formal (
    input wire clk,
    input wire rst
);

    localparam [2:0] ST_IDLE = 3'd0, ST_SHIFT = 3'd1, ST_IN = 3'd2, ST_OUT_ADDR = 3'd3,
                     ST_OUT_RD = 3'd4, ST_OUT_HOLD = 3'd5;

    (* anyseq *) reg [15:0] cfg_num_cells;
    (* anyseq *) reg [0:0]  s_axis_tdata;
    (* anyseq *) reg        s_axis_tvalid;
    (* anyseq *) reg        s_axis_tlast;
    (* anyseq *) reg        s_axis_tuser;
    (* anyseq *) reg        m_axis_tready;

    wire        cfg_num_cells_invalid;
    wire        s_axis_tready, m_axis_tvalid, m_axis_tlast;
    wire [0:0]  m_axis_tdata;

    wire [2:0]  state_p;
    wire [15:0] ncells_p, q_p;
    wire [14:0] h_p, rd_addr_p, shift_p, k_p;
    wire        h_ok_p, bypass_p;

    cell_deinterleaver_bare dut_top (
        .clk(clk), .rst(rst),
        .cfg_num_cells(cfg_num_cells), .cfg_num_cells_invalid(cfg_num_cells_invalid),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .s_axis_tlast(s_axis_tlast),
        .s_axis_tuser(s_axis_tuser),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready), .m_axis_tlast(m_axis_tlast),
        .\dut.state (state_p), .\dut.ncells (ncells_p), .\dut.q (q_p), .\dut.h (h_p),
        .\dut.h_ok (h_ok_p), .\dut.rd_addr (rd_addr_p), .\dut.shift (shift_p),
        .\dut.bypass (bypass_p), .\dut.k (k_p)
    );

    reg past_valid = 1'b0;
    always @(posedge clk) past_valid <= 1'b1;
    always @(*) if (!past_valid) assume (rst);

    reg        prev_rst;
    reg [15:0] prev_cfg;
    reg        prev_s_valid, prev_s_ready, prev_s_last, prev_s_user;
    reg [0:0]  prev_s_data;
    reg        prev_m_valid, prev_m_ready, prev_m_last;
    reg [0:0]  prev_m_data;
    reg        prev_cfg_invalid;
    always @(posedge clk) begin
        prev_rst         <= rst;
        prev_cfg         <= cfg_num_cells;
        prev_s_valid     <= s_axis_tvalid;
        prev_s_ready     <= s_axis_tready;
        prev_s_last      <= s_axis_tlast;
        prev_s_user      <= s_axis_tuser;
        prev_s_data      <= s_axis_tdata;
        prev_m_valid     <= m_axis_tvalid;
        prev_m_ready     <= m_axis_tready;
        prev_m_last      <= m_axis_tlast;
        prev_m_data      <= m_axis_tdata;
        prev_cfg_invalid <= cfg_num_cells_invalid;
    end

    always @(*) begin
        if (past_valid && !rst && !prev_rst) begin
            assume (cfg_num_cells == prev_cfg);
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
    // Ghost FEC Block: phase 0 idle, 1 taking cells, 2 emitting.
    //--------------------------------------------------------------------
    reg [1:0]  g_phase = 2'd0;
    reg [15:0] g_in = 16'd0, g_out = 16'd0;
    reg        g_first = 1'b0;
    always @(posedge clk) begin
        if (rst || bypass_p) begin
            g_phase <= 2'd0;
        end else begin
            case (g_phase)
                2'd0: if (s_axis_tvalid) begin
                    g_phase <= 2'd1;
                    g_first <= s_axis_tuser;
                    g_in    <= 16'd0;
                    g_out   <= 16'd0;
                end
                2'd1: if (in_fire) begin
                    g_in <= g_in + 16'd1;
                    if (g_in + 16'd1 == ncells_p) g_phase <= 2'd2;
                end
                default: if (out_fire) begin
                    g_out <= g_out + 16'd1;
                    if (g_out + 16'd1 == ncells_p) g_phase <= 2'd0;
                end
            endcase
        end
    end

    wire dut_out = (state_p == ST_OUT_ADDR) || (state_p == ST_OUT_RD) ||
                   (state_p == ST_OUT_HOLD);

    always @(*) begin
        if (past_valid && !rst) begin
            assert (state_p <= ST_OUT_HOLD);
            assert (bypass_p == cfg_num_cells_invalid);
            if (bypass_p) begin
                assert (m_axis_tvalid == s_axis_tvalid && m_axis_tdata == s_axis_tdata &&
                        m_axis_tlast == s_axis_tlast && s_axis_tready == m_axis_tready);
                assert (state_p == ST_IDLE);
            end else begin
                assert (ncells_p > 16'd1024 && ncells_p <= 16'd32768);
                assert ((g_phase == 2'd0) == (state_p == ST_IDLE));
                assert ((g_phase == 2'd1) == (state_p == ST_SHIFT || state_p == ST_IN));
                assert ((g_phase == 2'd2) == dut_out);
                if (g_phase == 2'd1) begin
                    assert (g_in < ncells_p);
                    if (state_p == ST_IN) assert (q_p == g_in);
                    if (state_p == ST_SHIFT) assert (g_in == 16'd0);
                    assert (g_out == 16'd0);
                end
                if (g_phase == 2'd2) begin
                    assert (g_out < ncells_p && q_p == g_out);
                    if (state_p == ST_OUT_HOLD) begin
                        assert (m_axis_tvalid && m_axis_tlast == (q_p == ncells_p - 16'd1));
                    end
                    if (out_fire) assert (m_axis_tlast == (g_out + 16'd1 == ncells_p));
                end
                assert (!(in_fire && g_phase != 2'd1));
                assert (!(m_axis_tvalid && g_phase != 2'd2));
                if (m_axis_tvalid) assert (state_p == ST_OUT_HOLD);

                // P(r) and the addresses stay inside the FEC Block.
                if (state_p == ST_IN || dut_out) assert ({1'b0, shift_p} < ncells_p);
                if (state_p == ST_IN && g_first) assert (shift_p == 15'd0);
                if (h_ok_p && state_p == ST_IN) assert ({1'b0, h_p} < ncells_p);
                if (state_p == ST_OUT_RD) assert ({1'b0, rd_addr_p} < ncells_p);
            end
        end
        if (past_valid && !rst && !prev_rst) begin
            assert (cfg_num_cells_invalid == prev_cfg_invalid);
            if (!bypass_p && prev_m_valid && !prev_m_ready) begin
                assert (m_axis_tvalid && m_axis_tdata == prev_m_data &&
                        m_axis_tlast == prev_m_last);
            end
        end
        if (past_valid && prev_rst) begin
            assert (state_p == ST_IDLE && ncells_p == prev_cfg);
            assert (cfg_num_cells_invalid == !(prev_cfg > 16'd1024 && prev_cfg <= 16'd32768));
            if (!cfg_num_cells_invalid) assert (!m_axis_tvalid);
        end
    end

    // A TUSER-marked FEC Block starts the bit reversal at k = 0.
    always @(posedge clk) begin
        if (past_valid && !rst && !bypass_p && state_p == ST_SHIFT && g_first) begin
            assert (k_p == 15'd0);
        end
    end

    always @(posedge clk) begin
        if (past_valid && !rst) begin
            cover (!bypass_p && in_fire && g_phase == 2'd1 && g_in == 16'd0);
            cover (bypass_p && in_fire);
        end
    end

endmodule
