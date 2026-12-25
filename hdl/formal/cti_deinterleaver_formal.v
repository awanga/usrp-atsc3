// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// cti_deinterleaver_formal.v — Formal harness for cti_deinterleaver
//
// Main property (data integrity vs a ghost model of 7.1.4): a ghost picks
// any accepted cell (free choice) and notes its line k = the commutator;
// the cell must come out as the output of the (Nrows-1-k)-th later visit
// to line k (at once when that is 0), unless a restart or reset comes
// first. This covers the shared-RAM layout (line bases, pointers) the RTL
// uses in place of per-line FIFOs. Supplementary: one output per input in
// order with at most one in flight; the commutator stays below Nrows and
// the line base matches it; a restart places the commutator at the
// requested row (row 0 when out of range, flagged); latched Nrows within
// 2..MAX_ROWS with the invalid flag; output stability.
//
// Assumptions, each encoding a caller contract:
//   - cfg_rows is stable while not in reset (latched at reset).
//   - The first cycle is a reset.
// No assumption on the input or restart handshakes: the ghost follows
// accepted beats only.
//
// Runs at the cti_deinterleaver_bare.v sizes (4 rows, 1-bit cells),
// proved unbounded with ABC PDR via prove_pdr.sh. PDR gives no cover, so
// non-vacuity comes from the committed mutants in hdl/mutants (line
// pointer wrap, line base step, restart base sum), each caught here.
//
// Run: hdl/formal/run_formal.sh cti_deinterleaver

module cti_deinterleaver_formal (
    input wire clk,
    input wire rst
);

    localparam MAX_ROWS = 4;
    localparam MEM_DEPTH = MAX_ROWS * (MAX_ROWS - 1) / 2;
    localparam [2:0] ST_INIT = 3'd0, ST_IDLE = 3'd1, ST_MEM = 3'd2, ST_HOLD = 3'd3;

    (* anyseq *) reg [2:0] cfg_rows;
    (* anyseq *) reg       restart_valid;
    (* anyseq *) reg [2:0] restart_row;
    (* anyseq *) reg [0:0] s_axis_tdata;
    (* anyseq *) reg       s_axis_tvalid;
    (* anyseq *) reg       s_axis_tlast;
    (* anyseq *) reg       m_axis_tready;
    (* anyseq *) reg       ghost_pick;

    wire       cfg_rows_invalid, restart_ready, restart_row_invalid;
    wire [2:0] commutator;
    wire       s_axis_tready, m_axis_tvalid, m_axis_tlast;
    wire [0:0] m_axis_tdata;
    wire [2:0] state_p, base_p, rows_p, target_p;

    cti_deinterleaver_bare dut_top (
        .clk(clk), .rst(rst),
        .cfg_rows(cfg_rows), .cfg_rows_invalid(cfg_rows_invalid),
        .restart_valid(restart_valid), .restart_ready(restart_ready),
        .restart_row(restart_row), .restart_row_invalid(restart_row_invalid),
        .commutator(commutator),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .s_axis_tlast(s_axis_tlast),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready), .m_axis_tlast(m_axis_tlast),
        .\dut.state (state_p), .\dut.base (base_p), .\dut.rows (rows_p),
        .\dut.target (target_p)
    );

    reg past_valid = 1'b0;
    always @(posedge clk) past_valid <= 1'b1;
    always @(*) if (!past_valid) assume (rst);

    reg [2:0] prev_cfg_rows;
    reg       prev_rst;
    always @(posedge clk) begin
        prev_cfg_rows <= cfg_rows;
        prev_rst      <= rst;
    end
    always @(*) if (past_valid && !rst && !prev_rst) assume (cfg_rows == prev_cfg_rows);

    // sum over j < k of Nrows-1-j: where line k starts
    function [2:0] base_of;
        input [2:0] k;
        input [2:0] n;
        begin
            base_of = (k == 3'd0) ? 3'd0 :
                      (k == 3'd1) ? n - 3'd1 :
                      (k == 3'd2) ? (n - 3'd1) + (n - 3'd2) :
                                    (n - 3'd1) + (n - 3'd2) + (n - 3'd3);
        end
    endfunction

    wire in_fire      = s_axis_tvalid && s_axis_tready;
    wire out_fire     = m_axis_tvalid && m_axis_tready;
    wire restart_fire = restart_valid && restart_ready;
    wire [2:0] len    = rows_p - 3'd1 - commutator;

    //--------------------------------------------------------------------
    // Ghost cell
    //--------------------------------------------------------------------
    reg       g_armed = 1'b0, g_expect = 1'b0, g_data = 1'b0;
    reg [2:0] g_row = 3'd0, g_left = 3'd0;  // visits to g_row until it comes out
    always @(posedge clk) begin
        if (rst || restart_fire) begin
            g_armed  <= 1'b0;
            g_expect <= 1'b0;
        end else if (g_expect && out_fire) begin
            g_armed  <= 1'b0;
            g_expect <= 1'b0;
        end else if (!g_armed && in_fire && ghost_pick) begin
            g_armed  <= 1'b1;
            g_data   <= s_axis_tdata[0];
            g_row    <= commutator;
            g_left   <= len;
            g_expect <= (len == 3'd0);
        end else if (g_armed && !g_expect && in_fire && commutator == g_row) begin
            g_left   <= g_left - 3'd1;
            g_expect <= (g_left == 3'd1);
        end
    end

    // In flight: inputs accepted minus outputs taken.
    reg pending = 1'b0;
    always @(posedge clk) begin
        if (rst) pending <= 1'b0;
        else if (in_fire) pending <= 1'b1;
        else if (out_fire) pending <= 1'b0;
    end

    reg [2:0] want_row = 3'd0;  // restart target, as requested
    always @(posedge clk) begin
        if (rst) want_row <= 3'd0;
        else if (restart_fire) want_row <= (restart_row < rows_p) ? restart_row : 3'd0;
    end

    reg       prev_m_valid, prev_m_ready;
    reg [0:0] prev_m_data;
    always @(posedge clk) begin
        prev_m_valid <= m_axis_tvalid;
        prev_m_ready <= m_axis_tready;
        prev_m_data  <= m_axis_tdata;
    end

    always @(*) begin
        if (past_valid && !rst) begin
            // Data integrity.
            if (g_expect && out_fire) assert (m_axis_tdata[0] == g_data);
            // Latched rows and flag.
            assert (rows_p >= 3'd2 && rows_p <= MAX_ROWS);
            // Commutator and line base.
            if (state_p != ST_INIT) begin
                assert (commutator < rows_p);
                assert (base_p == base_of(commutator, rows_p));
                assert ({1'b0, base_p} + {1'b0, len} <= MEM_DEPTH);
            end
            assert (state_p <= ST_HOLD);
            // One output per input, in order, one in flight.
            assert (!(out_fire && !pending));
            assert (!(in_fire && pending));
            if (m_axis_tvalid) assert (state_p == ST_HOLD);
            assert (!m_axis_tlast);
            // A ghost waiting for its line is not past it.
            if (g_armed && !g_expect) assert (g_left != 3'd0 && g_left <= rows_p - 3'd1 - g_row);
            if (g_armed) assert (g_row < rows_p);
        end
        if (past_valid && !rst && !prev_rst) begin
            if (prev_m_valid && !prev_m_ready) assert (m_axis_tvalid && m_axis_tdata == prev_m_data);
        end
    end

    // Restart: the commutator lands on the requested row.
    always @(posedge clk) begin
        if (past_valid && !rst && !prev_rst && state_p == ST_INIT) begin
            assert (target_p == want_row);
        end
    end

    reg prev_init;
    always @(posedge clk) prev_init <= (state_p == ST_INIT) && !rst;
    always @(*) begin
        if (past_valid && !rst && prev_init && state_p == ST_IDLE) begin
            assert (commutator == target_p);
        end
        if (past_valid && prev_rst) begin
            assert (cfg_rows_invalid == (prev_cfg_rows < 3'd2 || prev_cfg_rows > MAX_ROWS));
            assert (state_p == ST_INIT && target_p == 3'd0);
        end
    end

endmodule
