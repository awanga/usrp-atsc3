// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// plp_cell_extractor_formal.v — Formal harness for plp_cell_extractor
//
// Main property (data integrity vs a ghost Subframe model): after each
// accepted begin, the output beats are exactly the Subframe's input cells
// with index start .. start + size - 1, in order: the ghost pins one
// index (any constant), records the cell taken at it, and checks it
// against the output beat at that position; TLAST is set on the range's
// last beat and only there; a Subframe without the PLP outputs nothing.
// The m_begin is offered exactly for a begin with the PLP, carries its
// payload, and no cell is offered while it is pending. subframe_short is
// set exactly when a begin arrives before the previous range completed.
// Supplementary: AXI hold rule on both outputs, reset values.
//
// Shrunk: CNT_W = 4 (start, size 0..15), 1-bit data and payload; the
// logic is width-generic and the sim runs CNT_W 24.
//
// Assumptions, each encoding a caller contract:
//   - The first cycle is a reset.
//   - AXI4-S producer rule on s_axis and s_begin: an offered beat is held
//     with its fields until accepted.
//
// Depth 24 k-induction (unbounded). Covered: the range's last cell out,
// subframe_short set, a payload forwarded.
//
// Run: hdl/formal/run_formal.sh plp_cell_extractor

module plp_cell_extractor_formal (
    input wire clk,
    input wire rst
);

    (* anyseq *) reg       s_begin_tvalid;
    (* anyseq *) reg       begin_plp_present;
    (* anyseq *) reg [3:0] begin_plp_start;
    (* anyseq *) reg [3:0] begin_plp_size;
    (* anyseq *) reg [0:0] begin_payload;
    (* anyseq *) reg       m_begin_tready;
    (* anyseq *) reg [0:0] s_axis_tdata;
    (* anyseq *) reg       s_axis_tvalid;
    (* anyseq *) reg       s_axis_tlast;
    (* anyseq *) reg       m_axis_tready;
    (* anyconst *) reg [4:0] g_pin;

    wire       s_begin_tready, m_begin_tvalid, subframe_short;
    wire [0:0] m_begin_payload, m_axis_tdata;
    wire       s_axis_tready, m_axis_tvalid, m_axis_tlast;
    wire       active_p;
    wire [4:0] idx_p, first_p, stop_p;

    plp_cell_extractor_bare dut_top (
        .clk(clk), .rst(rst),
        .s_begin_tvalid(s_begin_tvalid), .s_begin_tready(s_begin_tready),
        .begin_plp_present(begin_plp_present), .begin_plp_start(begin_plp_start),
        .begin_plp_size(begin_plp_size), .begin_payload(begin_payload),
        .m_begin_tvalid(m_begin_tvalid), .m_begin_tready(m_begin_tready),
        .m_begin_payload(m_begin_payload), .subframe_short(subframe_short),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .s_axis_tlast(s_axis_tlast),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready), .m_axis_tlast(m_axis_tlast),
        .\dut.active (active_p), .\dut.idx (idx_p), .\dut.first (first_p),
        .\dut.stop (stop_p)
    );

    reg past_valid = 1'b0;
    always @(posedge clk) past_valid <= 1'b1;
    always @(*) if (!past_valid) assume (rst);

    reg       prev_rst;
    reg       prev_b_valid, prev_b_ready, prev_b_present;
    reg [3:0] prev_b_start, prev_b_size;
    reg [0:0] prev_b_payload;
    reg       prev_s_valid, prev_s_ready, prev_s_last;
    reg [0:0] prev_s_data;
    reg       prev_mb_valid, prev_mb_ready;
    reg [0:0] prev_mb_payload;
    reg       prev_m_valid, prev_m_ready, prev_m_last;
    reg [0:0] prev_m_data;
    always @(posedge clk) begin
        prev_rst        <= rst;
        prev_b_valid    <= s_begin_tvalid;
        prev_b_ready    <= s_begin_tready;
        prev_b_present  <= begin_plp_present;
        prev_b_start    <= begin_plp_start;
        prev_b_size     <= begin_plp_size;
        prev_b_payload  <= begin_payload;
        prev_s_valid    <= s_axis_tvalid;
        prev_s_ready    <= s_axis_tready;
        prev_s_last     <= s_axis_tlast;
        prev_s_data     <= s_axis_tdata;
        prev_mb_valid   <= m_begin_tvalid;
        prev_mb_ready   <= m_begin_tready;
        prev_mb_payload <= m_begin_payload;
        prev_m_valid    <= m_axis_tvalid;
        prev_m_ready    <= m_axis_tready;
        prev_m_last     <= m_axis_tlast;
        prev_m_data     <= m_axis_tdata;
    end

    always @(*) begin
        if (past_valid && !rst && !prev_rst) begin
            if (prev_b_valid && !prev_b_ready) begin
                assume (s_begin_tvalid && begin_plp_present == prev_b_present &&
                        begin_plp_start == prev_b_start && begin_plp_size == prev_b_size &&
                        begin_payload == prev_b_payload);
            end
            if (prev_s_valid && !prev_s_ready) begin
                assume (s_axis_tvalid && s_axis_tdata == prev_s_data &&
                        s_axis_tlast == prev_s_last);
            end
        end
    end

    wire b_fire   = s_begin_tvalid && s_begin_tready;
    wire in_fire  = s_axis_tvalid && s_axis_tready;
    wire mb_fire  = m_begin_tvalid && m_begin_tready;
    wire out_fire = m_axis_tvalid && m_axis_tready;

    //--------------------------------------------------------------------
    // Ghost Subframe
    //--------------------------------------------------------------------
    reg       g_open = 1'b0, g_present = 1'b0, g_pending = 1'b0, g_short = 1'b0;
    reg [4:0] g_start = 5'd0, g_stop = 5'd0;
    reg [0:0] g_payload = 1'b0;
    reg [5:0] g_in = 6'd0;     // cells taken since the begin, saturating
    reg [4:0] g_out = 5'd0;    // cells sent since the begin
    reg       g_have = 1'b0;   // the pinned cell has been taken
    reg [0:0] g_data = 1'b0;   // and its value

    always @(posedge clk) begin
        if (rst) begin
            g_open    <= 1'b0;
            g_present <= 1'b0;
            g_pending <= 1'b0;
            g_short   <= 1'b0;
            g_in      <= 6'd0;
            g_out     <= 5'd0;
            g_have    <= 1'b0;
        end else begin
            if (mb_fire) g_pending <= 1'b0;
            if (out_fire) g_out <= g_out + 5'd1;
            if (b_fire) begin
                if (g_open && g_present && {1'b0, g_in} < {2'b0, g_stop}) g_short <= 1'b1;
                g_open    <= 1'b1;
                g_present <= begin_plp_present;
                g_pending <= begin_plp_present;
                g_start   <= {1'b0, begin_plp_start};
                g_stop    <= {1'b0, begin_plp_start} + {1'b0, begin_plp_size};
                g_payload <= begin_payload;
                g_in      <= 6'd0;
                g_out     <= 5'd0;
                g_have    <= 1'b0;
            end else if (in_fire && g_open) begin
                if (g_in != 6'd63) g_in <= g_in + 6'd1;
                if (g_in == {1'b0, g_pin}) begin
                    g_have <= 1'b1;
                    g_data <= s_axis_tdata;
                end
            end
        end
    end

    // Cells of the range taken so far.
    wire [5:0] g_seen  = (g_in < {1'b0, g_stop}) ? g_in : {1'b0, g_stop};
    wire [5:0] g_taken = (g_present && g_seen > {1'b0, g_start}) ? g_seen - {1'b0, g_start}
                                                                 : 6'd0;
    wire [5:0] g_len   = {1'b0, g_stop} - {1'b0, g_start};
    wire       pin_in_range = g_pin >= g_start && g_pin < g_stop;
    wire [4:0] pin_pos = g_pin - g_start;

    always @(*) begin
        if (past_valid && !rst) begin
            // Shadow of the DUT's range registers.
            assert (active_p == (g_open && g_present));
            if (active_p) begin
                assert (first_p == g_start && stop_p == g_stop);
                assert ({1'b0, idx_p} == g_seen);
            end else begin
                assert (idx_p == 5'd0);
            end
            assert ({1'b0, g_out} + {5'd0, m_axis_tvalid} == g_taken);
            assert (g_have == (g_open && g_in > {1'b0, g_pin}));

            // Integrity: the beat on offer is range cell g_out.
            if (m_axis_tvalid) begin
                assert (g_present && !m_begin_tvalid);
                assert ({1'b0, g_out} < g_len);
                assert (m_axis_tlast == ({1'b0, g_out} + 6'd1 == g_len));
                if (pin_in_range && g_out == pin_pos) assert (g_have && m_axis_tdata == g_data);
            end

            assert (m_begin_tvalid == g_pending);
            if (m_begin_tvalid) assert (m_begin_payload == g_payload);
            assert (subframe_short == g_short);
        end
        if (past_valid && !rst && !prev_rst) begin
            if (prev_m_valid && !prev_m_ready) begin
                assert (m_axis_tvalid && m_axis_tdata == prev_m_data &&
                        m_axis_tlast == prev_m_last);
            end
            if (prev_mb_valid && !prev_mb_ready) begin
                assert (m_begin_tvalid && m_begin_payload == prev_mb_payload);
            end
        end
        if (past_valid && prev_rst) begin
            assert (!m_axis_tvalid && !m_begin_tvalid && !subframe_short && !active_p);
        end
    end

    always @(*) begin
        if (past_valid && !rst) begin
            cover (out_fire && m_axis_tlast && g_len > 6'd2);
            cover (subframe_short);
            cover (mb_fire && m_begin_payload == 1'b1);
        end
    end

endmodule
