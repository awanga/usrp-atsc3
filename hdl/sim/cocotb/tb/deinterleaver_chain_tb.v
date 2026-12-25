// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// deinterleaver_chain_tb.v — integration top: freq_deinterleaver ->
// time_deinterleaver
//
// Testbench-only wiring for test_deinterleaver_chain_tb.py, one clock
// domain. Between the two blocks the receiver extracts a PLP's cells from
// each symbol; no RTL does that yet, so this stands in for a single PLP
// that takes every data cell: the link carries cfg_sf_cells cells per
// Subframe, then closes until the next Subframe's begin is accepted
// (time_deinterleaver.v wants the begin before the Subframe's first cell
// and after the previous Subframe's last). The link beat counter is
// testbench instrumentation for the status checks.

module deinterleaver_chain_tb (
    input  wire        clk,
    input  wire        rst,
    input  wire [17:0] cfg_fft_size,
    input  wire [1:0]  cfg_mode,
    input  wire [15:0] cfg_block_cells,
    input  wire [10:0] cfg_cti_rows,
    input  wire [31:0] cfg_sf_cells,  // PLP cells per Subframe
    output wire        fdi_fft_size_invalid,
    output wire        fdi_symbol_invalid,
    output wire        tdi_cfg_invalid,

    input  wire [63:0] s_axis_tdata,
    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,
    input  wire        s_axis_tlast,
    input  wire [31:0] s_axis_tuser,  // {l, num_cells}

    input  wire        s_begin_tvalid,
    output wire        s_begin_tready,
    input  wire [21:0] begin_cti_fec_block_start,
    input  wire [10:0] begin_cti_start_row,

    output wire [15:0] resyncs,
    output wire        signalling_invalid,
    output wire        capacity_exceeded,
    output reg  [31:0] link_beats,

    output wire [63:0] m_axis_tdata,
    output wire        m_axis_tvalid,
    input  wire        m_axis_tready,
    output wire        m_axis_tlast,
    output wire        m_axis_tuser
);

    wire [63:0] link_tdata;
    wire        link_tvalid, link_tready, link_tlast;

    freq_deinterleaver #(.DATA_W(64)) u_fdi (
        .clk(clk), .rst(rst),
        .cfg_fft_size(cfg_fft_size), .cfg_fft_size_invalid(fdi_fft_size_invalid),
        .symbol_invalid(fdi_symbol_invalid),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .s_axis_tlast(s_axis_tlast),
        .s_axis_tuser(s_axis_tuser),
        .m_axis_tdata(link_tdata), .m_axis_tvalid(link_tvalid),
        .m_axis_tready(link_tready), .m_axis_tlast(link_tlast)
    );

    // Subframe gate: cells left in the current Subframe.
    reg  [31:0] sf_left;
    wire        gate_open  = (sf_left != 32'd0);
    wire        tdi_tready;
    wire        tdi_begin_tready;
    wire        begin_fire = s_begin_tvalid && !gate_open && tdi_begin_tready;
    wire        link_fire  = link_tvalid && gate_open && tdi_tready;

    assign link_tready    = gate_open && tdi_tready;
    assign s_begin_tready = !gate_open && tdi_begin_tready;

    always @(posedge clk) begin
        if (rst) begin
            sf_left    <= 32'd0;
            link_beats <= 32'd0;
        end else begin
            if (begin_fire) sf_left <= cfg_sf_cells;
            else if (link_fire) sf_left <= sf_left - 32'd1;
            if (link_fire) link_beats <= link_beats + 32'd1;
        end
    end

    time_deinterleaver #(.DATA_W(64)) u_tdi (
        .clk(clk), .rst(rst),
        .cfg_mode(cfg_mode), .cfg_block_cells(cfg_block_cells), .cfg_cti_rows(cfg_cti_rows),
        .cfg_invalid(tdi_cfg_invalid),
        .s_begin_tvalid(s_begin_tvalid && !gate_open), .s_begin_tready(tdi_begin_tready),
        .begin_fec_block_start(15'd0),
        .begin_cti_fec_block_start(begin_cti_fec_block_start),
        .begin_cti_start_row(begin_cti_start_row),
        .begin_hti_num_ti_blocks(4'd0), .begin_hti_num_fec_blocks_max(12'd0),
        .begin_hti_num_fec_blocks(12'd0), .begin_hti_cell_interleaver(1'b0),
        .resyncs(resyncs), .signalling_invalid(signalling_invalid),
        .capacity_exceeded(capacity_exceeded),
        .s_axis_tdata(link_tdata), .s_axis_tvalid(link_tvalid && gate_open),
        .s_axis_tready(tdi_tready), .s_axis_tlast(link_tlast),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready), .m_axis_tlast(m_axis_tlast),
        .m_axis_tuser(m_axis_tuser)
    );

endmodule
