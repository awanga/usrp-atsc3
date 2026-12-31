// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// deinterleaver_chain_tb.v — integration top: freq_deinterleaver ->
// plp_cell_extractor -> time_deinterleaver
//
// Testbench-only wiring for test_deinterleaver_chain_tb.py, one clock
// domain. The extractor takes one PLP's cells (cfg_plp_start /
// cfg_plp_size, the same each Subframe) out of each Subframe's
// cfg_sf_cells data cells and passes the begin's L1-Detail fields on to
// the time de-interleaver. The receiver's framing knows where a Subframe
// ends; here a counter does: the link carries cfg_sf_cells cells per
// Subframe, then closes until the next begin is accepted by the
// extractor (whose contract wants the begin after the previous Subframe's
// last cell and before its first). The beat counters are testbench
// instrumentation for the status checks.

module deinterleaver_chain_tb (
    input  wire        clk,
    input  wire        rst,
    input  wire [17:0] cfg_fft_size,
    input  wire [1:0]  cfg_mode,
    input  wire [15:0] cfg_block_cells,
    input  wire [10:0] cfg_cti_rows,
    input  wire [31:0] cfg_sf_cells,  // data cells per Subframe
    input  wire [23:0] cfg_plp_start,
    input  wire [23:0] cfg_plp_size,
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

    output wire        subframe_short,
    output wire [15:0] resyncs,
    output wire        signalling_invalid,
    output wire        capacity_exceeded,
    output reg  [31:0] link_beats,
    output reg  [31:0] plp_beats,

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

    // Subframe boundary: data cells left in the current Subframe.
    reg  [31:0] sf_left;
    wire        sf_open = (sf_left != 32'd0);
    wire        pce_tready, pce_begin_tready;
    wire        begin_fire = s_begin_tvalid && !sf_open && pce_begin_tready;
    wire        link_fire  = link_tvalid && sf_open && pce_tready;

    assign link_tready    = sf_open && pce_tready;
    assign s_begin_tready = !sf_open && pce_begin_tready;

    wire [63:0] plp_tdata;
    wire        plp_tvalid, plp_tready, plp_tlast;
    wire        tdi_begin_tvalid, tdi_begin_tready;
    wire [32:0] tdi_begin_payload;

    always @(posedge clk) begin
        if (rst) begin
            sf_left    <= 32'd0;
            link_beats <= 32'd0;
            plp_beats  <= 32'd0;
        end else begin
            if (begin_fire) sf_left <= cfg_sf_cells;
            else if (link_fire) sf_left <= sf_left - 32'd1;
            if (link_fire) link_beats <= link_beats + 32'd1;
            if (plp_tvalid && plp_tready) plp_beats <= plp_beats + 32'd1;
        end
    end

    plp_cell_extractor #(.DATA_W(64), .BEGIN_W(33), .CNT_W(24)) u_pce (
        .clk(clk), .rst(rst),
        .s_begin_tvalid(s_begin_tvalid && !sf_open), .s_begin_tready(pce_begin_tready),
        .begin_plp_present(1'b1), .begin_plp_start(cfg_plp_start),
        .begin_plp_size(cfg_plp_size),
        .begin_payload({begin_cti_fec_block_start, begin_cti_start_row}),
        .m_begin_tvalid(tdi_begin_tvalid), .m_begin_tready(tdi_begin_tready),
        .m_begin_payload(tdi_begin_payload),
        .subframe_short(subframe_short),
        .s_axis_tdata(link_tdata), .s_axis_tvalid(link_tvalid && sf_open),
        .s_axis_tready(pce_tready), .s_axis_tlast(link_tlast),
        .m_axis_tdata(plp_tdata), .m_axis_tvalid(plp_tvalid),
        .m_axis_tready(plp_tready), .m_axis_tlast(plp_tlast)
    );

    time_deinterleaver #(.DATA_W(64)) u_tdi (
        .clk(clk), .rst(rst),
        .cfg_mode(cfg_mode), .cfg_block_cells(cfg_block_cells), .cfg_cti_rows(cfg_cti_rows),
        .cfg_invalid(tdi_cfg_invalid),
        .s_begin_tvalid(tdi_begin_tvalid), .s_begin_tready(tdi_begin_tready),
        .begin_fec_block_start(15'd0),
        .begin_cti_fec_block_start(tdi_begin_payload[32:11]),
        .begin_cti_start_row(tdi_begin_payload[10:0]),
        .begin_hti_num_ti_blocks(4'd0), .begin_hti_num_fec_blocks_max(12'd0),
        .begin_hti_num_fec_blocks(12'd0), .begin_hti_cell_interleaver(1'b0),
        .resyncs(resyncs), .signalling_invalid(signalling_invalid),
        .capacity_exceeded(capacity_exceeded),
        .s_axis_tdata(plp_tdata), .s_axis_tvalid(plp_tvalid),
        .s_axis_tready(plp_tready), .s_axis_tlast(plp_tlast),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready), .m_axis_tlast(m_axis_tlast),
        .m_axis_tuser(m_axis_tuser)
    );

endmodule
