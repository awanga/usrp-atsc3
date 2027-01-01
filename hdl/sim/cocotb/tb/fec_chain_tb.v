// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// fec_chain_tb.v — integration top: constellation_demapper ->
// bit_deinterleaver -> ldpc_decoder -> bch_decoder
//
// Testbench-only wiring for test_fec_chain_tb.py, one clock domain. The
// demapper's int8 LLRs (TLAST on a FEC Block's last cell's last LLR)
// feed the bit de-interleaver, whose codeword-order LLRs (TLAST on bit
// Ninner - 1) feed the LDPC decoder, whose Nouter information bits and
// TUSER = {converged, iterations} feed the BCH decoder (converged enables
// its decode). The beat counters are testbench instrumentation for the
// status checks.

module fec_chain_tb #(
    parameter NUC2D_HEX = "nuc2d.hex",
    parameter NUC1D_HEX = "nuc1d.hex",
    parameter GROUP_HEX = "bit_group_order.hex",
    parameter META_HEX  = "ldpc_meta.hex",
    parameter CLASS_HEX = "ldpc_classes.hex",
    parameter ENTRY_HEX = "ldpc_entries.hex"
) (
    input  wire        clk,
    input  wire        rst,
    input  wire [3:0]  cfg_modulation,
    input  wire [3:0]  cfg_code_rate,
    input  wire        cfg_short,
    input  wire [31:0] cfg_llr_scale_q16,
    input  wire [15:0] cfg_norm_const_q15,
    input  wire [7:0]  cfg_llr_clip,
    input  wire [2:0]  cfg_scale_q2,
    input  wire [7:0]  cfg_max_iter,
    output wire        dmp_cfg_invalid,
    output wire        bdi_cfg_invalid,
    output wire        bdi_block_length_error,
    output wire        ldpc_cfg_invalid,
    output wire        ldpc_block_length_error,
    output wire        bch_cfg_invalid,
    output wire        bch_block_length_error,
    output reg  [31:0] llr_beats,
    output reg  [31:0] cw_beats,
    output reg  [31:0] info_beats,

    input  wire [31:0] s_axis_tdata,
    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,
    input  wire        s_axis_tlast,

    output wire        m_axis_tdata,
    output wire        m_axis_tvalid,
    input  wire        m_axis_tready,
    output wire        m_axis_tlast,
    output wire [13:0] m_axis_tuser
);

    wire [7:0] llr_tdata, cw_tdata;
    wire       llr_tvalid, llr_tready, llr_tlast;
    wire       cw_tvalid, cw_tready, cw_tlast;
    wire       info_tdata, info_tvalid, info_tready, info_tlast;
    wire [8:0] info_tuser;

    always @(posedge clk) begin
        if (rst) begin
            llr_beats  <= 32'd0;
            cw_beats   <= 32'd0;
            info_beats <= 32'd0;
        end else begin
            if (llr_tvalid && llr_tready) llr_beats <= llr_beats + 32'd1;
            if (cw_tvalid && cw_tready) cw_beats <= cw_beats + 32'd1;
            if (info_tvalid && info_tready) info_beats <= info_beats + 32'd1;
        end
    end

    constellation_demapper #(.NUC2D_HEX(NUC2D_HEX), .NUC1D_HEX(NUC1D_HEX)) u_dmp (
        .clk(clk), .rst(rst),
        .cfg_modulation(cfg_modulation), .cfg_code_rate(cfg_code_rate),
        .cfg_llr_scale_q16(cfg_llr_scale_q16), .cfg_norm_const_q15(cfg_norm_const_q15),
        .cfg_llr_clip(cfg_llr_clip), .cfg_invalid(dmp_cfg_invalid),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .s_axis_tlast(s_axis_tlast),
        .m_axis_tdata(llr_tdata), .m_axis_tvalid(llr_tvalid),
        .m_axis_tready(llr_tready), .m_axis_tlast(llr_tlast)
    );

    bit_deinterleaver #(.GROUP_HEX(GROUP_HEX), .DATA_W(8)) u_bdi (
        .clk(clk), .rst(rst),
        .cfg_code_rate(cfg_code_rate), .cfg_modulation(cfg_modulation),
        .cfg_short(cfg_short), .cfg_invalid(bdi_cfg_invalid),
        .block_length_error(bdi_block_length_error),
        .s_axis_tdata(llr_tdata), .s_axis_tvalid(llr_tvalid),
        .s_axis_tready(llr_tready), .s_axis_tlast(llr_tlast),
        .m_axis_tdata(cw_tdata), .m_axis_tvalid(cw_tvalid),
        .m_axis_tready(cw_tready), .m_axis_tlast(cw_tlast)
    );

    ldpc_decoder #(.META_HEX(META_HEX), .CLASS_HEX(CLASS_HEX), .ENTRY_HEX(ENTRY_HEX)) u_ldpc (
        .clk(clk), .rst(rst),
        .cfg_code_rate(cfg_code_rate), .cfg_short(cfg_short),
        .cfg_scale_q2(cfg_scale_q2), .cfg_max_iter(cfg_max_iter),
        .cfg_invalid(ldpc_cfg_invalid), .block_length_error(ldpc_block_length_error),
        .s_axis_tdata(cw_tdata), .s_axis_tvalid(cw_tvalid),
        .s_axis_tready(cw_tready), .s_axis_tlast(cw_tlast),
        .m_axis_tdata(info_tdata), .m_axis_tvalid(info_tvalid),
        .m_axis_tready(info_tready), .m_axis_tlast(info_tlast),
        .m_axis_tuser(info_tuser)
    );

    bch_decoder u_bch (
        .clk(clk), .rst(rst),
        .cfg_code_rate(cfg_code_rate), .cfg_short(cfg_short),
        .cfg_invalid(bch_cfg_invalid), .block_length_error(bch_block_length_error),
        .s_axis_tdata(info_tdata), .s_axis_tvalid(info_tvalid),
        .s_axis_tready(info_tready), .s_axis_tlast(info_tlast),
        .s_axis_tuser(info_tuser),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready), .m_axis_tlast(m_axis_tlast),
        .m_axis_tuser(m_axis_tuser)
    );

endmodule
