// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// ldpc_decoder_bare.v — Trivial single-instance wrapper, used only to
// seed the flatten+expose step in ldpc_decoder.sby's [script] (see
// cordic_bare.v and hdl/docs/formal_conventions.md).
//
// Shrunk: APP_W = 8 (saturation at +/-127 is reachable from the free
// memory reads), Ninner 4 / 6, row degree at most 4, the APP and CN
// memories sized to match (their address ports keep the full widths).
// The APP and CN memories and the three ROMs are cut in the .sby (see
// ldpc_decoder_formal.v for why that is sound).
//
// Verification-only. Not synthesized, not part of rtl/.

module ldpc_decoder_bare (
    input  wire       clk,
    input  wire       rst,
    input  wire [3:0] cfg_code_rate,
    input  wire       cfg_short,
    input  wire [2:0] cfg_scale_q2,
    input  wire [7:0] cfg_max_iter,
    output wire       cfg_invalid,
    output wire       block_length_error,
    input  wire [7:0] s_axis_tdata,
    input  wire       s_axis_tvalid,
    output wire       s_axis_tready,
    input  wire       s_axis_tlast,
    output wire [0:0] m_axis_tdata,
    output wire       m_axis_tvalid,
    input  wire       m_axis_tready,
    output wire       m_axis_tlast,
    output wire [8:0] m_axis_tuser
);

    ldpc_decoder #(
        .META_HEX("ldpc_meta.hex"), .CLASS_HEX("ldpc_classes.hex"),
        .ENTRY_HEX("ldpc_entries.hex"), .APP_W(8), .NINNER_SHORT(16'd4),
        .NINNER_LONG(16'd6), .DEG_MAX(4), .N_MAX(8), .E_MAX(64)
    ) dut (
        .clk(clk), .rst(rst),
        .cfg_code_rate(cfg_code_rate), .cfg_short(cfg_short),
        .cfg_scale_q2(cfg_scale_q2), .cfg_max_iter(cfg_max_iter),
        .cfg_invalid(cfg_invalid), .block_length_error(block_length_error),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .s_axis_tlast(s_axis_tlast),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready), .m_axis_tlast(m_axis_tlast),
        .m_axis_tuser(m_axis_tuser)
    );

endmodule
