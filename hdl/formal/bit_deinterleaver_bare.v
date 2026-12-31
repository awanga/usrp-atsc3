// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// bit_deinterleaver_bare.v — Trivial single-instance wrapper, used only
// to seed the flatten+expose step in bit_deinterleaver.sby's [script]
// (see cordic_bare.v and hdl/docs/formal_conventions.md).
//
// DATA_W = 1: the LLRs are untouched and the LLR RAM and group-order ROM
// are cut in the .sby (see bit_deinterleaver_formal.v for why that is
// sound). Ninner stays at its spec sizes.
//
// Verification-only. Not synthesized, not part of rtl/.

module bit_deinterleaver_bare (
    input  wire       clk,
    input  wire       rst,
    input  wire [3:0] cfg_code_rate,
    input  wire [3:0] cfg_modulation,
    input  wire       cfg_short,
    output wire       cfg_invalid,
    output wire       block_length_error,
    input  wire [0:0] s_axis_tdata,
    input  wire       s_axis_tvalid,
    output wire       s_axis_tready,
    input  wire       s_axis_tlast,
    output wire [0:0] m_axis_tdata,
    output wire       m_axis_tvalid,
    input  wire       m_axis_tready,
    output wire       m_axis_tlast
);

    bit_deinterleaver #(.GROUP_HEX("bit_group_order.hex"), .DATA_W(1)) dut (
        .clk(clk), .rst(rst),
        .cfg_code_rate(cfg_code_rate), .cfg_modulation(cfg_modulation),
        .cfg_short(cfg_short), .cfg_invalid(cfg_invalid),
        .block_length_error(block_length_error),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .s_axis_tlast(s_axis_tlast),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready), .m_axis_tlast(m_axis_tlast)
    );

endmodule
