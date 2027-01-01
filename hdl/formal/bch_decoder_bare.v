// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// bch_decoder_bare.v — Trivial single-instance wrapper, used only to seed
// the flatten+expose step in bch_decoder.sby's [script] (see cordic_bare.v
// and hdl/docs/formal_conventions.md).
//
// Shrunk: t = 2, Nouter = (rate + 2) 2 or 3, Kpayload = Nouter - 1 or
// 2, a 9-bit codeword buffer (the harness takes rates 0 and 1: Nouter 4,
// 6 or 9), 2-bit TUSER. The control logic is generic in these;
// test_bch_decoder.py runs the A/322 sizes.
//
// Verification-only. Not synthesized, not part of rtl/.

module bch_decoder_bare (
    input  wire       clk,
    input  wire       rst,
    input  wire [3:0] cfg_code_rate,
    input  wire       cfg_short,
    output wire       cfg_invalid,
    output wire       block_length_error,
    input  wire [0:0] s_axis_tdata,
    input  wire       s_axis_tvalid,
    output wire       s_axis_tready,
    input  wire       s_axis_tlast,
    input  wire [1:0] s_axis_tuser,
    output wire [0:0] m_axis_tdata,
    output wire       m_axis_tvalid,
    input  wire       m_axis_tready,
    output wire       m_axis_tlast,
    output wire [6:0] m_axis_tuser
);

    bch_decoder #(
        .T(2), .USER_W(2), .N_MAX(9), .AW(4),
        .UNIT_SHORT(16'd2), .UNIT_LONG(16'd3), .PAR_SHORT(16'd1), .PAR_LONG(16'd2)
    ) dut (
        .clk(clk), .rst(rst),
        .cfg_code_rate(cfg_code_rate), .cfg_short(cfg_short),
        .cfg_invalid(cfg_invalid), .block_length_error(block_length_error),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .s_axis_tlast(s_axis_tlast),
        .s_axis_tuser(s_axis_tuser),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready), .m_axis_tlast(m_axis_tlast),
        .m_axis_tuser(m_axis_tuser)
    );

endmodule
