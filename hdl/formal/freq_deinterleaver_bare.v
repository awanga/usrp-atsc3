// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// freq_deinterleaver_bare.v — Trivial single-instance wrapper, used only
// to seed the flatten+expose step in freq_deinterleaver.sby's [script]
// (see cordic_bare.v and hdl/docs/formal_conventions.md).
//
// DATA_W = 1: the cell payload is untouched and its RAM is cut in the
// .sby, so its width does not matter to any property proved here.
//
// Verification-only. Not synthesized, not part of rtl/.

module freq_deinterleaver_bare (
    input  wire        clk,
    input  wire        rst,
    input  wire [17:0] cfg_fft_size,
    output wire        cfg_fft_size_invalid,
    output wire        symbol_invalid,
    input  wire [0:0]  s_axis_tdata,
    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,
    input  wire        s_axis_tlast,
    input  wire [31:0] s_axis_tuser,
    output wire [0:0]  m_axis_tdata,
    output wire        m_axis_tvalid,
    input  wire        m_axis_tready,
    output wire        m_axis_tlast
);

    freq_deinterleaver #(.DATA_W(1)) dut (
        .clk(clk), .rst(rst),
        .cfg_fft_size(cfg_fft_size), .cfg_fft_size_invalid(cfg_fft_size_invalid),
        .symbol_invalid(symbol_invalid),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .s_axis_tlast(s_axis_tlast),
        .s_axis_tuser(s_axis_tuser),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready), .m_axis_tlast(m_axis_tlast)
    );

endmodule
