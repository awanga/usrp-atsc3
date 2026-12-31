// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// plp_cell_extractor_bare.v — Trivial single-instance wrapper, used only
// to seed the flatten+expose step in plp_cell_extractor.sby's [script]
// (see cordic_bare.v and hdl/docs/formal_conventions.md).
//
// Shrunk: DATA_W = 1, BEGIN_W = 1, CNT_W = 4 (start and size 0..15). The
// range logic is width-generic; test_plp_cell_extractor.py runs CNT_W 24.
//
// Verification-only. Not synthesized, not part of rtl/.

module plp_cell_extractor_bare (
    input  wire       clk,
    input  wire       rst,
    input  wire       s_begin_tvalid,
    output wire       s_begin_tready,
    input  wire       begin_plp_present,
    input  wire [3:0] begin_plp_start,
    input  wire [3:0] begin_plp_size,
    input  wire [0:0] begin_payload,
    output wire       m_begin_tvalid,
    input  wire       m_begin_tready,
    output wire [0:0] m_begin_payload,
    output wire       subframe_short,
    input  wire [0:0] s_axis_tdata,
    input  wire       s_axis_tvalid,
    output wire       s_axis_tready,
    input  wire       s_axis_tlast,
    output wire [0:0] m_axis_tdata,
    output wire       m_axis_tvalid,
    input  wire       m_axis_tready,
    output wire       m_axis_tlast
);

    plp_cell_extractor #(.DATA_W(1), .BEGIN_W(1), .CNT_W(4)) dut (
        .clk(clk), .rst(rst),
        .s_begin_tvalid(s_begin_tvalid), .s_begin_tready(s_begin_tready),
        .begin_plp_present(begin_plp_present), .begin_plp_start(begin_plp_start),
        .begin_plp_size(begin_plp_size), .begin_payload(begin_payload),
        .m_begin_tvalid(m_begin_tvalid), .m_begin_tready(m_begin_tready),
        .m_begin_payload(m_begin_payload), .subframe_short(subframe_short),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .s_axis_tlast(s_axis_tlast),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready), .m_axis_tlast(m_axis_tlast)
    );

endmodule
