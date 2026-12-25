// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// cell_deinterleaver_bare.v — Trivial single-instance wrapper, used only
// to seed the flatten+expose step in cell_deinterleaver.sby's [script]
// (see cordic_bare.v and hdl/docs/formal_conventions.md).
//
// DATA_W = 1: the cell payload is untouched and its RAM is cut in the
// .sby. MAX_CELLS stays 32768 so every Nd 11..15 is reachable.
//
// Verification-only. Not synthesized, not part of rtl/.

module cell_deinterleaver_bare (
    input  wire        clk,
    input  wire        rst,
    input  wire [15:0] cfg_num_cells,
    output wire        cfg_num_cells_invalid,
    input  wire [0:0]  s_axis_tdata,
    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,
    input  wire        s_axis_tlast,
    input  wire        s_axis_tuser,
    output wire [0:0]  m_axis_tdata,
    output wire        m_axis_tvalid,
    input  wire        m_axis_tready,
    output wire        m_axis_tlast
);

    cell_deinterleaver #(.DATA_W(1)) dut (
        .clk(clk), .rst(rst),
        .cfg_num_cells(cfg_num_cells), .cfg_num_cells_invalid(cfg_num_cells_invalid),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .s_axis_tlast(s_axis_tlast),
        .s_axis_tuser(s_axis_tuser),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready), .m_axis_tlast(m_axis_tlast)
    );

endmodule
