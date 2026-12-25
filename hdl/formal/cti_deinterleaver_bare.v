// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// cti_deinterleaver_bare.v — Trivial single-instance wrapper, used only to
// seed the flatten+expose step in cti_deinterleaver.sby's [script] (see
// cordic_bare.v and hdl/docs/formal_conventions.md).
//
// Fixes the small formal parameterization here, since `flatten` removes
// the wrapped module's parameters: at most 4 rows (6 RAM cells) and 1-bit
// cells. The properties are written in terms of the rows, so they carry
// over to the real 1024.
//
// Verification-only. Not synthesized, not part of rtl/.

module cti_deinterleaver_bare (
    input  wire       clk,
    input  wire       rst,
    input  wire [2:0] cfg_rows,
    output wire       cfg_rows_invalid,
    input  wire       restart_valid,
    output wire       restart_ready,
    input  wire [2:0] restart_row,
    output wire       restart_row_invalid,
    output wire [2:0] commutator,
    input  wire [0:0] s_axis_tdata,
    input  wire       s_axis_tvalid,
    output wire       s_axis_tready,
    input  wire       s_axis_tlast,
    output wire [0:0] m_axis_tdata,
    output wire       m_axis_tvalid,
    input  wire       m_axis_tready,
    output wire       m_axis_tlast
);

    cti_deinterleaver #(
        .DATA_W(1), .MAX_ROWS(4), .RW(3), .MEM_AW(3)
    ) dut (
        .clk(clk), .rst(rst),
        .cfg_rows(cfg_rows), .cfg_rows_invalid(cfg_rows_invalid),
        .restart_valid(restart_valid), .restart_ready(restart_ready),
        .restart_row(restart_row), .restart_row_invalid(restart_row_invalid),
        .commutator(commutator),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .s_axis_tlast(s_axis_tlast),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tready(m_axis_tready), .m_axis_tlast(m_axis_tlast)
    );

endmodule
