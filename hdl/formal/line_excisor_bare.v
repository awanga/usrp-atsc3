// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// line_excisor_bare.v — Trivial single-instance wrapper, used only to seed
// the flatten+expose step in line_excisor.sby's [script] (see
// cordic_bare.v and hdl/docs/formal_conventions.md).
//
// Fixes the small formal parameterization here, since `flatten` removes
// the wrapped module's parameters: N = 8 (N_LOG2 = 3, so a hop is 4
// inputs) and a cap of 2 excised bins. The properties are written in
// terms of N, so they carry over to the real N = 2048.
//
// Verification-only. Not synthesized, not part of rtl/.

module line_excisor_bare (
    input  wire        clk,
    input  wire        rst,
    input  wire [15:0] cfg_threshold_q4,
    output wire        cfg_threshold_invalid,
    input  wire [31:0] s_axis_tdata,
    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,
    input  wire        s_axis_tlast,
    output wire [31:0] m_axis_tdata,
    output wire        m_axis_tvalid,
    input  wire        m_axis_tready,
    output wire        m_axis_tlast,
    output wire        mon_valid,
    output wire [7:0]  mon_excised,
    output wire        mon_capped
);

    line_excisor #(
        .N_LOG2      (3),
        .MAX_EXCISED (2)
    ) dut (
        .clk                   (clk),
        .rst                   (rst),
        .cfg_threshold_q4      (cfg_threshold_q4),
        .cfg_threshold_invalid (cfg_threshold_invalid),
        .s_axis_tdata          (s_axis_tdata),
        .s_axis_tvalid         (s_axis_tvalid),
        .s_axis_tready         (s_axis_tready),
        .s_axis_tlast          (s_axis_tlast),
        .m_axis_tdata          (m_axis_tdata),
        .m_axis_tvalid         (m_axis_tvalid),
        .m_axis_tready         (m_axis_tready),
        .m_axis_tlast          (m_axis_tlast),
        .mon_valid             (mon_valid),
        .mon_excised           (mon_excised),
        .mon_capped            (mon_capped)
    );

endmodule
