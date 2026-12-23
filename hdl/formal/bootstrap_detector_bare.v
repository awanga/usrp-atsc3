// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// bootstrap_detector_bare.v — Trivial single-instance wrapper, used only to
// seed the flatten+expose step in bootstrap_detector.sby's [script] (see
// cordic_bare.v and hdl/docs/formal_conventions.md for why white-box
// checks use `expose` rather than `bind` or a hierarchical reference).
//
// Fixes the small formal parameterization here, since `flatten` removes
// the wrapped module's parameters: lags 4 and 2, windows 3 and 2, a
// 16-entry history, a 4-entry NCO, PEAK_TO_START = 3, HOLDOFF = 8. The
// properties are written in terms of these parameters, so they carry
// over to the real 2048/504/520/504 sizes.
//
// Verification-only. Not synthesized, not part of rtl/.

`include "status_words.vh"

module bootstrap_detector_bare (
    input  wire                                  clk,
    input  wire                                  rst,
    input  wire signed [15:0]                    cfg_threshold_q15,
    input  wire [31:0]                           s_axis_tdata,
    input  wire                                  s_axis_tvalid,
    output wire                                  s_axis_tready,
    input  wire                                  s_axis_tlast,
    output wire [`BOOTSTRAP_DETECTION_WIDTH-1:0] m_axis_tdata,
    output wire                                  m_axis_tvalid,
    input  wire                                  m_axis_tready,
    output wire                                  m_axis_tlast,
    output wire                                  mon_valid,
    output wire [31:0]                           mon_metric,
    output wire signed [31:0]                    mon_cfo_hz
);

    bootstrap_detector #(
        .LAG_C         (4),
        .LAG_B         (2),
        .WIN_C         (3),
        .WIN_B         (2),
        .HIST_LOG2     (4),
        .NCO_LOG2      (2),
        .PEAK_TO_START (3),
        .HOLDOFF       (8),
        .NCO_HEX       ("bootstrap_nco_formal.hex")
    ) dut (
        .clk               (clk),
        .rst               (rst),
        .cfg_threshold_q15 (cfg_threshold_q15),
        .s_axis_tdata      (s_axis_tdata),
        .s_axis_tvalid     (s_axis_tvalid),
        .s_axis_tready     (s_axis_tready),
        .s_axis_tlast      (s_axis_tlast),
        .m_axis_tdata      (m_axis_tdata),
        .m_axis_tvalid     (m_axis_tvalid),
        .m_axis_tready     (m_axis_tready),
        .m_axis_tlast      (m_axis_tlast),
        .mon_valid         (mon_valid),
        .mon_metric        (mon_metric),
        .mon_cfo_hz        (mon_cfo_hz)
    );

endmodule
