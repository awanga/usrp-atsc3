// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// bootstrap_frontend_tb.v — integration top: line_excisor -> bootstrap_detector
//
// Testbench-only wiring for test_bootstrap_frontend_tb.py: the blocks
// connected as in the receiver, one clock domain. The excisor -> detector
// link is brought out as a tap (link_*) so the bench can check every
// sample on it. The beat and detection counters are testbench
// instrumentation for the status checks.

`include "status_words.vh"

module bootstrap_frontend_tb #(
    parameter WINDOW_HEX  = "line_excisor_window.hex",
    parameter TWIDDLE_HEX = "fft_twiddles_2k.hex",
    parameter NCO_HEX     = "bootstrap_nco.hex"
) (
    input  wire        clk,
    input  wire        rst,
    input  wire [15:0] cfg_threshold_q4,
    input  wire [15:0] cfg_threshold_q15,
    output wire        le_threshold_invalid,

    input  wire [31:0] s_axis_tdata,
    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,
    input  wire        s_axis_tlast,

    output wire [`BOOTSTRAP_DETECTION_WIDTH-1:0] m_axis_tdata,
    output wire        m_axis_tvalid,
    input  wire        m_axis_tready,
    output wire        m_axis_tlast,

    output wire [31:0] link_tdata,
    output wire        link_fire,
    output wire        le_mon_valid,
    output wire [7:0]  le_mon_excised,
    output wire        le_mon_capped,
    output wire        bd_mon_valid,
    output wire [31:0] bd_mon_metric,
    output wire [31:0] bd_mon_cfo_hz,

    output reg  [31:0] link_beats,  // samples the excisor handed on
    output reg  [15:0] detections   // status words accepted
);

    wire link_tvalid, link_tready, link_tlast;

    line_excisor #(
        .WINDOW_HEX  (WINDOW_HEX),
        .TWIDDLE_HEX (TWIDDLE_HEX)
    ) u_excisor (
        .clk                   (clk),
        .rst                   (rst),
        .cfg_threshold_q4      (cfg_threshold_q4),
        .cfg_threshold_invalid (le_threshold_invalid),
        .s_axis_tdata          (s_axis_tdata),
        .s_axis_tvalid         (s_axis_tvalid),
        .s_axis_tready         (s_axis_tready),
        .s_axis_tlast          (s_axis_tlast),
        .m_axis_tdata          (link_tdata),
        .m_axis_tvalid         (link_tvalid),
        .m_axis_tready         (link_tready),
        .m_axis_tlast          (link_tlast),
        .mon_valid             (le_mon_valid),
        .mon_excised           (le_mon_excised),
        .mon_capped            (le_mon_capped)
    );

    bootstrap_detector #(
        .NCO_HEX (NCO_HEX)
    ) u_detector (
        .clk               (clk),
        .rst               (rst),
        .cfg_threshold_q15 (cfg_threshold_q15),
        .s_axis_tdata      (link_tdata),
        .s_axis_tvalid     (link_tvalid),
        .s_axis_tready     (link_tready),
        .s_axis_tlast      (link_tlast),
        .m_axis_tdata      (m_axis_tdata),
        .m_axis_tvalid     (m_axis_tvalid),
        .m_axis_tready     (m_axis_tready),
        .m_axis_tlast      (m_axis_tlast),
        .mon_valid         (bd_mon_valid),
        .mon_metric        (bd_mon_metric),
        .mon_cfo_hz        (bd_mon_cfo_hz)
    );

    assign link_fire = link_tvalid && link_tready;

    always @(posedge clk) begin
        if (rst) begin
            link_beats <= 32'd0;
            detections <= 16'd0;
        end else begin
            if (link_fire)
                link_beats <= link_beats + 32'd1;
            if (m_axis_tvalid && m_axis_tready)
                detections <= detections + 16'd1;
        end
    end

endmodule
