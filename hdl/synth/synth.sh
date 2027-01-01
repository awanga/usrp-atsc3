#!/usr/bin/env bash
# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
# synth.sh — technology-independent Yosys synthesis check for every RTL top
#
# Generic gates only (no vendor library): proves each block elaborates and
# synthesizes cleanly and reports its size. A block fails if Yosys errors,
# prints any warning, infers a latch, or `check -assert` finds a
# multiple-driver, undriven or combinational-loop problem, or runs past
# SYNTH_TIMEOUT seconds (default 600). Inferred memories are counted from
# the $mem_v2 cells left after Yosys's coarse pass, before technology
# mapping turns them into gates.
#
# Logs go to hdl/build/synth/<top>.log. Prints PASS/FAIL per top and a
# summary; exits nonzero if any top fails.
#
# Usage: hdl/synth/synth.sh [top ...]   (default: every top below)
set -euo pipefail

HDL_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RTL_DIR="${HDL_RTL_DIR:-$HDL_ROOT/rtl}"
LOG_DIR="$HDL_ROOT/build/synth"
mkdir -p "$LOG_DIR"

declare -A SOURCES=(
    [axi4s_skid_buffer]="common/axi4s_skid_buffer.v"
    [udiv_seq]="common/udiv_seq.v"
    [cordic]="common/cordic.v"
    [bootstrap_detector]="sync/bootstrap_detector.v common/cordic.v common/udiv_seq.v"
    [line_excisor]="sync/line_excisor.v ofdm/fft_engine.v"
    [polyphase_fir]="sync/polyphase_fir.v"
    [timing_recovery]="sync/timing_recovery.v sync/polyphase_fir.v"
    [cp_removal]="ofdm/cp_removal.v"
    [fft_engine]="ofdm/fft_engine.v"
    [freq_correction]="sync/freq_correction.v common/cordic.v"
    [pilot_extractor]="ofdm/pilot_extractor.v ofdm/pilot_additional_cp_lut.v"
    [complex_divider]="channel/complex_divider.v common/udiv_seq.v"
    [linear_interp]="channel/linear_interp.v common/udiv_seq.v"
    [constellation_demapper]="ofdm/constellation_demapper.v"
    [equalizer]="channel/equalizer.v common/udiv_seq.v"
    [h_average]="channel/h_average.v"
    [freq_deinterleaver]="ofdm/freq_deinterleaver.v"
    [cell_deinterleaver]="ofdm/cell_deinterleaver.v"
    [cti_deinterleaver]="ofdm/cti_deinterleaver.v"
    [time_deinterleaver]="ofdm/time_deinterleaver.v ofdm/cti_deinterleaver.v ofdm/cell_deinterleaver.v"
    [channel_estimator]="channel/channel_estimator.v channel/linear_interp.v channel/h_average.v common/udiv_seq.v"
    [plp_cell_extractor]="framing/plp_cell_extractor.v"
    [bit_deinterleaver]="fec/bit_deinterleaver.v"
    [ldpc_decoder]="fec/ldpc_decoder.v"
    [bch_decoder]="fec/bch_decoder.v"
)
# Extra Yosys commands run after reading the sources, per top.
declare -A SETUP=(
    [bootstrap_detector]="chparam -set NCO_HEX \"$RTL_DIR/sync/bootstrap_nco.hex\" bootstrap_detector;"
    [line_excisor]="chparam -set WINDOW_HEX \"$RTL_DIR/sync/line_excisor_window.hex\" line_excisor; chparam -set TWIDDLE_HEX \"$RTL_DIR/ofdm/fft_twiddles_2k.hex\" line_excisor;"
    [fft_engine]="chparam -set TWIDDLE_HEX \"$RTL_DIR/ofdm/fft_twiddles.hex\" fft_engine;"
    [constellation_demapper]="chparam -set NUC2D_HEX \"$RTL_DIR/ofdm/nuc2d.hex\" constellation_demapper; chparam -set NUC1D_HEX \"$RTL_DIR/ofdm/nuc1d.hex\" constellation_demapper;"
    [pilot_extractor]="chparam -set CP_ROM_HEX \"$RTL_DIR/ofdm/pilot_cp_positions.hex\" pilot_extractor;"
    [bit_deinterleaver]="chparam -set GROUP_HEX \"$RTL_DIR/fec/bit_group_order.hex\" bit_deinterleaver;"
    [ldpc_decoder]="chparam -set META_HEX \"$RTL_DIR/fec/ldpc_meta.hex\" -set CLASS_HEX \"$RTL_DIR/fec/ldpc_classes.hex\" -set ENTRY_HEX \"$RTL_DIR/fec/ldpc_entries.hex\" ldpc_decoder;"
)
TOPS=(axi4s_skid_buffer udiv_seq cordic bootstrap_detector line_excisor polyphase_fir
    timing_recovery cp_removal fft_engine freq_correction pilot_extractor
    complex_divider linear_interp h_average channel_estimator equalizer constellation_demapper
    freq_deinterleaver cell_deinterleaver cti_deinterleaver time_deinterleaver
    plp_cell_extractor bit_deinterleaver ldpc_decoder bch_decoder)
[[ $# -gt 0 ]] && TOPS=("$@")

pass=0
fail=0
for top in "${TOPS[@]}"; do
    log="$LOG_DIR/$top.log"
    reads=""
    for s in ${SOURCES[$top]}; do
        reads+="read_verilog -I$RTL_DIR/include -I$(dirname "$RTL_DIR/$s") $RTL_DIR/$s; "
    done
    script="$reads ${SETUP[$top]:-}
        hierarchy -check -top $top;
        synth -flatten -top $top -run :fine;
        select -assert-none t:\$dlatch t:\$adlatch t:\$dlatchsr t:\$sr;
        tee -o $LOG_DIR/$top.mem dump t:\$mem_v2;
        techmap; opt -fast;
        abc -fast -g AND,NAND,OR,NOR,XOR,XNOR,ANDNOT,ORNOT,MUX;
        opt_clean;
        check -assert;
        tee -o $LOG_DIR/$top.stat stat"
    # A script file, not -p: Yosys 0.52's -p treats the commas in abc's gate
    # list as command separators.
    printf '%s\n' "$script" >"$LOG_DIR/$top.ys"
    if timeout "${SYNTH_TIMEOUT:-600}" yosys -q -l "$log" -s "$LOG_DIR/$top.ys" >/dev/null 2>&1 &&
        ! grep -q '^Warning' "$log"; then
        cells=$(awk '/Number of cells:/ {n = $4} END {print n}' "$LOG_DIR/$top.stat")
        rambits=$(awk '/parameter .SIZE / {s = $3} /parameter .WIDTH / {t += s * $3} END {print t + 0}' \
            "$LOG_DIR/$top.mem")
        echo "PASS synth $top (gates=$cells, RAM/ROM bits=$rambits)"
        pass=$((pass + 1))
    else
        echo "FAIL synth $top (see ${log#"$HDL_ROOT"/})"
        grep -E '^(Warning|ERROR)' "$log" | head -10 | sed 's/^/    /'
        fail=$((fail + 1))
    fi
done

echo "synth: $pass passed, $fail failed"
[[ $pass -gt 0 && $fail -eq 0 ]]
