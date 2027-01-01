#!/usr/bin/env bash
# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
# run_formal.sh — run every formal harness under hdl/formal/
#
# smtbmc jobs run all tasks of their .sby file (prove + cover); the
# PDR_JOBS run through prove_pdr.sh (see its header), then their cover
# task if they have one. Each
# job has its own wall-clock limit (FORMAL_TIMEOUT seconds, default 900);
# running out of time is a failure, never a pass.
#
# Work directories and logs go to FORMAL_BUILD (default hdl/build/formal).
# Prints PASS/FAIL per job and a summary; exits nonzero if any job fails.
#
# Usage: hdl/formal/run_formal.sh [job ...]   (default: every job below)
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")"
export FORMAL_BUILD="${FORMAL_BUILD:-$(cd .. && pwd)/build/formal}"
mkdir -p "$FORMAL_BUILD"

SBY_JOBS=(axi4s_skid_buffer udiv_seq cordic cp_removal timing_recovery fft_engine freq_correction pilot_extractor complex_divider linear_interp equalizer constellation_demapper freq_deinterleaver cell_deinterleaver plp_cell_extractor ldpc_decoder)
PDR_JOBS=(bootstrap_detector line_excisor cti_deinterleaver bit_deinterleaver bit_deinterleaver_io bit_deinterleaver_q bch_decoder)
jobs=("${SBY_JOBS[@]}" "${PDR_JOBS[@]}")
[[ $# -gt 0 ]] && jobs=("$@")

limit="${FORMAL_TIMEOUT:-900}"
pass=0
fail=0
for job in "${jobs[@]}"; do
    log="$FORMAL_BUILD/$job.log"
    start=$SECONDS
    if [[ " ${PDR_JOBS[*]} " == *" $job "* ]]; then
        cmd=(./prove_pdr.sh "$job")
        # A PDR job's cover task, if any, runs on smtbmc after the proof.
        if grep -qx 'cover' "$job.sby"; then
            # shellcheck disable=SC2016  # $1, $2 are bash -c's arguments
            cmd=(bash -c './prove_pdr.sh "$1" && sby -f --prefix "$2" "$1.sby" cover' _ "$job"
                "$FORMAL_BUILD/$job")
        fi
    else
        cmd=(sby -f --prefix "$FORMAL_BUILD/$job" "$job.sby")
    fi
    if timeout "$limit" "${cmd[@]}" >"$log" 2>&1; then
        echo "PASS formal $job ($((SECONDS - start)) s)"
        pass=$((pass + 1))
    else
        rc=$?
        reason="see ${log}"
        [[ $rc -eq 124 ]] && reason="timed out after ${limit} s; $reason"
        echo "FAIL formal $job ($reason)"
        grep -E 'FAIL|failed|Assert|UNDECIDED|ERROR' "$log" | head -5 | sed 's/^/    /' || true
        fail=$((fail + 1))
    fi
done

echo "formal: $pass passed, $fail failed"
[[ $pass -gt 0 && $fail -eq 0 ]]
