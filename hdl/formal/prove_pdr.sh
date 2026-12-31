#!/usr/bin/env bash
# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
# prove_pdr.sh — unbounded proof of a .sby job's `prove` task with ABC PDR,
# or a bounded counterexample search for mutant (non-vacuity) checks
#
# For harnesses whose datapath is too heavy for smtbmc/z3 (bootstrap_detector:
# z3 cannot finish even a depth-2 BMC, while PDR proves it in under a
# second). The job's .sby file stays the single source of truth for the
# model: sby builds the AIG exactly as it would for its own `abc pdr`
# engine, then this script runs ABC itself.
#
# Why not let sby run PDR: SBY 0.68's ABC-engine result parser expects an
# "asserts" key in the witness map that Yosys 0.33's write_aiger does not
# emit, so sby crashes (KeyError: 'asserts') after PDR has already
# finished. See hdl/docs/toolchain.md. sby's own exit status is therefore
# ignored, but only after checking that its AIG stage finished cleanly in a
# fresh workdir -- a model-generation failure still fails this script.
#
# Both modes run under a time limit and report running out of it as
# UNDECIDED (exit 2), never as a pass and never as a hang:
#   default   unbounded proof, one assertion at a time: each assertion's
#             sequential cone (&cone) is proved on its own, PDR_PARALLEL
#             (default 4) at once, by k-induction up to IND_FRAMES
#             (default 8; base case by bmc3) within IND_TIMEOUT seconds
#             (default 60) or else PDR within PDR_TIMEOUT
#             seconds (default 1800); a cone left with no latches (its
#             output a function of inputs only) is a SAT check instead,
#             since ind and pdr reject a combinational network. PASS only
#             when every assertion is proved. (bootstrap_detector's
#             arming-at-holdoff check closes by 3-induction in a second but
#             not by PDR in 40 minutes.)
#             Proving them separately is sound (constraints are folded
#             into every cone) and far cheaper: the joint model of
#             bootstrap_detector or line_excisor never converged, while
#             most cones prove in seconds. PDR is a proof engine; it finds
#             shallow counterexamples quickly but stalls on deep ones.
#   --bounded bounded BMC (bmc3) as the job's own check, for a harness
#             whose PDR proof does not close: PASS only when all
#             BMC_FRAMES frames are checked with no assertion failing
#             (bounded, not a proof); a counterexample is FAIL, and
#             running out of BMC_TIMEOUT first is UNDECIDED.
#   --mutant  bounded BMC (bmc3, up to BMC_FRAMES frames, default 600, and
#             BMC_TIMEOUT seconds, default 1800) for checking that a
#             deliberately broken RTL *fails*. Use this, not PDR, for
#             mutants: e.g. a bootstrap_detector bug that needs two full
#             samples (~160 frames) ran PDR for 14 hours without a result,
#             while bmc3 found it in under two minutes.
#
# Work directory and log go under FORMAL_BUILD (default hdl/build/formal).
# A job may set its own defaults for these variables in its .sby file, on
# a line "# prove_pdr: NAME=value ..." (the environment still wins), so the
# settings its proof needs stay with its model.
#
# Usage: hdl/formal/prove_pdr.sh [--bounded|--mutant] <job>   (e.g. bootstrap_detector)
set -euo pipefail

mode=prove
case "${1:-}" in
    --mutant) mode=mutant; shift ;;
    --bounded) mode=bounded; shift ;;
esac
job="${1:?usage: prove_pdr.sh [--bounded|--mutant] <job>}"
cd "$(dirname "${BASH_SOURCE[0]}")"
build="${FORMAL_BUILD:-../build/formal}"
mkdir -p "$build"
workdir="$build/${job}_prove"
log="$build/$job.prove_pdr.log"

while read -r setting; do
    name="${setting%%=*}"
    case "$name" in
        IND_FRAMES|IND_TIMEOUT|PDR_TIMEOUT|PDR_PARALLEL|BMC_FRAMES|BMC_TIMEOUT)
            if [[ -z "${!name:-}" ]]; then export "$name=${setting#*=}"; fi ;;
        *) echo "prove_pdr: unknown setting $setting in $job.sby" >&2; exit 1 ;;
    esac
done < <(sed -n 's/^# prove_pdr: //p' "$job.sby" | tr ' ' '\n' | grep -v '^$' || true)

rm -rf "$workdir"
# sby is only wanted for the AIG: its own `abc pdr` engine run would have
# no time limit, so `true` stands in for its ABC and the one real,
# time-limited ABC run is the one below.
sby -f --abc "$(command -v true)" -d "$workdir" "$job.sby" prove >"$log" 2>&1 || true

if ! grep -q '\] aig: finished (returncode=0)' "$log"; then
    echo "prove_pdr: sby did not produce the AIG model; see $log" >&2
    exit 1
fi

aig="$workdir/model/design_aiger.aig"
# scleanup drops latches outside every assertion's cone and merges
# constant/equivalent ones (sound; halves bootstrap_detector's model).
if [[ "$mode" == prove ]]; then
    # Assertion i is AIG output i; the witness map lists them in order.
    names=()
    while IFS= read -r n; do names+=("$n"); done < <(python3 -c \
        'import json, sys; [print(a[1]) for a in json.load(open(sys.argv[1]))["asserts"]]' \
        "$workdir/model/design_aiger.ywa")
    # Each cone: k-induction first (ABC's ind is the inductive step only,
    # so bmc3 over the same IND_FRAMES checks the base case), then PDR.
    prove_cone() {
        local i=$1 k=${IND_FRAMES:-8} cone ind base stats sat
        cone="read_aiger $aig; fold; strash; &get; &cone -O $i; &put; scleanup"
        # A cone with no latches left (an output tied off) is a plain SAT
        # question; ind and pdr refuse a combinational network.
        stats="$(yosys-abc -c "$cone; print_stats" 2>&1 | sed 's/\x1b\[[0-9;]*m//g')"
        if grep -qE 'lat = +0 ' <<< "$stats"; then
            sat="$(yosys-abc -c "$cone; sat" 2>&1)"
            if grep -q 'UNSATISFIABLE' <<< "$sat"; then
                printf '%s\nProperty proved (combinational cone)\n' "$sat"
            elif grep -q 'SATISFIABLE' <<< "$sat"; then
                printf '%s\nOutput %s asserted in frame 0 (combinational cone)\n' "$sat" "$i"
            else
                printf '%s\n' "$sat"  # no verdict: counted UNDECIDED below
            fi
            return
        fi
        ind="$(yosys-abc -c "$cone; ind -F $k -T ${IND_TIMEOUT:-60}" 2>&1)"
        if grep -q 'Networks are equivalent' <<< "$ind"; then
            base="$(yosys-abc -c "$cone; bmc3 -F $k" 2>&1)"
            if grep -q "No output asserted in $k frames" <<< "$base"; then
                printf '%s\n%s\nProperty proved (k-induction, k <= %s)\n' "$ind" "$base" "$k"
                return
            fi
        fi
        yosys-abc -c "$cone; pdr -T ${PDR_TIMEOUT:-1800}" 2>&1
    }
    for i in "${!names[@]}"; do
        while [[ $(jobs -rp | wc -l) -ge ${PDR_PARALLEL:-4} ]]; do wait -n || true; done
        prove_cone "$i" >"$workdir/pdr_$i.log" 2>&1 &
    done
    wait
    proved=0
    failed=()
    undecided=()
    for i in "${!names[@]}"; do
        out="$(sed 's/\x1b\[[0-9;]*m//g' "$workdir/pdr_$i.log")"
        echo "== assertion $i ${names[$i]}" >> "$log"
        echo "$out" >> "$log"
        if grep -q 'Property proved' <<< "$out"; then
            proved=$((proved + 1))
        elif grep -q 'asserted in frame' <<< "$out"; then
            failed+=("${names[$i]}")
        else
            undecided+=("${names[$i]}")
        fi
    done
    total=${#names[@]}
    if [[ ${#failed[@]} -gt 0 ]]; then
        echo "prove_pdr: $job FAIL: counterexample for ${failed[*]}" >&2
        echo "full log: $log" >&2
        exit 1
    elif [[ ${#undecided[@]} -gt 0 ]]; then
        echo "prove_pdr: $job UNDECIDED: $proved of $total assertions proved; no result" \
             "within PDR's ${PDR_TIMEOUT:-1800}s limit (or a solver error, see the log) on" \
             "${undecided[*]}" >&2
        echo "full log: $log" >&2
        exit 2
    fi
    echo "prove_pdr: $job PASS (all $total assertions proved, unbounded)"
    exit 0
fi

abc_cmd="read_aiger $aig; fold; strash; scleanup; bmc3 -F ${BMC_FRAMES:-600} -T ${BMC_TIMEOUT:-1800}"
abc_out="$(yosys-abc -c "$abc_cmd" 2>&1)"
echo "$abc_out" >> "$log"

cex="$(grep -E 'asserted in frame' <<< "$abc_out" || true)"
frames="${BMC_FRAMES:-600}"
if [[ "$mode" == bounded ]]; then
    if [[ -n "$cex" ]]; then
        echo "prove_pdr: $job FAIL: $cex" >&2
        echo "full log: $log" >&2
        exit 1
    elif grep -q "No output asserted in $frames frames" <<< "$abc_out"; then
        echo "prove_pdr: $job PASS (bounded: no assertion fails within $frames frames)"
    else
        echo "prove_pdr: $job UNDECIDED: bmc3 hit its ${BMC_TIMEOUT:-1800}s limit before $frames frames" >&2
        echo "full log: $log" >&2
        exit 2
    fi
else
    if [[ -n "$cex" ]]; then
        echo "prove_pdr: $job mutant caught: $cex"
    else
        echo "prove_pdr: $job mutant NOT caught within ${BMC_FRAMES:-600} frames /" \
             "${BMC_TIMEOUT:-1800}s -- raise the bounds or strengthen the harness" >&2
        echo "full log: $log" >&2
        exit 2
    fi
fi
