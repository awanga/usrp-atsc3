#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
"""
e2e_offline_test.py — End-to-end offline receiver test

Runs the receiver's GNU Radio blocks on recorded IQ captures and checks
each stage against the capture's own annotations. The target chain is

  IQ file -> Bootstrap -> OFDM -> Equalization -> Demapper ->
  Deinterleaver -> FEC -> ALP Demux -> ROUTE Parser -> Service Discovery

Stages run today:
  - gr_bootstrap: file source -> GNU Radio rational resampler to
    6.144 MS/s -> atsc3.bootstrap_detect. Every bootstrap annotated in
    the .sigmf-meta (capture_iq.py's A/321 matched filter, independent of
    the block) must get one "bootstrap_start" tag at its position, with a
    "cfo_hz" tag close to the annotated CFO, and no tag may be unmatched.
  - gr_blocks: the module exports every receiver block.
The stages after the bootstrap are listed as not run until the receive
chain (L1-Basic onwards) is wired; this is not yet the MVP gate.

Exit status: 0 all stages run passed, 1 a stage failed, 77 no capture.
Needs the build tree's Python module: run with build/python on
PYTHONPATH (ctest does this), or after `cmake --install`.
"""

import argparse
import json
import os
import sys
import time
from fractions import Fraction
from pathlib import Path

import numpy as np

# gnuradio extends its package path when first imported, so the build
# tree must be on sys.path before that.
build_python = Path(__file__).resolve().parent.parent.parent / "build" / "python"
if (build_python / "gnuradio" / "atsc3").is_dir():
    sys.path.insert(0, str(build_python))

try:
    import pmt
    from gnuradio import atsc3, blocks, filter, gr
    from gnuradio.filter import firdes

    GR_IMPORT_ERROR = None
except ImportError as e:
    GR_IMPORT_ERROR = str(e)

BOOTSTRAP_RATE_HZ = 6.144e6
# bootstrap_detect passes its input through kLatency samples late and tags
# the output item that carries the start of symbol 0
# (blocks/atsc3_bootstrap_detect.h).
BLOCK_LATENCY = 8192
SYMBOL0_LEN = 3072  # A/321: 3072 samples at 6.144 MS/s
# The block reports a bootstrap a few samples after symbol 0 ends.
DETECTION_MARGIN = 2 * SYMBOL0_LEN
# Bootstrap passband +-2.25 MHz plus CFO; the transition ends below the
# 3.072 MHz output Nyquist.
RESAMPLER_CUTOFF_HZ = 2.6e6
RESAMPLER_TRANSITION_HZ = 0.4e6
# Output samples. The tag is the detector's timing, before BootstrapDecoder
# refines it; multipath moves the repetition peak off the matched filter's
# strongest path (up to 3.4 samples on ch33). A false trigger on a later
# bootstrap symbol would be 3072 samples off.
TIMING_TOLERANCE = 16.0
CFO_TOLERANCE_HZ = 50.0

RECEIVER_BLOCKS = [
    "bootstrap_detect",
    "ofdm_demod",
    "channel_eq",
    "constellation_demapper",
    "cell_deinterleaver",
    "freq_deinterleaver",
    "time_deinterleaver",
    "fec_decode",
    "alp_demux",
    "route_parser",
    "service_guide",
    "service_selector",
    "l1_monitor",
]
OPTIONAL_BLOCKS = {"av_player": "needs FFmpeg and GStreamer at build time"}
NOT_RUN = [
    "bootstrap decode (A/321 signaling)",
    "L1-Basic / L1-Detail",
    "OFDM data symbols and equalization",
    "demap, de-interleave, LDPC/BCH",
    "ALP demux, ROUTE, service discovery",
]


def load_sigmf(data_path: str) -> tuple:
    """(samples as a read-only memmap, metadata) of a SigMF capture."""
    with open(data_path.replace(".sigmf-data", ".sigmf-meta")) as f:
        meta = json.load(f)
    dtype = meta["global"]["core:datatype"]
    if dtype != "cf32_le":
        raise ValueError(f"unsupported core:datatype {dtype}")
    return np.memmap(data_path, dtype=np.complex64, mode="r"), meta


def is_lfs_pointer(path: Path) -> bool:
    with open(path, "rb") as f:
        return f.read(40).startswith(b"version https://git-lfs")


def run_bootstrap_flowgraph(data_path: str, fs: float) -> tuple:
    """Run the resampler and bootstrap_detect; (tags, resampler delay)."""

    class TagSink(gr.sync_block):
        def __init__(self):
            gr.sync_block.__init__(self, "tag_sink", [np.complex64], None)
            self.tags = []

        def work(self, input_items, output_items):
            n = len(input_items[0])
            for t in self.get_tags_in_window(0, 0, n):
                key = pmt.symbol_to_string(t.key)
                self.tags.append((t.offset, key, pmt.to_double(t.value)))
            return n

    ratio = Fraction(int(BOOTSTRAP_RATE_HZ), int(round(fs)))
    interp, decim = ratio.numerator, ratio.denominator
    taps = firdes.low_pass(
        interp, fs * interp, RESAMPLER_CUTOFF_HZ, RESAMPLER_TRANSITION_HZ
    )
    # Group delay at the output rate. rational_resampler keeps one phase's
    # taps of input history, which advances its output by that many
    # input samples.
    taps_per_phase = -(-len(taps) // interp)
    delay = (len(taps) - 1) / 2 / decim - (taps_per_phase - 1) * float(ratio)

    tb = gr.top_block()
    src = blocks.file_source(gr.sizeof_gr_complex, data_path, False)
    # As in apps/atsc3_rx.grc (rational_resampler_0).
    resampler = filter.rational_resampler_ccf(interp, decim, taps)
    detect = atsc3.bootstrap_detect(0.02)
    sink = TagSink()
    tb.connect(src, resampler, detect, sink)
    tb.run()
    return sink.tags, delay


def check_gr_bootstrap(data_path: str, samples, meta: dict) -> dict:
    """bootstrap_detect's tags against the capture's bootstrap annotations."""
    print("\n=== GNU Radio bootstrap_detect ===")
    if GR_IMPORT_ERROR:
        print(f"  ERROR: GNU Radio module not importable: {GR_IMPORT_ERROR}")
        return {"success": False, "error": GR_IMPORT_ERROR}

    fs = float(meta["global"]["core:sample_rate"])
    rate = BOOTSTRAP_RATE_HZ / fs
    start = time.monotonic()
    tags, delay = run_bootstrap_flowgraph(data_path, fs)
    print(f"  Flowgraph ran in {time.monotonic() - start:.1f} s")

    starts = {o: v for o, k, v in tags if k == "bootstrap_start"}
    cfos = {o: v for o, k, v in tags if k == "cfo_hz"}
    n_out = len(samples) * rate
    expected = []
    for a in meta.get("annotations", []):
        if "atsc3:cfo_hz" not in a:
            continue
        at = a["core:sample_start"] * rate + delay
        if at + SYMBOL0_LEN + DETECTION_MARGIN <= n_out:
            expected.append((at + BLOCK_LATENCY, a["atsc3:cfo_hz"]))
    if not expected:
        print("  ERROR: no bootstrap annotation in the .sigmf-meta")
        return {"success": False, "error": "no annotations"}

    errors = []
    matched = set()
    timing, cfo_err = [], []
    for at, ann_cfo in expected:
        near = [o for o in starts if abs(o - at) <= TIMING_TOLERANCE]
        if len(near) != 1:
            errors.append(f"{len(near)} tags near output sample {at:.1f}")
            continue
        o = near[0]
        matched.add(o)
        timing.append(o - at)
        if o not in cfos:
            errors.append(f"no cfo_hz tag at {o}")
            continue
        cfo_err.append(cfos[o] - ann_cfo)
        if abs(cfo_err[-1]) > CFO_TOLERANCE_HZ:
            errors.append(f"CFO {cfos[o]:.1f} Hz at {o}, annotated {ann_cfo:.1f} Hz")
    for o in sorted(set(starts) - matched):
        errors.append(f"unannotated bootstrap_start at {o}")

    metrics = [starts[o] for o in matched]
    print(f"  Annotated bootstraps: {len(expected)}, tagged: {len(starts)}")
    if timing:
        print(
            f"  Timing vs annotation: {min(timing):+.2f} .. {max(timing):+.2f} samples"
        )
    if cfo_err:
        print(
            f"  CFO vs annotation: {min(cfo_err):+.1f} .. {max(cfo_err):+.1f} Hz"
            f" (tag CFO mean {np.mean([cfos[o] for o in matched]):.1f} Hz)"
        )
    if metrics:
        print(f"  Metric: {min(metrics):.3f} .. {max(metrics):.3f}")
    for e in errors[:10]:
        print(f"  ERROR: {e}")
    return {
        "success": not errors,
        "annotated": len(expected),
        "tagged": len(starts),
        "errors": errors,
    }


def check_gr_blocks() -> dict:
    """The module exports every receiver block."""
    print("\n=== GNU Radio block availability ===")
    if GR_IMPORT_ERROR:
        print(f"  ERROR: GNU Radio module not importable: {GR_IMPORT_ERROR}")
        return {"success": False, "missing": RECEIVER_BLOCKS}
    missing = [b for b in RECEIVER_BLOCKS if not hasattr(atsc3, b)]
    for b in RECEIVER_BLOCKS:
        print(f"  [{'MISSING' if b in missing else 'OK'}] {b}")
    for b, why in OPTIONAL_BLOCKS.items():
        state = "OK" if hasattr(atsc3, b) else f"not built: {why}"
        print(f"  [{state}] {b}")
    return {"success": not missing, "missing": missing}


def run_offline_test(capture_file: str) -> dict:
    """Run every stage on one capture."""
    print("=" * 60)
    print(f"Capture: {capture_file}")
    samples, meta = load_sigmf(capture_file)
    fs = float(meta["global"]["core:sample_rate"])
    print(
        f"Samples: {len(samples):,} ({len(samples) / fs:.2f} s at {fs / 1e6:.3f} MS/s)"
    )
    hw = meta["global"].get("core:hw")
    if hw:
        print(f"Hardware: {hw}")

    results = {
        "capture_file": capture_file,
        "tests": {
            "gr_bootstrap": check_gr_bootstrap(capture_file, samples, meta),
            "gr_blocks": check_gr_blocks(),
        },
        "not_run": NOT_RUN,
    }
    results["success"] = all(t["success"] for t in results["tests"].values())
    print("\nSummary:")
    for name, r in results["tests"].items():
        print(f"  {name}: {'PASS' if r['success'] else 'FAIL'}")
    for name in NOT_RUN:
        print(f"  {name}: NOT RUN (not wired yet)")
    return results


def main() -> int:
    parser = argparse.ArgumentParser(description="ATSC 3.0 end-to-end offline test")
    parser.add_argument(
        "captures", nargs="*", help="IQ captures (.sigmf-data); default: test/captures"
    )
    parser.add_argument("--json", "-j", action="store_true", help="print JSON results")
    args = parser.parse_args()

    captures = args.captures
    if not captures:
        captures_dir = Path(__file__).resolve().parent.parent / "captures"
        captures = [
            str(p)
            for p in sorted(captures_dir.glob("*.sigmf-data"))
            if not is_lfs_pointer(p)
        ]
    if not captures:
        print("No IQ captures found (git-lfs pointers are ignored; run `git lfs pull`)")
        return 77
    for c in captures:
        if not os.path.exists(c):
            print(f"ERROR: no such capture: {c}")
            return 1

    results = [run_offline_test(c) for c in captures]
    if args.json:
        print(json.dumps(results, indent=2))
    ok = all(r["success"] for r in results)
    print(
        f"\nOverall: {'PASS' if ok else 'FAIL'} ({len(results)} capture(s));"
        " stages after the bootstrap not run"
    )
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
