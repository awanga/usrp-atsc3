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
  - gr_frame_receiver: file source -> atsc3.frame_receiver -> alp_demux
    over the first FRAMES Frames. A short first run reads the PLPs from
    the "frame" messages; the PLP checked is the first QPSK one with a
    code rate of 4/15 or lower (the replay tests' robust PLPs). Every
    Frame must decode with its bootstrap within BOOTSTRAP_TOLERANCE input
    samples of an annotation, and every FEC Block of the PLP must pass
    BCH. alp_demux must report no error, ALP bytes must yield packets, and
    each IP packet must agree with its own IPv4 header (total length and
    header checksum). In these captures PLP 16 is padding apart from one
    IPv4 packet on ch33.
  - gr_alp_demux: alp_demux on hand-built A/330 packets (Table 5.1): a
    lone packet must come out after the input ends, and an "alp_resync"
    tag must drop the partial packet ahead of it.
  - gr_blocks: the module exports every receiver block.
ROUTE and service discovery are listed as not run; this is not yet the
MVP gate.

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
FRAMES = 14  # a 512-row CTI needs 8 Frames to fill
BOOTSTRAP_TOLERANCE = 8.0  # input samples (multipath, see TIMING_TOLERANCE)

RECEIVER_BLOCKS = [
    "bootstrap_detect",
    "ofdm_demod",
    "channel_eq",
    "constellation_demapper",
    "cell_deinterleaver",
    "freq_deinterleaver",
    "time_deinterleaver",
    "fec_decode",
    "frame_receiver",
    "alp_demux",
    "route_parser",
    "service_guide",
    "service_selector",
    "l1_monitor",
]
OPTIONAL_BLOCKS = {"av_player": "needs FFmpeg and GStreamer at build time"}
NOT_RUN = [
    "ROUTE, service discovery",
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


def run_frame_receiver(data_path: str, fs: float, plp_id: int, n: int) -> dict:
    """file source (n samples) -> frame_receiver -> alp_demux."""

    class PacketCounter(gr.sync_block):
        def __init__(self):
            gr.sync_block.__init__(self, "packet_counter", [np.uint8], None)
            self.packets = 0
            self.bytes = 0

        def work(self, input_items, output_items):
            n_in = len(input_items[0])
            for t in self.get_tags_in_window(0, 0, n_in):
                self.packets += pmt.symbol_to_string(t.key) == "packet_len"
            self.bytes += n_in
            return n_in

    tb = gr.top_block()
    src = blocks.file_source(gr.sizeof_gr_complex, data_path, False)
    head = blocks.head(gr.sizeof_gr_complex, n)
    rx = atsc3.frame_receiver(fs, plp_id, 1.0)
    alp_bytes = blocks.vector_sink_b()
    demux = atsc3.alp_demux(plp_id)
    packets = PacketCounter()
    frames = blocks.message_debug()
    ip = blocks.message_debug()
    tb.connect(src, head, rx, alp_bytes)
    tb.connect(rx, demux, packets)
    tb.msg_connect(rx, "frame", frames, "store")
    tb.msg_connect(demux, "ip_packets", ip, "store")
    tb.run()
    ip_packets = [
        bytes(
            pmt.u8vector_elements(
                pmt.dict_ref(ip.get_message(i), pmt.intern("data"), pmt.PMT_NIL)
            )
        )
        for i in range(ip.num_messages())
    ]
    return {
        "frames": [
            pmt.to_python(frames.get_message(i)) for i in range(frames.num_messages())
        ],
        "alp_bytes": len(alp_bytes.data()),
        "alp_packets": packets.packets,
        "alp_errors": demux.get_error_count(),
        "ip_packets": ip_packets,
        "fec_blocks": rx.fec_blocks(),
        "fec_blocks_ok": rx.fec_blocks_ok(),
    }


def ipv4_header_error(packet: bytes) -> str:
    """An IP packet disagreeing with its own IPv4 header (RFC 791), or ''."""
    if len(packet) < 20 or packet[0] >> 4 != 4:
        return f"{len(packet)}-byte packet is not IPv4"
    header = (packet[0] & 0x0F) * 4
    total = int.from_bytes(packet[2:4], "big")
    if total != len(packet):
        return f"IPv4 total length {total}, {len(packet)} bytes delivered"
    s = sum(int.from_bytes(packet[i : i + 2], "big") for i in range(0, header, 2))
    while s >> 16:
        s = (s & 0xFFFF) + (s >> 16)
    return "" if s == 0xFFFF else f"IPv4 header checksum fails ({total}-byte packet)"


def check_gr_frame_receiver(data_path: str, meta: dict) -> dict:
    """frame_receiver + alp_demux over the first FRAMES Frames."""
    print("\n=== GNU Radio frame_receiver -> alp_demux ===")
    if GR_IMPORT_ERROR:
        print(f"  ERROR: GNU Radio module not importable: {GR_IMPORT_ERROR}")
        return {"success": False, "error": GR_IMPORT_ERROR}
    fs = float(meta["global"]["core:sample_rate"])
    if fs <= BOOTSTRAP_RATE_HZ:
        print("  SKIP: capture at the bootstrap rate (synthetic, no Preamble)")
        return {"success": True, "skipped": True}
    ann = [a["core:sample_start"] for a in meta.get("annotations", [])]
    if len(ann) <= FRAMES:
        print(f"  ERROR: {len(ann)} annotated bootstraps, need {FRAMES + 1}")
        return {"success": False, "error": "too few annotations"}
    # Input stops 10 ms after bootstrap FRAMES: Frames 0..FRAMES-1 come out.
    tail = int(0.01 * fs)

    probe = run_frame_receiver(data_path, fs, 0, ann[1] + tail)
    plps = probe["frames"][0]["plps"] if probe["frames"] else None
    if not plps:
        print("  ERROR: the first Frame's L1-Detail did not decode")
        return {"success": False, "error": "no L1-Detail"}
    for p in plps:
        print(
            f"  L1: subframe {p['subframe']} PLP {p['id']}: layer {p['layer']} mod {p['mod']}"
            f" cod {p['cod']} fec_type {p['fec_type']} TI mode {p['ti_mode']}"
        )
    robust = [p["id"] for p in plps if p["mod"] == 0 and p["cod"] <= 2]
    if not robust:
        print("  ERROR: no QPSK PLP at code rate 4/15 or lower to check")
        return {"success": False, "error": "no robust PLP"}

    start = time.monotonic()
    r = run_frame_receiver(data_path, fs, robust[0], ann[FRAMES] + tail)
    print(f"  PLP {robust[0]}: flowgraph ran in {time.monotonic() - start:.1f} s")
    errors = []
    frames = r["frames"]
    if len(frames) != FRAMES:
        errors.append(f"{len(frames)} Frames out, expected {FRAMES}")
    for i, f in enumerate(frames[:FRAMES]):
        if not f["ok"]:
            errors.append(f"Frame {i} failed: {f['error']}")
        if abs(f["bootstrap_sample"] - ann[i]) > BOOTSTRAP_TOLERANCE:
            errors.append(
                f"Frame {i} bootstrap at {f['bootstrap_sample']}, annotated {ann[i]}"
            )
    blocks_per_frame = [f["fec_blocks"] for f in frames]
    print(f"  Frames: {len(frames)}, ok {sum(f['ok'] for f in frames)}")
    print(
        f"  FEC Blocks: {r['fec_blocks']} ({blocks_per_frame} per Frame),"
        f" BCH ok {r['fec_blocks_ok']}"
    )
    print(
        f"  ALP: {r['alp_bytes']} bytes; alp_demux: {r['alp_packets']} packets"
        f" ({len(r['ip_packets'])} IP: {[len(p) for p in r['ip_packets']]} bytes),"
        f" {r['alp_errors']} errors"
    )
    if r["fec_blocks"] == 0 or r["fec_blocks_ok"] != r["fec_blocks"]:
        errors.append(f"BCH ok on {r['fec_blocks_ok']} of {r['fec_blocks']} FEC Blocks")
    if r["alp_errors"]:
        errors.append(f"alp_demux reported {r['alp_errors']} errors")
    if r["alp_bytes"] and not r["alp_packets"]:
        errors.append(f"{r['alp_bytes']} ALP bytes but no packet from alp_demux")
    errors += [e for e in map(ipv4_header_error, r["ip_packets"]) if e]
    for e in errors[:10]:
        print(f"  ERROR: {e}")
    return {
        "success": not errors,
        "plp": robust[0],
        "frames": len(frames),
        "fec_blocks": r["fec_blocks"],
        "fec_blocks_ok": r["fec_blocks_ok"],
        "alp_packets": r["alp_packets"],
        "ip_packets": len(r["ip_packets"]),
        "errors": errors,
    }


def alp_single(payload: bytes) -> bytes:
    """IPv4 ALP packet, PC 0, HM 0 (A/330 Table 5.1)."""
    return bytes([(len(payload) >> 8) & 0x07, len(payload) & 0xFF]) + payload


def run_alp_demux(stream: bytes, resync_at: list) -> tuple:
    tags = []
    for offset in resync_at:
        t = gr.tag_t()
        t.offset = offset
        t.key = pmt.intern("alp_resync")
        t.value = pmt.PMT_T
        tags.append(t)
    tb = gr.top_block()
    src = blocks.vector_source_b(list(stream), False, 1, tags)
    demux = atsc3.alp_demux(0)
    sink = blocks.vector_sink_b()
    tb.connect(src, demux, sink)
    tb.run()
    lengths = [
        pmt.to_long(t.value)
        for t in sink.tags()
        if pmt.symbol_to_string(t.key) == "packet_len"
    ]
    return bytes(sink.data()), lengths


def check_gr_alp_demux() -> dict:
    """alp_demux drains its queue and honours alp_resync."""
    print("\n=== GNU Radio alp_demux ===")
    if GR_IMPORT_ERROR:
        print(f"  ERROR: GNU Radio module not importable: {GR_IMPORT_ERROR}")
        return {"success": False, "error": GR_IMPORT_ERROR}
    a = bytes(range(60))
    b = bytes(range(100, 200))
    c = bytes(range(40, 80))
    errors = []
    out, lengths = run_alp_demux(alp_single(a), [])
    if out != a or lengths != [len(a)]:
        errors.append(f"lone packet: {len(out)} bytes, packet_len {lengths}")
    partial = alp_single(b)[:30]
    out, lengths = run_alp_demux(partial + alp_single(c), [len(partial)])
    if out != c or lengths != [len(c)]:
        errors.append(f"after alp_resync: {len(out)} bytes, packet_len {lengths}")
    for e in errors:
        print(f"  ERROR: {e}")
    if not errors:
        print(
            "  [OK] lone packet out after the input ends; partial packet dropped at alp_resync"
        )
    return {"success": not errors, "errors": errors}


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
            "gr_frame_receiver": check_gr_frame_receiver(capture_file, meta),
            "gr_alp_demux": check_gr_alp_demux(),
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
        " ROUTE and service discovery not run"
    )
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
