#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
"""
scanner.py — ATSC 3.0 channel scanner for USRP N2x0 + TVRX

Tunes each channel of config/channel_plan_us.json, captures --dwell seconds
and reports what was measured:

  ATSC 3.0   an A/321 bootstrap was found by the symbol-0 matched filter
             (capture_iq.py; version 0.0 in both spectral orientations, all
             minor versions with --all-minors)
  BS         bootstraps found in the dwell (one per frame; frames are
             50 ms to 5 s long, so a short dwell can miss a slow station)
  Metric     strongest matched-filter metric (detection threshold 0.2)
  SNR        bootstrap SNR in the capture bandwidth, from the metric
  CFO        median carrier frequency offset of the bootstraps
  Level      mean power in dBFS
  Occupied   -10 dB bandwidth of the spectrum (an ATSC 3.0 channel is
             about 5.8 MHz)

L1 signaling, services and MER are not measured: they need the full
receive chain, which is not wired yet. The TVRX has no RSSI sensor, so
level is reported in dBFS at the given gain. Nothing is simulated: without
UHD or a device the scanner exits with an error, and a channel that cannot
be tuned or streamed is reported as failed.

Usage:
    scanner.py [--band {uhf,vhf,all}] [--channel N] [--dwell S] [--format F]

Exit status: 0 every channel scanned, 1 device or channel failure.
"""

import argparse
import csv
import io
import json
import sys
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import List, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))

import capture_iq  # noqa: E402

DEFAULT_DWELL = 2.5  # seconds per channel


@dataclass
class ScanResult:
    channel: int
    name: str
    freq_hz: float
    tuned_freq_hz: Optional[float] = None
    atsc3: bool = False
    bootstraps: int = 0
    version: Optional[str] = None
    inverted: Optional[bool] = None
    metric: Optional[float] = None
    snr_db: Optional[float] = None
    cfo_hz: Optional[float] = None
    level_dbfs: Optional[float] = None
    occupied_mhz: Optional[float] = None
    line_khz: Optional[float] = None
    line_pct: Optional[float] = None
    warnings: List[str] = field(default_factory=list)
    error: Optional[str] = None
    scan_time_ms: int = 0


def select_channels(band: str, channel: Optional[int], include_repacked: bool) -> list:
    plan = capture_iq.CHANNELS
    if channel is not None:
        return [c for c in plan if c["number"] == channel]
    bands = {
        "uhf": ("UHF",),
        "vhf": ("VHF-L", "VHF-H"),
        "all": ("UHF", "VHF-L", "VHF-H"),
    }
    return [
        c for c in plan if c["band"] in bands[band] and (c["us_tv"] or include_repacked)
    ]


def scan_channel(usrp, ch: dict, args) -> ScanResult:
    r = ScanResult(
        channel=ch["number"], name=ch["name"], freq_hz=float(ch["center_freq_hz"])
    )
    start = datetime.now(timezone.utc)
    try:
        res = capture_iq.probe_channel(
            usrp,
            r.freq_hz,
            args.rate,
            args.gain,
            args.dwell,
            args.settle,
            args.all_minors,
        )
    except capture_iq.CaptureError as e:
        r.error = str(e)
    else:
        bs = res["bootstrap"]
        dets = bs["detections"]
        r.tuned_freq_hz = res["actual"]["freq"]
        r.atsc3 = bool(dets)
        r.bootstraps = len(dets)
        r.version = bs["version"]
        r.inverted = bs["inverted"]
        r.metric = max((d["metric"] for d in dets), default=bs["max_metric"])
        if dets:
            r.snr_db = float(sorted(d["snr_db"] for d in dets)[len(dets) // 2])
            r.cfo_hz = float(sorted(d["cfo_hz"] for d in dets)[len(dets) // 2])
        r.level_dbfs = res["power_dbfs"]
        r.occupied_mhz = res["occupied_hz"] / 1e6
        r.line_khz = res["line_hz"] / 1e3
        r.line_pct = 100.0 * res["line_fraction"]
        r.warnings = res["warnings"] + [
            e for e in res["errors"] if not e.startswith("no A/321 bootstrap")
        ]
    r.scan_time_ms = int((datetime.now(timezone.utc) - start).total_seconds() * 1000)
    return r


def fmt(v, spec: str) -> str:
    """format(v, spec), or a dash padded to the spec's width when v is None."""
    if v is not None:
        return format(v, spec)
    width = int("".join(ch for ch in spec.split(".")[0] if ch.isdigit()) or 1)
    return "-".rjust(width)


def to_table(results: List[ScanResult]) -> str:
    head = (
        f"{'Ch':>3} {'Freq MHz':>9} {'Level':>7} {'ATSC 3.0':>8} {'BS':>3} {'Ver':>4} "
        f"{'Metric':>6} {'SNR dB':>6} {'CFO Hz':>7} {'Occ MHz':>7}  Notes"
    )
    lines = [head, "-" * len(head)]
    for r in results:
        if r.error:
            note = f"FAILED: {r.error}"
        else:
            notes = ["inverted"] if r.inverted else []
            if r.line_pct > 100.0 * capture_iq.MAX_LINE_FRACTION:
                notes.append(f"line {r.line_khz:+.0f} kHz {r.line_pct:.0f}%")
            if any(w.startswith("clipping") for w in r.warnings):
                notes.append("clipping")
            note = "; ".join(notes)
        lines.append(
            f"{r.channel:>3} {r.freq_hz / 1e6:>9.3f} {fmt(r.level_dbfs, '7.1f')} "
            f"{('YES' if r.atsc3 else 'no') if not r.error else '?':>8} {r.bootstraps:>3} "
            f"{fmt(r.version, '>4')} {fmt(r.metric, '6.3f')} {fmt(r.snr_db, '6.1f')} "
            f"{fmt(r.cfo_hz, '+7.0f')} {fmt(r.occupied_mhz, '7.2f')}  {note}"
        )
    found = [r.channel for r in results if r.atsc3]
    failed = [r.channel for r in results if r.error]
    lines.append("-" * len(head))
    lines.append(
        f"Scanned {len(results)} channel(s): ATSC 3.0 on {found or 'none'}"
        + (f"; FAILED on {failed}" if failed else "")
    )
    return "\n".join(lines)


def to_json(results: List[ScanResult]) -> str:
    return json.dumps(
        {
            "scan_time": datetime.now(timezone.utc).isoformat(),
            "method": "A/321 bootstrap symbol-0 matched filter (apps/capture_iq.py)",
            "channels_scanned": len(results),
            "channels_atsc3": [r.channel for r in results if r.atsc3],
            "channels_failed": [r.channel for r in results if r.error],
            "results": [asdict(r) for r in results],
        },
        indent=2,
    )


def to_csv(results: List[ScanResult]) -> str:
    out = io.StringIO()
    names = [f for f in ScanResult.__dataclass_fields__ if f != "warnings"] + [
        "warnings"
    ]
    w = csv.writer(out)
    w.writerow(names)
    for r in results:
        d = asdict(r)
        d["warnings"] = "; ".join(d["warnings"])
        w.writerow(["" if d[k] is None else d[k] for k in names])
    return out.getvalue()


def parse_args(argv=None):
    p = argparse.ArgumentParser(
        description="ATSC 3.0 channel scanner (USRP N2x0 + TVRX)",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    p.add_argument("--channel", type=int, metavar="N", help="Scan channel N only")
    p.add_argument(
        "--band",
        choices=["uhf", "vhf", "all"],
        default="uhf",
        help="Band to scan (default: uhf)",
    )
    p.add_argument(
        "--include-repacked",
        action="store_true",
        help="Also scan 38-51 (not US TV since the 2020 repack)",
    )
    p.add_argument(
        "--dwell",
        type=float,
        default=DEFAULT_DWELL,
        metavar="SECONDS",
        help=f"Capture per channel (default {DEFAULT_DWELL}; frames can be 5 s)",
    )
    p.add_argument(
        "--settle",
        type=float,
        default=capture_iq.DEFAULT_SETTLE,
        help=f"Seconds discarded after tuning (default {capture_iq.DEFAULT_SETTLE})",
    )
    p.add_argument(
        "--rate",
        type=float,
        default=capture_iq.DEFAULT_SAMPLE_RATE,
        help=f"Sample rate (default {capture_iq.DEFAULT_SAMPLE_RATE / 1e6} MS/s)",
    )
    p.add_argument(
        "--gain",
        type=float,
        default=capture_iq.DEFAULT_GAIN,
        metavar="DB",
        help=f"UHD total RX gain in dB (default {capture_iq.DEFAULT_GAIN})",
    )
    p.add_argument(
        "--all-minors",
        action="store_true",
        help="Search bootstrap minor versions 0-7 (slower)",
    )
    p.add_argument("--format", choices=["table", "json", "csv"], default="table")
    p.add_argument("--device", default="", metavar="ARGS", help="UHD device arguments")
    p.add_argument("--output", metavar="FILE", help="Write output to FILE")
    p.add_argument("-v", "--verbose", action="store_true", help="Progress on stderr")
    return p.parse_args(argv)


def main(argv=None, usrp=None) -> int:
    args = parse_args(argv)
    channels = select_channels(args.band, args.channel, args.include_repacked)
    if not channels:
        print(
            (
                f"Error: no channel {args.channel} in {capture_iq.CHANNEL_PLAN_PATH}"
                if args.channel is not None
                else "Error: no channels selected"
            ),
            file=sys.stderr,
        )
        return 1
    if usrp is None:
        usrp = capture_iq.USRPCapture(args.device)
        if not usrp.connect():
            return 1
    results = []
    try:
        for i, ch in enumerate(channels):
            if args.verbose:
                print(
                    f"[{i + 1}/{len(channels)}] channel {ch['number']} "
                    f"({ch['center_freq_hz'] / 1e6:.0f} MHz)",
                    file=sys.stderr,
                    flush=True,
                )
            results.append(scan_channel(usrp, ch, args))
    finally:
        usrp.close()

    out = {"json": to_json, "csv": to_csv, "table": to_table}[args.format](results)
    if args.output:
        Path(args.output).write_text(out + ("" if out.endswith("\n") else "\n"))
    else:
        print(out)
    return 1 if any(r.error for r in results) else 0


if __name__ == "__main__":
    sys.exit(main())
