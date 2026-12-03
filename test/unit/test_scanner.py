#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
"""
test_scanner.py — Unit tests for apps/scanner.py and the channel plan (no hardware)

The channel plan is checked against the 47 CFR 73.603 channel edges. Scans
run against a fake radio serving synthetic captures (A/321 bootstraps from
scripts/generate_synthetic_capture.py, see test_capture_bootstrap.py).

Run: python3 -m pytest test/unit/test_scanner.py
"""

import csv
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "apps"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import capture_iq  # noqa: E402
import scanner  # noqa: E402
from test_capture_bootstrap import FS, synth_capture  # noqa: E402

STARTS = [150_001, 2_400_003]


def lower_edge_mhz(n: int) -> int:
    """47 CFR 73.603(a): lower edge of TV channel n."""
    if n <= 4:
        return 54 + 6 * (n - 2)
    if n <= 6:
        return 76 + 6 * (n - 5)
    if n <= 13:
        return 174 + 6 * (n - 7)
    return 470 + 6 * (n - 14)


class TestChannelPlan(unittest.TestCase):
    def test_centres_follow_the_channel_edges(self):
        plan = json.loads((ROOT / "config" / "channel_plan_us.json").read_text())[
            "channels"
        ]
        numbers = [c["number"] for c in plan]
        self.assertEqual(numbers, [n for n in range(2, 52) if n != 37])
        for c in plan:
            n = c["number"]
            self.assertEqual(
                c["center_freq_hz"], (lower_edge_mhz(n) + 3) * 1_000_000, n
            )
            self.assertEqual(c["us_tv"], n <= 36, n)
            band = "VHF-L" if n <= 6 else "VHF-H" if n <= 13 else "UHF"
            self.assertEqual(c["band"], band, n)

    def test_band_selection(self):
        nums = lambda chs: [c["number"] for c in chs]  # noqa: E731
        self.assertEqual(
            nums(scanner.select_channels("uhf", None, False)), list(range(14, 37))
        )
        self.assertEqual(
            nums(scanner.select_channels("vhf", None, False)), list(range(2, 14))
        )
        self.assertEqual(
            nums(scanner.select_channels("uhf", None, True)),
            [n for n in range(14, 52) if n != 37],
        )
        self.assertEqual(nums(scanner.select_channels("uhf", 37, False)), [])


class FakeRadio:
    """Serves a capture per tuned frequency; None means the stream fails."""

    def __init__(self, by_freq):
        self.by_freq = by_freq
        self.freq = None
        self.closed = False

    def configure(self, freq_hz, rate, gain):
        self.freq = freq_hz
        return {
            "rate": FS,
            "freq": freq_hz,
            "gain": gain,
            "rf_freq": None,
            "dsp_freq": None,
        }

    def capture(self, num_samples, settle_s, rate, retries=2):
        x = self.by_freq[self.freq]
        if x is None:
            raise capture_iq.CaptureError(
                "overflow after 1000 samples (samples dropped)"
            )
        return x[:num_samples].copy(), 0.0

    def close(self):
        self.closed = True


class TestScan(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.atsc3 = synth_capture(STARTS, dur=0.4, cfo_hz=-1100.0)
        cls.tone = synth_capture([], dur=0.4, tone_db=27.0)

    def scan(self, by_channel, fmt, tmp):
        radio = FakeRadio(
            {capture_iq.CHANNEL_PLAN[c]: x for c, x in by_channel.items()}
        )
        out = Path(tmp) / f"scan.{fmt}"
        argv = [
            "--band",
            "uhf",
            "--dwell",
            "0.4",
            "--format",
            fmt,
            "--output",
            str(out),
        ]
        chosen = sorted(by_channel)
        orig = scanner.select_channels
        scanner.select_channels = lambda *a: [
            c for c in capture_iq.CHANNELS if c["number"] in chosen
        ]
        try:
            rc = scanner.main(argv, usrp=radio)
        finally:
            scanner.select_channels = orig
        self.assertTrue(radio.closed)
        return rc, out.read_text()

    def test_reports_only_what_was_measured(self):
        with tempfile.TemporaryDirectory() as d:
            rc, text = self.scan({35: self.atsc3, 36: self.tone}, "json", d)
        self.assertEqual(rc, 0)
        doc = json.loads(text)
        self.assertEqual(doc["channels_atsc3"], [35])
        self.assertEqual(doc["channels_failed"], [])
        r35, r36 = doc["results"]
        self.assertTrue(r35["atsc3"])
        self.assertEqual(r35["bootstraps"], len(STARTS))
        self.assertEqual(r35["version"], "0.0")
        self.assertFalse(r35["inverted"])
        self.assertAlmostEqual(r35["cfo_hz"], -1100.0, delta=150.0)
        self.assertEqual(r35["tuned_freq_hz"], 599e6)
        self.assertFalse(r36["atsc3"])
        self.assertEqual(r36["bootstraps"], 0)
        self.assertLess(r36["metric"], 0.12)
        self.assertGreater(r36["line_pct"], 90.0)
        for r in (r35, r36):
            for gone in ("rssi_dbm", "mer_db", "services", "locked"):
                self.assertNotIn(gone, r)

    def test_failed_channel_is_reported_and_fails_the_scan(self):
        with tempfile.TemporaryDirectory() as d:
            rc, text = self.scan({34: None, 35: self.atsc3}, "table", d)
        self.assertEqual(rc, 1)
        rows = {
            int(line.split()[0]): line
            for line in text.splitlines()
            if line[:3].strip().isdigit()
        }
        self.assertIn("FAILED: overflow", rows[34])
        self.assertIn(" YES ", rows[35])
        self.assertIn("FAILED on [34]", text)

    def test_csv_has_one_row_per_channel(self):
        with tempfile.TemporaryDirectory() as d:
            rc, text = self.scan({35: self.atsc3, 36: self.tone}, "csv", d)
        rows = list(csv.DictReader(io.StringIO(text)))
        self.assertEqual([r["channel"] for r in rows], ["35", "36"])
        self.assertEqual([r["atsc3"] for r in rows], ["True", "False"])

    def test_no_radio_is_an_error_not_a_simulation(self):
        saved = capture_iq.UHD_AVAILABLE
        capture_iq.UHD_AVAILABLE = False
        try:
            self.assertEqual(scanner.main(["--channel", "35"]), 1)
        finally:
            capture_iq.UHD_AVAILABLE = saved


if __name__ == "__main__":
    unittest.main()
