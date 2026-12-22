#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
"""
test_capture_bootstrap.py — Unit tests for capture_iq.py (no hardware)

Expected values come from the A/321 transmitter model in
scripts/generate_synthetic_capture.py (written separately from
capture_iq.py) and from the positions, CFO and orientation injected here.
The UHD receive loop is exercised against a scripted fake streamer.

Run: python3 -m pytest test/unit/test_capture_bootstrap.py
"""

import json
import sys
import tempfile
import types
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "apps"))
sys.path.insert(0, str(ROOT / "scripts"))

import capture_iq  # noqa: E402
import generate_synthetic_capture as tx  # noqa: E402

FS = 12.5e6


def to_capture_rate(x6: np.ndarray) -> np.ndarray:
    """Band-limited 6.144 -> 12.5 MS/s (exact ratio 3125/1536) by FFT zero-padding."""
    pad = (-len(x6)) % 1536 + 2 * 1536
    x = np.concatenate((np.zeros(1536, complex), x6, np.zeros(pad - 1536, complex)))
    n_out = len(x) * 3125 // 1536
    spec = np.fft.fft(x)
    h = len(x) // 2
    out = np.zeros(n_out, complex)
    out[:h] = spec[:h]
    out[-h:] = spec[-h:]
    y = np.fft.ifft(out) * (n_out / len(x))
    return y[3125:]  # 1536 input samples of lead-in = 3125 output samples


def synth_capture(
    starts, minor=0, snr_db=-6.0, cfo_hz=1300.0, tone_db=10.0, dur=0.6, seed=7
):
    """Noise + CW tone + full bootstraps (fields 0x08, 0x02, 0x25) at `starts`."""
    rng = np.random.default_rng(seed)
    n = int(dur * FS)
    x = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) / np.sqrt(2)
    burst = to_capture_rate(
        tx.bootstrap([0x08, 0x02, 0x25], seed=capture_iq.PN_SEEDS[0][minor])
    )
    burst *= np.sqrt(10 ** (snr_db / 10) / np.mean(np.abs(burst) ** 2))
    for s in starts:
        x[s : s + len(burst)] += burst
    t = np.arange(n) / FS
    x *= np.exp(2j * np.pi * cfo_hz * t)
    x += np.sqrt(10 ** (tone_db / 10)) * np.exp(2j * np.pi * 1.0e6 * t)
    return (0.03 * x).astype(np.complex64)


class TestBootstrapReference(unittest.TestCase):
    def test_symbol0_matches_independent_transmitter(self):
        for minor in range(8):
            ref = capture_iq.symbol0_waveform(6.144e6, 0, minor)
            want = tx.bootstrap([0, 0, 0], seed=capture_iq.PN_SEEDS[0][minor])[:3072]
            want = want / np.sqrt(np.mean(np.abs(want) ** 2))
            self.assertLess(np.max(np.abs(ref - want)), 1e-8, f"minor {minor}")

    def test_symbol0_occupies_1498_unit_carriers(self):
        bins = capture_iq.symbol0_bins()
        k = np.fft.fftfreq(2048, 1 / 2048)
        active = np.abs(bins) > 0.5
        self.assertEqual(active.sum(), 1498)
        self.assertEqual(bins[0], 0)
        self.assertTrue(np.all(np.abs(k[active]) <= 749))
        self.assertTrue(np.allclose(np.abs(bins[active]), 1.0))

    def test_symbol_length_scales_with_rate(self):
        self.assertEqual(len(capture_iq.symbol0_waveform(FS)), 6250)


class TestBootstrapSearch(unittest.TestCase):
    STARTS = [100_003, 3_000_001, 6_000_017]

    def check_found(self, res, version, inverted, cfo_hz):
        bs = res["bootstrap"]
        self.assertTrue(res["valid"], res["errors"])
        self.assertEqual(bs["version"], version)
        self.assertEqual(bs["inverted"], inverted)
        self.assertEqual([d["sample_start"] for d in bs["detections"]], self.STARTS)
        for d in bs["detections"]:
            self.assertAlmostEqual(d["cfo_hz"], cfo_hz, delta=150.0)

    def test_finds_every_bootstrap_under_a_strong_tone(self):
        x = synth_capture(self.STARTS)
        self.check_found(capture_iq.analyze_capture(x, FS, 3), "0.0", False, 1300.0)

    def test_inverted_spectrum_is_found_and_flagged(self):
        x = np.conj(synth_capture(self.STARTS))
        self.check_found(capture_iq.analyze_capture(x, FS, 3), "0.0", True, -1300.0)

    def test_other_minor_version_is_found(self):
        x = synth_capture(self.STARTS, minor=3, cfo_hz=-700.0)
        self.check_found(capture_iq.analyze_capture(x, FS, 3), "0.3", False, -700.0)

    def test_noise_and_tone_alone_are_rejected(self):
        res = capture_iq.analyze_capture(synth_capture([], tone_db=27.0), FS)
        self.assertFalse(res["valid"])
        self.assertEqual(res["bootstrap"]["detections"], [])
        self.assertLess(res["bootstrap"]["max_metric"], 0.12)
        self.assertTrue(any("no A/321 bootstrap" in e for e in res["errors"]))

    def test_repetition_structure_without_the_sequence_is_rejected(self):
        # CP + two identical halves passes a Schmidl-Cox test but is not a
        # bootstrap.
        rng = np.random.default_rng(3)
        x = synth_capture([], tone_db=-30.0, dur=0.3)
        half = (rng.standard_normal(2048) + 1j * rng.standard_normal(2048)) * 0.1
        sym = np.concatenate((half[-1024:], half, half))
        x[50_000 : 50_000 + len(sym)] += sym.astype(np.complex64)
        res = capture_iq.analyze_capture(x, FS)
        self.assertEqual(res["bootstrap"]["detections"], [])

    def test_too_few_bootstraps_is_an_error(self):
        x = synth_capture(self.STARTS[:1], dur=0.3)
        res = capture_iq.analyze_capture(x, FS, min_bootstraps=2)
        self.assertFalse(res["valid"])
        self.assertTrue(any("need 2" in e for e in res["errors"]))

    def test_clipping_is_an_error(self):
        x = synth_capture(self.STARTS[:2], dur=0.3) * 40
        x = (np.clip(x.real, -1, 1) + 1j * np.clip(x.imag, -1, 1)).astype(np.complex64)
        res = capture_iq.analyze_capture(x, FS, min_bootstraps=1)
        self.assertFalse(res["valid"])
        self.assertTrue(any("clipping" in e for e in res["errors"]))


class TestBootstrapSnr(unittest.TestCase):
    """SNR = symbol-0 power over the noise in the bootstrap's band.

    The noise is white with unit total power over FS, so the band holds
    4.5 / 12.5 of it (1499 carriers x 3 kHz); the bootstrap is scaled so
    that its received symbol-0 power, echo included, sets the SNR.
    """

    STARTS = [100_003, 3_000_001, 6_000_017]
    BAND = 1499 * 3000.0

    def capture(self, snr_db, echo=0.0, delay=25, tone_db=10.0, cfo_hz=1300.0):
        rng = np.random.default_rng(11)
        n = int(0.6 * FS)
        x = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) / np.sqrt(2)
        burst = to_capture_rate(tx.bootstrap([0x08, 0x02, 0x25]))
        burst = burst[: int(round(4 * 3072 * FS / 6.144e6))]
        rx = burst.copy()
        rx[delay:] += echo * burst[:-delay]
        sym0 = int(round(3072 * FS / 6.144e6))
        p_sym0 = np.mean(np.abs(rx[delay:sym0]) ** 2)
        rx *= np.sqrt(10 ** (snr_db / 10) * (self.BAND / FS) / p_sym0)
        for s in self.STARTS:
            x[s : s + len(rx)] += rx
        t = np.arange(n) / FS
        x *= np.exp(2j * np.pi * cfo_hz * t)
        x += np.sqrt(10 ** (tone_db / 10)) * np.exp(2j * np.pi * 1.0e6 * t)
        return (0.03 * x).astype(np.complex64)

    def check(self, x, snr_db):
        res = capture_iq.analyze_capture(x, FS, 3)
        dets = res["bootstrap"]["detections"]
        self.assertEqual(len(dets), 3)
        for d in dets:
            self.assertAlmostEqual(d["snr_db"], snr_db, delta=1.0)
        self.assertAlmostEqual(res["bootstrap"]["snr_db"], snr_db, delta=1.0)

    def test_snr_in_the_bootstrap_band(self):
        for snr_db in (0.0, 10.0, 20.0):
            with self.subTest(snr_db=snr_db):
                self.check(self.capture(snr_db), snr_db)

    def test_echo_counts_as_signal(self):
        # A 2 us echo at -4.4 dB is part of the received signal, not noise.
        self.check(self.capture(10.0, echo=0.6), 10.0)

    def test_inverted_spectrum(self):
        self.check(np.conj(self.capture(10.0)), 10.0)


class FakeStreamer:
    """Scripted rx_streamer: packets of (count, time offset, error)."""

    def __init__(self, uhd_ns, data, script, rate):
        self.uhd = uhd_ns
        self.data = data
        self.script = list(script)
        self.rate = rate
        self.pos = 0
        self.commands = []
        self.stopped = False

    def issue_stream_cmd(self, cmd):
        self.commands.append(cmd.mode)
        if cmd.mode == "stop":
            self.stopped = True

    def recv(self, buf, md, timeout):
        if self.stopped or not self.script:
            md.error_code = self.uhd.types.RXMetadataErrorCode.timeout
            return 0
        n, jump, err = self.script.pop(0)
        md.error_code = err
        if err != self.uhd.types.RXMetadataErrorCode.none:
            return 0
        md.has_time_spec = True
        t = 100.0 + (self.pos + jump) / self.rate
        md.time_spec = types.SimpleNamespace(get_real_secs=lambda t=t: t)
        self.pos += jump
        buf[0, :n] = self.data[self.pos : self.pos + n]
        self.pos += n
        return n


def fake_uhd():
    codes = types.SimpleNamespace(none=0, timeout=1, overflow=8)

    class StreamCMD:
        def __init__(self, mode):
            self.mode = mode
            self.stream_now = False

    class RXMetadata:
        error_code = 0
        has_time_spec = False
        time_spec = None

    t = types.SimpleNamespace(
        StreamCMD=StreamCMD,
        StreamMode=types.SimpleNamespace(start_cont="start", stop_cont="stop"),
        RXMetadata=RXMetadata,
        RXMetadataErrorCode=codes,
    )
    return types.SimpleNamespace(types=t)


class TestStreamSamples(unittest.TestCase):
    def setUp(self):
        self.saved = capture_iq.uhd
        capture_iq.uhd = fake_uhd()
        self.data = (np.arange(10_000) * (1 + 1j)).astype(np.complex64)

    def tearDown(self):
        capture_iq.uhd = self.saved

    def stream(self, script, n=5000, skip=1234):
        s = FakeStreamer(capture_iq.uhd, self.data, script, 1e6)
        return s, capture_iq.stream_samples(s, n, skip, 1e6, chunk=4096)

    def test_contiguous_samples_after_the_settle_skip(self):
        s, (out, t0) = self.stream([(4096, 0, 0), (4096, 0, 0)])
        np.testing.assert_array_equal(out, self.data[1234:6234])
        self.assertAlmostEqual(t0, 100.0 + 1234 / 1e6, places=9)
        self.assertEqual(s.commands, ["start", "stop"])

    def test_overflow_rejects_the_capture(self):
        with self.assertRaisesRegex(capture_iq.CaptureError, "overflow"):
            self.stream([(4096, 0, 0), (0, 0, 8)])

    def test_time_gap_rejects_the_capture(self):
        with self.assertRaisesRegex(capture_iq.CaptureError, "gap of 7"):
            self.stream([(3000, 0, 0), (3000, 7, 0)])


class FakeUSRP:
    info = {"mboard": "N210r4", "dboard": "TVRX", "uhd_version": "3.15.0"}

    def __init__(self, samples):
        self.samples = samples

    def configure(self, freq_hz, rate, gain):
        return {
            "rate": FS,
            "freq": freq_hz,
            "gain": gain,
            "rf_freq": freq_hz + 43.75e6,
            "dsp_freq": -43.75e6,
        }

    def capture(self, num_samples, settle_s, rate, retries=2):
        return self.samples[:num_samples].copy(), 100.0


class TestCaptureMode(unittest.TestCase):
    STARTS = [200_011, 4_100_007]

    def run_capture(self, samples, out):
        ns = types.SimpleNamespace(
            validate_only=False,
            search=2.5,
            duration=len(samples) / FS,
            settle=1.0,
            retries=0,
            min_bootstraps=2,
            all_minors=False,
            force=False,
            output=str(out),
            output_dir=".",
            rate=FS,
            gain=30.0,
        )
        return capture_iq.capture_mode(FakeUSRP(samples), ns, 599e6, 35)

    def test_inverted_capture_is_saved_upright_with_annotations(self):
        x = np.conj(synth_capture(self.STARTS, dur=0.5, cfo_hz=900.0))
        with tempfile.TemporaryDirectory() as d:
            out = Path(d) / "cap"
            self.assertEqual(self.run_capture(x, out), 0)
            saved = np.fromfile(out.with_suffix(".sigmf-data"), dtype=np.complex64)
            np.testing.assert_array_equal(saved, np.conj(x))
            meta = json.loads(out.with_suffix(".sigmf-meta").read_text())
        g = meta["global"]
        self.assertTrue(g["atsc3:spectrum_inverted_corrected"])
        self.assertTrue(g["atsc3:validation"]["valid"])
        self.assertEqual(g["core:sample_rate"], FS)
        ann = meta["annotations"]
        self.assertEqual([a["core:sample_start"] for a in ann], self.STARTS)
        for a in ann:
            self.assertAlmostEqual(a["atsc3:cfo_hz"], 900.0, delta=150.0)
            self.assertEqual(a["core:sample_count"], 6250)

    def test_capture_without_bootstrap_is_not_saved(self):
        x = synth_capture([], dur=0.3)
        with tempfile.TemporaryDirectory() as d:
            out = Path(d) / "cap"
            self.assertEqual(self.run_capture(x, out), 2)
            self.assertFalse(out.with_suffix(".sigmf-data").exists())


# A/53 Part 2 5.4.2: the 8-VSB pilot is nominally 309 kHz above the lower
# band edge of a 6 MHz channel: -2.691 MHz from its centre, and +3.309 MHz
# for the upper adjacent channel.
VSB_PILOT_HZ = -2.691e6
ADJACENT_VSB_PILOT_HZ = 3.309e6


def at_level(x, dbfs):
    """x scaled to a mean power of dbfs dB full scale."""
    p = np.mean(np.abs(x.astype(np.complex128)) ** 2)
    return (x * np.sqrt(10 ** (dbfs / 10) / p)).astype(np.complex64)


def noise_with_line(hz, fraction, dur=0.3, seed=5):
    """White noise plus a CW line holding `fraction` of the power."""
    rng = np.random.default_rng(seed)
    n = int(dur * FS)
    x = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) / np.sqrt(2)
    line = np.sqrt(fraction / (1 - fraction)) * np.exp(
        2j * np.pi * hz * np.arange(n) / FS
    )
    return x + line


class TestDiagnosis(unittest.TestCase):
    STARTS = [200_011, 2_100_007]

    def diagnose(self, x, gain=30.0, gain_range=(0.0, 50.0), min_bootstraps=1, **kw):
        res = capture_iq.analyze_capture(x, FS, min_bootstraps)
        return capture_iq.diagnose(res, min_bootstraps, gain, gain_range, **kw)

    def knobs(self, diag):
        return {a["knob"]: a["value"] for a in diag["actions"]}

    def test_clean_capture_needs_nothing(self):
        diag = self.diagnose(
            at_level(synth_capture(self.STARTS, snr_db=0.0, dur=0.3), -12)
        )
        self.assertEqual(diag["verdict"], "detected")
        self.assertEqual(diag["actions"], [])

    def test_clipping_asks_for_6_db_less_gain(self):
        x = at_level(synth_capture(self.STARTS, snr_db=0.0, dur=0.3), 0)
        x = (np.clip(x.real, -1, 1) + 1j * np.clip(x.imag, -1, 1)).astype(np.complex64)
        self.assertEqual(self.knobs(self.diagnose(x))["gain"], 24.0)

    def test_low_level_asks_for_gain_up_to_the_limit(self):
        x = at_level(synth_capture(self.STARTS, snr_db=0.0, dur=0.3), -30)
        # -30 dBFS to the -10 dBFS target is +20 dB.
        self.assertEqual(self.knobs(self.diagnose(x, gain=10.0))["gain"], 30.0)
        self.assertEqual(
            self.knobs(self.diagnose(x, gain=20.0, gain_range=(0, 25)))["gain"], 25.0
        )
        at_max = self.diagnose(x, gain=25.0, gain_range=(0, 25))
        self.assertNotIn("gain", self.knobs(at_max))
        self.assertIn("none", self.knobs(at_max))

    def test_weak_bootstrap_is_marginal(self):
        x = at_level(synth_capture(self.STARTS, snr_db=-17.0, dur=0.3), -12)
        res = capture_iq.analyze_capture(x, FS)
        # The premise: no detection, but a correlation above noise alone.
        self.assertEqual(res["bootstrap"]["detections"], [])
        self.assertGreater(res["bootstrap"]["max_metric"], 0.1)
        diag = capture_iq.diagnose(res, 1, 30.0, (0.0, 50.0))
        self.assertEqual(diag["verdict"], "marginal")
        self.assertIn("retry", self.knobs(diag))
        self.assertIn("dwell", self.knobs(diag))

    def test_low_snr_detection_is_marginal(self):
        x = at_level(synth_capture(self.STARTS, snr_db=-11.0, dur=0.3), -12)
        res = capture_iq.analyze_capture(x, FS)
        self.assertEqual(len(res["bootstrap"]["detections"]), 2)
        self.assertLess(res["bootstrap"]["snr_db"], -4.0)
        diag = capture_iq.diagnose(res, 1, 30.0, (0.0, 50.0))
        self.assertEqual(diag["verdict"], "marginal")
        self.assertIn("retry", self.knobs(diag))

    def test_atsc1_channel_is_named(self):
        diag = self.diagnose(at_level(noise_with_line(VSB_PILOT_HZ, 0.07), -12))
        self.assertEqual(diag["verdict"], "not detected")
        self.assertTrue(any("ATSC 1.0" in r for r in diag["reasons"]), diag)
        self.assertEqual(list(self.knobs(diag)), ["none"])
        # Mirrored by an inverted spectrum.
        diag = self.diagnose(at_level(noise_with_line(-VSB_PILOT_HZ, 0.07), -12))
        self.assertTrue(any("ATSC 1.0" in r for r in diag["reasons"]), diag)
        # A line elsewhere is not a pilot.
        diag = self.diagnose(at_level(noise_with_line(VSB_PILOT_HZ + 100e3, 0.07), -12))
        self.assertFalse(any("ATSC 1.0" in r for r in diag["reasons"]), diag)

    def test_adjacent_atsc1_is_reported_alongside_a_detection(self):
        x = synth_capture(self.STARTS, snr_db=0.0, tone_db=-99.0, dur=0.3).astype(
            np.complex128
        )
        x += np.sqrt(0.08 * np.mean(np.abs(x) ** 2)) * np.exp(
            2j * np.pi * ADJACENT_VSB_PILOT_HZ * np.arange(len(x)) / FS
        )
        diag = self.diagnose(at_level(x, -12))
        self.assertEqual(diag["verdict"], "detected")
        self.assertTrue(
            any("adjacent channel carries ATSC 1.0" in r for r in diag["reasons"])
        )

    def test_short_search_without_signal_asks_for_a_frame_long_dwell(self):
        x = at_level(noise_with_line(1.0e6, 0.001), -12)
        diag = self.diagnose(x, fallback=False)
        self.assertEqual(diag["verdict"], "not detected")
        knobs = self.knobs(diag)
        self.assertEqual(knobs["dwell"], 5.5)  # longer than the longest Frame, 5 s
        self.assertIs(knobs["all_minors"], True)
        self.assertNotIn("all_minors", self.knobs(self.diagnose(x)))  # minors searched

    def test_too_few_bootstraps_asks_for_a_dwell_from_the_frame_period(self):
        x = at_level(synth_capture(self.STARTS, snr_db=0.0, dur=0.3), -12)
        diag = self.diagnose(x, min_bootstraps=4)
        self.assertEqual(diag["verdict"], "marginal")
        period_s = (self.STARTS[1] - self.STARTS[0]) / FS
        self.assertAlmostEqual(self.knobs(diag)["dwell"], 5 * period_s, delta=0.05)

    def test_cfo_drift_asks_for_a_longer_settle(self):
        a = synth_capture([200_011], snr_db=0.0, cfo_hz=1300.0, dur=0.2, seed=1)
        b = synth_capture([200_011], snr_db=0.0, cfo_hz=1900.0, dur=0.2, seed=2)
        diag = self.diagnose(at_level(np.concatenate((a, b)), -12))
        self.assertIn("settle", self.knobs(diag))


class TestSigMF(unittest.TestCase):
    def test_lfs_pointer_is_refused(self):
        with tempfile.TemporaryDirectory() as d:
            data = Path(d) / "x.sigmf-data"
            data.write_text("version https://git-lfs.github.com/spec/v1\n")
            data.with_suffix(".sigmf-meta").write_text(
                json.dumps(
                    {"global": {"core:datatype": "cf32_le", "core:sample_rate": FS}}
                )
            )
            with self.assertRaisesRegex(ValueError, "git-lfs pointer"):
                capture_iq.load_sigmf(str(data))

    def test_channel_plan(self):
        plan = capture_iq.CHANNEL_PLAN
        self.assertEqual(plan[2], 57e6)
        self.assertEqual(plan[6], 85e6)
        self.assertEqual(plan[7], 177e6)
        self.assertEqual(plan[13], 213e6)
        self.assertEqual(plan[14], 473e6)
        self.assertEqual(plan[35], 599e6)
        self.assertNotIn(37, plan)


if __name__ == "__main__":
    unittest.main()
