#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
"""
capture_iq.py — ATSC 3.0 IQ capture and verification for USRP N2x0 + TVRX

Captures IQ samples, proves an ATSC 3.0 signal is present, and saves SigMF
fixtures for the capture-replay integration tests.

Presence is decided by a matched filter for bootstrap symbol 0 (A/321
Section 5), which is the same in every ATSC 3.0 broadcast of a given
bootstrap version: a 2048-point OFDM symbol at 6.144 MS/s carrying a
Zadoff-Chu sequence (root 137 for major version 0) times a PN sequence
seeded per minor version, sent as C-A-B. Repetition tests (Schmidl-Cox,
cyclic-prefix lag correlation) are not used: a CW tone passes them.

The reference is synthesised at the capture rate, so no resampler is
needed. Its correlation is summed non-coherently over 8 sub-blocks, which
tolerates several kHz of frequency offset, and the phase step between
sub-blocks gives the CFO. Both spectral orientations are searched; an
inverted capture is conjugated before it is saved and the metadata says
so. Every detected bootstrap is annotated (start of symbol 0, at the
capture rate).

A capture is rejected (not saved without --force) when it has no bootstrap,
fewer bootstraps than --min-bootstraps, dropped samples (overflow or a
time-stamp gap), or clipping. Spectrum shape, strongest narrowband line,
level and CFO spread are reported and recorded as warnings.

Usage:
    ./capture_iq.py --scan                         # find ATSC 3.0 channels
    ./capture_iq.py --channel 35 --duration 10     # capture + verify + save
    ./capture_iq.py --verify FILE.sigmf-data       # re-check a saved capture

Requirements: numpy; python3-uhd (UHD 3.15 or 4.x) for hardware modes.
Reference: ATSC A/321:2026 Sections 5.1-5.4, Table 6.1.
"""

import argparse
import datetime
import json
import sys
import time
from pathlib import Path

try:
    import numpy as np
except ImportError:
    print("ERROR: numpy required. Install with: pip install numpy")
    sys.exit(1)

# UHD is optional - only required for hardware capture
try:
    import uhd

    UHD_AVAILABLE = True
except ImportError:
    uhd = None
    UHD_AVAILABLE = False


# =============================================================================
# Constants
# =============================================================================


CHANNEL_PLAN_PATH = (
    Path(__file__).resolve().parent.parent / "config" / "channel_plan_us.json"
)


def load_channel_plan(path=CHANNEL_PLAN_PATH) -> list:
    """Channels of config/channel_plan_us.json: number, center_freq_hz, name, band, us_tv."""
    with open(path) as f:
        return json.load(f)["channels"]


CHANNELS = load_channel_plan()
CHANNEL_PLAN = {c["number"]: float(c["center_freq_hz"]) for c in CHANNELS}
# 38-51 left US TV in the 600 MHz repack; kept for 6 MHz plans elsewhere.
US_TV_CHANNELS = [c["number"] for c in CHANNELS if c["us_tv"]]

DEFAULT_SAMPLE_RATE = 12.5e6  # 100 MHz / 8; covers the 6 MHz TVRX IF filter
DEFAULT_GAIN = 30.0  # dB, UHD total gain (RF + IF stages)
DEFAULT_DURATION = 10.0  # seconds
DEFAULT_SETTLE = 1.0  # seconds discarded after tuning
DEFAULT_SEARCH = 2.5  # seconds per channel in scan / validate-only
DEFAULT_OUTPUT_DIR = "test/captures"

TVRX_FREQ_MIN = 50e6
TVRX_FREQ_MAX = 860e6

# A/321 bootstrap (Section 5)
BOOTSTRAP_RATE_HZ = 6.144e6
BOOTSTRAP_FFT_SIZE = 2048
BOOTSTRAP_SYMBOL_LEN = 3072  # samples at 6.144 MS/s
ZC_LENGTH = 1499
ZC_HALF = (ZC_LENGTH - 1) // 2  # 749 active carriers each side of DC
ZC_ROOT = {0: 137, 1: 197}
PN_SEEDS = {  # Table 6.1, by major then minor version
    0: (0x019D, 0x00ED, 0x01E8, 0x00E8, 0x00FB, 0x0021, 0x0054, 0x00EC),
    1: (0xF110, 0x3D21, 0xE550, 0xBD49, 0x23CF, 0x0B50, 0x3D3C, 0xA216),
}

# Matched-filter metric M = sum_b |c_b| / sqrt(E_rx E_ref): about
# sqrt(S / (S + N)) for a bootstrap at S/N in the capture bandwidth, so
# 0.2 is S/N ~ -14 dB. Noise and CW tones stay below ~0.1.
DETECT_THRESHOLD = 0.2
SUB_BLOCKS = 8  # 62.5 us each: CFO unambiguous to +-8 kHz
CORR_FFT_SIZE = 1 << 17
LINE_EXCISION = 20.0  # bin power over its 256-bin block median
LINE_GUARD_BINS = 64  # leakage of an excised line (rectangular window)
MIN_SAMPLE_RATE = 9.216e6  # fs/4 must cover the +-2.25 MHz bootstrap + CFO
FALLBACK_SEARCH_S = 5.5  # longer than the longest frame (5 s)

CLIP_LEVEL = 0.999  # |I| or |Q| of fc32 from sc16 full scale
MAX_CLIP_FRACTION = 1e-5
ATSC3_OCCUPIED_HZ = (5.0e6, 6.5e6)  # 5.83 MHz at Cred 0, less with reduction
MAX_LINE_FRACTION = 0.1
MIN_LEVEL_DBFS = -20.0  # test_iq_replay SignalQualityMetrics floor
MAX_CFO_SPREAD_HZ = 300.0  # estimator spread at -8 dB SNR is ~120 Hz
BOOTSTRAP_BAND_HZ = ZC_LENGTH * BOOTSTRAP_RATE_HZ / BOOTSTRAP_FFT_SIZE  # 4.5 MHz
MAX_SNR_DB = 40.0

# Detection diagnosis (diagnose()).
# Noise alone peaks near 0.07 over a second of search (synthetic white
# noise at 12.5 MS/s); between this and DETECT_THRESHOLD a correlation is
# bootstrap-like but too weak to count.
MARGINAL_METRIC = 0.1
# The metric reaches DETECT_THRESHOLD near -10 dB bootstrap-band SNR
# (synthetic); below this a detection has under 6 dB of margin.
LOW_MARGIN_SNR_DB = -4.0
TARGET_LEVEL_DBFS = -10.0  # level to aim a gain change at
GAIN_STEP_DB = 6.0  # gain cut after clipping
MAX_FRAME_S = 5.0  # longest Frame (FALLBACK_SEARCH_S covers it)
# A/53 Part 2 5.4.2: the 8-VSB pilot sits nominally 309 kHz above the
# lower band edge, -2.691 MHz from a 6 MHz channel's centre; the upper
# adjacent channel's is at +3.309 MHz. Its power is 1.25^2 / 21 (-11.3 dB)
# of the data's, so 1 % of the captured power marks one.
VSB_PILOT_HZ = -3.0e6 + 309.44e3
VSB_PILOT_TOL_HZ = 30e3
MIN_VSB_PILOT_FRACTION = 0.01
SNR_METHOD = (
    "A/321 symbol-0 repetition (C at lag 2048, B at lag 504 +1 carrier), "
    "bootstrap power over noise in its 4.5 MHz band, lines excised"
)


# =============================================================================
# A/321 bootstrap symbol 0
# =============================================================================


def pn_sequence(seed: int, count: int) -> np.ndarray:
    """A/321 Figure 5.2 LFSR, g(x) = x^16 + x^15 + x^14 + x + 1, output r0."""
    out = np.empty(count, dtype=np.uint8)
    r = seed
    for k in range(count):
        out[k] = r & 1
        fb = (r ^ (r >> 1) ^ (r >> 14) ^ (r >> 15)) & 1
        r = (r >> 1) | (fb << 15)
    return out


def symbol0_bins(major: int = 0, minor: int = 0) -> np.ndarray:
    """Frequency-domain bootstrap symbol 0 (2048 bins, FFT order).

    s(k) = z(k + N_H) c(N_H + k) for k < 0 and z(k + N_H) c(N_H - k) for
    k > 0, DC null, with z(i) = exp(-j pi q i (i + 1) / N_ZC) and c = 1 - 2p.
    """
    q = ZC_ROOT[major]
    c = 1.0 - 2.0 * pn_sequence(PN_SEEDS[major][minor], ZC_HALF)
    bins = np.zeros(BOOTSTRAP_FFT_SIZE, dtype=np.complex128)
    for m in range(1, ZC_HALF + 1):
        for k in (-m, m):
            zi = k + ZC_HALF
            phase = (q * zi * (zi + 1)) % (2 * ZC_LENGTH)  # exact before trig
            bins[k % BOOTSTRAP_FFT_SIZE] = c[ZC_HALF - m] * np.exp(
                -1j * np.pi * phase / ZC_LENGTH
            )
    return bins


def symbol0_waveform(fs: float, major: int = 0, minor: int = 0) -> np.ndarray:
    """Bootstrap symbol 0 (C-A-B, Section 5.4.1) sampled at rate fs.

    A(t) is the band-limited (trigonometric) interpolant of the 2048-point
    IFFT, so the waveform is exact at any sample rate. Unit mean power.
    """
    bins = symbol0_bins(major, minor)
    k = np.concatenate((np.arange(-ZC_HALF, 0), np.arange(1, ZC_HALF + 1)))
    s = bins[k % BOOTSTRAP_FFT_SIZE]
    n = np.arange(int(round(BOOTSTRAP_SYMBOL_LEN * fs / BOOTSTRAP_RATE_HZ)))
    t = n * (BOOTSTRAP_RATE_HZ / fs)  # time in 6.144 MS/s samples
    u = np.where(t < 520, t + 1528, np.where(t < 2568, t - 520, t - 1024))
    out = np.empty(len(t), dtype=np.complex128)
    for a in range(0, len(t), 512):
        ph = np.exp(2j * np.pi * np.outer(u[a : a + 512], k) / BOOTSTRAP_FFT_SIZE)
        out[a : a + 512] = ph @ s
    out /= np.sqrt(ZC_LENGTH - 1)
    b = t >= 2568
    out[b] *= np.exp(2j * np.pi * t[b] / BOOTSTRAP_FFT_SIZE)  # B: +1 carrier
    return out / np.sqrt(np.mean(np.abs(out) ** 2))


# =============================================================================
# Bootstrap search
# =============================================================================


def candidate_versions(all_minors: bool) -> list:
    """(major, minor, inverted) to search; version 0.0 upright first."""
    minors = range(8) if all_minors else (0,)
    return [(0, m, inv) for m in minors for inv in (False, True)]


class BootstrapSearch:
    """Overlap-save matched filter for bootstrap symbol 0 at rate fs.

    Each FFT block first has its narrowband lines zeroed (bins far above the
    local median, widened by LINE_GUARD_BINS for leakage), so a strong CW
    spur neither masks a bootstrap nor counts in the normalising energy.
    The bootstrap occupies +-2.25 MHz, so the correlation is evaluated on a
    2x-decimated grid from the bins within +-fs/4 and each peak is then
    refined at the full rate. Requires fs >= 2 x 4.5 MHz plus CFO margin.
    """

    def __init__(
        self, fs: float, candidates: list, threshold: float = DETECT_THRESHOLD
    ):
        if fs < MIN_SAMPLE_RATE:
            raise ValueError(
                f"sample rate {fs / 1e6} MS/s below {MIN_SAMPLE_RATE / 1e6} MS/s"
            )
        self.fs = fs
        self.threshold = threshold
        self.candidates = list(candidates)
        self.ref_len = int(round(BOOTSTRAP_SYMBOL_LEN * fs / BOOTSTRAP_RATE_HZ))
        if self.ref_len >= CORR_FFT_SIZE // 2:
            raise ValueError(f"sample rate {fs / 1e6} MS/s too high for the correlator")
        self.edges = np.linspace(0, self.ref_len, SUB_BLOCKS + 1).astype(int)
        centres = (self.edges[:-1] + self.edges[1:]) / 2.0
        self.block_dt = float(np.mean(np.diff(centres))) / fs
        self.holdoff = int(0.01 * fs)  # bootstraps are >= 50 ms apart
        q = CORR_FFT_SIZE // 4
        self.kept = np.r_[0:q, CORR_FFT_SIZE - q : CORR_FFT_SIZE]
        self.refs = []
        self.filters = []
        cache = {}
        for major, minor, inverted in self.candidates:
            if (major, minor) not in cache:
                cache[(major, minor)] = symbol0_waveform(fs, major, minor)
            ref = cache[(major, minor)]
            if inverted:
                ref = np.conj(ref)
            f = np.empty((SUB_BLOCKS, len(self.kept)), dtype=np.complex64)
            for b in range(SUB_BLOCKS):
                padded = np.zeros(CORR_FFT_SIZE, dtype=np.complex128)
                padded[self.edges[b] : self.edges[b + 1]] = ref[
                    self.edges[b] : self.edges[b + 1]
                ]
                f[b] = np.conj(np.fft.fft(padded))[self.kept]
            self.refs.append(ref)
            self.filters.append(f)

    @staticmethod
    def excise_lines(yf: np.ndarray):
        """Zero narrowband lines in an FFT block, in place."""
        p = (yf.real.astype(np.float64) ** 2 + yf.imag.astype(np.float64) ** 2).reshape(
            -1, 256
        )
        med = np.median(p, axis=1, keepdims=True)
        hot = (p > LINE_EXCISION * med).ravel()
        if not hot.any():
            return
        cs = np.concatenate(([0], np.cumsum(hot)))
        g = LINE_GUARD_BINS
        idx = np.arange(len(hot))
        lo = np.clip(idx - g, 0, len(hot))
        hi = np.clip(idx + g + 1, 0, len(hot))
        widened = (cs[hi] - cs[lo]) > 0
        yf[widened] = 0

    def scan(self, x) -> dict:
        """Search x (array or memmap). Returns detections and per-candidate maxima."""
        lr = self.ref_len
        step = (CORR_FFT_SIZE - lr + 1) & ~1  # even, so the 2x grid stays aligned
        best = [0.0] * len(self.candidates)
        found = [[] for _ in self.candidates]
        for pos in range(0, max(len(x) - lr + 1, 0), step):
            seg = np.asarray(x[pos : pos + CORR_FFT_SIZE], dtype=np.complex64)
            y = np.zeros(CORR_FFT_SIZE, dtype=np.complex64)
            y[: len(seg)] = seg
            nvalid = min(step, len(seg) - lr + 1)
            yf = np.fft.fft(y)
            self.excise_lines(yf)
            yc = np.fft.ifft(yf)[: len(seg)]
            e = np.concatenate(
                ([0.0], np.cumsum(np.abs(yc.astype(np.complex128)) ** 2))
            )
            energy = e[lr : lr + nvalid] - e[:nvalid]
            ed = energy[::2]
            denom = np.sqrt(np.maximum(ed, 1e-30) * lr)
            yk = yf[self.kept]
            for ci, filt in enumerate(self.filters):
                # Half-length IFFT of the kept bins = correlation at n = 2m,
                # scaled by 2 relative to the full-length IFFT.
                c = np.fft.ifft(yk[None, :] * filt, axis=1)[:, : len(ed)]
                metric = 0.5 * np.sum(np.abs(c), axis=0) / denom
                metric[ed <= 1e-20] = 0.0
                best[ci] = max(best[ci], float(metric.max(initial=0.0)))
                for m in self._peaks(metric):
                    det = self._refine(yc, e, 2 * m, nvalid, self.refs[ci])
                    if det is not None:
                        best[ci] = max(best[ci], det["metric"])
                        det["sample_start"] += pos
                        self._add(found[ci], det)
        return {"candidates": self.candidates, "max_metric": best, "detections": found}

    def _refine(self, yc, e, n0, nvalid, ref):
        """Full-rate metric and CFO around grid peak n0."""
        lr = self.ref_len
        best = None
        for n in range(max(n0 - 2, 0), min(n0 + 3, nvalid)):
            seg = yc[n : n + lr].astype(np.complex128)
            c = np.array(
                [
                    np.vdot(ref[a:b], seg[a:b])
                    for a, b in zip(self.edges[:-1], self.edges[1:])
                ]
            )
            energy = e[n + lr] - e[n]
            if energy <= 1e-20:
                continue
            metric = float(np.sum(np.abs(c)) / np.sqrt(energy * lr))
            if best is None or metric > best[1]:
                best = (n, metric, c)
        if best is None or best[1] <= self.threshold:
            return None
        n, metric, c = best
        cfo = float(
            np.angle(np.sum(c[1:] * np.conj(c[:-1]))) / (2 * np.pi * self.block_dt)
        )
        return {"sample_start": n, "metric": metric, "cfo_hz": cfo}

    def _peaks(self, metric: np.ndarray) -> list:
        idx = np.flatnonzero(metric > self.threshold * 0.9)  # refined below
        if len(idx) == 0:
            return []
        groups = np.split(idx, np.flatnonzero(np.diff(idx) > self.holdoff // 2) + 1)
        return [g[np.argmax(metric[g])] for g in groups]

    def _add(self, found: list, det: dict):
        if found and det["sample_start"] - found[-1]["sample_start"] <= self.holdoff:
            if det["metric"] > found[-1]["metric"]:
                found[-1] = det
            return
        found.append(det)


def find_bootstraps(
    x, fs: float, all_minors: bool = False, fallback: bool = True
) -> dict:
    """Find bootstrap symbol 0 in x.

    Version 0.0 is searched in both orientations over all of x. If that
    finds nothing (and fallback, not all_minors), minors 1-7 are searched over the
    first FALLBACK_SEARCH_S seconds and a match is then rescanned over all
    of x. Returns the matching candidate's detections, its version and
    orientation, and the strongest metric seen for any candidate.
    """
    res = BootstrapSearch(fs, candidate_versions(all_minors)).scan(x)
    best_seen = max(res["max_metric"])
    if not any(res["detections"]) and fallback and not all_minors:
        head = x[: int(FALLBACK_SEARCH_S * fs)]
        res = BootstrapSearch(fs, candidate_versions(True)[2:]).scan(head)
        best_seen = max(best_seen, max(res["max_metric"]))
        hits = [i for i, d in enumerate(res["detections"]) if d]
        if hits:
            ci = max(hits, key=lambda i: len(res["detections"][i]))
            res = BootstrapSearch(fs, [res["candidates"][ci]]).scan(x)
    counts = [len(d) for d in res["detections"]]
    ci = int(np.argmax([c + m for c, m in zip(counts, res["max_metric"])]))
    major, minor, inverted = res["candidates"][ci]
    dets = res["detections"][ci]
    for d in dets:
        d["snr_db"] = repetition_snr(x, fs, d["sample_start"], d["cfo_hz"], inverted)
    return {
        "detections": dets,
        "snr_db": float(np.median([d["snr_db"] for d in dets])) if dets else None,
        "version": f"{major}.{minor}" if dets else None,
        "inverted": bool(inverted) if dets else None,
        "max_metric": float(best_seen),
    }


def repetition_snr(x, fs: float, start: int, cfo_hz: float, inverted: bool) -> float:
    """SNR (dB) of the bootstrap whose symbol 0 starts at x[start].

    Symbol 0 is C-A-B (A/321 5.4.1): C, the first 520 samples (at
    6.144 MS/s), repeats 2048 samples later, and B, the last 504, repeats
    the 504 samples before it one carrier (3 kHz) higher. Over those
    windows the correlation of the received signal with itself, |P| / R
    (R the mean energy of the two halves), is S / (S + N) for bootstrap
    power S and noise N, so SNR = rho / (1 - rho). Echoes repeat as well,
    so multipath counts as signal, unlike a matched filter's, which takes
    echo energy for noise. Noise is counted in the bootstrap's 4.5 MHz
    band: the samples are band-limited to it around the CFO, with
    narrowband lines (which repeat at any lag) excised first.
    """
    n = CORR_FFT_SIZE
    lo = min(max(start - n // 2, 0), max(len(x) - n, 0))
    seg = np.zeros(n, dtype=np.complex128)
    part = np.asarray(x[lo : lo + n], dtype=np.complex128)
    seg[: len(part)] = part
    if inverted:
        seg = np.conj(seg)
        cfo_hz = -cfo_hz
    spec = np.fft.fft(seg)
    BootstrapSearch.excise_lines(spec)
    f = np.fft.fftfreq(n, 1.0 / fs)
    spec[np.abs(f - cfo_hz) > BOOTSTRAP_BAND_HZ / 2] = 0
    y = np.fft.ifft(spec)

    scale = fs / BOOTSTRAP_RATE_HZ  # capture samples per bootstrap-rate sample
    u = np.arange(n)

    def delayed(lag):
        """y, lag capture samples (fractional) later."""
        return np.fft.ifft(spec * np.exp(-2j * np.pi * f * lag / fs))

    def window(first, length, delayed, shift_hz):
        """(|P|, R) of y over [first, first + length) against delayed."""
        a = int(round(first))
        b = int(round(first + length))
        p = np.sum(
            y[a:b]
            * np.conj(delayed[a:b])
            * np.exp(-2j * np.pi * shift_hz * u[a:b] / fs)
        )
        r = np.sum(np.abs(y[a:b]) ** 2 + np.abs(delayed[a:b]) ** 2) / 2
        return abs(p), r

    carrier_hz = BOOTSTRAP_RATE_HZ / BOOTSTRAP_FFT_SIZE
    y_c = delayed(2048 * scale)
    y_b = delayed(504 * scale)
    best = 0.0
    for k in range(-2, 3):  # the matched-filter start is good to a sample or so
        s = start - lo + k
        pc, rc = window(s + 2048 * scale, 520 * scale, y_c, 0.0)
        pb, rb = window(s + 2568 * scale, 504 * scale, y_b, carrier_hz)
        if rc + rb > 0:
            best = max(best, (pc + pb) / (rc + rb))
    if best <= 0:
        return -MAX_SNR_DB
    snr = best / (1 - best) if best < 1 else np.inf
    return float(np.clip(10 * np.log10(snr), -MAX_SNR_DB, MAX_SNR_DB))


# =============================================================================
# Capture analysis
# =============================================================================


def spectrum_stats(x, fs: float, nfft: int = 4096, segments: int = 256) -> dict:
    """Welch PSD over segments spread across x: occupied width and strongest line."""
    starts = np.linspace(
        0, max(len(x) - nfft, 0), min(segments, max(len(x) // nfft, 1))
    )
    win = np.hanning(nfft)
    psd = np.zeros(nfft)
    for s in starts.astype(int):
        seg = np.asarray(x[s : s + nfft], dtype=np.complex128)
        if len(seg) < nfft:
            seg = np.pad(seg, (0, nfft - len(seg)))
        psd += np.abs(np.fft.fft(seg * win)) ** 2
    psd = np.fft.fftshift(psd)
    total = psd.sum()
    if total <= 0:
        return {
            "occupied_hz": 0.0,
            "line_fraction": 0.0,
            "line_hz": 0.0,
            "vsb_pilot_fraction": 0.0,
            "adjacent_vsb_pilot_fraction": 0.0,
        }
    freqs = (np.arange(nfft) - nfft // 2) * fs / nfft
    # Running median (65 bins) is the broadband floor; lines sit above it.
    pad = np.pad(psd, 32, mode="edge")
    smooth = np.array([np.median(pad[i : i + 65]) for i in range(nfft)])
    occupied = smooth > smooth.max() / 10.0  # -10 dB from the flat top
    line = np.maximum(psd - smooth, 0.0)
    k = int(np.argmax(line))

    def pilot(hz):
        """Line power within VSB_PILOT_TOL_HZ of +-hz (either orientation)."""
        return max(
            float(line[np.abs(freqs - f) <= VSB_PILOT_TOL_HZ].sum() / total)
            for f in (hz, -hz)
        )

    return {
        "occupied_hz": float(occupied.sum() * fs / nfft),
        "line_fraction": float(line[max(k - 3, 0) : k + 4].sum() / total),
        "line_hz": float(freqs[k]),
        "vsb_pilot_fraction": pilot(VSB_PILOT_HZ),
        "adjacent_vsb_pilot_fraction": pilot(VSB_PILOT_HZ + 6e6),
    }


def level_stats(x, chunk: int = 1 << 22) -> dict:
    n = 0
    power = 0.0
    clipped = 0
    dc = 0j
    for a in range(0, len(x), chunk):
        s = np.asarray(x[a : a + chunk], dtype=np.complex64)
        power += float(np.sum(np.abs(s.astype(np.complex128)) ** 2))
        dc += complex(np.sum(s, dtype=np.complex128))
        clipped += int(
            np.count_nonzero(
                (np.abs(s.real) >= CLIP_LEVEL) | (np.abs(s.imag) >= CLIP_LEVEL)
            )
        )
        n += len(s)
    n = max(n, 1)
    p = power / n
    return {
        "power_dbfs": float(10 * np.log10(p + 1e-30)),
        "dc_dbc": float(10 * np.log10(abs(dc / n) ** 2 / (p + 1e-30) + 1e-30)),
        "clip_fraction": clipped / n,
    }


def analyze_capture(
    x,
    fs: float,
    min_bootstraps: int = 1,
    all_minors: bool = False,
    fallback: bool = True,
) -> dict:
    """Verify an ATSC 3.0 capture. 'errors' reject it; 'warnings' are recorded.

    fallback=False skips the minors 1-7 search when version 0.0 is not
    found (channel scans, where most channels are empty).
    """
    result = {
        "errors": [],
        "warnings": [],
        "duration_s": len(x) / fs,
        "sample_rate": fs,
    }
    result.update(level_stats(x))
    result.update(spectrum_stats(x, fs))
    bs = find_bootstraps(x, fs, all_minors, fallback)
    result["bootstrap"] = bs
    dets = bs["detections"]

    if not dets:
        result["errors"].append(
            f"no A/321 bootstrap (best matched-filter metric {bs['max_metric']:.3f}, "
            f"threshold {DETECT_THRESHOLD})"
        )
    elif len(dets) < min_bootstraps:
        result["errors"].append(f"{len(dets)} bootstrap(s), need {min_bootstraps}")
    if result["clip_fraction"] > MAX_CLIP_FRACTION:
        result["errors"].append(
            f"clipping on {100 * result['clip_fraction']:.4f}% of samples; lower the gain"
        )

    lo, hi = ATSC3_OCCUPIED_HZ
    if not lo <= result["occupied_hz"] <= hi:
        result["warnings"].append(
            f"occupied bandwidth {result['occupied_hz'] / 1e6:.2f} MHz, "
            f"expected {lo / 1e6:.1f}-{hi / 1e6:.1f} MHz"
        )
    if result["line_fraction"] > MAX_LINE_FRACTION:
        result["warnings"].append(
            f"narrowband line at {result['line_hz'] / 1e3:+.1f} kHz holds "
            f"{100 * result['line_fraction']:.1f}% of the power"
        )
    if result["power_dbfs"] < MIN_LEVEL_DBFS:
        result["warnings"].append(
            f"level {result['power_dbfs']:.1f} dBFS below {MIN_LEVEL_DBFS:.0f} dBFS "
            "(the replay tests' floor); raise the gain"
        )
    if bs["inverted"]:
        result["warnings"].append("spectrum inverted")
    if len(dets) > 1:
        cfos = [d["cfo_hz"] for d in dets]
        if max(cfos) - min(cfos) > MAX_CFO_SPREAD_HZ:
            result["warnings"].append(
                f"CFO spread {max(cfos) - min(cfos):.0f} Hz across bootstraps"
            )
    result["valid"] = not result["errors"]
    return result


def diagnose(
    result: dict,
    min_bootstraps: int = 1,
    gain_db: float = None,
    gain_range: tuple = None,
    all_minors: bool = False,
    fallback: bool = True,
) -> dict:
    """Whether bootstrap detection worked, why not, and what to change.

    result: analyze_capture()'s. gain_db / gain_range: the gain used and
    the radio's (min, max), when known. Returns {"verdict": "detected" |
    "marginal" | "not detected", "reasons": [str], "actions": [{"knob",
    "value", "why"}]}; knob is one of gain, dwell, settle, retry,
    all_minors, none (nothing in this script can fix it: channel, antenna,
    transmitter). value is the suggested setting or None. The thresholds
    are this detector's (see MARGINAL_METRIC); decoding past the bootstrap
    needs more SNR than detection.
    """
    bs = result["bootstrap"]
    dets = bs["detections"]
    reasons, actions = [], []

    def act(knob, value, why):
        actions.append({"knob": knob, "value": value, "why": why})

    def gain_by(delta_db, why):
        if gain_db is None:
            act("gain", None, f"{why}: change the gain by {delta_db:+.0f} dB")
            return
        lo, hi = gain_range if gain_range else (-np.inf, np.inf)
        new = round(float(min(max(gain_db + delta_db, lo), hi)), 1)
        if new == gain_db:
            reasons.append(
                f"{why}, but the gain is already at its limit ({gain_db:g} dB)"
            )
            act(
                "none",
                None,
                "more signal needs the antenna, a preamplifier or another site",
            )
        else:
            act("gain", new, why)

    clipped = result["clip_fraction"] > MAX_CLIP_FRACTION
    if clipped:
        reasons.append(f"clipping on {100 * result['clip_fraction']:.4f}% of samples")
        gain_by(-GAIN_STEP_DB, "clipping distorts the signal")
    elif result["power_dbfs"] < MIN_LEVEL_DBFS:
        reasons.append(f"level {result['power_dbfs']:.1f} dBFS is low")
        gain_by(TARGET_LEVEL_DBFS - result["power_dbfs"], "raise the level")

    if result["adjacent_vsb_pilot_fraction"] >= MIN_VSB_PILOT_FRACTION:
        reasons.append(
            "an adjacent channel carries ATSC 1.0 (8-VSB pilot "
            f"{100 * result['adjacent_vsb_pilot_fraction']:.1f}% of the captured power)"
        )

    snr = bs["snr_db"]
    if len(dets) >= min_bootstraps:
        verdict = "detected"
        if snr is not None and snr < LOW_MARGIN_SNR_DB:
            verdict = "marginal"
            reasons.append(
                f"bootstrap SNR {snr:.1f} dB is within 6 dB of the detection limit (~-10 dB)"
            )
            act("retry", None, "a weak signal varies; another capture may do better")
    elif dets:
        verdict = "marginal"
        reasons.append(
            f"{len(dets)} bootstrap(s) in {result['duration_s']:.1f} s, need {min_bootstraps}"
        )
        starts = [d["sample_start"] for d in dets]
        period_s = MAX_FRAME_S
        if len(starts) > 1:
            period_s = (
                (starts[-1] - starts[0]) / (len(starts) - 1) / result["sample_rate"]
            )
        act(
            "dwell", round((min_bootstraps + 1) * period_s, 1), "room for enough Frames"
        )
    elif bs["max_metric"] >= MARGINAL_METRIC:
        verdict = "marginal"
        reasons.append(
            f"a bootstrap-like correlation (metric {bs['max_metric']:.3f}) is below "
            f"the threshold {DETECT_THRESHOLD}: the signal is too weak"
        )
        if not clipped and result["power_dbfs"] >= MIN_LEVEL_DBFS:
            act("retry", None, "a weak signal varies; another capture may do better")
            act(
                "none",
                None,
                "more signal needs the antenna, a preamplifier or another site",
            )
        act(
            "dwell",
            max(MAX_FRAME_S + 0.5, 2 * result["duration_s"]),
            "more Frames to catch",
        )
    else:
        verdict = "not detected"
        if result["vsb_pilot_fraction"] >= MIN_VSB_PILOT_FRACTION:
            reasons.append(
                "the channel carries ATSC 1.0 (8-VSB pilot "
                f"{100 * result['vsb_pilot_fraction']:.1f}% of the captured power)"
            )
            act("none", None, "not ATSC 3.0: choose another channel")
        else:
            if result["duration_s"] < FALLBACK_SEARCH_S:
                reasons.append(
                    f"{result['duration_s']:.1f} s may hold no bootstrap (Frames last up "
                    f"to {MAX_FRAME_S:g} s)"
                )
                act("dwell", FALLBACK_SEARCH_S, "cover the longest Frame")
            if not all_minors and not fallback:
                act("all_minors", True, "only bootstrap version 0.0 was searched")
            if not clipped and result["power_dbfs"] >= MIN_LEVEL_DBFS:
                reasons.append("no bootstrap-like correlation at a usable level")
                act(
                    "none",
                    None,
                    "no ATSC 3.0 here: check the channel, antenna and transmitter",
                )

    if len(dets) > 1:
        cfos = [d["cfo_hz"] for d in dets]
        if max(cfos) - min(cfos) > MAX_CFO_SPREAD_HZ:
            reasons.append(
                f"CFO drifts {max(cfos) - min(cfos):.0f} Hz across bootstraps"
            )
            act("settle", None, "a longer settle lets the LO stabilise first")
    return {"verdict": verdict, "reasons": reasons, "actions": actions}


def print_diagnosis(diag: dict):
    print(f"  Detection: {diag['verdict']}")
    for r in diag["reasons"]:
        print(f"    because {r}")
    for a in diag["actions"]:
        value = a["value"]
        shown = "" if value is None or isinstance(value, bool) else f" {value:g}"
        print(f"    try: {a['knob']}{shown} ({a['why']})")


def print_report(result: dict, fs: float):
    bs = result["bootstrap"]
    dets = bs["detections"]
    print(
        f"  Level: {result['power_dbfs']:.1f} dBFS, DC {result['dc_dbc']:.1f} dBc, "
        f"clipped {100 * result['clip_fraction']:.5f}%"
    )
    print(
        f"  Occupied bandwidth: {result['occupied_hz'] / 1e6:.2f} MHz; strongest line "
        f"{result['line_hz'] / 1e3:+.1f} kHz ({100 * result['line_fraction']:.1f}% of power)"
    )
    if dets:
        print(
            f"  Bootstraps: {len(dets)} (version {bs['version']}"
            f"{', spectrum inverted' if bs['inverted'] else ''}), "
            f"median SNR {bs['snr_db']:.1f} dB in the 4.5 MHz bootstrap band"
        )
        for d in dets[:10]:
            print(
                f"    sample {d['sample_start']:>10d}  t={d['sample_start'] / fs:8.4f} s  "
                f"metric {d['metric']:.3f}  SNR {d['snr_db']:5.1f} dB  CFO {d['cfo_hz']:+8.1f} Hz"
            )
        if len(dets) > 10:
            print(f"    ... {len(dets) - 10} more")
    else:
        print(f"  Bootstraps: none (best metric {bs['max_metric']:.3f})")
    for w in result["warnings"]:
        print(f"  WARNING: {w}")
    for e in result["errors"]:
        print(f"  ERROR: {e}")
    print(f"  Verdict: {'VALID' if result['valid'] else 'INVALID'}")


# =============================================================================
# SigMF
# =============================================================================


def bootstrap_annotations(result: dict, fs: float) -> list:
    bs = result["bootstrap"]
    count = int(round(BOOTSTRAP_SYMBOL_LEN * fs / BOOTSTRAP_RATE_HZ))
    return [
        {
            "core:sample_start": d["sample_start"],
            "core:sample_count": count,
            "core:description": f"A/321 bootstrap, version {bs['version']}, symbol 0 starts here",
            "atsc3:metric": round(d["metric"], 4),
            "atsc3:snr_db": round(d["snr_db"], 2),
            "atsc3:cfo_hz": round(d["cfo_hz"], 1),
        }
        for d in bs["detections"]
    ]


def create_sigmf_meta(
    freq_hz: float,
    sample_rate: float,
    gain_db: float,
    num_samples: int,
    channel: int = None,
    capture_time: datetime.datetime = None,
    annotations: list = None,
) -> dict:
    """Create SigMF metadata structure."""
    if capture_time is None:
        capture_time = datetime.datetime.now(datetime.timezone.utc)
    stamp = capture_time.astimezone(datetime.timezone.utc).strftime(
        "%Y-%m-%dT%H:%M:%S.%fZ"
    )
    return {
        "global": {
            "core:datatype": "cf32_le",
            "core:sample_rate": sample_rate,
            "core:version": "1.0.0",
            "core:description": "ATSC 3.0 capture from USRP N2x0 + TVRX",
            "core:author": "OpenATSC3 capture_iq.py",
            "core:recorder": "UHD",
            "atsc3:channel": channel,
            "atsc3:num_samples": num_samples,
            "uhd:gain_db": gain_db,
        },
        "captures": [
            {
                "core:sample_start": 0,
                "core:frequency": freq_hz,
                "core:datetime": stamp,
            }
        ],
        "annotations": annotations or [],
    }


def validation_meta(result: dict) -> dict:
    keys = (
        "power_dbfs",
        "dc_dbc",
        "clip_fraction",
        "occupied_hz",
        "line_hz",
        "line_fraction",
    )
    out = {k: result[k] for k in keys}
    out.update(
        {
            "bootstrap_count": len(result["bootstrap"]["detections"]),
            "bootstrap_version": result["bootstrap"]["version"],
            "max_metric": result["bootstrap"]["max_metric"],
            "snr_db": result["bootstrap"]["snr_db"],
            "snr_method": SNR_METHOD,
            "threshold": DETECT_THRESHOLD,
            "warnings": result["warnings"],
            "errors": result["errors"],
            "valid": result["valid"],
            "method": "A/321 symbol-0 matched filter, 8 sub-blocks, both orientations",
        }
    )
    if "diagnosis" in result:
        out["diagnosis"] = result["diagnosis"]
    return out


def write_sigmf(filepath: Path, samples: np.ndarray, metadata: dict):
    """Write SigMF data and metadata files."""
    data_path = filepath.with_suffix(".sigmf-data")
    samples.astype(np.complex64).tofile(data_path)
    meta_path = filepath.with_suffix(".sigmf-meta")
    with open(meta_path, "w") as f:
        json.dump(metadata, f, indent=2)
        f.write("\n")
    print(f"  Wrote: {data_path} ({data_path.stat().st_size / 1e6:.1f} MB)")
    print(f"  Wrote: {meta_path}")
    return data_path, meta_path


def load_sigmf(data_path: str):
    """Memory-map a cf32_le SigMF recording; returns (samples, sample_rate, meta)."""
    data = Path(data_path)
    meta_path = data.with_suffix(".sigmf-meta")
    with open(meta_path) as f:
        meta = json.load(f)
    dtype = meta["global"].get("core:datatype")
    if dtype != "cf32_le":
        raise ValueError(f"{meta_path}: datatype {dtype}, only cf32_le is supported")
    with open(data, "rb") as f:
        if f.read(40).startswith(b"version https://git-lfs"):
            raise ValueError(f"{data} is a git-lfs pointer; run `git lfs pull`")
    x = np.memmap(data, dtype=np.complex64, mode="r")
    return x, float(meta["global"]["core:sample_rate"]), meta


# =============================================================================
# USRP Interface
# =============================================================================


class CaptureError(RuntimeError):
    pass


def stream_samples(
    streamer, num_samples: int, skip: int, rate: float, chunk: int = 1 << 16
):
    """Receive skip + num_samples contiguous samples; keep the last num_samples.

    Raises CaptureError on overflow, sequence errors or a time-stamp gap, so
    no saved capture has dropped samples. Returns (samples, first_time_s).
    """
    out = np.empty(num_samples, dtype=np.complex64)
    rbuf = np.zeros((1, chunk), dtype=np.complex64)
    md = uhd.types.RXMetadata()
    cmd = uhd.types.StreamCMD(uhd.types.StreamMode.start_cont)
    cmd.stream_now = True
    streamer.issue_stream_cmd(cmd)
    total = skip + num_samples
    got = 0
    t_first = None
    first_kept_time = None
    try:
        while got < total:
            n = streamer.recv(rbuf, md, 3.0 if got == 0 else 0.5)
            err = md.error_code
            if err == uhd.types.RXMetadataErrorCode.overflow:
                raise CaptureError(f"overflow after {got} samples (samples dropped)")
            if err != uhd.types.RXMetadataErrorCode.none:
                raise CaptureError(f"receive error {err} after {got} samples")
            if getattr(md, "out_of_sequence", False):
                raise CaptureError(f"out-of-sequence packet after {got} samples")
            if n == 0:
                continue
            if md.has_time_spec:
                t = md.time_spec.get_real_secs()
                if t_first is None:
                    t_first = t - got / rate
                elif abs(t - (t_first + got / rate)) > 0.5 / rate:
                    raise CaptureError(
                        f"time-stamp gap of {(t - t_first) * rate - got:.0f} samples"
                    )
            take = min(n, total - got)
            lo = max(skip - got, 0)
            if lo < take:
                dst = got + lo - skip
                if first_kept_time is None and t_first is not None:
                    first_kept_time = t_first + (got + lo) / rate
                out[dst : dst + take - lo] = rbuf[0, lo:take]
            got += take
    finally:
        stop = uhd.types.StreamCMD(uhd.types.StreamMode.stop_cont)
        stop.stream_now = True
        streamer.issue_stream_cmd(stop)
        # Drain until the stream times out, so the next capture starts clean.
        for _ in range(10000):
            n = streamer.recv(rbuf, md, 0.1)
            if n == 0 and md.error_code == uhd.types.RXMetadataErrorCode.timeout:
                break
    return out, first_kept_time


class USRPCapture:
    """USRP N2x0 + TVRX capture interface."""

    def __init__(self, device_args: str = ""):
        self.usrp = None
        self.streamer = None
        self.device_args = device_args
        self.info = {}

    def connect(self) -> bool:
        if not UHD_AVAILABLE:
            print("ERROR: python3-uhd required. Install with: apt install python3-uhd")
            return False
        try:
            self.usrp = uhd.usrp.MultiUSRP(self.device_args)
            rx_info = dict(self.usrp.get_usrp_rx_info(0))
            self.info = {
                "uhd_version": getattr(uhd, "get_version_string", lambda: "unknown")(),
                "mboard": rx_info.get("mboard_id", "unknown"),
                "dboard": rx_info.get("rx_id", "unknown"),
                "subdev": rx_info.get("rx_subdev_name", "unknown"),
            }
            print(
                f"Connected: {self.info['mboard']} / {self.info['dboard']} "
                f"({self.info['subdev']}), UHD {self.info['uhd_version']}"
            )
            return True
        except Exception as e:
            print(f"ERROR: Failed to connect to USRP: {e}")
            return False

    def configure(self, freq_hz: float, sample_rate: float, gain_db: float) -> dict:
        """Tune; returns the actual settings, or None on failure."""
        if not (TVRX_FREQ_MIN <= freq_hz <= TVRX_FREQ_MAX):
            print(f"ERROR: Frequency {freq_hz / 1e6:.3f} MHz outside TVRX range")
            return None
        try:
            self.usrp.set_rx_rate(sample_rate, 0)
            tune = self.usrp.set_rx_freq(uhd.types.TuneRequest(freq_hz), 0)
            rng = self.usrp.get_rx_gain_range(0)
            gain = min(max(gain_db, rng.start()), rng.stop())
            if gain != gain_db:
                print(
                    f"  WARNING: gain {gain_db} dB outside {rng.start()}..{rng.stop()} dB, "
                    f"using {gain} dB"
                )
            self.usrp.set_rx_gain(gain, 0)
            if self.streamer is None:
                st_args = uhd.usrp.StreamArgs("fc32", "sc16")
                st_args.channels = [0]
                self.streamer = self.usrp.get_rx_stream(st_args)
            actual = {
                "rate": self.usrp.get_rx_rate(0),
                "freq": self.usrp.get_rx_freq(0),
                "gain": self.usrp.get_rx_gain(0),
                "rf_freq": getattr(tune, "actual_rf_freq", None),
                "dsp_freq": getattr(tune, "actual_dsp_freq", None),
                "gain_range": (rng.start(), rng.stop()),
            }
        except Exception as e:
            print(f"ERROR: Failed to configure USRP: {e}")
            return None
        if abs(actual["rate"] - sample_rate) > 1.0:
            print(
                f"  NOTE: sample rate {actual['rate'] / 1e6:.6f} MS/s "
                f"(requested {sample_rate / 1e6:.6f})"
            )
        if abs(actual["freq"] - freq_hz) > 1.0:
            print(
                f"  WARNING: tuned to {actual['freq'] / 1e6:.6f} MHz "
                f"(requested {freq_hz / 1e6:.6f})"
            )
        return actual

    def capture(self, num_samples: int, settle_s: float, rate: float, retries: int = 2):
        """Contiguous capture after settle_s; retries on dropped samples."""
        for attempt in range(retries + 1):
            try:
                return stream_samples(
                    self.streamer, num_samples, int(settle_s * rate), rate
                )
            except CaptureError as e:
                print(f"  Capture attempt {attempt + 1} failed: {e}")
        raise CaptureError(f"no clean capture in {retries + 1} attempts")

    def close(self):
        self.streamer = None
        self.usrp = None


# =============================================================================
# Modes
# =============================================================================


def probe_channel(
    usrp, freq_hz, rate, gain, dwell_s, settle_s, all_minors=False
) -> dict:
    """Tune, capture dwell_s seconds and analyze them (no minor-version fallback).

    Returns analyze_capture()'s result plus the actual settings ("actual").
    Raises CaptureError if the radio cannot be configured or streamed.
    """
    actual = usrp.configure(freq_hz, rate, gain)
    if actual is None:
        raise CaptureError(f"cannot configure {freq_hz / 1e6:.3f} MHz")
    x, _ = usrp.capture(int(round(dwell_s * actual["rate"])), settle_s, actual["rate"])
    result = analyze_capture(x, actual["rate"], 1, all_minors, fallback=False)
    result["actual"] = actual
    return result


def scan_channels(usrp: USRPCapture, args) -> list:
    """Search each channel for bootstraps (version 0.0 unless --all-minors)."""
    channels = args.channels or US_TV_CHANNELS
    active = []
    print(f"\nScanning {len(channels)} channel(s), {args.search:.1f} s each...")
    print("-" * 60)
    for ch in channels:
        freq = CHANNEL_PLAN[ch]
        print(f"  Channel {ch:2d} ({freq / 1e6:.0f} MHz): ", end="", flush=True)
        try:
            res = probe_channel(
                usrp,
                freq,
                args.rate,
                args.gain,
                args.search,
                args.settle,
                args.all_minors,
            )
        except CaptureError as e:
            print(f"FAILED ({e})")
            continue
        bs = res["bootstrap"]
        if bs["detections"]:
            print(
                f"ATSC 3.0: {len(bs['detections'])} bootstrap(s), version {bs['version']}"
                f"{', inverted' if bs['inverted'] else ''}, metric "
                f"{max(d['metric'] for d in bs['detections']):.2f}, "
                f"level {res['power_dbfs']:.1f} dBFS"
            )
            active.append(ch)
        else:
            print(f"none (best metric {bs['max_metric']:.3f})")
        actual = res["actual"]
        diag = diagnose(
            res,
            1,
            actual["gain"],
            actual.get("gain_range"),
            args.all_minors,
            fallback=False,
        )
        if diag["verdict"] != "detected" or diag["actions"]:
            print_diagnosis(diag)
    print("-" * 60)
    print(f"Found {len(active)} channel(s) with ATSC 3.0 bootstraps: {active}")
    return active


def verify_file(path: str, min_bootstraps: int, all_minors: bool) -> int:
    x, fs, meta = load_sigmf(path)
    print(f"Verifying {path}: {len(x):,} samples at {fs / 1e6:.4f} MS/s")
    result = analyze_capture(x, fs, min_bootstraps, all_minors)
    print_report(result, fs)
    print_diagnosis(
        diagnose(
            result, min_bootstraps, meta["global"].get("uhd:gain_db"), None, all_minors
        )
    )
    return 0 if result["valid"] else 2


def capture_mode(usrp: USRPCapture, args, freq_hz: float, channel) -> int:
    actual = usrp.configure(freq_hz, args.rate, args.gain)
    if actual is None:
        return 1
    rate = actual["rate"]
    duration = args.search if args.validate_only else args.duration
    num_samples = int(round(duration * rate))
    print(
        f"\nCapturing {duration:.1f} s ({num_samples:,} samples) "
        f"after {args.settle:.1f} s settle..."
    )
    started = datetime.datetime.now(datetime.timezone.utc)
    t0 = time.time()
    try:
        samples, _ = usrp.capture(num_samples, args.settle, rate, args.retries)
    except CaptureError as e:
        print(f"ERROR: {e}")
        return 1
    print(f"  Captured {len(samples):,} contiguous samples in {time.time() - t0:.1f} s")

    print("\nVerifying (A/321 bootstrap matched filter)...")
    min_bs = 1 if args.validate_only else args.min_bootstraps
    result = analyze_capture(samples, rate, min_bs, args.all_minors)
    print_report(result, rate)
    result["diagnosis"] = diagnose(
        result, min_bs, actual["gain"], actual.get("gain_range"), args.all_minors
    )
    print_diagnosis(result["diagnosis"])
    if args.validate_only:
        return 0 if result["valid"] else 2
    if not result["valid"] and not args.force:
        print("  Not saved (use --force to save an invalid capture)")
        return 2

    if result["bootstrap"]["inverted"]:
        # Conjugation un-inverts the spectrum; positions are unchanged and
        # every CFO changes sign.
        np.conjugate(samples, out=samples)
        for d in result["bootstrap"]["detections"]:
            d["cfo_hz"] = -d["cfo_hz"]
        print("  Spectrum was inverted: samples conjugated before saving")

    if args.output:
        output_path = Path(args.output)
    else:
        output_dir = Path(args.output_dir)
        output_dir.mkdir(parents=True, exist_ok=True)
        stamp = started.strftime("%Y%m%d_%H%M%S")
        name = f"ch{channel:02d}" if channel else f"f{freq_hz / 1e6:.1f}MHz"
        output_path = output_dir / f"{name}_{int(round(duration))}sec_{stamp}"

    meta = create_sigmf_meta(
        freq_hz=actual["freq"],
        sample_rate=rate,
        gain_db=actual["gain"],
        num_samples=len(samples),
        channel=channel,
        capture_time=started,
        annotations=bootstrap_annotations(result, rate),
    )
    meta["global"][
        "core:hw"
    ] = f"{usrp.info.get('mboard')} + {usrp.info.get('dboard')}, UHD {usrp.info.get('uhd_version')}"
    meta["global"]["uhd:tune"] = {
        "requested_freq_hz": freq_hz,
        "rf_freq_hz": actual["rf_freq"],
        "dsp_freq_hz": actual["dsp_freq"],
    }
    meta["global"]["atsc3:settle_s"] = args.settle
    meta["global"]["atsc3:spectrum_inverted_corrected"] = bool(
        result["bootstrap"]["inverted"]
    )
    meta["global"]["atsc3:validation"] = validation_meta(result)
    print("\nWriting capture...")
    write_sigmf(output_path, samples, meta)
    return 0 if result["valid"] else 2


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description="ATSC 3.0 IQ capture and verification for USRP N2x0 + TVRX",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  %(prog)s --scan --device addr=192.168.10.2
  %(prog)s --channel 35 --duration 10
  %(prog)s --verify test/captures/ch35_10sec_20261201_120000.sigmf-data

Exit status: 0 valid, 1 device/argument error, 2 capture failed verification.
        """,
    )
    parser.add_argument(
        "--channel", "-c", type=int, help="TV channel (2-36; 38-51 outside the US)"
    )
    parser.add_argument("--freq", "-f", type=float, help="Centre frequency in Hz")
    parser.add_argument(
        "--duration",
        "-d",
        type=float,
        default=DEFAULT_DURATION,
        help=f"Capture duration in s (default {DEFAULT_DURATION})",
    )
    parser.add_argument(
        "--rate",
        "-r",
        type=float,
        default=DEFAULT_SAMPLE_RATE,
        help=f"Sample rate in S/s (default {DEFAULT_SAMPLE_RATE / 1e6} MS/s)",
    )
    parser.add_argument(
        "--gain",
        "-g",
        type=float,
        default=DEFAULT_GAIN,
        help=f"UHD total RX gain in dB (default {DEFAULT_GAIN})",
    )
    parser.add_argument(
        "--settle",
        type=float,
        default=DEFAULT_SETTLE,
        help=f"Seconds discarded after tuning (default {DEFAULT_SETTLE})",
    )
    parser.add_argument(
        "--search",
        type=float,
        default=DEFAULT_SEARCH,
        help=f"Seconds searched per channel in --scan/--validate-only "
        f"(default {DEFAULT_SEARCH}; frames can be up to 5 s)",
    )
    parser.add_argument(
        "--min-bootstraps",
        type=int,
        default=2,
        help="Bootstraps a saved capture must contain (default 2)",
    )
    parser.add_argument(
        "--all-minors",
        action="store_true",
        help="Search bootstrap minor versions 0-7 from the start",
    )
    parser.add_argument(
        "--retries",
        type=int,
        default=2,
        help="Re-captures after dropped samples (default 2)",
    )
    parser.add_argument(
        "--output", "-o", type=str, help="Output path without extension"
    )
    parser.add_argument(
        "--output-dir",
        type=str,
        default=DEFAULT_OUTPUT_DIR,
        help=f"Output directory (default {DEFAULT_OUTPUT_DIR})",
    )
    parser.add_argument("--device", type=str, default="", help="UHD device args")
    parser.add_argument(
        "--scan", action="store_true", help="Search channels for ATSC 3.0"
    )
    parser.add_argument("--channels", type=int, nargs="+", help="Channels for --scan")
    parser.add_argument(
        "--validate-only",
        action="store_true",
        help="Capture --search seconds, verify, do not save",
    )
    parser.add_argument(
        "--verify",
        type=str,
        metavar="FILE",
        help="Verify a saved .sigmf-data file (no hardware)",
    )
    parser.add_argument(
        "--force", action="store_true", help="Save a capture that fails verification"
    )
    args = parser.parse_args(argv)

    if args.verify:
        return verify_file(args.verify, args.min_bootstraps, args.all_minors)

    channel = None
    freq_hz = None
    for ch in [args.channel] if args.channel else (args.channels or []):
        if ch not in CHANNEL_PLAN:
            print(f"ERROR: Invalid channel {ch}. Valid: {sorted(CHANNEL_PLAN)}")
            return 1
        if ch not in US_TV_CHANNELS:
            print(
                f"NOTE: channel {ch} has not been a US TV channel since the 2020 repack"
            )
    if args.channel:
        channel = args.channel
        freq_hz = CHANNEL_PLAN[channel]
    elif args.freq:
        freq_hz = args.freq
        channel = next(
            (c for c, f in CHANNEL_PLAN.items() if abs(f - freq_hz) < 100e3), None
        )
    elif not args.scan:
        print("ERROR: Must specify --channel, --freq, --scan or --verify")
        return 1

    print("=" * 60)
    print("ATSC 3.0 IQ Capture Utility")
    print("=" * 60)
    usrp = USRPCapture(args.device)
    if not usrp.connect():
        return 1
    try:
        if args.scan:
            scan_channels(usrp, args)
            return 0
        return capture_mode(usrp, args, freq_hz, channel)
    finally:
        usrp.close()


if __name__ == "__main__":
    sys.exit(main())
