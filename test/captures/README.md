# test/captures/

IQ capture fixtures used by the capture-replay integration tests
(`test/integration/test_iq_replay.cc`, `test/integration/test_signal_chain.cc`).
Tracked via git-lfs (`*.sigmf-data`, `*.sigmf-meta`); run `git lfs pull`
before running these tests locally.

Both fixtures are committed as git-lfs objects (~1 GB each). Their
`.sigmf-meta` files annotate all detected bootstraps with sample positions,
correlation metrics, SNR estimates, and CFO values. With them present the
capture-replay tests run instead of skipping.

## Captures

| File | Channel | Frequency | Duration | Bootstraps | Size |
|------|---------|-----------|----------|------------|------|
| `ch25_10sec_20261213_032511.*` | 25 | 539 MHz | 10 s | 41 | 1.0 GB |
| `ch33_10sec_20261213_032150.*` | 33 | 587 MHz | 10 s | 40 | 1.0 GB |

## Provenance

These are **real off-air recordings** captured on 2026-12-13 using a
USRP N210 + TVRX2 daughterboard at 12.5 MS/s, 30 dB gain. The captures
contain live ATSC 3.0 broadcasts from two different stations, validated
using A/321 symbol-0 matched filter detection:

- **Channel 25** (539 MHz) — Strong signal (-4.6 dBFS), 41 bootstraps
  detected with max correlation metric 0.72, ~370 Hz CFO. Occupied
  bandwidth slightly wider than nominal due to adjacent channel energy.
- **Channel 33** (587 MHz) — Moderate signal (-5.1 dBFS), 40 bootstraps
  detected with max correlation metric 0.62, ~290-400 Hz CFO. Clean
  6.1 MHz occupied bandwidth matching A/322 specification.

Both captures have full bootstrap annotations in their metadata including
per-bootstrap metrics, SNR estimates, and CFO values for validation.

## Capture Tool

To capture additional IQ files:

```bash
# Scan for active ATSC 3.0 channels
./apps/capture_iq.py --device "addr=192.168.10.2" --scan

# Capture specific channel
./apps/capture_iq.py --device "addr=192.168.10.2" --channel 25 --duration 10
```

Captures save to this directory in SigMF format with ATSC 3.0 metadata
extensions. The capture tool validates signals using A/321 bootstrap
detection before saving.

## Synthetic Fixtures

For deterministic unit testing without hardware, synthetic captures can
be generated using `scripts/generate_synthetic_capture.py`. These
implement A/321 bootstraps with known parameters but lack the full
post-bootstrap waveform present in real broadcasts.
