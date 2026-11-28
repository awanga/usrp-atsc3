# test/captures/

IQ capture fixtures used by the capture-replay integration tests
(`test/integration/test_iq_replay.cc`, `test/integration/test_signal_chain.cc`).
Tracked via git-lfs (`*.sigmf-data`, `*.sigmf-meta`); run `git lfs pull`
before running these tests locally.

Both fixtures are committed as git-lfs objects (~1 GB each). Their
`.sigmf-meta` files annotate the first detected bootstrap with its start
sample and CFO estimate. With them present the capture-replay tests run
instead of skipping.

## Captures

| File | Channel | Frequency | Duration | SNR | Size |
|------|---------|-----------|----------|-----|------|
| `ch35_10sec_20261127_162411.*` | 35 | 599 MHz | 10 s | 33.3 dB | 996 MB |
| `ch38_10sec_20261127_162546.*` | 38 | 617 MHz | 10 s | 13.5 dB | 999 MB |

## Provenance

These are **real off-air recordings** captured on 2026-11-27 using a
USRP N210 + TVRX daughterboard at 12.5 MS/s, 30 dB gain. The captures
contain live ATSC 3.0 broadcasts from two different stations, providing
diverse test coverage:

- **Channel 35** — Strong signal (-4.8 dBFS, 33.3 dB SNR). Good for
  validating the happy path through the signal chain.
- **Channel 38** — Moderate signal (-13.8 dBFS, 13.5 dB SNR). Useful for
  testing robustness under less ideal conditions.

Both captures have bootstrap sync points annotated in their metadata,
with CFO estimates (~978 Hz and ~-2349 Hz respectively) that the tests
can verify against.

## Capture Tool

To capture additional IQ files:

```bash
# Scan for active ATSC 3.0 channels
./apps/capture_iq.py --device "addr=192.168.10.2" --scan

# Capture specific channel
./apps/capture_iq.py --device "addr=192.168.10.2" --channel 35 --duration 10
```

Captures save to this directory in SigMF format with ATSC 3.0 metadata
extensions.

## Synthetic Fixtures

For deterministic unit testing without hardware, synthetic captures can
be generated using `scripts/generate_synthetic_capture.py`. These
implement A/321 bootstraps with known parameters but lack the full
post-bootstrap waveform present in real broadcasts.
