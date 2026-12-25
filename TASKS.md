# TASKS.md — gr-atsc3 status

> Current status only. History, decisions behind finished work and the
> full plan archive: `HISTORY.md`. Spec: `README.md`.

## Decision

- RTL ports the `ATSC3_FIXED_POINT=ON` golden model bit-exactly
  (IEEE 1364-2001, no vendor primitives); IQ in, ALP demux out.
- Per-block "done": interface contract (holds, latency, reset); unit
  cocotb bench on Verilator and Icarus vs. a golden CLI linking
  `atsc3_lib`; committed mutants; formal with a ghost-model integrity
  property (or a recorded reason); lint; synthesis; integration scenario.
- Formal: flatten+`expose` (not `bind`), `smtbmc z3`; ABC PDR via
  `prove_pdr.sh` for heavy datapaths; mutants via `hdl/mutants/`.
- Datapaths are sequential, correctness first; throughput is plan 9.17.

## Reason

A bit-exact reference turns every RTL mismatch into a defect, and the
two-simulator + mutant + ghost-model bar is what caught this branch's
legality errors, races and weak tests (see HISTORY.md, 2026-10-01).

## Status

- Branch rebased onto `develop` 2026-10-29; needs one onto 9729ee4 (v1.0.1).
- Spec gaps before 9.10 fixed 2026-11-16/17, one commit per gap (list
  in HISTORY.md; register maps v0.2.0, v0.4.0; docs 7af7544).
  Replay on the 2026-12-13 ch25/ch33 captures: every bootstrap
  detected, decoded, framed; `e2e_offline_test.py` runs the GR block (c6caaa0).
  `LineExcisor` before bootstrap detect/decode (70d2dcf), marks
  lines on an averaged spectrum (5f77e4e); TVRX gain (d7ba6b0) and RSSI
  NaN (3caad98); GR `bootstrap_detect` block fixed (67c175c).
- Receive chain in lib: L1Decoder, SubframeDemodulator, PlpDecoder (CTI,
  intra-Subframe HTI, LDM core), FrameReceiver, StreamReceiver (a71a0da);
  GR `frame_receiver` (d826892), in `atsc3_rx.grc` (13ac389). Replay and
  e2e: L1 CRCs on all 41+40 frames; QPSK 2/15 PLP 16 every FEC Block
  BCH-ok (ch25 23, ch33 14), float+fxp. AlpDemux per A/330:2025-07 5
  (a475805; PDF in docs/refs, untracked); GR alp_demux drains and resyncs
  (b6621f4): ch33's one IPv4 packet passes e2e. Unit 795/797 + ALP.
- RTL done through 9.9 plus `cp_removal.v`; frame_sync/frame_correlator
  RTL deleted (6aedd94, register map v0.3.0). Bootstrap front end
  re-ported 2026-12-23: CAB `bootstrap_detector.v`, `line_excisor.v`, 2K
  inverse `fft_engine.v`, `bootstrap_frontend_tb`; formal per-cone PDR;
  register map v0.5.0. 9.10 done 2026-12-25: `freq_`, `cell_`, `cti_`,
  `time_deinterleaver.v` (CTI, HTI, FEC Block alignment; lib extracted as
  `PlpTimeDeinterleaver`, 3a841be), `deinterleaver_chain_tb` (HISTORY.md).

## Next

1. `ctest -L hw` on a TVRX + UHD 3.15 host (see Open).
2. Then 9.11 LDPC (and the 6.2 bit de-interleaver), 9.12 BCH, 9.13 L1 + config sequencer,
   9.14 ALP, 9.15 AXI4-Lite, 9.16 end-to-end, 9.17 throughput (`hg_xcku5p_testbed.md`).

## Open

- FrameSync: time-aligned frame length only. Resampler: 512x64 Q1.15
  branches = 64 KB ROM for an RTL port; revisit when porting.
- Not done in lib: CDL (inter-subframe HTI), MIMO, LDM enhanced layer,
  bonding; nothing fills `Atsc3Config`; FrameReceiver allocates per
  Frame; register map `c_source` cites removed `l1_decoder.h` (approval).
- ch25 PLP0 (LDM core, QPSK 9/15) is below threshold (core SINR ~2.2
  dB); ch33 PLP0/1 (64/256-QAM 11/15) far below: only PLP 16 decodes.
- ch25/ch33 captures (62b348e) are TVRX2 + UHD 4.8 (`core:hw`), not TVRX +
  UHD 3.15: `ctest -L hw` there tests TVRX2 gains, not the fix d7ba6b0.
- ALP: no ROHC (A/330 6) or LMT/RDT parsing (7). route_parser takes the
  SLT from ALP signaling; A/331 sends it in LLS over UDP 224.0.23.60:4937.
  `atsc3_rx.grc` never run live; StreamReceiver has no unit test.
- `main`/`develop` do not configure here (Boost 1.90: no `boost_system`).
- The equalizer needs the Q30 registers (`cfg_min_mag_sq_q30`,
  `cfg_noise_q30`) software derives; the register map still lists
  NOISE_VARIANCE / MIN_CHANNEL_MAGNITUDE as Q1.15 (changing it needs
  approval; decide at the control-plane block, 9.15).
- No production block selects the active window from the FFT bins or
  buffers them for the estimate (bench uses a behavioural buffer), nor
  extracts PLP cells between the de-interleavers (bench gate): 9.16.
- De-interleaver RAM at full depth (CTI 1024 rows x 64 bits 33.5 Mbit, HTI
  8.4 Mbit) is beyond N210 block RAM: target decision. Register map
  de-interleaver entries predate the RTL (ROMs, DEPTH): approval needed,
  as for whether map versions need a `release/` branch (asked, open).
- linear_interp formal: ~21 min (yices), 4000 s limit, shrunk proof (6
  carriers, 4-bit divider, always-ready); 3+ pilot lists, stalls, flags
  sim-only. Only pilot_extractor re-timed with yices.
- Throughput (9.17): bootstrap_detector ~150 and line_excisor ~60-150
  cycles/sample; freq_correction 18 cycles/sample, FFT ~192.5k
  cycles per 8K symbol vs a ~16 cycles/sample budget at 100 MHz;
  `ofdm_frontend_tb` `realtime_budget_8k` is an expected failure.
- CI runs no HDL: `ci.yml` is ubuntu-22.04 (older Verilator/Yosys) and
  SymbiYosys 0.68 is a source install here. Needs an ubuntu-24.04 job
  (or the CI container) pinned to `hdl/docs/toolchain.md` versions.
- No `reuse lint` run yet (not installed); N210 offline here, hw tests skip.
- Register map `angle_tbd`: adopt CORDIC's Q1.15 turns-over-pi format.
  Plan 0-8: branch protection (manual); LDPC min-sum vectorization partial;
  real-capture playback never run. ML multipath milestone not started.
- Dependency licenses (copyleft *): GNU Radio* GPL-3.0, UHD* GPL-3.0,
  FFTW3* GPL-2.0+ (optional), FFmpeg* LGPL-2.1+, GStreamer* LGPL-2.1+,
  Boost BSL-1.0, GoogleTest/pybind11 BSD-3-Clause, ONNX Runtime MIT;
  dev tools: pypdf BSD-3-Clause (NUC generator), cocotb BSD-3-Clause,
  pytest MIT, Verilator LGPL-3.0/Artistic-2.0, Icarus GPL-2.0*, Yosys/SBY
  ISC, z3 MIT, cvc5 BSD-3-Clause. All compatible with MPL-2.0 as used.
