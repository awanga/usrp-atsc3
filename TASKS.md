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

- Branch `feature/hdl-port-foundations` rebased onto `develop`
  2026-10-29; still needs a rebase onto develop 9729ee4 (v1.0.1 merge).
- Spec gaps before 9.10 (2026-11-16/17, HISTORY.md), committed one per
  gap: BCH, bit/frequency/CTI/HTI/cell de-interleavers, BBP, L1-Basic/
  L1-Detail, A/321 bootstrap, bootstrap-driven FrameSync, Table 8.9/9.13
  guard intervals (lib, Atsc3Config, `cp_removal.v`, register map
  v0.2.0), rational resampler, DC-centred carrier mapping (A/322 8.3),
  pilot boosting +-1/A (lib and RTL, register map v0.4.0), preamble
  layout + demodulator, QPSK labels (Table C.1.1, lib and RTL); docs
  7af7544. Float 827/827 on the old synthetic captures, fxp unit 769/769;
  integration 28/28 float, 26/26 fxp on the 2026-12-13 ch25/ch33 captures
  (replay runs per capture; every annotated bootstrap detected, decoded,
  framed); `e2e_offline_test.py` runs the GR block on both (c6caaa0).
  `LineExcisor` before bootstrap detect/decode (70d2dcf), marks
  lines on an averaged spectrum (5f77e4e); TVRX gain (d7ba6b0) and RSSI
  NaN (3caad98); GR `bootstrap_detect` block fixed (67c175c).
- RTL done through 9.9 plus `cp_removal.v`; frame_sync/frame_correlator
  RTL deleted (6aedd94, register map v0.3.0). Stale against the golden
  model (bench fails visibly): `bootstrap_detector.v`.

## Next

1. Receive-chain wiring: L1-Basic demap/decode (cells from
   PreambleDemodulator, mode = preamble_structure % 5 + 1), L1-Detail,
   data symbols/PLP cells, GR blocks. Captures decode bsr_coefficient 2,
   preamble_structure 10 (ch25) and 27 (ch33).
2. `ctest -L hw` on a TVRX + UHD 3.15 host (see Open).
3. Then re-port bootstrap RTL (with `LineExcisor`), 9.10 de-interleavers,
   9.11 LDPC, 9.12 BCH, 9.13 L1 + config sequencer, 9.14 ALP, 9.15
   AXI4-Lite, 9.16 end-to-end, 9.17 throughput. Test bed: `hdl/docs/hg_xcku5p_testbed.md`.

## Open

- FrameSync: time-aligned frame length only. Resampler: 512x64 Q1.15
  branches = 64 KB ROM for an RTL port; revisit when porting.
- Not done in lib: CDL (inter-subframe HTI); nothing fills
  `Atsc3Config`; cell block r=0, time block CTI-only until the PLP chain;
  register map `c_source` cites removed `l1_decoder.h` (needs approval).
- The ch25/ch33 captures (62b348e) were recorded on a TVRX2 under
  UHD 4.8 (`core:hw`), not the TVRX / UHD 3.15 target: `ctest -L hw`
  there would test TVRX2 gain ranges, not the TVRX fix (d7ba6b0).
- `atsc3_rx.grc`: N210 at 12.5 MS/s, resampled to 6.144 for bootstrap
  (56e1652); later blocks still get 6.144, not the post-bootstrap rate.
  README (approval): "6.25 MS/s minimum" < 6.912; no `atsc3_rx.py` CLI.
  Capture metas keep the old snr_db (~0 dB; 6badf2c fixed the estimator).
- `main`/`develop` do not configure on this host (Boost 1.90 has no
  `boost_system`); verified by direct compiles.
- The equalizer needs the Q30 registers (`cfg_min_mag_sq_q30`,
  `cfg_noise_q30`) software derives; the register map still lists
  NOISE_VARIANCE / MIN_CHANNEL_MAGNITUDE as Q1.15 (changing it needs
  approval; decide at the control-plane block, 9.15).
- No production block selects the active window from the FFT bins or
  buffers them for the estimate (bench uses a behavioural buffer): 9.16.
- linear_interp formal needs ~21 min (yices) and a 4000 s limit; its
  proof is shrunk (6 carriers, 4-bit divider, always-ready handshake);
  3+ pilot lists, stalls and the flags are simulation-only.
- Throughput (9.17): freq_correction 18 cycles/sample, FFT ~192.5k
  cycles per 8K symbol vs a ~16 cycles/sample budget at 100 MHz;
  `ofdm_frontend_tb` `realtime_budget_8k` is an expected failure.
- Formal harnesses other than pilot_extractor not re-timed with yices.
- CI runs no HDL: `ci.yml` is ubuntu-22.04 (older Verilator/Yosys) and
  SymbiYosys 0.68 is a source install here. Needs an ubuntu-24.04 job
  (or the CI container) pinned to `hdl/docs/toolchain.md` versions.
- Before merging this branch: no `reuse lint` run yet (not installed).
- N210 offline here (captures run on another host); hardware tests skip.
- Register map `angle_tbd`: adopt CORDIC's Q1.15 turns-over-pi format
  when the phase tracker is ported.
- Plan 0-8: branch protection (manual); LDPC min-sum vectorization partial;
  real-capture playback never run. ML multipath milestone not started.
- Dependency licenses (copyleft *): GNU Radio* GPL-3.0, UHD* GPL-3.0,
  FFTW3* GPL-2.0+ (optional), FFmpeg* LGPL-2.1+, GStreamer* LGPL-2.1+,
  Boost BSL-1.0, GoogleTest/pybind11 BSD-3-Clause, ONNX Runtime MIT;
  dev tools: pypdf BSD-3-Clause (NUC generator), cocotb BSD-3-Clause,
  pytest MIT, Verilator LGPL-3.0/Artistic-2.0, Icarus GPL-2.0*, Yosys/SBY
  ISC, z3 MIT, cvc5 BSD-3-Clause. All compatible with MPL-2.0 as used.
