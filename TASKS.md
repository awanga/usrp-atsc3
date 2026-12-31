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
- Formal: flatten+`expose` (not `bind`), `smtbmc` (yices fastest); ABC
  PDR/k-induction per cone via `prove_pdr.sh`; mutants via `hdl/mutants/`.
- Datapaths are sequential, correctness first; throughput is plan 9.17.
- TI memory (2026-12-31): one 2^19-cell CTI/HTI memory in XCKU5P DDR4; on-chip
  and narrower-cell builds stay parameters (`hg_xcku5p_testbed.md`).

## Reason

A bit-exact reference turns every RTL mismatch into a defect, and the
two-simulator + mutant + ghost-model bar is what caught this branch's
legality errors, races and weak tests (see HISTORY.md, 2026-10-01).

## Status

- Branch rebased onto `develop` 2026-10-29; needs one onto 9729ee4 (v1.0.1).
- Spec gaps before 9.10 fixed 2026-11-16/17 (HISTORY.md). ch25/ch33
  replay: every bootstrap detected, decoded, framed (c6caaa0);
  `LineExcisor` before bootstrap (70d2dcf, 5f77e4e); TVRX gain (d7ba6b0),
  RSSI NaN (3caad98), GR `bootstrap_detect` fixed (67c175c).
- lib receive chain (a71a0da; GR d826892, 13ac389): L1 CRCs on all 41+40
  frames; QPSK 2/15 PLP 16 every FEC Block BCH-ok (ch25 23, ch33 14),
  float+fxp. AlpDemux per A/330:2025-07 (a475805, b6621f4; PDF in
  docs/refs, untracked): ch33's IPv4 packet passes e2e. Unit 795/797 + ALP.
- RTL done through 9.11 (per-block record in HISTORY.md): bootstrap
  front end re-ported 2026-12-23 (CAB detector, `line_excisor.v`); 9.10
  de-interleavers 2026-12-25; 9.11 2026-12-31: `bit_deinterleaver.v`,
  `ldpc_decoder.v` (layered min-sum, Annex A ROMs), `plp_cell_extractor.v`
  (in `deinterleaver_chain_tb`), `fec_chain_tb`. Register map v0.7.0
  (approved; map versions need no `release/` branch).

## Next

1. Shared TI memory port (CTI + HTI on one memory; on-chip and AXI4
   backends, behavioural DDR4 model in sim), as decided above.
2. `ctest -L hw` on a TVRX + UHD 3.15 host (see Open).
3. 9.12 BCH, 9.13 L1 + config sequencer, 9.14 ALP, 9.15 AXI4-Lite,
   9.16 end-to-end, 9.17 throughput (`hg_xcku5p_testbed.md`).

## Open

- FrameSync: time-aligned frame length only. Resampler: 512x64 Q1.15
  branches = 64 KB ROM for an RTL port; revisit when porting.
- Not done in lib: CDL (inter-subframe HTI), MIMO, LDM enhanced layer,
  bonding; nothing fills `Atsc3Config`; FrameReceiver allocates per
  Frame; register map `l1_status` cites removed `l1_decoder.h` (DVB-T2
  L1Pre/L1Post stand-in): redo at 9.13 (approval).
- Demapper int8 LLRs are near unit scale: all zero in the fxp build at cell
  SNR <= -3 dB (float: mostly zero), so QPSK 2/15 fails below about -2 dB
  fxp / -3 dB float, short of its ~-6 dB range (sets `fec_chain_tb` SNRs).
  Fix: demapper LLR scaling (lib change, approval). L1FecDecoder's LDPC
  is still float in the fxp build (PlpDecoder's is fxp since 2026-12-31).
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
  buffers them for the estimate (bench uses a behavioural buffer): 9.16.
  plp_cell_extractor takes one non-dispersed PLP (no subslicing, no LDM).
- ldpc_decoder formal is bounded (bmc3 depth 36, one whole decode at
  Ninner 4); 64800-bit codes Verilator-only (Icarus with HDL_FULL=1).
- Throughput (9.17): bootstrap_detector ~150 and line_excisor ~60-150
  cycles/sample; freq_correction 18 cycles/sample, FFT ~192.5k
  cycles per 8K symbol vs a ~16 cycles/sample budget at 100 MHz;
  `ofdm_frontend_tb` `realtime_budget_8k` is an expected failure.
  LDPC ~200k cycles per iteration (16200-bit), bit de-interleaver 4/bit.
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
  ISC, z3 MIT, yices GPL-3.0*, cvc5 BSD-3-Clause. All compatible with
  MPL-2.0 as used (tools, not linked).
