# Synthesis size baseline (Yosys 0.52)

Generic-gate synthesis from `hdl/synth/synth.sh` (no vendor library),
measured 2026-10-29 on Yosys 0.52 (Ubuntu 26.04), all nineteen tops
passing. Cells are the `Number of cells` of the gate-level netlist;
memories are the inferred `$mem_v2` arrays, counted before technology
mapping (they are not in the cell count). Re-measure after a toolchain or
RTL change and update this table; a large jump is a regression to explain.

| Top | Cells | Memories | Memory bits |
|---|---:|---:|---:|
| axi4s_skid_buffer | 214 | 0 | 0 |
| udiv_seq | 1,183 | 0 | 0 |
| cp_removal | 608 | 0 | 0 |
| pilot_extractor | 1,525 | 3 | 46,848 |
| cordic | 4,245 | 1 | 196 |
| polyphase_fir | 5,361 | 1 | 8,192 |
| freq_correction | 11,084 | 1 | 196 |
| fft_engine | 16,703 | 3 | 2,621,440 |
| timing_recovery | 17,725 | 2 | 12,288 |
| bootstrap_detector | 32,062 | 3 | 196,804 |
| line_excisor | 46,247 | 12 | 634,880 |
| linear_interp | 4,548 | 0 | 0 |
| h_average | 8,195 | 1 | 1,048,576 |
| complex_divider | 12,411 | 0 | 0 |
| channel_estimator | 25,961 | 1 | 1,048,576 |
| equalizer | 13,907 | 0 | 0 |
| constellation_demapper | 30,382 | 4 | 47,664 |
| freq_deinterleaver | 1,767 | 1 | 2,097,152 |
| cell_deinterleaver | 1,795 | 1 | 2,097,152 |
| cti_deinterleaver | 2,063 | 2 | 33,532,928 |
| time_deinterleaver | 11,612 | 4 | 44,018,688 |

The four channel-estimator rows, the equalizer and the demapper rows were measured on 2026-11-15 with the same
flow. `bootstrap_detector` (re-ported to the A/321 CAB detector), `line_excisor` (new; its
two 2K inverse `fft_engine` instances included) and `fft_engine` (generalised; same default
configuration) were re-measured on 2026-12-23. The four de-interleaver rows (new) were
measured on 2026-12-25 at their defaults: 64-bit cells ({cell, weight}), 1024 CTI rows (the
Table 9.26 maximum, 523,776 cells of delay lines) and a 131,072-cell HTI TI Block buffer.
`time_deinterleaver` includes its `cti_deinterleaver` and `cell_deinterleaver`. Those RAMs are
far beyond on-chip block RAM on the N210's FPGA; where they live is a target decision, not
settled by the generic RTL.

Formal wall-clock: every job except `pilot_extractor` closes inside the
default 900 s limit of `run_formal.sh`; `pilot_extractor` (yices) needs
32-58 minutes (58 on 2026-10-29 with other jobs running), so run it with `FORMAL_TIMEOUT=4000`.
`linear_interp` (yices, BMC depth 40) took 1271 s on 2026-11-15, also over the
default; `constellation_demapper` takes about 1340 s (BMC, run with `FORMAL_TIMEOUT=4000`);
`complex_divider` takes about 40 s and `equalizer` about 10 s (multipliers cut).
`freq_deinterleaver` and `cell_deinterleaver` take under 20 s each (cell RAMs cut);
`cti_deinterleaver` (ABC PDR via `prove_pdr.sh`, 4 rows) about 1 minute.
