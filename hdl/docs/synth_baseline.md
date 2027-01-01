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
| plp_cell_extractor | 722 | 0 | 0 |
| bit_deinterleaver | 9,305 | 3 | 639,408 |
| ldpc_decoder | 4,013 | 7 | 6,268,776 |
| bch_decoder | 18,720 | 1 | 56,160 |

The four channel-estimator rows, the equalizer and the demapper rows were measured on 2026-11-15 with the same
flow. `bootstrap_detector` (re-ported to the A/321 CAB detector), `line_excisor` (new; its
two 2K inverse `fft_engine` instances included) and `fft_engine` (generalised; same default
configuration) were re-measured on 2026-12-23. The four de-interleaver rows (new) were
measured on 2026-12-25 at their defaults: 64-bit cells ({cell, weight}), 1024 CTI rows (the
Table 9.26 maximum, 523,776 cells of delay lines) and a 131,072-cell HTI TI Block buffer.
`time_deinterleaver` includes its `cti_deinterleaver` and `cell_deinterleaver`. Those RAMs are
far beyond on-chip block RAM on the N210's FPGA; where they live is a target decision, not
settled by the generic RTL. The FEC rows (new) were measured on 2026-12-31:
`bit_deinterleaver` holds one 64800 x 8 LLR block and the 15,120-entry group-order ROM;
`ldpc_decoder` holds the APP LLRs (64800 x 16), the check messages (311,040 x 16, the
64800-bit 7/15 code's edges, 5 Mbit) and the Annex A ROMs (about 250 kbit). `bch_decoder`
(new, 2027-01-01) holds one Nouter x 1 codeword buffer (56,160 bits, 64800-bit 13/15); its
cells are mostly the GF(2^14)/GF(2^16) multipliers (two shared, 24 constant ones per field
for the syndromes and the Chien search); it has no log/exp ROMs.

Options for the CTI delay lines (33.5 Mbit), weighed for the XCKU5P test bed in
`hg_xcku5p_testbed.md` (decided 2026-12-31: one CTI/HTI memory, (b), in DDR4, (d), with
on-chip and narrower-cell builds kept as parameters): (a) a synthesis-time row limit below Table 9.26's 1024, with configurations
past it flagged the way HTI's `capacity_exceeded` is (256 rows: 8.4 Mbit); (b) one RAM shared
by CTI and HTI, since a PLP uses one or the other (saves the 8.4 Mbit HTI buffer); (c) a
narrower cell word than 64-bit {cell, weight}, which the lib must quantize identically to
stay bit-exact; (d) external DDR4 (the HG XCKU5P test bed has about 1 GB): about 0.8 Gbit/s
of reads plus writes at 6.25 Mcells/s; each commutator step touches a different row, so the
accesses are random, which DDR4's activate rate covers about tenfold without write-combining
(`hg_xcku5p_testbed.md`); (e) on-chip on the XCKU5P (16.9 Mbit BRAM + 18
Mbit URAM), which fits CTI only with (b) or (c) and little else. None fits the N210.

Formal wall-clock: every job except `pilot_extractor` closes inside the
default 900 s limit of `run_formal.sh`; `pilot_extractor` (yices) needs
32-58 minutes (58 on 2026-10-29 with other jobs running), so run it with `FORMAL_TIMEOUT=4000`.
`linear_interp` (yices, BMC depth 40) took 1271 s on 2026-11-15, also over the
default; `constellation_demapper` takes about 1340 s (BMC, run with `FORMAL_TIMEOUT=4000`);
`complex_divider` takes about 40 s and `equalizer` about 10 s (multipliers cut).
`freq_deinterleaver` and `cell_deinterleaver` take under 20 s each (cell RAMs cut);
`cti_deinterleaver` (ABC PDR via `prove_pdr.sh`, 4 rows) about 1 minute.
On 2026-12-31: `plp_cell_extractor` about 20 s; `ldpc_decoder` 276 s (ABC bmc3 depth 36,
then the yices cover); the three `bit_deinterleaver` jobs 999 s (45 cones by k-induction or
PDR, then the cover), 337 s and 584 s (2-induction), so run the first with
`FORMAL_TIMEOUT=4000`.
On 2027-01-01: `bch_decoder` 100 s (16 cones by k-induction or PDR, then the yices cover).
