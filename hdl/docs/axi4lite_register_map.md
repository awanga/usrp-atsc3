# OpenATSC3 HDL AXI4-Lite Register Map

> Generated from `config/hdl_register_map.json` (v0.8.0) by `hdl/docs/generate_register_map.py`. Edit the JSON, not this file, and re-run the script.

Source of truth for the RTL control plane's default-reset values and host/L1-sequencer write ownership. Generated doc: hdl/docs/axi4lite_register_map.md via hdl/docs/generate_register_map.py. See the HDL port plan for background.

## Conventions

**Address layout:** One 0x1000-aligned region per block, in RTL signal-chain order (bootstrap detector through ALP demux) up to v0.6.0; regions for blocks added later are appended after the last (plp_cell_extractor 0x13000, bit_deinterleaver 0x14000) so no earlier address moves. Register offsets within a region are 4-byte aligned.

**Write ownership (`writable_by`):**

- `host` — Host-writable at any time via AXI4-Lite. Tuning/algorithm-select/test-override parameters not signaled by the ATSC 3.0 transmitter.
- `l1` — Read-only to the host. Written internally by the config sequencer (not yet built) after L1-Pre/L1-Post decode (or computed from those fields). Reset value is the standalone-test default (see l1_status block) so each block is independently testable before the sequencer exists.
- `const` — Not a real runtime register. Documents a compile-time/spec-fixed constant (tied off at synthesis). Included here for completeness only.
- `status` — Read-only to the host. Driven by the block itself (configuration and signalling flags, counters); no reset value is written, the block clears it on its own reset.

**Register formats:**

- `uint32` — Plain unsigned 32-bit integer (counts, sizes, whole-Hz values).
- `int32` — Plain signed 32-bit integer.
- `int8` — Plain signed 8-bit integer.
- `bool` — 1-bit register.
- `enum` — Integer register using the C++ enum's own explicit underlying values (see enum_values).
- `q1_15` — Signed Q1.15 fixed point, scale 32768, range [-1.0, +1.0), truncated toward zero (not rounded) on conversion -- matches lib/types.h float_to_q15()/q15_to_float() exactly (static_cast<int16_t>(x * 32768) truncates). All reset values below were computed with this exact truncation, not round-to-nearest. +1.0 is represented as 32767, never 32768: float_to_q15() saturates to [-32767, 32767]. No register in this map defaults to exactly 1.0. Same truncation/scale convention as the ci16 datapath (hdl/docs/q_format_notes.md).
- `milli_fixed32` — Signed 32-bit integer, value = round(real_value * 1000). Used for dimensionless ratios/rates that can legitimately exceed the q1_15 [-1,1) range or need sub-integer-Hz precision.
- `angle_tbd` — Format intentionally left undefined. It depends on the CORDIC angle convention, which has since been fixed in lib/dsp/cordic.h (Q1.15 turns-over-pi: int16 covering [-pi, +pi)); adopt that format here when the phase tracker is ported, and do not implement RTL against this field before then.

**Pilot pattern source:** Encoding is the A/322 L1D_scattered_pilot_pattern code (0 = SP3_2 ... 15 = SP32_4); the pilot_extractor RTL and golden model follow A/322 section 8.1 and Annex D. config::PilotPattern and the L1 decoder still carry the legacy PP1-PP8 numbering until the L1 decode work moves them to these codes.

## Known default inconsistencies in the golden model

Found while cross-referencing every block's C++ config defaults against each other to build this register map. Not fixed here -- flagged as candidate `lib/` fixes for a future bugfix branch.

### `modulation (demapper vs. PLP)`

lib/ofdm/constellation_demapper.h DemapperConfig::modulation defaults to QAM64. lib/config/atsc3_config.h PlpConfig::modulation (the L1-signaled per-PLP value the demapper is actually supposed to run with) defaults to QPSK.

**Resolution used in this register map:** l1_status.modulation below uses QPSK, matching PlpConfig (the true L1-derived source). DemapperConfig's own QAM64 default only matters when the demapper is unit-tested standalone outside the L1 pipeline; flagged as a candidate lib/ fix, not corrected here.

### `symbol_rate_hz`

lib/sync/timing_recovery.h TimingRecoveryConfig::symbol_rate_hz defaults to a hardcoded 718.75 (comment: '~6.25e6/8704'). The exact value for the paired fft_size=8192/cp_length=512 defaults is 6.25e6/8704 = 718.1985..., about 0.08% off.

**Resolution used in this register map:** Minor; register uses the literal C++ default (718750 milli-Hz) rather than the exact recomputation, since that's what the golden model actually runs with.

## `l1_status` — canonical L1-decode mirror

Base address: `0x0000`

Canonical mirror of L1-Pre/L1-Post/active-PLP decode results (lib/framing/l1_decoder.h L1Pre, L1Post, and the single active entry of config::PlpConfig -- multi-PLP context switching is out of scope, see the HDL port plan). Every other block's l1-owned fields are wired internally from this bank, not independently stored -- there is exactly one copy of each L1-derived value in the register file. Written by the config sequencer (not yet built); reset values below are the standalone-test defaults used before it exists.

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `L1PRE_VERSION` | `0x00` | uint32 | `0` | l1 | *(`lib/framing/l1_decoder.h:L1Pre::version`)* |
| `FFT_SIZE` | `0x04` | enum | `FFT_8K` | l1 | *(`lib/framing/l1_decoder.h:L1Pre::fft_size (config::FftSize)`)* |
| `GUARD_INTERVAL` | `0x08` | enum | `GI5_1024` | l1 | A/322 Table 9.13 code (L1B_first_sub_guard_interval / L1D_guard_interval); length in samples per Table 8.9, independent of FFT size. *(`lib/config/atsc3_config.h:Atsc3Config::guard_interval (config::GuardInterval)`)* |
| `PILOT_PATTERN` | `0x0C` | enum | `SP6_4` | l1 | *(`lib/framing/l1_decoder.h:L1Pre::pilot_pattern (config::PilotPattern)`)* |
| `L1_POST_SIZE_CELLS` | `0x10` | uint32 | `0` | l1 | *(`lib/framing/l1_decoder.h:L1Pre::l1_post_size_cells`)* |
| `L1_POST_MODULATION` | `0x14` | enum | `QPSK` | l1 | *(`lib/framing/l1_decoder.h:L1Pre::l1_post_modulation (config::Modulation)`)* |
| `L1_POST_CODE_RATE` | `0x18` | enum | `RATE_5_15` | l1 | *(`lib/framing/l1_decoder.h:L1Pre::l1_post_code_rate (config::CodeRate)`)* |
| `L1_POST_SCRAMBLED` | `0x1C` | bool | `0` | l1 | *(`lib/framing/l1_decoder.h:L1Pre::l1_post_scrambled`)* |
| `L1_POST_FEC_TYPE` | `0x20` | enum | `BCH_16K_LDPC` | l1 | C++ field is a raw uint8_t, not an enum class -- the two named values here come from its doc comment ('0 = BCH + 16K LDPC, 1 = BCH + 64K LDPC'), not a C++ enum definition. *(`lib/framing/l1_decoder.h:L1Pre::l1_post_fec_type`)* |
| `NUM_SUBFRAMES` | `0x24` | uint32 | `1` | l1 | *(`lib/framing/l1_decoder.h:L1Pre::num_subframes`)* |
| `PREAMBLE_REDUCED_CARRIERS` | `0x28` | bool | `0` | l1 | *(`lib/framing/l1_decoder.h:L1Pre::preamble_reduced_carriers`)* |
| `L1PRE_CRC_VALID` | `0x2C` | bool | `0` | l1 | *(`lib/framing/l1_decoder.h:L1Pre::crc_valid`)* |
| `NUM_PLPS` | `0x30` | uint32 | `0` | l1 | *(`lib/framing/l1_decoder.h:L1PostConfigurable::num_plps`)* |
| `L1POST_TIME_INFO_PRESENT` | `0x34` | bool | `0` | l1 | *(`lib/framing/l1_decoder.h:L1PostConfigurable::time_info_present`)* |
| `FRAME_INDEX` | `0x38` | uint32 | `0` | l1 | *(`lib/framing/l1_decoder.h:L1Post::frame_index`)* |
| `L1_CHANGE_COUNTER` | `0x3C` | uint32 | `0` | l1 | *(`lib/framing/l1_decoder.h:L1Post::l1_change_counter`)* |
| `L1POST_CRC_VALID` | `0x40` | bool | `0` | l1 | *(`lib/framing/l1_decoder.h:L1Post::crc_valid`)* |
| `PLP_ID` | `0x44` | uint32 | `0` | l1 | *(`lib/config/atsc3_config.h:PlpConfig::plp_id (active PLP only; multi-PLP out of scope)`)* |
| `PLP_TYPE` | `0x48` | enum | `NON_DISPERSED` | l1 | *(`lib/config/atsc3_config.h:PlpConfig::plp_type`)* |
| `MODULATION` | `0x4C` | enum | `QPSK` | l1 | *(`lib/config/atsc3_config.h:PlpConfig::modulation; see known_default_inconsistencies`)* |
| `CODE_RATE` | `0x50` | enum | `RATE_7_15` | l1 | *(`lib/config/atsc3_config.h:PlpConfig::code_rate`)* |
| `CODEWORD_LENGTH_SHORT` | `0x54` | bool | `0` | l1 | *(`lib/config/atsc3_config.h:PlpConfig::codeword_length (LONG=64800/false, SHORT=16200/true)`)* |
| `TI_MODE` | `0x58` | enum | `CTI` | l1 | *(`lib/config/atsc3_config.h:PlpConfig::ti_mode`)* |
| `TI_DEPTH` | `0x5C` | uint32 | `0` | l1 | time_deinterleaver.CTI_ROWS is derived from it (Table 9.26) *(`lib/config/atsc3_config.h:PlpConfig::ti_depth (0-15)`)* |
| `TI_NUM_BLOCKS` | `0x60` | uint32 | `0` | l1 | *(`lib/config/atsc3_config.h:PlpConfig::ti_num_blocks`)* |
| `TI_EXTENDED` | `0x64` | bool | `0` | l1 | *(`lib/config/atsc3_config.h:PlpConfig::ti_extended`)* |
| `NUM_FEC_BLOCKS` | `0x68` | uint32 | `0` | l1 | *(`lib/config/atsc3_config.h:PlpConfig::num_fec_blocks`)* |
| `FEC_BLOCK_START` | `0x6C` | uint32 | `0` | l1 | *(`lib/config/atsc3_config.h:PlpConfig::fec_block_start`)* |
| `NUM_ACTIVE_CARRIERS` | `0x70` | uint32 | `6913` | l1 | *(`computed from FFT_SIZE (8K->6913, 16K->13825, 32K->27649), per lib/ofdm/pilot_extractor.cc / freq_deinterleaver.cc auto-compute logic`)* |
| `SCATTERED_PILOT_BOOST` | `0x74` | uint32 | `0` | l1 | L1D_scattered_pilot_boost / L1B_first_sub_scattered_pilot_boost, 0..4 (A/322 Table 9.16); 5..7 reserved. *(`lib/ofdm/pilot_extractor.h:PilotExtractorConfig::scattered_pilot_boost`)* |

**Excluded fields** (present in the C++ config struct, deliberately not a register):

- `PlpConfig::plp_layer, PlpConfig::ldm_injection_level` — Layered Division Multiplexing (LDM) fields. The HDL port plan does not discuss LDM anywhere -- it's not listed as in-scope (no LDM combining/splitting stage appears in the 13-block signal chain) or explicitly out-of-scope. Left out of this register map as an open scope question for whoever picks up LDM, rather than silently including registers for a capability no RTL block implements.
- `PlpConfig::valid` — C++ object-model validity flag (whether this PlpConfig was ever populated). Not a hardware concept -- the l1_status bank's own CRC_VALID registers are the RTL-meaningful equivalent.

## Per-block registers

### `bootstrap_detector`

Base address: `0x1000`

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `THRESHOLD` | `0x00` | q1_15 | `655` (0.02) | host | Read live by the RTL. The bootstrap rate is fixed at 6.144 MS/s by A/321 Section 5.1, so there is no sample-rate register; the CAB metric has no averaging window. *(`lib/sync/bootstrap_detector.h:BootstrapConfig::threshold`)* |

### `timing_recovery`

Base address: `0x2000`

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `SAMPLE_RATE_HZ` | `0x00` | uint32 | `6250000` | host | *(`lib/sync/timing_recovery.h:TimingRecoveryConfig::sample_rate_hz`)* |
| `SYMBOL_RATE_MILLIHZ` | `0x04` | milli_fixed32 | `718750` (718.75) | host | *(`lib/sync/timing_recovery.h:TimingRecoveryConfig::symbol_rate_hz; see known_default_inconsistencies`)* |
| `LOOP_BANDWIDTH_HZ` | `0x08` | uint32 | `1` | host | *(`lib/sync/timing_recovery.h:TimingRecoveryConfig::loop_bandwidth_hz`)* |
| `LOOP_DAMPING_MILLI` | `0x0C` | milli_fixed32 | `1000` (1.0) | host | *(`lib/sync/timing_recovery.h:TimingRecoveryConfig::loop_damping`)* |
| `POLYPHASE_NUM_PHASES` | `0x10` | uint32 | `16` | const | Fixes the polyphase bank RTL structure (16 banks) -- not runtime-reconfigurable, tied off at synthesis. *(`lib/sync/timing_recovery.h:PolyphaseConfig::num_phases`)* |
| `POLYPHASE_TAPS_PER_PHASE` | `0x14` | uint32 | `32` | const | Fixes the FIR tap-ROM depth -- synthesis-time constant. *(`lib/sync/timing_recovery.h:PolyphaseConfig::taps_per_phase`)* |
| `SAMPLES_PER_SYMBOL` | `0x18` | uint32 | `2` | host | *(`lib/sync/timing_recovery.h:PolyphaseConfig::samples_per_symbol`)* |
| `INITIAL_OFFSET` | `0x1C` | q1_15 | `0` (0.0) | host | *(`lib/sync/timing_recovery.h:TimingRecoveryConfig::initial_offset`)* |

### `cp_removal`

Base address: `0x3000`

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `FFT_SIZE` | `0x00` | enum | `FFT_8K` | l1 | Wired from l1_status.FFT_SIZE, not independently stored. *(`lib/ofdm/cp_removal.h:CpRemovalConfig::fft_size`)* |
| `GUARD_INTERVAL` | `0x04` | enum | `GI5_1024` | l1 | Wired from l1_status.GUARD_INTERVAL, not independently stored. Reserved codes and patterns Table 8.9 does not allow with the FFT size fall back to GI5_1024 and raise cfg_guard_interval_invalid. *(`lib/ofdm/cp_removal.h:CpRemovalConfig::guard_interval (config::GuardInterval)`)* |

### `fft_engine`

Base address: `0x4000`

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `FFT_SIZE` | `0x00` | enum | `k8K` | l1 | Wired from l1_status.FFT_SIZE for data symbols; bootstrap correlation always uses k4K regardless and is not register-controlled. *(`lib/ofdm/fft_engine.h:FftConfig::size`)* |
| `DIRECTION` | `0x04` | enum | `kForward` | const | Receiver is forward-FFT-only in RTL scope; inverse direction is a C++-only capability not ported (no transmit path in this receiver). *(`lib/ofdm/fft_engine.h:FftConfig::direction`)* |

**Excluded fields** (present in the C++ config struct, deliberately not a register):

- `wisdom_path` — FFTW-specific plan-caching path; C++-only, no RTL equivalent (RTL's memory-based radix-2 DIT has no planning phase).
- `use_patient_plan` — Same as wisdom_path -- FFTW planning knob, not applicable to RTL.
- `normalize_inverse` — Only meaningful for inverse FFT, which is out of RTL scope (see DIRECTION above).

### `pilot_extractor`

Base address: `0x5000`

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `FFT_SIZE` | `0x00` | enum | `FFT_8K` | l1 | Wired from l1_status.FFT_SIZE. *(`lib/ofdm/pilot_extractor.h:PilotExtractorConfig::fft_size`)* |
| `PILOT_PATTERN` | `0x04` | enum | `SP6_4` | l1 | Wired from l1_status.PILOT_PATTERN. *(`lib/ofdm/pilot_extractor.h:PilotExtractorConfig::pattern`)* |
| `NUM_ACTIVE_CARRIERS` | `0x08` | uint32 | `6913` | l1 | Wired from l1_status.NUM_ACTIVE_CARRIERS. *(`lib/ofdm/pilot_extractor.h:PilotExtractorConfig::num_active_carriers`)* |
| `SCATTERED_PILOT_BOOST` | `0x0C` | uint32 | `0` | l1 | Wired from l1_status.SCATTERED_PILOT_BOOST, not independently stored. Selects 1/A_SP (Table 9.16) for the pilot references; 5..7 fall back to 0 and raise cfg_boost_invalid. *(`lib/ofdm/pilot_extractor.h:PilotExtractorConfig::scattered_pilot_boost`)* |

**Open item:** Pilot dedup precedence (SCATTERED > CONTINUAL > EDGE) needs an explicit rule fixed in lib/ before this block's RTL is bit-exact (an item from the plan's pass-2 review); not resolved by this register-map deliverable.

### `freq_correction`

Base address: `0x6000`

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `SAMPLE_RATE_HZ` | `0x00` | uint32 | `6250000` | host | *(`lib/sync/freq_correction.h:FreqCorrectionConfig::sample_rate_hz`)* |
| `INITIAL_CFO_HZ` | `0x04` | int32 | `0` | host | Seeded from bootstrap_detector's CFO estimate at acquisition; host-writable for standalone test. *(`lib/sync/freq_correction.h:FreqCorrectionConfig::initial_cfo_hz`)* |
| `ENABLE_FINE_TRACKING` | `0x08` | bool | `1` | host | *(`lib/sync/freq_correction.h:FreqCorrectionConfig::enable_fine_tracking`)* |
| `FINE_LOOP_BANDWIDTH_HZ` | `0x0C` | uint32 | `10` | host | *(`lib/sync/freq_correction.h:FreqCorrectionConfig::fine_loop_bandwidth_hz`)* |
| `PHASE_TRACKER_FFT_SIZE` | `0x10` | enum | `FFT_8K` | l1 | Wired from l1_status.FFT_SIZE. *(`lib/sync/freq_correction.h:PilotPhaseTrackerConfig::fft_size`)* |
| `PHASE_TRACKER_AVERAGING_WINDOW` | `0x14` | uint32 | `4` | host | *(`lib/sync/freq_correction.h:PilotPhaseTrackerConfig::averaging_window`)* |
| `PHASE_TRACKER_UNWRAP_THRESHOLD` | `0x18` | angle_tbd | *(TBD)* | host | Default is exactly M_PI, which is why this can't use q1_15 (out of [-1,1) range) -- needs the CORDIC angle convention to be finalized before this register's format/reset can be finalized. *(`lib/sync/freq_correction.h:PilotPhaseTrackerConfig::unwrap_threshold`)* |

### `line_excisor`

Base address: `0x7000`

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `THRESHOLD_Q4` | `0x00` | uint32 | `256` | host | threshold x 16 (the C++'s llround(threshold * 16)), low 16 bits used; latched at reset. Must exceed 16 (threshold > 1): a value <= 16 raises cfg_threshold_invalid and 256 is used. Sits ahead of bootstrap_detector in the chain but takes the free 0x7000 region so the other blocks keep their addresses. *(`lib/sync/line_excisor.h:LineExcisorConfig::threshold`)* |

### `channel_estimator`

Base address: `0x8000`

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `FFT_SIZE` | `0x00` | enum | `FFT_8K` | l1 | Wired from l1_status.FFT_SIZE. *(`lib/channel/channel_estimator.h:ChannelEstimatorConfig::fft_size`)* |
| `NUM_ACTIVE_CARRIERS` | `0x04` | uint32 | `6913` | l1 | Wired from l1_status.NUM_ACTIVE_CARRIERS. *(`lib/channel/channel_estimator.h:ChannelEstimatorConfig::num_active_carriers`)* |
| `BACKEND` | `0x08` | enum | `LS_ONLY` | host | ML_ONNX is a post-MVP stub, out of RTL scope -- writing this value is host-legal but has no RTL implementation to select. *(`lib/channel/channel_estimator.h:ChannelEstimatorConfig::backend`)* |
| `INTERPOLATION` | `0x0C` | enum | `LINEAR` | host | *(`lib/channel/channel_estimator.h:ChannelEstimatorConfig::interpolation`)* |
| `NOISE_VARIANCE` | `0x10` | q1_15 | `0` (0.0) | host | *(`lib/channel/channel_estimator.h:ChannelEstimatorConfig::noise_variance`)* |
| `ENABLE_AVERAGING` | `0x14` | bool | `0` | host | *(`lib/channel/channel_estimator.h:ChannelEstimatorConfig::enable_averaging`)* |
| `AVERAGING_ALPHA` | `0x18` | q1_15 | `3276` (0.1) | host | *(`lib/channel/channel_estimator.h:ChannelEstimatorConfig::averaging_alpha`)* |

### `wiener_interpolator`

Base address: `0x9000`

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `FFT_SIZE` | `0x00` | enum | `FFT_8K` | l1 | *(`lib/channel/wiener_interpolator.h:WienerInterpolatorConfig::fft_size`)* |
| `NUM_ACTIVE_CARRIERS` | `0x04` | uint32 | `6913` | l1 | *(`lib/channel/wiener_interpolator.h:WienerInterpolatorConfig::num_active_carriers`)* |
| `FREQ_TAPS` | `0x08` | uint32 | `8` | const | Sizes the FIR tap-ROM -- synthesis-time constant. *(`lib/channel/wiener_interpolator.h:WienerInterpolatorConfig::freq_taps`)* |
| `TIME_TAPS` | `0x0C` | uint32 | `4` | const | Synthesis-time constant, same reasoning as FREQ_TAPS. *(`lib/channel/wiener_interpolator.h:WienerInterpolatorConfig::time_taps`)* |
| `PROFILE` | `0x10` | enum | `PEDESTRIAN` | host | Selects which precomputed Wiener filter coefficient ROM to use. *(`lib/channel/wiener_interpolator.h:WienerInterpolatorConfig::profile`)* |
| `NOISE_VARIANCE` | `0x14` | q1_15 | `327` (0.01) | host | *(`lib/channel/wiener_interpolator.h:WienerInterpolatorConfig::noise_variance`)* |
| `PILOT_SPACING_FREQ` | `0x18` | uint32 | `6` | l1 | Dx; wired from l1_status.PILOT_PATTERN's {Dx,Dy} (SP6_4 default matches Dx=6). *(`lib/channel/wiener_interpolator.h:WienerInterpolatorConfig::pilot_spacing_freq`)* |
| `PILOT_SPACING_TIME` | `0x1C` | uint32 | `4` | l1 | Dy; wired from l1_status.PILOT_PATTERN (SP6_4 default matches Dy=4). *(`lib/channel/wiener_interpolator.h:WienerInterpolatorConfig::pilot_spacing_time`)* |

### `equalizer`

Base address: `0xA000`

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `FFT_SIZE` | `0x00` | enum | `FFT_8K` | l1 | *(`lib/channel/equalizer.h:EqualizerConfig::fft_size`)* |
| `NUM_ACTIVE_CARRIERS` | `0x04` | uint32 | `6913` | l1 | *(`lib/channel/equalizer.h:EqualizerConfig::num_active_carriers`)* |
| `MODE` | `0x08` | enum | `ZERO_FORCING` | host | ZF and MMSE need separate eq_complex_divider.v paths per the HDL port plan's equalizer section -- do not reuse the channel estimator's divider. *(`lib/channel/equalizer.h:EqualizerConfig::mode`)* |
| `NOISE_VARIANCE` | `0x0C` | q1_15 | `327` (0.01) | host | *(`lib/channel/equalizer.h:EqualizerConfig::noise_variance`)* |
| `ENABLE_PHASE_TRACKING` | `0x10` | bool | `1` | host | Default true -- the phase-tracking clamp-after-overflow bug fixed on bugfix/hdl-golden-model-fixes is live at this default, not an edge case. *(`lib/channel/equalizer.h:EqualizerConfig::enable_phase_tracking`)* |
| `PHASE_TRACKING_ALPHA` | `0x14` | q1_15 | `9830` (0.3) | host | *(`lib/channel/equalizer.h:EqualizerConfig::phase_tracking_alpha`)* |
| `MIN_CHANNEL_MAGNITUDE` | `0x18` | q1_15 | `327` (0.01) | host | This config value alone does not set the RTL deep-fade floor -- equalize_mmse always applies its own structural kMinMagnitudeSqDefault (fixed at 1<<15 post-bugfix) regardless of this register; see the HDL port plan's equalizer formal target ('the fallback divisor path is never taken'). *(`lib/channel/equalizer.h:EqualizerConfig::min_channel_magnitude`)* |

### `constellation_demapper`

Base address: `0xB000`

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `MODULATION` | `0x00` | enum | `QPSK` | l1 | Wired from l1_status.MODULATION (QPSK) -- not DemapperConfig's own standalone-unit-test default of QAM64. *(`lib/ofdm/constellation_demapper.h:DemapperConfig::modulation; see known_default_inconsistencies`)* |
| `CODE_RATE` | `0x04` | enum | `RATE_7_15` | l1 | Wired from l1_status.CODE_RATE. Needed for NUC table selection (see hdl/docs/placeholder_status.md re: nuc_tables.h license check). *(`lib/ofdm/constellation_demapper.h:DemapperConfig::code_rate`)* |
| `NOISE_VARIANCE` | `0x08` | q1_15 | `3276` (0.1) | host | *(`lib/ofdm/constellation_demapper.h:DemapperConfig::noise_variance`)* |
| `USE_MAX_LOG` | `0x0C` | bool | `1` | const | Per the HDL port plan, the generalized boundary-slicer (compute_1d_llr) becomes the one fixed-point path for every mode -- the exact-LLR (non-max-log) alternative is not planned for RTL, so this is effectively tied to true rather than a real runtime choice. *(`lib/ofdm/constellation_demapper.h:DemapperConfig::use_max_log`)* |
| `LLR_CLIP` | `0x10` | int8 | `127` | host | *(`lib/ofdm/constellation_demapper.h:DemapperConfig::llr_clip`)* |

### `cell_deinterleaver`

Base address: `0xC000`

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `NUM_CELLS` | `0x00` | uint32 | `0` | l1 | Standalone cell_deinterleaver only: in the receive chain the Cell de-interleaver is instanced inside time_deinterleaver (HTI) and takes Ncells from time_deinterleaver.BLOCK_CELLS. Ncells (Table 6.14), latched at reset; 1025..32768 (Nd 11..15) covers every FEC Block size, anything else sets NUM_CELLS_INVALID and cells pass straight through. *(`lib/ofdm/cell_deinterleaver.h:CellDeinterleaverConfig::num_cells`)* |
| `NUM_CELLS_INVALID` | `0x04` | bool | `0` | status | NUM_CELLS outside 1025..32768 when last reset (the C++ refuses the configuration). *(`hdl/rtl/ofdm/cell_deinterleaver.v:cfg_num_cells_invalid`)* |

### `time_deinterleaver`

Base address: `0xD000`

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `MODE` | `0x00` | enum | `CTI` | l1 | Wired from l1_status.TI_MODE; latched at reset. HTI is the intra-Subframe HTI (no CDL, no inter-Subframe interleaving). Value 3 sets CFG_INVALID. *(`lib/framing/plp_time_deinterleaver.h:PlpTimeDeinterleaverConfig::cti, ::hti`)* |
| `BLOCK_CELLS` | `0x04` | uint32 | `0` | l1 | Ncells, cells per FEC Block (Table 6.14), derived from MODULATION and CODEWORD_LENGTH_SHORT; latched at reset. 0 or above 32768 sets CFG_INVALID. Also the Cell de-interleaver's Ncells. *(`lib/framing/plp_time_deinterleaver.h:PlpTimeDeinterleaverConfig::block_cells`)* |
| `CTI_ROWS` | `0x08` | uint32 | `0` | l1 | Nrows of the CTI (Table 9.26 from L1D_plp_CTI_depth, as ofdm::cti_num_rows()); latched at reset. Read in CTI mode only: outside 2..1024 sets CFG_INVALID. The delay-line RAM is sized for 1024 rows at synthesis (33.5 Mbit at 64-bit cells, see hdl/docs/synth_baseline.md). *(`lib/framing/plp_time_deinterleaver.h:PlpTimeDeinterleaverConfig::cti_rows`)* |
| `CFG_INVALID` | `0x0C` | bool | `0` | status | The latched configuration is one the C++ refuses; every cell is then accepted and discarded. *(`hdl/rtl/ofdm/time_deinterleaver.v:cfg_invalid`)* |
| `SIGNALLING_INVALID` | `0x10` | bool | `0` | status | Sticky. A Subframe's L1-Detail values were ones a transmitter cannot send (CTI C < 0, an HTI TI Block of no or too many FEC Blocks, the Cell de-interleaver with a size it cannot take); that Subframe was skipped. *(`hdl/rtl/ofdm/time_deinterleaver.v:signalling_invalid`)* |
| `CAPACITY_EXCEEDED` | `0x14` | bool | `0` | status | Sticky. An HTI TI Block does not fit the synthesized TI Block RAM (MAX_TI_CELLS); the Subframe was skipped. An RTL limit, not one of the C++. *(`hdl/rtl/ofdm/time_deinterleaver.v:capacity_exceeded`)* |
| `RESYNCS` | `0x18` | uint32 | `0` | status | 16-bit count of CTI restarts after the first: a Subframe's L1D_plp_CTI_start_row disagreed with the commutator (a missed Subframe). *(`hdl/rtl/ofdm/time_deinterleaver.v:resyncs`)* |

### `freq_deinterleaver`

Base address: `0xE000`

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `FFT_SIZE` | `0x00` | enum | `FFT_8K` | l1 | Mmax of Table 7.11 as the literal size (the sequencer converts l1_status.FFT_SIZE, as for fft_engine); latched at reset. Any other value uses 8K and sets FFT_SIZE_INVALID. The addresses are generated by the Section 7.3 LFSRs, not read from ROMs. The symbol's data-cell count and index l arrive with each symbol on TUSER, not as registers. *(`lib/ofdm/freq_deinterleaver.h:FreqDeinterleaverConfig::fft_size`)* |
| `FFT_SIZE_INVALID` | `0x04` | bool | `0` | status | *(`hdl/rtl/ofdm/freq_deinterleaver.v:cfg_fft_size_invalid`)* |
| `SYMBOL_INVALID` | `0x08` | bool | `0` | status | Sticky. A symbol arrived with 0 data cells or more than the FFT size; it was dropped through its TLAST. *(`hdl/rtl/ofdm/freq_deinterleaver.v:symbol_invalid`)* |

### `ldpc_decoder`

Base address: `0xF000`

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `CODE_RATE` | `0x00` | enum | `RATE_7_15` | l1 | Wired from l1_status.CODE_RATE. Latched at reset; 12..15 sets CFG_INVALID. Selects the code's parameters and A/322 Annex A addresses from ldpc_meta.hex / ldpc_classes.hex / ldpc_entries.hex (hdl/sim/golden/ldpc_decoder_gen, checked against the lib's H for every code). *(`lib/fec/ldpc_decoder.h:LdpcConfig::code_rate`)* |
| `SHORT_CODEWORD` | `0x04` | bool | `0` | l1 | Wired from l1_status.CODEWORD_LENGTH_SHORT. Latched at reset. *(`lib/fec/ldpc_decoder.h:LdpcConfig::short_codeword`)* |
| `MAX_ITERATIONS` | `0x08` | uint32 | `50` | host | Latched at reset. 1..255 (8 bits in the RTL, cfg_max_iter); 0 sets CFG_INVALID. The decoder stops at the first iteration whose hard decisions satisfy every check. *(`lib/fec/ldpc_decoder.h:LdpcConfig::max_iterations`)* |
| `MIN_SUM_SCALE_Q2` | `0x10` | uint32 | `3` | host | The fixed-point decoder's min-sum scale in quarters, 1..4 (0.25 .. 1.0; reset 3 = 0.75, the C++ default; L1 uses 4). Latched at reset; 0 or 5..7 sets CFG_INVALID. Replaces the v0.6.0 Q1.15 MIN_SUM_SCALE: the C++ fixed-point path only uses lround(4 * scale), clamped to 1..4. *(`lib/fec/ldpc_decoder.cc:min_sum_iteration_fxp (lround(4 * LdpcConfig::min_sum_scale))`)* |
| `CFG_INVALID` | `0x14` | bool | `0` | status | CODE_RATE, MIN_SUM_SCALE_Q2 or MAX_ITERATIONS out of range when last reset; the block then accepts and discards every LLR. *(`hdl/rtl/fec/ldpc_decoder.v:cfg_invalid`)* |
| `BLOCK_LENGTH_ERROR` | `0x18` | bool | `0` | status | Sticky. A codeword (input up to TLAST) of other than Ninner LLRs arrived and was discarded whole. *(`hdl/rtl/fec/ldpc_decoder.v:block_length_error`)* |

**Excluded fields** (present in the C++ config struct, deliberately not a register):

- `use_fixed_point` — C++-only build-mode switch selecting between the float and int16 decoder paths; RTL is inherently the fixed-point path, so this doesn't apply.
- `early_term_threshold` — Not ported: the C++'s float-only early-termination path (off by default, 0 = disabled). Offset 0x0C (EARLY_TERM_THRESHOLD up to v0.6.0) is reserved.
- `num_unsatisfied_checks` — Not ported: the RTL's check pass stops at the first failing row. The per-codeword converged flag and iteration count go out on m_axis_tuser; the C++'s callers use only those.

### `bch_decoder`

Base address: `0x10000`

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `CODE_RATE` | `0x00` | enum | `RATE_7_15` | l1 | Wired from l1_status.CODE_RATE. Latched at reset; 12..15 sets CFG_INVALID. With SHORT_CODEWORD it selects Nouter = Ninner (rate + 2) / 15 and Kpayload = Nouter - 12 m (A/322 Tables 6.1/6.2). *(`lib/fec/bch_decoder.h:get_atsc3_bch_config (rate)`)* |
| `SHORT_CODEWORD` | `0x04` | bool | `0` | l1 | Wired from l1_status.CODEWORD_LENGTH_SHORT. Latched at reset. 1: 16200-bit LDPC code, GF(2^14); 0: 64800-bit, GF(2^16) (Table 6.3). *(`lib/fec/bch_decoder.h:get_atsc3_bch_config (short_frame)`)* |
| `CFG_INVALID` | `0x08` | bool | `0` | status | CODE_RATE out of range when last reset; the block then accepts and discards every bit. *(`hdl/rtl/fec/bch_decoder.v:cfg_invalid`)* |
| `BLOCK_LENGTH_ERROR` | `0x0C` | bool | `0` | status | Sticky. A codeword (input up to TLAST) of other than Nouter bits arrived and was discarded whole. *(`hdl/rtl/fec/bch_decoder.v:block_length_error`)* |

**Excluded fields** (present in the C++ config struct, deliberately not a register):

- `BchConfig::codeword_length, BchConfig::info_length` — Derived in the RTL from CODE_RATE and SHORT_CODEWORD (Tables 6.1/6.2), as get_atsc3_bch_config() derives them; not separately settable. Offsets 0x00/0x04 (CODEWORD_LENGTH/INFO_LENGTH up to v0.7.0) are reused by CODE_RATE/SHORT_CODEWORD.
- `BchConfig::t, BchConfig::m` — Spec-fixed (t = 12; m = 14 or 16 follows SHORT_CODEWORD). T/M (0x08/0x0C up to v0.7.0) were const placeholders; the RTL uses no log/exp ROMs (inversion-free Berlekamp-Massey, constant multipliers).
- `BchResult::success, BchResult::errors_corrected` — Per codeword, not registers: m_axis_tuser = {s_axis_tuser, bch_ok, errors} on every payload bit. The decode is enabled by s_axis_tuser's MSB (the LDPC decoder's converged flag), as PlpDecoder::decode_block() runs BCH only on a converged codeword.

### `l1_decoder`

Base address: `0x11000`

Control registers only -- decoded L1 field values themselves live in the top-level l1_status bank, not duplicated here.

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `MAX_LDPC_ITERATIONS` | `0x00` | uint32 | `25` | host | L1 decode itself is a bare LLR hard-decision slicer today (no real LDPC/BCH), see hdl/docs/placeholder_status.md -- this register is forward-looking for when that's fixed. *(`lib/framing/l1_decoder.h:L1DecoderConfig::max_ldpc_iterations`)* |
| `CHECK_CRC` | `0x04` | bool | `1` | host | Test/debug override. *(`lib/framing/l1_decoder.h:L1DecoderConfig::check_crc`)* |
| `L1_PRE_SHORT_LDPC` | `0x08` | bool | `1` | const | L1-Pre always uses the short (16200) LDPC codeword per spec -- not a runtime choice. *(`lib/framing/l1_decoder.h:L1DecoderConfig::l1_pre_short_ldpc`)* |

### `alp_demux`

Base address: `0x12000`

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `MAX_DATAGRAM_SIZE` | `0x00` | uint32 | `65535` | host | Can only reduce, never exceed, the synthesis-time input_buffer_ depth bound (the ALP-demux rule-5 fix -- see the HDL port plan; the unbounded resize() in the golden model is the actual defect being fixed, not ported). *(`lib/framing/alp_demux.h:AlpDemuxConfig::max_datagram_size`)* |
| `CHECK_CRC` | `0x04` | bool | `1` | host | Test/debug override. *(`lib/framing/alp_demux.h:AlpDemuxConfig::check_crc`)* |

**Excluded fields** (present in the C++ config struct, deliberately not a register):

- `reassembly_timeout_packets` — check_reassembly_timeouts() is unimplemented (no-op) in the golden model -- see hdl/docs/placeholder_status.md. No RTL timeout mechanism is built to match a reference that doesn't exist.
- `MAX_REASSEMBLY_CONTEXTS` — static constexpr = 16, already a compile-time array bound (std::array<ReassemblyContext,16>) in the golden model -- synthesis-time constant, not a register.
- `MAX_ALP_PACKET_SIZE` — static constexpr = 65535 -- synthesis-time constant, not a register.

### `plp_cell_extractor`

Base address: `0x13000`

One non-dispersed PLP's cells per Subframe (A/322 9.3). L1D_plp_start, L1D_plp_size and whether the PLP is in the Subframe are per-Subframe begin-channel fields from the config sequencer, not registers.

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `SUBFRAME_SHORT` | `0x00` | bool | `0` | status | Sticky. A Subframe's begin arrived before the previous Subframe delivered all of the PLP's range (the Subframe had fewer data cells than L1D_plp_start + L1D_plp_size). *(`hdl/rtl/framing/plp_cell_extractor.v:subframe_short`)* |

### `bit_deinterleaver`

Base address: `0x14000`

| Register | Offset | Format | Reset | Writable by | Notes |
|---|---|---|---|---|---|
| `CODE_RATE` | `0x00` | enum | `RATE_7_15` | l1 | Wired from l1_status.CODE_RATE. Latched at reset; 12..15 sets CFG_INVALID. Selects the Table 6.4 group order and the Type A/B code and block interleaver. *(`lib/fec/bit_deinterleaver.h:BitDeinterleaver (code_rate)`)* |
| `MODULATION` | `0x04` | enum | `QPSK` | l1 | Wired from l1_status.MODULATION. Latched at reset; 12..15, or 1024/4096-QAM with SHORT_CODEWORD (A/322 Table 6.4 defines none), sets CFG_INVALID. *(`lib/fec/bit_deinterleaver.h:BitDeinterleaver (modulation)`)* |
| `SHORT_CODEWORD` | `0x08` | bool | `0` | l1 | Wired from l1_status.CODEWORD_LENGTH_SHORT. Latched at reset. *(`lib/fec/bit_deinterleaver.h:BitDeinterleaver (short)`)* |
| `CFG_INVALID` | `0x0C` | bool | `0` | status | An undefined configuration when last reset; the block then accepts and discards every LLR. *(`hdl/rtl/fec/bit_deinterleaver.v:cfg_invalid`)* |
| `BLOCK_LENGTH_ERROR` | `0x10` | bool | `0` | status | Sticky. A FEC Block (input up to TLAST) of other than Ninner LLRs arrived and was discarded whole. *(`hdl/rtl/fec/bit_deinterleaver.v:block_length_error`)* |

## Explicitly out of scope

Config structs found in lib/ that are not part of this register map, per the HDL port plan's 'Explicitly out of scope' section.

- `lib/metrics/*.h` — SNR/MER/BER/RSSI metrics status registers -- out of scope this milestone (log10-based, no CORDIC hyperbolic-mode support planned yet).
- `lib/framing/route_parser.h` — ROUTE/DASH is host software, downstream of the ALP demux RTL output boundary.
- `lib/config/mode_config.h` — Flagged in the HDL port plan as unaudited surface worth a pass before its dependent phases start; not yet reviewed for this register map.

