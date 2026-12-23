# HDL Toolchain

> Toolchain pinning + setup, verified end-to-end
> against `hdl/rtl/common/axi4s_skid_buffer.v` (lint → formal → cocotb
> simulation, all passing) before any algorithmic RTL was written.

## Versions verified against

| Tool | Version verified | Install |
|---|---|---|
| Verilator | 5.032 (Debian 5.032-1); 5.020 earlier | `apt install verilator` |
| Icarus Verilog | 12.0 | `apt install iverilog` |
| Yosys | 0.52; 0.33 earlier | `apt install yosys` |
| SymbiYosys (`sby`) | 0.68 | `apt install sby` (pulled in with yosys on Debian/Ubuntu) |
| SMT solver | z3 4.8.12, yices 2.6.5 (cvc5 1.1.2 qualified but slower; see formal_conventions.md) | `apt install z3 yices2` |
| cocotb | **1.9.2**, pinned -- see below | `pip install -r hdl/sim/cocotb/requirements.txt` inside the venv |
| Python | 3.14.4 (venv); 3.12.3 earlier | system |

The host moved to Ubuntu 26.04 on 2026-10-18 (Verilator 5.032, Yosys 0.52,
Python 3.14, GCC 15, Boost 1.90). What that changed for the HDL flow:

- Verilator 5.032 prints a "Verilation Report" banner even for a clean
  `--lint-only`, which broke the "no output at all" lint gate;
  `lint.sh` passes `--quiet-stats`.
- Yosys 0.52's `-p` treats the commas in `abc -g AND,NAND,...` as command
  separators; `synth.sh` writes the script to a file and runs `yosys -s`.
- The venv has to be rebuilt per system Python (the old one pointed at a
  removed interpreter): `python3 -m venv --clear hdl/sim/.venv`, then
  `pip install -r hdl/sim/cocotb/requirements.txt black==24.1.1
  flake8==7.0.0`. cocotb 1.9.2 builds and runs against Python 3.14 and
  Verilator 5.032 (the shim problem below is specific to cocotb 2.x).
- Gate sizes were re-baselined on Yosys 0.52 for every top; see
  `synth_baseline.md`. Formal jobs were re-run in the full gate.

No vendor/proprietary tools anywhere in this list.

### Why cocotb is pinned to 1.9.2, not latest (2.x)

cocotb 2.0.1's bundled Verilator VPI shim
(`cocotb/share/lib/verilator/verilator.cpp`) calls
`VerilatedVpi::clearEvalNeeded()` / `doInertialPuts()` / `evalNeeded()`,
which don't exist in Verilator 5.020 (they were added in a later
Verilator release than what's available via apt on this system). Building
against cocotb 2.0.1 fails at the `g++` step with "is not a member of
`VerilatedVpi`" before any simulation runs. cocotb 1.9.2 uses an older VPI
shim compatible with 5.020 and was verified to build and run cleanly.

Also note: cocotb 2.x renamed the Python runner module from
`cocotb.runner` to `cocotb_tools.runner`. Any future re-attempt at
upgrading cocotb needs that import path updated in
`hdl/sim/cocotb/test_runner.py` alongside re-verifying the Verilator VPI
shim against whatever Verilator version is installed at the time.

## Python environment

The system Python (3.12, Debian) is externally-managed (PEP 668) and
refuses `pip install` outside a venv. Toolchain Python dependencies live
in a project-local venv, not system-wide:

```bash
python3 -m venv hdl/sim/.venv
hdl/sim/.venv/bin/pip install -r hdl/sim/cocotb/requirements.txt
```

`hdl/sim/.venv/` is gitignored (see `.gitignore`); every contributor (and
CI) creates their own from `requirements.txt`, which pins exact versions
so the environment is reproducible.

## Running each stage

Every stage writes logs under the gitignored `hdl/build/`, prints
PASS/FAIL per unit with a count, and exits nonzero on any failure:

```bash
hdl/run_all.sh [--mutants]     # everything below, one summary line per stage

hdl/synth/lint.sh              # Verilator (1364-2001 and 1800-2017) + Icarus -g2001, per file
hdl/synth/synth.sh [top ...]   # technology-independent Yosys synthesis per top
hdl/formal/run_formal.sh [job ...]
hdl/sim/run_sim.sh [-k expr]   # cocotb on Verilator and Icarus; SIM_JOBS, HDL_FULL=1 (nightly sizes)
hdl/mutants/run_mutants.py [-j N] [name ...]
hdl/formal/qualify/qualify_solvers.sh
```

The cocotb benches and the twiddle-ROM regeneration need the fixed-point
golden CLIs: `cmake --build build-fxp` with `-DATSC3_FIXED_POINT=ON
-DATSC3_ENABLE_HDL_STUBS=ON`.

Generated RTL data:
- `hdl/rtl/ofdm/fft_twiddles.hex`: `build-fxp/hdl/sim/golden/fft_twiddle_gen > hdl/rtl/ofdm/fft_twiddles.hex`
  (loaded with `$readmemh`; tools get its absolute path through the
  `TWIDDLE_HEX` parameter).
- `hdl/rtl/ofdm/fft_twiddles_2k.hex`: `build-fxp/hdl/sim/golden/fft_twiddle_gen 2048 > hdl/rtl/ofdm/fft_twiddles_2k.hex`
  (the 2K table for `line_excisor.v`'s inverse FFTs; every 16th entry of
  the 32K table).
- `hdl/rtl/sync/bootstrap_nco.hex`: `build-fxp/hdl/sim/golden/bootstrap_nco_gen > hdl/rtl/sync/bootstrap_nco.hex`
  (through `NCO_HEX`).
- `hdl/rtl/sync/line_excisor_window.hex`: `build-fxp/hdl/sim/golden/line_excisor_window_gen > hdl/rtl/sync/line_excisor_window.hex`
  (the Hann window, through `WINDOW_HEX`).
- `hdl/rtl/ofdm/pilot_cp_positions.hex`: `build-fxp/hdl/sim/golden/pilot_cp_rom_gen > hdl/rtl/ofdm/pilot_cp_positions.hex`
  (same `$readmemh` scheme, through the `CP_ROM_HEX` parameter; it holds
  the 192-entry CP32 table of A/322 Table D.1.1, padded with FFFF).
- `hdl/rtl/ofdm/pilot_additional_cp_lut.v`: `build-fxp/hdl/sim/golden/pilot_additional_cp_gen > hdl/rtl/ofdm/pilot_additional_cp_lut.v`
  (additional continual pilots of Tables D.1.4/D.1.5, keyed by FFT size,
  pattern and carrier reduction).
- `hdl/rtl/sync/timing_recovery_coeffs.vh`: from `echo ROM |
  build-fxp/hdl/sim/golden/timing_recovery_gen`; `test_polyphase_fir.py`
  fails if it drifts from the running filter design.

See `hdl/docs/formal_conventions.md` for the formal harness pattern.

## Simulator timing idiom (cocotb)

Read DUT outputs only where every update of the timestep has landed:
after `await ReadOnly()`, or at the falling edge when inputs are driven
1 ns after the rising edge. Never read sibling outputs straight after
`RisingEdge(<a DUT output>)`: Icarus delivers that callback before the
other non-blocking updates of the timestep, Verilator after, so such a
read races (this is what made the bootstrap bench fail on Icarus only).
A disagreement between the two simulators is a race to root-cause, not a
simulator to pick.

## Formatting and linting

- Python (cocotb benches, mutant runner): the repo's pre-commit hooks,
  black and flake8 (max line length 100).
- Shell: shellcheck.
- Verilog: the lint gate above. Verible is installed but not used: its
  formatter and linter cannot parse files whose port lists use the
  `include`d AXI4-S macros, and its default lint rules require
  SystemVerilog-only syntax (typed parameters, `[N]` unpacked ranges)
  that is illegal in Verilog-2001.

## CI

Not wired yet: `ci.yml` builds on ubuntu-22.04, whose packaged
Verilator and Yosys are older than the versions above, and SymbiYosys
0.68 is installed from source here. An HDL job needs an ubuntu-24.04
runner (or the CI container) with these exact versions, plus a
fixed-point build for the golden CLIs; `hdl/run_all.sh` is the command it
should run.
