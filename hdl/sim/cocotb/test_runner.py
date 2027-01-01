# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
"""pytest entry point: builds each RTL block with Verilator and with Icarus
and runs its cocotb testbench on both. This is the file pytest collects;
the actual `@cocotb.test` coroutines live in the test_<block>.py modules
alongside it and only run inside the simulator process the runner
launches.

Run: hdl/sim/.venv/bin/python -m pytest hdl/sim/cocotb/test_runner.py -v

HDL_RTL_DIR overrides the RTL tree; HDL_SIM_BUILD overrides the build
directory (default hdl/build/sim).
"""

import os
import pathlib
import xml.etree.ElementTree as ET

import pytest
from cocotb.runner import get_runner

HDL_ROOT = pathlib.Path(__file__).resolve().parents[2]
RTL = pathlib.Path(os.environ.get("HDL_RTL_DIR", HDL_ROOT / "rtl"))
SIM_BUILD = pathlib.Path(os.environ.get("HDL_SIM_BUILD", HDL_ROOT / "build" / "sim"))
SIMULATORS = ["verilator", "icarus"]

# name -> (sources relative to RTL, extra include dirs relative to RTL,
#          parameters[, variant]); the top module and testbench are <name>
# and test_<name>.py unless the optional variant dict names a "toplevel"
# and "test_module", for a second parameterization of one module; its
# "env" is passed to the testbench.
BLOCKS = {
    "axi4s_skid_buffer": (["common/axi4s_skid_buffer.v"], [], {"DATA_WIDTH": 8}),
    "udiv_seq": (["common/udiv_seq.v"], [], {"WIDTH": 16, "CNT_WIDTH": 5}),
    "cordic": (["common/cordic.v"], [], {}),
    "bootstrap_detector": (
        ["sync/bootstrap_detector.v", "common/cordic.v", "common/udiv_seq.v"],
        [],
        {"NCO_HEX": f'"{RTL / "sync" / "bootstrap_nco.hex"}"'},
    ),
    "line_excisor": (
        ["sync/line_excisor.v", "ofdm/fft_engine.v"],
        [],
        {
            "WINDOW_HEX": f'"{RTL / "sync" / "line_excisor_window.hex"}"',
            "TWIDDLE_HEX": f'"{RTL / "ofdm" / "fft_twiddles_2k.hex"}"',
        },
    ),
    "polyphase_fir": (["sync/polyphase_fir.v"], ["sync"], {}),
    "timing_recovery": (
        ["sync/timing_recovery.v", "sync/polyphase_fir.v"],
        ["sync"],
        {},
    ),
    "cp_removal": (["ofdm/cp_removal.v"], [], {}),
    "fft_engine": (
        ["ofdm/fft_engine.v"],
        [],
        {"TWIDDLE_HEX": f'"{RTL / "ofdm" / "fft_twiddles.hex"}"'},
    ),
    "fft_engine_ifft2k_norm": (
        ["ofdm/fft_engine.v"],
        [],
        {
            "TWIDDLE_HEX": f'"{RTL / "ofdm" / "fft_twiddles_2k.hex"}"',
            "MIN_LOG2": 11,
            "MAX_LOG2": 11,
            "INVERSE": 1,
            "NORMALIZE": 1,
            "DC_CENTER": 0,
        },
        {
            "toplevel": "fft_engine",
            "test_module": "test_fft_engine_2k",
            "env": {"FFT_NORMALIZE": "1"},
        },
    ),
    "fft_engine_ifft2k_raw": (
        ["ofdm/fft_engine.v"],
        [],
        {
            "TWIDDLE_HEX": f'"{RTL / "ofdm" / "fft_twiddles_2k.hex"}"',
            "MIN_LOG2": 11,
            "MAX_LOG2": 11,
            "INVERSE": 1,
            "NORMALIZE": 0,
            "DC_CENTER": 0,
        },
        {
            "toplevel": "fft_engine",
            "test_module": "test_fft_engine_2k",
            "env": {"FFT_NORMALIZE": "0"},
        },
    ),
    "freq_correction": (
        ["sync/freq_correction.v", "common/cordic.v"],
        [],
        {},
    ),
    "complex_divider": (
        ["channel/complex_divider.v", "common/udiv_seq.v"],
        [],
        {},
    ),
    "channel_estimator": (
        [
            "channel/channel_estimator.v",
            "channel/linear_interp.v",
            "channel/h_average.v",
            "common/udiv_seq.v",
        ],
        [],
        {},
    ),
    "equalizer": (
        ["channel/equalizer.v", "common/udiv_seq.v"],
        [],
        {},
    ),
    "freq_deinterleaver": (["ofdm/freq_deinterleaver.v"], [], {}),
    "cell_deinterleaver": (["ofdm/cell_deinterleaver.v"], [], {}),
    "time_deinterleaver": (
        [
            "ofdm/time_deinterleaver.v",
            "ofdm/cti_deinterleaver.v",
            "ofdm/cell_deinterleaver.v",
        ],
        [],
        {},
    ),
    "bit_deinterleaver": (
        ["fec/bit_deinterleaver.v"],
        [],
        {"GROUP_HEX": f'"{RTL / "fec" / "bit_group_order.hex"}"'},
    ),
    "ldpc_decoder": (
        ["fec/ldpc_decoder.v"],
        [],
        {
            "META_HEX": f'"{RTL / "fec" / "ldpc_meta.hex"}"',
            "CLASS_HEX": f'"{RTL / "fec" / "ldpc_classes.hex"}"',
            "ENTRY_HEX": f'"{RTL / "fec" / "ldpc_entries.hex"}"',
        },
    ),
    "bch_decoder": (["fec/bch_decoder.v"], [], {}),
    "plp_cell_extractor": (["framing/plp_cell_extractor.v"], [], {"BEGIN_W": 16}),
    "constellation_demapper": (
        ["ofdm/constellation_demapper.v"],
        [],
        {
            "NUC2D_HEX": f'"{RTL / "ofdm" / "nuc2d.hex"}"',
            "NUC1D_HEX": f'"{RTL / "ofdm" / "nuc1d.hex"}"',
        },
    ),
    "pilot_extractor": (
        ["ofdm/pilot_extractor.v", "ofdm/pilot_additional_cp_lut.v"],
        [],
        {"CP_ROM_HEX": f'"{RTL / "ofdm" / "pilot_cp_positions.hex"}"'},
    ),
}

# Integration benches: top module hdl/sim/cocotb/tb/<bench>.v, testbench
# test_<bench>.py -> (RTL sources relative to RTL, parameters)
INTEGRATION = {
    "fec_chain_tb": (
        [
            "ofdm/constellation_demapper.v",
            "fec/bit_deinterleaver.v",
            "fec/ldpc_decoder.v",
            "fec/bch_decoder.v",
        ],
        {
            "NUC2D_HEX": f'"{RTL / "ofdm" / "nuc2d.hex"}"',
            "NUC1D_HEX": f'"{RTL / "ofdm" / "nuc1d.hex"}"',
            "GROUP_HEX": f'"{RTL / "fec" / "bit_group_order.hex"}"',
            "META_HEX": f'"{RTL / "fec" / "ldpc_meta.hex"}"',
            "CLASS_HEX": f'"{RTL / "fec" / "ldpc_classes.hex"}"',
            "ENTRY_HEX": f'"{RTL / "fec" / "ldpc_entries.hex"}"',
        },
    ),
    "deinterleaver_chain_tb": (
        [
            "ofdm/freq_deinterleaver.v",
            "framing/plp_cell_extractor.v",
            "ofdm/time_deinterleaver.v",
            "ofdm/cti_deinterleaver.v",
            "ofdm/cell_deinterleaver.v",
        ],
        {},
    ),
    "bootstrap_frontend_tb": (
        [
            "sync/line_excisor.v",
            "ofdm/fft_engine.v",
            "sync/bootstrap_detector.v",
            "common/cordic.v",
            "common/udiv_seq.v",
        ],
        {
            "WINDOW_HEX": f'"{RTL / "sync" / "line_excisor_window.hex"}"',
            "TWIDDLE_HEX": f'"{RTL / "ofdm" / "fft_twiddles_2k.hex"}"',
            "NCO_HEX": f'"{RTL / "sync" / "bootstrap_nco.hex"}"',
        },
    ),
    "ofdm_frontend_tb": (
        [
            "sync/freq_correction.v",
            "common/cordic.v",
            "ofdm/cp_removal.v",
            "ofdm/fft_engine.v",
            "ofdm/pilot_extractor.v",
            "ofdm/pilot_additional_cp_lut.v",
            "channel/channel_estimator.v",
            "channel/equalizer.v",
            "ofdm/constellation_demapper.v",
            "channel/complex_divider.v",
            "channel/linear_interp.v",
            "channel/h_average.v",
            "common/udiv_seq.v",
        ],
        {
            "TWIDDLE_HEX": f'"{RTL / "ofdm" / "fft_twiddles.hex"}"',
            "CP_ROM_HEX": f'"{RTL / "ofdm" / "pilot_cp_positions.hex"}"',
            "NUC2D_HEX": f'"{RTL / "ofdm" / "nuc2d.hex"}"',
            "NUC1D_HEX": f'"{RTL / "ofdm" / "nuc1d.hex"}"',
        },
    ),
}

# Verilator's generated C++ wrapper does not take --language, so the
# 1364-2001 restriction is enforced by hdl/synth/lint.sh, not here.
BUILD_ARGS = {"verilator": ["-Wall"], "icarus": ["-Wall"]}


def _check_results(results_xml):
    """cocotb's own check only fails on failed tests; also fail when the
    module ran no tests at all (e.g. a renamed or mis-imported module)."""
    cases = ET.parse(results_xml).getroot().iter("testcase")
    ran = [c for c in cases if c.find("skipped") is None]
    assert ran, f"{results_xml}: no cocotb tests ran"


def _run(sim, name, toplevel, sources, includes, parameters, test_module, env=None):
    build_dir = SIM_BUILD / sim / name
    runner = get_runner(sim)
    runner.build(
        verilog_sources=sources,
        includes=[RTL / "include", *includes],
        hdl_toplevel=toplevel,
        parameters=parameters,
        build_dir=build_dir,
        always=True,
        build_args=BUILD_ARGS[sim],
        timescale=("1ns", "1ps"),
    )
    results = runner.test(
        hdl_toplevel=toplevel,
        test_module=test_module,
        build_dir=build_dir,
        extra_env=env or {},
    )
    _check_results(results)


@pytest.mark.parametrize("sim", SIMULATORS)
@pytest.mark.parametrize("block", list(BLOCKS))
def test_block(block, sim):
    sources, includes, parameters, *variant = BLOCKS[block]
    variant = variant[0] if variant else {}
    _run(
        sim,
        block,
        variant.get("toplevel", block),
        [RTL / s for s in sources],
        [RTL / d for d in includes],
        parameters,
        variant.get("test_module", f"test_{block}"),
        variant.get("env"),
    )


@pytest.mark.parametrize("sim", SIMULATORS)
@pytest.mark.parametrize("bench", list(INTEGRATION))
def test_integration(bench, sim):
    sources, parameters = INTEGRATION[bench]
    tb_dir = HDL_ROOT / "sim" / "cocotb" / "tb"
    _run(
        sim,
        bench,
        bench,
        [tb_dir / f"{bench}.v", *(RTL / s for s in sources)],
        [RTL / "sync"],
        parameters,
        f"test_{bench}",
    )
