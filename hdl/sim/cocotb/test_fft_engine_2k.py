# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
"""cocotb testbench for hdl/rtl/ofdm/fft_engine.v as a 2048-point inverse
transform in natural order (MIN_LOG2 = MAX_LOG2 = 11, INVERSE = 1,
DC_CENTER = 0), the configuration line_excisor.v uses, with NORMALIZE
taken from the FFT_NORMALIZE environment variable that test_runner.py
sets per build.

Bit-exact against FixedPointFftEngine (inverse, normalize_inverse as
built, dc_centered off) through fft_engine_gen, like test_fft_engine.py,
whose drivers and checkers this reuses. Covers the inverse twiddles
(conjugated forward ROM), the normalizing and saturating output paths,
back-to-back transforms with input gaps and output backpressure, the
fallback of an unsupported size to 2048, and a reset mid-transform.

Run via test_runner.py (pytest), not directly.
"""

import os
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge

from test_fft_engine import drive_input, random_samples, reset_dut, run_stream

N = 2048
NORMALIZE = os.environ.get("FFT_NORMALIZE") == "1"
FLAGS = f"1 {int(NORMALIZE)} 0"


def small_samples(rnd, n, amp):
    return [(rnd.randint(-amp, amp), rnd.randint(-amp, amp)) for _ in range(n)]


@cocotb.test(timeout_time=100, timeout_unit="ms")
async def tones_and_impulse(dut):
    """A delta at bin 5 and one at bin 2040 (the inverse of a two-line
    spectrum), then a time impulse: exercises the twiddle sign, since a
    forward table would put the lines at mirrored outputs."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    spec = [(0, 0)] * N
    spec[5] = (12000, -3000)
    spec[2040] = (-500, 7000)
    impulse = [(0, 0)] * N
    impulse[1] = (32767, -32767)
    await run_stream(dut, N, [spec, impulse], flags=FLAGS)


@cocotb.test(timeout_time=300, timeout_unit="ms")
async def back_to_back_with_stalls(dut):
    """Full-scale and small random blocks back to back, with input gaps
    and output backpressure; full scale drives the raw (unnormalized)
    output into saturation, small amplitude keeps it in range."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    rnd = random.Random(0x2C0F)
    blocks = [random_samples(rnd, N), small_samples(rnd, N, 40), random_samples(rnd, N)]
    await run_stream(dut, N, blocks, rnd=rnd, backpressure=True, flags=FLAGS)


@cocotb.test(timeout_time=100, timeout_unit="ms")
async def unsupported_size_falls_back(dut):
    """8192 is outside MIN_LOG2..MAX_LOG2 here: flagged, runs as 2048."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    rnd = random.Random(0xFA11)
    await run_stream(
        dut,
        N,
        [small_samples(rnd, N, 300)],
        cfg_size=8192,
        expect_invalid=1,
        flags=FLAGS,
    )


@cocotb.test(timeout_time=300, timeout_unit="ms")
async def reset_mid_transform(dut):
    """A reset during the butterfly stages; the next transform is exact."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    rnd = random.Random(0x5E72)
    await reset_dut(dut, N)
    task = cocotb.start_soon(drive_input(dut, random_samples(rnd, N)))
    for _ in range(N + 9000):
        await RisingEdge(dut.clk)
    task.kill()
    await run_stream(dut, N, [small_samples(rnd, N, 2000)], flags=FLAGS)
