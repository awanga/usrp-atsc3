# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
"""cocotb testbench for hdl/rtl/sync/line_excisor.v

Bit-exact comparison against the real golden model
(lib/sync/line_excisor.cc, ATSC3_FIXED_POINT=ON) via the
hdl/sim/golden/line_excisor_gen CLI -- never a Python reimplementation.
Both sides consume the same in-memory stimulus, generated once here.

Compared: every output sample, and every frame's monitor report
(excised-bin count and whether the frame hit the cap).

Stimulus: CW lines in noise (one strong line; a strong and a weak line,
so the weak one is only found once the strong one's bins leave the
average; enough lines to exceed the excised-bin cap), silence, and
full-scale corner samples. Each scenario also checks a property of the
golden output itself (lines found, power removed, cap hit), so a
stimulus that does not exercise the path it is for fails before the RTL
is compared. The input is driven with random valid gaps and the output
with random ready backpressure.

Run via test_runner.py (pytest), not directly.
"""

import cmath
import math
import random
import subprocess
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge, with_timeout

REPO_ROOT = Path(__file__).resolve().parents[3]
LINE_EXCISOR_GEN = (
    REPO_ROOT / "build-fxp" / "hdl" / "sim" / "golden" / "line_excisor_gen"
)

N = 2048
HOP = N // 2
DEFAULT_THRESHOLD_Q4 = 256  # LineExcisorConfig::threshold = 16
CYCLES_PER_HOP = 200_000  # header budget ~150k worst case, plus slack


def _clamp16(v):
    return max(-32768, min(32767, int(round(v))))


def _s16(v):
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def tones(rnd, n, lines, sigma):
    """Noise of per-rail sigma plus each (cycles_per_sample, amplitude) CW."""
    out = []
    for i in range(n):
        v = complex(rnd.gauss(0, sigma), rnd.gauss(0, sigma))
        for f, a in lines:
            v += a * cmath.exp(2j * math.pi * f * i)
        out.append((_clamp16(v.real), _clamp16(v.imag)))
    return out


def run_golden(threshold_q4, samples):
    if not LINE_EXCISOR_GEN.exists():
        raise FileNotFoundError(
            f"{LINE_EXCISOR_GEN} not found -- build it first: "
            "cmake --build build-fxp --target line_excisor_gen "
            "(requires -DATSC3_FIXED_POINT=ON -DATSC3_ENABLE_HDL_STUBS=ON)"
        )
    lines = [f"C {threshold_q4}"] + [f"{re} {im}" for re, im in samples]
    proc = subprocess.run(
        [str(LINE_EXCISOR_GEN)],
        input="\n".join(lines) + "\n",
        capture_output=True,
        text=True,
        check=True,
    )
    out, frames = [], []
    for line in proc.stdout.splitlines():
        f = line.split()
        if f[0] == "E":
            frames.append((int(f[1]), int(f[2])))
        else:
            out.append((int(f[0]), int(f[1])))
    assert len(out) == len(
        samples
    ), f"golden returned {len(out)} outputs for {len(samples)}"
    assert len(frames) == len(samples) // HOP
    return out, frames


def power(samples):
    return sum(a * a + b * b for a, b in samples) / max(1, len(samples))


async def reset_dut(dut, threshold_q4):
    dut.rst.value = 1
    dut.cfg_threshold_q4.value = threshold_q4
    dut.s_axis_tvalid.value = 0
    dut.s_axis_tdata.value = 0
    dut.s_axis_tlast.value = 0
    dut.m_axis_tready.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
    dut.rst.value = 0
    await RisingEdge(dut.clk)


async def drive(dut, samples, rnd):
    for re, im in samples:
        if rnd.random() < 0.02:
            dut.s_axis_tvalid.value = 0
            for _ in range(rnd.randint(1, 4)):
                await RisingEdge(dut.clk)
        dut.s_axis_tdata.value = ((re & 0xFFFF) << 16) | (im & 0xFFFF)
        dut.s_axis_tvalid.value = 1
        while True:
            await FallingEdge(dut.clk)
            if dut.s_axis_tready.value == 1:
                break
            await RisingEdge(dut.s_axis_tready)
        await RisingEdge(dut.clk)  # handshake edge
        dut.s_axis_tvalid.value = 0


async def collect_output(dut, out, rnd):
    """Accepts outputs under random backpressure; checks the hold rule.
    Outputs change only on rising edges, so the falling edge sees what the
    next rising edge's handshake will."""
    held = None
    while True:
        await FallingEdge(dut.clk)
        ready = int(rnd.random() < 0.7)
        dut.m_axis_tready.value = ready
        if dut.m_axis_tvalid.value != 1:
            assert held is None, "m_axis_tvalid dropped before the beat was accepted"
            continue
        word = int(dut.m_axis_tdata.value)
        assert dut.m_axis_tlast.value == 0, "TLAST out must be 0"
        if held is not None:
            assert word == held, "m_axis_tdata changed while stalled"
        if ready:
            out.append((_s16(word >> 16), _s16(word)))
            held = None
        else:
            held = word


async def collect_monitor(dut, out):
    while True:
        await RisingEdge(dut.mon_valid)
        await ReadOnly()
        out.append((int(dut.mon_excised.value), int(dut.mon_capped.value)))


async def run_scenario(
    dut, threshold_q4, samples, seed, start_clock=True, golden_thr=None
):
    golden_out, golden_frames = run_golden(golden_thr or threshold_q4, samples)
    dut._log.info("golden frames (excised, capped): %s", golden_frames)

    if start_clock:
        cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await reset_dut(dut, threshold_q4)

    out, frames = [], []
    out_task = cocotb.start_soon(collect_output(dut, out, random.Random(seed + 1)))
    mon_task = cocotb.start_soon(collect_monitor(dut, frames))
    budget_ns = (len(samples) // HOP + 1) * CYCLES_PER_HOP * 10 + len(samples) * 100
    await with_timeout(drive(dut, samples, random.Random(seed)), budget_ns, "ns")
    for _ in range(CYCLES_PER_HOP):  # the last frame completes after the last input
        await RisingEdge(dut.clk)
        if len(out) == len(samples) and len(frames) == len(golden_frames):
            break
    out_task.kill()
    mon_task.kill()

    assert len(out) == len(samples), f"{len(out)} outputs for {len(samples)} inputs"
    for i, (got, exp) in enumerate(zip(out, golden_out)):
        assert got == exp, f"output {i}: expected {exp}, got {got}"
    assert (
        frames == golden_frames
    ), f"frames differ:\n  rtl    {frames}\n  golden {golden_frames}"
    return golden_out, golden_frames


@cocotb.test(timeout_time=20000, timeout_unit="ms")
async def strong_line_removed(dut):
    """One strong CW line in noise: found every frame, power removed."""
    rnd = random.Random(0x11E)
    samples = tones(rnd, 6 * HOP, [(0.1234, 3000.0)], 300.0)
    golden_out, frames = run_golden(DEFAULT_THRESHOLD_Q4, samples)
    assert all(e > 0 for e, _ in frames[1:]), f"line not found: {frames}"
    tail_in, tail_out = power(samples[-HOP:]), power(golden_out[-HOP:])
    assert (
        tail_out < tail_in / 10
    ), f"golden removed too little: {tail_in} -> {tail_out}"
    await run_scenario(dut, DEFAULT_THRESHOLD_Q4, samples, 1)


@cocotb.test(timeout_time=20000, timeout_unit="ms")
async def weak_line_needs_second_pass(dut):
    """A strong line raises the first pass's mean so the weaker one and the
    strong line's leakage only pass in later passes (threshold 8, q4 =
    128). Pass counts are not visible at the ports; the
    line_excisor_single_pass mutant is what shows this runs them."""
    rnd = random.Random(0x2A55)
    samples = tones(rnd, 6 * HOP, [(0.05, 8000.0), (-0.21, 900.0)], 250.0)
    _, frames = run_golden(128, samples)
    assert all(e > 10 for e, _ in frames), f"expected both lines, got {frames}"
    await run_scenario(dut, 128, samples, 2)


@cocotb.test(timeout_time=20000, timeout_unit="ms")
async def many_lines_hit_the_cap(dut):
    """Thirty strong lines: more than 128 bins marked, the cap reported."""
    rnd = random.Random(0xCA9)
    lines = [((k * 67 + 13) % N / N - 0.5, 1200.0) for k in range(30)]
    samples = tones(rnd, 5 * HOP, lines, 100.0)
    _, frames = run_golden(DEFAULT_THRESHOLD_Q4, samples)
    assert any(c for _, c in frames), f"cap never hit: {frames}"
    assert all(e <= 128 for e, _ in frames)
    await run_scenario(dut, DEFAULT_THRESHOLD_Q4, samples, 3)


@cocotb.test(timeout_time=20000, timeout_unit="ms")
async def silence_and_full_scale(dut):
    """Silence (no line can pass: the sum is 0), then full-scale corner
    samples (saturating window products and outputs), then a line."""
    rnd = random.Random(0xF5)
    corners = (-32768, 32767)
    samples = (
        [(0, 0)] * (2 * HOP)
        + [(rnd.choice(corners), rnd.choice(corners)) for _ in range(HOP)]
        + tones(rnd, 3 * HOP, [(0.3, 20000.0)], 2000.0)
    )
    _, frames = run_golden(DEFAULT_THRESHOLD_Q4, samples)
    assert frames[0] == (0, 0) and frames[1] == (
        0,
        0,
    ), f"silence excised bins: {frames}"
    await run_scenario(dut, DEFAULT_THRESHOLD_Q4, samples, 4)


@cocotb.test(timeout_time=20000, timeout_unit="ms")
async def invalid_threshold_falls_back(dut):
    """threshold_q4 = 16 (threshold 1, which the C++ rejects) is flagged
    and the default 256 is used."""
    rnd = random.Random(0x16)
    samples = tones(rnd, 3 * HOP, [(0.4, 2500.0)], 300.0)
    await run_scenario(dut, 16, samples, 5, golden_thr=DEFAULT_THRESHOLD_Q4)
    assert dut.cfg_threshold_invalid.value == 1


@cocotb.test(timeout_time=20000, timeout_unit="ms")
async def reset_mid_frame(dut):
    """A reset while a frame is being processed (ring, acc and averages
    all populated) restores the power-on state: the next stream matches a
    fresh golden run."""
    rnd = random.Random(0x5E7)
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await reset_dut(dut, DEFAULT_THRESHOLD_Q4)
    assert dut.cfg_threshold_invalid.value == 0
    dut.m_axis_tready.value = 1
    first = cocotb.start_soon(
        drive(dut, tones(rnd, 3 * HOP, [(0.2, 4000.0)], 300.0), rnd)
    )
    while dut.mon_valid.value != 1:  # into the second frame's marking
        await RisingEdge(dut.clk)
    await RisingEdge(dut.clk)
    while dut.mon_valid.value != 1:
        await RisingEdge(dut.clk)
    for _ in range(20000):  # inside resynthesis
        await RisingEdge(dut.clk)
    assert not first.done(), "first stream finished before the reset"
    first.kill()
    samples = tones(rnd, 4 * HOP, [(-0.33, 3000.0)], 300.0)
    await run_scenario(dut, DEFAULT_THRESHOLD_Q4, samples, 6, start_clock=False)
