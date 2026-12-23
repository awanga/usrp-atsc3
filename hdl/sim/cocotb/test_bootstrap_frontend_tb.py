# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
"""Integration testbench: line_excisor -> bootstrap_detector
(tb/bootstrap_frontend_tb.v).

Reference: the C++ chain itself, each stage linking the real atsc3_lib:
LineExcisor (line_excisor_gen), its output into BootstrapDetector
(bootstrap_gen).

Stimulus: a bootstrap (A/321 Section 5.4 layout, see
test_bootstrap_detector.py) under a strong CW interferer in noise, placed
after the excisor's averages have settled. The golden chain must find
the bootstrap where it was placed (N samples later: the excisor's
delay) at its CFO, and the golden detector alone on the raw input must
not (the CW pulls its CFO estimate off), so the scenario is not vacuous.

Real clock ratio: the source offers one sample per RATIO = 16 clocks,
6.144 MS/s against the 100 MHz nominal clock (axi4s_types.vh, 16.3
clocks). The source here waits when the chain backpressures; a real ADC
cannot, so every cycle a sample was due but not accepted is counted as a
source stall.

Checked: every sample on the excisor -> detector link (tap), every
excisor frame report, every detector monitor sample and status word
bit-exact; the link beat and detection counters advance by exactly the
samples sent and the detections expected; no config flag raised.
realtime_budget is an expected failure: both blocks are sequential
(about 60-150 and 150 cycles per sample, against 16), tracked as
throughput work; it starts passing when they close.
"""

import math
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge, with_timeout

from test_bootstrap_detector import (
    DEFAULT_THRESHOLD_Q15,
    DET_CFO_HZ,
    DET_METRIC,
    DET_SAMPLE_INDEX,
    SYMBOL,
    _field,
    check_placements,
    place,
    run_golden as bd_golden,
)
from test_line_excisor import DEFAULT_THRESHOLD_Q4, HOP, N, run_golden as le_golden

RATIO = 16


def _s16(v):
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def interfered_bootstrap(rnd, start, cfo, total):
    """place()'s bootstrap and noise, plus a CW line 4x its amplitude."""
    x = place(rnd, total, [(start, 2, cfo)], 500.0, 4000.0)
    out = []
    for i, (re, im) in enumerate(x):
        ph = 2.0 * math.pi * 0.1716 * i
        re += 16000.0 * math.cos(ph)
        im += 16000.0 * math.sin(ph)
        out.append(
            (
                max(-32768, min(32767, int(round(re)))),
                max(-32768, min(32767, int(round(im)))),
            )
        )
    return out


async def reset_dut(dut):
    dut.rst.value = 1
    dut.cfg_threshold_q4.value = DEFAULT_THRESHOLD_Q4
    dut.cfg_threshold_q15.value = DEFAULT_THRESHOLD_Q15
    dut.s_axis_tvalid.value = 0
    dut.s_axis_tdata.value = 0
    dut.s_axis_tlast.value = 0
    dut.m_axis_tready.value = 1
    for _ in range(3):
        await RisingEdge(dut.clk)
    dut.rst.value = 0
    await RisingEdge(dut.clk)


async def source(dut, samples, stalls):
    """One sample due every RATIO cycles; holds it (counting stall cycles)
    while the chain is not ready."""
    for re, im in samples:
        await FallingEdge(dut.clk)
        dut.s_axis_tdata.value = ((re & 0xFFFF) << 16) | (im & 0xFFFF)
        dut.s_axis_tvalid.value = 1
        waited = 0
        while dut.s_axis_tready.value != 1:
            await FallingEdge(dut.clk)
            waited += 1
        await RisingEdge(dut.clk)  # handshake edge
        dut.s_axis_tvalid.value = 0
        stalls[0] += waited
        for _ in range(max(0, RATIO - 1 - waited)):
            await RisingEdge(dut.clk)


async def link_tap(dut, out):
    while True:
        await RisingEdge(dut.clk)
        await ReadOnly()
        if dut.link_fire.value == 1:
            w = int(dut.link_tdata.value)
            out.append((_s16(w >> 16), _s16(w)))


async def on_pulse(dut, sig, read, out):
    while True:
        await RisingEdge(sig)
        await ReadOnly()
        out.append(read(dut))


async def run_chain(dut, samples, starts, cfos, seed):
    le_out, le_frames = le_golden(DEFAULT_THRESHOLD_Q4, samples)
    bd_mon, bd_det = bd_golden(DEFAULT_THRESHOLD_Q15, le_out)
    check_placements(bd_det, [s + N for s in starts], cfos)
    _, raw_det = bd_golden(DEFAULT_THRESHOLD_Q15, samples)
    assert not raw_det or any(
        abs(c - want) > 200 for (_, c, _), want in zip(raw_det, cfos)
    ), f"the CW does not disturb the raw detector ({raw_det}): nothing for the excisor to fix"
    dut._log.info("golden detections %s, frames %s", bd_det, le_frames)

    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await reset_dut(dut)
    assert dut.le_threshold_invalid.value == 0
    beats0, dets0 = int(dut.link_beats.value), int(dut.detections.value)

    link, frames, mon, det = [], [], [], []
    cocotb.start_soon(link_tap(dut, link))
    cocotb.start_soon(
        on_pulse(
            dut,
            dut.le_mon_valid,
            lambda d: (int(d.le_mon_excised.value), int(d.le_mon_capped.value)),
            frames,
        )
    )
    cocotb.start_soon(
        on_pulse(
            dut,
            dut.bd_mon_valid,
            lambda d: (
                d.bd_mon_metric.value.signed_integer,
                d.bd_mon_cfo_hz.value.signed_integer,
            ),
            mon,
        )
    )

    def status(d):
        w = int(d.m_axis_tdata.value)
        return (
            _field(w, DET_SAMPLE_INDEX),
            _field(w, DET_CFO_HZ, signed=True),
            _field(w, DET_METRIC),
        )

    cocotb.start_soon(on_pulse(dut, dut.m_axis_tvalid, status, det))

    stalls = [0]
    budget_ns = (len(samples) * 200 + (len(samples) // HOP + 1) * 200_000) * 10
    await with_timeout(source(dut, samples, stalls), budget_ns, "ns")
    for _ in range(2000):
        await RisingEdge(dut.clk)
        if len(mon) == len(samples):
            break
    await RisingEdge(dut.clk)
    await ReadOnly()

    assert len(link) == len(samples), f"link carried {len(link)} of {len(samples)}"
    for i, (got, exp) in enumerate(zip(link, le_out)):
        assert got == exp, f"link sample {i}: expected {exp}, got {got}"
    assert frames == le_frames, f"excisor frames differ:\n {frames}\n {le_frames}"
    assert len(mon) == len(bd_mon)
    for i, (got, exp) in enumerate(zip(mon, bd_mon)):
        assert got == exp, f"detector sample {i}: expected {exp}, got {got}"
    assert det == bd_det, f"detections differ:\n  rtl    {det}\n  golden {bd_det}"
    assert int(dut.link_beats.value) - beats0 == len(samples)
    assert int(dut.detections.value) - dets0 == len(bd_det)
    dut._log.info("%d samples, source stalled %d cycles", len(samples), stalls[0])
    return stalls[0]


@cocotb.test(timeout_time=8000, timeout_unit="ms")
async def bootstrap_under_cw(dut):
    """The excisor removes the CW; the detector finds the bootstrap."""
    rnd = random.Random(0xC0DE)
    start, cfo = 3 * HOP + 100, 700.0
    samples = interfered_bootstrap(rnd, start, cfo, start + N + 2 * SYMBOL + 800)
    await run_chain(dut, samples, [start], [cfo], 1)


@cocotb.test(timeout_time=2000, timeout_unit="ms", expect_fail=True)
async def realtime_budget(dut):
    """At 16 clocks/sample the chain must never stall the source. Known to
    fail until both blocks are pipelined (see the module docstring). One
    hop and a half: the first frame's processing is where it stalls."""
    rnd = random.Random(0x7EA1)
    samples = interfered_bootstrap(rnd, 10 * HOP, 0.0, 3 * HOP // 2)
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await reset_dut(dut)
    stalls = [0]
    await with_timeout(source(dut, samples, stalls), len(samples) * 2000 * 10, "ns")
    assert (
        stalls[0] == 0
    ), f"source stalled {stalls[0]} cycles: chain slower than real time"
