# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
"""cocotb testbench for hdl/rtl/fec/ldpc_decoder.v

Bit-exact comparison against the real golden model (lib/fec/ldpc_decoder.cc,
use_fixed_point = true) via hdl/sim/golden/ldpc_decoder_gen: every
decoded bit, the converged flag and the iteration count. Codewords come
from the lib's A/322 encoder (ldpc_encode) on random information bits,
sent as BPSK LLRs with Gaussian noise, quantized to int8.

Covers every rate of the 16200-bit codes (Type A and B), noise levels
that take several iterations to converge and one that never does (the
iteration limit), min-sum scales 1/4 .. 4/4, two codewords back to back,
both 64800-bit types (Verilator; Icarus with HDL_FULL=1, as the 64800-bit
codes take ~1M cycles each), a codeword of the wrong length, invalid
configurations and a reset mid-decode. Input is driven with random valid
gaps and the output with random ready backpressure; TLAST, TUSER and the
hold rule are checked on every output beat.

Not covered here: APP/message saturation at +/-32767 (unreachable from
int8 inputs in a practical number of iterations); the formal harness
checks the saturating update with a narrow APP_W.

Run via test_runner.py (pytest), not directly.
"""

import math
import os
import random
import subprocess
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge, Timer, with_timeout

REPO_ROOT = Path(__file__).resolve().parents[3]
GEN = REPO_ROOT / "build-fxp" / "hdl" / "sim" / "golden" / "ldpc_decoder_gen"


# Nouter per rate (A/322 Table 6.1/6.2): Ninner (rate + 2) / 15.
def nouter(rate, short):
    return (16200 if short else 64800) * (rate + 2) // 15


def ninner(short):
    return 16200 if short else 64800


def check_gen():
    if not GEN.exists():
        raise FileNotFoundError(
            f"{GEN} not found -- build it first: "
            "cmake --build build-fxp --target ldpc_decoder_gen "
            "(requires -DATSC3_FIXED_POINT=ON -DATSC3_ENABLE_HDL_STUBS=ON)"
        )


def encode(rate, short, info):
    check_gen()
    proc = subprocess.run(
        [str(GEN), "encode"],
        input=f"{rate} {short}\n" + "".join(map(str, info)) + "\n",
        capture_output=True,
        text=True,
        check=True,
    )
    cw = [int(ch) for ch in proc.stdout.strip()]
    assert len(cw) == ninner(short) and cw[: len(info)] == info
    return cw


def codeword_llrs(rnd, rate, short, amp, sigma):
    info = [rnd.getrandbits(1) for _ in range(nouter(rate, short))]
    cw = encode(rate, short, info)
    return [
        max(-128, min(127, round(amp * (1 - 2 * b) + rnd.gauss(0, sigma)))) for b in cw
    ]


def run_golden(cfg, words):
    """cfg = (rate, short, scale_q2, max_iter); -> [(bits, converged, iterations)]."""
    check_gen()
    lines = ["C %d %d %d %d" % cfg]
    for w in words:
        lines.append("W")
        lines += [str(v) for v in w]
    proc = subprocess.run(
        [str(GEN)],
        input="\n".join(lines) + "\n",
        capture_output=True,
        text=True,
        check=True,
    )
    out, it = [], iter(proc.stdout.splitlines())
    for line in it:
        _, conv, iters = line.split()
        bits = [int(ch) for ch in next(it)]
        out.append((bits, int(conv), int(iters)))
    return out


async def reset_dut(dut, cfg):
    rate, short, scale, max_iter = cfg
    dut.rst.value = 1
    dut.cfg_code_rate.value = rate
    dut.cfg_short.value = short
    dut.cfg_scale_q2.value = scale
    dut.cfg_max_iter.value = max_iter
    dut.s_axis_tvalid.value = 0
    dut.s_axis_tdata.value = 0
    dut.s_axis_tlast.value = 0
    dut.m_axis_tready.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
    dut.rst.value = 0
    await RisingEdge(dut.clk)


async def drive(dut, words, rnd):
    for w in words:
        for k, v in enumerate(w):
            if rnd.random() < 0.02:
                dut.s_axis_tvalid.value = 0
                for _ in range(rnd.randint(1, 3)):
                    await RisingEdge(dut.clk)
            dut.s_axis_tdata.value = v & 0xFF
            dut.s_axis_tlast.value = int(k == len(w) - 1)
            dut.s_axis_tvalid.value = 1
            while True:
                await FallingEdge(dut.clk)
                await ReadOnly()
                if dut.s_axis_tready.value == 1:
                    break
            await RisingEdge(dut.clk)
            dut.s_axis_tvalid.value = 0


async def collect(dut, out, rnd):
    """Codewords as (bits, converged, iterations). Sleeps on TVALID while
    the decoder works, so idle decode cycles cost no Python."""
    held, bits, user = None, [], None
    while True:
        await FallingEdge(dut.clk)
        ready = int(rnd.random() < 0.75)
        dut.m_axis_tready.value = ready
        await ReadOnly()
        if dut.m_axis_tvalid.value != 1:
            assert held is None, "m_axis_tvalid dropped before the beat was accepted"
            if not bits:
                await RisingEdge(dut.m_axis_tvalid)
            continue
        beat = (
            int(dut.m_axis_tdata.value),
            int(dut.m_axis_tlast.value),
            int(dut.m_axis_tuser.value),
        )
        if held is not None:
            assert beat == held, "m_axis_tdata/tlast/tuser changed while stalled"
        if user is not None:
            assert beat[2] == user, "m_axis_tuser changed within a codeword"
        user = beat[2]
        if ready:
            bits.append(beat[0])
            held = None
            if beat[1]:
                iters = user & 0xFF
                out.append((bits, user >> 8, iters))
                bits, user = [], None
        else:
            held = beat


async def run_scenario(dut, cfg, words, golden, seed, budget_cycles):
    await reset_dut(dut, cfg)
    out = []
    task = cocotb.start_soon(collect(dut, out, random.Random(seed + 1)))
    await with_timeout(drive(dut, words, random.Random(seed)), budget_cycles * 10, "ns")
    deadline = budget_cycles
    while len(out) < len(golden) and deadline > 0:
        # Timer, not clock edges: no Python runs while the decoder works.
        await Timer(10 * 1000, "ns")
        deadline -= 1000
    for _ in range(20):
        await RisingEdge(dut.clk)
    task.kill()
    assert len(out) == len(
        golden
    ), f"{cfg}: {len(out)} codewords out, expected {len(golden)}"
    for i, (got, exp) in enumerate(zip(out, golden)):
        assert (
            got[1:] == exp[1:]
        ), f"{cfg} codeword {i}: (converged, iterations) {got[1:]}, expected {exp[1:]}"
        bad = [k for k in range(len(exp[0])) if got[0][k] != exp[0][k]]
        assert (
            len(got[0]) == len(exp[0]) and not bad
        ), f"{cfg} codeword {i}: {len(bad)} bits differ, first at {bad[:1]}"


def budget(short, iters, words):
    # ~3 E + 10 M per iteration, E < 76k (short) / 312k (long).
    per_iter = 380000 if short else 1400000
    return words * (per_iter * (iters + 1) + 6 * ninner(short)) + 10000


SHORT_SNR_DB = [-6.5, -5.9, -4.8, -3.7, -1.6, -1.0, -0.4, 0.7, 0.8, 1.4, 2.5, 3.1]


def sigma_for(snr_db, amp):
    return amp / math.sqrt(2 * 10 ** (snr_db / 10))


@cocotb.test(timeout_time=7200000, timeout_unit="ms")
async def every_short_rate(dut):
    """Each 16200-bit rate, Type A (2/15..5/15) and B, at a noise level
    that needs a few iterations; scale 3/4."""
    clock = cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for rate in range(12):
        rnd = random.Random(0x1DC + rate)
        cfg = (rate, 1, 3, 20)
        # SNR per rate chosen (with this seed) so the lib takes 5..8
        # iterations: every message path, not just the first iteration's.
        words = [codeword_llrs(rnd, rate, 1, 16, sigma_for(SHORT_SNR_DB[rate], 16))]
        golden = run_golden(cfg, words)
        await run_scenario(dut, cfg, words, golden, rate, budget(1, golden[0][2], 1))
        dut._log.info("rate %d: converged %d in %d iterations", rate, *golden[0][1:])
    clock.kill()


@cocotb.test(timeout_time=3600000, timeout_unit="ms")
async def scales_and_back_to_back(dut):
    """Scales 1/4, 2/4 and 4/4, the last with two codewords back to back."""
    clock = cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for scale, count in ((1, 1), (2, 1), (4, 2)):
        rnd = random.Random(0x5CA + scale)
        cfg = (6, 1, scale, 12)
        words = [codeword_llrs(rnd, 6, 1, 12, sigma_for(2.5, 12)) for _ in range(count)]
        golden = run_golden(cfg, words)
        iters = max(g[2] for g in golden)
        await run_scenario(dut, cfg, words, golden, 20 + scale, budget(1, iters, count))
        dut._log.info("scale %d/4: %s", scale, [g[1:] for g in golden])
    clock.kill()


@cocotb.test(timeout_time=3600000, timeout_unit="ms")
async def iteration_limit(dut):
    """Noise far past the threshold: every iteration runs, converged = 0."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    rnd = random.Random(0x11A)
    cfg = (9, 1, 3, 3)
    words = [codeword_llrs(rnd, 9, 1, 10, sigma_for(-2.0, 10))]
    golden = run_golden(cfg, words)
    assert golden[0][1:] == (0, 3), "stimulus should not converge"
    await run_scenario(dut, cfg, words, golden, 30, budget(1, 3, 1))


@cocotb.test(timeout_time=7200000, timeout_unit="ms")
async def long_codewords(dut):
    """64800-bit 7/15 (Type A, the most edges) and 10/15 (Type B)."""
    if (
        cocotb.SIM_NAME.lower().startswith("icarus")
        and os.environ.get("HDL_FULL") != "1"
    ):
        dut._log.info("skipped on Icarus without HDL_FULL=1 (~1M cycles per codeword)")
        return
    clock = cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for rate in (5, 8):
        rnd = random.Random(0x64 + rate)
        cfg = (rate, 0, 3, 10)
        words = [codeword_llrs(rnd, rate, 0, 16, sigma_for(-1.0 + 1.1 * rate, 16))]
        golden = run_golden(cfg, words)
        await run_scenario(
            dut, cfg, words, golden, 40 + rate, budget(0, golden[0][2], 1)
        )
        dut._log.info(
            "64800 rate %d: converged %d in %d iterations", rate, *golden[0][1:]
        )
    clock.kill()


@cocotb.test(timeout_time=1800000, timeout_unit="ms")
async def wrong_length_and_invalid(dut):
    """A short codeword is discarded with block_length_error and the next
    decodes; rate 12, scale 0 and 5 and max_iter 0 are flagged and
    everything is discarded."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    rnd = random.Random(0xE77)
    cfg = (11, 1, 3, 5)
    good = codeword_llrs(rnd, 11, 1, 20, sigma_for(8.0, 20))
    golden = run_golden(cfg, [good])
    await run_scenario(
        dut, cfg, [good[:-5], good], golden, 50, budget(1, golden[0][2], 2)
    )
    assert dut.block_length_error.value == 1 and dut.cfg_invalid.value == 0
    for bad in [(12, 1, 3, 5), (0, 1, 0, 5), (0, 1, 5, 5), (0, 1, 3, 0)]:
        await run_scenario(dut, bad, [good[:3000]], [], 51, 20000)
        assert dut.cfg_invalid.value == 1, f"{bad} not flagged"


@cocotb.test(timeout_time=1800000, timeout_unit="ms")
async def reset_mid_decode(dut):
    """A reset while a codeword is loading and one while it is decoding
    leave no trace."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    rnd = random.Random(0x5E7)
    cfg = (4, 1, 3, 10)
    for cycles in (8000, 16200 + 50000):
        await reset_dut(dut, cfg)
        dut.m_axis_tready.value = 1
        w = codeword_llrs(rnd, 4, 1, 12, sigma_for(0.0, 12))
        task = cocotb.start_soon(drive(dut, [w], rnd))
        for _ in range(cycles):
            await RisingEdge(dut.clk)
        task.kill()
    words = [codeword_llrs(rnd, 4, 1, 12, sigma_for(1.5, 12))]
    golden = run_golden(cfg, words)
    await run_scenario(dut, cfg, words, golden, 60, budget(1, golden[0][2], 1))
