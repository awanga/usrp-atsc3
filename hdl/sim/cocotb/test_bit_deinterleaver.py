# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
"""cocotb testbench for hdl/rtl/fec/bit_deinterleaver.v

Bit-exact comparison against the real golden model
(lib/fec/bit_deinterleaver.cc) via the hdl/sim/golden/bit_deinterleaver_gen
CLI, on random int8 LLRs, so every codeword bit's source is checked.

The configurations cover both code lengths, every eta, block interleaver
Type A and B (Tables 6.8/6.9) under both LDPC types (the parity
interleaver applies to Type B codes only), and a Part 2 (Ngroup not a
multiple of eta: 256QAM long, every 16200-bit mode) under both block
types. HDL_FULL=1 runs every one of the 120 defined configurations.
Also: FEC Blocks of the wrong length discarded with the flag and the
framing kept, configurations A/322 does not define (flagged, everything
discarded) and a reset mid-block. Input is driven with random valid gaps
and the output with random ready backpressure; TLAST and the hold rule
are checked on every output beat.

Run via test_runner.py (pytest), not directly.
"""

import os
import random
import subprocess
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge, with_timeout

REPO_ROOT = Path(__file__).resolve().parents[3]
GEN = REPO_ROOT / "build-fxp" / "hdl" / "sim" / "golden" / "bit_deinterleaver_gen"

# (rate, modulation, short): rate 0..11 is 2/15..13/15, modulation the
# config::Modulation value.
CONFIGS = [
    (0, 0, 0),  # 64K QPSK 2/15: block A, LDPC A
    (6, 1, 0),  # 64K 16QAM 8/15: block B, LDPC B
    (5, 2, 0),  # 64K 64QAM 7/15: block B, LDPC A
    (4, 3, 0),  # 64K 256QAM 6/15: block B, LDPC B, Part 2
    (2, 9, 0),  # 64K NUC-256 4/15: block A, LDPC A, Part 2
    (10, 4, 0),  # 64K 1024QAM 12/15: block A, LDPC B
    (5, 11, 0),  # 64K NUC-4096 7/15: block B, LDPC A
    (4, 0, 1),  # 16K QPSK 6/15: block B, LDPC B, Part 2
    (11, 7, 1),  # 16K NUC-16 13/15: block B, LDPC B
    (1, 2, 1),  # 16K 64QAM 3/15: block A, LDPC A, Part 2
    (10, 3, 1),  # 16K 256QAM 12/15: block B, LDPC B, Part 2
    (0, 3, 1),  # 16K 256QAM 2/15: block A, LDPC A
]


def all_configs():
    return [
        (r, m, s)
        for s in (0, 1)
        for m in range(6)
        for r in range(12)
        if not (s and m > 3)
    ]


def ninner(short):
    return 16200 if short else 64800


def run_golden(cfg, blocks):
    if not GEN.exists():
        raise FileNotFoundError(
            f"{GEN} not found -- build it first: "
            "cmake --build build-fxp --target bit_deinterleaver_gen "
            "(requires -DATSC3_FIXED_POINT=ON -DATSC3_ENABLE_HDL_STUBS=ON)"
        )
    lines = ["C %d %d %d" % cfg]
    for b in blocks:
        lines.append("B")
        lines += [str(v) for v in b]
    proc = subprocess.run(
        [str(GEN)],
        input="\n".join(lines) + "\n",
        capture_output=True,
        text=True,
        check=True,
    )
    out = []
    for line in proc.stdout.splitlines():
        if line == "B":
            out.append([])
        else:
            out[-1].append(int(line))
    assert [len(o) for o in out] == [len(b) for b in blocks]
    return out


async def reset_dut(dut, cfg):
    rate, mod, short = cfg
    dut.rst.value = 1
    dut.cfg_code_rate.value = rate
    dut.cfg_modulation.value = mod
    dut.cfg_short.value = short
    dut.s_axis_tvalid.value = 0
    dut.s_axis_tdata.value = 0
    dut.s_axis_tlast.value = 0
    dut.m_axis_tready.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
    dut.rst.value = 0
    await RisingEdge(dut.clk)


async def drive(dut, blocks, rnd):
    """Blocks are framed by TLAST on their last beat, whatever their length."""
    for b in blocks:
        for k, v in enumerate(b):
            if rnd.random() < 0.02:
                dut.s_axis_tvalid.value = 0
                for _ in range(rnd.randint(1, 3)):
                    await RisingEdge(dut.clk)
            dut.s_axis_tdata.value = v & 0xFF
            dut.s_axis_tlast.value = int(k == len(b) - 1)
            dut.s_axis_tvalid.value = 1
            while True:
                await FallingEdge(dut.clk)
                await ReadOnly()
                if dut.s_axis_tready.value == 1:
                    break
            await RisingEdge(dut.clk)
            dut.s_axis_tvalid.value = 0


def s8(v):
    return v - 256 if v >= 128 else v


async def collect(dut, out, rnd):
    held, current = None, []
    while True:
        await FallingEdge(dut.clk)
        ready = int(rnd.random() < 0.75)
        dut.m_axis_tready.value = ready
        await ReadOnly()
        if dut.m_axis_tvalid.value != 1:
            assert held is None, "m_axis_tvalid dropped before the beat was accepted"
            continue
        beat = (s8(int(dut.m_axis_tdata.value)), int(dut.m_axis_tlast.value))
        if held is not None:
            assert beat == held, "m_axis_tdata/tlast changed while stalled"
        if ready:
            current.append(beat[0])
            if beat[1]:
                out.append(current)
                current = []
            held = None
        else:
            held = beat


def random_blocks(rnd, n, count):
    return [[rnd.randint(-128, 127) for _ in range(n)] for _ in range(count)]


async def run_scenario(dut, cfg, blocks, golden, seed):
    await reset_dut(dut, cfg)
    out = []
    task = cocotb.start_soon(collect(dut, out, random.Random(seed + 1)))
    budget = sum(6 * len(b) + 400 for b in blocks)
    await with_timeout(drive(dut, blocks, random.Random(seed)), budget * 10, "ns")
    for _ in range(6 * ninner(cfg[2]) + 400):
        await RisingEdge(dut.clk)
        if len(out) >= len(golden):
            break
    for _ in range(20):
        await RisingEdge(dut.clk)
    task.kill()
    assert len(out) == len(golden), f"{len(out)} blocks out, expected {len(golden)}"
    for b, (got, exp) in enumerate(zip(out, golden)):
        assert len(got) == len(exp), f"block {b}: {len(got)} LLRs, expected {len(exp)}"
        bad = [k for k in range(len(exp)) if got[k] != exp[k]]
        assert not bad, (
            f"{cfg} block {b}: {len(bad)} LLRs differ, first at codeword bit {bad[0]}: "
            f"expected {exp[bad[0]]}, got {got[bad[0]]}"
        )


@cocotb.test(timeout_time=3600000, timeout_unit="ms")
async def every_mode_class(dut):
    """Bit-exact on the representative configurations (all 120 with
    HDL_FULL=1); two FEC Blocks on 16200-bit codes."""
    clock = cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    configs = all_configs() if os.environ.get("HDL_FULL") == "1" else CONFIGS
    for i, cfg in enumerate(configs):
        rnd = random.Random(0xB17 + 97 * i)
        blocks = random_blocks(rnd, ninner(cfg[2]), 2 if cfg[2] else 1)
        await run_scenario(dut, cfg, blocks, run_golden(cfg, blocks), i)
        assert dut.cfg_invalid.value == 0 and dut.block_length_error.value == 0
        dut._log.info("config %s ok", cfg)
    clock.kill()


@cocotb.test(timeout_time=600000, timeout_unit="ms")
async def wrong_length_blocks_dropped(dut):
    """A short block and a long one are discarded whole and flagged; the
    blocks after them come out bit-exact."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    cfg = (7, 1, 1)  # 16K 16QAM 9/15
    n = ninner(1)
    rnd = random.Random(0x1E7)
    good = random_blocks(rnd, n, 2)
    blocks = [
        random_blocks(rnd, n - 1, 1)[0],
        good[0],
        random_blocks(rnd, n + 7, 1)[0],
        good[1],
    ]
    await run_scenario(dut, cfg, blocks, run_golden(cfg, good), 3)
    assert dut.block_length_error.value == 1
    assert dut.cfg_invalid.value == 0


@cocotb.test(timeout_time=60000, timeout_unit="ms")
async def undefined_configs_discard(dut):
    """Rate 12, modulation 12 and a 16200-bit code with 1024QAM are flagged
    and every beat is accepted and discarded."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    rnd = random.Random(0xBAD)
    for cfg in [(12, 0, 0), (0, 12, 1), (3, 4, 1)]:
        await run_scenario(dut, cfg, random_blocks(rnd, 3000, 1), [], 7)
        assert dut.cfg_invalid.value == 1


@cocotb.test(timeout_time=600000, timeout_unit="ms")
async def reset_mid_block(dut):
    """A reset while a FEC Block is half in, and one while it is half out,
    leave no trace."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    cfg = (9, 2, 1)  # 16K 64QAM 11/15
    n = ninner(1)
    rnd = random.Random(0x5E7)
    for cycles in (n // 2, n + 2 * n):
        await reset_dut(dut, cfg)
        dut.m_axis_tready.value = 1
        task = cocotb.start_soon(drive(dut, random_blocks(rnd, n, 1), rnd))
        for _ in range(cycles):
            await RisingEdge(dut.clk)
        task.kill()
    blocks = random_blocks(rnd, n, 1)
    await run_scenario(dut, cfg, blocks, run_golden(cfg, blocks), 11)
