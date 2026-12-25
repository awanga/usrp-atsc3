# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
"""cocotb testbench for hdl/rtl/ofdm/cell_deinterleaver.v

Bit-exact comparison against the real golden model
(lib/ofdm/cell_deinterleaver.cc) via the hdl/sim/golden/cell_deinterleaver_gen
CLI, on random 64-bit payloads, so every cell's destination is checked.

Covers a Table 6.14 FEC Block size for each Nd (1350: 16K at 4096QAM, Nd
11; 4050: 16K 16QAM, 12; 8100: 16K QPSK, 13; 16200: 64K 16QAM, 14; 32400:
64K QPSK, 15), each over TI Blocks of several FEC Blocks (P(r) stepping,
then restarting at r = 0 on TUSER), an Ncells no FEC Block has (1024, Nd
10: flagged, cells pass straight through with their TLAST) and a reset
mid-block. The input is driven with random valid gaps and the output with
random ready backpressure; TLAST and the hold rule are checked on every
output beat.

Run via test_runner.py (pytest), not directly.
"""

import random
import subprocess
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge, with_timeout

REPO_ROOT = Path(__file__).resolve().parents[3]
CELL_DEINTERLEAVER_GEN = (
    REPO_ROOT / "build-fxp" / "hdl" / "sim" / "golden" / "cell_deinterleaver_gen"
)


def run_golden(n, blocks):
    """blocks: [(first_of_ti_block, [payload] * n)] -> [[payload] * n]."""
    if not CELL_DEINTERLEAVER_GEN.exists():
        raise FileNotFoundError(
            f"{CELL_DEINTERLEAVER_GEN} not found -- build it first: "
            "cmake --build build-fxp --target cell_deinterleaver_gen "
            "(requires -DATSC3_FIXED_POINT=ON -DATSC3_ENABLE_HDL_STUBS=ON)"
        )
    lines = [f"C {n}"]
    for first, cells in blocks:
        lines.append("T" if first else "N")
        lines += [f"{c:016x}" for c in cells]
    proc = subprocess.run(
        [str(CELL_DEINTERLEAVER_GEN)],
        input="\n".join(lines) + "\n",
        capture_output=True,
        text=True,
        check=True,
    )
    out = []
    for line in proc.stdout.splitlines():
        if line.startswith("B "):
            out.append([])
        else:
            out[-1].append(int(line, 16))
    assert [len(o) for o in out] == [len(c) for _, c in blocks]
    return out


async def reset_dut(dut, n):
    dut.rst.value = 1
    dut.cfg_num_cells.value = n
    dut.s_axis_tvalid.value = 0
    dut.s_axis_tdata.value = 0
    dut.s_axis_tlast.value = 0
    dut.s_axis_tuser.value = 0
    dut.m_axis_tready.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
    dut.rst.value = 0
    await RisingEdge(dut.clk)


async def drive(dut, blocks, rnd):
    for first, cells in blocks:
        for k, c in enumerate(cells):
            if rnd.random() < 0.03:
                dut.s_axis_tvalid.value = 0
                for _ in range(rnd.randint(1, 3)):
                    await RisingEdge(dut.clk)
            dut.s_axis_tdata.value = c
            dut.s_axis_tuser.value = int(first)
            dut.s_axis_tlast.value = int(k == len(cells) - 1)
            dut.s_axis_tvalid.value = 1
            while True:
                await FallingEdge(dut.clk)
                await ReadOnly()  # TREADY follows m_axis_tready when bypassed
                if dut.s_axis_tready.value == 1:
                    break
            await RisingEdge(dut.clk)
            dut.s_axis_tvalid.value = 0


async def collect(dut, out, rnd):
    held, current = None, []
    while True:
        await FallingEdge(dut.clk)
        ready = int(rnd.random() < 0.7)
        dut.m_axis_tready.value = ready
        await ReadOnly()
        if dut.m_axis_tvalid.value != 1:
            assert held is None, "m_axis_tvalid dropped before the beat was accepted"
            continue
        beat = (int(dut.m_axis_tdata.value), int(dut.m_axis_tlast.value))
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


def ti_blocks(rnd, n, sizes):
    """FEC Blocks of TI Blocks of the given sizes, payloads random."""
    return [
        (r == 0, [rnd.getrandbits(64) for _ in range(n)])
        for nfec in sizes
        for r in range(nfec)
    ]


async def run_scenario(dut, n, blocks, seed, golden=None, start_clock=True):
    if golden is None:
        golden = run_golden(n, blocks)
    if start_clock:
        cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await reset_dut(dut, n)
    out = []
    task = cocotb.start_soon(collect(dut, out, random.Random(seed + 1)))
    cycles = len(blocks) * (40000 + 8 * n)
    await with_timeout(drive(dut, blocks, random.Random(seed)), cycles * 10, "ns")
    for _ in range(40000 + 8 * n):
        await RisingEdge(dut.clk)
        if len(out) >= len(golden):
            break
    for _ in range(20):
        await RisingEdge(dut.clk)
    task.kill()
    assert len(out) == len(golden), f"{len(out)} blocks out, expected {len(golden)}"
    for b, (got, exp) in enumerate(zip(out, golden)):
        assert len(got) == len(exp), f"block {b}: {len(got)} cells, expected {len(exp)}"
        for q, (g, e) in enumerate(zip(got, exp)):
            assert g == e, f"block {b} cell {q}: expected {e:016x}, got {g:016x}"


@cocotb.test(timeout_time=600000, timeout_unit="ms")
async def every_nd(dut):
    """One Table 6.14 size per Nd 11..15, each over TI Blocks of 3 and 2
    FEC Blocks (P(r) steps, then restarts on TUSER)."""
    clock = cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for seed, n in enumerate([1350, 4050, 8100, 16200, 32400]):
        rnd = random.Random(0xCE11 + n)
        sizes = [3, 2] if n <= 8100 else [2, 1]
        await run_scenario(dut, n, ti_blocks(rnd, n, sizes), seed, start_clock=False)
        dut._log.info("Ncells %d ok", n)
    clock.kill()


@cocotb.test(timeout_time=60000, timeout_unit="ms")
async def invalid_size_passes_through(dut):
    """Ncells 1024 needs Nd 10, outside the interleaver: flagged, and the
    cells pass straight through, TLAST included."""
    rnd = random.Random(0x400)
    n = 1024
    blocks = ti_blocks(rnd, n, [2])
    await run_scenario(dut, n, blocks, 9, golden=[c for _, c in blocks])
    assert dut.cfg_num_cells_invalid.value == 1


@cocotb.test(timeout_time=60000, timeout_unit="ms")
async def reset_mid_block(dut):
    """A reset while a FEC Block is half in leaves no trace."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    rnd = random.Random(0x5E7)
    n = 2700  # 16K 64QAM, Nd 12
    await reset_dut(dut, n)
    dut.m_axis_tready.value = 1
    task = cocotb.start_soon(drive(dut, ti_blocks(rnd, n, [1]), rnd))
    for _ in range(3000):
        await RisingEdge(dut.clk)
    task.kill()
    await run_scenario(dut, n, ti_blocks(rnd, n, [2]), 10, start_clock=False)
    assert dut.cfg_num_cells_invalid.value == 0
