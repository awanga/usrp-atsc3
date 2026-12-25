# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
"""cocotb testbench for hdl/rtl/ofdm/freq_deinterleaver.v

Bit-exact comparison against the real golden model
(lib/ofdm/freq_deinterleaver.cc) via the hdl/sim/golden/freq_deinterleaver_gen
CLI, on random 64-bit payloads, so every cell's destination is checked.

Covers each FFT size with even and odd symbols (separate wirings at 8K and
16K; at 32K, even symbols gather and odd ones scatter), symbol indices that
step, jump ahead (several G_k steps) and go back (G restarts), full,
typical and tiny symbols, symbols with no cells or more cells than the FFT
size (dropped, flagged), an invalid FFT size (8K, flagged), and a reset
mid-symbol. The input is driven with random valid gaps and the output with
random ready backpressure; TLAST and the hold rule are checked on every
output beat.

Run via test_runner.py (pytest), not directly.
"""

import random
import subprocess
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge, with_timeout

REPO_ROOT = Path(__file__).resolve().parents[3]
FREQ_DEINTERLEAVER_GEN = (
    REPO_ROOT / "build-fxp" / "hdl" / "sim" / "golden" / "freq_deinterleaver_gen"
)

FFT_8K, FFT_16K, FFT_32K = 8192, 16384, 32768
CYCLES_PER_SYMBOL = 4 * FFT_32K  # Mmax candidates plus up to 3 per cell


def run_golden(fft_size, symbols):
    """symbols: [(l, [payload, ...])] -> [[payload, ...]] per symbol."""
    if not FREQ_DEINTERLEAVER_GEN.exists():
        raise FileNotFoundError(
            f"{FREQ_DEINTERLEAVER_GEN} not found -- build it first: "
            "cmake --build build-fxp --target freq_deinterleaver_gen "
            "(requires -DATSC3_FIXED_POINT=ON -DATSC3_ENABLE_HDL_STUBS=ON)"
        )
    lines = [f"C {fft_size}"]
    for sym, cells in symbols:
        lines.append(f"S {sym} {len(cells)}")
        lines += [f"{c:016x}" for c in cells]
    proc = subprocess.run(
        [str(FREQ_DEINTERLEAVER_GEN)],
        input="\n".join(lines) + "\n",
        capture_output=True,
        text=True,
        check=True,
    )
    out = []
    for line in proc.stdout.splitlines():
        if line.startswith("S "):
            out.append([])
        else:
            out[-1].append(int(line, 16))
    assert [len(o) for o in out] == [len(c) for _, c in symbols]
    return out


def payloads(rnd, n):
    return [rnd.getrandbits(64) for _ in range(n)]


async def reset_dut(dut, fft_size):
    dut.rst.value = 1
    dut.cfg_fft_size.value = fft_size
    dut.s_axis_tvalid.value = 0
    dut.s_axis_tdata.value = 0
    dut.s_axis_tlast.value = 0
    dut.s_axis_tuser.value = 0
    dut.m_axis_tready.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
    dut.rst.value = 0
    await RisingEdge(dut.clk)


async def drive(dut, symbols, rnd):
    """symbols: [(l, num_cells field, [payload, ...])]; TUSER and TLAST are
    driven on every beat of a symbol (TLAST on its last)."""
    for sym, n, cells in symbols:
        for k, c in enumerate(cells):
            if rnd.random() < 0.05:
                dut.s_axis_tvalid.value = 0
                for _ in range(rnd.randint(1, 3)):
                    await RisingEdge(dut.clk)
            dut.s_axis_tdata.value = c
            dut.s_axis_tuser.value = ((sym & 0xFFFF) << 16) | (n & 0xFFFF)
            dut.s_axis_tlast.value = int(k == len(cells) - 1)
            dut.s_axis_tvalid.value = 1
            while True:
                await FallingEdge(dut.clk)
                if dut.s_axis_tready.value == 1:
                    break
            await RisingEdge(dut.clk)  # handshake edge
            dut.s_axis_tvalid.value = 0


async def collect(dut, out, rnd):
    """out: list of symbols, each a list of payloads, closed by TLAST."""
    held = None
    current = []
    while True:
        await FallingEdge(dut.clk)
        ready = int(rnd.random() < 0.7)
        dut.m_axis_tready.value = ready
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


async def run_scenario(dut, fft_size, symbols, seed, golden_fft=None, start_clock=True):
    """symbols: [(l, [payload, ...])] for valid symbols, or (l, n_field,
    [payload, ...]) for a symbol whose num_cells field is n_field (an
    invalid one the RTL must drop)."""
    norm = [s if len(s) == 3 else (s[0], len(s[1]), s[1]) for s in symbols]
    valid = [
        (sym, c)
        for sym, n, c in norm
        if 0 < n <= (golden_fft or fft_size) and n == len(c)
    ]
    golden = run_golden(golden_fft or fft_size, valid)
    if start_clock:
        cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await reset_dut(dut, fft_size)
    out = []
    task = cocotb.start_soon(collect(dut, out, random.Random(seed + 1)))
    budget = (len(norm) + 1) * CYCLES_PER_SYMBOL * 10 * 2
    await with_timeout(drive(dut, norm, random.Random(seed)), budget, "ns")
    for _ in range(CYCLES_PER_SYMBOL * 2):
        await RisingEdge(dut.clk)
        if len(out) >= len(golden):
            break
    for _ in range(20):  # nothing extra may follow
        await RisingEdge(dut.clk)
    task.kill()
    assert len(out) == len(golden), f"{len(out)} symbols out, expected {len(golden)}"
    for s, (got, exp) in enumerate(zip(out, golden)):
        assert len(got) == len(
            exp
        ), f"symbol {s}: {len(got)} cells, expected {len(exp)}"
        for p, (g, e) in enumerate(zip(got, exp)):
            assert g == e, f"symbol {s} cell {p}: expected {e:016x}, got {g:016x}"
    return golden


def mixed_symbols(rnd, fft_size, ls):
    """A full symbol, then typical data-symbol sizes."""
    sizes = [fft_size] + [rnd.randint(fft_size * 3 // 4, fft_size - 1) for _ in ls[1:]]
    return [(sym, payloads(rnd, n)) for sym, n in zip(ls, sizes)]


@cocotb.test(timeout_time=60000, timeout_unit="ms")
async def size_8k(dut):
    """8K: even and odd wirings, G stepping across symbols 0-3."""
    rnd = random.Random(0x8)
    await run_scenario(dut, FFT_8K, mixed_symbols(rnd, FFT_8K, [0, 1, 2, 3]), 1)


@cocotb.test(timeout_time=60000, timeout_unit="ms")
async def size_16k(dut):
    """16K: even and odd wirings, G stepping across symbols 0-3."""
    rnd = random.Random(0x16)
    await run_scenario(dut, FFT_16K, mixed_symbols(rnd, FFT_16K, [0, 1, 2, 3]), 2)


@cocotb.test(timeout_time=60000, timeout_unit="ms")
async def size_32k(dut):
    """32K: even symbols gather (a[H(p)] = x[p]), odd ones scatter."""
    rnd = random.Random(0x32)
    await run_scenario(dut, FFT_32K, mixed_symbols(rnd, FFT_32K, [0, 1, 2, 3]), 3)


@cocotb.test(timeout_time=60000, timeout_unit="ms")
async def index_jumps_and_restarts(dut):
    """l jumps ahead several G steps, goes back (G restarts from k = 0),
    and repeats; tiny symbols of 1 and 2 cells pass too."""
    rnd = random.Random(0x1D)
    ls = [5, 6, 2, 41, 41, 0, 9]
    sizes = [7000, 6500, 1, 2, 8192, 3000, 5000]
    await run_scenario(
        dut, FFT_8K, [(sym, payloads(rnd, n)) for sym, n in zip(ls, sizes)], 4
    )


@cocotb.test(timeout_time=60000, timeout_unit="ms")
async def invalid_symbols_are_dropped(dut):
    """num_cells 0 and num_cells above the FFT size: dropped through TLAST,
    symbol_invalid set; the symbols around them are unaffected."""
    rnd = random.Random(0xBAD)
    symbols = [
        (0, payloads(rnd, 5000)),
        (1, 0, payloads(rnd, 3)),
        (1, FFT_8K + 1, payloads(rnd, 4)),
        (1, payloads(rnd, 6000)),
    ]
    await run_scenario(dut, FFT_8K, symbols, 5)
    assert dut.symbol_invalid.value == 1
    assert dut.cfg_fft_size_invalid.value == 0


@cocotb.test(timeout_time=60000, timeout_unit="ms")
async def invalid_fft_size_uses_8k(dut):
    """cfg_fft_size 4096 is not in Table 7.11: flagged, 8K used."""
    rnd = random.Random(0x4096)
    await run_scenario(
        dut,
        4096,
        [(0, payloads(rnd, 7000)), (1, payloads(rnd, 7100))],
        6,
        golden_fft=FFT_8K,
    )
    assert dut.cfg_fft_size_invalid.value == 1
    assert dut.symbol_invalid.value == 0


@cocotb.test(timeout_time=60000, timeout_unit="ms")
async def reset_mid_symbol(dut):
    """A reset while a symbol is half in leaves no trace: the next run
    matches the golden model from a fresh start."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    rnd = random.Random(0x5E7)
    await reset_dut(dut, FFT_16K)
    dut.m_axis_tready.value = 1
    partial = [(3, FFT_16K, payloads(rnd, 4000))]
    task = cocotb.start_soon(drive(dut, partial, rnd))
    for _ in range(9000):
        await RisingEdge(dut.clk)
    task.kill()
    await run_scenario(
        dut, FFT_16K, mixed_symbols(rnd, FFT_16K, [0, 1]), 7, start_clock=False
    )
