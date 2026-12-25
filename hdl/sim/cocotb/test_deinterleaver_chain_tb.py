# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
"""Integration testbench: freq_deinterleaver -> time_deinterleaver
(tb/deinterleaver_chain_tb.v), one PLP taking every data cell.

Stimulus: numbered cells (each carries its transmit index) after tail
filler, through a transmitter CTI model (test_time_deinterleaver.SpecCti,
from A/322 7.1.4), cut into 8K symbols of 600 data cells, four to a
Subframe, and each symbol frequency-interleaved with the inverse of the
lib permutation for its index l (l restarts at 0 each Subframe, so G
restarts). Two Subframes, the second's begin carrying the 9.3 fields for
where it starts.

Reference: the C++ chain, freq_deinterleaver_gen then
time_deinterleaver_gen (both link the real atsc3_lib), bit-exact on every
output cell with TUSER and TLAST; independently, the cells come out as
transmit indices 0, 1, 2, ... in order, which only holds if both blocks
undo the transmitter. Status checked: link beats equal the cells sent,
resyncs equals the C++ count (0), no config, symbol or signalling flag.

Clock ratio: the source offers one cell per RATIO = 16 clocks (6.25
Mcells/s at the 100 MHz nominal clock, above the data-cell rate of any 6
MHz configuration). The source can wait when the chain backpressures; a
real one cannot, so each cycle a cell was due but not accepted is logged
as a stall. The freq de-interleaver takes no input while it searches
addresses or emits (throughput is budgeted later), so stalls are
expected and reported, not failed.
"""

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge, with_timeout

from test_freq_deinterleaver import run_golden as fdi_golden
from test_time_deinterleaver import cti_events, handshake, indices_of
from test_time_deinterleaver import run_golden as tdi_golden

RATIO = 16
FFT = 8192
CELLS = 600  # data cells per symbol
SYMBOLS = 4  # per Subframe
SUBFRAMES = 2
ROWS = 16
BLOCK = 150
TAIL = 60
NBLOCKS = 30
SF_CELLS = CELLS * SYMBOLS
TOTAL = SF_CELLS * SUBFRAMES
MODE_CTI = 1


def build(seed):
    """-> (freq symbols [(l, cells)], begins [(cfbs, row)], time events)."""
    rnd = random.Random(seed)
    flush = TOTAL - TAIL - NBLOCKS * BLOCK
    assert flush == ROWS * (ROWS - 1)  # the last cell out is the last data cell
    events = cti_events(
        rnd, ROWS, BLOCK, TAIL, NBLOCKS, [k * SF_CELLS for k in range(SUBFRAMES)], flush
    )
    begins = [v for kind, v in events if kind == "B"]
    stream = [v for kind, v in events if kind == "C"]
    assert len(begins) == SUBFRAMES and len(stream) == TOTAL
    # out[p] = in[perm[p]] for symbol l: invert it so the receiver gets
    # the stream back.
    perms = fdi_golden(FFT, [(sym, list(range(CELLS))) for sym in range(SYMBOLS)])
    symbols = []
    for n in range(SUBFRAMES * SYMBOLS):
        sym = n % SYMBOLS
        want = stream[n * CELLS : (n + 1) * CELLS]
        cells = [0] * CELLS
        for p, src in enumerate(perms[sym]):
            cells[src] = want[p]
        symbols.append((sym, cells))
    return symbols, [(b[1], b[2]) for b in begins], events


async def reset_dut(dut):
    dut.rst.value = 1
    dut.cfg_fft_size.value = FFT
    dut.cfg_mode.value = MODE_CTI
    dut.cfg_block_cells.value = BLOCK
    dut.cfg_cti_rows.value = ROWS
    dut.cfg_sf_cells.value = SF_CELLS
    dut.s_axis_tvalid.value = 0
    dut.s_axis_tdata.value = 0
    dut.s_axis_tlast.value = 0
    dut.s_axis_tuser.value = 0
    dut.s_begin_tvalid.value = 0
    dut.begin_cti_fec_block_start.value = 0
    dut.begin_cti_start_row.value = 0
    dut.m_axis_tready.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
    dut.rst.value = 0
    await RisingEdge(dut.clk)


async def source(dut, symbols, stats):
    """One cell offered per RATIO clocks; a due cell not yet taken stalls."""
    for sym, cells in symbols:
        for k, c in enumerate(cells):
            dut.s_axis_tdata.value = c
            dut.s_axis_tuser.value = (sym << 16) | len(cells)
            dut.s_axis_tlast.value = int(k == len(cells) - 1)
            dut.s_axis_tvalid.value = 1
            waited = 0
            while True:
                await FallingEdge(dut.clk)
                await ReadOnly()
                if dut.s_axis_tready.value == 1:
                    break
                waited += 1
            await RisingEdge(dut.clk)
            dut.s_axis_tvalid.value = 0
            stats["stalls"] += max(0, waited + 1 - RATIO)
            for _ in range(max(0, RATIO - 1 - waited)):
                await RisingEdge(dut.clk)


async def begins(dut, fields):
    for cfbs, row in fields:
        dut.begin_cti_fec_block_start.value = cfbs
        dut.begin_cti_start_row.value = row
        await handshake(dut, dut.s_begin_tvalid, dut.s_begin_tready)
        dut.begin_cti_fec_block_start.value = 0x3FFFFF  # valid only with the handshake
        dut.begin_cti_start_row.value = 0x7FF


async def collect(dut, out, rnd):
    held = None
    while True:
        await FallingEdge(dut.clk)
        ready = int(rnd.random() < 0.8)
        dut.m_axis_tready.value = ready
        await ReadOnly()
        if dut.m_axis_tvalid.value != 1:
            assert held is None, "m_axis_tvalid dropped before the beat was accepted"
            continue
        beat = (
            int(dut.m_axis_tdata.value),
            bool(dut.m_axis_tuser.value),
            bool(dut.m_axis_tlast.value),
        )
        if held is not None:
            assert beat == held, "m_axis_tdata/tuser/tlast changed while stalled"
        if ready:
            out.append(beat)
            held = None
        else:
            held = beat


@cocotb.test(timeout_time=600000, timeout_unit="ms")
async def cti_plp_over_two_subframes(dut):
    symbols, fields, events = build(0xD1C4)

    # Reference chain, and the spec check on it.
    fdi_out = fdi_golden(FFT, symbols)
    link = [c for cells in fdi_out for c in cells]
    assert link == [v for kind, v in events if kind == "C"], "stimulus does not invert"
    golden, resyncs = tdi_golden(MODE_CTI, BLOCK, ROWS, events)
    assert indices_of(golden) == list(range(NBLOCKS * BLOCK))

    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await reset_dut(dut)
    out, stats = [], {"stalls": 0}
    cocotb.start_soon(collect(dut, out, random.Random(7)))
    cocotb.start_soon(begins(dut, fields))
    budget = TOTAL * (RATIO + 8) + SUBFRAMES * SYMBOLS * 4 * FFT + 20000
    await with_timeout(source(dut, symbols, stats), budget * 10, "ns")
    for _ in range(20000):
        await RisingEdge(dut.clk)
        if len(out) >= len(golden):
            break
    for _ in range(50):
        await RisingEdge(dut.clk)

    dut._log.info("source stalls: %d cycles over %d cells", stats["stalls"], TOTAL)
    assert len(out) == len(golden), f"{len(out)} cells out, expected {len(golden)}"
    for k, (got, exp) in enumerate(zip(out, golden)):
        assert got == exp, f"cell {k}: expected {exp}, got {got}"
    assert int(dut.link_beats.value) == TOTAL
    assert int(dut.resyncs.value) == resyncs == 0
    for flag in (
        "fdi_fft_size_invalid",
        "fdi_symbol_invalid",
        "tdi_cfg_invalid",
        "signalling_invalid",
        "capacity_exceeded",
    ):
        assert int(getattr(dut, flag).value) == 0, f"{flag} raised"
