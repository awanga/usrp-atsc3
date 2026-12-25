# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
"""cocotb testbench for hdl/rtl/ofdm/time_deinterleaver.v (with
cti_deinterleaver.v and cell_deinterleaver.v)

Bit-exact comparison against the real golden model
(lib/framing/plp_time_deinterleaver.h, the code PlpDecoder runs) via the
hdl/sim/golden/time_deinterleaver_gen CLI: every cell out, its TUSER
(first of a FEC Block) and TLAST (last of one), and the resync count.

Stimulus: a PLP's FEC Blocks of numbered cells (index in the low 32 bits,
random high bits) through transmitter models written from A/322 7.1.4.1
(CTI), 7.1.5.2 (Cell Interleaver) and 7.1.5.4 (TBI), with the L1-Detail
fields computed by the 9.3 definitions. Each scenario first checks that
the golden output is the transmitted FEC Blocks in order (or the intended
subset), so a stimulus that does not exercise its path fails before the
RTL is compared.

Covers: no time interleaving (a 0x7fff Subframe skipped, then alignment
that carries on); CTI across Subframes, a restart after a missed Subframe
(the block in progress abandoned), an impossible FEC Block start (C < 0,
flagged) and the full Table 9.26 depth of 512 rows; HTI without and with
the Cell Interleaver over two Subframes, a begin that abandons a TI Block,
inconsistent signalling (a TI Block larger than N_FEC_TI_MAX, TI Blocks
with no FEC Block), a TI Block over the RTL's capacity (flagged, skipped),
and an invalid configuration. The input is driven with random valid gaps
and the output with random ready backpressure.

Run via test_runner.py (pytest), not directly.
"""

import collections
import random
import subprocess
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge, with_timeout

REPO_ROOT = Path(__file__).resolve().parents[3]
TIME_DEINTERLEAVER_GEN = (
    REPO_ROOT / "build-fxp" / "hdl" / "sim" / "golden" / "time_deinterleaver_gen"
)

MODE_NONE, MODE_CTI, MODE_HTI = 0, 1, 2
MAX_TI_CELLS = 131072  # the RTL parameter default


# Transmitter models -------------------------------------------------------


class SpecCti:
    """7.1.4.1: line k delays k visits; None is the initial content."""

    def __init__(self, rows):
        self.lines = [collections.deque([None] * k) for k in range(rows)]
        self.row = 0

    def push(self, g):
        line = self.lines[self.row]
        out = g
        if line:
            out = line.pop()
            line.appendleft(g)
        self.row = (self.row + 1) % len(self.lines)
        return out


def spec_tbi(d, nr, nc, nfec):
    """7.1.5.4: written column-wise (virtual columns first), read
    diagonal-wise, virtual cells skipped."""
    diff = nc - nfec
    mem = [[None] * nc for _ in range(nr)]
    for r in range(nfec):
        for q in range(nr):
            mem[q][diff + r] = d[r * nr + q]
    out = []
    for i in range(nr * nc):
        ri = i % nr
        ci = (ri % nc + i // nr) % nc
        if nr * ci + ri >= diff * nr:
            out.append(mem[ri][ci])
    return out


CELL_TAPS = {
    11: (0, 3),
    12: (0, 2),
    13: (0, 1, 4, 6),
    14: (0, 1, 4, 5, 9, 11),
    15: (0, 1, 2, 12),
}


def cell_l0(n):
    """7.1.5.2: L_0(q), q < Ncells."""
    nd = (n - 1).bit_length()
    bits = nd - 1
    s, out = 0, []
    for i in range(1 << nd):
        if i == 2:
            s = 1
        elif i > 2:
            fb = 0
            for t in CELL_TAPS[nd]:
                fb ^= (s >> t) & 1
            s = (s >> 1) | (fb << (bits - 1))
        v = ((i % 2) << bits) | s
        if v < n:
            out.append(v)
    return out


def cell_shifts(n, count):
    """7.1.5.2: P(r), r < count (bit reversal of a counter, values >= Ncells
    skipped)."""
    nd = (n - 1).bit_length()
    out, k = [], 0
    while len(out) < count:
        p = int(format(k, f"0{nd}b")[::-1], 2)
        k += 1
        if p < n:
            out.append(p)
    return out


def cell_interleave(g, r, l0, shifts):
    n = len(g)
    return [g[(l0[q] + shifts[r]) % n] for q in range(n)]


# Golden model -------------------------------------------------------------


def begin(fbs=0, cfbs=0, row=0, nti=0, fec_max=0, nfec=0, cil=0):
    return ("B", (fbs, cfbs, row, nti, fec_max, nfec, cil))


def run_golden(mode, block_cells, rows, events):
    if not TIME_DEINTERLEAVER_GEN.exists():
        raise FileNotFoundError(
            f"{TIME_DEINTERLEAVER_GEN} not found -- build it first: "
            "cmake --build build-fxp --target time_deinterleaver_gen "
            "(requires -DATSC3_FIXED_POINT=ON -DATSC3_ENABLE_HDL_STUBS=ON)"
        )
    lines = [f"C {mode} {block_cells} {rows}"]
    for kind, v in events:
        lines.append("B " + " ".join(map(str, v)) if kind == "B" else f"{v:016x}")
    proc = subprocess.run(
        [str(TIME_DEINTERLEAVER_GEN)],
        input="\n".join(lines) + "\n",
        capture_output=True,
        text=True,
        check=True,
    )
    out, resyncs, pos = [], None, 0
    for line in proc.stdout.splitlines():
        f = line.split()
        if f[0] == "R":
            resyncs = int(f[1])
            continue
        first = f[1] == "1"
        pos = 0 if first else pos + 1
        out.append((int(f[0], 16), first, pos == block_cells - 1))
    return out, resyncs


def numbered(rnd, indices):
    """Cells carrying their transmit index (None: filler) and random bits."""
    return [
        ((rnd.getrandbits(31) | 1 << 31) << 32) | (0xFFFFFFFF if i is None else i)
        for i in indices
    ]


def indices_of(out):
    return [c & 0xFFFFFFFF for c, _, _ in out]


# DUT drive ----------------------------------------------------------------


async def reset_dut(dut, mode, block_cells, rows):
    dut.rst.value = 1
    dut.cfg_mode.value = mode
    dut.cfg_block_cells.value = block_cells
    dut.cfg_cti_rows.value = rows
    dut.s_begin_tvalid.value = 0
    dut.s_axis_tvalid.value = 0
    dut.s_axis_tdata.value = 0
    dut.s_axis_tlast.value = 0
    dut.m_axis_tready.value = 0
    for name in (
        "fec_block_start",
        "cti_fec_block_start",
        "cti_start_row",
        "hti_num_ti_blocks",
        "hti_num_fec_blocks_max",
        "hti_num_fec_blocks",
        "hti_cell_interleaver",
    ):
        getattr(dut, f"begin_{name}").value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
    dut.rst.value = 0
    await RisingEdge(dut.clk)


async def handshake(dut, valid, ready):
    """Hold valid until the coming rising edge sees ready: sampled once the
    falling edge's writes (the collector's m_axis_tready, which TREADY can
    follow combinationally) have settled."""
    valid.value = 1
    while True:
        await FallingEdge(dut.clk)
        await ReadOnly()
        if ready.value == 1:
            break
    await RisingEdge(dut.clk)
    valid.value = 0


async def drive(dut, events, rnd):
    for kind, v in events:
        if rnd.random() < 0.03:
            for _ in range(rnd.randint(1, 3)):
                await RisingEdge(dut.clk)
        if kind == "B":
            fbs, cfbs, row, nti, fec_max, nfec, cil = v
            dut.begin_fec_block_start.value = fbs
            dut.begin_cti_fec_block_start.value = cfbs
            dut.begin_cti_start_row.value = row
            dut.begin_hti_num_ti_blocks.value = nti
            dut.begin_hti_num_fec_blocks_max.value = fec_max
            dut.begin_hti_num_fec_blocks.value = nfec
            dut.begin_hti_cell_interleaver.value = cil
            await handshake(dut, dut.s_begin_tvalid, dut.s_begin_tready)
            # The fields are only valid with the handshake.
            dut.begin_cti_start_row.value = rnd.getrandbits(11)
            dut.begin_hti_num_fec_blocks.value = rnd.getrandbits(12)
        else:
            dut.s_axis_tdata.value = v
            await handshake(dut, dut.s_axis_tvalid, dut.s_axis_tready)


async def collect(dut, out, rnd):
    held = None
    while True:
        await FallingEdge(dut.clk)
        ready = int(rnd.random() < 0.75)
        dut.m_axis_tready.value = ready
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


async def run_scenario(
    dut, mode, block_cells, rows, events, seed, expected=None, cycles_per_cell=30
):
    """expected: the output to require instead of the golden model's (the
    RTL capacity limit, a configuration the C++ refuses); returns it."""
    if expected is None:
        golden, resyncs = run_golden(mode, block_cells, rows, events)
    else:
        golden = expected
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await reset_dut(dut, mode, block_cells, rows)
    out = []
    task = cocotb.start_soon(collect(dut, out, random.Random(seed + 1)))
    budget = (
        len(events) * cycles_per_cell + 50 * block_cells + 8 * rows * rows + 10000
    ) * 10
    await with_timeout(drive(dut, events, random.Random(seed)), budget, "ns")
    for _ in range(40 * block_cells + 1000):
        await RisingEdge(dut.clk)
        if len(out) >= len(golden):
            break
    for _ in range(50):  # nothing extra may follow
        await RisingEdge(dut.clk)
    task.kill()
    assert len(out) == len(golden), f"{len(out)} cells out, expected {len(golden)}"
    for k, (got, exp) in enumerate(zip(out, golden)):
        assert got == exp, f"cell {k}: expected {exp}, got {got}"
    if expected is None:
        assert (
            int(dut.resyncs.value) == resyncs
        ), f"resyncs {int(dut.resyncs.value)}, golden {resyncs}"
    return golden


def cti_events(rnd, rows, block, tail, nblocks, starts, flush=None):
    """FEC Blocks of numbered cells after tail filler, through the
    transmitter CTI; a begin at each start with the 9.3 fields. The default
    flush is the end-to-end delay, so the last cell out is the last data
    cell."""
    idx = [None] * tail + list(range(nblocks * block))
    idx += [None] * (flush if flush is not None else rows * (rows - 1))
    cti = SpecCti(rows)
    events, sf = [], 0
    cells = numbered(rnd, idx)
    for i, cell in enumerate(cells):
        if sf < len(starts) and i == starts[sf]:
            c = tail - i if i < tail else (block - (i - tail) % block) % block
            if i >= tail + nblocks * block:
                c = 0
            events.append(begin(cfbs=c + rows * ((cti.row + c) % rows), row=cti.row))
            sf += 1
        out = cti.push(cell)
        events.append(("C", 0xDEAD0000FFFFFFFF if out is None else out))
    return events


# Tests --------------------------------------------------------------------


@cocotb.test(timeout_time=60000, timeout_unit="ms")
async def no_ti_aligns_at_fec_block_start(dut):
    """No time interleaving: a 0x7fff Subframe is skipped, FEC Blocks start
    at L1D_plp_fec_block_start and carry on through later Subframes."""
    rnd = random.Random(0xA0)
    block = 97
    events = [begin(fbs=0x7FFF)] + [("C", c) for c in numbered(rnd, [None] * 40)]
    events += [begin(fbs=13)] + [
        ("C", c) for c in numbered(rnd, [None] * 13 + list(range(300)))
    ]
    events += [begin(fbs=5)] + [("C", c) for c in numbered(rnd, range(300, 700))]
    golden = await run_scenario(dut, MODE_NONE, block, 0, events, 1)
    assert indices_of(golden) == list(range(700))


@cocotb.test(timeout_time=60000, timeout_unit="ms")
async def cti_across_subframes(dut):
    """CTI: the commutator carries across three Subframes, no restart."""
    rnd = random.Random(0xC1)
    rows, block, tail = 16, 150, 37
    events = cti_events(rnd, rows, block, tail, 8, [0, 501, 1100])
    golden = await run_scenario(dut, MODE_CTI, block, rows, events, 2)
    assert indices_of(golden) == list(range(8 * block))


@cocotb.test(timeout_time=60000, timeout_unit="ms")
async def cti_restart_after_missed_subframe(dut):
    """A Subframe is lost: the next start row disagrees with the commutator,
    the CTI restarts (resyncs 1) and the FEC Block in progress is abandoned
    (the next cell out has TUSER set)."""
    rnd = random.Random(0xC2)
    rows, block, tail = 16, 150, 37
    s1, s2 = 501, 803
    full = cti_events(rnd, rows, block, tail, 8, [0, s1, s2])
    marks = [k for k, (kind, _) in enumerate(full) if kind == "B"]
    events = full[: marks[1]] + full[marks[2] :]  # Subframe 1 never arrives
    golden, resyncs = run_golden(MODE_CTI, block, rows, events)
    assert resyncs == 1
    firsts = [k for k, (_, f, _) in enumerate(golden) if f]
    assert any(k % block for k in firsts), "no block was abandoned"
    await run_scenario(dut, MODE_CTI, block, rows, events, 3)
    assert int(dut.resyncs.value) == 1


@cocotb.test(timeout_time=60000, timeout_unit="ms")
async def cti_impossible_start_is_skipped(dut):
    """F implying C < 0 (9.3): the Subframe is skipped and flagged; the next
    valid begin starts normally."""
    rnd = random.Random(0xC3)
    rows, block = 8, 40
    bad = [begin(cfbs=1, row=2)] + [("C", c) for c in numbered(rnd, [None] * 100)]
    good = cti_events(rnd, rows, block, 11, 4, [0])
    golden = await run_scenario(dut, MODE_CTI, block, rows, bad + good, 4)
    assert indices_of(golden) == list(range(4 * 40))
    assert dut.signalling_invalid.value == 1


@cocotb.test(timeout_time=600000, timeout_unit="ms")
async def cti_full_depth(dut):
    """Table 9.26 depth code 0: 512 rows, 512 x 511 cells of delay."""
    rnd = random.Random(0xC4)
    rows, block, tail = 512, 2000, 123
    events = cti_events(rnd, rows, block, tail, 3, [0], flush=rows * (rows - 1))
    golden = await run_scenario(dut, MODE_CTI, block, rows, events, 5)
    assert indices_of(golden) == list(range(3 * block))


def hti_events(rnd, block, nti, fec_max, if_blocks, cil, first_index=0):
    """One Subframe's interleaving frame through the transmitter Cell
    Interleaver (optional) and TBI; returns (events, indices sent)."""
    ncols = -(-(fec_max + 1) // nti)
    small, rem = divmod(if_blocks, nti)
    sizes = [small if s < nti - rem else small + 1 for s in range(nti)]
    l0 = cell_l0(block) if cil else None
    index, cells = first_index, []
    for nfec in sizes:
        ti = []
        shifts = cell_shifts(block, nfec) if cil else None
        for r in range(nfec):
            g = list(range(index, index + block))
            index += block
            ti += cell_interleave(g, r, l0, shifts) if cil else g
        cells += spec_tbi(ti, block, ncols, nfec)
    ev = [begin(nti=nti - 1, fec_max=fec_max, nfec=if_blocks - 1, cil=int(cil))]
    return ev + [("C", c) for c in numbered(rnd, cells)], list(
        range(first_index, index)
    )


@cocotb.test(timeout_time=120000, timeout_unit="ms")
async def hti_without_cell_interleaver(dut):
    """Two Subframes, 5 then 3 FEC Blocks in 2 TI Blocks (smaller first),
    N_FEC_TI_MAX = ceil(6 / 2) = 3; cells past the frame are discarded."""
    rnd = random.Random(0xB1)
    block = 211
    e1, i1 = hti_events(rnd, block, 2, 5, 5, False)
    e1 += [("C", c) for c in numbered(rnd, [None] * 30)]
    e2, i2 = hti_events(rnd, block, 2, 5, 3, False, first_index=len(i1))
    golden = await run_scenario(dut, MODE_HTI, block, 0, e1 + e2, 6)
    assert indices_of(golden) == i1 + i2


@cocotb.test(timeout_time=300000, timeout_unit="ms")
async def hti_with_cell_interleaver(dut):
    """The Cell Interleaver ahead of the TBI (Ncells 1350, Nd 11): 3 FEC
    Blocks in 2 TI Blocks; then a begin that abandons a TI Block half in,
    and a full frame after it."""
    rnd = random.Random(0xB2)
    block = 1350
    e1, i1 = hti_events(rnd, block, 2, 3, 3, True)
    e2, _ = hti_events(rnd, block, 1, 1, 2, True, first_index=len(i1))
    e2 = e2[: 1 + block]  # half of the TI Block, then a new Subframe
    e3, i3 = hti_events(rnd, block, 1, 2, 2, True, first_index=len(i1) + 2 * block)
    golden = await run_scenario(dut, MODE_HTI, block, 0, e1 + e2 + e3, 7)
    assert indices_of(golden) == i1 + i3


@cocotb.test(timeout_time=120000, timeout_unit="ms")
async def hti_inconsistent_signalling(dut):
    """A frame of more FEC Blocks than N_FEC_TI_MAX allows (its second TI
    Block is too large: taken and dropped), then N_TI above the FEC Block
    count (a TI Block of no FEC Blocks ends the frame), then a good one."""
    rnd = random.Random(0xB3)
    block = 64
    # if_blocks 5, N_TI 2, N_FEC_TI_MAX ceil(3 / 2) = 2: TI Blocks 2, 3.
    ev = [begin(nti=1, fec_max=2, nfec=4)]
    first, _ = hti_events(rnd, block, 2, 3, 4, False)  # a valid 2-block TI Block
    ev += first[1 : 1 + 2 * block]  # TI Block 0: 2 FEC Blocks, no virtual column
    ev += [("C", c) for c in numbered(rnd, [None] * (3 * block + 10))]
    ev += [begin(nti=3, fec_max=1, nfec=1)] + [
        ("C", c) for c in numbered(rnd, [None] * 50)
    ]
    good, ig = hti_events(rnd, block, 1, 1, 2, False, first_index=1000)
    golden, _ = run_golden(MODE_HTI, block, 0, ev + good)
    assert indices_of(golden)[-len(ig) :] == ig
    assert len(golden) == 2 * block + len(ig), f"{len(golden)} cells"
    await run_scenario(dut, MODE_HTI, block, 0, ev + good, 8)
    assert dut.signalling_invalid.value == 1


@cocotb.test(timeout_time=120000, timeout_unit="ms")
async def hti_over_capacity_is_skipped(dut):
    """N_FEC_TI_MAX x Ncells above MAX_TI_CELLS: the RTL skips the Subframe
    and flags capacity_exceeded (the C++ has no limit); the next Subframe,
    within capacity, decodes."""
    rnd = random.Random(0xB4)
    block = 1000
    big = [begin(nti=0, fec_max=200, nfec=1)] + [
        ("C", c) for c in numbered(rnd, [None] * 300)
    ]
    good, ig = hti_events(rnd, block, 1, 1, 2, False)
    golden, _ = run_golden(MODE_HTI, block, 0, big + good)
    assert (200 + 1) * block > MAX_TI_CELLS
    expected = [g for g in golden if (g[0] & 0xFFFFFFFF) in set(ig)]
    assert indices_of(expected) == ig
    await run_scenario(dut, MODE_HTI, block, 0, big + good, 9, expected=expected)
    assert dut.capacity_exceeded.value == 1
    assert dut.signalling_invalid.value == 0


@cocotb.test(timeout_time=60000, timeout_unit="ms")
async def invalid_configuration_discards(dut):
    """cfg_mode 3: flagged, every begin and cell accepted, nothing out."""
    rnd = random.Random(0xF0)
    events = [begin(fbs=0)] + [("C", c) for c in numbered(rnd, range(300))]
    await run_scenario(dut, 3, 50, 0, events, 10, expected=[])
    assert dut.cfg_invalid.value == 1
