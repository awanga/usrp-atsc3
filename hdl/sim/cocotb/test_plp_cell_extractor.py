# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
"""cocotb testbench for hdl/rtl/framing/plp_cell_extractor.v

The expected output is A/322 Section 9.3's definition, not the RTL's: a
non-dispersed PLP's cells in a Subframe are the data cells L1D_plp_start
.. L1D_plp_start + L1D_plp_size - 1, indexed from 0 (lib
FrameReceiver::route() does the same). The bench checks the whole event
order: each Subframe holding the PLP gives its m_begin (payload unchanged)
before its first cell, then exactly the range, TLAST on its last cell.

Covers random ranges, a PLP absent from a Subframe (no m_begin, nothing
out), size 0, a range running past the Subframe's end (cells cut short,
no TLAST, subframe_short), a range ending exactly on the last cell, cells
before the first begin, and a reset mid-Subframe, under random valid gaps
and random ready on both outputs. The hold rule is checked on every beat.

Run via test_runner.py (pytest), not directly.
"""

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge, with_timeout

PAYLOAD_W = 16  # BEGIN_W the runner builds with


async def reset_dut(dut):
    dut.rst.value = 1
    dut.s_begin_tvalid.value = 0
    dut.begin_plp_present.value = 0
    dut.begin_plp_start.value = 0
    dut.begin_plp_size.value = 0
    dut.begin_payload.value = 0
    dut.s_axis_tvalid.value = 0
    dut.s_axis_tdata.value = 0
    dut.s_axis_tlast.value = 0
    dut.m_axis_tready.value = 0
    dut.m_begin_tready.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
    dut.rst.value = 0
    await RisingEdge(dut.clk)


async def handshake(dut, valid, ready):
    valid.value = 1
    while True:
        await FallingEdge(dut.clk)
        await ReadOnly()
        if ready.value == 1:
            break
    await RisingEdge(dut.clk)
    valid.value = 0


async def drive(dut, stream, rnd):
    """stream: ('B', present, start, size, payload) or ('C', [cells])."""
    for item in stream:
        if item[0] == "B":
            _, present, start, size, payload = item
            dut.begin_plp_present.value = present
            dut.begin_plp_start.value = start
            dut.begin_plp_size.value = size
            dut.begin_payload.value = payload
            await handshake(dut, dut.s_begin_tvalid, dut.s_begin_tready)
            # The fields are only valid on the handshake.
            dut.begin_plp_start.value = rnd.getrandbits(24)
            dut.begin_plp_size.value = rnd.getrandbits(24)
            dut.begin_payload.value = rnd.getrandbits(PAYLOAD_W)
            continue
        for c in item[1]:
            if rnd.random() < 0.05:
                for _ in range(rnd.randint(1, 3)):
                    await RisingEdge(dut.clk)
            dut.s_axis_tdata.value = c
            dut.s_axis_tlast.value = rnd.getrandbits(1)  # unused by the block
            await handshake(dut, dut.s_axis_tvalid, dut.s_axis_tready)


async def collect(dut, events, rnd):
    held_c = held_b = None
    while True:
        await FallingEdge(dut.clk)
        ready_c = int(rnd.random() < 0.7)
        ready_b = int(rnd.random() < 0.5)
        dut.m_axis_tready.value = ready_c
        dut.m_begin_tready.value = ready_b
        await ReadOnly()
        if dut.m_begin_tvalid.value == 1:
            b = int(dut.m_begin_payload.value)
            if held_b is not None:
                assert b == held_b, "m_begin_payload changed while stalled"
            if ready_b:
                events.append(("B", b))
                held_b = None
            else:
                held_b = b
        else:
            assert held_b is None, "m_begin_tvalid dropped before it was accepted"
        if dut.m_axis_tvalid.value == 1:
            beat = (int(dut.m_axis_tdata.value), int(dut.m_axis_tlast.value))
            if held_c is not None:
                assert beat == held_c, "m_axis_tdata/tlast changed while stalled"
            if ready_c:
                events.append(("C",) + beat)
                held_c = None
            else:
                held_c = beat
        else:
            assert held_c is None, "m_axis_tvalid dropped before the beat was accepted"


def expected(stream):
    """The spec model: events and whether subframe_short ends set."""
    events, short = [], False
    open_range = None  # (present, start, size, cells seen)
    for item in stream:
        if item[0] == "B":
            if (
                open_range
                and open_range[0]
                and open_range[3] < open_range[1] + open_range[2]
            ):
                short = True
            _, present, start, size, payload = item
            if present:
                events.append(("B", payload))
            open_range = [present, start, size, 0]
            continue
        for c in item[1]:
            if open_range is None:
                continue
            present, start, size, i = open_range
            if present and start <= i < start + size:
                events.append(("C", c, int(i == start + size - 1)))
            open_range[3] = i + 1
    return events, short


def subframes(rnd, count):
    stream = [
        ("C", [rnd.getrandbits(64) for _ in range(rnd.randint(1, 40))])
    ]  # before begin
    for s in range(count):
        n = rnd.randint(1, 1500)
        kind = s % 6
        if kind == 0:  # inside
            start = rnd.randint(0, n - 1)
            size = rnd.randint(1, n - start)
        elif kind == 1:  # past the end
            start = rnd.randint(0, n - 1)
            size = n - start + rnd.randint(1, 50)
        elif kind == 2:  # ends on the last cell
            start = rnd.randint(0, n - 1)
            size = n - start
        elif kind == 3:  # empty
            start, size = rnd.randint(0, n), 0
        else:  # whole Subframe, or absent (kind 5)
            start, size = 0, n
        stream.append(("B", int(kind != 5), start, size, rnd.getrandbits(PAYLOAD_W)))
        stream.append(("C", [rnd.getrandbits(64) for _ in range(n)]))
    # A last absent Subframe closes the one before it.
    stream.append(("B", 0, 0, 0, 0))
    stream.append(("C", [rnd.getrandbits(64) for _ in range(5)]))
    return stream


async def run_stream(dut, stream, seed):
    await reset_dut(dut)
    events = []
    task = cocotb.start_soon(collect(dut, events, random.Random(seed + 1)))
    cells = sum(len(i[1]) for i in stream if i[0] == "C")
    await with_timeout(
        drive(dut, stream, random.Random(seed)), (8 * cells + 2000) * 10, "ns"
    )
    for _ in range(200):
        await RisingEdge(dut.clk)
    task.kill()
    exp, short = expected(stream)
    assert len(exp) > 0
    assert len(events) == len(exp), f"{len(events)} events, expected {len(exp)}"
    for i, (g, e) in enumerate(zip(events, exp)):
        assert g == e, f"event {i}: expected {e}, got {g}"
    assert int(dut.subframe_short.value) == int(short)


@cocotb.test(timeout_time=600000, timeout_unit="ms")
async def random_subframes(dut):
    """Every range kind over 30 Subframes, twice with different seeds."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for seed in (1, 2):
        await run_stream(dut, subframes(random.Random(0x91F + seed), 30), seed)


@cocotb.test(timeout_time=60000, timeout_unit="ms")
async def no_short_flag_when_ranges_fit(dut):
    """subframe_short stays clear when every range fits its Subframe."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    rnd = random.Random(0xF17)
    stream = []
    for _ in range(8):
        n = rnd.randint(10, 400)
        start = rnd.randint(0, n - 1)
        stream.append(
            ("B", 1, start, rnd.randint(1, n - start), rnd.getrandbits(PAYLOAD_W))
        )
        stream.append(("C", [rnd.getrandbits(64) for _ in range(n)]))
    stream.append(("B", 0, 0, 0, 0))
    await run_stream(dut, stream, 5)


@cocotb.test(timeout_time=60000, timeout_unit="ms")
async def reset_mid_subframe(dut):
    """A reset mid-Subframe drops its range, its pending m_begin and the
    short flag."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    rnd = random.Random(0x5E7)
    await reset_dut(dut)
    dut.m_axis_tready.value = 1
    task = cocotb.start_soon(drive(dut, subframes(rnd, 4), rnd))
    for _ in range(1500):
        await RisingEdge(dut.clk)
    task.kill()
    stream = [
        ("B", 1, 3, 20, 0x1234),
        ("C", [rnd.getrandbits(64) for _ in range(30)]),
        ("B", 0, 0, 0, 0),
    ]
    await run_stream(dut, stream, 9)
