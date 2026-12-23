# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
"""cocotb testbench for hdl/rtl/sync/bootstrap_detector.v

Bit-exact comparison against the real golden model
(lib/sync/bootstrap_detector.cc, ATSC3_FIXED_POINT=ON) via the
hdl/sim/golden/bootstrap_gen CLI -- never a Python reimplementation. Both
sides consume the same in-memory stimulus, generated once here.

Two things are compared:
  * every processed sample's monitor output (metric and CFO, i.e.
    get_current_metric() x 32768 and get_current_cfo_hz()), which checks
    the whole datapath each sample, not only at detection instants;
  * every BootstrapDetection status word (sample index, CFO, peak metric).

Stimulus: bootstrap-like symbols with the A/321 Section 5.4 time layout
(CAB for symbol 0, BCA after it, B shifted by one subcarrier), laid out as
test/unit/bootstrap_tx_model.h does, but with random Gaussian A parts in
place of the Zadoff-Chu/PN sequence: the detector only uses the C and B
repetitions. Each placement is also checked against where the test put
symbol 0, so a stimulus that does not trigger the golden model, or
triggers it in the wrong place, fails before the RTL is compared. The
input is driven with random valid gaps and the status output with random
ready backpressure.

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
BOOTSTRAP_GEN = REPO_ROOT / "build-fxp" / "hdl" / "sim" / "golden" / "bootstrap_gen"

FS = 6_144_000  # A/321 Section 5.1
NFFT = 2048
SYMBOL = 3072
HOLDOFF = 5 * SYMBOL  # four symbols plus one, from the reported start
DEFAULT_THRESHOLD_Q15 = 655  # float_to_q15(0.02f), BootstrapDetectorConfig's default

# status_words.vh BootstrapDetection layout
DET_SAMPLE_INDEX = (8, 48)
DET_CFO_HZ = (56, 32)
DET_METRIC = (88, 32)

CYCLES_PER_SAMPLE = 170  # header budget ~150, plus slack


def _field(word, lsb_width, signed=False):
    lsb, width = lsb_width
    v = (word >> lsb) & ((1 << width) - 1)
    if signed and v & (1 << (width - 1)):
        v -= 1 << width
    return v


def _clamp16(v):
    return max(-32768, min(32767, int(round(v))))


def noise(rnd, n, sigma):
    return [
        (_clamp16(rnd.gauss(0, sigma)), _clamp16(rnd.gauss(0, sigma))) for _ in range(n)
    ]


def bootstrap_symbols(rnd, nsym):
    """Unit-power complex symbols in bootstrap_tx_model.h's CAB/BCA layout."""
    out = []
    for n in range(nsym):
        s = math.sqrt(0.5)
        a = [complex(rnd.gauss(0, s), rnd.gauss(0, s)) for _ in range(NFFT)]

        def rot(t):
            return cmath.exp(2j * math.pi * t / NFFT)

        for t in range(SYMBOL):
            if n == 0:
                if t < 520:
                    v = a[t + 1528]
                elif t < 2568:
                    v = a[t - 520]
                else:
                    v = a[t - 1024] * rot(t)
            else:
                if t < 504:
                    v = a[t + 1528] * rot(-(t - 520.0))
                elif t < 1024:
                    v = a[t + 1024]
                else:
                    v = a[t - 1024]
            out.append(v)
    return out


def place(rnd, total, bursts, sigma, amplitude):
    """Noise of per-rail sigma everywhere, plus each (start, nsym, cfo_hz)
    bootstrap scaled to amplitude and rotated by its CFO."""
    x = [complex(rnd.gauss(0, sigma), rnd.gauss(0, sigma)) for _ in range(total)]
    for start, nsym, cfo_hz in bursts:
        for i, v in enumerate(bootstrap_symbols(rnd, nsym)):
            n = start + i
            if 0 <= n < total:
                x[n] += amplitude * v * cmath.exp(2j * math.pi * cfo_hz * n / FS)
    return [(_clamp16(v.real), _clamp16(v.imag)) for v in x]


def run_golden(threshold, samples):
    if not BOOTSTRAP_GEN.exists():
        raise FileNotFoundError(
            f"{BOOTSTRAP_GEN} not found -- build it first: "
            "cmake --build build-fxp --target bootstrap_gen "
            "(requires -DATSC3_FIXED_POINT=ON -DATSC3_ENABLE_HDL_STUBS=ON)"
        )
    lines = [f"C {threshold}"] + [f"{re} {im}" for re, im in samples]
    proc = subprocess.run(
        [str(BOOTSTRAP_GEN)],
        input="\n".join(lines) + "\n",
        capture_output=True,
        text=True,
        check=True,
    )
    mon, det = [], []
    for line in proc.stdout.splitlines():
        tag, *vals = line.split()
        if tag == "M":
            mon.append(tuple(int(v) for v in vals))
        elif tag == "D":
            det.append(tuple(int(v) for v in vals))
        else:
            raise ValueError(f"bad golden line: {line}")
    assert len(mon) == len(
        samples
    ), f"golden CLI returned {len(mon)} monitor lines for {len(samples)} samples"
    return mon, det


def check_placements(golden_det, starts, cfos, tol=2, cfo_tol=30):
    """The golden model finds each bootstrap where it was placed, at its CFO:
    independent of both implementations, so a vacuous or misplaced stimulus
    fails here."""
    assert len(golden_det) == len(starts), f"golden {golden_det}, starts {starts}"
    for (index, cfo, _), start, want in zip(golden_det, starts, cfos):
        assert (
            abs(index - start) <= tol
        ), f"golden index {index}, symbol 0 placed at {start}"
        assert abs(cfo - want) <= cfo_tol, f"golden CFO {cfo} Hz, applied {want} Hz"


async def reset_dut(dut, threshold):
    dut.rst.value = 1
    dut.cfg_threshold_q15.value = threshold & 0xFFFF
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
        if rnd.random() < 0.05:  # occasional valid gap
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


async def settled(trigger):
    """Wait for trigger, then for the end of that timestep.

    A value-change callback on one register can fire before the
    simulator has applied the non-blocking updates of its siblings
    (Icarus does this; Verilator does not), so sampling anything right
    after RisingEdge(<dut output>) races. ReadOnly() waits until every
    update of the timestep has landed."""
    await trigger
    await ReadOnly()


async def collect_monitor(dut, out):
    while True:
        await settled(RisingEdge(dut.mon_valid))
        out.append(
            (dut.mon_metric.value.signed_integer, dut.mon_cfo_hz.value.signed_integer)
        )


async def collect_detections(dut, out, rnd):
    while True:
        await settled(RisingEdge(dut.m_axis_tvalid))
        word = int(dut.m_axis_tdata.value)
        assert dut.m_axis_tlast.value == 1, "status word must carry TLAST"
        for _ in range(rnd.randint(0, 6)):  # backpressure
            await settled(RisingEdge(dut.clk))
            assert (
                dut.m_axis_tvalid.value == 1
            ), "m_axis_tvalid dropped before handshake"
            assert (
                int(dut.m_axis_tdata.value) == word
            ), "m_axis_tdata changed while stalled"
            assert (
                dut.s_axis_tready.value == 0
            ), "input accepted while a detection is pending"
        await FallingEdge(dut.clk)
        dut.m_axis_tready.value = 1
        await RisingEdge(dut.clk)  # handshake edge
        dut.m_axis_tready.value = 0
        assert word & 1, "detected bit not set"
        assert word >> 120 == 0, "bits above the status word set"
        out.append(
            (
                _field(word, DET_SAMPLE_INDEX),
                _field(word, DET_CFO_HZ, signed=True),
                _field(word, DET_METRIC),
            )
        )


async def run_scenario(dut, threshold, samples, seed, start_clock=True):
    golden_mon, golden_det = run_golden(threshold, samples)
    dut._log.info("golden detections (index, cfo_hz, metric): %s", golden_det)

    if start_clock:
        cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await reset_dut(dut, threshold)

    rnd = random.Random(seed)
    mon, det = [], []
    # Killed on return: a collector left running would drive m_axis_tready
    # alongside the next scenario's in the same test.
    collectors = [
        cocotb.start_soon(collect_monitor(dut, mon)),
        cocotb.start_soon(collect_detections(dut, det, random.Random(seed + 1))),
    ]

    budget_ns = (len(samples) * (CYCLES_PER_SAMPLE + 10) + 2 * 4096) * 10
    await with_timeout(drive(dut, samples, rnd), budget_ns, "ns")
    for _ in range(4 * CYCLES_PER_SAMPLE):  # last sample and any final detection
        await RisingEdge(dut.clk)
    for task in collectors:
        task.kill()

    assert len(mon) == len(
        golden_mon
    ), f"monitor produced {len(mon)} samples, golden {len(golden_mon)}"
    for i, (got, exp) in enumerate(zip(mon, golden_mon)):
        assert got == exp, f"sample {i}: (metric, cfo_hz) expected {exp}, got {got}"
    assert (
        det == golden_det
    ), f"detections differ:\n  rtl    {det}\n  golden {golden_det}"
    return golden_mon, golden_det


@cocotb.test(timeout_time=4000, timeout_unit="ms")
async def two_bootstraps_default_threshold(dut):
    """Default threshold; two bootstraps at opposite CFOs, the second right
    after the first's holdoff ends, then silence: once R_B has drained
    (2 x 504 samples) it is below the near-silence floor, where both
    normalized vectors, so the metric and the CFO, are forced to 0."""
    rnd = random.Random(0xB0075)
    starts, cfos = [700, 700 + HOLDOFF + 40], [900.0, -1300.0]
    total = starts[1] + 2 * SYMBOL + 600
    samples = place(
        rnd, total, [(s, 2, c) for s, c in zip(starts, cfos)], 500.0, 4000.0
    )
    samples += [(0, 0)] * 1500

    golden_mon, golden_det = run_golden(DEFAULT_THRESHOLD_Q15, samples)
    check_placements(golden_det, starts, cfos)
    assert all(
        m == (0, 0) for m in golden_mon[-400:]
    ), "silence did not gate the metric"
    await run_scenario(dut, DEFAULT_THRESHOLD_Q15, samples, 11)


@cocotb.test(timeout_time=4000, timeout_unit="ms")
async def bootstrap_inside_holdoff_is_ignored(dut):
    """A second bootstrap whose peak falls inside the first one's holdoff
    (HOLDOFF samples from the reported start) is not reported; full-scale
    corner samples, including -32768 on both rails, follow."""
    rnd = random.Random(0x401D)
    starts, cfos = [400, 400 + 2 * SYMBOL + 1500], [250.0, -600.0]
    assert starts[1] + SYMBOL < starts[0] + HOLDOFF
    total = starts[1] + 2 * SYMBOL + 400
    samples = place(
        rnd, total, [(s, 2, c) for s, c in zip(starts, cfos)], 400.0, 5000.0
    )
    corners = (-32768, 32767)
    samples += [(rnd.choice(corners), rnd.choice(corners)) for _ in range(600)]

    _, golden_det = run_golden(DEFAULT_THRESHOLD_Q15, samples)
    check_placements(golden_det, starts[:1], cfos[:1])
    await run_scenario(dut, DEFAULT_THRESHOLD_Q15, samples, 22)


@cocotb.test(timeout_time=4000, timeout_unit="ms")
async def truncated_start_is_not_reported(dut):
    """A bootstrap whose symbol 0 began before the stream: the peak comes
    before PEAK_TO_START, so nothing is reported and no holdoff starts; a
    complete bootstrap soon after is reported. The start must lie in
    (-WIN_C, 0): earlier, the correlated C/A-tail pairs all precede the
    first valid C term (sample LAG_C + LAG_B) and the metric never rises;
    nearer 0, it is still rising at PEAK_TO_START and gets reported."""
    rnd = random.Random(0x7A0C)
    starts, cfos = [-400, 2 * SYMBOL + 300], [100.0, 1400.0]
    total = starts[1] + 2 * SYMBOL + 500
    samples = place(
        rnd, total, [(s, 2, c) for s, c in zip(starts, cfos)], 500.0, 4000.0
    )

    golden_mon, golden_det = run_golden(DEFAULT_THRESHOLD_Q15, samples)
    check_placements(golden_det, starts[1:], cfos[1:])
    assert (
        max(m for m, _ in golden_mon[: SYMBOL - 1]) > 8 * DEFAULT_THRESHOLD_Q15
    ), "the truncated bootstrap never armed the detector"
    await run_scenario(dut, DEFAULT_THRESHOLD_Q15, samples, 33)


@cocotb.test(timeout_time=4000, timeout_unit="ms")
async def threshold_is_respected(dut):
    """A low-SNR bootstrap whose peak metric lies between two thresholds:
    reported at the lower one only. Both runs compare every monitor sample."""
    rnd = random.Random(0x7E5D)
    start, cfo = 500, -200.0
    samples = place(rnd, start + 2 * SYMBOL + 700, [(start, 2, cfo)], 2500.0, 3000.0)

    _, low_det = run_golden(DEFAULT_THRESHOLD_Q15, samples)
    check_placements(low_det, [start], [cfo], cfo_tol=100)  # low SNR: noisier CFO
    peak = low_det[0][2]
    high = min(32767, peak + 1)
    assert peak > DEFAULT_THRESHOLD_Q15, "peak not above the default threshold"
    _, high_det = run_golden(high, samples)
    assert not high_det, f"threshold {high} above the peak {peak} still detected"

    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await run_scenario(dut, high, samples, 44, start_clock=False)
    await run_scenario(dut, DEFAULT_THRESHOLD_Q15, samples, 45, start_clock=False)


@cocotb.test(timeout_time=4000, timeout_unit="ms")
async def reset_mid_bootstrap(dut):
    """A reset part-way through a bootstrap (correlators, history and
    detection state all mid-flight) restores the power-on state: the next
    stream matches a fresh golden run, detection included."""
    rnd = random.Random(0x5E7B)
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await reset_dut(dut, DEFAULT_THRESHOLD_Q15)
    first = cocotb.start_soon(
        drive(dut, place(rnd, 300 + 2 * SYMBOL, [(300, 2, 500.0)], 500.0, 4000.0), rnd)
    )
    for _ in range(CYCLES_PER_SAMPLE * (300 + SYMBOL)):  # stop inside the bootstrap
        await RisingEdge(dut.clk)
    assert not first.done(), "first stream finished before the reset"
    first.kill()

    start, cfo = 250, -700.0
    samples = place(rnd, start + 2 * SYMBOL + 500, [(start, 2, cfo)], 500.0, 4000.0)
    _, golden_det = run_golden(DEFAULT_THRESHOLD_Q15, samples)
    check_placements(golden_det, [start], [cfo])
    await run_scenario(dut, DEFAULT_THRESHOLD_Q15, samples, 12, start_clock=False)
