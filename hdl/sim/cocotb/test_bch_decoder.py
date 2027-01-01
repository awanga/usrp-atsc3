# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
"""cocotb testbench for hdl/rtl/fec/bch_decoder.v

Bit-exact comparison against the real golden model via
hdl/sim/golden/bch_decoder_gen (BchDecoder, applied as
PlpDecoder::decode_block() applies it): every payload bit, bch_ok and the
error count. Codewords come from the lib's A/322 encoder (bch_encode) on
random payloads, with bit errors injected at chosen or random positions.

Independently of the golden model: every encoded codeword is checked to
be a multiple of g(x), the product of the minimal polynomials of alpha,
alpha^3, ..., alpha^23 computed here from Table 6.3's field polynomial; a
codeword with e <= 12 errors must decode with bch_ok = 1, errors = e and
the payload sent (the code corrects t = 12); a codeword not decoded (the
LDPC decode did not converge, or BCH failed) must come out as its first
Kpayload bits unchanged.

Covers every rate of the 16200-bit codes (GF(2^14)), 0..13 errors on one
code with errors on the first and last codeword bits and on both sides of
the payload/parity boundary, 13 and 40 errors (locator degree t with too
few roots), a word whose locator has degree t + 1 (a codeword plus a
nonzero codeword of the t = 11 code plus 10 errors: Berlekamp-Massey
keeps L = 10 until its last step, then L = 13), the smallest and largest 64800-bit codes (GF(2^16);
Icarus only with HDL_FULL=1), the decode disabled by s_axis_tuser, TUSER
passed through, codewords back to back, a codeword of the wrong length,
an invalid rate and a reset mid-decode. Input is driven with random valid
gaps and the output with random ready backpressure; TLAST, TUSER and the
hold rule are checked on every output beat.

Run via test_runner.py (pytest), not directly.
"""

import os
import random
import subprocess
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge, Timer, with_timeout

REPO_ROOT = Path(__file__).resolve().parents[3]
GEN = REPO_ROOT / "build-fxp" / "hdl" / "sim" / "golden" / "bch_decoder_gen"
USER_W = 9
DECODE = 1 << (USER_W - 1)


# A/322 Tables 6.1/6.2 and 6.3: Nouter = Ninner (rate + 2) / 15,
# Kpayload = Nouter - 12 m.
def nouter(rate, short):
    return (16200 if short else 64800) * (rate + 2) // 15


def kpayload(rate, short):
    return nouter(rate, short) - (168 if short else 192)


def gf_tables(m):
    poly = 0x402B if m == 14 else 0x1002D  # A/322 Table 6.3 g1(x)
    exp, x = [], 1
    for _ in range((1 << m) - 1):
        exp.append(x)
        x <<= 1
        if x >> m:
            x ^= poly
    return exp, {v: i for i, v in enumerate(exp)}


def generator(m, t):
    """lcm of the minimal polynomials of alpha, alpha^3, ..., alpha^(2t-1)
    over GF(2): an int, bit d = coefficient of x^d."""
    exp, log = gf_tables(m)
    q = (1 << m) - 1

    def mul(a, b):
        return 0 if a == 0 or b == 0 else exp[(log[a] + log[b]) % q]

    g, done = 1, set()
    for i in range(1, 2 * t, 2):
        if i in done:
            continue
        mp, e = [1], i
        while True:  # product of (x + alpha^e) over the cyclotomic coset
            done.add(e)
            nxt = [0] * (len(mp) + 1)
            for k, c in enumerate(mp):
                nxt[k + 1] ^= c
                nxt[k] ^= mul(c, exp[e])
            mp, e = nxt, 2 * e % q
            if e == i:
                break
        assert all(c in (0, 1) for c in mp)
        p, prod = sum(c << k for k, c in enumerate(mp)), 0
        while p:
            if p & 1:
                prod ^= g
            g <<= 1
            p >>= 1
        g = prod
    return g


def poly_mod(a, b):
    while a.bit_length() >= b.bit_length():
        a ^= b << (a.bit_length() - b.bit_length())
    return a


def as_poly(bits):
    """Codeword bit i is the coefficient of x^(len - 1 - i)."""
    return int("".join(map(str, bits)), 2)


G = {m: generator(m, 12) for m in (14, 16)}


def check_gen():
    if not GEN.exists():
        raise FileNotFoundError(
            f"{GEN} not found -- build it first: "
            "cmake --build build-fxp --target bch_decoder_gen "
            "(requires -DATSC3_ENABLE_HDL_STUBS=ON)"
        )


def encode(rate, short, payload):
    check_gen()
    proc = subprocess.run(
        [str(GEN), "encode"],
        input=f"{rate} {short}\n" + "".join(map(str, payload)) + "\n",
        capture_output=True,
        text=True,
        check=True,
    )
    cw = [int(ch) for ch in proc.stdout.strip()]
    assert len(cw) == nouter(rate, short) and cw[: len(payload)] == payload
    assert poly_mod(as_poly(cw), G[14 if short else 16]) == 0, "not a multiple of g(x)"
    return cw


def codeword(rnd, rate, short, error_positions):
    """-> (payload, received codeword)."""
    payload = [rnd.getrandbits(1) for _ in range(kpayload(rate, short))]
    rx = encode(rate, short, payload)
    for p in error_positions:
        rx[p] ^= 1
    return payload, rx


def random_errors(rnd, rate, short, count):
    return rnd.sample(range(nouter(rate, short)), count)


def run_golden(cfg, words):
    """cfg = (rate, short); words = [(tuser, bits)] -> [(ok, errors, payload)]."""
    check_gen()
    lines = ["C %d %d" % cfg]
    for user, bits in words:
        lines.append("W %d" % (1 if user & DECODE else 0))
        lines.append("".join(map(str, bits)))
    proc = subprocess.run(
        [str(GEN)],
        input="\n".join(lines) + "\n",
        capture_output=True,
        text=True,
        check=True,
    )
    out, it = [], iter(proc.stdout.splitlines())
    for line in it:
        _, ok, errors = line.split()
        out.append((int(ok), int(errors), [int(ch) for ch in next(it)]))
    return out


async def reset_dut(dut, cfg):
    rate, short = cfg
    dut.rst.value = 1
    dut.cfg_code_rate.value = rate
    dut.cfg_short.value = short
    dut.s_axis_tvalid.value = 0
    dut.s_axis_tdata.value = 0
    dut.s_axis_tlast.value = 0
    dut.s_axis_tuser.value = 0
    dut.m_axis_tready.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
    dut.rst.value = 0
    await RisingEdge(dut.clk)


async def drive(dut, words, rnd):
    for user, bits in words:
        dut.s_axis_tuser.value = user
        for k, v in enumerate(bits):
            if rnd.random() < 0.02:
                dut.s_axis_tvalid.value = 0
                for _ in range(rnd.randint(1, 3)):
                    await RisingEdge(dut.clk)
            dut.s_axis_tdata.value = v
            dut.s_axis_tlast.value = int(k == len(bits) - 1)
            dut.s_axis_tvalid.value = 1
            while True:
                await FallingEdge(dut.clk)
                await ReadOnly()
                if dut.s_axis_tready.value == 1:
                    break
            await RisingEdge(dut.clk)
            dut.s_axis_tvalid.value = 0


async def collect(dut, out, rnd):
    """Codewords as (payload bits, tuser). Sleeps on TVALID while the
    decoder works."""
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
            assert beat[2] == user, "m_axis_tuser changed within a payload"
        user = beat[2]
        if ready:
            bits.append(beat[0])
            held = None
            if beat[1]:
                out.append((bits, user))
                bits, user = [], None
        else:
            held = beat


def budget(cfg, count):
    n = nouter(*cfg)
    return count * (2 * n + 4 * kpayload(*cfg) + 2000) + 10000


async def run_scenario(dut, cfg, words, seed, expect=None):
    """Drives words = [(tuser, bits)], checks every payload against the
    golden model and, where expect[i] = (ok, errors, payload) is given,
    against that independent expectation too. -> golden results."""
    golden = run_golden(cfg, [w for w in words if len(w[1]) == nouter(*cfg)])
    await reset_dut(dut, cfg)
    out = []
    task = cocotb.start_soon(collect(dut, out, random.Random(seed + 1)))
    cycles = budget(cfg, len(words))
    await with_timeout(drive(dut, words, random.Random(seed)), cycles * 10, "ns")
    deadline = cycles
    while len(out) < len(golden) and deadline > 0:
        await Timer(10 * 1000, "ns")
        deadline -= 1000
    for _ in range(20):
        await RisingEdge(dut.clk)
    task.kill()
    assert len(out) == len(
        golden
    ), f"{cfg}: {len(out)} payloads out, expected {len(golden)}"
    users = [u for u, b in words if len(b) == nouter(*cfg)]
    for i, ((bits, tuser), exp, user) in enumerate(zip(out, golden, users)):
        got = (tuser >> 4) & 1, tuser & 0xF
        assert (
            tuser >> 5 == user
        ), f"{cfg} codeword {i}: TUSER {tuser:#x} lost {user:#x}"
        assert (
            got == exp[:2]
        ), f"{cfg} codeword {i}: (ok, errors) {got}, expected {exp[:2]}"
        assert len(bits) == len(exp[2]), f"{cfg} codeword {i}: {len(bits)} bits out"
        bad = [k for k in range(len(bits)) if bits[k] != exp[2][k]]
        assert (
            not bad
        ), f"{cfg} codeword {i}: {len(bad)} bits differ, first at {bad[:1]}"
        if expect is not None and expect[i] is not None:
            assert (
                exp == expect[i]
            ), f"{cfg} codeword {i}: golden model disagrees with spec"
    return golden


def expected(payload, rx, errors, decode=True):
    """The result a t = 12 decoder must give, or None if it may miscorrect."""
    if not decode:
        return (0, 0, rx[: len(payload)])
    if errors <= 12:
        return (1, errors, payload)
    return None


@cocotb.test(timeout_time=3600000, timeout_unit="ms")
async def every_short_rate(dut):
    """Each 16200-bit rate (GF(2^14)), one codeword with rate + 1 random
    errors."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for rate in range(12):
        rnd = random.Random(0xBC0 + rate)
        errs = random_errors(rnd, rate, 1, rate + 1)
        payload, rx = codeword(rnd, rate, 1, errs)
        user = DECODE | rnd.getrandbits(USER_W - 1)
        await run_scenario(
            dut, (rate, 1), [(user, rx)], rate, [expected(payload, rx, len(errs))]
        )


@cocotb.test(timeout_time=3600000, timeout_unit="ms")
async def error_count_sweep(dut):
    """16200-bit 8/15: 0..13 errors, back to back, with errors on bit 0,
    bit Nouter - 1 and both sides of the payload/parity boundary; then
    40 errors (locator degree t, no roots); then a locator of degree
    t + 1."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    rate, short = 6, 1
    n, k = nouter(rate, short), kpayload(rate, short)
    rnd = random.Random(0xE5)
    fixed = [0, n - 1, k - 1, k]
    words, expect = [], []
    for e in range(14):
        errs = fixed[:e]
        while len(errs) < e:
            p = rnd.randrange(n)
            if p not in errs:
                errs.append(p)
        payload, rx = codeword(rnd, rate, short, errs)
        words.append((DECODE, rx))
        expect.append(expected(payload, rx, e))
    golden = await run_scenario(dut, (rate, short), words, 70, expect)
    assert golden[13][0] == 0, "13 errors should not decode with this seed"
    payload, rx = codeword(rnd, rate, short, random_errors(rnd, rate, short, 40))
    golden = await run_scenario(dut, (rate, short), [(DECODE, rx)], 71)
    assert golden[0][0] == 0, "40 errors should not decode with this seed"
    assert golden[0][2] == rx[:k], "a failed decode must pass the codeword through"
    g11 = generator(14, 11)
    assert g11.bit_length() - 1 == 154 and poly_mod(G[14], g11) == 0
    errs = set(random_errors(rnd, rate, short, 10))
    errs ^= {n - 1 - d for d in range(155) if g11 >> d & 1}
    payload, rx = codeword(rnd, rate, short, sorted(errs))
    golden = await run_scenario(dut, (rate, short), [(DECODE, rx)], 72)
    assert golden[0][0] == 0 and golden[0][2] == rx[:k], "locator degree t + 1 decoded"


@cocotb.test(timeout_time=7200000, timeout_unit="ms")
async def long_codewords(dut):
    """64800-bit 2/15 and 13/15 (GF(2^16), the smallest and largest
    Nouter), 12 errors each."""
    if (
        cocotb.SIM_NAME.lower().startswith("icarus")
        and os.environ.get("HDL_FULL") != "1"
    ):
        dut._log.info("skipped on Icarus without HDL_FULL=1")
        return
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    for rate in (0, 11):
        rnd = random.Random(0x640 + rate)
        errs = random_errors(rnd, rate, 0, 12)
        payload, rx = codeword(rnd, rate, 0, errs)
        await run_scenario(
            dut,
            (rate, 0),
            [(DECODE | 0x17, rx)],
            80 + rate,
            [expected(payload, rx, 12)],
        )


@cocotb.test(timeout_time=1800000, timeout_unit="ms")
async def decode_disabled(dut):
    """TUSER MSB clear (the LDPC decode did not converge): the codeword's
    payload bits pass unchanged with bch_ok = 0, between two decoded
    codewords."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    rate, short = 2, 1
    rnd = random.Random(0xD15)
    words, expect = [], []
    for user, e in ((DECODE | 5, 3), (0x2A, 3), (DECODE, 0)):
        payload, rx = codeword(rnd, rate, short, random_errors(rnd, rate, short, e))
        words.append((user, rx))
        expect.append(expected(payload, rx, e, bool(user & DECODE)))
    await run_scenario(dut, (rate, short), words, 90, expect)


@cocotb.test(timeout_time=1800000, timeout_unit="ms")
async def wrong_length_and_invalid(dut):
    """A short and a long codeword are discarded with block_length_error
    and the next decodes; rates 12..15 are flagged and everything is
    discarded."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    rate, short = 11, 1
    rnd = random.Random(0xE77)
    payload, rx = codeword(rnd, rate, short, random_errors(rnd, rate, short, 5))
    words = [(DECODE, rx[:-5]), (DECODE, rx + [0, 1]), (DECODE, rx)]
    await run_scenario(dut, (rate, short), words, 100, [expected(payload, rx, 5)])
    assert dut.block_length_error.value == 1 and dut.cfg_invalid.value == 0
    for bad in range(12, 16):
        await reset_dut(dut, (bad, short))
        dut.m_axis_tready.value = 1
        await with_timeout(drive(dut, [(DECODE, rx[:3000])], rnd), 100000, "ns")
        for _ in range(50):
            await RisingEdge(dut.clk)
        assert dut.cfg_invalid.value == 1, f"rate {bad} not flagged"
        assert dut.m_axis_tvalid.value == 0, f"rate {bad}: output produced"


@cocotb.test(timeout_time=1800000, timeout_unit="ms")
async def reset_mid_decode(dut):
    """Resets while a codeword loads, while its locator is computed,
    during the Chien search and during the output leave no trace."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    rate, short = 4, 1
    n = nouter(rate, short)
    rnd = random.Random(0x5E7)
    for cycles in (n // 2, n + 450, n + 3000, 2 * n + 4000):
        await reset_dut(dut, (rate, short))
        dut.m_axis_tready.value = 1
        _, rx = codeword(rnd, rate, short, random_errors(rnd, rate, short, 7))
        task = cocotb.start_soon(drive(dut, [(DECODE, rx)], rnd))
        for _ in range(cycles):
            await RisingEdge(dut.clk)
        task.kill()
    payload, rx = codeword(rnd, rate, short, random_errors(rnd, rate, short, 9))
    await run_scenario(
        dut, (rate, short), [(DECODE, rx)], 110, [expected(payload, rx, 9)]
    )
