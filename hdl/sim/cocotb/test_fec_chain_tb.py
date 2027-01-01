# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
"""Integration testbench: constellation_demapper -> bit_deinterleaver ->
ldpc_decoder -> bch_decoder (tb/fec_chain_tb.v).

Stimulus: random payloads, BCH- then LDPC-encoded by the lib's A/322
encoders (bch_decoder_gen encode, ldpc_decoder_gen encode), bit-interleaved with the inverse of the
lib's de-interleaver permutation (read out of bit_deinterleaver_gen with
index-coded LLRs), mapped to cells and sent through AWGN. QPSK uses
A/322 Table C.1.1's labels (y0 from Im, y1 from Re, a 1 bit on the
negative side). 16-QAM's labels are read from the demapper model's hard
decisions on the noiseless points; the model is the reference for the
cells' LLRs either way.

Reference: the C++ chain, demapper_gen then bit_deinterleaver_gen then
ldpc_decoder_gen then bch_decoder_gen (each links the real atsc3_lib,
fixed point), bit-exact on every payload bit with TUSER = {converged,
iterations, bch_ok, errors} and TLAST; independently, the payload equals
the one sent with bch_ok and no errors, which only holds if all four
blocks undo the transmitter. Status checked: LLR beats on both LLR links
equal Ninner and on the LDPC-to-BCH link Nouter per codeword, no
configuration or length flag.

The noise levels make the reference take 4 or 5 iterations.

One clock domain; the source offers a cell whenever the demapper is
ready (the decoder's ~1M cycles per codeword dominate; throughput is
budgeted later).
"""

import math
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge, Timer, with_timeout

from test_bch_decoder import encode as bch_encode
from test_bch_decoder import kpayload
from test_bch_decoder import run_golden as bch_golden
from test_bit_deinterleaver import run_golden as bdi_golden
from test_constellation_demapper import golden as dmp_golden
from test_constellation_demapper import pack
from test_ldpc_decoder import encode, nouter, run_golden as ldpc_golden

BPS = {0: 2, 1: 4}
QPSK_A = 23170  # 1/sqrt(2) in Q1.15


def permutation(rate, mod, short):
    """q with deinterleaved[k] = received[q[k]], from two index-coded runs
    of the golden de-interleaver (its LLRs are int8)."""
    n = 16200 if short else 64800
    lo, hi = bdi_golden(
        (rate, mod, short),
        [[i & 0x7F for i in range(n)], [(i >> 7) & 0x7F for i in range(n)]],
    )
    q = [a + 128 * b for a, b in zip(lo, hi)]
    assert sorted(q) == list(range(n))
    return q


def labels(mod, rate, noise):
    """Label (MSB first, as the demapper emits) -> noiseless point."""
    if mod == 0:
        return {
            (b0, b1): (-QPSK_A if b1 else QPSK_A, -QPSK_A if b0 else QPSK_A)
            for b0 in (0, 1)
            for b1 in (0, 1)
        }
    (_, _, norm), _ = dmp_golden(mod, rate, noise, 127, [(0, 0)])
    levels = [-3 * norm, -norm, norm, 3 * norm]
    points = [(re, im) for re in levels for im in levels]
    _, llrs = dmp_golden(mod, rate, noise, 127, points)
    table = {tuple(int(v < 0) for v in llr): p for p, llr in zip(points, llrs)}
    assert len(table) == 1 << BPS[mod], "labels are not a bijection"
    return table


def transmit(rnd, rate, mod, short, sigma, noise, count):
    """-> (payload bit lists, cells with TLAST per codeword)."""
    q = permutation(rate, mod, short)
    table = labels(mod, rate, noise)
    bps = BPS[mod]
    infos, cells = [], []
    for _ in range(count):
        payload = [rnd.getrandbits(1) for _ in range(kpayload(rate, short))]
        info = bch_encode(rate, short, payload)
        assert len(info) == nouter(rate, short)
        cw = encode(rate, short, info)
        tx = [0] * len(cw)
        for k, src in enumerate(q):
            tx[src] = cw[k]
        n_cells = len(tx) // bps
        for c in range(n_cells):
            re, im = table[tuple(tx[c * bps : (c + 1) * bps])]
            re = max(-32768, min(32767, round(re + rnd.gauss(0, sigma))))
            im = max(-32768, min(32767, round(im + rnd.gauss(0, sigma))))
            cells.append((re, im, c == n_cells - 1))
        infos.append(payload)
    return infos, cells


def reference(rate, mod, short, noise, scale_q2, max_iter, cells):
    k, llrs = dmp_golden(mod, rate, noise, 127, [(re, im) for re, im, _ in cells])
    flat = [v for cell in llrs for v in cell]
    n = 16200 if short else 64800
    words = [flat[i : i + n] for i in range(0, len(flat), n)]
    deint = bdi_golden((rate, mod, short), words)
    ldpc = ldpc_golden((rate, short, scale_q2, max_iter), deint)
    bch = bch_golden(
        (rate, short), [((conv << 8) | iters, bits) for bits, conv, iters in ldpc]
    )
    return k, ldpc, bch


async def reset_dut(dut, rate, mod, short, k, scale_q2, max_iter):
    dut.rst.value = 1
    dut.cfg_modulation.value = mod
    dut.cfg_code_rate.value = rate
    dut.cfg_short.value = short
    dut.cfg_llr_scale_q16.value = k[1]
    dut.cfg_norm_const_q15.value = k[2]
    dut.cfg_llr_clip.value = 127
    dut.cfg_scale_q2.value = scale_q2
    dut.cfg_max_iter.value = max_iter
    dut.s_axis_tvalid.value = 0
    dut.s_axis_tdata.value = 0
    dut.s_axis_tlast.value = 0
    dut.m_axis_tready.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
    dut.rst.value = 0
    await RisingEdge(dut.clk)


async def source(dut, cells):
    for re, im, last in cells:
        dut.s_axis_tdata.value = pack(re, im)
        dut.s_axis_tlast.value = int(last)
        dut.s_axis_tvalid.value = 1
        while True:
            await FallingEdge(dut.clk)
            await ReadOnly()
            if dut.s_axis_tready.value == 1:
                break
        await RisingEdge(dut.clk)
        dut.s_axis_tvalid.value = 0


async def collect(dut, out, rnd):
    held, bits = None, []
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
        if ready:
            bits.append(beat[0])
            held = None
            if beat[1]:
                out.append((bits, beat[2]))
                bits = []
        else:
            held = beat


async def run_chain(
    dut, seed, rate, mod, short, snr_db, count, scale_q2=3, max_iter=20
):
    rnd = random.Random(seed)
    amp = QPSK_A if mod == 0 else None
    if amp is None:
        (_, _, norm), _ = dmp_golden(mod, rate, "0.1", 127, [(0, 0)])
        amp = norm  # the innermost level: per-axis bit SNR of the hardest bit
    sigma = amp / math.sqrt(2 * 10 ** (snr_db / 10))
    noise = "%.6f" % (2 * sigma**2 / 32768**2)
    infos, cells = transmit(rnd, rate, mod, short, sigma, noise, count)
    k, ldpc, golden = reference(rate, mod, short, noise, scale_q2, max_iter, cells)
    for lg, g, payload in zip(ldpc, golden, infos):
        assert lg[1] == 1, "stimulus does not converge in the reference"
        assert g == (1, 0, payload), "reference does not recover the payload"

    await reset_dut(dut, rate, mod, short, k, scale_q2, max_iter)
    out = []
    task = cocotb.start_soon(collect(dut, out, random.Random(seed + 1)))
    per_cw = 1400000 * (max(g[2] for g in ldpc) + 1) + 400000
    await with_timeout(source(dut, cells), count * per_cw * 10, "ns")
    deadline = count * per_cw
    while len(out) < count and deadline > 0:
        await Timer(10 * 1000, "ns")
        deadline -= 1000
    for _ in range(20):
        await RisingEdge(dut.clk)
    task.kill()

    n = 16200 if short else 64800
    assert len(out) == count, f"{len(out)} codewords out, expected {count}"
    for i, ((bits, tuser), lg, exp) in enumerate(zip(out, ldpc, golden)):
        want = (lg[1] << 13) | (lg[2] << 5) | (exp[0] << 4) | exp[1]
        assert tuser == want, f"codeword {i}: TUSER {tuser:#x}, expected {want:#x}"
        assert len(bits) == len(exp[2]), f"codeword {i}: {len(bits)} bits out"
        bad = [b for b in range(len(bits)) if bits[b] != exp[2][b]]
        assert not bad, f"codeword {i}: {len(bad)} bits differ"
    assert int(dut.llr_beats.value) == count * n
    assert int(dut.cw_beats.value) == count * n
    assert int(dut.info_beats.value) == count * nouter(rate, short)
    for flag in (
        "dmp_cfg_invalid",
        "bdi_cfg_invalid",
        "bdi_block_length_error",
        "ldpc_cfg_invalid",
        "ldpc_block_length_error",
        "bch_cfg_invalid",
        "bch_block_length_error",
    ):
        assert int(getattr(dut, flag).value) == 0, f"{flag} raised"
    dut._log.info("mod %d rate %d: %s", mod, rate, [g[1:] for g in ldpc])


@cocotb.test(timeout_time=3600000, timeout_unit="ms")
async def qpsk_two_codewords(dut):
    """QPSK, 16200-bit 8/15 (Type B), two codewords back to back."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await run_chain(dut, 0xFEC1, 6, 0, 1, 0.5, 2)


@cocotb.test(timeout_time=3600000, timeout_unit="ms")
async def qam16_type_a(dut):
    """16-QAM, 16200-bit 4/15 (Type A): eta 4 and the Type A block
    interleaver."""
    cocotb.start_soon(Clock(dut.clk, 10, units="ns").start())
    await run_chain(dut, 0xFEC2, 2, 1, 1, -5.0, 1)
