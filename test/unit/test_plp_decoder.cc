// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga

// test_plp_decoder.cc — Unit tests for lib/framing/plp_decoder.h
//
// A transmitter model builds a PLP's cells: random Baseband Packets,
// scrambled (5.2.3), BCH and LDPC encoded (bch_encode / ldpc_encode, the
// encoders of 6.1, tested in their own suites), bit interleaved (the
// permutation of BitDeinterleaver, tested in its own suite), QPSK mapped
// per Table C.1.1, and time interleaved by the transmitter models of
// test_time_deinterleaver.cc written from 7.1.4.1 (CTI) and 7.1.5.4 (TBI).
// The L1-Detail fields the decoder is given are computed from the
// transmitter's state with the 9.3 definitions. The oracle is the payload:
// every FEC Block the decoder delivers must be one that was sent, in order.

#include "config/atsc3_config.h"
#include "fec/bch_decoder.h"
#include "fec/bit_deinterleaver.h"
#include "fec/ldpc_matrix.h"
#include "framing/baseband_packet.h"
#include "framing/plp_decoder.h"
#include "ofdm/constellation_demapper.h"

#include <cmath>
#include <complex>
#include <deque>
#include <gtest/gtest.h>
#include <random>
#include <vector>

namespace atsc3 {
namespace framing {
namespace {

constexpr auto kRate = config::CodeRate::RATE_2_15;
constexpr bool kShort = true;
constexpr size_t kCells = 8100;  // Ncells, 16200 bits QPSK (Table 6.14)

// Transmitter CTI of Section 7.1.4.1 (as in test_time_deinterleaver.cc).
class SpecCti {
public:
    explicit SpecCti(size_t rows) : lines_(rows), row_(0) {
        for (size_t k = 0; k < rows; k++) {
            lines_[k].assign(k, -1);
        }
    }
    int64_t push(int64_t g) {
        auto& line = lines_[row_];
        int64_t out = g;
        if (!line.empty()) {
            out = line.back();
            line.pop_back();
            line.push_front(g);
        }
        row_ = (row_ + 1) % lines_.size();
        return out;
    }
    size_t row() const {
        return row_;
    }

private:
    std::vector<std::deque<int64_t>> lines_;
    size_t row_;
};

// Transmitter TBI of Section 7.1.5.4 (as in test_time_deinterleaver.cc).
std::vector<int64_t> spec_tbi(const std::vector<int64_t>& d, size_t nr, size_t nc, size_t nfec) {
    const size_t diff = nc - nfec;
    std::vector<std::vector<int64_t>> mem(nr, std::vector<int64_t>(nc, -1));
    for (size_t r = 0; r < nfec; r++) {
        for (size_t q = 0; q < nr; q++) {
            mem[q][diff + r] = d[r * nr + q];
        }
    }
    std::vector<int64_t> out;
    for (size_t i = 0; i < nr * nc; i++) {
        size_t ri = i % nr;
        size_t ti = ri % nc;
        size_t ci = (ti + i / nr) % nc;
        if (nr * ci + ri >= diff * nr) {
            out.push_back(mem[ri][ci]);
        }
    }
    return out;
}

class Transmitter {
public:
    explicit Transmitter(unsigned seed) : rng_(seed) {
        bch_ = fec::get_atsc3_bch_config(kRate, kShort);
        EXPECT_TRUE(bits_.configure(kRate, config::Modulation::QPSK, kShort));
        ofdm::DemapperConfig dc;
        dc.modulation = config::Modulation::QPSK;
        dc.code_rate = kRate;
        scale_ = ofdm::ConstellationDemapper(dc).table_scale();
    }

    // The cells of a new FEC Block carrying a random Baseband Packet,
    // kept in packets() under the returned index.
    std::vector<std::complex<float>> block() {
        std::vector<uint8_t> bbp(bch_.info_length / 8);
        for (auto& b : bbp) {
            b = static_cast<uint8_t>(rng_());
        }
        packets_.push_back(bbp);
        bbp_scramble(bbp.data(), bbp.size());
        std::vector<uint8_t> payload(bch_.info_length);
        for (size_t i = 0; i < payload.size(); i++) {
            payload[i] = (bbp[i / 8] >> (7 - i % 8)) & 1;
        }
        std::vector<uint8_t> outer(bch_.codeword_length), inner(2 * kCells), tx(2 * kCells);
        EXPECT_TRUE(fec::bch_encode(bch_, payload.data(), outer.data()));
        EXPECT_TRUE(fec::ldpc_encode(kRate, kShort, outer.data(), inner.data()));
        for (size_t k = 0; k < inner.size(); k++) {
            tx[bits_.source_index(k)] = inner[k];
        }
        // Table C.1.1: label (b0 b1) 00 -> (+,+), 01 -> (-,+), 10 -> (+,-).
        const float r = scale_ / std::sqrt(2.0f);
        std::vector<std::complex<float>> cells(kCells);
        for (size_t s = 0; s < kCells; s++) {
            cells[s] = {tx[2 * s + 1] ? -r : r, tx[2 * s] ? -r : r};
        }
        return cells;
    }
    // Cells that are no FEC Block of interest (the tail of an earlier one).
    std::vector<std::complex<float>> filler(size_t n) {
        std::vector<std::complex<float>> cells(n);
        const float r = scale_ / std::sqrt(2.0f);
        for (auto& c : cells) {
            c = {rng_() & 1 ? -r : r, rng_() & 1 ? -r : r};
        }
        return cells;
    }
    const std::vector<std::vector<uint8_t>>& packets() const {
        return packets_;
    }
    float scale() const {
        return scale_;
    }

private:
    std::mt19937 rng_;
    fec::BchConfig bch_;
    fec::BitDeinterleaver bits_;
    float scale_ = 1.0f;
    std::vector<std::vector<uint8_t>> packets_;
};

// Per-cell SNR 3 dB: AWGN of variance 0.5 relative to the unit-power cell.
constexpr float kSnr = 2.0f;
#ifdef ATSC3_FIXED_POINT
constexpr ofdm::cell_weight_t kWeight = 2u << 16;
#else
constexpr ofdm::cell_weight_t kWeight = kSnr;
#endif

struct Received {
    std::vector<int> packets;  // index into Transmitter::packets(), -1 if none
    size_t bad = 0;            // delivered without BCH success
};

// Feeds cells [begin, end) of stream to the decoder in uneven pieces, after
// adding noise.
void feed(PlpDecoder& d, const std::vector<std::complex<float>>& stream, size_t begin, size_t end,
          float scale, std::mt19937& rng, const Transmitter& tx, Received* rx) {
    std::normal_distribution<float> noise(0.0f, scale * std::sqrt(0.5f / kSnr));
    std::vector<sample_t> cells;
    for (size_t i = begin; i < end; i++) {
        const std::complex<float> z = stream[i] + std::complex<float>(noise(rng), noise(rng));
        cells.push_back(from_complex_float(z));
    }
    std::vector<ofdm::cell_weight_t> weights(cells.size(), kWeight);
    auto sink = [&](const uint8_t* bbp, size_t len, const FecBlockResult& r) {
        int found = -1;
        for (size_t k = 0; k < tx.packets().size(); k++) {
            if (len == tx.packets()[k].size() &&
                std::equal(bbp, bbp + len, tx.packets()[k].begin())) {
                found = static_cast<int>(k);
            }
        }
        rx->packets.push_back(found);
        rx->bad += !r.bch_ok;
    };
    for (size_t off = 0; off < cells.size();) {
        const size_t n = std::min<size_t>(cells.size() - off, 1 + (off * 7919) % 5000);
        d.push(cells.data() + off, weights.data() + off, n, sink);
        off += n;
    }
}

PlpDecoderConfig base_config() {
    PlpDecoderConfig c;
    c.modulation = config::Modulation::QPSK;
    c.code_rate = kRate;
    c.short_codeword = kShort;
    return c;
}

// CTI stream: kTail cells finishing an earlier FEC Block, then blocks
// FEC Blocks, then filler to flush the interleaver; Subframes start at
// the given cell positions.
struct CtiStream {
    std::vector<std::complex<float>> cells;  // after the CTI
    std::vector<L1DetailPlp> l1;             // per Subframe
    std::vector<size_t> starts;              // Subframe starts, then the end
};

constexpr size_t kTail = 1234;

CtiStream cti_stream(Transmitter& tx, size_t rows, size_t blocks, std::vector<size_t> starts) {
    std::vector<std::complex<float>> in = tx.filler(kTail);
    for (size_t b = 0; b < blocks; b++) {
        auto c = tx.block();
        in.insert(in.end(), c.begin(), c.end());
    }
    auto flush = tx.filler(rows * rows + 999);
    in.insert(in.end(), flush.begin(), flush.end());
    CtiStream s;
    SpecCti cti(rows);
    std::vector<std::complex<float>> dummy = tx.filler(1);
    size_t sf = 0;
    for (size_t i = 0; i < in.size(); i++) {
        if (sf < starts.size() && i == starts[sf]) {
            // 9.3: C = cells of the FEC Block in progress not yet input.
            L1DetailPlp p;
            p.cti_start_row = static_cast<uint16_t>(cti.row());
            size_t c = 0;
            if (i < kTail) {
                c = kTail - i;
            } else if (i < kTail + blocks * kCells) {
                c = (kCells - (i - kTail) % kCells) % kCells;
            }
            p.cti_fec_block_start =
                static_cast<uint32_t>(c + rows * ((p.cti_start_row + c) % rows));
            s.l1.push_back(p);
            sf++;
        }
        const int64_t j = cti.push(static_cast<int64_t>(i));
        s.cells.push_back(j < 0 ? dummy[0] : in[static_cast<size_t>(j)]);
    }
    s.starts = starts;
    s.starts.push_back(s.cells.size());
    return s;
}

std::vector<int> range(int a, int b) {
    std::vector<int> v;
    for (int i = a; i < b; i++) {
        v.push_back(i);
    }
    return v;
}

TEST(PlpDecoderTest, CtiFindsFecBlocksAcrossSubframes) {
    constexpr size_t kRows = 16;
    Transmitter tx(1);
    // The second Subframe starts mid-way through FEC Block 2.
    const CtiStream s = cti_stream(tx, kRows, 5, {0, kTail + 2 * kCells + 3001});
    PlpDecoderConfig c = base_config();
    c.cti = true;
    c.cti_rows = kRows;
    std::mt19937 rng(2);

    PlpDecoder all(c);
    Received rx;
    for (size_t sf = 0; sf < 2; sf++) {
        all.begin(s.l1[sf]);
        feed(all, s.cells, s.starts[sf], s.starts[sf + 1], tx.scale(), rng, tx, &rx);
    }
    EXPECT_EQ(rx.packets, range(0, 5));
    EXPECT_EQ(rx.bad, 0u);
    EXPECT_EQ(all.resyncs(), 0u);

    // Joining at the second Subframe: the first FEC Block that begins there.
    PlpDecoder late(c);
    Received rx_late;
    late.begin(s.l1[1]);
    feed(late, s.cells, s.starts[1], s.starts[2], tx.scale(), rng, tx, &rx_late);
    EXPECT_EQ(rx_late.packets, range(3, 5));
    EXPECT_EQ(rx_late.bad, 0u);
}

TEST(PlpDecoderTest, CtiStartsOverAfterAMissedSubframe) {
    constexpr size_t kRows = 16;
    Transmitter tx(3);
    // Subframe 1 (blocks 1-2) is lost; Subframe 2 starts mid-way through
    // block 3, so the next whole block is 4. The starts keep the commutator
    // positions of Subframes 1 and 2 apart.
    const size_t s1 = kTail + kCells + 400, s2 = kTail + 3 * kCells + 407;
    const CtiStream s = cti_stream(tx, kRows, 6, {0, s1, s2});
    ASSERT_NE(s.l1[1].cti_start_row, s.l1[2].cti_start_row);
    PlpDecoderConfig c = base_config();
    c.cti = true;
    c.cti_rows = kRows;
    std::mt19937 rng(4);
    PlpDecoder d(c);
    Received rx;
    d.begin(s.l1[0]);
    feed(d, s.cells, s.starts[0], s.starts[1], tx.scale(), rng, tx, &rx);
    d.begin(s.l1[2]);
    feed(d, s.cells, s.starts[2], s.starts[3], tx.scale(), rng, tx, &rx);
    // Block 0 leaves the de-interleaver within Subframe 0 (its last cell
    // goes in at kTail + kCells - 1 < s1 - Nrows (Nrows - 1)).
    EXPECT_EQ(rx.packets, (std::vector<int>{0, 4, 5}));
    EXPECT_EQ(rx.bad, 0u);
    EXPECT_EQ(d.resyncs(), 1u);
}

// Intra-Subframe HTI, no Cell Interleaver: each Subframe's interleaving
// frame splits into N_TI = 2 TI Blocks (7.1.5.1, smaller first), each
// through the TBI with N_FEC_TI_MAX columns.
TEST(PlpDecoderTest, HtiDeinterleavesEachTiBlock) {
    Transmitter tx(5);
    PlpDecoderConfig c = base_config();
    c.hti = true;
    PlpDecoder d(c);
    std::mt19937 rng(6);
    Received rx;
    const size_t blocks_max = 6, columns = 3;  // ceil(6 / 2)
    int sent = 0;
    for (size_t if_blocks : {5u, 3u}) {
        L1DetailPlp p;
        p.ti_mode = 2;
        p.hti_num_ti_blocks = 1;
        p.hti_num_fec_blocks_max = blocks_max - 1;
        p.hti_num_fec_blocks = {static_cast<uint16_t>(if_blocks - 1)};
        const size_t first = if_blocks / 2;  // the smaller TI Block
        std::vector<std::complex<float>> cells;
        for (size_t ti_blocks : {first, if_blocks - first}) {
            std::vector<std::complex<float>> in;
            std::vector<int64_t> index;
            for (size_t b = 0; b < ti_blocks; b++) {
                auto blk = tx.block();
                in.insert(in.end(), blk.begin(), blk.end());
            }
            for (size_t i = 0; i < in.size(); i++) {
                index.push_back(static_cast<int64_t>(i));
            }
            for (int64_t j : spec_tbi(index, kCells, columns, ti_blocks)) {
                cells.push_back(in[static_cast<size_t>(j)]);
            }
        }
        d.begin(p);
        feed(d, cells, 0, cells.size(), tx.scale(), rng, tx, &rx);
        sent += static_cast<int>(if_blocks);
    }
    EXPECT_EQ(rx.packets, range(0, sent));
    EXPECT_EQ(rx.bad, 0u);
}

// No time interleaving: FEC Blocks start at L1D_plp_fec_block_start; a
// Subframe signalling 0x7fff (no FEC Block begins in it, 9.3) is skipped.
// The PLP is the Core Layer of an LDM pair (6.4): cells beta (c + alpha e)
// with the Enhanced Layer 5 dB down (Table 9.24 code 10).
TEST(PlpDecoderTest, NoTimeInterleavingWithLdmCore) {
    Transmitter tx(7);
    Transmitter enhanced(8);
    PlpDecoderConfig c = base_config();
    c.ldm_alpha = std::pow(10.0, -5.0 / 20.0);
    const float alpha = static_cast<float>(c.ldm_alpha);
    const float beta = 1.0f / std::sqrt(1.0f + alpha * alpha);
    PlpDecoder d(c);
    std::mt19937 rng(9);
    Received rx;

    L1DetailPlp none;
    none.fec_block_start = 0x7fff;
    std::vector<std::complex<float>> part = tx.filler(500);
    d.begin(none);
    feed(d, part, 0, part.size(), tx.scale(), rng, tx, &rx);

    L1DetailPlp p;
    p.fec_block_start = 777;
    std::vector<std::complex<float>> cells = tx.filler(p.fec_block_start);
    for (int b = 0; b < 2; b++) {
        auto blk = tx.block();
        cells.insert(cells.end(), blk.begin(), blk.end());
    }
    const auto e = enhanced.filler(cells.size());
    for (size_t i = 0; i < cells.size(); i++) {
        cells[i] = beta * (cells[i] + alpha * e[i]);
    }
    d.begin(p);
    feed(d, cells, 0, cells.size(), tx.scale(), rng, tx, &rx);
    EXPECT_EQ(rx.packets, range(0, 2));
    EXPECT_EQ(rx.bad, 0u);
}

// LDPC runs the arithmetic of the build: in the fixed-point build the
// integer min-sum path (LdpcConfig::use_fixed_point) that
// hdl/rtl/fec/ldpc_decoder.v ports, else the float one. Near threshold the
// two paths take different numbers of iterations on the same block, which
// tells them apart.
TEST(PlpDecoderTest, LdpcUsesTheArithmeticOfTheBuild) {
#ifdef ATSC3_FIXED_POINT
    constexpr bool kFixed = true;
#else
    constexpr bool kFixed = false;
#endif
    constexpr float kLowSnr = 0.35f;  // -4.6 dB per cell
#ifdef ATSC3_FIXED_POINT
    constexpr auto kLowWeight = static_cast<ofdm::cell_weight_t>(kLowSnr * 65536.0f);
#else
    constexpr ofdm::cell_weight_t kLowWeight = kLowSnr;
#endif
    Transmitter tx(11);
    const auto blk = tx.block();
    std::mt19937 rng(1);
    std::normal_distribution<float> noise(0.0f, tx.scale() * std::sqrt(0.5f / kLowSnr));
    std::vector<sample_t> cells;
    for (const auto& c : blk) {
        cells.push_back(from_complex_float(c + std::complex<float>(noise(rng), noise(rng))));
    }
    const std::vector<ofdm::cell_weight_t> weights(cells.size(), kLowWeight);

    PlpDecoder d(base_config());
    L1DetailPlp p;
    p.fec_block_start = 0;
    d.begin(p);
    std::vector<FecBlockResult> got;
    d.push(cells.data(), weights.data(), cells.size(),
           [&](const uint8_t*, size_t, const FecBlockResult& r) { got.push_back(r); });
    ASSERT_EQ(got.size(), 1u);

    // The same block through the pieces, each tested in its own suite.
    ofdm::DemapperConfig dc;
    dc.modulation = config::Modulation::QPSK;
    dc.code_rate = kRate;
    dc.noise_variance = 1.0f;
    std::vector<int8_t> llr(2 * kCells), codeword(2 * kCells);
    ofdm::ConstellationDemapper(dc).demap_weighted(cells.data(), weights.data(), kCells,
                                                   llr.data());
    fec::BitDeinterleaver bits;
    ASSERT_TRUE(bits.configure(kRate, config::Modulation::QPSK, kShort));
    bits.deinterleave(llr.data(), codeword.data());
    size_t iterations[2];
    for (int fixed = 0; fixed < 2; fixed++) {
        fec::LdpcConfig lc;
        lc.code_rate = kRate;
        lc.short_codeword = kShort;
        lc.use_fixed_point = fixed != 0;
        iterations[fixed] = fec::LdpcDecoder(lc).decode(codeword.data()).iterations_used;
    }
    ASSERT_NE(iterations[0], iterations[1]) << "this block does not separate the two paths";
    EXPECT_EQ(got[0].ldpc_iterations, iterations[kFixed]);
}

}  // namespace
}  // namespace framing
}  // namespace atsc3
