// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// test_plp_time_deinterleaver.cc — Unit tests for
// lib/framing/plp_time_deinterleaver.h
//
// Cells are their transmit indices, so the oracle is exact: the cells out
// must be the transmitted FEC Blocks' indices in order, each block's first
// flagged. The transmitter models are written from A/322 7.1.4.1 (CTI) and
// 7.1.5.2-7.1.5.4 (Cell Interleaver, TBI), and the L1-Detail fields from
// the 9.3 definitions.

#include "framing/plp_time_deinterleaver.h"
#include "ofdm/cell_deinterleaver.h"

#include <deque>
#include <gtest/gtest.h>
#include <vector>

namespace atsc3 {
namespace framing {
namespace {

using Tdi = PlpTimeDeinterleaver<int64_t>;

// Transmitter CTI of Section 7.1.4.1: line k delays k visits; -1 is the
// initial content.
class SpecCti {
public:
    explicit SpecCti(size_t rows) : lines_(rows) {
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
    size_t row_ = 0;
};

struct Out {
    std::vector<int64_t> cells;
    std::vector<size_t> firsts;  // positions in cells flagged first
};

void push_all(Tdi& d, const std::vector<int64_t>& cells, size_t begin, size_t end, Out* out) {
    d.push(cells.data() + begin, end - begin, [out](const int64_t& c, bool first) {
        if (first) {
            out->firsts.push_back(out->cells.size());
        }
        out->cells.push_back(c);
    });
}

// L1 for a Subframe starting when the transmitter CTI is at row and the
// next FEC Block begins c cells later (9.3).
L1DetailPlp cti_l1(size_t rows, size_t row, size_t c) {
    L1DetailPlp p;
    p.ti_mode = 1;
    p.cti_start_row = static_cast<uint16_t>(row);
    p.cti_fec_block_start = static_cast<uint32_t>(c + rows * ((row + c) % rows));
    return p;
}

constexpr size_t kRows = 8;
constexpr size_t kBlock = 20;
constexpr size_t kTail = 13;  // cells before the first FEC Block

// The transmitted stream: index i, through the CTI; Subframes at starts.
struct CtiStream {
    std::vector<int64_t> cells;
    std::vector<L1DetailPlp> l1;
};

CtiStream cti_stream(size_t total, const std::vector<size_t>& starts) {
    CtiStream s;
    SpecCti cti(kRows);
    size_t sf = 0;
    for (size_t i = 0; i < total; i++) {
        if (sf < starts.size() && i == starts[sf]) {
            const size_t c = i < kTail ? kTail - i : (kBlock - (i - kTail) % kBlock) % kBlock;
            s.l1.push_back(cti_l1(kRows, cti.row(), c));
            sf++;
        }
        s.cells.push_back(cti.push(static_cast<int64_t>(i)));
    }
    return s;
}

Tdi make(bool cti, bool hti, size_t block) {
    Tdi d;
    PlpTimeDeinterleaverConfig c;
    c.block_cells = block;
    c.cti = cti;
    c.cti_rows = cti ? kRows : 0;
    c.hti = hti;
    EXPECT_TRUE(d.configure(c));
    return d;
}

void expect_blocks_from(const Out& out, int64_t first_index, size_t block) {
    ASSERT_FALSE(out.cells.empty());
    for (size_t k = 0; k < out.cells.size(); k++) {
        ASSERT_EQ(out.cells[k], first_index + static_cast<int64_t>(k)) << "cell " << k;
    }
    for (size_t k = 0; k < out.firsts.size(); k++) {
        EXPECT_EQ(out.firsts[k], k * block);
    }
    EXPECT_EQ(out.firsts.size(), (out.cells.size() + block - 1) / block);
}

TEST(PlpTimeDeinterleaverTest, ConfigureRejectsImpossibleSettings) {
    Tdi d;
    EXPECT_FALSE(d.configure({0, false, 0, false}));
    EXPECT_FALSE(d.configure({kBlock, true, 1, false}));
    EXPECT_FALSE(d.configure({kBlock, true, kRows, true}));
    EXPECT_TRUE(d.configure({kBlock, true, kRows, false}));
    EXPECT_FALSE(d.active());  // nothing until a Subframe begins
}

// The commutator carries across Subframes: the second begin() agrees and
// the FEC Blocks continue without a restart.
TEST(PlpTimeDeinterleaverTest, CtiFecBlocksContinueAcrossSubframes) {
    const size_t total = 400, split = 157;
    const CtiStream s = cti_stream(total, {0, split});
    Tdi d = make(true, false, kBlock);
    Out out;
    d.begin(s.l1[0]);
    push_all(d, s.cells, 0, split, &out);
    d.begin(s.l1[1]);
    push_all(d, s.cells, split, total, &out);
    EXPECT_EQ(d.resyncs(), 0u);
    // Every cell from the first FEC Block on that has left the CTI.
    EXPECT_EQ(out.cells.size(), total - kRows * (kRows - 1) - kTail);
    expect_blocks_from(out, kTail, kBlock);
}

// A missed Subframe shows as a start row the commutator is not at: the
// de-interleaver restarts there, and the FEC Block it had begun is never
// completed (the next cell out is flagged first).
TEST(PlpTimeDeinterleaverTest, CtiRestartAbandonsTheBlockInProgress) {
    const size_t s1 = 151, s2 = 260, total = 500;
    const CtiStream s = cti_stream(total, {0, s1, s2});
    ASSERT_NE(s.l1[1].cti_start_row, s.l1[2].cti_start_row);
    Tdi d = make(true, false, kBlock);
    Out out;
    d.begin(s.l1[0]);
    push_all(d, s.cells, 0, s1, &out);
    const size_t before = out.cells.size();
    ASSERT_NE(before % kBlock, 0u) << "the restart must fall inside a FEC Block";
    d.begin(s.l1[2]);
    push_all(d, s.cells, s2, total, &out);
    EXPECT_EQ(d.resyncs(), 1u);
    ASSERT_GT(out.cells.size(), before);
    bool flagged = false;
    for (size_t f : out.firsts) {
        flagged |= f == before;
    }
    EXPECT_TRUE(flagged) << "first cell after the restart not flagged";
    // From the restart: the first FEC Block that begins at or after s2.
    const int64_t next =
        static_cast<int64_t>(kTail + ((s2 - kTail + kBlock - 1) / kBlock) * kBlock);
    for (size_t k = before; k < out.cells.size(); k++) {
        ASSERT_EQ(out.cells[k], next + static_cast<int64_t>(k - before)) << "cell " << k;
    }
}

// 9.3 defines C as a count of cells: an F that implies C < 0 cannot come
// from a transmitter, and starting from it would emit the de-interleaver's
// initial content.
TEST(PlpTimeDeinterleaverTest, CtiSkipsAnImpossibleFecBlockStart) {
    Tdi d = make(true, false, kBlock);
    L1DetailPlp p;
    p.ti_mode = 1;
    p.cti_start_row = 2;
    p.cti_fec_block_start = 1;  // C = 1 - 8 ((2 + 1) mod 8) < 0
    d.begin(p);
    EXPECT_FALSE(d.active());
    std::vector<int64_t> cells(200, 7);
    Out out;
    push_all(d, cells, 0, cells.size(), &out);
    EXPECT_TRUE(out.cells.empty());
}

// No time interleaving: a Subframe signalling 0x7fff is skipped; FEC
// Blocks then start at L1D_plp_fec_block_start and continue across later
// Subframes whatever they signal.
TEST(PlpTimeDeinterleaverTest, NoTiStartsAtTheSignalledFecBlockStart) {
    Tdi d = make(false, false, kBlock);
    std::vector<int64_t> cells(300);
    for (size_t i = 0; i < cells.size(); i++) {
        cells[i] = static_cast<int64_t>(i);
    }
    L1DetailPlp none;
    none.fec_block_start = 0x7fff;
    Out out;
    d.begin(none);
    push_all(d, cells, 0, 50, &out);
    EXPECT_TRUE(out.cells.empty());
    L1DetailPlp p;
    p.fec_block_start = 9;
    d.begin(p);
    push_all(d, cells, 50, 130, &out);
    L1DetailPlp later;
    later.fec_block_start = 3;  // already aligned: ignored
    d.begin(later);
    push_all(d, cells, 130, 300, &out);
    expect_blocks_from(out, 59, kBlock);
    EXPECT_EQ(out.cells.size(), 300u - 59u);
}

// Transmitter Cell Interleaver of 7.1.5.2 on FEC Block r of a TI Block:
// d[q] = g[L_r(q)], L_r(q) = (L_0(q) + P(r)) mod Ncells.
std::vector<int64_t> spec_cell_interleave(const std::vector<int64_t>& g, size_t r) {
    ofdm::CellDeinterleaver perm({g.size()});
    std::vector<int64_t> d(g.size());
    const size_t p = perm.shift(r);
    for (size_t q = 0; q < g.size(); q++) {
        d[q] = g[(perm.basic_permutation(q) + p) % g.size()];
    }
    return d;
}

// Transmitter TBI of 7.1.5.4 (as in test_time_deinterleaver.cc).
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
        const size_t ri = i % nr;
        const size_t ci = (ri % nc + i / nr) % nc;
        if (nr * ci + ri >= diff * nr) {
            out.push_back(mem[ri][ci]);
        }
    }
    return out;
}

// HTI with the Cell Interleaver: 5 FEC Blocks in 2 TI Blocks (2 then 3,
// 7.1.5.1), N_FEC_TI_MAX = ceil(6 / 2) = 3. Cells past the interleaving
// frame are ignored, and the next Subframe starts afresh.
TEST(PlpTimeDeinterleaverTest, HtiSplitsTheInterleavingFrameSmallerFirst) {
    constexpr size_t kCells = 1350;  // Ncells of a 16K code at 4096QAM (Table 6.14)
    Tdi d = make(false, true, kCells);
    L1DetailPlp p;
    p.ti_mode = 2;
    p.hti_num_ti_blocks = 1;
    p.hti_num_fec_blocks_max = 5;
    p.hti_num_fec_blocks = {4};
    p.hti_cell_interleaver = 1;
    std::vector<int64_t> stream;
    int64_t index = 0;
    for (size_t nfec : {2u, 3u}) {
        std::vector<int64_t> ti;
        for (size_t r = 0; r < nfec; r++) {
            std::vector<int64_t> g(kCells);
            for (auto& v : g) {
                v = index++;
            }
            auto c = spec_cell_interleave(g, r);
            ti.insert(ti.end(), c.begin(), c.end());
        }
        auto t = spec_tbi(ti, kCells, 3, nfec);
        stream.insert(stream.end(), t.begin(), t.end());
    }
    stream.insert(stream.end(), 77, -5);  // past the interleaving frame
    Out out;
    for (int sf = 0; sf < 2; sf++) {
        d.begin(p);
        push_all(d, stream, 0, stream.size(), &out);
    }
    ASSERT_EQ(out.cells.size(), 2 * 5 * kCells);
    for (size_t k = 0; k < out.cells.size(); k++) {
        ASSERT_EQ(out.cells[k], static_cast<int64_t>(k % (5 * kCells))) << "cell " << k;
    }
    ASSERT_EQ(out.firsts.size(), 10u);
    for (size_t k = 0; k < out.firsts.size(); k++) {
        EXPECT_EQ(out.firsts[k], k * kCells);
    }
}

// Signalling more FEC Blocks than L1D_plp_HTI_num_fec_blocks_max allows:
// with 5 FEC Blocks in 2 TI Blocks and N_FEC_TI_MAX = ceil(3 / 2) = 2, the
// second TI Block (3 FEC Blocks) cannot be de-interleaved. Its cells are
// taken and dropped, ending the frame; the first TI Block still comes out.
TEST(PlpTimeDeinterleaverTest, HtiDropsATiBlockLargerThanTheMaximum) {
    constexpr size_t kCells = 64;
    Tdi d = make(false, true, kCells);
    L1DetailPlp p;
    p.ti_mode = 2;
    p.hti_num_ti_blocks = 1;
    p.hti_num_fec_blocks_max = 2;
    p.hti_num_fec_blocks = {4};
    std::vector<int64_t> stream(2 * kCells);
    for (size_t i = 0; i < stream.size(); i++) {
        stream[i] = static_cast<int64_t>(i);  // TI Block 0: 2 columns, none virtual
    }
    stream = spec_tbi(stream, kCells, 2, 2);
    stream.insert(stream.end(), 3 * kCells + 10, -9);  // TI Block 1, then past the frame
    Out out;
    d.begin(p);
    push_all(d, stream, 0, stream.size(), &out);
    ASSERT_EQ(out.cells.size(), 2 * kCells);
    for (size_t k = 0; k < out.cells.size(); k++) {
        ASSERT_EQ(out.cells[k], static_cast<int64_t>(k));
    }
}

}  // namespace
}  // namespace framing
}  // namespace atsc3
