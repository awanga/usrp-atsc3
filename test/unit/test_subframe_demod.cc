// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// test_subframe_demod.cc — Unit tests for lib/framing/subframe_demod.h
//
// The transmitter places random QPSK cells (SBS null cells zero) on the
// data carriers of ofdm::symbol_layout() (checked against Tables 7.3-7.6
// in its own tests) after the Section 7.3 frequency interleaver
// (FreqDeinterleaver::interleaving_sequence, checked in its own tests),
// and pilots of value 1 / pilot_inverse. The channel is two paths 3
// samples apart whose phase turns 0.12 rad per symbol (a residual
// frequency offset), plus complex Gaussian noise.

#include "config/atsc3_config.h"
#include "framing/subframe_demod.h"
#include "ofdm/preamble.h"

#include <cmath>
#include <complex>
#include <gtest/gtest.h>
#include <random>
#include <vector>

namespace atsc3 {
namespace framing {
namespace {

using cd = std::complex<double>;

sample_t q(cd v) {
#ifdef ATSC3_FIXED_POINT
    return sample_t(float_to_q15(static_cast<float>(v.real())),
                    float_to_q15(static_cast<float>(v.imag())));
#else
    return sample_t(static_cast<float>(v.real()), static_cast<float>(v.imag()));
#endif
}

cd to_cd(sample_t s) {
#ifdef ATSC3_FIXED_POINT
    return cd(q15_to_float(s.real()), q15_to_float(s.imag()));
#else
    return cd(s.real(), s.imag());
#endif
}

double weight(ofdm::cell_weight_t w) {
#ifdef ATSC3_FIXED_POINT
    return static_cast<double>(w) / 65536.0;
#else
    return w;
#endif
}

constexpr double kTurn = 0.12;  // channel phase step per symbol

cd channel(size_t k, size_t l) {
    return 0.2 * std::exp(cd(0.0, 0.7 + kTurn * static_cast<double>(l))) *
           (1.0 + 0.3 * std::exp(cd(0.0, -2.0 * M_PI * 3.0 * static_cast<double>(k) / 8192.0)));
}

// ch25's first Subframe: 8K, Cred 3, SP12_4, boost 1, SBS at both ends
// with 747 null cells, frequency interleaving after 2 Preamble symbols.
SubframeDemodConfig ch25_like(size_t num_symbols) {
    SubframeDemodConfig c;
    c.shape.fft_size = 8192;
    c.shape.reduced_carriers = 3;
    c.shape.pattern = config::PilotPattern::SP12_4;
    c.shape.scattered_pilot_boost = 1;
    c.shape.num_symbols = num_symbols;
    c.shape.sbs_first = true;
    c.shape.sbs_last = true;
    c.shape.sbs_null_cells = 747;
    c.frequency_interleaver = true;
    c.first_symbol_index = 2;
    return c;
}

struct Tx {
    std::vector<std::vector<sample_t>> bins;  // per symbol
    std::vector<std::vector<cd>> cells;       // active cells, data-cell order
    std::vector<std::vector<double>> snr;     // |H|^2 / sigma2 per active cell
};

Tx transmit(const SubframeDemodConfig& c, double sigma2, std::mt19937& rng) {
    const size_t n = c.shape.fft_size;
    const size_t noc = ofdm::num_carriers(n, c.shape.reduced_carriers);
    const size_t first = n / 2 - (noc - 1) / 2;
    std::uniform_int_distribution<int> bit(0, 1);
    std::normal_distribution<double> noise(0.0, std::sqrt(sigma2 / 2.0));
    const double s = 1.0 / std::sqrt(2.0);
    Tx t;
    for (size_t l = 0; l < c.shape.num_symbols; ++l) {
        ofdm::SymbolLayout lay;
        EXPECT_TRUE(ofdm::symbol_layout(c.shape, l, &lay));
        const size_t nd = lay.data.size();
        std::vector<cd> x(nd, 0.0);
        for (size_t i = lay.null_low; i + lay.null_high < nd; ++i) {
            x[i] = cd(bit(rng) ? s : -s, bit(rng) ? s : -s);
        }
        std::vector<uint32_t> h(nd);
        ofdm::FreqDeinterleaver fi;
        fi.interleaving_sequence(c.first_symbol_index + l, nd, h.data());
        std::vector<cd> freq(noc, 0.0);
        std::vector<uint32_t> carrier_of(nd);  // cell i is sent on carrier_of[i]
        for (size_t p = 0; p < nd; ++p) {
            freq[lay.data[p]] = x[h[p]];  // a[p] = x[H_l(p)] (8K)
            carrier_of[h[p]] = lay.data[p];
        }
        for (size_t i = 0; i < lay.pilots.size(); ++i) {
            freq[lay.pilots[i]] = 1.0 / to_cd(lay.pilot_inverse[i]).real();
        }
        std::vector<sample_t> bins(n, sample_t{});
        for (size_t k = 0; k < noc; ++k) {
            bins[first + k] = q(channel(k, l) * freq[k] + cd(noise(rng), noise(rng)));
        }
        t.bins.push_back(bins);
        std::vector<cd> active;
        std::vector<double> snr;
        for (size_t i = lay.null_low; i + lay.null_high < nd; ++i) {
            active.push_back(x[i]);
            snr.push_back(std::norm(channel(carrier_of[i], l)) / sigma2);
        }
        t.cells.push_back(active);
        t.snr.push_back(snr);
    }
    return t;
}

// Cells come back in data-cell order once Dy - 1 = 3 symbols have followed
// (all at the end), with the SBS nulls dropped.
TEST(SubframeDemodTest, RecoversCellsInDataCellOrder) {
    const SubframeDemodConfig c = ch25_like(12);
    SubframeDemodulator demod(c);
    std::mt19937 rng(3);
    const Tx t = transmit(c, 0.0, rng);
    EXPECT_EQ(demod.num_cells(0), 6026u - 747u);  // Table 7.6
    EXPECT_EQ(demod.num_cells(1), 6437u);         // Table 7.4
    EXPECT_EQ(demod.total_cells(), 2 * (6026u - 747u) + 10 * 6437u);
    std::vector<sample_t> cells(8192);
    size_t popped = 0;
    for (size_t l = 0; l < 12; ++l) {
        ASSERT_TRUE(demod.push(t.bins[l].data()));
        size_t m = 99;
        while (demod.pop(cells.data(), nullptr, &m)) {
            EXPECT_EQ(m, popped);
            EXPECT_EQ(l, std::min<size_t>(m + 3, 11)) << "symbol " << m << " out too early or late";
            double worst = 0.0;
            for (size_t i = 0; i < t.cells[m].size(); ++i) {
                worst = std::max(worst, std::abs(to_cd(cells[i]) - t.cells[m][i]));
            }
#ifdef ATSC3_FIXED_POINT
            EXPECT_LT(worst, 0.1) << "symbol " << m;
#else
            // Linear interpolation of the turning channel: 1 - cos(2 x 0.12)
            // = 0.029 at the middle of a Dy = 4 gap.
            EXPECT_LT(worst, 0.04) << "symbol " << m;
#endif
            popped++;
        }
    }
    EXPECT_EQ(popped, 12u);
    EXPECT_FALSE(demod.push(t.bins[0].data()));
}

// Each cell's weight is its SNR |H_k|^2 / sigma2 (about 8 dB here).
TEST(SubframeDemodTest, WeightsAreTheCellSnr) {
    const SubframeDemodConfig c = ch25_like(8);
    SubframeDemodulator demod(c);
    std::mt19937 rng(9);
    const double sigma2 = 0.008;
    const Tx t = transmit(c, sigma2, rng);
    std::vector<sample_t> cells(8192);
    std::vector<ofdm::cell_weight_t> w(8192);
    double sum = 0.0, sum2 = 0.0, n = 0.0;
    size_t m = 0;
    for (size_t l = 0; l < 8; ++l) {
        ASSERT_TRUE(demod.push(t.bins[l].data()));
        while (demod.pop(cells.data(), w.data(), &m)) {
            for (size_t i = 0; i < t.snr[m].size(); ++i) {
                const double e = 10.0 * std::log10(weight(w[i]) / t.snr[m][i]);
                sum += e;
                sum2 += e * e;
                n += 1.0;
            }
        }
    }
    EXPECT_NEAR(sum / n, 0.0, 0.5);
    EXPECT_LT(std::sqrt(sum2 / n), 1.5);
}

// A pushed symbol waits for its pop: the rings hold only Dy symbols.
TEST(SubframeDemodTest, PushWaitsForPop) {
    const SubframeDemodConfig c = ch25_like(10);
    SubframeDemodulator demod(c);
    std::vector<sample_t> bins(8192, sample_t{}), cells(8192);
    for (size_t l = 0; l < 4; ++l) {
        ASSERT_TRUE(demod.push(bins.data()));
    }
    EXPECT_FALSE(demod.push(bins.data()));
    EXPECT_TRUE(demod.pop(cells.data(), nullptr));
    EXPECT_TRUE(demod.push(bins.data()));
}

TEST(SubframeDemodTest, RejectsShapesOutsideTheSpec) {
    SubframeDemodConfig c = ch25_like(10);
    c.shape.fft_size = 32768;
    c.shape.pattern = config::PilotPattern::SP4_2;
    EXPECT_THROW(SubframeDemodulator d(c), std::invalid_argument);
    c = ch25_like(0);
    EXPECT_THROW(SubframeDemodulator d(c), std::invalid_argument);
}

}  // namespace
}  // namespace framing
}  // namespace atsc3
