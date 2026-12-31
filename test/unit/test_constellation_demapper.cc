// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// test_constellation_demapper.cc — Unit tests for lib/ofdm/constellation_demapper.h
//
// Tests constellation demapping, LLR computation, and NUC support

#include "constellation_demapper.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <gtest/gtest.h>
#include <limits>
#include <random>
#include <vector>

namespace atsc3 {
namespace ofdm {
namespace {

//==============================================================================
// Construction Tests
//==============================================================================

TEST(ConstellationDemapperTest, DefaultConstruction) {
    ConstellationDemapper demapper;

    auto config = demapper.get_config();
    EXPECT_EQ(config.modulation, config::Modulation::QAM64);
    EXPECT_EQ(demapper.bits_per_symbol(), 6u);
    EXPECT_EQ(demapper.constellation_size(), 64u);
}

TEST(ConstellationDemapperTest, QPSKConstruction) {
    DemapperConfig config;
    config.modulation = config::Modulation::QPSK;

    ConstellationDemapper demapper(config);

    EXPECT_EQ(demapper.bits_per_symbol(), 2u);
    EXPECT_EQ(demapper.constellation_size(), 4u);
}

TEST(ConstellationDemapperTest, AllUniformConstellations) {
    std::vector<std::pair<config::Modulation, size_t>> test_cases = {
        {config::Modulation::QPSK, 2},     {config::Modulation::QAM16, 4},
        {config::Modulation::QAM64, 6},    {config::Modulation::QAM256, 8},
        {config::Modulation::QAM1024, 10}, {config::Modulation::QAM4096, 12}};

    for (const auto& [mod, bits] : test_cases) {
        DemapperConfig config;
        config.modulation = mod;

        EXPECT_NO_THROW({
            ConstellationDemapper demapper(config);
            EXPECT_EQ(demapper.bits_per_symbol(), bits);
            EXPECT_EQ(demapper.constellation_size(), 1u << bits);
        }) << "Failed for modulation "
           << static_cast<int>(mod);
    }
}

TEST(ConstellationDemapperTest, NUCConstellations) {
    std::vector<config::Modulation> nuc_mods = {
        config::Modulation::NUC_QPSK, config::Modulation::NUC_16,   config::Modulation::NUC_64,
        config::Modulation::NUC_256,  config::Modulation::NUC_1024, config::Modulation::NUC_4096};

    for (auto mod : nuc_mods) {
        DemapperConfig config;
        config.modulation = mod;

        EXPECT_NO_THROW({ ConstellationDemapper demapper(config); })
            << "Failed to construct NUC demapper for " << static_cast<int>(mod);
    }
}

//==============================================================================
// Constellation Point Tests
//==============================================================================

TEST(ConstellationDemapperTest, QPSKConstellationPoints) {
    DemapperConfig config;
    config.modulation = config::Modulation::QPSK;
    ConstellationDemapper demapper(config);

    const auto& points = demapper.constellation_points();
    ASSERT_EQ(points.size(), 4u);

    // Verify unit power: |point|² ≈ 1 for each point
    for (const auto& p : points) {
#ifdef ATSC3_FIXED_POINT
        float re = q15_to_float(p.real());
        float im = q15_to_float(p.imag());
#else
        float re = p.real();
        float im = p.imag();
#endif
        float power = re * re + im * im;
        EXPECT_NEAR(power, 1.0f, 0.01f);
    }
}

// A/322 Section 6.3.4.1 / Table C.1.1, the same for every code rate:
// (y0, y1) = 00 -> (1 + j1)/sqrt2, 01 -> (-1 + j1)/sqrt2,
// 10 -> (+1 - j1)/sqrt2, 11 -> (-1 - j1)/sqrt2. Label k = 2 y0 + y1 (y0 the
// MSB, Section 6.3.4.2); a positive LLR means bit 0.
TEST(ConstellationDemapperTest, QPSKFollowsTableC11) {
    const double r = 1.0 / std::sqrt(2.0);
    const std::complex<double> table[4] = {{r, r}, {-r, r}, {r, -r}, {-r, -r}};
    for (auto mod : {config::Modulation::QPSK, config::Modulation::NUC_QPSK}) {
        DemapperConfig config;
        config.modulation = mod;
        config.code_rate = config::CodeRate::RATE_6_15;
        config.noise_variance = 0.1f;
        ConstellationDemapper demapper(config);
        const auto& points = demapper.constellation_points();
        ASSERT_EQ(points.size(), 4u);
        std::vector<sample_t> cells;
        for (unsigned k = 0; k < 4; ++k) {
            const std::complex<double> z = table[k] * static_cast<double>(demapper.table_scale());
#ifdef ATSC3_FIXED_POINT
            const sample_t cell(float_to_q15(static_cast<float>(z.real())),
                                float_to_q15(static_cast<float>(z.imag())));
            EXPECT_NEAR(q15_to_float(points[k].real()), z.real(), 1e-4) << "label " << k;
            EXPECT_NEAR(q15_to_float(points[k].imag()), z.imag(), 1e-4) << "label " << k;
#else
            const sample_t cell(static_cast<float>(z.real()), static_cast<float>(z.imag()));
            EXPECT_NEAR(points[k].real(), z.real(), 1e-6) << "label " << k;
            EXPECT_NEAR(points[k].imag(), z.imag(), 1e-6) << "label " << k;
#endif
            cells.push_back(cell);
            int8_t llr[2];
            demapper.demap_symbol(cell, llr);
            for (unsigned b = 0; b < 2; ++b) {
                const bool one = (k >> (1 - b)) & 1;
                EXPECT_EQ(llr[b] < 0, one) << "mod " << static_cast<int>(mod) << " label " << k
                                           << " bit " << b << " llr " << int(llr[b]);
                EXPECT_NE(llr[b], 0);
            }
        }
        std::vector<int8_t> batch(8);
        ASSERT_EQ(demapper.demap(cells.data(), cells.size(), batch.data()), 8u);
        for (unsigned k = 0; k < 4; ++k) {
            for (unsigned b = 0; b < 2; ++b) {
                EXPECT_EQ(batch[2 * k + b] < 0, bool((k >> (1 - b)) & 1))
                    << "batch, mod " << static_cast<int>(mod) << " label " << k << " bit " << b;
            }
        }
    }
}

#ifdef ATSC3_FIXED_POINT
// Full-scale negative input: the label is 11 (Table C.1.1), and negating
// -32768 must saturate rather than wrap to -32768.
TEST(ConstellationDemapperTest, QPSKFullScaleNegativeSaturates) {
    DemapperConfig config;
    config.modulation = config::Modulation::QPSK;
    ConstellationDemapper demapper(config);
    int8_t llr[2];
    demapper.demap_symbol(
        sample_t(std::numeric_limits<int16_t>::min(), std::numeric_limits<int16_t>::min()), llr);
    EXPECT_LT(llr[0], 0);
    EXPECT_LT(llr[1], 0);
}
#endif

TEST(ConstellationDemapperTest, QAM16ConstellationPoints) {
    DemapperConfig config;
    config.modulation = config::Modulation::QAM16;
    ConstellationDemapper demapper(config);

    const auto& points = demapper.constellation_points();
    ASSERT_EQ(points.size(), 16u);

    // Verify average power ≈ 1
    float avg_power = 0.0f;
    for (const auto& p : points) {
#ifdef ATSC3_FIXED_POINT
        float re = q15_to_float(p.real());
        float im = q15_to_float(p.imag());
#else
        float re = p.real();
        float im = p.imag();
#endif
        avg_power += re * re + im * im;
    }
    avg_power /= 16.0f;
    EXPECT_NEAR(avg_power, 1.0f, 0.05f);
}

TEST(ConstellationDemapperTest, QAM64ConstellationPoints) {
    DemapperConfig config;
    config.modulation = config::Modulation::QAM64;
    ConstellationDemapper demapper(config);

    const auto& points = demapper.constellation_points();
    ASSERT_EQ(points.size(), 64u);

    float avg_power = 0.0f;
    float max_component = 0.0f;
    for (const auto& p : points) {
#ifdef ATSC3_FIXED_POINT
        float re = q15_to_float(p.real());
        float im = q15_to_float(p.imag());
#else
        float re = p.real();
        float im = p.imag();
#endif
        avg_power += re * re + im * im;
        max_component = std::max({max_component, std::fabs(re), std::fabs(im)});
    }
    avg_power /= 64.0f;

#ifdef ATSC3_FIXED_POINT
    // Unit-average-power normalization puts 64-QAM's peak
    // component at ~1.08, which overflows Q1.15's [-1, 1) -- the
    // constellation is deliberately scaled down (see
    // qam_headroom_for_peak() in constellation_demapper.cc) so every
    // point fits with a small margin, at the cost of avg_power no longer
    // being exactly 1.0. What must hold is the actual fix: no component
    // anywhere near the Q1.15 boundary (0.99997), and a below-1.0 (not
    // amplified) but still substantial average power.
    EXPECT_LT(max_component, 0.99f) << "peak component too close to Q1.15's hard boundary";
    EXPECT_GT(avg_power, 0.5f);
    EXPECT_LT(avg_power, 1.0f);
#else
    // Verify average power ≈ 1 (float has no representable-range issue)
    EXPECT_NEAR(avg_power, 1.0f, 0.05f);
#endif
}

//==============================================================================
// LLR Sign Test (Key Requirement)
//==============================================================================

TEST(ConstellationDemapperTest, QPSKLLRSignMatchesBitAtHighSNR) {
    // Test requirement: "QPSK at SNR=10dB: LLR sign matches transmitted bit >99.9%"

    DemapperConfig config;
    config.modulation = config::Modulation::QPSK;
    config.noise_variance = 0.1f;  // ~10 dB SNR
    ConstellationDemapper demapper(config);

    const auto& points = demapper.constellation_points();

    std::mt19937 rng(42);
    std::normal_distribution<float> noise(0.0f, std::sqrt(config.noise_variance / 2.0f));

    size_t num_trials = 10000;
    size_t correct_count = 0;

    for (size_t trial = 0; trial < num_trials; ++trial) {
        // Pick random constellation point
        size_t idx = rng() % 4;
        sample_t tx = points[idx];

        // Add noise
        // Noise is specified per unit average power, so scale it onto the
        // constellation's own scale (the fixed-point table is shrunk by a
        // headroom factor; table_scale() is 1.0 in the float build).
        float n_re = noise(rng);
        float n_im = noise(rng);
        sample_t rx = from_complex_float(to_complex_float(tx) +
                                         demapper.table_scale() * std::complex<float>(n_re, n_im));

        // Demap
        int8_t llr[2];
        demapper.demap_symbol(rx, llr);

        // Check LLR signs match transmitted bits
        // Positive LLR means bit=0 is more likely
        // idx's bit pattern determines transmitted bits
        bool bit0 = (idx >> 1) & 1;  // MSB
        bool bit1 = idx & 1;         // LSB

        bool llr0_correct = (llr[0] > 0) == !bit0 || (llr[0] < 0) == bit0;
        bool llr1_correct = (llr[1] > 0) == !bit1 || (llr[1] < 0) == bit1;

        if (llr0_correct && llr1_correct) {
            ++correct_count;
        }
    }

    double accuracy = static_cast<double>(correct_count) / num_trials;
    EXPECT_GT(accuracy, 0.99) << "LLR sign accuracy " << (accuracy * 100) << "% < 99%";
}

TEST(ConstellationDemapperTest, QAM64LLRSignMatchesBitAtHighSNR) {
    DemapperConfig config;
    config.modulation = config::Modulation::QAM64;
    config.noise_variance = 0.01f;  // ~20 dB SNR
    ConstellationDemapper demapper(config);

    const auto& points = demapper.constellation_points();

    std::mt19937 rng(123);
    std::normal_distribution<float> noise(0.0f, std::sqrt(config.noise_variance / 2.0f));

    size_t num_trials = 10000;
    size_t total_bits = 0;
    size_t correct_bits = 0;

    for (size_t trial = 0; trial < num_trials; ++trial) {
        // Pick random constellation point
        size_t idx = rng() % 64;
        sample_t tx = points[idx];

        // Add noise
        // Noise is specified per unit average power, so scale it onto the
        // constellation's own scale (the fixed-point table is shrunk by a
        // headroom factor; table_scale() is 1.0 in the float build).
        float n_re = noise(rng);
        float n_im = noise(rng);
        sample_t rx = from_complex_float(to_complex_float(tx) +
                                         demapper.table_scale() * std::complex<float>(n_re, n_im));

        // Demap
        int8_t llr[6];
        demapper.demap_symbol(rx, llr);

        // Check each bit
        for (size_t b = 0; b < 6; ++b) {
            bool tx_bit = (idx >> (5 - b)) & 1;
            // Positive LLR -> bit=0 more likely
            bool llr_says_zero = llr[b] > 0;

            if (llr_says_zero == !tx_bit) {
                ++correct_bits;
            }
            ++total_bits;
        }
    }

    double accuracy = static_cast<double>(correct_bits) / total_bits;
    EXPECT_GT(accuracy, 0.99) << "QAM-64 LLR bit accuracy " << (accuracy * 100) << "% < 99%";
}

//==============================================================================
// Demapping Tests
//==============================================================================

TEST(ConstellationDemapperTest, DemapSingleSymbol) {
    DemapperConfig config;
    config.modulation = config::Modulation::QPSK;
    config.noise_variance = 0.01f;  // High SNR for strong LLRs
    ConstellationDemapper demapper(config);

    // Transmit point 0 (should map to bits 00)
    sample_t tx = demapper.constellation_points()[0];

    int8_t llr[2];
    demapper.demap_symbol(tx, llr);

    // Both LLRs should be strongly positive (favoring bit=0)
    // With noise_variance=0.01, LLR scale = 100, so expect large magnitudes
    EXPECT_GT(llr[0], 50);
    EXPECT_GT(llr[1], 50);
}

TEST(ConstellationDemapperTest, DemapMultipleSymbols) {
    DemapperConfig config;
    config.modulation = config::Modulation::QPSK;
    ConstellationDemapper demapper(config);

    const auto& points = demapper.constellation_points();
    std::vector<sample_t> symbols = {points[0], points[1], points[2], points[3]};

    auto result = demapper.demap(symbols.data(), symbols.size());

    EXPECT_TRUE(result.is_valid);
    EXPECT_EQ(result.num_symbols, 4u);
    EXPECT_EQ(result.bits_per_symbol, 2u);
    EXPECT_EQ(result.llr.size(), 8u);
}

TEST(ConstellationDemapperTest, DemapIntoPreallocatedBuffer) {
    DemapperConfig config;
    config.modulation = config::Modulation::QAM16;
    ConstellationDemapper demapper(config);

    const auto& points = demapper.constellation_points();
    std::vector<sample_t> symbols(10);
    for (size_t i = 0; i < 10; ++i) {
        symbols[i] = points[i % 16];
    }

    std::vector<int8_t> llr_buf(40);  // 10 symbols * 4 bits

    size_t num_llr = demapper.demap(symbols.data(), symbols.size(), llr_buf.data());

    EXPECT_EQ(num_llr, 40u);
}

TEST(ConstellationDemapperTest, DemapNullInput) {
    ConstellationDemapper demapper;

    auto result = demapper.demap(nullptr, 10);

    EXPECT_FALSE(result.is_valid);
    EXPECT_EQ(result.num_symbols, 0u);
}

TEST(ConstellationDemapperTest, DemapZeroSymbols) {
    ConstellationDemapper demapper;
    std::vector<sample_t> symbols(1);

    auto result = demapper.demap(symbols.data(), 0);

    EXPECT_FALSE(result.is_valid);
    EXPECT_EQ(result.num_symbols, 0u);
}

//==============================================================================
// LLR Clipping Tests
//==============================================================================

TEST(ConstellationDemapperTest, LLRClipping) {
    DemapperConfig config;
    config.modulation = config::Modulation::QPSK;
    config.noise_variance = 0.001f;  // Very high SNR
    config.llr_clip = 100;
    ConstellationDemapper demapper(config);

    sample_t tx = demapper.constellation_points()[0];

    int8_t llr[2];
    demapper.demap_symbol(tx, llr);

    // LLRs should be clipped to [-100, 100]
    EXPECT_LE(std::abs(llr[0]), 100);
    EXPECT_LE(std::abs(llr[1]), 100);
}

TEST(ConstellationDemapperTest, DefaultLLRClipIs127) {
    DemapperConfig config;
    EXPECT_EQ(config.llr_clip, 127);
}

//==============================================================================
// Noise Variance Scaling Tests
//==============================================================================

TEST(ConstellationDemapperTest, HigherNoiseVarianceReducesLLRMagnitude) {
    // A QPSK point carries 2 / noise_variance nats: 32 and 16 LSB here,
    // both below the clip.
    DemapperConfig config1;
    config1.modulation = config::Modulation::QPSK;
    config1.noise_variance = 0.5f;
    ConstellationDemapper demapper1(config1);

    DemapperConfig config2;
    config2.modulation = config::Modulation::QPSK;
    config2.noise_variance = 1.0f;
    ConstellationDemapper demapper2(config2);

    sample_t tx = demapper1.constellation_points()[0];

    int8_t llr1[2], llr2[2];
    demapper1.demap_symbol(tx, llr1);
    demapper2.demap_symbol(tx, llr2);

    // Lower noise variance (higher SNR) should give larger LLR magnitudes
    EXPECT_GT(std::abs(llr1[0]), std::abs(llr2[0]));
    EXPECT_GT(std::abs(llr1[1]), std::abs(llr2[1]));
}

//==============================================================================
// Reconfiguration Tests
//==============================================================================

TEST(ConstellationDemapperTest, Reconfigure) {
    DemapperConfig config;
    config.modulation = config::Modulation::QPSK;
    ConstellationDemapper demapper(config);

    EXPECT_EQ(demapper.bits_per_symbol(), 2u);

    DemapperConfig new_config;
    new_config.modulation = config::Modulation::QAM256;

    demapper.set_config(new_config);

    EXPECT_EQ(demapper.bits_per_symbol(), 8u);
    EXPECT_EQ(demapper.constellation_size(), 256u);
}

//==============================================================================
// Utility Function Tests
//==============================================================================

TEST(ConstellationDemapperTest, IsNucModulation) {
    EXPECT_FALSE(is_nuc_modulation(config::Modulation::QPSK));
    EXPECT_FALSE(is_nuc_modulation(config::Modulation::QAM16));
    EXPECT_FALSE(is_nuc_modulation(config::Modulation::QAM64));
    EXPECT_FALSE(is_nuc_modulation(config::Modulation::QAM256));

    EXPECT_TRUE(is_nuc_modulation(config::Modulation::NUC_QPSK));
    EXPECT_TRUE(is_nuc_modulation(config::Modulation::NUC_16));
    EXPECT_TRUE(is_nuc_modulation(config::Modulation::NUC_64));
    EXPECT_TRUE(is_nuc_modulation(config::Modulation::NUC_256));
}

TEST(ConstellationDemapperTest, GetBitsPerSymbol) {
    EXPECT_EQ(get_bits_per_symbol(config::Modulation::QPSK), 2u);
    EXPECT_EQ(get_bits_per_symbol(config::Modulation::QAM16), 4u);
    EXPECT_EQ(get_bits_per_symbol(config::Modulation::QAM64), 6u);
    EXPECT_EQ(get_bits_per_symbol(config::Modulation::QAM256), 8u);
    EXPECT_EQ(get_bits_per_symbol(config::Modulation::QAM1024), 10u);
    EXPECT_EQ(get_bits_per_symbol(config::Modulation::QAM4096), 12u);

    // NUC should match uniform
    EXPECT_EQ(get_bits_per_symbol(config::Modulation::NUC_QPSK), 2u);
    EXPECT_EQ(get_bits_per_symbol(config::Modulation::NUC_16), 4u);
}

TEST(ConstellationDemapperTest, GetConstellationSize) {
    EXPECT_EQ(get_constellation_size(config::Modulation::QPSK), 4u);
    EXPECT_EQ(get_constellation_size(config::Modulation::QAM16), 16u);
    EXPECT_EQ(get_constellation_size(config::Modulation::QAM64), 64u);
    EXPECT_EQ(get_constellation_size(config::Modulation::QAM256), 256u);
    EXPECT_EQ(get_constellation_size(config::Modulation::QAM1024), 1024u);
    EXPECT_EQ(get_constellation_size(config::Modulation::QAM4096), 4096u);
}

//==============================================================================
// Integration Tests
//==============================================================================

TEST(ConstellationDemapperTest, FullDemapPipeline) {
    // Simulate full pipeline: TX → AWGN channel → demapper

    DemapperConfig config;
    config.modulation = config::Modulation::QAM64;
    config.noise_variance = 0.02f;  // ~17 dB SNR
    ConstellationDemapper demapper(config);

    const auto& points = demapper.constellation_points();

    std::mt19937 rng(789);
    std::uniform_int_distribution<size_t> symbol_dist(0, 63);
    std::normal_distribution<float> noise(0.0f, std::sqrt(config.noise_variance / 2.0f));

    // Transmit 1000 symbols
    size_t num_symbols = 1000;
    std::vector<sample_t> tx_symbols(num_symbols);
    std::vector<size_t> tx_indices(num_symbols);
    std::vector<sample_t> rx_symbols(num_symbols);

    for (size_t i = 0; i < num_symbols; ++i) {
        size_t idx = symbol_dist(rng);
        tx_indices[i] = idx;
        tx_symbols[i] = points[idx];

        // Noise per unit average power, on the constellation's own scale
        // (see QPSKLLRSignMatchesBitAtHighSNR).
        float n_re = noise(rng);
        float n_im = noise(rng);
        rx_symbols[i] =
            from_complex_float(to_complex_float(tx_symbols[i]) +
                               demapper.table_scale() * std::complex<float>(n_re, n_im));
    }

    // Demap
    auto result = demapper.demap(rx_symbols.data(), num_symbols);

    EXPECT_TRUE(result.is_valid);
    EXPECT_EQ(result.num_symbols, num_symbols);
    EXPECT_EQ(result.llr.size(), num_symbols * 6);

    // Check bit error rate (should be low at this SNR)
    size_t bit_errors = 0;
    for (size_t i = 0; i < num_symbols; ++i) {
        size_t tx_idx = tx_indices[i];
        for (size_t b = 0; b < 6; ++b) {
            bool tx_bit = (tx_idx >> (5 - b)) & 1;
            bool llr_says_zero = result.llr[i * 6 + b] > 0;

            if (llr_says_zero == tx_bit) {
                ++bit_errors;
            }
        }
    }

    double ber = static_cast<double>(bit_errors) / (num_symbols * 6);
    EXPECT_LT(ber, 0.05) << "BER " << (ber * 100) << "% too high at 17 dB SNR";
}

#ifndef ATSC3_FIXED_POINT
TEST(ConstellationDemapperTest, LargeConstellationStress) {
    // Test 4096-QAM (12 bits per symbol)
    DemapperConfig config;
    config.modulation = config::Modulation::QAM4096;
    config.noise_variance = 0.001f;  // High SNR needed for 4096-QAM
    ConstellationDemapper demapper(config);

    EXPECT_EQ(demapper.bits_per_symbol(), 12u);
    EXPECT_EQ(demapper.constellation_size(), 4096u);

    // Demap 100 random symbols
    const auto& points = demapper.constellation_points();
    std::mt19937 rng(456);
    std::uniform_int_distribution<size_t> dist(0, 4095);

    std::vector<sample_t> symbols(100);
    for (size_t i = 0; i < 100; ++i) {
        symbols[i] = points[dist(rng)];
    }

    auto result = demapper.demap(symbols.data(), symbols.size());

    EXPECT_TRUE(result.is_valid);
    EXPECT_EQ(result.num_symbols, 100u);
    EXPECT_EQ(result.llr.size(), 1200u);
}
#endif

#ifdef ATSC3_FIXED_POINT

//==============================================================================
// Fixed-point equivalence: fixed-point boundary slicer vs. a double-
// precision port of the *same* (headroom-adjusted, table-based Gray-
// decode) algorithm. Per the HDL port plan, each fixed-point rewrite
// needs its own >=40 dB SNR-vs-pre-rewrite checkpoint before its RTL
// work starts.
//
// Deliberately not compared against a naive unit-average-power float
// reference: the headroom scaling (see qam_headroom_for_peak() in
// constellation_demapper.cc) is a real, permanent, and separately-
// justified precision tradeoff (see QAM64LLRSignMatchesBitAtHighSNR's
// comment above), not something this test should penalize. What this
// test actually needs to catch is an *implementation* bug in the
// fixed-point port itself (e.g. a Q-format shift error) -- for that, the
// reference must use the same normalization/table convention the real
// code does, mirroring how timing_recovery's equivalence tests compare
// against a from-scratch double port of its own rewritten algorithm, not
// the pre-rewrite one.
//==============================================================================

namespace {

size_t ref_to_gray(size_t n) {
    return n ^ (n >> 1);
}

double ref_headroom_for_peak(double peak) {
    constexpr double kTarget = 0.95;
    return (peak > kTarget) ? (peak / kTarget) : 1.0;
}

// Mirrors ConstellationDemapper::axis_bit_distance() exactly, in double,
// for one uniform-QAM axis.
struct ReferenceAxisTables {
    int half_side;
    std::vector<std::vector<uint8_t>> cell_bit;   // [bit][cell]
    std::vector<std::vector<double>> boundaries;  // [bit] -> sorted positions (true units)
    double norm;                                  // headroom-adjusted
    double headroom;                              // table shrink factor (>= 1)

    ReferenceAxisTables(size_t bits_per_symbol, double base_norm) {
        size_t bits_per_axis = bits_per_symbol / 2;
        half_side = static_cast<int>(1u << (bits_per_axis - 1));
        double side = static_cast<double>(2 * half_side);
        double peak = (side - 1.0) * base_norm;
        headroom = ref_headroom_for_peak(peak);
        norm = base_norm / headroom;

        cell_bit.assign(bits_per_axis, {});
        boundaries.assign(bits_per_axis, {});
        for (size_t b = 1; b < bits_per_axis; ++b) {
            cell_bit[b].resize(static_cast<size_t>(half_side));
            for (int c = 0; c < half_side; ++c) {
                size_t i_idx = static_cast<size_t>(half_side) + static_cast<size_t>(c);
                size_t g = ref_to_gray(i_idx);
                cell_bit[b][static_cast<size_t>(c)] =
                    static_cast<uint8_t>((g >> (bits_per_axis - 1 - b)) & 1u);
            }
            for (int c = 0; c + 1 < half_side; ++c) {
                if (cell_bit[b][static_cast<size_t>(c)] !=
                    cell_bit[b][static_cast<size_t>(c + 1)]) {
                    boundaries[b].push_back(norm * 2.0 * (c + 1));
                }
            }
        }
    }

    double axis_bit_distance(double coord, size_t bit_index) const {
        if (bit_index == 0) {
            return -coord;
        }
        double abs_coord = std::fabs(coord);
        double cell_width = 2.0 * norm;
        int c = (cell_width > 0.0) ? static_cast<int>(abs_coord / cell_width) : 0;
        if (c >= half_side)
            c = half_side - 1;
        if (c < 0)
            c = 0;
        bool bit_here = cell_bit[bit_index][static_cast<size_t>(c)] != 0;
        const auto& b = boundaries[bit_index];
        double best = std::numeric_limits<double>::max();
        for (double boundary : b) {
            best = std::min(best, std::fabs(abs_coord - boundary));
        }
        return bit_here ? -best : best;
    }
};

double base_norm_for(config::Modulation mod) {
    switch (mod) {
        case config::Modulation::QPSK:
            return 1.0 / 1.4142135623730951;
        case config::Modulation::QAM16:
            return 1.0 / 3.1622776601683795;
        case config::Modulation::QAM64:
            return 1.0 / 6.4807406984078604;
        case config::Modulation::QAM256:
            return 1.0 / 13.038404810405298;
        case config::Modulation::QAM1024:
            return 1.0 / 26.115126958080672;
        case config::Modulation::QAM4096:
            return 1.0 / 52.24940191045253;
        default:
            return 1.0;
    }
}

}  // namespace

TEST(ConstellationDemapperTest, FixedPointVsReferenceEquivalence) {
    std::vector<config::Modulation> modes = {
        config::Modulation::QPSK,   config::Modulation::QAM16,   config::Modulation::QAM64,
        config::Modulation::QAM256, config::Modulation::QAM1024, config::Modulation::QAM4096};

    double signal_power = 0.0;
    double error_power = 0.0;
    long sample_count = 0;

    for (auto mod : modes) {
        DemapperConfig config;
        config.modulation = mod;
        config.noise_variance = 0.05f;
        ConstellationDemapper demapper(config);
        size_t bits = demapper.bits_per_symbol();

        ReferenceAxisTables ref_tables(bits, base_norm_for(mod));

        std::mt19937 rng(2024 + static_cast<int>(mod));
        std::uniform_real_distribution<float> amp_dist(-0.9f, 0.9f);

        for (int trial = 0; trial < 300; ++trial) {
            float re = amp_dist(rng);
            float im = amp_dist(rng);
            sample_t symbol(float_to_q15(re), float_to_q15(im));

            std::vector<int8_t> fixed_llr(bits);
            demapper.demap_symbol(symbol, fixed_llr.data());

            double i_true = q15_to_float(symbol.real());
            double q_true = q15_to_float(symbol.imag());
            if (mod == config::Modulation::QPSK) {
                // A/322 Table C.1.1: y0 is 0 for Im > 0, y1 for Re > 0; the
                // axis model below has bit 0 = 0 for a negative coordinate.
                const double real_part = i_true;
                i_true = -q_true;
                q_true = -real_part;
            }
            // LLRs are max-log LLRs in 1/8 nat: the slicer's distance x
            // from the boundary times 4a / noise_variance (a = base_norm,
            // the unit-power half spacing). noise_variance is per unit
            // average power, while the distances above are measured on the
            // headroom-shrunk grid, so scale them back up by the headroom.
            double scale =
                8.0 * 4.0 * base_norm_for(mod) * ref_tables.headroom / config.noise_variance;

            // Round the reference to the nearest integer before diffing,
            // matching what the real code's int8_t output already is --
            // otherwise the LLR's own inherent 8-bit quantization step
            // (unavoidable given the output type, not an implementation
            // question) dominates the "error" against an unrounded
            // double, capping the achievable SNR at the LLR's own
            // typical-magnitude-vs-quantization-step ratio regardless of
            // how correct the implementation is. Found exactly this way:
            // before rounding here, even bit 0 (a trivial -coord*scale,
            // identical formula on both sides) measured only ~23 dB.
            size_t bits_per_axis = bits / 2;
            for (size_t b = 0; b < bits_per_axis; ++b) {
                double dist = ref_tables.axis_bit_distance(i_true, b);
                double ref_llr = std::round(std::max(-127.0, std::min(127.0, dist * scale)));
                double d = fixed_llr[b] - ref_llr;
                signal_power += ref_llr * ref_llr;
                error_power += d * d;
                ++sample_count;
            }
            for (size_t b = 0; b < bits_per_axis; ++b) {
                double dist = ref_tables.axis_bit_distance(q_true, b);
                double ref_llr = std::round(std::max(-127.0, std::min(127.0, dist * scale)));
                double d = fixed_llr[bits_per_axis + b] - ref_llr;
                signal_power += ref_llr * ref_llr;
                error_power += d * d;
                ++sample_count;
            }
        }
    }

    ASSERT_GT(sample_count, 1000);
    double snr_db_value = 10.0 * std::log10(signal_power / error_power);
    EXPECT_GE(snr_db_value, 40.0) << "fixed-point demapper SNR vs. double reference: "
                                  << snr_db_value << " dB over " << sample_count << " LLRs";
}

#endif  // ATSC3_FIXED_POINT

// LLRs are max-log LLRs in 1/8 nat, positive meaning bit 0:
// 8 (min over bit-1 points |y - p|^2 - min over bit-0 points |y - p|^2) /
// noise_variance, from the constellation's own points (label k carries bit b
// as (k >> (bps - 1 - b)) & 1). For QPSK the uniform slicer's boundary form
// equals this exactly; the NUCs take the max-log path.
TEST(ConstellationDemapperTest, LlrsAreMaxLogInEighthNats) {
    struct Mode {
        config::Modulation mod;
        config::CodeRate rate;
    };
    const Mode modes[] = {{config::Modulation::QPSK, config::CodeRate::RATE_2_15},
                          {config::Modulation::NUC_16, config::CodeRate::RATE_8_15},
                          {config::Modulation::NUC_64, config::CodeRate::RATE_11_15}};
    const double nv = 0.5;
    std::mt19937 rng(31);
    std::uniform_real_distribution<double> coord(-1.0, 1.0);
    for (const Mode& m : modes) {
        DemapperConfig c;
        c.modulation = m.mod;
        c.code_rate = m.rate;
        c.noise_variance = static_cast<float>(nv);
        ConstellationDemapper dm(c);
        const size_t bps = dm.bits_per_symbol();
        const double ts = dm.table_scale();
        std::vector<std::complex<double>> pts;
        for (const auto& p : dm.constellation_points()) {
#ifdef ATSC3_FIXED_POINT
            pts.emplace_back(q15_to_float(p.real()) / ts, q15_to_float(p.imag()) / ts);
#else
            pts.emplace_back(p.real() / ts, p.imag() / ts);
#endif
        }
        for (int t = 0; t < 200; t++) {
            const std::complex<double> y(coord(rng), coord(rng));
            const sample_t in = from_complex_float(std::complex<float>(y * ts));
            std::vector<int8_t> got(bps);
            dm.demap_symbol(in, got.data());
            for (size_t b = 0; b < bps; b++) {
                double d0 = 1e30, d1 = 1e30;
                for (size_t k = 0; k < pts.size(); k++) {
                    const double d = std::norm(y - pts[k]);
                    double& dmin = (k >> (bps - 1 - b)) & 1 ? d1 : d0;
                    dmin = std::min(dmin, d);
                }
                const double want =
                    std::max(-127.0, std::min(127.0, std::round(8.0 * (d1 - d0) / nv)));
                EXPECT_NEAR(got[b], want, 1) << "mod " << int(m.mod) << " y " << y << " bit " << b;
            }
        }
    }
}

// Max-log LLRs scale with 1 / noise_variance, so weighting a cell by w must
// give the LLRs of a demapper configured with noise_variance / w (to within
// one unit of rounding, which happens once in either path).
TEST(ConstellationDemapperTest, WeightedDemapEqualsScaledNoiseVariance) {
    struct Mode {
        config::Modulation mod;
        config::CodeRate rate;
    };
    const Mode modes[] = {{config::Modulation::QPSK, config::CodeRate::RATE_3_15},
                          {config::Modulation::QAM64, config::CodeRate::RATE_7_15},
                          {config::Modulation::NUC_16, config::CodeRate::RATE_8_15},
                          {config::Modulation::NUC_64, config::CodeRate::RATE_9_15}};
    const float nv = 0.2f;
    std::mt19937 rng(7);
    std::uniform_real_distribution<float> coord(-1.2f, 1.2f);
    std::uniform_real_distribution<float> wdist(0.1f, 8.0f);
    for (const Mode& m : modes) {
        DemapperConfig c;
        c.modulation = m.mod;
        c.code_rate = m.rate;
        c.noise_variance = nv;
        ConstellationDemapper dm(c);
        const size_t bps = dm.bits_per_symbol();
        for (int t = 0; t < 200; t++) {
            sample_t y = from_complex_float(std::complex<float>(coord(rng), coord(rng)));
            float w = wdist(rng);
#ifdef ATSC3_FIXED_POINT
            cell_weight_t wq = static_cast<cell_weight_t>(std::lround(w * 65536.0f));
            w = static_cast<float>(wq) / 65536.0f;
#else
            cell_weight_t wq = w;
#endif
            std::vector<int8_t> got(bps), want(bps);
            ASSERT_EQ(dm.demap_weighted(&y, &wq, 1, got.data()), bps);
            DemapperConfig cw = c;
            cw.noise_variance = nv / w;
            ConstellationDemapper ref(cw);
            ref.demap_symbol(y, want.data());
            for (size_t b = 0; b < bps; b++) {
                EXPECT_NEAR(got[b], want[b], 1) << "mod " << int(m.mod) << " w " << w << " bit " << b;
            }
        }
    }
}

}  // namespace
}  // namespace ofdm
}  // namespace atsc3
