// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// test_line_excisor.cc — Unit tests for LineExcisor
//
// Expected values are independent of the implementation: the input itself
// (no line: the output is the input, delayed), the injected tone (known
// amplitude and frequency, measured by a direct DFT at that frequency),
// and the bootstrap's transmitted position and fields
// (bootstrap_tx_model.h, written from A/321).

#include "bootstrap_tx_model.h"
#include "sync/bootstrap_decoder.h"
#include "sync/bootstrap_detector.h"
#include "sync/line_excisor.h"

#include <gtest/gtest.h>
#include <random>
#include <stdexcept>
#include <vector>

namespace atsc3 {
namespace sync {
namespace {

using cd = std::complex<double>;
using test::BootstrapTxModel;

constexpr double kFs = 6.144e6;
constexpr size_t kD = LineExcisor::kDelay;

struct Tone {
    double freq_hz;
    double amplitude;
};

sample_t quantize(cd v) {
    return from_complex_float(
        std::complex<float>(static_cast<float>(v.real()), static_cast<float>(v.imag())));
}

cd to_cd(sample_t s) {
    std::complex<float> f = to_complex_float(s);
    return cd(f.real(), f.imag());
}

// Complex Gaussian noise of the given rms plus tones.
std::vector<cd> noise_and_tones(size_t n, double noise_rms, const std::vector<Tone>& tones,
                                unsigned seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<double> g(0.0, noise_rms / std::sqrt(2.0));
    std::vector<cd> x(n);
    for (size_t i = 0; i < n; i++) {
        x[i] = cd(g(rng), g(rng));
        for (const Tone& t : tones) {
            x[i] += t.amplitude * std::exp(cd(0.0, 2.0 * M_PI * t.freq_hz * i / kFs));
        }
    }
    return x;
}

std::vector<sample_t> run(LineExcisor* ex, const std::vector<sample_t>& in) {
    std::vector<sample_t> out(in.size());
    ex->process(in.data(), out.data(), in.size());
    return out;
}

// Amplitude of the component at freq_hz in out[from + kD .. to + kD),
// i.e. in inputs [from, to).
double tone_amplitude(const std::vector<sample_t>& out, size_t from, size_t to, double freq_hz) {
    cd acc = 0.0;
    for (size_t i = from; i < to; i++) {
        acc += to_cd(out[i + kD]) * std::exp(cd(0.0, -2.0 * M_PI * freq_hz * i / kFs));
    }
    return std::abs(acc) / static_cast<double>(to - from);
}

TEST(LineExcisorTest, NoLineLeavesTheInputUnchanged) {
    std::vector<cd> x = noise_and_tones(20 * LineExcisor::kFrameLength, 0.05, {}, 1);
    std::vector<sample_t> in;
    for (cd v : x) {
        in.push_back(quantize(v));
    }
    LineExcisor ex;
    std::vector<sample_t> out = run(&ex, in);
    for (size_t i = 0; i < kD; i++) {
        ASSERT_EQ(out[i], sample_t{}) << i;
    }
    for (size_t i = 0; i + kD < in.size(); i++) {
        ASSERT_EQ(out[i + kD], in[i]) << i;
    }
    EXPECT_EQ(ex.get_last_excised_bins(), 0u);
    EXPECT_EQ(ex.get_capped_frames(), 0u);
}

// A tone 20 dB above the noise, off a bin centre, is removed to well below
// the noise; the rest of the signal is what it was.
TEST(LineExcisorTest, RemovesToneAndKeepsTheRest) {
    const double noise_rms = 0.02;
    const Tone tone{-333.0e3 + 700.0, 0.2};
    const size_t n = 40 * LineExcisor::kFrameLength;
    std::vector<cd> noise = noise_and_tones(n, noise_rms, {}, 2);
    std::vector<sample_t> in;
    for (size_t i = 0; i < n; i++) {
        in.push_back(quantize(
            noise[i] + tone.amplitude * std::exp(cd(0.0, 2.0 * M_PI * tone.freq_hz * i / kFs))));
    }
    LineExcisor ex;
    std::vector<sample_t> out = run(&ex, in);

    const size_t from = LineExcisor::kFrameLength, to = n - kD;
    double residual = tone_amplitude(out, from, to, tone.freq_hz);
    EXPECT_LT(20.0 * std::log10(residual / tone.amplitude), -60.0) << residual;

    double err = 0.0, ref = 0.0;
    for (size_t i = from; i < to; i++) {
        err += std::norm(to_cd(out[i + kD]) - noise[i]);
        ref += std::norm(noise[i]);
    }
    // ~13 of 2048 bins removed with the tone, plus quantization.
    EXPECT_LT(err / ref, 0.02) << "error power / noise power";
}

// One line much stronger than another inflates the first mean; the
// weaker line is found on the next pass.
TEST(LineExcisorTest, FindsWeakLineNextToStrongOne) {
    const Tone strong{400.0e3, 0.5}, weak{-1.1e6, 0.03};
    const size_t n = 30 * LineExcisor::kFrameLength;
    std::vector<cd> x = noise_and_tones(n, 0.005, {strong, weak}, 3);
    std::vector<sample_t> in;
    for (cd v : x) {
        in.push_back(quantize(v));
    }
    LineExcisor ex;
    std::vector<sample_t> out = run(&ex, in);
    const size_t from = LineExcisor::kFrameLength, to = n - kD;
    EXPECT_LT(tone_amplitude(out, from, to, strong.freq_hz) / strong.amplitude, 1e-3);
    EXPECT_LT(tone_amplitude(out, from, to, weak.freq_hz) / weak.amplitude, 1e-2);
}

// Noise through a two-path channel (echo 0.8 at 6 us) has no line, but
// its spectrum peaks at twice the mean every 166 kHz, so single frames
// often hold a bin 16 times the mean. Once the average has settled
// (about 16 frames; 40 allowed), the output is the input, delayed.
TEST(LineExcisorTest, MultipathNoiseIsNotALine) {
    const size_t n = 160 * LineExcisor::kHop, echo = 37, from = 40 * LineExcisor::kHop;
    std::vector<cd> w = noise_and_tones(n + echo, 0.05, {}, 7);
    const cd gain = 0.8 * std::exp(cd(0.0, 1.0));
    std::vector<sample_t> in;
    for (size_t i = 0; i < n; i++) {
        in.push_back(quantize(w[i + echo] + gain * w[i]));
    }
    LineExcisor ex;
    std::vector<sample_t> out = run(&ex, in);
    size_t changed = 0;
    for (size_t i = from; i + kD < n; i++) {
        changed += out[i + kD] != in[i];
    }
    EXPECT_EQ(changed, 0u) << "samples altered after the average settled";
}

TEST(LineExcisorTest, OutputDoesNotDependOnBlocking) {
    std::vector<cd> x =
        noise_and_tones(9 * LineExcisor::kFrameLength + 77, 0.02, {{1.5e6, 0.3}, {0.0, 0.1}}, 4);
    std::vector<sample_t> in;
    for (cd v : x) {
        in.push_back(quantize(v));
    }
    LineExcisor whole;
    std::vector<sample_t> ref = run(&whole, in);

    LineExcisor single;
    LineExcisor blocks;
    std::vector<sample_t> out(in.size());
    for (size_t i = 0; i < in.size(); i++) {
        ASSERT_EQ(single.process(in[i]), ref[i]) << i;
    }
    for (size_t pos = 0, step = 1; pos < in.size(); pos += step, step = step * 3 % 1999 + 1) {
        size_t m = std::min(step, in.size() - pos);
        blocks.process(in.data() + pos, out.data() + pos, m);
    }
    EXPECT_EQ(out, ref);

    blocks.reset();
    std::vector<sample_t> again = run(&blocks, in);
    EXPECT_EQ(again, ref);
}

TEST(LineExcisorTest, CountsFramesWithTooManyLines) {
    // 80 tones 30 kHz apart: each marks at least 5 bins.
    std::vector<Tone> comb;
    for (int t = 0; t < 80; t++) {
        comb.push_back({-2.4e6 + 60.0e3 * t + 500.0, 0.004});
    }
    std::vector<cd> x = noise_and_tones(6 * LineExcisor::kFrameLength, 0.001, comb, 5);
    std::vector<sample_t> in;
    for (cd v : x) {
        in.push_back(quantize(v));
    }
    LineExcisor ex;
    run(&ex, in);
    EXPECT_GT(ex.get_capped_frames(), 0u);
    EXPECT_EQ(ex.get_last_excised_bins(), LineExcisor::kMaxExcisedBins);
}

TEST(LineExcisorTest, RejectsThresholdAtOrBelowOne) {
    LineExcisorConfig c;
    c.threshold = 1.0;
    EXPECT_THROW(LineExcisor{c}, std::invalid_argument);
}

// The regression: a bootstrap at 10 dB SNR under a CW tone 10 dB stronger
// than the bootstrap. Directly, the detector locks onto the tone and never
// reports the bootstrap; after the excisor it finds it where it was sent,
// and the decoder recovers the transmitted fields.
TEST(LineExcisorTest, BootstrapIsFoundUnderAStrongTone) {
    const std::array<int, 3> fields = {0x28, 2, 41};
    std::vector<cd> tx =
        BootstrapTxModel::waveform(137, 0x019D, BootstrapTxModel::fields_to_bits(fields));
    const size_t start = 20000, n = 70000;
    const double scale = 0.12;
    std::vector<cd> x = noise_and_tones(n, std::sqrt(0.1), {{-333.0e3, std::sqrt(10.0)}}, 6);
    std::vector<sample_t> in;
    for (size_t i = 0; i < n; i++) {
        cd v = x[i] + (i >= start && i - start < tx.size() ? tx[i - start] : cd(0.0));
        in.push_back(quantize(scale * v));
    }

    auto detect = [](const std::vector<sample_t>& s) {
        BootstrapDetector det;
        std::vector<BootstrapDetection> found;
        for (sample_t v : s) {
            BootstrapDetection d = det.process(v);
            if (d.detected) {
                found.push_back(d);
            }
        }
        return found;
    };
    auto near_start = [&](const BootstrapDetection& d, size_t delay) {
        return d.sample_index >= delay &&
               std::abs(static_cast<long>(d.sample_index - delay) - static_cast<long>(start)) <=
                   static_cast<long>(BootstrapDecoder::kGuard);
    };

    // Precondition: without excision the tone hides the bootstrap.
    for (const BootstrapDetection& d : detect(in)) {
        EXPECT_FALSE(near_start(d, 0)) << "the tone no longer masks the bootstrap here";
    }

    LineExcisor ex;
    std::vector<sample_t> clean = run(&ex, in);
    std::vector<BootstrapDetection> found = detect(clean);
    ASSERT_EQ(found.size(), 1u);
    ASSERT_TRUE(near_start(found[0], kD)) << found[0].sample_index - kD;

    BootstrapDecoder dec;
    BootstrapDecodeResult r;
    ASSERT_LE(found[0].sample_index + BootstrapDecoder::kInputLength, clean.size());
    dec.decode(clean.data() + found[0].sample_index, &r);
    EXPECT_TRUE(r.valid);
    EXPECT_EQ(static_cast<long>(found[0].sample_index - kD) + r.timing_offset,
              static_cast<long>(start));
    for (int i = 0; i < 3; i++) {
        EXPECT_EQ(r.fields[i], fields[i]) << "symbol " << i + 1;
    }
}

}  // namespace
}  // namespace sync
}  // namespace atsc3
