// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// line_excisor.cc — narrowband line removal ahead of bootstrap detection

#include "line_excisor.h"

#include "ofdm/fft_engine.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace atsc3 {
namespace sync {

namespace {

constexpr size_t kN = LineExcisor::kFrameLength;

#ifdef ATSC3_FIXED_POINT
int16_t sat16(int64_t v) {
    return static_cast<int16_t>(std::min<int64_t>(32767, std::max<int64_t>(-32767, v)));
}
int16_t q15(double v) {
    return sat16(std::llround(v * 32768.0));
}
int32_t round_shift15(int64_t v) {
    return static_cast<int32_t>((v + (int64_t{1} << 14)) >> 15);
}
sample_t conj_sat(sample_t v) {
    return sample_t(v.real(), sat16(-int32_t{v.imag()}));
}
#else
sample_t conj_sat(sample_t v) {
    return std::conj(v);
}
#endif

}  // namespace

LineExcisor::LineExcisor(const LineExcisorConfig& config)
    : config_(config),
      ring_(kN),
      cis_(kN),
      work_(kN),
      bins_(kN),
      marked_(kN),
      hits_(kN),
      excised_(kMaxExcisedBins),
      window_(kN),
      average_(kN),
      acc_(kN) {
    if (!(config_.threshold > 1.0)) {
        throw std::invalid_argument("LineExcisor: threshold must exceed 1");
    }
    ofdm::FftConfig fc;
    fc.size = ofdm::FftSize::k2K;
    fc.direction = ofdm::FftDirection::kInverse;
    fc.normalize_inverse = true;
    ifft_ = ofdm::FftEngine::create(fc);

    for (size_t i = 0; i < kN; i++) {
        double s = std::sin(M_PI * static_cast<double>(i) / kN);
        double a = 2.0 * M_PI * static_cast<double>(i) / kN;
#ifdef ATSC3_FIXED_POINT
        window_[i] = q15(s * s);
        cis_[i] = sample_t(q15(std::cos(a)), q15(std::sin(a)));
#else
        window_[i] = static_cast<float>(s * s);
        cis_[i] = sample_t(static_cast<float>(std::cos(a)), static_cast<float>(std::sin(a)));
#endif
    }
    reset();
}

LineExcisor::~LineExcisor() = default;

void LineExcisor::reset() {
    std::fill(ring_.begin(), ring_.end(), sample_t{});
    std::fill(average_.begin(), average_.end(), decltype(average_)::value_type{});
    std::fill(acc_.begin(), acc_.end(), decltype(acc_)::value_type{});
    count_ = 0;
    excised_count_ = 0;
    capped_frames_ = 0;
}

sample_t LineExcisor::process(sample_t in) {
    // Slot s holds input count_ - kN, whose lines are complete: the frame
    // that ended kHop samples ago was the last one to cover it.
    size_t s = count_ % kN;
#ifdef ATSC3_FIXED_POINT
    sample_t out(sat16(int64_t{ring_[s].real()} - acc_[s].real()),
                 sat16(int64_t{ring_[s].imag()} - acc_[s].imag()));
#else
    sample_t out(static_cast<float>(ring_[s].real() - acc_[s].real()),
                 static_cast<float>(ring_[s].imag() - acc_[s].imag()));
#endif
    acc_[s] = {};
    ring_[s] = in;
    count_++;
    if (count_ % kHop == 0) {
        excise_frame();
    }
    return out;
}

void LineExcisor::process(const sample_t* in, sample_t* out, size_t n) {
    for (size_t i = 0; i < n; i++) {
        out[i] = process(in[i]);
    }
}

// Frame = the last kN inputs; the oldest sits in slot count_ % kN. Inputs
// before the first one count as zero, so every input is covered by two
// frames.
void LineExcisor::excise_frame() {
    size_t first = count_ % kN;
    for (size_t n = 0; n < kN; n++) {
        sample_t x = ring_[(first + n) % kN];
#ifdef ATSC3_FIXED_POINT
        const int32_t w = window_[n];
        sample_t xw(static_cast<int16_t>(round_shift15(x.real() * w)),
                    static_cast<int16_t>(round_shift15(x.imag() * w)));
#else
        sample_t xw = x * window_[n];
#endif
        work_[n] = conj_sat(xw);
    }
    ifft_->process(work_.data(), bins_.data());
    for (size_t k = 0; k < kN; k++) {
        bins_[k] = conj_sat(bins_[k]);
#ifdef ATSC3_FIXED_POINT
        const int64_t power =
            int64_t{bins_[k].real()} * bins_[k].real() + int64_t{bins_[k].imag()} * bins_[k].imag();
        average_[k] += (power - average_[k] + (int64_t{1} << (kAverageShift - 1))) >> kAverageShift;
#else
        const double power = std::norm(std::complex<double>(bins_[k]));
        average_[k] += (power - average_[k]) / static_cast<double>(1u << kAverageShift);
#endif
    }
    mark_lines();

    for (size_t i = 0; i < excised_count_; i++) {
        size_t k = excised_[i];
        const sample_t xk = bins_[k];
        for (size_t n = 0; n < kN; n++) {
            const sample_t c = cis_[(k * n) % kN];
            auto& a = acc_[(first + n) % kN];
#ifdef ATSC3_FIXED_POINT
            int64_t re = int64_t{xk.real()} * c.real() - int64_t{xk.imag()} * c.imag();
            int64_t im = int64_t{xk.real()} * c.imag() + int64_t{xk.imag()} * c.real();
            a += std::complex<int32_t>(round_shift15(re), round_shift15(im));
#else
            a += std::complex<double>(xk) * std::complex<double>(c);
#endif
        }
    }
}

void LineExcisor::mark_lines() {
    std::fill(marked_.begin(), marked_.end(), uint8_t{0});
#ifdef ATSC3_FIXED_POINT
    // Threshold in Q4 so the comparison stays in integers.
    const int64_t k16 = static_cast<int64_t>(std::llround(config_.threshold * 16.0));
#endif
    for (int pass = 0; pass < kMaxPasses; pass++) {
        size_t count = 0;
#ifdef ATSC3_FIXED_POINT
        int64_t sum = 0;
#else
        double sum = 0.0;
#endif
        for (size_t k = 0; k < kN; k++) {
            if (!marked_[k]) {
                sum += average_[k];
                count++;
            }
        }
        size_t hits = 0;
        for (size_t k = 0; k < kN && count > 0; k++) {
#ifdef ATSC3_FIXED_POINT
            bool line = average_[k] * static_cast<int64_t>(count) * 16 > k16 * sum;
#else
            bool line = average_[k] * static_cast<double>(count) > config_.threshold * sum;
#endif
            if (!marked_[k] && line) {
                hits_[hits++] = k;
            }
        }
        if (hits == 0) {
            break;
        }
        for (size_t h = 0; h < hits; h++) {
            for (size_t g = 0; g <= 2 * kGuardBins; g++) {
                marked_[(hits_[h] + kN - kGuardBins + g) % kN] = 1;
            }
        }
    }

    excised_count_ = 0;
    bool capped = false;
    for (size_t k = 0; k < kN; k++) {
        if (marked_[k]) {
            if (excised_count_ == kMaxExcisedBins) {
                capped = true;
                break;
            }
            excised_[excised_count_++] = k;
        }
    }
    if (capped) {
        capped_frames_++;
    }
}

}  // namespace sync
}  // namespace atsc3
