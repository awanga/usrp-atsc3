// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga

#pragma once

// Line Excisor — removes narrowband lines (CW tones, spurs, DC offset)
// from the 6.144 MS/s stream ahead of bootstrap detection and decoding
//
// BootstrapDetector correlates the stream with itself at lags 2048 and
// 504. A CW tone correlates with itself at every lag (m_C = 1, m_B ~ 0.84),
// so a tone stronger than the bootstrap swamps the metric, and the false
// detections it causes hold the detector in holdoff over real bootstraps.
// BootstrapDecoder suffers too: one strong bin spreads over every lag of
// its correlation and raises the floor its peaks must stand out of.
//
// Method: frames of N = 2048 samples every N/2 samples, periodic Hann
// window w[n] = sin^2(pi n / N), so overlapping windows sum to 1. Each
// frame is transformed, X = FFT(w x) / N. A bin is a line when
// |X_k|^2 > threshold x the mean of the bins not yet marked; this repeats
// on the remaining bins (a strong line inflates the first mean) until no
// new bin is marked, at most kMaxPasses times, and each line widens by
// kGuardBins on either side. The marked bins are resynthesised,
// e[n] = sum_k X_k exp(j 2 pi k n / N), and overlap-added. The output is
// the input minus the lines, kDelay samples later; no other sample value
// changes, so with no line the output is the input, delayed.
//
// The mean is over all bins, so on a noise-like signal the default
// threshold (12 dB) marks a bin with probability e^-16 (~1e-7). Lines
// weaker than the threshold above the local floor are left in place;
// with Hann leakage that limits what a removed tone leaves behind to a
// few bins at most 12 dB above the floor.
//
// At most kMaxExcisedBins bins per frame, lowest index first; frames that
// would need more are counted (get_capped_frames()).
//
// AXI4-S Interface Contract:
//   Input:  TDATA=cf32 (ci16 fixed-point), TVALID, TREADY (6.144 MS/s IQ)
//   Output: TDATA=cf32 (ci16 fixed-point), TVALID: one sample per input
//           sample, the input kDelay samples earlier minus its lines

#include "types.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace atsc3 {
namespace ofdm {
class FftEngine;
}
namespace sync {

struct LineExcisorConfig {
    // A bin is a line when its power exceeds threshold x the mean bin power.
    double threshold = 16.0;
};

class LineExcisor {
public:
    static constexpr size_t kFrameLength = 2048;
    static constexpr size_t kHop = kFrameLength / 2;
    // Output sample i is input sample i - kDelay; the first kDelay outputs
    // are zero.
    static constexpr size_t kDelay = kFrameLength;
    // Hann main lobe half-width.
    static constexpr size_t kGuardBins = 2;
    static constexpr int kMaxPasses = 4;
    static constexpr size_t kMaxExcisedBins = 128;

    explicit LineExcisor(const LineExcisorConfig& config = LineExcisorConfig());
    ~LineExcisor();

    sample_t process(sample_t in);
    void process(const sample_t* in, sample_t* out, size_t n);

    void reset();

    // Bins removed from the most recent frame, and frames that needed more
    // than kMaxExcisedBins since reset.
    size_t get_last_excised_bins() const {
        return excised_count_;
    }
    size_t get_capped_frames() const {
        return capped_frames_;
    }

private:
    void excise_frame();
    void mark_lines();

    LineExcisorConfig config_;
    std::unique_ptr<ofdm::FftEngine> ifft_;  // normalized inverse, FFT(x)/N = conj(IFFT(conj x))
    std::vector<sample_t> ring_;             // last kFrameLength inputs, by index mod kFrameLength
    std::vector<sample_t> cis_;              // exp(j 2 pi i / N)
    std::vector<sample_t> work_;
    std::vector<sample_t> bins_;
    std::vector<uint8_t> marked_;
    std::vector<size_t> hits_;
    std::vector<size_t> excised_;
#ifdef ATSC3_FIXED_POINT
    std::vector<int16_t> window_;  // Hann, Q1.15
    std::vector<int64_t> power_;
    std::vector<std::complex<int32_t>> acc_;  // overlap-added lines, Q1.15 scale
#else
    std::vector<float> window_;
    std::vector<double> power_;
    std::vector<std::complex<double>> acc_;
#endif
    size_t excised_count_ = 0;
    size_t count_ = 0;
    size_t capped_frames_ = 0;
};

}  // namespace sync
}  // namespace atsc3
