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
// frame is transformed, X = FFT(w x) / N, and each bin's power is
// averaged over frames: P_k += (|X_k|^2 - P_k) / 2^kAverageShift. A bin
// is a line when P_k > threshold x the mean P of the bins not yet marked;
// this repeats on the remaining bins (a strong line inflates the first
// mean) until no new bin is marked, at most kMaxPasses times, and each
// line widens by kGuardBins on either side. The marked bins of the
// current frame are resynthesised, e[n] = sum_k X_k exp(j 2 pi k n / N),
// as one unnormalized inverse FFT of the frame's spectrum with every
// other bin zeroed, and overlap-added. The output is the input minus the lines, kDelay
// samples later; no other sample value changes, so with no line the
// output is the input, delayed.
//
// Why the average: in a single frame an OFDM broadcast's bins are not the
// white-noise case (a bin above 16 x the mean with probability e^-16).
// Band edges pull the mean down and multipath peaks push bins up; on the
// 2026-12-13 off-air captures the strongest bin of a frame was 11.7 dB
// above the mean in half the frames and up to 16.5 dB, so a 12 dB rule
// marked a third of all frames and cut bootstrap metrics by up to 0.08.
// A line is the same in every frame and keeps its level in the average,
// while the signal's peaks average out: there the strongest averaged bin
// stayed below 9.6 dB. The average starts from zero at reset (the ratio
// test does not depend on its scale), so the first frames see little
// averaging, and a line that appears takes a few frames to reach the
// threshold, sooner the stronger it is. Lines weaker than the threshold
// above the floor are left in place; with Hann leakage that limits what a
// removed tone leaves behind to a few bins at most 12 dB above the floor.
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
    // A bin is a line when its averaged power exceeds threshold x the mean
    // averaged bin power.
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
    // Bin powers are averaged over about 2^kAverageShift frames.
    static constexpr unsigned kAverageShift = 4;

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
    std::unique_ptr<ofdm::FftEngine> ifft_;   // normalized inverse, FFT(x)/N = conj(IFFT(conj x))
    std::unique_ptr<ofdm::FftEngine> synth_;  // unnormalized inverse: the lines
    std::vector<sample_t> ring_;              // last kFrameLength inputs, by index mod kFrameLength
    std::vector<sample_t> work_;
    std::vector<sample_t> lines_;
    std::vector<sample_t> bins_;
    std::vector<uint8_t> marked_;
    std::vector<size_t> hits_;
    std::vector<size_t> excised_;
#ifdef ATSC3_FIXED_POINT
    std::vector<int16_t> window_;             // Hann, Q1.15
    std::vector<int64_t> average_;            // bin power, averaged over frames
    std::vector<std::complex<int32_t>> acc_;  // overlap-added lines, Q1.15 scale
#else
    std::vector<float> window_;
    std::vector<double> average_;
    std::vector<std::complex<double>> acc_;
#endif
    size_t excised_count_ = 0;
    size_t count_ = 0;
    size_t capped_frames_ = 0;
};

}  // namespace sync
}  // namespace atsc3
