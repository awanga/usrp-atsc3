// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga

#pragma once

// Stream receiver — a continuous capture-rate sample stream to the
// Baseband Packets of the selected PLPs (A/321 Section 5, A/322 Sections
// 4, 9.1, and FrameReceiver)
//
//   1. Bootstrap search: the input resampled to 6.144 MS/s (A/321 5.1),
//      LineExcisor, BootstrapDetector; BootstrapDecoder on the four
//      symbols, CFO removed, once they are in.
//   2. Per Frame: the Preamble starts right after the four bootstrap
//      symbols (A/322 Figure 4.2). A Resampler to the bsr_coefficient
//      rate (A/322 9.1) is positioned there, to 1/L of an input sample,
//      from a ring of recent input and then fed the live input. The
//      fractional CFO is removed after resampling: within +-1.5 kHz the
//      rotation commutes with the resampler (its passband covers the
//      shifted band).
//   3. A Frame goes to FrameReceiver when the next bootstrap is decoded:
//      the Frame ends where that bootstrap starts, and decoding it waits
//      for its four symbols (2 ms) and the LineExcisor delay, well past
//      the resampler's span. A Frame whose buffer (max_frame_seconds)
//      fills first, after a missed bootstrap, is processed from what is
//      there (FrameEvent::truncated).
//
// Not handled (counted in StreamStats::bootstraps_rejected): bootstraps
// that do not decode, with a nonzero integer CFO, or with a post-bootstrap
// rate above the input rate.
// Buffers are allocated at construction. The Frame buffer reallocates its
// Resampler and FreqCorrection when the bsr_coefficient changes, and
// FrameReceiver allocates per Frame (see frame_receiver.h).
//
// AXI4-S Interface Contract:
//   Input:  TDATA=cf32 (capture rate)    TVALID TREADY
//   Output: TDATA=uint8 (descrambled BBP byte) TVALID TREADY TLAST(BBP)
//
// Reference: ATSC A/321:2026 Section 5, A/322:2026 Sections 4, 9.1

#include "dsp/resampler.h"
#include "framing/frame_receiver.h"
#include "sync/bootstrap_decoder.h"
#include "sync/bootstrap_detector.h"
#include "sync/freq_correction.h"
#include "sync/line_excisor.h"
#include "types.h"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

namespace atsc3 {
namespace framing {

struct StreamReceiverConfig {
    uint64_t input_rate_hz = 12500000;  // >= 6.144 MS/s
    double max_frame_seconds = 1.0;     // A/322 allows up to 5 s
};

struct StreamStats {
    uint64_t bootstraps_detected = 0;
    uint64_t bootstraps_decoded = 0;
    uint64_t bootstraps_rejected = 0;
    uint64_t frames = 0;
    uint64_t frames_ok = 0;
    uint64_t frames_truncated = 0;
};

struct FrameEvent {
    uint64_t bootstrap_sample = 0;  // input index of bootstrap symbol 0
    double cfo_hz = 0.0;            // fractional CFO removed
    bool truncated = false;         // buffer filled before the next bootstrap
    const FrameResult* result = nullptr;
};

class StreamReceiver {
public:
    using FrameSink = std::function<void(const FrameEvent&)>;

    // Throws std::invalid_argument for an input rate below 6.144 MS/s or
    // a non-positive max_frame_seconds.
    StreamReceiver(const StreamReceiverConfig& config, FrameReceiver::Sink plp_sink,
                   FrameSink frame_sink = nullptr);
    ~StreamReceiver();

    void select_plp(uint8_t id);
    void process(const sample_t* in, size_t n);
    // End of input: hands over the Frames still being collected.
    void flush();

    const StreamStats& stats() const {
        return stats_;
    }
    const FrameReceiver& frame_receiver() const {
        return receiver_;
    }

private:
    struct Slot {
        bool active = false;
        uint64_t rate_hz = 0;
        std::unique_ptr<dsp::Resampler> resampler;
        std::unique_ptr<sync::FreqCorrection> rotator;
        std::vector<sample_t> buf;
        size_t fill = 0;
        unsigned preamble_structure = 0;
        double cfo_hz = 0.0;
        uint64_t bootstrap_sample = 0;
    };

    void process_chunk(const sample_t* in, size_t n);
    void feed(const sample_t* in, size_t n);
    void try_decode();
    void start_frame(const sync::BootstrapDecodeResult& r, uint64_t rate_hz);
    void finish(bool truncated);

    StreamReceiverConfig config_;
    FrameSink frame_sink_;
    FrameReceiver receiver_;
    StreamStats stats_;

    dsp::Resampler to_bootstrap_rate_;
    sync::LineExcisor excisor_;
    sync::BootstrapDetector detector_;
    sync::BootstrapDecoder decoder_;
    sync::FreqCorrection bootstrap_rotator_;
    std::vector<sample_t> bootstrap_out_;  // resampler output per chunk
    std::vector<sample_t> detector_ring_;  // detector input, by its count
    std::vector<sample_t> decoder_in_;     // kInputLength
    bool pending_ = false;                 // detection awaiting its symbols
    sync::BootstrapDetection pending_det_;

    std::vector<sample_t> input_ring_;  // recent input, by input count
    uint64_t input_count_ = 0;
    Slot frame_;
};

}  // namespace framing
}  // namespace atsc3
