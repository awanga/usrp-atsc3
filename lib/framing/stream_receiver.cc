// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga

#include "framing/stream_receiver.h"

#include "sync/bootstrap_signal.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace atsc3 {
namespace framing {

namespace {

constexpr size_t kChunk = 4096;
constexpr auto kBootstrapRate = static_cast<uint64_t>(sync::kBootstrapSampleRateHz);
// Detector input kept for the decoder: four symbols plus the detection's
// report delay, with room to spare.
constexpr size_t kDetectorRing = size_t{1} << 15;
// Input kept for positioning a Frame's resampler: the Preamble starts
// about LineExcisor::kDelay bootstrap-rate samples before its bootstrap
// is decoded (input rates up to ~30 MS/s).
constexpr size_t kInputRing = size_t{1} << 16;
// Inputs before the Preamble fed to a new Frame's resampler: its filter
// reaches taps_per_phase / 2 inputs back.
constexpr uint64_t kLeadIn = 64;

dsp::ResamplerConfig resampler_config(uint64_t in, uint64_t out) {
    dsp::ResamplerConfig c;
    c.input_rate_hz = in;
    c.output_rate_hz = out;
    return c;
}

sync::FreqCorrectionConfig rotator_config(double rate_hz) {
    sync::FreqCorrectionConfig c;
    c.sample_rate_hz = rate_hz;
    return c;
}

}  // namespace

StreamReceiver::StreamReceiver(const StreamReceiverConfig& config, FrameReceiver::Sink plp_sink,
                               FrameSink frame_sink)
    : config_(config),
      frame_sink_(std::move(frame_sink)),
      receiver_(std::move(plp_sink)),
      to_bootstrap_rate_(resampler_config(config.input_rate_hz, kBootstrapRate)),
      bootstrap_rotator_(rotator_config(sync::kBootstrapSampleRateHz)) {
    if (config.input_rate_hz < kBootstrapRate || !(config.max_frame_seconds > 0.0)) {
        throw std::invalid_argument("StreamReceiver: input rate below 6.144 MS/s or no frame time");
    }
    bootstrap_out_.resize(2 * kChunk + 64);
    detector_ring_.resize(kDetectorRing);
    decoder_in_.resize(sync::BootstrapDecoder::kInputLength);
    input_ring_.resize(kInputRing);
    frame_.buf.resize(
        static_cast<size_t>(config.max_frame_seconds * static_cast<double>(config.input_rate_hz)));
}

StreamReceiver::~StreamReceiver() = default;

void StreamReceiver::select_plp(uint8_t id) {
    receiver_.select_plp(id);
}

void StreamReceiver::process(const sample_t* in, size_t n) {
    for (size_t off = 0; off < n; off += kChunk) {
        process_chunk(in + off, std::min(kChunk, n - off));
    }
}

void StreamReceiver::process_chunk(const sample_t* in, size_t n) {
    for (size_t i = 0; i < n; ++i) {
        input_ring_[(input_count_ + i) % kInputRing] = in[i];
    }
    input_count_ += n;
    if (frame_.active) {
        feed(in, n);
    }

    const size_t m =
        to_bootstrap_rate_.process(in, n, bootstrap_out_.data(), bootstrap_out_.size());
    for (size_t i = 0; i < m; ++i) {
        const sample_t x = excisor_.process(bootstrap_out_[i]);
        detector_ring_[detector_.get_sample_count() % kDetectorRing] = x;
        const sync::BootstrapDetection det = detector_.process(x);
        if (det.detected) {
            ++stats_.bootstraps_detected;
            if (!pending_) {
                pending_ = true;
                pending_det_ = det;
            }
        }
        if (pending_ && detector_.get_sample_count() >=
                            pending_det_.sample_index + sync::BootstrapDecoder::kInputLength) {
            pending_ = false;
            try_decode();
        }
    }
}

void StreamReceiver::feed(const sample_t* in, size_t n) {
    Slot& s = frame_;
    const size_t got = s.resampler->process(in, n, s.buf.data() + s.fill, s.buf.size() - s.fill);
    s.rotator->process(s.buf.data() + s.fill, got);
    s.fill += got;
    if (s.fill == s.buf.size()) {
        finish(true);
    }
}

void StreamReceiver::try_decode() {
    const size_t len = sync::BootstrapDecoder::kInputLength;
    const uint64_t start = pending_det_.sample_index;
    if (detector_.get_sample_count() - start > kDetectorRing) {
        ++stats_.bootstraps_rejected;
        return;
    }
    for (size_t i = 0; i < len; ++i) {
        decoder_in_[i] = detector_ring_[(start + i) % kDetectorRing];
    }
    bootstrap_rotator_.set_coarse_cfo(pending_det_.cfo_hz);
    bootstrap_rotator_.reset_phase();
    bootstrap_rotator_.process(decoder_in_.data(), len);
    sync::BootstrapDecodeResult r;
    if (!decoder_.decode(decoder_in_.data(), &r) || r.integer_cfo_bins != 0) {
        ++stats_.bootstraps_rejected;
        return;
    }
    const auto rate = static_cast<uint64_t>(
        std::llround(sync::bootstrap_post_sample_rate_hz(r.signaling.bsr_coefficient)));
    if (rate == 0 || rate > config_.input_rate_hz) {
        ++stats_.bootstraps_rejected;
        return;
    }
    ++stats_.bootstraps_decoded;
    start_frame(r, rate);
}

void StreamReceiver::start_frame(const sync::BootstrapDecodeResult& r, uint64_t rate_hz) {
    // Bootstrap-rate index of symbol 0: the detector runs LineExcisor::kDelay
    // samples behind the resampler output.
    const int64_t b = static_cast<int64_t>(pending_det_.sample_index) -
                      static_cast<int64_t>(sync::LineExcisor::kDelay) + r.timing_offset;
    if (b < 0) {
        ++stats_.bootstraps_rejected;
        return;
    }
    // Resampler output k sits at input k M / L: input position of the
    // Preamble = (b + 4 symbols) * fs / 6.144 MHz, kept exact.
    const uint64_t fs = config_.input_rate_hz;
    const uint64_t num = (static_cast<uint64_t>(b) + 4 * sync::kBootstrapSymbolLength) * fs;
    const uint64_t index = num / kBootstrapRate;
    if (index < kLeadIn || input_count_ < index || input_count_ - (index - kLeadIn) > kInputRing) {
        ++stats_.bootstraps_rejected;
        return;
    }
    // The previous Frame ends at this bootstrap, already well inside its
    // buffer (see the header).
    if (frame_.active) {
        finish(false);
    }

    Slot& s = frame_;
    if (s.rate_hz != rate_hz) {
        s.resampler = std::make_unique<dsp::Resampler>(resampler_config(fs, rate_hz));
        s.rotator =
            std::make_unique<sync::FreqCorrection>(rotator_config(static_cast<double>(rate_hz)));
        s.rate_hz = rate_hz;
    } else {
        s.resampler->reset();
    }
    s.rotator->set_coarse_cfo(pending_det_.cfo_hz);
    s.rotator->reset_phase();
    // The resampler restarts at input s0 and is replayed from the ring.
    const uint64_t s0 = index - kLeadIn;
    s.resampler->set_position({index - s0, num % kBootstrapRate, kBootstrapRate});
    s.active = true;
    s.fill = 0;
    s.preamble_structure = r.signaling.preamble_structure;
    s.cfo_hz = pending_det_.cfo_hz;
    s.bootstrap_sample = static_cast<uint64_t>(b) * fs / kBootstrapRate;
    for (uint64_t i = s0; i < input_count_ && s.active;) {
        const size_t at = static_cast<size_t>(i % kInputRing);
        const size_t n = static_cast<size_t>(std::min<uint64_t>(input_count_ - i, kInputRing - at));
        feed(input_ring_.data() + at, n);
        i += n;
    }
}

void StreamReceiver::finish(bool truncated) {
    Slot& s = frame_;
    s.active = false;
    FrameResult res;
    receiver_.process(s.buf.data(), s.fill, s.preamble_structure, &res);
    ++stats_.frames;
    stats_.frames_ok += res.ok;
    stats_.frames_truncated += truncated;
    if (frame_sink_) {
        FrameEvent e;
        e.bootstrap_sample = s.bootstrap_sample;
        e.cfo_hz = s.cfo_hz;
        e.truncated = truncated;
        e.result = &res;
        frame_sink_(e);
    }
}

void StreamReceiver::flush() {
    if (frame_.active) {
        finish(false);
    }
}

}  // namespace framing
}  // namespace atsc3
