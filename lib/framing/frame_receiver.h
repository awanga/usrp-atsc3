// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga

#pragma once

// Frame receiver — one Frame's samples to the Baseband Packets of the
// selected PLPs (A/322 Sections 7.2, 9)
//
// From the Frame's samples at the post-bootstrap rate (CFO removed,
// starting at the first Preamble symbol's guard interval) and the
// bootstrap's preamble_structure:
//   1. L1Decoder: L1-Basic, L1-Detail, and the payload cells left in the
//      last Preamble symbol;
//   2. per Subframe, symbol by symbol (FFT size and guard interval from L1,
//      7.2.2): ofdm::transform_symbol(), SubframeDemodulator;
//   3. the Subframe's data cells, indexed from 0 (the Preamble payload
//      cells first in the first Subframe, 7.2.6.1), routed by
//      L1D_plp_start / L1D_plp_size to a PlpDecoder per selected PLP,
//      which keeps its time de-interleaver state from Frame to Frame.
// Frames must be fed in order; a gap shows as a PlpDecoder resync.
//
// Not handled (process() fails, FrameResult::error says why): time-aligned
// Frames with excess samples (L1B_frame_length_mode 0, 8.5.1), and the
// PlpDecoder limits for a selected PLP (reported, other PLPs go on).
// process() allocates a SubframeDemodulator per Subframe.
//
// AXI4-S Interface Contract:
//   Input:  TDATA=cf32 (Frame samples, post-bootstrap rate) TVALID TREADY TLAST(Frame)
//   Output: TDATA=uint8 (descrambled BBP byte)              TVALID TREADY TLAST(BBP)
//
// Reference: ATSC A/322:2026 Sections 7.2, 8.5, 9

#include "framing/l1_decoder.h"
#include "framing/plp_decoder.h"
#include "ofdm/fft_engine.h"
#include "types.h"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <vector>

namespace atsc3 {
namespace framing {

struct FrameResult {
    L1DecodeResult l1;
    bool ok = false;                    // L1 decoded and every Subframe demodulated
    const char* error = nullptr;        // why not ok
    const char* plp_skipped = nullptr;  // why a selected PLP was not decoded
    size_t samples = 0;                 // samples the Frame takes (once L1 decoded)
};

class FrameReceiver {
public:
    using Sink = std::function<void(uint8_t plp_id, const uint8_t* bbp, size_t len,
                                    const FecBlockResult& r)>;

    explicit FrameReceiver(Sink sink);
    ~FrameReceiver();

    // Decode the PLP with this L1D_plp_id from now on.
    void select_plp(uint8_t id);

    // n must cover the whole Frame (FrameResult::samples).
    bool process(const sample_t* samples, size_t n, unsigned preamble_structure, FrameResult* out);

    const PlpDecoder* plp_decoder(uint8_t id) const;

private:
    struct Plp {
        PlpDecoderConfig config;
        std::unique_ptr<PlpDecoder> decoder;
    };
    ofdm::FftEngine& fft_for(size_t size);
    void route(const sample_t* cells, const ofdm::cell_weight_t* weights, size_t n);

    Sink sink_;
    std::vector<uint8_t> selected_;
    std::map<uint8_t, Plp> plps_;
    L1Decoder l1_;
    std::unique_ptr<ofdm::FftEngine> fft_[3];
    std::vector<sample_t> bins_;
    std::vector<sample_t> scratch_;
    std::vector<sample_t> cells_;
    std::vector<ofdm::cell_weight_t> weights_;
    // Per Subframe being demodulated: routed PLPs and the running cell index.
    struct Route {
        PlpDecoder* decoder;
        uint8_t id;
        size_t start;
        size_t size;
    };
    std::vector<Route> routes_;
    size_t cell_index_ = 0;
};

}  // namespace framing
}  // namespace atsc3
