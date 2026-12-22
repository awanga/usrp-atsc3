// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga

#pragma once

// Subframe demodulator — data cells of a Subframe's data and Subframe
// Boundary symbols from their FFT bins (A/322 Sections 7.2.6, 7.3, 8.1)
//
// Per symbol l of the Subframe (ofdm::symbol_layout()):
//   1. LS channel estimates Y/X at its pilots;
//   2. at every pilot-bearing carrier (k mod Dx = 0, continual and edge
//      pilots) an estimate for symbol l by linear interpolation in time
//      between the nearest symbols that carry a pilot there (at most Dy - 1
//      away; held at a Subframe end that has no boundary symbol);
//   3. those averaged over +-smoothing_carriers and interpolated linearly
//      in frequency (ChannelEstimator); the noise per bin from the
//      residuals of symbol l's own pilots;
//   4. zero-forcing equalization, each cell's SNR |H_k|^2 / N (cell_snr.h);
//   5. frequency de-interleaving (when L1D_frequency_interleaver is set; l
//      continues from the Preamble symbols in the first Subframe), then the
//      Subframe Boundary null cells dropped.
// Output cells are in data-cell index order (7.2.6.1). Interpolating in
// time needs the symbols up to Dy - 1 ahead, so symbol l comes out once
// symbol l + Dy - 1 (or the Subframe's last symbol) is in: push() a symbol,
// then pop() until it returns false.
//
// Linear interpolation in time follows a residual frequency offset (the
// 2026-12-13 captures drift ~0.15 rad per symbol) but averages nothing
// across symbols; ChannelEstimator::estimate() still allocates per call.
//
// AXI4-S Interface Contract:
//   Input:  TDATA=cf32 (FFT bins, DC-centred, one symbol) TVALID TREADY TLAST(symbol)
//   Output: TDATA={cell, weight} (data cells)              TVALID TREADY TLAST(symbol)
//
// Reference: ATSC A/322:2026 Sections 7.2.6, 7.3, 8.1

#include "channel/channel_estimator.h"
#include "channel/equalizer.h"
#include "framing/cell_snr.h"
#include "ofdm/constellation_demapper.h"
#include "ofdm/freq_deinterleaver.h"
#include "ofdm/pilot_extractor.h"
#include "ofdm/symbol_layout.h"
#include "types.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace atsc3 {
namespace framing {

struct SubframeDemodConfig {
    ofdm::SubframeShape shape;
    bool frequency_interleaver = false;  // L1D_frequency_interleaver
    size_t first_symbol_index = 0;       // Preamble symbols, first Subframe only
    size_t smoothing_carriers = 16;      // ChannelEstimatorConfig::smoothing_carriers
};

class SubframeDemodulator {
public:
    // Throws std::invalid_argument for a shape symbol_layout() rejects.
    explicit SubframeDemodulator(const SubframeDemodConfig& config);

    // Active data cells of symbol l (null cells excluded).
    size_t num_cells(size_t l) const;
    // Active data cells of the whole Subframe.
    size_t total_cells() const;

    // FFT bins (fft_size, DC-centred) of the next symbol. False once all
    // num_symbols are in, or while a ready symbol has not been popped.
    bool push(const sample_t* bins);
    // Next ready symbol's num_cells() cells (and their SNRs, if weights is
    // not null); false if none is ready. *l receives its index if not null.
    bool pop(sample_t* cells, ofdm::cell_weight_t* weights, size_t* l = nullptr);

private:
    const ofdm::SymbolLayout& layout_of(size_t l) const;
    void estimate(size_t m);

    SubframeDemodConfig config_;
    size_t noc_ = 0;
    size_t first_bin_ = 0;
    size_t dy_ = 1;
    ofdm::SymbolLayout boundary_;
    std::vector<ofdm::SymbolLayout> data_;  // by l mod Dy
    // Pilot-bearing carriers (ascending), their reference power |X|^2 as
    // |1/X|, and how many lie within +-smoothing_carriers of each.
    std::vector<uint32_t> carriers_;
    std::vector<sample_t::value_type> inverse_;
    std::vector<uint32_t> window_;
    std::vector<int32_t> carrier_slot_;  // k -> index in carriers_, or -1
    // Rings: LS estimates of the last 2 Dy symbols (by l mod 2 Dy, with a
    // flag per carrier) and the bins of the last Dy symbols.
    std::vector<sample_t> ls_;
    std::vector<uint8_t> ls_valid_;
    std::vector<sample_t> bins_;
    size_t pushed_ = 0;
    size_t popped_ = 0;
    std::vector<ofdm::PilotSymbol> pseudo_;
    channel::ChannelEstimator estimator_;
    channel::Equalizer equalizer_;
    ofdm::FreqDeinterleaver deinterleaver_;
    struct WeightedCell {
        sample_t cell;
        ofdm::cell_weight_t weight;
    };
    std::vector<WeightedCell> scratch_;
    std::vector<WeightedCell> ordered_;
};

}  // namespace framing
}  // namespace atsc3
