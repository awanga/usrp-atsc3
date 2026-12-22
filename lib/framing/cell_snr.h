// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga

#pragma once

// SNR of an equalized cell — the weight ConstellationDemapper::
// demap_weighted() takes with noise_variance 1
//
// A unit-power cell seen through channel H in noise of power N per bin
// (both in FFT-bin units) is equalized to x + n/H: its SNR is |H|^2 / N.
// Fixed point: H is Q1.15 and N is Q30 (squared Q1.15), the weight Q16.16,
// saturated. N = 0 (no noise estimate) gives 1.

#include "channel/channel_estimator.h"
#include "ofdm/constellation_demapper.h"
#include "types.h"

#include <algorithm>
#include <cstdint>
#include <limits>

namespace atsc3 {
namespace framing {

using noise_power_t = decltype(channel::ChannelEstimate::noise_power);

inline ofdm::cell_weight_t cell_snr(sample_t h, noise_power_t noise) {
#ifdef ATSC3_FIXED_POINT
    if (noise <= 0) {
        return ofdm::cell_weight_t{1u << 16};
    }
    const int64_t h2 = int64_t{h.real()} * h.real() + int64_t{h.imag()} * h.imag();
    const auto w = static_cast<uint64_t>((h2 << 16) / noise);
    return static_cast<ofdm::cell_weight_t>(
        std::min<uint64_t>(w, std::numeric_limits<ofdm::cell_weight_t>::max()));
#else
    return noise > 0.0f ? std::norm(h) / noise : 1.0f;
#endif
}

}  // namespace framing
}  // namespace atsc3
