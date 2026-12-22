// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga

#include "symbol_layout.h"

#include "ofdm/pilot_extractor.h"
#include "ofdm/preamble.h"

namespace atsc3 {
namespace ofdm {

bool symbol_layout(const SubframeShape& shape, size_t l, SymbolLayout* out) {
    const size_t noc = num_carriers(shape.fft_size, shape.reduced_carriers);
    double sp_db = 0.0;
    if (noc == 0 || l >= shape.num_symbols ||
        !pilot_pattern_allowed(shape.fft_size, shape.pattern) ||
        !scattered_pilot_power_db(shape.pattern, shape.scattered_pilot_boost, &sp_db)) {
        return false;
    }
    PilotExtractorConfig pc;
    pc.fft_size = shape.fft_size;
    pc.pattern = shape.pattern;
    pc.num_active_carriers = noc;
    pc.scattered_pilot_boost = shape.scattered_pilot_boost;
    const PilotExtractor px(pc);
    const size_t first = px.get_pattern_params().first_active;
    const size_t dx = px.get_pattern_params().dx;

    SymbolLayout& s = *out;
    s.boundary = (l == 0 && shape.sbs_first) || (l + 1 == shape.num_symbols && shape.sbs_last);
    s.data.clear();
    s.pilots.clear();
    s.pilot_inverse.clear();
    for (size_t k = 0; k < noc; ++k) {
        const size_t bin = first + k;
        const bool pilot = k == 0 || k + 1 == noc || px.is_continual_pilot(bin) ||
                           (s.boundary ? k % dx == 0 : px.is_scattered_pilot(bin, l));
        if (pilot) {
            s.pilots.push_back(static_cast<uint32_t>(k));
            s.pilot_inverse.push_back(px.get_reference(bin, l));
        } else {
            s.data.push_back(static_cast<uint32_t>(k));
        }
    }
    s.null_low = 0;
    s.null_high = 0;
    if (s.boundary) {
        if (shape.sbs_null_cells > s.data.size()) {
            return false;
        }
        s.null_low = shape.sbs_null_cells / 2;
        s.null_high = shape.sbs_null_cells - s.null_low;
    }
    return true;
}

}  // namespace ofdm
}  // namespace atsc3
