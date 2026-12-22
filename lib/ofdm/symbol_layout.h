// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga

#pragma once

// Cell layout of a Subframe's data and Subframe Boundary symbols —
// A/322 Sections 7.2.4, 7.2.6.3, 7.2.6.4, 8.1
//
// A Subframe is an optional Subframe Boundary symbol (SBS), data symbols,
// and an optional SBS (7.2.4), with the symbol index l restarting at 0 on
// its first symbol (8.1.1). On relative carrier k (0 .. NoC-1):
//   - edge pilots at k = 0 and NoC-1 in every symbol (8.1.5);
//   - continual pilots in every symbol (8.1.4): the common set (absolute
//     carriers, amplitude A_CP) and the pattern's additional set (A_SP);
//   - data symbols: scattered pilots where k mod (Dx Dy) = Dx (l mod Dy)
//     (8.1.3.1); SBS: Subframe Boundary pilots where k mod Dx = 0 (8.1.7);
//   - every other carrier is a data cell; in an SBS the
//     floor(L1D_sbs_null_cells / 2) lowest and the rest of the highest data
//     cells are null cells (7.2.6.4).
// The frequency interleaver permutes all data cells of a symbol, the SBS
// null cells included (7.3). Without tone reservation the data-cell counts
// are those of Tables 7.3-7.6; tone reservation is not modelled.
//
// Reference: ATSC A/322:2026 Sections 7.2.4, 7.2.6, 7.3, 8.1

#include "config/atsc3_config.h"
#include "types.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace atsc3 {
namespace ofdm {

struct SubframeShape {
    size_t fft_size = 8192;
    unsigned reduced_carriers = 0;  // Cred_coeff
    config::PilotPattern pattern = config::PilotPattern::SP6_4;
    unsigned scattered_pilot_boost = 0;  // L1D_scattered_pilot_boost
    size_t num_symbols = 0;              // data and SBS symbols
    bool sbs_first = false;
    bool sbs_last = false;
    size_t sbs_null_cells = 0;  // L1D_sbs_null_cells
};

struct SymbolLayout {
    bool boundary = false;
    // Relative carriers of the data cells, ascending: the frequency
    // interleaver's cells, null cells included.
    std::vector<uint32_t> data;
    // Null cells: the first null_low and the last null_high of data.
    size_t null_low = 0;
    size_t null_high = 0;
    // Relative carriers of every pilot, ascending, and 1 / (transmitted
    // value) for each (+-1/A, as ofdm::PilotSymbol::inverse_reference).
    std::vector<uint32_t> pilots;
    std::vector<sample_t> pilot_inverse;

    size_t num_active() const {
        return data.size() - null_low - null_high;
    }
};

// Layout of symbol l of a Subframe. False for an FFT size, carrier
// reduction or pattern outside A/322 (Tables 7.1, 8.3), a boost of 5-7, l
// outside the Subframe, or more null cells than the SBS has data cells.
bool symbol_layout(const SubframeShape& shape, size_t l, SymbolLayout* out);

}  // namespace ofdm
}  // namespace atsc3
