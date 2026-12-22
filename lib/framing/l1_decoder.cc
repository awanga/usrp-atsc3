// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga

#include "l1_decoder.h"

#include "sync/bootstrap_signal.h"

#include <algorithm>

namespace atsc3 {
namespace framing {

namespace {

constexpr size_t kMaxFft = 32768;
constexpr size_t kMaxPreambleSymbols = 5;  // L1B_preamble_num_symbols is 3 bits, max 4 + 1

int fft_index(size_t size) {
    switch (size) {
        case 8192:
            return 0;
        case 16384:
            return 1;
        case 32768:
            return 2;
        default:
            return -1;
    }
}

}  // namespace

L1Decoder::L1Decoder()
    : fft_in_(kMaxFft),
      bins_(kMaxFft),
      cells_(kMaxFft * kMaxPreambleSymbols),
      weights_(kMaxFft * kMaxPreambleSymbols),
      detail_cells_(kMaxFft * kMaxPreambleSymbols),
      detail_weights_(kMaxFft * kMaxPreambleSymbols),
      llr_(16200 * 2),
      bits_(6480) {
    detail_bits_.reserve(8 * 8191);  // L1B_L1_Detail_size_bytes is 13 bits
}

L1Decoder::~L1Decoder() = default;

size_t L1Decoder::symbol_length(unsigned preamble_structure) {
    sync::PreambleStructure s;
    if (!sync::preamble_structure_params(preamble_structure, &s)) {
        return 0;
    }
    return s.fft_size + s.guard_interval;
}

ofdm::FftEngine& L1Decoder::fft_for(size_t size) {
    const int i = fft_index(size);
    if (!fft_[i]) {
        ofdm::FftConfig c;
        c.size = static_cast<ofdm::FftSize>(size);
        c.dc_centered = true;
        fft_[i] = ofdm::FftEngine::create(c);
    }
    return *fft_[i];
}

void L1Decoder::transform(ofdm::FftEngine& fft, const sample_t* in) {
#ifdef ATSC3_FIXED_POINT
    const size_t n = fft.get_size();
    int log2n = 0;
    while ((size_t{1} << log2n) < n) {
        ++log2n;
    }
    const int shift = (log2n + 5 + 1) / 2;
    const int32_t half = int32_t{1} << (shift - 1);
    for (size_t i = 0; i < n; ++i) {
        fft_in_[i] = sample_t(static_cast<int16_t>((int32_t{in[i].real()} + half) >> shift),
                              static_cast<int16_t>((int32_t{in[i].imag()} + half) >> shift));
    }
    fft.process(fft_in_.data(), bins_.data());
#else
    fft.process(in, bins_.data());
#endif
}

bool L1Decoder::decode_block(const L1FecParams& p, const sample_t* cells,
                             const ofdm::cell_weight_t* weights, uint8_t* bits, L1FecResult* r) {
    ofdm::DemapperConfig dc;
    dc.modulation = p.modulation;
    dc.code_rate = p.constellation_rate;
    dc.noise_variance = 1.0f;  // the weights carry each cell's SNR
    ofdm::ConstellationDemapper demapper(dc);
    demapper.demap_weighted(cells, weights, p.num_cells, llr_.data());
    return fec_.decode(p, llr_.data(), bits, r);
}

bool L1Decoder::decode(const sample_t* samples, size_t n, unsigned preamble_structure,
                       L1DecodeResult* out) {
    *out = L1DecodeResult{};
    sync::PreambleStructure ps;
    if (!sync::preamble_structure_params(preamble_structure, &ps) || fft_index(ps.fft_size) < 0) {
        return false;
    }
    const size_t sym_len = ps.fft_size + ps.guard_interval;
    if (n < sym_len) {
        return false;
    }
    ofdm::FftEngine& fft = fft_for(ps.fft_size);

    // L1-Basic, from symbol 0 (always Cred_coeff 4, Section 7.2.5.1).
    PreambleDemodConfig dcfg;
    dcfg.fft_size = ps.fft_size;
    dcfg.dx = ps.pilot_dx;
    PreambleDemodulator first(dcfg);
    transform(fft, samples + ps.guard_interval);
    const size_t cells0 = first.demodulate(bins_.data(), cells_.data(), weights_.data());

    L1FecParams bp;
    if (!l1_fec_params(L1Kind::BASIC, ps.l1_basic_mode, kL1BasicBits, &bp) ||
        bp.num_cells > cells0) {
        return false;
    }
    if (!decode_block(bp, cells_.data(), weights_.data(), bits_.data(), &out->basic_fec)) {
        return false;
    }
    if (!parse_l1_basic(bits_.data(), &out->basic)) {
        return false;
    }
    out->basic_ok = true;
    const L1Basic& b = out->basic;
    const size_t np = static_cast<size_t>(b.preamble_num_symbols) + 1;
    out->preamble_symbols = np;
    if (b.l1_detail_additional_parity_mode != 0 || (b.papr_reduction != 0 && np > 1)) {
        out->unsupported = true;
        return false;
    }

    // Later symbols use L1B_preamble_reduced_carriers.
    size_t total = cells0;
    if (np > 1) {
        if (n < np * sym_len || b.preamble_reduced_carriers > 4) {
            return false;
        }
        dcfg.later_cred = b.preamble_reduced_carriers;
        PreambleDemodulator later(dcfg);
        later.demodulate(bins_.data(), cells_.data(), weights_.data());  // symbol 0 again
        for (size_t l = 1; l < np; ++l) {
            transform(fft, samples + l * sym_len + ps.guard_interval);
            total += later.demodulate(bins_.data(), cells_.data() + total, weights_.data() + total);
        }
    }

    // Section 7.2.5.2: y(i Lr + j) = x(j Lc + i) for the first Lr Lc cells,
    // Lc = NP, Lr = floor(total / NP); the rest unchanged.
    const size_t t = b.l1_detail_total_cells;
    if (bp.num_cells + t > total) {
        return false;
    }
    const sample_t* y = cells_.data() + bp.num_cells;
    const ofdm::cell_weight_t* yw = weights_.data() + bp.num_cells;
    const size_t lc = np, lr = t / np;
    for (size_t m = 0; m < t; ++m) {
        size_t src = m;
        if (m < lr * lc) {
            src = (m % lc) * lr + m / lc;  // x(j Lc + i) = y(i Lr + j)
        }
        detail_cells_[m] = y[src];
        detail_weights_[m] = yw[src];
    }

    const int mode = b.l1_detail_fec_type + 1;
    const L1DetailSegmentation seg = l1_detail_segmentation(mode, b.l1_detail_size_bytes);
    out->detail_blocks = seg.num_blocks;
    detail_bits_.clear();
    size_t pos = 0;
    bool all_ok = seg.num_blocks > 0;
    for (size_t blk = 0; blk < seg.num_blocks; ++blk) {
        L1FecParams dp;
        if (!l1_fec_params(L1Kind::DETAIL, mode, seg.ksig, &dp) || pos + dp.num_cells > t) {
            return false;
        }
        L1FecResult r;
        const bool ok = decode_block(dp, detail_cells_.data() + pos, detail_weights_.data() + pos,
                                     bits_.data(), &r);
        out->detail_blocks_ok += ok;
        all_ok = all_ok && ok;
        detail_bits_.insert(detail_bits_.end(), bits_.begin(),
                            bits_.begin() + static_cast<std::ptrdiff_t>(dp.ksig));
        pos += dp.num_cells;
    }
    if (!all_ok) {
        return false;
    }
    // Figure 6.29: the L1 padding follows the L1-Detail bits.
    detail_bits_.resize(8 * static_cast<size_t>(b.l1_detail_size_bytes));
    out->detail_ok = parse_l1_detail(detail_bits_.data(), detail_bits_.size(), b, &out->detail);
    return out->detail_ok;
}

}  // namespace framing
}  // namespace atsc3
