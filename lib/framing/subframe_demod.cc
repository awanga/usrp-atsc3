// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga

#include "subframe_demod.h"

#include "config/atsc3_config.h"
#include "ofdm/preamble.h"

#include <cstdlib>
#include <stdexcept>

namespace atsc3 {
namespace framing {

namespace {

#ifdef ATSC3_FIXED_POINT
constexpr sample_t::value_type kUnity = 32767;

int32_t div_round(int64_t num, int64_t den) {
    return static_cast<int32_t>(num >= 0 ? (num + den / 2) / den : -((-num + den / 2) / den));
}
#else
constexpr sample_t::value_type kUnity = 1.0f;
#endif

// Estimate at symbol m between estimates a (symbol p) and b (symbol n).
sample_t lerp(sample_t a, sample_t b, size_t p, size_t n, size_t m) {
    if (p == n) {
        return a;
    }
#ifdef ATSC3_FIXED_POINT
    const auto wa = static_cast<int64_t>(n - m), wb = static_cast<int64_t>(m - p);
    const auto d = static_cast<int64_t>(n - p);
    return sample_t(static_cast<int16_t>(div_round(a.real() * wa + b.real() * wb, d)),
                    static_cast<int16_t>(div_round(a.imag() * wa + b.imag() * wb, d)));
#else
    const float f = static_cast<float>(m - p) / static_cast<float>(n - p);
    return a * (1.0f - f) + b * f;
#endif
}

}  // namespace

SubframeDemodulator::SubframeDemodulator(const SubframeDemodConfig& config) : config_(config) {
    const ofdm::SubframeShape& shape = config_.shape;
    // Layouts by symbol type: an SBS (also the pilot-bearing carrier set)
    // and the Dy phases of a data symbol.
    ofdm::PilotExtractorConfig pc;
    pc.fft_size = shape.fft_size;
    pc.pattern = shape.pattern;
    if (!ofdm::pilot_pattern_allowed(shape.fft_size, shape.pattern)) {
        throw std::invalid_argument("SubframeDemodulator: pattern not allowed at this FFT size");
    }
    dy_ = ofdm::get_pilot_pattern_params(shape.pattern, shape.fft_size).dy;
    ofdm::SubframeShape probe = shape;
    probe.num_symbols = dy_ + 1;
    probe.sbs_first = true;
    probe.sbs_last = false;
    if (shape.num_symbols == 0 || !ofdm::symbol_layout(probe, 0, &boundary_)) {
        throw std::invalid_argument("SubframeDemodulator: Subframe shape outside A/322");
    }
    data_.resize(dy_);
    for (size_t phase = 0; phase < dy_; ++phase) {
        // l = Dy + phase is a data symbol of the probe with l mod Dy = phase.
        probe.num_symbols = 2 * dy_ + 1;
        if (!ofdm::symbol_layout(probe, dy_ + phase, &data_[phase])) {
            throw std::invalid_argument("SubframeDemodulator: Subframe shape outside A/322");
        }
    }
    noc_ = ofdm::num_carriers(shape.fft_size, shape.reduced_carriers);
    first_bin_ = config::first_carrier_bin(shape.fft_size, noc_);

    carriers_ = boundary_.pilots;
    inverse_.resize(carriers_.size());
    carrier_slot_.assign(noc_, -1);
    for (size_t j = 0; j < carriers_.size(); ++j) {
        inverse_[j] = std::abs(boundary_.pilot_inverse[j].real());
        carrier_slot_[carriers_[j]] = static_cast<int32_t>(j);
    }
    window_.resize(carriers_.size());
    const size_t span = config_.smoothing_carriers;
    for (size_t j = 0, a = 0, b = 0; j < carriers_.size(); ++j) {
        while (b < carriers_.size() && carriers_[b] <= carriers_[j] + span) {
            ++b;
        }
        while (carriers_[a] + span < carriers_[j]) {
            ++a;
        }
        window_[j] = static_cast<uint32_t>(b - a);
    }

    ls_.assign(2 * dy_ * carriers_.size(), sample_t{});
    ls_valid_.assign(2 * dy_ * carriers_.size(), 0);
    bins_.assign(dy_ * noc_, sample_t{});
    pseudo_.resize(carriers_.size());
    for (size_t j = 0; j < carriers_.size(); ++j) {
        pseudo_[j] = ofdm::PilotSymbol{};
        pseudo_[j].subcarrier_index = first_bin_ + carriers_[j];
        pseudo_[j].inverse_reference = sample_t(kUnity, sample_t::value_type{});
        pseudo_[j].type = ofdm::PilotType::SCATTERED;
    }

    channel::ChannelEstimatorConfig ce;
    ce.fft_size = shape.fft_size;
    ce.first_active_carrier = first_bin_;
    ce.num_active_carriers = noc_;
    ce.smoothing_carriers = span;
    estimator_.set_config(ce);
    channel::EqualizerConfig eq;
    eq.fft_size = shape.fft_size;
    eq.first_active_carrier = first_bin_;
    eq.num_active_carriers = noc_;
    eq.mode = channel::EqualizationMode::ZERO_FORCING;
    eq.enable_phase_tracking = false;
    equalizer_.set_config(eq);
    ofdm::FreqDeinterleaverConfig fc;
    fc.fft_size = shape.fft_size;
    deinterleaver_.set_config(fc);

    size_t most = boundary_.data.size();
    for (const ofdm::SymbolLayout& d : data_) {
        most = std::max(most, d.data.size());
    }
    scratch_.resize(most);
    ordered_.resize(most);
}

const ofdm::SymbolLayout& SubframeDemodulator::layout_of(size_t l) const {
    const ofdm::SubframeShape& s = config_.shape;
    if ((l == 0 && s.sbs_first) || (l + 1 == s.num_symbols && s.sbs_last)) {
        return boundary_;
    }
    return data_[l % dy_];
}

size_t SubframeDemodulator::num_cells(size_t l) const {
    return layout_of(l).num_active();
}

size_t SubframeDemodulator::total_cells() const {
    size_t n = 0;
    for (size_t l = 0; l < config_.shape.num_symbols; ++l) {
        n += num_cells(l);
    }
    return n;
}

bool SubframeDemodulator::push(const sample_t* bins) {
    const size_t num = config_.shape.num_symbols;
    if (pushed_ == num || popped_ + dy_ <= pushed_) {
        return false;
    }
    const size_t l = pushed_;
    std::copy(bins + first_bin_, bins + first_bin_ + noc_, bins_.begin() + (l % dy_) * noc_);
    const size_t row = (l % (2 * dy_)) * carriers_.size();
    std::fill(ls_valid_.begin() + row, ls_valid_.begin() + row + carriers_.size(), 0);
    const ofdm::SymbolLayout& lay = layout_of(l);
    for (size_t i = 0; i < lay.pilots.size(); ++i) {
        const size_t j = static_cast<size_t>(carrier_slot_[lay.pilots[i]]);
        ofdm::PilotSymbol p{};
        p.received_value = bins[first_bin_ + lay.pilots[i]];
        p.inverse_reference = lay.pilot_inverse[i];
        ls_[row + j] = p.estimate_channel();
        ls_valid_[row + j] = 1;
    }
    ++pushed_;
    return true;
}

bool SubframeDemodulator::pop(sample_t* cells, ofdm::cell_weight_t* weights, size_t* l) {
    const size_t num = config_.shape.num_symbols;
    const size_t m = popped_;
    if (m == num || pushed_ < std::min(m + dy_, num)) {
        return false;
    }
    estimate(m);
    const ofdm::SymbolLayout& lay = layout_of(m);
    const size_t n = lay.data.size();
    const WeightedCell* src = scratch_.data();
    if (config_.frequency_interleaver) {
        deinterleaver_.set_symbol_index(config_.first_symbol_index + m);
        deinterleaver_.deinterleave(scratch_.data(), ordered_.data(), n);
        src = ordered_.data();
    }
    for (size_t i = lay.null_low, o = 0; i + lay.null_high < n; ++i, ++o) {
        cells[o] = src[i].cell;
        if (weights != nullptr) {
            weights[o] = src[i].weight;
        }
    }
    if (l != nullptr) {
        *l = m;
    }
    ++popped_;
    return true;
}

void SubframeDemodulator::estimate(size_t m) {
    const size_t nc = carriers_.size();
    const size_t oldest = pushed_ > 2 * dy_ ? pushed_ - 2 * dy_ : 0;
    for (size_t j = 0; j < nc; ++j) {
        size_t p = m + 1, n = m + 1;
        for (size_t q = m + 1; q-- > oldest;) {
            if (ls_valid_[(q % (2 * dy_)) * nc + j]) {
                p = q;
                break;
            }
        }
        for (size_t q = m; q < pushed_; ++q) {
            if (ls_valid_[(q % (2 * dy_)) * nc + j]) {
                n = q;
                break;
            }
        }
        sample_t h{};
        if (p <= m && n < pushed_) {
            h = lerp(ls_[(p % (2 * dy_)) * nc + j], ls_[(n % (2 * dy_)) * nc + j], p, n, m);
        } else if (p <= m) {
            h = ls_[(p % (2 * dy_)) * nc + j];
        } else if (n < pushed_) {
            h = ls_[(n % (2 * dy_)) * nc + j];
        }
        pseudo_[j].received_value = h;
    }
    const channel::ChannelEstimate est = estimator_.estimate(pseudo_, m);

    // Noise per bin: |Y/X - H|^2 |X|^2 at symbol m's own pilots, scaled by
    // w / (w - 1) for the pilot's share of its own smoothed estimate.
    const ofdm::SymbolLayout& lay = layout_of(m);
    const size_t row = (m % (2 * dy_)) * nc;
#ifdef ATSC3_FIXED_POINT
    int64_t acc = 0;
#else
    double acc = 0.0;
#endif
    size_t count = 0;
    for (uint32_t k : lay.pilots) {
        const auto j = static_cast<size_t>(carrier_slot_[k]);
        const uint32_t w = window_[j];
        if (w < 2) {
            continue;
        }
        const sample_t raw = ls_[row + j];
        const sample_t h = est.h_estimate[k];
#ifdef ATSC3_FIXED_POINT
        const int64_t dr = int64_t{raw.real()} - h.real(), di = int64_t{raw.imag()} - h.imag();
        const int64_t inv = inverse_[j];
        const int64_t bin = ((((dr * dr + di * di) << 15) / inv) << 15) / inv;  // Q30
        acc += bin * w / (w - 1);
#else
        const double inv = inverse_[j];
        acc += std::norm(raw - h) / (inv * inv) * w / (w - 1);
#endif
        ++count;
    }
    noise_power_t noise{};
    if (count > 0) {
#ifdef ATSC3_FIXED_POINT
        noise = acc / static_cast<int64_t>(count);
#else
        noise = static_cast<float>(acc / static_cast<double>(count));
#endif
    }

    const sample_t* bins = bins_.data() + (m % dy_) * noc_;
    for (size_t i = 0; i < lay.data.size(); ++i) {
        const uint32_t k = lay.data[i];
        const sample_t h = est.h_estimate[k];
        scratch_[i].cell = equalizer_.equalize_sample(bins[k], h);
        scratch_[i].weight = cell_snr(h, noise);
    }
}

}  // namespace framing
}  // namespace atsc3
