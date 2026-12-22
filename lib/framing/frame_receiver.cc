// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga

#include "frame_receiver.h"

#include "config/atsc3_config.h"
#include "framing/subframe_demod.h"
#include "sync/bootstrap_signal.h"

#include <algorithm>

namespace atsc3 {
namespace framing {

namespace {

constexpr size_t kMaxFft = 32768;

bool same(const PlpDecoderConfig& a, const PlpDecoderConfig& b) {
    return a.modulation == b.modulation && a.code_rate == b.code_rate &&
           a.short_codeword == b.short_codeword && a.cti == b.cti && a.cti_rows == b.cti_rows &&
           a.hti == b.hti && a.ldm_alpha == b.ldm_alpha;
}

}  // namespace

FrameReceiver::FrameReceiver(Sink sink)
    : sink_(std::move(sink)),
      bins_(kMaxFft),
      scratch_(kMaxFft),
      cells_(kMaxFft),
      weights_(kMaxFft) {}

FrameReceiver::~FrameReceiver() = default;

void FrameReceiver::select_plp(uint8_t id) {
    if (std::find(selected_.begin(), selected_.end(), id) == selected_.end()) {
        selected_.push_back(id);
    }
}

const PlpDecoder* FrameReceiver::plp_decoder(uint8_t id) const {
    const auto it = plps_.find(id);
    return it == plps_.end() ? nullptr : it->second.decoder.get();
}

ofdm::FftEngine& FrameReceiver::fft_for(size_t size) {
    const int i = size == 8192 ? 0 : size == 16384 ? 1 : 2;
    if (!fft_[i]) {
        ofdm::FftConfig c;
        c.size = static_cast<ofdm::FftSize>(size);
        c.dc_centered = true;
        fft_[i] = ofdm::FftEngine::create(c);
    }
    return *fft_[i];
}

void FrameReceiver::route(const sample_t* cells, const ofdm::cell_weight_t* weights, size_t n) {
    const size_t lo = cell_index_, hi = cell_index_ + n;
    for (const Route& r : routes_) {
        const size_t a = std::max(lo, r.start), b = std::min(hi, r.start + r.size);
        if (a < b) {
            const uint8_t id = r.id;
            r.decoder->push(cells + (a - lo), weights + (a - lo), b - a,
                            [this, id](const uint8_t* bbp, size_t len, const FecBlockResult& res) {
                                sink_(id, bbp, len, res);
                            });
        }
    }
    cell_index_ = hi;
}

bool FrameReceiver::process(const sample_t* samples, size_t n, unsigned preamble_structure,
                            FrameResult* out) {
    *out = FrameResult{};
    if (!l1_.decode(samples, n, preamble_structure, &out->l1)) {
        out->error = out->l1.unsupported ? "L1: unsupported feature" : "L1 not decoded";
        return false;
    }
    const L1Basic& basic = out->l1.basic;
    const L1Detail& detail = out->l1.detail;
    if (basic.frame_length_mode == 0 && basic.excess_samples_per_symbol != 0) {
        out->error = "time-aligned Frame with excess samples";
        return false;
    }
    sync::PreambleStructure ps;
    sync::preamble_structure_params(preamble_structure, &ps);
    const size_t np = out->l1.preamble_symbols;
    size_t pos = np * (ps.fft_size + ps.guard_interval);
    size_t total = pos;
    for (const L1DetailSubframe& sf : detail.subframes) {
        const size_t fft = size_t{8192} << sf.fft_size;
        total += (sf.num_ofdm_symbols + size_t{1}) *
                 (fft + config::guard_interval_samples(
                            static_cast<config::GuardInterval>(sf.guard_interval)));
    }
    out->samples = total;
    if (n < total) {
        out->error = "samples end before the Frame does";
        return false;
    }

    for (size_t s = 0; s < detail.subframes.size(); ++s) {
        const L1DetailSubframe& sf = detail.subframes[s];
        if (sf.fft_size > 2) {
            out->error = "reserved FFT size";
            return false;
        }
        SubframeDemodConfig dc;
        dc.shape.fft_size = size_t{8192} << sf.fft_size;
        dc.shape.reduced_carriers = sf.reduced_carriers;
        dc.shape.pattern = static_cast<config::PilotPattern>(sf.scattered_pilot_pattern);
        dc.shape.scattered_pilot_boost = sf.scattered_pilot_boost;
        dc.shape.num_symbols = sf.num_ofdm_symbols + size_t{1};
        dc.shape.sbs_first = sf.sbs_first != 0;
        dc.shape.sbs_last = sf.sbs_last != 0;
        dc.shape.sbs_null_cells = sf.sbs_null_cells;
        dc.frequency_interleaver = sf.frequency_interleaver != 0;
        dc.first_symbol_index = s == 0 ? np : 0;
        const size_t gi =
            config::guard_interval_samples(static_cast<config::GuardInterval>(sf.guard_interval));
        if (gi == 0 || sf.scattered_pilot_boost > 4 ||
            !ofdm::pilot_pattern_allowed(dc.shape.fft_size, dc.shape.pattern) ||
            sf.reduced_carriers > 4) {
            out->error = "Subframe parameters outside A/322";
            return false;
        }
        SubframeDemodulator demod(dc);

        routes_.clear();
        for (size_t i = 0; i < sf.plps.size(); ++i) {
            const L1DetailPlp& p = sf.plps[i];
            if (std::find(selected_.begin(), selected_.end(), p.id) == selected_.end()) {
                continue;
            }
            PlpDecoderConfig pc;
            const char* why = nullptr;
            if (!plp_decoder_config(detail, s, i, &pc, &why)) {
                out->plp_skipped = why;
                continue;
            }
            Plp& entry = plps_[p.id];
            if (!entry.decoder || !same(entry.config, pc)) {
                entry.config = pc;
                entry.decoder = std::make_unique<PlpDecoder>(pc);
            }
            entry.decoder->begin(p);
            routes_.push_back({entry.decoder.get(), p.id, p.start, p.size});
        }

        cell_index_ = 0;
        if (s == 0) {
            const sample_t* pc = nullptr;
            const ofdm::cell_weight_t* pw = nullptr;
            const size_t count = l1_.payload_cells(&pc, &pw);
            route(pc, pw, count);
        }
        ofdm::FftEngine& fft = fft_for(dc.shape.fft_size);
        for (size_t l = 0; l < dc.shape.num_symbols; ++l) {
            ofdm::transform_symbol(fft, samples + pos + gi, bins_.data(), scratch_.data());
            pos += dc.shape.fft_size + gi;
            demod.push(bins_.data());
            size_t m = 0;
            while (demod.pop(cells_.data(), weights_.data(), &m)) {
                route(cells_.data(), weights_.data(), demod.num_cells(m));
            }
        }
    }
    out->ok = true;
    return true;
}

}  // namespace framing
}  // namespace atsc3
