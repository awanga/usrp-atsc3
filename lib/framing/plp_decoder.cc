// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga

#include "plp_decoder.h"

#include "framing/baseband_packet.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace atsc3 {
namespace framing {

namespace {

constexpr size_t kChunk = 4096;

// L1D_plp_mod (Table 9.20): uniform QPSK, non-uniform constellations above.
bool modulation_of(uint8_t mod, config::Modulation* out) {
    static constexpr config::Modulation kMod[] = {
        config::Modulation::QPSK,    config::Modulation::NUC_16,   config::Modulation::NUC_64,
        config::Modulation::NUC_256, config::Modulation::NUC_1024, config::Modulation::NUC_4096,
    };
    if (mod >= sizeof(kMod) / sizeof(kMod[0])) {
        return false;
    }
    *out = kMod[mod];
    return true;
}

// L1D_plp_ldm_injection_level (Table 9.24) in dB.
bool injection_db(uint8_t code, double* db) {
    if (code > 30) {
        return false;
    }
    *db = code <= 10 ? 0.5 * code : static_cast<double>(code) - 5.0;
    return true;
}

}  // namespace

bool plp_decoder_config(const L1Detail& detail, size_t subframe, size_t plp, PlpDecoderConfig* out,
                        const char** why) {
    auto fail = [why](const char* reason) {
        if (why != nullptr) {
            *why = reason;
        }
        return false;
    };
    if (subframe >= detail.subframes.size() || plp >= detail.subframes[subframe].plps.size()) {
        return fail("no such PLP");
    }
    const L1DetailSubframe& sf = detail.subframes[subframe];
    const L1DetailPlp& p = sf.plps[plp];
    PlpDecoderConfig c;
    if (sf.mimo || sf.mimo_mixed || sf.miso) {
        return fail("MIMO / MISO");
    }
    if (p.layer != 0) {
        return fail("LDM Enhanced Layer");
    }
    if (p.num_channel_bonded != 0) {
        return fail("channel bonding");
    }
    if (p.type != 0) {
        return fail("dispersed PLP");
    }
    if (p.fec_type > 1) {
        return fail("outer code other than BCH");
    }
    if (!modulation_of(p.mod, &c.modulation) || p.cod > 11) {
        return fail("reserved modulation or code rate");
    }
    c.code_rate = static_cast<config::CodeRate>(p.cod);
    c.short_codeword = p.fec_type == 0;
    if (p.ti_mode == 1) {
        if (p.ti_extended_interleaving) {
            return fail("extended interleaving");
        }
        c.cti = true;
        c.cti_rows = ofdm::cti_num_rows(p.cti_depth, false);
        if (c.cti_rows == 0) {
            return fail("reserved CTI depth");
        }
    } else if (p.ti_mode == 2) {
        if (p.hti_inter_subframe) {
            return fail("inter-Subframe HTI");
        }
        c.hti = true;
    } else if (p.ti_mode != 0) {
        return fail("reserved TI mode");
    }
    // An Enhanced Layer PLP right after a core PLP shares its cells.
    for (size_t e = plp + 1; e < sf.plps.size() && sf.plps[e].layer > 0; ++e) {
        double db = 0.0;
        if (!injection_db(sf.plps[e].ldm_injection_level, &db)) {
            return fail("reserved LDM injection level");
        }
        if (e == plp + 1) {
            c.ldm_alpha = std::pow(10.0, -db / 20.0);
        } else {
            return fail("more than two LDM layers");
        }
    }
    *out = c;
    return true;
}

PlpDecoder::PlpDecoder(const PlpDecoderConfig& config)
    : config_(config), bch_(fec::get_atsc3_bch_config(config.code_rate, config.short_codeword)) {
    const size_t n = config_.short_codeword ? 16200 : 64800;
    const size_t eta = config::Atsc3Config::bits_per_symbol(config_.modulation);
    if (!bit_deinterleaver_.configure(config_.code_rate, config_.modulation,
                                      config_.short_codeword) ||
        !bch_.is_initialized() || (config_.cti && config_.cti_rows < 2)) {
        throw std::invalid_argument("PlpDecoder: unsupported modulation / code / CTI depth");
    }
    block_cells_ = n / eta;
    payload_bits_ = bch_.get_config().info_length;
    ofdm::DemapperConfig dc;
    dc.modulation = config_.modulation;
    dc.code_rate = config_.code_rate;
    dc.noise_variance = 1.0f;  // the weights carry each cell's SNR
    demapper_.set_config(dc);
    fec::LdpcConfig lc;
    lc.code_rate = config_.code_rate;
    lc.short_codeword = config_.short_codeword;
#ifdef ATSC3_FIXED_POINT
    lc.use_fixed_point = true;  // the integer path hdl/rtl/fec/ldpc_decoder.v ports
#endif
    ldpc_ = std::make_unique<fec::LdpcDecoder>(lc);
    PlpTimeDeinterleaverConfig tc;
    tc.block_cells = block_cells_;
    tc.cti = config_.cti;
    tc.cti_rows = config_.cti_rows;
    tc.hti = config_.hti;
    if (!ti_.configure(tc)) {
        throw std::invalid_argument("PlpDecoder: both CTI and HTI");
    }
    chunk_in_.resize(kChunk);
    block_.resize(block_cells_);
    block_weights_.resize(block_cells_);
    llr_.resize(n);
    codeword_.resize(n);
    payload_.resize(payload_bits_);
    bytes_.resize(payload_bits_ / 8);
}

PlpDecoder::~PlpDecoder() = default;

void PlpDecoder::begin(const L1DetailPlp& l1) {
    ti_.begin(l1);
}

void PlpDecoder::push(const sample_t* cells, const ofdm::cell_weight_t* weights, size_t n,
                      const Sink& sink) {
    if (!ti_.active()) {
        return;
    }
    const double alpha = config_.ldm_alpha;
    const double beta = 1.0 / std::sqrt(1.0 + alpha * alpha);
#ifdef ATSC3_FIXED_POINT
    const auto inv_beta_q14 = static_cast<int32_t>(std::lround(16384.0 / beta));
    const auto beta2_q16 = static_cast<uint64_t>(std::lround(65536.0 * beta * beta));
    const auto alpha2_beta2_q32 =
        static_cast<uint64_t>(std::llround(4294967296.0 * alpha * alpha * beta * beta));
#endif
    for (size_t off = 0; off < n; off += kChunk) {
        const size_t len = std::min(kChunk, n - off);
        for (size_t i = 0; i < len; ++i) {
            const sample_t z = cells[off + i];
            const ofdm::cell_weight_t w = weights[off + i];
            if (alpha == 0.0) {
                chunk_in_[i] = {z, w};
                continue;
            }
            // Core cell c = z / beta, noise alpha^2 + 1 / (w beta^2):
            // SNR w beta^2 / (1 + alpha^2 beta^2 w).
#ifdef ATSC3_FIXED_POINT
            auto scale = [inv_beta_q14](int16_t v) {
                const int32_t s = (int32_t{v} * inv_beta_q14 + (1 << 13)) >> 14;
                return static_cast<int16_t>(std::clamp<int32_t>(s, -32767, 32767));
            };
            const uint64_t num = uint64_t{w} * beta2_q16;                     // Q32
            const uint64_t den = 65536u + ((alpha2_beta2_q32 * w) >> 32);     // Q16
            const uint64_t core = std::min<uint64_t>(num / den, UINT32_MAX);  // Q16
            chunk_in_[i] = {sample_t(scale(z.real()), scale(z.imag())),
                            static_cast<ofdm::cell_weight_t>(core)};
#else
            const float wf = w * static_cast<float>(beta * beta);
            chunk_in_[i] = {z / static_cast<float>(beta),
                            wf / (1.0f + static_cast<float>(alpha * alpha) * wf)};
#endif
        }
        ti_.push(chunk_in_.data(), len,
                 [this, &sink](const Cell& c, bool first) { take(c, first, sink); });
    }
}

void PlpDecoder::take(const Cell& c, bool first, const Sink& sink) {
    if (first) {
        block_fill_ = 0;  // a FEC Block cut short by a restart is dropped
    }
    block_[block_fill_] = c.cell;
    block_weights_[block_fill_] = c.weight;
    if (++block_fill_ == block_cells_) {
        decode_block(sink);
        block_fill_ = 0;
    }
}

void PlpDecoder::decode_block(const Sink& sink) {
    FecBlockResult r;
    demapper_.demap_weighted(block_.data(), block_weights_.data(), block_cells_, llr_.data());
    bit_deinterleaver_.deinterleave(llr_.data(), codeword_.data());
    const fec::LdpcResult lr = ldpc_->decode(codeword_.data());
    r.ldpc_ok = lr.converged;
    r.ldpc_iterations = lr.iterations_used;
    const size_t nouter = bch_.get_config().codeword_length;
    if (lr.converged) {
        const int errors = bch_.decode(lr.decoded_bits.data(), nouter, payload_.data());
        r.bch_ok = errors >= 0;
        r.bch_errors = r.bch_ok ? static_cast<size_t>(errors) : 0;
    }
    if (!r.bch_ok) {
        std::copy_n(lr.decoded_bits.begin(), payload_bits_, payload_.begin());
    }
    pack_bits_msb_first(payload_.data(), payload_bits_, bytes_.data());
    bbp_scramble(bytes_.data(), bytes_.size());
    ++blocks_;
    sink(bytes_.data(), bytes_.size(), r);
}

}  // namespace framing
}  // namespace atsc3
