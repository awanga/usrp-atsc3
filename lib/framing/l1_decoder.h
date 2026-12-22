// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga

#pragma once

// L1 signaling receiver for one Frame — A/322 Sections 6.5, 7.2.5, 9.2, 9.3
//
// From the samples of a Frame's Preamble (post-bootstrap rate, CFO removed,
// starting at the first Preamble symbol's guard interval, which follows the
// bootstrap directly) and the bootstrap's preamble_structure:
//   1. each Preamble symbol: guard interval dropped (Table H.1.1), FFT,
//      PreambleDemodulator (cells and per-cell SNR weights);
//   2. L1-Basic: the first cells of symbol 0, demapped with the weights,
//      L1FecDecoder (mode = preamble_structure % 5 + 1), parse_l1_basic;
//   3. L1-Detail: the L1B_L1_Detail_total_cells cells that follow, across
//      the NP = L1B_preamble_num_symbols + 1 Preamble symbols, through the
//      inverse of the Section 7.2.5.2 block interleaver (NP columns),
//      segmented per Section 6.5.3.1, each block decoded, the blocks
//      joined, the L1 padding dropped, parse_l1_detail.
// Under ATSC3_FIXED_POINT the forward FFT is unnormalized and saturates
// its Q1.15 output (fft_engine.h), so each symbol is first shifted right
// by ceil((log2 N + 5) / 2) bits (9 at 8K, 10 at 16K and 32K): input RMS up
// to 0.5 of full scale then leaves the bins' RMS at least 21 dB below full
// scale. The shift costs input resolution: at -20 dBFS input the
// quantization SNR is about 27 dB (8K) or 21 dB (16K/32K); the 2026-12-13
// captures run at -5 dBFS (36-42 dB).
// The FFT window starts at the end of each guard interval; the channel
// estimate absorbs a timing error that stays inside the guard interval
// (as a phase slope the pilot spacing must resolve).
//
// decode() still allocates: a PreambleDemodulator per call and the FFT on
// the first use of each size.
//
// Not handled (fails visibly, detail_ok false with the reason flag set):
// L1-Detail additional parity (L1B_L1_Detail_additional_parity_mode != 0)
// and tone reservation on Preamble symbols after the first
// (L1B_papr_reduction).
//
// Reference: ATSC A/322:2026 Sections 6.5, 7.2.5, 9.2, 9.3, Table H.1.1

#include "framing/l1_fec.h"
#include "framing/l1_signaling.h"
#include "framing/preamble_demod.h"
#include "ofdm/constellation_demapper.h"
#include "ofdm/fft_engine.h"
#include "types.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace atsc3 {
namespace framing {

struct L1DecodeResult {
    bool basic_ok = false;        // L1-Basic FEC and CRC passed
    bool detail_ok = false;       // every L1-Detail block and the CRC passed
    bool unsupported = false;     // additional parity or Preamble tone reservation
    size_t preamble_symbols = 0;  // NP, once L1-Basic decoded
    size_t detail_blocks = 0;
    size_t detail_blocks_ok = 0;
    L1FecResult basic_fec;
    L1Basic basic;
    L1Detail detail;
};

class L1Decoder {
public:
    L1Decoder();
    ~L1Decoder();

    // Samples one Preamble symbol takes (FFT size + guard interval) for a
    // preamble_structure; 0 if reserved.
    static size_t symbol_length(unsigned preamble_structure);

    // n must cover the NP symbols that L1-Basic signals (at most 5 for
    // L1B_preamble_num_symbols = 4: 5 x symbol_length()); with fewer the
    // L1-Detail decode fails. Returns basic_ok && detail_ok.
    bool decode(const sample_t* samples, size_t n, unsigned preamble_structure,
                L1DecodeResult* out);

private:
    // FFT of the symbol at in (fft.get_size() samples) into bins_.
    void transform(ofdm::FftEngine& fft, const sample_t* in);
    // Demap n cells with their weights for one coded block and decode it.
    bool decode_block(const L1FecParams& p, const sample_t* cells,
                      const ofdm::cell_weight_t* weights, uint8_t* bits, L1FecResult* r);
    ofdm::FftEngine& fft_for(size_t size);

    std::unique_ptr<ofdm::FftEngine> fft_[3];  // 8K, 16K, 32K
    L1FecDecoder fec_;
    std::vector<sample_t> fft_in_;
    std::vector<sample_t> bins_;
    std::vector<sample_t> cells_;  // every cell of the NP symbols, in order
    std::vector<ofdm::cell_weight_t> weights_;
    std::vector<sample_t> detail_cells_;  // L1-Detail cells, de-interleaved
    std::vector<ofdm::cell_weight_t> detail_weights_;
    std::vector<int8_t> llr_;
    std::vector<uint8_t> bits_;
    std::vector<uint8_t> detail_bits_;
};

}  // namespace framing
}  // namespace atsc3
