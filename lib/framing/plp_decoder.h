// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga

#pragma once

// PLP decoder — a PLP's data cells, Subframe by Subframe, to its Baseband
// Packets (A/322 Sections 5.2.3, 6.1-6.4, 7.1)
//
//   1. LDM core layer (6.4): the cells are beta (c + alpha e); the core
//      cell c is demapped from z / beta with the Enhanced Layer counted as
//      noise of power alpha^2 (alpha, beta of Table 6.16);
//   2. time de-interleaving (7.1): CTI with the commutator at
//      L1D_plp_CTI_start_row on the Subframe's first cell of the PLP, the
//      first complete FEC Block leaving the de-interleaver
//      C + Nrows (Nrows - 1) cells later, C from L1D_plp_CTI_fec_block_start
//      (9.3); HTI within a Subframe (7.1.5): its interleaving frame of
//      L1D_plp_HTI_num_fec_blocks + 1 FEC Blocks split into N_TI TI Blocks
//      (7.1.5.1), each through the Twisted Block and Cell de-interleavers;
//      without time interleaving FEC Blocks start at
//      L1D_plp_fec_block_start;
//   3. per FEC Block: weighted demapping (ConstellationDemapper, noise
//      variance 1, the weights carrying each cell's SNR), bit
//      de-interleaving, LDPC, BCH, Baseband Packet descrambling (5.2.3).
// The CTI's commutator must continue across Subframes; when the signalled
// start row says a Subframe was missed, the decoder starts over from that
// Subframe (resyncs counts it).
//
// Not handled (plp_decoder_config() returns false): inter-Subframe HTI
// (the Convolutional Delay Line), CRC or no outer
// code (fec_type 2-5), MIMO, channel bonding, dispersed PLPs (type 1),
// LDM Enhanced Layers, extended interleaving.
//
// AXI4-S Interface Contract:
//   Input:  TDATA={cell, weight} (the PLP's data cells) TVALID TREADY TLAST(Subframe)
//   Output: TDATA=uint8 (descrambled BBP byte)          TVALID TREADY TLAST(BBP)
//
// Reference: ATSC A/322:2026 Sections 5.2.3, 6.1-6.4, 7.1, 9.3

#include "config/atsc3_config.h"
#include "fec/bch_decoder.h"
#include "fec/bit_deinterleaver.h"
#include "fec/ldpc_decoder.h"
#include "framing/l1_signaling.h"
#include "ofdm/constellation_demapper.h"
#include "ofdm/time_deinterleaver.h"
#include "types.h"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

namespace atsc3 {
namespace framing {

struct PlpDecoderConfig {
    config::Modulation modulation = config::Modulation::QPSK;
    config::CodeRate code_rate = config::CodeRate::RATE_7_15;
    bool short_codeword = false;  // 16200-bit LDPC
    bool cti = false;             // CTI
    size_t cti_rows = 0;
    bool hti = false;  // intra-Subframe HTI (neither: no time interleaving)
    // LDM core layer: Table 6.16 alpha (0 when the PLP is not layered).
    double ldm_alpha = 0.0;
};

// Settings for PLP index plp of Subframe subframe. False, with the reason
// in *why if not null, for anything the decoder does not handle.
bool plp_decoder_config(const L1Detail& detail, size_t subframe, size_t plp, PlpDecoderConfig* out,
                        const char** why = nullptr);

struct FecBlockResult {
    bool ldpc_ok = false;
    bool bch_ok = false;
    size_t bch_errors = 0;
    size_t ldpc_iterations = 0;
};

class PlpDecoder {
public:
    // bbp: the descrambled Baseband Packet (Kpayload / 8 bytes, Tables 6.1
    // and 6.2); its bytes are hard decisions when the result is not ok.
    using Sink = std::function<void(const uint8_t* bbp, size_t len, const FecBlockResult& r)>;

    // Throws std::invalid_argument for a configuration the FEC chain lacks.
    explicit PlpDecoder(const PlpDecoderConfig& config);
    ~PlpDecoder();

    // Start of the PLP's cells in a Subframe, with that Subframe's
    // L1-Detail fields for the PLP.
    void begin(const L1DetailPlp& l1);
    // The next n of them (data-cell index order from L1D_plp_start);
    // decodes each FEC Block that completes into sink.
    void push(const sample_t* cells, const ofdm::cell_weight_t* weights, size_t n,
              const Sink& sink);

    size_t blocks() const {
        return blocks_;
    }
    size_t resyncs() const {
        return resyncs_;
    }

private:
    struct Cell {
        sample_t cell;
        ofdm::cell_weight_t weight;
    };
    void start(const L1DetailPlp& l1);
    void decode_block(const Sink& sink);
    void take(const Cell& c, const Sink& sink);
    void take_ti(const Cell& c, const Sink& sink);

    PlpDecoderConfig config_;
    size_t block_cells_ = 0;
    size_t payload_bits_ = 0;
    ofdm::CtiDeinterleaver<Cell> cti_;
    ofdm::HtiDeinterleaver<Cell> hti_;
    ofdm::HtiConfig hti_config_;
    std::vector<Cell> ti_in_;
    std::vector<Cell> ti_out_;
    size_t ti_fill_ = 0;
    size_t ti_block_ = 0;   // TI Block s of the Subframe's interleaving frame
    size_t ti_count_ = 0;   // N_TI
    size_t if_blocks_ = 0;  // FEC Blocks in the interleaving frame
    bool started_ = false;
    bool skip_ = false;         // no FEC Block start known yet (no TI)
    uint64_t out_index_ = 0;    // de-interleaver outputs so far
    uint64_t block_start_ = 0;  // output index of the next FEC Block
    size_t blocks_ = 0;
    size_t resyncs_ = 0;

    ofdm::ConstellationDemapper demapper_;
    fec::BitDeinterleaver bit_deinterleaver_;
    std::unique_ptr<fec::LdpcDecoder> ldpc_;
    fec::BchDecoder bch_;
    std::vector<Cell> chunk_in_;
    std::vector<Cell> chunk_out_;
    std::vector<sample_t> block_;
    std::vector<ofdm::cell_weight_t> block_weights_;
    size_t block_fill_ = 0;
    std::vector<int8_t> llr_;
    std::vector<int8_t> codeword_;
    std::vector<uint8_t> payload_;
    std::vector<uint8_t> bytes_;
};

}  // namespace framing
}  // namespace atsc3
