// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga

#pragma once

// PLP time de-interleaving with FEC Block alignment (A/322 Sections 7.1,
// 9.3): a PLP's data cells, Subframe by Subframe, to its FEC Blocks.
//
//   - CTI (7.1.4): the commutator is placed at L1D_plp_CTI_start_row on the
//     first Subframe's first cell of the PLP and continues across
//     Subframes; the first complete FEC Block leaves the de-interleaver
//     C + Nrows (Nrows - 1) cells later, C from L1D_plp_CTI_fec_block_start
//     (9.3: F = C + Nrows ((start_row + C) mod Nrows)). A start row that
//     disagrees with the commutator means a Subframe was missed: the
//     de-interleaver starts over from that Subframe (resyncs counts it).
//     A signalled F that gives C < 0 is inconsistent: the Subframe is
//     skipped (C counts cells, so the transmitter cannot produce it).
//   - HTI within a Subframe (7.1.5): the interleaving frame of
//     L1D_plp_HTI_num_fec_blocks + 1 FEC Blocks splits into N_TI TI Blocks
//     (7.1.5.1, smaller first), each through the Twisted Block and the
//     optional Cell de-interleaver; nothing carries across Subframes.
//   - No time interleaving: FEC Blocks start at L1D_plp_fec_block_start of
//     the first Subframe that signals one (0x7fff: none begins there).
//
// Output: each FEC Block's cells in order, the first flagged. A FEC Block
// cut short by a CTI restart is never completed: the next cell out is
// the first of a new FEC Block, and the consumer drops the partial one.
//
// AXI4-S Interface Contract:
//   Input:  TDATA=cell (the PLP's data cells) TVALID TREADY TLAST(Subframe)
//   Output: TDATA=cell TUSER(first cell of a FEC Block) TVALID TREADY TLAST(FEC Block)
//
// Reference: ATSC A/322:2026 Sections 7.1, 9.3

#include "framing/l1_signaling.h"
#include "ofdm/time_deinterleaver.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace atsc3 {
namespace framing {

struct PlpTimeDeinterleaverConfig {
    size_t block_cells = 0;  // cells per FEC Block (Table 6.14)
    bool cti = false;
    size_t cti_rows = 0;  // Table 9.26
    bool hti = false;     // intra-Subframe HTI (neither: no time interleaving)
};

template <typename T>
class PlpTimeDeinterleaver {
public:
    // False for no FEC Block size, a CTI of fewer than 2 rows, or both
    // CTI and HTI.
    bool configure(const PlpTimeDeinterleaverConfig& config) {
        config_ = config;
        started_ = false;
        skip_ = true;
        configured_ = config.block_cells != 0 && !(config.cti && config.hti) &&
                      (!config.cti || config.cti_rows >= 2);
        if (configured_ && config.cti) {
            cti_.configure(config.cti_rows);
        }
        return configured_;
    }

    // Start of the PLP's cells in a Subframe, with that Subframe's
    // L1-Detail fields for the PLP.
    void begin(const L1DetailPlp& l1);

    // False while cells would be discarded (before a start, or a skipped
    // Subframe).
    bool active() const {
        return configured_ && started_ && !skip_;
    }

    // The next n cells of the Subframe (data-cell index order from
    // L1D_plp_start). sink(const T& cell, bool first) gets each cell of
    // the FEC Blocks they complete or continue.
    template <typename Sink>
    void push(const T* cells, size_t n, Sink&& sink);

    size_t resyncs() const {
        return resyncs_;
    }

private:
    bool start(const L1DetailPlp& l1);
    template <typename Sink>
    void emit(const T& c, Sink& sink);
    template <typename Sink>
    void take_ti(const T& c, Sink& sink);

    PlpTimeDeinterleaverConfig config_;
    bool configured_ = false;
    ofdm::CtiDeinterleaver<T> cti_;
    ofdm::HtiDeinterleaver<T> hti_;
    ofdm::HtiConfig hti_config_;
    std::vector<T> ti_in_;
    std::vector<T> ti_out_;
    size_t ti_fill_ = 0;
    size_t ti_block_ = 0;   // TI Block s of the Subframe's interleaving frame
    size_t ti_count_ = 0;   // N_TI
    size_t if_blocks_ = 0;  // FEC Blocks in the interleaving frame
    bool started_ = false;
    bool skip_ = true;          // no FEC Block start known for this Subframe
    uint64_t out_index_ = 0;    // de-interleaver outputs since the start
    uint64_t block_start_ = 0;  // output index of the first FEC Block
    size_t block_pos_ = 0;      // cells of the current FEC Block emitted
    size_t resyncs_ = 0;
};

template <typename T>
bool PlpTimeDeinterleaver<T>::start(const L1DetailPlp& l1) {
    out_index_ = 0;
    block_pos_ = 0;
    if (config_.cti) {
        const int64_t rows = static_cast<int64_t>(config_.cti_rows);
        // 9.3: C = F mod Nrows + Nrows j with (start_row + C) mod Nrows
        // fixed by F mod Nrows.
        const int64_t f = l1.cti_fec_block_start;
        const int64_t c = f - rows * ((l1.cti_start_row + f) % rows);
        if (c < 0) {
            return false;
        }
        cti_.configure(config_.cti_rows);
        cti_.set_commutator(l1.cti_start_row);
        block_start_ = static_cast<uint64_t>(c) + cti_.delay();
    } else {
        block_start_ = l1.fec_block_start;
    }
    started_ = true;
    return true;
}

template <typename T>
void PlpTimeDeinterleaver<T>::begin(const L1DetailPlp& l1) {
    if (!configured_) {
        return;
    }
    if (config_.hti) {
        started_ = false;
        skip_ = true;
        if (l1.hti_num_fec_blocks.empty()) {
            return;
        }
        ti_count_ = l1.hti_num_ti_blocks + size_t{1};
        if_blocks_ = l1.hti_num_fec_blocks[0] + size_t{1};
        ofdm::HtiConfig hc;
        hc.cells_per_fec_block = config_.block_cells;
        hc.fec_blocks_ti_max =
            ofdm::hti_fec_blocks_ti_max(l1.hti_num_fec_blocks_max + size_t{1}, ti_count_);
        hc.cell_interleaver = l1.hti_cell_interleaver != 0;
        if (hc.fec_blocks_ti_max != hti_config_.fec_blocks_ti_max ||
            hc.cell_interleaver != hti_config_.cell_interleaver || !hti_.is_configured()) {
            if (!hti_.configure(hc)) {
                return;
            }
            hti_config_ = hc;
            ti_in_.resize(hc.fec_blocks_ti_max * config_.block_cells);
            ti_out_.resize(hc.fec_blocks_ti_max * config_.block_cells);
        }
        if (ofdm::hti_fec_blocks_in_ti_block(if_blocks_, ti_count_, 0) > hc.fec_blocks_ti_max) {
            return;  // signalling inconsistent with N_FEC_TI_MAX
        }
        ti_block_ = 0;
        ti_fill_ = 0;
        block_pos_ = 0;
        started_ = true;
        skip_ = false;
        return;
    }
    if (config_.cti && started_ && cti_.commutator() != l1.cti_start_row % config_.cti_rows) {
        ++resyncs_;
        started_ = false;
    }
    skip_ = false;
    if (!started_) {
        if (!config_.cti && l1.fec_block_start == 0x7fff) {
            skip_ = true;  // no FEC Block begins in this Subframe (9.3)
            return;
        }
        if (!start(l1)) {
            skip_ = true;
        }
    }
}

template <typename T>
template <typename Sink>
void PlpTimeDeinterleaver<T>::emit(const T& c, Sink& sink) {
    sink(c, block_pos_ == 0);
    if (++block_pos_ == config_.block_cells) {
        block_pos_ = 0;
    }
}

template <typename T>
template <typename Sink>
void PlpTimeDeinterleaver<T>::push(const T* cells, size_t n, Sink&& sink) {
    if (!active()) {
        return;
    }
    for (size_t i = 0; i < n; ++i) {
        if (config_.hti) {
            take_ti(cells[i], sink);
            continue;
        }
        T out = cells[i];
        if (config_.cti) {
            cti_.process(&cells[i], &out, 1);
        }
        if (out_index_ >= block_start_) {
            emit(out, sink);
        } else {
            ++out_index_;
        }
    }
}

template <typename T>
template <typename Sink>
void PlpTimeDeinterleaver<T>::take_ti(const T& c, Sink& sink) {
    if (ti_block_ == ti_count_) {
        return;  // past the interleaving frame
    }
    const size_t blocks = ofdm::hti_fec_blocks_in_ti_block(if_blocks_, ti_count_, ti_block_);
    // A TI Block of more than N_FEC_TI_MAX FEC Blocks does not fit: its
    // cells are counted, not stored, and it ends the frame below.
    if (blocks <= hti_config_.fec_blocks_ti_max) {
        ti_in_[ti_fill_] = c;
    }
    if (++ti_fill_ < blocks * config_.block_cells) {
        return;
    }
    ti_fill_ = 0;
    ++ti_block_;
    if (blocks > hti_config_.fec_blocks_ti_max ||
        !hti_.deinterleave_ti_block(ti_in_.data(), blocks, ti_out_.data())) {
        ti_block_ = ti_count_;  // signalling inconsistent with N_FEC_TI_MAX
        return;
    }
    for (size_t i = 0; i < blocks * config_.block_cells; ++i) {
        emit(ti_out_[i], sink);
    }
}

}  // namespace framing
}  // namespace atsc3
