// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// atsc3_frame_receiver_impl.h — Implementation header

#ifndef INCLUDED_ATSC3_FRAME_RECEIVER_IMPL_H
#define INCLUDED_ATSC3_FRAME_RECEIVER_IMPL_H

#include "atsc3_frame_receiver.h"

#include <atomic>
#include <cstdint>
#include <deque>
#include <framing/baseband_packet.h>
#include <framing/stream_receiver.h>
#include <pmt/pmt.h>

namespace gr {
namespace atsc3 {

// Input -> StreamReceiver -> BbpDepacketizer -> output queue. Input is
// taken only while the queue holds under kMaxQueued bytes, so a slow
// consumer stalls the input instead of growing the queue.
class frame_receiver_impl : public frame_receiver {
public:
    static constexpr size_t kMaxQueued = size_t{1} << 22;

    frame_receiver_impl(double sample_rate, int plp_id, double max_frame_seconds);
    ~frame_receiver_impl() override;

    void forecast(int noutput_items, gr_vector_int& ninput_items_required) override;
    int general_work(int noutput_items, gr_vector_int& ninput_items,
                     gr_vector_const_void_star& input_items,
                     gr_vector_void_star& output_items) override;

    uint64_t frames() const override {
        return frames_;
    }
    uint64_t frames_ok() const override {
        return frames_ok_;
    }
    uint64_t fec_blocks() const override {
        return fec_blocks_;
    }
    uint64_t fec_blocks_ok() const override {
        return fec_blocks_ok_;
    }

private:
    void on_bbp(const uint8_t* bbp, size_t len, bool ok);
    void on_frame(const ::atsc3::framing::FrameEvent& e);

    uint8_t plp_id_;
    ::atsc3::framing::StreamReceiver rx_;
    ::atsc3::framing::BbpDepacketizer depacketizer_;
    std::deque<uint8_t> queue_;
    std::deque<uint64_t> resync_at_;  // output offsets of "alp_resync" tags
    uint64_t queued_total_ = 0;       // bytes ever queued
    size_t frame_blocks_ = 0;
    size_t frame_blocks_ok_ = 0;
    std::atomic<uint64_t> frames_{0};
    std::atomic<uint64_t> frames_ok_{0};
    std::atomic<uint64_t> fec_blocks_{0};
    std::atomic<uint64_t> fec_blocks_ok_{0};
    pmt::pmt_t port_frame_;
};

}  // namespace atsc3
}  // namespace gr

#endif /* INCLUDED_ATSC3_FRAME_RECEIVER_IMPL_H */
