// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// atsc3_frame_receiver_impl.cc — Frame Receiver implementation

#include "atsc3_frame_receiver_impl.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <gnuradio/io_signature.h>
#include <stdexcept>
#include <type_traits>
#include <vector>

namespace gr {
namespace atsc3 {

static_assert(std::is_same<::atsc3::sample_t, gr_complex>::value,
              "the GNU Radio blocks are built against the float library");

namespace {
::atsc3::framing::StreamReceiverConfig make_config(double sample_rate, double max_frame_seconds) {
    if (sample_rate <= 0 || sample_rate != std::floor(sample_rate)) {
        throw std::invalid_argument("frame_receiver: sample_rate must be a whole number of S/s");
    }
    ::atsc3::framing::StreamReceiverConfig c;
    c.input_rate_hz = static_cast<uint64_t>(sample_rate);
    c.max_frame_seconds = max_frame_seconds;
    return c;
}

uint8_t checked_plp(int plp_id) {
    if (plp_id < 0 || plp_id > 63) {
        throw std::invalid_argument("frame_receiver: plp_id outside 0-63");
    }
    return static_cast<uint8_t>(plp_id);
}
}  // namespace

frame_receiver::sptr frame_receiver::make(double sample_rate, int plp_id,
                                          double max_frame_seconds) {
    return gnuradio::make_block_sptr<frame_receiver_impl>(sample_rate, plp_id, max_frame_seconds);
}

frame_receiver_impl::frame_receiver_impl(double sample_rate, int plp_id, double max_frame_seconds)
    : gr::block("atsc3_frame_receiver", gr::io_signature::make(1, 1, sizeof(gr_complex)),
                gr::io_signature::make(1, 1, sizeof(uint8_t))),
      plp_id_(checked_plp(plp_id)),
      rx_(
          make_config(sample_rate, max_frame_seconds),
          [this](uint8_t id, const uint8_t* bbp, size_t len,
                 const ::atsc3::framing::FecBlockResult& r) {
              if (id == plp_id_) {
                  on_bbp(bbp, len, r.bch_ok);
              }
          },
          [this](const ::atsc3::framing::FrameEvent& e) { on_frame(e); }),
      port_frame_(pmt::intern("frame")) {
    rx_.select_plp(plp_id_);
    set_tag_propagation_policy(TPP_DONT);
    message_port_register_out(port_frame_);
}

frame_receiver_impl::~frame_receiver_impl() = default;

void frame_receiver_impl::on_bbp(const uint8_t* bbp, size_t len, bool ok) {
    ++frame_blocks_;
    frame_blocks_ok_ += ok;
    ++fec_blocks_;
    fec_blocks_ok_ += ok;
    ::atsc3::framing::BbpPayload p;
    if (!depacketizer_.push(bbp, len, ok, &p) || p.length == 0) {
        return;
    }
    if (p.resync) {
        resync_at_.push_back(queued_total_);
    }
    queue_.insert(queue_.end(), bbp + p.offset, bbp + p.offset + p.length);
    queued_total_ += p.length;
}

void frame_receiver_impl::on_frame(const ::atsc3::framing::FrameEvent& e) {
    const ::atsc3::framing::FrameResult& r = *e.result;
    ++frames_;
    frames_ok_ += r.ok;
    pmt::pmt_t d = pmt::make_dict();
    d = pmt::dict_add(d, pmt::intern("bootstrap_sample"), pmt::from_uint64(e.bootstrap_sample));
    d = pmt::dict_add(d, pmt::intern("cfo_hz"), pmt::from_double(e.cfo_hz));
    d = pmt::dict_add(d, pmt::intern("ok"), pmt::from_bool(r.ok));
    d = pmt::dict_add(d, pmt::intern("error"), pmt::intern(r.error ? r.error : ""));
    d = pmt::dict_add(d, pmt::intern("truncated"), pmt::from_bool(e.truncated));
    d = pmt::dict_add(d, pmt::intern("fec_blocks"), pmt::from_uint64(frame_blocks_));
    d = pmt::dict_add(d, pmt::intern("fec_blocks_ok"), pmt::from_uint64(frame_blocks_ok_));
    std::vector<pmt::pmt_t> plps;
    if (r.l1.detail_ok) {
        const auto& subframes = r.l1.detail.subframes;
        for (size_t sf = 0; sf < subframes.size(); ++sf) {
            for (const auto& p : subframes[sf].plps) {
                pmt::pmt_t q = pmt::make_dict();
                q = pmt::dict_add(q, pmt::intern("id"), pmt::from_long(p.id));
                q = pmt::dict_add(q, pmt::intern("subframe"), pmt::from_long(long(sf)));
                q = pmt::dict_add(q, pmt::intern("layer"), pmt::from_long(p.layer));
                q = pmt::dict_add(q, pmt::intern("mod"), pmt::from_long(p.mod));
                q = pmt::dict_add(q, pmt::intern("cod"), pmt::from_long(p.cod));
                q = pmt::dict_add(q, pmt::intern("fec_type"), pmt::from_long(p.fec_type));
                q = pmt::dict_add(q, pmt::intern("ti_mode"), pmt::from_long(p.ti_mode));
                plps.push_back(q);
            }
        }
    }
    pmt::pmt_t list = pmt::make_vector(plps.size(), pmt::PMT_NIL);
    for (size_t i = 0; i < plps.size(); ++i) {
        pmt::vector_set(list, i, plps[i]);
    }
    d = pmt::dict_add(d, pmt::intern("plps"), list);
    message_port_pub(port_frame_, d);
    frame_blocks_ = 0;
    frame_blocks_ok_ = 0;
}

void frame_receiver_impl::forecast(int noutput_items, gr_vector_int& ninput_items_required) {
    (void)noutput_items;
    // Queued bytes go out without input; otherwise any input is progress.
    ninput_items_required[0] = queue_.empty() ? 1 : 0;
}

int frame_receiver_impl::general_work(int noutput_items, gr_vector_int& ninput_items,
                                      gr_vector_const_void_star& input_items,
                                      gr_vector_void_star& output_items) {
    int consumed = 0;
    if (queue_.size() < kMaxQueued) {
        consumed = ninput_items[0];
        rx_.process(static_cast<const gr_complex*>(input_items[0]), static_cast<size_t>(consumed));
    }
    consume(0, consumed);

    auto* out = static_cast<uint8_t*>(output_items[0]);
    const size_t n = std::min(queue_.size(), static_cast<size_t>(noutput_items));
    std::copy_n(queue_.begin(), n, out);
    queue_.erase(queue_.begin(), queue_.begin() + static_cast<std::ptrdiff_t>(n));
    const uint64_t first = nitems_written(0);
    while (!resync_at_.empty() && resync_at_.front() < first + n) {
        add_item_tag(0, resync_at_.front(), pmt::intern("alp_resync"), pmt::PMT_T);
        resync_at_.pop_front();
    }
    return static_cast<int>(n);
}

}  // namespace atsc3
}  // namespace gr
