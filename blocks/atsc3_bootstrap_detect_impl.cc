// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// atsc3_bootstrap_detect_impl.cc — Bootstrap Detector implementation

#include "atsc3_bootstrap_detect_impl.h"

#include <algorithm>
#include <gnuradio/io_signature.h>

namespace gr {
namespace atsc3 {

namespace {
::atsc3::sync::BootstrapConfig make_detector_config(float threshold) {
    ::atsc3::sync::BootstrapConfig config;
    config.threshold = static_cast<double>(threshold);
    return config;
}
}  // namespace

bootstrap_detect::sptr bootstrap_detect::make(float threshold) {
    return gnuradio::make_block_sptr<bootstrap_detect_impl>(threshold);
}

bootstrap_detect_impl::bootstrap_detect_impl(float threshold)
    : gr::block("atsc3_bootstrap_detect", gr::io_signature::make(1, 1, sizeof(gr_complex)),
                gr::io_signature::make(1, 1, sizeof(gr_complex))),
      detector_(make_detector_config(threshold)),
      delay_(kLatency),
      threshold_(threshold),
      locked_(false),
      prev_locked_(false),
      cfo_hz_(0.0f),
      metric_(0.0f) {
    // Upstream tags are re-added kLatency items later in general_work().
    set_tag_propagation_policy(TPP_DONT);

    port_reset_in_ = pmt::intern("reset");
    port_lock_status_out_ = pmt::intern("lock_status");
    message_port_register_in(port_reset_in_);
    message_port_register_out(port_lock_status_out_);

    set_msg_handler(port_reset_in_, [this](pmt::pmt_t msg) { this->handle_reset_msg(msg); });
}

bootstrap_detect_impl::~bootstrap_detect_impl() = default;

void bootstrap_detect_impl::forecast(int noutput_items, gr_vector_int& ninput_items_required) {
    ninput_items_required[0] = noutput_items;
}

int bootstrap_detect_impl::general_work(int noutput_items, gr_vector_int& ninput_items,
                                        gr_vector_const_void_star& input_items,
                                        gr_vector_void_star& output_items) {
    const gr_complex* in = static_cast<const gr_complex*>(input_items[0]);
    gr_complex* out = static_cast<gr_complex*>(output_items[0]);
    const int n = std::min(ninput_items[0], noutput_items);
    const uint64_t read0 = nitems_read(0);
    const uint64_t written0 = nitems_written(0);

    std::vector<gr::tag_t> tags;
    get_tags_in_range(tags, 0, read0, read0 + static_cast<uint64_t>(n));
    for (gr::tag_t& t : tags) {
        t.offset += kLatency;
        add_item_tag(0, t);
    }

    std::lock_guard<std::mutex> lock(mutex_);
    for (int i = 0; i < n; i++) {
        out[i] = delay_[delay_pos_];
        delay_[delay_pos_] = in[i];
        delay_pos_ = (delay_pos_ + 1) % kLatency;
        items_in_++;

        ::atsc3::sync::BootstrapDetection det = detector_.process(excisor_.process(in[i]));
        if (!det.detected) {
            continue;
        }
        locked_ = true;
        cfo_hz_ = static_cast<float>(det.cfo_hz);
        metric_ = static_cast<float>(det.metric);

        // Detector index -> input item -> output item.
        const uint64_t start =
            reset_base_ + det.sample_index - ::atsc3::sync::LineExcisor::kDelay + kLatency;
        if (det.sample_index < ::atsc3::sync::LineExcisor::kDelay || start < written0) {
            late_detections_++;
            d_logger->error("bootstrap at input item {} detected too late to tag ({} so far)",
                            start - kLatency, late_detections_);
            continue;
        }
        add_item_tag(0, start, pmt::intern("bootstrap_start"), pmt::from_double(det.metric));
        add_item_tag(0, start, pmt::intern("cfo_hz"), pmt::from_double(det.cfo_hz));
    }

    if (locked_ != prev_locked_) {
        emit_lock_status();
        prev_locked_ = locked_;
    }

    consume_each(n);
    return n;
}

void bootstrap_detect_impl::set_threshold(float threshold) {
    std::lock_guard<std::mutex> lock(mutex_);
    threshold_ = threshold;
    detector_.set_config(make_detector_config(threshold));
}

// The delay line keeps running: the output stays the input, kLatency late.
void bootstrap_detect_impl::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    excisor_.reset();
    detector_.reset();
    reset_base_ = items_in_;
    locked_ = false;
    prev_locked_ = false;
    cfo_hz_ = 0.0f;
    metric_ = 0.0f;
}

void bootstrap_detect_impl::handle_reset_msg(pmt::pmt_t /*msg*/) {
    reset();
}

void bootstrap_detect_impl::emit_lock_status() {
    pmt::pmt_t msg = pmt::make_dict();
    msg = pmt::dict_add(msg, pmt::intern("locked"), pmt::from_bool(locked_));
    msg = pmt::dict_add(msg, pmt::intern("cfo_hz"), pmt::from_float(cfo_hz_));
    msg = pmt::dict_add(msg, pmt::intern("metric"), pmt::from_float(metric_));
    message_port_pub(port_lock_status_out_, msg);
}

}  // namespace atsc3
}  // namespace gr
