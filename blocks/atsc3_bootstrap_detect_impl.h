// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// atsc3_bootstrap_detect_impl.h — Implementation header

#ifndef INCLUDED_ATSC3_BOOTSTRAP_DETECT_IMPL_H
#define INCLUDED_ATSC3_BOOTSTRAP_DETECT_IMPL_H

#include "atsc3_bootstrap_detect.h"

#include <cstdint>
#include <mutex>
#include <pmt/pmt.h>
#include <sync/bootstrap_detector.h>
#include <sync/line_excisor.h>
#include <vector>

namespace gr {
namespace atsc3 {

// Input -> LineExcisor -> BootstrapDetector. The input is passed through
// unchanged but kLatency samples late, so a detection (reported up to
// LineExcisor::kDelay plus a few hundred samples after the end of symbol
// 0) can still be tagged on the output item where symbol 0 starts:
//   "bootstrap_start" (value: detection metric) and "cfo_hz" (value: the
//   fractional CFO estimate). Upstream tags move with their samples.
class bootstrap_detect_impl : public bootstrap_detect {
public:
    static constexpr size_t kLatency =
        ::atsc3::sync::LineExcisor::kDelay + 2 * ::atsc3::sync::kBootstrapSymbolLength;

private:
    std::mutex mutex_;  // work vs. reset()/set_threshold() from other threads
    ::atsc3::sync::LineExcisor excisor_;
    ::atsc3::sync::BootstrapDetector detector_;
    std::vector<gr_complex> delay_;  // kLatency samples, circular
    size_t delay_pos_ = 0;
    uint64_t items_in_ = 0;         // input items processed
    uint64_t reset_base_ = 0;       // items_in_ at the last reset
    uint64_t late_detections_ = 0;  // detections too late to tag
    float threshold_;
    bool locked_;
    bool prev_locked_;
    float cfo_hz_;
    float metric_;

    // Message ports
    pmt::pmt_t port_reset_in_;
    pmt::pmt_t port_lock_status_out_;

    // Handle incoming reset message
    void handle_reset_msg(pmt::pmt_t msg);

    // Emit lock status change
    void emit_lock_status();

public:
    bootstrap_detect_impl(float threshold);
    ~bootstrap_detect_impl() override;

    // Block interface
    void forecast(int noutput_items, gr_vector_int& ninput_items_required) override;

    int general_work(int noutput_items, gr_vector_int& ninput_items,
                     gr_vector_const_void_star& input_items,
                     gr_vector_void_star& output_items) override;

    // Public API
    float get_cfo_hz() const override {
        return cfo_hz_;
    }
    bool is_locked() const override {
        return locked_;
    }
    void set_threshold(float threshold) override;
    void reset() override;
};

}  // namespace atsc3
}  // namespace gr

#endif /* INCLUDED_ATSC3_BOOTSTRAP_DETECT_IMPL_H */
