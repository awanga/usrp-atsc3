// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// atsc3_bootstrap_detect.h — GNU Radio ATSC 3.0 Bootstrap Detector Block
//
// AXI4-S: TDATA=cf32 TVALID TREADY
// Input: IQ samples at 6.144 MS/s
// Output: the input, unchanged, 8192 samples late, with a "bootstrap_start"
//         tag (value: detection metric) and a "cfo_hz" tag (value:
//         fractional CFO estimate in Hz) on the item where bootstrap
//         symbol 0 starts. Narrowband lines are removed (LineExcisor)
//         before detection only. Upstream tags stay on their samples.

#ifndef INCLUDED_ATSC3_BOOTSTRAP_DETECT_H
#define INCLUDED_ATSC3_BOOTSTRAP_DETECT_H

#include <gnuradio/block.h>

namespace gr {
namespace atsc3 {

class bootstrap_detect : virtual public gr::block {
public:
    typedef std::shared_ptr<bootstrap_detect> sptr;

    /*!
     * \brief Create ATSC 3.0 bootstrap detector block
     * \param threshold Threshold on the detection metric M (0-1), which
     *        scales as (SNR / (1 + SNR))^4; 0.02 needs about -2 dB SNR
     *        (default 0.02, as BootstrapConfig)
     * \return Shared pointer to new instance
     */
    static sptr make(float threshold = 0.02f);

    /*!
     * \brief Get current coarse CFO estimate in Hz
     */
    virtual float get_cfo_hz() const = 0;

    /*!
     * \brief Check if bootstrap is currently locked
     */
    virtual bool is_locked() const = 0;

    /*!
     * \brief Set detection threshold
     */
    virtual void set_threshold(float threshold) = 0;

    /*!
     * \brief Reset detector state
     *
     * Clears internal buffers and returns to searching mode.
     * Called automatically via "reset" message port.
     */
    virtual void reset() = 0;
};

}  // namespace atsc3
}  // namespace gr

#endif /* INCLUDED_ATSC3_BOOTSTRAP_DETECT_H */
