// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// atsc3_frame_receiver.h — GNU Radio ATSC 3.0 Frame Receiver Block
//
// AXI4-S: TDATA=cf32 TVALID TREADY -> TDATA=uint8 TVALID TREADY TUSER(resync)
// Input: IQ samples at the capture rate (>= 6.144 MS/s), continuous.
// Output: the ALP byte stream of PLP plp_id: the payloads of its Baseband
//         Packets that passed BCH, in order (A/322 5.2), for
//         atsc3.alp_demux. An "alp_resync" tag (value: true) marks the
//         first byte after a lost or failed Baseband Packet; a partial ALP
//         packet held downstream is to be discarded there.
// Message port "frame": one dict per Frame: bootstrap_sample (input index
//         of bootstrap symbol 0), cfo_hz, ok, error, truncated, fec_blocks
//         and fec_blocks_ok (plp_id's FEC Blocks decoded in that Frame).
// All signal processing is framing::StreamReceiver (lib/). A Frame is
// output when the next bootstrap arrives, so the last Frame of a finite
// input is not output.

#ifndef INCLUDED_ATSC3_FRAME_RECEIVER_H
#define INCLUDED_ATSC3_FRAME_RECEIVER_H

#include <cstdint>
#include <gnuradio/block.h>

namespace gr {
namespace atsc3 {

class frame_receiver : virtual public gr::block {
public:
    typedef std::shared_ptr<frame_receiver> sptr;

    /*!
     * \brief Create an ATSC 3.0 frame receiver
     * \param sample_rate Input sample rate in S/s (integer, >= 6.144e6)
     * \param plp_id L1D_plp_id of the PLP to output (0-63)
     * \param max_frame_seconds Longest Frame held (A/322 allows 5 s; the
     *        buffer is allocated up front: 8 bytes x rate x this)
     */
    static sptr make(double sample_rate, int plp_id, double max_frame_seconds = 1.0);

    virtual uint64_t frames() const = 0;
    virtual uint64_t frames_ok() const = 0;
    virtual uint64_t fec_blocks() const = 0;     // of plp_id
    virtual uint64_t fec_blocks_ok() const = 0;  // BCH-ok
};

}  // namespace atsc3
}  // namespace gr

#endif /* INCLUDED_ATSC3_FRAME_RECEIVER_H */
