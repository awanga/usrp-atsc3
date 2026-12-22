# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
# OpenATSC3 Python bindings
#
# ATSC 3.0 physical-layer receiver blocks for GNU Radio

"""
OpenATSC3: GNU Radio OOT module for ATSC 3.0 physical-layer receiver

This module provides the following blocks:
- bootstrap_detect: ATSC 3.0 bootstrap detector
- ofdm_demod: OFDM demodulator
- channel_eq: Channel equalizer
- constellation_demapper: QAM to soft LLR conversion
- cell_deinterleaver: Cell de-interleaving
- freq_deinterleaver: Frequency de-interleaving
- time_deinterleaver: Time de-interleaving
- fec_decode: LDPC/BCH FEC decoder
- frame_receiver: capture-rate IQ to one PLP's ALP byte stream
- alp_demux: ALP demultiplexer
- route_parser: ROUTE/DASH signaling parser
- service_selector: Service selection and ES extraction
- av_player: Live A/V playback via GStreamer
- l1_monitor: L1 signaling display
- service_guide: Service catalog display
"""

from gnuradio.atsc3.atsc3_python import (
    bootstrap_detect,
    ofdm_demod,
    channel_eq,
    constellation_demapper,
    cell_deinterleaver,
    freq_deinterleaver,
    time_deinterleaver,
    fec_decode,
    frame_receiver,
    alp_demux,
    route_parser,
    service_selector,
    l1_monitor,
    service_guide,
)

__all__ = [
    "bootstrap_detect",
    "ofdm_demod",
    "channel_eq",
    "constellation_demapper",
    "cell_deinterleaver",
    "freq_deinterleaver",
    "time_deinterleaver",
    "fec_decode",
    "frame_receiver",
    "alp_demux",
    "route_parser",
    "service_selector",
    "l1_monitor",
    "service_guide",
]

# av_player is built only with FFmpeg and GStreamer (av/CMakeLists.txt).
try:
    from gnuradio.atsc3.atsc3_python import av_player, PlayerState
except ImportError:
    pass
else:
    __all__ += ["av_player", "PlayerState"]
