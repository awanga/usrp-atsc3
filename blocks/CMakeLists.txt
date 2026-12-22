# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
# blocks/ - GNU Radio OOT blocks
# Thin wrappers that delegate immediately to lib/. No DSP logic here.

if(NOT Gnuradio_FOUND)
    message(STATUS "Skipping blocks/ - GNU Radio not found")
    return()
endif()

set(BLOCKS_SOURCES
    atsc3_bootstrap_detect_impl.cc
    atsc3_ofdm_demod_impl.cc
    atsc3_channel_eq_impl.cc
    atsc3_constellation_demapper_impl.cc
    atsc3_cell_deinterleaver_impl.cc
    atsc3_freq_deinterleaver_impl.cc
    atsc3_time_deinterleaver_impl.cc
    atsc3_fec_decode_impl.cc
    atsc3_frame_receiver_impl.cc
    atsc3_alp_demux_impl.cc
    atsc3_route_parser_impl.cc
    atsc3_service_selector_impl.cc
    atsc3_l1_monitor_impl.cc
    atsc3_service_guide_impl.cc
    atsc3_lock_supervisor_impl.cc
)

set(BLOCKS_GRC
    grc/atsc3_bootstrap_detect.block.yml
    grc/atsc3_ofdm_demod.block.yml
    grc/atsc3_channel_eq.block.yml
    grc/atsc3_constellation_demapper.block.yml
    grc/atsc3_cell_deinterleaver.block.yml
    grc/atsc3_freq_deinterleaver.block.yml
    grc/atsc3_time_deinterleaver.block.yml
    grc/atsc3_fec_decode.block.yml
    grc/atsc3_frame_receiver.block.yml
    grc/atsc3_alp_demux.block.yml
    grc/atsc3_route_parser.block.yml
    grc/atsc3_service_selector.block.yml
    grc/atsc3_l1_monitor.block.yml
    grc/atsc3_service_guide.block.yml
    grc/atsc3_lock_supervisor.block.yml
)

set(BLOCKS_HEADERS
    atsc3_bootstrap_detect.h
    atsc3_ofdm_demod.h
    atsc3_channel_eq.h
    atsc3_constellation_demapper.h
    atsc3_cell_deinterleaver.h
    atsc3_freq_deinterleaver.h
    atsc3_time_deinterleaver.h
    atsc3_fec_decode.h
    atsc3_frame_receiver.h
    atsc3_alp_demux.h
    atsc3_route_parser.h
    atsc3_service_selector.h
    atsc3_l1_monitor.h
    atsc3_service_guide.h
    atsc3_lock_supervisor.h
)

# av_player needs FFmpeg and GStreamer (av/CMakeLists.txt); without them it
# is left out rather than built against missing symbols.
if(ATSC3_AV_PLAYER)
    list(APPEND BLOCKS_SOURCES atsc3_av_player_impl.cc)
    list(APPEND BLOCKS_HEADERS atsc3_av_player.h)
    list(APPEND BLOCKS_GRC grc/atsc3_av_player.block.yml)
else()
    message(STATUS "av_player block not built: needs FFmpeg and GStreamer")
endif()

if(BLOCKS_SOURCES)
    add_library(gnuradio-atsc3 SHARED ${BLOCKS_SOURCES})

    target_include_directories(gnuradio-atsc3
        PUBLIC
            $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
            $<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/lib>
            $<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/av>
            $<INSTALL_INTERFACE:include>
    )

    target_link_libraries(gnuradio-atsc3
        PRIVATE
            atsc3_lib
            atsc3_hal
            gnuradio::gnuradio-runtime
            gnuradio::gnuradio-blocks
    )

    if(ATSC3_AV_PLAYER)
        target_link_libraries(gnuradio-atsc3 PRIVATE atsc3_av)
    endif()

    set_target_properties(gnuradio-atsc3 PROPERTIES
        CXX_STANDARD 17
        CXX_STANDARD_REQUIRED ON
    )

    install(TARGETS gnuradio-atsc3
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )

    # Install public headers
    install(FILES ${BLOCKS_HEADERS}
        DESTINATION include/gnuradio/atsc3
    )

    # Install GRC block definitions
    install(FILES ${BLOCKS_GRC}
        DESTINATION share/gnuradio/grc/blocks
    )
endif()
