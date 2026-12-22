# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
# python/bindings/ - pybind11 module for OpenATSC3

set(BINDING_SOURCES
    python_bindings.cc
    bootstrap_detect_python.cc
    frame_receiver_python.cc
    ofdm_demod_python.cc
    channel_eq_python.cc
    constellation_demapper_python.cc
    cell_deinterleaver_python.cc
    freq_deinterleaver_python.cc
    time_deinterleaver_python.cc
    fec_decode_python.cc
    alp_demux_python.cc
    route_parser_python.cc
    service_selector_python.cc
    l1_monitor_python.cc
    service_guide_python.cc
)

if(ATSC3_AV_PLAYER)
    list(APPEND BINDING_SOURCES av_player_python.cc)
endif()

pybind11_add_module(atsc3_python ${BINDING_SOURCES})

if(ATSC3_AV_PLAYER)
    target_compile_definitions(atsc3_python PRIVATE ATSC3_AV_PLAYER=1)
endif()

target_include_directories(atsc3_python
    PRIVATE
        ${CMAKE_SOURCE_DIR}/blocks
        ${CMAKE_SOURCE_DIR}/lib
        ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(atsc3_python
    PRIVATE
        gnuradio-atsc3
        gnuradio::gnuradio-runtime
        gnuradio::gnuradio-blocks
)

set_target_properties(atsc3_python PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
    OUTPUT_NAME "atsc3_python"
    # Build-tree package: with build/python on PYTHONPATH,
    # `from gnuradio import atsc3` finds it (gnuradio uses extend_path).
    LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/python/gnuradio/atsc3
)
configure_file(${CMAKE_CURRENT_SOURCE_DIR}/../__init__.py
    ${CMAKE_BINARY_DIR}/python/gnuradio/atsc3/__init__.py COPYONLY)

# Install the compiled module to the gnuradio.atsc3 package directory
install(TARGETS atsc3_python
    LIBRARY DESTINATION ${PYTHON_INSTALL_DIR}/gnuradio/atsc3
)
