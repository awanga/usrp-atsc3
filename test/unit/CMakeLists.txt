# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
# test/unit/ - Unit tests
# One .cc file per lib/ or hal/ class, using GoogleTest

#------------------------------------------------------------------------------
# lib/ tests (DSP library)
#------------------------------------------------------------------------------
set(LIB_TEST_SOURCES
    test_types.cc
    test_atsc3_config.cc
    test_simd.cc
    test_cordic.cc
    test_resampler.cc
    test_preamble.cc
    test_preamble_demod.cc
    test_symbol_layout.cc
    test_subframe_demod.cc
    test_plp_decoder.cc
    test_plp_time_deinterleaver.cc
    test_bootstrap_signal.cc
    test_bootstrap_detector.cc
    test_bootstrap_decoder.cc
    test_line_excisor.cc
    test_cp_removal.cc
    test_fft_engine.cc
    test_freq_correction.cc
    test_timing_recovery.cc
    test_frame_sync.cc
    test_pilot_extractor.cc
    test_channel_estimator.cc
    test_wiener_interpolator.cc
    test_equalizer.cc
    test_constellation_demapper.cc
    test_cell_deinterleaver.cc
    test_time_deinterleaver.cc
    test_freq_deinterleaver.cc
    test_ldpc_decoder.cc
    test_ldpc_matrix.cc
    test_bch_decoder.cc
    test_bit_deinterleaver.cc
    test_l1_fec.cc
    test_l1_signaling.cc
    test_config_bus.cc
    test_baseband_packet.cc
    test_alp_demux.cc
    test_route_parser.cc
    test_metrics.cc
)

foreach(test_source ${LIB_TEST_SOURCES})
    get_filename_component(test_name ${test_source} NAME_WE)

    add_executable(${test_name} ${test_source})

    target_link_libraries(${test_name}
        PRIVATE
            atsc3_lib
            GTest::gtest
            GTest::gtest_main
    )

    # Register with CTest
    gtest_discover_tests(${test_name}
        PROPERTIES
            LABELS "unit"
    )
endforeach()

#------------------------------------------------------------------------------
# hal/ tests (Hardware Abstraction Layer)
#------------------------------------------------------------------------------
set(HAL_TEST_SOURCES
    test_null_source.cc
    test_file_source.cc
    test_agc.cc
)

foreach(test_source ${HAL_TEST_SOURCES})
    get_filename_component(test_name ${test_source} NAME_WE)

    add_executable(${test_name} ${test_source})

    target_link_libraries(${test_name}
        PRIVATE
            atsc3_hal
            GTest::gtest
            GTest::gtest_main
    )

    # Register with CTest
    gtest_discover_tests(${test_name}
        PROPERTIES
            LABELS "unit"
    )
endforeach()

#------------------------------------------------------------------------------
# av/ tests (Audio/Video processing)
# Ring buffer tests always build; decoder tests require atsc3_av library
#------------------------------------------------------------------------------

# Ring buffer test (header-only, no FFmpeg dependency)
add_executable(test_av_ring_buffer test_av_decoders.cc)
target_include_directories(test_av_ring_buffer PRIVATE
    ${CMAKE_SOURCE_DIR}/av
)
target_link_libraries(test_av_ring_buffer
    PRIVATE
        GTest::gtest
        GTest::gtest_main
)
gtest_discover_tests(test_av_ring_buffer
    PROPERTIES
        LABELS "unit"
)

#------------------------------------------------------------------------------
# Performance benchmarks (separate from unit tests)
#------------------------------------------------------------------------------

add_executable(bench_interleaver bench_interleaver.cc)
target_link_libraries(bench_interleaver
    PRIVATE
        atsc3_lib
        GTest::gtest
        GTest::gtest_main
)
# Label as "benchmark" so it's not run with regular unit tests
gtest_discover_tests(bench_interleaver
    PROPERTIES
        LABELS "benchmark"
)

if(ATSC3_FFTW_ACTIVE)
    add_executable(bench_fftw bench_fftw.cc)
    target_include_directories(bench_fftw PRIVATE ${FFTW3_INCLUDE_DIRS})
    target_link_libraries(bench_fftw
        PRIVATE
            atsc3_lib
            ${FFTW3_LIBRARIES}
            GTest::gtest
            GTest::gtest_main
    )
    gtest_discover_tests(bench_fftw
        PROPERTIES
            LABELS "benchmark"
    )
endif()

add_executable(bench_signal_chain bench_signal_chain.cc)
target_link_libraries(bench_signal_chain
    PRIVATE
        atsc3_lib
        GTest::gtest
        GTest::gtest_main
)
gtest_discover_tests(bench_signal_chain
    PROPERTIES
        LABELS "benchmark"
)

#------------------------------------------------------------------------------
# blocks/ tests (GNU Radio flowgraphs; float build with GNU Radio only)
#------------------------------------------------------------------------------
if(TARGET gnuradio-atsc3)
    add_executable(test_bootstrap_detect_block test_bootstrap_detect_block.cc)
    target_include_directories(test_bootstrap_detect_block
        PRIVATE ${CMAKE_SOURCE_DIR}/blocks ${CMAKE_SOURCE_DIR}/lib)
    target_link_libraries(test_bootstrap_detect_block
        PRIVATE
            gnuradio-atsc3
            atsc3_lib
            gnuradio::gnuradio-runtime
            gnuradio::gnuradio-blocks
            GTest::gtest
            GTest::gtest_main
    )
    gtest_discover_tests(test_bootstrap_detect_block
        PROPERTIES
            LABELS "unit"
    )

    add_executable(test_fec_decode_block test_fec_decode_block.cc)
    target_include_directories(test_fec_decode_block
        PRIVATE ${CMAKE_SOURCE_DIR}/blocks ${CMAKE_SOURCE_DIR}/lib)
    target_link_libraries(test_fec_decode_block
        PRIVATE
            gnuradio-atsc3
            atsc3_lib
            gnuradio::gnuradio-runtime
            gnuradio::gnuradio-blocks
            GTest::gtest
            GTest::gtest_main
    )
    gtest_discover_tests(test_fec_decode_block
        PROPERTIES
            LABELS "unit"
    )
endif()
