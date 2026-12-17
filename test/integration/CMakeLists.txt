# SPDX-License-Identifier: MPL-2.0
# SPDX-FileCopyrightText: 2026 Alfred Wanga
#
# test/integration/ - Integration tests Tests that may require IQ captures from
# test/captures/ (git-lfs)

set(INTEGRATION_TEST_SOURCES test_signal_chain.cc test_end_to_end.cc
                             test_iq_replay.cc)

# Check if git-lfs captures are available
if(EXISTS "${CMAKE_SOURCE_DIR}/test/captures/.gitkeep")
  set(IQ_CAPTURES_AVAILABLE TRUE)
else()
  set(IQ_CAPTURES_AVAILABLE FALSE)
  message(
    STATUS "IQ captures not available - some integration tests will be skipped")
endif()

foreach(test_source ${INTEGRATION_TEST_SOURCES})
  get_filename_component(test_name ${test_source} NAME_WE)

  add_executable(${test_name} ${test_source})

  target_link_libraries(${test_name} PRIVATE atsc3_lib atsc3_hal GTest::gtest
                                             GTest::gtest_main)

  target_include_directories(
    ${test_name}
    PRIVATE ${CMAKE_SOURCE_DIR}/lib/sync
            ${CMAKE_SOURCE_DIR}/lib/config
            ${CMAKE_SOURCE_DIR}/lib/framing
            ${CMAKE_SOURCE_DIR}/lib/ofdm
            ${CMAKE_SOURCE_DIR}/lib/channel
            ${CMAKE_SOURCE_DIR}/lib/fec
            ${CMAKE_SOURCE_DIR}/lib/metrics
            ${CMAKE_SOURCE_DIR}/lib
            ${CMAKE_SOURCE_DIR}/hal/include)

  target_compile_definitions(${test_name}
                             PRIVATE SOURCE_DIR="${CMAKE_SOURCE_DIR}")

  # Register with CTest
  gtest_discover_tests(${test_name} PROPERTIES LABELS "integration")
endforeach()

# Offline end-to-end test: GNU Radio blocks on every capture in
# test/captures, through the build tree's Python module. Skips (77) when
# no capture has been fetched.
if(TARGET atsc3_python)
  add_test(NAME e2e_offline_test
           COMMAND ${Python3_EXECUTABLE}
                   ${CMAKE_CURRENT_SOURCE_DIR}/e2e_offline_test.py)
  set_tests_properties(
    e2e_offline_test
    PROPERTIES LABELS "integration"
               ENVIRONMENT "PYTHONPATH=${CMAKE_BINARY_DIR}/python"
               SKIP_RETURN_CODE 77
               TIMEOUT 1800)
endif()

# The receiver flowgraph must stay loadable: grcc validates every block,
# parameter and connection against GNU Radio's and this module's block
# definitions and generates the Python.
find_program(GRCC_EXECUTABLE grcc)
if(GRCC_EXECUTABLE AND TARGET gnuradio-atsc3)
  add_test(NAME atsc3_rx_grc_compiles
           COMMAND ${GRCC_EXECUTABLE} -o ${CMAKE_CURRENT_BINARY_DIR}/grcc
                   ${CMAKE_SOURCE_DIR}/apps/atsc3_rx.grc)
  set_tests_properties(
    atsc3_rx_grc_compiles
    PROPERTIES LABELS "integration" ENVIRONMENT
               "GRC_BLOCKS_PATH=${CMAKE_SOURCE_DIR}/blocks/grc")
endif()
