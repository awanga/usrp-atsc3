// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// test_fec_decode_block.cc — GNU Radio flowgraph test for the fec_decode
// block
//
// Codewords of the A/322 LDPC encoder (random information bits), as clean
// LLRs, run through vector_source -> fec_decode -> vector_sink. The block
// emits each codeword's information bits packed eight to a byte, first bit
// in the MSB; the expected bytes are packed here from the bits sent.

#include "atsc3_fec_decode.h"

#include <fec/ldpc_matrix.h>
#include <gnuradio/blocks/vector_sink.h>
#include <gnuradio/blocks/vector_source.h>
#include <gnuradio/top_block.h>
#include <gtest/gtest.h>
#include <random>
#include <vector>

namespace {

TEST(FecDecodeBlockTest, EmitsInformationBitsPackedMsbFirst) {
    constexpr int kRateIndex = 5;  // 7/15
    constexpr size_t kN = 16200;
    constexpr size_t kK = kN * 7 / 15;
    constexpr int kCodewords = 2;
    std::mt19937 rng(9);
    std::vector<uint8_t> llr;  // int8 LLRs; GR's byte source is uint8_t
    std::vector<uint8_t> want;
    for (int c = 0; c < kCodewords; c++) {
        std::vector<uint8_t> info(kK), cw(kN);
        for (auto& b : info) {
            b = static_cast<uint8_t>(rng() & 1);
        }
        ASSERT_TRUE(atsc3::fec::ldpc_encode(static_cast<atsc3::config::CodeRate>(kRateIndex), true,
                                            info.data(), cw.data()));
        for (uint8_t b : cw) {
            llr.push_back(static_cast<uint8_t>(b ? -40 : 40));
        }
        for (size_t i = 0; i < kK; i += 8) {
            uint8_t byte = 0;
            for (size_t j = 0; j < 8; j++) {
                byte = static_cast<uint8_t>(byte << 1 | info[i + j]);
            }
            want.push_back(byte);
        }
    }

    auto tb = gr::make_top_block("fec_decode_test");
    auto src = gr::blocks::vector_source<uint8_t>::make(llr);
    auto dec = gr::atsc3::fec_decode::make(kRateIndex, static_cast<int>(kN), 50);
    auto snk = gr::blocks::vector_sink<uint8_t>::make();
    tb->connect(src, 0, dec, 0);
    tb->connect(dec, 0, snk, 0);
    tb->run();

    EXPECT_EQ(snk->data(), want);
}

}  // namespace
