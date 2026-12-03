// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// test_bootstrap_detect_block.cc — GNU Radio flowgraph tests for the
// bootstrap_detect block
//
// A bootstrap (bootstrap_tx_model.h, written from A/321) under a CW tone
// 10 dB stronger runs through vector_source -> bootstrap_detect ->
// vector_sink. Expected values come from the stimulus: the output is the
// input kLatency samples late, the "bootstrap_start" tag sits on the
// output item carrying the transmitted start of symbol 0, and upstream
// tags stay on their samples.

#include "atsc3_bootstrap_detect.h"
#include "atsc3_bootstrap_detect_impl.h"
#include "bootstrap_tx_model.h"

#include <gnuradio/blocks/vector_sink.h>
#include <gnuradio/blocks/vector_source.h>
#include <gnuradio/top_block.h>
#include <gtest/gtest.h>
#include <pmt/pmt.h>
#include <random>
#include <vector>

namespace {

using cd = std::complex<double>;
using atsc3::test::BootstrapTxModel;
constexpr size_t kL = gr::atsc3::bootstrap_detect_impl::kLatency;
constexpr size_t kStart = 20000;
constexpr uint64_t kUpstreamTag = 1234;

std::vector<gr_complex> stimulus() {
    std::vector<cd> tx =
        BootstrapTxModel::waveform(137, 0x019D, BootstrapTxModel::fields_to_bits({0x28, 2, 41}));
    std::mt19937 rng(7);
    std::normal_distribution<double> g(0.0, std::sqrt(0.05));  // 10 dB SNR
    std::vector<gr_complex> x(70000);
    for (size_t i = 0; i < x.size(); i++) {
        cd v = cd(g(rng), g(rng)) +
               std::sqrt(10.0) * std::exp(cd(0.0, -2.0 * M_PI * 333.0e3 * i / 6.144e6));
        if (i >= kStart && i - kStart < tx.size()) {
            v += tx[i - kStart];
        }
        v *= 0.12;
        x[i] = gr_complex(static_cast<float>(v.real()), static_cast<float>(v.imag()));
    }
    return x;
}

struct Run {
    std::vector<gr_complex> out;
    std::vector<gr::tag_t> tags;
    bool locked = false;
    float cfo_hz = 0.0f;
};

Run run(const std::vector<gr_complex>& x, int max_noutput_items) {
    gr::tag_t up;
    up.offset = kUpstreamTag;
    up.key = pmt::intern("upstream");
    up.value = pmt::from_long(42);
    auto src = gr::blocks::vector_source_c::make(x, false, 1, {up});
    auto det = gr::atsc3::bootstrap_detect::make(0.02f);
    auto sink = gr::blocks::vector_sink_c::make();
    if (max_noutput_items > 0) {
        det->set_max_noutput_items(max_noutput_items);
    }
    auto tb = gr::make_top_block("bootstrap_detect_test");
    tb->connect(src, 0, det, 0);
    tb->connect(det, 0, sink, 0);
    tb->run();
    return {sink->data(), sink->tags(), det->is_locked(), det->get_cfo_hz()};
}

void check(const std::vector<gr_complex>& x, const Run& r) {
    ASSERT_EQ(r.out.size(), x.size());
    for (size_t i = 0; i < kL; i++) {
        ASSERT_EQ(r.out[i], gr_complex(0.0f, 0.0f)) << i;
    }
    for (size_t i = 0; i + kL < x.size(); i++) {
        ASSERT_EQ(r.out[i + kL], x[i]) << i;
    }

    std::vector<uint64_t> starts, cfos, upstream;
    for (const gr::tag_t& t : r.tags) {
        std::string key = pmt::symbol_to_string(t.key);
        if (key == "bootstrap_start") {
            starts.push_back(t.offset);
        } else if (key == "cfo_hz") {
            cfos.push_back(t.offset);
        } else if (key == "upstream") {
            upstream.push_back(t.offset);
        }
    }
    ASSERT_EQ(starts.size(), 1u);
    EXPECT_NEAR(static_cast<double>(starts[0]), static_cast<double>(kStart + kL), 4.0);
    EXPECT_EQ(cfos, starts);
    EXPECT_EQ(upstream, std::vector<uint64_t>{kUpstreamTag + kL});
    EXPECT_TRUE(r.locked);
    EXPECT_LT(std::abs(r.cfo_hz), 100.0f);
}

TEST(BootstrapDetectBlockTest, TagsBootstrapUnderToneAndDelaysStream) {
    std::vector<gr_complex> x = stimulus();
    check(x, run(x, 0));
}

// Small work calls: every input sample must be processed exactly once.
TEST(BootstrapDetectBlockTest, ResultDoesNotDependOnWorkSize) {
    std::vector<gr_complex> x = stimulus();
    check(x, run(x, 997));
}

}  // namespace
