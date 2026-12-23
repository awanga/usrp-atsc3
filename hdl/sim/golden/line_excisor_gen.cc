// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// line_excisor_gen.cc — golden-vector CLI for hdl/rtl/sync/line_excisor.v
//
// Links the real atsc3_lib (lib/sync/line_excisor.h/.cc, built with
// ATSC3_FIXED_POINT=ON) so cocotb's bit-exact comparison is always
// against the actual golden model, never a Python reimplementation.
//
// Input (stdin):
//   C <threshold_q4>   -- first line: LineExcisorConfig::threshold x 16
//                         (an integer, so the model's llround(threshold
//                         x 16) gives it back exactly)
//   <re> <im>          -- one line per input sample
//
// Output (stdout):
//   <re> <im>          -- one line per input sample: process()'s output
//   E <bins> <capped>  -- after each sample that completed a hop: the
//                         frame's get_last_excised_bins(), and 1 if that
//                         frame hit the excised-bin cap (the change in
//                         get_capped_frames())
//
// Usage: line_excisor_gen < stimulus.txt > results.txt

#include "sync/line_excisor.h"

#include <cstdint>
#include <iostream>
#include <sstream>
#include <string>

using atsc3::sample_t;
using atsc3::sync::LineExcisor;
using atsc3::sync::LineExcisorConfig;

int main() {
    std::string line;
    if (!std::getline(std::cin, line)) {
        std::cerr << "line_excisor_gen: missing config line\n";
        return 1;
    }
    std::istringstream cfg_in(line);
    char tag = 0;
    int threshold_q4 = 0;
    if (!(cfg_in >> tag >> threshold_q4) || tag != 'C') {
        std::cerr << "line_excisor_gen: bad config line: " << line << '\n';
        return 1;
    }
    LineExcisorConfig config;
    config.threshold = threshold_q4 / 16.0;
    LineExcisor excisor(config);

    size_t count = 0;
    size_t capped = 0;
    while (std::getline(std::cin, line)) {
        std::istringstream iss(line);
        int re = 0;
        int im = 0;
        if (!(iss >> re >> im)) {
            std::cerr << "line_excisor_gen: bad sample line: " << line << '\n';
            return 1;
        }
        sample_t out =
            excisor.process(sample_t(static_cast<int16_t>(re), static_cast<int16_t>(im)));
        std::cout << out.real() << ' ' << out.imag() << '\n';
        if (++count % LineExcisor::kHop == 0) {
            size_t now = excisor.get_capped_frames();
            std::cout << "E " << excisor.get_last_excised_bins() << ' ' << (now - capped) << '\n';
            capped = now;
        }
    }
    return 0;
}
