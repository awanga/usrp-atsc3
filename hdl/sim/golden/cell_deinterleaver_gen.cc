// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// cell_deinterleaver_gen.cc — golden-vector CLI for
// hdl/rtl/ofdm/cell_deinterleaver.v
//
// Runs lib/ofdm/cell_deinterleaver.h (CellDeinterleaver) on opaque 64-bit
// cell payloads, one FEC Block at a time.
//
// Input (stdin):
//   C <num_cells>
//   T | N            -- a FEC Block follows: T starts a TI Block (r = 0),
//                       N is the next FEC Block of the same TI Block;
//                       then num_cells lines, one hex payload each
// Output (stdout), per FEC Block:
//   B <r>            -- then the de-interleaved payloads, in order
//
// Usage: cell_deinterleaver_gen < stimulus.txt > results.txt

#include "ofdm/cell_deinterleaver.h"

#include <cinttypes>
#include <cstdio>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

int main() {
    using atsc3::ofdm::CellDeinterleaver;

    std::string line;
    char tag = 0;
    size_t n = 0;
    if (!std::getline(std::cin, line) || !(std::istringstream(line) >> tag >> n) || tag != 'C') {
        std::cerr << "cell_deinterleaver_gen: bad config line: " << line << '\n';
        return 1;
    }
    CellDeinterleaver cd;
    if (!cd.set_config({n})) {
        std::cerr << "cell_deinterleaver_gen: Ncells " << n << " needs Nd outside 11..15\n";
        return 1;
    }
    std::vector<uint64_t> in(n), out(n);
    size_t r = 0;
    while (std::getline(std::cin, line)) {
        if (line.empty()) {
            continue;
        }
        if (line != "T" && line != "N") {
            std::cerr << "cell_deinterleaver_gen: expected T or N, got: " << line << '\n';
            return 1;
        }
        r = line == "T" ? 0 : r + 1;
        for (size_t k = 0; k < n; ++k) {
            if (!std::getline(std::cin, line) ||
                std::sscanf(line.c_str(), "%" SCNx64, &in[k]) != 1) {
                std::cerr << "cell_deinterleaver_gen: FEC Block " << r << " is short\n";
                return 1;
            }
        }
        cd.deinterleave(in.data(), out.data(), r);
        std::printf("B %zu\n", r);
        for (size_t k = 0; k < n; ++k) {
            std::printf("%016" PRIx64 "\n", out[k]);
        }
    }
    return 0;
}
