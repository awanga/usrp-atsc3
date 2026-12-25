// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// freq_deinterleaver_gen.cc — golden-vector CLI for
// hdl/rtl/ofdm/freq_deinterleaver.v
//
// Runs lib/ofdm/freq_deinterleaver.h (FreqDeinterleaver) on opaque 64-bit
// cell payloads: the permutation is all the block does, so any payload
// shows where each cell went.
//
// Input (stdin):
//   C <fft_size>
//   S <l> <num_cells>     -- then num_cells lines, one hex payload each
// Output (stdout), per symbol:
//   S <l> <num_cells>     -- then the de-interleaved payloads, in order
//
// Usage: freq_deinterleaver_gen < stimulus.txt > results.txt

#include "ofdm/freq_deinterleaver.h"

#include <cinttypes>
#include <cstdio>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

int main() {
    using atsc3::ofdm::FreqDeinterleaver;
    using atsc3::ofdm::FreqDeinterleaverConfig;

    std::string line;
    size_t fft_size = 0;
    char tag = 0;
    if (!std::getline(std::cin, line) || !(std::istringstream(line) >> tag >> fft_size) ||
        tag != 'C') {
        std::cerr << "freq_deinterleaver_gen: bad config line: " << line << '\n';
        return 1;
    }
    FreqDeinterleaverConfig config;
    config.fft_size = fft_size;
    FreqDeinterleaver fd;
    if (!fd.set_config(config)) {
        std::cerr << "freq_deinterleaver_gen: FFT size " << fft_size << " not in Table 7.11\n";
        return 1;
    }
    std::vector<uint64_t> in(fft_size), out(fft_size);
    while (std::getline(std::cin, line)) {
        if (line.empty()) {
            continue;
        }
        size_t l = 0, n = 0;
        if (!(std::istringstream(line) >> tag >> l >> n) || tag != 'S' || n == 0 || n > fft_size) {
            std::cerr << "freq_deinterleaver_gen: bad symbol line: " << line << '\n';
            return 1;
        }
        for (size_t k = 0; k < n; ++k) {
            if (!std::getline(std::cin, line) ||
                std::sscanf(line.c_str(), "%" SCNx64, &in[k]) != 1) {
                std::cerr << "freq_deinterleaver_gen: symbol " << l << " is short\n";
                return 1;
            }
        }
        fd.set_symbol_index(l);
        fd.deinterleave(in.data(), out.data(), n);
        std::printf("S %zu %zu\n", l, n);
        for (size_t k = 0; k < n; ++k) {
            std::printf("%016" PRIx64 "\n", out[k]);
        }
    }
    return 0;
}
