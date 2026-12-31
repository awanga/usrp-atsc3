// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// bit_deinterleaver_gen.cc — group-order ROM and golden-vector CLI for
// hdl/rtl/fec/bit_deinterleaver.v
//
//   bit_deinterleaver_gen rom > hdl/rtl/fec/bit_group_order.hex
//     The inverse group-wise interleaving orders of A/322 Annex B as the
//     model holds them (lib/fec/bit_interleaver_tables.h): word
//     base + g = j where pi(j) = g, so bit group g of the parity-
//     interleaved codeword sits at group position j. base is
//     (eta/2 - 1) * 12 + rate) * 180 for 64800-bit codes (6 x 12 tables)
//     and 12960 + ((eta/2 - 1) * 12 + rate) * 45 for 16200-bit codes
//     (4 x 12 tables), 15120 words of 8 bits. Every table is checked to be
//     a permutation of its groups.
//
//   bit_deinterleaver_gen < stimulus.txt > results.txt
//     Runs lib/fec/bit_deinterleaver.h (BitDeinterleaver) on FEC Blocks of
//     int8 LLRs.
//     Input:  C <rate 0..11> <modulation 0..11> <short 0|1>
//             then per FEC Block a line B and Ninner lines, one LLR each
//             (signed decimal, cell order)
//     Output: per FEC Block a line B and Ninner LLRs in codeword order

#include "fec/bit_deinterleaver.h"
#include "fec/bit_interleaver_tables.h"
#include "fec/ldpc_tables.h"

#include <cstdio>
#include <cstring>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

using atsc3::config::CodeRate;
using atsc3::config::Modulation;

int emit_rom() {
    for (int s = 0; s < 2; ++s) {
        const size_t ngroup = s ? 45 : 180;
        const int mods = s ? 4 : 6;
        for (int m = 0; m < mods; ++m) {
            for (int r = 0; r < 12; ++r) {
                const uint8_t* pi = s ? atsc3::fec::k_group_order_short[m][r]
                                      : atsc3::fec::k_group_order_long[m][r];
                std::vector<int> pos(ngroup, -1);
                for (size_t j = 0; j < ngroup; ++j) {
                    if (pi[j] >= ngroup || pos[pi[j]] >= 0) {
                        std::fprintf(stderr,
                                     "bit_deinterleaver_gen: table %d/%d/%d is not a "
                                     "permutation\n",
                                     s, m, r);
                        return 1;
                    }
                    pos[pi[j]] = static_cast<int>(j);
                }
                for (size_t g = 0; g < ngroup; ++g) {
                    std::printf("%02x\n", pos[g]);
                }
            }
        }
    }
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc == 2 && std::strcmp(argv[1], "rom") == 0) {
        return emit_rom();
    }
    std::string line;
    char tag = 0;
    int rate = 0, mod = 0, shrt = 0;
    if (!std::getline(std::cin, line) ||
        !(std::istringstream(line) >> tag >> rate >> mod >> shrt) || tag != 'C') {
        std::cerr << "bit_deinterleaver_gen: bad config line: " << line << '\n';
        return 1;
    }
    atsc3::fec::BitDeinterleaver bd;
    if (rate < 0 || mod < 0 || mod > 11 ||
        !bd.configure(static_cast<CodeRate>(rate), static_cast<Modulation>(mod), shrt != 0)) {
        std::cerr << "bit_deinterleaver_gen: unsupported configuration\n";
        return 1;
    }
    const size_t n = bd.codeword_length();
    std::vector<int8_t> in(n), out(n);
    while (std::getline(std::cin, line)) {
        if (line.empty()) {
            continue;
        }
        if (line != "B") {
            std::cerr << "bit_deinterleaver_gen: expected B, got: " << line << '\n';
            return 1;
        }
        for (size_t k = 0; k < n; ++k) {
            int v = 0;
            if (!std::getline(std::cin, line) || std::sscanf(line.c_str(), "%d", &v) != 1 ||
                v < -128 || v > 127) {
                std::cerr << "bit_deinterleaver_gen: FEC Block is short or out of range\n";
                return 1;
            }
            in[k] = static_cast<int8_t>(v);
        }
        bd.deinterleave(in.data(), out.data());
        std::printf("B\n");
        for (size_t k = 0; k < n; ++k) {
            std::printf("%d\n", out[k]);
        }
    }
    return 0;
}
