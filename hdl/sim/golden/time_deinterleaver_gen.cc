// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// time_deinterleaver_gen.cc — golden-vector CLI for
// hdl/rtl/ofdm/time_deinterleaver.v
//
// Runs lib/framing/plp_time_deinterleaver.h (PlpTimeDeinterleaver, the
// code PlpDecoder uses) on opaque 64-bit cell payloads.
//
// Input (stdin):
//   C <mode 0 none|1 CTI|2 HTI> <block_cells> <cti_rows>
//   B <fec_block_start> <cti_fec_block_start> <cti_start_row>
//     <hti_num_ti_blocks> <hti_num_fec_blocks_max> <hti_num_fec_blocks>
//     <hti_cell_interleaver>      -- a Subframe begins
//   <hex payload>                 -- one cell of the current Subframe
// Output (stdout):
//   <hex payload> <first>         -- each cell out, first = 1 on a FEC
//                                    Block's first cell
//   R <resyncs>                   -- at the end
//
// Usage: time_deinterleaver_gen < stimulus.txt > results.txt

#include "framing/plp_time_deinterleaver.h"

#include <cinttypes>
#include <cstdio>
#include <iostream>
#include <sstream>
#include <string>

int main() {
    using atsc3::framing::L1DetailPlp;
    using atsc3::framing::PlpTimeDeinterleaver;
    using atsc3::framing::PlpTimeDeinterleaverConfig;

    std::string line;
    char tag = 0;
    unsigned mode = 0;
    size_t block_cells = 0, rows = 0;
    if (!std::getline(std::cin, line) ||
        !(std::istringstream(line) >> tag >> mode >> block_cells >> rows) || tag != 'C' ||
        mode > 2) {
        std::cerr << "time_deinterleaver_gen: bad config line: " << line << '\n';
        return 1;
    }
    PlpTimeDeinterleaverConfig config;
    config.block_cells = block_cells;
    config.cti = mode == 1;
    config.cti_rows = rows;
    config.hti = mode == 2;
    PlpTimeDeinterleaver<uint64_t> tdi;
    if (!tdi.configure(config)) {
        std::cerr << "time_deinterleaver_gen: configuration rejected\n";
        return 1;
    }
    auto sink = [](const uint64_t& c, bool first) {
        std::printf("%016" PRIx64 " %d\n", c, first ? 1 : 0);
    };
    while (std::getline(std::cin, line)) {
        if (line.empty()) {
            continue;
        }
        if (line[0] == 'B') {
            unsigned fbs = 0, cfbs = 0, row = 0, nti = 0, max = 0, nfec = 0, cil = 0;
            if (!(std::istringstream(line) >> tag >> fbs >> cfbs >> row >> nti >> max >> nfec >>
                  cil)) {
                std::cerr << "time_deinterleaver_gen: bad begin line: " << line << '\n';
                return 1;
            }
            L1DetailPlp p;
            p.ti_mode = static_cast<uint8_t>(mode);
            p.fec_block_start = static_cast<uint16_t>(fbs);
            p.cti_fec_block_start = cfbs;
            p.cti_start_row = static_cast<uint16_t>(row);
            p.hti_num_ti_blocks = static_cast<uint8_t>(nti);
            p.hti_num_fec_blocks_max = static_cast<uint16_t>(max);
            p.hti_num_fec_blocks = {static_cast<uint16_t>(nfec)};
            p.hti_cell_interleaver = static_cast<uint8_t>(cil);
            tdi.begin(p);
            continue;
        }
        uint64_t cell = 0;
        if (std::sscanf(line.c_str(), "%" SCNx64, &cell) != 1) {
            std::cerr << "time_deinterleaver_gen: bad cell line: " << line << '\n';
            return 1;
        }
        tdi.push(&cell, 1, sink);
    }
    std::printf("R %zu\n", tdi.resyncs());
    return 0;
}
