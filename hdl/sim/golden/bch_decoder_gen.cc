// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// bch_decoder_gen.cc — encoder and golden-vector CLI for
// hdl/rtl/fec/bch_decoder.v
//
// Encoder: bch_decoder_gen encode < "rate short" line + one line of
//   Kpayload '0'/'1' -> one line of Nouter '0'/'1' (bch_encode()).
//
// Decoder (default): the outer-code step of PlpDecoder::decode_block()
// (lib/framing/plp_decoder.cc): BchDecoder runs only on a codeword whose
// LDPC decode converged; the payload is its corrected bits if BCH
// succeeded, else the codeword's first Kpayload bits unchanged.
//   Input:  C <rate> <short>
//           then per codeword "W <decode 0|1>" and one line of Nouter
//           '0'/'1' (decode = the LDPC decode converged)
//   Output: per codeword "W <bch_ok 0|1> <errors corrected>" and one line
//           of Kpayload '0'/'1'

#include "fec/bch_decoder.h"

#include <cstdio>
#include <cstring>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

using atsc3::config::CodeRate;
using atsc3::fec::BchConfig;

bool read_bits(size_t n, std::vector<uint8_t>* bits) {
    std::string line;
    if (!std::getline(std::cin, line) || line.size() != n) {
        return false;
    }
    bits->resize(n);
    for (size_t i = 0; i < n; ++i) {
        if (line[i] != '0' && line[i] != '1') {
            return false;
        }
        (*bits)[i] = line[i] == '1';
    }
    return true;
}

void write_bits(const uint8_t* bits, size_t n) {
    for (size_t i = 0; i < n; ++i) {
        std::putchar(bits[i] ? '1' : '0');
    }
    std::putchar('\n');
}

bool read_code(char tag, BchConfig* cfg) {
    std::string line;
    int rate = 0, shrt = 0;
    if (!std::getline(std::cin, line)) {
        return false;
    }
    std::istringstream fields(line);
    if (tag != 0) {
        char got = 0;
        if (!(fields >> got) || got != tag) {
            return false;
        }
    }
    if (!(fields >> rate >> shrt) || rate < 0 || rate > 11) {
        return false;
    }
    *cfg = atsc3::fec::get_atsc3_bch_config(static_cast<CodeRate>(rate), shrt != 0);
    return true;
}

int encode() {
    BchConfig cfg;
    std::vector<uint8_t> payload;
    if (!read_code(0, &cfg) || !read_bits(cfg.info_length, &payload)) {
        std::cerr << "bch_decoder_gen: bad encode input\n";
        return 1;
    }
    std::vector<uint8_t> cw(cfg.codeword_length);
    if (!atsc3::fec::bch_encode(cfg, payload.data(), cw.data())) {
        std::cerr << "bch_decoder_gen: bch_encode failed\n";
        return 1;
    }
    write_bits(cw.data(), cw.size());
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc == 2 && std::strcmp(argv[1], "encode") == 0) {
        return encode();
    }
    BchConfig cfg;
    if (argc != 1 || !read_code('C', &cfg)) {
        std::cerr << "bch_decoder_gen: expected a 'C <rate> <short>' line\n";
        return 1;
    }
    atsc3::fec::BchDecoder dec(cfg);
    if (!dec.is_initialized()) {
        std::cerr << "bch_decoder_gen: BchDecoder rejected the configuration\n";
        return 1;
    }
    const size_t n = cfg.codeword_length, k = cfg.info_length;
    std::vector<uint8_t> cw, payload(k);
    std::string line;
    while (std::getline(std::cin, line)) {
        if (line.empty()) {
            continue;
        }
        int decode = 0;
        if (std::sscanf(line.c_str(), "W %d", &decode) != 1 || !read_bits(n, &cw)) {
            std::cerr << "bch_decoder_gen: bad codeword: " << line << '\n';
            return 1;
        }
        int errors = -1;
        if (decode) {
            errors = dec.decode(cw.data(), n, payload.data());
        }
        const bool ok = errors >= 0;
        std::printf("W %d %d\n", ok ? 1 : 0, ok ? errors : 0);
        write_bits(ok ? payload.data() : cw.data(), k);
    }
    return 0;
}
