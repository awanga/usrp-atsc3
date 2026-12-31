// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// ldpc_decoder_gen.cc — ROM generator, encoder and golden-vector CLI for
// hdl/rtl/fec/ldpc_decoder.v
//
// ROMs: the RTL walks H row by row, in the decoder's order, from the
// A/322 Annex A accumulator tables (lib/fec/ldpc_tables.h) rearranged by
// row class. Check row j of a part with Q = M_part / 360 is
//   j' = j - (part base) = 360-cycle quotient h = j' div Q, class c = j' mod Q,
// and table address x (relative to the part) of bit group g reaches it
// for bit m = (h - x div Q) mod 360 exactly when x mod Q = c (Section
// 6.1.3: accumulator (x + m Q) mod M_part). So row j's info (and Type A
// M1 parity) columns are 360 g + ((h - xh) mod 360) over the entries of
// class c, plus its parity columns. Part 0 is the M1 dual-diagonal part
// of a Type A code (Q1 = M1/360) or the whole of a Type B code; part 1 the
// M2 identity part of a Type A code (Q2 = M2/360).
//   ldpc_decoder_gen meta    > ldpc_meta.hex     24 words, code index
//       12 short + rate: {3'b0, type_a, class_base[11:0], q2[7:0], q1[7:0],
//       m1[15:0], m[15:0], k[15:0]} (m1 = M for Type B)
//   ldpc_decoder_gen classes > ldpc_classes.hex  per code, part 0 classes
//       then part 1 classes: {start[13:0], end[13:0]}, absolute entry
//       indices
//   ldpc_decoder_gen entries > ldpc_entries.hex  {360 g [15:0], xh[8:0]}
// Each mode first rebuilds every code's H from the ROM layout, parity
// columns included, and checks it row by row against
// LdpcMatrixGenerator::generate() (as column sets: the decoder's row
// update does not depend on the order within a row), and that no row
// exceeds 88 edges (the RTL's row buffer).
//
// Encoder: ldpc_decoder_gen encode < "rate short" line + one line of
//   Nouter '0'/'1' -> one line of Ninner '0'/'1' (ldpc_encode()).
//
// Decoder (default): runs LdpcDecoder with use_fixed_point = true.
//   Input:  C <rate> <short> <scale_q2 1..4> <max_iter>
//           then per codeword a line W and Ninner LLR lines (int8)
//   Output: per codeword "W <converged 0|1> <iterations>" and one line of
//           Nouter '0'/'1' decoded bits

#include "fec/ldpc_decoder.h"
#include "fec/ldpc_matrix.h"
#include "fec/ldpc_tables.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace {

using atsc3::config::CodeRate;
using atsc3::fec::LdpcTable;

constexpr size_t kGroup = 360;
constexpr size_t kMaxDegree = 88;

struct Entry {
    unsigned col_base;  // 360 g
    unsigned xh;        // x div Q
};

struct Code {
    const LdpcTable* t;
    size_t m, m1, q1, q2;
    // classes[part][c] = entries of that class
    std::vector<std::vector<Entry>> classes[2];
};

Code build(int s, int r) {
    Code c;
    c.t = &atsc3::fec::k_ldpc_tables[s][r];
    const LdpcTable& t = *c.t;
    c.m = t.ninner - t.nouter;
    c.m1 = t.type_a ? t.m1 : c.m;
    c.q1 = c.m1 / kGroup;
    c.q2 = t.type_a ? (c.m - t.m1) / kGroup : 0;
    c.classes[0].resize(c.q1);
    c.classes[1].resize(c.q2);
    for (size_t g = 0; g < t.num_rows; ++g) {
        for (size_t e = t.row_start[g]; e < t.row_start[g + 1]; ++e) {
            size_t x = t.addresses[e];
            const int part = (t.type_a && x >= t.m1) ? 1 : 0;
            if (part) {
                x -= t.m1;
            }
            const size_t q = part ? c.q2 : c.q1;
            c.classes[part][x % q].push_back(
                {static_cast<unsigned>(kGroup * g), static_cast<unsigned>(x / q)});
        }
    }
    return c;
}

// Row j's columns as the RTL generates them.
std::vector<size_t> rtl_row(const Code& c, size_t j) {
    const LdpcTable& t = *c.t;
    const int part = j >= c.m1 ? 1 : 0;
    const size_t jp = part ? j - c.m1 : j;
    const size_t q = part ? c.q2 : c.q1;
    const size_t cls = jp % q, h = jp / q;
    std::vector<size_t> cols;
    for (const Entry& e : c.classes[part][cls]) {
        cols.push_back(e.col_base + (h + kGroup - e.xh) % kGroup);
    }
    auto parity = [&](size_t jj) {
        if (!t.type_a) {
            return t.nouter + jj;
        }
        const int pp = jj >= c.m1 ? 1 : 0;
        const size_t jjp = pp ? jj - c.m1 : jj;
        const size_t qq = pp ? c.q2 : c.q1;
        return t.nouter + (pp ? c.m1 : 0) + kGroup * (jjp % qq) + jjp / qq;
    };
    cols.push_back(parity(j));
    if (j > 0 && j < c.m1) {
        cols.push_back(parity(j - 1));
    }
    return cols;
}

bool check_all(std::vector<Code>* codes) {
    atsc3::fec::LdpcMatrixGenerator gen;
    for (int s = 0; s < 2; ++s) {
        for (int r = 0; r < 12; ++r) {
            Code c = build(s, r);
            const auto H = gen.generate(static_cast<CodeRate>(r), s != 0);
            if (H.num_rows != c.m) {
                std::fprintf(stderr, "ldpc_decoder_gen: code %d/%d: row count\n", s, r);
                return false;
            }
            for (size_t j = 0; j < c.m; ++j) {
                std::vector<size_t> got = rtl_row(c, j);
                std::multiset<size_t> a(got.begin(), got.end());
                std::multiset<size_t> b(H.row_indices[j].begin(), H.row_indices[j].end());
                if (a != b || got.size() > kMaxDegree) {
                    std::fprintf(stderr, "ldpc_decoder_gen: code %d/%d row %zu differs\n", s, r, j);
                    return false;
                }
            }
            codes->push_back(std::move(c));
        }
    }
    return true;
}

int emit(const char* what) {
    std::vector<Code> codes;
    if (!check_all(&codes)) {
        return 1;
    }
    size_t class_base = 0, entry = 0;
    for (const Code& c : codes) {
        const LdpcTable& t = *c.t;
        if (std::strcmp(what, "meta") == 0) {
            // 80-bit word as 20 hex digits, most significant first.
            const unsigned hi =
                (static_cast<unsigned>(t.type_a) << 12) | static_cast<unsigned>(class_base);
            const unsigned long long lo = (static_cast<unsigned long long>(c.q2) << 56) |
                                          (static_cast<unsigned long long>(c.q1) << 48) |
                                          (static_cast<unsigned long long>(c.m1) << 32) |
                                          (static_cast<unsigned long long>(c.m) << 16) | t.nouter;
            std::printf("%04x%016llx\n", hi, lo);
        }
        for (int part = 0; part < 2; ++part) {
            for (const auto& cls : c.classes[part]) {
                if (std::strcmp(what, "classes") == 0) {
                    std::printf("%07zx\n", (entry << 14) | (entry + cls.size()));
                }
                for (const Entry& e : cls) {
                    if (std::strcmp(what, "entries") == 0) {
                        std::printf("%07x\n", (e.col_base << 9) | e.xh);
                    }
                }
                entry += cls.size();
            }
            class_base += c.classes[part].size();
        }
    }
    if (entry >= (1u << 14) || class_base >= (1u << 12)) {
        std::fprintf(stderr, "ldpc_decoder_gen: ROM sizes exceed the RTL's fields\n");
        return 1;
    }
    return 0;
}

int encode() {
    int rate = 0, shrt = 0;
    std::string line;
    if (!std::getline(std::cin, line) || !(std::istringstream(line) >> rate >> shrt) || rate < 0 ||
        rate > 11) {
        std::cerr << "ldpc_decoder_gen: bad encode line\n";
        return 1;
    }
    const LdpcTable& t = atsc3::fec::k_ldpc_tables[shrt ? 1 : 0][rate];
    std::vector<uint8_t> info(t.nouter), cw(t.ninner);
    if (!std::getline(std::cin, line) || line.size() != t.nouter) {
        std::cerr << "ldpc_decoder_gen: expected " << t.nouter << " info bits\n";
        return 1;
    }
    for (size_t i = 0; i < t.nouter; ++i) {
        info[i] = line[i] == '1';
    }
    atsc3::fec::ldpc_encode(static_cast<CodeRate>(rate), shrt != 0, info.data(), cw.data());
    for (uint8_t b : cw) {
        std::putchar(b ? '1' : '0');
    }
    std::putchar('\n');
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc == 2 && std::strcmp(argv[1], "encode") == 0) {
        return encode();
    }
    if (argc == 2) {
        return emit(argv[1]);
    }
    std::string line;
    char tag = 0;
    int rate = 0, shrt = 0, scale = 0, iters = 0;
    if (!std::getline(std::cin, line) ||
        !(std::istringstream(line) >> tag >> rate >> shrt >> scale >> iters) || tag != 'C' ||
        rate < 0 || rate > 11 || scale < 1 || scale > 4 || iters < 1) {
        std::cerr << "ldpc_decoder_gen: bad config line: " << line << '\n';
        return 1;
    }
    atsc3::fec::LdpcConfig cfg;
    cfg.code_rate = static_cast<CodeRate>(rate);
    cfg.short_codeword = shrt != 0;
    cfg.max_iterations = static_cast<size_t>(iters);
    cfg.min_sum_scale = static_cast<float>(scale) / 4.0f;
    cfg.use_fixed_point = true;
    atsc3::fec::LdpcDecoder dec(cfg);
    const size_t n = dec.codeword_length();
    std::vector<int8_t> llr(n);
    while (std::getline(std::cin, line)) {
        if (line.empty()) {
            continue;
        }
        if (line != "W") {
            std::cerr << "ldpc_decoder_gen: expected W, got: " << line << '\n';
            return 1;
        }
        for (size_t k = 0; k < n; ++k) {
            int v = 0;
            if (!std::getline(std::cin, line) || std::sscanf(line.c_str(), "%d", &v) != 1 ||
                v < -128 || v > 127) {
                std::cerr << "ldpc_decoder_gen: codeword is short or out of range\n";
                return 1;
            }
            llr[k] = static_cast<int8_t>(v);
        }
        const atsc3::fec::LdpcResult r = dec.decode(llr.data());
        std::printf("W %d %zu\n", r.converged ? 1 : 0, r.iterations_used);
        for (uint8_t b : r.decoded_bits) {
            std::putchar(b ? '1' : '0');
        }
        std::putchar('\n');
    }
    return 0;
}
