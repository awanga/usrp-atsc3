// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga

// Expected values: A/322:2026 Tables 7.3-7.6 (data cells per data symbol
// and per Subframe Boundary symbol, nulls included, without tone
// reservation), extracted from the spec text; the reference sequence and
// pilot amplitudes from Sections 8.1.2-8.1.7.

#include "ofdm/pilot_extractor.h"
#include "ofdm/symbol_layout.h"

#include <algorithm>
#include <cmath>
#include <gtest/gtest.h>

namespace atsc3 {
namespace ofdm {
namespace {

struct Count {
    size_t fft;
    unsigned cred;
    unsigned pattern;
    size_t cells;
};

// Tables 7.3 and 7.4 (allowed combinations only).
const Count kDataCells[] = {
    {8192, 0, 0, 5711},    {8192, 0, 1, 6285},    {8192, 0, 2, 5999},    {8192, 0, 3, 6429},
    {8192, 0, 4, 6287},    {8192, 0, 5, 6573},    {8192, 0, 6, 6431},    {8192, 0, 7, 6645},
    {8192, 1, 0, 5631},    {8192, 1, 1, 6197},    {8192, 1, 2, 5915},    {8192, 1, 3, 6339},
    {8192, 1, 4, 6199},    {8192, 1, 5, 6481},    {8192, 1, 6, 6341},    {8192, 1, 7, 6552},
    {8192, 2, 0, 5552},    {8192, 2, 1, 6110},    {8192, 2, 2, 5832},    {8192, 2, 3, 6250},
    {8192, 2, 4, 6112},    {8192, 2, 5, 6390},    {8192, 2, 6, 6252},    {8192, 2, 7, 6460},
    {8192, 3, 0, 5473},    {8192, 3, 1, 6023},    {8192, 3, 2, 5749},    {8192, 3, 3, 6161},
    {8192, 3, 4, 6025},    {8192, 3, 5, 6299},    {8192, 3, 6, 6163},    {8192, 3, 7, 6368},
    {8192, 4, 0, 5394},    {8192, 4, 1, 5936},    {8192, 4, 2, 5666},    {8192, 4, 3, 6072},
    {8192, 4, 4, 5938},    {8192, 4, 5, 6208},    {8192, 4, 6, 6074},    {8192, 4, 7, 6276},
    {16384, 0, 0, 11423},  {16384, 0, 1, 12573},  {16384, 0, 2, 11999},  {16384, 0, 3, 12861},
    {16384, 0, 4, 12575},  {16384, 0, 5, 13149},  {16384, 0, 6, 12863},  {16384, 0, 7, 13293},
    {16384, 1, 0, 11263},  {16384, 1, 1, 12397},  {16384, 1, 2, 11831},  {16384, 1, 3, 12681},
    {16384, 1, 4, 12399},  {16384, 1, 5, 12965},  {16384, 1, 6, 12683},  {16384, 1, 7, 13107},
    {16384, 2, 0, 11106},  {16384, 2, 1, 12224},  {16384, 2, 2, 11666},  {16384, 2, 3, 12504},
    {16384, 2, 4, 12226},  {16384, 2, 5, 12784},  {16384, 2, 6, 12506},  {16384, 2, 7, 12924},
    {16384, 3, 0, 10947},  {16384, 3, 1, 12049},  {16384, 3, 2, 11499},  {16384, 3, 3, 12325},
    {16384, 3, 4, 12051},  {16384, 3, 5, 12601},  {16384, 3, 6, 12327},  {16384, 3, 7, 12739},
    {16384, 4, 0, 10789},  {16384, 4, 1, 11875},  {16384, 4, 2, 11333},  {16384, 4, 3, 12147},
    {16384, 4, 4, 11877},  {16384, 4, 5, 12419},  {16384, 4, 6, 12149},  {16384, 4, 7, 12555},
    {32768, 0, 0, 22847},  {32768, 0, 4, 25151},  {32768, 0, 6, 25727},  {32768, 1, 0, 22527},
    {32768, 1, 4, 24799},  {32768, 1, 6, 25367},  {32768, 2, 0, 22213},  {32768, 2, 4, 24453},
    {32768, 2, 6, 25013},  {32768, 3, 0, 21895},  {32768, 3, 4, 24103},  {32768, 3, 6, 24655},
    {32768, 4, 0, 21579},  {32768, 4, 4, 23755},  {32768, 4, 6, 24299},  {8192, 0, 8, 6575},
    {8192, 0, 9, 6717},    {8192, 0, 10, 6647},   {8192, 0, 11, 6753},   {8192, 0, 14, 6755},
    {8192, 0, 15, 6807},   {8192, 1, 8, 6483},    {8192, 1, 9, 6623},    {8192, 1, 10, 6554},
    {8192, 1, 11, 6660},   {8192, 1, 14, 6661},   {8192, 1, 15, 6714},   {8192, 2, 8, 6392},
    {8192, 2, 9, 6530},    {8192, 2, 10, 6462},   {8192, 2, 11, 6565},   {8192, 2, 14, 6567},
    {8192, 2, 15, 6619},   {8192, 3, 8, 6301},    {8192, 3, 9, 6437},    {8192, 3, 10, 6370},
    {8192, 3, 11, 6473},   {8192, 3, 14, 6474},   {8192, 3, 15, 6524},   {8192, 4, 8, 6210},
    {8192, 4, 9, 6344},    {8192, 4, 10, 6278},   {8192, 4, 11, 6378},   {8192, 4, 14, 6380},
    {8192, 4, 15, 6429},   {16384, 0, 8, 13151},  {16384, 0, 9, 13437},  {16384, 0, 10, 13295},
    {16384, 0, 11, 13509}, {16384, 0, 12, 13439}, {16384, 0, 13, 13581}, {16384, 0, 14, 13511},
    {16384, 0, 15, 13617}, {16384, 1, 8, 12967},  {16384, 1, 9, 13249},  {16384, 1, 10, 13109},
    {16384, 1, 11, 13320}, {16384, 1, 12, 13251}, {16384, 1, 13, 13391}, {16384, 1, 14, 13322},
    {16384, 1, 15, 13428}, {16384, 2, 8, 12786},  {16384, 2, 9, 13064},  {16384, 2, 10, 12926},
    {16384, 2, 11, 13134}, {16384, 2, 12, 13066}, {16384, 2, 13, 13204}, {16384, 2, 14, 13136},
    {16384, 2, 15, 13239}, {16384, 3, 8, 12603},  {16384, 3, 9, 12877},  {16384, 3, 10, 12741},
    {16384, 3, 11, 12946}, {16384, 3, 12, 12879}, {16384, 3, 13, 13015}, {16384, 3, 14, 12948},
    {16384, 3, 15, 13051}, {16384, 4, 8, 12421},  {16384, 4, 9, 12691},  {16384, 4, 10, 12557},
    {16384, 4, 11, 12759}, {16384, 4, 12, 12693}, {16384, 4, 13, 12827}, {16384, 4, 14, 12761},
    {16384, 4, 15, 12861}, {32768, 0, 8, 26303},  {32768, 0, 10, 26591}, {32768, 0, 12, 26879},
    {32768, 0, 14, 27023}, {32768, 1, 8, 25935},  {32768, 1, 10, 26219}, {32768, 1, 12, 26503},
    {32768, 1, 14, 26645}, {32768, 2, 8, 25573},  {32768, 2, 10, 25853}, {32768, 2, 12, 26133},
    {32768, 2, 14, 26273}, {32768, 3, 8, 25207},  {32768, 3, 10, 25483}, {32768, 3, 12, 25759},
    {32768, 3, 14, 25897}, {32768, 4, 8, 24843},  {32768, 4, 10, 25115}, {32768, 4, 12, 25387},
    {32768, 4, 14, 25523},
};

// Tables 7.5 and 7.6 (allowed combinations only).
const Count kBoundaryCells[] = {
    {8192, 0, 0, 4560},    {8192, 0, 1, 4560},    {8192, 0, 2, 5136},    {8192, 0, 3, 5136},
    {8192, 0, 4, 5712},    {8192, 0, 5, 5712},    {8192, 0, 6, 6000},    {8192, 0, 7, 6000},
    {8192, 1, 0, 4496},    {8192, 1, 1, 4496},    {8192, 1, 2, 5064},    {8192, 1, 3, 5064},
    {8192, 1, 4, 5632},    {8192, 1, 5, 5632},    {8192, 1, 6, 5916},    {8192, 1, 7, 5916},
    {8192, 2, 0, 4433},    {8192, 2, 1, 4433},    {8192, 2, 2, 4993},    {8192, 2, 3, 4993},
    {8192, 2, 4, 5553},    {8192, 2, 5, 5553},    {8192, 2, 6, 5833},    {8192, 2, 7, 5833},
    {8192, 3, 0, 4370},    {8192, 3, 1, 4370},    {8192, 3, 2, 4922},    {8192, 3, 3, 4922},
    {8192, 3, 4, 5474},    {8192, 3, 5, 5474},    {8192, 3, 6, 5750},    {8192, 3, 7, 5750},
    {8192, 4, 0, 4307},    {8192, 4, 1, 4307},    {8192, 4, 2, 4851},    {8192, 4, 3, 4851},
    {8192, 4, 4, 5395},    {8192, 4, 5, 5395},    {8192, 4, 6, 5667},    {8192, 4, 7, 5667},
    {16384, 0, 0, 9120},   {16384, 0, 1, 9120},   {16384, 0, 2, 10272},  {16384, 0, 3, 10272},
    {16384, 0, 4, 11424},  {16384, 0, 5, 11424},  {16384, 0, 6, 12000},  {16384, 0, 7, 12000},
    {16384, 1, 0, 8992},   {16384, 1, 1, 8992},   {16384, 1, 2, 10128},  {16384, 1, 3, 10128},
    {16384, 1, 4, 11264},  {16384, 1, 5, 11264},  {16384, 1, 6, 11832},  {16384, 1, 7, 11832},
    {16384, 2, 0, 8867},   {16384, 2, 1, 8867},   {16384, 2, 2, 9987},   {16384, 2, 3, 9987},
    {16384, 2, 4, 11107},  {16384, 2, 5, 11107},  {16384, 2, 6, 11667},  {16384, 2, 7, 11667},
    {16384, 3, 0, 8740},   {16384, 3, 1, 8740},   {16384, 3, 2, 9844},   {16384, 3, 3, 9844},
    {16384, 3, 4, 10948},  {16384, 3, 5, 10948},  {16384, 3, 6, 11500},  {16384, 3, 7, 11500},
    {16384, 4, 0, 8614},   {16384, 4, 1, 8614},   {16384, 4, 2, 9702},   {16384, 4, 3, 9702},
    {16384, 4, 4, 10790},  {16384, 4, 5, 10790},  {16384, 4, 6, 11334},  {16384, 4, 7, 11334},
    {32768, 0, 0, 18240},  {32768, 0, 4, 22848},  {32768, 0, 6, 24000},  {32768, 1, 0, 17984},
    {32768, 1, 4, 22528},  {32768, 1, 6, 23664},  {32768, 2, 0, 17734},  {32768, 2, 4, 22214},
    {32768, 2, 6, 23334},  {32768, 3, 0, 17480},  {32768, 3, 4, 21896},  {32768, 3, 6, 23000},
    {32768, 4, 0, 17228},  {32768, 4, 4, 21580},  {32768, 4, 6, 22668},  {8192, 0, 8, 6288},
    {8192, 0, 9, 6288},    {8192, 0, 10, 6432},   {8192, 0, 11, 6432},   {8192, 0, 14, 6648},
    {8192, 0, 15, 6648},   {8192, 1, 8, 6200},    {8192, 1, 9, 6200},    {8192, 1, 10, 6342},
    {8192, 1, 11, 6342},   {8192, 1, 14, 6555},   {8192, 1, 15, 6555},   {8192, 2, 8, 6113},
    {8192, 2, 9, 6113},    {8192, 2, 10, 6253},   {8192, 2, 11, 6253},   {8192, 2, 14, 6463},
    {8192, 2, 15, 6463},   {8192, 3, 8, 6026},    {8192, 3, 9, 6026},    {8192, 3, 10, 6164},
    {8192, 3, 11, 6164},   {8192, 3, 14, 6371},   {8192, 3, 15, 6371},   {8192, 4, 8, 5939},
    {8192, 4, 9, 5939},    {8192, 4, 10, 6075},   {8192, 4, 11, 6075},   {8192, 4, 14, 6279},
    {8192, 4, 15, 6279},   {16384, 0, 8, 12576},  {16384, 0, 9, 12576},  {16384, 0, 10, 12864},
    {16384, 0, 11, 12864}, {16384, 0, 12, 13152}, {16384, 0, 13, 13152}, {16384, 0, 14, 13296},
    {16384, 0, 15, 13296}, {16384, 1, 8, 12400},  {16384, 1, 9, 12400},  {16384, 1, 10, 12684},
    {16384, 1, 11, 12684}, {16384, 1, 12, 12968}, {16384, 1, 13, 12968}, {16384, 1, 14, 13110},
    {16384, 1, 15, 13110}, {16384, 2, 8, 12227},  {16384, 2, 9, 12227},  {16384, 2, 10, 12507},
    {16384, 2, 11, 12507}, {16384, 2, 12, 12787}, {16384, 2, 13, 12787}, {16384, 2, 14, 12927},
    {16384, 2, 15, 12927}, {16384, 3, 8, 12052},  {16384, 3, 9, 12052},  {16384, 3, 10, 12328},
    {16384, 3, 11, 12328}, {16384, 3, 12, 12604}, {16384, 3, 13, 12604}, {16384, 3, 14, 12742},
    {16384, 3, 15, 12742}, {16384, 4, 8, 11878},  {16384, 4, 9, 11878},  {16384, 4, 10, 12150},
    {16384, 4, 11, 12150}, {16384, 4, 12, 12422}, {16384, 4, 13, 12422}, {16384, 4, 14, 12558},
    {16384, 4, 15, 12558}, {32768, 0, 8, 25152},  {32768, 0, 10, 25728}, {32768, 0, 12, 26304},
    {32768, 0, 14, 26592}, {32768, 1, 8, 24800},  {32768, 1, 10, 25368}, {32768, 1, 12, 25936},
    {32768, 1, 14, 26220}, {32768, 2, 8, 24454},  {32768, 2, 10, 25014}, {32768, 2, 12, 25574},
    {32768, 2, 14, 25854}, {32768, 3, 8, 24104},  {32768, 3, 10, 24656}, {32768, 3, 12, 25208},
    {32768, 3, 14, 25484}, {32768, 4, 8, 23756},  {32768, 4, 10, 24300}, {32768, 4, 12, 24844},
    {32768, 4, 14, 25116},
};

SubframeShape shape_of(const Count& c) {
    SubframeShape s;
    s.fft_size = c.fft;
    s.reduced_carriers = c.cred;
    s.pattern = static_cast<config::PilotPattern>(c.pattern);
    s.num_symbols = 10;
    s.sbs_first = true;
    s.sbs_last = true;
    return s;
}

// Every data symbol has the same number of data cells (the additional
// continual pilots fill in for the scattered pilots, 8.1.4.1).
TEST(SymbolLayoutTest, DataSymbolsMatchTables73And74) {
    for (const Count& c : kDataCells) {
        const SubframeShape s = shape_of(c);
        for (size_t l = 1; l < 9; ++l) {
            SymbolLayout lay;
            ASSERT_TRUE(symbol_layout(s, l, &lay));
            EXPECT_FALSE(lay.boundary);
            EXPECT_EQ(lay.data.size(), c.cells)
                << c.fft << " Cred " << c.cred << " pattern " << c.pattern << " l " << l;
        }
    }
}

TEST(SymbolLayoutTest, BoundarySymbolsMatchTables75And76) {
    for (const Count& c : kBoundaryCells) {
        const SubframeShape s = shape_of(c);
        for (size_t l : {size_t{0}, size_t{9}}) {
            SymbolLayout lay;
            ASSERT_TRUE(symbol_layout(s, l, &lay));
            EXPECT_TRUE(lay.boundary);
            EXPECT_EQ(lay.data.size(), c.cells)
                << c.fft << " Cred " << c.cred << " pattern " << c.pattern << " l " << l;
        }
    }
}

// 8.1.3.1: k mod (Dx Dy) = Dx (l mod Dy), l counted from the Subframe's
// first symbol (an SBS here); 8.1.7.1: every k mod Dx = 0 in an SBS; edge
// pilots at 0 and NoC - 1. SP6_4, 8K, Cred 0 (NoC 6913).
TEST(SymbolLayoutTest, ScatteredAndBoundaryPilotPositions) {
    SubframeShape s;
    s.pattern = config::PilotPattern::SP6_4;
    s.num_symbols = 6;
    s.sbs_first = true;
    auto is_pilot = [](const SymbolLayout& lay, uint32_t k) {
        return std::binary_search(lay.pilots.begin(), lay.pilots.end(), k);
    };
    SymbolLayout lay;
    ASSERT_TRUE(symbol_layout(s, 0, &lay));
    for (uint32_t k = 0; k < 6913; k += 6) {
        EXPECT_TRUE(is_pilot(lay, k)) << k;
    }
    for (size_t l = 1; l < 6; ++l) {
        ASSERT_TRUE(symbol_layout(s, l, &lay));
        const auto offset = static_cast<uint32_t>(6 * (l % 4));
        for (uint32_t k = offset; k < 6913; k += 24) {
            EXPECT_TRUE(is_pilot(lay, k)) << "l " << l << " k " << k;
        }
        // Dx further on is a scattered pilot only in another symbol: at most
        // the few continual pilots that fall there.
        size_t next = 0;
        for (uint32_t k = offset + 6; k + 1 < 6913; k += 24) {
            next += is_pilot(lay, k);
        }
        EXPECT_LT(next, 10u) << "l " << l;
        EXPECT_TRUE(is_pilot(lay, 0));
        EXPECT_TRUE(is_pilot(lay, 6912));
    }
}

// Pilot value 2 A (1/2 - r_k): the inverse is (1 - 2 r_k) / A, with A from
// Table 9.16 for boundary and edge pilots.
TEST(SymbolLayoutTest, PilotInverseFollowsReferenceSequence) {
    SubframeShape s;
    s.pattern = config::PilotPattern::SP12_4;
    s.reduced_carriers = 3;
    s.scattered_pilot_boost = 1;
    s.num_symbols = 3;
    s.sbs_first = true;
    SymbolLayout lay;
    ASSERT_TRUE(symbol_layout(s, 0, &lay));
    double db = 0;
    ASSERT_TRUE(scattered_pilot_power_db(s.pattern, 1, &db));
    const double inv_a = std::pow(10.0, -db / 20.0);
    const std::vector<uint8_t> r = pilot_reference_sequence(6625);
    size_t checked = 0;
    for (size_t i = 0; i < lay.pilots.size(); ++i) {
        const uint32_t k = lay.pilots[i];
        if (k % 12 != 0) {
            continue;  // continual pilots: covered by the pilot extractor's tests
        }
        const double got = std::real(to_complex_float(lay.pilot_inverse[i]));
        EXPECT_NEAR(got, (1.0 - 2.0 * r[k]) * inv_a, 1e-3) << k;
        checked++;
    }
    EXPECT_GT(checked, 500u);
}

// 7.2.6.4: floor(n/2) nulls at the low edge, ceil(n/2) at the high edge.
TEST(SymbolLayoutTest, BoundaryNullCellsSplitAcrossTheBand) {
    SubframeShape s;
    s.pattern = config::PilotPattern::SP12_4;
    s.reduced_carriers = 3;
    s.scattered_pilot_boost = 1;
    s.num_symbols = 189;
    s.sbs_first = true;
    s.sbs_last = true;
    s.sbs_null_cells = 747;
    SymbolLayout lay;
    ASSERT_TRUE(symbol_layout(s, 188, &lay));
    EXPECT_EQ(lay.null_low, 373u);
    EXPECT_EQ(lay.null_high, 374u);
    EXPECT_EQ(lay.num_active(), 6026u - 747u);
    ASSERT_TRUE(symbol_layout(s, 1, &lay));
    EXPECT_EQ(lay.null_low + lay.null_high, 0u);
}

TEST(SymbolLayoutTest, RejectsShapesOutsideTheSpec) {
    SubframeShape s;
    s.num_symbols = 4;
    SymbolLayout lay;
    EXPECT_FALSE(symbol_layout(s, 4, &lay));
    s.fft_size = 32768;
    s.pattern = config::PilotPattern::SP4_2;  // N/A at 32K (Table 8.3)
    EXPECT_FALSE(symbol_layout(s, 0, &lay));
    s = SubframeShape{};
    s.num_symbols = 4;
    s.reduced_carriers = 5;
    EXPECT_FALSE(symbol_layout(s, 0, &lay));
    s.reduced_carriers = 0;
    s.scattered_pilot_boost = 5;
    EXPECT_FALSE(symbol_layout(s, 0, &lay));
    s.scattered_pilot_boost = 0;
    s.sbs_first = true;
    s.sbs_null_cells = 7000;
    EXPECT_FALSE(symbol_layout(s, 0, &lay));
}

}  // namespace
}  // namespace ofdm
}  // namespace atsc3
