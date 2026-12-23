// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// test_alp_demux.cc — Unit tests for lib/framing/alp_demux.h
//
// Packets are built field by field from the A/330 syntax tables (Bits
// writes each field MSB first, as uimsbf/bslbf). Header values for TS
// encapsulation come from the Annex B worked examples, and one packet is
// an off-air ALP packet whose IPv4 header checks it independently.

#include "alp_demux.h"

#include <cstdint>
#include <gtest/gtest.h>
#include <string>
#include <vector>

namespace atsc3 {
namespace framing {
namespace {

using Bytes = std::vector<uint8_t>;

class Bits {
public:
    void put(uint32_t value, int width) {
        for (int i = width - 1; i >= 0; --i) {
            if (nbits_ % 8 == 0) {
                out_.push_back(0);
            }
            if ((value >> i) & 1u) {
                out_.back() |= static_cast<uint8_t>(0x80u >> (nbits_ % 8));
            }
            ++nbits_;
        }
    }
    void put(const Bytes& bytes) {
        for (uint8_t b : bytes) {
            put(b, 8);
        }
    }
    Bytes bytes() const {
        EXPECT_EQ(nbits_ % 8, 0);
        return out_;
    }

private:
    Bytes out_;
    int nbits_ = 0;
};

constexpr uint32_t kIpv4 = 0, kReserved1 = 1, kCompressed = 2, kSignaling = 4, kTypeExt = 6,
                   kTs = 7;

// signaling_information_hdr() with the LMT values of Table 7.1
const Bytes kLmtHeader = {0x01, 0xFF, 0xFF, 0x07, 0x0F};

struct Options {
    bool hm = false;
    bool sif = false;
    uint8_t sid = 0;
    bool hef = false;
    Bytes extension;  // extension_byte()s, with extension_type 0xF0
    Bytes signaling = kLmtHeader;
    uint16_t extended_type = 0x1234;
};

// Signaling / type extension header, then the Extension Header (5.2, 5.3,
// Table 5.7).
void put_trailing_headers(Bits* b, uint32_t type, const Options& o) {
    if (type == kSignaling) {
        b->put(o.signaling);
    } else if (type == kTypeExt) {
        b->put(o.extended_type, 16);
    }
    if (o.sif) {
        b->put(o.sid, 8);
    }
    if (o.hef) {
        b->put(0xF0, 8);
        b->put(static_cast<uint32_t>(o.extension.size() - 1), 8);
        b->put(o.extension);
    }
}

// Table 5.1 with PC = 0, Table 5.4.
Bytes single(uint32_t type, const Bytes& payload, const Options& o = {}) {
    Bits b;
    const uint32_t len = static_cast<uint32_t>(payload.size());
    b.put(type, 3);
    b.put(0, 1);
    b.put(o.hm, 1);
    b.put(len & 0x7FF, 11);
    if (o.hm) {
        b.put(len >> 11, 5);
        b.put(1, 1);  // reserved
        b.put(o.sif, 1);
        b.put(o.hef, 1);
    }
    put_trailing_headers(&b, type, o);
    b.put(payload);
    return b.bytes();
}

// Table 5.1 with PC = 1, S/C = 0, Table 5.5.
Bytes segment(uint32_t type, uint32_t sn, bool lsi, const Bytes& payload, const Options& o = {}) {
    Bits b;
    b.put(type, 3);
    b.put(1, 1);
    b.put(0, 1);
    b.put(static_cast<uint32_t>(payload.size()), 11);
    b.put(sn, 5);
    b.put(lsi, 1);
    b.put(o.sif, 1);
    b.put(o.hef, 1);
    put_trailing_headers(&b, type, o);
    b.put(payload);
    return b.bytes();
}

// Table 5.1 with PC = 1, S/C = 1, Table 5.6.
Bytes concatenation(uint32_t type, const std::vector<Bytes>& packets, const Options& o = {}) {
    Bits b;
    uint32_t total = 0;
    for (const Bytes& p : packets) {
        total += static_cast<uint32_t>(p.size());
    }
    const uint32_t count = static_cast<uint32_t>(packets.size()) - 2;
    b.put(type, 3);
    b.put(1, 1);
    b.put(1, 1);
    b.put(total & 0x7FF, 11);
    b.put(total >> 11, 4);
    b.put(count, 3);
    b.put(o.sif, 1);
    for (uint32_t i = 0; i < count + 1; ++i) {
        b.put(static_cast<uint32_t>(packets[i].size()), 12);
    }
    if ((count & 1) == 0) {
        b.put(0, 4);  // stuffing_bits
    }
    put_trailing_headers(&b, type, Options{false, o.sif, o.sid, false, {}, o.signaling});
    for (const Bytes& p : packets) {
        b.put(p);
    }
    return b.bytes();
}

// Table 5.17.
Bytes ts_header(uint32_t numts, bool ahf, bool hdm = false, uint32_t dnp = 0) {
    Bits b;
    b.put(kTs, 3);
    b.put(numts & 0x0F, 4);
    b.put(ahf, 1);
    if (ahf) {
        b.put(hdm, 1);
        b.put(dnp, 7);
    }
    return b.bytes();
}

Bytes pattern(size_t n, uint8_t seed) {
    Bytes v(n);
    for (size_t i = 0; i < n; ++i) {
        v[i] = static_cast<uint8_t>(seed + 31 * i + (i >> 8));
    }
    return v;
}

Bytes join(const std::vector<Bytes>& parts) {
    Bytes out;
    for (const Bytes& p : parts) {
        out.insert(out.end(), p.begin(), p.end());
    }
    return out;
}

// A 188-byte TS packet with the given 3 header bytes after the SYNC byte.
Bytes ts_packet(uint8_t h1, uint8_t h2, uint8_t h3, uint8_t seed) {
    Bytes p = {0x47, h1, h2, h3};
    Bytes body = pattern(184, seed);
    p.insert(p.end(), body.begin(), body.end());
    return p;
}

struct Capture {
    std::vector<Bytes> ip, signaling, ts;
    std::vector<uint8_t> plp;

    void attach(AlpDemux* d) {
        d->set_ip_callback([this](uint8_t plp_id, const uint8_t* p, size_t n) {
            ip.emplace_back(p, p + n);
            plp.push_back(plp_id);
        });
        d->set_signaling_callback(
            [this](uint8_t, const uint8_t* p, size_t n) { signaling.emplace_back(p, p + n); });
        d->set_ts_callback(
            [this](uint8_t, const uint8_t* p, size_t n) { ts.emplace_back(p, p + n); });
    }
};

// An ALP packet received on ch33 (2026-12-13 capture, PLP 16): PC 0,
// HM 0, length 144, carrying one IPv4/UDP datagram.
const Bytes kOffAirPacket = {
    0x00, 0x90, 0x45, 0x00, 0x00, 0x90, 0x3d, 0x81, 0x40, 0x00, 0x01, 0x11, 0xcf, 0x1e, 0xac,
    0x12, 0x81, 0x14, 0xef, 0x42, 0x50, 0x54, 0xdd, 0x27, 0x17, 0xae, 0x00, 0x7c, 0x93, 0x46,
    0x43, 0x00, 0x10, 0x20, 0xc9, 0x02, 0x4b, 0x00, 0x01, 0x00, 0x86, 0x01, 0x03, 0xe8, 0x14,
    0x01, 0x3f, 0x00, 0x0f, 0x00, 0xc9, 0x02, 0x4b, 0x00, 0x01, 0x00, 0x86, 0x00, 0x69, 0xd1,
    0x8f, 0x6f, 0xcf, 0xbb, 0xac, 0xf8, 0x04, 0x07, 0xd2, 0x7b, 0x00, 0x48, 0x40, 0xc9, 0x02,
    0x4b, 0x00, 0x01, 0x00, 0x86, 0xf0, 0x00, 0x40, 0x43, 0x79, 0xa6, 0xab, 0xd0, 0xd3, 0xc3,
    0xc0, 0x53, 0x45, 0x14, 0xe2, 0xf0, 0xd0, 0x8d, 0x40, 0x74, 0xf6, 0x9b, 0xa5, 0xe3, 0x53,
    0xf8, 0x43, 0xeb, 0x00, 0x00, 0xb5, 0x6e, 0xe5, 0xdb, 0xd7, 0xf0, 0x61, 0xc5, 0x8f, 0x26,
    0x5c, 0xd9, 0xf4, 0x69, 0xd5, 0xaf, 0x66, 0xdf, 0x1e, 0x7d, 0x7b, 0xf9, 0xf7, 0xf7, 0xf0,
    0x00, 0x41, 0x03, 0x08, 0x14, 0x30, 0x70, 0x75, 0x60, 0xd0, 0x1f};

//==============================================================================
// Header parsing
//==============================================================================

TEST(AlpHeaderTest, AnnexBTsHeaders) {
    AlpHeader h;
    // B.2: packet_type 111, NUMTS 1000, AHF 0; payload 187 x 8 = 1496 bytes
    const Bytes b21 = {0xF0};
    ASSERT_EQ(parse_alp_header(b21.data(), b21.size(), &h), AlpParse::kOk);
    EXPECT_EQ(h.num_ts, 8);
    EXPECT_EQ(h.header_bytes, 1u);
    EXPECT_EQ(h.length, 1496u);

    // B.2.1: NUMTS 0110, AHF 1, HDM 0, DNP 0000010; ALP packet 1124 bytes
    const Bytes b22 = {0xED, 0x02};
    ASSERT_EQ(parse_alp_header(b22.data(), b22.size(), &h), AlpParse::kOk);
    EXPECT_EQ(h.num_ts, 6);
    EXPECT_FALSE(h.header_deletion);
    EXPECT_EQ(h.deleted_null_packets, 2);
    EXPECT_EQ(h.header_bytes + h.length, 1124u);

    // B.2.2: NUMTS 1000, AHF 1, HDM 1, DNP 0; payload 3 + 184 x 8 = 1475
    const Bytes b24 = {0xF1, 0x80};
    ASSERT_EQ(parse_alp_header(b24.data(), b24.size(), &h), AlpParse::kOk);
    EXPECT_EQ(h.num_ts, 8);
    EXPECT_TRUE(h.header_deletion);
    EXPECT_EQ(h.deleted_null_packets, 0);
    EXPECT_EQ(h.length, 1475u);
    EXPECT_EQ(h.header_bytes + h.length, 1477u);

    // Table 5.17: NUMTS 0 carries 16 packets
    const Bytes sixteen = ts_header(0, false);
    ASSERT_EQ(parse_alp_header(sixteen.data(), sixteen.size(), &h), AlpParse::kOk);
    EXPECT_EQ(h.num_ts, 16);
}

TEST(AlpHeaderTest, HeaderLengthsFollowTable53) {
    AlpHeader h;
    Bytes p = single(kIpv4, pattern(10, 1));
    ASSERT_EQ(parse_alp_header(p.data(), p.size(), &h), AlpParse::kOk);
    EXPECT_EQ(h.header_bytes, 2u);
    EXPECT_EQ(h.length, 10u);

    Options hm;
    hm.hm = true;
    p = single(kIpv4, pattern(10, 1), hm);
    ASSERT_EQ(parse_alp_header(p.data(), p.size(), &h), AlpParse::kOk);
    EXPECT_EQ(h.header_bytes, 3u);

    p = segment(kIpv4, 0, false, pattern(10, 1));
    ASSERT_EQ(parse_alp_header(p.data(), p.size(), &h), AlpParse::kOk);
    EXPECT_EQ(h.header_bytes, 3u);

    for (uint32_t count = 0; count <= 7; ++count) {
        std::vector<Bytes> packets(count + 2, pattern(5, 2));
        p = concatenation(kIpv4, packets);
        ASSERT_EQ(parse_alp_header(p.data(), p.size(), &h), AlpParse::kOk) << count;
        // 3 + ceil((count + 1) x 1.5)
        EXPECT_EQ(h.header_bytes, 3u + (3 * (count + 1) + 1) / 2) << count;
        EXPECT_EQ(h.length, 5u * (count + 2)) << count;
    }
}

TEST(AlpHeaderTest, IncompleteHeaderNeedsMore) {
    Options o;
    o.hm = true;
    o.sif = true;
    o.hef = true;
    o.extension = pattern(4, 3);
    const Bytes p = single(kSignaling, pattern(10, 1), o);
    const size_t header = 3 + 5 + 1 + 2 + 4;
    AlpHeader h;
    for (size_t n = 0; n < header; ++n) {
        EXPECT_EQ(parse_alp_header(p.data(), n, &h), AlpParse::kNeedMore) << n;
    }
    ASSERT_EQ(parse_alp_header(p.data(), header, &h), AlpParse::kOk);
    EXPECT_EQ(h.header_bytes, header);
}

//==============================================================================
// Single packets
//==============================================================================

TEST(AlpDemuxTest, OffAirIpv4Packet) {
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    EXPECT_EQ(demux.process(16, kOffAirPacket.data(), kOffAirPacket.size()), 1u);

    ASSERT_EQ(c.ip.size(), 1u);
    const Bytes& ip = c.ip[0];
    ASSERT_EQ(ip.size(), 144u);
    EXPECT_EQ(ip[0], 0x45);
    EXPECT_EQ((ip[2] << 8) | ip[3], 144);  // IPv4 total length
    uint32_t sum = 0;                      // RFC 791 header checksum
    for (size_t i = 0; i < 20; i += 2) {
        sum += static_cast<uint32_t>((ip[i] << 8) | ip[i + 1]);
    }
    while (sum >> 16) {
        sum = (sum & 0xFFFF) + (sum >> 16);
    }
    EXPECT_EQ(sum, 0xFFFFu);
    EXPECT_EQ(ip[9], 17);                         // UDP
    EXPECT_EQ((ip[24] << 8) | ip[25], 144 - 20);  // UDP length
    EXPECT_EQ(c.plp[0], 16);
    EXPECT_EQ(demux.get_stats().ipv4_packets, 1u);
}

TEST(AlpDemuxTest, SinglePacketLengthUsesAll11Bits) {
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    const std::vector<size_t> sizes = {1, 127, 128, 255, 256, 1500, 2047};
    std::vector<Bytes> packets;
    Bytes stream;
    for (size_t i = 0; i < sizes.size(); ++i) {
        packets.push_back(pattern(sizes[i], static_cast<uint8_t>(i)));
        const Bytes alp = single(kIpv4, packets.back());
        stream.insert(stream.end(), alp.begin(), alp.end());
    }
    EXPECT_EQ(demux.process(0, stream.data(), stream.size()), sizes.size());
    EXPECT_EQ(c.ip, packets);
}

TEST(AlpDemuxTest, LongSinglePacketUsesLengthMsb) {
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    Options hm;
    hm.hm = true;
    const std::vector<Bytes> packets = {pattern(2048, 1), pattern(40000, 2), pattern(65535, 3),
                                        pattern(12, 4)};
    Bytes stream;
    for (const Bytes& p : packets) {
        const Bytes alp = single(kIpv4, p, hm);
        stream.insert(stream.end(), alp.begin(), alp.end());
    }
    EXPECT_EQ(demux.process(0, stream.data(), stream.size()), packets.size());
    EXPECT_EQ(c.ip, packets);
}

TEST(AlpDemuxTest, ExtensionHeaderIsSkipped) {
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    Options o;
    o.hm = true;
    o.sif = true;
    o.sid = 0x5A;
    o.hef = true;
    o.extension = pattern(3, 9);
    const Bytes a = pattern(100, 1), b = pattern(7, 2);
    const Bytes stream = join({single(kIpv4, a, o), single(kIpv4, b)});
    demux.process(0, stream.data(), stream.size());
    EXPECT_EQ(c.ip, (std::vector<Bytes>{a, b}));

    AlpHeader h;
    const Bytes p = single(kIpv4, a, o);
    ASSERT_EQ(parse_alp_header(p.data(), p.size(), &h), AlpParse::kOk);
    EXPECT_TRUE(h.sif);
    EXPECT_EQ(h.sid, 0x5A);
}

//==============================================================================
// Segmentation and concatenation
//==============================================================================

TEST(AlpDemuxTest, SegmentsReassemble) {
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    const Bytes whole = pattern(5000, 7);
    const Bytes s0(whole.begin(), whole.begin() + 2000),
        s1(whole.begin() + 2000, whole.begin() + 4000), s2(whole.begin() + 4000, whole.end());
    // Figure B.1.3: Seg_SN 0, 1, 2 with LSI on the last
    const Bytes stream = join(
        {segment(kIpv4, 0, false, s0), segment(kIpv4, 1, false, s1), segment(kIpv4, 2, true, s2)});
    EXPECT_EQ(demux.process(0, stream.data(), stream.size()), 3u);
    ASSERT_EQ(c.ip.size(), 1u);
    EXPECT_EQ(c.ip[0], whole);
    EXPECT_EQ(demux.get_stats().fragments_received, 3u);
    EXPECT_EQ(demux.get_stats().datagrams_reassembled, 1u);
    EXPECT_EQ(demux.get_stats().reassembly_errors, 0u);
}

TEST(AlpDemuxTest, MissingSegmentDropsThePacket) {
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    const Bytes next = pattern(30, 3);
    const Bytes stream = join({segment(kIpv4, 0, false, pattern(100, 1)),
                               segment(kIpv4, 2, true, pattern(100, 2)), single(kIpv4, next)});
    demux.process(0, stream.data(), stream.size());
    EXPECT_EQ(c.ip, (std::vector<Bytes>{next}));
    EXPECT_EQ(demux.get_stats().reassembly_errors, 1u);
}

TEST(AlpDemuxTest, PacketBetweenSegmentsAbandonsTheRun) {
    // 4.1.1.1: the segments of an input packet are transported consecutively
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    const Bytes between = pattern(30, 3);
    const Bytes stream = join({segment(kIpv4, 0, false, pattern(100, 1)), single(kIpv4, between),
                               segment(kIpv4, 1, true, pattern(100, 2))});
    demux.process(0, stream.data(), stream.size());
    EXPECT_EQ(c.ip, (std::vector<Bytes>{between}));
    EXPECT_EQ(demux.get_stats().reassembly_errors, 2u);  // abandoned, then an orphan
}

TEST(AlpDemuxTest, MaxDatagramSizeLimitsReassembly) {
    AlpDemuxConfig config;
    config.max_datagram_size = 4096;
    AlpDemux demux(config);
    Capture c;
    c.attach(&demux);
    const Bytes stream = join({segment(kIpv4, 0, false, pattern(2000, 1)),
                               segment(kIpv4, 1, false, pattern(2000, 2)),
                               segment(kIpv4, 2, true, pattern(1000, 3))});
    demux.process(0, stream.data(), stream.size());
    EXPECT_TRUE(c.ip.empty());
    EXPECT_GE(demux.get_stats().reassembly_errors, 1u);
}

TEST(AlpDemuxTest, ConcatenationSplitsComponents) {
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    const std::vector<std::vector<Bytes>> groups = {
        {pattern(10, 1), pattern(20, 2)},                       // count 0: one field + stuffing
        {pattern(1, 3), pattern(300, 4), pattern(17, 5)},       // count 1: two fields
        {pattern(1000, 6), pattern(1000, 7), pattern(500, 8)},  // length needs length_MSB
        {pattern(3, 1), pattern(4, 2), pattern(5, 3), pattern(6, 4), pattern(7, 5), pattern(8, 6),
         pattern(9, 7), pattern(10, 8), pattern(11, 9)},  // count 7
    };
    Bytes stream;
    std::vector<Bytes> expected;
    for (const auto& g : groups) {
        const Bytes alp = concatenation(kIpv4, g);
        stream.insert(stream.end(), alp.begin(), alp.end());
        expected.insert(expected.end(), g.begin(), g.end());
    }
    EXPECT_EQ(demux.process(0, stream.data(), stream.size()), groups.size());
    EXPECT_EQ(c.ip, expected);
    EXPECT_EQ(demux.get_stats().ipv4_packets, expected.size());
}

//==============================================================================
// Packet types
//==============================================================================

TEST(AlpDemuxTest, SignalingCarriesItsHeader) {
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    const Bytes table = pattern(10, 4), ip = pattern(20, 5);
    // 5.2: length counts the signaling table only, not its header
    const Bytes stream = join({single(kSignaling, table), single(kIpv4, ip)});
    EXPECT_EQ(demux.process(0, stream.data(), stream.size()), 2u);
    ASSERT_EQ(c.signaling.size(), 1u);
    EXPECT_EQ(c.signaling[0], join({kLmtHeader, table}));
    EXPECT_EQ(c.ip, (std::vector<Bytes>{ip}));
    EXPECT_EQ(demux.get_stats().signaling_packets, 1u);
}

TEST(AlpDemuxTest, TypeExtensionAndCompressedAreCountedNotDelivered) {
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    const Bytes ip = pattern(20, 5);
    const Bytes stream = join(
        {single(kTypeExt, pattern(40, 1)), single(kCompressed, pattern(30, 2)), single(kIpv4, ip)});
    EXPECT_EQ(demux.process(0, stream.data(), stream.size()), 3u);
    EXPECT_EQ(c.ip, (std::vector<Bytes>{ip}));
    EXPECT_EQ(demux.get_stats().extension_packets, 1u);
    EXPECT_EQ(demux.get_stats().compressed_packets, 1u);
}

TEST(AlpDemuxTest, ReservedTypeIsSkippedByLength) {
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    const Bytes ip = pattern(20, 5);
    const Bytes stream = join({single(kReserved1, pattern(40, 1)), single(kIpv4, ip)});
    demux.process(0, stream.data(), stream.size());
    EXPECT_EQ(c.ip, (std::vector<Bytes>{ip}));
    EXPECT_EQ(demux.get_stats().reserved_packets, 1u);
    EXPECT_EQ(demux.get_stats().header_errors, 0u);
}

//==============================================================================
// MPEG-2 TS (Section 5.4)
//==============================================================================

TEST(AlpDemuxTest, TsRestoresSyncByte) {
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    std::vector<Bytes> packets;
    Bytes alp = ts_header(8, false);
    for (int i = 0; i < 8; ++i) {
        packets.push_back(
            ts_packet(0x01, 0x00, static_cast<uint8_t>(0x10 | i), static_cast<uint8_t>(i)));
        alp.insert(alp.end(), packets.back().begin() + 1, packets.back().end());  // 5.4.2
    }
    EXPECT_EQ(demux.process(0, alp.data(), alp.size()), 1u);
    EXPECT_EQ(c.ts, packets);
}

TEST(AlpDemuxTest, TsReinsertsDeletedNullPackets) {
    // Figure B.2.3: two Null Packets regenerated ahead of six useful packets
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    std::vector<Bytes> packets;
    Bytes alp = ts_header(6, true, false, 2);
    for (int i = 0; i < 6; ++i) {
        packets.push_back(
            ts_packet(0x41, 0x00, static_cast<uint8_t>(0x10 | i), static_cast<uint8_t>(i)));
        alp.insert(alp.end(), packets.back().begin() + 1, packets.back().end());
    }
    demux.process(0, alp.data(), alp.size());
    ASSERT_EQ(c.ts.size(), 8u);
    for (int i = 0; i < 2; ++i) {
        ASSERT_EQ(c.ts[i].size(), 188u);
        EXPECT_EQ(c.ts[i][0], 0x47);
        EXPECT_EQ(((c.ts[i][1] & 0x1F) << 8) | c.ts[i][2], 0x1FFF);  // PID
        EXPECT_EQ(c.ts[i][1] & 0x40, 0);                             // PUSI
        EXPECT_EQ((c.ts[i][3] >> 4) & 0x03, 0x01);  // adaptation_field_control '01'
    }
    EXPECT_EQ(std::vector<Bytes>(c.ts.begin() + 2, c.ts.end()), packets);
    EXPECT_EQ(demux.get_stats().null_packets_inserted, 2u);
}

TEST(AlpDemuxTest, TsDnpZeroWithoutHeaderDeletionMeans128) {
    // 5.4.1: with HDM = 0, DNP = 0 indicates 128 deleted Null Packets
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    const Bytes useful = ts_packet(0x01, 0x00, 0x10, 1);
    Bytes alp = ts_header(1, true, false, 0);
    alp.insert(alp.end(), useful.begin() + 1, useful.end());
    demux.process(0, alp.data(), alp.size());
    ASSERT_EQ(c.ts.size(), 129u);
    EXPECT_EQ(c.ts.back(), useful);
}

TEST(AlpDemuxTest, TsHeaderDeletionRestoresHeaders) {
    // Figures B.2.4 and B.2.5: one 3-byte header, CC increased by one per
    // packet; the CC starts at 14 here so it wraps
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    std::vector<Bytes> packets;
    Bytes alp = ts_header(8, true, true, 0);
    for (int i = 0; i < 8; ++i) {
        const uint8_t cc = static_cast<uint8_t>((14 + i) & 0x0F);
        packets.push_back(
            ts_packet(0x40 | 0x01, 0x23, static_cast<uint8_t>(0x10 | cc), static_cast<uint8_t>(i)));
        const size_t skip = i == 0 ? 1 : 4;  // header kept on the first packet only
        alp.insert(alp.end(), packets.back().begin() + skip, packets.back().end());
    }
    ASSERT_EQ(alp.size(), 2u + 1475u);
    demux.process(0, alp.data(), alp.size());
    EXPECT_EQ(c.ts, packets);
    EXPECT_EQ(demux.get_stats().null_packets_inserted, 0u);
}

//==============================================================================
// Stream handling
//==============================================================================

Bytes mixed_stream(std::vector<Bytes>* ip, std::vector<Bytes>* sig, std::vector<Bytes>* ts) {
    Options ext;
    ext.hm = true;
    ext.sif = true;
    ext.sid = 3;
    ext.hef = true;
    ext.extension = pattern(5, 6);
    const Bytes a = pattern(300, 1), b = pattern(2500, 2), table = pattern(40, 3),
                whole = pattern(700, 4);
    const std::vector<Bytes> group = {pattern(9, 5), pattern(60, 6), pattern(2, 7)};
    *ip = {a, b, group[0], group[1], group[2], whole};
    *sig = {join({kLmtHeader, table})};
    *ts = {};
    Bytes ts_alp = ts_header(2, true, true, 0);
    for (int i = 0; i < 2; ++i) {
        ts->push_back(
            ts_packet(0x00, 0x44, static_cast<uint8_t>(0x10 | i), static_cast<uint8_t>(i)));
        ts_alp.insert(ts_alp.end(), ts->back().begin() + (i == 0 ? 1 : 4), ts->back().end());
    }
    return join({single(kIpv4, a), single(kIpv4, b, ext), concatenation(kIpv4, group),
                 single(kSignaling, table), ts_alp,
                 segment(kIpv4, 0, false, Bytes(whole.begin(), whole.begin() + 250)),
                 segment(kIpv4, 1, true, Bytes(whole.begin() + 250, whole.end()))});
}

TEST(AlpDemuxTest, PacketsSplitAcrossCalls) {
    std::vector<Bytes> ip, sig, ts;
    const Bytes stream = mixed_stream(&ip, &sig, &ts);

    {
        AlpDemux demux;
        Capture c;
        c.attach(&demux);
        size_t parsed = 0;
        for (uint8_t byte : stream) {
            parsed += demux.process(0, &byte, 1);
        }
        EXPECT_EQ(parsed, 7u);
        EXPECT_EQ(c.ip, ip);
        EXPECT_EQ(c.signaling, sig);
        EXPECT_EQ(c.ts, ts);
    }
    for (size_t cut = 1; cut < stream.size(); cut += 7) {
        AlpDemux demux;
        Capture c;
        c.attach(&demux);
        demux.process(0, stream.data(), cut);
        demux.process(0, stream.data() + cut, stream.size() - cut);
        ASSERT_EQ(c.ip, ip) << cut;
        ASSERT_EQ(c.signaling, sig) << cut;
        ASSERT_EQ(c.ts, ts) << cut;
    }
}

TEST(AlpDemuxTest, InvalidHeaderDropsInputUntilResync) {
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    // 5.1.1: a single packet with Base Header only never has length 0
    const Bytes zero = {0x00, 0x00};
    const Bytes ip = pattern(20, 5);
    const Bytes good = single(kIpv4, ip);
    const Bytes stream = join({zero, good});
    demux.process(0, stream.data(), stream.size());
    demux.process(0, good.data(), good.size());
    EXPECT_TRUE(c.ip.empty());
    EXPECT_EQ(demux.get_stats().header_errors, 1u);

    demux.resync();
    demux.process(0, good.data(), good.size());
    EXPECT_EQ(c.ip, (std::vector<Bytes>{ip}));
}

TEST(AlpDemuxTest, ForbiddenFieldValuesAreInvalid) {
    AlpHeader h;
    // 5.1.2.2: segment_sequence_number 0 is never the last segment
    const Bytes first_last = segment(kIpv4, 0, true, pattern(10, 1));
    EXPECT_EQ(parse_alp_header(first_last.data(), first_last.size(), &h), AlpParse::kInvalid);

    // 5.1.2.3: component lengths are never 0, and the last component is the
    // payload length less their sum
    Bytes concat = concatenation(kIpv4, {pattern(10, 1), pattern(10, 2)});
    EXPECT_EQ(parse_alp_header(concat.data(), concat.size(), &h), AlpParse::kOk);
    Bytes zero_component = concat;
    zero_component[3] = 0x00;
    zero_component[4] &= 0x0F;
    EXPECT_EQ(parse_alp_header(zero_component.data(), zero_component.size(), &h),
              AlpParse::kInvalid);
    Bytes too_long = concat;
    too_long[3] = 0x01;  // component_length 16 + 4 = 20 = the whole payload
    too_long[4] = (too_long[4] & 0x0F) | 0x40;
    EXPECT_EQ(parse_alp_header(too_long.data(), too_long.size(), &h), AlpParse::kInvalid);
}

TEST(AlpDemuxTest, ResyncDropsPartialPacket) {
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    const Bytes lost = single(kIpv4, pattern(100, 1));
    const Bytes ip = pattern(20, 5);
    const Bytes good = single(kIpv4, ip);
    demux.process(0, lost.data(), 50);
    demux.resync();
    demux.process(0, good.data(), good.size());
    EXPECT_EQ(c.ip, (std::vector<Bytes>{ip}));
    EXPECT_EQ(demux.get_stats().truncated_packets, 1u);
}

TEST(AlpDemuxTest, ResyncAbandonsSegmentRun) {
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    const Bytes s0 = segment(kIpv4, 0, false, pattern(100, 1));
    const Bytes s1 = segment(kIpv4, 1, true, pattern(100, 2));
    demux.process(0, s0.data(), s0.size());
    demux.resync();
    demux.process(0, s1.data(), s1.size());
    EXPECT_TRUE(c.ip.empty());
    EXPECT_EQ(demux.get_stats().reassembly_errors, 2u);
}

TEST(AlpDemuxTest, FlushDropsIncompletePacket) {
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    const Bytes p = single(kIpv4, pattern(100, 1));
    demux.process(0, p.data(), p.size() - 1);
    demux.flush();
    demux.process(0, p.data(), p.size());
    ASSERT_EQ(c.ip.size(), 1u);
    EXPECT_EQ(demux.get_stats().truncated_packets, 1u);
}

//==============================================================================
// Interface
//==============================================================================

TEST(AlpDemuxTest, DefaultConfig) {
    AlpDemux demux;
    EXPECT_EQ(demux.get_config().max_datagram_size, 65535u);
}

TEST(AlpDemuxTest, HandleNullInput) {
    AlpDemux demux;
    EXPECT_EQ(demux.process(0, nullptr, 100), 0u);
    EXPECT_EQ(demux.get_stats().packets_received, 0u);
}

TEST(AlpDemuxTest, PlpIdPassthrough) {
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    const Bytes p = single(kIpv4, pattern(4, 1));
    demux.process(42, p.data(), p.size());
    ASSERT_EQ(c.plp.size(), 1u);
    EXPECT_EQ(c.plp[0], 42);
}

TEST(AlpDemuxTest, NoCallbackSet) {
    AlpDemux demux;
    const Bytes p = join({single(kIpv4, pattern(4, 1)), single(kSignaling, pattern(4, 2))});
    EXPECT_EQ(demux.process(0, p.data(), p.size()), 2u);
    EXPECT_EQ(demux.get_stats().ipv4_packets, 1u);
    EXPECT_EQ(demux.get_stats().signaling_packets, 1u);
}

TEST(AlpDemuxTest, ResetClearsStateAndStats) {
    AlpDemux demux;
    Capture c;
    c.attach(&demux);
    const Bytes p = single(kIpv4, pattern(40, 1));
    demux.process(0, p.data(), p.size());
    demux.process(0, p.data(), 10);
    demux.reset();
    EXPECT_EQ(demux.get_stats().packets_received, 0u);
    EXPECT_EQ(demux.get_stats().truncated_packets, 0u);
    demux.process(0, p.data(), p.size());
    EXPECT_EQ(c.ip.size(), 2u);
    EXPECT_EQ(demux.get_stats().packets_received, 1u);
}

}  // namespace
}  // namespace framing
}  // namespace atsc3
