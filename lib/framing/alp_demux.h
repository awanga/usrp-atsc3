// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga

#pragma once

// ALP demultiplexer: ATSC A/330 Section 5 packet decapsulation.
//
// Input is one PLP's ALP byte stream, the Baseband Packet payloads in
// order (BbpDepacketizer output). ALP has no sync marker: the stream must
// start at an ALP packet, and after a lost Baseband Packet the caller
// re-aligns it with resync() at the next packet start the BBP pointer
// gives. An invalid header (a forbidden zero length, a concatenation
// whose component lengths exceed its payload, a first segment marked
// last) means alignment is lost: input is dropped until resync().
//
// Output, per packet_type (Table 5.2):
//   000 IPv4               whole packets, reassembled from segments and
//                          split from concatenations, to the IP callback
//   010 compressed IP      counted only: ROHC decompression (Section 6)
//                          is not implemented
//   100 link layer signaling  to the signaling callback as the 5-byte
//                          signaling_information_hdr() (Table 5.11)
//                          followed by the signaling table
//   110 type extension     counted only (every extended_type is reserved)
//   111 MPEG-2 TS          188-byte TS packets with the SYNC byte and
//                          deleted headers restored and deleted Null
//                          Packets re-inserted (Section 5.4)
//   reserved               skipped by their length field
//
// AXI4-S: TDATA=uint8 (ALP byte stream) TVALID TREADY TUSER(resync)
//         Output: whole input packets via callback

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace atsc3 {
namespace framing {

// packet_type, A/330 Table 5.2
enum class AlpPacketType : uint8_t {
    IPV4 = 0,
    RESERVED_1 = 1,
    COMPRESSED = 2,
    RESERVED_3 = 3,
    SIGNALING = 4,
    RESERVED_5 = 5,
    EXTENSION = 6,
    MPEG2_TS = 7
};

constexpr size_t kAlpSignalingHeaderBytes = 5;  // Table 5.11
constexpr size_t kAlpMaxComponents = 9;         // concatenation, count = 7
constexpr size_t kTsPacketBytes = 188;

// A parsed ALP packet header: Tables 5.1 and 5.4-5.9, 5.11, 5.15, 5.17.
struct AlpHeader {
    AlpPacketType packet_type = AlpPacketType::IPV4;
    bool payload_configuration = false;  // PC: 1 = segment or concatenation
    bool header_mode = false;            // HM (PC = 0): Additional Header present
    bool concatenation = false;          // S/C (PC = 1): 0 segment, 1 concatenation
    uint32_t length = 0;                 // payload bytes, after every header

    uint8_t segment_sequence_number = 0;
    bool last_segment = false;

    uint8_t num_components = 0;                                  // concatenation: count + 2
    std::array<uint16_t, kAlpMaxComponents> component_length{};  // last one derived

    bool sif = false;  // sub_stream_identification() present
    uint8_t sid = 0;
    bool hef = false;  // header_extension() present, skipped

    std::array<uint8_t, kAlpSignalingHeaderBytes> signaling_header{};  // packet_type 100
    uint16_t extended_type = 0;                                        // packet_type 110

    // MPEG-2 TS (packet_type 111)
    uint8_t num_ts = 0;  // NUMTS, 0 read as 16
    bool header_deletion = false;
    uint8_t deleted_null_packets = 0;  // DNP as a count (0..128)

    size_t header_bytes = 0;  // every header byte before the payload
};

enum class AlpParse { kNeedMore, kOk, kInvalid };

// Parses the header at data[0..avail). kNeedMore: the header runs past
// avail. kInvalid: a field value A/330 forbids (see the file comment).
AlpParse parse_alp_header(const uint8_t* data, size_t avail, AlpHeader* header);

struct AlpStats {
    uint64_t packets_received = 0;       // ALP packets parsed
    uint64_t ipv4_packets = 0;           // IPv4 packets delivered
    uint64_t compressed_packets = 0;     // compressed IP packets (not delivered)
    uint64_t signaling_packets = 0;      // signaling tables delivered
    uint64_t extension_packets = 0;      // type extension packets (not delivered)
    uint64_t reserved_packets = 0;       // reserved packet_type, skipped
    uint64_t ts_packets = 0;             // TS packets delivered, Null Packets included
    uint64_t null_packets_inserted = 0;  // of ts_packets, re-inserted Null Packets
    uint64_t fragments_received = 0;     // segments accepted
    uint64_t datagrams_reassembled = 0;  // input packets rebuilt from segments
    uint64_t reassembly_errors = 0;      // segment runs abandoned
    uint64_t header_errors = 0;          // invalid headers (alignment lost)
    uint64_t truncated_packets = 0;      // partial packets dropped at resync()/flush()
};

struct AlpDemuxConfig {
    // Largest input packet rebuilt from segments (the IPv4 maximum).
    size_t max_datagram_size = 65535;
};

using IpDatagramCallback = std::function<void(uint8_t plp_id, const uint8_t* data, size_t len)>;
using SignalingCallback = std::function<void(uint8_t plp_id, const uint8_t* data, size_t len)>;
using TsPacketCallback = std::function<void(uint8_t plp_id, const uint8_t* data, size_t len)>;

class AlpDemux {
public:
    explicit AlpDemux(const AlpDemuxConfig& config = AlpDemuxConfig());
    ~AlpDemux();

    // Consumes len bytes of plp_id's ALP stream; a packet may span calls.
    // Returns the number of ALP packets completed.
    size_t process(uint8_t plp_id, const uint8_t* data, size_t len);

    // The next byte given to process() starts an ALP packet: drops any
    // partial packet or segment run and leaves the lost state.
    void resync();

    void set_ip_callback(IpDatagramCallback callback);
    void set_signaling_callback(SignalingCallback callback);
    void set_ts_callback(TsPacketCallback callback);

    const AlpStats& get_stats() const {
        return stats_;
    }
    void reset_stats();

    // resync() and reset_stats().
    void reset();

    // End of stream: drops any partial packet or segment run.
    void flush();

    const AlpDemuxConfig& get_config() const {
        return config_;
    }

private:
    void handle_packet(const uint8_t* packet, const AlpHeader& header);
    void handle_segment(const AlpHeader& header, const uint8_t* payload);
    void deliver(AlpPacketType type, const uint8_t* signaling_header, const uint8_t* data,
                 size_t len);
    void deliver_ts(const AlpHeader& header, const uint8_t* payload);
    void abandon_segments();
    void lose_alignment();

    AlpDemuxConfig config_;
    AlpStats stats_;

    IpDatagramCallback ip_callback_;
    SignalingCallback signaling_callback_;
    TsPacketCallback ts_callback_;

    uint8_t plp_id_ = 0;
    bool lost_ = false;
    std::vector<uint8_t> carry_;  // start of a packet that spans process() calls

    // A/330 4.1.1.1: the segments of one input packet are consecutive,
    // so one run is open at a time.
    bool reassembling_ = false;
    AlpPacketType segment_type_ = AlpPacketType::IPV4;
    uint8_t next_segment_ = 0;
    std::array<uint8_t, kAlpSignalingHeaderBytes> segment_signaling_header_{};
    std::vector<uint8_t> reassembly_;

    std::vector<uint8_t> signaling_;  // signaling header + table, for the callback
    std::array<uint8_t, kTsPacketBytes> ts_packet_{};
};

}  // namespace framing
}  // namespace atsc3
