// SPDX-License-Identifier: MPL-2.0
// SPDX-FileCopyrightText: 2026 Alfred Wanga
//
// alp_demux.cc — ATSC A/330 Section 5 ALP decapsulation

#include "alp_demux.h"

#include <algorithm>
#include <cstring>

namespace atsc3 {
namespace framing {

namespace {

// Base Header 2 + concatenation header 1 + ceil(8 * 12 / 8) + signaling
// header 5 + SID 1 + header_extension() 2 + 256.
constexpr size_t kMaxHeaderBytes = 2 + 1 + 12 + kAlpSignalingHeaderBytes + 1 + 2 + 256;
constexpr size_t kMaxPayloadBytes = 65535;  // length_MSB (5) : length (11), Table 5.4

constexpr size_t kTsHeaderBytes = 3;  // TS header after the SYNC byte
constexpr size_t kTsPayloadBytes = kTsPacketBytes - 1 - kTsHeaderBytes;
constexpr uint8_t kTsSync = 0x47;

uint16_t read12(const uint8_t* p, size_t index) {
    const size_t bit = index * 12;
    const uint8_t* q = p + bit / 8;
    return (bit % 8 == 0) ? static_cast<uint16_t>((q[0] << 4) | (q[1] >> 4))
                          : static_cast<uint16_t>(((q[0] & 0x0F) << 8) | q[1]);
}

}  // namespace

AlpParse parse_alp_header(const uint8_t* p, size_t avail, AlpHeader* out) {
    AlpHeader h;
    if (avail < 1) {
        return AlpParse::kNeedMore;
    }
    h.packet_type = static_cast<AlpPacketType>(p[0] >> 5);

    if (h.packet_type == AlpPacketType::MPEG2_TS) {  // Table 5.17
        const uint8_t numts = (p[0] >> 1) & 0x0F;
        h.num_ts = numts == 0 ? 16 : numts;
        h.header_bytes = 1;
        if (p[0] & 0x01) {  // AHF
            if (avail < 2) {
                return AlpParse::kNeedMore;
            }
            h.header_deletion = p[1] >> 7;
            const uint8_t dnp = p[1] & 0x7F;
            // With HDM = 0, DNP = 0 signals 128 deleted Null Packets.
            h.deleted_null_packets = (dnp == 0 && !h.header_deletion) ? 128 : dnp;
            h.header_bytes = 2;
        }
        h.length = h.header_deletion ? kTsHeaderBytes + kTsPayloadBytes * h.num_ts
                                     : (kTsPacketBytes - 1) * h.num_ts;
        *out = h;
        return AlpParse::kOk;
    }

    if (avail < 2) {
        return AlpParse::kNeedMore;
    }
    h.payload_configuration = (p[0] >> 4) & 0x01;
    const bool flag = (p[0] >> 3) & 0x01;
    h.length = static_cast<uint32_t>(((p[0] & 0x07) << 8) | p[1]);
    h.header_bytes = 2;

    if (!h.payload_configuration) {
        h.header_mode = flag;
        if (h.header_mode) {  // Table 5.4
            if (avail < 3) {
                return AlpParse::kNeedMore;
            }
            h.length |= static_cast<uint32_t>(p[2] >> 3) << 11;
            h.sif = (p[2] >> 1) & 0x01;
            h.hef = p[2] & 0x01;
            h.header_bytes = 3;
        }
        if (h.length == 0) {
            return AlpParse::kInvalid;
        }
    } else if (!flag) {  // segmentation, Table 5.5
        if (avail < 3) {
            return AlpParse::kNeedMore;
        }
        h.segment_sequence_number = p[2] >> 3;
        h.last_segment = (p[2] >> 2) & 0x01;
        h.sif = (p[2] >> 1) & 0x01;
        h.hef = p[2] & 0x01;
        h.header_bytes = 3;
        if (h.segment_sequence_number == 0 && h.last_segment) {
            return AlpParse::kInvalid;
        }
    } else {  // concatenation, Table 5.6
        h.concatenation = true;
        if (avail < 3) {
            return AlpParse::kNeedMore;
        }
        h.length |= static_cast<uint32_t>(p[2] >> 4) << 11;
        const size_t fields = ((p[2] >> 1) & 0x07) + 1;
        h.sif = p[2] & 0x01;
        const size_t field_bytes = (fields * 12 + 7) / 8;  // with the stuffing bits
        h.header_bytes = 3 + field_bytes;
        if (avail < h.header_bytes) {
            return AlpParse::kNeedMore;
        }
        uint32_t sum = 0;
        for (size_t i = 0; i < fields; ++i) {
            h.component_length[i] = read12(p + 3, i);
            if (h.component_length[i] == 0) {
                return AlpParse::kInvalid;
            }
            sum += h.component_length[i];
        }
        if (sum >= h.length) {  // the last component must hold at least a byte
            return AlpParse::kInvalid;
        }
        h.num_components = static_cast<uint8_t>(fields + 1);
        h.component_length[fields] = static_cast<uint16_t>(h.length - sum);
    }

    // Figures 5.6 and 5.7: the signaling / type extension header follows the
    // Additional Header, and the Extension Header follows it (5.2, 5.3).
    if (h.packet_type == AlpPacketType::SIGNALING) {
        if (avail < h.header_bytes + kAlpSignalingHeaderBytes) {
            return AlpParse::kNeedMore;
        }
        std::memcpy(h.signaling_header.data(), p + h.header_bytes, kAlpSignalingHeaderBytes);
        h.header_bytes += kAlpSignalingHeaderBytes;
    } else if (h.packet_type == AlpPacketType::EXTENSION) {
        if (avail < h.header_bytes + 2) {
            return AlpParse::kNeedMore;
        }
        h.extended_type = static_cast<uint16_t>((p[h.header_bytes] << 8) | p[h.header_bytes + 1]);
        h.header_bytes += 2;
    }
    if (h.sif) {  // Table 5.8
        if (avail < h.header_bytes + 1) {
            return AlpParse::kNeedMore;
        }
        h.sid = p[h.header_bytes];
        h.header_bytes += 1;
    }
    if (h.hef) {  // Table 5.9
        if (avail < h.header_bytes + 2) {
            return AlpParse::kNeedMore;
        }
        h.header_bytes += 2 + size_t{p[h.header_bytes + 1]} + 1;
        if (avail < h.header_bytes) {
            return AlpParse::kNeedMore;
        }
    }
    *out = h;
    return AlpParse::kOk;
}

AlpDemux::AlpDemux(const AlpDemuxConfig& config) : config_(config) {
    carry_.reserve(kMaxHeaderBytes + kMaxPayloadBytes);
    reassembly_.reserve(config_.max_datagram_size);
    signaling_.reserve(kAlpSignalingHeaderBytes +
                       std::max(config_.max_datagram_size, kMaxPayloadBytes));
}

AlpDemux::~AlpDemux() = default;

size_t AlpDemux::process(uint8_t plp_id, const uint8_t* data, size_t len) {
    if (data == nullptr) {
        return 0;
    }
    plp_id_ = plp_id;
    size_t parsed = 0;
    while (len > 0 && !lost_) {
        AlpHeader h;
        if (carry_.empty()) {
            const AlpParse r = parse_alp_header(data, len, &h);
            if (r == AlpParse::kInvalid) {
                lose_alignment();
                break;
            }
            if (r == AlpParse::kOk && h.header_bytes + h.length <= len) {
                handle_packet(data, h);
                ++parsed;
                data += h.header_bytes + h.length;
                len -= h.header_bytes + h.length;
                continue;
            }
            carry_.insert(carry_.end(), data, data + len);  // less than one packet
            break;
        }

        AlpParse r = parse_alp_header(carry_.data(), carry_.size(), &h);
        while (r == AlpParse::kNeedMore && len > 0) {
            carry_.push_back(*data++);
            --len;
            r = parse_alp_header(carry_.data(), carry_.size(), &h);
        }
        if (r == AlpParse::kNeedMore) {
            break;
        }
        if (r == AlpParse::kInvalid) {
            lose_alignment();
            break;
        }
        const size_t total = h.header_bytes + h.length;
        const size_t take = std::min(len, total - carry_.size());
        carry_.insert(carry_.end(), data, data + take);
        data += take;
        len -= take;
        if (carry_.size() < total) {
            break;
        }
        handle_packet(carry_.data(), h);
        ++parsed;
        carry_.clear();
    }
    return parsed;
}

void AlpDemux::handle_packet(const uint8_t* packet, const AlpHeader& h) {
    ++stats_.packets_received;
    const uint8_t* payload = packet + h.header_bytes;
    if (h.packet_type == AlpPacketType::MPEG2_TS) {
        abandon_segments();
        deliver_ts(h, payload);
        return;
    }
    if (h.payload_configuration && !h.concatenation) {
        handle_segment(h, payload);
        return;
    }
    abandon_segments();
    if (!h.concatenation) {
        deliver(h.packet_type, h.signaling_header.data(), payload, h.length);
        return;
    }
    for (size_t i = 0; i < h.num_components; ++i) {
        deliver(h.packet_type, h.signaling_header.data(), payload, h.component_length[i]);
        payload += h.component_length[i];
    }
}

void AlpDemux::handle_segment(const AlpHeader& h, const uint8_t* payload) {
    if (h.segment_sequence_number == 0) {
        abandon_segments();
        reassembling_ = true;
        segment_type_ = h.packet_type;
        segment_signaling_header_ = h.signaling_header;
        next_segment_ = 0;
        reassembly_.clear();
    } else if (!reassembling_ || h.segment_sequence_number != next_segment_ ||
               h.packet_type != segment_type_) {
        if (reassembling_) {
            abandon_segments();
        } else {
            ++stats_.reassembly_errors;  // a segment without its predecessors
        }
        return;
    }
    if (reassembly_.size() + h.length > config_.max_datagram_size) {
        abandon_segments();
        return;
    }
    reassembly_.insert(reassembly_.end(), payload, payload + h.length);
    ++stats_.fragments_received;
    ++next_segment_;
    if (h.last_segment) {
        reassembling_ = false;
        ++stats_.datagrams_reassembled;
        deliver(segment_type_, segment_signaling_header_.data(), reassembly_.data(),
                reassembly_.size());
    }
}

void AlpDemux::deliver(AlpPacketType type, const uint8_t* signaling_header, const uint8_t* data,
                       size_t len) {
    switch (type) {
        case AlpPacketType::IPV4:
            ++stats_.ipv4_packets;
            if (ip_callback_) {
                ip_callback_(plp_id_, data, len);
            }
            break;
        case AlpPacketType::COMPRESSED:
            ++stats_.compressed_packets;
            break;
        case AlpPacketType::SIGNALING:
            ++stats_.signaling_packets;
            if (signaling_callback_) {
                signaling_.assign(signaling_header, signaling_header + kAlpSignalingHeaderBytes);
                signaling_.insert(signaling_.end(), data, data + len);
                signaling_callback_(plp_id_, signaling_.data(), signaling_.size());
            }
            break;
        case AlpPacketType::EXTENSION:
            ++stats_.extension_packets;
            break;
        default:
            ++stats_.reserved_packets;
            break;
    }
}

void AlpDemux::deliver_ts(const AlpHeader& h, const uint8_t* payload) {
    // ISO/IEC 13818-1 2.4.3.3: a Null Packet has PID 0x1FFF, PUSI 0,
    // adaptation_field_control '01'; its CC and payload bytes are free.
    ts_packet_.fill(0xFF);
    ts_packet_[0] = kTsSync;
    ts_packet_[1] = 0x1F;
    ts_packet_[2] = 0xFF;
    ts_packet_[3] = 0x10;
    for (size_t i = 0; i < h.deleted_null_packets; ++i) {
        ++stats_.ts_packets;
        ++stats_.null_packets_inserted;
        if (ts_callback_) {
            ts_callback_(plp_id_, ts_packet_.data(), kTsPacketBytes);
        }
    }
    for (size_t i = 0; i < h.num_ts; ++i) {
        ts_packet_[0] = kTsSync;
        if (h.header_deletion) {
            // 5.4.4: the first packet's header, CC incremented per packet
            std::memcpy(&ts_packet_[1], payload, kTsHeaderBytes);
            ts_packet_[3] = static_cast<uint8_t>((payload[2] & 0xF0) | ((payload[2] + i) & 0x0F));
            std::memcpy(&ts_packet_[1 + kTsHeaderBytes],
                        payload + kTsHeaderBytes + kTsPayloadBytes * i, kTsPayloadBytes);
        } else {
            std::memcpy(&ts_packet_[1], payload + (kTsPacketBytes - 1) * i, kTsPacketBytes - 1);
        }
        ++stats_.ts_packets;
        if (ts_callback_) {
            ts_callback_(plp_id_, ts_packet_.data(), kTsPacketBytes);
        }
    }
}

void AlpDemux::abandon_segments() {
    if (reassembling_) {
        reassembling_ = false;
        ++stats_.reassembly_errors;
    }
}

void AlpDemux::lose_alignment() {
    ++stats_.header_errors;
    lost_ = true;
    carry_.clear();
    abandon_segments();
}

void AlpDemux::resync() {
    if (!carry_.empty()) {
        ++stats_.truncated_packets;
        carry_.clear();
    }
    abandon_segments();
    lost_ = false;
}

void AlpDemux::flush() {
    resync();
}

void AlpDemux::reset() {
    resync();
    reset_stats();
}

void AlpDemux::reset_stats() {
    stats_ = AlpStats();
}

void AlpDemux::set_ip_callback(IpDatagramCallback callback) {
    ip_callback_ = std::move(callback);
}

void AlpDemux::set_signaling_callback(SignalingCallback callback) {
    signaling_callback_ = std::move(callback);
}

void AlpDemux::set_ts_callback(TsPacketCallback callback) {
    ts_callback_ = std::move(callback);
}

}  // namespace framing
}  // namespace atsc3
