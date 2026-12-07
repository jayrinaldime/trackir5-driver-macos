#include "trackir5/protocol.hpp"

#include <algorithm>
#include <cstdio>
#include <numeric>

namespace trackir5 {

uint16_t calc_firmware_checksum(const uint8_t* data, size_t len) {
    uint32_t sum = 0;
    for (size_t i = 0; i < len; ++i) {
        uint32_t b = data[i];
        sum += b;
        sum ^= (b << 4);
    }
    return static_cast<uint16_t>(sum & 0xFFFFu);
}

uint16_t expected_firmware_checksum(uint16_t pid) {
    if (pid == kProductIdTrackIR5Rev1) return kExpectedChecksumRev1;
    if (pid == kProductIdTrackIR5Rev2) return kExpectedChecksumRev2;
    return 0;
}

uint16_t encode_ir_intensity(uint8_t intensity) {
    if (intensity == 0) return 0x0000;
    uint8_t clamped = std::min<uint8_t>(intensity, 15);
    return static_cast<uint16_t>(((static_cast<uint16_t>(clamped) & ~1u) << 7) | 1u);
}

bool validate_frame_envelope(const uint8_t* buf,
                             size_t len,
                             uint8_t& out_frame_id,
                             uint8_t& out_flags,
                             uint8_t& out_mode,
                             const uint8_t*& out_payload,
                             uint32_t& out_payload_len) {
    if (!buf || len < 8) return false;
    const uint8_t expected_xor = static_cast<uint8_t>(buf[0] ^ buf[1] ^ buf[2] ^ 0xAAu);
    if (buf[3] != expected_xor) return false;

    const uint32_t trailer_len = (static_cast<uint32_t>(buf[len - 4]) << 24) |
                                 (static_cast<uint32_t>(buf[len - 3]) << 16) |
                                 (static_cast<uint32_t>(buf[len - 2]) << 8) |
                                 static_cast<uint32_t>(buf[len - 1]);
    if (trailer_len != len - 8) return false;

    out_frame_id = buf[0];
    out_flags = buf[1];
    out_mode = buf[2];
    out_payload = buf + 4;
    out_payload_len = trailer_len;
    return true;
}

std::vector<Segment> decode_mode5_segments(const uint8_t* payload, size_t payload_len) {
    std::vector<Segment> out;
    if (!payload || payload_len < 8) return out;
    const size_t count = std::min<size_t>(payload_len / 8, 4000);
    out.reserve(count);

    for (size_t i = 0; i < count; ++i) {
        const uint8_t* s = payload + i * 8;
        Segment seg{};
        seg.x_start = static_cast<uint16_t>((static_cast<uint16_t>(s[0]) << 2) | (s[1] >> 6));
        seg.y = static_cast<uint16_t>((static_cast<uint16_t>(s[1] & 0x3Fu) << 3) | (s[2] >> 5));
        seg.width = static_cast<uint16_t>((static_cast<uint16_t>(s[2] & 0x1Fu) << 5) | (s[3] >> 3));
        seg.weighted_dx = (static_cast<uint32_t>(s[3] & 0x07u) << 17) |
                          (static_cast<uint32_t>(s[4]) << 9) |
                          (static_cast<uint32_t>(s[5]) << 1) |
                          static_cast<uint32_t>(s[6] >> 7);
        seg.intensity_sum = static_cast<uint16_t>((static_cast<uint16_t>(s[6] & 0x7Fu) << 8) | s[7]);

        if (seg.width == 0) continue;
        if (seg.x_start >= kSensorWidth) continue;
        if (seg.x_start + seg.width > kSensorWidth) continue;
        if (seg.y >= kSensorHeight) continue;

        seg.x_end = static_cast<uint16_t>(seg.x_start + seg.width - 1);
        out.push_back(seg);
    }
    return out;
}

std::vector<Segment> decode_mode0_segments(const uint8_t* payload, size_t payload_len) {
    std::vector<Segment> out;
    if (!payload || payload_len < 4) return out;
    const size_t count = std::min<size_t>(payload_len / 4, 4000);
    out.reserve(count);

    for (size_t i = 0; i < count; ++i) {
        const uint8_t* s = payload + i * 4;
        const uint16_t x_start = static_cast<uint16_t>(
            (static_cast<uint16_t>(s[1]) |
             (static_cast<uint16_t>(s[3] & 0x80u) << 1) |
             (static_cast<uint16_t>(s[3] & 0x10u) << 5) |
             (static_cast<uint16_t>(s[3] & 0x02u) << 9)) >> 1);
        const uint16_t x_end = static_cast<uint16_t>(
            (static_cast<uint16_t>(s[2]) |
             (static_cast<uint16_t>(s[3] & 0x40u) << 2) |
             (static_cast<uint16_t>(s[3] & 0x08u) << 6) |
             (static_cast<uint16_t>(s[3] & 0x01u) << 10)) >> 1);
        const uint16_t y = static_cast<uint16_t>(
            static_cast<uint16_t>(s[0]) |
            ((static_cast<uint16_t>(s[3] & 0x20u) + (static_cast<uint16_t>(s[3] & 0x04u) << 3)) << 3));

        if (x_start >= kSensorWidth || x_end >= kSensorWidth || x_end < x_start || y >= kSensorHeight) {
            continue;
        }
        Segment seg{};
        seg.x_start = x_start;
        seg.x_end = x_end;
        seg.y = y;
        seg.width = static_cast<uint16_t>(x_end - x_start + 1);
        // Binary segment: unit weight per pixel -> sum_{k=0}^{w-1} k = w*(w-1)/2
        seg.intensity_sum = seg.width;
        seg.weighted_dx = static_cast<uint32_t>(seg.width) * static_cast<uint32_t>(seg.width - 1) / 2u;
        out.push_back(seg);
    }
    return out;
}

std::vector<Blob> cluster_segments_to_blobs(const std::vector<Segment>& segments) {
    const size_t n = segments.size();
    if (n == 0) return {};

    // Ensure segments are in raster order (y asc, x_start asc).
    std::vector<size_t> order(n);
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
        if (segments[a].y != segments[b].y) return segments[a].y < segments[b].y;
        return segments[a].x_start < segments[b].x_start;
    });

    // Disjoint-set union over indices in `order`.
    std::vector<size_t> parent(n);
    std::iota(parent.begin(), parent.end(), 0);
    auto find_root = [&](size_t x) {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    };
    auto unite = [&](size_t a, size_t b) {
        a = find_root(a);
        b = find_root(b);
        if (a != b) parent[b] = a;
    };

    // Sweep row-by-row for 8-connectivity (prev.y + 1 == curr.y and horizontal overlap +/- 1)
    // plus horizontal adjacency on the same row.
    size_t prev_row_begin = 0;
    size_t prev_row_end = 0;
    size_t curr_row_begin = 0;

    while (curr_row_begin < n) {
        const uint16_t curr_y = segments[order[curr_row_begin]].y;
        size_t curr_row_end = curr_row_begin + 1;
        while (curr_row_end < n && segments[order[curr_row_end]].y == curr_y) {
            ++curr_row_end;
        }

        // Same-row touching segments (rare, defensive).
        for (size_t i = curr_row_begin + 1; i < curr_row_end; ++i) {
            const Segment& left = segments[order[i - 1]];
            const Segment& right = segments[order[i]];
            if (right.x_start <= left.x_end + 1) {
                unite(i - 1, i);
            }
        }

        // Connect to previous row if prev_y + 1 == curr_y.
        if (prev_row_end > prev_row_begin && segments[order[prev_row_begin]].y + 1 == curr_y) {
            size_t p = prev_row_begin;
            for (size_t c = curr_row_begin; c < curr_row_end; ++c) {
                const Segment& curr = segments[order[c]];
                while (p < prev_row_end && segments[order[p]].x_end + 1 < curr.x_start) {
                    ++p;
                }
                for (size_t k = p; k < prev_row_end; ++k) {
                    const Segment& prev = segments[order[k]];
                    if (prev.x_start > curr.x_end + 1) break;
                    unite(k, c);
                }
            }
        }

        prev_row_begin = curr_row_begin;
        prev_row_end = curr_row_end;
        curr_row_begin = curr_row_end;
    }

    struct Acc {
        int64_t sum_w = 0;
        int64_t sum_xw = 0;
        int64_t sum_yw = 0;
        int32_t area = 0;
        uint16_t min_x = kSensorWidth;
        uint16_t max_x = 0;
        uint16_t min_y = kSensorHeight;
        uint16_t max_y = 0;
        uint32_t seg_count = 0;
        bool used = false;
    };

    std::vector<Acc> acc(n);
    for (size_t i = 0; i < n; ++i) {
        const size_t r = find_root(i);
        const Segment& seg = segments[order[i]];
        Acc& a = acc[r];
        a.used = true;
        const int64_t w = seg.intensity_sum > 0 ? static_cast<int64_t>(seg.intensity_sum)
                                                : static_cast<int64_t>(seg.width);
        const int64_t wdx = seg.intensity_sum > 0
                                ? static_cast<int64_t>(seg.weighted_dx)
                                : static_cast<int64_t>(seg.width) * (seg.width - 1) / 2;
        a.sum_w += w;
        a.sum_xw += wdx + static_cast<int64_t>(seg.x_start) * w;
        a.sum_yw += static_cast<int64_t>(seg.y) * w;
        a.area += seg.width;
        a.min_x = std::min(a.min_x, seg.x_start);
        a.max_x = std::max(a.max_x, seg.x_end);
        a.min_y = std::min(a.min_y, seg.y);
        a.max_y = std::max(a.max_y, seg.y);
        a.seg_count += 1;
    }

    std::vector<Blob> blobs;
    for (const Acc& a : acc) {
        if (!a.used || a.sum_w <= 0) continue;
        Blob b{};
        b.x = static_cast<float>(static_cast<double>(a.sum_xw) / static_cast<double>(a.sum_w));
        b.y = static_cast<float>(static_cast<double>(a.sum_yw) / static_cast<double>(a.sum_w));
        b.area = a.area;
        b.total_weight = a.sum_w;
        b.min_x = a.min_x;
        b.max_x = a.max_x;
        b.min_y = a.min_y;
        b.max_y = a.max_y;
        b.segment_count = a.seg_count;
        blobs.push_back(b);
    }

    // Sort blobs by total_weight descending for deterministic output.
    std::sort(blobs.begin(), blobs.end(), [](const Blob& a, const Blob& b) {
        return a.total_weight > b.total_weight;
    });
    return blobs;
}

bool decode_frame(const uint8_t* buf, size_t len, uint64_t timestamp_us, Frame& out_frame) {
    uint8_t fid = 0, flags = 0, mode = 0;
    const uint8_t* payload = nullptr;
    uint32_t payload_len = 0;
    if (!validate_frame_envelope(buf, len, fid, flags, mode, payload, payload_len)) {
        return false;
    }

    out_frame.frame_id = fid;
    out_frame.flags = flags;
    out_frame.mode = mode;
    out_frame.raw_size = static_cast<uint32_t>(len);
    out_frame.payload_len = payload_len;
    out_frame.timestamp_us = timestamp_us;

    if (mode == static_cast<uint8_t>(VideoMode::PrecisionSegment)) {
        out_frame.segments = decode_mode5_segments(payload, payload_len);
    } else if (mode == static_cast<uint8_t>(VideoMode::BinarySegment)) {
        out_frame.segments = decode_mode0_segments(payload, payload_len);
    } else {
        out_frame.segments.clear();
    }
    out_frame.blobs = cluster_segments_to_blobs(out_frame.segments);
    return true;
}

std::string hex_dump(const uint8_t* data, size_t len, size_t max_bytes) {
    std::string s;
    const size_t n = std::min(len, max_bytes);
    char tmp[8];
    for (size_t i = 0; i < n; ++i) {
        if (i > 0) s.push_back(' ');
        std::snprintf(tmp, sizeof(tmp), "%02x", data[i]);
        s += tmp;
    }
    if (len > max_bytes) {
        s += " ...";
    }
    return s;
}

}  // namespace trackir5
