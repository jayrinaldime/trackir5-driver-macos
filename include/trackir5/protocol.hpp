#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "trackir5/types.hpp"

namespace trackir5 {

// Exact Rev 1 / Rev 2 FPGA bitstream checksum (`CalcFirmwareChecksum`).
uint16_t calc_firmware_checksum(const uint8_t* data, size_t len);

// Expected firmware checksum for Rev 1 (0x0157) or Rev 2 (0x0158); 0 otherwise.
uint16_t expected_firmware_checksum(uint16_t pid);

// Compute the 16-bit IR LED intensity register value for reg 0x09.
// intensity == 0 -> 0x0000; otherwise ((intensity & ~1) << 7) | 1.
uint16_t encode_ir_intensity(uint8_t intensity);

// Validate a raw Bulk IN video frame envelope (header XOR + BE u32 trailer).
// Returns true and sets out_payload / out_payload_len if valid.
bool validate_frame_envelope(const uint8_t* buf,
                             size_t len,
                             uint8_t& out_frame_id,
                             uint8_t& out_flags,
                             uint8_t& out_mode,
                             const uint8_t*& out_payload,
                             uint32_t& out_payload_len);

// Decode Mode 5 (8-byte grayscale-weighted) segments.
std::vector<Segment> decode_mode5_segments(const uint8_t* payload, size_t payload_len);

// Decode Mode 0 (4-byte binary) segments.
std::vector<Segment> decode_mode0_segments(const uint8_t* payload, size_t payload_len);

// Group raster-ordered segments into 8-connected blobs and compute subpixel centroids.
std::vector<Blob> cluster_segments_to_blobs(const std::vector<Segment>& segments);

// Full frame decode: validate envelope -> decode segments -> cluster blobs.
bool decode_frame(const uint8_t* buf, size_t len, uint64_t timestamp_us, Frame& out_frame);

// Format a byte buffer as hex string for diagnostic logging.
std::string hex_dump(const uint8_t* data, size_t len, size_t max_bytes = 64);

}  // namespace trackir5
