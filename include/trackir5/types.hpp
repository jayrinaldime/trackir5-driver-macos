#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace trackir5 {

constexpr uint16_t kVendorIdNaturalPoint = 0x131D;
constexpr uint16_t kProductIdTrackIR5Rev1 = 0x0157;
constexpr uint16_t kProductIdTrackIR5Rev2 = 0x0158;
constexpr uint16_t kProductIdTrackIR5Rev3 = 0x0159;

constexpr uint16_t kExpectedChecksumRev1 = 0xACA5;
constexpr uint16_t kExpectedChecksumRev2 = 0x5792;

constexpr uint16_t kSensorWidth = 640;
constexpr uint16_t kSensorHeight = 480;

// Verified on physical 0x131D:0x0158 (facing the user):
//   0x20 = Left green (user's left), 0x02 = Right green (user's right),
//   0x22 = Both sides green (tracking locked + app active),
//   0x01 / 0x10 = Red (paused/warning; tied to both sides on EnShiRan 5V2).
constexpr uint8_t kLedOff        = 0x00;
constexpr uint8_t kLedRed        = 0x01;
constexpr uint8_t kLedRightGreen = 0x02;
constexpr uint8_t kLedRedAlt     = 0x10;
constexpr uint8_t kLedLeftGreen  = 0x20;
constexpr uint8_t kLedBothGreen  = 0x22;

enum class VideoMode : uint8_t {
    BinarySegment = 0,     // Mode 0: 4 bytes/segment
    PrecisionSegment = 5,  // Mode 5: 8 bytes/segment (grayscale-weighted)
};

struct DeviceInfo {
    uint16_t vid = 0;
    uint16_t pid = 0;
    uint16_t bcd_device = 0;
    uint8_t bus = 0;
    uint8_t address = 0;
    uint8_t port = 0;
    uint8_t ep_out = 0;
    uint8_t ep_in = 0;
    uint8_t ep_in_video = 0;  // 0 if only 2 endpoints (shares ep_in)
    uint16_t max_packet_out = 64;
    uint16_t max_packet_in = 64;
    std::string product;
    std::string serial;
};

struct CameraConfig {
    uint8_t threshold = 150;       // 0..255 (default 0x96 = 150)
    uint16_t exposure = 479;       // 0..479 (default 0x01DF)
    uint8_t ir_intensity = 10;     // 0..15  (default 10 -> 0x0501; 0 = off)
    uint8_t status_led_mask = 0;   // bitmask for bezel LEDs (0 = off)
    uint8_t status_led_bright = 2; // 0 (max) .. 3 (dim)
    VideoMode video_mode = VideoMode::PrecisionSegment;
    uint8_t fps_percent = 100;     // 100 (120 Hz), 50 (60 Hz), 25 (30 Hz)
};

struct StatusReply {
    std::vector<uint8_t> raw_mcu_reply;
    std::vector<uint8_t> raw_fpga_reply;
    bool has_mcu_reply = false;
    bool has_fpga_reply = false;
    uint8_t mcu_version = 0;
    uint16_t fpga_checksum = 0;
    bool fpga_loaded = false;
};

struct Segment {
    uint16_t x_start = 0;       // 0..639
    uint16_t x_end = 0;         // inclusive: x_start + width - 1
    uint16_t y = 0;             // 0..479
    uint16_t width = 0;         // 1..640
    uint32_t weighted_dx = 0;   // sum_{k=0}^{w-1} (k * I[x_start + k])
    uint16_t intensity_sum = 0; // sum_{k=0}^{w-1} I[x_start + k]
};

struct Blob {
    float x = 0.0f;           // subpixel centroid X in [0, 640)
    float y = 0.0f;           // subpixel centroid Y in [0, 480)
    int32_t area = 0;         // pixel count
    int64_t total_weight = 0; // intensity sum
    uint16_t min_x = 0;
    uint16_t max_x = 0;
    uint16_t min_y = 0;
    uint16_t max_y = 0;
    uint32_t segment_count = 0;
};

struct Frame {
    uint8_t frame_id = 0;
    uint8_t flags = 0;
    uint8_t mode = 0;
    uint32_t raw_size = 0;
    uint32_t payload_len = 0;
    uint64_t timestamp_us = 0;
    std::vector<Segment> segments;
    std::vector<Blob> blobs;
};

}  // namespace trackir5
