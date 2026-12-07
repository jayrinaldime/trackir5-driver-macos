#include "trackir5/c_api.h"
#include "trackir5/device.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <string>

struct tir5_device {
    trackir5::Device dev;
    std::string last_error;
};

extern "C" {

tir5_device_t* tir5_create(void) {
    return new tir5_device();
}

void tir5_destroy(tir5_device_t* dev) {
    delete dev;
}

void tir5_set_verbose(tir5_device_t* dev, int verbose) {
    if (dev) dev->dev.set_verbose(verbose != 0);
}

int tir5_open(tir5_device_t* dev, uint16_t pid) {
    if (!dev) return -1;
    return dev->dev.open(pid, &dev->last_error) ? 0 : -1;
}

void tir5_close(tir5_device_t* dev) {
    if (dev) dev->dev.close();
}

int tir5_get_info(tir5_device_t* dev, tir5_device_info_t* out_info) {
    if (!dev || !out_info || !dev->dev.is_open()) return -1;
    const auto& info = dev->dev.info();
    std::memset(out_info, 0, sizeof(*out_info));
    out_info->vid = info.vid;
    out_info->pid = info.pid;
    out_info->bcd_device = info.bcd_device;
    out_info->ep_out = info.ep_out;
    out_info->ep_in = info.ep_in;
    out_info->ep_in_video = info.ep_in_video;
    std::snprintf(out_info->product, sizeof(out_info->product), "%s", info.product.c_str());
    std::snprintf(out_info->serial, sizeof(out_info->serial), "%s", info.serial.c_str());
    return 0;
}

int tir5_ensure_firmware(tir5_device_t* dev, const char* firmware_path, int force_upload) {
    if (!dev) return -1;
    std::string path = firmware_path ? firmware_path : "";
    return dev->dev.ensure_firmware_loaded(path, force_upload != 0, nullptr, &dev->last_error) ? 0 : -1;
}

static trackir5::CameraConfig to_cpp_config(const tir5_config_t* cfg) {
    trackir5::CameraConfig c{};
    if (!cfg) return c;
    c.threshold = cfg->threshold;
    c.exposure = cfg->exposure;
    c.ir_intensity = cfg->ir_intensity;
    c.status_led_mask = cfg->status_led_mask;
    c.status_led_bright = cfg->status_led_bright;
    c.video_mode = cfg->video_mode == 0 ? trackir5::VideoMode::BinarySegment
                                        : trackir5::VideoMode::PrecisionSegment;
    c.fps_percent = cfg->fps_percent == 0 ? 100 : cfg->fps_percent;
    return c;
}

int tir5_configure(tir5_device_t* dev, const tir5_config_t* cfg) {
    if (!dev || !cfg) return -1;
    return dev->dev.configure(to_cpp_config(cfg), &dev->last_error) ? 0 : -1;
}

int tir5_set_threshold(tir5_device_t* dev, uint8_t threshold) {
    if (!dev) return -1;
    return dev->dev.set_threshold(threshold, &dev->last_error) ? 0 : -1;
}

int tir5_set_exposure(tir5_device_t* dev, uint16_t exposure) {
    if (!dev) return -1;
    return dev->dev.set_exposure(exposure, &dev->last_error) ? 0 : -1;
}

int tir5_set_ir_intensity(tir5_device_t* dev, uint8_t intensity) {
    if (!dev) return -1;
    return dev->dev.set_ir_intensity(intensity, &dev->last_error) ? 0 : -1;
}

int tir5_set_status_leds(tir5_device_t* dev, uint8_t mask, uint8_t brightness) {
    if (!dev) return -1;
    return dev->dev.set_status_leds(mask, brightness, &dev->last_error) ? 0 : -1;
}

int tir5_start(tir5_device_t* dev) {
    if (!dev) return -1;
    return dev->dev.start_streaming(&dev->last_error) ? 0 : -1;
}

int tir5_reconnect_and_start(tir5_device_t* dev,
                             const char* firmware_path,
                             const tir5_config_t* cfg,
                             int max_wait_ms) {
    if (!dev) return -1;
    std::string path = firmware_path ? firmware_path : "";
    return dev->dev.reconnect_and_start(path, to_cpp_config(cfg), max_wait_ms, nullptr, &dev->last_error)
               ? 0
               : -1;
}

int tir5_read_frame(tir5_device_t* dev, tir5_frame_t* out_frame, int timeout_ms) {
    if (!dev || !out_frame) return -1;
    trackir5::Frame f{};
    int rc = dev->dev.read_frame(f, timeout_ms, nullptr, &dev->last_error);
    if (rc <= 0) return rc;

    std::memset(out_frame, 0, sizeof(*out_frame));
    out_frame->frame_id = f.frame_id;
    out_frame->flags = f.flags;
    out_frame->mode = f.mode;
    out_frame->raw_size = f.raw_size;
    out_frame->segment_count = static_cast<uint32_t>(f.segments.size());
    out_frame->timestamp_us = f.timestamp_us;
    const uint32_t count = std::min<uint32_t>(static_cast<uint32_t>(f.blobs.size()), TIR5_MAX_BLOBS);
    out_frame->blob_count = count;
    for (uint32_t i = 0; i < count; ++i) {
        const auto& src = f.blobs[i];
        auto& dst = out_frame->blobs[i];
        dst.x = src.x;
        dst.y = src.y;
        dst.area = src.area;
        dst.total_weight = src.total_weight;
        dst.min_x = src.min_x;
        dst.max_x = src.max_x;
        dst.min_y = src.min_y;
        dst.max_y = src.max_y;
        dst.segment_count = src.segment_count;
    }
    return 1;
}

int tir5_stop_and_shutdown(tir5_device_t* dev, int idle_fpga) {
    if (!dev) return -1;
    return dev->dev.stop_and_shutdown(idle_fpga != 0, &dev->last_error) ? 0 : -1;
}

const char* tir5_last_error(tir5_device_t* dev) {
    return dev ? dev->last_error.c_str() : "";
}

}  // extern "C"
