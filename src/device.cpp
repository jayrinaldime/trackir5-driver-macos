#include "trackir5/device.hpp"
#include "trackir5/protocol.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <thread>

#include <libusb-1.0/libusb.h>

namespace trackir5 {

namespace {

uint64_t now_us() {
    using namespace std::chrono;
    return static_cast<uint64_t>(
        duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count());
}

bool is_supported_trackir5_pid(uint16_t pid) {
    return pid == kProductIdTrackIR5Rev1 || pid == kProductIdTrackIR5Rev2 ||
           pid == kProductIdTrackIR5Rev3;
}

std::string read_usb_string_best_effort(libusb_device_handle* h, uint8_t idx) {
    if (!h || idx == 0) return {};
    unsigned char buf[256] = {0};
    int r = libusb_get_string_descriptor_ascii(h, idx, buf, sizeof(buf) - 1);
    if (r <= 0) return {};
    return std::string(reinterpret_cast<char*>(buf), static_cast<size_t>(r));
}

bool parse_endpoints(libusb_device* dev, DeviceInfo& info) {
    libusb_config_descriptor* cfg = nullptr;
    if (libusb_get_active_config_descriptor(dev, &cfg) != 0) {
        if (libusb_get_config_descriptor(dev, 0, &cfg) != 0) return false;
    }
    if (cfg->bNumInterfaces > 0 && cfg->interface[0].num_altsetting > 0) {
        const libusb_interface_descriptor& id = cfg->interface[0].altsetting[0];
        int in_count = 0;
        for (int i = 0; i < id.bNumEndpoints; ++i) {
            const libusb_endpoint_descriptor& ep = id.endpoint[i];
            if ((ep.bmAttributes & 0x03u) != LIBUSB_TRANSFER_TYPE_BULK) continue;
            if ((ep.bEndpointAddress & LIBUSB_ENDPOINT_DIR_MASK) == LIBUSB_ENDPOINT_OUT) {
                if (info.ep_out == 0) {
                    info.ep_out = ep.bEndpointAddress;
                    info.max_packet_out = ep.wMaxPacketSize;
                }
            } else {
                if (in_count == 0) {
                    info.ep_in = ep.bEndpointAddress;
                    info.max_packet_in = ep.wMaxPacketSize;
                } else if (in_count == 1) {
                    info.ep_in_video = ep.bEndpointAddress;
                }
                ++in_count;
            }
        }
    }
    libusb_free_config_descriptor(cfg);
    return info.ep_out != 0 && info.ep_in != 0;
}

}  // namespace

Device::Device() : rx_buf_(16384) {}

Device::~Device() {
    close();
    if (ctx_) {
        libusb_exit(ctx_);
        ctx_ = nullptr;
    }
}

void Device::log(const std::string& msg) const {
    if (verbose_) {
        std::cerr << "[trackir5] " << msg << "\n";
    }
}

bool Device::ensure_context(std::string* err) {
    if (ctx_) return true;
    int r = libusb_init(&ctx_);
    if (r != 0) {
        if (err) *err = std::string("libusb_init failed: ") + libusb_strerror(r);
        return false;
    }
    return true;
}

std::vector<DeviceInfo> Device::enumerate(std::string* err) {
    std::vector<DeviceInfo> results;
    if (!ensure_context(err)) return results;

    libusb_device** list = nullptr;
    ssize_t cnt = libusb_get_device_list(ctx_, &list);
    if (cnt < 0) {
        if (err) *err = std::string("libusb_get_device_list failed: ") + libusb_strerror(static_cast<int>(cnt));
        return results;
    }

    for (ssize_t i = 0; i < cnt; ++i) {
        libusb_device_descriptor desc{};
        if (libusb_get_device_descriptor(list[i], &desc) != 0) continue;
        if (desc.idVendor != kVendorIdNaturalPoint || !is_supported_trackir5_pid(desc.idProduct)) {
            continue;
        }
        DeviceInfo info{};
        info.vid = desc.idVendor;
        info.pid = desc.idProduct;
        info.bcd_device = desc.bcdDevice;
        info.bus = libusb_get_bus_number(list[i]);
        info.address = libusb_get_device_address(list[i]);
        info.port = libusb_get_port_number(list[i]);
        parse_endpoints(list[i], info);

        libusb_device_handle* h = nullptr;
        if (libusb_open(list[i], &h) == 0) {
            info.product = read_usb_string_best_effort(h, desc.iProduct);
            info.serial = read_usb_string_best_effort(h, desc.iSerialNumber);
            libusb_close(h);
        }
        results.push_back(info);
    }

    libusb_free_device_list(list, 1);
    return results;
}

bool Device::open(uint16_t target_pid, std::string* err) {
    close();
    target_pid_ = target_pid;
    if (!ensure_context(err)) return false;

    libusb_device** list = nullptr;
    ssize_t cnt = libusb_get_device_list(ctx_, &list);
    if (cnt < 0) {
        if (err) *err = std::string("libusb_get_device_list failed: ") + libusb_strerror(static_cast<int>(cnt));
        return false;
    }

    libusb_device* chosen = nullptr;
    libusb_device_descriptor chosen_desc{};
    for (ssize_t i = 0; i < cnt; ++i) {
        libusb_device_descriptor desc{};
        if (libusb_get_device_descriptor(list[i], &desc) != 0) continue;
        if (desc.idVendor != kVendorIdNaturalPoint) continue;
        if (target_pid != 0) {
            if (desc.idProduct != target_pid) continue;
        } else {
            if (!is_supported_trackir5_pid(desc.idProduct)) continue;
        }
        chosen = list[i];
        chosen_desc = desc;
        break;
    }

    if (!chosen) {
        libusb_free_device_list(list, 1);
        if (err) *err = "No TrackIR 5 USB device found (VID 0x131D)";
        return false;
    }

    int r = libusb_open(chosen, &handle_);
    if (r != 0) {
        libusb_free_device_list(list, 1);
        if (err) *err = std::string("libusb_open failed: ") + libusb_strerror(r);
        return false;
    }

    info_ = DeviceInfo{};
    info_.vid = chosen_desc.idVendor;
    info_.pid = chosen_desc.idProduct;
    info_.bcd_device = chosen_desc.bcdDevice;
    info_.bus = libusb_get_bus_number(chosen);
    info_.address = libusb_get_device_address(chosen);
    info_.port = libusb_get_port_number(chosen);
    info_.product = read_usb_string_best_effort(handle_, chosen_desc.iProduct);
    info_.serial = read_usb_string_best_effort(handle_, chosen_desc.iSerialNumber);

    if (!parse_endpoints(chosen, info_)) {
        libusb_free_device_list(list, 1);
        close();
        if (err) *err = "Failed to locate Bulk OUT/IN endpoints on interface 0";
        return false;
    }
    libusb_free_device_list(list, 1);

    int active_cfg = 0;
    if (libusb_get_configuration(handle_, &active_cfg) == 0 && active_cfg != 1) {
        r = libusb_set_configuration(handle_, 1);
        if (r != 0) {
            close();
            if (err) *err = std::string("libusb_set_configuration(1) failed: ") + libusb_strerror(r);
            return false;
        }
    }

    r = libusb_claim_interface(handle_, 0);
    if (r != 0) {
        close();
        if (err) *err = std::string("libusb_claim_interface(0) failed: ") + libusb_strerror(r);
        return false;
    }
    interface_claimed_ = true;

    char msg[256];
    std::snprintf(msg, sizeof(msg),
                  "Opened %04x:%04x (bcd %04x) \"%s\" serial=\"%s\" EP_OUT=0x%02x EP_IN=0x%02x EP_VID=0x%02x",
                  info_.vid, info_.pid, info_.bcd_device,
                  info_.product.c_str(), info_.serial.c_str(),
                  info_.ep_out, info_.ep_in, info_.ep_in_video);
    log(msg);
    return true;
}

void Device::close() {
    if (handle_) {
        if (interface_claimed_) {
            libusb_release_interface(handle_, 0);
            interface_claimed_ = false;
        }
        libusb_close(handle_);
        handle_ = nullptr;
    }
    streaming_ = false;
    received_any_frame_ = false;
    consecutive_timeouts_ = 0;
}

int Device::bulk_out(const uint8_t* data, int len, int timeout_ms, std::string* err) {
    if (!handle_) {
        if (err) *err = "Device not open";
        return LIBUSB_ERROR_NO_DEVICE;
    }
    int transferred = 0;
    int r = libusb_bulk_transfer(handle_, info_.ep_out,
                                 const_cast<uint8_t*>(data), len, &transferred,
                                 static_cast<unsigned int>(timeout_ms));
    if (r != 0) {
        if (err) *err = std::string("bulk_out failed: ") + libusb_strerror(r);
        return r;
    }
    return transferred;
}

int Device::bulk_in(uint8_t* buf, int max_len, int timeout_ms, std::string* err) {
    if (!handle_) {
        if (err) *err = "Device not open";
        return LIBUSB_ERROR_NO_DEVICE;
    }
    const uint8_t ep = info_.ep_in;
    int transferred = 0;
    int r = libusb_bulk_transfer(handle_, ep, buf, max_len, &transferred,
                                 static_cast<unsigned int>(timeout_ms));
    if (r == LIBUSB_ERROR_TIMEOUT) {
        return 0;
    }
    if (r != 0) {
        if (err) *err = std::string("bulk_in failed: ") + libusb_strerror(r);
        return r;
    }
    return transferred;
}

int Device::drain_in(int timeout_ms, int max_reads) {
    int drained = 0;
    for (int i = 0; i < max_reads; ++i) {
        int n = bulk_in(rx_buf_.data(), static_cast<int>(rx_buf_.size()), timeout_ms);
        if (n <= 0) break;
        ++drained;
        log("Drained " + std::to_string(n) + " B: " + hex_dump(rx_buf_.data(), static_cast<size_t>(n), 24));
    }
    return drained;
}

bool Device::probe_status(StatusReply& out_status, std::string* err) {
    out_status = StatusReply{};
    if (!handle_) {
        if (err) *err = "Device not open";
        return false;
    }
    drain_in(20, 4);

    auto handle_reply = [&](const uint8_t* buf, int n) {
        if (n < 2) return;
        const uint8_t tag = buf[1] & 0xF0u;
        if (tag == 0x50u) {
            out_status.raw_mcu_reply.assign(buf, buf + n);
            out_status.has_mcu_reply = true;
            // Raw USB packet layout (verified on 0x0158 hardware, resolves ISSUE-01):
            // raw[0] = pkt_len (0x04), raw[1] = 0x50, raw[2] = version (0x03), raw[3] = minor
            if (n >= 3) out_status.mcu_version = buf[2];
            log("Parsed MCU reply (" + std::to_string(n) + " B): " + hex_dump(buf, static_cast<size_t>(n)));
        } else if (tag == 0x20u) {
            out_status.raw_fpga_reply.assign(buf, buf + n);
            out_status.has_fpga_reply = true;
            // Raw USB packet layout (verified on 0x0158 hardware, resolves ISSUE-01):
            // raw[0] = pkt_len (0x07), raw[1] = 0x20, raw[2..3] = status, raw[4..5] = BE u16 checksum
            if (n >= 6) {
                out_status.fpga_checksum =
                    static_cast<uint16_t>((static_cast<uint16_t>(buf[4]) << 8) | buf[5]);
            }
            const uint16_t exp = expected_firmware_checksum(info_.pid);
            out_status.fpga_loaded = (exp != 0 && out_status.fpga_checksum == exp);
            log("Parsed FPGA reply (" + std::to_string(n) + " B): " + hex_dump(buf, static_cast<size_t>(n)));
        } else {
            log("Other reply (" + std::to_string(n) + " B): " + hex_dump(buf, static_cast<size_t>(n)));
        }
    };

    // 1. Send MCU version query [0x16] and wait briefly for reply.
    const uint8_t cmd_mcu[1] = {0x16};
    if (bulk_out(cmd_mcu, 1, 500, err) < 0) return false;
    {
        int n = bulk_in(rx_buf_.data(), static_cast<int>(rx_buf_.size()), 300, err);
        if (n < 0) return false;
        if (n > 0) handle_reply(rx_buf_.data(), n);
    }

    // 2. Query FPGA status & checksum: [0x12], [0x13], [0x1D]
    const uint8_t c12[1] = {0x12};
    const uint8_t c13[1] = {0x13};
    const uint8_t c1d[1] = {0x1D};
    if (bulk_out(c12, 1, 500, err) < 0) return false;
    if (bulk_out(c13, 1, 500, err) < 0) return false;
    if (bulk_out(c1d, 1, 500, err) < 0) return false;

    for (int attempt = 0; attempt < 6; ++attempt) {
        if (out_status.has_mcu_reply && out_status.has_fpga_reply) break;
        int n = bulk_in(rx_buf_.data(), static_cast<int>(rx_buf_.size()), 300, err);
        if (n < 0) return false;
        if (n == 0) {
            if (out_status.has_fpga_reply) break;
            continue;
        }
        handle_reply(rx_buf_.data(), n);
    }
    return true;
}

bool Device::upload_firmware(const std::vector<uint8_t>& firmware, std::string* err) {
    if (!handle_) {
        if (err) *err = "Device not open";
        return false;
    }
    if (firmware.empty()) {
        if (err) *err = "Firmware buffer is empty";
        return false;
    }

    const uint16_t csum = calc_firmware_checksum(firmware.data(), firmware.size());
    char msg[160];
    std::snprintf(msg, sizeof(msg), "Uploading FPGA firmware (%zu bytes, csum=0x%04x)...",
                  firmware.size(), csum);
    log(msg);

    // 1. Enter FPGA load mode: [0x1B]
    const uint8_t cmd_load[1] = {0x1B};
    if (bulk_out(cmd_load, 1, 1000, err) < 0) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    // 2. Stream firmware in <= 60-byte chunks: [0x1C, len, data...]
    uint8_t pkt[62];
    size_t packets = 0;
    for (size_t off = 0; off < firmware.size(); off += 60) {
        const uint8_t chunk = static_cast<uint8_t>(std::min<size_t>(60, firmware.size() - off));
        pkt[0] = 0x1C;
        pkt[1] = chunk;
        std::memcpy(&pkt[2], firmware.data() + off, chunk);
        if (bulk_out(pkt, 2 + chunk, 1000, err) < 0) return false;
        ++packets;
    }
    log("Sent " + std::to_string(packets) + " firmware chunks.");

    // 3. Post-upload boot sequence:
    //    [0x19, 0x05, 0x10, 0x10, 0x00], [0x12], [0x13], [0x1D], [0x20]
    const uint8_t reg_init[5] = {0x19, 0x05, 0x10, 0x10, 0x00};
    const uint8_t c12[1] = {0x12};
    const uint8_t c13[1] = {0x13};
    const uint8_t c1d[1] = {0x1D};
    const uint8_t c20[1] = {0x20};
    if (bulk_out(reg_init, 5, 1000, err) < 0) return false;
    if (bulk_out(c12, 1, 1000, err) < 0) return false;
    if (bulk_out(c13, 1, 1000, err) < 0) return false;
    if (bulk_out(c1d, 1, 1000, err) < 0) return false;
    if (bulk_out(c20, 1, 1000, err) < 0) return false;

    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    drain_in(50, 4);
    return true;
}

std::string Device::default_firmware_path(uint16_t pid) {
    const char* home = std::getenv("HOME");
    std::string base = home ? std::string(home) : ".";
    base += "/Library/Application Support/TrackIR5Mac/firmware/";
    if (pid == kProductIdTrackIR5Rev1) return base + "trackir5_rev1_0157.rbf";
    if (pid == kProductIdTrackIR5Rev2) return base + "trackir5_rev2_0158.rbf";
    return {};
}

bool Device::ensure_firmware_loaded(const std::string& firmware_path,
                                    bool force_upload,
                                    StatusReply* out_status,
                                    std::string* err) {
    if (info_.pid == kProductIdTrackIR5Rev3) {
        if (err) *err = "PID 0x0159 (Rev 3) is currently deferred (see D-010)";
        return false;
    }

    StatusReply status{};
    if (!probe_status(status, err)) return false;

    if (!force_upload && status.fpga_loaded) {
        log("FPGA firmware already loaded with matching checksum; skipping upload.");
        if (out_status) *out_status = status;
        return true;
    }

    const std::string path = firmware_path.empty() ? default_firmware_path(info_.pid) : firmware_path;
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs) {
        if (err) *err = "Cannot open firmware file: " + path;
        return false;
    }
    std::vector<uint8_t> fw((std::istreambuf_iterator<char>(ifs)),
                            std::istreambuf_iterator<char>());
    const uint16_t exp = expected_firmware_checksum(info_.pid);
    const uint16_t actual = calc_firmware_checksum(fw.data(), fw.size());
    if (exp != 0 && actual != exp) {
        char buf[128];
        std::snprintf(buf, sizeof(buf),
                      "Firmware checksum mismatch: got 0x%04x, expected 0x%04x (%s)",
                      actual, exp, path.c_str());
        if (err) *err = buf;
        return false;
    }

    if (!upload_firmware(fw, err)) return false;

    // Re-probe to confirm FPGA booted and reports expected checksum.
    StatusReply post{};
    if (!probe_status(post, err)) return false;
    if (out_status) *out_status = post;
    return true;
}

bool Device::set_threshold(uint8_t threshold, std::string* err) {
    const uint8_t pkt[4] = {0x15, threshold, 0x01, 0x00};
    current_cfg_.threshold = threshold;
    return bulk_out(pkt, 4, 500, err) >= 0;
}

bool Device::set_exposure(uint16_t exposure, std::string* err) {
    const uint16_t clamped = std::min<uint16_t>(exposure, 479);
    const uint8_t hi[6] = {0x23, 0x42, 0x08, static_cast<uint8_t>((clamped >> 8) & 0xFFu), 0x00, 0x00};
    const uint8_t lo[6] = {0x23, 0x42, 0x10, static_cast<uint8_t>(clamped & 0xFFu), 0x00, 0x00};
    current_cfg_.exposure = clamped;
    return bulk_out(hi, 6, 500, err) >= 0 && bulk_out(lo, 6, 500, err) >= 0;
}

bool Device::set_ir_intensity(uint8_t intensity, std::string* err) {
    const uint16_t val = encode_ir_intensity(intensity);
    const uint8_t pkt[5] = {0x19, 0x09, 0x10,
                            static_cast<uint8_t>((val >> 8) & 0xFFu),
                            static_cast<uint8_t>(val & 0xFFu)};
    current_cfg_.ir_intensity = intensity;
    return bulk_out(pkt, 5, 500, err) >= 0;
}

bool Device::set_status_leds(uint8_t mask, uint8_t brightness, std::string* err) {
    const uint8_t b = std::min<uint8_t>(brightness, 3);
    const uint8_t pkt[5] = {0x19, 0x04, 0x10, b, mask};
    current_cfg_.status_led_mask = mask;
    current_cfg_.status_led_bright = b;
    return bulk_out(pkt, 5, 500, err) >= 0;
}

bool Device::set_video_mode(VideoMode mode, std::string* err) {
    const uint8_t pkt[5] = {0x19, 0x03, 0x10, 0x00, static_cast<uint8_t>(mode)};
    current_cfg_.video_mode = mode;
    return bulk_out(pkt, 5, 500, err) >= 0;
}

bool Device::set_fps_percent(uint8_t fps_percent, std::string* err) {
    const uint8_t pkt[5] = {0x19, 0x20, 0x10, 0x00, fps_percent};
    current_cfg_.fps_percent = fps_percent;
    return bulk_out(pkt, 5, 500, err) >= 0;
}

bool Device::configure(const CameraConfig& cfg, std::string* err) {
    if (!set_threshold(cfg.threshold, err)) return false;
    if (!set_exposure(cfg.exposure, err)) return false;
    if (!set_ir_intensity(cfg.ir_intensity, err)) return false;
    if (!set_status_leds(cfg.status_led_mask, cfg.status_led_bright, err)) return false;
    if (!set_video_mode(cfg.video_mode, err)) return false;
    // Match CameraRev9::InitializeCamera: only write reg 0x20 when throttling below 100%.
    if (cfg.fps_percent != 0 && cfg.fps_percent < 100) {
        if (!set_fps_percent(cfg.fps_percent, err)) return false;
    }
    return true;
}

bool Device::start_streaming(std::string* err) {
    const uint8_t c12[1] = {0x12};
    const uint8_t c13[1] = {0x13};
    const uint8_t c14[2] = {0x14, 0x00};
    if (bulk_out(c12, 1, 500, err) < 0) return false;
    if (bulk_out(c13, 1, 500, err) < 0) return false;
    if (!set_ir_intensity(current_cfg_.ir_intensity, err)) return false;
    if (bulk_out(c14, 2, 500, err) < 0) return false;
    streaming_ = true;
    received_any_frame_ = false;
    consecutive_timeouts_ = 0;
    return true;
}

int Device::read_frame(Frame& out_frame,
                       int timeout_ms,
                       std::vector<uint8_t>* raw_out,
                       std::string* err) {
    if (!handle_) {
        if (err) *err = "Device not open";
        return -1;
    }
    const uint8_t ep = info_.ep_in_video != 0 ? info_.ep_in_video : info_.ep_in;
    int transferred = 0;
    int r = libusb_bulk_transfer(handle_, ep, rx_buf_.data(), static_cast<int>(rx_buf_.size()),
                                 &transferred, static_cast<unsigned int>(timeout_ms));
    if (r == LIBUSB_ERROR_TIMEOUT && transferred == 0) {
        ++consecutive_timeouts_;
        // TrackIR 5 suppresses USB frames when 0 pixels exceed threshold (empty FOV),
        // so timeouts are normal whenever the TrackClip is out of view.
        // Periodically verify the USB link is still alive (detects macOS sleep/wake
        // stalls or silent drops without falsely resetting an idle camera).
        const int eff_to = std::max(timeout_ms, 10);
        if (consecutive_timeouts_ * eff_to >= 3000) {
            consecutive_timeouts_ = 0;
            int cfg_val = 0;
            int chk = libusb_get_configuration(handle_, &cfg_val);
            if (chk != 0) {
                if (err) {
                    *err = std::string("USB health check failed after silence: ") + libusb_strerror(chk);
                }
                return -2;
            }
        }
        return 0;
    }
    if (r != 0 && r != LIBUSB_ERROR_TIMEOUT) {
        if (err) *err = std::string("read_frame bulk_in failed: ") + libusb_strerror(r);
        return -1;
    }
    if (raw_out) {
        raw_out->assign(rx_buf_.data(), rx_buf_.data() + transferred);
    }
    if (transferred <= 0) return 0;

    if (decode_frame(rx_buf_.data(), static_cast<size_t>(transferred), now_us(), out_frame)) {
        received_any_frame_ = true;
        consecutive_timeouts_ = 0;
        return 1;
    }
    // Non-video status packet or unexpected framing: log when verbose, don't crash.
    log("Non-frame packet (" + std::to_string(transferred) + " B): " +
        hex_dump(rx_buf_.data(), static_cast<size_t>(transferred), 32));
    return 0;
}

bool Device::reconnect_and_start(const std::string& firmware_path,
                                 const CameraConfig& cfg,
                                 int max_wait_ms,
                                 const volatile bool* stop_flag,
                                 std::string* err) {
    log("Reconnecting to TrackIR 5...");
    close();
    // Re-initialize libusb context cleanly after disconnect / sleep-wake.
    if (ctx_) {
        libusb_exit(ctx_);
        ctx_ = nullptr;
    }

    const auto start = std::chrono::steady_clock::now();
    while (true) {
        if (stop_flag && *stop_flag) {
            if (err) *err = "Reconnect cancelled";
            return false;
        }
        std::string open_err;
        if (open(target_pid_, &open_err)) {
            std::string init_err;
            if (ensure_firmware_loaded(firmware_path, false, nullptr, &init_err) &&
                configure(cfg, &init_err) &&
                start_streaming(&init_err)) {
                log("Reconnected and resumed streaming.");
                return true;
            }
            log("Reconnect init retry (" + init_err + ")");
            close();
        }
        if (max_wait_ms > 0) {
            const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                        std::chrono::steady_clock::now() - start)
                                        .count();
            if (elapsed_ms >= max_wait_ms) {
                if (err) *err = "Timed out waiting for TrackIR 5 to reconnect";
                return false;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
    }
}

bool Device::stop_and_shutdown(bool idle_fpga, std::string* err) {
    if (!handle_) return true;
    bool ok = true;

    // 1. Stop video capture (TurnVideoOff). Abort early if device is already unplugged.
    const uint8_t stop14[2] = {0x14, 0x01};
    const uint8_t stop13[2] = {0x13, 0x01};
    int r = bulk_out(stop14, 2, 200, err);
    if (r == LIBUSB_ERROR_NO_DEVICE) {
        streaming_ = false;
        received_any_frame_ = false;
        return true;
    }
    ok &= (r >= 0);
    for (int i = 1; i < 5; ++i) ok &= (bulk_out(stop14, 2, 200, err) >= 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    for (int i = 0; i < 2; ++i) ok &= (bulk_out(stop13, 2, 200, err) >= 0);
    for (int i = 0; i < 5; ++i) ok &= (bulk_out(stop14, 2, 200, err) >= 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    // 2. Turn IR & status LEDs OFF
    const uint8_t ir_off[5] = {0x19, 0x09, 0x10, 0x00, 0x00};
    const uint8_t led_off[5] = {0x19, 0x04, 0x10, 0x00, 0x00};
    const uint8_t legacy_off[3] = {0x10, 0x00, 0x80};
    const uint8_t c12[1] = {0x12};
    const uint8_t c13[1] = {0x13};
    ok &= (bulk_out(ir_off, 5, 200, err) >= 0);
    ok &= (bulk_out(led_off, 5, 200, err) >= 0);
    ok &= (bulk_out(legacy_off, 3, 200, err) >= 0);
    ok &= (bulk_out(c12, 1, 200, err) >= 0);
    ok &= (bulk_out(c13, 1, 200, err) >= 0);

    // 3. Optionally put FPGA into unconfigured idle state ([0x1B])
    if (idle_fpga) {
        const uint8_t c1b[1] = {0x1B};
        ok &= (bulk_out(c1b, 1, 200, err) >= 0);
    }

    drain_in(20, 4);
    streaming_ = false;
    received_any_frame_ = false;
    consecutive_timeouts_ = 0;
    return ok;
}

}  // namespace trackir5
