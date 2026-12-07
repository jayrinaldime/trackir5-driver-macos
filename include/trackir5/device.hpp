#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "trackir5/types.hpp"

struct libusb_context;
struct libusb_device_handle;

namespace trackir5 {

class Device {
public:
    Device();
    ~Device();

    Device(const Device&) = delete;
    Device& operator=(const Device&) = delete;

    void set_verbose(bool verbose) { verbose_ = verbose; }

    // Enumerate all connected NaturalPoint TrackIR 5 devices (0x131D:0x0157/0x0158/0x0159).
    std::vector<DeviceInfo> enumerate(std::string* err = nullptr);

    // Open the first matching TrackIR 5 device (or specific PID if pid != 0).
    bool open(uint16_t pid = 0, std::string* err = nullptr);
    void close();

    bool is_open() const { return handle_ != nullptr; }
    const DeviceInfo& info() const { return info_; }

    // Drain any stale pending packets on Bulk IN.
    int drain_in(int timeout_ms = 20, int max_reads = 8);

    // Low-level Bulk OUT / Bulk IN helpers.
    int bulk_out(const uint8_t* data, int len, int timeout_ms = 1000, std::string* err = nullptr);
    int bulk_in(uint8_t* buf, int max_len, int timeout_ms = 250, std::string* err = nullptr);

    // Step 1: Query MCU version (0x16) and FPGA status/checksum (0x12, 0x13, 0x1D).
    bool probe_status(StatusReply& out_status, std::string* err = nullptr);

    // Step 2: Upload FPGA firmware blob to RAM via 0x1B -> 0x1C chunks -> boot sequence.
    bool upload_firmware(const std::vector<uint8_t>& firmware, std::string* err = nullptr);

    // Convenience: Load firmware file from path (or default cache) and upload if needed.
    bool ensure_firmware_loaded(const std::string& firmware_path,
                                bool force_upload,
                                StatusReply* out_status = nullptr,
                                std::string* err = nullptr);

    // Step 3: Configure threshold, exposure, IR LED intensity, status LEDs, video mode, FPS.
    bool configure(const CameraConfig& cfg, std::string* err = nullptr);

    // Live runtime updates (safe while streaming).
    bool set_threshold(uint8_t threshold, std::string* err = nullptr);
    bool set_exposure(uint16_t exposure, std::string* err = nullptr);
    bool set_ir_intensity(uint8_t intensity, std::string* err = nullptr);
    bool set_status_leds(uint8_t mask, uint8_t brightness = 2, std::string* err = nullptr);
    bool set_video_mode(VideoMode mode, std::string* err = nullptr);
    bool set_fps_percent(uint8_t fps_percent, std::string* err = nullptr);

    // Step 4: Start 120 Hz streaming.
    bool start_streaming(std::string* err = nullptr);

    // Read & decode next frame (skips non-video packets cleanly).
    // Returns:
    //   1 = frame decoded
    //   0 = timeout / non-video packet
    //  -1 = USB disconnect / I/O error (call reconnect_and_start)
    //  -2 = stream stall (e.g. post macOS sleep/wake silent hang; call reconnect_and_start)
    int read_frame(Frame& out_frame,
                   int timeout_ms = 100,
                   std::vector<uint8_t>* raw_out = nullptr,
                   std::string* err = nullptr);

    // Cleanly close any stale handle, wait up to max_wait_ms (<=0 = wait until stop_flag)
    // for TrackIR 5 to reappear, re-open, ensure FPGA firmware is loaded, configure, and start.
    bool reconnect_and_start(const std::string& firmware_path,
                             const CameraConfig& cfg,
                             int max_wait_ms = 10000,
                             const volatile bool* stop_flag = nullptr,
                             std::string* err = nullptr);

    // Step 7: Mandatory clean shutdown (stops video, turns IR & status LEDs OFF, idles FPGA via 0x1B).
    bool stop_and_shutdown(bool idle_fpga = true, std::string* err = nullptr);

    // Default macOS firmware cache path for a given PID.
    static std::string default_firmware_path(uint16_t pid);

private:
    bool ensure_context(std::string* err);
    void log(const std::string& msg) const;

    libusb_context* ctx_ = nullptr;
    libusb_device_handle* handle_ = nullptr;
    bool interface_claimed_ = false;
    bool streaming_ = false;
    bool received_any_frame_ = false;
    int consecutive_timeouts_ = 0;
    bool verbose_ = false;
    uint16_t target_pid_ = 0;
    DeviceInfo info_{};
    CameraConfig current_cfg_{};
    std::vector<uint8_t> rx_buf_;
};

}  // namespace trackir5
