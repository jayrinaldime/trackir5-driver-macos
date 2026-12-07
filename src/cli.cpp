#include "trackir5/device.hpp"
#include "trackir5/protocol.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>

namespace {

volatile bool g_stop_flag = false;

void handle_signal(int) {
    g_stop_flag = true;
}

void print_usage(const char* prog) {
    std::printf(
        "Usage: %s <command> [options]\n"
        "\n"
        "Commands:\n"
        "  list                      List connected TrackIR 5 USB devices\n"
        "  probe                     Open device and query MCU + FPGA status/checksum\n"
        "  init [--fw <path>] [--force]  Ensure FPGA firmware is loaded and verified\n"
        "  stream [options]          Init, enable IR LEDs, and stream live 2D IR dots\n"
        "  off                       Stop streaming, turn IR/status LEDs off, idle FPGA\n"
        "\n"
        "Stream Options:\n"
        "  --fw <path>               Path to .rbf firmware (default: macOS cache)\n"
        "  --force-upload            Upload firmware even if checksum already matches\n"
        "  --threshold <0..255>      Pixel threshold (default: 150)\n"
        "  --exposure <0..479>       CMOS exposure (default: 479)\n"
        "  --ir <0..15>              IR LED intensity (default: 10, 0 = off)\n"
        "  --mode <0|5>              Video mode: 5=precision (default), 0=binary\n"
        "  --seconds <N>             Stop automatically after N seconds (default: 0 = until Ctrl-C)\n"
        "  --no-reconnect            Exit immediately on USB disconnect instead of auto-reconnecting\n"
        "  --dump-raw <N>            Print hex dump of first N raw Bulk IN transfers\n"
        "  --json                    Emit one JSON line per frame (for Python / Web UI)\n"
        "  --verbose                 Verbose USB trace logging to stderr\n",
        prog);
}

void print_status(const trackir5::StatusReply& st, uint16_t pid) {
    const uint16_t exp = trackir5::expected_firmware_checksum(pid);
    std::printf("MCU reply    : %s", st.has_mcu_reply ? "OK" : "NONE");
    if (st.has_mcu_reply) {
        std::printf(" (len=%zu, version=0x%02x, raw=[%s])",
                    st.raw_mcu_reply.size(), st.mcu_version,
                    trackir5::hex_dump(st.raw_mcu_reply.data(), st.raw_mcu_reply.size()).c_str());
    }
    std::printf("\n");

    std::printf("FPGA reply   : %s", st.has_fpga_reply ? "OK" : "NONE");
    if (st.has_fpga_reply) {
        std::printf(" (len=%zu, csum=0x%04x, expected=0x%04x, loaded=%s, raw=[%s])",
                    st.raw_fpga_reply.size(), st.fpga_checksum, exp,
                    st.fpga_loaded ? "YES" : "NO",
                    trackir5::hex_dump(st.raw_fpga_reply.data(), st.raw_fpga_reply.size()).c_str());
    }
    std::printf("\n");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        print_usage(argv[0]);
        return 1;
    }

    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    const std::string cmd = argv[1];
    std::string fw_path;
    bool force_upload = false;
    bool verbose = false;
    bool json_mode = false;
    bool auto_reconnect = true;
    double max_seconds = 0.0;
    int dump_raw = 0;
    trackir5::CameraConfig cfg{};

    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--verbose" || a == "-v") {
            verbose = true;
        } else if (a == "--force" || a == "--force-upload") {
            force_upload = true;
        } else if (a == "--json") {
            json_mode = true;
        } else if (a == "--no-reconnect") {
            auto_reconnect = false;
        } else if (a == "--fw" && i + 1 < argc) {
            fw_path = argv[++i];
        } else if (a == "--threshold" && i + 1 < argc) {
            cfg.threshold = static_cast<uint8_t>(std::atoi(argv[++i]));
        } else if (a == "--exposure" && i + 1 < argc) {
            cfg.exposure = static_cast<uint16_t>(std::atoi(argv[++i]));
        } else if (a == "--ir" && i + 1 < argc) {
            cfg.ir_intensity = static_cast<uint8_t>(std::atoi(argv[++i]));
        } else if (a == "--mode" && i + 1 < argc) {
            int m = std::atoi(argv[++i]);
            cfg.video_mode = (m == 0) ? trackir5::VideoMode::BinarySegment
                                      : trackir5::VideoMode::PrecisionSegment;
        } else if (a == "--seconds" && i + 1 < argc) {
            max_seconds = std::atof(argv[++i]);
        } else if (a == "--dump-raw" && i + 1 < argc) {
            dump_raw = std::atoi(argv[++i]);
        } else {
            std::fprintf(stderr, "Unknown option: %s\n", a.c_str());
            return 1;
        }
    }

    trackir5::Device dev;
    dev.set_verbose(verbose);
    std::string err;

    if (cmd == "list") {
        auto list = dev.enumerate(&err);
        if (!err.empty()) {
            std::fprintf(stderr, "Error: %s\n", err.c_str());
            return 1;
        }
        if (list.empty()) {
            std::printf("No TrackIR 5 devices found.\n");
            return 0;
        }
        for (size_t i = 0; i < list.size(); ++i) {
            const auto& d = list[i];
            std::printf("[%zu] VID=0x%04x PID=0x%04x bcdDevice=0x%04x bus=%u addr=%u "
                        "EP_OUT=0x%02x(%uB) EP_IN=0x%02x(%uB) product=\"%s\" serial=\"%s\"\n",
                        i, d.vid, d.pid, d.bcd_device, d.bus, d.address,
                        d.ep_out, d.max_packet_out, d.ep_in, d.max_packet_in,
                        d.product.c_str(), d.serial.c_str());
        }
        return 0;
    }

    if (!dev.open(0, &err)) {
        std::fprintf(stderr, "Error opening TrackIR 5: %s\n", err.c_str());
        return 1;
    }

    if (cmd == "probe") {
        trackir5::StatusReply st{};
        if (!dev.probe_status(st, &err)) {
            std::fprintf(stderr, "Probe failed: %s\n", err.c_str());
            return 1;
        }
        print_status(st, dev.info().pid);
        return 0;
    }

    if (cmd == "off") {
        if (!dev.stop_and_shutdown(true, &err)) {
            std::fprintf(stderr, "Shutdown warning: %s\n", err.c_str());
            return 1;
        }
        std::printf("TrackIR 5 stopped, IR LEDs OFF, FPGA idled.\n");
        return 0;
    }

    if (cmd == "init") {
        trackir5::StatusReply st{};
        if (!dev.ensure_firmware_loaded(fw_path, force_upload, &st, &err)) {
            std::fprintf(stderr, "Init failed: %s\n", err.c_str());
            return 1;
        }
        print_status(st, dev.info().pid);
        return st.fpga_loaded ? 0 : 2;
    }

    if (cmd == "stream") {
        trackir5::StatusReply st{};
        if (!dev.ensure_firmware_loaded(fw_path, force_upload, &st, &err)) {
            std::fprintf(stderr, "Firmware init failed: %s\n", err.c_str());
            return 1;
        }
        if (!json_mode) print_status(st, dev.info().pid);

        if (!dev.configure(cfg, &err)) {
            std::fprintf(stderr, "Configure failed: %s\n", err.c_str());
            dev.stop_and_shutdown(true);
            return 1;
        }
        if (!dev.start_streaming(&err)) {
            std::fprintf(stderr, "Start streaming failed: %s\n", err.c_str());
            dev.stop_and_shutdown(true);
            return 1;
        }

        const auto t_start = std::chrono::steady_clock::now();
        auto t_last_report = t_start;
        uint64_t total_frames = 0;
        uint64_t window_frames = 0;
        uint64_t total_timeouts = 0;
        uint64_t raw_dumped = 0;
        uint64_t dropped_ids = 0;
        uint64_t reconnects = 0;
        bool has_prev_id = false;
        uint8_t prev_id = 0;

        trackir5::Frame frame{};
        std::vector<uint8_t> raw_buf;

        while (!g_stop_flag) {
            if (max_seconds > 0.0) {
                double elapsed = std::chrono::duration<double>(
                                     std::chrono::steady_clock::now() - t_start)
                                     .count();
                if (elapsed >= max_seconds) break;
            }

            std::vector<uint8_t>* raw_ptr = (raw_dumped < static_cast<uint64_t>(dump_raw)) ? &raw_buf : nullptr;
            int rc = dev.read_frame(frame, 100, raw_ptr, &err);
            if (raw_ptr && !raw_buf.empty()) {
                ++raw_dumped;
                std::fprintf(stderr, "[raw #%llu] rc=%d len=%zu bytes=[%s]\n",
                             static_cast<unsigned long long>(raw_dumped), rc, raw_buf.size(),
                             trackir5::hex_dump(raw_buf.data(), raw_buf.size(), 64).c_str());
            }
            if (rc < 0) {
                std::fprintf(stderr, "[trackir5] %s (rc=%d)\n", err.c_str(), rc);
                if (!auto_reconnect || g_stop_flag) break;
                std::fprintf(stderr, "[trackir5] Attempting automatic reconnect...\n");
                int wait_ms = (max_seconds > 0.0) ? 5000 : 0;
                if (dev.reconnect_and_start(fw_path, cfg, wait_ms, &g_stop_flag, &err)) {
                    ++reconnects;
                    has_prev_id = false;
                    std::fprintf(stderr, "[trackir5] Reconnected (#%llu) and resumed streaming.\n",
                                 static_cast<unsigned long long>(reconnects));
                    continue;
                }
                std::fprintf(stderr, "[trackir5] Reconnect aborted: %s\n", err.c_str());
                break;
            }
            if (rc == 0) {
                ++total_timeouts;
                continue;
            }

            ++total_frames;
            ++window_frames;
            if (has_prev_id) {
                uint8_t delta = static_cast<uint8_t>(frame.frame_id - prev_id);
                if (delta > 1) dropped_ids += (delta - 1);
            }
            prev_id = frame.frame_id;
            has_prev_id = true;

            if (json_mode) {
                std::printf("{\"t_us\":%llu,\"fid\":%u,\"mode\":%u,\"segs\":%zu,\"blobs\":[",
                            static_cast<unsigned long long>(frame.timestamp_us),
                            frame.frame_id, frame.mode, frame.segments.size());
                for (size_t i = 0; i < frame.blobs.size(); ++i) {
                    const auto& b = frame.blobs[i];
                    if (i > 0) std::printf(",");
                    std::printf("{\"x\":%.3f,\"y\":%.3f,\"area\":%d,\"w\":%lld}",
                                b.x, b.y, b.area, static_cast<long long>(b.total_weight));
                }
                std::printf("]}\n");
                std::fflush(stdout);
            } else {
                const auto now = std::chrono::steady_clock::now();
                const double dt = std::chrono::duration<double>(now - t_last_report).count();
                if (dt >= 0.25) {
                    const double fps = static_cast<double>(window_frames) / dt;
                    std::printf("FPS=%6.1f | fid=%3u | mode=%u | segs=%3zu | blobs=%zu",
                                fps, frame.frame_id, frame.mode,
                                frame.segments.size(), frame.blobs.size());
                    for (size_t i = 0; i < frame.blobs.size() && i < 6; ++i) {
                        const auto& b = frame.blobs[i];
                        std::printf(" | #%zu(%.2f,%.2f a=%d)", i, b.x, b.y, b.area);
                    }
                    std::printf("\n");
                    std::fflush(stdout);
                    t_last_report = now;
                    window_frames = 0;
                }
            }
        }

        const double total_s = std::chrono::duration<double>(
                                   std::chrono::steady_clock::now() - t_start)
                                   .count();
        dev.stop_and_shutdown(true);
        if (!json_mode) {
            std::printf("Stopped cleanly. frames=%llu avg_fps=%.1f dropped=%llu timeouts=%llu elapsed=%.2fs\n",
                        static_cast<unsigned long long>(total_frames),
                        total_s > 0.0 ? static_cast<double>(total_frames) / total_s : 0.0,
                        static_cast<unsigned long long>(dropped_ids),
                        static_cast<unsigned long long>(total_timeouts),
                        total_s);
        }
        return 0;
    }

    print_usage(argv[0]);
    return 1;
}
