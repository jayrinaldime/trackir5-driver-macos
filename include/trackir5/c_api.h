#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct tir5_device tir5_device_t;

typedef struct tir5_device_info {
    uint16_t vid;
    uint16_t pid;
    uint16_t bcd_device;
    uint8_t ep_out;
    uint8_t ep_in;
    uint8_t ep_in_video;
    char product[128];
    char serial[64];
} tir5_device_info_t;

typedef struct tir5_config {
    uint8_t threshold;
    uint16_t exposure;
    uint8_t ir_intensity;
    uint8_t status_led_mask;
    uint8_t status_led_bright;
    uint8_t video_mode;   // 5 = PrecisionSegment, 0 = BinarySegment
    uint8_t fps_percent;  // 100, 50, 25
} tir5_config_t;

typedef struct tir5_blob {
    float x;
    float y;
    int32_t area;
    int64_t total_weight;
    uint16_t min_x;
    uint16_t max_x;
    uint16_t min_y;
    uint16_t max_y;
    uint32_t segment_count;
} tir5_blob_t;

#define TIR5_MAX_BLOBS 32

typedef struct tir5_frame {
    uint8_t frame_id;
    uint8_t flags;
    uint8_t mode;
    uint32_t raw_size;
    uint32_t segment_count;
    uint64_t timestamp_us;
    uint32_t blob_count;
    tir5_blob_t blobs[TIR5_MAX_BLOBS];
} tir5_frame_t;

tir5_device_t* tir5_create(void);
void tir5_destroy(tir5_device_t* dev);
void tir5_set_verbose(tir5_device_t* dev, int verbose);

int tir5_open(tir5_device_t* dev, uint16_t pid);
void tir5_close(tir5_device_t* dev);
int tir5_get_info(tir5_device_t* dev, tir5_device_info_t* out_info);

int tir5_ensure_firmware(tir5_device_t* dev, const char* firmware_path, int force_upload);
int tir5_configure(tir5_device_t* dev, const tir5_config_t* cfg);
int tir5_set_threshold(tir5_device_t* dev, uint8_t threshold);
int tir5_set_exposure(tir5_device_t* dev, uint16_t exposure);
int tir5_set_ir_intensity(tir5_device_t* dev, uint8_t intensity);
int tir5_set_status_leds(tir5_device_t* dev, uint8_t mask, uint8_t brightness);
int tir5_start(tir5_device_t* dev);
// Returns: 1 = frame decoded, 0 = timeout, -1 = USB disconnect/error, -2 = stream stall
int tir5_read_frame(tir5_device_t* dev, tir5_frame_t* out_frame, int timeout_ms);
int tir5_reconnect_and_start(tir5_device_t* dev,
                             const char* firmware_path,
                             const tir5_config_t* cfg,
                             int max_wait_ms);
int tir5_stop_and_shutdown(tir5_device_t* dev, int idle_fpga);

const char* tir5_last_error(tir5_device_t* dev);

#ifdef __cplusplus
}
#endif
