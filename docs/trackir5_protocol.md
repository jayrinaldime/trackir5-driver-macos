# TrackIR 5 macOS Driver — End-to-End USB & 6DoF Specification (`specs.md`)

> **Status:** v2.2 (Clean-room specification derived from static analysis of `TrackIR_5.5.3.exe` / `TrackIR5.exe v5.5.3.317`, live physical `0x131D:0x0158` USB & optical verification in Epic 2, 6DoF/3DoF engine & profile curves in Epic 3, and offline Web Visualizer in [`docs/visualizer_specs.md`](./docs/visualizer_specs.md)).  
> **Next Milestone:** Epic 2 Architecture Decision Gate & Epic 4 (X-Plane 12 `arm64` integration).

This document describes the complete end-to-end pipeline required to:
1. Identify the TrackIR 5 hardware revision and extract its firmware locally
2. Start the device (handshake, FPGA firmware upload, sensor/IR LED config, start streaming)
3. Receive each 120 Hz frame over USB Bulk IN
4. Decode raw bytes into subpixel 2D IR dot coordinates `(u, v)`
5. Convert the 3 reflected 2D IR dots into smooth, recentered 6DoF head pose `(Yaw, Pitch, Roll, X, Y, Z)`
6. Stop streaming and shut down cleanly (IR LEDs & FPGA off)

---

## 1. Hardware Identification & USB Transport

### 1.1 Supported USB IDs (Vendor ID `0x131D` — NaturalPoint)

| USB VID | USB PID | Internal Class | Revision | Firmware Upload? | Command Wire Format |
| --- | --- | --- | --- | --- | --- |
| `0x131D` | **`0x0157`** | `CameraRev9` | TrackIR 5 Rev 1 | **Yes** (`36,076` B, csum `0xACA5`) | Plaintext variable-length (`1..62` B) |
| `0x131D` | **`0x0158`** | `CameraRev18` | TrackIR 5 Rev 2 | **Yes** (`36,145` B, csum `0x5792`) | Plaintext variable-length (`1..62` B) |
| `0x131D` | **`0x0159`** | `CameraRev35` | TrackIR 5 Rev 3 | **No** (built-in) | Fixed **24-byte XOR-obfuscated** |

### 1.2 USB Endpoints & Transfer Mode (Verified on Physical `0x0158` Unit in Story 1.2)
- **100% USB Bulk transfers** (zero USB control transfers for commands, firmware, or frames).
- **No USB re-enumeration** after firmware upload — VID, PID, and open handles remain unchanged.
- **Verified Physical Descriptor (`0x131D:0x0158`, `bcdDevice 0x0200`, Full Speed 12 Mbps):**
  - Configuration `1` (`wTotalLength = 32`, `MaxPower = 366 mA`), Interface `0` (class `0x00/0x00/0x00`, unclaimed by any macOS kernel driver; non-root `libusb_open` + `libusb_claim_interface(0)` succeeds directly).
  - **2 Bulk Endpoints (`bNumEndpoints = 2`, no Pipe 2):**
    - **Pipe 0 — `0x01` (EP 1 OUT, Bulk, `wMaxPacketSize = 64` B):** All host-to-device commands and 62-byte firmware chunks (`0x1C`).
    - **Pipe 1 — `0x82` (EP 2 IN, Bulk, `wMaxPacketSize = 64` B):** All control/status replies (`0x50`, `0x20`) **and** all 120 Hz video/IR frames (`(buf[1] & 0xF0) == 0x10`).
  - *(Note: If a future unit exposes ≥ 3 pipes, Pipe 2 is Bulk IN #2 for video frames.)*
- **Frame delimiter:** Each command reply or video frame is delivered as a **single USB Bulk IN transfer** terminated by a USB short packet (or ZLP). Always submit large Bulk IN reads (e.g., `64 KB`) with short transfers allowed.

---

## 2. Local Firmware Extraction (Rev 1 & Rev 2 Only)

No proprietary firmware is stored in this repository. Extract the raw Altera compressed `.rbf` FPGA bitstream locally from the user's `TrackIR_5.5.3.exe` (`SHA-256: d1b00c9321a010069673764cef0fe26a5aac5ea973eb1d3884263616a77c6adb`):

1. Carve `WixAttachedContainer` CAB at `TrackIR_5.5.3.exe[0x00173a80 : 0x00173a80 + 105131101]`.
2. Unpack `a2` (`TrackIR_Installer.msi`) from that CAB.
3. Extract `Cab.cab` from `TrackIR_Installer.msi[0x00097000 : 0x00097000 + 89884669]` and unpack `TrackIR5.exe`.
4. Slice the firmware blob directly from `TrackIR5.exe`:

| Target PID | `TrackIR5.exe` Raw Offset | Length | Expected 16-bit Checksum | Blob SHA-256 |
| --- | --- | --- | --- | --- |
| `0x0157` (Rev 1) | `0x00537350` | `36,076` B (`0x8cec`) | **`0xACA5`** | `5fd3028f8556edd6a5309acc95220e3375c6d58a8f2515f37b963cc430ff79a7` |
| `0x0158` (Rev 2) | `0x009506b8` | `36,145` B (`0x8d31`) | **`0x5792`** | `8e64e7693c7b99fd1e91d93e67755f62a9851c3a0d6627973c942fffa83146f3` |

**Firmware Checksum Algorithm (`CalcFirmwareChecksum`):**
```c
uint16_t calc_firmware_checksum(const uint8_t *data, size_t len) {
    uint32_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        uint32_t b = data[i];
        sum += b;
        sum ^= (b << 4);
    }
    return (uint16_t)(sum & 0xFFFF);
}
```

---

## 3. Starting the Device

### 3.1 Rev 1 (`0x0157`) & Rev 2 (`0x0158`) Startup Sequence

All outgoing writes go to **Bulk OUT (Pipe 0)**; replies are read from **Bulk IN (Pipe 1)**.

#### Step 1: Handshake & Check if FPGA Firmware Is Already Loaded *(Verified Live on `0x0158` in Story 2.3)*
1. **Query MCU firmware version:**
   - Send Bulk OUT (`0x01`): `[0x16]` (1 byte)
   - Expect 4-byte raw Bulk IN (`0x82`) reply: `[0x04, 0x50, 0x03, 0x06]` (`raw[0] == 4` total length, `(raw[1] & 0xF0) == 0x50`, `raw[2] == 0x03` major version).
2. **Query FPGA status & loaded checksum:**
   - Send Bulk OUT (`0x01`): `[0x12]` (1 byte — clear video)
   - Send Bulk OUT (`0x01`): `[0x13]` (1 byte — stop stream)
   - Send Bulk OUT (`0x01`): `[0x1D]` (1 byte — read status/checksum)
   - Expect 7-byte raw Bulk IN (`0x82`) reply: `[0x07, 0x20, 0x01, 0x01, csum_hi, csum_lo, 0x02]` (`raw[0] == 7`, `(raw[1] & 0xF0) == 0x20`).
   - Extract big-endian 16-bit loaded checksum from **`raw[4]` and `raw[5]`**:
     ```c
     uint16_t dev_csum = ((uint16_t)raw[4] << 8) | raw[5];
     ```
   - **If `dev_csum == expected_csum`** (`0xACA5` for `0x0157`, `0x5792` for `0x0158`): FPGA is already loaded → **skip Step 2** and jump directly to Step 3! *(Cold boot returns `0x0000`.)*

#### Step 2: Upload FPGA Firmware to RAM (Cold Start Only)
1. **Enter FPGA load mode:**
   - Send Bulk OUT: `[0x1B]` (1 byte)
2. **Stream firmware in chunks of up to 60 bytes (`0x3C`):**
   ```c
   for (size_t off = 0; off < fw_len; off += 60) {
       uint8_t n = (uint8_t)((fw_len - off < 60) ? (fw_len - off) : 60);
       uint8_t pkt[62];
       pkt[0] = 0x1C;
       pkt[1] = n;
       memcpy(&pkt[2], &fw[off], n);
       usb_bulk_out(ep_out, pkt, 2 + n);
   }
   ```
   *(602 packets for Rev 1; 603 packets for Rev 2.)*
3. **Post-upload FPGA boot & register init:**
   - Send Bulk OUT: `[0x19, 0x05, 0x10, 0x10, 0x00]` (5 bytes — FPGA init register `0x05 = 0x1000`)
   - Send Bulk OUT: `[0x12]` (1 byte)
   - Send Bulk OUT: `[0x13]` (1 byte)
   - Send Bulk OUT: `[0x1D]` (1 byte — finalize/boot FPGA)
   - Send Bulk OUT: `[0x20]` (1 byte — post-boot status ack)

#### Step 3: Configure Sensor, IR LEDs & Tracking Mode (`InitializeCamera`)
Send the following Bulk OUT packets in order:

| Order | Parameter | Bulk OUT Bytes | Meaning / Notes |
| --- | --- | --- | --- |
| 1 | **Threshold** | `[0x15, thresh, 0x01, 0x00]` | `thresh` in `0..255` (default `0x96` = `150`) |
| 2a | **Exposure (hi)** | `[0x23, 0x42, 0x08, (exp >> 8) & 0xFF, 0x00, 0x00]` | CMOS I2C `0x42`, reg `0x08`; `exp` clamped `0..479` (default `479` = `0x01DF`) |
| 2b | **Exposure (lo)** | `[0x23, 0x42, 0x10, exp & 0xFF, 0x00, 0x00]` | CMOS I2C `0x42`, reg `0x10` |
| 3 | **IR LED Intensity** | `[0x19, 0x09, 0x10, hi, lo]` | For passive TrackClip: `val = ((intensity & ~1) << 7) | 1` if `intensity > 0`, else `0x0000`. Default `intensity = 10` → `0x0501` (`[0x19, 0x09, 0x10, 0x05, 0x01]`). Max `14..15` → `0x0701`. |
| 4 | **Status LEDs** | `[0x19, 0x04, 0x10, bright, led_mask]` | Side bezel LEDs (`bright`: `0`=max..`3`=dim). Verified on `0x0158` (facing user): `0x20`=left green, `0x02`=right green, **`0x22`=both green**, `0x01`/`0x10`=red (both sides), `0x00`=all off. See [`docs/status_leds.md`](./docs/status_leds.md) for optional smart tracking LED feedback & settings. |
| 5 | **Video Mode** | `[0x19, 0x03, 0x10, 0x00, 0x05]` | **`0x05` = Precision-Segment Mode** (8-byte grayscale-weighted segments, recommended). `0x00` = 4-byte binary Segment Mode. |
| *(opt)* | **Frame Rate** | `[0x19, 0x20, 0x10, 0x00, 0x64]` | `0x64` = `100%` (120 Hz); also supports `0x32` (50%) / `0x19` (25%) |
| *(opt)* | **ROI Window** | `[0x19, 0x08..0x0B, 0x0F, hi, lo]` | 1-indexed `x1+1`, `x2+1`, `y1+1`, `y2+1` (default full `640 × 480`) |

#### Step 4: Start 120 Hz Streaming (`Start`)
1. Send Bulk OUT: `[0x12]`
2. Send Bulk OUT: `[0x13]`
3. Send Bulk OUT: `[0x19, 0x09, 0x10, hi, lo]` *(ensures IR illumination LEDs are ON)*
4. Send Bulk OUT: `[0x14, 0x00]` *(starts 120 Hz IR frame capture!)*

---

### 3.2 Rev 3 (`0x0159`) Differences *(Deferred / Incomplete — see `D-010` & `ISSUE-02`)*
> **Warning:** Physical hardware was verified as Rev 2 (`0x0158`) in Story 1.2. This Rev 3 (`0x0159`) section is **incomplete** (missing the 4-state `0x1A` authentication handshake and exact `Build24BStatePacket` layout) and deferred unless `0x0159` support is later needed.
- **Skip Steps 1 & 2 completely** (no FPGA firmware upload).
- Every Bulk OUT packet is **24 bytes (`0x18`)** obfuscated as follows:
  1. **Config (`0x19`) / I2C (`0x23`) / RegRead (`0x1F`) payload builder:**
     ```c
     fill_random(pkt, 24);
     uint8_t idx = rand_range(6, 14); // 0x06..0x0E
     pkt[0] = opcode;                 // 0x19, 0x23, or 0x1F
     pkt[1] = (pkt[1] & ~0x08) | (idx & 0x08);
     pkt[2] = (pkt[2] & ~0x04) | (idx & 0x04);
     pkt[3] = (pkt[3] & ~0x02) | (idx & 0x02);
     pkt[4] = (pkt[4] & ~0x01) | (idx & 0x01);
     pkt[idx - 1] = arg1 ^ pkt[0x13]; // val_hi (0x19) / i2c_reg (0x23)
     pkt[idx    ] = arg0 ^ pkt[0x10]; // reg    (0x19) / i2c_addr (0x23)
     pkt[idx + 1] = arg2 ^ pkt[0x12]; // val_lo (0x19) / i2c_val (0x23)
     ```
  2. **State-machine command (`0x1A`):** Same `idx` encoding in `pkt[1..4]`, with `(state_cmd << 4) ^ (pkt[0x10] & 0xF0)` in the upper nibble of `pkt[idx]` (`0x04` = Start Video, `0x05` = Turn Video Off, `0x06` = Stop/Clear, `0x07` = Status, `0x0E` = Soft Reset, `0x00` = Close).
  3. **Outer opcode mask (`SendPacket`, applied to every 24-byte packet):**
     ```c
     uint8_t hi = rand_range(1, 15), lo = rand_range(1, 15);
     pkt[0x11] = (hi << 4) | lo;
     pkt[0]    = pkt[0] ^ pkt[lo] ^ pkt[hi] ^ 0x69;
     ```
- **Register differences on Rev 3:** Threshold is `thresh * 2` written to `reg 0x05`; IR LEDs are binary `0`/`1` written to `reg 0x09`; Exposure uses 5 I2C writes (`0x35/0x02..0x00`, `0x3B/0x8F..0x8E`); Start sends state command `0x04` followed by IR LEDs ON (`reg 0x09 = 1`).

---

## 4. Getting Each Frame

Once `[0x14, 0x00]` (or Rev 3 state `0x04`) is sent, the TrackIR 5 streams frames continuously at **120 Hz** (~8.33 ms/frame) on **Bulk IN** (Pipe 2 if present, otherwise Pipe 1):

1. Issue a Bulk IN read of up to `65,536` bytes (`ShortTransferOk`). Each completed transfer returns **one complete frame** `buf[0 .. total_len - 1]`.
2. **Validate the frame envelope (`total_len >= 8`):**
   ```
   Offset:   0          1        2        3         4 .. (total_len-5)     (total_len-4) .. (total_len-1)
          +----------+--------+--------+---------+----------------------+----------------------------------+
   Field: | frame_id | flags  |  mode  | hdr_xor |       payload        |        payload_len (BE u32)      |
          +----------+--------+--------+---------+----------------------+----------------------------------+
   ```
   - Verify header XOR checksum:
     ```c
     if ((uint8_t)(buf[0] ^ buf[1] ^ buf[2] ^ 0xAA) != buf[3]) {
         // corrupted frame -> drop
     }
     ```
   - Verify trailer length:
     ```c
     uint32_t payload_len = ((uint32_t)buf[total_len - 4] << 24)
                          | ((uint32_t)buf[total_len - 3] << 16)
                          | ((uint32_t)buf[total_len - 2] <<  8)
                          |  (uint32_t)buf[total_len - 1];
     if (payload_len != total_len - 8) {
         // truncated or invalid frame -> drop
     }
     ```
   - Track dropped frames using `frame_id = buf[0]` (`uint8_t`, wraps `0..255`).
   - Dispatch payload `&buf[4]` (length `payload_len`) according to `mode = buf[2]`.
   - *(Note: all 3 revisions `0x0157`/`0x0158`/`0x0159` use this exact same inbound frame format!)*

---

## 5. Interpreting Each Frame into 2D IR Dots

The TrackIR 5 image sensor is **`640 × 480` pixels** (`x ∈ [0, 639]`, `y ∈ [0, 479]`, origin `(0, 0)` at top-left, `+X` right, `+Y` down, principal point `(320.0, 240.0)`).

### Step 1: Unpack Horizontal Scanline Segments

#### Mode 5 (`buf[2] == 5`, Default — 8 Bytes per Grayscale-Weighted Segment)
The FPGA sends `payload_len / 8` segments (capped at `4,000`), sorted in raster order (`y` ascending, `x_start` ascending). Each 8-byte record `s[0..7]` unpacks as:

```
Byte:     s[0]        s[1]        s[2]        s[3]        s[4]        s[5]        s[6]        s[7]
Bits:  [7......0] [7..6|5....0] [7..5|4....0] [7..3|2..0] [7......0] [7......0] [7|6......0] [7......0]
       |<-x_st->| |x_st|<- y -->|<-y->|<width>|width|<----- weighted_dx (20 bits) ----->|<- intensity_sum (15b)->|
```

```c
typedef struct {
    uint16_t x_start;        // 10-bit: 0..639
    uint16_t x_end;          // inclusive: x_start + width - 1
    uint16_t y;              //  9-bit: 0..479
    uint16_t width;          // 10-bit: 1..640
    uint32_t weighted_dx;    // 20-bit: sum_{k=0}^{w-1} (k * I[x_start + k])  (RELATIVE to x_start!)
    uint16_t intensity_sum;  // 15-bit: sum_{k=0}^{w-1} I[x_start + k]
} Segment;

Segment decode_mode5_segment(const uint8_t s[8]) {
    Segment seg;
    seg.x_start       = ((uint16_t)s[0] << 2) | (s[1] >> 6);
    seg.y             = (((uint16_t)(s[1] & 0x3F)) << 3) | (s[2] >> 5);
    seg.width         = (((uint16_t)(s[2] & 0x1F)) << 5) | (s[3] >> 3);
    seg.x_end         = seg.x_start + seg.width - 1;
    seg.weighted_dx   = (((uint32_t)(s[3] & 0x07)) << 17)
                      | (((uint32_t)s[4]) << 9)
                      | (((uint32_t)s[5]) << 1)
                      | (s[6] >> 7);
    seg.intensity_sum = (((uint16_t)(s[6] & 0x7F)) << 8) | s[7];
    return seg;
}
```
Discard any segment where `seg.width == 0`, `seg.x_start >= 640`, `seg.x_start + seg.width > 640`, or `seg.y >= 480`.

#### Mode 0 (`buf[2] == 0`, Optional Fallback — 4 Bytes per Binary Segment)
If configured in Mode 0, each 4-byte record `s[0..3]` encodes half-pixel `x_start`/`x_end`:
```c
uint16_t x_start = (s[1] | ((s[3] & 0x80) << 1) | ((s[3] & 0x10) << 5) | ((s[3] & 0x02) << 9)) >> 1;
uint16_t x_end   = (s[2] | ((s[3] & 0x40) << 2) | ((s[3] & 0x08) << 6) | ((s[3] & 0x01) << 10)) >> 1;
uint16_t y       =  s[0] | (((s[3] & 0x20) + ((s[3] & 0x04) << 3)) << 3);
```

### Step 2: Group Segments into 2D IR Blobs (8-Connected Clustering)
Scan segments in raster order and merge (via union-find) any pair `(prev, curr)` that touch vertically or diagonally:
```c
bool segments_touch(const Segment *prev, const Segment *curr) {
    return (prev->y + 1 == curr->y) &&
           (curr->x_start <= prev->x_end + 1) &&
           (curr->x_end   >= prev->x_start - 1);
}
```

### Step 3: Compute Subpixel 2D IR Dot Centroids
For each connected component (typically **3 IR dots** for the passive TrackClip):
```c
int64_t sum_w  = 0;
int64_t sum_xw = 0;
int64_t sum_yw = 0;
int32_t area   = 0;

for (each Segment seg in component) {
    sum_w  += (int64_t)seg.intensity_sum;
    sum_xw += (int64_t)seg.weighted_dx + (int64_t)seg.x_start * (int64_t)seg.intensity_sum;
    sum_yw += (int64_t)seg.y           * (int64_t)seg.intensity_sum;
    area   += seg.width;
}

float cx = (float)sum_xw / (float)sum_w;   // subpixel X in [0.0, 640.0)
float cy = (float)sum_yw / (float)sum_w;   // subpixel Y in [0.0, 480.0)
```
Each dot produces `(u, v, area, bounding_box, total_intensity)`, ready for the 3-point 6DoF pose engine (§6).

---

## 6. Turning 2D IR Dots into 6DoF Head Pose

Verified in Stories 3.1–3.3 with reference implementation in [`src/track6dof/`](./src/track6dof/) and editable parameters in [`config/trackir5_model.json`](./config/trackir5_model.json).

### 6.1 Camera Intrinsics (Pure Pinhole — Zero Distortion)
Extracted from `CameraRev9` / `CameraRev18` / `CameraRev35` vtables and `cModuleVector` (`TrackIR5.exe` passes `u - cx`, `v - cy` directly into pinhole rays without radial distortion):

| Parameter | Rev 1 (`0x0157`) & Rev 2 (`0x0158`) | Rev 3 (`0x0159`) |
| --- | --- | --- |
| Sensor Resolution | `640 × 480` px | `640 × 480` px |
| Principal Point `(cx, cy)` | `(320.0, 240.0)` px | `(320.0, 240.0)` px |
| Physical Imager Size | `3.84 × 2.88` mm (`6.0 µm/px`) | `1.92 × 1.44` mm (`3.0 µm/px`) |
| Focal Length | `3.99` mm → **`fx = fy = 665.0` px** | `1.67` mm → **`fx = fy = 556.6667` px** |
| Field of View (H × V) | `51.39° × 39.69°` | `59.78° × 46.63°` |
| Frame Rate | `120` Hz | `120` Hz |

Each detected 2D centroid `(u, v)` maps to a unit ray in the OpenCV camera frame (`+X` right in image, `+Y` down in image, `+Z` forward toward pilot):

$$\vec{f}_i = \frac{\left(\frac{u_i - c_x}{f_x},\; \frac{v_i - c_y}{f_y},\; 1\right)}{\left\|\left(\frac{u_i - c_x}{f_x},\; \frac{v_i - c_y}{f_y},\; 1\right)\right\|}$$

*(Optional `flip_x` / `flip_y` flags invert `(u - cx)` / `(v - cy)` if physical sensor orientation requires mirroring.)*

### 6.2 TrackClip 3D Marker Geometry & Neck-Pivot Offsets
Extracted from `TrackIR5Camera::SetTrackingTarget`:

- **Passive TrackClip (3 retro-reflective rectangles on cap brim — default):**
  - Exact pairwise side lengths (isosceles triangle):
    - `Top ↔ Left`: **`116.052` mm**
    - `Top ↔ Right`: **`116.052` mm**
    - `Left ↔ Right`: **`69.621` mm**
  - Local 3D marker coordinates (mm, origin at Left–Right midpoint):
    - `P0 (Top)`   = `(0.0, +110.7082, 0.0)`
    - `P1 (Left)`  = `(-34.8105, 0.0, 0.0)`
    - `P2 (Right)` = `(+34.8105, 0.0, 0.0)`
  - Default **cap-to-neck pivot offset** `p_neck` in Pilot coordinates: **`(0, -120, +160)` mm** (neck pivot is 120 mm below and 160 mm behind the cap clip).
- **Active TrackClip PRO (headset clip — optional reference):**
  - Pairwise side lengths: `49.961`, `112.014`, `94.539` mm; default pivot offset: `(+130, 0, +50)` mm.

### 6.3 Coordinate Systems & Euler Convention (X-Plane Aligned)
- **Pilot / X-Plane Frame (`+X` right, `+Y` up, `+Z` aft/away from monitor):**
  - Proper right-handed rotation from OpenCV camera frame (`det = +1`):
    $$R_{\text{cam}\to\text{pilot}} = \operatorname{diag}(-1, -1, +1)$$
- **Euler Angles (`sim/graphics/view/pilots_head_*` signs):**
  - Intrinsic **Yaw → Pitch → Roll**: $R_{\text{pilot}} = R_y(-\psi)\,R_x(+\theta)\,R_z(-\phi)$
  - `+Yaw (ψ)`: turn head **right** | `+Pitch (θ)`: look **up** | `+Roll (φ)`: tilt **right ear down**
  - Extraction: $\theta = \arcsin(-R_{1,2})$, $\psi = \operatorname{atan2}(-R_{0,2}, R_{2,2})$, $\phi = \operatorname{atan2}(-R_{1,0}, R_{1,1})$.

### 6.4 Frame-to-Frame 3-Point Correspondence (`tracker.py`)
1. **Cold start (no prior pose):** Label the 3 largest blobs `(Top, Left, Right)` by image elevation (`min v`) and horizontal order (`u`).
2. **Temporal tracking (prior pose available):** Project the 3 model vertices through `(R_prev, t_prev)` into predicted 2D sensor positions `(û_i, v̂_i)`, evaluate all permutations within a gating radius (`max_match_px = 80 px`), and choose the minimum squared-distance assignment. This keeps labels intact through extreme roll/yaw and automatically rejects extra stray glare blobs (`len(blobs) > 3`).

### 6.5 Exact 3-Point 6DoF Pose Solver (`p3p.py` — Grunert's Method)
1. Form the 3 Law of Cosines equations for unknown ray depths `(s0, s1, s2 > 0)` using known triangle side lengths `(a, b, c)` and ray cosines $(\cos\alpha, \cos\beta, \cos\gamma)$:
   $$s_1^2 + s_2^2 - 2 s_1 s_2 \cos\alpha = a^2, \quad s_0^2 + s_2^2 - 2 s_0 s_2 \cos\beta = b^2, \quad s_0^2 + s_1^2 - 2 s_0 s_1 \cos\gamma = c^2$$
2. Substitute $s_1 = u s_0$, $s_2 = v s_0$ and eliminate $s_0$ and $u$ to obtain a single **quartic polynomial** in $v$.
3. Find all positive real roots $v > 0$ (Durand-Kerner + Newton polish), compute $(s_0, s_1, s_2)$, refine via 3×3 Newton-Raphson to `< 1e-11 mm` edge residual, and reject any spurious root exceeding `1e-4 mm` distance error.
4. For each valid candidate `(Q0, Q1, Q2) = (s0 f0, s1 f1, s2 f2)`, recover exact right-handed `(R_cam, t_cam)` via orthonormal triad alignment (`R = N M^T`, `t = Q_bar - R P_bar`).
5. **Mirror-ghost disambiguation:** Among all plausible candidates (`150 <= z_mm <= 2500`), pick the pose minimizing temporal continuity cost $3.0 \cdot \angle(R_{\text{prev}}, R) + \|t_{\text{prev}} - t\|$ (or closest to neutral upright on cold start).

### 6.6 SO(3) Recentering & Neck-Pivot Compensation (`pipeline.py`)
When the user sits comfortably facing forward and triggers **Recenter**, capture `(R_0, t_0)` (after optional camera-mount tilt alignment `R_cam_mount`):
- **Rotation (cancels arbitrary cap brim tilt & crooked seating with zero Euler crosstalk):**
  $$R_{\text{head}} = R_{\text{world}}\,R_0^T$$
- **Neck-pivot compensated translation (cancels the sideways/aft swing of the cap brim when rotating the head):**
  $$\Delta\vec{t}_{\text{neck}} = (\vec{t}_{\text{world}} - \vec{t}_0) + (R_{\text{head}} - I)\,\vec{p}_{\text{neck}}$$

### 6.7 Velocity-Adaptive Smoothing, Hold/Re-acquire & 3DoF Mode (`filters.py`, `pipeline.py`, `tracker.py`)
- **One-Euro Filter (`OneEuro6DoF`):** Per-axis adaptive low-pass filter with cutoff $f_c = f_{c,\min} + \beta |\dot{x}|$:
  - Default tuning: Rotation `min_cutoff = 1.2 Hz, beta = 0.08`; Translation `min_cutoff = 1.5 Hz, beta = 0.03` (`d_cutoff = 1.0 Hz`).
  - Suppresses stationary sensor jitter (`σ = 0.05 px`) by **~5–6×** (`0.013°` Yaw std) while keeping fast-turn (`225°/s`) phase lag at **`7.88 ms`** (< 1 frame at 120 Hz).
- **Physical Head-Range & Neck-Pivot Mirror-Ghost Guard (`tracker.py`):** Recentering passes neutral `(R_0, t_0)` and neck pivot into `HeadTracker6DoF`, enforcing human head bounds (`±95°` Yaw, `±72°` Pitch, `±65°` Roll) and neck-pivot kinematic continuity so P3P never locks upside-down onto mirror ghosts.
- **Indefinite Occlusion Hold + Re-acquire Lock Confirmation (`pipeline.py`):**
  - Supports either timed hold (`max_occlusion_sec`) or indefinite hold (`max_occlusion_sec = None`, default in the Web Visualizer) so losing tracking (`< 3` blobs, empty FOV, or reprojection error `> 6.0 px`) holds the last valid position & rotation cleanly instead of snapping to `(0, 0, 0)`.
  - Optional **`reacquire_confirm_sec`** (default **`3.0 s`** in Web Visualizer, configurable `0–10 s`) keeps holding the previous pose until continuous valid 3-dot tracking is established without interruption; any drop resets the timer.
- **3DoF Only Mode (`rotation_only_3dof`):** Keeps full 3D P3P internally for accurate decoupled Yaw/Pitch/Roll while locking output `X = Y = Z = 0.0 mm`.
- **Measured Pure-Python Prototype Throughput (2,400 frames):** **`3,400–3,600 Hz`** sustained (`p50 ≈ 0.21 ms`, `p99 ≈ 0.47 ms` per frame).

---

## 7. Offline Web Visualizer & Calibration UI

Complete specification in **[`docs/visualizer_specs.md`](./docs/visualizer_specs.md)** (`tools/visualizer_server.py`, `http://127.0.0.1:8765`), featuring:
- Live `640 × 480` 2D IR sensor view (`T`/`L`/`R` triangle + amber glare markers) and 3rd-person 3D head preview with 6DoF gauges.
- Edge-to-edge fullscreen **First-Person 3D Calibration Room** with 6 color-coded walls, 360° azimuth/pitch markers, cockpit glare-shield parallax, live `Head → View` curve scaling HUD, and hold/re-acquire progress banners.
- Persistent live controls (`IR Threshold`, `CMOS Exposure`, `IR LED Intensity`, `Camera Mount Pitch`, `Re-acquire Lock Delay`, `One-Euro Smoothing`, `Flip X`, `Flip Y`, `3DoF Only`, `Smart Side LEDs`) auto-saved to `config/trackir5_model.json`, plus per-profile JSON management in `config/profiles/`.

---

## 8. Stopping & Clean Shutdown

Clean shutdown is mandatory (`D-006`) so the 4 IR illumination LEDs and bezel status LEDs do **not** stay illuminated after exit (including on `SIGINT`/`SIGTERM`).

### 7.1 Rev 1 (`0x0157`) & Rev 2 (`0x0158`) Stop & Shutdown Sequence
1. **Stop video capture (`TurnVideoOff`):**
   - Send Bulk OUT `[0x14, 0x01]` **5 times**
   - Sleep `10 ms`
   - Send Bulk OUT `[0x13, 0x01]` **2 times**
   - Send Bulk OUT `[0x14, 0x01]` **5 times**
   - Sleep `50 ms`
2. **Turn IR & status LEDs OFF:**
   - Send Bulk OUT `[0x19, 0x09, 0x10, 0x00, 0x00]` *(IR illumination LEDs OFF)*
   - Send Bulk OUT `[0x19, 0x04, 0x10, 0x00, 0x00]` *(Status LEDs OFF)*
   - Send Bulk OUT `[0x10, 0x00, 0x80]` *(legacy IR/LED disable)*
   - Send Bulk OUT `[0x12]`
   - Send Bulk OUT `[0x13]`
3. **Power down / idle FPGA (`Close`):**
   - Send Bulk OUT **`[0x1B]`** *(resets FPGA into unconfigured idle state — guarantees all IR LEDs, status LEDs, and sensor are powered down)*
4. **Release USB:**
   - Cancel pending Bulk IN reads, release interface `0`, and close the USB device handle.

### 7.2 Rev 3 (`0x0159`) Stop & Shutdown Sequence
All sent as 24-byte masked Bulk OUT packets (§3.2):
1. Send `0x1A` state command **`0x05`** (`TurnVideoOff`)
2. Send `0x19` config write **`reg=0x09, val=0x0000`** (`DisableIR`)
3. Send `0x1A` state command **`0x06`** (`ClearStream`) + 24-byte flush opcode `0x13`
4. Send `0x1A` state command **`0x00`** (`Close` / power down)
5. Cancel pending Bulk IN reads, release interface `0`, and close the USB device handle.

---

## 9. Remaining Verification & Implementation Checkpoints

- [x] **Story 1.2 (Physical Hardware):** Confirmed `0x131D:0x0158` (Rev 2 / `CameraRev18`), 2 Bulk endpoints (`0x01` OUT 64 B, `0x82` IN 64 B), unclaimed by macOS, non-root `libusb` verified.
- [x] **Epic 2 (Stories 2.1–2.6):** Native `arm64` C++17 + static `libusb-1.0` driver (`libtrackir5.dylib`/`trackir5_cli`), local firmware extractor, live FPGA upload & 111–114 Hz Mode 5 streaming, clean IR shutdown & unplug/replug recovery, Smart Side LEDs (`docs/status_leds.md`), and Web Visualizer (`docs/visualizer_specs.md`).
- [x] **Epic 3 (Stories 3.1–3.4):** Camera/clip model, Grunert P3P solver with mirror-ghost guards, SO(3) recenter + neck-pivot + One-Euro smoothing + indefinite hold / 3s re-acquire confirmation + 3DoF-only mode, and per-profile response curves (`config/profiles/*.json`).
- [ ] **Epic 2 Decision Gate & Epic 4:** Choose X-Plane 12 architecture (daemon + thin `.xpl` vs. embedded `.xpl`) and connect live tracking output to `sim/graphics/view/pilots_head_*` + Honeycomb Echo commands.
- [ ] **Story 1.6 (Prior Art Cross-Check — intentionally skipped for now):** Optional cross-check against `linuxtrack` / `opentrack`.
