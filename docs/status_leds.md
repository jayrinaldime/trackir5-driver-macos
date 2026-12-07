# TrackIR 5 Side Status LED Feedback (`docs/status_leds.md`)

Smart side-LED feedback uses the two bi-color side bezel LEDs on the TrackIR 5 (`VID 0x131D / PID 0x0158`) so you can tell your tracking status at a glance — especially useful when wearing **XREAL xbx** AR glasses without looking at a debug window.

This feature is **optional** and can be enabled or disabled anytime.

---

## 1. Tracking Status Colors (Camera Facing You)

| Tracking Condition | Hardware Bitmask (`reg 0x04`) | Left Side LED | Right Side LED |
| --- | --- | --- | --- |
| **Clean 3-dot lock** (`3` blobs, valid 6DoF) | `0x22` | **Green** | **Green** |
| **Glare detected** (`> 3` IR blobs visible) | `0x33` | **Yellow-Green** | **Yellow-Green** |
| **Not detected** (`0` or `1` blobs, or lost lock) | `0x01` | **Red** | **Red** |
| **2 dots detected — Left dot missing** (`red_yellow` style, default) | `0x03` | **Red** | **Yellow-Green** |
| **2 dots detected — Right dot missing** (`red_yellow` style, default) | `0x21` | **Yellow-Green** | **Red** |
| **2 dots detected — Left dot missing** (`off_green` style) | `0x02` | **Off** | **Green** |
| **2 dots detected — Right dot missing** (`off_green` style) | `0x20` | **Green** | **Off** |
| **Disabled / Paused / Exited** | `0x00` | **Off** | **Off** |

> **Hardware Note (Shared Red Channel on EnShiRan 5V2 / `0x0158`):**  
> O this hardware revision, bits `0x01` and `0x10` drive **both** side Red LEDs together (they share a single PCB control line), while Green is controlled independently (`0x20` = user's Left green, `0x02` = user's Right green). Because Red cannot be lit on only one side, pure *Yellow + Green* simultaneously is not physically possible — so two clean 2-dot styles are provided:
> - **`red_yellow` (default):** Missing side turns **Red**, detected side turns **Yellow-Green** (`0x03` / `0x21`).
> - **`off_green`:** Missing side turns **Off**, detected side stays **Green** (`0x02` / `0x20`).

---

## 2. How to Enable or Disable

### A. Persistent Default (`config/trackir5_model.json`)
Edit the `"status_leds"` block in [`config/trackir5_model.json`](../config/trackir5_model.json):

```json
"status_leds": {
  "enabled": true,
  "brightness": 0,
  "partial_occlusion_style": "red_yellow"
}
```

- Set **`"enabled": false`** to keep the side status LEDs completely **OFF** (`0x00`) whenever you launch the visualizer or CLI.
- **`"brightness"`:** `0` (max) to `3` (dimmest).
- **`"partial_occlusion_style"`:** `"red_yellow"` or `"off_green"`.

### B. Web Visualizer (`tools/visualizer_server.py`)
1. Open **http://127.0.0.1:8765**.
2. Toggle **`Smart Side LEDs`** on or off in the bottom control bar (unchecking immediately turns both side LEDs off via `0x00`, and automatically saves your preference to `config/trackir5_model.json`).
3. You can also launch with a one-off override:
   ```bash
   python3 tools/visualizer_server.py --no-status-leds
   python3 tools/visualizer_server.py --status-leds
   ```

### C. Live 6DoF CLI (`tools/live_6dof.py`)
```bash
python3 tools/live_6dof.py --no-status-leds   # force side LEDs OFF for this session
python3 tools/live_6dof.py --status-leds      # force smart side LEDs ON for this session
```

---

## 3. Wire Protocol Reference (`reg 0x04`)

Sent over USB Bulk OUT (`EP 1 OUT`, `0x01`) as a 5-byte FPGA register write:

```text
[0x19, 0x04, 0x10, brightness, led_mask]
```

- `brightness`: `0x00` (brightest) .. `0x03` (dimmest)
- `led_mask` bits verified on `0x131D:0x0158` (camera facing user):
  - `0x20`: User's Left Green
  - `0x02`: User's Right Green
  - `0x01` / `0x10`: Both sides Red
  - `0x04`, `0x08`, `0x40`, `0x80`: Unused
- Source implementation: [`src/track6dof/led_status.py`](../src/track6dof/led_status.py), [`driver/include/trackir5/types.hpp`](../driver/include/trackir5/types.hpp).
