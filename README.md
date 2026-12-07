# trackir5-driver-macos

Native Apple Silicon (`arm64`) macOS **C++17** USB driver, 120 Hz IR blob decoder, and clean-room local firmware extractor for **TrackIR 5** (Rev 2 `VID 0x131D / PID 0x0158`).

> **Clean-room open source:** This repository contains zero proprietary NaturalPoint binaries or firmware blobs. Users extract firmware locally once from their own official `TrackIR_5.5.3.exe` installer.

## Requirements
- macOS on Apple Silicon (`arm64`) + Xcode Command Line Tools
- Homebrew `libusb` (statically linked via `/opt/homebrew/lib/libusb-1.0.a`):
  ```bash
  brew install libusb
  ```

## One-Time Firmware Extraction
Download the official `TrackIR_5.5.3.exe` installer from NaturalPoint and extract the FPGA bitstream locally into `~/Library/Application Support/TrackIR5Mac/firmware/`:
```bash
python3 tools/extract_firmware.py /path/to/TrackIR_5.5.3.exe
```

## Build
```bash
make   # builds build/libtrackir5.a, build/libtrackir5.dylib, build/trackir5_cli
```

## Documentation
- [TrackIR 5 Protocol & Hardware Spec](./docs/trackir5_protocol.md)
- [Status LED Behavior](./docs/status_leds.md)

## License
[MIT](./LICENSE). TrackIR is a trademark of NaturalPoint, Inc. This project is an independent clean-room open-source implementation.
