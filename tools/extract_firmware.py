#!/usr/bin/env python3
"""
Local TrackIR 5 FPGA firmware extractor for macOS (Story 2.2).

Extracts Rev 1 (PID 0x0157) and Rev 2 (PID 0x0158) FPGA .rbf bitstreams locally
from the user's own NaturalPoint TrackIR 5 installer (`TrackIR_5.5.3.exe`) using
only Python 3 stdlib + macOS built-in `bsdtar` (`/usr/bin/tar`).

Zero proprietary NaturalPoint binaries are stored in or committed to this repo.
Extracted bitstreams are cached under:
  ~/Library/Application Support/TrackIR5Mac/firmware/
"""

from __future__ import annotations

import argparse
import hashlib
import os
import struct
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class FirmwareSpec:
    name: str
    pid: int
    filename: str
    exe_offset: int
    length: int
    expected_checksum: int
    expected_sha256: str


KNOWN_INSTALLER_SHA256 = (
    "d1b00c9321a010069673764cef0fe26a5aac5ea973eb1d3884263616a77c6adb"
)

FIRMWARE_SPECS = (
    FirmwareSpec(
        name="TrackIR 5 Rev 1 (PID 0x0157 / CameraRev9)",
        pid=0x0157,
        filename="trackir5_rev1_0157.rbf",
        exe_offset=0x00537350,
        length=36076,
        expected_checksum=0xACA5,
        expected_sha256="5fd3028f8556edd6a5309acc95220e3375c6d58a8f2515f37b963cc430ff79a7",
    ),
    FirmwareSpec(
        name="TrackIR 5 Rev 2 (PID 0x0158 / CameraRev18)",
        pid=0x0158,
        filename="trackir5_rev2_0158.rbf",
        exe_offset=0x009506B8,
        length=36145,
        expected_checksum=0x5792,
        expected_sha256="8e64e7693c7b99fd1e91d93e67755f62a9851c3a0d6627973c942fffa83146f3",
    ),
)


def calc_firmware_checksum(data: bytes) -> int:
    """Exact TrackIR 5 `CalcFirmwareChecksum` algorithm."""
    total = 0
    for b in data:
        total = (total + b) & 0xFFFFFFFF
        total ^= b << 4
    return total & 0xFFFF


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def find_cab_slices(blob: bytes, min_size: int = 1024 * 1024) -> list[tuple[int, int]]:
    """
    Scan dynamically for valid Microsoft Cabinet (`MSCF`) headers inside `blob`.
    Returns list of (offset, cbCabinet) pairs sorted largest-first.
    """
    found: list[tuple[int, int]] = []
    pos = 0
    n = len(blob)
    while True:
        idx = blob.find(b"MSCF", pos)
        if idx < 0 or idx + 36 > n:
            break
        # CFHEADER: sig(4) res1(4) cbCabinet(4) res2(4) coffFiles(4) res3(4) verMin(1) verMaj(1) cFolders(2) cFiles(2)
        res1, cb_cab, res2, coff_files, res3, ver_min, ver_maj, c_folders, c_files = (
            struct.unpack_from("<IIIIIBBHH", blob, idx + 4)
        )
        if (
            res1 == 0
            and res2 == 0
            and res3 == 0
            and ver_maj == 1
            and ver_min == 3
            and c_folders >= 1
            and c_files >= 1
            and min_size <= cb_cab <= (n - idx)
            and 36 <= coff_files < cb_cab
        ):
            found.append((idx, cb_cab))
        pos = idx + 4
    found.sort(key=lambda t: t[1], reverse=True)
    return found


def extract_ole2_streams(msi_bytes: bytes) -> dict[str, bytes]:
    """
    Minimal pure-Python OLE2 / Compound File Binary Format (CFBF) reader.
    Reconstructs every non-mini stream (such as MSI `Cab.cab`) by following its FAT chain.
    """
    if len(msi_bytes) < 512 or msi_bytes[:8] != b"\xd0\xcf\x11\xe0\xa1\xb1\x1a\xe1":
        raise RuntimeError("Not a valid OLE2/MSI Compound File.")

    sector_shift = struct.unpack_from("<H", msi_bytes, 0x1E)[0]
    sector_size = 1 << sector_shift
    dir_start_sector = struct.unpack_from("<I", msi_bytes, 0x30)[0]
    mini_cutoff = struct.unpack_from("<I", msi_bytes, 0x38)[0]
    difat_start_sector = struct.unpack_from("<I", msi_bytes, 0x44)[0]
    num_difat_sectors = struct.unpack_from("<I", msi_bytes, 0x48)[0]

    def read_sector(sec_id: int) -> bytes:
        off = (sec_id + 1) * sector_size
        return msi_bytes[off : off + sector_size]

    # Collect FAT sector IDs from header DIFAT (109 entries) + extra DIFAT chain.
    fat_sectors: list[int] = list(struct.unpack_from("<109I", msi_bytes, 0x4C))
    difat_sec = difat_start_sector
    entries_per_sector = sector_size // 4
    for _ in range(num_difat_sectors):
        if difat_sec >= 0xFFFFFFFA:
            break
        sec_data = read_sector(difat_sec)
        vals = struct.unpack_from(f"<{entries_per_sector}I", sec_data, 0)
        fat_sectors.extend(vals[:-1])
        difat_sec = vals[-1]

    # Build full FAT table.
    fat: list[int] = []
    for fsec in fat_sectors:
        if fsec >= 0xFFFFFFFA:
            continue
        sec_data = read_sector(fsec)
        fat.extend(struct.unpack_from(f"<{entries_per_sector}I", sec_data, 0))

    def read_chain(start_sec: int, max_len: int | None = None) -> bytes:
        chunks: list[bytes] = []
        sec = start_sec
        seen = 0
        limit = len(fat) + 1
        while sec < 0xFFFFFFFA:
            chunks.append(read_sector(sec))
            seen += 1
            if max_len is not None and seen * sector_size >= max_len:
                break
            if seen > limit or sec >= len(fat):
                raise RuntimeError(f"Corrupt OLE2 FAT chain at sector {sec}")
            sec = fat[sec]
        raw = b"".join(chunks)
        return raw[:max_len] if max_len is not None else raw

    # Walk directory entries (128 bytes each) and extract full-sector streams.
    dir_bytes = read_chain(dir_start_sector)
    streams: dict[str, bytes] = {}
    for off in range(0, len(dir_bytes), 128):
        entry = dir_bytes[off : off + 128]
        if len(entry) < 128:
            break
        obj_type = entry[0x42]
        if obj_type != 2:  # 2 == stream
            continue
        name_len = struct.unpack_from("<H", entry, 0x40)[0]
        if name_len < 2 or name_len > 64:
            continue
        raw_name = entry[: name_len - 2].decode("utf-16-le", errors="replace")
        start_sec = struct.unpack_from("<I", entry, 0x74)[0]
        stream_size = struct.unpack_from("<Q", entry, 0x78)[0]
        if sector_size == 512:
            stream_size &= 0xFFFFFFFF
        if stream_size >= mini_cutoff:
            streams[raw_name] = read_chain(start_sec, int(stream_size))
    return streams


def tar_list(archive_path: Path) -> list[str]:
    proc = subprocess.run(
        ["/usr/bin/tar", "-tf", str(archive_path)],
        check=True,
        capture_output=True,
        text=True,
    )
    return [line.strip() for line in proc.stdout.splitlines() if line.strip()]


def tar_extract_member(archive_path: Path, member: str, out_dir: Path) -> Path:
    proc = subprocess.run(
        ["/usr/bin/tar", "-xf", str(archive_path), "-C", str(out_dir), member],
        capture_output=True,
        text=True,
    )
    if proc.returncode != 0:
        raise RuntimeError(
            f"bsdtar failed extracting {member} from {archive_path.name}: {proc.stderr.strip()}"
        )
    return out_dir / member


def default_cache_dir() -> Path:
    return Path.home() / "Library" / "Application Support" / "TrackIR5Mac" / "firmware"


def extract_from_installer(installer_path: Path, out_dir: Path) -> list[Path]:
    if not installer_path.is_file():
        raise FileNotFoundError(f"Installer not found: {installer_path}")

    inst_sha = sha256_file(installer_path)
    print(f"Installer : {installer_path} ({installer_path.stat().st_size:,} bytes)")
    print(f"SHA-256   : {inst_sha}")
    if inst_sha != KNOWN_INSTALLER_SHA256:
        print(
            f"WARNING   : Installer SHA-256 differs from verified TrackIR_5.5.3.exe "
            f"({KNOWN_INSTALLER_SHA256}). Attempting dynamic CAB scan + checksum verification."
        )

    installer_bytes = installer_path.read_bytes()
    outer_cabs = find_cab_slices(installer_bytes, min_size=10 * 1024 * 1024)
    if not outer_cabs:
        raise RuntimeError("No attached WiX CAB container (`MSCF`) found in installer.")

    out_dir.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []

    with tempfile.TemporaryDirectory(prefix="trackir5_extract_") as tmp:
        tmp_dir = Path(tmp)

        # Step 1: Locate TrackIR_Installer.msi (stored as `a2` or `.msi` inside outer CAB)
        msi_path: Path | None = None
        for cab_idx, (off, size) in enumerate(outer_cabs):
            outer_cab = tmp_dir / f"outer_{cab_idx}.cab"
            outer_cab.write_bytes(installer_bytes[off : off + size])
            members = tar_list(outer_cab)
            print(f"Outer CAB @ 0x{off:08x} ({size:,} B): members={members}")
            target = "a2" if "a2" in members else next(
                (m for m in members if m.lower().endswith(".msi")), None
            )
            if target:
                msi_path = tar_extract_member(outer_cab, target, tmp_dir)
                break
        if msi_path is None:
            raise RuntimeError("Could not locate TrackIR_Installer.msi inside outer CAB.")

        # Step 2: Parse OLE2/MSI streams to reconstruct embedded CAB stream(s) cleanly
        msi_bytes = msi_path.read_bytes()
        ole_streams = extract_ole2_streams(msi_bytes)
        cab_streams = [
            (name, data)
            for name, data in ole_streams.items()
            if data[:4] == b"MSCF" and len(data) >= 1024 * 1024
        ]
        cab_streams.sort(key=lambda item: len(item[1]), reverse=True)
        if not cab_streams:
            raise RuntimeError("No embedded CAB (`MSCF`) stream found inside OLE2/MSI.")

        exe_path: Path | None = None
        for cab_idx, (stream_name, cab_data) in enumerate(cab_streams):
            inner_cab = tmp_dir / f"inner_{cab_idx}.cab"
            inner_cab.write_bytes(cab_data)
            members = tar_list(inner_cab)
            target = next(
                (m for m in members if Path(m).name.lower() == "trackir5.exe"), None
            )
            if target:
                print(
                    f"Inner OLE2 CAB stream '{stream_name}' ({len(cab_data):,} B): extracting {target}"
                )
                exe_path = tar_extract_member(inner_cab, target, tmp_dir)
                break
        if exe_path is None:
            raise RuntimeError("Could not locate TrackIR5.exe inside MSI CAB.")

        exe_bytes = exe_path.read_bytes()
        print(f"TrackIR5.exe unpacked: {len(exe_bytes):,} bytes (temp)")

        # Step 3: Slice and strictly verify each firmware blob by checksum + SHA-256
        for spec in FIRMWARE_SPECS:
            end = spec.exe_offset + spec.length
            if end > len(exe_bytes):
                raise RuntimeError(f"TrackIR5.exe too small for {spec.name}")
            fw = exe_bytes[spec.exe_offset : end]
            csum = calc_firmware_checksum(fw)
            fw_sha = hashlib.sha256(fw).hexdigest()
            if csum != spec.expected_checksum:
                raise RuntimeError(
                    f"{spec.name}: checksum mismatch (got 0x{csum:04x}, expected 0x{spec.expected_checksum:04x})"
                )
            if fw_sha != spec.expected_sha256:
                raise RuntimeError(
                    f"{spec.name}: SHA-256 mismatch (got {fw_sha}, expected {spec.expected_sha256})"
                )

            dest = out_dir / spec.filename
            dest.write_bytes(fw)
            os.chmod(dest, 0o644)
            written.append(dest)
            print(
                f"Extracted {spec.name}:\n"
                f"  -> {dest}\n"
                f"  size={len(fw):,} B, csum=0x{csum:04x}, sha256={fw_sha}"
            )

    return written


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Extract & cache TrackIR 5 FPGA firmware locally from TrackIR_5.5.3.exe."
    )
    parser.add_argument(
        "installer",
        nargs="?",
        default="src_exe/TrackIR_5.5.3.exe",
        help="Path to NaturalPoint TrackIR_5.5.3.exe (default: src_exe/TrackIR_5.5.3.exe)",
    )
    parser.add_argument(
        "--out-dir",
        default=str(default_cache_dir()),
        help="Destination firmware cache directory (default: ~/Library/Application Support/TrackIR5Mac/firmware)",
    )
    args = parser.parse_args()

    try:
        extract_from_installer(Path(args.installer), Path(args.out_dir))
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
