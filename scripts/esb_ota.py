#!/usr/bin/env python
# /// script
# dependencies = [
#   "hidapi",
# ]
# ///
"""
ESB OTA Firmware Update Tool for SlimeNRF

Sends firmware to a tracker via the receiver's USB HID interface.

Data flow: PC → HID OUT → Receiver → ESB ACK → Tracker

Usage:
    python esb_ota.py <firmware.uf2|firmware.signed.bin> --tracker <id> [--board <board_target>]
    python esb_ota.py --info --tracker <id>
    python esb_ota.py --abort

Requirements:
    pip install hidapi
"""

import argparse
import struct
import sys
import time
import zlib
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path

from hid_interfaces import PID, VID, main_hid_devices

try:
    import hid
except ImportError:
    print("Error: hidapi not installed. Run: pip install hidapi")
    sys.exit(1)

# ── HID Device ──────────────────────────────────────────────────────

REPORT_SIZE = 64  # HID IN/OUT report size (bytes)

# ── HID OTA Report Types ────────────────────────────────────────────

HID_OTA_QUERY_INFO = 0xF0
HID_OTA_FW_INFO    = 0xF1
HID_OTA_BEGIN      = 0xF2
HID_OTA_DATA       = 0xF3
HID_OTA_STATUS     = 0xF4
HID_OTA_VERIFY     = 0xF5
HID_OTA_ACTIVATE   = 0xF6
HID_OTA_ABORT      = 0xF7

# ── OTA Status Codes ────────────────────────────────────────────────

OTA_STATUS_IDLE           = 0x00
OTA_STATUS_READY          = 0x01
OTA_STATUS_RECEIVING      = 0x02
OTA_STATUS_VERIFY_OK      = 0x03
OTA_STATUS_VERIFY_FAIL    = 0x04
OTA_STATUS_ACTIVATING     = 0x05
OTA_STATUS_COMPLETE       = 0x06
OTA_STATUS_ERROR          = 0x10
OTA_STATUS_BOARD_MISMATCH = 0x11
OTA_STATUS_FLASH_ERROR    = 0x12
OTA_STATUS_SIZE_ERROR     = 0x13
OTA_STATUS_SEQ_ERROR      = 0x14
OTA_STATUS_TIMEOUT        = 0x15

OTA_BEGIN_DETAIL_DIRECT_REQUIRED = 1
OTA_BEGIN_DETAIL_BUSY            = 2

STATUS_NAMES = {
    0x00: "IDLE",
    0x01: "READY",
    0x02: "RECEIVING",
    0x03: "VERIFY_OK",
    0x04: "VERIFY_FAIL",
    0x05: "ACTIVATING",
    0x06: "COMPLETE",
    0x10: "ERROR",
    0x11: "BOARD_MISMATCH",
    0x12: "FLASH_ERROR",
    0x13: "SIZE_ERROR",
    0x14: "SEQ_ERROR",
    0x15: "TIMEOUT",
}

TERMINAL_STATUSES = {
    OTA_STATUS_COMPLETE,
    OTA_STATUS_ERROR,
    OTA_STATUS_VERIFY_FAIL,
    OTA_STATUS_TIMEOUT,
    OTA_STATUS_BOARD_MISMATCH,
    OTA_STATUS_SIZE_ERROR,
    OTA_STATUS_FLASH_ERROR,
    OTA_STATUS_SEQ_ERROR,
}

# ── OTA Protocol Constants ──────────────────────────────────────────

OTA_PROTOCOL_VERSION = 1
OTA_DATA_MAX_PAYLOAD = 60  # Max firmware bytes per data packet
OTA_BOARD_TARGET_MAX = 48
RING_BUFFER_SIZE     = 128  # Must match firmware OTA_TX_RING_SIZE
RECEIVER_OTA_ID      = 0xFE  # tracker_id for receiver self-OTA

# Two staged layouts (up to 8 s each), an OTA query PONG and its maintenance
# echo on a slow runtime layout (7 s), then reconfiguration and FW_INFO (3 s).
OTA_QUERY_TIMEOUT_S = 26.0
OTA_QUERY_RETRY_S = 1.5
OTA_QUERY_CHUNKS_TIMEOUT_S = 0.5


# ── UF2 Parser ──────────────────────────────────────────────────────

UF2_MAGIC_START0 = 0x0A324655
UF2_MAGIC_START1 = 0x9E5D5157
UF2_MAGIC_END    = 0x0AB16F30
UF2_BLOCK_SIZE   = 512
UF2_DATA_SIZE    = 256  # Payload per block (default)
UF2_MAX_PAYLOAD  = 476
UF2_FLAG_NOFLASH = 0x00000001
UF2_FLAG_FAMILY  = 0x00002000
UF2_FAMILY_NRF52840 = 0xADA52840
UF2_FAMILY_NRF52833 = 0x621E937A
UF2_FAMILY_BOOTLOADER_UPDATE = 0xD663823C

BL_IMAGE_MAX_SIZE = 0x0000A000
BL_CONFIG_OFFSET  = 0x00009800
BL_CONFIG_SIZE    = 0x00000800
BL_MBR_SIZE       = 0x00001000
BL_UICR_START     = 0x10001000
BL_UICR_END       = 0x10002000
BL_UICR_NRFFW0    = 0x10001014
BL_UICR_NRFFW1    = 0x10001018
BL_CF2_MAGIC0     = 0x1E9E10F1
BL_CF2_MAGIC1     = 0x20227A79
BL_CF2_KEY_FLASH  = 204
BL_CF2_KEY_RAM    = 205
BL_CF2_KEY_BOARD  = 208
BL_CF2_KEY_FAMILY = 209

BL_LAYOUTS = {
    0x000F4000: {
        "chip": "nrf52840",
        "config_addr": 0x000FD800,
        "mbr_params": 0x000FE000,
        "settings_addr": 0x000FF000,
        "flash_bytes": 0x00100000,
        "ram_start": 0x20008000,
        "ram_bytes": 0x00040000,
        "ram_end": 0x20040000,
        "uf2_family": UF2_FAMILY_NRF52840,
    },
    0x00074000: {
        "chip": "nrf52833",
        "config_addr": 0x0007D800,
        "mbr_params": 0x0007E000,
        "settings_addr": 0x0007F000,
        "flash_bytes": 0x00080000,
        "ram_start": 0x20008000,
        "ram_bytes": 0x00020000,
        "ram_end": 0x20020000,
        "uf2_family": UF2_FAMILY_NRF52833,
    },
}


@dataclass
class FirmwareImage:
    """Contiguous firmware binary extracted from UF2, HEX, or MCUboot BIN."""
    data: bytes
    base_address: int
    board_target: str  # From UF2 metadata or user override
    crc32: int
    mcuboot_image: bool = False
    is_bootloader: bool = False
    bootloader_board_id: str = ""
    bootloader_version: str = ""
    bootloader_chip: str = ""


def _hex_indicates_bootloader(segments: list[tuple[int, bytes]]) -> bool:
    """Detect whether an Intel HEX segment list targets an Adafruit bootloader.

    A large nRF52840 application (e.g. starting at 0x27000 and spanning past
    0x74000) is NOT a bootloader even though it crosses the nRF52833 bootloader
    window. Only treat HEX as bootloader if it touches UICR, touches the
    nRF52840 bootloader window (0xF4000..0xFE000), or its lowest non-MBR/UICR
    flash record starts inside a bootloader region.
    """
    min_flash = None
    for addr, payload in segments:
        if not payload:
            continue
        end = addr + len(payload)
        if addr < BL_UICR_END and end > BL_UICR_START:
            return True
        if end <= BL_MBR_SIZE:
            continue
        if addr < 0x000F4000 + BL_IMAGE_MAX_SIZE and end > 0x000F4000:
            return True
        if min_flash is None or addr < min_flash:
            min_flash = addr
    if min_flash is None:
        return False
    return any(bl_start <= min_flash < bl_start + BL_IMAGE_MAX_SIZE for bl_start in BL_LAYOUTS)


def _uf2_indicates_bootloader(all_blocks: list[tuple[int, bytes, int, int]]) -> bool:
    for addr, payload, flags, family in all_blocks:
        if not payload:
            continue
        end = addr + len(payload)
        if (flags & UF2_FLAG_FAMILY) and family == UF2_FAMILY_BOOTLOADER_UPDATE:
            return True
        if addr < BL_UICR_END and end > BL_UICR_START:
            return True
        if addr < 0x000F4000 + BL_IMAGE_MAX_SIZE and end > 0x000F4000:
            return True
        if ((flags & UF2_FLAG_FAMILY) and family == UF2_FAMILY_NRF52833 and
                addr < 0x00074000 + BL_IMAGE_MAX_SIZE and end > 0x00074000):
            return True
    return False


def _extract_bl_board_id(code_region: bytes) -> str:
    prefix = b"Board-ID: "
    found: list[str] = []
    pos = 0
    while True:
        idx = code_region.find(prefix, pos)
        if idx < 0:
            break
        start = idx + len(prefix)
        end = start
        while end < len(code_region) and code_region[end] not in (0x0D, 0x0A):
            ch = code_region[end]
            if ch < 0x21 or ch > 0x7E:
                raise ValueError("Invalid non-ASCII byte in bootloader Board-ID string")
            end += 1
        if end + 1 >= len(code_region) or code_region[end : end + 2] != b"\r\n":
            raise ValueError("Unterminated Board-ID string in bootloader image")
        board_id = code_region[start:end].decode("ascii")
        if not board_id or len(board_id) >= 64:
            raise ValueError("Invalid Board-ID length in bootloader image")
        found.append(board_id)
        pos = end + 2
    if len(found) != 1:
        raise ValueError(f"Expected exactly 1 Board-ID in bootloader image, found {len(found)}")
    return found[0]


def _extract_bl_version(code_region: bytes) -> str:
    prefix = b"UF2 Bootloader "
    idx = code_region.find(prefix)
    if idx < 0:
        return ""
    start = idx + len(prefix)
    end = code_region.find(b"\r\n", start)
    if end < 0 or end - start > 64:
        return ""
    raw = code_region[start:end]
    if any(b < 0x20 or b > 0x7E for b in raw):
        return ""
    return raw.decode("ascii").strip()


def _parse_and_validate_bootloader(
    segments: list[tuple[int, bytes]],
    source_label: str,
) -> FirmwareImage:
    if not segments:
        raise ValueError("Bootloader image contains no data")

    bl_starts_hit = set()
    bl_segments: list[tuple[int, bytes]] = []
    mbr_bytes: dict[int, int] = {}
    uicr_bytes: dict[int, int] = {}

    for addr, payload in segments:
        if not payload:
            continue
        end = addr + len(payload)
        if end <= BL_MBR_SIZE:
            for i, b in enumerate(payload):
                pos = addr + i
                if pos in mbr_bytes and mbr_bytes[pos] != b:
                    raise ValueError(f"Conflicting overlapping MBR byte at 0x{pos:08X}")
                mbr_bytes[pos] = b
            continue
        if addr >= BL_UICR_START and end <= BL_UICR_END:
            for i, b in enumerate(payload):
                pos = addr + i
                if pos in uicr_bytes and uicr_bytes[pos] != b:
                    raise ValueError(f"Conflicting overlapping UICR byte at 0x{pos:08X}")
                uicr_bytes[pos] = b
            continue

        matched_bl = None
        for bl_start in BL_LAYOUTS:
            if addr >= bl_start and end <= bl_start + BL_IMAGE_MAX_SIZE:
                matched_bl = bl_start
                break
        if matched_bl is not None:
            bl_starts_hit.add(matched_bl)
            bl_segments.append((addr, payload))
            continue

        raise ValueError(
            f"Bootloader image contains unsupported flash range 0x{addr:08X}..0x{end:08X} "
            "(must contain only bootloader, optional MBR, and optional UICR; do not include SoftDevice/app)"
        )

    if len(bl_starts_hit) != 1:
        raise ValueError("Bootloader image must target exactly one nRF52840 or nRF52833 bootloader region")

    bl_start = next(iter(bl_starts_hit))
    layout = BL_LAYOUTS[bl_start]

    allowed_uicr_addrs = set(range(BL_UICR_NRFFW0, BL_UICR_NRFFW0 + 4)) | set(
        range(BL_UICR_NRFFW1, BL_UICR_NRFFW1 + 4)
    )
    for pos, val in uicr_bytes.items():
        if pos not in allowed_uicr_addrs and val != 0xFF:
            raise ValueError(
                f"Bootloader image contains unexpected non-erased UICR byte 0x{val:02X} at 0x{pos:08X}"
            )

    for reg_addr, expected, name in (
        (BL_UICR_NRFFW0, bl_start, "NRFFW[0] (bootloader start)"),
        (BL_UICR_NRFFW1, layout["mbr_params"], "NRFFW[1] (MBR params)"),
    ):
        if any((reg_addr + i) in uicr_bytes for i in range(4)):
            if not all((reg_addr + i) in uicr_bytes for i in range(4)):
                raise ValueError(f"Partial UICR {name} record in bootloader image")
            val = struct.unpack("<I", bytes(uicr_bytes[reg_addr + i] for i in range(4)))[0]
            if val != expected:
                raise ValueError(
                    f"Bootloader UICR {name} mismatch: 0x{val:08X} != expected 0x{expected:08X}"
                )

    bl_segments.sort(key=lambda s: s[0])
    if bl_segments[0][0] != bl_start:
        raise ValueError(
            f"Bootloader image must start at 0x{bl_start:08X} (got 0x{bl_segments[0][0]:08X})"
        )
    max_end = max(addr + len(payload) for addr, payload in bl_segments)
    image_size = max_end - bl_start
    if image_size < BL_CONFIG_OFFSET + 16 or image_size > BL_IMAGE_MAX_SIZE:
        raise ValueError(
            f"Bootloader image size {image_size} out of range ({BL_CONFIG_OFFSET + 16}..{BL_IMAGE_MAX_SIZE})"
        )

    image = bytearray(b"\xFF" * image_size)
    written = bytearray(image_size)
    for addr, payload in bl_segments:
        offset = addr - bl_start
        for i, b in enumerate(payload):
            pos = offset + i
            if written[pos] and image[pos] != b:
                raise ValueError(f"Conflicting overlapping bootloader byte at 0x{bl_start + pos:08X}")
            image[pos] = b
            written[pos] = 1

    if not all(written[0:8]):
        raise ValueError("Bootloader vector table (MSP/Reset_Handler) is incomplete")
    msp, reset = struct.unpack_from("<II", image, 0)
    if (
        msp <= layout["ram_start"]
        or msp > layout["ram_end"]
        or (msp & 3) != 0
        or (reset & 1) == 0
    ):
        raise ValueError(f"Invalid bootloader vector table (MSP=0x{msp:08X}, Reset=0x{reset:08X})")
    reset_pc = reset & ~1
    if reset_pc < bl_start + 8 or reset_pc > layout["config_addr"] - 4:
        raise ValueError(f"Bootloader Reset_Handler 0x{reset:08X} outside code region")
    reset_off = reset_pc - bl_start
    if (
        reset_off > image_size - 4
        or not all(written[reset_off : reset_off + 4])
        or struct.unpack_from("<H", image, reset_off)[0] == 0xFFFF
        or struct.unpack_from("<I", image, reset_off)[0] == 0xFFFFFFFF
    ):
        raise ValueError("Bootloader Reset_Handler points to erased or missing flash")

    if not all(written[BL_CONFIG_OFFSET : BL_CONFIG_OFFSET + 16]):
        raise ValueError("Bootloader CF2 config header is incomplete")
    magic0, magic1, used, total = struct.unpack_from("<IIII", image, BL_CONFIG_OFFSET)
    max_entries = (BL_CONFIG_SIZE - 16) // 8
    if magic0 != BL_CF2_MAGIC0 or magic1 != BL_CF2_MAGIC1:
        raise ValueError("Bootloader CF2 config header magic mismatch")
    if used == 0 or used > total or total > max_entries:
        raise ValueError(f"Invalid bootloader CF2 entry counts (used={used}, total={total})")
    cf2_end = BL_CONFIG_OFFSET + 16 + used * 8
    if cf2_end > image_size:
        raise ValueError("Bootloader CF2 config table truncated")
    if not all(written[BL_CONFIG_OFFSET + 16 : cf2_end]):
        raise ValueError("Bootloader CF2 config entries contain missing bytes")

    cf2: dict[int, int] = {}
    for i in range(used):
        key, val = struct.unpack_from("<II", image, BL_CONFIG_OFFSET + 16 + i * 8)
        if key in (BL_CF2_KEY_FLASH, BL_CF2_KEY_RAM, BL_CF2_KEY_BOARD, BL_CF2_KEY_FAMILY):
            if key in cf2:
                raise ValueError(f"Duplicate bootloader CF2 key {key}")
            cf2[key] = val
    if not {BL_CF2_KEY_FLASH, BL_CF2_KEY_RAM, BL_CF2_KEY_BOARD, BL_CF2_KEY_FAMILY}.issubset(cf2):
        raise ValueError("Bootloader CF2 config table missing required keys")
    if (
        cf2[BL_CF2_KEY_FLASH] != layout["flash_bytes"]
        or cf2[BL_CF2_KEY_RAM] != layout["ram_bytes"]
        or cf2[BL_CF2_KEY_FAMILY] != layout["uf2_family"]
        or cf2[BL_CF2_KEY_BOARD] in (0, 0xFFFFFFFF)
    ):
        raise ValueError("Bootloader CF2 hardware parameters do not match chip layout")

    board_id = _extract_bl_board_id(bytes(image[:BL_CONFIG_OFFSET]))
    bl_ver = _extract_bl_version(bytes(image[:BL_CONFIG_OFFSET]))
    image_bytes = bytes(image)
    crc = zlib.crc32(image_bytes) & 0xFFFFFFFF

    print(f"{source_label} Bootloader ({layout['chip']}): Board-ID={board_id}"
          + (f", Version={bl_ver}" if bl_ver else ""))
    print(f"     Base: 0x{bl_start:08X}, Size: {image_size} bytes ({image_size/1024:.1f} KB)")
    print(f"     CRC32: 0x{crc:08X}")

    return FirmwareImage(
        data=image_bytes,
        base_address=bl_start,
        board_target="",
        crc32=crc,
        is_bootloader=True,
        bootloader_board_id=board_id,
        bootloader_version=bl_ver,
        bootloader_chip=layout["chip"],
    )


def parse_uf2(path: Path, flash_offset: int = 0x1000, bootloader: bool = False) -> FirmwareImage:
    """Parse a UF2 file and extract the application or bootloader binary."""
    raw = path.read_bytes()
    if len(raw) == 0 or len(raw) % UF2_BLOCK_SIZE != 0:
        raise ValueError(f"UF2 file size ({len(raw)}) not a positive multiple of 512")

    num_blocks = len(raw) // UF2_BLOCK_SIZE
    all_blocks: list[tuple[int, bytes, int, int]] = []
    block_indices: list[tuple[int, int]] = []

    for i in range(num_blocks):
        block = raw[i * UF2_BLOCK_SIZE : (i + 1) * UF2_BLOCK_SIZE]

        magic0, magic1 = struct.unpack_from("<II", block, 0)
        magic_end = struct.unpack_from("<I", block, 508)[0]

        if magic0 != UF2_MAGIC_START0 or magic1 != UF2_MAGIC_START1:
            raise ValueError(f"Block {i}: bad start magic")
        if magic_end != UF2_MAGIC_END:
            raise ValueError(f"Block {i}: bad end magic")

        flags, addr, size, block_no, num_blks, family = struct.unpack_from(
            "<IIIIII", block, 8
        )
        block_indices.append((block_no, num_blks))
        if flags & UF2_FLAG_NOFLASH:
            continue
        if size == 0 or size > UF2_MAX_PAYLOAD:
            raise ValueError(f"Block {i}: invalid payload size {size}")

        payload = block[32 : 32 + size]
        all_blocks.append((addr, payload, flags, family))

    is_bl_uf2 = _uf2_indicates_bootloader(all_blocks)
    if bootloader or is_bl_uf2:
        if not bootloader:
            raise ValueError(
                "Bootloader UF2 image detected; pass --bootloader to perform a bootloader update"
            )
        # Validate file-level UF2 block completeness before stripping NOFLASH/MBR/UICR.
        expected_total = block_indices[0][1]
        if expected_total == 0 or expected_total != num_blocks:
            raise ValueError(
                f"Bootloader UF2 block count mismatch (file has {num_blocks}, header declares {expected_total})"
            )
        seen_block_nos: set[int] = set()
        for i, (block_no, num_blks) in enumerate(block_indices):
            if num_blks != expected_total:
                raise ValueError(
                    f"Bootloader UF2 block {i} declares inconsistent numBlocks {num_blks} (expected {expected_total})"
                )
            if block_no >= expected_total:
                raise ValueError(
                    f"Bootloader UF2 block {i} has out-of-range blockNo {block_no} (numBlocks={expected_total})"
                )
            if block_no in seen_block_nos:
                raise ValueError(f"Bootloader UF2 contains duplicate blockNo {block_no}")
            seen_block_nos.add(block_no)

        raw_segments = [(addr, payload) for addr, payload, _, _ in all_blocks]
        for i, (_, _, flags, family) in enumerate(all_blocks):
            if not (flags & UF2_FLAG_FAMILY) or family != UF2_FAMILY_BOOTLOADER_UPDATE:
                raise ValueError(
                    f"Bootloader UF2 block {i} has unexpected family 0x{family:08X} "
                    f"(expected 0x{UF2_FAMILY_BOOTLOADER_UPDATE:08X})"
                )
        return _parse_and_validate_bootloader(raw_segments, "UF2")

    blocks: list[tuple[int, bytes]] = []
    for addr, payload, _, _ in all_blocks:
        if len(payload) > UF2_DATA_SIZE:
            payload = payload[:UF2_DATA_SIZE]
        # Skip non-application blocks (e.g., MBR at 0x0)
        if addr < flash_offset:
            continue
        blocks.append((addr, payload))

    if not blocks:
        raise ValueError("No application blocks found in UF2")

    # Sort by address and create contiguous image
    blocks.sort(key=lambda b: b[0])
    base = blocks[0][0]
    end = blocks[-1][0] + len(blocks[-1][1])
    image_size = end - base

    # Allocate and fill (0xFF for gaps - erased flash)
    image = bytearray(b"\xFF" * image_size)
    for addr, payload in blocks:
        offset = addr - base
        image[offset : offset + len(payload)] = payload

    image_bytes = bytes(image)
    crc = zlib.crc32(image_bytes) & 0xFFFFFFFF

    print(f"UF2: {num_blocks} blocks, {len(blocks)} app blocks")
    print(f"     Base: 0x{base:08X}, Size: {image_size} bytes ({image_size/1024:.1f} KB)")
    print(f"     CRC32: 0x{crc:08X}")

    return FirmwareImage(
        data=image_bytes,
        base_address=base,
        board_target="",
        crc32=crc,
    )


# ── Intel HEX Parser ───────────────────────────────────────────────

def parse_hex(path: Path, flash_offset: int = 0x1000, bootloader: bool = False) -> FirmwareImage:
    """Parse an Intel HEX file and extract the application or bootloader binary.

    Supports record types 00 (data), 01 (EOF), 02 (extended segment),
    03/05 (start address), 04 (extended linear address).
    """
    all_records: list[tuple[int, bytes]] = []
    base_addr = 0  # Extended address (upper 16 bits)
    eof_seen = False

    with open(path, 'r') as f:
        for line_no, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            if eof_seen:
                raise ValueError(f"Line {line_no}: unexpected data after Intel HEX EOF record")
            if line[0] != ':':
                raise ValueError(f"Line {line_no}: invalid Intel HEX record (missing leading ':')")
            hex_body = line[1:]
            if len(hex_body) < 10 or (len(hex_body) & 1) != 0 or not all(
                c in '0123456789abcdefABCDEF' for c in hex_body
            ):
                raise ValueError(f"Line {line_no}: malformed Intel HEX digits")
            # Parse Intel HEX record
            raw = bytes.fromhex(hex_body)
            byte_count = raw[0]
            if len(raw) != 5 + byte_count:
                raise ValueError(f"Line {line_no}: record length mismatch")
            address = (raw[1] << 8) | raw[2]
            rec_type = raw[3]
            data = raw[4:4 + byte_count]
            checksum = raw[4 + byte_count]

            # Verify checksum
            calc_sum = sum(raw[:4 + byte_count]) & 0xFF
            calc_check = (~calc_sum + 1) & 0xFF
            if checksum != calc_check:
                raise ValueError(f"Line {line_no}: checksum mismatch "
                                 f"(got 0x{checksum:02X}, expected 0x{calc_check:02X})")

            if rec_type == 0x00:  # Data record
                full_addr = base_addr + address
                all_records.append((full_addr, data))
            elif rec_type == 0x01:  # EOF
                if byte_count != 0:
                    raise ValueError(f"Line {line_no}: invalid EOF record length {byte_count}")
                eof_seen = True
            elif rec_type == 0x02:  # Extended segment address
                if byte_count != 2:
                    raise ValueError(f"Line {line_no}: invalid extended segment record")
                base_addr = ((data[0] << 8) | data[1]) << 4
            elif rec_type == 0x04:  # Extended linear address
                if byte_count != 2:
                    raise ValueError(f"Line {line_no}: invalid extended linear record")
                base_addr = ((data[0] << 8) | data[1]) << 16
            elif rec_type in (0x03, 0x05):  # Start segment / linear address
                if byte_count != 4:
                    raise ValueError(f"Line {line_no}: invalid start address record")
            else:
                raise ValueError(f"Line {line_no}: unsupported Intel HEX record type 0x{rec_type:02X}")

    if not eof_seen:
        raise ValueError("Intel HEX file is missing an EOF record (:00000001FF)")

    is_bl_hex = _hex_indicates_bootloader(all_records)
    if bootloader or is_bl_hex:
        if not bootloader:
            raise ValueError(
                "Bootloader HEX image detected; pass --bootloader to perform a bootloader update"
            )
        return _parse_and_validate_bootloader(all_records, "HEX")

    records = [(addr, data) for addr, data in all_records if addr >= flash_offset]
    if not records:
        raise ValueError("No application data found in HEX file")

    # Sort by address and create contiguous image
    records.sort(key=lambda r: r[0])
    base = records[0][0]
    end = records[-1][0] + len(records[-1][1])
    image_size = end - base

    # Allocate and fill (0xFF for gaps)
    image = bytearray(b"\xFF" * image_size)
    for addr, data in records:
        offset = addr - base
        image[offset : offset + len(data)] = data

    image_bytes = bytes(image)
    crc = zlib.crc32(image_bytes) & 0xFFFFFFFF

    print(f"HEX: {len(records)} data records")
    print(f"     Base: 0x{base:08X}, Size: {image_size} bytes ({image_size/1024:.1f} KB)")
    print(f"     CRC32: 0x{crc:08X}")

    return FirmwareImage(
        data=image_bytes,
        base_address=base,
        board_target="",
        crc32=crc,
    )


def parse_firmware(path: Path, flash_offset: int = 0x1000, bootloader: bool = False) -> FirmwareImage:
    """Auto-detect UF2, HEX, or an MCUboot update binary."""
    suffix = path.suffix.lower()
    if suffix == '.uf2':
        return parse_uf2(path, flash_offset, bootloader=bootloader)
    elif suffix in ('.hex', '.ihex'):
        return parse_hex(path, flash_offset, bootloader=bootloader)
    elif suffix == '.bin':
        if bootloader:
            raise ValueError("Bootloader OTA only supports UF2 or Intel HEX images, not BIN")
        data = path.read_bytes()
        if len(data) < 32 or struct.unpack_from("<I", data, 0)[0] != 0x96F3B83D:
            raise ValueError("BIN is not an MCUboot update image")
        return FirmwareImage(
            data=data,
            base_address=0,
            board_target="",
            crc32=zlib.crc32(data) & 0xFFFFFFFF,
            mcuboot_image=True,
        )
    else:
        # Try to detect by content
        with open(path, 'rb') as f:
            magic = f.read(4)
        if magic == b'UF2\n' or (len(magic) >= 4 and
                struct.unpack_from("<I", magic, 0)[0] == UF2_MAGIC_START0):
            return parse_uf2(path, flash_offset, bootloader=bootloader)
        # Assume Intel HEX if it starts with ':'
        with open(path, 'r') as f:
            first_line = f.readline().strip()
        if first_line.startswith(':'):
            return parse_hex(path, flash_offset, bootloader=bootloader)
        raise ValueError(f"Unknown firmware format: {path.suffix}")


def looks_like_sd_plus_app(firmware: FirmwareImage, device_base: int) -> bool:
    """Check if firmware contains SoftDevice + Application.

    Detects by looking for a valid ARM Cortex-M vector table at the
    device's expected app start address within the firmware image.
    """
    if firmware.base_address >= device_base:
        return False
    offset = device_base - firmware.base_address
    if offset + 8 > len(firmware.data):
        return False

    # Read initial SP and reset vector at device's app base
    initial_sp = struct.unpack_from("<I", firmware.data, offset)[0]
    reset_vector = struct.unpack_from("<I", firmware.data, offset + 4)[0]

    # SP should point to RAM (0x20000000 - 0x20040000 for nRF52)
    sp_valid = 0x20000000 <= initial_sp <= 0x20040000
    # Reset vector should be in flash at/after device base (odd = Thumb)
    rv_valid = device_base <= reset_vector < 0x100000 and (reset_vector & 1) == 1

    return sp_valid and rv_valid


# ── HID Communication ──────────────────────────────────────────────

def enumerate_receivers() -> list[dict]:
    """Enumerate the main HID interface of connected receivers."""
    return main_hid_devices(hid)


def select_receiver(devices: list[dict], index: int | None = None) -> bytes:
    """Select a receiver device path.

    If index is specified, use it directly.
    If only one device, use it.
    If multiple, prompt the user.
    Returns the device path.
    """
    if not devices:
        print("Error: No SlimeNRF receivers found.")
        print(f"       (looking for VID={VID:#06x} PID={PID:#06x})")
        sys.exit(1)

    if index is not None:
        if index < 0 or index >= len(devices):
            print(f"Error: Receiver index {index} out of range (0-{len(devices)-1})")
            sys.exit(1)
        return devices[index]["path"]

    if len(devices) == 1:
        return devices[0]["path"]

    # Multiple devices — list and prompt
    print(f"\nMultiple receivers found ({len(devices)}):")
    for i, d in enumerate(devices):
        serial = d.get("serial_number", "") or "n/a"
        product = d.get("product_string", "") or "unknown"
        trackers = discover_trackers(d["path"])
        online = [t for t in sorted(trackers) if trackers[t]["online"]]
        tracker_str = ", ".join(str(t) for t in online) if online else "none online"
        print(f"  [{i}] {product}  (serial: {serial}, trackers: {tracker_str})")
    print()
    try:
        choice = input(f"Select receiver [0-{len(devices)-1}]: ")
        idx = int(choice.strip())
        if idx < 0 or idx >= len(devices):
            print("Invalid choice.")
            sys.exit(1)
        return devices[idx]["path"]
    except (ValueError, EOFError, KeyboardInterrupt):
        print("\nAborted.")
        sys.exit(1)


def discover_trackers(device_path: bytes, duration_s: float = 1.5) -> dict[int, dict]:
    """Open a receiver briefly and discover connected tracker IDs and addresses.

    Reads HID reports for `duration_s` seconds and extracts tracker info.

    Returns dict of tracker_id → {"addr": hex_string, "online": bool}.
    "online" is True if the tracker is actively sending data packets,
    False if only seen via device_addr registration (padding).
    """
    try:
        dev = hid.device()
        dev.open_path(device_path)
        dev.set_nonblocking(True)
    except Exception:
        return {}

    trackers: dict[int, dict] = {}
    deadline = time.monotonic() + duration_s

    while time.monotonic() < deadline:
        data = dev.read(REPORT_SIZE, timeout_ms=100)
        if not data or len(data) < 16:
            continue
        # Split 64-byte frame into 4 × 16-byte sub-reports
        for offset in range(0, min(len(data), 64), 16):
            sub = data[offset:offset + 16]
            if len(sub) < 8:
                continue
            pkt_type = sub[0]
            tid = sub[1]
            if pkt_type == 255 and tid < 64:
                # Device address registration (padding) — all registered trackers
                addr_bytes = sub[2:8]
                addr_str = "".join(f"{b:02X}" for b in reversed(addr_bytes))
                if tid not in trackers:
                    trackers[tid] = {"addr": addr_str, "online": False}
                else:
                    trackers[tid]["addr"] = addr_str
            elif pkt_type != 0 and pkt_type < 0xF0 and tid < 64:
                # Active data packet — tracker is online
                if tid not in trackers:
                    trackers[tid] = {"addr": "", "online": True}
                else:
                    trackers[tid]["online"] = True

    dev.close()
    return trackers


class OTAClient:
    """Communicates with the receiver via USB HID for OTA firmware updates."""

    def __init__(self, device_path: bytes | None = None):
        if device_path is None:
            devices = enumerate_receivers()
            if len(devices) != 1:
                raise ValueError("Select a unique main HID interface with --receiver N")
            device_path = devices[0]["path"]
        self.dev = hid.device()
        self.dev.open_path(device_path)
        self.dev.set_nonblocking(True)
        info = self.dev.get_product_string()
        print(f"Connected: {info}")

    def close(self):
        self.dev.close()

    def _write(self, data: bytes):
        """Send a 64-byte HID OUT report."""
        # hidapi on some platforms needs a prepended report ID byte (0x00)
        report = b"\x00" + data.ljust(REPORT_SIZE, b"\x00")
        if self.dev.write(report) != len(report):
            raise OSError("Incomplete HID report write")

    def _read(self, timeout_ms: int = 100) -> bytes | None:
        """Read a HID IN report. Returns None on timeout."""
        data = self.dev.read(REPORT_SIZE, timeout_ms)
        if data and len(data) > 0:
            return bytes(data)
        return None

    def _read_ota_reports(self, timeout_ms: int = 500) -> Iterator[bytes]:
        """Yield OTA reports before the next HID read can fail on disconnect.

        The receiver packs 4 × 16-byte sub-reports into each 64-byte HID frame.
        We need to check all 4 sub-reports for OTA data.
        """
        deadline = time.monotonic() + timeout_ms / 1000.0
        while time.monotonic() < deadline:
            remaining_ms = max(1, int((deadline - time.monotonic()) * 1000))
            data = self._read(timeout_ms=remaining_ms)
            if data is None:
                break  # No more data within deadline
            # Split 64-byte frame into 4 × 16-byte sub-reports
            for offset in range(0, min(len(data), REPORT_SIZE) - 15, 16):
                sub = data[offset:offset + 16]
                if 0xF0 <= sub[0] <= 0xF7:
                    yield sub

    # ── Commands ─────────────────────────────────────────────────

    def query_info(self, tracker_id: int):
        """Send firmware info query for a tracker."""
        pkt = bytearray(REPORT_SIZE)
        pkt[0] = HID_OTA_QUERY_INFO
        pkt[1] = tracker_id
        self._write(bytes(pkt))

    def send_begin(self, tracker_id: int, image_size: int, image_crc32: int,
                   total_packets: int, board_target: str, flash_base: int = 0):
        """Send OTA BEGIN packet."""
        pkt = bytearray(REPORT_SIZE)
        pkt[0] = HID_OTA_BEGIN
        pkt[1] = tracker_id
        struct.pack_into("<I", pkt, 2, image_size)
        struct.pack_into("<I", pkt, 6, image_crc32)
        struct.pack_into(">H", pkt, 10, total_packets)
        pkt[12] = OTA_PROTOCOL_VERSION
        target_bytes = board_target.encode("utf-8")[:OTA_BOARD_TARGET_MAX - 1]
        pkt[13 : 13 + len(target_bytes)] = target_bytes
        # Bytes 61-62: flash_base_address >> 12 (page-aligned, big-endian)
        if flash_base > 0:
            struct.pack_into(">H", pkt, 61, flash_base >> 12)
        self._write(bytes(pkt))

    def send_data(self, tracker_id: int, seq: int, data: bytes):
        """Send one OTA DATA packet (up to 44 bytes of firmware)."""
        pkt = bytearray(REPORT_SIZE)
        pkt[0] = HID_OTA_DATA
        pkt[1] = tracker_id
        struct.pack_into(">H", pkt, 2, seq)
        payload_len = min(len(data), OTA_DATA_MAX_PAYLOAD)
        pkt[4 : 4 + payload_len] = data[:payload_len]
        self._write(bytes(pkt))

    def send_verify(self, tracker_id: int):
        """Request CRC32 verification."""
        pkt = bytearray(REPORT_SIZE)
        pkt[0] = HID_OTA_VERIFY
        pkt[1] = tracker_id
        self._write(bytes(pkt))

    def send_activate(self, tracker_id: int):
        """Activate new firmware (writes bootloader settings, reboots)."""
        pkt = bytearray(REPORT_SIZE)
        pkt[0] = HID_OTA_ACTIVATE
        pkt[1] = tracker_id
        self._write(bytes(pkt))

    def send_abort(self, tracker_id: int = 0xFF):
        """Abort OTA session."""
        pkt = bytearray(REPORT_SIZE)
        pkt[0] = HID_OTA_ABORT
        pkt[1] = tracker_id
        self._write(bytes(pkt))

    # ── Status Parsing ───────────────────────────────────────────

    @staticmethod
    def parse_status(report: bytes) -> dict:
        """Parse an OTA_STATUS HID IN report."""
        if len(report) < 10 or report[0] != HID_OTA_STATUS:
            return {}
        return {
            "tracker_id": report[1],
            "status": report[2],
            "status_name": STATUS_NAMES.get(report[2], f"0x{report[2]:02X}"),
            "next_seq": struct.unpack_from(">H", report, 3)[0],
            "bytes_written": struct.unpack_from("<I", report, 5)[0],
            "ring_count": report[9],
            "begin_detail": report[11] if len(report) > 11 else 0,
        }

    @staticmethod
    def parse_fw_info(chunks: list[bytes]) -> dict:
        """Parse FW_INFO HID IN reports (5-6 chunks → 66-71 byte info)."""
        info_data = bytearray(71)
        for chunk in chunks:
            if len(chunk) < 3 or chunk[0] != HID_OTA_FW_INFO:
                continue
            idx = chunk[2]
            if idx > 5:
                continue
            offset = 2 + idx * 13  # Skip type+id in original ESB packet
            copy_len = min(13, len(info_data) - offset, len(chunk) - 3)
            if copy_len > 0:
                info_data[offset : offset + copy_len] = chunk[3 : 3 + copy_len]

        # Parse the firmware info payload
        major = info_data[2]
        minor = info_data[3]
        patch = info_data[4]
        build_dt_raw = struct.unpack_from(">I", info_data, 5)[0]
        year = ((build_dt_raw >> 25) & 0x7F) + 2020
        month = (build_dt_raw >> 21) & 0x0F
        day = (build_dt_raw >> 16) & 0x1F
        hour = (build_dt_raw >> 11) & 0x1F
        minute = (build_dt_raw >> 5) & 0x3F
        second = (build_dt_raw & 0x1F) * 2
        fw_size = struct.unpack_from("<I", info_data, 9)[0]
        bl_type = info_data[13]
        proto_ver = info_data[14]
        board_end = info_data.find(0, 15, 63)
        if board_end < 0:
            board_end = 63
        board_target = info_data[15:board_end].decode("utf-8", errors="replace")

        # Flash base address (bytes 63-64, page-aligned: value << 12)
        flash_base_raw = struct.unpack_from(">H", info_data, 63)[0]
        flash_base = flash_base_raw << 12

        bl_version = None
        if bl_type == 1 and info_data[67] == 0xB1 and (
            info_data[68] != 0 or info_data[69] != 0 or info_data[70] != 0
        ):
            bl_version = f"{info_data[68]}.{info_data[69]}.{info_data[70]}"

        bl_types = {
            0: "none",
            1: "adafruit_uf2",
            2: "nrf5_opendfu",
            3: "mcuboot",
        }

        return {
            "version": f"{major}.{minor}.{patch}",
            "build_date": f"{year}-{month:02d}-{day:02d} {hour:02d}:{minute:02d}:{second:02d}",
            "firmware_size": fw_size,
            "bootloader": bl_types.get(bl_type, f"unknown({bl_type})"),
            "bootloader_version": bl_version,
            "protocol_version": proto_ver,
            "board_target": board_target,
            "flash_base": flash_base,
        }

    def _iter_statuses(self, tracker_id: int, timeout_s: float) -> Iterator[dict]:
        deadline = time.monotonic() + timeout_s
        while (remaining := deadline - time.monotonic()) > 0:
            timeout_ms = min(200, max(1, int(remaining * 1000)))
            for report in self._read_ota_reports(timeout_ms=timeout_ms):
                if report[0] == HID_OTA_STATUS and report[1] == tracker_id:
                    yield self.parse_status(report)

    def wait_for_status(self, tracker_id: int, expected_statuses: set[int],
                        timeout_s: float = 30.0) -> dict | None:
        """Wait for a specific status from the tracker."""
        for status in self._iter_statuses(tracker_id, timeout_s):
            if status["status"] in expected_statuses:
                return status
        return None

    def wait_for_multi_status(self, tracker_ids: list[int],
                              expected_statuses: set[int],
                              timeout_s: float = 30.0,
                              resend_cb: "callable | None" = None,
                              resend_interval_s: float = 3.0,
                              on_status=None) -> dict[int, dict]:
        """Wait for specific status from multiple trackers.
        Returns dict of tracker_id → status for those that responded.

        If resend_cb is provided, it is called with each pending tracker_id
        every resend_interval_s seconds to retry the command.
        on_status, if supplied, observes reports for pending targets before filtering.
        """
        results: dict[int, dict] = {}
        pending = set(tracker_ids)
        deadline = time.monotonic() + timeout_s
        next_resend = time.monotonic() + resend_interval_s if resend_cb else deadline + 1
        resend_count = 0
        while pending and time.monotonic() < deadline:
            reports = self._read_ota_reports(timeout_ms=200)
            for r in reports:
                if len(r) < 2 or r[0] != HID_OTA_STATUS:
                    continue
                tid = r[1]
                if tid not in pending and tid not in results:
                    continue
                status = self.parse_status(r)
                code = status.get("status")
                if code is None or (tid not in pending and code not in TERMINAL_STATUSES):
                    continue
                if on_status is not None:
                    on_status(status)
                if code in expected_statuses:
                    results[tid] = status
                    pending.discard(tid)

            # Process reports already in the HID queue before resending BEGIN.
            if resend_cb and pending and next_resend <= time.monotonic() < deadline:
                resend_count += 1
                for tid in sorted(pending):
                    resend_cb(tid)
                    time.sleep(0.05)
                print(f"    (retry #{resend_count} for tracker{'s' if len(pending) > 1 else ''}"
                      f" {', '.join(str(t) for t in sorted(pending))})")
                next_resend = time.monotonic() + resend_interval_s
        return results


# ── OTA Update Procedure ────────────────────────────────────────────

def _collect_fw_info_chunks(
    client: OTAClient,
    target_id: int,
    initial_timeout_s: float,
    retry_s: float | None,
    quiet: bool,
) -> list[bytes] | None:
    """Collect mandatory FW_INFO chunks 0..4 (plus optional chunk 5), retrying once if incomplete."""
    for attempt in range(2):
        client.query_info(target_id)
        chunks: dict[int, bytes] = {}
        start = time.monotonic()
        deadline = start + initial_timeout_s
        next_resend = (start + retry_s) if retry_s is not None else deadline + 1.0
        while time.monotonic() < deadline and len(chunks) < 6:
            if not chunks and time.monotonic() >= next_resend:
                client.query_info(target_id)
                next_resend = time.monotonic() + (retry_s or initial_timeout_s)
            reports = client._read_ota_reports(timeout_ms=200)
            for r in reports:
                if (len(r) >= 3 and r[0] == HID_OTA_FW_INFO and r[1] == target_id
                        and r[2] < 6 and r[2] not in chunks):
                    if not chunks:
                        deadline = time.monotonic() + OTA_QUERY_CHUNKS_TIMEOUT_S
                    chunks[r[2]] = r
                    if not quiet:
                        print(f"  [chunk {r[2]}] data={r.hex()}")

        if not chunks:
            return None
        if all(i in chunks for i in range(5)):
            return [chunks[k] for k in sorted(chunks)]
        if attempt == 0 and not quiet:
            missing = [i for i in range(5) if i not in chunks]
            print(f"  Warning: Incomplete FW_INFO (missing chunks {missing}); retrying...")

    if not quiet:
        print("  Error: Incomplete FW_INFO response (missing mandatory chunks 0..4).")
    return None


def do_query_info(client: OTAClient, tracker_id: int, quiet: bool = False):
    """Query and display firmware info from a tracker."""
    if not quiet:
        print(f"\nQuerying firmware info for tracker {tracker_id}...")

    chunks = _collect_fw_info_chunks(
        client, tracker_id, OTA_QUERY_TIMEOUT_S, OTA_QUERY_RETRY_S, quiet
    )
    if not chunks:
        if not quiet:
            print("Error: No complete firmware info response received.")
            print("       Make sure the tracker is connected and responding.")
        return None

    info = OTAClient.parse_fw_info(chunks)
    if not quiet:
        print(f"\n  Firmware Version: {info['version']}")
        print(f"  Build Date:      {info['build_date']}")
        print(f"  Firmware Size:   {info['firmware_size']} bytes")
        bl_str = info['bootloader']
        if info.get('bootloader_version'):
            bl_str += f" (v{info['bootloader_version']})"
        print(f"  Bootloader:      {bl_str}")
        print(f"  OTA Protocol:    v{info['protocol_version']}")
        print(f"  Board Target:    {info['board_target']}")
        print(f"  Flash Base:      0x{info['flash_base']:08X}")
    return info


def do_update(client: OTAClient, tracker_ids: list[int], firmware: FirmwareImage,
              board_target: str, no_verify: bool = False, no_activate: bool = False):
    """Perform OTA update for one or more trackers with the same firmware.

    All trackers in tracker_ids must use the same firmware image.
    Data is streamed once; the receiver fans it out via per-tracker cursors.
    """
    if firmware.is_bootloader and len(tracker_ids) != 1:
        raise ValueError("Bootloader OTA must update one tracker at a time (parallel=1)")
    if firmware.is_bootloader and no_verify:
        raise ValueError("--no-verify is not allowed for bootloader OTA")
    cleanup_ids = set()
    try:
        return _do_update(
            client, tracker_ids, firmware, board_target, cleanup_ids,
            no_verify=no_verify, no_activate=no_activate,
        )
    finally:
        for tid in sorted(cleanup_ids):
            try:
                client.send_abort(tid)
            except Exception as exc:
                print(f"  Warning: Failed to send ABORT to tracker {tid}: {exc}")


def _do_update(client: OTAClient, tracker_ids: list[int], firmware: FirmwareImage,
               board_target: str, cleanup_ids: set[int],
               no_verify: bool = False, no_activate: bool = False):
    image_size = len(firmware.data)
    total_packets = (image_size + OTA_DATA_MAX_PAYLOAD - 1) // OTA_DATA_MAX_PAYLOAD
    n_targets = len(tracker_ids)

    print(f"\n{'='*60}")
    if firmware.is_bootloader:
        print(f"  ESB OTA Bootloader Update (Parallel)")
        print(f"  Bootloader ID: {firmware.bootloader_board_id} ({firmware.bootloader_chip})")
        if firmware.bootloader_version:
            print(f"  BL Version:   {firmware.bootloader_version}")
    else:
        print(f"  ESB OTA Firmware Update (Parallel)")
    print(f"  Trackers:     {', '.join(str(t) for t in tracker_ids)} ({n_targets} target{'s' if n_targets > 1 else ''})")
    print(f"  Board Target: {board_target}")
    print(f"  Image Size:   {image_size} bytes ({image_size/1024:.1f} KB)")
    print(f"  Flash Base:   0x{firmware.base_address:08X}")
    print(f"  Packets:      {total_packets}")
    print(f"  CRC32:        0x{firmware.crc32:08X}")
    print(f"{'='*60}")

    # ── Step 1: Send BEGIN to each tracker ───────────────────────
    print(f"\n[1/4] Sending BEGIN to {n_targets} tracker(s)...")
    for tid in tracker_ids:
        client.send_begin(tid, image_size, firmware.crc32,
                          total_packets, board_target, firmware.base_address)
        time.sleep(0.05)  # Small delay between BEGINs

    # Wait for all trackers to be READY (with PC-side retry every 3s, 15s timeout)
    def _resend_begin(tid):
        client.send_begin(tid, image_size, firmware.crc32,
                          total_packets, board_target, firmware.base_address)

    busy_ids = set()

    def _observe_begin(st):
        tid = st["tracker_id"]
        if st["status"] in (OTA_STATUS_READY, OTA_STATUS_RECEIVING):
            cleanup_ids.add(tid)
        elif st["status"] in TERMINAL_STATUSES:
            cleanup_ids.discard(tid)
        elif st["begin_detail"] == OTA_BEGIN_DETAIL_BUSY and tid not in busy_ids:
            print(f"  Tracker {tid}: BEGIN busy (retrying)")
            busy_ids.add(tid)

    ready_statuses = client.wait_for_multi_status(
        tracker_ids,
        {OTA_STATUS_READY, OTA_STATUS_RECEIVING} | TERMINAL_STATUSES,
        timeout_s=15.0,
        resend_cb=_resend_begin,
        resend_interval_s=3.0,
        on_status=_observe_begin,
    )

    # Check results
    active_ids = []
    unanswered = []
    for tid in tracker_ids:
        st = ready_statuses.get(tid)
        if st is None:
            unanswered.append(tid)
        elif st["status"] in TERMINAL_STATUSES:
            reason = ("a recent healthy direct link is required"
                      if st["begin_detail"] == OTA_BEGIN_DETAIL_DIRECT_REQUIRED
                      else st["status_name"])
            print(f"  Tracker {tid}: Rejected ({reason})")
        else:
            print(f"  Tracker {tid}: Ready")
            active_ids.append(tid)

    if unanswered:
        # DATA has no session/target isolation: a late BEGIN could also
        # receive this batch. Never abort a target we didn't see join.
        ids = ', '.join(str(tid) for tid in unanswered)
        raise TimeoutError(f"No confirmed BEGIN result for tracker(s) {ids}; not sending firmware data.")

    if not active_ids:
        print("Error: No trackers ready for update.")
        return False

    # ── Step 2: Stream DATA packets ─────────────────────────────
    print(f"\n[2/4] Streaming firmware data to {len(active_ids)} tracker(s)...")
    next_seq_to_send = 0
    last_progress = -1
    retransmit_count = 0
    start_time = time.monotonic()

    # Track per-tracker status for retransmission
    tracker_next_seq: dict[int, int] = {tid: 0 for tid in active_ids}

    BURST_SIZE = 48  # max packets per burst before checking status
    # Max packets in-flight (PC sent but tracker hasn't confirmed).
    # Must be < receiver ring buffer size (128) to prevent ring overflow.
    MAX_IN_FLIGHT = RING_BUFFER_SIZE - 16  # 111
    warmup = True  # start slow until we get first STATUS from tracker
    max_attempts = 5  # max gap-fill re-stream attempts
    attempt = 0
    overall_timeout = time.monotonic() + 120.0  # 2 minute total timeout

    while attempt < max_attempts and time.monotonic() < overall_timeout:
        # ── Streaming phase: send all remaining packets ──
        while next_seq_to_send < total_packets and time.monotonic() < overall_timeout:
            # Compute in-flight count (packets sent but not yet confirmed)
            min_consumed = min(tracker_next_seq.get(t, 0) for t in active_ids)
            in_flight = next_seq_to_send - min_consumed

            if in_flight >= MAX_IN_FLIGHT:
                # Ring buffer at capacity — wait for tracker to consume
                reports = client._read_ota_reports(timeout_ms=50)
                for r in reports:
                    if r[0] == HID_OTA_STATUS and r[1] in active_ids:
                        st = OTAClient.parse_status(r)
                        tid = r[1]
                        if st["begin_detail"] == OTA_BEGIN_DETAIL_BUSY:
                            continue
                        if st["status"] in TERMINAL_STATUSES:
                            cleanup_ids.discard(tid)
                            print(f"\n  Tracker {tid}: Error: {st['status_name']}")
                            active_ids.remove(tid)
                            if not active_ids:
                                print("  All trackers failed.")
                                return False
                            continue
                        tracker_next_seq[tid] = st["next_seq"]
                        if warmup:
                            warmup = False
                # Update progress while waiting
                min_consumed = min(tracker_next_seq.get(t, 0) for t in active_ids)
                progress = (min_consumed * 100) // total_packets
                if progress != last_progress:
                    elapsed = time.monotonic() - start_time
                    bytes_consumed = min(min_consumed * OTA_DATA_MAX_PAYLOAD, image_size)
                    speed = bytes_consumed / elapsed if elapsed > 0 else 0
                    bar = "█" * (progress // 5) + "░" * (20 - progress // 5)
                    targets_str = f" [{len(active_ids)} targets]" if n_targets > 1 else ""
                    print(f"\r  [{bar}] {progress:3d}% "
                          f"({bytes_consumed/1024:.0f}/{image_size/1024:.0f} KB) "
                          f"{speed/1024:.1f} KB/s{targets_str}", end="", flush=True)
                    last_progress = progress
                continue

            # Dynamic burst size: send up to available headroom
            can_send = MAX_IN_FLIGHT - in_flight
            if warmup:
                burst = min(8, can_send)
            else:
                burst = min(BURST_SIZE, can_send)

            sent_count = 0
            for _ in range(burst):
                if next_seq_to_send >= total_packets:
                    break
                offset = next_seq_to_send * OTA_DATA_MAX_PAYLOAD
                chunk = firmware.data[offset : offset + OTA_DATA_MAX_PAYLOAD]
                if not chunk:
                    break
                client.send_data(active_ids[0], next_seq_to_send, chunk)
                next_seq_to_send += 1
                sent_count += 1

            read_timeout = 50 if warmup else 5
            reports = client._read_ota_reports(timeout_ms=read_timeout)
            for r in reports:
                if r[0] == HID_OTA_STATUS and r[1] in active_ids:
                    st = OTAClient.parse_status(r)
                    tid = r[1]
                    if st["begin_detail"] == OTA_BEGIN_DETAIL_BUSY:
                        continue
                    if st["status"] in TERMINAL_STATUSES:
                        cleanup_ids.discard(tid)
                        print(f"\n  Tracker {tid}: Error: {st['status_name']}")
                        active_ids.remove(tid)
                        if not active_ids:
                            print("  All trackers failed.")
                            return False
                        continue
                    tracker_next_seq[tid] = st["next_seq"]
                    if warmup:
                        warmup = False

            # Progress display
            min_consumed = min(tracker_next_seq.get(t, 0) for t in active_ids)
            progress = (min_consumed * 100) // total_packets
            if progress != last_progress:
                elapsed = time.monotonic() - start_time
                bytes_consumed = min(min_consumed * OTA_DATA_MAX_PAYLOAD, image_size)
                speed = bytes_consumed / elapsed if elapsed > 0 else 0
                bar = "█" * (progress // 5) + "░" * (20 - progress // 5)
                targets_str = f" [{len(active_ids)} targets]" if n_targets > 1 else ""
                print(f"\r  [{bar}] {progress:3d}% "
                      f"({bytes_consumed/1024:.0f}/{image_size/1024:.0f} KB) "
                      f"{speed/1024:.1f} KB/s{targets_str}", end="", flush=True)
                last_progress = progress

        # ── Gap-fill: wait for tracker to finish consuming ──────────
        # With seq-indexed ring buffer, the receiver automatically retransmits
        # lost ACKs. Gap-fill only needed if receiver dropped HID packets.
        stall_count = 0
        prev_min_seq = -1
        gap_timeout = time.monotonic() + 15.0

        while time.monotonic() < gap_timeout:
            min_consumed = min(tracker_next_seq.get(t, 0) for t in active_ids)
            if min_consumed >= total_packets:
                break

            reports = client._read_ota_reports(timeout_ms=200)
            for r in reports:
                if r[0] == HID_OTA_STATUS and r[1] in active_ids:
                    st = OTAClient.parse_status(r)
                    tid = r[1]
                    if st["begin_detail"] == OTA_BEGIN_DETAIL_BUSY:
                        continue
                    if st["status"] in TERMINAL_STATUSES:
                        cleanup_ids.discard(tid)
                        active_ids.remove(tid)
                        continue
                    tracker_next_seq[tid] = st["next_seq"]

            if not active_ids:
                return False
            min_consumed = min(tracker_next_seq.get(t, 0) for t in active_ids)
            if min_consumed >= total_packets:
                break

            in_flight = next_seq_to_send - min_consumed
            if min_consumed == prev_min_seq:
                stall_count += 1
                if stall_count >= 5 and in_flight == 0:
                    # Stalled with empty ring — receiver lost some packets
                    remaining = total_packets - min_consumed
                    print(f"\n  Gap-fill #{attempt+1}: resending from seq {min_consumed} "
                          f"({remaining} remaining)")
                    retransmit_count += remaining
                    next_seq_to_send = min_consumed
                    warmup = False
                    attempt += 1
                    break
            else:
                stall_count = 0
            prev_min_seq = min_consumed

            # Update progress
            progress = (min_consumed * 100) // total_packets
            if progress != last_progress:
                elapsed_now = time.monotonic() - start_time
                bytes_consumed = min(min_consumed * OTA_DATA_MAX_PAYLOAD, image_size)
                speed = bytes_consumed / elapsed_now if elapsed_now > 0 else 0
                bar = "█" * (progress // 5) + "░" * (20 - progress // 5)
                print(f"\r  [{bar}] {progress:3d}% "
                      f"({bytes_consumed/1024:.0f}/{image_size/1024:.0f} KB) "
                      f"{speed/1024:.1f} KB/s", end="", flush=True)
                last_progress = progress
        else:
            # gap_timeout expired without resolving or stalling — break outer loop
            break

        # Check if all consumed
        min_consumed = min(tracker_next_seq.get(t, 0) for t in active_ids)
        if min_consumed >= total_packets:
            break

    elapsed = time.monotonic() - start_time
    effective_speed = image_size * len(active_ids) / elapsed / 1024
    print(f"\n  Transfer complete: {image_size/1024:.1f} KB in {elapsed:.1f}s "
          f"({image_size/elapsed/1024:.1f} KB/s per tracker, "
          f"{effective_speed:.1f} KB/s total)")
    if retransmit_count > 0:
        print(f"  Retransmissions: {retransmit_count} packets")

    # ── Step 3: Verify CRC32 for each tracker ───────────────────
    if no_verify and not firmware.is_bootloader:
        print(f"\n[3/4] Skipping CRC32 verification (--no-verify).")
        verified_ids = list(active_ids)
    else:
        print(f"\n[3/4] Requesting CRC32 verification...")
        time.sleep(0.5)
        for tid in active_ids:
            client.send_verify(tid)
            time.sleep(0.05)

        verify_results = client.wait_for_multi_status(
            active_ids,
            {OTA_STATUS_VERIFY_OK} | TERMINAL_STATUSES,
            timeout_s=30.0,
            resend_cb=lambda tid: client.send_verify(tid),
            resend_interval_s=3.0,
        )

        verified_ids = []
        for tid in active_ids:
            st = verify_results.get(tid)
            if st is None:
                print(f"  Tracker {tid}: No verification response")
            elif st["status"] != OTA_STATUS_VERIFY_OK:
                cleanup_ids.discard(tid)
                print(f"  Tracker {tid}: Verification FAILED ({st['status_name']})")
            else:
                print(f"  Tracker {tid}: CRC32 verified OK")
                verified_ids.append(tid)

    if not verified_ids:
        print("  Error: No trackers passed verification.")
        return False

    if no_activate:
        print(f"\n[4/4] Skipping activation (--no-activate); aborting staged session(s)...")
        return len(verified_ids) == len(tracker_ids)

    # ── Step 4: Activate verified trackers ──────────────────────
    print(f"\n[4/4] Activating new firmware on {len(verified_ids)} tracker(s)...")
    for tid in verified_ids:
        client.send_activate(tid)
        time.sleep(0.05)

    accepted_ids: set[int] = set()

    def _observe_activate(st):
        tid = st["tracker_id"]
        if st["status"] in (OTA_STATUS_ACTIVATING, OTA_STATUS_COMPLETE):
            accepted_ids.add(tid)
            cleanup_ids.discard(tid)

    activate_results = client.wait_for_multi_status(
        verified_ids,
        TERMINAL_STATUSES,
        timeout_s=15.0,
        resend_cb=lambda tid: client.send_activate(tid),
        resend_interval_s=3.0,
        on_status=_observe_activate,
    )

    success_count = 0
    for tid in verified_ids:
        st = activate_results.get(tid)
        if st is not None and st["status"] == OTA_STATUS_COMPLETE:
            cleanup_ids.discard(tid)
            if firmware.is_bootloader:
                print(f"  Tracker {tid}: Activation accepted; verify new bootloader version via --info after reboot.")
            else:
                print(f"  Tracker {tid}: Firmware activated, rebooting!")
            success_count += 1
        elif st is None and tid in accepted_ids:
            cleanup_ids.discard(tid)
            print(f"  Tracker {tid}: Activation accepted (rebooting); verify after reboot via --info.")
            success_count += 1
        elif st is None:
            print(f"  Tracker {tid}: Activation NOT confirmed (no response)")
        else:
            cleanup_ids.discard(tid)
            print(f"  Tracker {tid}: Activation failed ({st['status_name']})")

    return success_count == len(tracker_ids)


# ── Receiver Self-OTA ───────────────────────────────────────────────

def do_receiver_query_info(client: OTAClient) -> dict | None:
    """Query and display firmware info from the receiver itself."""
    print(f"\nQuerying receiver firmware info...")

    ordered = _collect_fw_info_chunks(
        client, RECEIVER_OTA_ID, 5.0, None, quiet=False
    )
    if not ordered:
        print("Error: No complete firmware info response from receiver.")
        return None

    info = OTAClient.parse_fw_info(ordered)
    print(f"\n  Firmware Version: {info['version']}")
    print(f"  Build Date:      {info['build_date']}")
    print(f"  Firmware Size:   {info['firmware_size']} bytes")
    bl_str = info['bootloader']
    if info.get('bootloader_version'):
        bl_str += f" (v{info['bootloader_version']})"
    print(f"  Bootloader:      {bl_str}")
    print(f"  OTA Protocol:    v{info['protocol_version']}")
    print(f"  Board Target:    {info['board_target']}")
    print(f"  Flash Base:      0x{info['flash_base']:08X}")
    if info.get("bootloader") == "nrf5_opendfu":
        print(f"\n  ⚠ nRF5 OpenDFU bootloader: self-OTA not available (ACL flash protection).")
        print(f"    Update this receiver via SWD or DFU instead.")
    return info


def do_receiver_update(client: OTAClient, firmware: FirmwareImage,
                       board_target: str, no_verify: bool = False,
                       no_activate: bool = False):
    """Perform OTA update on the receiver itself.

    Simpler than tracker OTA: no ESB relay, no ring buffer, direct HID transfer.
    """
    if firmware.is_bootloader and no_verify:
        raise ValueError("--no-verify is not allowed for bootloader OTA")
    image_size = len(firmware.data)
    total_packets = (image_size + OTA_DATA_MAX_PAYLOAD - 1) // OTA_DATA_MAX_PAYLOAD

    print(f"\n{'='*60}")
    if firmware.is_bootloader:
        print(f"  Receiver Self-OTA Bootloader Update")
        print(f"  Bootloader ID: {firmware.bootloader_board_id} ({firmware.bootloader_chip})")
        if firmware.bootloader_version:
            print(f"  BL Version:   {firmware.bootloader_version}")
    else:
        print(f"  Receiver Self-OTA Firmware Update")
    print(f"  Board Target: {board_target}")
    print(f"  Image Size:   {image_size} bytes ({image_size/1024:.1f} KB)")
    print(f"  Flash Base:   0x{firmware.base_address:08X}")
    print(f"  Packets:      {total_packets}")
    print(f"  CRC32:        0x{firmware.crc32:08X}")
    print(f"{'='*60}")

    # ── Step 1: Send BEGIN ───────────────────────────────────────
    print(f"\n[1/4] Sending BEGIN to receiver...")
    client.send_begin(RECEIVER_OTA_ID, image_size, firmware.crc32,
                      total_packets, board_target, firmware.base_address)

    # Wait for READY status
    status = client.wait_for_status(
        RECEIVER_OTA_ID,
        {OTA_STATUS_READY, OTA_STATUS_RECEIVING} | TERMINAL_STATUSES,
        timeout_s=10.0,
    )

    if status is None:
        print("  Error: No response from receiver")
        return False

    if status["status"] not in (OTA_STATUS_READY, OTA_STATUS_RECEIVING):
        reason = ("another receiver OTA session is already active (run --abort first)"
                  if status.get("begin_detail") == OTA_BEGIN_DETAIL_BUSY
                  else status["status_name"])
        print(f"  Error: Receiver rejected OTA ({reason})")
        return False

    if status["next_seq"] != 0 or status["bytes_written"] != 0:
        print(
            f"  Error: Receiver returned an existing in-progress OTA session "
            f"(next_seq={status['next_seq']}, bytes={status['bytes_written']}); aborting."
        )
        client.send_abort(RECEIVER_OTA_ID)
        return False

    print(f"  Receiver ready")
    needs_abort = True
    try:
        # ── Step 2: Stream DATA packets ─────────────────────────────
        print(f"\n[2/4] Streaming firmware data to receiver...")
        start_time = time.monotonic()
        last_progress = -1
        receiver_next_seq = 0

        for seq in range(total_packets):
            offset = seq * OTA_DATA_MAX_PAYLOAD
            chunk = firmware.data[offset : offset + OTA_DATA_MAX_PAYLOAD]
            client.send_data(RECEIVER_OTA_ID, seq, chunk)

            # Read status periodically
            if (seq + 1) % 50 == 0 or seq == total_packets - 1:
                reports = client._read_ota_reports(timeout_ms=5)
                for r in reports:
                    if r[0] == HID_OTA_STATUS and r[1] == RECEIVER_OTA_ID:
                        st = OTAClient.parse_status(r)
                        if st["status"] in TERMINAL_STATUSES:
                            print(f"\n  Error: {st['status_name']}")
                            return False
                        receiver_next_seq = st["next_seq"]

            # Progress display
            progress = ((seq + 1) * 100) // total_packets
            if progress != last_progress:
                elapsed = time.monotonic() - start_time
                bytes_sent = min((seq + 1) * OTA_DATA_MAX_PAYLOAD, image_size)
                speed = bytes_sent / elapsed if elapsed > 0 else 0
                bar = "█" * (progress // 5) + "░" * (20 - progress // 5)
                print(f"\r  [{bar}] {progress:3d}% "
                      f"({bytes_sent/1024:.0f}/{image_size/1024:.0f} KB) "
                      f"{speed/1024:.1f} KB/s", end="", flush=True)
                last_progress = progress

        elapsed = time.monotonic() - start_time
        print(f"\n  Transfer complete: {image_size/1024:.1f} KB in {elapsed:.1f}s "
              f"({image_size/elapsed/1024:.1f} KB/s)")

        # ── Step 3: Verify CRC32 ────────────────────────────────────
        if no_verify and not firmware.is_bootloader:
            print(f"\n[3/4] Skipping CRC32 verification (--no-verify).")
        else:
            print(f"\n[3/4] Requesting CRC32 verification...")
            time.sleep(0.5)
            client.send_verify(RECEIVER_OTA_ID)

            status = client.wait_for_status(
                RECEIVER_OTA_ID,
                {OTA_STATUS_VERIFY_OK} | TERMINAL_STATUSES,
                timeout_s=30.0,
            )

            if status is None:
                print("  Error: No verification response")
                return False

            if status["status"] != OTA_STATUS_VERIFY_OK:
                print(f"  Verification FAILED ({status['status_name']})")
                return False

            print(f"  CRC32 verified OK")

        if no_activate:
            print(f"\n[4/4] Skipping activation (--no-activate); aborting staged session...")
            return True

        # ── Step 4: Activate ────────────────────────────────────────
        print(f"\n[4/4] Activating new firmware...")
        needs_abort = False
        client.send_activate(RECEIVER_OTA_ID)

        accepted = False
        try:
            for status in client._iter_statuses(RECEIVER_OTA_ID, timeout_s=10.0):
                code = status["status"]
                if code == OTA_STATUS_COMPLETE:
                    print("  Receiver reported OTA complete. Boot into the new firmware is not confirmed.")
                    return True
                if code in TERMINAL_STATUSES:
                    print(f"  Error: Receiver activation failed ({status['status_name']})")
                    return False
                if code == OTA_STATUS_ACTIVATING:
                    accepted = True
        except OSError as exc:
            print(f"  Lost receiver status during activation: {exc}")

        if accepted:
            print("  Receiver accepted activation. Completion and boot are not confirmed.")
        else:
            print("  Error: Receiver activation was not confirmed.")
        return accepted
    finally:
        if needs_abort:
            try:
                client.send_abort(RECEIVER_OTA_ID)
            except Exception:
                pass


# ── CLI ─────────────────────────────────────────────────────────────

def parse_tracker_ids(value: str) -> list[int]:
    """Parse comma-separated tracker IDs: '0,1,2,3' → [0, 1, 2, 3]"""
    ids = []
    for part in value.split(","):
        part = part.strip()
        if "-" in part:
            # Support ranges: '0-3' → [0, 1, 2, 3]
            start, end = part.split("-", 1)
            ids.extend(range(int(start), int(end) + 1))
        else:
            ids.append(int(part))
    return sorted(set(ids))


def main():
    parser = argparse.ArgumentParser(
        description="ESB OTA Firmware Update Tool for SlimeNRF",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""\
Examples:
  %(prog)s firmware.uf2 --tracker 0
  %(prog)s firmware.uf2 --tracker 0,1,2,3      # Parallel update
  %(prog)s firmware.uf2 --tracker 0-7           # Range of trackers
  %(prog)s --info --tracker 0
  %(prog)s --abort
  %(prog)s --receiver-info                       # Query receiver firmware info
  %(prog)s firmware.uf2 --receiver-update        # OTA update the receiver itself
  %(prog)s firmware.hex --receiver-update        # Intel HEX format also supported
        """,
    )
    parser.add_argument("firmware", nargs="?", type=Path,
                        help="UF2 firmware file to flash")
    parser.add_argument("-t", "--tracker", type=str, default="0",
                        help="Target tracker ID(s): single (0), list (0,1,2), or range (0-3)")
    parser.add_argument("-b", "--board", type=str, default="",
                        help="Board target string override (e.g. promicro_uf2/nrf52840)")
    parser.add_argument("--info", action="store_true",
                        help="Query firmware info from tracker(s)")
    parser.add_argument("--abort", action="store_true",
                        help="Abort any active OTA session")
    parser.add_argument("--flash-offset", type=lambda x: int(x, 0),
                        default=0x1000,
                        help="Flash load offset (default: 0x1000)")
    parser.add_argument("-r", "--receiver", type=int, default=None,
                        help="Receiver index when multiple are connected (use --list to see)")
    parser.add_argument("--list", action="store_true",
                        help="List connected receivers and their trackers")
    parser.add_argument("--scan", action="store_true",
                        help="Scan all receivers and query firmware info from each tracker")
    parser.add_argument("--no-verify", action="store_true",
                        help="Skip CRC32 verification (not recommended)")
    parser.add_argument("--no-activate", action="store_true",
                        help="Don't activate after upload (for testing)")
    parser.add_argument("--receiver-info", action="store_true",
                        help="Query firmware info from the receiver itself")
    parser.add_argument("--receiver-update", action="store_true",
                        help="OTA update the receiver itself (not trackers)")
    parser.add_argument("--bootloader", action="store_true",
                        help="Flash an Adafruit UF2/HEX bootloader image via Nordic MBR")

    args = parser.parse_args()
    tracker_ids = parse_tracker_ids(args.tracker)

    if args.bootloader and args.no_verify:
        print("Error: --no-verify is not allowed with --bootloader.")
        sys.exit(1)

    if not args.firmware and not args.info and not args.abort and not args.list and not args.scan and not args.receiver_info and not args.receiver_update:
        parser.print_help()
        sys.exit(1)

    # Enumerate receivers
    devices = enumerate_receivers()

    if args.list:
        if not devices:
            print("No SlimeNRF receivers found.")
        else:
            print(f"Found {len(devices)} receiver(s):")
            for i, d in enumerate(devices):
                serial = d.get("serial_number", "") or "n/a"
                product = d.get("product_string", "") or "unknown"
                trackers = discover_trackers(d["path"])
                print(f"  [{i}] {product}  (serial: {serial})")
                if trackers:
                    for tid in sorted(trackers):
                        info = trackers[tid]
                        addr = info["addr"]
                        online = info["online"]
                        parts = [f"Tracker {tid}"]
                        if addr:
                            parts.append(f"({addr})")
                        parts.append("online" if online else "offline")
                        print(f"       {' '.join(parts)}")
                else:
                    print(f"       No trackers detected")
        return

    if args.scan:
        if not devices:
            print("No SlimeNRF receivers found.")
            return
        print(f"Scanning {len(devices)} receiver(s)...\n")
        for i, d in enumerate(devices):
            serial = d.get("serial_number", "") or "n/a"
            product = d.get("product_string", "") or "unknown"
            trackers = discover_trackers(d["path"])
            print(f"Receiver [{i}] {product}  (serial: {serial})")
            if not trackers:
                print(f"  No trackers detected\n")
                continue

            online_ids = [tid for tid in sorted(trackers) if trackers[tid]["online"]]
            offline_ids = [tid for tid in sorted(trackers) if not trackers[tid]["online"]]

            if not online_ids:
                for tid in sorted(trackers):
                    addr = trackers[tid]["addr"]
                    print(f"  Tracker {tid} ({addr})  offline")
                print()
                continue

            # Open receiver to query firmware info for online trackers
            try:
                client = OTAClient(d["path"])
            except Exception as e:
                print(f"  Error opening receiver: {e}\n")
                continue
            for tid in online_ids:
                addr = trackers[tid]["addr"]
                info = do_query_info(client, tid, quiet=True)
                if info:
                    print(f"  Tracker {tid} ({addr})  v{info['version']}  "
                          f"{info['build_date']}  {info['board_target']}  "
                          f"flash:0x{info['flash_base']:05X}  "
                          f"{info['firmware_size']/1024:.0f}KB")
                else:
                    print(f"  Tracker {tid} ({addr})  no response")
            for tid in offline_ids:
                addr = trackers[tid]["addr"]
                print(f"  Tracker {tid} ({addr})  offline")
            client.close()
            print()
        return

    device_path = select_receiver(devices, args.receiver)

    # Open HID device
    try:
        client = OTAClient(device_path)
    except Exception as e:
        print(f"Error: Cannot open HID device (VID={VID:#06x} PID={PID:#06x}): {e}")
        print("       Make sure the receiver is connected via USB.")
        sys.exit(1)

    try:
        if args.abort:
            print("Sending OTA abort (receiver + trackers)...")
            client.send_abort(RECEIVER_OTA_ID)
            client.send_abort(0xFF)  # Abort all trackers
            print("Abort sent.")
            return

        if args.info:
            for tid in tracker_ids:
                do_query_info(client, tid)
            return

        if args.receiver_info:
            do_receiver_query_info(client)
            return

        if args.receiver_update:
            if not args.firmware or not args.firmware.exists():
                print(f"Error: Firmware file not found: {args.firmware}")
                sys.exit(1)

            firmware = parse_firmware(args.firmware, args.flash_offset, bootloader=args.bootloader)

            # Query receiver info to get board target
            if args.board:
                board_target = args.board
                if firmware.is_bootloader and firmware.bootloader_chip:
                    if ("nrf52840" in board_target and firmware.bootloader_chip != "nrf52840") or (
                        "nrf52833" in board_target and firmware.bootloader_chip != "nrf52833"
                    ):
                        print(f"\n  ERROR: Bootloader image chip ({firmware.bootloader_chip}) does not match board target '{board_target}'.")
                        sys.exit(1)
            else:
                info = do_receiver_query_info(client)
                if not info or not info.get("board_target"):
                    print("Error: Cannot determine receiver board target.")
                    print("       Use --board to specify manually.")
                    sys.exit(1)
                board_target = info["board_target"]

                # Block OTA for nRF5 OpenDFU bootloader (ACL write-protects app region)
                if info.get("bootloader") == "nrf5_opendfu":
                    print("\n  ✗ Receiver has nRF5 OpenDFU bootloader — self-OTA is not supported.")
                    print("    The bootloader sets ACL flash write-protection on the app region,")
                    print("    preventing in-place firmware copy. Update via SWD or DFU instead.")
                    sys.exit(1)

                if firmware.is_bootloader:
                    if info.get("bootloader") != "adafruit_uf2":
                        print("\n  ERROR: Bootloader OTA is only supported on devices with Adafruit UF2 bootloader.")
                        sys.exit(1)
                    if ("nrf52840" in board_target and firmware.bootloader_chip != "nrf52840") or (
                        "nrf52833" in board_target and firmware.bootloader_chip != "nrf52833"
                    ):
                        print(f"\n  ERROR: Bootloader image chip ({firmware.bootloader_chip}) does not match receiver '{board_target}'.")
                        sys.exit(1)
                else:
                    if (info.get("bootloader") == "mcuboot") != firmware.mcuboot_image:
                        print("\n  ERROR: MCUboot targets require an update BIN; other targets require UF2/HEX.")
                        sys.exit(1)

                    # Validate flash base
                    rcv_base = info.get("flash_base", 0)
                    if rcv_base == 0 and looks_like_sd_plus_app(firmware, 0x27000):
                        # Old firmware doesn't report flash_base, but firmware is SD+App
                        rcv_base = 0x27000
                    if rcv_base != 0 and firmware.base_address != rcv_base:
                        if firmware.base_address > rcv_base:
                            print(f"\n  ERROR: Firmware base 0x{firmware.base_address:08X} > receiver base 0x{rcv_base:08X}")
                            print(f"    Target firmware requires SoftDevice that is not present.")
                            print(f"    Cannot flash this firmware via OTA.")
                            sys.exit(1)
                        # firmware.base_address < rcv_base: check if SD+App or pure app
                        if looks_like_sd_plus_app(firmware, rcv_base):
                            print(f"\n  Detected SD+App image, extracting app at 0x{rcv_base:08X}...")
                            firmware = parse_firmware(args.firmware, flash_offset=rcv_base)
                        else:
                            print(f"\n  Cross-base update: firmware at 0x{firmware.base_address:08X}, receiver at 0x{rcv_base:08X}")
                            print(f"  (Transitioning from SoftDevice to no-SoftDevice firmware)")

            if firmware.is_bootloader:
                print("\n  WARNING: Bootloader OTA writes the device bootloader via Nordic MBR.")
                print("  Do not disconnect USB power during activation and reboot.")

            try:
                prompt = "\n  Proceed with receiver BOOTLOADER OTA? [y/N] " if firmware.is_bootloader else "\n  Proceed with receiver OTA? [y/N] "
                resp = input(prompt)
            except (EOFError, KeyboardInterrupt):
                print("\nAborted.")
                return

            if resp.lower() not in ("y", "yes"):
                print("Aborted.")
                return

            success = do_receiver_update(
                client, firmware, board_target,
                no_verify=args.no_verify, no_activate=args.no_activate,
            )
            if not success:
                sys.exit(1)
            return

        # ── Firmware update ──────────────────────────────────────
        if not args.firmware or not args.firmware.exists():
            print(f"Error: Firmware file not found: {args.firmware}")
            sys.exit(1)

        # Parse firmware (UF2 or HEX)
        firmware = parse_firmware(args.firmware, args.flash_offset, bootloader=args.bootloader)

        # Query info from all targets and group by board_target
        board_groups: dict[str, list[int]] = {}
        for tid in tracker_ids:
            if args.board:
                if firmware.is_bootloader and firmware.bootloader_chip:
                    if "nrf52833" in args.board:
                        print(f"\n  ERROR: nRF52833 trackers do not support Option 1 bootloader OTA (insufficient staging flash).")
                        sys.exit(1)
                    if ("nrf52840" in args.board and firmware.bootloader_chip != "nrf52840") or (
                        "nrf52833" in args.board and firmware.bootloader_chip != "nrf52833"
                    ):
                        print(f"\n  ERROR: Bootloader image chip ({firmware.bootloader_chip}) does not match board target '{args.board}'.")
                        sys.exit(1)
                # User override — all trackers use same board target
                board_groups.setdefault(args.board, []).append(tid)
            else:
                info = do_query_info(client, tid)
                if info and info.get("board_target"):
                    bt = info["board_target"]

                    # Block OTA for nRF5 OpenDFU bootloader trackers
                    if info.get("bootloader") == "nrf5_opendfu":
                        print(f"\n  ⚠ Tracker {tid} has nRF5 OpenDFU bootloader — OTA not supported (ACL flash protection).")
                        print(f"    Update via SWD or DFU instead. Skipping.")
                        continue

                    if firmware.is_bootloader:
                        if info.get("bootloader") != "adafruit_uf2":
                            print(f"\n  ERROR: Tracker {tid} does not use Adafruit UF2 bootloader — skipping.")
                            continue
                        if "nrf52833" in bt:
                            print(f"\n  ERROR: Tracker {tid} ('{bt}') is nRF52833 — Option 1 bootloader OTA is not supported on nRF52833 trackers. Skipping.")
                            continue
                        if ("nrf52840" in bt and firmware.bootloader_chip != "nrf52840") or (
                            "nrf52833" in bt and firmware.bootloader_chip != "nrf52833"
                        ):
                            print(f"\n  ERROR: Tracker {tid} ('{bt}') does not match bootloader chip ({firmware.bootloader_chip}) — skipping.")
                            continue
                    else:
                        if (info.get("bootloader") == "mcuboot") != firmware.mcuboot_image:
                            print(f"\n  ERROR: Tracker {tid} bootloader and firmware format do not match.")
                            print("    MCUboot requires an update BIN; UF2/OpenDFU requires UF2/HEX.")
                            continue

                        # Validate flash base address
                        tracker_base = info.get("flash_base", 0)
                        if tracker_base == 0 and looks_like_sd_plus_app(firmware, 0x27000):
                            # Old firmware doesn't report flash_base, but firmware is SD+App
                            tracker_base = 0x27000
                        if tracker_base != 0 and firmware.base_address != tracker_base:
                            if firmware.base_address > tracker_base:
                                # Firmware expects SoftDevice not present — block
                                print(f"\n  ERROR: Firmware base 0x{firmware.base_address:08X} > tracker base 0x{tracker_base:08X}")
                                print(f"    Target firmware requires SoftDevice that is not present.")
                                print(f"    Skipping tracker {tid}.")
                                continue
                            # firmware.base_address < tracker_base: check if SD+App or pure app
                            if looks_like_sd_plus_app(firmware, tracker_base):
                                print(f"\n  Detected SD+App image, extracting app at 0x{tracker_base:08X}...")
                                try:
                                    firmware = parse_firmware(args.firmware, flash_offset=tracker_base)
                                except ValueError as e:
                                    print(f"\n  ERROR: Cannot extract app from SD+App image: {e}")
                                    print(f"    Skipping tracker {tid}.")
                                    continue
                            else:
                                print(f"\n  Cross-base update: firmware at 0x{firmware.base_address:08X}, tracker at 0x{tracker_base:08X}")
                                print(f"  (Transitioning from SoftDevice to no-SoftDevice firmware)")

                    board_groups.setdefault(bt, []).append(tid)
                else:
                    print(f"\n  Warning: Could not get info for tracker {tid}, skipping.")

        if not board_groups:
            print("\nError: No valid targets found.")
            sys.exit(1)

        # Show update plan
        print(f"\n{'='*60}")
        print(f"  Update Plan:")
        for bt, ids in board_groups.items():
            if firmware.is_bootloader or "nrf52833" in bt:
                mp = 1
            elif "nrf52840" in bt:
                mp = 2
            else:
                mp = 2
            batches = (len(ids) + mp - 1) // mp
            print(f"    Board '{bt}': trackers {ids} (max {mp} parallel, {batches} batch{'es' if batches > 1 else ''})")
        if len(board_groups) > 1:
            print(f"    ({len(board_groups)} board groups, will update sequentially)")
        print(f"{'='*60}")

        if firmware.is_bootloader:
            print("  WARNING: Bootloader OTA updates the device bootloader via Nordic MBR.")
            print("  Ensure battery >= 30% and do not power off during activation.")

        try:
            prompt = "\n  Proceed with BOOTLOADER OTA? [y/N] " if firmware.is_bootloader else "\n  Proceed? [y/N] "
            resp = input(prompt)
        except (EOFError, KeyboardInterrupt):
            print("\nAborted.")
            return

        if resp.lower() not in ("y", "yes"):
            print("Aborted.")
            return

        # Update each board group (different boards sequentially,
        # same board trackers in parallel; bootloader updates always run serially)
        all_success = True
        for board_target, group_ids in board_groups.items():
            # Determine max parallel based on chip type and update kind
            if firmware.is_bootloader or "nrf52833" in board_target:
                max_parallel = 1
            elif "nrf52840" in board_target:
                max_parallel = 2
            else:
                max_parallel = 2  # default conservative limit
            for i in range(0, len(group_ids), max_parallel):
                batch = group_ids[i:i+max_parallel]
                success = do_update(
                    client, batch, firmware, board_target,
                    no_verify=args.no_verify, no_activate=args.no_activate,
                )
                if not success:
                    all_success = False
                if i + max_parallel < len(group_ids):
                    time.sleep(2.0)  # Brief pause between batches

        if all_success:
            print(f"\n{'='*60}")
            print("  OTA update completed successfully!")
            print(f"{'='*60}")
        else:
            print(f"\n{'='*60}")
            print("  OTA update completed with errors.")
            print("  Failed trackers should reboot to UF2 bootloader for recovery.")
            print(f"{'='*60}")
            sys.exit(1)

    except (OSError, ValueError) as exc:
        print(f"\nError: {exc}")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\n\nInterrupted.")
        sys.exit(1)
    finally:
        client.close()


if __name__ == "__main__":
    main()
