#!/usr/bin/env python3
# /// script
# dependencies = [
#   "hidapi",
# ]
# ///
"""
USB HID console and log streaming client for SlimeNRF receiver (Usage Page 0xFF01).

Examples:
  hid_console.py --query
  hid_console.py --cmd info
  hid_console.py --tail --boot --level inf
  hid_console.py --banner
"""

from __future__ import annotations

import argparse
import codecs
from dataclasses import dataclass
import struct
import sys
import threading
import time
from typing import Callable

from hid_interfaces import CONSOLE_USAGE, CONSOLE_USAGE_PAGE, PID, VID, console_hid_devices

REPORT_SIZE = 64
HEADER_SIZE = 4
MAX_PAYLOAD = 60
PROTO_VERSION = 1

VTYPE_CTRL = 0x11
VTYPE_CMD = 0x12
VTYPE_LOG = 0x13

OP_QUERY = 0
OP_SUBSCRIBE = 1
OP_RENEW = 2
OP_UNSUBSCRIBE = 3

ST_OK = 0
ST_EINVAL = 1
ST_ENOSPC = 2
ST_EBUSY = 3
ST_ENOENT = 4
ST_ENOTSUP = 5

STATUS_NAMES = {
    ST_OK: "OK",
    ST_EINVAL: "EINVAL",
    ST_ENOSPC: "ENOSPC",
    ST_EBUSY: "EBUSY",
    ST_ENOENT: "ENOENT",
    ST_ENOTSUP: "ENOTSUP",
}

STATE_DETACHED = 0
STATE_IDLE = 1
STATE_SUBSCRIBED = 2

STATE_NAMES = {
    STATE_DETACHED: "DETACHED",
    STATE_IDLE: "IDLE",
    STATE_SUBSCRIBED: "SUBSCRIBED",
}

CAP_LOG_STREAM = 1 << 0
CAP_BOOT_REPLAY = 1 << 1
CAP_CMD_INPUT = 1 << 2
CAP_LEVEL_FILTER = 1 << 3

SUB_FLAG_REPLAY_BOOT = 1 << 0
SUB_FLAG_PRINT_BANNER = 1 << 1

CMD_FLAG_EOM = 1 << 0
CMD_FLAG_RESET = 1 << 1

LOG_FLAG_BOOT_REPLAY = 1 << 0
LOG_FLAG_DROPPED_BEFORE = 1 << 1

LOG_LEVEL_ALL = 0
LOG_LEVEL_ERR = 1
LOG_LEVEL_WRN = 2
LOG_LEVEL_INF = 3
LOG_LEVEL_DBG = 4
LOG_LEVEL_RAW_ONLY = 0xFF

LEVEL_MAP = {
    "all": LOG_LEVEL_ALL,
    "err": LOG_LEVEL_ERR,
    "wrn": LOG_LEVEL_WRN,
    "warn": LOG_LEVEL_WRN,
    "inf": LOG_LEVEL_INF,
    "info": LOG_LEVEL_INF,
    "dbg": LOG_LEVEL_DBG,
    "debug": LOG_LEVEL_DBG,
    "raw": LOG_LEVEL_RAW_ONLY,
}

RENEW_INTERVAL_S = 5.0


@dataclass(frozen=True)
class CtrlAck:
    seq: int
    status: int
    orig_vtype: int
    orig_op: int
    raw_len: int
    proto_ver: int = 0
    state: int = 0
    caps: int = 0
    max_line_len: int = 0
    lease_ms: int = 0
    boot_buffered_bytes: int = 0
    session_gen: int = 0
    tx_dropped_bytes: int = 0
    uptime_ms: int = 0
    cmd_len: int = 0

    @property
    def status_name(self) -> str:
        return STATUS_NAMES.get(self.status, f"STATUS({self.status})")

    @property
    def state_name(self) -> str:
        return STATE_NAMES.get(self.state, f"STATE({self.state})")


@dataclass(frozen=True)
class LogData:
    seq: int
    flags: int
    data: bytes

    @property
    def is_boot_replay(self) -> bool:
        return bool(self.flags & LOG_FLAG_BOOT_REPLAY)

    @property
    def dropped_before(self) -> bool:
        return bool(self.flags & LOG_FLAG_DROPPED_BEFORE)


def parse_log_level(value: str | int) -> int:
    if isinstance(value, int):
        if value in (0, 1, 2, 3, 4, 0xFF):
            return value
        raise ValueError(f"Unsupported log level: {value}")
    text = value.strip().lower()
    if text in LEVEL_MAP:
        return LEVEL_MAP[text]
    parsed = int(text, 0)
    if parsed in (0, 1, 2, 3, 4, 0xFF):
        return parsed
    raise ValueError(f"Unsupported log level: {value}")


def validate_cmd_text(line: str) -> bytes:
    try:
        raw = line.encode("ascii")
    except UnicodeEncodeError as exc:
        raise ValueError("CLI command must be printable ASCII or tab") from exc
    for b in raw:
        if not ((0x20 <= b <= 0x7E) or b == 0x09):
            raise ValueError(f"Disallowed CLI byte: 0x{b:02X}")
    return raw


def _pad_report(vtype: int, seq: int, flags: int, payload: bytes) -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"Payload too large: {len(payload)} > {MAX_PAYLOAD}")
    hdr = bytes((vtype & 0xFF, seq & 0xFF, flags & 0xFF, len(payload)))
    return (hdr + payload).ljust(REPORT_SIZE, b"\x00")


def encode_query(seq: int) -> bytes:
    return _pad_report(VTYPE_CTRL, seq, 0, bytes((OP_QUERY,)))


def encode_subscribe(
    seq: int,
    *,
    replay_boot: bool = False,
    print_banner: bool = False,
    log_level: int = LOG_LEVEL_ALL,
) -> bytes:
    if log_level not in (0, 1, 2, 3, 4, 0xFF):
        raise ValueError(f"Invalid log level: {log_level}")
    sub_flags = 0
    if replay_boot:
        sub_flags |= SUB_FLAG_REPLAY_BOOT
    if print_banner:
        sub_flags |= SUB_FLAG_PRINT_BANNER
    return _pad_report(VTYPE_CTRL, seq, 0, bytes((OP_SUBSCRIBE, sub_flags, log_level, 0)))


def encode_renew(seq: int, session_gen: int) -> bytes:
    payload = struct.pack("<BI", OP_RENEW, session_gen & 0xFFFFFFFF)
    return _pad_report(VTYPE_CTRL, seq, 0, payload)


def encode_unsubscribe(seq: int, session_gen: int) -> bytes:
    payload = struct.pack("<BI", OP_UNSUBSCRIBE, session_gen & 0xFFFFFFFF)
    return _pad_report(VTYPE_CTRL, seq, 0, payload)


def encode_cmd_chunks(
    line: str,
    seq_start: int,
    *,
    reset_first: bool = True,
) -> list[tuple[int, bytes]]:
    raw = validate_cmd_text(line)
    if not raw:
        flags = CMD_FLAG_EOM | (CMD_FLAG_RESET if reset_first else 0)
        seq = seq_start & 0xFF
        return [(seq, _pad_report(VTYPE_CMD, seq, flags, b""))]

    chunks: list[tuple[int, bytes]] = []
    offset = 0
    idx = 0
    while offset < len(raw):
        piece = raw[offset:offset + MAX_PAYLOAD]
        offset += len(piece)
        flags = 0
        if idx == 0 and reset_first:
            flags |= CMD_FLAG_RESET
        if offset >= len(raw):
            flags |= CMD_FLAG_EOM
        seq = (seq_start + idx) & 0xFF
        chunks.append((seq, _pad_report(VTYPE_CMD, seq, flags, piece)))
        idx += 1
    return chunks


def decode_report(raw: bytes | bytearray | list[int]) -> CtrlAck | LogData | None:
    data = bytes(raw)
    if len(data) < HEADER_SIZE:
        return None
    vtype, seq, flags, plen = data[0], data[1], data[2], data[3]
    if plen > MAX_PAYLOAD or len(data) < HEADER_SIZE + plen:
        return None
    payload = data[HEADER_SIZE:HEADER_SIZE + plen]

    if vtype == VTYPE_LOG:
        if plen == 0:
            return None
        return LogData(seq=seq, flags=flags, data=payload)

    if vtype == VTYPE_CTRL:
        if plen < 2:
            return None
        orig_vtype = payload[0]
        orig_op = payload[1]
        if plen == 24 and orig_vtype == VTYPE_CTRL:
            proto_ver, state, caps, max_line_len, lease_ms, boot_bytes, gen, drops, uptime = (
                struct.unpack("<BBHHHHIII", payload[2:24])
            )
            return CtrlAck(
                seq=seq,
                status=flags,
                orig_vtype=orig_vtype,
                orig_op=orig_op,
                raw_len=plen,
                proto_ver=proto_ver,
                state=state,
                caps=caps,
                max_line_len=max_line_len,
                lease_ms=lease_ms,
                boot_buffered_bytes=boot_bytes,
                session_gen=gen,
                tx_dropped_bytes=drops,
                uptime_ms=uptime,
            )
        if plen == 4 and orig_vtype == VTYPE_CMD:
            (cmd_len,) = struct.unpack("<H", payload[2:4])
            return CtrlAck(
                seq=seq,
                status=flags,
                orig_vtype=orig_vtype,
                orig_op=orig_op,
                raw_len=plen,
                cmd_len=cmd_len,
            )
        return CtrlAck(
            seq=seq,
            status=flags,
            orig_vtype=orig_vtype,
            orig_op=orig_op,
            raw_len=plen,
        )

    return None


def format_caps(caps: int) -> str:
    names = []
    if caps & CAP_LOG_STREAM:
        names.append("LOG_STREAM")
    if caps & CAP_BOOT_REPLAY:
        names.append("BOOT_REPLAY")
    if caps & CAP_CMD_INPUT:
        names.append("CMD_INPUT")
    if caps & CAP_LEVEL_FILTER:
        names.append("LEVEL_FILTER")
    return ",".join(names) if names else "NONE"


class LogStreamPrinter:
    """Format incoming LOG_DATA frames with sequence-gap and firmware-drop markers."""

    def __init__(self, write_fn: Callable[[str], None] | None = None):
        self._write = write_fn or self._stdout_write
        self._expected_seq: int | None = None
        self._decoder = codecs.getincrementaldecoder("utf-8")(errors="replace")

    @staticmethod
    def _stdout_write(text: str) -> None:
        sys.stdout.write(text)
        sys.stdout.flush()

    def reset(self) -> None:
        self._expected_seq = None
        self._decoder.reset()

    def handle(self, frame: LogData) -> None:
        discontinuity = False
        if self._expected_seq is not None and frame.seq != self._expected_seq:
            gap = (frame.seq - self._expected_seq) & 0xFF
            self._decoder.reset()
            discontinuity = True
            self._write(f"\n[hid_console: {gap} USB log frame(s) lost]\n")
        self._expected_seq = (frame.seq + 1) & 0xFF

        if frame.dropped_before:
            if not discontinuity:
                self._decoder.reset()
            self._write("\n[hid_console: firmware log buffer overflowed]\n")

        text = self._decoder.decode(frame.data, final=False)
        if text:
            self._write(text)


class HidConsoleClient:
    """Client for SlimeNRF receiver hid_dev_console (Usage Page 0xFF01)."""

    def __init__(
        self,
        dev=None,
        *,
        serial: str | None = None,
        device_path: bytes | None = None,
        renew_interval_s: float = RENEW_INTERVAL_S,
        monotonic: Callable[[], float] | None = None,
        on_log: Callable[[LogData], None] | None = None,
        auto_resubscribe: bool = False,
        on_resubscribe: Callable[[CtrlAck], None] | None = None,
    ):
        self._owns_dev = dev is None
        self._closed = False
        self._dev = dev if dev is not None else self._open_device(serial, device_path)
        self._lock = threading.RLock()
        self._monotonic = time.monotonic if monotonic is None else monotonic
        self._renew_interval_s = renew_interval_s
        self._on_log = on_log
        self._auto_resubscribe = auto_resubscribe
        self._on_resubscribe = on_resubscribe
        self._resubscribe_needed = False
        self._seq = 1
        self.session_gen = 0
        self.subscribed = False
        self.last_renew_at = 0.0
        self._last_sub_opts = (False, False, LOG_LEVEL_ALL)

    def set_auto_resubscribe(
        self,
        enabled: bool,
        *,
        on_resubscribe: Callable[[CtrlAck], None] | None = None,
    ) -> None:
        with self._lock:
            self._auto_resubscribe = enabled
            if on_resubscribe is not None:
                self._on_resubscribe = on_resubscribe
            if not enabled:
                self._resubscribe_needed = False

    @staticmethod
    def _open_device(serial: str | None, device_path: bytes | None):
        try:
            import hid
        except ImportError as exc:
            raise RuntimeError("hidapi not installed (pip install hidapi)") from exc

        if device_path is not None:
            dev = hid.device()
            dev.open_path(device_path)
            return dev

        matches = console_hid_devices(hid, receiver_serial=serial)
        if not matches:
            hint = f" (serial={serial})" if serial else ""
            raise RuntimeError(
                f"No SlimeNRF HID console found{hint} "
                f"(VID=0x{VID:04X} PID=0x{PID:04X} UsagePage=0x{CONSOLE_USAGE_PAGE:04X} "
                f"Usage=0x{CONSOLE_USAGE:02X})"
            )
        if len(matches) > 1 and serial is None:
            serials = ", ".join(m.get("serial_number") or "<unknown>" for m in matches)
            raise RuntimeError(f"Multiple SlimeNRF HID consoles found ({serials}); pass --serial")

        dev = hid.device()
        dev.open_path(matches[0]["path"])
        return dev

    def _next_seq(self) -> int:
        seq = self._seq
        self._seq = (self._seq + 1) & 0xFF
        return seq

    def _write_report(self, report64: bytes) -> None:
        if len(report64) != REPORT_SIZE:
            raise ValueError(f"Report must be {REPORT_SIZE} bytes")
        written = self._dev.write(b"\x00" + report64)
        if isinstance(written, int) and written < 0:
            raise OSError(f"HID write failed (returned {written})")

    def _read_decoded(self, timeout_ms: int) -> CtrlAck | LogData | None:
        raw = self._dev.read(REPORT_SIZE, timeout_ms)
        if not raw:
            return None
        return decode_report(raw)

    def _dispatch_log(self, frame: LogData) -> None:
        if self._on_log is not None:
            self._on_log(frame)

    def _wait_ack(
        self,
        expected_seq: int,
        expected_vtype: int,
        expected_op: int | None,
        timeout_s: float,
    ) -> CtrlAck:
        deadline = self._monotonic() + timeout_s
        while True:
            remaining = deadline - self._monotonic()
            if remaining <= 0:
                raise TimeoutError(f"Timed out waiting for CTRL_ACK (seq={expected_seq})")
            wait_ms = max(1, min(50, int(remaining * 1000)))
            pkt = self._read_decoded(wait_ms)
            if pkt is None:
                continue
            if isinstance(pkt, LogData):
                self._dispatch_log(pkt)
                continue
            if pkt.seq == expected_seq and pkt.orig_vtype == expected_vtype:
                if expected_op is None or pkt.orig_op == expected_op:
                    return pkt
                if pkt.raw_len == 2 and pkt.orig_op == 0:
                    return pkt

    def query(self, timeout_s: float = 1.0) -> CtrlAck:
        with self._lock:
            seq = self._next_seq()
            self._write_report(encode_query(seq))
            return self._wait_ack(seq, VTYPE_CTRL, OP_QUERY, timeout_s)

    def subscribe(
        self,
        *,
        replay_boot: bool = False,
        print_banner: bool = False,
        log_level: int = LOG_LEVEL_ALL,
        timeout_s: float = 1.0,
    ) -> CtrlAck:
        with self._lock:
            seq = self._next_seq()
            report = encode_subscribe(
                seq,
                replay_boot=replay_boot,
                print_banner=print_banner,
                log_level=log_level,
            )
            self._write_report(report)
            ack = self._wait_ack(seq, VTYPE_CTRL, OP_SUBSCRIBE, timeout_s)
            if ack.status == ST_OK:
                self.session_gen = ack.session_gen
                self.subscribed = True
                self._resubscribe_needed = False
                self.last_renew_at = self._monotonic()
                self._last_sub_opts = (replay_boot, print_banner, log_level)
            return ack

    def renew(self, timeout_s: float = 1.0) -> CtrlAck:
        with self._lock:
            seq = self._next_seq()
            self._write_report(encode_renew(seq, self.session_gen))
            ack = self._wait_ack(seq, VTYPE_CTRL, OP_RENEW, timeout_s)
            if ack.status == ST_OK:
                self.last_renew_at = self._monotonic()
            elif ack.status == ST_ENOENT:
                self.subscribed = False
                self.session_gen = 0
            return ack

    def unsubscribe(self, timeout_s: float = 1.0) -> CtrlAck:
        with self._lock:
            seq = self._next_seq()
            self._write_report(encode_unsubscribe(seq, self.session_gen))
            ack = self._wait_ack(seq, VTYPE_CTRL, OP_UNSUBSCRIBE, timeout_s)
            if ack.status == ST_OK:
                self.subscribed = False
                self._resubscribe_needed = False
                self.session_gen = 0
            return ack

    def send_command(self, line: str, timeout_s: float = 1.0) -> CtrlAck:
        with self._lock:
            seq_start = self._seq
            chunks = encode_cmd_chunks(line, seq_start, reset_first=True)
            self._seq = (seq_start + len(chunks)) & 0xFF
            for _seq, frame in chunks:
                self._write_report(frame)
            final_seq = chunks[-1][0]
            return self._wait_ack(final_seq, VTYPE_CMD, 0, timeout_s)

    def _resubscribe(self, timeout_s: float = 1.0) -> CtrlAck:
        with self._lock:
            saved_opts = self._last_sub_opts
            _, _, log_level = saved_opts
            self._resubscribe_needed = True
            self.last_renew_at = self._monotonic()
            try:
                sub_ack = self.subscribe(
                    replay_boot=False,
                    print_banner=False,
                    log_level=log_level,
                    timeout_s=timeout_s,
                )
            finally:
                self._last_sub_opts = saved_opts
            if sub_ack.status == ST_OK:
                self._resubscribe_needed = False
            else:
                self._resubscribe_needed = True
                self.last_renew_at = self._monotonic()
            if self._on_resubscribe is not None:
                self._on_resubscribe(sub_ack)
            return sub_ack

    def maybe_renew(
        self,
        timeout_s: float = 1.0,
        *,
        auto_resubscribe: bool | None = None,
    ) -> CtrlAck | None:
        with self._lock:
            if self._closed:
                return None
            should_resub = (
                self._auto_resubscribe if auto_resubscribe is None else auto_resubscribe
            )
            if not self.subscribed:
                if not (should_resub and self._resubscribe_needed):
                    return None
                if self._monotonic() - self.last_renew_at < self._renew_interval_s:
                    return None
                return self._resubscribe(timeout_s=timeout_s)
            if self._monotonic() - self.last_renew_at < self._renew_interval_s:
                return None
            ack = self.renew(timeout_s=timeout_s)
            if ack.status == ST_ENOENT and should_resub:
                return self._resubscribe(timeout_s=timeout_s)
            return ack

    def poll_once(self, timeout_ms: int = 50) -> CtrlAck | LogData | None:
        with self._lock:
            if self._closed:
                return None
            self.maybe_renew()
            if self._closed:
                return None
            pkt = self._read_decoded(timeout_ms)
            if isinstance(pkt, LogData):
                self._dispatch_log(pkt)
            return pkt

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            try:
                if self.subscribed:
                    self.unsubscribe(timeout_s=0.3)
            except Exception:
                pass
            self._closed = True
            if self._owns_dev:
                try:
                    self._dev.close()
                except Exception:
                    pass


def _print_query(ack: CtrlAck) -> None:
    print(f"status:              {ack.status_name} ({ack.status})")
    print(f"proto_ver:           {ack.proto_ver}")
    print(f"state:               {ack.state_name} ({ack.state})")
    print(f"caps:                0x{ack.caps:04X} ({format_caps(ack.caps)})")
    print(f"max_line_len:        {ack.max_line_len}")
    print(f"lease_ms:            {ack.lease_ms}")
    print(f"boot_buffered_bytes: {ack.boot_buffered_bytes}")
    print(f"session_gen:         {ack.session_gen}")
    print(f"tx_dropped_bytes:    {ack.tx_dropped_bytes}")
    print(f"uptime_ms:           {ack.uptime_ms}")


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="SlimeNRF Receiver USB HID console client (Usage Page 0xFF01)"
    )
    parser.add_argument("--serial", help="Filter receiver by USB serial number")
    parser.add_argument("--path", help="Open explicit HID device path (UTF-8 encoded)")
    parser.add_argument("--query", action="store_true", help="Query console status and exit")
    parser.add_argument(
        "--cmd",
        action="append",
        dest="cmds",
        help="Send a console command and print output (may be repeated)",
    )
    parser.add_argument("--tail", action="store_true", help="Stream logs until interrupted")
    parser.add_argument(
        "--boot",
        action=argparse.BooleanOptionalAction,
        default=None,
        help="Replay pre-subscribe boot log ring (default: on for --tail/interactive, off for --cmd)",
    )
    parser.add_argument("--banner", action="store_true", help="Request console banner on subscribe")
    parser.add_argument(
        "--level",
        default="all",
        help="Log level filter: all|err|wrn|inf|dbg|raw or 0..4|255 (default: all)",
    )
    parser.add_argument(
        "--cmd-wait",
        type=float,
        default=0.3,
        help="Idle drain window in seconds after each --cmd (default: 0.3)",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    level = parse_log_level(args.level)
    device_path = args.path.encode("utf-8") if args.path else None

    printer = LogStreamPrinter()
    client = HidConsoleClient(
        serial=args.serial,
        device_path=device_path,
        on_log=printer.handle,
    )

    try:
        if args.query:
            ack = client.query()
            _print_query(ack)
            return 0 if ack.status == ST_OK else 1

        if args.cmds:
            replay_boot = bool(args.boot) if args.boot is not None else False
            ack = client.subscribe(
                replay_boot=replay_boot,
                print_banner=args.banner,
                log_level=level,
            )
            if ack.status != ST_OK:
                print(f"SUBSCRIBE failed: {ack.status_name}", file=sys.stderr)
                return 1
            for cmd in args.cmds:
                cmd_ack = client.send_command(cmd)
                if cmd_ack.status != ST_OK:
                    print(
                        f"CMD {cmd!r} failed: {cmd_ack.status_name}",
                        file=sys.stderr,
                    )
                    return 1
                idle_since = time.monotonic()
                max_deadline = idle_since + max(2.0, args.cmd_wait * 4.0)
                while time.monotonic() < max_deadline:
                    pkt = client.poll_once(timeout_ms=25)
                    if pkt is not None:
                        idle_since = time.monotonic()
                    elif time.monotonic() - idle_since >= args.cmd_wait:
                        break
            if not args.tail:
                return 0

        replay_boot = True if args.boot is None else bool(args.boot)
        if not client.subscribed:
            ack = client.subscribe(
                replay_boot=replay_boot,
                print_banner=args.banner,
                log_level=level,
            )
            if ack.status != ST_OK:
                print(f"SUBSCRIBE failed: {ack.status_name}", file=sys.stderr)
                return 1

        def _on_resubscribe(sub_ack: CtrlAck) -> None:
            if sub_ack.status == ST_OK:
                printer.reset()
                print(
                    f"\n[hid_console: lease lost, re-subscribed (gen={sub_ack.session_gen})]",
                    file=sys.stderr,
                )
            else:
                print(
                    f"\n[hid_console: lease lost, re-subscribe failed: {sub_ack.status_name}]",
                    file=sys.stderr,
                )

        client.set_auto_resubscribe(True, on_resubscribe=_on_resubscribe)

        if args.tail:
            while True:
                client.poll_once(timeout_ms=50)

        stop = threading.Event()

        def reader_loop() -> None:
            while not stop.is_set():
                try:
                    client.poll_once(timeout_ms=50)
                except Exception as exc:
                    if not stop.is_set():
                        print(f"\n[hid_console error: {exc}]", file=sys.stderr)
                    stop.set()
                    break

        reader = threading.Thread(target=reader_loop, daemon=True)
        reader.start()
        try:
            for raw_line in sys.stdin:
                line = raw_line.rstrip("\r\n")
                try:
                    cmd_ack = client.send_command(line)
                    if cmd_ack.status != ST_OK:
                        print(f"[cmd rejected: {cmd_ack.status_name}]", file=sys.stderr)
                except ValueError as exc:
                    print(f"[invalid input: {exc}]", file=sys.stderr)
        finally:
            stop.set()
            reader.join(timeout=1.0)
        return 0
    except KeyboardInterrupt:
        return 0
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
