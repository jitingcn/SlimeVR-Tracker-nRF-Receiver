#!/usr/bin/env python3
"""Unit tests for scripts/hid_interfaces.py and scripts/hid_console.py."""

from __future__ import annotations

from collections import deque
from contextlib import redirect_stderr
import io
from pathlib import Path
import struct
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))

import hid_console as hc
import hid_interfaces as hi


def _pack_ctrl_ack(
    seq: int,
    status: int,
    op: int,
    *,
    state: int = hc.STATE_IDLE,
    caps: int = 0x000F,
    max_line_len: int = 127,
    lease_ms: int = 15000,
    boot_bytes: int = 0,
    session_gen: int = 0,
    tx_dropped: int = 0,
    uptime_ms: int = 1234,
) -> bytes:
    payload = struct.pack(
        "<BBBBHHHHIII",
        hc.VTYPE_CTRL,
        op,
        hc.PROTO_VERSION,
        state,
        caps,
        max_line_len,
        lease_ms,
        boot_bytes,
        session_gen,
        tx_dropped,
        uptime_ms,
    )
    return (bytes((hc.VTYPE_CTRL, seq, status, len(payload))) + payload).ljust(64, b"\x00")


def _pack_cmd_ack(seq: int, status: int, cmd_len: int) -> bytes:
    payload = struct.pack("<BBH", hc.VTYPE_CMD, 0, cmd_len)
    return (bytes((hc.VTYPE_CTRL, seq, status, len(payload))) + payload).ljust(64, b"\x00")


def _pack_err_ack(seq: int, status: int, orig_vtype: int, orig_op: int = 0) -> bytes:
    payload = bytes((orig_vtype, orig_op))
    return (bytes((hc.VTYPE_CTRL, seq, status, len(payload))) + payload).ljust(64, b"\x00")


def _pack_log(seq: int, flags: int, text: bytes) -> bytes:
    return (bytes((hc.VTYPE_LOG, seq, flags, len(text))) + text).ljust(64, b"\x00")


class HidInterfacesTests(unittest.TestCase):
    def test_explicit_usage_pages_separate_main_console_and_data(self):
        rows = [
            {"path": b"/dev/hid0", "serial_number": "SN1", "interface_number": 2,
             "usage_page": hi.MAIN_USAGE_PAGE, "usage": 0x00},
            {"path": b"/dev/hid1", "serial_number": "SN1", "interface_number": 3,
             "usage_page": hi.CONSOLE_USAGE_PAGE, "usage": hi.CONSOLE_USAGE},
            {"path": b"/dev/hid2", "serial_number": "SN1", "interface_number": 4,
             "usage_page": hi.DATA_USAGE_PAGE, "usage": 0x01},
        ]
        fake_hid = SimpleNamespace(enumerate=lambda vid, pid: rows)

        mains = hi.main_hid_devices(fake_hid)
        consoles = hi.console_hid_devices(fake_hid)
        self.assertEqual([d["path"] for d in mains], [b"/dev/hid0"])
        self.assertEqual([d["path"] for d in consoles], [b"/dev/hid1"])

    def test_libusb_usage_page_zero_picks_lowest_interface_per_serial(self):
        rows = [
            {"path": b"usb:1:3", "serial_number": "SN1", "interface_number": 3,
             "usage_page": 0, "usage": 0},
            {"path": b"usb:1:2", "serial_number": "SN1", "interface_number": 2,
             "usage_page": 0, "usage": 0},
            {"path": b"usb:2:4", "serial_number": "SN2", "interface_number": 4,
             "usage_page": 0, "usage": 0},
            {"path": b"usb:2:1", "serial_number": "SN2", "interface_number": 1,
             "usage_page": 0, "usage": 0},
            {"path": b"usb:2:2", "serial_number": "SN2", "interface_number": 2,
             "usage_page": 0, "usage": 0},
        ]
        fake_hid = SimpleNamespace(enumerate=lambda vid, pid: rows)

        mains = hi.main_hid_devices(fake_hid)
        self.assertEqual({d["path"] for d in mains}, {b"usb:1:2", b"usb:2:1"})
        filtered = hi.main_hid_devices(fake_hid, receiver_serial="SN2")
        self.assertEqual([d["path"] for d in filtered], [b"usb:2:1"])
        self.assertEqual(hi.console_hid_devices(fake_hid), [])

    def test_libusb_no_serial_picks_lowest_interface_number(self):
        rows = [
            {"path": b"dev:b", "serial_number": None, "interface_number": 1,
             "usage_page": 0, "usage": 0},
            {"path": b"dev:a", "serial_number": None, "interface_number": 0,
             "usage_page": 0, "usage": 0},
        ]
        fake_hid = SimpleNamespace(enumerate=lambda vid, pid: rows)
        mains = hi.main_hid_devices(fake_hid)
        self.assertEqual([d["path"] for d in mains], [b"dev:a"])

    def test_console_hid_devices_serial_filter_and_dedup(self):
        rows = [
            {"path": b"c1", "serial_number": "", "usage_page": 0xFF01, "usage": 0x00},
            {"path": b"c1", "serial_number": "SN1", "usage_page": 0xFF01, "usage": 0x01},
            {"path": b"c2", "serial_number": "SN2", "usage_page": 0xFF01, "usage": 0x01},
            {"path": b"c3", "serial_number": "SN2", "usage_page": 0xFF01, "usage": 0x02},
        ]
        fake_hid = SimpleNamespace(enumerate=lambda vid, pid: rows)
        self.assertEqual([d["path"] for d in hi.console_hid_devices(fake_hid)], [b"c1", b"c2"])
        self.assertEqual(
            [d["path"] for d in hi.console_hid_devices(fake_hid, receiver_serial="SN1")],
            [b"c1"],
        )

    def test_main_hid_rejects_usage_page_zero_when_sibling_has_vendor_usage_page(self):
        rows = [
            {"path": b"/dev/hid_console", "serial_number": "SN1", "interface_number": 3,
             "usage_page": hi.CONSOLE_USAGE_PAGE, "usage": hi.CONSOLE_USAGE},
            {"path": b"/dev/hid_untyped", "serial_number": "SN1", "interface_number": 2,
             "usage_page": 0, "usage": 0},
            {"path": b"/dev/hid_data", "serial_number": "SN2", "interface_number": 4,
             "usage_page": hi.DATA_USAGE_PAGE, "usage": 0x01},
            {"path": b"/dev/hid_untyped2", "serial_number": "SN2", "interface_number": -1,
             "usage_page": 0, "usage": 0},
            {"path": b"usb:3:3", "serial_number": "SN3", "interface_number": 3,
             "usage_page": 0, "usage": 0},
            {"path": b"usb:3:2", "serial_number": "SN3", "interface_number": 2,
             "usage_page": 0, "usage": 0},
        ]
        fake_hid = SimpleNamespace(enumerate=lambda vid, pid: rows)

        self.assertEqual([d["path"] for d in hi.main_hid_devices(fake_hid)], [b"usb:3:2"])
        self.assertEqual(hi.main_hid_devices(fake_hid, receiver_serial="SN1"), [])
        self.assertEqual(hi.main_hid_devices(fake_hid, receiver_serial="SN2"), [])

    def test_main_hid_unserialized_vendor_and_duplicate_tainted_serial_propagation(self):
        unserialized_rows = [
            {"path": b"/dev/hid_vendor1", "serial_number": "", "interface_number": 3,
             "usage_page": hi.CONSOLE_USAGE_PAGE, "usage": hi.CONSOLE_USAGE},
            {"path": b"/dev/hid_vendor2", "serial_number": None, "interface_number": 4,
             "usage_page": hi.DATA_USAGE_PAGE, "usage": 0x01},
            {"path": b"usb:2:1", "serial_number": None, "interface_number": 1,
             "usage_page": 0, "usage": 0},
            {"path": b"usb:2:0", "serial_number": None, "interface_number": 0,
             "usage_page": 0, "usage": 0},
        ]
        fake_hid = SimpleNamespace(enumerate=lambda vid, pid: unserialized_rows)
        self.assertEqual([d["path"] for d in hi.main_hid_devices(fake_hid)], [b"usb:2:0"])

        for tainted_pair in (
            [
                {"path": b"/dev/hid_c", "serial_number": "", "interface_number": 3,
                 "usage_page": hi.CONSOLE_USAGE_PAGE, "usage": hi.CONSOLE_USAGE},
                {"path": b"/dev/hid_c", "serial_number": "SN1", "interface_number": 3,
                 "usage_page": 0, "usage": 0},
            ],
            [
                {"path": b"/dev/hid_c", "serial_number": "SN1", "interface_number": 3,
                 "usage_page": 0, "usage": 0},
                {"path": b"/dev/hid_c", "serial_number": "", "interface_number": 3,
                 "usage_page": hi.CONSOLE_USAGE_PAGE, "usage": hi.CONSOLE_USAGE},
            ],
        ):
            rows = tainted_pair + [
                {"path": b"/dev/hid_other", "serial_number": "SN1", "interface_number": 2,
                 "usage_page": 0, "usage": 0},
            ]
            fake_tainted = SimpleNamespace(enumerate=lambda vid, pid: rows)
            self.assertEqual(hi.main_hid_devices(fake_tainted), [])
            self.assertEqual(hi.main_hid_devices(fake_tainted, receiver_serial="SN1"), [])

        libusb_with_data = [
            {"path": b"usb:4:3", "serial_number": "SN4", "interface_number": 3,
             "usage_page": 0, "usage": 0},
            {"path": b"usb:4:2", "serial_number": "SN4", "interface_number": 2,
             "usage_page": 0, "usage": 0},
        ]
        fake_libusb = SimpleNamespace(enumerate=lambda vid, pid: libusb_with_data)
        self.assertEqual(
            [
                d["path"]
                for d in hi.main_hid_devices(
                    fake_libusb, receiver_serial="SN4", data_hid_path=b"usb:4:3"
                )
            ],
            [b"usb:4:2"],
        )

    def test_console_hid_devices_taints_non_console_usage_and_preserves_usage_one(self):
        for bad_pair in (
            [
                {"path": b"c_bad", "serial_number": "SN2", "usage_page": 0xFF01, "usage": 0x00},
                {"path": b"c_bad", "serial_number": "SN2", "usage_page": 0xFF01, "usage": 0x02},
            ],
            [
                {"path": b"c_bad", "serial_number": "", "usage_page": 0xFF01, "usage": 0x02},
                {"path": b"c_bad", "serial_number": "SN2", "usage_page": 0xFF01, "usage": 0x00},
            ],
        ):
            fake_bad = SimpleNamespace(enumerate=lambda vid, pid: bad_pair)
            self.assertEqual(hi.console_hid_devices(fake_bad), [])
            self.assertEqual(hi.console_hid_devices(fake_bad, receiver_serial="SN2"), [])

        for good_pair in (
            [
                {"path": b"c_up", "serial_number": "", "usage_page": 0xFF01, "usage": 0x01},
                {"path": b"c_up", "serial_number": "SN1", "usage_page": 0xFF01, "usage": 0x00},
            ],
            [
                {"path": b"c_up", "serial_number": "SN1", "usage_page": 0xFF01, "usage": 0x00},
                {"path": b"c_up", "serial_number": "", "usage_page": 0xFF01, "usage": 0x01},
            ],
            [
                {"path": b"c_up", "serial_number": "SN1", "usage_page": 0xFF01, "usage": 0x01},
                {"path": b"c_up", "serial_number": "SN1", "usage_page": 0xFF01, "usage": 0x00},
            ],
        ):
            fake_good = SimpleNamespace(enumerate=lambda vid, pid: good_pair)
            found = hi.console_hid_devices(fake_good)
            self.assertEqual(len(found), 1)
            self.assertEqual(found[0]["path"], b"c_up")
            self.assertEqual(found[0]["usage"], hi.CONSOLE_USAGE)
            self.assertEqual(found[0]["serial_number"], "SN1")
            filtered = hi.console_hid_devices(fake_good, receiver_serial="SN1")
            self.assertEqual(len(filtered), 1)
            self.assertEqual(filtered[0]["usage"], hi.CONSOLE_USAGE)


class MockConsoleDevice:
    """In-memory fake receiver implementing the hid_console wire protocol."""

    def __init__(self, *, boot_data: bytes = b""):
        self.boot_data = boot_data
        self.in_queue: deque[bytes] = deque()
        self.writes: list[bytes] = []
        self.next_session_gen = 0
        self.session_gen = 0
        self.state = hc.STATE_IDLE
        self.cmd_buf = bytearray()
        self.commands_received: list[str] = []
        self.log_seq = 0
        self.renew_count = 0
        self.expire_next_renew = False
        self.next_ctrl_err_status: int | None = None
        self.write_return_override: int | None = None
        self.sub_history: list[tuple[int, int]] = []
        self.closed = False

    def push_log(self, text: bytes, *, flags: int = 0) -> None:
        for off in range(0, len(text), hc.MAX_PAYLOAD):
            chunk = text[off:off + hc.MAX_PAYLOAD]
            self.in_queue.append(_pack_log(self.log_seq, flags if off == 0 else (flags & hc.LOG_FLAG_BOOT_REPLAY), chunk))
            self.log_seq = (self.log_seq + 1) & 0xFF

    def write(self, data: bytes) -> int:
        assert len(data) == 65 and data[0] == 0x00
        if self.write_return_override is not None:
            return self.write_return_override
        report = data[1:]
        self.writes.append(report)
        vtype, seq, flags, plen = report[0], report[1], report[2], report[3]
        payload = report[4:4 + plen]

        if vtype == hc.VTYPE_CTRL:
            if self.next_ctrl_err_status is not None:
                st = self.next_ctrl_err_status
                self.next_ctrl_err_status = None
                self.in_queue.append(_pack_err_ack(seq, st, hc.VTYPE_CTRL, 0))
                return len(data)
            op = payload[0]
            if op == hc.OP_QUERY:
                self.in_queue.append(_pack_ctrl_ack(
                    seq, hc.ST_OK, op,
                    state=self.state, boot_bytes=len(self.boot_data),
                    session_gen=self.session_gen, uptime_ms=4321,
                ))
            elif op == hc.OP_SUBSCRIBE:
                sub_flags = payload[1] if plen >= 2 else 0
                log_level = payload[2] if plen >= 3 else hc.LOG_LEVEL_ALL
                self.sub_history.append((sub_flags, log_level))
                self.next_session_gen += 1
                self.session_gen = self.next_session_gen
                self.state = hc.STATE_SUBSCRIBED
                self.log_seq = 0
                self.in_queue.append(_pack_ctrl_ack(
                    seq, hc.ST_OK, op,
                    state=self.state, boot_bytes=len(self.boot_data),
                    session_gen=self.session_gen, uptime_ms=4321,
                ))
                if (sub_flags & hc.SUB_FLAG_REPLAY_BOOT) and self.boot_data:
                    self.push_log(self.boot_data, flags=hc.LOG_FLAG_BOOT_REPLAY)
                if sub_flags & hc.SUB_FLAG_PRINT_BANNER:
                    self.push_log(b"*** SlimeVR Banner ***\n")
            elif op == hc.OP_RENEW:
                (gen,) = struct.unpack("<I", payload[1:5])
                self.renew_count += 1
                if self.expire_next_renew or gen != self.session_gen or self.state != hc.STATE_SUBSCRIBED:
                    self.expire_next_renew = False
                    self.state = hc.STATE_IDLE
                    self.session_gen = 0
                    self.in_queue.append(_pack_ctrl_ack(seq, hc.ST_ENOENT, op, state=self.state))
                else:
                    self.in_queue.append(_pack_ctrl_ack(
                        seq, hc.ST_OK, op, state=self.state, session_gen=self.session_gen,
                    ))
            elif op == hc.OP_UNSUBSCRIBE:
                self.state = hc.STATE_IDLE
                self.session_gen = 0
                self.in_queue.append(_pack_ctrl_ack(seq, hc.ST_OK, op, state=self.state))
        elif vtype == hc.VTYPE_CMD:
            if flags & hc.CMD_FLAG_RESET:
                self.cmd_buf.clear()
            self.cmd_buf.extend(payload)
            if flags & hc.CMD_FLAG_EOM:
                line = self.cmd_buf.decode("ascii")
                self.commands_received.append(line)
                self.cmd_buf.clear()
                self.push_log(f"ran:{line}\n".encode("ascii"))
                self.in_queue.append(_pack_cmd_ack(seq, hc.ST_OK, len(line)))
        return len(data)

    def read(self, size: int, timeout_ms: int = 0) -> bytes:
        assert size == 64
        if not self.in_queue:
            return b""
        return self.in_queue.popleft()

    def close(self) -> None:
        self.closed = True


class HidConsoleCliTests(unittest.TestCase):
    def test_cmd_chunking_and_validation(self):
        long_cmd = "send all " + ("x" * 100)
        chunks = hc.encode_cmd_chunks(long_cmd, seq_start=254)
        self.assertEqual(len(chunks), 2)
        self.assertEqual(chunks[0][0], 254)
        self.assertEqual(chunks[0][1][2], hc.CMD_FLAG_RESET)
        self.assertEqual(chunks[0][1][3], 60)
        self.assertEqual(chunks[1][0], 255)
        self.assertEqual(chunks[1][1][2], hc.CMD_FLAG_EOM)
        self.assertEqual(chunks[1][1][3], len(long_cmd) - 60)

        with self.assertRaises(ValueError):
            hc.encode_cmd_chunks("bad\nline", 0)
        with self.assertRaises(ValueError):
            hc.encode_cmd_chunks("non-ascii-\u00e9", 0)

    def test_boot_replay_chunked_cmd_and_drop_markers(self):
        now = [100.0]
        output: list[str] = []
        printer = hc.LogStreamPrinter(write_fn=output.append)
        dev = MockConsoleDevice(boot_data=b"BOOT1\n" + (b"B" * 70) + b"\n")
        client = hc.HidConsoleClient(dev, monotonic=lambda: now[0], on_log=printer.handle)

        q = client.query()
        self.assertEqual(q.status, hc.ST_OK)
        self.assertEqual(q.state, hc.STATE_IDLE)
        self.assertEqual(q.boot_buffered_bytes, len(dev.boot_data))

        sub = client.subscribe(replay_boot=True, print_banner=True, log_level=hc.parse_log_level("inf"))
        self.assertEqual(sub.status, hc.ST_OK)
        self.assertEqual(sub.session_gen, 1)

        while client.poll_once(timeout_ms=10) is not None:
            pass
        joined = "".join(output)
        self.assertIn("BOOT1\n" + ("B" * 70) + "\n", joined)
        self.assertIn("*** SlimeVR Banner ***\n", joined)

        long_cmd = "add " + ("a" * 70)
        ack = client.send_command(long_cmd)
        self.assertEqual(ack.status, hc.ST_OK)
        self.assertEqual(ack.cmd_len, len(long_cmd))
        self.assertEqual(dev.commands_received, [long_cmd])
        self.assertIn(f"ran:{long_cmd}\n", "".join(output))

        output.clear()
        dev.log_seq = (dev.log_seq + 3) & 0xFF
        dev.push_log(b"after-drop\n", flags=hc.LOG_FLAG_DROPPED_BEFORE)
        client.poll_once(timeout_ms=10)
        marked = "".join(output)
        self.assertIn("3 USB log frame(s) lost", marked)
        self.assertIn("firmware log buffer overflowed", marked)
        self.assertIn("after-drop\n", marked)

    def test_automatic_5s_lease_renew_and_close_unsubscribe(self):
        now = [10.0]
        dev = MockConsoleDevice()
        client = hc.HidConsoleClient(dev, monotonic=lambda: now[0])
        client.subscribe()
        self.assertEqual(dev.renew_count, 0)

        now[0] = 14.9
        self.assertIsNone(client.maybe_renew())
        self.assertEqual(dev.renew_count, 0)

        now[0] = 15.0
        renew_ack = client.maybe_renew()
        self.assertIsNotNone(renew_ack)
        self.assertEqual(renew_ack.status, hc.ST_OK)
        self.assertEqual(dev.renew_count, 1)

        dev.expire_next_renew = True
        now[0] = 20.0
        expired = client.maybe_renew()
        self.assertEqual(expired.status, hc.ST_ENOENT)
        self.assertFalse(client.subscribed)

        dev.expire_next_renew = False
        client.subscribe()
        self.assertTrue(client.subscribed)
        client.close()
        self.assertFalse(client.subscribed)
        self.assertEqual(dev.state, hc.STATE_IDLE)

    def test_two_byte_error_ack_accepted_for_subscribe_renew_unsubscribe(self):
        now = [1.0]
        dev = MockConsoleDevice()
        client = hc.HidConsoleClient(dev, monotonic=lambda: now[0])

        dev.next_ctrl_err_status = hc.ST_EBUSY
        ack = client.subscribe(timeout_s=0.2)
        self.assertEqual(ack.status, hc.ST_EBUSY)
        self.assertEqual(ack.raw_len, 2)
        self.assertEqual(ack.orig_op, 0)
        self.assertFalse(client.subscribed)

        ok = client.subscribe(timeout_s=0.2)
        self.assertEqual(ok.status, hc.ST_OK)
        self.assertTrue(client.subscribed)

        dev.next_ctrl_err_status = hc.ST_EBUSY
        rack = client.renew(timeout_s=0.2)
        self.assertEqual(rack.status, hc.ST_EBUSY)
        self.assertEqual(rack.raw_len, 2)
        self.assertTrue(client.subscribed)

        dev.next_ctrl_err_status = hc.ST_EBUSY
        uack = client.unsubscribe(timeout_s=0.2)
        self.assertEqual(uack.status, hc.ST_EBUSY)
        self.assertEqual(uack.raw_len, 2)
        self.assertTrue(client.subscribed)

    def test_split_multibyte_utf8_across_60b_chunks_and_reset_on_gap(self):
        output: list[str] = []
        printer = hc.LogStreamPrinter(write_fn=output.append)

        text = ("A" * 59) + "中" + ("B" * 56) + "🚀" + "ok\n"
        raw = text.encode("utf-8")
        seq = 0
        for off in range(0, len(raw), hc.MAX_PAYLOAD):
            chunk = raw[off:off + hc.MAX_PAYLOAD]
            printer.handle(hc.LogData(seq=seq, flags=0, data=chunk))
            seq = (seq + 1) & 0xFF
        self.assertEqual("".join(output), text)
        self.assertNotIn("\ufffd", "".join(output))

        output.clear()
        printer.handle(hc.LogData(seq=seq, flags=0, data=b"head\xe4\xb8"))
        printer.handle(hc.LogData(seq=(seq + 3) & 0xFF, flags=0, data="中after-gap\n".encode("utf-8")))
        joined = "".join(output)
        self.assertIn("2 USB log frame(s) lost", joined)
        self.assertIn("中after-gap\n", joined)
        self.assertNotIn("\ufffd", joined)

        output.clear()
        next_seq = (seq + 4) & 0xFF
        printer.handle(hc.LogData(seq=next_seq, flags=0, data=b"pre\xf0\x9f"))
        printer.handle(hc.LogData(
            seq=(next_seq + 1) & 0xFF,
            flags=hc.LOG_FLAG_DROPPED_BEFORE,
            data="🚀after-overflow\n".encode("utf-8"),
        ))
        joined = "".join(output)
        self.assertIn("firmware log buffer overflowed", joined)
        self.assertIn("🚀after-overflow\n", joined)
        self.assertNotIn("\ufffd", joined)

    def test_enoent_auto_resubscribe_preserves_level_and_streams_cleanly(self):
        now = [10.0]
        output: list[str] = []
        resubs: list[hc.CtrlAck] = []
        printer = hc.LogStreamPrinter(write_fn=output.append)
        dev = MockConsoleDevice(boot_data=b"OLD_BOOT\n")
        client = hc.HidConsoleClient(
            dev,
            monotonic=lambda: now[0],
            on_log=printer.handle,
            auto_resubscribe=True,
            on_resubscribe=lambda ack: (printer.reset(), resubs.append(ack)),
        )

        sub = client.subscribe(replay_boot=True, print_banner=True, log_level=hc.LOG_LEVEL_INF)
        self.assertEqual(sub.session_gen, 1)
        while client.poll_once(timeout_ms=10) is not None:
            pass
        output.clear()

        dev.push_log(b"before-expiry\n")
        client.poll_once(timeout_ms=10)
        self.assertEqual("".join(output), "before-expiry\n")
        output.clear()

        dev.expire_next_renew = True
        now[0] = 16.0
        dev.push_log(b"after-resub\n")
        client.poll_once(timeout_ms=10)

        self.assertTrue(client.subscribed)
        self.assertEqual(client.session_gen, 2)
        self.assertEqual(len(resubs), 1)
        self.assertEqual(resubs[0].status, hc.ST_OK)
        self.assertEqual(dev.sub_history[-1], (0, hc.LOG_LEVEL_INF))

        dev.push_log(b"gen2-line\n")
        while client.poll_once(timeout_ms=10) is not None:
            pass
        streamed = "".join(output)
        self.assertIn("gen2-line\n", streamed)
        self.assertNotIn("OLD_BOOT", streamed)
        self.assertNotIn("USB log frame(s) lost", streamed)

        now_cli = [100.0]
        dev_cli = MockConsoleDevice()
        polls = [0]
        orig_poll = hc.HidConsoleClient.poll_once

        def bounded_poll(self_client, timeout_ms: int = 50):
            polls[0] += 1
            if polls[0] == 1:
                dev_cli.expire_next_renew = True
                now_cli[0] += hc.RENEW_INTERVAL_S + 0.5
            elif polls[0] >= 2:
                raise KeyboardInterrupt
            return orig_poll(self_client, timeout_ms=timeout_ms)

        stderr_buf = io.StringIO()
        with (
            patch.object(hc.HidConsoleClient, "_open_device", return_value=dev_cli),
            patch.object(hc.time, "monotonic", side_effect=lambda: now_cli[0]),
            patch.object(hc.HidConsoleClient, "poll_once", bounded_poll),
            redirect_stderr(stderr_buf),
        ):
            rc = hc.main(["--tail", "--level", "wrn"])
        self.assertEqual(rc, 0)
        self.assertIn("re-subscribed", stderr_buf.getvalue())
        self.assertEqual(dev_cli.sub_history[-1], (0, hc.LOG_LEVEL_WRN))

    def test_concurrent_poll_and_send_command_serialize_log_and_resubscribe(self):
        dev = MockConsoleDevice()
        cmd_write_seen = threading.Event()
        orig_write = dev.write

        def track_cmd_write(data: bytes) -> int:
            if len(data) >= 2 and data[1] == hc.VTYPE_CMD:
                cmd_write_seen.set()
            return orig_write(data)

        dev.write = track_cmd_write
        events: list[str] = []
        in_callback = False
        overlap_detected = False
        poll_in_log = threading.Event()
        release_poll = threading.Event()

        def on_log(frame: hc.LogData) -> None:
            nonlocal in_callback, overlap_detected
            if in_callback:
                overlap_detected = True
            in_callback = True
            try:
                label = frame.data.decode("utf-8")
                events.append(f"start:{label}")
                if label == "from-poll\n":
                    poll_in_log.set()
                    release_poll.wait(timeout=2.0)
                events.append(f"end:{label}")
            finally:
                in_callback = False

        client = hc.HidConsoleClient(dev, on_log=on_log)
        dev.push_log(b"from-poll\n")
        cmd_acks: list[hc.CtrlAck] = []
        t_poll = threading.Thread(target=client.poll_once, kwargs={"timeout_ms": 50})
        t_cmd = threading.Thread(target=lambda: cmd_acks.append(client.send_command("info")))
        t_poll.start()
        self.assertTrue(poll_in_log.wait(timeout=1.0))
        t_cmd.start()
        self.assertFalse(cmd_write_seen.wait(timeout=0.05))
        release_poll.set()
        t_poll.join(timeout=2.0)
        t_cmd.join(timeout=2.0)
        self.assertFalse(t_poll.is_alive())
        self.assertFalse(t_cmd.is_alive())
        self.assertFalse(overlap_detected)
        self.assertEqual(len(cmd_acks), 1)
        self.assertEqual(cmd_acks[0].status, hc.ST_OK)
        self.assertEqual(
            events,
            [
                "start:from-poll\n",
                "end:from-poll\n",
                "start:ran:info\n",
                "end:ran:info\n",
            ],
        )

        now = [10.0]
        output: list[str] = []
        events2: list[str] = []
        printer = hc.LogStreamPrinter(write_fn=output.append)
        dev2 = MockConsoleDevice()
        cmd2_write_seen = threading.Event()
        orig_write2 = dev2.write

        def track_cmd2_write(data: bytes) -> int:
            if len(data) >= 2 and data[1] == hc.VTYPE_CMD:
                cmd2_write_seen.set()
            return orig_write2(data)

        dev2.write = track_cmd2_write
        in_resub = threading.Event()
        release_resub = threading.Event()

        def on_log2(frame: hc.LogData) -> None:
            events2.append(f"log:{frame.seq}:{frame.data.decode('utf-8')}")
            printer.handle(frame)

        def on_resub2(_ack: hc.CtrlAck) -> None:
            events2.append("resub-start")
            in_resub.set()
            release_resub.wait(timeout=2.0)
            printer.reset()
            events2.append("resub-end")

        client2 = hc.HidConsoleClient(
            dev2,
            monotonic=lambda: now[0],
            on_log=on_log2,
            auto_resubscribe=True,
            on_resubscribe=on_resub2,
        )
        client2.subscribe()
        dev2.push_log(b"gen1\n")
        client2.poll_once(timeout_ms=10)
        output.clear()
        events2.clear()

        dev2.expire_next_renew = True
        now[0] = 16.0
        cmd2_acks: list[hc.CtrlAck] = []
        t_poll2 = threading.Thread(target=client2.poll_once, kwargs={"timeout_ms": 10})
        t_cmd2 = threading.Thread(target=lambda: cmd2_acks.append(client2.send_command("uptime")))
        t_poll2.start()
        self.assertTrue(in_resub.wait(timeout=1.0))
        t_cmd2.start()
        self.assertFalse(cmd2_write_seen.wait(timeout=0.05))
        release_resub.set()
        t_poll2.join(timeout=2.0)
        t_cmd2.join(timeout=2.0)
        self.assertFalse(t_poll2.is_alive())
        self.assertFalse(t_cmd2.is_alive())
        self.assertEqual(len(cmd2_acks), 1)
        self.assertEqual(cmd2_acks[0].status, hc.ST_OK)
        self.assertEqual(events2, ["resub-start", "resub-end", "log:0:ran:uptime\n"])
        self.assertEqual("".join(output), "ran:uptime\n")

    def test_write_report_negative_return_raises_oserror(self):
        dev = MockConsoleDevice()
        dev.write_return_override = -1
        client = hc.HidConsoleClient(dev)
        with self.assertRaises(OSError):
            client.query(timeout_s=0.1)

    def test_close_serializes_dev_close_with_poll_once(self):
        dev = MockConsoleDevice()
        in_read = threading.Event()
        release_read = threading.Event()
        close_done = threading.Event()
        close_overlap = False
        read_after_close = False
        closed = False
        orig_read = dev.read

        def tracked_read(size: int, timeout_ms: int = 0) -> bytes:
            nonlocal read_after_close
            if closed:
                read_after_close = True
            in_read.set()
            release_read.wait(timeout=2.0)
            return orig_read(size, timeout_ms)

        def tracked_close() -> None:
            nonlocal close_overlap, closed
            if not release_read.is_set():
                close_overlap = True
            closed = True
            close_done.set()

        dev.read = tracked_read
        dev.close = tracked_close
        client = hc.HidConsoleClient(dev)
        client._owns_dev = True

        t_poll = threading.Thread(target=client.poll_once, kwargs={"timeout_ms": 20})
        t_close = threading.Thread(target=client.close)
        t_poll.start()
        self.assertTrue(in_read.wait(timeout=1.0))
        t_close.start()
        self.assertFalse(close_done.wait(timeout=0.05))
        release_read.set()
        t_poll.join(timeout=2.0)
        t_close.join(timeout=2.0)
        self.assertTrue(closed)
        self.assertFalse(close_overlap)
        self.assertIsNone(client.poll_once(timeout_ms=10))
        self.assertFalse(read_after_close)

    def test_resubscribe_timeout_and_oserror_retry_later(self):
        now = [10.0]
        dev = MockConsoleDevice()
        client = hc.HidConsoleClient(
            dev,
            monotonic=lambda: now[0],
            auto_resubscribe=True,
        )
        sub = client.subscribe(log_level=hc.LOG_LEVEL_WRN)
        self.assertEqual(sub.status, hc.ST_OK)

        dev.expire_next_renew = True
        now[0] = 16.0
        orig_subscribe = client.subscribe
        failures = iter([TimeoutError("transient timeout"), OSError("transient write")])

        def flaky_subscribe(*args, **kwargs):
            try:
                exc = next(failures)
            except StopIteration:
                return orig_subscribe(*args, **kwargs)
            raise exc

        with patch.object(client, "subscribe", side_effect=flaky_subscribe):
            with self.assertRaises(TimeoutError):
                client.maybe_renew()
            self.assertFalse(client.subscribed)
            self.assertTrue(client._resubscribe_needed)

            now[0] = 22.0
            with self.assertRaises(OSError):
                client.maybe_renew()
            self.assertFalse(client.subscribed)
            self.assertTrue(client._resubscribe_needed)

            now[0] = 28.0
            recovered = client.maybe_renew()
            self.assertIsNotNone(recovered)
            self.assertEqual(recovered.status, hc.ST_OK)
            self.assertTrue(client.subscribed)
            self.assertFalse(client._resubscribe_needed)
            self.assertEqual(dev.sub_history[-1], (0, hc.LOG_LEVEL_WRN))

    def test_console_hid_devices_unique_zero_usage_per_serial(self):
        class FakeHid:
            def __init__(self, rows):
                self._rows = rows

            def enumerate(self, vid, pid):
                return list(self._rows)

        exact_and_zero = FakeHid(
            [
                {"path": b"/hid/e1-c1", "usage_page": 0xFF01, "usage": 0x00, "serial_number": "E1"},
                {"path": b"/hid/e1-c2", "usage_page": 0xFF01, "usage": 0x01, "serial_number": "E1"},
            ]
        )
        self.assertEqual(
            [d["path"] for d in hi.console_hid_devices(exact_and_zero)],
            [b"/hid/e1-c2"],
        )

        ambiguous_zero = FakeHid(
            [
                {"path": b"/hid/a1-c1", "usage_page": 0xFF01, "usage": 0x00, "serial_number": "A1"},
                {"path": b"/hid/a1-c2", "usage_page": 0xFF01, "usage": 0x00, "serial_number": "A1"},
            ]
        )
        self.assertEqual(hi.console_hid_devices(ambiguous_zero), [])

        zero_plus_non_console = FakeHid(
            [
                {"path": b"/hid/b1-c1", "usage_page": 0xFF01, "usage": 0x00, "serial_number": "B1"},
                {"path": b"/hid/b1-c2", "usage_page": 0xFF01, "usage": 0x02, "serial_number": "B1"},
            ]
        )
        self.assertEqual(hi.console_hid_devices(zero_plus_non_console), [])

        unserialized_zeros = FakeHid(
            [
                {"path": b"/hid/u0", "usage_page": 0xFF01, "usage": 0x00, "serial_number": None},
                {"path": b"/hid/u1", "usage_page": 0xFF01, "usage": 0x00, "serial_number": ""},
            ]
        )
        self.assertEqual(
            [d["path"] for d in hi.console_hid_devices(unserialized_zeros)],
            [b"/hid/u0", b"/hid/u1"],
        )


if __name__ == "__main__":
    unittest.main()
