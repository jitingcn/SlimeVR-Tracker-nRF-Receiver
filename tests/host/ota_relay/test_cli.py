#!/usr/bin/env python3
import contextlib
import io
from pathlib import Path
import struct
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
with patch.dict(sys.modules, {'hid': types.ModuleType('hid')}):
    import data_collect_common as capture
    import hid_cmd
    import esb_ota as ota


class Clock:
    now = 0.0

    def sleep(self, seconds):
        self.now += seconds

    def monotonic(self):
        return self.now


class HIDDevice:
    def __init__(self, clock, on_write):
        self.clock = clock
        self.on_write = on_write
        self.reads = []
        self.writes = []
        self.disconnect_at = None

    def open_path(self, path):
        assert path == b'main'

    def set_nonblocking(self, value):
        assert value is True

    def get_product_string(self):
        return 'Test receiver'

    def close(self):
        pass

    def receive(self, seconds, report):
        self.reads.append((self.clock.now + seconds, report.ljust(64, b'\x00')))
        self.reads.sort()

    def status(self, tracker, status, *, detail=0, seq=0, delay=0):
        report = bytearray(16)
        report[:3] = bytes([0xf4, tracker, status])
        report[3:5] = seq.to_bytes(2, 'big')
        report[11] = detail
        self.receive(delay, report)

    def fw_info(self, tracker, *, delay, count=6):
        info = bytearray(66)
        info[2:5] = b'\x02\x03\x04'
        info[13:15] = b'\x01\x01'
        info[15:20] = b'board'
        for idx in range(count):
            offset = 2 + 13 * idx
            self.receive(delay + idx * 0.002,
                         bytes([0xf1, tracker, idx]) + info[offset:offset + 13])

    def read(self, size, timeout_ms):
        until = self.clock.now + timeout_ms / 1000
        if self.reads and self.reads[0][0] <= until:
            at, report = self.reads.pop(0)
            self.clock.now = max(at, self.clock.now)
            return report[:size]
        if self.disconnect_at is not None and self.disconnect_at <= until:
            raise OSError("USB disconnected")
        self.clock.now = until
        return []

    def write(self, data):
        assert len(data) == 65 and data[0] == 0
        self.writes.append(tuple(data[1:3]))
        result = self.on_write(self, *self.writes[-1])
        return len(data) if result is None else result


class OTAHostTests(unittest.TestCase):
    image = ota.FirmwareImage(b'firmware', 0x1000, 'board', 0x12345678)

    def setUp(self):
        self.clock = Clock()
        self.output = io.StringIO()
        for context in (contextlib.redirect_stdout(self.output), patch.object(ota, 'time', self.clock)):
            context.__enter__()
            self.addCleanup(context.__exit__, None, None, None)

    def connect(self, on_write):
        client = ota.OTAClient.__new__(ota.OTAClient)
        client.dev = HIDDevice(self.clock, on_write)
        return client

    def test_rejection_is_terminal_without_abort_or_retry(self):
        for detail in (0, 1):
            with self.subTest(detail=detail):
                client = self.connect(lambda dev, _, tid: dev.status(tid, 0x10, detail=detail))
                self.assertFalse(ota.do_update(client, [4], self.image, 'board'))
                self.assertEqual(client.dev.writes, [(0xf2, 4)])
        self.assertIn('a recent healthy direct link is required', self.output.getvalue())
        self.assertLess(self.clock.now, 1)

    def test_busy_retries_and_cleans_up_only_confirmed_target(self):
        def react(dev, cmd, tid):
            if cmd == 0xf2 and tid == 0:
                if dev.writes.count((cmd, tid)) == 1:
                    dev.status(tid, 0x00, detail=2)
                else:
                    dev.status(tid, 0x01)
            elif cmd == 0xf2:
                dev.status(tid, 0x10, detail=1)
            elif cmd == 0xf3:
                dev.status(tid, 0x02, seq=1)

        client = self.connect(react)
        self.assertFalse(ota.do_update(client, [0, 1], self.image, 'board'))
        self.assertEqual(client.dev.writes.count((0xf2, 0)), 2)
        self.assertEqual(client.dev.writes.count((0xf2, 1)), 1)
        self.assertIn('BEGIN busy (retrying)', self.output.getvalue())
        self.assertIn((0xf3, 0), client.dev.writes)
        self.assertEqual([w for w in client.dev.writes if w[0] == 0xf7], [(0xf7, 0)])

    def test_late_begin_stops_shared_data_without_aborting_unknown_target(self):
        for targets in ([0, 1], [1]):
            with self.subTest(targets=targets):
                def react(dev, cmd, tid):
                    if cmd == 0xf2 and tid == 0:
                        dev.status(tid, 0x01)
                    elif cmd == 0xf2 and dev.writes.count((cmd, tid)) == 1:
                        dev.status(tid, 0x01, delay=16)

                client = self.connect(react)
                with self.assertRaisesRegex(TimeoutError, r'tracker\(s\) 1'):
                    ota.do_update(client, targets, self.image, 'board')
                self.assertFalse(any(w[0] == 0xf3 for w in client.dev.writes))
                self.assertTrue(client.dev.reads)  # READY can still arrive after the deadline.
                self.assertEqual([w for w in client.dev.writes if w[0] == 0xf7],
                                 [(0xf7, 0)] if 0 in targets else [])

    def test_tracker_error_after_ready_does_not_abort_or_stream(self):
        def react(dev, cmd, tid):
            self.assertEqual(cmd, 0xf2)
            dev.status(tid, 0x01)
            dev.status(tid, 0x11, delay=0.01)

        client = self.connect(react)
        self.assertFalse(ota.do_update(client, [4], self.image, 'board'))
        self.assertEqual(client.dev.writes, [(0xf2, 4)])

    def test_cleanup_abort_failure_still_aborts_remaining_and_preserves_error(self):
        def react(dev, cmd, tid):
            if cmd == 0xf2 and tid in (0, 1):
                dev.status(tid, 0x01)
            elif cmd == 0xf7 and tid == 0:
                raise OSError("HID write failed")

        client = self.connect(react)
        with self.assertRaisesRegex(TimeoutError, r'tracker\(s\) 2'):
            ota.do_update(client, [0, 1, 2], self.image, 'board')
        self.assertEqual([w for w in client.dev.writes if w[0] == 0xf7],
                         [(0xf7, 0), (0xf7, 1)])
        self.assertIn('Failed to send ABORT to tracker 0', self.output.getvalue())

    def test_query_fits_two_slow_stages_and_echo(self):
        def react(dev, cmd, tid):
            self.assertEqual((cmd, tid), (0xf0, 7))
            if len(dev.writes) == 1:
                dev.fw_info(tid, delay=8 + 6.5 + 8 + 2.5)

        client = self.connect(react)
        self.assertEqual(ota.do_query_info(client, 7, quiet=True)['board_target'], 'board')
        self.assertGreaterEqual(self.clock.now, 25)
        self.assertLess(self.clock.now, 26)
        self.assertGreater(len(client.dev.writes), 4)

    def test_query_returns_first_legacy_result_without_long_wait(self):
        for chunk_count in (5, 6):
            with self.subTest(chunk_count=chunk_count):
                start = self.clock.now
                client = self.connect(lambda dev, _, tid: dev.fw_info(tid, delay=0.02, count=chunk_count))
                self.assertEqual(ota.do_query_info(client, 4, quiet=True)['version'], '2.3.4')
                self.assertEqual(len(client.dev.writes), 1)
                self.assertLess(self.clock.now - start, 1)

    def test_query_offline_has_a_single_deadline(self):
        client = self.connect(lambda *_: None)
        self.assertIsNone(ota.do_query_info(client, 4, quiet=True))
        self.assertGreaterEqual(self.clock.now, 26)
        self.assertLess(self.clock.now, 26.3)

    def test_receiver_begin_flash_error_stops_without_timeout(self):
        client = self.connect(lambda dev, _, tid: dev.status(tid, ota.OTA_STATUS_FLASH_ERROR))
        self.assertFalse(ota.do_receiver_update(client, self.image, 'board'))
        self.assertIn('Receiver rejected OTA (FLASH_ERROR)', self.output.getvalue())
        self.assertEqual(client.dev.writes, [(ota.HID_OTA_BEGIN, ota.RECEIVER_OTA_ID)])
        self.assertLess(self.clock.now, 1)

    def test_receiver_activation_reports_and_exit_status(self):
        cases = (
            ('complete before disconnect', (0x05, 0x06), True, None, 0, 'reported OTA complete'),
            ('flash error after acceptance', (0x05, 0x12), True, None, 1, 'activation failed (FLASH_ERROR)'),
            ('timeout error', (0x15,), False, None, 1, 'activation failed (TIMEOUT)'),
            ('legacy acceptance', (0x05,), True, None, 0, 'accepted activation. Completion and boot are not confirmed'),
            ('accepted without another status', (0x05,), False, None, 0, 'accepted activation. Completion and boot are not confirmed'),
            ('disconnect without acceptance', (), True, None, 1, 'activation was not confirmed'),
            ('timeout without acceptance', (), False, None, 1, 'activation was not confirmed'),
            ('short write', (), False, 64, 1, 'Incomplete HID report write'),
        )
        with tempfile.TemporaryDirectory() as directory:
            firmware = Path(directory) / 'update.bin'
            firmware.write_bytes(struct.pack('<I', 0x96F3B83D) + bytes(28))
            for name, statuses, disconnect, write_result, expected, message in cases:
                with self.subTest(name=name):
                    def react(dev, cmd, target):
                        self.assertEqual(target, 0xfe)
                        if cmd in (0xf2, 0xf5):
                            dev.status(target, 0x01 if cmd == 0xf2 else 0x03)
                        elif cmd == 0xf6:
                            dev.status(4, 0x06)
                            for index, status in enumerate(statuses):
                                dev.status(target, status, delay=0.01 * index)
                            if disconnect:
                                dev.disconnect_at = self.clock.now + 0.03
                            return write_result

                    device = HIDDevice(self.clock, react)
                    rows = [{'path': b'raw', 'usage_page': 0xff00},
                            {'path': b'main', 'usage_page': 1}]
                    argv = ['esb_ota.py', str(firmware), '--receiver-update', '--board', 'board']
                    self.output.seek(0)
                    self.output.truncate()
                    with (patch.object(sys, 'argv', argv),
                          patch.object(ota.hid, 'device', return_value=device, create=True),
                          patch.object(ota.hid, 'enumerate', return_value=rows, create=True),
                          patch('builtins.input', return_value='y')):
                        try:
                            ota.main()
                        except SystemExit as exc:
                            result = exc.code
                        else:
                            result = 0
                    self.assertEqual(result, expected)
                    self.assertIn(message, self.output.getvalue())
                    self.assertEqual(device.writes, [(cmd, 0xfe) for cmd in (0xf2, 0xf3, 0xf5, 0xf6)])

    def test_main_hid_selection_keeps_capture_receiver_identity(self):
        rows = [
            {'path': b'raw', 'serial_number': 'a', 'usage_page': 0xff00},
            {'path': b'raw', 'serial_number': 'a'},
            {'path': b'main', 'usage_page': 1},
            {'path': b'main', 'serial_number': 'a'},
            {'path': b'other-main', 'serial_number': 'b', 'usage_page': 1},
            {'path': b'other-raw-unknown', 'serial_number': 'b'},
            {'path': b'legacy', 'serial_number': 'c', 'usage_page': 0},
            {'path': b'unknown-1', 'serial_number': 'd'},
            {'path': b'unknown-2', 'serial_number': 'd'},
            {'path': b'anonymous'},
        ]
        with (patch.dict(sys.modules, {'hid': ota.hid}),
              patch.object(ota.hid, 'enumerate', return_value=rows, create=True) as enumerate_hid,
              patch.object(capture, 'HidControlSender') as sender):
            for enumerate_receivers in (ota.enumerate_receivers, hid_cmd.enumerate_receivers):
                self.assertEqual(
                    [(row['path'], row['serial_number']) for row in enumerate_receivers()],
                    [(b'main', 'a'), (b'other-main', 'b'), (b'legacy', 'c')],
                )
                enumerate_hid.assert_called_with(0x1209, 0x7690)
            self.assertIs(capture.auto_hid_control_sender('a', b'raw'), sender.return_value)
            sender.assert_called_once_with(b'main')
            self.assertIsNone(capture.auto_hid_control_sender('missing', warn=lambda _: None))
            self.assertIsNone(capture.auto_hid_control_sender('c', b'legacy', warn=lambda _: None))


if __name__ == '__main__':
    unittest.main()
