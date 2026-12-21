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

    def fw_info(self, tracker, *, delay, count=6, bl_version=None):
        info = bytearray(71 if bl_version else 66)
        info[2:5] = b'\x02\x03\x04'
        info[13:15] = b'\x01\x01'
        info[15:20] = b'board'
        if bl_version:
            info[67:71] = bytes([0xB1, *bl_version])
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


    def test_fw_info_parses_bootloader_version_and_deduplicates_receiver_chunks(self):
        def react(dev, cmd, tid):
            self.assertEqual((cmd, tid), (0xf0, ota.RECEIVER_OTA_ID))
            dev.fw_info(tid, delay=0.01, count=6, bl_version=(0, 11, 3))
            # Duplicate chunk 0 must be ignored rather than overflowing chunk count.
            dev.receive(0.011, bytes([0xf1, tid, 0]) + bytes(13))

        client = self.connect(react)
        info = ota.do_receiver_query_info(client)
        self.assertIsNotNone(info)
        self.assertEqual(info['bootloader_version'], '0.11.3')

    def _make_bl_image_bytes(self, bl_start=0xF4000, flash_bytes=0x100000, ram_bytes=0x40000,
                             ram_end=0x20040000, uf2_family=0xADA52840,
                             board_id="nRF52840-SlimeNRFTracker-ProMicro", size=0x9850):
        buf = bytearray(b'\xFF' * size)
        buf[:0x9800] = b'\x00' * 0x9800
        struct.pack_into('<II', buf, 0, ram_end, bl_start + 0x201)
        struct.pack_into('<I', buf, 0x200, 0x4770BF00)
        banner = f"UF2 Bootloader 0.11.3-slimenrf\r\nBoard-ID: {board_id}\r\n".encode('ascii')
        buf[0x400:0x400 + len(banner)] = banner
        struct.pack_into('<IIII', buf, 0x9800, 0x1E9E10F1, 0x20227A79, 4, 4)
        struct.pack_into('<II', buf, 0x9810, 204, flash_bytes)
        struct.pack_into('<II', buf, 0x9818, 205, ram_bytes)
        struct.pack_into('<II', buf, 0x9820, 208, 0x239A00B3)
        struct.pack_into('<II', buf, 0x9828, 209, uf2_family)
        return bytes(buf)

    def _write_uf2(self, path, blocks):
        out = bytearray()
        total = len(blocks)
        for idx, (addr, payload, flags, family) in enumerate(blocks):
            blk = bytearray(512)
            struct.pack_into('<IIIIIIII', blk, 0,
                             0x0A324655, 0x9E5D5157, flags, addr, len(payload), idx, total, family)
            blk[32:32 + len(payload)] = payload
            struct.pack_into('<I', blk, 508, 0x0AB16F30)
            out.extend(blk)
        path.write_bytes(bytes(out))

    def _ihex_line(self, rec_type, addr, data):
        body = bytes([len(data), (addr >> 8) & 0xFF, addr & 0xFF, rec_type]) + data
        chk = ((~sum(body)) + 1) & 0xFF
        return ':' + (body + bytes([chk])).hex().upper() + '\n'

    def _write_hex(self, path, segments):
        lines = []
        cur_upper = None
        for addr, data in segments:
            pos = 0
            while pos < len(data):
                cur = addr + pos
                upper = cur >> 16
                if upper != cur_upper:
                    lines.append(self._ihex_line(0x04, 0, struct.pack('>H', upper)))
                    cur_upper = upper
                chunk = data[pos:pos + 16]
                lines.append(self._ihex_line(0x00, cur & 0xFFFF, chunk))
                pos += len(chunk)
        lines.append(':00000001FF\n')
        path.write_text(''.join(lines))

    def test_parse_bootloader_uf2_and_hex_validation(self):
        bl_bytes = self._make_bl_image_bytes()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            # Valid bootloader UF2 (with MBR block stripped cleanly).
            uf2_path = root / 'update-promicro.uf2'
            blocks = [(0x0, b'\x00' * 256, ota.UF2_FLAG_FAMILY, ota.UF2_FAMILY_BOOTLOADER_UPDATE)]
            for off in range(0, len(bl_bytes), 256):
                blocks.append((0xF4000 + off, bl_bytes[off:off + 256],
                               ota.UF2_FLAG_FAMILY, ota.UF2_FAMILY_BOOTLOADER_UPDATE))
            self._write_uf2(uf2_path, blocks)
            # Without --bootloader, a bootloader UF2 must fail with guidance.
            with self.assertRaisesRegex(ValueError, '--bootloader'):
                ota.parse_firmware(uf2_path)
            img = ota.parse_firmware(uf2_path, bootloader=True)
            self.assertTrue(img.is_bootloader)
            self.assertEqual(img.base_address, 0xF4000)
            self.assertEqual(img.bootloader_chip, 'nrf52840')
            self.assertEqual(img.bootloader_board_id, 'nRF52840-SlimeNRFTracker-ProMicro')
            self.assertEqual(img.bootloader_version, '0.11.3-slimenrf')
            self.assertEqual(img.data, bl_bytes)

            # Missing middle UF2 block (declaring original numBlocks) must fail.
            raw_uf2 = bytearray(uf2_path.read_bytes())
            truncated_uf2 = root / 'missing_mid.uf2'
            truncated_uf2.write_bytes(bytes(raw_uf2[:512 * 5] + raw_uf2[512 * 6:]))
            with self.assertRaisesRegex(ValueError, 'block count mismatch'):
                ota.parse_firmware(truncated_uf2, bootloader=True)

            # Duplicate UF2 blockNo must fail.
            dup_uf2 = bytearray(raw_uf2)
            struct.pack_into('<I', dup_uf2, 512 * 2 + 20, 1)  # block 2 claims blockNo=1
            dup_path = root / 'dup_blk.uf2'
            dup_path.write_bytes(bytes(dup_uf2))
            with self.assertRaisesRegex(ValueError, 'duplicate blockNo'):
                ota.parse_firmware(dup_path, bootloader=True)

            # Large nRF52840 Application crossing 0x74000 (nRF52833 BL window) must stay Application.
            app_uf2 = root / 'large_52840_app.uf2'
            app_blocks = [
                (0x27000, b'\x00' * 256, ota.UF2_FLAG_FAMILY, ota.UF2_FAMILY_NRF52840),
                (0x74000, b'\x11' * 256, ota.UF2_FLAG_FAMILY, ota.UF2_FAMILY_NRF52840),
                (0x80000, b'\x22' * 256, ota.UF2_FLAG_FAMILY, ota.UF2_FAMILY_NRF52840),
            ]
            self._write_uf2(app_uf2, app_blocks)
            parsed_app = ota.parse_firmware(app_uf2)
            self.assertFalse(parsed_app.is_bootloader)
            self.assertEqual(parsed_app.base_address, 0x27000)

            app_hex = root / 'large_52840_app.hex'
            self._write_hex(app_hex, [(0x27000, b'\xAA' * 32), (0x74000, b'\xBB' * 32)])
            parsed_app_hex = ota.parse_firmware(app_hex)
            self.assertFalse(parsed_app_hex.is_bootloader)
            self.assertEqual(parsed_app_hex.base_address, 0x27000)

            # Valid bootloader nosd HEX with MBR + UICR.
            hex_path = root / 'promicro_nosd.hex'
            self._write_hex(hex_path, [
                (0x0, b'\x00' * 32),
                (0xF4000, bl_bytes),
                (0x10001014, struct.pack('<II', 0xF4000, 0xFE000)),
            ])
            with self.assertRaisesRegex(ValueError, '--bootloader'):
                ota.parse_firmware(hex_path)
            hex_img = ota.parse_firmware(hex_path, bootloader=True)
            self.assertTrue(hex_img.is_bootloader)
            self.assertEqual(hex_img.base_address, 0xF4000)
            self.assertEqual(hex_img.data, bl_bytes)

            # Missing EOF or stray non-erased UICR in HEX must fail.
            no_eof_hex = root / 'no_eof.hex'
            no_eof_hex.write_text(hex_path.read_text().replace(':00000001FF\n', ''))
            with self.assertRaisesRegex(ValueError, 'EOF'):
                ota.parse_firmware(no_eof_hex, bootloader=True)

            bad_extra_uicr = root / 'extra_uicr.hex'
            self._write_hex(bad_extra_uicr, [
                (0xF4000, bl_bytes),
                (0x10001014, struct.pack('<II', 0xF4000, 0xFE000)),
                (0x10001200, struct.pack('<I', 0x12345678)),
            ])
            with self.assertRaisesRegex(ValueError, 'unexpected non-erased UICR'):
                ota.parse_firmware(bad_extra_uicr, bootloader=True)

            # Invalid UICR NRFFW[0] must fail and NEVER fall back to app.
            bad_uicr_hex = root / 'bad_uicr.hex'
            self._write_hex(bad_uicr_hex, [
                (0xF4000, bl_bytes),
                (0x10001014, struct.pack('<II', 0xF0000, 0xFE000)),
            ])
            with self.assertRaisesRegex(ValueError, 'UICR'):
                ota.parse_firmware(bad_uicr_hex, bootloader=True)

            # SoftDevice + Bootloader HEX must be rejected.
            sd_bl_hex = root / 'sd_bl.hex'
            self._write_hex(sd_bl_hex, [
                (0x1000, b'\xAA' * 32),
                (0xF4000, bl_bytes),
            ])
            with self.assertRaisesRegex(ValueError, 'unsupported flash range'):
                ota.parse_firmware(sd_bl_hex, bootloader=True)

            # Wrong UF2 family in bootloader region must fail.
            bad_fam_uf2 = root / 'bad_fam.uf2'
            self._write_uf2(bad_fam_uf2, [
                (0xF4000 + off, bl_bytes[off:off + 256], ota.UF2_FLAG_FAMILY, ota.UF2_FAMILY_NRF52840)
                for off in range(0, len(bl_bytes), 256)
            ])
            with self.assertRaisesRegex(ValueError, 'unexpected family'):
                ota.parse_firmware(bad_fam_uf2, bootloader=True)

    def test_no_activate_and_stale_receiver_session_and_incomplete_fw_info(self):
        # 1. Incomplete FW_INFO (missing chunk 4, even with chunk 5 present) returns None.
        def incomplete_react(dev, cmd, tid):
            self.assertEqual((cmd, tid), (0xf0, ota.RECEIVER_OTA_ID))
            for idx in (0, 1, 2, 3, 5):
                dev.receive(0.01 + idx * 0.001, bytes([0xf1, tid, idx]) + bytes(13))

        client = self.connect(incomplete_react)
        self.assertIsNone(ota.do_receiver_query_info(client))

        # 2. Receiver BEGIN returning stale non-zero progress must abort without sending DATA/ACTIVATE.
        def stale_begin_react(dev, cmd, tid):
            if cmd == 0xf2:
                dev.status(tid, ota.OTA_STATUS_RECEIVING, delay=0.01, seq=5)

        stale_client = self.connect(stale_begin_react)
        fw = ota.FirmwareImage(data=b'\x11' * 60, base_address=0x1000, board_target='b', crc32=1)
        self.assertFalse(ota.do_receiver_update(stale_client, fw, 'b'))
        self.assertEqual(stale_client.dev.writes, [(0xf2, 0xfe), (0xf7, 0xfe)])

        # 3. --no-activate stops after VERIFY, sends ABORT, and never sends ACTIVATE (0xF6).
        def no_act_react(dev, cmd, tid):
            if cmd == 0xf2:
                dev.status(tid, ota.OTA_STATUS_READY, delay=0.01)
            elif cmd == 0xf5:
                dev.status(tid, ota.OTA_STATUS_VERIFY_OK, delay=0.01)

        no_act_client = self.connect(no_act_react)
        self.assertTrue(ota.do_receiver_update(no_act_client, fw, 'b', no_activate=True))
        self.assertNotIn((0xf6, 0xfe), no_act_client.dev.writes)
        self.assertEqual(no_act_client.dev.writes[-1], (0xf7, 0xfe))

        # 4. Tracker bootloader do_update rejects >1 target.
        bl_fw = ota.FirmwareImage(
            data=b'\x11' * 60, base_address=0xF4000, board_target='', crc32=1,
            is_bootloader=True, bootloader_board_id='nRF52840-SlimeNRFTracker-ProMicro',
            bootloader_chip='nrf52840',
        )
        with self.assertRaisesRegex(ValueError, 'one tracker at a time'):
            ota.do_update(no_act_client, [0, 1], bl_fw, 'promicro_uf2/nrf52840/spi')

        # 5. Tracker ACTIVATE timeout without ACTIVATING/COMPLETE must return False.
        def no_act_reply_react(dev, cmd, tid):
            if cmd == 0xf2:
                dev.status(tid, ota.OTA_STATUS_READY, delay=0.01)
            elif cmd == 0xf3:
                dev.status(0, ota.OTA_STATUS_RECEIVING, delay=0.01, seq=1)
            elif cmd == 0xf5:
                dev.status(tid, ota.OTA_STATUS_VERIFY_OK, delay=0.01)

        silent_act_client = self.connect(no_act_reply_react)
        self.assertFalse(ota.do_update(silent_act_client, [0], fw, 'b'))

        # 6. Parallel tracker update where one succeeds and one fails must return False.
        def partial_fail_react(dev, cmd, tid):
            if cmd == 0xf2:
                dev.status(tid, ota.OTA_STATUS_READY, delay=0.01)
            elif cmd == 0xf3:
                dev.status(0, ota.OTA_STATUS_RECEIVING, delay=0.01, seq=1)
                dev.status(1, ota.OTA_STATUS_RECEIVING, delay=0.01, seq=1)
            elif cmd == 0xf5:
                dev.status(tid, ota.OTA_STATUS_VERIFY_OK, delay=0.01)
            elif cmd == 0xf6:
                dev.status(tid, ota.OTA_STATUS_COMPLETE if tid == 0 else ota.OTA_STATUS_ERROR, delay=0.01)

        partial_client = self.connect(partial_fail_react)
        self.assertFalse(ota.do_update(partial_client, [0, 1], fw, 'b'))


if __name__ == '__main__':
    unittest.main()
