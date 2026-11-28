#!/usr/bin/env python3
import io
from contextlib import redirect_stdout
from pathlib import Path
import struct
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))
import data_collect_cdc as cdc
import data_collect_hid as hid_collector
from data_collect_state import TrackerCollectionState, parse_sample


RAW_HEADER = "seq,gx,gy,gz,ax,ay,az,mx,my,mz,temp,discontinuity"
QUAT_HEADER = "seq,qw,qx,qy,qz,ax,ay,az,mx,my,mz,temp,discontinuity"
RAW_VALUES = "1.000000,2.000000,-3.000000,4.000000,5.000000,6.000000,-0.250000,-0.500000,-0.750000,25.500000,0"
QUAT_VALUES = "0.500000000,-0.500000000,0.500000000,-0.500000000,4.000000,5.000000,6.000000,0.000000,0.000000,0.000000,0.000000,0"


def raw(tracker_id, seq):
    return struct.pack(">BBH", 0x10, tracker_id, seq) + struct.pack(
        "<9fBf3x", 1, 2, -3, 4, 5, 6, -.25, -.5, -.75, 1, 25.5
    )


def quat(tracker_id, seq):
    return struct.pack(">BBH", 0x13, tracker_id, seq) + struct.pack(
        "<10fBf3x", .5, -.5, .5, -.5, 4, 5, 6, -1, -2, -3, 0, float("nan")
    )


def metadata(tracker_id):
    return struct.pack("<BB5fBB", 0x12, tracker_id, 4000, 16, 100, 200, 0, 5, 0)


def gyro_cal(tracker_id):
    return struct.pack("<BBB6f", 0x14, tracker_id, 3, .25, -.5, .75, 1, 1.125, .875).ljust(52, b"\0")


class CollectorTests(unittest.TestCase):
    def setUp(self):
        directory = self.enterContext(tempfile.TemporaryDirectory())
        self.base = Path(directory) / "imu.capture"
        self.stdout = self.enterContext(redirect_stdout(io.StringIO()))

    def test_hid_batch_reports_tracker_joining_after_four_status_ticks(self):
        now = 100.0
        packets = iter([
            (100.1, metadata(3).ljust(52, b"\0")), (100.25, raw(3, 65534)),
            (102, raw(3, 65535)), (104, raw(3, 0)), (106, raw(3, 1)), (108, raw(3, 2)),
            (109.75, quat(9, 41)), (110, quat(9, 42)),
        ])

        def read(size, timeout_ms):
            nonlocal now
            try:
                now, payload = next(packets)
            except StopIteration:
                raise KeyboardInterrupt from None
            return (payload + b"\x2f" + struct.pack(">I", 12345)).ljust(size, b"\0")

        hid = SimpleNamespace(
            enumerate=lambda *_: [{"path": b"test-hid", "usage_page": 0xFF00}],
            device=lambda: SimpleNamespace(open_path=lambda _: None, read=read, close=lambda: None),
        )
        with (patch.dict(sys.modules, {"hid": hid}),
              patch.object(hid_collector, "time", SimpleNamespace(time=lambda: now)),
              patch.object(hid_collector, "make_control_sender", return_value=None)):
            hid_collector.collect_hid(self.base, batch=True)

        self.assertIn("t3:0/s ok=5 loss=0  t9:1/s ok=2 loss=0", self.stdout.getvalue())
        self.assertEqual((self.base.parent / "imu.tracker-3.csv").read_text().splitlines(),
                         [RAW_HEADER, *(f"{seq},{RAW_VALUES}" for seq in (65534, 65535, 0, 1, 2))])
        self.assertEqual((self.base.parent / "imu.tracker-9.csv").read_text().splitlines(),
                         [QUAT_HEADER, f"41,{QUAT_VALUES}", f"42,{QUAT_VALUES}"])
        self.assertFalse((self.base.parent / "imu.tracker-9.meta.txt").exists())

    def test_cdc_only_rewrites_metadata_when_output_changes(self):
        now = 100.0
        legacy_meta = metadata(5)
        extended_meta = (legacy_meta + struct.pack("<2f", 400, 200)).ljust(52, b"\0")
        calibration = gyro_cal(5)
        packets = iter([raw(5, 1), legacy_meta, *(raw(5, seq) for seq in range(2, 9)),
                        legacy_meta, calibration, raw(5, 9), calibration, raw(5, 10),
                        extended_meta, extended_meta, raw(5, 11), raw(5, 12)])

        def read(_size):
            nonlocal now
            try:
                payload = next(packets)
            except StopIteration:
                raise KeyboardInterrupt from None
            now += .125
            body = payload + b"\x2f" + struct.pack(">I", 12345)
            framed = bytes([len(body)]) + body
            return b"\xaa\x55" + framed + bytes([cdc.crc8_ccitt(framed)])

        serial = SimpleNamespace(Serial=lambda *_args, **_kw: SimpleNamespace(read=read, close=lambda: None))
        with (patch.dict(sys.modules, {"serial": serial}),
              patch.object(cdc, "time", SimpleNamespace(time=lambda: now)),
              patch.object(cdc, "receiver_serial_for_cdc", return_value=None),
              patch.object(cdc, "make_control_sender", return_value=None),
              patch("builtins.open", wraps=open) as opened):
            cdc.collect("test-cdc", self.base)

        meta_path = self.base.with_suffix(".meta.txt")
        self.assertEqual([args[1] for args, _ in opened.call_args_list if args[0] == meta_path],
                         ["w", "w", "w", "a"])
        calibration_text = ("\n# Calibration data (from tracker retained memory)\n"
                            "gyro_bias=0.25,-0.5,0.75\n"
                            "gyro_sens_scale=1,1.125,0.875\n"
                            "tcal_declared_points=0\ntcal_complete=0\n")
        self.assertEqual(meta_path.read_text(),
                         "gyro_range_dps=4000.0\naccel_range_g=16.0\ngyro_odr_hz=100.0\n"
                         "gyro_chip_odr_hz=400.0\ngyro_fusion_odr_hz=200.0\n"
                         "accel_odr_hz=200.0\nmag_odr_hz=0.0\nimu_id=5\nmag_id=0\n"
                         "temp_source=tcal_float_c\ndata_mode=raw\n" + calibration_text +
                         "\n# Final calibration (complete)\n" + calibration_text +
                         "\n# Collection summary\nduration_s=2.125\nsample_count=12\n"
                         "gap_count=0\nunknown_boundaries=0\n")
        self.assertEqual(self.base.with_suffix(".csv").read_text().splitlines(),
                         [RAW_HEADER, *(f"{seq},{RAW_VALUES}" for seq in range(1, 13))])

    def test_legacy_sample_trailers_and_short_payloads(self):
        payload = raw(5, 0x1234)
        self.assertEqual(parse_sample(payload[:42]), {
            "seq": 0x1234, "gyro": (1., 2., -3.), "accel": (4., 5., 6.),
            "mag": (-.25, -.5, -.75), "temp_c": None,
        })
        self.assertIsNone(parse_sample(payload[:41]))
        self.assertIsNone(parse_sample(quat(5, 0x1234)[:45]))
        payload = quat(5, 0x1234)
        payload = payload[:44] + struct.pack("<Bf3x", 1, 19.25)
        self.assertEqual(parse_sample(payload), {
            "seq": 0x1234, "gyr_quat": (.5, -.5, .5, -.5), "accel": (4., 5., 6.),
            "mag": (-1., -2., -3.), "temp_c": 19.25,
        })

    def test_tcal_repair_and_mode_change_before_first_sample(self):
        state = TrackerCollectionState(self.base)
        state.open_csv()
        state.handle_payload(metadata(5), 100)
        self.assertEqual(state.control_tracker_id, 5)
        self.assertEqual(state.missing_metadata_request(), (0x3A, 255))
        accel = struct.pack("<BBB12f", 0x14, 5, 1, 1, 2, 3, 1, 0, 0, 0, 1, 0, 0, 0, 1)
        state.handle_payload(accel.ljust(52, b"\0"), 100)
        state.handle_payload(gyro_cal(5), 100)
        tcal = struct.pack("<BBBBHffB", 0x14, 5, 4, 1, 3, 10, 30, 1)
        state.handle_payload(tcal.ljust(52, b"\0"), 100)
        later_chunk = struct.pack("<BBBBHB4f", 0x14, 5, 5, 1, 3, 1, 30, .75, 0, 0)
        state.handle_payload(later_chunk.ljust(52, b"\0"), 100)
        self.assertEqual(state.missing_metadata_request(), (0x20, 0))
        first_chunk = struct.pack("<BBBBHB8f", 0x14, 5, 5, 0, 3, 2, 10, .25, 0, 0, 20, .5, 0, 0)
        state.handle_payload(first_chunk.ljust(52, b"\0"), 100)
        self.assertTrue(state.metadata_complete())
        self.assertIsNone(state.missing_metadata_request())
        state.handle_payload(quat(5, 0), 101)
        try:
            with self.assertRaisesRegex(ValueError, "Cannot change raw/quat mode"):
                state.handle_payload(raw(5, 1), 102)
        finally:
            state.finalize(103)

        self.assertEqual(state.csv_path.read_text().splitlines(), [QUAT_HEADER, f"0,{QUAT_VALUES}"])
        self.assertIn("data_mode=gyr_quat\n", state.meta_path.read_text())
        self.assertIn("gyro_tcal=10.00:0.25000,0.00000,0.00000;20.00:0.50000,0.00000,0.00000;"
                      "30.00:0.75000,0.00000,0.00000\ntcal_declared_points=3\ntcal_complete=1\n",
                      state.meta_path.read_text())


if __name__ == "__main__":
    unittest.main()
