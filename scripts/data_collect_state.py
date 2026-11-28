"""Decode ESB sample payloads and record one tracker stream."""

import io
import math
import struct
from pathlib import Path

from data_collect_common import (
    META_MASK_ACCEL,
    META_MASK_BASIC,
    META_MASK_GYRO,
    META_MASK_MAG,
    META_MASK_TCAL_POINTS,
    META_MASK_TCAL_STATE,
)
from data_collect_reorder import SampleReorder


class SensorMetadata:
    """Stores fields from a raw metadata packet."""

    def __init__(self):
        self.gyro_range = 0.0
        self.accel_range = 0.0
        self.gyro_odr = 0.0
        self.accel_odr = 0.0
        self.mag_odr = 0.0
        self.imu_id = 0
        self.mag_id = 0
        self.gyro_chip_odr = None
        self.gyro_fusion_odr = None
        self.received = False

    def parse(self, payload: bytes):
        if len(payload) < 24:
            return
        (self.gyro_range, self.accel_range, self.gyro_odr, self.accel_odr,
         self.mag_odr, self.imu_id, self.mag_id) = struct.unpack_from("<5fBB", payload, 2)
        self.gyro_chip_odr = None
        self.gyro_fusion_odr = None
        if len(payload) >= 28:
            chip = struct.unpack_from("<f", payload, 24)[0]
            if math.isfinite(chip) and chip > 0:
                self.gyro_chip_odr = chip
                if len(payload) >= 32:
                    fusion = struct.unpack_from("<f", payload, 28)[0]
                    if math.isfinite(fusion) and fusion > 0:
                        self.gyro_fusion_odr = fusion
        self.received = True

    def __str__(self):
        gyro = f"Gyro: {self.gyro_range:.0f} dps send@{self.gyro_odr:.0f} Hz"
        if self.gyro_chip_odr is not None:
            gyro += f" chip@{self.gyro_chip_odr:.0f} Hz"
        if self.gyro_fusion_odr is not None:
            gyro += f" fusion@{self.gyro_fusion_odr:.0f} Hz"
        return (
            f"{gyro}, Accel: {self.accel_range:.0f} g @ {self.accel_odr:.0f} Hz, "
            f"Mag: {self.mag_odr:.0f} Hz, IMU ID: {self.imu_id}, Mag ID: {self.mag_id}"
        )


class CalibrationData:
    """Stores calibration data from raw cal packets."""

    def __init__(self):
        self.accel_BAinv = None
        self.mag_BAinv = None
        self.gyro_bias = None
        self.gyro_sens_scale = None
        self.tcal_enabled = False
        self.tcal_num_points = 0
        self.tcal_temp_min = 0.0
        self.tcal_temp_max = 0.0
        self.tcal_correction_offset = None
        self.tcal_state_received = False
        self.tcal_points = []
        self.tcal_complete = False
        self._tcal_chunks = {}

    @staticmethod
    def _is_valid_tcal_point(point):
        return all(math.isfinite(v) for v in point) and not all(v == 0.0 for v in point)

    @classmethod
    def _normalize_tcal_points(cls, points):
        deduped = {}
        for point in points:
            if cls._is_valid_tcal_point(point):
                deduped[f"{point[0]:.2f}"] = point
        return [deduped[key] for key in sorted(deduped, key=float)]

    def parse(self, payload: bytes):
        if len(payload) < 4:
            return
        sub_type = payload[2]
        if sub_type == 0x01 and len(payload) >= 51:
            self.accel_BAinv = list(struct.unpack_from("<12f", payload, 3))
        elif sub_type == 0x02 and len(payload) >= 51:
            self.mag_BAinv = list(struct.unpack_from("<12f", payload, 3))
        elif sub_type == 0x03 and len(payload) >= 27:
            self.gyro_bias = list(struct.unpack_from("<3f", payload, 3))
            self.gyro_sens_scale = list(struct.unpack_from("<3f", payload, 15))
        elif sub_type == 0x04 and len(payload) >= 26:
            self.tcal_state_received = True
            self.tcal_enabled = bool(payload[3])
            total_count = struct.unpack_from("<H", payload, 4)[0]
            if total_count != self.tcal_num_points:
                self._tcal_chunks.clear()
            self.tcal_num_points = total_count
            self.tcal_temp_min = struct.unpack_from("<f", payload, 6)[0]
            self.tcal_temp_max = struct.unpack_from("<f", payload, 10)[0]
            self.tcal_correction_offset = list(struct.unpack_from("<3f", payload, 14))
            self._complete_tcal()
        elif sub_type == 0x05 and len(payload) >= 7:
            chunk_idx = payload[3]
            total_count = struct.unpack_from("<H", payload, 4)[0]
            count = payload[6]
            if self.tcal_state_received and total_count != self.tcal_num_points:
                return
            if total_count != self.tcal_num_points:
                self._tcal_chunks.clear()
            if total_count == 0:
                self.tcal_num_points = 0
                self._complete_tcal()
                return
            expected_count = min(2, total_count - 2 * chunk_idx)
            if expected_count <= 0 or count != expected_count or len(payload) < 7 + 16 * count:
                return
            points = [struct.unpack_from("<4f", payload, 7 + j * 16) for j in range(count)]
            if not all(self._is_valid_tcal_point(point) for point in points):
                return
            self.tcal_num_points = total_count
            self._tcal_chunks[chunk_idx] = points
            self._complete_tcal()

    def _complete_tcal(self):
        expected = (self.tcal_num_points + 1) // 2
        self.tcal_points = []
        self.tcal_complete = False
        if self.tcal_state_received and all(i in self._tcal_chunks for i in range(expected)):
            points = self._normalize_tcal_points(
                point for i in range(expected) for point in self._tcal_chunks[i]
            )
            if len(points) == self.tcal_num_points:
                self.tcal_points = points
                self.tcal_complete = True

    def write_to_file(self, f):
        f.write("\n# Calibration data (from tracker retained memory)\n")
        if self.accel_BAinv is not None and len(self.accel_BAinv) == 12:
            f.write(f"acc_cal_bias={','.join(f'{v:.9g}' for v in self.accel_BAinv[:3])}\n")
            f.write(f"acc_cal_matrix={','.join(f'{v:.9g}' for v in self.accel_BAinv[3:])}\n")
        if self.mag_BAinv is not None and len(self.mag_BAinv) == 12:
            f.write(f"mag_cal_bias={','.join(f'{v:.9g}' for v in self.mag_BAinv[:3])}\n")
            f.write(f"mag_cal_matrix={','.join(f'{v:.9g}' for v in self.mag_BAinv[3:])}\n")
        if self.gyro_bias is not None:
            f.write(f"gyro_bias={','.join(f'{v:.9g}' for v in self.gyro_bias)}\n")
        if self.gyro_sens_scale is not None:
            f.write(f"gyro_sens_scale={','.join(f'{v:.9g}' for v in self.gyro_sens_scale)}\n")
        if self.tcal_complete and self.tcal_points:
            entries = [f"{t:.2f}:{bx:.5f},{by:.5f},{bz:.5f}" for t, bx, by, bz in self.tcal_points]
            f.write(f"gyro_tcal={';'.join(entries)}\n")
        f.write(f"tcal_declared_points={self.tcal_num_points}\n")
        f.write(f"tcal_complete={int(self.tcal_complete)}\n")

    @property
    def has_data(self):
        return bool(self.accel_BAinv or self.mag_BAinv or self.gyro_bias or self.tcal_state_received)


_SAMPLE_LAYOUTS = {
    # Angular field, angular encoding, accelerometer offset.
    0x10: ("gyro", struct.Struct("<3f"), 16),
    0x13: ("gyr_quat", struct.Struct("<4f"), 20),
}


def parse_sample(payload: bytes):
    """Decode a raw or gyrQuat sample, excluding the transport footer."""
    layout = _SAMPLE_LAYOUTS.get(payload[0]) if payload else None
    if layout is None:
        return None
    angular_key, angular, accel_offset = layout
    flags_offset = accel_offset + 24
    if len(payload) < flags_offset + 2:
        return None

    temp_c = None
    if len(payload) >= flags_offset + 5:
        temp = struct.unpack_from("<f", payload, flags_offset + 1)[0]
        if math.isfinite(temp) and -100.0 < temp < 150.0:
            temp_c = temp
    return {
        "seq": struct.unpack_from(">H", payload, 2)[0],
        angular_key: angular.unpack_from(payload, 4),
        "accel": struct.unpack_from("<3f", payload, accel_offset),
        "mag": struct.unpack_from("<3f", payload, accel_offset + 12) if payload[flags_offset] & 1 else None,
        "temp_c": temp_c,
    }


class TrackerCollectionState:
    """Metadata, calibration, output, and sequence state for one tracker."""

    def __init__(self, output_path, tracker_id=None, *, legacy_label="main"):
        self.tracker_id = tracker_id
        self.label = f"tracker {tracker_id}" if tracker_id is not None else legacy_label
        self.control_tracker_id = tracker_id if tracker_id is not None else 0
        self.meta = SensorMetadata()
        self.cal = CalibrationData()
        self.sample_count = 0
        self.last_status_samples = 0
        self.last_rssi = 0
        self.reorder = SampleReorder(self._write_sample)
        self.reorder_buf = self.reorder.pending
        self.data_mode = "raw"
        self._written_metadata = None
        self.first_sample_time = None
        self.csv_file = None
        base = Path(output_path)
        if tracker_id is not None:
            base = base.with_suffix("")
            self.meta_path = base.with_name(f"{base.name}.tracker-{tracker_id}.meta.txt")
            self.csv_path = base.with_name(f"{base.name}.tracker-{tracker_id}.csv")
        else:
            self.meta_path = base.with_suffix(".meta.txt")
            self.csv_path = base.with_suffix(".csv")

    def metadata_complete(self):
        if not self.meta.received or self.cal.accel_BAinv is None or self.cal.gyro_bias is None:
            return False
        if self.meta.mag_id and self.cal.mag_BAinv is None:
            return False
        return self.cal.tcal_state_received and self.cal.tcal_complete

    def missing_metadata_request(self):
        if not self.meta.received:
            return META_MASK_BASIC, 255
        mask = 0
        if self.cal.accel_BAinv is None:
            mask |= META_MASK_ACCEL
        if self.meta.mag_id and self.cal.mag_BAinv is None:
            mask |= META_MASK_MAG
        if self.cal.gyro_bias is None:
            mask |= META_MASK_GYRO
        if not self.cal.tcal_complete or not self.cal.tcal_state_received:
            if not self.cal.tcal_state_received:
                mask |= META_MASK_TCAL_STATE
            mask |= META_MASK_TCAL_POINTS
            for chunk in range((self.cal.tcal_num_points + 1) // 2):
                if chunk not in self.cal._tcal_chunks:
                    return mask, chunk
            return mask, 255
        return (mask, 255) if mask else None

    def _csv_header(self):
        if self.data_mode == "gyr_quat":
            return "seq,qw,qx,qy,qz,ax,ay,az,mx,my,mz,temp,discontinuity\n"
        return "seq,gx,gy,gz,ax,ay,az,mx,my,mz,temp,discontinuity\n"

    def open_csv(self, mode="raw"):
        if self.csv_file is not None:
            if self.data_mode == mode:
                return
            if self.first_sample_time is not None:
                raise ValueError("Cannot change raw/quat mode within one CSV capture")
            self.csv_file.close()
        self.data_mode = mode
        self.csv_file = open(self.csv_path, "w", encoding="utf-8")
        self.csv_file.write(self._csv_header())

    @property
    def meta_written(self):
        return self._written_metadata is not None

    def _write_metadata(self):
        if not self.meta.received:
            return
        f = io.StringIO()
        f.write(f"gyro_range_dps={self.meta.gyro_range}\n")
        f.write(f"accel_range_g={self.meta.accel_range}\n")
        f.write(f"gyro_odr_hz={self.meta.gyro_odr}\n")
        if self.meta.gyro_chip_odr is not None:
            f.write(f"gyro_chip_odr_hz={self.meta.gyro_chip_odr}\n")
        if self.meta.gyro_fusion_odr is not None:
            f.write(f"gyro_fusion_odr_hz={self.meta.gyro_fusion_odr}\n")
        f.write(f"accel_odr_hz={self.meta.accel_odr}\n")
        f.write(f"mag_odr_hz={self.meta.mag_odr}\n")
        f.write(f"imu_id={self.meta.imu_id}\n")
        f.write(f"mag_id={self.meta.mag_id}\n")
        f.write("temp_source=tcal_float_c\n")
        f.write(f"data_mode={self.data_mode}\n")
        if self.cal.has_data:
            self.cal.write_to_file(f)
        text = f.getvalue()
        if text != self._written_metadata:
            with open(self.meta_path, "w", encoding="utf-8") as stream:
                stream.write(text)
            self._written_metadata = text

    def _format_sample(self, sample, discontinuity=False):
        if self.data_mode == "gyr_quat":
            qw, qx, qy, qz = sample["gyr_quat"]
            angular = f"{qw:.9f},{qx:.9f},{qy:.9f},{qz:.9f}"
        else:
            gx, gy, gz = sample["gyro"]
            angular = f"{gx:.6f},{gy:.6f},{gz:.6f}"
        ax, ay, az = sample["accel"]
        mx, my, mz = sample.get("mag") or (0.0, 0.0, 0.0)
        temp = sample.get("temp_c") or 0.0
        return (
            f"{sample['seq']},{angular},{ax:.6f},{ay:.6f},{az:.6f},"
            f"{mx:.6f},{my:.6f},{mz:.6f},{temp:.6f},{int(discontinuity)}\n"
        )

    @property
    def gap_count(self):
        return self.reorder.gap_count

    @property
    def retransmit_count(self):
        return self.reorder.retransmit_count

    def _write_sample(self, sample, discontinuity):
        self.csv_file.write(self._format_sample(sample, discontinuity))
        self.sample_count += 1

    def handle_payload(self, payload, now, *, rssi=0):
        pkt_type = payload[0]
        if self.tracker_id is None and len(payload) >= 2:
            self.control_tracker_id = payload[1]
        self.last_rssi = rssi
        if pkt_type == 0x12:
            self.meta.parse(payload)
            print(f"\nMetadata received ({self.label}): {self.meta}")
        elif pkt_type == 0x14:
            self.cal.parse(payload)
            if len(payload) >= 3:
                print(f"  {self.label}: Cal sub={payload[2]} accel={self.cal.accel_BAinv is not None} mag={self.cal.mag_BAinv is not None} gyro={self.cal.gyro_bias is not None}")
        else:
            sample = parse_sample(payload)
            if sample is None:
                return False
            mode = "gyr_quat" if "gyr_quat" in sample else "raw"
            self.open_csv(mode)
            if self.first_sample_time is None:
                self.first_sample_time = now
                self._write_metadata()
            return self.reorder.push(sample, bytes(payload))

        if self.csv_file is not None:
            self._write_metadata()
        return False

    def flush(self):
        if self.csv_file is not None:
            self.csv_file.flush()

    def finalize(self, end_time, *, summarize_empty=True):
        self.reorder.finish()
        if self.csv_file is not None:
            self.csv_file.close()
            self.csv_file = None
        self._write_metadata()
        if not self.meta_written or (self.first_sample_time is None and not summarize_empty):
            return
        data_duration = end_time - self.first_sample_time if self.first_sample_time is not None else 0.0
        with open(self.meta_path, "a", encoding="utf-8") as f:
            if self.cal.has_data:
                f.write("\n# Final calibration (complete)\n")
                self.cal.write_to_file(f)
            f.write("\n# Collection summary\n")
            f.write(f"duration_s={data_duration:.3f}\n")
            f.write(f"sample_count={self.sample_count}\n")
            f.write(f"gap_count={self.gap_count}\n")
            f.write(f"unknown_boundaries={self.reorder.unknown_boundaries}\n")
