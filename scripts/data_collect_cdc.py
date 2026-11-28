#!/usr/bin/env python
# /// script
# dependencies = [
#   "pyserial",
# ]
# ///

"""
SlimeVR Raw Sensor Data Collector

Reads raw sensor data from the SlimeVR receiver via CDC ACM serial port
and saves it to a binary file for offline VQF parameter optimization.

Binary framing protocol (from receiver):
  [0xAA][0x55][length][payload...][rssi][rx_ticks(4)][CRC-8]

Packet types in payload:
  0x10: Raw IMU (48 bytes) - float gyro+accel (+optional body-frame aligned mag) + T-Cal temp
  0x11: Raw Mag (17 bytes) - float body-frame aligned magnetometer
  meta: raw TX Hz, optional chip/fusion Hz after mag_id
  gyrQuat: accumulated gyro quaternion + accel/body-frame aligned mag

Output: CSV file with columns depending on mode:
  raw mode:      seq,gx,gy,gz,ax,ay,az,mx,my,mz,temp,discontinuity
  gyr_quat mode: seq,qw,qx,qy,qz,ax,ay,az,mx,my,mz,temp,discontinuity
"""

import argparse
import struct
import sys
import time
from pathlib import Path

from data_collect_common import (
    MetadataRepairScheduler,
    make_control_sender,
    receiver_serial_for_cdc,
)
from data_collect_state import TrackerCollectionState

# SlimeNRF Receiver USB IDs
SLIME_VID = 0x1209
SLIME_PID = 0x7690


def crc8_ccitt(data: bytes, init: int = 0x07) -> int:
    """CRC-8 CCITT (polynomial 0x07)."""
    crc = init
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def read_frames(port, baudrate=115200, yield_idle=False):
    """Generator yielding parsed frames; optionally emits timeout heartbeats."""
    import serial

    ser = serial.Serial(port, baudrate, timeout=0.1)
    buf = bytearray()

    try:
        while True:
            data = ser.read(256)
            if data:
                buf.extend(data)

            # Look for sync marker
            while len(buf) >= 4:
                # Find sync bytes
                idx = buf.find(b"\xAA\x55")
                if idx < 0:
                    # No sync found, keep last byte in case it's 0xAA
                    if len(buf) > 1:
                        buf = buf[-1:]
                    break

                if idx > 0:
                    buf = buf[idx:]

                if len(buf) < 3:
                    break

                frame_len = buf[2]  # payload length (includes rssi + ticks)
                total_frame = 3 + frame_len + 1  # sync(2) + len(1) + payload + crc(1)

                if len(buf) < total_frame:
                    break

                # Extract frame
                frame_data = bytes(buf[3 : 3 + frame_len])
                frame_crc = buf[3 + frame_len]

                # Verify CRC
                calc_crc = crc8_ccitt(bytes([frame_len]) + frame_data)
                if calc_crc != frame_crc:
                    # CRC mismatch, skip this sync and look for next
                    buf = buf[2:]
                    continue

                # Extract footer (rssi + rx_ticks)
                esb_len = frame_len - 5  # subtract rssi(1) + ticks(4)
                if esb_len < 2:
                    buf = buf[total_frame:]
                    continue

                esb_payload = frame_data[:esb_len]
                rssi = frame_data[esb_len]
                rx_ticks = struct.unpack_from(">I", frame_data, esb_len + 1)[0]

                yield esb_payload, rssi, rx_ticks
                buf = buf[total_frame:]

            if not data:
                if yield_idle:
                    yield None
                else:
                    time.sleep(0.001)
    finally:
        ser.close()

def collect(port, output_path, duration=None, batch=False, control_port=None, baudrate=115200):
    """Collect raw data, optionally maintaining independent tracker states."""
    start_time = time.time()
    last_status = start_time
    status_ticks = 0
    last_status_arrivals = 0
    states = {}
    legacy_state = TrackerCollectionState(output_path)
    if not batch:
        legacy_state.open_csv()
    sender = make_control_sender(
        control_port,
        receiver_serial=receiver_serial_for_cdc(port),
        baudrate=baudrate,
    )
    scheduler = MetadataRepairScheduler(sender, session_start=start_time)

    print(f"Collecting data from {port}...")
    if batch:
        print(f"Output: {Path(output_path)}.tracker-<id>.csv")
    else:
        print(f"Output: {legacy_state.csv_path}")
    if duration:
        print(f"Duration: {duration}s")
    print("Press Ctrl+C to stop\n")

    try:
        for frame in read_frames(port, baudrate, yield_idle=True):
            if frame is None:
                scheduler.service(list(states.values()) if batch else [legacy_state], time.time())
                continue
            esb_payload, rssi, rx_ticks = frame
            if not esb_payload:
                continue
            pkt_type = esb_payload[0]
            if batch and pkt_type in (0x10, 0x11, 0x12, 0x13, 0x14):
                if len(esb_payload) < 2:
                    continue
                tracker_id = esb_payload[1]
                if not 0 <= tracker_id <= 15:
                    print(f"Ignoring packet with invalid tracker ID {tracker_id}")
                    continue
                state = states.get(tracker_id)
                if state is None:
                    state = TrackerCollectionState(output_path, tracker_id)
                    states[tracker_id] = state
            else:
                state = legacy_state
            now = time.time()
            scheduler.service(list(states.values()) if batch else [legacy_state], now)
            state.handle_payload(esb_payload, now, rssi=rssi)

            if now - last_status >= 2.0:
                all_states = list(states.values()) if batch else [legacy_state]
                status_ticks += 1
                arrivals = sum(s.sample_count + len(s.reorder_buf) for s in all_states)
                sample_count = sum(s.sample_count for s in all_states)
                gap_count = sum(s.gap_count for s in all_states)
                elapsed = now - (min(
                    (s.first_sample_time for s in all_states if s.first_sample_time is not None),
                    default=start_time,
                ))
                period = now - last_status
                rate = (arrivals - last_status_arrivals) / period if period > 0 else 0
                buffered = sum(len(s.reorder_buf) for s in all_states)
                total = sample_count + gap_count
                loss_pct = gap_count / total * 100 if total > 0 else 0
                print(
                    f"\r[{elapsed:.1f}s] in:{rate:.0f}/s ok:{sample_count} "
                    f"loss:{gap_count} ({loss_pct:.1f}%) buf:{buffered} "
                    f"rssi:{max((s.last_rssi for s in all_states), default=0)} "
                    f"trackers:{len(all_states)}   ",
                    end="",
                    flush=True,
                )
                if batch and status_ticks % 5 == 0:
                    detail = "  ".join(
                        f"t{item.tracker_id}:"
                        f"{(item.sample_count + len(item.reorder_buf) - item.last_status_samples) / period:.0f}/s"
                        f" ok={item.sample_count} loss={item.gap_count}"
                        for item in all_states
                    )
                    print(f"\n  {detail}", flush=True)
                for item in all_states:
                    item.flush()
                    item.last_status_samples = item.sample_count + len(item.reorder_buf)
                last_status_arrivals = arrivals
                last_status = now

            first_sample = min(
                (s.first_sample_time for s in states.values() if s.first_sample_time is not None),
                default=legacy_state.first_sample_time,
            ) if batch else legacy_state.first_sample_time
            if duration and first_sample and now - first_sample >= duration:
                break
    except KeyboardInterrupt:
        print("\n\nStopping collection...")
    finally:
        all_states = list(states.values()) if batch else [legacy_state]
        first_sample = min(
            (s.first_sample_time for s in all_states if s.first_sample_time is not None),
            default=None,
        )
        end_time = time.time()
        data_duration = end_time - first_sample if first_sample else 0
        for state in all_states:
            state.finalize(end_time)
        scheduler.close()

    sample_count = sum(s.sample_count for s in all_states)
    gap_count = sum(s.gap_count for s in all_states)
    retransmit_count = sum(s.retransmit_count for s in all_states)
    total = sample_count + gap_count
    loss_pct = gap_count / total * 100 if total > 0 else 0
    print("\n\nCollection complete:")
    print(f"  Duration: {data_duration:.1f}s")
    print(f"  Samples: {sample_count}")
    print(f"  Retransmits received: {retransmit_count}")
    print(f"  Gaps (lost): {gap_count} ({loss_pct:.2f}%)")
    print(f"  Unknown boundaries: {sum(s.reorder.unknown_boundaries for s in all_states)}")
    for state in all_states:
        if batch:
            print(f"  Tracker-{state.tracker_id}: {state.sample_count} samples -> {state.csv_path}")
        else:
            print(f"  Samples: {state.sample_count} -> {state.csv_path}")
        if state.meta_written:
            print(f"  Metadata: {state.meta_path}")
            print(f"  Data mode: {state.data_mode}")

def find_data_port():
    """Find SlimeNRF CDC ports and list them for the user.

    With dual CDC ACM, the receiver enumerates two serial ports:
      - Lower interface/port number = console
      - Higher interface/port number = data collection

    Returns the device path if only one port found, otherwise None.
    """
    from serial.tools import list_ports

    candidates = []
    for p in list_ports.comports():
        if p.vid == SLIME_VID and p.pid == SLIME_PID:
            candidates.append(p)

    if not candidates:
        return None

    if len(candidates) == 1:
        print(f"Found one SlimeNRF port: {candidates[0].device}")
        return candidates[0].device

    # Sort by interface number or device path
    candidates.sort(key=lambda p: (getattr(p, 'interface_number', None) or 0, p.device))
    print("Found multiple SlimeNRF CDC ports:")
    for i, p in enumerate(candidates):
        iface = getattr(p, 'interface_number', '?')
        print(f"  [{i}] {p.device}  (interface={iface}, {p.description})")
    print("\nData port is usually the higher-numbered port.")
    print(f"Specify the port manually, e.g.: data_collect.py {candidates[-1].device}")
    return None


def main():
    parser = argparse.ArgumentParser(
        description="SlimeVR Raw Sensor Data Collector"
    )
    parser.add_argument(
        "port",
        nargs="?",
        default=None,
        help="CDC ACM serial port for data (e.g., /dev/ttyACM1). "
             "Auto-detected if omitted.",
    )
    parser.add_argument(
        "-o",
        "--output",
        default="sensor_data",
        help="Output file base name (default: sensor_data)",
    )
    parser.add_argument(
        "-d",
        "--duration",
        type=float,
        default=None,
        help="Collection duration in seconds (default: until Ctrl+C)",
    )
    parser.add_argument(
        "-b",
        "--baudrate",
        type=int,
        default=115200,
        help="Serial baudrate (default: 115200, CDC ACM ignores this)",
    )
    parser.add_argument(
        "--batch",
        action="store_true",
        help="Collect independent output files for each tracker ID",
    )
    parser.add_argument(
        "--control-port",
        default=None,
        help="CDC console port for collectmeta requests; otherwise use serial-matched HID control.",
    )

    args = parser.parse_args()

    try:
        import serial  # noqa: F401
    except ImportError:
        print("Error: pyserial is required. Install with: pip install pyserial")
        sys.exit(1)

    port = args.port
    if port is None:
        port = find_data_port()
        if port is None:
            print("Error: No SlimeNRF receiver found. "
                  "Specify port manually, e.g.: data_collect.py /dev/ttyACM1")
            sys.exit(1)
    collect(
        port,
        args.output,
        args.duration,
        batch=args.batch,
        control_port=args.control_port,
        baudrate=args.baudrate,
    )



if __name__ == "__main__":
    main()
