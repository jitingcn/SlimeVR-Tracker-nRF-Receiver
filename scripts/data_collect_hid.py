#!/usr/bin/env python
# /// script
# dependencies = [
#   "hidapi",
# ]
# ///

"""
SlimeVR Raw Sensor Data Collector (HID version)

Reads raw sensor data from the SlimeVR receiver's dedicated HID endpoint
and saves it to CSV for offline VQF parameter optimization.

HID report format (64 bytes):
  [0..N-1]    ESB payload (same format as over-the-air)
  [N]         RSSI
  [N+1..N+4]  rx_ticks (BE32, Zephyr uptime ticks)
  [N+5..63]   zero padding

Packet types in ESB payload (byte 0):
  0x10: Raw IMU (48 bytes) - float gyro+accel (+optional body-frame aligned mag) + T-Cal temp
  0x11: Raw Mag (17 bytes) - float body-frame aligned magnetometer
  meta: raw TX Hz, optional chip/fusion Hz after mag_id

Output: CSV columns end in temp,discontinuity; gyrQuat uses qw,qx,qy,qz
instead of gx,gy,gz. A discontinuity marks unknown loss, not proven reboot.
"""

import argparse
import sys
import time
from pathlib import Path

from data_collect_common import MetadataRepairScheduler, make_control_sender
from data_collect_state import TrackerCollectionState

# SlimeNRF Receiver USB IDs
SLIME_VID = 0x1209
SLIME_PID = 0x7690

# HID interface: vendor usage page 0xFF00 (data collection endpoint)
DC_USAGE_PAGE = 0xFF00


def find_data_hid(device_index=None):
    """Find the SlimeNRF data collection HID interface.

    The receiver has two HID interfaces:
      - Interface with standard usage page: tracker data
      - Interface with vendor usage page 0xFF00: data collection

    If multiple receivers are connected, lists them and requires
    device_index to select one.

    Returns (path, info_dict) or (None, None).
    """
    import hid

    devices = hid.enumerate(SLIME_VID, SLIME_PID)
    if not devices:
        return None, None

    # Filter for vendor-defined data collection interfaces
    dc_devices = [d for d in devices if d.get("usage_page") == DC_USAGE_PAGE]

    if not dc_devices:
        # Debug: show what was enumerated
        print("No device with vendor usage page 0xFF00 found.")
        print("Enumerated HID interfaces:")
        for d in devices:
            print(f"  interface={d.get('interface_number', '?')}, "
                  f"usage_page=0x{d.get('usage_page', 0):04X}, "
                  f"usage=0x{d.get('usage', 0):04X}")
        return None, None

    if len(dc_devices) == 1 and device_index is None:
        return dc_devices[0]["path"], dc_devices[0]

    if len(dc_devices) > 1:
        print(f"Found {len(dc_devices)} SlimeNRF data collection devices:")
        for i, d in enumerate(dc_devices):
            sn = d.get("serial_number", "?")
            mfr = d.get("manufacturer_string", "?")
            iface = d.get("interface_number", "?")
            print(f"  [{i}] SN={sn}  MFR={mfr}  interface={iface}")

        if device_index is None:
            print("\nUse --device N to select a device.")
            return None, None

    idx = device_index if device_index is not None else 0
    if idx >= len(dc_devices):
        print(f"Error: device index {idx} out of range (0-{len(dc_devices)-1})")
        return None, None

    return dc_devices[idx]["path"], dc_devices[idx]


def collect_hid(output_path, duration=None, device_index=None, batch=False, control_port=None):
    """Collect HID raw packets, optionally maintaining one state per tracker."""
    import hid

    dev_path, dev_info = find_data_hid(device_index)
    if dev_path is None:
        print("Error: No SlimeNRF data collection HID endpoint found.")
        print("Make sure the receiver firmware was built with CONFIG_DATA_COLLECT=y")
        sys.exit(1)

    iface = dev_info.get("interface_number", "?")
    print(f"Found data HID: interface={iface}, usage_page=0x{dev_info.get('usage_page', 0):04X}")
    h = hid.device()
    h.open_path(dev_path)
    sender = make_control_sender(
        control_port,
        receiver_serial=dev_info.get("serial_number"),
        data_hid_path=dev_path,
    )
    scheduler = MetadataRepairScheduler(sender)
    start_time = time.time()
    scheduler.session_start = start_time
    first_sample_time = None
    last_status = start_time
    status_ticks = 0
    last_status_arrivals = 0
    states = {}
    legacy_state = None if batch else TrackerCollectionState(output_path, legacy_label="legacy")

    print("Collecting data via HID...")
    if batch:
        print(f"Output: {Path(output_path)}.tracker-<id>.csv")
    else:
        print(f"Output: {legacy_state.csv_path}")
    if duration:
        print(f"Duration: {duration}s")
    print("Press Ctrl+C to stop\n")
    if not batch:
        legacy_state.open_csv()


    def get_state(tracker_id):
        if not batch:
            return legacy_state
        state = states.get(tracker_id)
        if state is None:
            state = TrackerCollectionState(output_path, tracker_id)
            states[tracker_id] = state
        return state

    try:
        while True:
            report = h.read(64, timeout_ms=500)
            now = time.time()
            scheduler.service(list(states.values()) if batch else [legacy_state], now)
            if not report:
                continue
            report = bytes(report)
            if len(report) < 2:
                continue
            pkt_type = report[0]
            if pkt_type == 0x10:
                esb_len = 48
            elif pkt_type == 0x13:
                esb_len = 52
            elif pkt_type == 0x11:
                esb_len = 16
            elif pkt_type in (0x12, 0x14):
                esb_len = 52
            else:
                continue
            if len(report) < esb_len:
                continue
            esb_payload = report[:esb_len]
            tracker_id = esb_payload[1]
            if batch and not 0 <= tracker_id <= 15:
                continue
            state = get_state(tracker_id)
            now = time.time()
            if state.handle_payload(esb_payload, now) and first_sample_time is None:
                first_sample_time = now

            now = time.time()
            if now - last_status >= 2.0:
                current_states = states.values() if batch else (legacy_state,)
                for current in current_states:
                    current.flush()
                all_states = list(states.values()) if batch else [legacy_state]
                status_ticks += 1
                arrivals = sum(s.sample_count + len(s.reorder_buf) for s in all_states)
                aggregate_samples = sum(s.sample_count for s in all_states)
                aggregate_gaps = sum(s.gap_count for s in all_states)
                period = now - last_status
                rate = ((arrivals - last_status_arrivals) / period
                        if period > 0 else 0)
                buffered = sum(len(s.reorder_buf) for s in all_states)
                total = aggregate_samples + aggregate_gaps
                loss_pct = aggregate_gaps / total * 100 if total > 0 else 0
                print(
                    f"\r[{now - (first_sample_time or start_time):.1f}s] "
                    f"in:{rate:.0f}/s ok:{aggregate_samples} "
                    f"loss:{aggregate_gaps} ({loss_pct:.1f}%) buf:{buffered} "
                    f"trackers:{len(all_states)}   ",
                    end="", flush=True,
                )
                if batch and status_ticks % 5 == 0:
                    detail = "  ".join(
                        f"t{item.tracker_id}:"
                        f"{(item.sample_count + len(item.reorder_buf) - item.last_status_samples) / period:.0f}/s"
                        f" ok={item.sample_count} loss={item.gap_count}"
                        for item in all_states
                    )
                    print(f"\n  {detail}", flush=True)
                last_status = now
                last_status_arrivals = arrivals
                for item in all_states:
                    item.last_status_samples = item.sample_count + len(item.reorder_buf)

            if duration and first_sample_time and now - first_sample_time >= duration:
                break

    except KeyboardInterrupt:
        print("\n\nStopping collection...")
    finally:
        try:
            h.close()
        finally:
            end_time = time.time()
            all_states = list(states.values()) if batch else [legacy_state]
            for state in all_states:
                state.finalize(end_time, summarize_empty=False)
            scheduler.close()
    data_duration = time.time() - first_sample_time if first_sample_time else 0
    aggregate_samples = sum(s.sample_count for s in all_states)
    aggregate_retx = sum(s.retransmit_count for s in all_states)
    aggregate_gaps = sum(s.gap_count for s in all_states)
    total = aggregate_samples + aggregate_gaps
    loss_pct = aggregate_gaps / total * 100 if total > 0 else 0
    print("\n\nCollection complete:")
    print(f"  Duration: {data_duration:.1f}s")
    print(f"  Samples: {aggregate_samples}")
    print(f"  Retransmits received: {aggregate_retx}")
    print(f"  Gaps (lost): {aggregate_gaps} ({loss_pct:.2f}%)")
    print(f"  Unknown boundaries: {sum(s.reorder.unknown_boundaries for s in all_states)}")
    for state in all_states:
        if state.first_sample_time is not None:
            print(f"  {state.label}: {state.sample_count} samples -> {state.csv_path}")
            if state.meta_written:
                print(f"  {state.label} metadata: {state.meta_path}")


def main():
    parser = argparse.ArgumentParser(
        description="SlimeVR Raw Sensor Data Collector (HID)"
    )
    parser.add_argument(
        "-o", "--output", default="sensor_data",
        help="Output file base name (default: sensor_data)",
    )
    parser.add_argument(
        "-d", "--duration", type=float, default=None,
        help="Collection duration in seconds (default: until Ctrl+C)",
    )
    parser.add_argument(
        "--device", type=int, default=None,
        help="Device index when multiple receivers are connected (0-based)",
    )
    parser.add_argument(
        "--batch", action="store_true",
        help="Write independent output files for each tracker ID (0-15)",
    )
    parser.add_argument(
        "--control-port",
        default=None,
        help="CDC console port for collectmeta requests; otherwise use serial-matched HID control.",
    )
    args = parser.parse_args()

    try:
        import hid  # noqa: F401
    except ImportError:
        print("Error: hidapi is required. Install with: pip install hidapi")
        sys.exit(1)

    collect_hid(
        args.output,
        args.duration,
        args.device,
        args.batch,
        control_port=args.control_port,
    )



if __name__ == "__main__":
    main()
