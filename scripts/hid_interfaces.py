"""Identify the command-capable interface in SlimeNRF HID enumeration."""

from collections import Counter

VID = 0x1209
PID = 0x7690
MAIN_USAGE_PAGE = 0x01


def main_hid_devices(hid, *, receiver_serial: str | None = None,
                     data_hid_path: bytes | None = None) -> list[dict]:
    paths = {}
    main_paths = set()
    excluded = {data_hid_path}
    for device in hid.enumerate(VID, PID):
        path = device["path"]
        page = device.get("usage_page")
        if page not in (MAIN_USAGE_PAGE, None, 0):
            # A duplicate row with no usage information cannot make this a control path.
            excluded.add(path)
            continue
        if page == MAIN_USAGE_PAGE:
            main_paths.add(path)
        if path not in paths or not paths[path].get("serial_number"):
            paths[path] = device

    for path in excluded:
        paths.pop(path, None)

    # Some HID backends omit the usage page. Only fall back to an
    # unidentified path if it is the sole candidate for its receiver serial.
    candidates = Counter(d.get("serial_number") for d in paths.values())
    return [d for path, d in paths.items()
            if (receiver_serial is None or d.get("serial_number") == receiver_serial)
            and (path in main_paths or (d.get("serial_number")
                                        and candidates[d["serial_number"]] == 1))]
