"""Identify the main and console interfaces in SlimeNRF HID enumeration."""

from collections import defaultdict

VID = 0x1209
PID = 0x7690
MAIN_USAGE_PAGE = 0x01
DATA_USAGE_PAGE = 0xFF00
CONSOLE_USAGE_PAGE = 0xFF01
CONSOLE_USAGE = 0x01


def _serial_key(device: dict) -> str:
    return device.get("serial_number") or ""


def main_hid_devices(hid, *, receiver_serial: str | None = None,
                     data_hid_path: bytes | None = None) -> list[dict]:
    paths: dict[bytes, dict] = {}
    main_paths: set[bytes] = set()
    typed_paths: set[bytes] = set()
    path_serials: dict[bytes, set[str]] = defaultdict(set)
    excluded: set[bytes | None] = {data_hid_path}

    for device in hid.enumerate(VID, PID):
        path = device["path"]
        page = device.get("usage_page")
        skey = _serial_key(device)
        if skey:
            path_serials[path].add(skey)
        if page not in (None, 0):
            typed_paths.add(path)
        if page not in (MAIN_USAGE_PAGE, None, 0):
            # A duplicate row with no usage information cannot make this a control path.
            excluded.add(path)
            continue
        if page == MAIN_USAGE_PAGE:
            main_paths.add(path)
        if path not in paths or not paths[path].get("serial_number"):
            paths[path] = device

    serial_has_usage_page = {
        skey
        for path in typed_paths
        for skey in path_serials.get(path, ())
    }

    for path in excluded:
        paths.pop(path, None)

    by_serial: dict[str, list[tuple[bytes, dict]]] = defaultdict(list)
    for path, device in paths.items():
        if receiver_serial is not None and device.get("serial_number") != receiver_serial:
            continue
        by_serial[_serial_key(device)].append((path, device))

    result: list[dict] = []
    for skey, entries in by_serial.items():
        explicit = [d for path, d in entries if path in main_paths]
        if explicit:
            result.extend(explicit)
            continue

        # Only fall back to untyped usage_page == 0 paths when no sibling for
        # this serial reported any non-zero usage_page (e.g. libusb).
        if skey in serial_has_usage_page:
            continue

        with_iface = [
            (d["interface_number"], path, d)
            for path, d in entries
            if isinstance(d.get("interface_number"), int) and d["interface_number"] >= 0
        ]
        if with_iface:
            min_iface = min(item[0] for item in with_iface)
            selected = [d for iface, _p, d in with_iface if iface == min_iface]
            if skey:
                selected.sort(key=lambda d: repr(d["path"]))
                result.append(selected[0])
            else:
                result.extend(selected)
            continue

        if skey and len(entries) == 1:
            result.append(entries[0][1])

    return result


def console_hid_devices(hid, *, receiver_serial: str | None = None) -> list[dict]:
    paths: dict[bytes, dict] = {}
    excluded_paths: set[bytes] = set()
    path_serials: dict[bytes, set[str]] = {}
    for device in hid.enumerate(VID, PID):
        if device.get("usage_page") != CONSOLE_USAGE_PAGE:
            continue
        path = device["path"]
        skey = _serial_key(device)
        if skey:
            path_serials.setdefault(path, set()).add(skey)
        usage = device.get("usage")
        if usage not in (CONSOLE_USAGE, None, 0):
            excluded_paths.add(path)
            continue
        prev = paths.get(path)
        if prev is None:
            paths[path] = device
        elif prev.get("usage") != CONSOLE_USAGE and usage == CONSOLE_USAGE:
            if not _serial_key(device) and _serial_key(prev):
                paths[path] = {**device, "serial_number": prev["serial_number"]}
            else:
                paths[path] = device
        elif not _serial_key(prev) and _serial_key(device):
            if prev.get("usage") == CONSOLE_USAGE and usage != CONSOLE_USAGE:
                paths[path] = {**prev, "serial_number": device["serial_number"]}
            else:
                paths[path] = device

    paths_by_serial: dict[str, set[bytes]] = {}
    for path, serials in path_serials.items():
        for skey in serials:
            paths_by_serial.setdefault(skey, set()).add(path)

    for path in excluded_paths:
        paths.pop(path, None)

    result: list[dict] = []
    for path, device in paths.items():
        if receiver_serial is not None and device.get("serial_number") != receiver_serial:
            continue
        if device.get("usage") == CONSOLE_USAGE:
            result.append(device)
            continue
        skey = _serial_key(device)
        if not skey and len(path_serials.get(path, ())) == 1:
            skey = next(iter(path_serials[path]))
        if not skey or len(paths_by_serial.get(skey, ())) == 1:
            result.append(device)
    return result
