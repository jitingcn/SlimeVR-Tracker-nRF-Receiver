import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]


def nrf_root() -> Path:
    candidates = []
    if nrf := os.getenv("NRF_ROOT"):
        candidates.append(Path(nrf))
    if ncs := os.getenv("NCS_ROOT"):
        candidates.append(Path(ncs) / "nrf")
    if zephyr := os.getenv("ZEPHYR_BASE"):
        candidates.append(Path(zephyr).resolve().parent / "nrf")
    candidates.extend((ROOT.parent / "sdk-nrf", ROOT.parent / "nrf"))

    for root in candidates:
        if (root / "subsys/esb/esb.c").is_file() and (root / "include/esb.h").is_file():
            return root
    raise FileNotFoundError(
        "No nRF SDK with both subsys/esb/esb.c and include/esb.h. Tried:\n  "
        + "\n  ".join(map(str, candidates))
    )
