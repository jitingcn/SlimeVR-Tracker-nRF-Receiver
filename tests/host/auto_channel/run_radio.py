#!/usr/bin/env python3
"""Exercise actual radio lifecycle and private-frame ingress with mocked SDK leaves.

Lifecycle and private-frame isolation use mocked SDK leaves. The shared full
FIFO smoke also exercises the real channel decoder and complete packet handlers.
Neither fixture proves RF timing or RTOS scheduling.
"""
from pathlib import Path as _RelayPath
import sys as _relay_sys
_relay_sys.path.insert(0, str(_RelayPath(__file__).resolve().parents[1] / 'harness'))
from relay_config import select_relay

from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
SOURCE = ROOT / "src/connection"
sys.path.insert(0, str(HERE.parent / "harness"))
from c_extract import extract_block
from relay_support import relay_section, relay_query_helpers, staging_helpers


def function(source, name, occurrence=0):
    matches = list(re.finditer(
        rf"^(?:static\s+)?(?:int|void|bool|uint8_t|uint32_t)\s+{name}\s*\([^;]*?\)\s*\{{",
        source, re.M))
    start = matches[occurrence].start()
    opening = source.index("{", matches[occurrence].start())
    # Production functions selected here have balanced braces in comments and
    # strings. Ignore both explicitly so future prose cannot change extraction.
    tokens = re.finditer(r'"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'|/\*.*?\*/|//[^\n]*|[{}]',
                         source[opening:], re.S)
    depth = 0
    for token in tokens:
        if token.group() == "{":
            depth += 1
        elif token.group() == "}":
            depth -= 1
            if depth == 0:
                return source[start:opening + token.end()]
    raise ValueError(f"Unterminated function {name}")


esb = select_relay((SOURCE / "esb.c").read_text())
auto = (SOURCE / "auto_channel.c").read_text()
startup = extract_block(esb, r"^enum esb_radio_startup \{", semicolon=True)
lifecycle = "\n\n".join(function(esb, name) for name in (
    "esb_radio_quiesce", "esb_initialize_internal", "esb_initialize",
    "esb_initialize_quiet", "esb_home_beacon_send", "esb_radio_operation_stop",
    "radio_operation_begin", "esb_radio_operation_begin", "esb_radio_operation_end",
    "channel_apply"))
lifecycle = function(esb, "esb_rf_channel_resolve") + '\n' + lifecycle
lifecycle = startup + "\nstatic atomic_t radio_startup_state;\n\n" + lifecycle
ack = function(esb, "esb_ack_handler_cb").split("/* ---- Discovery pairing packets", 1)[0]
ack += "\n downstream_ack++; (void)pipe_id; (void)ack_payload;\n}\n"
event = extract_block(esb, r'^struct composite_result\s*\{', True) + '\n' + "\n\n".join(
    ("#if defined(CONFIG_TDMA_DIAGNOSTICS)\n" + function(esb, name) + "\n#endif\n")
    if name == "account_ping_clock" else function(esb, name)
    for name in ("relay_rx_metadata", "composite_body_length", "account_ping_clock", "esb_receive_ping",
                 "composite_validate", "esb_execute_composite", "esb_receive_composite", "esb_receive_normal", "esb_receive_repair", "esb_receive_peer_report",
                 "event_handler"))
common = function(auto, "auto_channel_is_beacon")
receive_on = function(auto, "auto_channel_receive")
receive_off = function(auto, "auto_channel_receive", 1)
restore = function(auto, "restore")
fixture = "static unsigned tdma_active_mask;\n" + (HERE / "radio_fixture.c").read_text()
slot_declarations = "\n".join(
    extract_block(esb, rf"^struct {name}\s*\{{", True)
    for name in ("packet_stats", "tracker_slot")
)
slot_declarations += "\nstatic struct tracker_slot tracker_slots[MAX_TRACKERS];"
fixture = fixture.replace("/* SLOT DECLARATIONS */", slot_declarations)
diagnostic_start = esb.rfind("#if defined(CONFIG_TDMA_DIAGNOSTICS)", 0,
                           esb.index("#define RX_PHASE_MIN_TICKS"))
diagnostic_end = esb.index("static void tdma_sync_stats_reset(void)\n{", diagnostic_start)
fixture = fixture.replace("/* DIAGNOSTIC DECLARATIONS */",
                          esb[diagnostic_start:diagnostic_end])
header = (SOURCE / "esb.h").read_text()
constants = "\n".join(re.findall(
    r"^#define ESB_(?:(?:PING|PONG|COMPOSITE|OTA|RAW)_\w+|REMOTE_CMD_TOKEN_MAX)\b[^\n]*", header, re.M))
constants += "\n" + "\n".join(re.findall(
    r"^#define (?:PING_TIMEOUT_MS|PING_CLEAN_REACQUIRE_STREAK)\b[^\n]*", esb, re.M))
fixture = fixture.replace("/* PROTOCOL CONSTANTS */", constants)
fixture = '#include "rssi_scan_fem.h"\n' + fixture
fixture = fixture.replace("/* ACTUAL_COMMON */", common)
fixture = fixture.replace("/* ACTUAL_RECEIVE_ON */", receive_on)
fixture = fixture.replace("/* ACTUAL_RECEIVE_OFF */", receive_off)
fixture = fixture.replace("/* ACTUAL_ACK */", relay_section(esb) + relay_query_helpers(esb) + staging_helpers(esb) + ack)
fixture = fixture.replace("/* ACTUAL_EVENT */", event)
fixture = fixture.replace("/* ACTUAL_LIFECYCLE */", lifecycle)
fixture = fixture.replace("/* ACTUAL_RESTORE */", restore)
with tempfile.TemporaryDirectory(prefix="auto-channel-radio-") as directory:
    directory = Path(directory)
    source = directory / "radio.c"
    source.write_text(fixture)
    for enabled, diagnostics in ((feature, diag) for feature in (0, 1) for diag in (False, True)):
        exe = directory / f"radio-{enabled}-{int(diagnostics)}"
        flags = ["-DCONFIG_TDMA_DIAGNOSTICS=1"] if diagnostics else []
        subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                        "-Wno-unused-function", "-Wno-unused-variable",
                        "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                        "-I", str(SOURCE), "-I", str(ROOT / "src"), "-I", str(ROOT / "src/connection"),
                        *flags, f"-DTEST_FEATURE_ON={enabled}", str(source), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
subprocess.run([sys.executable, str(HERE.parent / "ping_clock/run.py"), "--case", "drain"], check=True)
