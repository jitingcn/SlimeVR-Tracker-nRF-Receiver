#!/usr/bin/env python3
"""Exercise actual radio lifecycle and private-frame ingress with mocked SDK leaves.

Lifecycle and private-frame isolation use mocked SDK leaves. The shared full
FIFO smoke also exercises the real channel decoder and complete packet handlers.
Neither fixture proves RF timing or RTOS scheduling.
"""
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
SOURCE = ROOT / "src/connection"
sys.path.insert(0, str(HERE.parent / "harness"))
from c_extract import (esb_sources, extract_declaration, extract_define, extract_from_files,
                       extract_function, extract_struct)
from relay_support import diagnostic_declarations, relay_section, relay_query_helpers, staging_helpers


esb = esb_sources(ROOT, relay=True)
auto = (SOURCE / "auto_channel.c").read_text()
startup = extract_from_files(esb, r"^enum esb_radio_startup \{", semicolon=True)
lifecycle = "\n\n".join(extract_function(esb, name) for name in (
    "esb_rf_channel_resolve",
    "esb_radio_quiesce", "esb_initialize_internal", "esb_initialize",
    "esb_initialize_quiet", "esb_home_beacon_send", "esb_radio_operation_stop",
    "radio_operation_begin", "esb_radio_operation_begin", "esb_radio_operation_end",
    "channel_apply"))
lifecycle = "\n".join((startup, extract_declaration(esb, "radio_startup_state"), lifecycle))
ack, _ = extract_function(esb, "esb_ack_handler_cb").split("if (pipe_id == 0 && data_length == 8)")
ack += "\n downstream_ack++; (void)pipe_id; (void)ack_payload;\n}\n"
event = extract_struct(esb, "composite_result") + '\n' + "\n\n".join(
    ("#if defined(CONFIG_TDMA_DIAGNOSTICS)\n" + extract_function(esb, name) + "\n#endif\n")
    if name == "account_ping_clock" else extract_function(esb, name)
    for name in ("relay_rx_metadata", "composite_body_length", "account_ping_clock", "esb_receive_ping",
                 "composite_validate", "esb_execute_composite", "esb_receive_composite", "esb_receive_normal", "esb_receive_repair", "esb_receive_peer_report",
                 "event_handler"))
common = extract_function(auto, "auto_channel_is_beacon")
enabled_source, disabled_source = auto.split("\n#else\n")
receive_on = extract_function(enabled_source, "auto_channel_receive")
receive_off = extract_function(disabled_source, "auto_channel_receive")
restore = extract_function(enabled_source, "restore")
fixture = (HERE / "radio_fixture.c").read_text()
slot_declarations = "\n".join((
    extract_declaration(esb, "tdma_active_mask"),
    extract_struct(esb, "packet_stats"),
    extract_struct(esb, "tracker_slot"),
    extract_declaration(esb, "tracker_slots"),
))
fixture = fixture.replace("/* SLOT DECLARATIONS */", slot_declarations)
fixture = fixture.replace("/* DIAGNOSTIC DECLARATIONS */", diagnostic_declarations(esb))
header = (SOURCE / "esb.h").read_text()
constants = "\n".join(re.findall(
    r"^#define ESB_(?:(?:PING|PONG|COMPOSITE|OTA|RAW)_\w+|REMOTE_CMD_TOKEN_MAX)\b[^\n]*", header, re.M))
constants += "\n" + "\n".join(extract_define(esb, name) for name in (
    "PING_TIMEOUT_MS", "PING_CLEAN_REACQUIRE_STREAK"))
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
