#!/usr/bin/env python3
"""Execute receiver channel transactions and ACK payload branches from production."""

import importlib.util
import os
from pathlib import Path
import shlex
import re
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE.parent / "harness"))
from c_extract import (esb_sources, extract_block, extract_declaration, extract_define,
                       extract_from_files, extract_function, extract_struct)
from relay_config import select_relay
from relay_support import diagnostic_declarations, relay_section, relay_query_helpers, staging_helpers

spec = importlib.util.spec_from_file_location("extract", HERE.parent / "tdma_loss/run.py")
extract = importlib.util.module_from_spec(spec)
spec.loader.exec_module(extract)
source = esb_sources(ROOT, relay=True)
header = (ROOT / "src/connection/esb.h").read_text()
publication_stores = {
    "esb_publish_sens_set_locked": {"pending_sens_data": 3, "remote_cmd_token": 1, "tracker_remote_command": 1},
    "esb_send_remote_command_sens_auto_tx": {
        "pending_sens_auto_axis": 1, "pending_sens_auto_revolutions": 1,
        "remote_cmd_token": 1, "tracker_remote_command": 1,
    },
    "esb_send_remote_command_sens_auto_all_tx": {
        "pending_sens_auto_axis": 1, "pending_sens_auto_revolutions": 1,
        "remote_cmd_token": 1, "tracker_remote_command": 1,
    },
    "esb_send_remote_command_test_on_tx": {"tracker_test_on_tps": 1, "remote_cmd_token": 1, "tracker_remote_command": 1},
    "esb_send_remote_command_test_off_tx": {"tracker_test_on_tps": 1, "remote_cmd_token": 1, "tracker_remote_command": 1},
    "esb_publish_flag_mask": {"tracker_remote_command": 1},
    "esb_request_metadata": {
        "metadata_pending_token": 1, "metadata_pending_mask": 1, "metadata_pending_chunk": 1,
    },
}


def publication_function(name):
    body = extract_function(source, name)
    for field, expected in publication_stores.get(name, {}).items():
        pattern = (r"(?m)^([ \t]*tracker_slots\[[^\]\n]+\]\." + re.escape(field) +
                   r"(?:\[[^\]\n]+\])?[ \t]*=(?!=)[^;\n]*;)")
        body, count = re.subn(pattern, r"\1\n\thost_radio_preempt();", body)
        if count != expected:
            raise ValueError(f"{name}: expected {expected} stores to {field}, found {count}")
    return body


functions = [
    "esb_remote_cmd_publish_token",
    "esb_remote_target_paired",
    "decision_accept", "esb_auto_loss_invalidate", "esb_rx_discontinuity", "packet_stats_refresh", "packet_stats_count", "check_packet_sequence",
    "test_all_capacity_tps", "test_all_requested_value", "test_all_wire_tps",
    "test_all_invalidate", "test_all_reconcile",
    "esb_channel_is_busy", "radio_operation_begin", "esb_radio_operation_begin",
    "esb_radio_tracker_ota_begin", "esb_radio_self_ota_begin", "esb_ota_stop_collection",
    "esb_radio_operation_end",
    "channel_command_for_tracker", "esb_publish_remote_command_locked",
    "esb_send_remote_command_arg_tx", "esb_send_remote_command_arg", "esb_send_remote_command",
    "channel_apply", "channel_change_poll",
    "esb_set_all_trackers_channel", "esb_clear_all_trackers_channel",
    "esb_auto_channel_request", "esb_set_receiver_channel", "esb_clear_receiver_channel",
    "esb_get_receiver_channel",
    "remote_wom_receive", "esb_remote_wom_waiting",
    "esb_get_remote_wom_result", "esb_cancel_remote_wom_command", "esb_finish_remote_command_locked",
    "esb_publish_sens_set_locked", "esb_send_remote_command_sens_tx", "esb_send_remote_command_sens",
    "esb_send_remote_command_sens_auto_tx", "esb_send_remote_command_sens_auto",
    "esb_send_remote_command_sens_auto_all_tx", "esb_send_remote_command_sens_auto_all",
    "esb_scan_active_mask",
    "esb_publish_flag_mask", "esb_send_remote_command_all_tx",
    "esb_send_remote_command_all", "esb_publish_test_flag_mask",
    "esb_send_remote_command_test_on_tx", "esb_send_remote_command_test_on",
    "esb_send_remote_command_test_off_tx", "esb_send_remote_command_test_off",
    "esb_send_remote_command_test_on_all_tx", "esb_send_remote_command_test_on_all",
    "esb_send_remote_command_test_off_all_tx", "esb_send_remote_command_test_off_all",
    "esb_request_metadata",
]
production = extract_from_files(source, r"^enum esb_radio_startup\s*\{", semicolon=True) + "\n"
production += "\n".join(extract_declaration(source, name) for name in (
    "radio_operation_busy", "channel_change_pending", "channel_change_timeout",
    "esb_radio_fault", "radio_startup_state", "pending_channel", "channel_command",
    "channel_target_mask", "channel_change_automatic", "channel_change_generation",
    "channel_change_old_home", "channel_change_done_cb", "remote_confirm_cb",
    "decision_ready_mask", "decision_fence_mask",
))
production += "\n" + extract_define(source, "CHANNEL_CHANGE_ANNOUNCE_MS")
production += ("\nstatic int channel_change_begin(uint8_t, uint8_t, bool, uint8_t, uint32_t);\n"
               "static uint16_t relay_test_capacity_tps(void);\n")
production += extract_function(header, "esb_rf_channel_encode") + "\n"
production += extract_function(header, "esb_rf_channel_decode") + "\n"
production += extract_function(source, "esb_rf_channel_resolve") + "\n"
production += "\n".join(publication_function(name) for name in functions)
# Execute exactly the production migration selection and channel wire encoding,
# with only the unrelated TDMA/metadata ACK fields omitted.
ack = extract_function(source, "esb_ack_handler_cb")
overlay = extract_block(ack, r"uint8_t migration_cmd = channel_command_for_tracker\([^;]*\);\s*"
                             r"if \(migration_cmd != ESB_PONG_FLAG_NORMAL\)\s*\{")
encoding = extract_block(ack, r"if \(cmd == ESB_PONG_FLAG_SET_CHANNEL\)\s*\{")
production += "\nstatic uint8_t pong(uint8_t tracker_id, struct payload *ack_payload) {\n"
production += "uint8_t cmd = tracker_slots[tracker_id].tracker_remote_command;\n" + overlay + "\n" + encoding
production += "\nreturn cmd;\n}\n"
fixture = (HERE / "test_channel_migration.c").read_text()
prelude, cases = fixture.split("/* PRODUCTION BODIES */")
slot_declarations = "\n".join((extract_struct(source, "packet_stats"), extract_struct(source, "tracker_slot"),
                               extract_declaration(source, "tracker_slots")))
prelude = prelude.replace("/* SLOT DECLARATIONS */", slot_declarations)
prelude = prelude.replace("/* DIAGNOSTIC DECLARATIONS */",
                          diagnostic_declarations(source))
# Exercise the complete production ACK callback, including pairing, channel
# confirmation priority, command formats, OTA override and CRC generation.
defines = []
for line in header.splitlines():
    match = re.match(r"#define (ESB_(?:(?:PING|PONG|RAW|OTA|COMPOSITE|CHANNEL_CONFIRM|WOM_TIMEOUT)_\w+|WOM_ENTER|WOM_COMMAND_TIMEOUT_MS|METADATA_MASK_VALID|REMOTE_CMD_TOKEN_MAX))\s+", line)
    if match and not re.search(r"#define\s+" + match[1] + r"\b", prelude):
        defines.append(extract_define(header, match[1]))
defines.extend(extract_define(source, name) for name in (
    "PING_TIMEOUT_MS", "PING_CLEAN_REACQUIRE_STREAK", "ESB_REMOTE_CMD_RETAIN_BIT", "TDMA_MEMBERSHIP_COHORT_MS",
))
prelude = "\n".join(defines) + "\n" + prelude
# The PONG queueing body uses relay state declared later by relay_section().
prelude += "\nstatic int64_t relay_query_until;\n"
production += "\n" + relay_section(source, stats=False)
production += "\n" + publication_function("esb_radio_collection_begin")
production += "\n" + publication_function("esb_start_collection")
production += "\n" + publication_function("relay_test_capacity_tps")
production += "\n" + publication_function("channel_change_begin")
production += "\n" + relay_query_helpers(source)
production += "\n" + "\n".join(extract_function(source, name) for name in
                                ("esb_remote_sens_scan_begin", "esb_send_remote_command_sens_all_tx"))
production += "\n" + "\n".join(extract_declaration(source, name) for name in (
    "tdma_shadow_ever_ping_mask", "tdma_shadow_ever_data_mask", "tdma_shadow_pending_join_mask",
    "tdma_membership_deadline_ms", "tdma_membership_deadline_armed",
)).replace("ATOMIC_INIT(0)", "0")
production += "\n" + extract_function(source, "tdma_shadow_observe")
production += "\n" + staging_helpers(source)
production += "\n" + "\n".join(extract_function(source, name) for name in (
    "tdma_defer_wom_locked", "esb_send_remote_wom_command",
))
production += '\n#include "tracker_event_protocol.h"\n'
production += "\n".join(extract_function(source, name) for name in
                         ("composite_body_length", "relay_early_receipt_valid"))
production += "\n" + ack
production += "\n" + extract.diagnostic_function(source, "account_ping_clock")
production += "\n" + extract_function(source, "esb_receive_ping")
production += """
static void echo_at(uint8_t tracker_id, uint8_t flag, uint32_t rx_ticks) {
    struct esb_payload packet = {.length = ESB_PING_LEN, .pipe = 1 + tracker_id % 7};
    packet.data[0] = ESB_PING_TYPE;
    packet.data[1] = tracker_id;
    packet.data[2] = ++echo_counter[tracker_id];
    packet.data[7] = flag;
    packet.data[ESB_PING_LEN - 1] = crc8_ccitt(0x07, packet.data, ESB_PING_LEN - 1);
    esb_receive_ping(&packet, rx_ticks);
}
static void echo(uint8_t tracker_id, uint8_t flag) {
    echo_at(tracker_id, flag, now_ticks);
}
"""
control = select_relay((ROOT / "src/rcv_cmd.c").read_text())
production += extract_function(source, "esb_relay_block_mask") + "\n"
production += extract_function(source, "esb_reserved_pong_ms") + "\n"


def control_function(name):
    body = extract_function(control, name)
    hooks = {
        "remote_hid_finish": "atomic_set(&remote_hid_pending, REMOTE_HID_FINISHING);",
        "remote_hid_job_handler": "remote_hid_arm_expected(mask, token);",
    }
    if name in hooks:
        site = hooks[name]
        if body.count(site) != 1:
            raise ValueError(f"{name}: expected one deterministic interleaving site")
        body = body.replace(site, site + "\n\thost_radio_preempt();", 1) if name == "remote_hid_finish" \
            else body.replace(site, "host_radio_preempt();\n\t" + site, 1)
    return body


production += "\n".join(control_function(name) for name in (
    "rcv_cmd_collect_start", "rcv_cmd_collect_stop",
    "rcv_cmd_collect_batch_start", "rcv_cmd_collect_batch_stop",
    "remote_hid_abort", "remote_hid_finish", "remote_hid_charge_stage",
    "rcv_cmd_hid_stage_started", "remote_hid_arm_expected",
    "rcv_cmd_remote_flag", "rcv_cmd_remote_sens_set", "rcv_cmd_remote_sens_auto",
    "remote_hid_timeout_handler", "remote_hid_job_handler", "on_remote_confirm", "remote_hid_begin",
    "rcv_cmd_remote_flag_hid", "rcv_cmd_remote_sens_set_hid",
    "rcv_cmd_remote_sens_auto_hid", "rcv_cmd_remote_test_on_hid",
    "rcv_cmd_remote_test_off_hid"))
hid = extract_function(control, "rcv_cmd_process_hid")
sens_set = extract_block(hid, r"if \(opcode == ESB_PONG_FLAG_SENS_SET\)\s*\{")
production += ("\nstatic uint8_t hid_sens_set(const uint8_t *buf, size_t args_len) {\n"
               "uint8_t seq = buf[1], opcode = buf[2], target = buf[4], status;\n"
               "const uint8_t *args = &buf[4];\n" + sens_set +
               " else { assert(false); } return status; }\n")
with tempfile.TemporaryDirectory(prefix="receiver-channel-migration-") as directory:
    temporary = Path(directory)
    generated = temporary / "test.c"
    generated.write_text(prelude + production + cases)
    binary = temporary / "test"
    for diagnostics in (False, True):
        flags = ["-DCONFIG_TDMA_DIAGNOSTICS=1"] if diagnostics else []
        subprocess.run(shlex.split(os.environ.get("CC", "cc")) + [
            "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
            "-Wno-unused-function", "-Wno-unused-variable", "-Wno-sign-compare", "-g", "-O1",
            "-fsanitize=address,undefined", "-fno-omit-frame-pointer", "-fno-pie", "-no-pie",
            "-I", str(ROOT / "src/connection"), *flags, str(generated), "-o", str(binary),
        ], check=True)
        subprocess.run([str(binary)], check=True)
