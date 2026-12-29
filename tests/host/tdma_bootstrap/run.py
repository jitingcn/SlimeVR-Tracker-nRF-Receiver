#!/usr/bin/env python3
"""Exercise receiver admission batching and compact layout publication.

NVS and hardware leaves are modeled. The real PING validation, membership,
deadline and publication bodies are exercised without RF or HID timing.
"""

import argparse
import importlib.util
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE.parent / 'harness'))
from c_extract import esb_sources, extract_declaration, extract_define, extract_function
from relay_support import diagnostic_declarations, relay_declarations

parser = argparse.ArgumentParser()
parser.add_argument('--source', type=Path, default=ROOT)
parser.add_argument('--case', choices=['owner-store-lock-delay', 'relay-exit-order', 'relay-exit-pairing',
                                      'ota-membership', 'relay-control-wake'])
args = parser.parse_args()
source = esb_sources(args.source, relay=True)
header = (ROOT / 'src/connection/esb.h').read_text()
spec = importlib.util.spec_from_file_location('tdma_loss_extract', HERE.parent / 'tdma_loss/run.py')
extract = importlib.util.module_from_spec(spec)
spec.loader.exec_module(extract)


constants = '\n'.join(re.findall(
    r'^#define ESB_(?:(?:PING|PONG)_\w+|REMOTE_CMD_TOKEN_MAX|RELAY_OTA_\w+)\b[^\n]*', header, re.MULTILINE))
declarations = [
    constants,
    extract_define(source, 'PING_CLEAN_REACQUIRE_STREAK'),
    extract_define(source, 'TPS_CALCULATION_INTERVAL_MS'),
    extract.layout_declarations(source, relay=True, wake=False),
    *(extract_declaration(source, name) for name in (
        'test_all_enabled', 'tracker_store_ready', 'test_all_ready_after_ms', 'channel_target_mask',
    )),
    relay_declarations(source),
    'static bool relay_auto_ladder_paused(void);',
    'static bool esb_initialized = true;',
]
names = [
    'tdma_loss_reset_windows', 'tdma_pack_config', 'esb_relay_ota_held_locked', 'relay_layout_stageable', 'relay_roster_eligible',
    'relay_query_can_resume',
    'relay_query_update_locked', 'relay_query_capture_locked', 'relay_query_begin', 'tdma_shadow_observe',
    'tdma_admissible_mask', 'tdma_shadow_forget_tracker', 'tdma_shadow_merge_locked', 'tdma_shadow_update',
    'tdma_membership_wait_ms', 'tdma_slot_ticks_for', 'tdma_staged_pong_mask', 'tdma_defer_wom_locked',
    'tdma_staging_supported_locked',
    'tdma_apply_locked', 'tdma_apply_finish', 'tdma_advertised_config', 'esb_loss_operations_idle',
    'relay_force_entry_allowed', 'tdma_recalculate', 'esb_update_membership',
    'tracker_store_restore', 'tracker_slot_reset', 'tdma_revoke_pairings', 'tracker_add_pair_locked',
    'esb_add_pair', 'esb_pop_pair',
    'relay_auto_ladder_paused', 'esb_relay_set_mode', 'esb_relay_ota_query', 'esb_relay_ota_suspend', 'esb_relay_ota_end',
    'relay_control_eligible', 'decision_accept',
    'packet_stats_refresh', 'packet_stats_count', 'check_packet_sequence',
]
functions = [extract_function(source, name) for name in names]
functions.append('static uint32_t sys_get_be32(const uint8_t *p) {\n'
                 'return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | '
                 '((uint32_t)p[2] << 8) | p[3];\n}\n')
functions.append(extract.diagnostic_function(source, 'account_ping_clock'))
functions.append(extract_function(source, 'esb_receive_ping'))
functions.append('static bool host_validated_ping(void) {\n'
                 'if (rx_payload.length != ESB_PING_LEN || rx_payload.data[0] != ESB_PING_TYPE) return false;\n'
                 'uint8_t id = rx_payload.data[1];\n'
                 'uint32_t errors = id < MAX_TRACKERS ? tracker_slots[id].crc_error_count : 0;\n'
                 'esb_receive_ping(&rx_payload, (uint32_t)k_uptime_ticks());\n'
                 'return id < MAX_TRACKERS && tracker_slots[id].crc_error_count == errors;\n}')
functions.append('static void host_forget_id(uint8_t id) {\n'
                 'unsigned int key = irq_lock();\n'
                 'tdma_shadow_forget_tracker(id); irq_unlock(key);\n}')
fixture = (HERE / 'fixture.c').read_text()
fixture = fixture.replace('/* DIAGNOSTIC DECLARATIONS */', diagnostic_declarations(source))
fixture = fixture.replace('/* PRODUCTION DECLARATIONS */', '\n'.join(declarations))
fixture = fixture.replace('/* PRODUCTION FUNCTIONS */', '\n\n'.join(functions))
with tempfile.TemporaryDirectory(prefix='receiver-tdma-membership-') as directory:
    directory = Path(directory)
    generated = directory / 'fixture.c'
    generated.write_text(fixture)
    executable = directory / 'fixture'
    compiler = shlex.split(os.environ.get('CC', 'cc'))
    for diagnostics in (False, True):
        flags = ['-DCONFIG_TDMA_DIAGNOSTICS=1'] if diagnostics else []
        subprocess.run(compiler + [
            '-DCONFIG_RELAY_RUNTIME_LAYOUT=1', '-std=c11', '-g', '-O1', '-Wall', '-Wextra',
            '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
            '-fno-pie', '-no-pie', '-I', str(ROOT / 'src/connection'), *flags, str(generated), '-o', str(executable),
        ], check=True)
        subprocess.run([str(executable)] + ([args.case] if args.case else []), check=True, timeout=20)
