#!/usr/bin/env python3
"""Exercise receiver diagnostic timestamp snapshots under modeled RADIO preemption."""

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
from c_extract import (esb_sources, extract_block, extract_declaration, extract_define,
                       extract_function, extract_struct)
from relay_support import relay_section, relay_query_helpers, staging_helpers

source = esb_sources(ROOT, relay=True)
header = (ROOT / 'src/connection/esb.h').read_text()
auto_source = (ROOT / 'src/connection/auto_channel.c').read_text()
constants = '\n'.join(extract_define(source, name) for name in (
    'RX_PHASE_MIN_TICKS', 'RX_PHASE_BUCKETS', 'RX_RSSI_MAX_DBM', 'RX_RSSI_BUCKETS',
    'TDMA_SYNC_EXTRAP_MAX_TICKS', 'PING_CLEAN_REACQUIRE_STREAK'))
protocol = '\n'.join(re.findall(
    r'^#define ESB_(?:PING|PONG|CHANNEL|COMPOSITE|OTA|RAW)_\w+\s+[^\n]+', header, re.M))
shape = '\n'.join((
    constants,
    extract_struct(source, 'packet_stats'),
    extract_struct(source, 'tracker_slot'),
    extract_declaration(source, 'tracker_slots'),
    extract_declaration(source, 'tdma_active_mask'),
    '#if defined(CONFIG_TDMA_DIAGNOSTICS)',
    extract_struct(source, 'tdma_stats'),
    extract_struct(source, 'tracker_diag'),
    extract_declaration(source, 'tracker_diags'),
    extract_declaration(source, 'tdma_timestamp_lock'),
    '#endif',
))


def instrument(name, fields):
    body = extract_function(source, name)
    for field, checked in fields:
        expression = f'tracker_diags[tracker_id].{field}'
        body, count = re.subn(re.escape(expression) + r'\b',
                              f'{checked}({expression})', body)
        if count != 1:
            raise ValueError(f'{name}: expected one read of {field}, got {count}')
    return body


clock = instrument('account_ping_clock', (
    ('g_ping_isr_rx_ticks_valid', 'checked_ping_valid'),
    ('g_ping_isr_rx_ticks', 'checked_ping_ticks'),
))
slot = extract_function(source, 'tdma_check_slot')
wake = extract_declaration(source, 'relay_learning_wake')
deferred = '\n'.join((
    extract_struct(source, 'tdma_diag_sample'),
    extract_define(source, 'TDMA_DIAG_QUEUE_SIZE'),
    extract_declaration(source, 'tdma_diag_queue'),
    extract_declaration(source, 'tdma_diag_head'),
    extract_function(source, 'tdma_process_slot'),
    extract_function(source, 'tdma_deferred_process'),
))
ack, _ = extract_function(source, 'esb_ack_handler_cb').split(
    'if (data_length >= 2 && pdu_data[0] == ESB_OTA_STATUS_TYPE)')
ack += '\n}\n'
for index, field, target, point in (
        ('tid', 'g_last_isr_rx_ticks', 'SLOT_TIMESTAMP', 'TICKS_WRITE'),
        ('tid', 'g_last_isr_rx_valid', 'SLOT_TIMESTAMP', 'VALID_WRITE'),
        ('tracker_id', 'g_ping_isr_rx_ticks', 'PING_TIMESTAMP', 'TICKS_WRITE'),
        ('tracker_id', 'g_ping_isr_rx_ticks_valid', 'PING_TIMESTAMP', 'VALID_WRITE')):
    expression = f'tracker_diags[{index}].{field}'
    pattern = r'(^[ \t]*' + re.escape(expression) + r'\s*=[^;\n]*;)'
    ack, count = re.subn(pattern, rf'\1\n\tattempt_preemption({target}, {point});', ack, flags=re.M)
    if count != 1:
        raise ValueError(f'esb_ack_handler_cb: expected one store of {field}, got {count}')
ack = ack.replace('k_uptime_ticks()', 'snapshot_uptime_ticks()')
early = '\n'.join(extract_function(source, name)
                  for name in ('composite_body_length', 'relay_early_receipt_valid'))
ack = early + '\n' + ack

prelude = (HERE / 'fixture.c').read_text().split('/* ACTUAL AUTO CHANNEL */', 1)[0]
stub = extract_block(prelude, r'^static void tdma_check_slot\s*\([^;{}]*\)\s*\{')
prelude = prelude.replace(stub, '')
prelude = prelude.replace('/* PROTOCOL CONSTANTS */', protocol)
prelude = prelude.replace('/* PRODUCTION STATE */', shape)
auto_channel = extract_block(auto_source, r'^bool auto_channel_is_beacon\s*\([^;{}]*\)\s*\{')
fixture = prelude + '\n' + auto_channel + '\n' + (HERE / 'snapshot_fixture.c').read_text()
fixture = fixture.replace('/* PRODUCTION FUNCTIONS */',
                          relay_section(source) + relay_query_helpers(source) + staging_helpers(source) +
                          '#if defined(CONFIG_TDMA_DIAGNOSTICS)\n' + wake + '\n' + clock + '\n' + deferred + '\n' + slot + '\n#endif\n' + ack)
with tempfile.TemporaryDirectory(prefix='receiver-timestamp-snapshot-') as directory:
    directory = Path(directory)
    generated = directory / 'fixture.c'
    generated.write_text(fixture)
    compiler = shlex.split(os.environ.get('CC', 'cc'))
    for diagnostics in (False, True):
        executable = directory / ('snapshot-on' if diagnostics else 'snapshot-off')
        flags = ['-DTEST_TIMESTAMP_SNAPSHOT=1']
        flags += ['-DCONFIG_TDMA_DIAGNOSTICS=1'] if diagnostics else ['-UCONFIG_TDMA_DIAGNOSTICS']
        subprocess.run(compiler + [
            '-std=c11', '-g', '-O1', '-Wall', '-Wextra',
            '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
            '-fno-pie', '-no-pie', '-I', str(ROOT / 'src'), '-I', str(ROOT / 'src/connection'), *flags, str(generated), '-o', str(executable),
        ], check=True)
        subprocess.run([str(executable)], check=True, timeout=20)
