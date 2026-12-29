#!/usr/bin/env python3
"""Compare receiver ACK and FIFO dispatch with diagnostics undefined and enabled.

Both variants assert protocol behavior and compare their wire/output traces.
SDK, scheduler and output leaves are modeled. --source requires a relay-capable esb.c.
"""

import argparse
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

CASES = ('maintenance', 'wrong-type', 'bad-crc', 'wrong-pipe', 'out-of-range', 'interleaved-pipe',
         'ota-status', 'ota-info', 'ota-begin-route', 'valid', 'valid-dirty', 'reacquire',
         'event-fallback', 'valid-after-invalid', 'duplicate', 'out-of-order', 'drain',
         'detailed-warning', 'late-metadata', 'pairing-gate', 'pairing-passive-pong', 'status-admission',
         'ota-unsuppress', 'stale-relay-pose')
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--source', type=Path, default=ROOT)
parser.add_argument('--case', action='append', choices=CASES)
args = parser.parse_args()
source = esb_sources(args.source, relay=True)
header = (ROOT / 'src/connection/esb.h').read_text()
auto_source = (ROOT / 'src/connection/auto_channel.c').read_text()
hid_source = (ROOT / 'src/hid.c').read_text()
hid_cmd = (ROOT / 'src/rcv_hid_cmd.h').read_text()


constants = '\n'.join(re.findall(
    r'^#define ESB_(?:(?:PING|PONG|CHANNEL|COMPOSITE|OTA|RAW)_\w+|REMOTE_CMD_TOKEN_MAX)\s+[^\n]+', header, re.M))
shape = '\n'.join((
    extract_define(source, 'RX_PHASE_BUCKETS'),
    extract_define(source, 'RX_RSSI_BUCKETS'),
    extract_struct(source, 'packet_stats'),
    extract_struct(source, 'tracker_slot'),
    extract_declaration(source, 'tracker_slots'),
    extract_declaration(source, 'tdma_active_mask', optional=True),
    '#if defined(CONFIG_TDMA_DIAGNOSTICS)',
    extract_struct(source, 'tdma_stats'),
    extract_struct(source, 'tracker_diag'),
    extract_declaration(source, 'tracker_diags'),
    extract_declaration(source, 'tdma_timestamp_lock', optional=True),
    '#endif',
))
ack, _ = extract_function(source, 'esb_ack_handler_cb').split(
    'if (data_length >= 2 && pdu_data[0] == ESB_OTA_STATUS_TYPE)')
ack += '\n}\n'
event = extract_function(source, 'event_handler')
clock = extract_function(source, 'account_ping_clock', optional=True)
clock = '#if defined(CONFIG_TDMA_DIAGNOSTICS)\n' + clock + '\n#endif\n'
lengths = extract_function(source, 'composite_body_length')
lengths += '\n' + extract_function(source, 'relay_early_receipt_valid')
packet_helpers = (extract_function(source, 'esb_forward_tracker_packet') + """
#undef relay_hid_packet
/* Drain each deferred record immediately to model ingest without a worker. */
static void relay_hid_packet(uint8_t data[16], uint8_t rssi)
{
    if (!esb_forward_tracker_packet(data, rssi)) hid_note_dropped(data);
}
""" + extract_struct(source, 'composite_result') + '\n' +
    '\n'.join(extract_function(source, name) for name in (
        'relay_rx_metadata', 'esb_receive_ping', 'composite_validate', 'esb_execute_composite',
        'esb_receive_composite', 'esb_receive_normal', 'esb_receive_repair',
        'esb_receive_peer_report')))

rssi_defines = re.findall(
    r'^#define RSSI_EMA_(?:ALPHA|NON_SLOT_INTERVAL_MS)\b[^\n]*', hid_source, re.M)
for macro in ('RSSI_EMA_ALPHA', 'RSSI_EMA_NON_SLOT_INTERVAL_MS'):
    count = sum(line.startswith(f'#define {macro}') for line in rssi_defines)
    if count != 1:
        raise SystemExit(f'src/hid.c: expected exactly one definition of {macro}, found {count}')

hid_bodies = '\n'.join((
    *re.findall(r'^#define RCV_HID_TYPE_CMD(?:_ACK)?\s+[^\n]+', hid_cmd, re.M),
    hid_source[hid_source.index('#define MAX_REPORTS'):hid_source.index('static bool hid_fifo_is_empty')],
    *rssi_defines,
    extract_block(hid_source, r'^struct rssi_ema_state\s*\{', True),
    *re.findall(r'^static [^\n]+\b(?:rssi_states|dropped_reports|max_dropped_reports|'
                r'total_dropped_reports|tracker_drops|total_tracker_drops)\b[^;\n]*;', hid_source, re.M),
    *(extract_block(hid_source, rf'^[\w \t]+\b{name}\s*\([^;{{}}]*\)\s*\{{') for name in (
        'rssi_smooth_update', 'hid_type_byte1_is_tracker_id', 'hid_type_has_rssi_slot',
        'hid_push_packet', 'hid_try_write_status_continuation', 'hid_note_dropped',
        'hid_enqueue_packet', 'hid_write_packet_n_internal',
        'hid_try_write_packet_n', 'hid_write_packet_n')),
))
fixture = (HERE / 'fixture.c').read_text()
auto_channel = extract_block(auto_source, r'^bool auto_channel_is_beacon\s*\([^;{}]*\)\s*\{')
auto_enabled_source, _ = auto_source.split('\n#else\n')
auto_channel += '\n' + extract_block(
    auto_enabled_source, r'^bool auto_channel_receive\s*\([^;{}]*\)\s*\{')
fixture = fixture.replace('/* ACTUAL AUTO CHANNEL */', auto_channel)
fixture = fixture.replace('/* PROTOCOL CONSTANTS */', constants)
fixture = fixture.replace('/* PRODUCTION STATE */', shape)
fixture = fixture.replace('/* ACTUAL HID FIFO */', hid_bodies)
fixture = fixture.replace('/* ACTUAL PRODUCTION FUNCTIONS */',
                          '\n\n'.join((relay_section(source), relay_query_helpers(source), staging_helpers(source), lengths, clock, ack, packet_helpers, event)))

with tempfile.TemporaryDirectory(prefix='receiver-ping-clock-') as directory:
    directory = Path(directory)
    generated = directory / 'fixture.c'
    generated.write_text(fixture)
    compiler = shlex.split(os.environ.get('CC', 'cc'))
    failures = []
    protocol_outputs = {}
    for diagnostics in (False, True):
        variant = 'on' if diagnostics else 'off'
        executable = directory / ('fixture-' + variant)
        config = ['-DCONFIG_TDMA_DIAGNOSTICS=1'] if diagnostics else ['-UCONFIG_TDMA_DIAGNOSTICS']
        subprocess.run(compiler + [
            '-std=c11', '-g', '-O1', '-Wall', '-Wextra',
            '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
            '-fno-pie', '-no-pie', *config, '-I', str(ROOT / 'src'), '-I', str(ROOT / 'src/connection'),
            str(generated), '-o', str(executable),
        ], check=True)
        for case in args.case or CASES:
            result = subprocess.run([str(executable), case], timeout=20,
                                    capture_output=True, text=True)
            print(f'diagnostics={variant} {case}')
            print(result.stdout, end='')
            print(result.stderr, end='', file=sys.stderr)
            if result.returncode:
                failures.append(f'{variant}/{case}')
            protocol = [line for line in result.stdout.splitlines()
                        if line.startswith('PROTOCOL ')]
            if diagnostics:
                if protocol != protocol_outputs[case]:
                    failures.append(f'protocol-mismatch/{case}')
            else:
                protocol_outputs[case] = protocol
    if failures:
        raise SystemExit('Failed cases: ' + ', '.join(failures))
