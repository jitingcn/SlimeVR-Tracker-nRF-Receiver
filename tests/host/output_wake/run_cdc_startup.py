#!/usr/bin/env python3
"""Exercise USB startup, HID collection commands, CDC output, and console lifecycle.

Use --source-root to run the same fixture against another receiver source tree.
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
sys.path.insert(0, str(HERE.parent / 'harness'))
import c_extract as extract
from cdc_workspace import cdc_workspace
parser = argparse.ArgumentParser()
timeout_cases = ('timeout-rx', 'timeout-batch-rx', 'timeout-same-single', 'timeout-same-batch',
                 'timeout-replace', 'timeout-after-commit', 'timeout-forget')
parser.add_argument('--source-root', type=Path, default=HERE.parents[2])
parser.add_argument('--case', choices=(
    'raw-only', 'single-console', 'batch-console', 'raw-reopen', 'early-vbus',
    'raw-reconfigure', 'raw-delayed-reset',
    'device-not-ready', 'callback-failure', 'disabled', 'dedicated-hid',
    'console-commands', 'ota-admission',
) + timeout_cases)
args = parser.parse_args()
src = args.source_root.resolve() / 'src'


def function(source, name):
    return extract.extract_function(source, name) + '\n'


def source_tail(source, marker):
    matches = list(re.finditer(r'^[ \t]*' + marker, extract._code_mask(source), re.M))
    if len(matches) != 1:
        raise ValueError(f'Expected one source marker {marker}, found {len(matches)}')
    return source[matches[0].start():]


usb = (src / 'usb.c').read_text()
console = extract.console_sources(args.source_root, relay=False)
parse_args = (src / 'parse_args.c').read_text()
collect = (src / 'data_collect.c').read_text()
collect_hid = (src / 'data_collect_hid.c').read_text()
command = (src / 'rcv_cmd.c').read_text()
hid = (src / 'hid.c').read_text()
esb = extract.esb_sources(args.source_root, relay=True)
esb_header = (src / 'connection/esb.h').read_text()

flags = '\n'.join(re.findall(r'^#define ESB_(?:PONG_FLAG|RAW_)\w+[^\n]*', esb_header, re.M))
flags += '\n' + extract.extract_define(esb_header, 'ESB_METADATA_MASK_VALID')
protocol = '#define SLIMENRF_ESB\n' + flags + '\n#include "rcv_cmd.h"\n'
hid_buffer = extract.extract_declaration(hid, '_k_fifo_buf_hid_cmd_msgq')
hid_queue = extract.extract_declaration(hid, 'hid_cmd_msgq')
raw_dispatch = extract.extract_block(
    extract.extract_function(esb, 'event_handler'),
    r'\bif\s*\(pkt_type == ESB_RAW_IMU_TYPE\b[^;{}]*\bESB_RAW_MAG_TYPE\b[^;{}]*\)\s*\{')
if re.search(r'\btracker_slots\s*\[', extract._code_mask(raw_dispatch)):
    raw_state = '\n'.join(
        extract.extract_struct(esb, name)
        for name in ('packet_stats', 'tracker_slot')
    )
    raw_state += '\n' + extract.extract_declaration(esb, 'tracker_slots')
    raw_state += '\n#define FIXTURE_TRACKER_SLOTS\n'
else:
    raw_state = '\n'.join(extract.extract_declaration(esb, name) for name in
                          ('last_raw_seq', 'last_raw_valid', 'tracker_remote_command'))

collect_marker = r'LOG_MODULE_REGISTER\s*\(\s*data_collect\b'
production = '#if defined(TEST_RAW_HID)\n'
production += source_tail(collect_hid, collect_marker)
production += '\n#elif defined(CONFIG_DATA_COLLECT) && !defined(CONFIG_DATA_COLLECT_HID)\n'
production += cdc_workspace(src)
production += source_tail(collect, collect_marker)
production += '\n#endif\n#if defined(TEST_RAW_HID) || (defined(CONFIG_DATA_COLLECT) && !defined(CONFIG_DATA_COLLECT_HID))\n'
production += function(esb, 'esb_start_collection')
production += '\n' + '\n'.join(function(command, name) for name in (
    'rcv_cmd_collect_start', 'rcv_cmd_collect_stop', 'rcv_cmd_collect_batch_start',
    'rcv_cmd_collect_batch_stop'))
production += '\n#ifndef TEST_RAW_HID\n'
production += function(command, 'rcv_cmd_clear') + function(command, 'rcv_cmd_remove')
production += function(command, 'fill_ack') + function(command, 'rcv_cmd_process_hid')
production += '\n' + function(hid, 'handle_output_report')
production += '\n'.join((extract.extract_struct(hid, 'hid_cmd_msg'), hid_buffer, hid_queue,
                         function(hid, 'hid_cmd_work_handler'),
                         extract.extract_declaration(hid, 'hid_cmd_work'))) + '\n'
production += function(hid, 'enqueue_hid_cmd') + function(hid, 'dispatch_output_report')
production += function(hid, 'set_report_cb')
production += ''.join(function(parse_args, name) for name in ('parse_args', 'parse_u64', 'parse_long_bounded'))
production += extract.console_unit(console, 'console_commands.c') + '\n'
production += extract.console_unit(console, 'console.c') + '\n'
production += '\n#endif\n'
production += '''\nstatic void receive_raw(uint8_t tracker, uint16_t sequence)
{
    struct raw_payload rx_payload = {
        .data = {ESB_RAW_IMU_TYPE, tracker, sequence >> 8, sequence, 0x55, 0x66},
        .length = 6,
        .rssi = 0xd7,
    };
    uint8_t pkt_type = rx_payload.data[0];
    do {\n''' + raw_dispatch + '''\n    } while (0);
}
#endif
'''
production += '\n#ifndef TEST_RAW_HID\n'
production += source_tail(usb, r'#[ \t]*define[ \t]+ADAFRUIT_DFU_MAGIC_SERIAL_ONLY_RESET\b')
production += function((src / 'main.c').read_text(), 'start_usb')
production += '\n#endif\n'

cases = {
    'cdc': ('raw-only', 'single-console', 'batch-console', 'raw-reopen',
            'raw-reconfigure', 'raw-delayed-reset', 'early-vbus', 'device-not-ready',
            'callback-failure', 'console-commands', 'ota-admission') + timeout_cases,
    'disabled': ('disabled',),
    'hid': ('dedicated-hid',),
    'raw-hid': timeout_cases,
}
with tempfile.TemporaryDirectory(prefix='receiver-cdc-startup-') as directory:
    temp = Path(directory)
    (temp / 'protocol.inc').write_text(protocol)
    (temp / 'raw_state.inc').write_text(raw_state)
    (temp / 'production.inc').write_text(production)
    for variant, variant_cases in cases.items():
        selected = [case for case in variant_cases if args.case is None or args.case == case]
        if not selected:
            continue
        defines = {
            'cdc': ['-DCONFIG_DATA_COLLECT'],
            'disabled': [],
            'hid': ['-DCONFIG_DATA_COLLECT', '-DCONFIG_DATA_COLLECT_HID'],
            'raw-hid': ['-DCONFIG_DATA_COLLECT', '-DCONFIG_DATA_COLLECT_HID', '-DTEST_RAW_HID'],
        }[variant]
        binary = temp / variant
        subprocess.run(shlex.split(os.environ.get('CC', 'cc')) + [
            '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter',
            '-Wno-unused-function', '-Wno-unused-variable', '-Wno-unused-but-set-variable',
            '-g', '-O1', '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
            '-fno-pie', '-no-pie', *defines, '-I', str(temp), '-I', str(src),
            str(HERE / 'cdc_startup.c'), '-o', str(binary),
        ], check=True)
        for case in selected:
            subprocess.run([str(binary), case], check=True)
