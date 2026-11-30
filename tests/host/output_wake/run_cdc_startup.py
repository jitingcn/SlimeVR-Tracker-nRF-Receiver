#!/usr/bin/env python3
"""Exercise USB startup, HID collection commands, CDC output, and console lifecycle.

Use --source-root to run the same fixture against another receiver source tree.
"""
from pathlib import Path as _RelayPath
import sys as _relay_sys
_relay_sys.path.insert(0, str(_RelayPath(__file__).resolve().parents[1] / 'harness'))
from relay_config import select_relay

import argparse
import importlib.util
import os
from pathlib import Path
import re
import shlex
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser()
timeout_cases = ('timeout-rx', 'timeout-batch-rx', 'timeout-same-single', 'timeout-same-batch',
                 'timeout-replace', 'timeout-after-commit', 'timeout-forget')
parser.add_argument('--source-root', type=Path, default=HERE.parents[2])
parser.add_argument('--case', choices=(
    'raw-only', 'single-console', 'batch-console', 'raw-reopen', 'early-vbus',
    'raw-reconfigure', 'raw-delayed-reset',
    'device-not-ready', 'callback-failure', 'disabled', 'dedicated-hid',
    'console-commands',
) + timeout_cases)
args = parser.parse_args()
src = args.source_root.resolve() / 'src'

spec = importlib.util.spec_from_file_location('c_extract', HERE.parent / 'harness/c_extract.py')
extract = importlib.util.module_from_spec(spec)
spec.loader.exec_module(extract)


def function(source, name):
    return extract.extract_block(
        source, r'^[\w \t*]+\b' + re.escape(name) + r'\s*\([^;{}]*\)\s*\{') + '\n'


def declaration(source, name):
    pattern = rf'^static[ \t]+(?:volatile[ \t]+)?(?:struct[ \t]+\w+|\w+)[ \t]+{re.escape(name)}\b[^;]*;'
    found = list(re.finditer(pattern, source, re.M))
    if len(found) != 1:
        raise ValueError(f'Expected one production declaration: {name}')
    return found[0].group()


usb = (src / 'usb.c').read_text()
console = (src / 'console.c').read_text()
collect = (src / 'data_collect.c').read_text()
collect_hid = (src / 'data_collect_hid.c').read_text()
command = (src / 'rcv_cmd.c').read_text()
hid = (src / 'hid.c').read_text()
esb = select_relay((src / 'connection/esb.c').read_text())
esb_header = (src / 'connection/esb.h').read_text()

flags = '\n'.join(re.findall(r'^#define ESB_(?:PONG_FLAG|RAW_)\w+[^\n]*', esb_header, re.M))
protocol = '#define SLIMENRF_ESB\n' + flags + '\n#include "rcv_cmd.h"\n'
console_declarations = console[console.index('#define CONSOLE_LINE_QUEUE_DEPTH'):console.index('static const char *meows')]
console_functions = console[console.index('static bool console_echo_has_data_locked(void)'):
                            console.index('static void console_thread(void)\n{')]
console_thread = function(select_relay(console, enabled=False), 'console_thread')
console_commands = ('remove', 'clear', 'collectall', 'collect')
console_parse = console_thread[console_thread.index('\t\tchar *argv[8]'):
                               console_thread.index('\t\tchar *arg2')]
console_dispatch = ' else '.join(extract.extract_block(
    console_thread, rf'\bif \(strcmp\(argv\[0\], command_{name}\) == 0\) \{{')
    for name in console_commands)
console_tokens = '\n'.join(
    re.search(rf'^[ \t]*const char command_{name}\[\] = .*;$', console_thread, re.M)[0]
    for name in console_commands)
raw_start = esb.index('/* Raw data collection packets (types 0x10-0x13)')
raw_end = esb.index('LOG_ERR("Wrong packet length:', raw_start)
raw_dispatch = esb[raw_start:raw_end]
if re.search(r'\btracker_slots\s*\[', extract._code_mask(raw_dispatch)):
    raw_state = '\n'.join(
        extract.extract_block(esb, rf'^struct {name}\s*\{{', semicolon=True)
        for name in ('packet_stats', 'tracker_slot')
    )
    raw_state += '\n' + declaration(esb, 'tracker_slots')
    raw_state += '\n#define FIXTURE_TRACKER_SLOTS\n'
else:
    raw_state = '\n'.join(declaration(esb, name) for name in
                          ('last_raw_seq', 'last_raw_valid', 'tracker_remote_command'))

production = '#if defined(TEST_RAW_HID)\n'
production += collect_hid[collect_hid.index('LOG_MODULE_REGISTER'):]
production += '\n#elif defined(CONFIG_DATA_COLLECT) && !defined(CONFIG_DATA_COLLECT_HID)\n'
production += collect[collect.index('LOG_MODULE_REGISTER'):]
production += '\n#endif\n#if defined(TEST_RAW_HID) || (defined(CONFIG_DATA_COLLECT) && !defined(CONFIG_DATA_COLLECT_HID))\n'
production += function(esb, 'esb_start_collection')
production += '\n' + '\n'.join(function(command, name) for name in (
    'rcv_cmd_collect_start', 'rcv_cmd_collect_stop', 'rcv_cmd_collect_batch_start',
    'rcv_cmd_collect_batch_stop'))
production += '\n#ifndef TEST_RAW_HID\n'
production += function(command, 'rcv_cmd_clear') + function(command, 'rcv_cmd_remove')
production += function(command, 'fill_ack') + function(command, 'rcv_cmd_process_hid')
production += '\n' + hid[hid.index('static void handle_output_report('):hid.index('static void int_in_ready_cb(')]
production += '\n' + function(hid, 'set_report_cb')
production += '\n' + console_declarations + '\n' + console_functions
production += function(console, 'strtolower') + function(console, 'parse_u8_arg')
production += function((src / 'parse_args.c').read_text(), 'parse_args')
production += ('\nstatic void console_command_line(char *line) {\n' + console_tokens +
               '\ndo {\n' + console_parse + console_dispatch + '\n} while (0);\n}\n')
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
production += '\n'.join(function(usb, name) for name in (
    'receiver_usb_set_configured', 'usbd_add_string_descriptors', 'usbd_setup',
    'receiver_usb_is_configured',
    'usb_vbus_present', 'usb_enable_device', 'usb_close_serial', 'status_cb',
    'usb_init_thread'))
production += '\n#endif\n'

cases = {
    'cdc': ('raw-only', 'single-console', 'batch-console', 'raw-reopen',
            'raw-reconfigure', 'raw-delayed-reset', 'early-vbus', 'device-not-ready',
            'callback-failure', 'console-commands') + timeout_cases,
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
