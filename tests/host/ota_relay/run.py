#!/usr/bin/env python3
from pathlib import Path as _RelayPath
import sys as _relay_sys
_relay_sys.path.insert(0, str(_RelayPath(__file__).resolve().parents[1] / 'harness'))
from relay_config import select_relay

import argparse
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

parser = argparse.ArgumentParser()
parser.add_argument('--source-root', type=Path, default=Path(__file__).resolve().parents[3])
parser.add_argument('--fw-info', nargs='?', const='-', metavar='TRACKER_PACKET',
                    help='only replay FW_INFO; emit six receiver then six tracker HID reports to stdout')
parser.add_argument('--expect-unsafe', action='store_true',
                    help='replay the mixed-command ACK against an unsynchronized source')
args = parser.parse_args()
source_root = args.source_root.resolve()
source_path = source_root / 'src/esb_ota.c'
fixture = Path(__file__).with_name('fixture.c')

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'harness'))
from c_extract import extract_block

radio_source = select_relay((source_root / 'src/connection/esb.c').read_text())
begin_name = ('esb_radio_tracker_ota_begin' if 'int esb_radio_tracker_ota_begin(' in radio_source
              else 'esb_radio_operation_begin')
radio_functions = '\n\n'.join(
    extract_block(radio_source, r'^[\w \t*]+\b' + re.escape(name) +
                  r'\s*\([^;{}]*\)\s*\{')
    for name in ('radio_operation_begin', begin_name,
                 'esb_radio_operation_end')
)
radio_functions = radio_functions.replace(f'int {begin_name}(', 'int esb_radio_tracker_ota_begin(')
radio_startup = extract_block(radio_source, r"^enum esb_radio_startup \{", semicolon=True)
radio_functions = (radio_startup + "\nstatic atomic_t radio_startup_state = ESB_RADIO_READY;\n\n"
                   + radio_functions)

# The second build inserts scheduling points after scalar command stores.
# The first build includes the original source directly without instrumentation.
assignment = re.compile(
    r'(?m)^(?P<indent>[ \t]*)'
    r'(?P<lhs>[A-Za-z_]\w*(?:(?:->|\.)[A-Za-z_]\w*|\[[^\]\n]+\])*'
    r'(?:->|\.)pending_cmd_(?:type|begin_crc|set_ticks|send_count))'
    r'[ \t]*(?P<op>(?:=(?!=)|\+=|-=)[^;\n]*|\+\+|--);'
)

def add_store_point(match):
    lhs = match['lhs']
    return (f"{match['indent']}do {{ {lhs} {match['op']}; "
            f"test_after_store(&({lhs})); }} while (0);")

with tempfile.TemporaryDirectory(prefix='receiver-ota-relay-') as directory:
    root = Path(directory)
    radio_path = root / 'radio_admission.c'
    radio_path.write_text(radio_functions)
    if not args.expect_unsafe:
        receiver = (source_root / 'src/receiver_ota.c').read_text()
        info = extract_block(receiver, r'^static void rcv_ota_send_fw_info\(void\)\s*\{')
        # Model the absolute linker symbol on hosts with 64-bit pointers.
        info = info.replace('extern char _flash_used[];', 'const uint32_t _flash_used = 0x12345;')
        (root / 'receiver_info.inc').write_text(info)
        cdc = (source_root / 'src/data_collect.c').read_text()
        (root / 'cdc_owner.inc').write_text('\n\n'.join(
            extract_block(cdc, rf'^(?:bool|void) data_collect_ota_{name}\([^)]*\)\s*\{{')
            for name in ('claim', 'release')
        ))
    for name in ('esb.h', 'zephyr/kernel.h', 'zephyr/sys/byteorder.h',
                 'zephyr/sys/crc.h', 'zephyr/logging/log.h', 'zephyr/toolchain.h'):
        stub = root / name
        stub.parent.mkdir(parents=True, exist_ok=True)
        stub.write_text('/* Host declarations are in fixture.c. */\n')
    if args.expect_unsafe:
        builds = [('expected-unsafe', source_path, 0, True)]
    else:
        instrumented, count = assignment.subn(add_store_point, source_path.read_text())
        if count < 4:
            raise RuntimeError(f'Only {count} command metadata stores were instrumented')
        instrumented_path = root / 'esb_ota_instrumented.c'
        instrumented_path.write_text(instrumented)
        builds = [('production', source_path, 0, True),
                  ('store-instrumented', instrumented_path, 1, True),
                  ('hid', source_path, 0, True),
                  ('native', source_path, 0, False),
                  ('ram-engine', source_path, 0, False)]
    if args.fw_info is not None:
        builds = builds[:1]
    for name, source, enabled, relay in builds:
        executable = root / name
        subprocess.run(shlex.split(os.environ.get('CC', 'cc')) + [
            *(['-DCONFIG_RELAY=1', '-DCONFIG_DATA_COLLECT=1'] if relay else []),
            *(['-DCONFIG_DATA_COLLECT_HID=1'] if name == 'hid' else []),
            *(['-DCONFIG_RECEIVER_OTA_RAM_ENGINE=1'] if name == 'ram-engine' else []),
            '-std=c11', '-O0', '-g', '-Wall', '-Wextra',
            '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
            '-I', str(root), '-I', str(source_root / 'src'),
            f'-DRELAY_SOURCE="{source}"', f'-DINSTRUMENTED={enabled}',
            f'-DRADIO_SOURCE="{radio_path}"',
            f'-DEXPECT_UNSAFE={int(args.expect_unsafe)}',
            str(fixture), '-o', str(executable),
        ], check=True)
        if args.fw_info is not None:
            subprocess.run([str(executable), 'fw-info', args.fw_info], check=True, timeout=10)
        else:
            subprocess.run([str(executable)] + ([] if relay else ['native-handshake']),
                           check=True, timeout=60)
