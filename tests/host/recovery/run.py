#!/usr/bin/env python3
"""Run verbatim receiver recovery paths with register/RTOS leaves modeled."""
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
parser = argparse.ArgumentParser()
parser.add_argument('--source-root', type=Path, default=ROOT)
parser.add_argument('--autoconf', type=Path,
                    help='Use a real generated Zephyr autoconf.h instead of synthetic configs')
parser.add_argument('--config-context', choices=('UF2', 'LEGACY', 'MCUBOOT'),
                    default='UF2', help='Expected behavior of --autoconf target')
args = parser.parse_args()
sys.path.insert(0, str(HERE.parent / 'harness'))
from c_extract import extract_block


def function(source, name):
    return extract_block(source, r'^[\w \t*]+\b' + re.escape(name) +
                         r'\s*\([^;{}]*\)\s*\{') + '\n'


system = (args.source_root / 'src/system/system.c').read_text()
main = (args.source_root / 'src/main.c').read_text()
header = (args.source_root / 'src/system/system.h').read_text()
esb = (args.source_root / 'src/connection/esb.c').read_text()
esb_header = (args.source_root / 'src/connection/esb.h').read_text()
constants = '\n'.join(re.findall(r'^#define (?:ADAFRUIT_\w+|DFU_EXISTS) .+$', header + '\n' + system, re.M))
production = constants + '\nstatic uint32_t boot_reset_reason;\n'
production += '#if ADAFRUIT_RECOVERY_ENABLED\n'
production += re.search(r'^static bool bootloader_supports_recovery;\nstatic uint32_t bootloader_uf2_version;',
                        system, re.M).group(0)
production += '\n#endif\n'
production += re.search(r'^struct sys_fatal_record \{.*?^\};', header, re.M | re.S).group(0) + '\n'
production += '#define __noinit\n' + re.search(
    r'^static __noinit struct sys_fatal_record fatal_record;\n#define FATAL_RECORD_MAGIC .*$', system, re.M).group(0) + '\n'
production += re.search(r'^#define BUTTON_SEQUENCE_MS\b.*?(?=^bool button_held_from_init;)',
                        system, re.M | re.S).group(0)
production += re.search(r'^#define REMOTE_COMMAND_ACTIVE_SCAN_MS .+$', esb, re.M).group(0) + '\n'
production += '\n'.join(re.findall(
    r'^#define ESB_(?:PONG_FLAG_(?:SHUTDOWN|SET_CHANNEL|CLEAR_CHANNEL|WOM_CONTROL)'
    r'|PING_FLAG_WOM_(?:RESULT|ERROR)) .+$', esb_header, re.M)) + '\n'
production += '\n'.join(function(esb, name) for name in (
    'esb_send_remote_command_all_tx', 'esb_send_remote_command_all'))
production += function(esb_header, 'esb_request_all_shutdown')
production += '\n'.join(function(system, name) for name in (
    'sys_reset_reason_init', 'sys_uf2_version', 'sys_print_bootloader',
    'sys_mark_boot_success', 'sys_skip_dfu_marker',
    'fatal_check', 'sys_last_fatal', 'k_sys_fatal_error_handler',
    'button_pressed', 'sys_button_init', 'button_thread'))
production += function(main, 'boot_confirm_after_healthy_uptime')
production += '#define main receiver_main\n' + function(main, 'main') + '#undef main\n'
with tempfile.TemporaryDirectory(prefix='receiver-recovery-') as directory:
    tmp = Path(directory)
    (tmp / 'production.inc').write_text(production)
    contexts = (args.config_context,) if args.autoconf else ('UF2', 'LEGACY', 'MCUBOOT')
    for context in contexts:
        binary = tmp / context
        command = shlex.split(os.environ.get('CC', 'cc')) + [
            '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function', '-Wno-unused-parameter',
            '-fsanitize=undefined', '-fno-sanitize-recover=all',
            '-DTEST_' + context, '-I', str(tmp), str(HERE / 'test_recovery.c'),
            '-o', str(binary)]
        if args.autoconf:
            command += ['-DTEST_GENERATED_CONFIG', '-include', str(args.autoconf.resolve())]
        subprocess.run(command, check=True)
        subprocess.run([str(binary)], check=True)
