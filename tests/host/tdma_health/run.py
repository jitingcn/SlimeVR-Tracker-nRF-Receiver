#!/usr/bin/env python3
"""Exercise source-extracted receiver HEALTH output with diagnostics on and off.

Time, IRQ locking, HID counters, SDK radio diagnostics and logging are modeled.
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
from c_extract import esb_sources, extract_declaration, extract_define, extract_function, extract_struct

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--source', type=Path, default=ROOT)
args = parser.parse_args()
source = esb_sources(args.source, relay=True)
console = (ROOT / 'src/console.c').read_text()
header = (ROOT / 'src/connection/esb.h').read_text()


def unique(pattern, text):
    matches = list(re.finditer(pattern, text, re.MULTILINE))
    if len(matches) != 1:
        raise ValueError(f'Expected one source match for {pattern}, got {len(matches)}')
    return matches[0].group(0)


health = '\n'.join(extract_function(source, name) for name in (
    'receiver_phase_percentile', 'receiver_rssi_percentile', 'esb_print_health_snapshot',
))
export = unique(
    r'^#if defined\(CONFIG_TDMA_DIAGNOSTICS\)\n'
    r'void esb_print_health_snapshot\(void\);\n#endif', header)
command = unique(
    r'^#if defined\(CONFIG_TDMA_DIAGNOSTICS\)\n'
    r'\s*esb_print_health_snapshot\(\);\n#else\n'
    r'\s*printk\("health requires CONFIG_TDMA_DIAGNOSTICS=y\\n"\);\n#endif', console)
constants = '\n'.join(extract_define(source, name) for name in (
    'RX_PHASE_MIN_TICKS', 'RX_PHASE_BUCKETS', 'RX_RSSI_MAX_DBM', 'RX_RSSI_BUCKETS',
    'TDMA_CAP_LEVEL_MAX', 'PING_TIMEOUT_MS'))
fixture = (HERE / 'fixture.c').read_text()
fixture = fixture.replace('/* PRODUCTION TYPES */', '\n'.join((
    f'#include "{ROOT / "src/connection/relay_coord.h"}"',
    constants,
    extract_declaration(source, 'tdma_cap_ladder'),
    extract_struct(source, 'packet_stats'),
    extract_struct(source, 'tracker_slot'),
    extract_declaration(source, 'tracker_slots'),
    extract_struct(source, 'tdma_stats'),
    extract_struct(source, 'tracker_diag'),
    extract_declaration(source, 'tracker_diags'),
    extract_declaration(source, 'tdma_loss_last_permille'),
    extract_declaration(source, 'tdma_last_loss_step_ms'),
)))
fixture = fixture.replace('/* PRODUCTION HEALTH EXPORT */', export)
rates = extract_function(source, 'esb_print_tracker_stats', optional=True)
if rates:
    fixture = fixture.replace('print_tracker_stats(1);', 'esb_print_tracker_stats(1, &tracker_slots[1].stats);')
else:
    rates = extract_function(source, 'print_tracker_stats')
fixture = fixture.replace('/* PRODUCTION HEALTH */', '\n'.join((
    '#if defined(CONFIG_TDMA_DIAGNOSTICS)', health, rates, '#endif',
)))
fixture = fixture.replace('/* PRODUCTION HEALTH COMMAND */', command)

with tempfile.TemporaryDirectory(prefix='receiver-tdma-health-') as directory:
    directory = Path(directory)
    generated = directory / 'fixture.c'
    generated.write_text(fixture)
    compiler = shlex.split(os.environ.get('CC', 'cc'))
    for enabled in (False, True):
        executable = directory / ('health-on' if enabled else 'health-off')
        subprocess.run(compiler + [
            '-std=c11', '-g', '-O1', '-Wall', '-Wextra', '-Werror',
            '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
            '-fno-pie', '-no-pie',
        ] + (['-DCONFIG_TDMA_DIAGNOSTICS=1'] if enabled else []) + [
            str(generated), '-o', str(executable),
        ], check=True)
        subprocess.run([str(executable)], check=True, timeout=20)
