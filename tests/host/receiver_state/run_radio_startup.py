#!/usr/bin/env python3
"""Run receiver boot/scan admission against clock manager and radio leaves."""
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[2] / 'src'
sys.path.insert(0, str(HERE.parent / 'harness'))
from c_extract import esb_sources, extract_declaration, extract_define, extract_from_files, extract_function

esb = esb_sources(SRC.parent)
scan_path = SRC / 'connection/rssi_scan.c'
scan = {scan_path: scan_path.read_text()}
commands = (SRC / 'rcv_cmd.c').read_text()
admission = extract_from_files(esb, r'^enum esb_radio_startup\s*\{', semicolon=True)
admission += '\n' + '\n'.join(extract_declaration(esb, name) for name in (
    'radio_startup_state', 'radio_operation_busy', 'esb_radio_fault', 'esb_initialized'))
admission += '\n' + '\n'.join(extract_function(esb, name) for name in (
    'esb_channel_is_busy', 'radio_operation_begin', 'esb_radio_operation_begin',
    'esb_radio_collection_begin', 'esb_radio_self_ota_begin', 'esb_radio_operation_end',
    'esb_radio_quiesce', 'esb_radio_operation_stop'))
boot = '\n'.join(extract_define(esb, name) for name in (
    'HFXO_START_TIMEOUT_MS', 'ESB_MAINTENANCE_INTERVAL_MS', 'TPS_MONITOR_INTERVAL_MS'))
boot += '\n' + '\n'.join(extract_declaration(esb, name) for name in (
    'clocks_start_sem', 'clocks_start_client', 'clocks_start_result'))
boot += '\n' + '\n'.join(extract_function(esb, name) for name in (
    'clocks_start_complete', 'clocks_start', 'esb_startup', 'esb_maintenance', 'esb_thread'))
scan_defines = '\n'.join(extract_define(scan, name) for name in (
    'RSSI_SCAN_FIRST_CHANNEL', 'RSSI_SCAN_LAST_CHANNEL', 'RSSI_SCAN_SAMPLES_PER_CH',
    'RSSI_SCAN_SWEEPS', 'RSSI_SCAN_INTER_SWEEP_MS', 'RSSI_SAMPLE_MAX'))
scan_body = '\n'.join((
    extract_function(esb, 'esb_rf_channel_resolve'),
    extract_function(scan, 'get_current_effective_channel'),
    extract_function(scan, 'better_channel'),
    extract_declaration(scan, 'scan_results'),
    extract_function(scan, 'rssi_scan_run_and_print'),
))
hid = (SRC / 'rcv_hid_cmd.h').read_text()
statuses = '\n'.join(extract_define(hid, name) for name in ('RCV_HID_ST_EBUSY', 'RCV_HID_ST_STARTED'))
control = '\n'.join(extract_function(commands, name) for name in (
    'rssi_scan_work_handler', 'rcv_cmd_rssi_scan'))
fixture = (HERE / 'radio_startup_fixture.c').read_text()
fixture = fixture.replace('/* ADMISSION */', admission)
fixture = fixture.replace('/* BOOT */', boot)
fixture = fixture.replace('/* SCAN */', '\n'.join((scan_defines, scan_body, statuses, control)))
with tempfile.TemporaryDirectory(prefix='receiver-radio-startup-') as directory:
    temporary = Path(directory)
    source = temporary / 'startup.c'
    source.write_text(fixture)
    binary = temporary / 'startup'
    subprocess.run(shlex.split(os.environ.get('CC', 'cc')) + [
        '-std=c11', '-Wall', '-Wextra', '-Werror', '-g',
        '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
        str(source), '-o', str(binary),
    ], check=True)
    subprocess.run([str(binary)], check=True, timeout=10)
