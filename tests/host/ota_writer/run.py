#!/usr/bin/env python3
"""Exercise production OTA logic with pthread leaves and modeled NVMC/USB.

Modeled semaphore and join failures return immediately. They do not measure
Zephyr wait durations, scheduling latency, or actual join behavior.
"""
import argparse
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'harness'))
from c_extract import esb_sources, extract_from_files, extract_function

CASES = [
    'begin_timeout', 'abort_timeout', 'verify_timeout', 'complete',
    'activation_error', 'abort', 'data_payload', 'crc_settings_first',
    'crc_settings_later', 'crc_settings_ok', 'crc_settings_mismatch', 'crc_settings_read_error',
    'verify_enqueue_error',
    'activate_enqueue_error', 'admission_complete', 'admission_error',
    'activation_eligibility', 'slot_boundary', 'slot_reuse_crc',
    'raw_stop_admission', 'acl_admission', 'wdt_reload',
    'replacement', 'idle_dispatch', 'idle_join_timeout',
    'slot_tail_short', 'slot_tail_padded', 'slot_exact_page', 'slot_blocked',
    'slot_queue_failure', 'slot_queue_timeout', 'slot_erase_failure', 'slot_write_failure',
    'slot_abort_partial', 'slot_join_timeout', 'slot_immediate',
    'slot_verify_fifo', 'bl_writer_ok', 'bl_writer_reject',
]
RAM_CASES = [
    'ram_acl', 'ram_settings_ok', 'ram_settings_erase_error',
    'ram_app_program_error', 'ram_settings_program_error',
    'ram_bl_ok', 'ram_bl_reject',
]
CASES += ['mcuboot_offset', *RAM_CASES]


def without_includes(source):
    return re.sub(r'^#include[^\n]*\n', '', source, flags=re.M)


def with_nvmc_model(source):
    # Relocate absolute flash pointers. Replace only the NVMC erase/program
    # stores; the production loops, order, CRC and reset logic still execute.
    source = re.sub(
        r'(\((?:const )?volatile uint(?:8|32)_t \*\))\s*'
        r'((?:addr|settings_addr)\b|\((?:src_addr|dst_addr) \+ offset\)|\(ctx->base \+ PAGE_SIZE\))',
        r'\1(flash_memory + \2)', source,
    )
    source = source.replace('NRF_NVMC->ERASEPAGE = addr;', 'model_erase(addr);')
    return re.sub(r'dst\[(\w+)\] = (word|(?:words|settings)\[\w+\]);',
                  r'model_program(dst + \1, \2);', source)


parser = argparse.ArgumentParser()
parser.add_argument('--source-root', type=Path, default=Path(__file__).resolve().parents[3])
parser.add_argument('--case', action='append', choices=CASES)
args = parser.parse_args()
src = args.source_root / 'src'
copy_header = without_includes((src / 'receiver_ota_copy.h').read_text())
bl_header = without_includes((src / 'receiver_ota_bl.h').read_text())
bl_source = '#define RCV_OTA_BL_HOST_TEST 1\n' + without_includes((src / 'receiver_ota_bl.c').read_text())
workspace_header = without_includes((src / 'ota_workspace.h').read_text())
radio = esb_sources(args.source_root)
radio_admission = '\n'.join([
    extract_from_files(radio, r'^enum esb_radio_startup\s*\{', semicolon=True),
    'static atomic_t radio_startup_state = ESB_RADIO_READY;',
    *(extract_function(radio, name) for name in (
        'radio_operation_begin', 'esb_radio_tracker_ota_begin',
        'esb_radio_self_ota_begin', 'esb_radio_operation_end')),
])
receiver = without_includes((src / 'receiver_ota.c').read_text())
receiver = receiver.replace('memset(&rcv_ota, 0, sizeof(rcv_ota));',
                            'memset(&rcv_ota, 0, sizeof(rcv_ota)); if (reset_hook) reset_hook();')
receiver = receiver.replace(extract_function(receiver, 'rcv_ota_send_fw_info'),
                            'static void rcv_ota_send_fw_info(void) {}')
receiver = receiver.replace(
    'static void rcv_ota_send_status(void)\n{',
    'static void rcv_ota_send_status(void)\n{\n\tif (status_entry_hook) status_entry_hook();',
)
copy_source = with_nvmc_model(without_includes((src / 'receiver_ota_copy.c').read_text()))
scenario_dir = Path(__file__).parent
model = (scenario_dir / 'nvmc_model.inc').read_text()
bl_model = (scenario_dir / 'bl_model.inc').read_text()
prelude, tests = (scenario_dir / 'fixture.c').read_text().replace('/* NVMC_MODEL */', model).split(
    '/* PRODUCTION_SOURCE */'
)
cases_source = '\n'.join(
    (scenario_dir / filename).read_text()
    for filename in ('data_payload_cases.c', 'slot_cases.c')
)
tests = tests.replace('int main(', cases_source + '\nint main(', 1)
tests = tests.replace('/* CRC_SETTINGS_CASES */', (scenario_dir / 'crc_settings_cases.c').read_text())
cases = args.case or CASES
protocol = (src / 'esb_ota.h').read_text()
constants = '\n'.join(re.findall(r'^#define (?:OTA_|HID_OTA_)[^\n]+', protocol, re.M))


def run_cases(root, code, cases, *, mcuboot=False, uf2=False, nrf52833=False):
    if not cases:
        return
    executable = root / 'probe'
    (root / 'probe.c').write_text(code)
    subprocess.run(shlex.split(os.environ.get('CC', 'cc')) + [
        '-std=gnu11', '-O1', '-g', '-pthread', '-no-pie', '-Wl,--defsym,_flash_used=4096',
        f'-DTEST_MCUBOOT={int(mcuboot)}', f'-DTEST_UF2={int(uf2)}', f'-DTEST_52833={int(nrf52833)}',
        str(root / 'probe.c'), '-o', str(executable),
    ], check=True)
    for case in cases:
        subprocess.run([str(executable), case], check=True, timeout=20)


def writer_case(case, mcuboot, uf2, nrf52833):
    if case in RAM_CASES:
        return False
    if case == 'mcuboot_offset':
        return mcuboot
    if case.startswith('crc_settings_') or case.startswith('bl_writer_'):
        return uf2
    if nrf52833:
        return uf2 and case in ('acl_admission', 'bl_writer_ok', 'bl_writer_reject')
    if mcuboot and case == 'slot_erase_failure':
        return False
    return mcuboot or case not in ('complete', 'activation_error', 'admission_complete', 'admission_error')


def ram_probe_source():
    ram_header = without_includes((src / 'receiver_ota_ram.h').read_text())
    engine = without_includes((src / 'receiver_ota_ram.c').read_text())
    ram_receiver = receiver.replace(extract_function(receiver, 'rcv_ota_find_hid_endpoints'), '''
static unsigned endpoint_checks;
static bool rcv_ota_find_hid_endpoints(uint8_t *in, uint8_t *out)
{
    endpoint_checks++;
    *in = 1;
    *out = 2;
    return true;
}''')
    # Keep the flash/protocol code and model only USB transport, timing and the ARM launcher.
    engine = '\n'.join([
        engine[:engine.index('static inline __attribute__((always_inline)) uint32_t cycles')],
        extract_function(engine, 'wdt_feed'),
        extract_function(engine, 'engine_reset'),
        engine[engine.index('static OTA_RAM_TEXT void nvmc_wait'):engine.index('/* ── USB')],
        '''
static void send_status(struct engine_ctx *ctx, uint8_t code) { last_status[2] = code; }
static void wait_in_consumed(struct engine_ctx *ctx, uint32_t timeout) {}
static void delay_cycles(uint32_t n) {}
''',
        engine[engine.index('static OTA_RAM_TEXT void fail'):engine.index('static OTA_RAM_TEXT void handle_report')],
    ])
    common = prelude[:prelude.index('struct k_sem {')]
    ram = (scenario_dir / 'ram_cases.inc').read_text().replace('/* NVMC_MODEL */', model)
    return common + ram.replace('/* PRODUCTION_SOURCE */', '\n'.join([
        constants, radio_admission, copy_header, bl_header, bl_source, bl_model,
        workspace_header, 'union ota_workspace ota_workspace;', ram_header,
        ram_receiver, with_nvmc_model(engine).replace('flash_erase', 'ram_engine_flash_erase'),
    ]))


with tempfile.TemporaryDirectory(prefix='receiver-ota-writer-') as directory:
    root = Path(directory)
    writer_source = '\n'.join([prelude, constants, radio_admission, copy_header, bl_header,
                               bl_source, bl_model, workspace_header,
                               'union ota_workspace ota_workspace;', receiver, copy_source, tests])
    for mcuboot, uf2, nrf52833 in ((0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 0, 1), (0, 1, 1)):
        selected = [case for case in cases if writer_case(case, mcuboot, uf2, nrf52833)]
        run_cases(root, writer_source, selected, mcuboot=mcuboot, uf2=uf2, nrf52833=nrf52833)
    ram_cases = [case for case in cases if case in RAM_CASES]
    if ram_cases:
        source = ram_probe_source()
        for nrf52833 in (0, 1):
            run_cases(root, source, ram_cases, uf2=True, nrf52833=nrf52833)
