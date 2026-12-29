#!/usr/bin/env python3
"""Run actual receiver event code; --wire-input emits actual client parser JSONL.

Replay input contains one hexadecimal ESB packet per line. @1234 advances the
absolute monotonic clock to 1234ms and processes timers. Blank/comment lines are
ignored. Without @ directives packet lines advance the clock 100ms; after the
first @ directive the input owns the clock until the next directive.
An exclamation-mark line starts a new subscription and requests fresh snapshots.
"""

import argparse
from collections import defaultdict, deque
import importlib.util
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile
import types

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'harness'))
from c_extract import esb_sources, extract_declaration, extract_define, extract_function, extract_struct
from relay_support import relay_declarations, relay_helpers

CASES = ('golden', 'decoder', 'timeout', 'storage', 'nonce', 'sequence',
         'long-heartbeat', 'subscriptions', 'rest', 'independent', 'pairing',
         'rest-long-sequence', 'rest-delivery-retry', 'json-rest', 'composite',
         'power-timeout', 'power-cancel', 'power-reanchor', 'power-expiry',
         'power-activity', 'power-new-operation', 'power-boot', 'power-clear',
         'power-reset', 'json-power', 'power-long-sequence', 'power-long-reanchor',
         'relay-power-basic', 'relay-power-ordering', 'relay-power-activity',
         'relay-power-identity', 'relay-power-expiry', 'relay-power-wrap',
         'relay-power-ingress-time', 'relay-power-reanchor', 'relay-power-validation', 'relay-policy-wom',
         'relay-policy-outage', 'relay-policy-partial', 'relay-policy-cancel',
         'relay-policy-query', 'relay-policy-repair')

KERNEL = r'''
#ifndef HOST_KERNEL_H
#define HOST_KERNEL_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
extern uint32_t host_now;
static inline uint32_t k_uptime_get_32(void) { return host_now; }
static inline int64_t k_uptime_get(void) { return host_now; }
static inline int64_t k_uptime_ticks(void) { return (int64_t)host_now * 32768 / 1000; }
static inline uint32_t k_ms_to_ticks_ceil32(uint32_t ms) { return (uint32_t)(((uint64_t)ms * 32768 + 999) / 1000); }
static inline uint32_t k_ticks_to_ms_ceil32(uint32_t ticks) { return (uint32_t)(((uint64_t)ticks * 1000 + 32767) / 32768); }
struct k_spinlock { int unused; };
typedef unsigned int k_spinlock_key_t;
static inline k_spinlock_key_t k_spin_lock(struct k_spinlock *s) { (void)s; return 0; }
static inline void k_spin_unlock(struct k_spinlock *s, k_spinlock_key_t key) { (void)s; (void)key; }
#define K_NO_WAIT 0
#define K_MSEC(ms) (ms)
#define ARRAY_SIZE(a) (sizeof(a)/sizeof((a)[0]))
#define MIN(a,b) ((a)<(b)?(a):(b))
#define MAX(a,b) ((a)>(b)?(a):(b))
#define BIT(n) (1U<<(n))
#define ARG_UNUSED(a) ((void)(a))
#define BUILD_ASSERT(c,...) _Static_assert(c, #c)
struct k_msgq { unsigned char *buffer; size_t item_size, capacity, read, count; };
#define __noinit
#define __aligned(n)
#define STRUCT_SECTION_ITERABLE(type, name) struct type name
#define Z_MSGQ_INITIALIZER(name, buf, size, num) \
    { .buffer=(unsigned char *)(buf), .item_size=(size), .capacity=(num) }
static inline int k_msgq_put(struct k_msgq *q,const void *item,int timeout) {
    (void)timeout;
    if(q->count==q->capacity) return -ENOMSG;
    memcpy(q->buffer+((q->read+q->count)%q->capacity)*q->item_size,item,q->item_size);
    q->count++; return 0;
}
static inline int k_msgq_get(struct k_msgq *q,void *item,int timeout) {
    (void)timeout;
    if(!q->count) return -ENOMSG;
    memcpy(item,q->buffer+q->read*q->item_size,q->item_size);
    q->read=(q->read+1)%q->capacity; q->count--; return 0;
}
static inline void k_msgq_purge(struct k_msgq *q) { q->read=q->count=0; }
#endif
'''
LOGGING = '''#include <stdarg.h>
#define LOG_MODULE_REGISTER(...)
static inline void host_log(const char *format, ...) { (void)format; }
#define LOG_INF(...) host_log(__VA_ARGS__)
#define LOG_WRN(...) host_log(__VA_ARGS__)
#define LOG_ERR(...) host_log(__VA_ARGS__)
#define LOG_DBG(...) host_log(__VA_ARGS__)
'''
def load_client(root):
    # Only the external USB transport dependency is stubbed. Parser and pump
    # are imported intact, and the mixed-report test supplies device.read().
    sys.path.insert(0, str(root / 'scripts'))
    sys.modules.setdefault('hid', types.ModuleType('hid'))
    spec = importlib.util.spec_from_file_location('event_test_hid_cmd', root / 'scripts/hid_cmd.py')
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def parser_cases(client, record):
    parsed = client.decode_tracker_event(record, 1234)
    assert parsed == {
        'source': 'tracker', 'snapshot': False, 'origin': 'user', 'tracker_id': 2,
        'boot_id': 0x12345678, 'operation_id': 0x2345, 'event_seq': 0x3456,
        'kind': 'IMU_ZRO', 'event': 'BEGIN', 'phase': 'COLLECT',
        'outcome': 'NONE', 'detail': 0, 'received_monotonic_ms': 1234,
    }
    ack = bytes((251, 7, 224, 0)) + bytes(range(12))
    pose = bytes((1, 2)) + bytes(14)
    report = record + ack + pose + record
    instance = client.HidCmdClient.__new__(client.HidCmdClient)
    class Device:
        def read(self, size, timeout):
            assert size == 64
            return report
    instance.dev = Device()
    instance.events = deque()
    instance.acks = defaultdict(deque)
    assert instance.pump(0)
    assert len(instance.events) == 2
    assert instance.acks[(7,224)].popleft() == (0, bytes(range(12)))
    assert [e['event_seq'] for e in instance.events] == [0x3456,0x3456]
    for length in (0,1,15,17):
        assert client.decode_tracker_event(record[:length] if length<16 else record+b'\0') is None
    assert client.decode_tracker_event(ack) is None
    def decoded_event(event, outcome, operation=42, source=225):
        wire=bytearray(record)
        wire[2]=source
        wire[3]=event | (outcome<<4)
        wire[11:13]=operation.to_bytes(2,'little')
        return client.decode_tracker_event(bytes(wire),1234)
    watch=client.CalibrationWatch(2,1,1000)
    assert watch.observe(decoded_event(4,1,41)) is None
    assert watch.observe(decoded_event(1,0)) is None
    assert watch.observe(decoded_event(4,5,source=226)) is None
    assert watch.observe(decoded_event(4,1))==0
    rejected=client.CalibrationWatch(2,1,1000)
    assert rejected.observe(decoded_event(5,2))==1
    assert rejected.observe(decoded_event(4,1,41))==1
    print('PASS python-golden-and-mixed-report')


def cache_cases(*binaries):
    def packet(seq, operation, event=2, kind=1, phase=4, detail=0, nonce=1):
        return bytes((0xe0, 2, 1, event, nonce, 0, 0, 0, seq, 0, operation, 0,
                      kind, phase, detail, 0x43, 0x45)).hex()

    def hid(ms, wire, opcode=225):
        return f'{ms} fb00{opcode:02x}{wire[6:8]}02{wire[8:30]}'

    def replay(name, lines, expected):
        for binary in binaries:
            result = subprocess.run([str(binary), 'replay'], input='\n'.join(lines) + '\n',
                                    text=True, stdout=subprocess.PIPE, check=True)
            actual = result.stdout.splitlines()
            assert actual == expected, (name, binary.name, actual, expected)
        print('PASS ' + name)

    rest = packet(1, 0, 6, 0x20, 1)
    older = packet(2, 0, 6, 0x20, 1)
    latest = packet(3, 0, 6, 0x20, 0)
    replay('rest-replacement', [rest, latest, older, latest, '!', '@500', '!', '@600'],
           [hid(0, rest), hid(100, latest), hid(400, latest, 226), hid(500, latest, 226)])

    starts = [packet(i, i) for i in range(1, 9)]
    events = starts + [packet(9, 5, 0x14), packet(10, 9)]
    heartbeat = starts[0]
    newest = packet(11, 10)
    retained = [(10200, 3, 3), (10300, 4, 4), (10500, 6, 6), (10600, 7, 7),
                (10700, 8, 8), (10900, 10, 9), (11000, 1, 1), (11100, 11, 10)]
    replay('operation-replacement',
           events + [heartbeat, newest] + [f'@{ms}' for ms in range(10000, 11201, 100)],
           [hid(i * 100, wire) for i, wire in enumerate(events)] + [hid(1100, newest)] +
           [hid(ms, packet(seq, op, 0x54, detail=30), 226) for ms, seq, op in retained])

    fusion = packet(2, 0, 6, 0x21, 1, 1)
    begin = packet(3, 7)
    reboot = packet(1, 7, nonce=2)
    replay('nonce-cache-reset', [rest, fusion, begin, reboot, older, '!', '@10300'],
           [hid(0, rest), hid(100, fusion), hid(200, begin),
            hid(300, packet(3, 7, 0x54, detail=31), 226),
            hid(300, packet(1, 0, 0x56, 0x20, 2), 226),
            hid(300, packet(2, 0, 0x56, 0x21, 2, 1), 226),
            hid(300, reboot), hid(10300, packet(1, 7, 0x54, detail=30, nonce=2), 226)])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-root', type=Path,
                        default=Path(os.environ.get('SOURCE_ROOT', Path(__file__).resolve().parents[3])))
    parser.add_argument('--case', action='append', choices=CASES)
    parser.add_argument('--wire-input', type=Path)
    parser.add_argument('--diagnostics', choices=['off', 'on'], help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.diagnostics is None:
        outputs = []
        for diagnostics in ('off', 'on'):
            completed = subprocess.run(
                [sys.executable, *sys.argv, '--diagnostics', diagnostics],
                text=True, capture_output=True)
            if completed.returncode:
                sys.stderr.write(completed.stderr)
                raise subprocess.CalledProcessError(completed.returncode, completed.args)
            outputs.append(completed.stdout)
        assert outputs[0] == outputs[1], 'diagnostics changed protocol/event output'
        sys.stdout.write(outputs[0])
        return
    root = args.source_root.resolve()
    client = load_client(root)
    with tempfile.TemporaryDirectory(prefix='receiver-events-') as directory:
        path = Path(directory)
        (path/'zephyr/logging').mkdir(parents=True)
        (path/'zephyr/sys').mkdir()
        (path/'zephyr/kernel.h').write_text(KERNEL)
        (path/'zephyr/logging/log.h').write_text(LOGGING)
        (path/'zephyr/sys/util.h').write_text('#include <zephyr/kernel.h>\n')
        raw = esb_sources(root)
        esb = esb_sources(root, relay=True)
        native = esb_sources(root, relay=False)
        extract_spec = importlib.util.spec_from_file_location(
            'tdma_loss_extract', Path(__file__).resolve().parent.parent / 'tdma_loss/run.py')
        extract = importlib.util.module_from_spec(extract_spec)
        extract_spec.loader.exec_module(extract)
        header = (root/'src/connection/esb.h').read_text()
        declarations = '\n'.join((
            extract_define(header, 'ESB_PONG_FLAG_WOM_CONTROL'),
            '#if defined(CONFIG_RELAY)',
            extract.layout_declarations(esb, relay=True),
            relay_declarations(esb),
            '#else',
            extract.layout_declarations(native, relay=False),
            '#endif',
        ))
        clear = extract_function(raw, 'esb_clear')
        if 'stop_pairing_locked(' in clear:
            declarations += '\n' + '\n'.join(extract_declaration(esb, name) for name in (
                'pairing_start_time', 'pairing_target_count', 'pairing_initial_count',
                'pairing_target_reached_time', 'pairing_new_devices_blocked'))
            clear = '\n'.join((extract_function(esb, 'reset_pairing_locked'),
                               extract_function(esb, 'stop_pairing_locked'), clear))
        (path/'esb_membership_declarations.inc').write_text(declarations)
        membership = '\n'.join(extract_function(esb, name) for name in (
            'tdma_loss_reset_windows', 'tdma_pack_config', 'esb_relay_ota_held_locked', 'relay_layout_stageable', 'relay_roster_eligible',
            'relay_query_can_resume', 'relay_query_update_locked', 'tdma_shadow_observe',
            'tdma_admissible_mask', 'tdma_shadow_forget_tracker', 'tdma_shadow_merge_locked',
            'tdma_slot_ticks_for', 'tdma_staged_pong_mask', 'tdma_defer_wom_locked',
            'tdma_staging_supported_locked', 'tdma_apply_locked',
            'tdma_apply_finish', 'relay_auto_ladder_paused', 'esb_loss_operations_idle',
            'relay_force_entry_allowed', 'tdma_recalculate', 'relay_auto_policy_update',
            'relay_query_capture_locked', 'relay_query_begin'))
        lengths = extract_function(esb, 'composite_body_length')
        composite = ('#if !defined(CONFIG_RELAY)\n' +
                     extract_function(native, 'esb_forward_tracker_packet') + '\n#endif\n' +
                     extract_struct(raw, 'composite_result') + '\n' +
                     '\n'.join(extract_function(raw, name) for name in (
                         'composite_validate', 'esb_execute_composite', 'esb_receive_composite')))
        native_membership = '\n'.join(extract_function(native, name) for name in (
            'tdma_loss_reset_windows', 'tdma_pack_config', 'tdma_shadow_observe',
            'tdma_shadow_forget_tracker', 'tdma_shadow_merge_locked', 'tdma_slot_ticks_for',
            'tdma_recalculate'))
        membership = '#if defined(CONFIG_RELAY)\n' + membership + '\n#else\n' + native_membership + '\n#endif\n'
        if 'tdma_revoke_pairings(' in clear:
            clear = ('#if defined(CONFIG_RELAY)\n' +
                     extract_function(esb, 'tdma_revoke_pairings') + '\n#endif\n' + clear)
        (path/'esb_event_paths.inc').write_text(
            membership + '\n#if defined(CONFIG_RELAY)\n' + relay_helpers(esb) + '\n#endif\n' + lengths + '''
static void tracked_tdma_shadow_observe(uint8_t tracker, enum tdma_shadow_evidence kind) {
    assert(tracker==2 && kind==TDMA_SHADOW_EVIDENCE_DATA);
    evidence_calls++;
    tdma_shadow_observe(tracker, kind);
}
#define tdma_shadow_observe tracked_tdma_shadow_observe
''' + composite + '\n#undef tdma_shadow_observe\n' + clear)
        binary = path/'test'
        off_binary = path/'test-relay-off'
        command = shlex.split(os.environ.get('CC','cc')) + [
            '-std=c11','-Wall','-Wextra','-Werror','-Wno-misleading-indentation',
            '-Wno-unused-parameter','-Wno-unused-variable','-I'+str(path),'-I'+str(root/'src'),'-I'+str(root/'src/connection'),
            str(root/'src/tracker_events.c'), str(Path(__file__).with_name('fixture.c')),
        ]
        if args.diagnostics == 'on':
            command.append('-DCONFIG_TDMA_DIAGNOSTICS=1')
        subprocess.run(command+['-DCONFIG_RELAY=1','-o',str(binary)],check=True)
        subprocess.run(command+['-o',str(off_binary)],check=True)
        if args.wire_input is not None:
            completed = subprocess.run([str(binary),'replay'],input=args.wire_input.read_text(),
                                       text=True,capture_output=True,check=True)
            for line in completed.stdout.splitlines():
                timestamp,hex_record=line.split()
                decoded = client.decode_tracker_event(bytes.fromhex(hex_record), int(timestamp))
                assert decoded is not None
                print(json.dumps(decoded,sort_keys=True))
            return
        if args.case is None:
            logging_spec = importlib.util.spec_from_file_location(
                'event_test_logging', Path(__file__).with_name('logging_cases.py'))
            logging_module = importlib.util.module_from_spec(logging_spec)
            logging_spec.loader.exec_module(logging_module)
            logging_module.logging_cases(client)
            cache_cases(binary, off_binary)
        for case in args.case or CASES:
            completed = subprocess.run([str(binary),case],text=True,capture_output=True)
            if completed.returncode:
                sys.stderr.write(completed.stderr)
                raise subprocess.CalledProcessError(completed.returncode, [str(binary),case])
            if not case.startswith('relay-'):
                off = subprocess.run([str(off_binary),case],text=True,capture_output=True)
                if off.returncode:
                    sys.stderr.write(off.stderr)
                    raise subprocess.CalledProcessError(off.returncode, [str(off_binary),case])
                assert off.stdout == completed.stdout, f'relay-off changed event output: {case}'
            if case=='golden':
                parser_cases(client,bytes.fromhex(completed.stdout.strip()))
            if case=='json-rest':
                decoded=[client.decode_tracker_event(bytes.fromhex(line.split()[1]),int(line.split()[0]))
                         for line in completed.stdout.splitlines()]
                assert [e['source'] for e in decoded]==['receiver']*4
                assert [e['snapshot'] for e in decoded]==[True,False,True,True]
                assert [e['phase'] for e in decoded]==['REST','UNKNOWN','REST','REST']
                assert [e['outcome'] for e in decoded]==['NONE','UNKNOWN','NONE','NONE']
            if case=='json-power':
                decoded=[client.decode_tracker_event(bytes.fromhex(line.split()[1]),int(line.split()[0]))
                         for line in completed.stdout.splitlines()]
                assert [e['phase'] for e in decoded]==[
                    'WILL_WOM','WILL_SHUTDOWN','BOOT','WAKE','WILL_REBOOT',
                    'WOM_CANCELLED','WATCHDOG_RESET']
                assert [e['detail'] for e in decoded]==['WOM_NORMAL',0,0,0,0,'WOM_FORCED',0]
                assert all(e['source']=='tracker' and not e['snapshot'] and e['event']=='NOTICE'
                           and e['outcome']=='NONE' and e['origin'] is None for e in decoded)
            print('PASS '+case,flush=True)


if __name__ == '__main__':
    main()
