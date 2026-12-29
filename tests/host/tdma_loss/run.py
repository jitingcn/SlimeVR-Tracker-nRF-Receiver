#!/usr/bin/env python3
"""Exercise production sequence, membership and recovery bodies."""

import argparse
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'harness'))
from c_extract import (esb_sources, extract_block, extract_declaration, extract_define,
                       extract_from_files, extract_function, extract_struct)
from relay_support import diagnostic_declarations, relay_section, relay_query_helpers, staging_helpers


RELAY_CASES = ('auto-policy-ladder', 'auto-outage-pending', 'auto-excluded-live', 'auto-nonrelay-join')
CASES = (
    'fast-recovery',
    'slow-probe',
    'sparse-recovery',
    'idle-breaks-evidence',
    'loss-blocks-probe',
    'threshold-boundaries',
    'counter-reset',
    'counter-wrap',
    'restart-breaks-evidence',
    'ping-restart-sequence',
    'diagnostic-ping-clock',
    'sequence-wrap',
    'pending-publication',
    'excluded-modes',
    'auto-snapshot',
    'sequence-lifetime',
    'blackout-reanchor',
    'ingress-membership',
    'blackout-loss-evidence',
    'decision-common-boundary',
    'decision-short-boundary',
    'decision-layout-boundary',
    'decision-pending-membership',
    'decision-genuine-loss',
)


def function(source, name, optional=False):
    body = extract_function(source, name, optional=optional)
    return body + '\n' if body else ''


def diagnostic_loss_declarations(source, names=('tdma_last_loss_step_ms',)):
    return ('#if defined(CONFIG_TDMA_DIAGNOSTICS)\n' +
            '\n'.join(extract_declaration(source, name) for name in names) + '\n#endif\n')


def diagnostic_function(source, name):
    return ('#if defined(CONFIG_TDMA_DIAGNOSTICS)\n' +
            function(source, name) + '\n#endif\n')


def membership_declarations(source, relay=True, *, wake=True):
    constants = ('PING_TIMEOUT_MS', 'REMOTE_COMMAND_ACTIVE_SCAN_MS', 'TDMA_SHADOW_FRESH_MS',
                 'TDMA_SHADOW_LEAVE_GRACE_MS', 'TDMA_MEMBERSHIP_COHORT_MS')
    state = (
        'tdma_last_reconfig_time', 'tdma_last_reconfig_valid', 'tdma_shadow_last_seen_ms',
        'tdma_shadow_ever_ping_mask', 'tdma_shadow_ever_data_mask', 'tdma_shadow_live_evidence_mask',
        'tdma_shadow_desired_mask', 'tdma_shadow_pending_join_mask', 'tdma_shadow_pending_leave_mask',
        'tdma_shadow_desired_changed_at_ms', 'tdma_membership_deadline_ms', 'tdma_membership_deadline_armed',
    )
    if relay:
        state += ('relay_query_protected_mask', 'relay_query_recovery_started_ms',
                  'relay_query_recovering', 'relay_query_suspending')
    if wake:
        state += ('tdma_membership_wake',)
    return '\n'.join((
        '#include "relay_coord.h"' if relay else '',
        *(extract_define(source, name) for name in constants),
        extract_from_files(source, r'^enum tdma_shadow_evidence\s*\{', semicolon=True),
        *(extract_declaration(source, name) for name in state),
    ))


LOSS_STATE = (
    'tdma_cap_ladder', 'tdma_cap_level', 'tdma_published_cap_level',
    'tdma_loss_trigger_streak_ticks', 'tdma_loss_recover_streak_ticks',
    'tdma_loss_probe_streak_ticks', 'tdma_loss_pool_received', 'tdma_loss_pool_gaps',
    'tdma_loss_pool_ticks',
)


def layout_declarations(source, relay, *, wake=True):
    constants = ('TDMA_BASE_SLOT_TICKS', 'TDMA_SLOT_TICKS_MAX_LEVEL0', 'TDMA_RECONFIG_MIN_MS',
                 'TDMA_LOSS_RECONFIG_MIN_MS', 'TDMA_CAP_LEVEL_MAX')
    state = ('tdma_config_epoch', 'tdma_dynamic_active_count', 'tdma_dynamic_slot_ticks',
             'tdma_active_mask', *LOSS_STATE)
    return '\n'.join((
        *(extract_define(source, name) for name in constants),
        extract_struct(source, 'packet_stats'),
        extract_struct(source, 'tracker_slot'),
        extract_declaration(source, 'tracker_slots'),
        membership_declarations(source, relay, wake=wake),
        *(extract_declaration(source, name) for name in state),
        diagnostic_loss_declarations(source),
    ))


def membership_bodies(source):
    prototypes = ('static uint32_t tdma_admissible_mask(uint32_t desired);\n'
                  'static uint32_t tdma_membership_wait_ms(uint32_t maximum_ms);')
    return '\n'.join((prototypes, *(function(source, name) for name in (
        'tdma_shadow_observe', 'tdma_shadow_forget_tracker',
        'tdma_shadow_merge_locked', 'tdma_shadow_update',
    ))))



def production_bodies(source, header, relay):
    constants = '\n'.join(extract_define(source, name) for name in (
        'TDMA_RECONFIG_MIN_MS', 'TDMA_CAP_LEVEL_MAX', 'TDMA_LOSS_TRIGGER_PERMILLE',
        'TDMA_LOSS_TRIGGER_TICKS', 'TDMA_LOSS_RECOVER_PERMILLE', 'TDMA_LOSS_RECOVER_TICKS',
        'TDMA_LOSS_PROBE_PERMILLE', 'TDMA_LOSS_PROBE_TICKS', 'TDMA_LOSS_MIN_SAMPLES',
        'TDMA_LOSS_RECONFIG_MIN_MS', 'PING_CLEAN_REACQUIRE_STREAK',
    ))
    declarations = '\n'.join(extract_declaration(source, name) for name in LOSS_STATE)
    declarations += '\n' + '\n'.join(extract_declaration(source, name, optional=True) for name in (
        'decision_ready_mask', 'decision_fence_mask', 'tdma_decision_ready',
    ))
    declarations += '\n' + diagnostic_loss_declarations(source, (
        'tdma_last_loss_step_ms', 'tdma_loss_last_permille',
    ))
    ping_constants = '\n'.join(re.findall(
        r'^#define ESB_(?:(?:PING|PONG)_\w+|REMOTE_CMD_TOKEN_MAX)\b[^\n]*', header, re.MULTILINE))
    snapshot = ''
    if header and 'struct esb_auto_loss_snapshot' in header:
        snapshot = '#define ESB_AUTO_LOSS_TRACKERS 16\n'
        snapshot += extract_block(header, r'^struct esb_auto_loss_snapshot\s*\{', semicolon=True) + '\n'
        snapshot += function(header, 'esb_rf_channel_decode')
        snapshot += function(source, 'esb_rf_channel_resolve', optional=True)
        snapshot += function(source, 'esb_auto_loss_fence', optional=True)
        snapshot += function(source, 'decision_accept', optional=True)
        snapshot += function(source, 'esb_auto_loss_invalidate')
        snapshot += function(source, 'esb_loss_operations_idle', optional=True)
        snapshot += function(source, 'esb_get_auto_loss_snapshot')
        snapshot += function(source, 'esb_rx_discontinuity')
        snapshot += function(source, 'esb_auto_loss_rebase', optional=True)
        snapshot += function(source, 'esb_reset_all_stats')

    normal = extract_function(source, 'esb_receive_normal', optional=True)
    if normal:
        # The 17-byte path is its own function; admission = forwarded to HID.
        admission = '''
static bool normal_admit(uint8_t tracker_id, struct esb_payload payload) {
    unsigned before = fixture_pose_count;
    payload.data[1] = tracker_id;
    if (payload.data[0] > 223) {
        payload.data[0] = 1; /* scenarios reuse composite buffers; admission is type-blind */
    }
    esb_receive_normal(&payload, 0, false);
    return fixture_pose_count != before;
}
'''
    else:
        handler = extract_function(source, 'event_handler')
        start = handler.index('uint8_t received_sequence = rx_payload.data[16];')
        end = handler.index('if (seq_result == 3', start)
        admission = ('\nstatic bool normal_admit(uint8_t tracker_id, struct esb_payload rx_payload) {\n'
                     'do {\n' + handler[start:end] + 'return true;\n} while (0);\nreturn false;\n}\n')
    admission += '''
static bool composite_admit(uint8_t tracker_id, struct esb_payload payload) {
    unsigned before = fixture_pose_count;
    payload.data[1] = tracker_id;
    esb_receive_composite(&payload, 0);
    return fixture_pose_count != before;
}
static void restart_ping(uint8_t tracker_id) {
    struct esb_payload payload = {.length = ESB_PING_LEN, .pipe = 0};
    payload.data[0] = ESB_PING_TYPE;
    payload.data[1] = tracker_id;
    payload.data[ESB_PING_LEN - 1] = crc8_ccitt(0x07, payload.data, ESB_PING_LEN - 1);
    tracker_slots[tracker_id].ping_counter_initialized = true;
    tracker_slots[tracker_id].last_ping_counter = 100;
    tracker_slots[tracker_id].last_ping_time = (uint64_t)now;
    tracker_slots[tracker_id].last_pong_queued_counter = 0xff;
    esb_receive_ping(&payload, 0);
}
'''
    return '\n'.join((
        constants,
        "#define TEST_RELAY_SOURCE 1" if relay else '',
        "static bool relay_auto_ladder_paused(void);" if relay else '',
        "static uint32_t tdma_admissible_mask(uint32_t desired);" if relay else '',
        'static bool relay_roster_eligible(uint32_t desired);' if relay else '',
        ('static bool relay_query_can_resume(void);\nstatic void relay_query_update_locked(void);\nstatic void relay_query_begin(void);' if relay else ''),
        ping_constants,
        membership_declarations(source, relay),
        declarations,
        extract_struct(source, 'packet_stats'),
        extract_struct(source, 'tracker_slot'),
        extract_declaration(source, 'tracker_slots'),
        function(source, 'tdma_loss_reset_windows', optional=True),
        snapshot,
        function(source, 'tdma_loss_controller_update'),
        function(source, 'tdma_loss_controller_tick'),
        function(source, 'packet_stats_refresh'), function(source, 'packet_stats_count'),
        function(source, 'check_packet_sequence'),
        function(source, 'composite_body_length'),
        function(source, 'tdma_pack_config'),
        function(source, 'tdma_slot_ticks_for'),
        relay_section(source, stats=False) if relay else '',
        membership_bodies(source),
        diagnostic_function(source, 'account_ping_clock'),
        function(source, 'esb_receive_ping'),
        relay_query_helpers(source, membership=True) if relay else '',
        function(source, 'relay_auto_ladder_paused') if relay else '',
        function(source, 'esb_forward_tracker_packet', optional=True) if not relay else '',
        extract_struct(source, 'composite_result'),
        function(source, 'composite_validate'),
        function(source, 'esb_execute_composite'),
        function(source, 'esb_receive_composite'),
        normal,
        staging_helpers(source, recalc=True) if relay else '',
        function(source, 'tdma_membership_wait_ms'),
        function(source, 'tdma_admissible_mask') if relay else '',
        function(source, 'relay_force_entry_allowed') if relay else '',
        function(source, 'tdma_recalculate'),
        admission,
    ))


def parse_args():
    default_root = Path(__file__).resolve().parents[3]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--source-root',
        type=Path,
        default=Path(os.environ.get('SOURCE_ROOT', default_root)),
    )
    parser.add_argument('--case', action='append')
    parser.add_argument('--native', action='store_true', help='compile without peer relay')
    return parser.parse_args()


def main():
    args = parse_args()
    source = esb_sources(args.source_root, relay=not args.native)
    relay = bool(extract_function(source, 'relay_sequence_check', optional=True))
    header = (args.source_root / 'src/connection/esb.h').read_text()
    fixture = Path(__file__).with_name('fixture.c').read_text()
    prelude, scenarios = fixture.split('/* PRODUCTION BODIES */')
    prelude = prelude.replace('/* DIAGNOSTIC DECLARATIONS */',
                              diagnostic_declarations(source))
    with tempfile.TemporaryDirectory(prefix='receiver-tdma-loss-') as directory:
        path = Path(directory)
        generated = path / 'test.c'
        generated.write_text(prelude + production_bodies(source, header, relay) + scenarios)
        binary = path / 'test'
        compiler = shlex.split(os.environ.get('CC', 'cc'))
        flags = [
            '-std=c11', '-fsanitize=address,undefined', '-fno-sanitize-recover=undefined', '-fno-pie', '-no-pie', '-fno-omit-frame-pointer', '-g', '-O1',
            '-Wall',
            '-Wextra',
            '-Werror',
            '-Wno-unused-function',
            '-Wno-unused-variable',
            '-Wno-unused-parameter',
        ]
        for diagnostics in (False, True):
            diagnostic_flags = ['-DCONFIG_TDMA_DIAGNOSTICS=1'] if diagnostics else []
            subprocess.run(compiler + flags + diagnostic_flags + [
                '-I', str(args.source_root / 'src'), '-I', str(args.source_root / 'src/connection'), str(generated), '-o', str(binary)], check=True)
            defaults = RELAY_CASES + CASES if relay else CASES
            for case in args.case or defaults:
                subprocess.run([str(binary), case], check=True)
                print(f'PASS diagnostics={int(diagnostics)} {case}', flush=True)


if __name__ == '__main__':
    main()
