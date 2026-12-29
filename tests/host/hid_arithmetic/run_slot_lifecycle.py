#!/usr/bin/env python3
"""Compile production OTA/CDC/HID forget paths with deterministic host leaves."""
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

ROOT = Path(__file__).resolve().parents[3]
parser = argparse.ArgumentParser()
parser.add_argument('--source-root', type=Path, default=ROOT)
args = parser.parse_args()
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'harness'))
from c_extract import extract_block

def function(text, name):
    return extract_block(text, r'^[\w \t*]+\b' + re.escape(name) +
                         r'\s*\([^;{}]*\)\s*\{') + '\n'

common = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#define MAX_TRACKERS 16
#define BIT(n) (1U << (n))
#define LOG_INF(...)
typedef int32_t atomic_t;
typedef int32_t atomic_val_t;
static unsigned int depth;
static unsigned int irq_lock(void) { return depth++; }
static void irq_unlock(unsigned int key) { assert(depth == key+1); depth=key; }
static int32_t atomic_get(const atomic_t *p) { return *p; }
static int32_t atomic_set(atomic_t *p, int32_t v) { int32_t old=*p; *p=v; return old; }
'''
ota = select_relay((args.source_root / 'src/esb_ota.c').read_text())
ota_decls = ota[ota.index('struct ota_per_tracker {'):ota.index('static void fw_info_send_work_handler')]
ota_fixture = common + r'''
#define OTA_MAX_PARALLEL 4
#define OTA_BEGIN_PACKET_SIZE 64
#define OTA_FW_INFO_UF2_SIZE 71
struct k_spinlock { unsigned int unused; };
typedef unsigned int k_spinlock_key_t;
static bool relay_locked;
static k_spinlock_key_t k_spin_lock(struct k_spinlock *lock) {
    (void)lock;
    assert(!relay_locked);
    relay_locked=true;
    return irq_lock();
}
static void k_spin_unlock(struct k_spinlock *lock, k_spinlock_key_t key) {
    (void)lock;
    assert(relay_locked);
    relay_locked=false;
    irq_unlock(key);
}
static unsigned int relay_ends;
static uint32_t resumed_mask;
static uint8_t stored_trackers = 8;
static uint32_t k_uptime_ticks(void) { return 10; }
static void esb_relay_ota_end(void) {
    assert(depth==1 && !relay_locked);
    relay_ends++;
}
#define ESB_PONG_FLAG_OTA_UNSUPPRESS 0x33
static void esb_send_remote_command(uint8_t id, uint8_t flag) {
    assert(depth==0 && !relay_locked && relay_ends==1);
    assert(id < stored_trackers && !(resumed_mask & BIT(id)) && flag==0x33);
    resumed_mask |= BIT(id);
}
''' + ota_decls + '\n'.join(function(ota, name) for name in (
    'ota_abort_pending_locked', 'unsuppress_all_trackers', 'finish_radio_hold_locked',
    'remove_target_locked', 'esb_ota_forget_tracker')) + r'''
int main(void) {
    ota_relay.active=true;
    ota_relay.num_targets=2;
    ota_relay.target_ids[0]=2;
    ota_relay.target_ids[1]=5;
    ota_relay.ring_head=29;
    ota_relay.begin_expired_mask=BIT(4)|BIT(7);
    ota_relay.tracker[2].participating=true;
    ota_relay.tracker[5].participating=true;
    ota_relay.tracker[2].status=3;
    ota_relay.tracker[2].pending_cmd_type=0xF2;
    ota_relay.tracker[2].pending_cmd_begin_crc=0xCC;
    ota_relay.tracker[2].pending_cmd_send_count=10;
    ota_relay.tracker[2].next_seq=17;
    fw_info_pending.pending=true;
    fw_info_pending.tracker_id=2;
    fw_info_sending_id=2;
    esb_ota_forget_tracker(2);
    assert(!depth && resumed_mask==0 && relay_ends==0 && ota_relay.active);
    assert(ota_relay.num_targets==1 && ota_relay.target_ids[0]==5);
    assert(ota_relay.ring_head==29 && ota_relay.tracker[5].participating);
    assert(ota_relay.begin_expired_mask==(BIT(4)|BIT(7)));
    const unsigned char *slot=(const unsigned char *)&ota_relay.tracker[2];
    for (size_t i=0; i<sizeof(ota_relay.tracker[2]); i++) assert(slot[i]==0);
    assert(!fw_info_pending.pending);
    assert(fw_info_sending_id==MAX_TRACKERS);
    fw_info_pending.pending=true;
    fw_info_pending.tracker_id=7;
    fw_info_sending_id=7;
    ota_abort_valid[7]=true;
    ota_abort_expiry_ticks[7]=200;
    ota_abort_valid[4]=true;
    ota_abort_expiry_ticks[4]=100;
    esb_ota_forget_tracker(4);
    assert(ota_relay.begin_expired_mask==BIT(7));
    assert(!ota_abort_valid[4] && ota_abort_expiry_ticks[4]==0);
    assert(resumed_mask==0 && relay_ends==0 && fw_info_pending.pending && fw_info_sending_id==7);
    esb_ota_forget_tracker(5);
    assert(!ota_relay.active && ota_relay.num_targets==0 && ota_relay.ring_head==0);
    assert(ota_relay.begin_expired_mask==0 && !ota_relay.tracker[5].participating);
    assert(resumed_mask==0x7f && relay_ends==1 && depth==0);
    esb_ota_forget_tracker(7);
    assert(!ota_abort_valid[7] && ota_abort_expiry_ticks[7]==0 && !fw_info_pending.pending);
    assert(fw_info_sending_id==MAX_TRACKERS);
    esb_ota_forget_tracker(255);
    assert(resumed_mask==0x7f && relay_ends==1 && depth==0);
    puts("OTA slot forget behavior passed");
}
'''
collection_common = common + r'''
static bool dc_active;
static uint8_t dc_target_tracker_id;
static uint32_t dc_batch_mask;
'''
session = (args.source_root / 'src/data_collect_session.h').read_text()
collection_common += '\n'.join(function(session, name) for name in (
    'data_collect_is_active', 'data_collect_get_target_id', 'data_collect_batch_is_active',
    'data_collect_batch_is_target'))
collection_checks = r'''
static void check_membership(void) {
    dc_active=true;
    dc_target_tracker_id=2;
    dc_batch_mask=0;
    data_collect_forget_tracker(5);
    assert(data_collect_is_active() && data_collect_get_target_id()==2);
    data_collect_forget_tracker(2);
    assert(!data_collect_is_active() && data_collect_get_target_id()==UINT8_MAX && !depth);
    dc_batch_mask=BIT(2)|BIT(5);
    data_collect_forget_tracker(2);
    assert(data_collect_batch_is_active() && !data_collect_batch_is_target(2) &&
           data_collect_batch_is_target(5) && !data_collect_batch_is_target(255) && !depth);
    data_collect_forget_tracker(5);
    assert(!data_collect_batch_is_active() && !data_collect_batch_is_target(5) && !depth);
    data_collect_forget_tracker(255);
    assert(!depth && !data_collect_batch_is_active());
}
'''
cdc = (args.source_root / 'src/data_collect.c').read_text()
workspace = (args.source_root / 'src/ota_workspace.h').read_text()
cdc_fixture = collection_common + re.search(r'^#define DATA_COLLECT_BUF_SIZE \d+$', workspace, re.M)[0] + r'''
static volatile uint32_t dc_buf_head, dc_buf_tail;
static uint32_t dc_discarded_bytes_total;
''' + '\n'.join(function(cdc, name) for name in (
    'buf_used', 'dc_discard_buffer_locked', 'data_collect_forget_tracker')) + collection_checks + r'''
int main(void) {
    dc_buf_head=201; dc_buf_tail=19;
    check_membership();
    assert(dc_buf_head==201 && dc_buf_tail==201 && dc_discarded_bytes_total==182);
    dc_buf_head=4; dc_buf_tail=16000;
    data_collect_forget_tracker(0);
    assert(dc_buf_tail==4 && dc_discarded_bytes_total==182+DATA_COLLECT_BUF_SIZE+4-16000);
    puts("CDC slot forget behavior passed");
}
'''
hid = (args.source_root / 'src/data_collect_hid.c').read_text()
hid_fixture = collection_common + r'''
#define DC_FIFO_SIZE 64U
#define DC_EP_BUSY_FLAG 0
#define LOG_WRN(...)
struct device { int unused; };
static const struct device usb_hid;
static const struct device *dc_hdev = &usb_hid;
static uint8_t dc_fifo[DC_FIFO_SIZE][64];
static atomic_t dc_ep_busy[1];
static unsigned dc_frames_sent, dc_send_work;
static void atomic_clear_bit(atomic_t *p, unsigned bit) { *p &= (atomic_val_t)~BIT(bit); }
static void k_work_submit(unsigned *work) { assert(work == &dc_send_work); (*work)++; }
static atomic_t dc_fifo_read, dc_fifo_write;
static const uint8_t *dc_submitted_report;
''' + '\n'.join(function(hid, name) for name in (
    'dc_fifo_next', 'dc_fifo_advance_read', 'dc_input_report_done_cb',
    'dc_reset_fifo_locked', 'data_collect_forget_tracker')) + collection_checks + r'''
int main(void) {
    dc_fifo_read=5; dc_fifo_write=20;
    check_membership();
    assert(dc_fifo_read==20 && dc_fifo_write==20);
    dc_submitted_report=dc_fifo[63];
    dc_ep_busy[0]=1;
    dc_fifo_read=63; dc_fifo_write=7;
    dc_batch_mask=BIT(2);
    data_collect_forget_tracker(2);
    assert(!data_collect_batch_is_active() && !data_collect_batch_is_target(2));
    assert(dc_fifo_read==63 && dc_fifo_write==0 && dc_submitted_report==dc_fifo[63]);
    assert(dc_ep_busy[0]==1 && dc_frames_sent==0);
    dc_input_report_done_cb(&usb_hid, dc_fifo[63]);
    assert(dc_fifo_read==0 && dc_fifo_read==dc_fifo_write && dc_submitted_report==NULL);
    assert(dc_ep_busy[0]==0 && dc_frames_sent==1 && dc_send_work==1);
    puts("HID slot forget behavior passed");
}
'''
with tempfile.TemporaryDirectory(prefix='receiver-slot-lifecycle-') as directory:
    path = Path(directory)
    for name, source in [('ota', ota_fixture), ('cdc', cdc_fixture), ('hid', hid_fixture)]:
        fixture = path / (name + '.c')
        fixture.write_text(source)
        executable = path / name
        subprocess.run(shlex.split(os.environ.get('CC', 'cc')) + [
            '-std=c11', '-O2', '-Wall', '-Wextra', '-Wno-unused-function',
            '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
            str(fixture), '-o', str(executable)], check=True)
        subprocess.run([str(executable)], check=True)
