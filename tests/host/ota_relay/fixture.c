#include <assert.h>
#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define CONFIG_ESB_MAX_PAYLOAD_LENGTH 72
#define BUILD_ASSERT _Static_assert
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define __DMB() ((void)0)
#define __ramfunc
#define FUNC_NORETURN

#include "globals.h"

struct esb_evt;
struct esb_payload {
    uint8_t data[CONFIG_ESB_MAX_PAYLOAD_LENGTH];
    uint8_t length;
    uint32_t pipe;
    bool noack;
};

static unsigned irq_mask, spin_depth, deferred_irqs, delivered_irqs;
static void (*pending_irq)(void);
static void (*next_spin_unlock_irq)(void);
static void (*spin_entry_irq)(void);
static unsigned spin_entry_at, spin_entries;
static uint32_t now_ticks;

static void deliver_pending(void)
{
    if (!irq_mask && pending_irq) {
        void (*fn)(void) = pending_irq;
        pending_irq = NULL;
        delivered_irqs++;
        fn();
    }
}

static void request_interrupt(void (*fn)(void))
{
    assert(fn);
    if (irq_mask) {
        assert(!pending_irq);
        pending_irq = fn;
        deferred_irqs++;
    } else {
        delivered_irqs++;
        fn();
    }
}

static unsigned int irq_lock(void)
{
    unsigned int old = irq_mask;
    irq_mask = 1;
    return old;
}

static void irq_unlock(unsigned int key)
{
    assert(irq_mask && key <= 1);
    irq_mask = key;
    deliver_pending();
}

struct k_spinlock { bool held; };
typedef unsigned int k_spinlock_key_t;

static k_spinlock_key_t k_spin_lock(struct k_spinlock *lock)
{
    if (spin_entry_irq && ++spin_entries == spin_entry_at) {
        void (*fn)(void) = spin_entry_irq;
        spin_entry_irq = NULL;
        request_interrupt(fn);
    }
    unsigned int key = irq_lock();
    assert(!lock->held && spin_depth == 0);
    lock->held = true;
    spin_depth++;
    return key;
}

static void k_spin_unlock(struct k_spinlock *lock, k_spinlock_key_t key)
{
    assert(lock->held && spin_depth == 1 && irq_mask);
    lock->held = false;
    spin_depth--;
    if (next_spin_unlock_irq) {
        void (*fn)(void) = next_spin_unlock_irq;
        next_spin_unlock_irq = NULL;
        request_interrupt(fn);
    }
    irq_unlock(key);
}

static void external_call(void) { assert(spin_depth == 0); }

static uint32_t k_uptime_ticks(void)
{
    external_call();
    return now_ticks;
}

static int64_t k_uptime_get(void) { external_call(); return now_ticks; }
static uint32_t k_ms_to_ticks_floor32(uint32_t ms) { return ms; }

struct k_work { void (*handler)(struct k_work *); };
#define K_WORK_DEFINE(name, function) struct k_work name = { .handler = function }
struct k_work_delayable { struct k_work work; bool scheduled; uint32_t due; };
#define K_WORK_DELAYABLE_DEFINE(name, function) \
    struct k_work_delayable name = { .work = { .handler = function } }
#define K_MSEC(ms) (ms)
#define K_TICKS(ticks) (ticks)
static int k_work_reschedule(struct k_work_delayable *work, uint32_t delay)
{
    external_call();
    work->scheduled = true;
    work->due = now_ticks + delay;
    return 1;
}
static int k_work_schedule(struct k_work_delayable *work, uint32_t delay)
{
    return work->scheduled ? 0 : k_work_reschedule(work, delay);
}
static struct k_work *submitted_work;
static void (*sleep_hook)(void);
static unsigned work_submits, sleeps, log_calls, print_calls;
static unsigned confirmed_type, confirmed_tracker, confirmed_sends;
static int k_work_submit(struct k_work *work)
{
    external_call();
    submitted_work = work;
    work_submits++;
    return 0;
}
static void k_msleep(int ms)
{
    external_call();
    assert(!irq_mask && ms == 2);
    sleeps++;
    if (sleep_hook) sleep_hook();
}
static void test_log(const char *format, ...)
{
    external_call();
    log_calls++;
    if (strstr(format, "confirmed by tracker")) {
        va_list args;
        va_start(args, format);
        confirmed_type = (unsigned)va_arg(args, int);
        confirmed_tracker = (unsigned)va_arg(args, int);
        confirmed_sends = va_arg(args, unsigned);
        va_end(args);
    }
}
#define LOG_MODULE_REGISTER(...)
#define LOG_INF(...) test_log(__VA_ARGS__)
#define LOG_WRN(...) test_log(__VA_ARGS__)
#define LOG_ERR(...) test_log(__VA_ARGS__)
#define LOG_DBG(...) test_log(__VA_ARGS__)
static int printk(const char *format, ...) { external_call(); (void)format; print_calls++; return 0; }

static uint16_t sys_get_be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}
static uint32_t sys_get_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}
static void sys_put_be16(uint16_t n, uint8_t *p) { p[0] = n >> 8; p[1] = n; }
static void sys_put_be32(uint32_t n, uint8_t *p)
{
    p[0] = n >> 24; p[1] = n >> 16; p[2] = n >> 8; p[3] = n;
}
static void sys_put_le32(uint32_t n, uint8_t *p)
{
    p[0] = n; p[1] = n >> 8; p[2] = n >> 16; p[3] = n >> 24;
}
static uint8_t crc8_ccitt(uint8_t crc, const void *buffer, size_t size)
{
    const uint8_t *p = buffer;
    while (size--) {
        crc ^= *p++;
        for (unsigned i = 0; i < 8; i++) {
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80) ? 0x07 : 0));
        }
    }
    return crc;
}
static uint32_t crc32_ieee(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (unsigned b = 0; b < 8; b++) {
            crc = (crc & 1u) ? (crc >> 1) ^ 0xEDB88320u : (crc >> 1);
        }
    }
    return ~crc;
}

uint8_t stored_trackers = 4;
typedef int atomic_t;
static atomic_t radio_operation_busy;
static bool esb_radio_fault, receiver_ota_active, collect_active, collect_batch_active;
static bool raw_stop_timeout;
static unsigned raw_stops;
#define radio_owned (radio_operation_busy != 0)
static unsigned radio_begins, radio_ends, loss_invalidations, abort_clears;
static unsigned radio_claims, radio_releases;
static void (*radio_begin_hook)(void);
static struct { uint8_t id, flag; } commands[256];
static size_t command_count;
static uint8_t reports[512][16];
static size_t report_count;

bool esb_ota_relay_is_active(void);
static unsigned relay_queries, relay_suspends, relay_wait_txs, relay_ends;
static uint32_t last_relay_suspend_ms;
void esb_relay_ota_query(void)
{
    external_call();
    relay_queries++;
}
void esb_relay_ota_suspend(uint32_t hold_ms)
{
    external_call();
    relay_suspends++;
    last_relay_suspend_ms = hold_ms;
}
void esb_relay_ota_wait_control_tx(void)
{
    external_call();
    relay_wait_txs++;
}
void esb_relay_ota_end(void)
{
    external_call();
    relay_ends++;
}
bool receiver_ota_is_active(void) { return receiver_ota_active; }
bool data_collect_is_active(void) { return collect_active; }
bool data_collect_batch_is_active(void) { return collect_batch_active; }
#if defined(CONFIG_DATA_COLLECT) && !defined(CONFIG_DATA_COLLECT_HID) && !EXPECT_UNSAFE
#include "data_collect.h"
#define dc_active collect_active
#define dc_batch_mask collect_batch_active
static enum dc_ota_owner dc_owner;
static bool dc_fifo_reading;
static uint32_t dc_buf_head, dc_buf_tail;
static const bool cdc_ready = true;
static const struct device *cdc_dev;
static struct k_work_delayable dc_tx_kick_work;
struct k_work_sync { int unused; };
static unsigned kick_cancels, tx_disables;
static void (*cancel_hook)(void);
static bool k_work_cancel_delayable_sync(struct k_work_delayable *work, struct k_work_sync *sync)
{
    external_call();
    assert(!irq_mask && radio_owned && dc_owner == DC_OTA_TRACKER);
    assert(work == &dc_tx_kick_work && sync && !collect_active && !collect_batch_active);
    kick_cancels++;
    if (cancel_hook) cancel_hook();
    return false;
}
static void uart_irq_tx_disable(const struct device *dev)
{
    assert(dev == cdc_dev && dc_owner == DC_OTA_TRACKER);
    tx_disables++;
}
#include "cdc_owner.inc"
#undef dc_active
#undef dc_batch_mask
#endif
#ifdef CONFIG_DATA_COLLECT
int esb_ota_stop_collection(void)
{
    assert(radio_owned && !irq_mask);
    if (collect_active || collect_batch_active) {
        raw_stops++;
        collect_active = collect_batch_active = false;
    }
    return raw_stop_timeout ? -ETIMEDOUT : 0;
}
#endif
static int atomic_get(const atomic_t *value) { return *value; }
static bool atomic_cas(atomic_t *value, int old, int next)
{
    assert(value == &radio_operation_busy && old == 0 && next == 1);
    if (*value != old) return false;
    *value = next;
    radio_claims++;
    return true;
}
static void atomic_set(atomic_t *value, int next)
{
    assert(value == &radio_operation_busy && *value == 1 && next == 0);
    *value = next;
    radio_releases++;
}
bool esb_ota_relay_abort_pending(uint8_t tracker_id);
void esb_send_remote_command(uint8_t id, uint8_t flag)
{
    external_call();
    assert(command_count < sizeof(commands) / sizeof(commands[0]));
    commands[command_count].id = id;
    commands[command_count++].flag = flag;
    if (flag == 0x31) {
        assert(esb_ota_relay_abort_pending(id));
    }
}
static bool query_slot_busy;
bool esb_send_remote_command_arg_tx(uint8_t id, uint8_t flag, uint8_t arg, uint16_t token)
{
    assert(flag == 0x30 && !arg && !token);
    if (query_slot_busy || id >= stored_trackers) return false;
    esb_send_remote_command(id, flag);
    return true;
}
void esb_clear_remote_ota_abort(uint8_t id)
{
    external_call();
    assert(irq_mask);
    assert(!esb_ota_relay_abort_pending(id));
    abort_clears++;
}
#define esb_radio_tracker_ota_begin production_esb_radio_tracker_ota_begin
#define esb_radio_operation_end production_esb_radio_operation_end
#include RADIO_SOURCE
#undef esb_radio_operation_end
#undef esb_radio_tracker_ota_begin

int esb_radio_tracker_ota_begin(void)
{
    external_call();
    radio_begins++;
    if (radio_begin_hook) {
        void (*fn)(void) = radio_begin_hook;
        radio_begin_hook = NULL;
        fn();
    }
    return production_esb_radio_tracker_ota_begin();
}
#if EXPECT_UNSAFE
int esb_radio_operation_begin(void) { return esb_radio_tracker_ota_begin(); }
#endif
void esb_radio_operation_end(void)
{
    external_call();
    assert(radio_owned);
    production_esb_radio_operation_end();
    radio_ends++;
}
void esb_auto_loss_invalidate(void) { external_call(); loss_invalidations++; }
bool hid_write_packet_n(const uint8_t *data, uint8_t rssi)
{
    external_call();
    assert(rssi == 0 && report_count < sizeof(reports) / sizeof(reports[0]));
    memcpy(reports[report_count++], data, 16);
    return true;
}

static void *watched_copy;
static const void *watched_source;
static size_t watched_byte;
static void (*copy_irq)(void);
static bool copy_fired;
static uintptr_t tracked_start, tracked_end;
static void *watched_fields[4];
static unsigned store_target, store_seen, store_fields;
static void (*store_irq)(void);
static bool store_fired;

static void *test_memcpy(void *destination, const void *source, size_t length)
{
    uint8_t *out = destination;
    const uint8_t *in = source;
    for (size_t i = 0; i < length; i++) {
        out[i] = in[i];
        if (((watched_copy && destination == watched_copy) ||
             (watched_source && source == watched_source)) &&
            i + 1 == watched_byte && copy_irq) {
            void (*fn)(void) = copy_irq;
            copy_irq = NULL;
            copy_fired = true;
            request_interrupt(fn);
        }
    }
    return destination;
}

static void *test_memset(void *destination, int value, size_t length)
{
    uint8_t *out = destination;
    for (size_t i = 0; i < length; i++) {
        out[i] = (uint8_t)value;
        if (watched_copy && destination == watched_copy &&
            i + 1 == watched_byte && copy_irq) {
            void (*fn)(void) = copy_irq;
            copy_irq = NULL;
            copy_fired = true;
            request_interrupt(fn);
        }
    }
    return destination;
}

static void test_after_store(void *address)
{
    uintptr_t p = (uintptr_t)address;
    if (p >= tracked_start && p < tracked_end) assert(spin_depth == 1);
    for (unsigned i = 0; i < 4; i++) {
        if (address == watched_fields[i] && store_target) {
            store_fields |= 1u << i;
            store_seen++;
            if (store_seen == store_target) {
                void (*fn)(void) = store_irq;
                store_target = 0;
                store_fired = true;
                request_interrupt(fn);
            }
            break;
        }
    }
}

#define memcpy test_memcpy
#define memset test_memset
#include RELAY_SOURCE
#undef memset
#undef memcpy

#if !EXPECT_UNSAFE
_Static_assert(sizeof(ota_workspace.ring) == 8576, "tracker DATA ring size");
#if !CONFIG_RECEIVER_OTA_RAM_ENGINE
_Static_assert(sizeof(ota_workspace.pages) == 8208, "receiver staging slots size");
#endif
#if defined(CONFIG_DATA_COLLECT) && !defined(CONFIG_DATA_COLLECT_HID)
_Static_assert(sizeof(ota_workspace) == 16384, "CDC and OTA share one buffer");
#else
_Static_assert(sizeof(ota_workspace) == 8576, "OTA-only workspace size");
#endif
#endif

static const uint8_t begin_a[64] = {
    [0] = 0xf2, [2] = 0x40, [6] = 0x44, [7] = 0x33,
    [8] = 0x22, [9] = 0x11, [11] = 1, [12] = 1,
    [13] = 'A', [61] = 0x34, [62] = 0x12,
};
static const uint8_t begin_b[64] = {
    [0] = 0xf2, [2] = 0x78, [3] = 0x56, [4] = 0x34, [5] = 0x12,
    [6] = 0xef, [7] = 0xcd, [8] = 0xab, [9] = 0x90,
    [10] = 1, [11] = 0x23, [12] = 1, [13] = 'X',
    [61] = 0xcd, [62] = 0xab,
};
static const uint8_t begin_ack_a[64] = {
    [0] = 0x23, [2] = 0x40, [6] = 0x44, [7] = 0x33,
    [8] = 0x22, [9] = 0x11, [11] = 1, [12] = 1,
    [13] = 'A', [61] = 0x34, [62] = 0x12, [63] = 0x86,
};
static const uint8_t begin_ack_a_one[64] = {
    [0] = 0x23, [1] = 1, [2] = 0x40, [6] = 0x44, [7] = 0x33,
    [8] = 0x22, [9] = 0x11, [11] = 1, [12] = 1,
    [13] = 'A', [61] = 0x34, [62] = 0x12, [63] = 0xbb,
};
static const uint8_t begin_ack_b[64] = {
    [0] = 0x23, [2] = 0x78, [3] = 0x56, [4] = 0x34, [5] = 0x12,
    [6] = 0xef, [7] = 0xcd, [8] = 0xab, [9] = 0x90,
    [10] = 1, [11] = 0x23, [12] = 1, [13] = 'X',
    [61] = 0xcd, [62] = 0xab, [63] = 0x9d,
};
static const uint8_t verify_ack[4] = {0x24, 0, 0, 0};
static const uint8_t activate_ack[4] = {0x25, 0, 0, 0};
static const uint8_t data_a[7] = {0x20, 0, 0, 0, 0xa1, 0xb2, 0xc3};
static const uint8_t data_b[7] = {0x20, 0, 0, 0, 0xd4, 0xe5, 0xf6};
static const uint8_t abort_at_100[13] = {0xf1, 0, 0, 0, 0, 0, 100, 0x31, 0, 0, 0, 0, 0x21};

static void reset_world(void)
{
    assert(!irq_mask && !spin_depth && !pending_irq && !radio_owned);
    relay_queries = relay_suspends = relay_wait_txs = relay_ends = 0;
    last_relay_suspend_ms = 0;
    memset(&ota_relay, 0, sizeof(ota_relay));
    memset(ota_abort_valid, 0, sizeof(ota_abort_valid));
    memset(ota_abort_expiry_ticks, 0, sizeof(ota_abort_expiry_ticks));
    memset(&fw_info_pending, 0, sizeof(fw_info_pending));
#if !EXPECT_UNSAFE
    memset(&ota_workspace, 0, sizeof(ota_workspace));
    memset(&ota_relay_lock, 0, sizeof(ota_relay_lock));
#if defined(CONFIG_DATA_COLLECT) && !defined(CONFIG_DATA_COLLECT_HID)
    dc_owner = DC_OTA_NONE;
    dc_fifo_reading = false;
    dc_buf_head = dc_buf_tail = kick_cancels = tx_disables = 0;
    cancel_hook = NULL;
#endif
#endif
    now_ticks = 100;
    stored_trackers = 4;
    esb_radio_fault = receiver_ota_active = collect_active = collect_batch_active = false;
    raw_stop_timeout = false;
    raw_stops = 0;
    radio_begins = radio_ends = loss_invalidations = abort_clears = 0;
    radio_claims = radio_releases = 0;
    command_count = report_count = 0;
    deferred_irqs = delivered_irqs = spin_entries = 0;
    work_submits = sleeps = log_calls = print_calls = 0;
    confirmed_type = confirmed_tracker = confirmed_sends = 0;
    submitted_work = NULL;
    sleep_hook = NULL;
#if !EXPECT_UNSAFE
    begin_expire_work.scheduled = false;
    fw_info_sending_id = MAX_TRACKERS;
#endif
    watched_copy = NULL;
    watched_source = NULL;
    copy_irq = NULL;
    copy_fired = false;
    radio_begin_hook = pending_irq = next_spin_unlock_irq = spin_entry_irq = NULL;
    store_target = store_seen = store_fields = 0;
    store_irq = NULL;
    store_fired = false;
    tracked_start = (uintptr_t)&ota_relay;
    tracked_end = tracked_start + sizeof(ota_relay);
    memset(watched_fields, 0, sizeof(watched_fields));
}

static void begin(uint8_t id, const uint8_t packet[64])
{
    uint8_t hid[64];
    memcpy(hid, packet, sizeof(hid));
    hid[1] = id;
    esb_ota_relay_process_hid(hid, sizeof(hid));
}
static void simple(uint8_t type, uint8_t id)
{
    uint8_t hid[2] = {type, id};
    esb_ota_relay_process_hid(hid, sizeof(hid));
}
static void receive_tracker_packet(const uint8_t *packet, size_t length, uint32_t rx_ticks)
{
#if EXPECT_UNSAFE
    (void)rx_ticks;
    esb_ota_relay_process_tracker_packet(packet, length);
#else
    esb_ota_relay_process_tracker_packet(packet, length, rx_ticks);
#endif
}

static void status_at(uint8_t id, uint8_t state, uint16_t seq, uint32_t written, uint32_t rx_ticks)
{
    uint8_t packet[9] = {0x21, id, state, (uint8_t)(seq >> 8), (uint8_t)seq,
                         (uint8_t)written, (uint8_t)(written >> 8),
                         (uint8_t)(written >> 16), (uint8_t)(written >> 24)};
    receive_tracker_packet(packet, sizeof(packet), rx_ticks);
}
static void status(uint8_t id, uint8_t state, uint16_t seq, uint32_t written)
{
    status_at(id, state, seq, written, now_ticks + 1U);
}
static void data(uint16_t seq, uint8_t a, uint8_t b, uint8_t c)
{
    uint8_t hid[7] = {0xf3, 0, (uint8_t)(seq >> 8), (uint8_t)seq, a, b, c};
    esb_ota_relay_process_hid(hid, sizeof(hid));
}
struct result { bool has; struct esb_payload packet; };
static struct result ack_with_rx(uint8_t id, const uint8_t *rx, uint8_t length)
{
    struct result out = {0};
    out.packet.noack = true;
    esb_ota_relay_fill_ack(id, 3, &out.packet, &out.has, rx, length);
    return out;
}
static struct result ack(uint8_t id, uint16_t seq)
{
    uint8_t rx[5] = {0x21, id, 0x02, (uint8_t)(seq >> 8), (uint8_t)seq};
    return ack_with_rx(id, rx, sizeof(rx));
}
static struct result ping_ack(uint8_t id)
{
    uint8_t ping[ESB_PING_LEN] = {ESB_PING_TYPE, id};
    return ack_with_rx(id, ping, sizeof(ping));
}
static void expect_ack(struct result r, const uint8_t *expected, size_t length)
{
    assert(r.has && r.packet.pipe == 3 && !r.packet.noack);
    assert(r.packet.length == length && memcmp(r.packet.data, expected, length) == 0);
}
static void setup_ready(uint8_t id)
{
    begin(id, begin_a);
    assert(ping_ack(id).packet.data[0] == ESB_OTA_BEGIN_TYPE);
    status(id, 0x01, 0, 0);
}

static struct result preempt_ack;
static void take_ack(void) { preempt_ack = ack(0, 0); }

#if !EXPECT_UNSAFE
static void expect_begin_status(size_t index, uint8_t id, uint8_t state, uint8_t detail)
{
    assert(index < report_count && reports[index][0] == HID_OTA_STATUS);
    assert(reports[index][1] == id && reports[index][2] == state && reports[index][11] == detail);
}

static void run_begin_expiry(void)
{
    assert(begin_expire_work.scheduled && (int32_t)(now_ticks - begin_expire_work.due) >= 0);
    begin_expire_work.scheduled = false;
    begin_expire_work.work.handler(&begin_expire_work.work);
}

static void take_ping_ack(void) { preempt_ack = ping_ack(0); }
static void take_ping_ack_one(void) { preempt_ack = ping_ack(1); }
static void cancel_zero(void) { simple(0xf7, 0); }
static void confirm_verify(void) { status(0, 0x03, 0, 0); }

static void test_publication_copy(void)
{
    for (size_t byte = 1; byte <= sizeof(ota_relay.begin_body); byte++) {
        reset_world();
        watched_copy = ota_relay.begin_body;
        watched_byte = byte;
        copy_irq = take_ping_ack;
        begin(0, begin_b);
        assert(copy_fired && deferred_irqs == 1 && delivered_irqs == 1);
        expect_ack(preempt_ack, begin_ack_b, 64);
        expect_ack(ack(0, 0), begin_ack_b, 64);
        assert(radio_begins == 1 && radio_ends == 1);
    }

    reset_world();
    setup_ready(0);
    simple(0xf5, 0);
    next_spin_unlock_irq = take_ping_ack_one;
    begin(1, begin_a);
    assert(deferred_irqs == 1 && delivered_irqs == 1);
    expect_ack(preempt_ack, begin_ack_a_one, 64);
    expect_ack(ack(0, 0), verify_ack, 4);

    reset_world();
    setup_ready(0);
    simple(0xf5, 0);
    next_spin_unlock_irq = confirm_verify;
    simple(0xf6, 0);
    assert(deferred_irqs == 1 && delivered_irqs == 1);
    expect_ack(ack_with_rx(0, NULL, 0), activate_ack, 4);
}

static void test_publication_stores(void)
{
#if INSTRUMENTED
    for (uint8_t id = 0; id < 2; id++) {
        unsigned seen_fields = 0, points = 0;
        for (unsigned point = 1; point < 32; point++) {
            reset_world();
            setup_ready(0);
            simple(0xf5, 0);
            struct ota_per_tracker *t = &ota_relay.tracker[id];
            watched_fields[0] = &t->pending_cmd_type;
            watched_fields[1] = id ? &t->pending_cmd_begin_crc : NULL;
            watched_fields[2] = &t->pending_cmd_set_ticks;
            watched_fields[3] = &t->pending_cmd_send_count;
            store_target = point;
            store_irq = id ? take_ping_ack_one : take_ack;
            if (id) begin(id, begin_a);
            else simple(0xf6, 0);
            seen_fields |= store_fields;
            if (!store_fired) break;
            points++;
            assert(deferred_irqs == 1 && delivered_irqs == 1);
            expect_ack(preempt_ack, id ? begin_ack_a_one : activate_ack, id ? 64 : 4);
            expect_ack(ack(id, 0), id ? begin_ack_a_one : activate_ack, id ? 64 : 4);
        }
        assert(points >= (id ? 4u : 3u) && seen_fields == (id ? 0x0f : 0x0d));
    }
#endif
}

static void test_confirmation_preemption(void)
{
    reset_world();
    setup_ready(0);
    simple(0xf5, 0);
    next_spin_unlock_irq = take_ack;
    status(0, 0x03, 0, 0);
    assert(!next_spin_unlock_irq && deferred_irqs == 1 && delivered_irqs == 1);
    assert(!preempt_ack.has);
    simple(0xf6, 0);
    expect_ack(ack_with_rx(0, NULL, 0), activate_ack, 4);
#if INSTRUMENTED
    reset_world();
    setup_ready(0);
    simple(0xf5, 0);
    watched_fields[0] = &ota_relay.tracker[0].pending_cmd_type;
    store_target = 1;
    store_irq = take_ack;
    status(0, 0x03, 0, 0);
    assert(store_fired && deferred_irqs == 1 && delivered_irqs == 1);
    assert(!preempt_ack.has);
#endif
}

static void test_confirmations(void)
{
    static const struct { uint8_t state; bool terminal; } states[] = {
        {0x00, false}, {0x01, false}, {0x02, false}, {0x03, false},
        {0x04, true}, {0x05, false}, {0x06, true}, {0x10, true},
        {0x11, true}, {0x12, true}, {0x13, true}, {0x14, true},
        {0x15, true}, {0x7f, false},
    };
    for (unsigned command = 0; command < 3; command++) {
        for (unsigned i = 0; i < sizeof(states) / sizeof(states[0]); i++) {
            reset_world();
            if (command == 0) {
                begin(0, begin_a);
                expect_ack(ping_ack(0), begin_ack_a, 64);
            } else {
                setup_ready(0);
                simple(command == 1 ? 0xf5 : 0xf6, 0);
            }
            uint8_t s = states[i].state;
            bool confirmed = command == 0 ? s != 0 :
                             command == 1 ? (s == 3 || s == 4) : (s == 5 || s == 6);
            status(0, s, 0, 0);
            if (states[i].terminal) {
                assert(!esb_ota_relay_is_target(0));
                assert(ota_relay.tracker[0].pending_cmd_type ==
                       (confirmed ? 0 : (uint8_t)(0x23 + command)));
                assert(!ack(0, 0).has);
            } else if (confirmed) {
                assert(esb_ota_relay_is_target(0) && !ack(0, 0).has);
            } else if (command == 0) {
                expect_ack(ack(0, 0), begin_ack_a, 64);
            } else {
                expect_ack(ack(0, 0), command == 1 ? verify_ack : activate_ack, 4);
            }
        }
    }

    reset_world();
    setup_ready(0);
    simple(0xf5, 0);
    expect_ack(ack_with_rx(0, NULL, 0), verify_ack, 4);
    expect_ack(ack_with_rx(0, NULL, 0), verify_ack, 4);
    simple(0xf6, 0);
    expect_ack(ack_with_rx(0, NULL, 0), activate_ack, 4);
    status(0, 0x05, 0, 0);
    assert(confirmed_type == 0x25 && confirmed_tracker == 0 && confirmed_sends == 1);
}

static void test_timeout_and_deferral(void)
{
    reset_world();
    begin(0, begin_a);
    data(0, 0xa1, 0xb2, 0xc3);
    expect_ack(ping_ack(0), begin_ack_a, 64);
    now_ticks = 15099;
    expect_ack(ack(0, 0), begin_ack_a, 64);
    now_ticks = 15100;
    assert(!ack(0, 0).has);
    run_begin_expiry();
    assert(!esb_ota_relay_is_active() && !ack(0, 0).has);
    expect_begin_status(0, 0, OTA_STATUS_ERROR, 0);

    reset_world();
    now_ticks = 0xfffffff0u;
    begin(0, begin_a);
    now_ticks = 14983;
    expect_ack(ping_ack(0), begin_ack_a, 64);
    now_ticks = 14984;
    assert(!ack(0, 0).has);
    run_begin_expiry();
    assert(!esb_ota_relay_is_active());

    for (unsigned command = 0; command < 2; command++) {
        reset_world();
        setup_ready(0);
        data(0, 0xa1, 0xb2, 0xc3);
        simple(command ? 0xf6 : 0xf5, 0);
        const uint8_t *cmd = command ? activate_ack : verify_ack;
        expect_ack(ack_with_rx(0, NULL, 0), cmd, 4);
        uint8_t wrong[5] = {0x20, 0, 0, 0, 0};
        expect_ack(ack_with_rx(0, wrong, sizeof(wrong)), cmd, 4);
        uint8_t short_status[4] = {0x21, 0, 2, 0};
        expect_ack(ack_with_rx(0, short_status, sizeof(short_status)), cmd, 4);
        expect_ack(ack(0, 1), cmd, 4);
        expect_ack(ack(0, 0), data_a, 7);
        expect_ack(ack(0, 0), data_a, 7);
        now_ticks = 10100;
        expect_ack(ack(0, 0), data_a, 7);
        now_ticks = 10101;
        assert(!ack(0, 0).has);
        expect_ack(ack(0, 0), data_a, 7);
    }
}

static void test_ring(void)
{
    for (size_t byte = 1; byte <= 3; byte++) {
        reset_world();
        setup_ready(0);
        data(0, 0xa1, 0xb2, 0xc3);
        expect_ack(ack(0, 0), data_a, 7);
        watched_copy = ota_workspace.ring[0].data;
        watched_byte = byte;
        copy_irq = take_ack;
        data(0, 0xd4, 0xe5, 0xf6);
        assert(copy_fired && deferred_irqs == 1 && delivered_irqs == 1);
        expect_ack(preempt_ack, data_b, 7);
        expect_ack(ack(0, 0), data_b, 7);
    }
    reset_world();
    setup_ready(0);
    setup_ready(1);
    assert(!ack(0, 0).has);
    for (unsigned i = 0; i < 128; i++) data((uint16_t)i, (uint8_t)i, 0x55, 0x66);
    data(128, 0xaa, 0xbb, 0xcc);
    assert(!ack(0, 128).has);
    const uint8_t first[7] = {0x20, 1, 0, 0, 0, 0x55, 0x66};
    expect_ack(ack(1, 0), first, 7);
    const uint8_t last[7] = {0x20, 1, 0, 127, 127, 0x55, 0x66};
    expect_ack(ack(1, 127), last, 7);
    expect_ack(ack(1, 0), first, 7);
    simple(0xf7, 1);
    assert(esb_ota_relay_is_active() && !esb_ota_relay_is_target(1));
    watched_copy = ota_workspace.ring[0].data;
    watched_byte = 1;
    copy_irq = take_ack;
    data(128, 0xaa, 0xbb, 0xcc);
    assert(copy_fired && deferred_irqs == 1 && delivered_irqs == 1);
    assert(!preempt_ack.has);
    const uint8_t wrapped[7] = {0x20, 0, 0, 128, 0xaa, 0xbb, 0xcc};
    expect_ack(ack(0, 128), wrapped, 7);
    expect_ack(ack(0, 128), wrapped, 7);
    assert(!ack(0, 0).has);

    reset_world();
    setup_ready(0);
    watched_copy = ota_workspace.ring[0].data;
    watched_byte = 2;
    copy_irq = cancel_zero;
    data(0, 0xa1, 0xb2, 0xc3);
    assert(copy_fired && deferred_irqs == 1 && delivered_irqs == 1);
    assert(!esb_ota_relay_is_active() && esb_ota_relay_abort_pending(0));
    begin(0, begin_a);
    assert(!esb_ota_relay_is_active() && esb_ota_relay_abort_pending(0));
    expect_ack(ack(0, 0), abort_at_100, sizeof(abort_at_100));
    now_ticks = 10100;
    begin(0, begin_a);
    expect_ack(ping_ack(0), begin_ack_a, 64);
    status(0, 0x01, 0, 0);
    assert(!ack(0, 0).has);
    const uint8_t short_hid[] = {HID_OTA_DATA, 0xff, 0, 1, 0x42};
    const uint8_t short_ack[] = {ESB_OTA_DATA_TYPE, 0, 0, 1, 0x42};
    esb_ota_relay_process_hid(short_hid, sizeof(short_hid));
    assert(!ack(0, 0).has);
    simple(HID_OTA_VERIFY, 0);
    expect_ack(ack(0, 0), verify_ack, sizeof(verify_ack));
    expect_ack(ack(0, 1), short_ack, sizeof(short_ack));

    reset_world();
    setup_ready(1);
    uint8_t full[65] = {HID_OTA_DATA, 0xff, 0xff, 0xff};
    for (size_t i = 4; i < sizeof(full); i++) full[i] = (uint8_t)i;
    esb_ota_relay_process_hid(full, sizeof(full));
    full[0] = ESB_OTA_DATA_TYPE;
    full[1] = 1;
    expect_ack(ack(1, UINT16_MAX), full, 64);
    assert(!ack(1, OTA_TX_RING_MASK).has);
}

static void fill_capacity(void)
{
    for (uint8_t id = 0; id < 4; id++) begin(id, begin_a);
}
static void begin_one(void) { begin(1, begin_a); }
static void begin_two(void) { begin(2, begin_a); }

#if defined(CONFIG_DATA_COLLECT) && !defined(CONFIG_DATA_COLLECT_HID)
static void cancel_admission(void) { esb_ota_relay_console_cmd(0xff, "abort"); }
static void forget_admission(void) { esb_ota_forget_tracker(0); }

static void test_cdc_handoff(void)
{
    for (unsigned batch = 0; batch < 2; batch++) {
        reset_world();
        collect_active = !batch;
        collect_batch_active = batch;
        memset(ota_workspace.dc_buf, 0x5a, sizeof(ota_workspace.dc_buf));
        dc_buf_head = sizeof(ota_workspace.dc_buf) - 1;
        begin(0, begin_a);
        expect_begin_status(0, 0, OTA_STATUS_ERROR, OTA_BEGIN_DETAIL_BUSY);
        assert(raw_stops == 1 && !radio_owned && !esb_ota_relay_is_active());
        assert(!dc_buf_tail && dc_buf_head == sizeof(ota_workspace.dc_buf) - 1);
        dc_buf_tail = dc_buf_head;
        dc_fifo_reading = true;
        begin(0, begin_a);
        expect_begin_status(1, 0, OTA_STATUS_ERROR, OTA_BEGIN_DETAIL_BUSY);
        assert(!kick_cancels && !tx_disables && dc_owner == DC_OTA_NONE);
        for (size_t i = 0; i < sizeof(ota_workspace.dc_buf); i++) assert(ota_workspace.dc_buf[i] == 0x5a);
        dc_fifo_reading = false;
        setup_ready(0);
        setup_ready(1);
        assert(kick_cancels == 1 && tx_disables == 1 && dc_owner == DC_OTA_TRACKER);
        simple(HID_OTA_ABORT, 2);
        assert(dc_owner == DC_OTA_TRACKER && esb_ota_relay_is_target(0));
        simple(HID_OTA_ABORT, 0);
        assert(dc_owner == DC_OTA_TRACKER && esb_ota_relay_is_target(1));
        status(1, OTA_STATUS_COMPLETE, 0, 0);
        assert(dc_owner == DC_OTA_NONE && !esb_ota_relay_is_active());
    }

    reset_world();
    begin(0, begin_a);
    now_ticks += OTA_BEGIN_TIMEOUT_MS;
    run_begin_expiry();
    assert(dc_owner == DC_OTA_NONE);
    begin(0, begin_a);
    esb_ota_forget_tracker(0);
    assert(dc_owner == DC_OTA_NONE);
    begin(0, begin_a);
    simple(HID_OTA_ABORT, 0xff);
    assert(dc_owner == DC_OTA_NONE);

    void (*interruptions[])(void) = {cancel_admission, cancel_zero, forget_admission};
    for (size_t i = 0; i < sizeof(interruptions) / sizeof(interruptions[0]); i++) {
        reset_world();
        cancel_hook = interruptions[i];
        begin(0, begin_a);
        expect_begin_status(0, 0, OTA_STATUS_ERROR, 0);
        assert(!radio_owned && !esb_ota_relay_is_active() && dc_owner == DC_OTA_NONE);
    }
}
#endif

static void test_reservation(void)
{
    /* QUERY_INFO uses the query suspension path without disabling relay_coord. */
    reset_world();
    collect_batch_active = true;
    query_slot_busy = true;
    simple(HID_OTA_QUERY_INFO, 2);
    esb_ota_relay_console_cmd(2, "info");
    query_slot_busy = false;
    simple(HID_OTA_QUERY_INFO, stored_trackers);
    receiver_ota_active = true;
    simple(HID_OTA_QUERY_INFO, 2);
    receiver_ota_active = false;
    assert(!relay_queries && !command_count);
    simple(HID_OTA_QUERY_INFO, 2);
    assert(relay_queries == 1 && relay_suspends == 0);
    esb_ota_relay_console_cmd(2, "info");
    assert(relay_queries == 2 && relay_suspends == 0);
    assert(collect_batch_active && raw_stops == 0);

    reset_world();
    begin(0, begin_a);
    size_t before_query = command_count;
    simple(HID_OTA_QUERY_INFO, 0);
    simple(HID_OTA_QUERY_INFO, 1);
    assert(!relay_queries && command_count == before_query && esb_ota_relay_is_target(0));

    reset_world();
    radio_operation_busy = 1;
    begin(0, begin_a);
    assert(!esb_ota_relay_is_active() && radio_begins == 1 && radio_ends == 0);
    assert(radio_owned && loss_invalidations == 0 && abort_clears == 0 && !ack(0, 0).has);
    assert(relay_wait_txs == 1 && relay_suspends == 0 && relay_ends == 0);
    expect_begin_status(0, 0, OTA_STATUS_IDLE, OTA_BEGIN_DETAIL_BUSY);
    radio_operation_busy = 0;

    reset_world();
    esb_ota_relay_console_cmd(0, "abort");
    begin(0, begin_a);
    assert(!esb_ota_relay_is_active() && esb_ota_relay_abort_pending(0));
    expect_ack(ack(0, 0), abort_at_100, sizeof(abort_at_100));
    assert(abort_clears == 0 && loss_invalidations == 0);
    assert(radio_begins == 1 && radio_ends == 0 && !radio_owned);
    now_ticks = 10100;
    begin(0, begin_a);
    assert(esb_ota_relay_is_target(0) && !esb_ota_relay_abort_pending(0));
    assert(radio_begins == 2 && radio_ends == 1 && !radio_owned);
    expect_ack(ping_ack(0), begin_ack_a, 64);

    reset_world();
    esb_ota_relay_console_cmd(15, "abort");
    begin(0, begin_a);
    assert(!esb_ota_relay_is_active() && esb_ota_relay_abort_pending(15));
    assert(radio_begins == 1 && radio_ends == 0 && !radio_owned && abort_clears == 0);
    assert(!ack(0, 0).has);
    now_ticks = 10100;
    begin(0, begin_a);
    assert(esb_ota_relay_is_target(0) && !esb_ota_relay_abort_pending(15));
    assert(radio_begins == 2 && radio_ends == 1 && !radio_owned);
    expect_ack(ping_ack(0), begin_ack_a, 64);

    for (unsigned gate = 0; gate < 2; gate++) {
        reset_world();
        esb_radio_fault = gate == 0;
        receiver_ota_active = gate == 1;
        collect_active = true;
        memset(&ota_workspace, 0x5a, sizeof(ota_workspace));
        begin(0, begin_a);
        assert(!esb_ota_relay_is_active() && !ack(0, 0).has);
        data(0, 0xa1, 0xb2, 0xc3);
        simple(HID_OTA_ABORT, 0xff);
        const unsigned char *bytes = (const unsigned char *)&ota_workspace;
        for (size_t i = 0; i < sizeof(ota_workspace); i++) assert(bytes[i] == 0x5a);
        assert(radio_begins == 1 && radio_ends == 0 && !radio_owned);
        assert(loss_invalidations == 0 && abort_clears == 0 && collect_active && raw_stops == 0);
        expect_begin_status(0, 0, gate ? OTA_STATUS_IDLE : OTA_STATUS_ERROR,
                            gate ? OTA_BEGIN_DETAIL_BUSY : 0);
    }
    for (unsigned batch = 0; batch < 2; batch++) {
        reset_world();
        collect_active = !batch;
        collect_batch_active = batch;
        begin(0, begin_a);
        assert(esb_ota_relay_is_target(0) && raw_stops == 1);
        assert(!collect_active && !collect_batch_active);
        begin(1, begin_a);
        assert(esb_ota_relay_is_target(1) && raw_stops == 1);
        assert(radio_begins == 1 && radio_ends == 1 && !radio_owned);
        expect_ack(ping_ack(0), begin_ack_a, 64);
        expect_ack(ping_ack(1), begin_ack_a_one, 64);
        simple(HID_OTA_ABORT, 0xff);
        assert(!collect_active && !collect_batch_active);
    }
    reset_world();
    collect_active = raw_stop_timeout = true;
    memset(&ota_workspace, 0x5a, sizeof(ota_workspace));
    ota_workspace.ring[0] = (struct ota_tx_entry){.data = {0, 0, 0x5a}, .length = 5};
    begin(0, begin_a);
    expect_begin_status(0, 0, OTA_STATUS_TIMEOUT, 0);
    assert(!esb_ota_relay_is_active() && !collect_active && !radio_owned);
    assert(raw_stops == 1 && !ack(0, 0).has);
    assert(ota_workspace.ring[0].length == 5);
    /* Starting after staging reuse must reject old slot bytes, even for a hole below ring_head. */
    raw_stop_timeout = false;
    setup_ready(0);
    data(1, 0xa1, 0xb2, 0xc3);
    assert(!ack(0, 0).has);
    const uint8_t fresh[] = {ESB_OTA_DATA_TYPE, 0, 0, 1, 0xa1, 0xb2, 0xc3};
    expect_ack(ack(0, 1), fresh, sizeof(fresh));

#if defined(CONFIG_RELAY)
    /* Admitting a first target suspends relay; finishing the last target arms
     * the post-OTA cooldown across terminal status, abort, expiry and forget. */
    reset_world();
    begin(2, begin_a);
    assert(esb_ota_relay_is_active() && esb_ota_relay_is_target(2));
    assert(relay_wait_txs == 1 && relay_suspends == 1 && last_relay_suspend_ms == ESB_RELAY_OTA_BEGIN_HOLD_MS);
    assert(relay_ends == 0);
    begin(3, begin_a);
    assert(esb_ota_relay_is_target(3) && relay_suspends == 1);
    assert(ping_ack(2).packet.data[0] == ESB_OTA_BEGIN_TYPE);
    assert(ping_ack(3).packet.data[0] == ESB_OTA_BEGIN_TYPE);
    status(2, OTA_STATUS_COMPLETE, 0, 0);
    assert(esb_ota_relay_is_active() && relay_ends == 0);
    status(3, OTA_STATUS_COMPLETE, 0, 0);
    assert(!esb_ota_relay_is_active() && relay_ends == 1);

    reset_world();
    begin(1, begin_a);
    now_ticks += OTA_BEGIN_TIMEOUT_MS;
    run_begin_expiry();
    assert(!esb_ota_relay_is_active() && relay_ends == 1);

    reset_world();
    begin(1, begin_a);
    esb_ota_forget_tracker(1);
    assert(!esb_ota_relay_is_active() && relay_ends == 1);

    reset_world();
    begin(1, begin_a);
    simple(HID_OTA_ABORT, 0xFF);
    assert(!esb_ota_relay_is_active() && relay_ends == 1);
#endif

    reset_world();
    radio_begin_hook = fill_capacity;
    begin(4, begin_b);
    assert(esb_ota_relay_is_active());
    for (uint8_t id = 0; id < 4; id++) assert(esb_ota_relay_is_target(id));
    assert(!esb_ota_relay_is_target(4));
    expect_begin_status(0, 4, OTA_STATUS_IDLE, OTA_BEGIN_DETAIL_BUSY);
    assert(radio_begins == 2 && radio_ends == 1 && !radio_owned);
    begin(0, begin_b);
    assert(ota_relay.num_targets == 4 && esb_ota_relay_is_target(0));
    assert(radio_begins == 2 && radio_ends == 1);
    expect_begin_status(1, 0, OTA_STATUS_IDLE, OTA_BEGIN_DETAIL_BUSY);
    expect_ack(ping_ack(0), begin_ack_a, 64);

    reset_world();
    radio_begin_hook = begin_one;
    begin(0, begin_b);
    assert(!esb_ota_relay_is_target(0) && esb_ota_relay_is_target(1));
    expect_begin_status(0, 0, OTA_STATUS_IDLE, OTA_BEGIN_DETAIL_BUSY);
    assert(radio_begins == 2 && radio_ends == 1 && !radio_owned);
    assert(!ack(0, 0).has);
    expect_ack(ping_ack(1), begin_ack_a_one, 64);
    begin(0, begin_b);
    assert(!esb_ota_relay_is_target(0) && esb_ota_relay_is_target(1));
    expect_begin_status(1, 0, OTA_STATUS_IDLE, OTA_BEGIN_DETAIL_BUSY);
    begin(0, begin_a);
    assert(esb_ota_relay_is_target(0) && esb_ota_relay_is_target(1));
    expect_ack(ping_ack(0), begin_ack_a, 64);

    reset_world();
    setup_ready(0);
    next_spin_unlock_irq = cancel_zero;
    begin(1, begin_a);
    assert(!next_spin_unlock_irq && deferred_irqs == 1 && delivered_irqs == 1);
    assert(esb_ota_relay_is_active() && esb_ota_relay_is_target(1));
    assert(esb_ota_relay_abort_pending(0) && abort_clears == 2);
    assert(radio_begins == 1 && radio_ends == 1 && !radio_owned);
    assert(radio_claims == 1 && radio_releases == 1 && loss_invalidations == 1);
    expect_ack(ack(0, 0), abort_at_100, sizeof(abort_at_100));
    expect_ack(ping_ack(1), begin_ack_a_one, 64);

    for (unsigned at = 1; at <= 2; at++) {
        reset_world();
        setup_ready(0);
        spin_entries = 0;
        spin_entry_at = at;
        spin_entry_irq = cancel_zero;
        begin(1, begin_a);
        assert(!spin_entry_irq && esb_ota_relay_abort_pending(0));
        assert(!esb_ota_relay_is_target(0) && !radio_owned);
        expect_ack(ack(0, 0), abort_at_100, sizeof(abort_at_100));
        assert(esb_ota_relay_is_target(1));
        assert(radio_begins == 1 && radio_ends == 1 && abort_clears == 2);
        expect_ack(ping_ack(1), begin_ack_a_one, 64);
    }
}

static void test_batch_begin(void)
{
    for (uint8_t first = 0; first < MAX_TRACKERS; first += OTA_MAX_PARALLEL) {
        reset_world();
        uint8_t end = MIN(first + OTA_MAX_PARALLEL, MAX_TRACKERS);
        for (uint8_t id = first; id < end; id++) {
            begin(id, begin_a);
        }
        uint8_t expected[sizeof(begin_ack_a)];
        memcpy(expected, begin_ack_a, sizeof(expected));
        for (uint8_t id = first; id < end; id++) {
            expected[1] = id;
            expected[63] = crc8_ccitt(0, expected, 63);
            expect_ack(ping_ack(id), expected, sizeof(expected));
        }
        for (uint8_t id = end; id > first;) {
            --id;
            expected[1] = id;
            expected[63] = crc8_ccitt(0, expected, 63);
            expect_ack(ack(id, 0), expected, sizeof(expected));
            status(id, OTA_STATUS_COMPLETE, 0, 0);
            assert(confirmed_type == ESB_OTA_BEGIN_TYPE && confirmed_sends == 2);
            assert(!esb_ota_relay_is_target(id));
        }
        assert(!esb_ota_relay_is_active());
    }
}

static void test_begin_duplicate_and_late(void)
{
    reset_world();
    begin(0, begin_a);
    expect_ack(ping_ack(0), begin_ack_a, 64);
    now_ticks = 150;
    begin(0, begin_a);
    assert(report_count == 0 && abort_clears == 1 && relay_suspends == 1);
    assert(ota_relay.tracker[0].pending_cmd_set_ticks == 100);
    assert(ota_relay.tracker[0].pending_cmd_send_count == 1);
    expect_ack(ack(0, 0), begin_ack_a, 64);

    status(0, OTA_STATUS_READY, 0, 0);
    data(0, 0xa1, 0xb2, 0xc3);
    status(0, OTA_STATUS_RECEIVING, 1, 3);
    assert(!ack(0, 1).has);
    simple(HID_OTA_VERIFY, 0);
    begin(0, begin_a);
    assert(report_count == 2 && ota_relay.tracker[0].next_seq == 1);
    expect_ack(ack(0, 1), verify_ack, 4);
    begin(1, begin_a);
    expect_begin_status(2, 1, OTA_STATUS_IDLE, OTA_BEGIN_DETAIL_BUSY);
    assert(!esb_ota_relay_is_target(1));

    reset_world();
    begin(0, begin_a);
    expect_ack(ping_ack(0), begin_ack_a, 64);
    now_ticks = 3100;
    begin(1, begin_a);
    now_ticks = 15100;
    run_begin_expiry();
    expect_begin_status(0, 0, OTA_STATUS_ERROR, 0);
    assert(!esb_ota_relay_is_target(0) && esb_ota_relay_is_target(1));
    /* A late BEGIN retry for an expired target must not re-admit it into the same batch. */
    begin(0, begin_a);
    assert(!esb_ota_relay_is_target(0) && esb_ota_relay_is_target(1) && !ack(0, 0).has);
    expect_begin_status(1, 0, OTA_STATUS_ERROR, 0);
    status(0, OTA_STATUS_READY, 0, 0);
    assert(report_count == 2 && !ack(0, 0).has);
    size_t command_before = command_count;
    simple(HID_OTA_ABORT, 0);
    assert(command_count == command_before && !esb_ota_relay_abort_pending(0));
    now_ticks = 18100;
    run_begin_expiry();
    assert(!esb_ota_relay_is_active());
    expect_begin_status(2, 1, OTA_STATUS_ERROR, 0);
    for (size_t i = 0; i < command_count; i++) {
        assert(commands[i].flag != ESB_PONG_FLAG_OTA_ABORT);
    }
    /* Once the batch ends, a new session can admit tracker 0 again. */
    begin(0, begin_a);
    assert(esb_ota_relay_is_target(0));
    expect_ack(ping_ack(0), begin_ack_a, 64);
}

static void test_cancellation(void)
{
    reset_world();
    setup_ready(0);
    simple(0xf7, 0);
    assert(!esb_ota_relay_is_active() && esb_ota_relay_abort_pending(0));
    expect_ack(ack(0, 0), abort_at_100, sizeof(abort_at_100));
    now_ticks = 10099;
    assert(esb_ota_relay_abort_pending(0) && ack(0, 0).has);
    now_ticks = 10100;
    assert(!esb_ota_relay_abort_pending(0) && !ack(0, 0).has);

    reset_world();
    now_ticks = 0xfffffff0u;
    esb_ota_relay_console_cmd(2, "abort");
    now_ticks = 9983;
    assert(esb_ota_relay_abort_pending(2));
    now_ticks = 9984;
    assert(!esb_ota_relay_abort_pending(2));

    reset_world();
    setup_ready(0);
    setup_ready(1);
    simple(0xf7, 0xff);
    assert(!esb_ota_relay_is_active());
    assert(esb_ota_relay_abort_pending(0) && esb_ota_relay_abort_pending(1));
    assert(ack(0, 0).has && ack(1, 0).has);
    esb_ota_forget_tracker(0);
    assert(!esb_ota_relay_abort_pending(0) && esb_ota_relay_abort_pending(1));
    begin(1, begin_a);
    assert(!esb_ota_relay_is_active() && !esb_ota_relay_is_target(1));
    assert(esb_ota_relay_abort_pending(1) && abort_clears == 2 && !radio_owned);
    assert(!ack(0, 0).has && ack(1, 0).has);
    now_ticks = 10100;
    begin(1, begin_a);
    assert(esb_ota_relay_is_target(1) && !esb_ota_relay_abort_pending(1));
    assert(abort_clears == 3);
    expect_ack(ping_ack(1), begin_ack_a_one, 64);

    reset_world();
    setup_ready(0);
    setup_ready(1);
    simple(0xf7, 0);
    assert(esb_ota_relay_is_target(1) && !esb_ota_relay_is_target(0));
    assert(esb_ota_relay_abort_pending(0));
    begin(0, begin_a);
    assert(esb_ota_relay_is_target(0) && esb_ota_relay_is_target(1));
    assert(!esb_ota_relay_abort_pending(0) && abort_clears == 3);
    assert(radio_begins == 1 && radio_ends == 1 && !radio_owned);
    expect_ack(ping_ack(0), begin_ack_a, 64);

    for (size_t byte = 1; byte <= sizeof(ota_relay.tracker[0]); byte++) {
        reset_world();
        setup_ready(0);
        simple(0xf7, 0);
        watched_copy = &ota_relay.tracker[0];
        watched_byte = byte;
        copy_irq = take_ack;
        esb_ota_forget_tracker(0);
        assert(copy_fired && deferred_irqs == 1 && delivered_irqs == 1);
        assert(!preempt_ack.has && !esb_ota_relay_abort_pending(0));
        begin(0, begin_a);
        expect_ack(ping_ack(0), begin_ack_a, 64);
    }

    reset_world();
    setup_ready(0);
    setup_ready(1);
    watched_source = ota_relay.target_ids;
    watched_byte = 1;
    copy_irq = begin_two;
    simple(0xf7, 0xff);
    assert(copy_fired && deferred_irqs == 1 && delivered_irqs == 1);
    assert(!esb_ota_relay_is_active() && !esb_ota_relay_is_target(2));
    assert(esb_ota_relay_abort_pending(0) && esb_ota_relay_abort_pending(1));
    assert(radio_begins == 2 && radio_ends == 1 && !radio_owned && abort_clears == 2);
    expect_ack(ack(0, 0), abort_at_100, sizeof(abort_at_100));
    assert(!ack(2, 0).has);
}

static void test_forwarding_and_external_calls(void)
{
    reset_world();
    setup_ready(0);
    setup_ready(1);
    data(0, 0xa1, 0xb2, 0xc3);
    data(1, 0xd4, 0xe5, 0xf6);
    status(0, 0x06, 0x0102, 0x44332211);
    const uint8_t terminal[16] = {0xf4, 0, 0x06, 0x01, 0x02, 0x11, 0x22,
                                  0x33, 0x44, 2, 2, 0, 0, 0, 0, 0};
    assert(report_count == 3 && memcmp(reports[2], terminal, 16) == 0);
    assert(!esb_ota_relay_is_target(0) && esb_ota_relay_is_target(1));
    status(1, 0x06, 0, 0);
    const uint8_t last_terminal[16] = {0xf4, 1, 0x06, 0, 0, 0, 0, 0, 0, 2, 1, 0, 0, 0, 0, 0};
    assert(report_count == 4 && memcmp(reports[3], last_terminal, 16) == 0);
    assert(!esb_ota_relay_is_active());

    reset_world();
    setup_ready(0);
    assert(report_count == 1);
    now_ticks = 129;
    status(0, 1, 0, 0);
    assert(report_count == 1);
    now_ticks = 130;
    status(0, 1, 0, 0);
    assert(report_count == 2);
    const uint8_t ready[16] = {0xf4, 0, 1, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0};
    assert(memcmp(reports[1], ready, 16) == 0);

    uint8_t fw[66] = {0x22, 0};
    for (unsigned i = 2; i < 66; i++) fw[i] = (uint8_t)i;
    receive_tracker_packet(fw, sizeof(fw), now_ticks);
    assert(work_submits == 1 && submitted_work);
    submitted_work->handler(submitted_work);
    assert(sleeps == 6 && report_count == 8);
    const uint8_t fw_first[16] = {0xf1, 0, 0, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14};
    const uint8_t fw_last[16] = {0xf1, 0, 5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    assert(memcmp(reports[2], fw_first, 16) == 0);
    assert(memcmp(reports[7], fw_last, 16) == 0);
    esb_ota_relay_console_cmd(0, "status");
    size_t before_query = command_count;
    esb_ota_relay_console_cmd(0, "info");
    assert(print_calls == 2 && command_count == before_query);
    assert(log_calls > 0);

    unsigned int key = irq_lock();
    assert(esb_ota_relay_is_active() && esb_ota_relay_is_target(0));
    assert(!esb_ota_relay_abort_pending(0) && irq_mask);
    irq_unlock(key);
}

static void run_fw_info_work(void)
{
    assert(submitted_work);
    struct k_work *work = submitted_work;
    submitted_work = NULL;
    work->handler(work);
}

#define CONFIG_BUILD_OUTPUT_UF2 1
#define RCV_OTA_USE_MCUBOOT 0
#define RCV_OTA_FLASH_BASE 0x1000
#define RCV_BOARD_TARGET_STRING "ria_r1/nrf52840"
#define FW_VERSION_MAJOR 1
#define FW_VERSION_MINOR 2
#define FW_VERSION_PATCH 3
#define BUILD_YEAR 2026
#define BUILD_MONTH 12
#define BUILD_DAY 17
#define BUILD_HOUR 13
#define BUILD_MIN 4
#define BUILD_SEC 26
static uint32_t uf2_version;
static uint32_t sys_uf2_version(void) { return uf2_version; }
#include "receiver_info.inc"

static void check_info_reports(const uint8_t *packet, const uint8_t version[4])
{
    assert(report_count == 6 && sleeps == 6);
    uint8_t payload[78] = {0};
    memcpy(payload, packet + 2, 64);
    memcpy(payload + 65, version, 4);
    for (unsigned i = 0; i < 6; ++i) {
        assert(reports[i][0] == 0xf1 && reports[i][1] == packet[1] && reports[i][2] == i);
        assert(!memcmp(reports[i] + 3, payload + i * 13, 13));
    }
    assert(!irq_mask && !spin_depth && !radio_owned && !command_count);
}

static void test_fw_info_versions(const char *input)
{
    const uint8_t none[4] = {0}, version[4] = {0xb1, 0, 11, 2};
    uint8_t packet[71] = {0x22, 0xfe, 1, 2, 3, 0x0d, 0x91, 0x68, 0x8d,
                          0x45, 0x23, 1, 0, 1, 1, [64] = 1};
    memcpy(packet + 15, "ria_r1/nrf52840", sizeof("ria_r1/nrf52840"));
    packet[65] = crc8_ccitt(0, packet, 65);
    reset_world();
    uf2_version = 0;
    rcv_ota_send_fw_info();
    check_info_reports(packet, none);
    reset_world();
    uf2_version = 0x000b02;
    rcv_ota_send_fw_info();
    check_info_reports(packet, version);
    if (input) assert(fwrite(reports, 16, 6, stdout) == 6);

    reset_world();
    packet[1] = 3;
    packet[65] = crc8_ccitt(0, packet, 65);
    memcpy(packet + 67, version, 4);
    size_t len = sizeof(packet);
    if (input && strcmp(input, "-")) {
        FILE *file = fopen(input, "rb");
        assert(file);
        len = fread(packet, 1, sizeof(packet), file);
        assert((len == 66 || len == 71) && fgetc(file) == EOF && !ferror(file));
        fclose(file);
        assert(packet[0] == 0x22 && packet[1] < MAX_TRACKERS);
        assert(packet[65] == crc8_ccitt(0, packet, 65));
    }
    receive_tracker_packet(packet, len, now_ticks);
    run_fw_info_work();
    check_info_reports(packet, len == 71 ? packet + 67 : none);
    if (input) assert(fwrite(reports, 16, 6, stdout) == 6);

    for (size_t n = 66; n <= 71; ++n) {
        reset_world();
        if (n == 71) packet[67] = 0xb2;
        receive_tracker_packet(packet, n, now_ticks);
        run_fw_info_work();
        check_info_reports(packet, none);
    }
}

static void receive_fw_info(uint8_t id, uint8_t tag)
{
    uint8_t packet[66] = {0x22, id};
    for (unsigned i = 2; i < sizeof(packet); i++) packet[i] = tag + i;
    receive_tracker_packet(packet, sizeof(packet), now_ticks);
}

static void expect_fw_info(unsigned first, uint8_t id, uint8_t tag, unsigned chunks)
{
    assert(report_count >= first + chunks);
    for (unsigned i = 0; i < chunks; i++) {
        uint8_t expected[16] = {0xf1, id, (uint8_t)i};
        for (unsigned j = 0; j < 13 && 2 + 13 * i + j < 66; j++) {
            expected[3 + j] = tag + 2 + 13 * i + j;
        }
        assert(memcmp(reports[first + i], expected, sizeof(expected)) == 0);
    }
}

static unsigned fw_info_interleave_at;
static uint8_t fw_info_forget_id;
static void receive_fw_b(void) { receive_fw_info(1, 80); }
static void receive_fw_c(void) { receive_fw_info(2, 160); }

static void interleave_fw_info(void)
{
    if (sleeps != fw_info_interleave_at) return;
    sleep_hook = NULL;
    request_interrupt(receive_fw_b);
    request_interrupt(receive_fw_c);
    if (fw_info_forget_id < MAX_TRACKERS) esb_ota_forget_tracker(fw_info_forget_id);
}

static void test_fw_info_mailbox(void)
{
    for (unsigned at = 1; at <= 6; at++) {
        reset_world();
        receive_fw_info(0, 0);
        fw_info_interleave_at = at;
        fw_info_forget_id = MAX_TRACKERS;
        sleep_hook = interleave_fw_info;
        run_fw_info_work();
        assert(report_count == 6 && work_submits == 2 && delivered_irqs == 2);
        expect_fw_info(0, 0, 0, 6);
        run_fw_info_work();
        assert(report_count == 12 && !submitted_work);
        expect_fw_info(6, 1, 80, 6);
    }

    for (uint8_t forgotten = 0; forgotten < 2; forgotten++) {
        reset_world();
        receive_fw_info(0, 0);
        fw_info_interleave_at = 2;
        fw_info_forget_id = forgotten;
        sleep_hook = interleave_fw_info;
        run_fw_info_work();
        unsigned a_chunks = forgotten == 0 ? 2 : 6;
        assert(report_count == a_chunks);
        expect_fw_info(0, 0, 0, a_chunks);
        run_fw_info_work();
        assert(report_count == (forgotten == 0 ? 8 : 6) && !submitted_work);
        if (forgotten == 0) expect_fw_info(2, 1, 80, 6);
    }
}

static void test_begin_waits_for_ping(void)
{
    reset_world();
    begin(0, begin_a);
    data(0, 0xa1, 0xb2, 0xc3);
    simple(HID_OTA_VERIFY, 0);
    simple(HID_OTA_ACTIVATE, 0);
    status(0, OTA_STATUS_READY, 1, 3);
    status(0, OTA_STATUS_ERROR, 0, 0);
    assert(!ack(0, 0).has && !report_count && esb_ota_relay_is_target(0));

    now_ticks = 110;
    expect_ack(ping_ack(0), begin_ack_a, 64);
    status_at(0, OTA_STATUS_READY, 1, 3, 109);
    status_at(0, OTA_STATUS_ERROR, 0, 0, 110);
    assert(!report_count && esb_ota_relay_is_target(0));
    expect_ack(ack(0, 0), begin_ack_a, 64);
    now_ticks++;
    status_at(0, OTA_STATUS_READY, 0, 0, now_ticks);
    expect_begin_status(0, 0, OTA_STATUS_READY, 0);
    assert(confirmed_type == ESB_OTA_BEGIN_TYPE && confirmed_sends == 2);
    expect_ack(ack(0, 0), data_a, 7);

    reset_world();
    now_ticks = UINT32_MAX;
    begin(0, begin_a);
    expect_ack(ping_ack(0), begin_ack_a, 64);
    now_ticks = 0;
    status_at(0, OTA_STATUS_BOARD_MISMATCH, 0, 0, now_ticks);
    expect_begin_status(0, 0, OTA_STATUS_BOARD_MISMATCH, 0);
    assert(!esb_ota_relay_is_target(0));

    reset_world();
    begin(0, begin_a);
    expect_ack(ping_ack(0), begin_ack_a, 64);
    now_ticks += 15000U;
    status_at(0, OTA_STATUS_READY, 0, 0, now_ticks);
    assert(!report_count && !ack(0, 0).has);
    run_begin_expiry();
    expect_begin_status(0, 0, OTA_STATUS_ERROR, 0);
    assert(!esb_ota_relay_is_target(0));
#if !defined(CONFIG_RELAY)
    assert(relay_wait_txs == 0 && relay_suspends == 0 && relay_ends == 0);
#endif
}
#endif

#if EXPECT_UNSAFE
static void test_expected_unsafe(void)
{
    static const uint8_t mixed[64] = {
        [0] = 0x24, [2] = 0x40, [6] = 0x44, [7] = 0x33,
        [8] = 0x22, [9] = 0x11, [11] = 1, [12] = 1,
        [13] = 'A', [61] = 0x34, [62] = 0x12, [63] = 0x86,
    };
    reset_world();
    begin(0, begin_a);
    expect_ack(ack(0, 0), begin_ack_a, 64);
    watched_copy = ota_relay.tracker[0].pending_cmd_data;
    watched_byte = 1;
    copy_irq = take_ack;
    simple(0xf5, 0);
    assert(copy_fired && deferred_irqs == 0 && delivered_irqs == 1);
    expect_ack(preempt_ack, mixed, sizeof(mixed));
    expect_ack(ack_with_rx(0, NULL, 0), verify_ack, 4);
}
#endif

static void test_data_crc32_negotiation(void)
{
    reset_world();
    setup_ready(0);
    setup_ready(1);

    uint8_t hid[64] = {HID_OTA_DATA, 0xff, 0, 0};
    for (size_t i = 4; i < sizeof(hid); i++) hid[i] = (uint8_t)(0xA0 + i);
    esb_ota_relay_process_hid(hid, sizeof(hid));

    /* Full 13-byte status with valid CRC-8 and capability bit selects 0x26. */
    uint8_t cap_status[OTA_STATUS_PACKET_SIZE] = {
        ESB_OTA_STATUS_TYPE, 0, OTA_STATUS_RECEIVING, 0, 0, 0, 0, 0, 0,
        OTA_STATUS_CAP_DATA_CRC32, 0, 0, 0,
    };
    cap_status[12] = crc8_ccitt(0, cap_status, 12);

    /* Corrupted 13-byte status (bad CRC-8) must neither enable CRC32 nor advance seq. */
    uint8_t bad_status[OTA_STATUS_PACKET_SIZE];
    memcpy(bad_status, cap_status, sizeof(bad_status));
    bad_status[1] = 1;
    bad_status[4] = 5;
    bad_status[12] ^= 0xFF;
    assert(!ack_with_rx(1, bad_status, sizeof(bad_status)).has);
    assert(ota_relay.tracker[1].next_seq == 0 && !ota_relay.tracker[1].data_crc32);
    size_t before_reports = report_count;
    receive_tracker_packet(bad_status, sizeof(bad_status), now_ticks + 1U);
    assert(report_count == before_reports);

    /* Tracker 0 advertises CRC32 -> gets 68-byte 0x26 packet with LE IEEE CRC32. */
    uint8_t expected_crc[68];
    expected_crc[0] = ESB_OTA_DATA_CRC32_TYPE;
    expected_crc[1] = 0;
    memcpy(&expected_crc[2], &hid[2], 62);
    sys_put_le32(crc32_ieee(&hid[2], 62), &expected_crc[64]);
    expect_ack(ack_with_rx(0, cap_status, sizeof(cap_status)), expected_crc, sizeof(expected_crc));

    /* Tracker 1 is legacy (byte[9] == 0) -> gets 64-byte 0x20 packet from same ring. */
    uint8_t legacy_status[OTA_STATUS_PACKET_SIZE] = {
        ESB_OTA_STATUS_TYPE, 1, OTA_STATUS_RECEIVING, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    };
    legacy_status[12] = crc8_ccitt(0, legacy_status, 12);
    uint8_t expected_legacy[64];
    expected_legacy[0] = ESB_OTA_DATA_TYPE;
    expected_legacy[1] = 1;
    memcpy(&expected_legacy[2], &hid[2], 62);
    expect_ack(ack_with_rx(1, legacy_status, sizeof(legacy_status)), expected_legacy, sizeof(expected_legacy));
}

int main(int argc, char **argv)
{
    (void)argv;
    assert(argc == 1 || argc == 2 || (argc == 3 && !strcmp(argv[1], "fw-info")));
#if EXPECT_UNSAFE
    test_expected_unsafe();
    puts("OTA relay expected-unsafe mixed ACK observed");
#else
    test_fw_info_versions(argc == 3 ? argv[2] : NULL);
    if (argc == 3) return 0;
    test_begin_waits_for_ping();
    if (argc == 2) {
        puts("OTA relay normal-PING admission replay passed");
        return 0;
    }
    test_publication_copy();
    test_publication_stores();
    test_confirmation_preemption();
    test_confirmations();
    test_timeout_and_deferral();
    test_ring();
    test_data_crc32_negotiation();
    test_batch_begin();
    test_reservation();
#if defined(CONFIG_DATA_COLLECT) && !defined(CONFIG_DATA_COLLECT_HID)
    test_cdc_handoff();
#endif
    test_begin_duplicate_and_late();
    test_cancellation();
    test_forwarding_and_external_calls();
    test_fw_info_mailbox();
    reset_world();
    uint8_t receiver_info[66] = {0x22, 0xfe};
    for (unsigned i = 2; i < sizeof(receiver_info); i++) receiver_info[i] = 80 + i;
    ota_send_fw_info(receiver_info, sizeof(receiver_info));
    assert(report_count == 6 && sleeps == 6);
    expect_fw_info(0, 0xfe, 80, 6);
    assert(!irq_mask && !spin_depth && !pending_irq && !radio_owned);
    puts("OTA relay production replay passed");
#endif
    return 0;
}
