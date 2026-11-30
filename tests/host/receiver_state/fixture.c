#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <stdarg.h>
#include "connection/tracker_roster.h"
#include "system/system.h"

typedef int32_t atomic_t;
typedef int32_t atomic_val_t;
#define ATOMIC_INIT(x) (x)
#define BIT(x) (1u << (x))
#define MIN(a,b) ((a) < (b) ? (a) : (b))
#define MAX(a,b) ((a) > (b) ? (a) : (b))
#define K_FOREVER 0
#define K_NO_WAIT 0
static void log_message(const char *format, ...) { (void)format; }
#define LOG_INF(...) log_message(__VA_ARGS__)
#define LOG_DBG(...) log_message(__VA_ARGS__)
static unsigned warning_count;
static void log_warning(const char *format, ...)
{
	warning_count++;
	if (getenv("PAIRING_WARNING_TRACE")) {
		va_list args;
		va_start(args, format);
		fputs("WARN: ", stdout);
		vprintf(format, args);
		putchar('\n');
		va_end(args);
	}
}
#define LOG_WRN(...) log_warning(__VA_ARGS__)
#define LOG_ERR(...) log_message(__VA_ARGS__)
static atomic_val_t atomic_get(const atomic_t *v) { return *v; }
static void atomic_set(atomic_t *v, atomic_val_t x) { *v = x; }
static void atomic_or(atomic_t *v, atomic_val_t x) { *v |= x; }
static void atomic_and(atomic_t *v, atomic_val_t x) { *v &= x; }
static void atomic_inc(atomic_t *v) { *v = (uint32_t)*v + 1u; }
static unsigned irq_depth, mutex_depth;
static uint64_t now_ms;
static void preempt(void);
static unsigned irq_lock(void) { preempt(); unsigned key = irq_depth; irq_depth++; return key; }
static void irq_unlock(unsigned key) { assert(irq_depth == key + 1); irq_depth = key; preempt(); }
static int tracker_store_lock, esb_pairing_msgq;
static int tdma_membership_wake;
static unsigned membership_wakes;
static void k_sem_give(int *sem) { assert(sem == &tdma_membership_wake && !irq_depth); membership_wakes++; }
static void k_mutex_lock(int *lock, int timeout) { (void)lock; (void)timeout; assert(!irq_depth && !mutex_depth); mutex_depth++; }
static void k_mutex_unlock(int *lock) { (void)lock; assert(mutex_depth == 1 && !irq_depth); mutex_depth--; }
static int64_t k_uptime_get(void) { return now_ms; }
static uint32_t k_uptime_get_32(void) { return now_ms; }
static uint32_t k_uptime_ticks(void) { return (uint32_t)(now_ms * 32768 / 1000); }
static uint32_t k_ticks_to_ms_ceil32(uint32_t ticks)
{
    return (uint32_t)(((uint64_t)ticks * 1000 + 32767) / 32768);
}
static void k_msleep(unsigned ms) { assert(!irq_depth); now_ms += ms; }
static void k_msgq_purge(int *q);
static uint64_t mock_device_addr;
struct mock_ficr { uint64_t DEVICEADDR[1]; };
#define NRF_FICR ((struct mock_ficr *)&mock_device_addr)
static uint8_t crc8_ccitt(uint8_t crc, const uint8_t *data, size_t len)
{
	while (len--) {
		crc ^= *data++;
		for (unsigned bit = 0; bit < 8; ++bit) {
			crc = (uint8_t)((crc << 1) ^ ((crc & 0x80) ? 0x07 : 0));
		}
	}
	return crc;
}
static const char *esb_pong_flag_name(uint8_t flag) { (void)flag; return "fixture"; }
uint8_t stored_trackers;
uint64_t stored_tracker_addr[MAX_TRACKERS];
static unsigned rssi[MAX_TRACKERS], ota[MAX_TRACKERS], collection[MAX_TRACKERS];
static unsigned raw_arq, pairing_invalidations, pairing_invalidated_bits;
static unsigned cleanup_calls, recalc_calls;
static int collection_target = -1;
static unsigned led_calls;
static enum sys_led_pattern connection_led;
void set_led(enum sys_led_pattern pattern, int priority)
{
	assert(!irq_depth && mutex_depth);
	if (priority == SYS_LED_PRIORITY_CONNECTION) {
		assert(pattern == SYS_LED_PATTERN_SHORT || pattern == SYS_LED_PATTERN_OFF);
		connection_led = pattern;
	} else {
		assert(pattern == SYS_LED_PATTERN_ONESHOT_PROGRESS && priority == SYS_LED_PRIORITY_HIGHEST);
		led_calls++;
	}
}
static void hid_reset_rssi_smooth(uint8_t id) { assert(irq_depth); rssi[id] = 0; }
static void esb_ota_forget_tracker(uint8_t id) { assert(!irq_depth && mutex_depth); ota[id] = 0; }
static bool esb_ota_relay_is_active(void) { return false; }
static void data_collect_forget_tracker(uint8_t id) { assert(!irq_depth && mutex_depth); collection[id] = 0; }
static bool data_collect_is_target(uint8_t id) { return collection_target == id; }
static void raw_arq_reset(void) { raw_arq = 0; }
static void tracker_events_pairing_invalidate(uint32_t bits)
{
	assert(irq_depth);
	pairing_invalidations++;
	pairing_invalidated_bits |= bits;
}
static void tracker_events_pairing_cleanup(void) { assert(!irq_depth); cleanup_calls++; }
static void tdma_recalculate(bool forced) { assert(forced && !irq_depth && mutex_depth); recalc_calls++; }
static void test_all_invalidate(void);

/* PRODUCTION_DECLARATIONS */

#ifdef TEST_PAIRING
/* Model the queue boundary while executing the actual worker and parser. */
static struct pairing_event queued_pairs[2];
static unsigned queued_pair_count;
static int k_msgq_get(int *q, struct pairing_event *event, int timeout)
{
	assert(q == &esb_pairing_msgq && timeout == K_NO_WAIT && mutex_depth);
	if (!queued_pair_count) return -ENOMSG;
	*event = queued_pairs[0];
	if (--queued_pair_count) queued_pairs[0] = queued_pairs[1];
	return 0;
}
static void enqueue_pair(const uint8_t packet[8])
{
	assert(queued_pair_count < 2);
	memcpy(queued_pairs[queued_pair_count++].packet, packet, sizeof(queued_pairs[0].packet));
}
#endif
static void k_msgq_purge(int *q)
{
	assert(q == &esb_pairing_msgq && !irq_depth && mutex_depth);
#ifdef TEST_PAIRING
	queued_pair_count = 0;
#endif
}

static void test_all_invalidate(void) { atomic_set(&test_all_state_valid, 0); }
struct tuple { int16_t sens[3]; uint8_t axis, command, arg; uint16_t turns; };
static struct tuple old_tuple, new_tuple;
static bool observe_tuple;
static unsigned preempt_checks;
static struct tuple capture(void)
{
	struct tuple t = {0};
	for (unsigned i = 0; i < 3; i++) t.sens[i] = tracker_slots[0].pending_sens_data[i];
	t.axis = tracker_slots[0].pending_sens_auto_axis; t.turns = tracker_slots[0].pending_sens_auto_revolutions;
	t.command = tracker_slots[0].tracker_remote_command; t.arg = tracker_slots[0].pending_cmd_arg;
	return t;
}
static bool same_tuple(struct tuple a, struct tuple b)
{
	return memcmp(a.sens, b.sens, sizeof(a.sens)) == 0 && a.axis == b.axis &&
		a.turns == b.turns && a.command == b.command && a.arg == b.arg;
}
static void preempt(void)
{
	if (observe_tuple && !irq_depth) {
		struct tuple t = capture();
		assert(same_tuple(t, old_tuple) || same_tuple(t, new_tuple));
		preempt_checks++;
	}
}
static uint8_t durable[98];
static bool have_record;
static int save_error, save_calls;
int sys_write_checked(uint16_t key, const void *data, size_t len)
{
	assert(key == TRACKER_ROSTER && len == sizeof(durable));
	assert(mutex_depth && !irq_depth);
	save_calls++;
	if (save_error) return save_error;
	memcpy(durable, data, len); have_record = true;
	return 0;
}
int sys_read_checked(uint16_t key, void *data, size_t len)
{
	assert(key == TRACKER_ROSTER && len == sizeof(durable) && have_record);
	memcpy(data, durable, len);
	return (int)len;
}

/* PRODUCTION_FUNCTIONS */

static void test_shadow(void)
{
	stored_trackers = 1;
	tdma_active_mask = 0;
	const uint32_t starts[] = {UINT32_MAX, 0, 1, INT32_MAX - 1u};
	for (unsigned n = 0; n < sizeof(starts) / sizeof(starts[0]); n++) {
		unsigned int key = irq_lock();
		tdma_shadow_forget_tracker(0);
		irq_unlock(key);
		now_ms = starts[n];
		unsigned wakes_before = membership_wakes;
		tdma_shadow_observe(0, TDMA_SHADOW_EVIDENCE_PING);
		assert(atomic_get(&tdma_shadow_pending_join_mask) == 1);
		assert(membership_wakes == wakes_before + 1);
		assert(tdma_membership_deadline_armed);
		assert(tdma_membership_deadline_ms == (uint32_t)now_ms + 101u);
		tdma_shadow_update((uint32_t)now_ms);
		assert(atomic_get(&tdma_shadow_desired_mask) == 1);
		assert(!atomic_get(&tdma_shadow_pending_join_mask));
		assert(tdma_membership_deadline_armed);
		tdma_active_mask = 1;
		tdma_shadow_update((uint32_t)now_ms + TDMA_SHADOW_FRESH_MS);
		assert(atomic_get(&tdma_shadow_pending_leave_mask) == 1);
		tdma_shadow_update((uint32_t)now_ms + TDMA_SHADOW_LEAVE_GRACE_MS - 1);
		assert(atomic_get(&tdma_shadow_desired_mask) == 1);
		tdma_shadow_update((uint32_t)now_ms + TDMA_SHADOW_LEAVE_GRACE_MS);
		assert(atomic_get(&tdma_shadow_desired_mask) == 0);
		assert(tdma_membership_deadline_armed);
		tdma_active_mask = 0;
		tdma_shadow_update((uint32_t)now_ms + TDMA_SHADOW_LEAVE_GRACE_MS);
		assert(!tdma_membership_deadline_armed);
		/* A sampled future tick is still fresh across uint32 wrap. */
		tdma_shadow_observe(0, TDMA_SHADOW_EVIDENCE_DATA);
		tdma_shadow_update((uint32_t)now_ms - 1);
		assert(atomic_get(&tdma_shadow_desired_mask) == 1);
		key = irq_lock();
		tdma_shadow_forget_tracker(0);
		irq_unlock(key);
	}
}

static void test_tuples(void)
{
	stored_trackers = 1; stored_tracker_addr[0] = 123;
	now_ms = 10000; tracker_slots[0].stats.last_packet_time = now_ms;
	old_tuple = capture(); new_tuple = old_tuple;
	new_tuple.sens[0] = 100; new_tuple.sens[1] = 200; new_tuple.sens[2] = 300;
	new_tuple.command = ESB_PONG_FLAG_SENS_SET;
	observe_tuple = true;
	esb_send_remote_command_sens(0, 100, 200, 300);
	assert(same_tuple(capture(), new_tuple));
	old_tuple = capture(); new_tuple = old_tuple;
	new_tuple.axis = 2; new_tuple.turns = 17; new_tuple.command = ESB_PONG_FLAG_SENS_AUTO;
	assert(esb_send_remote_command_sens_auto(0, 2, 17));
	assert(same_tuple(capture(), new_tuple));
	old_tuple = capture(); new_tuple = old_tuple;
	new_tuple.axis = 1; new_tuple.turns = 19;
	assert(esb_send_remote_command_sens_auto_all(1, 19) == 1);
	assert(same_tuple(capture(), new_tuple));
	old_tuple = capture(); new_tuple = old_tuple;
	new_tuple.arg = 37; new_tuple.command = ESB_PONG_FLAG_DATA_COLLECT_ON;
	tracker_slots[0].last_raw_valid = true; raw_arq = 99;
	esb_send_remote_command_arg(0, new_tuple.command, new_tuple.arg);
	assert(same_tuple(capture(), new_tuple) && !tracker_slots[0].last_raw_valid && raw_arq == 0);
	assert(preempt_checks >= 8);
	observe_tuple = false;
}

#ifndef STATE_ONLY_LEGACY
static void assert_bytes(const void *value, size_t length, uint8_t expected)
{
	const uint8_t *bytes = value;
	for (size_t i = 0; i < length; ++i) assert(bytes[i] == expected);
}
/* GENERATED_SLOT_CHECKS */

static void reset_one_slot(unsigned id)
{
	k_mutex_lock(&tracker_store_lock, K_FOREVER);
	unsigned int key = irq_lock();
	tracker_slot_reset(id);
	irq_unlock(key);
	k_mutex_unlock(&tracker_store_lock);
}

static void test_isolated_reset(void)
{
	/* Member 1 is active, so it must be a stored (admissible) slot. */
	uint8_t stored_before = stored_trackers;
	stored_trackers = 2;
	seed_slot(0);
	seed_slot(1);
	metadata_next_token = 0x4567;
	wom_next_token = 0x7654;
	tdma_active_mask = BIT(1);
	tdma_membership_deadline_ms = 654;
	tdma_membership_deadline_armed = true;
	tdma_shadow_desired_changed_at_ms = 555;
	decision_ready_mask = 0x1234;
	decision_fence_mask = 0;
	atomic_set(&tdma_rx_discontinuity_pending, 0);
	unsigned before = auto_loss_reset_epoch, pairing_before = pairing_invalidations;
	reset_one_slot(0);
	check_slot(0);
	check_seeded_slot(1);
	assert(ota[0] == 1 && collection[0] == 1 && ota[1] == 1 && collection[1] == 1);
	assert(metadata_next_token == 0x4567 && wom_next_token == 0x7654);
	assert(auto_loss_reset_epoch == before + 1 && pairing_invalidations == pairing_before + 1);
	assert(!decision_ready_mask && decision_fence_mask == UINT32_MAX);
	assert(atomic_get(&tdma_rx_discontinuity_pending) == 1);
	assert(atomic_get(&tdma_shadow_desired_changed_at_ms) == 555);
	assert(pairing_invalidated_bits == BIT(0));
	assert(tdma_membership_deadline_armed && tdma_membership_deadline_ms == 654);

	atomic_and(&tdma_shadow_pending_join_mask, (atomic_val_t)~BIT(1));
	seed_slot(0);
	reset_one_slot(0);
	check_slot(0);
	assert(!tdma_membership_deadline_armed);
	assert(auto_loss_reset_epoch == before + 2 && pairing_invalidations == pairing_before + 2);
	stored_trackers = stored_before;
}

static void test_partial_resets(void)
{
	seed_slot(0);
	seed_slot(1);
	unsigned before = auto_loss_reset_epoch;
	esb_rx_discontinuity();
	assert(auto_loss_reset_epoch == before + 1);
	check_discontinuity_slot(0);
	check_discontinuity_slot(1);

	seed_slot(0);
	seed_slot(1);
	tdma_loss_trigger_streak_ticks = tdma_loss_recover_streak_ticks = 1;
	tdma_loss_probe_streak_ticks = tdma_loss_pool_ticks = 1;
	tdma_loss_pool_received = tdma_loss_pool_gaps = 1;
#if defined(CONFIG_TDMA_DIAGNOSTICS)
	tdma_last_loss_step_ms = 1;
	tdma_loss_last_permille = 1;
#endif
	esb_reset_all_stats();
	assert(auto_loss_reset_epoch == before + 2);
	check_stats_slot(0);
	check_stats_slot(1);
	assert(!tdma_loss_trigger_streak_ticks && !tdma_loss_recover_streak_ticks);
	assert(!tdma_loss_probe_streak_ticks && !tdma_loss_pool_ticks);
	assert(!tdma_loss_pool_received && !tdma_loss_pool_gaps);
#if defined(CONFIG_TDMA_DIAGNOSTICS)
	assert(!tdma_last_loss_step_ms && !tdma_loss_last_permille);
#endif
}

static void test_reuse_tokens(void)
{
	stored_trackers = 1;
	stored_tracker_addr[0] = 123;
	now_ms = 10000;
	tracker_slots[0].stats.last_packet_time = now_ms;
	metadata_next_token = 100;
	wom_next_token = 200;
	uint16_t old_wom, new_wom, minutes, error;
	assert(esb_request_metadata(0, 1, 3));
	assert(tracker_slots[0].metadata_pending_token == 101);
	assert(esb_send_remote_wom_command(0, 12, &old_wom) == BIT(0));
	assert(old_wom == 201);
	reset_one_slot(0);
	assert(metadata_next_token == 101 && wom_next_token == 201);
	tracker_slots[0].stats.last_packet_time = now_ms;
	assert(esb_request_metadata(0, 1, 3));
	assert(tracker_slots[0].metadata_pending_token == 102);
	assert(esb_send_remote_wom_command(0, 12, &new_wom) == BIT(0));
	assert(new_wom == 202);
	tracker_slots[0].wom_advertised = true;
	tracker_slots[0].wom_first_ping_counter = 5;
	const uint8_t stale[] = {0, 12, 0, 201};
	const uint8_t fresh[] = {0, 12, 0, 202};
	remote_wom_receive(0, ESB_PING_FLAG_WOM_RESULT, stale, 6);
	assert(!esb_get_remote_wom_result(0, new_wom, &minutes, &error));
	assert(tracker_slots[0].tracker_remote_command == ESB_PONG_FLAG_WOM_CONTROL);
	remote_wom_receive(0, ESB_PING_FLAG_WOM_RESULT, fresh, 6);
	assert(esb_get_remote_wom_result(0, new_wom, &minutes, &error));
	assert(minutes == 12 && error == 0);
	assert(tracker_slots[0].tracker_remote_command == ESB_PONG_FLAG_NORMAL);
}
static void test_slots(void)
{
	test_isolated_reset();
	test_partial_resets();
	test_reuse_tokens();
	stored_trackers = 0; memset(stored_tracker_addr, 0, sizeof(stored_tracker_addr));
	tracker_store_ready = false;
	assert(esb_add_pair(123, false) == -EIO && esb_pop_pair() == -EIO);
	assert(save_calls == 0 && stored_trackers == 0);
	tracker_store_ready = true;
	assert(esb_add_pair(123, false) == 0);
	seed_slot(0);
	/* Explicitly exercise failed persistence without any live-state reset. */
	save_error = -EIO;
	assert(esb_pop_pair() == -EIO);
	assert(stored_trackers == 1 && stored_tracker_addr[0] == 123);
	assert(tracker_slots[0].last_ping_time != 0 && tracker_slots[0].pending_sens_data[0] != 0 && rssi[0] != 0);
	assert(esb_clear() == -EIO);
	assert(stored_trackers == 1 && stored_tracker_addr[0] == 123);
	assert(esb_add_pair(456, false) == -EIO && stored_trackers == 1);
	save_error = 0;
	collection_target = 0; raw_arq = 99;
	assert(esb_pop_pair() == 0 && stored_trackers == 0);
	check_slot(0);
	assert(!ota[0] && !collection[0] && !raw_arq);
	assert(esb_add_pair(456, false) == 0);
	check_slot(0);
	assert(stored_tracker_addr[0] == 456);
	/* More than the removed async queue's capacity cannot silently drop saves. */
	for (unsigned n = 0; n < 35; n++) {
		assert(esb_pop_pair() == 0);
		assert(esb_add_pair(1000 + n, false) == 0);
	}
	uint8_t count; uint64_t recovered[MAX_TRACKERS];
	assert(tracker_roster_load(&count, recovered) == 0);
	assert(count == 1 && recovered[0] == 1034);
	for (unsigned id = 0; id < MAX_TRACKERS; id++) seed_slot(id);
	test_all_state_valid = test_all_enabled = 1;
	test_all_requested_tps = test_all_effective_tps = 200;
	int generation = test_all_generation;
	assert(esb_clear() == 0);
	assert(stored_trackers == 0 && !test_all_state_valid && !test_all_enabled);
	assert(!test_all_requested_tps && !test_all_effective_tps && test_all_generation == generation + 1);
	for (unsigned id = 0; id < MAX_TRACKERS; id++) {
		check_slot(id); assert(!ota[id] && !collection[id]);
	}
	assert(tracker_roster_load(&count, recovered) == 0 && count == 0);
	assert(save_calls > 70 && recalc_calls > 35 && !irq_depth && !mutex_depth);
}
#endif

#ifdef TEST_PAIRING
static void pairing_packet(uint8_t packet[8], uint64_t addr)
{
	memset(packet, 0, 8);
	for (unsigned i = 0; i < 6; i++) {
		packet[2 + i] = (uint8_t)(addr >> (8 * i));
	}
	packet[0] = crc8_ccitt(0x07, packet + 2, 6);
	if (!packet[0]) packet[0] = 8;
}

static bool parse_pair(const uint8_t packet[8])
{
	k_mutex_lock(&tracker_store_lock, K_FOREVER);
	bool valid = esb_parse_pair(packet);
	k_mutex_unlock(&tracker_store_lock);
	return valid;
}

static void test_pairing(void)
{
	const uint64_t first_unknown = UINT64_C(0xabcdef123456);
	const uint64_t second_unknown = UINT64_C(0xabcdef123457);
	uint8_t packet[8];
	uint64_t original[MAX_TRACKERS];

	tracker_store_ready = true;
	stored_trackers = MAX_TRACKERS;
	for (unsigned i = 0; i < MAX_TRACKERS; i++) {
		stored_tracker_addr[i] = UINT64_C(0x102030400000) + i + 1;
	}
	memcpy(original, stored_tracker_addr, sizeof(original));

	/* Invalid requests and a known tracker must not produce a capacity warning. */
	now_ms = 0;
	esb_start_pairing();
	assert(esb_pairing && connection_led == SYS_LED_PATTERN_SHORT);
	pairing_packet(packet, first_unknown);
	packet[0] ^= 0x80;
	assert(!parse_pair(packet));
	pairing_packet(packet, 0);
	assert(!parse_pair(packet));
	pairing_packet(packet, UINT64_C(0xffffffffffff));
	assert(!parse_pair(packet));
	pairing_packet(packet, original[MAX_TRACKERS - 1]);
	assert(parse_pair(packet));
	assert(warning_count == 0 && save_calls == 0 && led_calls == 0);
	pairing_packet(packet, first_unknown);
	packet[1] = 1;
	enqueue_pair(packet);
	process_pairing_queue();
	assert(!queued_pair_count && warning_count == 0);

	/* The first full rejection is immediate, even at zero uptime. */
	pairing_packet(packet, first_unknown);
	enqueue_pair(packet);
	process_pairing_queue();
	assert(!queued_pair_count);
	assert(warning_count == 1);
	now_ms = 1;
	assert(!parse_pair(packet));
	pairing_packet(packet, second_unknown);
	now_ms = 4999;
	assert(!parse_pair(packet));
	assert(warning_count == 1);
	now_ms = 5000;
	assert(!parse_pair(packet));
	assert(warning_count == 2);
	now_ms = 9999;
	assert(!parse_pair(packet));
	assert(warning_count == 2);
	now_ms = 10000;
	assert(!parse_pair(packet));
	assert(warning_count == 3);
	now_ms = 14999;
	pairing_packet(packet, original[MAX_TRACKERS - 1]);
	assert(parse_pair(packet));
	pairing_packet(packet, first_unknown);
	now_ms = 15000;
	assert(!parse_pair(packet));
	assert(warning_count == 4);
	assert(stored_trackers == MAX_TRACKERS);
	assert(memcmp(stored_tracker_addr, original, sizeof(original)) == 0);
	assert(save_calls == 0 && !have_record && led_calls == 0);
	assert(pairing_invalidations == 0 && cleanup_calls == 0);

	/* A real add at 15 slots still persists and assigns the sixteenth slot. */
	stored_trackers = MAX_TRACKERS - 1;
	stored_tracker_addr[MAX_TRACKERS - 1] = 0;
	pairing_packet(packet, first_unknown);
	enqueue_pair(packet);
	process_pairing_queue();
	assert(!queued_pair_count && led_calls == 1);
	assert(stored_trackers == MAX_TRACKERS);
	assert(stored_tracker_addr[MAX_TRACKERS - 1] == first_unknown);
	assert(memcmp(stored_tracker_addr, original, sizeof(original) - sizeof(original[0])) == 0);
	assert(save_calls == 1 && warning_count == 4);
	uint8_t recovered_count;
	uint64_t recovered[MAX_TRACKERS];
	assert(tracker_roster_load(&recovered_count, recovered) == 0);
	assert(recovered_count == MAX_TRACKERS);
	assert(memcmp(recovered, stored_tracker_addr, sizeof(recovered)) == 0);

	/* Clearing an active session retires even an already queued request. */
	pairing_packet(packet, second_unknown);
	enqueue_pair(packet);
	assert(esb_clear() == 0);
	assert(!esb_pairing && !queued_pair_count && connection_led == SYS_LED_PATTERN_OFF);

	esb_start_pairing_with_count(1);
	pairing_packet(packet, first_unknown);
	enqueue_pair(packet);
	pairing_packet(packet, second_unknown);
	enqueue_pair(packet);
	process_pairing_queue();
	assert(esb_pairing && pairing_new_devices_blocked && !queued_pair_count);
	assert(stored_trackers == 1 && stored_tracker_addr[0] == first_unknown && led_calls == 2);
	uint64_t first_deadline = now_ms + PAIRING_EXIT_DELAY_MS;
	now_ms = first_deadline - 1;
	process_pairing_queue();
	assert(esb_pairing && connection_led == SYS_LED_PATTERN_SHORT);

	/* Restart during the grace period and cross its old deadline. */
	esb_start_pairing();
	assert(esb_pairing && !pairing_new_devices_blocked && !pairing_target_reached_time);
	now_ms = first_deadline;
	enqueue_pair(packet);
	process_pairing_queue();
	assert(esb_pairing && stored_trackers == 2 && led_calls == 3);
	esb_finish_pair();
	assert(!esb_pairing && connection_led == SYS_LED_PATTERN_OFF);

	esb_start_pairing_with_count(1);
	pairing_packet(packet, first_unknown + 2);
	enqueue_pair(packet);
	process_pairing_queue();
	assert(esb_pairing && pairing_new_devices_blocked && stored_trackers == 3);
	save_error = -EIO;
	assert(esb_clear() == -EIO && stored_trackers == 3);
	assert(esb_pairing && pairing_new_devices_blocked && connection_led == SYS_LED_PATTERN_SHORT);
	save_error = 0;
	assert(esb_clear() == 0 && stored_trackers == 0);
	assert(!esb_pairing && !pairing_new_devices_blocked && !pairing_target_reached_time);
	assert(!pairing_start_time && !pairing_target_count && !pairing_initial_count);
	assert(connection_led == SYS_LED_PATTERN_OFF);

	/* Zero uptime is a valid pairing start and target-reached timestamp. */
	now_ms = 0;
	esb_start_pairing_with_count(1);
	enqueue_pair(packet);
	process_pairing_queue();
	assert(esb_pairing && pairing_new_devices_blocked);
	now_ms = PAIRING_EXIT_DELAY_MS;
	process_pairing_queue();
	assert(!esb_pairing && !pairing_new_devices_blocked && connection_led == SYS_LED_PATTERN_OFF);
	now_ms = 0;
	esb_start_pairing();
	now_ms = PAIRING_TIMEOUT_SECONDS * 1000;
	process_pairing_queue();
	assert(!esb_pairing && connection_led == SYS_LED_PATTERN_OFF);
	assert(!irq_depth && !mutex_depth);
}
#endif

int main(int argc, char **argv)
{
	assert(argc == 2);
	if (!strcmp(argv[1], "shadow")) test_shadow();
	else if (!strcmp(argv[1], "tuples")) test_tuples();
#ifndef STATE_ONLY_LEGACY
	else if (!strcmp(argv[1], "slots")) test_slots();
#endif
#ifdef TEST_PAIRING
	else if (!strcmp(argv[1], "pairing")) test_pairing();
#endif
	else assert(!"unknown case");
	puts("receiver state case passed");
	return 0;
}
