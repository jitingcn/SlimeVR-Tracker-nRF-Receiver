#include <assert.h>
#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log_backend.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/logging/log_output.h>
#include <zephyr/usb/class/usbd_hid.h>

#include "console.h"
#include "hid_console_protocol.h"

const struct device host_hid_console_dev = {.id = 1};
static bool dev_ready = true;
static int64_t mock_now_ms = 1000;
static struct k_work *registered_works[16];
static size_t registered_work_count;
static bool work_paused;
static bool spinlock_held;

static const struct hid_device_ops *registered_ops;
static const uint8_t *registered_rdesc;
static uint16_t registered_rsize;
static int register_error_once;
static void (*register_hook)(void);

static uint8_t submitted_reports[256][HID_CONSOLE_REPORT_SIZE];
static size_t submitted_count;
static const uint8_t *inflight_report;
static int submit_error_once;
static int submit_error_count;
static void (*submit_hook)(void);
static void (*post_submit_hook)(void);
static void (*mid_log_hook)(void);
static size_t mid_log_chunk_size;

static char submitted_lines[16][CONSOLE_LINE_MAX_LEN];
static size_t submitted_line_count;
static int console_submit_rc;
static void (*console_submit_hook)(void);
static unsigned banner_calls;
static unsigned log_trigger_calls;

bool device_is_ready(const struct device *dev)
{
	return dev == &host_hid_console_dev && dev_ready;
}

int64_t k_uptime_get(void)
{
	return mock_now_ms;
}

k_spinlock_key_t k_spin_lock(struct k_spinlock *lock)
{
	assert(!lock->held);
	lock->held = true;
	spinlock_held = true;
	return 0;
}

void k_spin_unlock(struct k_spinlock *lock, k_spinlock_key_t key)
{
	(void)key;
	assert(lock->held);
	lock->held = false;
	spinlock_held = false;
}

static void track_work(struct k_work *work)
{
	for (size_t i = 0; i < registered_work_count; i++) {
		if (registered_works[i] == work) {
			return;
		}
	}
	assert(registered_work_count < sizeof(registered_works) / sizeof(registered_works[0]));
	registered_works[registered_work_count++] = work;
}

void k_work_init(struct k_work *work, void (*handler)(struct k_work *))
{
	memset(work, 0, sizeof(*work));
	work->handler = handler;
	track_work(work);
}

void k_work_init_delayable(struct k_work_delayable *dwork, void (*handler)(struct k_work *))
{
	k_work_init(&dwork->work, handler);
}

int k_work_submit(struct k_work *work)
{
	track_work(work);
	if (!work->queued) {
		work->queued = true;
		work->due_ms = mock_now_ms;
	}
	return 1;
}

int k_work_schedule(struct k_work_delayable *dwork, k_timeout_t delay)
{
	track_work(&dwork->work);
	if (!dwork->work.queued) {
		dwork->work.queued = true;
		dwork->work.due_ms = mock_now_ms + delay;
	}
	return 1;
}

int k_work_reschedule(struct k_work_delayable *dwork, k_timeout_t delay)
{
	track_work(&dwork->work);
	dwork->work.queued = true;
	dwork->work.due_ms = mock_now_ms + delay;
	return 1;
}

int k_work_cancel_delayable(struct k_work_delayable *dwork)
{
	dwork->work.queued = false;
	return 0;
}

int hid_device_register(const struct device *dev, const uint8_t *const rdesc,
			const uint16_t rsize, const struct hid_device_ops *const ops)
{
	assert(dev == &host_hid_console_dev);
	registered_rdesc = rdesc;
	registered_rsize = rsize;
	registered_ops = ops;
	if (register_error_once != 0) {
		int err = register_error_once;
		register_error_once = 0;
		return err;
	}
	if (register_hook != NULL) {
		void (*fn)(void) = register_hook;
		register_hook = NULL;
		fn();
	}
	return 0;
}

int hid_device_submit_report(const struct device *dev, const uint16_t size,
			     const uint8_t *const report)
{
	assert(dev == &host_hid_console_dev);
	assert(size == HID_CONSOLE_REPORT_SIZE);
	assert(!spinlock_held);
	assert(((uintptr_t)report % sizeof(void *)) == 0);

	if (submit_hook != NULL) {
		void (*fn)(void) = submit_hook;
		submit_hook = NULL;
		fn();
	}

	if (submit_error_count > 0) {
		submit_error_count--;
		return submit_error_once;
	}

	assert(inflight_report == NULL);
	assert(submitted_count < sizeof(submitted_reports) / sizeof(submitted_reports[0]));
	memcpy(submitted_reports[submitted_count++], report, size);
	inflight_report = report;

	if (post_submit_hook != NULL) {
		void (*fn)(void) = post_submit_hook;
		post_submit_hook = NULL;
		fn();
	}
	return 0;
}

void log_output_msg_process(const struct log_output *output, struct log_msg *msg, uint32_t flags)
{
	(void)flags;
	size_t pos = 0;
	size_t step = mid_log_chunk_size ? mid_log_chunk_size : 64;
	while (pos < msg->len) {
		size_t n = msg->len - pos;
		if (n > step) {
			n = step;
		}
		memcpy(output->buf, msg->text + pos, n);
		int consumed = output->func(output->buf, n, output->control_block->ctx);
		assert(consumed == (int)n);
		pos += n;
		if (pos < msg->len && mid_log_hook != NULL) {
			void (*fn)(void) = mid_log_hook;
			mid_log_hook = NULL;
			fn();
		}
	}
}

void log_output_dropped_process(const struct log_output *output, uint32_t cnt)
{
	char text[64];
	int n = snprintf(text, sizeof(text), "--- %u messages dropped ---\r\n", cnt);
	assert(n > 0 && (size_t)n < sizeof(text));
	memcpy(output->buf, text, (size_t)n);
	int consumed = output->func(output->buf, (size_t)n, output->control_block->ctx);
	assert(consumed == n);
}

int console_submit_line(const char *line, size_t len)
{
	assert(!spinlock_held);
	if (console_submit_hook != NULL) {
		void (*fn)(void) = console_submit_hook;
		console_submit_hook = NULL;
		fn();
	}
	if (console_submit_rc != 0) {
		return console_submit_rc;
	}
	assert(len < CONSOLE_LINE_MAX_LEN);
	assert(line[len] == '\0' && strlen(line) == len);
	assert(submitted_line_count < sizeof(submitted_lines) / sizeof(submitted_lines[0]));
	memcpy(submitted_lines[submitted_line_count], line, len + 1U);
	submitted_line_count++;
	return 0;
}

static void emit_log(uint8_t level, const char *text);

void console_print_banner(void)
{
	assert(!spinlock_held);
	banner_calls++;
	emit_log(0, "*** SlimeVR Test Banner ***\n");
}

void log_thread_trigger(void)
{
	assert(!spinlock_held);
	log_trigger_calls++;
}

#include "hid_console.c"

static void emit_log(uint8_t level, const char *text)
{
	union log_msg_generic msg = {
		.log = {
			.level = level,
			.text = text,
			.len = strlen(text),
		},
	};
	log_backend_hid.api->process(&log_backend_hid, &msg);
}

static void complete_in_transfer(void)
{
	assert(inflight_report != NULL);
	const uint8_t *done_ptr = inflight_report;
	inflight_report = NULL;
	registered_ops->input_report_done(&host_hid_console_dev, done_ptr);
}

static void run_due_works(void)
{
	if (work_paused) {
		return;
	}
	for (unsigned step = 0; step < 1000; step++) {
		struct k_work *picked = NULL;
		for (size_t i = 0; i < registered_work_count; i++) {
			struct k_work *w = registered_works[i];
			if (w->queued && w->due_ms <= mock_now_ms) {
				if (picked == NULL || w->due_ms < picked->due_ms) {
					picked = w;
				}
			}
		}
		if (picked == NULL) {
			return;
		}
		picked->queued = false;
		picked->runs++;
		picked->handler(picked);
	}
	assert(!"work loop did not converge");
}

static void advance_ms(int64_t delta_ms)
{
	int64_t end_ms = mock_now_ms + delta_ms;
	for (unsigned step = 0; step < 2000; step++) {
		int64_t next_due = INT64_MAX;
		for (size_t i = 0; i < registered_work_count; i++) {
			struct k_work *w = registered_works[i];
			if (w->queued && w->due_ms < next_due) {
				next_due = w->due_ms;
			}
		}
		if (next_due > end_ms) {
			break;
		}
		mock_now_ms = next_due > mock_now_ms ? next_due : mock_now_ms;
		run_due_works();
	}
	mock_now_ms = end_ms;
	run_due_works();
}

static void drain_in_reports(void)
{
	run_due_works();
	for (unsigned i = 0; i < 256 && inflight_report != NULL; i++) {
		complete_in_transfer();
		run_due_works();
	}
	assert(inflight_report == NULL);
}

static void send_out(const uint8_t report[HID_CONSOLE_REPORT_SIZE])
{
	registered_ops->output_report(&host_hid_console_dev, HID_CONSOLE_REPORT_SIZE, report);
	run_due_works();
}

static void send_out_len(const uint8_t *buf, uint16_t len)
{
	registered_ops->output_report(&host_hid_console_dev, len, buf);
	run_due_works();
}

static void make_ctrl(uint8_t out[64], uint8_t seq, uint8_t flags, const uint8_t *payload, uint8_t len)
{
	memset(out, 0, 64);
	out[0] = HID_CONSOLE_VTYPE_CTRL;
	out[1] = seq;
	out[2] = flags;
	out[3] = len;
	if (len > 0) {
		memcpy(&out[4], payload, len);
	}
}

static void make_cmd(uint8_t out[64], uint8_t seq, uint8_t flags, const char *text, uint8_t len)
{
	memset(out, 0, 64);
	out[0] = HID_CONSOLE_VTYPE_CMD;
	out[1] = seq;
	out[2] = flags;
	out[3] = len;
	if (len > 0) {
		memcpy(&out[4], text, len);
	}
}

static void send_query(uint8_t seq)
{
	uint8_t req[64];
	uint8_t p[1] = {HID_CONSOLE_OP_QUERY};
	make_ctrl(req, seq, 0, p, 1);
	send_out(req);
}

static void send_subscribe(uint8_t seq, uint8_t sub_flags, uint8_t level)
{
	uint8_t req[64];
	uint8_t p[4] = {HID_CONSOLE_OP_SUBSCRIBE, sub_flags, level, 0};
	make_ctrl(req, seq, 0, p, 4);
	send_out(req);
}

static void send_renew(uint8_t seq, uint32_t gen)
{
	uint8_t req[64];
	uint8_t p[5] = {HID_CONSOLE_OP_RENEW};
	hid_console_put_le32(&p[1], gen);
	make_ctrl(req, seq, 0, p, 5);
	send_out(req);
}

static void send_unsubscribe(uint8_t seq, uint32_t gen)
{
	uint8_t req[64];
	uint8_t p[5] = {HID_CONSOLE_OP_UNSUBSCRIBE};
	hid_console_put_le32(&p[1], gen);
	make_ctrl(req, seq, 0, p, 5);
	send_out(req);
}

static void reset_harness_and_ctx(void)
{
	memset(&ctx, 0, sizeof(ctx));
	memset(tx_report_buf, 0, sizeof(tx_report_buf));
	registered_work_count = 0;
	work_paused = false;
	register_error_once = 0;
	register_hook = NULL;
	submitted_count = 0;
	inflight_report = NULL;
	submit_error_once = 0;
	submit_error_count = 0;
	submit_hook = NULL;
	post_submit_hook = NULL;
	mid_log_hook = NULL;
	mid_log_chunk_size = 0;
	submitted_line_count = 0;
	console_submit_rc = 0;
	console_submit_hook = NULL;
	banner_calls = 0;
	log_trigger_calls = 0;
	mock_now_ms = 1000;
	dev_ready = true;
	log_msg_route = HID_CONSOLE_ROUTE_DROP;
	log_msg_session_gen = 0;

	log_backend_hid.api->init(&log_backend_hid);
	assert(hid_console_init() == 0);
	assert(registered_ops != NULL);
	assert(registered_rsize >= 5);
	assert(registered_rdesc[0] == 0x06 && registered_rdesc[1] == 0x01 && registered_rdesc[2] == 0xFF);
}

static void test_protocol_validation(void)
{
	reset_harness_and_ctx();
	registered_ops->iface_ready(&host_hid_console_dev, true);

	uint8_t bad[64] = {0x21, 0x10, 0x00, 0x01, 0x00};
	send_out(bad);
	drain_in_reports();
	assert(submitted_count == 1);
	assert(submitted_reports[0][0] == HID_CONSOLE_VTYPE_CTRL);
	assert(submitted_reports[0][1] == 0x10);
	assert(submitted_reports[0][2] == HID_CONSOLE_ST_ENOTSUP);
	assert(submitted_reports[0][3] == 2);
	assert(submitted_reports[0][4] == 0x21 && submitted_reports[0][5] == 0);

	submitted_count = 0;
	memset(bad, 0, sizeof(bad));
	bad[0] = 0x13;
	bad[1] = 0x11;
	bad[3] = 1;
	send_out(bad);
	drain_in_reports();
	assert(submitted_count == 1 && submitted_reports[0][2] == HID_CONSOLE_ST_EINVAL);
	assert(submitted_reports[0][3] == 2 && submitted_reports[0][4] == 0x13);

	submitted_count = 0;
	memset(bad, 0, sizeof(bad));
	bad[0] = HID_CONSOLE_VTYPE_CTRL;
	bad[1] = 0x12;
	bad[3] = 61;
	send_out(bad);
	drain_in_reports();
	assert(submitted_count == 1 && submitted_reports[0][2] == HID_CONSOLE_ST_EINVAL);
	assert(submitted_reports[0][3] == 2 && submitted_reports[0][4] == HID_CONSOLE_VTYPE_CTRL);

	submitted_count = 0;
	uint8_t short_buf[2] = {HID_CONSOLE_VTYPE_CTRL, 0x13};
	send_out_len(short_buf, 2);
	drain_in_reports();
	assert(submitted_count == 1 && submitted_reports[0][2] == HID_CONSOLE_ST_EINVAL);

	submitted_count = 0;
	uint8_t p1[1] = {HID_CONSOLE_OP_QUERY};
	make_ctrl(bad, 0x14, 0x01, p1, 1);
	send_out(bad);
	make_ctrl(bad, 0x15, 0x00, NULL, 0);
	send_out(bad);
	drain_in_reports();
	assert(submitted_count == 2);
	assert(submitted_reports[0][2] == HID_CONSOLE_ST_EINVAL && submitted_reports[0][3] == 2);
	assert(submitted_reports[1][2] == HID_CONSOLE_ST_EINVAL && submitted_reports[1][3] == 2);

	submitted_count = 0;
	uint8_t p_unk[1] = {9};
	make_ctrl(bad, 0x16, 0, p_unk, 1);
	send_out(bad);
	drain_in_reports();
	assert(submitted_count == 1 && submitted_reports[0][2] == HID_CONSOLE_ST_EINVAL);
	assert(submitted_reports[0][3] == 2 && submitted_reports[0][5] == 9);

	submitted_count = 0;
	uint8_t p_qbad[2] = {HID_CONSOLE_OP_QUERY, 0};
	make_ctrl(bad, 0x20, 0, p_qbad, 2);
	send_out(bad);

	uint8_t p_sflag[2] = {HID_CONSOLE_OP_SUBSCRIBE, 0x04};
	make_ctrl(bad, 0x21, 0, p_sflag, 2);
	send_out(bad);

	uint8_t p_slvl[3] = {HID_CONSOLE_OP_SUBSCRIBE, 0, 5};
	make_ctrl(bad, 0x22, 0, p_slvl, 3);
	send_out(bad);

	uint8_t p_sres[4] = {HID_CONSOLE_OP_SUBSCRIBE, 0, 0, 1};
	make_ctrl(bad, 0x23, 0, p_sres, 4);
	send_out(bad);

	uint8_t p_slen[5] = {HID_CONSOLE_OP_SUBSCRIBE, 0, 0, 0, 0};
	make_ctrl(bad, 0x24, 0, p_slen, 5);
	send_out(bad);

	uint8_t p_rlen[4] = {HID_CONSOLE_OP_RENEW, 1, 0, 0};
	make_ctrl(bad, 0x25, 0, p_rlen, 4);
	send_out(bad);

	uint8_t p_ulen[6] = {HID_CONSOLE_OP_UNSUBSCRIBE, 1, 0, 0, 0, 0};
	make_ctrl(bad, 0x26, 0, p_ulen, 6);
	send_out(bad);

	drain_in_reports();
	assert(submitted_count == 7);
	for (size_t i = 0; i < 7; i++) {
		assert(submitted_reports[i][2] == HID_CONSOLE_ST_EINVAL);
		assert(submitted_reports[i][3] == HID_CONSOLE_ACK_CTRL_LEN);
	}
}

static void test_state_lease_and_stale_gen(void)
{
	reset_harness_and_ctx();
	assert(!hid_console_is_subscribed());
	assert(ctx.state == HID_CONSOLE_DETACHED);

	uint8_t gbuf[64];
	memset(gbuf, 0xAA, sizeof(gbuf));
	assert(registered_ops->get_report(&host_hid_console_dev, HID_REPORT_TYPE_INPUT, 0, 64, gbuf) == 64);
	assert(gbuf[0] == 0 && gbuf[63] == 0);
	assert(registered_ops->get_report(&host_hid_console_dev, HID_REPORT_TYPE_FEATURE, 0, 64, gbuf) == -ENOTSUP);
	registered_ops->set_idle(&host_hid_console_dev, 0, 20);
	assert(registered_ops->get_idle(&host_hid_console_dev, 0) == 20);

	registered_ops->iface_ready(&host_hid_console_dev, true);
	assert(ctx.state == HID_CONSOLE_IDLE);

	send_query(1);
	drain_in_reports();
	assert(submitted_count == 1);
	assert(submitted_reports[0][2] == HID_CONSOLE_ST_OK);
	assert(submitted_reports[0][3] == 24);
	assert(submitted_reports[0][6] == HID_CONSOLE_PROTO_VERSION);
	assert(submitted_reports[0][7] == HID_CONSOLE_STATE_IDLE);
	assert(hid_console_get_le16(&submitted_reports[0][8]) == HID_CONSOLE_CAPS_ALL);
	assert(hid_console_get_le16(&submitted_reports[0][10]) == CONSOLE_LINE_MAX_LEN - 1);
	assert(hid_console_get_le16(&submitted_reports[0][12]) == HID_CONSOLE_LEASE_MS);
	assert(hid_console_get_le32(&submitted_reports[0][16]) == 0);
	assert(hid_console_get_le32(&submitted_reports[0][24]) == 1000);

	submitted_count = 0;
	send_renew(2, 1);
	send_unsubscribe(3, 99);
	drain_in_reports();
	assert(submitted_count == 2);
	assert(submitted_reports[0][2] == HID_CONSOLE_ST_ENOENT);
	assert(submitted_reports[1][2] == HID_CONSOLE_ST_OK);

	submitted_count = 0;
	send_subscribe(4, HID_CONSOLE_SUB_FLAG_PRINT_BANNER, HID_CONSOLE_LOG_LEVEL_ALL);
	drain_in_reports();
	assert(hid_console_is_subscribed());
	assert(banner_calls == 1 && log_trigger_calls == 1);
	assert(submitted_count == 2);
	assert(submitted_reports[0][0] == HID_CONSOLE_VTYPE_CTRL);
	assert(submitted_reports[0][2] == HID_CONSOLE_ST_OK);
	assert(submitted_reports[0][7] == HID_CONSOLE_STATE_SUBSCRIBED);
	uint32_t gen1 = hid_console_get_le32(&submitted_reports[0][16]);
	assert(gen1 == 1);
	assert(submitted_reports[1][0] == HID_CONSOLE_VTYPE_LOG);
	assert(submitted_reports[1][1] == 0);
	assert(submitted_reports[1][2] == 0);
	assert(strstr((const char *)&submitted_reports[1][4], "SlimeVR Test Banner") != NULL);

	submitted_count = 0;
	send_renew(5, 0);
	send_renew(6, gen1 + 1);
	send_unsubscribe(7, gen1 + 1);
	drain_in_reports();
	assert(submitted_count == 3);
	assert(submitted_reports[0][2] == HID_CONSOLE_ST_ENOENT);
	assert(submitted_reports[1][2] == HID_CONSOLE_ST_ENOENT);
	assert(submitted_reports[2][2] == HID_CONSOLE_ST_ENOENT);
	assert(hid_console_is_subscribed());

	submitted_count = 0;
	advance_ms(10000);
	assert(hid_console_is_subscribed());
	send_renew(8, gen1);
	drain_in_reports();
	assert(submitted_count == 1 && submitted_reports[0][2] == HID_CONSOLE_ST_OK);

	advance_ms(10000);
	assert(hid_console_is_subscribed());
	advance_ms(5000);
	assert(!hid_console_is_subscribed());
	assert(ctx.state == HID_CONSOLE_IDLE);

	submitted_count = 0;
	emit_log(3, "should not transmit\n");
	drain_in_reports();
	assert(submitted_count == 0);

	ctx.next_session_gen = UINT32_MAX;
	send_subscribe(9, 0, 0);
	drain_in_reports();
	assert(submitted_count == 1);
	assert(hid_console_get_le32(&submitted_reports[0][16]) == 1);

	submitted_count = 0;
	send_unsubscribe(10, 0);
	drain_in_reports();
	assert(submitted_count == 1 && submitted_reports[0][2] == HID_CONSOLE_ST_OK);
	assert(!hid_console_is_subscribed());
}

static uint8_t mid_transition_gen_flag;
static void trigger_subscribe_mid_log(void)
{
	send_subscribe(50, 0, 0);
	mid_transition_gen_flag = 1;
}

static void trigger_unsubscribe_mid_log(void)
{
	send_unsubscribe(51, 0);
	mid_transition_gen_flag = 2;
}

static void test_boot_ring_wrap_and_non_destructive_replay(void)
{
	reset_harness_and_ctx();
	char exact[HID_CONSOLE_BOOT_BUF_SIZE + 1];
	memset(exact, 'E', HID_CONSOLE_BOOT_BUF_SIZE);
	exact[HID_CONSOLE_BOOT_BUF_SIZE] = '\0';
	emit_log(3, exact);
	assert(ctx.boot_len == HID_CONSOLE_BOOT_BUF_SIZE);
	assert(!ctx.boot_wrapped);

	registered_ops->iface_ready(&host_hid_console_dev, true);
	send_subscribe(1, HID_CONSOLE_SUB_FLAG_REPLAY_BOOT, HID_CONSOLE_LOG_LEVEL_ALL);
	drain_in_reports();
	assert(submitted_count == 1 + (1024 + 59) / 60);
	for (size_t i = 1; i < submitted_count; i++) {
		assert(submitted_reports[i][0] == HID_CONSOLE_VTYPE_LOG);
		assert(submitted_reports[i][2] == HID_CONSOLE_LOG_FLAG_BOOT_REPLAY);
	}

	reset_harness_and_ctx();
	emit_log(3, "prefix");
	assert(!ctx.boot_wrapped);
	emit_log(3, exact);
	assert(ctx.boot_wrapped);

	reset_harness_and_ctx();
	char big[1501];
	for (size_t i = 0; i < 1500; i++) {
		big[i] = (char)('A' + (i % 26));
	}
	big[1500] = '\0';

	emit_log(3, big);
	assert(ctx.boot_len == HID_CONSOLE_BOOT_BUF_SIZE);
	assert(ctx.boot_wrapped);

	registered_ops->iface_ready(&host_hid_console_dev, true);
	send_query(1);
	drain_in_reports();
	assert(submitted_count == 1);
	assert(hid_console_get_le16(&submitted_reports[0][14]) == HID_CONSOLE_BOOT_BUF_SIZE);

	submitted_count = 0;
	send_subscribe(2, HID_CONSOLE_SUB_FLAG_REPLAY_BOOT, HID_CONSOLE_LOG_LEVEL_ALL);
	drain_in_reports();

	assert(submitted_count == 1 + (1024 + 59) / 60);
	assert(submitted_reports[0][0] == HID_CONSOLE_VTYPE_CTRL);
	assert(submitted_reports[0][2] == HID_CONSOLE_ST_OK);

	char replayed[1025];
	size_t rpos = 0;
	for (size_t i = 1; i < submitted_count; i++) {
		uint8_t expected_flags = HID_CONSOLE_LOG_FLAG_BOOT_REPLAY |
			(i == 1 ? HID_CONSOLE_LOG_FLAG_DROPPED_BEFORE : 0U);
		assert(submitted_reports[i][0] == HID_CONSOLE_VTYPE_LOG);
		assert(submitted_reports[i][1] == (uint8_t)(i - 1));
		assert(submitted_reports[i][2] == expected_flags);
		uint8_t len = submitted_reports[i][3];
		assert(len >= 1 && len <= 60);
		memcpy(replayed + rpos, &submitted_reports[i][4], len);
		rpos += len;
	}
	replayed[rpos] = '\0';
	assert(rpos == 1024);
	assert(memcmp(replayed, big + (1500 - 1024), 1024) == 0);

	submitted_count = 0;
	emit_log(3, "live-line\n");
	drain_in_reports();
	assert(submitted_count == 1);
	assert(submitted_reports[0][0] == HID_CONSOLE_VTYPE_LOG);
	assert(submitted_reports[0][2] == 0);
	assert(submitted_reports[0][3] == 10);
	assert(memcmp(&submitted_reports[0][4], "live-line\n", 10) == 0);

	send_unsubscribe(3, 0);
	drain_in_reports();
	emit_log(3, "idle-post-freeze-ignored\n");
	submitted_count = 0;
	send_subscribe(4, HID_CONSOLE_SUB_FLAG_REPLAY_BOOT, HID_CONSOLE_LOG_LEVEL_ALL);
	drain_in_reports();

	char replayed2[1025];
	size_t rpos2 = 0;
	assert(submitted_reports[0][0] == HID_CONSOLE_VTYPE_CTRL);
	for (size_t i = 1; i < submitted_count; i++) {
		uint8_t expected_flags = HID_CONSOLE_LOG_FLAG_BOOT_REPLAY |
			(i == 1 ? HID_CONSOLE_LOG_FLAG_DROPPED_BEFORE : 0U);
		assert(submitted_reports[i][0] == HID_CONSOLE_VTYPE_LOG);
		assert(submitted_reports[i][2] == expected_flags);
		uint8_t len = submitted_reports[i][3];
		memcpy(replayed2 + rpos2, &submitted_reports[i][4], len);
		rpos2 += len;
	}
	assert(rpos2 == 1024);
	assert(memcmp(replayed, replayed2, 1024) == 0);

	reset_harness_and_ctx();
	registered_ops->iface_ready(&host_hid_console_dev, true);
	mid_log_chunk_size = 5;
	mid_log_hook = trigger_subscribe_mid_log;
	mid_transition_gen_flag = 0;
	emit_log(3, "FIRSTSECOND");
	assert(mid_transition_gen_flag == 1);
	drain_in_reports();
	assert(ctx.boot_len == 5 && memcmp(ctx.boot_buf, "FIRST", 5) == 0);
	assert(submitted_count == 1 && submitted_reports[0][0] == HID_CONSOLE_VTYPE_CTRL);

	submitted_count = 0;
	mid_log_chunk_size = 5;
	mid_log_hook = trigger_unsubscribe_mid_log;
	emit_log(3, "ALPHAOMEGA");
	assert(mid_transition_gen_flag == 2);
	drain_in_reports();
	assert(!hid_console_is_subscribed());
	assert(ctx.tx_len == 0);
}

static void test_live_overflow_and_ack_priority(void)
{
	reset_harness_and_ctx();
	registered_ops->iface_ready(&host_hid_console_dev, true);
	send_subscribe(1, 0, HID_CONSOLE_LOG_LEVEL_ALL);
	assert(inflight_report != NULL);
	assert(submitted_count == 1);

	char block[2349];
	memset(block, 'X', 2348);
	block[2348] = '\0';
	emit_log(3, block);
	assert(ctx.tx_len == 2048);
	assert(ctx.tx_dropped_bytes == 300);

	send_query(2);
	complete_in_transfer();
	run_due_works();

	assert(submitted_count == 2);
	assert(submitted_reports[1][0] == HID_CONSOLE_VTYPE_CTRL);
	assert(submitted_reports[1][1] == 2);
	assert(submitted_reports[1][2] == HID_CONSOLE_ST_OK);
	assert(hid_console_get_le32(&submitted_reports[1][20]) == 300);

	complete_in_transfer();
	run_due_works();
	assert(submitted_count == 3);
	assert(submitted_reports[2][0] == HID_CONSOLE_VTYPE_LOG);
	assert(submitted_reports[2][1] == 0);
	assert(submitted_reports[2][2] == HID_CONSOLE_LOG_FLAG_DROPPED_BEFORE);
	assert(submitted_reports[2][3] == 60);

	complete_in_transfer();
	run_due_works();
	assert(submitted_count == 4);
	assert(submitted_reports[3][0] == HID_CONSOLE_VTYPE_LOG);
	assert(submitted_reports[3][1] == 1);
	assert(submitted_reports[3][2] == 0);

	drain_in_reports();
	assert(ctx.tx_len == 0);
}

static void test_transient_enomem_retry(void)
{
	reset_harness_and_ctx();
	registered_ops->iface_ready(&host_hid_console_dev, true);

	submit_error_once = -ENOMEM;
	submit_error_count = 2;
	send_query(7);
	assert(submitted_count == 0);
	assert(!ctx.tx_busy);
	assert(ctx.ack_count == 1);

	advance_ms(2);
	assert(submitted_count == 0);
	assert(!ctx.tx_busy);

	advance_ms(2);
	assert(submitted_count == 1);
	assert(ctx.tx_busy);
	assert(ctx.ack_count == 0);
	assert(submitted_reports[0][0] == HID_CONSOLE_VTYPE_CTRL);
	assert(submitted_reports[0][1] == 7);
	complete_in_transfer();
	assert(!ctx.tx_busy);

	send_subscribe(8, 0, 0);
	drain_in_reports();
	submitted_count = 0;

	submit_error_once = -EBUSY;
	submit_error_count = 1;
	emit_log(3, "retry-log\n");
	assert(submitted_count == 0);
	assert(ctx.tx_len == 10);
	assert(ctx.log_tx_seq == 0);

	advance_ms(2);
	assert(submitted_count == 1);
	assert(submitted_reports[0][0] == HID_CONSOLE_VTYPE_LOG);
	assert(submitted_reports[0][1] == 0);
	assert(submitted_reports[0][3] == 10);
	assert(memcmp(&submitted_reports[0][4], "retry-log\n", 10) == 0);
	drain_in_reports();

	reset_harness_and_ctx();
	char big[1501];
	for (size_t i = 0; i < 1500; i++) {
		big[i] = (char)('A' + (i % 26));
	}
	big[1500] = '\0';
	emit_log(3, big);
	assert(ctx.boot_len == HID_CONSOLE_BOOT_BUF_SIZE && ctx.boot_wrapped);

	registered_ops->iface_ready(&host_hid_console_dev, true);
	send_subscribe(9, HID_CONSOLE_SUB_FLAG_REPLAY_BOOT, HID_CONSOLE_LOG_LEVEL_ALL);
	assert(submitted_count == 1 && submitted_reports[0][0] == HID_CONSOLE_VTYPE_CTRL);
	assert(inflight_report != NULL);

	submit_error_once = -ENOMEM;
	submit_error_count = 2;
	complete_in_transfer();
	run_due_works();
	assert(submitted_count == 1);
	assert(!ctx.tx_busy);
	assert(ctx.boot_replay_active && ctx.boot_replay_pos == 0 && ctx.log_tx_seq == 0);

	advance_ms(2);
	assert(submitted_count == 1);
	assert(!ctx.tx_busy);
	assert(ctx.boot_replay_active && ctx.boot_replay_pos == 0 && ctx.log_tx_seq == 0);

	advance_ms(2);
	assert(submitted_count == 2);
	assert(submitted_reports[1][0] == HID_CONSOLE_VTYPE_LOG);
	assert(submitted_reports[1][1] == 0);
	assert(submitted_reports[1][2] ==
	       (HID_CONSOLE_LOG_FLAG_BOOT_REPLAY | HID_CONSOLE_LOG_FLAG_DROPPED_BEFORE));
	assert(submitted_reports[1][3] == HID_CONSOLE_MAX_PAYLOAD);
	assert(memcmp(&submitted_reports[1][4], big + (1500 - HID_CONSOLE_BOOT_BUF_SIZE),
		      HID_CONSOLE_MAX_PAYLOAD) == 0);

	drain_in_reports();
	assert(submitted_count == 1 + (HID_CONSOLE_BOOT_BUF_SIZE + 59) / 60);
	assert(!ctx.boot_replay_active && ctx.boot_replay_pos == HID_CONSOLE_BOOT_BUF_SIZE);
	char replayed[HID_CONSOLE_BOOT_BUF_SIZE + 1];
	size_t rpos = 0;
	for (size_t i = 1; i < submitted_count; i++) {
		uint8_t expected_flags = HID_CONSOLE_LOG_FLAG_BOOT_REPLAY |
			(i == 1 ? HID_CONSOLE_LOG_FLAG_DROPPED_BEFORE : 0U);
		assert(submitted_reports[i][0] == HID_CONSOLE_VTYPE_LOG);
		assert(submitted_reports[i][1] == (uint8_t)(i - 1));
		assert(submitted_reports[i][2] == expected_flags);
		uint8_t len = submitted_reports[i][3];
		memcpy(replayed + rpos, &submitted_reports[i][4], len);
		rpos += len;
	}
	assert(rpos == HID_CONSOLE_BOOT_BUF_SIZE);
	assert(memcmp(replayed, big + (1500 - HID_CONSOLE_BOOT_BUF_SIZE),
		      HID_CONSOLE_BOOT_BUF_SIZE) == 0);
}

static void detach_during_submit(void)
{
	registered_ops->iface_ready(&host_hid_console_dev, false);
}

static void test_easydma_tx_busy_across_iface_ready_false(void)
{
	reset_harness_and_ctx();
	registered_ops->iface_ready(&host_hid_console_dev, true);
	send_subscribe(1, 0, 0);
	assert(inflight_report == tx_report_buf);
	assert(ctx.tx_busy);

	registered_ops->iface_ready(&host_hid_console_dev, false);
	assert(ctx.state == HID_CONSOLE_DETACHED);
	assert(ctx.tx_busy);

	registered_ops->iface_ready(&host_hid_console_dev, true);
	assert(ctx.state == HID_CONSOLE_IDLE);
	send_query(2);
	assert(submitted_count == 1);
	assert(ctx.ack_count == 1);

	uint8_t wrong_buf[64] = {0};
	registered_ops->input_report_done(&host_hid_console_dev, wrong_buf);
	assert(ctx.tx_busy);
	assert(submitted_count == 1);

	complete_in_transfer();
	run_due_works();
	assert(submitted_count == 2);
	assert(submitted_reports[1][1] == 2);
	assert(submitted_reports[1][2] == HID_CONSOLE_ST_OK);
	complete_in_transfer();

	submitted_count = 0;
	submit_hook = detach_during_submit;
	submit_error_once = -EACCES;
	submit_error_count = 1;
	send_query(3);
	assert(!ctx.tx_busy);
	assert(ctx.state == HID_CONSOLE_DETACHED);
	advance_ms(10);
	assert(submitted_count == 0);
}

static void inject_reset_and_second_overflow(void)
{
	uint8_t frame[64];
	make_cmd(frame, 19, HID_CONSOLE_CMD_FLAG_RESET, "hel", 3);
	registered_ops->output_report(&host_hid_console_dev, 64, frame);
	make_cmd(frame, 20, 0, "lo ", 3);
	registered_ops->output_report(&host_hid_console_dev, 64, frame);
}

static void inject_eom_after_second_overflow(void)
{
	uint8_t frame[64];
	make_cmd(frame, 21, HID_CONSOLE_CMD_FLAG_EOM, "world", 5);
	registered_ops->output_report(&host_hid_console_dev, 64, frame);
}

static void inject_reset_then_arm_eom(void)
{
	inject_reset_and_second_overflow();
	console_submit_hook = inject_eom_after_second_overflow;
}

static void inject_non_reset_eom_after_ctrl_overflow(void)
{
	uint8_t frame[64];
	make_cmd(frame, 49, HID_CONSOLE_CMD_FLAG_EOM, "info", 4);
	registered_ops->output_report(&host_hid_console_dev, 64, frame);
}

static void test_rx_gap_order(void)
{
	for (unsigned command = 0; command <= 1; command++) {
		reset_harness_and_ctx();
		registered_ops->iface_ready(&host_hid_console_dev, true);
		work_paused = true;
		uint8_t frame[64];
		make_cmd(frame, 40, HID_CONSOLE_CMD_FLAG_EOM, "seed", 4);
		send_out(frame);
		for (uint8_t i = 1; i < HID_CONSOLE_RX_MSGQ_DEPTH; i++) {
			make_cmd(frame, 40 + i, 0, NULL, 0);
			send_out(frame);
		}
		assert(ctx.rx_ring[ctx.rx_head].gap_kind == RX_GAP_NONE);
		send_query(48);
		if (command) {
			make_cmd(frame, 50, 0, "lost", 4);
			send_out(frame);
		}
		assert(ctx.rx_overflow_pending);
		console_submit_hook = inject_non_reset_eom_after_ctrl_overflow;
		work_paused = false;
		drain_in_reports();

		assert(ctx.rx_ring[0].gap_kind == (command ? RX_GAP_COMMAND : RX_GAP_CONTROL_ONLY));
		assert(submitted_count == 3);
		assert(submitted_reports[0][1] == 40 && submitted_reports[0][2] == HID_CONSOLE_ST_OK);
		assert(submitted_reports[1][1] == 48 && submitted_reports[1][2] == HID_CONSOLE_ST_EBUSY);
		assert(submitted_reports[1][4] == HID_CONSOLE_VTYPE_CTRL);
		assert(submitted_reports[2][1] == 49);
		assert(submitted_reports[2][2] == (command ? HID_CONSOLE_ST_EBUSY : HID_CONSOLE_ST_OK));
		assert(submitted_line_count == (command ? 1U : 2U));
		assert(strcmp(submitted_lines[0], "seed") == 0);
		if (!command) {
			assert(strcmp(submitted_lines[1], "info") == 0);
		}
		assert(ctx.rx_poison == HID_CONSOLE_ST_OK);
	}
}

static void test_rx_msgq_overflow_poison(void)
{
	reset_harness_and_ctx();
	registered_ops->iface_ready(&host_hid_console_dev, true);

	work_paused = true;
	uint8_t frame[64];
	for (uint8_t i = 0; i < 8; i++) {
		uint8_t flags = i == 0 ? HID_CONSOLE_CMD_FLAG_RESET : 0;
		make_cmd(frame, i, flags, "abcd", 4);
		send_out(frame);
	}
	make_cmd(frame, 8, 0, "LOST", 4);
	send_out(frame);
	assert(ctx.rx_overflow_pending && ctx.rx_overflow_cmd);

	work_paused = false;
	run_due_works();
	drain_in_reports();
	assert(submitted_count == 1);
	assert(submitted_reports[0][0] == HID_CONSOLE_VTYPE_CTRL);
	assert(submitted_reports[0][1] == 8);
	assert(submitted_reports[0][2] == HID_CONSOLE_ST_EBUSY);
	assert(ctx.rx_poison == HID_CONSOLE_ST_EBUSY);

	submitted_count = 0;
	make_cmd(frame, 9, HID_CONSOLE_CMD_FLAG_EOM, "END", 3);
	send_out(frame);
	drain_in_reports();
	assert(submitted_line_count == 0);
	assert(submitted_count == 1);
	assert(submitted_reports[0][0] == HID_CONSOLE_VTYPE_CTRL);
	assert(submitted_reports[0][1] == 9);
	assert(submitted_reports[0][2] == HID_CONSOLE_ST_EBUSY);
	assert(ctx.rx_poison == HID_CONSOLE_ST_OK);

	reset_harness_and_ctx();
	registered_ops->iface_ready(&host_hid_console_dev, true);
	work_paused = true;
	make_cmd(frame, 10, HID_CONSOLE_CMD_FLAG_RESET | HID_CONSOLE_CMD_FLAG_EOM, "seed1", 5);
	send_out(frame);
	for (uint8_t i = 0; i < 7; i++) {
		uint8_t flags = i == 0 ? HID_CONSOLE_CMD_FLAG_RESET : 0;
		make_cmd(frame, (uint8_t)(11 + i), flags, "xy", 2);
		send_out(frame);
	}
	make_cmd(frame, 18, 0, "DROP1", 5);
	send_out(frame);
	assert(ctx.rx_overflow_pending && ctx.rx_overflow_seq == 18);

	console_submit_hook = inject_reset_and_second_overflow;
	work_paused = false;
	run_due_works();
	drain_in_reports();

	assert(submitted_line_count == 1 && strcmp(submitted_lines[0], "seed1") == 0);
	assert(submitted_count == 3);
	assert(submitted_reports[0][1] == 10 && submitted_reports[0][2] == HID_CONSOLE_ST_OK);
	assert(submitted_reports[1][1] == 18 && submitted_reports[1][2] == HID_CONSOLE_ST_EBUSY);
	assert(submitted_reports[2][1] == 20 && submitted_reports[2][2] == HID_CONSOLE_ST_EBUSY);
	assert(ctx.rx_poison == HID_CONSOLE_ST_EBUSY);

	submitted_count = 0;
	make_cmd(frame, 21, HID_CONSOLE_CMD_FLAG_EOM, "world", 5);
	send_out(frame);
	drain_in_reports();
	assert(submitted_line_count == 1);
	assert(submitted_count == 1);
	assert(submitted_reports[0][1] == 21 && submitted_reports[0][2] == HID_CONSOLE_ST_EBUSY);
	assert(ctx.rx_poison == HID_CONSOLE_ST_OK);

	reset_harness_and_ctx();
	registered_ops->iface_ready(&host_hid_console_dev, true);
	work_paused = true;
	make_cmd(frame, 10, HID_CONSOLE_CMD_FLAG_RESET | HID_CONSOLE_CMD_FLAG_EOM, "seed1", 5);
	send_out(frame);
	make_cmd(frame, 11, HID_CONSOLE_CMD_FLAG_RESET | HID_CONSOLE_CMD_FLAG_EOM, "seed2", 5);
	send_out(frame);
	for (uint8_t i = 0; i < 6; i++) {
		uint8_t flags = i == 0 ? HID_CONSOLE_CMD_FLAG_RESET : 0;
		make_cmd(frame, (uint8_t)(12 + i), flags, "xy", 2);
		send_out(frame);
	}
	make_cmd(frame, 18, 0, "DROP1", 5);
	send_out(frame);

	console_submit_hook = inject_reset_then_arm_eom;
	work_paused = false;
	run_due_works();
	drain_in_reports();

	assert(submitted_line_count == 2);
	assert(strcmp(submitted_lines[0], "seed1") == 0);
	assert(strcmp(submitted_lines[1], "seed2") == 0);
	assert(submitted_count == 5);
	assert(submitted_reports[0][1] == 10 && submitted_reports[0][2] == HID_CONSOLE_ST_OK);
	assert(submitted_reports[1][1] == 11 && submitted_reports[1][2] == HID_CONSOLE_ST_OK);
	assert(submitted_reports[2][1] == 18 && submitted_reports[2][2] == HID_CONSOLE_ST_EBUSY);
	assert(submitted_reports[3][1] == 20 && submitted_reports[3][2] == HID_CONSOLE_ST_EBUSY);
	assert(submitted_reports[4][1] == 21 && submitted_reports[4][2] == HID_CONSOLE_ST_EBUSY);
	assert(ctx.rx_poison == HID_CONSOLE_ST_OK);

	reset_harness_and_ctx();
	registered_ops->iface_ready(&host_hid_console_dev, true);
	work_paused = true;
	for (uint8_t i = 1; i <= 8; i++) {
		uint8_t q[1] = {HID_CONSOLE_OP_QUERY};
		make_ctrl(frame, i, 0, q, 1);
		send_out(frame);
	}
	uint8_t q_drop[1] = {HID_CONSOLE_OP_QUERY};
	make_ctrl(frame, 9, 0, q_drop, 1);
	send_out(frame);
	assert(ctx.rx_overflow_pending && !ctx.rx_overflow_cmd);

	work_paused = false;
	run_due_works();
	drain_in_reports();
	assert(ctx.rx_len == 0 && ctx.rx_poison == HID_CONSOLE_ST_OK);
	assert(submitted_count >= 1);
	assert(submitted_reports[submitted_count - 1][1] == 9);
	assert(submitted_reports[submitted_count - 1][2] == HID_CONSOLE_ST_EBUSY);
	assert(submitted_reports[submitted_count - 1][4] == HID_CONSOLE_VTYPE_CTRL);

	submitted_count = 0;
	make_cmd(frame, 10, HID_CONSOLE_CMD_FLAG_EOM, "uptime", 6);
	send_out(frame);
	drain_in_reports();
	assert(submitted_line_count == 1 && strcmp(submitted_lines[0], "uptime") == 0);
	assert(submitted_count == 1 && submitted_reports[0][1] == 10);
	assert(submitted_reports[0][2] == HID_CONSOLE_ST_OK);

	reset_harness_and_ctx();
	registered_ops->iface_ready(&host_hid_console_dev, true);
	work_paused = true;
	make_cmd(frame, 40, HID_CONSOLE_CMD_FLAG_RESET | HID_CONSOLE_CMD_FLAG_EOM, "seed", 4);
	send_out(frame);
	for (uint8_t i = 0; i < 7; i++) {
		uint8_t q[1] = {HID_CONSOLE_OP_QUERY};
		make_ctrl(frame, (uint8_t)(41 + i), 0, q, 1);
		send_out(frame);
	}
	make_ctrl(frame, 48, 0, q_drop, 1);
	send_out(frame);
	console_submit_hook = inject_non_reset_eom_after_ctrl_overflow;
	work_paused = false;
	run_due_works();
	drain_in_reports();
	assert(submitted_line_count == 2);
	assert(strcmp(submitted_lines[0], "seed") == 0);
	assert(strcmp(submitted_lines[1], "info") == 0);

	reset_harness_and_ctx();
	registered_ops->iface_ready(&host_hid_console_dev, true);
	work_paused = true;
	make_cmd(frame, 50, HID_CONSOLE_CMD_FLAG_RESET, "part", 4);
	send_out(frame);
	for (uint8_t i = 0; i < 7; i++) {
		uint8_t q[1] = {HID_CONSOLE_OP_QUERY};
		make_ctrl(frame, (uint8_t)(51 + i), 0, q, 1);
		send_out(frame);
	}
	make_ctrl(frame, 58, 0, q_drop, 1);
	send_out(frame);
	work_paused = false;
	run_due_works();
	drain_in_reports();
	assert(ctx.rx_poison == HID_CONSOLE_ST_EBUSY);

	work_paused = true;
	for (uint8_t i = 0; i < 9; i++) {
		make_cmd(frame, (uint8_t)(60 + i), 0, "ab", 2);
		send_out(frame);
	}
	assert(ctx.rx_count == HID_CONSOLE_RX_MSGQ_DEPTH && ctx.rx_overflow_pending);
	registered_ops->iface_ready(&host_hid_console_dev, false);
	assert(ctx.rx_head == 0 && ctx.rx_count == 0);
	assert(!ctx.rx_overflow_pending && !ctx.rx_overflow_cmd);
	work_paused = false;
	run_due_works();
}

static void test_cmd_chunking_and_poison_latching(void)
{
	reset_harness_and_ctx();
	registered_ops->iface_ready(&host_hid_console_dev, true);

	char full[128];
	memset(full, 'a', 127);
	full[10] = '\t';
	full[127] = '\0';

	uint8_t frame[64];
	make_cmd(frame, 1, HID_CONSOLE_CMD_FLAG_RESET, full, 60);
	send_out(frame);
	make_cmd(frame, 2, 0, full + 60, 60);
	send_out(frame);
	make_cmd(frame, 3, HID_CONSOLE_CMD_FLAG_EOM, full + 120, 7);
	send_out(frame);
	drain_in_reports();

	assert(submitted_line_count == 1);
	assert(strcmp(submitted_lines[0], full) == 0);
	assert(submitted_count == 1);
	assert(submitted_reports[0][1] == 3);
	assert(submitted_reports[0][2] == HID_CONSOLE_ST_OK);
	assert(submitted_reports[0][3] == 4);
	assert(hid_console_get_le16(&submitted_reports[0][6]) == 127);

	submitted_count = 0;
	make_cmd(frame, 4, HID_CONSOLE_CMD_FLAG_EOM, NULL, 0);
	send_out(frame);
	drain_in_reports();
	assert(submitted_line_count == 1);
	assert(submitted_count == 1 && submitted_reports[0][2] == HID_CONSOLE_ST_OK);
	assert(hid_console_get_le16(&submitted_reports[0][6]) == 0);

	const uint8_t bad_bytes[] = {'\n', '\r', '\0', 0x1B, 0x7F, 0x80};
	for (size_t i = 0; i < sizeof(bad_bytes); i++) {
		submitted_count = 0;
		char bad_chunk[4] = {'i', 'n', (char)bad_bytes[i], 'o'};
		make_cmd(frame, (uint8_t)(10 + i * 2), 0, bad_chunk, 4);
		send_out(frame);
		make_cmd(frame, (uint8_t)(11 + i * 2), HID_CONSOLE_CMD_FLAG_EOM, "info", 4);
		send_out(frame);
		drain_in_reports();
		assert(submitted_line_count == 1);
		assert(submitted_count == 2);
		assert(submitted_reports[0][2] == HID_CONSOLE_ST_EINVAL);
		assert(submitted_reports[1][2] == HID_CONSOLE_ST_EINVAL);
		assert(ctx.rx_poison == HID_CONSOLE_ST_OK);
	}

	submitted_count = 0;
	make_cmd(frame, 30, HID_CONSOLE_CMD_FLAG_RESET, full, 60);
	send_out(frame);
	make_cmd(frame, 31, 0, full, 60);
	send_out(frame);
	make_cmd(frame, 32, 0, "12345678", 8);
	send_out(frame);
	make_cmd(frame, 33, HID_CONSOLE_CMD_FLAG_EOM, "ok", 2);
	send_out(frame);
	drain_in_reports();
	assert(submitted_line_count == 1);
	assert(submitted_count == 2);
	assert(submitted_reports[0][1] == 32 && submitted_reports[0][2] == HID_CONSOLE_ST_ENOSPC);
	assert(submitted_reports[1][1] == 33 && submitted_reports[1][2] == HID_CONSOLE_ST_ENOSPC);

	submitted_count = 0;
	make_cmd(frame, 40, 0x04, "badflag", 7);
	send_out(frame);
	make_cmd(frame, 41, HID_CONSOLE_CMD_FLAG_RESET | HID_CONSOLE_CMD_FLAG_EOM, "info", 4);
	send_out(frame);
	drain_in_reports();
	assert(submitted_line_count == 2 && strcmp(submitted_lines[1], "info") == 0);
	assert(submitted_count == 2);
	assert(submitted_reports[0][2] == HID_CONSOLE_ST_EINVAL);
	assert(submitted_reports[1][2] == HID_CONSOLE_ST_OK);

	submitted_count = 0;
	make_cmd(frame, 50, HID_CONSOLE_CMD_FLAG_RESET, "hel", 3);
	send_out(frame);
	memset(frame, 0, sizeof(frame));
	frame[0] = HID_CONSOLE_VTYPE_CMD;
	frame[1] = 51;
	frame[2] = 0;
	frame[3] = 61;
	send_out(frame);
	make_cmd(frame, 52, HID_CONSOLE_CMD_FLAG_EOM, "p", 1);
	send_out(frame);
	drain_in_reports();
	assert(submitted_line_count == 2);
	assert(submitted_count == 2);
	assert(submitted_reports[0][1] == 51 && submitted_reports[0][2] == HID_CONSOLE_ST_EINVAL);
	assert(submitted_reports[0][3] == 2 && submitted_reports[0][4] == HID_CONSOLE_VTYPE_CMD);
	assert(submitted_reports[1][1] == 52 && submitted_reports[1][2] == HID_CONSOLE_ST_EINVAL);
	assert(submitted_reports[1][3] == 4);
	assert(ctx.rx_poison == HID_CONSOLE_ST_OK);

	submitted_count = 0;
	make_cmd(frame, 53, HID_CONSOLE_CMD_FLAG_RESET, "in", 2);
	send_out(frame);
	uint8_t short_cmd[10] = {HID_CONSOLE_VTYPE_CMD, 54, 0, 20, 'f', 'o'};
	send_out_len(short_cmd, sizeof(short_cmd));
	make_cmd(frame, 55, HID_CONSOLE_CMD_FLAG_EOM, "fo", 2);
	send_out(frame);
	drain_in_reports();
	assert(submitted_line_count == 2);
	assert(submitted_count == 2);
	assert(submitted_reports[0][1] == 54 && submitted_reports[0][2] == HID_CONSOLE_ST_EINVAL);
	assert(submitted_reports[0][3] == 2);
	assert(submitted_reports[1][1] == 55 && submitted_reports[1][2] == HID_CONSOLE_ST_EINVAL);

	submitted_count = 0;
	make_cmd(frame, 56, HID_CONSOLE_CMD_FLAG_RESET, "up", 2);
	send_out(frame);
	uint8_t tiny_cmd[2] = {HID_CONSOLE_VTYPE_CMD, 57};
	send_out_len(tiny_cmd, sizeof(tiny_cmd));
	make_cmd(frame, 58, HID_CONSOLE_CMD_FLAG_EOM, "time", 4);
	send_out(frame);
	drain_in_reports();
	assert(submitted_line_count == 2);
	assert(submitted_count == 2);
	assert(submitted_reports[0][1] == 57 && submitted_reports[0][2] == HID_CONSOLE_ST_EINVAL);
	assert(submitted_reports[1][1] == 58 && submitted_reports[1][2] == HID_CONSOLE_ST_EINVAL);

	submitted_count = 0;
	make_cmd(frame, 59, HID_CONSOLE_CMD_FLAG_RESET, "bad", 3);
	send_out(frame);
	memset(frame, 0, sizeof(frame));
	frame[0] = HID_CONSOLE_VTYPE_CMD;
	frame[1] = 60;
	frame[2] = HID_CONSOLE_CMD_FLAG_EOM;
	frame[3] = 61;
	send_out(frame);
	drain_in_reports();
	assert(submitted_count == 1 && submitted_reports[0][1] == 60);
	assert(submitted_reports[0][2] == HID_CONSOLE_ST_EINVAL && submitted_reports[0][3] == 2);
	assert(ctx.rx_len == 0 && ctx.rx_poison == HID_CONSOLE_ST_OK);

	submitted_count = 0;
	make_cmd(frame, 61, HID_CONSOLE_CMD_FLAG_EOM, "list", 4);
	send_out(frame);
	drain_in_reports();
	assert(submitted_line_count == 3 && strcmp(submitted_lines[2], "list") == 0);
	assert(submitted_count == 1 && submitted_reports[0][2] == HID_CONSOLE_ST_OK);

	submitted_count = 0;
	console_submit_rc = -EBUSY;
	make_cmd(frame, 42, HID_CONSOLE_CMD_FLAG_EOM, "uptime", 6);
	assert(registered_ops->set_report(&host_hid_console_dev, HID_REPORT_TYPE_OUTPUT, 0, 64, frame) == 0);
	run_due_works();
	drain_in_reports();
	assert(submitted_count == 1 && submitted_reports[0][2] == HID_CONSOLE_ST_EBUSY);
	assert(hid_console_get_le16(&submitted_reports[0][6]) == 0);
	console_submit_rc = 0;

	submitted_count = 0;
	make_cmd(frame, 70, HID_CONSOLE_CMD_FLAG_RESET, full, 60);
	send_out(frame);
	make_cmd(frame, 71, 0, full, 60);
	send_out(frame);
	make_cmd(frame, 72, 0, "12345678", 8);
	send_out(frame);
	drain_in_reports();
	assert(ctx.rx_poison == HID_CONSOLE_ST_ENOSPC);
	assert(ctx.rx_len == 120);

	submitted_count = 0;
	memset(frame, 0, sizeof(frame));
	frame[0] = HID_CONSOLE_VTYPE_CMD;
	frame[1] = 73;
	frame[2] = HID_CONSOLE_CMD_FLAG_RESET;
	frame[3] = 61;
	send_out(frame);
	assert(ctx.rx_len == 0 && ctx.rx_poison == HID_CONSOLE_ST_EINVAL);
	make_cmd(frame, 74, HID_CONSOLE_CMD_FLAG_EOM, "info", 4);
	send_out(frame);
	drain_in_reports();
	assert(submitted_line_count == 3);
	assert(submitted_count == 2);
	assert(submitted_reports[0][1] == 73 && submitted_reports[0][2] == HID_CONSOLE_ST_EINVAL);
	assert(submitted_reports[0][3] == 2 && submitted_reports[0][4] == HID_CONSOLE_VTYPE_CMD);
	assert(submitted_reports[1][1] == 74 && submitted_reports[1][2] == HID_CONSOLE_ST_EINVAL);
	assert(submitted_reports[1][3] == 4);
	assert(ctx.rx_poison == HID_CONSOLE_ST_OK);

	submitted_count = 0;
	make_cmd(frame, 75, HID_CONSOLE_CMD_FLAG_RESET, full, 60);
	send_out(frame);
	make_cmd(frame, 76, 0, full, 60);
	send_out(frame);
	make_cmd(frame, 77, 0, "12345678", 8);
	send_out(frame);
	drain_in_reports();
	assert(ctx.rx_poison == HID_CONSOLE_ST_ENOSPC);

	submitted_count = 0;
	memset(frame, 0, sizeof(frame));
	frame[0] = HID_CONSOLE_VTYPE_CMD;
	frame[1] = 78;
	frame[2] = HID_CONSOLE_CMD_FLAG_RESET | 0x04;
	frame[3] = 61;
	send_out(frame);
	assert(ctx.rx_poison == HID_CONSOLE_ST_ENOSPC);
	make_cmd(frame, 79, HID_CONSOLE_CMD_FLAG_EOM, "info", 4);
	send_out(frame);
	drain_in_reports();
	assert(submitted_line_count == 3);
	assert(submitted_count == 2);
	assert(submitted_reports[0][1] == 78 && submitted_reports[0][2] == HID_CONSOLE_ST_EINVAL);
	assert(submitted_reports[1][1] == 79 && submitted_reports[1][2] == HID_CONSOLE_ST_ENOSPC);
	assert(ctx.rx_poison == HID_CONSOLE_ST_OK);

	work_paused = true;
	for (uint8_t i = 0; i < 8; i++) {
		uint8_t flags = i == 0 ? HID_CONSOLE_CMD_FLAG_RESET : 0;
		make_cmd(frame, (uint8_t)(80 + i), flags, "abcd", 4);
		send_out(frame);
	}
	make_cmd(frame, 88, 0, "LOST", 4);
	send_out(frame);
	work_paused = false;
	run_due_works();
	drain_in_reports();
	assert(ctx.rx_poison == HID_CONSOLE_ST_EBUSY);
	assert(ctx.rx_len == 32);

	submitted_count = 0;
	uint8_t short_reset_cmd[3] = {HID_CONSOLE_VTYPE_CMD, 89, HID_CONSOLE_CMD_FLAG_RESET};
	send_out_len(short_reset_cmd, sizeof(short_reset_cmd));
	assert(ctx.rx_len == 0 && ctx.rx_poison == HID_CONSOLE_ST_EINVAL);
	make_cmd(frame, 90, HID_CONSOLE_CMD_FLAG_EOM, "uptime", 6);
	send_out(frame);
	drain_in_reports();
	assert(submitted_line_count == 3);
	assert(submitted_count == 2);
	assert(submitted_reports[0][1] == 89 && submitted_reports[0][2] == HID_CONSOLE_ST_EINVAL);
	assert(submitted_reports[0][3] == 2 && submitted_reports[0][4] == HID_CONSOLE_VTYPE_CMD);
	assert(submitted_reports[1][1] == 90 && submitted_reports[1][2] == HID_CONSOLE_ST_EINVAL);
	assert(submitted_reports[1][3] == 4);
	assert(ctx.rx_poison == HID_CONSOLE_ST_OK);
}

static void test_log_level_filter_and_panic(void)
{
	reset_harness_and_ctx();
	registered_ops->iface_ready(&host_hid_console_dev, true);

	const uint8_t filters[] = {
		HID_CONSOLE_LOG_LEVEL_ALL,
		HID_CONSOLE_LOG_LEVEL_ERR,
		HID_CONSOLE_LOG_LEVEL_WRN,
		HID_CONSOLE_LOG_LEVEL_INF,
		HID_CONSOLE_LOG_LEVEL_DBG,
		HID_CONSOLE_LOG_LEVEL_RAW_ONLY,
	};
	const size_t expected_counts[] = {5, 2, 3, 4, 5, 1};

	for (size_t f = 0; f < sizeof(filters); f++) {
		send_subscribe((uint8_t)(1 + f), 0, filters[f]);
		drain_in_reports();
		submitted_count = 0;

		emit_log(0, "RAW\n");
		emit_log(1, "ERR\n");
		emit_log(2, "WRN\n");
		emit_log(3, "INF\n");
		emit_log(4, "DBG\n");
		drain_in_reports();

		char combined[256] = {0};
		size_t pos = 0;
		for (size_t i = 0; i < submitted_count; i++) {
			assert(submitted_reports[i][0] == HID_CONSOLE_VTYPE_LOG);
			uint8_t len = submitted_reports[i][3];
			memcpy(combined + pos, &submitted_reports[i][4], len);
			pos += len;
		}
		combined[pos] = '\0';
		size_t lines = 0;
		for (size_t i = 0; i < pos; i++) {
			if (combined[i] == '\n') {
				lines++;
			}
		}
		assert(lines == expected_counts[f]);
		assert(strstr(combined, "RAW\n") != NULL);
	}

	send_subscribe(20, 0, HID_CONSOLE_LOG_LEVEL_ERR);
	drain_in_reports();
	submitted_count = 0;
	log_backend_hid.api->dropped(&log_backend_hid, 3);
	drain_in_reports();
	assert(submitted_count == 1 && strstr((const char *)&submitted_reports[0][4], "3 messages dropped") != NULL);

	k_spinlock_key_t held_key = k_spin_lock(&ctx.lock);
	log_backend_hid.api->panic(&log_backend_hid);
	k_spin_unlock(&ctx.lock, held_key);

	submitted_count = 0;
	emit_log(0, "after-panic-raw\n");
	emit_log(1, "after-panic-err\n");
	log_backend_hid.api->dropped(&log_backend_hid, 5);
	uint8_t raw_bytes[4] = {'p', 'a', 'n', '!'};
	assert(log_backend_hid_char_out(raw_bytes, 4, &ctx) == 4);
	drain_in_reports();
	assert(submitted_count == 0);
	assert(ctx.tx_len == 0);
}

static void trigger_takeover_subscribe_mid_log(void)
{
	send_subscribe(90, 0, HID_CONSOLE_LOG_LEVEL_ALL);
}

static void test_resubscribe_session_takeover(void)
{
	reset_harness_and_ctx();
	registered_ops->iface_ready(&host_hid_console_dev, true);

	send_subscribe(1, 0, HID_CONSOLE_LOG_LEVEL_ALL);
	drain_in_reports();
	assert(ctx.session_gen == 1);

	emit_log(3, "first-live\n");
	drain_in_reports();
	assert(ctx.log_tx_seq == 1);

	send_query(2);
	assert(inflight_report != NULL);
	char flood[2200];
	memset(flood, 'Z', sizeof(flood) - 1);
	flood[sizeof(flood) - 1] = '\0';
	emit_log(3, flood);
	assert(ctx.tx_len == HID_CONSOLE_TX_BUF_SIZE);
	assert(ctx.tx_dropped_bytes > 0);

	uint8_t bad_cmd[64];
	make_cmd(bad_cmd, 3, HID_CONSOLE_CMD_FLAG_RESET, "part", 4);
	send_out(bad_cmd);
	make_cmd(bad_cmd, 4, 0x04, "badf", 4);
	send_out(bad_cmd);
	assert(ctx.rx_len == 4 && ctx.rx_poison == HID_CONSOLE_ST_EINVAL);

	complete_in_transfer();
	drain_in_reports();
	submitted_count = 0;
	send_subscribe(5, 0, HID_CONSOLE_LOG_LEVEL_INF);
	drain_in_reports();

	assert(ctx.state == HID_CONSOLE_SUBSCRIBED);
	assert(ctx.session_gen == 2);
	assert(ctx.tx_len == 0 && ctx.tx_dropped_bytes == 0 && ctx.tx_dropped_reported == 0);
	assert(ctx.log_tx_seq == 0);
	assert(ctx.rx_len == 0 && ctx.rx_poison == HID_CONSOLE_ST_OK);
	assert(submitted_count == 1);
	assert(submitted_reports[0][0] == HID_CONSOLE_VTYPE_CTRL);
	assert(submitted_reports[0][1] == 5 && submitted_reports[0][2] == HID_CONSOLE_ST_OK);
	assert(hid_console_get_le32(&submitted_reports[0][16]) == 2);
	assert(hid_console_get_le32(&submitted_reports[0][20]) == 0);

	submitted_count = 0;
	send_renew(6, 1);
	send_unsubscribe(7, 1);
	drain_in_reports();
	assert(submitted_count == 2);
	assert(submitted_reports[0][2] == HID_CONSOLE_ST_ENOENT);
	assert(submitted_reports[1][2] == HID_CONSOLE_ST_ENOENT);
	assert(ctx.session_gen == 2);

	submitted_count = 0;
	emit_log(3, "fresh\n");
	drain_in_reports();
	assert(submitted_count == 1);
	assert(submitted_reports[0][0] == HID_CONSOLE_VTYPE_LOG);
	assert(submitted_reports[0][1] == 0 && submitted_reports[0][2] == 0);

	submitted_count = 0;
	mid_log_chunk_size = 5;
	mid_log_hook = trigger_takeover_subscribe_mid_log;
	emit_log(3, "OLDCHNEWCH");
	drain_in_reports();
	assert(ctx.session_gen == 3);
	assert(ctx.tx_len == 0);
	assert(submitted_count == 1);
	assert(submitted_reports[0][0] == HID_CONSOLE_VTYPE_CTRL);
	assert(submitted_reports[0][1] == 90);
	assert(hid_console_get_le32(&submitted_reports[0][16]) == 3);
}

static void overflow_ack_ring_during_submit(void)
{
	k_spinlock_key_t key = k_spin_lock(&ctx.lock);
	for (uint8_t seq = 101; seq <= 108; seq++) {
		uint8_t ack[HID_CONSOLE_REPORT_SIZE];
		hid_console_encode_ack_cmd(ack, seq, HID_CONSOLE_ST_OK, seq);
		hid_console_enqueue_ack_locked(ack);
	}
	k_spin_unlock(&ctx.lock, key);
}

static void test_ack_ring_overflow_and_head_id(void)
{
	reset_harness_and_ctx();
	registered_ops->iface_ready(&host_hid_console_dev, true);

	send_query(1);
	assert(ctx.tx_busy && ctx.ack_count == 0 && ctx.ack_head_id == 1);

	for (uint8_t seq = 2; seq <= 11; seq++) {
		send_query(seq);
	}
	assert(ctx.ack_count == HID_CONSOLE_ACK_QUEUE_DEPTH);
	assert(ctx.ack_head_id == 3);

	submitted_count = 0;
	complete_in_transfer();
	drain_in_reports();
	assert(submitted_count == 8);
	for (size_t i = 0; i < 8; i++) {
		assert(submitted_reports[i][0] == HID_CONSOLE_VTYPE_CTRL);
		assert(submitted_reports[i][1] == (uint8_t)(4 + i));
	}
	assert(ctx.ack_count == 0 && ctx.ack_head_id == 11);

	submitted_count = 0;
	submit_hook = overflow_ack_ring_during_submit;
	send_query(100);
	assert(submitted_count == 1 && submitted_reports[0][1] == 100);
	assert(ctx.ack_count == HID_CONSOLE_ACK_QUEUE_DEPTH);

	complete_in_transfer();
	drain_in_reports();
	assert(submitted_count == 9);
	for (size_t i = 0; i < 8; i++) {
		assert(submitted_reports[1 + i][1] == (uint8_t)(101 + i));
	}
	assert(ctx.ack_count == 0);
}

static void detach_after_submit(void)
{
	registered_ops->iface_ready(&host_hid_console_dev, false);
}

static void detach_reattach_and_query_after_submit(void)
{
	registered_ops->iface_ready(&host_hid_console_dev, false);
	registered_ops->iface_ready(&host_hid_console_dev, true);
	uint8_t req[64];
	uint8_t q[1] = {HID_CONSOLE_OP_QUERY};
	make_ctrl(req, 77, 0, q, 1);
	registered_ops->output_report(&host_hid_console_dev, 64, req);
}

static void test_sync_tx_done_and_detach_after_submit(void)
{
	reset_harness_and_ctx();
	registered_ops->iface_ready(&host_hid_console_dev, true);

	work_paused = true;
	send_query(1);
	send_query(2);
	post_submit_hook = complete_in_transfer;
	work_paused = false;
	run_due_works();
	assert(submitted_count == 2);
	assert(submitted_reports[0][1] == 1);
	assert(submitted_reports[1][1] == 2);
	assert(ctx.ack_count == 0);
	complete_in_transfer();
	run_due_works();
	assert(!ctx.tx_busy && submitted_count == 2);

	send_subscribe(3, 0, HID_CONSOLE_LOG_LEVEL_ALL);
	drain_in_reports();
	submitted_count = 0;
	char two_chunks[91];
	memset(two_chunks, 'L', 90);
	two_chunks[90] = '\0';
	post_submit_hook = complete_in_transfer;
	emit_log(3, two_chunks);
	run_due_works();
	assert(submitted_count == 2);
	assert(submitted_reports[0][0] == HID_CONSOLE_VTYPE_LOG && submitted_reports[0][1] == 0);
	assert(submitted_reports[0][3] == 60);
	assert(submitted_reports[1][0] == HID_CONSOLE_VTYPE_LOG && submitted_reports[1][1] == 1);
	assert(submitted_reports[1][3] == 30);
	complete_in_transfer();
	run_due_works();
	assert(ctx.tx_len == 0 && !ctx.tx_busy);

	reset_harness_and_ctx();
	registered_ops->iface_ready(&host_hid_console_dev, true);
	post_submit_hook = detach_after_submit;
	send_query(10);
	assert(ctx.state == HID_CONSOLE_DETACHED);
	assert(ctx.tx_busy);
	assert(ctx.ack_count == 0);
	complete_in_transfer();
	run_due_works();
	assert(!ctx.tx_busy);

	reset_harness_and_ctx();
	registered_ops->iface_ready(&host_hid_console_dev, true);
	post_submit_hook = detach_reattach_and_query_after_submit;
	send_query(11);
	assert(ctx.state == HID_CONSOLE_IDLE);
	assert(ctx.tx_busy);
	assert(submitted_count == 1 && submitted_reports[0][1] == 11);
	assert(ctx.ack_count == 1);
	complete_in_transfer();
	run_due_works();
	assert(submitted_count == 2 && submitted_reports[1][1] == 77);
	complete_in_transfer();
	assert(!ctx.tx_busy && ctx.ack_count == 0);
}

static void ready_inside_register(void)
{
	registered_ops->iface_ready(&host_hid_console_dev, true);
}

static void test_init_dev_before_register(void)
{
	memset(&ctx, 0, sizeof(ctx));
	registered_work_count = 0;
	register_error_once = 0;
	register_hook = ready_inside_register;
	dev_ready = true;
	assert(hid_console_init() == 0);
	assert(ctx.dev == &host_hid_console_dev);
	assert(ctx.iface_ready && ctx.state == HID_CONSOLE_IDLE);

	memset(&ctx, 0, sizeof(ctx));
	registered_work_count = 0;
	register_error_once = -EINVAL;
	register_hook = NULL;
	assert(hid_console_init() == -EINVAL);
	assert(ctx.dev == NULL);
}

int main(void)
{
	test_init_dev_before_register();
	test_protocol_validation();
	test_state_lease_and_stale_gen();
	test_boot_ring_wrap_and_non_destructive_replay();
	test_live_overflow_and_ack_priority();
	test_transient_enomem_retry();
	test_easydma_tx_busy_across_iface_ready_false();
	test_rx_gap_order();
	test_rx_msgq_overflow_poison();
	test_cmd_chunking_and_poison_latching();
	test_resubscribe_session_takeover();
	test_ack_ring_overflow_and_head_id();
	test_sync_tx_done_and_detach_after_submit();
	test_log_level_filter_and_panic();
	puts("receiver hid_console host tests: PASS");
	return 0;
}
