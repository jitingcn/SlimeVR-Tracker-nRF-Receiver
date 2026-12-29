/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2026 SlimeVR Contributors

	Permission is hereby granted, free of charge, to any person obtaining a copy
	of this software and associated documentation files (the "Software"), to deal
	in the Software without restriction, including without limitation the rights
	to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
	copies of the Software, and to permit persons to whom the Software is
	furnished to do so, subject to the following conditions:

	The above copyright notice and this permission notice shall be included in
	all copies or substantial portions of the Software.

	THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
	IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
	FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
	AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
	LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
	OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
	THE SOFTWARE.
*/
#include "hid_console.h"
#include "hid_console_protocol.h"
#include "console.h"

#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>
#include <zephyr/usb/class/usbd_hid.h>
#if defined(CONFIG_LOG)
#include <zephyr/logging/log_backend.h>
#include <zephyr/logging/log_backend_std.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/logging/log_output.h>
#endif

/* Never call LOG_* or printk inside this translation unit to avoid log-backend recursion. */

#define HID_CONSOLE_BOOT_BUF_SIZE 1024U
#define HID_CONSOLE_LEASE_MS 15000U
#define HID_CONSOLE_RX_MSGQ_DEPTH 8U
#define HID_CONSOLE_ACK_QUEUE_DEPTH 8U
#define HID_CONSOLE_TX_RETRY_MS 2U

#if defined(CONFIG_RECEIVER_HID_CONSOLE_TX_BUF_SIZE)
#define HID_CONSOLE_TX_BUF_SIZE ((size_t)CONFIG_RECEIVER_HID_CONSOLE_TX_BUF_SIZE)
#else
#define HID_CONSOLE_TX_BUF_SIZE 2048U
#endif

BUILD_ASSERT(HID_CONSOLE_TX_BUF_SIZE >= 512U && HID_CONSOLE_TX_BUF_SIZE <= 8192U,
	     "HID console TX buffer size out of range");
BUILD_ASSERT(CONSOLE_LINE_MAX_LEN >= 2U, "Console line max length must hold an empty line");

enum hid_console_state {
	HID_CONSOLE_DETACHED = HID_CONSOLE_STATE_DETACHED,
	HID_CONSOLE_IDLE = HID_CONSOLE_STATE_IDLE,
	HID_CONSOLE_SUBSCRIBED = HID_CONSOLE_STATE_SUBSCRIBED,
};

enum hid_console_rx_gap {
	RX_GAP_NONE,
	RX_GAP_CONTROL_ONLY,
	RX_GAP_COMMAND,
};

struct hid_console_rx_frame {
	uint32_t iface_epoch;
	uint8_t raw_len;
	uint8_t gap_kind;
	uint8_t gap_vtype;
	uint8_t gap_seq;
	uint8_t data[HID_CONSOLE_REPORT_SIZE];
};

BUILD_ASSERT(sizeof(struct hid_console_rx_frame) == 72U, "HID console RX frame size");

struct hid_console_ctx {
	struct k_spinlock lock;
	const struct device *dev;
	enum hid_console_state state;
	bool iface_ready;
	bool tx_busy;
	bool boot_frozen;
	bool boot_wrapped;
	bool boot_replay_active;
	uint8_t ack_head;
	uint8_t ack_count;

	uint32_t iface_epoch;
	uint32_t tx_reset_gen;
	uint32_t next_session_gen;
	uint32_t session_gen;
	uint32_t idle_duration_ms;
	atomic_t in_panic;
	int64_t lease_deadline_ms;

	uint8_t log_level;
	uint8_t log_tx_seq;

	uint16_t boot_head;
	uint16_t boot_len;
	uint16_t boot_replay_pos;
	uint8_t boot_buf[HID_CONSOLE_BOOT_BUF_SIZE];

	uint16_t tx_head;
	uint16_t tx_len;
	uint32_t tx_dropped_bytes;
	uint32_t tx_dropped_reported;
	uint8_t tx_buf[HID_CONSOLE_TX_BUF_SIZE];

	uint8_t ack_ring[HID_CONSOLE_ACK_QUEUE_DEPTH][HID_CONSOLE_REPORT_SIZE];
	uint32_t ack_head_id;

	struct hid_console_rx_frame rx_ring[HID_CONSOLE_RX_MSGQ_DEPTH];
	uint8_t rx_head;
	uint8_t rx_count;
	bool rx_overflow_pending;
	bool rx_overflow_cmd;
	uint8_t rx_overflow_vtype;
	uint8_t rx_overflow_seq;

	uint16_t rx_len;
	uint8_t rx_poison;
	char rx_buf[CONSOLE_LINE_MAX_LEN - 1U];

	struct k_work rx_work;
	struct k_work_delayable tx_work;
	struct k_work_delayable lease_work;
};

static struct hid_console_ctx ctx;
static uint8_t tx_report_buf[HID_CONSOLE_REPORT_SIZE] __aligned(sizeof(void *));

static const uint8_t hid_console_report_desc[] = {
	HID_USAGE_PAGE16(HID_CONSOLE_USAGE_PAGE),
	HID_USAGE(0x01),
	HID_COLLECTION(HID_COLLECTION_APPLICATION),
		HID_USAGE(0x01),
		HID_REPORT_SIZE(8),
		HID_REPORT_COUNT(64),
		HID_INPUT(0x02),
		HID_USAGE(0x02),
		HID_REPORT_SIZE(8),
		HID_REPORT_COUNT(64),
		HID_OUTPUT(0x02),
	HID_END_COLLECTION,
};

bool hid_console_is_subscribed(void)
{
	k_spinlock_key_t key = k_spin_lock(&ctx.lock);
	bool subscribed = ctx.state == HID_CONSOLE_SUBSCRIBED;
	k_spin_unlock(&ctx.lock, key);
	return subscribed;
}

static void boot_ring_write_locked(const uint8_t *data, size_t length)
{
	if (length == 0U) {
		return;
	}

	if (length >= HID_CONSOLE_BOOT_BUF_SIZE) {
		if (length > HID_CONSOLE_BOOT_BUF_SIZE || ctx.boot_len > 0U) {
			ctx.boot_wrapped = true;
		}
		memcpy(ctx.boot_buf, data + (length - HID_CONSOLE_BOOT_BUF_SIZE),
		       HID_CONSOLE_BOOT_BUF_SIZE);
		ctx.boot_head = 0U;
		ctx.boot_len = HID_CONSOLE_BOOT_BUF_SIZE;
		return;
	}

	if ((size_t)ctx.boot_len + length > HID_CONSOLE_BOOT_BUF_SIZE) {
		size_t overflow = ((size_t)ctx.boot_len + length) - HID_CONSOLE_BOOT_BUF_SIZE;
		ctx.boot_head = (uint16_t)(((size_t)ctx.boot_head + overflow) %
					   HID_CONSOLE_BOOT_BUF_SIZE);
		ctx.boot_len = (uint16_t)((size_t)ctx.boot_len - overflow);
		ctx.boot_wrapped = true;
	}

	size_t tail = ((size_t)ctx.boot_head + ctx.boot_len) % HID_CONSOLE_BOOT_BUF_SIZE;
	size_t first = MIN(length, HID_CONSOLE_BOOT_BUF_SIZE - tail);
	memcpy(&ctx.boot_buf[tail], data, first);
	if (first < length) {
		memcpy(ctx.boot_buf, data + first, length - first);
	}
	ctx.boot_len = (uint16_t)((size_t)ctx.boot_len + length);
}

static void boot_ring_peek_locked(uint16_t offset, uint8_t *dst, uint16_t len)
{
	size_t start = ((size_t)ctx.boot_head + offset) % HID_CONSOLE_BOOT_BUF_SIZE;
	size_t first = MIN((size_t)len, HID_CONSOLE_BOOT_BUF_SIZE - start);
	memcpy(dst, &ctx.boot_buf[start], first);
	if (first < len) {
		memcpy(dst + first, ctx.boot_buf, len - first);
	}
}

static void tx_ring_write_locked(const uint8_t *data, size_t length)
{
	if (length == 0U) {
		return;
	}

	size_t avail = HID_CONSOLE_TX_BUF_SIZE - ctx.tx_len;
	size_t to_write = MIN(length, avail);
	if (to_write > 0U) {
		size_t tail = ((size_t)ctx.tx_head + ctx.tx_len) % HID_CONSOLE_TX_BUF_SIZE;
		size_t first = MIN(to_write, HID_CONSOLE_TX_BUF_SIZE - tail);
		memcpy(&ctx.tx_buf[tail], data, first);
		if (first < to_write) {
			memcpy(ctx.tx_buf, data + first, to_write - first);
		}
		ctx.tx_len = (uint16_t)((size_t)ctx.tx_len + to_write);
	}

	if (to_write < length) {
		uint32_t dropped = (uint32_t)(length - to_write);
		if (UINT32_MAX - ctx.tx_dropped_bytes < dropped) {
			ctx.tx_dropped_bytes = UINT32_MAX;
		} else {
			ctx.tx_dropped_bytes += dropped;
		}
	}
}

static void tx_ring_peek_locked(uint8_t *dst, uint16_t len)
{
	size_t first = MIN((size_t)len, HID_CONSOLE_TX_BUF_SIZE - ctx.tx_head);
	memcpy(dst, &ctx.tx_buf[ctx.tx_head], first);
	if (first < len) {
		memcpy(dst + first, ctx.tx_buf, len - first);
	}
}

static void tx_ring_consume_locked(uint16_t len)
{
	ctx.tx_head = (uint16_t)(((size_t)ctx.tx_head + len) % HID_CONSOLE_TX_BUF_SIZE);
	ctx.tx_len = (uint16_t)(ctx.tx_len - len);
}

static bool hid_console_has_tx_locked(void)
{
	if (ctx.ack_count > 0U) {
		return true;
	}
	if (ctx.state != HID_CONSOLE_SUBSCRIBED) {
		return false;
	}
	if (ctx.boot_replay_active && ctx.boot_replay_pos < ctx.boot_len) {
		return true;
	}
	return ctx.tx_len > 0U;
}

static void hid_console_enqueue_ack_locked(const uint8_t ack[HID_CONSOLE_REPORT_SIZE])
{
	if (ctx.ack_count == HID_CONSOLE_ACK_QUEUE_DEPTH) {
		ctx.ack_head = (uint8_t)((ctx.ack_head + 1U) % HID_CONSOLE_ACK_QUEUE_DEPTH);
		ctx.ack_count--;
		ctx.ack_head_id++;
	}

	uint8_t tail = (uint8_t)((ctx.ack_head + ctx.ack_count) % HID_CONSOLE_ACK_QUEUE_DEPTH);
	memcpy(ctx.ack_ring[tail], ack, HID_CONSOLE_REPORT_SIZE);
	ctx.ack_count++;
}

static void hid_console_fill_snapshot_locked(struct hid_console_status_snapshot *snap,
					     uint32_t uptime_ms)
{
	snap->state = (uint8_t)ctx.state;
	snap->caps = HID_CONSOLE_CAPS_ALL;
	snap->max_line_len = (uint16_t)(CONSOLE_LINE_MAX_LEN - 1U);
	snap->lease_ms = HID_CONSOLE_LEASE_MS;
	snap->boot_buffered_bytes = ctx.boot_len;
	snap->session_gen = ctx.state == HID_CONSOLE_SUBSCRIBED ? ctx.session_gen : 0U;
	snap->tx_dropped_bytes = ctx.state == HID_CONSOLE_SUBSCRIBED ? ctx.tx_dropped_bytes : 0U;
	snap->uptime_ms = uptime_ms;
}

static void hid_console_clear_session_locked(void)
{
	ctx.session_gen = 0U;
	ctx.tx_reset_gen++;
	ctx.tx_head = 0U;
	ctx.tx_len = 0U;
	ctx.tx_dropped_bytes = 0U;
	ctx.tx_dropped_reported = 0U;
	ctx.boot_replay_active = false;
	ctx.boot_replay_pos = 0U;
	ctx.rx_len = 0U;
	ctx.rx_poison = HID_CONSOLE_ST_OK;
}

static void hid_console_tx_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	if (ctx.dev == NULL) {
		return;
	}

	enum tx_source {
		TX_SRC_NONE = 0,
		TX_SRC_ACK,
		TX_SRC_BOOT,
		TX_SRC_LIVE,
	} src = TX_SRC_NONE;

	k_spinlock_key_t key = k_spin_lock(&ctx.lock);
	if (!ctx.iface_ready || ctx.tx_busy) {
		k_spin_unlock(&ctx.lock, key);
		return;
	}

	uint32_t snap_iface_epoch = ctx.iface_epoch;
	uint32_t snap_reset_gen = ctx.tx_reset_gen;
	uint32_t snap_ack_id = 0U;
	uint32_t snap_dropped_bytes = 0U;
	uint16_t snap_chunk_len = 0U;

	if (ctx.ack_count > 0U) {
		src = TX_SRC_ACK;
		snap_ack_id = ctx.ack_head_id;
		memcpy(tx_report_buf, ctx.ack_ring[ctx.ack_head], HID_CONSOLE_REPORT_SIZE);
	} else if (ctx.state == HID_CONSOLE_SUBSCRIBED &&
		   ctx.boot_replay_active &&
		   ctx.boot_replay_pos < ctx.boot_len) {
		src = TX_SRC_BOOT;
		uint16_t remaining = (uint16_t)(ctx.boot_len - ctx.boot_replay_pos);
		snap_chunk_len = remaining > HID_CONSOLE_MAX_PAYLOAD
			? HID_CONSOLE_MAX_PAYLOAD : remaining;
		uint8_t chunk[HID_CONSOLE_MAX_PAYLOAD];
		boot_ring_peek_locked(ctx.boot_replay_pos, chunk, snap_chunk_len);
		uint8_t flags = HID_CONSOLE_LOG_FLAG_BOOT_REPLAY |
			((ctx.boot_replay_pos == 0U && ctx.boot_wrapped)
				? HID_CONSOLE_LOG_FLAG_DROPPED_BEFORE : 0U);
		hid_console_encode_log_frame(tx_report_buf, ctx.log_tx_seq, flags,
					     chunk, (uint8_t)snap_chunk_len);
	} else if (ctx.state == HID_CONSOLE_SUBSCRIBED && ctx.tx_len > 0U) {
		src = TX_SRC_LIVE;
		snap_chunk_len = ctx.tx_len > HID_CONSOLE_MAX_PAYLOAD
			? HID_CONSOLE_MAX_PAYLOAD : ctx.tx_len;
		uint8_t chunk[HID_CONSOLE_MAX_PAYLOAD];
		tx_ring_peek_locked(chunk, snap_chunk_len);
		snap_dropped_bytes = ctx.tx_dropped_bytes;
		uint8_t flags = (snap_dropped_bytes != ctx.tx_dropped_reported)
			? HID_CONSOLE_LOG_FLAG_DROPPED_BEFORE : 0U;
		hid_console_encode_log_frame(tx_report_buf, ctx.log_tx_seq, flags,
					     chunk, (uint8_t)snap_chunk_len);
	}

	if (src == TX_SRC_NONE) {
		k_spin_unlock(&ctx.lock, key);
		return;
	}

	ctx.tx_busy = true;
	k_spin_unlock(&ctx.lock, key);

	int ret = hid_device_submit_report(ctx.dev, HID_CONSOLE_REPORT_SIZE, tx_report_buf);

	bool schedule_retry = false;
	bool schedule_now = false;
	key = k_spin_lock(&ctx.lock);
	if (ret == 0) {
		/* EasyDMA owns tx_report_buf until input_report_done_cb clears tx_busy. */
		if (ctx.iface_epoch == snap_iface_epoch) {
			if (src == TX_SRC_ACK) {
				if (ctx.ack_count > 0U && ctx.ack_head_id == snap_ack_id) {
					ctx.ack_head = (uint8_t)((ctx.ack_head + 1U) %
								 HID_CONSOLE_ACK_QUEUE_DEPTH);
					ctx.ack_count--;
					ctx.ack_head_id++;
				}
			} else if (ctx.tx_reset_gen == snap_reset_gen) {
				if (src == TX_SRC_BOOT) {
					ctx.boot_replay_pos =
						(uint16_t)(ctx.boot_replay_pos + snap_chunk_len);
					if (ctx.boot_replay_pos >= ctx.boot_len) {
						ctx.boot_replay_active = false;
					}
					ctx.log_tx_seq++;
				} else if (src == TX_SRC_LIVE) {
					tx_ring_consume_locked(snap_chunk_len);
					ctx.tx_dropped_reported = snap_dropped_bytes;
					ctx.log_tx_seq++;
				}
			}
		}
	} else {
		ctx.tx_busy = false;
		if (ctx.iface_ready) {
			if (ctx.iface_epoch == snap_iface_epoch) {
				if (ret != -EACCES && ret != -ENODEV) {
					schedule_retry = true;
				}
			} else if (hid_console_has_tx_locked()) {
				schedule_now = true;
			}
		}
	}
	k_spin_unlock(&ctx.lock, key);

	if (schedule_retry) {
		k_work_reschedule(&ctx.tx_work, K_MSEC(HID_CONSOLE_TX_RETRY_MS));
	} else if (schedule_now) {
		k_work_schedule(&ctx.tx_work, K_NO_WAIT);
	}
}

static void hid_console_lease_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	int64_t now_ms = k_uptime_get();
	k_spinlock_key_t key = k_spin_lock(&ctx.lock);
	if (ctx.state == HID_CONSOLE_SUBSCRIBED && now_ms >= ctx.lease_deadline_ms) {
		ctx.state = HID_CONSOLE_IDLE;
		hid_console_clear_session_locked();
	}
	k_spin_unlock(&ctx.lock, key);
}

static bool hid_console_apply_rx_gap_locked(bool gap_cmd, uint8_t gap_vtype, uint8_t gap_seq)
{
	if ((gap_cmd || ctx.rx_len > 0U) && ctx.rx_poison == HID_CONSOLE_ST_OK) {
		ctx.rx_poison = HID_CONSOLE_ST_EBUSY;
	}
	uint8_t ack[HID_CONSOLE_REPORT_SIZE];
	hid_console_encode_ack_err(ack, gap_seq, HID_CONSOLE_ST_EBUSY, gap_vtype, 0U);
	hid_console_enqueue_ack_locked(ack);
	return !ctx.tx_busy;
}

static void hid_console_handle_ctrl_req(uint8_t seq, uint8_t flags, const uint8_t *payload,
					uint8_t len, uint32_t frame_epoch)
{
	struct hid_console_ctrl_req req;
	uint8_t parse_st = hid_console_parse_ctrl_req(flags, payload, len, &req);

	int64_t now_ms = k_uptime_get();
	bool arm_lease = false;
	bool cancel_lease = false;
	bool print_banner = false;
	bool kick_tx = false;
	uint8_t ack[HID_CONSOLE_REPORT_SIZE];

	k_spinlock_key_t key = k_spin_lock(&ctx.lock);
	if (!ctx.iface_ready || ctx.state == HID_CONSOLE_DETACHED ||
	    ctx.iface_epoch != frame_epoch) {
		k_spin_unlock(&ctx.lock, key);
		return;
	}

	if (parse_st != HID_CONSOLE_ST_OK) {
		if (req.op_known) {
			struct hid_console_status_snapshot snap;
			hid_console_fill_snapshot_locked(&snap, (uint32_t)now_ms);
			hid_console_encode_ack_ctrl(ack, seq, parse_st, req.op, &snap);
		} else {
			uint8_t err_op = (flags == 0U && len >= 1U) ? req.op : 0U;
			hid_console_encode_ack_err(ack, seq, parse_st, HID_CONSOLE_VTYPE_CTRL,
						   err_op);
		}
		hid_console_enqueue_ack_locked(ack);
		kick_tx = !ctx.tx_busy;
		k_spin_unlock(&ctx.lock, key);
		if (kick_tx) {
			k_work_schedule(&ctx.tx_work, K_NO_WAIT);
		}
		return;
	}

	uint8_t status = HID_CONSOLE_ST_OK;

	switch (req.op) {
	case HID_CONSOLE_OP_QUERY:
		break;

	case HID_CONSOLE_OP_SUBSCRIBE:
		ctx.state = HID_CONSOLE_SUBSCRIBED;
		ctx.next_session_gen++;
		if (ctx.next_session_gen == 0U) {
			ctx.next_session_gen = 1U;
		}
		ctx.session_gen = ctx.next_session_gen;
		ctx.log_level = req.log_level;
		ctx.tx_reset_gen++;
		ctx.tx_head = 0U;
		ctx.tx_len = 0U;
		ctx.tx_dropped_bytes = 0U;
		ctx.tx_dropped_reported = 0U;
		ctx.log_tx_seq = 0U;
		ctx.rx_len = 0U;
		ctx.rx_poison = HID_CONSOLE_ST_OK;
		ctx.boot_frozen = true;
		ctx.boot_replay_active = ((req.sub_flags & HID_CONSOLE_SUB_FLAG_REPLAY_BOOT) != 0U)
					 && (ctx.boot_len > 0U);
		ctx.boot_replay_pos = 0U;
		ctx.lease_deadline_ms = now_ms + HID_CONSOLE_LEASE_MS;
		arm_lease = true;
		print_banner = (req.sub_flags & HID_CONSOLE_SUB_FLAG_PRINT_BANNER) != 0U;
		break;

	case HID_CONSOLE_OP_RENEW:
		if (ctx.state != HID_CONSOLE_SUBSCRIBED || req.session_gen == 0U ||
		    req.session_gen != ctx.session_gen) {
			status = HID_CONSOLE_ST_ENOENT;
		} else {
			ctx.lease_deadline_ms = now_ms + HID_CONSOLE_LEASE_MS;
			arm_lease = true;
		}
		break;

	case HID_CONSOLE_OP_UNSUBSCRIBE:
		if (ctx.state == HID_CONSOLE_SUBSCRIBED && req.session_gen != 0U &&
		    req.session_gen != ctx.session_gen) {
			status = HID_CONSOLE_ST_ENOENT;
		} else {
			ctx.state = HID_CONSOLE_IDLE;
			hid_console_clear_session_locked();
			cancel_lease = true;
		}
		break;

	default:
		status = HID_CONSOLE_ST_EINVAL;
		break;
	}

	struct hid_console_status_snapshot snap;
	hid_console_fill_snapshot_locked(&snap, (uint32_t)now_ms);
	hid_console_encode_ack_ctrl(ack, seq, status, req.op, &snap);
	hid_console_enqueue_ack_locked(ack);
	kick_tx = !ctx.tx_busy;
	k_spin_unlock(&ctx.lock, key);

	if (arm_lease) {
		k_work_reschedule(&ctx.lease_work, K_MSEC(HID_CONSOLE_LEASE_MS));
	} else if (cancel_lease) {
		(void)k_work_cancel_delayable(&ctx.lease_work);
	}

	if (kick_tx) {
		k_work_schedule(&ctx.tx_work, K_NO_WAIT);
	}

	if (print_banner) {
		console_print_banner();
#if defined(CONFIG_LOG)
		log_thread_trigger();
#endif
	}
}

static void hid_console_handle_cmd_data(uint8_t seq, uint8_t flags, const uint8_t *payload,
					uint8_t len, uint32_t frame_epoch)
{
	bool is_eom = (flags & HID_CONSOLE_CMD_FLAG_EOM) != 0U;
	bool is_reset = (flags & HID_CONSOLE_CMD_FLAG_RESET) != 0U;
	bool bad_flags = (flags & ~HID_CONSOLE_CMD_FLAGS_VALID) != 0U;

	bool submit_line = false;
	char line_copy[CONSOLE_LINE_MAX_LEN];
	uint16_t line_len = 0U;
	bool send_ack = false;
	uint8_t ack_status = HID_CONSOLE_ST_OK;
	uint16_t ack_len = 0U;
	bool kick_tx = false;

	k_spinlock_key_t key = k_spin_lock(&ctx.lock);
	if (!ctx.iface_ready || ctx.state == HID_CONSOLE_DETACHED ||
	    ctx.iface_epoch != frame_epoch) {
		k_spin_unlock(&ctx.lock, key);
		return;
	}

	if (bad_flags) {
		uint8_t err = ctx.rx_poison != HID_CONSOLE_ST_OK
			? ctx.rx_poison : HID_CONSOLE_ST_EINVAL;
		if (is_eom) {
			ctx.rx_len = 0U;
			ctx.rx_poison = HID_CONSOLE_ST_OK;
			send_ack = true;
			ack_status = err;
			ack_len = 0U;
		} else if (ctx.rx_poison == HID_CONSOLE_ST_OK) {
			ctx.rx_poison = HID_CONSOLE_ST_EINVAL;
			send_ack = true;
			ack_status = HID_CONSOLE_ST_EINVAL;
			ack_len = ctx.rx_len;
		}
	} else {
		if (is_reset) {
			ctx.rx_len = 0U;
			ctx.rx_poison = HID_CONSOLE_ST_OK;
		}

		if (ctx.rx_poison != HID_CONSOLE_ST_OK) {
			if (is_eom) {
				ack_status = ctx.rx_poison;
				ctx.rx_len = 0U;
				ctx.rx_poison = HID_CONSOLE_ST_OK;
				send_ack = true;
				ack_len = 0U;
			}
		} else {
			uint8_t err = HID_CONSOLE_ST_OK;
			if (!hid_console_validate_cmd_payload(payload, len)) {
				err = HID_CONSOLE_ST_EINVAL;
			} else if ((size_t)ctx.rx_len + len > sizeof(ctx.rx_buf)) {
				err = HID_CONSOLE_ST_ENOSPC;
			}

			if (err != HID_CONSOLE_ST_OK) {
				if (is_eom) {
					ctx.rx_len = 0U;
					ctx.rx_poison = HID_CONSOLE_ST_OK;
					send_ack = true;
					ack_status = err;
					ack_len = 0U;
				} else {
					ctx.rx_poison = err;
					send_ack = true;
					ack_status = err;
					ack_len = ctx.rx_len;
				}
			} else {
				if (len > 0U) {
					memcpy(&ctx.rx_buf[ctx.rx_len], payload, len);
					ctx.rx_len = (uint16_t)(ctx.rx_len + len);
				}

				if (is_eom) {
					if (ctx.rx_len == 0U) {
						send_ack = true;
						ack_status = HID_CONSOLE_ST_OK;
						ack_len = 0U;
					} else {
						line_len = ctx.rx_len;
						memcpy(line_copy, ctx.rx_buf, line_len);
						line_copy[line_len] = '\0';
						ctx.rx_len = 0U;
						submit_line = true;
					}
				}
			}
		}
	}

	if (send_ack) {
		uint8_t ack[HID_CONSOLE_REPORT_SIZE];
		hid_console_encode_ack_cmd(ack, seq, ack_status, ack_len);
		hid_console_enqueue_ack_locked(ack);
		kick_tx = !ctx.tx_busy;
	}
	k_spin_unlock(&ctx.lock, key);

	if (submit_line) {
		int rc = console_submit_line(line_copy, line_len);
		uint8_t status;
		uint16_t accepted = 0U;
		if (rc == 0) {
			status = HID_CONSOLE_ST_OK;
			accepted = line_len;
		} else if (rc == -EBUSY) {
			status = HID_CONSOLE_ST_EBUSY;
		} else {
			status = HID_CONSOLE_ST_EINVAL;
		}

		key = k_spin_lock(&ctx.lock);
		if (ctx.iface_ready && ctx.state != HID_CONSOLE_DETACHED &&
		    ctx.iface_epoch == frame_epoch) {
			uint8_t ack[HID_CONSOLE_REPORT_SIZE];
			hid_console_encode_ack_cmd(ack, seq, status, accepted);
			hid_console_enqueue_ack_locked(ack);
			kick_tx = !ctx.tx_busy;
		}
		k_spin_unlock(&ctx.lock, key);
	}

	if (kick_tx) {
		k_work_schedule(&ctx.tx_work, K_NO_WAIT);
	}
}

static void hid_console_process_rx_frame(const struct hid_console_rx_frame *frame)
{
	uint8_t hdr_st = hid_console_validate_out_header(frame->data, frame->raw_len);
	uint8_t vtype = frame->data[0];
	uint8_t seq = frame->data[1];
	uint8_t flags = frame->data[2];
	uint8_t len = frame->data[3];

	if (hdr_st != HID_CONSOLE_ST_OK ||
	    (size_t)HID_CONSOLE_HEADER_SIZE + len > frame->raw_len) {
		uint8_t err = hdr_st != HID_CONSOLE_ST_OK ? hdr_st : HID_CONSOLE_ST_EINVAL;
		bool kick_tx = false;

		k_spinlock_key_t key = k_spin_lock(&ctx.lock);
		if (ctx.iface_ready && ctx.state != HID_CONSOLE_DETACHED &&
		    ctx.iface_epoch == frame->iface_epoch) {
			if (vtype == HID_CONSOLE_VTYPE_CMD) {
				if (frame->raw_len >= 3U &&
				    (flags & ~HID_CONSOLE_CMD_FLAGS_VALID) == 0U &&
				    (flags & HID_CONSOLE_CMD_FLAG_RESET) != 0U) {
					ctx.rx_len = 0U;
					ctx.rx_poison = HID_CONSOLE_ST_OK;
				}
				if (frame->raw_len >= 3U &&
				    (flags & HID_CONSOLE_CMD_FLAG_EOM) != 0U) {
					ctx.rx_len = 0U;
					ctx.rx_poison = HID_CONSOLE_ST_OK;
				} else if (ctx.rx_poison == HID_CONSOLE_ST_OK) {
					ctx.rx_poison = err;
				}
			}
			uint8_t ack[HID_CONSOLE_REPORT_SIZE];
			hid_console_encode_ack_err(ack, seq, err, vtype, 0U);
			hid_console_enqueue_ack_locked(ack);
			kick_tx = !ctx.tx_busy;
		}
		k_spin_unlock(&ctx.lock, key);

		if (kick_tx) {
			k_work_schedule(&ctx.tx_work, K_NO_WAIT);
		}
		return;
	}

	const uint8_t *payload = &frame->data[HID_CONSOLE_HEADER_SIZE];
	if (vtype == HID_CONSOLE_VTYPE_CTRL) {
		hid_console_handle_ctrl_req(seq, flags, payload, len, frame->iface_epoch);
	} else {
		hid_console_handle_cmd_data(seq, flags, payload, len, frame->iface_epoch);
	}
}

static void hid_console_rx_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	while (true) {
		struct hid_console_rx_frame frame;
		bool have_frame = false;
		bool kick_tx = false;

		k_spinlock_key_t key = k_spin_lock(&ctx.lock);
		if (ctx.rx_count > 0U) {
			frame = ctx.rx_ring[ctx.rx_head];
			ctx.rx_head = (uint8_t)((ctx.rx_head + 1U) % HID_CONSOLE_RX_MSGQ_DEPTH);
			ctx.rx_count--;
			have_frame = true;

			if (frame.gap_kind != RX_GAP_NONE && ctx.iface_ready &&
			    ctx.state != HID_CONSOLE_DETACHED &&
			    ctx.iface_epoch == frame.iface_epoch) {
				kick_tx = hid_console_apply_rx_gap_locked(
					frame.gap_kind == RX_GAP_COMMAND, frame.gap_vtype, frame.gap_seq);
			}
		} else if (ctx.rx_overflow_pending) {
			bool gap_cmd = ctx.rx_overflow_cmd;
			uint8_t gap_vtype = ctx.rx_overflow_vtype;
			uint8_t gap_seq = ctx.rx_overflow_seq;

			ctx.rx_overflow_pending = false;
			ctx.rx_overflow_cmd = false;
			ctx.rx_overflow_vtype = 0U;
			ctx.rx_overflow_seq = 0U;

			if (ctx.iface_ready && ctx.state != HID_CONSOLE_DETACHED) {
				kick_tx = hid_console_apply_rx_gap_locked(gap_cmd, gap_vtype,
									  gap_seq);
			}
		}
		k_spin_unlock(&ctx.lock, key);

		if (kick_tx) {
			k_work_schedule(&ctx.tx_work, K_NO_WAIT);
		}
		if (!have_frame) {
			break;
		}
		hid_console_process_rx_frame(&frame);
	}
}

static void hid_console_enqueue_rx(const uint8_t *buf, uint16_t len)
{
	if (buf == NULL || len == 0U || len > HID_CONSOLE_REPORT_SIZE) {
		return;
	}

	bool submit_rx = false;
	k_spinlock_key_t key = k_spin_lock(&ctx.lock);
	if (ctx.iface_ready) {
		if (ctx.rx_count < HID_CONSOLE_RX_MSGQ_DEPTH) {
			uint8_t tail = (uint8_t)((ctx.rx_head + ctx.rx_count) %
						 HID_CONSOLE_RX_MSGQ_DEPTH);
			struct hid_console_rx_frame *slot = &ctx.rx_ring[tail];

			slot->iface_epoch = ctx.iface_epoch;
			slot->raw_len = (uint8_t)len;
			slot->gap_kind = RX_GAP_NONE;
			if (ctx.rx_overflow_pending) {
				slot->gap_kind = ctx.rx_overflow_cmd ? RX_GAP_COMMAND : RX_GAP_CONTROL_ONLY;
			}
			slot->gap_vtype = ctx.rx_overflow_vtype;
			slot->gap_seq = ctx.rx_overflow_seq;
			memcpy(slot->data, buf, len);
			if (len < HID_CONSOLE_REPORT_SIZE) {
				memset(&slot->data[len], 0, HID_CONSOLE_REPORT_SIZE - len);
			}
			ctx.rx_count++;

			ctx.rx_overflow_pending = false;
			ctx.rx_overflow_cmd = false;
			ctx.rx_overflow_vtype = 0U;
			ctx.rx_overflow_seq = 0U;
		} else {
			if (!ctx.rx_overflow_pending) {
				ctx.rx_overflow_pending = true;
				ctx.rx_overflow_vtype = buf[0];
				ctx.rx_overflow_seq = len >= 2U ? buf[1] : 0U;
			}
			if (buf[0] != HID_CONSOLE_VTYPE_CTRL) {
				ctx.rx_overflow_cmd = true;
			}
		}
		submit_rx = true;
	}
	k_spin_unlock(&ctx.lock, key);

	if (submit_rx) {
		k_work_submit(&ctx.rx_work);
	}
}

static void hid_console_iface_ready_cb(const struct device *dev, const bool ready)
{
	if (dev != ctx.dev) {
		return;
	}

	bool cancel_lease = false;
	bool kick_tx = false;

	k_spinlock_key_t key = k_spin_lock(&ctx.lock);
	ctx.iface_ready = ready;
	ctx.iface_epoch++;

	if (!ready) {
		ctx.state = HID_CONSOLE_DETACHED;
		hid_console_clear_session_locked();
		ctx.ack_head = 0U;
		ctx.ack_count = 0U;
		ctx.ack_head_id++;
		ctx.rx_head = 0U;
		ctx.rx_count = 0U;
		ctx.rx_overflow_pending = false;
		ctx.rx_overflow_cmd = false;
		ctx.rx_overflow_vtype = 0U;
		ctx.rx_overflow_seq = 0U;
		/* Do not clear tx_busy here; USB EasyDMA completion owns it. */
		cancel_lease = true;
	} else {
		if (ctx.state == HID_CONSOLE_DETACHED) {
			ctx.state = HID_CONSOLE_IDLE;
		}
		kick_tx = !ctx.tx_busy && hid_console_has_tx_locked();
	}
	k_spin_unlock(&ctx.lock, key);

	if (cancel_lease) {
		(void)k_work_cancel_delayable(&ctx.lease_work);
	}
	if (kick_tx) {
		k_work_schedule(&ctx.tx_work, K_NO_WAIT);
	}
}

static int hid_console_get_report_cb(const struct device *dev, const uint8_t type,
				     const uint8_t id, const uint16_t len, uint8_t *const buf)
{
	if (dev != ctx.dev) {
		return -ENODEV;
	}
	if (type != HID_REPORT_TYPE_INPUT || id != 0U) {
		return -ENOTSUP;
	}
	if (len < HID_CONSOLE_REPORT_SIZE || buf == NULL) {
		return -EINVAL;
	}

	memset(buf, 0, HID_CONSOLE_REPORT_SIZE);
	return HID_CONSOLE_REPORT_SIZE;
}

static int hid_console_set_report_cb(const struct device *dev, const uint8_t type,
				     const uint8_t id, const uint16_t len,
				     const uint8_t *const buf)
{
	if (dev != ctx.dev) {
		return -ENODEV;
	}
	if (type != HID_REPORT_TYPE_OUTPUT || id != 0U) {
		return -ENOTSUP;
	}
	if (len == 0U || len > HID_CONSOLE_REPORT_SIZE || buf == NULL) {
		return -EINVAL;
	}

	hid_console_enqueue_rx(buf, len);
	return 0;
}

static void hid_console_set_idle_cb(const struct device *dev, const uint8_t report_id,
				    const uint32_t duration)
{
	if (dev != ctx.dev || report_id != 0U) {
		return;
	}

	k_spinlock_key_t key = k_spin_lock(&ctx.lock);
	ctx.idle_duration_ms = duration;
	k_spin_unlock(&ctx.lock, key);
}

static uint32_t hid_console_get_idle_cb(const struct device *dev, const uint8_t report_id)
{
	if (dev != ctx.dev || report_id != 0U) {
		return 0U;
	}

	k_spinlock_key_t key = k_spin_lock(&ctx.lock);
	uint32_t duration = ctx.idle_duration_ms;
	k_spin_unlock(&ctx.lock, key);
	return duration;
}

static void hid_console_input_report_done_cb(const struct device *dev,
					     const uint8_t *const submitted_report)
{
	if (dev != ctx.dev) {
		return;
	}

	bool kick_tx = false;
	k_spinlock_key_t key = k_spin_lock(&ctx.lock);
	if (submitted_report == tx_report_buf) {
		ctx.tx_busy = false;
		kick_tx = ctx.iface_ready && hid_console_has_tx_locked();
	}
	k_spin_unlock(&ctx.lock, key);

	if (kick_tx) {
		k_work_schedule(&ctx.tx_work, K_NO_WAIT);
	}
}

static void hid_console_output_report_cb(const struct device *dev, const uint16_t len,
					 const uint8_t *const buf)
{
	if (dev != ctx.dev || len == 0U || len > HID_CONSOLE_REPORT_SIZE || buf == NULL) {
		return;
	}

	hid_console_enqueue_rx(buf, len);
}

static const struct hid_device_ops hid_console_ops = {
	.iface_ready = hid_console_iface_ready_cb,
	.get_report = hid_console_get_report_cb,
	.set_report = hid_console_set_report_cb,
	.set_idle = hid_console_set_idle_cb,
	.get_idle = hid_console_get_idle_cb,
	.input_report_done = hid_console_input_report_done_cb,
	.output_report = hid_console_output_report_cb,
};

#if defined(CONFIG_LOG)
enum hid_console_log_route {
	HID_CONSOLE_ROUTE_DROP = 0,
	HID_CONSOLE_ROUTE_BOOT,
	HID_CONSOLE_ROUTE_LIVE,
};

static uint8_t log_output_hid_buf[64];
static enum hid_console_log_route log_msg_route;
static uint32_t log_msg_session_gen;

static int log_backend_hid_char_out(uint8_t *data, size_t length, void *out_ctx)
{
	ARG_UNUSED(out_ctx);

	if (length == 0U || atomic_get(&ctx.in_panic) != 0) {
		return (int)length;
	}

	enum hid_console_log_route route = log_msg_route;
	uint32_t msg_gen = log_msg_session_gen;
	if (route == HID_CONSOLE_ROUTE_DROP) {
		return (int)length;
	}

	bool kick_tx = false;
	k_spinlock_key_t key = k_spin_lock(&ctx.lock);
	if (route == HID_CONSOLE_ROUTE_BOOT) {
		if (!ctx.boot_frozen && ctx.state != HID_CONSOLE_SUBSCRIBED) {
			boot_ring_write_locked(data, length);
		}
	} else if (route == HID_CONSOLE_ROUTE_LIVE) {
		if (ctx.state == HID_CONSOLE_SUBSCRIBED && ctx.session_gen == msg_gen) {
			tx_ring_write_locked(data, length);
			kick_tx = ctx.iface_ready && !ctx.tx_busy && ctx.tx_len > 0U;
		}
	}
	k_spin_unlock(&ctx.lock, key);

	if (kick_tx) {
		k_work_schedule(&ctx.tx_work, K_NO_WAIT);
	}
	return (int)length;
}

LOG_OUTPUT_DEFINE(log_output_hid, log_backend_hid_char_out,
		  log_output_hid_buf, sizeof(log_output_hid_buf));

static void log_backend_hid_init(const struct log_backend *const backend)
{
	ARG_UNUSED(backend);
	log_output_ctx_set(&log_output_hid, &ctx);
}

static void log_backend_hid_process(const struct log_backend *const backend,
				    union log_msg_generic *msg)
{
	ARG_UNUSED(backend);

	if (atomic_get(&ctx.in_panic) != 0) {
		return;
	}

	uint8_t msg_level = log_msg_get_level(&msg->log);
	enum hid_console_log_route route = HID_CONSOLE_ROUTE_DROP;
	uint32_t session_gen = 0U;

	k_spinlock_key_t key = k_spin_lock(&ctx.lock);
	if (!ctx.boot_frozen && ctx.state != HID_CONSOLE_SUBSCRIBED) {
		route = HID_CONSOLE_ROUTE_BOOT;
	} else if (ctx.state == HID_CONSOLE_SUBSCRIBED &&
		   hid_console_log_level_allows(ctx.log_level, msg_level)) {
		route = HID_CONSOLE_ROUTE_LIVE;
		session_gen = ctx.session_gen;
	}
	k_spin_unlock(&ctx.lock, key);

	if (route == HID_CONSOLE_ROUTE_DROP) {
		return;
	}

	log_msg_route = route;
	log_msg_session_gen = session_gen;
	log_output_msg_process(&log_output_hid, &msg->log, log_backend_std_get_flags());
	log_msg_route = HID_CONSOLE_ROUTE_DROP;
	log_msg_session_gen = 0U;
}

static void log_backend_hid_dropped(const struct log_backend *const backend, uint32_t cnt)
{
	ARG_UNUSED(backend);

	if (atomic_get(&ctx.in_panic) != 0) {
		return;
	}

	enum hid_console_log_route route = HID_CONSOLE_ROUTE_DROP;
	uint32_t session_gen = 0U;

	k_spinlock_key_t key = k_spin_lock(&ctx.lock);
	if (!ctx.boot_frozen && ctx.state != HID_CONSOLE_SUBSCRIBED) {
		route = HID_CONSOLE_ROUTE_BOOT;
	} else if (ctx.state == HID_CONSOLE_SUBSCRIBED &&
		   hid_console_log_level_allows(ctx.log_level, HID_CONSOLE_LOG_LEVEL_ERR)) {
		route = HID_CONSOLE_ROUTE_LIVE;
		session_gen = ctx.session_gen;
	}
	k_spin_unlock(&ctx.lock, key);

	if (route == HID_CONSOLE_ROUTE_DROP) {
		return;
	}

	log_msg_route = route;
	log_msg_session_gen = session_gen;
	log_output_dropped_process(&log_output_hid, cnt);
	log_msg_route = HID_CONSOLE_ROUTE_DROP;
	log_msg_session_gen = 0U;
}

static void log_backend_hid_panic(const struct log_backend *const backend)
{
	ARG_UNUSED(backend);
	atomic_set(&ctx.in_panic, 1);
}

static const struct log_backend_api log_backend_hid_api = {
	.process = log_backend_hid_process,
	.panic = log_backend_hid_panic,
	.init = log_backend_hid_init,
	.dropped = IS_ENABLED(CONFIG_LOG_MODE_IMMEDIATE) ? NULL : log_backend_hid_dropped,
};

LOG_BACKEND_DEFINE(log_backend_hid, log_backend_hid_api, true);
#endif

static int hid_console_init(void)
{
	const struct device *dev = DEVICE_DT_GET(DT_NODELABEL(hid_dev_console));
	if (!device_is_ready(dev)) {
		return -ENODEV;
	}

	k_work_init(&ctx.rx_work, hid_console_rx_work_handler);
	k_work_init_delayable(&ctx.tx_work, hid_console_tx_work_handler);
	k_work_init_delayable(&ctx.lease_work, hid_console_lease_work_handler);

	k_spinlock_key_t key = k_spin_lock(&ctx.lock);
	ctx.dev = dev;
	k_spin_unlock(&ctx.lock, key);

	int ret = hid_device_register(dev, hid_console_report_desc,
				      sizeof(hid_console_report_desc), &hid_console_ops);
	if (ret != 0) {
		key = k_spin_lock(&ctx.lock);
		ctx.dev = NULL;
		k_spin_unlock(&ctx.lock, key);
		return ret;
	}

	return 0;
}

SYS_INIT(hid_console_init, APPLICATION, CONFIG_KERNEL_INIT_PRIORITY_DEVICE);
