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
#ifndef SLIMENRF_RECEIVER_HID_CONSOLE_PROTOCOL_H
#define SLIMENRF_RECEIVER_HID_CONSOLE_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define HID_CONSOLE_REPORT_SIZE 64U
#define HID_CONSOLE_HEADER_SIZE 4U
#define HID_CONSOLE_MAX_PAYLOAD (HID_CONSOLE_REPORT_SIZE - HID_CONSOLE_HEADER_SIZE)

#define HID_CONSOLE_PROTO_VERSION 1U
#define HID_CONSOLE_USAGE_PAGE 0xFF01U
#define HID_CONSOLE_USAGE 0x01U

#define HID_CONSOLE_TYPE_CTRL 0x1U
#define HID_CONSOLE_TYPE_CMD 0x2U
#define HID_CONSOLE_TYPE_LOG 0x3U

#define HID_CONSOLE_VTYPE_CTRL ((uint8_t)((HID_CONSOLE_PROTO_VERSION << 4) | HID_CONSOLE_TYPE_CTRL))
#define HID_CONSOLE_VTYPE_CMD ((uint8_t)((HID_CONSOLE_PROTO_VERSION << 4) | HID_CONSOLE_TYPE_CMD))
#define HID_CONSOLE_VTYPE_LOG ((uint8_t)((HID_CONSOLE_PROTO_VERSION << 4) | HID_CONSOLE_TYPE_LOG))

#define HID_CONSOLE_OP_QUERY 0U
#define HID_CONSOLE_OP_SUBSCRIBE 1U
#define HID_CONSOLE_OP_RENEW 2U
#define HID_CONSOLE_OP_UNSUBSCRIBE 3U

#define HID_CONSOLE_ST_OK 0U
#define HID_CONSOLE_ST_EINVAL 1U
#define HID_CONSOLE_ST_ENOSPC 2U
#define HID_CONSOLE_ST_EBUSY 3U
#define HID_CONSOLE_ST_ENOENT 4U
#define HID_CONSOLE_ST_ENOTSUP 5U

#define HID_CONSOLE_STATE_DETACHED 0U
#define HID_CONSOLE_STATE_IDLE 1U
#define HID_CONSOLE_STATE_SUBSCRIBED 2U

#define HID_CONSOLE_CAP_LOG_STREAM (1U << 0)
#define HID_CONSOLE_CAP_BOOT_REPLAY (1U << 1)
#define HID_CONSOLE_CAP_CMD_INPUT (1U << 2)
#define HID_CONSOLE_CAP_LEVEL_FILTER (1U << 3)
#define HID_CONSOLE_CAPS_ALL \
	(HID_CONSOLE_CAP_LOG_STREAM | HID_CONSOLE_CAP_BOOT_REPLAY | \
	 HID_CONSOLE_CAP_CMD_INPUT | HID_CONSOLE_CAP_LEVEL_FILTER)

#define HID_CONSOLE_SUB_FLAG_REPLAY_BOOT (1U << 0)
#define HID_CONSOLE_SUB_FLAG_PRINT_BANNER (1U << 1)
#define HID_CONSOLE_SUB_FLAGS_VALID \
	(HID_CONSOLE_SUB_FLAG_REPLAY_BOOT | HID_CONSOLE_SUB_FLAG_PRINT_BANNER)

#define HID_CONSOLE_LOG_LEVEL_ALL 0U
#define HID_CONSOLE_LOG_LEVEL_ERR 1U
#define HID_CONSOLE_LOG_LEVEL_WRN 2U
#define HID_CONSOLE_LOG_LEVEL_INF 3U
#define HID_CONSOLE_LOG_LEVEL_DBG 4U
#define HID_CONSOLE_LOG_LEVEL_RAW_ONLY 0xFFU

#define HID_CONSOLE_CMD_FLAG_EOM (1U << 0)
#define HID_CONSOLE_CMD_FLAG_RESET (1U << 1)
#define HID_CONSOLE_CMD_FLAGS_VALID (HID_CONSOLE_CMD_FLAG_EOM | HID_CONSOLE_CMD_FLAG_RESET)

#define HID_CONSOLE_LOG_FLAG_BOOT_REPLAY (1U << 0)
#define HID_CONSOLE_LOG_FLAG_DROPPED_BEFORE (1U << 1)

#define HID_CONSOLE_ACK_ERR_LEN 2U
#define HID_CONSOLE_ACK_CMD_LEN 4U
#define HID_CONSOLE_ACK_CTRL_LEN 24U

struct hid_console_ctrl_req {
	uint8_t op;
	uint8_t sub_flags;
	uint8_t log_level;
	uint32_t session_gen;
	bool op_known;
};

struct hid_console_status_snapshot {
	uint8_t state;
	uint16_t caps;
	uint16_t max_line_len;
	uint16_t lease_ms;
	uint16_t boot_buffered_bytes;
	uint32_t session_gen;
	uint32_t tx_dropped_bytes;
	uint32_t uptime_ms;
};

static inline uint8_t hid_console_header_version(uint8_t b0)
{
	return (uint8_t)(b0 >> 4);
}

static inline uint8_t hid_console_header_type(uint8_t b0)
{
	return (uint8_t)(b0 & 0x0FU);
}

static inline void hid_console_put_le16(uint8_t *dst, uint16_t v)
{
	dst[0] = (uint8_t)(v & 0xFFU);
	dst[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static inline void hid_console_put_le32(uint8_t *dst, uint32_t v)
{
	dst[0] = (uint8_t)(v & 0xFFU);
	dst[1] = (uint8_t)((v >> 8) & 0xFFU);
	dst[2] = (uint8_t)((v >> 16) & 0xFFU);
	dst[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static inline uint16_t hid_console_get_le16(const uint8_t *src)
{
	return (uint16_t)((uint16_t)src[0] | ((uint16_t)src[1] << 8));
}

static inline uint32_t hid_console_get_le32(const uint8_t *src)
{
	return (uint32_t)src[0] | ((uint32_t)src[1] << 8) |
	       ((uint32_t)src[2] << 16) | ((uint32_t)src[3] << 24);
}

static inline bool hid_console_is_valid_cmd_byte(uint8_t b)
{
	return (b >= 0x20U && b <= 0x7EU) || b == '\t';
}

static inline bool hid_console_validate_cmd_payload(const uint8_t *data, size_t len)
{
	for (size_t i = 0; i < len; i++) {
		if (!hid_console_is_valid_cmd_byte(data[i])) {
			return false;
		}
	}
	return true;
}

static inline bool hid_console_is_valid_log_level(uint8_t level)
{
	return level <= HID_CONSOLE_LOG_LEVEL_DBG || level == HID_CONSOLE_LOG_LEVEL_RAW_ONLY;
}

static inline bool hid_console_log_level_allows(uint8_t filter_level, uint8_t msg_level)
{
	if (msg_level == 0U) {
		return true;
	}
	if (filter_level == HID_CONSOLE_LOG_LEVEL_ALL) {
		return true;
	}
	if (filter_level == HID_CONSOLE_LOG_LEVEL_RAW_ONLY) {
		return false;
	}
	return msg_level <= filter_level;
}

static inline uint8_t hid_console_validate_out_header(const uint8_t report[HID_CONSOLE_REPORT_SIZE],
						      uint16_t raw_len)
{
	if (raw_len < HID_CONSOLE_HEADER_SIZE || raw_len > HID_CONSOLE_REPORT_SIZE) {
		return HID_CONSOLE_ST_EINVAL;
	}
	if (hid_console_header_version(report[0]) != HID_CONSOLE_PROTO_VERSION) {
		return HID_CONSOLE_ST_ENOTSUP;
	}
	if (report[0] != HID_CONSOLE_VTYPE_CTRL && report[0] != HID_CONSOLE_VTYPE_CMD) {
		return HID_CONSOLE_ST_EINVAL;
	}
	if (report[3] > HID_CONSOLE_MAX_PAYLOAD) {
		return HID_CONSOLE_ST_EINVAL;
	}
	return HID_CONSOLE_ST_OK;
}

static inline uint8_t hid_console_parse_ctrl_req(uint8_t flags, const uint8_t *payload, uint8_t len,
						 struct hid_console_ctrl_req *out)
{
	memset(out, 0, sizeof(*out));
	if (flags != 0U || len < 1U) {
		return HID_CONSOLE_ST_EINVAL;
	}

	uint8_t op = payload[0];
	out->op = op;

	switch (op) {
	case HID_CONSOLE_OP_QUERY:
		out->op_known = true;
		return len == 1U ? HID_CONSOLE_ST_OK : HID_CONSOLE_ST_EINVAL;

	case HID_CONSOLE_OP_SUBSCRIBE:
		out->op_known = true;
		if (len > 4U) {
			return HID_CONSOLE_ST_EINVAL;
		}
		out->sub_flags = len >= 2U ? payload[1] : 0U;
		out->log_level = len >= 3U ? payload[2] : HID_CONSOLE_LOG_LEVEL_ALL;
		if ((out->sub_flags & ~HID_CONSOLE_SUB_FLAGS_VALID) != 0U) {
			return HID_CONSOLE_ST_EINVAL;
		}
		if (!hid_console_is_valid_log_level(out->log_level)) {
			return HID_CONSOLE_ST_EINVAL;
		}
		if (len >= 4U && payload[3] != 0U) {
			return HID_CONSOLE_ST_EINVAL;
		}
		return HID_CONSOLE_ST_OK;

	case HID_CONSOLE_OP_RENEW:
	case HID_CONSOLE_OP_UNSUBSCRIBE:
		out->op_known = true;
		if (len != 5U) {
			return HID_CONSOLE_ST_EINVAL;
		}
		out->session_gen = hid_console_get_le32(&payload[1]);
		return HID_CONSOLE_ST_OK;

	default:
		return HID_CONSOLE_ST_EINVAL;
	}
}

static inline void hid_console_encode_ack_err(uint8_t out[HID_CONSOLE_REPORT_SIZE], uint8_t seq,
					      uint8_t status, uint8_t orig_vtype, uint8_t orig_op)
{
	memset(out, 0, HID_CONSOLE_REPORT_SIZE);
	out[0] = HID_CONSOLE_VTYPE_CTRL;
	out[1] = seq;
	out[2] = status;
	out[3] = HID_CONSOLE_ACK_ERR_LEN;
	out[4] = orig_vtype;
	out[5] = orig_op;
}

static inline void hid_console_encode_ack_cmd(uint8_t out[HID_CONSOLE_REPORT_SIZE], uint8_t seq,
					      uint8_t status, uint16_t line_len)
{
	memset(out, 0, HID_CONSOLE_REPORT_SIZE);
	out[0] = HID_CONSOLE_VTYPE_CTRL;
	out[1] = seq;
	out[2] = status;
	out[3] = HID_CONSOLE_ACK_CMD_LEN;
	out[4] = HID_CONSOLE_VTYPE_CMD;
	out[5] = 0U;
	hid_console_put_le16(&out[6], line_len);
}

static inline void hid_console_encode_ack_ctrl(uint8_t out[HID_CONSOLE_REPORT_SIZE], uint8_t seq,
					       uint8_t status, uint8_t op,
					       const struct hid_console_status_snapshot *snap)
{
	memset(out, 0, HID_CONSOLE_REPORT_SIZE);
	out[0] = HID_CONSOLE_VTYPE_CTRL;
	out[1] = seq;
	out[2] = status;
	out[3] = HID_CONSOLE_ACK_CTRL_LEN;
	out[4] = HID_CONSOLE_VTYPE_CTRL;
	out[5] = op;
	out[6] = HID_CONSOLE_PROTO_VERSION;
	out[7] = snap->state;
	hid_console_put_le16(&out[8], snap->caps);
	hid_console_put_le16(&out[10], snap->max_line_len);
	hid_console_put_le16(&out[12], snap->lease_ms);
	hid_console_put_le16(&out[14], snap->boot_buffered_bytes);
	hid_console_put_le32(&out[16], snap->session_gen);
	hid_console_put_le32(&out[20], snap->tx_dropped_bytes);
	hid_console_put_le32(&out[24], snap->uptime_ms);
}

static inline void hid_console_encode_log_frame(uint8_t out[HID_CONSOLE_REPORT_SIZE], uint8_t seq,
						uint8_t flags, const uint8_t *data, uint8_t len)
{
	memset(out, 0, HID_CONSOLE_REPORT_SIZE);
	out[0] = HID_CONSOLE_VTYPE_LOG;
	out[1] = seq;
	out[2] = flags;
	out[3] = len;
	if (len > 0U) {
		memcpy(&out[HID_CONSOLE_HEADER_SIZE], data, len);
	}
}

#endif
