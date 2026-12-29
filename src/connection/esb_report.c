/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors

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
#include "esb.h"
#include "esb_internal.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(esb_event, LOG_LEVEL_INF);

// Statistics display control
static struct k_spinlock stats_display_lock;
static bool stats_detailed_enabled;
static int64_t stats_detailed_end_time; // 0 = no auto-disable

bool esb_toggle_stats_detailed(void)
{
	k_spinlock_key_t key = k_spin_lock(&stats_display_lock);
	stats_detailed_enabled = !stats_detailed_enabled;
	stats_detailed_end_time = 0;
	bool enabled = stats_detailed_enabled;
	k_spin_unlock(&stats_display_lock, key);
	return enabled;
}

// Enable detailed statistics display for a specified duration (0 = toggle on/off permanently)
void esb_set_stats_detailed(uint32_t duration_seconds)
{
	int64_t end_time = duration_seconds
		? k_uptime_get() + (int64_t)duration_seconds * 1000 : 0;
	k_spinlock_key_t key = k_spin_lock(&stats_display_lock);
	if (duration_seconds == 0) {
		// Toggle mode
		stats_detailed_enabled = !stats_detailed_enabled;
		stats_detailed_end_time = 0;
	} else {
		// Timed mode
		stats_detailed_enabled = true;
		stats_detailed_end_time = end_time;
	}
	k_spin_unlock(&stats_display_lock, key);
}

// Get current detailed stats status
bool esb_get_stats_detailed_enabled(void)
{
	k_spinlock_key_t key = k_spin_lock(&stats_display_lock);
	bool enabled = stats_detailed_enabled;
	k_spin_unlock(&stats_display_lock, key);
	return enabled;
}

void esb_stats_expire(int64_t now)
{
	bool display_expired = false;
	k_spinlock_key_t display_key = k_spin_lock(&stats_display_lock);
	if (stats_detailed_enabled && stats_detailed_end_time > 0 && now >= stats_detailed_end_time) {
		stats_detailed_enabled = false;
		stats_detailed_end_time = 0;
		display_expired = true;
	}
	k_spin_unlock(&stats_display_lock, display_key);
	if (display_expired) {
		LOG_INF("Detailed stats auto-disabled");
	}
}

void esb_print_tracker_stats(uint8_t tracker_id, const struct packet_stats *stats)
{
	if (stats->total_received == 0 && stats->duplicate_packets == 0) {
		return;
	}

	uint64_t total_receives = (uint64_t)stats->total_received + stats->duplicate_packets + stats->out_of_order;
	uint64_t estimated_sent = (uint64_t)stats->total_received + stats->total_gaps;
	uint32_t duplicate_rate = total_receives ? stats->duplicate_packets * 1000ULL / total_receives : 0;
	uint32_t out_of_order_rate = total_receives ? stats->out_of_order * 1000ULL / total_receives : 0;
	uint32_t estimated_loss_rate = estimated_sent ? stats->total_gaps * 1000ULL / estimated_sent : 0;

	LOG_INF(
		"Tracker %d: Recv=%u(+%u dup +%u ooo), Normal=%u, EstLoss=%u.%u%% (%u gaps), "
		"Dup=%u.%u%%, OOO=%u.%u%%, Restart=%u, TPS=%u",
		tracker_id,
		stats->total_received,
		stats->duplicate_packets,
		stats->out_of_order,
		stats->normal_packets,
		estimated_loss_rate / 10,
		estimated_loss_rate % 10,
		stats->total_gaps,
		duplicate_rate / 10,
		duplicate_rate % 10,
		out_of_order_rate / 10,
		out_of_order_rate % 10,
		stats->restart_events,
		stats->current_tps
	);
}

const char *esb_pong_flag_name(uint8_t flag)
{
	switch (flag) {
	case ESB_PONG_FLAG_NORMAL:
		return "NORMAL";
	case ESB_PONG_FLAG_WOM_CONTROL:
		return "WOM_CONTROL";
	case ESB_PONG_FLAG_SHUTDOWN:
		return "SHUTDOWN";
	case ESB_PONG_FLAG_CALIBRATE:
		return "CALIBRATE";
	case ESB_PONG_FLAG_CALIBRATE_ACC:
		return "CALIBRATE_ACC";
	case ESB_PONG_FLAG_MEOW:
		return "MEOW";
	case ESB_PONG_FLAG_SCAN:
		return "SCAN";
	case ESB_PONG_FLAG_MAG_CLEAR:
		return "MAG_CLEAR";
	case ESB_PONG_FLAG_MAG_CAL:
		return "MAG_CAL";
	case ESB_PONG_FLAG_MAG_ON:
		return "MAG_ON";
	case ESB_PONG_FLAG_MAG_OFF:
		return "MAG_OFF";
	case ESB_PONG_FLAG_MAG_AUTO_ON:
		return "MAG_AUTO_ON";
	case ESB_PONG_FLAG_MAG_AUTO_OFF:
		return "MAG_AUTO_OFF";
	case ESB_PONG_FLAG_REBOOT:
		return "REBOOT";
	case ESB_PONG_FLAG_CLEAR:
		return "CLEAR";
	case ESB_PONG_FLAG_DFU:
		return "DFU";
	case ESB_PONG_FLAG_DFU_OTA:
		return "DFU_OTA";
	case ESB_PONG_FLAG_SET_CHANNEL:
		return "SET_CHANNEL";
	case ESB_PONG_FLAG_CLEAR_CHANNEL:
		return "CLEAR_CHANNEL";
	case ESB_PONG_FLAG_SENS_SET:
		return "SENS_SET";
	case ESB_PONG_FLAG_SENS_RESET:
		return "SENS_RESET";
	case ESB_PONG_FLAG_SENS_AUTO:
		return "SENS_AUTO";
	case ESB_PONG_FLAG_RESET_ZRO:
		return "RESET_ZRO";
	case ESB_PONG_FLAG_RESET_ACC:
		return "RESET_ACC";
	case ESB_PONG_FLAG_RESET_BAT:
		return "RESET_BAT";
	case ESB_PONG_FLAG_PING:
		return "PING";
	case ESB_PONG_FLAG_RESET_TCAL:
		return "RESET_TCAL";
	case ESB_PONG_FLAG_TCAL_AUTO_ON:
		return "TCAL_AUTO_ON";
	case ESB_PONG_FLAG_TCAL_AUTO_OFF:
		return "TCAL_AUTO_OFF";
	case ESB_PONG_FLAG_TCAL_HEATED_START:
		return "TCAL_HEATED_START";
	case ESB_PONG_FLAG_FUSION_RESET:
		return "FUSION_RESET";
	case ESB_PONG_FLAG_TCAL_BOOT_ON:
		return "TCAL_BOOT_ON";
	case ESB_PONG_FLAG_TCAL_BOOT_OFF:
		return "TCAL_BOOT_OFF";
	case ESB_PONG_FLAG_TCAL_ON:
		return "TCAL_ON";
	case ESB_PONG_FLAG_TCAL_OFF:
		return "TCAL_OFF";
	case ESB_PONG_FLAG_TDMA_ON:
		return "TDMA_ON";
	case ESB_PONG_FLAG_TDMA_OFF:
		return "TDMA_OFF";
	case ESB_PONG_FLAG_TEST_MODE_ON:
		return "TEST_MODE_ON";
	case ESB_PONG_FLAG_TEST_MODE_OFF:
		return "TEST_MODE_OFF";
	case ESB_PONG_FLAG_DATA_COLLECT_ON:
		return "DATA_COLLECT_ON";
	case ESB_PONG_FLAG_DATA_COLLECT_OFF:
		return "DATA_COLLECT_OFF";
	case ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON:
		return "DATA_COLLECT_BATCH_ON";
	case ESB_PONG_FLAG_DATA_COLLECT_BATCH_OFF:
		return "DATA_COLLECT_BATCH_OFF";
	case ESB_PONG_FLAG_METADATA_REQUEST:
		return "METADATA_REQUEST";
	case ESB_PONG_FLAG_OTA_QUERY_INFO:
		return "OTA_QUERY_INFO";
	case ESB_PONG_FLAG_OTA_ABORT:
		return "OTA_ABORT";
	case ESB_PONG_FLAG_OTA_SUPPRESS:
		return "OTA_SUPPRESS";
	case ESB_PONG_FLAG_OTA_UNSUPPRESS:
		return "OTA_UNSUPPRESS";
	default:
		return "UNKNOWN";
	}
}
