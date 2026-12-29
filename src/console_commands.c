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
#include "console_internal.h"

#if DT_NODE_HAS_STATUS(DT_NODELABEL(usbd), okay)

#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include "globals.h"
#include "system/system.h"
#include "parse_args.h"
#include "connection/esb.h"
#include "connection/auto_channel.h"
#include "console_send.h"
#ifdef CONFIG_DATA_COLLECT
#include "data_collect.h"
#endif
#include "esb_ota.h"
#include "rcv_cmd.h"
#include "rcv_hid_cmd.h"

static const char *meows[] = {
	"Mew", "Meww", "Meow", "Meow meow", "Mrrrp", "Mrrf", "Mreow", "Mrrrow", "Mrrr", "Purr",
	"mew", "meww", "meow", "meow meow", "mrrrp", "mrrf", "mreow", "mrrrow", "mrrr", "purr",
};

static const char *meow_punctuations[] = {".", "?", "!", "-", "~", ""};

static const char *meow_suffixes[]
	= {" :3", " :3c", " ;3", " ;3c", " x3", " x3c", " X3", " X3c", " >:3", " >:3c", " >;3", " >;3c", ""};

static void print_meow(void)
{
	int64_t ticks = k_uptime_ticks();

	ticks %= ARRAY_SIZE(meows) * ARRAY_SIZE(meow_punctuations) * ARRAY_SIZE(meow_suffixes); // silly number generator
	uint8_t meow = ticks / (ARRAY_SIZE(meow_punctuations) * ARRAY_SIZE(meow_suffixes));
	ticks %= (ARRAY_SIZE(meow_punctuations) * ARRAY_SIZE(meow_suffixes));
	uint8_t punctuation = ticks / ARRAY_SIZE(meow_suffixes);
	uint8_t suffix = ticks % ARRAY_SIZE(meow_suffixes);

	printk("%s%s%s\n", meows[meow], meow_punctuations[punctuation], meow_suffixes[suffix]);
}

static void print_channelauto_exclusions(uint64_t excluded)
{
	bool any = false;
	for (unsigned ch = 0; ch <= 88; ch += 2) {
		if ((excluded & (UINT64_C(1) << (ch / 2))) != 0) {
			printk(" %u", ch);
			any = true;
		}
	}
	if (!any) {
		printk(" none observed");
	}
	printk("\n");
}

static void print_channelauto_energy(const char *name,
				    const struct auto_channel_energy_status *energy)
{
	printk("  %s: ", name);
	if (energy->peak < 0 || energy->quiet_floor < 0) {
		printk("invalid");
	} else {
		printk("peak=-%d dBm quiet-floor=-%d dBm",
		       energy->peak, energy->quiet_floor);
	}
	printk(" dwell-lower-bound=%u us samples=%u clean-visits=%u attempts=%u\n",
	       (unsigned)energy->coverage_us, (unsigned)energy->samples,
	       (unsigned)energy->visits, (unsigned)energy->attempts);
}

static void print_channelauto_status(void)
{
	/* Only the console thread formats this bounded copy; keep it off its stack. */
	static struct auto_channel_snapshot snapshot;
	auto_channel_get_snapshot(&snapshot);
	const char *state = !snapshot.initialized ? "uninitialized/Kconfig-disabled" :
		snapshot.radio_fault ? "radio fault" :
		snapshot.entropy_fault ? "entropy fault" :
		snapshot.interference_latched ? "interference-stopped" :
		snapshot.enabled ? "active" : "off/pinned";
	printk("Automatic channel avoidance: %s (snapshot at %lld ms)\n",
	       state, (long long)snapshot.now_ms);
	printk("  Receiver %02X%02X%02X%02X%02X%02X HOME=%u generation=%u phase=%s\n",
	       snapshot.identity[5], snapshot.identity[4], snapshot.identity[3],
	       snapshot.identity[2], snapshot.identity[1], snapshot.identity[0],
	       snapshot.home, (unsigned)snapshot.generation,
	       snapshot.phase ? snapshot.phase : "unavailable");
	printk("  Recovery required=0x%08X ready=0x%08X recovered=0x%08X missing=0x%08X layout-epoch=%u cap-pending=%s\n",
	       (unsigned)snapshot.required_mask, (unsigned)snapshot.ready_mask,
	       (unsigned)snapshot.recovered_mask,
	       (unsigned)(snapshot.required_mask & ~snapshot.recovered_mask),
	       snapshot.layout_epoch, snapshot.cap_pending ? "yes" : "no");
	if (!snapshot.initialized || !snapshot.enabled || snapshot.interference_latched ||
	    snapshot.radio_fault || snapshot.entropy_fault || snapshot.pairing) {
		printk("  Broadcast blocked:%s%s%s%s%s%s\n",
		       !snapshot.initialized ? " uninitialized/Kconfig-disabled" : "",
		       !snapshot.enabled ? " auto-off/manual-pin" : "",
		       snapshot.interference_latched ? " interference-stop" : "",
		       snapshot.radio_fault ? " radio-fault" : "",
		       snapshot.entropy_fault ? " entropy-fault" : "",
		       snapshot.pairing ? " pairing" : "");
	} else {
		printk("  HOME-only broadcasts eligible; radio busy may defer them.\n");
	}
	printk("  Beacon TX attempts=%u local-completions=%u; delivery unknown (no ACK).\n",
	       (unsigned)snapshot.tx_attempts, (unsigned)snapshot.tx_completed);
	unsigned fresh = 0;
	for (unsigned i = 0; i < snapshot.peer_count; i++) {
		const struct auto_channel_peer_status *peer = &snapshot.peers[i];
		int64_t age = snapshot.now_ms - peer->last_seen_ms;
		fresh += peer->fresh;
		printk("  Peer %02X%02X%02X%02X%02X%02X HOME=%u age=%lld ms observations=%u seq=%u %s\n",
		       peer->identity[5], peer->identity[4], peer->identity[3],
		       peer->identity[2], peer->identity[1], peer->identity[0],
		       peer->home, (long long)age, peer->observations, peer->sequence,
		       peer->fresh ? "fresh" : "expired");
	}
	if (!fresh) {
		printk("  No fresh peers observed on this HOME; other channels unknown, not vacant.\n");
	} else {
		printk("  Other channels remain unknown; HOME beacons do not discover them.\n");
	}
	printk("  Current peer exclusions (even channels):");
	print_channelauto_exclusions(snapshot.excluded);
	if (snapshot.table_full) {
		printk("  Fresh peer table full: automatic destinations vetoed.\n");
	}
	if (snapshot.decision.valid) {
		const struct auto_channel_decision_status *decision = &snapshot.decision;
		printk("  Last decision: %s age=%lld ms HOME=%u target=%u generation=%u\n",
		       decision->reason ? decision->reason : "unavailable",
		       (long long)(snapshot.now_ms - decision->time_ms),
		       decision->home, decision->target, (unsigned)decision->generation);
		print_channelauto_energy("HOME evidence", &decision->reference);
		print_channelauto_energy("candidate evidence", &decision->candidate);
		printk("  Decision-time peer exclusions:");
		print_channelauto_exclusions(decision->excluded);
	} else {
		printk("  No completed energy decision in this HOME/generation.\n");
	}
	printk("  Moves use local loss and energy evidence, not identity-based turn-taking.\n");
}

static void print_help(void)
{
	printk(
		"\n=== Available Commands ===\n\n"
		"Device Information:\n"
		"  info                       Get device information\n"
		"  uptime                     Get device uptime\n"
		"  list                       Get paired devices\n"
		"\n"
	);

	printk(
		"Device Management:\n"
		"  reboot                     Soft reset the device\n"
		"  add <address>              Manually add a device\n"
		"  remove                     Remove last device\n"
		"  pair [count]               Enter pairing mode\n"
		"    pair                     Pair indefinitely (timeout after %d seconds)\n"
		"    pair 4                   Exit after pairing 4 new devices\n"
		"  exit                       Exit pairing mode\n"
		"  clear                      Clear stored devices\n"
		"\n",
		CONFIG_PAIRING_TIMEOUT
	);

	printk(
		"Statistics:\n"
		"  health                     Print one non-resetting receiver health snapshot\n"
		"  stats                      Toggle detailed packet statistics\n"
		"  stats <seconds>            Show detailed stats for N seconds\n"
		"  resetstats                 Reset packet statistics\n"
#if defined(CONFIG_RELAY)
		"\n"
		"Peer relay:\n"
		"  relay                      Relay coordinator status\n"
		"  relay diag                 Timing errors and live member leases\n"
		"  relay auto|on|force|off    Select relay mode; on = auto (boot default)\n"
		"  relay layout [field value]  Show or persist runtime limits\n"
		"  relay blockmask <mask> <s> Test: block up to 3 children for at most 60 s\n"
		"  relay block <id> <pct>     Test: drop pct%% of <id>'s direct uplink (0 = off)\n"
#endif
		"\n"
	);

	printk(
		"RF Channel (Local Receiver):\n"
		"  channel <0-100>            Set receiver RF channel only\n"
		"    Example: channel 25       Set receiver to channel 25\n"
		"  clearchannel               Clear receiver RF channel (use default)\n"
		"  channelauto <on|off|status> Runtime automatic channel avoidance (off after every reboot)\n"
		"    Manual channel changes disable avoidance; use channelauto on to enable explicitly\n"
		"\n"
	);

	printk(
		"RSSI / Channel Scan:\n"
		"  rssi_scan                  Scan RSSI across preferred channels and print a recommendation\n"
		"\n"
	);

	printk("Remote Commands:\n");
	console_print_send_help();
	printk(
		"    calibrate: zero-bias; calibrate acc: accelerometer (18 orientations)\n"
		"    6-side: historical alias for calibrate acc\n"
	);

	printk(
		"    Examples:\n"
		"      send 0 shutdown          Shutdown tracker 0\n"
		"      send all calibrate       Zero-bias calibration on all active trackers\n"
		"      send 0 calibrate acc     Accelerometer calibration (18 orientations)\n"
		"      send 1 meow              Make tracker 1 meow\n"
		"      send 2 reboot            Reboot tracker 2\n"
		"      send 0 sens 1.0,1.0,1.0  Set sensitivity for tracker 0\n"
		"      send 0 sens auto z       Auto-calibrate Z sensitivity on tracker 0\n"
		"      send all sens reset      Reset sensitivity for all\n"
		"      send 1 reset zro         Reset ZRO calibration on tracker 1\n"
		"      send all ping            Ping all active trackers\n"
		"      send all wom enter      Request WOM now (accepted does not mean asleep)\n"
		"      send 0 wom timeout      Query normal WOM timeout in minutes\n"
		"      send all wom timeout 10 Set normal timeout (1-35791 minutes)\n"
		"      send all wom timeout 0  Clear saved override; restore firmware default\n"
	);

	printk(
		"      send 3 clear             Clear pairing on tracker 3\n"
		"      send all dfu             Enter UF2 DFU mode on all active trackers\n"
		"      send all dfu ota         Enter OTA DFU mode on all active trackers\n"
		"      send all channel 25      Set all active trackers to channel 25\n"
		"      send all clearchannel    Clear channel for all active trackers\n"
		"\n"
	);

#if DFU_EXISTS
	printk(
		"Bootloader:\n"
		"  dfu [ota]                  Enter the configured DFU bootloader\n"
		"\n"
	);
#endif

	printk(
		"Other:\n"
#ifdef CONFIG_DATA_COLLECT
		"  collect <id>               Start raw sensor data collection from tracker\n"
		"  collectall <rate_hz>       Start batch raw data collection from all paired trackers\n"
		"  collect off                Stop data collection\n"
		"  collectstop                Stop batch data collection\n"
		"  collect                    Show data collection status\n"
#endif
		"  collectmeta <id> <mask> <chunk>  Request metadata sections (mask 0x01-0x3f, chunk 0-255)\n"
		"  ota                        Show OTA update status\n"
		"  ota info <id>              Query firmware info from tracker\n"
		"  ota abort                  Abort active OTA session\n"
		"  meow                       Meow!\n"
		"  help                       Show this help message\n"
		"\n"
	);

	printk(
		"Button Functions:\n"
		"  Short press (1x):          Request shutdown of all active trackers\n"
		"  Quick press (2x):          Exit pairing mode\n"
		"  Quick press (3x):          Enter pairing mode\n"
		"  Long press (5s):           Clear all pairings\n"
	);

#if DFU_EXISTS
	printk("  Long press (10s):          Enter DFU mode\n");
#endif
	printk("\n");
}

static inline void strtolower(char *str)
{
	for (int i = 0; str[i] != '\0'; i++) {
		str[i] = (char)tolower((unsigned char)str[i]);
	}
}

static bool parse_u8_arg(const char *str, uint8_t *value)
{
	char *endptr = NULL;
	unsigned long parsed = strtoul(str, &endptr, 10);

	if (endptr == str || *endptr != '\0' || parsed > UINT8_MAX) {
		return false;
	}

	*value = (uint8_t)parsed;
	return true;
}

static void cmd_help(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	print_help();
}

static void cmd_info(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	rcv_cmd_info();
}

static void cmd_uptime(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	rcv_cmd_uptime();
}

static void cmd_add(size_t argc, char *argv[])
{
	if (argc != 2) {
		printk("Invalid number of arguments\n");
	} else {
		uint64_t addr = parse_u64(argv[1], 16);
		char buf[13];
		snprintk(buf, sizeof(buf), "%012llx", (unsigned long long)addr);
		if (addr != 0 && strcmp(buf, argv[1]) == 0) {
			int8_t slot = -1;
			uint8_t st = rcv_cmd_add(addr, &slot);
			if (st == RCV_HID_ST_OK) {
				printk("Tracker stored in slot %d\n", slot);
			} else if (st == RCV_HID_ST_ENOSPC) {
				printk("Tracker list is full\n");
			} else {
				printk("Invalid tracker address\n");
			}
		} else {
			printk("Invalid address\n");
		}
	}
}

static void cmd_remove(size_t argc, char *argv[])
{
	ARG_UNUSED(argv);
	if (argc != 1) {
		printk("Usage: remove\n");
	} else {
		rcv_cmd_remove();
	}
}

static void cmd_list(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	rcv_cmd_list();
}

static void cmd_reboot(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	rcv_cmd_reboot();
}

static void cmd_pair(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
	long count = 0;
	if (argv[1] && !parse_long_bounded(argv[1], 0, 255, &count)) {
		printk("Invalid count. Usage: pair [count]\n");
		printk("  pair       - Pair indefinitely (timeout after %d seconds)\n", CONFIG_PAIRING_TIMEOUT);
		printk("  pair 4     - Exit after pairing 4 new devices\n");
	} else if (count == 0) {
		rcv_cmd_pair(0);
		printk("Pairing mode enabled (auto-exit after %d seconds)\n", CONFIG_PAIRING_TIMEOUT);
	} else {
		rcv_cmd_pair((uint8_t)count);
		printk(
			"Pairing mode enabled (auto-exit after %u new devices or %d seconds)\n",
			(uint8_t)count,
			CONFIG_PAIRING_TIMEOUT
		);
	}
}

static void cmd_exit(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	rcv_cmd_exit_pair();
}

static void cmd_clear(size_t argc, char *argv[])
{
	ARG_UNUSED(argv);
	if (argc != 1) {
		printk("Usage: clear\n");
	} else {
		rcv_cmd_clear();
	}
}

#if defined(CONFIG_RELAY)
static void cmd_relay(size_t argc, char *argv[])
{
	uint8_t id = 0, pct = 0;
	if (argc == 2 && strcmp(argv[1], "layout") == 0) {
		esb_relay_layout_print();
	} else if (argc == 2 && strcmp(argv[1], "diag") == 0) {
		esb_relay_print_diagnostics();
	} else if (argc == 4 && strcmp(argv[1], "layout") == 0) {
		long value;
		if (!parse_long_bounded(argv[3], 0, 32768, &value) || esb_relay_layout_set(argv[2], value)) {
			printk(
				"Relay layout rejected or persistence failed. Use relay layout "
				"<max_trackers|max_repairs|repair_floor|control_repeat_mode|slot_ticks|tps_min|tps_max> <value>\n"
			);
		}
	} else if (argc == 2 && strcmp(argv[1], "pool") == 0) {
		esb_relay_print_pool();
	} else if (argc == 1) {
		esb_relay_print_status();
	} else if (argc == 2 && (strcmp(argv[1], "auto") == 0 || strcmp(argv[1], "on") == 0)) {
		esb_relay_set_mode(RELAY_MODE_AUTO);
		printk("Relay auto\n");
	} else if (argc == 2 && strcmp(argv[1], "force") == 0) {
		esb_relay_set_mode(RELAY_MODE_FORCE);
		printk("Relay force\n");
	} else if (argc == 2 && strcmp(argv[1], "off") == 0) {
		esb_relay_set_mode(RELAY_MODE_OFF);
		printk("Relay disabled\n");
	} else if (argc == 4 && strcmp(argv[1], "blockmask") == 0) {
		char *end;
		unsigned long mask = strtoul(argv[2], &end, 0);
		if (*argv[2] && !*end && mask <= UINT16_MAX && parse_u8_arg(argv[3], &pct)
			&& esb_relay_block_mask((uint16_t)mask, pct)) {
			printk("Direct uplink block mask=0x%04x for %u seconds\n", (unsigned)mask, pct);
		} else {
			printk("Usage: relay blockmask <mask: at most 3 children> <seconds: 1..60>\n");
		}
	} else if (
		argc == 4 && strcmp(argv[1], "block") == 0 && parse_u8_arg(argv[2], &id) && id < MAX_TRACKERS
		&& parse_u8_arg(argv[3], &pct) && pct <= 100
	) {
		esb_relay_block(id, pct);
		printk("Direct uplink of tracker %u: %u%% dropped\n", id, pct);
	} else {
		printk("Usage: relay [auto|force|off|block <id> <pct>]\n");
	}
}
#endif

static void cmd_health(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
#if defined(CONFIG_TDMA_DIAGNOSTICS)
	esb_print_health_snapshot();
#else
	printk("health requires CONFIG_TDMA_DIAGNOSTICS=y\n");
#endif
}

static void cmd_stats(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
	long duration = 0;
	if (argv[1] && !parse_long_bounded(argv[1], 0, 86400, &duration)) {
		printk("Invalid duration. Usage: stats [seconds]\n");
		printk("  stats       - Toggle detailed stats on/off\n");
		printk("  stats 30    - Show detailed stats for 30 seconds\n");
	} else if (duration == 0) {
		rcv_cmd_stats(0);
		if (esb_get_stats_detailed_enabled()) {
			printk("Detailed stats enabled (toggle again to disable)\n");
		} else {
			printk("Detailed stats disabled\n");
		}
	} else {
		rcv_cmd_stats((uint32_t)duration);
		printk("Detailed stats enabled for %ld seconds\n", duration);
	}
}

static void cmd_resetstats(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	rcv_cmd_resetstats();
}

static void cmd_channelauto(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
	if (argv[2] || (argv[1] && strcmp(argv[1], "on") != 0 &&
		     strcmp(argv[1], "off") != 0 && strcmp(argv[1], "status") != 0)) {
		printk("Usage: channelauto <on|off|status>\n");
	} else {
		if (argv[1] && strcmp(argv[1], "status") != 0) {
			auto_channel_set_enabled(strcmp(argv[1], "on") == 0);
		}
		print_channelauto_status();
	}
}

static void cmd_rssi_scan(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	/* Use the same radio-operation busy gate as HID. */
	uint8_t st = rcv_cmd_rssi_scan();
	if (st == RCV_HID_ST_EBUSY) {
		printk("RSSI scan already in progress\n");
	} else if (st == RCV_HID_ST_STARTED) {
		printk("RSSI scan started\n");
	}
}

static void cmd_channel(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
	if (!argv[1]) {
		printk("Usage: channel <0-100>\n");
		printk("Example: channel 25 - Set receiver RF channel to 25 (local only)\n");
	} else {
		long channel;
		if (!parse_long_bounded(argv[1], 0, 100, &channel)) {
			printk("Invalid channel. Must be a number between 0 and 100.\n");
		} else if (rcv_cmd_channel_set((uint8_t)channel) == RCV_HID_ST_OK) {
			printk("Receiver RF channel set to %d (local only)\n", (int)channel);
		} else {
			printk("Receiver RF channel change failed or radio is busy\n");
		}
	}
}

static void cmd_clearchannel(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	uint8_t st = rcv_cmd_channel_clear();
	if (st == RCV_HID_ST_OK) {
		printk("Receiver RF channel cleared (local only)\n");
	} else {
		printk("Receiver RF channel clear failed (status %u)\n", st);
	}
}

static void cmd_send(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
	console_handle_send(argv[1], argv[2], argv[3], argv[4], argv[5]);
}

#if DFU_EXISTS
static void cmd_dfu(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
	if (argv[1] && strcmp(argv[1], "ota") != 0) {
		printk("Unknown dfu argument: %s (use 'ota' or omit it)\n", argv[1]);
		return;
	}
	if (rcv_cmd_dfu(argv[1] != NULL) == RCV_HID_ST_ENOTSUP) {
		printk("DFU not available on this build\n");
	}
}
#endif

static void cmd_collectmeta(size_t argc, char *argv[])
{
	uint8_t id, mask, chunk;
	if (argc != 4 || !parse_u8_arg(argv[1], &id) || !parse_u8_arg(argv[2], &mask) ||
	    !parse_u8_arg(argv[3], &chunk) || mask == 0 || (mask & ~ESB_METADATA_MASK_VALID) != 0) {
		printk("Usage: collectmeta <tracker_id> <mask 1-63> <chunk 0-255>\n");
	} else {
		uint8_t st = rcv_cmd_collect_meta(id, mask, chunk);
		printk("collectmeta tracker=%u mask=0x%02x chunk=%u status=%u\n", id, mask, chunk, st);
	}
}

static void cmd_collectall(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
#ifdef CONFIG_DATA_COLLECT
	uint8_t rate;
	if (!argv[1] || !parse_u8_arg(argv[1], &rate)) {
		printk("Invalid rate. Must be 0-255 Hz.\n");
	} else {
		uint8_t st = rcv_cmd_collect_batch_start(rate);
		if (st == RCV_HID_ST_OK) {
			printk("Batch data collection started at %u Hz\n", rate);
		} else if (st == RCV_HID_ST_ENOENT) {
			printk("No paired trackers for batch data collection\n");
		} else {
			printk("Batch data collection failed (status %u)\n", st);
		}
	}
#else
	ARG_UNUSED(argv);
	printk("Data collection not available (build with CONFIG_DATA_COLLECT=y)\n");
#endif
}

static void cmd_collectstop(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
#ifdef CONFIG_DATA_COLLECT
	rcv_cmd_collect_batch_stop();
	printk("Batch data collection stopped\n");
#else
	printk("Data collection not available (build with CONFIG_DATA_COLLECT=y)\n");
#endif
}

static void cmd_meow(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	print_meow();
}

static void cmd_collect(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
#ifdef CONFIG_DATA_COLLECT
	if (argv[1] && strcmp(argv[1], "off") == 0) {
		bool stopped_any = false;
		if (data_collect_batch_is_active()) {
			rcv_cmd_collect_batch_stop();
			printk("Batch data collection stopped\n");
			stopped_any = true;
		}
		if (data_collect_is_active()) {
			uint8_t tid = data_collect_get_target_id();
			rcv_cmd_collect_stop();
			printk("Data collection stopped, sent OFF to tracker %u\n", tid);
			stopped_any = true;
		}
		if (!stopped_any) {
			printk("Data collection is not active\n");
		}
	} else if (argv[1]) {
		uint8_t id;
		if (parse_u8_arg(argv[1], &id) && id < MAX_TRACKERS) {
			uint8_t st = rcv_cmd_collect_start(id);
			if (st == RCV_HID_ST_OK) {
				printk("Data collection started for tracker %u\n", (unsigned)id);
				printk("Test mode enabled on tracker (prevents sleep)\n");
				printk("Non-target trackers will receive SHUTDOWN\n");
				printk("Use 'collect off' to stop\n");
			} else if (st == RCV_HID_ST_ENOENT) {
				printk("Tracker %u is not paired\n", id);
			} else {
				printk("Data collection failed (status %u)\n", st);
			}
		} else {
			printk("Invalid tracker ID: %s\n", argv[1]);
		}
	} else {
		if (data_collect_is_active()) {
			printk("Data collection ACTIVE for tracker %u\n", data_collect_get_target_id());
		} else if (data_collect_batch_is_active()) {
			uint32_t mask = 0;
			for (uint8_t i = 0; i < MAX_TRACKERS; i++) {
				if (data_collect_batch_is_target(i)) {
					mask |= BIT(i);
				}
			}
			printk("Batch data collection ACTIVE, tracker mask 0x%08x (use 'collectstop')\n",
			       (unsigned int)mask);
		} else {
			printk("Data collection inactive\n");
			printk("Usage: collect <tracker_id> | collect off | collectall <rate_hz>\n");
		}
	}
#else
	ARG_UNUSED(argv);
	printk("Data collection not available (build with CONFIG_DATA_COLLECT=y)\n");
#endif
}

static void cmd_ota(size_t argc, char *argv[])
{
	ARG_UNUSED(argc);
	if (!argv[1] || strcmp(argv[1], "status") == 0) {
		esb_ota_relay_console_cmd(0, "status");
	} else if (strcmp(argv[1], "abort") == 0 || strcmp(argv[1], "cancel") == 0) {
		if (argv[2]) {
			uint8_t id;
			if (!parse_u8_arg(argv[2], &id)) {
				printk("Invalid tracker ID: %s\n", argv[2]);
			} else {
				esb_ota_relay_console_cmd(id, "abort");
			}
		} else {
			/* Abort all OTA targets */
			esb_ota_relay_console_cmd(0xFF, "abort");
		}
	} else if (strcmp(argv[1], "info") == 0) {
		if (argv[2]) {
			uint8_t id;
			if (!parse_u8_arg(argv[2], &id)) {
				printk("Invalid tracker ID: %s\n", argv[2]);
			} else {
				esb_ota_relay_console_cmd(id, "info");
			}
		} else {
			printk("Usage: ota info <tracker_id>\n");
		}
	} else {
		printk("OTA commands: ota, ota info <id>, ota abort, ota status\n");
	}
}

static const struct {
	const char *name;
	void (*handler)(size_t argc, char *argv[]);
} commands[] = {
	{"help", cmd_help},
	{"info", cmd_info},
	{"uptime", cmd_uptime},
	{"add", cmd_add},
	{"remove", cmd_remove},
	{"list", cmd_list},
	{"reboot", cmd_reboot},
	{"pair", cmd_pair},
	{"exit", cmd_exit},
	{"clear", cmd_clear},
#if defined(CONFIG_RELAY)
	{"relay", cmd_relay},
#endif
	{"health", cmd_health},
	{"stats", cmd_stats},
	{"resetstats", cmd_resetstats},
	{"channelauto", cmd_channelauto},
	{"rssi_scan", cmd_rssi_scan},
	{"channel", cmd_channel},
	{"clearchannel", cmd_clearchannel},
	{"send", cmd_send},
#if DFU_EXISTS
	{"dfu", cmd_dfu},
#endif
	{"collectmeta", cmd_collectmeta},
	{"collectall", cmd_collectall},
	{"collectstop", cmd_collectstop},
	{"meow", cmd_meow},
	{"collect", cmd_collect},
	{"ota", cmd_ota},
};

void console_dispatch_line(char *line)
{
	char *argv[8] = {NULL};
	size_t argc = parse_args(line, argv, ARRAY_SIZE(argv));
	if (argc == 0) {
		return;
	}
	for (size_t i = 0; i < argc; i++) {
		strtolower(argv[i]);
	}

	size_t i;
	for (i = 0; i < ARRAY_SIZE(commands); i++) {
		if (strcmp(argv[0], commands[i].name) == 0) {
			commands[i].handler(argc, argv);
			break;
		}
	}
	if (i == ARRAY_SIZE(commands)) {
		printk("Unknown command\n");
	}
#if defined(CONFIG_LOG_PROCESS_THREAD)
	log_thread_trigger();
#endif
}

#endif
