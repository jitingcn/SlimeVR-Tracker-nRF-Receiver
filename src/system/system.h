#ifndef SLIMENRF_SYSTEM
#define SLIMENRF_SYSTEM

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "led.h"
#include "status.h"

#define ADAFRUIT_BOOTLOADER (CONFIG_BUILD_OUTPUT_UF2 && !CONFIG_BOOTLOADER_MCUBOOT)
#define DFU_EXISTS (CONFIG_BUILD_OUTPUT_UF2 || CONFIG_BOARD_HAS_NRF5_BOOTLOADER || CONFIG_BOOTLOADER_MCUBOOT)

#define STORED_TRACKERS 1
#define RBT_CNT_ID 2 // Reserved legacy NVS key; do not reuse.
#define STORED_ADDR_0 3
// 0-15 -> id 3-18
// 0-255 -> id 3-258

#define RF_CHANNEL 259  // NVS key for receiver RF channel
#define TRACKER_ROSTER 260 // Versioned, atomic tracker roster
#define RELAY_LAYOUT_SETTINGS 261 // Versioned runtime relay settings

int sys_write_checked(uint16_t id, const void *data, size_t len);
void sys_read(uint16_t id, void* data, size_t len);
/* Raw NVS record length or negative errno; never clears the destination. */
int sys_read_checked(uint16_t id, void *data, size_t len);

extern struct k_event receiver_events;
#define RECEIVER_EVENT_USB BIT(0)
#define RECEIVER_EVENT_BUTTON BIT(1)

void button_boot_init(void);
/* Next absolute uptime deadline in ms, or INT64_MAX until a button event. */
int64_t button_service(void);
bool button_read(void);
bool button_read_filtered(void);
void sys_request_system_reboot(void);

/* Enter bootloader DFU (UF2 default, or OTA when ota=true on Adafruit BL). */
void sys_enter_dfu(bool ota);
/* Mark next reboot to skip DFU only when no bootloader request is pending. */
void sys_skip_dfu_marker(void);
/* Packed major.minor.patch (0xMMmmpp), or zero when unavailable. */
uint32_t sys_uf2_version(void);
void sys_print_bootloader(void);

struct sys_fatal_record {
	uint32_t magic, reason, pc, lr, thread, reset_reason, check;
};
/* Last fatal error before a reboot, or NULL. */
const struct sys_fatal_record *sys_last_fatal(void);
/* Acknowledge healthy uptime only for a capability-advertising bootloader,
 * without replacing pending DFU/fatal requests or legacy marker values. */
void sys_mark_boot_success(void);

#endif
