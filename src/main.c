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
#include "globals.h"
#include "data_collect.h"
#include "system/system.h"
#include "usb.h"

#include <zephyr/kernel.h>
#if defined(CONFIG_BOOTLOADER_MCUBOOT)
#include <zephyr/dfu/mcuboot.h>
#endif

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

K_EVENT_DEFINE(receiver_events);

static int start_usb(void)
{
#if defined(CONFIG_DATA_COLLECT) && !defined(CONFIG_DATA_COLLECT_HID)
	/* VBUS and class callbacks can run inside USB setup. */
	int err = data_collect_init();
	if (err) {
		return err;
	}
#endif
	return usb_init();
}

static void boot_confirm_after_healthy_uptime(void)
{
	sys_mark_boot_success();
#if defined(CONFIG_BOOTLOADER_MCUBOOT)
	if (!boot_is_img_confirmed()) {
		int err = boot_write_img_confirmed();
		if (err) {
			LOG_ERR("Failed to confirm MCUboot image: %d", err);
		} else {
			LOG_INF("MCUboot test image confirmed");
		}
	}
#endif
}

int main(void)
{
	set_led(SYS_LED_PATTERN_ACTIVE_PERSIST, SYS_LED_PRIORITY_SYSTEM);
	set_led(SYS_LED_PATTERN_ON, SYS_LED_PRIORITY_BOOT);
	button_boot_init();
	k_thread_priority_set(k_current_get(), BUTTON_THREAD_PRIORITY);

	uint32_t events = 0;
	bool usb_init_pending = true;
	int64_t usb_deadline = 500;
	int64_t button_deadline = 0;
#if defined(CONFIG_BOOTLOADER_MCUBOOT) || (CONFIG_SOC_SERIES_NRF52 && ADAFRUIT_BOOTLOADER)
	int64_t confirm_deadline = 60000;
#else
	int64_t confirm_deadline = INT64_MAX;
#endif

	while (true) {
		int64_t now_ms = k_uptime_get();
		if (usb_init_pending && now_ms >= usb_deadline) {
			usb_init_pending = false;
			usb_deadline = start_usb() == 0 ? usb_service() : INT64_MAX;
		} else if ((events & RECEIVER_EVENT_USB) || now_ms >= usb_deadline) {
			usb_deadline = usb_service();
		}
		if ((events & RECEIVER_EVENT_BUTTON) || now_ms >= button_deadline) {
			button_deadline = button_service();
		}
		if (now_ms >= confirm_deadline) {
			boot_confirm_after_healthy_uptime();
			confirm_deadline = INT64_MAX;
		}

		int64_t deadline = MIN(MIN(usb_deadline, button_deadline), confirm_deadline);
		events = k_event_wait_safe(&receiver_events, RECEIVER_EVENT_BUTTON | RECEIVER_EVENT_USB,
					   false, deadline == INT64_MAX ? K_FOREVER : K_TIMEOUT_ABS_MS(deadline));
	}
}
