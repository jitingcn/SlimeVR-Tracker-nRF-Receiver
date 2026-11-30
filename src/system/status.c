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

#include <zephyr/sys/atomic.h>

#include "status.h"
#include "led.h"

static atomic_t status_state;

LOG_MODULE_REGISTER(status, LOG_LEVEL_INF);

void set_status(enum sys_status status, bool set)
{
	if (set) {
		atomic_or(&status_state, status);
		switch (status) {
		case SYS_STATUS_CONNECTION_ERROR:
			LOG_WRN("Connection error");
			break;
		case SYS_STATUS_BUTTON_PRESSED:
			LOG_INF("Button pressed");
			break;
		case SYS_STATUS_SERIAL_ACTIVE:
			LOG_INF("Serial connected");
			break;
		}
	} else {
		atomic_and(&status_state, ~status);
		LOG_INF("Cleared status: %d", status);
	}
	if (status == SYS_STATUS_CONNECTION_ERROR) {
		set_led(set ? SYS_LED_PATTERN_ERROR_B : SYS_LED_PATTERN_OFF, SYS_LED_PRIORITY_STATUS);
	}
	LOG_INF("Status: %d", (int)atomic_get(&status_state));
}

bool get_status(enum sys_status status)
{
	return (atomic_get(&status_state) & status) != 0;
}
