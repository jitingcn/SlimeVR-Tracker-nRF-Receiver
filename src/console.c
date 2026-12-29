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
#include "console.h"
#include "console_internal.h"

#if DT_NODE_HAS_STATUS(DT_NODELABEL(usbd), okay)

#include "globals.h"
#include "build_defines.h"

#include <zephyr/device.h>
#if defined(CONFIG_UART_CONSOLE) && defined(CONFIG_USBD_CDC_ACM_CLASS)
#include <zephyr/drivers/uart.h>
#endif
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#include <ctype.h>
#include <string.h>
#include <errno.h>

LOG_MODULE_REGISTER(console, LOG_LEVEL_INF);

#define CONSOLE_LINE_QUEUE_DEPTH 4
#if !defined(__ZEPHYR__) || (defined(CONFIG_UART_CONSOLE) && defined(CONFIG_USBD_CDC_ACM_CLASS))
#define CONSOLE_UART_ENABLED 1
#else
#define CONSOLE_UART_ENABLED 0
#endif
#define CONSOLE_ECHO_BUFFER_SIZE 512
#define CONSOLE_INPUT_DRAIN_MAX 4096
#ifndef CONSOLE_LINE_MAX_LEN
#if defined(CONFIG_CONSOLE_INPUT_MAX_LINE_LEN)
#define CONSOLE_LINE_MAX_LEN CONFIG_CONSOLE_INPUT_MAX_LINE_LEN
#else
#define CONSOLE_LINE_MAX_LEN 128
#endif
#endif

BUILD_ASSERT(CONSOLE_LINE_MAX_LEN >= 2, "Console line buffer must hold an empty line");

struct console_line_message {
	uint32_t epoch;
	char line[CONSOLE_LINE_MAX_LEN];
};

#if CONSOLE_UART_ENABLED
enum console_escape_state {
	CONSOLE_ESCAPE_NONE,
	CONSOLE_ESCAPE_START,
	CONSOLE_ESCAPE_CSI,
	CONSOLE_ESCAPE_SS3,
};
#endif

struct console_input_state {
	struct k_spinlock lock;
	uint32_t epoch;
#if CONSOLE_UART_ENABLED
	bool initialized;
	bool active;
	bool overflow;
	bool last_was_cr;
	enum console_escape_state escape_state;
	bool escape_has_value;
	bool escape_ignore_value;
	uint16_t escape_value;
	uint16_t cursor;
	uint16_t tail;
	char line[CONSOLE_LINE_MAX_LEN];
	uint8_t echo[CONSOLE_ECHO_BUFFER_SIZE];
	uint16_t echo_head;
	uint16_t echo_tail;
#endif
};

#if CONSOLE_UART_ENABLED
static const struct device *const console_uart_dev =
	DEVICE_DT_GET(DT_CHOSEN(zephyr_console));
#endif
static struct console_input_state console_input;
static struct k_thread console_thread_id;
static K_THREAD_STACK_DEFINE(console_thread_stack, 2048);
static bool console_thread_started;
static char __noinit __aligned(4)
	_k_fifo_buf_console_line_msgq[CONSOLE_LINE_QUEUE_DEPTH * sizeof(struct console_line_message)];
static STRUCT_SECTION_ITERABLE(k_msgq, console_line_msgq) =
	Z_MSGQ_INITIALIZER(console_line_msgq, _k_fifo_buf_console_line_msgq,
			   sizeof(struct console_line_message), CONSOLE_LINE_QUEUE_DEPTH);

static void console_thread(void);
#if CONSOLE_UART_ENABLED
static void console_uart_irq(const struct device *dev, void *user_data);
#endif

static bool console_echo_has_data_locked(void)
{
#if CONSOLE_UART_ENABLED
	return console_input.echo_head != console_input.echo_tail;
#else
	return false;
#endif
}

static void console_drop_queued_lines_locked(void)
{
	struct console_line_message dropped;

	while (k_msgq_get(&console_line_msgq, &dropped, K_NO_WAIT) == 0) {
	}
}

#if CONSOLE_UART_ENABLED
static void console_echo_put_locked(uint8_t byte)
{
	uint16_t next = (uint16_t)((console_input.echo_head + 1U) % CONSOLE_ECHO_BUFFER_SIZE);

	if (next == console_input.echo_tail) {
		return;
	}

	console_input.echo[console_input.echo_head] = byte;
	console_input.echo_head = next;
}

static void console_echo_text_locked(const char *text)
{
	while (*text != '\0') {
		console_echo_put_locked((uint8_t)*text++);
	}
}

static void console_echo_cursor_locked(uint8_t direction, uint16_t count)
{
	if (count == 0U) {
		return;
	}

	console_echo_put_locked(0x1b);
	console_echo_put_locked('[');
	if (count >= 100U) {
		console_echo_put_locked((uint8_t)('0' + count / 100U));
		count %= 100U;
		console_echo_put_locked((uint8_t)('0' + count / 10U));
		console_echo_put_locked((uint8_t)('0' + count % 10U));
	} else if (count >= 10U) {
		console_echo_put_locked((uint8_t)('0' + count / 10U));
		console_echo_put_locked((uint8_t)('0' + count % 10U));
	} else {
		console_echo_put_locked((uint8_t)('0' + count));
	}
	console_echo_put_locked(direction);
}

static void console_reset_line_locked(void)
{
	console_input.overflow = false;
	console_input.last_was_cr = false;
	console_input.escape_state = CONSOLE_ESCAPE_NONE;
	console_input.escape_has_value = false;
	console_input.escape_ignore_value = false;
	console_input.escape_value = 0;
	console_input.cursor = 0;
	console_input.tail = 0;
}

static void console_finish_line_locked(void)
{
	struct console_line_message message = {0};
	uint16_t length = (uint16_t)(console_input.cursor + console_input.tail);

	if (!console_input.overflow) {
		message.epoch = console_input.epoch;
		memcpy(message.line, console_input.line, length);
		message.line[length] = '\0';
		if (k_msgq_put(&console_line_msgq, &message, K_NO_WAIT) != 0) {
			console_echo_put_locked('\a');
		}
	}

	console_echo_text_locked("\r\n");
	console_reset_line_locked();
}

static void console_insert_char_locked(uint8_t byte)
{
	uint16_t length = (uint16_t)(console_input.cursor + console_input.tail);

	if (length >= CONSOLE_LINE_MAX_LEN - 1U) {
		if (!console_input.overflow) {
			console_input.overflow = true;
			console_echo_put_locked('\a');
		}
		return;
	}

	for (uint16_t i = length; i > console_input.cursor; i--) {
		console_input.line[i] = console_input.line[i - 1U];
	}
	console_input.line[console_input.cursor++] = (char)byte;

	console_echo_put_locked(byte);
	if (console_input.tail != 0U) {
		console_echo_text_locked("\x1b[s");
		for (uint16_t i = console_input.cursor;
		     i < console_input.cursor + console_input.tail; i++) {
			console_echo_put_locked((uint8_t)console_input.line[i]);
		}
		console_echo_text_locked("\x1b[u");
	}
}

static void console_backspace_locked(void)
{
	uint16_t length;

	if (console_input.cursor == 0U) {
		return;
	}

	length = (uint16_t)(console_input.cursor + console_input.tail);
	console_input.cursor--;
	for (uint16_t i = console_input.cursor; i + 1U < length; i++) {
		console_input.line[i] = console_input.line[i + 1U];
	}

	console_echo_put_locked('\b');
	if (console_input.tail == 0U) {
		console_echo_text_locked(" \b");
	} else {
		console_echo_text_locked("\x1b[s");
		for (uint16_t i = console_input.cursor;
		     i < console_input.cursor + console_input.tail; i++) {
			console_echo_put_locked((uint8_t)console_input.line[i]);
		}
		console_echo_text_locked(" \x1b[u");
	}
}

static void console_delete_locked(void)
{
	uint16_t length;

	if (console_input.tail == 0U) {
		return;
	}

	length = (uint16_t)(console_input.cursor + console_input.tail);
	for (uint16_t i = console_input.cursor; i + 1U < length; i++) {
		console_input.line[i] = console_input.line[i + 1U];
	}
	console_input.tail--;

	console_echo_cursor_locked('C', 1);
	console_echo_put_locked('\b');
	if (console_input.tail == 0U) {
		console_echo_text_locked(" \b");
	} else {
		console_echo_text_locked("\x1b[s");
		for (uint16_t i = console_input.cursor;
		     i < console_input.cursor + console_input.tail; i++) {
			console_echo_put_locked((uint8_t)console_input.line[i]);
		}
		console_echo_text_locked(" \x1b[u");
	}
}

static void console_move_home_locked(void)
{
	console_echo_cursor_locked('D', console_input.cursor);
	console_input.tail = (uint16_t)(console_input.tail + console_input.cursor);
	console_input.cursor = 0;
}

static void console_move_end_locked(void)
{
	console_echo_cursor_locked('C', console_input.tail);
	console_input.cursor = (uint16_t)(console_input.cursor + console_input.tail);
	console_input.tail = 0;
}

static void console_apply_escape_locked(uint8_t final)
{
	uint16_t count = console_input.escape_has_value && console_input.escape_value != 0U
		? console_input.escape_value : 1U;

	switch (final) {
	case 'D':
		count = MIN(count, console_input.cursor);
		console_input.cursor -= count;
		console_input.tail = (uint16_t)(console_input.tail + count);
		console_echo_cursor_locked('D', count);
		break;
	case 'C':
		count = MIN(count, console_input.tail);
		console_input.cursor = (uint16_t)(console_input.cursor + count);
		console_input.tail -= count;
		console_echo_cursor_locked('C', count);
		break;
	case 'H':
		console_move_home_locked();
		break;
	case 'F':
		console_move_end_locked();
		break;
	case '~':
		if (console_input.escape_value == 3U) {
			console_delete_locked();
		} else if (console_input.escape_value == 1U ||
			   console_input.escape_value == 7U) {
			console_move_home_locked();
		} else if (console_input.escape_value == 4U ||
			   console_input.escape_value == 8U) {
			console_move_end_locked();
		}
		break;
	default:
		break;
	}
}

static bool console_handle_escape_locked(uint8_t byte)
{
	switch (console_input.escape_state) {
	case CONSOLE_ESCAPE_START:
		if (byte == '[') {
			console_input.escape_state = CONSOLE_ESCAPE_CSI;
			console_input.escape_has_value = false;
			console_input.escape_ignore_value = false;
			console_input.escape_value = 0;
		} else if (byte == 'O') {
			console_input.escape_state = CONSOLE_ESCAPE_SS3;
		} else {
			console_input.escape_state = CONSOLE_ESCAPE_NONE;
		}
		return true;
	case CONSOLE_ESCAPE_CSI:
		if (byte >= 0x30 && byte <= 0x3f) {
			if (byte >= '0' && byte <= '9') {
				if (!console_input.escape_ignore_value) {
					console_input.escape_has_value = true;
					if (console_input.escape_value < 999U) {
						console_input.escape_value =
							(uint16_t)MIN(999U,
								      console_input.escape_value * 10U +
								      (uint16_t)(byte - '0'));
					}
				}
			} else if (byte == ';') {
				console_input.escape_ignore_value = true;
			}
			return true;
		}
		if (byte >= 0x20 && byte <= 0x2f) {
			return true;
		}
		if (byte >= 0x40 && byte <= 0x7e) {
			console_apply_escape_locked(byte);
		}
		console_input.escape_state = CONSOLE_ESCAPE_NONE;
		return true;
	case CONSOLE_ESCAPE_SS3:
		if (byte >= 0x20 && byte <= 0x2f) {
			return true;
		}
		if (byte >= 0x40 && byte <= 0x7e) {
			console_apply_escape_locked(byte);
		}
		console_input.escape_state = CONSOLE_ESCAPE_NONE;
		return true;
	case CONSOLE_ESCAPE_NONE:
	default:
		return false;
	}
}

static void console_input_byte_locked(uint8_t byte)
{
	if (byte == '\n' && console_input.last_was_cr) {
		console_input.last_was_cr = false;
		return;
	}

	if (byte == '\r' || byte == '\n') {
		console_finish_line_locked();
		console_input.last_was_cr = byte == '\r';
		return;
	}

	console_input.last_was_cr = false;
	if (console_input.overflow) {
		return;
	}

	if (console_input.escape_state != CONSOLE_ESCAPE_NONE) {
		(void)console_handle_escape_locked(byte);
		return;
	}

	if (byte == 0x1b) {
		console_input.escape_state = CONSOLE_ESCAPE_START;
		console_input.escape_has_value = false;
		console_input.escape_ignore_value = false;
		console_input.escape_value = 0;
		return;
	}

	switch (byte) {
	case 0x08:
	case 0x7f:
		console_backspace_locked();
		break;
	case '\t':
		break;
	default:
		if (isprint((unsigned char)byte) != 0) {
			console_insert_char_locked(byte);
		}
		break;
	}
}

static void console_echo_flush(const struct device *dev)
{
	while (true) {
		int ready = uart_irq_tx_ready(dev);
		if (ready <= 0) {
			return;
		}

		k_spinlock_key_t key = k_spin_lock(&console_input.lock);
		if (!console_echo_has_data_locked()) {
			k_spin_unlock(&console_input.lock, key);
			uart_irq_tx_disable(dev);
			return;
		}

		uint16_t head = console_input.echo_head;
		uint16_t tail = console_input.echo_tail;
		uint16_t contiguous = head > tail
			? (uint16_t)(head - tail)
			: (uint16_t)(CONSOLE_ECHO_BUFFER_SIZE - tail);
		int count = (int)contiguous;
		int sent = uart_fifo_fill(dev, &console_input.echo[tail], count);
		if (sent > 0) {
			console_input.echo_tail =
				(uint16_t)((tail + (uint16_t)sent) % CONSOLE_ECHO_BUFFER_SIZE);
		}
		bool empty = !console_echo_has_data_locked();
		k_spin_unlock(&console_input.lock, key);

		if (sent <= 0) {
			return;
		}
		if (empty) {
			uart_irq_tx_disable(dev);
			return;
		}
	}
}

static void console_uart_irq(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	if (dev != console_uart_dev) {
		return;
	}

	while (uart_irq_update(dev) > 0 && uart_irq_is_pending(dev) > 0) {
		if (uart_irq_rx_ready(dev) > 0) {
			do {
				uint8_t byte;
				k_spinlock_key_t key = k_spin_lock(&console_input.lock);
				int received = uart_fifo_read(dev, &byte, 1);

				if (received > 0 && console_input.initialized && console_input.active) {
					console_input_byte_locked(byte);
				}
				k_spin_unlock(&console_input.lock, key);

				if (received <= 0) {
					break;
				}
			} while (uart_irq_rx_ready(dev) > 0);
		}

		if (uart_irq_tx_ready(dev) > 0) {
			console_echo_flush(dev);
		}
	}

	k_spinlock_key_t key = k_spin_lock(&console_input.lock);
	bool echo_pending = console_echo_has_data_locked();
	k_spin_unlock(&console_input.lock, key);
	if (echo_pending) {
		uart_irq_tx_enable(dev);
	} else {
		uart_irq_tx_disable(dev);
	}
}

static void console_drain_uart_locked(void)
{
	unsigned char byte;

	for (size_t i = 0; i < CONSOLE_INPUT_DRAIN_MAX; i++) {
		if (uart_poll_in(console_uart_dev, &byte) != 0) {
			break;
		}
	}
}

static int console_input_install(void)
{
	k_spinlock_key_t key = k_spin_lock(&console_input.lock);
	bool initialized = console_input.initialized;
	k_spin_unlock(&console_input.lock, key);
	if (initialized) {
		return 0;
	}

	if (!device_is_ready(console_uart_dev)) {
		LOG_ERR("Console UART is not ready");
		return -ENODEV;
	}

	uart_irq_rx_disable(console_uart_dev);
	uart_irq_tx_disable(console_uart_dev);
	key = k_spin_lock(&console_input.lock);
	console_drain_uart_locked();
	k_spin_unlock(&console_input.lock, key);

	int ret = uart_irq_callback_user_data_set(console_uart_dev, console_uart_irq, NULL);
	if (ret != 0) {
		LOG_ERR("Failed to install console UART input callback: %d", ret);
		return ret;
	}

	key = k_spin_lock(&console_input.lock);
	console_input.initialized = true;
	k_spin_unlock(&console_input.lock, key);
	uart_irq_rx_enable(console_uart_dev);
	return 0;
}

static void console_close_input_locked(void)
{
	console_input.active = false;
	console_reset_line_locked();
	console_input.echo_head = 0;
	console_input.echo_tail = 0;
	if (console_input.initialized) {
		uart_irq_tx_disable(console_uart_dev);
		uart_irq_rx_disable(console_uart_dev);
		console_drain_uart_locked();
	}
}
#endif

static bool console_line_is_current(uint32_t epoch)
{
	k_spinlock_key_t key = k_spin_lock(&console_input.lock);
	/* Completed lines remain eligible across ordinary DTR close/reopen. */
	bool current = console_input.epoch == epoch;
	k_spin_unlock(&console_input.lock, key);
	return current;
}

static void console_start_thread_if_needed(bool create_thread)
{
	if (create_thread) {
		k_thread_create(&console_thread_id, console_thread_stack,
				K_THREAD_STACK_SIZEOF(console_thread_stack),
				(k_thread_entry_t)console_thread, NULL, NULL, NULL,
				CONSOLE_THREAD_PRIORITY, 0, K_NO_WAIT);
	}
}

void console_print_banner(void)
{
	printk("*** " CONFIG_SLIMEVR_USB_DEVICE_MANUFACTURER " " CONFIG_SLIMEVR_USB_DEVICE_PRODUCT " ***\n");
	printk(FW_STRING);
	printk("Repo: %s | Branch: %s\n", FW_GIT_REPO_URL, FW_GIT_BRANCH);
}

int console_submit_line(const char *line, size_t len)
{
	if (line == NULL || len == 0U || len >= CONSOLE_LINE_MAX_LEN) {
		return -EINVAL;
	}

	struct console_line_message message = {0};
	bool create_thread = false;

	k_spinlock_key_t key = k_spin_lock(&console_input.lock);
	message.epoch = console_input.epoch;
	memcpy(message.line, line, len);
	message.line[len] = '\0';
	int ret = k_msgq_put(&console_line_msgq, &message, K_NO_WAIT);
	if (ret == 0 && !console_thread_started) {
		console_thread_started = true;
		create_thread = true;
	}
	k_spin_unlock(&console_input.lock, key);

	if (ret != 0) {
		return -EBUSY;
	}

	console_start_thread_if_needed(create_thread);
	return 0;
}

void console_serial_start(void)
{
#if CONSOLE_UART_ENABLED
	bool opened = false;
	bool create_thread = false;

	if (console_input_install() != 0) {
		return;
	}

	k_spinlock_key_t key = k_spin_lock(&console_input.lock);
	if (console_input.active) {
		k_spin_unlock(&console_input.lock, key);
		return;
	}

	uart_irq_rx_disable(console_uart_dev);
	uart_irq_tx_disable(console_uart_dev);
	console_drain_uart_locked();

	console_input.active = true;
	console_reset_line_locked();
	console_input.echo_head = 0;
	console_input.echo_tail = 0;
	opened = true;
	if (!console_thread_started) {
		console_thread_started = true;
		create_thread = true;
	}
	uart_irq_rx_enable(console_uart_dev);
	k_spin_unlock(&console_input.lock, key);

	console_start_thread_if_needed(create_thread);
	if (opened) {
		console_print_banner();
	}
#endif
}

void console_serial_close(void)
{
	k_spinlock_key_t key = k_spin_lock(&console_input.lock);
#if CONSOLE_UART_ENABLED
	console_close_input_locked();
#else
	(void)console_echo_has_data_locked();
#endif
	k_spin_unlock(&console_input.lock, key);
}

void console_serial_stop(void)
{
	k_spinlock_key_t key = k_spin_lock(&console_input.lock);
#if CONSOLE_UART_ENABLED
	console_close_input_locked();
#endif
	console_input.epoch++;
	console_drop_queued_lines_locked();
	k_spin_unlock(&console_input.lock, key);
}

static void console_thread(void)
{
	while (1) {
		struct console_line_message message;
		k_msgq_get(&console_line_msgq, &message, K_FOREVER);
		if (!console_line_is_current(message.epoch)) {
			continue;
		}
		console_dispatch_line(message.line);
	}
}

#endif
