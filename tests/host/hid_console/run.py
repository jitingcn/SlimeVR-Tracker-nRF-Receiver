#!/usr/bin/env python3
"""Compile production src/hid_console.c verbatim against deterministic host leaves."""

import os
from pathlib import Path
import shlex
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
SRC = Path(os.environ.get("SOURCE_ROOT", HERE.parents[2])) / "src"

ZEPHYR_ATOMIC_H = r"""
#ifndef HOST_ZEPHYR_SYS_ATOMIC_H
#define HOST_ZEPHYR_SYS_ATOMIC_H
#include <stdbool.h>
#include <stdint.h>
typedef int32_t atomic_t;
typedef int32_t atomic_val_t;
#define ATOMIC_INIT(x) (x)
static inline atomic_val_t atomic_get(const atomic_t *target) { return *target; }
static inline atomic_val_t atomic_set(atomic_t *target, atomic_val_t value) {
	atomic_val_t prev = *target;
	*target = value;
	return prev;
}
static inline bool atomic_cas(atomic_t *target, atomic_val_t old_value, atomic_val_t new_value) {
	if (*target != old_value) {
		return false;
	}
	*target = new_value;
	return true;
}
#endif
"""

ZEPHYR_UTIL_H = r"""
#ifndef HOST_ZEPHYR_SYS_UTIL_H
#define HOST_ZEPHYR_SYS_UTIL_H
#define ARG_UNUSED(x) (void)(x)
#define BIT(n) (1U << (n))
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#define IS_ENABLED(x) (x)
#define BUILD_ASSERT(c, m) _Static_assert(c, m)
#define __aligned(n) __attribute__((aligned(n)))
#endif
"""

ZEPHYR_DEVICE_H = r"""
#ifndef HOST_ZEPHYR_DEVICE_H
#define HOST_ZEPHYR_DEVICE_H
#include <stdbool.h>
struct device { int id; };
extern const struct device host_hid_console_dev;
bool device_is_ready(const struct device *dev);
#endif
"""

ZEPHYR_DEVICETREE_H = r"""
#ifndef HOST_ZEPHYR_DEVICETREE_H
#define HOST_ZEPHYR_DEVICETREE_H
#define DT_NODELABEL(label) label
#define DEVICE_DT_GET(node) (&host_hid_console_dev)
#endif
"""

ZEPHYR_INIT_H = r"""
#ifndef HOST_ZEPHYR_INIT_H
#define HOST_ZEPHYR_INIT_H
#define APPLICATION 0
#define CONFIG_KERNEL_INIT_PRIORITY_DEVICE 50
#define SYS_INIT(fn, level, prio) static int (*const _sys_init_##fn)(void) __attribute__((unused)) = (fn)
#endif
"""

ZEPHYR_KERNEL_H = r"""
#ifndef HOST_ZEPHYR_KERNEL_H
#define HOST_ZEPHYR_KERNEL_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

typedef int32_t k_timeout_t;
#define K_NO_WAIT ((k_timeout_t)0)
#define K_MSEC(ms) ((k_timeout_t)(ms))

struct k_spinlock { bool held; };
typedef int k_spinlock_key_t;
k_spinlock_key_t k_spin_lock(struct k_spinlock *lock);
void k_spin_unlock(struct k_spinlock *lock, k_spinlock_key_t key);

struct k_work {
	void (*handler)(struct k_work *work);
	int64_t due_ms;
	bool queued;
	unsigned runs;
};
struct k_work_delayable {
	struct k_work work;
};

int64_t k_uptime_get(void);
void k_work_init(struct k_work *work, void (*handler)(struct k_work *));
void k_work_init_delayable(struct k_work_delayable *dwork, void (*handler)(struct k_work *));
int k_work_submit(struct k_work *work);
int k_work_schedule(struct k_work_delayable *dwork, k_timeout_t delay);
int k_work_reschedule(struct k_work_delayable *dwork, k_timeout_t delay);
int k_work_cancel_delayable(struct k_work_delayable *dwork);
#endif
"""

ZEPHYR_USBD_HID_H = r"""
#ifndef HOST_ZEPHYR_USBD_HID_H
#define HOST_ZEPHYR_USBD_HID_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/device.h>

enum {
	HID_REPORT_TYPE_INPUT = 1,
	HID_REPORT_TYPE_OUTPUT = 2,
	HID_REPORT_TYPE_FEATURE = 3,
};

#define HID_USAGE_PAGE16(page) 0x06, (uint8_t)page, (page >> 8)
#define HID_USAGE(x) 0x09, (x)
#define HID_COLLECTION_APPLICATION 0x01
#define HID_COLLECTION(x) 0xA1, (x)
#define HID_REPORT_SIZE(x) 0x75, (x)
#define HID_REPORT_COUNT(x) 0x95, (x)
#define HID_INPUT(x) 0x81, (x)
#define HID_OUTPUT(x) 0x91, (x)
#define HID_END_COLLECTION 0xC0

struct hid_device_ops {
	void (*iface_ready)(const struct device *dev, const bool ready);
	int (*get_report)(const struct device *dev, const uint8_t type, const uint8_t id,
			  const uint16_t len, uint8_t *const buf);
	int (*set_report)(const struct device *dev, const uint8_t type, const uint8_t id,
			  const uint16_t len, const uint8_t *const buf);
	void (*set_idle)(const struct device *dev, const uint8_t id, const uint32_t duration);
	uint32_t (*get_idle)(const struct device *dev, const uint8_t id);
	void (*input_report_done)(const struct device *dev, const uint8_t *const report);
	void (*output_report)(const struct device *dev, const uint16_t len,
			      const uint8_t *const buf);
};

int hid_device_register(const struct device *dev, const uint8_t *const rdesc,
			const uint16_t rsize, const struct hid_device_ops *const ops);
int hid_device_submit_report(const struct device *dev, const uint16_t size,
			     const uint8_t *const report);
#endif
"""

ZEPHYR_LOG_OUTPUT_H = r"""
#ifndef HOST_ZEPHYR_LOG_OUTPUT_H
#define HOST_ZEPHYR_LOG_OUTPUT_H
#include <stddef.h>
#include <stdint.h>

struct log_msg {
	uint8_t level;
	const char *text;
	size_t len;
};

union log_msg_generic {
	struct log_msg log;
};

static inline uint8_t log_msg_get_level(struct log_msg *msg) { return msg->level; }

typedef int (*log_output_func_t)(uint8_t *buf, size_t size, void *ctx);

struct log_output_control_block {
	void *ctx;
};

struct log_output {
	log_output_func_t func;
	struct log_output_control_block *control_block;
	uint8_t *buf;
	size_t size;
};

#define LOG_OUTPUT_DEFINE(_name, _func, _buf, _size) \
	static struct log_output_control_block _name##_cb; \
	static const struct log_output _name = { _func, &_name##_cb, _buf, _size }

static inline void log_output_ctx_set(const struct log_output *output, void *ctx) {
	output->control_block->ctx = ctx;
}

void log_output_msg_process(const struct log_output *output, struct log_msg *msg, uint32_t flags);
void log_output_dropped_process(const struct log_output *output, uint32_t cnt);
#endif
"""

ZEPHYR_LOG_BACKEND_H = r"""
#ifndef HOST_ZEPHYR_LOG_BACKEND_H
#define HOST_ZEPHYR_LOG_BACKEND_H
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/logging/log_output.h>

struct log_backend;

struct log_backend_api {
	void (*process)(const struct log_backend *const backend, union log_msg_generic *msg);
	void (*dropped)(const struct log_backend *const backend, uint32_t cnt);
	void (*panic)(const struct log_backend *const backend);
	void (*init)(const struct log_backend *const backend);
};

struct log_backend_control_block {
	void *ctx;
	uint8_t id;
	bool active;
	bool initialized;
	uint8_t level;
};

struct log_backend {
	const struct log_backend_api *api;
	struct log_backend_control_block *cb;
	const char *name;
	bool autostart;
};

#define LOG_BACKEND_DEFINE(_name, _api, _autostart) \
	static struct log_backend_control_block _cb_##_name; \
	static const struct log_backend _name = { &_api, &_cb_##_name, #_name, _autostart }
#endif
"""

ZEPHYR_LOG_BACKEND_STD_H = r"""
#ifndef HOST_ZEPHYR_LOG_BACKEND_STD_H
#define HOST_ZEPHYR_LOG_BACKEND_STD_H
#include <stdint.h>
static inline uint32_t log_backend_std_get_flags(void) { return 0U; }
#endif
"""

ZEPHYR_LOG_CTRL_H = r"""
#ifndef HOST_ZEPHYR_LOG_CTRL_H
#define HOST_ZEPHYR_LOG_CTRL_H
void log_thread_trigger(void);
#endif
"""


def main() -> None:
    with tempfile.TemporaryDirectory(prefix="receiver-hid-console-") as directory:
        inc = Path(directory)
        (inc / "zephyr/sys").mkdir(parents=True)
        (inc / "zephyr/usb/class").mkdir(parents=True)
        (inc / "zephyr/logging").mkdir(parents=True)

        (inc / "zephyr/sys/atomic.h").write_text(ZEPHYR_ATOMIC_H)
        (inc / "zephyr/sys/util.h").write_text(ZEPHYR_UTIL_H)
        (inc / "zephyr/device.h").write_text(ZEPHYR_DEVICE_H)
        (inc / "zephyr/devicetree.h").write_text(ZEPHYR_DEVICETREE_H)
        (inc / "zephyr/init.h").write_text(ZEPHYR_INIT_H)
        (inc / "zephyr/kernel.h").write_text(ZEPHYR_KERNEL_H)
        (inc / "zephyr/usb/class/usbd_hid.h").write_text(ZEPHYR_USBD_HID_H)
        (inc / "zephyr/logging/log_output.h").write_text(ZEPHYR_LOG_OUTPUT_H)
        (inc / "zephyr/logging/log_backend.h").write_text(ZEPHYR_LOG_BACKEND_H)
        (inc / "zephyr/logging/log_backend_std.h").write_text(ZEPHYR_LOG_BACKEND_STD_H)
        (inc / "zephyr/logging/log_ctrl.h").write_text(ZEPHYR_LOG_CTRL_H)

        binary = inc / "test_hid_console"
        cmd = shlex.split(os.environ.get("CC", "cc")) + [
            "-std=c11", "-Wall", "-Wextra", "-Werror",
            "-g", "-O1", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
            "-DCONFIG_RECEIVER_HID_CONSOLE=1",
            "-DCONFIG_RECEIVER_HID_CONSOLE_TX_BUF_SIZE=2048",
            "-DCONFIG_LOG=1",
            "-DCONFIG_LOG_MODE_IMMEDIATE=0",
            "-I", str(inc),
            "-I", str(SRC),
            str(HERE / "test_hid_console.c"),
            "-o", str(binary),
        ]
        subprocess.run(cmd, check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
