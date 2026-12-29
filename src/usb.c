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
#include "usb.h"
#include "console.h"
#include "data_collect.h"

#include <hal/nrf_power.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/usb/usb_ch9.h>
#include <zephyr/usb/usbd.h>
#if defined(CONFIG_UART_CONSOLE) && defined(CONFIG_USBD_CDC_ACM_CLASS)
#include <zephyr/drivers/uart.h>
#endif

#include <zephyr/logging/log_ctrl.h>
#include "system/system.h"
#include "system/status.h"

LOG_MODULE_REGISTER(usb, LOG_LEVEL_INF);

#define SLIMEVR_USB_STRING_MANUFACTURER_IDX 1U
#define SLIMEVR_USB_STRING_PRODUCT_IDX 2U
#define SLIMEVR_USB_STRING_SERIAL_NUMBER_IDX COND_CODE_1(CONFIG_HWINFO, (3U), (0U))

#define SLIMEVR_USBD_DEVICE_DEFINE(device_name, udc_dev, vid, pid)	\
	static struct usb_device_descriptor				\
	fs_desc_##device_name = {					\
		.bLength = sizeof(struct usb_device_descriptor),	\
		.bDescriptorType = USB_DESC_DEVICE,			\
		.bcdUSB = sys_cpu_to_le16(USB_SRN_2_0),			\
		.bDeviceClass = USB_BCC_MISCELLANEOUS,			\
		.bDeviceSubClass = 2,					\
		.bDeviceProtocol = 1,					\
		.bMaxPacketSize0 = USB_CONTROL_EP_MPS,			\
		.idVendor = vid,					\
		.idProduct = pid,					\
		.bcdDevice = sys_cpu_to_le16(USB_BCD_DRN),		\
		.iManufacturer = SLIMEVR_USB_STRING_MANUFACTURER_IDX,	\
		.iProduct = SLIMEVR_USB_STRING_PRODUCT_IDX,		\
		.iSerialNumber = SLIMEVR_USB_STRING_SERIAL_NUMBER_IDX,	\
		.bNumConfigurations = 0,				\
	};								\
	IF_ENABLED(USBD_SUPPORTS_HIGH_SPEED, (				\
	static struct usb_device_descriptor				\
	hs_desc_##device_name = {					\
		.bLength = sizeof(struct usb_device_descriptor),	\
		.bDescriptorType = USB_DESC_DEVICE,			\
		.bcdUSB = sys_cpu_to_le16(USB_SRN_2_0),			\
		.bDeviceClass = USB_BCC_MISCELLANEOUS,			\
		.bDeviceSubClass = 2,					\
		.bDeviceProtocol = 1,					\
		.bMaxPacketSize0 = 64,					\
		.idVendor = vid,					\
		.idProduct = pid,					\
		.bcdDevice = sys_cpu_to_le16(USB_BCD_DRN),		\
		.iManufacturer = SLIMEVR_USB_STRING_MANUFACTURER_IDX,	\
		.iProduct = SLIMEVR_USB_STRING_PRODUCT_IDX,		\
		.iSerialNumber = SLIMEVR_USB_STRING_SERIAL_NUMBER_IDX,	\
		.bNumConfigurations = 0,				\
	};								\
	))								\
	static STRUCT_SECTION_ITERABLE(usbd_context, device_name) = {	\
		.name = STRINGIFY(device_name),				\
		.dev = udc_dev,						\
		.fs_desc = &fs_desc_##device_name,			\
		IF_ENABLED(USBD_SUPPORTS_HIGH_SPEED, (			\
		.hs_desc = &hs_desc_##device_name,			\
		))							\
	}

SLIMEVR_USBD_DEVICE_DEFINE(slimevr_usbd, DEVICE_DT_GET(DT_NODELABEL(zephyr_udc0)),
			   CONFIG_SLIMEVR_USB_DEVICE_VID, CONFIG_SLIMEVR_USB_DEVICE_PID);

USBD_DESC_LANG_DEFINE(slimevr_lang);
USBD_DESC_MANUFACTURER_DEFINE(slimevr_mfr, CONFIG_SLIMEVR_USB_DEVICE_MANUFACTURER);
USBD_DESC_PRODUCT_DEFINE(slimevr_product, CONFIG_SLIMEVR_USB_DEVICE_PRODUCT);
IF_ENABLED(CONFIG_HWINFO, (USBD_DESC_SERIAL_NUMBER_DEFINE(slimevr_sn)));

USBD_DESC_CONFIG_DEFINE(slimevr_fs_cfg_desc, "FS Configuration");
USBD_CONFIGURATION_DEFINE(slimevr_fs_config, 0, CONFIG_SLIMEVR_USB_DEVICE_MAX_POWER,
			  &slimevr_fs_cfg_desc);

#define ADAFRUIT_DFU_MAGIC_SERIAL_ONLY_RESET 0x4E
#if defined(CONFIG_UART_CONSOLE) && defined(CONFIG_USBD_CDC_ACM_CLASS)
#define USB_CONSOLE_IS_CDC DT_NODE_HAS_COMPAT(DT_CHOSEN(zephyr_console), zephyr_cdc_acm_uart)
#else
#define USB_CONSOLE_IS_CDC 0
#endif

static K_MUTEX_DEFINE(usb_serial_transition_lock);
static atomic_t usb_enabled;
static atomic_t usb_configured;
static bool usb_enabling;
static bool usb_vbus_removed;
static receiver_usb_state_cb_t receiver_usb_state_callback;
#if DFU_EXISTS
static int64_t usb_start_time_ms;
static bool button_checked;
static bool button_raw_recheck_pending;
#endif
#if USB_CONSOLE_IS_CDC
static const struct device *const dev_console = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));
#if ADAFRUIT_BOOTLOADER
static bool dtr_was_high;
#endif
#endif

bool receiver_usb_is_enabled(void)
{
	return atomic_get(&usb_enabled) != 0;
}

bool receiver_usb_is_configured(void)
{
	return atomic_get(&usb_configured) != 0;
}

void receiver_usb_set_state_callback(receiver_usb_state_cb_t callback)
{
	receiver_usb_state_callback = callback;
}

static int usbd_add_string_descriptors(void)
{
	int ret;

	ret = usbd_add_descriptor(&slimevr_usbd, &slimevr_lang);
	if (ret != 0) {
		return ret;
	}

	ret = usbd_add_descriptor(&slimevr_usbd, &slimevr_mfr);
	if (ret != 0) {
		return ret;
	}

	ret = usbd_add_descriptor(&slimevr_usbd, &slimevr_product);
	if (ret != 0) {
		return ret;
	}

	IF_ENABLED(CONFIG_HWINFO, (ret = usbd_add_descriptor(&slimevr_usbd, &slimevr_sn);))

	return ret;
}

static int usbd_setup(usbd_msg_cb_t msg_cb)
{
	int ret;

	ret = usbd_add_string_descriptors();
	if (ret != 0) {
		LOG_ERR("Failed to add USB string descriptors: %d", ret);
		return ret;
	}

	ret = usbd_add_configuration(&slimevr_usbd, USBD_SPEED_FS, &slimevr_fs_config);
	if (ret != 0) {
		LOG_ERR("Failed to add USB FS configuration: %d", ret);
		return ret;
	}

	ret = usbd_register_all_classes(&slimevr_usbd, USBD_SPEED_FS, 1, NULL);
	if (ret != 0) {
		LOG_ERR("Failed to register USB classes: %d", ret);
		return ret;
	}

	if (IS_ENABLED(CONFIG_USBD_CDC_ACM_CLASS)) {
		ret = usbd_device_set_code_triple(&slimevr_usbd, USBD_SPEED_FS,
						  USB_BCC_MISCELLANEOUS, 0x02, 0x01);
	} else {
		ret = usbd_device_set_code_triple(&slimevr_usbd, USBD_SPEED_FS,
						  0, 0, 0);
	}
	if (ret != 0) {
		LOG_ERR("Failed to set USB code triple: %d", ret);
		return ret;
	}

	ret = usbd_msg_register_cb(&slimevr_usbd, msg_cb);
	if (ret != 0) {
		LOG_ERR("Failed to register USB message callback: %d", ret);
		return ret;
	}

	ret = usbd_init(&slimevr_usbd);
	if (ret != 0) {
		LOG_ERR("Failed to initialize USB device: %d", ret);
	}

	return ret;
}

static bool usb_vbus_present(void)
{
#ifdef POWER_USBREGSTATUS_VBUSDETECT_Msk
	return nrf_power_usbregstatus_vbusdet_get(NRF_POWER);
#else
	return false;
#endif
}

static int usb_enable_device(struct usbd_context *ctx, bool vbus_ready)
{
	k_mutex_lock(&usb_serial_transition_lock, K_FOREVER);
	if (vbus_ready) {
		usb_vbus_removed = false;
	}
	if (usb_vbus_removed || usb_enabling || receiver_usb_is_enabled()) {
		k_mutex_unlock(&usb_serial_transition_lock);
		return 0;
	}
	usb_enabling = true;
	k_mutex_unlock(&usb_serial_transition_lock);

	/* Configuration and VBUS callbacks can run before usbd_enable returns. */
	int ret = usbd_enable(ctx);
	if (ret == -EALREADY) {
		ret = 0;
	}

	k_mutex_lock(&usb_serial_transition_lock, K_FOREVER);
	usb_enabling = false;
	atomic_set(&usb_enabled, ret == 0 && !usb_vbus_removed);
	k_mutex_unlock(&usb_serial_transition_lock);
	if (ret != 0) {
		LOG_ERR("Failed to enable USB device: %d", ret);
	}
	return ret;
}

#if USB_CONSOLE_IS_CDC
static void usb_close_serial_locked(bool invalidate)
{
	if (invalidate) {
		console_serial_stop();
	} else {
		console_serial_close();
	}
	const struct log_backend *backend = log_backend_get_by_name("log_backend_uart");
	if (backend != NULL) {
		log_backend_disable(backend);
	}
	if (get_status(SYS_STATUS_SERIAL_ACTIVE)) {
		set_status(SYS_STATUS_SERIAL_ACTIVE, false);
	}
}
#endif

static void receiver_usb_set_configured(bool configured, bool removed)
{
	k_mutex_lock(&usb_serial_transition_lock, K_FOREVER);
	if (removed) {
		usb_vbus_removed = true;
		atomic_set(&usb_enabled, false);
	}
	configured = configured && !usb_vbus_removed;
	/* USBD suppresses redundant SET_CONFIGURATION, so a second open implies a missed loss. */
	bool was_configured = atomic_set(&usb_configured, configured) != 0;
	if (!configured || was_configured) {
#if DFU_EXISTS
		button_checked = false;
		button_raw_recheck_pending = false;
#endif
#if USB_CONSOLE_IS_CDC
#if ADAFRUIT_BOOTLOADER
		dtr_was_high = false;
#endif
		usb_close_serial_locked(true);
#endif
#if defined(CONFIG_DATA_COLLECT) && !defined(CONFIG_DATA_COLLECT_HID)
		data_collect_cdc_usb_reset();
#endif
	}
	if (receiver_usb_state_callback != NULL) {
		receiver_usb_state_callback(configured);
	}
	k_mutex_unlock(&usb_serial_transition_lock);
	k_event_post(&receiver_events, RECEIVER_EVENT_USB);
}

static void status_cb(struct usbd_context *const ctx, const struct usbd_msg *const msg)
{
	switch (msg->type) {
	case USBD_MSG_RESET:
		receiver_usb_set_configured(false, false);
		break;
	case USBD_MSG_CONFIGURATION:
		receiver_usb_set_configured(msg->status != 0, false);
		break;
	case USBD_MSG_VBUS_READY:
		usb_enable_device(ctx, true);
		break;
	case USBD_MSG_VBUS_REMOVED: {
		receiver_usb_set_configured(false, true);
		int ret = usbd_disable(ctx);
		if (ret != 0) {
			LOG_ERR("Failed to disable USB device: %d", ret);
		}
		break;
	}
	case USBD_MSG_CDC_ACM_CONTROL_LINE_STATE:
	case USBD_MSG_CDC_ACM_LINE_CODING:
#if USB_CONSOLE_IS_CDC
		if (msg->dev == dev_console) {
			k_event_post(&receiver_events, RECEIVER_EVENT_USB);
			break;
		}
#endif
#if defined(CONFIG_DATA_COLLECT) && !defined(CONFIG_DATA_COLLECT_HID)
		if (msg->type == USBD_MSG_CDC_ACM_CONTROL_LINE_STATE &&
		    msg->dev == DEVICE_DT_GET(DT_NODELABEL(cdc_acm_uart1))) {
			data_collect_cdc_line_state_changed(msg->dev);
		}
#endif
		break;
	default:
		LOG_DBG("USBD message %s unhandled", usbd_msg_type_string(msg->type));
		break;
	}
}

int usb_init(void)
{
#if DFU_EXISTS
	usb_start_time_ms = k_uptime_get();
#endif
	int ret = usbd_setup(status_cb);
	if (ret != 0) {
		return ret;
	}
	if (!usbd_can_detect_vbus(&slimevr_usbd) || usb_vbus_present()) {
		return usb_enable_device(&slimevr_usbd, false);
	}
	return 0;
}

#if USB_CONSOLE_IS_CDC
static bool usb_service_serial_locked(void)
{
	uint32_t dtr;
	if (uart_line_ctrl_get(dev_console, UART_LINE_CTRL_DTR, &dtr) != 0) {
		return false;
	}

	bool active = get_status(SYS_STATUS_SERIAL_ACTIVE);
#if ADAFRUIT_BOOTLOADER
	bool falling = dtr_was_high && !dtr;
	dtr_was_high = dtr != 0;
	uint32_t baudrate;
	if (falling && uart_line_ctrl_get(dev_console, UART_LINE_CTRL_BAUD_RATE, &baudrate) == 0 &&
	    baudrate == 1200) {
		usb_close_serial_locked(true);
		NRF_POWER->GPREGRET = ADAFRUIT_DFU_MAGIC_SERIAL_ONLY_RESET;
		return true;
	}
#endif
	if (dtr && !active) {
		set_status(SYS_STATUS_SERIAL_ACTIVE, true);
		console_serial_start();
		const struct log_backend *backend = log_backend_get_by_name("log_backend_uart");
		if (backend != NULL) {
			log_backend_enable(backend, backend->cb->ctx, CONFIG_LOG_MAX_LEVEL);
		}
	} else if (!dtr && active) {
		usb_close_serial_locked(false);
	}
	return false;
}
#endif

int64_t usb_service(void)
{
	k_mutex_lock(&usb_serial_transition_lock, K_FOREVER);
	if (!receiver_usb_is_configured()) {
		k_mutex_unlock(&usb_serial_transition_lock);
		return INT64_MAX;
	}

	int64_t now = k_uptime_get();
	int64_t deadline = now + 1000;
#if DFU_EXISTS
	int64_t raw_deadline = usb_start_time_ms + 100;
	if (!button_checked || (button_raw_recheck_pending && now >= raw_deadline)) {
		bool early = now < raw_deadline;
		bool pressed = early ? button_read_filtered() : button_read();
		button_checked = true;
		button_raw_recheck_pending = early && !pressed;
		if (pressed) {
			k_mutex_unlock(&usb_serial_transition_lock);
			sys_enter_dfu(false);
			return deadline;
		}
	}
	if (button_raw_recheck_pending) {
		deadline = raw_deadline;
	}
#endif
#if USB_CONSOLE_IS_CDC
	bool reboot = usb_service_serial_locked();
#endif
	k_mutex_unlock(&usb_serial_transition_lock);

#if USB_CONSOLE_IS_CDC
	if (reboot) {
		sys_request_system_reboot();
	}
#endif
	return deadline;
}
