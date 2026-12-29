/*
 * Receiver Self-OTA Firmware Update
 *
 * Receives firmware data via USB HID, writes to a staging area in
 * upper flash, verifies CRC32, and activates via RAM-resident flash copier.
 *
 * Protocol: reuses HID OTA report types 0xF0-0xF7 with tracker_id = 0xFE.
 * Same packet formats as tracker OTA (BEGIN, DATA, STATUS, FW_INFO, etc.).
 */

#include "receiver_ota.h"
#include "receiver_ota_bl.h"
#include "receiver_ota_copy.h"
#include "esb_ota.h"
#include "connection/esb.h"
#include "hid.h"
#include "build_defines.h"
#include "ota_workspace.h"
#if defined(CONFIG_DATA_COLLECT) && !defined(CONFIG_DATA_COLLECT_HID)
#include "data_collect.h"
#endif
#include "thread_priority.h"
#include "system/system.h"

#include <zephyr/kernel.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/logging/log.h>
#if defined(CONFIG_BOOTLOADER_MCUBOOT) && DT_NODE_EXISTS(DT_NODELABEL(slot1_partition))
#include <zephyr/dfu/mcuboot.h>
#define RCV_OTA_USE_MCUBOOT 1
#else
#define RCV_OTA_USE_MCUBOOT 0
#endif
#include <hal/nrf_acl.h>
#if CONFIG_RECEIVER_OTA_RAM_ENGINE
#include "receiver_ota_ram.h"
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/usb/usb_ch9.h>
#include <zephyr/usb/usbd.h>
#include <nrfx.h>
#endif
#include <string.h>

LOG_MODULE_REGISTER(receiver_ota, LOG_LEVEL_INF);

/* ── Flash configuration ─────────────────────────────────────────── */

/* MBR occupies 0x0-0x1000 and must not be overwritten via OTA */
#define RCV_OTA_FLASH_BASE      MAX(PARTITION_NODE_OFFSET(DT_CHOSEN(zephyr_code_partition)), 0x1000)

/*
 * App partition end address (before NVS storage).
 * These preserve the existing partition layout limits.
 */
#if defined(CONFIG_BOOTLOADER_MCUBOOT)
#define RCV_OTA_FLASH_END        0
#define RCV_OTA_BOOTLOADER_SETTINGS_ADDR  0
#elif CONFIG_SOC_NRF52840
#define RCV_OTA_FLASH_END        0xDA000  /* holyiot: 0x1000-0xDA000 (868KB) */
#define RCV_OTA_BOOTLOADER_SETTINGS_ADDR  0xFF000
#elif CONFIG_SOC_NRF52833
#define RCV_OTA_FLASH_END        0x6E000  /* foxdongle33: 0x1000-0x6E000 (436KB) */
#define RCV_OTA_BOOTLOADER_SETTINGS_ADDR  0x7F000
#else
#error "Unsupported SoC for receiver OTA"
#endif

/* Max image size: half of app region (staging needs the other half) */
#if defined(CONFIG_BOOTLOADER_MCUBOOT)
#define RCV_OTA_MAX_IMAGE_SIZE   0
#elif CONFIG_RECEIVER_OTA_RAM_ENGINE
/* In-place writes: the whole application region */
#define RCV_OTA_MAX_IMAGE_SIZE   (RCV_OTA_FLASH_END - RCV_OTA_FLASH_BASE)
#else
#define RCV_OTA_MAX_IMAGE_SIZE   ((RCV_OTA_FLASH_END - RCV_OTA_FLASH_BASE) / 2)
#endif

/* Board target string */
#ifndef CONFIG_BOARD_TARGET
#define RCV_BOARD_TARGET_STRING CONFIG_BOARD
#else
#define RCV_BOARD_TARGET_STRING CONFIG_BOARD_TARGET
#endif

#if !CONFIG_RECEIVER_OTA_RAM_ENGINE
/* ── Flash writer thread ─────────────────────────────────────────── */

/*
 * Flash erase takes ~85ms per page, blocking the caller. A dedicated writer
 * and two page slots let HID intake proceed while flash operations run.
 * Intake waits up to 5 seconds when its next slot is still in use.
 */

#define RCV_OTA_WRITER_STACK_SIZE  4096

K_THREAD_STACK_DEFINE(rcv_ota_writer_stack, RCV_OTA_WRITER_STACK_SIZE);
static struct k_thread rcv_ota_writer_thread;

/* Per-slot semaphores: ensure a slot's data is not overwritten while
 * the writer thread is still flash-writing from it. */
static K_SEM_DEFINE(slot_sem_0, 1, 1);
static K_SEM_DEFINE(slot_sem_1, 1, 1);
static struct k_sem *slot_sems[2] = { &slot_sem_0, &slot_sem_1 };

/*
 * Command-based message queue for the writer thread.
 * Values 0-1: page write slot index. Values >= 0x80: special commands.
 */
#define WRITER_CMD_VERIFY   0xFD
#define WRITER_CMD_ACTIVATE 0xFE
#define WRITER_CMD_SHUTDOWN 0xFF

static char __noinit __aligned(1) _k_fifo_buf_page_write_msgq[4 * sizeof(uint8_t)];
static STRUCT_SECTION_ITERABLE(k_msgq, page_write_msgq) =
	Z_MSGQ_INITIALIZER(page_write_msgq, _k_fifo_buf_page_write_msgq, sizeof(uint8_t), 4);

static atomic_t writer_error;
static atomic_t writer_stop_requested;
/* A failed join pins the writer and its workspace until reboot. */
static bool writer_created;
#endif /* !CONFIG_RECEIVER_OTA_RAM_ENGINE */

/* ── Bootloader settings (Adafruit UF2 bootloader) ───────────────── */

#if (CONFIG_BUILD_OUTPUT_UF2 || CONFIG_BOARD_HAS_NRF5_BOOTLOADER) && !CONFIG_BOOTLOADER_MCUBOOT
#define RCV_OTA_NEEDS_BL_SETTINGS 1
#else
#define RCV_OTA_NEEDS_BL_SETTINGS 0
#endif

#if !CONFIG_RECEIVER_OTA_RAM_ENGINE && RCV_OTA_NEEDS_BL_SETTINGS

static uint16_t prepared_app_crc16;
#endif

/* ── OTA State ───────────────────────────────────────────────────── */

enum rcv_ota_state {
	RCV_OTA_IDLE,
	RCV_OTA_READY,
	RCV_OTA_RECEIVING,
	RCV_OTA_VERIFYING,
	RCV_OTA_VERIFIED,
	RCV_OTA_ACTIVATE_PENDING,
	RCV_OTA_ACTIVATING,
	RCV_OTA_COMPLETE,
	RCV_OTA_ERROR,
};

static struct {
	/* The writer publishes VERIFY and ACTIVATE results without the command lock. */
	_Atomic enum rcv_ota_state state;
	uint32_t image_size;
	uint32_t image_crc32;
	uint16_t total_packets;
	uint16_t next_expected_seq;
	uint32_t bytes_written;
	uint8_t  error_code;

	/* Staging area in upper flash */
	uint32_t staging_base;
	uint32_t target_flash_base;     /* Destination base address for the new firmware */
	bool     is_bootloader;         /* True when updating the Adafruit UF2 bootloader */

	/* At handler boundaries a positive offset means the producer owns the slot. */
	uint16_t page_buf_offset;
	uint32_t page_buf_flash_addr;
	uint8_t  next_write_slot;

	/* Status throttle */
	int64_t  last_status_time;
} rcv_ota;

static const struct device *flash_dev;

/* The radio gate must stay closed while a replacement clears rcv_ota. */
static atomic_t rcv_ota_active;
static K_MUTEX_DEFINE(rcv_ota_command_lock);

/* ── Forward declarations ────────────────────────────────────────── */

static void rcv_ota_send_status_detail(uint8_t status_code, uint8_t detail);
static void rcv_ota_send_status_code(uint8_t status_code);
static void rcv_ota_send_status(void);
static void rcv_ota_refuse(uint8_t code);
static void rcv_ota_send_fw_info(void);
static void rcv_ota_handle_begin(const uint8_t *data, size_t len);
static void rcv_ota_handle_abort(void);
#if !CONFIG_RECEIVER_OTA_RAM_ENGINE
static void rcv_ota_handle_data(const uint8_t *data, size_t len);
static void rcv_ota_handle_verify(void);
static void rcv_ota_handle_activate(void);
static int  rcv_ota_flush_page_buf(void);
static void rcv_ota_start_writer(void);
static int rcv_ota_stop_writer(void);
static void rcv_ota_do_verify(void);
static void rcv_ota_do_activate(void);
#else
static void rcv_ota_enter_ram_engine(uint32_t image_size, uint32_t image_crc32,
				     uint32_t flash_base);
static void rcv_ota_bl_sync_data(const uint8_t *data, size_t len);
static void rcv_ota_bl_sync_verify(void);
static void rcv_ota_bl_sync_activate(void);
#endif

#define RCV_OTA_IDLE_TIMEOUT_MS 60000

static int64_t rcv_ota_idle_deadline;
static void rcv_ota_idle_timeout_fn(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(rcv_ota_idle_work, rcv_ota_idle_timeout_fn);

static void rcv_ota_arm_idle_timeout(void)
{
	rcv_ota_idle_deadline = k_uptime_get() + RCV_OTA_IDLE_TIMEOUT_MS;
	k_work_reschedule(&rcv_ota_idle_work, K_MSEC(RCV_OTA_IDLE_TIMEOUT_MS));
}

static void rcv_ota_cancel_idle_timeout(void)
{
	rcv_ota_idle_deadline = 0;
	k_work_cancel_delayable(&rcv_ota_idle_work);
}

static void rcv_ota_idle_timeout_fn(struct k_work *work)
{
	ARG_UNUSED(work);
	if (k_mutex_lock(&rcv_ota_command_lock, K_NO_WAIT)) {
		k_work_schedule(&rcv_ota_idle_work, K_MSEC(20));
		return;
	}
	/* HID may have renewed the deadline after this callback was queued. */
	if (rcv_ota_idle_deadline && k_uptime_get() >= rcv_ota_idle_deadline) {
		switch (rcv_ota.state) {
		case RCV_OTA_VERIFYING:
		case RCV_OTA_ACTIVATE_PENDING:
			rcv_ota_arm_idle_timeout();
			break;
		case RCV_OTA_READY:
		case RCV_OTA_RECEIVING:
		case RCV_OTA_VERIFIED:
		case RCV_OTA_ERROR:
			LOG_WRN("RCV OTA: session idle timeout (state=%d), aborting", rcv_ota.state);
			rcv_ota_handle_abort();
			break;
		default:
			break;
		}
	}
	k_mutex_unlock(&rcv_ota_command_lock);
}

static void rcv_ota_finish(void)
{
	rcv_ota_cancel_idle_timeout();
	memset(&rcv_ota, 0, sizeof(rcv_ota));
#if defined(CONFIG_DATA_COLLECT) && !defined(CONFIG_DATA_COLLECT_HID)
	if (receiver_ota_is_active()) {
		data_collect_ota_release(DC_OTA_RECEIVER);
	}
#endif
	atomic_clear(&rcv_ota_active);
}

/* ── Public API ──────────────────────────────────────────────────── */

bool receiver_ota_is_active(void)
{
	return atomic_get(&rcv_ota_active) != 0;
}

static void rcv_ota_dispatch(const uint8_t *data, size_t len)
{
	if (len < 2) {
		return;
	}

	uint8_t report_type = data[0];

	/* Initialize flash device on first use */
	if (!flash_dev) {
		flash_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_flash_controller));
		if (!device_is_ready(flash_dev)) {
			LOG_ERR("RCV OTA: flash device not ready");
			return;
		}
	}

#if !CONFIG_RECEIVER_OTA_RAM_ENGINE
	if (atomic_get(&writer_stop_requested) && report_type != HID_OTA_QUERY_INFO) {
		rcv_ota_send_status();
		return;
	}
#endif

	switch (report_type) {
	case HID_OTA_QUERY_INFO:
		if (rcv_ota.state == RCV_OTA_ACTIVATING) {
			break;
		}
		rcv_ota_send_fw_info();
		break;
	case HID_OTA_BEGIN: {
		bool acquired_radio = !receiver_ota_is_active();
		if (acquired_radio && esb_radio_self_ota_begin()) {
			LOG_WRN("Receiver OTA BEGIN deferred: radio operation busy");
			rcv_ota_send_status_detail(OTA_STATUS_ERROR, OTA_BEGIN_DETAIL_BUSY);
			break;
		}
		esb_auto_loss_invalidate();
		rcv_ota_handle_begin(data, len);
		if (acquired_radio) {
			esb_radio_operation_end();
		}
		break;
	}
#if !CONFIG_RECEIVER_OTA_RAM_ENGINE
	case HID_OTA_DATA:
		rcv_ota_handle_data(data, len);
		break;
	case HID_OTA_VERIFY:
		rcv_ota_handle_verify();
		break;
	case HID_OTA_ACTIVATE:
		rcv_ota_handle_activate();
		break;
#else
	case HID_OTA_DATA:
		if (rcv_ota.is_bootloader) {
			rcv_ota_bl_sync_data(data, len);
		}
		break;
	case HID_OTA_VERIFY:
		if (rcv_ota.is_bootloader) {
			rcv_ota_bl_sync_verify();
		}
		break;
	case HID_OTA_ACTIVATE:
		if (rcv_ota.is_bootloader) {
			rcv_ota_bl_sync_activate();
		}
		break;
#endif
	case HID_OTA_ABORT:
		rcv_ota_handle_abort();
		break;
	default:
		LOG_WRN("RCV OTA: unknown report type 0x%02X", report_type);
		break;
	}
}

void receiver_ota_process_hid(const uint8_t *data, size_t len)
{
	k_mutex_lock(&rcv_ota_command_lock, K_FOREVER);
	rcv_ota_dispatch(data, len);
	k_mutex_unlock(&rcv_ota_command_lock);
}

/* ── FW_INFO ─────────────────────────────────────────────────────── */

static void rcv_ota_send_fw_info(void)
{
	LOG_INF("RCV OTA: firmware info requested");

	uint8_t info[OTA_FW_INFO_UF2_SIZE] = {0};

	info[0] = ESB_OTA_FW_INFO_TYPE;
	info[1] = RECEIVER_OTA_ID;
	info[2] = FW_VERSION_MAJOR;
	info[3] = FW_VERSION_MINOR;
	info[4] = FW_VERSION_PATCH;

	/* Build datetime packed */
	uint32_t build_dt = ((uint32_t)(BUILD_YEAR - 2020) & 0x7F) << 25 |
			    ((uint32_t)BUILD_MONTH & 0x0F) << 21 |
			    ((uint32_t)BUILD_DAY & 0x1F) << 16 |
			    ((uint32_t)BUILD_HOUR & 0x1F) << 11 |
			    ((uint32_t)BUILD_MIN & 0x3F) << 5 |
			    ((uint32_t)(BUILD_SEC / 2) & 0x1F);
	sys_put_be32(build_dt, &info[5]);

	/* Firmware size from linker symbol */
	extern char _flash_used[];
	sys_put_le32((uint32_t)_flash_used, &info[9]);

	/* Bootloader type */
#if defined(CONFIG_BOOTLOADER_MCUBOOT)
	info[13] = OTA_BOOTLOADER_MCUBOOT;
#elif CONFIG_BUILD_OUTPUT_UF2
	info[13] = OTA_BOOTLOADER_ADAFRUIT_UF2;
#elif CONFIG_BOARD_HAS_NRF5_BOOTLOADER
	info[13] = OTA_BOOTLOADER_NRF5_OPENDFU;
#else
	info[13] = OTA_BOOTLOADER_NONE;
#endif

	info[14] = OTA_PROTOCOL_VERSION;

	/* Board target string */
	strncpy((char *)&info[15], RCV_BOARD_TARGET_STRING, OTA_BOARD_TARGET_MAX - 1);

	/* Flash base address */
	sys_put_be16((uint16_t)((RCV_OTA_USE_MCUBOOT ? 0 : RCV_OTA_FLASH_BASE) >> 12),
		     &info[63]);

	info[65] = crc8_ccitt(0, info, 65);

	uint32_t version = sys_uf2_version();
	if (version) {
		sys_put_be32((OTA_FW_INFO_UF2_TAG << 24) | version, &info[67]);
	}
	ota_send_fw_info(info, version ? sizeof(info) : OTA_FW_INFO_PACKET_SIZE);
}

/* ── STATUS ──────────────────────────────────────────────────────── */

static void rcv_ota_send_status(void)
{
	uint8_t status_code;
	switch (rcv_ota.state) {
	case RCV_OTA_IDLE:       status_code = OTA_STATUS_IDLE; break;
	case RCV_OTA_READY:      status_code = OTA_STATUS_READY; break;
	case RCV_OTA_RECEIVING:  status_code = OTA_STATUS_RECEIVING; break;
	case RCV_OTA_VERIFYING:  status_code = OTA_STATUS_RECEIVING; break;
	case RCV_OTA_VERIFIED:   status_code = OTA_STATUS_VERIFY_OK; break;
	case RCV_OTA_ACTIVATE_PENDING: status_code = OTA_STATUS_RECEIVING; break;
	case RCV_OTA_ACTIVATING: status_code = OTA_STATUS_ACTIVATING; break;
	case RCV_OTA_COMPLETE:   status_code = OTA_STATUS_COMPLETE; break;
	case RCV_OTA_ERROR:      status_code = rcv_ota.error_code; break;
	default:                 status_code = OTA_STATUS_ERROR; break;
	}

#if !CONFIG_RECEIVER_OTA_RAM_ENGINE
	if (atomic_get(&writer_stop_requested)) {
		status_code = OTA_STATUS_TIMEOUT;
	}
#endif
	rcv_ota_send_status_code(status_code);
}

static void rcv_ota_send_status_detail(uint8_t status_code, uint8_t detail)
{
	uint8_t hid_report[16] = {0};
	hid_report[0] = HID_OTA_STATUS;
	hid_report[1] = RECEIVER_OTA_ID;
	hid_report[2] = status_code;
	sys_put_be16(rcv_ota.next_expected_seq, &hid_report[3]);
	sys_put_le32(rcv_ota.bytes_written, &hid_report[5]);
	/* hid_report[9] = ring_count (0 for receiver self-OTA, no ring buffer) */
	hid_report[11] = detail;

	hid_write_packet_n(hid_report, 0);
	if (status_code == OTA_STATUS_READY ||
	    (status_code == OTA_STATUS_RECEIVING && rcv_ota.state == RCV_OTA_RECEIVING)) {
		rcv_ota.last_status_time = k_uptime_get();
	}
}

static void rcv_ota_send_status_code(uint8_t status_code)
{
	rcv_ota_send_status_detail(status_code, 0);
}

static void rcv_ota_refuse(uint8_t code)
{
	rcv_ota_send_status_code(code);
	rcv_ota_finish();
}

static bool rcv_ota_claim_workspace(void)
{
	if (esb_ota_stop_collection()) {
		rcv_ota_refuse(OTA_STATUS_TIMEOUT);
		return false;
	}
#if defined(CONFIG_DATA_COLLECT) && !defined(CONFIG_DATA_COLLECT_HID)
	if (!data_collect_ota_claim(DC_OTA_RECEIVER)) {
		rcv_ota_send_status_detail(OTA_STATUS_ERROR, OTA_BEGIN_DETAIL_BUSY);
		rcv_ota_finish();
		return false;
	}
#endif
	atomic_set(&rcv_ota_active, 1);
	return true;
}

/* ── BEGIN ────────────────────────────────────────────────────────── */

#if !RCV_OTA_USE_MCUBOOT
static bool rcv_ota_range_acl_protected(uint32_t start, uint32_t size, uint32_t access)
{
	uint32_t end = start + size;

	for (uint32_t i = 0; i < ARRAY_SIZE(NRF_ACL->ACL); i++) {
		uint32_t r_start = NRF_ACL->ACL[i].ADDR;
		uint32_t r_size = NRF_ACL->ACL[i].SIZE;
		uint32_t r_perm = NRF_ACL->ACL[i].PERM;

		if (r_size == 0u || !(r_perm & access)) {
			continue;
		}
		uint32_t r_end = r_start + r_size;

		if (r_end < r_start) {
			r_end = UINT32_MAX;
		}
		if (start < r_end && r_start < end) {
			LOG_ERR("RCV OTA: ACL[%u] blocks required access to 0x%08X..0x%08X",
				i, r_start, r_end);
			return true;
		}
	}
	return false;
}
#endif

static void rcv_ota_handle_begin(const uint8_t *data, size_t len)
{
	if (len < 64) {
		LOG_ERR("RCV OTA BEGIN: packet too short (%zu)", len);
		return;
	}

	/* nRF5 OpenDFU bootloader sets ACL write-protection on the app region,
	 * preventing in-place flash copy.  Reject receiver self-OTA early. */
#if CONFIG_BOARD_HAS_NRF5_BOOTLOADER && !CONFIG_BUILD_OUTPUT_UF2 && !CONFIG_BOOTLOADER_MCUBOOT
	LOG_ERR("RCV OTA: self-update blocked - nRF5 OpenDFU bootloader ACL "
		"write-protects app region. Use DFU/SWD to update this receiver.");
	rcv_ota_refuse(OTA_STATUS_ERROR);
	return;
#endif

#if defined(CONFIG_BOOTLOADER_MCUBOOT) && !RCV_OTA_USE_MCUBOOT
	LOG_ERR("RCV OTA: MCUboot self-update requires a secondary slot");
	rcv_ota_refuse(OTA_STATUS_ERROR);
	return;
#endif

	/* Parse parameters (same format as tracker BEGIN) */
	uint32_t image_size = sys_get_le32(&data[2]);
	uint32_t image_crc32 = sys_get_le32(&data[6]);
	uint16_t total_packets = sys_get_be16(&data[10]);
	uint8_t protocol_ver = data[12];
	char board_target[OTA_BOARD_TARGET_MAX];
	memcpy(board_target, &data[13], OTA_BOARD_TARGET_MAX - 1);
	board_target[OTA_BOARD_TARGET_MAX - 1] = '\0';
	uint32_t flash_base = (uint32_t)sys_get_be16(&data[61]) << 12;

	/* Handle BEGIN while a session is already active: echo status only on an
	 * idempotent retry of the exact same session; reject mismatched BEGINs
	 * with BUSY without disturbing the active session. */
	if (rcv_ota.state != RCV_OTA_IDLE && rcv_ota.state != RCV_OTA_ERROR &&
	    rcv_ota.state != RCV_OTA_COMPLETE) {
		bool req_bl = rcv_ota_bl_is_request(flash_base);
		uint32_t req_target_base = req_bl ? RCV_OTA_BL_REGION_START :
#if RCV_OTA_USE_MCUBOOT
					   0u;
#else
					   (flash_base != 0u ? flash_base : RCV_OTA_FLASH_BASE);
#endif
		bool same_session = (image_size == rcv_ota.image_size &&
				     image_crc32 == rcv_ota.image_crc32 &&
				     total_packets == rcv_ota.total_packets &&
				     req_bl == rcv_ota.is_bootloader &&
				     req_target_base == rcv_ota.target_flash_base);
		if (same_session) {
			rcv_ota_arm_idle_timeout();
			LOG_WRN("RCV OTA BEGIN: duplicate BEGIN for active session (state=%d), sending status",
				rcv_ota.state);
			rcv_ota_send_status();
		} else {
			LOG_WRN("RCV OTA BEGIN: rejecting mismatched BEGIN while session active (state=%d)",
				rcv_ota.state);
			rcv_ota_send_status_detail(OTA_STATUS_ERROR, OTA_BEGIN_DETAIL_BUSY);
		}
		return;
	}

#if !CONFIG_RECEIVER_OTA_RAM_ENGINE
	/* Retire the old owner before even validation can change session state,
	 * and before resetting buffers or erasing MCUboot staging flash. */
	if (rcv_ota_stop_writer()) {
		rcv_ota_send_status();
		return;
	}
#endif

	LOG_INF("RCV OTA BEGIN: size=%u, crc32=0x%08X, packets=%u, proto=%u, board=%s, base=0x%X",
		image_size, image_crc32, total_packets, protocol_ver, board_target, flash_base);

	/* Validate protocol version */
	if (protocol_ver != OTA_PROTOCOL_VERSION) {
		LOG_ERR("RCV OTA: unsupported protocol version %u", protocol_ver);
		rcv_ota_refuse(OTA_STATUS_ERROR);
		return;
	}

	const char *my_board = RCV_BOARD_TARGET_STRING;
	if (rcv_ota_bl_is_request(flash_base)) {
		if (strncmp(board_target, my_board, OTA_BOARD_TARGET_MAX) != 0) {
			LOG_ERR("RCV OTA BL: board mismatch (got '%s', expected '%s')",
				board_target, my_board);
			rcv_ota_refuse(OTA_STATUS_BOARD_MISMATCH);
			return;
		}
		extern char _flash_used[];
		uint32_t bl_staging_base = 0;
		uint8_t bl_err = OTA_STATUS_ERROR;
		if (rcv_ota_bl_begin_preflight(image_size, RCV_OTA_FLASH_BASE,
					       RCV_OTA_FLASH_BASE + (uint32_t)(uintptr_t)_flash_used,
					       RCV_OTA_FLASH_END, &bl_staging_base, &bl_err) != 0) {
			rcv_ota_refuse(bl_err);
			return;
		}
		if (!rcv_ota_claim_workspace()) {
			return;
		}

		memset(&rcv_ota, 0, sizeof(rcv_ota));
		rcv_ota.image_size = image_size;
		rcv_ota.image_crc32 = image_crc32;
		rcv_ota.total_packets = total_packets;
		rcv_ota.staging_base = bl_staging_base;
		rcv_ota.page_buf_flash_addr = bl_staging_base;
		rcv_ota.target_flash_base = RCV_OTA_BL_REGION_START;
		rcv_ota.is_bootloader = true;
		rcv_ota.state = RCV_OTA_READY;

		LOG_INF("RCV OTA BL: staging at 0x%05X (%u bytes)", bl_staging_base, image_size);
#if !CONFIG_RECEIVER_OTA_RAM_ENGINE
		rcv_ota_start_writer();
#endif
		rcv_ota_arm_idle_timeout();
		rcv_ota_send_status();
		return;
	}

	/* Validate image size */
#if RCV_OTA_USE_MCUBOOT
	if (!boot_is_img_confirmed()) {
		LOG_ERR("RCV OTA: current MCUboot test image is not confirmed");
		rcv_ota_refuse(OTA_STATUS_ERROR);
		return;
	}
	const struct flash_area *secondary;
	int area_err = flash_area_open(PARTITION_ID(slot1_partition), &secondary);
	size_t image_offset = area_err ? 0 :
		boot_get_image_start_offset(PARTITION_ID(slot1_partition));
	ssize_t trailer_offset = area_err ? area_err :
		boot_get_area_trailer_status_offset(PARTITION_ID(slot1_partition));
	uint32_t mcuboot_capacity = trailer_offset < 0 || (size_t)trailer_offset <= image_offset ?
		0 : (uint32_t)trailer_offset - image_offset;
	if (area_err || trailer_offset < 0 || (size_t)trailer_offset <= image_offset ||
	    image_size == 0 || image_size > mcuboot_capacity) {
		if (!area_err) {
			flash_area_close(secondary);
		}
		LOG_ERR("RCV OTA: invalid MCUboot image size %u (capacity %d, err %d)",
			image_size, (int)mcuboot_capacity, area_err);
		rcv_ota_refuse(OTA_STATUS_SIZE_ERROR);
		return;
	}
#else
	if (image_size == 0 || image_size > RCV_OTA_MAX_IMAGE_SIZE) {
		LOG_ERR("RCV OTA: invalid image size %u (max %u)", image_size, RCV_OTA_MAX_IMAGE_SIZE);
		rcv_ota_refuse(OTA_STATUS_SIZE_ERROR);
		return;
	}
#endif

	/* Validate board target */
	if (strncmp(board_target, my_board, OTA_BOARD_TARGET_MAX) != 0) {
#if RCV_OTA_USE_MCUBOOT
		flash_area_close(secondary);
#endif
		LOG_ERR("RCV OTA: board mismatch (got '%s', expected '%s')", board_target, my_board);
		rcv_ota_refuse(OTA_STATUS_BOARD_MISMATCH);
		return;
	}

	/* Validate flash base — allow lower or equal base (e.g., SoftDevice → no-SD).
	 * Block higher base: target firmware expects SoftDevice not present. */
#if RCV_OTA_USE_MCUBOOT
	if (flash_base != 0) {
		flash_area_close(secondary);
		LOG_ERR("RCV OTA: MCUboot update image must use flash base 0");
		rcv_ota_refuse(OTA_STATUS_SIZE_ERROR);
		return;
	}
#else
	if (flash_base != 0 && flash_base < 0x1000) {
		LOG_ERR("RCV OTA: flash base 0x%X below MBR (minimum 0x1000)", flash_base);
		rcv_ota_refuse(OTA_STATUS_SIZE_ERROR);
		return;
	}
#endif
	if (flash_base != 0 && flash_base > RCV_OTA_FLASH_BASE) {
		LOG_ERR("RCV OTA: flash base 0x%X > running base 0x%X - "
			"target firmware requires SoftDevice not present",
			flash_base, RCV_OTA_FLASH_BASE);
		rcv_ota_refuse(OTA_STATUS_SIZE_ERROR);
		return;
	}
	if (flash_base != 0 && (flash_base + image_size) > RCV_OTA_FLASH_END) {
		LOG_ERR("RCV OTA: image at 0x%X + %u exceeds flash end 0x%X",
			flash_base, image_size, RCV_OTA_FLASH_END);
		rcv_ota_refuse(OTA_STATUS_SIZE_ERROR);
		return;
	}

#if CONFIG_RECEIVER_OTA_RAM_ENGINE
	/* Only returns when the session is refused before taking over. */
	rcv_ota_enter_ram_engine(image_size, image_crc32, flash_base);
	return;
#else
	/* Calculate staging area (page-aligned, at end of app partition) */
	uint32_t target_flash_base = RCV_OTA_USE_MCUBOOT ? 0 :
		(flash_base != 0 ? flash_base : RCV_OTA_FLASH_BASE);
#if RCV_OTA_USE_MCUBOOT
	uint32_t secondary_base = secondary->fa_off;
	uint32_t staging_base = secondary_base + image_offset;
	uint32_t secondary_size = secondary->fa_size;
	flash_area_close(secondary);
#else
	uint32_t aligned_size = ROUND_UP(image_size, RCV_OTA_FLASH_PAGE_SIZE);
	uint32_t staging_base = RCV_OTA_FLASH_END - aligned_size;

	/* Verify staging doesn't overlap running firmware (or final image region) */
	extern char _flash_used[];
	uint32_t current_app_size = (uint32_t)(uintptr_t)_flash_used;
	if (staging_base < RCV_OTA_FLASH_BASE + MAX(image_size, current_app_size)) {
		LOG_ERR("RCV OTA: image too large for staging (%u bytes, staging at 0x%05X)",
			image_size, staging_base);
		rcv_ota_refuse(OTA_STATUS_SIZE_ERROR);
		return;
	}

	/* The copier compares both ranges; the writer and copier also erase whole pages. */
	const uint32_t access = ACL_ACL_PERM_READ_Msk | ACL_ACL_PERM_WRITE_Msk;
	if (rcv_ota_range_acl_protected(target_flash_base, aligned_size, access) ||
	    rcv_ota_range_acl_protected(staging_base, aligned_size, access) ||
	    (RCV_OTA_NEEDS_BL_SETTINGS &&
	     rcv_ota_range_acl_protected(RCV_OTA_BOOTLOADER_SETTINGS_ADDR,
					RCV_OTA_FLASH_PAGE_SIZE, access))) {
		rcv_ota_refuse(OTA_STATUS_FLASH_ERROR);
		return;
	}
#endif

	if (!rcv_ota_claim_workspace()) {
		return;
	}

	/* Initialize state */
	memset(&rcv_ota, 0, sizeof(rcv_ota));
	rcv_ota.image_size = image_size;
	rcv_ota.image_crc32 = image_crc32;
	rcv_ota.total_packets = total_packets;
	rcv_ota.staging_base = staging_base;
	rcv_ota.page_buf_flash_addr = staging_base;
	rcv_ota.target_flash_base = target_flash_base;
	rcv_ota.state = RCV_OTA_READY;

#if !RCV_OTA_USE_MCUBOOT
	if (rcv_ota.target_flash_base != RCV_OTA_FLASH_BASE) {
		LOG_WRN("RCV OTA: Cross-base update: running at 0x%X, target at 0x%X",
			RCV_OTA_FLASH_BASE, rcv_ota.target_flash_base);
	}
#endif

#if RCV_OTA_USE_MCUBOOT
	int erase_err = flash_flatten(flash_dev, secondary_base, secondary_size);
	if (erase_err) {
		LOG_ERR("RCV OTA: failed to erase MCUboot secondary slot: %d", erase_err);
		rcv_ota_refuse(OTA_STATUS_FLASH_ERROR);
		return;
	}
	LOG_INF("RCV OTA: MCUboot update image at 0x%05X", staging_base);
#else
	LOG_INF("RCV OTA: staging at 0x%05X (%u pages)",
		staging_base, aligned_size / RCV_OTA_FLASH_PAGE_SIZE);
#endif

	/* Start background flash writer thread */
	rcv_ota_start_writer();
	rcv_ota_arm_idle_timeout();

	rcv_ota_send_status();
#endif /* CONFIG_RECEIVER_OTA_RAM_ENGINE */
}

#if !CONFIG_RECEIVER_OTA_RAM_ENGINE
/* ── DATA ────────────────────────────────────────────────────────── */

static void rcv_ota_handle_data(const uint8_t *data, size_t len)
{
	if (rcv_ota.state != RCV_OTA_READY && rcv_ota.state != RCV_OTA_RECEIVING) {
		return;
	}

	/* Check for background writer errors */
	if (atomic_get(&writer_error)) {
		rcv_ota.state = RCV_OTA_ERROR;
		rcv_ota.error_code = OTA_STATUS_FLASH_ERROR;
		rcv_ota_send_status();
		return;
	}

	if (len < 4) {
		return;
	}

	uint16_t seq = sys_get_be16(&data[2]);

	/* Calculate expected payload for this seq */
	uint32_t offset = (uint32_t)seq * OTA_DATA_MAX_PAYLOAD;
	if (offset >= rcv_ota.image_size) {
		LOG_WRN("RCV OTA: seq %u beyond image end", seq);
		return;
	}
	size_t payload_len = MIN(OTA_DATA_MAX_PAYLOAD, rcv_ota.image_size - offset);

	/* Sequence check */
	if (seq != rcv_ota.next_expected_seq) {
		if (seq < rcv_ota.next_expected_seq) {
			/* Duplicate, ignore */
			return;
		}
		LOG_WRN("RCV OTA: seq gap (expected %u, got %u)", rcv_ota.next_expected_seq, seq);
		rcv_ota.state = RCV_OTA_ERROR;
		rcv_ota.error_code = OTA_STATUS_SEQ_ERROR;
		rcv_ota_send_status();
		return;
	}
	if (len - 4 < payload_len) {
		return;
	}

	rcv_ota.state = RCV_OTA_RECEIVING;
	rcv_ota_arm_idle_timeout();

	/* Accumulate data into page buffer */
	const uint8_t *payload = &data[4];
	if (rcv_ota.bytes_written == 0 && payload_len >= sizeof(uint32_t)) {
		bool mcuboot_image = sys_get_le32(payload) == 0x96F3B83D;
#if RCV_OTA_USE_MCUBOOT
		if (!mcuboot_image) {
			LOG_ERR("RCV OTA: MCUboot update image header is missing");
			rcv_ota.state = RCV_OTA_ERROR;
			rcv_ota.error_code = OTA_STATUS_VERIFY_FAIL;
			rcv_ota_send_status();
			return;
		}
#else
		if (mcuboot_image) {
			LOG_ERR("RCV OTA: MCUboot image is incompatible with this bootloader");
			rcv_ota.state = RCV_OTA_ERROR;
			rcv_ota.error_code = OTA_STATUS_VERIFY_FAIL;
			rcv_ota_send_status();
			return;
		}
#endif
	}
	size_t copied = 0;

	while (copied < payload_len) {
		size_t space = RCV_OTA_FLASH_PAGE_SIZE - rcv_ota.page_buf_offset;
		size_t chunk = MIN(space, payload_len - copied);
		uint8_t slot = rcv_ota.next_write_slot;

		if (rcv_ota.page_buf_offset == 0 &&
		    k_sem_take(slot_sems[slot], K_MSEC(5000)) != 0) {
			LOG_ERR("RCV OTA: slot %u busy (timeout)", slot);
			rcv_ota.state = RCV_OTA_ERROR;
			rcv_ota.error_code = OTA_STATUS_FLASH_ERROR;
			rcv_ota_send_status();
			return;
		}

		memcpy(&ota_workspace.pages[slot].data[rcv_ota.page_buf_offset], &payload[copied], chunk);
		rcv_ota.page_buf_offset += chunk;
		copied += chunk;

		/* Flush full page to staging flash */
		if (rcv_ota.page_buf_offset >= RCV_OTA_FLASH_PAGE_SIZE) {
			int err = rcv_ota_flush_page_buf();
			if (err) {
				rcv_ota.state = RCV_OTA_ERROR;
				rcv_ota.error_code = OTA_STATUS_FLASH_ERROR;
				rcv_ota_send_status();
				return;
			}
		}
	}

	rcv_ota.bytes_written += payload_len;
	rcv_ota.next_expected_seq = seq + 1;

	/* Periodic status (every 20ms during receiving) */
	int64_t now = k_uptime_get();
	if (now - rcv_ota.last_status_time >= 20) {
		rcv_ota_send_status();
	}
}

/* ── VERIFY ──────────────────────────────────────────────────────── */

static void rcv_ota_handle_verify(void)
{
	if (rcv_ota.state != RCV_OTA_RECEIVING && rcv_ota.state != RCV_OTA_READY) {
		rcv_ota_send_status();
		return;
	}
	if (rcv_ota.bytes_written != rcv_ota.image_size) {
		LOG_ERR("RCV OTA: image incomplete (%u/%u bytes)",
			rcv_ota.bytes_written, rcv_ota.image_size);
		rcv_ota.state = RCV_OTA_ERROR;
		rcv_ota.error_code = OTA_STATUS_SEQ_ERROR;
		rcv_ota_send_status();
		return;
	}

	LOG_INF("RCV OTA: verify requested");
	rcv_ota.state = RCV_OTA_VERIFYING;
	rcv_ota_arm_idle_timeout();

	/* Flush remaining data in page buffer */
	if (rcv_ota.page_buf_offset > 0) {
		int err = rcv_ota_flush_page_buf();
		if (err) {
			rcv_ota.state = RCV_OTA_ERROR;
			rcv_ota.error_code = OTA_STATUS_FLASH_ERROR;
			rcv_ota_send_status();
			return;
		}
	}

	/* Submit verify command to writer thread (processed after all pages) */
	uint8_t cmd = WRITER_CMD_VERIFY;
	if (k_msgq_put(&page_write_msgq, &cmd, K_MSEC(5000)) != 0) {
		rcv_ota.state = RCV_OTA_ERROR;
		rcv_ota.error_code = OTA_STATUS_ERROR;
		rcv_ota_send_status();
	}
	/* Writer thread will send STATUS when done */
}

/* ── ACTIVATE ────────────────────────────────────────────────────── */

static void rcv_ota_handle_activate(void)
{
	if (rcv_ota.state != RCV_OTA_VERIFIED) {
		LOG_ERR("RCV OTA: cannot activate without verify OK");
		rcv_ota_send_status();
		return;
	}

	LOG_WRN("RCV OTA: activate requested");
	rcv_ota.state = RCV_OTA_ACTIVATE_PENDING;
	rcv_ota_arm_idle_timeout();

	/* Submit activate command to writer thread */
	uint8_t cmd = WRITER_CMD_ACTIVATE;
	if (k_msgq_put(&page_write_msgq, &cmd, K_MSEC(5000)) != 0) {
		rcv_ota.state = RCV_OTA_ERROR;
		rcv_ota.error_code = OTA_STATUS_ERROR;
		rcv_ota_send_status();
	}
	/* Writer thread will activate the verified image and reset. */
}

#endif

static void rcv_ota_handle_abort(void)
{
	if (rcv_ota.is_bootloader && rcv_ota.state == RCV_OTA_ACTIVATING) {
		LOG_WRN("RCV OTA BL: ignoring ABORT during activation");
		rcv_ota_send_status();
		return;
	}
	LOG_INF("RCV OTA: session aborted");
#if !CONFIG_RECEIVER_OTA_RAM_ENGINE
	if (rcv_ota_stop_writer()) {
		rcv_ota_send_status();
		return;
	}
#endif
	rcv_ota_finish();
}

#if !CONFIG_RECEIVER_OTA_RAM_ENGINE

/* ── Flash helpers ───────────────────────────────────────────────── */

/* Writer thread: dequeues page write requests and commands, performs flash ops */
static void rcv_ota_writer_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1); ARG_UNUSED(p2); ARG_UNUSED(p3);

	while (!atomic_get(&writer_stop_requested)) {
		uint8_t cmd;
		int ret = k_msgq_get(&page_write_msgq, &cmd, K_FOREVER);
		if (ret != 0 || atomic_get(&writer_stop_requested)) {
			break;
		}

		if (cmd == WRITER_CMD_SHUTDOWN) {
			break;
		}

		if (cmd == WRITER_CMD_VERIFY) {
			rcv_ota_do_verify();
			continue;
		}

		if (cmd == WRITER_CMD_ACTIVATE) {
			rcv_ota_do_activate();
			/* Activation errors can return; the creator must still join us. */
			break;
		}

		/* cmd = 0 or 1 → page write slot */
		if (cmd > 1) {
			LOG_ERR("RCV OTA writer: unknown cmd %u", cmd);
			continue;
		}

		struct page_write_req *req = &ota_workspace.pages[cmd];
		uint32_t addr = req->addr;
		int err;

#if !RCV_OTA_USE_MCUBOOT
		err = flash_erase(flash_dev, addr, RCV_OTA_FLASH_PAGE_SIZE);
		if (err) {
			LOG_ERR("RCV OTA: flash erase failed at 0x%05X (err %d)", addr, err);
			atomic_set(&writer_error, 1);
			k_sem_give(slot_sems[cmd]);
			continue;
		}
#endif

		/* Write data */
		err = flash_write(flash_dev, addr, req->data, req->len);
		if (err) {
			LOG_ERR("RCV OTA: flash write failed at 0x%05X (err %d)", addr, err);
			atomic_set(&writer_error, 1);
			k_sem_give(slot_sems[cmd]);
			continue;
		}

		LOG_DBG("RCV OTA: wrote %u bytes to flash 0x%05X", req->len, addr);

		/* Release slot only after the final access to its request. */
		k_sem_give(slot_sems[cmd]);
	}
}

static void rcv_ota_start_writer(void)
{
	/* BEGIN has already joined the old thread before changing its session. */
	__ASSERT_NO_MSG(!writer_created);
	atomic_clear(&writer_error);
	atomic_clear(&writer_stop_requested);
	k_msgq_purge(&page_write_msgq);
	/* Reset slot semaphores to available */
	k_sem_reset(&slot_sem_0);
	k_sem_give(&slot_sem_0);
	k_sem_reset(&slot_sem_1);
	k_sem_give(&slot_sem_1);

	writer_created = true;
	k_thread_create(&rcv_ota_writer_thread, rcv_ota_writer_stack,
			RCV_OTA_WRITER_STACK_SIZE,
			rcv_ota_writer_fn, NULL, NULL, NULL,
			RCV_OTA_WRITER_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&rcv_ota_writer_thread, "ota_writer");
}

static int rcv_ota_stop_writer(void)
{
	if (!writer_created) {
		return 0;
	}

	atomic_set(&writer_stop_requested, 1);
	/* Wake an idle writer. A full queue already guarantees a wakeup. An
	 * admitted flash operation finishes normally before the thread exits. */
	uint8_t cmd = WRITER_CMD_SHUTDOWN;
	k_msgq_put(&page_write_msgq, &cmd, K_NO_WAIT);
	int err = k_thread_join(&rcv_ota_writer_thread, K_MSEC(5000));
	if (err) {
		LOG_ERR("RCV OTA: writer stop failed (%d); session retained", err);
		rcv_ota_cancel_idle_timeout();
		return err;
	}

	/* An unsubmitted page remains producer-owned until the writer is joined. */
	if (rcv_ota.page_buf_offset > 0) {
		k_sem_give(slot_sems[rcv_ota.next_write_slot]);
		rcv_ota.page_buf_offset = 0;
	}

	writer_created = false;
	atomic_clear(&writer_stop_requested);
	return 0;
}

/*
 * CRC32 verification — runs in writer thread context (not on system workqueue).
 * This avoids blocking USB while reading entire staging area.
 */
static void rcv_ota_do_verify(void)
{
	LOG_INF("RCV OTA: verifying CRC32...");

	if (atomic_get(&writer_error)) {
		LOG_ERR("RCV OTA: flash writer had errors, skipping verify");
		rcv_ota.error_code = OTA_STATUS_FLASH_ERROR;
		rcv_ota.state = RCV_OTA_ERROR;
		rcv_ota_send_status();
		return;
	}

	/* Both checksums cover the same staged image bytes. */
	uint32_t crc = 0;
#if RCV_OTA_NEEDS_BL_SETTINGS
	uint16_t crc16 = 0xFFFF;
#endif
	uint8_t buf[256];
	uint32_t addr = rcv_ota.staging_base;
	uint32_t remaining = rcv_ota.image_size;

	while (remaining > 0) {
		size_t chunk = MIN(remaining, sizeof(buf));
		int err = flash_read(flash_dev, addr, buf, chunk);
		if (err) {
			LOG_ERR("RCV OTA: flash read error at 0x%05X: %d", addr, err);
			rcv_ota.error_code = OTA_STATUS_FLASH_ERROR;
			rcv_ota.state = RCV_OTA_ERROR;
			rcv_ota_send_status();
			return;
		}
		crc = crc32_ieee_update(crc, buf, chunk);
#if RCV_OTA_NEEDS_BL_SETTINGS
		/* Nordic SDK CRC-16 used by the nRF5 and Adafruit UF2 bootloaders. */
		for (size_t i = 0; i < chunk; i++) {
			crc16 = (uint8_t)(crc16 >> 8) | (crc16 << 8);
			crc16 ^= buf[i];
			crc16 ^= (uint8_t)(crc16 & 0xFF) >> 4;
			crc16 ^= (crc16 << 8) << 4;
			crc16 ^= ((crc16 & 0xFF) << 4) << 1;
		}
#endif
		addr += chunk;
		remaining -= chunk;
	}

	if (crc != rcv_ota.image_crc32) {
		LOG_ERR("RCV OTA: CRC32 mismatch (got 0x%08X, expected 0x%08X)",
			crc, rcv_ota.image_crc32);
		rcv_ota.error_code = OTA_STATUS_VERIFY_FAIL;
		rcv_ota.state = RCV_OTA_ERROR;
		rcv_ota_send_status();
		return;
	}

	if (rcv_ota.is_bootloader) {
		uint8_t bl_err = OTA_STATUS_VERIFY_FAIL;
		if (rcv_ota_bl_verify_staged(rcv_ota.staging_base, rcv_ota.image_size,
					     RCV_BOARD_TARGET_STRING, &bl_err) != 0) {
			LOG_ERR("RCV OTA BL: staged bootloader verify failed (status 0x%02X)",
				bl_err);
			rcv_ota.error_code = bl_err;
			rcv_ota.state = RCV_OTA_ERROR;
			rcv_ota_send_status();
			return;
		}
		LOG_INF("RCV OTA BL: staged bootloader verified OK");
		rcv_ota.state = RCV_OTA_VERIFIED;
		rcv_ota_send_status();
		return;
	}

#if RCV_OTA_NEEDS_BL_SETTINGS
	prepared_app_crc16 = crc16;
	LOG_INF("RCV OTA: bootloader app CRC16=0x%04X", crc16);
#endif

	LOG_INF("RCV OTA: CRC32 verified OK");
	rcv_ota.state = RCV_OTA_VERIFIED;
	rcv_ota_send_status();
}

/*
 * Activation — runs in writer thread context.
 * Requests an MCUboot upgrade or calls the RAM copier (never returns).
 */
static void rcv_ota_do_activate(void)
{
	if (rcv_ota.is_bootloader) {
		uint8_t bl_err = OTA_STATUS_ERROR;
		if (!rcv_ota_bl_activate_preflight(rcv_ota.staging_base, &bl_err)) {
			rcv_ota.error_code = bl_err;
			rcv_ota.state = RCV_OTA_ERROR;
			rcv_ota_send_status();
			return;
		}
		if (atomic_get(&writer_stop_requested)) {
			return;
		}
		LOG_WRN("RCV OTA BL: activating bootloader from staging 0x%05X",
			rcv_ota.staging_base);
		rcv_ota.state = RCV_OTA_ACTIVATING;
		rcv_ota_send_status();
		k_msleep(300);
		rcv_ota_bl_activate_and_reset(rcv_ota.staging_base);
		return;
	}
#if RCV_OTA_NEEDS_BL_SETTINGS
	/* VERIFY drains all queued DATA writes before this slot is reused. */
	uint32_t *settings = ota_workspace.pages[0].words;
	int err = flash_read(flash_dev, RCV_OTA_BOOTLOADER_SETTINGS_ADDR,
			     settings, RCV_OTA_SETTINGS_WORDS * sizeof(*settings));
	if (err) {
		LOG_ERR("RCV OTA: failed to read bootloader settings page: %d", err);
		rcv_ota.error_code = OTA_STATUS_FLASH_ERROR;
		rcv_ota.state = RCV_OTA_ERROR;
		rcv_ota_send_status();
		return;
	}

	settings[0] = RCV_OTA_BANK_VALID_APP | ((uint32_t)prepared_app_crc16 << 16);
	settings[1] = (settings[1] & 0xFFFF0000u) | RCV_OTA_BANK_INVALID_APP;
	settings[2] = rcv_ota.image_size;
#endif

	LOG_WRN("RCV OTA: activating new firmware...");
	rcv_ota.state = RCV_OTA_ACTIVATING;
	rcv_ota_send_status();

#if RCV_OTA_USE_MCUBOOT
	int err = boot_request_upgrade(BOOT_UPGRADE_TEST);
	if (err) {
		LOG_ERR("RCV OTA: failed to request MCUboot test upgrade: %d", err);
		rcv_ota.error_code = OTA_STATUS_FLASH_ERROR;
		rcv_ota.state = RCV_OTA_ERROR;
		rcv_ota_send_status();
		return;
	}
	rcv_ota.state = RCV_OTA_COMPLETE;
	rcv_ota_send_status();
	k_msleep(100);
	sys_reboot(SYS_REBOOT_COLD);
#elif !defined(CONFIG_BOOTLOADER_MCUBOOT)
	LOG_WRN("RCV OTA: Copying %u bytes from staging 0x%05X to final 0x%05X",
		rcv_ota.image_size, rcv_ota.staging_base, rcv_ota.target_flash_base);
	k_msleep(300); /* Let status + log flush. */

#if RCV_OTA_NEEDS_BL_SETTINGS
	rcv_ota_flash_copy_and_reset(rcv_ota.staging_base, rcv_ota.target_flash_base,
				     rcv_ota.image_size, RCV_OTA_BOOTLOADER_SETTINGS_ADDR,
				     settings);
#else
	rcv_ota_flash_copy_and_reset(rcv_ota.staging_base, rcv_ota.target_flash_base,
				     rcv_ota.image_size, 0, NULL);
#endif
#endif
}

static int rcv_ota_flush_page_buf(void)
{
	if (atomic_get(&writer_error)) {
		return -EIO;
	}

	/* The producer already owns this slot while the page is nonempty. */
	uint8_t slot = rcv_ota.next_write_slot;
	struct page_write_req *req = &ota_workspace.pages[slot];

	/* Fill remainder with 0xFF */
	if (rcv_ota.page_buf_offset < RCV_OTA_FLASH_PAGE_SIZE) {
		memset(&req->data[rcv_ota.page_buf_offset], 0xFF,
		       RCV_OTA_FLASH_PAGE_SIZE - rcv_ota.page_buf_offset);
	}
	req->addr = rcv_ota.page_buf_flash_addr;
	req->len = rcv_ota.is_bootloader ?
		ROUND_UP(rcv_ota.page_buf_offset, 4u) : rcv_ota.page_buf_offset;

	/* Successful submission transfers ownership to the writer. */
	int ret = k_msgq_put(&page_write_msgq, &slot, K_MSEC(5000));
	if (ret != 0) {
		LOG_ERR("RCV OTA: page write queue full (timeout)");
		/* The producer retains the unsubmitted page until retirement. */
		return -ENOSPC;
	}

	rcv_ota.next_write_slot = 1 - slot;
	rcv_ota.page_buf_flash_addr += RCV_OTA_FLASH_PAGE_SIZE;
	rcv_ota.page_buf_offset = 0;

	return 0;
}
#endif /* !CONFIG_RECEIVER_OTA_RAM_ENGINE */

#if CONFIG_RECEIVER_OTA_RAM_ENGINE
/* ── In-place RAM engine ─────────────────────────────────────────── */

static bool rcv_ota_find_hid_endpoints(uint8_t *in_ep_out, uint8_t *out_ep_out)
{
	const struct device *hid = DEVICE_DT_GET(DT_NODELABEL(hid_dev_0));

	if (!device_is_ready(hid)) {
		return false;
	}

	uint8_t in_ep = 0;
	uint8_t out_ep = 0;
	uint32_t ep_active = 0;
	bool found = false;

	STRUCT_SECTION_FOREACH_ALTERNATE(usbd_class_fs, usbd_class_node, c_nd) {
		if (c_nd->c_data == NULL || usbd_class_get_private(c_nd->c_data) != hid) {
			continue;
		}
		if (c_nd->c_data->api == NULL || c_nd->c_data->api->get_desc == NULL) {
			return false;
		}
		const struct usb_desc_header *const *dhp =
			c_nd->c_data->api->get_desc(c_nd->c_data, USBD_SPEED_FS);

		if (dhp == NULL) {
			return false;
		}
		ep_active = c_nd->ep_active;
		for (; *dhp != NULL; dhp++) {
			if ((*dhp)->bDescriptorType != USB_DESC_ENDPOINT ||
			    (*dhp)->bLength < sizeof(struct usb_ep_descriptor)) {
				continue;
			}
			const struct usb_ep_descriptor *ep =
				(const struct usb_ep_descriptor *)(*dhp);
			uint8_t addr = ep->bEndpointAddress;
			uint8_t idx = USB_EP_GET_IDX(addr);

			if (idx == 0u || idx > 7u) {
				return false;
			}
			if (USB_EP_DIR_IS_IN(addr)) {
				if (in_ep != 0u) {
					return false;
				}
				in_ep = idx;
			} else {
				if (out_ep != 0u) {
					return false;
				}
				out_ep = idx;
			}
		}
		found = true;
		break;
	}

	if (!found || in_ep == 0u || out_ep == 0u) {
		return false;
	}
	if (!(ep_active & BIT(in_ep + 16U)) || !(ep_active & BIT(out_ep))) {
		return false;
	}
	if (!(NRF_USBD->EPINEN & BIT(in_ep)) || !(NRF_USBD->EPOUTEN & BIT(out_ep)) ||
	    NRF_USBD->HALTED.EPIN[in_ep] || NRF_USBD->HALTED.EPOUT[out_ep] ||
	    !NRF_USBD->USBPULLUP || NRF_USBD->USBADDR == 0u) {
		return false;
	}

	*in_ep_out = in_ep;
	*out_ep_out = out_ep;
	return true;
}

static void rcv_ota_flush_logs(void)
{
#ifdef CONFIG_LOG_MODE_DEFERRED
	/* CONFIG_LOG_PROCESS_THREAD_SLEEP_MS is 100 ms; explicitly wake the
	 * log thread and give it a bounded window to drain before takeover. */
	log_thread_trigger();
	for (int i = 0; i < 30 && log_buffered_cnt() > 0u; i++) {
		k_msleep(5);
	}
#endif
	k_msleep(20);
}

static void rcv_ota_enter_ram_engine(uint32_t image_size, uint32_t image_crc32,
				     uint32_t flash_base)
{
	if (image_size < 0x20u) {
		LOG_ERR("RCV OTA: image too small (%u bytes)", image_size);
		rcv_ota_refuse(OTA_STATUS_SIZE_ERROR);
		return;
	}
	if (flash_base != 0u && flash_base != RCV_OTA_FLASH_BASE) {
		LOG_ERR("RCV OTA: in-place update needs the running base 0x%X",
			RCV_OTA_FLASH_BASE);
		rcv_ota_refuse(OTA_STATUS_SIZE_ERROR);
		return;
	}

	uint32_t aligned_size = ROUND_UP(image_size, RCV_OTA_FLASH_PAGE_SIZE);

	if (aligned_size > RCV_OTA_FLASH_END - RCV_OTA_FLASH_BASE) {
		LOG_ERR("RCV OTA: aligned image size %u exceeds app partition", aligned_size);
		rcv_ota_refuse(OTA_STATUS_SIZE_ERROR);
		return;
	}
	if (rcv_ota_range_acl_protected(RCV_OTA_FLASH_BASE, aligned_size, ACL_ACL_PERM_WRITE_Msk) ||
	    rcv_ota_range_acl_protected(RCV_OTA_BOOTLOADER_SETTINGS_ADDR,
					RCV_OTA_FLASH_PAGE_SIZE,
					ACL_ACL_PERM_READ_Msk | ACL_ACL_PERM_WRITE_Msk)) {
		rcv_ota_refuse(OTA_STATUS_FLASH_ERROR);
		return;
	}

	uint8_t in_ep = 0;
	uint8_t out_ep = 0;

	if (!rcv_ota_find_hid_endpoints(&in_ep, &out_ep)) {
		LOG_ERR("RCV OTA: HID endpoints not active or not recognized");
		rcv_ota_refuse(OTA_STATUS_ERROR);
		return;
	}
	if (!rcv_ota_claim_workspace()) {
		return;
	}

	uint32_t sram_base = DT_REG_ADDR(DT_CHOSEN(zephyr_sram));
	uint32_t sram_end = sram_base + DT_REG_SIZE(DT_CHOSEN(zephyr_sram));

	struct rcv_ota_ram_params params = {
		.image_size = image_size,
		.image_crc32 = image_crc32,
		.flash_base = RCV_OTA_FLASH_BASE,
		.flash_end = RCV_OTA_FLASH_END,
		.sram_base = sram_base,
		.sram_end = sram_end,
		.settings_addr = RCV_OTA_BOOTLOADER_SETTINGS_ADDR,
		.in_ep = in_ep,
		.out_ep = out_ep,
		.errata_199 = nrf52_errata_199(),
	};

	LOG_WRN("RCV OTA: in-place RAM engine, %u bytes, EP in %u out %u",
		image_size, params.in_ep, params.out_ep);
	rcv_ota_flush_logs();

	if (!rcv_ota_ram_engine_run(&params)) {
		LOG_ERR("RCV OTA: RAM engine refused launch parameters");
		rcv_ota_refuse(OTA_STATUS_ERROR);
	}
}

/* ── Synchronous bootloader staging (RAM-engine boards) ──────────── */

static int rcv_ota_bl_sync_flush_page(void)
{
	if (rcv_ota.page_buf_offset == 0) {
		return 0;
	}

	uint8_t *buf = ota_workspace.bl_page.data;
	uint32_t addr = rcv_ota.page_buf_flash_addr;

	if (rcv_ota.page_buf_offset < RCV_OTA_FLASH_PAGE_SIZE) {
		memset(&buf[rcv_ota.page_buf_offset], 0xFF,
		       RCV_OTA_FLASH_PAGE_SIZE - rcv_ota.page_buf_offset);
	}

	int err = flash_erase(flash_dev, addr, RCV_OTA_FLASH_PAGE_SIZE);
	if (err) {
		LOG_ERR("RCV OTA BL: flash erase failed at 0x%05X (%d)", addr, err);
		return err;
	}

	uint32_t write_len = ROUND_UP(rcv_ota.page_buf_offset, 4u);
	err = flash_write(flash_dev, addr, buf, write_len);
	if (err) {
		LOG_ERR("RCV OTA BL: flash write failed at 0x%05X (%d)", addr, err);
		return err;
	}

	rcv_ota.page_buf_flash_addr += RCV_OTA_FLASH_PAGE_SIZE;
	rcv_ota.page_buf_offset = 0;
	return 0;
}

static void rcv_ota_bl_sync_data(const uint8_t *data, size_t len)
{
	if (rcv_ota.state != RCV_OTA_READY && rcv_ota.state != RCV_OTA_RECEIVING) {
		return;
	}
	if (len < 4) {
		return;
	}

	uint16_t seq = sys_get_be16(&data[2]);
	uint32_t offset = (uint32_t)seq * OTA_DATA_MAX_PAYLOAD;
	if (offset >= rcv_ota.image_size) {
		LOG_WRN("RCV OTA BL: seq %u beyond image end", seq);
		return;
	}
	size_t payload_len = MIN(OTA_DATA_MAX_PAYLOAD, rcv_ota.image_size - offset);

	if (seq != rcv_ota.next_expected_seq) {
		if (seq < rcv_ota.next_expected_seq) {
			return;
		}
		LOG_WRN("RCV OTA BL: seq gap (expected %u, got %u)",
			rcv_ota.next_expected_seq, seq);
		rcv_ota.state = RCV_OTA_ERROR;
		rcv_ota.error_code = OTA_STATUS_SEQ_ERROR;
		rcv_ota_send_status();
		return;
	}
	if (len - 4 < payload_len) {
		return;
	}

	rcv_ota.state = RCV_OTA_RECEIVING;
	rcv_ota_arm_idle_timeout();

	const uint8_t *payload = &data[4];
	if (rcv_ota.bytes_written == 0 && payload_len >= sizeof(uint32_t) &&
	    sys_get_le32(payload) == 0x96F3B83D) {
		LOG_ERR("RCV OTA BL: MCUboot image is incompatible");
		rcv_ota.state = RCV_OTA_ERROR;
		rcv_ota.error_code = OTA_STATUS_VERIFY_FAIL;
		rcv_ota_send_status();
		return;
	}

	size_t copied = 0;
	while (copied < payload_len) {
		size_t space = RCV_OTA_FLASH_PAGE_SIZE - rcv_ota.page_buf_offset;
		size_t chunk = MIN(space, payload_len - copied);

		memcpy(&ota_workspace.bl_page.data[rcv_ota.page_buf_offset],
		       &payload[copied], chunk);
		rcv_ota.page_buf_offset += chunk;
		copied += chunk;

		if (rcv_ota.page_buf_offset >= RCV_OTA_FLASH_PAGE_SIZE) {
			if (rcv_ota_bl_sync_flush_page() != 0) {
				rcv_ota.state = RCV_OTA_ERROR;
				rcv_ota.error_code = OTA_STATUS_FLASH_ERROR;
				rcv_ota_send_status();
				return;
			}
		}
	}

	rcv_ota.bytes_written += payload_len;
	rcv_ota.next_expected_seq = seq + 1;

	int64_t now = k_uptime_get();
	if (now - rcv_ota.last_status_time >= 20) {
		rcv_ota_send_status();
	}
}

static void rcv_ota_bl_sync_verify(void)
{
	if (rcv_ota.state != RCV_OTA_RECEIVING && rcv_ota.state != RCV_OTA_READY) {
		rcv_ota_send_status();
		return;
	}
	if (rcv_ota.bytes_written != rcv_ota.image_size) {
		LOG_ERR("RCV OTA BL: image incomplete (%u/%u bytes)",
			rcv_ota.bytes_written, rcv_ota.image_size);
		rcv_ota.state = RCV_OTA_ERROR;
		rcv_ota.error_code = OTA_STATUS_SEQ_ERROR;
		rcv_ota_send_status();
		return;
	}

	rcv_ota.state = RCV_OTA_VERIFYING;
	rcv_ota_arm_idle_timeout();
	if (rcv_ota.page_buf_offset > 0 && rcv_ota_bl_sync_flush_page() != 0) {
		rcv_ota.state = RCV_OTA_ERROR;
		rcv_ota.error_code = OTA_STATUS_FLASH_ERROR;
		rcv_ota_send_status();
		return;
	}

	uint32_t crc = 0;
	uint8_t buf[256];
	uint32_t addr = rcv_ota.staging_base;
	uint32_t remaining = rcv_ota.image_size;

	while (remaining > 0) {
		size_t chunk = MIN(remaining, sizeof(buf));
		if (flash_read(flash_dev, addr, buf, chunk) != 0) {
			LOG_ERR("RCV OTA BL: flash read error at 0x%05X", addr);
			rcv_ota.state = RCV_OTA_ERROR;
			rcv_ota.error_code = OTA_STATUS_FLASH_ERROR;
			rcv_ota_send_status();
			return;
		}
		crc = crc32_ieee_update(crc, buf, chunk);
		addr += chunk;
		remaining -= chunk;
	}

	if (crc != rcv_ota.image_crc32) {
		LOG_ERR("RCV OTA BL: CRC32 mismatch (got 0x%08X, expected 0x%08X)",
			crc, rcv_ota.image_crc32);
		rcv_ota.state = RCV_OTA_ERROR;
		rcv_ota.error_code = OTA_STATUS_VERIFY_FAIL;
		rcv_ota_send_status();
		return;
	}

	uint8_t bl_err = OTA_STATUS_VERIFY_FAIL;
	if (rcv_ota_bl_verify_staged(rcv_ota.staging_base, rcv_ota.image_size,
				     RCV_BOARD_TARGET_STRING, &bl_err) != 0) {
		LOG_ERR("RCV OTA BL: staged bootloader verify failed (status 0x%02X)", bl_err);
		rcv_ota.state = RCV_OTA_ERROR;
		rcv_ota.error_code = bl_err;
		rcv_ota_send_status();
		return;
	}

	LOG_INF("RCV OTA BL: staged bootloader verified OK");
	rcv_ota.state = RCV_OTA_VERIFIED;
	rcv_ota_send_status();
}

static void rcv_ota_bl_sync_activate(void)
{
	if (rcv_ota.state != RCV_OTA_VERIFIED) {
		LOG_ERR("RCV OTA BL: cannot activate without verify OK");
		rcv_ota_send_status();
		return;
	}

	uint8_t bl_err = OTA_STATUS_ERROR;
	if (!rcv_ota_bl_activate_preflight(rcv_ota.staging_base, &bl_err)) {
		rcv_ota.state = RCV_OTA_ERROR;
		rcv_ota.error_code = bl_err;
		rcv_ota_send_status();
		return;
	}

	LOG_WRN("RCV OTA BL: activating bootloader from staging 0x%05X", rcv_ota.staging_base);
	rcv_ota_cancel_idle_timeout();
	rcv_ota.state = RCV_OTA_ACTIVATING;
	rcv_ota_send_status();
	rcv_ota_flush_logs();
	k_msleep(300);
	rcv_ota_bl_activate_and_reset(rcv_ota.staging_base);
}
#endif
