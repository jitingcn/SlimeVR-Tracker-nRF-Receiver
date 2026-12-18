#include "globals.h"
#include "connection/esb.h"
#include "system/led.h"
#include "system/status.h"

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/kvss/nvs.h>
#include <hal/nrf_gpio.h>
#include <hal/nrf_power.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>
#include <zephyr/fatal.h>
#include <zephyr/logging/log_ctrl.h>
#if defined(CONFIG_BOOTLOADER_MCUBOOT)
#include <zephyr/retention/bootmode.h>
#endif

#include "system.h"

static struct nvs_fs fs;

#define NVS_PARTITION storage_partition
#define NVS_PARTITION_DEVICE PARTITION_DEVICE(NVS_PARTITION)
#define NVS_PARTITION_OFFSET PARTITION_OFFSET(NVS_PARTITION)

LOG_MODULE_REGISTER(system, LOG_LEVEL_INF);

// Button support
#if DT_NODE_HAS_PROP(DT_ALIAS(sw0), gpios)
#define BUTTON_EXISTS true
static const struct gpio_dt_spec button0 = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);
#define BUTTON_SEQUENCE_MS 1000
#define BUTTON_BLINK_MS 1000
#define BUTTON_DFU_MS 10000
static K_SEM_DEFINE(button_wake_sem, 0, 1);
/* The GPIO IRQ records releases even while the button thread scans for trackers. */
static int64_t press_time = 0;
static struct button_release {
	int64_t at;
	int64_t duration;
} button_releases[8];
static uint8_t button_release_head, button_release_count;
static bool button_releases_lost;
static int64_t button_dropped_at;
bool button_held_from_init;
static void button_thread(void);
/* Equal with the LED worker; below ESB. */
K_THREAD_DEFINE(button_thread_id, 2048, button_thread, NULL, NULL, NULL, BUTTON_THREAD_PRIORITY, 0, 0);
#else
#define BUTTON_EXISTS false
#pragma message "Button GPIO does not exist"
#endif

#define ADAFRUIT_DFU_MAGIC_UF2_RESET 0x57
#define ADAFRUIT_DFU_MAGIC_OTA_RESET 0xA8
#define ADAFRUIT_DFU_MAGIC_SKIP 0x6D
#define ADAFRUIT_RECOVERY_WDT_FIRST 0xE1
#define ADAFRUIT_RECOVERY_WDT_SECOND 0xE2
#define ADAFRUIT_RECOVERY_FATAL 0xE3
#define ADAFRUIT_RECOVERY_CAPABILITY 0x52435631u
#define ADAFRUIT_RECOVERY_ENABLED (CONFIG_SOC_SERIES_NRF52 && CONFIG_BUILD_OUTPUT_UF2 && !CONFIG_BOOTLOADER_MCUBOOT)

static uint32_t boot_reset_reason;
#if ADAFRUIT_RECOVERY_ENABLED
/* Captured before ESB reuses TIMER2; false also covers pre-init fatal errors. */
static bool bootloader_supports_recovery;
static uint32_t bootloader_uf2_version;
#endif
extern void sys_arch_reboot(int type);

static int sys_reset_reason_init(void)
{
#if ADAFRUIT_RECOVERY_ENABLED
	uint32_t version = NRF_TIMER2->CC[0];
	bootloader_uf2_version = version <= 0xFFFFFFu ? version : 0;
	bootloader_supports_recovery =
		NRF_TIMER2->CC[1] == ADAFRUIT_RECOVERY_CAPABILITY;
	NRF_TIMER2->CC[1] = 0;
#endif
#ifdef NRF_RESET
	boot_reset_reason = NRF_RESET->RESETREAS;
	NRF_RESET->RESETREAS = boot_reset_reason;
#else
	boot_reset_reason = NRF_POWER->RESETREAS;
	NRF_POWER->RESETREAS = boot_reset_reason;
#if ADAFRUIT_RECOVERY_ENABLED
	if (bootloader_supports_recovery &&
	    (NRF_POWER->GPREGRET == ADAFRUIT_RECOVERY_WDT_FIRST ||
	     NRF_POWER->GPREGRET == ADAFRUIT_RECOVERY_WDT_SECOND)) {
		/* The paired bootloader has already consumed the hardware DOG bit. */
		boot_reset_reason |= POWER_RESETREAS_DOG_Msk;
	}
#endif
#endif
	return 0;
}

SYS_INIT(sys_reset_reason_init, PRE_KERNEL_1, 0);

uint32_t sys_uf2_version(void)
{
#if ADAFRUIT_RECOVERY_ENABLED
	return bootloader_uf2_version;
#else
	return 0;
#endif
}

void sys_print_bootloader(void)
{
#if CONFIG_BOOTLOADER_MCUBOOT
	printk("Bootloader: MCUboot\n");
#elif ADAFRUIT_RECOVERY_ENABLED
	if (bootloader_uf2_version != 0U) {
		printk("Bootloader: UF2 Bootloader %u.%u.%u\n",
		       bootloader_uf2_version >> 16,
		       (bootloader_uf2_version >> 8) & 0xffu,
		       bootloader_uf2_version & 0xffu);
	} else {
		printk("Bootloader: UF2 Bootloader (version unknown)\n");
	}
#elif CONFIG_BUILD_OUTPUT_UF2
	printk("Bootloader: UF2 Bootloader (version unknown)\n");
#elif CONFIG_BOARD_HAS_NRF5_BOOTLOADER
	printk("Bootloader: NRF5 Bootloader\n");
#else
	printk("Bootloader: None\n");
#endif
}

void sys_mark_boot_success(void)
{
#if ADAFRUIT_RECOVERY_ENABLED
	if (!bootloader_supports_recovery) {
		return;
	}
	unsigned int key = irq_lock();
	if (NRF_POWER->GPREGRET == ADAFRUIT_RECOVERY_WDT_FIRST ||
	    NRF_POWER->GPREGRET == ADAFRUIT_RECOVERY_WDT_SECOND) {
		NRF_POWER->GPREGRET = 0;
	}
	irq_unlock(key);
#endif
}

/* Survives the cold reboot below; read by `info`. */
static __noinit struct sys_fatal_record fatal_record;
#define FATAL_RECORD_MAGIC 0xFA7A1C0DU

static uint32_t fatal_check(const struct sys_fatal_record *r)
{
	return FATAL_RECORD_MAGIC ^ r->reason ^ r->pc ^ r->lr ^ r->thread ^ r->reset_reason;
}

const struct sys_fatal_record *sys_last_fatal(void)
{
	return fatal_record.magic == FATAL_RECORD_MAGIC && fatal_record.check == fatal_check(&fatal_record) ? &fatal_record : NULL;
}

void k_sys_fatal_error_handler(unsigned int reason, const struct arch_esf *esf)
{
	fatal_record.magic = 0;
	__DMB();
	fatal_record.reason = reason;
	fatal_record.pc = esf ? esf->basic.pc : 0;
	fatal_record.lr = esf ? esf->basic.lr : 0;
	/* k_current_get() is not allowed before the kernel starts. */
	fatal_record.thread = k_is_pre_kernel() ? 0 : (uint32_t)(uintptr_t)k_current_get();
	fatal_record.reset_reason = boot_reset_reason;
	fatal_record.check = fatal_check(&fatal_record);
	__DMB();
	fatal_record.magic = FATAL_RECORD_MAGIC;
#if ADAFRUIT_RECOVERY_ENABLED
	NRF_POWER->GPREGRET = bootloader_supports_recovery ?
		ADAFRUIT_RECOVERY_FATAL : ADAFRUIT_DFU_MAGIC_UF2_RESET;
	__DSB();
#else
	LOG_PANIC();
	LOG_ERR("Resetting system");
#endif
	sys_arch_reboot(SYS_REBOOT_COLD);
	CODE_UNREACHABLE;
}

void sys_skip_dfu_marker(void)
{
#if DFU_EXISTS && !CONFIG_BOOTLOADER_MCUBOOT
	if (NRF_POWER->GPREGRET == 0) {
		NRF_POWER->GPREGRET = ADAFRUIT_DFU_MAGIC_SKIP;
	}
#endif
}

void sys_enter_dfu(bool ota)
{
#if defined(CONFIG_BOOTLOADER_MCUBOOT)
	ARG_UNUSED(ota);
	int err = bootmode_set(BOOT_MODE_TYPE_BOOTLOADER);
	if (err) {
		LOG_ERR("Failed to request MCUboot recovery: %d", err);
		return;
	}
	LOG_INF("MCUboot serial recovery requested");
	sys_request_system_reboot();
#elif CONFIG_BUILD_OUTPUT_UF2
	NRF_POWER->GPREGRET = ota ? ADAFRUIT_DFU_MAGIC_OTA_RESET : ADAFRUIT_DFU_MAGIC_UF2_RESET;
	k_msleep(100);
	sys_request_system_reboot();
#elif CONFIG_BOARD_HAS_NRF5_BOOTLOADER
	ARG_UNUSED(ota);
	const struct device *gpio_dev = DEVICE_DT_GET(DT_NODELABEL(gpio0));
	if (device_is_ready(gpio_dev)) {
		gpio_pin_configure(gpio_dev, 19, GPIO_OUTPUT | GPIO_OUTPUT_INIT_LOW);
		k_msleep(100);
	}
	sys_request_system_reboot();
#else
	ARG_UNUSED(ota);
#endif
}

static bool nvs_init = false;

static int sys_nvs_init(void) {
	if (nvs_init) {
		return 0;
	}
	struct flash_pages_info info;
	fs.flash_device = NVS_PARTITION_DEVICE;
	fs.offset = NVS_PARTITION_OFFSET;  // starting at NVS_PARTITION_OFFSET
	if (flash_get_page_info_by_offs(fs.flash_device, fs.offset, &info)) {
		LOG_ERR("Failed to get page info");
		return 1;
	}
	fs.sector_size = info.size;  // sector_size equal to the pagesize
	fs.sector_count = 4U;  // 4 sectors
	int err = nvs_mount(&fs);
	if (err == -EDEADLK) {
		LOG_WRN("All sectors closed, erasing all sectors...");
		err = flash_flatten(
			fs.flash_device,
			fs.offset,
			fs.sector_size * fs.sector_count
		);
		if (!err) {
			err = nvs_mount(&fs);
		}
	}
	if (err) {
		LOG_ERR("Failed to mount NVS");
		return 1;
	}
	nvs_init = true;
	return 0;
}

SYS_INIT(sys_nvs_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

#if BUTTON_EXISTS
static void button_pressed(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	bool pressed = button_read();
	int64_t current_time = k_uptime_get();
	if (!pressed && button_held_from_init) { // after first depress, now allow events that need unambiguous button hold
		button_held_from_init = false;
	}
	if (press_time && pressed) // unusual press event on button already pressed
		return;
	if (press_time && current_time - press_time > 50) // debounce
	{
		/* After overflow, discard the rest of that sequence as well. */
		if (button_dropped_at && current_time - button_dropped_at <= BUTTON_SEQUENCE_MS) {
			button_dropped_at = current_time;
		} else if (button_release_count == ARRAY_SIZE(button_releases)) {
			button_release_count = 0;
			button_releases_lost = true;
			button_dropped_at = current_time;
		} else {
			button_dropped_at = 0;
			uint8_t tail = (button_release_head + button_release_count) % ARRAY_SIZE(button_releases);
			button_releases[tail] = (struct button_release){current_time, current_time - press_time};
			button_release_count++;
		}
	}
	press_time = pressed ? current_time : 0;
	k_sem_give(&button_wake_sem);
}

static struct gpio_callback button_cb_data;

static int sys_button_init(void)
{
#ifdef NRF_RESET
	bool reset_vbus_reset = boot_reset_reason & RESET_RESETREAS_VBUS_Msk;
#else
	bool reset_vbus_reset = boot_reset_reason & POWER_RESETREAS_VBUS_Msk;
#endif
	gpio_pin_configure_dt(&button0, GPIO_INPUT);
	gpio_init_callback(&button_cb_data, button_pressed, BIT(button0.pin));
	gpio_add_callback(button0.port, &button_cb_data);
	unsigned int key = irq_lock();
	gpio_pin_interrupt_configure_dt(&button0, GPIO_INT_EDGE_BOTH);
	if (!reset_vbus_reset) { // button held at init is only a deliberate hold if reset was not caused by VBUS (USB plug-in wake)
		button_held_from_init = gpio_pin_get_dt(&button0);
	}
	irq_unlock(key);
	return 0;
}

SYS_INIT(sys_button_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
#endif

bool button_read_filtered(void) // ignores initial press only if button was held since boot (e.g. wake key)
{
#if BUTTON_EXISTS
	return button_held_from_init ? false : gpio_pin_get_dt(&button0);
#else
	return false;
#endif
}

bool button_read(void)
{
#if BUTTON_EXISTS
	return gpio_pin_get_dt(&button0);
#else
	return false;
#endif
}

void sys_request_system_reboot(void)
{
	LOG_INF("System reboot requested");
	/* LED strips latch their last frame and the bootloader does not drive them,
	 * so clear the indicator before leaving the application (UF2/DFU entries
	 * would otherwise keep the last pattern color lit).
	 */
	set_led(SYS_LED_PATTERN_OFF_FORCE, SYS_LED_PRIORITY_HIGHEST);
	sys_reboot(SYS_REBOOT_COLD);
}

#if BUTTON_EXISTS
static void button_thread(void)
{
	int num_presses = 0;
	int64_t last_release = 0;
	int64_t press_start_time = 0;
#if DFU_EXISTS
	bool long_press_10s_handled = false;
#endif
	int64_t last_blink_time = 0;
	bool led_state = false;
	bool clear_feedback = false;

	while (1)
	{
		struct button_release release = {0};
		unsigned int key = irq_lock();
		int64_t current_time = k_uptime_get();
		int64_t pressed_at = press_time;
		bool releases_lost = button_releases_lost;
		button_releases_lost = false;
		if (releases_lost) {
			num_presses = 0;
			last_release = 0;
		}
		/* A queued release can still join the sequence after its wall-clock deadline. */
		int64_t next_at = button_release_count ? button_releases[button_release_head].at : current_time;
		bool sequence_complete = last_release && next_at - last_release > BUTTON_SEQUENCE_MS;
		if (button_release_count && !sequence_complete) {
			release = button_releases[button_release_head];
			button_release_head = (button_release_head + 1) % ARRAY_SIZE(button_releases);
			button_release_count--;
		}
		irq_unlock(key);
		if (releases_lost)
			LOG_WRN("Button release queue overflow");

		int64_t press_duration = release.duration;

		// A debounced release counts even if the thread missed the press.
		if (press_duration)
		{
			// Check for long press (execute 5s function only on release)
			if (press_duration >= 5000 && press_duration < BUTTON_DFU_MS)
			{
				LOG_INF("Clear all pairings requested (5s) - triggered on release");
				if (esb_clear() == 0) {
					set_led(SYS_LED_PATTERN_ONESHOT_COMPLETE, SYS_LED_PRIORITY_HIGHEST);
					clear_feedback = true;
				} else {
					LOG_ERR("Pairings were not cleared");
				}
				// Reset counters
				num_presses = 0;
				last_release = 0;
			}
			else if (press_duration < 5000) // Only short presses count for press sequences
			{
				num_presses++;
				LOG_INF("Button pressed %d times (duration: %lldms)", num_presses, press_duration);
				last_release = release.at;
			}
			else
			{
				LOG_INF("Long press completed (duration: %lldms)", press_duration);
				// Reset counters
				num_presses = 0;
				last_release = 0;
			}
			continue;
		}

		if (pressed_at != press_start_time)
		{
			press_start_time = pressed_at;
			set_status(SYS_STATUS_BUTTON_PRESSED, pressed_at != 0);
			/* The release must not replace the clear-pairings one-shot. */
			if (pressed_at || !clear_feedback) {
				set_led(pressed_at ? SYS_LED_PATTERN_ON : SYS_LED_PATTERN_OFF,
					SYS_LED_PRIORITY_HIGHEST);
			}
			clear_feedback = false;
			if (pressed_at)
			{
#if DFU_EXISTS
				long_press_10s_handled = false;
#endif
				last_blink_time = current_time;
				led_state = true;
				LOG_INF("Button press started");
			}
		}

		int64_t deadline = 0;
		if (pressed_at && button_read())
		{
			int64_t hold_duration = current_time - press_start_time;

			// Blink every second to confirm timing
			if (current_time - last_blink_time >= BUTTON_BLINK_MS)
			{
				led_state = !led_state;
				if (led_state)
					set_led(SYS_LED_PATTERN_ON, SYS_LED_PRIORITY_HIGHEST);
				else
					set_led(SYS_LED_PATTERN_OFF, SYS_LED_PRIORITY_HIGHEST);
				last_blink_time = current_time;
				LOG_INF("Button held for %lld seconds", hold_duration / 1000);
			}
			deadline = last_blink_time + BUTTON_BLINK_MS;

#if DFU_EXISTS
			if (!long_press_10s_handled) {
				int64_t dfu_deadline = press_start_time + BUTTON_DFU_MS;
				if (current_time >= dfu_deadline) {
					long_press_10s_handled = true;
					LOG_INF("DFU mode requested (10s)");
					sys_enter_dfu(false);
				} else {
					deadline = MIN(deadline, dfu_deadline);
				}
			}
#endif
		}

		// Handle multiple press patterns (only for short presses)
		if (sequence_complete)
		{
			LOG_INF("Button sequence completed: %d presses", num_presses);

			switch (num_presses)
			{
			case 1: // Shutdown all active trackers
				LOG_INF("Shutdown all trackers requested");
				esb_request_all_shutdown();
				set_led(SYS_LED_PATTERN_ONESHOT_POWEROFF, SYS_LED_PRIORITY_HIGHEST);
				break;

			case 2: // Exit pairing mode
				LOG_INF("Exit pairing mode requested");
				esb_finish_pair();
				set_led(SYS_LED_PATTERN_ONESHOT_PROGRESS, SYS_LED_PRIORITY_HIGHEST);
				break;

			case 3: // Enter pairing mode (non-blocking)
				LOG_INF("Enter pairing mode requested");
				esb_start_pairing();
				break;

			default:
				LOG_WRN("Unknown button sequence: %d presses", num_presses);
				break;
			}

			num_presses = 0;
			last_release = 0;
			continue;
		}

		if (last_release) {
			int64_t sequence_deadline = last_release + BUTTON_SEQUENCE_MS + 1;
			deadline = deadline ? MIN(deadline, sequence_deadline) : sequence_deadline;
		}
		if (!deadline) {
			(void)k_sem_take(&button_wake_sem, K_FOREVER);
		} else {
			int64_t remaining = deadline - k_uptime_get();
			if (remaining > 0) {
				(void)k_sem_take(&button_wake_sem, K_MSEC(remaining));
			}
		}
	}
}
#endif

int sys_write_checked(uint16_t id, const void *data, size_t len)
{
	if (sys_nvs_init()) {
		return -EIO;
	}
	int err = nvs_write(&fs, id, data, len);
	if (err < 0) {
		LOG_ERR("Failed to write to NVS, error: %d", err);
		return err;
	}
	return 0;
}

int sys_read_checked(uint16_t id, void *data, size_t len)
{
	if (sys_nvs_init()) {
		return -EIO;
	}
	return nvs_read(&fs, id, data, len);
}

// reading from nvs
void sys_read(uint16_t id, void* data, size_t len) {
	int err = sys_read_checked(id, data, len);
	if (err < 0)
	{
		if (err == -ENOENT) // suppress ENOENT
		{
			LOG_DBG("No entry exists for ID %d, read data set to zero", id);
		}
		else
		{
			LOG_ERR("Failed to read from NVS, error: %d", err);
			LOG_WRN("Read data set to zero");
		}
		memset(data, 0, len);
		return;
	}
}
