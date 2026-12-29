#include "globals.h"
#include "connection/esb.h"
#include "rcv_cmd.h"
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
#define BUTTON_CLEAR_MS 5000
#define BUTTON_DEBOUNCE_MS 50
static int64_t press_time = -1;
static int64_t button_last_press = -1;
static int64_t boot_start = -1;
static int64_t boot_release_at;
static bool boot_long;
static struct button_release {
	int64_t at;
	int64_t duration;
} button_releases[8];
static uint8_t button_release_head, button_release_count;
static bool button_releases_lost;
static int64_t button_dropped_at;
bool button_held_from_init;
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
#define ADAFRUIT_RECOVERY_ENABLED (CONFIG_SOC_SERIES_NRF52 && ADAFRUIT_BOOTLOADER)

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
	if (boot_release_at == INT64_MAX) {
		if (pressed)
			return;
		boot_release_at = current_time;
	} else if (pressed) {
		if (press_time >= 0)
			return;
		button_last_press = current_time;
	} else if (press_time >= 0 && current_time - press_time > BUTTON_DEBOUNCE_MS) {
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
	press_time = pressed ? current_time : -1;
	k_event_post(&receiver_events, RECEIVER_EVENT_BUTTON);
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
enum button_action {
	BUTTON_SHUTDOWN,
	BUTTON_EXIT_PAIR,
	BUTTON_PAIR,
	BUTTON_CLEAR,
	BUTTON_BOOT_CLEAR,
};

/* Main owns the FIFO. The worker borrows its head until it posts completion. */
static struct {
	uint8_t actions[8];
	uint8_t head, count;
	bool done;
	int feedback;
	int64_t feedback_at;
} button_jobs;

static struct {
	int64_t pressed_at;
	int64_t last_release;
	int64_t next_blink;
	int clicks;
	bool led_on;
#if DFU_EXISTS
	bool dfu_requested;
#endif
} gesture = {.pressed_at = -1};

static void button_action_handler(struct k_work *work)
{
	(void)work;
	enum button_action action = button_jobs.actions[button_jobs.head];
	int feedback = -1;
	switch (action) {
	case BUTTON_SHUTDOWN:
		esb_request_all_shutdown();
		feedback = SYS_LED_PATTERN_ONESHOT_POWEROFF;
		break;
	case BUTTON_EXIT_PAIR:
		esb_finish_pair();
		feedback = SYS_LED_PATTERN_ONESHOT_PROGRESS;
		break;
	case BUTTON_PAIR:
		esb_start_pairing();
		break;
	case BUTTON_CLEAR:
	case BUTTON_BOOT_CLEAR:
		if (esb_clear() == 0)
			feedback = SYS_LED_PATTERN_ONESHOT_COMPLETE;
		else if (action == BUTTON_BOOT_CLEAR)
			feedback = SYS_LED_PATTERN_ONESHOT_POWERON;
		break;
	}
	unsigned int key = irq_lock();
	button_jobs.feedback = feedback;
	button_jobs.done = true;
	irq_unlock(key);
	k_event_post(&receiver_events, RECEIVER_EVENT_BUTTON);
}

static K_WORK_DEFINE(button_action_work, button_action_handler);

static void button_submit_head(void)
{
	int err = rcv_cmd_submit_button_work(&button_action_work);
	if (err < 0) {
		LOG_ERR("Button work submission failed: %d", err);
		button_jobs.feedback = -1;
		button_jobs.done = true;
		k_event_post(&receiver_events, RECEIVER_EVENT_BUTTON);
	}
}

static void button_enqueue(enum button_action action, int64_t at)
{
	if (button_jobs.count == ARRAY_SIZE(button_jobs.actions)) {
		LOG_ERR("Button action queue full");
		return;
	}
	uint8_t tail = (button_jobs.head + button_jobs.count) % ARRAY_SIZE(button_jobs.actions);
	button_jobs.actions[tail] = action;
	button_jobs.feedback_at = at;
	if (++button_jobs.count == 1)
		button_submit_head();
}

static void button_complete(void)
{
	unsigned int key = irq_lock();
	bool done = button_jobs.done;
	button_jobs.done = false;
	bool current = button_last_press < button_jobs.feedback_at;
	irq_unlock(key);
	if (!done)
		return;

	button_jobs.head = (button_jobs.head + 1) % ARRAY_SIZE(button_jobs.actions);
	if (--button_jobs.count)
		button_submit_head();
	else if (current && button_jobs.feedback >= 0)
		set_led(button_jobs.feedback, SYS_LED_PRIORITY_HIGHEST);
}

static int64_t button_boot_service(void)
{
	unsigned int key = irq_lock();
	int64_t released = boot_release_at;
	int64_t now = k_uptime_get();
	irq_unlock(key);
	int64_t held = MIN(released, now) - boot_start;
	if (held > BUTTON_CLEAR_MS || released != INT64_MAX) {
		set_led(SYS_LED_PATTERN_OFF, SYS_LED_PRIORITY_BOOT);
		if (held > BUTTON_CLEAR_MS) {
			LOG_INF("Boot-time pairing reset requested");
			button_enqueue(BUTTON_BOOT_CLEAR, boot_start + BUTTON_CLEAR_MS + 1);
		} else if (held > BUTTON_DEBOUNCE_MS) {
			set_led(SYS_LED_PATTERN_ONESHOT_POWERON, SYS_LED_PRIORITY_HIGHEST);
		}
		boot_start = -1;
		return INT64_MAX;
	}
	if (held <= BUTTON_BLINK_MS)
		return boot_start + BUTTON_BLINK_MS + 1;
	if (!boot_long) {
		set_led(SYS_LED_PATTERN_LONG, SYS_LED_PRIORITY_HIGHEST);
		boot_long = true;
	}
	return boot_start + BUTTON_CLEAR_MS + 1;
}

static void button_finish_sequence(void)
{
	switch (gesture.clicks) {
	case 1:
		LOG_INF("Shutdown all trackers requested");
		button_enqueue(BUTTON_SHUTDOWN, gesture.last_release);
		break;
	case 2:
		LOG_INF("Exit pairing mode requested");
		button_enqueue(BUTTON_EXIT_PAIR, gesture.last_release);
		break;
	case 3:
		LOG_INF("Enter pairing mode requested");
		button_enqueue(BUTTON_PAIR, gesture.last_release);
		break;
	default:
		LOG_WRN("Unknown button sequence: %d presses", gesture.clicks);
		break;
	}
	gesture.clicks = 0;
}

static int64_t button_hold_service(int64_t pressed_at, int64_t now)
{
	if (pressed_at != gesture.pressed_at) {
		gesture.pressed_at = pressed_at;
		gesture.led_on = pressed_at >= 0;
		set_status(SYS_STATUS_BUTTON_PRESSED, gesture.led_on);
		set_led(gesture.led_on ? SYS_LED_PATTERN_ON : SYS_LED_PATTERN_OFF,
			SYS_LED_PRIORITY_HIGHEST);
		gesture.next_blink = pressed_at + BUTTON_BLINK_MS;
#if DFU_EXISTS
		gesture.dfu_requested = false;
#endif
	}
	if (pressed_at < 0 || !button_read())
		return INT64_MAX;
	if (now >= gesture.next_blink) {
		gesture.led_on = !gesture.led_on;
		set_led(gesture.led_on ? SYS_LED_PATTERN_ON : SYS_LED_PATTERN_OFF,
			SYS_LED_PRIORITY_HIGHEST);
		gesture.next_blink = now + BUTTON_BLINK_MS;
	}
#if DFU_EXISTS
	if (!gesture.dfu_requested) {
		int64_t dfu_at = pressed_at + BUTTON_DFU_MS;
		if (now < dfu_at)
			return MIN(gesture.next_blink, dfu_at);
		gesture.dfu_requested = true;
		LOG_INF("DFU mode requested (10s)");
		sys_enter_dfu(false);
	}
#endif
	return gesture.next_blink;
}
#endif

void button_boot_init(void)
{
#if BUTTON_EXISTS
	unsigned int key = irq_lock();
	if (button_read()) {
		boot_start = k_uptime_get();
		boot_release_at = INT64_MAX;
		boot_long = false;
		press_time = -1;
		irq_unlock(key);
		LOG_INF("Button detected during boot");
		return;
	}
	irq_unlock(key);
#endif
	set_led(SYS_LED_PATTERN_OFF, SYS_LED_PRIORITY_BOOT);
}

int64_t button_service(void)
{
#if BUTTON_EXISTS
	if (boot_start >= 0) {
		int64_t deadline = button_boot_service();
		if (deadline != INT64_MAX)
			return deadline;
	}
	while (1) {
		unsigned int key = irq_lock();
		int64_t now = k_uptime_get();
		int64_t pressed_at = press_time;
		bool lost = button_releases_lost;
		button_releases_lost = false;
		bool queued = button_release_count != 0;
		struct button_release release = {0};
		if (queued) {
			release = button_releases[button_release_head];
			button_release_head = (button_release_head + 1) % ARRAY_SIZE(button_releases);
			button_release_count--;
		}
		irq_unlock(key);
		if (lost) {
			LOG_WRN("Button release queue overflow");
			gesture.clicks = 0;
		}
		/* A queued release can still join the sequence after its wall-clock deadline. */
		int64_t next_at = queued ? release.at : now;
		if (gesture.clicks && next_at - gesture.last_release > BUTTON_SEQUENCE_MS)
			button_finish_sequence();
		if (!queued) {
			int64_t deadline = button_hold_service(pressed_at, now);
			button_complete();
			if (gesture.clicks)
				deadline = MIN(deadline, gesture.last_release + BUTTON_SEQUENCE_MS + 1);
			return deadline;
		}
		if (release.duration < BUTTON_CLEAR_MS) {
			gesture.clicks++;
			gesture.last_release = release.at;
		} else {
			gesture.clicks = 0;
			if (release.duration < BUTTON_DFU_MS) {
				LOG_INF("Clear all pairings requested on release (5s)");
				button_enqueue(BUTTON_CLEAR, release.at);
			}
		}
	}
#else
	return INT64_MAX;
#endif
}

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
