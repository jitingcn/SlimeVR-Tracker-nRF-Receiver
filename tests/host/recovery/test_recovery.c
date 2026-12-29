#include <assert.h>
#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <setjmp.h>
#include <string.h>

#define ARG_UNUSED(x) (void)(x)
#define CODE_UNREACHABLE __builtin_unreachable()
#define SYS_REBOOT_COLD 0
#define K_TIMEOUT_ABS_MS(x) (x)
#define K_FOREVER (-1)
#define ARRAY_SIZE(array) (sizeof(array) / sizeof((array)[0]))
#define BIT(x) (1u << (x))
#define BUTTON_EXISTS 1
#ifndef TEST_GENERATED_CONFIG
#define CONFIG_UART_CONSOLE 1
#define CONFIG_USBD_CDC_ACM_CLASS 1
#define CONFIG_LOG_MAX_LEVEL 4
#define CONFIG_BOARD_HAS_NRF5_BOOTLOADER 0
#ifdef TEST_UF2
#define CONFIG_SOC_SERIES_NRF52 1
#define CONFIG_BUILD_OUTPUT_UF2 1
#elif defined(TEST_LEGACY)
#define CONFIG_SOC_SERIES_NRF52 1
#define CONFIG_BUILD_OUTPUT_UF2 0
#else
#ifdef TEST_MCUBOOT_UF2
#define CONFIG_SOC_SERIES_NRF52 1
#define CONFIG_BUILD_OUTPUT_UF2 1
#else
#define CONFIG_SOC_SERIES_NRF52 0
#define CONFIG_BUILD_OUTPUT_UF2 0
#endif
#define CONFIG_BOOTLOADER_MCUBOOT 1
#endif
#endif

#include "system/system.h"
#include "thread_priority.h"
#include "usb.h"

static struct { volatile uint32_t GPREGRET, GPREGRET2, RESETREAS; } power_regs;
#define NRF_POWER (&power_regs)
static struct { volatile uint32_t CC[4]; } timer_regs;
#define NRF_TIMER2 (&timer_regs)
static bool recovery_capable;
static uint32_t capability_token;
#ifdef TEST_MCUBOOT
static struct { volatile uint32_t RESETREAS; } reset_regs;
#define NRF_RESET (&reset_regs)
#define RESET_REGISTER reset_regs.RESETREAS
#else
#define RESET_REGISTER power_regs.RESETREAS
#endif
#define POWER_RESETREAS_DOG_Msk (1u << 1)
#define POWER_RESETREAS_VBUS_Msk (1u << 20)
#define RESET_RESETREAS_VBUS_Msk POWER_RESETREAS_VBUS_Msk
static unsigned locks, barriers, panics, logs, reboots, confirms;
static uint32_t inject_marker;
static unsigned int irq_lock(void) {
    assert(locks == 0);
    if (inject_marker) { power_regs.GPREGRET = inject_marker; inject_marker = 0; }
    return locks++;
}
static void irq_unlock(unsigned int key) { assert(locks == 1 && key == 0); locks = 0; }
static void barrier(void) {
    assert(power_regs.GPREGRET == (recovery_capable ? 0xE3u : 0x57u));
    barriers++;
}
#define __DSB() barrier()
#define __DMB() ((void)0)
#define LOG_PANIC() (++panics)
#define LOG_ERR(...) (++logs)
static void log_inf(const char *fmt, ...) { (void)fmt; ++logs; }
#define LOG_INF(...) log_inf(__VA_ARGS__)
#define LOG_WRN(...) (++logs)
struct arch_esf { struct { uint32_t pc, lr; } basic; };
#define THREAD_SENTINEL 0x12345678u
static bool pre_kernel;
static int k_is_pre_kernel(void) { return pre_kernel; }
static void *k_current_get(void) {
    assert(!pre_kernel);
    return (void *)(uintptr_t)THREAD_SENTINEL;
}
static jmp_buf reboot_exit;
static void sys_arch_reboot(int type) {
    assert(type == SYS_REBOOT_COLD);
#ifdef TEST_UF2
    assert(barriers == 1); /* Marker publication precedes the direct arch reset. */
#endif
    reboots++;
    longjmp(reboot_exit, 1);
}
static int64_t now;
static uint32_t sleep_marker;
static unsigned waits, led_calls;
static bool confirmed;
static int confirm_error;
static int64_t k_uptime_get(void) { return now; }
static void k_msleep(unsigned ms);
static void k_thread_priority_set(void *thread, int priority) {
    assert(thread == k_current_get() && priority == 8 && led_calls > 0);
    led_calls = 0;
}
struct k_event { uint32_t pending; };
#define K_EVENT_DEFINE(name) struct k_event name
static void k_event_post(struct k_event *event, uint32_t bits) { event->pending |= bits; }
static uint32_t k_event_wait_safe(struct k_event *event, uint32_t mask, bool reset, int64_t deadline);
struct k_work { void (*handler)(struct k_work *); };
#define K_WORK_DEFINE(name, handler) struct k_work name = {handler}
static struct k_work *queued_work;
static int rssi_wq;
static bool in_worker;
static int64_t worker_busy_until;
static int k_work_submit_to_queue(int *queue, struct k_work *work) {
    assert(queue == &rssi_wq && !queued_work && !locks);
    queued_work = work;
    return 1;
}
static bool boot_is_img_confirmed(void) { assert(now >= 60000); return confirmed; }
static int64_t confirmed_at;
static int boot_write_img_confirmed(void) { confirmed_at = now; confirms++; return confirm_error; }
static int last_led_pattern;
static bool button_status, pin_pressed, serial_active;
static unsigned dfu_requests;
static int64_t dfu_at;
static struct { int64_t at; int pattern; } led_history[12];
void set_led(enum sys_led_pattern pattern, int priority) {
    assert(!locks);
    if (led_calls < ARRAY_SIZE(led_history)) {
        led_history[led_calls].at = now;
        led_history[led_calls].pattern = pattern;
    }
    (void)priority; led_calls++;
    last_led_pattern = pattern;
}
void set_status(enum sys_status status, bool enabled) {
    assert(!locks);
    if (status == SYS_STATUS_BUTTON_PRESSED) button_status = enabled;
    else { assert(status == SYS_STATUS_SERIAL_ACTIVE); serial_active = enabled; }
}
bool get_status(enum sys_status status) {
    assert(status == SYS_STATUS_SERIAL_ACTIVE);
    return serial_active;
}
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX_TRACKERS 1
#define snprintk snprintf
static char printk_buf[128];
static void capture_printk(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(printk_buf, sizeof(printk_buf), fmt, ap);
    va_end(ap);
    assert(n >= 0 && (size_t)n < sizeof(printk_buf));
}
#define printk capture_printk
static uint32_t esb_scan_active_mask(int64_t scan_start_time);
static void esb_publish_flag_mask(uint8_t command_flag, uint32_t mask, uint16_t token);
static const char *esb_pong_flag_name(uint8_t command_flag);
static char button_actions[8];
static unsigned button_action_count;
static int64_t button_action_at;
static void record_button_action(char action) {
    assert(in_worker && !locks && button_action_count + 1 < ARRAY_SIZE(button_actions));
    button_actions[button_action_count++] = action;
    button_actions[button_action_count] = '\0';
    button_action_at = now;
}
static int esb_clear_result;
static int esb_clear(void) { record_button_action('C'); return esb_clear_result; }
static void esb_finish_pair(void) { record_button_action('E'); }
static void esb_start_pairing(void) { record_button_action('P'); }
void sys_enter_dfu(bool ota) { assert(!locks && !ota && !in_worker); dfu_requests++; dfu_at = now; }

struct device { int id; };
struct gpio_callback { int unused; };
static struct gpio_callback button_cb_data;
static const struct { void *port; unsigned pin; } button0 = {NULL, 3};
static unsigned pin_reads;
#define GPIO_INPUT 0
#define GPIO_INT_EDGE_BOTH 1
#define gpio_pin_configure_dt(pin, mode) ((void)(pin), (void)(mode))
#define gpio_pin_interrupt_configure_dt(pin, mode) ((void)(pin), (void)(mode))
#define gpio_init_callback(cb, fn, mask) ((void)(cb), (void)(mask))
#define gpio_add_callback(port, cb) ((void)(port), (void)(cb))
#define gpio_pin_get_dt(pin) ((void)(pin), ++pin_reads, pin_pressed)

#define K_MUTEX_DEFINE(name) bool name
static void k_mutex_lock(bool *held, int timeout) { assert(!*held); *held = true; }
static void k_mutex_unlock(bool *held) { assert(*held); *held = false; }
typedef int atomic_t;
static int atomic_get(atomic_t *value) { return *value; }
static int atomic_set(atomic_t *value, int next) { int old = *value; *value = next; return old; }
#define LOG_DBG(...) ((void)0)
#define DT_NODE_HAS_COMPAT(node, compat) 1
#define DT_CHOSEN(node) node
#define DT_NODELABEL(node) node
#define DEVICE_DT_GET(node) (&node)
static const struct device zephyr_console = {1};
#if defined(CONFIG_DATA_COLLECT) && !defined(CONFIG_DATA_COLLECT_HID)
static const struct device cdc_acm_uart1 = {2};
static int data_collect_init(void) { return 0; }
static void data_collect_cdc_usb_reset(void) {}
static void data_collect_cdc_line_state_changed(const struct device *dev) { assert(dev == &cdc_acm_uart1); }
#endif
struct usbd_context { int unused; };
static struct usbd_context slimevr_usbd;
struct usbd_msg { int type; union { int status; const struct device *dev; }; };
enum {
    USBD_MSG_CONFIGURATION, USBD_MSG_RESET, USBD_MSG_VBUS_READY, USBD_MSG_VBUS_REMOVED,
    USBD_MSG_CDC_ACM_CONTROL_LINE_STATE, USBD_MSG_CDC_ACM_LINE_CODING,
    UART_LINE_CTRL_DTR, UART_LINE_CTRL_BAUD_RATE,
};
static void (*usb_callback)(struct usbd_context *, const struct usbd_msg *);
static int64_t usb_at;
static int usbd_setup(void (*cb)(struct usbd_context *, const struct usbd_msg *)) {
    assert(!usb_callback);
    usb_callback = cb;
    usb_at = now;
    return 0;
}
static bool usbd_can_detect_vbus(struct usbd_context *ctx) { return true; }
static bool usb_vbus_present(void) { return false; }
static int usbd_enable(struct usbd_context *ctx) { return 0; }
static int usbd_disable(struct usbd_context *ctx) { return 0; }
static bool dtr, read_error, logging;
static unsigned baud, opens, closes, stops, touches, failed_reads;
static int64_t open_at[4], touch_at;
static int uart_line_ctrl_get(const struct device *dev, int ctrl, uint32_t *out) {
    assert(dev == &zephyr_console);
    if (ctrl == UART_LINE_CTRL_BAUD_RATE) {
        *out = baud;
    } else {
        assert(ctrl == UART_LINE_CTRL_DTR);
        if (read_error) { failed_reads++; return -EIO; }
        *out = dtr;
    }
    return 0;
}
static void console_serial_start(void) {
    assert(opens < ARRAY_SIZE(open_at));
    open_at[opens++] = now;
}
static void console_serial_close(void) { closes++; }
static void console_serial_stop(void) { stops++; }
struct log_backend_control { void *ctx; };
struct log_backend { struct log_backend_control *cb; };
static struct log_backend_control log_control;
static const struct log_backend backend = {&log_control};
static const struct log_backend *log_backend_get_by_name(const char *name) { return &backend; }
static void log_backend_enable(const struct log_backend *b, void *ctx, int level) { logging = true; }
static void log_backend_disable(const struct log_backend *b) { logging = false; }

#include "production.inc"

void sys_request_system_reboot(void) {
    assert(!serial_active && !logging && !usb_serial_transition_lock && power_regs.GPREGRET == 0x4E);
    touches++;
    touch_at = now;
}

static uint32_t esb_scan_active_mask(int64_t scan_start_time) {
    assert(!locks && now - scan_start_time == 1000);
    return 1;
}

static void esb_publish_flag_mask(uint8_t command_flag, uint32_t mask, uint16_t token) {
    assert(command_flag == ESB_PONG_FLAG_SHUTDOWN && mask == 1 && !token);
    record_button_action('S');
}

static const char *esb_pong_flag_name(uint8_t command_flag) {
    assert(command_flag == ESB_PONG_FLAG_SHUTDOWN);
    return "SHUTDOWN";
}

static void button_edge(bool pressed) {
    assert(!locks);
    pin_pressed = pressed;
    button_pressed(NULL, &button_cb_data, BIT(button0.pin));
}

static jmp_buf loop_exit;
enum input_type {
    UP, DOWN, CONFIG_LOW, CONFIG_HIGH, UNCONFIGURE, RESET, RECONFIGURE_LOW, UNPLUG,
    DTR_HIGH, DTR_LOW, DTR_FAILED, MISSED_OPEN, NORMAL_BAUD, TOUCH_BAUD,
};
struct timed_input { int64_t at; enum input_type type; };
static const struct timed_input *inputs;
static size_t input_count, next_input;

static void usb_message(struct usbd_msg msg) {
    assert(usb_callback);
    usb_callback(&slimevr_usbd, &msg);
}

static void inject_input(enum input_type type) {
    switch (type) {
    case UP:
    case DOWN:
        button_edge(type == DOWN);
        return;
    case RECONFIGURE_LOW:
        usb_message((struct usbd_msg){.type = USBD_MSG_RESET});
        /* fall through */
    case CONFIG_LOW:
    case CONFIG_HIGH:
        dtr = type == CONFIG_HIGH;
        usb_message((struct usbd_msg){.type = USBD_MSG_VBUS_READY});
        usb_message((struct usbd_msg){.type = USBD_MSG_CONFIGURATION, .status = 1});
        break;
    case UNCONFIGURE:
        usb_message((struct usbd_msg){.type = USBD_MSG_CONFIGURATION, .status = 0});
        break;
    case RESET:
        usb_message((struct usbd_msg){.type = USBD_MSG_RESET});
        break;
    case UNPLUG:
        usb_message((struct usbd_msg){.type = USBD_MSG_VBUS_REMOVED});
        break;
    case MISSED_OPEN:
        dtr = true;
        return;
    case NORMAL_BAUD:
    case TOUCH_BAUD:
        baud = type == NORMAL_BAUD ? 115200 : 1200;
        usb_message((struct usbd_msg){.type = USBD_MSG_CDC_ACM_LINE_CODING, .dev = &zephyr_console});
        break;
    default:
        read_error = type == DTR_FAILED;
        dtr = type == DTR_HIGH;
        usb_message((struct usbd_msg){.type = USBD_MSG_CDC_ACM_CONTROL_LINE_STATE, .dev = &zephyr_console});
        break;
    }
    assert(receiver_events.pending & RECEIVER_EVENT_USB);
}

static void advance_to(int64_t end) {
    while (next_input < input_count && inputs[next_input].at <= end) {
        const struct timed_input *input = &inputs[next_input++];
        assert(input->at >= now);
        now = input->at;
        inject_input(input->type);
    }
    now = end;
}

static void k_msleep(unsigned ms) {
    /* Let IRQs accumulate while the scan runs, including back-to-back releases. */
    assert(in_worker && !locks && ms == 1000);
    advance_to(now + ms);
}

static uint32_t k_event_wait_safe(struct k_event *event, uint32_t mask, bool reset, int64_t deadline) {
    assert(!locks && !reset && !in_worker && ++waits < 100);
    if (!input_count) {
        if (now < 60000) assert(power_regs.GPREGRET == sleep_marker);
        if (now < 500) assert(deadline == 500);
#ifndef TEST_LEGACY
        else if (now < 60000) assert(deadline == 60000);
#endif
        else assert(deadline == K_FOREVER);
    }
    if (!event->pending && queued_work && now >= worker_busy_until) {
        struct k_work *work = queued_work;
        queued_work = NULL;
        in_worker = true;
        work->handler(work);
        in_worker = false;
    }
    while (!(event->pending & mask)) {
        int64_t end = deadline == K_FOREVER ? INT64_MAX : deadline;
        if (next_input < input_count) end = MIN(end, inputs[next_input].at);
        if (end == INT64_MAX) longjmp(loop_exit, 1);
        assert(end > now);
        advance_to(end);
        if (end == deadline) break;
    }
    uint32_t delivered = event->pending & mask;
    event->pending &= ~delivered;
    return delivered;
}

static void run_main(void) {
    int64_t start = now;
    pre_kernel = false;
    waits = led_calls = confirms = 0;
    usb_callback = NULL;
    if (!setjmp(loop_exit)) {
        receiver_main();
        assert(!"main returned instead of waiting for events");
    }
    assert(usb_callback && usb_at == (start < 500 ? 500 : start));
    assert(!locks && !queued_work && next_input == input_count);
}

static void replay(const struct timed_input *events, size_t count, bool held, const char *actions) {
    now = 0;
    inputs = events;
    input_count = count;
    next_input = 0;
    pin_pressed = held;
    boot_reset_reason = 0;
    assert(sys_button_init() == 0);
    button_last_press = -1;
    button_action_count = dfu_requests = opens = closes = stops = touches = failed_reads = 0;
    button_actions[0] = '\0';
    baud = 1200;
    dtr = read_error = false;
    power_regs.GPREGRET = 0;
    run_main();
    assert(!button_status && !pin_pressed && !serial_active && !logging);
    assert(strcmp(button_actions, actions) == 0);
}

#define REPLAY(events, actions) replay(events, ARRAY_SIZE(events), false, actions)

static void button_gestures(void) {
    const struct timed_input triple[] = {
        {10, DOWN}, {60, UP}, {61, DOWN}, {112, UP},
        {1050, DOWN}, {1112, UP}, {1200, DOWN}, {1260, UP},
    };
    REPLAY(triple, "P");
    assert(button_action_at == 2261);

    const struct timed_input clear[] = {{10, DOWN}, {5010, UP}};
    REPLAY(clear, "C");
    assert(button_action_at == 5010);
    for (size_t i = 0; i < 5; i++) {
        assert(led_history[i].at == 10 + (int64_t)i * 1000);
        assert(led_history[i].pattern == (i % 2 ? SYS_LED_PATTERN_OFF : SYS_LED_PATTERN_ON));
    }
    assert(last_led_pattern == SYS_LED_PATTERN_ONESHOT_COMPLETE);

    esb_clear_result = -1;
    REPLAY(clear, "C");
    assert(last_led_pattern == SYS_LED_PATTERN_OFF);
    esb_clear_result = 0;

    const struct timed_input dfu[] = {
        {10, DOWN}, {10010, UP}, {10010, DOWN}, {21011, UP},
    };
    REPLAY(dfu, "");
#if DFU_EXISTS
    assert(dfu_requests == 1 && dfu_at == 20010);
#else
    assert(dfu_requests == 0);
#endif
}

static void button_gestures_during_shutdown(void) {
    const struct timed_input triple[] = {
        {10, DOWN}, {70, UP}, {1130, DOWN}, {1190, UP},
        {1260, DOWN}, {1320, UP}, {1390, DOWN}, {1450, UP},
    };
    REPLAY(triple, "SP");
    assert(button_action_at == 2451);

    struct timed_input boundary[] = {
        {10, DOWN}, {70, UP}, {1130, DOWN}, {1190, UP},
        {2110, DOWN}, {2190, UP}, {2260, DOWN}, {2320, UP},
    };
    REPLAY(boundary, "SP");
    boundary[5].at++;
    REPLAY(boundary, "SSE");

    const struct timed_input hold[] = {
        {10, DOWN}, {70, UP}, {1130, DOWN}, {6130, UP},
        {6250, DOWN}, {6300, UP},
    };
    REPLAY(hold, "SC");

    struct timed_input overflow[2 + 2 * (ARRAY_SIZE(button_releases) + 1) + 6] = {
        {10, DOWN}, {70, UP},
    };
    size_t n = 2;
    for (size_t i = 0; i <= ARRAY_SIZE(button_releases); i++) {
        overflow[n++] = (struct timed_input){1130 + 70 * i, DOWN};
        overflow[n++] = (struct timed_input){1190 + 70 * i, UP};
    }
    overflow[n++] = (struct timed_input){2200, DOWN};
    overflow[n++] = (struct timed_input){2260, UP};
    overflow[n++] = (struct timed_input){3200, DOWN};
    overflow[n++] = (struct timed_input){3260, UP};
    overflow[n++] = (struct timed_input){4250, DOWN};
    overflow[n++] = (struct timed_input){4310, UP};
    replay(overflow, n, false, "SS");
    assert(button_action_at == 6311);
}

static void usb_and_boot_hold(void) {
    const struct timed_input held[] = {
        {510, CONFIG_LOW}, {530, DTR_HIGH}, {555, DTR_FAILED}, {590, DTR_HIGH},
        {640, DTR_LOW}, {660, UNCONFIGURE}, {5100, UP},
    };
    replay(held, ARRAY_SIZE(held), true, "C");
    assert(usb_at == 500 && opens == 1 && open_at[0] == 530 && failed_reads == 1);
    assert(led_history[0].at == 1001 && led_history[0].pattern == SYS_LED_PATTERN_LONG);
    assert(button_action_at == 5001 && last_led_pattern == SYS_LED_PATTERN_ONESHOT_COMPLETE);
#if DFU_EXISTS
    assert(dfu_requests == 1 && dfu_at == 600);
#else
    assert(!dfu_requests);
#endif
#ifdef TEST_UF2
    assert(touches == 1 && touch_at == 640 && power_regs.GPREGRET == 0x4E);
    assert(!closes && stops == 2);
#else
    assert(!touches && !power_regs.GPREGRET && closes == 1 && stops == 1);
#endif

    const struct timed_input soft_close[] = {
        {700, CONFIG_HIGH}, {715, NORMAL_BAUD}, {720, DTR_LOW}, {745, TOUCH_BAUD}, {760, UNPLUG},
    };
    REPLAY(soft_close, "");
    assert(opens == 1 && closes == 1 && stops == 1 && !touches);

    /* The reset notification was lost, but a new configuration still retires DTR. */
    const struct timed_input missed_loss[] = {{700, CONFIG_HIGH}, {720, CONFIG_LOW}, {780, RESET}};
    REPLAY(missed_loss, "");
    assert(opens == 1 && !closes && stops == 2 && !touches);

    const struct timed_input transient[] = {{510, CONFIG_LOW}, {599, UP}, {650, RESET}};
    replay(transient, ARRAY_SIZE(transient), true, "");
    assert(!dfu_requests && !touches && last_led_pattern == SYS_LED_PATTERN_ONESHOT_POWERON);

    const struct timed_input cancelled[] = {{510, CONFIG_LOW}, {550, UNPLUG}, {650, UP}};
    replay(cancelled, ARRAY_SIZE(cancelled), true, "");
    assert(!dfu_requests && !touches);

    const struct timed_input reconnect[] = {
        {700, CONFIG_HIGH}, {720, RECONFIGURE_LOW}, {730, MISSED_OPEN},
        {1800, RESET}, {1900, CONFIG_HIGH}, {2000, UNPLUG},
    };
    REPLAY(reconnect, "");
    assert(!touches && !closes && stops == 3 && opens == 3);
    assert(open_at[0] == 700 && open_at[1] == 1720 && open_at[2] == 1900);

#if DFU_EXISTS
    /* A busy scan queue cannot postpone configuration, touch or confirmation. */
    const struct timed_input busy[] = {
        {10, DOWN}, {70, UP}, {1200, CONFIG_HIGH}, {1250, DTR_LOW}, {1300, UNPLUG},
    };
    worker_busy_until = 60000;
    REPLAY(busy, "S");
    worker_busy_until = 0;
    assert(opens == 1 && open_at[0] == 1200 && button_action_at == 61000);
#ifdef TEST_MCUBOOT
    assert(confirms == 1 && confirmed_at == 60000 && !touches);
#else
    assert(touches == 1 && touch_at == 1250);
#endif
#endif
}

static void snapshot_and_button(void) {
    pin_pressed = true;
    for (unsigned marker = 0; marker < 256; marker++) {
        for (unsigned vbus = 0; vbus < 2; vbus++) {
            uint32_t raw = 0x100u | (vbus ? POWER_RESETREAS_VBUS_Msk : 0);
            power_regs.GPREGRET = marker;
            power_regs.GPREGRET2 = marker ^ 0xA5u;
            static const uint32_t versions[] = {0, 1, 0x10203, 0xffffff, 0x1000000, 0xffffffff};
            uint32_t version = versions[marker % ARRAY_SIZE(versions)];
            timer_regs.CC[0] = version;
            timer_regs.CC[1] = capability_token;
            RESET_REGISTER = raw;
            assert(sys_reset_reason_init() == 0);
            /* A plain host register records the exact W1C write, not its HW effect. */
            assert(RESET_REGISTER == raw);
            assert(timer_regs.CC[0] == version);
            timer_regs.CC[0] = 0x123456;
#ifdef TEST_UF2
            assert(sys_uf2_version() == (version <= 0xffffff ? version : 0));
            assert(timer_regs.CC[1] == 0);
            printk_buf[0] = '\0';
            sys_print_bootloader();
            if (version != 0 && version <= 0xffffff) {
                char expected_bl[64];
                snprintf(expected_bl, sizeof(expected_bl), "Bootloader: UF2 Bootloader %u.%u.%u\n",
                         version >> 16, (version >> 8) & 0xffu, version & 0xffu);
                assert(strcmp(printk_buf, expected_bl) == 0);
            } else {
                assert(strcmp(printk_buf, "Bootloader: UF2 Bootloader (version unknown)\n") == 0);
            }
#else
            assert(sys_uf2_version() == 0);
            assert(timer_regs.CC[1] == capability_token);
            printk_buf[0] = '\0';
            sys_print_bootloader();
#ifdef TEST_MCUBOOT
            assert(strcmp(printk_buf, "Bootloader: MCUboot\n") == 0);
#else
            assert(strcmp(printk_buf, "Bootloader: None\n") == 0);
#endif
#endif
            assert(power_regs.GPREGRET2 == (marker ^ 0xA5u));
            /* Later ESB timer writes must neither grant nor revoke support. */
            timer_regs.CC[1] = recovery_capable ? 0 : 0x52435631u;
            uint32_t expected = raw;
#ifdef TEST_UF2
            if (recovery_capable && (marker == 0xE1 || marker == 0xE2))
                expected |= POWER_RESETREAS_DOG_Msk;
#endif
            assert(boot_reset_reason == expected && power_regs.GPREGRET == marker);
            RESET_REGISTER = 0; /* W1C hardware effect before the later button init. */
            button_held_from_init = false;
            pin_reads = 0;
            assert(sys_button_init() == 0);
            assert(button_held_from_init == !vbus && pin_reads == !vbus);
        }
    }
}
static void markers_and_uptime(void) {
    pin_pressed = false;
    for (unsigned marker = 0; marker < 256; marker++) {
        power_regs.GPREGRET = marker;
        power_regs.GPREGRET2 = marker ^ 0xA5u;
        sys_skip_dfu_marker();
#ifdef TEST_UF2
        assert(power_regs.GPREGRET == (marker ? marker : 0x6D));
#else
        assert(power_regs.GPREGRET == marker);
#endif
        const int64_t starts[] = {0, 59999, 60000, 90000};
        for (unsigned start = 0; start < sizeof(starts)/sizeof(starts[0]); start++) {
        power_regs.GPREGRET = marker;
        now = starts[start];
        sleep_marker = marker;
        run_main();
#ifdef TEST_LEGACY
        assert(now == usb_at);
#else
        assert(now == (starts[start] < 60000 ? 60000 : starts[start]));
#endif
#ifdef TEST_UF2
        assert(power_regs.GPREGRET ==
               ((recovery_capable && (marker == 0xE1 || marker == 0xE2)) ? 0 : marker));
#else
        assert(power_regs.GPREGRET == marker);
#endif
        assert(power_regs.GPREGRET2 == (marker ^ 0xA5u));
#ifdef TEST_MCUBOOT
        assert(confirms == 1);
#else
        assert(confirms == 0);
#endif
        }
    }
#ifdef TEST_MCUBOOT
    confirmed = true;
    now = 60000;
    run_main();
    assert(confirms == 0);
    confirmed = false;
    confirm_error = -1;
    run_main();
    assert(confirms == 1);
    confirm_error = 0;
#endif
#ifdef TEST_UF2
    const uint32_t pending[] = {0x57, 0xA8, 0x4E, 0xE3};
    for (unsigned i = 0; i < sizeof(pending)/sizeof(pending[0]); i++) {
        power_regs.GPREGRET = 0xE2;
        if (recovery_capable) {
            inject_marker = pending[i];
        } else {
            power_regs.GPREGRET = pending[i];
        }
        sys_mark_boot_success();
        assert(power_regs.GPREGRET == pending[i] && locks == 0);
        assert(inject_marker == 0);
    }
#endif
}
static void fatal(bool before_kernel, uint32_t expected_reset_reason) {
    const struct arch_esf frame = { .basic = { .pc = 0x10203040u, .lr = 0x50607080u } };
    pre_kernel = before_kernel;
    assert(boot_reset_reason == expected_reset_reason);
    for (unsigned marker = 0; marker < 256; marker++) {
        for (unsigned has_frame = 0; has_frame < 2; has_frame++) {
            const struct arch_esf *esf = has_frame ? &frame : NULL;
            unsigned int reason = has_frame ? (0xCAFE0000u | marker) : 42;
            power_regs.GPREGRET = marker;
            power_regs.GPREGRET2 = marker ^ 0xA5u;
            barriers = panics = logs = reboots = 0;
            if (!setjmp(reboot_exit)) k_sys_fatal_error_handler(reason, esf);
            assert(reboots == 1 && locks == 0);
#ifdef TEST_UF2
            assert(power_regs.GPREGRET == (recovery_capable ? 0xE3u : 0x57u));
            assert(barriers == 1 && panics == 0 && logs == 0);
#else
            assert(power_regs.GPREGRET == marker && barriers == 0 && panics == 1 && logs == 1);
#endif
            assert(power_regs.GPREGRET2 == (marker ^ 0xA5u));
            const struct sys_fatal_record *record = sys_last_fatal();
            assert(record != NULL);
            assert(record->reason == reason);
            assert(record->pc == (esf ? frame.basic.pc : 0));
            assert(record->lr == (esf ? frame.basic.lr : 0));
            assert(record->thread == (before_kernel ? 0u : THREAD_SENTINEL));
            assert(record->reset_reason == expected_reset_reason);
        }
    }
}
int main(void) {
    /* Fatal before PRE_KERNEL_1 must use legacy fallback, even with a token. */
    timer_regs.CC[1] = 0x52435631u;
    fatal(true, 0);
    const uint32_t tokens[] = {
        0, 0x52435630u, 0x52435632u, 0xFFFFFFFFu, 0x00005631u, 0x52435631u, 0
    };
    for (unsigned i = 0; i < sizeof(tokens)/sizeof(tokens[0]); i++) {
        capability_token = tokens[i];
#ifdef TEST_UF2
        recovery_capable = capability_token == 0x52435631u;
#endif
        snapshot_and_button();
        markers_and_uptime();
        fatal(true, 0x100u | POWER_RESETREAS_VBUS_Msk);
        fatal(false, 0x100u | POWER_RESETREAS_VBUS_Msk);
    }
    button_gestures_during_shutdown();
    button_gestures();
    usb_and_boot_hold();
    puts("receiver recovery: markers, fatal, gestures, USB boot hold, CDC touch and 60s confirmation passed");
    return 0;
}
