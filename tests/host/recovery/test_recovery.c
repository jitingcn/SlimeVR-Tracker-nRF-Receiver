#include <assert.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <setjmp.h>
#include <string.h>

#define ARG_UNUSED(x) (void)(x)
#define CODE_UNREACHABLE __builtin_unreachable()
#define SYS_REBOOT_COLD 0
#define K_MSEC(x) (x)
#define K_FOREVER (-1)
#define ARRAY_SIZE(array) (sizeof(array) / sizeof((array)[0]))
#ifndef TEST_GENERATED_CONFIG
#define CONFIG_BOARD_HAS_NRF5_BOOTLOADER 0
#ifdef TEST_UF2
#define CONFIG_SOC_SERIES_NRF52 1
#define CONFIG_BUILD_OUTPUT_UF2 1
#elif defined(TEST_LEGACY)
#define CONFIG_SOC_SERIES_NRF52 1
#define CONFIG_BUILD_OUTPUT_UF2 0
#else
#define CONFIG_SOC_SERIES_NRF52 0
#define CONFIG_BUILD_OUTPUT_UF2 0
#define CONFIG_BOOTLOADER_MCUBOOT 1
#endif
#endif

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
static unsigned sleeps, led_calls;
static bool confirmed;
static int confirm_error;
static int64_t k_uptime_get(void) { return now; }
static void k_sleep(int64_t ms) {
    assert(ms > 0 && now < 60000 && ms == 60000 - now);
    assert(power_regs.GPREGRET == sleep_marker && led_calls > 0);
    sleeps++;
    now += ms;
}
static void k_msleep(unsigned ms);
struct k_sem { bool given; };
#define K_SEM_DEFINE(name, initial, limit) struct k_sem name = {.given = (initial)}
static void k_sem_give(struct k_sem *sem) { sem->given = true; }
static int k_sem_take(struct k_sem *sem, int64_t ms);
static bool boot_is_img_confirmed(void) { assert(now >= 60000); return confirmed; }
static int boot_write_img_confirmed(void) { confirms++; return confirm_error; }
enum {
    SYS_LED_PATTERN_ACTIVE_PERSIST, SYS_LED_PRIORITY_SYSTEM,
    SYS_LED_PATTERN_ON, SYS_LED_PRIORITY_BOOT, SYS_LED_PATTERN_LONG,
    SYS_LED_PRIORITY_HIGHEST, SYS_LED_PATTERN_ONESHOT_COMPLETE,
    SYS_LED_PATTERN_ONESHOT_POWERON, SYS_LED_PATTERN_OFF,
    SYS_LED_PATTERN_ONESHOT_POWEROFF, SYS_LED_PATTERN_ONESHOT_PROGRESS,
    SYS_STATUS_BUTTON_PRESSED,
};
static int last_led_pattern;
static bool button_status, pin_pressed;
static unsigned dfu_requests;
static int64_t dfu_at;
static struct { int64_t at; int pattern; } led_history[6];
static void set_led(int pattern, int priority) {
    assert(!locks);
    if (led_calls < ARRAY_SIZE(led_history)) {
        led_history[led_calls].at = now;
        led_history[led_calls].pattern = pattern;
    }
    (void)priority; led_calls++;
    last_led_pattern = pattern;
}
static void set_status(int status, bool enabled) {
    assert(!locks && status == SYS_STATUS_BUTTON_PRESSED);
    button_status = enabled;
}
static bool button_read(void) { return pin_pressed; }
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
    assert(!locks && button_action_count + 1 < ARRAY_SIZE(button_actions));
    button_actions[button_action_count++] = action;
    button_actions[button_action_count] = '\0';
    button_action_at = now;
}
static int esb_clear_result;
static int esb_clear(void) { record_button_action('C'); return esb_clear_result; }
static void esb_finish_pair(void) { record_button_action('E'); }
static void esb_start_pairing(void) { record_button_action('P'); }
static void sys_enter_dfu(bool ota) { assert(!locks && !ota); dfu_requests++; dfu_at = now; }

struct device;
struct gpio_callback { int unused; };
static struct gpio_callback button_cb_data;
static const struct { void *port; unsigned pin; } button0 = {NULL, 3};
static bool button_held_from_init;
static unsigned pin_reads;
#define GPIO_INPUT 0
#define GPIO_INT_EDGE_BOTH 1
#define BIT(x) (1u << (x))
#define gpio_pin_configure_dt(pin, mode) ((void)(pin), (void)(mode))
#define gpio_pin_interrupt_configure_dt(pin, mode) ((void)(pin), (void)(mode))
#define gpio_init_callback(cb, fn, mask) ((void)(cb), (void)(mask))
#define gpio_add_callback(port, cb) ((void)(port), (void)(cb))
#define gpio_pin_get_dt(pin) ((void)(pin), ++pin_reads, 1)
#include "production.inc"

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

static jmp_buf button_exit;

struct timed_button_edge {
    int64_t at;
    bool pressed;
};
static const struct timed_button_edge *replay_edges;
static size_t replay_count, replay_next;
static int64_t replay_end;

static void button_replay_until(int64_t end) {
    while (replay_next < replay_count && replay_edges[replay_next].at <= end) {
        const struct timed_button_edge *edge = &replay_edges[replay_next++];
        assert(edge->at >= now);
        now = edge->at;
        button_edge(edge->pressed);
    }
    now = end;
}

static void k_msleep(unsigned ms) {
    assert(!locks && ms == 1000);
    button_replay_until(now + ms);
}

static int k_sem_take(struct k_sem *sem, int64_t ms) {
    assert(!locks && button_status == pin_pressed);
    assert(now != 0 || ms == K_FOREVER);
    if (!sem->given) {
        bool have_edge = replay_next < replay_count;
        if (ms == K_FOREVER && !have_edge) {
            longjmp(button_exit, 1);
        }
        int64_t end = ms == K_FOREVER ? replay_edges[replay_next].at : now + ms;
        assert(end > now && end <= replay_end);
        if (have_edge && replay_edges[replay_next].at < end) {
            end = replay_edges[replay_next].at;
        }
        button_replay_until(end);
    }
    bool given = sem->given;
    sem->given = false;
    return given ? 0 : -1;
}

static void button_replay(const struct timed_button_edge *edges, size_t count,
                         const char *actions) {
    assert(!button_status && !pin_pressed);
    now = 0;
    button_action_count = 0;
    button_actions[0] = '\0';
    dfu_requests = 0;
    led_calls = 0;
    replay_edges = edges;
    replay_count = count;
    replay_next = 0;
    replay_end = edges[count - 1].at + 2200;
    button_wake_sem.given = false;
    if (!setjmp(button_exit)) button_thread();
    assert(replay_next == replay_count && !button_status && !pin_pressed);
    assert(strcmp(button_actions, actions) == 0);
}

static void button_gestures(void) {
    const struct timed_button_edge triple[] = {
        {10, true}, {60, false}, {61, true}, {112, false},
        {1050, true}, {1112, false}, {1200, true}, {1260, false},
    };
    button_replay(triple, ARRAY_SIZE(triple), "P");
    assert(button_action_at == 2261);

    const struct timed_button_edge clear[] = {{10, true}, {5010, false}};
    button_replay(clear, ARRAY_SIZE(clear), "C");
    assert(button_action_at == 5010 && led_calls == ARRAY_SIZE(led_history));
    for (size_t i = 0; i < ARRAY_SIZE(led_history) - 1; i++) {
        assert(led_history[i].at == 10 + (int64_t)i * 1000);
        assert(led_history[i].pattern == (i % 2 ? SYS_LED_PATTERN_OFF : SYS_LED_PATTERN_ON));
    }
    assert(last_led_pattern == SYS_LED_PATTERN_ONESHOT_COMPLETE);

    esb_clear_result = -1;
    button_replay(clear, ARRAY_SIZE(clear), "C");
    assert(last_led_pattern == SYS_LED_PATTERN_OFF);
    esb_clear_result = 0;

    const struct timed_button_edge dfu[] = {
        {10, true}, {10010, false}, {10010, true}, {21011, false},
    };
    button_replay(dfu, ARRAY_SIZE(dfu), "");
#if DFU_EXISTS
    assert(dfu_requests == 1 && dfu_at == 20010);
#else
    assert(dfu_requests == 0);
#endif
}

static void button_gestures_during_shutdown(void) {
    const struct timed_button_edge triple[] = {
        {10, true}, {70, false}, {1130, true}, {1190, false},
        {1260, true}, {1320, false}, {1390, true}, {1450, false},
    };
    button_replay(triple, ARRAY_SIZE(triple), "SP");
    assert(button_action_at == 2451);

    struct timed_button_edge boundary[] = {
        {10, true}, {70, false}, {1130, true}, {1190, false},
        {2110, true}, {2190, false}, {2260, true}, {2320, false},
    };
    button_replay(boundary, ARRAY_SIZE(boundary), "SP");
    boundary[5].at++;
    button_replay(boundary, ARRAY_SIZE(boundary), "SSE");

    const struct timed_button_edge hold[] = {
        {10, true}, {70, false}, {1130, true}, {6130, false},
        {6250, true}, {6300, false},
    };
    button_replay(hold, ARRAY_SIZE(hold), "SC");

    struct timed_button_edge overflow[2 + 2 * (ARRAY_SIZE(button_releases) + 1) + 6] = {
        {10, true}, {70, false},
    };
    size_t n = 2;
    for (size_t i = 0; i <= ARRAY_SIZE(button_releases); i++) {
        overflow[n++] = (struct timed_button_edge){1130 + 70 * i, true};
        overflow[n++] = (struct timed_button_edge){1190 + 70 * i, false};
    }
    overflow[n++] = (struct timed_button_edge){2200, true};
    overflow[n++] = (struct timed_button_edge){2260, false};
    overflow[n++] = (struct timed_button_edge){3200, true};
    overflow[n++] = (struct timed_button_edge){3260, false};
    overflow[n++] = (struct timed_button_edge){4250, true};
    overflow[n++] = (struct timed_button_edge){4310, false};
    button_replay(overflow, n, "SS");
    assert(button_action_at == 6311);
}

static void snapshot_and_button(void) {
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
        confirms = sleeps = led_calls = 0;
        sleep_marker = marker;
        assert(receiver_main() == 0);
        assert(locks == 0);
#ifdef TEST_LEGACY
        assert(now == starts[start] && sleeps == 0);
#else
        assert(now == (starts[start] < 60000 ? 60000 : starts[start]));
        assert(sleeps == (starts[start] < 60000));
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
    confirms = 0;
    now = 60000;
    assert(receiver_main() == 0 && confirms == 0);
    confirmed = false;
    confirm_error = -1;
    confirms = 0;
    assert(receiver_main() == 0 && confirms == 1);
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
    puts("receiver recovery: runtime capability, timer reuse, snapshot/button, "
         "60s acknowledgment, pending requests, early/final fatal, button gestures passed");
    return 0;
}
