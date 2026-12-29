#define BUILD_ASSERT _Static_assert
#define DT_NODE_HAS_STATUS(node, status) 1
#define GPIO_ACTIVE_LOW 1
#define DT_GPIO_FLAGS(node, prop) (VARIANT == 5 ? GPIO_ACTIVE_LOW : 0)
#define NRF_DT_GPIOS_TO_PSEL(node, prop) 41
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define __aligned(n) __attribute__((aligned(n)))
#define __DMB() atomic_thread_fence(memory_order_seq_cst)
#define NRF_PWM_PIN_NOT_CONNECTED UINT32_MAX
#define PWM_DECODER_MODE_Pos 8
#define PWM_SHORTS_SEQEND0_STOP_Msk BIT(0)
#define NRF_PWM0 (&regs)
enum { NRF_PWM_CLK_16MHz = 0, NRF_PWM_MODE_UP = 0, NRF_PWM_LOAD_COMMON = 0, NRF_PWM_STEP_AUTO = 0 };
enum { NRF_GPIO_PIN_DIR_OUTPUT, NRF_GPIO_PIN_INPUT_DISCONNECT, NRF_GPIO_PIN_NOPULL,
       NRF_GPIO_PIN_S0S1, NRF_GPIO_PIN_NOSENSE };
typedef struct {
    uint32_t EVENTS_SEQEND[1], EVENTS_STOPPED, EVENTS_LOOPSDONE, TASKS_SEQSTART[1], TASKS_STOP;
    uint32_t ENABLE, SHORTS, DECODER, LOOP, MODE, PRESCALER, COUNTERTOP;
    struct { uint32_t OUT[4]; } PSEL;
    struct { uintptr_t PTR; uint32_t CNT, REFRESH, ENDDELAY; } SEQ[1];
} NRF_PWM_Type;
static NRF_PWM_Type regs;
static enum { PWM_OK, NO_SEQEND, NO_AUTO_STOP, NO_STOPPED } missing_event;
static bool pause_at_stop, pin_low, pin_ready, transferring;
static uint32_t wire_grb;

static void nrf_gpio_pin_clear(unsigned pin)
{
    CHECK(pin == 41);
    pin_low = true;
}
static void nrf_gpio_cfg(unsigned pin, int dir, int input, int pull, int drive, int sense)
{
    CHECK(pin == 41 && pin_low && dir == NRF_GPIO_PIN_DIR_OUTPUT);
    CHECK(input == NRF_GPIO_PIN_INPUT_DISCONNECT && pull == NRF_GPIO_PIN_NOPULL);
    CHECK(drive == NRF_GPIO_PIN_S0S1);
    CHECK(sense == NRF_GPIO_PIN_NOSENSE);
    pin_ready = VARIANT == 5;
}
static void k_busy_wait(unsigned us)
{
    CHECK(pin_low && us == 320 && VARIANT == 4);
    pin_ready = true;
}
static void check_pixel_idle(void)
{
    CHECK(!transferring && !regs.ENABLE && pin_low);
    CHECK(!regs.TASKS_STOP && !regs.TASKS_SEQSTART[0]);
    CHECK(regs.PSEL.OUT[0] == NRF_PWM_PIN_NOT_CONNECTED);
}
static void decode_pixel(void)
{
    const unsigned lead = VARIANT == 5 ? 224 : 8;
    const uint16_t idle = VARIANT == 5 ? 0 : 0x8000;
    const uint16_t zero = VARIANT == 5 ? 0x0005 : 0x8004;
    const uint16_t one = VARIANT == 5 ? 0x000c : 0x800c;
    const uint16_t *words = (const uint16_t *)regs.SEQ[0].PTR;
    CHECK(words && !(regs.SEQ[0].PTR & 3) && regs.SEQ[0].CNT == lead + 24 + 224);
    CHECK(!regs.SEQ[0].REFRESH && !regs.SEQ[0].ENDDELAY);
    CHECK(regs.SHORTS == PWM_SHORTS_SEQEND0_STOP_Msk && !regs.LOOP && !regs.DECODER);
    CHECK(regs.MODE == NRF_PWM_MODE_UP && regs.PRESCALER == NRF_PWM_CLK_16MHz);
    CHECK(regs.COUNTERTOP == 23);
    wire_grb = 0;
    for (unsigned i = 0; i < regs.SEQ[0].CNT; i++) {
        if (i < lead || i >= lead + 24) {
            CHECK(words[i] == idle);
        } else {
            CHECK(words[i] == zero || words[i] == one);
            wire_grb = (wire_grb << 1) | (words[i] == one);
        }
    }
    pwm_calls++;
    last_frame_black = wire_grb == 0;
    if (last_frame_black) black_frames++;
}

static bool pwm_event(const volatile uint32_t *event_reg, unsigned timeout_us)
{
    CHECK(event_reg == &regs.EVENTS_STOPPED);
    CHECK(timeout_us == 2000 && pin_ready && (current == NULL || current == &worker));
    CHECK(regs.ENABLE == 1 && regs.PSEL.OUT[0] == 41);
    if (!transferring) {
        CHECK(regs.TASKS_SEQSTART[0] == 1 && !regs.TASKS_STOP);
        CHECK(!regs.EVENTS_SEQEND[0] && !regs.EVENTS_STOPPED && !regs.EVENTS_LOOPSDONE);
        regs.TASKS_SEQSTART[0] = 0;
        transferring = true;
        pin_low = false;
        decode_pixel();
        regs.EVENTS_SEQEND[0] = missing_event != NO_SEQEND;
        if (missing_event == NO_AUTO_STOP || missing_event == NO_STOPPED) return false;
        if (pause_at_stop) yield_event(EV_PWM_STOP);
    } else {
        CHECK(!regs.SHORTS && regs.TASKS_STOP == 1 && !regs.EVENTS_STOPPED);
        regs.TASKS_STOP = 0;
    }
    transferring = false;
    regs.EVENTS_STOPPED = missing_event != NO_STOPPED;
    return *event_reg != 0;
}
#define WAIT_FOR(expr, timeout_us, delay_stmt) pwm_event(&(expr), timeout_us)
