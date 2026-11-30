/* NVMC effects only; copy, compare, settings writes and reset requests come from firmware. */
#define NVMC_CONFIG_WEN_Ren 0u
#define NVMC_CONFIG_WEN_Wen 1u
#define NVMC_CONFIG_WEN_Een 2u
#define SCB_AIRCR_VECTKEY_Pos 16u
#define SCB_AIRCR_SYSRESETREQ_Msk 4u
#define SCB_AIRCR_PRIGROUP_Msk 0x700u
static struct { uint32_t READY, CONFIG; } nvmc = { .READY = 1 };
static struct { uint32_t AIRCR; } scb;
static struct { uint32_t CTRL; } mpu;
#define NRF_NVMC (&nvmc)
#define SCB (&scb)
#define MPU (&mpu)
#define __ISB() ((void)0)
#define __disable_irq() ((void)0)
#define DIV_ROUND_UP(n,d) (((n)+(d)-1)/(d))

static void model_reset(void);
static void __DSB(void) {
    if (scb.AIRCR & SCB_AIRCR_SYSRESETREQ_Msk) model_reset();
}

static const uint32_t initial_settings[] = {
    0x12340001, 0x5a5a00fe, 0x1234, 0x3000, 0xa000, 0x9000, 0x28000,
};
#define MODEL_SETTINGS_ADDR (sizeof(flash_memory)-4096u)
static unsigned settings_erases, settings_writes, fail_settings_erase;
static uint32_t settings_writes_at[14];
static uint32_t fail_word_addr;
static unsigned fail_word_on_settings_erase;

static void model_erase(uint32_t addr) {
    assert(nvmc.CONFIG == NVMC_CONFIG_WEN_Een);
    if (addr == MODEL_SETTINGS_ADDR && ++settings_erases == fail_settings_erase) return;
    erase_flash(addr, 4096);
}

static void model_program(volatile uint32_t *dst, uint32_t word) {
    assert(nvmc.CONFIG == NVMC_CONFIG_WEN_Wen);
    uint32_t addr = (volatile uint8_t *)dst - flash_memory;
    assert(addr % 4 == 0 && addr + 4 <= sizeof(flash_memory));
    if (addr >= MODEL_SETTINGS_ADDR) {
        assert(settings_writes < ARRAY_SIZE(settings_writes_at));
        settings_writes_at[settings_writes++] = addr - MODEL_SETTINGS_ADDR;
    }
    if (addr == fail_word_addr && settings_erases == fail_word_on_settings_erase) return;
    assert((*dst & word) == word);
    *dst = word;
}

static void seed_settings(void) {
    memset(flash_memory + MODEL_SETTINGS_ADDR, 0x5a, 4096);
    memcpy(flash_memory + MODEL_SETTINGS_ADDR, initial_settings, sizeof(initial_settings));
}

static void assert_settings(uint32_t marker, uint32_t image_size) {
    uint32_t expected[ARRAY_SIZE(initial_settings)];
    memcpy(expected, initial_settings, sizeof(expected));
    expected[0] = marker;
    expected[1] = 0x5a5a00ff;
    expected[2] = image_size;
    assert(!memcmp(flash_memory + MODEL_SETTINGS_ADDR, expected, sizeof(expected)));
    for (size_t i = MODEL_SETTINGS_ADDR + sizeof(expected); i < sizeof(flash_memory); i++) {
        assert(flash_memory[i] == 0xff);
    }
}

static void assert_settings_marker_last(unsigned records) {
    assert(settings_erases == records && settings_writes == records * 7);
    for (unsigned r = 0; r < records; r++) {
        uint32_t written = 0;
        for (unsigned i = 0; i < 6; i++) {
            unsigned word = settings_writes_at[r*7+i] / 4;
            assert(word > 0 && word < 7);
            written |= 1u << word;
        }
        assert(written == 0x7e && settings_writes_at[r*7+6] == 0);
    }
}
