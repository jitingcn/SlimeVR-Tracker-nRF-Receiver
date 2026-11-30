#include <setjmp.h>

#define CONFIG_RECEIVER_OTA_RAM_ENGINE 1
#define DT_REG_ADDR(x) 0x20000000u
#define DT_REG_SIZE(x) (TEST_52833 ? 0x20000u : 0x40000u)
static bool nrf52_errata_199(void) { return false; }
static _Alignas(4) uint8_t flash_memory[FLASH_SIZE];
static unsigned erases;
static void erase_flash(uint32_t addr, size_t size) {
    assert(addr % 4096 == 0 && size % 4096 == 0 && addr + size <= sizeof(flash_memory));
    memset(flash_memory + addr, 0xff, size);
    erases++;
}
/* NVMC_MODEL */
static struct { uint32_t GPREGRET; } power;
#define NRF_POWER (&power)
static jmp_buf reset_requested;
static void model_reset(void) { longjmp(reset_requested, 1); }

/* PRODUCTION_SOURCE */

static unsigned engine_launches;
bool rcv_ota_ram_engine_run(const struct rcv_ota_ram_params *params) {
    assert(params->flash_base == 0x1000 && params->settings_addr == MODEL_SETTINGS_ADDR);
    assert(params->in_ep == 1 && params->out_ep == 2);
    engine_launches++;
    return false; /* Only the ARM takeover launcher is outside the host probe. */
}

static void ram_acl(void) {
    uint8_t report[64] = {HID_OTA_BEGIN, RECEIVER_OTA_ID};
    sys_put_le32(4097, report + 2);
    sys_put_be16(69, report + 10);
    report[12] = OTA_PROTOCOL_VERSION;
    memcpy(report + 13, CONFIG_BOARD, sizeof(CONFIG_BOARD));
    uint32_t access[] = { ACL_ACL_PERM_READ_Msk, ACL_ACL_PERM_WRITE_Msk, 0 };
    for (size_t i = 0; i < ARRAY_SIZE(access); i++) {
        acl.ACL[0] = (typeof(acl.ACL[0])){MODEL_SETTINGS_ADDR, 4096, access[i]};
        receiver_ota_process_hid(report, sizeof(report));
        assert(!radio_owned && !receiver_ota_is_active() && !erases);
        if (access[i]) {
            assert(last_status[2] == OTA_STATUS_FLASH_ERROR);
            assert(!raw_stop_calls && !engine_launches && !endpoint_checks);
        } else {
            assert(last_status[2] == OTA_STATUS_ERROR);
            assert(raw_stop_calls == 1 && engine_launches == 1 && endpoint_checks == 1);
        }
    }
}

static bool activate_ram(struct engine_ctx *ctx) {
    if (setjmp(reset_requested)) return true;
    handle_activate(ctx);
    return false;
}

static uint16_t bootloader_crc(const uint8_t *image, size_t size) {
    uint16_t crc = 0xffffu;
    for (size_t i = 0; i < size; i++) {
        crc ^= (uint16_t)image[i] << 8;
        for (unsigned bit = 0; bit < 8; bit++) crc = (crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0);
    }
    return crc;
}

static void ram_activation(const char *name) {
    enum { IMAGE_SIZE = 4096 + 13 };
    const uint32_t base = RCV_OTA_FLASH_BASE;
    uint8_t image[IMAGE_SIZE];
    _Alignas(4) uint8_t page0[4096], page[4096];
    struct engine_ctx ctx = {
        .image_size = sizeof(image), .base = base, .flash_end = RCV_OTA_FLASH_END,
        .settings_addr = RCV_OTA_BOOTLOADER_SETTINGS_ADDR,
        .sram_base = DT_REG_ADDR(0), .sram_end = DT_REG_ADDR(0) + DT_REG_SIZE(0),
        .page0 = page0, .page = page,
    };
    for (size_t i = 0; i < sizeof(image); i++) image[i] = i * 37 + 3;
    sys_put_le32(ctx.sram_end, image);
    sys_put_le32(base + 9, image + 4);
    ctx.image_crc32 = crc32_ieee_update(0, image, sizeof(image));
    seed_settings();
    memset(flash_memory + base, 0x42, 3 * 4096);
    for (size_t offset = 0; offset < sizeof(image); offset += 60) {
        uint8_t report[64] = {HID_OTA_DATA, RECEIVER_OTA_ID};
        size_t length = MIN(sizeof(image) - offset, 60);
        sys_put_be16(offset / 60, report + 2);
        memcpy(report + 4, image + offset, length);
        handle_data(&ctx, report, length + 4);
    }
    handle_verify(&ctx);
    assert(ctx.verified && ctx.flash_touched && ctx.status == OTA_STATUS_VERIFY_OK);
    assert(erases == 2 && !settings_erases && flash_memory[base] == 0xff);
    assert(!memcmp(flash_memory + base + 4096, image + 4096, 13));
    for (size_t i = base + sizeof(image); i < base + 2 * 4096; i++) assert(flash_memory[i] == 0xff);
    assert(flash_memory[base + 2 * 4096] == 0x42);
    assert(!memcmp(flash_memory + MODEL_SETTINGS_ADDR, initial_settings, sizeof(initial_settings)));

    if (!strcmp(name, "ram_settings_erase_error")) {
        fail_settings_erase = 1;
        assert(!activate_ram(&ctx));
        assert(!settings_writes && flash_memory[base] == 0xff);
        assert(!memcmp(flash_memory + MODEL_SETTINGS_ADDR, initial_settings, sizeof(initial_settings)));
    } else if (!strcmp(name, "ram_app_program_error")) {
        fail_word_addr = base + 4;
        fail_word_on_settings_erase = 1;
        assert(!activate_ram(&ctx));
        assert_settings_marker_last(1);
        assert_settings(0xffff00ff, sizeof(image));
        assert(sys_get_le32(flash_memory + base + 4) == UINT32_MAX);
    } else if (!strcmp(name, "ram_settings_program_error")) {
        fail_word_addr = MODEL_SETTINGS_ADDR + 8;
        fail_word_on_settings_erase = 2;
        assert(!activate_ram(&ctx));
        assert(settings_erases == 2 && settings_writes == 13);
        assert(sys_get_le32(flash_memory + MODEL_SETTINGS_ADDR) == UINT32_MAX);
        assert(!memcmp(flash_memory + base, image, sizeof(image)));
    } else {
        assert(!strcmp(name, "ram_settings_ok"));
        assert(activate_ram(&ctx));
        assert(ctx.status == OTA_STATUS_COMPLETE && !power.GPREGRET);
        assert_settings_marker_last(2);
        assert_settings(((uint32_t)bootloader_crc(image, sizeof(image)) << 16) | 1u, sizeof(image));
        assert(!memcmp(flash_memory + base, image, sizeof(image)));
        return;
    }
    assert(ctx.failed && ctx.status == OTA_STATUS_FLASH_ERROR);
}

int main(int argc, char **argv) {
    assert(argc == 2);
    memset(flash_memory, 0xff, sizeof(flash_memory));
    if (!strcmp(argv[1], "ram_acl")) ram_acl();
    else ram_activation(argv[1]);
    printf("PASS %s nrf52833=%d\n", argv[1], TEST_52833);
}
