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
static int flash_erase(const struct device *d, uint32_t addr, size_t size) {
    (void)d;
    erase_flash(addr, size);
    return 0;
}
static int flash_write(const struct device *d, uint32_t addr, const void *p, size_t size) {
    (void)d;
    assert((addr & 3u) == 0u && (size & 3u) == 0u);
    assert(addr <= sizeof(flash_memory) && size <= sizeof(flash_memory) - addr);
    const uint8_t *src = p;
    for (size_t i = 0; i < size; i++) {
        assert((flash_memory[addr + i] & src[i]) == src[i]);
        flash_memory[addr + i] &= src[i];
    }
    return 0;
}
static int flash_read(const struct device *d, uint32_t addr, void *p, size_t size) {
    (void)d;
    assert(addr <= sizeof(flash_memory) && size <= sizeof(flash_memory) - addr);
    memcpy(p, flash_memory + addr, size);
    return 0;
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
    assert(receiver_ota_is_active() && dc_owner == DC_OTA_RECEIVER);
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
            assert(dc_owner == DC_OTA_NONE && releases == 1);
            dc_pending = true;
            receiver_ota_process_hid(report, sizeof(report));
            assert(last_status[2] == OTA_STATUS_ERROR && last_status[11] == OTA_BEGIN_DETAIL_BUSY);
            assert(!receiver_ota_is_active() && !radio_owned && engine_launches == 1);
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

static void ram_bl_cases(bool reject_case) {
    const uint32_t img_size = RCV_OTA_BL_CONFIG_OFFSET + 0x53u;
    static uint8_t img[RCV_OTA_BL_IMAGE_MAX_SIZE];
    bl_model_seed_device(RCV_OTA_FLASH_BASE, "nRF52-RamReceiver", 0x239A00B3u);
    uint8_t saved_settings[RCV_OTA_FLASH_PAGE_SIZE];
    memcpy(saved_settings, flash_memory + RCV_OTA_BL_SETTINGS_ADDR, sizeof(saved_settings));
    erases = 0;

    uint8_t begin_pkt[64] = {HID_OTA_BEGIN, RECEIVER_OTA_ID};
    begin_pkt[12] = OTA_PROTOCOL_VERSION;
    sys_put_be16((uint16_t)(RCV_OTA_BL_REGION_START >> 12), begin_pkt + 61);

    if (reject_case) {
        bl_model_build_image(img, img_size, "nRF52-WrongBoard", 0x239A00B3u, 0x33u);
        uint32_t crc = crc32_ieee_update(0, img, img_size);
        sys_put_le32(img_size, begin_pkt + 2);
        sys_put_le32(crc, begin_pkt + 6);
        sys_put_be16((uint16_t)((img_size + 59u) / 60u), begin_pkt + 10);

        /* Wrong board target rejected without wedging receiver_ota_is_active(). */
        memcpy(begin_pkt + 13, "other_board", 12);
        receiver_ota_process_hid(begin_pkt, sizeof(begin_pkt));
        assert(last_status[2] == OTA_STATUS_BOARD_MISMATCH && !receiver_ota_is_active());

        /* Matching board target, mismatched staged Board-ID rejected at VERIFY. */
        memset(begin_pkt + 13, 0, 48);
        memcpy(begin_pkt + 13, CONFIG_BOARD, sizeof(CONFIG_BOARD));
        dc_pending = true;
        receiver_ota_process_hid(begin_pkt, sizeof(begin_pkt));
        assert(last_status[2] == OTA_STATUS_ERROR && last_status[11] == OTA_BEGIN_DETAIL_BUSY);
        assert(!receiver_ota_is_active() && !erases && !engine_launches);
        dc_pending = false;
        receiver_ota_process_hid(begin_pkt, sizeof(begin_pkt));
        assert(dc_owner == DC_OTA_RECEIVER);
        now_ms += 60000;
        run_due_work(&rcv_ota_idle_work);
        assert(!receiver_ota_is_active() && dc_owner == DC_OTA_NONE && releases == 1);
        receiver_ota_process_hid(begin_pkt, sizeof(begin_pkt));
        assert(last_status[2] == OTA_STATUS_READY && receiver_ota_is_active() && rcv_ota.is_bootloader);
        assert(engine_launches == 0);
        for (uint32_t off = 0; off < img_size; off += 60u) {
            uint8_t report[64] = {HID_OTA_DATA, RECEIVER_OTA_ID};
            size_t chunk = MIN(60u, img_size - off);
            sys_put_be16((uint16_t)(off / 60u), report + 2);
            memcpy(report + 4, img + off, chunk);
            receiver_ota_process_hid(report, 4 + chunk);
        }
        uint8_t verify_pkt[2] = {HID_OTA_VERIFY, RECEIVER_OTA_ID};
        receiver_ota_process_hid(verify_pkt, sizeof(verify_pkt));
        assert(rcv_ota.state == RCV_OTA_ERROR && last_status[2] == OTA_STATUS_BOARD_MISMATCH);
        uint8_t act_pkt[2] = {HID_OTA_ACTIVATE, RECEIVER_OTA_ID};
        receiver_ota_process_hid(act_pkt, sizeof(act_pkt));
        assert(bl_activates == 0);
        uint8_t abort_pkt[2] = {HID_OTA_ABORT, RECEIVER_OTA_ID};
        receiver_ota_process_hid(abort_pkt, sizeof(abort_pkt));
        assert(!receiver_ota_is_active() && dc_owner == DC_OTA_NONE && releases == 2);
        return;
    }

    bl_model_build_image(img, img_size, "nRF52-RamReceiver", 0x239A00B3u, 0x33u);
    uint32_t crc = crc32_ieee_update(0, img, img_size);
    sys_put_le32(img_size, begin_pkt + 2);
    sys_put_le32(crc, begin_pkt + 6);
    sys_put_be16((uint16_t)((img_size + 59u) / 60u), begin_pkt + 10);
    memcpy(begin_pkt + 13, CONFIG_BOARD, sizeof(CONFIG_BOARD));
    receiver_ota_process_hid(begin_pkt, sizeof(begin_pkt));
    assert(last_status[2] == OTA_STATUS_READY && receiver_ota_is_active() && rcv_ota.is_bootloader);
    assert(rcv_ota.staging_base == RCV_OTA_FLASH_END - RCV_OTA_BL_IMAGE_MAX_SIZE);
    assert(engine_launches == 0);

    /* Duplicate BEGIN while active must not reset session. */
    receiver_ota_process_hid(begin_pkt, sizeof(begin_pkt));
    assert(last_status[2] == OTA_STATUS_READY && rcv_ota.state == RCV_OTA_READY);

    /* Mismatched BEGIN while active must return ERROR+BUSY without mutating session. */
    uint8_t other_begin[64];
    memcpy(other_begin, begin_pkt, sizeof(other_begin));
    sys_put_le32(crc ^ 0x12345678u, other_begin + 6);
    receiver_ota_process_hid(other_begin, sizeof(other_begin));
    assert(last_status[2] == OTA_STATUS_ERROR && last_status[11] == OTA_BEGIN_DETAIL_BUSY);
    assert(rcv_ota.state == RCV_OTA_READY && rcv_ota.image_crc32 == crc);

    for (uint32_t off = 0; off < img_size; off += 60u) {
        uint8_t report[64] = {HID_OTA_DATA, RECEIVER_OTA_ID};
        size_t chunk = MIN(60u, img_size - off);
        sys_put_be16((uint16_t)(off / 60u), report + 2);
        memcpy(report + 4, img + off, chunk);
        receiver_ota_process_hid(report, 4 + chunk);
    }
    uint8_t verify_pkt[2] = {HID_OTA_VERIFY, RECEIVER_OTA_ID};
    receiver_ota_process_hid(verify_pkt, sizeof(verify_pkt));
    assert(rcv_ota.state == RCV_OTA_VERIFIED && last_status[2] == OTA_STATUS_VERIFY_OK);
    assert(erases == 10);
    for (uint32_t i = img_size; i < RCV_OTA_BL_IMAGE_MAX_SIZE; i++) {
        assert(flash_memory[rcv_ota.staging_base + i] == 0xFFu);
    }

    uint8_t act_pkt[2] = {HID_OTA_ACTIVATE, RECEIVER_OTA_ID};
    receiver_ota_process_hid(act_pkt, sizeof(act_pkt));
    assert(last_status[2] == OTA_STATUS_ACTIVATING);
    assert(bl_activates == 1 && bl_activate_staging_base == rcv_ota.staging_base);
    assert(memcmp(flash_memory + RCV_OTA_BL_SETTINGS_ADDR, saved_settings, sizeof(saved_settings)) == 0);

    /* ABORT once ACTIVATING has committed must be ignored. */
    uint8_t late_abort[2] = {HID_OTA_ABORT, RECEIVER_OTA_ID};
    receiver_ota_process_hid(late_abort, sizeof(late_abort));
    assert(receiver_ota_is_active() && dc_owner == DC_OTA_RECEIVER && !releases);
    assert(rcv_ota.state == RCV_OTA_ACTIVATING && last_status[2] == OTA_STATUS_ACTIVATING);
}

int main(int argc, char **argv) {
    assert(argc == 2);
    memset(flash_memory, 0xff, sizeof(flash_memory));
    if (!strcmp(argv[1], "ram_acl")) ram_acl();
    else if (!strcmp(argv[1], "ram_bl_ok")) ram_bl_cases(false);
    else if (!strcmp(argv[1], "ram_bl_reject")) ram_bl_cases(true);
    else ram_activation(argv[1]);
    printf("PASS %s nrf52833=%d\n", argv[1], TEST_52833);
}
