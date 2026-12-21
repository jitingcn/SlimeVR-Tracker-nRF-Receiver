static uint32_t bl_model_uicr_bl;
static uint32_t bl_model_uicr_param;
static uint32_t bl_model_wdt_crv = 65536u;
static unsigned bl_activates;
static uint32_t bl_activate_staging_base;

static bool bl_model_acl_blocks_range(uint32_t start, uint32_t size, uint32_t perm_mask) {
    struct rcv_ota_bl_acl_region regions[ARRAY_SIZE(acl.ACL)];
    for (size_t i = 0; i < ARRAY_SIZE(acl.ACL); i++) {
        regions[i].addr = acl.ACL[i].ADDR;
        regions[i].size = acl.ACL[i].SIZE;
        regions[i].perm = acl.ACL[i].PERM;
    }
    return rcv_ota_bl_acl_range_protected_raw(regions, ARRAY_SIZE(regions), start, size, perm_mask);
}

static bool bl_model_acl_blocks_bl_ota(uint32_t staging_base) {
    const uint32_t rw = ACL_ACL_PERM_READ_Msk | ACL_ACL_PERM_WRITE_Msk;
    return bl_model_acl_blocks_range(0u, RCV_OTA_BL_MBR_SIZE, ACL_ACL_PERM_READ_Msk) ||
           bl_model_acl_blocks_range(staging_base, RCV_OTA_BL_IMAGE_MAX_SIZE, rw) ||
           bl_model_acl_blocks_range(RCV_OTA_BL_REGION_START,
                                     RCV_OTA_BL_SETTINGS_ADDR - RCV_OTA_BL_REGION_START, rw) ||
           bl_model_acl_blocks_range(RCV_OTA_BL_SETTINGS_ADDR, RCV_OTA_BL_PAGE_SIZE,
                                     ACL_ACL_PERM_READ_Msk);
}

bool rcv_ota_bl_is_request(uint32_t flash_base) {
#if RCV_OTA_BL_SUPPORTED
    return flash_base == RCV_OTA_BL_REGION_START;
#else
    (void)flash_base;
    return false;
#endif
}

int rcv_ota_bl_begin_preflight(uint32_t image_size, uint32_t running_base, uint32_t running_end,
                               uint32_t ota_flash_end, uint32_t *staging_base_out,
                               uint8_t *ota_error_out) {
#if RCV_OTA_BL_SUPPORTED
    if (image_size < RCV_OTA_BL_CONFIG_OFFSET + 16u || image_size > RCV_OTA_BL_IMAGE_MAX_SIZE) {
        *ota_error_out = OTA_STATUS_SIZE_ERROR;
        return -EINVAL;
    }
    if (ota_flash_end <= RCV_OTA_BL_IMAGE_MAX_SIZE + RCV_OTA_BL_MBR_SIZE) {
        *ota_error_out = OTA_STATUS_SIZE_ERROR;
        return -ENOMEM;
    }
    uint32_t staging_base =
        (ota_flash_end - RCV_OTA_BL_IMAGE_MAX_SIZE) & ~(RCV_OTA_BL_PAGE_SIZE - 1u);
    uint32_t running_end_aligned = ROUND_UP(running_end, RCV_OTA_BL_PAGE_SIZE);
    if (staging_base < running_end_aligned) {
        *ota_error_out = OTA_STATUS_SIZE_ERROR;
        return -ENOMEM;
    }
    if (bl_model_acl_blocks_bl_ota(staging_base)) {
        *ota_error_out = OTA_STATUS_FLASH_ERROR;
        return -EACCES;
    }
    uint32_t mbr_reset = sys_get_le32(flash_memory + 4u);
    uint32_t mbr_svc = sys_get_le32(flash_memory + 44u);
    uint32_t mbr_bl = sys_get_le32(flash_memory + 0xFF8u);
    uint32_t mbr_param = sys_get_le32(flash_memory + 0xFFCu);
    if (rcv_ota_bl_check_mbr_and_uicr(mbr_reset, mbr_svc, mbr_bl, mbr_param,
                                      bl_model_uicr_bl, bl_model_uicr_param,
                                      RCV_OTA_BL_REGION_START, RCV_OTA_BL_MBR_PARAMS_ADDR) != 0) {
        *ota_error_out = OTA_STATUS_FLASH_ERROR;
        return -ENOTSUP;
    }
    uint32_t sd_magic = sys_get_le32(flash_memory + 0x3004u);
    uint32_t sd_size = sys_get_le32(flash_memory + 0x3008u);
    const uint8_t *sp = flash_memory + RCV_OTA_BL_SETTINGS_ADDR;
    struct rcv_ota_bl_settings_view view = {
        .bank_0 = (uint16_t)(sp[0] | ((uint16_t)sp[1] << 8)),
        .bank_0_crc = (uint16_t)(sp[2] | ((uint16_t)sp[3] << 8)),
        .bank_1 = (uint16_t)(sp[4] | ((uint16_t)sp[5] << 8)),
        .bank_0_size = sys_get_le32(sp + 8u),
    };
    if (rcv_ota_bl_check_existing_app_mem(sd_magic, sd_size, running_base, staging_base,
                                          RCV_OTA_BL_RAM_END, &view,
                                          flash_memory + running_base,
                                          staging_base - running_base) != 0) {
        *ota_error_out = OTA_STATUS_FLASH_ERROR;
        return -EINVAL;
    }
    *staging_base_out = staging_base;
    return 0;
#else
    (void)image_size; (void)running_base; (void)running_end; (void)ota_flash_end; (void)staging_base_out;
    *ota_error_out = OTA_STATUS_SIZE_ERROR;
    return -ENOTSUP;
#endif
}

int rcv_ota_bl_verify_staged(uint32_t staging_base, uint32_t image_size, const char *board_target,
                             uint8_t *ota_error_out) {
#if RCV_OTA_BL_SUPPORTED
    if (bl_model_acl_blocks_bl_ota(staging_base)) {
        *ota_error_out = OTA_STATUS_FLASH_ERROR;
        return -EACCES;
    }
    return rcv_ota_bl_validate_staged_mem(flash_memory + staging_base, image_size,
                                          flash_memory + RCV_OTA_BL_REGION_START,
                                          board_target, RCV_OTA_BL_REGION_START,
                                          RCV_OTA_BL_CONFIG_ADDR, RCV_OTA_BL_FLASH_BYTES,
                                          RCV_OTA_BL_RAM_START, RCV_OTA_BL_RAM_BYTES,
                                          RCV_OTA_BL_RAM_END, RCV_OTA_BL_UF2_FAMILY,
                                          ota_error_out);
#else
    (void)staging_base; (void)image_size; (void)board_target;
    *ota_error_out = OTA_STATUS_ERROR;
    return -ENOTSUP;
#endif
}

bool rcv_ota_bl_activate_preflight(uint32_t staging_base, uint8_t *ota_error_out) {
#if RCV_OTA_BL_SUPPORTED
    if (bl_model_acl_blocks_bl_ota(staging_base)) {
        *ota_error_out = OTA_STATUS_FLASH_ERROR;
        return false;
    }
    if ((watchdog.RUNSTATUS & WDT_RUNSTATUS_RUNSTATUS_Msk) != 0u && bl_model_wdt_crv < 32768u) {
        *ota_error_out = OTA_STATUS_ERROR;
        return false;
    }
    return true;
#else
    (void)staging_base;
    *ota_error_out = OTA_STATUS_ERROR;
    return false;
#endif
}

void rcv_ota_bl_activate_and_reset(uint32_t staging_base) {
    bl_activates++;
    bl_activate_staging_base = staging_base;
}

#if RCV_OTA_BL_SUPPORTED
static void bl_model_build_image(uint8_t *buf, uint32_t image_size, const char *board_id_str,
                                 uint32_t cf2_board_id, uint8_t tag_byte) {
    memset(buf, 0xFF, RCV_OTA_BL_IMAGE_MAX_SIZE);
    memset(buf, 0x00, RCV_OTA_BL_CONFIG_OFFSET);
    sys_put_le32(RCV_OTA_BL_RAM_END, buf + 0u);
    sys_put_le32(RCV_OTA_BL_REGION_START + 0x201u, buf + 4u);
    sys_put_le32(0x4770BF00u, buf + 0x200u);
    buf[0x204u] = tag_byte;
    char info_str[128];
    int n = snprintf(info_str, sizeof(info_str), "UF2 Bootloader 0.11.3\r\nBoard-ID: %s\r\n", board_id_str);
    assert(n > 0 && (size_t)n < 128u);
    memcpy(buf + 0x400u, info_str, (size_t)n);

    uint8_t *cfg = buf + RCV_OTA_BL_CONFIG_OFFSET;
    sys_put_le32(RCV_OTA_BL_CF2_MAGIC0, cfg + 0u);
    sys_put_le32(RCV_OTA_BL_CF2_MAGIC1, cfg + 4u);
    sys_put_le32(4u, cfg + 8u);
    sys_put_le32(4u, cfg + 12u);
    sys_put_le32(RCV_OTA_BL_CF2_KEY_FLASH, cfg + 16u);
    sys_put_le32(RCV_OTA_BL_FLASH_BYTES, cfg + 20u);
    sys_put_le32(RCV_OTA_BL_CF2_KEY_RAM, cfg + 24u);
    sys_put_le32(RCV_OTA_BL_RAM_BYTES, cfg + 28u);
    sys_put_le32(RCV_OTA_BL_CF2_KEY_BOARD_ID, cfg + 32u);
    sys_put_le32(cf2_board_id, cfg + 36u);
    sys_put_le32(RCV_OTA_BL_CF2_KEY_FAMILY, cfg + 40u);
    sys_put_le32(RCV_OTA_BL_UF2_FAMILY, cfg + 44u);
    if (image_size < RCV_OTA_BL_IMAGE_MAX_SIZE) {
        memset(buf + image_size, 0xFF, RCV_OTA_BL_IMAGE_MAX_SIZE - image_size);
    }
}

static void bl_model_seed_device(uint32_t app_base, const char *board_id_str, uint32_t cf2_board_id) {
    memset(flash_memory, 0xFF, sizeof(flash_memory));
    memset(&acl, 0, sizeof(acl));
    bl_activates = 0;
    bl_activate_staging_base = 0;
    sys_put_le32(0x00000101u, flash_memory + 4u);
    sys_put_le32(0x00000AA5u, flash_memory + 44u);
    bl_model_uicr_bl = RCV_OTA_BL_REGION_START;
    bl_model_uicr_param = RCV_OTA_BL_MBR_PARAMS_ADDR;
    sys_put_le32(RCV_OTA_BL_RAM_END, flash_memory + app_base + 0u);
    sys_put_le32(app_base + 9u, flash_memory + app_base + 4u);
    seed_settings();
    /* Clear bank_0_crc so existing vector table passes without hashing fake app bytes. */
    flash_memory[RCV_OTA_BL_SETTINGS_ADDR + 0u] = 0x01u;
    flash_memory[RCV_OTA_BL_SETTINGS_ADDR + 1u] = 0x00u;
    flash_memory[RCV_OTA_BL_SETTINGS_ADDR + 2u] = 0x00u;
    flash_memory[RCV_OTA_BL_SETTINGS_ADDR + 3u] = 0x00u;
    bl_model_build_image(flash_memory + RCV_OTA_BL_REGION_START, RCV_OTA_BL_IMAGE_MAX_SIZE,
                         board_id_str, cf2_board_id, 0x11u);
}
#endif
