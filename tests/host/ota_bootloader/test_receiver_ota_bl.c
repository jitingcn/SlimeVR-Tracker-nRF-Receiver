#include "receiver_ota_bl.h"

#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>

#define OTA_STATUS_VERIFY_FAIL    0x04
#define OTA_STATUS_BOARD_MISMATCH 0x11

static void put_le32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v & 0xFFu);
	p[1] = (uint8_t)((v >> 8) & 0xFFu);
	p[2] = (uint8_t)((v >> 16) & 0xFFu);
	p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void build_bl_image(uint8_t *buf, uint32_t bl_start, uint32_t flash_bytes,
			   uint32_t ram_bytes, uint32_t ram_end, uint32_t uf2_family,
			   uint32_t cf2_board_id, const char *board_id_str)
{
	memset(buf, 0xFF, RCV_OTA_BL_IMAGE_MAX_SIZE);
	memset(buf, 0x00, RCV_OTA_BL_CONFIG_OFFSET);
	put_le32(buf + 0u, ram_end);
	put_le32(buf + 4u, bl_start + 0x201u);
	put_le32(buf + 0x200u, 0x4770BF00u);

	char info_str[128];
	int n = snprintf(info_str, sizeof(info_str),
			 "UF2 Bootloader 0.11.3\r\nBoard-ID: %s\r\n", board_id_str);
	assert(n > 0 && (size_t)n < sizeof(info_str));
	memcpy(buf + 0x400u, info_str, (size_t)n);

	uint8_t *cfg = buf + RCV_OTA_BL_CONFIG_OFFSET;
	put_le32(cfg + 0u, RCV_OTA_BL_CF2_MAGIC0);
	put_le32(cfg + 4u, RCV_OTA_BL_CF2_MAGIC1);
	put_le32(cfg + 8u, 4u);
	put_le32(cfg + 12u, 4u);
	put_le32(cfg + 16u, RCV_OTA_BL_CF2_KEY_FLASH);
	put_le32(cfg + 20u, flash_bytes);
	put_le32(cfg + 24u, RCV_OTA_BL_CF2_KEY_RAM);
	put_le32(cfg + 28u, ram_bytes);
	put_le32(cfg + 32u, RCV_OTA_BL_CF2_KEY_BOARD_ID);
	put_le32(cfg + 36u, cf2_board_id);
	put_le32(cfg + 40u, RCV_OTA_BL_CF2_KEY_FAMILY);
	put_le32(cfg + 44u, uf2_family);
}

static void test_acl(void)
{
	struct rcv_ota_bl_acl_region regions[2] = {
		{ .addr = 0x000F4000u, .size = 0x0000A000u, .perm = 2u },
		{ .addr = 0x00000000u, .size = 0u, .perm = 6u },
	};
	assert(rcv_ota_bl_acl_range_protected_raw(regions, 2, 0x000F4000u, 0x1000u, 2u));
	assert(!rcv_ota_bl_acl_range_protected_raw(regions, 2, 0x000F4000u, 0x1000u, 4u));
	assert(!rcv_ota_bl_acl_range_protected_raw(regions, 2, 0x000CE000u, 0xA000u, 6u));
}

static void test_mbr_uicr(void)
{
	assert(rcv_ota_bl_check_mbr_and_uicr(0x00000101u, 0x00000AA5u, 0xFFFFFFFFu, 0xFFFFFFFFu,
					     0x000F4000u, 0x000FE000u, 0x000F4000u, 0x000FE000u) == 0);
	assert(rcv_ota_bl_check_mbr_and_uicr(0x00000101u, 0x00000AA5u, 0x00074000u, 0x0007E000u,
					     0xFFFFFFFFu, 0xFFFFFFFFu, 0x00074000u, 0x0007E000u) == 0);
	assert(rcv_ota_bl_check_mbr_and_uicr(0x00000100u, 0x00000AA5u, 0xFFFFFFFFu, 0xFFFFFFFFu,
					     0x000F4000u, 0x000FE000u, 0x000F4000u, 0x000FE000u) < 0);
	assert(rcv_ota_bl_check_mbr_and_uicr(0x00000101u, 0x00000AA5u, 0x000F0000u, 0xFFFFFFFFu,
					     0x000F4000u, 0x000FE000u, 0x000F4000u, 0x000FE000u) < 0);
}

static void test_existing_app(void)
{
	uint8_t app[256];
	memset(app, 0x55, sizeof(app));
	put_le32(app + 0u, 0x20040000u);
	put_le32(app + 4u, 0x00001201u);

	struct rcv_ota_bl_settings_view s = {
		.bank_0 = 0x0001u,
		.bank_0_crc = rcv_ota_bl_crc16_nordic_mem(app, sizeof(app)),
		.bank_1 = 0x00FFu,
		.bank_0_size = sizeof(app),
	};
	assert(rcv_ota_bl_check_existing_app_mem(0u, 0u, 0x1000u, 0xD0000u, 0x20040000u,
						 &s, app, sizeof(app)) == 0);

	s.bank_0_crc ^= 1u;
	assert(rcv_ota_bl_check_existing_app_mem(0u, 0u, 0x1000u, 0xD0000u, 0x20040000u,
						 &s, app, sizeof(app)) < 0);

	s.bank_0_crc = 0u;
	s.bank_1 = 0x00AAu;
	assert(rcv_ota_bl_check_existing_app_mem(0u, 0u, 0x1000u, 0xD0000u, 0x20040000u,
						 &s, app, sizeof(app)) == -EBUSY);

	s.bank_1 = 0x00FFu;
	put_le32(app + 4u, 0x00027201u);
	assert(rcv_ota_bl_check_existing_app_mem(RCV_OTA_BL_SD_MAGIC_NUMBER, 0x27000u,
						 0x27000u, 0xD0000u, 0x20040000u,
						 &s, app, sizeof(app)) == 0);
	assert(rcv_ota_bl_check_existing_app_mem(RCV_OTA_BL_SD_MAGIC_NUMBER, 0x27000u,
						 0x1000u, 0xD0000u, 0x20040000u,
						 &s, app, sizeof(app)) < 0);
}

static void test_staged_validation(void)
{
	static uint8_t cur[RCV_OTA_BL_IMAGE_MAX_SIZE];
	static uint8_t staged[RCV_OTA_BL_IMAGE_MAX_SIZE];
	uint8_t err = 0;

	build_bl_image(cur, 0x000F4000u, 0x100000u, 0x40000u, 0x20040000u, 0xADA52840u,
		       0x239A00B3u, "nRF52840-nicenano");
	build_bl_image(staged, 0x000F4000u, 0x100000u, 0x40000u, 0x20040000u, 0xADA52840u,
		       0x239A00B3u, "nRF52840-SlimeNRFTracker-ProMicro");

	/* Allowed unidirectional ProMicro migration on promicro_uf2 targets only. */
	assert(rcv_ota_bl_validate_staged_mem(staged, 0x9850u, cur, "promicro_uf2/nrf52840",
					      0x000F4000u, 0x000FD800u, 0x100000u,
					      0x20008000u, 0x40000u, 0x20040000u,
					      0xADA52840u, &err) == 0);
	assert(rcv_ota_bl_validate_staged_mem(staged, 0x9850u, cur, "other_board/nrf52840",
					      0x000F4000u, 0x000FD800u, 0x100000u,
					      0x20008000u, 0x40000u, 0x20040000u,
					      0xADA52840u, &err) < 0);
	assert(err == OTA_STATUS_BOARD_MISMATCH);
	/* Reverse migration blocked even on promicro_uf2 targets. */
	assert(rcv_ota_bl_validate_staged_mem(cur, 0x9850u, staged, "promicro_uf2/nrf52840",
					      0x000F4000u, 0x000FD800u, 0x100000u,
					      0x20008000u, 0x40000u, 0x20040000u,
					      0xADA52840u, &err) < 0);
	assert(err == OTA_STATUS_BOARD_MISMATCH);

	/* Non-0xFF tail byte rejected. */
	staged[0x9900u] = 0xAAu;
	assert(rcv_ota_bl_validate_staged_mem(staged, 0x9850u, cur, "promicro_uf2/nrf52840",
					      0x000F4000u, 0x000FD800u, 0x100000u,
					      0x20008000u, 0x40000u, 0x20040000u,
					      0xADA52840u, &err) < 0);
	assert(err == OTA_STATUS_VERIFY_FAIL);
	staged[0x9900u] = 0xFFu;

	/* Erased reset instruction word rejected. */
	put_le32(staged + 0x200u, 0xFFFFFFFFu);
	assert(rcv_ota_bl_validate_staged_mem(staged, 0x9850u, cur, "promicro_uf2/nrf52840",
					      0x000F4000u, 0x000FD800u, 0x100000u,
					      0x20008000u, 0x40000u, 0x20040000u,
					      0xADA52840u, &err) < 0);
	assert(err == OTA_STATUS_VERIFY_FAIL);

	/* Erased first Thumb halfword (0xBF00FFFF) at Reset_Handler rejected. */
	put_le32(staged + 0x200u, 0xBF00FFFFu);
	assert(rcv_ota_bl_validate_staged_mem(staged, 0x9850u, cur, "promicro_uf2/nrf52840",
					      0x000F4000u, 0x000FD800u, 0x100000u,
					      0x20008000u, 0x40000u, 0x20040000u,
					      0xADA52840u, &err) < 0);
	assert(err == OTA_STATUS_VERIFY_FAIL);

	/* Reset_Handler pointing into vector table (MSP) rejected. */
	build_bl_image(staged, 0x000F4000u, 0x100000u, 0x40000u, 0x20040000u, 0xADA52840u,
		       0x239A00B3u, "nRF52840-SlimeNRFTracker-ProMicro");
	put_le32(staged + 4u, 0x000F4001u);
	assert(rcv_ota_bl_validate_staged_mem(staged, 0x9850u, cur, "promicro_uf2/nrf52840",
					      0x000F4000u, 0x000FD800u, 0x100000u,
					      0x20008000u, 0x40000u, 0x20040000u,
					      0xADA52840u, &err) < 0);
	assert(err == OTA_STATUS_VERIFY_FAIL);

	/* Erased Reset_Handler vector (0xFFFFFFFF) rejected without overflow. */
	put_le32(staged + 4u, 0xFFFFFFFFu);
	assert(rcv_ota_bl_validate_staged_mem(staged, 0x9850u, cur, "promicro_uf2/nrf52840",
					      0x000F4000u, 0x000FD800u, 0x100000u,
					      0x20008000u, 0x40000u, 0x20040000u,
					      0xADA52840u, &err) < 0);
	assert(err == OTA_STATUS_VERIFY_FAIL);

	/* Erased CF2 board ID (0xFFFFFFFF) rejected. */
	build_bl_image(staged, 0x000F4000u, 0x100000u, 0x40000u, 0x20040000u, 0xADA52840u,
		       0xFFFFFFFFu, "nRF52840-SlimeNRFTracker-ProMicro");
	assert(rcv_ota_bl_validate_staged_mem(staged, 0x9850u, cur, "promicro_uf2/nrf52840",
					      0x000F4000u, 0x000FD800u, 0x100000u,
					      0x20008000u, 0x40000u, 0x20040000u,
					      0xADA52840u, &err) < 0);
	assert(err == OTA_STATUS_VERIFY_FAIL);

	/* nRF52833 bootloader validation. */
	build_bl_image(cur, 0x00074000u, 0x80000u, 0x20000u, 0x20020000u, 0x621E937Au,
		       0x239A00B3u, "nRF52833-FoxDongle33");
	build_bl_image(staged, 0x00074000u, 0x80000u, 0x20000u, 0x20020000u, 0x621E937Au,
		       0x239A00B3u, "nRF52833-FoxDongle33");
	assert(rcv_ota_bl_validate_staged_mem(staged, 0x9850u, cur, "foxdongle33/nrf52833",
					      0x00074000u, 0x0007D800u, 0x80000u,
					      0x20008000u, 0x20000u, 0x20020000u,
					      0x621E937Au, &err) == 0);
}

int main(void)
{
	test_acl();
	test_mbr_uicr();
	test_existing_app();
	test_staged_validation();
	puts("PASS test_receiver_ota_bl");
	return 0;
}
