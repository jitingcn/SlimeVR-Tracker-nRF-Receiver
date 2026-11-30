#ifndef RECEIVER_OTA_COPY_H
#define RECEIVER_OTA_COPY_H

#include <stdint.h>
#include <zephyr/toolchain.h>

#define RCV_OTA_FLASH_PAGE_SIZE 4096

__ramfunc FUNC_NORETURN void rcv_ota_flash_copy_and_reset(
	uint32_t src_addr, uint32_t dst_addr, uint32_t size, uint32_t settings_addr,
	const uint32_t *settings_data, uint32_t settings_words);

#endif
