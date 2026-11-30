#ifndef SLIMENRF_OTA_WORKSPACE_H
#define SLIMENRF_OTA_WORKSPACE_H

#include "esb_ota.h"
#if !CONFIG_RECEIVER_OTA_RAM_ENGINE
#include "receiver_ota_copy.h"
#endif

struct ota_tx_entry {
	uint8_t data[OTA_DATA_HEADER_SIZE - 2 + OTA_DATA_MAX_PAYLOAD]; /* Sequence + firmware bytes */
	uint8_t length; /* Wire length without CRC32 trailer; 0 = empty */
	uint8_t crc32[OTA_DATA_CRC32_SIZE]; /* LE IEEE CRC-32 of data[0..length-3] */
};

#if !CONFIG_RECEIVER_OTA_RAM_ENGINE
struct page_write_req {
	union {
		uint8_t data[RCV_OTA_FLASH_PAGE_SIZE];
		uint32_t words[RCV_OTA_FLASH_PAGE_SIZE / sizeof(uint32_t)];
	};
	uint32_t addr;
	uint16_t len;
};
#endif

/* The radio gate excludes overlapping OTA sessions. Failed or aborted self-OTA
 * must still retain the pages until the writer is joined. */
extern union ota_workspace {
	struct ota_tx_entry ring[OTA_TX_RING_SIZE];
#if !CONFIG_RECEIVER_OTA_RAM_ENGINE
	struct page_write_req pages[2];
#endif
} ota_workspace;

#endif
