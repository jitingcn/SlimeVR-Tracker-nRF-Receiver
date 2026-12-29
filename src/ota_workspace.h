#ifndef SLIMENRF_OTA_WORKSPACE_H
#define SLIMENRF_OTA_WORKSPACE_H

#include "esb_ota.h"
#include "receiver_ota_copy.h"

struct ota_tx_entry {
	uint8_t data[OTA_DATA_HEADER_SIZE - 2 + OTA_DATA_MAX_PAYLOAD]; /* Sequence + firmware bytes */
	uint8_t length; /* Wire length without CRC32 trailer; 0 = empty */
	uint8_t crc32[OTA_DATA_CRC32_SIZE]; /* LE IEEE CRC-32 of data[0..length-3] */
};

struct page_write_req {
	union {
		uint8_t data[RCV_OTA_FLASH_PAGE_SIZE];
		uint32_t words[RCV_OTA_FLASH_PAGE_SIZE / sizeof(uint32_t)];
	};
	uint32_t addr;
	uint16_t len;
};

/* The radio gate serializes BEGIN. CDC can still be draining after raw OFF. */
extern union ota_workspace {
	struct ota_tx_entry ring[OTA_TX_RING_SIZE];
#if !CONFIG_RECEIVER_OTA_RAM_ENGINE
	struct page_write_req pages[2];
#else
	struct page_write_req bl_page;
#endif
#if defined(CONFIG_DATA_COLLECT) && !defined(CONFIG_DATA_COLLECT_HID)
#define DATA_COLLECT_BUF_SIZE 16384
	uint8_t dc_buf[DATA_COLLECT_BUF_SIZE];
#endif
} ota_workspace;

BUILD_ASSERT(_Alignof(union ota_workspace) >= _Alignof(uint32_t), "flash pages need word alignment");
BUILD_ASSERT(sizeof(ota_workspace.ring) == 8576, "unexpected OTA ring size");
#if !CONFIG_RECEIVER_OTA_RAM_ENGINE
BUILD_ASSERT(sizeof(ota_workspace.pages) <= sizeof(ota_workspace.ring), "OTA pages exceed ring budget");
#else
BUILD_ASSERT(sizeof(ota_workspace.bl_page) <= sizeof(ota_workspace.ring), "bootloader page exceeds ring budget");
#endif
#if defined(CONFIG_DATA_COLLECT) && !defined(CONFIG_DATA_COLLECT_HID)
BUILD_ASSERT(sizeof(ota_workspace) == sizeof(ota_workspace.dc_buf) && sizeof(ota_workspace.dc_buf) == 16384,
	     "OTA workspace must fit in the CDC ring");
#else
BUILD_ASSERT(sizeof(ota_workspace) == sizeof(ota_workspace.ring), "unexpected OTA workspace padding");
#endif

#endif
