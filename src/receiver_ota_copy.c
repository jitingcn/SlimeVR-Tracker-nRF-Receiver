#include "receiver_ota_copy.h"

#include <hal/nrf_nvmc.h>
#include <zephyr/sys/util.h>

static __ramfunc void feed_watchdog(void)
{
	if (NRF_WDT->RUNSTATUS & WDT_RUNSTATUS_RUNSTATUS_Msk) {
		uint32_t enabled = NRF_WDT->RREN;

		for (uint32_t i = 0; i < ARRAY_SIZE(NRF_WDT->RR); i++) {
			if (enabled & (1u << i)) {
				NRF_WDT->RR[i] = WDT_RR_RR_Reload;
			}
		}
	}
}

static __ramfunc void wait_ready(void)
{
	do {
		feed_watchdog();
	} while (!NRF_NVMC->READY);
}

static __ramfunc void copy_page(uint32_t addr, const volatile uint32_t *src, uint32_t words)
{
	NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Een;
	__DSB();
	NRF_NVMC->ERASEPAGE = addr;
	wait_ready();

	NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Wen;
	__DSB();
	volatile uint32_t *dst = (volatile uint32_t *)addr;
	for (uint32_t w = 0; w < words; w++) {
		uint32_t word = src[w];
		if (word != UINT32_MAX) {
			dst[w] = word;
			wait_ready();
		}
	}

	NRF_NVMC->CONFIG = NVMC_CONFIG_WEN_Ren;
	__DSB();
}

__ramfunc FUNC_NORETURN void rcv_ota_flash_copy_and_reset(
	uint32_t src_addr, uint32_t dst_addr, uint32_t size, uint32_t settings_addr,
	const uint32_t *settings_page)
{
	__disable_irq();
	MPU->CTRL = 0;
	__DSB();
	__ISB();

	for (uint32_t offset = 0; offset < size; offset += RCV_OTA_FLASH_PAGE_SIZE) {
		feed_watchdog();

		uint32_t words = DIV_ROUND_UP(MIN(size - offset, RCV_OTA_FLASH_PAGE_SIZE), 4);
		const volatile uint32_t *src = (const volatile uint32_t *)(src_addr + offset);
		const volatile uint32_t *dst = (const volatile uint32_t *)(dst_addr + offset);
		for (uint32_t w = 0; w < words; w++) {
			if (dst[w] != src[w]) {
				copy_page(dst_addr + offset, src, words);
				break;
			}
		}
	}

	if (settings_addr != 0) {
		copy_page(settings_addr, settings_page, RCV_OTA_FLASH_PAGE_SIZE / sizeof(*settings_page));
	}

	SCB->AIRCR = (0x5FA << SCB_AIRCR_VECTKEY_Pos) | SCB_AIRCR_SYSRESETREQ_Msk;
	__DSB();
	for (;;) {}
}
