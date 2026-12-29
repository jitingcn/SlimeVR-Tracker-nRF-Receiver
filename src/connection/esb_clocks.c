/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors

	Permission is hereby granted, free of charge, to any person obtaining a copy
	of this software and associated documentation files (the "Software"), to deal
	in the Software without restriction, including without limitation the rights
	to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
	copies of the Software, and to permit persons to whom the Software is
	furnished to do so, subject to the following conditions:

	The above copyright notice and this permission notice shall be included in
	all copies or substantial portions of the Software.

	THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
	IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
	FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
	AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
	LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
	OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
	THE SOFTWARE.
*/
#include "esb_internal.h"

#include <errno.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(esb_event, LOG_LEVEL_INF);

#define HFXO_START_TIMEOUT_MS 100
static K_SEM_DEFINE(clocks_start_sem, 0, 1);
static struct onoff_client clocks_start_client;
static int clocks_start_result;

static void clocks_start_complete(struct onoff_manager *mgr, struct onoff_client *cli,
				  uint32_t state, int res)
{
	ARG_UNUSED(mgr);
	ARG_UNUSED(cli);
	clocks_start_result = res < 0 ? res : (state == ONOFF_STATE_ON ? 0 : -EIO);
	k_sem_give(&clocks_start_sem);
}

/* Single attempt, owned by the ESB startup thread. On success the receiver
 * keeps this reference until reset, including between ESB/scanner modes. */
__attribute__((noinline)) int clocks_start(void)
{
	struct onoff_manager *mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
	if (!mgr) {
		return -ENXIO;
	}

	/* Completion may run inside request, or even after a timeout if the
	 * manager already detached the notification. Never reuse this client. */
	sys_notify_init_callback(&clocks_start_client.notify, clocks_start_complete);
	int err = onoff_request(mgr, &clocks_start_client);
	if (err < 0) {
		return err;
	}

	if (k_sem_take(&clocks_start_sem, K_MSEC(HFXO_START_TIMEOUT_MS)) == 0) {
		return clocks_start_result;
	}

	/* Cancels a queued request, or releases the ref already assigned at
	 * transition completion, even if our callback hasn't run yet. For a
	 * raced failed transition the manager is in ERROR and grants no ref. */
	err = onoff_cancel_or_release(mgr, &clocks_start_client);
	if (err < 0 && err != -EIO) {
		LOG_ERR("HFXO timeout cleanup failed: %d", err);
	}
	return -ETIMEDOUT;
}
