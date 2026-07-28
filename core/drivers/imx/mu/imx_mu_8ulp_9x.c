// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright 2022-2023, 2025-2026 NXP
 */
#include <drivers/imx_mu.h>
#include <initcall.h>
#include <io.h>
#include <mm/core_memprot.h>

#include "imx_mu_platform.h"

#define MU_PAR 0x004
#define MU_TCR		  0x120
#define MU_TSR		  0x124
#define MU_RCR		  0x128
#define MU_RSR		  0x12C
#define MU_TR(n)	  (0x200 + 0x4 * (n))
#define MU_RR(n)	  (0x280 + 0x4 * (n))
#define MU_TSR_TE(n)	  BIT32(n)
#define MU_RSR_RF(n)	  BIT32(n)

#define RR_NUM_MASK GENMASK_32(15, 8)
#define RR_NUM_SHIFT 8
#define TR_NUM_MASK GENMASK_32(7, 0)

/*
 * Timeout has been increased because of RSA Driver.
 * As RSA operations takes more time.
 */
#define MU_TIMEOUT 60000000

static bool ele_is_busy;
static unsigned int mu_spinlock = SPINLOCK_UNLOCK;

static void mu_flush_rr(vaddr_t base)
{
	unsigned int rx_channels = imx_mu_plat_get_rx_channel(base);
	unsigned int i = 0;
	uint32_t rsr = 0;

	/*
	 * Flush all filled RR registers
	 */
	rsr = io_read32(base + MU_RSR);
	for (i = 0; i < rx_channels; i++) {
		if (rsr & MU_RSR_RF(i))
			(void)io_read32(base + MU_RR(i));
	}
}

static TEE_Result mu_try_recovery(vaddr_t base)
{
	uint32_t rsr = 0;
	unsigned int rx_channels = imx_mu_plat_get_rx_channel(base);

	/*
	 * Check if any RR registers are filled
	 */
	rsr = io_read32(base + MU_RSR);
	if (rx_channels && (rsr & GENMASK_32(rx_channels - 1, 0))) {
		/*
		 * Flush stale data
		 */
		mu_flush_rr(base);
		ele_is_busy = false;
		return TEE_SUCCESS;
	}

	/*
	 * ELE is still busy, no recovery possible
	 */
	return TEE_ERROR_BUSY;
}

static TEE_Result mu_wait_for(vaddr_t addr, uint32_t mask)
{
	uint64_t timeout = timeout_init_us(MU_TIMEOUT);

	while (!((io_read32(addr) & mask) == mask))
		if (timeout_elapsed(timeout))
			break;

	if ((io_read32(addr) & mask) == mask)
		return TEE_SUCCESS;
	else
		return TEE_ERROR_BUSY;
}

unsigned int imx_mu_plat_get_rx_channel(vaddr_t base)
{
	return (io_read32(base + MU_PAR) & RR_NUM_MASK) >> RR_NUM_SHIFT;
}

unsigned int imx_mu_plat_get_tx_channel(vaddr_t base)
{
	return io_read32(base + MU_PAR) & TR_NUM_MASK;
}

TEE_Result imx_mu_plat_send(vaddr_t base, unsigned int num, uint32_t *msg)
{
	unsigned int i = 0;
	uint32_t exceptions = 0;
	TEE_Result res = TEE_SUCCESS;

	/* Nothing to send, avoid unsigned underflow in GENMASK_32(num-1, 0) */
	if (!num)
		return TEE_ERROR_BAD_PARAMETERS;

	assert(num <= imx_mu_plat_get_tx_channel(base));

	/*
	 * Check if ELE was marked busy from previous timeout
	 */
	if (ele_is_busy) {
		res = mu_try_recovery(base);
		if (res)
			return TEE_ERROR_BUSY;
	}

	/* Wait TX register to be empty */
	if (mu_wait_for(base + MU_TSR, GENMASK_32(num - 1, 0)))
		return TEE_ERROR_BUSY;

	exceptions = cpu_spin_lock_xsave(&mu_spinlock);

	for (i = 0; i < num; i++)
		io_write32(base + MU_TR(i), msg[i]);

	cpu_spin_unlock_xrestore(&mu_spinlock, exceptions);

	return TEE_SUCCESS;
}

TEE_Result imx_mu_plat_receive(vaddr_t base, unsigned int index, uint32_t *msg)
{
	TEE_Result res = TEE_SUCCESS;

	assert(index < imx_mu_plat_get_rx_channel(base));

	/* Wait RX register to be full */
	res = mu_wait_for(base + MU_RSR, MU_RSR_RF(index));
	if (res) {
		ele_is_busy = true;
		return TEE_ERROR_NO_DATA;
	}

	*msg = io_read32(base + MU_RR(index));

	return TEE_SUCCESS;
}

void imx_mu_plat_init(vaddr_t base)
{
	/* Reset status registers */
	io_write32(base + MU_TCR, 0x0);
	io_write32(base + MU_RCR, 0x0);
	ele_is_busy = false;
}
