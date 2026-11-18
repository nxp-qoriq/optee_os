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

static unsigned int mu_spinlock = SPINLOCK_UNLOCK;

/*
 * Wait until the TX registers in @mask are empty, i.e. the ELE has read the
 * words written to them before. No timeout: giving up after part of a
 * message is written lets the next header be taken as the rest of that
 * message. The poll runs with foreign interrupts unmasked (mu_spinlock is
 * only taken around the TR writes), so Linux keeps running meanwhile.
 * A report is printed every MU_TIMEOUT so a stuck ELE stays visible.
 */
static void mu_wait_tx_empty(vaddr_t base, uint32_t mask)
{
	uint64_t tout = timeout_init_us(MU_TIMEOUT);
	unsigned int reports = 0;

	while ((io_read32(base + MU_TSR) & mask) != mask) {
		if (timeout_elapsed(tout)) {
			reports++;
			EMSG("ELE MU: TX full for %u s, TSR %#" PRIx32,
			     reports * (MU_TIMEOUT / 1000000),
			     io_read32(base + MU_TSR));
			tout = timeout_init_us(MU_TIMEOUT);
		}
	}
}

/*
 * Wait until RX register @index is full. No timeout, for the same reason
 * as mu_wait_tx_empty(): giving up in the middle of a response leaves the
 * remaining words in RR and they are taken as the next response. The wait
 * runs under mu_mutex only, so foreign interrupts stay unmasked.
 * A report is printed every MU_TIMEOUT so a stuck ELE stays visible.
 */
static void mu_wait_rx_full(vaddr_t base, unsigned int index)
{
	uint64_t tout = timeout_init_us(MU_TIMEOUT);
	unsigned int reports = 0;

	while (!(io_read32(base + MU_RSR) & MU_RSR_RF(index))) {
		if (timeout_elapsed(tout)) {
			reports++;
			EMSG("ELE MU: RX empty for %u s, RSR %#" PRIx32,
			     reports * (MU_TIMEOUT / 1000000),
			     io_read32(base + MU_RSR));
			tout = timeout_init_us(MU_TIMEOUT);
		}
	}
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

	/* Nothing to send, avoid unsigned underflow in GENMASK_32(num-1, 0) */
	if (!num)
		return TEE_ERROR_BAD_PARAMETERS;

	assert(num <= imx_mu_plat_get_tx_channel(base));

	/* Wait TX register to be empty */
	mu_wait_tx_empty(base, GENMASK_32(num - 1, 0));

	exceptions = cpu_spin_lock_xsave(&mu_spinlock);

	for (i = 0; i < num; i++)
		io_write32(base + MU_TR(i), msg[i]);

	cpu_spin_unlock_xrestore(&mu_spinlock, exceptions);

	return TEE_SUCCESS;
}

TEE_Result imx_mu_plat_receive(vaddr_t base, unsigned int index, uint32_t *msg)
{
	assert(index < imx_mu_plat_get_rx_channel(base));

	/* Wait RX register to be full, no timeout */
	mu_wait_rx_full(base, index);

	*msg = io_read32(base + MU_RR(index));

	return TEE_SUCCESS;
}

void imx_mu_plat_init(vaddr_t base)
{
	/* Reset status registers */
	io_write32(base + MU_TCR, 0x0);
	io_write32(base + MU_RCR, 0x0);
}
