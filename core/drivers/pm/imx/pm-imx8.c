// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright 2019, 2021, 2026 NXP
 *
 */

#include <kernel/pm.h>
#include <kernel/thread.h>
#include <imx_pm.h>
#include <trace.h>
#include <util.h>

/**
 * @brief   Handler for cpu resume
 *
 * @param[in] a0   Max power level powered down
 * @param[in] a1   Unusued
 *
 * @retval TEE_SUCCESS         Success
 * @retval TEE_ERROR_GENERIC   Generic error
 */
unsigned long thread_cpu_resume_handler(unsigned long a0,
					unsigned long a1 __unused)
{
	TEE_Result retstatus = TEE_SUCCESS;

	/* a0 is the highest power level which was powered down.
	 * This can be:
	 *	PM_CORE_LEVEL i.e. "0" in case of Core level
	 *	PM_CLUSTER_LEVEL i.e. "1" in case of Cluster level
	 *	PM_SYSTEM_LEVEL "2" in case of System level
	 *
	 * On i.MX8QM/QXP/DXL the state of a resource depends on the state of
	 * other resources that may be shared across partitions, so the driver
	 * cannot reliably predict whether its context is preserved across a
	 * system suspend/resume cycle. Following the same approach as the Linux
	 * drivers, always save on suspend and restore/re-init on resume for any
	 * system level transition.
	 *
	 * This also covers the i.MX8QX Deep Sleep Mode case where system
	 * suspend uses a RETENTION power state instead of OFF at the top power
	 * level. ATF/PSCI then finds no power domain in the OFF state and
	 * passes the PSCI_INVALID_PWR_LVL sentinel (PLAT_MAX_PWR_LVL + 1 = 3)
	 * instead of PM_SYSTEM_LEVEL (2). Treating any value at or above
	 * PM_SYSTEM_LEVEL as a system level transition restores context
	 * regardless of the ATF RET/OFF choice.
	 */
	if (a0 >= PM_SYSTEM_LEVEL)
		retstatus = pm_change_state(PM_OP_RESUME,
					    PM_HINT_CONTEXT_STATE);

	/* Returned value to the ATF.
	 * If it is not 0, the system will panic
	 */
	return retstatus;
}

/**
 * @brief   Handler for cpu suspend
 *
 * @param[in] a0   Max power level to power down
 * @param[in] a1   Unusued
 *
 * @retval TEE_SUCCESS         Success
 * @retval TEE_ERROR_GENERIC   Generic error
 */
unsigned long thread_cpu_suspend_handler(unsigned long a0,
					 unsigned long a1 __unused)
{
	TEE_Result retstatus = TEE_SUCCESS;

	/* a0 is the highest power level which was powered down.
	 * This can be:
	 *	PM_CORE_LEVEL i.e. "0" in case of Core level
	 *	PM_CLUSTER_LEVEL i.e. "1" in case of Cluster level
	 *	PM_SYSTEM_LEVEL "2" in case of System level
	 *
	 * See thread_cpu_resume_handler() for why any value at or above
	 * PM_SYSTEM_LEVEL (including the PSCI_INVALID_PWR_LVL sentinel = 3 on
	 * i.MX8QX Deep Sleep Mode) is treated as a system level transition.
	 */
	if (a0 >= PM_SYSTEM_LEVEL)
		retstatus = pm_change_state(PM_OP_SUSPEND,
					    PM_HINT_CONTEXT_STATE);

	/* Returned value to the ATF.
	 * If it is not 0, the system will panic
	 */
	return retstatus;
}
