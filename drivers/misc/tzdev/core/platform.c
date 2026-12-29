/*
 * Copyright (C) 2012-2019, Samsung Electronics Co., Ltd.
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#include <linux/arm-smccc.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/preempt.h>

#include "tzdev_internal.h"
#include "core/log.h"
#include "core/platform.h"
#include "core/smcwatch.h"

static struct platform_device *tzdev_pdev;

static int tzdev_probe(struct platform_device *pdev)
{
	int ret;

	(void) pdev;

	ret = tzdev_run_init_sequence_on_cpu0();
	if (ret) {
		log_error(tzdev_platform, "tzdev initialization failed, error=%d.\n", ret);
		return ret;
	}

	log_info(tzdev_platform, "tzdev initialization done.\n");

	return 0;
}

static void tzdev_shutdown(struct platform_device *pdev)
{
	(void) pdev;

	tzdev_run_fini_sequence();

	log_info(tzdev_platform, "tzdev finalization done.\n");
}

struct platform_driver tzdev_pdrv = {
	.probe = tzdev_probe,
	.shutdown = tzdev_shutdown,

	.driver = {
		.name = "tzdev",
		.owner = THIS_MODULE,
	},
};

int tzdev_platform_register(void)
{
	int ret;

	ret = platform_driver_register(&tzdev_pdrv);
	if (ret) {
		log_error(tzdev_platform, "failed to register tzdev platform driver, error=%d\n", ret);
		return ret;
	}

	tzdev_pdev = platform_device_register_resndata(NULL, "tzdev", -1, NULL, 0, NULL, 0);
	if (IS_ERR(tzdev_pdev)) {
		ret = PTR_ERR(tzdev_pdev);
		log_error(tzdev_platform, "failed to register tzdev platform device, error=%d\n", ret);
		return ret;
	}

	return 0;
}

void tzdev_platform_unregister(void)
{
	platform_driver_unregister(&tzdev_pdrv);
}

/*
 * Port: mainline's SMCCC helper instead of Samsung's inline assembly. The
 * registers are the same: x0 = function ID, x1-x6 = arguments (x7 = 0, the
 * SMCCC client ID), SMC #0; x0-x3 come back. Samsung's asm left x7 as it
 * happened to be and did not mark x4-x17 as clobbered; arm_smccc_smc() is a
 * real function call, so the compiler saves what the callee may change.
 *
 * Preemption is off from the watch's entry to its exit, so its per-CPU
 * record is the CPU the SMC runs on. Most callers have it off already (the
 * aux channel's get_cpu_var(), the direct SCHEDULE's get_cpu()); the per-CPU
 * workers and the init are only bound to their CPU. The secure world returns
 * on a normal-world interrupt, and the scheduler can run right after.
 */
int tzdev_platform_smc_call(struct tzdev_smc_data *data)
{
	struct arm_smccc_res res;
	u32 fid = data->args[0] | TZDEV_SMC_MAGIC;

	preempt_disable();
	tz_smcwatch_enter(fid);
	arm_smccc_smc(fid, data->args[1], data->args[2], data->args[3],
		      data->args[4], data->args[5], data->args[6], 0, &res);
	tz_smcwatch_exit(fid, (u32)res.a0);
	preempt_enable();

	data->args[0] = res.a0;
	data->args[1] = res.a1;
	data->args[2] = res.a2;
	data->args[3] = res.a3;

	return 0;
}

void *tzdev_platform_open(void)
{
	return NULL;
}

void tzdev_platform_release(void *data)
{
	return;
}

long tzdev_platform_ioctl(void *data, unsigned int cmd, unsigned long arg)
{
	(void) data;
	(void) cmd;
	(void) arg;

	return -ENOTTY;
}
