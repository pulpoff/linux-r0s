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

/*
 * Port: stock registers a transition notifier with Samsung's exynos-acme
 * cpufreq driver, which mainline does not have. A mainline transition notifier
 * would turn off schedutil's fast frequency switching on every CPU, so this
 * port only fills the iwservice channel's cpu_freq[] once, when tzdev is up,
 * with each CPU's frequency at that moment (cpufreq_quick_get(), in kHz like
 * stock's freqs->new). What TEEGRIS uses these numbers for is not known.
 */
#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#include <linux/notifier.h>

#include "core/iwservice.h"
#include "core/log.h"
#include "core/notifier.h"
#include "core/subsystem.h"
#include "extensions/cpufreq_trans.h"

static int cpufreq_trans_fill(struct notifier_block *nb, unsigned long event, void *data)
{
	unsigned int cpu;

	(void)nb;
	(void)event;
	(void)data;

	for_each_possible_cpu(cpu) {
		unsigned int khz = cpufreq_quick_get(cpu);

		tz_iwservice_set_cpu_freq(cpu, khz);
		log_info(tzdev_cpufreq, "cpu %u at %u kHz\n", cpu, khz);
	}

	return NOTIFY_DONE;
}

static struct notifier_block cpufreq_trans_init_notifier = {
	.notifier_call = cpufreq_trans_fill,
};

int cpufreq_trans_init(void)
{
	return tzdev_blocking_notifier_register(TZDEV_INIT_NOTIFIER, &cpufreq_trans_init_notifier);
}

tzdev_late_initcall(cpufreq_trans_init);
