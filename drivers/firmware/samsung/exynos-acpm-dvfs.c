// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright 2020 Samsung Electronics Co., Ltd.
 * Copyright 2020 Google LLC.
 * Copyright 2025 Linaro Ltd.
 */

#include <linux/array_size.h>
#include <linux/bitfield.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/ktime.h>
#include <linux/types.h>
#include <linux/units.h>

#include "exynos-acpm.h"
#include "exynos-acpm-dvfs.h"

#define ACPM_DVFS_ID			GENMASK(11, 0)
#define ACPM_DVFS_REQ_TYPE		GENMASK(15, 0)

#define ACPM_DVFS_FREQ_REQ		0
#define ACPM_DVFS_FREQ_GET		1

static void acpm_dvfs_init_set_rate_cmd(u32 cmd[4], unsigned int clk_id,
					unsigned long rate)
{
	cmd[0] = FIELD_PREP(ACPM_DVFS_ID, clk_id);
	cmd[1] = rate / HZ_PER_KHZ;
	cmd[2] = FIELD_PREP(ACPM_DVFS_REQ_TYPE, ACPM_DVFS_FREQ_REQ);
	cmd[3] = ktime_to_ms(ktime_get());
}

int acpm_dvfs_set_rate(struct acpm_handle *handle,
		       unsigned int acpm_chan_id, unsigned int clk_id,
		       unsigned long rate)
{
	struct acpm_xfer xfer = {0};
	u32 cmd[4];

	acpm_dvfs_init_set_rate_cmd(cmd, clk_id, rate);
	acpm_set_xfer(&xfer, cmd, ARRAY_SIZE(cmd), acpm_chan_id, false);

	return acpm_do_xfer(handle, &xfer);
}

static void acpm_dvfs_init_get_rate_cmd(u32 cmd[4], unsigned int clk_id)
{
	cmd[0] = FIELD_PREP(ACPM_DVFS_ID, clk_id);
	cmd[2] = FIELD_PREP(ACPM_DVFS_REQ_TYPE, ACPM_DVFS_FREQ_GET);
	cmd[3] = ktime_to_ms(ktime_get());
}

unsigned long acpm_dvfs_get_rate(struct acpm_handle *handle,
				 unsigned int acpm_chan_id, unsigned int clk_id)
{
	struct acpm_xfer xfer;
	unsigned int cmd[4] = {0};
	int ret;

	acpm_dvfs_init_get_rate_cmd(cmd, clk_id);
	acpm_set_xfer(&xfer, cmd, ARRAY_SIZE(cmd), acpm_chan_id, true);

	ret = acpm_do_xfer(handle, &xfer);
	if (ret)
		return 0;

	return xfer.rxd[1] * HZ_PER_KHZ;
}

#ifdef CONFIG_DEBUG_FS
#include <linux/debugfs.h>
#include <linux/fs.h>
#include <linux/uaccess.h>

/*
 * Bring-up access to ACPM DVFS: write "<chan> <id>" to read a domain's rate,
 * "<chan> <id> <kHz>" to request one; reading returns the last result.
 */
static struct acpm_handle *acpm_dvfs_dbg_handle;
static char acpm_dvfs_dbg_result[80];

static ssize_t acpm_dvfs_dbg_write(struct file *file, const char __user *ubuf,
				   size_t len, loff_t *ppos)
{
	unsigned int chan, id;
	unsigned long khz;
	char buf[64];
	int n, ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';

	n = sscanf(buf, "%u %i %lu", &chan, &id, &khz);
	if (n == 2) {
		unsigned long hz = acpm_dvfs_get_rate(acpm_dvfs_dbg_handle, chan, id);

		snprintf(acpm_dvfs_dbg_result, sizeof(acpm_dvfs_dbg_result),
			 "get chan %u id %u = %lu kHz\n", chan, id, hz / HZ_PER_KHZ);
	} else if (n == 3) {
		ret = acpm_dvfs_set_rate(acpm_dvfs_dbg_handle, chan, id,
					 khz * HZ_PER_KHZ);
		snprintf(acpm_dvfs_dbg_result, sizeof(acpm_dvfs_dbg_result),
			 "set chan %u id %u <- %lu kHz (%d)\n", chan, id, khz, ret);
	} else {
		return -EINVAL;
	}
	return len;
}

static ssize_t acpm_dvfs_dbg_read(struct file *file, char __user *ubuf,
				  size_t len, loff_t *ppos)
{
	return simple_read_from_buffer(ubuf, len, ppos, acpm_dvfs_dbg_result,
				       strlen(acpm_dvfs_dbg_result));
}

static const struct file_operations acpm_dvfs_dbg_fops = {
	.write = acpm_dvfs_dbg_write,
	.read = acpm_dvfs_dbg_read,
	.llseek = default_llseek,
};

void acpm_dvfs_debugfs_init(struct acpm_handle *handle)
{
	acpm_dvfs_dbg_handle = handle;
	debugfs_create_file("acpm-dvfs", 0600, NULL, NULL, &acpm_dvfs_dbg_fops);
}
#else
void acpm_dvfs_debugfs_init(struct acpm_handle *handle) { }
#endif
