/*
 * Copyright (C) 2015 Samsung Electronics, Inc.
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

#include <linux/ktime.h>
#include <linux/time64.h>

#include "core/sysdep.h"

void sysdep_get_ts(struct tz_ree_time *ree_ts)
{
	struct timespec64 ts;

	ktime_get_ts64(&ts);
	ree_ts->sec = ts.tv_sec;
	ree_ts->nsec = ts.tv_nsec;
}
