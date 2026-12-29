/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * smcwatch: counts every SMC tzdev makes and, when guard_ms is set, panics
 * the kernel if one has not returned in time. Part of the Galaxy S22 port of
 * Samsung's tzdev; not in Samsung's driver.
 */
#ifndef __TZ_SMCWATCH_H__
#define __TZ_SMCWATCH_H__

#include <linux/types.h>

void tz_smcwatch_enter(u32 fid);
void tz_smcwatch_exit(u32 fid, u32 ret);
void tz_smcwatch_guard_start(void);
void tz_smcwatch_guard_stop(void);
int tz_smcwatch_snprint(char *buf, size_t size);

#endif /* __TZ_SMCWATCH_H__ */
