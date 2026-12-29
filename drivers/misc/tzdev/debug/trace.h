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

#ifndef _TRACE_TZDEV_H
#define _TRACE_TZDEV_H

/*
 * TZDEV_TRACING is not built in this port (it needs TZDEV_DEBUG); these are
 * the empty forms Samsung's header produced with it off.
 */
struct tzdev_smc_data;

static inline void trace_tzdev_ioctl(unsigned int num) {}
static inline void trace_tzdev_pre_smc(struct tzdev_smc_data *data) {}
static inline void trace_tzdev_post_smc(struct tzdev_smc_data *data) {}
static inline void trace_tzdev_worker(const char *str, int ret) {}
static inline void trace_tzdev_uiwsock(const char *str, int ret) {}

#endif /* _TRACE_TZDEV_H */
