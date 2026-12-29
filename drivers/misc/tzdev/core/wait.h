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

#ifndef __TZ_WAIT_H__
#define __TZ_WAIT_H__

#include <linux/sched/signal.h>
#include <linux/wait.h>

/*
 * Port to Linux 7.3. Samsung's "uninterruptible freezable" wait slept in
 * TASK_UNINTERRUPTIBLE between freezer_do_not_count() and freezer_count(),
 * which no longer exist. Kernel sockets (ree_time's, the kernel TEE client's)
 * wait here for as long as the secure world is quiet, which is forever when
 * nothing uses them; in TASK_UNINTERRUPTIBLE that is a hung task, and the
 * S22 kernel panics on one after 240 s (BOOTPARAM_HUNG_TASK_PANIC). TASK_IDLE
 * is the same uninterruptible sleep without the hung-task check and without
 * counting in the load average. The waiters here are kernel threads, which
 * the freezer skips anyway.
 */
#define wait_event_uninterruptible_freezable_nested(wq, condition)		\
({										\
	DEFINE_WAIT_FUNC(wait, woken_wake_function);				\
	add_wait_queue(&wq, &wait);						\
	while (!(condition))							\
		wait_woken(&wait, TASK_IDLE, MAX_SCHEDULE_TIMEOUT);		\
	remove_wait_queue(&wq, &wait);						\
})

#define wait_event_interruptible_nested(wq, condition)				\
({										\
	DEFINE_WAIT_FUNC(wait, woken_wake_function);				\
	long __ret = 0;								\
	add_wait_queue(&wq, &wait);						\
	while (!(condition)) {							\
		if (signal_pending(current)) {					\
			__ret = -ERESTARTSYS;					\
			break;							\
		}								\
		wait_woken(&wait, TASK_INTERRUPTIBLE,				\
			MAX_SCHEDULE_TIMEOUT);					\
	}									\
	remove_wait_queue(&wq, &wait);						\
	__ret;									\
})

#endif /* __TZ_WAIT_H__ */
