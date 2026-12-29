/*
 * Copyright (C) 2019 Samsung Electronics Co., Ltd All Rights Reserved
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

#ifndef __SYSDEP_H__
#define __SYSDEP_H__

/*
 * Port to Linux 7.3: only what the files built here use. Samsung's version
 * checks for kernels older than 5.10 are gone, and so are the helpers no kept
 * file calls (get_user_pages, CPU notifiers, file hashing, vfs_getattr).
 */

#include <linux/completion.h>
#include <linux/cpumask.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/rcupdate.h>
#include <linux/kernel.h>
#include <linux/mmap_lock.h>
#include <linux/refcount.h>
#include <linux/sched.h>
#include <linux/sched/mm.h>
#include <linux/sched/prio.h>
#include <linux/sched/task.h>
#include <linux/types.h>
#include <linux/wait.h>

#include <asm/barrier.h>

#include "core/ree_time.h"

typedef struct wait_queue_entry wait_queue_t;

#define cpu_isset(cpu, mask)		cpumask_test_cpu((cpu), &(mask))

#define set_mb(var, value)		\
	do {				\
		var = value;		\
		smp_mb();		\
	} while (0)

/*
 * get_task_exe_file() is not exported; this is get_mm_exe_file()'s body. Only
 * for the current task, whose mm cannot go away under it.
 */
static inline struct file *sysdep_get_exe_file(struct task_struct *task)
{
	struct file *exe_file;

	if (!task->mm)
		return NULL;
	rcu_read_lock();
	exe_file = get_file_rcu(&task->mm->exe_file);
	rcu_read_unlock();

	return exe_file;
}
#define sysdep_mm_down_read(mm)		mmap_read_lock(mm)
#define sysdep_mm_up_read(mm)		mmap_read_unlock(mm)

void sysdep_get_ts(struct tz_ree_time *ree_ts);

#endif /* __SYSDEP_H__ */
