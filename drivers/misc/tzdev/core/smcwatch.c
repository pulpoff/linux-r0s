// SPDX-License-Identifier: GPL-2.0-only
/*
 * smcwatch: counts every SMC tzdev makes and, when guard_ms is set, panics
 * the kernel if one has not returned in time. Part of the Galaxy S22 port of
 * Samsung's tzdev; not in Samsung's driver.
 *
 * Why: a call into the secure world that never returns holds its CPU at EL3 or
 * in TEEGRIS, out of Linux's reach. The kernel's hard-lockup detector (buddy,
 * watchdog_thresh 10 s on #15) would panic too, but only with a generic
 * message; the guard fires first and names the call and the CPU, so the
 * pstore record says which SMC hung. With the crash net armed, the panic
 * reboots the phone into TWRP.
 *
 * The guard is a delayed work on the unbound workqueue, so it runs on any
 * CPU that is free, never only on the one that is stuck.
 */
#include <linux/atomic.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/moduleparam.h>
#include <linux/panic.h>
#include <linux/percpu.h>
#include <linux/workqueue.h>

#include "core/smcwatch.h"

#define TZ_SMCWATCH_NR_FIDS	32
#define TZ_SMCWATCH_PERIOD_MS	250

static unsigned int guard_ms;
module_param(guard_ms, uint, 0444);
MODULE_PARM_DESC(guard_ms, "panic if one SMC has not returned within this many ms (0: off; kits use 5000)");

struct tz_smcwatch_cpu {
	u64 start_ns;	/* 0: no SMC in flight on this CPU */
	u32 fid;
};

static DEFINE_PER_CPU(struct tz_smcwatch_cpu, tz_smcwatch_cpu);

static atomic64_t tz_smc_count[TZ_SMCWATCH_NR_FIDS];
static atomic64_t tz_smc_nonzero[TZ_SMCWATCH_NR_FIDS];
static atomic_t tz_smc_last_ret[TZ_SMCWATCH_NR_FIDS];
static atomic_t tz_smc_other;		/* IDs outside 0xb2000000..1f */

static unsigned int tz_smcwatch_index(u32 fid)
{
	if ((fid & 0xffff0000) != 0xb2000000 || (fid & 0xffff) >= TZ_SMCWATCH_NR_FIDS)
		return TZ_SMCWATCH_NR_FIDS;

	return fid & 0xffff;
}

/* Both called with preemption off, around one SMC on this CPU. */
void tz_smcwatch_enter(u32 fid)
{
	struct tz_smcwatch_cpu *w = this_cpu_ptr(&tz_smcwatch_cpu);

	WRITE_ONCE(w->fid, fid);
	WRITE_ONCE(w->start_ns, ktime_get_mono_fast_ns() | 1);
	smp_mb();	/* published before the CPU leaves for the secure world */
}

void tz_smcwatch_exit(u32 fid, u32 ret)
{
	struct tz_smcwatch_cpu *w = this_cpu_ptr(&tz_smcwatch_cpu);
	unsigned int i = tz_smcwatch_index(fid);

	WRITE_ONCE(w->start_ns, 0);

	if (i == TZ_SMCWATCH_NR_FIDS) {
		atomic_inc(&tz_smc_other);
		return;
	}
	atomic64_inc(&tz_smc_count[i]);
	if (ret)
		atomic64_inc(&tz_smc_nonzero[i]);
	atomic_set(&tz_smc_last_ret[i], ret);
}

static void tz_smcwatch_check(struct work_struct *work);
static DECLARE_DELAYED_WORK(tz_smcwatch_work, tz_smcwatch_check);

static void tz_smcwatch_check(struct work_struct *work)
{
	u64 now = ktime_get_mono_fast_ns();
	unsigned int cpu;

	for_each_online_cpu(cpu) {
		struct tz_smcwatch_cpu *w = per_cpu_ptr(&tz_smcwatch_cpu, cpu);
		u64 start = READ_ONCE(w->start_ns);

		if (start && now > start && now - start > (u64)guard_ms * NSEC_PER_MSEC)
			panic("tzdev: SMC %#x on CPU%u has not returned for %llu ms (guard_ms %u)\n",
			      READ_ONCE(w->fid), cpu, (now - start) / NSEC_PER_MSEC, guard_ms);
	}
	queue_delayed_work(system_unbound_wq, &tz_smcwatch_work,
			   msecs_to_jiffies(TZ_SMCWATCH_PERIOD_MS));
}

/* Started before the first SMC; it never stops (the module is never unloaded). */
void tz_smcwatch_guard_start(void)
{
	if (!guard_ms)
		return;
	pr_info("tzdev: SMC guard on: panic after %u ms in one call\n", guard_ms);
	queue_delayed_work(system_unbound_wq, &tz_smcwatch_work,
			   msecs_to_jiffies(TZ_SMCWATCH_PERIOD_MS));
}

/* Only for a load that fails: the work must not outlive the module's text. */
void tz_smcwatch_guard_stop(void)
{
	cancel_delayed_work_sync(&tz_smcwatch_work);
}

int tz_smcwatch_snprint(char *buf, size_t size)
{
	int n = 0;
	unsigned int i;

	for (i = 0; i < TZ_SMCWATCH_NR_FIDS; i++) {
		s64 c = atomic64_read(&tz_smc_count[i]);

		if (!c)
			continue;
		n += scnprintf(buf + n, size - n, "0x%08x:%lld/%lld/0x%x ", 0xb2000000 | i, c,
			       atomic64_read(&tz_smc_nonzero[i]),
			       (u32)atomic_read(&tz_smc_last_ret[i]));
	}
	if (atomic_read(&tz_smc_other))
		n += scnprintf(buf + n, size - n, "other:%d ", atomic_read(&tz_smc_other));
	if (!n)
		n = scnprintf(buf, size, "none ");
	buf[n - 1] = '\n';

	return n;
}
