// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 2200 suspend-to-idle guard, for bringing up sleep on the Galaxy S22.
 *
 * The r0s kernel has no hardware watchdog and no lockup detector, so a
 * suspend that hangs stays hung until the phone is forced off by hand. This
 * module bounds and logs suspend-to-idle (s2idle) while the drivers learn to
 * sleep, and keeps the devices that cannot sleep yet out of it:
 *
 * - Only s2idle: a suspend to "deep" (PSCI SYSTEM_SUSPEND, amdgpu's full S3
 *   path) and hibernation are refused while the module is loaded.
 *
 * - Held devices: their system sleep callbacks are skipped (the PM core's
 *   syscore flag; runtime PM is untouched). s2idle keeps every power domain
 *   and clock as it is, so a held device loses nothing:
 *     - the UFS host and its device W-LUN (ufs_hold): ufshcd's system
 *       suspend stops the host's clocks and IRQ even at level 0 with the link
 *       up, the way the S9 lost its root file system; resume also issues FMP
 *       SMCs that Samsung's kernel calls by other IDs;
 *     - by name (hold): the watchdog (inactive here; its suspend and resume
 *       would toggle PMU reset/counter bits on the Exynos 850 layout) and the
 *       HSI1 and VTS pin controllers (their suspend_late reads registers in
 *       power domains that may be off, which stalls the SoC).
 *   A held-by-name pin controller that is not held makes the suspend refuse
 *   if its power domain is off (read-only PMU status).
 *
 * - Bounds: one high-resolution timer per online CPU panics (panic=5 then
 *   reboots) if the suspend has not reached this device's noirq step within
 *   stuck_s seconds, and with wake_ms also if the whole sleep has not come
 *   back within wake_ms + stuck_s. With wake_ms the system is woken by a
 *   timer wakeup event wake_ms after that step (timekeeping keeps running in
 *   s2idle while no idle state freezes the tick).
 *
 * - Logging: PMU power-domain states at load, before and after each
 *   transition; the phases this device sees. With printk's console_suspend
 *   off the lines reach the pstore console in RAM.
 *
 * Nothing here writes a PMU register or issues an SMC/HVC; PMU access is
 * regmap reads of power-domain status words only.
 */

#include <linux/device.h>
#include <linux/hrtimer.h>
#include <linux/ktime.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/panic.h>
#include <linux/percpu.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <scsi/scsi_device.h>
#include <ufs/ufshcd.h>

#define GUARD_NAME	"exynos2200-sleep-guard"
#define GUARD_MAX_HOLD	8

static unsigned int wake_ms;
module_param(wake_ms, uint, 0644);
MODULE_PARM_DESC(wake_ms, "wake from s2idle this many ms after the guard's noirq step (0: no timed wake)");

static unsigned int stuck_s = 60;
module_param(stuck_s, uint, 0644);
MODULE_PARM_DESC(stuck_s, "panic if a suspend or resume step is not done in this many s (0: no panic timers)");

static bool ufs_hold = true;
module_param(ufs_hold, bool, 0444);
MODULE_PARM_DESC(ufs_hold, "keep the UFS host and its device W-LUN out of system sleep");

static char *hold = "10050000.watchdog,11240000.pinctrl,15320000.pinctrl";
module_param(hold, charp, 0444);
MODULE_PARM_DESC(hold, "platform devices kept out of system sleep (comma separated)");

static unsigned int sleeps;
module_param(sleeps, uint, 0444);
MODULE_PARM_DESC(sleeps, "s2idle cycles that reached the guard's noirq step and came back");

static unsigned int refused;
module_param(refused, uint, 0444);
MODULE_PARM_DESC(refused, "suspends this module refused");

static unsigned int last_ms;
module_param(last_ms, uint, 0444);
MODULE_PARM_DESC(last_ms, "the last cycle's time from the guard's noirq suspend to its noirq resume");

static bool last_timer_wake;
module_param(last_timer_wake, bool, 0444);
MODULE_PARM_DESC(last_timer_wake, "the last cycle was woken by the guard's wake_ms timer");

/* PMU power-domain status words (bit 0: on), Samsung's s5e9925 flexpmu table */
static const struct {
	const char *name;
	u16 status;
} guard_pd[] = {
	{ "AUD", 0x1884 }, { "BRP", 0x1904 }, { "NOCL1C", 0x1a84 }, { "CHUB", 0x1b04 },
	{ "CSIS", 0x1f04 }, { "CSTAT", 0x1f84 }, { "ALLCSIS", 0x2004 }, { "DPUB", 0x2084 },
	{ "DPUF", 0x2104 }, { "CHUBVTS", 0x2184 }, { "G3DCORE", 0x2284 }, { "STRONG", 0x2304 },
	{ "GNPU0", 0x2384 }, { "GNPU1", 0x2404 }, { "HSI0", 0x2504 }, { "HSI1", 0x2584 },
	{ "LME", 0x2604 }, { "M2M", 0x2684 }, { "MCSC", 0x2784 }, { "MFC0", 0x2804 },
	{ "MFC1", 0x2884 }, { "DNC", 0x2e84 }, { "DSP0", 0x2f84 }, { "VTS", 0x3084 },
	{ "YUVP", 0x3104 }, { "SDMA", 0x3184 }, { "UFD", 0x3304 },
};

#define GUARD_PD_HSI1	0x2584
#define GUARD_PD_VTS	0x3084

/* devices whose sleep callbacks touch a power domain that may be off */
static const struct {
	const char *dev;
	u16 status;
	const char *pd;
} guard_pd_users[] = {
	{ "11240000.pinctrl", GUARD_PD_HSI1, "HSI1" },
	{ "15320000.pinctrl", GUARD_PD_VTS, "VTS" },
};

enum guard_stage {
	GS_IDLE,
	GS_PREPARE,	/* PM_SUSPEND_PREPARE: freezing, then device prepare/suspend */
	GS_NOIRQ,	/* the guard's noirq suspend: the others' noirq, then s2idle */
	GS_RESUME,	/* the guard's noirq resume: early, resume, complete */
};

static const char *const guard_stage_name[] = {
	[GS_IDLE] = "idle",
	[GS_PREPARE] = "freeze/prepare/suspend/suspend_late",
	[GS_NOIRQ] = "noirq/s2idle/resume_noirq",
	[GS_RESUME] = "resume_early/resume/complete",
};

static struct regmap *guard_pmu;
static struct wakeup_source *guard_ws;
static struct platform_device *guard_pdev;
static struct device *guard_held[GUARD_MAX_HOLD];
static unsigned int guard_nheld;
static struct device *guard_ufs;	/* the UFS host, if bound (ref) */
static DEFINE_PER_CPU(struct hrtimer, guard_wd);
static struct hrtimer guard_wake;
static atomic_t guard_stage = ATOMIC_INIT(GS_IDLE);
static unsigned int guard_wd_s;
static ktime_t guard_t_noirq;
static bool guard_woke;

static void guard_snapshot(const char *when)
{
	char *on, *off;
	size_t no = 0, nf = 0;
	unsigned int i, v;

	if (!guard_pmu)
		return;
	on = kzalloc(256, GFP_KERNEL);
	off = kzalloc(256, GFP_KERNEL);
	if (on && off) {
		for (i = 0; i < ARRAY_SIZE(guard_pd); i++) {
			if (regmap_read(guard_pmu, guard_pd[i].status, &v))
				continue;
			if (v & 1)
				no += scnprintf(on + no, 256 - no, " %s", guard_pd[i].name);
			else
				nf += scnprintf(off + nf, 256 - nf, " %s", guard_pd[i].name);
		}
		pr_info(GUARD_NAME ": %s: domains on:%s | off:%s\n", when, on, off);
	}
	kfree(on);
	kfree(off);
}

static bool guard_pd_on(u16 status)
{
	unsigned int v;

	return guard_pmu && !regmap_read(guard_pmu, status, &v) && (v & 1);
}

/* ---- panic timers ---- */

static enum hrtimer_restart guard_wd_fn(struct hrtimer *t)
{
	panic(GUARD_NAME ": %s not done in %u s", guard_stage_name[atomic_read(&guard_stage)],
	      guard_wd_s);
	return HRTIMER_NORESTART;
}

static void guard_wd_arm_one(void *arg)
{
	hrtimer_start(this_cpu_ptr(&guard_wd), *(ktime_t *)arg, HRTIMER_MODE_REL_PINNED_HARD);
}

static void guard_wd_cancel(void)
{
	unsigned int cpu;

	for_each_possible_cpu(cpu)
		hrtimer_cancel(per_cpu_ptr(&guard_wd, cpu));
}

/* one timer per online CPU, so a CPU stuck on a bus access is not the only one */
static void guard_wd_arm(unsigned int s)
{
	ktime_t kt = ktime_set(s, 0);

	guard_wd_cancel();
	if (!s)
		return;
	guard_wd_s = s;
	on_each_cpu(guard_wd_arm_one, &kt, 1);
}

static enum hrtimer_restart guard_wake_fn(struct hrtimer *t)
{
	guard_woke = true;
	pm_wakeup_ws_event(guard_ws, 0, true);
	return HRTIMER_NORESTART;
}

/* ---- checks ---- */

static bool guard_is_held(struct device *dev)
{
	unsigned int i;

	for (i = 0; i < guard_nheld; i++)
		if (guard_held[i] == dev)
			return true;
	return false;
}

static int guard_check(void)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; i < ARRAY_SIZE(guard_pd_users); i++) {
		struct device *dev;

		dev = bus_find_device_by_name(&platform_bus_type, NULL, guard_pd_users[i].dev);
		if (!dev)
			continue;
		if (dev->driver && !dev->power.syscore && !guard_pd_on(guard_pd_users[i].status)) {
			pr_err(GUARD_NAME ": refusing: %s is not held and the %s domain is off\n",
			       guard_pd_users[i].dev, guard_pd_users[i].pd);
			ret = -EBUSY;
		}
		put_device(dev);
	}

	if (guard_ufs && guard_ufs->driver) {
		struct ufs_hba *hba = dev_get_drvdata(guard_ufs);

		if (!guard_ufs->power.syscore && hba && hba->spm_lvl != UFS_PM_LVL_0) {
			pr_err(GUARD_NAME ": refusing: UFS is not held and spm_lvl is %d, not 0\n",
			       hba->spm_lvl);
			ret = -EBUSY;
		}
	}

	for (i = 0; i < guard_nheld; i++) {
		if (!guard_held[i]->power.syscore) {
			pr_err(GUARD_NAME ": refusing: %s is no longer held\n",
			       dev_name(guard_held[i]));
			ret = -EBUSY;
		}
	}
	return ret;
}

/* ---- PM notifier: the outer bounds ---- */

static int guard_pm_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	int ret;

	switch (action) {
	case PM_HIBERNATION_PREPARE:
		refused++;
		pr_err(GUARD_NAME ": refusing hibernation\n");
		return notifier_from_errno(-EBUSY);
	case PM_SUSPEND_PREPARE:
		ret = guard_check();
		if (ret) {
			refused++;
			return notifier_from_errno(ret);
		}
		guard_woke = false;
		atomic_set(&guard_stage, GS_PREPARE);
		guard_snapshot("suspend");
		pr_info(GUARD_NAME ": suspend: %u held, wake_ms %u, stuck_s %u\n", guard_nheld,
			wake_ms, stuck_s);
		guard_wd_arm(stuck_s);
		break;
	case PM_POST_SUSPEND:
		hrtimer_cancel(&guard_wake);
		guard_wd_cancel();
		atomic_set(&guard_stage, GS_IDLE);
		guard_snapshot("resumed");
		pr_info(GUARD_NAME ": resumed: %u sleeps, last %u ms%s\n", sleeps, last_ms,
			last_timer_wake ? " (timer wake)" : "");
		break;
	}
	return NOTIFY_DONE;
}

static struct notifier_block guard_pm_nb = {
	.notifier_call = guard_pm_notify,
	/* the last PREPARE notifier: the panic timers start just before the freezer */
	.priority = INT_MIN,
};

/* ---- the guard's own device: the inner phases ---- */

static int guard_prepare(struct device *dev)
{
	if (pm_suspend_target_state != PM_SUSPEND_TO_IDLE) {
		refused++;
		dev_err(dev, "refusing suspend state %d: only s2idle (freeze) while loaded\n",
			pm_suspend_target_state);
		return -EBUSY;
	}
	return 0;
}

static int guard_suspend_noirq(struct device *dev)
{
	atomic_set(&guard_stage, GS_NOIRQ);
	guard_t_noirq = ktime_get();
	if (wake_ms) {
		/* the rest of noirq, the sleep and the way back to this device's noirq resume */
		guard_wd_arm(stuck_s ? stuck_s + DIV_ROUND_UP(wake_ms, 1000) : 0);
		hrtimer_start(&guard_wake, ms_to_ktime(wake_ms), HRTIMER_MODE_REL_HARD);
	} else {
		/* unbounded sleep: Power (or another wake IRQ) ends it */
		guard_wd_cancel();
	}
	dev_info(dev, "noirq: entering s2idle%s\n", wake_ms ? " (timed wake)" : "");
	return 0;
}

static int guard_resume_noirq(struct device *dev)
{
	hrtimer_cancel(&guard_wake);
	last_ms = ktime_ms_delta(ktime_get(), guard_t_noirq);
	last_timer_wake = guard_woke;
	sleeps++;
	atomic_set(&guard_stage, GS_RESUME);
	guard_wd_arm(stuck_s);
	return 0;
}

static const struct dev_pm_ops guard_pm_ops = {
	.prepare = guard_prepare,
	.suspend_noirq = guard_suspend_noirq,
	.resume_noirq = guard_resume_noirq,
};

static struct platform_driver guard_driver = {
	.driver = {
		.name = GUARD_NAME,
		.pm = &guard_pm_ops,
	},
};

/* ---- holding devices ---- */

static void guard_hold_dev(struct device *dev, const char *why)
{
	if (guard_nheld >= GUARD_MAX_HOLD) {
		pr_warn(GUARD_NAME ": %s: no room to hold it\n", dev_name(dev));
		return;
	}
	device_lock(dev);
	if (dev->power.syscore) {
		device_unlock(dev);
		pr_info(GUARD_NAME ": %s is already out of system sleep\n", dev_name(dev));
		return;
	}
	dev_pm_syscore_device(dev, true);
	device_unlock(dev);
	guard_held[guard_nheld++] = get_device(dev);
	pr_info(GUARD_NAME ": holding %s (%s)\n", dev_name(dev), why);
}

static void guard_hold_ufs(void)
{
	struct ufs_hba *hba;

	guard_ufs = bus_find_device_by_name(&platform_bus_type, NULL, "11100000.ufs");
	if (!guard_ufs) {
		pr_info(GUARD_NAME ": no 11100000.ufs\n");
		return;
	}
	if (!guard_ufs->driver || strcmp(guard_ufs->driver->name, "exynos-ufshc")) {
		pr_warn(GUARD_NAME ": 11100000.ufs is not bound to exynos-ufshc\n");
		put_device(guard_ufs);
		guard_ufs = NULL;
		return;
	}
	hba = dev_get_drvdata(guard_ufs);
	pr_info(GUARD_NAME ": UFS: rpm_lvl %d, spm_lvl %d, crypto %s, W-LUN %s\n", hba->rpm_lvl,
		hba->spm_lvl, hba->caps & UFSHCD_CAP_CRYPTO ? "on" : "off",
		hba->ufs_device_wlun ? dev_name(&hba->ufs_device_wlun->sdev_gendev) : "none");
	if (!ufs_hold)
		return;
	guard_hold_dev(guard_ufs, "UFS host");
	if (hba->ufs_device_wlun)
		guard_hold_dev(&hba->ufs_device_wlun->sdev_gendev, "UFS device W-LUN");
}

static void guard_hold_named(void)
{
	char *list, *p, *name;

	if (!hold || !*hold)
		return;
	list = kstrdup(hold, GFP_KERNEL);
	if (!list)
		return;
	p = list;
	while ((name = strsep(&p, ",")) != NULL) {
		struct device *dev;

		name = strim(name);
		if (!*name)
			continue;
		dev = bus_find_device_by_name(&platform_bus_type, NULL, name);
		if (!dev) {
			pr_info(GUARD_NAME ": no %s\n", name);
			continue;
		}
		if (!guard_is_held(dev))
			guard_hold_dev(dev, dev->driver ? dev->driver->name : "unbound");
		put_device(dev);
	}
	kfree(list);
}

static void guard_release(void)
{
	while (guard_nheld) {
		struct device *dev = guard_held[--guard_nheld];

		device_lock(dev);
		dev_pm_syscore_device(dev, false);
		device_unlock(dev);
		put_device(dev);
	}
	put_device(guard_ufs);
	guard_ufs = NULL;
}

static int __init guard_init(void)
{
	unsigned int cpu, flags;
	int ret;

	guard_pmu = syscon_regmap_lookup_by_compatible("samsung,exynos2200-pmu");
	if (IS_ERR(guard_pmu)) {
		pr_warn(GUARD_NAME ": no PMU regmap (%ld): no domain states\n", PTR_ERR(guard_pmu));
		guard_pmu = NULL;
	}

	for_each_possible_cpu(cpu)
		hrtimer_setup(per_cpu_ptr(&guard_wd, cpu), guard_wd_fn, CLOCK_MONOTONIC,
			      HRTIMER_MODE_REL_PINNED_HARD);
	hrtimer_setup(&guard_wake, guard_wake_fn, CLOCK_MONOTONIC, HRTIMER_MODE_REL_HARD);

	guard_ws = wakeup_source_register(NULL, GUARD_NAME);
	if (!guard_ws)
		return -ENOMEM;

	ret = platform_driver_register(&guard_driver);
	if (ret)
		goto err_ws;

	/* no suspend runs while devices are being held and the guard's device is added */
	flags = lock_system_sleep();
	guard_pdev = platform_device_register_simple(GUARD_NAME, PLATFORM_DEVID_NONE, NULL, 0);
	if (IS_ERR(guard_pdev)) {
		ret = PTR_ERR(guard_pdev);
		unlock_system_sleep(flags);
		goto err_drv;
	}
	guard_hold_ufs();
	guard_hold_named();
	ret = register_pm_notifier(&guard_pm_nb);
	if (ret) {
		guard_release();
		platform_device_unregister(guard_pdev);
		unlock_system_sleep(flags);
		goto err_drv;
	}
	unlock_system_sleep(flags);

	guard_snapshot("load");
	pr_info(GUARD_NAME ": loaded: %u held, wake_ms %u, stuck_s %u\n", guard_nheld, wake_ms,
		stuck_s);
	return 0;

err_drv:
	platform_driver_unregister(&guard_driver);
err_ws:
	wakeup_source_unregister(guard_ws);
	return ret;
}

static void __exit guard_exit(void)
{
	unsigned int flags;

	flags = lock_system_sleep();
	unregister_pm_notifier(&guard_pm_nb);
	hrtimer_cancel(&guard_wake);
	guard_wd_cancel();
	guard_release();
	platform_device_unregister(guard_pdev);
	unlock_system_sleep(flags);
	platform_driver_unregister(&guard_driver);
	wakeup_source_unregister(guard_ws);
	pr_info(GUARD_NAME ": unloaded after %u sleeps, %u refused\n", sleeps, refused);
}

module_init(guard_init);
module_exit(guard_exit);

MODULE_DESCRIPTION("Exynos 2200 suspend-to-idle guard");
MODULE_LICENSE("GPL");
