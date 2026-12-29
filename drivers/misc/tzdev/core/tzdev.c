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

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/cpu.h>
#include <linux/export.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqdesc.h>
#include <linux/ioctl.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/mmzone.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/pid.h>
#include <linux/platform_device.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/time.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>
#include <linux/ctype.h>
#include <linux/moduleparam.h>

#include <tzdev/tzdev.h>

#include "tzdev_internal.h"
#include "core/cdev.h"
#include "core/deploy_tzar.h"
#include "core/iwio.h"
#include "core/iwlog.h"
#include "core/iwservice.h"
#include "core/iwsock.h"
#include "core/kthread_pool.h"
#include "core/log.h"
#include "core/mem.h"
#include "core/notifier.h"
#include "core/platform.h"
#include "core/smcwatch.h"
#include "core/subsystem.h"
#include "core/sysdep.h"
#include "debug/iw_boot_log.h"
#include "debug/panic_dump.h"
#include "debug/pmf.h"
#include "debug/profiler.h"
#include "debug/trace.h"
#include "extensions/boost.h"

MODULE_AUTHOR("Jaemin Ryu <jm77.ryu@samsung.com>");
MODULE_AUTHOR("Vasily Leonenko <v.leonenko@samsung.com>");
MODULE_AUTHOR("Alex Matveev <alex.matveev@samsung.com>");
MODULE_DESCRIPTION("TZDEV driver");
MODULE_LICENSE("GPL");
#ifdef CONFIG_SAMSUNG_GKI_KERNEL
MODULE_IMPORT_NS(VFS_internal_I_am_really_a_filesystem_and_am_NOT_a_driver);
#endif /* CONFIG_SAMSUNG_GKI_KERNEL */

enum tzdev_swd_state {
	TZDEV_SWD_DOWN,
	TZDEV_SWD_UP,
	TZDEV_SWD_DEAD
};

enum tzdev_iwi_id {
	TZDEV_IWI_EVENT,
	TZDEV_IWI_PANIC
};

struct tzdev_fd_data {
	unsigned int boost_state;
	struct mutex mutex;
	void *platform_data;
};

static atomic_t tzdev_swd_state = ATOMIC_INIT(TZDEV_SWD_DOWN);
static int iwi_event, iwi_panic;
static struct tzio_sysconf tz_sysconf;
static atomic_t nwd_sysconf_flags = ATOMIC_INIT(0);

static irqreturn_t tzdev_event_handler(int irq, void *ptr);
#if CONFIG_TZDEV_IWI_PANIC != 0
static irqreturn_t tzdev_panic_handler(int irq, void *ptr);
#endif

static int tzdev_sysconf_init(void)
{
	int ret = 0;
	struct tz_iwio_aux_channel *ch;

	tz_sysconf.nwd_sysconf.flags = atomic_read(&nwd_sysconf_flags);

	ch = tz_iwio_get_aux_channel();

	memcpy(ch->buffer, &tz_sysconf.nwd_sysconf, sizeof(struct tzio_nwd_sysconf));

	ret = tzdev_smc_sysconf();
	if (ret) {
		log_error(tzdev, "tzdev_smc_sysconf() failed with %d\n", ret);
		goto out;
	}

	memcpy(&tz_sysconf.swd_sysconf, ch->buffer, sizeof(struct tzio_swd_sysconf));
out:
	tz_iwio_put_aux_channel();

	return ret;
}

static int tzdev_get_sysconf(struct file *filp, unsigned long arg)
{
	struct tzio_sysconf __user *argp = (struct tzio_sysconf __user *)arg;
	if (copy_to_user(argp, &tz_sysconf, sizeof(struct tzio_sysconf)))
		return -EFAULT;

	return 0;
}

static int tzdev_boost_on(struct file *filp)
{
	int ret = 0;
	struct tzdev_fd_data *data = filp->private_data;

	mutex_lock(&data->mutex);

	if (!data->boost_state) {
		tz_boost_enable();
		data->boost_state = 1;
	} else {
		ret = -EBUSY;
	}
	mutex_unlock(&data->mutex);

	return ret;
}

static int tzdev_boost_off(struct file *filp)
{
	int ret = 0;
	struct tzdev_fd_data *data = filp->private_data;

	mutex_lock(&data->mutex);

	if (data->boost_state) {
		tz_boost_disable();
		data->boost_state = 0;
	} else {
		ret = -EBUSY;
	}
	mutex_unlock(&data->mutex);

	return ret;
}

static int tzdev_open(struct inode *inode, struct file *filp)
{
	int ret;
	struct tzdev_fd_data *data;

	data = kzalloc(sizeof(struct tzdev_fd_data), GFP_KERNEL);
	if (!data) {
		log_error(tzdev, "Failed to allocate private data\n");
		return -ENOMEM;
	}

	mutex_init(&data->mutex);

	data->platform_data = tzdev_platform_open();
	if (IS_ERR(data->platform_data)) {
		ret = PTR_ERR(data->platform_data);
		log_error(tzdev, "Failed to create platform data, error=%d\n", ret);
		goto release;
	}
	filp->private_data = data;

	return 0;
release:
	mutex_destroy(&data->mutex);
	kfree(data);

	return ret;
}

static int tzdev_release(struct inode *inode, struct file *filp)
{
	struct tzdev_fd_data *data = filp->private_data;

	tzdev_platform_release(data->platform_data);

	tzdev_boost_off(filp);

	mutex_destroy(&data->mutex);

	kfree(data);

	return 0;
}

static long tzdev_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct tzdev_fd_data *data = filp->private_data;

	trace_tzdev_ioctl(cmd);

	switch (cmd) {
	case TZIO_GET_SYSCONF:
		return tzdev_get_sysconf(filp, arg);
	case TZIO_BOOST_ON:
		return tzdev_boost_on(filp);
	case TZIO_BOOST_OFF:
		return tzdev_boost_off(filp);
	}

	return tzdev_platform_ioctl(data->platform_data, cmd, arg);
}

static const struct file_operations tzdev_fops = {
	.owner = THIS_MODULE,
	.open = tzdev_open,
	.release = tzdev_release,
	.unlocked_ioctl = tzdev_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = tzdev_ioctl,
#endif /* CONFIG_COMPAT */
};

static struct tz_cdev tzdev_cdev = {
	.name = "tzdev",
	.fops = &tzdev_fops,
	.owner = THIS_MODULE,
};

/* Port: irq_to_desc() is not exported any more; irq_get_irq_data() is. */
static unsigned int tzdev_virq_to_hwirq(unsigned int virq)
{
	struct irq_data *data = irq_get_irq_data(virq);

	data = data->parent_data ? : data;

	return irqd_to_hwirq(data);
}

static struct device_node *tzdev_iwi_node(void)
{
	struct device_node *node;

	node = of_find_compatible_node(NULL, NULL, "samsung,blowfish");
	if (!node)
		node = of_find_compatible_node(NULL, NULL, "samsung,teegris");

	return node;
}

static unsigned int tzdev_get_iwi(unsigned int idx)
{
	unsigned int iwi;
	struct device_node *node;

	node = tzdev_iwi_node();
	if (!node)
		return 0;

	iwi = irq_of_parse_and_map(node, idx);
	of_node_put(node);

	return iwi;
}

/*
 * Port: Samsung fell back to CONFIG_TZDEV_IWI_EVENT/PANIC (900/901) when the
 * DT has no teegris node. Those are GIC numbers; request_irq() takes Linux
 * IRQ numbers, which on this kernel are something else. Without the node,
 * refuse.
 */
static int tzdev_register_iwis(void)
{
	int ret;
	unsigned int hw_iwi_event;
#if CONFIG_TZDEV_IWI_PANIC != 0
	unsigned int hw_iwi_panic;
#endif

	iwi_event = tzdev_get_iwi(TZDEV_IWI_EVENT);
	if (!iwi_event) {
		log_error(tzdev, "No IWI_EVENT interrupt: the DT needs a \"samsung,teegris\" node\n");
		return -ENODEV;
	}
	hw_iwi_event = tzdev_virq_to_hwirq(iwi_event);

	ret = request_irq(iwi_event, tzdev_event_handler, 0, "tzdev_iwi_event", NULL);
	if (ret) {
		log_error(tzdev, "Event IWI registration failed: %d\n", ret);
		iwi_event = 0;
		return ret;
	}

#if CONFIG_TZDEV_IWI_PANIC != 0
	iwi_panic = tzdev_get_iwi(TZDEV_IWI_PANIC);
	if (!iwi_panic) {
		log_error(tzdev, "No IWI_PANIC interrupt in the \"samsung,teegris\" node\n");
		free_irq(iwi_event, 0);
		iwi_event = 0;
		return -ENODEV;
	}
	hw_iwi_panic = tzdev_virq_to_hwirq(iwi_panic);

	ret = request_irq(iwi_panic, tzdev_panic_handler, 0, "tzdev_iwi_panic", NULL);
	if (ret) {
		log_error(tzdev, "Panic IWI registration failed: %d\n", ret);
		free_irq(iwi_event, 0);
		iwi_event = 0;
		iwi_panic = 0;
		return ret;
	}
	tz_sysconf.nwd_sysconf.iwi_panic = hw_iwi_panic;
#endif
	tz_sysconf.nwd_sysconf.iwi_event = hw_iwi_event;

	log_info(tzdev, "IWIs: event irq %u (hwirq %u), panic irq %u (hwirq %u)\n",
		 iwi_event, hw_iwi_event, iwi_panic, tz_sysconf.nwd_sysconf.iwi_panic);

	return ret;
}

static void tzdev_unregister_iwis(void)
{
	if (iwi_event) {
		free_irq(iwi_event, 0);
		iwi_event = 0;
	}

	if (iwi_panic) {
		free_irq(iwi_panic, 0);
		iwi_panic = 0;
	}
}

static irqreturn_t tzdev_event_handler(int irq, void *ptr)
{
	tz_kthread_pool_cmd_send();

	return IRQ_HANDLED;
}

#if CONFIG_TZDEV_IWI_PANIC != 0
static void dump_kernel_panic_bh(struct work_struct *work)
{
	tz_iw_boot_log_read();
#if defined(CONFIG_TZDEV_SWD_PANIC_IS_CRITICAL)
	tz_iwlog_fini();
	panic("tzdev: IWI_PANIC raised\n");
#else
	tzdev_run_fini_sequence();
	tzdev_set_result("SWD-PANIC: IWI_PANIC raised, tzdev stopped until the reboot");
	printk("tzdev: IWI_PANIC raised\n");
#endif
}

static DECLARE_WORK(dump_kernel_panic, dump_kernel_panic_bh);

static irqreturn_t tzdev_panic_handler(int irq, void *ptr)
{
	schedule_work(&dump_kernel_panic);
	return IRQ_HANDLED;
}
#endif

/*
 * Port: how far the module goes when it loads, so a bring-up kit can test the
 * secure world step by step. Each real stage runs once per boot: the module
 * never unloads (as stock: pages given to the secure world are never freed).
 *   0 dry        logs the plan, makes no SMC, refuses to stay loaded (default)
 *   1 handshake  only CONNECT_AUX per CPU, BOOT_LOG_READ and SYSCONF; no
 *                interrupt, kthread, channel, socket or device node
 *   2 init       Samsung's full init sequence, the IWIs, the kthread pool, the
 *                REE time service and /dev/tzdev, /dev/tziwsock, /dev/tziwshmem;
 *                no trusted application is loaded: that needs user space
 */
static unsigned int stage;
module_param(stage, uint, 0444);
MODULE_PARM_DESC(stage, "0: dry run, no call (default); 1: handshake only; 2: full init");

static char tzdev_result[256] = "not run";
module_param_string(result, tzdev_result, sizeof(tzdev_result), 0444);
MODULE_PARM_DESC(result, "outcome of the stage that ran (read only)");

static char tzdev_swd_sysconf[512] = "none";
module_param_string(swd_sysconf, tzdev_swd_sysconf, sizeof(tzdev_swd_sysconf), 0444);
MODULE_PARM_DESC(swd_sysconf, "what TEEGRIS returned to SYSCONF (read only)");

static int tzdev_smc_stats_get(char *buf, const struct kernel_param *kp)
{
	return tz_smcwatch_snprint(buf, PAGE_SIZE);
}

static const struct kernel_param_ops tzdev_smc_stats_ops = {
	.get = tzdev_smc_stats_get,
};
module_param_cb(smc_stats, &tzdev_smc_stats_ops, NULL, 0444);
MODULE_PARM_DESC(smc_stats, "per SMC ID: calls/non-zero returns/last return (read only)");

void tzdev_set_result(const char *msg)
{
	strscpy(tzdev_result, msg, sizeof(tzdev_result));
	pr_info("tzdev: result: %s\n", tzdev_result);
}

static void tzdev_format_sysconf(void)
{
	struct tzio_swd_sysconf *sw = &tz_sysconf.swd_sysconf;
	char ver[SYSCONF_SWD_VERSION_LEN];
	unsigned int i, n;

	for (i = 0; i < sizeof(ver) - 1 && sw->version[i]; i++)
		ver[i] = isprint(sw->version[i]) ? sw->version[i] : '?';
	ver[i] = 0;

	n = scnprintf(tzdev_swd_sysconf, sizeof(tzdev_swd_sysconf),
		      "os_version=%#x cpu_num=%u flags=%#x nr_clusters=%u clusters=",
		      sw->os_version, sw->cpu_num, sw->flags, sw->nr_clusters);
	for (i = 0; i < CPU_CLUSTER_MAX; i++)
		n += scnprintf(tzdev_swd_sysconf + n, sizeof(tzdev_swd_sysconf) - n, "%u/%u/%#x%s",
			       sw->cluster_info[i].type, sw->cluster_info[i].nr_cpus,
			       sw->cluster_info[i].mask, i + 1 < CPU_CLUSTER_MAX ? "," : "");
	scnprintf(tzdev_swd_sysconf + n, sizeof(tzdev_swd_sysconf) - n, " version=\"%s\"", ver);
	pr_info("tzdev: swd sysconf: %s\n", tzdev_swd_sysconf);
}

/*
 * Stock calls these from tzdev_probe() on whatever CPU insmod runs on; here
 * they run on CPU 0 (work_on_cpu), one of the placements stock can get.
 * TEEGRIS binds the n-th CONNECT_AUX page to its CPU n and finds a caller's
 * page by the calling CPU, so Linux CPU n must be MPIDR 0x100 * n, as in the
 * stock kernel: tzdev_check_cpus() checks that.
 */
static long tzdev_handshake_on_cpu0(void *unused)
{
	int ret;

	/*
	 * The IWI numbers SYSCONF passes, as stage 2 and stock pass them (the GIC
	 * hwirqs of the DT node). Nothing requests them in this stage, so the
	 * GIC keeps both disabled: an IWI raised now is not delivered.
	 */
	tz_sysconf.nwd_sysconf.iwi_event = CONFIG_TZDEV_IWI_EVENT;
	tz_sysconf.nwd_sysconf.iwi_panic = CONFIG_TZDEV_IWI_PANIC;

	ret = tz_iwio_init();
	if (ret) {
		snprintf(tzdev_result, sizeof(tzdev_result),
			 "STOPPED: CONNECT_AUX failed (%d); nothing after it was called", ret);
		return ret;
	}
	tz_iw_boot_log_read();
	ret = tzdev_sysconf_init();
	if (ret) {
		snprintf(tzdev_result, sizeof(tzdev_result),
			 "STOPPED: SYSCONF returned %d after CONNECT_AUX x%u and BOOT_LOG_READ",
			 ret, NR_SW_CPU_IDS);
		return ret;
	}
	tzdev_format_sysconf();
	snprintf(tzdev_result, sizeof(tzdev_result),
		 "OK: handshake: CONNECT_AUX x%u, BOOT_LOG_READ, SYSCONF all returned",
		 NR_SW_CPU_IDS);

	return 0;
}

static long tzdev_init_on_cpu0(void *unused)
{
	return tzdev_run_init_sequence();
}

int tzdev_run_init_sequence_on_cpu0(void)
{
	int ret;

	ret = work_on_cpu(0, tzdev_init_on_cpu0, NULL);
	if (ret) {
		if (!strncmp(tzdev_result, "not run", 7))
			snprintf(tzdev_result, sizeof(tzdev_result),
				 "STOPPED: init sequence failed (%d); see the TZDEV ERR lines", ret);
	} else {
		tzdev_format_sysconf();
		snprintf(tzdev_result, sizeof(tzdev_result),
			 "OK: init: channels, IWIs %u/%u, SYSCONF, device nodes",
			 tz_sysconf.nwd_sysconf.iwi_event, tz_sysconf.nwd_sysconf.iwi_panic);
	}
	pr_info("tzdev: result: %s\n", tzdev_result);

	return ret;
}

static int tzdev_check_cpus(void)
{
	unsigned int cpu;

	if (!of_machine_is_compatible("samsung,exynos2200")) {
		pr_err("tzdev: not an Exynos 2200: this port is for the Galaxy S22\n");
		return -ENODEV;
	}
	if (nr_cpu_ids != 8 || num_online_cpus() != 8) {
		pr_err("tzdev: %u possible, %u online CPUs: TEEGRIS has 8 aux channels; cold boot with all 8\n",
		       nr_cpu_ids, num_online_cpus());
		return -EINVAL;
	}
	for_each_possible_cpu(cpu) {
		struct device_node *np = of_get_cpu_node(cpu, NULL);
		const __be32 *reg = np ? of_get_property(np, "reg", NULL) : NULL;
		u64 hwid = reg ? of_read_number(reg, of_n_addr_cells(np)) : ~0ULL;

		of_node_put(np);
		if (hwid != 0x100 * cpu) {
			pr_err("tzdev: CPU%u is MPIDR %#llx, not %#x as on the stock kernel\n",
			       cpu, (unsigned long long)hwid, 0x100 * cpu);
			return -EINVAL;
		}
	}

	return 0;
}

static int __init tzdev_init(void)
{
	int rc;

	if (stage > 2) {
		pr_err("tzdev: stage %u: only 0 (dry), 1 (handshake) and 2 (init)\n", stage);
		return -EINVAL;
	}
	rc = tzdev_check_cpus();
	if (rc)
		return rc;

	if (stage == 0) {
		struct device_node *node = tzdev_iwi_node();

		pr_info("tzdev: DRY RUN (stage 0): no SMC is made\n");
		pr_info("tzdev: plan for stage 1: CONNECT_AUX %#x x%u, BOOT_LOG_READ %#x (pfn, %u), SYSCONF %#x (nwd {%u, %u, 0x%x})\n",
			TZDEV_SMC_CONNECT_AUX, NR_SW_CPU_IDS, TZDEV_SMC_BOOT_LOG_READ,
			CONFIG_TZ_BOOT_LOG_PG_CNT, TZDEV_SMC_SYSCONF,
			CONFIG_TZDEV_IWI_EVENT, CONFIG_TZDEV_IWI_PANIC, 0);
		pr_info("tzdev: plan for stage 2: + CONNECT %#x (service, log x%u, socket events), IWIs from the DT, SYSCONF, then SCHEDULE %#x on secure-world demand\n",
			TZDEV_SMC_CONNECT, NR_SW_CPU_IDS, TZDEV_SMC_SCHEDULE);
		pr_info("tzdev: DT teegris node: %s\n", node ? "present" : "absent (stage 2 would refuse)");
		of_node_put(node);
		pr_info("tzdev: DRY: nothing called, module not kept\n");
		return -ECANCELED;
	}

	/* From here on the module stays loaded, whatever happens. */
	tz_smcwatch_guard_start();

	if (stage == 1) {
		pr_info("tzdev: stage 1 (handshake): CONNECT_AUX x%u, BOOT_LOG_READ, SYSCONF on CPU0\n",
			NR_SW_CPU_IDS);
		rc = work_on_cpu(0, tzdev_handshake_on_cpu0, NULL);
		pr_info("tzdev: result: %s\n", tzdev_result);
		return 0;
	}

	{
		struct device_node *node = tzdev_iwi_node();

		if (!node || of_irq_count(node) < 2) {
			pr_err("tzdev: stage 2 needs a \"samsung,teegris\" DT node with the two IWI interrupts\n");
			of_node_put(node);
			tz_smcwatch_guard_stop();
			return -ENODEV;
		}
		of_node_put(node);
	}

	pr_info("tzdev: stage 2 (init): Samsung's init sequence on CPU0\n");
	rc = tzdev_call_init_array();
	if (rc) {
		log_error(tzdev, "tzdev_platform_init() failed to init submodules error=%d\n", rc);
		snprintf(tzdev_result, sizeof(tzdev_result),
			 "STOPPED: submodule init failed (%d) before any SMC", rc);
		/* Port: stock left the per-CPU workers running in freed module text */
		tz_kthread_pool_fini();
		tz_smcwatch_guard_stop();
		return rc;
	}

	rc = tzdev_platform_register();
	if (rc)
		log_error(tzdev, "tzdev_platform_init() failed with error=%d\n", rc);

	/* As stock: even if the init sequence failed, the module stays. */
	return 0;
}

module_init(tzdev_init);

struct tzio_sysconf *tzdev_sysconf(void)
{
	return &tz_sysconf;
}

unsigned int tzdev_is_up(void)
{
	return atomic_read(&tzdev_swd_state) == TZDEV_SWD_UP;
}
EXPORT_SYMBOL(tzdev_is_up);

int tzdev_smc(struct tzdev_smc_data *data)
{
	int ret;

	trace_tzdev_pre_smc(data);

	tzdev_atomic_notifier_run(TZDEV_PRE_SMC_NOTIFIER);
	tzprofiler_pre_smc_call_direct();

	log_debug(tzdev, "enter: args={0x%x 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x}\n",
			data->args[0], data->args[1], data->args[2], data->args[3],
			data->args[4], data->args[5], data->args[6]);

	ret = tzdev_platform_smc_call(data);

	log_debug(tzdev, "tzdev_smc_cmd: exit: args={0x%x 0x%x 0x%x 0x%x} ret=%d\n",
			data->args[0], data->args[1], data->args[2], data->args[3], ret);

	tzdev_atomic_notifier_run(TZDEV_POST_SMC_NOTIFIER);
	tzprofiler_post_smc_call_direct();

	trace_tzdev_post_smc(data);

	return ret;
}

int tzdev_run_init_sequence(void)
{
	int ret = -ESHUTDOWN;

	if (atomic_read(&tzdev_swd_state) != TZDEV_SWD_DOWN)
		return 0;

	if (tz_iwio_init())
		goto out;
	if (tz_iwservice_init())
		goto out;
	if (tz_panic_dump_init())
		goto out;
	if (tz_iwlog_init())
		goto out;

	/* IW log initialized, time to read boot log */
	tz_iw_boot_log_read();

	if (tzdev_mem_init())
		goto tzdev_mem_init_failed;
	if (tz_iwsock_init())
		goto tz_iwsock_init_failed;
	if (tzdev_register_iwis())
		goto tzdev_register_iwis_failed;
	if (tzdev_sysconf_init())
		goto tzdev_sysconf_init_failed;

	ret = tz_cdev_register(&tzdev_cdev);
	if (ret) {
		log_error(tzdev, "Failed to register tzdev device, error=%d\n", ret);
		ret = -ESHUTDOWN;
		goto tzdev_cdev_register_failed;
	}

	tzdev_blocking_notifier_run(TZDEV_INIT_NOTIFIER);
	BUG_ON(atomic_cmpxchg(&tzdev_swd_state, TZDEV_SWD_DOWN, TZDEV_SWD_UP));

	if (tzdev_deploy_tzar()) {
		ret = -ESHUTDOWN;
		goto tzdev_deploy_tzar_failed;
	}

	return 0;

tzdev_deploy_tzar_failed:
	tzdev_blocking_notifier_run(TZDEV_FINI_NOTIFIER);

	atomic_set(&tzdev_swd_state, TZDEV_SWD_DEAD);
	tz_cdev_unregister(&tzdev_cdev);
tzdev_cdev_register_failed:
	tzdev_unregister_iwis();
tzdev_sysconf_init_failed:
tzdev_register_iwis_failed:
	tz_iwsock_fini();
tz_iwsock_init_failed:
	tzdev_mem_fini();
tzdev_mem_init_failed:
	tz_iwlog_fini();
out:
	return ret;
}

void tzdev_run_fini_sequence(void)
{
	atomic_set(&tzdev_swd_state, TZDEV_SWD_DEAD);

	tzdev_blocking_notifier_run(TZDEV_FINI_NOTIFIER);

	tz_cdev_unregister(&tzdev_cdev);
	tzdev_unregister_iwis();
	tz_kthread_pool_fini();
	tz_iwsock_fini();
	tz_iwlog_fini();
}

void tzdev_set_nwd_sysconf_flag(unsigned int flag)
{
	atomic_or(flag, &nwd_sysconf_flags);
}
