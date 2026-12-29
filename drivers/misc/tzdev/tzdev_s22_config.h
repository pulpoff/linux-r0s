/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The tzdev feature set for the Galaxy S22 (r0s, SM-S901B, Exynos 2200),
 * included first in every file of the module (Makefile: -include).
 *
 * Samsung's Kconfig made these selectable; here they are fixed. The values
 * are those of the stock r0s kernel (S901BXXSPGZK3, /proc/config.gz of the
 * phone), except where a comment says otherwise.
 */
#ifndef __TZDEV_S22_CONFIG_H__
#define __TZDEV_S22_CONFIG_H__

/* An out-of-tree (M=) build has no CONFIG_TZDEV: it is always a module. */
#if !defined(CONFIG_TZDEV) && !defined(CONFIG_TZDEV_MODULE)
#define CONFIG_TZDEV_MODULE 1
#endif

/* SMC IDs in the Trusted OS range, fast, SMC32: 0xb2000000 | fid. */
#define CONFIG_TZDEV_USE_ARM_CALLING_CONVENTION 1
/* 32-bit PFNs (TZDEV_SK_PFNS_64BIT unset): all of the S22's RAM is below 2^44. */
/* One aux channel and one log buffer per CPU. */
#define CONFIG_TZDEV_SK_MULTICORE 1

/*
 * The IWI interrupts. Only fallbacks in Samsung's code; this port takes them
 * from the "samsung,teegris" DT node and refuses to start without it, since
 * on a mainline kernel a raw number is a Linux IRQ number, not a GIC one.
 */
#define CONFIG_TZDEV_IWI_EVENT 900
#define CONFIG_TZDEV_IWI_PANIC 901

/* The secure world's log, 8 pages per CPU, read after every SMC. */
#define CONFIG_TZLOG 1
#define CONFIG_TZLOG_PG_CNT 8
/* TEEGRIS's boot log, read once at init. */
#define CONFIG_TZ_BOOT_LOG 1
#define CONFIG_TZ_BOOT_LOG_PG_CNT 1

#define CONFIG_TEEGRIS_VERSION 4

/*
 * CPU frequencies for the iwservice channel. Stock gets them from Samsung's
 * exynos-acme cpufreq driver; here they are read once when the channel is
 * up (extensions/cpufreq_trans.c).
 */
#define CONFIG_TZDEV_CPUFREQ_TRANSITION 1

/*
 * Left unset on purpose (stock value in brackets):
 *  TZDEV_SWD_PANIC_IS_CRITICAL [y]  a secure-world panic logs and stops tzdev
 *                                   instead of panicking the kernel.
 *  TZIRS [y]                        "Integrity reporting system": an ioctl that
 *                                   passes any arguments to SMC 0xb200000b, whose
 *                                   commands include setting integrity flags
 *                                   (on Qualcomm, a SW fuse). Never in this port.
 *  TZTUI, TZDEV_HOTPLUG, TZDEV_BOOST, TZDEV_DEPLOY_TZAR, TZ_SCMA, ION_FD2PHYS,
 *  TZ_NWFS, TZDEV_DEBUG (profiler, panic dump, PMF, tracing),
 *  TZDEV_QC_CRYPTO_CLOCKS_*         [unset or absent in stock too]: not built.
 */

#endif /* __TZDEV_S22_CONFIG_H__ */
