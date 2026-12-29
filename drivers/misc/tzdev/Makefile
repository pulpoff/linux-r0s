# SPDX-License-Identifier: GPL-2.0-only
#
# Samsung tzdev for the Galaxy S22 (Exynos 2200). Built in tree with
# CONFIG_TZDEV=m, or out of tree with M= against a configured kernel; either
# way the feature set is the one in tzdev_s22_config.h.

obj-$(if $(CONFIG_TZDEV),$(CONFIG_TZDEV),m) += tzdev.o

ccflags-y += -include $(src)/tzdev_s22_config.h
ccflags-y += -I$(src)/include -I$(src)

# Core
tzdev-y += core/cdev.o
tzdev-y += core/cred.o
tzdev-y += core/event.o
tzdev-y += core/iwio.o
tzdev-y += core/iwlog.o
tzdev-y += core/iwservice.o
tzdev-y += core/iwsock.o
tzdev-y += core/kthread_pool.o
tzdev-y += core/log.o
tzdev-y += core/mem.o
tzdev-y += core/notifier.o
tzdev-y += core/platform.o
tzdev-y += core/ree_time.o
tzdev-y += core/smcwatch.o
tzdev-y += core/subsystem.o
tzdev-y += core/sysdep.o
tzdev-y += core/tzdev.o
tzdev-y += core/uiwsock.o
tzdev-y += core/umem.o

# Lib
tzdev-y += lib/circ_buf.o
tzdev-y += lib/circ_buf_packet.o

# Extensions and debug
tzdev-y += extensions/cpufreq_trans.o
tzdev-y += debug/iw_boot_log.o

# TEE client API for kernel clients
tzdev-y += teec/context.o
tzdev-y += teec/misc.o
tzdev-y += teec/session.o
tzdev-y += teec/shared_memory.o
