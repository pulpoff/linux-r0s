/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __LINUX_SOC_SAMSUNG_EXYNOS2200_G3D_H
#define __LINUX_SOC_SAMSUNG_EXYNOS2200_G3D_H

#include <linux/types.h>

#if IS_ENABLED(CONFIG_EXYNOS2200_G3D_POWER)
void exynos2200_g3d_set_gpu_ops(bool (*busy)(void *data), int (*quiesce)(void *data, bool stop),
				void *data);
#else
static inline void exynos2200_g3d_set_gpu_ops(bool (*busy)(void *data),
					      int (*quiesce)(void *data, bool stop), void *data) { }
#endif

#endif
