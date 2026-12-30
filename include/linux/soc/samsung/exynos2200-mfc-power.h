/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Exynos 2200 MFC0 power domain (exynos2200-mfc-power.c), a generic PM
 * domain switched by the codec's runtime PM; for the codec driver: whether
 * the domain is on and its registers may be touched.
 */
#ifndef __LINUX_SOC_SAMSUNG_EXYNOS2200_MFC_POWER_H
#define __LINUX_SOC_SAMSUNG_EXYNOS2200_MFC_POWER_H

int exynos2200_mfc_power_ready(void);

#endif
