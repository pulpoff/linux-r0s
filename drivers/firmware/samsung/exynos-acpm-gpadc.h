/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __EXYNOS_ACPM_GPADC_H__
#define __EXYNOS_ACPM_GPADC_H__

#include <linux/types.h>

struct acpm_handle;

int acpm_gpadc_read(struct acpm_handle *handle, unsigned int acpm_chan_id,
		    u8 pmic, u8 chan, u16 *raw);
#endif /* __EXYNOS_ACPM_GPADC_H__ */
