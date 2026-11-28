/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The few parts of Samsung's struct dp_device (exynos_drm_dp.h) that their
 * DP register CAL (dp_reg.c) uses, for the Exynos 2200 DP test driver.
 */
#ifndef __EXYNOS2200_DP_B0S_H__
#define __EXYNOS2200_DP_B0S_H__

#include <drm/drm_modes.h>
#include <video/videomode.h>
#include "dp_cal.h"
#include "regs-dp.h"
#include "regs-usbdpphy_ctrl.h"
#include "regs-usbdpphy_tca_ctrl.h"

/* from Samsung's exynos_drm_dp.h */
#define phy_table 2
#define LINK_RATE_1_62Gbps 0x06
#define LINK_RATE_2_7Gbps 0x0A
#define LINK_RATE_5_4Gbps 0x14
#define LINK_RATE_8_1Gbps 0x1E
#define EDID_BLOCK_SIZE 128
#define EDID_ADDRESS 0x50
#define AUX_DATA_BUF_COUNT 16
#define AUX_RETRY_COUNT 3
#define AUX_TIMEOUT_1800us 0x03

struct dp_resources {
	void __iomem *link_regs;
	void __iomem *phy_regs;
	void __iomem *phy_tca_regs;
};

struct dp_device {
	struct device *dev;
	struct dp_resources res;
	struct dp_cal_res cal_res;
	struct drm_display_mode cur_mode;
	videoformat cur_video;
	u32 phy_tune_set;
	int pdic_hpd;
};

struct dp_device *get_dp_drvdata(void);

static inline void dp_debug_dump(void) { }
static inline int b0s_usbdrd_inform_dp_use(int use, int lane) { return 0; }
#define exynos_usbdrd_inform_dp_use b0s_usbdrd_inform_dp_use

/* EVT1 silicon (the CMU debug dump in dp_reg.c only) */
static const struct { int main_rev; } exynos_soc_info = { .main_rev = 1 };

#endif
