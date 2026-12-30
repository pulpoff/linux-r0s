/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The link configuration a Galaxy S22 (Exynos 2200) camera sensor driver gives the
 * exynos2200-csis receiver for its current mode: what stock's per-mode sensor DT nodes say
 * (camera/vendor/mcd/rsv/module_*.dtsi of Samsung's s5e9925 kernel, "common" and "vc0".."vc3").
 *
 * The receiver asks with v4l2_subdev_call(sensor, core, command, EXYNOS2200_CSIS_LINK_CFG, cfg)
 * at each stream start, after the sensor's format is set. A sensor driver that does not answer
 * (-ENOIOCTLCMD) gets the receiver node's defaults and no side channels.
 *
 * The image is always the sensor's source pad format on VC0 into ISP channel 0 and WDMA VC0.
 * The side channels are ALL of the mode's stock vc1..vc3 entries, in order, also those whose "in"
 * format is HW_FORMAT_UNKNOWN (dt 0, size 0): stock programs every ISP channel from its entry
 * (is-device-csi_v4.c:2908-2920, csi_hw_s_config), so the VC map of an unused channel is stock's
 * too. ISP channel isp_ch takes CSI-2 virtual channel vc with data type dt. If to_memory is set
 * (stock's "out" VC_TAILPDAF), the WDMA VC of the same number writes it into the receiver's own
 * buffers (stock's csis_s_vc_dma_multibuf: 3 of them at 30 fps or less, else 8,
 * is-device-csi_v4.c:3379-3383); otherwise the channel is only configured (stock's VC_NOTHING;
 * stock's VC_EMBEDDED and VC_FRO outputs are not written by the receiver either).
 */
#ifndef _MEDIA_EXYNOS2200_CSIS_H
#define _MEDIA_EXYNOS2200_CSIS_H

#include <linux/types.h>

#define EXYNOS2200_CSIS_LINK_CFG	0x53323201	/* core.command: struct exynos2200_csis_link_cfg */

/* stock's CSI_MODE_* (include/exynos_is_dt.h:146-149): the link's INTERLEAVE_MODE */
#define EXYNOS2200_CSIS_MODE_CH0_ONLY	0
#define EXYNOS2200_CSIS_MODE_DT_ONLY	1
#define EXYNOS2200_CSIS_MODE_VC_ONLY	2
#define EXYNOS2200_CSIS_MODE_VC_DT	3

#define EXYNOS2200_CSIS_MAX_SIDE	3

struct exynos2200_csis_side_ch {
	u8 isp_ch;		/* 1-3: stock's vcN entry, N = isp_ch */
	u8 vc;			/* 0-3: the CSI-2 virtual channel it takes (stock's "in" VC) */
	u8 dt;			/* the CSI-2 data type (stock's "in" format, POTF bits removed) */
	u8 parallel;		/* the ISP channel's PARALLEL_MODE: 3 for stock's *_POTF formats */
	u16 width, height;	/* stock's "in" size, pixels and lines */
	bool to_memory;		/* stock's "out" VC_TAILPDAF: written into the receiver's buffers */
};

struct exynos2200_csis_link_cfg {
	u32 fps;		/* stock's "common" fps of the mode */
	u32 interleave;		/* EXYNOS2200_CSIS_MODE_*: stock's "common" interleave */
	bool lrte;		/* stock's "common" LRTE_ENABLE */
	u32 n_side;		/* 0..EXYNOS2200_CSIS_MAX_SIDE */
	struct exynos2200_csis_side_ch side[EXYNOS2200_CSIS_MAX_SIDE];
};

#endif
