// SPDX-License-Identifier: GPL-2.0
//
// Exynos 2200 (s5e9925) raw capture for bring-up: one MIPI CSI-2 link of
// the CSIS v8.0 block, its D-PHY or C-PHY port of the shared DCPHY, and one
// CSIS WDMA channel write ONE raw frame into a CMA buffer, which user space
// reads from the "frame" attribute. No V4L2 here: the frame kits drive the
// sensor through r0s-camid's "hold"/"table" attributes and this driver
// through sysfs (arm, capture, disarm). The WDMA module's test pattern
// generator ("tpg") fills the same buffer without a PHY or a sensor. The
// V4L2 / media-controller driver comes after the first frames.
//
// Every register access is stock's, from Samsung's GPL s5e9925 kernel
// (LineageOS android_kernel_samsung_s5e9925), cited at each step:
//   v8c   drivers/media/platform/exynos/camera/csi/is-hw-csi-v8_0.c
//   v8h   .../csi/is-hw-csi-v8_0.h (register map, field positions)
//   csi4  .../is-device-csi_v4.c   (the stream-on/off order)
//   dma   .../is-device-camif-dma.c
//   phy   .../csi/is-hw-phy.c      (the PHY setfile)
//   mphy  .../hardware/phy-exynos-mipi.c (PHY power gating, defaults)
//   chain .../ischain/is-v10_1_0/is-hw-chain.c
//   iclk  .../ischain/is-v10_1_0/setup-is-sensor.c
//   ra    drivers/soc/samsung/cal-if/ra.c
//   sfr   drivers/soc/samsung/cal-if/s5e9925/cmucal/cmucal-sfr.c
//   soc   arch/arm64/boot/dts/exynos/s5e9925.dts
//   r0s   .../camera/vendor/mcd/rsv/s5e9925-r0s_camera.dtsi
// The values the stock DT gives per sensor (lanes, settle, the ISP channel
// layout of a sensor mode) come from this node's properties; the kits copy
// them from module_*.dtsi and the PHY notes, each with its line.
//
// HARD CHECK: no camera block is read or written unless, read right before
// that very access, NOCL1C, CSIS and ALLCSIS read on in their PMU STATUS,
// CMU_TOP's bus gates to them (NOCL1C_NOC, NOCL1C_NOC_SM, CSIS_NOC) are not
// held off, and the block's own clocks in CMU_CSIS / CMU_ALLCSIS are not
// held off: no CLK_CON_GAT with MANUAL 1 and CG_VAL 0, no QCH_CON with
// ENABLE 0 and CLOCK_REQ 0. DCPHY accesses also need the DCPHY isolation
// released (PMU 0x710 bit 0, stock's csis_on) and this port's power gating
// fully off. The power domains themselves belong to exynos2200-cam-power
// (vibeos,cam-power): this driver holds a reference to it while bound, so
// the domains cannot go off under it.
//
// Not stock (each marked where it happens):
//   - the frame is polled, not taken by interrupt: the SPIs are never
//     requested, so a source that does not clear cannot storm. The masks
//     are written as stock writes them.
//   - "tpg" leaves the PHY alone (stock's debug pattern runs the whole
//     stream-on, PHY included, but the pattern is made in the WDMA module).
//   - all 32 WDMA address slots get the one buffer address (stock writes
//     slot 0, the only one FCNTSEQ enables): wherever the frame pointer
//     goes, the WDMA can only write into this buffer.
//   - PG feedback that does not arrive within stock's 10 ms fails the step
//     (stock ignores it), and the arm is undone.
//   - an armed link is disarmed after vibeos,arm-max-ms (default 20 s).
//   - crumbs=1 (frame15v3, after frame15v2 froze the S22 on 12-30 with no
//     line left to say where): a KERN_CRIT "crumb:" line is printed BEFORE each new
//     register access (every write, the first read of each register per
//     step) and the consoles are flushed, pstore's included, so that a stall
//     leaves the access it stalled on as the last line. "phase:" lines mark
//     each step. Writes are still logged after the access, as before.
//   - f15tpg=1: frame15's exact accesses (12-30, no hang): test pattern only,
//     the clocks requested and released as frame15 did, no module reset at
//     the disarm, none of frame15v2's extra capture reads; the sensor arm and
//     the PHY test are refused.
//   - the DCPHY's APB clock path (CMU_CSIS AD_APB_MIPI_PHY PCLKM and its
//     dividers and muxes up to CMU_TOP) is read before every DCPHY access
//     and logged by the survey, which says whether a DCPHY access would pass.
//   - "phytest" (frame15v3's run phy, owner present only): the DCPHY port
//     alone, without the link or a stream: 1 = power-up, one read, power-down;
//     2 = also stock's defaults and the setfile.

#include <linux/bitfield.h>
#include <linux/console.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

/* PMU (samsung,pmu-syscon): flexpmu_cal_local_s5e9925.h:400, 615, 617, 722 */
#define PMU_NOCL1C_STATUS	0x1a84
#define PMU_CSIS_STATUS		0x1f04
#define PMU_ALLCSIS_STATUS	0x2004
#define PMU_DCPHY_CONFIG	0x0710
#define PMU_PD_ON		BIT(0)
/* DCPHY port power gating: "power-gating" of the port nodes (soc:15592-15626,
 * mphy:1047-1056); bits mphy:35-40, 1 = gated/isolated */
#define PMU_PG(port)		(0x0a88 + 4 * (port))
#define PG_SCPRE		BIT(0)
#define PG_SCALL		BIT(1)
#define PG_SCPRE_FB		BIT(2)
#define PG_SCALL_FB		BIT(3)
#define PG_ISO_EN		BIT(4)
#define PG_ALL			GENMASK(4, 0)

/* CLK_CON_GAT: CG_VAL 21, MANUAL 20 (sfr:8303-8304, 6632-6633) */
#define GATE_MANUAL		BIT(20)
#define GATE_CG_VAL		BIT(21)
/* QCH_CON: ENABLE 0, CLOCK_REQ 1 (sfr:13805-13806); ra:542-559 */
#define QCH_ENABLE		BIT(0)
#define QCH_CLOCK_REQ		BIT(1)

/* CSIS link (v8h:242-, fields v8h:505-640) */
#define L_VERSION		0x000
#define L_CMN_CTRL		0x004
#define  CMN_CSI_EN		BIT(0)
#define  CMN_SW_RESET		BIT(1)
#define  CMN_DESCRAMBLE		BIT(3)
#define  CMN_LANE_NUMBER	GENMASK(9, 8)
#define  CMN_INTERLEAVE		GENMASK(11, 10)
#define  CMN_QCHANNEL_EN	BIT(20)
#define  CMN_PHY_SEL		BIT(21)
#define L_UPD_SDW		0x00c
#define L_INT_MSK0		0x010
#define L_INT_SRC0		0x014
#define L_INT_MSK1		0x018
#define L_INT_SRC1		0x01c
#define L_FS_INT_SRC		0x024
#define L_FE_INT_SRC		0x02c
#define L_ISP_CONFIG(x)		(0x040 + 0x10 * (x))
#define L_ISP_RESOL(x)		(0x044 + 0x10 * (x))
#define  ISP_CFG_MASK		(GENMASK(20, 16) | GENMASK(15, 14) | GENMASK(13, 12) | \
				 BIT(9) | BIT(8) | GENMASK(7, 2))
#define L_FRM_CNT_CH0		0x500
#define L_LRTE_CONFIG		0x600
#define  LRTE_EPD_EN		BIT(31)
#define L_ERR_LOST_FS		0x614			/* v8h:338-345 */
#define L_ERR_LOST_FE		0x61c
#define L_ERR_VRESOL		0x624
#define L_ERR_HRESOL		0x62c
#define L_DBG_INTR_MSK		0x664
#define L_DBG_INTR_SRC		0x668
#define L_PHY_STATUS		0x700			/* v8h:358, fields v8h:632-636 */
#define L_DBG_OPTION		0x690
#define  DBG_PIXEL_ALIGN_EN	BIT(23)
#define L_PHY_CMN_CTRL		0x704
#define  PHY_ENABLE_CLK		BIT(0)
#define  PHY_ENABLE_DAT		GENMASK(4, 1)
#define CSIS_IRQ_MASK0		0x01fff1ff	/* v8h:54 */
#define CSIS_IRQ_MASK1		0x0000007f	/* v8h:55 */
#define CSIS_DMA_IRQ_MASK	0x00f0fff0	/* v8h:66-113 */

/* WDMA module, "CSIS_CMN" (v8h:759-872, fields v8h:1026-1175) */
#define M_DMA_CTRL		0x008
#define  M_SW_RESET		BIT(0)
#define  M_IP_PROCESSING	BIT(1)
#define M_TP_ON			0x020
#define  TP_TESTPATTERN		BIT(31)
#define  TP_PPCMODE		BIT(30)
#define  TP_VBLANK		GENMASK(29, 0)
#define M_TP_CTRL		0x024
#define M_TP_SIZE		0x028
#define M_DMA_CFG(n)		(0x02c + 4 * (n))
#define  CFG_BUSINFO		GENMASK(25, 16)
#define  CFG_VOTF_EN_CH0	BIT(12)
#define M_FRO_CSIS_MODE		0x060
#define  FRO_CSIS_SEL		GENMASK(9, 8)
#define  FRO_CSIS_MODE_BIT	BIT(0)
#define M_SECURITY(i)		(0x080 + 4 * (i))
#define M_QURGENT_EN		0x0a0
#define M_OVERFLOW_EN		0x0a8
#define M_OVERFLOW_SRC		0x0ac
#define M_DEBUG_EN		0x100
#define M_VCNT(n, v)		(0x104 + 0x20 * (n) + 4 * (v))
#define M_HDCNT(n, v)		(0x114 + 0x20 * (n) + 4 * (v))

/* WDMA channel n: VC v at +0x100*v (v8h:1232-1283), control at +0x400 (v8h:1453-1500) */
#define V(v)			(0x100 * (v))
#define V_CTRL			0x000
#define  V_DMA_ENABLE		BIT(0)
#define V_FMT			0x004
#define  V_FMT_DIM		BIT(6)
#define  V_FMT_DATAFORMAT	GENMASK(4, 0)
#define V_ADDR(i)		(0x010 + 4 * (i))	/* ADDR1..ADDR32 */
#define V_ACT_CTRL		0x090
#define V_RESOL			0x0a4
#define V_STRIDE		0x0a8
#define V_FCNTSEQ		0x0b0
#define V_FCNTSEQ_STAT		0x0b4
#define V_FRO_FRM		0x0b8
#define C_BASE			0x400
#define C_DATA_CTRL		(C_BASE + 0x000)
#define C_INT_ENABLE		(C_BASE + 0x004)
#define C_INT_SRC		(C_BASE + 0x008)
#define  DMA_FSTART(v)		BIT(4 + (v))
#define  DMA_FEND(v)		BIT(8 + (v))
#define  DMA_ABORT_DONE		BIT(13)
#define  DMA_ERRORS		((u32)(BIT(12) | BIT(14) | BIT(15) | GENMASK(23, 20)))
#define C_CMN_CTRL		(C_BASE + 0x014)
#define  DMA_ABORT_REQ		BIT(0)
#define C_FRO_INT_FRAME_NUM	(C_BASE + 0x020)
#define C_SBWC_CTRL		(C_BASE + 0x040)

/* SYSREG_CSIS (chain:40-110; mphy:180-207; soc:15586-15590, 15787-15830) */
#define S_PHY_CON		0x500	/* MIPI_PHY_CON: bit n = MIPI_RESETN_DCPHY_Sn, 1 = released */
#define S_PDP_MUX(i)		(0x510 + 4 * (i))
#define S_WDMA_MUX(n)		((n) < 4 ? 0x520 + 4 * (n) : 0x490)
#define S_FRAME_ID_EN(ch)	(0x4a0 + 4 * (ch))
#define S_PDP_EN(i)		(0x530 + 4 * (i))
#define MUX_DISCONNECTED	0xffffffff

#define NLINKS			7
#define NSLOTS			32
#define POLL_US			100
#define GUARD_BYTES		SZ_1M
#define FILL			0xa5a5

enum csr_blk {
	B_LINK0, B_LINK6 = B_LINK0 + NLINKS - 1,
	B_DCPHY, B_SYSREG, B_WCMN, B_WDMA, B_FRO, B_CMU_CSIS, B_CMU_ALLCSIS,
	B_SMMU0, B_SMMU1, B_TOP, B_NR
};

enum { IDX_FIX, IDX_STL, IDX_STL_CLK, IDX_SKW_CAL, IDX_SKW_DLY, IDX_BIA, IDX_NR };

/* one stock setfile entry: <addr start width val index max_lane> (is-hw-phy.h:64-71) */
struct csr_sf {
	u16 addr;
	u8 start, width;
	u32 val;
	u8 index, max_lane;
	u16 line;
};

/* soc:15839-15878 dphy-setfile@00 (front, tele; live phandle 0x180) */
static const struct csr_sf dphy_comm[] = {
	{ 0x1000, 0, 32, 0x10, IDX_BIA, 0, 15843 },	/* M_BIAS_CON0 */
	{ 0x1004, 0, 32, 0x110, IDX_BIA, 0, 15844 },	/* M_BIAS_CON1 */
	{ 0x1008, 0, 32, 0x3223, IDX_BIA, 0, 15845 },	/* M_BIAS_CON2 */
	{ 0x1010, 0, 32, 0x200, IDX_BIA, 0, 15846 },	/* M_BIAS_CON4 */
	{ 0x1114, 0, 32, 0x500, IDX_BIA, 0, 15847 },	/* M_PLL_CON5 */
	{ 0x1118, 0, 32, 0x8e, IDX_BIA, 0, 15848 },	/* M_PLL_CON6 */
	{ 0x111c, 0, 32, 0x3d40, IDX_BIA, 0, 15849 },	/* M_PLL_CON7 */
	{ 0x1120, 0, 32, 0x1e00, IDX_BIA, 0, 15850 },	/* M_PLL_CON8 */
	{ 0x1124, 0, 32, 0x1300, IDX_BIA, 0, 15851 },	/* M_PLL_CON9 */
	{ 0x04, 0, 32, 0x3d40, IDX_FIX, 0, 15852 },	/* SC_GNR_CON1 */
	{ 0x08, 0, 32, 0x04, IDX_FIX, 0, 15853 },	/* SC_ANA_CON0 */
	{ 0x0c, 0, 32, 0xa0f0, IDX_FIX, 0, 15854 },	/* SC_ANA_CON1 */
	{ 0x10, 0, 32, 0x02, IDX_FIX, 0, 15855 },	/* SC_ANA_CON2 */
	{ 0x14, 0, 32, 0x8600, IDX_FIX, 0, 15856 },	/* SC_ANA_CON3 */
	{ 0x18, 0, 32, 0x4000, IDX_FIX, 0, 15857 },	/* SC_ANA_CON4 */
	{ 0x30, 0, 32, 0x309, IDX_FIX, 0, 15858 },	/* SC_TIME_CON0 */
	{ 0x40, 0, 32, 0x01, IDX_FIX, 0, 15859 },	/* SC_DATA_CON0 */
	{ 0x00, 0, 32, 0x01, IDX_FIX, 0, 15860 },	/* SC_GNR_CON0: clock lane on, last */
};

static const struct csr_sf dphy_lane[] = {
	{ 0x04, 0, 32, 0x3d40, IDX_FIX, 4, 15864 },	/* SD_GNR_CON1 */
	{ 0x08, 0, 32, 0x04, IDX_FIX, 4, 15865 },	/* SD_ANA_CON0 */
	{ 0x0c, 0, 32, 0xa0f0, IDX_FIX, 4, 15866 },	/* SD_ANA_CON1 */
	{ 0x10, 0, 32, 0x02, IDX_FIX, 4, 15867 },	/* SD_ANA_CON2 */
	{ 0x10, 8, 2, 0x00, IDX_SKW_DLY, 4, 15868 },	/* SD_ANA_CON2 [9:8] skew_delay_sel */
	{ 0x14, 0, 32, 0x8600, IDX_FIX, 4, 15869 },	/* SD_ANA_CON3 */
	{ 0x18, 0, 32, 0x2000, IDX_FIX, 4, 15870 },	/* SD_ANA_CON4, all lanes */
	{ 0x18, 0, 32, 0x4000, IDX_FIX, 3, 15871 },	/* SD_ANA_CON4, lanes 0-2 */
	{ 0x30, 0, 8, 0x00, IDX_STL, 4, 15872 },	/* SD_TIME_CON0 [7:0] settle */
	{ 0x30, 8, 1, 0x00, IDX_STL_CLK, 4, 15873 },	/* SD_TIME_CON0 [8] settle_clk_sel */
	{ 0x34, 0, 32, 0x03, IDX_FIX, 4, 15874 },	/* SD_TIME_CON1 */
	{ 0x40, 0, 1, 0x00, IDX_SKW_CAL, 4, 15875 },	/* SD_DESKEW_CON0 [0] skew_cal_en */
	{ 0x50, 0, 32, 0x81a, IDX_FIX, 4, 15876 },	/* SD_DESKEW_CON4 */
	{ 0x00, 0, 32, 0x01, IDX_FIX, 4, 15877 },	/* SD_GNR_CON0: lane on, last */
};

/* r0s:1565-1600 cphy-gn3-setfile (main) and r0s:1602-1637 cphy-2la-setfile (UW):
 * one bias table (gn3's lines; 2la's equal values are at r0s:1605-1613), the trio
 * tables differ only in ANA_CON0..2 */
static const struct csr_sf cphy_comm[] = {
	{ 0x1000, 0, 32, 0x10, IDX_BIA, 0, 1568 },
	{ 0x1004, 0, 32, 0x110, IDX_BIA, 0, 1569 },
	{ 0x1008, 0, 32, 0x3223, IDX_BIA, 0, 1570 },
	{ 0x1010, 0, 32, 0x240, IDX_BIA, 0, 1571 },
	{ 0x1114, 0, 32, 0x500, IDX_BIA, 0, 1572 },
	{ 0x1118, 0, 32, 0x10, IDX_BIA, 0, 1573 },
	{ 0x111c, 0, 32, 0x3d40, IDX_BIA, 0, 1574 },
	{ 0x1120, 0, 32, 0x1e00, IDX_BIA, 0, 1575 },
	{ 0x1124, 0, 32, 0x1300, IDX_BIA, 0, 1576 },
};

#define CPHY_LANE(a0, a1, a2, l)					\
	{ 0x04, 0, 32, 0x3d40, IDX_FIX, 3, (l) + 0 },			\
	{ 0x08, 0, 32, (a0), IDX_FIX, 3, (l) + 1 },			\
	{ 0x0c, 0, 32, (a1), IDX_FIX, 3, (l) + 2 },			\
	{ 0x10, 0, 32, (a2), IDX_FIX, 3, (l) + 3 },			\
	{ 0x14, 0, 32, 0x8600, IDX_FIX, 3, (l) + 4 },			\
	{ 0x18, 0, 32, 0x4040, IDX_FIX, 3, (l) + 5 },			\
	{ 0x1c, 0, 32, 0x2200, IDX_FIX, 3, (l) + 6 },			\
	{ 0x20, 0, 32, 0x0e08, IDX_FIX, 3, (l) + 7 },			\
	{ 0x24, 0, 32, 0x40, IDX_FIX, 3, (l) + 8 },			\
	{ 0x30, 0, 8, 0x00, IDX_STL, 3, (l) + 9 },			\
	{ 0x30, 8, 1, 0x00, IDX_STL_CLK, 3, (l) + 10 },			\
	{ 0x34, 0, 32, 0x34, IDX_FIX, 3, (l) + 11 },			\
	{ 0x5c, 0, 32, 0x1000, IDX_FIX, 3, (l) + 12 },			\
	{ 0x64, 0, 32, 0x1501, IDX_FIX, 3, (l) + 13 },			\
	{ 0x68, 0, 32, 0x23, IDX_FIX, 3, (l) + 14 },			\
	{ 0x9c, 0, 32, 0x80, IDX_FIX, 3, (l) + 15 },			\
	{ 0x00, 0, 32, 0x01, IDX_FIX, 3, (l) + 18 }

static const struct csr_sf cphy_gn3_lane[] = { CPHY_LANE(0xf3, 0xb749, 0x00, 1580) };
static const struct csr_sf cphy_2la_lane[] = { CPHY_LANE(0x77, 0x9f41, 0x05, 1617) };

static const struct csr_setfile {
	const char *name, *src;
	bool cphy;
	const struct csr_sf *comm, *lane;
	unsigned int ncomm, nlane;
} csr_setfiles[] = {
	{ "dphy", "soc", false, dphy_comm, dphy_lane, ARRAY_SIZE(dphy_comm), ARRAY_SIZE(dphy_lane) },
	{ "cphy-gn3", "r0s", true, cphy_comm, cphy_gn3_lane, ARRAY_SIZE(cphy_comm),
	  ARRAY_SIZE(cphy_gn3_lane) },
	{ "cphy-2la", "r0s", true, cphy_comm, cphy_2la_lane, ARRAY_SIZE(cphy_comm),
	  ARRAY_SIZE(cphy_2la_lane) },
};

/* mphy:387-470 __set_def_cfg_0800_0000_combo: the registers zeroed at power-on */
static const u16 def_sc[] = { 0x000, 0x004, 0x008, 0x00c, 0x010, 0x014, 0x018, 0x01c,
			      0x030, 0x040, 0x070, 0x074 };
static const u16 def_csd[] = { 0x00, 0x04, 0x08, 0x0c, 0x10, 0x14, 0x18, 0x1c, 0x20, 0x24,
			       0x30, 0x34, 0x38, 0x40, 0x44, 0x48, 0x4c, 0x50, 0x5c, 0x60,
			       0x64, 0x68, 0x6c, 0x70, 0x74, 0x78, 0x7c, 0x80, 0x84, 0x88,
			       0x8c, 0x90, 0x94, 0x98, 0x9c, 0xa0 };
static const u16 def_sd[] = { 0x400, 0x404, 0x408, 0x40c, 0x410, 0x414, 0x418, 0x430,
			      0x434, 0x438, 0x440, 0x444, 0x448, 0x44c, 0x450, 0x470,
			      0x474, 0x47c, 0x484, 0x488, 0x490, 0x494, 0x498, 0x4a0 };

struct csr_isp_ch {
	u32 map, dt, w, h, par;
};

enum { ARM_NONE, ARM_TPG, ARM_SENSOR };

struct csr {
	struct device *dev;
	struct regmap *pmu;
	struct device *power;		/* exynos2200-cam-power, referenced while bound */
	struct module *power_owner;
	struct device_link *power_link;
	struct {
		const char *name;
		phys_addr_t base;
		u32 size;
		void __iomem *va;	/* only through csr_rd/csr_wr* */
	} m[B_NR];

	/* from the node */
	u32 link, wdma, port, lanes, width, height, fmt, stride, tpg_fps, arm_max_ms;
	u32 sf_val[IDX_NR];
	u32 interleave;
	bool lrte, descramble;
	const struct csr_setfile *sf;
	struct csr_isp_ch isp[4];

	/* the frame */
	void *buf;
	dma_addr_t dma;
	size_t frame_bytes, buf_bytes;

	/* state */
	struct mutex lock;
	struct delayed_work auto_off;
	int armed;
	bool mod_on, phy_on, req_link_qch, req_dma_qch;
	u32 qch_link_found, qch_dma_found;	/* as found at probe, restored after each stream */
	unsigned int refused, captures;
	char result[1024];

	/* crumbs: registers already announced in this step (reads and clears only) */
	u32 seen[256];
	unsigned int nseen;
};

static const char * const csr_link_names[NLINKS] = {
	"LINK0", "LINK1", "LINK2", "LINK3", "LINK4", "LINK5", "LINK6"
};

/* ------------------------------------------------------------ the hard check */

static u32 csr_pmu_rd(struct csr *c, u32 off)
{
	u32 v = 0;

	if (regmap_read(c->pmu, off, &v))
		return 0;	/* reads as off */
	return v;
}

/* ------------------------------------------------------------ breadcrumbs */

static bool crumbs;
module_param(crumbs, bool, 0644);
MODULE_PARM_DESC(crumbs, "print a line BEFORE each new register access, consoles (pstore) flushed");

static bool f15tpg;
module_param(f15tpg, bool, 0444);
MODULE_PARM_DESC(f15tpg, "frame15's exact accesses: test pattern only, frame15's clock handling");

/*
 * The crumbs are KERN_CRIT: #15b boots "quiet loglevel=3", so only levels 0-2 reach a console,
 * pstore's ramoops console among them (the kits raise the console level for their own runs, so
 * the "W" lines reach it as well). The consoles are legacy consoles on #15 (not RT): the
 * console_unlock() prints every pending record in this context before it returns (if another
 * CPU held the lock, it printed them before letting go). Then a barrier, so the console's
 * write-combined stores into the ramoops zone have completed before the access that may stall.
 */
static void csr_flush(void)
{
	console_lock();
	console_unlock();
	mb();
}

static void csr_seen_reset(struct csr *c)
{
	c->nseen = 0;
}

/* b == B_NR: the PMU (through its regmap) */
static void csr_crumb(struct csr *c, const char *op, int b, u32 off)
{
	u32 key = (u32)b << 24 | (op[0] == 'w' && op[1] == '1') << 20 | off;
	unsigned int i;

	if (!crumbs)
		return;
	if (op[0] != 'w' || op[1] == '1') {	/* reads and clears: once per step */
		for (i = 0; i < c->nseen; i++)
			if (c->seen[i] == key)
				return;
		if (c->nseen < ARRAY_SIZE(c->seen))
			c->seen[c->nseen++] = key;
	}
	dev_crit(c->dev, "crumb: %s %s+%04x\n", op, b == B_NR ? "PMU" : c->m[b].name, off);
	csr_flush();
}

static void csr_phase(struct csr *c, const char *what)
{
	csr_seen_reset(c);
	if (!crumbs)
		return;
	dev_crit(c->dev, "phase: %s\n", what);
	csr_flush();
}

struct csr_clk {
	u8 cmu;
	u16 off;
	bool qch;
	const char *name;
};

/* the block's own clocks, read before every access to it */
static unsigned int csr_clks(struct csr *c, int b, struct csr_clk *o)
{
	unsigned int n = 0, k, w = c->wdma;

	if (b >= B_LINK0 && b <= B_LINK6) {
		k = b - B_LINK0;
		/* sfr:3336-3342 (QCH), the CSIS_LINK ACLK/PCLK gates (sfr, CMU_CSIS 0x201c-0x2050) */
		o[n++] = (struct csr_clk){ B_CMU_CSIS, 0x201c + 4 * k, false, "CSIS_LINK_ACLK" };
		o[n++] = (struct csr_clk){ B_CMU_CSIS, 0x2038 + 4 * k, false, "CSIS_LINK_PCLK" };
		o[n++] = (struct csr_clk){ B_CMU_CSIS, 0x3038 + 4 * k, true, "QCH_MIPI_PHY_LINK_WRAP" };
		return n;
	}
	switch (b) {
	case B_DCPHY:
		o[n++] = (struct csr_clk){ B_CMU_CSIS, 0x2058, false, "RSTNSYNC_CLK_CSIS_DCPHY" };
		break;
	case B_SYSREG:
		o[n++] = (struct csr_clk){ B_CMU_CSIS, 0x2074, false, "SYSREG_CSIS_PCLK" };
		o[n++] = (struct csr_clk){ B_CMU_CSIS, 0x3060, true, "QCH_SYSREG_CSIS" };	/* sfr:3346 */
		break;
	case B_WDMA:
		o[n++] = (struct csr_clk){ B_CMU_ALLCSIS, 0x2080 + 8 * w, false, "QE_CSIS_WDMA_ACLK" };
		o[n++] = (struct csr_clk){ B_CMU_ALLCSIS, 0x2084 + 8 * w, false, "QE_CSIS_WDMA_PCLK" };
		o[n++] = (struct csr_clk){ B_CMU_ALLCSIS, 0x30a0 + 4 * w, true, "QCH_QE_CSIS_WDMA" };
		fallthrough;
	case B_WCMN:
	case B_FRO:
		o[n++] = (struct csr_clk){ B_CMU_ALLCSIS, 0x2018, false, "CSIS_PDP_ACLK_DMA" };
		o[n++] = (struct csr_clk){ B_CMU_ALLCSIS, 0x3044, true, "QCH_CSIS_PDP_DMA" };	/* sfr:3009 */
		break;
	case B_SMMU0:
		o[n++] = (struct csr_clk){ B_CMU_ALLCSIS, 0x20dc, false, "SYSMMU_D0_CSIS_CLK_S1" };
		o[n++] = (struct csr_clk){ B_CMU_ALLCSIS, 0x30e8, true, "QCH_SYSMMU_D0_CSIS_S1" };
		break;
	case B_SMMU1:
		o[n++] = (struct csr_clk){ B_CMU_ALLCSIS, 0x20e4, false, "SYSMMU_D1_CSIS_CLK_S1" };
		o[n++] = (struct csr_clk){ B_CMU_ALLCSIS, 0x30f0, true, "QCH_SYSMMU_D1_CSIS_S1" };
		break;
	}
	return n;
}

static const struct { u16 off; const char *name; } csr_top_bus[] = {
	/* CMU_TOP, read only (as exynos2200-cam-power's gates_nocl1c/gates_csis_bus) */
	{ 0x2158, "GATE_CLKCMU_NOCL1C_NOC" },
	{ 0x215c, "GATE_CLKCMU_NOCL1C_NOC_SM" },
	{ 0x2088, "GATE_CLKCMU_CSIS_NOC" },
};

/*
 * The DCPHY's APB clock path (frame15v3). frame15v2 froze the S22 (12-30) and its first DCPHY
 * access is a prime candidate: the hard check had only looked at RSTNSYNC_CLK_CSIS_DCPHY.
 * AD_APB_MIPI_PHY PCLKM (CMU_CSIS 0x200c, sfr:1508) is fed by DIV_CLK_CSIS_DCPHY (0x1800,
 * sfr:742), MUX_CLK_CSIS_DCPHY (0x1000, sfr:304) and MUX_CLKCMU_CSIS_DCPHY_USER (0x620,
 * sfr:409) from CMU_TOP's CLKCMU_CSIS_DCPHY (MUX 0x10c4, DIV 0x1820, GATE 0x2084)
 * (cmucal-node.c:3391, 2621, 2229, 2356, 2547, 3195). A gate must read CG_VAL 1, as every
 * CMU_CSIS gate known to work does (00200000 in frame15's survey); a mux or a divider must not
 * read BUSY (bit 16, sfr:5060, 5297, 6068).
 */
enum { CK_GATE, CK_BUSY };
static const struct { u8 b; u8 kind; u16 off; const char *name; } csr_dcphy_path[] = {
	{ B_CMU_CSIS, CK_GATE, 0x200c, "GATE AD_APB_MIPI_PHY_PCLKM" },
	{ B_CMU_CSIS, CK_GATE, 0x2058, "GATE RSTNSYNC_CLK_CSIS_DCPHY" },
	{ B_CMU_CSIS, CK_BUSY, 0x1800, "DIV_CLK_CSIS_DCPHY" },
	{ B_CMU_CSIS, CK_BUSY, 0x1000, "MUX_CLK_CSIS_DCPHY" },
	{ B_CMU_CSIS, CK_BUSY, 0x0620, "MUX_CLKCMU_CSIS_DCPHY_USER" },
	{ B_TOP, CK_BUSY, 0x10c4, "TOP MUX_CLKCMU_CSIS_DCPHY" },
	{ B_TOP, CK_BUSY, 0x1820, "TOP DIV_CLKCMU_CSIS_DCPHY" },
	{ B_TOP, CK_GATE, 0x2084, "TOP GATE_CLKCMU_CSIS_DCPHY" },
};
#define CK_BUSY_BIT	BIT(16)

/* index of the first item of the path that is not as wanted, or -1; its value in *v */
static int csr_dcphy_path_bad(struct csr *c, u32 *v)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(csr_dcphy_path); i++) {
		*v = readl(c->m[csr_dcphy_path[i].b].va + csr_dcphy_path[i].off);
		if (csr_dcphy_path[i].kind == CK_GATE ? !(*v & GATE_CG_VAL) : !!(*v & CK_BUSY_BIT))
			return i;
	}
	return -1;
}

static int csr_refuse(struct csr *c, const char *why, const char *what, u32 v)
{
	c->refused++;
	dev_err(c->dev, "HARD CHECK: %s refused: %s (%08x)\n", why, what, v);
	return -EIO;
}

static int csr_may(struct csr *c, int b, u32 off, const char *what)
{
	static const struct { u32 off; const char *name; } pds[] = {
		{ PMU_NOCL1C_STATUS, "NOCL1C_STATUS" }, { PMU_CSIS_STATUS, "CSIS_STATUS" },
		{ PMU_ALLCSIS_STATUS, "ALLCSIS_STATUS" },
	};
	struct csr_clk clk[6];
	char why[48];
	unsigned int i, n;
	int bad;
	u32 v;

	if (WARN_ON(off + 4 > c->m[b].size))
		return -EINVAL;
	if (b == B_TOP)
		return 0;	/* always on, read only */
	snprintf(why, sizeof(why), "%s %s+%04x", what, c->m[b].name, off);
	for (i = 0; i < ARRAY_SIZE(pds); i++) {
		v = csr_pmu_rd(c, pds[i].off);
		if (!(v & PMU_PD_ON))
			return csr_refuse(c, why, pds[i].name, v);
	}
	for (i = 0; i < ARRAY_SIZE(csr_top_bus); i++) {
		v = readl(c->m[B_TOP].va + csr_top_bus[i].off);
		if ((v & GATE_MANUAL) && !(v & GATE_CG_VAL))
			return csr_refuse(c, why, csr_top_bus[i].name, v);
	}
	if (b == B_CMU_CSIS || b == B_CMU_ALLCSIS)
		return 0;
	n = csr_clks(c, b, clk);
	for (i = 0; i < n; i++) {
		v = readl(c->m[clk[i].cmu].va + clk[i].off);
		if (clk[i].qch ? !(v & (QCH_ENABLE | QCH_CLOCK_REQ)) :
				 (v & GATE_MANUAL) && !(v & GATE_CG_VAL))
			return csr_refuse(c, why, clk[i].name, v);
	}
	if (b == B_DCPHY) {
		v = csr_pmu_rd(c, PMU_DCPHY_CONFIG);
		if (!(v & BIT(0)))
			return csr_refuse(c, why, "MIPI_DCPHY_CONFIGURATION (isolation)", v);
		v = csr_pmu_rd(c, PMU_PG(c->port));
		if (v & PG_ALL)
			return csr_refuse(c, why, "this port's PHY power gating", v);
		bad = csr_dcphy_path_bad(c, &v);
		if (bad >= 0)
			return csr_refuse(c, why, csr_dcphy_path[bad].name, v);
	}
	return 0;
}

static int csr_rd(struct csr *c, int b, u32 off, u32 *v)
{
	int ret;

	csr_crumb(c, "rd", b, off);
	ret = csr_may(c, b, off, "read");

	if (!ret)
		*v = readl(c->m[b].va + off);
	return ret;
}

/* read-modify-write under mask (stock's is_hw_set_field / update_bits / the
 * readl, change, writel of csi_hw_*); mask ~0 with plain: stock's writel
 * of the whole register (is_hw_set_reg), read before only for the log */
static int __csr_wr(struct csr *c, int b, u32 off, u32 mask, u32 val, bool quiet,
		    const char *name, const char *src)
{
	void __iomem *r = c->m[b].va + off;
	u32 old, new;
	int ret;

	csr_crumb(c, "wr", b, off);
	ret = csr_may(c, b, off, "write");
	if (ret)
		return ret;
	old = readl(r);
	new = (old & ~mask) | (val & mask);
	writel(new, r);
	if (quiet)
		return 0;
	ret = csr_may(c, b, off, "read back");
	if (ret) {
		dev_err(c->dev, "W %s+%04x %s: %08x -> %08x, not read back (%s)\n",
			c->m[b].name, off, name, old, new, src);
		return ret;
	}
	dev_info(c->dev, "W %s+%04x %s: %08x -> %08x, read back %08x (%s)\n",
		 c->m[b].name, off, name, old, new, readl(r), src);
	return 0;
}

#define csr_rmw(c, b, o, m, v, n, s)	__csr_wr(c, b, o, m, v, false, n, s)
#define csr_wr(c, b, o, v, n, s)	__csr_wr(c, b, o, ~0u, v, false, n, s)

/* write-1-to-clear of a status register, in the poll loop: not logged */
static int csr_w1c(struct csr *c, int b, u32 off, u32 *v)
{
	int ret = csr_rd(c, b, off, v);

	if (ret || !*v)
		return ret;
	csr_crumb(c, "w1c", b, off);
	ret = csr_may(c, b, off, "clear");
	if (!ret)
		writel(*v, c->m[b].va + off);
	return ret;
}

/* PMU writes: regmap_update_bits as stock's PHY driver (mphy:116-137) */
static int csr_pmu_upd(struct csr *c, u32 off, u32 mask, u32 val, const char *name,
		       const char *src)
{
	u32 old;
	int ret;

	csr_crumb(c, "wr", B_NR, off);
	old = csr_pmu_rd(c, off);
	ret = regmap_update_bits(c->pmu, off, mask, val);

	dev_info(c->dev, "W PMU+%04x %s: %08x -> [%08x] %08x, read back %08x (%s)%s\n", off, name,
		 old, mask, val, csr_pmu_rd(c, off), src, ret ? " FAILED" : "");
	return ret;
}

/* mphy:98-111 wait_feedback_bit: 1000 x udelay(10) */
static int csr_pg_wait(struct csr *c, u32 off, u32 bit, bool exp, const char *src)
{
	unsigned int i;
	u32 v = 0;

	csr_crumb(c, "rd", B_NR, off);
	for (i = 0; i < 1000; i++) {
		udelay(10);
		v = csr_pmu_rd(c, off);
		if (!!(v & bit) == exp) {
			dev_info(c->dev, "P PMU+%04x bit %d == %d after %u x 10 us (%s)\n", off,
				 __ffs(bit), exp, i + 1, src);
			return 0;
		}
	}
	/* not stock: stock goes on regardless */
	dev_err(c->dev, "P PMU+%04x bit %d never read %d in 10 ms (%08x) (%s)\n", off,
		__ffs(bit), exp, v, src);
	return -ETIMEDOUT;
}

/* ------------------------------------------------------------ DCPHY */

/* phy_power_on: mphy:252-261 (no LDOs on these nodes), mphy:121-137, 363-470 */
static int csr_phy_pg_on(struct csr *c)
{
	u32 pg = PMU_PG(c->port), v;
	unsigned int p;
	int ret;

	/* bias/PLL is shared by the ports: stock zeroes it only for the first one powered
	 * (mphy:531-536). Nothing else drives a CSIS port on this kernel: the others are
	 * only logged. */
	for (p = 0; p < 4; p++)
		dev_info(c->dev, "R PMU+%04x port csi%u power gating %08x\n", PMU_PG(p), p,
			 csr_pmu_rd(c, PMU_PG(p)));
	c->phy_on = true;		/* from here on, csr_phy_off() undoes it */
	/* stock's probe gates every port at boot (mphy:1088-1089 -> mphy:116-133), which
	 * this kernel never did: if this port is not found gated, gate it as stock first */
	v = csr_pmu_rd(c, pg);
	if ((v & PG_ALL) != PG_ALL) {
		dev_info(c->dev, "port csi%u not gated as stock's probe leaves it (%08x): gating first\n",
			 c->port, v);
		ret = csr_pmu_upd(c, pg, PG_ISO_EN, PG_ISO_EN, "PG ISO_EN", "mphy:116-119") ?:
		      csr_pmu_upd(c, pg, PG_SCALL, PG_SCALL, "PG SCALL", "mphy:121-123") ?:
		      csr_pg_wait(c, pg, PG_SCALL_FB, true, "mphy:124-126") ?:
		      csr_pmu_upd(c, pg, PG_SCPRE, PG_SCPRE, "PG SCPRE", "mphy:128-130") ?:
		      csr_pg_wait(c, pg, PG_SCPRE_FB, true, "mphy:131-133");
		if (ret)
			return ret;
	}
	usleep_range(100, 101);		/* mphy:252 */
	usleep_range(100, 101);		/* mphy:261 */
	ret = csr_pmu_upd(c, pg, PG_SCALL, 0, "PG SCALL", "mphy:121-123") ?:
	      csr_pg_wait(c, pg, PG_SCALL_FB, false, "mphy:124-126") ?:
	      csr_pmu_upd(c, pg, PG_SCPRE, 0, "PG SCPRE", "mphy:128-130") ?:
	      csr_pg_wait(c, pg, PG_SCPRE_FB, false, "mphy:131-133") ?:
	      csr_pmu_upd(c, pg, PG_ISO_EN, 0, "PG ISO_EN", "mphy:135-137");
	return ret;
}

static int csr_phy_defaults(struct csr *c)
{
	u32 base = 0x1300 + 0x800 * c->port;
	unsigned int i, l;
	int ret = 0;

	/* __set_def_cfg_0800_0000_bias_pll, mphy:363-385 */
	for (i = 0; i < 6 && !ret; i++)
		ret = csr_wr(c, B_DCPHY, 0x1000 + 4 * i, 0, "M_BIAS_CON", "mphy:369-374");
	for (i = 0; i < 10 && !ret; i++)
		ret = csr_wr(c, B_DCPHY, 0x1100 + 4 * i, 0, "M_PLL_CON", "mphy:375-384");
	/* __set_def_cfg_0800_0000_combo, mphy:387-470 */
	for (i = 0; i < ARRAY_SIZE(def_sc) && !ret; i++)
		ret = csr_wr(c, B_DCPHY, base + def_sc[i], 0, "SC default", "mphy:393-404");
	for (l = 0; l < 3; l++)
		for (i = 0; i < ARRAY_SIZE(def_csd) && !ret; i++)
			ret = csr_wr(c, B_DCPHY, base + 0x100 * (l + 1) + def_csd[i], 0,
				     "CSD default", "mphy:406-444");
	for (i = 0; i < ARRAY_SIZE(def_sd) && !ret; i++)
		ret = csr_wr(c, B_DCPHY, base + def_sd[i], 0, "SD default", "mphy:447-470");
	return ret;
}

static int csr_phy_on(struct csr *c)
{
	int ret;

	csr_phase(c, "phy_on: the port's power gating released (mphy:116-137)");
	ret = csr_phy_pg_on(c);
	if (ret)
		return ret;
	csr_phase(c, "phy_on: the first DCPHY access, stock's defaults (mphy:363-470)");
	return csr_phy_defaults(c);
}

/* phy_power_off: mphy:938-948, 116-133, 273 */
static int csr_phy_off(struct csr *c)
{
	u32 pg = PMU_PG(c->port);
	int ret;

	if (!c->phy_on)
		return 0;
	ret = csr_pmu_upd(c, pg, PG_ISO_EN, PG_ISO_EN, "PG ISO_EN", "mphy:116-119") ?:
	      csr_pmu_upd(c, pg, PG_SCALL, PG_SCALL, "PG SCALL", "mphy:121-123") ?:
	      csr_pg_wait(c, pg, PG_SCALL_FB, true, "mphy:124-126") ?:
	      csr_pmu_upd(c, pg, PG_SCPRE, PG_SCPRE, "PG SCPRE", "mphy:128-130") ?:
	      csr_pg_wait(c, pg, PG_SCPRE_FB, true, "mphy:131-133");
	usleep_range(1000, 1001);	/* mphy:273 */
	if (!ret)
		c->phy_on = false;
	return ret;
}

/* csi_hw_s_phy_set, phy:156-200 -> set_phy_cfg_dcphy phy:130-155 */
static int csr_phy_set(struct csr *c)
{
	const struct csr_setfile *sf = c->sf;
	u32 base = 0x1300 + 0x800 * c->port, lanes = c->lanes, v, val;
	unsigned int i, l;
	char src[24];
	int ret;

	csr_phase(c, "phy_set: version, the reset asserted (mphy:196-201)");
	ret = csr_rd(c, B_LINK0 + c->link, L_VERSION, &v);	/* phy:166, v8c:33-36 */
	if (ret)
		return ret;
	dev_info(c->dev, "R %s+0000 CSIS_VERSION %08x (phy:166)\n", c->m[B_LINK0 + c->link].name, v);
	/* reset assert, phy:182 -> mphy:951-957, 196-201 */
	ret = csr_rmw(c, B_SYSREG, S_PHY_CON, BIT(c->port), 0, "MIPI_RESETN_DCPHY (assert)",
		      "mphy:196-201") ?:
	      csr_rd(c, B_SYSREG, S_PHY_CON, &v);		/* mphy:203 */
	if (ret)
		return ret;
	/* reset_analog_logic, phy:74-90 */
	if (!sf->cphy)
		ret = csr_wr(c, B_DCPHY, base, 0, "SC_GNR_CON0", "phy:80");
	for (l = 0; l < lanes && !ret; l++)
		ret = csr_wr(c, B_DCPHY, base + 0x100 * (l + 1), 0, "SD_GNR_CON0", "phy:82-86");
	if (ret)
		return ret;
	usleep_range(200, 201);		/* phy:89 */
	csr_phase(c, "phy_set: the setfile (phy:92-128)");
	/* set_common_setfile, phy:92-107: index 5 entries on the bias block */
	for (i = 0; i < sf->ncomm && !ret; i++) {
		const struct csr_sf *e = &sf->comm[i];

		snprintf(src, sizeof(src), "phy:101 %s:%u", sf->src, e->line);
		ret = csr_rmw(c, B_DCPHY, (e->index == IDX_BIA ? 0 : base) + e->addr,
			      GENMASK(e->start + e->width - 1, e->start), e->val << e->start,
			      "comm", src);
	}
	/* set_lane_setfile, phy:109-128, per lane phy:150-152 */
	for (l = 0; l < lanes && !ret; l++) {
		for (i = 0; i < sf->nlane && !ret; i++) {
			const struct csr_sf *e = &sf->lane[i];

			if (l + 1 > e->max_lane)
				continue;
			val = e->index == IDX_FIX ? e->val : c->sf_val[e->index];
			snprintf(src, sizeof(src), "phy:122 %s:%u", sf->src, e->line);
			ret = csr_rmw(c, B_DCPHY, base + 0x100 * (l + 1) + e->addr,
				      GENMASK(e->start + e->width - 1, e->start), val << e->start,
				      "lane", src);
		}
	}
	if (ret)
		return ret;
	usleep_range(200, 201);		/* phy:154 */
	csr_phase(c, "phy_set: the reset released (mphy:190-195)");
	/* reset release, phy:192 -> mphy:959-976, 190-195; no lock poll in stock */
	return csr_rmw(c, B_SYSREG, S_PHY_CON, BIT(c->port), BIT(c->port),
		       "MIPI_RESETN_DCPHY (release)", "mphy:190-195") ?:
	       csr_rd(c, B_SYSREG, S_PHY_CON, &v);
}

/* ------------------------------------------------------------ link and WDMA */

/* csi_hw_reset, v8c:50-79 */
static int csr_link_reset(struct csr *c)
{
	int b = B_LINK0 + c->link, i, ret;
	u32 v = 0;

	ret = csr_rmw(c, b, L_CMN_CTRL, CMN_SW_RESET, CMN_SW_RESET, "SW_RESET", "v8c:55-56");
	if (ret)
		return ret;
	for (i = 0; i < 9; i++) {
		udelay(10);
		ret = csr_rd(c, b, L_CMN_CTRL, &v);
		if (ret)
			return ret;
		if (!(v & CMN_SW_RESET))
			break;
	}
	dev_info(c->dev, "P %s+0004 SW_RESET %s after %d x 10 us (%08x) (v8c:58-63)\n",
		 c->m[b].name, v & CMN_SW_RESET ? "STILL SET" : "clear", i + 1, v);
	ret = csr_rmw(c, b, L_CMN_CTRL, CMN_QCHANNEL_EN, CMN_QCHANNEL_EN, "QCHANNEL_EN",
		      "v8c:66-69");
	return ret ?: (v & CMN_SW_RESET ? -ETIMEDOUT : 0);
}

/* stock's iclk_on / iclk_off for our channel: iclk:96-145 -> ra:542-559
 * (CLOCK_REQ is only written when the Q-channel ENABLE reads 0).
 * Not stock: a CLOCK_REQ already 1 is left alone, so the release gives back the value found at
 * probe. On #15 the CMU comes up with ENABLE 0, CLOCK_REQ 1 (frame15's survey, 12-30), the
 * state in which K1 powered ALLCSIS off cleanly; stock's own CMU set-up, which would make
 * stock's iclk_off right, is not on this kernel. frame15 (12-30) cleared it and lost the clock
 * of every later access, IP_PROCESSING = 0 included, and then ALLCSIS would not power off.
 */
static int csr_qch_req(struct csr *c, int cmu, u32 off, bool *done, bool on, const char *name)
{
	u32 v;
	int ret = csr_rd(c, cmu, off, &v);

	if (ret)
		return ret;
	if (on) {
		*done = false;
		if (v & QCH_ENABLE) {
			dev_info(c->dev, "R %s+%04x %s %08x: ENABLE 1, no request (ra:548)\n",
				 c->m[cmu].name, off, name, v);
			return 0;
		}
		if ((v & QCH_CLOCK_REQ) && !f15tpg) {
			dev_info(c->dev, "R %s+%04x %s %08x: CLOCK_REQ already 1 (as found): kept, not released\n",
				 c->m[cmu].name, off, name, v);
			return 0;
		}
		*done = true;
	} else if (!*done) {
		return 0;
	}
	ret = csr_rmw(c, cmu, off, QCH_CLOCK_REQ, on ? QCH_CLOCK_REQ : 0, name, "ra:549-556");
	if (!on && !ret)
		*done = false;
	return ret;
}

static int csr_mod_on(struct csr *c)
{
	if (c->mod_on)
		return 0;
	/* csi_hw_dma_common_reset(on=1), v8c:752-803 (csi4:2240-2244): no module reset */
	if (csr_rmw(c, B_WCMN, M_DMA_CTRL, M_IP_PROCESSING, M_IP_PROCESSING, "IP_PROCESSING",
		    "v8c:783-785") ||
	    csr_rmw(c, B_WCMN, M_DEBUG_EN, 0x3, 0x3, "DMA_CAPTURE_ONCE|DMA_DEBUG_ENABLE",
		    "v8c:788-791") ||
	    csr_wr(c, B_WCMN, M_OVERFLOW_EN, 0xfff, "OVERFLOW_INT_ENABLE", "v8c:794-795") ||
	    csr_rmw(c, B_WCMN, M_QURGENT_EN, BIT(0), BIT(0), "DMA_QURGENT_EN", "v8c:798-800"))
		return -EIO;
	c->mod_on = true;
	return 0;
}

static int csr_mod_off(struct csr *c)
{
	int i, ret;
	u32 v = 0;

	if (!c->mod_on)
		return 0;
	/* csi_hw_dma_common_reset(on=0), v8c:752-803 (csi4:2245-2249) */
	ret = csr_rmw(c, B_WCMN, M_DMA_CTRL, M_SW_RESET, M_SW_RESET, "SW_RESET", "v8c:760-762");
	for (i = 0; !ret && i < 9; i++) {
		ret = csr_rd(c, B_WCMN, M_DMA_CTRL, &v);
		if (ret || !(v & M_SW_RESET))
			break;
		udelay(10);
	}
	dev_info(c->dev, "P WCMN+0008 SW_RESET %s (%08x) (v8c:764-771)\n",
		 v & M_SW_RESET ? "STILL SET (stock only logs)" : "clear", v);
	ret = ret ?:
	      csr_rmw(c, B_WCMN, M_DMA_CTRL, M_IP_PROCESSING, 0, "IP_PROCESSING", "v8c:783-785") ?:
	      csr_rmw(c, B_WCMN, M_DEBUG_EN, 0x3, 0, "DMA_CAPTURE_ONCE|DMA_DEBUG_ENABLE",
		      "v8c:788-791") ?:
	      csr_wr(c, B_WCMN, M_OVERFLOW_EN, 0xfff, "OVERFLOW_INT_ENABLE", "v8c:794-795") ?:
	      csr_rmw(c, B_WCMN, M_QURGENT_EN, BIT(0), 0, "DMA_QURGENT_EN", "v8c:798-800");
	if (!ret)
		c->mod_on = false;
	return ret;
}

static int csr_disarm(struct csr *c, const char *why);
static unsigned int csr_preoff(struct csr *c, const char *when);

/* csi_stream_on, csi4:2756-3056, with phy_power_on before it (csi4:3237) */
static int csr_arm(struct csr *c, int mode)
{
	int lk = B_LINK0 + c->link, v, i, ret = 0;
	u32 r, dat;

	if (c->armed)
		return -EBUSY;
	if (f15tpg && mode != ARM_TPG) {
		dev_err(c->dev, "f15tpg: only the test pattern may be armed\n");
		return -EPERM;
	}
	c->armed = mode;	/* from here on, csr_disarm() undoes what was done */
	c->result[0] = 0;
	csr_phase(c, mode == ARM_SENSOR ? "arm (sensor): clocks" : "arm (tpg): clocks");
	/*
	 * The sensor's internal clocks first, iclk:96-123 (is-device-sensor_v2.c:443-490): stock
	 * turns them on at the sensor's runtime resume (is-device-sensor_v2.c:4033), before any
	 * CSIS or WDMA access of the open and the stream. frame15 (12-30) read the WDMA before
	 * them and was refused once a stream before had released them.
	 */
	if (!f15tpg)	/* f15tpg: frame15 requested them after the WDMA read below */
		ret = csr_qch_req(c, B_CMU_CSIS, 0x3038 + 4 * c->link, &c->req_link_qch, true,
				  "QCH_MIPI_PHY_LINK_WRAP") ?:
		      csr_qch_req(c, B_CMU_ALLCSIS, 0x3044, &c->req_dma_qch, true,
				  "QCH_CSIS_PDP_DMA");
	if (ret)
		goto undo;
	csr_phase(c, "arm: PDP and WDMA checks");
	/* open question 9 of the notes: a PDP fed from our link could back-pressure it */
	for (i = 0; i < 4; i++) {
		ret = csr_rd(c, B_SYSREG, S_PDP_EN(i), &r);
		if (ret)
			goto undo;
		if (r & BIT(c->link)) {
			ret = csr_refuse(c, "arm", "a PDP OTF output enable has our link's bit", r);
			goto undo;
		}
	}
	ret = csr_rd(c, B_WDMA, V(0) + V_CTRL, &r);		/* csi4:3480-3485 */
	if (ret)
		goto undo;
	if (r & V_DMA_ENABLE) {
		ret = csr_refuse(c, "arm", "WDMA VC0 DMA_ENABLE already set", r);
		goto undo;
	}
	memset(c->buf, 0xa5, c->buf_bytes);
	if (f15tpg) {	/* frame15's order (538238bee) */
		csr_phase(c, "arm: clocks (frame15's order)");
		ret = csr_qch_req(c, B_CMU_CSIS, 0x3038 + 4 * c->link, &c->req_link_qch, true,
				  "QCH_MIPI_PHY_LINK_WRAP") ?:
		      csr_qch_req(c, B_CMU_ALLCSIS, 0x3044, &c->req_dma_qch, true,
				  "QCH_CSIS_PDP_DMA");
		if (ret)
			goto undo;
	}

	csr_phase(c, "arm: IP processing, link reset");
	/* csi_s_power(1)'s IP processing = 1 (csi4:2240-2244), then the link reset */
	ret = csr_mod_on(c) ?:
	      csr_link_reset(c);				/* csi4:2192-2217 */
	if (ret)
		goto undo;
	if (mode == ARM_SENSOR) {
		ret = csr_phy_on(c);
		if (ret)
			goto undo;
	}
	csr_phase(c, "arm: DMA attach, FRO, masks");
	/* csi_dma_attach, csi4:80-140 -> v8c:564-577, 1036-1067 */
	for (v = 0; v < 4 && !ret; v++)
		ret = csr_wr(c, B_WDMA, V(v) + V_CTRL, 0, "CTRL", "v8c:570") ?:
		      csr_wr(c, B_WDMA, V(v) + V_FCNTSEQ, 0, "FCNTSEQ", "v8c:571") ?:
		      csr_wr(c, B_WDMA, V(v) + V_FRO_FRM, 0, "FRO_FRM", "v8c:572") ?:
		      csr_rmw(c, B_WDMA, C_FRO_INT_FRAME_NUM, GENMASK(4 * v + 3, 4 * v), 0,
			      "FRO_FRAME_NUM_CHv", "v8c:1036-1067");
	ret = ret ?:
	      csr_wr(c, lk, L_FRM_CNT_CH0, 0, "FRM_CNT_CH0", "csi4:2800, v8c:38-43") ?:
	      csr_rd(c, lk, L_FRM_CNT_CH0, &r) ?:
	      /* csi_s_fro, csi4:43-78 -> v8c:911-926 */
	      csr_rmw(c, B_WCMN, M_FRO_CSIS_MODE, FRO_CSIS_SEL | FRO_CSIS_MODE_BIT,
		      FIELD_PREP(FRO_CSIS_SEL, c->wdma), "FRO_CSIS_SEL|FRO_CSIS_MODE",
		      "v8c:911-926");
	if (ret)
		goto undo;
	/* the FRO flag enables, v8c:1669-1676: stock writes 0 into fields that reset to 0 */
	ret = csr_rd(c, B_FRO, 0x004, &r);
	if (!ret && (r & (GENMASK(3, 0) | GENMASK(11, 8))))
		ret = csr_rmw(c, B_FRO, 0x004, GENMASK(3, 0) | GENMASK(11, 8), 0,
			      "pdp/cstat_path_normal_flag_en", "v8c:1669-1676");
	ret = ret ?:
	      csr_wr(c, B_SYSREG, S_FRAME_ID_EN(c->link), 0, "CSISn_FRAME_ID_EN",
		     "chain:1314-1320") ?:
	      /* csi_request_irq's masks, csi4:2572-2631 -> v8c:412-442, 1266-1281 */
	      csr_wr(c, lk, L_INT_MSK0, CSIS_IRQ_MASK0, "INT_MSK0", "v8c:412-442") ?:
	      csr_wr(c, lk, L_INT_MSK1, CSIS_IRQ_MASK1, "INT_MSK1", "v8h:55") ?:
	      csr_wr(c, lk, L_DBG_INTR_MSK, 0xff00, "DBG_INTR_MSK", "v8c:437") ?:
	      csr_wr(c, B_WDMA, C_INT_ENABLE, CSIS_DMA_IRQ_MASK, "INT_ENABLE", "v8c:1266-1281");
	if (ret)
		goto undo;
	if (mode == ARM_SENSOR) {
		ret = csr_phy_set(c);				/* csi4:2881 */
		if (ret)
			goto undo;
	}
	csr_phase(c, "arm: lanes, controls, ISP channels");
	/* lanes and controls, csi4:2894-2898 -> v8c:84-181 */
	if (c->sf->cphy)	/* v8c:90-108, stock's "TO DO" C-PHY table */
		dat = c->lanes == 3 ? 0xf : 0x3;
	else			/* v8c:110-131 */
		dat = GENMASK(c->lanes - 1, 0);
	ret = csr_rmw(c, lk, L_CMN_CTRL, CMN_LANE_NUMBER, FIELD_PREP(CMN_LANE_NUMBER, c->lanes - 1),
		      "LANE_NUMBER", "v8c:84-88") ?:
	      csr_rmw(c, lk, L_PHY_CMN_CTRL, PHY_ENABLE_DAT, FIELD_PREP(PHY_ENABLE_DAT, dat),
		      "ENABLE_DAT", "v8c:90-136") ?:
	      csr_rmw(c, lk, L_CMN_CTRL, CMN_INTERLEAVE, FIELD_PREP(CMN_INTERLEAVE, c->interleave),
		      "INTERLEAVE_MODE", "v8c:144-148") ?:
	      csr_rmw(c, lk, L_DBG_OPTION, DBG_PIXEL_ALIGN_EN, DBG_PIXEL_ALIGN_EN, "PIXEL_ALIGN_EN",
		      "v8c:170-173") ?:
	      csr_rmw(c, lk, L_LRTE_CONFIG, LRTE_EPD_EN, c->lrte ? LRTE_EPD_EN : 0, "EPD_EN",
		      "v8c:174-177") ?:
	      csr_rmw(c, lk, L_CMN_CTRL, CMN_DESCRAMBLE, c->descramble ? CMN_DESCRAMBLE : 0,
		      "DESCRAMBLE_EN", "v8c:178-181");
	/* the four ISP channels, csi4:2899-2921 -> csi_hw_s_config v8c:190-228 */
	for (i = 0; i < 4 && !ret; i++) {
		const struct csr_isp_ch *x = &c->isp[i];
		u32 cfg = FIELD_PREP(GENMASK(20, 16), x->map) | FIELD_PREP(GENMASK(15, 14), x->par) |
			  FIELD_PREP(GENMASK(13, 12), 3) | FIELD_PREP(GENMASK(7, 2), x->dt & 0x3f);

		ret = csr_rmw(c, lk, L_ISP_CONFIG(i), ISP_CFG_MASK, cfg, "ISP_CONFIG_CHx",
			      "v8c:206-214") ?:
		      csr_wr(c, lk, L_ISP_RESOL(i), x->h << 16 | x->w, "ISP_RESOL_CHx",
			     "v8c:216-219");
	}
	if (ret)
		goto undo;
	csr_phase(c, "arm: WDMA path and format, buffer, DMA enable");
	/* csi_s_config_dma, csi4:834-986: path select, then DMA config (csi4:850-863) */
	ret = csr_wr(c, B_SYSREG, S_WDMA_MUX(c->wdma), c->link, "WDMA mux = csi_ch",
		     "csi4:850-863") ?:
	      csr_rmw(c, B_WCMN, M_DMA_CFG(c->wdma), CFG_VOTF_EN_CH0 | CFG_BUSINFO, 0,
		      "VOTF_EN_CH0|BUSINFO", "v8c:888-909") ?:
	      csr_rmw(c, B_WDMA, V(0) + V_FMT, V_FMT_DIM | V_FMT_DATAFORMAT, c->fmt, "FMT",
		      "v8c:352-355") ?:
	      csr_wr(c, B_WDMA, V(0) + V_RESOL, c->height << 16 | ALIGN(c->width, 8), "RESOL",
		     "v8c:357-362") ?:
	      csr_rmw(c, B_WDMA, C_SBWC_CTRL, GENMASK(2, 0), 0, "SBWC_ENABLE", "v8c:399-401") ?:
	      csr_wr(c, B_WDMA, V(0) + V_STRIDE, c->stride, "STRIDE", "v8c:404-406") ?:
	      csr_rmw(c, B_WDMA, C_DATA_CTRL, BIT(0), 0, "DMA_INPUT_PATH_CH0", "v8c:1325-1354");
	if (ret)
		goto undo;
	/* csi_s_buffer, csi4:3478-3491 -> csi_hw_s_dma_addr v8c:617-628 */
	ret = csr_wr(c, B_WDMA, V(0) + V_ADDR(0), (u32)c->dma, "ADDR1", "v8c:617-628");
	for (i = 1; i < NSLOTS && !ret; i++)	/* not stock: every slot, see the header */
		ret = __csr_wr(c, B_WDMA, V(0) + V_ADDR(i), ~0u, (u32)c->dma, true, "ADDRn", "");
	ret = ret ?:
	      csr_rd(c, B_WDMA, V(0) + V_FCNTSEQ, &r) ?:
	      csr_wr(c, B_WDMA, V(0) + V_FCNTSEQ, r | BIT(0), "FCNTSEQ |= slot 0", "v8c:622-627") ?:
	      csr_rmw(c, B_WDMA, V(0) + V_CTRL, V_DMA_ENABLE, V_DMA_ENABLE, "DMA_ENABLE",
		      "v8c:725-731");
	if (ret)
		goto undo;
	if (mode == ARM_SENSOR) {
		csr_phase(c, "arm: csi_hw_enable (UPDATE_SHADOW .. CSI_EN, v8c:1069-1099)");
		/* csi_hw_enable, v8c:1069-1099 (stock skips it for the test pattern, csi4:3033) */
		ret = csr_wr(c, lk, L_UPD_SDW, 0xffffffff, "UPDATE_SHADOW", "v8c:1072-1073") ?:
		      csr_rmw(c, lk, L_CMN_CTRL, CMN_PHY_SEL, c->sf->cphy ? CMN_PHY_SEL : 0,
			      "PHY_SEL", "v8c:1076-1082") ?:
		      csr_rmw(c, lk, L_PHY_CMN_CTRL, PHY_ENABLE_CLK, PHY_ENABLE_CLK, "ENABLE_CLK",
			      "v8c:1085-1086") ?:
		      csr_rmw(c, lk, L_CMN_CTRL, CMN_QCHANNEL_EN, 0, "QCHANNEL_EN", "v8c:1090-1091") ?:
		      csr_rmw(c, lk, L_CMN_CTRL, CMN_CSI_EN, CMN_CSI_EN, "CSI_EN", "v8c:1095-1096");
		if (ret)
			goto undo;
	}
	schedule_delayed_work(&c->auto_off, msecs_to_jiffies(c->arm_max_ms));
	dev_info(c->dev, "armed (%s): link %u, port csi%u, WDMA%u VC0, buffer %pad, %zu bytes, stride %u\n",
		 mode == ARM_SENSOR ? "sensor" : "tpg", c->link, c->port, c->wdma, &c->dma,
		 c->frame_bytes, c->stride);
	return 0;
undo:
	dev_err(c->dev, "arm failed (%d): undoing\n", ret);
	csr_disarm(c, "arm failed");
	return ret;
}

/* csi_stream_off, csi4:3075-3221, after the sensor stream-off */
static int csr_disarm(struct csr *c, const char *why)
{
	int lk = B_LINK0 + c->link, v, ret, err = 0;
	unsigned long end;
	u32 r = 0;

	if (!c->armed)
		return 0;
	dev_info(c->dev, "disarm (%s)\n", why);
	csr_phase(c, "disarm: pattern off, csi_hw_disable, link reset");
	cancel_delayed_work(&c->auto_off);
	/* the pattern generator off first, v8c:882-886 */
	if (!csr_rd(c, B_WCMN, M_TP_ON, &r) && (r & TP_TESTPATTERN))
		err |= csr_rmw(c, B_WCMN, M_TP_ON, TP_TESTPATTERN, 0, "TESTPATTERN", "v8c:882-886");
	/* csi_hw_disable, v8c:1104-1117 (csi4:3123) */
	err |= csr_rmw(c, lk, L_PHY_CMN_CTRL, PHY_ENABLE_CLK, 0, "ENABLE_CLK", "v8c:1104-1105");
	err |= csr_rmw(c, lk, L_PHY_CMN_CTRL, PHY_ENABLE_DAT, 0, "ENABLE_DAT", "v8c:1106-1107");
	err |= csr_rmw(c, lk, L_CMN_CTRL, CMN_CSI_EN, 0, "CSI_EN", "v8c:1110-1111");
	err |= csr_rmw(c, lk, L_CMN_CTRL, CMN_QCHANNEL_EN, CMN_QCHANNEL_EN, "QCHANNEL_EN",
		       "v8c:1114-1117");
	err |= csr_link_reset(c);				/* csi4:3125 */
	csr_phase(c, "disarm: VC reset, DMA abort");
	/* csi4:3138-3157 */
	for (v = 0; v < 4; v++) {
		err |= csr_rmw(c, B_WDMA, V(v) + V_CTRL, V_DMA_ENABLE, 0, "DMA_ENABLE", "csi4:3144");
		err |= csr_wr(c, B_WDMA, V(v) + V_CTRL, 0, "CTRL", "v8c:570");
		err |= csr_wr(c, B_WDMA, V(v) + V_FCNTSEQ, 0, "FCNTSEQ", "v8c:571");
		err |= csr_wr(c, B_WDMA, V(v) + V_FRO_FRM, 0, "FRO_FRM", "v8c:572");
	}
	err |= csr_rmw(c, B_WDMA, C_CMN_CTRL, DMA_ABORT_REQ, DMA_ABORT_REQ, "DMA_ABORT_REQ",
		       "csi4:3157");
	/* ABORT_DONE, CSI_WAIT_ABORT_TIMEOUT = HZ/4 (csi4:3161-3165, is-device-csi.h:22) */
	end = jiffies + msecs_to_jiffies(250);
	do {
		ret = csr_w1c(c, B_WDMA, C_INT_SRC, &r);
		if (ret || (r & DMA_ABORT_DONE))
			break;
		usleep_range(POLL_US, 2 * POLL_US);
	} while (time_before(jiffies, end));
	dev_info(c->dev, "P WDMA INT_SRC ABORT_DONE: %s (last %08x) (csi4:3161-3165)\n",
		 r & DMA_ABORT_DONE ? "yes" : "NO, after 250 ms (stock only logs)", r);
	if (!csr_rd(c, B_WDMA, C_CMN_CTRL, &r))		/* open question 3 */
		dev_info(c->dev, "R WDMA CMN_CTRL after the abort: %08x (DMA_ABORT_REQ %s)\n", r,
			 r & DMA_ABORT_REQ ? "still 1" : "self-cleared");
	csr_phase(c, "disarm: VOTF, mux, masks");
	err |= csr_rmw(c, B_WCMN, M_DMA_CFG(c->wdma), CFG_VOTF_EN_CH0 | CFG_BUSINFO, 0,
		       "VOTF_EN_CH0|BUSINFO", "csi4:3168-3186");
	err |= csr_wr(c, B_SYSREG, S_WDMA_MUX(c->wdma), MUX_DISCONNECTED, "WDMA mux", "csi4:3189-3193");
	err |= csr_wr(c, B_WDMA, C_INT_ENABLE, 0, "INT_ENABLE", "v8c:1266-1281");
	err |= csr_wr(c, lk, L_INT_MSK0, 0, "INT_MSK0", "v8c:430-437");
	err |= csr_wr(c, lk, L_INT_MSK1, 0, "INT_MSK1", "v8c:430-437");
	err |= csr_wr(c, lk, L_DBG_INTR_MSK, 0xff00, "DBG_INTR_MSK", "v8c:437");
	if (c->phy_on)
		csr_phase(c, "disarm: the port gated again (mphy:116-133)");
	err |= csr_phy_off(c);					/* csi4:3254 */
	/*
	 * csi_s_power(0)'s "For safe power-off: IP processing = 0" (csi4:2245-2249) BEFORE the
	 * internal clocks go: stock's runtime suspend calls the CSIS s_power(0), then the sensor's
	 * GPIO off, then iclk_off (is-device-sensor_v2.c:3960-3982). frame15 (12-30) released the
	 * clocks first; IP_PROCESSING = 0 was then refused and ALLCSIS stayed on (-110).
	 */
	if (!f15tpg) {	/* f15tpg: frame15's disarm had no module reset */
		csr_phase(c, "disarm: module reset, IP processing 0 (v8c:752-803)");
		err |= csr_mod_off(c);
	}
	csr_phase(c, "disarm: clock requests released");
	err |= csr_qch_req(c, B_CMU_ALLCSIS, 0x3044, &c->req_dma_qch, false, "QCH_CSIS_PDP_DMA");
	err |= csr_qch_req(c, B_CMU_CSIS, 0x3038 + 4 * c->link, &c->req_link_qch, false,
			   "QCH_MIPI_PHY_LINK_WRAP");		/* iclk:136-145 */
	c->armed = ARM_NONE;
	dev_info(c->dev, "disarmed%s\n", err ? " WITH ERRORS (see above)" : "");
	return err ? -EIO : 0;
}

static void csr_auto_off(struct work_struct *w)
{
	struct csr *c = container_of(to_delayed_work(w), struct csr, auto_off);

	mutex_lock(&c->lock);
	if (c->armed) {
		dev_warn(c->dev, "armed for %u ms: disarming\n", c->arm_max_ms);
		csr_disarm(c, "arm-max-ms expired");
	}
	mutex_unlock(&c->lock);
}

/* ------------------------------------------------------------ capture */

static void csr_scan(struct csr *c, size_t *written, size_t *guard)
{
	const u16 *p = c->buf;
	size_t i, nf = c->frame_bytes / 2, nb = c->buf_bytes / 2;

	rmb();
	*written = *guard = 0;
	for (i = 0; i < nf; i++)
		*written += p[i] != FILL;
	for (; i < nb; i++)
		*guard += p[i] != FILL;
	*written *= 2;
	*guard *= 2;
}

/* one frame: stock clears DMA_ENABLE at the WDMA frame start (csi4:1992-2034),
 * so the frame that started is the only one written; frame done = FRAME_END */
static int csr_capture(struct csr *c, unsigned int timeout_ms)
{
	int lk = B_LINK0 + c->link, ret;
	u32 w = 0, wacc = 0, s0 = 0, s0acc = 0, s1 = 0, s1acc = 0, fs = 0, fe = 0, r;
	u32 clk_mhz = 533, vvalid, vblank, act = 0, fcs = 0, frm = 0, vcnt = 0, hdcnt = 0;
	u32 ps = 0, ps_first = 0, ps_and = ~0u, ps_or = 0, lfs = 0, lfe = 0, vres = 0, hres = 0;
	u32 dbg = 0, cmn = 0, pcmn = 0, ovf = 0;
	unsigned int polls = 0;
	unsigned long t0, t_fs = 0, t_fe = 0, end;
	bool started = false, done = false, diag = c->armed == ARM_SENSOR;
	size_t written, guard;

	if (!c->armed)
		return -EINVAL;
	csr_phase(c, "capture: stale sources out");
	/* stale sources out (W1C) */
	ret = csr_w1c(c, B_WDMA, C_INT_SRC, &r) ?: csr_w1c(c, lk, L_INT_SRC0, &r) ?:
	      csr_w1c(c, lk, L_INT_SRC1, &r) ?: csr_w1c(c, lk, L_FS_INT_SRC, &r) ?:
	      csr_w1c(c, lk, L_FE_INT_SRC, &r);
	if (ret)
		return ret;
	if (c->armed == ARM_TPG) {
		/* csi_hw_s_dma_common_pattern_enable, v8c:811-880 (csi4:2334-2365) */
		vvalid = c->width * c->height / (clk_mhz * 2);
		vblank = 1000000 / c->tpg_fps > vvalid ? 1000000 / c->tpg_fps - vvalid : 1000;
		ret = csr_rmw(c, B_WCMN, M_TP_CTRL, GENMASK(23, 0), 0x14 << 16 | 0xff << 8 | 0x28,
			      "VTOHBLANK|HBLANK|HTOVBLANK", "v8c:857-861") ?:
		      csr_rmw(c, B_WCMN, M_TP_SIZE, GENMASK(29, 16) | GENMASK(13, 0),
			      c->height << 16 | c->width / 2, "TP_VSIZE|TP_HSIZE", "v8c:863-866") ?:
		      csr_rmw(c, B_WCMN, M_TP_ON, TP_PPCMODE | TP_VBLANK,
			      TP_PPCMODE | ((vblank * clk_mhz) & TP_VBLANK), "PPCMODE|VBLANK",
			      "v8c:868-871") ?:
		      csr_rmw(c, B_WCMN, M_TP_ON, TP_TESTPATTERN, TP_TESTPATTERN, "TESTPATTERN",
			      "v8c:873-874");
		if (ret)
			return ret;
	}
	/*
	 * read only, the sensor only (frame15v3): the lanes before the wait (PHY_STATUS:
	 * STOPSTATEDAT [7:4], STOPSTATECLK [0]). frame15v2 also read it in the test pattern, with
	 * the port power-gated, before it froze; frame15 never did.
	 */
	if (diag && !csr_rd(c, lk, L_PHY_STATUS, &ps_first))
		dev_info(c->dev, "R %s+0700 PHY_STATUS before the wait: %08x\n",
			 csr_link_names[c->link], ps_first);
	csr_phase(c, "capture: the wait (each register announced on the first poll only)");
	t0 = jiffies;
	end = t0 + msecs_to_jiffies(timeout_ms);
	do {
		/* read only: every poll, so a lane that ever leaves its stop state shows */
		if (diag && !csr_rd(c, lk, L_PHY_STATUS, &ps)) {
			ps_and &= ps;
			ps_or |= ps;
			polls++;
		}
		ret = csr_w1c(c, B_WDMA, C_INT_SRC, &w) ?: csr_w1c(c, lk, L_INT_SRC0, &s0) ?:
		      csr_w1c(c, lk, L_INT_SRC1, &s1) ?: csr_w1c(c, lk, L_FS_INT_SRC, &r);
		if (ret)
			break;
		fs |= r;
		ret = csr_w1c(c, lk, L_FE_INT_SRC, &r);
		if (ret)
			break;
		fe |= r;
		wacc |= w;
		s0acc |= s0;
		s1acc |= s1;
		if (started && (w & DMA_FEND(0))) {
			t_fe = jiffies;
			done = true;
			break;
		}
		if (!started && (w & DMA_FSTART(0))) {
			ret = csr_rmw(c, B_WDMA, V(0) + V_CTRL, V_DMA_ENABLE, 0,
				      "DMA_ENABLE (at frame start)", "csi4:2033");
			if (ret)
				break;
			started = true;
			t_fs = jiffies;
		}
		usleep_range(POLL_US, 2 * POLL_US);
	} while (time_before(jiffies, end));
	csr_phase(c, done ? "capture: frame end seen, read-back" : "capture: no frame end, read-back");
	if (c->armed == ARM_TPG)
		csr_rmw(c, B_WCMN, M_TP_ON, TP_TESTPATTERN, 0, "TESTPATTERN", "v8c:882-886");
	if (!started)	/* not stock: no frame, so no write must follow */
		csr_rmw(c, B_WDMA, V(0) + V_CTRL, V_DMA_ENABLE, 0, "DMA_ENABLE (no frame)", "csi4:2033");
	csr_rd(c, B_WDMA, V(0) + V_ACT_CTRL, &act);
	csr_rd(c, B_WDMA, V(0) + V_FCNTSEQ_STAT, &fcs);
	csr_rd(c, lk, L_FRM_CNT_CH0, &frm);
	csr_rd(c, B_WCMN, M_VCNT(c->wdma, 0), &vcnt);
	csr_rd(c, B_WCMN, M_HDCNT(c->wdma, 0), &hdcnt);
	/* read only, the sensor only: stock's link error and debug registers (v8h:338-358) */
	if (diag) {
		csr_rd(c, lk, L_ERR_LOST_FS, &lfs);
		csr_rd(c, lk, L_ERR_LOST_FE, &lfe);
		csr_rd(c, lk, L_ERR_VRESOL, &vres);
		csr_rd(c, lk, L_ERR_HRESOL, &hres);
		csr_rd(c, lk, L_DBG_INTR_SRC, &dbg);
		csr_rd(c, lk, L_CMN_CTRL, &cmn);
		csr_rd(c, lk, L_PHY_CMN_CTRL, &pcmn);
		csr_rd(c, B_WCMN, M_OVERFLOW_SRC, &ovf);
	}
	csr_scan(c, &written, &guard);
	c->captures++;
	scnprintf(c->result, sizeof(c->result),
		      "%s %s: frame %s (start %s%u ms, end %s%u ms); WDMA INT_SRC %08x (errors %08x); link SRC0 %08x SRC1 %08x FS %08x FE %08x; written %zu of %zu bytes, guard %zu; ACT_CTRL %08x FCNTSEQ_STAT %08x FRM_CNT %08x VCNT %08x HDCNT %08x; PHY_STATUS before %08x, over %u polls AND %08x OR %08x; ERR_LOST_FS %08x ERR_LOST_FE %08x ERR_VRESOL %08x ERR_HRESOL %08x DBG_INTR_SRC %08x; CMN_CTRL %08x PHY_CMN_CTRL %08x; WDMA OVERFLOW_SRC %08x%s\n",
		      c->armed == ARM_TPG ? "tpg" : "sensor", done ? "PASS" : "FAIL",
		      done ? "complete" : started ? "started, no end" : "none",
		      started ? "" : "-", started ? jiffies_to_msecs(t_fs - t0) : 0,
		      done ? "" : "-", done ? jiffies_to_msecs(t_fe - t0) : 0,
		      wacc, wacc & DMA_ERRORS, s0acc, s1acc, fs, fe, written, c->frame_bytes,
		      guard, act, fcs, frm, vcnt, hdcnt, ps_first, polls, polls ? ps_and : 0, ps_or,
		      lfs, lfe, vres, hres, dbg, cmn, pcmn, ovf, ret ? " (REFUSED)" : "");
	dev_info(c->dev, "result: %s", c->result);
	if (guard)
		dev_err(c->dev, "the WDMA wrote %zu bytes past the frame (into the guard)\n", guard);
	return ret ?: (done ? 0 : -ETIMEDOUT);
}

/*
 * frame15v3's "run phy" (owner present only): the DCPHY port alone, no link enable, no WDMA, no
 * stream. Level 1: the port's power gating released (mphy:116-137), ONE read of DCPHY+0x1000
 * (M_BIAS_CON0, the first register stock writes, mphy:369), the port gated again (mphy:116-133).
 * Level 2: level 1, then stock's defaults (mphy:363-470) and csr_phy_set (the reset assert, the
 * setfile, the reset release: phy:74-155, mphy:190-201), then gated again. Each level on a fresh
 * boot, as the kit's run sheet says.
 */
static int csr_phytest(struct csr *c, int level)
{
	bool req_link = false;
	int ret, err;
	u32 v = 0;

	if (c->armed || c->phy_on)
		return -EBUSY;
	if (f15tpg) {
		dev_err(c->dev, "f15tpg: no PHY test\n");
		return -EPERM;
	}
	c->result[0] = 0;
	csr_phase(c, "phytest: domains and clocks (no DCPHY access)");
	ret = csr_may(c, B_SYSREG, S_PHY_CON, "phytest");	/* the domains on, CMU_TOP's bus */
	if (!ret && level >= 2)		/* csr_phy_set reads the link's version */
		ret = csr_qch_req(c, B_CMU_CSIS, 0x3038 + 4 * c->link, &req_link, true,
				  "QCH_MIPI_PHY_LINK_WRAP");
	if (!ret) {
		int bad = csr_dcphy_path_bad(c, &v);

		if (bad >= 0)
			ret = csr_refuse(c, "phytest", csr_dcphy_path[bad].name, v);
	}
	if (ret)
		goto out;
	csr_phase(c, "phytest: the port's power gating released (mphy:116-137)");
	ret = csr_phy_pg_on(c);
	if (!ret) {
		csr_phase(c, "phytest: the first DCPHY access, a read of M_BIAS_CON0 (mphy:369)");
		ret = csr_rd(c, B_DCPHY, 0x1000, &v);
		if (!ret)
			dev_info(c->dev, "R DCPHY+1000 M_BIAS_CON0 %08x: the first DCPHY access completed\n", v);
	}
	if (!ret && level >= 2) {
		csr_phase(c, "phytest: stock's defaults (mphy:363-470)");
		ret = csr_phy_defaults(c) ?: csr_phy_set(c);
	}
out:
	csr_phase(c, "phytest: the port gated again (mphy:116-133)");
	err = csr_phy_off(c);
	if (req_link)
		err |= csr_qch_req(c, B_CMU_CSIS, 0x3038 + 4 * c->link, &req_link, false,
				   "QCH_MIPI_PHY_LINK_WRAP");
	scnprintf(c->result, sizeof(c->result), "phytest %d %s: %s (%d)%s\n", level,
		  ret || err ? "FAIL" : "PASS",
		  ret ? "stopped (see the log)" : level >= 2 ? "power-up, defaults, setfile, power-down" :
		  "power-up, one read, power-down", ret, err ? ", the power-down reported errors" : "");
	dev_info(c->dev, "result: %s", c->result);
	return ret ?: (err ? -EIO : 0);
}

/* ------------------------------------------------------------ sysfs */

static ssize_t arm_store(struct device *dev, struct device_attribute *attr, const char *buf,
			 size_t count)
{
	struct csr *c = dev_get_drvdata(dev);
	int mode, ret;

	if (sysfs_streq(buf, "sensor"))
		mode = ARM_SENSOR;
	else if (sysfs_streq(buf, "tpg"))
		mode = ARM_TPG;
	else
		return -EINVAL;
	mutex_lock(&c->lock);
	ret = csr_arm(c, mode);
	mutex_unlock(&c->lock);
	return ret ?: count;
}
static DEVICE_ATTR_WO(arm);

static ssize_t capture_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct csr *c = dev_get_drvdata(dev);
	unsigned int ms;
	int ret;

	ret = kstrtouint(buf, 0, &ms);
	if (ret || !ms || ms > 10000)
		return -EINVAL;
	mutex_lock(&c->lock);
	ret = csr_capture(c, ms);
	mutex_unlock(&c->lock);
	return ret ?: count;
}
static DEVICE_ATTR_WO(capture);

static ssize_t disarm_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct csr *c = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&c->lock);
	ret = csr_disarm(c, "disarm");
	mutex_unlock(&c->lock);
	return ret ?: count;
}
static DEVICE_ATTR_WO(disarm);

static ssize_t phytest_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct csr *c = dev_get_drvdata(dev);
	unsigned int level;
	int ret;

	ret = kstrtouint(buf, 0, &level);
	if (ret || level < 1 || level > 2)
		return -EINVAL;
	mutex_lock(&c->lock);
	ret = csr_phytest(c, level);
	mutex_unlock(&c->lock);
	return ret ?: count;
}
static DEVICE_ATTR_WO(phytest);

static ssize_t result_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct csr *c = dev_get_drvdata(dev);
	ssize_t n;

	mutex_lock(&c->lock);
	n = sysfs_emit(buf, "%s", c->result[0] ? c->result : "none\n");
	mutex_unlock(&c->lock);
	return n;
}
static DEVICE_ATTR_RO(result);

static ssize_t state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct csr *c = dev_get_drvdata(dev);
	ssize_t n;

	mutex_lock(&c->lock);
	n = sysfs_emit(buf,
		       "link %u port csi%u (%s, %u lanes, settle %u) wdma %u\n"
		       "frame %ux%u fmt %u stride %u: %zu bytes (+%u guard) at %pad\n"
		       "armed %s, module %s, phy %s, captures %u, refused %u\n",
		       c->link, c->port, c->sf->name, c->lanes, c->sf_val[IDX_STL], c->wdma,
		       c->width, c->height, c->fmt, c->stride, c->frame_bytes, GUARD_BYTES, &c->dma,
		       c->armed == ARM_SENSOR ? "sensor" : c->armed == ARM_TPG ? "tpg" : "no",
		       c->mod_on ? "on" : "off", c->phy_on ? "on" : "off", c->captures, c->refused);
	mutex_unlock(&c->lock);
	return n;
}
static DEVICE_ATTR_RO(state);

static ssize_t preoff_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct csr *c = dev_get_drvdata(dev);
	unsigned int bad;

	mutex_lock(&c->lock);
	bad = csr_preoff(c, "asked");
	mutex_unlock(&c->lock);
	return sysfs_emit(buf, "%s (%u)\n", bad ? "not ready" : "ready", bad);
}
static DEVICE_ATTR_RO(preoff);

static ssize_t frame_read(struct file *f, struct kobject *kobj, const struct bin_attribute *a,
			  char *buf, loff_t off, size_t count)
{
	struct csr *c = dev_get_drvdata(kobj_to_dev(kobj));

	if (off >= c->frame_bytes)
		return 0;
	count = min_t(size_t, count, c->frame_bytes - off);
	mutex_lock(&c->lock);
	rmb();
	memcpy(buf, (u8 *)c->buf + off, count);
	mutex_unlock(&c->lock);
	return count;
}
static const struct bin_attribute bin_attr_frame = __BIN_ATTR(frame, 0400, frame_read, NULL, 0);

static struct attribute *csr_attrs[] = {
	&dev_attr_arm.attr, &dev_attr_capture.attr, &dev_attr_disarm.attr,
	&dev_attr_result.attr, &dev_attr_state.attr, &dev_attr_preoff.attr, &dev_attr_phytest.attr,
	NULL
};
static const struct bin_attribute *const csr_bin_attrs[] = { &bin_attr_frame, NULL };
static const struct attribute_group csr_group = {
	.attrs = csr_attrs,
	.bin_attrs = csr_bin_attrs,
};
static const struct attribute_group *csr_groups[] = { &csr_group, NULL };

/* ------------------------------------------------------------ probe */

/* everything this driver may touch, read once (each read through the hard check) */
static int csr_survey(struct csr *c)
{
	static const struct { u8 b; u16 off; const char *name; } rd[] = {
		/* frame15v3: the DCPHY's APB clock path, see csr_dcphy_path (CMU reads only) */
		{ B_CMU_CSIS, 0x200c, "GATE AD_APB_MIPI_PHY_PCLKM" },
		{ B_CMU_CSIS, 0x1800, "DIV_CLK_CSIS_DCPHY" },
		{ B_CMU_CSIS, 0x1000, "MUX_CLK_CSIS_DCPHY" },
		{ B_CMU_CSIS, 0x0620, "PLL_CON0_MUX_CLKCMU_CSIS_DCPHY_USER" },
		{ B_CMU_CSIS, 0x0624, "PLL_CON1_MUX_CLKCMU_CSIS_DCPHY_USER" },
		{ B_TOP, 0x10c4, "MUX_CLKCMU_CSIS_DCPHY" },
		{ B_TOP, 0x1820, "DIV_CLKCMU_CSIS_DCPHY" },
		{ B_TOP, 0x2084, "GATE_CLKCMU_CSIS_DCPHY" },
		{ B_CMU_CSIS, 0x2058, "GATE RSTNSYNC_CLK_CSIS_DCPHY" },
		{ B_CMU_CSIS, 0x2074, "GATE SYSREG_CSIS_PCLK" },
		{ B_CMU_CSIS, 0x3060, "QCH SYSREG_CSIS" },
		{ B_CMU_ALLCSIS, 0x2018, "GATE CSIS_PDP_ACLK_DMA" },
		{ B_CMU_ALLCSIS, 0x3044, "QCH CSIS_PDP_DMA" },
		{ B_CMU_ALLCSIS, 0x20dc, "GATE SYSMMU_D0_CSIS_S1" },
		{ B_CMU_ALLCSIS, 0x30e8, "QCH SYSMMU_D0_CSIS_S1" },
		{ B_CMU_ALLCSIS, 0x20e4, "GATE SYSMMU_D1_CSIS_S1" },
		{ B_CMU_ALLCSIS, 0x30f0, "QCH SYSMMU_D1_CSIS_S1" },
		{ B_SYSREG, 0x180, "POWER_FAIL_DETECT" },
		{ B_SYSREG, S_PHY_CON, "MIPI_PHY_CON" },
		{ B_SYSREG, 0x490, "CSIS_PDP_SC_CON8 (WDMA4 mux)" },
		{ B_SYSREG, 0x510, "PDP0 mux" }, { B_SYSREG, 0x514, "PDP1 mux" },
		{ B_SYSREG, 0x518, "PDP2 mux" }, { B_SYSREG, 0x51c, "PDP3 mux" },
		{ B_SYSREG, 0x520, "WDMA0 mux" }, { B_SYSREG, 0x524, "WDMA1 mux" },
		{ B_SYSREG, 0x528, "WDMA2 mux" }, { B_SYSREG, 0x52c, "WDMA3 mux" },
		{ B_SYSREG, 0x530, "PDP0 en" }, { B_SYSREG, 0x534, "PDP1 en" },
		{ B_SYSREG, 0x538, "PDP2 en" }, { B_SYSREG, 0x53c, "PDP3 en" },
		{ B_WCMN, M_DMA_CTRL, "CSIS_CMN_DMA_CTRL" },
		{ B_WCMN, M_TP_ON, "TEST_PATTERN_ON" }, { B_WCMN, M_TP_CTRL, "TEST_PATTERN_CTRL" },
		{ B_WCMN, M_TP_SIZE, "TEST_PATTERN_SIZE" },
		{ B_WCMN, 0x02c, "DMA_CFG_CSIS0" }, { B_WCMN, 0x030, "DMA_CFG_CSIS1" },
		{ B_WCMN, 0x034, "DMA_CFG_CSIS2" }, { B_WCMN, 0x038, "DMA_CFG_CSIS3" },
		{ B_WCMN, 0x03c, "DMA_CFG_CSIS4" }, { B_WCMN, M_FRO_CSIS_MODE, "FRO_CSIS_MODE" },
		{ B_WCMN, 0x080, "SECURITY0" }, { B_WCMN, 0x084, "SECURITY1" },
		{ B_WCMN, 0x088, "SECURITY2" }, { B_WCMN, 0x08c, "SECURITY3" },
		{ B_WCMN, 0x090, "SECURITY4" }, { B_WCMN, 0x094, "SECURITY5" },
		{ B_WCMN, 0x098, "SECURITY6" }, { B_WCMN, 0x09c, "SECURITY7" },
		{ B_WCMN, M_QURGENT_EN, "QURGENT_EN" }, { B_WCMN, M_OVERFLOW_EN, "OVERFLOW_INT_ENABLE" },
		{ B_WCMN, M_OVERFLOW_SRC, "OVERFLOW_INT_SRC" }, { B_WCMN, M_DEBUG_EN, "DEBUG_EN" },
		{ B_WDMA, C_DATA_CTRL, "DATA_CTRL" }, { B_WDMA, C_INT_ENABLE, "INT_ENABLE" },
		{ B_WDMA, C_INT_SRC, "INT_SRC" }, { B_WDMA, C_CMN_CTRL, "CMN_CTRL" },
		{ B_WDMA, V_CTRL, "VC0 CTRL" }, { B_WDMA, V_FMT, "VC0 FMT" },
		{ B_WDMA, V_ADDR(0), "VC0 ADDR1" }, { B_WDMA, V_ACT_CTRL, "VC0 ACT_CTRL" },
		{ B_WDMA, V_RESOL, "VC0 RESOL" }, { B_WDMA, V_FCNTSEQ, "VC0 FCNTSEQ" },
		{ B_FRO, 0x004, "FRO flag enables" },
		/* SysMMU-v8, non-secure base: mainline v5-v7 layout (CTRL 0, CFG 4,
		 * STATUS 8, VERSION 0x34, VM0 CTRL 0x8000); open question 1 */
		{ B_SMMU0, 0x000, "CTRL" }, { B_SMMU0, 0x004, "CFG" }, { B_SMMU0, 0x008, "STATUS" },
		{ B_SMMU0, 0x034, "VERSION" }, { B_SMMU0, 0x8000, "VM0 CTRL" },
		{ B_SMMU1, 0x000, "CTRL" }, { B_SMMU1, 0x004, "CFG" }, { B_SMMU1, 0x008, "STATUS" },
		{ B_SMMU1, 0x034, "VERSION" }, { B_SMMU1, 0x8000, "VM0 CTRL" },
	};
	unsigned int i, p;
	int ret;
	u32 v;

	for (p = 0; p < 4; p++)
		dev_info(c->dev, "as found: PMU+%04x port csi%u power gating %08x\n", PMU_PG(p), p,
			 csr_pmu_rd(c, PMU_PG(p)));
	dev_info(c->dev, "as found: PMU+%04x MIPI_DCPHY_CONFIGURATION %08x\n", PMU_DCPHY_CONFIG,
		 csr_pmu_rd(c, PMU_DCPHY_CONFIG));
	for (i = 0; i < NLINKS; i++) {
		struct csr_clk clk[3];
		unsigned int j, n = csr_clks(c, B_LINK0 + i, clk);

		for (j = 0; j < n; j++) {
			ret = csr_rd(c, clk[j].cmu, clk[j].off, &v);
			if (ret)
				return ret;
			dev_info(c->dev, "as found: %s+%04x %s %s %08x\n", c->m[clk[j].cmu].name,
				 clk[j].off, csr_link_names[i], clk[j].name, v);
		}
	}
	for (i = 0; i < ARRAY_SIZE(rd); i++) {
		u32 off = rd[i].off + (rd[i].b == B_WDMA && rd[i].off < C_BASE ? V(0) : 0);

		ret = csr_rd(c, rd[i].b, off, &v);
		if (ret)
			return ret;
		dev_info(c->dev, "as found: %s+%04x %s %08x\n", c->m[rd[i].b].name, off,
			 rd[i].name, v);
	}
	for (i = 0; i < NLINKS; i++) {
		ret = csr_rd(c, B_LINK0 + i, L_CMN_CTRL, &v);
		if (ret)
			return ret;
		dev_info(c->dev, "as found: %s+0004 CMN_CTRL %08x\n", csr_link_names[i], v);
	}
	ret = csr_rd(c, B_LINK0 + c->link, L_VERSION, &v);
	if (!ret)
		dev_info(c->dev, "as found: %s+0000 CSIS_VERSION %08x\n", csr_link_names[c->link], v);
	if (!ret) {	/* frame15v3: no DCPHY access, the clock path only (CMU reads above) */
		int bad = csr_dcphy_path_bad(c, &v);

		if (bad < 0)
			dev_info(c->dev, "DCPHY APB clock path: as wanted (the gates CG_VAL 1, no mux or divider BUSY)\n");
		else
			dev_warn(c->dev, "DCPHY APB clock path: %s reads %08x: a DCPHY access WOULD BE REFUSED\n",
				 csr_dcphy_path[bad].name, v);
	}
	return ret;
}

static int csr_of(struct csr *c)
{
	struct device_node *np = c->dev->of_node;
	const char *sfname;
	u32 isp[20];
	unsigned int i;

	if (of_property_read_u32(np, "vibeos,link", &c->link) || c->link > 3 ||
	    of_property_read_u32(np, "vibeos,wdma", &c->wdma) || c->wdma > 3 ||
	    of_property_read_string(np, "vibeos,phy-setfile", &sfname) ||
	    of_property_read_u32(np, "vibeos,lanes", &c->lanes) ||
	    of_property_read_u32(np, "vibeos,settle", &c->sf_val[IDX_STL]) ||
	    of_property_read_u32(np, "vibeos,interleave", &c->interleave) || c->interleave > 3 ||
	    of_property_read_u32(np, "vibeos,width", &c->width) ||
	    of_property_read_u32(np, "vibeos,height", &c->height) ||
	    of_property_read_u32(np, "vibeos,wdma-format", &c->fmt) ||
	    of_property_read_u32_array(np, "vibeos,isp-ch", isp, ARRAY_SIZE(isp)))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(csr_setfiles); i++)
		if (!strcmp(sfname, csr_setfiles[i].name))
			c->sf = &csr_setfiles[i];
	if (!c->sf || !c->lanes || c->lanes > (c->sf->cphy ? 3 : 4) || c->sf_val[IDX_STL] > 0xff)
		return -EINVAL;
	c->port = c->link;	/* CSISn <- port csin (live DT phys, dt:7452/14380/3394/27059) */
	c->sf_val[IDX_STL_CLK] = 0;
	c->sf_val[IDX_SKW_CAL] = 1;
	c->sf_val[IDX_SKW_DLY] = 0;
	of_property_read_u32(np, "vibeos,settle-clk-sel", &c->sf_val[IDX_STL_CLK]);
	of_property_read_u32(np, "vibeos,skew-cal-en", &c->sf_val[IDX_SKW_CAL]);
	of_property_read_u32(np, "vibeos,skew-delay-sel", &c->sf_val[IDX_SKW_DLY]);
	if (c->sf_val[IDX_STL_CLK] > 1 || c->sf_val[IDX_SKW_CAL] > 1 || c->sf_val[IDX_SKW_DLY] > 3)
		return -EINVAL;
	c->lrte = of_property_read_bool(np, "vibeos,lrte");
	c->descramble = of_property_read_bool(np, "vibeos,descramble");
	c->tpg_fps = 30;
	of_property_read_u32(np, "vibeos,tpg-fps", &c->tpg_fps);
	c->arm_max_ms = 20000;
	of_property_read_u32(np, "vibeos,arm-max-ms", &c->arm_max_ms);
	if (!c->tpg_fps || c->tpg_fps > 120 || c->arm_max_ms < 1000 || c->arm_max_ms > 60000)
		return -EINVAL;
	/* v8c:292-302, is-hw-common-dma.c:772-790 */
	if (!c->width || c->width % 8 || c->width > 0x3fff || !c->height || c->height > 0x3fff)
		return -EINVAL;
	if (c->fmt == 0x6)		/* U10BIT_UNPACK_MSB_ZERO */
		c->stride = ALIGN(c->width * 2, 32);
	else if (c->fmt == 0x4)		/* U10BIT_PACK */
		c->stride = ALIGN(DIV_ROUND_UP(c->width * 10, 8), 32);
	else
		return -EINVAL;
	for (i = 0; i < 4; i++) {
		c->isp[i] = (struct csr_isp_ch){ isp[5 * i], isp[5 * i + 1], isp[5 * i + 2],
						 isp[5 * i + 3], isp[5 * i + 4] };
		if (c->isp[i].map > 31 || c->isp[i].dt > 0xff || c->isp[i].w > 0xffff ||
		    c->isp[i].h > 0xffff || c->isp[i].par > 3)
			return -EINVAL;
	}
	if (c->isp[0].w != c->width || c->isp[0].h != c->height)
		return -EINVAL;
	c->frame_bytes = (size_t)c->stride * c->height;
	c->buf_bytes = c->frame_bytes + GUARD_BYTES;
	return 0;
}

static int csr_get_power(struct csr *c)
{
	struct device_node *np = of_parse_phandle(c->dev->of_node, "vibeos,cam-power", 0);
	struct platform_device *pd;

	if (!np)
		return -EINVAL;
	pd = of_find_device_by_node(np);
	of_node_put(np);
	if (!pd)
		return -EPROBE_DEFER;
	c->power = &pd->dev;
	device_lock(c->power);
	if (!c->power->driver || !try_module_get(c->power->driver->owner)) {
		device_unlock(c->power);
		put_device(c->power);
		return dev_err_probe(c->dev, -EPROBE_DEFER, "exynos2200-cam-power not bound\n");
	}
	c->power_owner = c->power->driver->owner;
	device_unlock(c->power);
	/* stateless: deleted here at unbind; the module reference keeps the supplier */
	c->power_link = device_link_add(c->dev, c->power, DL_FLAG_STATELESS);
	if (!c->power_link) {
		module_put(c->power_owner);
		put_device(c->power);
		return -EINVAL;
	}
	return 0;
}

static void csr_put_power(struct csr *c)
{
	if (!c->power)
		return;
	device_link_del(c->power_link);
	module_put(c->power_owner);
	put_device(c->power);
	c->power = NULL;
}

static int csr_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	struct csr *c;
	unsigned int i;
	int ret;
	u32 v;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->dev = dev;
	mutex_init(&c->lock);
	INIT_DELAYED_WORK(&c->auto_off, csr_auto_off);
	ret = csr_of(c);
	if (ret)
		return dev_err_probe(dev, ret, "bad vibeos,* properties\n");
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != 0x17030000 + 0x10000 * c->link || resource_size(res) != 0x1000)
		return dev_err_probe(dev, -EINVAL, "reg must be CSIS%u's link, %#x size 0x1000\n",
				     c->link, 0x17030000 + 0x10000 * c->link);
	c->pmu = syscon_regmap_lookup_by_phandle(dev->of_node, "samsung,pmu-syscon");
	if (IS_ERR(c->pmu))
		return dev_err_probe(dev, PTR_ERR(c->pmu), "no PMU\n");

	/* stock's addresses (soc:15474-15830, chain:1474-1477, sfr:19/53/7) */
	for (i = 0; i < NLINKS; i++)
		c->m[B_LINK0 + i] = (typeof(c->m[0])){ csr_link_names[i], 0x17030000 + 0x10000 * i, 0x1000 };
	c->m[B_DCPHY] = (typeof(c->m[0])){ "DCPHY", 0x170f0000, 0x10000 };
	c->m[B_SYSREG] = (typeof(c->m[0])){ "SYSREG_CSIS", 0x17020000, 0x1000 };
	c->m[B_WCMN] = (typeof(c->m[0])){ "WDMA_CMN", 0x17140000, 0x300 };
	c->m[B_WDMA] = (typeof(c->m[0])){ "WDMA", 0x17141000 + 0x1000 * c->wdma, 0x1000 };
	c->m[B_FRO] = (typeof(c->m[0])){ "FRO", 0x17150050, 0x10 };
	c->m[B_CMU_CSIS] = (typeof(c->m[0])){ "CMU_CSIS", 0x17000000, 0x4000 };
	c->m[B_CMU_ALLCSIS] = (typeof(c->m[0])){ "CMU_ALLCSIS", 0x170e0000, 0x4000 };
	c->m[B_SMMU0] = (typeof(c->m[0])){ "SYSMMU_D0_CSIS", 0x17170000, 0x9000 };
	c->m[B_SMMU1] = (typeof(c->m[0])){ "SYSMMU_D1_CSIS", 0x171a0000, 0x9000 };
	c->m[B_TOP] = (typeof(c->m[0])){ "CMU_TOP", 0x1a320000, 0x3000 };
	for (i = 0; i < B_NR; i++) {
		/* shared with exynos2200-cam-power and the clock driver: mapped, not requested */
		c->m[i].va = devm_ioremap(dev, c->m[i].base, c->m[i].size);
		if (!c->m[i].va)
			return -ENOMEM;
	}

	ret = csr_get_power(c);
	if (ret)
		return ret;
	v = csr_pmu_rd(c, PMU_NOCL1C_STATUS) & csr_pmu_rd(c, PMU_CSIS_STATUS) &
	    csr_pmu_rd(c, PMU_ALLCSIS_STATUS);
	if (!(v & PMU_PD_ON)) {
		ret = dev_err_probe(dev, -ENODEV, "NOCL1C/CSIS/ALLCSIS not all on: nothing touched\n");
		goto put;
	}
	csr_phase(c, "probe: survey (reads only)");
	ret = csr_survey(c) ?:
	      csr_rd(c, B_CMU_CSIS, 0x3038 + 4 * c->link, &c->qch_link_found) ?:
	      csr_rd(c, B_CMU_ALLCSIS, 0x3044, &c->qch_dma_found);
	if (ret) {
		dev_err(dev, "survey refused (%d): nothing written\n", ret);
		goto put;
	}

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));	/* is-core.c:1352 */
	if (ret)
		goto put;
	c->buf = dma_alloc_coherent(dev, c->buf_bytes, &c->dma, GFP_KERNEL);
	if (!c->buf) {
		ret = -ENOMEM;
		goto put;
	}
	if (c->dma + c->buf_bytes - 1 > U32_MAX) {	/* the WDMA addresses are 32 bits */
		ret = dev_err_probe(dev, -ERANGE, "buffer %pad above 4 GiB\n", &c->dma);
		goto free;
	}
	memset(c->buf, 0xa5, c->buf_bytes);

	csr_phase(c, "probe: first-open writes");
	/* once after the power-on: stock's first resource open (is-resourcemgr.c:1950-1966) */
	for (i = 0; i < NLINKS && !ret; i++)
		ret = csr_rmw(c, B_LINK0 + i, L_CMN_CTRL, CMN_QCHANNEL_EN, CMN_QCHANNEL_EN,
			      "QCHANNEL_EN", "chain:1470-1490");
	for (i = 0; i < 5 && !ret; i++)
		ret = csr_wr(c, B_SYSREG, S_WDMA_MUX(i), MUX_DISCONNECTED, "WDMAn mux", "dma:105-118");
	if (ret) {
		dev_err(dev, "first-open writes refused (%d)\n", ret);
		goto free;
	}
	platform_set_drvdata(pdev, c);
	dev_info(dev, "CSIS%u (port csi%u, %s, %u lanes, settle %u, skew delay %u) -> WDMA%u: %ux%u fmt %u, stride %u, %zu bytes at %pad\n",
		 c->link, c->port, c->sf->name, c->lanes, c->sf_val[IDX_STL], c->sf_val[IDX_SKW_DLY],
		 c->wdma, c->width, c->height, c->fmt, c->stride, c->frame_bytes, &c->dma);
	return 0;
free:
	dma_free_coherent(dev, c->buf_bytes, c->buf, c->dma);
put:
	csr_put_power(c);
	return ret;
}

/*
 * Read only: is the CSIS side idle for ALLCSIS's power-off? Stock powers the domains off only
 * after csi_s_power(0) (IP processing = 0, csi4:2245-2249) and every stream off (CSI_EN 0,
 * QCHANNEL_EN 1, DMA off, v8c:1104-1117, csi4:3138-3157). Each item is logged; the count of
 * items not as wanted is returned (0: ready). A refused read counts as not ready.
 */
static unsigned int csr_preoff(struct csr *c, const char *when)
{
	unsigned int i, bad = 0;
	u32 v;

	csr_phase(c, "pre-off read-back");
#define PREOFF(cond, fmt, ...) do {						\
		bool ok_ = (cond);						\
		bad += !ok_;							\
		dev_info(c->dev, "pre-off (%s): " fmt "%s\n", when, ##__VA_ARGS__,	\
			 ok_ ? "" : "  <- NOT READY");				\
	} while (0)

	for (i = 0; i < NLINKS; i++) {
		if (csr_rd(c, B_LINK0 + i, L_CMN_CTRL, &v)) {
			PREOFF(false, "%s CMN_CTRL refused", csr_link_names[i]);
			continue;
		}
		PREOFF(!(v & CMN_CSI_EN) && (v & CMN_QCHANNEL_EN),
		       "%s CMN_CTRL %08x (CSI_EN 0, QCHANNEL_EN 1 wanted)", csr_link_names[i], v);
	}
	if (csr_rd(c, B_WCMN, M_DMA_CTRL, &v))
		PREOFF(false, "WDMA common DMA_CTRL refused");
	else
		PREOFF(!(v & (M_IP_PROCESSING | M_SW_RESET)),
		       "WDMA common DMA_CTRL %08x (IP_PROCESSING 0, SW_RESET 0 wanted)", v);
	for (i = 0; i < 4; i++) {
		if (csr_rd(c, B_WDMA, V(i) + V_CTRL, &v))
			PREOFF(false, "WDMA%u VC%u CTRL refused", c->wdma, i);
		else
			PREOFF(!(v & V_DMA_ENABLE), "WDMA%u VC%u CTRL %08x (DMA_ENABLE 0 wanted)",
			       c->wdma, i, v);
	}
	if (!csr_rd(c, B_WDMA, C_CMN_CTRL, &v))
		PREOFF(!(v & DMA_ABORT_REQ), "WDMA%u CMN_CTRL %08x (DMA_ABORT_REQ 0 wanted)",
		       c->wdma, v);
	if (!csr_rd(c, B_WDMA, C_INT_ENABLE, &v))
		PREOFF(!v, "WDMA%u INT_ENABLE %08x (0 wanted)", c->wdma, v);
	if (!csr_rd(c, B_WCMN, M_TP_ON, &v))
		PREOFF(!(v & TP_TESTPATTERN), "TEST_PATTERN_ON %08x (TESTPATTERN 0 wanted)", v);
	if (!csr_rd(c, B_CMU_CSIS, 0x3038 + 4 * c->link, &v))
		PREOFF(v == c->qch_link_found,
		       "CMU_CSIS+%04x QCH_MIPI_PHY_LINK_WRAP %08x (%08x as found wanted)",
		       0x3038 + 4 * c->link, v, c->qch_link_found);
	if (!csr_rd(c, B_CMU_ALLCSIS, 0x3044, &v))
		PREOFF(v == c->qch_dma_found,
		       "CMU_ALLCSIS+3044 QCH_CSIS_PDP_DMA %08x (%08x as found wanted)",
		       v, c->qch_dma_found);
	if (!csr_rd(c, B_SYSREG, S_WDMA_MUX(c->wdma), &v))
		dev_info(c->dev, "pre-off (%s): WDMA%u mux %08x\n", when, c->wdma, v);
	PREOFF(!c->armed && !c->mod_on && !c->phy_on && !c->req_link_qch && !c->req_dma_qch,
	       "driver state: armed %d, module %d, phy %d, clock requests %d %d (all 0 wanted)",
	       c->armed, c->mod_on, c->phy_on, c->req_link_qch, c->req_dma_qch);
	for (i = 0; i < 8; i++) {
		u32 off = PMU_ALLCSIS_STATUS - 4 + 4 * i;

		dev_info(c->dev, "pre-off (%s): PMU+%04x %08x (ALLCSIS block, read only)\n", when,
			 off, csr_pmu_rd(c, off));
	}
#undef PREOFF
	dev_info(c->dev, "pre-off (%s): %s\n", when,
		 bad ? "NOT READY FOR POWER-OFF (see the items above)" : "READY FOR POWER-OFF");
	return bad;
}

static void csr_remove(struct platform_device *pdev)
{
	struct csr *c = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&c->auto_off);
	mutex_lock(&c->lock);
	csr_disarm(c, "unbind");
	csr_mod_off(c);
	/* before ALLCSIS goes off */
	csr_preoff(c, "unbind");
	mutex_unlock(&c->lock);
	dma_free_coherent(c->dev, c->buf_bytes, c->buf, c->dma);
	csr_put_power(c);
}

static const struct of_device_id csr_of_match[] = {
	{ .compatible = "vibeos,exynos2200-csis-raw" },
	{ }
};
MODULE_DEVICE_TABLE(of, csr_of_match);

static struct platform_driver csr_driver = {
	.probe = csr_probe,
	.remove = csr_remove,
	.driver = {
		.name = "exynos2200-csis-raw",
		.of_match_table = csr_of_match,
		.dev_groups = csr_groups,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(csr_driver);

MODULE_DESCRIPTION("Exynos 2200 CSIS raw capture for bring-up, with stock's sequences");
MODULE_LICENSE("GPL");
