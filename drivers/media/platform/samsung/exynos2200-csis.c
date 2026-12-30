// SPDX-License-Identifier: GPL-2.0
//
// Exynos 2200 (s5e9925) MIPI CSI-2 receiver and raw capture: V4L2 video
// node with a media controller graph (sensor -> video node), in the shape
// of the Galaxy S9's exynos9810-csis, for libcamera's simple pipeline.
// One instance drives one CSIS v8.0 link, its port of the shared DCPHY and
// one CSIS WDMA channel; frames go to vb2 dma-contig buffers (MMAP or
// DMABUF import/export, 32-bit addresses, contiguous: CMA, no SysMMU).
//
// The register layer, the hard check and every hardware sequence are
// exynos2200-csis-raw's (the bring-up kits' driver), unchanged and cited
// there line by line from Samsung's GPL s5e9925 kernel (LineageOS
// android_kernel_samsung_s5e9925 aa11d13):
//   v8c   drivers/media/platform/exynos/camera/csi/is-hw-csi-v8_0.c
//   v8h   .../csi/is-hw-csi-v8_0.h (register map, field positions)
//   csi4  .../is-device-csi_v4.c   (the stream-on/off order)
//   dma   .../is-device-camif-dma.c
//   phy   .../csi/is-hw-phy.c      (the PHY setfile)
//   mphy  .../hardware/phy-exynos-mipi.c (PHY power gating, defaults)
//   chain .../ischain/is-v10_1_0/is-hw-chain.c
//   settle .../include/is-hw-settle-4nm-lpe.h (via chain:1111-1151)
//   iclk  .../ischain/is-v10_1_0/setup-is-sensor.c
//   ra    drivers/soc/samsung/cal-if/ra.c
//   sfr   drivers/soc/samsung/cal-if/s5e9925/cmucal/cmucal-sfr.c
//   soc   arch/arm64/boot/dts/exynos/s5e9925.dts
//   r0s   .../camera/vendor/mcd/rsv/s5e9925-r0s_camera.dtsi
// What this file adds is stock's streaming model for buffers it does not
// own (csi4:1880-2050 is_isr_csi_dma, 720-831 csi_s_buf_addr): one address
// slot (ADDR1, the only slot FCNTSEQ enables), written for the next frame
// at each WDMA frame start, the DMA enable cleared for a frame with no
// buffer; frame end completes the buffer. The PHY timing comes from the
// sensor's link frequency with stock's tables (phy:22-72, settle).
//
// HARD CHECK (exynos2200-csis-raw's): no camera block is read or written
// unless, read right before that very access, NOCL1C, CSIS and ALLCSIS
// read on in their PMU STATUS, CMU_TOP's bus gates to them are not held
// off, and the block's own clocks in CMU_CSIS / CMU_ALLCSIS are not held
// off; DCPHY accesses also need its isolation released and this port's
// power gating off. The power domains belong to exynos2200-cam-power
// (vibeos,cam-power), referenced while bound. In the interrupt handlers a
// refusal disables that interrupt (nothing could clear it).
//
// Not stock (each marked where it happens): the address slots other than
// ADDR1 hold a scratch frame, so a moving frame pointer can only write
// there; PG feedback that does not arrive within stock's 10 ms fails;
// link interrupts are masked after a burst until the next frame start;
// the WDMA common block, the first-open writes and the pattern generator
// are shared by every instance, refcounted here. The C-PHY lane enable is
// v8c:90-108's table, marked "TO DO" there but the same in every Samsung
// CSIS release (notes/research-cphy-pdaf.txt).
//
// DT (one node per receiver; reg = its link, as exynos2200-csis-raw):
//   compatible = "vibeos,exynos2200-csis"; reg = <0x17030000 0x1000>;
//   interrupts = <link SPI>, <WDMA channel SPI>; interrupt-names = "csis", "dma";
//   samsung,pmu-syscon, vibeos,cam-power, vibeos,link, vibeos,wdma,
//   vibeos,phy-setfile ("dphy", "cphy-gn3", "cphy-2la"), vibeos,interleave,
//   optional vibeos,lrte, vibeos,descramble (the stock DT sensor mode's);
//   port@0 { endpoint { remote-endpoint = <&sensor_ep>; data-lanes = <1 2 3 4>; }; };

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>

#include <media/media-device.h>
#include <media/mipi-csi2.h>
#include <media/v4l2-async.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mc.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>

#define CSIS_DRV_NAME		"exynos2200-csis"

static bool tpg;
module_param(tpg, bool, 0644);
MODULE_PARM_DESC(tpg, "stream the WDMA module's test pattern, without the PHY and the sensor");
static bool verbose = true;
module_param(verbose, bool, 0644);
MODULE_PARM_DESC(verbose, "log every register write of the stream setup (default on)");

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
#define L_DBG_INTR_MSK		0x664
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


/* stock's PHY timing from the lane rate (phy:22-72, is-hw-chain.c:1111-1151) */
struct csis_settle {
	u16 hi, lo;	/* Mbps (Msps for C-PHY), descending ranges */
	u8 settle;
};

/* is_csi_settle_table: 643 pairs (80..6500 Mbps) -> 100 ranges; equal to stock's lookup at 0..9000 Mbps: yes */
static const struct csis_settle settle_table_ranges[] = {
	{ 6500, 6450, 37 }, { 6440, 6280, 36 }, { 6270, 6120, 35 }, { 6110, 5950, 34 },
	{ 5940, 5780, 33 }, { 5770, 5610, 32 }, { 5600, 5450, 31 }, { 5440, 5280, 30 },
	{ 5270, 5110, 29 }, { 5100, 4940, 28 }, { 4930, 4780, 27 }, { 4770, 4610, 26 },
	{ 4600, 4440, 25 }, { 4430, 4280, 24 }, { 4270, 4110, 23 }, { 4100, 3940, 22 },
	{ 3930, 3770, 21 }, { 3760, 3610, 20 }, { 3600, 3440, 19 }, { 3430, 3270, 18 },
	{ 3260, 3100, 17 }, { 3090, 2940, 16 }, { 2930, 2770, 15 }, { 2760, 2600, 14 },
	{ 2590, 2430, 13 }, { 2420, 2270, 12 }, { 2260, 2100, 11 }, { 2090, 1930, 10 },
	{ 1920, 1760, 9 }, { 1750, 1600, 8 }, { 1590, 1500, 7 }, { 1490, 1490, 73 },
	{ 1480, 1470, 72 }, { 1460, 1450, 71 }, { 1440, 1430, 70 }, { 1420, 1410, 69 },
	{ 1400, 1390, 68 }, { 1380, 1370, 67 }, { 1360, 1340, 66 }, { 1330, 1320, 65 },
	{ 1310, 1300, 64 }, { 1290, 1280, 63 }, { 1270, 1260, 62 }, { 1250, 1240, 61 },
	{ 1230, 1220, 60 }, { 1210, 1200, 59 }, { 1190, 1180, 58 }, { 1170, 1160, 57 },
	{ 1150, 1140, 56 }, { 1130, 1110, 55 }, { 1100, 1090, 54 }, { 1080, 1070, 53 },
	{ 1060, 1050, 52 }, { 1040, 1030, 51 }, { 1020, 1010, 50 }, { 1000, 990, 49 },
	{ 980, 970, 48 }, { 960, 950, 47 }, { 940, 930, 46 }, { 920, 910, 45 }, { 900, 880, 44 },
	{ 870, 860, 43 }, { 850, 840, 42 }, { 830, 820, 41 }, { 810, 800, 40 }, { 790, 780, 39 },
	{ 770, 760, 38 }, { 750, 740, 37 }, { 730, 720, 36 }, { 710, 700, 35 }, { 690, 670, 34 },
	{ 660, 650, 33 }, { 640, 630, 32 }, { 620, 610, 31 }, { 600, 590, 30 }, { 580, 570, 29 },
	{ 560, 550, 28 }, { 540, 530, 27 }, { 520, 510, 26 }, { 500, 490, 25 }, { 480, 470, 24 },
	{ 460, 440, 23 }, { 430, 420, 22 }, { 410, 400, 21 }, { 390, 380, 20 }, { 370, 360, 19 },
	{ 350, 340, 18 }, { 330, 320, 17 }, { 310, 300, 16 }, { 290, 280, 15 }, { 270, 260, 14 },
	{ 250, 240, 13 }, { 230, 210, 12 }, { 200, 190, 11 }, { 180, 170, 10 }, { 160, 150, 9 },
	{ 140, 130, 8 }, { 120, 110, 7 }, { 100, 90, 6 }, { 80, 80, 5 },
};
/* is_csi_settle_table_cphy: 593 pairs (80..6000 Mbps) -> 2 ranges; equal to stock's lookup at 0..9000 Mbps: yes */
static const struct csis_settle settle_table_cphy_ranges[] = {
	{ 6000, 1000, 7 }, { 990, 80, 8 },
};

/* is_hw_find_settle: ALIGN(rate, 10), above the table the first entry's
 * settle, below it the last one's (kits/tools/settle2c.py checks these
 * ranges against stock's binary search at every rate 0-9000) */
static u32 csis_find_settle(u32 mbps, bool cphy)
{
	const struct csis_settle *t = cphy ? settle_table_cphy_ranges : settle_table_ranges;
	unsigned int i, n = cphy ? ARRAY_SIZE(settle_table_cphy_ranges) :
				   ARRAY_SIZE(settle_table_ranges);
	u32 a = ALIGN(mbps, 10);

	if (a > t[0].hi)
		return t[0].settle;
	for (i = 0; i < n; i++)
		if (a >= t[i].lo && a <= t[i].hi)
			return t[i].settle;
	return t[n - 1].settle;
}

#define PHY_REF_SPEED		1500	/* phy:19 */
#define CPHY_REF_SPEED		500	/* phy:20 */

struct csis_format {
	u32 code;
	u32 fourcc;
	u8 dt;
	u8 bpp;
};

/*
 * WDMA format 6, U10BIT_UNPACK_MSB_ZERO (v8c:292-302): each RAW10 pixel in
 * a 16-bit little endian word, bits 15:10 zero, as V4L2's SXXXX10.
 * Lines 32-byte aligned, as exynos2200-csis-raw. The packed WDMA format
 * waits until a frame shows its layout.
 */
static const struct csis_format csis_formats[] = {
	{ MEDIA_BUS_FMT_SBGGR10_1X10, V4L2_PIX_FMT_SBGGR10, MIPI_CSI2_DT_RAW10, 10 },
	{ MEDIA_BUS_FMT_SGBRG10_1X10, V4L2_PIX_FMT_SGBRG10, MIPI_CSI2_DT_RAW10, 10 },
	{ MEDIA_BUS_FMT_SGRBG10_1X10, V4L2_PIX_FMT_SGRBG10, MIPI_CSI2_DT_RAW10, 10 },
	{ MEDIA_BUS_FMT_SRGGB10_1X10, V4L2_PIX_FMT_SRGGB10, MIPI_CSI2_DT_RAW10, 10 },
};
#define WDMA_FMT_U10_UNPACK	0x6

#define CSIS_MIN_W		64
#define CSIS_MIN_H		64
#define CSIS_MAX_WH		0x3ff8	/* exynos2200-csis-raw's limits; width a multiple of 8 */
#define CSIS_ERR_BURST		64	/* link interrupts between two frame starts */

struct csis_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	dma_addr_t addr;
};

static inline struct csis_buffer *to_csis_buffer(struct vb2_v4l2_buffer *vb)
{
	return container_of(vb, struct csis_buffer, vb);
}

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
	u32 link, wdma, port, lanes, interleave;
	bool lrte, descramble;
	const struct csr_setfile *sf;

	/* per stream (set before the hardware is touched) */
	u32 width, height, fmt, stride, tpg_fps, mbps;
	u32 sf_val[IDX_NR];
	struct csr_isp_ch isp[4];

	int armed;
	bool mod_on, phy_on, req_link_qch, req_dma_qch, common_held;
	unsigned int refused;

	/* V4L2 */
	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct media_pad vpad;
	struct vb2_queue queue;
	struct mutex lock;		/* the video node, and the hardware outside interrupts */
	struct v4l2_async_notifier notifier;
	struct v4l2_subdev *sensor;
	u16 sensor_pad;
	struct v4l2_pix_format pix;
	const struct csis_format *cfmt;
	int irq_link, irq_dma;

	/* the buffers and the per-frame state, under slock (taken in the interrupts) */
	spinlock_t slock;
	struct list_head queued;
	struct csis_buffer *active;	/* being written: latched at the last frame start */
	struct csis_buffer *next;	/* in ADDR1 for the next frame, or NULL: DMA off */
	bool dma_on, streaming, frame_err;
	void *scratch;			/* the other 31 slots (not stock) */
	dma_addr_t scratch_addr;
	size_t scratch_size;
	u32 sequence;

	/* per stream, logged when it stops */
	u32 cnt_fs, cnt_fe, cnt_drop, cnt_lost_fe, cnt_link, burst, err_dma, err_write;
	u32 seen_src0, seen_src1, last_dma_err;
	bool link_dead, dma_dead;	/* an interrupt the hard check refused: turned off */
};

/* shared by every instance: stock's WDMA module users (csi4:2219-2252 csi_s_power,
 * active_cnt), its first resource open (is-resourcemgr.c:1950-1966) */
static DEFINE_MUTEX(csis_glock);
static struct {
	unsigned int bound, users;
	bool first_open_done;
} csis_g;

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

static int csr_refuse(struct csr *c, const char *why, const char *what, u32 v)
{
	c->refused++;
	dev_err_ratelimited(c->dev, "HARD CHECK: %s refused: %s (%08x)\n", why, what, v);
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
	}
	return 0;
}

static int csr_rd(struct csr *c, int b, u32 off, u32 *v)
{
	int ret = csr_may(c, b, off, "read");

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

	ret = csr_may(c, b, off, "write");
	if (ret)
		return ret;
	old = readl(r);
	new = (old & ~mask) | (val & mask);
	writel(new, r);
	if (quiet || !verbose)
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
	ret = csr_may(c, b, off, "clear");
	if (!ret)
		writel(*v, c->m[b].va + off);
	return ret;
}

/* PMU writes: regmap_update_bits as stock's PHY driver (mphy:116-137) */
static int csr_pmu_upd(struct csr *c, u32 off, u32 mask, u32 val, const char *name,
		       const char *src)
{
	u32 old = csr_pmu_rd(c, off);
	int ret = regmap_update_bits(c->pmu, off, mask, val);

	dev_info(c->dev, "W PMU+%04x %s: %08x -> [%08x] %08x, read back %08x (%s)%s\n", off, name,
		 old, mask, val, csr_pmu_rd(c, off), src, ret ? " FAILED" : "");
	return ret;
}

/* mphy:98-111 wait_feedback_bit: 1000 x udelay(10) */
static int csr_pg_wait(struct csr *c, u32 off, u32 bit, bool exp, const char *src)
{
	unsigned int i;
	u32 v = 0;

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
static int csr_phy_on(struct csr *c)
{
	u32 pg = PMU_PG(c->port), base = 0x1300 + 0x800 * c->port, v;
	unsigned int i, p, l;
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
	if (ret)
		return ret;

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
 * (CLOCK_REQ is only written when the Q-channel ENABLE reads 0) */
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

static int csis_common_get(struct csr *c);
static int csis_common_put(struct csr *c);
static int csis_hw_stop(struct csr *c, const char *why);

/* ------------------------------------------------------------ stream start and stop */

/* csr_arm of exynos2200-csis-raw with the stream's first buffer in ADDR1 */
static int csis_hw_start(struct csr *c, int mode, dma_addr_t first)
{
	int lk = B_LINK0 + c->link, v, i, ret;
	u32 r, dat;

	if (c->armed)
		return -EBUSY;
	/* open question 9 of the notes: a PDP fed from our link could back-pressure it */
	for (i = 0; i < 4; i++) {
		ret = csr_rd(c, B_SYSREG, S_PDP_EN(i), &r);
		if (ret)
			return ret;
		if (r & BIT(c->link))
			return csr_refuse(c, "arm", "a PDP OTF output enable has our link's bit", r);
	}
	ret = csr_rd(c, B_WDMA, V(0) + V_CTRL, &r);		/* csi4:3480-3485 */
	if (ret)
		return ret;
	if (r & V_DMA_ENABLE)
		return csr_refuse(c, "arm", "WDMA VC0 DMA_ENABLE already set", r);

	c->armed = mode;	/* from here on, csis_hw_stop() undoes what was done */

	/* the sensor's internal clocks, iclk:96-123 (is-device-sensor_v2.c:443-490) */
	ret = csr_qch_req(c, B_CMU_CSIS, 0x3038 + 4 * c->link, &c->req_link_qch, true,
			  "QCH_MIPI_PHY_LINK_WRAP") ?:
	      csr_qch_req(c, B_CMU_ALLCSIS, 0x3044, &c->req_dma_qch, true, "QCH_CSIS_PDP_DMA") ?:
	      csis_common_get(c) ?:
	      csr_link_reset(c);				/* csi4:2192-2217 */
	if (ret)
		goto undo;
	if (mode == ARM_SENSOR) {
		ret = csr_phy_on(c);
		if (ret)
			goto undo;
	}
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
	ret = csr_wr(c, B_WDMA, V(0) + V_ADDR(0), (u32)first, "ADDR1", "v8c:617-628");
	for (i = 1; i < NSLOTS && !ret; i++)	/* not stock: the scratch frame, see the header */
		ret = __csr_wr(c, B_WDMA, V(0) + V_ADDR(i), ~0u, (u32)c->scratch_addr, true, "ADDRn", "");
	ret = ret ?:
	      csr_rd(c, B_WDMA, V(0) + V_FCNTSEQ, &r) ?:
	      csr_wr(c, B_WDMA, V(0) + V_FCNTSEQ, r | BIT(0), "FCNTSEQ |= slot 0", "v8c:622-627") ?:
	      csr_rmw(c, B_WDMA, V(0) + V_CTRL, V_DMA_ENABLE, V_DMA_ENABLE, "DMA_ENABLE",
		      "v8c:725-731");
	if (ret)
		goto undo;
	if (mode == ARM_SENSOR) {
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
	dev_info(c->dev, "started (%s): link %u, port csi%u, WDMA%u VC0, first buffer %pad, stride %u\n",
		 mode == ARM_SENSOR ? "sensor" : "test pattern", c->link, c->port, c->wdma, &first,
		 c->stride);
	return 0;
undo:
	dev_err(c->dev, "stream start failed (%d): undoing\n", ret);
	csis_hw_stop(c, "start failed");
	return ret;
}

/* csi_stream_off, csi4:3075-3221, after the sensor stream-off */
static int csis_hw_stop(struct csr *c, const char *why)
{
	int lk = B_LINK0 + c->link, v, ret, err = 0;
	unsigned long end;
	u32 r = 0;

	if (!c->armed)
		return 0;
	dev_info(c->dev, "stream stop (%s)\n", why);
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
	err |= csr_rmw(c, B_WCMN, M_DMA_CFG(c->wdma), CFG_VOTF_EN_CH0 | CFG_BUSINFO, 0,
		       "VOTF_EN_CH0|BUSINFO", "csi4:3168-3186");
	err |= csr_wr(c, B_SYSREG, S_WDMA_MUX(c->wdma), MUX_DISCONNECTED, "WDMA mux", "csi4:3189-3193");
	err |= csr_wr(c, B_WDMA, C_INT_ENABLE, 0, "INT_ENABLE", "v8c:1266-1281");
	err |= csr_wr(c, lk, L_INT_MSK0, 0, "INT_MSK0", "v8c:430-437");
	err |= csr_wr(c, lk, L_INT_MSK1, 0, "INT_MSK1", "v8c:430-437");
	err |= csr_wr(c, lk, L_DBG_INTR_MSK, 0xff00, "DBG_INTR_MSK", "v8c:437");
	err |= csr_phy_off(c);					/* csi4:3254 */
	err |= csr_qch_req(c, B_CMU_ALLCSIS, 0x3044, &c->req_dma_qch, false, "QCH_CSIS_PDP_DMA");
	err |= csr_qch_req(c, B_CMU_CSIS, 0x3038 + 4 * c->link, &c->req_link_qch, false,
			   "QCH_MIPI_PHY_LINK_WRAP");		/* iclk:136-145 */
	if (c->common_held)				/* csi4:2245-2249 */
		err |= csis_common_put(c);
	c->armed = ARM_NONE;
	dev_info(c->dev, "stopped%s\n", err ? " WITH ERRORS (see above)" : "");
	return err ? -EIO : 0;
}

/* ------------------------------------------------------------ survey and power */

static int csr_survey(struct csr *c)
{
	static const struct { u8 b; u16 off; const char *name; } rd[] = {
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
	return ret;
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


/* ------------------------------------------------------------ shared blocks */

/* csi_s_power's WDMA module reference, csi4:2233-2249: IP processing on for the first
 * user, off for the last (stock counts sensor opens; here streams) */
static int csis_common_get(struct csr *c)
{
	int ret = 0;

	mutex_lock(&csis_glock);
	if (!csis_g.users) {
		c->mod_on = false;
		ret = csr_mod_on(c);
	}
	if (!ret) {
		csis_g.users++;
		c->common_held = true;
	}
	mutex_unlock(&csis_glock);
	return ret;
}

static int csis_common_put(struct csr *c)
{
	int ret = 0;

	mutex_lock(&csis_glock);
	c->common_held = false;
	if (!WARN_ON(!csis_g.users) && !--csis_g.users) {
		c->mod_on = true;	/* whoever turned it on: off with the last user */
		ret = csr_mod_off(c);
	}
	mutex_unlock(&csis_glock);
	return ret;
}

/* the pattern generator, csi_hw_s_dma_common_pattern_enable v8c:811-886 (csi4:2334-2365),
 * as exynos2200-csis-raw's capture */
static int csis_tpg(struct csr *c, bool on)
{
	u32 clk_mhz = 533, vvalid, vblank;

	if (!on)
		return csr_rmw(c, B_WCMN, M_TP_ON, TP_TESTPATTERN, 0, "TESTPATTERN", "v8c:882-886");
	vvalid = c->width * c->height / (clk_mhz * 2);
	vblank = 1000000 / c->tpg_fps > vvalid ? 1000000 / c->tpg_fps - vvalid : 1000;
	return csr_rmw(c, B_WCMN, M_TP_CTRL, GENMASK(23, 0), 0x14 << 16 | 0xff << 8 | 0x28,
		       "VTOHBLANK|HBLANK|HTOVBLANK", "v8c:857-861") ?:
	       csr_rmw(c, B_WCMN, M_TP_SIZE, GENMASK(29, 16) | GENMASK(13, 0),
		       c->height << 16 | c->width / 2, "TP_VSIZE|TP_HSIZE", "v8c:863-866") ?:
	       csr_rmw(c, B_WCMN, M_TP_ON, TP_PPCMODE | TP_VBLANK,
		       TP_PPCMODE | ((vblank * clk_mhz) & TP_VBLANK), "PPCMODE|VBLANK", "v8c:868-871") ?:
	       csr_rmw(c, B_WCMN, M_TP_ON, TP_TESTPATTERN, TP_TESTPATTERN, "TESTPATTERN",
		       "v8c:873-874");
}

/* ------------------------------------------------------------ buffers and interrupts */

/*
 * Under slock. The next frame's buffer into ADDR1 (csi_s_buf_addr, csi4:720-812, slot 0
 * for one buffer a frame), the DMA enable set for it (csi4:3491); with none queued the
 * DMA enable cleared, so that frame is not written (csi4:2033). Both latch at the next
 * WDMA frame start.
 */
static void csis_program_next(struct csr *c)
{
	struct csis_buffer *buf;
	int ret = 0;

	buf = list_first_entry_or_null(&c->queued, struct csis_buffer, list);
	if (buf) {
		ret = __csr_wr(c, B_WDMA, V(0) + V_ADDR(0), ~0u, (u32)buf->addr, true, "ADDR1", "");
		if (!ret && !c->dma_on)
			ret = __csr_wr(c, B_WDMA, V(0) + V_CTRL, V_DMA_ENABLE, V_DMA_ENABLE, true,
				       "DMA_ENABLE", "");
		if (!ret) {
			list_del(&buf->list);
			c->dma_on = true;
			c->next = buf;
			return;
		}
	} else if (c->dma_on) {
		ret = __csr_wr(c, B_WDMA, V(0) + V_CTRL, V_DMA_ENABLE, 0, true, "DMA_ENABLE", "");
		if (!ret)
			c->dma_on = false;
	}
	if (ret)
		c->err_write++;
	c->next = NULL;
}

static void csis_restore_link_irqs(struct csr *c)
{
	int lk = B_LINK0 + c->link;

	if (__csr_wr(c, lk, L_INT_MSK0, ~0u, CSIS_IRQ_MASK0, true, "INT_MSK0", "") ||
	    __csr_wr(c, lk, L_INT_MSK1, ~0u, CSIS_IRQ_MASK1, true, "INT_MSK1", ""))
		c->err_write++;
}

/* csi4:1880-2050: frame end completes the buffer, frame start moves to the next */
static irqreturn_t csis_dma_irq(int irq, void *data)
{
	struct csr *c = data;
	struct csis_buffer *buf;
	u32 src = 0;

	spin_lock(&c->slock);
	if (csr_w1c(c, B_WDMA, C_INT_SRC, &src)) {
		/* refused by the hard check: nothing can clear it */
		disable_irq_nosync(irq);
		c->dma_dead = true;
		spin_unlock(&c->slock);
		return IRQ_HANDLED;
	}
	if (!src) {
		spin_unlock(&c->slock);
		return IRQ_NONE;
	}
	if (src & DMA_ERRORS) {
		c->err_dma++;
		c->last_dma_err = src;
		c->frame_err = true;
	}
	/* an end and the following start in one interrupt: the end first */
	if (src & DMA_FEND(0)) {
		c->cnt_fe++;
		buf = c->active;
		c->active = NULL;
		if (buf) {
			buf->vb.vb2_buf.timestamp = ktime_get_ns();
			buf->vb.sequence = c->sequence;
			buf->vb.field = V4L2_FIELD_NONE;
			vb2_buffer_done(&buf->vb.vb2_buf,
					c->frame_err ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
		}
		c->frame_err = false;
		c->sequence++;
	}
	if (src & DMA_FSTART(0)) {
		c->cnt_fs++;
		if (c->active) {	/* no end for the last frame: back to the queue */
			list_add(&c->active->list, &c->queued);
			c->cnt_lost_fe++;
		}
		c->active = c->next;
		if (!c->active)
			c->cnt_drop++;
		if (c->streaming)
			csis_program_next(c);
		if (c->burst >= CSIS_ERR_BURST)
			csis_restore_link_irqs(c);
		c->burst = 0;
	}
	spin_unlock(&c->slock);
	return IRQ_HANDLED;
}

/* the link's sources: counted and cleared (frame start/end are taken from the WDMA) */
static irqreturn_t csis_link_irq(int irq, void *data)
{
	struct csr *c = data;
	int lk = B_LINK0 + c->link;
	u32 s0 = 0, s1 = 0, fs = 0, fe = 0;

	spin_lock(&c->slock);
	if (csr_w1c(c, lk, L_INT_SRC0, &s0) || csr_w1c(c, lk, L_INT_SRC1, &s1) ||
	    csr_w1c(c, lk, L_FS_INT_SRC, &fs) || csr_w1c(c, lk, L_FE_INT_SRC, &fe)) {
		disable_irq_nosync(irq);
		c->link_dead = true;
		spin_unlock(&c->slock);
		return IRQ_HANDLED;
	}
	if (!s0 && !s1 && !fs && !fe) {
		spin_unlock(&c->slock);
		return IRQ_NONE;
	}
	c->cnt_link++;
	c->seen_src0 |= s0;
	c->seen_src1 |= s1;
	/* not stock: a source that keeps firing (a FIFO overflow) is masked until the next
	 * frame start, so it cannot starve the CPU */
	if (++c->burst == CSIS_ERR_BURST &&
	    (__csr_wr(c, lk, L_INT_MSK0, ~0u, 0, true, "INT_MSK0", "") ||
	     __csr_wr(c, lk, L_INT_MSK1, ~0u, 0, true, "INT_MSK1", "")))
		c->err_write++;
	spin_unlock(&c->slock);
	return IRQ_HANDLED;
}

/* ------------------------------------------------------------ videobuf2 */

static int csis_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			    unsigned int *nplanes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	struct csr *c = vb2_get_drv_priv(vq);

	if (*nplanes)
		return sizes[0] < c->pix.sizeimage ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = c->pix.sizeimage;
	return 0;
}

static int csis_buf_prepare(struct vb2_buffer *vb)
{
	struct csr *c = vb2_get_drv_priv(vb->vb2_queue);
	dma_addr_t addr = vb2_dma_contig_plane_dma_addr(vb, 0);

	if (vb2_plane_size(vb, 0) < c->pix.sizeimage)
		return -EINVAL;
	if (upper_32_bits(addr + c->pix.sizeimage - 1))	/* 32-bit WDMA addresses */
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, c->pix.sizeimage);
	to_csis_buffer(to_vb2_v4l2_buffer(vb))->addr = addr;
	return 0;
}

static void csis_buf_queue(struct vb2_buffer *vb)
{
	struct csr *c = vb2_get_drv_priv(vb->vb2_queue);
	struct csis_buffer *buf = to_csis_buffer(to_vb2_v4l2_buffer(vb));
	unsigned long flags;

	spin_lock_irqsave(&c->slock, flags);
	list_add_tail(&buf->list, &c->queued);
	/* the DMA was off for want of a buffer: this one takes the next frame */
	if (c->streaming && !c->next)
		csis_program_next(c);
	spin_unlock_irqrestore(&c->slock, flags);
}

static void csis_return_buffers(struct csr *c, enum vb2_buffer_state state)
{
	struct csis_buffer *buf, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&c->slock, flags);
	if (c->active)
		list_add_tail(&c->active->list, &c->queued);
	if (c->next)
		list_add_tail(&c->next->list, &c->queued);
	c->active = NULL;
	c->next = NULL;
	list_for_each_entry_safe(buf, tmp, &c->queued, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&c->slock, flags);
}

static void csis_free_scratch(struct csr *c)
{
	if (c->scratch)
		dma_free_attrs(c->dev, c->scratch_size, c->scratch, c->scratch_addr,
			       DMA_ATTR_NO_KERNEL_MAPPING);
	c->scratch = NULL;
}

/* the stream's link timing from the sensor: phy:22-71 and the settle table */
static int csis_stream_timing(struct csr *c)
{
	struct media_pad *spad = &c->sensor->entity.pads[c->sensor_pad];
	s64 freq;

	if (c->sf->cphy) {
		/*
		 * C-PHY: the rate is symbols a second per trio, the LINK_FREQ control of the
		 * S22's C-PHY sensor drivers (or the pixel rate at 16 bits in 7 symbols). Stock's
		 * rules for it: settle from the C-PHY table, settle_clk_sel from 500 Msps,
		 * no skew delay (phy:22-46); the lane enable is v8c:90-108's table (the same in
		 * every Samsung CSIS release, notes/research-cphy-pdaf.txt).
		 */
		freq = v4l2_get_link_freq(spad, c->cfmt->bpp * 7, 16 * c->lanes);
		if (freq < 0) {
			dev_err(c->dev, "no link frequency from the sensor (%lld)\n", freq);
			return freq;
		}
		c->mbps = div_u64(freq, 1000000);
		c->sf_val[IDX_STL] = csis_find_settle(c->mbps, true);
		c->sf_val[IDX_STL_CLK] = c->mbps >= CPHY_REF_SPEED ? 0 : 1;
		c->sf_val[IDX_SKW_DLY] = 0;	/* phy:45-46: not used */
		c->sf_val[IDX_SKW_CAL] = 1;	/* phy:61-71 */
		return 0;
	}
	freq = v4l2_get_link_freq(spad, c->cfmt->bpp, 2 * c->lanes);
	if (freq < 0) {
		dev_err(c->dev, "no link frequency from the sensor (%lld)\n", freq);
		return freq;
	}
	c->mbps = div_u64(freq * 2, 1000000);	/* D-PHY: two bits a clock */
	c->sf_val[IDX_STL] = csis_find_settle(c->mbps, false);
	c->sf_val[IDX_STL_CLK] = c->mbps >= PHY_REF_SPEED ? 0 : 1;	/* phy:22-37 */
	/* phy:40-59 */
	if (c->mbps >= 4000 && c->mbps <= 6500)
		c->sf_val[IDX_SKW_DLY] = 0;
	else if (c->mbps >= 3000 && c->mbps < 4000)
		c->sf_val[IDX_SKW_DLY] = 1;
	else if (c->mbps >= 2000 && c->mbps < 3000)
		c->sf_val[IDX_SKW_DLY] = 2;
	else if (c->mbps < 2000)
		c->sf_val[IDX_SKW_DLY] = 3;
	else
		c->sf_val[IDX_SKW_DLY] = 0;
	c->sf_val[IDX_SKW_CAL] = 1;	/* phy:61-71: CSIS 5.4 and later */
	return 0;
}

static void csis_stream_layout(struct csr *c)
{
	unsigned int i;

	c->width = c->pix.width;
	c->height = c->pix.height;
	c->fmt = WDMA_FMT_U10_UNPACK;
	c->stride = c->pix.bytesperline;
	/* VC0 the image into ISP channel 0; channels 1-3 VC1-3 with no data type, as stock's
	 * front mode12 (module_imx374.dtsi:195-202) */
	c->isp[0] = (struct csr_isp_ch){ 0, c->cfmt->dt, c->width, c->height, 0 };
	for (i = 1; i < 4; i++)
		c->isp[i] = (struct csr_isp_ch){ i, 0, 0, 0, 0 };
}

/* both interrupts off and their handlers done; one a handler turned off itself is
 * left at the same depth as the other, for the next stream's enable_irq */
static void csis_irqs_off(struct csr *c)
{
	disable_irq(c->irq_link);
	disable_irq(c->irq_dma);
	if (READ_ONCE(c->link_dead))
		enable_irq(c->irq_link);
	if (READ_ONCE(c->dma_dead))
		enable_irq(c->irq_dma);
}

static int csis_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct csr *c = vb2_get_drv_priv(vq);
	struct csis_buffer *first;
	unsigned long flags;
	int ret;

	ret = video_device_pipeline_alloc_start(&c->vdev);
	if (ret)
		goto err_return;
	if (!tpg) {
		ret = csis_stream_timing(c);
		if (ret)
			goto err_pipe;
	}
	csis_stream_layout(c);

	c->scratch_size = PAGE_ALIGN(c->pix.sizeimage);
	c->scratch = dma_alloc_attrs(c->dev, c->scratch_size, &c->scratch_addr, GFP_KERNEL,
				     DMA_ATTR_NO_KERNEL_MAPPING);
	if (!c->scratch || upper_32_bits(c->scratch_addr + c->scratch_size - 1)) {
		ret = -ENOMEM;
		goto err_scratch;
	}

	spin_lock_irqsave(&c->slock, flags);
	c->sequence = 0;
	c->cnt_fs = c->cnt_fe = c->cnt_drop = c->cnt_lost_fe = 0;
	c->cnt_link = c->burst = c->err_dma = c->err_write = 0;
	c->seen_src0 = c->seen_src1 = c->last_dma_err = 0;
	c->link_dead = c->dma_dead = false;
	c->frame_err = false;
	c->active = NULL;
	first = list_first_entry_or_null(&c->queued, struct csis_buffer, list);
	if (first)
		list_del(&first->list);
	c->next = first;
	c->dma_on = !!first;
	spin_unlock_irqrestore(&c->slock, flags);
	if (!first) {
		ret = -EINVAL;
		goto err_scratch;
	}

	dev_info(c->dev, "stream: %ux%u %p4cc, %s%u Mbps, settle %u, settle_clk_sel %u, skew delay %u\n",
		 c->width, c->height, &c->pix.pixelformat, tpg ? "test pattern, " : "",
		 c->mbps, c->sf_val[IDX_STL], c->sf_val[IDX_STL_CLK], c->sf_val[IDX_SKW_DLY]);
	ret = csis_hw_start(c, tpg ? ARM_TPG : ARM_SENSOR, first->addr);
	if (ret)
		goto err_scratch;

	spin_lock_irqsave(&c->slock, flags);
	c->streaming = true;
	spin_unlock_irqrestore(&c->slock, flags);
	enable_irq(c->irq_dma);
	enable_irq(c->irq_link);

	/* stock: the CSIS stream on before the sensor's (is-device-sensor_v2.c) */
	ret = tpg ? csis_tpg(c, true) :
		    v4l2_subdev_enable_streams(c->sensor, c->sensor_pad, BIT(0));
	if (ret) {
		dev_err(c->dev, "%s on failed: %d\n", tpg ? "test pattern" : "sensor stream", ret);
		goto err_hw;
	}
	return 0;

err_hw:
	spin_lock_irqsave(&c->slock, flags);
	c->streaming = false;
	spin_unlock_irqrestore(&c->slock, flags);
	csis_irqs_off(c);
	csis_hw_stop(c, "start failed");
err_scratch:
	csis_free_scratch(c);
err_pipe:
	video_device_pipeline_stop(&c->vdev);
err_return:
	csis_return_buffers(c, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void csis_stop_streaming(struct vb2_queue *vq)
{
	struct csr *c = vb2_get_drv_priv(vq);
	unsigned long flags;

	spin_lock_irqsave(&c->slock, flags);
	c->streaming = false;
	spin_unlock_irqrestore(&c->slock, flags);
	/* stock: the sensor stream off first, then csi_stream_off (csi4:3075-3221) */
	if (tpg)
		csis_tpg(c, false);
	else
		v4l2_subdev_disable_streams(c->sensor, c->sensor_pad, BIT(0));
	csis_irqs_off(c);
	csis_hw_stop(c, "stream off");

	dev_info(c->dev, "stream: %u frames, %u WDMA frame starts, %u ends, %u without a buffer, %u without an end, %u link interrupts (SRC0 %08x SRC1 %08x), %u DMA errors (last %08x), %u failed writes%s\n",
		 c->sequence, c->cnt_fs, c->cnt_fe, c->cnt_drop, c->cnt_lost_fe, c->cnt_link,
		 c->seen_src0, c->seen_src1, c->err_dma, c->last_dma_err, c->err_write,
		 c->link_dead || c->dma_dead ? ", AN INTERRUPT WAS REFUSED BY THE HARD CHECK" : "");
	csis_return_buffers(c, VB2_BUF_STATE_ERROR);
	csis_free_scratch(c);
	video_device_pipeline_stop(&c->vdev);
}

static const struct vb2_ops csis_vb2_ops = {
	.queue_setup		= csis_queue_setup,
	.buf_prepare		= csis_buf_prepare,
	.buf_queue		= csis_buf_queue,
	.start_streaming	= csis_start_streaming,
	.stop_streaming		= csis_stop_streaming,
};

/* ------------------------------------------------------------ video node */

static const struct csis_format *csis_find_code(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(csis_formats); i++)
		if (csis_formats[i].code == code)
			return &csis_formats[i];
	return NULL;
}

static const struct csis_format *csis_find_fourcc(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(csis_formats); i++)
		if (csis_formats[i].fourcc == fourcc)
			return &csis_formats[i];
	return NULL;
}

/* the width a multiple of 8 and the stride 32-byte aligned, as exynos2200-csis-raw
 * (v8c:292-302, is-hw-common-dma.c:772-790) */
static void csis_fill_pix(struct v4l2_pix_format *pix, const struct csis_format *fmt)
{
	pix->width = clamp_t(u32, round_down(pix->width, 8), CSIS_MIN_W, CSIS_MAX_WH);
	pix->height = clamp_t(u32, pix->height, CSIS_MIN_H, CSIS_MAX_WH);
	pix->pixelformat = fmt->fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = ALIGN(pix->width * 2, 32);
	pix->sizeimage = pix->bytesperline * pix->height;
	pix->colorspace = V4L2_COLORSPACE_RAW;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	pix->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int csis_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, CSIS_DRV_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Exynos2200 CSIS", sizeof(cap->card));
	return 0;
}

static int csis_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	unsigned int i, n = 0;

	for (i = 0; i < ARRAY_SIZE(csis_formats); i++) {
		if (f->mbus_code && csis_formats[i].code != f->mbus_code)
			continue;
		if (n++ == f->index) {
			f->pixelformat = csis_formats[i].fourcc;
			return 0;
		}
	}
	return -EINVAL;
}

static int csis_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct csr *c = video_drvdata(file);

	f->fmt.pix = c->pix;
	return 0;
}

static int csis_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	const struct csis_format *fmt = csis_find_fourcc(f->fmt.pix.pixelformat);

	csis_fill_pix(&f->fmt.pix, fmt ?: &csis_formats[0]);
	return 0;
}

static int csis_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct csr *c = video_drvdata(file);

	if (vb2_is_busy(&c->queue))
		return -EBUSY;
	csis_try_fmt(file, fh, f);
	c->pix = f->fmt.pix;
	c->cfmt = csis_find_fourcc(c->pix.pixelformat);
	return 0;
}

static int csis_enum_framesizes(struct file *file, void *fh, struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index || !csis_find_fourcc(fsize->pixel_format))
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = CSIS_MIN_W;
	fsize->stepwise.max_width = CSIS_MAX_WH;
	fsize->stepwise.step_width = 8;
	fsize->stepwise.min_height = CSIS_MIN_H;
	fsize->stepwise.max_height = CSIS_MAX_WH;
	fsize->stepwise.step_height = 1;
	return 0;
}

/* cacheable MMAP buffers on request: libcamera's software ISP reads every frame on
 * the CPU (as exynos9810-csis) */
static int csis_reqbufs(struct file *file, void *fh, struct v4l2_requestbuffers *p)
{
	if (p->memory == V4L2_MEMORY_MMAP)
		p->flags |= V4L2_MEMORY_FLAG_NON_COHERENT;
	return vb2_ioctl_reqbufs(file, fh, p);
}

static int csis_create_bufs(struct file *file, void *fh, struct v4l2_create_buffers *p)
{
	if (p->memory == V4L2_MEMORY_MMAP)
		p->flags |= V4L2_MEMORY_FLAG_NON_COHERENT;
	return vb2_ioctl_create_bufs(file, fh, p);
}

static const struct v4l2_ioctl_ops csis_ioctl_ops = {
	.vidioc_querycap		= csis_querycap,
	.vidioc_enum_fmt_vid_cap	= csis_enum_fmt,
	.vidioc_g_fmt_vid_cap		= csis_g_fmt,
	.vidioc_s_fmt_vid_cap		= csis_s_fmt,
	.vidioc_try_fmt_vid_cap		= csis_try_fmt,
	.vidioc_enum_framesizes		= csis_enum_framesizes,
	.vidioc_reqbufs			= csis_reqbufs,
	.vidioc_create_bufs		= csis_create_bufs,
	.vidioc_prepare_buf		= vb2_ioctl_prepare_buf,
	.vidioc_querybuf		= vb2_ioctl_querybuf,
	.vidioc_qbuf			= vb2_ioctl_qbuf,
	.vidioc_dqbuf			= vb2_ioctl_dqbuf,
	.vidioc_expbuf			= vb2_ioctl_expbuf,
	.vidioc_streamon		= vb2_ioctl_streamon,
	.vidioc_streamoff		= vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations csis_fops = {
	.owner		= THIS_MODULE,
	.open		= v4l2_fh_open,
	.release	= vb2_fop_release,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= vb2_fop_mmap,
	.poll		= vb2_fop_poll,
};

static int csis_link_validate(struct media_link *link)
{
	struct csr *c = container_of(link->sink->entity, struct csr, vdev.entity);
	struct v4l2_subdev_format sfmt = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.pad = link->source->index,
	};
	const struct csis_format *fmt;
	int ret;

	ret = v4l2_subdev_call_state_active(c->sensor, pad, get_fmt, &sfmt);
	if (ret)
		return ret;
	fmt = csis_find_code(sfmt.format.code);
	if (!fmt || fmt != c->cfmt || sfmt.format.width != c->pix.width ||
	    sfmt.format.height != c->pix.height) {
		dev_dbg(c->dev, "sensor %ux%u %04x, video node %ux%u %p4cc\n",
			sfmt.format.width, sfmt.format.height, sfmt.format.code,
			c->pix.width, c->pix.height, &c->pix.pixelformat);
		return -EPIPE;
	}
	return 0;
}

static const struct media_entity_operations csis_entity_ops = {
	.link_validate = csis_link_validate,
};

/* ------------------------------------------------------------ sensor binding */

static int csis_notify_bound(struct v4l2_async_notifier *n, struct v4l2_subdev *sd,
			     struct v4l2_async_connection *asc)
{
	struct csr *c = container_of(n, struct csr, notifier);
	int pad;

	pad = media_entity_get_fwnode_pad(&sd->entity, asc->match.fwnode, MEDIA_PAD_FL_SOURCE);
	if (pad < 0)
		return pad;
	c->sensor = sd;
	c->sensor_pad = pad;
	return media_create_pad_link(&sd->entity, pad, &c->vdev.entity, 0,
				     MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
}

static int csis_notify_complete(struct v4l2_async_notifier *n)
{
	struct csr *c = container_of(n, struct csr, notifier);
	int ret;

	ret = v4l2_device_register_subdev_nodes(&c->v4l2_dev);
	if (ret)
		return ret;
	return media_device_register(&c->mdev);
}

static const struct v4l2_async_notifier_operations csis_notify_ops = {
	.bound		= csis_notify_bound,
	.complete	= csis_notify_complete,
};

static int csis_parse_endpoint(struct csr *c)
{
	struct v4l2_fwnode_endpoint vep = {
		.bus_type = c->sf->cphy ? V4L2_MBUS_CSI2_CPHY : V4L2_MBUS_CSI2_DPHY,
	};
	struct v4l2_async_connection *asc;
	struct fwnode_handle *ep;
	int ret;

	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(c->dev), 0, 0, FWNODE_GRAPH_ENDPOINT_NEXT);
	if (!ep)
		return dev_err_probe(c->dev, -ENODEV, "no endpoint\n");
	ret = v4l2_fwnode_endpoint_parse(ep, &vep);
	if (ret) {
		fwnode_handle_put(ep);
		return dev_err_probe(c->dev, ret, "bad endpoint\n");
	}
	c->lanes = vep.bus.mipi_csi2.num_data_lanes;
	if (!c->lanes || c->lanes > (c->sf->cphy ? 3 : 4)) {
		fwnode_handle_put(ep);
		return dev_err_probe(c->dev, -EINVAL, "%u data lanes\n", c->lanes);
	}
	asc = v4l2_async_nf_add_fwnode_remote(&c->notifier, ep, struct v4l2_async_connection);
	fwnode_handle_put(ep);
	return PTR_ERR_OR_ZERO(asc);
}

/* ------------------------------------------------------------ probe */

static int csis_of(struct csr *c)
{
	struct device_node *np = c->dev->of_node;
	const char *sfname;
	unsigned int i;

	if (of_property_read_u32(np, "vibeos,link", &c->link) || c->link > 3 ||
	    of_property_read_u32(np, "vibeos,wdma", &c->wdma) || c->wdma > 3 ||
	    of_property_read_string(np, "vibeos,phy-setfile", &sfname) ||
	    of_property_read_u32(np, "vibeos,interleave", &c->interleave) || c->interleave > 3)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(csr_setfiles); i++)
		if (!strcmp(sfname, csr_setfiles[i].name))
			c->sf = &csr_setfiles[i];
	if (!c->sf)
		return -EINVAL;
	c->port = c->link;	/* CSISn <- port csin (live DT phys, dt:7452/14380/3394/27059) */
	c->lrte = of_property_read_bool(np, "vibeos,lrte");
	c->descramble = of_property_read_bool(np, "vibeos,descramble");
	c->tpg_fps = 30;
	return 0;
}

static int csis_register_video(struct csr *c)
{
	struct video_device *vdev = &c->vdev;
	struct vb2_queue *q = &c->queue;
	int ret;

	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = c;
	q->buf_struct_size = sizeof(struct csis_buffer);
	q->ops = &csis_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &c->lock;
	q->min_queued_buffers = 1;
	q->dev = c->dev;
	q->allow_cache_hints = 1;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	c->vpad.flags = MEDIA_PAD_FL_SINK | MEDIA_PAD_FL_MUST_CONNECT;
	vdev->entity.ops = &csis_entity_ops;
	ret = media_entity_pads_init(&vdev->entity, 1, &c->vpad);
	if (ret)
		return ret;

	snprintf(vdev->name, sizeof(vdev->name), "exynos2200-csis%u", c->link);
	vdev->fops = &csis_fops;
	vdev->ioctl_ops = &csis_ioctl_ops;
	vdev->v4l2_dev = &c->v4l2_dev;
	vdev->queue = q;
	vdev->lock = &c->lock;
	vdev->release = video_device_release_empty;
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING | V4L2_CAP_IO_MC;
	video_set_drvdata(vdev, c);
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		media_entity_cleanup(&vdev->entity);
	return ret;
}

static int csis_first_open(struct csr *c)
{
	unsigned int i;
	int ret = 0;

	mutex_lock(&csis_glock);
	if (!csis_g.first_open_done) {
		/* once after the power-on: stock's first resource open (is-resourcemgr.c:1950-1966) */
		for (i = 0; i < NLINKS && !ret; i++)
			ret = csr_rmw(c, B_LINK0 + i, L_CMN_CTRL, CMN_QCHANNEL_EN, CMN_QCHANNEL_EN,
				      "QCHANNEL_EN", "chain:1470-1490");
		for (i = 0; i < 5 && !ret; i++)
			ret = csr_wr(c, B_SYSREG, S_WDMA_MUX(i), MUX_DISCONNECTED, "WDMAn mux",
				     "dma:105-118");
		csis_g.first_open_done = !ret;
	}
	if (!ret)
		csis_g.bound++;
	mutex_unlock(&csis_glock);
	return ret;
}

static void csis_last_close(struct csr *c)
{
	unsigned int i;
	u32 v;

	mutex_lock(&csis_glock);
	if (!WARN_ON(!csis_g.bound) && !--csis_g.bound) {
		/* before ALLCSIS can go off: every link CSI_EN 0, QCHANNEL_EN 1 */
		for (i = 0; i < NLINKS; i++) {
			if (csr_rd(c, B_LINK0 + i, L_CMN_CTRL, &v))
				continue;
			dev_info(c->dev, "%s CMN_CTRL %08x%s\n", csr_link_names[i], v,
				 (v & CMN_CSI_EN) || !(v & CMN_QCHANNEL_EN) ?
				 " NOT READY FOR POWER-OFF" : "");
		}
		csis_g.first_open_done = false;	/* the domains may be power-cycled now */
	}
	mutex_unlock(&csis_glock);
}

static int csis_probe(struct platform_device *pdev)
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
	spin_lock_init(&c->slock);
	INIT_LIST_HEAD(&c->queued);
	ret = csis_of(c);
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
		/* shared with exynos2200-cam-power, the clock driver and the other links */
		c->m[i].va = devm_ioremap(dev, c->m[i].base, c->m[i].size);
		if (!c->m[i].va)
			return -ENOMEM;
	}

	c->irq_link = platform_get_irq_byname(pdev, "csis");
	if (c->irq_link < 0)
		return c->irq_link;
	c->irq_dma = platform_get_irq_byname(pdev, "dma");
	if (c->irq_dma < 0)
		return c->irq_dma;
	/* only while streaming */
	ret = devm_request_irq(dev, c->irq_link, csis_link_irq, IRQF_NO_AUTOEN, dev_name(dev), c) ?:
	      devm_request_irq(dev, c->irq_dma, csis_dma_irq, IRQF_NO_AUTOEN, dev_name(dev), c);
	if (ret)
		return ret;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));	/* is-core.c:1352 */
	if (ret)
		return ret;

	ret = csr_get_power(c);
	if (ret)
		return ret;
	v = csr_pmu_rd(c, PMU_NOCL1C_STATUS) & csr_pmu_rd(c, PMU_CSIS_STATUS) &
	    csr_pmu_rd(c, PMU_ALLCSIS_STATUS);
	if (!(v & PMU_PD_ON)) {
		ret = dev_err_probe(dev, -ENODEV, "NOCL1C/CSIS/ALLCSIS not all on: nothing touched\n");
		goto put;
	}
	ret = csr_survey(c);
	if (ret) {
		dev_err(dev, "survey refused (%d): nothing written\n", ret);
		goto put;
	}
	ret = csis_first_open(c);
	if (ret) {
		dev_err(dev, "first-open writes refused (%d)\n", ret);
		goto put;
	}

	c->pix.width = 1824;
	c->pix.height = 1368;
	c->cfmt = &csis_formats[0];
	csis_fill_pix(&c->pix, c->cfmt);

	c->mdev.dev = dev;
	strscpy(c->mdev.model, "Exynos2200 CSIS", sizeof(c->mdev.model));
	media_device_init(&c->mdev);
	c->v4l2_dev.mdev = &c->mdev;
	ret = v4l2_device_register(dev, &c->v4l2_dev);
	if (ret)
		goto err_mdev;
	ret = csis_register_video(c);
	if (ret)
		goto err_v4l2;
	v4l2_async_nf_init(&c->notifier, &c->v4l2_dev);
	c->notifier.ops = &csis_notify_ops;
	ret = csis_parse_endpoint(c);
	if (ret)
		goto err_nf;
	ret = v4l2_async_nf_register(&c->notifier);
	if (ret)
		goto err_nf;
	platform_set_drvdata(pdev, c);
	dev_info(dev, "CSIS%u (port csi%u, %s, %u lanes, interleave %u%s%s) -> WDMA%u, %s\n",
		 c->link, c->port, c->sf->name, c->lanes, c->interleave, c->lrte ? ", LRTE" : "",
		 c->descramble ? ", descramble" : "", c->wdma, video_device_node_name(&c->vdev));
	return 0;

err_nf:
	v4l2_async_nf_cleanup(&c->notifier);
	video_unregister_device(&c->vdev);
	media_entity_cleanup(&c->vdev.entity);
err_v4l2:
	v4l2_device_unregister(&c->v4l2_dev);
err_mdev:
	media_device_cleanup(&c->mdev);
	csis_last_close(c);
put:
	csr_put_power(c);
	return ret;
}

static void csis_remove(struct platform_device *pdev)
{
	struct csr *c = platform_get_drvdata(pdev);

	media_device_unregister(&c->mdev);
	v4l2_async_nf_unregister(&c->notifier);
	v4l2_async_nf_cleanup(&c->notifier);
	video_unregister_device(&c->vdev);
	media_entity_cleanup(&c->vdev.entity);
	v4l2_device_unregister(&c->v4l2_dev);
	media_device_cleanup(&c->mdev);
	mutex_lock(&c->lock);
	csis_hw_stop(c, "unbind");	/* nothing, unless a stream was left on */
	mutex_unlock(&c->lock);
	csis_last_close(c);
	csr_put_power(c);
}

static const struct of_device_id csis_of_match[] = {
	{ .compatible = "vibeos,exynos2200-csis" },
	{ }
};
MODULE_DEVICE_TABLE(of, csis_of_match);

static struct platform_driver csis_driver = {
	.probe = csis_probe,
	.remove = csis_remove,
	.driver = {
		.name = CSIS_DRV_NAME,
		.of_match_table = csis_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(csis_driver);

MODULE_DESCRIPTION("Samsung Exynos2200 MIPI CSI-2 receiver and raw capture");
MODULE_LICENSE("GPL");
