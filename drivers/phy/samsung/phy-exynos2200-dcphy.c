// SPDX-License-Identifier: GPL-2.0
//
// Exynos 2200 (s5e9925) DCPHY: the camera MIPI D-PHY/C-PHY block the CSIS receivers share
// (0x170f0000-0x170fffff; port csiN at 0x170f1300 + 0x800 * N: its clock lane block SC, its
// data lane blocks at +0x100 * (lane + 1); the bias/PLL block at 0x170f1000, shared by the
// ports), as a generic PHY provider. The code is exynos2200-csis's (b2bcf9f28), moved here
// unchanged: every register value, order, delay and poll is Samsung's, cited line by line
// from its GPL s5e9925 kernel (LineageOS android_kernel_samsung_s5e9925 aa11d13):
//   phy   drivers/media/platform/exynos/camera/csi/is-hw-phy.c (the PHY setfile, the rate rules)
//   mphy  .../camera/hardware/phy-exynos-mipi.c (PHY power gating, defaults)
//   chain .../ischain/is-v10_1_0/is-hw-chain.c
//   settle .../include/is-hw-settle-4nm-lpe.h (via chain:1111-1151)
//   ra    drivers/soc/samsung/cal-if/ra.c
//   sfr   drivers/soc/samsung/cal-if/s5e9925/cmucal/cmucal-sfr.c
//   soc   arch/arm64/boot/dts/exynos/s5e9925.dts
//   r0s   .../camera/vendor/mcd/rsv/s5e9925-r0s_camera.dtsi
//
// #phy-cells = <2>: <port setfile>
//   port     0-3: DCPHY port csi0-csi3 (CSISn takes port csin)
//   setfile  0 "dphy"      soc:15839-15878 dphy-setfile@00 (front, tele): D-PHY, 1-4 lanes
//            1 "cphy-gn3"  r0s:1565-1600 cphy-gn3-setfile (main): C-PHY, 1-3 trios
//            2 "cphy-2la"  r0s:1602-1637 cphy-2la-setfile (ultrawide): C-PHY, 1-3 trios
//
// The ops, in this order only (anything else is refused with -EINVAL):
//   phy_power_on   stock's phy_power_on (mphy:252-261, 121-137, 363-470): the port's power
//                  gating released, its registers zeroed; the shared bias/PLL zeroed only
//                  when no other port of the block is powered (mphy:531-536)
//   phy_configure  union phy_configure_opts .mipi_dphy: .hs_clk_rate in Hz (the D-PHY bit
//                  rate a lane, or the C-PHY symbol rate a trio) and .lanes; stock's rules
//                  (phy:22-72, the settle tables) give settle, settle_clk_sel, skew delay and
//                  skew calibration, then csi_hw_s_phy_set (phy:156-200). Its first access,
//                  the CSIS_VERSION read (phy:166), is the link's: the receiver makes it
//                  right before phy_configure. One configure a power-on.
//   phy_power_off  stock's phy_power_off (mphy:938-948, 116-133, 273): the port gated
// One setfile a port at a time: a powered port refuses another setfile's power_on (-EBUSY).
// The ops of all ports run one at a time (the bias/PLL and MIPI_PHY_CON are shared). The
// link's side (ENABLE_DAT, LANE_NUMBER, PHY_SEL) stays in the receiver.
//
// HARD CHECK (exynos2200-csis's, unchanged): no DCPHY or SYSREG_CSIS register is read or
// written unless, read right before that very access, NOCL1C, CSIS and ALLCSIS read on in
// their PMU STATUS, CMU_TOP's bus gates to them are not held off, and the block's own clocks
// in CMU_CSIS are not held off; DCPHY accesses also need its isolation released (PMU
// MIPI_DCPHY_CONFIGURATION) and this port's power gating off. The power domains belong to
// exynos2200-cam-power (vibeos,cam-power), referenced while bound, as the receiver does.
//
// Not stock (as in exynos2200-csis): PG feedback that does not arrive within stock's 10 ms
// fails; a port not found gated is gated first (stock's probe gates every port at boot).
// Not as in exynos2200-csis, where the receiver ran these functions itself: a power_on that
// fails gates the port again before it returns (phy-core counts only a power_on that
// succeeded, so no later power_off could reach it); a power_off whose gating fails is
// logged, the port stays counted as powered, and the call returns 0 (phy-core would keep
// the PHY counted on, and the next stream's power_on would not reach csr_phy_on).
//
// DT:
//   dcphy: phy@170f0000 {
//           compatible = "vibeos,exynos2200-dcphy"; reg = <0x170f0000 0x10000>;
//           samsung,pmu-syscon = <&pmu_system_controller>; vibeos,cam-power = <&cam_power>;
//           #phy-cells = <2>;
//   };
//   in the receiver: phys = <&dcphy 0 0>; phy-names = "csis";

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

static bool verbose = true;
module_param(verbose, bool, 0644);
MODULE_PARM_DESC(verbose, "log every register write (default on)");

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

/* SYSREG_CSIS (chain:40-110; mphy:180-207; soc:15586-15590, 15787-15830) */
#define S_PHY_CON		0x500	/* MIPI_PHY_CON: bit n = MIPI_RESETN_DCPHY_Sn, 1 = released */

#define DCPHY_PORTS		4

enum csr_blk { B_DCPHY, B_SYSREG, B_CMU_CSIS, B_TOP, B_NR };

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

struct csr_map {
	const char *name;
	phys_addr_t base;
	u32 size;
	void __iomem *va;	/* only through csr_rd/csr_wr* */
};

/* stock's addresses (soc:15474-15830, sfr:19/53/7), as exynos2200-csis mapped them */
static const struct csr_map dcphy_blocks[B_NR] = {
	[B_DCPHY]	= { "DCPHY", 0x170f0000, 0x10000 },
	[B_SYSREG]	= { "SYSREG_CSIS", 0x17020000, 0x1000 },
	[B_CMU_CSIS]	= { "CMU_CSIS", 0x17000000, 0x4000 },
	[B_TOP]		= { "CMU_TOP", 0x1a320000, 0x3000 },
};

enum { PS_OFF, PS_ON, PS_CONFIGURED };

struct dcphy;

/* one port ("c" in the code moved from exynos2200-csis, as it was there) */
struct dcphy_port {
	struct dcphy *d;
	struct device *dev;		/* the provider's */
	struct regmap *pmu;
	struct csr_map *m;		/* the provider's blocks */
	u32 port;
	int state;			/* PS_OFF -> PS_ON -> PS_CONFIGURED -> PS_OFF */
	bool phy_on;			/* from csr_phy_on until a csr_phy_off that succeeds */
	const struct csr_setfile *sf;	/* the powered PHY's */
	u32 lanes, mbps;		/* from phy_configure */
	u32 sf_val[IDX_NR];
	unsigned int refused;
};

/* one PHY: a port with a setfile (the two cells) */
struct dcphy_phy {
	struct dcphy_port *port;
	const struct csr_setfile *sf;
	struct phy *phy;
};

struct dcphy {
	struct device *dev;
	struct regmap *pmu;
	struct device *power;		/* exynos2200-cam-power, referenced while bound */
	struct module *power_owner;
	struct device_link *power_link;
	struct csr_map m[B_NR];
	struct mutex lock;		/* every op: the bias/PLL and MIPI_PHY_CON are shared */
	struct dcphy_port port[DCPHY_PORTS];
	struct dcphy_phy phys[DCPHY_PORTS][ARRAY_SIZE(csr_setfiles)];
};

/* ------------------------------------------------------------ the hard check */

static u32 csr_pmu_rd(struct dcphy_port *c, u32 off)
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
static unsigned int csr_clks(int b, struct csr_clk *o)
{
	unsigned int n = 0;

	switch (b) {
	case B_DCPHY:
		o[n++] = (struct csr_clk){ B_CMU_CSIS, 0x2058, false, "RSTNSYNC_CLK_CSIS_DCPHY" };
		break;
	case B_SYSREG:
		o[n++] = (struct csr_clk){ B_CMU_CSIS, 0x2074, false, "SYSREG_CSIS_PCLK" };
		o[n++] = (struct csr_clk){ B_CMU_CSIS, 0x3060, true, "QCH_SYSREG_CSIS" };	/* sfr:3346 */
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

static int csr_refuse(struct dcphy_port *c, const char *why, const char *what, u32 v)
{
	c->refused++;
	dev_err_ratelimited(c->dev, "HARD CHECK: %s refused: %s (%08x)\n", why, what, v);
	return -EIO;
}

static int csr_may(struct dcphy_port *c, int b, u32 off, const char *what)
{
	static const struct { u32 off; const char *name; } pds[] = {
		{ PMU_NOCL1C_STATUS, "NOCL1C_STATUS" }, { PMU_CSIS_STATUS, "CSIS_STATUS" },
		{ PMU_ALLCSIS_STATUS, "ALLCSIS_STATUS" },
	};
	struct csr_clk clk[2];
	char why[48];
	unsigned int i, n;
	u32 v;

	/* only the DCPHY and SYSREG_CSIS go through here (CMU_CSIS and CMU_TOP are read
	 * below, for the check itself, as exynos2200-csis reads them) */
	if (WARN_ON((b != B_DCPHY && b != B_SYSREG) || off + 4 > c->m[b].size))
		return -EINVAL;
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
	n = csr_clks(b, clk);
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

static int csr_rd(struct dcphy_port *c, int b, u32 off, u32 *v)
{
	int ret = csr_may(c, b, off, "read");

	if (!ret)
		*v = readl(c->m[b].va + off);
	return ret;
}

/* read-modify-write under mask (stock's is_hw_set_field / update_bits / the
 * readl, change, writel of csi_hw_*); mask ~0 with plain: stock's writel
 * of the whole register (is_hw_set_reg), read before only for the log */
static int __csr_wr(struct dcphy_port *c, int b, u32 off, u32 mask, u32 val, bool quiet,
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

/* PMU writes: regmap_update_bits as stock's PHY driver (mphy:116-137) */
static int csr_pmu_upd(struct dcphy_port *c, u32 off, u32 mask, u32 val, const char *name,
		       const char *src)
{
	u32 old = csr_pmu_rd(c, off);
	int ret = regmap_update_bits(c->pmu, off, mask, val);

	dev_info(c->dev, "W PMU+%04x %s: %08x -> [%08x] %08x, read back %08x (%s)%s\n", off, name,
		 old, mask, val, csr_pmu_rd(c, off), src, ret ? " FAILED" : "");
	return ret;
}

/* mphy:98-111 wait_feedback_bit: 1000 x udelay(10) */
static int csr_pg_wait(struct dcphy_port *c, u32 off, u32 bit, bool exp, const char *src)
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

/* stock's active_count (mphy:526-536) without this port: the other ports powered, each
 * counted from its csr_phy_on until a csr_phy_off that succeeds */
static unsigned int csr_ports_on(struct dcphy_port *c)
{
	unsigned int p, n = 0;

	for (p = 0; p < DCPHY_PORTS; p++)
		if (p != c->port && c->d->port[p].phy_on)
			n++;
	return n;
}

/* phy_power_on: mphy:252-261 (no LDOs on these nodes), mphy:121-137, 363-470 */
static int csr_phy_on(struct dcphy_port *c)
{
	u32 pg = PMU_PG(c->port), base = 0x1300 + 0x800 * c->port, v;
	unsigned int i, p, l, others;
	int ret;

	/* bias/PLL is shared by the ports: stock zeroes it only for the first one powered
	 * (mphy:531-536), csr_ports_on() below. Every port's gating is logged. */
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

	/* __set_def_cfg_0800_0000_bias_pll, mphy:363-385, for the first port powered only
	 * (mphy:531-536: active_count == 1) */
	others = csr_ports_on(c);
	if (others) {
		dev_info(c->dev, "bias/PLL left as it is: %u other port(s) powered (mphy:531-536)\n",
			 others);
	} else {
		for (i = 0; i < 6 && !ret; i++)
			ret = csr_wr(c, B_DCPHY, 0x1000 + 4 * i, 0, "M_BIAS_CON", "mphy:369-374");
		for (i = 0; i < 10 && !ret; i++)
			ret = csr_wr(c, B_DCPHY, 0x1100 + 4 * i, 0, "M_PLL_CON", "mphy:375-384");
	}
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
static int csr_phy_off(struct dcphy_port *c)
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

/* the PHY timing from the rate (phy:22-71 and the settle table): exynos2200-csis's
 * csis_stream_timing, c->mbps now from phy_configure's hs_clk_rate */
static void csr_phy_timing(struct dcphy_port *c)
{
	if (c->sf->cphy) {
		/*
		 * C-PHY: the rate is symbols a second per trio. Stock's rules for it: settle
		 * from the C-PHY table, settle_clk_sel from 500 Msps, no skew delay (phy:22-46).
		 */
		c->sf_val[IDX_STL] = csis_find_settle(c->mbps, true);
		c->sf_val[IDX_STL_CLK] = c->mbps >= CPHY_REF_SPEED ? 0 : 1;
		c->sf_val[IDX_SKW_DLY] = 0;	/* phy:45-46: not used */
		c->sf_val[IDX_SKW_CAL] = 1;	/* phy:61-71 */
		return;
	}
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
}

/* csi_hw_s_phy_set, phy:156-200 -> set_phy_cfg_dcphy phy:130-155 */
static int csr_phy_set(struct dcphy_port *c)
{
	const struct csr_setfile *sf = c->sf;
	u32 base = 0x1300 + 0x800 * c->port, lanes = c->lanes, v, val;
	unsigned int i, l;
	char src[24];
	int ret;

	/* (the CSIS_VERSION read, phy:166, is the receiver's, right before phy_configure) */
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

/* ------------------------------------------------------------ the generic PHY */

static int dcphy_power_on(struct phy *phy)
{
	struct dcphy_phy *dp = phy_get_drvdata(phy);
	struct dcphy_port *c = dp->port;
	int ret;

	mutex_lock(&c->d->lock);
	if (c->state != PS_OFF) {
		dev_err(c->dev, "csi%u %s: power on refused: the port is on (%s)\n", c->port,
			dp->sf->name, c->sf->name);
		ret = c->sf == dp->sf ? -EINVAL : -EBUSY;
		goto out;
	}
	dev_info(c->dev, "csi%u %s: power on\n", c->port, dp->sf->name);
	c->sf = dp->sf;
	ret = csr_phy_on(c);
	if (ret) {
		/* not as in exynos2200-csis: there the receiver's stop gated it, later */
		dev_err(c->dev, "csi%u: power on failed (%d): gating the port again\n", c->port, ret);
		csr_phy_off(c);
		goto out;
	}
	c->state = PS_ON;
out:
	mutex_unlock(&c->d->lock);
	return ret;
}

static int dcphy_configure(struct phy *phy, union phy_configure_opts *opts)
{
	struct dcphy_phy *dp = phy_get_drvdata(phy);
	struct dcphy_port *c = dp->port;
	struct phy_configure_opts_mipi_dphy *cfg = &opts->mipi_dphy;
	int ret = -EINVAL;

	mutex_lock(&c->d->lock);
	if (c->state != PS_ON || c->sf != dp->sf) {
		dev_err(c->dev, "csi%u %s: configure refused: %s\n", c->port, dp->sf->name,
			c->state == PS_OFF ? "not powered on" :
			c->sf != dp->sf ? "the port is on with another setfile" : "configured already");
		goto out;
	}
	if (!cfg->lanes || cfg->lanes > (c->sf->cphy ? 3 : 4)) {
		dev_err(c->dev, "csi%u %s: configure refused: %u lanes\n", c->port, c->sf->name,
			cfg->lanes);
		goto out;
	}
	c->state = PS_CONFIGURED;
	c->lanes = cfg->lanes;
	c->mbps = div_u64(cfg->hs_clk_rate, 1000000);
	csr_phy_timing(c);
	dev_info(c->dev, "csi%u %s: configure: %u %s, %u %s, settle %u, settle_clk_sel %u, skew delay %u, skew cal %u\n",
		 c->port, c->sf->name, c->lanes, c->sf->cphy ? "trios" : "lanes", c->mbps,
		 c->sf->cphy ? "Msps" : "Mbps", c->sf_val[IDX_STL], c->sf_val[IDX_STL_CLK],
		 c->sf_val[IDX_SKW_DLY], c->sf_val[IDX_SKW_CAL]);
	ret = csr_phy_set(c);
out:
	mutex_unlock(&c->d->lock);
	return ret;
}

static int dcphy_power_off(struct phy *phy)
{
	struct dcphy_phy *dp = phy_get_drvdata(phy);
	struct dcphy_port *c = dp->port;
	int ret;

	mutex_lock(&c->d->lock);
	if (c->state == PS_OFF || c->sf != dp->sf) {
		dev_err(c->dev, "csi%u %s: power off refused: not powered on\n", c->port,
			dp->sf->name);
		mutex_unlock(&c->d->lock);
		return -EINVAL;
	}
	dev_info(c->dev, "csi%u %s: power off\n", c->port, c->sf->name);
	ret = csr_phy_off(c);
	c->state = PS_OFF;
	if (ret)
		dev_err(c->dev, "csi%u: power off failed (%d): the port stays counted as powered\n",
			c->port, ret);
	mutex_unlock(&c->d->lock);
	/* 0 even so: phy-core would keep this PHY counted on, and the next power_on would not
	 * reach csr_phy_on, which exynos2200-csis ran for every stream */
	return 0;
}

static const struct phy_ops dcphy_ops = {
	.power_on	= dcphy_power_on,
	.power_off	= dcphy_power_off,
	.configure	= dcphy_configure,
	.owner		= THIS_MODULE,
};

static struct phy *dcphy_xlate(struct device *dev, const struct of_phandle_args *args)
{
	struct dcphy *d = dev_get_drvdata(dev);

	if (args->args_count != 2 || args->args[0] >= DCPHY_PORTS ||
	    args->args[1] >= ARRAY_SIZE(csr_setfiles))
		return ERR_PTR(-EINVAL);
	return d->phys[args->args[0]][args->args[1]].phy;
}

/* ------------------------------------------------------------ power and probe */

static int csr_get_power(struct dcphy *d)
{
	struct device_node *np = of_parse_phandle(d->dev->of_node, "vibeos,cam-power", 0);
	struct platform_device *pd;

	if (!np)
		return -EINVAL;
	pd = of_find_device_by_node(np);
	of_node_put(np);
	if (!pd)
		return -EPROBE_DEFER;
	d->power = &pd->dev;
	device_lock(d->power);
	if (!d->power->driver || !try_module_get(d->power->driver->owner)) {
		device_unlock(d->power);
		put_device(d->power);
		return dev_err_probe(d->dev, -EPROBE_DEFER, "exynos2200-cam-power not bound\n");
	}
	d->power_owner = d->power->driver->owner;
	device_unlock(d->power);
	/* stateless: deleted here at unbind; the module reference keeps the supplier */
	d->power_link = device_link_add(d->dev, d->power, DL_FLAG_STATELESS);
	if (!d->power_link) {
		module_put(d->power_owner);
		put_device(d->power);
		return -EINVAL;
	}
	return 0;
}

static void csr_put_power(struct dcphy *d)
{
	if (!d->power)
		return;
	device_link_del(d->power_link);
	module_put(d->power_owner);
	put_device(d->power);
	d->power = NULL;
}

static void csr_put_power_action(void *data)
{
	csr_put_power(data);
}

static int dcphy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct resource *res;
	struct dcphy *d;
	unsigned int i, p, s;
	int ret;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->dev = dev;
	ret = devm_mutex_init(dev, &d->lock);
	if (ret)
		return ret;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != dcphy_blocks[B_DCPHY].base ||
	    resource_size(res) != dcphy_blocks[B_DCPHY].size)
		return dev_err_probe(dev, -EINVAL, "reg must be the DCPHY block, %pa size %#x\n",
				     &dcphy_blocks[B_DCPHY].base, dcphy_blocks[B_DCPHY].size);
	d->pmu = syscon_regmap_lookup_by_phandle(dev->of_node, "samsung,pmu-syscon");
	if (IS_ERR(d->pmu))
		return dev_err_probe(dev, PTR_ERR(d->pmu), "no PMU\n");
	for (i = 0; i < B_NR; i++) {
		d->m[i] = dcphy_blocks[i];
		/* shared with exynos2200-cam-power, the clock driver and the receivers */
		d->m[i].va = devm_ioremap(dev, d->m[i].base, d->m[i].size);
		if (!d->m[i].va)
			return -ENOMEM;
	}
	for (p = 0; p < DCPHY_PORTS; p++) {
		d->port[p] = (struct dcphy_port){ .d = d, .dev = dev, .pmu = d->pmu, .m = d->m,
						  .port = p, .state = PS_OFF };
		for (s = 0; s < ARRAY_SIZE(csr_setfiles); s++) {
			struct dcphy_phy *dp = &d->phys[p][s];

			dp->port = &d->port[p];
			dp->sf = &csr_setfiles[s];
			dp->phy = devm_phy_create(dev, NULL, &dcphy_ops);
			if (IS_ERR(dp->phy))
				return dev_err_probe(dev, PTR_ERR(dp->phy), "PHY csi%u %s\n", p,
						     dp->sf->name);
			phy_set_drvdata(dp->phy, dp);
		}
	}

	ret = csr_get_power(d);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, csr_put_power_action, d);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, d);
	provider = devm_of_phy_provider_register(dev, dcphy_xlate);
	if (IS_ERR(provider))
		return dev_err_probe(dev, PTR_ERR(provider), "PHY provider\n");
	dev_info(dev, "DCPHY ports csi0-csi3, setfiles dphy, cphy-gn3, cphy-2la\n");
	return 0;
}

static const struct of_device_id dcphy_of_match[] = {
	{ .compatible = "vibeos,exynos2200-dcphy" },
	{ }
};
MODULE_DEVICE_TABLE(of, dcphy_of_match);

static struct platform_driver dcphy_driver = {
	.probe = dcphy_probe,
	.driver = {
		.name = "exynos2200-dcphy",
		.of_match_table = dcphy_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(dcphy_driver);

MODULE_DESCRIPTION("Samsung Exynos2200 camera MIPI D-PHY/C-PHY (DCPHY)");
MODULE_LICENSE("GPL");
