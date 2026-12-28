// SPDX-License-Identifier: GPL-2.0
//
// Exynos 2200 camera power domains NOCL1C -> CSIS -> ALLCSIS, switched
// exactly as Samsung's stock s5e9925 kernel switches them, so that the
// camera blocks (CSIS links, D/C-PHYs, camif DMA) can later be driven
// without the stock power-domain framework. Modelled on
// exynos2200-aud-power.c. Every step names the stock source it comes from
// (Samsung's GPL kernel, LineageOS android_kernel_samsung_s5e9925); "F:"
// below is drivers/soc/samsung/cal-if/s5e9925/pmucal/flexpmu_cal_local_s5e9925.h
// and "dt:" the live stock device tree of the S22 (SM-S901B):
//
//   exynos-pd/exynos-pd.c:174-210,212-252
//                          exynos_pd_power_on/off() -> cal_pd_control(id, 1/0)
//                          (:195, :234); genpd switches a parent on before
//                          its child and off after it (pd_csis has
//                          parent = pd_nocl1c, pd_allcsis parent = pd_csis,
//                          exynos-pd.c:496-512, dt:3210, dt:3676)
//   cal-if/cal-if.c:223-261 cal_pd_control -> pmucal_local_enable/disable
//   cal-if/pmucal/pmucal_local.c:38   the on sequence
//   pmucal_local.c:46-72   first power-on (CONFIG_PMUCAL_CMU_INIT=y in
//                          s5e9925_defconfig:6208; first_on is set when the
//                          domain was off at exynos-pd probe, exynos-pd.c:462
//                          and pmucal_local.c:251-262): the DTZPC restore SMC
//                          (:55, only with need_smc), then the cmu_init
//                          sequence (:63)
//   pmucal_local.c:157-171 off: save sequence (reads only, :157), DTZPC
//                          save SMC (:161, only with need_smc), the off
//                          sequence (:171)
//   exynos-pd/exynos-pd_el3.c:19-47
//                          the DTZPC save/restore SMC, then the S2MPU
//                          backup/restore HVC with the PD index EL3 returns
//                          in a1
//   exynos-s2mpu.c:348-351,656-692,769-781,1070
//                          the HVCs, only for a PD set in EL2's S2MPU bitmap,
//                          queried once at init
//   cal-if/pmucal/pmucal_rae.c:91-104,106-129,148-186,375-463
//                          WAIT = poll (reg & mask) == value, 200000 x 1 us;
//                          WRITE = read-modify-write under the mask (a plain
//                          write for mask 0xffffffff)
//   F:387-401,494-498      nocl1c_cmu_init, nocl1c_on, nocl1c_off
//   F:611-618,629-634      csis_cmu_init (empty), csis_on, csis_off
//   F:704-723,872-878      allcsis_cmu_init, allcsis_on, allcsis_off
//   F:2706-2712,2740-2744  PD_NOCL1C (2), PD_CSIS (4), PD_ALLCSIS (6)
//   dt:21783-21792         pd_nocl1c@15861a80: cal_id 0xb1380002,
//                          need_smc 0x1a610204, cmu_id 0x1a600000
//   dt:3209-3218           pd_csis@15861f00: cal_id 0xb1380004, no
//                          need_smc, cmu_id 0x17000000
//   dt:3675-3685           pd_allcsis@15862000: cal_id 0xb1380006,
//                          need_smc 0x17010204, cmu_id 0x170e0000
//
// Left out of stock's path, none of them a register write of the domains'
// CMUs or SYSREGs:
//   exynos-pd.c:111-125,154-167: the idle-IP flag (exynos-cpupm.c, a
//     software flag) and the BTS token (only with devfreq-sync-voltage,
//     which none of the three nodes has, dt above).
//   exynos-pd.c:127-152: BCM (CONFIG_EXYNOS_BCM, not set in stock) and
//     ITMON bookkeeping (software).
//   cal-if.c:235-254, the hooks of other drivers, each only while the
//     domain reads on:
//     - SCI (exynos-sci.c:764-812, 1031-1034): for a cal_id in the SCI
//       node's vch_pd_calid (dt:26999: 0xb1380015 DNC, 0xb1380006 ALLCSIS)
//       an ACPM IPC SCI_VCH_SET with the PD index (6) to the APM, at every
//       ALLCSIS power-on. A firmware call: not made here.
//     - BTS (exynos-bts.c:101-122): bts_set() of the BTS blocks with
//       cal-pdid 0xb1380002 (bts_csis0/1/2 0x1b400000/0x1b410000/
//       0x1b420000, bts_cstat 0x1b430000, ...; dt:24460-), QoS settings in
//       NOCL1C at every NOCL1C power-on. Not written here.
//     - BCM_DBG (exynos-bcm_dbg.c:201-301): an ACPM IPC_BCM_DBG_PD for the
//       PDs in its pd-name list (pd_nocl1c, pd_allcsis; dt:6985) so the
//       APM's bus monitors know the domain's state. Not made here (left out
//       by exynos2200-aud-power.c too, for pd_aud of the same list).
//   pmucal_local.c:157, the save sequence: PMUCAL_SAVE_RESTORE and
//     PMUCAL_READ entries (F:404-488 in CMU_NOCL1C/SYSREG_NOCL1C,
//     F:726-866 in CMU_CSIS/CMU_ALLCSIS/SYSREG_CSIS; csis_save F:620-623
//     is empty) are only read at power-off (pmucal_rae.c:248-293) and
//     written back at a later power-on that is not a first one
//     (pmucal_local.c:85). Every power-on here is a first power-on, with
//     cmu_init, so nothing saved is restored.
//
// HARD CHECK: no register of a camera block (CMU_NOCL1C, SYSREG_NOCL1C,
// CMU_CSIS, CMU_ALLCSIS, SYSREG_CSIS) is read or written unless, read just
// before that very access, the PMU STATUS of every domain the block sits in
// reads on (NOCL1C for the NOCL1C blocks; NOCL1C, CSIS and ALLCSIS for the
// CSIS blocks, which stock first touches in allcsis_cmu_init) and CMU_TOP's
// gates of the bus clocks on the way (GATE_CLKCMU_NOCL1C_NOC and _NOC_SM,
// and for the CSIS blocks GATE_CLKCMU_CSIS_NOC) are not held off. The
// block mappings are only dereferenced in cam_blk_rd()/cam_blk_wr(), which
// make that check every time. Before a cmu_init switches the CMU's USER
// muxes to CMU_TOP's (and CMU_ALIVE's) clocks, the gates of those clocks
// must not be held off either. CMU_TOP and CMU_ALIVE (always on, driven by
// the running kernel's clk-exynos2200) are only read, never written. A
// refused access stops the sequence: on the way up the domains switched on
// so far are switched back off with stock's off sequences; on the way down
// the domain (and its parents) are left on.
//
// Not stock: a failure here switches the domains back off and returns an
// error, where stock (pmucal_local.c:120-124,196-204) dumps the stack and
// expires its watchdog; a DTZPC/S2MPU save failing at power-off leaves the
// domain on (stock goes to the same reset path).
//
// The domains are powered on at probe and off at remove, only if all three
// (and CSTAT, which csis_off also switches off) were off at probe. Each
// write is logged with the value before, the value written and the
// read-back, and the stock line it comes from.

#include <linux/arm-smccc.h>
#include <linux/bits.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/sysfs.h>

/* PMU (samsung,pmu-syscon), F:399-400, 615-617, 633-634, 721-722 */
#define PMU_DCPHY_CONFIGURATION		0x0710	/* MIPI_DCPHY_M0S4S4S4S4S2 */
#define PMU_CSTAT_CONFIGURATION		0x1f80
#define PMU_CSTAT_STATUS		0x1f84
#define PMU_PD_ON			BIT(0)

/* CMU_TOP (cmucal-sfr.c:7), read only: gates, cmucal-sfr.c:1300-1312,1341,1379 */
#define TOP_MUX_CLKCMU_NOCL1C_NOC	0x1054	/* cmucal-sfr.c:269, logged only */
#define TOP_GATE_CSIS_DCPHY		0x2084
#define TOP_GATE_CSIS_NOC		0x2088
#define TOP_GATE_CSIS_OIS_MCU		0x208c
#define TOP_GATE_NOCL1C_NOC		0x2158
#define TOP_GATE_NOCL1C_NOC_SM		0x215c
/* CMU_ALIVE (cmucal-sfr.c:15), read only: cmucal-sfr.c:900-901 */
#define ALIVE_GATE_CSIS_RCO		0x2008
#define ALIVE_GATE_CSIS_NOC		0x2168
/* CG_VAL bit 21, MANUAL bit 20 (cmucal-sfr.c:6527-6531,7850-7851,7964-7965) */
#define GATE_MANUAL			BIT(20)
#define GATE_CG_VAL			BIT(21)

/* include/soc/samsung/exynos-smc.h:45, exynos-el3_mon.h:23-26 */
#define SMC_CMD_PREPARE_PD_ONOFF	0x82000410
#define EXYNOS_GET_IN_PD_DOWN		0
#define EXYNOS_WAKEUP_PD_DOWN		1
#define RUNTIME_PM_TZPC_GROUP		2
/* include/soc/samsung/exynos-hvc.h:31-32,45, exynos-s2mpu.h:32-33 */
#define HVC_FID_BACKUP_RESTORE_S2MPU	0xc6000108
#define HVC_FID_GET_S2MPU_PD_BITMAP	0xc6000109
#define HVC_UNK				(~0UL)
#define EXYNOS_PD_S2MPU_BACKUP		0
#define EXYNOS_PD_S2MPU_RESTORE		1

/* pmucal_rae.c:106-129: 200000 x 1 us */
#define PMUCAL_WAIT_US			200000

enum { PD_NOCL1C, PD_CSIS, PD_ALLCSIS, PD_NR };

struct cam_pd {
	const char *name;
	u32 cfg, status;
	u32 tzpc;		/* stock's need_smc; 0: none */
};

static const struct cam_pd cam_pds[PD_NR] = {
	[PD_NOCL1C]  = { "NOCL1C",  0x1a80, 0x1a84, 0x1a610204 },	/* F:399-400, dt:21786 */
	[PD_CSIS]    = { "CSIS",    0x1f00, 0x1f04, 0 },		/* F:616-617, dt:3209-3218 */
	[PD_ALLCSIS] = { "ALLCSIS", 0x2000, 0x2004, 0x17010204 },	/* F:721-722, dt:3679 */
};

/* the camera blocks: written by stock's cmu_init and off sequences */
enum { BLK_CMU_NOCL1C, BLK_SYSREG_NOCL1C, BLK_CMU_CSIS, BLK_CMU_ALLCSIS,
       BLK_SYSREG_CSIS, BLK_NR, BLK_PMU = BLK_NR };

#define NEED_NOCL1C	BIT(PD_NOCL1C)
#define NEED_ALLCSIS	(BIT(PD_NOCL1C) | BIT(PD_CSIS) | BIT(PD_ALLCSIS))

static const struct cam_blk {
	const char *name, *reg_name;
	u32 base, size;
	u32 need;		/* the domains that must read on */
} cam_blks[BLK_NR] = {
	[BLK_CMU_NOCL1C]    = { "CMU_NOCL1C", "cmu-nocl1c", 0x1a600000, 0x2000, NEED_NOCL1C },
	[BLK_SYSREG_NOCL1C] = { "SYSREG_NOCL1C", "sysreg-nocl1c", 0x1a620000, 0x1000, NEED_NOCL1C },
	[BLK_CMU_CSIS]      = { "CMU_CSIS", "cmu-csis", 0x17000000, 0x2000, NEED_ALLCSIS },
	[BLK_CMU_ALLCSIS]   = { "CMU_ALLCSIS", "cmu-allcsis", 0x170e0000, 0x4000, NEED_ALLCSIS },
	[BLK_SYSREG_CSIS]   = { "SYSREG_CSIS", "sysreg-csis", 0x17020000, 0x1000, NEED_ALLCSIS },
};

/* always-on clock controllers, read only */
enum { RO_TOP, RO_ALIVE, RO_NR };
static const struct cam_blk cam_ro[RO_NR] = {
	[RO_TOP]   = { "CMU_TOP", "cmu-top", 0x1a320000, 0x3000, 0 },
	[RO_ALIVE] = { "CMU_ALIVE", "cmu-alive", 0x15800000, 0x3000, 0 },
};

struct cam_gate {
	u8 ro;
	u16 off;
	const char *name;
};

/* the bus clocks to every camera block (CPU -> NOCL1C), cmucal-node.c:2402,3224,3262 */
static const struct cam_gate gates_nocl1c[] = {
	{ RO_TOP, TOP_GATE_NOCL1C_NOC, "GATE_CLKCMU_NOCL1C_NOC" },
	{ RO_TOP, TOP_GATE_NOCL1C_NOC_SM, "GATE_CLKCMU_NOCL1C_NOC_SM" },
};

/* and on to the CSIS blocks, cmucal-node.c:1700-1703,2532,3183 */
static const struct cam_gate gates_csis_bus[] = {
	{ RO_TOP, TOP_GATE_CSIS_NOC, "GATE_CLKCMU_CSIS_NOC" },
};

/*
 * the sources allcsis_cmu_init switches CMU_CSIS's USER muxes to (F:708-712;
 * parents cmucal-node.c:1692-1711, gates :2532-2547, :2783-2784)
 */
static const struct cam_gate gates_csis_init[] = {
	{ RO_TOP, TOP_GATE_CSIS_NOC, "GATE_CLKCMU_CSIS_NOC" },
	{ RO_TOP, TOP_GATE_CSIS_DCPHY, "GATE_CLKCMU_CSIS_DCPHY" },
	{ RO_TOP, TOP_GATE_CSIS_OIS_MCU, "GATE_CLKCMU_CSIS_OIS_MCU" },
	{ RO_ALIVE, ALIVE_GATE_CSIS_RCO, "CLKALIVE_CSIS_RCO" },
	{ RO_ALIVE, ALIVE_GATE_CSIS_NOC, "GATE_CLKALIVE_CSIS_NOC" },
};

enum { OP_WRITE, OP_WAIT };

struct cam_step {
	u8 blk;			/* BLK_* or BLK_PMU */
	u8 op;
	u16 off;
	u32 mask, val;
	const char *name;
	u16 line;		/* F: line */
};

#define W(b, o, m, v, n, l)	{ b, OP_WRITE, o, m, v, n, l }
#define WAIT(o, m, v, n, l)	{ BLK_PMU, OP_WAIT, o, m, v, n, l }

static const struct cam_step nocl1c_on[] = {
	W(BLK_PMU, 0x1a80, BIT(0), BIT(0), "NOCL1C_CONFIGURATION", 399),
	WAIT(0x1a84, BIT(0), BIT(0), "NOCL1C_STATUS", 400),
};

static const struct cam_step nocl1c_cmu_init[] = {
	W(BLK_SYSREG_NOCL1C, 0x0104, 0xffffffff, 0xffffffff, "BUS_COMPONENT_DRCG_EN", 388),
	W(BLK_SYSREG_NOCL1C, 0x010c, 0xffffffff, 0xffffffff, "BUS_COMPONENT_DRCG_EN_1", 389),
	W(BLK_SYSREG_NOCL1C, 0x0110, 0xffffffff, 0xffffffff, "BUS_COMPONENT_DRCG_EN_2", 390),
	W(BLK_SYSREG_NOCL1C, 0x0108, BIT(0), 0, "MEMCLK", 391),
	W(BLK_CMU_NOCL1C, 0x1800, 0x7, 0x2, "CLK_CON_DIV_DIV_CLK_NOCL1C_NOCP", 392),
	W(BLK_CMU_NOCL1C, 0x0600, BIT(4), BIT(4), "PLL_CON0_MUX_CLKCMU_NOCL1C_NOC_USER", 393),
	W(BLK_CMU_NOCL1C, 0x0800, 0xff << 24, 0xf1 << 24, "NOCL1C_CMU_NOCL1C_CONTROLLER_OPTION", 394),
	W(BLK_CMU_NOCL1C, 0x0840, BIT(0), 0, "NOCL1C_HCHGEN_CLKMUX_CMUREF", 395),
};

static const struct cam_step nocl1c_off[] = {
	W(BLK_CMU_NOCL1C, 0x0800, BIT(24), 0, "NOCL1C_CMU_NOCL1C_CONTROLLER_OPTION", 495),
	W(BLK_PMU, 0x1a80, BIT(0), 0, "NOCL1C_CONFIGURATION", 496),
	WAIT(0x1a84, BIT(0), 0, "NOCL1C_STATUS", 497),
};

/* a failed NOCL1C power-on before its DTZPC restore: the PMU switch only */
static const struct cam_step nocl1c_pmu_off[] = {
	W(BLK_PMU, 0x1a80, BIT(0), 0, "NOCL1C_CONFIGURATION", 496),
	WAIT(0x1a84, BIT(0), 0, "NOCL1C_STATUS", 497),
};

static const struct cam_step csis_on[] = {
	W(BLK_PMU, PMU_DCPHY_CONFIGURATION, BIT(0), BIT(0), "MIPI_DCPHY_M0S4S4S4S4S2_CONFIGURATION", 615),
	W(BLK_PMU, 0x1f00, BIT(0), BIT(0), "CSIS_CONFIGURATION", 616),
	WAIT(0x1f04, BIT(0), BIT(0), "CSIS_STATUS", 617),
};

static const struct cam_step csis_off[] = {
	W(BLK_PMU, 0x1f00, BIT(0), 0, "CSIS_CONFIGURATION", 630),
	WAIT(0x1f04, BIT(0), 0, "CSIS_STATUS", 631),
	W(BLK_PMU, PMU_DCPHY_CONFIGURATION, BIT(0), 0, "MIPI_DCPHY_M0S4S4S4S4S2_CONFIGURATION", 632),
	W(BLK_PMU, PMU_CSTAT_CONFIGURATION, BIT(0), 0, "CSTAT_CONFIGURATION", 633),
	WAIT(PMU_CSTAT_STATUS, BIT(0), 0, "CSTAT_STATUS", 634),
};

static const struct cam_step allcsis_on[] = {
	W(BLK_PMU, 0x2000, BIT(0), BIT(0), "ALLCSIS_CONFIGURATION", 721),
	WAIT(0x2004, BIT(0), BIT(0), "ALLCSIS_STATUS", 722),
};

static const struct cam_step allcsis_cmu_init[] = {
	W(BLK_CMU_ALLCSIS, 0x0800, 0xff << 24, 0xf1 << 24, "ALLCSIS_CMU_ALLCSIS_CONTROLLER_OPTION", 705),
	W(BLK_CMU_CSIS, 0x1800, 0x1f, 0x0, "CLK_CON_DIV_DIV_CLK_CSIS_DCPHY", 706),
	W(BLK_CMU_CSIS, 0x1804, 0x1f, 0x1, "CLK_CON_DIV_DIV_CLK_CSIS_NOCP", 707),
	W(BLK_CMU_CSIS, 0x0630, BIT(4), BIT(4), "PLL_CON0_MUX_CLKCMU_CSIS_NOC_USER", 708),
	W(BLK_CMU_CSIS, 0x0620, BIT(4), BIT(4), "PLL_CON0_MUX_CLKCMU_CSIS_DCPHY_USER", 709),
	W(BLK_CMU_CSIS, 0x0640, BIT(4), BIT(4), "PLL_CON0_MUX_CLKCMU_CSIS_OIS_MCU_USER", 710),
	W(BLK_CMU_CSIS, 0x0610, BIT(4), BIT(4), "PLL_CON0_MUX_CLKALIVE_CSIS_RCO_USER", 711),
	W(BLK_CMU_CSIS, 0x0600, BIT(4), BIT(4), "PLL_CON0_MUX_CLKALIVE_CSIS_NOC_USER", 712),
	W(BLK_CMU_CSIS, 0x0800, 0xff << 24, 0xf1 << 24, "CSIS_CMU_CSIS_CONTROLLER_OPTION", 713),
	W(BLK_SYSREG_CSIS, 0x0104, 0xffffffff, 0xffffffff, "BUS_COMPONENT_DRCG_EN", 714),
	W(BLK_SYSREG_CSIS, 0x0400, 0xffffffff, 0xffffffff, "BUS_COMPONENT_DRCG_EN_1", 715),
	W(BLK_SYSREG_CSIS, 0x0108, BIT(0), 0, "MEMCLK", 716),
	W(BLK_CMU_ALLCSIS, 0x3090, 0x7, 0x6, "QCH_CON_OIS_MCU_TOP_QCH", 717),
};

static const struct cam_step allcsis_off[] = {
	W(BLK_CMU_ALLCSIS, 0x3090, 0x7, 0x4, "QCH_CON_OIS_MCU_TOP_QCH", 873),
	W(BLK_CMU_CSIS, 0x0800, BIT(24), 0, "CSIS_CMU_CSIS_CONTROLLER_OPTION", 874),
	W(BLK_CMU_ALLCSIS, 0x0800, BIT(24), 0, "ALLCSIS_CMU_ALLCSIS_CONTROLLER_OPTION", 875),
	W(BLK_PMU, 0x2000, BIT(0), 0, "ALLCSIS_CONFIGURATION", 876),
	WAIT(0x2004, BIT(0), 0, "ALLCSIS_STATUS", 877),
};

static const struct cam_step allcsis_pmu_off[] = {
	W(BLK_PMU, 0x2000, BIT(0), 0, "ALLCSIS_CONFIGURATION", 876),
	WAIT(0x2004, BIT(0), 0, "ALLCSIS_STATUS", 877),
};

#define SEQ(s)	{ s, ARRAY_SIZE(s) }
struct cam_seq {
	const struct cam_step *s;
	unsigned int n;
};

static const struct cam_pd_seqs {
	struct cam_seq on, cmu_init, off, pmu_off;
	const struct cam_gate *init_gates;
	unsigned int n_init_gates;
} cam_pd_seqs[PD_NR] = {
	[PD_NOCL1C] = { SEQ(nocl1c_on), SEQ(nocl1c_cmu_init), SEQ(nocl1c_off),
			SEQ(nocl1c_pmu_off), gates_nocl1c, ARRAY_SIZE(gates_nocl1c) },
	/* csis_cmu_init is empty (F:611-612); csis_off is PMU writes only */
	[PD_CSIS] = { SEQ(csis_on), { NULL, 0 }, SEQ(csis_off), SEQ(csis_off),
		      NULL, 0 },
	[PD_ALLCSIS] = { SEQ(allcsis_on), SEQ(allcsis_cmu_init), SEQ(allcsis_off),
			 SEQ(allcsis_pmu_off), gates_csis_init, ARRAY_SIZE(gates_csis_init) },
};

/*
 * the registers stock's cmu_init and off sequences write, read back after
 * the power-on (each read through the hard check)
 */
static const struct { u8 blk; u16 off; } cam_dump[] = {
	{ BLK_CMU_NOCL1C, 0x0600 }, { BLK_CMU_NOCL1C, 0x0800 },
	{ BLK_CMU_NOCL1C, 0x0840 }, { BLK_CMU_NOCL1C, 0x1800 },
	{ BLK_SYSREG_NOCL1C, 0x0104 }, { BLK_SYSREG_NOCL1C, 0x0108 },
	{ BLK_SYSREG_NOCL1C, 0x010c }, { BLK_SYSREG_NOCL1C, 0x0110 },
	{ BLK_CMU_CSIS, 0x0600 }, { BLK_CMU_CSIS, 0x0610 },
	{ BLK_CMU_CSIS, 0x0620 }, { BLK_CMU_CSIS, 0x0630 },
	{ BLK_CMU_CSIS, 0x0640 }, { BLK_CMU_CSIS, 0x0800 },
	{ BLK_CMU_CSIS, 0x1800 }, { BLK_CMU_CSIS, 0x1804 },
	{ BLK_CMU_ALLCSIS, 0x0800 }, { BLK_CMU_ALLCSIS, 0x3090 },
	{ BLK_SYSREG_CSIS, 0x0104 }, { BLK_SYSREG_CSIS, 0x0108 },
	{ BLK_SYSREG_CSIS, 0x0400 },
};

enum cam_pd_state {
	ST_OFF,
	ST_SWITCHED,	/* PMU switched on, DTZPC not restored: PMU switch-off only */
	ST_ON,		/* DTZPC restored: stock's full off path */
};

struct cam_power {
	struct device *dev;
	struct regmap *pmu;
	void __iomem *blk[BLK_NR];	/* only through cam_blk_rd/wr() */
	void __iomem *ro[RO_NR];	/* only through cam_ro_rd() */
	u64 s2mpu_bitmap;
	enum cam_pd_state st[PD_NR];
	unsigned int refused;
	bool owned;		/* powered on here: powered off at remove */
	struct mutex lock;
};

static u32 cam_ro_rd(struct cam_power *cp, int ro, u16 off)
{
	if (WARN_ON(off + 4 > cam_ro[ro].size))
		return 0;
	return readl(cp->ro[ro] + off);
}

static u32 cam_pmu_rd(struct cam_power *cp, u32 off)
{
	u32 v = 0;

	if (regmap_read(cp->pmu, off, &v))
		return 0;	/* reads as off */
	return v;
}

/* read only: is any of these gates held off (MANUAL set, CG_VAL clear)? */
static bool cam_gates_off(struct cam_power *cp, const struct cam_gate *g,
			  unsigned int n, const char *why)
{
	bool off = false;
	unsigned int i;
	u32 v;

	for (i = 0; i < n; i++) {
		v = cam_ro_rd(cp, g[i].ro, g[i].off);
		if ((v & GATE_MANUAL) && !(v & GATE_CG_VAL)) {
			dev_err(cp->dev, "HARD CHECK: %s+%04x %s held off (%08x): %s refused\n",
				cam_ro[g[i].ro].name, g[i].off, g[i].name, v, why);
			off = true;
		}
	}
	return off;
}

/*
 * THE HARD CHECK, made right before every access to a camera block: every
 * domain the block sits in reads on in its PMU STATUS, and the bus clocks
 * on the way are not held off.
 */
static int cam_may_touch(struct cam_power *cp, int b, u16 off, const char *what)
{
	const struct cam_blk *blk = &cam_blks[b];
	char why[64];
	int i;
	u32 st;

	snprintf(why, sizeof(why), "%s %s+%04x", what, blk->name, off);
	if (WARN_ON(off + 4 > blk->size))
		return -EINVAL;
	for (i = 0; i < PD_NR; i++) {
		if (!(blk->need & BIT(i)))
			continue;
		st = cam_pmu_rd(cp, cam_pds[i].status);
		if (!(st & PMU_PD_ON)) {
			dev_err(cp->dev, "HARD CHECK: %s refused: %s_STATUS (PMU+%04x) = %08x, off\n",
				why, cam_pds[i].name, cam_pds[i].status, st);
			cp->refused++;
			return -EIO;
		}
	}
	if (cam_gates_off(cp, gates_nocl1c, ARRAY_SIZE(gates_nocl1c), why) ||
	    (blk->need & BIT(PD_CSIS) &&
	     cam_gates_off(cp, gates_csis_bus, ARRAY_SIZE(gates_csis_bus), why))) {
		cp->refused++;
		return -EIO;
	}
	return 0;
}

static int cam_blk_rd(struct cam_power *cp, int b, u16 off, u32 *v)
{
	int ret = cam_may_touch(cp, b, off, "read");

	if (ret)
		return ret;
	*v = readl(cp->blk[b] + off);
	return 0;
}

static int cam_blk_wr(struct cam_power *cp, const struct cam_step *s)
{
	void __iomem *r = cp->blk[s->blk] + s->off;
	u32 old, val;
	int ret;

	ret = cam_may_touch(cp, s->blk, s->off, "write");
	if (ret)
		return ret;
	old = readl(r);
	/* pmucal_rae.c:176-184 */
	if (s->mask == 0xffffffff)
		val = s->val;
	else
		val = (old & ~s->mask) | (s->val & s->mask);
	writel(val, r);
	/* the read-back is an access too: checked again */
	ret = cam_may_touch(cp, s->blk, s->off, "read back");
	if (ret) {
		dev_err(cp->dev, "W %s+%04x %s: %08x -> %08x, not read back (F:%u)\n",
			cam_blks[s->blk].name, s->off, s->name, old, val, s->line);
		return ret;
	}
	dev_info(cp->dev, "W %s+%04x %s: %08x -> %08x, read back %08x (F:%u)\n",
		 cam_blks[s->blk].name, s->off, s->name, old, val, readl(r), s->line);
	return 0;
}

static int cam_pmu_step(struct cam_power *cp, const struct cam_step *s)
{
	u32 old = 0, now = 0;
	int ret;

	if (s->op == OP_WAIT) {
		/* pmucal_rae.c:106-129 */
		ret = regmap_read_poll_timeout(cp->pmu, s->off, now,
					       (now & s->mask) == s->val, 10,
					       PMUCAL_WAIT_US);
		dev_info(cp->dev, "R PMU+%04x %s = %08x (%s, wanted %08x under %08x) (F:%u)\n",
			 s->off, s->name, now, ret ? "timed out" : "ok", s->val,
			 s->mask, s->line);
		return ret;
	}
	regmap_read(cp->pmu, s->off, &old);
	ret = regmap_update_bits(cp->pmu, s->off, s->mask, s->val);
	regmap_read(cp->pmu, s->off, &now);
	dev_info(cp->dev, "W PMU+%04x %s: %08x -> mask %08x val %08x, read back %08x (F:%u)\n",
		 s->off, s->name, old, s->mask, s->val, now, s->line);
	return ret;
}

static int cam_run(struct cam_power *cp, const struct cam_seq *q)
{
	unsigned int i;
	int ret;

	for (i = 0; i < q->n; i++) {
		const struct cam_step *s = &q->s[i];

		ret = s->blk == BLK_PMU ? cam_pmu_step(cp, s) : cam_blk_wr(cp, s);
		if (ret)
			return ret;
	}
	return 0;
}

/* exynos-pd_el3.c:19-46: the DTZPC save (0) or restore (1) SMC */
static int cam_tzpc(struct cam_power *cp, int pd, unsigned long mode,
		    unsigned long *s2mpu_pd)
{
	struct arm_smccc_res res;

	arm_smccc_smc(SMC_CMD_PREPARE_PD_ONOFF, mode, cam_pds[pd].tzpc,
		      RUNTIME_PM_TZPC_GROUP, 0, 0, 0, 0, &res);
	dev_info(cp->dev, "%s: SMC %#x(%lu, %#x, %d): a0 %#lx a1 %#lx\n",
		 cam_pds[pd].name, SMC_CMD_PREPARE_PD_ONOFF, mode,
		 cam_pds[pd].tzpc, RUNTIME_PM_TZPC_GROUP, res.a0, res.a1);
	*s2mpu_pd = res.a1;
	return res.a0 ? -EIO : 0;
}

/* exynos-s2mpu.c:348-351,656-692: only for a PD in EL2's S2MPU bitmap */
static int cam_s2mpu(struct cam_power *cp, int pd, unsigned long mode,
		     unsigned long a1)
{
	unsigned int idx = a1;	/* has_s2mpu(unsigned int pd) */
	struct arm_smccc_res res;

	if (idx >= 64 || !(cp->s2mpu_bitmap & BIT_ULL(idx))) {
		dev_info(cp->dev, "%s: S2MPU: PD %u not in EL2's bitmap %#llx: no HVC (as stock)\n",
			 cam_pds[pd].name, idx, cp->s2mpu_bitmap);
		return 0;
	}
	arm_smccc_hvc(HVC_FID_BACKUP_RESTORE_S2MPU, mode, idx, 0, 0, 0, 0, 0,
		      &res);
	dev_info(cp->dev, "%s: HVC %#x(%lu, %u): a0 %#lx\n", cam_pds[pd].name,
		 HVC_FID_BACKUP_RESTORE_S2MPU, mode, idx, res.a0);
	return res.a0 ? -EIO : 0;
}

/* pmucal_local.c:137-171 (save reads left out) and the domain's off sequence */
static int cam_pd_off(struct cam_power *cp, int pd)
{
	const struct cam_pd_seqs *q = &cam_pd_seqs[pd];
	unsigned long a1;
	int ret;

	if (cp->st[pd] == ST_OFF)
		return 0;
	dev_info(cp->dev, "%s: powering off (%s)\n", cam_pds[pd].name,
		 cp->st[pd] == ST_ON ? "stock's off path" : "the PMU switch only");
	if (cp->st[pd] == ST_SWITCHED) {
		ret = cam_run(cp, &q->pmu_off);
		goto out;
	}
	if (cam_pds[pd].tzpc) {
		/* exynos-pd_el3.c:19-32, called from pmucal_local.c:161 */
		ret = cam_tzpc(cp, pd, EXYNOS_GET_IN_PD_DOWN, &a1);
		ret = ret ?: cam_s2mpu(cp, pd, EXYNOS_PD_S2MPU_BACKUP, a1);
		if (ret) {
			/* pmucal_local.c:162-166 stops here too, then resets the SoC */
			dev_err(cp->dev, "%s: DTZPC/S2MPU save failed: left on\n",
				cam_pds[pd].name);
			return ret;
		}
	}
	ret = cam_run(cp, &q->off);
out:
	if (ret) {
		dev_err(cp->dev, "%s: off sequence stopped (%d): left on\n",
			cam_pds[pd].name, ret);
		return ret;
	}
	cp->st[pd] = ST_OFF;
	dev_info(cp->dev, "%s: off\n", cam_pds[pd].name);
	return 0;
}

/* pmucal_local.c:38-74, a first power-on */
static int cam_pd_on(struct cam_power *cp, int pd)
{
	const struct cam_pd_seqs *q = &cam_pd_seqs[pd];
	unsigned long a1;
	int ret;

	dev_info(cp->dev, "%s: powering on with stock's sequence\n", cam_pds[pd].name);
	cp->st[pd] = ST_SWITCHED;
	ret = cam_run(cp, &q->on);
	if (ret) {
		dev_err(cp->dev, "%s: did not power on (%d)\n", cam_pds[pd].name, ret);
		return ret;
	}
	if (cam_pds[pd].tzpc) {
		/* pmucal_local.c:54-61 -> exynos-pd_el3.c:34-47 */
		ret = cam_tzpc(cp, pd, EXYNOS_WAKEUP_PD_DOWN, &a1);
		if (ret) {
			dev_err(cp->dev, "%s: DTZPC restore failed (%d)\n",
				cam_pds[pd].name, ret);
			return ret;
		}
		cp->st[pd] = ST_ON;
		ret = cam_s2mpu(cp, pd, EXYNOS_PD_S2MPU_RESTORE, a1);
		if (ret)
			return ret;
	} else {
		cp->st[pd] = ST_ON;
	}
	/* pmucal_local.c:63: cmu_init, its USER muxes' sources checked first */
	if (q->n_init_gates &&
	    cam_gates_off(cp, q->init_gates, q->n_init_gates, "cmu_init")) {
		cp->refused++;
		return -EIO;
	}
	ret = cam_run(cp, &q->cmu_init);
	if (ret)
		return ret;
	dev_info(cp->dev, "%s: on\n", cam_pds[pd].name);
	return 0;
}

/* children first: ALLCSIS, CSIS, NOCL1C; a domain left on keeps its parents on */
static int cam_power_off(struct cam_power *cp)
{
	int pd, ret;

	for (pd = PD_NR - 1; pd >= 0; pd--) {
		ret = cam_pd_off(cp, pd);
		if (ret) {
			dev_err(cp->dev, "power-off stopped at %s: it and its parents left on\n",
				cam_pds[pd].name);
			return ret;
		}
	}
	return 0;
}

static int cam_power_on(struct cam_power *cp)
{
	int pd, ret;

	for (pd = 0; pd < PD_NR; pd++) {
		ret = cam_pd_on(cp, pd);
		if (ret) {
			dev_err(cp->dev, "power-on failed at %s (%d): switching back off\n",
				cam_pds[pd].name, ret);
			cam_power_off(cp);
			return ret;
		}
	}
	return 0;
}

static ssize_t cam_state_show(struct cam_power *cp, char *buf)
{
	int len = 0, i;
	u32 v;

	for (i = 0; i < PD_NR; i++)
		len += sysfs_emit_at(buf, len, "%s_STATUS PMU+%04x = %08x\n",
				     cam_pds[i].name, cam_pds[i].status,
				     cam_pmu_rd(cp, cam_pds[i].status));
	len += sysfs_emit_at(buf, len, "CSTAT_STATUS PMU+%04x = %08x\n",
			     PMU_CSTAT_STATUS, cam_pmu_rd(cp, PMU_CSTAT_STATUS));
	len += sysfs_emit_at(buf, len, "DCPHY_CONFIGURATION PMU+%04x = %08x\n",
			     PMU_DCPHY_CONFIGURATION,
			     cam_pmu_rd(cp, PMU_DCPHY_CONFIGURATION));
	for (i = 0; i < ARRAY_SIZE(cam_dump); i++) {
		if (cam_blk_rd(cp, cam_dump[i].blk, cam_dump[i].off, &v))
			len += sysfs_emit_at(buf, len, "%s+%04x refused\n",
					     cam_blks[cam_dump[i].blk].name,
					     cam_dump[i].off);
		else
			len += sysfs_emit_at(buf, len, "%s+%04x = %08x\n",
					     cam_blks[cam_dump[i].blk].name,
					     cam_dump[i].off, v);
	}
	len += sysfs_emit_at(buf, len, "owned %d refused %u\n", cp->owned,
			     cp->refused);
	return len;
}

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct cam_power *cp = dev_get_drvdata(dev);
	ssize_t ret;

	if (!cp)
		return -ENODEV;
	mutex_lock(&cp->lock);
	ret = cam_state_show(cp, buf);
	mutex_unlock(&cp->lock);
	return ret;
}
static DEVICE_ATTR_RO(state);

static struct attribute *cam_power_attrs[] = {
	&dev_attr_state.attr,
	NULL
};
ATTRIBUTE_GROUPS(cam_power);

static int cam_map(struct platform_device *pdev, const struct cam_blk *b,
		   void __iomem **map)
{
	struct resource *r;

	r = platform_get_resource_byname(pdev, IORESOURCE_MEM, b->reg_name);
	if (!r)
		return dev_err_probe(&pdev->dev, -EINVAL, "no \"%s\"\n", b->reg_name);
	/* the overlay must give stock's addresses (cmucal-sfr.c, F: above) */
	if (r->start != b->base || resource_size(r) != b->size)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "\"%s\" is %pR, stock's %s is %#x size %#x\n",
				     b->reg_name, r, b->name, b->base, b->size);
	/* shared with the clock driver (CMU_TOP/ALIVE): mapped, not requested */
	*map = devm_ioremap(&pdev->dev, r->start, resource_size(r));
	return *map ? 0 : -ENOMEM;
}

static int cam_power_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct arm_smccc_res res;
	struct cam_power *cp;
	u32 st[PD_NR], cstat;
	int i, on = 0, ret;

	cp = devm_kzalloc(dev, sizeof(*cp), GFP_KERNEL);
	if (!cp)
		return -ENOMEM;
	cp->dev = dev;
	mutex_init(&cp->lock);

	cp->pmu = syscon_regmap_lookup_by_phandle(dev->of_node, "samsung,pmu-syscon");
	if (IS_ERR(cp->pmu))
		return dev_err_probe(dev, PTR_ERR(cp->pmu), "no PMU\n");
	for (i = 0; i < BLK_NR; i++) {
		ret = cam_map(pdev, &cam_blks[i], &cp->blk[i]);
		if (ret)
			return ret;
	}
	for (i = 0; i < RO_NR; i++) {
		ret = cam_map(pdev, &cam_ro[i], &cp->ro[i]);
		if (ret)
			return ret;
	}

	for (i = 0; i < PD_NR; i++) {
		st[i] = cam_pmu_rd(cp, cam_pds[i].status);
		on += !!(st[i] & PMU_PD_ON);
	}
	cstat = cam_pmu_rd(cp, PMU_CSTAT_STATUS);
	dev_info(dev, "as found: NOCL1C_STATUS %08x CSIS_STATUS %08x ALLCSIS_STATUS %08x CSTAT_STATUS %08x\n",
		 st[PD_NOCL1C], st[PD_CSIS], st[PD_ALLCSIS], cstat);
	dev_info(dev, "as found: CMU_TOP+%04x %08x, +%04x %08x, +%04x %08x, +%04x %08x, +%04x %08x, +%04x %08x; CMU_ALIVE+%04x %08x, +%04x %08x\n",
		 TOP_MUX_CLKCMU_NOCL1C_NOC, cam_ro_rd(cp, RO_TOP, TOP_MUX_CLKCMU_NOCL1C_NOC),
		 TOP_GATE_NOCL1C_NOC, cam_ro_rd(cp, RO_TOP, TOP_GATE_NOCL1C_NOC),
		 TOP_GATE_NOCL1C_NOC_SM, cam_ro_rd(cp, RO_TOP, TOP_GATE_NOCL1C_NOC_SM),
		 TOP_GATE_CSIS_DCPHY, cam_ro_rd(cp, RO_TOP, TOP_GATE_CSIS_DCPHY),
		 TOP_GATE_CSIS_NOC, cam_ro_rd(cp, RO_TOP, TOP_GATE_CSIS_NOC),
		 TOP_GATE_CSIS_OIS_MCU, cam_ro_rd(cp, RO_TOP, TOP_GATE_CSIS_OIS_MCU),
		 ALIVE_GATE_CSIS_RCO, cam_ro_rd(cp, RO_ALIVE, ALIVE_GATE_CSIS_RCO),
		 ALIVE_GATE_CSIS_NOC, cam_ro_rd(cp, RO_ALIVE, ALIVE_GATE_CSIS_NOC));

	if (on == PD_NR) {
		for (i = 0; i < PD_NR; i++)
			cp->st[i] = ST_ON;
		dev_info(dev, "all three already on: used as they are, not switched off at unbind\n");
		platform_set_drvdata(pdev, cp);
		return 0;
	}
	if (on || (cstat & PMU_PD_ON))
		return dev_err_probe(dev, -EBUSY,
				     "domains partly on (or CSTAT on): nothing switched\n");

	/* every source clock must be running before anything is written */
	if (cam_gates_off(cp, gates_nocl1c, ARRAY_SIZE(gates_nocl1c), "power-on") ||
	    cam_gates_off(cp, gates_csis_init, ARRAY_SIZE(gates_csis_init), "power-on"))
		return dev_err_probe(dev, -EIO, "a clock gate is held off: nothing switched\n");

	/* exynos-s2mpu.c:769-781, queried once as stock's s2mpu probe does */
	arm_smccc_hvc(HVC_FID_GET_S2MPU_PD_BITMAP, 0, 0, 0, 0, 0, 0, 0, &res);
	cp->s2mpu_bitmap = res.a0 == HVC_UNK ? 0 : res.a0;
	dev_info(dev, "HVC %#x: a0 (S2MPU PD bitmap) %#lx%s\n",
		 HVC_FID_GET_S2MPU_PD_BITMAP, res.a0,
		 res.a0 == HVC_UNK ? " (unknown call: no S2MPU HVCs, as stock)" : "");

	dev_info(dev, "all off: powering NOCL1C, CSIS, ALLCSIS on with stock's sequences\n");
	ret = cam_power_on(cp);
	if (ret)
		return dev_err_probe(dev, ret, "camera power-on failed\n");
	cp->owned = true;
	platform_set_drvdata(pdev, cp);
	dev_info(dev, "NOCL1C, CSIS, ALLCSIS on\n");
	return 0;
}

static void cam_power_remove(struct platform_device *pdev)
{
	struct cam_power *cp = platform_get_drvdata(pdev);

	mutex_lock(&cp->lock);
	platform_set_drvdata(pdev, NULL);
	if (cp->owned && !cam_power_off(cp))
		dev_info(&pdev->dev, "NOCL1C, CSIS, ALLCSIS off\n");
	mutex_unlock(&cp->lock);
}

static const struct of_device_id cam_power_of_match[] = {
	{ .compatible = "samsung,exynos2200-cam-power" },
	{ }
};
MODULE_DEVICE_TABLE(of, cam_power_of_match);

static struct platform_driver cam_power_driver = {
	.driver = {
		.name = "exynos2200-cam-power",
		.of_match_table = cam_power_of_match,
		.suppress_bind_attrs = true,
		.dev_groups = cam_power_groups,
	},
	.probe = cam_power_probe,
	.remove = cam_power_remove,
};
module_platform_driver(cam_power_driver);

MODULE_DESCRIPTION("Exynos 2200 camera power domains, switched with stock's sequences");
MODULE_LICENSE("GPL");
