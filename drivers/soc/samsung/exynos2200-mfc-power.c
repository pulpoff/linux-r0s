// SPDX-License-Identifier: GPL-2.0
//
// Exynos 2200 MFC0 power domain (the first of the two video codec cores),
// switched exactly as Samsung's stock s5e9925 kernel switches it, so that
// the MFC v16 codec can be driven by s5p-mfc without the stock
// power-domain framework. Modelled on exynos2200-aud-power.c and
// exynos2200-cam-power.c. Every step names the stock source it comes from
// (Samsung's GPL kernel, LineageOS android_kernel_samsung_s5e9925); "F:"
// below is drivers/soc/samsung/cal-if/s5e9925/pmucal/flexpmu_cal_local_s5e9925.h
// and "dt:" the live stock device tree of the S22 (SM-S901B):
//
//   exynos-pd/exynos-pd.c:174-252
//                          exynos_pd_power_on/off() -> cal_pd_control(id, 1/0)
//   cal-if/cal-if.c:223-261 cal_pd_control -> pmucal_local_enable/disable
//   cal-if/pmucal/pmucal_local.c:38   the on sequence
//   pmucal_local.c:46-72   first power-on (CONFIG_PMUCAL_CMU_INIT=y in
//                          s5e9925_defconfig:6208; first_on is set when the
//                          domain was off at exynos-pd probe, exynos-pd.c:462
//                          and pmucal_local.c:251-262): the DTZPC restore SMC
//                          (:55), then the cmu_init sequence (:63)
//   pmucal_local.c:157-171 off: save sequence (reads only, :157), DTZPC
//                          save SMC (:161), the off sequence (:171)
//   exynos-pd/exynos-pd_el3.c:19-47
//                          the DTZPC save/restore SMC, then the S2MPU
//                          backup/restore HVC with the PD index EL3 returns
//                          in a1
//   exynos-s2mpu.c:348-351,656-692,769-781,1070
//                          the HVCs, only for a PD set in EL2's S2MPU bitmap,
//                          queried once at init
//   cal-if/pmucal/pmucal_rae.c:106-129,148-186,375-463
//                          WAIT = poll (reg & mask) == value, 200000 x 1 us;
//                          WRITE = read-modify-write under the mask (a plain
//                          write for mask 0xffffffff)
//   F:1831-1839            mfc0_cmu_init
//   F:1841-1844            mfc0_on
//   F:1946-1948            mfc0_status
//   F:1950-1954            mfc0_off
//   F:2757                 PD_MFC0 "blkpwr_mfc0"
//   dt:3960-3969           pd_mfc0@15862800: cal_id 0xb1380013, need_smc
//                          0x18610204, cmu_id 0x18600000, no parent domain
//
// Left out of stock's path, none of them a register write of the domain's
// CMU or SYSREG: exynos-pd.c:111-167 (the idle-IP flag, BCM/ITMON
// bookkeeping; no BTS token: pd_mfc0 has no devfreq-sync-voltage, dt
// above), and cal-if.c:235-254, the hooks of other drivers: no SCI vch for
// MFC0 (vch_pd_calid dt:26999 lists DNC and ALLCSIS only), the BTS blocks
// of MFC (bts_mfc00/01, dt:25892, 24682) have no cal-pdid, and BCM_DBG's
// ACPM IPC for pd_mfc0 (dt:6985) is not made, as aud-power leaves it out
// for pd_aud. The save sequence (F:1846-1944) is reads only and nothing it
// saves is restored: every power-on here is a first power-on, with
// cmu_init.
//
// Not stock: a failure here powers the domain back off and returns an
// error, where stock (pmucal_local.c:120-124,196-204) dumps the stack and
// expires its watchdog; and the DTZPC/S2MPU save failing at power-off
// leaves MFC0 on (stock goes to the same reset path).
//
// Before switching MFC0 off, the codec must be idle (MFC0 registers, read
// only): its RISC stopped (RISC_ON 0) and no bus access left (BUS_STATUS,
// RPEND and WPEND 0), as stock's mfc_core_risc_off() and
// mfc_core_wait_pending() wait for (mfc_core_hw_reg_api.h:82-112,162-182)
// before it lets the domain go. If not, MFC0 is left on, before the DTZPC
// save, and nothing of the off sequence is done.
//
// The domain is a generic PM domain, as stock's pd_mfc0 is one
// (exynos-pd.c:337-342, pm_genpd_init() with the state read at probe): the
// codec's node names it in power-domains, and the codec's runtime PM
// (s5p_mfc_pm.c, a reference from the first open to the last close)
// switches it, so MFC0 is off whenever no codec instance is open. genpd
// also powers it on at its consumer's attach and in every system resume,
// and off again once nothing uses it (drivers/pmdomain/core.c), as it
// does for stock. It is registered only if MFC0 reads off at probe: a
// domain found on is not touched at all (its TrustZone and clock setup are
// not known). Every power-on is a first power-on (cmu_init); stock's later
// ones restore what its save sequence read instead (pmucal_local.c:76-91),
// the same registers cmu_init writes plus the Q-channel controls, which
// nothing here changes. A power-off is refused while MFC0 is not idle, and
// then system sleep is refused too. The first power-ons of a boot log every
// write with the value before, the value written and the read-back (all of
// them with verbose=1). CMU_MFC0 and SYSREG_MFC0 are touched only while
// CMU_TOP's MFC0 gates read not held off (read only), as reading or writing
// a block without its bus clock freezes the SoC.

#include <linux/arm-smccc.h>
#include <linux/bits.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/soc/samsung/exynos2200-mfc-power.h>

/* PMU (samsung,pmu-syscon): mfc0_on/mfc0_off/mfc0_status, F:1842-1843,1947,1952-1953 */
#define PMU_MFC0_CONFIGURATION		0x2800
#define PMU_MFC0_STATUS			0x2804
#define PMU_MFC1_STATUS			0x2884	/* read for the log only (F:2052) */
#define PMU_PD_ON			BIT(0)

/*
 * CMU_TOP (cmucal-sfr.c:7, 0x1a320000), read only: the gates of the clocks
 * it sends MFC0 (cmucal-sfr.c:1279,1293), and the mux and divider of
 * CLKCMU_MFC0_MFC0 for the log (cmucal-sfr.c:165,629). mfc0_cmu_init
 * switches MFC0's USER muxes to both gated clocks (F:1833-1834).
 */
#define TOP_GATE_MFC0_MFC0		0x212c
#define TOP_GATE_MFC0_WFD		0x2130
#define TOP_MUX_MFC0_MFC0		0x1150
#define TOP_DIV_MFC0_MFC0		0x1874
#define TOP_MAP_SIZE			0x3000
#define GATE_MANUAL			BIT(20)
#define GATE_CG_VAL			BIT(21)

/*
 * MFC0 v16 SFR (Samsung's mfc/base/mfc_regs.h:19,30-37,49), read only:
 * the idle check before power-off and a snapshot at power-on.
 */
#define MFC_RISC_ON			0x0000
#define MFC_BUS_STATUS			0x7018
#define MFC_RPEND			0x7028
#define MFC_WPEND			0x702c
#define MFC_OFF				0x7120
#define MFC_STATE			0x7124
#define MFC_FIRMWARE_STATUS_INFO	0xf0a4
#define MFC_VERSION			0xf028
#define MFC_MAP_SIZE			0x10000
/* how long MFC0 may take to go idle once its driver has stopped it (MFC_BW_TIMEOUT 500 ms) */
#define MFC_IDLE_WAIT_US		500000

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

/* the PMU status polls: 10 ms, well over what a domain switch takes (stock: 200 ms) */
#define MFC0_STATUS_WAIT_US		10000

enum { BLK_CMU, BLK_SYSREG };

struct mfc_pd_write {
	u8 blk;
	u16 off;
	u32 mask;
	u32 val;
	const char *name;
};

/* mfc0_cmu_init[0..6], F:1832-1838 (all PMUCAL_WRITE) */
static const struct mfc_pd_write mfc0_cmu_init[] = {
	{ BLK_CMU, 0x1800, 0x1f, 0x1, "CLK_CON_DIV_DIV_CLK_MFC0_NOCP" },
	{ BLK_CMU, 0x0600, BIT(4), BIT(4), "PLL_CON0_MUX_CLKCMU_MFC0_MFC0_USER" },
	{ BLK_CMU, 0x0610, BIT(4), BIT(4), "PLL_CON0_MUX_CLKCMU_MFC0_WFD_USER" },
	{ BLK_CMU, 0x0800, 0xff << 24, 0xf1 << 24, "MFC0_CMU_MFC0_CONTROLLER_OPTION" },
	{ BLK_CMU, 0x3004, BIT(2), BIT(2), "MEMPG_CON_MFC0_0" },
	{ BLK_SYSREG, 0x0104, 0xffffffff, 0xffffffff, "BUS_COMPONENT_DRCG_EN" },
	{ BLK_SYSREG, 0x0108, BIT(0), 0, "MEMCLK" },
};

/* mfc0_off[0], F:1951 (PMUCAL_WRITE) */
static const struct mfc_pd_write mfc0_off_cmu[] = {
	{ BLK_CMU, 0x0800, BIT(24), 0, "MFC0_CMU_MFC0_CONTROLLER_OPTION" },
};

struct mfc_power {
	struct generic_pm_domain pd;
	struct device *dev;
	struct regmap *pmu;
	void __iomem *blk[2];
	void __iomem *top;		/* read only */
	void __iomem *mfc;		/* read only */
	u32 tzpc;
	u64 s2mpu_bitmap;
	bool on;		/* powered on here, not yet off */
	bool off_refused;	/* a power-off found MFC0 busy: it stays on, no sleep */
	unsigned int ons;	/* power-ons in this boot */
};

/* the first power-ons of a boot log each step; later ones a line each way */
#define MFC_VERBOSE_ONS			3
static bool verbose;
module_param(verbose, bool, 0644);
MODULE_PARM_DESC(verbose, "log every write of every power-on and power-off");

#define mp_info(mp, fmt, ...)							\
	do {									\
		if (verbose || (mp)->ons < MFC_VERBOSE_ONS)			\
			dev_info((mp)->dev, fmt, ##__VA_ARGS__);		\
		else								\
			dev_dbg((mp)->dev, fmt, ##__VA_ARGS__);			\
	} while (0)

static const char * const blk_name[] = { "CMU_MFC0", "SYSREG_MFC0" };

/*
 * The probed instance, for exynos2200_mfc_power_ready(). Set once the
 * domain is registered and cleared at remove; the codec driver links
 * against this module, and its device holds a module reference while it is
 * attached to the domain, so the module cannot be removed under either.
 */
static struct mfc_power *mfc_power_inst;

static u32 pmu_rd(struct mfc_power *mp, u32 off)
{
	u32 v = 0;

	regmap_read(mp->pmu, off, &v);
	return v;
}

/* read only: one of CMU_TOP's MFC0 gates held off (MANUAL 1, CG_VAL 0) */
static bool mfc_bus_clock_off(struct mfc_power *mp)
{
	u32 g0 = readl(mp->top + TOP_GATE_MFC0_MFC0);
	u32 g1 = readl(mp->top + TOP_GATE_MFC0_WFD);

	if (((g0 & GATE_MANUAL) && !(g0 & GATE_CG_VAL)) ||
	    ((g1 & GATE_MANUAL) && !(g1 & GATE_CG_VAL))) {
		dev_err(mp->dev, "CMU_TOP MFC0 gate held off (GATE_CLKCMU_MFC0_MFC0 %08x, _WFD %08x): MFC0 blocks not touched\n",
			g0, g1);
		return true;
	}
	return false;
}

/* the hard check before any access to CMU_MFC0, SYSREG_MFC0 or MFC0 */
static bool mfc_blk_ok(struct mfc_power *mp)
{
	u32 st = pmu_rd(mp, PMU_MFC0_STATUS);

	if (!(st & PMU_PD_ON)) {
		dev_err(mp->dev, "HARD CHECK: MFC0_STATUS %08x reads off: access refused\n", st);
		return false;
	}
	return !mfc_bus_clock_off(mp);
}

static void mfc_pd_write(struct mfc_power *mp, const struct mfc_pd_write *w)
{
	void __iomem *r = mp->blk[w->blk] + w->off;
	u32 old = readl(r), val;

	/* pmucal_rae.c:176-184 */
	if (w->mask == 0xffffffff)
		val = w->val;
	else
		val = (old & ~w->mask) | (w->val & w->mask);
	writel(val, r);
	mp_info(mp, "W %s+%04x %s: %08x -> %08x, read back %08x\n",
		 blk_name[w->blk], w->off, w->name, old, val, readl(r));
}

static int mfc_pmu_update(struct mfc_power *mp, u32 off, u32 mask, u32 val,
			  const char *name)
{
	u32 old = pmu_rd(mp, off);
	int ret;

	ret = regmap_update_bits(mp->pmu, off, mask, val);
	mp_info(mp, "W PMU+%04x %s: %08x -> mask %08x val %08x, read back %08x\n",
		 off, name, old, mask, val, pmu_rd(mp, off));
	return ret;
}

/* the MFC0 status poll, mfc0_on[1] / mfc0_off[2] (PMUCAL_WAIT), 10 ms here */
static int mfc_wait_status(struct mfc_power *mp, bool on)
{
	u32 st;
	int ret;

	ret = regmap_read_poll_timeout(mp->pmu, PMU_MFC0_STATUS, st,
				       !!(st & PMU_PD_ON) == on, 10,
				       MFC0_STATUS_WAIT_US);
	mp_info(mp, "R PMU+%04x MFC0_STATUS = %08x (%s, wanted %s)\n",
		 PMU_MFC0_STATUS, st, ret ? "timed out" : "ok", on ? "on" : "off");
	return ret;
}

/* exynos-pd_el3.c:19-46: the DTZPC save (0) or restore (1) SMC */
static int mfc_tzpc(struct mfc_power *mp, unsigned long mode,
		    unsigned long *s2mpu_pd)
{
	struct arm_smccc_res res;

	arm_smccc_smc(SMC_CMD_PREPARE_PD_ONOFF, mode, mp->tzpc,
		      RUNTIME_PM_TZPC_GROUP, 0, 0, 0, 0, &res);
	if (res.a0)
		dev_err(mp->dev, "SMC %#x(%lu, %#x, %d): a0 %#lx a1 %#lx\n",
			SMC_CMD_PREPARE_PD_ONOFF, mode, mp->tzpc,
			RUNTIME_PM_TZPC_GROUP, res.a0, res.a1);
	else
		mp_info(mp, "SMC %#x(%lu, %#x, %d): a0 %#lx a1 %#lx\n",
		 SMC_CMD_PREPARE_PD_ONOFF, mode, mp->tzpc,
		 RUNTIME_PM_TZPC_GROUP, res.a0, res.a1);
	*s2mpu_pd = res.a1;
	return res.a0 ? -EIO : 0;
}

/* exynos-s2mpu.c:348-351,656-692: only for a PD in EL2's S2MPU bitmap */
static int mfc_s2mpu(struct mfc_power *mp, unsigned long mode,
		     unsigned long a1)
{
	unsigned int pd = a1;	/* has_s2mpu(unsigned int pd) */
	struct arm_smccc_res res;

	if (pd >= 64 || !(mp->s2mpu_bitmap & BIT_ULL(pd))) {
		mp_info(mp, "S2MPU: PD %u not in EL2's bitmap %#llx: no HVC (as stock)\n",
			 pd, mp->s2mpu_bitmap);
		return 0;
	}
	arm_smccc_hvc(HVC_FID_BACKUP_RESTORE_S2MPU, mode, pd, 0, 0, 0, 0, 0,
		      &res);
	if (res.a0)
		dev_err(mp->dev, "HVC %#x(%lu, %u): a0 %#lx\n",
			HVC_FID_BACKUP_RESTORE_S2MPU, mode, pd, res.a0);
	else
		mp_info(mp, "HVC %#x(%lu, %u): a0 %#lx\n",
			HVC_FID_BACKUP_RESTORE_S2MPU, mode, pd, res.a0);
	return res.a0 ? -EIO : 0;
}

/* MFC0 snapshot, read only, with the domain on and its gates not held off */
static void mfc_snapshot(struct mfc_power *mp, const char *when)
{
	if (!mfc_blk_ok(mp))
		return;
	mp_info(mp, "%s: MFC0 RISC_ON %08x BUS_STATUS %08x RPEND %08x WPEND %08x MFC_OFF %08x MFC_STATE %08x FW_STATUS %08x VERSION %08x\n",
		 when, readl(mp->mfc + MFC_RISC_ON), readl(mp->mfc + MFC_BUS_STATUS),
		 readl(mp->mfc + MFC_RPEND), readl(mp->mfc + MFC_WPEND),
		 readl(mp->mfc + MFC_OFF), readl(mp->mfc + MFC_STATE),
		 readl(mp->mfc + MFC_FIRMWARE_STATUS_INFO),
		 readl(mp->mfc + MFC_VERSION));
}

static bool mfc_busy(struct mfc_power *mp)
{
	return readl(mp->mfc + MFC_RISC_ON) || readl(mp->mfc + MFC_BUS_STATUS) ||
	       readl(mp->mfc + MFC_RPEND) || readl(mp->mfc + MFC_WPEND);
}

/* MFC0 idle (reads only): RISC stopped, no bus access pending */
static int mfc_idle(struct mfc_power *mp)
{
	bool busy;
	int ret;

	if (!mfc_blk_ok(mp))
		return -EIO;
	ret = read_poll_timeout(mfc_busy, busy, !busy, 100, MFC_IDLE_WAIT_US,
				false, mp);
	if (ret)
		dev_err(mp->dev, "not idle: MFC0 RISC_ON %08x BUS_STATUS %08x RPEND %08x WPEND %08x\n",
			readl(mp->mfc + MFC_RISC_ON), readl(mp->mfc + MFC_BUS_STATUS),
			readl(mp->mfc + MFC_RPEND), readl(mp->mfc + MFC_WPEND));
	else
		mfc_snapshot(mp, "idle");
	return ret ? -EBUSY : 0;
}

/* pmucal_local.c:137-171 (save reads left out) and mfc0_off */
static int mfc_power_off(struct mfc_power *mp, bool mfc_used)
{
	unsigned long pd;
	int i, ret;

	if (mfc_used) {
		ret = mfc_idle(mp);
		if (ret) {
			dev_err(mp->dev, "MFC0 not idle: MFC0 left on, nothing switched (%d)\n",
				ret);
			return ret;
		}
	}

	/* exynos-pd_el3.c:19-32, called from pmucal_local.c:161 */
	ret = mfc_tzpc(mp, EXYNOS_GET_IN_PD_DOWN, &pd);
	ret = ret ?: mfc_s2mpu(mp, EXYNOS_PD_S2MPU_BACKUP, pd);
	if (ret) {
		/* pmucal_local.c:162-166 stops here too, then resets the SoC */
		dev_err(mp->dev, "DTZPC/S2MPU save failed: MFC0 left on\n");
		return ret;
	}
	/* mfc0_off[0], F:1951 */
	if (mfc_blk_ok(mp))
		for (i = 0; i < ARRAY_SIZE(mfc0_off_cmu); i++)
			mfc_pd_write(mp, &mfc0_off_cmu[i]);
	/* mfc0_off[1..2], F:1952-1953 */
	mfc_pmu_update(mp, PMU_MFC0_CONFIGURATION, PMU_PD_ON, 0,
		       "MFC0_CONFIGURATION");
	ret = mfc_wait_status(mp, false);
	if (ret)
		dev_err(mp->dev, "MFC0 did not power off\n");
	else
		dev_info(mp->dev, "MFC0 powered off (power-on %u)\n", mp->ons);
	return ret;
}

/* a failed power-on before the DTZPC restore: the PMU switch only */
static void mfc_pmu_off(struct mfc_power *mp)
{
	mfc_pmu_update(mp, PMU_MFC0_CONFIGURATION, PMU_PD_ON, 0,
		       "MFC0_CONFIGURATION");
	if (mfc_wait_status(mp, false))
		dev_err(mp->dev, "MFC0 did not power off\n");
}

/* pmucal_local.c:38-74, first power-on */
static int mfc_power_on(struct mfc_power *mp)
{
	unsigned long pd;
	int i, ret;

	/* mfc0_on, F:1842-1843 */
	mfc_pmu_update(mp, PMU_MFC0_CONFIGURATION, PMU_PD_ON, PMU_PD_ON,
		       "MFC0_CONFIGURATION");
	ret = mfc_wait_status(mp, true);
	if (ret) {
		dev_err(mp->dev, "MFC0 did not power on: switching it back off\n");
		mfc_pmu_off(mp);
		return ret;
	}

	/* pmucal_local.c:54-61 -> exynos-pd_el3.c:34-47 */
	ret = mfc_tzpc(mp, EXYNOS_WAKEUP_PD_DOWN, &pd);
	if (ret) {
		dev_err(mp->dev, "DTZPC restore failed: switching MFC0 back off (CMU_MFC0 untouched)\n");
		mfc_pmu_off(mp);
		return ret;
	}
	ret = mfc_s2mpu(mp, EXYNOS_PD_S2MPU_RESTORE, pd);
	if (ret)
		goto fail;

	/* pmucal_local.c:63, mfc0_cmu_init[0..6], F:1832-1838 */
	if (!mfc_blk_ok(mp)) {
		ret = -EIO;
		goto fail;
	}
	for (i = 0; i < ARRAY_SIZE(mfc0_cmu_init); i++)
		mfc_pd_write(mp, &mfc0_cmu_init[i]);
	mfc_snapshot(mp, "powered on");
	return 0;

fail:
	/* the codec has no clock set up and nothing ran on it */
	dev_err(mp->dev, "MFC0 power-on failed (%d): stock's off sequence\n", ret);
	mfc_power_off(mp, false);
	return ret;
}

/**
 * exynos2200_mfc_power_ready() - MFC0 powered on by this driver, its
 * registers safe to access: the domain is on (switched by the codec's
 * runtime PM), the PMU reads it on and CMU_TOP's MFC0 gates are not held
 * off (all read only). For the codec driver, between a runtime resume and
 * the matching suspend.
 *
 * Return: 0, or -ENODEV / -EIO with the reason logged.
 */
int exynos2200_mfc_power_ready(void)
{
	struct mfc_power *mp = READ_ONCE(mfc_power_inst);

	if (!mp || !READ_ONCE(mp->on)) {
		pr_err("exynos2200-mfc-power: MFC0 not powered on by this driver\n");
		return -ENODEV;
	}
	return mfc_blk_ok(mp) ? 0 : -EIO;
}
EXPORT_SYMBOL_GPL(exynos2200_mfc_power_ready);

/* genpd's power_on (exynos-pd.c:174-212): the whole stock sequence */
static int mfc_pd_on(struct generic_pm_domain *pd)
{
	struct mfc_power *mp = container_of(pd, struct mfc_power, pd);
	int ret;

	if (READ_ONCE(mp->on))
		return 0;
	if (mfc_bus_clock_off(mp))
		return -EIO;
	ret = mfc_power_on(mp);
	if (ret)
		return ret;
	mp->ons++;
	mp->off_refused = false;
	WRITE_ONCE(mp->on, true);
	dev_info(mp->dev, "MFC0 on (power-on %u)\n", mp->ons);
	return 0;
}

/* genpd's power_off (exynos-pd.c:214-252): refused, MFC0 left on, while it is busy */
static int mfc_pd_off(struct generic_pm_domain *pd)
{
	struct mfc_power *mp = container_of(pd, struct mfc_power, pd);
	int ret;

	if (!READ_ONCE(mp->on))
		return 0;
	WRITE_ONCE(mp->on, false);
	ret = mfc_power_off(mp, true);
	if (ret) {
		/* not idle or the DTZPC/S2MPU save failed: nothing of the off sequence done */
		WRITE_ONCE(mp->on, true);
		mp->off_refused = true;
		dev_err(mp->dev, "MFC0 left on (%d): system sleep refused until it powers off\n",
			ret);
	}
	return ret;
}

/* the codec's device holds this module while it is attached to the domain */
static int mfc_pd_attach(struct generic_pm_domain *pd, struct device *dev)
{
	if (!try_module_get(THIS_MODULE))
		return -ENODEV;
	dev_info(dev, "attached to MFC0's power domain\n");
	return 0;
}

static void mfc_pd_detach(struct generic_pm_domain *pd, struct device *dev)
{
	module_put(THIS_MODULE);
}

static void mfc_power_free(struct mfc_power *mp)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(mp->blk); i++)
		if (mp->blk[i])
			iounmap(mp->blk[i]);
	if (mp->top)
		iounmap(mp->top);
	if (mp->mfc)
		iounmap(mp->mfc);
	kfree(mp);
}

/*
 * Not devm: the domain's callbacks use all of it for as long as genpd
 * holds the domain, which a failed pm_genpd_remove() leaves until reboot.
 */
static void __iomem *mfc_map(struct platform_device *pdev, const char *name,
			     resource_size_t min)
{
	struct resource *r = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	if (!r || resource_size(r) < min) {
		dev_err(&pdev->dev, "no %s (0x%llx bytes)\n", name, (u64)min);
		return NULL;
	}
	return ioremap(r->start, resource_size(r));
}

static int mfc_power_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct arm_smccc_res res;
	struct mfc_power *mp;
	static const char * const names[] = { "cmu", "sysreg" };
	u32 st, st1;
	int i, ret;

	mp = kzalloc(sizeof(*mp), GFP_KERNEL);
	if (!mp)
		return -ENOMEM;
	mp->dev = dev;

	mp->pmu = syscon_regmap_lookup_by_phandle(dev->of_node, "samsung,pmu-syscon");
	if (IS_ERR(mp->pmu)) {
		ret = dev_err_probe(dev, PTR_ERR(mp->pmu), "no PMU\n");
		goto err;
	}
	ret = -EINVAL;
	if (of_property_read_u32(dev->of_node, "samsung,tzpc-addr", &mp->tzpc)) {
		dev_err(dev, "no samsung,tzpc-addr\n");
		goto err;
	}
	/* stock's need_smc of pd_mfc0, dt:3963 */
	if (mp->tzpc != 0x18610204) {
		dev_err(dev, "samsung,tzpc-addr %#x is not stock's 0x18610204\n", mp->tzpc);
		goto err;
	}
	ret = -ENOMEM;
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		mp->blk[i] = mfc_map(pdev, names[i], 4);
		if (!mp->blk[i])
			goto err;
	}
	/* CMU_TOP is the clock driver's, MFC0's SFR the codec driver's: mapped here, not requested */
	mp->top = mfc_map(pdev, "cmu-top", TOP_MAP_SIZE);
	mp->mfc = mfc_map(pdev, "mfc", MFC_MAP_SIZE);
	if (!mp->top || !mp->mfc)
		goto err;

	st = pmu_rd(mp, PMU_MFC0_STATUS);
	st1 = pmu_rd(mp, PMU_MFC1_STATUS);
	dev_info(dev, "PMU MFC0_CONFIGURATION %08x MFC0_STATUS %08x MFC1_STATUS %08x; CMU_TOP GATE_CLKCMU_MFC0_MFC0 %08x _WFD %08x MUX_CLKCMU_MFC0_MFC0 %08x DIV_CLKCMU_MFC0_MFC0 %08x\n",
		 pmu_rd(mp, PMU_MFC0_CONFIGURATION), st, st1,
		 readl(mp->top + TOP_GATE_MFC0_MFC0), readl(mp->top + TOP_GATE_MFC0_WFD),
		 readl(mp->top + TOP_MUX_MFC0_MFC0), readl(mp->top + TOP_DIV_MFC0_MFC0));
	if (st & PMU_PD_ON) {
		ret = dev_err_probe(dev, -EBUSY, "MFC0 already on (STATUS %08x): not touched, refused\n",
				    st);
		goto err;
	}
	ret = -EIO;
	if (mfc_bus_clock_off(mp))
		goto err;

	/* exynos-s2mpu.c:769-781, queried once as stock's s2mpu probe does */
	arm_smccc_hvc(HVC_FID_GET_S2MPU_PD_BITMAP, 0, 0, 0, 0, 0, 0, 0, &res);
	mp->s2mpu_bitmap = res.a0 == HVC_UNK ? 0 : res.a0;
	dev_info(dev, "HVC %#x: a0 (S2MPU PD bitmap) %#lx%s\n",
		 HVC_FID_GET_S2MPU_PD_BITMAP, res.a0,
		 res.a0 == HVC_UNK ? " (unknown call: no S2MPU HVCs, as stock)" : "");

	mp->pd.name = "pd_mfc0";
	mp->pd.power_on = mfc_pd_on;
	mp->pd.power_off = mfc_pd_off;
	mp->pd.attach_dev = mfc_pd_attach;
	mp->pd.detach_dev = mfc_pd_detach;
	ret = pm_genpd_init(&mp->pd, NULL, true);
	if (ret) {
		dev_err(dev, "pm_genpd_init: %d\n", ret);
		goto err;
	}
	ret = of_genpd_add_provider_simple(dev->of_node, &mp->pd);
	if (ret) {
		dev_err(dev, "of_genpd_add_provider_simple: %d\n", ret);
		pm_genpd_remove(&mp->pd);
		goto err;
	}
	platform_set_drvdata(pdev, mp);
	WRITE_ONCE(mfc_power_inst, mp);
	dev_info(dev, "MFC0 off (STATUS %08x): registered as power domain %s, switched by its codec's runtime PM\n",
		 st, mp->pd.name);
	return 0;

err:
	mfc_power_free(mp);
	return ret;
}

static void mfc_power_remove(struct platform_device *pdev)
{
	struct mfc_power *mp = platform_get_drvdata(pdev);
	int ret;

	if (!mp)
		return;
	of_genpd_del_provider(pdev->dev.of_node);
	ret = pm_genpd_remove(&mp->pd);
	if (ret) {
		/* a device still attached (the module reference forbids it): keep all */
		dev_err(&pdev->dev, "pm_genpd_remove: %d: MFC0's domain kept until reboot\n", ret);
		return;
	}
	WRITE_ONCE(mfc_power_inst, NULL);
	platform_set_drvdata(pdev, NULL);
	if (READ_ONCE(mp->on)) {
		if (mfc_power_off(mp, true)) {
			dev_err(&pdev->dev, "MFC0 left on until reboot\n");
			/* the registers stay mapped: nothing reads them any more */
			return;
		}
		WRITE_ONCE(mp->on, false);
	}
	mfc_power_free(mp);
}

/* no sleep while MFC0 is held on because a power-off found it busy */
static int mfc_power_suspend(struct device *dev)
{
	struct mfc_power *mp = dev_get_drvdata(dev);

	if (mp && READ_ONCE(mp->on) && mp->off_refused) {
		dev_warn(dev, "MFC0 left on (busy at its power-off): system sleep refused\n");
		return -EBUSY;
	}
	return 0;
}

static const struct dev_pm_ops mfc_power_pm_ops = {
	.suspend = mfc_power_suspend,
};

static const struct of_device_id mfc_power_of_match[] = {
	{ .compatible = "samsung,exynos2200-mfc-power" },
	{ }
};
MODULE_DEVICE_TABLE(of, mfc_power_of_match);

static struct platform_driver mfc_power_driver = {
	.driver = {
		.name = "exynos2200-mfc-power",
		.of_match_table = mfc_power_of_match,
		.suppress_bind_attrs = true,
		.pm = &mfc_power_pm_ops,
	},
	.probe = mfc_power_probe,
	.remove = mfc_power_remove,
};
module_platform_driver(mfc_power_driver);

MODULE_DESCRIPTION("Exynos 2200 MFC0 power domain (genpd), switched with stock's sequence");
MODULE_LICENSE("GPL");
