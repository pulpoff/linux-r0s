// SPDX-License-Identifier: GPL-2.0
//
// Exynos 2200 AUD power domain, switched exactly as Samsung's stock s5e9925
// kernel switches it, so that the ABOX audio block can be driven without
// the stock power-domain framework. Every step below names the stock source
// it comes from (Samsung's GPL kernel, LineageOS android_kernel_samsung_s5e9925):
//
//   exynos-pd/exynos-pd.c:195,234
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
//                          backup/restore HVC with the PD index in a1
//   exynos-s2mpu.c:348-351,656-692,769-781,1070
//                          the HVCs, only for a PD set in EL2's S2MPU bitmap,
//                          queried once at init
//   cal-if/pmucal/pmucal_rae.c:91-104,106-129,148-186,191-197,375-463
//                          WAIT = poll (reg & mask) == value, 200000 x 1 us;
//                          WRITE = read-modify-write under the mask (a plain
//                          write for mask 0xffffffff); SET_BIT_ATOMIC = the
//                          value (a bit number) written to offset | 0xc000
//   cal-if/s5e9925/pmucal/flexpmu_cal_local_s5e9925.h:3-48,275-281,2738
//                          aud_cmu_init, aud_on, aud_off; PD_AUD's entry
//   arch/arm64/boot/dts/exynos/s5e9925.dts:12064-12075
//                          pd_aud: cal_id 0xb1380000, need_smc 0x18d10204,
//                          no parent domain
//
// Left out of stock's path, none of them a register write of the domain:
// exynos-pd.c:111-136 (idle-IP flag, skipped by pd_aud's skip-idle-ip; BTS
// token only with devfreq-sync-voltage, which pd_aud has not; BCM/ITMON
// bookkeeping), cal-if.c:235-246 (the SCI/BTS/BCM sync hooks of other
// drivers), and the save sequence's register reads (pmucal_local.c:157):
// every power-on here is a first power-on, with cmu_init, so nothing saved
// is restored.
//
// Not stock: a failure here powers the domain back off and returns an
// error, where stock (pmucal_local.c:120-124,196-204) dumps the stack and
// expires its watchdog; and the DTZPC/S2MPU save failing at power-off
// leaves AUD on (stock goes to the same reset path).
//
// Before switching AUD off, ABOX must be idle: SYSPOWER off and no DMA
// enabled or in progress ("abox" registers, read only). Stock gets there
// another way: exynos-pd.c:226-230,280-287 skips the power-off while
// abox_is_on(), and abox_disable() (abox.c:3437-3469) first drops SYSPOWER
// and waits for it (abox.c:1080-1143). A power-off begun with an RDMA stuck
// in progress never finished (AUD_STATUS stayed on) and the APM stopped
// answering ACPM at once; so if ABOX is not idle, AUD is left on, before
// the DTZPC save, and nothing of the off sequence is done.
//
// ABOX's driver can boot its firmware on the three CA32 cores. Nothing
// ever powers them off again (stock has no core power-off either), so AUD
// is never switched off while one of the cores is configured on in the PMU
// (stock DT abox-core samsung,pmu_power) or SYSREG_AUD's CA32_STATUS shows
// one out of standby (samsung,sys_standby): AUD stays on until reboot. A
// probe that finds AUD off with a core configured on does nothing.
//
// The domain is powered on at probe and off at remove, only if it was off
// at probe. Each write is logged with the value before, the value written
// and the read-back. CMU_AUD is touched only while CMU_TOP's AUD bus clock
// gate is not held off (read only), as reading or writing a block without
// its bus clock freezes the SoC.

#include <linux/arm-smccc.h>
#include <linux/bits.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

/* PMU (samsung,pmu-syscon) */
#define PMU_AUD_CONFIGURATION		0x1880
#define PMU_AUD_STATUS			0x1884
#define PMU_AUD_ON			BIT(0)
#define PMU_SPARE_CTRL			0x3c14
#define PMU_SPARE_AUD_CMU_INIT		6	/* bit number; stock waits for it to clear */
#define PMU_ATOMIC_SET			0xc000

/* CMU_TOP's gate of the AUD bus clock ("top-gates" + 0x28) */
#define TOP_GATE_AUD_NOC		0x28
#define GATE_MANUAL			BIT(20)
#define GATE_CG_VAL			BIT(21)
/* CMU_AUD's gate of ABOX's bus clock */
#define CMU_GATE_ABOX_ACLK		0x2000
/* CMU_AUD's gate of SYSREG_AUD's bus clock (cmucal-sfr.c) */
#define CMU_GATE_SYSREG			0x2188

/* the CA32 cores: PMU CONFIGURATION (bit 0 on), STATUS at +4; SYSREG_AUD */
static const u32 aud_core_pmu[] = { 0x3880, 0x36c0, 0x3700 };
#define PMU_CORE_ON			BIT(0)
#define SYSREG_CA32_STATUS		0x0400
#define SYSREG_CA32_STANDBY_ALL		0x70080000

/* ABOX v4.0.1 ("abox"), read only: abox_soc_4.h */
#define ABOX_IP_INDEX			0x0000
#define ABOX_IP_INDEX_VAL		0x41424f58	/* "ABOX" */
#define ABOX_SYSPOWER_STATUS		0x0014
#define ABOX_SYSPOWER_ON		BIT(0)
#define ABOX_RDMA(x)			(0x1000 + 0x100 * (x))
#define ABOX_WDMA(x)			(0x3000 + 0x100 * (x))
#define ABOX_DMA_ENABLE			BIT(0)
#define ABOX_DMA_STATUS			0x30
#define ABOX_DMA_PROGRESS		BIT(31)
#define ABOX_NR_DMA			12
#define ABOX_MAP_SIZE			(ABOX_WDMA(ABOX_NR_DMA - 1) + ABOX_DMA_STATUS + 4)
/* how long ABOX may take to go idle once its driver has stopped it */
#define ABOX_IDLE_WAIT_US		20000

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
/* the PMU status polls: 10 ms, well over what a domain switch takes */
#define AUD_STATUS_WAIT_US		10000

enum { BLK_CMU, BLK_SYSREG };

struct aud_write {
	u8 blk;
	u16 off;
	u32 mask;
	u32 val;
	const char *name;
};

/* aud_cmu_init[2..38], flexpmu_cal_local_s5e9925.h:6-42 (all PMUCAL_WRITE) */
static const struct aud_write aud_cmu_init[] = {
	{ BLK_CMU, 0x1008, 0x1f, 0x2, "CLK_CON_MUX_MUX_CLK_AUD_DSIF" },
	{ BLK_CMU, 0x1010, 0x1f, 0x0, "CLK_CON_MUX_MUX_CLK_AUD_PCMC" },
	{ BLK_CMU, 0x1014, 0x1f, 0x1, "CLK_CON_MUX_MUX_CLK_AUD_SCLK" },
	{ BLK_CMU, 0x1018, 0x1f, 0x1, "CLK_CON_MUX_MUX_CLK_AUD_SERIAL_LIF" },
	{ BLK_CMU, 0x101c, 0x1f, 0x0, "CLK_CON_MUX_MUX_CLK_AUD_SERIAL_LIF_CORE" },
	{ BLK_CMU, 0x1020, 0x1f, 0x2, "CLK_CON_MUX_MUX_CLK_AUD_UAIF0" },
	{ BLK_CMU, 0x1024, 0x1f, 0x2, "CLK_CON_MUX_MUX_CLK_AUD_UAIF1" },
	{ BLK_CMU, 0x1028, 0x1f, 0x2, "CLK_CON_MUX_MUX_CLK_AUD_UAIF2" },
	{ BLK_CMU, 0x102c, 0x1f, 0x2, "CLK_CON_MUX_MUX_CLK_AUD_UAIF3" },
	{ BLK_CMU, 0x1030, 0x1f, 0x2, "CLK_CON_MUX_MUX_CLK_AUD_UAIF4" },
	{ BLK_CMU, 0x1034, 0x1f, 0x2, "CLK_CON_MUX_MUX_CLK_AUD_UAIF5" },
	{ BLK_CMU, 0x1038, 0x1f, 0x2, "CLK_CON_MUX_MUX_CLK_AUD_UAIF6" },
	{ BLK_CMU, 0x1800, 0x1f, 0x7, "CLK_CON_DIV_CLKAUD_HSI0_NOC" },
	{ BLK_CMU, 0x1804, 0x1f, 0x1, "CLK_CON_DIV_DIV_CLK_AUD_CPU_ACP" },
	{ BLK_CMU, 0x1808, 0x1f, 0x0, "CLK_CON_DIV_CLK_AUD_MCLK" },
	{ BLK_CMU, 0x1810, 0x1f, 0x0, "CLK_CON_DIV_DIV_CLK_AUD_CNT" },
	{ BLK_CMU, 0x1824, 0x1f, 0x2, "CLK_CON_DIV_DIV_CLK_AUD_DSIF" },
	{ BLK_CMU, 0x1830, 0x1f, 0x0, "CLK_CON_DIV_DIV_CLK_AUD_PCMC" },
	{ BLK_CMU, 0x1838, 0x1f, 0x0, "CLK_CON_DIV_DIV_CLK_AUD_SERIAL_LIF" },
	{ BLK_CMU, 0x183c, 0x1f, 0x8, "CLK_CON_DIV_DIV_CLK_AUD_SERIAL_LIF_CORE" },
	{ BLK_CMU, 0x1840, 0x1f, 0x2, "CLK_CON_DIV_DIV_CLK_AUD_UAIF0" },
	{ BLK_CMU, 0x1844, 0x1f, 0x2, "CLK_CON_DIV_DIV_CLK_AUD_UAIF1" },
	{ BLK_CMU, 0x1848, 0x1f, 0x2, "CLK_CON_DIV_DIV_CLK_AUD_UAIF2" },
	{ BLK_CMU, 0x184c, 0x1f, 0x2, "CLK_CON_DIV_DIV_CLK_AUD_UAIF3" },
	{ BLK_CMU, 0x1850, 0x1f, 0x2, "CLK_CON_DIV_DIV_CLK_AUD_UAIF4" },
	{ BLK_CMU, 0x1854, 0x1f, 0x2, "CLK_CON_DIV_DIV_CLK_AUD_UAIF5" },
	{ BLK_CMU, 0x1858, 0x1f, 0x2, "CLK_CON_DIV_DIV_CLK_AUD_UAIF6" },
	{ BLK_CMU, 0x0600, BIT(4), BIT(4), "PLL_CON0_MUX_CLKCMU_AUD_AUDIF0_USER" },
	{ BLK_CMU, 0x0610, BIT(4), BIT(4), "PLL_CON0_MUX_CLKCMU_AUD_AUDIF1_USER" },
	{ BLK_CMU, 0x0660, BIT(4), BIT(4), "PLL_CON0_MUX_CLK_AUD_RCO_USER" },
	{ BLK_CMU, 0x0670, BIT(4), 0, "PLL_CON0_MUX_CP_PCMC_CLK_USER" },
	{ BLK_CMU, 0x0640, BIT(4), 0, "PLL_CON0_MUX_CLKVTS_AUD_DMIC0_USER" },
	{ BLK_CMU, 0x0650, BIT(4), 0, "PLL_CON0_MUX_CLKVTS_AUD_DMIC1_USER" },
	{ BLK_CMU, 0x0800, 0xff << 24, 0xf1 << 24, "AUD_CMU_AUD_CONTROLLER_OPTION" },
	{ BLK_CMU, 0x0850, BIT(0), BIT(0), "AUD_HCHGEN_CLKMUX" },
	{ BLK_SYSREG, 0x0104, 0xffffffff, 0xffffffff, "BUS_COMPONENT_DRCG_EN" },
	{ BLK_SYSREG, 0x0108, BIT(0), 0, "MEMCLK" },
};

/* aud_off[0..2], flexpmu_cal_local_s5e9925.h:276-278 (PMUCAL_WRITE) */
static const struct aud_write aud_off_cmu[] = {
	{ BLK_CMU, 0x1038, 0x3, 0x0, "CLK_CON_MUX_MUX_CLK_AUD_UAIF6" },
	{ BLK_CMU, 0x0800, BIT(24), 0, "AUD_CMU_AUD_CONTROLLER_OPTION" },
	{ BLK_CMU, 0x0100, BIT(4), 0, "PLL_CON0_PLL_AUD" },
};

struct aud_power {
	struct device *dev;
	struct regmap *pmu;
	void __iomem *blk[2];
	void __iomem *top_gates;
	void __iomem *abox;		/* read only */
	u32 tzpc;
	u64 s2mpu_bitmap;
	bool owned;		/* powered on here: powered off at remove */
};

static const char * const blk_name[] = { "CMU_AUD", "SYSREG_AUD" };

static void aud_write(struct aud_power *ap, const struct aud_write *w)
{
	void __iomem *r = ap->blk[w->blk] + w->off;
	u32 old = readl(r), val;

	/* pmucal_rae.c:176-184 */
	if (w->mask == 0xffffffff)
		val = w->val;
	else
		val = (old & ~w->mask) | (w->val & w->mask);
	writel(val, r);
	dev_info(ap->dev, "W %s+%04x %s: %08x -> %08x, read back %08x\n",
		 blk_name[w->blk], w->off, w->name, old, val, readl(r));
}

static int aud_pmu_update(struct aud_power *ap, u32 off, u32 mask, u32 val,
			  const char *name)
{
	u32 old = 0, now = 0;
	int ret;

	regmap_read(ap->pmu, off, &old);
	ret = regmap_update_bits(ap->pmu, off, mask, val);
	regmap_read(ap->pmu, off, &now);
	dev_info(ap->dev, "W PMU+%04x %s: %08x -> mask %08x val %08x, read back %08x\n",
		 off, name, old, mask, val, now);
	return ret;
}

/* the AUD status poll, aud_on[1] / aud_off[4] (PMUCAL_WAIT), 10 ms here */
static int aud_wait_status(struct aud_power *ap, bool on)
{
	u32 st;
	int ret;

	ret = regmap_read_poll_timeout(ap->pmu, PMU_AUD_STATUS, st,
				       !!(st & PMU_AUD_ON) == on, 10,
				       AUD_STATUS_WAIT_US);
	dev_info(ap->dev, "R PMU+%04x AUD_STATUS = %08x (%s, wanted %s)\n",
		 PMU_AUD_STATUS, st, ret ? "timed out" : "ok", on ? "on" : "off");
	return ret;
}

/* exynos-pd_el3.c:19-46: the DTZPC save (0) or restore (1) SMC */
static int aud_tzpc(struct aud_power *ap, unsigned long mode,
		    unsigned long *s2mpu_pd)
{
	struct arm_smccc_res res;

	arm_smccc_smc(SMC_CMD_PREPARE_PD_ONOFF, mode, ap->tzpc,
		      RUNTIME_PM_TZPC_GROUP, 0, 0, 0, 0, &res);
	dev_info(ap->dev, "SMC %#x(%lu, %#x, %d): a0 %#lx a1 %#lx\n",
		 SMC_CMD_PREPARE_PD_ONOFF, mode, ap->tzpc,
		 RUNTIME_PM_TZPC_GROUP, res.a0, res.a1);
	*s2mpu_pd = res.a1;
	return res.a0 ? -EIO : 0;
}

/* exynos-s2mpu.c:348-351,656-692: only for a PD in EL2's S2MPU bitmap */
static int aud_s2mpu(struct aud_power *ap, unsigned long mode,
		     unsigned long a1)
{
	unsigned int pd = a1;	/* has_s2mpu(unsigned int pd) */
	struct arm_smccc_res res;

	if (!(ap->s2mpu_bitmap & BIT_ULL_MASK(pd))) {
		dev_info(ap->dev, "S2MPU: PD %u not in EL2's bitmap %#llx: no HVC (as stock)\n",
			 pd, ap->s2mpu_bitmap);
		return 0;
	}
	arm_smccc_hvc(HVC_FID_BACKUP_RESTORE_S2MPU, mode, pd, 0, 0, 0, 0, 0,
		      &res);
	dev_info(ap->dev, "HVC %#x(%lu, %u): a0 %#lx\n",
		 HVC_FID_BACKUP_RESTORE_S2MPU, mode, pd, res.a0);
	return res.a0 ? -EIO : 0;
}

/* read only: CMU_TOP's gate of the AUD bus clock held off */
static bool aud_bus_clock_off(struct aud_power *ap)
{
	u32 v;

	if (!ap->top_gates)
		return false;
	v = readl(ap->top_gates + TOP_GATE_AUD_NOC);
	if ((v & GATE_MANUAL) && !(v & GATE_CG_VAL)) {
		dev_err(ap->dev, "CMU_TOP AUD NOC gate held off (%08x): CMU_AUD not touched\n",
			v);
		return true;
	}
	return false;
}

/* ABOX's DMAs enabled or in progress: RDMA0-11 in bits 0-11, WDMA0-11 in 16-27 */
static u32 aud_abox_busy(struct aud_power *ap, u32 *syspower)
{
	u32 busy = 0;
	int i;

	*syspower = readl(ap->abox + ABOX_SYSPOWER_STATUS);
	for (i = 0; i < ABOX_NR_DMA; i++) {
		if ((readl(ap->abox + ABOX_RDMA(i)) & ABOX_DMA_ENABLE) ||
		    (readl(ap->abox + ABOX_RDMA(i) + ABOX_DMA_STATUS) & ABOX_DMA_PROGRESS))
			busy |= BIT(i);
		if ((readl(ap->abox + ABOX_WDMA(i)) & ABOX_DMA_ENABLE) ||
		    (readl(ap->abox + ABOX_WDMA(i) + ABOX_DMA_STATUS) & ABOX_DMA_PROGRESS))
			busy |= BIT(16 + i);
	}
	return busy;
}

/*
 * ABOX idle (reads only): SYSPOWER off, no DMA enabled or in progress. Read
 * only with AUD on and neither its bus clock nor ABOX's held off.
 */
static int aud_abox_idle(struct aud_power *ap)
{
	u32 st = 0, gate, sp = 0, busy;
	int ret;

	if (!ap->abox) {
		dev_err(ap->dev, "no \"abox\" registers: ABOX not known to be idle\n");
		return -ENODEV;
	}
	regmap_read(ap->pmu, PMU_AUD_STATUS, &st);
	if (!(st & PMU_AUD_ON)) {
		dev_err(ap->dev, "AUD already off (STATUS %08x)?\n", st);
		return -ENODEV;
	}
	if (aud_bus_clock_off(ap))
		return -EIO;
	gate = readl(ap->blk[BLK_CMU] + CMU_GATE_ABOX_ACLK);
	if ((gate & GATE_MANUAL) && !(gate & GATE_CG_VAL)) {
		dev_err(ap->dev, "ABOX ACLK held off (CMU_AUD+2000 %08x): ABOX not read\n",
			gate);
		return -EIO;
	}
	if (readl(ap->abox + ABOX_IP_INDEX) != ABOX_IP_INDEX_VAL) {
		dev_err(ap->dev, "ABOX IP index %08x: not ABOX\n",
			readl(ap->abox + ABOX_IP_INDEX));
		return -ENODEV;
	}
	ret = read_poll_timeout(aud_abox_busy, busy,
				!busy && !(sp & ABOX_SYSPOWER_ON), 100,
				ABOX_IDLE_WAIT_US, false, ap, &sp);
	dev_info(ap->dev, "ABOX SYSPOWER_STATUS %08x, DMAs busy %#x: %s\n",
		 sp, busy, ret ? "not idle" : "idle");
	return ret ? -EBUSY : 0;
}

/*
 * The CA32 cores configured on in the PMU (always readable), or with AUD
 * on and SYSREG_AUD's clocks not held off, one out of standby: -EBUSY
 */
static int aud_cores_busy(struct aud_power *ap, bool sysreg)
{
	u32 conf, st, v;
	int i;

	for (i = 0; i < ARRAY_SIZE(aud_core_pmu); i++) {
		regmap_read(ap->pmu, aud_core_pmu[i], &conf);
		regmap_read(ap->pmu, aud_core_pmu[i] + 4, &st);
		if ((conf | st) & PMU_CORE_ON) {
			dev_err(ap->dev, "ABOX CA32 core configured on (PMU+%04x %08x, STATUS %08x): AUD left on until reboot\n",
				aud_core_pmu[i], conf, st);
			return -EBUSY;
		}
	}
	if (!sysreg || aud_bus_clock_off(ap))
		return 0;
	v = readl(ap->blk[BLK_CMU] + CMU_GATE_SYSREG);
	if ((v & GATE_MANUAL) && !(v & GATE_CG_VAL)) {
		dev_err(ap->dev, "SYSREG_AUD PCLK held off (%08x): CA32 standby not known, AUD left on\n",
			v);
		return -EBUSY;
	}
	v = readl(ap->blk[BLK_SYSREG] + SYSREG_CA32_STATUS);
	if ((v & SYSREG_CA32_STANDBY_ALL) != SYSREG_CA32_STANDBY_ALL) {
		dev_err(ap->dev, "ABOX CA32 not in standby (CA32_STATUS %08x): AUD left on until reboot\n",
			v);
		return -EBUSY;
	}
	return 0;
}

/* pmucal_local.c:137-171 (save reads left out) and aud_off */
static int aud_power_off(struct aud_power *ap, bool abox_used)
{
	unsigned long pd;
	int i, ret;

	ret = aud_cores_busy(ap, abox_used);
	if (ret)
		return ret;
	if (abox_used) {
		ret = aud_abox_idle(ap);
		if (ret) {
			dev_err(ap->dev, "ABOX not idle: AUD left on, nothing switched (%d)\n",
				ret);
			return ret;
		}
	}

	/* exynos-pd_el3.c:19-32, called from pmucal_local.c:161 */
	ret = aud_tzpc(ap, EXYNOS_GET_IN_PD_DOWN, &pd);
	ret = ret ?: aud_s2mpu(ap, EXYNOS_PD_S2MPU_BACKUP, pd);
	if (ret) {
		/* pmucal_local.c:162-166 stops here too, then resets the SoC */
		dev_err(ap->dev, "DTZPC/S2MPU save failed: AUD left on\n");
		return ret;
	}
	/* aud_off[0..2], flexpmu_cal_local_s5e9925.h:276-278 */
	if (!aud_bus_clock_off(ap))
		for (i = 0; i < ARRAY_SIZE(aud_off_cmu); i++)
			aud_write(ap, &aud_off_cmu[i]);
	/* aud_off[3..4], flexpmu_cal_local_s5e9925.h:279-280 */
	aud_pmu_update(ap, PMU_AUD_CONFIGURATION, PMU_AUD_ON, 0,
		       "AUD_CONFIGURATION");
	ret = aud_wait_status(ap, false);
	if (ret)
		dev_err(ap->dev, "AUD did not power off\n");
	else
		dev_info(ap->dev, "AUD powered off\n");
	return ret;
}

/* a failed power-on before the DTZPC restore: the PMU switch only */
static void aud_pmu_off(struct aud_power *ap)
{
	aud_pmu_update(ap, PMU_AUD_CONFIGURATION, PMU_AUD_ON, 0,
		       "AUD_CONFIGURATION");
	if (aud_wait_status(ap, false))
		dev_err(ap->dev, "AUD did not power off\n");
}

/* pmucal_local.c:38-74, first power-on */
static int aud_power_on(struct aud_power *ap)
{
	unsigned long pd;
	u32 old = 0, v = 0;
	int i, ret;

	/* aud_on, flexpmu_cal_local_s5e9925.h:46-47 */
	aud_pmu_update(ap, PMU_AUD_CONFIGURATION, PMU_AUD_ON, PMU_AUD_ON,
		       "AUD_CONFIGURATION");
	ret = aud_wait_status(ap, true);
	if (ret) {
		dev_err(ap->dev, "AUD did not power on: switching it back off\n");
		aud_pmu_off(ap);
		return ret;
	}

	/* pmucal_local.c:54-61 -> exynos-pd_el3.c:34-47 */
	ret = aud_tzpc(ap, EXYNOS_WAKEUP_PD_DOWN, &pd);
	if (ret) {
		dev_err(ap->dev, "DTZPC restore failed: switching AUD back off (CMU_AUD untouched)\n");
		aud_pmu_off(ap);
		return ret;
	}
	ret = aud_s2mpu(ap, EXYNOS_PD_S2MPU_RESTORE, pd);
	if (ret)
		goto fail;

	/*
	 * pmucal_local.c:63, aud_cmu_init[0..1] (flexpmu_cal_local_s5e9925.h:4-5):
	 * set SPARE_CTRL bit 6, wait for it to clear (presumably the APM)
	 */
	regmap_read(ap->pmu, PMU_SPARE_CTRL, &old);
	regmap_write(ap->pmu, PMU_SPARE_CTRL | PMU_ATOMIC_SET, PMU_SPARE_AUD_CMU_INIT);
	regmap_read(ap->pmu, PMU_SPARE_CTRL, &v);
	dev_info(ap->dev, "W PMU+%04x (SPARE_CTRL atomic set) = %d: SPARE_CTRL %08x before, read back %08x\n",
		 PMU_SPARE_CTRL | PMU_ATOMIC_SET, PMU_SPARE_AUD_CMU_INIT, old, v);
	ret = regmap_read_poll_timeout(ap->pmu, PMU_SPARE_CTRL, v,
				       !(v & BIT(PMU_SPARE_AUD_CMU_INIT)), 10,
				       PMUCAL_WAIT_US);
	dev_info(ap->dev, "R PMU+%04x SPARE_CTRL = %08x (%s, wanted bit %d clear)\n",
		 PMU_SPARE_CTRL, v, ret ? "timed out" : "ok", PMU_SPARE_AUD_CMU_INIT);
	if (ret)
		goto fail;

	/* aud_cmu_init[2..38], flexpmu_cal_local_s5e9925.h:6-42 */
	if (aud_bus_clock_off(ap)) {
		ret = -EIO;
		goto fail;
	}
	for (i = 0; i < ARRAY_SIZE(aud_cmu_init); i++)
		aud_write(ap, &aud_cmu_init[i]);
	return 0;

fail:
	/* before cmu_init: ABOX has no clock set up and nothing ran on it */
	dev_err(ap->dev, "AUD power-on failed (%d): stock's off sequence\n", ret);
	aud_power_off(ap, false);
	return ret;
}

static int aud_power_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct arm_smccc_res res;
	struct aud_power *ap;
	struct resource *r;
	static const char * const names[] = { "cmu", "sysreg" };
	u32 st = 0;
	int i, ret;

	ap = devm_kzalloc(dev, sizeof(*ap), GFP_KERNEL);
	if (!ap)
		return -ENOMEM;
	ap->dev = dev;

	ap->pmu = syscon_regmap_lookup_by_phandle(dev->of_node, "samsung,pmu-syscon");
	if (IS_ERR(ap->pmu))
		return dev_err_probe(dev, PTR_ERR(ap->pmu), "no PMU\n");
	if (of_property_read_u32(dev->of_node, "samsung,tzpc-addr", &ap->tzpc))
		return dev_err_probe(dev, -EINVAL, "no samsung,tzpc-addr\n");
	/* CMU_AUD is ABOX's too: mapped here, not requested */
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		r = platform_get_resource_byname(pdev, IORESOURCE_MEM, names[i]);
		if (!r)
			return dev_err_probe(dev, -EINVAL, "no %s\n", names[i]);
		ap->blk[i] = devm_ioremap(dev, r->start, resource_size(r));
		if (!ap->blk[i])
			return -ENOMEM;
	}
	r = platform_get_resource_byname(pdev, IORESOURCE_MEM, "top-gates");
	if (r) {
		ap->top_gates = devm_ioremap(dev, r->start, resource_size(r));
		if (!ap->top_gates)
			return -ENOMEM;
	}
	/* ABOX's SFR are its driver's: mapped here, not requested */
	r = platform_get_resource_byname(pdev, IORESOURCE_MEM, "abox");
	if (r && resource_size(r) >= ABOX_MAP_SIZE) {
		ap->abox = devm_ioremap(dev, r->start, resource_size(r));
		if (!ap->abox)
			return -ENOMEM;
	} else {
		dev_warn(dev, "no \"abox\" registers: AUD will be left on at unbind\n");
	}

	ret = regmap_read(ap->pmu, PMU_AUD_STATUS, &st);
	if (ret)
		return ret;
	if (st & PMU_AUD_ON) {
		dev_info(dev, "AUD already on (STATUS %08x): used as it is, not switched off at unbind\n",
			 st);
		platform_set_drvdata(pdev, ap);
		return 0;
	}

	/* exynos-s2mpu.c:769-781, queried once as stock's s2mpu probe does */
	arm_smccc_hvc(HVC_FID_GET_S2MPU_PD_BITMAP, 0, 0, 0, 0, 0, 0, 0, &res);
	ap->s2mpu_bitmap = res.a0 == HVC_UNK ? 0 : res.a0;
	dev_info(dev, "HVC %#x: a0 (S2MPU PD bitmap) %#lx%s\n",
		 HVC_FID_GET_S2MPU_PD_BITMAP, res.a0,
		 res.a0 == HVC_UNK ? " (unknown call: no S2MPU HVCs, as stock)" : "");

	if (aud_bus_clock_off(ap))
		return -EIO;
	/* the PMU only: AUD is off, nothing of it is read */
	ret = aud_cores_busy(ap, false);
	if (ret)
		return dev_err_probe(dev, ret, "AUD off with an ABOX core configured on: not powered on\n");
	dev_info(dev, "AUD off (STATUS %08x): powering it on with stock's sequence\n", st);
	ret = aud_power_on(ap);
	if (ret)
		return dev_err_probe(dev, ret, "AUD power-on failed\n");
	ap->owned = true;
	platform_set_drvdata(pdev, ap);
	dev_info(dev, "AUD on\n");
	return 0;
}

static void aud_power_remove(struct platform_device *pdev)
{
	struct aud_power *ap = platform_get_drvdata(pdev);

	platform_set_drvdata(pdev, NULL);
	if (ap->owned)
		aud_power_off(ap, true);
}

static const struct of_device_id aud_power_of_match[] = {
	{ .compatible = "samsung,exynos2200-aud-power" },
	{ }
};
MODULE_DEVICE_TABLE(of, aud_power_of_match);

static struct platform_driver aud_power_driver = {
	.driver = {
		.name = "exynos2200-aud-power",
		.of_match_table = aud_power_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = aud_power_probe,
	.remove = aud_power_remove,
};
module_platform_driver(aud_power_driver);

MODULE_DESCRIPTION("Exynos 2200 AUD power domain, switched with stock's sequence");
MODULE_LICENSE("GPL");
