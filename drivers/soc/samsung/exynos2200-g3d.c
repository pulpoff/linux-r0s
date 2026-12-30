// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 2200 G3D (Xclipse 920) power bring-up.
 *
 * Samsung's pmucal sequence for PD_G3DCORE on EVT1.1+ silicon, followed by
 * the EL3 calls that restore the block's TZPC settings and release the GC
 * reset. Driven by hand from debugfs while the sequence is being verified;
 * every step is logged so a fault can be read back from pstore.
 */

#include <linux/arm-smccc.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/hrtimer.h>
#include <linux/input.h>
#include <linux/ktime.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/mutex.h>
#include <linux/rcupdate.h>
#include <linux/soc/samsung/exynos2200-g3d.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>

#include <asm/cacheflush.h>
#include <linux/uaccess.h>

/* PMU (always on) */
#define PMU_VGPIO_TX_MONITOR	0x0a10
#define PMU_G3DCORE_CONFIG	0x2280
#define PMU_G3DCORE_STATUS	0x2284
#define PMU_SPARE_CTRL		0x3c14
#define PMU_V_PWREN		0x3ef0
#define PMU_SET_ATOMIC		0xc000	/* write the bit number to set it */
#define V_PWREN_G3D		10
#define VGPIO_G3D_ACK		BIT(7)
#define SPARE_CTRL_G3D_INIT	7	/* request to the APM, cleared when done */

/* G3D blocks */
#define CMU_PLL_CON0_PLL_G3D	0x0100
#define CMU_PLL_CON1_PLL_G3D	0x0104
#define CMU_HCHGEN_CLKMUX_CORE	0x0860
#define PWRCTL_CTL2		0x0004
#define PWRCTL_STATUS		0x0008
#define PWRCTL_GPU_READY	BIT(1)
#define DD_DUMP_CONFIG		0x0700
#define GPU_BASE		0x16e00000
#define RSMU_HARD_RESETB_GC	0x40008	/* secure: written through EL3 */

/* GC registers (byte offsets in the 0x16e00000 window) */
#define GC_CP_STAT			0x08680
#define GC_SX_DEBUG_1			0x09060
#define GC_RLC_RLCS_BOOTLOAD_STATUS	0x3ba34
#define BOOTLOAD_COMPLETE		BIT(31)
#define GC_GL2ACEM_BIN0			0x3f140
#define GC_GL2ACEM_LLC0_RD		0x3f144
#define GC_GL2ACEM_LLC_MTY_32DG		0x3f188

#define G3D_FW_NAME			"sgpu/vangogh_lite_unified.bin"
#define HVC_FID_VERIFY_SUBSYSTEM_FW	0xc6000110
#define S2MPU_SUBSYS_G3D_TMR		7	/* index in the stock subsystem-names */
#define HVC_FID_REQUEST_FW_STAGE2_AP	0xc6000111
#define SMC_CMD_G3D_FW_BOOT		0x82000520
#define SMC_ALREADY_DONE		65538

#define SMC_CMD_PREPARE_PD_ONOFF	0x82000410
#define EXYNOS_WAKEUP_PD_DOWN		1
#define RUNTIME_PM_TZPC_GROUP		2
#define SMC_CMD_REG			((unsigned long)-101)
#define SMC_REG_SFR_W(a)		((0x1ul << 30) | ((a) >> 2))
#define SMC_REG_SFR_R(a)		((0x3ul << 30) | ((a) >> 2))

/* EL2 S2MPU fault detection: the hypervisor fills this (Samsung's layout) */
#define HVC_CMD_INIT_S2MPUFD		0xc6000601
#define HVC_FID_SET_EL2_LV3_TABLE_BUF	0xc6000041
#define HVC_FID_GET_EL2_LOG_BUF		0xc6000043
#define EL2_LV3_TABLE_BUF_SIZE		SZ_4M
#define S2MPU_INSTANCES			50	/* instance-num in the stock DT */

struct s2mpu_mptc {
	u32 valid, ppn, vid, granule, ap;
};

struct s2mpu_fault_mptc {
	u32 set;
	struct s2mpu_mptc mptc[4];
};

struct s2mpu_fault_vid {
	u32 fault_addr_low, fault_addr_high, vid, type, rw, len, axid, context;
	u32 subsystem, blacklist_owner;
	struct s2mpu_fault_mptc fault_mptc[2];
};

struct s2mpu_fault_info {
	u32 fault_cnt;
	struct s2mpu_fault_vid info[8];
};

struct exynos2200_g3d {
	struct device *dev;
	void __iomem *pmu, *cmu, *dd, *strmux, *pwrctl, *gc;
	struct reserved_mem *fw_mem;
	void *el2_lv3;
	u32 tz_addr;
	struct dentry *dbg;

	/* DVFS governor (see g3d_gov_*) */
	struct acpm_handle *acpm;
	struct hrtimer gov_timer;
	struct work_struct gov_work;
	unsigned int gov_busy, gov_samples, gov_level, gov_windows, gov_cap;
	bool gov_running;

	/* interactive response (see gov_min_khz): gov_work and gov_kick run one at a time on gov_wq */
	struct workqueue_struct *gov_wq;
	struct work_struct gov_kick;	/* a touch or a busy run: raise the level now, not at the window's end */
	struct input_handler boost_handler;
	bool boost_registered;
	ktime_t boost_until;		/* the touch boost holds until here */
	unsigned int gov_run;		/* 2 ms samples with work queued, in a row */
	unsigned int gov_top;		/* the highest level allowed, as the last window found it */
	unsigned long gov_flags;
#define G3D_HS_PENDING	0		/* a busy run reached G3D_HS_SAMPLES */
};

/*
 * GPU DVFS: the GPU driver's busy callback (work queued on its rings; the GRBM
 * status bits stay set on the Xclipse 920 even when idle) is sampled every 2 ms; every 50 ms the
 * busy share picks the next G3D level, which is requested from ACPM (it sets
 * the matching vdd_g3d from Samsung's tables itself). Levels are the stock
 * ones from Samsung's sgpu node (min 303 MHz, max 1306 MHz); without a GPU
 * thermal zone the governor stops at gov_max_khz (903 MHz: above it the
 * gains measured small).
 */
#define G3D_ACPM_DVFS_CHAN	0
#define G3D_ACPM_DVFS_ID	13	/* cal id 0xb04000d */
#define G3D_GOV_SAMPLE_NS	(2 * NSEC_PER_MSEC)
#define G3D_GOV_WINDOW		25

static const unsigned int g3d_levels_khz[] = {
	303000, 404000, 500000, 605000, 807000, 903000, 999000, 1095000, 1306000,
};

/*
 * Memory clock (MIF, ACPM DVFS id 0): S-Boot leaves it at its top level (3172 MHz, 743 mV)
 * and nothing lowers it, which keeps the SoC warm. The governor keeps it at a floor and
 * raises it with the GPU level by Samsung's sgpu mif_min_lock table.
 */
#define G3D_ACPM_MIF_ID		0
static unsigned int mif_floor_khz = 1014000;
module_param(mif_floor_khz, uint, 0644);
MODULE_PARM_DESC(mif_floor_khz, "lowest memory clock the GPU governor sets (kHz)");
static unsigned int mif_cur_khz;
module_param(mif_cur_khz, uint, 0444);

static const struct { unsigned int g3d, mif; } g3d_mif_lock[] = {
	{ 404000, 1352000 }, { 500000, 1716000 }, { 807000, 2288000 }, { 903000, 2535000 },
	{ 999000, 2730000 }, { 1095000, 3172000 },
};

static void g3d_set_mif(struct exynos2200_g3d *g, unsigned int g3d_khz)
{
	unsigned int mif = mif_floor_khz;
	int i;

	for (i = 0; i < ARRAY_SIZE(g3d_mif_lock); i++)
		if (g3d_khz >= g3d_mif_lock[i].g3d)
			mif = max(mif, g3d_mif_lock[i].mif);
	if (mif == mif_cur_khz)
		return;
	if (!g->acpm->ops->dvfs.set_rate(g->acpm, G3D_ACPM_DVFS_CHAN, G3D_ACPM_MIF_ID, mif * 1000UL))
		mif_cur_khz = mif;
}

static bool (*g3d_busy_cb)(void *data);
static int (*g3d_quiesce_cb)(void *data, bool stop);
static void *g3d_busy_data;
static DEFINE_MUTEX(g3d_cb_lock);

/*
 * The GPU driver tells whether it has work queued (busy) and can hold its
 * submissions and wait for the GPU to go idle (quiesce): a clock switch while
 * the GPU starts on new work hangs it. NULLs to unregister.
 */
void exynos2200_g3d_set_gpu_ops(bool (*busy)(void *data), int (*quiesce)(void *data, bool stop),
				void *data)
{
	mutex_lock(&g3d_cb_lock);
	WRITE_ONCE(g3d_busy_data, data);
	WRITE_ONCE(g3d_quiesce_cb, quiesce);
	WRITE_ONCE(g3d_busy_cb, busy);
	mutex_unlock(&g3d_cb_lock);
	synchronize_rcu();
}
EXPORT_SYMBOL_GPL(exynos2200_g3d_set_gpu_ops);

/*
 * G3D temperature from Samsung's TMU through ACPM (channel 7, thermal zone 3, whole
 * degrees), read every 500 ms. Above gov_hot_c the governor steps down one level per
 * window and holds there until it is gov_hyst_c cooler. Without readings it stays at
 * or below 903 MHz.
 */
#define G3D_ACPM_TMU_CHAN	7
#define G3D_TMU_TZ		3
#define G3D_GOV_TEMP_WINDOWS	10
#define G3D_SAFE_KHZ		903000

static unsigned int gov_max_khz = 1095000;
module_param(gov_max_khz, uint, 0644);
MODULE_PARM_DESC(gov_max_khz, "highest G3D clock the governor requests (kHz)");
static int gov_temp_c = -1;
module_param(gov_temp_c, int, 0444);
MODULE_PARM_DESC(gov_temp_c, "last G3D temperature (deg C), -1: no reading");
/* all of Samsung's TMU zones (BIG, MID, LITTLE, G3D, ISP, ...), refreshed with the G3D reading */
static char tmu_temps[64];
module_param_string(tmu_temps, tmu_temps, sizeof(tmu_temps), 0444);
MODULE_PARM_DESC(tmu_temps, "temperatures of TMU zones 0-7 (deg C, -: no reading)");

static int gov_hot_c = 85;
module_param(gov_hot_c, int, 0644);
MODULE_PARM_DESC(gov_hot_c, "G3D temperature from which the governor throttles (deg C)");
static int gov_hyst_c = 8;
module_param(gov_hyst_c, int, 0644);
static bool gov_enable = true;
module_param(gov_enable, bool, 0644);
MODULE_PARM_DESC(gov_enable, "GPU DVFS governor on (off: G3D stays where it is)");
static unsigned int gov_cur_khz;
module_param(gov_cur_khz, uint, 0444);
MODULE_PARM_DESC(gov_cur_khz, "G3D clock last requested by the governor (kHz)");

/*
 * Interactive response. Samsung's sgpu governor (android_kernel_samsung_s5e9925,
 * drivers/gpu/drm/samsung/sgpu/sgpu_governor.c) has no input boost: stock's touch boost is a PM QoS
 * minimum lock from Samsung's closed userspace. Its "highspeed" step is in the kernel: below
 * HIGHSPEED_FREQ (500 MHz) with a load above HIGHSPEED_LOAD (99 %) on its 32 ms window, the GPU goes
 * straight to 500 MHz. Here, all live:
 *  - gov_min_khz: a floor (the lowest level at or above it);
 *  - a touch: any event from a device with ABS_MT_POSITION_X holds the level at boost_khz or above until
 *    boost_ms after it, raised at once rather than at the window's end (boost_khz 0: no touch boost);
 *  - highspeed: G3D_HS_SAMPLES samples in a row with work queued (16 ms, a frame at 60 Hz) below
 *    highspeed_khz: straight to highspeed_khz, at once (0: off).
 * gov_max_khz, the thermal cap and the 903 MHz limit without a temperature win over all three; the
 * window's steps (up above 60 and 85 %, down below 30 %) go on above the floor.
 */
#define G3D_HS_SAMPLES		8
#define G3D_BOOST_MS_MAX	2000
static unsigned int gov_min_khz = 303000;
module_param(gov_min_khz, uint, 0644);
MODULE_PARM_DESC(gov_min_khz, "lowest G3D clock the governor requests (kHz)");
static unsigned int boost_khz = 1095000;
module_param(boost_khz, uint, 0644);
MODULE_PARM_DESC(boost_khz, "G3D clock held at least after a touch (kHz, 0: no touch boost)");
static unsigned int boost_ms = 150;
module_param(boost_ms, uint, 0644);
MODULE_PARM_DESC(boost_ms, "how long the touch boost holds after each touch event (ms, at most 2000)");
static unsigned int highspeed_khz = 500000;
module_param(highspeed_khz, uint, 0644);
MODULE_PARM_DESC(highspeed_khz, "G3D clock the governor jumps to after 16 ms busy without a break (kHz, 0: off)");
static unsigned int gov_boosts;
module_param(gov_boosts, uint, 0444);
MODULE_PARM_DESC(gov_boosts, "touch boosts that raised the G3D clock");
static unsigned int gov_highspeeds;
module_param(gov_highspeeds, uint, 0444);
MODULE_PARM_DESC(gov_highspeeds, "highspeed jumps that raised the G3D clock");

static void g3d_rmw(struct exynos2200_g3d *g, void __iomem *base, u32 off,
		    u32 mask, u32 val, const char *name)
{
	u32 v;

	dev_info(g->dev, "%s: read\n", name);
	v = readl(base + off);
	dev_info(g->dev, "%s: %08x -> %08x\n", name, v, (v & ~mask) | val);
	writel((v & ~mask) | val, base + off);
}

static void g3d_status(struct exynos2200_g3d *g)
{
	dev_info(g->dev, "G3DCORE cfg %08x status %08x, V_PWREN %08x, VGPIO_TX %08x\n",
		 readl(g->pmu + PMU_G3DCORE_CONFIG),
		 readl(g->pmu + PMU_G3DCORE_STATUS),
		 readl(g->pmu + PMU_V_PWREN),
		 readl(g->pmu + PMU_VGPIO_TX_MONITOR));
}

static int g3d_tz_restore(struct exynos2200_g3d *g)
{
	struct arm_smccc_res res;

	dev_info(g->dev, "TZPC restore %#x\n", g->tz_addr);
	arm_smccc_smc(SMC_CMD_PREPARE_PD_ONOFF, EXYNOS_WAKEUP_PD_DOWN,
		      g->tz_addr, RUNTIME_PM_TZPC_GROUP, 0, 0, 0, 0, &res);
	dev_info(g->dev, "TZPC restore: a0 %#lx a1 %#lx\n", res.a0, res.a1);
	return res.a0 ? -EIO : 0;
}

/* secure SFR access through EL3 (Samsung's exynos_smc_readsfr & co) */
static int g3d_smc_sfr(struct exynos2200_g3d *g, phys_addr_t addr,
		       bool write, u32 val)
{
	struct arm_smccc_res res;

	dev_info(g->dev, "smc %s %pa\n", write ? "wr" : "rd", &addr);
	if (write)
		arm_smccc_smc(SMC_CMD_REG, SMC_REG_SFR_W(addr), val, 0, 0, 0, 0, 0,
			      &res);
	else
		arm_smccc_smc(SMC_CMD_REG, SMC_REG_SFR_R(addr), 0, 0, 0, 0, 0, 0,
			      &res);
	dev_info(g->dev, "smc %pa: a0 %#lx a1 %#lx a2 %#lx\n", &addr,
		 res.a0, res.a1, res.a2);
	return res.a0 ? -EIO : 0;
}

/* g3dcore_on_evt1_1 */
static int g3d_power_on(struct exynos2200_g3d *g)
{
	u32 v;
	int ret;

	g3d_status(g);

	/* the G3D rail first: the CMU below lives on it */
	dev_info(g->dev, "rail\n");
	writel(V_PWREN_G3D, g->pmu + (PMU_V_PWREN | PMU_SET_ATOMIC));
	ret = readl_poll_timeout(g->pmu + PMU_VGPIO_TX_MONITOR, v,
				 v & VGPIO_G3D_ACK, 10, 10000);
	if (ret) {
		dev_err(g->dev, "no rail ack (%08x)\n", v);
		return ret;
	}
	udelay(60);

	g3d_rmw(g, g->cmu, CMU_PLL_CON0_PLL_G3D, BIT(4), 0, "PLL_CON0");
	dev_info(g->dev, "PLL_CON1\n");
	writel(0x38000002, g->cmu + CMU_PLL_CON1_PLL_G3D);

	dev_info(g->dev, "PWRCTL_CTL2: read\n");
	v = readl(g->pwrctl + PWRCTL_CTL2);
	dev_info(g->dev, "PWRCTL_CTL2 %08x\n", v);
	writel((v & ~0x3f) | (v & BIT(5) ? 0x2a : 0x12), g->pwrctl + PWRCTL_CTL2);

	ret = readl_poll_timeout(g->pwrctl + PWRCTL_STATUS, v,
				 v & PWRCTL_GPU_READY, 10, 100000);
	dev_info(g->dev, "PWRCTL_STATUS %08x%s\n", v, ret ? " (timeout)" : "");
	if (ret)
		return ret;

	g3d_rmw(g, g->dd, DD_DUMP_CONFIG, BIT(0), BIT(0), "dd_dump_config");
	g3d_rmw(g, g->strmux, 0, BIT(0), BIT(0), "STR_MUX_CTRL");
	g3d_rmw(g, g->cmu, CMU_HCHGEN_CLKMUX_CORE, BIT(0), BIT(0), "HCHGEN_CLKMUX");

	g3d_status(g);
	ret = g3d_tz_restore(g);
	if (ret)
		return ret;

	/* g3dcore_cmu_init, first power-on only */
	dev_info(g->dev, "cmu_init\n");
	writel(SPARE_CTRL_G3D_INIT, g->pmu + (PMU_SPARE_CTRL | PMU_SET_ATOMIC));
	ret = readl_poll_timeout(g->pmu + PMU_SPARE_CTRL, v,
				 !(v & BIT(SPARE_CTRL_G3D_INIT)), 10, 100000);
	dev_info(g->dev, "SPARE_CTRL %08x%s\n", v, ret ? " (timeout)" : "");
	g3d_rmw(g, g->dd, DD_DUMP_CONFIG, BIT(0), BIT(0), "dd_dump_config");
	if (ret)
		return ret;

	/* GC stays in reset (bus timeouts -> SError) until released here */
	return g3d_smc_sfr(g, GPU_BASE + RSMU_HARD_RESETB_GC, true, 1);
}

/*
 * Samsung's unified firmware (RLC + CP + MEC, one signed image): copy it to
 * the reserved region, have EL2 verify it, then EL3 starts the RLC, which
 * autoloads the CP microcode from that image.
 */
static int g3d_copy_fw(struct exynos2200_g3d *g, const struct firmware **fwp)
{
	struct reserved_mem *rmem = g->fw_mem;
	const struct firmware *fw;
	void *p;
	int ret;

	ret = request_firmware(&fw, G3D_FW_NAME, g->dev);
	if (ret)
		return ret;
	if (fw->size > rmem->size) {
		release_firmware(fw);
		return -E2BIG;
	}

	/*
	 * EL2 hashes the image through a cacheable mapping: write it cacheable
	 * and clean+invalidate to PoC so no stale line survives anywhere.
	 */
	p = memremap(rmem->base, rmem->size, MEMREMAP_WB);
	if (!p) {
		release_firmware(fw);
		return -ENOMEM;
	}
	memcpy(p, fw->data, fw->size);
	memset(p + fw->size, 0, rmem->size - fw->size);
	dcache_clean_inval_poc((unsigned long)p, (unsigned long)p + rmem->size);
	memunmap(p);
	dev_info(g->dev, "fw: %zu bytes at %pa\n", fw->size, &rmem->base);
	*fwp = fw;
	return 0;
}

static int g3d_load_fw(struct exynos2200_g3d *g)
{
	struct reserved_mem *rmem = g->fw_mem;
	const struct firmware *fw;
	struct arm_smccc_res res;
	u32 cp, boot;
	int ret;

	ret = g3d_copy_fw(g, &fw);
	if (ret)
		return ret;

	arm_smccc_hvc(HVC_FID_VERIFY_SUBSYSTEM_FW, S2MPU_SUBSYS_G3D_TMR,
		      rmem->base, fw->size, rmem->size, 0, 0, 0, &res);
	dev_info(g->dev, "fw verify: a0 %#lx\n", res.a0);
	if (res.a0) {
		ret = -EIO;
		goto out;
	}

	/* let the GPU (and only it) at the verified region, as Samsung's imgloader does */
	arm_smccc_hvc(HVC_FID_REQUEST_FW_STAGE2_AP, S2MPU_SUBSYS_G3D_TMR, 0, 0, 0,
		      0, 0, 0, &res);
	dev_info(g->dev, "fw stage2 ap: a0 %#lx\n", res.a0);
	if (res.a0) {
		ret = -EIO;
		goto out;
	}

	arm_smccc_smc(SMC_CMD_G3D_FW_BOOT, 0, 0, 0, 0, 0, 0, 0, &res);
	dev_info(g->dev, "fw boot: a0 %#lx\n", res.a0);
	if (res.a0 && res.a0 != SMC_ALREADY_DONE) {
		ret = -EIO;
		goto out;
	}

	ret = readl_poll_timeout(g->gc + GC_RLC_RLCS_BOOTLOAD_STATUS, boot,
				 (boot & BOOTLOAD_COMPLETE) &&
				 !(cp = readl(g->gc + GC_CP_STAT)), 10, 1000000);
	dev_info(g->dev, "autoload: BOOTLOAD_STATUS %08x CP_STAT %08x%s\n",
		 boot, readl(g->gc + GC_CP_STAT), ret ? " (timeout)" : "");
	if (ret)
		goto out;

	/* Samsung's post-load settings (gfx_v10_0_fw_init, EVT1+) */
	writel(0x124d96db, g->gc + GC_GL2ACEM_BIN0);
	writel(0x0001b69a, g->gc + GC_GL2ACEM_LLC0_RD);
	writel(0x00000001, g->gc + GC_GL2ACEM_LLC_MTY_32DG);
	writel(0x00020020, g->gc + GC_SX_DEBUG_1);
out:
	release_firmware(fw);
	return ret;
}

/* Samsung's exynos-el2: page-table memory for EL2's stage-2 level 3 */
static int g3d_el2_init(struct exynos2200_g3d *g)
{
	struct arm_smccc_res res;

	if (!g->el2_lv3)
		return -ENOMEM;
	arm_smccc_hvc(HVC_FID_SET_EL2_LV3_TABLE_BUF, virt_to_phys(g->el2_lv3),
		      EL2_LV3_TABLE_BUF_SIZE, 0, 0, 0, 0, 0, &res);
	dev_info(g->dev, "EL2 lv3 table buf at %llx: a0 %#lx\n",
		 (u64)virt_to_phys(g->el2_lv3), res.a0);
	return res.a0 ? -EIO : 0;
}

/* EL2 (H-Arx) copies the tail of its RAM log into a page we hand it */
static int g3d_el2_log(struct exynos2200_g3d *g)
{
	struct arm_smccc_res res;
	char *buf, *line, *p;

	buf = (char *)get_zeroed_page(GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	arm_smccc_hvc(HVC_FID_GET_EL2_LOG_BUF, virt_to_phys(buf), 0, 0, 0, 0, 0,
		      0, &res);
	buf[PAGE_SIZE - 1] = '\0';
	dev_info(g->dev, "EL2 log (a0 %#lx):\n", res.a0);
	p = buf;
	while ((line = strsep(&p, "\n")))
		if (*line)
			pr_info("el2: %s\n", line);
	free_page((unsigned long)buf);
	return res.a0 ? -EIO : 0;
}

static int g3d_s2mpufd_init(struct exynos2200_g3d *g)
{
	size_t size = sizeof(struct s2mpu_fault_info) * S2MPU_INSTANCES;
	struct arm_smccc_res res;
	void *buf;

	/* handed to EL2 for good: never freed */
	buf = alloc_pages_exact(size, GFP_KERNEL | __GFP_ZERO);
	if (!buf)
		return -ENOMEM;
	arm_smccc_hvc(HVC_CMD_INIT_S2MPUFD, virt_to_phys(buf), S2MPU_INSTANCES,
		      sizeof(struct s2mpu_fault_info), 0, 0, 0, 0, &res);
	dev_info(g->dev, "S2MPUFD init (%zu bytes at %llx): a0 %#lx\n", size,
		 (u64)virt_to_phys(buf), res.a0);
	return res.a0 ? -EIO : 0;
}

/* bring-up access with plain 32-bit loads/stores */
static int g3d_peek_poke(struct exynos2200_g3d *g, phys_addr_t addr,
			 bool write, u32 val)
{
	void __iomem *p = ioremap(addr & ~3, 4);

	if (!p)
		return -ENOMEM;
	dev_info(g->dev, "%s %pa\n", write ? "wr" : "rd", &addr);
	if (write)
		writel(val, p);
	dev_info(g->dev, "%pa = %08x\n", &addr, readl(p));
	iounmap(p);
	return 0;
}

static int g3d_set_rate(struct exynos2200_g3d *g, unsigned int khz)
{
	return g->acpm->ops->dvfs.set_rate(g->acpm, G3D_ACPM_DVFS_CHAN, G3D_ACPM_DVFS_ID,
					   khz * 1000UL);
}

/* the lowest level at or above khz (the top one above them all) */
static unsigned int g3d_level_of(unsigned int khz)
{
	unsigned int i = 0;

	while (i + 1 < ARRAY_SIZE(g3d_levels_khz) && g3d_levels_khz[i] < khz)
		i++;
	return i;
}

/* the highest level allowed now: gov_max_khz, the thermal cap, 903 MHz without a temperature */
static unsigned int g3d_gov_top(struct exynos2200_g3d *g)
{
	unsigned int top = 0;

	while (top + 1 < ARRAY_SIZE(g3d_levels_khz) && g3d_levels_khz[top + 1] <= gov_max_khz &&
	       (gov_temp_c >= 0 || g3d_levels_khz[top + 1] <= G3D_SAFE_KHZ))
		top++;
	return min(top, g->gov_cap);
}

static bool g3d_boosting(struct exynos2200_g3d *g)
{
	return READ_ONCE(boost_khz) && ktime_before(ktime_get(), READ_ONCE(g->boost_until));
}

/* the lowest level wanted now: gov_min_khz, a touch boost still holding, a highspeed run (hs) */
static unsigned int g3d_gov_floor(struct exynos2200_g3d *g, bool hs)
{
	unsigned int f = g3d_level_of(READ_ONCE(gov_min_khz));
	unsigned int hk = READ_ONCE(highspeed_khz);

	if (g3d_boosting(g))
		f = max(f, g3d_level_of(READ_ONCE(boost_khz)));
	if (hs && hk)
		f = max(f, g3d_level_of(hk));
	return f;
}

/* to level lvl, with the GPU held idle (the GPU driver's quiesce), and the memory clock after it */
static int g3d_gov_set(struct exynos2200_g3d *g, unsigned int lvl)
{
	int ret;

	mutex_lock(&g3d_cb_lock);
	if (!g3d_quiesce_cb) {	/* no GPU driver: nothing to hold, nothing to gain */
		mutex_unlock(&g3d_cb_lock);
		return -ENODEV;
	}
	ret = g3d_quiesce_cb(g3d_busy_data, true);
	if (!ret)
		ret = g3d_set_rate(g, g3d_levels_khz[lvl]);
	g3d_quiesce_cb(g3d_busy_data, false);
	mutex_unlock(&g3d_cb_lock);
	if (ret) {
		dev_warn_ratelimited(g->dev, "DVFS %u kHz: %d\n", g3d_levels_khz[lvl], ret);
		return ret;
	}
	WRITE_ONCE(g->gov_level, lvl);
	gov_cur_khz = g3d_levels_khz[lvl];
	g3d_set_mif(g, gov_cur_khz);
	return 0;
}

static void g3d_gov_work(struct work_struct *w)
{
	struct exynos2200_g3d *g = container_of(w, struct exynos2200_g3d, gov_work);
	unsigned int busy = g->gov_busy * 100 / G3D_GOV_WINDOW;
	unsigned int lvl = g->gov_level, top;

	g->gov_busy = 0;
	if (++g->gov_windows >= G3D_GOV_TEMP_WINDOWS) {
		int t;

		g->gov_windows = 0;
		if (!g->acpm->ops->tmu.read_temp ||
		    g->acpm->ops->tmu.read_temp(g->acpm, G3D_ACPM_TMU_CHAN, G3D_TMU_TZ, &t) ||
		    t <= 0 || t > 150)
			t = -1;
		gov_temp_c = t;
		{
			char *p = tmu_temps;
			int z, zt;

			for (z = 0; z < 8; z++) {
				if (g->acpm->ops->tmu.read_temp(g->acpm, G3D_ACPM_TMU_CHAN, z, &zt))
					p += scnprintf(p, tmu_temps + sizeof(tmu_temps) - p, "- ");
				else
					p += scnprintf(p, tmu_temps + sizeof(tmu_temps) - p, "%d ", zt);
			}
		}
		if (t >= gov_hot_c && g->gov_cap)
			g->gov_cap--;		/* hot: one level lower */
		else if (t >= 0 && t < gov_hot_c - gov_hyst_c && g->gov_cap < ARRAY_SIZE(g3d_levels_khz) - 1)
			g->gov_cap++;		/* cooled down: allow one more */
	}
	top = g3d_gov_top(g);
	WRITE_ONCE(g->gov_top, top);
	if (!gov_enable)
		return;
	if (busy > 85)
		lvl += 2;
	else if (busy > 60)
		lvl++;
	else if (busy < 30 && lvl)
		lvl--;
	lvl = max(lvl, g3d_gov_floor(g, false));
	lvl = min(lvl, top);
	if (lvl == g->gov_level && gov_cur_khz)
		return;
	g3d_gov_set(g, lvl);
}

/* a touch or a highspeed run: up to the floor at once; never down (the window does that) */
static void g3d_gov_kick_work(struct work_struct *w)
{
	struct exynos2200_g3d *g = container_of(w, struct exynos2200_g3d, gov_kick);
	bool hs = test_and_clear_bit(G3D_HS_PENDING, &g->gov_flags);
	bool boost = g3d_boosting(g);
	unsigned int lvl;

	if (!gov_enable)
		return;
	lvl = min(g3d_gov_floor(g, hs), g3d_gov_top(g));
	if (lvl <= g->gov_level && gov_cur_khz)
		return;
	if (g3d_gov_set(g, lvl))
		return;
	if (boost)
		gov_boosts++;
	else if (hs)
		gov_highspeeds++;
}

/* the touch boost: every event of a touchscreen holds it boost_ms more */
static void g3d_boost_event(struct input_handle *handle, unsigned int type, unsigned int code, int value)
{
	struct exynos2200_g3d *g = handle->handler->private;
	unsigned int b = READ_ONCE(boost_khz);

	if (!b || type == EV_SYN)
		return;
	WRITE_ONCE(g->boost_until,
		   ktime_add_ms(ktime_get(), min(READ_ONCE(boost_ms), G3D_BOOST_MS_MAX)));
	if (READ_ONCE(g->gov_level) < min(g3d_level_of(b), READ_ONCE(g->gov_top)))
		queue_work(g->gov_wq, &g->gov_kick);
}

static int g3d_boost_connect(struct input_handler *handler, struct input_dev *dev,
			     const struct input_device_id *id)
{
	struct input_handle *handle;
	int ret;

	handle = kzalloc_obj(struct input_handle);
	if (!handle)
		return -ENOMEM;
	handle->dev = dev;
	handle->handler = handler;
	handle->name = "g3d-boost";
	ret = input_register_handle(handle);
	if (ret)
		goto free;
	ret = input_open_device(handle);
	if (ret)
		goto unregister;
	return 0;
unregister:
	input_unregister_handle(handle);
free:
	kfree(handle);
	return ret;
}

static void g3d_boost_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

/* touchscreens: multitouch positions */
static const struct input_device_id g3d_boost_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT | INPUT_DEVICE_ID_MATCH_ABSBIT,
		.evbit = { BIT_MASK(EV_ABS) },
		.absbit = { [BIT_WORD(ABS_MT_POSITION_X)] = BIT_MASK(ABS_MT_POSITION_X) },
	},
	{ }
};

static enum hrtimer_restart g3d_gov_tick(struct hrtimer *t)
{
	struct exynos2200_g3d *g = container_of(t, struct exynos2200_g3d, gov_timer);

	bool (*cb)(void *data);

	rcu_read_lock();
	cb = READ_ONCE(g3d_busy_cb);
	if (cb && cb(READ_ONCE(g3d_busy_data))) {
		unsigned int hk = READ_ONCE(highspeed_khz);

		g->gov_busy++;
		if (g->gov_run < G3D_HS_SAMPLES && ++g->gov_run == G3D_HS_SAMPLES && hk &&
		    READ_ONCE(g->gov_level) < min(g3d_level_of(hk), READ_ONCE(g->gov_top))) {
			set_bit(G3D_HS_PENDING, &g->gov_flags);
			queue_work(g->gov_wq, &g->gov_kick);
		}
	} else {
		g->gov_run = 0;
	}
	rcu_read_unlock();
	if (++g->gov_samples >= G3D_GOV_WINDOW) {
		g->gov_samples = 0;
		queue_work(g->gov_wq, &g->gov_work);
	}
	hrtimer_forward_now(t, ns_to_ktime(G3D_GOV_SAMPLE_NS));
	return HRTIMER_RESTART;
}

/* once the GPU is powered and its firmware runs */
static void g3d_gov_start(struct exynos2200_g3d *g)
{
	struct device_node *np;

	if (g->gov_running)
		return;
	np = of_find_compatible_node(NULL, NULL, "samsung,exynos2200-acpm-ipc");
	g->acpm = np ? devm_acpm_get_by_node(g->dev, np) : NULL;
	of_node_put(np);
	if (IS_ERR_OR_NULL(g->acpm)) {
		dev_warn(g->dev, "no ACPM, no GPU DVFS\n");
		g->acpm = NULL;
		return;
	}
	g->gov_wq = alloc_ordered_workqueue("g3d-gov", WQ_HIGHPRI);
	if (!g->gov_wq) {
		dev_warn(g->dev, "no workqueue, no GPU DVFS\n");
		return;
	}
	INIT_WORK(&g->gov_work, g3d_gov_work);
	INIT_WORK(&g->gov_kick, g3d_gov_kick_work);
	g->gov_cap = ARRAY_SIZE(g3d_levels_khz) - 1;
	g->gov_top = g3d_gov_top(g);
	hrtimer_setup(&g->gov_timer, g3d_gov_tick, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	g->gov_running = true;
	hrtimer_start(&g->gov_timer, ns_to_ktime(G3D_GOV_SAMPLE_NS), HRTIMER_MODE_REL);
	g->boost_handler = (struct input_handler) {
		.event = g3d_boost_event,
		.connect = g3d_boost_connect,
		.disconnect = g3d_boost_disconnect,
		.name = "g3d-boost",
		.id_table = g3d_boost_ids,
		.private = g,
	};
	if (input_register_handler(&g->boost_handler))
		dev_warn(g->dev, "no touch boost: the input handler did not register\n");
	else
		g->boost_registered = true;
	{
		int t = -1, ret = g->acpm->ops->tmu.read_temp ?
			g->acpm->ops->tmu.read_temp(g->acpm, G3D_ACPM_TMU_CHAN, G3D_TMU_TZ, &t) : -ENODEV;

		dev_info(g->dev, "GPU DVFS governor on, %u-%u kHz; G3D temperature %d C (%d); touch boost %u kHz for %u ms; highspeed %u kHz\n",
			 gov_min_khz, gov_max_khz, t, ret, g->boost_registered ? boost_khz : 0, boost_ms,
			 highspeed_khz);
	}
}

static void g3d_gov_stop(struct exynos2200_g3d *g)
{
	if (!g->gov_running)
		return;
	if (g->boost_registered)
		input_unregister_handler(&g->boost_handler);	/* no more touches */
	g->boost_registered = false;
	hrtimer_cancel(&g->gov_timer);				/* no more windows or busy runs */
	cancel_work_sync(&g->gov_work);
	cancel_work_sync(&g->gov_kick);
	destroy_workqueue(g->gov_wq);
	g->gov_wq = NULL;
	g->gov_running = false;
}

static ssize_t g3d_dbg_write(struct file *f, const char __user *ubuf,
			     size_t count, loff_t *ppos)
{
	struct exynos2200_g3d *g = file_inode(f)->i_private;
	char buf[96], op[5];
	unsigned long long addr;
	u32 val;
	int n, ret = 0;

	if (count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';

	if (sysfs_streq(buf, "on"))
		ret = g3d_power_on(g);
	else if (sysfs_streq(buf, "el2log"))
		ret = g3d_el2_log(g);
	else if (sysfs_streq(buf, "el2"))
		ret = g3d_el2_init(g);
	else if (sysfs_streq(buf, "s2mpufd"))
		ret = g3d_s2mpufd_init(g);
	else if (sysfs_streq(buf, "fw")) {
		ret = g3d_load_fw(g);
		if (!ret)
			g3d_gov_start(g);
	} else if (sysfs_streq(buf, "gov"))
		g3d_gov_start(g);
	else if (sysfs_streq(buf, "fwcopy")) {
		const struct firmware *fw;

		ret = g3d_copy_fw(g, &fw);
		if (!ret)
			release_firmware(fw);
	} else if (sscanf(buf, "%4s", op) == 1 &&
		   (!strcmp(op, "hvc") || !strcmp(op, "smc"))) {
		unsigned long a[5] = { };
		struct arm_smccc_res res;

		n = sscanf(buf + 4, "%lx %lx %lx %lx %lx", &a[0], &a[1], &a[2],
			   &a[3], &a[4]);
		if (n < 1)
			return -EINVAL;
		if (op[0] == 'h')
			arm_smccc_hvc(a[0], a[1], a[2], a[3], a[4], 0, 0, 0, &res);
		else
			arm_smccc_smc(a[0], a[1], a[2], a[3], a[4], 0, 0, 0, &res);
		dev_info(g->dev, "%s %lx(%lx %lx %lx %lx): %lx %lx %lx %lx\n",
			 op, a[0], a[1], a[2], a[3], a[4],
			 res.a0, res.a1, res.a2, res.a3);
	}
	else if (sysfs_streq(buf, "tz"))
		ret = g3d_tz_restore(g);
	else if (sysfs_streq(buf, "status"))
		g3d_status(g);
	else if ((n = sscanf(buf, "%4s %llx %x", op, &addr, &val)) >= 2 &&
		 (!strcmp(op, "rd") || (!strcmp(op, "wr") && n == 3)))
		ret = g3d_peek_poke(g, addr, op[0] == 'w', val);
	else if (n >= 2 &&
		 (!strcmp(op, "srd") || (!strcmp(op, "swr") && n == 3)))
		ret = g3d_smc_sfr(g, addr, op[1] == 'w', val);
	else
		return -EINVAL;

	return ret ?: count;
}

static const struct file_operations g3d_dbg_fops = {
	.open = simple_open,
	.write = g3d_dbg_write,
};

static void __iomem *g3d_map(struct platform_device *pdev, const char *name)
{
	struct resource *res;

	/* the PMU is shared with the syscon: map, don't claim */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!res)
		return IOMEM_ERR_PTR(-EINVAL);
	return devm_ioremap(&pdev->dev, res->start, resource_size(res)) ?:
	       IOMEM_ERR_PTR(-ENOMEM);
}

/* Samsung's own DT has no node for us: same addresses as our DT */
#define G3D_STOCK_TZPC	0x16c10204
static struct reserved_mem g3d_stock_fw_mem = {
	.name = "sgpu_rmem",
	.base = 0x8ff00000,
	.size = 0xe0000,
};
static const struct resource g3d_stock_res[] = {
	DEFINE_RES_MEM_NAMED(0x15860000, 0x10000, "pmu"),
	DEFINE_RES_MEM_NAMED(0x16c30000, 0x2000, "cmu"),
	DEFINE_RES_MEM_NAMED(0x16c60000, 0x1000, "dd"),
	DEFINE_RES_MEM_NAMED(0x16c80000, 0x1000, "strmux"),
	DEFINE_RES_MEM_NAMED(0x16cd0000, 0x1000, "pwrctl"),
	DEFINE_RES_MEM_NAMED(0x16e00000, 0x100000, "gc"),
};

static int exynos2200_g3d_probe(struct platform_device *pdev)
{
	struct exynos2200_g3d *g;

	g = devm_kzalloc(&pdev->dev, sizeof(*g), GFP_KERNEL);
	if (!g)
		return -ENOMEM;
	g->dev = &pdev->dev;

	g->pmu = g3d_map(pdev, "pmu");
	g->cmu = g3d_map(pdev, "cmu");
	g->dd = g3d_map(pdev, "dd");
	g->strmux = g3d_map(pdev, "strmux");
	g->pwrctl = g3d_map(pdev, "pwrctl");
	g->gc = g3d_map(pdev, "gc");
	if (IS_ERR(g->pmu) || IS_ERR(g->cmu) || IS_ERR(g->dd) ||
	    IS_ERR(g->strmux) || IS_ERR(g->pwrctl) || IS_ERR(g->gc))
		return -ENOMEM;

	if (!pdev->dev.of_node) {
		/* booted on Samsung's DT (no uniLoader): stock sgpu_rmem/DTZPC */
		g->fw_mem = &g3d_stock_fw_mem;
		g->tz_addr = G3D_STOCK_TZPC;
	} else {
		g->fw_mem = of_reserved_mem_lookup(of_parse_phandle(pdev->dev.of_node,
								    "memory-region", 0));
		if (!g->fw_mem)
			return -EINVAL;
		if (of_property_read_u32(pdev->dev.of_node, "samsung,tzpc-addr",
					 &g->tz_addr))
			return -EINVAL;
	}

	/* handed to EL2 for good: allocate while memory is unfragmented */
	g->el2_lv3 = alloc_pages_exact(EL2_LV3_TABLE_BUF_SIZE,
				       GFP_KERNEL | __GFP_ZERO);

	g3d_status(g);
	g->dbg = debugfs_create_file("exynos2200-g3d", 0200, NULL, g,
				     &g3d_dbg_fops);
	platform_set_drvdata(pdev, g);
	return 0;
}

static void exynos2200_g3d_remove(struct platform_device *pdev)
{
	struct exynos2200_g3d *g = platform_get_drvdata(pdev);

	g3d_gov_stop(g);
	debugfs_remove(g->dbg);
}

static void exynos2200_g3d_shutdown(struct platform_device *pdev)
{
	g3d_gov_stop(platform_get_drvdata(pdev));
}

static const struct of_device_id exynos2200_g3d_of_match[] = {
	{ .compatible = "samsung,exynos2200-g3d-power" },
	{ }
};
MODULE_DEVICE_TABLE(of, exynos2200_g3d_of_match);

static struct platform_driver exynos2200_g3d_driver = {
	.driver = {
		.name = "exynos2200-g3d",
		.of_match_table = exynos2200_g3d_of_match,
	},
	.probe = exynos2200_g3d_probe,
	.remove = exynos2200_g3d_remove,
	.shutdown = exynos2200_g3d_shutdown,
};
static int __init exynos2200_g3d_init(void)
{
	struct device_node *np;
	int ret;

	ret = platform_driver_register(&exynos2200_g3d_driver);
	if (ret)
		return ret;

	np = of_find_compatible_node(NULL, NULL, "samsung,exynos2200-g3d-power");
	of_node_put(np);
	if (!np && of_machine_is_compatible("samsung,s5e9925"))
		platform_device_register_simple("exynos2200-g3d", -1, g3d_stock_res,
						ARRAY_SIZE(g3d_stock_res));
	return 0;
}
module_init(exynos2200_g3d_init);

static void __exit exynos2200_g3d_exit(void)
{
	platform_driver_unregister(&exynos2200_g3d_driver);
}
module_exit(exynos2200_g3d_exit);

MODULE_DESCRIPTION("Exynos 2200 G3D power bring-up");
MODULE_LICENSE("GPL");
