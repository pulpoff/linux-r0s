// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 2200 DisplayPort bring-up (test driver, debugfs "exynos2200-dp").
 *
 * Steps, each a command written to debugfs:
 *   phy    power the Synopsys USBDP combo PHY up (Q-channel, PMU isolation, reset, SRAM
 *          firmware: hacen's phy-exynos2200-usbdp.c sequence, b0s-hacen 0006/0008)
 *   init   DP link: OSC Q-channel, SW reset, Samsung's dp_reg_init() with the USB-C pin
 *          assignment (TCA USB+DP2 for pin D), PLL lock
 *   dpcd   AUX: DPCD 0x000-0x00f
 *   edid   AUX I2C: EDID block 0
 * Register CAL: Samsung's dp_reg.c (GPL-2.0), unchanged apart from the b0s shim.
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include "dp_b0s.h"
#include "regs-dp.h"

int dp_reg_usbdrd_qch_en(u32 en);
void dp_reg_phy_init_setting(void);
void dp_regs_desc_init(void __iomem *regs, const char *name, enum dp_regs_type type,
		       unsigned int id);

static struct dp_device *the_dp;

struct dp_device *get_dp_drvdata(void)
{
	return the_dp;
}

static unsigned int dp_pin = PDIC_NOTIFY_DP_PIN_D;
module_param(dp_pin, uint, 0644);
MODULE_PARM_DESC(dp_pin, "USB-C DP pin assignment (1 A .. 6 F), from max77705_usbc");

/* ---- USBDP combo PHY power-up (hacen) ---- */

#define CMU_HSI0_BASE		0x10a00000UL
#define CMU_HSI0_QCH_CON_S_LINK	0x3064
#define PMU_USBDP_PHY_CTRL	0x730
/*
 * USB DRD HSP_MISC: which PHYs get the shared resistor tune. The USB 2 only DRD setup
 * (phy-exynos5-usbdrd, UTMI instance) leaves it on the eUSB PHY alone; without it the USBDP
 * PHY's rtune never runs and its DP lanes never answer a request.
 */
#define USBDRD_HSP_MISC		0x10aa0114UL
#define HSP_MISC_SET_REQ_IN2	BIT(4)
#define HSP_MISC_RES_TUNE	GENMASK(1, 0)
#define RES_TUNE_PHY1_PHY2	0x1

#define RST_CTRL		0x0000
#define CR_PARA_CON0		0x0004
#define CR_PARA_CON1		0x0008
#define CR_PARA_CON2		0x000c
#define CONFIG0			0x0100
#define CONFIG2			0x0108
#define SRAM_CON		0x0110
#define CONFIG0_RTUNE_REQ	BIT(23)
#define CONFIG0_RTUNE_ACK	BIT(24)
#define PHY_DP_CONFIG12		0x0234

#define RST_PHY_RESET		BIT(0)
#define RST_PHY_RESET_OVRD_EN	BIT(1)
#define RST_LANE0_RESET_N	BIT(4)
#define RST_LANE0_RESET_N_OVRD	BIT(5)
#define CON0_CR_PARA_SEL	BIT(0)
#define CON0_CR_PARA_ACK	BIT(4)
#define CON0_CR_PARA_CLK	BIT(8)
#define CON0_CR_PARA_ADDR(a)	(((a) & 0xffff) << 16)
#define CON1_CR_PARA_RD_EN	BIT(0)
#define CON2_CR_PARA_WR_EN	BIT(0)
#define CON2_CR_PARA_WR_DATA(d)	(((d) & 0xffff) << 16)
#define CONFIG0_ANA_PWR_EN	BIT(1)
#define CONFIG0_MPLLA_SSC_EN	BIT(21)
#define CONFIG2_TEST_POWERDOWN	BIT(24)
#define DP_TX_MPLL_EN_MASK	(0xf << 8)
#define SRAM_BYPASS		BIT(0)
#define SRAM_EXT_LD_DONE	BIT(1)
#define SRAM_INIT_DONE		BIT(2)
#define CR_LANE_TX(r)		((u16)(r))
#define CR_LANE_RX(r)		((u16)((r) + 0x0100))

static const u16 usbdp_fw_code[][2] = {
	{0xC005, 0x6044}, {0xC007, 0x04B3}, {0xC01B, 0x7000}, {0xC01C, 0x131A},
	{0xC023, 0x7000}, {0xC024, 0x1324}, {0xD31A, 0x034B}, {0xD31B, 0x0001},
	{0xD31C, 0x080F}, {0xD31D, 0x0020}, {0xD31E, 0x034D}, {0xD31F, 0xFFFF},
	{0xD320, 0x080F}, {0xD321, 0xFFFF}, {0xD322, 0x7000}, {0xD323, 0x001D},
	{0xD324, 0x080F}, {0xD325, 0x0020}, {0xD326, 0x034D}, {0xD327, 0xFFFF},
	{0xD328, 0x080F}, {0xD329, 0xFFFF}, {0xD32A, 0x1B42}, {0xD32B, 0xA003},
	{0xD32C, 0x7000}, {0xD32D, 0x002E}, {0xD32E, 0x7000}, {0xD32F, 0x0025},
	{0xD330, 0x7FFF}, {0xD331, 0x7FFF},
};

static void __iomem *ctrl;

static u32 rd(u32 off) { return readl(ctrl + off); }
static void wr(u32 val, u32 off) { writel(val, ctrl + off); }
static void rmw(u32 off, u32 clr, u32 set) { wr((rd(off) & ~clr) | set, off); }

static void cr_clk(int high)
{
	rmw(CR_PARA_CON0, CON0_CR_PARA_CLK, high ? CON0_CR_PARA_CLK : 0);
	udelay(1);
}

static void cr_port_clear(void)
{
	int i;

	wr(0, CR_PARA_CON1);
	wr(0, CR_PARA_CON2);
	wr(CON0_CR_PARA_SEL, CR_PARA_CON0);
	for (i = 0; i < 100; i++) {
		cr_clk(1);
		cr_clk(0);
		if (!(rd(CR_PARA_CON0) & CON0_CR_PARA_ACK))
			break;
	}
	rmw(CR_PARA_CON0, CON0_CR_PARA_CLK, 0);
}

static int cr_wait_ack(void)
{
	int i;

	for (i = 0; i < 10; i++) {
		cr_clk(1);
		if (rd(CR_PARA_CON0) & CON0_CR_PARA_ACK)
			return 0;
		cr_clk(0);
	}
	return -ETIMEDOUT;
}

static int cr_write(u16 addr, u16 data)
{
	u32 con2 = CON2_CR_PARA_WR_DATA(data) | CON2_CR_PARA_WR_EN;

	cr_port_clear();
	rmw(CR_PARA_CON0, CON0_CR_PARA_ADDR(0xffff), CON0_CR_PARA_ADDR(addr) | CON0_CR_PARA_CLK);
	cr_clk(0);
	wr(con2, CR_PARA_CON2);
	cr_clk(1);
	cr_clk(0);
	wr(con2 & ~CON2_CR_PARA_WR_EN, CR_PARA_CON2);
	return cr_wait_ack();
}

static u16 cr_read(u16 addr)
{
	cr_port_clear();
	rmw(CR_PARA_CON0, CON0_CR_PARA_ADDR(0xffff), CON0_CR_PARA_ADDR(addr) | CON0_CR_PARA_CLK);
	wr(CON1_CR_PARA_RD_EN, CR_PARA_CON1);
	cr_clk(0);
	cr_clk(1);
	wr(0, CR_PARA_CON1);
	cr_clk(0);
	cr_wait_ack();
	cr_clk(0);
	return (u16)(rd(CR_PARA_CON1) >> 16);
}

static int usbdp_phy_boot(struct dp_device *dp)
{
	void __iomem *cmu = ioremap(CMU_HSI0_BASE, 0x4000), *misc;
	struct regmap *pmu;
	unsigned int n, t;
	int ackmiss = 0;
	u16 cal = 0;
	u32 v;

	ctrl = dp->res.phy_regs;
	if (cmu) {
		v = readl(cmu + CMU_HSI0_QCH_CON_S_LINK);
		if (!(v & BIT(0))) {
			writel(v | BIT(1), cmu + CMU_HSI0_QCH_CON_S_LINK);
			udelay(10);
		}
		iounmap(cmu);
	}
	pmu = syscon_regmap_lookup_by_phandle(dp->dev->of_node, "samsung,pmu-syscon");
	if (!IS_ERR(pmu)) {
		regmap_update_bits(pmu, PMU_USBDP_PHY_CTRL, BIT(0), BIT(0));
		udelay(50);
	}

	rmw(RST_CTRL, RST_LANE0_RESET_N | RST_LANE0_RESET_N_OVRD, 0);
	rmw(RST_CTRL, 0, RST_PHY_RESET | RST_PHY_RESET_OVRD_EN);
	rmw(CONFIG0, 0, CONFIG0_MPLLA_SSC_EN);
	rmw(PHY_DP_CONFIG12, DP_TX_MPLL_EN_MASK, 0);
	rmw(CONFIG0, 0, CONFIG0_ANA_PWR_EN);
	rmw(CONFIG2, CONFIG2_TEST_POWERDOWN, 0);
	rmw(CR_PARA_CON0, 0, CON0_CR_PARA_SEL);
	rmw(SRAM_CON, SRAM_BYPASS | SRAM_EXT_LD_DONE, 0);
	udelay(30);
	rmw(RST_CTRL, RST_PHY_RESET, RST_PHY_RESET_OVRD_EN);
	rmw(RST_CTRL, RST_LANE0_RESET_N_OVRD, RST_LANE0_RESET_N);

	for (n = 0; n < 100; n++) {
		cr_clk(1);
		cr_clk(0);
		if (rd(SRAM_CON) & SRAM_INIT_DONE)
			break;
		udelay(1);
	}
	ackmiss += !!cr_write(0x31c5, 0x8000);
	ackmiss += !!cr_write(0x32c5, 0x8000);
	for (n = 0; n < ARRAY_SIZE(usbdp_fw_code); n++)
		ackmiss += !!cr_write(usbdp_fw_code[n][0], usbdp_fw_code[n][1]);
	cr_clk(1);
	rmw(SRAM_CON, 0, SRAM_EXT_LD_DONE);
	cr_clk(0);
	for (n = 0; n < 2000; n++) {
		for (t = 0; t < 8; t++) {
			cr_clk(1);
			cr_clk(0);
		}
		if (rd(SRAM_CON) & SRAM_INIT_DONE)
			break;
	}
	cr_port_clear();
	for (n = 0; n < 100; n++) {
		cal = cr_read(CR_LANE_RX(0x303e));
		if (cal & 0x2)
			break;
		mdelay(1);
	}
	cr_write(0x0022, (cr_read(0x0022) & ~(0x7 << 4)) | BIT(7) | (0x7 << 4));
	cr_write(CR_LANE_TX(0x10eb), cr_read(CR_LANE_TX(0x10eb)) | BIT(3) | (0x3 << 1));
	cr_write(CR_LANE_RX(0x1042), 0x0203);
	cr_write(CR_LANE_RX(0x1043), 0x0181);

	/* resistor tune for the USBDP PHY too */
	misc = ioremap(USBDRD_HSP_MISC, 4);
	if (misc) {
		v = readl(misc) & ~(HSP_MISC_RES_TUNE | HSP_MISC_SET_REQ_IN2);
		writel(v | FIELD_PREP(HSP_MISC_RES_TUNE, RES_TUNE_PHY1_PHY2), misc);
		iounmap(misc);
	}
	rmw(CONFIG0, 0, CONFIG0_RTUNE_REQ);
	for (n = 0; n < 100 && !(rd(CONFIG0) & CONFIG0_RTUNE_ACK); n++)
		udelay(10);
	rmw(CONFIG0, CONFIG0_RTUNE_REQ, 0);
	dev_info(dp->dev, "USBDP PHY: cal=%04x fw=%04x/%04x ackmiss=%d rtune %s\n", cal,
		 cr_read(0x2011), cr_read(0x2012), ackmiss, n < 100 ? "done" : "TIMEOUT");

	/*
	 * Type-C assist: stay in NC with the XA ack/timeout events enabled. Going through
	 * USB 3.1 first would make the later USB -> DP switch wait for the USB 3 controller
	 * to release its lanes, and dwc3 runs USB 2 only here.
	 */
	{
		void __iomem *tca = dp->res.phy_tca_regs;

		writel(0xffff, tca + 0x8);			/* TCA_INTR_STS */
		writel(readl(tca + 0x4) | 0x3, tca + 0x4);	/* TCA_INTR_EN: XA ack, XA timeout */
		dev_info(dp->dev, "TCA: TCPC %08x, STS %08x, EN %08x\n", readl(tca + 0x14),
			 readl(tca + 0x8), readl(tca + 0x4));
	}
	return 0;
}

/* ---- DP link ---- */

static int dp_link_init(struct dp_device *dp)
{
	dp->cal_res.pdic_notify_dp_conf = dp_pin;
	dp->cal_res.dp_sw_sel = 0;
	dp_reg_sw_reset(&dp->cal_res);
	dp_reg_init(&dp->cal_res);
	dev_info(dp->dev, "DP link init done (pin %c), PLL lock %u\n", 'A' + dp_pin - 1,
		 dp_read(SYSTEM_PLL_LOCK_CONTROL) & PLL_LOCK_STATUS);
	return 0;
}

/*
 * System Configuration Mode: the XBar is driven directly, without the USB/DP controller
 * handshake of the controller-synced mode (which never acks DP modes here).
 * conn: 1 USB, 2 DP pin C/E, 3 DP pin D/F.
 */
static void tca_sysmode(struct dp_device *dp, unsigned int conn)
{
	void __iomem *tca = dp->res.phy_tca_regs;

	writel(readl(tca + 0x34), tca + 0x18);		/* SYSMODE_CFG = GEN_STATUS */
	writel(readl(tca + 0x10) & ~0x3, tca + 0x10);	/* GCFG op_mode 0 */
	writel(readl(tca + 0x18) | BIT(3), tca + 0x18);	/* typec_disable */
	udelay(1);
	writel((readl(tca + 0x18) & ~0x3) | (conn & 3), tca + 0x18);
	udelay(1);
	writel(readl(tca + 0x18) | BIT(5), tca + 0x18);	/* typec_reset: all lane resets */
	udelay(10);
	writel(readl(tca + 0x18) & ~BIT(5), tca + 0x18);
	udelay(10);
	writel(readl(tca + 0x18) & ~BIT(3), tca + 0x18);
	mdelay(5);
	dev_info(dp->dev, "TCA sysmode %u: GCFG %08x SYSMODE %08x GEN %08x PSTATE %08x STS %08x\n",
		 conn, readl(tca + 0x10), readl(tca + 0x18), readl(tca + 0x34),
		 readl(tca + 0x30), readl(tca + 0x8));
}

static void dp_phy_log(struct dp_device *dp, const char *step)
{
	dev_info(dp->dev, "%s: DP_CONFIG11 %08x 12 %08x 13 %08x 19 %08x\n", step,
		 dp_phy_read(DP_CONFIG11), dp_phy_read(DP_CONFIG12),
		 dp_phy_read(DP_CONFIG13), dp_phy_read(DP_CONFIG19));
}

/*
 * dp_reg_init for pin D, step by step, stopping at the first handshake that fails.
 * "dpup [hbr]": 1.62 (default) or 2.7 Gbit/s.
 */
static u8 dp_rate = LINK_RATE_1_62Gbps;

static int dp_up(struct dp_device *dp, const char *arg)
{
	u32 lanes = DP_TX0_REQ_STATUS | DP_TX1_REQ_STATUS;
	int i;

	dp->cal_res.pdic_notify_dp_conf = PDIC_NOTIFY_DP_PIN_D;
	dp->cal_res.dp_sw_sel = 0;
	dp_reg_sw_reset(&dp->cal_res);
	dp_reg_set_osc_clk(40);
	dp_reg_usbdrd_qch_en(1);
	dp_reg_phy_init_setting();
	dp_phy_log(dp, "init setting");
	tca_sysmode(dp, 3);
	dp_phy_log(dp, "sysmode");
	dp_rate = strstr(arg, "hbr") ? LINK_RATE_2_7Gbps : LINK_RATE_1_62Gbps;
	dp_reg_phy_set_link_bw(&dp->cal_res, dp_rate);
	/* the lanes changed owner in the XBar: reset them again */
	dp_phy_write_mask(DP_CONFIG13, ~0, DP_TX0_RESET | DP_TX1_RESET);
	udelay(10);
	dp_phy_write_mask(DP_CONFIG13, 0, DP_TX0_RESET | DP_TX1_RESET);
	udelay(10);
	dp_phy_log(dp, "tx reset");
	dp_phy_write_mask(DP_CONFIG13, 0, DP_TX0_DISABLE | DP_TX1_DISABLE);
	dp_phy_write_mask(DP_CONFIG19, 0, DPALT_DISABLE_ACK);
	dp_phy_write_mask(DP_CONFIG12, ~0, DP_TX0_WIDTH | DP_TX1_WIDTH);
	dp_phy_write_mask(DP_CONFIG12, ~0, DP_TX0_MPLL_EN | DP_TX1_MPLL_EN);
	dp_phy_log(dp, "lanes on");
	dp_phy_write_mask(DP_CONFIG12, ~0, lanes);
	for (i = 0; i < 100 && (dp_phy_read(DP_CONFIG12) & lanes); i++)
		udelay(50);
	dp_phy_log(dp, "mpll req");
	if (dp_phy_read(DP_CONFIG12) & lanes)
		return -ETIMEDOUT;
	for (i = 0; i < 100 && !(dp_read(SYSTEM_PLL_LOCK_CONTROL) & PLL_LOCK_STATUS); i++)
		udelay(100);
	if (!(dp_read(SYSTEM_PLL_LOCK_CONTROL) & PLL_LOCK_STATUS)) {
		dev_err(dp->dev, "DP PLL not locked\n");
		return -ETIMEDOUT;
	}
	dp_reg_gf_clk_mux_sel_tx();
	dp_reg_phy_post_init(&dp->cal_res);
	/* post_init only parks TX2/TX3 (P3): TX0/TX1 still need P0 to drive the lanes */
	dp_phy_write_mask(DP_CONFIG11, 0, DP_TX0_PSTATE | DP_TX1_PSTATE);
	dp_phy_write_mask(DP_CONFIG12, ~0, lanes);
	for (i = 0; i < 100 && (dp_phy_read(DP_CONFIG12) & lanes); i++)
		udelay(50);
	dp_phy_log(dp, "TX0/1 P0");
	dp_reg_function_enable();
	dp_reg_sw_function_en(1);
	dp_reg_set_lane_map_config(&dp->cal_res);
	dev_info(dp->dev, "DP link up (pin D, %s), PHY_DATAPATH %08x\n",
		 dp_rate == LINK_RATE_2_7Gbps ? "HBR" : "RBR", dp_read(PCS_SNPS_PHY_DATAPATH_CONTROL));
	return 0;
}

/*
 * Link training at the PHY's current rate (RBR after dpup), 2 lanes (pin D): TPS1 clock
 * recovery with the sink's swing/pre-emphasis requests, then TPS2/TPS3 equalization.
 */
static int dp_train(struct dp_device *dp)
{
	u8 v[4], st[3], adj[2], sw[2] = { 0, 0 }, pe[2] = { 0, 0 }, caps[4];
	int i, try, tps3;

	if (dp_reg_dpcd_read(&dp->cal_res, 0x000, 4, caps))
		return -EIO;
	tps3 = caps[2] & 0x40;
	v[0] = 0x01;			/* SET_POWER: D0 (DP->HDMI converters keep TMDS off before) */
	dp_reg_dpcd_write(&dp->cal_res, 0x600, 1, v);
	usleep_range(1000, 1100);
	dp_reg_set_lane_count(2);
	dp_write_mask(SST1_MAIN_CONTROL, 1, ENHANCED_MODE);
	v[0] = dp_rate;			/* LINK_BW_SET: 0x06 1.62, 0x0a 2.7 Gbit/s */
	v[1] = 0x82;			/* 2 lanes, enhanced framing */
	dp_reg_dpcd_write_burst(&dp->cal_res, 0x100, 2, v);

	dp_reg_set_training_pattern(TRAINING_PATTERN_1);
	v[0] = 0x21;
	dp_reg_dpcd_write(&dp->cal_res, 0x102, 1, v);
	for (try = 0; try < 10; try++) {
		dp_reg_set_voltage_and_pre_emphasis(&dp->cal_res, sw, pe);
		for (i = 0; i < 2; i++)
			v[i] = (pe[i] << 3) | sw[i] | (sw[i] == 3 ? 0x04 : 0) | (pe[i] == 3 ? 0x20 : 0);
		v[2] = v[3] = 0;
		dp_reg_dpcd_write_burst(&dp->cal_res, 0x103, 4, v);
		usleep_range(400, 500);
		dp_reg_dpcd_read(&dp->cal_res, 0x202, 3, st);
		dp_reg_dpcd_read(&dp->cal_res, 0x206, 2, adj);
		dev_info(dp->dev, "CR %d: sw %d/%d pe %d/%d status %02x %02x %02x adj %02x\n", try,
			 sw[0], sw[1], pe[0], pe[1], st[0], st[1], st[2], adj[0]);
		if ((st[0] & 0x11) == 0x11)
			break;
		sw[0] = adj[0] & 3; pe[0] = (adj[0] >> 2) & 3;
		sw[1] = (adj[0] >> 4) & 3; pe[1] = (adj[0] >> 6) & 3;
	}
	if ((st[0] & 0x11) != 0x11)
		goto fail;

	dp_reg_set_training_pattern(tps3 ? TRAINING_PATTERN_3 : TRAINING_PATTERN_2);
	v[0] = tps3 ? 0x23 : 0x22;
	dp_reg_dpcd_write(&dp->cal_res, 0x102, 1, v);
	for (try = 0; try < 6; try++) {
		dp_reg_set_voltage_and_pre_emphasis(&dp->cal_res, sw, pe);
		for (i = 0; i < 2; i++)
			v[i] = (pe[i] << 3) | sw[i] | (sw[i] == 3 ? 0x04 : 0) | (pe[i] == 3 ? 0x20 : 0);
		v[2] = v[3] = 0;
		dp_reg_dpcd_write_burst(&dp->cal_res, 0x103, 4, v);
		usleep_range(400, 500);
		dp_reg_dpcd_read(&dp->cal_res, 0x202, 3, st);
		dp_reg_dpcd_read(&dp->cal_res, 0x206, 2, adj);
		dev_info(dp->dev, "EQ %d: sw %d/%d pe %d/%d status %02x %02x %02x adj %02x\n", try,
			 sw[0], sw[1], pe[0], pe[1], st[0], st[1], st[2], adj[0]);
		if (st[0] == 0x77 && (st[2] & 0x01))
			break;
		sw[0] = adj[0] & 3; pe[0] = (adj[0] >> 2) & 3;
		sw[1] = (adj[0] >> 4) & 3; pe[1] = (adj[0] >> 6) & 3;
	}
	if (!(st[0] == 0x77 && (st[2] & 0x01)))
		goto fail;

	dp_reg_set_training_pattern(NORAMAL_DATA);
	v[0] = 0x00;
	dp_reg_dpcd_write(&dp->cal_res, 0x102, 1, v);
	dev_info(dp->dev, "link trained: %s x2\n", dp_rate == LINK_RATE_2_7Gbps ? "HBR" : "RBR");
	return 0;
fail:
	dp_reg_set_training_pattern(NORAMAL_DATA);
	v[0] = 0x00;
	dp_reg_dpcd_write(&dp->cal_res, 0x102, 1, v);
	dev_err(dp->dev, "link training failed\n");
	return -EIO;
}

/* BIST colour bar: "bist [720|1080|1080p60]": 720p60, 1080p30 (RBR x2), 1080p60 (HBR x2) */
static int dp_bist(struct dp_device *dp, const char *arg)
{
	videoformat v = strstr(arg, "1080p60") ? V1920X1080P60 :
			strstr(arg, "1080") ? V1920X1080P30 : V1280X720P60;

	struct infoframe avi = { .type_code = INFOFRAME_PACKET_TYPE_AVI,
				 .version_number = AVI_INFOFRAME_VERSION,
				 .length = AVI_INFOFRAME_LENGTH };

	dp_write_mask(SST1_VIDEO_ENABLE, 0, VIDEO_EN);
	dp->cur_video = v;
	dp_reg_set_bist_video_config(&dp->cal_res, v, BPC_8, COLOR_BAR, VESA_RANGE);
	/* AVI InfoFrame for the DP->HDMI converter: RGB, active format present, VIC */
	avi.data[0] = ACTIVE_FORMAT_INFOMATION_PRESENT;
	avi.data[1] = ACITVE_PORTION_ASPECT_RATIO;
	avi.data[3] = supported_videos[v].vic;
	dp_reg_set_avi_infoframe(avi);
	/* stream valid forced on: without it the sink gets an invalid (blank) stream */
	dp_reg_set_video_bist_mode(1);
	dp_reg_start();
	dev_info(dp->dev, "BIST colour bar %s on\n", supported_videos[v].name);
	return 0;
}

/*
 * DECON2 (the DP-only DECON, 0x19f02000) in video mode with only the blender background
 * colour, out through DPIF0 to the DP link: the pixel stream and its clock for SST1.
 * Sequence after the vendor decon_reg_init()/decon_reg_start() for out_type DP0.
 */
#define DECON2_BASE		0x19f02000UL
#define DECON_SUB_DPIF0		(0x19f20000UL + 0xc000)
#define D_GLOBAL_CON		0x0020
#define  GC_RUN_STATUS		BIT(4)
#define  GC_DECON_EN		BIT(1)
#define  GC_DECON_EN_F		BIT(0)
#define  GC_OP_MODE_CMD		BIT(8)
#define D_TRIG_CON		0x0030
#define D_SHD_REG_UP_REQ	0x0050
#define D_INT_PEND		0x0070
#define D_DATA_PATH_CON		0x0200
#define D_SRAM_EN_OF_PRI_0	0x0210
#define D_BLD_BG_SIZE		0x0220
#define D_BLD_BG_COLOR_0	0x0224
#define D_BLD_BG_COLOR_1	0x0228
#define D_OF_SIZE_0		0x0290
#define D_OF_TH_TYPE		0x029c
#define D_OF_PIXEL_ORDER	0x02a0
#define D_OF_LEVEL		0x02b0
#define D_OF_LAT_MON		0x02b8
#define D_EWR_CON		0x0300
#define DECON_WIN_BASE		0x19f10000UL	/* windows, shared by all DECONs */
#define DECON2_WINCON		0x19f50000UL	/* DECON2's per-window enable/channel */
#define D_WIN(n)		((n) * 0x1000)

static int decon2_up(struct dp_device *dp, const char *arg)
{
	void __iomem *d = ioremap(DECON2_BASE, 0x1000);
	void __iomem *dpif = ioremap(DECON_SUB_DPIF0, 0x100);
	void __iomem *win = ioremap(DECON_WIN_BASE, 0x10000);
	void __iomem *wincon = ioremap(DECON2_WINCON, 0x10000);
	unsigned int rgb = 0x00ff00;	/* green unless "decon2 <rrggbb>" */
	u32 w = 1920, h = 1080, v;
	int ret = 0, i;

	if (!d || !dpif) {
		ret = -ENOMEM;
		goto out;
	}
	if (strlen(arg) > 7)
		ret = kstrtouint(arg + 7, 16, &rgb);
	if (ret)
		goto out;
	dev_info(dp->dev, "DECON2 before: GLOBAL %08x TRIG %08x PATH %08x SRAM %08x DPIF0 %08x\n",
		 readl(d + D_GLOBAL_CON), readl(d + D_TRIG_CON), readl(d + D_DATA_PATH_CON),
		 readl(d + D_SRAM_EN_OF_PRI_0), readl(dpif));

	writel(readl(d + D_EWR_CON) | BIT(0), d + D_EWR_CON);
	writel(readl(d + D_SRAM_EN_OF_PRI_0) | BIT(20) | BIT(24) | BIT(28), d + D_SRAM_EN_OF_PRI_0);
	writel(readl(d + D_GLOBAL_CON) & ~GC_OP_MODE_CMD, d + D_GLOBAL_CON);	/* video mode */
	writel((h << 16) | w, d + D_BLD_BG_SIZE);
	/* 10 bit per component: A in COLOR_0[23:16], R in [9:0]; G in COLOR_1[25:16], B [9:0] */
	writel((0xff << 16) | (((rgb >> 16) & 0xff) << 2), d + D_BLD_BG_COLOR_0);
	writel((((rgb >> 8) & 0xff) << 18) | ((rgb & 0xff) << 2), d + D_BLD_BG_COLOR_1);
	writel(readl(d + D_OF_LAT_MON) | BIT(28), d + D_OF_LAT_MON);
	writel((readl(d + D_TRIG_CON) & ~(BIT(0) | (3 << 24) | BIT(4))) | BIT(0) | (3 << 24) | BIT(4),
	       d + D_TRIG_CON);				/* HW trigger, from none, masked */
	writel(readl(d + D_OF_PIXEL_ORDER) & ~(7 << 4), d + D_OF_PIXEL_ORDER);	/* RGB */
	writel((readl(d + D_DATA_PATH_CON) & ~0xff) | BIT(3), d + D_DATA_PATH_CON);	/* OUTIF DPIF */
	writel(2 << 1, dpif);				/* DPIF0 <- DECON2 */
	writel((h << 16) | w, d + D_OF_SIZE_0);
	writel(5, d + D_OF_TH_TYPE);			/* 1H */
	/*
	 * Window 7 (DECON0 uses window 2) as a full-screen colormap window: DECON2 never
	 * starts a frame with the blender background alone. Blend setup as DECON0's window 2.
	 */
	if (win) {
		writel(0x00000d02, win + D_WIN(7) + 0x04);	/* FUNC_CON_0 */
		writel(0x01000100, win + D_WIN(7) + 0x08);	/* FUNC_CON_1 */
		writel(0, win + D_WIN(7) + 0x0c);
		writel(((h - 1) << 16) | (w - 1), win + D_WIN(7) + 0x10);
		writel((0xff << 16) | (((rgb >> 16) & 0xff) << 2), win + D_WIN(7) + 0x14);
		writel((((rgb >> 8) & 0xff) << 18) | ((rgb & 0xff) << 2), win + D_WIN(7) + 0x18);
		writel(20, win + D_WIN(7) + 0x1c);		/* START_TIME_CON */
		writel(BIT(1) | BIT(0), wincon + D_WIN(7));	/* mapcolor, enable */
	}
	writel(readl(d + D_GLOBAL_CON) & ~GC_DECON_EN_F, d + D_GLOBAL_CON);
	writel(~0, d + D_INT_PEND);

	/* start: DP's LH P-channel on, DECON on, shadow update */
	dp_write_mask(SYSTEM_SST1_FUNCTION_ENABLE, 1, SST1_LH_PWR_ON);
	writel(readl(d + D_GLOBAL_CON) | GC_DECON_EN | GC_DECON_EN_F, d + D_GLOBAL_CON);
	writel(BIT(31) | BIT(7), d + D_SHD_REG_UP_REQ);
	for (i = 0; i < 200 && !((v = readl(d + D_GLOBAL_CON)) & GC_RUN_STATUS); i++)
		udelay(10);
	dev_info(dp->dev, "DECON2 %s: GLOBAL %08x PATH %08x OF_LEVEL %08x INT %08x DPIF0 %08x SST1 %08x\n",
		 (v & GC_RUN_STATUS) ? "running" : "NOT running", v, readl(d + D_DATA_PATH_CON),
		 readl(d + D_OF_LEVEL), readl(d + D_INT_PEND), readl(dpif),
		 dp_read(SYSTEM_SST1_FUNCTION_ENABLE));
	if (!(v & GC_RUN_STATUS))
		ret = -ETIMEDOUT;
out:
	if (wincon)
		iounmap(wincon);
	if (win)
		iounmap(win);
	if (dpif)
		iounmap(dpif);
	if (d)
		iounmap(d);
	return ret;
}

/* DP stream from DECON (not BIST): "video [1080p60|1080|720]" */
static int dp_video(struct dp_device *dp, const char *arg)
{
	videoformat v = strstr(arg, "1080p60") ? V1920X1080P60 :
			strstr(arg, "1080") ? V1920X1080P30 : V1280X720P60;
	struct infoframe avi = { .type_code = INFOFRAME_PACKET_TYPE_AVI,
				 .version_number = AVI_INFOFRAME_VERSION,
				 .length = AVI_INFOFRAME_LENGTH };

	dp_write_mask(SST1_VIDEO_ENABLE, 0, VIDEO_EN);
	dp_write_mask(SST1_MAIN_FIFO_CONTROL, ~0, CLEAR_MAPI_FIFO | CLEAR_PIXEL_MAPPING_FIFO);
	dp_reg_set_video_bist_mode(0);
	dp->cur_video = v;
	dp_reg_set_video_config(&dp->cal_res, v, BPC_8, VESA_RANGE);
	avi.data[0] = ACTIVE_FORMAT_INFOMATION_PRESENT;
	avi.data[1] = ACITVE_PORTION_ASPECT_RATIO;
	avi.data[3] = supported_videos[v].vic;
	dp_reg_set_avi_infoframe(avi);
	dp_reg_start();
	dev_info(dp->dev, "DP video %s from DECON\n", supported_videos[v].name);
	return 0;
}

static ssize_t dp_dbg_write(struct file *f, const char __user *ubuf, size_t len, loff_t *pos)
{
	struct dp_device *dp = f->private_data;
	char buf[32];
	u8 d[128];
	int ret = 0, i;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;

	if (sysfs_streq(buf, "phy")) {
		ret = usbdp_phy_boot(dp);
	} else if (sysfs_streq(buf, "init")) {
		ret = dp_link_init(dp);
	} else if (sysfs_streq(buf, "tcadump")) {
		void __iomem *tca = dp->res.phy_tca_regs;

		dev_info(dp->dev, "TCA GCFG %08x TCPC %08x SYSMODE %08x CFG0 %08x CFG1 %08x DBG0 %08x DBG1 %08x PSTATE %08x GEN %08x STS %08x\n",
			 readl(tca + 0x10), readl(tca + 0x14), readl(tca + 0x18), readl(tca + 0x20),
			 readl(tca + 0x24), readl(tca + 0x28), readl(tca + 0x2c), readl(tca + 0x30),
			 readl(tca + 0x34), readl(tca + 0x8));
	} else if (!strncmp(buf, "cfg0 ", 5)) {
		/* TCA_CTRLSYNCMODE_CFG0 value: "cfg0 <hex>" (bit 8/9 USB/DP handshake, 12/13 ack bypass) */
		unsigned long v;

		if (!kstrtoul(buf + 5, 16, &v))
			writel(v, dp->res.phy_tca_regs + 0x20);
	} else if (sysfs_streq(buf, "pis")) {
		/* Samsung's DP side of the PHY before the TCA switch */
		dp_reg_usbdrd_qch_en(1);
		dp_reg_phy_init_setting();
		dev_info(dp->dev, "phy init setting: DP_CONFIG11 %08x 12 %08x 13 %08x 19 %08x\n",
			 dp_phy_read(DP_CONFIG11), dp_phy_read(DP_CONFIG12),
			 dp_phy_read(DP_CONFIG13), dp_phy_read(DP_CONFIG19));
	} else if (!strncmp(buf, "tca ", 4)) {
		/* TCA alone: "tca <mux>" (0 NC, 1 USB31, 2 DP4, 3 USB31+DP2) */
		void __iomem *tca = dp->res.phy_tca_regs;
		unsigned int mux = buf[4] - '0';

		dev_info(dp->dev, "TCA CLK_RST %08x\n", readl(tca + 0x0));
		writel(readl(tca + 0x10) | 0x1, tca + 0x10);	/* controller-synced mode */
		writel(0xffff, tca + 0x8);
		writel(readl(tca + 0x4) | 0x3, tca + 0x4);
		writel((readl(tca + 0x14) & ~0xf) | (mux & 3) | 0x10, tca + 0x14);
		for (i = 0; i < 10000; i++) {
			if (readl(tca + 0x8) & 0x3)
				break;
			usleep_range(1000, 1100);
		}
		dev_info(dp->dev, "TCA mux %u: %s after %d ms, TCPC %08x STS %08x\n", mux,
			 readl(tca + 0x8) & 0x1 ? "ACK" : readl(tca + 0x8) & 0x2 ? "TIMEOUT" : "nothing",
			 i, readl(tca + 0x14), readl(tca + 0x8));
		writel(0xffff, tca + 0x8);
	} else if (!strncmp(buf, "sysmode ", 8)) {
		tca_sysmode(dp, buf[8] - '0');
	} else if ((buf[0] == 'p' || buf[0] == 't') && (buf[1] == 'w' || buf[1] == 'r') &&
		   buf[2] == ' ') {
		/* "pr <off>", "pw <off> <val>": PHY control; "tr"/"tw": TCA (hex) */
		void __iomem *b = buf[0] == 'p' ? dp->res.phy_regs : dp->res.phy_tca_regs;
		unsigned int off, val;

		if (buf[1] == 'w' && sscanf(buf + 3, "%x %x", &off, &val) == 2)
			writel(val, b + off);
		else if (sscanf(buf + 3, "%x", &off) != 1)
			return -EINVAL;
		dev_info(dp->dev, "%c %03x = %08x\n", buf[0], off, readl(b + off));
	} else if (buf[0] == 'm' && (buf[1] == 'w' || buf[1] == 'r') && buf[2] == ' ') {
		/* "mr <phys>", "mw <phys> <val>": one 32-bit register anywhere (hex) */
		unsigned int pa, val;
		void __iomem *va;

		if (sscanf(buf + 3, "%x %x", &pa, &val) < 1 || (pa & 3))
			return -EINVAL;
		va = ioremap(pa, 4);
		if (!va)
			return -ENOMEM;
		if (buf[1] == 'w')
			writel(val, va);
		dev_info(dp->dev, "m %08x = %08x\n", pa, readl(va));
		iounmap(va);
	} else if (!strncmp(buf, "cr ", 3)) {
		/* "cr <addr> [count]": PHY CR registers, 8 per line (hex) */
		unsigned int a, n = 8, k;
		u16 v[8];

		if (sscanf(buf + 3, "%x %x", &a, &n) < 1)
			return -EINVAL;
		ctrl = dp->res.phy_regs;
		for (i = 0; i < n; i += 8) {
			for (k = 0; k < 8; k++)
				v[k] = cr_read(a + i + k);
			dev_info(dp->dev, "cr %04x: %04x %04x %04x %04x %04x %04x %04x %04x\n",
				 a + i, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]);
		}
		cr_port_clear();
	} else if (sysfs_streq(buf, "phydump")) {
		/* defined registers only: the holes fault */
		static const u16 r[][2] = { { 0x0, 0xc }, { 0x100, 0x178 }, { 0x200, 0x250 } };
		int j;

		for (j = 0; j < ARRAY_SIZE(r); j++)
			for (i = r[j][0]; i <= r[j][1]; i += 4)
				dev_info(dp->dev, "PHY %03x: %08x\n", i, dp_phy_read(i));
	} else if (sysfs_streq(buf, "train")) {
		ret = dp_train(dp);
	} else if (!strncmp(buf, "decon2", 6)) {
		ret = decon2_up(dp, buf);
	} else if (!strncmp(buf, "video", 5)) {
		ret = dp_video(dp, buf);
	} else if (!strncmp(buf, "bist", 4)) {
		ret = dp_bist(dp, buf);
	} else if (!strncmp(buf, "dpup", 4)) {
		ret = dp_up(dp, buf);
	} else if (!strncmp(buf, "dpcdw ", 6)) {
		/* "dpcdw <addr> <val>": one DPCD byte (hex) */
		unsigned int a, val;

		if (sscanf(buf + 6, "%x %x", &a, &val) != 2)
			return -EINVAL;
		d[0] = val;
		ret = dp_reg_dpcd_write(&dp->cal_res, a, 1, d);
		dp_reg_dpcd_read(&dp->cal_res, a, 1, d);
		dev_info(dp->dev, "DPCD %05x <- %02x (%d), reads %02x\n", a, val, ret, d[0]);
	} else if (!strncmp(buf, "dpcd", 4)) {
		/* "dpcd [addr]": 16 bytes from DPCD addr (hex, default 0) */
		unsigned int a = 0;

		if (buf[4] == ' ' && sscanf(buf + 5, "%x", &a) != 1)
			return -EINVAL;
		ret = dp_reg_dpcd_read(&dp->cal_res, a, 16, d);
		dev_info(dp->dev, "DPCD %05x (%d): %*ph\n", a, ret, 16, d);
	} else if (sysfs_streq(buf, "edid")) {
		ret = dp_reg_edid_read(&dp->cal_res, 0, 128, d);
		for (i = 0; i < 128; i += 32)
			dev_info(dp->dev, "EDID %02x (%d): %*ph\n", i, ret, 32, d + i);
	} else {
		return -EINVAL;
	}
	return ret ? ret : len;
}

static const struct file_operations dp_dbg_fops = {
	.open = simple_open,
	.write = dp_dbg_write,
};

static int exynos2200_dp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dp_device *dp;
	struct clk *clk;

	dp = devm_kzalloc(dev, sizeof(*dp), GFP_KERNEL);
	if (!dp)
		return -ENOMEM;
	dp->dev = dev;
	mutex_init(&dp->cal_res.aux_lock);

	dp->res.link_regs = devm_platform_ioremap_resource_byname(pdev, "link");
	dp->res.phy_regs = devm_platform_ioremap_resource_byname(pdev, "phy");
	dp->res.phy_tca_regs = devm_platform_ioremap_resource_byname(pdev, "tca");
	if (IS_ERR(dp->res.link_regs) || IS_ERR(dp->res.phy_regs) || IS_ERR(dp->res.phy_tca_regs))
		return -ENOMEM;
	dp_regs_desc_init(dp->res.link_regs, "link", REGS_LINK, SST1);
	dp_regs_desc_init(dp->res.phy_regs, "phy", REGS_PHY, SST1);
	dp_regs_desc_init(dp->res.phy_tca_regs, "tca", REGS_PHY_TCA, SST1);

	clk = devm_clk_get_optional_enabled(dev, "osc");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "osc clock\n");

	the_dp = dp;
	platform_set_drvdata(pdev, dp);
	debugfs_create_file("exynos2200-dp", 0200, NULL, dp, &dp_dbg_fops);
	dev_info(dev, "DP test driver ready (osc %lu Hz)\n", clk ? clk_get_rate(clk) : 0);
	return 0;
}

static void exynos2200_dp_remove(struct platform_device *pdev)
{
	debugfs_lookup_and_remove("exynos2200-dp", NULL);
	the_dp = NULL;
}

static const struct of_device_id exynos2200_dp_of_match[] = {
	{ .compatible = "samsung,exynos2200-dp" },
	{ }
};
MODULE_DEVICE_TABLE(of, exynos2200_dp_of_match);

static struct platform_driver exynos2200_dp_driver = {
	.probe = exynos2200_dp_probe,
	.remove = exynos2200_dp_remove,
	.driver = {
		.name = "exynos2200-dp",
		.of_match_table = exynos2200_dp_of_match,
	},
};
module_platform_driver(exynos2200_dp_driver);

MODULE_DESCRIPTION("Exynos 2200 DisplayPort bring-up");
MODULE_LICENSE("GPL");
