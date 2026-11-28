// SPDX-License-Identifier: GPL-2.0
/*
 * Exynos 2200 (S5E9925) Synopsys USBDP combo PHY bring-up, USB mode.
 * By hacen (b0s port), from the vendor sequence; resistor tune request added.
 *
 * Follows the vendor phy_exynos_snps_usbdp_phy_enable() sequence (RAM mode):
 * CR_PARA control port at 0x10ad0000, Type-C assist (TCA) block at 0x10ae0000.
 * Called from the PIPE3 instance init of phy-exynos5-usbdrd; the DWC3 core
 * soft reset needs the pipe clock that this PHY's PLL provides.
 *
 * DT node (compatible "samsung,exynos2200-usbdp-phy"), referenced from the USB
 * DRD PHY by "samsung,usbdp-phy":
 *   reg / reg-names     "ctrl" (CR_PARA control), "tca" (Type-C assist)
 *   samsung,pmu-syscon  PMU (USBDP isolation at 0x730)
 *   samsung,cmu-hsi0    CMU_HSI0 (Q-channel of the USB link at 0x3064)
 */
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/printk.h>
#include <linux/regmap.h>

#define CMU_HSI0_QCH_CON_S_LINK	0x3064
#define PMU_USBDP_PHY_CTRL	0x730

/* CR_PARA control block */
#define RST_CTRL		0x0000
#define CR_PARA_CON0		0x0004
#define CR_PARA_CON1		0x0008
#define CR_PARA_CON2		0x000c
#define CONFIG0			0x0100
#define CONFIG2			0x0108
#define SRAM_CON		0x0110
#define DP_CONFIG12		0x0234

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
#define CONFIG0_RTUNE_REQ	BIT(23)
#define CONFIG0_RTUNE_ACK	BIT(24)
#define CONFIG2_TEST_POWERDOWN	BIT(24)
#define DP_TX_MPLL_EN_MASK	(0xf << 8)

#define SRAM_BYPASS		BIT(0)
#define SRAM_EXT_LD_DONE	BIT(1)
#define SRAM_INIT_DONE		BIT(2)

/* TCA */
#define TCA_INTR_EN		0x0004
#define TCA_INTR_STS		0x0008
#define TCA_TCPC		0x0014
#define TCA_INTR_XA_ACK_EN	BIT(0)
#define TCA_INTR_XA_TO_EN	BIT(1)
#define TCA_STS_XA_ACT		BIT(0)
#define TCPC_MUX_MASK		(0x3 << 0)
#define TCPC_MUX_USB31		(1 << 0)
#define TCPC_ORIENT		BIT(2)
#define TCPC_LOW_POWER		BIT(3)
#define TCPC_VALID		BIT(4)

/* lane-relative CR addresses, used_phy_port = 0 */
#define CR_LANE_TX(r)		((u16)(r))
#define CR_LANE_RX(r)		((u16)((r) + 0x0100))

/* production S5E9925 RAM-mode firmware patch (vendor snps-usbdp-ram-code.h) */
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

/* mandatory before every CR access: enter with ack low */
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
	/* the clock must be low before the data is latched */
	cr_clk(0);
	return (u16)(rd(CR_PARA_CON1) >> 16);
}

static void qch_link_on(struct device_node *np)
{
	struct device_node *cmu = of_parse_phandle(np, "samsung,cmu-hsi0", 0);
	void __iomem *c = cmu ? of_iomap(cmu, 0) : NULL;
	u32 v;

	of_node_put(cmu);
	if (!c) {
		pr_warn("exynos2200-usbdp: no samsung,cmu-hsi0 - Q-channel left as is\n");
		return;
	}
	v = readl(c + CMU_HSI0_QCH_CON_S_LINK);
	if (!(v & BIT(0))) {		/* manual mode: CLOCK_REQ = 1 */
		writel(v | BIT(1), c + CMU_HSI0_QCH_CON_S_LINK);
		udelay(10);
	}
	iounmap(c);
}

static int release_isolation(struct device_node *np)
{
	struct regmap *pmu;
	int ret;

	pmu = syscon_regmap_lookup_by_phandle(np, "samsung,pmu-syscon");
	if (IS_ERR(pmu))
		return PTR_ERR(pmu);
	ret = regmap_update_bits(pmu, PMU_USBDP_PHY_CTRL, BIT(0), BIT(0));
	udelay(50);
	return ret;
}

static int tca_usb_mode(void __iomem *tca)
{
	int i;

	writel(0xffff, tca + TCA_INTR_STS);
	writel(readl(tca + TCA_INTR_EN) | TCA_INTR_XA_ACK_EN | TCA_INTR_XA_TO_EN,
	       tca + TCA_INTR_EN);
	writel((readl(tca + TCA_TCPC) & ~(TCPC_MUX_MASK | TCPC_ORIENT | TCPC_LOW_POWER)) |
	       TCPC_MUX_USB31 | TCPC_VALID, tca + TCA_TCPC);
	for (i = 1000; i > 0; --i) {
		if (readl(tca + TCA_INTR_STS) & TCA_STS_XA_ACT)
			break;
		udelay(1);
	}
	if (!i)
		return -ETIMEDOUT;
	writel(0xffff, tca + TCA_INTR_STS);
	writel(readl(tca + TCA_INTR_EN) & ~(TCA_INTR_XA_ACK_EN | TCA_INTR_XA_TO_EN),
	       tca + TCA_INTR_EN);
	return 0;
}

static void __iomem *map_named(struct device_node *np, const char *name)
{
	int i = of_property_match_string(np, "reg-names", name);

	return i < 0 ? NULL : of_iomap(np, i);
}

int exynos2200_usbdp_boot(struct device_node *np)
{
	void __iomem *tca;
	unsigned int n, t;
	int ret, ackmiss = 0;
	u16 cal = 0;

	if (!np)
		return -ENODEV;
	qch_link_on(np);

	ctrl = map_named(np, "ctrl");
	if (!ctrl)
		return -ENOMEM;
	tca = map_named(np, "tca");
	if (!tca) {
		ret = -ENOMEM;
		goto out_ctrl;
	}

	ret = release_isolation(np);
	if (ret)
		pr_warn("exynos2200-usbdp: PMU isolation release failed: %d\n", ret);

	/* 1. assert PHY and lane 0 reset */
	rmw(RST_CTRL, RST_LANE0_RESET_N | RST_LANE0_RESET_N_OVRD, 0);
	rmw(RST_CTRL, 0, RST_PHY_RESET | RST_PHY_RESET_OVRD_EN);

	/* 2. MPLLA: SSC on, DisplayPort TX PLLs off */
	rmw(CONFIG0, 0, CONFIG0_MPLLA_SSC_EN);
	rmw(DP_CONFIG12, DP_TX_MPLL_EN_MASK, 0);

	/* 3. initiate: analog power, no test powerdown, CR port selected, RAM mode */
	rmw(CONFIG0, 0, CONFIG0_ANA_PWR_EN);
	rmw(CONFIG2, CONFIG2_TEST_POWERDOWN, 0);
	rmw(CR_PARA_CON0, 0, CON0_CR_PARA_SEL);
	rmw(SRAM_CON, SRAM_BYPASS | SRAM_EXT_LD_DONE, 0);
	udelay(10);

	/* 4. de-assert reset */
	udelay(20);
	rmw(RST_CTRL, RST_PHY_RESET, RST_PHY_RESET_OVRD_EN);
	rmw(RST_CTRL, RST_LANE0_RESET_N_OVRD, RST_LANE0_RESET_N);

	/* 5. SRAM init done, then the firmware patch and ext_ld_done */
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

	/* 6. RX calibration done, then the vendor additional CR updates */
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

	/*
	 * Resistor tune (the DRD routes it to both PHYs in PIPE3 mode): without it the
	 * DisplayPort lanes never answer a request.
	 */
	rmw(CONFIG0, 0, CONFIG0_RTUNE_REQ);
	for (t = 0; t < 100 && !(rd(CONFIG0) & CONFIG0_RTUNE_ACK); t++)
		udelay(10);
	rmw(CONFIG0, CONFIG0_RTUNE_REQ, 0);

	pr_info("exynos2200-usbdp: cal=%04x fw=%04x/%04x ackmiss=%d%s%s\n", cal,
		cr_read(0x2011), cr_read(0x2012), ackmiss,
		(cal & 0x2) ? "" : " (calibration not done)",
		t < 100 ? "" : " (rtune timeout)");

	/* 7. Type-C assist: NC -> USB 3.1 */
	ret = tca_usb_mode(tca);
	udelay(200);
	if (ret)
		pr_err("exynos2200-usbdp: TCA USB mode switch timed out\n");

	iounmap(tca);
out_ctrl:
	iounmap(ctrl);
	ctrl = NULL;
	return ret;
}
