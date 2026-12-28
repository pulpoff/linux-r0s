// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 2200 camera sensor master clocks: the gates of CMU_TOP's CIS_CLK0..3.
 *
 * clk-exynos2200.c has each sensor clock's mux and divider (MUX_CLKCMU_CIS_CLKn,
 * DIV_CLKCMU_CIS_CLKn), but not the last step stock takes to let the clock out:
 *
 *   exynos9925_is_sensor_mclk_on() (Samsung's s5e9925 kernel,
 *   drivers/media/platform/exynos/camera/ischain/is-v10_1_0/setup-is-sensor.c:148-165):
 *     enable DOUT_DIV_CLKCMU_CIS_CLKn, set its rate (19.2 MHz), then
 *     enable GATE_DFTMUX_CMU_QCH_CIS_CLKn
 *
 * GATE_DFTMUX_CMU_QCH_CIS_CLKn is an HWACG_VCLK with VCLK_GATE | VCLK_QCH_DIS
 * (drivers/clk/samsung/clk-s5e9925.c:258-261). Its enable (composite.c:1212-1246,
 * cal_vclk_enable) and disable (composite.c:1248-1280, cal_vclk_disable) are
 *
 *   cal_qch_init(id, 0) = ra_set_qch(id, 0, 0, 0) (cal-if.c:201-207, ra.c:489-540):
 *       ENABLE = 0, CLOCK_REQ = 0, IGNORE_FORCE_PM_EN = 1
 *       (IGNORE set for en = 0 since CONFIG_CMUCAL_QCH_IGNORE_SUPPORT=m,
 *        arch/arm64/configs/s5e9925_defconfig:6204)
 *   cal_clk_enable(id) / cal_clk_disable(id) -> vclk_set_enable/disable() ->
 *       ra_set_enable(id, 1 / 0) -> ra_req_enable_qch() (vclk.c:275-305, ra.c:673-674,
 *       ra.c:542-559): while ENABLE is 0, CLOCK_REQ = 1 / 0
 *
 * on DMYQCH_CON_DFTMUX_CMU_QCH_CIS_CLKn = CMU_TOP 0x1a320000 + 0x3004 + 4n
 * (cal-if/s5e9925/cmucal/cmucal-sfr.c:7, :3232-3235), ENABLE bit 0, CLOCK_REQ bit 1,
 * IGNORE_FORCE_PM_EN bit 2 (cmucal-sfr.c:13493-13504). Those are the only registers
 * this driver writes.
 *
 * Before the request, the driver waits (100 us at most, as stock's ra_set_div_mux,
 * ra.c:209-225) for the divider's BUSY bit 16 (cmucal-sfr.c:5756) to clear: mainline's
 * generic divider does not wait for it. It also reads, for the log only, the mux
 * (SELECT bit 0, cmucal-sfr.c:4669) and the gate (CG_VAL bit 21, MANUAL bit 20,
 * cmucal-sfr.c:7694-7695) between them (cmucal-node.c:2517: the divider's parent
 * is GATE_CLKCMU_CIS_CLKn).
 *
 * DT: reg = the four MUX registers (0x1080), the four GATE registers (0x2030),
 * the four DIV registers (0x18e0) and the four DMYQCH registers (0x3004), 0x10
 * bytes each; clocks = the four DIV clocks of cmu_top; #clock-cells = <1>.
 * The parents are the CCF dividers: a rate set on these gates goes to them
 * (CLK_SET_RATE_PARENT), and the divider never changes its mux.
 */

#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#define CIS_NUM			4

#define QCH_ENABLE		BIT(0)
#define QCH_CLOCK_REQ		BIT(1)
#define QCH_IGNORE_FORCE_PM_EN	BIT(2)
#define DIV_BUSY		BIT(16)
#define GATE_CG_VAL		BIT(21)
#define GATE_MANUAL		BIT(20)

enum { R_MUX, R_GATE, R_DIV, R_QCH, R_NUM };

struct cis_clk {
	struct clk_hw hw;
	struct device *dev;
	void __iomem *mux, *gate, *div, *qch;
	spinlock_t *lock;
	int n;
};

struct cis_clk_priv {
	spinlock_t lock;
	struct cis_clk clk[CIS_NUM];
	struct clk_hw_onecell_data *data;
};

#define to_cis(_hw) container_of(_hw, struct cis_clk, hw)

static void cis_qch_write(struct cis_clk *c, u32 val, const char *what)
{
	u32 old = readl(c->qch);

	writel(val, c->qch);
	dev_info(c->dev, "CIS_CLK%d %s: DMYQCH 0x%08x -> 0x%08x (reads 0x%08x)\n",
		 c->n, what, old, val, readl(c->qch));
}

static int cis_clk_enable(struct clk_hw *hw)
{
	struct cis_clk *c = to_cis(hw);
	unsigned long flags;
	u32 v;
	int ret;

	/* the divider settles first, as stock waits after its write (ra.c:223) */
	ret = readl_poll_timeout_atomic(c->div, v, !(v & DIV_BUSY), 1, 100);
	if (ret) {
		dev_err(c->dev, "CIS_CLK%d: divider still busy (0x%08x), no request\n", c->n, v);
		return ret;
	}

	spin_lock_irqsave(c->lock, flags);
	/* cal_qch_init(id, 0): ENABLE 0, CLOCK_REQ 0, IGNORE_FORCE_PM_EN 1 */
	v = readl(c->qch);
	v &= ~(QCH_ENABLE | QCH_CLOCK_REQ);
	v |= QCH_IGNORE_FORCE_PM_EN;
	cis_qch_write(c, v, "on, qch init");
	/* ra_req_enable_qch(1): only while ENABLE is 0 */
	v = readl(c->qch);
	if (!(v & QCH_ENABLE))
		cis_qch_write(c, v | QCH_CLOCK_REQ, "on, clock request");
	spin_unlock_irqrestore(c->lock, flags);

	dev_info(c->dev, "CIS_CLK%d on: MUX 0x%08x GATE 0x%08x DIV 0x%08x DMYQCH 0x%08x\n", c->n,
		 readl(c->mux), readl(c->gate), readl(c->div), readl(c->qch));
	return 0;
}

static void cis_clk_disable(struct clk_hw *hw)
{
	struct cis_clk *c = to_cis(hw);
	unsigned long flags;
	u32 v;

	spin_lock_irqsave(c->lock, flags);
	v = readl(c->qch);
	v &= ~(QCH_ENABLE | QCH_CLOCK_REQ);
	v |= QCH_IGNORE_FORCE_PM_EN;
	cis_qch_write(c, v, "off, qch init");
	/* ra_req_enable_qch(0): CLOCK_REQ is already 0, stock writes it once more */
	v = readl(c->qch);
	if (!(v & QCH_ENABLE))
		cis_qch_write(c, v & ~QCH_CLOCK_REQ, "off, clock request cleared");
	spin_unlock_irqrestore(c->lock, flags);
}

static int cis_clk_is_enabled(struct clk_hw *hw)
{
	struct cis_clk *c = to_cis(hw);
	u32 v = readl(c->qch);

	return !(v & QCH_ENABLE) && (v & QCH_CLOCK_REQ);
}

static const struct clk_ops cis_clk_ops = {
	.enable		= cis_clk_enable,
	.disable	= cis_clk_disable,
	.is_enabled	= cis_clk_is_enabled,
};

static int cis_clk_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	void __iomem *base[R_NUM];
	struct cis_clk_priv *p;
	int i, ret;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->data = devm_kzalloc(dev, struct_size(p->data, hws, CIS_NUM), GFP_KERNEL);
	if (!p->data)
		return -ENOMEM;
	p->data->num = CIS_NUM;
	spin_lock_init(&p->lock);

	/* CMU_TOP is mapped by clk-exynos2200 too: map, do not request */
	for (i = 0; i < R_NUM; i++) {
		struct resource *r = platform_get_resource(pdev, IORESOURCE_MEM, i);

		if (!r || resource_size(r) < 4 * CIS_NUM)
			return dev_err_probe(dev, -EINVAL, "reg %d missing or short\n", i);
		base[i] = devm_ioremap(dev, r->start, resource_size(r));
		if (!base[i])
			return -ENOMEM;
	}

	for (i = 0; i < CIS_NUM; i++) {
		struct cis_clk *c = &p->clk[i];
		struct clk_parent_data pd = { .index = i };
		struct clk_init_data init = {
			.ops = &cis_clk_ops,
			.parent_data = &pd,
			.num_parents = 1,
			.flags = CLK_SET_RATE_PARENT,
		};
		char name[24];

		snprintf(name, sizeof(name), "gout_cmu_cis_clk%d", i);
		init.name = name;
		c->dev = dev;
		c->n = i;
		c->lock = &p->lock;
		c->mux = base[R_MUX] + 4 * i;
		c->gate = base[R_GATE] + 4 * i;
		c->div = base[R_DIV] + 4 * i;
		c->qch = base[R_QCH] + 4 * i;
		c->hw.init = &init;
		dev_info(dev, "CIS_CLK%d as found: MUX 0x%08x GATE 0x%08x DIV 0x%08x DMYQCH 0x%08x\n", i,
			 readl(c->mux), readl(c->gate), readl(c->div), readl(c->qch));
		ret = devm_clk_hw_register(dev, &c->hw);
		if (ret)
			return dev_err_probe(dev, ret, "%s\n", name);
		p->data->hws[i] = &c->hw;
		dev_info(dev, "%s: parent %s at %lu Hz\n", name,
			 clk_hw_get_name(clk_hw_get_parent(&c->hw)) ?: "(none)",
			 clk_hw_get_rate(&c->hw));
	}
	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, p->data);
}

static const struct of_device_id cis_clk_of_match[] = {
	{ .compatible = "samsung,exynos2200-cis-clk" },
	{ }
};
MODULE_DEVICE_TABLE(of, cis_clk_of_match);

static struct platform_driver cis_clk_driver = {
	.driver = {
		.name = "exynos2200-cis-clk",
		.of_match_table = cis_clk_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = cis_clk_probe,
};
module_platform_driver(cis_clk_driver);

MODULE_DESCRIPTION("Exynos 2200 camera sensor master clock gates (CMU_TOP CIS_CLK0-3)");
MODULE_LICENSE("GPL");
