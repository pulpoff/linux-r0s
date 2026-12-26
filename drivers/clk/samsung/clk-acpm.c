// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos ACPM protocol based clock driver.
 *
 * Copyright 2025 Linaro Ltd.
 */

#include <linux/array_size.h>
#include <linux/clk-provider.h>
#include <linux/container_of.h>
#include <linux/device/devres.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/types.h>

struct acpm_clk {
	u32 id;
	unsigned long rate;	/* last rate set: some firmware answers GET with 0 */
	struct clk_hw hw;
	unsigned int mbox_chan_id;
	struct acpm_handle *handle;
};

struct acpm_clk_variant {
	const char *name;
	unsigned long boot_rate;	/* reported until the first set when GET returns 0 */
};

struct acpm_clk_driver_data {
	const struct acpm_clk_variant *clks;
	unsigned int nr_clks;
	unsigned int mbox_chan_id;
};

#define to_acpm_clk(clk) container_of(clk, struct acpm_clk, hw)

#define ACPM_CLK(cname)					\
	{						\
		.name		= cname,		\
	}

static const struct acpm_clk_variant gs101_acpm_clks[] = {
	ACPM_CLK("mif"),
	ACPM_CLK("int"),
	ACPM_CLK("cpucl0"),
	ACPM_CLK("cpucl1"),
	ACPM_CLK("cpucl2"),
	ACPM_CLK("g3d"),
	ACPM_CLK("g3dl2"),
	ACPM_CLK("tpu"),
	ACPM_CLK("intcam"),
	ACPM_CLK("tnr"),
	ACPM_CLK("cam"),
	ACPM_CLK("mfc"),
	ACPM_CLK("disp"),
	ACPM_CLK("bo"),
};

static const struct acpm_clk_driver_data acpm_clk_gs101 = {
	.clks = gs101_acpm_clks,
	.nr_clks = ARRAY_SIZE(gs101_acpm_clks),
	.mbox_chan_id = 0,
};

#define ACPM_CLK_BOOT(cname, khz)			\
	{						\
		.name		= cname,		\
		.boot_rate	= (khz) * 1000UL,	\
	}

/*
 * Exynos 2200: ACPM DVFS domains in the order of the firmware's frequency/voltage map, with
 * the boot rates from it (its GET answers 0).
 */
static const struct acpm_clk_variant exynos2200_acpm_clks[] = {
	ACPM_CLK_BOOT("mif", 3172000),
	ACPM_CLK_BOOT("int", 400000),
	ACPM_CLK_BOOT("cpucl0", 960000),
	ACPM_CLK_BOOT("cpucl1", 960000),
	ACPM_CLK_BOOT("cpucl2", 960000),
	ACPM_CLK_BOOT("npu", 160000),
	ACPM_CLK_BOOT("dsu", 672000),
	ACPM_CLK_BOOT("disp", 663000),
	ACPM_CLK_BOOT("aud", 80000),
};

static const struct acpm_clk_driver_data acpm_clk_exynos2200 = {
	.clks = exynos2200_acpm_clks,
	.nr_clks = ARRAY_SIZE(exynos2200_acpm_clks),
	.mbox_chan_id = 0,
};

static unsigned long acpm_clk_recalc_rate(struct clk_hw *hw,
					  unsigned long parent_rate)
{
	struct acpm_clk *clk = to_acpm_clk(hw);
	unsigned long rate = clk->handle->ops->dvfs.get_rate(clk->handle, clk->mbox_chan_id,
							     clk->id);

	return rate ?: clk->rate;
}

static int acpm_clk_set_rate(struct clk_hw *hw, unsigned long rate,
			     unsigned long parent_rate)
{
	struct acpm_clk *clk = to_acpm_clk(hw);
	int ret = clk->handle->ops->dvfs.set_rate(clk->handle, clk->mbox_chan_id,
						  clk->id, rate);

	if (!ret)
		clk->rate = rate;
	return ret;
}

static const struct clk_ops acpm_clk_ops = {
	.recalc_rate = acpm_clk_recalc_rate,
	.determine_rate = clk_determine_rate_noop,
	.set_rate = acpm_clk_set_rate,
};

static int acpm_clk_register(struct device *dev, struct acpm_clk *aclk,
			     const char *name)
{
	struct clk_init_data init = {};

	init.name = name;
	init.ops = &acpm_clk_ops;
	aclk->hw.init = &init;

	return devm_clk_hw_register(dev, &aclk->hw);
}

static int acpm_clk_probe(struct platform_device *pdev)
{
	struct acpm_handle *acpm_handle;
	struct clk_hw_onecell_data *clk_data;
	struct clk_hw **hws;
	struct device *dev = &pdev->dev;
	struct acpm_clk *aclks;
	unsigned int mbox_chan_id;
	const struct acpm_clk_driver_data *data;
	int i, err, count;

	acpm_handle = devm_acpm_get_by_node(dev, dev->parent->of_node);
	if (IS_ERR(acpm_handle))
		return dev_err_probe(dev, PTR_ERR(acpm_handle),
				     "Failed to get acpm handle\n");

	data = (const struct acpm_clk_driver_data *)platform_get_device_id(pdev)->driver_data;
	count = data->nr_clks;
	mbox_chan_id = data->mbox_chan_id;

	clk_data = devm_kzalloc(dev, struct_size(clk_data, hws, count),
				GFP_KERNEL);
	if (!clk_data)
		return -ENOMEM;

	clk_data->num = count;
	hws = clk_data->hws;

	aclks = devm_kcalloc(dev, count, sizeof(*aclks), GFP_KERNEL);
	if (!aclks)
		return -ENOMEM;

	for (i = 0; i < count; i++) {
		struct acpm_clk *aclk = &aclks[i];

		/*
		 * The code assumes the clock IDs start from zero,
		 * are sequential and do not have gaps.
		 */
		aclk->id = i;
		aclk->rate = data->clks[i].boot_rate;
		aclk->handle = acpm_handle;
		aclk->mbox_chan_id = mbox_chan_id;

		hws[i] = &aclk->hw;

		err = acpm_clk_register(dev, aclk,
					data->clks[i].name);
		if (err)
			return dev_err_probe(dev, err,
					     "Failed to register clock\n");
	}

	/*
	 * This driver is a child platform_device spawned by name from the
	 * ACPM IPC node (via platform_device_register_data with no of_node),
	 * so dev->of_node is NULL. The DT clock consumers reference the ACPM
	 * IPC node itself (e.g. the CPUs' clocks = <&acpm_ipc N>), so the
	 * provider must be registered against the parent's node - otherwise
	 * of_clk_get() never resolves and cpufreq-dt defers forever.
	 */
	return devm_of_clk_add_hw_provider(dev->parent, of_clk_hw_onecell_get,
					   clk_data);
}

static const struct platform_device_id acpm_clk_id[] = {
	{ .name = "gs101-acpm-clk", .driver_data = (kernel_ulong_t)&acpm_clk_gs101 },
	{ .name = "exynos2200-acpm-clk", .driver_data = (kernel_ulong_t)&acpm_clk_exynos2200 },
	{ }
};
MODULE_DEVICE_TABLE(platform, acpm_clk_id);

static struct platform_driver acpm_clk_driver = {
	.driver	= {
		.name = "acpm-clocks",
	},
	.probe = acpm_clk_probe,
	.id_table = acpm_clk_id,
};
module_platform_driver(acpm_clk_driver);

MODULE_AUTHOR("Tudor Ambarus <tudor.ambarus@linaro.org>");
MODULE_DESCRIPTION("Samsung Exynos ACPM clock driver");
MODULE_LICENSE("GPL");
