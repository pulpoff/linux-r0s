// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 2200 TMU temperatures through ACPM (channel 7). The firmware owns the
 * TMU; Linux only reads the zones (0 BIG, 1 MID, 2 LITTLE, 3 G3D, 4 ISP, 5 NPU,
 * 6 CP, whole deg C) so that DT thermal zones can throttle the CPUs.
 */
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

#include "../thermal_hwmon.h"

#define ACPM_TMU_CHAN	7
#define ACPM_TMU_ZONES	7

struct acpm_tmu_zone {
	struct acpm_handle *acpm;
	u8 tz;
};

static int acpm_tmu_get_temp(struct thermal_zone_device *tzd, int *temp)
{
	struct acpm_tmu_zone *z = thermal_zone_device_priv(tzd);
	int t, ret;

	ret = z->acpm->ops->tmu.read_temp(z->acpm, ACPM_TMU_CHAN, z->tz, &t);
	if (ret)
		return ret;
	if (t <= 0 || t > 150)
		return -EIO;
	*temp = t * 1000;
	return 0;
}

static const struct thermal_zone_device_ops acpm_tmu_ops = {
	.get_temp = acpm_tmu_get_temp,
};

static int acpm_tmu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct acpm_handle *acpm;
	int i, n = 0;

	acpm = devm_acpm_get_by_phandle(dev);
	if (IS_ERR(acpm))
		return dev_err_probe(dev, PTR_ERR(acpm), "no ACPM\n");
	if (!acpm->ops->tmu.read_temp)
		return -ENODEV;

	for (i = 0; i < ACPM_TMU_ZONES; i++) {
		struct thermal_zone_device *tzd;
		struct acpm_tmu_zone *z;

		z = devm_kzalloc(dev, sizeof(*z), GFP_KERNEL);
		if (!z)
			return -ENOMEM;
		z->acpm = acpm;
		z->tz = i;
		tzd = devm_thermal_of_zone_register(dev, i, z, &acpm_tmu_ops);
		if (IS_ERR(tzd)) {
			if (PTR_ERR(tzd) != -ENODEV)
				dev_warn(dev, "zone %d: %pe\n", i, tzd);
			continue;
		}
		devm_thermal_add_hwmon_sysfs(dev, tzd);
		n++;
	}
	dev_info(dev, "%d thermal zones\n", n);
	return 0;
}

static const struct of_device_id acpm_tmu_of_match[] = {
	{ .compatible = "samsung,exynos2200-acpm-tmu" },
	{ }
};
MODULE_DEVICE_TABLE(of, acpm_tmu_of_match);

static struct platform_driver acpm_tmu_driver = {
	.probe = acpm_tmu_probe,
	.driver = {
		.name = "exynos2200-acpm-tmu",
		.of_match_table = acpm_tmu_of_match,
	},
};
module_platform_driver(acpm_tmu_driver);

MODULE_DESCRIPTION("Exynos 2200 TMU temperatures through ACPM");
MODULE_LICENSE("GPL");
