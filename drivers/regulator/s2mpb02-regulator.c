// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S2MPB02 camera PMIC: 18 LDOs, two bucks and a buck-boost, on the
 * Galaxy S22 (r0s) at 0x59 of the I3C2 bus (stock dt: i3c@10480000,
 * s2mpb02_pmic@59, reg <0x59 0 0x10>: a plain I2C device on that bus).
 *
 * Register map, steps and enable times are stock's (Samsung's s5e9925
 * kernel, drivers/regulator/s2mpb02-regulator.c:298-342 and
 * include/linux/mfd/samsung/s2mpb02-regulator.h:26-127):
 *   LnCTRL   0x1e + n - 1: VSEL bits 6:0, enable bit 7
 *            LDO1-5 600 mV + 12.5 mV steps, LDO6-18 600 mV + 25 mV steps
 *   BnCTRL1  0x0b / 0x0d: enable bits 7:6 (both set: on), BnCTRL2 0x0c / 0x0e:
 *            VSEL (whole byte), 400 mV + 6.25 mV steps
 *   BB1CTRL1 0x0f, BB1CTRL2 0x10: the buck-boost, 2.6 V + 12.5 mV steps
 *   enable time LDO 180 us, buck 100 us, buck-boost 210 us; ramp 12 mV/us
 *
 * Rails without a node under "regulators" get no constraints, so the core
 * never switches or sets them. The board DT gives each rail it describes
 * stock's voltage as both its minimum and its maximum, so the core can only
 * ever set that voltage.
 *
 * Every register write is logged (log_writes=1, the default), with the value
 * before and after, so a test run's dmesg is its own write list.
 */

#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>

#define S2MPB02_REG_B1CTRL1	0x0b
#define S2MPB02_REG_B1CTRL2	0x0c
#define S2MPB02_REG_B2CTRL1	0x0d
#define S2MPB02_REG_B2CTRL2	0x0e
#define S2MPB02_REG_BB1CTRL1	0x0f
#define S2MPB02_REG_BB1CTRL2	0x10
#define S2MPB02_REG_BST_CTRL2	0x1d
#define S2MPB02_REG_L1CTRL	0x1e
#define S2MPB02_REG_LDO_DSCH3	0x32

#define S2MPB02_LDO_VSEL_MASK	0x7f
#define S2MPB02_LDO_ENABLE	BIT(7)
#define S2MPB02_BUCK_ENABLE	GENMASK(7, 6)

enum {
	S2MPB02_LDO1, S2MPB02_LDO2, S2MPB02_LDO3, S2MPB02_LDO4, S2MPB02_LDO5,
	S2MPB02_LDO6, S2MPB02_LDO7, S2MPB02_LDO8, S2MPB02_LDO9, S2MPB02_LDO10,
	S2MPB02_LDO11, S2MPB02_LDO12, S2MPB02_LDO13, S2MPB02_LDO14, S2MPB02_LDO15,
	S2MPB02_LDO16, S2MPB02_LDO17, S2MPB02_LDO18,
	S2MPB02_BUCK1, S2MPB02_BUCK2, S2MPB02_BB1,
	S2MPB02_NUM,
};

static bool log_writes = true;
module_param(log_writes, bool, 0644);
MODULE_PARM_DESC(log_writes, "log every register write with the value before and after");

static const struct regulator_ops s2mpb02_ldo_ops = {
	.list_voltage		= regulator_list_voltage_linear,
	.map_voltage		= regulator_map_voltage_linear,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
	.is_enabled		= regulator_is_enabled_regmap,
};

static const struct regulator_ops s2mpb02_buck_ops = {
	.list_voltage		= regulator_list_voltage_linear,
	.map_voltage		= regulator_map_voltage_linear,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
	.set_voltage_time_sel	= regulator_set_voltage_time_sel,
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
	.is_enabled		= regulator_is_enabled_regmap,
};

#define S2MPB02_LDO(_n, _step) {					\
	.name		= "ldo" #_n,					\
	.of_match	= of_match_ptr("ldo" #_n),			\
	.regulators_node = of_match_ptr("regulators"),			\
	.id		= S2MPB02_LDO##_n,				\
	.ops		= &s2mpb02_ldo_ops,				\
	.type		= REGULATOR_VOLTAGE,				\
	.owner		= THIS_MODULE,					\
	.min_uV		= 600000,					\
	.uV_step	= _step,					\
	.n_voltages	= S2MPB02_LDO_VSEL_MASK + 1,			\
	.vsel_reg	= S2MPB02_REG_L1CTRL + (_n) - 1,		\
	.vsel_mask	= S2MPB02_LDO_VSEL_MASK,			\
	.enable_reg	= S2MPB02_REG_L1CTRL + (_n) - 1,		\
	.enable_mask	= S2MPB02_LDO_ENABLE,				\
	.enable_time	= 180,						\
}

#define S2MPB02_BUCK(_name, _id, _min, _step, _ctrl1, _ctrl2, _time) {	\
	.name		= _name,					\
	.of_match	= of_match_ptr(_name),				\
	.regulators_node = of_match_ptr("regulators"),			\
	.id		= _id,						\
	.ops		= &s2mpb02_buck_ops,				\
	.type		= REGULATOR_VOLTAGE,				\
	.owner		= THIS_MODULE,					\
	.min_uV		= _min,						\
	.uV_step	= _step,					\
	.n_voltages	= 256,						\
	.ramp_delay	= 12000,					\
	.vsel_reg	= _ctrl2,					\
	.vsel_mask	= 0xff,						\
	.enable_reg	= _ctrl1,					\
	.enable_mask	= S2MPB02_BUCK_ENABLE,				\
	.enable_val	= S2MPB02_BUCK_ENABLE,				\
	.enable_time	= _time,					\
}

static const struct regulator_desc s2mpb02_regulators[S2MPB02_NUM] = {
	S2MPB02_LDO(1, 12500), S2MPB02_LDO(2, 12500), S2MPB02_LDO(3, 12500),
	S2MPB02_LDO(4, 12500), S2MPB02_LDO(5, 12500),
	S2MPB02_LDO(6, 25000), S2MPB02_LDO(7, 25000), S2MPB02_LDO(8, 25000),
	S2MPB02_LDO(9, 25000), S2MPB02_LDO(10, 25000), S2MPB02_LDO(11, 25000),
	S2MPB02_LDO(12, 25000), S2MPB02_LDO(13, 25000), S2MPB02_LDO(14, 25000),
	S2MPB02_LDO(15, 25000), S2MPB02_LDO(16, 25000), S2MPB02_LDO(17, 25000),
	S2MPB02_LDO(18, 25000),
	S2MPB02_BUCK("buck1", S2MPB02_BUCK1, 400000, 6250,
		     S2MPB02_REG_B1CTRL1, S2MPB02_REG_B1CTRL2, 100),
	S2MPB02_BUCK("buck2", S2MPB02_BUCK2, 400000, 6250,
		     S2MPB02_REG_B2CTRL1, S2MPB02_REG_B2CTRL2, 100),
	S2MPB02_BUCK("bb", S2MPB02_BB1, 2600000, 12500,
		     S2MPB02_REG_BB1CTRL1, S2MPB02_REG_BB1CTRL2, 210),
};

static int s2mpb02_reg_read(void *context, unsigned int reg, unsigned int *val)
{
	struct i2c_client *i2c = context;
	int ret = i2c_smbus_read_byte_data(i2c, reg);

	if (ret < 0)
		return ret;
	*val = ret;
	return 0;
}

static int s2mpb02_reg_write(void *context, unsigned int reg, unsigned int val)
{
	struct i2c_client *i2c = context;
	int old = log_writes ? i2c_smbus_read_byte_data(i2c, reg) : 0;
	int ret = i2c_smbus_write_byte_data(i2c, reg, val);

	if (log_writes) {
		int now = i2c_smbus_read_byte_data(i2c, reg);

		dev_info(&i2c->dev, "write 0x%02x = 0x%02x (was 0x%02x, reads back 0x%02x)%s\n",
			 reg, val, old, now, ret ? " FAILED" : "");
	}
	return ret;
}

static const struct regmap_config s2mpb02_regmap = {
	.reg_bits	= 8,
	.val_bits	= 8,
	.max_register	= S2MPB02_REG_LDO_DSCH3,
	.reg_read	= s2mpb02_reg_read,
	.reg_write	= s2mpb02_reg_write,
	.cache_type	= REGCACHE_NONE,
};

/* the CTRL registers of a rail: one for an LDO, two for a buck */
static void s2mpb02_log_rail(struct device *dev, struct regmap *regmap,
			     const struct regulator_desc *d, const char *when)
{
	unsigned int c1, c2 = 0;

	if (regmap_read(regmap, d->enable_reg, &c1))
		return;
	if (d->vsel_reg != d->enable_reg && regmap_read(regmap, d->vsel_reg, &c2))
		return;
	if (d->vsel_reg != d->enable_reg)
		dev_info(dev, "%s: CTRL1 0x%02x = 0x%02x, CTRL2 0x%02x = 0x%02x %s\n",
			 d->name, d->enable_reg, c1, d->vsel_reg, c2, when);
	else
		dev_info(dev, "%s: CTRL 0x%02x = 0x%02x %s\n", d->name, d->enable_reg, c1, when);
}

static int s2mpb02_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct regulator_config cfg = { .dev = dev };
	struct device_node *rnode;
	struct regmap *regmap;
	unsigned int bst;
	int i, ret;

	regmap = devm_regmap_init(dev, NULL, i2c, &s2mpb02_regmap);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	/* stock's probe reads BST_CTRL2 to find the chip (mfd/s2mpb02-core.c:213-224) */
	ret = regmap_read(regmap, S2MPB02_REG_BST_CTRL2, &bst);
	if (ret)
		return dev_err_probe(dev, ret, "no answer at %#x\n", i2c->addr);
	dev_info(dev, "S2MPB02: BST_CTRL2 0x%02x\n", bst);

	/* the rails this board describes, as found */
	rnode = of_get_child_by_name(dev->of_node, "regulators");
	for (i = 0; rnode && i < S2MPB02_NUM; i++) {
		struct device_node *np = of_get_child_by_name(rnode, s2mpb02_regulators[i].of_match);

		if (np)
			s2mpb02_log_rail(dev, regmap, &s2mpb02_regulators[i], "as found");
		of_node_put(np);
	}

	cfg.regmap = regmap;
	for (i = 0; i < S2MPB02_NUM; i++) {
		struct regulator_dev *rdev;

		rdev = devm_regulator_register(dev, &s2mpb02_regulators[i], &cfg);
		if (IS_ERR(rdev)) {
			of_node_put(rnode);
			return dev_err_probe(dev, PTR_ERR(rdev), "%s\n",
					     s2mpb02_regulators[i].name);
		}
	}

	for (i = 0; rnode && i < S2MPB02_NUM; i++) {
		struct device_node *np = of_get_child_by_name(rnode, s2mpb02_regulators[i].of_match);

		if (np)
			s2mpb02_log_rail(dev, regmap, &s2mpb02_regulators[i], "registered");
		of_node_put(np);
	}
	of_node_put(rnode);
	return 0;
}

static const struct of_device_id s2mpb02_of_match[] = {
	{ .compatible = "samsung,s2mpb02" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mpb02_of_match);

static const struct i2c_device_id s2mpb02_id[] = {
	{ "s2mpb02" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, s2mpb02_id);

static struct i2c_driver s2mpb02_driver = {
	.driver = {
		.name = "s2mpb02",
		.of_match_table = s2mpb02_of_match,
	},
	.probe = s2mpb02_probe,
	.id_table = s2mpb02_id,
};
module_i2c_driver(s2mpb02_driver);

MODULE_DESCRIPTION("Samsung S2MPB02 camera PMIC regulators");
MODULE_LICENSE("GPL");
