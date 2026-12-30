// SPDX-License-Identifier: GPL-2.0
/*
 * r0s-campins: the Galaxy S22 (r0s) camera pins that a sensor driver needs set
 * while it runs, for kernels whose boot DT has no pin state for them.
 *
 * Stock switches the sensor clock pin (its "fn" and "out" states) and the
 * sensor bus pins (on_i2c / off_i2c) with the sensor's power. A mainline
 * sensor driver does that with pinctrl states, but the Samsung pinctrl driver
 * knows only the pin functions of the boot DT, and the r0s DT of kernel #15
 * has none for the camera pins: an overlay cannot add one. This driver sets
 * them the way r0s-camid does, through the pin controller's own driver
 * (pinctrl_gpio_set_config(), the Samsung driver's PINCFG_TYPE_FUNC/PUD/DRV
 * under its bank lock): one list of sets when it binds, another when it
 * unbinds. A kit binds it before the sensor driver and unbinds it after, so the
 * pins are in the sensor's "on" state for the test and in stock's "off" state
 * outside it. A kernel whose DT has the pin states does not need it.
 *
 * DT, in r0s-camid's format:
 *   vibeos,pin-gpios, vibeos,pin-names    the pins
 *   vibeos,pinconf-names, vibeos,pinconf-N  named sets of <pin func pud drv>
 *   vibeos,bind-pins    the set names applied at bind, in order
 *   vibeos,unbind-pins  the set names applied at unbind, in order
 * If a bind set fails, the unbind sets are applied and the bind fails.
 */

#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/string.h>

#define CAMPINS_MAX_PINS	4
#define CAMPINS_MAX_PINCONFS	6
#define CAMPINS_MAX_PINCFG	4
#define CAMPINS_MAX_STEPS	4

/* drivers/pinctrl/samsung/pinctrl-samsung.h: enum pincfg_type, PINCFG_PACK() */
#define SAMSUNG_PINCFG_TYPE_FUNC	0
#define SAMSUNG_PINCFG_TYPE_PUD		2
#define SAMSUNG_PINCFG_TYPE_DRV		3
#define SAMSUNG_PINCFG_PACK(t, v)	(((unsigned long)(v) << 8) | (t))

struct campins_pincfg {
	u32 pin, func, pud, drv;
};

struct campins_pinconf {
	const char *name;
	int n;
	struct campins_pincfg cfg[CAMPINS_MAX_PINCFG];
};

struct campins {
	struct device *dev;
	int npins, npinconf, nbind, nunbind;
	struct gpio_desc *pin[CAMPINS_MAX_PINS];
	const char *pin_name[CAMPINS_MAX_PINS];
	struct campins_pinconf pinconf[CAMPINS_MAX_PINCONFS];
	int bind[CAMPINS_MAX_STEPS], unbind[CAMPINS_MAX_STEPS];
	const char *state;
};

/* one pin's function, pull and drive, in that order: r0s-camid's camid_pin_set() */
static int campins_pin_set(struct campins *c, const struct campins_pincfg *p)
{
	static const u32 type[] = { SAMSUNG_PINCFG_TYPE_FUNC, SAMSUNG_PINCFG_TYPE_PUD,
				    SAMSUNG_PINCFG_TYPE_DRV };
	struct gpio_desc *d = c->pin[p->pin];
	struct gpio_device *gdev = gpiod_to_gpio_device(d);
	struct gpio_chip *gc = gpio_device_get_chip(gdev);
	unsigned int off = desc_to_gpio(d) - gpio_device_get_base(gdev);
	u32 val[] = { p->func, p->pud, p->drv }, now[3];
	int i, ret;

	for (i = 0; i < 3; i++) {
		ret = pinctrl_gpio_set_config(gc, off, SAMSUNG_PINCFG_PACK(type[i], val[i]));
		if (ret)
			return ret;
	}
	for (i = 0; i < 3; i++) {
		unsigned long cfg = SAMSUNG_PINCFG_PACK(type[i], 0);

		/* pinctrl_gpio_get_config() returns the value alone (pinconf_to_config_argument()) */
		ret = pinctrl_gpio_get_config(gc, off, &cfg);
		now[i] = ret ? 0xff : cfg;
	}
	dev_info(c->dev, "  %s: func %u pud %u drv %u (reads %u %u %u)\n", c->pin_name[p->pin],
		 p->func, p->pud, p->drv, now[0], now[1], now[2]);
	return 0;
}

static int campins_apply(struct campins *c, const int *sets, int n, const char *when)
{
	int i, j, ret, err = 0;

	for (i = 0; i < n; i++) {
		struct campins_pinconf *pc = &c->pinconf[sets[i]];

		dev_info(c->dev, "%s: %s\n", when, pc->name);
		for (j = 0; j < pc->n; j++) {
			ret = campins_pin_set(c, &pc->cfg[j]);
			if (ret) {
				dev_err(c->dev, "%s: %s: pin %s failed (%d)\n", when, pc->name,
					c->pin_name[pc->cfg[j].pin], ret);
				err = err ?: ret;
			}
		}
		c->state = pc->name;
	}
	return err;
}

static int campins_find(struct campins *c, const char *name)
{
	int i;

	for (i = 0; i < c->npinconf; i++)
		if (!strcmp(c->pinconf[i].name, name))
			return i;
	return -ENOENT;
}

/* r0s-camid's camid_parse_pins() */
static int campins_parse_pins(struct campins *c)
{
	struct device *dev = c->dev;
	struct device_node *np = dev->of_node;
	char prop[24];
	int i, j, n;

	n = gpiod_count(dev, "vibeos,pin");
	if (n <= 0 || n > CAMPINS_MAX_PINS || of_property_count_strings(np, "vibeos,pin-names") != n)
		return dev_err_probe(dev, -EINVAL, "vibeos,pin-gpios / vibeos,pin-names\n");
	c->npins = n;
	for (i = 0; i < n; i++) {
		of_property_read_string_index(np, "vibeos,pin-names", i, &c->pin_name[i]);
		c->pin[i] = devm_gpiod_get_index(dev, "vibeos,pin", i, GPIOD_ASIS);
		if (IS_ERR(c->pin[i]))
			return dev_err_probe(dev, PTR_ERR(c->pin[i]), "pin %s\n", c->pin_name[i]);
	}
	n = of_property_count_strings(np, "vibeos,pinconf-names");
	if (n <= 0 || n > CAMPINS_MAX_PINCONFS)
		return dev_err_probe(dev, -EINVAL, "vibeos,pinconf-names\n");
	c->npinconf = n;
	for (i = 0; i < n; i++) {
		struct campins_pinconf *pc = &c->pinconf[i];
		u32 v[4 * CAMPINS_MAX_PINCFG];
		int cnt;

		of_property_read_string_index(np, "vibeos,pinconf-names", i, &pc->name);
		snprintf(prop, sizeof(prop), "vibeos,pinconf-%d", i);
		cnt = of_property_count_u32_elems(np, prop);
		if (cnt <= 0 || cnt % 4 || cnt > 4 * CAMPINS_MAX_PINCFG)
			return dev_err_probe(dev, -EINVAL, "%s\n", prop);
		of_property_read_u32_array(np, prop, v, cnt);
		pc->n = cnt / 4;
		for (j = 0; j < pc->n; j++) {
			struct campins_pincfg *p = &pc->cfg[j];

			p->pin = v[4 * j];
			p->func = v[4 * j + 1];
			p->pud = v[4 * j + 2];
			p->drv = v[4 * j + 3];
			/* 4-bit CON/PUD/DRV fields of the Exynos 2200 banks; func 0xf is EINT */
			if (p->pin >= c->npins || p->func > 3 || p->pud > 3 || p->drv > 0xf)
				return dev_err_probe(dev, -EINVAL, "%s[%d]\n", prop, j);
		}
	}
	return 0;
}

static int campins_parse_list(struct campins *c, const char *prop, int *sets, int *n)
{
	const char *t;
	int i, cnt;

	cnt = of_property_count_strings(c->dev->of_node, prop);
	if (cnt <= 0 || cnt > CAMPINS_MAX_STEPS)
		return dev_err_probe(c->dev, -EINVAL, "%s\n", prop);
	for (i = 0; i < cnt; i++) {
		of_property_read_string_index(c->dev->of_node, prop, i, &t);
		sets[i] = campins_find(c, t);
		if (sets[i] < 0)
			return dev_err_probe(c->dev, -EINVAL, "%s[%d]: no pinconf %s\n", prop, i, t);
	}
	*n = cnt;
	return 0;
}

static ssize_t state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct campins *c = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", c->state ?: "none");
}
static DEVICE_ATTR_RO(state);

static struct attribute *campins_attrs[] = {
	&dev_attr_state.attr,
	NULL
};
ATTRIBUTE_GROUPS(campins);

static int campins_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct campins *c;
	int ret;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->dev = dev;
	ret = campins_parse_pins(c) ?:
	      campins_parse_list(c, "vibeos,bind-pins", c->bind, &c->nbind) ?:
	      campins_parse_list(c, "vibeos,unbind-pins", c->unbind, &c->nunbind);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, c);
	ret = campins_apply(c, c->bind, c->nbind, "bind");
	if (ret) {
		campins_apply(c, c->unbind, c->nunbind, "bind failed, undo");
		return ret;
	}
	return 0;
}

static void campins_remove(struct platform_device *pdev)
{
	struct campins *c = platform_get_drvdata(pdev);

	campins_apply(c, c->unbind, c->nunbind, "unbind");
}

static const struct of_device_id campins_of_match[] = {
	{ .compatible = "vibeos,r0s-campins" },
	{ }
};
MODULE_DEVICE_TABLE(of, campins_of_match);

static struct platform_driver campins_driver = {
	.driver = {
		.name = "r0s-campins",
		.of_match_table = campins_of_match,
		.dev_groups = campins_groups,
		.suppress_bind_attrs = true,
	},
	.probe = campins_probe,
	.remove = campins_remove,
};
module_platform_driver(campins_driver);

MODULE_DESCRIPTION("Galaxy S22 camera pin states for kernels without them in the DT");
MODULE_LICENSE("GPL");
