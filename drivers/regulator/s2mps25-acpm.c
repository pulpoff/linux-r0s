// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S2MPS25 / S2MPS26 / S2MPM07 PMIC regulators, reached through the
 * ACPM firmware (Exynos 2200). Register map from Samsung's GPL s2mps25/26
 * and s2mpm07 drivers.
 *
 * Only regulators described in the device tree are registered: everything
 * else stays as the bootloader and the APM firmware set it up.
 */

#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/of_irq.h>
#include <linux/gpio/driver.h>
#include <linux/module.h>
#include <linux/rtc.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define S2MPS_ACPM_CHAN		2	/* ACPM PMIC channel */
#define S2MPS_TYPE_PM1		0x05	/* register block of the regulators */
#define S2MPS_ENABLE_MASK	(0x3 << 6)
#define S2MPS_ENABLE_ON		(0x3 << 6)

#define S2MPS_REG(_name, _min, _step, _vreg, _vmask, _ereg) {	\
	.name = _name,						\
	.of_match = _name,					\
	.regulators_node = "regulators",			\
	.type = REGULATOR_VOLTAGE,				\
	.owner = THIS_MODULE,					\
	.ops = &s2mps_acpm_ops,					\
	.min_uV = _min,						\
	.uV_step = _step,					\
	.n_voltages = (_vmask) + 1,				\
	.vsel_reg = _vreg,					\
	.vsel_mask = _vmask,					\
	.enable_reg = _ereg,					\
	.enable_mask = S2MPS_ENABLE_MASK,			\
	.enable_val = S2MPS_ENABLE_ON,				\
	.enable_time = 128,					\
}

struct s2mps_acpm {
	struct acpm_handle *acpm;
	u8 sid;
};

static const struct regulator_ops s2mps_acpm_ops = {
	.list_voltage		= regulator_list_voltage_linear,
	.map_voltage		= regulator_map_voltage_linear,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
	.set_voltage_time_sel	= regulator_set_voltage_time_sel,
	.is_enabled		= regulator_is_enabled_regmap,
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
};

static const struct regulator_desc s2mps25_regulators[] = {
	S2MPS_REG("ldo1m", 300000, 6250, 0xae, 0xff, 0xad),
	S2MPS_REG("ldo2m", 300000, 6250, 0xb0, 0xff, 0xaf),
	S2MPS_REG("ldo3m", 1500000, 12500, 0xb1, 0x3f, 0xb1),
	S2MPS_REG("ldo4m", 300000, 6250, 0xb3, 0xff, 0xb2),
	S2MPS_REG("ldo5m", 300000, 6250, 0xb5, 0xff, 0xb4),
	S2MPS_REG("ldo6m", 300000, 6250, 0xb7, 0xff, 0xb6),
	S2MPS_REG("ldo7m", 300000, 6250, 0xb9, 0xff, 0xb8),
	S2MPS_REG("ldo9m", 300000, 6250, 0xbd, 0xff, 0xbc),
	S2MPS_REG("ldo10m", 300000, 6250, 0xbf, 0xff, 0xbe),
	S2MPS_REG("ldo11m", 300000, 6250, 0xc1, 0xff, 0xc0),
	S2MPS_REG("ldo12m", 1500000, 12500, 0xc2, 0x3f, 0xc2),
	S2MPS_REG("ldo13m", 1500000, 12500, 0xc3, 0x3f, 0xc3),
	S2MPS_REG("ldo14m", 300000, 6250, 0xc5, 0xff, 0xc4),
	S2MPS_REG("ldo15m", 1500000, 12500, 0xc6, 0x3f, 0xc6),
	S2MPS_REG("ldo16m", 1500000, 12500, 0xc7, 0x3f, 0xc7),
	S2MPS_REG("ldo17m", 700000, 25000, 0xc8, 0x3f, 0xc8),
	S2MPS_REG("ldo18m", 1800000, 25000, 0xc9, 0x3f, 0xc9),
	S2MPS_REG("ldo19m", 300000, 6250, 0xcb, 0xff, 0xca),
	S2MPS_REG("ldo20m", 1500000, 12500, 0xcc, 0x3f, 0xcc),
	S2MPS_REG("ldo21m", 1500000, 12500, 0xcd, 0x3f, 0xcd),
	S2MPS_REG("ldo22m", 1500000, 12500, 0xce, 0x3f, 0xce),
	S2MPS_REG("ldo23m", 1500000, 12500, 0xcf, 0x3f, 0xcf),
	S2MPS_REG("ldo24m", 1500000, 12500, 0xd0, 0x3f, 0xd0),
	S2MPS_REG("ldo25m", 1500000, 12500, 0xd1, 0x3f, 0xd1),
	S2MPS_REG("ldo26m", 1500000, 12500, 0xd2, 0x3f, 0xd2),
	S2MPS_REG("ldo27m", 1500000, 12500, 0xd3, 0x3f, 0xd3),
	S2MPS_REG("ldo28m", 1500000, 12500, 0xd4, 0x3f, 0xd4),
	S2MPS_REG("ldo29m", 1500000, 12500, 0xd5, 0x3f, 0xd5),
	S2MPS_REG("ldo30m", 1500000, 12500, 0xd6, 0x3f, 0xd6),
	S2MPS_REG("buck1m", 300000, 6250, 0x27, 0xff, 0x26),
	S2MPS_REG("buck2m", 300000, 6250, 0x33, 0xff, 0x32),
	S2MPS_REG("buck3m", 300000, 6250, 0x40, 0xff, 0x3e),
	S2MPS_REG("buck4m", 300000, 6250, 0x4b, 0xff, 0x4a),
	S2MPS_REG("buck5m", 300000, 6250, 0x57, 0xff, 0x56),
	S2MPS_REG("buck6m", 300000, 6250, 0x63, 0xff, 0x62),
	S2MPS_REG("buck7m", 300000, 6250, 0x71, 0xff, 0x6e),
	S2MPS_REG("buck8m", 300000, 6250, 0x7d, 0xff, 0x7a),
	S2MPS_REG("buck9m", 300000, 6250, 0x89, 0xff, 0x86),
	S2MPS_REG("buck10m", 300000, 6250, 0x95, 0xff, 0x92),
	S2MPS_REG("bucksr1m", 300000, 6250, 0x9f, 0xff, 0x9e),
	S2MPS_REG("bucksr2m", 700000, 6250, 0xa4, 0xff, 0xa3),
	S2MPS_REG("bucksr3m", 300000, 6250, 0xa9, 0xff, 0xa8),
};

static const struct regulator_desc s2mps26_regulators[] = {
	S2MPS_REG("ldo1s", 300000, 6250, 0xc7, 0xff, 0xc6),
	S2MPS_REG("ldo3s", 300000, 6250, 0xce, 0xff, 0xcd),
	S2MPS_REG("ldo4s", 300000, 6250, 0xd0, 0xff, 0xcf),
	S2MPS_REG("ldo6s", 300000, 6250, 0xd4, 0xff, 0xd3),
	S2MPS_REG("ldo7s", 300000, 6250, 0xd9, 0xff, 0xd8),
	S2MPS_REG("ldo8s", 300000, 6250, 0xdb, 0xff, 0xda),
	S2MPS_REG("ldo9s", 300000, 6250, 0xde, 0xff, 0xdc),
	S2MPS_REG("ldo14s", 1800000, 25000, 0xe9, 0x3f, 0xe9),
	S2MPS_REG("ldo15s", 1800000, 25000, 0xea, 0x3f, 0xea),
	S2MPS_REG("ldo16s", 1800000, 25000, 0xeb, 0x3f, 0xeb),
	S2MPS_REG("ldo17s", 1800000, 25000, 0xec, 0x3f, 0xec),
	S2MPS_REG("ldo18s", 1800000, 25000, 0xed, 0x3f, 0xed),
	S2MPS_REG("ldo19s", 1800000, 25000, 0xee, 0x3f, 0xee),
	S2MPS_REG("ldo20s", 1800000, 25000, 0xef, 0x3f, 0xef),
	S2MPS_REG("buck1s", 300000, 6250, 0x21, 0xff, 0x1f),
	S2MPS_REG("buck2s", 300000, 6250, 0x2d, 0xff, 0x2b),
	S2MPS_REG("buck3s", 300000, 6250, 0x38, 0xff, 0x37),
	S2MPS_REG("buck4s", 300000, 6250, 0x44, 0xff, 0x43),
	S2MPS_REG("buck5s", 300000, 6250, 0x51, 0xff, 0x4f),
	S2MPS_REG("buck6s", 300000, 6250, 0x5d, 0xff, 0x5b),
	S2MPS_REG("buck7s", 300000, 6250, 0x69, 0xff, 0x67),
	S2MPS_REG("bucksr1s", 300000, 6250, 0xb0, 0xff, 0xaf),
};

static const struct regulator_desc s2mpm07_regulators[] = {
	S2MPS_REG("ldo9r", 300000, 6250, 0x42, 0xff, 0x41),
	S2MPS_REG("ldo11r", 1800000, 25000, 0x44, 0x3f, 0x44),
	S2MPS_REG("ldo18r", 1800000, 25000, 0x4f, 0x3f, 0x4f),
	S2MPS_REG("ldo19r", 1800000, 25000, 0x50, 0x3f, 0x50),
	S2MPS_REG("buck1r", 300000, 6250, 0x20, 0xff, 0x1f),
};

static int s2mps_acpm_reg_read(void *ctx, unsigned int reg, unsigned int *val)
{
	struct s2mps_acpm *pmic = ctx;
	u8 v;
	int ret;

	ret = pmic->acpm->ops->pmic.read_reg(pmic->acpm, S2MPS_ACPM_CHAN,
					     S2MPS_TYPE_PM1, reg, pmic->sid, &v);
	*val = v;
	return ret;
}

static int s2mps_acpm_reg_write(void *ctx, unsigned int reg, unsigned int val)
{
	struct s2mps_acpm *pmic = ctx;

	return pmic->acpm->ops->pmic.write_reg(pmic->acpm, S2MPS_ACPM_CHAN,
					       S2MPS_TYPE_PM1, reg, pmic->sid,
					       val);
}

static const struct regmap_config s2mps_acpm_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
	.reg_read = s2mps_acpm_reg_read,
	.reg_write = s2mps_acpm_reg_write,
	.cache_type = REGCACHE_NONE,
};


/*
 * Power and volume-down keys of the main PMIC (S2MPS25). The PMIC signals the AP through
 * the VGPIO block (GIC SPI 37): clear the VGPIO pending bits, and if the main PMIC raised
 * it, read INT1..INT8 (reading clears them): INT1 bits 1/0 are power press/release, INT3
 * bits 7/6 volume down press/release. Register layout from Samsung's s2mps25 driver.
 */
#define S2MPS_TYPE_COM		0x03
#define S2MPS_TYPE_PM2		0x06
#define S2MPS_COM_TX_MASK	0x16
#define S2MPS_IRQ_TX_EN		BIT(7)
#define S2MPS_PM_IRQM		BIT(0)
#define S2MPS_PM2_OFF_CTRL1	0x79
#define S2MPS_VOLDN_IRQ_EN	BIT(5)
#define S2MPS_INT1		0x00
#define S2MPS_INT1M		0x08
#define S2MPS_INT3M		0x0a
#define S2MPS_PWRON_PRESS	BIT(1)
#define S2MPS_PWRON_RELEASE	BIT(0)
#define S2MPS_VOLDN_PRESS	BIT(7)
#define S2MPS_VOLDN_RELEASE	BIT(6)
#define VGPIO_MONITOR		0x15960000
#define VGPIO_IRQ_MAIN		BIT(10)		/* byte 1, bit 2 */
#define VGPIO2AP_PEND		(0x15980000 + 0x290)
#define VGPIO2PMU_PEND		(0x159a0000 + 0x290)

struct s2mps_keys {
	struct s2mps_acpm *pmic;
	struct input_dev *input;
	void __iomem *monitor, *pend_ap, *pend_pmu;
};

static int s2mps_pm_rw(struct s2mps_acpm *pmic, u8 type, u8 reg, u8 *val, bool write)
{
	if (write)
		return pmic->acpm->ops->pmic.write_reg(pmic->acpm, S2MPS_ACPM_CHAN, type, reg,
						       pmic->sid, *val);
	return pmic->acpm->ops->pmic.read_reg(pmic->acpm, S2MPS_ACPM_CHAN, type, reg, pmic->sid, val);
}

static void s2mps_key(struct input_dev *in, unsigned int code, u8 irq, u8 press, u8 release)
{
	if (irq & press) {
		input_report_key(in, code, 1);
		input_sync(in);
	}
	if (irq & release) {
		input_report_key(in, code, 0);
		input_sync(in);
	}
}

static irqreturn_t s2mps_keys_irq(int irq, void *data)
{
	struct s2mps_keys *k = data;
	u8 ints[8];
	int i;

	writel(readl(k->pend_ap), k->pend_ap);
	writel(readl(k->pend_pmu), k->pend_pmu);
	if (!(readl(k->monitor) & VGPIO_IRQ_MAIN))
		return IRQ_HANDLED;
	for (i = 0; i < 8; i++)
		if (s2mps_pm_rw(k->pmic, S2MPS_TYPE_PM1, S2MPS_INT1 + i, &ints[i], false))
			ints[i] = 0;
	s2mps_key(k->input, KEY_POWER, ints[0], S2MPS_PWRON_PRESS, S2MPS_PWRON_RELEASE);
	s2mps_key(k->input, KEY_VOLUMEDOWN, ints[2], S2MPS_VOLDN_PRESS, S2MPS_VOLDN_RELEASE);
	return IRQ_HANDLED;
}

static int s2mps_keys_init(struct device *dev, struct s2mps_acpm *pmic)
{
	struct s2mps_keys *k;
	u8 v;
	int irq, ret, i;

	irq = of_irq_get(dev->of_node, 0);
	if (irq <= 0)
		return 0;	/* no keys on this PMIC */
	k = devm_kzalloc(dev, sizeof(*k), GFP_KERNEL);
	if (!k)
		return -ENOMEM;
	k->pmic = pmic;
	k->monitor = devm_ioremap(dev, VGPIO_MONITOR, 4);
	k->pend_ap = devm_ioremap(dev, VGPIO2AP_PEND, 4);
	k->pend_pmu = devm_ioremap(dev, VGPIO2PMU_PEND, 4);
	if (!k->monitor || !k->pend_ap || !k->pend_pmu)
		return -ENOMEM;

	k->input = devm_input_allocate_device(dev);
	if (!k->input)
		return -ENOMEM;
	k->input->name = "s2mps25-keys";
	k->input->phys = "s2mps25-keys/input0";
	input_set_capability(k->input, EV_KEY, KEY_POWER);
	input_set_capability(k->input, EV_KEY, KEY_VOLUMEDOWN);
	ret = input_register_device(k->input);
	if (ret)
		return ret;

	/* stale events out, then only the key interrupts unmasked */
	for (i = 0; i < 8; i++)
		s2mps_pm_rw(pmic, S2MPS_TYPE_PM1, S2MPS_INT1 + i, &v, false);
	v = 0xff & ~(S2MPS_PWRON_PRESS | S2MPS_PWRON_RELEASE);
	s2mps_pm_rw(pmic, S2MPS_TYPE_PM1, S2MPS_INT1M, &v, true);
	v = 0xff & ~(S2MPS_VOLDN_PRESS | S2MPS_VOLDN_RELEASE);
	s2mps_pm_rw(pmic, S2MPS_TYPE_PM1, S2MPS_INT3M, &v, true);
	if (!s2mps_pm_rw(pmic, S2MPS_TYPE_PM2, S2MPS_PM2_OFF_CTRL1, &v, false)) {
		v |= S2MPS_VOLDN_IRQ_EN;
		s2mps_pm_rw(pmic, S2MPS_TYPE_PM2, S2MPS_PM2_OFF_CTRL1, &v, true);
	}
	if (!s2mps_pm_rw(pmic, S2MPS_TYPE_COM, S2MPS_COM_TX_MASK, &v, false)) {
		v = (v & ~S2MPS_PM_IRQM) | S2MPS_IRQ_TX_EN;
		s2mps_pm_rw(pmic, S2MPS_TYPE_COM, S2MPS_COM_TX_MASK, &v, true);
	}

	ret = devm_request_threaded_irq(dev, irq, NULL, s2mps_keys_irq, IRQF_ONESHOT,
					"s2mps25-keys", k);
	if (ret)
		return ret;
	device_init_wakeup(dev, true);
	enable_irq_wake(irq);
	dev_info(dev, "power and volume-down keys\n");
	return 0;
}


/*
 * The PMIC's RTC (register block 0x04): binary, 24 h, msec..year at 0x04..0x0b. Reads latch
 * through UPDATE.RUDR, writes through UPDATE.WUDR. Layout from Samsung's rtc-s2mps25.
 */
#define S2MPS_TYPE_RTC		0x04
#define S2MPS_RTC_UPDATE	0x02
#define S2MPS_RTC_RUDR		BIT(0)
#define S2MPS_RTC_WUDR		BIT(1)
#define S2MPS_RTC_SEC		0x05
#define S2MPS_RTC_HOUR_PM	BIT(6)

static int s2mps_rtc_latch(struct s2mps_acpm *pmic, u8 bit)
{
	u8 v = bit;
	int ret = s2mps_pm_rw(pmic, S2MPS_TYPE_RTC, S2MPS_RTC_UPDATE, &v, true);

	usleep_range(1000, 1500);
	return ret;
}

static int s2mps_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct s2mps_acpm *pmic = dev_get_drvdata(dev);
	u8 d[7];
	int i, ret;

	ret = s2mps_rtc_latch(pmic, S2MPS_RTC_RUDR);
	for (i = 0; !ret && i < 7; i++)
		ret = s2mps_pm_rw(pmic, S2MPS_TYPE_RTC, S2MPS_RTC_SEC + i, &d[i], false);
	if (ret)
		return ret;
	tm->tm_sec = d[0] & 0x7f;
	tm->tm_min = d[1] & 0x7f;
	tm->tm_hour = d[2] & 0x1f;
	tm->tm_wday = d[3] & 0x7f ? __fls(d[3] & 0x7f) : 0;
	tm->tm_mday = d[4] & 0x1f;
	tm->tm_mon = (d[5] & 0x0f) - 1;
	tm->tm_year = (d[6] & 0x7f) + 100;
	return 0;
}

static int s2mps_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct s2mps_acpm *pmic = dev_get_drvdata(dev);
	u8 d[7] = {
		tm->tm_sec, tm->tm_min,
		tm->tm_hour | (tm->tm_hour >= 12 ? S2MPS_RTC_HOUR_PM : 0),
		BIT(tm->tm_wday), tm->tm_mday, tm->tm_mon + 1, tm->tm_year - 100,
	};
	int i, ret = 0;

	for (i = 0; !ret && i < 7; i++)
		ret = s2mps_pm_rw(pmic, S2MPS_TYPE_RTC, S2MPS_RTC_SEC + i, &d[i], true);
	return ret ?: s2mps_rtc_latch(pmic, S2MPS_RTC_WUDR);
}

static const struct rtc_class_ops s2mps_rtc_ops = {
	.read_time = s2mps_rtc_read_time,
	.set_time = s2mps_rtc_set_time,
};

static int s2mps_rtc_init(struct device *dev, struct s2mps_acpm *pmic)
{
	struct rtc_device *rtc;

	if (!of_property_read_bool(dev->of_node, "samsung,rtc"))
		return 0;
	dev_set_drvdata(dev, pmic);
	rtc = devm_rtc_allocate_device(dev);
	if (IS_ERR(rtc))
		return PTR_ERR(rtc);
	rtc->ops = &s2mps_rtc_ops;
	rtc->range_min = RTC_TIMESTAMP_BEGIN_2000;
	rtc->range_max = RTC_TIMESTAMP_END_2099;
	return devm_rtc_register_device(rtc);
}


/*
 * GPIOs of the sub PMIC (S2MPS26), outputs only so far (WLAN_EN). Pin config at 0x12 + pin in
 * block 0x0b (bit 6 output enable), level in 0x0e + pin / 8; the AP drives an output's level
 * through a VGPIO register in SYSREG_ALIVE (4 pins a word: value bit n, enable bit n + 4).
 * Layout from Samsung's pinctrl-samsung-s2mps26.
 */
#define S2MPS_TYPE_GPIO		0x0b
#define S2MPS_GPIO_STATUS	0x0e
#define S2MPS_GPIO_SET		0x12
#define S2MPS_GPIO_OEN		BIT(6)
#define S2MPS_GPIO_NUM		26
#define S2MPS_VGPIO_BASE	(0x15820000 + 0x82c)

struct s2mps_gpio {
	struct gpio_chip gc;
	struct s2mps_acpm *pmic;
	void __iomem *vgpio;
	struct mutex lock;
};

static int s2mps_gpio_get(struct gpio_chip *gc, unsigned int pin)
{
	struct s2mps_gpio *g = gpiochip_get_data(gc);
	u8 v;
	int ret = s2mps_pm_rw(g->pmic, S2MPS_TYPE_GPIO, S2MPS_GPIO_STATUS + pin / 8, &v, false);

	return ret ?: !!(v & BIT(pin % 8));
}

static int s2mps_gpio_set(struct gpio_chip *gc, unsigned int pin, int val)
{
	struct s2mps_gpio *g = gpiochip_get_data(gc);
	void __iomem *r = g->vgpio + (pin / 4) * 4;
	u32 w;

	mutex_lock(&g->lock);
	w = readl(r) | BIT(pin % 4 + 4);
	if (val)
		w |= BIT(pin % 4);
	else
		w &= ~BIT(pin % 4);
	writel(w, r);
	mutex_unlock(&g->lock);
	return 0;
}

static int s2mps_gpio_direction_output(struct gpio_chip *gc, unsigned int pin, int val)
{
	struct s2mps_gpio *g = gpiochip_get_data(gc);
	u8 v;
	int ret;

	ret = s2mps_pm_rw(g->pmic, S2MPS_TYPE_GPIO, S2MPS_GPIO_SET + pin, &v, false);
	if (ret)
		return ret;
	v |= S2MPS_GPIO_OEN;
	ret = s2mps_pm_rw(g->pmic, S2MPS_TYPE_GPIO, S2MPS_GPIO_SET + pin, &v, true);
	return ret ?: s2mps_gpio_set(gc, pin, val);
}

static int s2mps_gpio_get_direction(struct gpio_chip *gc, unsigned int pin)
{
	struct s2mps_gpio *g = gpiochip_get_data(gc);
	u8 v;
	int ret = s2mps_pm_rw(g->pmic, S2MPS_TYPE_GPIO, S2MPS_GPIO_SET + pin, &v, false);

	if (ret)
		return ret;
	return v & S2MPS_GPIO_OEN ? GPIO_LINE_DIRECTION_OUT : GPIO_LINE_DIRECTION_IN;
}

static int s2mps_gpio_init(struct device *dev, struct s2mps_acpm *pmic)
{
	struct s2mps_gpio *g;

	if (!of_property_read_bool(dev->of_node, "gpio-controller"))
		return 0;
	g = devm_kzalloc(dev, sizeof(*g), GFP_KERNEL);
	if (!g)
		return -ENOMEM;
	g->pmic = pmic;
	mutex_init(&g->lock);
	g->vgpio = devm_ioremap(dev, S2MPS_VGPIO_BASE, DIV_ROUND_UP(S2MPS_GPIO_NUM, 4) * 4);
	if (!g->vgpio)
		return -ENOMEM;
	g->gc.label = "s2mps26-gpio";
	g->gc.parent = dev;
	g->gc.owner = THIS_MODULE;
	g->gc.base = -1;
	g->gc.ngpio = S2MPS_GPIO_NUM;
	g->gc.can_sleep = true;
	g->gc.get = s2mps_gpio_get;
	g->gc.set = s2mps_gpio_set;
	g->gc.direction_output = s2mps_gpio_direction_output;
	g->gc.get_direction = s2mps_gpio_get_direction;
	return devm_gpiochip_add_data(dev, &g->gc, g);
}

struct s2mps_acpm_data {
	const struct regulator_desc *descs;
	unsigned int num_descs;
	u8 sid;
};

static int s2mps_acpm_probe(struct platform_device *pdev)
{
	const struct s2mps_acpm_data *data = of_device_get_match_data(&pdev->dev);
	struct device *dev = &pdev->dev;
	struct regulator_config config = { };
	struct device_node *regs_np;
	struct s2mps_acpm *pmic;
	struct regmap *regmap;
	unsigned int i;
	int ret;

	pmic = devm_kzalloc(dev, sizeof(*pmic), GFP_KERNEL);
	if (!pmic)
		return -ENOMEM;
	pmic->sid = data->sid;

	pmic->acpm = devm_acpm_get_by_node(dev, dev->parent->of_node);
	if (IS_ERR(pmic->acpm))
		return dev_err_probe(dev, PTR_ERR(pmic->acpm), "no ACPM handle\n");

	regmap = devm_regmap_init(dev, NULL, pmic, &s2mps_acpm_regmap);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	ret = s2mps_keys_init(dev, pmic);
	if (ret)
		dev_warn(dev, "keys: %d\n", ret);
	ret = s2mps_rtc_init(dev, pmic);
	if (ret)
		dev_warn(dev, "rtc: %d\n", ret);
	ret = s2mps_gpio_init(dev, pmic);
	if (ret)
		dev_warn(dev, "gpio: %d\n", ret);

	regs_np = of_get_child_by_name(dev->of_node, "regulators");
	if (!regs_np)
		return 0;

	config.dev = dev;
	config.regmap = regmap;

	for (i = 0; i < data->num_descs; i++) {
		const struct regulator_desc *desc = &data->descs[i];
		struct device_node *np = of_get_child_by_name(regs_np, desc->of_match);
		struct regulator_dev *rdev;

		if (!np)
			continue;
		of_node_put(np);

		rdev = devm_regulator_register(dev, desc, &config);
		if (IS_ERR(rdev)) {
			of_node_put(regs_np);
			return dev_err_probe(dev, PTR_ERR(rdev),
					     "failed to register %s\n", desc->name);
		}
	}
	of_node_put(regs_np);

	return 0;
}

static const struct s2mps_acpm_data s2mps25_data = {
	.descs = s2mps25_regulators,
	.num_descs = ARRAY_SIZE(s2mps25_regulators),
	.sid = 0,
};

static const struct s2mps_acpm_data s2mps26_data = {
	.descs = s2mps26_regulators,
	.num_descs = ARRAY_SIZE(s2mps26_regulators),
	.sid = 1,
};

static const struct s2mps_acpm_data s2mpm07_data = {
	.descs = s2mpm07_regulators,
	.num_descs = ARRAY_SIZE(s2mpm07_regulators),
	.sid = 2,
};

static const struct of_device_id s2mps_acpm_of_match[] = {
	{ .compatible = "samsung,s2mps25-pmic", .data = &s2mps25_data },
	{ .compatible = "samsung,s2mps26-pmic", .data = &s2mps26_data },
	{ .compatible = "samsung,s2mpm07-pmic", .data = &s2mpm07_data },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mps_acpm_of_match);

static struct platform_driver s2mps_acpm_driver = {
	.driver = {
		.name = "s2mps25-acpm-regulator",
		.of_match_table = s2mps_acpm_of_match,
	},
	.probe = s2mps_acpm_probe,
};
module_platform_driver(s2mps_acpm_driver);

MODULE_DESCRIPTION("Samsung S2MPS25/S2MPS26 regulators over ACPM");
MODULE_LICENSE("GPL");
