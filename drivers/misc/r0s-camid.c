// SPDX-License-Identifier: GPL-2.0
/*
 * r0s-camid: power one Galaxy S22 (r0s) camera sensor up in stock's order, read
 * its chip ID over I2C, and power it down again in stock's order.
 *
 * Everything comes from the DT node, written from stock's sensor module node
 * (camera/vendor/mcd/rsv/s5e9925-r0s_camera.dtsi and module_*.dtsi of Samsung's
 * s5e9925 kernel; the live stock DT agrees):
 *
 *   i2c-bus            the sensor's I2C bus
 *   vibeos,i2c-addr    the sensor's address
 *   vibeos,supplies    supply names; each has a <name>-supply phandle, and
 *   vibeos,supply-microvolt  the voltage stock gives it: a supply that is set
 *                      to anything else is not switched on (refused)
 *   reset-gpios        the reset line; "reset:1/0" drives it high/low (raw
 *                      level, as stock's PIN_OUTPUT, setup-is-module.c:313-320)
 *   clocks, vibeos,mclk-hz  the sensor clock and its rate; "mclk:on" refuses a
 *                      rate the clock cannot give exactly
 *   vibeos,pin-gpios, vibeos,pin-names   the pins whose function, pull and drive
 *                      the "pins:NAME" steps set: stock's pin states (the MCLK
 *                      pin's, the I2C bus pins' on_i2c / off_i2c)
 *   vibeos,pinconf-names, vibeos,pinconf-N   named sets of <pin func pud drv>,
 *                      written in that order through the pin controller's own
 *                      driver (pinctrl_gpio_set_config(), the Samsung driver's
 *                      PINCFG_TYPE_FUNC/PUD/DRV, under its bank lock). Not pinctrl
 *                      states: the Samsung driver only knows the pin functions of
 *                      the boot DT, so an overlay cannot add a function state.
 *   vibeos,power-on, vibeos,power-on-delay-us     the steps and the delay after
 *   vibeos,power-off, vibeos,power-off-delay-us   each, as stock's sequences
 *                      (step kinds: supply:NAME, reset:1|0, pins:NAME, mclk:on|off;
 *                      in power-on also probe:LABEL, one read of the first id-reg,
 *                      tried once, whose answer or NACK is only recorded)
 *   vibeos,id-regs     <address bytes> pairs read after power-on, each tried up
 *                      to 5 times 10 ms apart (stock sensor_cis_check_rev(),
 *                      cis/is-cis.c:274-311). Reads only. The read buffer is
 *                      filled with 0xa5 first, so a transfer that reports success
 *                      without data shows as 0xa5.
 *   vibeos,id-passes, vibeos,id-pass-delay-us   optional: read the id-regs that
 *                      many times (1-3), that long apart (at most 200 ms)
 *   vibeos,otp-writes, vibeos,otp-wait-us, vibeos,otp-regs   optional: the
 *                      <address value> 8-bit writes of stock's revision check
 *                      (OTP page select and read start), the wait after them
 *                      (at most 20 ms) and the <address bytes> reads then made.
 *                      Used only by the "otp" attribute.
 *
 *   vibeos,hold-max-ms optional: the longest the "hold" attribute may keep the
 *                      sensor powered (default 15000, at most 60000)
 *
 * Probe only collects these and logs the plan: it switches nothing. Writing 1
 * to the "run" attribute runs power-on, the ID read passes and power-off once;
 * writing 1 to "otp" runs power-on, one ID pass, the OTP writes and reads, and
 * power-off. The "result" attribute and the log say what came back. If a
 * power-on step fails, power-off runs for what was switched on. Every step is
 * bounded: regulator enables wait their enable time, the I2C transfers time out
 * in the bus driver, the clock gate polls at most 100 us.
 *
 * For a streaming test, "hold" = 1 runs power-on and one ID pass and keeps the
 * sensor powered; "hold" = 0, the end of vibeos,hold-max-ms, unbinding or
 * rmmod run power-off. While it is held, the "table" attribute takes register
 * accesses as text, one per line, executed in order, each I2C transfer bounded
 * by the bus driver (a line that fails stops the table; "result" says where):
 *   w8 AAAA VV           8-bit write to the 16-bit address AAAA
 *   w16 AAAA VVVV        16-bit write (big endian, as the sensors take them)
 *   burst AAAA VVVV ...  one transfer: AAAA, then up to 64 16-bit words
 *                        (stock's burst writes, auto-increment)
 *   r8 AAAA / r16 AAAA   a read, its value appended to "result"
 *   delay US             at most 100000
 *   # ...                a comment
 * Writes reach nothing but the sensor's own registers on its own bus: no rail,
 * pin, clock or SoC register is touched by "table".
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/sprintf.h>
#include <linux/stdarg.h>
#include <linux/string.h>
#include <linux/workqueue.h>

#define CAMID_MAX_SUPPLIES	12
#define CAMID_MAX_STEPS		24
#define CAMID_MAX_IDREGS	16
#define CAMID_MAX_PASSES	3
#define CAMID_MAX_OTP		4
#define CAMID_ID_TRIES		5
#define CAMID_MAX_PINS		4
#define CAMID_MAX_PINCONFS	6
#define CAMID_MAX_PINCFG	4
#define CAMID_HOLD_MS		15000
#define CAMID_HOLD_MAX_MS	60000
#define CAMID_BURST_MAX		64

/* drivers/pinctrl/samsung/pinctrl-samsung.h: enum pincfg_type, PINCFG_PACK() */
#define SAMSUNG_PINCFG_TYPE_FUNC	0
#define SAMSUNG_PINCFG_TYPE_DAT		1
#define SAMSUNG_PINCFG_TYPE_PUD		2
#define SAMSUNG_PINCFG_TYPE_DRV		3
#define SAMSUNG_PINCFG_PACK(t, v)	(((unsigned long)(v) << 8) | (t))

enum camid_kind { ST_SUPPLY, ST_RESET, ST_PINS, ST_MCLK, ST_PROBE };

struct camid_pincfg {
	u32 pin, func, pud, drv;
};

struct camid_pinconf {
	const char *name;
	int n;
	struct camid_pincfg cfg[CAMID_MAX_PINCFG];
};

struct camid_step {
	enum camid_kind kind;
	const char *text;
	int arg;			/* supply or pinconf index, or 1 (on/high) / 0 (off/low) */
	u32 delay_us;
};

struct camid {
	struct device *dev;
	struct mutex lock;
	const char *label;
	struct i2c_adapter *adap;
	u16 addr;
	int npins, npinconf;
	struct gpio_desc *pin[CAMID_MAX_PINS];
	const char *pin_name[CAMID_MAX_PINS];
	struct camid_pinconf pinconf[CAMID_MAX_PINCONFS];
	int nsup;
	const char *sup_name[CAMID_MAX_SUPPLIES];
	struct regulator *sup[CAMID_MAX_SUPPLIES];
	u32 sup_uv[CAMID_MAX_SUPPLIES];
	bool sup_on[CAMID_MAX_SUPPLIES];
	struct gpio_desc *reset;
	struct clk *mclk;
	u32 mclk_hz;
	bool mclk_on, reset_set;
	bool pins_set[CAMID_MAX_PINCONFS];
	int non, noff;
	struct camid_step on[CAMID_MAX_STEPS], off[CAMID_MAX_STEPS];
	int nid;
	u32 id_reg[CAMID_MAX_IDREGS], id_len[CAMID_MAX_IDREGS];
	u32 id_passes, id_pass_delay_us;
	int notpw, notpr;
	u32 otpw_reg[CAMID_MAX_OTP], otpw_val[CAMID_MAX_OTP];
	u32 otpr_reg[CAMID_MAX_OTP], otpr_len[CAMID_MAX_OTP];
	u32 otp_wait_us;
	int rlen;
	char result[1024];
	bool held;
	u32 hold_max_ms;
	struct delayed_work hold_off;
	unsigned int tbl_lines, tbl_writes;
};

static __printf(2, 3) void camid_res(struct camid *c, const char *fmt, ...)
{
	va_list args;

	va_start(args, fmt);
	c->rlen += vscnprintf(c->result + c->rlen, sizeof(c->result) - c->rlen, fmt, args);
	va_end(args);
}

static void camid_delay(u32 us)
{
	if (!us)
		return;
	if (us < 1000)
		udelay(us);
	else
		usleep_range(us, us + 100);
}

static int camid_supply_index(struct camid *c, const char *name)
{
	int i;

	for (i = 0; i < c->nsup; i++)
		if (!strcmp(c->sup_name[i], name))
			return i;
	return -ENOENT;
}

static int camid_pinconf_index(struct camid *c, const char *name)
{
	int i;

	for (i = 0; i < c->npinconf; i++)
		if (!strcmp(c->pinconf[i].name, name))
			return i;
	return -ENOENT;
}

/* one pin's function, pull and drive, in that order, as a pinctrl state of the Samsung driver */
static int camid_pin_set(struct camid *c, const struct camid_pincfg *p)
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

static int camid_pins(struct camid *c, int idx)
{
	struct camid_pinconf *pc = &c->pinconf[idx];
	int i, ret;

	for (i = 0; i < pc->n; i++) {
		ret = camid_pin_set(c, &pc->cfg[i]);
		if (ret)
			return ret;
	}
	return 0;
}

static int camid_parse_pins(struct camid *c)
{
	struct device *dev = c->dev;
	struct device_node *np = dev->of_node;
	char prop[24];
	int i, j, n;

	n = gpiod_count(dev, "vibeos,pin");
	if (n <= 0 || n > CAMID_MAX_PINS || of_property_count_strings(np, "vibeos,pin-names") != n)
		return dev_err_probe(dev, -EINVAL, "vibeos,pin-gpios / vibeos,pin-names\n");
	c->npins = n;
	for (i = 0; i < n; i++) {
		of_property_read_string_index(np, "vibeos,pin-names", i, &c->pin_name[i]);
		c->pin[i] = devm_gpiod_get_index(dev, "vibeos,pin", i, GPIOD_ASIS);
		if (IS_ERR(c->pin[i]))
			return dev_err_probe(dev, PTR_ERR(c->pin[i]), "pin %s\n", c->pin_name[i]);
	}
	n = of_property_count_strings(np, "vibeos,pinconf-names");
	if (n <= 0 || n > CAMID_MAX_PINCONFS)
		return dev_err_probe(dev, -EINVAL, "vibeos,pinconf-names\n");
	c->npinconf = n;
	for (i = 0; i < n; i++) {
		struct camid_pinconf *pc = &c->pinconf[i];
		u32 v[4 * CAMID_MAX_PINCFG];
		int cnt;

		of_property_read_string_index(np, "vibeos,pinconf-names", i, &pc->name);
		snprintf(prop, sizeof(prop), "vibeos,pinconf-%d", i);
		cnt = of_property_count_u32_elems(np, prop);
		if (cnt <= 0 || cnt % 4 || cnt > 4 * CAMID_MAX_PINCFG)
			return dev_err_probe(dev, -EINVAL, "%s\n", prop);
		of_property_read_u32_array(np, prop, v, cnt);
		pc->n = cnt / 4;
		for (j = 0; j < pc->n; j++) {
			struct camid_pincfg *p = &pc->cfg[j];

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

static int camid_parse_steps(struct camid *c, const char *prop, const char *dprop,
			     struct camid_step *steps, int *n, bool on)
{
	struct device *dev = c->dev;
	struct device_node *np = dev->of_node;
	int i, cnt, dcnt;

	cnt = of_property_count_strings(np, prop);
	dcnt = of_property_count_u32_elems(np, dprop);
	if (cnt <= 0 || cnt > CAMID_MAX_STEPS || dcnt != cnt)
		return dev_err_probe(dev, -EINVAL, "%s: %d steps, %s: %d delays\n",
				     prop, cnt, dprop, dcnt);
	for (i = 0; i < cnt; i++) {
		struct camid_step *s = &steps[i];
		const char *t, *arg;

		of_property_read_string_index(np, prop, i, &t);
		of_property_read_u32_index(np, dprop, i, &s->delay_us);
		if (s->delay_us > 20000)
			return dev_err_probe(dev, -EINVAL, "%s[%d]: delay %u us > 20 ms\n",
					     prop, i, s->delay_us);
		s->text = t;
		arg = strchr(t, ':');
		if (!arg)
			return dev_err_probe(dev, -EINVAL, "%s[%d] '%s': no ':'\n", prop, i, t);
		arg++;
		if (!strncmp(t, "supply:", 7)) {
			s->kind = ST_SUPPLY;
			s->arg = camid_supply_index(c, arg);
			if (s->arg < 0)
				return dev_err_probe(dev, -EINVAL, "%s[%d]: no supply %s\n", prop, i, arg);
		} else if (!strncmp(t, "mclk:", 5)) {
			s->kind = ST_MCLK;
			if (strcmp(arg, on ? "on" : "off"))
				return dev_err_probe(dev, -EINVAL, "%s[%d] '%s': only '%s' here\n",
						     prop, i, t, on ? "on" : "off");
			s->arg = on;
		} else if (!strncmp(t, "reset:", 6)) {
			s->kind = ST_RESET;
			if (strcmp(arg, "0") && strcmp(arg, "1"))
				return dev_err_probe(dev, -EINVAL, "%s[%d] '%s'\n", prop, i, t);
			s->arg = arg[0] == '1';
		} else if (!strncmp(t, "probe:", 6)) {
			if (!on)
				return dev_err_probe(dev, -EINVAL, "%s[%d] '%s': only in power-on\n",
						     prop, i, t);
			s->kind = ST_PROBE;
			s->arg = 0;
		} else if (!strncmp(t, "pins:", 5)) {
			s->kind = ST_PINS;
			s->arg = camid_pinconf_index(c, arg);
			if (s->arg < 0)
				return dev_err_probe(dev, -EINVAL, "%s[%d]: no pinconf %s\n", prop, i, arg);
		} else {
			return dev_err_probe(dev, -EINVAL, "%s[%d] '%s': unknown step\n", prop, i, t);
		}
	}
	*n = cnt;
	return 0;
}

static int camid_read(struct camid *c, u32 reg, u32 len, u32 *val);

static int camid_step_on(struct camid *c, struct camid_step *s)
{
	struct device *dev = c->dev;
	long rate;
	int ret, uv;

	switch (s->kind) {
	case ST_SUPPLY:
		uv = regulator_get_voltage(c->sup[s->arg]);
		if (uv != c->sup_uv[s->arg]) {
			dev_err(dev, "%s: %s is set to %d uV, stock's is %u uV: refused\n",
				s->text, c->sup_name[s->arg], uv, c->sup_uv[s->arg]);
			return -EINVAL;
		}
		ret = regulator_enable(c->sup[s->arg]);
		if (ret)
			return ret;
		c->sup_on[s->arg] = true;
		dev_info(dev, "%s: on at %d uV (enabled %d)\n", s->text, uv,
			 regulator_is_enabled(c->sup[s->arg]));
		return 0;
	case ST_RESET:
		ret = gpiod_direction_output_raw(c->reset, s->arg);
		c->reset_set = true;
		dev_info(dev, "%s: reset line %s (%d), reads %d\n", s->text, s->arg ? "high" : "low",
			 ret, gpiod_get_raw_value(c->reset));
		return ret;
	case ST_PINS:
		dev_info(dev, "%s:\n", s->text);
		c->pins_set[s->arg] = true;
		return camid_pins(c, s->arg);
	case ST_MCLK:
		rate = clk_round_rate(c->mclk, c->mclk_hz);
		if (rate != c->mclk_hz) {
			dev_err(dev, "%s: the clock gives %ld Hz for %u Hz: refused\n",
				s->text, rate, c->mclk_hz);
			return -EINVAL;
		}
		ret = clk_set_rate(c->mclk, c->mclk_hz);
		if (ret)
			return ret;
		ret = clk_prepare_enable(c->mclk);
		if (ret)
			return ret;
		c->mclk_on = true;
		dev_info(dev, "%s: %lu Hz\n", s->text, clk_get_rate(c->mclk));
		return 0;
	case ST_PROBE: {
		u32 val;

		/* one try, recorded only: a NACK here is an answer, not a failure */
		ret = camid_read(c, c->id_reg[0], c->id_len[0], &val);
		if (ret) {
			dev_info(dev, "%s: reg 0x%04x: no answer (%d)\n", s->text, c->id_reg[0], ret);
			camid_res(c, " [%s 0x%04x=no-answer(%d)]", s->text, c->id_reg[0], ret);
		} else {
			dev_info(dev, "%s: reg 0x%04x = 0x%0*x\n", s->text, c->id_reg[0],
				 2 * (int)c->id_len[0], val);
			camid_res(c, " [%s 0x%04x=0x%0*x]", s->text, c->id_reg[0],
				  2 * (int)c->id_len[0], val);
		}
		return 0;
	}
	}
	return -EINVAL;
}

/*
 * A power-off pin set is wanted when power-on wrote any pin it covers. The pins
 * written by power-on are those of the pin sets its steps applied.
 */
static bool camid_off_pins_wanted(struct camid *c, int idx)
{
	struct camid_pinconf *off = &c->pinconf[idx];
	int i, j, k;

	for (i = 0; i < c->npinconf; i++) {
		if (!c->pins_set[i])
			continue;
		for (j = 0; j < c->pinconf[i].n; j++)
			for (k = 0; k < off->n; k++)
				if (c->pinconf[i].cfg[j].pin == off->cfg[k].pin)
					return true;
	}
	return false;
}

/* power-off step: only for what power-on switched */
static void camid_step_off(struct camid *c, struct camid_step *s)
{
	struct device *dev = c->dev;
	int ret;

	switch (s->kind) {
	case ST_SUPPLY:
		if (!c->sup_on[s->arg])
			return;
		ret = regulator_disable(c->sup[s->arg]);
		if (!ret)
			c->sup_on[s->arg] = false;
		dev_info(dev, "%s: off (%d, enabled %d)\n", s->text, ret,
			 regulator_is_enabled(c->sup[s->arg]));
		break;
	case ST_RESET:
		if (!c->reset_set)
			return;
		ret = gpiod_direction_output_raw(c->reset, s->arg);
		dev_info(dev, "%s: reset line %s (%d), reads %d\n", s->text, s->arg ? "high" : "low",
			 ret, gpiod_get_raw_value(c->reset));
		break;
	case ST_PINS:
		/* the off set of a pin group runs only if power-on set the group's on set */
		if (!camid_off_pins_wanted(c, s->arg))
			return;
		dev_info(dev, "%s:\n", s->text);
		ret = camid_pins(c, s->arg);
		if (ret)
			dev_err(dev, "%s failed (%d)\n", s->text, ret);
		break;
	case ST_MCLK:
		if (!c->mclk_on)
			return;
		clk_disable_unprepare(c->mclk);
		c->mclk_on = false;
		dev_info(dev, "%s\n", s->text);
		break;
	case ST_PROBE:
		return;
	}
	camid_delay(s->delay_us);
}

static int camid_read(struct camid *c, u32 reg, u32 len, u32 *val)
{
	u8 a[2] = { reg >> 8, reg & 0xff }, d[4] = { 0xa5, 0xa5, 0xa5, 0xa5 };
	struct i2c_msg msg[2] = {
		{ .addr = c->addr, .flags = 0, .len = 2, .buf = a },
		{ .addr = c->addr, .flags = I2C_M_RD, .len = len, .buf = d },
	};
	int ret, i;

	ret = i2c_transfer(c->adap, msg, 2);
	if (ret != 2)
		return ret < 0 ? ret : -EIO;
	*val = 0;
	for (i = 0; i < len; i++)
		*val = (*val << 8) | d[i];
	return 0;
}

static void camid_power_off(struct camid *c)
{
	int i;

	for (i = 0; i < c->noff; i++)
		camid_step_off(c, &c->off[i]);
	c->reset_set = false;
	memset(c->pins_set, 0, sizeof(c->pins_set));
	for (i = 0; i < c->nsup; i++)
		if (c->sup_on[i])
			dev_err(c->dev, "%s still on after power-off: not in vibeos,power-off\n",
				c->sup_name[i]);
}

/* one pass over the id-regs; stops at the first register that does not answer */
static int camid_id_pass(struct camid *c, int pass)
{
	struct device *dev = c->dev;
	int i, t, ret = 0;
	u32 val;

	camid_res(c, " | pass %d:", pass);
	for (i = 0; i < c->nid; i++) {
		for (t = 1; t <= CAMID_ID_TRIES; t++) {
			ret = camid_read(c, c->id_reg[i], c->id_len[i], &val);
			if (!ret)
				break;
			if (t < CAMID_ID_TRIES)
				usleep_range(10000, 10100);
		}
		if (ret) {
			dev_err(dev, "%s: pass %d reg 0x%04x: no answer after %d tries (%d)\n",
				c->label, pass, c->id_reg[i], CAMID_ID_TRIES, ret);
			camid_res(c, " 0x%04x=no-answer(%d)", c->id_reg[i], ret);
			return ret;
		}
		dev_info(dev, "%s: pass %d reg 0x%04x = 0x%0*x (try %d)\n", c->label, pass,
			 c->id_reg[i], 2 * (int)c->id_len[i], val, t);
		camid_res(c, " 0x%04x=0x%0*x", c->id_reg[i], 2 * (int)c->id_len[i], val);
	}
	return 0;
}

static int camid_write8(struct camid *c, u32 reg, u32 val)
{
	u8 b[3] = { reg >> 8, reg & 0xff, val };
	struct i2c_msg msg = { .addr = c->addr, .flags = 0, .len = 3, .buf = b };
	int ret = i2c_transfer(c->adap, &msg, 1);

	return ret == 1 ? 0 : ret < 0 ? ret : -EIO;
}

/* stock's revision check: the OTP writes, the wait, the reads (each read tried up to 5 times) */
static int camid_otp(struct camid *c)
{
	struct device *dev = c->dev;
	int i, t, ret;
	u32 val;

	camid_res(c, " | otp:");
	for (i = 0; i < c->notpw; i++) {
		ret = camid_write8(c, c->otpw_reg[i], c->otpw_val[i]);
		dev_info(dev, "%s: otp write 0x%04x = 0x%02x (%d)\n", c->label, c->otpw_reg[i],
			 c->otpw_val[i], ret);
		camid_res(c, " w0x%04x=0x%02x(%d)", c->otpw_reg[i], c->otpw_val[i], ret);
		if (ret)
			return ret;
	}
	camid_delay(c->otp_wait_us);
	for (i = 0; i < c->notpr; i++) {
		for (t = 1; t <= CAMID_ID_TRIES; t++) {
			ret = camid_read(c, c->otpr_reg[i], c->otpr_len[i], &val);
			if (!ret)
				break;
			if (t < CAMID_ID_TRIES)
				usleep_range(10000, 10100);
		}
		if (ret) {
			camid_res(c, " 0x%04x=no-answer(%d)", c->otpr_reg[i], ret);
			return ret;
		}
		dev_info(dev, "%s: otp reg 0x%04x = 0x%0*x (try %d)\n", c->label, c->otpr_reg[i],
			 2 * (int)c->otpr_len[i], val, t);
		camid_res(c, " 0x%04x=0x%0*x", c->otpr_reg[i], 2 * (int)c->otpr_len[i], val);
	}
	return 0;
}

static int camid_run(struct camid *c, bool otp)
{
	struct device *dev = c->dev;
	int i, ret = 0, passes = otp ? 1 : c->id_passes;

	c->rlen = 0;
	c->result[0] = 0;
	camid_res(c, "%s @0x%02x%s:", c->label, c->addr, otp ? " (otp)" : "");
	dev_info(dev, "%s: power-on\n", c->label);
	for (i = 0; i < c->non; i++) {
		ret = camid_step_on(c, &c->on[i]);
		if (ret) {
			dev_err(dev, "%s: step %d '%s' failed (%d): power-off\n",
				c->label, i, c->on[i].text, ret);
			camid_res(c, " power-on step '%s' failed (%d)", c->on[i].text, ret);
			goto off;
		}
		camid_delay(c->on[i].delay_us);
	}

	for (i = 1; i <= passes; i++) {
		if (i > 1) {
			if (c->id_pass_delay_us >= 20000)
				msleep(c->id_pass_delay_us / 1000);
			else
				camid_delay(c->id_pass_delay_us);
		}
		ret = camid_id_pass(c, i);
		if (ret)
			goto off;
	}
	if (otp)
		ret = camid_otp(c);
off:
	dev_info(dev, "%s: power-off\n", c->label);
	camid_power_off(c);
	dev_info(dev, "result: %s\n", c->result);
	return ret;
}

/* power-on and one ID pass, then the sensor stays powered: "hold" */
static int camid_hold_on(struct camid *c)
{
	struct device *dev = c->dev;
	int i, ret;

	c->rlen = 0;
	c->result[0] = 0;
	c->tbl_lines = c->tbl_writes = 0;
	camid_res(c, "%s @0x%02x (hold):", c->label, c->addr);
	dev_info(dev, "%s: power-on (hold, at most %u ms)\n", c->label, c->hold_max_ms);
	for (i = 0; i < c->non; i++) {
		ret = camid_step_on(c, &c->on[i]);
		if (ret) {
			dev_err(dev, "%s: step %d '%s' failed (%d): power-off\n",
				c->label, i, c->on[i].text, ret);
			camid_res(c, " power-on step '%s' failed (%d)", c->on[i].text, ret);
			goto off;
		}
		camid_delay(c->on[i].delay_us);
	}
	ret = camid_id_pass(c, 1);
	if (ret)
		goto off;
	c->held = true;
	schedule_delayed_work(&c->hold_off, msecs_to_jiffies(c->hold_max_ms));
	camid_res(c, " | held");
	return 0;
off:
	dev_info(dev, "%s: power-off\n", c->label);
	camid_power_off(c);
	return ret;
}

static void camid_hold_release(struct camid *c, const char *why)
{
	if (!c->held)
		return;
	c->held = false;
	dev_info(c->dev, "%s: power-off (%s; table: %u lines, %u writes)\n", c->label, why,
		 c->tbl_lines, c->tbl_writes);
	camid_res(c, " | power-off (%s)", why);
	camid_power_off(c);
}

static void camid_hold_expired(struct work_struct *w)
{
	struct camid *c = container_of(to_delayed_work(w), struct camid, hold_off);

	mutex_lock(&c->lock);
	if (c->held)
		dev_warn(c->dev, "%s: hold expired after %u ms\n", c->label, c->hold_max_ms);
	camid_hold_release(c, "hold expired");
	mutex_unlock(&c->lock);
}

static int camid_write(struct camid *c, u8 *b, u16 len)
{
	struct i2c_msg msg = { .addr = c->addr, .flags = 0, .len = len, .buf = b };
	int ret = i2c_transfer(c->adap, &msg, 1);

	return ret == 1 ? 0 : ret < 0 ? ret : -EIO;
}

/* one "table" line; returns 0, or a negative errno that stops the table */
static int camid_table_line(struct camid *c, char *line)
{
	u8 b[2 + 2 * CAMID_BURST_MAX];
	char *tok, *op;
	u32 reg, val;
	int n, ret;

	line = strim(line);
	if (!*line || *line == '#')
		return 0;
	c->tbl_lines++;
	op = strsep(&line, " \t");
	tok = strsep(&line, " \t");
	if (!tok)
		return -EINVAL;
	if (!strcmp(op, "delay")) {
		if (kstrtou32(tok, 0, &val) || val > 100000)
			return -EINVAL;
		if (val >= 20000)
			msleep(val / 1000);
		else
			camid_delay(val);
		return 0;
	}
	if (kstrtou32(tok, 16, &reg) || reg > 0xffff)
		return -EINVAL;
	b[0] = reg >> 8;
	b[1] = reg & 0xff;
	if (!strcmp(op, "r8") || !strcmp(op, "r16")) {
		ret = camid_read(c, reg, op[1] == '8' ? 1 : 2, &val);
		if (ret)
			return ret;
		camid_res(c, " r%04x=%0*x", reg, op[1] == '8' ? 2 : 4, val);
		dev_info(c->dev, "%s: table read 0x%04x = 0x%x\n", c->label, reg, val);
		return 0;
	}
	if (!strcmp(op, "w8") || !strcmp(op, "w16")) {
		bool w16 = op[1] == '1';

		tok = strsep(&line, " \t");
		if (!tok || kstrtou32(tok, 16, &val) || val > (w16 ? 0xffff : 0xff))
			return -EINVAL;
		if (w16) {
			b[2] = val >> 8;
			b[3] = val & 0xff;
		} else {
			b[2] = val;
		}
		ret = camid_write(c, b, w16 ? 4 : 3);
		if (!ret)
			c->tbl_writes++;
		return ret;
	}
	if (!strcmp(op, "burst")) {
		for (n = 0; n < CAMID_BURST_MAX && (tok = strsep(&line, " \t")); ) {
			if (!*tok)
				continue;
			if (kstrtou32(tok, 16, &val) || val > 0xffff)
				return -EINVAL;
			b[2 + 2 * n] = val >> 8;
			b[3 + 2 * n] = val & 0xff;
			n++;
		}
		if (!n || (line && *strim(line)))
			return -EINVAL;	/* none, or more than CAMID_BURST_MAX words */
		ret = camid_write(c, b, 2 + 2 * n);
		if (!ret)
			c->tbl_writes++;
		return ret;
	}
	return -EINVAL;
}

static ssize_t table_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct camid *c = dev_get_drvdata(dev);
	char *copy, *p, *line;
	unsigned int first = 0;
	int ret = 0;

	copy = kmemdup_nul(buf, count, GFP_KERNEL);
	if (!copy)
		return -ENOMEM;
	mutex_lock(&c->lock);
	if (!c->held) {
		ret = -EPERM;	/* only while "hold" keeps the sensor powered */
		goto out;
	}
	first = c->tbl_lines;
	for (p = copy; (line = strsep(&p, "\n")); ) {
		ret = camid_table_line(c, line);
		if (ret) {
			dev_err(dev, "%s: table line %u '%s' failed (%d): table stopped\n",
				c->label, c->tbl_lines, line, ret);
			camid_res(c, " | table line %u failed (%d)", c->tbl_lines, ret);
			break;
		}
	}
	dev_info(dev, "%s: table: lines %u-%u, %u writes so far%s\n", c->label, first + 1,
		 c->tbl_lines, c->tbl_writes, ret ? ", STOPPED" : "");
out:
	mutex_unlock(&c->lock);
	kfree(copy);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(table);

static ssize_t hold_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct camid *c = dev_get_drvdata(dev);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;
	if (!on) {
		cancel_delayed_work_sync(&c->hold_off);
		mutex_lock(&c->lock);
		camid_hold_release(c, "hold 0");
		mutex_unlock(&c->lock);
		return count;
	}
	mutex_lock(&c->lock);
	ret = c->held ? -EBUSY : camid_hold_on(c);
	mutex_unlock(&c->lock);
	return ret ? ret : count;
}

static ssize_t hold_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct camid *c = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(c->held));
}
static DEVICE_ATTR_RW(hold);

static ssize_t run_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct camid *c = dev_get_drvdata(dev);
	bool go;
	int ret;

	ret = kstrtobool(buf, &go);
	if (ret)
		return ret;
	if (!go)
		return count;
	mutex_lock(&c->lock);
	if (c->held) {
		mutex_unlock(&c->lock);
		return -EBUSY;
	}
	ret = camid_run(c, false);
	mutex_unlock(&c->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(run);

static ssize_t otp_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct camid *c = dev_get_drvdata(dev);
	bool go;
	int ret;

	ret = kstrtobool(buf, &go);
	if (ret)
		return ret;
	if (!go)
		return count;
	if (!c->notpw)
		return -EINVAL;
	mutex_lock(&c->lock);
	if (c->held) {
		mutex_unlock(&c->lock);
		return -EBUSY;
	}
	ret = camid_run(c, true);
	mutex_unlock(&c->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(otp);

static ssize_t result_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct camid *c = dev_get_drvdata(dev);
	ssize_t n;

	mutex_lock(&c->lock);
	n = sysfs_emit(buf, "%s\n", c->result);
	mutex_unlock(&c->lock);
	return n;
}
static DEVICE_ATTR_RO(result);

static struct attribute *camid_attrs[] = {
	&dev_attr_run.attr,
	&dev_attr_otp.attr,
	&dev_attr_result.attr,
	&dev_attr_hold.attr,
	&dev_attr_table.attr,
	NULL
};
ATTRIBUTE_GROUPS(camid);

static void camid_put_adapter(void *data)
{
	i2c_put_adapter(data);
}

static int camid_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node, *bus;
	struct camid *c;
	u32 addr, idr[2 * CAMID_MAX_IDREGS], ov[2 * CAMID_MAX_OTP];
	int i, n, ret;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->dev = dev;
	mutex_init(&c->lock);
	INIT_DELAYED_WORK(&c->hold_off, camid_hold_expired);
	c->hold_max_ms = CAMID_HOLD_MS;
	of_property_read_u32(np, "vibeos,hold-max-ms", &c->hold_max_ms);
	if (!c->hold_max_ms || c->hold_max_ms > CAMID_HOLD_MAX_MS)
		return dev_err_probe(dev, -EINVAL, "vibeos,hold-max-ms\n");
	if (of_property_read_string(np, "vibeos,name", &c->label))
		c->label = dev_name(dev);
	c->rlen = strscpy(c->result, "not run", sizeof(c->result));

	bus = of_parse_phandle(np, "i2c-bus", 0);
	if (!bus)
		return dev_err_probe(dev, -EINVAL, "no i2c-bus\n");
	c->adap = of_get_i2c_adapter_by_node(bus);
	of_node_put(bus);
	if (!c->adap)
		return dev_err_probe(dev, -EPROBE_DEFER, "i2c bus not there yet\n");
	ret = devm_add_action_or_reset(dev, camid_put_adapter, c->adap);
	if (ret)
		return ret;
	if (of_property_read_u32(np, "vibeos,i2c-addr", &addr) || addr > 0x7f)
		return dev_err_probe(dev, -EINVAL, "vibeos,i2c-addr\n");
	c->addr = addr;

	ret = camid_parse_pins(c);
	if (ret)
		return ret;

	n = of_property_count_strings(np, "vibeos,supplies");
	if (n <= 0 || n > CAMID_MAX_SUPPLIES ||
	    of_property_count_u32_elems(np, "vibeos,supply-microvolt") != n)
		return dev_err_probe(dev, -EINVAL, "vibeos,supplies / vibeos,supply-microvolt\n");
	c->nsup = n;
	for (i = 0; i < n; i++) {
		of_property_read_string_index(np, "vibeos,supplies", i, &c->sup_name[i]);
		of_property_read_u32_index(np, "vibeos,supply-microvolt", i, &c->sup_uv[i]);
		c->sup[i] = devm_regulator_get(dev, c->sup_name[i]);
		if (IS_ERR(c->sup[i]))
			return dev_err_probe(dev, PTR_ERR(c->sup[i]), "supply %s\n", c->sup_name[i]);
	}

	c->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(c->reset))
		return dev_err_probe(dev, PTR_ERR(c->reset), "reset-gpios\n");
	c->mclk = devm_clk_get(dev, NULL);
	if (IS_ERR(c->mclk))
		return dev_err_probe(dev, PTR_ERR(c->mclk), "clock\n");
	if (of_property_read_u32(np, "vibeos,mclk-hz", &c->mclk_hz) || !c->mclk_hz)
		return dev_err_probe(dev, -EINVAL, "vibeos,mclk-hz\n");

	n = of_property_count_u32_elems(np, "vibeos,id-regs");
	if (n <= 0 || n % 2 || n > 2 * CAMID_MAX_IDREGS)
		return dev_err_probe(dev, -EINVAL, "vibeos,id-regs\n");
	of_property_read_u32_array(np, "vibeos,id-regs", idr, n);
	c->nid = n / 2;
	for (i = 0; i < c->nid; i++) {
		c->id_reg[i] = idr[2 * i];
		c->id_len[i] = idr[2 * i + 1];
		if (c->id_reg[i] > 0xffff || c->id_len[i] < 1 || c->id_len[i] > 4)
			return dev_err_probe(dev, -EINVAL, "vibeos,id-regs[%d]\n", i);
	}
	c->id_passes = 1;
	of_property_read_u32(np, "vibeos,id-passes", &c->id_passes);
	of_property_read_u32(np, "vibeos,id-pass-delay-us", &c->id_pass_delay_us);
	if (c->id_passes < 1 || c->id_passes > CAMID_MAX_PASSES || c->id_pass_delay_us > 200000)
		return dev_err_probe(dev, -EINVAL, "vibeos,id-passes / vibeos,id-pass-delay-us\n");

	n = of_property_count_u32_elems(np, "vibeos,otp-writes");
	if (n > 0) {
		if (n % 2 || n > 2 * CAMID_MAX_OTP)
			return dev_err_probe(dev, -EINVAL, "vibeos,otp-writes\n");
		of_property_read_u32_array(np, "vibeos,otp-writes", ov, n);
		c->notpw = n / 2;
		for (i = 0; i < c->notpw; i++) {
			c->otpw_reg[i] = ov[2 * i];
			c->otpw_val[i] = ov[2 * i + 1];
			if (c->otpw_reg[i] > 0xffff || c->otpw_val[i] > 0xff)
				return dev_err_probe(dev, -EINVAL, "vibeos,otp-writes[%d]\n", i);
		}
		n = of_property_count_u32_elems(np, "vibeos,otp-regs");
		if (n <= 0 || n % 2 || n > 2 * CAMID_MAX_OTP)
			return dev_err_probe(dev, -EINVAL, "vibeos,otp-regs\n");
		of_property_read_u32_array(np, "vibeos,otp-regs", ov, n);
		c->notpr = n / 2;
		for (i = 0; i < c->notpr; i++) {
			c->otpr_reg[i] = ov[2 * i];
			c->otpr_len[i] = ov[2 * i + 1];
			if (c->otpr_reg[i] > 0xffff || c->otpr_len[i] < 1 || c->otpr_len[i] > 4)
				return dev_err_probe(dev, -EINVAL, "vibeos,otp-regs[%d]\n", i);
		}
		of_property_read_u32(np, "vibeos,otp-wait-us", &c->otp_wait_us);
		if (c->otp_wait_us > 20000)
			return dev_err_probe(dev, -EINVAL, "vibeos,otp-wait-us\n");
	}

	ret = camid_parse_steps(c, "vibeos,power-on", "vibeos,power-on-delay-us", c->on, &c->non, true);
	if (ret)
		return ret;
	ret = camid_parse_steps(c, "vibeos,power-off", "vibeos,power-off-delay-us", c->off, &c->noff, false);
	if (ret)
		return ret;

	dev_info(dev, "%s: sensor @%#x on %s, clock at %lu Hz now (wants %u), reset line %s\n",
		 c->label, c->addr, dev_name(&c->adap->dev), clk_get_rate(c->mclk), c->mclk_hz,
		 gpiod_get_raw_value(c->reset) ? "high" : "low");
	for (i = 0; i < c->nsup; i++)
		dev_info(dev, "supply %s: %d uV (stock %u), enabled %d\n", c->sup_name[i],
			 regulator_get_voltage(c->sup[i]), c->sup_uv[i],
			 regulator_is_enabled(c->sup[i]));
	for (i = 0; i < c->non; i++)
		dev_info(dev, "power-on  %2d: %-18s then %u us\n", i, c->on[i].text, c->on[i].delay_us);
	for (i = 0; i < c->noff; i++)
		dev_info(dev, "power-off %2d: %-18s then %u us\n", i, c->off[i].text, c->off[i].delay_us);
	for (i = 0; i < c->nid; i++)
		dev_info(dev, "id read %2d: reg 0x%04x, %u byte(s), %u pass(es) %u us apart\n", i,
			 c->id_reg[i], c->id_len[i], c->id_passes, c->id_pass_delay_us);
	for (i = 0; i < c->notpw; i++)
		dev_info(dev, "otp write %d: reg 0x%04x = 0x%02x (only on 'otp')\n", i,
			 c->otpw_reg[i], c->otpw_val[i]);
	for (i = 0; i < c->notpr; i++)
		dev_info(dev, "otp read %d: reg 0x%04x, %u byte(s), %u us after the writes\n", i,
			 c->otpr_reg[i], c->otpr_len[i], c->otp_wait_us);
	platform_set_drvdata(pdev, c);
	return 0;
}

static void camid_remove(struct platform_device *pdev)
{
	struct camid *c = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&c->hold_off);
	mutex_lock(&c->lock);
	c->held = false;
	camid_power_off(c);
	mutex_unlock(&c->lock);
}

static const struct of_device_id camid_of_match[] = {
	{ .compatible = "vibeos,r0s-camid" },
	{ }
};
MODULE_DEVICE_TABLE(of, camid_of_match);

static struct platform_driver camid_driver = {
	.driver = {
		.name = "r0s-camid",
		.of_match_table = camid_of_match,
		.dev_groups = camid_groups,
	},
	.probe = camid_probe,
	.remove = camid_remove,
};
module_platform_driver(camid_driver);

MODULE_DESCRIPTION("Galaxy S22 camera sensor power-up and chip ID test");
MODULE_LICENSE("GPL");
