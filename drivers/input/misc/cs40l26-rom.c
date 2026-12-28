// SPDX-License-Identifier: GPL-2.0
/*
 * Cirrus Logic CS40L26 haptic driver, ROM effects only (no RAM firmware)
 *
 * The Galaxy S22 (r0s) motor driver. Samsung's driver (input_cs40l26_i2c,
 * cl_dsp, sec_vibrator_inputff) always loads RAM firmware first; this one
 * keeps the chip on its ROM firmware and plays one ROM wavetable effect per
 * force-feedback start, through the DSP mailbox. Every register and command
 * is the stock driver's (cs40l26.h, cs40l26.c): the probe-time writes it
 * makes before any effect (PLL open loop, no GPI-triggered effects, LRA
 * hi-z when idle), PREVENT/ALLOW_HIBERNATE around playback, a ROM index to
 * start and STOP_PLAYBACK to stop. Boost, gain and the LRA's calibration are
 * left as the chip's OTP has them; probe refuses a boost peak current above
 * what the stock driver programs.
 *
 * The chip hibernates and NAKs the first transfer while it wakes: every
 * access is retried, as the stock driver does.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define CS40L26_DEVID			0x0
#define CS40L26_REVID			0x4
#define CS40L26_REFCLK_INPUT		0x2c04
#define CS40L26_PLL_REFCLK_OPEN_LOOP	BIT(11)
#define CS40L26_BST_IPK_CTL		0x3808
#define CS40L26_TST_DAC_MSM_CONFIG	0x7404
#define CS40L26_SPK_DEFAULT_HIZ		BIT(28)
#define CS40L26_DSP_VIRTUAL1_MBOX_1	0x13020
#define CS40L26_A1_PM_CUR_STATE		0x02800370
#define CS40L26_A1_DSP_HALO_STATE	0x02800fa8
#define CS40L26_A1_EVENT_MAP_1		0x02806fc4
#define CS40L26_A1_EVENT_MAP_2		0x02806fc8
#define CS40L26_MAX_REG			CS40L26_A1_EVENT_MAP_2

#define CS40L26_DEVID_MASK		GENMASK(23, 0)
#define CS40L26_REVID_MASK		GENMASK(7, 0)
#define CS40L26_DSP_HALO_STATE_RUN	2
#define CS40L26_DSP_STATE_STANDBY	2
#define CS40L26_DSP_STATE_ACTIVE	3
#define CS40L26_EVENT_MAP_GPI_DISABLE	0x1ff
/* what the stock driver writes with no cirrus,bst-ipk in the DT: 4.5 A */
#define CS40L26_BST_IPK_STOCK		0x4a

#define CS40L26_MBOX_RESET		0x0
#define CS40L26_MBOX_PREVENT_HIBER	0x02000003
#define CS40L26_MBOX_ALLOW_HIBER	0x02000004
#define CS40L26_MBOX_STOP_PLAYBACK	0x05000000
#define CS40L26_ROM_INDEX_START		0x01800000
#define CS40L26_ROM_INDEX_END		0x01800026

#define CS40L26_RETRIES			100	/* CS40L26_DSP_TIMEOUT_COUNT */
#define CS40L26_RETRY_US		1000	/* CS40L26_DSP_TIMEOUT_US_MIN */
#define CS40L26_CONTROL_PORT_READY_US	6000

static unsigned int rom_index;
module_param(rom_index, uint, 0644);
MODULE_PARM_DESC(rom_index, "ROM effect played on a force-feedback start (0-38)");

static unsigned int retrigger_ms;
module_param(retrigger_ms, uint, 0644);
MODULE_PARM_DESC(retrigger_ms, "replay the ROM effect every N ms while an effect lasts (0: once)");

struct cs40l26_rom {
	struct device *dev;
	struct regmap *regmap;
	struct input_dev *input;
	struct work_struct play_work;
	struct delayed_work retrigger_work;
	struct mutex lock;		/* playing, the mailbox */
	bool want;
	bool playing;
};

static int cs40l26_read(struct cs40l26_rom *h, unsigned int reg, unsigned int *val)
{
	int ret, i;

	for (i = 0; i < CS40L26_RETRIES; i++) {
		ret = regmap_read(h->regmap, reg, val);
		if (!ret)
			return 0;
		usleep_range(CS40L26_RETRY_US, CS40L26_RETRY_US + 100);
	}

	dev_err(h->dev, "no answer reading 0x%x: %d\n", reg, ret);
	return ret;
}

static int cs40l26_write(struct cs40l26_rom *h, unsigned int reg, unsigned int val)
{
	int ret, i;

	for (i = 0; i < CS40L26_RETRIES; i++) {
		ret = regmap_write(h->regmap, reg, val);
		if (!ret)
			return 0;
		usleep_range(CS40L26_RETRY_US, CS40L26_RETRY_US + 100);
	}

	dev_err(h->dev, "no answer writing 0x%x: %d\n", reg, ret);
	return ret;
}

static int cs40l26_set_bits(struct cs40l26_rom *h, unsigned int reg, unsigned int bits)
{
	unsigned int val;
	int ret;

	ret = cs40l26_read(h, reg, &val);
	if (ret || (val & bits) == bits)
		return ret;

	return cs40l26_write(h, reg, val | bits);
}

/* A mailbox command, acknowledged by the DSP resetting the mailbox. */
static int cs40l26_mbox(struct cs40l26_rom *h, unsigned int cmd)
{
	unsigned int val = cmd;
	int ret, i;

	ret = cs40l26_write(h, CS40L26_DSP_VIRTUAL1_MBOX_1, cmd);
	if (ret)
		return ret;

	for (i = 0; i < CS40L26_RETRIES; i++) {
		ret = cs40l26_read(h, CS40L26_DSP_VIRTUAL1_MBOX_1, &val);
		if (ret)
			return ret;
		if (val == CS40L26_MBOX_RESET)
			return 0;
		usleep_range(CS40L26_RETRY_US, CS40L26_RETRY_US + 100);
	}

	dev_err(h->dev, "mailbox 0x%08x not acknowledged (0x%08x)\n", cmd, val);
	return -ETIMEDOUT;
}

static int cs40l26_start(struct cs40l26_rom *h)
{
	unsigned int index = min_t(unsigned int, rom_index,
				    CS40L26_ROM_INDEX_END - CS40L26_ROM_INDEX_START);
	unsigned int state;
	int ret;

	if (!h->playing) {
		ret = cs40l26_mbox(h, CS40L26_MBOX_PREVENT_HIBER);
		if (ret)
			return ret;

		ret = cs40l26_read(h, CS40L26_A1_PM_CUR_STATE, &state);
		if (ret)
			return ret;
		if (state != CS40L26_DSP_STATE_STANDBY && state != CS40L26_DSP_STATE_ACTIVE) {
			dev_err(h->dev, "DSP in state %u after waking it\n", state);
			cs40l26_write(h, CS40L26_DSP_VIRTUAL1_MBOX_1, CS40L26_MBOX_ALLOW_HIBER);
			return -EIO;
		}
		h->playing = true;
	}

	return cs40l26_mbox(h, CS40L26_ROM_INDEX_START + index);
}

static void cs40l26_stop(struct cs40l26_rom *h)
{
	if (!h->playing)
		return;

	cs40l26_mbox(h, CS40L26_MBOX_STOP_PLAYBACK);
	/* as the stock driver: written, not waited for */
	cs40l26_write(h, CS40L26_DSP_VIRTUAL1_MBOX_1, CS40L26_MBOX_ALLOW_HIBER);
	h->playing = false;
}

static void cs40l26_play_work(struct work_struct *work)
{
	struct cs40l26_rom *h = container_of(work, struct cs40l26_rom, play_work);

	mutex_lock(&h->lock);
	if (h->want) {
		if (!cs40l26_start(h) && retrigger_ms)
			mod_delayed_work(system_wq, &h->retrigger_work,
					 msecs_to_jiffies(retrigger_ms));
	} else {
		cancel_delayed_work(&h->retrigger_work);
		cs40l26_stop(h);
	}
	mutex_unlock(&h->lock);
}

static void cs40l26_retrigger_work(struct work_struct *work)
{
	struct cs40l26_rom *h = container_of(to_delayed_work(work),
					     struct cs40l26_rom, retrigger_work);

	mutex_lock(&h->lock);
	if (h->want && h->playing && retrigger_ms &&
	    !cs40l26_mbox(h, CS40L26_ROM_INDEX_START +
			  min_t(unsigned int, rom_index,
				CS40L26_ROM_INDEX_END - CS40L26_ROM_INDEX_START)))
		mod_delayed_work(system_wq, &h->retrigger_work,
				 msecs_to_jiffies(retrigger_ms));
	mutex_unlock(&h->lock);
}

/* ff-memless: called from a timer, with the effect's magnitude or 0 */
static int cs40l26_ff_play(struct input_dev *input, void *data, struct ff_effect *effect)
{
	struct cs40l26_rom *h = input_get_drvdata(input);

	h->want = effect->u.rumble.strong_magnitude || effect->u.rumble.weak_magnitude;
	schedule_work(&h->play_work);
	return 0;
}

static void cs40l26_close(struct input_dev *input)
{
	struct cs40l26_rom *h = input_get_drvdata(input);

	h->want = false;
	cancel_work_sync(&h->play_work);
	cancel_delayed_work_sync(&h->retrigger_work);
	mutex_lock(&h->lock);
	cs40l26_stop(h);
	mutex_unlock(&h->lock);
}

static const struct regmap_config cs40l26_regmap = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
	.val_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = CS40L26_MAX_REG,
	.cache_type = REGCACHE_NONE,
};

static int cs40l26_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gpio_desc *reset;
	struct cs40l26_rom *h;
	unsigned int devid, revid, val;
	int ret;

	h = devm_kzalloc(dev, sizeof(*h), GFP_KERNEL);
	if (!h)
		return -ENOMEM;
	h->dev = dev;
	mutex_init(&h->lock);
	INIT_WORK(&h->play_work, cs40l26_play_work);
	INIT_DELAYED_WORK(&h->retrigger_work, cs40l26_retrigger_work);

	h->regmap = devm_regmap_init_i2c(client, &cs40l26_regmap);
	if (IS_ERR(h->regmap))
		return PTR_ERR(h->regmap);

	/* Out of reset, where the stock probe leaves it; no pulse. */
	reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "reset gpio\n");
	usleep_range(CS40L26_CONTROL_PORT_READY_US, CS40L26_CONTROL_PORT_READY_US + 100);

	ret = cs40l26_read(h, CS40L26_DEVID, &devid);
	if (ret)
		return dev_err_probe(dev, ret, "no answer\n");
	ret = cs40l26_read(h, CS40L26_REVID, &revid);
	if (ret)
		return ret;
	devid &= CS40L26_DEVID_MASK;
	revid &= CS40L26_REVID_MASK;
	switch (devid) {
	case 0x40a260: case 0x40a26b: case 0x40a270: case 0x40a27b:
		break;
	default:
		return dev_err_probe(dev, -ENODEV, "device id 0x%06x\n", devid);
	}

	ret = cs40l26_read(h, CS40L26_BST_IPK_CTL, &val);
	if (ret)
		return ret;
	if (val > CS40L26_BST_IPK_STOCK)
		return dev_err_probe(dev, -EINVAL,
				     "boost peak current 0x%x above stock's 0x%x\n",
				     val, CS40L26_BST_IPK_STOCK);

	ret = cs40l26_read(h, CS40L26_A1_DSP_HALO_STATE, &val);
	if (ret)
		return ret;
	if (val != CS40L26_DSP_HALO_STATE_RUN)
		return dev_err_probe(dev, -ENODEV, "ROM firmware not running (HALO state %u)\n", val);

	/* the stock probe's writes before any effect */
	ret = cs40l26_set_bits(h, CS40L26_REFCLK_INPUT, CS40L26_PLL_REFCLK_OPEN_LOOP);
	if (!ret)
		ret = cs40l26_write(h, CS40L26_A1_EVENT_MAP_1, CS40L26_EVENT_MAP_GPI_DISABLE);
	if (!ret)
		ret = cs40l26_write(h, CS40L26_A1_EVENT_MAP_2, CS40L26_EVENT_MAP_GPI_DISABLE);
	if (!ret)
		ret = cs40l26_set_bits(h, CS40L26_TST_DAC_MSM_CONFIG, CS40L26_SPK_DEFAULT_HIZ);
	if (ret)
		return ret;

	h->input = devm_input_allocate_device(dev);
	if (!h->input)
		return -ENOMEM;
	h->input->name = "cs40l26 haptics";
	h->input->id.bustype = BUS_I2C;
	h->input->dev.parent = dev;
	h->input->close = cs40l26_close;
	input_set_drvdata(h->input, h);
	input_set_capability(h->input, EV_FF, FF_RUMBLE);
	input_set_capability(h->input, EV_FF, FF_PERIODIC);
	input_set_capability(h->input, EV_FF, FF_SINE);

	ret = input_ff_create_memless(h->input, NULL, cs40l26_ff_play);
	if (ret)
		return ret;

	ret = input_register_device(h->input);
	if (ret)
		return ret;

	i2c_set_clientdata(client, h);
	dev_info(dev, "CS40L26 0x%06x rev 0x%02x, ROM effects only\n", devid, revid);
	return 0;
}

static void cs40l26_remove(struct i2c_client *client)
{
	struct cs40l26_rom *h = i2c_get_clientdata(client);

	h->want = false;
	cancel_work_sync(&h->play_work);
	cancel_delayed_work_sync(&h->retrigger_work);
	mutex_lock(&h->lock);
	cs40l26_stop(h);
	mutex_unlock(&h->lock);
}

static const struct i2c_device_id cs40l26_id[] = {
	{ "cs40l26a" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, cs40l26_id);

static const struct of_device_id cs40l26_of_match[] = {
	{ .compatible = "cirrus,cs40l26a" },
	{ }
};
MODULE_DEVICE_TABLE(of, cs40l26_of_match);

static struct i2c_driver cs40l26_driver = {
	.driver = {
		.name = "cs40l26-rom",
		.of_match_table = cs40l26_of_match,
	},
	.probe = cs40l26_probe,
	.remove = cs40l26_remove,
	.id_table = cs40l26_id,
};
module_i2c_driver(cs40l26_driver);

MODULE_DESCRIPTION("Cirrus Logic CS40L26 haptics, ROM effects only");
MODULE_LICENSE("GPL");
