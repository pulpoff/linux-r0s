// SPDX-License-Identifier: GPL-2.0-only
/*
 * STMicroelectronics FTS touchscreen on SPI (FTS2BA61Y and similar), as
 * used in the Samsung Galaxy S22 Ultra.
 *
 * Protocol from Samsung's stm_ts driver: writes are prefixed with 0xc0
 * except for a few raw commands, events are 16 bytes read with 0x87
 * (one dummy byte after the command), byte 7 counts the events left.
 *
 * Ear detection: the controller senses a head close to the top of the
 * panel (stock DT "support_ear_detect_mode" on r0s). Stock turns it on with
 * command 0x41 and the mode (stm_fn.c stm_ts_ear_detect_enable(): 0 off,
 * 1 mutual, 2 self, 3 mutual + self) and reports it as a vendor-info status
 * event, id 0x6a, the state in its byte 2 (stm_core.c stm_ts_status_event()).
 * Here it is an IIO proximity channel for iio-sensor-proxy: reading
 * in_proximity_raw turns ear detection on, and it goes off again when
 * nobody has read it for FTS_ED_IDLE_MS.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/workqueue.h>

#define FTS_CMD_SENSE_ON		0x10
#define FTS_CMD_READ_EVENT		0x87
#define FTS_CMD_CLEAR_ALL_EVENT		0x62
#define FTS_CMD_REG_W			0xfa
#define FTS_CMD_EAR_DETECT		0x41	/* stock STM_TS_CMD_SET_EAR_DETECT */
#define FTS_WRITE_PREFIX		0xc0

#define FTS_EVENT_SIZE			16
#define FTS_MAX_EVENTS			32
#define FTS_MAX_FINGERS			10
#define FTS_COORD_MAX			4096

#define FTS_EID(b)			((b) & 0x3)
#define FTS_EID_COORDINATE		0
#define FTS_EID_STATUS			1
#define FTS_TID(b)			(((b) >> 2) & 0xf)
#define FTS_ACTION(b)			(((b) >> 6) & 0x3)
#define FTS_ACTION_PRESS		1
#define FTS_ACTION_MOVE			2
#define FTS_ACTION_RELEASE		3
#define FTS_LEFT_EVENTS(b)		((b) & 0x1f)
#define FTS_STYPE(b)			(((b) >> 2) & 0xf)

/* status event (eid 1), type vendor info (7), id 0x6a: ear detection */
#define FTS_STYPE_VENDORINFO		7
#define FTS_VENDOR_EAR_DETECT		0x6a

#define FTS_ED_OFF			0
#define FTS_ED_IDLE_MS			3000

/* status event (eid 1), type info (2), id ready (0) */
#define FTS_EVENT_READY			0x09
#define FTS_INFO_READY			0x00
#define FTS_EVENT_ERROR			0xf3

struct fts_spi {
	struct spi_device *spi;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct regulator_bulk_data supplies[2];
	unsigned int errors;
	struct mutex lock;		/* commands vs. the event reads, the ear state */
	struct delayed_work ed_off;
	bool ed_on;
	bool near;
	int ed_raw;			/* last ear-detect byte since it went on, -1 none */
	unsigned int ed_events;
	u8 tx[4 + FTS_EVENT_SIZE * FTS_MAX_EVENTS] ____cacheline_aligned;
	u8 rx[4 + FTS_EVENT_SIZE * FTS_MAX_EVENTS];
	u8 ev[FTS_EVENT_SIZE * FTS_MAX_EVENTS];	/* this interrupt's events */
};

/* 1 mutual, 2 self, 3 mutual + self (LineageOS's ProToS HAL: 3 with the screen on) */
static unsigned int ed_mode = 3;
module_param(ed_mode, uint, 0644);
MODULE_PARM_DESC(ed_mode, "ear detection mode: 1 mutual, 2 self, 3 both");

/*
 * LineageOS (s5e9925 kernel 3b832e024fbf, "Fix inverted proximity sensor
 * states") found byte 2 to be 0 with a head at the panel on these
 * controllers, the opposite of sec_input's PROX_EVENT_TYPE_NP_FAR (0).
 * 0: near when the byte is 0 (LineageOS); 1: near when it is not 0.
 */
static unsigned int ed_polarity;
module_param(ed_polarity, uint, 0644);
MODULE_PARM_DESC(ed_polarity, "0: byte 0 is near (LineageOS), 1: non-zero is near");

static bool ed_log;
module_param(ed_log, bool, 0644);
MODULE_PARM_DESC(ed_log, "log every status event");

static int fts_spi_write(struct fts_spi *ts, bool prefix, const u8 *data,
			 size_t len)
{
	u8 buf[8];
	size_t n = 0;

	if (len + 1 > sizeof(buf))
		return -EINVAL;
	if (prefix)
		buf[n++] = FTS_WRITE_PREFIX;
	memcpy(buf + n, data, len);

	return spi_write(ts->spi, buf, n + len);
}

/* Read @count events into ts->rx + 2 (command byte, dummy byte, data) */
static int fts_spi_read_events(struct fts_spi *ts, unsigned int count)
{
	struct spi_transfer xfer = {
		.tx_buf = ts->tx,
		.rx_buf = ts->rx,
		.len = 2 + count * FTS_EVENT_SIZE,
	};

	memset(ts->tx, 0, xfer.len);
	ts->tx[0] = FTS_CMD_READ_EVENT;

	return spi_sync_transfer(ts->spi, &xfer, 1);
}

/* *released: slots lifted earlier in this batch of events */
static void fts_spi_report(struct fts_spi *ts, const u8 *ev, unsigned long *released)
{
	unsigned int tid = FTS_TID(ev[0]);
	unsigned int action = FTS_ACTION(ev[0]);
	unsigned int x, y;

	if (tid >= FTS_MAX_FINGERS)
		return;

	x = (ev[1] << 4) | (ev[3] >> 4);
	y = (ev[2] << 4) | (ev[3] & 0xf);

	if (action != FTS_ACTION_RELEASE && test_bit(tid, released)) {
		/* lifted and touched again in one batch: end the frame so the lift is seen */
		input_mt_sync_frame(ts->input);
		input_sync(ts->input);
		*released = 0;
	}
	input_mt_slot(ts->input, tid);
	if (action == FTS_ACTION_RELEASE) {
		input_mt_report_slot_inactive(ts->input);
		__set_bit(tid, released);
		return;
	}

	input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
	touchscreen_report_pos(ts->input, &ts->prop, x, y, true);
	input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, ev[4]);
	input_report_abs(ts->input, ABS_MT_TOUCH_MINOR, ev[5]);
	input_report_abs(ts->input, ABS_MT_PRESSURE, (ev[6] & 0x3f) ?: 1);
}

static void fts_spi_release_all(struct fts_spi *ts)
{
	unsigned int i;

	for (i = 0; i < FTS_MAX_FINGERS; i++) {
		input_mt_slot(ts->input, i);
		input_mt_report_slot_inactive(ts->input);
	}
}

static void fts_spi_status(struct fts_spi *ts, const u8 *ev)
{
	if (ed_log && FTS_STYPE(ev[0]))
		dev_info_ratelimited(&ts->spi->dev, "status %*ph\n", 8, ev);

	if (FTS_STYPE(ev[0]) != FTS_STYPE_VENDORINFO || ev[1] != FTS_VENDOR_EAR_DETECT)
		return;
	if (!ts->ed_on)
		return;		/* as stock: ignored while ear detection is off */

	ts->ed_raw = ev[2];
	ts->ed_events++;
	ts->near = ed_polarity ? ev[2] != 0 : ev[2] == 0;
}

/* ear detection on or off; ts->lock held */
static int fts_spi_ed_set(struct fts_spi *ts, bool on)
{
	u8 cmd[2] = { FTS_CMD_EAR_DETECT, FTS_ED_OFF };
	int ret;

	if (ts->ed_on == on)
		return 0;
	if (on) {
		if (ed_mode < 1 || ed_mode > 3)
			return -EINVAL;
		cmd[1] = ed_mode;
	}

	ret = fts_spi_write(ts, true, cmd, sizeof(cmd));
	if (ret) {
		dev_err(&ts->spi->dev, "ear detection %s: %d\n", on ? "on" : "off", ret);
		return ret;
	}
	ts->ed_on = on;
	ts->near = false;
	ts->ed_raw = -1;
	dev_dbg(&ts->spi->dev, "ear detection %s (mode %u)\n", on ? "on" : "off", cmd[1]);

	return 0;
}

static void fts_spi_ed_off_work(struct work_struct *work)
{
	struct fts_spi *ts = container_of(work, struct fts_spi, ed_off.work);

	mutex_lock(&ts->lock);
	fts_spi_ed_set(ts, false);
	mutex_unlock(&ts->lock);
}

static irqreturn_t fts_spi_irq(int irq, void *data)
{
	static const u8 clear_all[] = { FTS_CMD_CLEAR_ALL_EVENT };
	struct fts_spi *ts = data;
	unsigned long released = 0;
	unsigned int left, i;
	const u8 *ev;

	mutex_lock(&ts->lock);

	/*
	 * Each read pops events off the controller's FIFO: the first event, then exactly
	 * the number it says are left (as Samsung's stm_ts_get_event()). Asking for more
	 * returns all-zero events, which look like finger 0 pressed at (0, 0).
	 */
	if (fts_spi_read_events(ts, 1))
		goto err;
	ts->errors = 0;
	ev = ts->rx + 2;
	if (!ev[0])
		goto out;			/* FIFO empty */
	memcpy(ts->ev, ev, FTS_EVENT_SIZE);

	left = FTS_LEFT_EVENTS(ev[7]);
	if (left > FTS_MAX_EVENTS - 1) {
		dev_warn_ratelimited(&ts->spi->dev, "event FIFO overflow\n");
		fts_spi_write(ts, false, clear_all, sizeof(clear_all));
		fts_spi_release_all(ts);
		goto sync;
	}
	if (left) {
		if (fts_spi_read_events(ts, left))
			goto err;
		memcpy(ts->ev + FTS_EVENT_SIZE, ts->rx + 2, left * FTS_EVENT_SIZE);
	}

	for (i = 0; i <= left; i++) {
		ev = ts->ev + i * FTS_EVENT_SIZE;
		if (!ev[0])
			continue;
		if (FTS_EID(ev[0]) == FTS_EID_COORDINATE)
			fts_spi_report(ts, ev, &released);
		else if (FTS_EID(ev[0]) == FTS_EID_STATUS)
			fts_spi_status(ts, ev);
	}
sync:

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
out:
	mutex_unlock(&ts->lock);

	return IRQ_HANDLED;

err:
	/* a level interrupt that can't be serviced would storm: give up */
	if (++ts->errors >= 20) {
		dev_err(&ts->spi->dev, "too many SPI errors, touch disabled\n");
		disable_irq_nosync(irq);
	}
	goto out;
}

static int fts_spi_wait_ready(struct fts_spi *ts)
{
	const u8 *ev = ts->rx + 2;
	int i, ret;

	for (i = 0; i < 50; i++) {
		ret = fts_spi_read_events(ts, 1);
		if (ret)
			return ret;
		if ((ev[0] & 0x3f) == FTS_EVENT_READY && ev[1] == FTS_INFO_READY)
			return 0;
		if (ev[0] == FTS_EVENT_ERROR)
			dev_warn(&ts->spi->dev, "error event %*ph\n", 8, ev);
		msleep(10);
	}

	dev_warn(&ts->spi->dev, "no ready event, last %*ph\n", 8, ev);
	return -ETIMEDOUT;
}

static int fts_spi_start(struct fts_spi *ts)
{
	static const u8 reset[] = { FTS_CMD_REG_W, 0x20, 0x00, 0x00, 0x24, 0x81 };
	static const u8 sense_on[] = { FTS_CMD_SENSE_ON };
	int ret;

	ret = fts_spi_write(ts, false, reset, sizeof(reset));
	if (ret)
		return ret;
	msleep(30);

	ret = fts_spi_wait_ready(ts);
	if (ret == -ETIMEDOUT)
		ret = 0;	/* some firmware stays quiet; try anyway */
	if (ret)
		return ret;

	return fts_spi_write(ts, true, sense_on, sizeof(sense_on));
}

static int fts_spi_prox_read_raw(struct iio_dev *indio_dev,
				  struct iio_chan_spec const *chan,
				  int *val, int *val2, long mask)
{
	struct fts_spi *ts = *(struct fts_spi **)iio_priv(indio_dev);
	int ret;

	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	mutex_lock(&ts->lock);
	ret = fts_spi_ed_set(ts, true);
	*val = ts->near;
	mutex_unlock(&ts->lock);
	if (ret)
		return ret;

	mod_delayed_work(system_wq, &ts->ed_off, msecs_to_jiffies(FTS_ED_IDLE_MS));

	return IIO_VAL_INT;
}

static ssize_t fts_spi_ear_show(struct device *dev, struct device_attribute *attr,
				char *buf)
{
	struct fts_spi *ts = *(struct fts_spi **)iio_priv(dev_to_iio_dev(dev));
	ssize_t n;

	mutex_lock(&ts->lock);
	n = sysfs_emit(buf, "on %d raw %d events %u near %d\n", ts->ed_on,
		       ts->ed_raw, ts->ed_events, ts->near);
	mutex_unlock(&ts->lock);

	return n;
}
static IIO_DEVICE_ATTR(ear_detect, 0444, fts_spi_ear_show, NULL, 0);

static struct attribute *fts_spi_prox_attrs[] = {
	&iio_dev_attr_ear_detect.dev_attr.attr,
	NULL
};

static const struct attribute_group fts_spi_prox_group = {
	.attrs = fts_spi_prox_attrs,
};

static const struct iio_info fts_spi_prox_info = {
	.read_raw = fts_spi_prox_read_raw,
	.attrs = &fts_spi_prox_group,
};

static const struct iio_chan_spec fts_spi_prox_channel = {
	.type = IIO_PROXIMITY,
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
};

/* after the IIO device is gone: no reads left to re-arm the work */
static void fts_spi_ed_stop(void *data)
{
	struct fts_spi *ts = data;

	cancel_delayed_work_sync(&ts->ed_off);
	mutex_lock(&ts->lock);
	fts_spi_ed_set(ts, false);
	mutex_unlock(&ts->lock);
}

static int fts_spi_prox_init(struct fts_spi *ts)
{
	struct device *dev = &ts->spi->dev;
	struct iio_dev *indio_dev;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(ts));
	if (!indio_dev)
		return -ENOMEM;
	*(struct fts_spi **)iio_priv(indio_dev) = ts;
	indio_dev->name = "stm-fts-prox";
	indio_dev->info = &fts_spi_prox_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = &fts_spi_prox_channel;
	indio_dev->num_channels = 1;

	ret = devm_add_action_or_reset(dev, fts_spi_ed_stop, ts);
	if (ret)
		return ret;

	return devm_iio_device_register(dev, indio_dev);
}

static void fts_spi_power_off(void *data)
{
	struct fts_spi *ts = data;

	regulator_bulk_disable(ARRAY_SIZE(ts->supplies), ts->supplies);
}

static int fts_spi_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct fts_spi *ts;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->spi = spi;
	ts->ed_raw = -1;
	mutex_init(&ts->lock);
	INIT_DELAYED_WORK(&ts->ed_off, fts_spi_ed_off_work);
	spi_set_drvdata(spi, ts);

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	ts->supplies[0].supply = "vdd";
	ts->supplies[1].supply = "avdd";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ts->supplies),
				      ts->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");
	ret = regulator_bulk_enable(ARRAY_SIZE(ts->supplies), ts->supplies);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, fts_spi_power_off, ts);
	if (ret)
		return ret;
	msleep(20);

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;
	ts->input->name = "STM FTS touchscreen";
	ts->input->id.bustype = BUS_SPI;

	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, FTS_COORD_MAX - 1, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, FTS_COORD_MAX - 1, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_PRESSURE, 0, 63, 0, 0);
	touchscreen_parse_properties(ts->input, true, &ts->prop);

	/* the firmware reports changes only (a resting finger sends nothing), and every lift */
	ret = input_mt_init_slots(ts->input, FTS_MAX_FINGERS, INPUT_MT_DIRECT);
	if (ret)
		return ret;

	ret = input_register_device(ts->input);
	if (ret)
		return ret;

	ret = fts_spi_start(ts);
	if (ret)
		return dev_err_probe(dev, ret, "failed to start\n");

	ret = devm_request_threaded_irq(dev, spi->irq, NULL, fts_spi_irq,
					IRQF_ONESHOT, "stm-fts-spi", ts);
	if (ret)
		return ret;

	/* touch works without it */
	ret = fts_spi_prox_init(ts);
	if (ret)
		dev_warn(dev, "no ear-detect proximity: %d\n", ret);

	return 0;
}

static const struct of_device_id fts_spi_of_match[] = {
	{ .compatible = "st,fts2ba61y" },
	{ }
};
MODULE_DEVICE_TABLE(of, fts_spi_of_match);

static const struct spi_device_id fts_spi_ids[] = {
	{ "fts2ba61y" },
	{ }
};
MODULE_DEVICE_TABLE(spi, fts_spi_ids);

static struct spi_driver fts_spi_driver = {
	.driver = {
		.name = "stm-fts-spi",
		.of_match_table = fts_spi_of_match,
	},
	.probe = fts_spi_probe,
	.id_table = fts_spi_ids,
};
module_spi_driver(fts_spi_driver);

MODULE_DESCRIPTION("STMicroelectronics FTS SPI touchscreen");
MODULE_LICENSE("GPL");
