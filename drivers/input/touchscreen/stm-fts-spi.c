// SPDX-License-Identifier: GPL-2.0-only
/*
 * STMicroelectronics FTS touchscreen on SPI (FTS2BA61Y and similar), as
 * used in the Samsung Galaxy S22 Ultra.
 *
 * Protocol from Samsung's stm_ts driver: writes are prefixed with 0xc0
 * except for a few raw commands, events are 16 bytes read with 0x87
 * (one dummy byte after the command), byte 7 counts the events left.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>

#define FTS_CMD_SENSE_ON		0x10
#define FTS_CMD_READ_EVENT		0x87
#define FTS_CMD_CLEAR_ALL_EVENT		0x62
#define FTS_CMD_REG_W			0xfa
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
	u8 tx[4 + FTS_EVENT_SIZE * FTS_MAX_EVENTS] ____cacheline_aligned;
	u8 rx[4 + FTS_EVENT_SIZE * FTS_MAX_EVENTS];
	u8 ev[FTS_EVENT_SIZE * FTS_MAX_EVENTS];	/* this interrupt's events */
};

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

static irqreturn_t fts_spi_irq(int irq, void *data)
{
	static const u8 clear_all[] = { FTS_CMD_CLEAR_ALL_EVENT };
	struct fts_spi *ts = data;
	unsigned long released = 0;
	unsigned int left, i;
	const u8 *ev;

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
		return IRQ_HANDLED;		/* FIFO empty */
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
		if (ev[0] && FTS_EID(ev[0]) == FTS_EID_COORDINATE)
			fts_spi_report(ts, ev, &released);
	}
sync:

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	return IRQ_HANDLED;

err:
	/* a level interrupt that can't be serviced would storm: give up */
	if (++ts->errors >= 20) {
		dev_err(&ts->spi->dev, "too many SPI errors, touch disabled\n");
		disable_irq_nosync(irq);
	}
	return IRQ_HANDLED;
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

static int fts_spi_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct fts_spi *ts;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->spi = spi;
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
		goto err_off;

	ret = input_register_device(ts->input);
	if (ret)
		goto err_off;

	ret = fts_spi_start(ts);
	if (ret) {
		dev_err(dev, "failed to start: %d\n", ret);
		goto err_off;
	}

	ret = devm_request_threaded_irq(dev, spi->irq, NULL, fts_spi_irq,
					IRQF_ONESHOT, "stm-fts-spi", ts);
	if (ret)
		goto err_off;

	return 0;

err_off:
	regulator_bulk_disable(ARRAY_SIZE(ts->supplies), ts->supplies);
	return ret;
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
