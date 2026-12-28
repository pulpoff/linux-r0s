// SPDX-License-Identifier: GPL-2.0
/*
 * Cirrus Logic CS40L26 haptic driver, with the chip's RAM firmware
 *
 * The Galaxy S22 (r0s) motor driver. It boots the CS40L26's HALO DSP with
 * the firmware the phone ships (cs40l26.wmfw and its coefficient files),
 * loaded with mainline cs_dsp, and plays force feedback through the
 * firmware's buzz generator, so a rumble of any length and strength works as
 * on other phones. Without the firmware it stays on the ROM firmware and
 * plays a ROM wavetable effect, as cs40l26-rom does.
 *
 * Every register, firmware control and mailbox command, and their order, is
 * Samsung's driver's (input_cs40l26_i2c: cs40l26.c, cs40l26.h,
 * cs40l26-tables.c; firmware boot in cs40l26_fw_swap/_fw_upload/
 * _dsp_pre_config/_dsp_config, playback in cs40l26_buzzgen_set and
 * cs40l26_vibe_start/stop_worker), for the r0s device tree: boost voltage,
 * boost peak current and gains are the values that driver programs on this
 * phone, never more. Differences: no interrupt (the mailbox queue and the
 * error flags are polled before each effect; an error mutes the motor until
 * the next boot instead of being released), configuration is finished
 * before the DSP may hibernate, and no LE estimate or calibration runs (the
 * default tunings stock uses until Samsung's service has stored values).
 *
 * The chip hibernates and NAKs the first transfer while it wakes: every
 * access of this driver is retried, as the stock driver does.
 */

#include <linux/bitmap.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/firmware/cirrus/cs_dsp.h>
#include <linux/firmware/cirrus/wmfw.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

/* registers (stock cs40l26.h) */
#define CS40L26_DEVID			0x0
#define CS40L26_REVID			0x4
#define CS40L26_BLOCK_ENABLES2		0x201c
#define CS40L26_PWRMGT_CTL		0x2900
#define CS40L26_MEM_RDY			BIT(1)
#define CS40L26_REFCLK_INPUT		0x2c04
#define CS40L26_PLL_REFCLK_OPEN_LOOP	BIT(11)
#define CS40L26_PLL_REFCLK_DETECT_0	0x2c28
#define CS40L26_VBST_CTL_1		0x3800
#define CS40L26_VBST_CTL_2		0x3804
#define CS40L26_BST_CTL_LIM_EN		BIT(2)
#define CS40L26_BST_IPK_CTL		0x3808
#define CS40L26_DSP1RX1_INPUT		0x4c40
#define CS40L26_DSP1RX5_INPUT		0x4c50
#define CS40L26_NGATE1_INPUT		0x4c60
#define CS40L26_TST_DAC_MSM_CONFIG	0x7404
#define CS40L26_SPK_DEFAULT_HIZ		BIT(28)
#define CS40L26_IRQ1_EINT_1		0x10010
#define CS40L26_IRQ1_MASK_1		0x10110
#define CS40L26_MIXER_NGATE_CH1_CFG	0x12004
#define CS40L26_DSP_MBOX_1		0x13000	/* stock cs40l26.h:314-321: DSP_MBOX_1-8 */
#define CS40L26_DSP_MBOX_END		0x13020
#define CS40L26_DSP_VIRTUAL1_MBOX_1	0x13020
#define CS40L26_A1_PM_TIMEOUT_TICKS	0x02800368
#define CS40L26_XM_FW_ID		0x0280000c	/* stock CL_DSP_HALO_XM_FW_ID_REG */
#define CS40L26_XM_FW_REV		0x02800010	/* + CL_DSP_HALO_ALGO_REV_OFFSET, cl_dsp.c:763 */
#define CS40L26_A1_PM_CUR_STATE		0x02800370
#define CS40L26_A1_PM_STATE_LOCKS	0x02800380
#define CS40L26_DSP_LOCK3		BIT(1)
#define CS40L26_A1_ROM_PSEQ_END		0x028003e8
#define CS40L26_A1_DSP_REQ_ACTIVE	0x02800c08
#define CS40L26_A1_DSP_HALO_STATE	0x02800fa8
#define CS40L26_A1_EVENT_MAP_1		0x02806fc4
#define CS40L26_A1_EVENT_MAP_2		0x02806fc8
#define CS40L26_DSP1_CCM_CORE_CONTROL	0x02bc1000
#define CS40L26_CCM_CORE_KILL		0x80
#define CS40L26_CCM_CORE_START		0x281
#define CS40L26_MAX_REG			0x03ffffff

/* DSP memory (stock cl_dsp.h; the same map as mainline's CS40L50) */
#define CS40L26_DSP_CORE_BASE		0x02b80000
#define CS40L26_DSP_SYS_INFO		0x025e0000
#define CS40L26_DSP_XM_PACKED		0x02000000
#define CS40L26_DSP_XM_UNPACKED24	0x02800000
#define CS40L26_DSP_XM_UNPACKED24_END	0x02808000	/* stock cs40l26.h:421 XMEM_UNPACKED24_8191 + 4 */
#define CS40L26_DSP_YM_PACKED		0x02c00000
#define CS40L26_DSP_YM_UNPACKED24	0x03400000
#define CS40L26_DSP_PM_PACKED		0x03800000

#define CS40L26_DEVID_MASK		GENMASK(23, 0)
#define CS40L26_REVID_MASK		GENMASK(7, 0)
#define CS40L26_DEVID_A			0x40a260
#define CS40L26_DEVID_L27_A		0x40a270
#define CS40L26_DSP_HALO_STATE_RUN	2
#define CS40L26_DSP_STATE_SHUTDOWN	1
#define CS40L26_DSP_STATE_STANDBY	2
#define CS40L26_DSP_STATE_ACTIVE	3
#define CS40L26_EVENT_MAP_GPI_DISABLE	0x1ff
#define CS40L26_PM_TICKS_MS_DIV		32

/* the r0s values the stock driver programs (no cirrus,bst-* in its DT) */
#define CS40L26_BST_IPK_STOCK		0x4a	/* 4.5 A */
#define CS40L26_VBST_STOCK		0xaa	/* 11.0 V: (11000 - 2550) / 50 + 1 */
#define CS40L26_STDBY_TICKS		(100 * CS40L26_PM_TICKS_MS_DIV)
#define CS40L26_ACTIVE_TICKS		(250 * CS40L26_PM_TICKS_MS_DIV)

/* IRQ1 bits (stock enum cs40l26_irq1) */
#define CS40L26_IRQ1_ERRORS		(BIT(20) | BIT(21) | BIT(22) | BIT(26) | BIT(27))
#define CS40L26_IRQ1_UNMASK_ERRORS	0x8c700000	/* AMP, TEMP, BST_SHORT/DCM_UVP/OVP, VIRT2_MBOX */
#define CS40L26_IRQ1_WKSRC_MASK		GENMASK(14, 8)	/* ANY, GPIO1-4, SPI, I2C */
#define CS40L26_IRQ1_WKSRC_GPIO2_4	GENMASK(12, 10)
#define CS40L26_IRQ1_WKSRC_SPI		BIT(13)
#define CS40L26_IRQ1_GPIO_MASK		0xff
#define CS40L26_IRQ1_GPIO2_4		0xfc
#define CS40L26_IRQ1_BST_IPK_FLAG	BIT(23)

/* mailbox commands */
#define CS40L26_MBOX_RESET		0x0
#define CS40L26_MBOX_PREVENT_HIBER	0x02000003
#define CS40L26_MBOX_ALLOW_HIBER	0x02000004
#define CS40L26_MBOX_STOP_PLAYBACK	0x05000000
#define CS40L26_MBOX_PANIC		0x0c000000	/* in the queue, GENMASK(28, 24) */
#define CS40L26_ROM_INDEX_START		0x01800000
#define CS40L26_ROM_INDEX_END		0x01800026
#define CS40L26_BUZZGEN_INDEX_START	0x01800080
#define CS40L26_BUZZGEN_SLOT		1	/* stock uses 1-5; 0 is the OTP buzz */
#define CS40L26_BUZZ_HZ_MIN		100	/* stock: periods of 4..10 ms (cs40l26_sine_upload) */
#define CS40L26_BUZZ_HZ_MAX		250
#define CS40L26_BUZZ_HZ_DEFAULT		166	/* 6 ms, if the OTP's is out of that range */

/* firmware (stock cs40l26.h) */
#define CS40L26_FW_ID			0x1800d4
#define CS40L26_FW_BRANCH		0x07
#define CS40L26_FW_MIN_REV		0x07021c
#define CS40L26_FW_MAINT_BRANCH		0x27
#define CS40L26_FW_MAINT_MIN_REV	0x270216
#define CS40L26_PM_ALGO_ID		0x1f206
#define CS40L26_BUZZGEN_ALGO_ID		0x1f202
#define CS40L26_EVENT_HANDLER_ALGO_ID	0x1f200
#define CS40L26_MAILBOX_ALGO_ID		0x1f203
#define CS40L26_VIBEGEN_ALGO_ID		0x100bd
#define CS40L26_EXT_ALGO_ID		0x4013c

#define CS40L26_RETRIES			100	/* CS40L26_DSP_TIMEOUT_COUNT */
#define CS40L26_RETRY_US		1000	/* CS40L26_DSP_TIMEOUT_US_MIN */
#define CS40L26_MIN_RESET_PULSE_US	1500	/* stock CS40L26_MIN_RESET_PULSE_WIDTH, cs40l26.h:904 */
#define CS40L26_CONTROL_PORT_READY_US	6000
#define CS40L26_STATE_ATTEMPTS		5
#define CS40L26_SHUTDOWN_ATTEMPTS	10
#define CS40L26_IDLE_MS			2000	/* stock's autosuspend delay */
#define CS40L26_STABLE_TRIES		5
#define CS40L26_MAX_EFFECTS		16

/*
 * Stock's default tuning (cs40l26_get_tuning_names, :5182, with no stored LE
 * estimate); cs40l26-dvl.bin only with CONFIG_CS40L26_SAMSUNG_USE_DVL, which
 * the S22's stock kernel does not set.
 */
static const char * const cs40l26_coeff_files[] = {
	"cs40l26.bin", "cs40l26-svc.bin", "cs40l26-a2h.bin",
};

static bool firmware = true;
module_param(firmware, bool, 0444);
MODULE_PARM_DESC(firmware, "boot the RAM firmware when cs40l26.wmfw is found (0: ROM effects only)");

static unsigned int level_max = 0x50;
module_param(level_max, uint, 0644);
MODULE_PARM_DESC(level_max, "buzz level of a full-strength effect (stock: 0x50 default, 0xff limit)");

static unsigned int buzz_hz;
module_param(buzz_hz, uint, 0644);
MODULE_PARM_DESC(buzz_hz, "buzz frequency, 100-250 Hz (stock: 1000 / 4..10 ms); 0: the one the chip's OTP gave buzz slot 1");

static unsigned int max_ms = 10000;
module_param(max_ms, uint, 0644);
MODULE_PARM_DESC(max_ms, "longest effect, ms (also for a length of 0)");

static bool verify = true;
module_param(verify, bool, 0444);
MODULE_PARM_DESC(verify, "read back the firmware and tuning in the DSP before its core starts (0: trust the bus)");

static unsigned int rom_index;
module_param(rom_index, uint, 0644);
MODULE_PARM_DESC(rom_index, "without RAM firmware: ROM effect played on a start (0-38)");

enum cs40l26_mode { CS40L26_BOOTING, CS40L26_ROM, CS40L26_RAM, CS40L26_FAILED };
static const char * const cs40l26_mode_names[] = { "booting", "rom", "ram", "failed" };

struct cs40l26_effect {
	bool used;
	unsigned int ms;
	unsigned int level;	/* 0..level_max */
};

/* a play or stop request, in the order the input core sent it */
struct cs40l26_req {
	int id;
	bool play;
	ktime_t t;
};

#define CS40L26_REQS			32
#define CS40L26_UNKNOWN			0xffffffff	/* a cached word not known to be in the chip */
#define CS40L26_LAT_RING		256	/* the latest start latencies kept for sysfs */
#define CS40L26_VERIFY_CHUNK		32	/* bytes a readback transfer, as stock's CL_DSP_MAX_WLEN */
#define CS40L26_VERIFY_WRITES		3	/* times a block that read back wrong is written again */
#define CS40L26_VERIFY_RUNS		16	/* runs of words both views wrote, logged */
#define CS40L26_PACKED_GROUPS		8	/* XM groups that may show the packed map */
#define CS40L26_STOP_DELAY_MS		9	/* stock DELAY_BEFORE_STOP_PLAYBACK_US 8500 */
#define CS40L26_STOP_WAIT_MAX_MS	200

/* the firmware controls the driver uses, found once before anything is written */
struct cs40l26_regs {
	unsigned int call_ram_init, halo_state;			/* firmware 0x1800D4 */
	unsigned int pm_state, pm_ticks;			/* PM 0x1F206 */
	unsigned int q_stored, timeout, nwaves, owt_nwaves, owt_next, comp;	/* vibegen */
	unsigned int buzz, invert, queue, queue_rd;
};

static const struct {
	const char *name;
	unsigned int alg;
	size_t reg;
	unsigned int min_len;
} cs40l26_ctls[] = {
	{ "CALL_RAM_INIT", CS40L26_FW_ID, offsetof(struct cs40l26_regs, call_ram_init) },
	{ "HALO_STATE", CS40L26_FW_ID, offsetof(struct cs40l26_regs, halo_state) },
	{ "PM_CUR_STATE", CS40L26_PM_ALGO_ID, offsetof(struct cs40l26_regs, pm_state) },
	{ "PM_TIMER_TIMEOUT_TICKS", CS40L26_PM_ALGO_ID, offsetof(struct cs40l26_regs, pm_ticks), 32 },
	{ "Q_STORED", CS40L26_VIBEGEN_ALGO_ID, offsetof(struct cs40l26_regs, q_stored) },
	{ "TIMEOUT_MS", CS40L26_VIBEGEN_ALGO_ID, offsetof(struct cs40l26_regs, timeout) },
	{ "NUM_OF_WAVES", CS40L26_VIBEGEN_ALGO_ID, offsetof(struct cs40l26_regs, nwaves) },
	{ "OWT_NUM_OF_WAVES_XM", CS40L26_VIBEGEN_ALGO_ID, offsetof(struct cs40l26_regs, owt_nwaves) },
	{ "OWT_NEXT_XM", CS40L26_VIBEGEN_ALGO_ID, offsetof(struct cs40l26_regs, owt_next) },
	{ "COMPENSATION_ENABLE", CS40L26_VIBEGEN_ALGO_ID, offsetof(struct cs40l26_regs, comp) },
	{ "BUZZ_EFFECTS1_BUZZ_FREQ", CS40L26_BUZZGEN_ALGO_ID, offsetof(struct cs40l26_regs, buzz) },
	{ "SOURCE_INVERT", CS40L26_EXT_ALGO_ID, offsetof(struct cs40l26_regs, invert) },
	{ "QUEUE_BASE", CS40L26_MAILBOX_ALGO_ID, offsetof(struct cs40l26_regs, queue) },	/* +4 len, +8 write, +12 read (:723) */
	{ "QUEUE_RD", CS40L26_MAILBOX_ALGO_ID, offsetof(struct cs40l26_regs, queue_rd) },
};

struct cs40l26 {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *reset;	/* optional: none when instantiated by hand */
	struct input_dev *input;
	struct cs_dsp dsp;
	struct cs_dsp_wseq wseq;
	struct workqueue_struct *wq;	/* ordered, freezable: boot, play and idle work */
	struct work_struct boot_work;
	struct work_struct play_work;
	struct delayed_work idle_work;
	spinlock_t req_lock;		/* the request ring */
	struct cs40l26_req req[CS40L26_REQS];
	unsigned int req_in, req_out;
	struct mutex lock;		/* the chip, the fields below */
	enum cs40l26_mode mode;
	unsigned int devid, revid;
	struct cs40l26_effect effects[CS40L26_MAX_EFFECTS];
	bool awake;			/* PREVENT_HIBERNATE sent */
	bool waking;			/* sending it: a NAK now is the chip waking */
	bool playing;
	bool error;
	ktime_t req_t, start_t;		/* the playing effect: requested, started */
	int cur_id;
	unsigned int cur_ms;
	unsigned long idle_at;		/* jiffies: no ALLOW_HIBERNATE before */
	unsigned int otp_hz;		/* buzz slot 1's frequency as the OTP set it */
	unsigned int state_reg;		/* PM_CUR_STATE, the ROM's or the firmware's */
	struct cs40l26_regs r;
	const u8 *coeff;		/* the joined coefficient files, during the boot */
	size_t coeff_size;
	const struct firmware *wmfw;	/* during the boot */
	unsigned int q_base, q_len, q_rd;	/* the firmware's message queue, read once */
	unsigned int slot_hz, slot_level, slot_units, timeout_ms, invert;	/* what the chip holds */
	struct {			/* host-side counters (sysfs stats), lockless */
		unsigned long starts, retries, polls, wakes, wake_retries, lat_sum_us, lat_min_us, lat_max_us;
		u32 lat[CS40L26_LAT_RING];
	} st;
};

/*
 * A retried transfer: a NAK or a bus error. While PREVENT_HIBERNATE is sent the chip may be
 * hibernating, and NAKs the transfers until it is awake (stock retries them, cs40l26.c:79-140):
 * those are counted apart.
 */
static void cs40l26_retried(struct cs40l26 *h)
{
	if (h->waking)
		WRITE_ONCE(h->st.wake_retries, h->st.wake_retries + 1);
	else
		WRITE_ONCE(h->st.retries, h->st.retries + 1);
}

static int cs40l26_read(struct cs40l26 *h, unsigned int reg, unsigned int *val)
{
	int ret, i;

	for (i = 0; i < CS40L26_RETRIES; i++) {
		ret = regmap_read(h->regmap, reg, val);
		if (!ret)
			return 0;
		cs40l26_retried(h);
		usleep_range(CS40L26_RETRY_US, CS40L26_RETRY_US + 100);
	}

	dev_err(h->dev, "no answer reading 0x%x: %d\n", reg, ret);
	return ret;
}

static int cs40l26_write(struct cs40l26 *h, unsigned int reg, unsigned int val)
{
	int ret, i;

	for (i = 0; i < CS40L26_RETRIES; i++) {
		ret = regmap_write(h->regmap, reg, val);
		if (!ret)
			return 0;
		cs40l26_retried(h);
		usleep_range(CS40L26_RETRY_US, CS40L26_RETRY_US + 100);
	}

	dev_err(h->dev, "no answer writing 0x%x: %d\n", reg, ret);
	return ret;
}

static int cs40l26_update(struct cs40l26 *h, unsigned int reg, unsigned int mask,
			  unsigned int val, unsigned int *out)
{
	unsigned int old;
	int ret;

	ret = cs40l26_read(h, reg, &old);
	if (ret)
		return ret;
	val = (old & ~mask) | (val & mask);
	if (out)
		*out = val;
	return val == old ? 0 : cs40l26_write(h, reg, val);
}

/*
 * Before PREVENT_HIBERNATE the ROM hibernates on its own timer, whatever the bus does, and a
 * read it drops into hibernation during can come back with the rest of its bits 1: the chip
 * lets SDA go, and in a read only the host ACKs, so i2c-algo-bit cannot see it (haptics3u's
 * soaks: TST_DAC_MSM_CONFIG 0x01330000 read once as 0x013303ff, HALO_STATE 2 as 0x00003fff,
 * the next transfer NAKed). A NAK is an error and is retried. At this bus's speed a read takes
 * about 4 ms, so the probe reads each register until two reads in a row agree, and writes
 * back only such a value. After an acknowledged PREVENT_HIBERNATE the chip stays awake.
 */
static int cs40l26_read_stable(struct cs40l26 *h, unsigned int reg, unsigned int *val)
{
	unsigned int a, b;
	int ret, i;

	ret = cs40l26_read(h, reg, &a);
	for (i = 0; !ret && i < CS40L26_STABLE_TRIES; i++) {
		ret = cs40l26_read(h, reg, &b);
		if (ret)
			break;
		if (a == b) {
			*val = a;
			return 0;
		}
		dev_warn(h->dev, "0x%x read 0x%08x, then 0x%08x\n", reg, a, b);
		a = b;
	}
	if (!ret) {
		dev_err(h->dev, "0x%x: no two reads in a row agree\n", reg);
		ret = -EIO;
	}
	return ret;
}

static int cs40l26_update_stable(struct cs40l26 *h, unsigned int reg, unsigned int mask,
				 unsigned int val)
{
	unsigned int old;
	int ret;

	ret = cs40l26_read_stable(h, reg, &old);
	if (ret)
		return ret;
	val = (old & ~mask) | (val & mask);
	return val == old ? 0 : cs40l26_write(h, reg, val);
}

/* stock cs40l26_ack_write: the DSP acknowledges by resetting the mailbox; *at: when it was written */
static int cs40l26_mbox_at(struct cs40l26 *h, unsigned int cmd, ktime_t *at)
{
	unsigned int val = cmd;
	int ret, i;

	ret = cs40l26_write(h, CS40L26_DSP_VIRTUAL1_MBOX_1, cmd);
	if (ret)
		return ret;
	if (at)
		*at = ktime_get();

	for (i = 0; i < CS40L26_RETRIES; i++) {
		ret = cs40l26_read(h, CS40L26_DSP_VIRTUAL1_MBOX_1, &val);
		if (ret)
			return ret;
		if (val == CS40L26_MBOX_RESET)
			return 0;
		WRITE_ONCE(h->st.polls, h->st.polls + 1);
		usleep_range(CS40L26_RETRY_US, CS40L26_RETRY_US + 100);
	}

	dev_err(h->dev, "mailbox 0x%08x not acknowledged (0x%08x)\n", cmd, val);
	return -ETIMEDOUT;
}

static int cs40l26_mbox(struct cs40l26 *h, unsigned int cmd)
{
	return cs40l26_mbox_at(h, cmd, NULL);
}

/*
 * A firmware control, matched as stock cl_dsp_get_reg does: by name, memory
 * and the low 16 bits of the algorithm ID.
 */
static struct cs_dsp_coeff_ctl *cs40l26_ctl(struct cs40l26 *h, const char *name, unsigned int alg)
{
	struct cs_dsp_coeff_ctl *ctl;
	size_t len = strlen(name);

	list_for_each_entry(ctl, &h->dsp.ctl_list, list)
		if (ctl->alg_region.type == WMFW_ADSP2_XM &&
		    (ctl->alg_region.alg & 0xffff) == (alg & 0xffff) &&
		    ctl->subname_len == len && !memcmp(ctl->subname, name, len))
			return ctl;
	return NULL;
}

/* unpacked XM: region base + (algorithm base + offset) * 4, as cs_dsp_coeff_base_reg */
static unsigned int cs40l26_ctl_addr(const struct cs_dsp_coeff_ctl *ctl)
{
	return CS40L26_DSP_XM_UNPACKED24 + (ctl->alg_region.base + ctl->offset) * 4;
}

/* --- boot: stock cs40l26_dsp_pre_config (cs40l26.c:641-706) */
static int cs40l26_state(struct cs40l26 *h, unsigned int reg, unsigned int *state)
{
	int ret = cs40l26_read(h, reg, state);

	/* hibernate 0, shutdown 1, standby 2, active 3 (stock cs40l26_dsp_state_get) */
	if (!ret && *state > CS40L26_DSP_STATE_ACTIVE) {
		dev_err(h->dev, "DSP state %u is invalid\n", *state);
		return -EINVAL;
	}
	return ret;
}

/* stock cs40l26_pm_state_transition(PREVENT_HIBERNATE) (:524-570) */
static int cs40l26_prevent_hibernate(struct cs40l26 *h, unsigned int state_reg)
{
	unsigned int state, locks;
	int ret, i;

	for (i = 0; i < CS40L26_STATE_ATTEMPTS; i++) {
		ret = cs40l26_mbox(h, CS40L26_MBOX_PREVENT_HIBER);
		if (ret)
			return ret;
		ret = cs40l26_state(h, state_reg, &state);
		if (ret)
			return ret;
		if (state == CS40L26_DSP_STATE_ACTIVE)
			return 0;
		if (state == CS40L26_DSP_STATE_STANDBY) {
			/* stock cs40l26_check_pm_lock: always the ROM's static copy */
			ret = cs40l26_read(h, CS40L26_A1_PM_STATE_LOCKS, &locks);
			if (ret)
				return ret;
			if (locks & CS40L26_DSP_LOCK3)
				return 0;
		}
		usleep_range(5000, 5100);
	}

	dev_err(h->dev, "DSP not starting (state %u)\n", state);
	return -ETIMEDOUT;
}

static int cs40l26_pre_config(struct cs40l26 *h)
{
	unsigned int val, lower, upper, timeout_ms, state;
	int ret, i;

	h->waking = true;
	ret = cs40l26_prevent_hibernate(h, CS40L26_A1_PM_CUR_STATE);
	h->waking = false;
	if (ret)
		return ret;
	h->awake = true;

	ret = cs40l26_read(h, CS40L26_A1_DSP_HALO_STATE, &val);
	if (ret)
		return ret;
	if (val != CS40L26_DSP_HALO_STATE_RUN) {
		dev_err(h->dev, "DSP not ready: HALO state %u\n", val);
		return -EINVAL;
	}

	/* active timeout, lower 24 bits at +0, upper 8 at +4 (the static ROM copy) */
	ret = cs40l26_read(h, CS40L26_A1_PM_TIMEOUT_TICKS, &lower);
	if (!ret)
		ret = cs40l26_read(h, CS40L26_A1_PM_TIMEOUT_TICKS + 4, &upper);
	if (ret)
		return ret;
	timeout_ms = ((lower & GENMASK(23, 0)) | ((upper & 0xff) << 24)) / CS40L26_PM_TICKS_MS_DIV;
	timeout_ms = clamp(timeout_ms, 1U, 1000U);

	for (i = 0; i < CS40L26_SHUTDOWN_ATTEMPTS; i++) {
		ret = cs40l26_state(h, CS40L26_A1_PM_CUR_STATE, &state);
		if (ret)
			return ret;
		if (state == CS40L26_DSP_STATE_SHUTDOWN || state == CS40L26_DSP_STATE_STANDBY)
			break;
		msleep(timeout_ms);
	}
	if (i == CS40L26_SHUTDOWN_ATTEMPTS) {
		dev_err(h->dev, "DSP core could not be shut down (state %u)\n", state);
		return -EINVAL;
	}

	return cs40l26_write(h, CS40L26_DSP1_CCM_CORE_CONTROL, CS40L26_CCM_CORE_KILL);
}

/*
 * The firmware's message queue lies in XM or, as the r0s's 39.2.22 has it (0x13004, 7 words),
 * in the DSP's own mailbox registers DSP_MBOX_2-8, which stock reads as it reads any queue
 * (cs40l26_mbox_buffer_read, :707-775) and lists as readable (cs40l26-tables.c:472-479). Only
 * these two ranges are read.
 */
static bool cs40l26_queue_in(const struct cs40l26 *h, unsigned int lo, unsigned int hi)
{
	return h->q_base >= lo && h->q_base < hi && h->q_len * 4 <= hi - h->q_base;
}

static bool cs40l26_queue_ok(const struct cs40l26 *h)
{
	if (h->q_base % 4 || !h->q_len || h->q_len > 1024 || h->q_rd < h->q_base || h->q_rd % 4 ||
	    h->q_rd > h->q_base + (h->q_len - 1) * 4)
		return false;
	return cs40l26_queue_in(h, CS40L26_DSP_XM_UNPACKED24, CS40L26_DSP_XM_UNPACKED24_END) ||
	       cs40l26_queue_in(h, CS40L26_DSP_MBOX_1, CS40L26_DSP_MBOX_END);
}

/* --- boot: stock cs40l26_dsp_config (cs40l26.c:4861-5085), from cs_dsp_run's post_run */
static int cs40l26_wseq(struct cs40l26 *h, u32 addr, u32 data, u8 op, bool update)
{
	return cs_dsp_wseq_write(&h->dsp, &h->wseq, addr, data, op, update);
}

/* stock cs40l26_irq_update_mask (:1834): clear the flags, set the mask, record it */
static int cs40l26_irq_mask(struct cs40l26 *h, u32 mask, u32 val)
{
	unsigned int new;
	int ret;

	ret = cs40l26_write(h, CS40L26_IRQ1_EINT_1, mask);
	if (!ret)
		ret = cs40l26_update(h, CS40L26_IRQ1_MASK_1, mask, val, &new);
	if (ret)
		return ret;
	if (mask & GENMASK(31, 16))
		ret = cs40l26_wseq(h, CS40L26_IRQ1_MASK_1, new >> 16, CS_DSP_WSEQ_H16, true);
	if (!ret && (mask & GENMASK(15, 0)))
		ret = cs40l26_wseq(h, CS40L26_IRQ1_MASK_1, new & 0xffff, CS_DSP_WSEQ_L16, true);
	return ret;
}

static int cs40l26_fw_check(struct cs40l26 *h)
{
	unsigned int branch = (h->dsp.fw_id_version >> 16) & 0xff;

	/* stock cs40l26_get_fw_params (:5302) */
	if (h->dsp.fw_id != CS40L26_FW_ID ||
	    (branch == CS40L26_FW_BRANCH && h->dsp.fw_id_version < CS40L26_FW_MIN_REV) ||
	    (branch == CS40L26_FW_MAINT_BRANCH && h->dsp.fw_id_version < CS40L26_FW_MAINT_MIN_REV) ||
	    (branch != CS40L26_FW_BRANCH && branch != CS40L26_FW_MAINT_BRANCH)) {
		dev_err(h->dev, "firmware 0x%x rev 0x%06x is not one stock runs\n",
			h->dsp.fw_id, h->dsp.fw_id_version);
		return -EINVAL;
	}
	if (branch == CS40L26_FW_MAINT_BRANCH)
		dev_info(h->dev, "maintenance firmware: default tunings, no LE estimate\n");
	return 0;
}

/*
 * Stock refuses a coefficient file with a block for an algorithm the firmware
 * lacks or of another major revision (cl_dsp.c:455-482); cs_dsp only warns.
 * The blocks are in DSP memory by now, but the core has not started: refuse
 * to start it, so that nothing runs on tunings stock would not have loaded.
 */
static int cs40l26_coeff_versions(struct cs40l26 *h)
{
	size_t pos;

	if (!h->coeff)
		return 0;
	for (pos = le32_to_cpu(((const struct wmfw_coeff_hdr *)h->coeff)->len); pos < h->coeff_size;) {
		const struct wmfw_coeff_item *b = (const void *)(h->coeff + pos);
		unsigned int type = le16_to_cpu(b->type), ver = le32_to_cpu(b->ver) >> 8;
		struct cs_dsp_alg_region *alg;

		pos += ALIGN(sizeof(*b) + le32_to_cpu(b->len), 4);
		if (type >> 8)
			continue;	/* text */
		alg = cs_dsp_find_alg_region(&h->dsp, type, le32_to_cpu(b->id));
		if (!alg) {
			dev_err(h->dev, "tuning block for algorithm 0x%x, which the firmware lacks\n",
				le32_to_cpu(b->id));
			return -EINVAL;
		}
		if (((ver ^ alg->ver) >> 16) & 0xff) {
			dev_err(h->dev, "tuning for algorithm 0x%x is v%u, the firmware's v%u\n",
				alg->alg, (ver >> 16) & 0xff, (alg->ver >> 16) & 0xff);
			return -EINVAL;
		}
	}
	return 0;
}

static const struct cs_dsp_region cs40l26_dsp_regions[] = {
	{ .type = WMFW_HALO_PM_PACKED, .base = CS40L26_DSP_PM_PACKED },
	{ .type = WMFW_HALO_XM_PACKED, .base = CS40L26_DSP_XM_PACKED },
	{ .type = WMFW_HALO_YM_PACKED, .base = CS40L26_DSP_YM_PACKED },
	{ .type = WMFW_ADSP2_XM, .base = CS40L26_DSP_XM_UNPACKED24 },
	{ .type = WMFW_ADSP2_YM, .base = CS40L26_DSP_YM_UNPACKED24 },
};

/*
 * verify=1: every block cs_dsp wrote, read back while the core is still
 * stopped. The addresses are cs_dsp_load's (cs_dsp.c:1642, written :1674)
 * and cs_dsp_load_coeff's (:2354-2368, written :2404), through
 * cs_dsp_halo_region_to_reg (:603-618). XM and YM are each reached through
 * two views, packed (four 24-bit words in three registers) and unpacked (a
 * 32-bit register a word, its top byte unused), and PM through its packed
 * view (5 bytes a word). Each byte of a memory is checked against the block
 * that wrote it last, through either view. Nothing else writes the memories
 * before post_run: cs_dsp_run syncs only controls the host has set (:2932),
 * and none is. The HALO program and data memories read back over the control
 * port (the readable ranges of the other HALO drivers: cs35l41-lib.c:349,
 * cs35l56-shared.c:176). Over a bit-banged bus a flipped bit would otherwise
 * run as code or tuning.
 *
 * A packed group holds its first word in the low bits: register 0 has word 0
 * in its bits 23:0 and bits 7:0 of word 1 in 31:24, register 1 bits 23:8 of
 * word 1 in 15:0 and bits 15:0 of word 2 in 31:16, register 2 bits 23:16 of
 * word 2 in 7:0 and word 3 in 31:8. cs_dsp needs no such map (each block goes
 * through one view) and no driver has one, so it is read off the chip: the
 * wmfw sets A2H's XM (alg 0x040110, base word 0x70) through the packed view,
 * cs40l26-a2h.bin then sets its words 1-2 (MAGSILENT, MAGMIN) through the
 * unpacked view, and the first byte of the group's register 0 never reads as
 * the wmfw has it, so it is a byte of word 1. cs40l26_packed_check proves the
 * map on the chip before the readback relies on it. Below, a memory byte is
 * 3 * word + (0 for bits 23:16, 1 for 15:8, 2 for 7:0); the twelve bytes of a
 * group, as the big-endian bus carries them, are these words and bytes:
 */
static const u8 cs40l26_packed_word[12] = { 1, 0, 0, 0, 2, 2, 1, 1, 3, 3, 3, 2 };
static const u8 cs40l26_packed_byte[12] = { 2, 0, 1, 2, 1, 2, 0, 1, 0, 1, 2, 0 };

struct cs40l26_blk {
	unsigned int reg, len;
	const u8 *data;
	const struct cs_dsp_region *mem;
};

enum { CS40L26_XM, CS40L26_YM, CS40L26_PM, CS40L26_MEMS };

static unsigned int cs40l26_mem(const struct cs_dsp_region *mem)
{
	switch (mem->type) {
	case WMFW_HALO_XM_PACKED:
	case WMFW_ADSP2_XM:
		return CS40L26_XM;
	case WMFW_HALO_YM_PACKED:
	case WMFW_ADSP2_YM:
		return CS40L26_YM;
	default:
		return CS40L26_PM;
	}
}

static bool cs40l26_unpacked(const struct cs_dsp_region *mem)
{
	return mem->type == WMFW_ADSP2_XM || mem->type == WMFW_ADSP2_YM;
}

/* the memory byte that byte pos of a view holds; -1 for an unpacked register's top byte */
static int cs40l26_mbyte(const struct cs_dsp_region *mem, unsigned int pos)
{
	switch (mem->type) {
	case WMFW_ADSP2_XM:
	case WMFW_ADSP2_YM:
		return pos % 4 ? pos / 4 * 3 + pos % 4 - 1 : -1;
	case WMFW_HALO_XM_PACKED:
	case WMFW_HALO_YM_PACKED:
		return pos / 12 * 12 + cs40l26_packed_word[pos % 12] * 3 +
		       cs40l26_packed_byte[pos % 12];
	default:
		return pos;	/* PM: written through its packed view only */
	}
}

/* the memory bytes a block can write lie in [*lo, *hi): its whole words, or packed groups */
static void cs40l26_span(const struct cs40l26_blk *b, unsigned int *lo, unsigned int *hi)
{
	unsigned int off = b->reg - b->mem->base;

	switch (b->mem->type) {
	case WMFW_ADSP2_XM:
	case WMFW_ADSP2_YM:
		*lo = off / 4 * 3;
		*hi = DIV_ROUND_UP(off + b->len, 4) * 3;
		break;
	case WMFW_HALO_XM_PACKED:
	case WMFW_HALO_YM_PACKED:
		*lo = off / 12 * 12;
		*hi = DIV_ROUND_UP(off + b->len, 12) * 12;
		break;
	default:
		*lo = off;
		*hi = off + b->len;
	}
}

static bool cs40l26_overlap(const struct cs40l26_blk *a, const struct cs40l26_blk *b)
{
	unsigned int alo, ahi, blo, bhi;

	if (cs40l26_mem(a->mem) != cs40l26_mem(b->mem))
		return false;
	cs40l26_span(a, &alo, &ahi);
	cs40l26_span(b, &blo, &bhi);
	return alo < bhi && blo < ahi;
}

static const struct cs_dsp_region *cs40l26_region(unsigned int type)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(cs40l26_dsp_regions); i++)
		if (cs40l26_dsp_regions[i].type == type)
			return &cs40l26_dsp_regions[i];
	return NULL;
}

static unsigned int cs40l26_region_reg(const struct cs_dsp_region *mem, unsigned int off)
{
	switch (mem->type) {
	case WMFW_HALO_PM_PACKED:
		return mem->base + off * 5;
	case WMFW_HALO_XM_PACKED:
	case WMFW_HALO_YM_PACKED:
		return (mem->base + off * 3) & ~0x3;
	default:
		return mem->base + off * 4;
	}
}

/* the blocks in the order cs_dsp wrote them; with b NULL, only counted */
static unsigned int cs40l26_blocks(struct cs40l26 *h, struct cs40l26_blk *b)
{
	const struct firmware *fw = h->wmfw;
	unsigned int n = 0;
	size_t pos;

	for (pos = le32_to_cpu(((const struct wmfw_header *)fw->data)->len); pos < fw->size;) {
		const struct wmfw_region *r = (const void *)(fw->data + pos);
		const struct cs_dsp_region *mem = cs40l26_region(le32_to_cpu(r->offset) >> 24);

		if (mem && le32_to_cpu(r->len)) {
			if (b)
				b[n] = (struct cs40l26_blk) {
					cs40l26_region_reg(mem, le32_to_cpu(r->offset) & 0xffffff),
					le32_to_cpu(r->len), r->data, mem };
			n++;
		}
		pos += sizeof(*r) + le32_to_cpu(r->len);
	}
	if (!h->coeff)
		return n;
	for (pos = le32_to_cpu(((const struct wmfw_coeff_hdr *)h->coeff)->len); pos < h->coeff_size;) {
		const struct wmfw_coeff_item *c = (const void *)(h->coeff + pos);
		unsigned int type = le16_to_cpu(c->type);
		const struct cs_dsp_region *mem = cs40l26_region(type);
		struct cs_dsp_alg_region *alg;

		pos += ALIGN(sizeof(*c) + le32_to_cpu(c->len), 4);
		if (type >> 8 || !mem || !le32_to_cpu(c->len))
			continue;
		/* present: cs40l26_coeff_versions has checked */
		alg = cs_dsp_find_alg_region(&h->dsp, type, le32_to_cpu(c->id));
		if (!alg)
			continue;
		if (b)
			b[n] = (struct cs40l26_blk) {
				cs40l26_region_reg(mem, alg->base) + le16_to_cpu(c->offset),
				le32_to_cpu(c->len), c->data, mem };
		n++;
	}
	return n;
}

static int cs40l26_raw_read(struct cs40l26 *h, unsigned int reg, u8 *buf, size_t len)
{
	int ret, i;

	for (i = 0; i < CS40L26_RETRIES; i++) {
		ret = regmap_raw_read(h->regmap, reg, buf, len);
		if (!ret)
			return 0;
		cs40l26_retried(h);
		usleep_range(CS40L26_RETRY_US, CS40L26_RETRY_US + 100);
	}
	dev_err(h->dev, "no answer reading %zu bytes at 0x%x: %d\n", len, reg, ret);
	return ret;
}

static int cs40l26_raw_write(struct cs40l26 *h, unsigned int reg, const u8 *data, size_t len)
{
	int ret, i;

	for (i = 0; i < CS40L26_RETRIES; i++) {
		ret = regmap_raw_write(h->regmap, reg, data, len);
		if (!ret)
			return 0;
		cs40l26_retried(h);
		usleep_range(CS40L26_RETRY_US, CS40L26_RETRY_US + 100);
	}
	dev_err(h->dev, "no answer writing %zu bytes at 0x%x: %d\n", len, reg, ret);
	return ret;
}

struct cs40l26_vfy {
	struct cs40l26_blk *b;
	unsigned int n;
	u16 *own[CS40L26_MEMS];		/* the last block to write each byte */
	unsigned long *mark;
	u8 *buf;
};

/*
 * The first byte of a readback chunk that differs from the file, among the
 * memory bytes block i wrote last; -1 if none. An unpacked register's top
 * byte is not memory.
 */
static int cs40l26_cmp(const struct cs40l26_vfy *v, unsigned int i, unsigned int w,
		       const u8 *buf, unsigned int len)
{
	const struct cs40l26_blk *b = &v->b[i];
	const u16 *own = v->own[cs40l26_mem(b->mem)];
	unsigned int off = b->reg - b->mem->base, k;

	for (k = 0; k < len; k++) {
		int s = cs40l26_mbyte(b->mem, off + w + k);

		if (s < 0 || own[s] != i)
			continue;
		if (buf[k] != b->data[w + k])
			return k;
	}
	return -1;
}

static const char * const cs40l26_mem_names[] = { "XM", "YM", "PM" };

/* the word of a memory that byte pos of a block's view is part of */
static unsigned int cs40l26_word(const struct cs_dsp_region *mem, unsigned int pos)
{
	int s = cs40l26_mbyte(mem, pos);

	return max(s, 0) / (cs40l26_mem(mem) == CS40L26_PM ? 5 : 3);
}

/*
 * Block i read back wrong: it, then every later block that shares a byte of
 * memory with a block written here, in the download's order, as cs_dsp wrote
 * them (the same data at the same addresses, 32 bytes a transfer as
 * max_raw_write splits cs_dsp's writes), so that each byte ends as the
 * download left it.
 */
static int cs40l26_rewrite(struct cs40l26 *h, struct cs40l26_vfy *v, unsigned int i)
{
	unsigned int j, m, w;
	int ret;

	bitmap_zero(v->mark, v->n);
	set_bit(i, v->mark);
	for (j = i + 1; j < v->n; j++)
		for_each_set_bit(m, v->mark, j)
			if (cs40l26_overlap(&v->b[m], &v->b[j])) {
				set_bit(j, v->mark);
				break;
			}
	for_each_set_bit(j, v->mark, v->n) {
		for (w = 0; w < v->b[j].len; w += CS40L26_VERIFY_CHUNK) {
			unsigned int len = min_t(unsigned int, v->b[j].len - w, CS40L26_VERIFY_CHUNK);

			memcpy(v->buf, v->b[j].data + w, len);
			ret = cs40l26_raw_write(h, v->b[j].reg + w, v->buf, len);
			if (ret)
				return ret;
		}
	}
	dev_warn(h->dev, "block %u at 0x%x written again, with %u later block(s) that share its memory\n",
		 i, v->b[i].reg, (unsigned int)bitmap_weight(v->mark, v->n) - 1);
	return 0;
}

/* words that a block wrote and a later block wrote again through the other view */
struct cs40l26_run {
	unsigned int m, p, i, first, last;
};

static void cs40l26_run_log(struct cs40l26 *h, const struct cs40l26_vfy *v,
			    const struct cs40l26_run *r, unsigned int *runs)
{
	if (r->p == UINT_MAX)
		return;
	if ((*runs)++ < CS40L26_VERIFY_RUNS)
		dev_info(h->dev, "%s words 0x%x-0x%x: block %u (0x%x), then block %u (0x%x) through the other view, checked there\n",
			 cs40l26_mem_names[r->m], r->first, r->last, r->p, v->b[r->p].reg,
			 r->i, v->b[r->i].reg);
}

/* who wrote each memory byte last; logs the words written through both views */
static int cs40l26_owners(struct cs40l26 *h, struct cs40l26_vfy *v, unsigned int *cross)
{
	unsigned int size[CS40L26_MEMS] = { }, i, k, lo, hi, runs = 0;
	struct cs40l26_run run = { .p = UINT_MAX };

	for (i = 0; i < v->n; i++) {
		cs40l26_span(&v->b[i], &lo, &hi);
		size[cs40l26_mem(v->b[i].mem)] = max(size[cs40l26_mem(v->b[i].mem)], hi);
	}
	for (i = 0; i < CS40L26_MEMS; i++) {
		v->own[i] = kvmalloc_array(max(size[i], 1u), sizeof(u16), GFP_KERNEL);
		if (!v->own[i])
			return -ENOMEM;
		memset(v->own[i], 0xff, max(size[i], 1u) * sizeof(u16));
	}
	*cross = 0;
	for (i = 0; i < v->n; i++) {
		const struct cs40l26_blk *b = &v->b[i];
		unsigned int m = cs40l26_mem(b->mem), off = b->reg - b->mem->base;
		u16 *own = v->own[m];

		for (k = 0; k < b->len; k++) {
			int s = cs40l26_mbyte(b->mem, off + k);
			unsigned int word;
			u16 p;

			if (s < 0)
				continue;
			p = own[s];
			own[s] = i;
			if (p == U16_MAX ||
			    cs40l26_unpacked(v->b[p].mem) == cs40l26_unpacked(b->mem))
				continue;
			(*cross)++;
			word = cs40l26_word(b->mem, off + k);
			if (run.m == m && run.p == p && run.i == i &&
			    word + 1 >= run.first && word <= run.last + 1) {
				run.first = min(run.first, word);
				run.last = max(run.last, word);
				continue;
			}
			cs40l26_run_log(h, v, &run, &runs);
			run = (struct cs40l26_run) { m, p, i, word, word };
		}
	}
	cs40l26_run_log(h, v, &run, &runs);
	if (runs > CS40L26_VERIFY_RUNS)
		dev_info(h->dev, "%u more runs of words written through both views\n",
			 runs - CS40L26_VERIFY_RUNS);
	return 0;
}

/*
 * The packed map, proven on the chip: a group of XM read through both views
 * must match it, and must not also match the other order (the first word in
 * the high bits), which a group of equal or zero words would. The first groups
 * are the firmware's header, which cs_dsp has read through the unpacked view
 * (cs_dsp_halo_setup_algs, cs_dsp.c:2165-2169). Reads only.
 */
static int cs40l26_packed_check(struct cs40l26 *h)
{
	u8 p[12], u[16];
	unsigned int g, b, tries;
	bool low = false, high;
	int ret;

	for (g = 0; g < CS40L26_PACKED_GROUPS; g++) {
		for (tries = 0; tries < 3 && !low; tries++) {
			ret = cs40l26_raw_read(h, CS40L26_DSP_XM_PACKED + g * 12, p, sizeof(p));
			if (!ret)
				ret = cs40l26_raw_read(h, CS40L26_DSP_XM_UNPACKED24 + g * 16,
						       u, sizeof(u));
			if (ret)
				return ret;
			low = true;
			for (b = 0; b < 12; b++)
				low &= p[b] == u[cs40l26_packed_word[b] * 4 + 1 +
						  cs40l26_packed_byte[b]];
		}
		if (!low) {
			dev_err(h->dev, "packed XM at 0x%x reads %*ph and unpacked %*ph, not as the readback maps them\n",
				CS40L26_DSP_XM_PACKED + g * 12, 12, p, 16, u);
			return -EIO;
		}
		high = true;
		for (b = 0; b < 12; b++)
			high &= p[b] == u[b / 3 * 4 + 1 + b % 3];
		if (!high) {
			dev_info(h->dev, "packed XM words 0x%x-0x%x read %*ph, unpacked %*ph: first word in the low bits\n",
				 g * 4, g * 4 + 3, 12, p, 16, u);
			return 0;
		}
		low = false;
	}
	dev_err(h->dev, "packed XM words 0-0x%x read the same in either order: the map is not shown\n",
		CS40L26_PACKED_GROUPS * 4 - 1);
	return -EIO;
}

/* the core while the readback runs: its control register, the firmware's state and heartbeat */
static void cs40l26_core_read(struct cs40l26 *h, unsigned int *val)
{
	static const char * const names[] = { "HALO_STATE", "HALO_HEARTBEAT" };
	struct cs_dsp_coeff_ctl *ctl;
	int i;

	if (cs40l26_read(h, CS40L26_DSP1_CCM_CORE_CONTROL, &val[0]))
		val[0] = UINT_MAX;
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		ctl = cs40l26_ctl(h, names[i], CS40L26_FW_ID);
		if (!ctl || cs40l26_read(h, cs40l26_ctl_addr(ctl), &val[i + 1]))
			val[i + 1] = UINT_MAX;
	}
}

static int cs40l26_verify(struct cs40l26 *h)
{
	struct cs40l26_vfy v = { .n = cs40l26_blocks(h, NULL) };
	unsigned int i, w, bytes = 0, cross = 0, rereads = 0, rewrites = 0, tries;
	unsigned int core[2][3];
	u8 *again = NULL;
	int ret, k, r;

	if (v.n >= U16_MAX)
		return -E2BIG;
	cs40l26_core_read(h, core[0]);
	v.b = kvcalloc(v.n, sizeof(*v.b), GFP_KERNEL);
	v.mark = bitmap_zalloc(v.n, GFP_KERNEL);
	v.buf = kmalloc(CS40L26_VERIFY_CHUNK, GFP_KERNEL);
	again = kmalloc(CS40L26_VERIFY_CHUNK, GFP_KERNEL);
	if (!v.b || !v.mark || !v.buf || !again) {
		ret = -ENOMEM;
		goto out;
	}
	ret = cs40l26_packed_check(h);
	if (ret)
		goto out;
	cs40l26_blocks(h, v.b);
	ret = cs40l26_owners(h, &v, &cross);
	for (i = 0; i < v.n && !ret; i++) {
		tries = 0;
retry:
		for (w = 0; w < v.b[i].len; w += CS40L26_VERIFY_CHUNK) {
			unsigned int len = min_t(unsigned int, v.b[i].len - w, CS40L26_VERIFY_CHUNK);
			unsigned int a = v.b[i].reg + w, word;
			const char *name;

			ret = cs40l26_raw_read(h, a, v.buf, len);
			if (ret)
				goto out;
			k = cs40l26_cmp(&v, i, w, v.buf, len);
			if (k < 0)
				continue;
			name = cs40l26_mem_names[cs40l26_mem(v.b[i].mem)];
			word = cs40l26_word(v.b[i].mem, a - v.b[i].mem->base + k);
			/* read twice more: a read that went wrong, or what the memory holds */
			for (r = 0; r < 2; r++) {
				ret = cs40l26_raw_read(h, a, again, len);
				if (ret)
					goto out;
				if (cs40l26_cmp(&v, i, w, again, len) >= 0)
					break;
			}
			if (r == 2) {
				dev_warn(h->dev, "readback at 0x%x (%s word 0x%x) was %*ph, the file has %*ph; read twice more as the file\n",
					 a + (k & ~3), name, word, 4, v.buf + (k & ~3), 4,
					 v.b[i].data + w + (k & ~3));
				rereads++;
				continue;
			}
			if (tries == CS40L26_VERIFY_WRITES) {
				dev_err(h->dev,
					"readback at 0x%x (%s word 0x%x) is %*ph, the file has %*ph, after %u writes again: DSP not started\n",
					a + (k & ~3), name, word, 4, again + (k & ~3), 4,
					v.b[i].data + w + (k & ~3), tries);
				ret = -EIO;
				goto out;
			}
			dev_warn(h->dev, "readback at 0x%x (%s word 0x%x) is %*ph, the file has %*ph, read again %*ph\n",
				 a + (k & ~3), name, word, 4, v.buf + (k & ~3), 4,
				 v.b[i].data + w + (k & ~3), 4, again + (k & ~3));
			tries++;
			rewrites++;
			ret = cs40l26_rewrite(h, &v, i);
			if (ret)
				goto out;
			goto retry;	/* the block again from its start */
		}
		bytes += v.b[i].len;
	}
	if (!ret)
		dev_info(h->dev,
			 "firmware and tuning read back: %u blocks, %u bytes, as written (%u bytes written later through the other view, checked there; %u reads read again; %u blocks written again)\n",
			 v.n, bytes, cross, rereads, rewrites);
out:
	cs40l26_core_read(h, core[1]);
	dev_info(h->dev, "core during the readback: CCM_CORE_CONTROL 0x%x then 0x%x, HALO_STATE 0x%x then 0x%x, HALO_HEARTBEAT 0x%x then 0x%x\n",
		 core[0][0], core[1][0], core[0][1], core[1][1], core[0][2], core[1][2]);
	if (memcmp(core[0], core[1], sizeof(core[0])))
		dev_warn(h->dev, "the core's control, state or heartbeat changed during the readback\n");
	for (i = 0; i < CS40L26_MEMS; i++)
		kvfree(v.own[i]);
	kfree(again);
	kfree(v.buf);
	bitmap_free(v.mark);
	kvfree(v.b);
	return ret;
}

/* every control the driver uses, and the power-on sequence, before any write */
static int cs40l26_find_ctls(struct cs40l26 *h)
{
	struct cs_dsp_coeff_ctl *ctl;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(cs40l26_ctls); i++) {
		ctl = cs40l26_ctl(h, cs40l26_ctls[i].name, cs40l26_ctls[i].alg);
		if (!ctl || ctl->len < cs40l26_ctls[i].min_len) {
			dev_err(h->dev, "firmware has no usable %s (alg 0x%x)\n",
				cs40l26_ctls[i].name, cs40l26_ctls[i].alg);
			return -ENOENT;
		}
		*(unsigned int *)((u8 *)&h->r + cs40l26_ctls[i].reg) = cs40l26_ctl_addr(ctl);
	}

	/* the write sequence the DSP replays when it wakes (stock cs40l26_pseq_init, :1712) */
	ctl = cs40l26_ctl(h, "POWER_ON_SEQUENCE", CS40L26_PM_ALGO_ID);
	if (!ctl || !ctl->enabled || (ctl->flags & WMFW_CTL_FLAG_VOLATILE) ||
	    (ctl->flags && (ctl->flags & (WMFW_CTL_FLAG_READABLE | WMFW_CTL_FLAG_WRITEABLE)) !=
			   (WMFW_CTL_FLAG_READABLE | WMFW_CTL_FLAG_WRITEABLE))) {
		dev_err(h->dev, "firmware has no usable POWER_ON_SEQUENCE\n");
		return -ENOENT;
	}
	h->wseq.ctl = ctl;
	ret = cs_dsp_wseq_init(&h->dsp, &h->wseq, 1);
	if (ret)
		dev_err(h->dev, "POWER_ON_SEQUENCE not understood: %d\n", ret);
	return ret;
}

static int cs40l26_dsp_config(struct cs40l26 *h)
{
	bool a_part = h->devid == CS40L26_DEVID_A || h->devid == CS40L26_DEVID_L27_A;
	unsigned int val, state, nwaves, owt;
	int ret;

	/* checks and lookups only: nothing is written if one fails */
	ret = cs40l26_fw_check(h);
	if (!ret)
		ret = cs40l26_coeff_versions(h);
	if (!ret && verify)
		ret = cs40l26_verify(h);
	if (!ret)
		ret = cs40l26_find_ctls(h);
	if (ret)
		return ret;

	/*
	 * stock cs40l26_change_fw_control_defaults (:5289, from :5430): the DT's
	 * standby and active timeouts, while the core is still stopped
	 */
	ret = cs40l26_write(h, h->r.pm_ticks + 16, CS40L26_STDBY_TICKS);
	if (!ret)
		ret = cs40l26_write(h, h->r.pm_ticks + 20, 0);
	if (!ret)
		ret = cs40l26_write(h, h->r.pm_ticks + 24, CS40L26_ACTIVE_TICKS);
	if (!ret)
		ret = cs40l26_write(h, h->r.pm_ticks + 28, 0);
	if (ret)
		return ret;

	/* stock cs40l26_dsp_config (:4861) from here */
	ret = cs40l26_update(h, CS40L26_PWRMGT_CTL, CS40L26_MEM_RDY, CS40L26_MEM_RDY, NULL);
	if (!ret)
		ret = cs40l26_write(h, h->r.call_ram_init, 1);
	if (ret)
		return ret;

	/* stock cs40l26_update_reg_defaults_via_pseq (:1805-1832) */
	ret = cs40l26_wseq(h, CS40L26_NGATE1_INPUT, 0x35, CS_DSP_WSEQ_L16, true);
	if (!ret)
		ret = cs40l26_wseq(h, CS40L26_MIXER_NGATE_CH1_CFG, 0x00010003, CS_DSP_WSEQ_FULL, true);
	if (!ret)
		ret = cs40l26_wseq(h, CS40L26_TST_DAC_MSM_CONFIG, 0x1133, CS_DSP_WSEQ_H16, true);
	/* stock cs40l26_handle_errata (:4798): exploration mode on, the first entry only */
	if (!ret)
		ret = cs40l26_wseq(h, CS40L26_PLL_REFCLK_DETECT_0, 0, CS_DSP_WSEQ_FULL, false);
	if (ret)
		return ret;

	/* stock cs40l26_dsp_start (:602-638), then PREVENT_HIBERNATE (:4927) */
	ret = cs40l26_read(h, CS40L26_A1_DSP_REQ_ACTIVE, &val);
	if (ret)
		return ret;
	if (val & BIT(0))
		dev_warn(h->dev, "REQ ACTIVE is 0x%x\n", val);
	ret = cs40l26_write(h, CS40L26_DSP1_CCM_CORE_CONTROL, CS40L26_CCM_CORE_START);
	if (ret)
		return ret;
	h->state_reg = h->r.pm_state;	/* from now on the firmware's (cs40l26_dsp_state_get) */
	ret = cs40l26_state(h, h->state_reg, &state);
	if (ret)
		return ret;
	if (state != CS40L26_DSP_STATE_ACTIVE && state != CS40L26_DSP_STATE_STANDBY) {
		dev_err(h->dev, "DSP core not woken (state %u)\n", state);
		return -EINVAL;
	}
	ret = cs40l26_prevent_hibernate(h, h->state_reg);
	if (ret)
		return ret;

	ret = cs40l26_read(h, h->r.halo_state, &val);
	if (ret)
		return ret;
	if (val != CS40L26_DSP_HALO_STATE_RUN) {
		dev_err(h->dev, "firmware in unexpected state: 0x%x\n", val);
		return -EIO;
	}

	/* stock :4949: the error interrupts unmasked (the line itself is not used here) */
	ret = cs40l26_irq_mask(h, CS40L26_IRQ1_UNMASK_ERRORS, 0);
	/* stock cs40l26_wksrc_config (:4184): SPI and, on A parts, GPIO2-4 wakes masked */
	if (!ret)
		ret = cs40l26_irq_mask(h, CS40L26_IRQ1_WKSRC_MASK, CS40L26_IRQ1_WKSRC_SPI |
				       (a_part ? CS40L26_IRQ1_WKSRC_GPIO2_4 : 0));
	/* stock cs40l26_gpio_config (:4211) */
	if (!ret)
		ret = cs40l26_irq_mask(h, CS40L26_IRQ1_GPIO_MASK, a_part ? CS40L26_IRQ1_GPIO2_4 : 0);
	if (ret)
		return ret;

	/*
	 * stock cs40l26_bst_ipk_config (:4672): the default 4.5 A. Stock's
	 * bst_dcm_config, handle_dbc_defaults and zero_cross_config write nothing
	 * with the r0s DT, nor do the F0/REDC parts of calib_device_tree_config.
	 */
	ret = cs40l26_write(h, CS40L26_BST_IPK_CTL, CS40L26_BST_IPK_STOCK);
	if (!ret)
		ret = cs40l26_wseq(h, CS40L26_BST_IPK_CTL, CS40L26_BST_IPK_STOCK, CS_DSP_WSEQ_L16, true);
	if (!ret)
		ret = cs40l26_irq_mask(h, CS40L26_IRQ1_BST_IPK_FLAG, 0);
	if (ret)
		return ret;

	/* stock calib_device_tree_config (:4579): Q 0, boost 11 V, its limit on */
	ret = cs40l26_write(h, h->r.q_stored, 0);
	if (!ret)
		ret = cs40l26_write(h, CS40L26_VBST_CTL_1, CS40L26_VBST_STOCK);
	if (!ret)
		ret = cs40l26_wseq(h, CS40L26_VBST_CTL_1, CS40L26_VBST_STOCK, CS_DSP_WSEQ_L16, true);
	if (!ret)
		ret = cs40l26_update(h, CS40L26_VBST_CTL_2, CS40L26_BST_CTL_LIM_EN,
				     CS40L26_BST_CTL_LIM_EN, &val);
	if (!ret)
		ret = cs40l26_wseq(h, CS40L26_VBST_CTL_2, val, CS_DSP_WSEQ_FULL, true);
	if (ret)
		return ret;

	/* stock cs40l26_brownout_prevention_init (:4244): VBBR/VPBR off, the value kept */
	ret = cs40l26_read(h, CS40L26_BLOCK_ENABLES2, &val);
	if (!ret)
		ret = cs40l26_wseq(h, CS40L26_BLOCK_ENABLES2, val, CS_DSP_WSEQ_FULL, true);
	if (ret)
		return ret;

	/* stock :5035 */
	ret = cs40l26_write(h, h->r.timeout, 0);
	if (ret)
		return ret;

	/* stock cs40l26_asp_config (:4504): DSP1 RX1/RX5 from ASP RX1/RX2 */
	ret = cs40l26_write(h, CS40L26_DSP1RX1_INPUT, 0x08);
	if (!ret)
		ret = cs40l26_write(h, CS40L26_DSP1RX5_INPUT, 0x09);
	if (!ret)
		ret = cs40l26_wseq(h, CS40L26_DSP1RX1_INPUT, 0x08, CS_DSP_WSEQ_L16, true);
	if (!ret)
		ret = cs40l26_wseq(h, CS40L26_DSP1RX5_INPUT, 0x09, CS_DSP_WSEQ_L16, true);
	if (ret)
		return ret;

	ret = cs40l26_read(h, h->r.nwaves, &nwaves);
	if (!ret)
		ret = cs40l26_read(h, h->r.owt_nwaves, &owt);
	/* stock cs40l26_owt_setup (:4701) and the compensation flags (:5064), both as stock */
	if (!ret)
		ret = cs40l26_write(h, h->r.owt_next, 0xffffff);
	if (!ret)
		ret = cs40l26_write(h, h->r.comp, 0);
	if (ret)
		return ret;

	/* "BUZZ_EFFECTS1_BUZZ_xxx are initially populated by contents of OTP" (stock :1898) */
	ret = cs40l26_read(h, h->r.buzz + CS40L26_BUZZGEN_SLOT * 12, &h->otp_hz);
	if (!ret)
		ret = cs40l26_read(h, h->r.buzz + CS40L26_BUZZGEN_SLOT * 12 + 4, &val);
	if (ret)
		return ret;
	dev_info(h->dev, "buzz slot 1 from OTP: %u Hz, level 0x%x\n", h->otp_hz, val);
	if (h->otp_hz < CS40L26_BUZZ_HZ_MIN || h->otp_hz > CS40L26_BUZZ_HZ_MAX)
		h->otp_hz = CS40L26_BUZZ_HZ_DEFAULT;

	/* the message queue's base, length and read pointer (stock :715-729), once */
	ret = cs40l26_read(h, h->r.queue, &h->q_base);
	if (!ret)
		ret = cs40l26_read(h, h->r.queue + 4, &h->q_len);
	if (!ret)
		ret = cs40l26_read(h, h->r.queue + 12, &h->q_rd);
	if (ret)
		return ret;
	if (!cs40l26_queue_ok(h)) {
		dev_warn(h->dev, "message queue 0x%x+%u (read 0x%x) not in XM or the DSP mailboxes: not drained\n",
			 h->q_base, h->q_len, h->q_rd);
		h->q_len = 0;
	}

	dev_info(h->dev, "firmware running, %u RAM waveforms (%u OWT)\n", nwaves, owt);
	return 0;
}

static int cs40l26_post_run(struct cs_dsp *dsp)
{
	return cs40l26_dsp_config(container_of(dsp, struct cs40l26, dsp));
}

static const struct cs_dsp_client_ops cs40l26_client_ops = {
	.post_run = cs40l26_post_run,
};

/*
 * The files must be what both Samsung's loader and cs_dsp take, so that
 * neither the download nor cs_dsp's parsing can fail half-way once the ROM
 * is stopped, and nothing is written that stock would not write:
 * .wmfw: cl_dsp_header_parse (cl_dsp.c:940-960), word-aligned (:1009), the
 * block types of :1024-1066 (no absolute register writes); cs_dsp_load's own
 * header and block bounds, and 4-byte aligned blocks for its raw writes.
 */
static int cs40l26_wmfw_check(struct cs40l26 *h, const struct firmware *fw)
{
	const struct wmfw_header *hdr = (const void *)fw->data;
	size_t pos;

	if (fw->size < sizeof(*hdr) || memcmp(hdr->magic, "WMFW", 4) || hdr->ver != 3 ||
	    hdr->core != WMFW_HALO || le16_to_cpu(hdr->rev) != 0x0300 || fw->size % 4 ||
	    le32_to_cpu(hdr->len) > fw->size ||
	    le32_to_cpu(hdr->len) != sizeof(*hdr) + sizeof(struct wmfw_adsp2_sizes) +
				      sizeof(struct wmfw_footer)) {
		dev_err(h->dev, "cs40l26.wmfw: not a HALO WMFW v3 file stock loads\n");
		return -EINVAL;
	}
	for (pos = le32_to_cpu(hdr->len); pos < fw->size;) {
		const struct wmfw_region *r = (const void *)(fw->data + pos);
		unsigned int type, off, len;

		if (fw->size - pos < sizeof(*r) ||
		    le32_to_cpu(r->len) > fw->size - pos - sizeof(*r)) {
			dev_err(h->dev, "cs40l26.wmfw: truncated at %zu\n", pos);
			return -EINVAL;
		}
		type = le32_to_cpu(r->offset) >> 24;	/* as cs_dsp_load */
		off = le32_to_cpu(r->offset) & 0xffffff;
		len = le32_to_cpu(r->len);

		switch (type) {
		case WMFW_INFO_TEXT:
		case WMFW_ALGORITHM_DATA:
			break;
		case WMFW_HALO_PM_PACKED:	/* 5 bytes a word */
		case WMFW_HALO_XM_PACKED:	/* 3 bytes a word */
		case WMFW_HALO_YM_PACKED:
		case WMFW_ADSP2_XM:
		case WMFW_ADSP2_YM:
			if (len % 4 || (type == WMFW_HALO_PM_PACKED && (off * 5) % 4) ||
			    (type != WMFW_HALO_PM_PACKED && type >= WMFW_HALO_XM_PACKED && (off * 3) % 4)) {
				dev_err(h->dev, "cs40l26.wmfw: unaligned block at %zu\n", pos);
				return -EINVAL;
			}
			break;
		default:
			dev_err(h->dev, "cs40l26.wmfw: block type 0x%x, which stock refuses\n", type);
			return -EINVAL;
		}
		pos += sizeof(*r) + len;
	}
	return 0;
}

/*
 * .bin: stock's header rules (cl_dsp.c:300-330: 16-byte header, format 1 or
 * later, API 0x030000 or 0x000500, an ADSP2 or HALO core), word-aligned
 * (:430), the block types of :487-553; cs_dsp_load_coeff's format 1-3 and
 * bounds, and 4-byte aligned offsets and lengths (stock and cs_dsp agree on
 * a packed block's address only then).
 */
static int cs40l26_bin_check(struct cs40l26 *h, const char *name, const struct firmware *fw)
{
	const struct wmfw_coeff_hdr *hdr = (const void *)fw->data;
	unsigned int format, api, core;
	size_t pos;

	if (fw->size <= sizeof(*hdr) || memcmp(hdr->magic, "WMDR", 4) ||
	    le32_to_cpu(hdr->len) != sizeof(*hdr) || fw->size % 4)
		return -EINVAL;
	format = le32_to_cpu(hdr->ver) >> 24;		/* = be32_to_cpu(hdr->rev) & 0xff */
	api = le32_to_cpu(hdr->core_ver) & 0xffffff;
	core = le32_to_cpu(hdr->core_ver) >> 24;
	if (format < 1 || format > 3 || (api != 0x030000 && api != 0x000500) ||
	    (core != 2 && core != WMFW_HALO)) {
		dev_err(h->dev, "%s: format %u, API 0x%06x, core %u: not one stock loads\n",
			name, format, api, core);
		return -EINVAL;
	}
	for (pos = sizeof(*hdr); pos < fw->size;) {
		const struct wmfw_coeff_item *b = (const void *)(fw->data + pos);
		unsigned int type, len;

		if (fw->size - pos < sizeof(*b) || le32_to_cpu(b->len) > fw->size - pos - sizeof(*b)) {
			dev_err(h->dev, "%s: truncated at %zu\n", name, pos);
			return -EINVAL;
		}
		type = le16_to_cpu(b->type);
		len = le32_to_cpu(b->len);

		switch (type) {
		case WMFW_NAME_TEXT << 8:
		case WMFW_INFO_TEXT << 8:
			break;
		case WMFW_ADSP2_XM:
		case WMFW_HALO_XM_PACKED:
		case WMFW_ADSP2_YM:
		case WMFW_HALO_YM_PACKED:
			if (len % 4 || le16_to_cpu(b->offset) % 4) {
				dev_err(h->dev, "%s: unaligned block at %zu\n", name, pos);
				return -EINVAL;
			}
			break;
		default:
			dev_err(h->dev, "%s: block type 0x%x, which stock refuses\n", name, type);
			return -EINVAL;
		}
		pos += ALIGN(sizeof(*b) + len, 4);
	}
	return 0;
}

/*
 * Stock loads each coefficient file on its own (cs40l26_coeff_load, :5249);
 * cs_dsp_power_up takes one, so the files are joined: the first file's
 * 16-byte header, then every file's blocks (all 4-byte aligned).
 */
static u8 *cs40l26_coeffs(struct cs40l26 *h, size_t *size)
{
	const struct firmware *fw[ARRAY_SIZE(cs40l26_coeff_files)] = { };
	size_t total = sizeof(struct wmfw_coeff_hdr), pos = 0;
	bool any = false;
	u8 *buf;
	int i;

	for (i = 0; i < ARRAY_SIZE(cs40l26_coeff_files); i++) {
		if (firmware_request_nowarn(&fw[i], cs40l26_coeff_files[i], h->dev))
			continue;
		/* stock goes on without a file it cannot load (:5274) */
		if (cs40l26_bin_check(h, cs40l26_coeff_files[i], fw[i])) {
			dev_warn(h->dev, "%s skipped\n", cs40l26_coeff_files[i]);
			release_firmware(fw[i]);
			fw[i] = NULL;
			continue;
		}
		total += fw[i]->size - sizeof(struct wmfw_coeff_hdr);
		any = true;
	}
	if (!any) {
		*size = 0;
		return NULL;
	}

	buf = kvzalloc(total, GFP_KERNEL);
	for (i = 0; i < ARRAY_SIZE(cs40l26_coeff_files); i++) {
		if (!fw[i])
			continue;
		if (buf && !pos) {
			memcpy(buf, fw[i]->data, fw[i]->size);
			pos = fw[i]->size;
		} else if (buf) {
			memcpy(buf + pos, fw[i]->data + sizeof(struct wmfw_coeff_hdr),
			       fw[i]->size - sizeof(struct wmfw_coeff_hdr));
			pos += fw[i]->size - sizeof(struct wmfw_coeff_hdr);
		}
		dev_info(h->dev, "%s: %zu bytes\n", cs40l26_coeff_files[i], fw[i]->size);
		release_firmware(fw[i]);
	}
	*size = pos;
	return buf ?: ERR_PTR(-ENOMEM);
}

static int cs40l26_boot_ram(struct cs40l26 *h, const struct firmware *wmfw)
{
	struct firmware coeff = { };
	u8 *coeffs;
	int ret;

	ret = cs40l26_wmfw_check(h, wmfw);
	if (ret)
		return ret;
	coeffs = cs40l26_coeffs(h, &coeff.size);
	if (IS_ERR(coeffs))
		return PTR_ERR(coeffs);
	coeff.data = coeffs;

	/* stock cs40l26_fw_swap (:5513): end the ROM's power-on sequence */
	ret = cs40l26_write(h, CS40L26_A1_ROM_PSEQ_END, 0x00ff0000);
	if (!ret)
		ret = cs40l26_pre_config(h);

	/* the download; then cs_dsp_run calls cs40l26_dsp_config, which starts the core */
	if (!ret)
		ret = cs_dsp_power_up(&h->dsp, wmfw, "cs40l26.wmfw", coeffs ? &coeff : NULL,
				      "cs40l26.bin", "cs40l26");
	if (!ret) {
		h->coeff = coeffs;
		h->coeff_size = coeff.size;
		h->wmfw = wmfw;
		ret = cs_dsp_run(&h->dsp);
		h->coeff = NULL;
		h->wmfw = NULL;
	}
	kvfree(coeffs);
	return ret;
}

/* --- playback */

/*
 * The firmware's message queue (stock cs40l26_mbox_buffer_read, :707-775, reads base, length,
 * write and read pointers each time). Base and length are the firmware's and do not change once
 * it runs, and only the host moves the read pointer: they are read once at the end of the boot,
 * and each drain reads the write pointer alone.
 */
static void cs40l26_queue_drain(struct cs40l26 *h)
{
	unsigned int wt, val;
	int i;

	if (!h->q_len)
		return;
	for (i = 0; i < 16; i++) {
		if (cs40l26_read(h, h->r.queue + 8, &wt) || wt == h->q_rd)
			return;
		if (wt < h->q_base || wt > h->q_base + (h->q_len - 1) * 4 || wt % 4) {
			dev_warn(h->dev, "message queue write pointer 0x%x out of its queue: not drained\n", wt);
			h->q_len = 0;
			return;
		}
		if (cs40l26_read(h, h->q_rd, &val))
			return;
		/* stock cs40l26_handle_mbox_buffer (:776) */
		if ((val & GENMASK(28, 24)) == CS40L26_MBOX_PANIC)
			dev_err(h->dev, "DSP PANIC, error condition 0x%06x\n", val & 0xffffff);
		else
			dev_dbg(h->dev, "mailbox message 0x%08x\n", val);
		h->q_rd = h->q_rd == h->q_base + (h->q_len - 1) * 4 ? h->q_base : h->q_rd + 4;
		if (cs40l26_write(h, h->r.queue_rd, h->q_rd))
			return;
	}
}

/* after the starts, off the path to the motor: the error flags, then the queue */
static void cs40l26_after_start(struct cs40l26 *h)
{
	unsigned int eint;

	if (cs40l26_read(h, CS40L26_IRQ1_EINT_1, &eint))
		return;
	if (eint & CS40L26_IRQ1_ERRORS) {
		if (!h->error)
			dev_err(h->dev, "chip error flags 0x%08x: no more effects until reboot\n", eint);
		h->error = true;
	}
	cs40l26_queue_drain(h);
}

/* PREVENT_HIBERNATE and its state reads only when the chip was let hibernate (stock: pm_runtime) */
static int cs40l26_wake(struct cs40l26 *h)
{
	int ret;

	/* an idle work already running waits for the lock, then finds idle_at ahead */
	h->idle_at = jiffies + msecs_to_jiffies(CS40L26_IDLE_MS + 60000);
	cancel_delayed_work(&h->idle_work);
	if (h->awake)
		return 0;
	h->waking = true;
	ret = cs40l26_prevent_hibernate(h, h->state_reg);
	h->waking = false;
	if (!ret) {
		h->awake = true;
		WRITE_ONCE(h->st.wakes, h->st.wakes + 1);
	}
	return ret;
}

/* a buzz slot or control word, written only when it is not already that value */
static int cs40l26_write_cached(struct cs40l26 *h, unsigned int reg, unsigned int val,
				unsigned int *cache)
{
	int ret;

	if (*cache == val)
		return 0;
	*cache = CS40L26_UNKNOWN;
	ret = cs40l26_write(h, reg, val);
	if (!ret)
		*cache = val;
	return ret;
}

/*
 * One effect. The path to the motor is the changed buzz slot words, TIMEOUT_MS and the trigger;
 * *on is when the trigger was written. *ms is the length played: at least one period of the buzz
 * (the OTP's frequency), in stock's 4 ms steps rounded up, so the shortest ticks are felt.
 */
static int cs40l26_start(struct cs40l26 *h, const struct cs40l26_effect *e, unsigned int *ms,
			 ktime_t *on)
{
	unsigned int hz = h->otp_hz, units;
	int ret;

	*ms = e->ms;
	ret = cs40l26_wake(h);
	if (ret)
		return ret;

	if (h->mode == CS40L26_ROM)
		return cs40l26_mbox_at(h, CS40L26_ROM_INDEX_START +
				       min_t(unsigned int, rom_index,
					     CS40L26_ROM_INDEX_END - CS40L26_ROM_INDEX_START), on);

	if (h->error)
		return -EIO;
	if (!e->level)
		return 0;
	if (buzz_hz)
		hz = clamp(buzz_hz, CS40L26_BUZZ_HZ_MIN, CS40L26_BUZZ_HZ_MAX);
	units = max(e->ms / 4, DIV_ROUND_UP(1000000 / hz, 4000));
	*ms = max(e->ms, units * 4);

	/*
	 * Stock cs40l26_buzzgen_set (:1893) on slot 1, then vibe_start_worker (:2154-2195).
	 * Stock writes TIMEOUT_MS and SOURCE_INVERT for each effect, but the chip keeps such
	 * words through hibernation: stock sets the slot once at upload (:3514, in its upload
	 * worker, :3553-3783) and plays it later, after its own wake (:2129). So a word that
	 * already holds the value is not written again. SOURCE_INVERT stays 0.
	 */
	ret = cs40l26_write_cached(h, h->r.buzz + CS40L26_BUZZGEN_SLOT * 12, hz, &h->slot_hz);
	if (!ret)
		ret = cs40l26_write_cached(h, h->r.buzz + CS40L26_BUZZGEN_SLOT * 12 + 4, e->level,
					   &h->slot_level);
	if (!ret)
		ret = cs40l26_write_cached(h, h->r.buzz + CS40L26_BUZZGEN_SLOT * 12 + 8, units,
					   &h->slot_units);
	if (!ret)
		ret = cs40l26_write_cached(h, h->r.timeout, *ms, &h->timeout_ms);
	if (!ret)
		ret = cs40l26_write_cached(h, h->r.invert, 0, &h->invert);
	if (!ret)
		ret = cs40l26_mbox_at(h, CS40L26_BUZZGEN_INDEX_START + CS40L26_BUZZGEN_SLOT, on);
	return ret;
}

/* after an effect, stopped or not, the DSP may hibernate again */
static void cs40l26_idle_later(struct cs40l26 *h, unsigned int ms)
{
	unsigned long delay = msecs_to_jiffies(ms + CS40L26_IDLE_MS);

	h->idle_at = jiffies + delay;
	mod_delayed_work(h->wq, &h->idle_work, delay);
}

static void cs40l26_stop_now(struct cs40l26 *h)
{
	if (!h->playing)
		return;
	cs40l26_mbox(h, CS40L26_MBOX_STOP_PLAYBACK);
	h->playing = false;
	cs40l26_idle_later(h, 0);
}

/*
 * A stop requested at t. The effect then plays as long as it was asked to
 * (t - the time of its play request), counted from when it really started:
 * over i2c-gpio a start takes several ms, and a stop sent right after it
 * would cut a tap to nothing. Never sooner than stock's delay before a stop
 * (:2244-2257). An effect asked to play its whole length ends by TIMEOUT_MS.
 */
static void cs40l26_stop(struct cs40l26 *h, int id, ktime_t t)
{
	s64 asked, wait;

	/* the input core also stops an effect that is not playing when it erases it */
	if (!h->playing || id != h->cur_id)
		return;
	asked = ktime_ms_delta(t, h->req_t);
	if (asked >= h->cur_ms)
		return;
	asked = max_t(s64, asked, CS40L26_STOP_DELAY_MS);
	wait = asked - ktime_ms_delta(ktime_get(), h->start_t);
	if (wait > 0)
		msleep(min_t(s64, wait, CS40L26_STOP_WAIT_MAX_MS));
	cs40l26_stop_now(h);
}

static void cs40l26_idle_work(struct work_struct *work)
{
	struct cs40l26 *h = container_of(to_delayed_work(work), struct cs40l26, idle_work);

	mutex_lock(&h->lock);
	if (time_before(jiffies, h->idle_at) || (h->mode != CS40L26_RAM && h->mode != CS40L26_ROM)) {
		mutex_unlock(&h->lock);
		return;		/* a newer effect, or no healthy chip to talk to */
	}
	h->playing = false;	/* the effect has ended by itself */
	if (h->awake) {
		/* as the stock driver: written, not waited for */
		cs40l26_write(h, CS40L26_DSP_VIRTUAL1_MBOX_1, CS40L26_MBOX_ALLOW_HIBER);
		h->awake = false;
	}
	mutex_unlock(&h->lock);
}

static bool cs40l26_pop(struct cs40l26 *h, struct cs40l26_req *r)
{
	unsigned long flags;
	bool got;

	spin_lock_irqsave(&h->req_lock, flags);
	got = h->req_out != h->req_in;
	if (got)
		*r = h->req[h->req_out++ % CS40L26_REQS];
	spin_unlock_irqrestore(&h->req_lock, flags);
	return got;
}

static void cs40l26_stat_start(struct cs40l26 *h, ktime_t req, ktime_t on)
{
	unsigned long us = ktime_us_delta(on, req);

	h->st.lat[h->st.starts % CS40L26_LAT_RING] = min_t(unsigned long, us, U32_MAX);
	WRITE_ONCE(h->st.starts, h->st.starts + 1);
	WRITE_ONCE(h->st.lat_sum_us, h->st.lat_sum_us + us);
	if (us > h->st.lat_max_us)
		WRITE_ONCE(h->st.lat_max_us, us);
	if (!h->st.lat_min_us || us < h->st.lat_min_us)
		WRITE_ONCE(h->st.lat_min_us, us);
}

static void cs40l26_play_work(struct work_struct *work)
{
	struct cs40l26 *h = container_of(work, struct cs40l26, play_work);
	struct cs40l26_effect e;
	struct cs40l26_req r;
	bool started = false;
	unsigned int ms;
	ktime_t on;

	mutex_lock(&h->lock);
	while (cs40l26_pop(h, &r)) {
		if (h->mode != CS40L26_RAM && h->mode != CS40L26_ROM)
			continue;
		if (!r.play) {
			cs40l26_stop(h, r.id, r.t);
			continue;
		}
		e = h->effects[r.id];
		if (!e.used)
			continue;
		on = 0;
		if (!cs40l26_start(h, &e, &ms, &on)) {
			h->playing = true;
			h->cur_id = r.id;
			h->req_t = r.t;
			h->start_t = on ?: ktime_get();
			h->cur_ms = ms;
			cs40l26_idle_later(h, ms);
			if (on)
				cs40l26_stat_start(h, r.t, on);
		} else if (h->awake) {
			cs40l26_idle_later(h, 0);
		}
		started = true;
	}
	if (started && h->mode == CS40L26_RAM)
		cs40l26_after_start(h);
	mutex_unlock(&h->lock);
}

/* --- force feedback: FF_RUMBLE and FF_PERIODIC become one buzz of the effect's length */
static int cs40l26_upload(struct input_dev *input, struct ff_effect *effect, struct ff_effect *old)
{
	struct cs40l26 *h = input_get_drvdata(input);
	unsigned int ms = effect->replay.length, mag;
	unsigned int lmax = min(level_max, 0xffU), longest = clamp(max_ms, 4U, 65535U);
	struct cs40l26_effect e = { .used = true };

	if (effect->id < 0 || effect->id >= CS40L26_MAX_EFFECTS)
		return -EINVAL;

	switch (effect->type) {
	case FF_RUMBLE:
		mag = max_t(unsigned int, effect->u.rumble.strong_magnitude,
			    effect->u.rumble.weak_magnitude / 2);
		e.level = DIV_ROUND_CLOSEST(mag * lmax, 0xffff);
		break;
	case FF_PERIODIC:
		mag = abs(effect->u.periodic.magnitude);
		e.level = DIV_ROUND_CLOSEST(min(mag, 0x7fffU) * lmax, 0x7fff);
		/*
		 * The period is not used: feedbackd always asks for 10 ms (100 Hz),
		 * while the motor is driven best near its own frequency (buzz_hz).
		 */
		break;
	default:
		return -EINVAL;
	}
	/* stock's lengths are u16 ms (TIMEOUT_MS, cs40l26_vibe_start_worker) */
	e.ms = clamp(ms ? ms : longest, 4U, longest);

	mutex_lock(&h->lock);
	h->effects[effect->id] = e;
	mutex_unlock(&h->lock);
	return 0;
}

static int cs40l26_erase(struct input_dev *input, int id)
{
	struct cs40l26 *h = input_get_drvdata(input);

	if (id < 0 || id >= CS40L26_MAX_EFFECTS)
		return -EINVAL;
	mutex_lock(&h->lock);
	h->effects[id].used = false;
	mutex_unlock(&h->lock);
	return 0;
}

/*
 * Called with the input device's event lock held: the request is queued in
 * order (a full ring drops its oldest) and the chip is reached from play_work.
 */
static int cs40l26_playback(struct input_dev *input, int id, int value)
{
	struct cs40l26 *h = input_get_drvdata(input);
	unsigned long flags;

	if (id < 0 || id >= CS40L26_MAX_EFFECTS)
		return -EINVAL;
	spin_lock_irqsave(&h->req_lock, flags);
	if (h->req_in - h->req_out == CS40L26_REQS)
		h->req_out++;
	h->req[h->req_in % CS40L26_REQS] = (struct cs40l26_req){ id, value > 0, ktime_get() };
	h->req_in++;
	spin_unlock_irqrestore(&h->req_lock, flags);
	queue_work(h->wq, &h->play_work);
	return 0;
}

static void cs40l26_close(struct input_dev *input)
{
	struct cs40l26 *h = input_get_drvdata(input);

	flush_work(&h->play_work);
	mutex_lock(&h->lock);
	cs40l26_stop_now(h);
	mutex_unlock(&h->lock);
}

static int cs40l26_input(struct cs40l26 *h)
{
	struct input_dev *input;
	struct ff_device *ff;
	int ret;

	input = devm_input_allocate_device(h->dev);
	if (!input)
		return -ENOMEM;
	input->name = "cs40l26 haptics";
	input->id.bustype = BUS_I2C;
	input->dev.parent = h->dev;
	input->close = cs40l26_close;
	input_set_drvdata(input, h);
	input_set_capability(input, EV_FF, FF_RUMBLE);
	input_set_capability(input, EV_FF, FF_PERIODIC);
	input_set_capability(input, EV_FF, FF_SINE);

	ret = input_ff_create(input, CS40L26_MAX_EFFECTS);
	if (ret)
		return ret;
	ff = input->ff;
	ff->upload = cs40l26_upload;
	ff->erase = cs40l26_erase;
	ff->playback = cs40l26_playback;

	ret = input_register_device(input);
	if (!ret)
		h->input = input;
	return ret;
}

/* --- probe */
static void cs40l26_boot_work(struct work_struct *work)
{
	struct cs40l26 *h = container_of(work, struct cs40l26, boot_work);
	const struct firmware *wmfw = NULL;
	enum cs40l26_mode mode = CS40L26_ROM;
	int ret = 0;

	if (firmware && !firmware_request_nowarn(&wmfw, "cs40l26.wmfw", h->dev)) {
		dev_info(h->dev, "cs40l26.wmfw: %zu bytes, loading it into the DSP\n", wmfw->size);
		mutex_lock(&h->lock);
		ret = cs40l26_boot_ram(h, wmfw);
		mutex_unlock(&h->lock);
		release_firmware(wmfw);
		mode = CS40L26_RAM;
	} else {
		dev_info(h->dev, "no cs40l26.wmfw: ROM effects only\n");
	}

	/* the mode first, so that no request in the first moments is dropped */
	mutex_lock(&h->lock);
	h->mode = ret ? CS40L26_FAILED : mode;
	mutex_unlock(&h->lock);
	if (!ret)
		ret = cs40l26_input(h);
	mutex_lock(&h->lock);
	if (ret)
		h->mode = CS40L26_FAILED;
	if (h->awake)
		cs40l26_idle_later(h, 0);
	mutex_unlock(&h->lock);
	if (ret)
		dev_err(h->dev, "boot failed (%d): no haptics until the next boot\n", ret);
	else
		dev_info(h->dev, "haptics ready: %s firmware\n", cs40l26_mode_names[h->mode]);
}

static ssize_t firmware_mode_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct cs40l26 *h = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", cs40l26_mode_names[READ_ONCE(h->mode)]);
}
static DEVICE_ATTR_RO(firmware_mode);

/*
 * Host-side counters, for bus tests: effects started, I2C transfers retried (a NAK or a bus
 * error each) other than while waking the chip, mailbox polls before the DSP's ack, wakes
 * from hibernation, the transfers retried while waking it, and the time from the play
 * request to the trigger written.
 */
static ssize_t stats_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct cs40l26 *h = dev_get_drvdata(dev);
	unsigned long n = READ_ONCE(h->st.starts);

	return sysfs_emit(buf,
			  "starts %lu retries %lu polls %lu wakes %lu wake_retries %lu latency_us min %lu avg %lu max %lu\n",
			  n, READ_ONCE(h->st.retries), READ_ONCE(h->st.polls), READ_ONCE(h->st.wakes),
			  READ_ONCE(h->st.wake_retries),
			  READ_ONCE(h->st.lat_min_us), n ? READ_ONCE(h->st.lat_sum_us) / n : 0,
			  READ_ONCE(h->st.lat_max_us));
}

/* any write sets them to 0 */
static ssize_t stats_store(struct device *dev, struct device_attribute *attr, const char *buf,
			   size_t count)
{
	struct cs40l26 *h = dev_get_drvdata(dev);

	mutex_lock(&h->lock);
	memset(&h->st, 0, sizeof(h->st));
	mutex_unlock(&h->lock);
	return count;
}
static DEVICE_ATTR_RW(stats);

/* the latest start latencies, us, oldest first */
static ssize_t latencies_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct cs40l26 *h = dev_get_drvdata(dev);
	unsigned long n, i;
	int len = 0;

	mutex_lock(&h->lock);
	n = h->st.starts;
	for (i = n > CS40L26_LAT_RING ? n - CS40L26_LAT_RING : 0; i < n; i++)
		len += sysfs_emit_at(buf, len, "%u%c", h->st.lat[i % CS40L26_LAT_RING],
				     i + 1 < n ? ' ' : '\n');
	mutex_unlock(&h->lock);
	return len;
}
static DEVICE_ATTR_RO(latencies);

static struct attribute *cs40l26_attrs[] = {
	&dev_attr_firmware_mode.attr,
	&dev_attr_stats.attr,
	&dev_attr_latencies.attr,
	NULL
};
ATTRIBUTE_GROUPS(cs40l26);

static const struct regmap_config cs40l26_regmap = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
	.val_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = CS40L26_MAX_REG,
	.max_raw_write = 32,		/* stock: CL_DSP_MAX_WLEN */
	.cache_type = REGCACHE_NONE,
};

/* reads only, for the log: what the chip reports before and after the reset pulse */
static void cs40l26_log_state(struct cs40l26 *h, const char *when)
{
	unsigned int id, rev, halo, refclk, dac;

	if (cs40l26_read(h, CS40L26_XM_FW_ID, &id) || cs40l26_read(h, CS40L26_XM_FW_REV, &rev) ||
	    cs40l26_read(h, CS40L26_A1_DSP_HALO_STATE, &halo) ||
	    cs40l26_read(h, CS40L26_REFCLK_INPUT, &refclk) ||
	    cs40l26_read(h, CS40L26_TST_DAC_MSM_CONFIG, &dac))
		return;
	dev_info(h->dev, "%s: firmware ID 0x%06x rev 0x%06x, HALO state %u, REFCLK_INPUT 0x%x, TST_DAC_MSM_CONFIG 0x%08x\n",
		 when, id, rev, halo, refclk, dac);
}

static int cs40l26_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct cs40l26 *h;
	unsigned int val = 0, id = 0, rev = 0, first = 0, refclk = 0, dac = 0;
	int ret, i, dat = -1;

	h = devm_kzalloc(dev, sizeof(*h), GFP_KERNEL);
	if (!h)
		return -ENOMEM;
	h->dev = dev;
	h->mode = CS40L26_BOOTING;
	h->state_reg = CS40L26_A1_PM_CUR_STATE;
	h->slot_hz = h->slot_level = h->slot_units = h->timeout_ms = h->invert = CS40L26_UNKNOWN;
	mutex_init(&h->lock);
	spin_lock_init(&h->req_lock);
	INIT_WORK(&h->boot_work, cs40l26_boot_work);
	INIT_WORK(&h->play_work, cs40l26_play_work);
	INIT_DELAYED_WORK(&h->idle_work, cs40l26_idle_work);
	i2c_set_clientdata(client, h);

	/* unbound (the boot bit-bangs for tens of seconds), ordered, frozen in suspend */
	h->wq = devm_alloc_ordered_workqueue(dev, "cs40l26-vibra", WQ_FREEZABLE);
	if (!h->wq)
		return -ENOMEM;

	h->regmap = devm_regmap_init_i2c(client, &cs40l26_regmap);
	if (IS_ERR(h->regmap))
		return PTR_ERR(h->regmap);

	/*
	 * Stock's probe (cs40l26.c:5926-5941): the reset line driven low, held
	 * for the minimum pulse width, then high, then the control port's ready
	 * delay (cs40l26.h:904-905), after which stock takes the chip to run its
	 * ROM. Stock's DT has the line GPIO_ACTIVE_HIGH, so 0 is the low level
	 * that holds the chip in reset (and stock's remove sets 0, :6066). The
	 * line is taken as it is first, so that the log can show the chip's
	 * state before the pulse. Without a reset line (a device instantiated by
	 * hand) the chip is taken as it is.
	 */
	h->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(h->reset))
		return dev_err_probe(dev, PTR_ERR(h->reset), "reset gpio\n");
	if (h->reset) {
		cs40l26_log_state(h, "before the reset pulse");
		/*
		 * On Exynos, direction_output writes DAT, then CON's function 1
		 * (pinctrl-samsung.c:684-700, :629-657), and returns 0; the
		 * value read back is the DAT register (:597-620).
		 */
		ret = gpiod_direction_output(h->reset, 0);
		if (ret)
			return dev_err_probe(dev, ret, "reset gpio low\n");
		dat = gpiod_get_value_cansleep(h->reset);
		usleep_range(CS40L26_MIN_RESET_PULSE_US, CS40L26_MIN_RESET_PULSE_US + 100);
		gpiod_set_value_cansleep(h->reset, 1);
		dev_info(dev, "reset pulse: line set to output low, read %d for 1.5 ms, then %d\n",
			 dat, gpiod_get_value_cansleep(h->reset));
	}
	usleep_range(CS40L26_CONTROL_PORT_READY_US, CS40L26_CONTROL_PORT_READY_US + 100);

	ret = cs40l26_read_stable(h, CS40L26_DEVID, &h->devid);
	if (ret)
		return dev_err_probe(dev, ret, "no answer\n");
	ret = cs40l26_read_stable(h, CS40L26_REVID, &h->revid);
	if (ret)
		return ret;
	h->devid &= CS40L26_DEVID_MASK;
	h->revid &= CS40L26_REVID_MASK;
	switch (h->devid) {
	case 0x40a260: case 0x40a26b: case 0x40a270: case 0x40a27b:
		break;
	default:
		return dev_err_probe(dev, -ENODEV, "device id 0x%06x\n", h->devid);
	}
	if (h->revid != 0xa1 && h->revid != 0xb0)
		return dev_err_probe(dev, -ENODEV, "revision 0x%02x\n", h->revid);

	ret = cs40l26_read_stable(h, CS40L26_BST_IPK_CTL, &val);
	if (ret)
		return ret;
	if (val > CS40L26_BST_IPK_STOCK)
		return dev_err_probe(dev, -EINVAL, "boost peak current 0x%x above stock's 0x%x\n",
				     val, CS40L26_BST_IPK_STOCK);

	/*
	 * The ROM must run: HALO state RUN at the ROM's address, as stock's
	 * pre-config requires (:655-662); it is given up to 100 ms after the
	 * pulse (stock's 100 tries, 1 ms apart). The XM firmware ID does not tell
	 * ROM from RAM: it sits in XM, and on the r0s it reads 0x1800d4 also with
	 * none of the writes of this driver's or stock's boot in the control
	 * registers or the ROM's EVENT_MAPs. Stock reads it only after its
	 * download (cs40l26_fw_upload, :5425-5434), as B4a does.
	 */
	for (i = 0; i < CS40L26_RETRIES; i++) {
		ret = cs40l26_read(h, CS40L26_A1_DSP_HALO_STATE, &val);
		if (ret)
			return ret;
		if (!i)
			first = val;
		if (val == CS40L26_DSP_HALO_STATE_RUN)
			break;
		usleep_range(CS40L26_RETRY_US, CS40L26_RETRY_US + 100);
	}
	ret = cs40l26_read_stable(h, CS40L26_XM_FW_ID, &id);
	if (!ret)
		ret = cs40l26_read_stable(h, CS40L26_XM_FW_REV, &rev);
	if (!ret)
		ret = cs40l26_read_stable(h, CS40L26_REFCLK_INPUT, &refclk);
	if (!ret)
		ret = cs40l26_read_stable(h, CS40L26_TST_DAC_MSM_CONFIG, &dac);
	if (ret)
		return ret;
	dev_info(dev, "%s: HALO state %u after %d reads (first %u), firmware ID 0x%06x rev 0x%06x, REFCLK_INPUT 0x%x, TST_DAC_MSM_CONFIG 0x%08x\n",
		 h->reset ? "after the reset pulse" : "no reset line", val,
		 min(i + 1, CS40L26_RETRIES), first, id, rev, refclk, dac);
	if (val != CS40L26_DSP_HALO_STATE_RUN)
		return dev_err_probe(dev, -ENODEV, "ROM firmware not running (HALO state %u)\n", val);
	/*
	 * Control registers, which the reset returns to their defaults: every
	 * probe of this driver and of stock's sets the open loop and hi-z below
	 * (:5953, :5973-5976), and every RAM boot puts hi-z in the power-on sequence
	 * (0x1133 in TST_DAC_MSM_CONFIG's high half, stock :1805-1832), which
	 * restores it at each wake; the ROM sets neither. One still set after
	 * the pulse: the pulse did not reset the chip, and what runs may be RAM
	 * firmware.
	 */
	if (h->reset && ((refclk & CS40L26_PLL_REFCLK_OPEN_LOOP) || (dac & CS40L26_SPK_DEFAULT_HIZ)))
		return dev_err_probe(dev, -EBUSY,
				     "REFCLK_INPUT 0x%x, TST_DAC_MSM_CONFIG 0x%08x keep an earlier boot's writes: the reset pulse did not reset the chip\n",
				     refclk, dac);
	/*
	 * Without a reset line, the RAM firmware's own ID and branch (stock
	 * cs40l26.h:876-883) mean it may run from an earlier bind: refused, as
	 * the ROM's addresses below would mean nothing then.
	 */
	if (!h->reset && id == CS40L26_FW_ID &&
	    (((rev >> 16) & 0xff) == CS40L26_FW_BRANCH || ((rev >> 16) & 0xff) == CS40L26_FW_MAINT_BRANCH))
		return dev_err_probe(dev, -EBUSY,
				     "firmware 0x%x rev 0x%06x may be the RAM's, and no reset line\n",
				     id, rev);

	/* the stock probe's writes before any effect (cs40l26.c:5953-5980) */
	ret = cs40l26_update_stable(h, CS40L26_REFCLK_INPUT, CS40L26_PLL_REFCLK_OPEN_LOOP,
				    CS40L26_PLL_REFCLK_OPEN_LOOP);
	if (!ret)
		ret = cs40l26_write(h, CS40L26_A1_EVENT_MAP_1, CS40L26_EVENT_MAP_GPI_DISABLE);
	if (!ret)
		ret = cs40l26_write(h, CS40L26_A1_EVENT_MAP_2, CS40L26_EVENT_MAP_GPI_DISABLE);
	if (!ret)
		ret = cs40l26_update_stable(h, CS40L26_TST_DAC_MSM_CONFIG, CS40L26_SPK_DEFAULT_HIZ,
					    CS40L26_SPK_DEFAULT_HIZ);
	if (ret)
		return ret;

	h->dsp.num = 1;
	h->dsp.type = WMFW_HALO;
	h->dsp.dev = dev;
	h->dsp.regmap = h->regmap;
	h->dsp.base = CS40L26_DSP_CORE_BASE;
	h->dsp.base_sysinfo = CS40L26_DSP_SYS_INFO;
	h->dsp.mem = cs40l26_dsp_regions;
	h->dsp.num_mems = ARRAY_SIZE(cs40l26_dsp_regions);
	h->dsp.no_core_startstop = true;	/* the core is killed and started as stock does */
	h->dsp.client_ops = &cs40l26_client_ops;
	ret = cs_dsp_halo_init(&h->dsp);
	if (ret)
		return ret;

	dev_info(dev, "CS40L26 0x%06x rev 0x%02x\n", h->devid, h->revid);
	queue_work(h->wq, &h->boot_work);
	return 0;
}

static void cs40l26_remove(struct i2c_client *client)
{
	struct cs40l26 *h = i2c_get_clientdata(client);
	bool ready;

	cancel_work_sync(&h->boot_work);
	if (h->input)
		input_unregister_device(h->input);	/* devm would do it after cs_dsp_remove */
	h->input = NULL;
	cancel_work_sync(&h->play_work);
	mutex_lock(&h->lock);
	cs40l26_stop_now(h);
	ready = h->mode == CS40L26_RAM || h->mode == CS40L26_ROM;
	h->mode = CS40L26_FAILED;
	mutex_unlock(&h->lock);
	cancel_delayed_work_sync(&h->idle_work);
	/* a boot that failed half-way keeps the DSP from hibernating, as stock's does */
	mutex_lock(&h->lock);
	if (h->awake && ready)
		cs40l26_write(h, CS40L26_DSP_VIRTUAL1_MBOX_1, CS40L26_MBOX_ALLOW_HIBER);
	mutex_unlock(&h->lock);
	/*
	 * Our state is freed (also the algorithm regions of a download that
	 * failed half-way). No cs_dsp_stop: it would send the firmware a
	 * shutdown event, which stock never does. Then the chip is held in
	 * reset, as stock's remove does (cs40l26.c:6066); without a reset line
	 * the firmware keeps running in it.
	 */
	cs_dsp_power_down(&h->dsp);
	cs_dsp_remove(&h->dsp);
	if (h->reset)
		gpiod_set_value_cansleep(h->reset, 0);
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
		.name = "cs40l26-vibra",
		.of_match_table = cs40l26_of_match,
		.dev_groups = cs40l26_groups,
	},
	.probe = cs40l26_probe,
	.remove = cs40l26_remove,
	.id_table = cs40l26_id,
};
module_i2c_driver(cs40l26_driver);

MODULE_DESCRIPTION("Cirrus Logic CS40L26 haptics, RAM firmware through cs_dsp");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("FW_CS_DSP");
