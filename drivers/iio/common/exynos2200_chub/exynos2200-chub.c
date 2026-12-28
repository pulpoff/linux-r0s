// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 2200 (s5e9925) context hub "CHUB": the Cortex-M sensor hub of the
 * Galaxy S22 (r0s). The hub runs Samsung's "Nanohub OS" from its own SRAM and
 * owns the motion, magnetic, light, proximity and pressure sensors; the AP
 * reaches them only through it. This driver boots the hub exactly as
 * Samsung's stock nanohub driver does (Samsung's GPL kernel, as published in
 * LineageOS android_kernel_samsung_s5e9925, drivers/staging/nanohub, the
 * "nh" below), speaks the hub's CIPC queues in SRAM and its mailbox, and on
 * top of them Samsung's SSP sensor messages, the same ones the S9/S10e
 * BCM4775 hub driver uses. The accelerometer and the gyroscope are IIO
 * devices; each is enabled on first read and switched off when idle.
 *
 * Boot, in stock's order (nh chub.c:672-778 probe, chub_bootup.c:453-560
 * contexthub_poweron; the reset path chub_bootup.c:229-401):
 *   a  read only: CHUBVTS on (PMU 0x2184 bit 0), the hub CPU not released
 *   b  CHUB domain on: pmucal chub_on (PMU 0x1b00 bit 0, wait 0x1b04)
 *   c  SMC 0x82000710 (SMC_CMD_CONN_IF), a1 = EXYNOS_CHUB << 32 | SET_CONN_TZPC
 *   d  the BAAW windows from the node's baaw,values
 *   f  SRAM cleared, the image copied in (read from /run/vibeos-fw/sensorhub)
 *   g  HVC 0xc6000110 (verify, CHUB = s2mpu index 5), HVC 0xc6000111 (stage 2)
 *   h  IPC: the map in SRAM, the CIPC queues from the image's init map,
 *      dumpgpr control, the boot time
 *   i  the hub CPU out of reset (PMU 0x3840 bit 0, wait 0x3844), HVC 0xc6000111
 *   j  ALIVE: AP_WAKE in shared register 3, mailbox interrupt 15, the answer
 *   k  uPMU
 * then the SSP init stock's initialize_mcu sends (the parts that need no
 * EFS data). A failure after the domain is on stops the hub as stock's
 * contexthub_shutdown does (chub_reset_assert). No other SMC or HVC is made.
 * Only stock's first power-on is done: the hub boots once per phone boot,
 * from the state the bootloader leaves (CHUB off, its CPU held); stock's
 * reset path (a second boot) is not implemented.
 *
 * Every access into the CHUB block (mailbox, SRAM, dumpgpr) happens only
 * while the PMU says the domain is on; BAAW and uPMU (CHUBVTS block) only
 * while CHUBVTS is on. Both interrupts stay disabled until then.
 */
#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/hex.h>
#include <linux/iio/iio.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel_read_file.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/timekeeping.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>
#include <crypto/sha2.h>

/* PMU (samsung,exynos2200-pmu syscon, 0x15860000), pmucal_chub_s5e9925.h, flexpmu_cal_local_s5e9925.h */
#define PMU_CHUB_CONFIGURATION		0x1b00
#define PMU_CHUB_STATUS			0x1b04
#define PMU_CHUB_STATES			0x1b08
#define PMU_CHUB_OPTION			0x1b0c
#define PMU_CHUB_OUT			0x1b20
#define PMU_CHUBVTS_STATUS		0x2184
#define PMU_CHUB_CPU_CONFIGURATION	0x3840
#define PMU_CHUB_CPU_STATUS		0x3844
#define PMU_WAIT_US			200000	/* pmucal_rae.c: 200000 x 1 us */

/* uPMU (nh s5e9925.h) */
#define SEL_UPMU			BIT(13)
#define UPMU_SYSTEM_CTRL		0x0
#define RESETN_HCU			BIT(1)
#define UPMU_INT_EN			0x144
#define UPMU_INT_TYPE			0x148
#define WAKEUP_REQ			BIT(1)
#define PD_REQ				BIT(0)

/* EL3/EL2 calls: nh chub.h:73-75, exynos-smc.h:118; exynos-s2mpu.c:507-590 */
#define SMC_CMD_CONN_IF			0x82000710
#define EXYNOS_CHUB			2ULL
#define EXYNOS_SET_CONN_TZPC		0
#define HVC_FID_VERIFY_SUBSYSTEM_FW	0xc6000110
#define HVC_FID_REQUEST_FW_STAGE2_AP	0xc6000111
#define S2MPU_SUBSYS_CHUB		5	/* stock dt:17226 subsystem-names */

/* mailbox (nh ipc_hw.h, s5e9925.h) */
#define MB_MCUCTL			0x000
#define MB_INTGR0			0x008
#define MB_INTCR0			0x00c
#define MB_INTMR0			0x010
#define MB_INTSR0			0x014
#define MB_INTMSR0			0x018
#define MB_INTGR1			0x01c
#define MB_INTCR1			0x020
#define MB_INTMR1			0x024
#define MB_INTSR1			0x028
#define MB_INTMSR1			0x02c
#define MB_ISSR(n)			(0x100 + (n) * 4)
#define MB0_BIT_OFFSET			16
#define IRQ_NUM_EVT_END			14
#define IRQ_NUM_CHUB_LOG		14
#define IRQ_NUM_CHUB_ALIVE		15
#define SR_CHUB_ALIVE			3	/* IPC_VAL_HW_AP_STATUS */
#define AP_WAKE				0x1
#define CHUB_REBOOT_REQ			0xff

/* SRAM layout (nh ipc_chub.h, ipc_common.h) */
#define SRAM_SIZE			0x180000
#define FW_HEADER_OFFSET		0x200
#define OS_UPDT_MAGIC			"Nanohub OS"
#define IPC_VERSION			20200831
#define CIPC_START_OFFSET		(21 * 1024)
#define IPC_ALIGN_SIZE			(4 * 1024)
#define IPC_EVT_NUM			50
#define LOGBUF_SIZE			80
#define LOGBUF_NUM			230	/* CONFIG_LOGBUF_NUM of stock's config */
#define LOGBUF_DATA_SIZE		(LOGBUF_SIZE - 8 - 4 - 2 - 3)
#define IPC_VAL_MAX			10
#define IPC_VAL_C2A_DEBUG		5
#define CIPC_MAGIC			0x43504943	/* "CIPC" */
#define CIPC_MAGIC_USER			0x52455355	/* "USER" */
#define CIPC_MAGIC_USER_EVT		0x00545645	/* "EVT" */
#define CIPC_MAGIC_USER_DATA		0x41544144	/* "DATA" */
#define IPC_EVT_DQ			0
#define IPC_EVT_EQ			1
#define INVALID_CHANNEL			0xffff

/* enum cipc_region (ipc_common.h:56-82), enum irq_evt_chub (ipc_chub.h:119-135) */
#define CIPC_REG_AP2CHUB		3
#define CIPC_REG_EVT_AP2CHUB		4
#define CIPC_REG_DATA_AP2CHUB		5
#define CIPC_REG_CHUB2AP		6
#define CIPC_REG_EVT_CHUB2AP		7
#define CIPC_REG_DATA_CHUB2AP		8
#define CIPC_REG_DATA_CHUB2AP_BATCH	9
#define CIPC_REG_MAX			23
#define IRQ_EVT_C2A_DEBUG		(CIPC_REG_MAX + 6)
#define IRQ_EVT_C2A_ASSERT		(CIPC_REG_MAX + 7)
#define IRQ_EVT_C2A_INT			(CIPC_REG_MAX + 8)
#define IRQ_EVT_C2A_INTCLR		(CIPC_REG_MAX + 9)
#define IRQ_EVT_C2A_LOG			(CIPC_REG_MAX + 10)

#define CIPC_USER_AP2CHUB		0
#define CIPC_USER_CHUB2AP		1
#define CIPC_USER_MAX			2

/* SSP (nh ssp.h, ssp_data.c, ssp_comm.c) */
#define SSP_HDR_LEN			25	/* SSP_PACKET_SEND_HEADER: struct ssp_msg, packed */
#define SSP_RX_HDR_LEN			12	/* opts, length, timestamp */
#define AP2HUB_READ			0
#define AP2HUB_WRITE			1
#define SSP_SPI_MASK			3
#define SSP_DEVICE_ID			0x55
#define SSP_WHOAMI			0x0f
#define SSP_SENSOR_ADD			0xa1
#define SSP_SENSOR_REMOVE		0xa2
#define SSP_AP_INFORMATION		0xb6
#define SSP_AP_STATUS_WAKEUP		0xd1
#define SSP_AP_STATUS_SCONTEXT_WAKEUP	0x97
#define SSP_GET_ACCEL_RANGE		0xe1
#define SSP_FW_REV			0xf0
#define SSP_SENSOR_FORMATION		0xf1
#define SSP_SENSOR_SCANNING		0xf4
#define SSP_SET_FCD_AXIS_THRES		0x64

#define HUB_LIBRARY_DATA		0x01
#define HUB_DEBUG_DATA			0x03
#define HUB_META_DATA			0x05
#define HUB_GYRO_CAL			0x08
#define HUB_INIT_DONE			0x0a
#define HUB_SCONTEXT_DATA		0x0c
#define HUB_SENSOR_NAME			0x0d
#define HUB_BYPASS_DATA			0x37
#define HUB_VDIS_DATA			0x38
#define HUB_PROX_CALL_MIN		0x58
#define HUB_PROX_CAL_DONE		0x97
#define HUB_TS_OFFSET			0xa8

#define SENSOR_ACCEL			0
#define SENSOR_GYRO			1
#define SENSOR_TYPES			53	/* SENSOR_MAX, sensor_list.h */

#define CHUB_FW_DIR			"/run/vibeos-fw/sensorhub/"
#define CHUB_FW_DEFAULT			"shub_pamir_rainbow.bin"	/* stock dt:4705 os-name */
#define CHUB_FW_SHA256			"8e00d86d931553c2dc4d7c5540e3359b1c5c12c4cf61837dc1521c6844eccbac"
#define CHUB_READY_MS			5000
#define CHUB_ALIVE_TRIES		4	/* nh chub_bootup.c:79-88: ++trycnt > WAIT_TRY_CNT (3) */
#define CHUB_ALIVE_MS			200	/* nh chub_ipc_if.c:420-436 */
#define CHUB_READ_MS			1000	/* nh ssp_i2c.c ssp_spi_sync(.., 1000) */
#define CHUB_IDLE_OFF_MS		5000
#define CHUB_FIRST_SAMPLE_MS		500

static char *fw = CHUB_FW_DEFAULT;
module_param(fw, charp, 0444);
MODULE_PARM_DESC(fw, "image file name under " CHUB_FW_DIR);

static char *fw_sha256 = CHUB_FW_SHA256;
module_param(fw_sha256, charp, 0444);
MODULE_PARM_DESC(fw_sha256, "the image's sha256 (hex); the boot refuses any other");

static bool mct_boottime;
module_param(mct_boottime, bool, 0444);
MODULE_PARM_DESC(mct_boottime, "read the alive MCT for the boot time, as stock does (default: the kernel's boot time, stock's other branch)");

static bool stop_on_fail = true;
module_param(stop_on_fail, bool, 0444);
MODULE_PARM_DESC(stop_on_fail, "on a failed boot, power the hub off as stock's contexthub_shutdown does");

static bool ap_wakeup = true;
module_param(ap_wakeup, bool, 0444);
MODULE_PARM_DESC(ap_wakeup, "after init, tell the hub the AP is awake (stock: on the panel-on event)");

static bool hub_log;
module_param(hub_log, bool, 0644);
MODULE_PARM_DESC(hub_log, "copy the hub firmware's log into the kernel log also after the boot (it always is during it)");

/* ----------------------------------------------------------------- SRAM structures */

struct chub_bootargs {			/* nh ipc_chub.h:69-92 */
	char magic[16];
	u32 ipc_version;
	u32 bl_start, bl_end;
	u32 code_start, code_end;
	u32 ipc_start, ipc_end;
	u32 cipc_init_map;
	u32 ram_start, ram_end;
	u32 dump_start, dump_end;
	u32 chubclk;
	u16 bootmode, runtimelog;
	u32 psp, msp;
	u64 boottime;
	u32 fw_ver;
};

struct chub_logbuf_content {		/* ipc_chub.h:222-230 */
	char buf[LOGBUF_DATA_SIZE];
	u64 timestamp;
	u32 nextaddr;
	u16 size;
	u8 level, error, newline;
};

struct chub_ipc_logbuf {		/* ipc_chub.h:244-258 */
	struct chub_logbuf_content log[LOGBUF_NUM];
	u32 eq, dq, size;
	u8 full, flush_req, flush_active, loglevel;
	s32 dbg_full_cnt, errcnt, reqcnt;
	u32 fw_num;
};

struct chub_sensor_info {		/* ipc_chub.h:264-270 */
	u8 sensortype, senstype, chipid;
	char vendorname[8];
	char name[24];
};

struct chub_ipc_map_area {		/* ipc_chub.h:302-319, no CONTEXTHUB_SENSOR_DEBUG */
	u8 fault_handler[96];
	u32 dfs_num_sensor, dfs_governor, dfs_sample_time[120];
	char magic[16];
	u16 wake;
	u64 value[IPC_VAL_MAX];
	char smap_magic[16];
	s32 smap_index;
	struct chub_sensor_info sinfo[10];
	struct chub_ipc_logbuf logbuf;
	u64 cipc_base;			/* a pointer; the hub writes its own */
};

struct cipc_queue_ctrl { u32 eq, dq; u64 time; };			/* ipc_common.h:99-103 */
struct cipc_data_ctrl { struct cipc_queue_ctrl qctrl; u32 size, cnt; };
struct cipc_evt_buf { u32 evt, value, mb_irq, status; };
struct cipc_evt_ctrl { struct cipc_queue_ctrl qctrl; u8 pending[16]; };
struct cipc_trans_info { char name[16]; u32 cnt; s32 err_cnt; u32 owner; };
struct cipc_evt {
	u32 magic;
	struct cipc_trans_info info;
	struct cipc_evt_ctrl ctrl;
	struct cipc_evt_buf data[IPC_EVT_NUM];
};
struct cipc_data { u32 magic; struct cipc_trans_info info; struct cipc_data_ctrl ctrl; };
struct cipc_user { u32 magic; struct cipc_evt evt; };

struct cipc_user_map_info {		/* ipc_common.h:160-171, in the image */
	char name[16];
	u32 reg, evt_reg;
	u32 data_reg[2], data_size[2], data_cnt[2];
	u32 owner;
	u32 src_id, src_mb, dst_id, dst_mb;
	u32 data_pool_cnt;
};

/* data bytes of a BYPASS_DATA item, per sensor type (stock sensor_list.h:96-139 get_data_len) */
static const u8 chub_data_len[SENSOR_TYPES] = {
	[0] = 6, [1] = 12, [2] = 25, [3] = 6, [4] = 14, [5] = 6, [7] = 11,
	[9] = 30, [10] = 2, [13] = 1, [14] = 1, [15] = 24, [16] = 17,
	[17] = 17, [18] = 4, [24] = 23, [25] = 12, [26] = 1, [27] = 1,
	[29] = 3, [30] = 2, [31] = 35, [33] = 12, [34] = 3, [35] = 3,
	[36] = 1, [37] = 1, [38] = 1, [39] = 6, [40] = 29, [41] = 62,
	[42] = 1, [44] = 1, [45] = 1, [47] = 4, [48] = 1, [49] = 33,
	[50] = 1, [52] = 4,
};

/* ----------------------------------------------------------------- driver state */

enum chub_state { CHUB_OFF, CHUB_BOOTING, CHUB_RUN, CHUB_STOPPED, CHUB_FAILED };
static const char * const chub_state_name[] = {
	"off", "booting", "running", "stopped", "failed",
};

enum { CHUB_ACC, CHUB_GYRO, CHUB_NSENS };

struct chub;

struct chub_sensor {
	struct chub *ch;
	struct iio_dev *indio;
	u8 type;
	bool enabled;
	bool have_sample;
	u32 delay_ms;
	u8 data[16];
	wait_queue_head_t wait;
	struct delayed_work idle;
};

struct cipc_q {				/* one direction's queues in SRAM */
	u32 user, evt, data;		/* offsets in SRAM */
	u32 size, cnt;
};

struct chub {
	struct device *dev;
	struct regmap *pmu;
	void __iomem *mb, *sram, *dumpgpr, *baaw[2], *upmu, *mct;
	u32 baaw_sizes[2];
	u32 baaw_values[2][5 * 8];
	int irq_mb, irq_wdt;
	u32 acc_pos, mag_pos, ap_type, fcd_axis, fcd_thres;

	struct mutex lock;		/* boot, stop, state */
	struct mutex io_lock;		/* one SSP transfer at a time */
	enum chub_state state;
	bool hw_on;			/* CHUB domain on: mailbox and SRAM may be touched */
	bool ipc_ready;			/* the IPC area is laid out: the log ring may be read */
	bool irqs_on;
	bool wdt_masked;		/* the watchdog handler disabled its own line */
	bool cpu_released;
	bool booted_once;

	u32 ipc_start, ipc_end, fw_size, fw_ver;
	struct cipc_q tx, rx;

	struct completion alive;
	struct completion init_done;
	struct completion reply;
	spinlock_t rx_lock;
	u8 *pend_buf;
	u16 pend_len;
	bool pend_active;
	bool pend_ok;

	u8 *rxbuf;
	u32 ipc_err;
	struct work_struct stop_work;
	struct work_struct log_work;

	u8 whoami;
	u32 fw_rev;
	u64 scanning;
	u8 accel_range;
	u64 frames, items;
	struct chub_sensor sens[CHUB_NSENS];

	char log[3072];
	size_t log_len;
};

static __printf(2, 3) void chub_note(struct chub *ch, const char *fmt, ...)
{
	char line[192];
	va_list ap;
	int n;

	va_start(ap, fmt);
	n = vscnprintf(line, sizeof(line), fmt, ap);
	va_end(ap);
	dev_info(ch->dev, "%s\n", line);
	if (ch->log_len + n + 2 < sizeof(ch->log)) {
		memcpy(ch->log + ch->log_len, line, n);
		ch->log_len += n;
		ch->log[ch->log_len++] = '\n';
		ch->log[ch->log_len] = 0;
	}
}

/* ----------------------------------------------------------------- PMU */

static int pmu_rd(struct chub *ch, u32 off, u32 *v)
{
	return regmap_read(ch->pmu, off, v);
}

static int pmu_rmw(struct chub *ch, u32 off, u32 mask, u32 val)
{
	u32 old = 0, now = 0;
	int ret;

	regmap_read(ch->pmu, off, &old);
	ret = regmap_update_bits(ch->pmu, off, mask, val);
	regmap_read(ch->pmu, off, &now);
	chub_note(ch, "PMU +0x%04x: %08x -> %08x (mask %08x)", off, old, now, mask);
	return ret;
}

static int pmu_wait(struct chub *ch, u32 off, u32 mask, u32 val)
{
	u32 v;
	int ret;

	ret = regmap_read_poll_timeout(ch->pmu, off, v, (v & mask) == val, 10, PMU_WAIT_US);
	chub_note(ch, "PMU +0x%04x = %08x (wait for %08x/%08x): %s", off, v, val, mask,
		  ret ? "timeout" : "ok");
	return ret;
}

static bool chubvts_on(struct chub *ch)
{
	u32 v = 0;

	return !pmu_rd(ch, PMU_CHUBVTS_STATUS, &v) && (v & BIT(0));
}

static bool chub_domain_on(struct chub *ch)
{
	u32 v = 0;

	return !pmu_rd(ch, PMU_CHUB_STATUS, &v) && (v & BIT(0));
}

/* ----------------------------------------------------------------- CIPC (nh ipc_common.c) */

#define EVT_OFF(f)	offsetof(struct cipc_evt, f)
#define DATA_OFF(f)	offsetof(struct cipc_data, f)

static int cipc_map_init(struct chub *ch, const u8 *img)
{
	struct cipc_user_map_info mi[CIPC_USER_MAX];
	static const u32 want[CIPC_USER_MAX][3] = {
		{ CIPC_REG_AP2CHUB, CIPC_REG_EVT_AP2CHUB, CIPC_REG_DATA_AP2CHUB },
		{ CIPC_REG_CHUB2AP, CIPC_REG_EVT_CHUB2AP, CIPC_REG_DATA_CHUB2AP },
	};
	const struct chub_bootargs *ba = (const void *)(img + FW_HEADER_OFFSET);
	u32 map = ch->ipc_start + CIPC_START_OFFSET;
	u32 base = map + 4, next = 0;
	struct cipc_q *q;
	int u;

	if (ba->cipc_init_map + sizeof(mi) > ch->fw_size)
		return -EINVAL;
	memcpy(mi, img + ba->cipc_init_map, sizeof(mi));
	for (u = 0; u < CIPC_USER_MAX; u++) {
		u32 user = base + next, pool;

		if (mi[u].reg != want[u][0] || mi[u].evt_reg != want[u][1] ||
		    mi[u].data_reg[0] != want[u][2] || mi[u].data_pool_cnt != 1 ||
		    !mi[u].data_size[0] || mi[u].data_size[0] > 4096 ||
		    !mi[u].data_cnt[0] || mi[u].data_cnt[0] > 64 || mi[u].data_size[1]) {
			chub_note(ch, "cipc: unexpected init map for user %d (reg %u/%u/%u, %u x %u)",
				  u, mi[u].reg, mi[u].evt_reg, mi[u].data_reg[0],
				  mi[u].data_cnt[0], mi[u].data_size[0]);
			return -EINVAL;
		}
		q = u == CIPC_USER_AP2CHUB ? &ch->tx : &ch->rx;
		q->user = user;
		q->evt = user + offsetof(struct cipc_user, evt);
		q->data = user + sizeof(struct cipc_user);
		q->size = mi[u].data_size[0];
		q->cnt = mi[u].data_cnt[0];
		pool = sizeof(struct cipc_data) + (q->size + 4) * q->cnt;
		next += sizeof(struct cipc_user) + pool;
		/* the last user of an owner ends on 4 KiB from the SRAM base (cipc_get_offset_addr) */
		if (u == CIPC_USER_CHUB2AP && (base + next) % IPC_ALIGN_SIZE)
			next += IPC_ALIGN_SIZE - (base + next) % IPC_ALIGN_SIZE;
		if (base + next > ch->ipc_end)
			return -ENOSPC;
		/* cipc_set_map(master): the magics, cnt and size; the rest is zero */
		writel(CIPC_MAGIC_USER_EVT, ch->sram + q->evt + EVT_OFF(magic));
		writel(CIPC_MAGIC_USER_DATA, ch->sram + q->data + DATA_OFF(magic));
		writel(q->cnt, ch->sram + q->data + DATA_OFF(ctrl.cnt));
		writel(q->size, ch->sram + q->data + DATA_OFF(ctrl.size));
		writel(CIPC_MAGIC_USER, ch->sram + user);
		chub_note(ch, "cipc %s: user +0x%x, evt +0x%x, data +0x%x, %u x %u",
			  u ? "CHUB2AP" : "AP2CHUB", user, q->evt, q->data, q->cnt, q->size);
	}
	writel(CIPC_MAGIC, ch->sram + map);
	return 0;
}

/* cipc_add_evt(CIPC_REG_EVT_AP2CHUB): the AP is the source on MB0, the hub listens on MB1 */
static int cipc_add_evt(struct chub *ch, u32 evt)
{
	void __iomem *e = ch->sram + ch->tx.evt;
	u32 eq = readl(e + EVT_OFF(ctrl.qctrl.eq));
	u32 dq = readl(e + EVT_OFF(ctrl.qctrl.dq));
	void __iomem *b;
	int i, try;

	if (eq >= IPC_EVT_NUM || dq >= IPC_EVT_NUM)
		return -EIO;
	for (try = 0; (eq + 1) % IPC_EVT_NUM == dq; try++) {
		if (try >= 5)
			return -EBUSY;
		usleep_range(1000, 1200);
		dq = readl(e + EVT_OFF(ctrl.qctrl.dq));
	}
	/* the first mailbox line the hub has not still got pending; stock retries when all are */
	for (try = 0; try < 5; try++) {
		for (i = 0; i < IRQ_NUM_EVT_END; i++) {
			if (readb(e + EVT_OFF(ctrl.pending) + i))
				continue;
			if (readl(ch->mb + MB_INTSR1) & BIT(i))
				return -EIO;	/* sw clear, hw pending: stock fails it too */
			writeb(1, e + EVT_OFF(ctrl.pending) + i);
			b = e + EVT_OFF(data) + eq * sizeof(struct cipc_evt_buf);
			writel(i, b + offsetof(struct cipc_evt_buf, mb_irq));
			writel(evt, b + offsetof(struct cipc_evt_buf, evt));
			writel(IPC_EVT_EQ, b + offsetof(struct cipc_evt_buf, status));
			writel((eq + 1) % IPC_EVT_NUM, e + EVT_OFF(ctrl.qctrl.eq));
			writel(BIT(i), ch->mb + MB_INTGR1);
			return 0;
		}
		usleep_range(1000, 1200);
	}
	return -EBUSY;
}

/* cipc_write_data(CIPC_REG_DATA_AP2CHUB) */
static int cipc_write(struct chub *ch, const u8 *buf, u32 len)
{
	void __iomem *d = ch->sram + ch->tx.data;
	u32 eq, dq, cnt = ch->tx.cnt;
	void __iomem *c;
	int try;

	if (len > ch->tx.size)
		return -EMSGSIZE;
	eq = readl(d + DATA_OFF(ctrl.qctrl.eq));
	dq = readl(d + DATA_OFF(ctrl.qctrl.dq));
	if (eq >= cnt || dq >= cnt)
		return -EIO;
	for (try = 0; cnt != 1 && (eq + 1) % cnt == dq; try++) {
		if (try >= 5)
			return -EBUSY;
		usleep_range(1000, 1200);
		dq = readl(d + DATA_OFF(ctrl.qctrl.dq));
	}
	c = d + sizeof(struct cipc_data) + eq * (ch->tx.size + 4);
	writel(len, c);
	memcpy_toio(c + 4, buf, len);
	writel((eq + 1) % cnt, d + DATA_OFF(ctrl.qctrl.eq));
	return cipc_add_evt(ch, CIPC_REG_DATA_AP2CHUB);
}

/* cipc_get_evt(CIPC_REG_EVT_CHUB2AP) */
static int cipc_get_evt(struct chub *ch, u32 *evt, u32 *mb_irq)
{
	void __iomem *e = ch->sram + ch->rx.evt;
	int retry;

	for (retry = 0; retry < 2; retry++) {
		u32 eq = readl(e + EVT_OFF(ctrl.qctrl.eq));
		u32 dq = readl(e + EVT_OFF(ctrl.qctrl.dq));
		void __iomem *b;

		if (eq >= IPC_EVT_NUM || dq >= IPC_EVT_NUM || eq == dq)
			return -ENOENT;
		b = e + EVT_OFF(data) + dq * sizeof(struct cipc_evt_buf);
		writel((dq + 1) % IPC_EVT_NUM, e + EVT_OFF(ctrl.qctrl.dq));
		if (readl(b + offsetof(struct cipc_evt_buf, status)) != IPC_EVT_EQ) {
			writel(IPC_EVT_DQ, b + offsetof(struct cipc_evt_buf, status));
			continue;
		}
		writel(IPC_EVT_DQ, b + offsetof(struct cipc_evt_buf, status));
		*evt = readl(b + offsetof(struct cipc_evt_buf, evt));
		*mb_irq = readl(b + offsetof(struct cipc_evt_buf, mb_irq));
		return *mb_irq < IRQ_NUM_EVT_END ? 0 : -EIO;
	}
	return -ENOENT;
}

/* cipc_read_data(CIPC_REG_DATA_CHUB2AP), copied out of SRAM */
static int cipc_read(struct chub *ch, u8 *buf)
{
	void __iomem *d = ch->sram + ch->rx.data;
	u32 cnt = ch->rx.cnt, eq, dq, len;
	int retry;

	for (retry = 0; retry < 2; retry++) {
		void __iomem *c;

		eq = readl(d + DATA_OFF(ctrl.qctrl.eq));
		dq = readl(d + DATA_OFF(ctrl.qctrl.dq));
		if (eq >= cnt || dq >= cnt)
			return -EIO;
		if (cnt != 1 && eq == dq)
			return 0;
		c = d + sizeof(struct cipc_data) + dq * (ch->rx.size + 4);
		len = readl(c);
		if (len != INVALID_CHANNEL && len <= ch->rx.size)
			memcpy_fromio(buf, c + 4, len);
		/* the slot goes back to the hub only once it is copied (stock frees it first) */
		writel((dq + 1) % cnt, d + DATA_OFF(ctrl.qctrl.dq));
		if (len == INVALID_CHANNEL)
			continue;
		if (len > ch->rx.size)
			return -EIO;
		return len;
	}
	return 0;
}

/* ----------------------------------------------------------------- the hub's log ring */

#define LOG_OFF(f)	(offsetof(struct chub_ipc_map_area, logbuf) + offsetof(struct chub_ipc_logbuf, f))

static void chub_drain_log(struct chub *ch)
{
	void __iomem *l = ch->sram + ch->ipc_start;
	u32 eq, dq, n;

	if (!READ_ONCE(ch->hw_on) || !READ_ONCE(ch->ipc_ready))
		return;
	eq = readl(l + LOG_OFF(eq));
	dq = readl(l + LOG_OFF(dq));
	if (eq >= LOGBUF_NUM || dq >= LOGBUF_NUM)
		return;
	for (n = 0; dq != eq && n < LOGBUF_NUM; n++) {
		void __iomem *e = l + LOG_OFF(log) + dq * sizeof(struct chub_logbuf_content);
		char txt[LOGBUF_DATA_SIZE + 1];
		u64 ts;

		memcpy_fromio(txt, e, LOGBUF_DATA_SIZE);
		txt[LOGBUF_DATA_SIZE] = 0;
		strim(txt);
		ts = readq(e + offsetof(struct chub_logbuf_content, timestamp));
		if (txt[0] && (hub_log || READ_ONCE(ch->state) == CHUB_BOOTING))
			dev_info(ch->dev, "hub [%6llu.%06llu] %s\n", ts / 1000000, ts % 1000000, txt);
		dq = (dq + 1) % LOGBUF_NUM;
	}
	writel(dq, l + LOG_OFF(dq));
}

static void chub_log_work(struct work_struct *w)
{
	struct chub *ch = container_of(w, struct chub, log_work);

	mutex_lock(&ch->lock);
	chub_drain_log(ch);
	mutex_unlock(&ch->lock);
}

/* ----------------------------------------------------------------- SSP */

static void chub_sample(struct chub *ch, u8 type, const u8 *d)
{
	int i;

	for (i = 0; i < CHUB_NSENS; i++) {
		struct chub_sensor *s = &ch->sens[i];

		if (s->indio && s->type == type) {
			unsigned long flags;

			spin_lock_irqsave(&ch->rx_lock, flags);
			memcpy(s->data, d, chub_data_len[type]);
			s->have_sample = true;
			spin_unlock_irqrestore(&ch->rx_lock, flags);
			wake_up(&s->wait);
		}
	}
}

/* parse_dataframe (nh ssp_data.c:493-647): only what this driver uses is acted on */
static void chub_frame(struct chub *ch, const u8 *p, u32 len)
{
	u32 i = 0, n;
	u8 type;

	ch->frames++;
	while (i < len) {
		u8 inst = p[i++];

		switch (inst) {
		case HUB_BYPASS_DATA:
		case HUB_VDIS_DATA:
			if (i >= len)
				return;
			type = p[i++];
			if (type >= SENSOR_TYPES || !chub_data_len[type])
				goto bad;
			n = chub_data_len[type];
			if (i + n + 8 > len)
				goto bad;
			chub_sample(ch, type, p + i);
			ch->items++;
			i += n + 8;
			break;
		case HUB_INIT_DONE:
			dev_info(ch->dev, "hub: sensor init done\n");
			complete(&ch->init_done);
			break;
		case HUB_DEBUG_DATA:
			if (i + 2 > len)
				return;
			n = get_unaligned_le16(p + i);
			i += 2;
			if (!n || i + n > len)
				goto bad;
			if (hub_log || READ_ONCE(ch->state) == CHUB_BOOTING)
				dev_info(ch->dev, "hub: %.*s\n", (int)strnlen(p + i, n), p + i);
			i += n;
			break;
		case HUB_META_DATA:
			i += 2;
			break;
		case HUB_TS_OFFSET:
			i += 8;
			break;
		case HUB_GYRO_CAL:
			i += 12;
			break;
		case HUB_SCONTEXT_DATA:
			i += 72;
			break;
		case HUB_PROX_CAL_DONE:
			i += 8;
			break;
		case HUB_PROX_CALL_MIN:
			i += 4;
			break;
		case HUB_SENSOR_NAME:
			if (i + 3 > len)
				return;
			n = get_unaligned_le16(p + i + 1);
			if (i + 3 + n > len)
				goto bad;
			dev_info(ch->dev, "hub: sensor %u: %.*s\n", p[i], (int)strnlen(p + i + 3, n), p + i + 3);
			i += 3 + n;
			break;
		default:
			goto bad;
		}
	}
	return;
bad:
	dev_dbg(ch->dev, "frame: instruction 0x%02x at %u of %u not parsed\n", p[i - 1], i - 1, len);
}

/* ssp_recv_packet (nh ssp_comm.c:403-441) */
static void chub_recv(struct chub *ch, const u8 *p, u32 len)
{
	u16 opts, rxlen;
	unsigned long flags;

	if (len < SSP_RX_HDR_LEN)
		return;
	opts = get_unaligned_le16(p);
	rxlen = get_unaligned_le16(p + 2);
	if (SSP_RX_HDR_LEN + rxlen > len)
		return;
	p += SSP_RX_HDR_LEN;
	if ((opts & SSP_SPI_MASK) == AP2HUB_READ) {
		spin_lock_irqsave(&ch->rx_lock, flags);
		if (ch->pend_active && rxlen == ch->pend_len) {
			memcpy(ch->pend_buf, p, rxlen);
			ch->pend_ok = true;
			ch->pend_active = false;
			complete(&ch->reply);
		} else {
			dev_warn(ch->dev, "reply of %u bytes, none of that size pending\n", rxlen);
		}
		spin_unlock_irqrestore(&ch->rx_lock, flags);
		return;
	}
	chub_frame(ch, p, rxlen);
}

/* ssp_do_transfer (nh ssp_comm.c:303-401): the 25-byte struct ssp_msg header, then the data */
static int ssp_cmd(struct chub *ch, u8 cmd, u8 type, const u8 *wbuf, u8 *rbuf, u16 len)
{
	u8 pkt[256];
	unsigned long flags;
	int ret;

	if (READ_ONCE(ch->state) != CHUB_RUN && READ_ONCE(ch->state) != CHUB_BOOTING)
		return -ENODEV;
	if (type == AP2HUB_WRITE && SSP_HDR_LEN + len > sizeof(pkt))
		return -EMSGSIZE;
	memset(pkt, 0, SSP_HDR_LEN);
	pkt[0] = cmd;
	put_unaligned_le16(len, pkt + 1);
	put_unaligned_le16(type, pkt + 3);
	put_unaligned_le32(0, pkt + 5);
	put_unaligned_le64(ktime_get_boottime_ns(), pkt + 9);
	if (type == AP2HUB_WRITE && len)
		memcpy(pkt + SSP_HDR_LEN, wbuf, len);

	mutex_lock(&ch->io_lock);
	if (type == AP2HUB_READ) {
		spin_lock_irqsave(&ch->rx_lock, flags);
		reinit_completion(&ch->reply);
		ch->pend_buf = rbuf;
		ch->pend_len = len;
		ch->pend_ok = false;
		ch->pend_active = true;
		spin_unlock_irqrestore(&ch->rx_lock, flags);
	}
	ret = cipc_write(ch, pkt, SSP_HDR_LEN + (type == AP2HUB_WRITE ? len : 0));
	if (!ret && type == AP2HUB_READ &&
	    !wait_for_completion_timeout(&ch->reply, msecs_to_jiffies(CHUB_READ_MS)))
		ret = -ETIMEDOUT;
	if (type == AP2HUB_READ) {
		spin_lock_irqsave(&ch->rx_lock, flags);
		if (!ret && !ch->pend_ok)
			ret = -EIO;
		ch->pend_active = false;
		spin_unlock_irqrestore(&ch->rx_lock, flags);
	}
	mutex_unlock(&ch->io_lock);
	if (ret)
		dev_warn(ch->dev, "ssp 0x%02x (%s, %u bytes): %d\n", cmd,
			 type == AP2HUB_READ ? "read" : "write", len, ret);
	return ret;
}

static int ssp_read(struct chub *ch, u8 cmd, u8 *buf, u16 len)
{
	return ssp_cmd(ch, cmd, AP2HUB_READ, NULL, buf, len);
}

static int ssp_write(struct chub *ch, u8 cmd, const u8 *buf, u16 len)
{
	return ssp_cmd(ch, cmd, AP2HUB_WRITE, buf, NULL, len);
}

/* ----------------------------------------------------------------- interrupts */

static irqreturn_t chub_mb_thread(int irq, void *data)
{
	struct chub *ch = data;
	u32 status, evt, mb_irq;
	int n, len;

	if (!READ_ONCE(ch->hw_on))
		return IRQ_NONE;
	/* contexthub_irq_handler (nh chub.c:61-120): the AP receives on MB0, bits 31..16 */
	status = readl(ch->mb + MB_INTSR0) & GENMASK(31, MB0_BIT_OFFSET);
	if (!status)
		return IRQ_NONE;
	if (status & BIT(IRQ_NUM_CHUB_ALIVE + MB0_BIT_OFFSET)) {
		writel(BIT(IRQ_NUM_CHUB_ALIVE + MB0_BIT_OFFSET), ch->mb + MB_INTCR0);
		status &= ~BIT(IRQ_NUM_CHUB_ALIVE + MB0_BIT_OFFSET);
		if (readl(ch->mb + MB_ISSR(SR_CHUB_ALIVE)) == CHUB_REBOOT_REQ)
			dev_warn(ch->dev, "hub asks for a reboot\n");
		else
			complete(&ch->alive);
	}
	if (status & BIT(IRQ_NUM_CHUB_LOG + MB0_BIT_OFFSET)) {
		writel(BIT(IRQ_NUM_CHUB_LOG + MB0_BIT_OFFSET), ch->mb + MB_INTCR0);
		status &= ~BIT(IRQ_NUM_CHUB_LOG + MB0_BIT_OFFSET);
		schedule_work(&ch->log_work);
	}
	/* cipc_irqhandler (nh ipc_common.c:1402-1477) */
	for (n = 0; status && n < 16; n++) {
		if (cipc_get_evt(ch, &evt, &mb_irq)) {
			/*
			 * stock leaves these pending and returns; with the level
			 * line that would re-enter here forever, so clear them
			 */
			writel(status, ch->mb + MB_INTCR0);
			if (++ch->ipc_err <= 5)
				dev_warn(ch->dev, "event queue empty with status 0x%08x\n", status);
			break;
		}
		writel(BIT(mb_irq + MB0_BIT_OFFSET), ch->mb + MB_INTCR0);
		status &= ~BIT(mb_irq + MB0_BIT_OFFSET);
		writeb(0, ch->sram + ch->rx.evt + EVT_OFF(ctrl.pending) + mb_irq);
		switch (evt) {
		case CIPC_REG_DATA_CHUB2AP:
			len = cipc_read(ch, ch->rxbuf);
			if (len > 0)
				chub_recv(ch, ch->rxbuf, len);
			else if (len < 0 && ++ch->ipc_err <= 5)
				dev_warn(ch->dev, "data queue: %d\n", len);
			break;
		case IRQ_EVT_C2A_DEBUG:
			dev_warn(ch->dev, "hub debug event, value %llu\n",
				 readq(ch->sram + ch->ipc_start +
				       offsetof(struct chub_ipc_map_area, value[IPC_VAL_C2A_DEBUG])));
			break;
		case IRQ_EVT_C2A_ASSERT:
			dev_err(ch->dev, "hub assert\n");
			schedule_work(&ch->log_work);
			break;
		case IRQ_EVT_C2A_LOG:
			schedule_work(&ch->log_work);
			break;
		case IRQ_EVT_C2A_INT:
		case IRQ_EVT_C2A_INTCLR:
		case CIPC_REG_DATA_CHUB2AP_BATCH:
			break;
		default:
			dev_dbg(ch->dev, "event %u\n", evt);
			break;
		}
	}
	return IRQ_HANDLED;
}

static irqreturn_t chub_wdt_irq(int irq, void *data)
{
	struct chub *ch = data;

	dev_err(ch->dev, "hub watchdog interrupt: stopping the hub\n");
	disable_irq_nosync(irq);
	WRITE_ONCE(ch->wdt_masked, true);
	schedule_work(&ch->stop_work);
	return IRQ_HANDLED;
}

/* ----------------------------------------------------------------- stop */

/* both lines off before the block goes away (stock: contexthub_shutdown frees them first) */
static void chub_irqs_off(struct chub *ch)
{
	WRITE_ONCE(ch->ipc_ready, false);
	WRITE_ONCE(ch->hw_on, false);
	if (!ch->irqs_on)
		return;
	disable_irq(ch->irq_mb);
	disable_irq(ch->irq_wdt);
	if (xchg(&ch->wdt_masked, false))
		enable_irq(ch->irq_wdt);	/* undo the handler's own disable: depth 1 */
	ch->irqs_on = false;
}

/* contexthub_shutdown -> cal_chub_reset_assert (pmucal_chub_s5e9925.h chub_reset_assert) */
static void chub_stop_locked(struct chub *ch, const char *why)
{
	u32 v = 0;

	chub_irqs_off(ch);
	chub_note(ch, "stop (%s): chub_reset_assert", why);
	pmu_rmw(ch, PMU_CHUB_OPTION, BIT(2), BIT(2));
	pmu_rmw(ch, PMU_CHUB_CONFIGURATION, BIT(0), 0);
	pmu_wait(ch, PMU_CHUB_STATUS, BIT(0), 0);
	pmu_rd(ch, PMU_CHUB_STATES, &v);
	chub_note(ch, "PMU +0x%04x = %08x (CHUB_STATES)", PMU_CHUB_STATES, v);
	ch->cpu_released = false;
}

static void chub_stop_work(struct work_struct *w)
{
	struct chub *ch = container_of(w, struct chub, stop_work);

	mutex_lock(&ch->lock);
	if (ch->state == CHUB_RUN || ch->state == CHUB_BOOTING) {
		chub_stop_locked(ch, "watchdog");
		ch->state = CHUB_FAILED;
	}
	mutex_unlock(&ch->lock);
}

/* ----------------------------------------------------------------- boot */

static int chub_load_fw(struct chub *ch, void **img, size_t *size)
{
	u8 want[SHA256_DIGEST_SIZE], got[SHA256_DIGEST_SIZE];
	const struct chub_bootargs *ba;
	char path[96];
	ssize_t n;

	if (!fw || !fw[0] || strchr(fw, '/') || strstr(fw, ".."))
		return -EINVAL;
	if (strlen(fw_sha256) != 2 * SHA256_DIGEST_SIZE || hex2bin(want, fw_sha256, sizeof(want)))
		return -EINVAL;
	snprintf(path, sizeof(path), CHUB_FW_DIR "%s", fw);
	*img = NULL;
	n = kernel_read_file_from_path(path, 0, img, SRAM_SIZE, size, READING_FIRMWARE);
	if (n < 0) {
		chub_note(ch, "%s: %zd", path, n);
		return n;
	}
	sha256(*img, n, got);
	if (memcmp(got, want, sizeof(got))) {
		chub_note(ch, "%s: sha256 %*phN is not the expected image", path, 8, got);
		goto bad;
	}
	if (n < FW_HEADER_OFFSET + sizeof(*ba))
		goto bad;
	ba = *img + FW_HEADER_OFFSET;
	if (strncmp(ba->magic, OS_UPDT_MAGIC, sizeof(OS_UPDT_MAGIC)) || ba->ipc_version != IPC_VERSION ||
	    ba->ipc_start < n || ba->ipc_end > SRAM_SIZE || ba->ipc_start >= ba->ipc_end ||
	    ba->ipc_end - ba->ipc_start < CIPC_START_OFFSET ||
	    ba->ipc_end - ba->ipc_start < sizeof(struct chub_ipc_map_area)) {
		chub_note(ch, "%s: header is not a usable Nanohub OS image", path);
		goto bad;
	}
	ch->fw_size = n;
	ch->ipc_start = ba->ipc_start;
	ch->ipc_end = ba->ipc_end;
	ch->fw_ver = ba->fw_ver;
	chub_note(ch, "image %s: %zd bytes, sha256 %*phN, ipc 0x%x-0x%x, fw_ver %u", path, n, 8, got,
		  ch->ipc_start, ch->ipc_end, ch->fw_ver);
	return 0;
bad:
	vfree(*img);
	*img = NULL;
	return -EINVAL;
}

static void chub_set_boottime(struct chub *ch)
{
	void __iomem *bt = ch->sram + FW_HEADER_OFFSET + offsetof(struct chub_bootargs, boottime);
	struct device_node *np;
	u32 rate = 0;
	u64 mct, tick;

	if (!mct_boottime || !ch->mct) {
		/* stock's branch without use_alive_mct (nh ipc_chub.c:123-126) */
		tick = ktime_get_boottime_ns();
		writeq(tick, bt);
		chub_note(ch, "boot time: kernel boot time %llu ns (alive MCT not read)", tick);
		return;
	}
	/* ipc_set_chub_boottime (nh ipc_chub.c:73-128): the alive MCT less the boot time in its ticks */
	np = of_find_compatible_node(NULL, NULL, "arm,armv8-timer");
	of_property_read_u32(np, "clock-frequency", &rate);
	of_node_put(np);
	if (rate != 25600000) {		/* stock dt:16313 */
		tick = ktime_get_boottime_ns();
		writeq(tick, bt);
		chub_note(ch, "boot time: kernel boot time %llu ns (timer clock-frequency %u)", tick, rate);
		return;
	}
	mct = (u64)readl(ch->mct + 0x4) << 32;
	mct |= readl(ch->mct);
	tick = mul_u64_u32_div(ktime_get_boottime_ns(), rate, NSEC_PER_SEC);
	writeq(mct - tick, bt);
	chub_note(ch, "boot time: alive MCT %llu, gap %llu", mct, mct - tick);
}

static int chub_alive(struct chub *ch)
{
	int i;

	/* contexthub_ipc_write_event(MAILBOX_EVT_CHUB_ALIVE), nh chub_ipc_if.c:420-456 */
	for (i = 0; i < CHUB_ALIVE_TRIES; i++) {
		reinit_completion(&ch->alive);
		writel(AP_WAKE, ch->mb + MB_ISSR(SR_CHUB_ALIVE));
		writel(BIT(IRQ_NUM_CHUB_ALIVE), ch->mb + MB_INTGR1);
		if (wait_for_completion_timeout(&ch->alive, msecs_to_jiffies(CHUB_ALIVE_MS))) {
			chub_note(ch, "ALIVE answered (try %d)", i + 1);
			return 0;
		}
	}
	chub_note(ch, "ALIVE: no answer in %d x %d ms; INTSR0 %08x INTMSR0 %08x INTSR1 %08x",
		  CHUB_ALIVE_TRIES, CHUB_ALIVE_MS, readl(ch->mb + MB_INTSR0),
		  readl(ch->mb + MB_INTMSR0), readl(ch->mb + MB_INTSR1));
	return -ETIMEDOUT;
}

static int chub_ssp_init(struct chub *ch)
{
	u8 b[8] = { 0 };
	u8 pos[3] = { ch->acc_pos, ch->acc_pos, ch->mag_pos };
	u8 fcd[5];
	u8 info[2] = { ch->ap_type, 0 };
	int ret, i;

	/* initialize_mcu (nh ssp_dev.c:261-357), the steps that need no EFS data */
	for (i = 0; i < 3; i++) {
		ret = ssp_read(ch, SSP_WHOAMI, b, 1);
		if (!ret && b[0] == SSP_DEVICE_ID)
			break;
		usleep_range(5000, 6000);
	}
	ch->whoami = b[0];
	chub_note(ch, "WHOAMI: %d, 0x%02x", ret, b[0]);
	if (ret || b[0] != SSP_DEVICE_ID)
		return ret ?: -ENODEV;
	ret = ssp_write(ch, SSP_AP_INFORMATION, info, sizeof(info));
	if (!ret)
		ret = ssp_write(ch, SSP_SENSOR_FORMATION, pos, sizeof(pos));
	fcd[0] = ch->fcd_axis;
	put_unaligned_le32(ch->fcd_thres, fcd + 1);
	if (!ret)
		ret = ssp_write(ch, SSP_SET_FCD_AXIS_THRES, fcd, sizeof(fcd));
	if (ret)
		return ret;
	memset(b, 0, sizeof(b));
	ret = ssp_read(ch, SSP_SENSOR_SCANNING, b, 8);
	ch->scanning = get_unaligned_le64(b);
	chub_note(ch, "SCANNING: %d, 0x%016llx", ret, ch->scanning);
	if (ret || !ch->scanning)
		return ret ?: -ENODEV;
	memset(b, 0, sizeof(b));
	if (!ssp_read(ch, SSP_FW_REV, b, 4))
		ch->fw_rev = get_unaligned_le32(b);
	chub_note(ch, "FW_REV: %u", ch->fw_rev);
	if (!ssp_read(ch, SSP_GET_ACCEL_RANGE, b, 1))
		ch->accel_range = b[0];
	chub_note(ch, "accel range: %u", ch->accel_range);
	if (ap_wakeup) {
		ssp_write(ch, SSP_AP_STATUS_WAKEUP, NULL, 0);
		ssp_write(ch, SSP_AP_STATUS_SCONTEXT_WAKEUP, NULL, 0);
	}
	return 0;
}

static int chub_register_iio(struct chub *ch);

static int chub_boot_locked(struct chub *ch)
{
	struct arm_smccc_res res;
	unsigned long deadline;
	void *img = NULL;
	size_t isize;
	u32 cfg = 0, st = 0, opt = 0, out = 0, cpu = 0, vts = 0, j, i;
	int ret;

	if (ch->state == CHUB_RUN || ch->state == CHUB_BOOTING)
		return -EBUSY;
	if (ch->booted_once) {
		chub_note(ch, "the hub was booted once in this phone boot: reboot the phone to try again");
		return -EBUSY;
	}
	ch->log_len = 0;
	ch->log[0] = 0;

	/* a: read only: the state stock's first power-on starts from */
	pmu_rd(ch, PMU_CHUB_CONFIGURATION, &cfg);
	pmu_rd(ch, PMU_CHUB_STATUS, &st);
	pmu_rd(ch, PMU_CHUB_OPTION, &opt);
	pmu_rd(ch, PMU_CHUB_OUT, &out);
	pmu_rd(ch, PMU_CHUB_CPU_STATUS, &cpu);
	ret = pmu_rd(ch, PMU_CHUBVTS_STATUS, &vts);
	chub_note(ch, "a: CHUB cfg %08x status %08x option %08x out %08x cpu_status %08x chubvts_status %08x",
		  cfg, st, opt, out, cpu, vts);
	if (ret || !(vts & BIT(0))) {
		chub_note(ch, "a: CHUBVTS is off (stock Linux never powers it): not booting");
		return -ENODEV;
	}
	if ((cfg | st | cpu) & BIT(0) || (opt & BIT(2))) {
		chub_note(ch, "a: CHUB is not in the cold state (domain off, CPU held, no reset option): not booting");
		return -EBUSY;
	}

	ret = chub_load_fw(ch, &img, &isize);
	if (ret)
		return ret;

	ch->state = CHUB_BOOTING;
	reinit_completion(&ch->init_done);

	/* b: the domain (contexthub_blk_poweron -> cal_chub_on, flexpmu_cal_local_s5e9925.h:528-531) */
	ch->booted_once = true;
	chub_note(ch, "b: chub_on");
	pmu_rmw(ch, PMU_CHUB_CONFIGURATION, BIT(0), BIT(0));
	ret = pmu_wait(ch, PMU_CHUB_STATUS, BIT(0), BIT(0));
	if (!ret && !chub_domain_on(ch))
		ret = -EIO;
	if (ret)
		goto fail;
	WRITE_ONCE(ch->hw_on, true);
	if (!chubvts_on(ch)) {
		chub_note(ch, "CHUBVTS went off");
		ret = -EIO;
		goto fail;
	}

	/* c: TZPC (contexthub_set_baaw, nh chub_bootup.c:182-190; dt smc-required) */
	arm_smccc_smc(SMC_CMD_CONN_IF, (EXYNOS_CHUB << 32) | EXYNOS_SET_CONN_TZPC, 0, 0,
		      0, 0, 0, 0, &res);
	chub_note(ch, "c: SMC 0x%x (0x%llx, 0, 0): a0 0x%lx", SMC_CMD_CONN_IF,
		  (EXYNOS_CHUB << 32) | EXYNOS_SET_CONN_TZPC, res.a0);
	if (res.a0) {
		ret = -EIO;
		goto fail;
	}

	/* d: BAAW (nh chub_bootup.c:192-208): per window an offset, then 4 words */
	for (j = 0; j < 2; j++) {
		for (i = 0; i < ch->baaw_sizes[j] * 5; i++) {
			u32 off = ch->baaw_values[j][i - i % 5];

			if (!(i % 5))
				continue;
			writel(ch->baaw_values[j][i], ch->baaw[j] + off + (i % 5 - 1) * 4);
		}
		for (i = 0; i < ch->baaw_sizes[j]; i++) {
			u32 off = ch->baaw_values[j][i * 5];

			chub_note(ch, "d: baaw%u +0x%02x: %08x %08x %08x %08x", j, off,
				  readl(ch->baaw[j] + off), readl(ch->baaw[j] + off + 4),
				  readl(ch->baaw[j] + off + 8), readl(ch->baaw[j] + off + 12));
		}
	}

	/* f: SRAM (contexthub_poweron: memset_io, then imgloader mem_setup's memcpy_toio) */
	memset_io(ch->sram, 0, SRAM_SIZE);
	memcpy_toio(ch->sram, img, ch->fw_size);
	chub_note(ch, "f: SRAM cleared, %u bytes copied", ch->fw_size);

	/* g: EL2 verify and stage 2 (contexthub_imgloader_verify_fw, nh chub.h:605-627) */
	arm_smccc_hvc(HVC_FID_VERIFY_SUBSYSTEM_FW, S2MPU_SUBSYS_CHUB, 0x02800000, ch->fw_size,
		      SRAM_SIZE, 0, 0, 0, &res);
	chub_note(ch, "g: HVC 0x%x (%d, 0x02800000, 0x%x, 0x%x): a0 0x%lx", HVC_FID_VERIFY_SUBSYSTEM_FW,
		  S2MPU_SUBSYS_CHUB, ch->fw_size, SRAM_SIZE, res.a0);
	if (res.a0) {
		ret = -EIO;
		goto fail;
	}
	arm_smccc_hvc(HVC_FID_REQUEST_FW_STAGE2_AP, S2MPU_SUBSYS_CHUB, 0, 0, 0, 0, 0, 0, &res);
	chub_note(ch, "g: HVC 0x%x (%d): a0 0x%lx", HVC_FID_REQUEST_FW_STAGE2_AP, S2MPU_SUBSYS_CHUB, res.a0);
	if (res.a0) {
		ret = -EIO;
		goto fail;
	}

	/* h: IPC (ipc_set_map, nh ipc_chub.c:347-471; cipc_init/cipc_set_map) */
	memset_io(ch->sram + ch->ipc_start, 0, ch->ipc_end - ch->ipc_start);
	writel(LOGBUF_SIZE * LOGBUF_NUM, ch->sram + ch->ipc_start + LOG_OFF(size));
	ret = cipc_map_init(ch, img);
	if (ret)
		goto fail;
	WRITE_ONCE(ch->ipc_ready, true);
	writel(1, ch->dumpgpr);		/* IPC_HW_WRITE_DUMPGPR_CTRL, nh chub_bootup.c:495 */
	chub_set_boottime(ch);
	vfree(img);
	img = NULL;

	/* the interrupts, now that the block is on and the queues exist */
	ch->ipc_err = 0;
	enable_irq(ch->irq_mb);
	enable_irq(ch->irq_wdt);
	ch->irqs_on = true;

	/* i: the hub CPU (contexthub_soc_poweron -> cal_chub_reset_release), then stage 2 again */
	pmu_rmw(ch, PMU_CHUB_CPU_CONFIGURATION, BIT(0), BIT(0));
	ch->cpu_released = true;
	ret = pmu_wait(ch, PMU_CHUB_CPU_STATUS, BIT(0), BIT(0));
	if (ret)
		goto fail;
	deadline = jiffies + msecs_to_jiffies(CHUB_READY_MS);
	arm_smccc_hvc(HVC_FID_REQUEST_FW_STAGE2_AP, S2MPU_SUBSYS_CHUB, 0, 0, 0, 0, 0, 0, &res);
	chub_note(ch, "i: HVC 0x%x (%d): a0 0x%lx (stock only logs a failure here)",
		  HVC_FID_REQUEST_FW_STAGE2_AP, S2MPU_SUBSYS_CHUB, res.a0);

	/* j: ALIVE */
	ret = chub_alive(ch);
	if (ret)
		goto fail;

	/* k: uPMU (contexthub_upmu_init, nh chub_exynos.c:145-160) */
	pmu_rmw(ch, PMU_CHUB_OUT, SEL_UPMU, SEL_UPMU);
	writel(readl(ch->upmu + UPMU_INT_EN) | WAKEUP_REQ | PD_REQ, ch->upmu + UPMU_INT_EN);
	writel(readl(ch->upmu + UPMU_INT_TYPE) | WAKEUP_REQ, ch->upmu + UPMU_INT_TYPE);
	writel(readl(ch->upmu + UPMU_SYSTEM_CTRL) | RESETN_HCU, ch->upmu + UPMU_SYSTEM_CTRL);
	chub_note(ch, "k: uPMU INT_EN %08x INT_TYPE %08x SYSTEM_CTRL %08x",
		  readl(ch->upmu + UPMU_INT_EN), readl(ch->upmu + UPMU_INT_TYPE),
		  readl(ch->upmu + UPMU_SYSTEM_CTRL));

	/* the firmware's ready message: SENSOR_INIT_DONE, within the 5 s from the CPU release */
	if (time_before(jiffies, deadline) &&
	    wait_for_completion_timeout(&ch->init_done, deadline - jiffies))
		chub_note(ch, "ready: SENSOR_INIT_DONE after %u ms",
			  CHUB_READY_MS - jiffies_to_msecs(deadline - jiffies));
	else
		chub_note(ch, "ready: no SENSOR_INIT_DONE within %d ms (stock goes on after 2 s)",
			  CHUB_READY_MS);
	chub_drain_log(ch);

	ret = chub_ssp_init(ch);
	if (ret)
		goto fail;
	ch->state = CHUB_RUN;
	chub_drain_log(ch);
	ret = chub_register_iio(ch);
	if (ret)
		chub_note(ch, "IIO: %d", ret);
	chub_note(ch, "running");
	return 0;

fail:
	chub_note(ch, "boot failed: %d", ret);
	vfree(img);
	chub_drain_log(ch);
	if (stop_on_fail && (ch->hw_on || ch->cpu_released || chub_domain_on(ch))) {
		chub_stop_locked(ch, "boot failed");
		ch->state = CHUB_FAILED;
	} else {
		chub_irqs_off(ch);
		ch->state = CHUB_FAILED;
	}
	return ret;
}

/* ----------------------------------------------------------------- IIO */

static int chub_sensor_set(struct chub_sensor *s, bool on)
{
	u8 b[10] = { s->type };
	int ret;

	/* enable_sensor / ADD_SENSOR (nh ssp_sysfs.c:138-143): delay ms, batch latency 0, options 0 */
	put_unaligned_le32(s->delay_ms, b + 1);
	ret = ssp_write(s->ch, on ? SSP_SENSOR_ADD : SSP_SENSOR_REMOVE, b, on ? 10 : 5);
	if (!ret) {
		s->enabled = on;
		WRITE_ONCE(s->have_sample, false);
	}
	return ret;
}

static void chub_idle(struct work_struct *w)
{
	struct chub_sensor *s = container_of(to_delayed_work(w), struct chub_sensor, idle);

	mutex_lock(&s->ch->lock);
	if (s->enabled && s->ch->state == CHUB_RUN)
		chub_sensor_set(s, false);
	mutex_unlock(&s->ch->lock);
}

static int chub_get_sample(struct chub_sensor *s, u8 *out)
{
	struct chub *ch = s->ch;
	unsigned long flags;
	int ret = 0;

	mutex_lock(&ch->lock);
	if (ch->state != CHUB_RUN)
		ret = -ENODEV;
	else if (!s->enabled)
		ret = chub_sensor_set(s, true);
	if (!ret)	/* armed only while running, under the lock: remove cancels it after */
		mod_delayed_work(system_wq, &s->idle, msecs_to_jiffies(CHUB_IDLE_OFF_MS));
	mutex_unlock(&ch->lock);
	if (ret)
		return ret;
	if (!wait_event_timeout(s->wait, READ_ONCE(s->have_sample),
				msecs_to_jiffies(max_t(u32, CHUB_FIRST_SAMPLE_MS, 2 * s->delay_ms))))
		return -EAGAIN;
	spin_lock_irqsave(&ch->rx_lock, flags);
	memcpy(out, s->data, sizeof(s->data));
	spin_unlock_irqrestore(&ch->rx_lock, flags);
	return 0;
}

#define CHUB_AXIS(t, axis, idx) {					\
	.type = t,							\
	.modified = 1,							\
	.channel2 = IIO_MOD_##axis,					\
	.address = idx,							\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |		\
				    BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
}

static const struct iio_chan_spec chub_accel_channels[] = {
	CHUB_AXIS(IIO_ACCEL, X, 0), CHUB_AXIS(IIO_ACCEL, Y, 1), CHUB_AXIS(IIO_ACCEL, Z, 2),
};

static const struct iio_chan_spec chub_gyro_channels[] = {
	CHUB_AXIS(IIO_ANGL_VEL, X, 0), CHUB_AXIS(IIO_ANGL_VEL, Y, 1), CHUB_AXIS(IIO_ANGL_VEL, Z, 2),
};

static int chub_read_raw(struct iio_dev *indio, struct iio_chan_spec const *chan,
			 int *val, int *val2, long mask)
{
	struct chub_sensor *s = *(struct chub_sensor **)iio_priv(indio);
	u8 d[16];
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		*val = 1000 / s->delay_ms;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		if (chan->type == IIO_ACCEL) {
			/* LSM6DSO through the hub: 4096 counts a g (accel_lsm6dso.c MAX_ACCEL_1G) */
			*val = 0;
			*val2 = 2394202;
			return IIO_VAL_INT_PLUS_NANO;
		}
		/* stock's 1000 dps range (ssp_dev.c:194), 35 mdps a count x 1000 as on the S10e: rad/s */
		*val = 1;
		*val2 = 1637022;
		return IIO_VAL_FRACTIONAL;
	case IIO_CHAN_INFO_RAW:
		ret = chub_get_sample(s, d);
		if (ret)
			return ret;
		if (chan->type == IIO_ACCEL)
			*val = (s16)get_unaligned_le16(d + 2 * chan->address);
		else
			*val = (s32)get_unaligned_le32(d + 4 * chan->address);
		return IIO_VAL_INT;
	}
	return -EINVAL;
}

static const struct iio_info chub_iio_info = {
	.read_raw = chub_read_raw,
};

static int chub_add_sensor(struct chub *ch, int idx, const char *name, u8 type,
			   const struct iio_chan_spec *chans, int n)
{
	struct chub_sensor *s = &ch->sens[idx];
	struct iio_dev *indio;
	int ret;

	if (s->indio)
		return 0;
	if (!(ch->scanning & BIT_ULL(type)))
		return -ENODEV;
	indio = devm_iio_device_alloc(ch->dev, sizeof(s));
	if (!indio)
		return -ENOMEM;
	*(struct chub_sensor **)iio_priv(indio) = s;
	indio->name = name;
	indio->info = &chub_iio_info;
	indio->modes = INDIO_DIRECT_MODE;
	indio->channels = chans;
	indio->num_channels = n;
	ret = devm_iio_device_register(ch->dev, indio);
	if (ret)
		return ret;
	s->indio = indio;
	chub_note(ch, "IIO %s (sensor %u)", name, type);
	return 0;
}

static int chub_register_iio(struct chub *ch)
{
	int ret;

	ret = chub_add_sensor(ch, CHUB_ACC, "chub-accel", SENSOR_ACCEL, chub_accel_channels,
			      ARRAY_SIZE(chub_accel_channels));
	if (ret)
		chub_note(ch, "no accelerometer: %d", ret);
	ret = chub_add_sensor(ch, CHUB_GYRO, "chub-gyro", SENSOR_GYRO, chub_gyro_channels,
			      ARRAY_SIZE(chub_gyro_channels));
	if (ret)
		chub_note(ch, "no gyroscope: %d", ret);
	return ch->sens[CHUB_ACC].indio ? 0 : -ENODEV;
}

/* ----------------------------------------------------------------- sysfs */

static ssize_t boot_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct chub *ch = dev_get_drvdata(dev);
	int ret;

	if (!sysfs_streq(buf, "1"))
		return -EINVAL;
	mutex_lock(&ch->lock);
	ret = chub_boot_locked(ch);
	mutex_unlock(&ch->lock);
	return ret ?: count;
}
static DEVICE_ATTR_WO(boot);

static void chub_sensors_off(struct chub *ch)
{
	int i;

	for (i = 0; i < CHUB_NSENS; i++) {
		cancel_delayed_work_sync(&ch->sens[i].idle);
		mutex_lock(&ch->lock);
		if (ch->sens[i].enabled && ch->state == CHUB_RUN)
			chub_sensor_set(&ch->sens[i], false);
		mutex_unlock(&ch->lock);
	}
}

static ssize_t stop_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct chub *ch = dev_get_drvdata(dev);

	if (!sysfs_streq(buf, "1"))
		return -EINVAL;
	chub_sensors_off(ch);
	mutex_lock(&ch->lock);
	if (ch->state == CHUB_RUN || chub_domain_on(ch)) {
		chub_stop_locked(ch, "requested");
		ch->state = CHUB_STOPPED;
	}
	mutex_unlock(&ch->lock);
	return count;
}
static DEVICE_ATTR_WO(stop);

static ssize_t state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct chub *ch = dev_get_drvdata(dev);
	u32 cfg = 0, st = 0, opt = 0, out = 0, cpu = 0, vts = 0;
	ssize_t n;

	mutex_lock(&ch->lock);
	pmu_rd(ch, PMU_CHUB_CONFIGURATION, &cfg);
	pmu_rd(ch, PMU_CHUB_STATUS, &st);
	pmu_rd(ch, PMU_CHUB_OPTION, &opt);
	pmu_rd(ch, PMU_CHUB_OUT, &out);
	pmu_rd(ch, PMU_CHUB_CPU_STATUS, &cpu);
	pmu_rd(ch, PMU_CHUBVTS_STATUS, &vts);
	n = sysfs_emit(buf, "state %s\npmu chub_cfg %08x chub_status %08x option %08x out %08x cpu_status %08x chubvts_status %08x\n"
		       "whoami 0x%02x fw_rev %u scanning 0x%016llx accel_range %u frames %llu items %llu ipc_err %u\n",
		       chub_state_name[ch->state], cfg, st, opt, out, cpu, vts, ch->whoami,
		       ch->fw_rev, ch->scanning, ch->accel_range, ch->frames, ch->items, ch->ipc_err);
	n += sysfs_emit_at(buf, n, "%s", ch->log);
	mutex_unlock(&ch->lock);
	return n;
}
static DEVICE_ATTR_RO(state);

static struct attribute *chub_attrs[] = {
	&dev_attr_boot.attr,
	&dev_attr_stop.attr,
	&dev_attr_state.attr,
	NULL
};
ATTRIBUTE_GROUPS(chub);

/* ----------------------------------------------------------------- probe */

static void __iomem *chub_map(struct platform_device *pdev, const char *name, bool optional)
{
	struct resource *r = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	if (!r)
		return optional ? NULL : IOMEM_ERR_PTR(-ENODEV);
	/* mapped only; nothing is read or written until the domain is on */
	return devm_ioremap(&pdev->dev, r->start, resource_size(r)) ?: IOMEM_ERR_PTR(-ENOMEM);
}

static int chub_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	static const char * const names[] = { "baaw_c_chub", "baaw_ld_chub" };
	struct chub *ch;
	u32 v, total;
	int ret, i, j;

	BUILD_BUG_ON(sizeof(struct chub_bootargs) != 96);
	BUILD_BUG_ON(offsetof(struct chub_bootargs, boottime) != 80);
	BUILD_BUG_ON(sizeof(struct cipc_user_map_info) != 72);
	BUILD_BUG_ON(sizeof(struct cipc_evt) != 864);
	BUILD_BUG_ON(sizeof(struct cipc_data) != 56);
	BUILD_BUG_ON(sizeof(struct cipc_user) != 872);
	BUILD_BUG_ON(sizeof(struct chub_logbuf_content) != 88);
	BUILD_BUG_ON(sizeof(struct chub_ipc_map_area) > CIPC_START_OFFSET);

	ch = devm_kzalloc(dev, sizeof(*ch), GFP_KERNEL);
	if (!ch)
		return -ENOMEM;
	ch->dev = dev;
	mutex_init(&ch->lock);
	mutex_init(&ch->io_lock);
	spin_lock_init(&ch->rx_lock);
	init_completion(&ch->alive);
	init_completion(&ch->init_done);
	init_completion(&ch->reply);
	INIT_WORK(&ch->stop_work, chub_stop_work);
	INIT_WORK(&ch->log_work, chub_log_work);
	ch->rxbuf = devm_kmalloc(dev, 4096, GFP_KERNEL);
	if (!ch->rxbuf)
		return -ENOMEM;

	ch->pmu = syscon_regmap_lookup_by_compatible("samsung,exynos2200-pmu");
	if (IS_ERR(ch->pmu))
		return dev_err_probe(dev, PTR_ERR(ch->pmu), "no PMU syscon\n");

	ch->mb = chub_map(pdev, "mailbox", false);
	ch->sram = chub_map(pdev, "sram", false);
	ch->dumpgpr = chub_map(pdev, "dumpgpr", false);
	ch->upmu = chub_map(pdev, "upmu", false);
	ch->mct = chub_map(pdev, "mct_alive", true);
	for (j = 0; j < 2; j++)
		ch->baaw[j] = chub_map(pdev, names[j], false);
	if (IS_ERR(ch->mb) || IS_ERR(ch->sram) || IS_ERR(ch->dumpgpr) || IS_ERR(ch->upmu) ||
	    IS_ERR(ch->mct) || IS_ERR(ch->baaw[0]) || IS_ERR(ch->baaw[1]))
		return dev_err_probe(dev, -ENODEV, "register windows missing\n");
	if (resource_size(platform_get_resource_byname(pdev, IORESOURCE_MEM, "sram")) != SRAM_SIZE)
		return dev_err_probe(dev, -EINVAL, "SRAM window is not 0x%x\n", SRAM_SIZE);

	/* stock's baaw,sizes / baaw,values (dt:4676, 4688-4692) */
	ret = of_property_read_u32_array(np, "baaw,sizes", ch->baaw_sizes, 2);
	if (ret || !ch->baaw_sizes[0] || ch->baaw_sizes[0] > 8 || ch->baaw_sizes[1] > 8)
		return dev_err_probe(dev, -EINVAL, "baaw,sizes\n");
	total = 5 * (ch->baaw_sizes[0] + ch->baaw_sizes[1]);
	if (of_property_count_u32_elems(np, "baaw,values") != total)
		return dev_err_probe(dev, -EINVAL, "baaw,values\n");
	for (i = 0, j = 0; j < 2; j++) {
		u32 k;

		for (k = 0; k < ch->baaw_sizes[j] * 5; k++, i++) {
			ret = of_property_read_u32_index(np, "baaw,values", i, &ch->baaw_values[j][k]);
			if (ret)
				return ret;
			/* each window's offset: 4 words inside the 0xc0 BAAW block (stock dt:4708) */
			if (!(k % 5) && ch->baaw_values[j][k] + 16 > 0xc0)
				return dev_err_probe(dev, -EINVAL, "baaw offset 0x%x\n", ch->baaw_values[j][k]);
		}
	}
	of_property_read_u32(np, "ssp-acc-position", &ch->acc_pos);
	of_property_read_u32(np, "ssp-mag-position", &ch->mag_pos);
	of_property_read_u32(np, "ssp-ap-type", &ch->ap_type);
	of_property_read_u32(np, "fcd-axis", &ch->fcd_axis);
	of_property_read_u32(np, "fcd-threshold", &ch->fcd_thres);

	for (i = 0; i < CHUB_NSENS; i++) {
		ch->sens[i].ch = ch;
		ch->sens[i].type = i == CHUB_ACC ? SENSOR_ACCEL : SENSOR_GYRO;
		ch->sens[i].delay_ms = 100;
		init_waitqueue_head(&ch->sens[i].wait);
		INIT_DELAYED_WORK(&ch->sens[i].idle, chub_idle);
	}

	ch->irq_mb = platform_get_irq_byname(pdev, "mailbox");
	ch->irq_wdt = platform_get_irq_byname(pdev, "wdt");
	if (ch->irq_mb < 0 || ch->irq_wdt < 0)
		return dev_err_probe(dev, -ENODEV, "interrupts missing\n");
	ret = devm_request_threaded_irq(dev, ch->irq_mb, NULL, chub_mb_thread,
					IRQF_ONESHOT | IRQF_NO_AUTOEN, "exynos2200-chub", ch);
	if (ret)
		return ret;
	ret = devm_request_irq(dev, ch->irq_wdt, chub_wdt_irq, IRQF_NO_AUTOEN,
			       "exynos2200-chub-wdt", ch);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, ch);
	pmu_rd(ch, PMU_CHUB_STATUS, &v);
	dev_info(dev, "probed: CHUB_STATUS %08x, CHUBVTS %s; write 1 to boot to start the hub\n", v,
		 chubvts_on(ch) ? "on" : "off");
	return 0;
}

static void chub_remove(struct platform_device *pdev)
{
	struct chub *ch = platform_get_drvdata(pdev);

	int i;

	chub_sensors_off(ch);
	mutex_lock(&ch->lock);
	if (ch->state == CHUB_RUN || ch->cpu_released || ch->hw_on)
		chub_stop_locked(ch, "remove");
	else
		chub_irqs_off(ch);
	ch->state = CHUB_STOPPED;
	mutex_unlock(&ch->lock);
	for (i = 0; i < CHUB_NSENS; i++)
		cancel_delayed_work_sync(&ch->sens[i].idle);
	cancel_work_sync(&ch->stop_work);
	cancel_work_sync(&ch->log_work);
}

static const struct of_device_id chub_of_match[] = {
	{ .compatible = "samsung,exynos2200-chub" },
	{ }
};
MODULE_DEVICE_TABLE(of, chub_of_match);

static struct platform_driver chub_driver = {
	.probe = chub_probe,
	.remove = chub_remove,
	.driver = {
		.name = "exynos2200-chub",
		.of_match_table = chub_of_match,
		.dev_groups = chub_groups,
	},
};
module_platform_driver(chub_driver);

MODULE_DESCRIPTION("Exynos 2200 context hub: boot, CIPC, SSP accelerometer and gyroscope");
MODULE_LICENSE("GPL");
