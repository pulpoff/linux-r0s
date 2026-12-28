// SPDX-License-Identifier: GPL-2.0
/*
 * Exynos 2200 (s5e9925) GNSS: Samsung's "Kepler" receiver inside the SoC.
 *
 * Power, firmware and IPC for the phone's own GNSS daemon, with Samsung's
 * /dev/gnss_ipc ABI (ioctl numbers and argument layouts unchanged), so the
 * daemon on the phone's vendor partition can drive it.
 *
 * A port of Samsung's gnssif (GPL-2.0, Copyright (C) 2010 Samsung
 * Electronics), LineageOS android_kernel_samsung_s5e9925 aa11d13:
 *   drivers/soc/samsung/gnssif/   (gnss_*.c, pmu-gnss.c below)
 *   drivers/soc/samsung/cal-if/s5e9925/pmucal/pmucal_gnss_s5e9925.h (pmucal)
 *   drivers/soc/samsung/exynos-s2mpu.c (the two EL2 calls)
 * and the r0s stock device tree (dt-r0s.dts: gnss_mailbox 9901-9913,
 * gnss_rmem 13558-13562, gnssif 14413-14455, s2mpu subsystem-names 17226).
 *
 * Every register, SMC and HVC below is the stock driver's, cited at its use.
 * Hardware is written only from the ioctls (and the probe's stock mailbox
 * mask), never on a timer:
 *   dry_run=1     probe maps and requests, and nothing is read or written;
 *                 the ioctls log what they would write and change nothing
 *   allow_power   POWER_ON / RELEASE_RESET refuse unless set
 *   allow_fw      LOAD_FIRMWARE (and its EL2 verify) refuses unless set
 *   open_gate     the AP-GNSS mailbox clock (CMU_ALIVE): see gnss_mbox_gate()
 * After the hypervisor has verified a subsystem's firmware, an AP read of that
 * region can stall the SoC (seen with MFC). Unless post_verify_access is set,
 * READ_FIRMWARE, LOAD_DATA and the fault dump into the code region are refused
 * after the verify.
 *
 * Not ported: wake locks (no Android suspend blockers), ITMON/debug-snapshot
 * hooks, the CHUB-sensor GPIO and TCXO ioctls (stock has no s5e9925 ops for
 * them either), the M.2/MBIM power GPIO, fault dumps through the mailbox.
 */

#include <linux/arm-smccc.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/regmap.h>
#include <linux/signal.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

/* PMU, base 0x15860000 (pmucal: every GNSS sequence uses these five) */
#define PMU_GNSS_CONFIGURATION	0x3940
#define PMU_GNSS_STATUS		0x3944
#define PMU_GNSS_CTRL_NS	0x3950
#define PMU_GNSS_CTRL_S		0x3954
#define PMU_GNSS_IN		0x3964
#define GNSS_CONFIG_LOCAL_PWR	BIT(0)	/* CONFIGURATION / STATUS bit 0 */
#define GNSS_IN_READY		BIT(4)	/* GNSS_IN, waited for by gnss_init[3] */
#define GNSS_CTRL_NS_RESET_REL	BIT(7)	/* gnss_init[5], cleared by reset_assert[0] */
#define GNSS_CTRL_NS_ACTIVE_CLR	BIT(8)	/* gnss_init[4] clears, active_clear sets */
#define GNSS_CTRL_S_EN		BIT(3)	/* gnss_init[0] */
#define PMU_WAIT_US		200000	/* pmucal_rae_wait: 200000 x udelay(1) */

/* AP<->GNSS mailbox (gnss_mbox.h); dt: num_shared_reg 4 at shared_reg_offset 0x100 */
#define MBOX_MCUCTLR		0x00
#define MBOX_INTGR0		0x08
#define MBOX_INTCR0		0x0c
#define MBOX_INTMR0		0x10
#define MBOX_INTSR0		0x14
#define MBOX_INTMSR0		0x18
#define MBOX_INTGR1		0x1c
#define MBOX_INTCR1		0x20
#define MBOX_INTMR1		0x24
#define MBOX_INTSR1		0x28
#define MBOX_INTMSR1		0x2c
#define MBOX_SR(n)		(0x100 + 4 * (n))
#define MBOX_NUM_SR		4

/* gnssif mbx,* (dt-r0s.dts:14413-14455) */
#define INT_BCMD		0	/* ap2gnss */
#define INT_REQ_FAULT_INFO	1
#define INT_IPC_MSG		2
#define INT_ACK_WAKE_SET	3
#define IRQ_BCMD		0	/* gnss2ap */
#define IRQ_RSP_FAULT_INFO	1
#define IRQ_IPC_MSG		2
#define IRQ_SIMPLE_LOCK		15
#define GNSS2AP_HANDLED		(BIT(IRQ_BCMD) | BIT(IRQ_RSP_FAULT_INFO) | \
				 BIT(IRQ_IPC_MSG) | BIT(IRQ_SIMPLE_LOCK))
/* mbx,reg_bcmd_ctrl = <0 1 2 3>: CTRL0..3 are shared registers 0..3 */
#define BCMD_TIMEOUT_MS		200	/* REQ_BCMD_TIMEOUT */
#define BCMD_BRANCH		0x4	/* BLC_Branch: no return value */
#define SW_INIT_TIMEOUT_MS	1000	/* SW_INIT_TIMEOUT */
#define FAULT_TIMEOUT_MS	1000

/*
 * CMU_ALIVE 0x15800000: CLK_CON_GAT_CLK_BLK_ALIVE_UID_MAILBOX_AP_GNSS_IPCLKPORT_PCLK
 * at +0x2090 (stock cmucal-sfr.c:865, fields 6422-6424; mainline clk-exynos2200.c:2016)
 */
#define CMU_ALIVE_MBOX_AP_GNSS	0x15802090
#define GATE_CG_VAL		BIT(21)
#define GATE_MANUAL		BIT(20)
#define GATE_HWACG		BIT(28)

/*
 * Reserved memory (dt: gnss_rmem 0x8a1600000 + 0x600000) and its layout
 * (gnssif shmem,*): the code region from 0, the IPC region at 0x380000 with
 * RX at +0, TX at +0x40000 and the six ring registers at +0x7ff80.
 */
#define GNSS_SHMEM_BASE		0x8a1600000ULL
#define GNSS_SHMEM_SIZE		0x600000
#define GNSS_CODE_OFFSET	0x0
#define GNSS_CODE_ALLOWED	0x380000
#define GNSS_IPC_OFFSET		0x380000
#define GNSS_IPC_SIZE		0x80000
#define GNSS_IPC_RX_OFFSET	0x0
#define GNSS_IPC_RX_SIZE	0x40000
#define GNSS_IPC_TX_OFFSET	0x40000
#define GNSS_IPC_TX_SIZE	0x3ff80
#define GNSS_IPC_REG_OFFSET	0x7ff80
#define GNSS_FAULT_OFFSET	0x200000	/* fault_info = <1 0x200000 0x180000> */
#define GNSS_FAULT_SIZE		0x180000
/* reg_* = <1 n>: all six in the IPC register area, word n */
#define REG_TX_TAIL		0
#define REG_TX_HEAD		1
#define REG_RX_TAIL		2
#define REG_RX_HEAD		3
#define REG_TX_IPC_MSG		4
#define REG_RX_IPC_MSG		5
#define TX_IPC_MSG_VALUE	0x82	/* shmem_send_ipc: send_int2gnss(shmd, 0x82) */

/* The GNSS's own view of DRAM (shmem,base_addr / base_addr_2nd) */
#define GNSS_VIEW_BASE		0x60000000
#define GNSS_VIEW_BASE_2ND	0xa0000000
#define MEMBASE_ADDR_SHIFT	12

/* BAAW_GNSS_CMGP 0x147e0000 (SZ_64K); the DRAM windows at +0x20 (pmu-gnss.c:30-35) */
#define BAAW_DBUS_OFFSET	0x20

/* EL3: SMC_CMD_CONN_IF (exynos-smc.h:118), (EXYNOS_GNSS 0 << 31) | EXYNOS_SET_CONN_TZPC 0 */
#define SMC_CMD_CONN_IF		0x82000710
#define CONN_IF_GNSS_TZPC	0x0

/* EL2 (exynos-s2mpu.c:527-532, 590-591; the GPU driver uses the same two) */
#define HVC_FID_VERIFY_SUBSYSTEM_FW	0xc6000110
#define HVC_FID_REQUEST_FW_STAGE2_AP	0xc6000111
#define S2MPU_SUBSYS_GNSS		6	/* "GNSS" in subsystem-names (dt-r0s.dts:17226) */
#define S2MPU_FW_ID_SHIFT		32	/* (fw_id << 32) | idx, fw_id 0 */

/* The ABI (gnss_prj.h:40-100) */
#define GNSS_IOC_MAGIC			('K')
#define GNSS_IOCTL_RESET		_IO(GNSS_IOC_MAGIC, 0x00)
#define GNSS_IOCTL_LOAD_FIRMWARE	_IO(GNSS_IOC_MAGIC, 0x01)
#define GNSS_IOCTL_REQ_FAULT_INFO	_IO(GNSS_IOC_MAGIC, 0x02)
#define GNSS_IOCTL_REQ_BCMD		_IO(GNSS_IOC_MAGIC, 0x03)
#define GNSS_IOCTL_READ_FIRMWARE	_IO(GNSS_IOC_MAGIC, 0x04)
#define GNSS_IOCTL_CHANGE_SENSOR_GPIO	_IO(GNSS_IOC_MAGIC, 0x05)
#define GNSS_IOCTL_CHANGE_TCXO_MODE	_IO(GNSS_IOC_MAGIC, 0x06)
#define GNSS_IOCTL_SET_SENSOR_POWER	_IO(GNSS_IOC_MAGIC, 0x07)
#define GNSS_IOCTL_SET_WATCHDOG_RESET	_IO(GNSS_IOC_MAGIC, 0x10)
#define GNSS_IOCTL_READ_SHMEM_SIZE	_IO(GNSS_IOC_MAGIC, 0x11)
#define GNSS_IOCTL_READ_RESET_COUNT	_IO(GNSS_IOC_MAGIC, 0x12)
#define GNSS_IOCTL_RELEASE_RESET	_IO(GNSS_IOC_MAGIC, 0x13)
#define GNSS_IOCTL_POWER_ON		_IO(GNSS_IOC_MAGIC, 0x14)
#define GNSS_IOCTL_GET_SWREG		_IOWR(GNSS_IOC_MAGIC, 0x20, char *)
#define GNSS_IOCTL_GET_APREG		_IOWR(GNSS_IOC_MAGIC, 0x21, char *)

struct kepler_bcmd_args {
	u16 flags;
	u16 cmd_id;
	u32 param1;
	u32 param2;
	u32 ret_val;
};

struct kepler_firmware_args {
	u32 firmware_size;
	u32 offset;
	char __user *firmware_bin;
};
/* GNSS_IOCTL_LOAD_DATA's struct kepler_data_args has the same layout */
#define GNSS_IOCTL_LOAD_DATA	_IOWR(GNSS_IOC_MAGIC, 0x15, struct kepler_firmware_args)

/* Samsung's link header (include/exynos_ipc.h) */
#define EXYNOS_HEADER_SIZE	12
#define EXYNOS_START_MASK	0xabcd
#define EXYNOS_SINGLE_MASK	0xc0	/* frame_first | frame_last, in the cfg high byte */
#define MAX_RXQ_LEN		2048	/* MAX_IOD_RXQ_LEN */
#define MAX_TXQ_LEN		1024	/* MAX_SKB_TXQ_DEPTH */
#define MAX_MSG_LEN		0xffff	/* the header's u16 length */

enum gnss_state {	/* gnss_prj.h:113-119, the same order */
	STATE_OFFLINE,
	STATE_FIRMWARE_DL,
	STATE_ONLINE,
	STATE_HOLD_RESET,
	STATE_FAULT,
};

static const char * const state_name[] = {
	"OFFLINE", "FIRMWARE_DL", "ONLINE", "HOLD_RESET", "FAULT",
};

static bool dry_run;
module_param(dry_run, bool, 0444);
MODULE_PARM_DESC(dry_run, "map and log only: no register, SMC, HVC or memory access");
static bool allow_power;
module_param(allow_power, bool, 0644);
MODULE_PARM_DESC(allow_power, "allow POWER_ON and RELEASE_RESET (PMU, TZPC SMC, BAAW)");
static bool allow_fw;
module_param(allow_fw, bool, 0644);
MODULE_PARM_DESC(allow_fw, "allow LOAD_FIRMWARE and its EL2 verify and stage-2 calls");
static bool open_gate;
module_param(open_gate, bool, 0444);
MODULE_PARM_DESC(open_gate, "set CG_VAL of the AP-GNSS mailbox clock if it is held off");
static bool post_verify_access;
module_param(post_verify_access, bool, 0644);
MODULE_PARM_DESC(post_verify_access, "allow AP access to the code region after the EL2 verify");

struct gnss_irq {
	int num;
	bool on;
};

struct gnss_msg {
	struct list_head list;
	size_t len, off;
	u8 data[];
};

struct exynos_gnss {
	struct device *dev;
	struct regmap *pmu;
	void __iomem *mbox;
	void __iomem *baaw;
	phys_addr_t shmem_phys;
	void *shmem;		/* the whole 6 MiB, write-combined */
	u8 *rxq, *txq;
	u32 *ipc_reg;

	struct gnss_irq irq_mbox, irq_active, irq_wdt, irq_sw_init;
	spinlock_t irq_lock;

	struct mutex lock;	/* control: power, reset, BCMD, firmware */
	spinlock_t mbox_lock;
	enum gnss_state state;
	bool fw_verified;	/* code region protected by EL2 */
	unsigned int reset_count;

	struct completion sw_init, bcmd, fault;

	/* RX: frames from the GNSS, one message per read() */
	struct work_struct rx_work;
	spinlock_t rx_lock;
	struct list_head rxq_list;
	unsigned int rxq_len;
	wait_queue_head_t wq;
	atomic_t opened;

	/* TX: written in order; waits for ring space */
	struct delayed_work tx_work;
	spinlock_t tx_lock;
	struct list_head txq_list;
	unsigned int txq_len;
	u16 frame_seq;
	u8 ch_seq;

	struct miscdevice misc;
};

/* gif_enable_irq / gif_disable_irq: balanced, whoever calls first */
static void girq_on(struct exynos_gnss *g, struct gnss_irq *i)
{
	unsigned long flags;

	if (dry_run)
		return;
	spin_lock_irqsave(&g->irq_lock, flags);
	if (!i->on) {
		enable_irq(i->num);
		i->on = true;
	}
	spin_unlock_irqrestore(&g->irq_lock, flags);
}

/* sync: wait for a running handler; never from that irq's own handler */
static void __girq_off(struct exynos_gnss *g, struct gnss_irq *i, bool sync)
{
	unsigned long flags;
	bool was;

	if (dry_run)
		return;
	spin_lock_irqsave(&g->irq_lock, flags);
	was = i->on;
	if (was) {
		disable_irq_nosync(i->num);
		i->on = false;
	}
	spin_unlock_irqrestore(&g->irq_lock, flags);
	if (was && sync)
		synchronize_irq(i->num);
}

#define girq_off(g, i)	__girq_off(g, i, true)

/* ---- PMU: pmucal_gnss_s5e9925.h sequences, plain register access as pmucal_rae.c:148-184 ---- */

static int gnss_pmu_update(struct exynos_gnss *g, unsigned int reg, u32 mask, u32 val)
{
	if (dry_run) {
		dev_info(g->dev, "dry-run: PMU %#x: mask %#x <- %#x\n", 0x15860000 + reg, mask, val);
		return 0;
	}
	return regmap_update_bits(g->pmu, reg, mask, val);
}

static int gnss_pmu_wait(struct exynos_gnss *g, unsigned int reg, u32 mask, u32 want)
{
	u32 v;
	int ret;

	if (dry_run) {
		dev_info(g->dev, "dry-run: PMU %#x: wait (& %#x) == %#x\n", 0x15860000 + reg, mask, want);
		return 0;
	}
	ret = regmap_read_poll_timeout(g->pmu, reg, v, (v & mask) == want, 10, PMU_WAIT_US);
	if (ret)
		dev_err(g->dev, "PMU %#x: %#x, (& %#x) != %#x after %d us\n",
			0x15860000 + reg, v, mask, want, PMU_WAIT_US);
	return ret;
}

static int gnss_pmu_status(struct exynos_gnss *g, u32 *v)
{
	if (dry_run) {
		*v = 0;
		return 0;
	}
	return regmap_read(g->pmu, PMU_GNSS_STATUS, v);
}

/* gnss_init[] */
static int gnss_pmu_init(struct exynos_gnss *g)
{
	int ret;

	ret = gnss_pmu_update(g, PMU_GNSS_CTRL_S, GNSS_CTRL_S_EN, GNSS_CTRL_S_EN);
	ret = ret ?: gnss_pmu_update(g, PMU_GNSS_CONFIGURATION, GNSS_CONFIG_LOCAL_PWR,
				     GNSS_CONFIG_LOCAL_PWR);
	ret = ret ?: gnss_pmu_wait(g, PMU_GNSS_STATUS, GNSS_CONFIG_LOCAL_PWR, GNSS_CONFIG_LOCAL_PWR);
	ret = ret ?: gnss_pmu_wait(g, PMU_GNSS_IN, GNSS_IN_READY, GNSS_IN_READY);
	ret = ret ?: gnss_pmu_update(g, PMU_GNSS_CTRL_NS, GNSS_CTRL_NS_ACTIVE_CLR, 0);
	ret = ret ?: gnss_pmu_update(g, PMU_GNSS_CTRL_NS, GNSS_CTRL_NS_RESET_REL,
				     GNSS_CTRL_NS_RESET_REL);
	return ret;
}

/* gnss_reset_release[]: gnss_init[] without CTRL_S */
static int gnss_pmu_reset_release(struct exynos_gnss *g)
{
	int ret;

	ret = gnss_pmu_update(g, PMU_GNSS_CONFIGURATION, GNSS_CONFIG_LOCAL_PWR,
			      GNSS_CONFIG_LOCAL_PWR);
	ret = ret ?: gnss_pmu_wait(g, PMU_GNSS_STATUS, GNSS_CONFIG_LOCAL_PWR, GNSS_CONFIG_LOCAL_PWR);
	ret = ret ?: gnss_pmu_wait(g, PMU_GNSS_IN, GNSS_IN_READY, GNSS_IN_READY);
	ret = ret ?: gnss_pmu_update(g, PMU_GNSS_CTRL_NS, GNSS_CTRL_NS_ACTIVE_CLR, 0);
	ret = ret ?: gnss_pmu_update(g, PMU_GNSS_CTRL_NS, GNSS_CTRL_NS_RESET_REL,
				     GNSS_CTRL_NS_RESET_REL);
	return ret;
}

/* gnss_reset_assert[], then pmu-gnss.c's msleep(50) */
static int gnss_pmu_reset_assert(struct exynos_gnss *g)
{
	int ret;

	ret = gnss_pmu_update(g, PMU_GNSS_CTRL_NS, GNSS_CTRL_NS_RESET_REL, 0);
	ret = ret ?: gnss_pmu_update(g, PMU_GNSS_CONFIGURATION, GNSS_CONFIG_LOCAL_PWR, 0);
	ret = ret ?: gnss_pmu_wait(g, PMU_GNSS_STATUS, GNSS_CONFIG_LOCAL_PWR, 0);
	msleep(50);
	return ret;
}

/* ---- mailbox (gnss_mbox.c) ---- */

static void mbox_write(struct exynos_gnss *g, u32 val, unsigned int reg)
{
	if (dry_run) {
		dev_info(g->dev, "dry-run: mailbox %#x <- %#x\n", 0x14c70000 + reg, val);
		return;
	}
	writel(val, g->mbox + reg);
}

static u32 mbox_read(struct exynos_gnss *g, unsigned int reg)
{
	return dry_run ? 0 : readl(g->mbox + reg);
}

static void mbox_set_interrupt(struct exynos_gnss *g, unsigned int n)
{
	mbox_write(g, BIT(n), MBOX_INTGR1);
}

/* gnss_mbox_probe: clear, mask all; gnssif's four register_irq calls then unmask theirs */
static void mbox_init(struct exynos_gnss *g)
{
	unsigned long flags;

	spin_lock_irqsave(&g->mbox_lock, flags);
	mbox_write(g, 0xffff, MBOX_INTCR1);
	mbox_write(g, GENMASK(31, 16), MBOX_INTMR0);
	mbox_write(g, GENMASK(31, 16) & ~(GNSS2AP_HANDLED << 16), MBOX_INTMR0);
	spin_unlock_irqrestore(&g->mbox_lock, flags);
}

/* gnss_mbox_sw_reset with use_sw_reset_reg 0: only the mask is rewritten */
static void mbox_sw_reset(struct exynos_gnss *g)
{
	unsigned long flags;

	spin_lock_irqsave(&g->mbox_lock, flags);
	mbox_write(g, GENMASK(31, 16) & ~(GNSS2AP_HANDLED << 16), MBOX_INTMR0);
	spin_unlock_irqrestore(&g->mbox_lock, flags);
}

static irqreturn_t gnss_mbox_irq(int irq, void *data)
{
	struct exynos_gnss *g = data;
	u32 stat;

	spin_lock(&g->mbox_lock);
	stat = readl(g->mbox + MBOX_INTSR0) & GENMASK(31, 16);
	stat &= ~readl(g->mbox + MBOX_INTMR0) & GENMASK(31, 16);
	writel(stat, g->mbox + MBOX_INTCR0);
	spin_unlock(&g->mbox_lock);
	stat >>= 16;

	if (stat & BIT(IRQ_BCMD))
		complete_all(&g->bcmd);
	if (stat & BIT(IRQ_RSP_FAULT_INFO))
		complete_all(&g->fault);
	if (stat & BIT(IRQ_IPC_MSG))
		queue_work(system_highpri_wq, &g->rx_work);
	if (stat & BIT(IRQ_SIMPLE_LOCK)) {
		/* gnss_mbox_kepler_simple_lock */
		dev_dbg_ratelimited(g->dev, "WAKE interrupt (mbox 15)\n");
		writel(BIT(INT_ACK_WAKE_SET), g->mbox + MBOX_INTGR1);
	}
	stat &= ~GNSS2AP_HANDLED;
	if (stat)
		dev_err_ratelimited(g->dev, "unhandled mailbox interrupts %#x\n", stat);
	return IRQ_HANDLED;
}

/* ---- the GNSS's own interrupts (gnss_keplerctl_device.c) ---- */

static void gnss_set_state(struct exynos_gnss *g, enum gnss_state s)
{
	if (g->state != s)
		dev_info(g->dev, "state %s -> %s\n", state_name[g->state], state_name[s]);
	g->state = s;
	if (s == STATE_OFFLINE || s == STATE_FAULT)
		wake_up(&g->wq);
}

static irqreturn_t gnss_sw_init_irq(int irq, void *data)
{
	struct exynos_gnss *g = data;

	complete_all(&g->sw_init);
	return IRQ_HANDLED;
}

/* threaded (the PMU regmap may sleep); level, so masked until this returns */
static irqreturn_t gnss_active_irq(int irq, void *data)
{
	struct exynos_gnss *g = data;

	dev_err_ratelimited(g->dev, "ACTIVE interrupt: GNSS fault\n");
	WRITE_ONCE(g->state, STATE_FAULT);
	wake_up(&g->wq);
	/* gnss_active_clear[]: GNSS_CTRL_NS |= BIT(8) */
	regmap_update_bits(g->pmu, PMU_GNSS_CTRL_NS, GNSS_CTRL_NS_ACTIVE_CLR,
			   GNSS_CTRL_NS_ACTIVE_CLR);
	return IRQ_HANDLED;
}

static irqreturn_t gnss_wdt_irq(int irq, void *data)
{
	struct exynos_gnss *g = data;

	dev_err_ratelimited(g->dev, "WATCHDOG interrupt: GNSS fault\n");
	__girq_off(g, &g->irq_wdt, false);
	WRITE_ONCE(g->state, STATE_FAULT);
	wake_up(&g->wq);
	return IRQ_HANDLED;
}

/* ---- EL3/EL2 and BAAW ---- */

static int gnss_tzpc(struct exynos_gnss *g)
{
	struct arm_smccc_res res;

	if (dry_run) {
		dev_info(g->dev, "dry-run: SMC %#x(%#x, 0, 0)\n", SMC_CMD_CONN_IF, CONN_IF_GNSS_TZPC);
		return 0;
	}
	arm_smccc_smc(SMC_CMD_CONN_IF, CONN_IF_GNSS_TZPC, 0, 0, 0, 0, 0, 0, &res);
	dev_info(g->dev, "TZPC SMC %#x: a0 %#lx\n", SMC_CMD_CONN_IF, res.a0);
	/* stock: ret = (int)exynos_smc(...); if (ret) fail */
	return (int)res.a0 ? -EIO : 0;
}

static void baaw_write(struct exynos_gnss *g, unsigned int off, u32 val)
{
	u32 rb;

	if (dry_run) {
		dev_info(g->dev, "dry-run: BAAW %#x <- %#x\n", 0x147e0000 + off, val);
		return;
	}
	writel(val, g->baaw + off);
	rb = readl(g->baaw + off);
	if (rb != val)
		dev_err(g->dev, "BAAW %#x: wrote %#x, reads %#x\n", 0x147e0000 + off, val, rb);
}

/* gnss_request_gnss2ap_baaw (pmu-gnss.c:220-251), with this board's shmem */
static void gnss_baaw(struct exynos_gnss *g)
{
	u32 sz = GNSS_SHMEM_SIZE >> MEMBASE_ADDR_SHIFT;
	u32 ap = g->shmem_phys >> MEMBASE_ADDR_SHIFT;
	const unsigned int d = BAAW_DBUS_OFFSET;

	/* DRAM: the GNSS's 0x60000000 and 0xa0000000 both onto the reserved region */
	baaw_write(g, d + 0x00, GNSS_VIEW_BASE >> MEMBASE_ADDR_SHIFT);
	baaw_write(g, d + 0x04, (GNSS_VIEW_BASE >> MEMBASE_ADDR_SHIFT) + sz);
	baaw_write(g, d + 0x08, ap);
	baaw_write(g, d + 0x0c, 0x80000003);
	baaw_write(g, d + 0x10, GNSS_VIEW_BASE_2ND >> MEMBASE_ADDR_SHIFT);
	baaw_write(g, d + 0x14, (GNSS_VIEW_BASE_2ND >> MEMBASE_ADDR_SHIFT) + sz);
	baaw_write(g, d + 0x18, ap);
	baaw_write(g, d + 0x1c, 0x80000003);
	/* "MAILBOX CP APM AP CHUB": GNSS 0xb4c50000-0xb4c90000 -> 0x14c50000 */
	baaw_write(g, 0x00, 0x000b4c50);
	baaw_write(g, 0x04, 0x000b4c90);
	baaw_write(g, 0x08, 0x00014c50);
	baaw_write(g, 0x0c, 0x80000003);
	/* "CHUB_SRAM non cachable": GNSS 0xb1a0f000-0xb1a10000 -> 0x0297f000 */
	baaw_write(g, 0x10, 0x000b1a0f);
	baaw_write(g, 0x14, 0x000b1a10);
	baaw_write(g, 0x18, 0x0000297f);
	baaw_write(g, 0x1c, 0x80000003);
}

/* ---- power (kepler_power_on / kepler_release_reset / kepler_hold_reset) ---- */

/*
 * The common tail of power-on and release (kepler_power_on / kepler_release_reset):
 * SW_INIT, the ACTIVE interrupt on, 100 ms, TZPC, BAAW. On an error ACTIVE is off again.
 */
static int gnss_boot_tail(struct exynos_gnss *g)
{
	long left;
	int ret;

	if (!dry_run) {
		left = wait_for_completion_timeout(&g->sw_init,
						   msecs_to_jiffies(SW_INIT_TIMEOUT_MS));
		girq_off(g, &g->irq_sw_init);
		if (!left) {
			dev_err(g->dev, "no SW_INIT from the GNSS in %d ms\n", SW_INIT_TIMEOUT_MS);
			return -ETIMEDOUT;
		}
		dev_info(g->dev, "SW_INIT\n");
	}
	girq_on(g, &g->irq_active);
	msleep(100);
	ret = gnss_tzpc(g);
	if (ret) {
		girq_off(g, &g->irq_active);
		return ret;
	}
	gnss_baaw(g);
	return 0;
}

static int gnss_power_on(struct exynos_gnss *g)
{
	u32 st;
	int ret;

	if (g->state != STATE_OFFLINE)
		return -EPERM;
	if (!allow_power && !dry_run) {
		dev_err(g->dev, "POWER_ON refused: allow_power=0\n");
		return -EACCES;
	}
	ret = gnss_pmu_status(g, &st);
	if (ret)
		return ret;
	if (st & GNSS_CONFIG_LOCAL_PWR) {
		/* stock would just go on; we don't know who left it on */
		dev_err(g->dev, "GNSS_STATUS %#x: already on, not touched\n", st);
		return -EBUSY;
	}

	mbox_write(g, 0xffff, MBOX_INTCR1);
	reinit_completion(&g->sw_init);
	girq_on(g, &g->irq_sw_init);
	ret = gnss_pmu_init(g);
	if (ret) {
		girq_off(g, &g->irq_sw_init);
		goto off;
	}
	ret = gnss_boot_tail(g);
	if (ret)
		goto off;
	girq_on(g, &g->irq_wdt);
	g->fw_verified = false;
	gnss_set_state(g, dry_run ? STATE_OFFLINE : STATE_ONLINE);
	return 0;

off:
	/* left off, not half-booted (stock leaves it powered) */
	gnss_pmu_reset_assert(g);
	return ret;
}

static int gnss_hold_reset(struct exynos_gnss *g)
{
	int ret;

	if (g->state == STATE_OFFLINE || g->state == STATE_HOLD_RESET)
		return -EPERM;
	girq_off(g, &g->irq_wdt);
	girq_off(g, &g->irq_active);
	ret = gnss_pmu_reset_assert(g);
	mbox_sw_reset(g);
	g->fw_verified = false;
	gnss_set_state(g, STATE_HOLD_RESET);
	return ret;
}

static int gnss_release_reset(struct exynos_gnss *g)
{
	int ret;

	if (g->state != STATE_HOLD_RESET)
		return -EPERM;
	if (!allow_power && !dry_run) {
		dev_err(g->dev, "RELEASE_RESET refused: allow_power=0\n");
		return -EACCES;
	}
	mbox_write(g, 0xffff, MBOX_INTCR1);
	reinit_completion(&g->sw_init);
	girq_on(g, &g->irq_sw_init);
	ret = gnss_pmu_reset_release(g);
	if (ret) {
		girq_off(g, &g->irq_sw_init);
		goto off;
	}
	ret = gnss_boot_tail(g);
	if (ret)
		goto off;
	girq_on(g, &g->irq_wdt);
	g->reset_count++;
	gnss_set_state(g, STATE_ONLINE);
	return 0;

off:
	gnss_pmu_reset_assert(g);
	return ret;
}

/* ---- BCMD (kepler_req_bcmd) ---- */

static long gnss_bcmd(struct exynos_gnss *g, void __user *uarg)
{
	struct kepler_bcmd_args a;
	long left;
	u32 ret_val;

	if (copy_from_user(&a, uarg, sizeof(a)))
		return -EFAULT;
	if (g->state != STATE_ONLINE)
		return -EPERM;
	dev_info(g->dev, "BCMD cmd %#x flags %#x param1 %#x param2 %#x\n",
		 a.cmd_id, a.flags, a.param1, a.param2);
	mbox_write(g, ((u32)a.flags << 16) + a.cmd_id, MBOX_SR(0));
	mbox_write(g, a.param1, MBOX_SR(1));
	mbox_write(g, a.param2, MBOX_SR(2));
	mbox_write(g, 0xff, MBOX_SR(3));	/* the stock magic: not yet answered */
	reinit_completion(&g->bcmd);
	mbox_set_interrupt(g, INT_BCMD);
	if (a.cmd_id == BCMD_BRANCH || dry_run)
		return 0;
	left = wait_for_completion_interruptible_timeout(&g->bcmd,
							 msecs_to_jiffies(BCMD_TIMEOUT_MS));
	if (left < 0)
		return left;
	if (!left) {
		dev_err(g->dev, "BCMD %#x: no answer in %d ms\n", a.cmd_id, BCMD_TIMEOUT_MS);
		return -EIO;
	}
	ret_val = mbox_read(g, MBOX_SR(3));
	dev_info(g->dev, "BCMD %#x returned %#x\n", a.cmd_id, ret_val);
	a.ret_val = ret_val;
	if (copy_to_user(uarg, &a, sizeof(a)))
		return -EFAULT;
	return ret_val;
}

/* ---- firmware and data (gnss_io_device.c:392-571) ---- */

static bool in_code(u32 off, u32 size)
{
	return off >= GNSS_CODE_OFFSET && off - GNSS_CODE_OFFSET <= GNSS_CODE_ALLOWED &&
	       size <= GNSS_CODE_ALLOWED;
}

static bool in_shmem(u32 off, u32 size)
{
	return size <= GNSS_SHMEM_SIZE && off <= GNSS_SHMEM_SIZE - size;
}

static bool touches_code(u32 off, u32 size)
{
	return off < GNSS_CODE_OFFSET + GNSS_CODE_ALLOWED && (u64)off + size > GNSS_CODE_OFFSET;
}

static long gnss_copy_in(struct exynos_gnss *g, void __user *uarg, bool firmware)
{
	struct kepler_firmware_args a;
	struct arm_smccc_res res;

	if (copy_from_user(&a, uarg, sizeof(a)))
		return -EFAULT;
	if (!in_code(a.offset, a.firmware_size) || !in_shmem(a.offset, a.firmware_size)) {
		dev_err(g->dev, "%s: offset %#x size %#x outside the code region\n",
			firmware ? "firmware" : "data", a.offset, a.firmware_size);
		return -EFAULT;
	}
	if (firmware && !allow_fw) {
		dev_err(g->dev, "LOAD_FIRMWARE refused: allow_fw=0\n");
		return -EACCES;
	}
	if (g->fw_verified && !post_verify_access && touches_code(a.offset, a.firmware_size)) {
		dev_err(g->dev, "%s at %#x: the code region is EL2's since the verify\n",
			firmware ? "firmware" : "data", a.offset);
		return -EPERM;
	}
	dev_info(g->dev, "%s: %#x bytes at +%#x\n", firmware ? "firmware" : "data",
		 a.firmware_size, a.offset);
	if (dry_run)
		return 0;
	if (copy_from_user(g->shmem + a.offset, a.firmware_bin, a.firmware_size))
		return -EFAULT;
	wmb();
	if (!firmware)
		return 0;

	/* exynos_s2mpu_verify_subsystem_fw("GNSS", 0, base + code_offset, size, code_allowed) */
	arm_smccc_hvc(HVC_FID_VERIFY_SUBSYSTEM_FW,
		      (0UL << S2MPU_FW_ID_SHIFT) | S2MPU_SUBSYS_GNSS,
		      g->shmem_phys + GNSS_CODE_OFFSET, a.firmware_size, GNSS_CODE_ALLOWED,
		      0, 0, 0, &res);
	dev_info(g->dev, "fw verify: a0 %#lx\n", res.a0);
	if (res.a0)
		return -EIO;
	g->fw_verified = true;
	/* exynos_s2mpu_request_fw_stage2_ap("GNSS") */
	arm_smccc_hvc(HVC_FID_REQUEST_FW_STAGE2_AP, S2MPU_SUBSYS_GNSS, 0, 0, 0, 0, 0, 0, &res);
	dev_info(g->dev, "fw stage2 ap: a0 %#lx\n", res.a0);
	return res.a0 ? -EACCES : 0;
}

static long gnss_copy_out(struct exynos_gnss *g, void __user *uarg)
{
	struct kepler_firmware_args a;

	if (copy_from_user(&a, uarg, sizeof(a)))
		return -EFAULT;
	if (!in_shmem(a.offset, a.firmware_size))
		return -EFAULT;
	if (g->fw_verified && !post_verify_access && touches_code(a.offset, a.firmware_size)) {
		dev_err(g->dev, "READ_FIRMWARE at %#x: the code region is EL2's since the verify\n",
			a.offset);
		return -EPERM;
	}
	if (dry_run)
		return -EAGAIN;
	rmb();
	return copy_to_user(a.firmware_bin, g->shmem + a.offset, a.firmware_size) ? -EFAULT : 0;
}

/* kepler_req_fault_info, shmem fault area (fault_info device 1) */
static long gnss_fault_info(struct exynos_gnss *g, void __user *uarg)
{
	long left;
	u32 size;

	if (dry_run || g->state == STATE_OFFLINE)
		return -EPERM;
	reinit_completion(&g->fault);
	mbox_set_interrupt(g, INT_REQ_FAULT_INFO);
	left = wait_for_completion_timeout(&g->fault, msecs_to_jiffies(FAULT_TIMEOUT_MS));
	if (!left)
		return -EIO;
	size = mbox_read(g, MBOX_SR(3));
	if (size > GNSS_FAULT_SIZE)
		return -EFAULT;
	/* the fault area lies inside the code region */
	if (g->fw_verified && !post_verify_access)
		return -EPERM;
	if (size && copy_to_user(uarg, g->shmem + GNSS_FAULT_OFFSET, size))
		return -EFAULT;
	return size;
}

/* ---- IPC rings (gnss_link_device_shmem.c) ---- */

static u32 ipc_reg_get(struct exynos_gnss *g, unsigned int n)
{
	return READ_ONCE(g->ipc_reg[n]);
}

static void ipc_reg_set(struct exynos_gnss *g, unsigned int n, u32 v)
{
	WRITE_ONCE(g->ipc_reg[n], v);
}

static void circ_read(u8 *dst, const u8 *q, u32 qsize, u32 out, u32 len)
{
	u32 n = min(len, qsize - out);

	memcpy(dst, q + out, n);
	memcpy(dst + n, q, len - n);
}

static void circ_write(u8 *q, const u8 *src, u32 qsize, u32 in, u32 len)
{
	u32 n = min(len, qsize - in);

	memcpy(q + in, src, n);
	memcpy(q, src + n, len - n);
}

static u32 frame_len(const u8 *h)
{
	return get_unaligned_le16(h + 6);
}

static u32 frame_total(const u8 *h)
{
	return ALIGN(frame_len(h), 4);
}

static void gnss_rx_work(struct work_struct *w)
{
	struct exynos_gnss *g = container_of(w, struct exynos_gnss, rx_work);
	const u32 qsize = GNSS_IPC_RX_SIZE;
	u8 hdr[EXYNOS_HEADER_SIZE];
	u32 in, out, rest, tot, len;
	struct gnss_msg *m;
	unsigned long flags;

	in = ipc_reg_get(g, REG_RX_HEAD);
	out = ipc_reg_get(g, REG_RX_TAIL);
	if (in >= qsize || out >= qsize) {
		dev_err_ratelimited(g->dev, "RXQ invalid: in %u out %u\n", in, out);
		return;
	}
	rmb();
	rest = in >= out ? in - out : qsize - out + in;
	while (rest >= EXYNOS_HEADER_SIZE) {
		circ_read(hdr, g->rxq, qsize, out, EXYNOS_HEADER_SIZE);
		if (get_unaligned_le16(hdr) != EXYNOS_START_MASK) {
			dev_err_ratelimited(g->dev, "RX: bad frame start %02x%02x\n", hdr[1], hdr[0]);
			break;	/* stock leaves the queue as it is (bad_msg) */
		}
		len = frame_len(hdr);
		tot = frame_total(hdr);
		if (len < EXYNOS_HEADER_SIZE || tot > rest) {
			dev_err_ratelimited(g->dev, "RX: frame %u/%u > %u\n", len, tot, rest);
			break;
		}
		m = kmalloc(struct_size(m, data, len - EXYNOS_HEADER_SIZE), GFP_KERNEL);
		if (!m)
			break;	/* the rest stays in the ring, as stock's no_mem */
		m->len = len - EXYNOS_HEADER_SIZE;
		m->off = 0;
		circ_read(m->data, g->rxq, qsize, (out + EXYNOS_HEADER_SIZE) % qsize, m->len);
		out = (out + tot) % qsize;
		rest -= tot;

		spin_lock_irqsave(&g->rx_lock, flags);
		if (atomic_read(&g->opened) <= 0 || g->rxq_len >= MAX_RXQ_LEN) {
			spin_unlock_irqrestore(&g->rx_lock, flags);
			dev_err_ratelimited(g->dev, "RX: %s, frame dropped\n",
					    g->rxq_len >= MAX_RXQ_LEN ? "reader is not reading" :
					    "nobody has the device open");
			kfree(m);
			continue;
		}
		list_add_tail(&m->list, &g->rxq_list);
		g->rxq_len++;
		spin_unlock_irqrestore(&g->rx_lock, flags);
	}
	mb();
	ipc_reg_set(g, REG_RX_TAIL, out);
	wake_up(&g->wq);
}

/* write as many queued frames as fit, then one interrupt (shmem_send_ipc) */
static void gnss_tx_flush(struct exynos_gnss *g)
{
	const u32 qsize = GNSS_IPC_TX_SIZE;
	struct gnss_msg *m, *t;
	unsigned long flags;
	u32 in, out, space;
	bool sent = false;

	spin_lock_irqsave(&g->tx_lock, flags);
	list_for_each_entry_safe(m, t, &g->txq_list, list) {
		in = ipc_reg_get(g, REG_TX_HEAD);
		out = ipc_reg_get(g, REG_TX_TAIL);
		if (in >= qsize || out >= qsize) {
			dev_err_ratelimited(g->dev, "TXQ invalid: in %u out %u\n", in, out);
			break;
		}
		space = in < out ? out - in - 1 : qsize + out - in - 1;
		if (space < m->len) {
			schedule_delayed_work(&g->tx_work, msecs_to_jiffies(1));
			break;
		}
		circ_write(g->txq, m->data, qsize, in, m->len);
		wmb();
		ipc_reg_set(g, REG_TX_HEAD, (in + m->len) % qsize);
		list_del(&m->list);
		g->txq_len--;
		kfree(m);
		sent = true;
	}
	spin_unlock_irqrestore(&g->tx_lock, flags);
	if (sent) {
		wmb();
		ipc_reg_set(g, REG_TX_IPC_MSG, TX_IPC_MSG_VALUE);
		mbox_set_interrupt(g, INT_IPC_MSG);
	}
}

static void gnss_tx_work(struct work_struct *w)
{
	gnss_tx_flush(container_of(to_delayed_work(w), struct exynos_gnss, tx_work));
}

static void gnss_purge(struct list_head *l, unsigned int *n)
{
	struct gnss_msg *m, *t;

	list_for_each_entry_safe(m, t, l, list) {
		list_del(&m->list);
		kfree(m);
	}
	*n = 0;
}

/* ---- /dev/gnss_ipc (gnss_io_device.c) ---- */

static struct exynos_gnss *file_gnss(struct file *f)
{
	return container_of(f->private_data, struct exynos_gnss, misc);
}

static int gnss_open(struct inode *inode, struct file *f)
{
	struct exynos_gnss *g = file_gnss(f);

	dev_info(g->dev, "opened (%d) by %s\n", atomic_inc_return(&g->opened), current->comm);
	return 0;
}

static int gnss_release(struct inode *inode, struct file *f)
{
	struct exynos_gnss *g = file_gnss(f);
	unsigned long flags;

	if (atomic_dec_and_test(&g->opened)) {
		spin_lock_irqsave(&g->rx_lock, flags);
		gnss_purge(&g->rxq_list, &g->rxq_len);
		spin_unlock_irqrestore(&g->rx_lock, flags);
	}
	return 0;
}

static __poll_t gnss_poll(struct file *f, poll_table *wait)
{
	struct exynos_gnss *g = file_gnss(f);

	poll_wait(f, &g->wq, wait);
	if (READ_ONCE(g->rxq_len) && g->state == STATE_ONLINE)
		return EPOLLIN | EPOLLRDNORM;
	if (g->state == STATE_OFFLINE || g->state == STATE_FAULT)
		return EPOLLHUP;
	return 0;
}

/* stock returns SIGHUP (1) for both when the GNSS is not online: kept, the daemon expects it */
static ssize_t gnss_read(struct file *f, char __user *buf, size_t count, loff_t *pos)
{
	struct exynos_gnss *g = file_gnss(f);
	struct gnss_msg *m;
	unsigned long flags;
	size_t n;

	if (g->state != STATE_ONLINE)
		return SIGHUP;
	spin_lock_irqsave(&g->rx_lock, flags);
	m = list_first_entry_or_null(&g->rxq_list, struct gnss_msg, list);
	if (m)
		list_del(&m->list);
	spin_unlock_irqrestore(&g->rx_lock, flags);
	if (!m)
		return 0;
	n = min(count, m->len - m->off);
	if (copy_to_user(buf, m->data + m->off, n)) {
		spin_lock_irqsave(&g->rx_lock, flags);
		list_add(&m->list, &g->rxq_list);
		spin_unlock_irqrestore(&g->rx_lock, flags);
		return -EFAULT;
	}
	m->off += n;
	spin_lock_irqsave(&g->rx_lock, flags);
	if (m->off < m->len) {
		list_add(&m->list, &g->rxq_list);	/* the rest on the next read */
	} else {
		g->rxq_len--;
		kfree(m);
	}
	spin_unlock_irqrestore(&g->rx_lock, flags);
	return n;
}

static ssize_t gnss_write(struct file *f, const char __user *data, size_t count, loff_t *pos)
{
	struct exynos_gnss *g = file_gnss(f);
	struct gnss_msg *m;
	unsigned long flags;
	size_t len = EXYNOS_HEADER_SIZE + count;
	u8 *h;

	if (g->state != STATE_ONLINE)
		return SIGHUP;
	if (len > MAX_MSG_LEN)
		return -EMSGSIZE;
	m = kzalloc(struct_size(m, data, ALIGN(len, 4)), GFP_KERNEL);
	if (!m)
		return -ENOMEM;
	if (copy_from_user(m->data + EXYNOS_HEADER_SIZE, data, count)) {
		kfree(m);
		return -EFAULT;
	}
	m->len = ALIGN(len, 4);

	spin_lock_irqsave(&g->tx_lock, flags);
	if (g->txq_len >= MAX_TXQ_LEN) {
		spin_unlock_irqrestore(&g->tx_lock, flags);
		kfree(m);
		return -ENOBUFS;
	}
	/* exynos_build_header: start, frame seq, single-frame cfg, length, ch 0, ch seq */
	h = m->data;
	put_unaligned_le16(EXYNOS_START_MASK, h);
	put_unaligned_le16(++g->frame_seq, h + 2);
	put_unaligned_le16(EXYNOS_SINGLE_MASK << 8, h + 4);
	put_unaligned_le16(len, h + 6);
	h[8] = 0;
	h[9] = ++g->ch_seq;
	list_add_tail(&m->list, &g->txq_list);
	g->txq_len++;
	spin_unlock_irqrestore(&g->tx_lock, flags);

	gnss_tx_flush(g);
	return count;
}

/*
 * gnss_get_apreg reads offsets of another SoC (pmu-gnss.h:24-27); here the
 * same struct holds this SoC's pmucal registers, DEBUG left 0.
 */
static long gnss_apreg(struct exynos_gnss *g, void __user *uarg)
{
	u32 r[4] = { 0 };	/* CTRL_NS, CTRL_S, STAT, DEBUG */

	if (!dry_run &&
	    (regmap_read(g->pmu, PMU_GNSS_CTRL_NS, &r[0]) ||
	     regmap_read(g->pmu, PMU_GNSS_CTRL_S, &r[1]) ||
	     regmap_read(g->pmu, PMU_GNSS_STATUS, &r[2])))
		return -EIO;
	dev_info(g->dev, "APREG CTRL_NS %#010x CTRL_S %#010x STAT %#010x\n", r[0], r[1], r[2]);
	return copy_to_user(uarg, r, sizeof(r)) ? -EFAULT : 0;
}

static long gnss_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct exynos_gnss *g = file_gnss(f);
	void __user *uarg = (void __user *)arg;
	unsigned long flags;
	long ret;

	mutex_lock(&g->lock);
	switch (cmd) {
	case GNSS_IOCTL_POWER_ON:
		dev_info(g->dev, "POWER_ON\n");
		ret = gnss_power_on(g);
		break;
	case GNSS_IOCTL_RESET:
		dev_info(g->dev, "RESET (hold)\n");
		ret = gnss_hold_reset(g);
		spin_lock_irqsave(&g->rx_lock, flags);
		gnss_purge(&g->rxq_list, &g->rxq_len);
		spin_unlock_irqrestore(&g->rx_lock, flags);
		break;
	case GNSS_IOCTL_RELEASE_RESET:
		dev_info(g->dev, "RELEASE_RESET\n");
		ret = gnss_release_reset(g);
		break;
	case GNSS_IOCTL_REQ_BCMD:
		ret = gnss_bcmd(g, uarg);
		break;
	case GNSS_IOCTL_LOAD_FIRMWARE:
		ret = gnss_copy_in(g, uarg, true);
		break;
	case GNSS_IOCTL_LOAD_DATA:
		ret = gnss_copy_in(g, uarg, false);
		break;
	case GNSS_IOCTL_READ_FIRMWARE:
		ret = gnss_copy_out(g, uarg);
		break;
	case GNSS_IOCTL_REQ_FAULT_INFO:
		ret = gnss_fault_info(g, uarg);
		break;
	case GNSS_IOCTL_READ_SHMEM_SIZE:
		ret = GNSS_SHMEM_SIZE;
		break;
	case GNSS_IOCTL_READ_RESET_COUNT:
		ret = g->reset_count;
		break;
	case GNSS_IOCTL_GET_APREG:
		ret = gnss_apreg(g, uarg);
		break;
	case GNSS_IOCTL_CHANGE_SENSOR_GPIO:
	case GNSS_IOCTL_CHANGE_TCXO_MODE:
	case GNSS_IOCTL_SET_SENSOR_POWER:
		/* stock has no s5e9925 op for these: -EFAULT, as stock returns */
		dev_info(g->dev, "ioctl %#x: no op on this SoC\n", cmd);
		ret = -EFAULT;
		break;
	default:
		/*
		 * SET_WATCHDOG_RESET (stock: expire the AP watchdog for a dump),
		 * GET_SWREG (no s5e9925 op in stock either) and the unknown
		 */
		dev_info(g->dev, "ioctl %#x not supported\n", cmd);
		ret = -EINVAL;
		break;
	}
	mutex_unlock(&g->lock);
	return ret;
}

static const struct file_operations gnss_fops = {
	.owner		= THIS_MODULE,
	.open		= gnss_open,
	.release	= gnss_release,
	.poll		= gnss_poll,
	.read		= gnss_read,
	.write		= gnss_write,
	.unlocked_ioctl	= gnss_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
	.llseek		= noop_llseek,
};

/* ---- sysfs ---- */

static ssize_t gnss_status_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct exynos_gnss *g = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", state_name[g->state]);
}
static DEVICE_ATTR_RO(gnss_status);

/* the five PMU registers (always on: pmucal reads them with plain loads) */
static ssize_t pmu_show(struct device *dev, struct device_attribute *a, char *buf)
{
	static const unsigned int r[] = { PMU_GNSS_CONFIGURATION, PMU_GNSS_STATUS,
					  PMU_GNSS_CTRL_NS, PMU_GNSS_CTRL_S, PMU_GNSS_IN };
	struct exynos_gnss *g = dev_get_drvdata(dev);
	int i, n = 0;
	u32 v;

	if (dry_run)
		return sysfs_emit(buf, "dry-run\n");
	for (i = 0; i < ARRAY_SIZE(r); i++) {
		if (regmap_read(g->pmu, r[i], &v))
			return -EIO;
		n += sysfs_emit_at(buf, n, "%#x %08x\n", 0x15860000 + r[i], v);
	}
	return n;
}
static DEVICE_ATTR_RO(pmu);

static ssize_t mbox_status_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct exynos_gnss *g = dev_get_drvdata(dev);
	int i, n = 0;

	if (dry_run)
		return sysfs_emit(buf, "dry-run\n");
	/* the registers stock reads (gnss_mbox.c:179, 231, 247, 276, 279) */
	n += sysfs_emit_at(buf, n, "MCUCTLR %08x INTMR0 %08x INTSR0 %08x\n",
			   readl(g->mbox + MBOX_MCUCTLR), readl(g->mbox + MBOX_INTMR0),
			   readl(g->mbox + MBOX_INTSR0));
	for (i = 0; i < MBOX_NUM_SR; i++)
		n += sysfs_emit_at(buf, n, "CTRL%d: 0x%08X\n", i, readl(g->mbox + MBOX_SR(i)));
	return n;
}
static DEVICE_ATTR_RO(mbox_status);

static struct attribute *gnss_attrs[] = {
	&dev_attr_gnss_status.attr,
	&dev_attr_pmu.attr,
	&dev_attr_mbox_status.attr,
	NULL,
};
ATTRIBUTE_GROUPS(gnss);

/* ---- probe ---- */

static int gnss_get_rmem(struct exynos_gnss *g)
{
	struct device_node *np = g->dev->of_node, *rn;
	struct reserved_mem *rmem;
	const char *path;

	rn = of_parse_phandle(np, "memory-region", 0);
	/* a runtime overlay can't take a phandle of an unlabelled base node: the path */
	if (!rn && !of_property_read_string(np, "samsung,rmem-path", &path))
		rn = of_find_node_by_path(path);
	if (!rn)
		return dev_err_probe(g->dev, -EINVAL, "no memory-region\n");
	rmem = of_reserved_mem_lookup(rn);
	of_node_put(rn);
	if (!rmem)
		return dev_err_probe(g->dev, -EINVAL, "memory-region is not reserved\n");
	if (rmem->base != GNSS_SHMEM_BASE || rmem->size != GNSS_SHMEM_SIZE)
		return dev_err_probe(g->dev, -EINVAL, "memory-region %pa+%pa is not stock's\n",
				     &rmem->base, &rmem->size);
	g->shmem_phys = rmem->base;
	g->shmem = devm_memremap(g->dev, rmem->base, rmem->size, MEMREMAP_WC);
	if (IS_ERR(g->shmem))
		return PTR_ERR(g->shmem);
	g->rxq = g->shmem + GNSS_IPC_OFFSET + GNSS_IPC_RX_OFFSET;
	g->txq = g->shmem + GNSS_IPC_OFFSET + GNSS_IPC_TX_OFFSET;
	g->ipc_reg = g->shmem + GNSS_IPC_OFFSET + GNSS_IPC_REG_OFFSET;
	return 0;
}

static int gnss_irq(struct exynos_gnss *g, const char *name, irq_handler_t fn,
		    bool threaded, struct gnss_irq *out)
{
	struct platform_device *pdev = to_platform_device(g->dev);
	int irq, ret;

	irq = platform_get_irq_byname(pdev, name);
	if (irq < 0)
		return irq;
	/* all off until the ioctls want them (stock requests them enabled) */
	if (threaded)
		ret = devm_request_threaded_irq(g->dev, irq, NULL, fn,
						IRQF_ONESHOT | IRQF_NO_AUTOEN, name, g);
	else
		ret = devm_request_irq(g->dev, irq, fn, IRQF_NO_AUTOEN, name, g);
	if (ret)
		return dev_err_probe(g->dev, ret, "irq %s\n", name);
	out->num = irq;
	out->on = false;
	return 0;
}

/*
 * The AP-GNSS mailbox's APB clock. Mainline's cmu_alive init sets MANUAL on
 * every gate it lists (exynos_arm64_init_clocks), this one included, and
 * exports no clock for it: if the bootloader left CG_VAL 0 the clock is now
 * held off and the first mailbox access stalls the bus. CMU_ALIVE itself is
 * always on and mapped by the clock driver, so this read is safe.
 */
static int gnss_mbox_gate(struct exynos_gnss *g)
{
	void __iomem *gate;
	u32 v;

	gate = devm_ioremap(g->dev, CMU_ALIVE_MBOX_AP_GNSS, 4);
	if (!gate)
		return -ENOMEM;
	v = readl(gate);
	dev_info(g->dev, "mailbox clock gate %#x: %#010x\n", CMU_ALIVE_MBOX_AP_GNSS, v);
	if (!(v & GATE_MANUAL) || (v & GATE_CG_VAL))
		return 0;
	if (!open_gate)
		return dev_err_probe(g->dev, -ENODEV,
				     "mailbox clock held off (MANUAL, CG_VAL 0); open_gate=1 sets CG_VAL\n");
	writel(v | GATE_CG_VAL, gate);
	v = readl(gate);
	dev_info(g->dev, "mailbox clock gate now %#010x\n", v);
	return (v & GATE_CG_VAL) ? 0 : -EIO;
}

static int exynos_gnss_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos_gnss *g;
	int ret;

	g = devm_kzalloc(dev, sizeof(*g), GFP_KERNEL);
	if (!g)
		return -ENOMEM;
	g->dev = dev;
	mutex_init(&g->lock);
	spin_lock_init(&g->mbox_lock);
	spin_lock_init(&g->rx_lock);
	spin_lock_init(&g->tx_lock);
	spin_lock_init(&g->irq_lock);
	INIT_LIST_HEAD(&g->rxq_list);
	INIT_LIST_HEAD(&g->txq_list);
	init_waitqueue_head(&g->wq);
	init_completion(&g->sw_init);
	init_completion(&g->bcmd);
	init_completion(&g->fault);
	INIT_WORK(&g->rx_work, gnss_rx_work);
	INIT_DELAYED_WORK(&g->tx_work, gnss_tx_work);
	g->state = STATE_OFFLINE;
	platform_set_drvdata(pdev, g);

	g->pmu = syscon_regmap_lookup_by_phandle(dev->of_node, "samsung,pmu-syscon");
	if (IS_ERR(g->pmu))
		return dev_err_probe(dev, PTR_ERR(g->pmu), "no PMU\n");
	g->mbox = devm_platform_ioremap_resource_byname(pdev, "mbox");
	if (IS_ERR(g->mbox))
		return PTR_ERR(g->mbox);
	g->baaw = devm_platform_ioremap_resource_byname(pdev, "baaw");
	if (IS_ERR(g->baaw))
		return PTR_ERR(g->baaw);
	ret = gnss_get_rmem(g);
	if (ret)
		return ret;

	ret = gnss_irq(g, "mbox", gnss_mbox_irq, false, &g->irq_mbox);
	ret = ret ?: gnss_irq(g, "active", gnss_active_irq, true, &g->irq_active);
	ret = ret ?: gnss_irq(g, "watchdog", gnss_wdt_irq, true, &g->irq_wdt);
	ret = ret ?: gnss_irq(g, "sw_init", gnss_sw_init_irq, false, &g->irq_sw_init);
	if (ret)
		return ret;

	if (!dry_run) {
		ret = gnss_mbox_gate(g);
		if (ret)
			return ret;
		/* stock's probe: the mailbox cleared and masked, the IPC region zeroed */
		mbox_init(g);
		memset(g->shmem + GNSS_IPC_OFFSET, 0, GNSS_IPC_SIZE);
		wmb();
		girq_on(g, &g->irq_mbox);
	}

	g->misc.minor = MISC_DYNAMIC_MINOR;
	g->misc.name = "gnss_ipc";	/* gnssif device_node_name */
	g->misc.fops = &gnss_fops;
	g->misc.parent = dev;
	ret = misc_register(&g->misc);
	if (ret)
		return ret;

	dev_info(dev, "Kepler GNSS: shmem %pa, %s%s%s\n", &g->shmem_phys,
		 dry_run ? "dry run" : "mailbox masked",
		 allow_power ? ", power allowed" : "", allow_fw ? ", firmware allowed" : "");
	return 0;
}

static void exynos_gnss_remove(struct platform_device *pdev)
{
	struct exynos_gnss *g = platform_get_drvdata(pdev);

	misc_deregister(&g->misc);
	mutex_lock(&g->lock);
	if (g->state != STATE_OFFLINE && g->state != STATE_HOLD_RESET)
		gnss_hold_reset(g);	/* never leave it running without its driver */
	mutex_unlock(&g->lock);
	girq_off(g, &g->irq_mbox);
	girq_off(g, &g->irq_sw_init);
	if (!dry_run)
		writel(GENMASK(31, 16), g->mbox + MBOX_INTMR0);
	cancel_work_sync(&g->rx_work);
	cancel_delayed_work_sync(&g->tx_work);
	gnss_purge(&g->rxq_list, &g->rxq_len);
	gnss_purge(&g->txq_list, &g->txq_len);
}

static const struct of_device_id exynos_gnss_of_match[] = {
	{ .compatible = "samsung,exynos2200-gnss" },
	{ }
};
MODULE_DEVICE_TABLE(of, exynos_gnss_of_match);

static struct platform_driver exynos_gnss_driver = {
	.probe = exynos_gnss_probe,
	.remove = exynos_gnss_remove,
	.driver = {
		.name = "exynos2200-gnss",
		.of_match_table = exynos_gnss_of_match,
		.dev_groups = gnss_groups,
	},
};
module_platform_driver(exynos_gnss_driver);

MODULE_DESCRIPTION("Exynos 2200 GNSS (Kepler): power, firmware and IPC, Samsung's gnss_ipc ABI");
MODULE_LICENSE("GPL");
