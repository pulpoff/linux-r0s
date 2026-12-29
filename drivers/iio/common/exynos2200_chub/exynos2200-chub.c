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
 * BCM4775 hub driver uses. The accelerometer, the gyroscope and the front
 * light sensor are IIO devices; each is enabled on first read and switched
 * off when idle. The compass is a tilt-compensated heading worked out here
 * from the hub's calibrated magnetometer and its accelerometer, as on the
 * S10e, and is pushed into an IIO buffer for iio-sensor-proxy.
 *
 * Factory calibration: stock's daemon reads /efs/FactoryApp for the hub
 * driver (nh ssp_iio.c:428-460). Here the kit copies the two cited files
 * read-only into /run/vibeos-fw/sensorhub/cal/ and the driver reads them as
 * it reads the firmware; nothing is ever written back. Only zero/nonzero
 * counts of their fields are logged, never the values.
 *
 * System sleep: stock's four PM steps (nh chub.c:815-990, the non-SHUB
 * values of ipc_chub.h:54-63) in shared register 3 with mailbox interrupt
 * 15, the registers of the boot's ALIVE step. Unlike stock, the streaming
 * sensors are removed before sleep and added back after it, and the
 * mailbox is a wake source only with irq_wake=1.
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
 *      stock's status reset (boot mode in shared register 0; hub clock, cold
 *      boot mode and log level in the boot arguments), dumpgpr control, the
 *      boot time
 *   i  the hub CPU out of reset (PMU 0x3840 bit 0, wait 0x3844), HVC 0xc6000111
 *   j  ALIVE: AP_WAKE in shared register 3, mailbox interrupt 15, the answer
 *      (none: the hub's registers and SRAM state are read out, as stock dumps)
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
#include <linux/backlight.h>
#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/hex.h>
#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/trigger.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/triggered_buffer.h>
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
#define SR_BOOT_MODE			0	/* IPC_VAL_HW_BOOTMODE, nh ipc_chub.h:111 */
#define SR_CHUB_ALIVE			3	/* IPC_VAL_HW_AP_STATUS */
#define AP_WAKE				0x1
#define AP_SLEEP			0x2	/* ipc_chub.h:54-63; CONFIG_SHUB is off for s5e9925 */
#define CHUB_PG_IN			0x3
#define CHUB_PG_OUT			0x4
#define CHUB_REBOOT_REQ			0xff
/* contexthub_alive_noirq: 100 x mdelay(1), nh chub.c:815-850 */
#define PM_ALIVE_POLL_MS		100

/* contexthub_status_reset (nh chub.h:467-485): what the hub reads when it starts */
#define CHUB_OS_LOAD			1	/* chub->os_load, nh chub.c:182 */
#define BOOTMODE_COLD			0x7733	/* nh ipc_chub.h:50 */
#define CHUB_RT_LOG_DUMP_PRT		2	/* enum ipc_fw_loglevel, nh ipc_chub.h:239-243 */
#define CHUB_CLK_BASE			393216000	/* nh s5e9925.h:15 */

/* dumpgpr (nh chub_dbg.h:35-37), read as stock's chub_dbg_dump_gpr does (chub_dbg.c:90-110) */
#define DUMPGPR_CTRL			0x0
#define DUMPGPR_PCR			0x4
#define DUMPGPR_GP0R			0x10
#define DUMPGPR_NUM			16

/* the alive MCT (dt:4682 chub_mct_alive_base 0x15890000 + dt:4694 chub_mct_frc_offset 0x110) */
#define MCT_FRC_L			0x0
#define MCT_FRC_U			0x4
#define MCT_RATE			25600000	/* dt:16313 timer clock-frequency */

/*
 * What this image's own fault handler leaves in SRAM (the CHUB_FW_SHA256 image only; read from
 * its code, not from stock's source). The vector table's HardFault/MemManage/BusFault/UsageFault
 * entry (0x46189) stores MSP, PSP, SP, EXC_RETURN, SHCSR, CFSR, HFSR, MMFAR, BFAR, NVIC ISER0-1,
 * ISPR0-1, IABR0-1, CPACR, FPCCR, FPCAR, FPDSCR, then 35 words of the SCB from 0xe000ed00, at
 * 0x17e800. Its logHardFault (RTOSInit_CMSIS.c:910, 0x3d014) stores the stacked r0-r3, r4-r11,
 * r12, sp, lr, pc and the mark 0xbb00bb00 at 0x134cb0, then loops at 0x3d092. Stock copies the
 * whole SRAM on a hub error (chub_dbg_dump_ram, nh chub_dbg.c:393-404): these reads are a part.
 */
#define HUB_FAULT_REC			0x17e800
#define HUB_FAULT_WORDS			(19 + 35)
#define HUB_CRASH_REC			0x134cb0
#define HUB_CRASH_WORDS			17
#define HUB_CRASH_MAGIC			0xbb00bb00
#define HUB_SCAN_START			0xf9000	/* past the CHUB2AP pool (ends < 0xf8fa0) */
#define HUB_STACK_BOTTOM		0xfb000	/* ram_start: the main stack's lowest word */
#define HUB_STACK_TOP			0xfd000	/* the image's initial MSP, vector 0 */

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
#define SSP_FUSEROM			0x01	/* nh ssp.h:231-298 */
#define SSP_MAG_CAL_PARAM		0x46
#define SSP_SET_LIGHT_CAL		0x54
#define SSP_SET_LCD_TYPE		0x56
#define SSP_SET_FCD_MATRIX		0x65
#define SSP_PANEL_INFORMATION		0x91
#define SSP_SET_GYRO_CAL		0xcd
#define SSP_SET_ACCEL_CAL		0xce
#define SSP_SET_MAG_STATIC_MATRIX	0xfd
#define SSP_SET_PROX_CALL_MIN		0x58	/* nh ssp.h:278 */
#define SSP_SET_PROX_CAL		0xcf	/* nh ssp.h:193 */
#define SSP_PROX_THRESHOLD		0xf2	/* nh ssp.h:220 */
#define MAG_MATRIX_LEN			27	/* dt ssp-mag-array, fcd-array */
#define MAG_CAL_LEN			13	/* magnetometer.c CALIBRATION_MAX */

#define HUB_LIBRARY_DATA		0x01
#define HUB_DEBUG_DATA			0x03
#define HUB_META_DATA			0x05
#define HUB_GYRO_CAL			0x08
#define HUB_MAG_CAL			0x09
#define HUB_INIT_DONE			0x0a
#define HUB_SCONTEXT_DATA		0x0c
#define HUB_SENSOR_NAME			0x0d
#define HUB_BYPASS_DATA			0x37
#define HUB_VDIS_DATA			0x38
#define HUB_PROX_CALL_MIN		0x58
#define HUB_PROX_CAL_DONE		0x97
#define HUB_TS_OFFSET			0xa8

#define SENSOR_ACCEL			0	/* sensor_list.h:21-73 */
#define SENSOR_GYRO			1
#define SENSOR_MAG_UNCAL		2	/* its SCANNING bit gates the mag matrices */
#define SENSOR_MAG			4	/* GEOMAGNETIC_SENSOR: hub-calibrated */
#define SENSOR_PROX			7	/* PROXIMITY_SENSOR: wake-up, on change */
#define SENSOR_LIGHT			9
#define SENSOR_TYPES			53	/* SENSOR_MAX, sensor_list.h */

#define CHUB_FW_DIR			"/run/vibeos-fw/sensorhub/"
#define CHUB_FW_DEFAULT			"shub_pamir_rainbow.bin"	/* stock dt:4705 os-name */
#define CHUB_FW_SHA256			"8e00d86d931553c2dc4d7c5540e3359b1c5c12c4cf61837dc1521c6844eccbac"
#define CHUB_READY_MS			5000
/*
 * The hub's log ring holds 230 lines (LOGBUF_NUM) and the boot holds ch->lock, so the IRQ's log work
 * waits until the boot is over: the ring wraps during the hub's sensor probes and their first lines
 * are lost. The ready wait drains it itself, every CHUB_LOG_POLL_MS.
 */
#define CHUB_LOG_POLL_MS		20
#define CHUB_ALIVE_TRIES		4	/* nh chub_bootup.c:79-88: ++trycnt > WAIT_TRY_CNT (3) */
#define CHUB_ALIVE_MS			200	/* nh chub_ipc_if.c:420-436 */
#define CHUB_READ_MS			1000	/* nh ssp_i2c.c ssp_spi_sync(.., 1000) */
#define CHUB_IDLE_OFF_MS		5000
#define CHUB_FIRST_SAMPLE_MS		500
#define CHUB_CAL_DIR			CHUB_FW_DIR "cal/"
#define CHUB_CAL_MAX			256	/* a larger file is refused */
#define CHUB_CAL_FIRST_MS		30000	/* after the first calibration report: an event */
#define CHUB_CAL_EVERY_MS		600000	/* then at most one event in this time */
/* runtime_cal: stock's gyro_cal_data layout (nh ssp.h:60-63), gyro s32 x3 at 0, mag at 12 */
#define CHUB_RT_CAL_LEN			(12 + MAG_CAL_LEN)

static char *fw = CHUB_FW_DEFAULT;
module_param(fw, charp, 0444);
MODULE_PARM_DESC(fw, "image file name under " CHUB_FW_DIR);

static char *fw_sha256 = CHUB_FW_SHA256;
module_param(fw_sha256, charp, 0444);
MODULE_PARM_DESC(fw_sha256, "the image's sha256 (hex); the boot refuses any other");

/*
 * Stock's DT selects the alive MCT for the hub's boot time (use_alive_mct, dt:4699): the image
 * subtracts bootargs.boottime from the alive MCT count as a tick offset, and logs an error when
 * the count is below it. That log reads the time again, so the hub recurses with its interrupts
 * masked until its stack runs through the IPC area: C1b's crash, with the kernel's nanoseconds
 * (stock's other branch) as the offset. Off only to reproduce that.
 */
static bool mct_boottime = true;
module_param(mct_boottime, bool, 0444);
MODULE_PARM_DESC(mct_boottime, "the hub's boot time from the alive MCT, as stock's DT selects (default 1; 0 = kernel ns, which this image crashes on)");

/*
 * The hub's clock for its boot arguments: stock passes clk_get_rate("chub_bus"), the node's
 * <&clock DOUT_CLKALIVE_CHUBVTS_NOC> (dt:4681, dt-bindings/clock/s5e9925.h:22), whose source is
 * RCO_400 at 393216000 Hz (cmucal-node.c:4826) = CHUB_CLK_BASE; #14's node has no clock.
 */
static uint chubclk = CHUB_CLK_BASE;
module_param(chubclk, uint, 0444);
MODULE_PARM_DESC(chubclk, "the hub clock in Hz written to its boot arguments (default 393216000, stock's CHUB_CLK_BASE)");

static bool stop_on_fail = true;
module_param(stop_on_fail, bool, 0444);
MODULE_PARM_DESC(stop_on_fail, "on a failed boot, power the hub off as stock's contexthub_shutdown does");

static bool ap_wakeup = true;
module_param(ap_wakeup, bool, 0444);
MODULE_PARM_DESC(ap_wakeup, "after init, tell the hub the AP is awake (stock: on the panel-on event)");

static bool hub_log;
module_param(hub_log, bool, 0644);
MODULE_PARM_DESC(hub_log, "copy the hub firmware's log into the kernel log also after the boot (it always is during it)");

static bool cal = true;
module_param(cal, bool, 0444);
MODULE_PARM_DESC(cal, "send the factory calibration copied from EFS into " CHUB_CAL_DIR
		 " (zeros for a missing file, as stock)");

static bool light_cal;
module_param(light_cal, bool, 0444);
MODULE_PARM_DESC(light_cal, "send the light calibration although the panel's cell ID cannot be compared (stock sends it only on a match)");

static bool irq_wake;
module_param(irq_wake, bool, 0444);
MODULE_PARM_DESC(irq_wake, "the mailbox wakes the system from sleep, as stock (default: not a wake source)");

static bool acc_turned = true;
module_param(acc_turned, bool, 0444);
MODULE_PARM_DESC(acc_turned, "the hub's accelerometer is turned 180 degrees from Android's axes (the mount matrix -1,-1,1): turn it back for the heading");

static bool mag_turned;
module_param(mag_turned, bool, 0444);
MODULE_PARM_DESC(mag_turned, "the hub's magnetometer is turned 180 degrees from Android's axes: turn it back for the heading");

/*
 * The hub's proximity sensor as IIO chub-prox, and stock's proximity messages at the hub's boot (nh
 * ssp_dev.c:318, 338; ssp_debug.c:119). Off: the hub is booted exactly as before.
 */
static bool prox;
module_param(prox, bool, 0444);
MODULE_PARM_DESC(prox, "the hub's proximity sensor as IIO chub-prox, with stock's proximity messages at the hub's boot");

/*
 * The panel's light on the front light sensor (under the display): stock tells the hub each
 * backlight change, send_panel_information on PANEL_EVENT_BL_CHANGED (nh ssp_dev.c:485-507,
 * 560-567), and the last one at the hub's boot (ssp_dev.c:328). The event is panel_bl.c's
 * (drivers/gpu/drm/samsung/panel_decon/panel_bl.c:1011-1031): props.brightness, the platform
 * level, 0..255 for the r0s (BRT_SCALE 1: no CONFIG_PANEL_BACKLIGHT_PAC_3_0, panel_bl.h:31-36);
 * aor_ratio, 0 (props.aor_ratio is never set); acl_status, 1 with ACL power save on. Stock's
 * panel sets that from adaptive_control, 1 at its probe (panel_drv.c:2269, panel_bl.c:513-520).
 * Here the level is that of the backlight named by panel_bl, which must be on the same scale
 * (max_brightness 255: exynos2200-dcs-bl's s6e3fac takes the r0 table's platform levels). It is
 * read before each light read and sent when it or panel_acl changed: iio-sensor-proxy reads the
 * light every 0.8 s while it is claimed. Unset: zeros at the hub's boot only, as before.
 */
static char *panel_bl;
module_param(panel_bl, charp, 0444);
MODULE_PARM_DESC(panel_bl, "the backlight whose level goes to the hub as stock's panel information (0x91), e.g. s6e3fac");
static bool panel_acl;
module_param(panel_acl, bool, 0644);
MODULE_PARM_DESC(panel_acl, "acl_status in the panel information: stock's panel has 1 (ACL power save on)");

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

enum { CHUB_ACC, CHUB_GYRO, CHUB_MAG, CHUB_LIGHT, CHUB_PROX, CHUB_NSENS };

/* hub sensor type and report period of each: the light and the proximity report on change */
static const struct { u8 type; u16 delay_ms; } chub_sens_info[CHUB_NSENS] = {
	[CHUB_ACC] = { SENSOR_ACCEL, 100 },
	[CHUB_GYRO] = { SENSOR_GYRO, 100 },
	[CHUB_MAG] = { SENSOR_MAG, 100 },
	[CHUB_LIGHT] = { SENSOR_LIGHT, 200 },
	[CHUB_PROX] = { SENSOR_PROX, 200 },
};

struct chub;

struct chub_sensor {
	struct chub *ch;
	struct iio_dev *indio;		/* the compass for CHUB_MAG */
	u8 type;
	bool enabled;
	bool held;			/* the compass buffer keeps it on: no idle-off */
	bool resume_on;			/* on before system sleep: added back after it */
	bool have_sample;
	u32 delay_ms;
	u8 data[32];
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
	u8 mag_matrix[MAG_MATRIX_LEN], fcd_matrix[MAG_MATRIX_LEN];
	bool have_mag_matrix, have_fcd_matrix;

	/* the copies in CHUB_CAL_DIR, read at hub boot under lock: never logged or written */
	s32 acc_cal[3], gyro_cal[3];
	u8 mag_cal[MAG_CAL_LEN], light_cal_data[8];
	bool acc_cal_ok, light_cal_ok;
	/* the hub's own reports since its boot (HUB_GYRO_CAL, HUB_MAG_CAL), rx_lock */
	u8 rt_gyro[12], rt_mag[MAG_CAL_LEN];
	u32 rt_gyro_n, rt_mag_n;
	struct delayed_work cal_work;	/* the rate-limited S22_CHUB_CAL=new uevent */
	unsigned long cal_next;		/* jiffies: no event before this */
	u32 cal_events;
	/* the hub's proximity reports: CALL_MIN logged, CAL_DONE counted; never saved */
	s32 prox_call_min;
	u32 prox_cal_done;
	u32 prox_reports;		/* type 7 samples since the hub's boot, rx_lock */
	int panel_level;		/* in the last panel information sent, -1: none; lock */
	bool panel_acl_sent;		/* its acl_status */
	u32 panel_sends;		/* panel information messages since the hub's boot */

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

	struct iio_trigger *compass_trig;
	bool compass_on;		/* buffer enabled: mag and accel held on */
	s32 heading;			/* millidegrees, rx_lock */
	u8 mag_accuracy;

	struct mutex pm_lock;		/* one pm_cycle at a time */
	bool pm_asleep;			/* the hub was told AP_SLEEP */
	bool pm_wake_armed;		/* enable_irq_wake done (irq_wake=1) */
	int pm_alive_ms;		/* PG_OUT's ALIVE answer, -1 none */
	u32 pm_sleeps, pm_wakes;

	char log[3584];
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

/* atan2 in millidegrees, 0..359999, about 0.25 degree worst case (shub:797-819) */
static s32 chub_atan2_mdeg(s64 y, s64 x)
{
	u64 ay = abs(y), ax = abs(x), z;
	s32 a;

	if (!ax && !ay)
		return 0;
	while (ax > U32_MAX || ay > U32_MAX) {
		ax >>= 1;
		ay >>= 1;
	}
	/* atan(z) ~ 45 z + 15.64 z (1 - z) degrees for 0 <= z <= 1, z in Q16 */
	z = ax >= ay ? div64_u64(ay << 16, ax) : div64_u64(ax << 16, ay);
	a = (45000 * z + div64_u64(15642 * z * (65536 - z), 65536)) >> 16;
	if (ay > ax)
		a = 90000 - a;
	if (x < 0)
		a = 180000 - a;
	if (y < 0)
		a = 360000 - a;
	return a % 360000;
}

/*
 * shub_compute_heading (shub:822-855): Android's getRotationMatrix() and
 * azimuth. H = E x A points east, M = A x H north; the heading of the
 * device's y axis is atan2(Hy / |H|, My / |M|), and |M| = |A| |H|. Both
 * vectors in Android's axes: the hub gives them so from the positions sent
 * in FORMATION, turned back here only where a board has one turned. The
 * magnetometer is s32 on this hub (s16 on the S10e): halved down to 24 bits
 * first, which keeps the products within s64 and the ratio unchanged.
 * Called with rx_lock held.
 */
static void chub_compute_heading(struct chub *ch)
{
	const u8 *m = ch->sens[CHUB_MAG].data, *g = ch->sens[CHUB_ACC].data;
	s64 ex = (s32)get_unaligned_le32(m), ey = (s32)get_unaligned_le32(m + 4);
	s64 ez = (s32)get_unaligned_le32(m + 8);
	s64 ax = (s16)get_unaligned_le16(g), ay = (s16)get_unaligned_le16(g + 2);
	s64 az = (s16)get_unaligned_le16(g + 4);
	s64 hx, hy, hz, my;
	u64 na;

	while (abs(ex) > BIT(24) || abs(ey) > BIT(24) || abs(ez) > BIT(24)) {
		ex /= 2;
		ey /= 2;
		ez /= 2;
	}
	if (acc_turned) {
		ax = -ax;
		ay = -ay;
	}
	if (mag_turned) {
		ex = -ex;
		ey = -ey;
	}
	hx = ey * az - ez * ay;
	hy = ez * ax - ex * az;
	hz = ex * ay - ey * ax;
	my = az * hx - ax * hz;
	na = int_sqrt64(ax * ax + ay * ay + az * az);
	ch->mag_accuracy = m[12];
	if (!na || (!hx && !hy && !hz))
		return;
	ch->heading = chub_atan2_mdeg(hy * (s64)na, my);
}

static void chub_sample(struct chub *ch, u8 type, const u8 *d)
{
	bool push = false;
	int i;

	for (i = 0; i < CHUB_NSENS; i++) {
		struct chub_sensor *s = &ch->sens[i];

		if (s->type == type && s->indio) {
			unsigned long flags;

			spin_lock_irqsave(&ch->rx_lock, flags);
			memcpy(s->data, d, min_t(u32, chub_data_len[type], sizeof(s->data)));
			s->have_sample = true;
			if (i == CHUB_PROX)
				ch->prox_reports++;
			if (i == CHUB_MAG && READ_ONCE(ch->compass_on) &&
			    ch->sens[CHUB_ACC].have_sample) {
				chub_compute_heading(ch);
				push = true;
			}
			spin_unlock_irqrestore(&ch->rx_lock, flags);
			wake_up(&s->wait);
		}
	}
	/* from the mailbox thread: the trigger's handler runs nested here */
	if (push && ch->compass_trig)
		iio_trigger_poll_nested(ch->compass_trig);
}

/*
 * The hub's own calibration as it learns it. Stock writes the gyro's to
 * gyro_cal_data at 0, not while the AP sleeps, and the mag's at 12 (nh
 * ssp_data.c:570-586, factory/gyroscope.c:57-88, magnetometer.c:420-455).
 * Here the kernel writes nothing: runtime_cal shows the values, and a
 * change uevent (S22_CHUB_CAL=new) tells userspace to save them,
 * CHUB_CAL_FIRST_MS after the first report, then at most one per
 * CHUB_CAL_EVERY_MS. From the mailbox thread.
 */
static void chub_cal_report(struct chub *ch, bool gyro, const u8 *d)
{
	unsigned long flags, now = jiffies, next;

	if (gyro && READ_ONCE(ch->pm_asleep))
		return;
	spin_lock_irqsave(&ch->rx_lock, flags);
	if (gyro) {
		memcpy(ch->rt_gyro, d, sizeof(ch->rt_gyro));
		ch->rt_gyro_n++;
	} else {
		memcpy(ch->rt_mag, d, sizeof(ch->rt_mag));
		ch->rt_mag_n++;
	}
	spin_unlock_irqrestore(&ch->rx_lock, flags);
	if (delayed_work_pending(&ch->cal_work))
		return;
	next = READ_ONCE(ch->cal_next);
	schedule_delayed_work(&ch->cal_work,
			      !READ_ONCE(ch->cal_events) ? msecs_to_jiffies(CHUB_CAL_FIRST_MS) :
			      time_after(next, now) ? next - now : 0);
}

static void chub_cal_work(struct work_struct *w)
{
	struct chub *ch = container_of(to_delayed_work(w), struct chub, cal_work);
	char *env[] = { "S22_CHUB_CAL=new", NULL };

	WRITE_ONCE(ch->cal_next, jiffies + msecs_to_jiffies(CHUB_CAL_EVERY_MS));
	WRITE_ONCE(ch->cal_events, ch->cal_events + 1);
	kobject_uevent_env(&ch->dev->kobj, KOBJ_CHANGE, env);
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
		case HUB_GYRO_CAL:	/* nh ssp_data.c:570-581: s32 x, y, z */
			if (i + 12 > len)
				goto bad;
			chub_cal_report(ch, true, p + i);
			i += 12;
			break;
		case HUB_MAG_CAL:	/* nh ssp_data.c:582-586, factory/magnetometer.c:420-455 */
			if (i + MAG_CAL_LEN > len)
				goto bad;
			chub_cal_report(ch, false, p + i);
			i += MAG_CAL_LEN;
			break;
		case HUB_SCONTEXT_DATA:
			i += 72;
			break;
		case HUB_PROX_CAL_DONE:	/* nh ssp_data.c:606-609: stock's EFS save, not here */
			if (i + 8 > len)
				goto bad;
			WRITE_ONCE(ch->prox_cal_done, ch->prox_cal_done + 1);
			i += 8;
			break;
		case HUB_PROX_CALL_MIN:	/* nh ssp_data.c:614-617: stock's, for its next init */
			if (i + 4 > len)
				goto bad;
			WRITE_ONCE(ch->prox_call_min, (s32)get_unaligned_le32(p + i));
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
	/* where the hub's PC can be: the image's own map, its first two vector words (SP, reset) */
	chub_note(ch, "image map: bl 0x%x-0x%x, os 0x%x-0x%x, ram 0x%x-0x%x, dump 0x%x-0x%x",
		  ba->bl_start, ba->bl_end, ba->code_start, ba->code_end,
		  ba->ram_start, ba->ram_end, ba->dump_start, ba->dump_end);
	chub_note(ch, "image: vectors %08x %08x; header chubclk %u bootmode %04x runtimelog %u",
		  get_unaligned_le32(*img), get_unaligned_le32(*img + 4),
		  ba->chubclk, ba->bootmode, ba->runtimelog);
	return 0;
bad:
	vfree(*img);
	*img = NULL;
	return -EINVAL;
}

/* the alive MCT's counter, upper word first as stock reads it (nh ipc_chub.c:108-109) */
static u64 chub_mct_read(struct chub *ch)
{
	u32 hi, lo;
	int i;

	for (i = 0; i < 3; i++) {
		hi = readl(ch->mct + MCT_FRC_U);
		lo = readl(ch->mct + MCT_FRC_L);
		if (hi == readl(ch->mct + MCT_FRC_U))
			break;
	}
	return (u64)hi << 32 | lo;
}

/*
 * Step a, before anything is powered: stock's boot time is the alive MCT less the kernel's boot
 * time in its ticks, and the hub needs its own reads of the counter to stay above that. So the
 * counter must run, at stock's rate, and be past the kernel's boot time (else the gap wraps).
 */
static int chub_mct_check(struct chub *ch)
{
	struct device_node *np;
	u32 rate = 0;
	u64 t0, t1, tick;

	if (!mct_boottime) {
		chub_note(ch, "a: mct_boottime=0: the hub gets the kernel's boot time in ns (C1b's crash)");
		return 0;
	}
	if (!ch->mct) {
		chub_note(ch, "a: no mct_alive window in the overlay: not booting");
		return -ENODEV;
	}
	np = of_find_compatible_node(NULL, NULL, "arm,armv8-timer");
	of_property_read_u32(np, "clock-frequency", &rate);
	of_node_put(np);
	t0 = chub_mct_read(ch);
	udelay(100);
	t1 = chub_mct_read(ch);
	tick = mul_u64_u32_div(ktime_get_boottime_ns(), MCT_RATE, NSEC_PER_SEC);
	chub_note(ch, "a: alive MCT %llu, +%llu in 100 us; timer %u Hz; kernel boot time %llu ticks",
		  t1, t1 - t0, rate, tick);
	if (rate != MCT_RATE || t1 <= t0 || t1 - t0 > MCT_RATE / 1000 || t1 <= tick) {
		chub_note(ch, "a: the alive MCT can't give the hub its boot time (%s): not booting",
			  rate != MCT_RATE ? "timer rate" : t1 <= t0 ? "not running" :
			  t1 <= tick ? "behind the kernel" : "too fast");
		return -ENODEV;
	}
	return 0;
}

static int chub_set_boottime(struct chub *ch)
{
	void __iomem *bt = ch->sram + FW_HEADER_OFFSET + offsetof(struct chub_bootargs, boottime);
	u64 mct, tick;

	if (!mct_boottime) {
		/* stock's branch without use_alive_mct (nh ipc_chub.c:123-126) */
		tick = ktime_get_boottime_ns();
		writeq(tick, bt);
		chub_note(ch, "boot time: kernel boot time %llu ns (alive MCT not read)", tick);
		return 0;
	}
	/* ipc_set_chub_boottime (nh ipc_chub.c:73-128): the alive MCT less the boot time in its ticks */
	mct = chub_mct_read(ch);
	tick = mul_u64_u32_div(ktime_get_boottime_ns(), MCT_RATE, NSEC_PER_SEC);
	if (mct <= tick) {
		chub_note(ch, "boot time: alive MCT %llu behind the kernel's %llu ticks",
			  mct, tick);
		return -EIO;
	}
	writeq(mct - tick, bt);
	chub_note(ch, "boot time: alive MCT %llu, gap %llu (read back %llu)",
		  mct, mct - tick, readq(bt));
	return 0;
}

/* the hub CPU's PC: stock's chub_dbg_dump_gpr enables the dump, then reads (chub_dbg.c:96-103) */
static u32 chub_hub_pc(struct chub *ch)
{
	writel(1, ch->dumpgpr + DUMPGPR_CTRL);
	return readl(ch->dumpgpr + DUMPGPR_PCR);
}

/*
 * Reads only, while the domain is on: the hub's registers as stock's no-response handling dumps
 * them first (contexthub_alive_check -> contexthub_handle_debug(CHUB_ERR_CHUB_NO_RESPONSE),
 * nh chub_bootup.c:99-102; chub_dbg_dump_hw -> chub_dbg_dump_gpr, chub_dbg.c:550-560, 90-110),
 * the shared registers, and what the hub writes into SRAM itself once it runs: its IPC map magic
 * (ipc_set_map's CHUB_IPC branch, ipc_chub.c:426-437), the sensor map magic, the log ring.
 */
static void chub_dump_hub(struct chub *ch)
{
	void __iomem *m = ch->sram + ch->ipc_start;
	char magic[17], smap[17];
	u32 r[DUMPGPR_NUM];
	int i;

	writel(1, ch->dumpgpr + DUMPGPR_CTRL);
	for (i = 0; i < DUMPGPR_NUM; i++)
		r[i] = readl(ch->dumpgpr + DUMPGPR_GP0R + i * 4);
	chub_note(ch, "hub gpr: r0 %08x r1 %08x r2 %08x r3 %08x r4 %08x r5 %08x r6 %08x r7 %08x",
		  r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7]);
	chub_note(ch, "hub gpr: r8 %08x r9 %08x r10 %08x r11 %08x r12 %08x sp %08x lr %08x r15 %08x",
		  r[8], r[9], r[10], r[11], r[12], r[13], r[14], r[15]);
	chub_note(ch, "hub pc %08x", readl(ch->dumpgpr + DUMPGPR_PCR));
	chub_note(ch, "ISSR0-3: %08x %08x %08x %08x; INTGR1 %08x INTMR1 %08x INTMSR1 %08x",
		  readl(ch->mb + MB_ISSR(0)), readl(ch->mb + MB_ISSR(1)),
		  readl(ch->mb + MB_ISSR(2)), readl(ch->mb + MB_ISSR(3)),
		  readl(ch->mb + MB_INTGR1), readl(ch->mb + MB_INTMR1), readl(ch->mb + MB_INTMSR1));
	memcpy_fromio(magic, m + offsetof(struct chub_ipc_map_area, magic), 16);
	memcpy_fromio(smap, m + offsetof(struct chub_ipc_map_area, smap_magic), 16);
	magic[16] = 0;
	smap[16] = 0;
	for (i = 0; i < 16; i++) {
		if (magic[i] && !isprint(magic[i]))
			magic[i] = '.';
		if (smap[i] && !isprint(smap[i]))
			smap[i] = '.';
	}
	chub_note(ch, "SRAM: ipc magic \"%s\", sensor map \"%s\", log eq %u dq %u loglevel %u",
		  magic, smap, readl(m + LOG_OFF(eq)), readl(m + LOG_OFF(dq)),
		  readb(m + LOG_OFF(loglevel)));
	chub_note(ch, "SRAM: boot args chubclk %u, bootmode/runtimelog %08x",
		  readl(ch->sram + FW_HEADER_OFFSET + offsetof(struct chub_bootargs, chubclk)),
		  readl(ch->sram + FW_HEADER_OFFSET + offsetof(struct chub_bootargs, bootmode)));
}

/*
 * After a failed boot, while the domain is still on: this image's crash records (see
 * HUB_FAULT_REC), how far down its main stack has been written (SRAM is zeroed before the image
 * is copied, so the lowest nonzero word from HUB_SCAN_START up is that mark; below
 * HUB_STACK_BOTTOM it has run into the IPC area), and, if the log ring's indexes are not
 * valid any more, the first entries of the ring in index order.
 */
static void chub_dump_crash(struct chub *ch)
{
	void __iomem *l = ch->sram + ch->ipc_start;
	u32 c[HUB_CRASH_WORDS], f[HUB_FAULT_WORDS], a, n;
	int i;

	for (i = 0; i < HUB_CRASH_WORDS; i++)
		c[i] = readl(ch->sram + HUB_CRASH_REC + i * 4);
	if (c[16] != HUB_CRASH_MAGIC) {
		chub_note(ch, "hub crash record: none (mark %08x)", c[16]);
	} else {
		chub_note(ch, "hub crash: pc %08x lr %08x sp %08x r12 %08x",
			  c[15], c[14], c[13], c[12]);
		chub_note(ch, "hub crash: r0 %08x r1 %08x r2 %08x r3 %08x r4 %08x r5 %08x r6 %08x r7 %08x",
			  c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7]);
		chub_note(ch, "hub crash: r8 %08x r9 %08x r10 %08x r11 %08x",
			  c[8], c[9], c[10], c[11]);
		for (i = 0; i < HUB_FAULT_WORDS; i++)
			f[i] = readl(ch->sram + HUB_FAULT_REC + i * 4);
		chub_note(ch, "hub fault: msp %08x psp %08x sp %08x exc_return %08x",
			  f[0], f[1], f[2], f[3]);
		chub_note(ch, "hub fault: shcsr %08x cfsr %08x hfsr %08x mmfar %08x bfar %08x",
			  f[4], f[5], f[6], f[7], f[8]);
		chub_note(ch, "hub fault: iser %08x %08x ispr %08x %08x iabr %08x %08x",
			  f[9], f[10], f[11], f[12], f[13], f[14]);
		chub_note(ch, "hub fault: cpacr %08x fpccr %08x fpcar %08x fpdscr %08x",
			  f[15], f[16], f[17], f[18]);
		for (i = 0; i < 35; i += 7)
			chub_note(ch, "hub scb +0x%02x: %08x %08x %08x %08x %08x %08x %08x",
				  i * 4, f[19 + i], f[20 + i], f[21 + i], f[22 + i],
				  f[23 + i], f[24 + i], f[25 + i]);
	}

	for (a = HUB_SCAN_START; a < HUB_STACK_TOP && !readl(ch->sram + a); a += 4)
		;
	chub_note(ch, "hub stack: lowest written word at 0x%05x (main stack 0x%05x-0x%05x%s)", a,
		  HUB_STACK_BOTTOM, HUB_STACK_TOP,
		  a < HUB_STACK_BOTTOM ? ": run into the IPC area" : "");

	if (readl(l + LOG_OFF(eq)) < LOGBUF_NUM && readl(l + LOG_OFF(dq)) < LOGBUF_NUM)
		return;
	for (i = 0, n = 0; i < LOGBUF_NUM && n < 24; i++) {
		void __iomem *e = l + LOG_OFF(log) + i * sizeof(struct chub_logbuf_content);
		char txt[LOGBUF_DATA_SIZE + 1];
		int k;

		memcpy_fromio(txt, e, LOGBUF_DATA_SIZE);
		txt[LOGBUF_DATA_SIZE] = 0;
		for (k = 0; txt[k]; k++)
			if (!isprint(txt[k]))
				txt[k] = ' ';
		strim(txt);
		if (!txt[0])
			continue;
		chub_note(ch, "hub ring [%3d] %s", i, txt);
		n++;
	}
	chub_note(ch, "hub ring: %u entries shown (indexes not valid: eq %08x dq %08x)", n,
		  readl(l + LOG_OFF(eq)), readl(l + LOG_OFF(dq)));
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
		chub_note(ch, "ALIVE try %d: no answer, hub pc %08x, INTSR1 %08x", i + 1,
			  chub_hub_pc(ch), readl(ch->mb + MB_INTSR1));
	}
	chub_note(ch, "ALIVE: no answer in %d x %d ms; INTSR0 %08x INTMSR0 %08x INTSR1 %08x",
		  CHUB_ALIVE_TRIES, CHUB_ALIVE_MS, readl(ch->mb + MB_INTSR0),
		  readl(ch->mb + MB_INTMSR0), readl(ch->mb + MB_INTSR1));
	chub_dump_hub(ch);
	return -ETIMEDOUT;
}

/* one EFS copy, read as the firmware is; returns its size */
static ssize_t chub_read_cal(struct chub *ch, const char *name, u8 *buf, size_t len)
{
	char path[96];
	void *data = NULL;
	size_t fsize;
	ssize_t n;

	snprintf(path, sizeof(path), CHUB_CAL_DIR "%s", name);
	n = kernel_read_file_from_path(path, 0, &data, CHUB_CAL_MAX, &fsize, READING_FIRMWARE);
	if (n < 0) {
		chub_note(ch, "cal: %s: %zd (zeros are sent, as stock)", name, n);
		return n;
	}
	memcpy(buf, data, min_t(size_t, n, len));
	vfree(data);
	return n;
}

static int chub_nonzero(const u8 *p, size_t n)
{
	int c = 0;

	while (n--)
		c += !!*p++;
	return c;
}

/*
 * The fields stock reads from /efs/FactoryApp (offsets: accelerometer.c:53,
 * gyroscope.c:50, magnetometer.c:366-372 at 3 * sizeof(int), light.c:262 at
 * LIGHT_CAL_FILE_INDEX 25). Only sizes and zero/nonzero counts are logged.
 */
static void chub_load_cal(struct chub *ch)
{
	u8 b[64] = { 0 };
	unsigned long flags;
	ssize_t n;
	int i, nz;

	spin_lock_irqsave(&ch->rx_lock, flags);	/* this hub boot's reports start from the copies */
	ch->rt_gyro_n = 0;
	ch->rt_mag_n = 0;
	spin_unlock_irqrestore(&ch->rx_lock, flags);
	memset(ch->acc_cal, 0, sizeof(ch->acc_cal));
	memset(ch->gyro_cal, 0, sizeof(ch->gyro_cal));
	memset(ch->mag_cal, 0, sizeof(ch->mag_cal));
	memset(ch->light_cal_data, 0, sizeof(ch->light_cal_data));
	ch->acc_cal_ok = true;
	ch->light_cal_ok = false;
	if (!cal) {
		chub_note(ch, "cal: off (cal=0): no calibration is sent");
		return;
	}

	n = chub_read_cal(ch, "calibration_data", b, sizeof(b));
	if (n >= 12) {
		nz = 0;
		for (i = 0; i < 3; i++) {
			ch->acc_cal[i] = (s32)get_unaligned_le32(b + 4 * i);
			nz += !!ch->acc_cal[i];
			/* stock sends s16 (accelerometer.c:68-77): a value that does not fit is no cal */
			if (ch->acc_cal[i] != (s16)ch->acc_cal[i])
				ch->acc_cal_ok = false;
		}
		chub_note(ch, "cal: calibration_data %zd bytes: accel %d of 3 nonzero, %s", n, nz,
			  ch->acc_cal_ok ? "within s16" : "NOT within s16: not sent");
	} else if (n >= 0) {
		chub_note(ch, "cal: calibration_data %zd bytes: too short, zeros are sent", n);
	}
	if (!ch->acc_cal_ok)
		memset(ch->acc_cal, 0, sizeof(ch->acc_cal));

	memset(b, 0, sizeof(b));
	n = chub_read_cal(ch, "gyro_cal_data", b, sizeof(b));
	if (n < 0)
		return;
	if (n >= 12) {
		nz = 0;
		for (i = 0; i < 3; i++) {
			ch->gyro_cal[i] = (s32)get_unaligned_le32(b + 4 * i);
			nz += !!ch->gyro_cal[i];
		}
		chub_note(ch, "cal: gyro_cal_data %zd bytes: gyro %d of 3 nonzero", n, nz);
	}
	if (n >= 12 + MAG_CAL_LEN) {
		memcpy(ch->mag_cal, b + 12, MAG_CAL_LEN);
		chub_note(ch, "cal: gyro_cal_data: mag param %d of %d bytes nonzero",
			  chub_nonzero(ch->mag_cal, MAG_CAL_LEN), MAG_CAL_LEN);
	}
	if (n >= 25 + 8) {
		memcpy(ch->light_cal_data, b + 25, 8);
		ch->light_cal_ok = true;
		chub_note(ch, "cal: gyro_cal_data: light cal %d of 8 bytes nonzero (%s)",
			  chub_nonzero(ch->light_cal_data, 8),
			  light_cal ? "sent: light_cal=1" : "not sent: the panel cell ID cannot be compared");
	}
	if (n < 12 + MAG_CAL_LEN)
		chub_note(ch, "cal: gyro_cal_data %zd bytes: no mag param, zeros are sent", n);
}

static void chub_ssp_send(struct chub *ch, const char *what, u8 cmd, const void *buf, u16 len)
{
	int ret = ssp_write(ch, cmd, buf, len);

	chub_note(ch, "%s: 0x%02x, %u bytes: %d", what, cmd, len, ret);
}

/* the sensor types of the hub's list, by bit (stock sensor_list.h:21-73) */
static const char * const chub_sensor_name[SENSOR_TYPES] = {
	[0] = "accel", [1] = "gyro", [2] = "mag_uncal", [3] = "mag_raw", [4] = "mag",
	[5] = "pressure", [6] = "gesture", [7] = "prox", [8] = "temp_humid", [9] = "light",
	[10] = "prox_raw", [12] = "orientation", [13] = "step_det", [14] = "sig_motion",
	[15] = "gyro_uncal", [16] = "game_rv", [17] = "rv", [18] = "step_count",
	[19] = "hrm_raw", [20] = "hrm_raw_fac", [21] = "hrm_lib", [23] = "shake_cam",
	[24] = "light_ir", [25] = "int_gyro", [26] = "tilt", [27] = "pickup", [28] = "bulk",
	[29] = "gps", [30] = "prox_alert",
	[31] = "light_flicker", [32] = "light_cct", [33] = "accel_uncal", [34] = "thermistor",
	[35] = "prox_pocket", [36] = "wake_motion", [37] = "move_det", [38] = "call_gesture",
	[39] = "prox_adc_cal", [40] = "light_uncal", [41] = "pocket", [42] = "led_cover",
	[44] = "tap_tracker", [45] = "shake_tracker", [47] = "light_seamless",
	[48] = "autorotation", [49] = "flip_cover", [50] = "sar_backoff", [52] = "seq_step",
};

/*
 * Bulk (28) is the firmware's own batching sensor, there without any chip: a list of bulk alone
 * means the hub's probes found none of its chips (the IMU, the magnetometer, the barometer, the
 * light and proximity sensor). The names go out a few to a note (chub_note's line is 192 bytes);
 * a bit above stock's list (SENSOR_MAX 53) is given by number.
 */
static void chub_note_scanning(struct chub *ch)
{
	char buf[128];
	int i, n = 0, part = 0;

	if (ch->scanning == BIT_ULL(28)) {
		chub_note(ch, "the hub's sensors: bulk (bulk alone: no chip answered the hub's probe)");
		return;
	}
	if (!ch->scanning) {
		chub_note(ch, "the hub's sensors: none");
		return;
	}
	for (i = 0; i < 64; i++) {
		if (!(ch->scanning & BIT_ULL(i)))
			continue;
		if (i < SENSOR_TYPES && chub_sensor_name[i])
			n += scnprintf(buf + n, sizeof(buf) - n, " %s", chub_sensor_name[i]);
		else
			n += scnprintf(buf + n, sizeof(buf) - n, " bit%d", i);
		if (n > 90) {
			chub_note(ch, "the hub's sensors (%d):%s", ++part, buf);
			n = 0;
		}
	}
	if (n)
		chub_note(ch, "the hub's sensors (%d):%s", ++part, buf);
}

/* panel_bl's level, or -ENODEV: none named, none registered, or not on stock's 0..255 scale */
static int chub_panel_level(void)
{
	struct backlight_device *bd;
	int level = -ENODEV;

	if (!panel_bl || !*panel_bl)
		return -ENODEV;
	bd = backlight_device_get_by_name(panel_bl);
	if (!bd)
		return -ENODEV;
	if (bd->props.max_brightness == 255)
		level = clamp(READ_ONCE(bd->props.brightness), 0, 255);
	put_device(&bd->dev);
	return level;
}

/* stock's send_panel_information (nh ssp_dev.c:485-507): int brightness, aor_ratio, acl_status */
static int chub_panel_send(struct chub *ch, int level, bool acl)
{
	u8 b[12] = { 0 };
	int ret;

	put_unaligned_le32(level, b);
	put_unaligned_le32(acl, b + 8);
	ret = ssp_write(ch, SSP_PANEL_INFORMATION, b, sizeof(b));
	if (!ret) {
		ch->panel_level = level;
		ch->panel_acl_sent = acl;
		ch->panel_sends++;
	}
	return ret;
}

/* before a light read, the hub running, ch->lock held: the level if it or panel_acl changed */
static void chub_panel_sync(struct chub *ch)
{
	int level = chub_panel_level();
	bool acl = READ_ONCE(panel_acl);

	if (level >= 0 && (level != ch->panel_level || acl != ch->panel_acl_sent))
		chub_panel_send(ch, level, acl);
}

static int chub_ssp_init(struct chub *ch)
{
	u8 b[8] = { 0 };
	u8 pos[3] = { ch->acc_pos, ch->acc_pos, ch->mag_pos };
	u8 fcd[5];
	u8 info[2] = { ch->ap_type, 0 };
	u8 panel[12] = { 0 }, lcd_type = 0, acc[6], gyro[12];
	static const u8 prox_zero[8];
	int ret, i, level;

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
	chub_note_scanning(ch);
	if (ret || !ch->scanning)
		return ret ?: -ENODEV;

	/* initialize_magnetic_sensor (nh factory/magnetometer.c:625-640, magnetic_ak09918c.c:55-125) */
	memset(b, 0, sizeof(b));
	ret = ssp_read(ch, SSP_FUSEROM, b, 3);
	chub_note(ch, "mag fuse ROM: %d", ret);
	if (ch->scanning & BIT_ULL(SENSOR_MAG_UNCAL)) {
		if (ch->have_mag_matrix)
			chub_ssp_send(ch, "mag static matrix", SSP_SET_MAG_STATIC_MATRIX,
				      ch->mag_matrix, MAG_MATRIX_LEN);
		else
			chub_note(ch, "mag static matrix: no ssp-mag-array in the node, not sent");
	}
	if (cal)
		chub_ssp_send(ch, "mag cal param", SSP_MAG_CAL_PARAM, ch->mag_cal, MAG_CAL_LEN);
	if (ch->scanning & BIT_ULL(SENSOR_MAG_UNCAL)) {
		if (ch->have_fcd_matrix)
			chub_ssp_send(ch, "mag fcd matrix", SSP_SET_FCD_MATRIX, ch->fcd_matrix,
				      MAG_MATRIX_LEN);
		else
			chub_note(ch, "mag fcd matrix: no fcd-array in the node, not sent");
	}

	/* initialize_light_sensor (nh factory/light.c:378-392): stock's lcd_type_flag is always 0 */
	chub_ssp_send(ch, "lcd type", SSP_SET_LCD_TYPE, &lcd_type, 1);
	if (light_cal && cal && ch->light_cal_ok)
		chub_ssp_send(ch, "light cal", SSP_SET_LIGHT_CAL, ch->light_cal_data,
			      sizeof(ch->light_cal_data));
	/*
	 * set_prox_cal_to_ssp (nh ssp_dev.c:318, factory/proximity.c:583-610): int[2] from EFS
	 * gyro_cal_data offset 33, zeros when it cannot be read (proximity.c:297-313), as here;
	 * only with the sensor listed
	 */
	if (prox && (ch->scanning & BIT_ULL(SENSOR_PROX)))
		chub_ssp_send(ch, "prox cal", SSP_SET_PROX_CAL, prox_zero, 8);

	memset(b, 0, sizeof(b));
	if (!ssp_read(ch, SSP_FW_REV, b, 4))
		ch->fw_rev = get_unaligned_le32(b);
	chub_note(ch, "FW_REV: %u", ch->fw_rev);
	if (!ssp_read(ch, SSP_GET_ACCEL_RANGE, b, 1))
		ch->accel_range = b[0];
	chub_note(ch, "accel range: %u", ch->accel_range);

	/*
	 * send_panel_information (nh ssp_dev.c:328, 484-507): stock's last panel event, so with
	 * panel_bl the backlight's level now; zeros without it, or before the backlight is there
	 */
	level = chub_panel_level();
	if (level >= 0) {
		bool acl = READ_ONCE(panel_acl);

		chub_note(ch, "panel information: 0x%02x, %s level %d acl %d: %d",
			  SSP_PANEL_INFORMATION, panel_bl, level, acl,
			  chub_panel_send(ch, level, acl));
	} else {
		if (panel_bl && *panel_bl)
			chub_note(ch, "panel_bl %s: no backlight on stock's 0..255 scale: zeros",
				  panel_bl);
		chub_ssp_send(ch, "panel information", SSP_PANEL_INFORMATION, panel, sizeof(panel));
	}
	/* set_prox_call_min_to_ssp (nh ssp_dev.c:338, ssp_i2c.c:750-768): -1 (ssp_dev.c:768) */
	if (prox) {
		put_unaligned_le32((u32)-1, b);
		chub_ssp_send(ch, "prox call min", SSP_SET_PROX_CALL_MIN, b, 4);
	}

	/* sync_sensor_state (nh ssp_debug.c:79-93): gyro, then accel; each only if present */
	if (cal && (ch->scanning & BIT_ULL(SENSOR_GYRO))) {
		for (i = 0; i < 3; i++)
			put_unaligned_le32(ch->gyro_cal[i], gyro + 4 * i);
		chub_ssp_send(ch, "gyro cal", SSP_SET_GYRO_CAL, gyro, sizeof(gyro));
	}
	if (cal && ch->acc_cal_ok && (ch->scanning & BIT_ULL(SENSOR_ACCEL))) {
		for (i = 0; i < 3; i++)
			put_unaligned_le16((s16)ch->acc_cal[i], acc + 2 * i);
		chub_ssp_send(ch, "accel cal", SSP_SET_ACCEL_CAL, acc, sizeof(acc));
	}
	/*
	 * set_proximity_threshold (nh ssp_debug.c:119, ssp_i2c.c:405-440): hi and lo, big-endian.
	 * The r0s has CONFIG_SENSORS_SSP_PROX_FACTORYCAL off, so stock's thresholds are the
	 * kzalloc'd zeros
	 */
	if (prox && (ch->scanning & BIT_ULL(SENSOR_PROX)))
		chub_ssp_send(ch, "prox threshold", SSP_PROX_THRESHOLD, prox_zero, 4);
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
	u32 cfg = 0, st = 0, opt = 0, out = 0, cpu = 0, vts = 0, j, i, ready_ms;
	bool ready;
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
	ret = chub_mct_check(ch);
	if (ret)
		return ret;

	ret = chub_load_fw(ch, &img, &isize);
	if (ret)
		return ret;
	chub_load_cal(ch);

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
	/*
	 * contexthub_status_reset (nh chub_bootup.c:487, chub.h:467-485), which C1 left out:
	 * the boot mode in shared register 0 (ipc_write_hw_value(IPC_VAL_HW_BOOTMODE, os_load),
	 * ipc_chub.c:266-267), and in the boot arguments the hub clock (ipc_set_chub_clk,
	 * ipc_chub_ap.c:30-35), the cold boot mode and the runtime log level
	 * (ipc_set_chub_bootmode, ipc_chub.c:131-137): two u16 in one aligned word.
	 */
	writel(CHUB_OS_LOAD, ch->mb + MB_ISSR(SR_BOOT_MODE));
	writel(chubclk, ch->sram + FW_HEADER_OFFSET + offsetof(struct chub_bootargs, chubclk));
	writel(BOOTMODE_COLD | CHUB_RT_LOG_DUMP_PRT << 16,
	       ch->sram + FW_HEADER_OFFSET + offsetof(struct chub_bootargs, bootmode));
	chub_note(ch, "h: status reset: ISSR0 %x; boot args chubclk %u, bootmode/runtimelog %08x",
		  readl(ch->mb + MB_ISSR(SR_BOOT_MODE)),
		  readl(ch->sram + FW_HEADER_OFFSET + offsetof(struct chub_bootargs, chubclk)),
		  readl(ch->sram + FW_HEADER_OFFSET + offsetof(struct chub_bootargs, bootmode)));
	chub_note(ch, "h: cipc magic %08x", readl(ch->sram + ch->ipc_start + CIPC_START_OFFSET));
	writel(1, ch->dumpgpr + DUMPGPR_CTRL);	/* IPC_HW_WRITE_DUMPGPR_CTRL, chub_bootup.c:495 */
	ret = chub_set_boottime(ch);
	if (ret)
		goto fail;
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
	ready = false;
	ready_ms = 0;
	while (!ready && time_before(jiffies, deadline)) {
		ready = wait_for_completion_timeout(&ch->init_done,
						    min_t(unsigned long, deadline - jiffies,
							  msecs_to_jiffies(CHUB_LOG_POLL_MS)));
		if (ready)
			ready_ms = CHUB_READY_MS - jiffies_to_msecs(deadline - jiffies);
		chub_drain_log(ch);
	}
	if (ready)
		chub_note(ch, "ready: SENSOR_INIT_DONE after %u ms", ready_ms);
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
	if (ch->cpu_released && READ_ONCE(ch->hw_on) && chub_domain_on(ch))
		chub_dump_crash(ch);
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

	/* the proximity's thresholds before its ADD (nh ssp_sysfs.c:119-125): zeros, as at boot */
	if (on && s->type == SENSOR_PROX) {
		static const u8 thresholds[4];

		ret = ssp_write(s->ch, SSP_PROX_THRESHOLD, thresholds, sizeof(thresholds));
		if (ret)
			return ret;
	}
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
	if (s->enabled && !s->held && s->ch->state == CHUB_RUN)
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
	else if (ch->pm_asleep)		/* told AP_SLEEP: nothing is added until AP_WAKE */
		ret = -EAGAIN;
	/* the panel's level before the light's read (stock: on each backlight change) */
	if (!ret && s->type == SENSOR_LIGHT)
		chub_panel_sync(ch);
	if (!ret && !s->enabled)
		ret = chub_sensor_set(s, true);
	if (!ret)	/* armed only while running, under the lock: remove cancels it after */
		mod_delayed_work(system_wq, &s->idle, msecs_to_jiffies(CHUB_IDLE_OFF_MS));
	mutex_unlock(&ch->lock);
	if (ret)
		return ret;
	/* the proximity reads far until the hub's first report: never dark on no value */
	if (s->type == SENSOR_PROX && !READ_ONCE(s->have_sample)) {
		memset(out, 0, sizeof(s->data));
		return 0;
	}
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

#define CHUB_INTENSITY(mod, off) {					\
	.type = IIO_INTENSITY,						\
	.modified = 1,							\
	.channel2 = IIO_MOD_LIGHT_##mod,				\
	.address = off,							\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
}

/*
 * light data (nh ssp.h:417-428): u32 lux, s32 cct, u32 r, g, b, w, u16 a_gain,
 * a_time, u8 brightness, min_lux_flag. The lux is the hub's own:
 * in_illuminance_input, which iio-sensor-proxy's iio-poll-light reads.
 */
static const struct iio_chan_spec chub_light_channels[] = {
	{
		.type = IIO_LIGHT,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
	},
	{
		.type = IIO_COLORTEMP,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
	},
	CHUB_INTENSITY(RED, 8),
	CHUB_INTENSITY(GREEN, 12),
	CHUB_INTENSITY(BLUE, 16),
	CHUB_INTENSITY(CLEAR, 20),
};

/*
 * proximity_sensor (nh ssp.h:474-479, sensor_list.h:110): u8 detect, u16 adc, u32 light,
 * u32 light_diff. The hub decides near itself: in_proximity_raw is 1 near, 0 far
 * (iio-sensor-proxy's PROXIMITY_NEAR_LEVEL 0.5, as the S10 family's bcm4775-prox); the raw count
 * is a second channel.
 */
static const struct iio_chan_spec chub_prox_channels[] = {
	{
		.type = IIO_PROXIMITY,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
	},
	{
		.type = IIO_PROXIMITY,
		.indexed = 1,
		.channel = 1,
		.extend_name = "adc",
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
	},
};

/* the heading for iio-sensor-proxy's iio-buffer-compass (shub:1903-1918) */
static const struct iio_chan_spec chub_compass_channels[] = {
	{
		.type = IIO_ROT,
		.modified = 1,
		.channel2 = IIO_MOD_NORTH_MAGN_TILT_COMP,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),
		.scan_index = 0,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
		},
	},
	IIO_CHAN_SOFT_TIMESTAMP(1),
};

static int chub_read_heading(struct chub *ch, int *val)
{
	unsigned long flags;
	u8 d[32];
	int ret;

	ret = chub_get_sample(&ch->sens[CHUB_ACC], d);
	if (!ret)
		ret = chub_get_sample(&ch->sens[CHUB_MAG], d);
	if (ret)
		return ret;
	spin_lock_irqsave(&ch->rx_lock, flags);
	chub_compute_heading(ch);
	*val = ch->heading;
	spin_unlock_irqrestore(&ch->rx_lock, flags);
	return IIO_VAL_INT;
}

static int chub_read_raw(struct iio_dev *indio, struct iio_chan_spec const *chan,
			 int *val, int *val2, long mask)
{
	struct chub_sensor *s = *(struct chub_sensor **)iio_priv(indio);
	u8 d[32];
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		*val = 1000 / s->delay_ms;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		if (chan->type == IIO_ROT) {
			*val = 0;
			*val2 = 1000;		/* millidegrees */
			return IIO_VAL_INT_PLUS_MICRO;
		}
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
	case IIO_CHAN_INFO_PROCESSED:
		if (chan->type == IIO_ROT)
			return chub_read_heading(s->ch, val);
		ret = chub_get_sample(s, d);
		if (ret)
			return ret;
		switch (chan->type) {
		case IIO_ACCEL:
			*val = (s16)get_unaligned_le16(d + 2 * chan->address);
			break;
		case IIO_ANGL_VEL:
			*val = (s32)get_unaligned_le32(d + 4 * chan->address);
			break;
		case IIO_LIGHT:
			*val = min_t(u32, get_unaligned_le32(d), INT_MAX);
			break;
		case IIO_COLORTEMP:
			*val = (s32)get_unaligned_le32(d + 4);
			break;
		case IIO_INTENSITY:
			*val = min_t(u32, get_unaligned_le32(d + chan->address), INT_MAX);
			break;
		case IIO_PROXIMITY:
			if (chan->channel)
				*val = get_unaligned_le16(d + 1);
			else
				*val = d[0] == 1;
			break;
		default:
			return -EINVAL;
		}
		return IIO_VAL_INT;
	}
	return -EINVAL;
}

static const struct iio_info chub_iio_info = {
	.read_raw = chub_read_raw,
};

static irqreturn_t chub_compass_handler(int irq, void *p)
{
	struct iio_poll_func *pf = p;
	struct iio_dev *indio = pf->indio_dev;
	struct chub *ch = (*(struct chub_sensor **)iio_priv(indio))->ch;
	struct {
		s32 heading;
		aligned_s64 ts;
	} scan;
	unsigned long flags;

	memset(&scan, 0, sizeof(scan));
	spin_lock_irqsave(&ch->rx_lock, flags);
	scan.heading = ch->heading;
	spin_unlock_irqrestore(&ch->rx_lock, flags);
	iio_push_to_buffers_with_ts(indio, &scan, sizeof(scan), iio_get_time_ns(indio));
	iio_trigger_notify_done(indio->trig);
	return IRQ_HANDLED;
}

/* the buffer holds mag and accel on; off, mag goes and accel idles off as after a read */
static int chub_compass_set(struct iio_dev *indio, bool on)
{
	struct chub *ch = (*(struct chub_sensor **)iio_priv(indio))->ch;
	struct chub_sensor *acc = &ch->sens[CHUB_ACC], *mag = &ch->sens[CHUB_MAG];
	int ret = 0;

	mutex_lock(&ch->lock);
	WRITE_ONCE(ch->compass_on, false);
	acc->held = false;
	mag->held = false;
	if (ch->state != CHUB_RUN || ch->pm_asleep) {
		ret = on ? (ch->pm_asleep ? -EBUSY : -ENODEV) : 0;
	} else if (on) {
		acc->held = true;
		mag->held = true;
		if (!acc->enabled)
			ret = chub_sensor_set(acc, true);
		if (!ret && !mag->enabled)
			ret = chub_sensor_set(mag, true);
		if (ret) {
			acc->held = false;
			mag->held = false;
		} else {
			WRITE_ONCE(ch->compass_on, true);
		}
	}
	if (ch->state == CHUB_RUN && !ch->pm_asleep && !acc->held) {
		if (mag->enabled)
			chub_sensor_set(mag, false);
		if (acc->enabled)
			mod_delayed_work(system_wq, &acc->idle, msecs_to_jiffies(CHUB_IDLE_OFF_MS));
	}
	mutex_unlock(&ch->lock);
	return ret;
}

static int chub_compass_postenable(struct iio_dev *indio)
{
	return chub_compass_set(indio, true);
}

static int chub_compass_predisable(struct iio_dev *indio)
{
	return chub_compass_set(indio, false);
}

static const struct iio_buffer_setup_ops chub_compass_buffer_ops = {
	.postenable = chub_compass_postenable,
	.predisable = chub_compass_predisable,
};

/* iio-sensor-proxy looks for a trigger named "<device>-dev<n>" (shub:1980-1996) */
static int chub_compass_setup(struct chub *ch, struct iio_dev *indio)
{
	int ret;

	ch->compass_trig = devm_iio_trigger_alloc(ch->dev, "%s-dev%d", indio->name,
						  iio_device_id(indio));
	if (!ch->compass_trig)
		return -ENOMEM;
	ret = devm_iio_trigger_register(ch->dev, ch->compass_trig);
	if (ret)
		return ret;
	indio->trig = iio_trigger_get(ch->compass_trig);
	return devm_iio_triggered_buffer_setup(ch->dev, indio, NULL, chub_compass_handler,
					       &chub_compass_buffer_ops);
}

static int chub_add_sensor(struct chub *ch, int idx, const char *name,
			   const struct iio_chan_spec *chans, int n)
{
	struct chub_sensor *s = &ch->sens[idx];
	struct iio_dev *indio;
	int ret;

	if (s->indio)
		return 0;
	if (!(ch->scanning & BIT_ULL(s->type)))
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
	if (chans == chub_compass_channels) {
		ret = chub_compass_setup(ch, indio);
		if (ret)
			return ret;
	}
	s->indio = indio;	/* before register: a first read's sample must not be dropped */
	ret = devm_iio_device_register(ch->dev, indio);
	if (ret) {
		s->indio = NULL;
		return ret;
	}
	chub_note(ch, "IIO %s (sensor %u)", name, s->type);
	return 0;
}

static int chub_register_iio(struct chub *ch)
{
	int ret;

	ret = chub_add_sensor(ch, CHUB_ACC, "chub-accel", chub_accel_channels,
			      ARRAY_SIZE(chub_accel_channels));
	if (ret)
		chub_note(ch, "no accelerometer: %d", ret);
	ret = chub_add_sensor(ch, CHUB_GYRO, "chub-gyro", chub_gyro_channels,
			      ARRAY_SIZE(chub_gyro_channels));
	if (ret)
		chub_note(ch, "no gyroscope: %d", ret);
	/* the heading needs the accelerometer too */
	ret = ch->sens[CHUB_ACC].indio ?
	      chub_add_sensor(ch, CHUB_MAG, "chub-compass", chub_compass_channels,
			      ARRAY_SIZE(chub_compass_channels)) : -ENODEV;
	if (ret)
		chub_note(ch, "no compass: %d", ret);
	ret = chub_add_sensor(ch, CHUB_LIGHT, "chub-light", chub_light_channels,
			      ARRAY_SIZE(chub_light_channels));
	if (ret)
		chub_note(ch, "no light sensor: %d", ret);
	if (prox) {
		ret = chub_add_sensor(ch, CHUB_PROX, "chub-prox", chub_prox_channels,
				      ARRAY_SIZE(chub_prox_channels));
		if (ret)
			chub_note(ch, "no proximity sensor: %d", ret);
	}
	return ch->sens[CHUB_ACC].indio ? 0 : -ENODEV;
}

/* ----------------------------------------------------------------- system sleep */

/* stock's ipc_write_hw_value(IPC_VAL_HW_AP_STATUS) + ipc_hw_gen_interrupt(.., IRQ_NUM_CHUB_ALIVE) */
static void chub_ap_status(struct chub *ch, u32 v)
{
	writel(v, ch->mb + MB_ISSR(SR_CHUB_ALIVE));
	writel(BIT(IRQ_NUM_CHUB_ALIVE), ch->mb + MB_INTGR1);
}

/*
 * contexthub_suspend (nh chub.c:887-920): stock waits for the log reader (it
 * runs under ch->lock here), writes AP_SLEEP and raises the ALIVE interrupt.
 * Before that, unlike stock, every streaming sensor is removed and marked
 * to be added back, so the hub has nothing to send while the AP sleeps.
 */
static void chub_pm_sleep(struct chub *ch)
{
	int i;

	for (i = 0; i < CHUB_NSENS; i++)
		cancel_delayed_work_sync(&ch->sens[i].idle);
	mutex_lock(&ch->lock);
	if (ch->state == CHUB_RUN && READ_ONCE(ch->hw_on) && chub_domain_on(ch)) {
		for (i = 0; i < CHUB_NSENS; i++) {
			struct chub_sensor *s = &ch->sens[i];

			s->resume_on = s->enabled;
			if (s->enabled)
				chub_sensor_set(s, false);
		}
		chub_drain_log(ch);
		ch->pm_alive_ms = -1;
		chub_ap_status(ch, AP_SLEEP);
		ch->pm_asleep = true;
		ch->pm_sleeps++;
	}
	mutex_unlock(&ch->lock);
}

/*
 * contexthub_suspend_noirq (nh chub.c:867-885). Under ch->lock, as are the
 * other steps: the watchdog's stop work is not frozen for sleep, and the
 * mailbox is touched only while the domain is on.
 */
static void chub_pm_sleep_noirq(struct chub *ch, bool system)
{
	mutex_lock(&ch->lock);
	if (ch->pm_asleep && READ_ONCE(ch->hw_on) && chub_domain_on(ch)) {
		if (system && irq_wake && !enable_irq_wake(ch->irq_mb))
			ch->pm_wake_armed = true;
		chub_ap_status(ch, CHUB_PG_IN);
	}
	mutex_unlock(&ch->lock);
}

/*
 * contexthub_resume_noirq / contexthub_alive_noirq (nh chub.c:815-865):
 * CHUB_PG_OUT, then the hub's ALIVE answer polled, 1 ms apart, for 100 ms.
 * A stale answer (to PG_IN) is cleared first so that only this one counts.
 */
static void chub_pm_wake_noirq(struct chub *ch)
{
	u32 bit = BIT(IRQ_NUM_CHUB_ALIVE + MB0_BIT_OFFSET);
	int i;

	mutex_lock(&ch->lock);
	if (!ch->pm_asleep)
		goto out;
	if (ch->pm_wake_armed) {
		disable_irq_wake(ch->irq_mb);
		ch->pm_wake_armed = false;
	}
	if (!READ_ONCE(ch->hw_on) || !chub_domain_on(ch))
		goto out;
	writel(bit, ch->mb + MB_INTCR0);
	chub_ap_status(ch, CHUB_PG_OUT);
	for (i = 1; i <= PM_ALIVE_POLL_MS; i++) {
		mdelay(1);
		if (readl(ch->mb + MB_INTSR0) & bit) {
			writel(bit, ch->mb + MB_INTCR0);
			ch->pm_alive_ms = i;
			break;
		}
	}
out:
	mutex_unlock(&ch->lock);
}

/*
 * contexthub_resume (nh chub.c:924-950): AP_WAKE and the ALIVE interrupt;
 * then the sensors that were on are added back. No ALIVE after PG_OUT, or
 * the domain gone: the hub is stopped and stays stopped (one boot a phone
 * boot).
 */
static int chub_pm_wake(struct chub *ch)
{
	int i, ret = 0;

	mutex_lock(&ch->lock);
	if (!ch->pm_asleep)
		goto out;
	ch->pm_asleep = false;
	ch->pm_wakes++;
	if (ch->state != CHUB_RUN)
		goto out;
	if (!chub_domain_on(ch) || ch->pm_alive_ms < 0) {
		chub_note(ch, "resume: %s: stopping the hub",
			  chub_domain_on(ch) ? "no ALIVE after PG_OUT" : "the CHUB domain is off");
		chub_stop_locked(ch, "resume");
		ch->state = CHUB_FAILED;
		ret = -EIO;
		goto out;
	}
	chub_ap_status(ch, AP_WAKE);
	for (i = 0; i < CHUB_NSENS; i++) {
		struct chub_sensor *s = &ch->sens[i];

		if (!s->resume_on)
			continue;
		s->resume_on = false;
		if (!chub_sensor_set(s, true) && !s->held)
			mod_delayed_work(system_wq, &s->idle, msecs_to_jiffies(CHUB_IDLE_OFF_MS));
	}
	dev_info(ch->dev, "resume: ALIVE after %d ms, sensors back\n", ch->pm_alive_ms);
out:
	mutex_unlock(&ch->lock);
	return ret;
}

static int chub_suspend(struct device *dev)
{
	chub_pm_sleep(dev_get_drvdata(dev));
	return 0;
}

static int chub_suspend_noirq(struct device *dev)
{
	chub_pm_sleep_noirq(dev_get_drvdata(dev), true);
	return 0;
}

static int chub_resume_noirq(struct device *dev)
{
	chub_pm_wake_noirq(dev_get_drvdata(dev));
	return 0;
}

static int chub_resume(struct device *dev)
{
	chub_pm_wake(dev_get_drvdata(dev));
	return 0;
}

static const struct dev_pm_ops chub_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(chub_suspend, chub_resume)
	NOIRQ_SYSTEM_SLEEP_PM_OPS(chub_suspend_noirq, chub_resume_noirq)
};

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
	n += sysfs_emit_at(buf, n, "compass %s heading %d accuracy %u\n"
			   "pm sleeps %u wakes %u last_alive_ms %d asleep %d irq_wake %d\n"
			   "cal %d light_cal %d acc_turned %d mag_turned %d\n"
			   "learned gyro %u mag %u events %u\n"
			   "prox %d call_min %d cal_done %u reports %u\n"
			   "panel %s level %d acl %d sends %u\n",
			   READ_ONCE(ch->compass_on) ? "on" : "off", READ_ONCE(ch->heading),
			   READ_ONCE(ch->mag_accuracy), ch->pm_sleeps, ch->pm_wakes, ch->pm_alive_ms,
			   ch->pm_asleep, irq_wake, cal, light_cal, acc_turned, mag_turned,
			   READ_ONCE(ch->rt_gyro_n), READ_ONCE(ch->rt_mag_n),
			   READ_ONCE(ch->cal_events), prox, READ_ONCE(ch->prox_call_min),
			   READ_ONCE(ch->prox_cal_done), READ_ONCE(ch->prox_reports),
			   panel_bl && *panel_bl ? panel_bl : "-", ch->panel_level,
			   ch->panel_acl_sent, ch->panel_sends);
	n += sysfs_emit_at(buf, n, "%s", ch->log);
	mutex_unlock(&ch->lock);
	return n;
}
static DEVICE_ATTR_RO(state);

/*
 * The hub's side of system sleep without a system sleep: the same four
 * steps, with the mailbox interrupt disabled between the noirq ones as the
 * PM core has it, 200 ms apart. The S22 cannot sleep yet.
 */
static ssize_t pm_cycle_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct chub *ch = dev_get_drvdata(dev);
	bool running;
	int ret = 0;

	if (!sysfs_streq(buf, "1"))
		return -EINVAL;
	mutex_lock(&ch->pm_lock);
	mutex_lock(&ch->lock);
	running = ch->state == CHUB_RUN && ch->irqs_on;
	mutex_unlock(&ch->lock);
	if (!running) {
		ret = -ENODEV;
		goto out;
	}
	chub_pm_sleep(ch);
	if (!ch->pm_asleep) {
		ret = -ENODEV;
		goto out;
	}
	disable_irq(ch->irq_mb);
	chub_pm_sleep_noirq(ch, false);
	msleep(200);
	chub_pm_wake_noirq(ch);
	enable_irq(ch->irq_mb);
	ret = chub_pm_wake(ch);
	mutex_lock(&ch->lock);
	chub_note(ch, "pm_cycle: ALIVE after PG_OUT: %d ms; %s", ch->pm_alive_ms,
		  ret ? "the hub was stopped" : "sensors back");
	mutex_unlock(&ch->lock);
out:
	mutex_unlock(&ch->pm_lock);
	return ret ?: count;
}
static DEVICE_ATTR_WO(pm_cycle);

static ssize_t runtime_cal_reports_show(struct device *dev, struct device_attribute *attr,
					char *buf)
{
	struct chub *ch = dev_get_drvdata(dev);
	unsigned long flags;
	u32 g, m;

	spin_lock_irqsave(&ch->rx_lock, flags);
	g = ch->rt_gyro_n;
	m = ch->rt_mag_n;
	spin_unlock_irqrestore(&ch->rx_lock, flags);
	return sysfs_emit(buf, "gyro %u mag %u events %u\n", g, m, READ_ONCE(ch->cal_events));
}
static DEVICE_ATTR_RO(runtime_cal_reports);

/*
 * runtime_cal (root only): what the next hub boot should be sent, in
 * stock's gyro_cal_data layout: each part the hub reported since its boot,
 * else the copy it was booted with (zeros if none). Userspace saves it
 * (S22_CHUB_CAL=new, shutdown) and puts it back in CHUB_CAL_DIR at boot.
 */
static ssize_t runtime_cal_read(struct file *f, struct kobject *kobj,
				const struct bin_attribute *attr, char *buf, loff_t off,
				size_t count)
{
	struct chub *ch = dev_get_drvdata(kobj_to_dev(kobj));
	u8 b[CHUB_RT_CAL_LEN];
	unsigned long flags;
	int i;

	if (off >= CHUB_RT_CAL_LEN)
		return 0;
	mutex_lock(&ch->lock);		/* chub_load_cal runs under it */
	for (i = 0; i < 3; i++)
		put_unaligned_le32(ch->gyro_cal[i], b + 4 * i);
	memcpy(b + 12, ch->mag_cal, MAG_CAL_LEN);
	spin_lock_irqsave(&ch->rx_lock, flags);
	if (ch->rt_gyro_n)
		memcpy(b, ch->rt_gyro, sizeof(ch->rt_gyro));
	if (ch->rt_mag_n)
		memcpy(b + 12, ch->rt_mag, sizeof(ch->rt_mag));
	spin_unlock_irqrestore(&ch->rx_lock, flags);
	mutex_unlock(&ch->lock);
	count = min_t(size_t, count, CHUB_RT_CAL_LEN - off);
	memcpy(buf, b + off, count);
	memzero_explicit(b, sizeof(b));
	return count;
}
static const BIN_ATTR_ADMIN_RO(runtime_cal, CHUB_RT_CAL_LEN);

static struct attribute *chub_attrs[] = {
	&dev_attr_boot.attr,
	&dev_attr_stop.attr,
	&dev_attr_state.attr,
	&dev_attr_pm_cycle.attr,
	&dev_attr_runtime_cal_reports.attr,
	NULL
};

static const struct bin_attribute *const chub_bin_attrs[] = {
	&bin_attr_runtime_cal,
	NULL
};

static const struct attribute_group chub_group = {
	.attrs = chub_attrs,
	.bin_attrs = chub_bin_attrs,
};
__ATTRIBUTE_GROUPS(chub);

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
	mutex_init(&ch->pm_lock);
	ch->pm_alive_ms = -1;
	spin_lock_init(&ch->rx_lock);
	init_completion(&ch->alive);
	init_completion(&ch->init_done);
	init_completion(&ch->reply);
	INIT_WORK(&ch->stop_work, chub_stop_work);
	INIT_WORK(&ch->log_work, chub_log_work);
	INIT_DELAYED_WORK(&ch->cal_work, chub_cal_work);
	ch->prox_call_min = -1;		/* stock's "none" (nh ssp_dev.c:768) */
	ch->panel_level = -1;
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
	/* stock's of_property_read_u8_array (nh ssp_dev.c:422, 434) */
	ch->have_mag_matrix = !of_property_read_u8_array(np, "ssp-mag-array", ch->mag_matrix,
							 MAG_MATRIX_LEN);
	ch->have_fcd_matrix = !of_property_read_u8_array(np, "fcd-array", ch->fcd_matrix,
							 MAG_MATRIX_LEN);

	for (i = 0; i < CHUB_NSENS; i++) {
		ch->sens[i].ch = ch;
		ch->sens[i].type = chub_sens_info[i].type;
		ch->sens[i].delay_ms = chub_sens_info[i].delay_ms;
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
	cancel_delayed_work_sync(&ch->cal_work);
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
		.pm = pm_sleep_ptr(&chub_pm_ops),
	},
};
module_platform_driver(chub_driver);

MODULE_DESCRIPTION("Exynos 2200 context hub: boot, CIPC, SSP accelerometer, gyroscope, compass and light");
MODULE_LICENSE("GPL");
