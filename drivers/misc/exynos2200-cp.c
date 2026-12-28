// SPDX-License-Identifier: GPL-2.0
//
// Exynos CP (Shannon S5000AP modem) boot and control, Exynos 9820 + 2200.
//
// This is the SoC-parameterised variant of drivers/misc/exynos9820-cp.c
// (our self-contained S10e modem driver). The Exynos 2200 (s5e9925, Galaxy
// S22 r0s) carries the SAME S5000AP CP family, so this file keeps the 9820
// body and selects the SoC-specific values through of_device_get_match_data()
// and struct cp_soc_data (exynos-cp-soc.h). The 9820 code paths are preserved
// byte-for-byte in behaviour when the 9820 soc_data is selected.
//
// The CP is part of the SoC. It runs from one or two DRAM carve-outs that the
// AP fills with the TOC/BOOT/MAIN/NV images from the radio partition, the EL3
// monitor verifies and locks, and the PMU releases from reset. AP and CP then
// talk through an MCU_IPC mailbox (shared value registers + doorbells) and
// ring buffers in the same carve-out.
//
// Userspace sees the stock modem_v1 interface, so the boot tool and the IPC
// side can follow what Samsung's cbd/rild do on Android:
//   /dev/umts_boot0  ioctls RESET, SECURITY_REQ, XMIT_BOOT, ON, BOOT_ON,
//                    DL_START, BOOT_OFF, STATUS (same numbers as modem_v1)
//   /dev/umts_ipc0   Samsung IPC frames (rild's channel 235)
//   /dev/umts_ipc1   the second IPC channel (236)
//   /dev/umts_rfs0   the CP's remote file system requests (channel 245)
//   rmnet0           raw-IP packet data (PS channel 10..17 on rings 8/9 and the
//                    pktproc DL queue)
//   /dev/wwan0at0    a WWAN AT port for ModemManager, bridged to
//                    /dev/umts_atbridge where userspace translates AT to IPC.
//
// STAGE 1 SCOPE (this driver as delivered): probe() must load, map the CP
// hardware resources from DT (mailbox, ap2cp_cfg, PMU syscon, the carve-outs,
// the mailbox IRQ) and register the char/net devices WITHOUT booting the CP.
// No PMU power bit is written and no EL3 SMC is issued at probe; the CP boot
// only runs later from userspace through the /dev/umts_boot0 ioctls (stage 2),
// which is where every PMU/CP write and every SMC lives.
//
// 2200 boot order (soc->s5e9925_order), as the s5e9925 stock cpif:
//   SECURITY_REQ  only the security SMCs (+ the pktproc BAAW SMC at re-init),
//                 no PMU access (cp_security_request_9925)
//   MODEM_ON      power_on_cp: CP_OUT dump_pc_no_pg off, cp_init
//                 (cp_power_on_9925)
//   MODEM_OFF     power_off_cp: wakeup doorbell, dump_pc off, reset_assert
//   BOOT_ON, DL_START, BOOT_OFF and CP message handling refuse on the 2200
//   until the r0s IPC layout is ported (soc->boot_on_ported).
// The 9820 keeps its own order (CP init inside the first SECURITY_REQ, as its
// stock link_device_shmem.c does).
//
// 9820 sequences and register fields are from the stock GPL driver
// (modem_v1/modem_ctrl_s5000ap.c, link_device_shmem.c, mcu_ipc,
// cal-if/exynos9820/pmucal_cp_exynos9820.h). The 2200 PMU sequences, SMC IDs
// and DT layout are cited per use below from the LineageOS s5e9925 GPL kernel
// under ref/lineage-s5e9925-cp/ and from exynos2200-r0s-cp.dtsi. Those are
// facts (register offsets, bit numbers, SMC call numbers), transcribed, not
// copied as code.

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/if_arp.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/regmap.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/time.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/wwan.h>

#include "exynos-cp-soc.h"

/*
 * PMU CP-control bit fields. The register OFFSETS differ per SoC and come from
 * struct cp_soc_data (soc->pmu_cp_*); only the bit positions are shared.
 * 9820: pmucal_cp_exynos9820.h. 2200: pmucal_cp_s5e9925.h (cited in
 * exynos-cp-soc.h). CP_INT_EN / V_PWREN exist on the 2200 only.
 */
#define PMU_CP_PWRON			BIT(0)	/* CONFIGURATION bit0, STATUS bit0 */
#define PMU_CP_CTRL_S_START		BIT(3)	/* CTRL_S bit3 */
#define PMU_CP_OUT_DUMP_PC_NO_PG	BIT(16)	/* OUT bit16 */
#define PMU_CP_IN_PWRDN_DONE		BIT(4)	/* IN bit4 */
#define PMU_CP_INT_EN_B3		BIT(3)	/* 2200 CP_INT_EN, pmucal_cp_s5e9925.h:20,37 */
#define PMU_CP_INT_EN_B5		BIT(5)	/* 2200 CP_INT_EN, pmucal_cp_s5e9925.h:21,38 */

/*
 * The 2200 cp_reset_assert V_PWREN ramp, pmucal_cp_s5e9925.h:14/16/18. These
 * are PMUCAL_SET_BIT_ATOMIC steps: stock pmucal_set_bit_atomic
 * (pmucal_rae.c:191-197) writes the VALUE to the PMU_ALIVE atomic-set alias
 * (offset | 0xc000), and on that alias the written value is a BIT NUMBER
 * (exynos-pmu-if.c:33-36 and its caller exynos_pmu_update, :64-71, which
 * writes bit index i). So the ramp sets V_PWREN bit 14, then 15, then 16 and
 * leaves every other bit alone. It is NOT a whole-register write of 0xe/0xf/
 * 0x10 (what this driver did before, which would clear all other V_PWREN bits).
 */
#define PMU_ALIVE_SET_ALIAS		0xc000
#define PMU_CP_V_PWREN_RAMP0		0xe	/* bit number */
#define PMU_CP_V_PWREN_RAMP1		0xf
#define PMU_CP_V_PWREN_RAMP2		0x10

/* MCU_IPC mailbox (drivers/misc/mcu_ipc/regs-mcu_ipc.h) */
#define MBOX_MCUCTLR			0x00
#define MBOX_MCUCTLR_MSWRST		BIT(0)
#define MBOX_INTGR0			0x08
#define MBOX_INTCR0			0x0c
#define MBOX_INTMR0			0x10
#define MBOX_INTSR0			0x14
#define MBOX_INTGR1			0x1c
#define MBOX_INTCR1			0x20
#define MBOX_ISSR(n)			(0x80 + 4 * (n))
#define MBOX_NUM_ISSR			64
#define MBOX_RX_INT(n)			BIT(16 + (n))

/*
 * Mailbox map and status-word fields. The 9820 hardcodes these; the 2200
 * carries them in DT (see exynos2200-r0s-cp.dtsi), so they are runtime values
 * in struct cp_map, filled either from the 9820 defaults below or from DT when
 * soc->map_from_dt is set. The default values are exactly the 9820 constants,
 * so the 9820 path is behaviour-identical.
 */

/* 9820 mailbox slot (ISSR box) indices, stock DT mif_pdata */
#define MBX_AP2CP_MSG			0
#define MBX_CP2AP_MSG			1
#define MBX_AP2CP_STATUS		2
#define MBX_CP2AP_STATUS		3
#define MBX_AP2CP_KERNELTIME		9
/* 9820 doorbell bit indices */
#define INT_AP2CP_MSG			0
#define INT_AP2CP_WAKEUP		1
#define INT_AP2CP_STATUS		2
#define INT_AP2CP_ACTIVE		3
#define IRQ_CP2AP_MSG			0
#define IRQ_CP2AP_STATUS		2
#define IRQ_CP2AP_WAKELOCK		8

/* 9820 fields of the united status words */
#define SBI_CP_STATUS			GENMASK(4, 1)
#define SBI_CP2AP_WAKELOCK		BIT(6)
#define SBI_AP_STATUS			GENMASK(4, 1)
#define SBI_PDA_ACTIVE			BIT(5)
#define SBI_SYS_REV			GENMASK(13, 6)
#define SBI_DS_DET			GENMASK(15, 14)
#define SBI_DEVICE_TYPE			GENMASK(22, 18)
#define SBI_KERNELTIME_SEC		GENMASK(31, 20)	/* seconds into the UTC hour */
#define SBI_KERNELTIME_USEC		GENMASK(19, 0)

#define CP_IPC_VERSION_SIPC5		0x32

/*
 * A control message (ap2cp/cp2ap msg, status, kerneltime). Stock cpif
 * construct_ctrl_msg() (ref/.../cpif/link_device_memory.h:638-661) reads it
 * from the DT as <type loc>: type MAILBOX_SR keeps the word in a mailbox ISSR
 * box (loc = box index, read via cp_mbox_get_sr: shared_reg_offset + 4*sr_num,
 * ref/.../cpif/mcu_ipc.c:291-316); type DRAM_V1/DRAM_V2 keeps it in shared
 * memory at cmsg_base + loc (loc = byte offset). The 9820 uses MAILBOX_SR; the
 * 2200 (r0s) uses DRAM_V2 (= 3): the r0s DT writes ap2cp_msg = <3 off> and
 * stock modem_ctrl.c:19 checks ap2cp_kerneltime_sec.type == DRAM_V2. The
 * mailbox then carries ONLY the doorbell interrupts on the 2200.
 */
#define CMSG_TYPE_NONE			0
#define CMSG_MAILBOX_SR			1	/* 9820: a mailbox ISSR box */
#define CMSG_DRAM_V1			2
#define CMSG_DRAM_V2			3	/* 2200: shmem at cmsg_base + loc */

struct cp_cmsg {
	u8 type;
	u32 loc;			/* MAILBOX_SR: ISSR box; DRAM_*: byte offset */
};

/*
 * runtime mailbox map. sbi_* are full 32-bit masks (field value positioned,
 * not the DT width-mask). Control-message words are cp_cmsg (box or shmem);
 * the int_ and irq_ doorbells are always INTGR1/INTSR bit numbers in the mailbox.
 */
struct cp_map {
	struct cp_cmsg ap2cp_msg, cp2ap_msg, ap2cp_status, cp2ap_status;
	struct cp_cmsg kerneltime_sec, kerneltime_usec;
	u32 cmsg_off;			/* DRAM_V2: cmsg_base = ipc + cmsg_off */
	bool kerneltime_split;		/* 2200: sec and usec in separate words */
	u32 int_ap2cp_msg, int_ap2cp_wakeup, int_ap2cp_status, int_ap2cp_active;
	u32 irq_cp2ap_msg, irq_cp2ap_status, irq_cp2ap_wakelock;
	u32 sbi_cp_status, sbi_cp2ap_wakelock, sbi_ap_status, sbi_pda_active;
	u32 sbi_sys_rev, sbi_ds_det, sbi_device_type;
	u32 sbi_kerneltime_sec, sbi_kerneltime_usec;
	u32 ipc_version;
};

/* runtime field get/set, since the sbi masks are no longer compile constants */
static inline u32 cp_field_get(u32 mask, u32 val)
{
	return mask ? (val & mask) >> __ffs(mask) : 0;
}

static inline u32 cp_field_prep(u32 mask, u32 val)
{
	return mask ? (val << __ffs(mask)) & mask : 0;
}

/*
 * What MODEM_ON writes on Android (ap_status 0x00446a20): one SIM detected,
 * board revision 168, display "connected, type 1", PDA active. These are the
 * S10e (9820) identity values, kept for the 9820 path.
 */
#define S10E_DS_DET			1
#define S10E_HW_REV			168
#define S10E_DEVICE_TYPE		0x11

/*
 * r0s (2200) identity. Stock reads sys_rev by OR-ing the hw_rev GPIOs
 * (get_system_rev, ref/.../cpif/modem_ctrl_s5000ap.c:158-180) and ds_det from
 * mif,gpio_ds_det, else the ds_detect module param default 2 (get_ds_detect,
 * :185-200). The captured r0s cpif node carries NEITHER GPIO (only pinctrl and
 * the sbi_* positions), so on this board stock resolves sys_rev = 0 (no GPIOs)
 * and ds_det = 2 (the param default; the S22 is one physical SIM + eSIM, i.e.
 * dual-SIM capable). These params mirror that and allow an override; there is
 * NO device_type field on the 2200 (absent from the r0s cpif node). Read only.
 */
static int sys_rev;			/* r0s united_status bits 13:6 (hw_rev) */
module_param(sys_rev, int, 0444);
MODULE_PARM_DESC(sys_rev, "r0s board revision in ap2cp status (DT has no hw_rev GPIOs; default 0)");

static int ds_det = 2;			/* r0s united_status bits 15:14 */
module_param(ds_det, int, 0444);
MODULE_PARM_DESC(ds_det, "r0s dual-SIM detect in ap2cp status (stock ds_detect default 2)");

/*
 * Stage-2 boot dry run. When set, every PMU write, secure SMC and shmem/mailbox
 * control-message write in the boot ioctl path is LOGGED and NOT performed, and
 * the power/status polls return at once. Reads still happen. It produces the
 * reviewed write list without touching the CP; it is a no-op outside the boot
 * ioctls. Read-only param (set at insmod).
 */
static bool dry_run;
module_param(dry_run, bool, 0444);
MODULE_PARM_DESC(dry_run, "Stage-2: log every PMU/SMC/shmem write, perform none");

/*
 * Legacy 4 MB map at the start of the IPC region, used for the boot
 * handshake (link_device_memory.h struct shmem_4mb_phys_map). Head and
 * tail are byte indices; "tx" is AP->CP. The map OFFSET into the carve-out is
 * soc->ipc_offset (9820 0x0b200000, 2200 0x00380000).
 */
#define IPC_MAGIC			0x00
#define IPC_ACCESS			0x04
#define IPC_RAW_TX_HEAD			0x18
#define IPC_RAW_TX_TAIL			0x1c
#define IPC_RAW_RX_HEAD			0x20
#define IPC_RAW_RX_TAIL			0x24
#define IPC_RAW_TX_BUFF			0x3000
#define IPC_RAW_TX_SIZE			0x1fd000
#define IPC_RAW_RX_BUFF			0x200000
#define IPC_RAW_RX_SIZE			0x200000
#define MEM_BOOT_MAGIC			0x424f4f54

/* SIPC5 link header, as umts_boot0 (ch 0xd7, BOOT_ALIGNED) frames it */
#define SIPC5_START			0xf8
#define SIPC5_PADDING			BIT(2)
#define SIPC5_EXT_LEN			BIT(1)
#define SIPC5_CTL			BIT(0)
#define SIPC5_CH_BOOT0			0xd7

/* cp2ap_msg words of the legacy map */
#define MSG_INT_VALID			0x80
#define MSG_CMD_VALID			0x40
#define MSG_CMD_FIELD			0x3f
#define CMD_INIT_START			0x01
#define CMD_INIT_END			0x02
#define CMD_CRASH_RESET			0x07
#define CMD_PHONE_START			0x08
#define CMD_CRASH_EXIT			0x09
#define CMD_PIF_INIT_DONE		0x0d
#define MSG_SEND_DATA			0x01
#define MEM_IPC_MAGIC			0xaa

/*
 * SBD ring layout over the IPC region (include/sbd.h, link_device_memory_sbd.c).
 */
#define SBD_DESC_RGN			0x800		/* 2 KiB ctrl + cmd rgn */
#define SBD_DESC_END			0x10000
#define SBD_BUFF_RGN			0x10000
#define SBD_MAX_LINKS			32
#define SBD_RB_CH			(SBD_DESC_RGN + 12)
#define SBD_RB_DESC			(SBD_RB_CH + SBD_MAX_LINKS * 16)
#define SBD_RBPS			(SBD_RB_DESC + SBD_MAX_LINKS * 2 * 20)
#define SBD_ETDAC			(SBD_DESC_RGN - 8)
#define IPC_CLK_TABLE			0x28
#define CP_NUM_IODS			3

/*
 * PS data (kit/modem/PS-DATA-SPEC.md). rmnet0..7 are SIPC channels 10..17; they
 * share ring 8 (hiprio) and ring 9 (multipdp), raw IP per slot with the channel
 * in size_v bits 23:16. DL also arrives through pktproc.
 *
 * 9820 pktproc lives in a dedicated modem_spare carve-out (AP 0xd0000000 = CP
 * 0x50000000), DL only. The 2200 pktproc lives in the cp_rmem1 carve-out, is
 * DL+UL, 36-bit addressed, and gets a dedicated BAAW opened by an SMC at
 * re-init (see cp_security_request_9925). Its base/size/offsets come from DT. Both
 * reach the common cp_rx_pktproc through struct cp_pktproc.
 */
#define PS_CH_FIRST			10
#define PS_CH_LAST			17
#define PS_UL_LINK			9		/* multipdp */
#define PS_MTU				1500
/* 9820 modem_spare */
#define SPARE_PHYS			0xd0000000
#define SPARE_SIZE			0x1600000
#define SPARE_CP_BASE			0x50000000
#define PP_DESC_BASE			0x100		/* gdesc: desc_base, num, data_base, fore, rear */
#define PP_NUM				8192
#define PP_DESC_SIZE			24		/* data_addr u32 @0, length u16 @16, channel u8 @18 */
#define PP_DATA_BASE			0x100000
#define PP_DATA_END			0x1100000
/* ring 9 zerocopy DL */
#define ZMB_OFF				0x1100000	/* in modem_spare */
#define ZMB_CELL			0xa00
#define ZMB_HEADROOM			130		/* NET_SKB_PAD + NET_IP_ALIGN */
#define ZMB_SHMEM_SIZE			0x5f00000

/*
 * pktproc configuration. Defaults are the 9820 modem_spare numbers; when
 * soc->map_from_dt the DL/UL region layout is read from the DT pktproc
 * properties and the region is the cp_rmem1 carve-out.
 */
struct cp_pktproc {
	bool mapped;			/* cp->spare is valid */
	bool legacy_spare;		/* 9820 modem_spare@d0000000 layout */
	bool dl_support, ul_support;	/* 2200 DT */
	bool use_36bit_addr;		/* 2200 DT: 36-bit CP-side addressing */
	bool use_dedicated_baaw;	/* 2200 DT: open a BAAW for the region */
	u64 cp_base;			/* CP-side base for the BAAW SMC (pktproc_cp_base) */
	phys_addr_t ap_base;		/* AP physical base of the pktproc region */
	size_t region_size;
	/* generic descriptor-queue layout (9820 defaults; 2200 from DT) */
	u32 cp_data_base;		/* CP-side address of the data region */
	u32 desc_base_off;		/* gdesc offset in the region */
	u32 data_base_off;		/* data region offset in the region */
	u32 data_end_off;
	u32 num;
	/* 2200 DL/UL region offsets (DT), kept for the stage-2 datapath */
	u32 dl_info_off, dl_info_size, dl_desc_off, dl_desc_size;
	u32 ul_info_off, ul_buff_size;
};

static unsigned int ps_ul_ch = PS_CH_FIRST;
module_param(ps_ul_ch, uint, 0644);
MODULE_PARM_DESC(ps_ul_ch, "SIPC channel rmnet0 sends on (10 = PDP cid 1 [guess])");

static unsigned int wake_ms = 1000;
module_param(wake_ms, uint, 0644);
MODULE_PARM_DESC(wake_ms, "ms the AP stays awake after each CP message (0 = none)");

/* the channels userspace gets, with their ring (link id) */
static const struct {
	const char *name;
	u8 ch, link;
} cp_iod_cfg[CP_NUM_IODS] = {
	{ "umts_ipc0", 235, 1 },
	{ "umts_ipc1", 236, 2 },	/* rild's second instance uses it too */
	{ "umts_rfs0", 245, 3 },
};

enum { UL, DL };

struct cp_link_cfg {
	u8 ch;
	bool ps;		/* raw IP slots, not SIPC5 frames */
	bool zerocopy_dl;	/* DL buffers are handed out by the AP */
	u16 len[2];
	u16 size[2];
};

/*
 * stock DT io_device_0..17 that get a ring, in order (ids 0..9). The SIPC5
 * channel numbers (umts_ipc0=235, umts_ipc1=236, umts_rfs0=245, the PS rings)
 * are standard across Shannon CPs, so this built-in table is kept for both
 * SoCs (the port note allows it).
 */
static const struct cp_link_cfg cp_links[] = {
	{  35, false, false, {  16,   16 }, { 2048, 2048 } },	/* umts_cass */
	{ 235, false, false, {  16,   32 }, { 4096, 4096 } },	/* umts_ipc0 */
	{ 236, false, false, {  16,   32 }, { 4096, 4096 } },	/* umts_ipc1 */
	{ 245, false, false, {  16,  512 }, { 2048, 2048 } },	/* umts_rfs0 */
	{   1, false, false, {  32,   64 }, { 2048, 2048 } },	/* umts_csd */
	{  25, false, false, {  16,   16 }, { 2048, 2048 } },	/* umts_router */
	{  28, false, false, {  16,  128 }, { 2048, 2048 } },	/* umts_dm0 */
	{ 244, false, false, {  16,   32 }, { 2048, 2048 } },	/* ipc_loopback0 */
	{  10, true,  false, { 256,  256 }, { 2048, 2048 } },	/* multipdp_hiprio */
	{  11, true,  true,  { 512, 1024 }, { 2048,    8 } },	/* multipdp */
};
#define CP_NUM_LINKS			ARRAY_SIZE(cp_links)

struct cp_ring {
	u16 len, size;
	u32 buff;		/* offsets into the IPC region */
	u32 addr_v, size_v;
	u32 rp, wp;		/* offsets of the u16 pointers */
	u16 zc_rd;		/* zerocopy DL: next slot to read */
	/* RX reassembly of a frame that spans slots */
	u8 *frm;
	unsigned int total, rcvd;
};

/* EL3 services (modem_v1.h). The SMC_ID numbers are per-SoC (soc->smc_id_*) */
#define SSS_CLK_ENABLE			0
#define SSS_CLK_DISABLE			1
#define CP_SEC_MODE_NORMAL		0
#define CP_SEC_MODE_CHECK_CONTINUE	8
#define CP_CHECK_SIGN_NOT_FINISH	0x100
#define CP_SEC_MAX_TRY			0x1000
#define CP_SMC_READ_CTRL		3
#define CP_SMC_WRITE_CTRL		4
#define CP_SMC_CTRL_S			0	/* enum cp_control */
#define CP_NOT_WORKING			0xb
/*
 * 2200 dedicated-BAAW SMC (ref/.../cpif/modem_prj.h:64 CP_BOOT_EXT_BAAW = 11;
 * cpif/link_device.c:2917-2920). SYSMMU_BAAW_SIZE from link_device.c:83.
 */
#define CP_BOOT_EXT_BAAW		11
#define CP_SYSMMU_BAAW_SIZE		0x8000000

/* modem_v1 ioctls ('o'), same numbers as the stock driver */
#define IOCTL_MODEM_ON			_IO('o', 0x19)
#define IOCTL_MODEM_OFF			_IO('o', 0x20)	/* stock IOCTL_POWER_OFF */
#define IOCTL_MODEM_RESET		_IO('o', 0x21)
#define IOCTL_MODEM_BOOT_ON		_IO('o', 0x22)
#define IOCTL_MODEM_BOOT_OFF		_IO('o', 0x23)
#define IOCTL_MODEM_STATUS		_IO('o', 0x27)
#define IOCTL_MODEM_DL_START		_IO('o', 0x28)
#define IOCTL_MODEM_XMIT_BOOT		_IO('o', 0x40)
#define IOCTL_SECURITY_REQ		_IO('o', 0x53)

struct modem_firmware {
	u64 binary;
	u32 size;
	u32 m_offset;
	u32 b_offset;
	u32 mode;
	u32 len;
} __packed;

struct modem_sec_req {
	u32 mode;
	u32 param2;
	u32 param3;
	u32 param4;
} __packed;

enum cp_state {
	CP_OFFLINE,
	CP_BOOTING,
	CP_ONLINE,
	CP_CRASHED,
};

struct exynos_cp {
	struct device *dev;
	const struct cp_soc_data *soc;
	struct cp_map map;
	struct cp_pktproc pp;
	struct regmap *pmu;
	void __iomem *mbox;
	void __iomem *ap2cp_cfg;

	phys_addr_t phys;
	size_t size;
	void *base;		/* whole modem_if carve-out, write-combined */
	bool mem_ok;		/* EL3 has opened the carve-out to the AP */

	struct miscdevice boot;
	u8 boot_ch;		/* SIPC5 channel of umts_boot0 (DT iodevs, else default) */
	struct mutex lock;
	wait_queue_head_t wq;
	enum cp_state state;
	u32 cp2ap_msg;		/* last value the CP posted with IRQ_CP2AP_MSG */
	bool init_start;	/* CP posted CMD_INIT_START */
	unsigned long msg_count;
	bool cp_wakelock;	/* the CP asked the AP to stay awake */

	/* link, valid once the CP has asked for it */
	struct cp_ring ring[CP_NUM_LINKS][2];
	bool sbd_up;		/* rings laid out, PIF_INIT_DONE sent */
	bool ipc_up;		/* CP_START seen, IPC magic set */
	bool init_end;		/* INIT_END sent */
	struct mutex tx_lock;
	void __iomem *etdac_otp;
	unsigned long rx_frames, rx_dropped;

	/* PS data */
	void *spare;		/* pktproc region, write-combined */
	struct net_device *ps_dev;
	spinlock_t ps_tx_lock;	/* ring 9 UL, from ndo_start_xmit */
	bool ps_ch_seen[PS_CH_LAST - PS_CH_FIRST + 1];

	/* WWAN AT port <-> /dev/umts_atbridge */
	struct wwan_port *at_port;
	struct miscdevice at_bridge;
	struct sk_buff_head at_txq;	/* AT commands from the port */
	wait_queue_head_t at_wq;
	atomic_t at_bridge_open;

	struct cp_iod {
		struct exynos_cp *cp;
		struct miscdevice misc;
		u8 ch, link;
		atomic_t opened;
		struct sk_buff_head rxq;
		wait_queue_head_t wq;
	} iod[CP_NUM_IODS];
};

static unsigned long cp_smc(unsigned long id, unsigned long a1,
			    unsigned long a2, unsigned long a3);

/* PMU */

/*
 * PMU write wrappers. In dry_run they log the write (register offset, mask,
 * value) and perform nothing; otherwise they are the plain regmap calls. Reads
 * (cp_powered, the polls) are always real.
 */
static void pmu_wr(struct exynos_cp *cp, unsigned int reg, u32 val)
{
	if (dry_run) {
		dev_info(cp->dev, "dry: PMU W [0x%04x] = 0x%08x\n", reg, val);
		return;
	}
	regmap_write(cp->pmu, reg, val);
}

static void pmu_upd(struct exynos_cp *cp, unsigned int reg, u32 mask, u32 val)
{
	if (dry_run) {
		dev_info(cp->dev, "dry: PMU RMW [0x%04x] mask 0x%08x val 0x%08x\n",
			 reg, mask, val);
		return;
	}
	regmap_update_bits(cp->pmu, reg, mask, val);
}

static bool cp_powered(struct exynos_cp *cp)
{
	u32 val = 0;

	regmap_read(cp->pmu, cp->soc->pmu_cp_status, &val);
	return val & PMU_CP_PWRON;
}

/* CONFIGURATION bit0: power requested (set by cp_init, cleared by reset_assert) */
static bool cp_pwr_requested(struct exynos_cp *cp)
{
	u32 val = 0;

	regmap_read(cp->pmu, cp->soc->pmu_cp_configuration, &val);
	return val & PMU_CP_PWRON;
}

/* STATUS bit0 only */
static int cp_wait_pwr(struct exynos_cp *cp, bool on)
{
	u32 val;

	if (dry_run) {
		dev_info(cp->dev, "dry: skip wait STATUS==%d\n", on);
		return 0;
	}
	return regmap_read_poll_timeout(cp->pmu, cp->soc->pmu_cp_status, val,
					!!(val & PMU_CP_PWRON) == on, 100, 100000);
}

/* CP_IN bit4 (PWRDN_DONE / ready) */
static int cp_wait_cp_in(struct exynos_cp *cp)
{
	u32 val;

	if (dry_run) {
		dev_info(cp->dev, "dry: skip wait CP_IN PWRDN_DONE\n");
		return 0;
	}
	return regmap_read_poll_timeout(cp->pmu, cp->soc->pmu_cp_in, val,
					val & PMU_CP_IN_PWRDN_DONE, 100, 100000);
}

static int cp_wait_status(struct exynos_cp *cp, bool on)
{
	int ret = cp_wait_pwr(cp, on);

	if (ret || !on)
		return ret;
	return cp_wait_cp_in(cp);
}

/*
 * CP_CTRL_S through EL3, the form of stock pmucal_smc_read/pmucal_smc_write
 * (9820: cal-if/pmucal_cp.c, live via pmucal_rae.c:398-408; the same functions
 * are in the s5e9925 tree, cal-if/pmucal/pmucal_cp.c:215-309, include/
 * pmucal_cp.h:9-15): exynos_smc(SMC_ID 0x82000700, READ_CTRL 3, half, CP_CTRL_S
 * 0) per 16-bit half, answer (half value << 16) | error; WRITE_CTRL 4 with
 * the merged value; then the read-back pmucal_smc_write does (:308).
 *
 * 9820: CP_CTRL_S is secure there; a plain write from EL1 hangs the SoC.
 * s5e9925: stock never calls these SMCs - its pmucal_rae_handle_cp_seq
 * (pmucal_rae.c:492-501) writes CP_CTRL_S as a plain register. The owner rule
 * keeps CP_CTRL_S on the SMC path here. On r0s the first READ_CTRL (half 0
 * and 1, made inside SECURITY_REQ before any security SMC) answered 0x23 =
 * 35, an error code that no public cpif enum names (smc_error_flag stops at
 * 25). See DIAGNOSIS.md.
 */
static int cp_ctrl_s_read(struct exynos_cp *cp, u32 *val)
{
	unsigned long lo, hi;

	/* pmucal_smc_read: half 0, check, half 1, check (pmucal_cp.c:231-247) */
	lo = cp_smc(cp->soc->smc_id_cp, CP_SMC_READ_CTRL, 0, CP_SMC_CTRL_S);
	if (lo & 0xffff) {
		dev_err(cp->dev, "CP_CTRL_S read failed: half 0 answered 0x%lx\n", lo);
		return -EIO;
	}
	hi = cp_smc(cp->soc->smc_id_cp, CP_SMC_READ_CTRL, 1, CP_SMC_CTRL_S);
	if (hi & 0xffff) {
		dev_err(cp->dev, "CP_CTRL_S read failed: half 1 answered 0x%lx\n", hi);
		return -EIO;
	}
	*val = (((hi >> 16) & 0xffff) << 16) | ((lo >> 16) & 0xffff);
	return 0;
}

static int cp_ctrl_s_update(struct exynos_cp *cp, u32 mask, u32 val)
{
	unsigned long ret;
	u32 cur, back;
	int err;

	err = cp_ctrl_s_read(cp, &cur);
	if (err)
		return err;
	ret = cp_smc(cp->soc->smc_id_cp, CP_SMC_WRITE_CTRL, (cur & ~mask) | val,
		     CP_SMC_CTRL_S);
	if (ret) {
		dev_err(cp->dev, "CP_CTRL_S write failed %lx\n", ret);
		return -EIO;
	}
	dev_info(cp->dev, "CP_CTRL_S 0x%08x -> 0x%08x\n", cur, (cur & ~mask) | val);
	/* stock pmucal_smc_write ends with pmucal_smc_read(seq, 0): log only */
	if (!cp_ctrl_s_read(cp, &back))
		dev_info(cp->dev, "CP_CTRL_S read back 0x%08x\n", back);
	return 0;
}

static int cp_pmu_init(struct exynos_cp *cp)
{
	int ret;

	/*
	 * s5e9925 cp_init (pmucal_cp_s5e9925.h:2-7) and exynos9820 cp_init both:
	 * CTRL_S bit3, CONFIGURATION bit0, wait STATUS bit0, wait CP_IN bit4.
	 */
	ret = cp_ctrl_s_update(cp, PMU_CP_CTRL_S_START, PMU_CP_CTRL_S_START);
	if (ret)
		return ret;
	pmu_upd(cp, cp->soc->pmu_cp_configuration, PMU_CP_PWRON, PMU_CP_PWRON);
	return cp_wait_status(cp, true);
}

/* V_PWREN bit 14, 15, 16 set one at a time, 1 ms apart (see PMU_CP_V_PWREN_*) */
static void cp_pmu_v_pwren_ramp(struct exynos_cp *cp)
{
	unsigned int alias = cp->soc->pmu_cp_v_pwren | PMU_ALIVE_SET_ALIAS;

	pmu_wr(cp, alias, PMU_CP_V_PWREN_RAMP0);
	usleep_range(1000, 1100);
	pmu_wr(cp, alias, PMU_CP_V_PWREN_RAMP1);
	usleep_range(1000, 1100);
	pmu_wr(cp, alias, PMU_CP_V_PWREN_RAMP2);
	usleep_range(1000, 1100);
}

static int cp_pmu_reset_assert(struct exynos_cp *cp)
{
	const struct cp_soc_data *soc = cp->soc;

	/*
	 * 2200 cp_reset_assert ALWAYS ramps V_PWREN 0xe/0xf/0x10 at 1 ms each
	 * and clears CP_INT_EN bits 3,5 before dropping CONFIGURATION bit0
	 * (pmucal_cp_s5e9925.h:13-23). The 9820 has no V_PWREN/INT_EN and only
	 * drops CONFIGURATION bit0.
	 */
	if (soc->pmu_cp_v_pwren) {
		cp_pmu_v_pwren_ramp(cp);
		pmu_upd(cp, soc->pmu_cp_int_en, PMU_CP_INT_EN_B3, 0);
		pmu_upd(cp, soc->pmu_cp_int_en, PMU_CP_INT_EN_B5, 0);
	}
	pmu_upd(cp, soc->pmu_cp_configuration, PMU_CP_PWRON, 0);
	return cp_wait_pwr(cp, false);
}

static int cp_pmu_reset_release(struct exynos_cp *cp)
{
	const struct cp_soc_data *soc = cp->soc;
	int ret;

	/*
	 * 2200 cp_reset_release V_PWREN ramp is under CONFIG_PROJECT_NAME_R11
	 * only; r0s is NOT R11 (soc->reset_release_ramp == false) so it is
	 * skipped (pmucal_cp_s5e9925.h:27-34).
	 */
	if (soc->reset_release_ramp && soc->pmu_cp_v_pwren)
		cp_pmu_v_pwren_ramp(cp);
	pmu_upd(cp, soc->pmu_cp_configuration, PMU_CP_PWRON, PMU_CP_PWRON);
	if (soc->pmu_cp_int_en) {
		/*
		 * 2200: wait STATUS bit0, set CP_INT_EN bits 3,5, wait CP_IN
		 * bit4 (pmucal_cp_s5e9925.h:35-39).
		 */
		ret = cp_wait_pwr(cp, true);
		if (ret)
			return ret;
		pmu_upd(cp, soc->pmu_cp_int_en, PMU_CP_INT_EN_B3, PMU_CP_INT_EN_B3);
		pmu_upd(cp, soc->pmu_cp_int_en, PMU_CP_INT_EN_B5, PMU_CP_INT_EN_B5);
		return cp_wait_cp_in(cp);
	}
	/* 9820: wait STATUS bit0 then CP_IN bit4 */
	return cp_wait_status(cp, true);
}

static void cp_pmu_dump_pc_no_pg(struct exynos_cp *cp, bool enable)
{
	pmu_upd(cp, cp->soc->pmu_cp_out, PMU_CP_OUT_DUMP_PC_NO_PG,
		 enable ? PMU_CP_OUT_DUMP_PC_NO_PG : 0);
}

/* mailbox */

static u32 mbox_get(struct exynos_cp *cp, unsigned int n)
{
	return readl(cp->mbox + MBOX_ISSR(n));
}

static void mbox_set(struct exynos_cp *cp, unsigned int n, u32 val)
{
	if (dry_run) {
		dev_info(cp->dev, "dry: mbox W ISSR[%u] = 0x%08x\n", n, val);
		return;
	}
	writel(val, cp->mbox + MBOX_ISSR(n));
}

static void mbox_ring(struct exynos_cp *cp, unsigned int n)
{
	if (dry_run) {
		dev_info(cp->dev, "dry: mbox doorbell INTGR1 bit %u\n", n);
		return;
	}
	writel(BIT(n), cp->mbox + MBOX_INTGR1);
}

static void mbox_sw_reset(struct exynos_cp *cp)
{
	if (dry_run) {
		dev_info(cp->dev, "dry: mbox MCUCTLR SW reset\n");
		return;
	}
	writel(readl(cp->mbox + MBOX_MCUCTLR) | MBOX_MCUCTLR_MSWRST,
	       cp->mbox + MBOX_MCUCTLR);
	udelay(5);
}

static void mbox_unmask(struct exynos_cp *cp, unsigned int n)
{
	writel(readl(cp->mbox + MBOX_INTMR0) & ~MBOX_RX_INT(n),
	       cp->mbox + MBOX_INTMR0);
}

static void __iomem *cp_ipc(struct exynos_cp *cp);

/*
 * Control-message read/write. MAILBOX_SR (9820) uses the ISSR box; DRAM_V2
 * (2200) uses shared memory at cp_ipc + cmsg_off + loc. In dry_run a write is
 * logged, not performed (reads are always real). Mirrors stock get_ctrl_msg /
 * set_ctrl_msg (ref/.../cpif/link_device_memory.h:680-716).
 */
static u32 cmsg_rd(struct exynos_cp *cp, const struct cp_cmsg *m)
{
	if (m->type == CMSG_DRAM_V2)
		return ioread32((u8 __iomem *)cp_ipc(cp) + cp->map.cmsg_off + m->loc);
	return mbox_get(cp, m->loc);		/* MAILBOX_SR (9820) */
}

static void cmsg_wr(struct exynos_cp *cp, const struct cp_cmsg *m, u32 val)
{
	if (m->type == CMSG_DRAM_V2) {
		if (dry_run) {
			dev_info(cp->dev, "dry: shmem W cmsg+0x%x (ipc+0x%x) = 0x%08x\n",
				 m->loc, cp->map.cmsg_off + m->loc, val);
			return;
		}
		iowrite32(val, (u8 __iomem *)cp_ipc(cp) + cp->map.cmsg_off + m->loc);
		return;
	}
	mbox_set(cp, m->loc, val);		/* MAILBOX_SR (9820); dry-aware */
}

static unsigned int cp_status_field(struct exynos_cp *cp)
{
	return cp_field_get(cp->map.sbi_cp_status,
			    cmsg_rd(cp, &cp->map.cp2ap_status));
}


/* link */

static void cp_send_msg(struct exynos_cp *cp, u32 val)
{
	cmsg_wr(cp, &cp->map.ap2cp_msg, val);
	mbox_ring(cp, cp->map.int_ap2cp_msg);
}

static void cp_send_cmd(struct exynos_cp *cp, u32 cmd)
{
	dev_info(cp->dev, "cmd 0x%02x -> CP\n", cmd);
	cp_send_msg(cp, MSG_INT_VALID | MSG_CMD_VALID | cmd);
}

static u16 ring_get(struct exynos_cp *cp, u32 off)
{
	return readw(cp_ipc(cp) + off);
}

static void ring_set(struct exynos_cp *cp, u32 off, u16 val)
{
	writew(val, cp_ipc(cp) + off);
}

/* init_sbd_link: lay the rings out the way stock does, then PIF_INIT_DONE */
static void cp_sbd_init(struct exynos_cp *cp)
{
	void __iomem *ipc = cp_ipc(cp);
	u32 desc = SBD_RBPS + CP_NUM_LINKS * 2 * 2 * 2;
	u32 buff = SBD_BUFF_RGN;
	unsigned int i, d, j;

	memset_io(ipc + SBD_DESC_RGN, 0, SBD_DESC_END - SBD_DESC_RGN);
	writel(1, ipc + SBD_DESC_RGN);			/* version */
	writel(CP_NUM_LINKS, ipc + SBD_DESC_RGN + 4);
	writel(SBD_RBPS, ipc + SBD_DESC_RGN + 8);

	for (i = 0; i < CP_NUM_LINKS; i++) {
		for (d = UL; d <= DL; d++) {
			struct cp_ring *rb = &cp->ring[i][d];
			u32 rbd = SBD_RB_DESC + (i * 2 + d) * 20;

			rb->len = cp_links[i].len[d];
			rb->size = cp_links[i].size[d];
			rb->buff = buff;
			buff += rb->len * rb->size;
			rb->addr_v = desc;
			rb->size_v = desc + rb->len * 4;
			desc += rb->len * 8;
			/* rbps = {ul_rp[], ul_wp[], dl_rp[], dl_wp[]} */
			rb->rp = SBD_RBPS + ((d * 2) * CP_NUM_LINKS + i) * 2;
			rb->wp = SBD_RBPS + ((d * 2 + 1) * CP_NUM_LINKS + i) * 2;
			rb->total = rb->rcvd = 0;

			for (j = 0; j < rb->len; j++) {
				writel(rb->buff + j * rb->size,
				       ipc + rb->addr_v + j * 4);
				writel(0, ipc + rb->size_v + j * 4);
			}

			writew(cp_links[i].ch, ipc + rbd);
			writew(0, ipc + rbd + 2);
			writew(d, ipc + rbd + 4);		/* direction */
			writew(1, ipc + rbd + 6);		/* signaling: irq */
			writel(MSG_INT_VALID | MSG_SEND_DATA, ipc + rbd + 8);
			writew(rb->len, ipc + rbd + 12);
			writew(i, ipc + rbd + 14);		/* id */
			writew(rb->size, ipc + rbd + 16);
			writew(0, ipc + rbd + 18);		/* payload_offset */

			writel(rbd, ipc + SBD_RB_CH + i * 16 + d * 8);
			writel(rb->addr_v, ipc + SBD_RB_CH + i * 16 + d * 8 + 4);
		}
	}
	if (cp->spare && cp->pp.legacy_spare) {
		void __iomem *sp = (void __iomem __force *)cp->spare;
		struct cp_ring *zc = &cp->ring[PS_UL_LINK][DL];

		/* every zerocopy DL slot but one gets its cell; dl_rp = how far we fed */
		for (j = 0; j < zc->len; j++)
			writeq(ZMB_SHMEM_SIZE + j * ZMB_CELL + ZMB_HEADROOM,
			       ipc + zc->buff + j * 8);
		zc->zc_rd = 0;
		writew(zc->len - 1, ipc + zc->rp);
		writew(0, ipc + zc->wp);

		memset_io(sp + PP_DESC_BASE, 0, PP_NUM * PP_DESC_SIZE);
		writel(SPARE_CP_BASE + PP_DESC_BASE, sp + 0x00);
		writel(PP_NUM, sp + 0x04);
		writel(SPARE_CP_BASE + PP_DATA_BASE, sp + 0x08);
		writel(0, sp + 0x0c);			/* fore_ptr, CP's */
		writel(0, sp + 0x10);			/* rear_ptr, ours */
	}
	wmb();
	dev_info(cp->dev, "SBD: %zu links, desc end %u, buffers end %u\n",
		 CP_NUM_LINKS, desc, buff);
	WRITE_ONCE(cp->sbd_up, true);
	cp_send_cmd(cp, CMD_PIF_INIT_DONE);
}

/* write_clk_table_to_shmem with no ECT tables + the ETDAC OTP word */
static void cp_write_init_end_data(struct exynos_cp *cp)
{
	void __iomem *ipc = cp_ipc(cp);
	static const char names[4][4] = { "CL0", "CL1", "MIF", "INT" };
	unsigned int i;
	u32 lo, hi;

	memcpy_toio(ipc + IPC_CLK_TABLE, "CT0", 4);
	writel(4, ipc + IPC_CLK_TABLE + 4);
	for (i = 0; i < 4; i++) {
		memcpy_toio(ipc + IPC_CLK_TABLE + 8 + i * 8, names[i], 4);
		writel(0, ipc + IPC_CLK_TABLE + 12 + i * 8);
	}

	if (cp->etdac_otp) {
		/* ETDAC0[479:464] = HPM_ASV14[31:16], ETDAC1[491:480] = HPM_ASV15[11:0] */
		lo = readl(cp->etdac_otp);
		hi = readl(cp->etdac_otp + 4);
		writew(0xedac, ipc + SBD_ETDAC);
		writew(0, ipc + SBD_ETDAC + 2);
		writel((((hi >> 8) & 0xf) << 24) | ((hi & 0xff) << 16) |
		       (((lo >> 24) & 0xff) << 8) | ((lo >> 16) & 0xff),
		       ipc + SBD_ETDAC + 4);
	}
	wmb();
}

/* rild_ready: the FMT channel and the RFS channel are both open */
static bool cp_iods_open(struct exynos_cp *cp)
{
	return atomic_read(&cp->iod[0].opened) &&
	       atomic_read(&cp->iod[2].opened);
}

/* rild_ready + INIT_END; called with cp->lock or from the irq thread */
static void cp_try_init_end(struct exynos_cp *cp)
{
	if (!READ_ONCE(cp->ipc_up) || !cp_iods_open(cp))
		return;
	if (!cp->init_end)
		cp_write_init_end_data(cp);
	cp->init_end = true;
	cp_send_cmd(cp, CMD_INIT_END);
}

/* cmd_phone_start_handler: shmem_reset_ipc_link, then online */
static void cp_phone_start(struct exynos_cp *cp)
{
	void __iomem *ipc = cp_ipc(cp);

	if (READ_ONCE(cp->ipc_up)) {
		/* the CP repeats CP_START every 100 ms until INIT_END */
		cp_try_init_end(cp);
		return;
	}
	writel(0, ipc + IPC_ACCESS);
	writel(0, ipc + IPC_MAGIC);
	writel(0, ipc + IPC_RAW_TX_HEAD);
	writel(0, ipc + IPC_RAW_TX_TAIL);
	writel(0, ipc + IPC_RAW_RX_HEAD);
	writel(0, ipc + IPC_RAW_RX_TAIL);
	writel(MEM_IPC_MAGIC, ipc + IPC_MAGIC);
	writel(1, ipc + IPC_ACCESS);
	wmb();
	if (readl(ipc + IPC_MAGIC) != MEM_IPC_MAGIC ||
	    readl(ipc + IPC_ACCESS) != 1) {
		dev_err(cp->dev, "IPC magic did not stick\n");
		return;
	}
	WRITE_ONCE(cp->ipc_up, true);
	cp->state = CP_ONLINE;
	dev_info(cp->dev, "CP_START: online\n");
	cp_try_init_end(cp);
}

static struct cp_iod *cp_ch2iod(struct exynos_cp *cp, u8 ch)
{
	unsigned int i;

	for (i = 0; i < CP_NUM_IODS; i++)
		if (cp->iod[i].ch == ch)
			return &cp->iod[i];
	return NULL;
}

static unsigned int sipc5_hdr_len(u8 cfg)
{
	if ((cfg & 3) == 3)
		return 5;		/* multi-frame control byte */
	if (cfg & SIPC5_EXT_LEN)
		return 6;		/* 32-bit length */
	return 4;
}

static unsigned int sipc5_frame_len(const u8 *h)
{
	if ((h[0] & 3) == SIPC5_EXT_LEN)
		return get_unaligned_le32(h + 2);
	return get_unaligned_le16(h + 2);
}

static void cp_deliver(struct exynos_cp *cp, u8 *frm, unsigned int len)
{
	unsigned int hdr = sipc5_hdr_len(frm[0]);
	struct cp_iod *iod = cp_ch2iod(cp, frm[1]);
	struct sk_buff *skb;

	cp->rx_frames++;
	if (!iod || !atomic_read(&iod->opened) || len < hdr ||
	    skb_queue_len(&iod->rxq) > 1024) {
		cp->rx_dropped++;
		return;
	}
	if ((frm[0] & 3) == 3)
		dev_warn_ratelimited(cp->dev, "ch %u multi-frame ctl 0x%02x\n",
				     frm[1], frm[4]);
	skb = alloc_skb(len - hdr, GFP_KERNEL);
	if (!skb) {
		cp->rx_dropped++;
		return;
	}
	skb_put_data(skb, frm + hdr, len - hdr);
	skb_queue_tail(&iod->rxq, skb);
	wake_up_interruptible(&iod->wq);
}

/* one raw IP packet of PS channel ch, from the CP's memory */
static void cp_ps_deliver(struct exynos_cp *cp, u8 ch, const void __iomem *src,
			  unsigned int len)
{
	struct net_device *ndev = cp->ps_dev;
	struct sk_buff *skb;
	u8 v;

	if (ch < PS_CH_FIRST || ch > PS_CH_LAST || !len || len > 2048) {
		dev_err_ratelimited(cp->dev, "PS DL ch %u len %u dropped\n", ch, len);
		return;
	}
	if (!cp->ps_ch_seen[ch - PS_CH_FIRST]) {
		cp->ps_ch_seen[ch - PS_CH_FIRST] = true;
		dev_info(cp->dev, "PS DL on ch %u\n", ch);
	}
	if (!ndev || !netif_running(ndev)) {
		cp->rx_dropped++;
		return;
	}
	skb = netdev_alloc_skb(ndev, len);
	if (!skb) {
		ndev->stats.rx_dropped++;
		return;
	}
	memcpy_fromio(skb_put(skb, len), src, len);
	v = skb->data[0] >> 4;
	if (v != 4 && v != 6) {
		ndev->stats.rx_errors++;
		dev_kfree_skb_any(skb);
		return;
	}
	skb->protocol = v == 6 ? htons(ETH_P_IPV6) : htons(ETH_P_IP);
	skb_reset_mac_header(skb);
	skb_reset_network_header(skb);
	ndev->stats.rx_packets++;
	ndev->stats.rx_bytes += len;
	netif_rx(skb);
}

/* ring 8 DL: raw IP per slot, channel in size_v[23:16] */
static void cp_rx_ps_ring(struct exynos_cp *cp, unsigned int id)
{
	struct cp_ring *rb = &cp->ring[id][DL];
	void __iomem *ipc = cp_ipc(cp);
	u16 rp = ring_get(cp, rb->rp), wp = ring_get(cp, rb->wp);
	u32 sz, off;

	if (rp >= rb->len || wp >= rb->len) {
		dev_err_ratelimited(cp->dev, "ring %u DL dirty rp %u wp %u\n",
				    id, rp, wp);
		return;
	}
	while (rp != wp) {
		rmb();
		sz = readl(ipc + rb->size_v + rp * 4);
		off = readl(ipc + rb->addr_v + rp * 4);
		if ((sz & 0xffff) <= rb->size && off < 0x500000 - (sz & 0xffff))
			cp_ps_deliver(cp, (sz >> 16) & 0xff, ipc + off, sz & 0xffff);
		else
			dev_err_ratelimited(cp->dev, "ring %u slot %u bad %#x @%#x\n",
					    id, rp, sz, off);
		mb();
		rp = (rp + 1) % rb->len;
		ring_set(cp, rb->rp, rp);
	}
}

/* ring 9 DL: read the cells the CP filled (up to dl_wp), give each slot back (dl_rp) */
static void cp_rx_zc_ring(struct exynos_cp *cp, unsigned int id)
{
	struct cp_ring *rb = &cp->ring[id][DL];
	void __iomem *ipc = cp_ipc(cp);
	void __iomem *zmb = (void __iomem __force *)cp->spare + ZMB_OFF;
	u16 rd = rb->zc_rd, fill = ring_get(cp, rb->wp), fed;
	u32 sz;

	if (!cp->spare || !cp->pp.legacy_spare || fill >= rb->len || rd >= rb->len)
		return;
	while (rd != fill) {
		rmb();
		sz = readl(ipc + rb->size_v + rd * 4);
		if ((sz & 0xffff) <= ZMB_CELL - ZMB_HEADROOM)
			cp_ps_deliver(cp, (sz >> 16) & 0xff,
				      zmb + rd * ZMB_CELL + ZMB_HEADROOM, sz & 0xffff);
		else
			dev_err_ratelimited(cp->dev, "ring %u zc slot %u bad %#x\n",
					    id, rd, sz);
		mb();
		/* the slot after the last fed one gets its cell back */
		fed = ring_get(cp, rb->rp);
		if (fed < rb->len) {
			writeq(ZMB_SHMEM_SIZE + fed * ZMB_CELL + ZMB_HEADROOM,
			       ipc + rb->buff + fed * 8);
			wmb();
			ring_set(cp, rb->rp, (fed + 1) % rb->len);
		}
		rd = (rd + 1) % rb->len;
	}
	rb->zc_rd = rd;
}

/*
 * pktproc: the CP advances fore_ptr, we read up to it and give back via
 * rear_ptr. The gdesc and data region are addressed by cp->pp (9820 modem_spare
 * constants by default; the 2200 region/offsets come from DT).
 *
 * NOTE (stage 2): the 2200 pktproc descriptor FORMAT and 36-bit addressing may
 * differ from the 9820 24-byte descriptor used here; the 2200 DL/UL datapath is
 * only exercised after the CP boots (post-INIT), and must be validated against
 * the stock cpif pktproc before use. It never runs at load.
 */
static void cp_rx_pktproc(struct exynos_cp *cp)
{
	void __iomem *sp = (void __iomem __force *)cp->spare;
	u32 fore, rear, len, addr;
	void __iomem *d;
	u8 ch;

	if (!sp || !cp->pp.legacy_spare)
		return;
	fore = readl(sp + 0x0c);
	rear = readl(sp + 0x10);
	if (fore >= PP_NUM || rear >= PP_NUM) {
		dev_err_ratelimited(cp->dev, "pktproc dirty fore %u rear %u\n", fore, rear);
		return;
	}
	while (rear != fore) {
		rmb();
		d = sp + PP_DESC_BASE + rear * PP_DESC_SIZE;
		addr = readl(d);
		len = readw(d + 16);
		ch = readb(d + 18);
		if (ch != 0xff) {
			if (addr >= SPARE_CP_BASE + PP_DATA_BASE &&
			    addr - SPARE_CP_BASE <= PP_DATA_END - len)
				cp_ps_deliver(cp, ch, sp + (addr - SPARE_CP_BASE), len);
			else
				dev_err_ratelimited(cp->dev, "pktproc %u bad addr %#x len %u\n",
						    rear, addr, len);
		}
		mb();
		rear = (rear + 1) % PP_NUM;
		writel(rear, sp + 0x10);
		if (rear == fore)
			fore = readl(sp + 0x0c) % PP_NUM;
	}
}

/* sbd_pio_rx + check_more: one SIPC5 frame per slot, or one spread over several */
static void cp_rx_ring(struct exynos_cp *cp, unsigned int id)
{
	struct cp_ring *rb = &cp->ring[id][DL];
	void __iomem *ipc = cp_ipc(cp);
	u16 rp = ring_get(cp, rb->rp), wp = ring_get(cp, rb->wp);
	unsigned int len;
	u8 *src;

	if (rp >= rb->len || wp >= rb->len) {
		dev_err_ratelimited(cp->dev, "ring %u DL dirty rp %u wp %u\n",
				    id, rp, wp);
		return;
	}
	while (rp != wp) {
		rmb();
		len = readl(ipc + rb->size_v + rp * 4) & 0xffff;
		src = (u8 __force *)(ipc + readl(ipc + rb->addr_v + rp * 4));
		if (len > rb->size || (u8 __force *)src < (u8 __force *)ipc ||
		    src + len > (u8 __force *)ipc + 0x500000) {
			dev_err_ratelimited(cp->dev, "ring %u slot %u bad len %u\n",
					    id, rp, len);
			goto next;
		}
		if (!rb->total) {
			u8 h[6];

			if (len < 4)
				goto next;
			memcpy_fromio(h, (void __iomem *)src, min(len, 6u));
			rb->total = sipc5_frame_len(h);
			if ((h[0] & SIPC5_START) != SIPC5_START ||
			    rb->total < 4 || rb->total > 0x40000) {
				dev_err_ratelimited(cp->dev, "ring %u bad frame %6ph\n",
						    id, h);
				rb->total = 0;
				goto next;
			}
			rb->rcvd = 0;
			kfree(rb->frm);
			rb->frm = kmalloc(rb->total, GFP_KERNEL);
		}
		if (rb->frm)
			memcpy_fromio(rb->frm + rb->rcvd, (void __iomem *)src,
				      min(len, rb->total - rb->rcvd));
		rb->rcvd += len;
		if (rb->rcvd >= rb->total) {
			if (rb->frm)
				cp_deliver(cp, rb->frm, rb->total);
			else
				cp->rx_dropped++;
			kfree(rb->frm);
			rb->frm = NULL;
			rb->total = rb->rcvd = 0;
		}
next:
		rp = (rp + 1) % rb->len;
		ring_set(cp, rb->rp, rp);
	}
}

static void cp_rx(struct exynos_cp *cp)
{
	unsigned int i;

	if (!READ_ONCE(cp->sbd_up))
		return;
	cp_rx_pktproc(cp);
	for (i = 0; i < CP_NUM_LINKS; i++) {
		if (cp_links[i].zerocopy_dl)
			cp_rx_zc_ring(cp, i);
		else if (cp_links[i].ps)
			cp_rx_ps_ring(cp, i);
		else
			cp_rx_ring(cp, i);
	}
	if (cp->ps_dev && netif_queue_stopped(cp->ps_dev))
		netif_wake_queue(cp->ps_dev);
}

/* sbd_pio_tx */
static int cp_tx(struct exynos_cp *cp, struct cp_iod *iod,
		 const char __user *data, size_t count)
{
	struct cp_ring *rb = &cp->ring[iod->link][UL];
	void __iomem *ipc = cp_ipc(cp);
	unsigned int len = 4 + count;
	u16 rp, wp;
	u8 *frm;
	int ret = count;

	if (len > rb->size)
		return -EMSGSIZE;
	frm = kmalloc(len, GFP_KERNEL);
	if (!frm)
		return -ENOMEM;
	frm[0] = SIPC5_START;			/* IPC_ALIGNED is off */
	frm[1] = iod->ch;
	put_unaligned_le16(len, frm + 2);
	if (copy_from_user(frm + 4, data, count)) {
		kfree(frm);
		return -EFAULT;
	}

	mutex_lock(&cp->tx_lock);
	rp = ring_get(cp, rb->rp);
	wp = ring_get(cp, rb->wp);
	if (rp >= rb->len || wp >= rb->len) {
		ret = -EIO;
	} else if ((wp + 1) % rb->len == rp) {
		ret = -EAGAIN;
	} else {
		memcpy_toio(ipc + readl(ipc + rb->addr_v + wp * 4), frm, len);
		writel(len, ipc + rb->size_v + wp * 4);
		wmb();
		ring_set(cp, rb->wp, (wp + 1) % rb->len);
		wmb();
		cp_send_msg(cp, MSG_INT_VALID | MSG_SEND_DATA);
	}
	mutex_unlock(&cp->tx_lock);
	kfree(frm);
	return ret;
}

/* rmnet0 */

struct cp_ps_priv {
	struct exynos_cp *cp;
};

static netdev_tx_t cp_ps_xmit(struct sk_buff *skb, struct net_device *ndev)
{
	struct exynos_cp *cp = ((struct cp_ps_priv *)netdev_priv(ndev))->cp;
	struct cp_ring *rb = &cp->ring[PS_UL_LINK][UL];
	void __iomem *ipc = cp_ipc(cp);
	unsigned long flags;
	u16 rp, wp;

	if (!READ_ONCE(cp->ipc_up) || skb->len > rb->size || skb_linearize(skb)) {
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}
	spin_lock_irqsave(&cp->ps_tx_lock, flags);
	rp = ring_get(cp, rb->rp);
	wp = ring_get(cp, rb->wp);
	if (rp >= rb->len || wp >= rb->len) {
		spin_unlock_irqrestore(&cp->ps_tx_lock, flags);
		ndev->stats.tx_errors++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}
	if ((wp + 1) % rb->len == rp) {
		netif_stop_queue(ndev);
		spin_unlock_irqrestore(&cp->ps_tx_lock, flags);
		return NETDEV_TX_BUSY;
	}
	memcpy_toio(ipc + readl(ipc + rb->addr_v + wp * 4), skb->data, skb->len);
	writel(skb->len | (READ_ONCE(ps_ul_ch) & 0xff) << 16, ipc + rb->size_v + wp * 4);
	wmb();
	ring_set(cp, rb->wp, (wp + 1) % rb->len);
	wmb();
	cp_send_msg(cp, MSG_INT_VALID | MSG_SEND_DATA);
	spin_unlock_irqrestore(&cp->ps_tx_lock, flags);

	ndev->stats.tx_packets++;
	ndev->stats.tx_bytes += skb->len;
	dev_consume_skb_any(skb);
	return NETDEV_TX_OK;
}

static const struct net_device_ops cp_ps_ops = {
	.ndo_start_xmit	= cp_ps_xmit,
};

static void cp_ps_setup(struct net_device *ndev)
{
	ndev->netdev_ops = &cp_ps_ops;
	ndev->type = ARPHRD_RAWIP;
	ndev->flags = IFF_POINTOPOINT | IFF_NOARP;
	ndev->hard_header_len = 0;
	ndev->addr_len = 0;
	ndev->mtu = PS_MTU;
	ndev->min_mtu = 68;
	ndev->max_mtu = 2048;
	ndev->tx_queue_len = 1000;
	ndev->needs_free_netdev = true;
}

static void cp_handle_msg(struct exynos_cp *cp, u32 msg)
{
	if (!cp->soc->boot_on_ported) {
		dev_info(cp->dev, "CP2AP msg 0x%08x ignored (%s BOOT_ON not ported)\n",
			 msg, cp->soc->name);
		return;
	}
	if (!(msg & MSG_INT_VALID))
		return;
	if (!(msg & MSG_CMD_VALID)) {
		cp_rx(cp);
		return;
	}
	switch (msg & MSG_CMD_FIELD) {
	case CMD_INIT_START:
		WRITE_ONCE(cp->init_start, true);
		if (!cp->sbd_up)
			cp_sbd_init(cp);
		break;
	case CMD_PHONE_START:
		cp_phone_start(cp);
		break;
	case CMD_CRASH_RESET:
	case CMD_CRASH_EXIT:
		dev_err(cp->dev, "CP crashed (cmd 0x%02x), cp_status 0x%08x\n",
			msg & MSG_CMD_FIELD, cmsg_rd(cp, &cp->map.cp2ap_status));
		cp->state = CP_CRASHED;
		WRITE_ONCE(cp->ipc_up, false);
		WRITE_ONCE(cp->sbd_up, false);
		break;
	default:
		dev_info(cp->dev, "unhandled CP cmd 0x%02x\n", msg & MSG_CMD_FIELD);
		break;
	}
}

static irqreturn_t cp_mbox_irq(int irq, void *data)
{
	struct exynos_cp *cp = data;
	u32 stat = readl(cp->mbox + MBOX_INTSR0) & GENMASK(31, 16);

	stat &= ~readl(cp->mbox + MBOX_INTMR0);
	if (!stat)
		return IRQ_NONE;
	writel(stat, cp->mbox + MBOX_INTCR0);

	if (stat & MBOX_RX_INT(cp->map.irq_cp2ap_msg)) {
		u32 msg = cmsg_rd(cp, &cp->map.cp2ap_msg);

		WRITE_ONCE(cp->cp2ap_msg, msg);
		cp->msg_count++;
		dev_dbg(cp->dev, "CP2AP msg 0x%04x\n", msg);
		cp_handle_msg(cp, msg);
	}
	if (stat & MBOX_RX_INT(cp->map.irq_cp2ap_status))
		dev_dbg(cp->dev, "CP2AP status 0x%08x\n",
			cmsg_rd(cp, &cp->map.cp2ap_status));
	if (stat & MBOX_RX_INT(cp->map.irq_cp2ap_wakelock)) {
		bool hold = cmsg_rd(cp, &cp->map.cp2ap_status) &
			    cp->map.sbi_cp2ap_wakelock;

		/* stock shmem_cp2ap_wakelock_handler: a level the CP sets and clears */
		if (hold != cp->cp_wakelock) {
			cp->cp_wakelock = hold;
			if (hold)
				pm_stay_awake(cp->dev);
			else
				pm_relax(cp->dev);
			dev_dbg(cp->dev, "CP wakelock %s\n", hold ? "held" : "released");
		}
	}
	if (stat & MBOX_RX_INT(cp->map.irq_cp2ap_msg) && READ_ONCE(wake_ms))
		pm_wakeup_dev_event(cp->dev, READ_ONCE(wake_ms), false);

	wake_up(&cp->wq);
	return IRQ_HANDLED;
}

/* EL3 */

static unsigned long cp_smc(unsigned long id, unsigned long a1,
			    unsigned long a2, unsigned long a3)
{
	struct arm_smccc_res res;

	if (dry_run) {
		pr_info("exynos-cp dry: SMC id 0x%lx (0x%lx, 0x%lx, 0x%lx)\n",
			id, a1, a2, a3);
		return 0;
	}
	arm_smccc_smc(id, a1, a2, a3, 0, 0, 0, 0, &res);
	return res.a0;
}

static int cp_security_request(struct exynos_cp *cp, struct modem_sec_req *req)
{
	unsigned long mode = req->mode, p2, p3 = req->param3, ret;
	int tries = 0;

	/* shm_get_security_param2/3 of the stock shm_ipc.c */
	switch (req->mode) {
	case 0:			/* normal boot: BOOT size, MAIN size */
	case 1:			/* dump */
		p2 = req->param2;
		mode |= cp->phys;
		break;
	case 2:			/* re-init: opens the carve-out to the AP */
		p2 = 0;
		p3 = 0;
		break;
	case 7:			/* manual: TOC at base + offset, its size */
		p2 = cp->phys + req->param2;
		break;
	default:
		return -EINVAL;
	}

	/* 9820 only: stock link_device_shmem.c:2575-2586 inits the CP here */
	if (!cp_powered(cp)) {
		int err = cp_pmu_init(cp);

		if (err)
			return err;
	}
	cp_smc(cp->soc->smc_id_sss_clk, SSS_CLK_ENABLE, 0, 0);

	dev_info(cp->dev, "security request mode 0x%lx, 0x%lx, 0x%lx\n",
		 mode, p2, p3);
	ret = cp_smc(cp->soc->smc_id_cp, mode, p2, p3);
	while (ret == CP_CHECK_SIGN_NOT_FINISH && tries++ < CP_SEC_MAX_TRY)
		ret = cp_smc(cp->soc->smc_id_cp, CP_SEC_MODE_CHECK_CONTINUE, 0, 0);

	cp_smc(cp->soc->smc_id_sss_clk, SSS_CLK_DISABLE, 0, 0);
	dev_info(cp->dev, "security request -> 0x%lx\n", ret);

	/* a cold CP answers re-init with CP_NOT_WORKING; cbd carries on */
	if (ret && !(req->mode == 2 && ret == CP_NOT_WORKING))
		return -EIO;
	if (req->mode == 2)
		cp->mem_ok = true;
	return 0;
}

/*
 * s5e9925 security request: the stock shmem_security_request
 * (ref/.../cpif/link_device.c:2819-2934; CONFIG_CP_SECURE_BOOT, CONFIG_CP_PKTPROC,
 * CONFIG_EXYNOS_CPIF_IOMMU) in its order, and nothing else:
 *   SSS_CLK_ENABLE (SMC_ID_CLK 0x82001011, 0)                       :2883
 *   SMC_ID 0x82000700 (mode [| CP base], param2, param3)            :2889
 *   while 0x100 (CP_CHECK_SIGN_NOT_FINISH): SMC_ID (8, 0, 0)         :2891-2894
 *   SSS_CLK_DISABLE (SMC_ID_CLK, 1)                                 :2896
 *   re-init with use_dedicated_baaw:                                :2900-2932
 *     SSS_CLK_ENABLE; SMC_ID (CP_BOOT_EXT_BAAW 11, pktproc cp_base,
 *     SYSMMU_BAAW_SIZE 0x8000000); SSS_CLK_DISABLE
 * NO PMU access and no CP_CTRL_S SMC: stock powers the CP later, in MODEM_ON
 * (power_on_cp). The previous driver ran cp_pmu_init() here first, i.e. the
 * CP_CTRL_S READ_CTRL SMC before any security SMC; that is the call EL3
 * refused with 0x23 on r0s (2026-12-28).
 * Params: shm_get_security_param2/3 (link_device.c:2753-2808). Mode 0 ORs the
 * CP base in when stock's mem_map_on_cp flag is set (:2884-2885; DT
 * use_mem_map_on_cp = 1); dump mode (1) is not ported (stock passes the IPC
 * base as param3 and no CP base) and is refused.
 * Stock returns the BAAW result for re-init (it overwrites err); we also
 * check the re-init result itself (stock only logs it).
 */
static int cp_security_request_9925(struct exynos_cp *cp,
				    struct modem_sec_req *req)
{
	unsigned long mode = req->mode, p2, p3, ret, baaw = 0;
	int tries = 0;

	switch (req->mode) {
	case 0:			/* CP_BOOT_MODE_NORMAL: BOOT size, MAIN size */
		p2 = req->param2;
		p3 = req->param3;
		mode |= cp->phys;
		break;
	case 2:			/* CP_BOOT_RE_INIT */
		p2 = 0;
		p3 = 0;
		break;
	case 7:			/* CP_BOOT_MODE_MANUAL: CP base + offset, size */
		p2 = cp->phys + req->param2;
		p3 = req->param3;
		break;
	default:
		dev_err(cp->dev, "security request mode %u not ported on %s\n",
			req->mode, cp->soc->name);
		return -EINVAL;
	}

	cp_smc(cp->soc->smc_id_sss_clk, SSS_CLK_ENABLE, 0, 0);
	dev_info(cp->dev, "security request mode 0x%lx, 0x%lx, 0x%lx\n",
		 mode, p2, p3);
	ret = cp_smc(cp->soc->smc_id_cp, mode, p2, p3);
	while (ret == CP_CHECK_SIGN_NOT_FINISH && tries < CP_SEC_MAX_TRY) {
		tries++;
		ret = cp_smc(cp->soc->smc_id_cp, CP_SEC_MODE_CHECK_CONTINUE, 0, 0);
	}
	cp_smc(cp->soc->smc_id_sss_clk, SSS_CLK_DISABLE, 0, 0);
	dev_info(cp->dev, "security request -> 0x%lx (%d continue)\n", ret, tries);

	if (req->mode == 2 && cp->pp.use_dedicated_baaw) {
		cp_smc(cp->soc->smc_id_sss_clk, SSS_CLK_ENABLE, 0, 0);
		baaw = cp_smc(cp->soc->smc_id_cp, CP_BOOT_EXT_BAAW,
			      (unsigned long)cp->pp.cp_base, CP_SYSMMU_BAAW_SIZE);
		cp_smc(cp->soc->smc_id_sss_clk, SSS_CLK_DISABLE, 0, 0);
		dev_info(cp->dev, "CP_BOOT_EXT_BAAW base 0x%llx -> 0x%lx\n",
			 cp->pp.cp_base, baaw);
	}

	if (req->mode != 2)
		return ret ? -EIO : 0;
	/* a cold CP may answer re-init with CP_NOT_WORKING (9820 observation) */
	if ((ret && ret != CP_NOT_WORKING) || baaw)
		return -EIO;
	cp->mem_ok = true;
	return 0;
}

/* boot steps */

/*
 * s5e9925 MODEM_ON: stock power_on_cp (modem_ctrl_s5000ap.c:341-358). With the
 * CP off: cal_cp_disable_dump_pc_no_pg (CP_OUT bit16 = 0, a plain write,
 * pmucal_cp_s5e9925.h:49-51), then cal_cp_init (:2-7: CP_CTRL_S bit3,
 * CP_CONFIGURATION bit0, wait CP_STATUS bit0, wait CP_IN bit4). Nothing in
 * the IPC region: stock does the control words and AP2CP_CFG in BOOT_ON
 * (start_normal_boot). Stock ignores a cal_cp_init failure and returns 0;
 * we return it, so cbd stops before anything else runs.
 */
static int cp_power_on_9925(struct exynos_cp *cp)
{
	cp->state = CP_OFFLINE;
	if (cp_powered(cp)) {
		dev_info(cp->dev, "MODEM_ON: CP already powered, nothing to do\n");
		return 0;
	}
	cp_pmu_dump_pc_no_pg(cp, false);
	return cp_pmu_init(cp);
}

/*
 * s5e9925 MODEM_OFF: stock power_off_cp (modem_ctrl_s5000ap.c:361-374):
 * AP2CP wakeup doorbell, 5-10 ms, cal_cp_disable_dump_pc_no_pg,
 * cal_cp_reset_assert (V_PWREN bits 14/15/16, CP_INT_EN bits 3/5 clear,
 * CP_CONFIGURATION bit0 = 0, wait CP_STATUS bit0 = 0). Leaves the CP OFF.
 * Skipped when the CP is off and no power is requested (stock does not check).
 */
static int cp_power_off_9925(struct exynos_cp *cp)
{
	int ret;

	cp->state = CP_OFFLINE;
	cp->mem_ok = false;
	WRITE_ONCE(cp->sbd_up, false);
	WRITE_ONCE(cp->ipc_up, false);
	cp->init_end = false;
	/* also when STATUS never rose after CONFIGURATION bit0 was set */
	if (!cp_powered(cp) && !cp_pwr_requested(cp)) {
		dev_info(cp->dev, "MODEM_OFF: CP already off\n");
		return 0;
	}
	mbox_ring(cp, cp->map.int_ap2cp_wakeup);
	usleep_range(5000, 10000);
	cp_pmu_dump_pc_no_pg(cp, false);
	ret = cp_pmu_reset_assert(cp);
	dev_info(cp->dev, "MODEM_OFF: reset_assert %d, PMU says %s\n", ret,
		 cp_powered(cp) ? "ON" : "off");
	return ret;
}

static int cp_reset(struct exynos_cp *cp)
{
	int ret = 0;

	cp->state = CP_OFFLINE;
	cp->mem_ok = false;
	WRITE_ONCE(cp->sbd_up, false);
	WRITE_ONCE(cp->ipc_up, false);
	cp->init_end = false;
	if (cp_powered(cp)) {
		mbox_ring(cp, cp->map.int_ap2cp_wakeup);
		usleep_range(5000, 10000);
		/* 2200 stock power_reset_cp disables it (modem_ctrl_s5000ap.c:467) */
		cp_pmu_dump_pc_no_pg(cp, !cp->soc->s5e9925_order);
		ret = cp_pmu_reset_assert(cp);
		usleep_range(5000, 10000);
		ret = ret ?: cp_pmu_reset_release(cp);
		mbox_sw_reset(cp);
	}
	return ret;
}

static int cp_on(struct exynos_cp *cp)
{
	int i;

	/*
	 * Clear the control words before boot. Stock init_control_messages()
	 * (ref/.../cpif/modem_ctrl_s5000ap.c:274-280) zeroes only the named
	 * messages via set_ctrl_msg (ap2cp/cp2ap united_status and msg); on the
	 * 2200 those are DRAM_V2 shmem words, and cp_mbox_reset (mcu_ipc.c:354)
	 * does NOT touch the shared registers at all. So on the 2200 clear just
	 * those four - never loop past num_shared_reg (10) into unmapped mailbox
	 * space. The 9820 keeps the full ISSR clear it was validated with.
	 */
	if (cp->soc->map_from_dt) {
		cmsg_wr(cp, &cp->map.ap2cp_status, 0);
		cmsg_wr(cp, &cp->map.cp2ap_status, 0);
		cmsg_wr(cp, &cp->map.ap2cp_msg, 0);
		cmsg_wr(cp, &cp->map.cp2ap_msg, 0);
	} else {
		for (i = 0; i < MBOX_NUM_ISSR; i++)
			mbox_set(cp, i, 0);
	}

	/*
	 * Identity in the AP->CP status word. 2200 (map_from_dt): sys_rev/ds_det
	 * from the params (this board's cpif node has no hw_rev/ds_det GPIOs, so
	 * stock resolves the same: sys_rev 0, ds_det 2) and NO device_type
	 * (sbi_device_type is 0 on 2200). 9820: the S10e constants.
	 */
	if (cp->soc->map_from_dt)
		cmsg_wr(cp, &cp->map.ap2cp_status,
			cp_field_prep(cp->map.sbi_ds_det, ds_det) |
			cp_field_prep(cp->map.sbi_sys_rev, sys_rev) |
			cp->map.sbi_pda_active);
	else
		cmsg_wr(cp, &cp->map.ap2cp_status,
			cp_field_prep(cp->map.sbi_ds_det, S10E_DS_DET) |
			cp_field_prep(cp->map.sbi_sys_rev, S10E_HW_REV) |
			cp_field_prep(cp->map.sbi_device_type, S10E_DEVICE_TYPE) |
			cp->map.sbi_pda_active);
	dev_info(cp->dev, "ap_status 0x%08x\n", cmsg_rd(cp, &cp->map.ap2cp_status));

	if (dry_run) {
		dev_info(cp->dev, "dry: AP2CP_CFG W = 1\n");
		return 0;
	}
	writel(1, cp->ap2cp_cfg);
	if (readl(cp->ap2cp_cfg) != 1) {
		dev_err(cp->dev, "AP2CP_CFG did not take\n");
		return -EIO;
	}
	return 0;
}

static int cp_boot_on(struct exynos_cp *cp)
{
	int cnt = 100;

	cp->state = CP_BOOTING;
	if (dry_run) {
		dev_info(cp->dev, "dry: skip wait for CP status (BOOT_ON)\n");
		return 0;
	}
	while (!cp_status_field(cp)) {
		if (!--cnt) {
			dev_err(cp->dev, "CP status never came up\n");
			return -ETIMEDOUT;
		}
		usleep_range(10000, 20000);
	}
	dev_info(cp->dev, "cp_status %u\n", cp_status_field(cp));
	return 0;
}

/*
 * IPC region: 9820 carve-out + 0x0b200000; 2200 cp_rmem1 + 0 (stock cp_shmem
 * regions/ipc, exynos-cp-soc.h). Probe fails on the 2200 without cp_rmem1.
 */
static void __iomem *cp_ipc(struct exynos_cp *cp)
{
	if (cp->soc->ipc_in_rmem1)
		return (void __iomem *)(cp->spare + cp->soc->ipc_offset);
	return (void __iomem *)(cp->base + cp->soc->ipc_offset);
}

/* shmem_start_download + s5000ap_modem_boot_confirm */
static int cp_dl_start(struct exynos_cp *cp)
{
	void __iomem *ipc = cp_ipc(cp);
	u32 st;

	if (cp->state != CP_BOOTING)
		return -EPERM;
	if (dry_run) {
		dev_info(cp->dev, "dry: shmem W ipc raw tx/rx head+tail = 0, IPC_ACCESS = 0\n");
		dev_info(cp->dev, "dry: shmem W IPC_MAGIC = 0x%08x (BOOT)\n",
			 MEM_BOOT_MAGIC);
	} else {
		writel(0, ipc + IPC_RAW_TX_HEAD);
		writel(0, ipc + IPC_RAW_TX_TAIL);
		writel(0, ipc + IPC_RAW_RX_HEAD);
		writel(0, ipc + IPC_RAW_RX_TAIL);
		writel(0, ipc + IPC_ACCESS);
		writel(MEM_BOOT_MAGIC, ipc + IPC_MAGIC);
		wmb();
		if (readl(ipc + IPC_MAGIC) != MEM_BOOT_MAGIC) {
			dev_err(cp->dev, "BOOT magic did not stick\n");
			return -EFAULT;
		}
	}
	WRITE_ONCE(cp->init_start, false);

	st = cmsg_rd(cp, &cp->map.ap2cp_status) & ~cp->map.sbi_ap_status;
	cmsg_wr(cp, &cp->map.ap2cp_status,
		 st | cp_field_prep(cp->map.sbi_ap_status, 1));
	dev_info(cp->dev, "dl start, ap_status 0x%08x\n",
		 cmsg_rd(cp, &cp->map.ap2cp_status));
	return 0;
}

/* s5000ap_boot_off: wait until the CP is up (CP_START after INIT_START) */
static int cp_boot_off(struct exynos_cp *cp)
{
	cp_pmu_dump_pc_no_pg(cp, false);
	if (dry_run) {
		dev_info(cp->dev, "dry: skip wait for CP_START (ipc_up)\n");
		return 0;
	}
	if (!wait_event_timeout(cp->wq, READ_ONCE(cp->ipc_up),
				msecs_to_jiffies(15000))) {
		dev_err(cp->dev, "CP not up: init_start %d sbd %d msg 0x%04x cp_status 0x%08x\n",
			READ_ONCE(cp->init_start), READ_ONCE(cp->sbd_up),
			READ_ONCE(cp->cp2ap_msg), cmsg_rd(cp, &cp->map.cp2ap_status));
		return -ETIMEDOUT;
	}
	dev_info(cp->dev, "CP up, cp_status 0x%08x\n",
		 cmsg_rd(cp, &cp->map.cp2ap_status));
	return 0;
}

static int cp_xmit_boot(struct exynos_cp *cp, void __user *arg)
{
	struct modem_firmware mf;

	if (copy_from_user(&mf, arg, sizeof(mf)))
		return -EFAULT;
	if (!cp->mem_ok)
		return -EPERM;
	/* the stock check, including the overflow fix */
	if (mf.size > cp->size || mf.len > cp->size ||
	    mf.m_offset > cp->size - mf.len)
		return -EINVAL;
	if (dry_run) {
		dev_info(cp->dev, "dry: carve-out W +0x%x, %u bytes (boot image)\n",
			 mf.m_offset, mf.len);
		return 0;
	}
	if (copy_from_user(cp->base + mf.m_offset,
			   u64_to_user_ptr(mf.binary), mf.len))
		return -EFAULT;
	return 0;
}

static long cp_boot_ioctl(struct file *file, unsigned int cmd,
			  unsigned long arg)
{
	struct exynos_cp *cp = container_of(file->private_data,
					    struct exynos_cp, boot);
	struct modem_sec_req req;
	int ret;

	mutex_lock(&cp->lock);
	switch (cmd) {
	case IOCTL_MODEM_RESET:
		ret = cp_reset(cp);
		break;
	case IOCTL_SECURITY_REQ:
		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			ret = -EFAULT;
		else if (cp->soc->s5e9925_order)
			ret = cp_security_request_9925(cp, &req);
		else
			ret = cp_security_request(cp, &req);
		break;
	case IOCTL_MODEM_XMIT_BOOT:
		ret = cp_xmit_boot(cp, (void __user *)arg);
		break;
	case IOCTL_MODEM_ON:
		ret = cp->soc->s5e9925_order ? cp_power_on_9925(cp) : cp_on(cp);
		break;
	case IOCTL_MODEM_OFF:
		ret = cp->soc->s5e9925_order ? cp_power_off_9925(cp) : -ENOTTY;
		break;
	case IOCTL_MODEM_BOOT_ON:
	case IOCTL_MODEM_DL_START:
	case IOCTL_MODEM_BOOT_OFF:
		if (!cp->soc->boot_on_ported) {
			/*
			 * s5e9925 BOOT_ON is stock start_normal_boot
			 * (modem_ctrl_s5000ap.c:537-617) over the r0s IPC layout
			 * (cmsg at +0xc0, info-region offset words, legacy rings
			 * at +0x10/+0x20, BOOT magic before AP2CP_CFG); not
			 * ported yet, so nothing is written to the IPC region.
			 */
			dev_err(cp->dev, "ioctl 0x%x: BOOT_ON path not ported on %s\n",
				cmd, cp->soc->name);
			ret = -EOPNOTSUPP;
			break;
		}
		if (cmd == IOCTL_MODEM_BOOT_ON) {
			ret = cp_boot_on(cp);
			break;
		}
		if (cmd == IOCTL_MODEM_DL_START) {
			ret = cp_dl_start(cp);
			break;
		}
		mutex_unlock(&cp->lock);
		return cp_boot_off(cp);
	case IOCTL_MODEM_STATUS:
		ret = cp->state;
		break;
	default:
		ret = -ENOTTY;
		break;
	}
	mutex_unlock(&cp->lock);
	return ret;
}

/*
 * The boot handshake (std_udl_req_resp): cbd writes and reads 4-byte words
 * on umts_boot0. They travel SIPC5-framed through the legacy raw queues;
 * the CP bootloader polls the TX head, so no doorbell (xmit_udl rings none).
 */
static ssize_t cp_boot_write(struct file *file, const char __user *data,
			     size_t count, loff_t *ppos)
{
	struct exynos_cp *cp = container_of(file->private_data,
					    struct exynos_cp, boot);
	void __iomem *ipc = cp_ipc(cp);
	u8 frm[4 + 64];
	unsigned int len, in, out, i;

	if (cp->state != CP_BOOTING)
		return -EPERM;
	if (!count || count > sizeof(frm) - 4)
		return -EINVAL;
	len = 4 + count;
	frm[0] = SIPC5_START | SIPC5_PADDING;
	frm[1] = cp->boot_ch;		/* DT iodevs umts_boot0, else SIPC5_CH_BOOT0 */
	frm[2] = len & 0xff;
	frm[3] = len >> 8;
	if (copy_from_user(frm + 4, data, count))
		return -EFAULT;

	in = readl(ipc + IPC_RAW_TX_HEAD);
	out = readl(ipc + IPC_RAW_TX_TAIL);
	if (in >= IPC_RAW_TX_SIZE || out >= IPC_RAW_TX_SIZE)
		return -EIO;
	if ((out - in - 1 + IPC_RAW_TX_SIZE) % IPC_RAW_TX_SIZE < ALIGN(len, 4))
		return -ENOSPC;
	for (i = 0; i < ALIGN(len, 4); i++)
		writeb(i < len ? frm[i] : 0,
		       ipc + IPC_RAW_TX_BUFF + (in + i) % IPC_RAW_TX_SIZE);
	wmb();
	writel((in + ALIGN(len, 4)) % IPC_RAW_TX_SIZE, ipc + IPC_RAW_TX_HEAD);
	dev_info(cp->dev, "boot tx %*ph\n", len, frm);
	return count;
}

static ssize_t cp_boot_read(struct file *file, char __user *data,
			    size_t count, loff_t *ppos)
{
	struct exynos_cp *cp = container_of(file->private_data,
					    struct exynos_cp, boot);
	void __iomem *ipc = cp_ipc(cp);
	unsigned int in, out, len, hdr, i, tries = 0;
	u8 frm[4 + 64];

	if (cp->state != CP_BOOTING)
		return -EPERM;
	for (;;) {
		in = readl(ipc + IPC_RAW_RX_HEAD);
		out = readl(ipc + IPC_RAW_RX_TAIL);
		if (in != out)
			break;
		if (++tries > 10000) {		/* ~5 s */
			dev_err(cp->dev, "boot rx timeout, tx %x/%x\n",
				readl(ipc + IPC_RAW_TX_HEAD),
				readl(ipc + IPC_RAW_TX_TAIL));
			return -ETIMEDOUT;
		}
		if (signal_pending(current))
			return -ERESTARTSYS;
		usleep_range(400, 600);
	}
	rmb();
	if (in >= IPC_RAW_RX_SIZE || out >= IPC_RAW_RX_SIZE)
		return -EIO;
	for (i = 0; i < 4; i++)
		frm[i] = readb(ipc + IPC_RAW_RX_BUFF + (out + i) % IPC_RAW_RX_SIZE);
	len = frm[2] | frm[3] << 8;
	hdr = 4 + ((frm[0] & SIPC5_EXT_LEN) ? 2 : (frm[0] & SIPC5_CTL) ? 1 : 0);
	if ((frm[0] & SIPC5_START) != SIPC5_START || len < hdr ||
	    len > sizeof(frm)) {
		dev_err(cp->dev, "boot rx bad frame %*ph (%x/%x)\n", 4, frm,
			in, out);
		writel(in, ipc + IPC_RAW_RX_TAIL);
		return -EIO;
	}
	for (i = 4; i < len; i++)
		frm[i] = readb(ipc + IPC_RAW_RX_BUFF + (out + i) % IPC_RAW_RX_SIZE);
	if (frm[0] & SIPC5_PADDING)
		len = ALIGN(len, 4);
	writel((out + len) % IPC_RAW_RX_SIZE, ipc + IPC_RAW_RX_TAIL);
	dev_info(cp->dev, "boot rx %*ph\n", frm[2] | frm[3] << 8, frm);

	len = (frm[2] | frm[3] << 8) - hdr;
	len = min_t(size_t, len, count);
	if (copy_to_user(data, frm + hdr, len))
		return -EFAULT;
	return len;
}


/* umts_ipc0 / umts_rfs0 */

static int cp_iod_open(struct inode *inode, struct file *file)
{
	struct cp_iod *iod = container_of(file->private_data, struct cp_iod,
					  misc);
	struct exynos_cp *cp = iod->cp;

	if (atomic_inc_return(&iod->opened) == 1)
		skb_queue_purge(&iod->rxq);
	file->private_data = iod;
	mutex_lock(&cp->lock);
	if (!cp->init_end)
		cp_try_init_end(cp);
	mutex_unlock(&cp->lock);
	return 0;
}

static int cp_iod_release(struct inode *inode, struct file *file)
{
	struct cp_iod *iod = file->private_data;

	if (atomic_dec_and_test(&iod->opened))
		skb_queue_purge(&iod->rxq);
	return 0;
}

static ssize_t cp_iod_read(struct file *file, char __user *data, size_t count,
			   loff_t *ppos)
{
	struct cp_iod *iod = file->private_data;
	struct exynos_cp *cp = iod->cp;
	struct sk_buff *skb;
	size_t len;
	int ret;

	for (;;) {
		skb = skb_dequeue(&iod->rxq);
		if (skb)
			break;
		if (cp->state == CP_CRASHED)
			return -EIO;
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(iod->wq,
					       !skb_queue_empty(&iod->rxq) ||
					       cp->state == CP_CRASHED);
		if (ret)
			return ret;
	}
	len = min_t(size_t, skb->len, count);
	if (len < skb->len)
		dev_warn_ratelimited(cp->dev, "ch %u: read %zu of %u bytes\n",
				     iod->ch, count, skb->len);
	ret = copy_to_user(data, skb->data, len) ? -EFAULT : len;
	kfree_skb(skb);
	return ret;
}

static ssize_t cp_iod_write(struct file *file, const char __user *data,
			    size_t count, loff_t *ppos)
{
	struct cp_iod *iod = file->private_data;
	struct exynos_cp *cp = iod->cp;

	if (!READ_ONCE(cp->ipc_up) || cp->state != CP_ONLINE)
		return -EPERM;
	if (!count)
		return 0;
	return cp_tx(cp, iod, data, count);
}

static __poll_t cp_iod_poll(struct file *file, poll_table *wait)
{
	struct cp_iod *iod = file->private_data;
	struct exynos_cp *cp = iod->cp;
	__poll_t mask = 0;

	poll_wait(file, &iod->wq, wait);
	if (!skb_queue_empty(&iod->rxq))
		mask |= EPOLLIN | EPOLLRDNORM;
	if (cp->state == CP_ONLINE)
		mask |= EPOLLOUT | EPOLLWRNORM;
	if (cp->state == CP_CRASHED)
		mask |= EPOLLHUP | EPOLLERR;
	return mask;
}

static const struct file_operations cp_iod_fops = {
	.owner		= THIS_MODULE,
	.open		= cp_iod_open,
	.release	= cp_iod_release,
	.read		= cp_iod_read,
	.write		= cp_iod_write,
	.poll		= cp_iod_poll,
	.llseek		= noop_llseek,
};


/* WWAN AT port, bridged to userspace */

static int cp_at_start(struct wwan_port *port)
{
	return 0;
}

static void cp_at_stop(struct wwan_port *port)
{
}

static int cp_at_tx(struct wwan_port *port, struct sk_buff *skb)
{
	struct exynos_cp *cp = wwan_port_get_drvdata(port);

	if (!atomic_read(&cp->at_bridge_open) || skb_queue_len(&cp->at_txq) > 256) {
		/* nobody translates: answer like a dead modem would, not at all */
		consume_skb(skb);
		return 0;
	}
	skb_queue_tail(&cp->at_txq, skb);
	wake_up_interruptible(&cp->at_wq);
	return 0;
}

static const struct wwan_port_ops cp_at_ops = {
	.start	= cp_at_start,
	.stop	= cp_at_stop,
	.tx	= cp_at_tx,
};

static int cp_atb_open(struct inode *inode, struct file *file)
{
	struct exynos_cp *cp = container_of(file->private_data,
					    struct exynos_cp, at_bridge);

	struct wwan_port *port;

	if (atomic_cmpxchg(&cp->at_bridge_open, 0, 1))
		return -EBUSY;
	skb_queue_purge(&cp->at_txq);
	/*
	 * The port only exists while a translator listens: ModemManager
	 * probes a new port at once and gives up on one that stays silent.
	 */
	port = wwan_create_port(cp->dev, WWAN_PORT_AT, &cp_at_ops, NULL, cp);
	if (IS_ERR(port)) {
		atomic_set(&cp->at_bridge_open, 0);
		return PTR_ERR(port);
	}
	WRITE_ONCE(cp->at_port, port);
	file->private_data = cp;
	return 0;
}

static int cp_atb_release(struct inode *inode, struct file *file)
{
	struct exynos_cp *cp = file->private_data;

	wwan_remove_port(cp->at_port);
	WRITE_ONCE(cp->at_port, NULL);
	atomic_set(&cp->at_bridge_open, 0);
	skb_queue_purge(&cp->at_txq);
	return 0;
}

static ssize_t cp_atb_read(struct file *file, char __user *data, size_t count,
			   loff_t *ppos)
{
	struct exynos_cp *cp = file->private_data;
	struct sk_buff *skb;
	size_t len;

	for (;;) {
		skb = skb_dequeue(&cp->at_txq);
		if (skb)
			break;
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		if (wait_event_interruptible(cp->at_wq,
					     !skb_queue_empty(&cp->at_txq)))
			return -ERESTARTSYS;
	}
	len = min_t(size_t, skb->len, count);
	if (copy_to_user(data, skb->data, len)) {
		skb_queue_head(&cp->at_txq, skb);
		return -EFAULT;
	}
	if (len < skb->len) {
		skb_pull(skb, len);
		skb_queue_head(&cp->at_txq, skb);
	} else {
		consume_skb(skb);
	}
	return len;
}

static ssize_t cp_atb_write(struct file *file, const char __user *data,
			    size_t count, loff_t *ppos)
{
	struct exynos_cp *cp = file->private_data;
	struct sk_buff *skb;

	if (!count)
		return 0;
	count = min_t(size_t, count, 4096);
	skb = alloc_skb(count, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;
	if (copy_from_user(skb_put(skb, count), data, count)) {
		kfree_skb(skb);
		return -EFAULT;
	}
	wwan_port_rx(cp->at_port, skb);
	return count;
}

static __poll_t cp_atb_poll(struct file *file, poll_table *wait)
{
	struct exynos_cp *cp = file->private_data;
	__poll_t mask = EPOLLOUT | EPOLLWRNORM;

	poll_wait(file, &cp->at_wq, wait);
	if (!skb_queue_empty(&cp->at_txq))
		mask |= EPOLLIN | EPOLLRDNORM;
	return mask;
}

static const struct file_operations cp_atb_fops = {
	.owner		= THIS_MODULE,
	.open		= cp_atb_open,
	.release	= cp_atb_release,
	.read		= cp_atb_read,
	.write		= cp_atb_write,
	.poll		= cp_atb_poll,
	.llseek		= noop_llseek,
};

static const struct file_operations cp_boot_fops = {
	.owner		= THIS_MODULE,
	.unlocked_ioctl	= cp_boot_ioctl,
	.read		= cp_boot_read,
	.write		= cp_boot_write,
};

/* debugfs-free status for bring-up */
static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct exynos_cp *cp = dev_get_drvdata(dev);

	return sysfs_emit(buf,
			  "soc %s state %d pmu %d mem_ok %d ap_status 0x%08x cp_status 0x%08x msg 0x%04x count %lu sbd %d ipc %d init_end %d rx %lu dropped %lu\n",
			  cp->soc->name, cp->state, cp_powered(cp), cp->mem_ok,
			  cmsg_rd(cp, &cp->map.ap2cp_status),
			  cmsg_rd(cp, &cp->map.cp2ap_status),
			  READ_ONCE(cp->cp2ap_msg), cp->msg_count,
			  cp->sbd_up, cp->ipc_up, cp->init_end,
			  cp->rx_frames, cp->rx_dropped);
}
static DEVICE_ATTR_RO(status);

static struct attribute *cp_attrs[] = {
	&dev_attr_status.attr,
	NULL
};
ATTRIBUTE_GROUPS(cp);

/*
 * Fill the mailbox map. Defaults are the 9820 constants (so the 9820 path is
 * behaviour-identical); when soc->map_from_dt the DT properties of
 * exynos2200-r0s-cp.dtsi override each one that is present. The dtsi shipped in
 * this tree is explicitly a trimmed transcription ("full sbi_* set in capture"),
 * so a property that is absent keeps the 9820 default rather than failing probe.
 */
/*
 * A DT "flag" the stock cpif DT writes as a property with a u32 value (e.g.
 * pktproc_dl_support = <0x1>), not as an empty boolean. of_property_read_bool()
 * warns on a property that carries a value ("Read of boolean property ... with
 * a value"), so read the value when present and fall back to mere presence for
 * an empty boolean. Returns false when the property is absent.
 */
static bool cp_dt_flag(struct device_node *np, const char *name)
{
	u32 v;

	if (!of_property_present(np, name))
		return false;
	if (of_property_read_u32(np, name, &v))	/* present but empty: a bool */
		return true;
	return v != 0;
}

static u32 cp_dt_sbi_mask(struct device_node *np, const char *pos_name,
			  const char *mask_name, u32 dflt)
{
	u32 pos, width;

	if (of_property_read_u32(np, pos_name, &pos))
		return dflt;
	if (of_property_read_u32(np, mask_name, &width))
		width = 1;		/* single-bit field: pos only */
	return width << pos;
}

static void cp_init_map(struct exynos_cp *cp, struct device_node *np)
{
	struct cp_map *m = &cp->map;
	u32 cell[2];

	/*
	 * 9820 defaults (also the fallback for any property missing from DT):
	 * the control messages are MAILBOX_SR boxes, cmsg_off unused.
	 */
	m->ap2cp_msg = (struct cp_cmsg){ CMSG_MAILBOX_SR, MBX_AP2CP_MSG };
	m->cp2ap_msg = (struct cp_cmsg){ CMSG_MAILBOX_SR, MBX_CP2AP_MSG };
	m->ap2cp_status = (struct cp_cmsg){ CMSG_MAILBOX_SR, MBX_AP2CP_STATUS };
	m->cp2ap_status = (struct cp_cmsg){ CMSG_MAILBOX_SR, MBX_CP2AP_STATUS };
	m->kerneltime_sec = (struct cp_cmsg){ CMSG_MAILBOX_SR, MBX_AP2CP_KERNELTIME };
	m->kerneltime_usec = (struct cp_cmsg){ CMSG_MAILBOX_SR, MBX_AP2CP_KERNELTIME };
	m->cmsg_off = 0;
	m->kerneltime_split = false;
	m->int_ap2cp_msg = INT_AP2CP_MSG;
	m->int_ap2cp_wakeup = INT_AP2CP_WAKEUP;
	m->int_ap2cp_status = INT_AP2CP_STATUS;
	m->int_ap2cp_active = INT_AP2CP_ACTIVE;
	m->irq_cp2ap_msg = IRQ_CP2AP_MSG;
	m->irq_cp2ap_status = IRQ_CP2AP_STATUS;
	m->irq_cp2ap_wakelock = IRQ_CP2AP_WAKELOCK;
	m->sbi_cp_status = SBI_CP_STATUS;
	m->sbi_cp2ap_wakelock = SBI_CP2AP_WAKELOCK;
	m->sbi_ap_status = SBI_AP_STATUS;
	m->sbi_pda_active = SBI_PDA_ACTIVE;
	m->sbi_sys_rev = SBI_SYS_REV;
	m->sbi_ds_det = SBI_DS_DET;
	m->sbi_device_type = SBI_DEVICE_TYPE;
	m->sbi_kerneltime_sec = SBI_KERNELTIME_SEC;
	m->sbi_kerneltime_usec = SBI_KERNELTIME_USEC;
	m->ipc_version = CP_IPC_VERSION_SIPC5;

	if (!cp->soc->map_from_dt || !np)
		return;

	/*
	 * Doorbell bit indices: single-u32 DT props, 1:1 with the model.
	 * (exynos2200-r0s-cp.dtsi: mif,int_* / mif,irq_*)
	 */
	of_property_read_u32(np, "mif,int_ap2cp_msg", &m->int_ap2cp_msg);
	of_property_read_u32(np, "mif,int_ap2cp_wakeup", &m->int_ap2cp_wakeup);
	of_property_read_u32(np, "mif,int_ap2cp_status", &m->int_ap2cp_status);
	of_property_read_u32(np, "mif,int_ap2cp_active", &m->int_ap2cp_active);
	of_property_read_u32(np, "mif,irq_cp2ap_msg", &m->irq_cp2ap_msg);
	of_property_read_u32(np, "mif,irq_cp2ap_status", &m->irq_cp2ap_status);
	of_property_read_u32(np, "mif,irq_cp2ap_wakelock", &m->irq_cp2ap_wakelock);
	of_property_read_u32(np, "mif,ipc_version", &m->ipc_version);

	/*
	 * Control messages come from the DT as <type loc> (stock
	 * construct_ctrl_msg). On r0s type is DRAM_V2 (3) and loc is the BYTE
	 * OFFSET inside the cmsg region (cmsg_base = ipc + cmsg_offset): the DT
	 * has ap2cp_msg=<3 0x0> cp2ap_msg=<3 0x4> ap2cp_united_status=<3 0x8>
	 * cp2ap_united_status=<3 0xc> ap2cp_kerneltime_sec=<3 0x38>
	 * ap2cp_kerneltime_usec=<3 0x3c>, and cmsg_offset=0xc0. The second cell
	 * is used directly (NOT /4): for MAILBOX_SR it would be the ISSR box, for
	 * DRAM_* it is the byte offset.
	 */
	of_property_read_u32(np, "cmsg_offset", &m->cmsg_off);
	if (!of_property_read_u32_array(np, "ap2cp_msg", cell, 2))
		m->ap2cp_msg = (struct cp_cmsg){ cell[0], cell[1] };
	if (!of_property_read_u32_array(np, "cp2ap_msg", cell, 2))
		m->cp2ap_msg = (struct cp_cmsg){ cell[0], cell[1] };
	if (!of_property_read_u32_array(np, "ap2cp_united_status", cell, 2))
		m->ap2cp_status = (struct cp_cmsg){ cell[0], cell[1] };
	if (!of_property_read_u32_array(np, "cp2ap_united_status", cell, 2))
		m->cp2ap_status = (struct cp_cmsg){ cell[0], cell[1] };
	if (!of_property_read_u32_array(np, "ap2cp_kerneltime_sec", cell, 2)) {
		m->kerneltime_sec = (struct cp_cmsg){ cell[0], cell[1] };
		if (!of_property_read_u32_array(np, "ap2cp_kerneltime_usec",
						cell, 2)) {
			m->kerneltime_usec = (struct cp_cmsg){ cell[0], cell[1] };
			m->kerneltime_split = m->kerneltime_usec.loc !=
					      m->kerneltime_sec.loc;
		}
	}

	/* the 2200 has no device_type field (absent from the r0s cpif node) */
	m->sbi_device_type = 0;

	/* status-word bit fields: sbi_*_pos (+ optional sbi_*_mask width) */
	m->sbi_cp_status = cp_dt_sbi_mask(np, "sbi_cp_status_pos",
					  "sbi_cp_status_mask", m->sbi_cp_status);
	m->sbi_ap_status = cp_dt_sbi_mask(np, "sbi_ap_status_pos",
					  "sbi_ap_status_mask", m->sbi_ap_status);
	m->sbi_cp2ap_wakelock = cp_dt_sbi_mask(np, "sbi_cp2ap_wakelock_pos",
					       "sbi_cp2ap_wakelock_mask",
					       m->sbi_cp2ap_wakelock);
	m->sbi_pda_active = cp_dt_sbi_mask(np, "sbi_pda_active_pos",
					   "sbi_pda_active_mask", m->sbi_pda_active);
	m->sbi_sys_rev = cp_dt_sbi_mask(np, "sbi_sys_rev_pos",
					"sbi_sys_rev_mask", m->sbi_sys_rev);
	m->sbi_ds_det = cp_dt_sbi_mask(np, "sbi_ds_det_pos",
				       "sbi_ds_det_mask", m->sbi_ds_det);
	m->sbi_device_type = cp_dt_sbi_mask(np, "sbi_device_type_pos",
					    "sbi_device_type_mask",
					    m->sbi_device_type);
	m->sbi_kerneltime_sec = cp_dt_sbi_mask(np, "sbi_kerneltime_sec_pos",
					       "sbi_kerneltime_sec_mask",
					       m->sbi_kerneltime_sec);
	m->sbi_kerneltime_usec = cp_dt_sbi_mask(np, "sbi_kerneltime_usec_pos",
						"sbi_kerneltime_usec_mask",
						m->sbi_kerneltime_usec);

	dev_info(cp->dev,
		 "DT map: ap2cp_msg t%u/0x%x cp2ap_status t%u/0x%x cmsg_off 0x%x ktime t%u/0x%x%s ipc v0x%x\n",
		 m->ap2cp_msg.type, m->ap2cp_msg.loc,
		 m->cp2ap_status.type, m->cp2ap_status.loc, m->cmsg_off,
		 m->kerneltime_sec.type, m->kerneltime_sec.loc,
		 m->kerneltime_split ? " split" : "", m->ipc_version);
}

/*
 * Map the pktproc region and read its layout. 9820: the modem_spare@d0000000
 * carve-out, DL-only legacy layout. 2200: the second memory-region carve-out
 * (cp_rmem1) and the DT pktproc_* properties (DL+UL, 36-bit, dedicated BAAW).
 * Mapping only; nothing is written and no SMC is issued here.
 */
static void cp_init_pktproc(struct exynos_cp *cp, struct device_node *np)
{
	struct cp_pktproc *pp = &cp->pp;
	struct reserved_mem *rmem;
	struct device_node *rnp;
	u32 cell[2];

	if (!cp->soc->map_from_dt) {
		/* 9820 modem_spare@d0000000 */
		rnp = of_find_node_by_path("/reserved-memory/modem_spare@d0000000");
		rmem = rnp ? of_reserved_mem_lookup(rnp) : NULL;
		of_node_put(rnp);
		if (rmem && rmem->base == SPARE_PHYS && rmem->size >= SPARE_SIZE) {
			cp->spare = devm_memremap(cp->dev, SPARE_PHYS, SPARE_SIZE,
						  MEMREMAP_WC);
			if (!IS_ERR_OR_NULL(cp->spare)) {
				pp->mapped = true;
				pp->legacy_spare = true;
				pp->dl_support = true;
				pp->ap_base = SPARE_PHYS;
				pp->region_size = SPARE_SIZE;
			}
		}
		if (!pp->mapped) {
			dev_warn(cp->dev, "no modem_spare: no pktproc DL\n");
			cp->spare = NULL;
		}
		return;
	}

	/* 2200: second carve-out (cp_rmem1) holds the pktproc region */
	rnp = of_parse_phandle(np, "memory-region", 1);
	rmem = rnp ? of_reserved_mem_lookup(rnp) : NULL;
	of_node_put(rnp);
	if (!rmem) {
		dev_warn(cp->dev, "no cp_rmem1: no pktproc\n");
		return;
	}
	pp->ap_base = rmem->base;
	pp->region_size = rmem->size;
	cp->spare = devm_memremap(cp->dev, rmem->base, rmem->size, MEMREMAP_WC);
	if (IS_ERR_OR_NULL(cp->spare)) {
		dev_warn(cp->dev, "cp_rmem1 memremap failed: no pktproc\n");
		cp->spare = NULL;
		return;
	}
	pp->mapped = true;
	pp->legacy_spare = false;

	pp->dl_support = cp_dt_flag(np, "pktproc_dl_support");
	pp->ul_support = cp_dt_flag(np, "pktproc_ul_support");
	pp->use_36bit_addr = cp_dt_flag(np, "pktproc_use_36bit_addr");
	pp->use_dedicated_baaw = cp_dt_flag(np, "pktproc_dl_use_dedicated_baaw");
	if (!of_property_read_u32_array(np, "pktproc_cp_base", cell, 2))
		pp->cp_base = ((u64)cell[0] << 32) | cell[1];
	of_property_read_u32(np, "pktproc_dl_info_rgn_offset", &pp->dl_info_off);
	of_property_read_u32(np, "pktproc_dl_info_rgn_size", &pp->dl_info_size);
	of_property_read_u32(np, "pktproc_dl_desc_rgn_offset", &pp->dl_desc_off);
	of_property_read_u32(np, "pktproc_dl_desc_rgn_size", &pp->dl_desc_size);
	of_property_read_u32(np, "pktproc_ul_info_rgn_offset", &pp->ul_info_off);
	of_property_read_u32(np, "pktproc_ul_buff_rgn_size", &pp->ul_buff_size);

	dev_info(cp->dev,
		 "pktproc: %pa + 0x%zx, cp_base 0x%llx, DL %d UL %d 36bit %d baaw %d\n",
		 &pp->ap_base, pp->region_size, pp->cp_base, pp->dl_support,
		 pp->ul_support, pp->use_36bit_addr, pp->use_dedicated_baaw);
}

/*
 * Take the SIPC5 channel numbers from the DT iodevs node instead of trusting
 * the built-in cp_iod_cfg[] constants. The 2200 channels happen to match the
 * Shannon defaults (umts_ipc 0xeb=235, umts_rfs0 0xf5=245, rmnet 0x0a=10), but
 * read them anyway so the driver follows the DT and warns on any divergence
 * before the CP is ever booted. Call after the iod[] array is populated with
 * the defaults. No register access; DT only.
 */
static void cp_init_iodevs(struct exynos_cp *cp, struct device_node *np)
{
	struct device_node *iodevs, *iod;

	cp->boot_ch = SIPC5_CH_BOOT0;
	if (!cp->soc->map_from_dt || !np)
		return;
	iodevs = of_get_child_by_name(np, "iodevs");
	if (!iodevs) {
		dev_warn(cp->dev, "no iodevs node: keeping built-in channels\n");
		return;
	}

	for_each_child_of_node(iodevs, iod) {
		const char *name;
		u32 ch;

		if (of_property_read_string(iod, "iod,name", &name) ||
		    of_property_read_u32(iod, "iod,ch", &ch))
			continue;

		if (!strcmp(name, "umts_boot0")) {
			if (ch != cp->boot_ch)
				dev_warn(cp->dev, "DT umts_boot0 ch 0x%x != built-in 0x%x; using DT\n",
					 ch, cp->boot_ch);
			cp->boot_ch = ch;
		} else if (!strcmp(name, "umts_ipc")) {
			/* one DT node, ch_count=2: ipc0 = base, ipc1 = base+1 */
			if (ch != cp->iod[0].ch)
				dev_warn(cp->dev, "DT umts_ipc ch 0x%x != built-in 0x%x; using DT\n",
					 ch, cp->iod[0].ch);
			cp->iod[0].ch = ch;
			cp->iod[1].ch = ch + 1;
		} else if (!strcmp(name, "umts_rfs0")) {
			if (ch != cp->iod[2].ch)
				dev_warn(cp->dev, "DT umts_rfs0 ch 0x%x != built-in 0x%x; using DT\n",
					 ch, cp->iod[2].ch);
			cp->iod[2].ch = ch;
		} else if (!strcmp(name, "rmnet")) {
			if (ch != PS_CH_FIRST)
				dev_warn(cp->dev, "DT rmnet ch 0x%x != built-in PS base 0x%x\n",
					 ch, PS_CH_FIRST);
		}
	}
	of_node_put(iodevs);
	dev_info(cp->dev, "DT iodevs: boot0 ch 0x%x, ipc0/1 0x%x/0x%x, rfs0 0x%x\n",
		 cp->boot_ch, cp->iod[0].ch, cp->iod[1].ch, cp->iod[2].ch);
}

/* Map the MCU_IPC mailbox and its IRQ (per-SoC: named resource vs phandle) */
static int cp_map_mailbox(struct exynos_cp *cp, struct platform_device *pdev,
			  int *irq_out)
{
	struct device *dev = &pdev->dev;
	struct device_node *mnp;
	struct resource res;
	int irq, ret;

	if (!cp->soc->map_from_dt) {
		/* 9820: named reg + the device's first irq */
		cp->mbox = devm_platform_ioremap_resource_byname(pdev, "mailbox");
		if (IS_ERR(cp->mbox))
			return PTR_ERR(cp->mbox);
		irq = platform_get_irq(pdev, 0);
		if (irq < 0)
			return irq;
		*irq_out = irq;
		return 0;
	}

	/* 2200: the mailbox is a separate node referenced by the "mbox" phandle */
	mnp = of_parse_phandle(dev->of_node, "mbox", 0);
	if (!mnp)
		return dev_err_probe(dev, -EINVAL, "no mbox phandle\n");
	ret = of_address_to_resource(mnp, 0, &res);
	if (ret) {
		of_node_put(mnp);
		return dev_err_probe(dev, ret, "mbox reg\n");
	}
	cp->mbox = devm_ioremap(dev, res.start, resource_size(&res));
	if (!cp->mbox) {
		of_node_put(mnp);
		return -ENOMEM;
	}
	/* the mailbox interrupts live on the mailbox node, not on cpif */
	irq = of_irq_get(mnp, 0);
	of_node_put(mnp);
	if (irq <= 0)
		return irq ? irq : -EINVAL;
	*irq_out = irq;
	return 0;
}

/* Map ap2cp_cfg (9820: named reg; 2200: ap2cp_cfg_addr property) */
static int cp_map_ap2cp_cfg(struct exynos_cp *cp, struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	u32 addr;

	if (!cp->soc->map_from_dt) {
		cp->ap2cp_cfg = devm_platform_ioremap_resource_byname(pdev,
								      "ap2cp-cfg");
		return PTR_ERR_OR_ZERO(cp->ap2cp_cfg);
	}
	if (of_property_read_u32(dev->of_node, "ap2cp_cfg_addr", &addr))
		return dev_err_probe(dev, -EINVAL, "no ap2cp_cfg_addr\n");
	cp->ap2cp_cfg = devm_ioremap(dev, addr, 4);
	return cp->ap2cp_cfg ? 0 : -ENOMEM;
}

static int exynos_cp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reserved_mem *rmem;
	struct device_node *np;
	struct exynos_cp *cp;
	int irq, ret, i;

	cp = devm_kzalloc(dev, sizeof(*cp), GFP_KERNEL);
	if (!cp)
		return -ENOMEM;
	cp->dev = dev;
	cp->soc = of_device_get_match_data(dev);
	if (!cp->soc)
		return dev_err_probe(dev, -EINVAL, "no soc match data\n");
	mutex_init(&cp->lock);
	mutex_init(&cp->tx_lock);
	init_waitqueue_head(&cp->wq);
	platform_set_drvdata(pdev, cp);

	cp->pmu = syscon_regmap_lookup_by_phandle(dev->of_node,
						  "samsung,pmu-syscon");
	if (IS_ERR(cp->pmu))
		return dev_err_probe(dev, PTR_ERR(cp->pmu), "no PMU\n");

	ret = cp_map_mailbox(cp, pdev, &irq);
	if (ret)
		return ret;
	ret = cp_map_ap2cp_cfg(cp, pdev);
	if (ret)
		return ret;

	cp_init_map(cp, dev->of_node);

	/* main CP carve-out: memory-region index 0 (9820: only; 2200: cp_rmem) */
	np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "no memory-region\n");
	rmem = of_reserved_mem_lookup(np);
	of_node_put(np);
	if (!rmem)
		return dev_err_probe(dev, -EINVAL, "memory-region not reserved\n");
	cp->phys = rmem->base;
	cp->size = rmem->size;
	/*
	 * Mapped, never touched until the re-init SMC has opened the
	 * carve-out (the stock order); an early access can fault.
	 */
	cp->base = devm_memremap(dev, cp->phys, cp->size, MEMREMAP_WC);
	if (IS_ERR(cp->base))
		return PTR_ERR(cp->base);

	spin_lock_init(&cp->ps_tx_lock);
	cp_init_pktproc(cp, dev->of_node);
	if (cp->soc->ipc_in_rmem1 && !cp->spare)
		return dev_err_probe(dev, -ENOMEM,
				     "no cp_rmem1: the IPC region lives there\n");

	/* all CP doorbells masked until someone listens */
	writel(GENMASK(31, 16), cp->mbox + MBOX_INTMR0);
	writel(GENMASK(31, 16), cp->mbox + MBOX_INTCR0);

	/* threaded: INIT_START lays out 64 KiB of descriptors, RX copies frames */
	ret = devm_request_threaded_irq(dev, irq, NULL, cp_mbox_irq,
					IRQF_ONESHOT, dev_name(dev), cp);
	if (ret)
		return ret;
	/* a call or SMS has to wake the AP: armed for every suspend */
	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;
	ret = dev_pm_set_wake_irq(dev, irq);
	if (ret)
		return ret;
	mbox_unmask(cp, cp->map.irq_cp2ap_msg);
	mbox_unmask(cp, cp->map.irq_cp2ap_status);
	mbox_unmask(cp, cp->map.irq_cp2ap_wakelock);

	cp->boot.minor = MISC_DYNAMIC_MINOR;
	cp->boot.name = "umts_boot0";
	cp->boot.fops = &cp_boot_fops;
	cp->boot.parent = dev;
	ret = misc_register(&cp->boot);
	if (ret)
		return ret;

	skb_queue_head_init(&cp->at_txq);
	init_waitqueue_head(&cp->at_wq);
	cp->at_bridge.minor = MISC_DYNAMIC_MINOR;
	cp->at_bridge.name = "umts_atbridge";
	cp->at_bridge.fops = &cp_atb_fops;
	cp->at_bridge.parent = dev;
	ret = misc_register(&cp->at_bridge);
	if (ret) {
		misc_deregister(&cp->boot);
		return ret;
	}

	/*
	 * The OTP words stock copies to the CP at INIT_END (chipid block).
	 * soc->chipid_otp == 0 (2200) means the chipid base is not yet known;
	 * the copy is only needed post-boot at INIT_END (stage 3), so skip it.
	 */
	if (cp->soc->chipid_otp)
		cp->etdac_otp = devm_ioremap(dev, cp->soc->chipid_otp,
					     cp->soc->chipid_otp_len);

	for (i = 0; i < CP_NUM_IODS; i++) {
		struct cp_iod *iod = &cp->iod[i];

		iod->cp = cp;
		iod->ch = cp_iod_cfg[i].ch;
		iod->link = cp_iod_cfg[i].link;
		skb_queue_head_init(&iod->rxq);
		init_waitqueue_head(&iod->wq);
		iod->misc.minor = MISC_DYNAMIC_MINOR;
		iod->misc.name = cp_iod_cfg[i].name;
		iod->misc.fops = &cp_iod_fops;
		iod->misc.parent = dev;
		ret = misc_register(&iod->misc);
		if (ret) {
			while (i--)
				misc_deregister(&cp->iod[i].misc);
			misc_deregister(&cp->at_bridge);
			misc_deregister(&cp->boot);
			return ret;
		}
	}

	/* DT iodevs channel map (after the defaults are in iod[].ch); DT only */
	cp_init_iodevs(cp, dev->of_node);

	cp->ps_dev = alloc_netdev(sizeof(struct cp_ps_priv), "rmnet%d",
				  NET_NAME_ENUM, cp_ps_setup);
	if (cp->ps_dev) {
		((struct cp_ps_priv *)netdev_priv(cp->ps_dev))->cp = cp;
		SET_NETDEV_DEV(cp->ps_dev, dev);
		if (register_netdev(cp->ps_dev)) {
			free_netdev(cp->ps_dev);
			cp->ps_dev = NULL;
		}
	}
	if (!cp->ps_dev)
		dev_warn(dev, "no PS netdev\n");

	dev_info(dev, "%s CP carve-out %pa + 0x%zx, PMU says %s\n", cp->soc->name,
		 &cp->phys, cp->size, cp_powered(cp) ? "running" : "off");
	return 0;
}

static void exynos_cp_remove(struct platform_device *pdev)
{
	struct exynos_cp *cp = platform_get_drvdata(pdev);
	unsigned int i, d;

	if (cp->ps_dev)
		unregister_netdev(cp->ps_dev);
	for (i = 0; i < CP_NUM_IODS; i++) {
		misc_deregister(&cp->iod[i].misc);
		skb_queue_purge(&cp->iod[i].rxq);
	}
	misc_deregister(&cp->at_bridge);	/* no opener left: port is gone */
	skb_queue_purge(&cp->at_txq);
	misc_deregister(&cp->boot);
	for (i = 0; i < CP_NUM_LINKS; i++)
		for (d = UL; d <= DL; d++)
			kfree(cp->ring[i][d].frm);
	dev_pm_clear_wake_irq(&pdev->dev);
	if (cp->cp_wakelock)
		pm_relax(&pdev->dev);
}

/*
 * Around every suspend stock modem_main.c tells the CP whether the AP is up:
 * the kernel time, then pda_active cleared (set again on resume) with the
 * "active" doorbell.
 */
static void cp_set_pda_active(struct exynos_cp *cp, bool active)
{
	struct timespec64 ts;
	struct tm tm;
	u32 st;

	ktime_get_real_ts64(&ts);
	time64_to_tm(ts.tv_sec, 0, &tm);
	if (cp->map.kerneltime_split) {
		/*
		 * 2200: seconds and microseconds live in separate ISSR boxes.
		 * The exact encoding (full value vs field) is a stage-2 item;
		 * this only runs once the CP is online.
		 */
		cmsg_wr(cp, &cp->map.kerneltime_sec, tm.tm_min * 60 + tm.tm_sec);
		cmsg_wr(cp, &cp->map.kerneltime_usec, ts.tv_nsec / NSEC_PER_USEC);
	} else {
		cmsg_wr(cp, &cp->map.kerneltime_sec,
			 cp_field_prep(cp->map.sbi_kerneltime_sec,
				       tm.tm_min * 60 + tm.tm_sec) |
			 cp_field_prep(cp->map.sbi_kerneltime_usec,
				       ts.tv_nsec / NSEC_PER_USEC));
	}

	st = cmsg_rd(cp, &cp->map.ap2cp_status) & ~cp->map.sbi_pda_active;
	cmsg_wr(cp, &cp->map.ap2cp_status,
		 st | (active ? cp->map.sbi_pda_active : 0));
	mbox_ring(cp, cp->map.int_ap2cp_active);
	dev_dbg(cp->dev, "pda_active %d\n", active);
}

static int exynos_cp_suspend(struct device *dev)
{
	struct exynos_cp *cp = dev_get_drvdata(dev);

	if (READ_ONCE(cp->ipc_up))
		cp_set_pda_active(cp, false);
	return 0;
}

static int exynos_cp_resume(struct device *dev)
{
	struct exynos_cp *cp = dev_get_drvdata(dev);

	if (READ_ONCE(cp->ipc_up))
		cp_set_pda_active(cp, true);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(exynos_cp_pm_ops, exynos_cp_suspend, exynos_cp_resume);

static const struct of_device_id exynos_cp_of_match[] = {
	{ .compatible = "samsung,exynos9820-cp", .data = &exynos9820_cp_soc },
	{ .compatible = "samsung,exynos2200-cp", .data = &exynos2200_cp_soc },
	{ }
};
MODULE_DEVICE_TABLE(of, exynos_cp_of_match);

static struct platform_driver exynos_cp_driver = {
	.driver = {
		.name = "exynos-cp",
		.of_match_table = exynos_cp_of_match,
		.dev_groups = cp_groups,
		.pm = pm_sleep_ptr(&exynos_cp_pm_ops),
	},
	.probe = exynos_cp_probe,
	.remove = exynos_cp_remove,
};
module_platform_driver(exynos_cp_driver);

MODULE_DESCRIPTION("Exynos 9820/2200 CP (S5000AP modem) boot and control");
MODULE_LICENSE("GPL");
