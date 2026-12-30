// SPDX-License-Identifier: GPL-2.0
/*
 * Exynos 2200 (Galaxy S22) glue for s5p-mfc: MFC0, an MFC v16 core with
 * Samsung's phone firmware.
 *
 * Stock (Samsung's GPL kernel, LineageOS android_kernel_samsung_s5e9925;
 * "dt:" is the live stock device tree of the S22, SM-S901B) does three
 * things around the codec that mainline has no driver for here, and this
 * file does them the same way:
 *
 * 1. The firmware. mfc_fw.bin, read at runtime from the phone's own vendor
 *    partition, is copied into stock's firmware memory (the no-map region
 *    mfc_fw_rmem, dt:13446; MFC0's 1 MiB firmware buffer at its start,
 *    base/mfc_buf.c:725-756) and EL2 is asked to verify it and grant MFC0
 *    its stage 2 (S2MPU) access, as the imgloader does for MFC
 *    (imgloader.c:139-252 with samsung,imgloader-s2mpu-support, dt:29945
 *    area): HVC_FID_VERIFY_SUBSYSTEM_FW with fw_id 0 and subsystem index 0
 *    ("MFC0", the first of the S2MPU node's subsystem-names, dt:17226),
 *    the firmware's physical address, the file's size and the buffer's
 *    size (mfc_core_ops.c:1215-1230, exynos-s2mpu.c:484-547), then
 *    HVC_FID_REQUEST_FW_STAGE2_AP (exynos-s2mpu.c:560-599). The grant is
 *    released when the last instance closes (imgloader_shutdown(),
 *    imgloader.c:271-297 -> exynos-s2mpu.c:614-654), before the firmware is
 *    ever written again: while it is granted, the image is EL2's to guard
 *    and is not touched here.
 *
 * 2. The SysMMUs. MFC0's two SysMMU v8 instances (dt:16183 sysmmu@0x18670000
 *    "FIMV_MFCM_V16.0 (M0)", dt:18287 sysmmu@0x186A0000 "(M1)") translate
 *    every MFC0 access. Stock drives them with its IOMMU driver
 *    (samsung-iommu.c) and maps the firmware at the IOVA of MFC0's
 *    samsung,iommu-reserved-map, 0x10000000 (mfc_iommu_map_firmware(),
 *    base/mfc_mem.c:595-623). Here one fixed page table is built at probe,
 *    in stock's format (samsung-iommu.h:136-181, samsung-iommu.c:538-675):
 *    IOVA 0x10000000 -> the firmware, and every page of System RAM below
 *    4 GiB at its own address, so that the buffers of the driver and of
 *    videobuf2 (dma-contig, 32-bit DMA mask, no IOMMU in Linux) are seen by
 *    MFC0 where the CPU sees them. Each run enables the SysMMUs as stock's
 *    __sysmmu_enable() does (samsung-iommu.c:182-247), with the stock DT's
 *    QoS, TLB properties and VMs; a stop disables them as
 *    __sysmmu_disable() does (:170-183). Their fault interrupts are logged
 *    and cleared (async-fault: no stall, dt above).
 *
 * 3. The power domain: exynos2200-mfc-power.c, a generic PM domain the
 *    codec's node names in power-domains. s5p-mfc's runtime PM holds it on
 *    from the first open to the last close (s5p_mfc_pm.c), as stock's
 *    mfc_core_pm_power_on/off() hold pd_mfc0 (mfc_core_pm.c); every
 *    register access here is made with the domain read on
 *    (exynos2200_mfc_power_ready()), and the interrupts are not served
 *    while the device is runtime suspended.
 *
 * 4. MFC0's clock: stock's QoS steps (mfc_core_qos.c:880-976, the MFC-0
 *    node's tables) choose a frequency from the load of the open
 *    instances, which ACPM DVFS sets (e2200_qos_*, below).
 *
 * The codec itself is s5p-mfc's v12 host interface with the v16 changes in
 * the variant (s5p_mfc.c): stock's buffer sizes, the base in
 * RISC_NONSECURE_BASE_ADDR, the firmware status poll before each command,
 * 256-byte decoder rows, context clearing at OPEN_INSTANCE. A stop is
 * stock's: MFC_OFF (mfc_core_mfc_off(), mfc_core_hw_reg_api.h:184-189, from
 * mfc_core_run_deinit_hw()), then the RISC stopped once the bus is idle
 * (mfc_core_risc_off(), :162-182, as stock's shutdown does).
 */

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ioport.h>
#include <linux/math64.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <linux/timekeeping.h>
#include <linux/workqueue.h>
#include <linux/soc/samsung/exynos2200-mfc-power.h>
#include <media/videobuf2-dma-contig.h>

#include "s5p_mfc_common.h"
#include "s5p_mfc_debug.h"
#include "s5p_mfc_e2200.h"
#include "s5p_mfc_opr.h"

/* include/soc/samsung/exynos-hvc.h:34-36, exynos-s2mpu.h:20-21 */
#define HVC_FID_VERIFY_SUBSYSTEM_FW	0xc6000110
#define HVC_FID_REQUEST_FW_STAGE2_AP	0xc6000111
#define HVC_FID_RELEASE_FW_STAGE2_AP	0xc6000112
#define SUBSYSTEM_FW_NUM_SHIFT		32
#define SUBSYSTEM_INDEX_SHIFT		0
#define S2MPU_SUBSYS_MFC0		0	/* subsystem-names[0], dt:17226 */
#define MFC0_FW_ID			0	/* mfc_core.c:411 */

/* MFC0 v16 SFR (Samsung's mfc/base/mfc_regs.h:21,33-35,37-38) */
#define MFC_RISC_ON			0x0000
#define MFC_BUS_STATUS			0x7018
#define MFC_RPEND			0x7028
#define MFC_WPEND			0x702c
#define MFC_OFF				0x7120
#define MFC_STATE			0x7124

/* SysMMU v8 (samsung-iommu.h:196-235, samsung-iommu.c:25-60, samsung-iommu-fault.c:31-32) */
#define MMU_CTRL			0x0000
#define MMU_CFG				0x0004
#define MMU_STATUS			0x0008
#define MMU_VERSION			0x0034
#define MMU_INT_STATUS			0x0060
#define MMU_INT_CLEAR			0x0064
#define MMU_CAPA0			0x0870
#define MMU_CAPA1			0x0874
#define MMU_FAULT_VA(vm)		(0x1000 + 0x10 * (vm))
#define MMU_FAULT_INFO(vm)		(0x1004 + 0x10 * (vm))
#define MMU_TLB_CFG(n)			(0x2000 + 0x20 * (n) + 0x4)
#define MMU_TLB_MATCH_CFG(n)		(0x2000 + 0x20 * (n) + 0x8)
#define MMU_TLB_MATCH_ID(n)		(0x2000 + 0x20 * (n) + 0x14)
#define MMU_VM(reg, vm)			((reg) + 0x1000 * (vm))
#define MMU_CTRL_VM			0x8000
#define MMU_CFG_VM			0x8004
#define MMU_FLPT_BASE_VM		0x800c
#define MMU_ALL_INV_VM			0x8010
#define CTRL_ENABLE			BIT(0)
#define CTRL_BLOCK			BIT(1)
#define CTRL_FAULT_STALL		BIT(3)
#define CFG_QOS_OVERRIDE		BIT(11)
#define CFG_QOS				GENMASK(10, 7)
#define CAPA0_CAPA1			BIT(11)
#define CAPA0_NUM_VM			GENMASK(19, 16)
#define CAPA1_NO_BLOCK			BIT(15)
#define CAPA1_VCR			BIT(14)
#define CAPA1_NUM_TLB			GENMASK(11, 4)
#define TLB_CFG_MASK			(GENMASK(7, 5) | GENMASK(3, 2) | BIT(1))
#define TLB_MATCH_CFG_MASK		(GENMASK(31, 16) | GENMASK(9, 8))
#define FAULT_INFO_WRITE		BIT(20)
#define MMU_FAULTS_LOGGED		32
#define MMU_FAULTS_MAX			256

/* the page table: samsung-iommu.h:136-181 (entry = address >> 4 | type) */
#define LV1_ENTRIES			4096
#define LV2_ENTRIES			256
#define LV1_BYTES			(LV1_ENTRIES * 4)
#define LV2_BYTES			(LV2_ENTRIES * 4)
#define LV2_POOL			128
#define FLAG_MASK			3
#define SECT_FLAG			2
#define SLPD_FLAG			1
#define SPAGE_FLAG			2
#define PTE(pa, flag)			((u32)((pa) >> 4) | (flag))

#define MFC0_SFR			0x186d0000
#define FW_MEM_SIZE			SZ_1M	/* buf_size->firmware_code, mfc.c:1588 */

/*
 * The SysMMUs, as the stock DT gives them: base, size, VMs (vmid_mask,
 * default 1: samsung-iommu.c:38,1316-1319), sysmmu,default_tlb and
 * sysmmu,tlb_property (index, cfg, match_cfg, match_id; samsung-iommu.h:
 * 46-51, samsung-iommu.c:1210-1253), qos 0xf for both.
 */
struct e2200_tlb {
	u32 index, cfg, match_cfg, match_id;
};

static const struct e2200_tlb mmu_d1_tlb[] = {
	{ 2, 0, 0x200, 0x30001 },
	{ 1, 0, 0x300, 0x30002 },
};

static const struct e2200_mmu_desc {
	const char *name;
	phys_addr_t base;
	resource_size_t size;
	u32 vmid_mask;
	u32 default_tlb;
	const struct e2200_tlb *tlb;
	unsigned int ntlb;
} mmu_desc[] = {
	{ "sysmmu-d0", 0x18670000, 0x9000, 0x1, 0x40, NULL, 0 },		/* dt:16183 */
	{ "sysmmu-d1", 0x186a0000, 0xa000, 0x3, 0x4a, mmu_d1_tlb,	/* dt:18287 */
	  ARRAY_SIZE(mmu_d1_tlb) },
};
#define MMU_QOS				0xf

struct e2200_mmu {
	const struct e2200_mmu_desc *desc;
	void __iomem *base;
	bool no_block;
	int irq;
	unsigned int faults;
	bool irq_off;
	struct e2200 *e;
};

struct e2200 {
	struct s5p_mfc_dev *dev;
	struct device *d;
	struct e2200_mmu mmu[ARRAY_SIZE(mmu_desc)];
	u32 *lv1;
	dma_addr_t lv1_dma;
	u32 *lv2;
	dma_addr_t lv2_dma;
	unsigned int lv2_used;
	unsigned long sections, pages;
	phys_addr_t fw_pa;
	void *fw_va;		/* write-combined: the CPU's copy reaches memory at wmb() */
	bool granted;		/* EL2 verified the image and granted stage 2 */
	bool mmu_on;
	/*
	 * A stop found the codec's bus accesses still pending: from then on
	 * nothing more is done to it in this boot (no firmware reload, the
	 * grant and the page tables kept, MFC0 left on by the power module).
	 */
	bool wedged;

	/* MFC0's clock through ACPM DVFS (e2200_qos_*): kHz asked for, kHz set */
	struct acpm_handle *acpm;
	struct delayed_work dvfs_work;
	u32 khz_want;
	u32 khz_cur;
	unsigned int dvfs_fails;
};

/* ---- the page table ---- */

/* map [iova, iova + size) to [pa, pa + size), 1 MiB sections where aligned */
static int e2200_map(struct e2200 *e, u32 iova, u64 pa, u64 size)
{
	if (!size || (iova | pa | size) & (SZ_4K - 1) ||
	    pa + size > BIT_ULL(36) || (u64)iova + size > BIT_ULL(32))
		return -EINVAL;
	while (size) {
		u32 *l1 = &e->lv1[iova >> 20], *l2;
		u32 step = SZ_4K;
		u64 l2pa;

		if (!(iova & (SZ_1M - 1)) && !(pa & (SZ_1M - 1)) && size >= SZ_1M &&
		    (*l1 & FLAG_MASK) != SLPD_FLAG) {
			if (*l1 && *l1 != PTE(pa, SECT_FLAG))
				return -EEXIST;
			if (!*l1)
				e->sections++;
			*l1 = PTE(pa, SECT_FLAG);
			step = SZ_1M;
		} else {
			if (!*l1) {
				if (e->lv2_used == LV2_POOL)
					return -ENOSPC;
				l2pa = e->lv2_dma + e->lv2_used++ * LV2_BYTES;
				*l1 = PTE(l2pa, SLPD_FLAG);
			}
			if ((*l1 & FLAG_MASK) == SECT_FLAG &&
			    *l1 == PTE(pa & ~(u64)(SZ_1M - 1), SECT_FLAG) &&
			    !((iova ^ pa) & (SZ_1M - 1))) {
				/* inside a section that maps it already */
				goto next;
			}
			if ((*l1 & FLAG_MASK) != SLPD_FLAG)
				return -EEXIST;
			l2pa = (u64)(*l1 & ~0x3fU) << 4;
			l2 = &e->lv2[(l2pa - e->lv2_dma) / 4 + ((iova >> 12) & 0xff)];
			if (*l2 && *l2 != PTE(pa, SPAGE_FLAG))
				return -EEXIST;
			if (!*l2)
				e->pages++;
			*l2 = PTE(pa, SPAGE_FLAG);
		}
next:
		iova += step;
		pa += step;
		size -= step;
	}
	return 0;
}

/* walk_iomem_res_desc() callback: a System RAM range, mapped at its own address below 4 GiB */
static int e2200_map_ram(struct resource *r, void *arg)
{
	struct e2200 *e = arg;
	u64 start = ALIGN(r->start, SZ_4K), end = ALIGN_DOWN(r->end + 1, SZ_4K);
	int ret;

	if (end > SZ_4G)
		end = SZ_4G;
	/* nothing at or below the firmware's IOVA (no RAM there on this SoC) */
	if (start < MFC_IOVA_START_EXYNOS + FW_MEM_SIZE)
		start = MFC_IOVA_START_EXYNOS + FW_MEM_SIZE;
	if (start >= end)
		return 0;
	ret = e2200_map(e, start, start, end - start);
	if (ret)
		dev_err(e->d, "SysMMU table: System RAM %#llx-%#llx not mapped (%d)\n",
			start, end - 1, ret);
	return ret;
}

static int e2200_build_table(struct e2200 *e)
{
	int ret;

	e->lv1 = dma_alloc_coherent(e->d, LV1_BYTES, &e->lv1_dma, GFP_KERNEL);
	e->lv2 = dma_alloc_coherent(e->d, LV2_POOL * LV2_BYTES, &e->lv2_dma,
				    GFP_KERNEL);
	if (!e->lv1 || !e->lv2)
		return -ENOMEM;
	/* the first-level table aligned to its size, as stock's lv1 cache allocates it */
	if (e->lv1_dma & (LV1_BYTES - 1) || e->lv2_dma & (LV2_BYTES - 1)) {
		dev_err(e->d, "SysMMU table at %pad / %pad: not aligned\n",
			&e->lv1_dma, &e->lv2_dma);
		return -EINVAL;
	}
	memset(e->lv1, 0, LV1_BYTES);
	memset(e->lv2, 0, LV2_POOL * LV2_BYTES);

	/* the firmware at stock's IOVA (MFC0's samsung,iommu-reserved-map) */
	ret = e2200_map(e, MFC_IOVA_START_EXYNOS, e->fw_pa, FW_MEM_SIZE);
	if (ret)
		return ret;
	/* System RAM below 4 GiB, at its own address */
	ret = walk_iomem_res_desc(IORES_DESC_NONE,
				  IORESOURCE_SYSTEM_RAM | IORESOURCE_BUSY,
				  0, SZ_4G - 1, e, e2200_map_ram);
	if (ret)
		return ret;
	/* the entries in memory before a SysMMU may walk them (uncached) */
	wmb();
	dev_info(e->d, "SysMMU table at %pad: IOVA %#x -> firmware %pa (1 MiB), System RAM below 4 GiB at its own address: %lu sections, %lu pages, %u of %u second-level tables\n",
		 &e->lv1_dma, MFC_IOVA_START_EXYNOS, &e->fw_pa, e->sections - 1,
		 e->pages, e->lv2_used, LV2_POOL);
	return 0;
}

/* ---- the SysMMUs ---- */

static bool e2200_ready(struct e2200 *e)
{
	return !exynos2200_mfc_power_ready();
}

/* read only: refused unless the SysMMU is v8 with VMs and in bypass, as after power-on */
static int e2200_mmu_check(struct e2200_mmu *m)
{
	const struct e2200_mmu_desc *d = m->desc;
	u32 ctrl = readl(m->base + MMU_CTRL), cfg = readl(m->base + MMU_CFG);
	u32 ver = readl(m->base + MMU_VERSION);
	u32 capa0 = readl(m->base + MMU_CAPA0), capa1 = readl(m->base + MMU_CAPA1);
	u32 st = readl(m->base + MMU_INT_STATUS);
	unsigned int nvm = FIELD_GET(CAPA0_NUM_VM, capa0), i, maxidx = 0;

	dev_info(m->e->d, "%s %pa: CTRL %08x CFG %08x STATUS %08x VERSION %08x (v%u.%u) CAPA0 %08x CAPA1 %08x INT_STATUS %08x CTRL_VM0 %08x CFG_VM0 %08x\n",
		 d->name, &d->base, ctrl, cfg, readl(m->base + MMU_STATUS), ver,
		 (ver >> 17) >> 11, ((ver >> 17) >> 4) & 0x7f, capa0, capa1, st,
		 readl(m->base + MMU_CTRL_VM), readl(m->base + MMU_CFG_VM));
	for (i = 0; i < d->ntlb; i++)
		maxidx = max(maxidx, d->tlb[i].index);
	if (!(capa0 & CAPA0_CAPA1) || !(capa1 & CAPA1_VCR) ||
	    nvm < fls(d->vmid_mask) || FIELD_GET(CAPA1_NUM_TLB, capa1) <= maxidx) {
		dev_err(m->e->d, "%s: not a v8 SysMMU with %d VMs and %u TLBs: refused\n",
			d->name, fls(d->vmid_mask), maxidx + 1);
		return -ENODEV;
	}
	if (ctrl & CTRL_ENABLE || st)
		dev_warn(m->e->d, "%s: translating or with a fault pending at probe (an earlier load in this boot?): set up again at the first run\n",
			 d->name);
	m->no_block = capa1 & CAPA1_NO_BLOCK;
	return 0;
}

/* stock's __sysmmu_enable() with __sysmmu_init_config() and __sysmmu_set_tlb() */
static void e2200_mmu_enable(struct e2200 *e)
{
	unsigned int i, j, vm;

	for (i = 0; i < ARRAY_SIZE(e->mmu); i++) {
		struct e2200_mmu *m = &e->mmu[i];
		const struct e2200_mmu_desc *d = m->desc;
		u32 ctrl = readl(m->base + MMU_CTRL), cfg, cvm;

		if (!m->no_block)
			writel(ctrl | CTRL_BLOCK, m->base + MMU_CTRL);
		cfg = readl(m->base + MMU_CFG);
		cfg &= ~CFG_QOS;
		cfg |= CFG_QOS_OVERRIDE | FIELD_PREP(CFG_QOS, MMU_QOS);
		writel(d->default_tlb & TLB_CFG_MASK, m->base + MMU_TLB_CFG(0));
		for (j = 0; j < d->ntlb; j++) {
			writel(d->tlb[j].cfg & TLB_CFG_MASK,
			       m->base + MMU_TLB_CFG(d->tlb[j].index));
			writel(d->tlb[j].match_cfg & TLB_MATCH_CFG_MASK,
			       m->base + MMU_TLB_MATCH_CFG(d->tlb[j].index));
			writel(d->tlb[j].match_id,
			       m->base + MMU_TLB_MATCH_ID(d->tlb[j].index));
		}
		writel(cfg, m->base + MMU_CFG);
		for (vm = 0; vm < 4; vm++)
			if (d->vmid_mask & BIT(vm))
				writel(e->lv1_dma >> 12,
				       m->base + MMU_VM(MMU_FLPT_BASE_VM, vm));
		for (vm = 0; vm < 4; vm++)
			if (d->vmid_mask & BIT(vm))
				writel(1, m->base + MMU_VM(MMU_ALL_INV_VM, vm));
		writel(ctrl | CTRL_ENABLE, m->base + MMU_CTRL);
		/* async-fault (dt): stock sets no FAULT_STALL */
		cvm = readl(m->base + MMU_CTRL_VM);
		for (vm = 0; vm < 4; vm++)
			if (d->vmid_mask & BIT(vm))
				writel(cvm | CTRL_ENABLE,
				       m->base + MMU_VM(MMU_CTRL_VM, vm));
		dev_info(e->d, "%s enabled as stock: CTRL %08x CFG %08x FLPT_BASE %08x CTRL_VM0 %08x%s STATUS %08x INT_STATUS %08x\n",
			 d->name, readl(m->base + MMU_CTRL), readl(m->base + MMU_CFG),
			 readl(m->base + MMU_FLPT_BASE_VM),
			 readl(m->base + MMU_CTRL_VM),
			 d->vmid_mask & BIT(1) ? " (and VM1)" : "",
			 readl(m->base + MMU_STATUS), readl(m->base + MMU_INT_STATUS));
	}
	e->mmu_on = true;
}

/* stock's __sysmmu_disable() */
static void e2200_mmu_disable(struct e2200 *e)
{
	unsigned int i, vm;

	for (i = 0; i < ARRAY_SIZE(e->mmu); i++) {
		struct e2200_mmu *m = &e->mmu[i];

		if (m->no_block) {
			for (vm = 0; vm < 4; vm++)
				if (m->desc->vmid_mask & BIT(vm))
					writel(1, m->base + MMU_VM(MMU_ALL_INV_VM, vm));
		} else {
			u32 ctrl = readl(m->base + MMU_CTRL) & ~CTRL_ENABLE;

			writel(ctrl | CTRL_BLOCK, m->base + MMU_CTRL);
		}
	}
	e->mmu_on = false;
}

/* a SysMMU fault: logged and cleared (async-fault); disabled after too many */
static irqreturn_t e2200_mmu_irq(int irq, void *data)
{
	static const char * const type[] = { "PTW access", "page", "reserved", "access" };
	struct e2200_mmu *m = data;
	u32 st, va, info, bit, vm;

	/* MFC0 powered off (runtime suspended): not its SysMMUs' interrupt */
	if (pm_runtime_suspended(m->e->d))
		return IRQ_NONE;
	if (!e2200_ready(m->e)) {
		dev_err(m->e->d, "%s fault interrupt with MFC0 not readable: interrupt disabled\n",
			m->desc->name);
		goto off;
	}
	st = readl(m->base + MMU_INT_STATUS);
	if (!st)
		return IRQ_NONE;
	bit = __ffs(st);
	vm = bit / 4;
	va = readl(m->base + MMU_FAULT_VA(vm));
	info = readl(m->base + MMU_FAULT_INFO(vm));
	if (m->faults++ < MMU_FAULTS_LOGGED)
		dev_err(m->e->d, "%s fault %u: %s fault, %s at %08x (VM%u), INT_STATUS %08x TRANS_INFO %08x\n",
			m->desc->name, m->faults, type[bit % 4],
			info & FAULT_INFO_WRITE ? "WRITE" : "READ", va, vm, st, info);
	writel(st, m->base + MMU_INT_CLEAR);
	if (m->faults >= MMU_FAULTS_MAX) {
		dev_err(m->e->d, "%s: %u faults: interrupt disabled\n",
			m->desc->name, m->faults);
		goto off;
	}
	return IRQ_HANDLED;
off:
	m->irq_off = true;
	disable_irq_nosync(irq);
	return IRQ_HANDLED;
}

/* ---- EL2: the firmware's verification and stage 2 grant ---- */

static void e2200_release(struct e2200 *e)
{
	struct arm_smccc_res res;

	if (!e->granted)
		return;
	arm_smccc_hvc(HVC_FID_RELEASE_FW_STAGE2_AP, S2MPU_SUBSYS_MFC0,
		      MFC0_FW_ID, 0, 0, 0, 0, 0, &res);
	dev_info(e->d, "HVC %#x (%d, %d): a0 %#lx\n", HVC_FID_RELEASE_FW_STAGE2_AP,
		 S2MPU_SUBSYS_MFC0, MFC0_FW_ID, res.a0);
	if (res.a0)
		dev_err(e->d, "firmware grant not released: the image stays untouched until reboot\n");
	else
		e->granted = false;
}

static int e2200_grant(struct e2200 *e, size_t bin)
{
	struct arm_smccc_res res;
	unsigned long a1 = ((unsigned long)MFC0_FW_ID << SUBSYSTEM_FW_NUM_SHIFT) |
			   ((unsigned long)S2MPU_SUBSYS_MFC0 << SUBSYSTEM_INDEX_SHIFT);

	arm_smccc_hvc(HVC_FID_VERIFY_SUBSYSTEM_FW, a1, e->fw_pa, bin, FW_MEM_SIZE,
		      0, 0, 0, &res);
	dev_info(e->d, "HVC %#x (%#lx, %pa, %#zx, %#x): a0 %#lx\n",
		 HVC_FID_VERIFY_SUBSYSTEM_FW, a1, &e->fw_pa, bin, FW_MEM_SIZE, res.a0);
	if (res.a0) {
		dev_err(e->d, "firmware not verified by EL2\n");
		return -EACCES;
	}
	/* from here the image is EL2's: released before it is written again */
	e->granted = true;
	arm_smccc_hvc(HVC_FID_REQUEST_FW_STAGE2_AP, S2MPU_SUBSYS_MFC0, 0, 0, 0,
		      0, 0, 0, &res);
	dev_info(e->d, "HVC %#x (%d): a0 %#lx\n", HVC_FID_REQUEST_FW_STAGE2_AP,
		 S2MPU_SUBSYS_MFC0, res.a0);
	if (res.a0) {
		dev_err(e->d, "no stage 2 grant from EL2\n");
		e2200_release(e);
		return -EACCES;
	}
	return 0;
}

/* ---- the soc_ops ---- */

/* stock's mfc_core_mfc_off() and mfc_core_risc_off() */
static void e2200_stop(struct e2200 *e)
{
	struct s5p_mfc_dev *dev = e->dev;
	u32 st;
	int ret;

	if (!e2200_ready(e)) {
		dev_err(e->d, "stop: MFC0 not readable: nothing done, grant kept\n");
		return;
	}
	if (dev->risc_on || mfc_read(dev, MFC_RISC_ON)) {
		dev_info(e->d, "stop: MFC h/w state %d\n",
			 mfc_read(dev, MFC_STATE) & 0x7);
		mfc_write(dev, 0x1, MFC_OFF);
		ret = readl_poll_timeout(dev->regs_base + MFC_BUS_STATUS, st, !st,
					 10, MFC_BW_TIMEOUT * USEC_PER_MSEC);
		if (ret) {
			dev_err(e->d, "stop: MFC access pending R %#x W %#x, BUS_STATUS %#x: MFC0 wedged, left as it is until reboot\n",
				mfc_read(dev, MFC_RPEND), mfc_read(dev, MFC_WPEND), st);
			e->wedged = true;
			/* its power domain stays on: no runtime suspend from now on */
			pm_runtime_get_noresume(e->d);
		}
		/* stock's mfc_core_risc_off(): RISC_ON 0 after the wait, done or not */
		mfc_write(dev, 0x0, MFC_RISC_ON);
		dev->risc_on = 0;
	}
	if (e->mmu_on)
		e2200_mmu_disable(e);
	/* accesses in flight keep EL2's grant: no stage 2 fault for them */
	if (!e->wedged)
		e2200_release(e);
}

static void e2200_deinit_hw(struct s5p_mfc_dev *dev)
{
	e2200_stop(dev->soc_priv);
}

/*
 * The firmware put in place for a run: the image copied while EL2 has no
 * hold on it, verified and granted, then the SysMMUs enabled (stock: at
 * power-on, before the grant; both before RISC_ON).
 */
static int e2200_load_firmware(struct s5p_mfc_dev *dev)
{
	struct e2200 *e = dev->soc_priv;
	const struct firmware *fw;
	int ret;

	if (!e2200_ready(e))
		return -EIO;
	if (e->wedged) {
		dev_err(e->d, "MFC0 wedged in this boot: no firmware load until reboot\n");
		return -EIO;
	}
	if (e->granted) {
		/* a run without a stop (the watchdog's reload): stop it first */
		e2200_stop(e);
		if (e->granted)
			return -EBUSY;
	}
	ret = request_firmware(&fw, dev->variant->fw_name[0], e->d);
	if (ret) {
		dev_err(e->d, "no %s (%d): it is read from the phone's vendor partition\n",
			dev->variant->fw_name[0], ret);
		return ret;
	}
	/* exynos-s2mpu.c:475-478: the image in 4-byte units */
	if (!fw->size || fw->size > FW_MEM_SIZE || fw->size & 3) {
		dev_err(e->d, "%s is %zu bytes: not a firmware for a 1 MiB buffer\n",
			dev->variant->fw_name[0], fw->size);
		release_firmware(fw);
		return -EINVAL;
	}
	memcpy(e->fw_va, fw->data, fw->size);
	memset(e->fw_va + fw->size, 0, FW_MEM_SIZE - fw->size);
	wmb();
	dev_info(e->d, "%s: %zu bytes copied to %pa\n", dev->variant->fw_name[0],
		 fw->size, &e->fw_pa);
	ret = e2200_grant(e, fw->size);
	release_firmware(fw);
	if (ret)
		return ret;
	e2200_mmu_enable(e);
	dev->fw_get_done = true;
	return 0;
}

/* the reserved-memory node that holds [pa, pa + size): no-map, stock's mfc_fw_rmem */
static int e2200_fw_region(struct e2200 *e)
{
	struct device_node *rm, *np;
	struct reserved_mem *rmem = NULL;
	u64 reg[2];

	if (of_property_read_u64_array(e->d->of_node, "samsung,fw-region", reg, 2))
		return dev_err_probe(e->d, -EINVAL, "no samsung,fw-region\n");
	/* stock: mfc_fw_rmem at 0x8a2400000, MFC0's buffer first (dt:13446) */
	if (reg[0] != 0x8a2400000ULL || reg[1] != FW_MEM_SIZE)
		return dev_err_probe(e->d, -EINVAL, "samsung,fw-region %#llx+%#llx is not stock's 0x8a2400000+1 MiB\n",
				     reg[0], reg[1]);
	rm = of_find_node_by_path("/reserved-memory");
	for_each_child_of_node(rm, np) {
		struct reserved_mem *r = of_reserved_mem_lookup(np);

		if (r && reg[0] >= r->base && reg[0] + reg[1] <= r->base + r->size &&
		    of_property_read_bool(np, "no-map")) {
			rmem = r;
			of_node_put(np);
			break;
		}
	}
	of_node_put(rm);
	if (!rmem)
		return dev_err_probe(e->d, -ENODEV, "%#llx is in no no-map reserved-memory region\n",
				     reg[0]);
	e->fw_pa = reg[0];
	e->fw_va = devm_memremap(e->d, e->fw_pa, FW_MEM_SIZE, MEMREMAP_WC);
	if (IS_ERR(e->fw_va))
		return PTR_ERR(e->fw_va);
	dev_info(e->d, "firmware memory %pa+1 MiB in reserved-memory %pa+%pa (no-map), write-combined\n",
		 &e->fw_pa, &rmem->base, &rmem->size);
	return 0;
}

/* ---- MFC0's clock: ACPM DVFS with stock's QoS steps ---- */

/*
 * Stock (mfc_core_qos.c:535-735, 880-976): each open instance's load is
 * its frame's macroblocks times its frame rate, weighted per codec; a
 * decoder between HD and FHD counts as FHD. Raised by the time the driver
 * and the firmware spend per frame (MFC_DRV_TIME plus the step's time_fw),
 * the total chooses the highest step whose threshold it passes: of the
 * decoder table while a decoder is open, else of the encoder table. The
 * step's freq_mfc is asked of devfreq_mfc0 (PM QoS), which sets it through
 * ACPM (dt:20906-20919, dfs_id 0xb040012). Here the same choice is asked of
 * ACPM directly, on the DVFS channel the GPU driver uses (exynos2200-g3d.c
 * G3D_ACPM_DVFS_CHAN), rounded up to one of MFC0's levels (dt:29629
 * mfc_freqs, as devfreq rounds a QoS request up to an OPP), and set only
 * between frames, with s5p-mfc's hardware lock and mutex held. The INT
 * and MIF floors and the BTS scenario of the steps are not asked: MIF is
 * the GPU driver's to set through ACPM, and two writers of one ACPM domain
 * would undo each other. A frame rate comes from the source buffers'
 * timestamps, as stock's does; until there is one, stock's
 * DEC/ENC_DEFAULT_FPS (240). GStreamer's v4l2 elements put frame numbers
 * there instead (whole seconds, gstv4l2bufferpool.c), so with whole-second
 * or no timestamps the rate is how fast the buffers come, twice over: a
 * player paced by its sink keeps about its rate, and a client as fast as
 * the codec lets it, held to the clock's speed, still passes the next
 * step's threshold and climbs. An encoder's rate set with S_PARM (the
 * caps' framerate in GStreamer) comes first.
 */
#define MFC0_ACPM_DVFS_CHAN		0	/* exynos2200-g3d.c G3D_ACPM_DVFS_CHAN */
#define MFC0_ACPM_DVFS_ID		18	/* dfs_id 0xb040012, dt:20912 */
#define MFC_DRV_TIME_US			500	/* mfc_core_qos.h:22 */
#define MFC_DEFAULT_FPS			240	/* base/mfc_qos.h:20-21 */
#define MFC_FPS_WINDOW			16
#define MFC0_MAX_MB			5093269	/* MFC-0 max_mb, dt:29966 */
#define MFC_HD_RES_MB			(80 * 45)	/* base/mfc_common.h:249 */
#define MFC_FHD_RES_MB			(120 * 68)	/* base/mfc_common.h:244 */
/* dt:29634,29642,29646,29670 (qos_weight_*, in percent) */
#define QOS_WEIGHT_H264_HEVC		100
#define QOS_WEIGHT_VP8_VP9		100
#define QOS_WEIGHT_OTHER		25
#define QOS_WEIGHT_3PLANE		80

struct e2200_qos {
	u32 thrd_mb;
	u32 time_fw;	/* us */
	u32 khz;
};

/* MFC-0's mfc_default_qos_table, mfc_d_qos_variant_0..9 (dt:30042-30124) */
static const struct e2200_qos qos_dec[] = {
	{       0, 1238, 133000 }, {  546599, 842, 267000 }, { 1167159, 667, 332000 },
	{ 1859381,  578, 332000 }, { 2078433, 483, 468000 }, { 2563082, 362, 534000 },
	{ 3173773,  306, 663000 }, { 3716529, 267, 745000 }, { 4282126, 235, 745000 },
	{ 4856842,  175, 800000 },
};

/* MFC-0's mfc_encoder_qos_table, mfc_e_qos_variant_0..6 (dt:29968-30032) */
static const struct e2200_qos qos_enc[] = {
	{       0, 1238, 133000 }, {  546599, 842, 267000 }, { 1167159, 667, 332000 },
	{ 1859381,  578, 332000 }, { 2078433, 471, 534000 }, { 2553457, 359, 468000 },
	{ 3175870,  287, 663000 },
};

/* MFC0's levels, dt:29629 mfc_freqs */
static const u32 mfc0_levels_khz[] = {
	133000, 267000, 332000, 400000, 534000, 663000, 800000,
};

static bool dvfs = true;
module_param(dvfs, bool, 0444);
MODULE_PARM_DESC(dvfs, "set MFC0's clock with stock's QoS steps through ACPM (0: leave it as it is)");
static unsigned int dvfs_max_khz = 534000;
module_param(dvfs_max_khz, uint, 0444);
MODULE_PARM_DESC(dvfs_max_khz, "the highest MFC0 clock asked for, kHz (stock: 800000)");

/* weighted macroblocks per second of one instance (mfc_core_qos.c:535-735) */
static u64 e2200_ctx_load(struct s5p_mfc_ctx *ctx, unsigned int *fps)
{
	u64 mb, weight = 1000;

	if (ctx->img_width <= 0 || ctx->img_height <= 0)
		return 0;	/* a decoder before its header */
	mb = (u64)DIV_ROUND_UP(ctx->img_width, 16) * DIV_ROUND_UP(ctx->img_height, 16);
	if (ctx->type == MFCINST_DECODER && mb > MFC_HD_RES_MB && mb < MFC_FHD_RES_MB)
		mb = MFC_FHD_RES_MB;
	*fps = ctx->soc_fps ?: MFC_DEFAULT_FPS;
	if (ctx->type == MFCINST_ENCODER && ctx->enc_params.rc_framerate_num &&
	    ctx->enc_params.rc_framerate_denom)
		*fps = clamp_t(u32, DIV_ROUND_UP(ctx->enc_params.rc_framerate_num,
						 ctx->enc_params.rc_framerate_denom),
			       1, MFC_DEFAULT_FPS);

	switch (ctx->codec_mode) {
	case S5P_MFC_CODEC_H264_DEC:
	case S5P_MFC_CODEC_H264_MVC_DEC:
	case S5P_MFC_CODEC_HEVC_DEC:
	case S5P_MFC_CODEC_H264_ENC:
	case S5P_MFC_CODEC_H264_MVC_ENC:
	case S5P_MFC_CODEC_HEVC_ENC:
		weight = weight * 100 / QOS_WEIGHT_H264_HEVC;
		break;
	case S5P_MFC_CODEC_VP8_DEC:
	case S5P_MFC_CODEC_VP9_DEC:
	case S5P_MFC_CODEC_VP8_ENC:
		weight = weight * 100 / QOS_WEIGHT_VP8_VP9;
		break;
	default:
		weight = weight * 100 / QOS_WEIGHT_OTHER;
		break;
	}
	if (ctx->dst_fmt && ctx->dst_fmt->num_planes == 3)
		weight = weight * 100 / QOS_WEIGHT_3PLANE;
	return mb * *fps * weight / 1000;
}

/* the step and its MFC0 level (mfc_core_qos.c:880-976), under mfc_mutex */
static u32 e2200_qos_khz(struct s5p_mfc_dev *dev, u64 *load, u64 *fps_all,
			 int *step, bool *dec)
{
	const struct e2200_qos *t;
	u64 hw_mb = 0, total_mb = 0, fps_sum = 0, sw;
	unsigned int fps, khz, i;
	int n;
	bool any = false;

	*dec = false;
	for (i = 0; i < MFC_NUM_CONTEXTS; i++) {
		struct s5p_mfc_ctx *ctx = dev->ctx[i];
		u64 l;

		if (!ctx)
			continue;
		l = e2200_ctx_load(ctx, &fps);
		if (!l)
			continue;
		any = true;
		*dec |= ctx->type == MFCINST_DECODER;
		hw_mb += l;
		fps_sum += fps;
	}
	*load = 0;
	*fps_all = fps_sum;
	*step = -1;
	if (!any)
		return mfc0_levels_khz[0];
	t = *dec ? qos_dec : qos_enc;
	n = *dec ? ARRAY_SIZE(qos_dec) : ARRAY_SIZE(qos_enc);
	for (*step = n - 1; *step >= 0; (*step)--) {
		sw = MFC_DRV_TIME_US + t[*step].time_fw;
		if (fps_sum * sw >= USEC_PER_SEC)
			total_mb = MFC0_MAX_MB;
		else
			total_mb = div64_u64(USEC_PER_SEC * hw_mb, USEC_PER_SEC - fps_sum * sw);
		if (total_mb > t[*step].thrd_mb || total_mb == 0 || *step == 0)
			break;
	}
	*load = total_mb;
	khz = t[*step].khz;
	for (i = 0; i < ARRAY_SIZE(mfc0_levels_khz) - 1; i++)
		if (mfc0_levels_khz[i] >= khz)
			break;
	khz = mfc0_levels_khz[i];
	/* the cap, rounded down to a level */
	while (khz > dvfs_max_khz && i > 0)
		khz = mfc0_levels_khz[--i];
	return khz;
}

static void e2200_qos_update(struct s5p_mfc_dev *dev)
{
	struct e2200 *e = dev->soc_priv;
	u64 load, fps;
	int step;
	bool dec;
	u32 khz;

	if (!e || !e->acpm)
		return;
	khz = e2200_qos_khz(dev, &load, &fps, &step, &dec);
	if (khz == READ_ONCE(e->khz_want))
		return;
	dev_info(e->d, "MFC0 clock: %u kHz asked (load %llu MB/s at %llu fps, %s step %d)\n",
		 khz, load, fps, step < 0 ? "no instance:" : dec ? "decoder" : "encoder", step);
	WRITE_ONCE(e->khz_want, khz);
	mod_delayed_work(system_freezable_wq, &e->dvfs_work, 0);
}

/* between frames and commands, and not during an open or a close */
static void e2200_dvfs_work(struct work_struct *w)
{
	struct e2200 *e = container_of(to_delayed_work(w), struct e2200, dvfs_work);
	struct s5p_mfc_dev *dev = e->dev;
	u32 khz = READ_ONCE(e->khz_want);
	int ret;

	if (!e->acpm || khz == e->khz_cur)
		return;
	if (!mutex_trylock(&dev->mfc_mutex))
		goto later;
	if (test_and_set_bit(0, &dev->hw_lock)) {
		mutex_unlock(&dev->mfc_mutex);
		goto later;
	}
	ret = e->acpm->ops->dvfs.set_rate(e->acpm, MFC0_ACPM_DVFS_CHAN,
					  MFC0_ACPM_DVFS_ID, khz * 1000UL);
	clear_bit(0, &dev->hw_lock);
	if (ret) {
		dev_err(e->d, "ACPM DVFS %u:%u set %u kHz: %d\n", MFC0_ACPM_DVFS_CHAN,
			MFC0_ACPM_DVFS_ID, khz, ret);
		if (++e->dvfs_fails >= 3) {
			dev_err(e->d, "MFC0 clock left at %u kHz: no more DVFS in this boot\n",
				e->khz_cur);
			e->acpm = NULL;
		}
	} else {
		dev_info(e->d, "MFC0 clock: %u -> %u kHz\n", e->khz_cur, khz);
		e->khz_cur = khz;
	}
	mutex_unlock(&dev->mfc_mutex);
	/* a frame held off while the lock was taken here */
	s5p_mfc_hw_call(dev->mfc_ops, try_run, dev);
	return;
later:
	queue_delayed_work(system_freezable_wq, &e->dvfs_work, msecs_to_jiffies(1));
}

/*
 * the frame rate of MFC_FPS_WINDOW source buffers: their timestamps' span
 * (decode order is fine), or, when all are whole seconds (frame numbers)
 * or none, twice the rate they were queued at
 */
static void e2200_src_queued(struct s5p_mfc_ctx *ctx, struct vb2_buffer *vb)
{
	u64 ts = vb->timestamp, now = ktime_get_ns(), span, fps = 0;
	u32 rem;

	if (!ctx->soc_ts_n) {
		ctx->soc_ts_min = ts;
		ctx->soc_ts_max = ts;
		ctx->soc_wall0 = now;
		ctx->soc_ts_whole = true;
	}
	ctx->soc_ts_min = min(ctx->soc_ts_min, ts);
	ctx->soc_ts_max = max(ctx->soc_ts_max, ts);
	div_u64_rem(ts, NSEC_PER_SEC, &rem);
	if (rem)
		ctx->soc_ts_whole = false;
	if (++ctx->soc_ts_n >= MFC_FPS_WINDOW) {
		if (ctx->soc_ts_whole) {
			span = now - ctx->soc_wall0;
			if (span)
				fps = div64_u64(2ULL * (MFC_FPS_WINDOW - 1) * NSEC_PER_SEC + span / 2,
						span);
			else
				fps = MFC_DEFAULT_FPS;
		} else {
			span = ctx->soc_ts_max - ctx->soc_ts_min;
			if (span)
				fps = div64_u64((MFC_FPS_WINDOW - 1) * NSEC_PER_SEC + span / 2,
						span);
		}
		if (fps)
			ctx->soc_fps = clamp_t(u64, fps, 1, MFC_DEFAULT_FPS);
		ctx->soc_ts_n = 0;
	}
	e2200_qos_update(ctx->dev);
}

/* the SysMMUs' interrupts follow the codec's: none while MFC0's domain is off */
static void e2200_runtime_pm(struct s5p_mfc_dev *dev, bool on)
{
	struct e2200 *e = dev->soc_priv;
	unsigned int i;

	if (!e)
		return;
	for (i = 0; i < ARRAY_SIZE(e->mmu); i++) {
		if (e->mmu[i].irq <= 0 || READ_ONCE(e->mmu[i].irq_off))
			continue;
		if (on)
			enable_irq(e->mmu[i].irq);
		else
			disable_irq(e->mmu[i].irq);
	}
}

static void e2200_ctx_gone(struct s5p_mfc_dev *dev)
{
	e2200_qos_update(dev);
}

static bool e2200_busy(struct s5p_mfc_dev *dev)
{
	struct e2200 *e = dev->soc_priv;

	return e && e->wedged;
}

static void e2200_dvfs_init(struct e2200 *e)
{
	struct device_node *np;
	unsigned long hz;

	INIT_DELAYED_WORK(&e->dvfs_work, e2200_dvfs_work);
	np = of_find_compatible_node(NULL, NULL, "samsung,exynos2200-acpm-ipc");
	e->acpm = np ? devm_acpm_get_by_node(e->d, np) : NULL;
	of_node_put(np);
	if (IS_ERR_OR_NULL(e->acpm)) {
		dev_warn(e->d, "no ACPM (%d): MFC0's clock stays as the bootloader left it\n",
			 PTR_ERR_OR_ZERO(e->acpm));
		e->acpm = NULL;
		return;
	}
	hz = e->acpm->ops->dvfs.get_rate(e->acpm, MFC0_ACPM_DVFS_CHAN, MFC0_ACPM_DVFS_ID);
	e->khz_cur = hz / 1000;
	e->khz_want = e->khz_cur;
	dev_info(e->d, "MFC0 clock: ACPM DVFS %u:%u reads %lu kHz; %s\n",
		 MFC0_ACPM_DVFS_CHAN, MFC0_ACPM_DVFS_ID, hz / 1000,
		 dvfs ? "stock's QoS steps from here on" : "dvfs=0: left as it is");
	if (!dvfs)
		e->acpm = NULL;
}

static void e2200_dvfs_exit(struct e2200 *e)
{
	struct acpm_handle *acpm = e->acpm;

	e->acpm = NULL;
	cancel_delayed_work_sync(&e->dvfs_work);
	/* no instance is open: MFC0's lowest level, as stock's QoS removal leaves it */
	if (acpm && e->khz_cur != mfc0_levels_khz[0] &&
	    !acpm->ops->dvfs.set_rate(acpm, MFC0_ACPM_DVFS_CHAN, MFC0_ACPM_DVFS_ID,
				      mfc0_levels_khz[0] * 1000UL))
		dev_info(e->d, "MFC0 clock: %u -> %u kHz\n", e->khz_cur, mfc0_levels_khz[0]);
}

static void e2200_free(struct e2200 *e)
{
	if (e->lv1)
		dma_free_coherent(e->d, LV1_BYTES, e->lv1, e->lv1_dma);
	if (e->lv2)
		dma_free_coherent(e->d, LV2_POOL * LV2_BYTES, e->lv2, e->lv2_dma);
	e->lv1 = NULL;
	e->lv2 = NULL;
}

static int e2200_probe(struct s5p_mfc_dev *dev)
{
	struct platform_device *pdev = dev->plat_dev;
	struct resource *r;
	struct e2200 *e;
	unsigned int i;
	int ret, irq;

	e = devm_kzalloc(&pdev->dev, sizeof(*e), GFP_KERNEL);
	if (!e)
		return -ENOMEM;
	e->dev = dev;
	e->d = &pdev->dev;
	dev->soc_priv = e;

	r = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!r || r->start != MFC0_SFR)
		return dev_err_probe(e->d, -EINVAL, "registers are not MFC0's (%#x)\n",
				     MFC0_SFR);
	ret = exynos2200_mfc_power_ready();
	if (ret)
		return dev_err_probe(e->d, ret, "MFC0 power domain not held on\n");

	for (i = 0; i < ARRAY_SIZE(e->mmu); i++) {
		struct e2200_mmu *m = &e->mmu[i];

		m->desc = &mmu_desc[i];
		m->e = e;
		r = platform_get_resource_byname(pdev, IORESOURCE_MEM, m->desc->name);
		if (!r || r->start != m->desc->base ||
		    resource_size(r) != m->desc->size)
			return dev_err_probe(e->d, -EINVAL, "%s is not stock's %pa+%#llx\n",
					     m->desc->name, &m->desc->base,
					     (u64)m->desc->size);
		m->base = devm_ioremap_resource(e->d, r);
		if (IS_ERR(m->base))
			return PTR_ERR(m->base);
		ret = e2200_mmu_check(m);
		if (ret)
			return ret;
	}

	ret = e2200_fw_region(e);
	if (ret)
		return ret;

	/* no IOMMU in Linux: buffers below 4 GiB, seen by MFC0 at their own address */
	ret = dma_set_mask_and_coherent(e->d, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	ret = e2200_build_table(e);
	if (ret)
		goto err;

	for (i = 0; i < ARRAY_SIZE(e->mmu); i++) {
		irq = platform_get_irq_byname(pdev, e->mmu[i].desc->name);
		if (irq < 0) {
			ret = irq;
			goto err;
		}
		/* enabled from the codec's runtime resume (e2200_runtime_pm) */
		ret = devm_request_threaded_irq(e->d, irq, NULL, e2200_mmu_irq,
						IRQF_ONESHOT | IRQF_NO_AUTOEN,
						e->mmu[i].desc->name, &e->mmu[i]);
		if (ret)
			goto err;
		e->mmu[i].irq = irq;
	}

	/* s5p-mfc's single memory bank: the firmware at the bottom of MFC0's IOVA */
	dev->mem_dev[BANK_L_CTX] = dev->mem_dev[BANK_R_CTX] = e->d;
	dev->dma_base[BANK_L_CTX] = dev->dma_base[BANK_R_CTX] = MFC_IOVA_START_EXYNOS;
	dev->fw_buf.virt = e->fw_va;
	dev->fw_buf.dma = MFC_IOVA_START_EXYNOS;
	dev->fw_buf.size = FW_MEM_SIZE;
	dev->mem_virt = NULL;
	vb2_dma_contig_set_max_seg_size(e->d, DMA_BIT_MASK(32));
	e2200_dvfs_init(e);
	dev_info(e->d, "MFC0 ready: firmware at IOVA %#x, buffers below 4 GiB at their own address\n",
		 MFC_IOVA_START_EXYNOS);
	return 0;
err:
	e2200_free(e);
	return ret;
}

static void e2200_remove(struct s5p_mfc_dev *dev)
{
	struct e2200 *e = dev->soc_priv;
	unsigned int i;

	if (!e)
		return;
	/*
	 * No interrupt served from here on: the domain is detached and may
	 * go off before devres frees the handlers.
	 */
	disable_irq(dev->irq);
	for (i = 0; i < ARRAY_SIZE(e->mmu); i++)
		if (e->mmu[i].irq > 0 && !e->mmu[i].irq_off)
			disable_irq(e->mmu[i].irq);
	e2200_dvfs_exit(e);
	if (!e->wedged && (e->granted || e->mmu_on))
		e2200_stop(e);
	if (e->wedged) {
		/* a no-block SysMMU may still walk them for the accesses in flight */
		dev_warn(e->d, "MFC0 wedged: its page tables (%u KiB) kept until reboot\n",
			 (LV1_BYTES + LV2_POOL * LV2_BYTES) / 1024);
		return;
	}
	/* the SysMMUs walk the table no more: ALL_INV done, or blocked */
	e2200_free(e);
}

const struct s5p_mfc_soc_ops s5p_mfc_e2200_ops = {
	.probe = e2200_probe,
	.remove = e2200_remove,
	.load_firmware = e2200_load_firmware,
	.deinit_hw = e2200_deinit_hw,
	.src_queued = e2200_src_queued,
	.ctx_gone = e2200_ctx_gone,
	.busy = e2200_busy,
	.runtime_pm = e2200_runtime_pm,
};
