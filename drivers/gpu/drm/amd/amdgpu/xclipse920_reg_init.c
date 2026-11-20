// SPDX-License-Identifier: MIT
/*
 * Samsung Xclipse 920 (Exynos 2200): an RDNA2 GC ("Van Gogh lite", GC 10.4)
 * without IP discovery, VBIOS, PSP, SMU or SDMA, presented to amdgpu as
 * 1002:163F by drivers/pci/controller/pci-exynos2200-gpu.c.
 *
 * Register bases are Samsung's (vangogh_lite_ip_offset.h), in dwords from
 * the GC window (BAR5). GC 10.4 matches GC 10.3.0's register map except
 * for 36 registers (ring sizes, SPI config, SQ thread trace).
 *
 * Memory: like other APUs, "VRAM" is a carve-out of system DRAM, here
 * 0x88000000 + 127 MiB (no-map in the DT). The FB aperture is 16 MiB
 * aligned and extends to 0x8fffffff so that it also covers the TMR at
 * 0x8ff00000 where EL3 verified and booted the RLC/CP firmware; the VRAM
 * manager never gets that part. MC addresses equal physical ones.
 */
#include "amdgpu.h"
#include "nv.h"
#include "nbio_v2_3.h"
#include "gmc_v10_0.h"
#include "gfx_v10_0.h"
#include "soc15_common.h"

#include "gc/gc_10_3_0_offset.h"

#define XCLIPSE920_FB_BASE	0x88000000ULL
#define XCLIPSE920_VRAM_SIZE	(0x8ff00000ULL - XCLIPSE920_FB_BASE)

/* segment bases of instance 0; the other instances do not exist */
static const u32 xclipse920_gc_base[6] = { 0x00001260, 0x0000a000 };
static const u32 xclipse920_nbio_base[6] = { 0x00000000, 0x00000014, 0x00000d20,
					     0x00010400, 0x0241b000 };
static const u32 xclipse920_none[6];

/* NBIO: nbio_v2_3 minus the PCIe straps the Xclipse does not have */
static struct amdgpu_nbio_funcs xclipse920_nbio_funcs;

static u32 xclipse920_get_rev_id(struct amdgpu_device *adev)
{
	return 0;
}

static u32 xclipse920_get_memsize(struct amdgpu_device *adev)
{
	return XCLIPSE920_VRAM_SIZE >> 20;	/* MiB */
}

/* MMHUB: there is none, the GFX hub is the only VM hub */
/* HDP: none, the GPU is cache coherent with the CPU (dma-coherent) */
static void xclipse920_hdp_flush(struct amdgpu_device *adev, struct amdgpu_ring *ring)
{
}

static void xclipse920_hdp_update_clock_gating(struct amdgpu_device *adev, bool enable)
{
}

static void xclipse920_hdp_get_clock_gating_state(struct amdgpu_device *adev, u64 *flags)
{
}

static void xclipse920_hdp_init_registers(struct amdgpu_device *adev)
{
}

static const struct amdgpu_hdp_funcs xclipse920_hdp_funcs = {
	.flush_hdp = xclipse920_hdp_flush,
	.invalidate_hdp = xclipse920_hdp_flush,
	.update_clock_gating = xclipse920_hdp_update_clock_gating,
	.get_clock_gating_state = xclipse920_hdp_get_clock_gating_state,
	.init_registers = xclipse920_hdp_init_registers,
};

static u64 xclipse920_mmhub_get_fb_location(struct amdgpu_device *adev)
{
	return XCLIPSE920_FB_BASE;
}

static void xclipse920_mmhub_init(struct amdgpu_device *adev)
{
}

static int xclipse920_mmhub_gart_enable(struct amdgpu_device *adev)
{
	return 0;
}

static void xclipse920_mmhub_set_fault_enable_default(struct amdgpu_device *adev,
						      bool value)
{
}

static void xclipse920_mmhub_gart_disable(struct amdgpu_device *adev)
{
}

static int xclipse920_mmhub_set_clockgating(struct amdgpu_device *adev,
					    enum amd_clockgating_state state)
{
	return 0;
}

static void xclipse920_mmhub_get_clockgating(struct amdgpu_device *adev, u64 *flags)
{
}

static void xclipse920_mmhub_setup_vm_pt_regs(struct amdgpu_device *adev,
					      u32 vmid, u64 page_table_base)
{
}

const struct amdgpu_mmhub_funcs xclipse920_mmhub_funcs = {
	.get_fb_location = xclipse920_mmhub_get_fb_location,
	.get_mc_fb_offset = xclipse920_mmhub_get_fb_location,
	.init = xclipse920_mmhub_init,
	.gart_enable = xclipse920_mmhub_gart_enable,
	.set_fault_enable_default = xclipse920_mmhub_set_fault_enable_default,
	.gart_disable = xclipse920_mmhub_gart_disable,
	.set_clockgating = xclipse920_mmhub_set_clockgating,
	.get_clockgating = xclipse920_mmhub_get_clockgating,
	.setup_vm_pt_regs = xclipse920_mmhub_setup_vm_pt_regs,
};

int xclipse920_set_ip_blocks(struct amdgpu_device *adev)
{
	u32 i;

	adev->gfx.xcc_mask = 1;
	for (i = 0; i < HWIP_MAX_INSTANCE; ++i) {
		adev->reg_offset[GC_HWIP][i] = (u32 *)(i ? xclipse920_none : xclipse920_gc_base);
		adev->reg_offset[NBIO_HWIP][i] = (u32 *)(i ? xclipse920_none : xclipse920_nbio_base);
	}
	adev->ip_versions[GC_HWIP][0] = IP_VERSION(10, 3, 1);
	adev->ip_versions[NBIO_HWIP][0] = IP_VERSION(2, 3, 0);
	/* no IP discovery: sgpu's built-in gpu_info (vangogh_lite_gpu_info.h) */
	adev->gfx.config.max_shader_engines = 1;
	adev->gfx.config.max_sh_per_se = 1;
	adev->gfx.config.max_cu_per_sh = 6;
	adev->gfx.config.max_backends_per_se = 3;
	adev->gfx.config.max_texture_channel_caches = 4;
	adev->gfx.config.max_gprs = 1024;
	adev->gfx.config.max_gs_threads = 32;
	adev->gfx.config.gs_vgt_table_depth = 32;
	adev->gfx.config.gs_prim_buffer_depth = 1792;
	adev->gfx.config.double_offchip_lds_buf = 1;
	adev->gfx.config.num_sc_per_sh = 1;
	adev->gfx.config.num_packer_per_sc = 3;
	adev->gfx.cu_info.wave_front_size = 32;
	adev->gfx.cu_info.max_waves_per_simd = 16;
	adev->gfx.cu_info.max_scratch_slots_per_cu = 32;
	adev->gfx.cu_info.lds_size = 64;

	/* not AMD_APU_IS_VANGOGH: none of Van Gogh's SMU/VCN quirks apply */
	adev->family = AMDGPU_FAMILY_VGH;

	dev_info(adev->dev, "Xclipse 920: GRBM_CHIP_REVISION %08x GRBM_STATUS %08x GB_ADDR_CONFIG %08x\n",
		 RREG32_SOC15(GC, 0, mmGRBM_CHIP_REVISION),
		 RREG32_SOC15(GC, 0, mmGRBM_STATUS),
		 RREG32_SOC15(GC, 0, mmGB_ADDR_CONFIG));

	xclipse920_nbio_funcs = nbio_v2_3_funcs;
	xclipse920_nbio_funcs.get_rev_id = xclipse920_get_rev_id;
	xclipse920_nbio_funcs.get_memsize = xclipse920_get_memsize;
	adev->nbio.funcs = &xclipse920_nbio_funcs;
	/* no VBIOS: 25.6 MHz reference clock (sgpu, nv_get_xclk) */
	adev->clock.spll.reference_freq = 2560;
	adev->nbio.hdp_flush_reg = &nbio_v2_3_hdp_flush_reg;
	adev->hdp.funcs = &xclipse920_hdp_funcs;

	/* FB aperture over the carve-out and the TMR, MC == physical */
	WREG32_SOC15(GC, 0, mmGCMC_VM_FB_LOCATION_BASE, XCLIPSE920_FB_BASE >> 24);
	WREG32_SOC15(GC, 0, mmGCMC_VM_FB_LOCATION_TOP, XCLIPSE920_FB_TOP >> 24);
	WREG32_SOC15(GC, 0, mmGCMC_VM_FB_OFFSET, XCLIPSE920_FB_BASE >> 24);

	amdgpu_device_ip_block_add(adev, &nv_common_ip_block);
	amdgpu_device_ip_block_add(adev, &gmc_v10_0_ip_block);
	amdgpu_device_ip_block_add(adev, &xclipse920_ih_ip_block);
	amdgpu_device_ip_block_add(adev, &gfx_v10_0_ip_block);
	return 0;
}
