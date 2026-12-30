// SPDX-License-Identifier: GPL-2.0
//
// Exynos 2200 ABOX audio block (v4.0.1), driven from the AP.
//
// ABOX normally runs Samsung's "calliope" firmware on internal CA32 cores and
// the kernel only talks to it over IPC. The data path itself is plain
// memory-mapped hardware, so this driver leaves the cores off and programs it
// from the AP, as exynos990-abox.c does on the S20 FE: RDMA8 reads the PCM
// buffer, SPUS function chain 8 hands it to SIFS1 and SIFS1 feeds UAIF1, the
// DSP_A TDM bus to the two CS35L41 amps (earpiece on slot 0, loudspeaker on
// slot 1, as stock's "Left" and "Right" amps). Capture is wired the other way
// (UAIF6, the VTS serial LIF, -> NSRC4 -> WDMA4) for the microphones.
//
// v4 moved most of the SFR map against v3: the UAIFs are at 0xc00 with a
// 0x20 stride, the SPUS function chains are 16 bits each, the SIFS output
// selects and the routes 8 bits each, and the DMA buffer update bit and the
// destination width have their own registers. Offsets here are those of
// Samsung's abox_soc_4.h for CONFIG_SND_SOC_SAMSUNG_ABOX_VERSION 0x40001.
//
// Each SPUS chain carries the ID of an ASRC (SPUS_CTRL_ASRC_ID0-2). There
// are eight SPUS ASRCs (abox_soc_4.c lists SPUS_ASRC_CTRL(0..7)) and on the
// S20 FE's v3 a chain tied to one stalls while that ASRC is not set up: the
// RDMA fetches one burst and never moves again. Only the firmware sets up
// ASRCs, so playback uses chain 8 (ASRC ID 0xf on the S22) and the path is
// not started on a chain whose ASRC ID is below 8.
//
// On the S22 that was not enough: RDMA8 stalled as RDMA0 had, at its very
// first read (STATUS_ADD still at the buffer's start, RBUF_CNT 0), with
// SysMMU_AUD in bypass and silent, SYSPOWER granted and UAIF1 clocking the
// amps. Unlike the Exynos 990, whose S2MPU driver only opens PCIe windows,
// the Exynos 2200's EL2 (H-Arx) treats ABOX as a firmware subsystem: stock
// verifies the calliope image and only then asks EL2 for ABOX's stage-2
// access (abox_core.c:455-480, exynos-s2mpu.c:484-599). Until then ABOX's
// DRAM reads may be refused below the SysMMU. As a test, module parameter
// "sram" puts the playback ring in ABOX's own SRAM (the DT's "sram" region,
// by its physical address as stock's UDMA rings: abox.c:487-527, DT
// abox-udma-rd buffer-address <3 0x2136000 0x3000>), which ABOX reaches
// without the SysMMU; the CPU copies each period there from the PCM buffer.
//
// Test 6: RDMA8 stalled on the SRAM ring too, and CMU_AUD's Q-channel
// status showed SMMU_AUD S1/S2, TREX_AUD and LH_QDI_SI_D_AUD (AUD's data
// port to NOCL0) waking for it: the read leaves ABOX through the SysMMU
// (in bypass, its fault registers silent) and goes out to the NoC, SRAM or
// not. The driver now also writes stock's DYN_CLOCK_OFF defaults and each
// RDMA's stock SBANK start, and does stock's ACP step (a no-op where the
// ACP is already active, as it was in test 6).
//
// debugfs rdma8_err reads, through stock's EL3 SFR read, four words of
// ABOX's own interrupt controller: those that hold RDMA8_ERR (whether a
// stalled read came back with an error) and those that hold CA32_AXI_ERR
// and RDMA8_BUF_EMPTY. Nothing else is read that way.
//
// Test 8: no RDMA8_ERR either; the read is held, not refused, from DRAM and
// from SRAM alike, as EL2's S2MPU would hold ABOX until its firmware is
// verified. fw_grant=1 does stock's firmware step at probe (see fw_grant)
// and nothing else of the firmware's: the CA32 cores stay off. That is the
// one exception to "nothing is written at probe" below.
//
// Test 9: EL2 verified the image and granted the stage 2 (both HVCs 0) and
// RDMA8 still stalled at its first read. On v4.0.1 the DMAs may reach
// memory through the CA32 cluster's ACP: SysMMU_AUD's port is named "ABOX
// (CA32_0)" on the S22 (stock DT) and "ABOX" on the S20 FE, only the S22's
// DT has an ACP control (samsung,sys_acp_con), and stock v4.0.1 alone
// keeps CCLK_ACP's Q-channel disabled while it makes the ACP inactive. Two
// test parameters: acp_qch (that Q-channel disabled while the path is up)
// and buf_update (v4's BUF_UPDATE strobed at prepare, as the S20 FE does
// in its v3 CTRL0).
//
// Test 10: acp_qch and buf_update changed nothing, and the stall is the
// ACP's: the DMAs' reads wait on the CA32 cluster, which is not powered.
// So the firmware itself is booted, once per phone boot, from debugfs
// "firmware" ("boot", later "stop"), as stock's cold abox_enable() does it
// (abox.c:3357-3435) after the fw_grant step at probe: SysMMU_AUD gets a page
// table with exactly stock's mappings (abox.c:4019-4054, the PCM buffers at
// stock's IOVAs at prepare) and stock's v8 enable (samsung-iommu.c:211-247),
// ABOX's GIC stock's three init writes and the watchdog's route (only those
// EL3 writes, see abox_el3_writesfr()), the DRAM image calliope_dram.bin
// goes to the reserved region, the IPC queues get their lengths, and the
// three CA32 cores are powered. BOOT_DONE is waited for 2 s (stock 500 ms;
// the cores run at CMU_TOP's 77.9 MHz here, not stock's DVFS gear). From the
// first write on, the module and the AUD power helper stay loaded and AUD on
// until reboot: there is no core power-off (stock has none either), and a
// boot or stop that fails leaves everything as it is, with no further write.
//
// Test 11 played both tones that way. Test 12 adds the microphones (bundle
// 13): the S22 has no codec, its three digital microphone pads sit in the
// VTS block (pins gpv0-0..5) and stock records them through the "serial
// LIF" (SLIF v1.1.2, 0x18f50000) and the three DMIC_AUD decimators
// (0x18f60000, 0x18f70000, 0x18f80000) in AUD, which clock UAIF6 as its
// provider (stock DT link uaif6: dsp_a, bitclock-inversion, codec
// vts_s_lif). This driver has them as a third DAI, "abox-slif", the codec
// of the card's capture link, and replays stock's slif_soc.c sequence:
// startup (slif_soc.c:1382-1464), hw_params (:1181-1380), mute_stream
// (slif.c:131-141 -> slif_soc_dma_en(), slif_soc.c:1525-1705) and shutdown
// (:1466-1512), with the CMU_VTS dividers through the clock framework, the
// CMU_AUD muxes and dividers as abox_cmu_set() writes, and the microphone
// bias, the main PMIC's LDO26 (stock DT "vdd_ldo26", MICBIAS1-3-supply of
// the sound node), through the ACPM firmware as stock's s2mps25 regulator
// driver switches it. Stock's VTS firmware is not involved: SLIF only
// takes vts_set_sel_pad(), vts_clk_aud_set_rate() and vts_pad_retention()
// from it, three register writes and two rates. Capture needs Calliope
// running, as playback does.
//
// Without a boot, nothing is written at probe. The AUD power domain and its
// TrustZone setup belong to the bootloader here: reading a block whose
// domain is off freezes the SoC, so the PMU's AUD status is checked before
// every access and the driver refuses to load (or to power the path up)
// while it is off. Without the firmware the DMAs use physical addresses
// below 4 GiB, which needs SysMMU_AUD in bypass; the probe refuses a SysMMU
// left translating.

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/ctype.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/sched/clock.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

/* PMU (samsung,pmu-syscon): the AUD power domain */
#define PMU_AUD_CONFIGURATION		0x1880
#define PMU_AUD_STATUS			0x1884
#define PMU_AUD_STATUS_ON		BIT(0)
#define PMU_AUD_OPTION			0x188c
#define PMU_AUD_PAD			0x18a0	/* bit 11: pads out of retention */

/* CMU_AUD */
#define CMU_PLL_CON0_AUD		0x0100
#define CMU_PLL_CON3_AUD		0x010c
#define CMU_AUDIF0_USER			0x0600	/* PLL_CON0_MUX_CLKCMU_AUD_AUDIF0_USER */
#define CMU_AUDIF1_USER			0x0610
#define CMU_CPU_USER			0x0620
#define CMU_NOC_USER			0x0630
#define CMU_USER_MUX_SEL		BIT(4)	/* 1: CMU_TOP's clock, 0: the oscillator */
#define CMU_BUSY			BIT(16)
#define CMU_MUX_NOC			0x100c
#define CMU_MUX_UAIF(x)			(0x1020 + 4 * (x))
#define CMU_MUX_SEL			GENMASK(2, 0)
#define CMU_MUX_UAIF_AUDIF0		1	/* MUX_CLKCMU_AUD_AUDIF0_USER: 48 kHz family */
#define CMU_DIV_NOC			0x1828
#define CMU_DIV_UAIF(x)			(0x1840 + 4 * (x))
#define CMU_DIV_RATIO			GENMASK(8, 0)
#define CMU_GATE_ABOX_ACLK		0x2000
#define CMU_GATE_MANUAL			BIT(20)
#define CMU_GATE_CG_VAL			BIT(21)
#define CMU_GATE_SMMU_APB		0x2050	/* AD_APB_SMMU_AUD PCLKM */
#define CMU_GATE_SMMU_S1		0x2180	/* SMMU_AUD CLK_S1 */
#define CMU_QCH_ABOX_ACLK		0x3080
#define CMU_GATE_SYSREG			0x2188	/* SYSREG_AUD PCLK */
#define CMU_GATE_ABOX_ACLK_IRQ		0x2004	/* ABOX's GIC (cmucal-sfr.c:907) */

/*
 * The microphones (test 12). Every offset, field and value from stock:
 * "slif.h" = sound/soc/samsung/slif/slif.h for SLIF v1.1.2
 * (CONFIG_SND_SOC_SAMSUNG_SLIF_VERSION=0x10102, s5e9925_defconfig:4740),
 * "cmucal" = drivers/soc/samsung/cal-if/s5e9925/cmucal/cmucal-sfr.c.
 */
/* SERIAL_LIF, "slif" 0x18f50000 (stock DT vts_s_lif reg "sfr") */
#define SLIF_CTRL			0x100	/* slif.h:40 */
#define SLIF_CTRL_MASTER_IF_EN		BIT(0)	/* slif.h:108-109 */
#define SLIF_CTRL_SPU_EN		BIT(8)	/* slif.h:114-115 */
#define SLIF_CONFIG_MASTER		0x104	/* slif.h:42 */
#define SLIF_CONFIG_SLAVE		0x108	/* slif.h:43 */
#define SLIF_CFG_OP_C			GENMASK(2, 0)	/* channels - 1, slif.h:167-168 (v1.1.2) */
#define SLIF_CFG_OP_D			GENMASK(4, 3)	/* 1: 16 bit, slif.h:164-165 */
#define SLIF_CFG_WS_POLAR		BIT(8)	/* slif.h:161-162 */
#define SLIF_CFG_BCLK_POLAR		BIT(24)	/* slif.h:152-153 */
#define SLIF_CONFIG_DONE		0x10c	/* slif.h:45 */
#define SLIF_DONE_ALL			BIT(0)	/* slif.h:234-236 */
#define SLIF_DONE_MASTER		BIT(4)	/* slif.h:237-239 */
#define SLIF_SAMPLE_PCNT		0x110	/* slif.h:47 */
#define SLIF_INPUT_EN			0x114	/* slif.h:48 */
#define SLIF_INPUT_EN_012		GENMASK(2, 0)	/* EN0-2, slif.h:247-256 */
#define SLIF_VOL_SET(x)			(0x118 + 4 * (x))	/* slif.h:50-52 */
#define SLIF_VOL_CHANGE(x)		(0x128 + 4 * (x))	/* slif.h:54-56 */
#define SLIF_CHANNEL_MAP		0x138	/* slif.h:58, 4 bits per output channel */
#define SLIF_CHANNEL_MAP_PAIR		GENMASK(7, 0)	/* output channels 0 and 1 */
#define SLIF_CHANNEL_MAP_FIRST		0x10	/* the reset map's: inputs 0 and 1 */
#define SLIF_VOL_DEFAULT		0x00800000	/* slif.c:896-899, stock's regmap default */
#define SLIF_VOL_CHANGE_DEFAULT		0x00000001	/* slif.c:900-903 */
#define SLIF_DBG_INFO0			0x150
#define SLIF_DBG_INFO1			0x154
#define SLIF_NR_DMIC			3	/* SLIF_DMIC_AUD_NUM, slif.h:402 */
/* DMIC_AUD0-2 (stock DT vts_s_lif reg "dmic_aud0-2"), slif.h:374-405 */
#define DMIC_AUD_ENABLE			0x0
#define DMIC_AUD_ENABLE_ON		0xa0030000	/* slif_soc.c:296-299 (v1.1.2) */
#define DMIC_AUD_CONTROL		0x4
#define DMIC_AUD_CONTROL_SYS_SEL	GENMASK(14, 12)
#define DMIC_AUD_CONTROL_DEFAULT	0x8c6300cc	/* SLIF_DEFAULT_CONTROL_DMIC_AUD */
#define DMIC_AUD_GAIN_MODE		0x8
#define DMIC_AUD_GAIN_MODE_DEFAULT	0x1717
#define DMIC_AUD_MAX_SCALE_GAIN		0x10
#define DMIC_AUD_MAX_SCALE_GAIN_DEFAULT	0x85
/* 48K_16 in slif_clk_table.c:77-86: AUD 12.288 MHz, DIV2 3.072 MHz, LIF 6.144 MHz / 8 ch, SYS_SEL 0 */
#define SLIF_RATE			48000
#define SLIF_DMIC_AUD_RATE		12288000UL
#define SLIF_DMIC_DIV2_RATE		3072000UL
#define SLIF_LIF_8CH_RATE		6144000UL
#define SLIF_SYS_SEL			0
/* vts_clk_aud_set_rate(5), vts_res.c:394-411 */
#define VTS_DMIC_IF_RATE		6144000UL
#define VTS_DMIC_SYNC_RATE		3072000UL
#define VTS_DMIC_SRC_RATE		73728000UL	/* slif_soc.c:1409 */
/* SYSREG_VTS, "vts-sysreg" 0x15310000 (stock DT vts reg "sfr"), vts_res.c:353-387 */
#define VTS_SEL_PDM			0x940
#define VTS_SEL_PDM_REQ			0x944
#define VTS_SEL_PAD_AUD			0x1010
/* SYSREG_AUD + 0x520 = 7, both ways: abox_write_sysreg(0x7, 0x520), slif_soc.c:1603-1604 */
#define SYSREG_AUD_SLIF_SEL		0x0520
#define SYSREG_AUD_SLIF_SEL_VAL		0x7
/* CMU_AUD */
#define CMU_DMIC0_USER			0x0640	/* UMUX_CLKVTS_AUD_DMIC0, cmucal:375 */
#define CMU_DMIC1_USER			0x0650	/* UMUX_CLKVTS_AUD_DMIC1, cmucal:377 */
#define CMU_MUX_SERIAL_LIF		0x1018	/* cmucal:139 */
#define CMU_MUX_SERIAL_LIF_AUDIF0	1	/* MUX_CLKCMU_AUD_AUDIF0_USER, 73.728 MHz */
#define CMU_DIV_SERIAL_LIF		0x1838	/* cmucal:596 */
#define CMU_MUX_UAIF_IOCLK		4	/* IOCLK_AUDIOCDCLK6 for UAIF6, cmucal-node.c:307-316 */
#define CMU_GATE_SLIF_ACLK		0x215c	/* cmucal:1045 */
#define CMU_GATE_SLIF_BCLK		0x2160	/* cmucal:1044 */
#define CMU_GATE_SLIF_CCLK		0x2164	/* cmucal:1040 */
#define CMU_GATE_SLIF_PCLK		0x2168	/* cmucal:1055 */
#define CMU_GATE_DMIC_CLK(n)		(0x2074 + 0xc * (n))	/* cmucal:1047-1052 */
#define CMU_GATE_DMIC_DIV2(n)		(0x2078 + 0xc * (n))
#define CMU_GATE_DMIC_PCLK(n)		(0x207c + 0xc * (n))	/* cmucal:1056-1058 */
#define CMU_GATE_SLIF_RSTN		0x20fc	/* RSTNSYNC_CLK_AUD_SERIAL_LIF, cmucal:1042 */
#define CMU_GATE_SLIF_RSTN_SR		0x213c	/* RSTNSYNC_SR_CLK_AUD_SERIAL_LIF, cmucal:1069 */
/* CMU_VTS, "vts-cmu" 0x15300000, read only here (mainline's clk-exynos2200 owns it) */
#define VTS_CMU_DMIC_USER		0x0620	/* bit 4: 1 = CMU_TOP's VTS_DMIC, cmucal:547 */
#define VTS_CMU_MUX_DMIC_PAD		0x100c	/* bit 0: 1 = DMIC_USER, cmucal:354 */
#define VTS_CMU_MUX_AUD_DMIC1		0x1000
#define VTS_CMU_DIV_AUD_DMIC0		0x1800
#define VTS_CMU_DIV_AUD_DMIC1		0x1804
#define VTS_CMU_DIV_DMIC_IF		0x1814
#define VTS_CMU_DIV_DMIC_IF_DIV2	0x1818
#define VTS_GATE_AUD_DMIC0		0x2000	/* cmucal:2885 */
#define VTS_GATE_AUD_DMIC1		0x2004	/* cmucal:2884 */
#define VTS_GATE_GLUE_DMIC_AUD_DIV2	0x2128	/* cmucal:2886 */
#define VTS_GATE_GLUE_PAD_CLK(n)	(0x212c + 4 * (n))	/* cmucal:2866-2868 */
#define VTS_GATE_SYSREG			0x213c	/* cmucal:2869 */
#define VTS_GATE_GPIO			0x2090	/* GPIO_VTS PCLK, cmucal:2851 */
#define VTS_CMU_SIZE			0x2140	/* the highest register read: 0x213c */
/* PMU: the VTS power domain (flexpmu_cal_local_s5e9925.h:2350-2351) and its pads */
#define PMU_VTS_STATUS			0x3084
#define PMU_VTS_STATUS_ON		BIT(0)
#define PMU_VTS_PAD			0x30a0	/* PAD_RETENTION_VTS_OPTION, vts_soc_v2.h:158 */
#define PMU_VTS_PAD_RELEASE		BIT(11)	/* vts_pad_retention(false), vts_soc_v2.c:93-99 */
/* the VTS pin controller's gpv0 bank ("vts-pins" 0x15320000), exynos850 bank type */
#define GPV0_CON			0x00	/* 4 bits a pin */
#define GPV0_PUD			0x08	/* 4 bits a pin */
#define GPV0_CONPDN			0x10	/* 2 bits a pin */
#define GPV0_MASK4			GENMASK(23, 0)	/* gpv0-0..5 */
#define GPV0_MASK2			GENMASK(11, 0)
/*
 * The microphone bias: LDO26 of the main PMIC, S2MPS25. Stock DT (the
 * phone's own, dt-r0s.dts:23520-23528, and every r0s board revision in
 * Samsung's source, r0s_eur_openx_w01_r19..r27.dts): LDO26 regulator-name
 * "vdd_ldo26", 1.6-1.9 V, regulator-initial-mode 3, not always-on, and its
 * only consumers MICBIAS1/2/3-supply of the sound node (samsung,rainbow-
 * prince, dt-r0s.dts:10395/10397/10403), DAPM supplies of DMIC1-3
 * (rainbow_prince.c:298-301, routes in the DT). Register: LDO26M_CTRL 0xd2
 * (s2mps25-regulator.h:334), VSEL [5:0] = 1.5 V + 12.5 mV steps (:549-550,
 * 560), enable [7:6] (:565-566); on = initial-mode 3 << 6 = 0xc0
 * (s2mps25_regulator.c:88-112, 1449-1452), s2m_enable() an update of
 * those two bits (:115-122), s2m_disable_regmap() the same with 0 (:124-
 * 135). Reached as stock does, through ACPM only: exynos_acpm_update_reg()
 * on the s2mps25mfd's channel (acpm-ipc-channel 2, dt-r0s.dts) with the
 * PMIC1 block's address 5 and speedy channel 0 (s2mps25_core.c:35, 45,
 * 140-152; s2mps25->i2c = pmic1, s2mps25_regulator.c:1437); mainline's
 * s2mps25-acpm.c uses the same (S2MPS_ACPM_CHAN 2, S2MPS_TYPE_PM1 5, sid 0,
 * ldo26m at 0xd2).
 */
#define S2MPS25_ACPM_CHAN		2
#define S2MPS25_TYPE_PM1		0x05
#define S2MPS25_SID			0
#define S2MPS25_LDO26M_CTRL		0xd2
#define S2MPS25_LDO_ENABLE		GENMASK(7, 6)
#define S2MPS25_LDO_ON			0xc0
#define S2MPS25_LDO_VSEL		GENMASK(5, 0)
#define S2MPS25_LDO_UV(v)		((unsigned int)(1500000 + 12500 * ((v) & S2MPS25_LDO_VSEL)))
#define MICBIAS_MIN_UV			1600000
#define MICBIAS_MAX_UV			1900000

/*
 * ABOX's own interrupt controller (stock DT abox-gic@18cf0000, "gicd" at
 * 0x18cf1000). On this SoC stock reaches it only through EL3:
 * is_secure_gic() is true for any product ID but two older ones
 * (abox_util.c:139-165) and gicd_xreadl() then uses exynos_smc_readsfr()
 * (abox_gic.c:80-104; include/soc/samsung/exynos-smc.h:26,127-129,
 * 266-275). RDMA8_ERR is its interrupt 132 in the v4.0.1 list
 * (abox_soc_4.h:1849-1990): word 4, bit 4 of the GICv2 pending
 * (GIC_DIST_PENDING_SET 0x200) and active (GIC_DIST_ACTIVE_SET 0x300)
 * registers. CA32_AXI_ERR (IRQ_CA32_0 + 8, 40) and RDMA8_BUF_EMPTY
 * (IRQ_RDMA0_BUF_EMPTY + 8, 60) share word 1, bits 8 and 28: an error
 * answer on the CA32's own AXI port, and the RDMA asking for data. Only
 * those four words are read, only from debugfs.
 */
#define ABOX_GICD_PHYS			0x18cf1000
#define ABOX_IRQ_CA32_AXI_ERR		40
#define ABOX_IRQ_RDMA8_BUF_EMPTY	60
#define ABOX_IRQ_RDMA8_ERR		132
#define ABOX_GICD_ISPENDR(i)		(ABOX_GICD_PHYS + 0x200 + 4 * ((i) / 32))
#define ABOX_GICD_ISACTIVER(i)		(ABOX_GICD_PHYS + 0x300 + 4 * ((i) / 32))
#define SMC_CMD_REG			(-101)
/*
 * Stock's SMC_REG_ID_SFR_R(): (0x3 << 30), an int, ORed with an unsigned
 * long, so the class bits are sign-extended into bits 63:30; the same
 * value is passed here (0xffffffffc633c484 for 0x18cf1210).
 */
#define SMC_REG_ID_SFR_R(addr)		(GENMASK(63, 30) | ((addr) >> 2))

/*
 * The firmware step's constants, all from stock:
 *  - the image: calliope_sram.bin, fw-id 0, area 0 (SRAM), offset 0 (stock
 *    DT abox-firmware-sram0, dt-r0s.dts:2229-2234), at ABOX's SRAM, "sram"
 *    0x02100000, 0x40000 bytes (stock DT abox reg-names and reg,
 *    dt-r0s.dts:2051,2069); fw_phys_base = sram_phys + offset
 *    (abox_core.c:446); SRAM_FIRMWARE_SIZE 0x40000 (abox.h:36,
 *    CONFIG_SND_SOC_SAMSUNG_ABOX_SRAM_SIZE) is cleared first (abox_core.c:544)
 *  - the subsystem: "ABOX", index 2 of the S2MPU node's subsystem-names
 *    (dt-r0s.dts:17226), found by name as exynos-s2mpu.c:507-512 does
 *  - HVC_FID_VERIFY_SUBSYSTEM_FW = HVC_FID_BASE 0xc6000000 + 0x110 and
 *    HVC_FID_REQUEST_FW_STAGE2_AP = + 0x111 (exynos-hvc.h:17,34,35), made
 *    as exynos_hvc() makes them: arm_smccc_hvc(fid, a1, a2, a3, a4, 0, 0,
 *    0) and a0 returned (exynos-hvc.h:71-82)
 *  - verify: x1 = fw_id << SUBSYSTEM_FW_NUM_SHIFT (32) | index <<
 *    SUBSYSTEM_INDEX_SHIFT (0) (exynos-s2mpu.h:20-21, exynos-s2mpu.c:
 *    527-532), x2 = fw_phys_base, x3 = fw_bin_size = the file's size, x4 =
 *    ALIGN(fw_mem_size, SZ_4K) with fw_mem_size = the file's size
 *    (abox_core.c:446-448,465-467); fw_bin_size a multiple of 4 bytes
 *    (exynos-s2mpu.c:477-478)
 *  - request: x1 = index, x2-x4 = 0 (exynos-s2mpu.c:586-587)
 */
#define ABOX_FW_NAME			"calliope_sram.bin"
#define ABOX_FW_ID			0
#define ABOX_FW_SRAM_PHYS		0x02100000
#define ABOX_FW_SRAM_SIZE		SZ_256K
#define S2MPU_SUBSYS_ABOX		2
#define HVC_FID_VERIFY_SUBSYSTEM_FW	0xc6000110
#define HVC_FID_REQUEST_FW_STAGE2_AP	0xc6000111
#define SUBSYSTEM_FW_NUM_SHIFT		32
#define SUBSYSTEM_INDEX_SHIFT		0

/*
 * SYSREG_AUD CA32_CON1, AINACT: the CA32's ACP port inactive. Stock DT
 * samsung,sys_acp_con = <0x404 0x10000>; abox_control_acp() (abox.c:
 * 2517-2532) clears it in abox_enable() (abox.c:3371) and sets it again in
 * abox_disable() (abox.c:3449).
 */
#define SYSREG_CA32_STATUS		0x0400
#define SYSREG_CA32_CON1		0x0404
#define SYSREG_CA32_AINACT		BIT(16)

/*
 * CMU_TOP's gates for the clocks it sends AUD ("top-gates", 0x1a322000):
 * mainline's clk-exynos2200 puts them in manual mode at boot but has no gate
 * clocks for them, so they stay as S-Boot left them. A NOC gate held off
 * leaves AUD's bus without a clock, and reading CMU_AUD would freeze.
 */
#define TOP_GATE_AUD_AUDIF0		0x10
#define TOP_GATE_AUD_CPU		0x20
#define TOP_GATE_AUD_NOC		0x28

/* CMU_TOP's DIV_CLKCMU_AUD_AUDIF0, as S-Boot leaves it: 384 kHz * 96 * 2 */
#define AUD_AUDIF0_RATE			73728000UL

/* ABOX SFR (v4.0.1) */
#define ABOX_IP_INDEX			0x0000
#define ABOX_IP_INDEX_VAL		0x41424f58	/* "ABOX" */
#define ABOX_VERSION			0x0004
#define ABOX_SYSPOWER_CTRL		0x0010
#define ABOX_SYSPOWER_ON		BIT(0)	/* bit 16 is EXT_INTRRUPT_MASK: kept */
#define ABOX_SYSPOWER_STATUS		0x0014
/* abox.c:76,1080-1102: SYSPOWER_STATUS follows CTRL within 10 ms */
#define ABOX_SYSPOWER_WAIT_US		10000
#define ABOX_DYN_CLOCK_OFF		0x0030
#define ABOX_DYN_CLOCK_OFF1		0x0034
#define ABOX_DYN_CLOCK_OFF2		0x0038
/*
 * Stock writes these at every probe and restores them at every enable
 * (reg_default_evt1, abox_soc_4.c:959-962, through apply_patch(),
 * abox_soc_4.c:1511-1535, from abox_soc.c:72). Test 7 read the reset
 * values 0xffffffff, 0xffffffff and 0x000003ff, which stock never runs.
 */
#define ABOX_DYN_CLOCK_OFF_DEFAULT	0x00000006
#define ABOX_DYN_CLOCK_OFF1_DEFAULT	0x10000000
#define ABOX_DYN_CLOCK_OFF2_DEFAULT	0x00000000
#define ABOX_QCHANNEL_DISABLE		0x0048
#define ABOX_QCH_BCLK_UAIF(x)		BIT(2 + (x))
/*
 * Bit x is enum qchannel x (abox.h:322-340, abox_soc_4.h:61-66); 21 is
 * ABOX_CCLK_ACP. Stock v4.0.1 sets it before abox_disable() makes the ACP
 * inactive and clears it at the end of abox_disable() (abox_early_cleanup()
 * and abox_cleanup(), abox.c:3298-3346, called at abox.c:3448 and 3466).
 */
#define ABOX_QCH_CCLK_ACP		BIT(21)
#define ABOX_ROUTE_CTRL0		0x0060	/* UAIF0-3 SPK, 8 bits each */
#define ABOX_ROUTE_UAIF_SPK(x)		(0xf << (8 * (x)))
#define ABOX_ROUTE_SIFS1		2
#define ABOX_ROUTE_CTRL_NSRC(x)		(0x0070 + 4 * ((x) / 4))
#define ABOX_ROUTE_NSRC(x)		(0x1f << (8 * ((x) % 4)))
#define ABOX_ROUTE_NSRC_UAIF(x)		(8 + (x))
/* SPUS function chains, 16 bits each, two per register */
#define ABOX_SPUS_CTRL_FC(x)		(0x0200 + 4 * ((x) / 2))
#define ABOX_FC_SHIFT(x)		(16 * ((x) % 2))
#define ABOX_FC_CHAIN			GENMASK(15, 0)
#define ABOX_FC_OUT			GENMASK(4, 1)	/* 1: SIFS0 (MIXP), n << 1: SIFSn */
#define ABOX_FC_OUT_SIFS1		(1 << 1)
#define ABOX_FC_IN			GENMASK(6, 5)	/* 0: RDMA */
/* SIFS1-4 in SEL0, SIFS5-6 in SEL1, 8 bits each: the SPUS output they take */
#define ABOX_SPUS_SIFS_SEL(n)		(0x0240 + 4 * (((n) - 1) / 4))
#define ABOX_SIFS_SEL_SHIFT(n)		(8 * (((n) - 1) % 4))
#define ABOX_SIFS_SEL			0xf
#define ABOX_SPUS_SIFS_CH_CTRL0		0x0264
#define ABOX_SPUS_CTRL_FLUSH		0x0270
/* the ASRC of each SPUS chain, 4 bits at an 8-bit stride, four per register */
#define ABOX_SPUS_ASRC_ID(x)		(0x0280 + 4 * ((x) / 4))
#define ABOX_ASRC_ID_SHIFT(x)		(8 * ((x) % 4))
#define ABOX_ASRC_ID			0xf
#define ABOX_NR_SPUS_ASRC		8
#define ABOX_SPUS_SIFS_CH_SEL0		0x0290
#define ABOX_SPUS_SIFS_CNT(n)		(0x02a0 + 4 * (n))
#define ABOX_SPUS_LATENCY_CTRL0		0x02d0
#define ABOX_SPUS_LATENCY_CTRL1		0x02d4
#define ABOX_SPUS_SBANK_RDMA(x)		(0x0300 + 4 * (x))
/* SPUM function chains, 16 bits each: OUT [3] (0: WDMA), ASRC [0] */
#define ABOX_SPUM_CTRL_FC(x)		(0x0400 + 4 * ((x) / 2))
#define ABOX_SPUM_SBANK_NSRC(x)		(0x0500 + 4 * (x))

#define ABOX_UAIF_CTRL0(x)		(0x0c00 + 0x20 * (x))
#define ABOX_UAIF_SPK_ENABLE		BIT(0)
#define ABOX_UAIF_MIC_ENABLE		BIT(1)
#define ABOX_UAIF_MODE_PROVIDER		BIT(2)
/* FIFO start levels 8/8, SPK FIFO difference 1, DATA_MODE: as stock's 0x01880014 */
#define ABOX_UAIF_CTRL0_RESET		0x01880010
#define ABOX_UAIF_CTRL1(x)		(0x0c04 + 0x20 * (x))
#define ABOX_UAIF_FORMAT		GENMASK(28, 24)
#define ABOX_UAIF_BCLK_POLARITY		BIT(23)
#define ABOX_UAIF_WS_MODE		BIT(22)
#define ABOX_UAIF_WS_POLAR		BIT(21)
#define ABOX_UAIF_SLOT_MAX		GENMASK(20, 18)
#define ABOX_UAIF_SBIT_MAX		GENMASK(17, 12)
#define ABOX_UAIF_VALID_STR		GENMASK(11, 6)
#define ABOX_UAIF_VALID_END		GENMASK(5, 0)
#define ABOX_UAIF_CTRL2(x)		(0x0c08 + 0x20 * (x))
#define ABOX_UAIF_SPK_VOL_FACTOR(x)	(0x0c0c + 0x20 * (x))
#define ABOX_UAIF_STATUS(x)		(0x0c1c + 0x20 * (x))

#define ABOX_RDMA(x)			(0x1000 + 0x100 * (x))
#define ABOX_WDMA(x)			(0x3000 + 0x100 * (x))
#define ABOX_DMA_CTRL			0x00
#define ABOX_DMA_ENABLE			BIT(0)
#define ABOX_DMA_DUMMY_START		BIT(1)
#define ABOX_DMA_BUF_TYPE		BIT(4)	/* 0: DRAM */
#define ABOX_DMA_FORMAT			GENMASK(12, 8)	/* (ch - 1) | (bytes - 1) << 3 */
#define ABOX_DMA_PACKED			BIT(14)
#define ABOX_DMA_AUTO_FADE_IN		BIT(15)
#define ABOX_DMA_FUNC			GENMASK(18, 16)
#define ABOX_DMA_BURST_LEN		GENMASK(22, 19)
#define ABOX_DMA_SYNC_MODE		BIT(24)
#define ABOX_DMA_AXCACHE		GENMASK(31, 28)
#define ABOX_DMA_BUF_CTRL		0x04
#define ABOX_DMA_BUF_UPDATE		BIT(0)	/* write-only */
#define ABOX_DMA_BUF_STR		0x08
#define ABOX_DMA_BUF_END		0x0c
#define ABOX_DMA_BUF_OFFSET		0x10
#define ABOX_DMA_STR_POINT		0x14
#define ABOX_DMA_VOL_FACTOR		0x18
#define ABOX_DMA_VOL_CHANGE		0x1c
#define ABOX_DMA_SBANK_LIMIT		0x20
#define ABOX_DMA_BIT_CTRL		0x24
#define ABOX_DMA_DST_BIT_WIDTH		GENMASK(17, 16)	/* bytes - 1 */
#define ABOX_DMA_STATUS			0x30
#define ABOX_DMA_PROGRESS		BIT(31)
#define ABOX_DMA_RBUF_OFFSET		GENMASK(27, 20)	/* the period being moved */
#define ABOX_DMA_RBUF_CNT		GENMASK(19, 0)
#define ABOX_DMA_STATUS_ADD		0x38
/*
 * Stock's values, written at every probe (abox_soc.c:72, apply_patch(),
 * abox_soc_4.c:931-957): burst length 4, AXCACHE 0xb (RDMA) / 0x7 (WDMA).
 * The S22's reset value is 0xf0200000 (AXCACHE 0xf), which stock never runs.
 */
#define ABOX_RDMA_CTRL_DEFAULT		0xb0200000
#define ABOX_WDMA_CTRL_DEFAULT		0x70200000
#define ABOX_NR_RDMA			12
#define ABOX_NR_WDMA			12

/* SysMMU_AUD (v8), read only: MMU_CTRL bit 0 is translation on */
#define SYSMMU_CTRL			0x0000
#define SYSMMU_CFG			0x0004
#define SYSMMU_STATUS			0x0008
#define SYSMMU_VERSION			0x0034
#define SYSMMU_CTRL_ENABLE		BIT(0)
/* samsung-iommu.c:42-60, samsung-iommu.h:196-215, samsung-iommu-fault.c:31 */
#define SYSMMU_INT_STATUS		0x0060
#define SYSMMU_FAULT_VA			0x0070
#define SYSMMU_FAULT_INFO		0x0078
#define SYSMMU_CAPA1			0x0874
#define SYSMMU_CAPA1_VCR		BIT(14)
#define SYSMMU_VM_FAULT_VA		0x1000
#define SYSMMU_VM_FAULT_INFO		0x1004
#define SYSMMU_CTRL_VM0			0x8000
#define SYSMMU_CFG_VM0			0x8004

/*
 * SysMMU_AUD's v8 enable and TLB maintenance, written only by the firmware
 * boot: stock's samsung-iommu.c:28-35 (TLB_CFG/MATCH), :49-55 (the VM
 * register set: FLPT_BASE, ALL_INV, RANGE_INV and its start and end),
 * samsung-iommu.h:204-235 and samsung-iommu-fault.c:31-35 (INT_CLEAR, the
 * fault's R/W bit). VM0 only: stock's vmid_mask defaults to 1 and the S22's
 * DT gives none (dt-r0s.dts:4560-4573).
 */
#define SYSMMU_INT_CLEAR		0x0064
#define SYSMMU_CAPA0			0x0870
#define SYSMMU_CAPA0_CAPA1		BIT(11)
#define SYSMMU_CAPA0_NUM_VM		GENMASK(19, 16)
#define SYSMMU_CAPA1_NO_BLOCK		BIT(15)
#define SYSMMU_CAPA1_NUM_TLB		GENMASK(11, 4)
#define SYSMMU_TLB_CFG(n)		(0x2000 + 0x20 * (n) + 0x4)
#define SYSMMU_TLB_MATCH_CFG(n)		(0x2000 + 0x20 * (n) + 0x8)
#define SYSMMU_TLB_MATCH_ID(n)		(0x2000 + 0x20 * (n) + 0x14)
#define SYSMMU_TLB_CFG_MASK		(GENMASK(7, 5) | GENMASK(3, 2) | BIT(1))
#define SYSMMU_TLB_MATCH_CFG_MASK	(GENMASK(31, 16) | GENMASK(9, 8))
#define SYSMMU_CFG_QOS_OVERRIDE		BIT(11)
#define SYSMMU_CFG_QOS			GENMASK(10, 7)
#define SYSMMU_FLPT_BASE_VM0		0x800c
#define SYSMMU_ALL_INV_VM0		0x8010
#define SYSMMU_RANGE_INV_VM0		0x8018
#define SYSMMU_RANGE_START_VM0		0x8020
#define SYSMMU_RANGE_END_VM0		0x8024
#define SYSMMU_CTRL_VM_FAULT_STALL	BIT(3)
#define SYSMMU_FAULT_WRITE		BIT(20)
/*
 * What the boot expects to find, refusing anything else: the values tests
 * 9 and 10 read (bypass with INT_ENABLE and RESP_SLAVE_ERROR set, VM0 off,
 * no fault), and for CAPA0 the CAPA1 bit and at least one VM, as stock's
 * samsung-iommu.c:1191-1204 reads it.
 */
#define SYSMMU_VERSION_AUD		0x80400000
#define SYSMMU_CAPA1_AUD		0x0000e061
#define SYSMMU_CTRL_AUD_BYPASS		0x00000024
#define SYSMMU_CFG_AUD			0x00000000
#define SYSMMU_CFG_VM0_AUD		0x00020000
/* stock DT sysmmu@0x18D50000: qos 0xf, default_tlb 0, sysmmu,tlb_property */
#define SYSMMU_AUD_QOS			0xf
static const struct { u32 index, cfg, match_cfg, match_id; } sysmmu_aud_tlb[] = {
	{ 1, 0, 0x300, 0xf0003 },
	{ 2, 0, 0x300, 0xf0004 },
	{ 3, 0, 0x300, 0xf0005 },
	{ 4, 0, 0x200, 0xf0007 },
	{ 5, 0, 0x200, 0xf0008 },
};

/*
 * The page table, as stock's samsung-iommu.h:136-181 and samsung-iommu.c:
 * 538-675 build it: 4096 first-level entries of 1 MiB, 256 second-level
 * entries of 4 KiB, an entry being the address >> 4 with the type in its low
 * bits; prot 0 as stock's abox_iommu_map() (abox.c:1176): no attribute bit.
 */
#define SYSMMU_LV1_ENTRIES		4096
#define SYSMMU_LV2_ENTRIES		256
#define SYSMMU_LV1_BYTES		(SYSMMU_LV1_ENTRIES * 4)
#define SYSMMU_LV2_BYTES		(SYSMMU_LV2_ENTRIES * 4)
#define SYSMMU_LV2_POOL			32
#define SYSMMU_FLAG_MASK		3
#define SYSMMU_SECT_FLAG		2
#define SYSMMU_SLPD_FLAG		1
#define SYSMMU_SPAGE_FLAG		2
#define SYSMMU_PTE(pa, flag)		((u32)((pa) >> 4) | (flag))
/* the fault interrupt: logged, cleared as stock's -EAGAIN path does */
#define SYSMMU_FAULTS_LOGGED		32
#define SYSMMU_FAULTS_MAX		256

/*
 * Stock's IOVAs (abox.h:38-70) and the identity maps of abox_probe()
 * (abox.c:4019-4054): the firmware's DRAM, the VSS area (the 8 MiB zeroed
 * buffer of the no-shared-memory case), the chip ID page, and the DT's
 * "mailbox_apm" and "cmu_top" regions (dt-r0s.dts abox reg-names). The VSS
 * parameter area has size 0 here and is not mapped; neither are the dump
 * (0xd0000000) and silent-log (0xe0000000) buffers, which stock maps only
 * with its debug buffers (slog size 0 on a user build).
 */
#define IOVA_DRAM_FIRMWARE		0x80000000
#define IOVA_RDMA_BUFFER(x)		(0x91000000 + SZ_1M * (x))
#define IOVA_WDMA_BUFFER(x)		(0x92000000 + SZ_1M * (x))
#define IOVA_VSS_FIRMWARE		0xa0000000
#define ABOX_VSS_SIZE			SZ_8M
static const struct { u32 addr, size; const char *name; } abox_identity_maps[] = {
	{ 0x10000000, SZ_4K, "chip ID" },
	{ 0x14c90000, SZ_4K, "mailbox_apm" },
	{ 0x1a320000, SZ_4K, "cmu_top" },
};

/*
 * The firmware's DRAM: the reserved region stock's abox-rmem describes
 * (dt-r0s.dts:13539-13543, DRAM_FIRMWARE_SIZE), calliope_dram.bin at offset
 * 0 (abox-firmware-dram0: area 1, offset 0, not signed), and the IPC queues
 * (abox_ipc_tx/rx areas, dt-r0s.dts:2046-2082): AP to firmware at 0x850000,
 * firmware to AP at 0x868000, 0x18000 bytes each. A queue is stock's struct
 * abox_msg_queue (abox_msg.h): 128 commands of 56 bytes, then the data ring.
 */
#define ABOX_DRAM_PHYS			0x88d800000ULL
#define ABOX_DRAM_SIZE			0x2800000
#define ABOX_DRAM_FW_NAME		"calliope_dram.bin"
#define ABOX_IPC_TX			0x850000
#define ABOX_IPC_RX			0x868000
#define ABOX_IPC_SIZE			0x18000
#define Q_CMD_IDX_S			0x0000
#define Q_CMD_IDX_E			0x0004
#define Q_CMD_ELEM(i)			(0x0008 + 56 * (i))
#define Q_CMD_LEN			128
#define Q_DATA_IDX_S			0x1c08
#define Q_DATA_IDX_E			0x1c0c
#define Q_DATA_LEN			0x1c10
#define Q_DATA_ELEM			0x1c14
#define Q_DATA_SIZE			(ABOX_IPC_SIZE - Q_DATA_ELEM)	/* 0x163ec */
/* stock abox_msg.c:13-14 (10 ms per send, 200 ms flush) */
#define ABOX_IPC_SEND_NS		(10 * NSEC_PER_MSEC)
#define ABOX_IPC_FLUSH_NS		(200 * NSEC_PER_MSEC)

/*
 * ABOX SRAM (the CA32's address 0): the image ends at 0x28500, EL2 verified
 * its first 0x29000 bytes; stock's handshake area (struct abox2host_hndshk_tag,
 * suspend_wait_flag first) and slogargs lie past it (dt-r0s.dts:2064-2065,
 * samsung,handshake-area 0x292e0, samsung,abox-slogargs-offset 0x295f8).
 */
#define ABOX_SRAM_HNDSHK		0x292e0
#define ABOX_HOST_SUSPEND_HOLD		0x74736f68	/* "host": abox.c:3152 */
#define ABOX_SRAM_SLOGARGS		0x295f8
#define ABOX_SLOGARGS_NONE		0x00000030	/* "0\0": slog size 0 MiB */

/* the three CA32 cores in stock DT order (abox-core@18c55100, @18c55000, @18c55080) */
static const struct {
	int id;
	u32 pmu;		/* samsung,pmu_power: bit 0 of the PMU register */
	u32 standby;		/* samsung,sys_standby: SYSREG_AUD 0x400 mask */
	u32 pc;			/* the GPR block's last word, in the SFR map */
} abox_cores[] = {
	{ 2, 0x3880, 0x40080000, 0x517c },
	{ 0, 0x36c0, 0x10000000, 0x507c },
	{ 1, 0x3700, 0x20000000, 0x50fc },
};
#define PMU_CORE_STATUS(off)		((off) + 4)
#define PMU_CORE_ON			BIT(0)
#define SYSREG_CA32_STANDBY_ALL		0x70080000
/* stock's standby and WFI polls (abox.c:1814-1826, abox_get_waiting_ns(false)) */
#define ABOX_STOP_WAIT_US		100000
/* stock waits 500 ms for BOOT_DONE; the cores run 15 times slower here */
#define ABOX_BOOT_WAIT_MS		2000
/* CMU_TOP's DIV_CLKCMU_AUD_CPU as S-Boot leaves it, if the DT names no "cpu" clock */
#define ABOX_CPU_KHZ_SBOOT		77866

/* CMU_AUD gates the cores and the timer need (cmucal-sfr.c:908,919-920) */
#define CMU_GATE_BCLK_CNT		0x2008
#define CMU_GATE_CCLK_ASB		0x2034
#define CMU_GATE_CCLK_CA32		0x2038

/* ABOX's timer block ("timer", 0x18ce0000): timer 1 (abox_soc_4.h:1792-1825) */
#define TIMER_PRESET_LSB1		0x0628
#define TIMER_CURVALUD_LSB1		0x0630
#define TIMER_PRESET_WFI		0xfffffffe	/* "ABOX enters WFI", abox.c:2478 */
#define TIMER_NS_MUL			625	/* NSEC_PER_SEC / TIMER_MOD (1.6 MHz) */
#define TIMER_NS_DIV			48	/* TIMER_RATE (76.8 MHz) / TIMER_MOD */

/*
 * ABOX's GIC writes, all through EL3 as stock's gicd/gicc_xwritel()
 * (abox_gic.c:40-76): GICC_PMR, GICD_CTLR and GICC_CTLR of
 * abox_gic_init_gic() (abox_gic.c:296-304), the watchdog's ITARGETSR byte
 * and ISENABLER bit of abox_enable_wdt() (abox.c:193-197, abox_gic.c:148-
 * 181; IRQ_WDT = IRQ_CA32_0 + 240, abox_soc_4.h:2049; target ABOX_GIC_AP),
 * and the IPC doorbell of abox_gic_generate_interrupt() (abox_gic.c:183-
 * 190; ABOX_IPC_IRQ 15, abox_ipc.c:22): SGI 15 to core 0.
 */
#define ABOX_GICC_PHYS			0x18cf2000
#define ABOX_GICD_CTLR			(ABOX_GICD_PHYS + 0x000)
#define ABOX_GICD_ISENABLER(i)		(ABOX_GICD_PHYS + 0x100 + 4 * ((i) / 32))
#define ABOX_GICD_ITARGETSR(i)		(ABOX_GICD_PHYS + 0x800 + ((i) & ~3))
#define ABOX_GICD_SGIR			(ABOX_GICD_PHYS + 0xf00)
#define ABOX_GICC_CTLR			(ABOX_GICC_PHYS + 0x000)
#define ABOX_GICC_PMR			(ABOX_GICC_PHYS + 0x004)
#define ABOX_IRQ_WDT			272
#define ABOX_GIC_AP			3
#define ABOX_SGIR_IPC			(BIT(16) | 15)
/* exynos-smc.h SMC_REG_ID_SFR_W(): (0x1 << 30) | addr >> 2 */
#define SMC_REG_ID_SFR_W(addr)		(BIT(30) | ((addr) >> 2))

/* include/sound/samsung/abox_ipc.h: IPC_SYSTEM and its message types */
enum {
	IPC_SYSTEM = 1,
	ABOX_SUSPEND = 1, ABOX_RESUME = 2, ABOX_BOOT_DONE = 3,
	ABOX_CHANGE_GEAR = 4, ABOX_REQUEST_SYSCLK = 7, ABOX_CHANGED_GEAR = 9,
	ABOX_REPORT_LOG = 0x10, ABOX_REPORT_FAULT = 0xfa,
};

/* stock's struct abox_msg_cmd (abox_msg.h), packed */
struct abox_msg_cmd {
	s32 id, cmd, arg[3];
	u32 data_idx;
	u64 send, recv, time_put, time_get;
} __packed;
static_assert(sizeof(struct abox_msg_cmd) == 56);

/* stock's ABOX_IPC_MSG with its IPC_SYSTEM_MSG: 768 bytes, the bundle at 24 */
struct abox_ipc_msg {
	s32 ipcid, task_id;
	s32 msgtype, param1, param2, param3;
	union {
		s32 s32[185];
		u64 u64[92];
		u8 raw[744];
	};
};
static_assert(offsetof(struct abox_ipc_msg, raw) == 24);
static_assert(sizeof(struct abox_ipc_msg) == 768);

/* stock's struct ABOX_LOG_BUFFER (abox_ipc.h): a ring the firmware writes */
#define ABOX_LOG_HDR			12
#define ABOX_LOG_MAX			4

#define ABOX_UAIF_AMP			1	/* UAIF1: the amp TDM bus */
#define ABOX_UAIF_MIC			6	/* UAIF6: the VTS serial LIF */
#define ABOX_DAI_SLIF			7	/* the serial LIF itself, not a UAIF */

#define ABOX_BUFFER_BYTES		(256 * 1024)
/* BUF_OFFSET (the period size) is bits [15:4] */
#define ABOX_PERIOD_BYTES_MAX		(32 * 1024)
#define ABOX_DMA_PERIOD			GENMASK(15, 4)

/*
 * The SRAM ring (module parameter "sram"): 64 KiB at offset 64 KiB of the
 * 256 KiB SRAM (no firmware runs here, nothing else uses it). Periods of
 * at most 16 KiB, at least 4 of them: a period is copied in the period
 * timer (hard irq), two periods after the PCM layer handed it back.
 */
#define ABOX_SRAM_RING_OFF		SZ_64K
#define ABOX_SRAM_RING_BYTES		SZ_64K
#define ABOX_SRAM_PERIOD_MAX		SZ_16K
#define ABOX_SRAM_PERIODS_MIN		4

static bool dump_only;
module_param(dump_only, bool, 0444);
MODULE_PARM_DESC(dump_only, "at probe: log the block's state (reads only) and refuse to load");

static int rdma_idx = 8;
module_param(rdma_idx, int, 0444);
MODULE_PARM_DESC(rdma_idx, "RDMA used for playback, at probe (0-11; its SPUS chain must have no ASRC)");

static int nsrc_idx = 4;
module_param(nsrc_idx, int, 0444);
MODULE_PARM_DESC(nsrc_idx, "NSRC and WDMA used for capture, at probe (0-11)");

/*
 * The period timer's position until RBUF_CNT's unit is confirmed on v4
 * (Samsung's code takes bytes, the S20 FE's v3 measured 16-byte units).
 */
static bool swpos = true;
module_param(swpos, bool, 0644);
MODULE_PARM_DESC(swpos, "report the period timer's position, not the DMA's");

/* RDMA volume, Q23 (0x800000 = 0 dB); applied at each prepare */
static uint rdma_vol = 0x800000;
module_param(rdma_vol, uint, 0644);
MODULE_PARM_DESC(rdma_vol, "playback RDMA volume factor, Q23 (0x800000 = 0 dB)");

/*
 * fw_grant=1: at probe, stock's firmware step that makes EL2 open ABOX's
 * stage 2 (S2MPU_AUD): the signed calliope_sram.bin, read at runtime from
 * the phone's own vendor partition into /run by the phone agent and taken
 * from firmware_class.path, is put where stock puts it and EL2 is asked to
 * verify it and grant ABOX its stage-2 access, as stock's
 * abox_imgloader_mem_setup() and abox_imgloader_verify_fw() do
 * (abox_core.c:419-480, from abox_core_download_firmware(), :529-566, in
 * abox_enable(), abox.c:3402-3404). The CA32 cores are never powered or
 * started; the grant is kept until reboot, as stock never releases it.
 */
static bool fw_grant;
module_param(fw_grant, bool, 0444);
MODULE_PARM_DESC(fw_grant, "at probe: stock's calliope_sram.bin verify and stage-2 request HVCs (no CA32 start)");

/*
 * acp_qch=1: stock's CCLK_ACP write (see ABOX_QCH_CCLK_ACP), but held for
 * the whole time the path is up: set once SYSPOWER is granted, read back,
 * and cleared again at an idle suspend after the ACP is made inactive, in
 * stock's order. Stock itself only holds it while ABOX is being disabled.
 */
static bool acp_qch;
module_param(acp_qch, bool, 0444);
MODULE_PARM_DESC(acp_qch, "while the path is up: CCLK_ACP's Q-channel disabled (QCHANNEL_DISABLE bit 21, stock's write)");

/*
 * buf_update=1: at each playback prepare, BUF_UPDATE (BUF_CTRL bit 0,
 * abox_soc_4.h:771-776; write-only, writeonly_reg(), abox_soc_4.c:837-853)
 * written once the buffer registers are set, with ENABLE clear. The S20
 * FE's v3 driver sets its CTRL0 BUF_UPDATE at prepare (exynos990-abox.c:
 * 1378-1381); stock's kernel leaves the RDMAs to the firmware and never
 * writes it.
 */
static bool buf_update;
module_param(buf_update, bool, 0444);
MODULE_PARM_DESC(buf_update, "at playback prepare: the RDMA's BUF_CTRL BUF_UPDATE written after its buffer registers");

/* taken when a playback PCM opens */
static bool sram;
module_param(sram, bool, 0644);
MODULE_PARM_DESC(sram, "playback RDMA reads a ring in ABOX SRAM, refilled by the CPU, not the DRAM buffer");

struct abox;

struct abox_dma {
	struct abox *abox;
	u32 base;
	struct snd_pcm_substream *substream;
	struct hrtimer timer;
	ktime_t period;
	unsigned int sw_pos;		/* bytes */
	u32 format;
	u32 status_log[8];		/* STATUS at the first periods, for debugfs */
	unsigned int status_n;
	bool use_sram;			/* playback only: the RDMA reads the SRAM ring */
	unsigned int ticks;		/* period timer runs since the start */
	dma_addr_t dma_addr;		/* what BUF_STR was given, for debugfs */
	u32 iova;			/* with the firmware: the buffer's IOVA */
	size_t iova_size;		/* mapped bytes, 0: not mapped */
};

/* the SLIF/DMIC capture side; all of it under the PCM's own serialisation */
enum { SLIF_CLK_DMIC0, SLIF_CLK_DMIC1, SLIF_CLK_DMIC_IF, SLIF_CLK_DMIC_SYNC, SLIF_NR_CLK };

struct abox_slif {
	void __iomem *sfr;		/* SERIAL_LIF */
	void __iomem *dmic[SLIF_NR_DMIC];	/* DMIC_AUD0-2 */
	void __iomem *vts_sysreg;	/* SYSREG_VTS, mapped not requested */
	void __iomem *vts_cmu;		/* CMU_VTS, read only */
	void __iomem *vts_pins;		/* the gpv0 bank, mapped not requested */
	void __iomem *top_vts_gate;	/* CMU_TOP GATE_CLKCMU_VTS_DMIC, read only */
	struct clk *clk[SLIF_NR_CLK];	/* CMU_VTS dividers */
	struct pinctrl_state *pins;	/* "dmic": UAIF1's pins and the six DMIC pins */
	struct acpm_handle *acpm;
	const char *missing;		/* why there is no capture, NULL: all found */
	unsigned int fmt;
	unsigned int ch;
	u32 chmap;			/* CHANNEL_MAP for the next stream */
	/* what this stream changed, for its undo */
	bool opened, clk_on, pins_on, gpv0_saved, en, uaif6_set;
	bool uaif6_stuck;		/* its mux stayed busy: never written again */
	bool bias_on;			/* the enable bits were set here */
	u8 bias_old;			/* LDO26M_CTRL as read before */
	u32 gpv0_old[3];		/* CON, PUD, CONPDN */
	u32 uaif6_mux_old, uaif6_div_old;
};

enum abox_cal_state { CAL_OFF, CAL_BOOTING, CAL_RUNNING, CAL_STOPPED, CAL_FAILED };
static const char * const abox_cal_name[] = {
	[CAL_OFF] = "off", [CAL_BOOTING] = "booting", [CAL_RUNNING] = "running",
	[CAL_STOPPED] = "stopped", [CAL_FAILED] = "failed",
};

struct abox_fault {
	u64 ns;
	u32 status, va, info;
};

struct abox_rx_rec {
	u64 ns;
	s32 ipcid, type, p1, p2, p3;
};

struct abox {
	struct device *dev;
	void __iomem *sfr;
	void __iomem *cmu;
	void __iomem *sysmmu;
	resource_size_t sysmmu_size;
	void __iomem *top_gates;	/* optional, read only */
	void __iomem *sram;		/* optional: ABOX's SRAM */
	void __iomem *sysreg;		/* optional: SYSREG_AUD, CA32_CON1 only */
	bool acp_cleared;		/* AINACT cleared here, set again at suspend */
	bool acp_qch_set;		/* acp_qch: bit 21 set here, cleared at suspend */
	phys_addr_t sram_phys;
	resource_size_t sram_size;
	struct regmap *pmu;
	struct clk *audif;		/* optional: CMU_TOP's AUDIF0, kept on */
	unsigned long audif_rate;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_active;
	struct pinctrl_state *pins_idle;
	struct abox_dma dma[2];		/* by stream: RDMA, WDMA */
	unsigned int fmt[7];		/* per UAIF */
	struct abox_slif slif;		/* the microphones */
	bool hw_ready;
	enum { FW_OFF, FW_FAILED, FW_GRANTED } fw;	/* the fw_grant step */
	spinlock_t lock;		/* DMA enable bits */

	/* the firmware (debugfs "firmware"), all under cal_lock */
	struct mutex cal_lock;
	enum abox_cal_state cal;
	const char *cal_why;		/* why the boot or stop failed */
	unsigned int streams;		/* PCM substreams open */
	struct device *aud_power;	/* the AUD power helper, referenced */
	struct clk *cpu_clk;		/* optional: CMU_TOP's AUD_CPU, rate only */
	void __iomem *timer;		/* optional: ABOX's timer block */
	struct device_node *dram_np;	/* the reserved region, referenced */
	void *dram;			/* mapped at boot, write-combined as stock */
	u32 *lv1, *lv2;			/* the page table, uncached, never freed */
	dma_addr_t lv1_dma, lv2_dma;
	unsigned int lv2_used;
	void *vss;			/* never freed either once mapped */
	dma_addr_t vss_dma;
	bool mmu_on;
	int mmu_irq;
	unsigned int mmu_faults;	/* fault interrupts, all */
	struct abox_fault fault[16];	/* the first ones */
	bool mmu_irq_off;
	u32 tx_count, rx_count, rx_bad;
	struct abox_rx_rec rx_log[16];	/* the last messages received */
	u32 version;
	bool boot_done;
	u64 boot_ns;			/* cores powered to BOOT_DONE */
	u32 log_id[ABOX_LOG_MAX], log_addr[ABOX_LOG_MAX];
	unsigned int nr_logs;
	s32 fw_fault[3];		/* the last REPORT_FAULT */
	u32 pc[4][3];			/* the cores' PCs once powered */
	bool pc_read;
	struct delayed_work rx_work;
};

static inline u32 abox_readl(struct abox *abox, u32 reg)
{
	return readl(abox->sfr + reg);
}

static inline void abox_writel(struct abox *abox, u32 reg, u32 val)
{
	writel(val, abox->sfr + reg);
}

static void abox_update(struct abox *abox, u32 reg, u32 mask, u32 val)
{
	abox_writel(abox, reg, (abox_readl(abox, reg) & ~mask) | (val & mask));
}

static bool gate_held_off(u32 gate)
{
	return (gate & CMU_GATE_MANUAL) && !(gate & CMU_GATE_CG_VAL);
}

/* a CMU_AUD gate held off by hand: what it clocks does not answer */
static bool abox_gate_off(struct abox *abox, u32 off)
{
	return gate_held_off(readl(abox->cmu + off));
}

/* a CMU_TOP gate for AUD held off by hand (false without "top-gates") */
static bool abox_top_gate_off(struct abox *abox, u32 off)
{
	return abox->top_gates && gate_held_off(readl(abox->top_gates + off));
}

/* CMU_AUD readable: the AUD domain on and its bus clock not gated in CMU_TOP */
static int abox_cmu_readable(struct abox *abox, bool log)
{
	u32 st = 0;
	int ret;

	ret = regmap_read(abox->pmu, PMU_AUD_STATUS, &st);
	if (ret)
		return ret;
	if (!(st & PMU_AUD_STATUS_ON)) {
		if (log)
			dev_err(abox->dev, "AUD power domain is off (PMU AUD_STATUS 0x%08x): not touching ABOX\n",
				st);
		return -ENODEV;
	}
	if (abox_top_gate_off(abox, TOP_GATE_AUD_NOC)) {
		if (log)
			dev_err(abox->dev, "AUD bus clock gated off in CMU_TOP (0x1a322028 = 0x%08x): not touching ABOX\n",
				readl(abox->top_gates + TOP_GATE_AUD_NOC));
		return -ENODEV;
	}
	return 0;
}

/* SysMMU_AUD readable: the AUD domain is on and its two gates are not held off */
static bool abox_sysmmu_readable(struct abox *abox)
{
	return abox->sysmmu && !abox_gate_off(abox, CMU_GATE_SMMU_APB) &&
	       !abox_gate_off(abox, CMU_GATE_SMMU_S1);
}

/*
 * Whether the block can be read at all: CMU_AUD readable, and ABOX's bus
 * clock not gated off by hand. Reading it otherwise hangs the bus.
 */
static int abox_accessible(struct abox *abox, bool log)
{
	int ret;

	ret = abox_cmu_readable(abox, log);
	if (ret)
		return ret;
	if (abox_gate_off(abox, CMU_GATE_ABOX_ACLK)) {
		if (log)
			dev_err(abox->dev, "ABOX ACLK gated off by hand (CMU_AUD 0x2000 = 0x%08x)\n",
				readl(abox->cmu + CMU_GATE_ABOX_ACLK));
		return -ENODEV;
	}
	return 0;
}

static int abox_cmu_poll(struct abox *abox, u32 reg)
{
	u32 val;

	return readl_poll_timeout_atomic(abox->cmu + reg, val, !(val & CMU_BUSY),
					 1, 1000);
}

static int abox_cmu_set(struct abox *abox, u32 reg, u32 mask, u32 val)
{
	u32 old = readl(abox->cmu + reg);

	if ((old & mask) == (val & mask))
		return 0;
	writel((old & ~mask) | (val & mask), abox->cmu + reg);
	return abox_cmu_poll(abox, reg);
}

/*
 * SysMMU_AUD's control and fault registers, read only: CTRL, CFG, STATUS,
 * VERSION, CAPA1, INT_STATUS, the fault VA and info (VM0's with VCR, as
 * samsung-iommu.c picks its register set), and with VCR CTRL_VM0, CFG_VM0
 */
#define SYSMMU_NR_REGS			10
static void abox_sysmmu_read(struct abox *abox, u32 *v)
{
	void __iomem *m = abox->sysmmu;
	bool vcr;

	v[0] = readl(m + SYSMMU_CTRL);
	v[1] = readl(m + SYSMMU_CFG);
	v[2] = readl(m + SYSMMU_STATUS);
	v[3] = readl(m + SYSMMU_VERSION);
	v[4] = readl(m + SYSMMU_CAPA1);
	/* the VM registers only where the DT maps them */
	vcr = (v[4] & SYSMMU_CAPA1_VCR) && abox->sysmmu_size > SYSMMU_CFG_VM0;
	if (!vcr)
		v[4] &= ~SYSMMU_CAPA1_VCR;
	v[5] = readl(m + SYSMMU_INT_STATUS);
	v[6] = readl(m + (vcr ? SYSMMU_VM_FAULT_VA : SYSMMU_FAULT_VA));
	v[7] = readl(m + (vcr ? SYSMMU_VM_FAULT_INFO : SYSMMU_FAULT_INFO));
	v[8] = vcr ? readl(m + SYSMMU_CTRL_VM0) : 0;
	v[9] = vcr ? readl(m + SYSMMU_CFG_VM0) : 0;
}

static u32 abox_dmas_busy(struct abox *abox);

/* the block's state, logged at probe and when it is not idle: reads only */
static void abox_log_state(struct abox *abox, const char *when)
{
	struct device *dev = abox->dev;
	u32 pmu[4] = { };
	u32 mmu[SYSMMU_NR_REGS] = { };

	regmap_read(abox->pmu, PMU_AUD_CONFIGURATION, &pmu[0]);
	regmap_read(abox->pmu, PMU_AUD_STATUS, &pmu[1]);
	regmap_read(abox->pmu, PMU_AUD_OPTION, &pmu[2]);
	regmap_read(abox->pmu, PMU_AUD_PAD, &pmu[3]);
	dev_info(dev, "%s: PMU AUD CONF=%08x STATUS=%08x OPTION=%08x PAD=%08x\n",
		 when, pmu[0], pmu[1], pmu[2], pmu[3]);
	if (abox->top_gates)
		dev_info(dev, "%s: CMU_TOP gates AUD_AUDIF0=%08x AUD_CPU=%08x AUD_NOC=%08x\n",
			 when, readl(abox->top_gates + TOP_GATE_AUD_AUDIF0),
			 readl(abox->top_gates + TOP_GATE_AUD_CPU),
			 readl(abox->top_gates + TOP_GATE_AUD_NOC));
	if (abox_cmu_readable(abox, false))
		return;

	dev_info(dev, "%s: CMU_AUD PLL_CON0=%08x PLL_CON3=%08x AUDIF0_USER=%08x AUDIF1_USER=%08x CPU_USER=%08x NOC_USER=%08x\n",
		 when, readl(abox->cmu + CMU_PLL_CON0_AUD),
		 readl(abox->cmu + CMU_PLL_CON3_AUD),
		 readl(abox->cmu + CMU_AUDIF0_USER),
		 readl(abox->cmu + CMU_AUDIF1_USER),
		 readl(abox->cmu + CMU_CPU_USER),
		 readl(abox->cmu + CMU_NOC_USER));
	dev_info(dev, "%s: CMU_AUD MUX_NOC=%08x DIV_NOC=%08x MUX_UAIF1=%08x DIV_UAIF1=%08x MUX_UAIF6=%08x DIV_UAIF6=%08x ACLK=%08x QCH_ACLK=%08x\n",
		 when, readl(abox->cmu + CMU_MUX_NOC),
		 readl(abox->cmu + CMU_DIV_NOC),
		 readl(abox->cmu + CMU_MUX_UAIF(1)),
		 readl(abox->cmu + CMU_DIV_UAIF(1)),
		 readl(abox->cmu + CMU_MUX_UAIF(6)),
		 readl(abox->cmu + CMU_DIV_UAIF(6)),
		 readl(abox->cmu + CMU_GATE_ABOX_ACLK),
		 readl(abox->cmu + CMU_QCH_ABOX_ACLK));
	if (abox_accessible(abox, false))
		return;

	dev_info(dev, "%s: ABOX IP=%08x VERSION=%08x SYSPOWER=%08x/%08x DYN_CLOCK_OFF=%08x QCH_DIS=%08x\n",
		 when, abox_readl(abox, ABOX_IP_INDEX),
		 abox_readl(abox, ABOX_VERSION),
		 abox_readl(abox, ABOX_SYSPOWER_CTRL),
		 abox_readl(abox, ABOX_SYSPOWER_STATUS),
		 abox_readl(abox, ABOX_DYN_CLOCK_OFF),
		 abox_readl(abox, ABOX_QCHANNEL_DISABLE));
	dev_info(dev, "%s: ABOX ROUTE0=%08x NSRC_ROUTE=%08x FC(chain %d)=%08x SIFS_SEL0=%08x SBANK_RDMA%d=%08x\n",
		 when, abox_readl(abox, ABOX_ROUTE_CTRL0),
		 abox_readl(abox, ABOX_ROUTE_CTRL_NSRC(nsrc_idx)),
		 rdma_idx, abox_readl(abox, ABOX_SPUS_CTRL_FC(rdma_idx)),
		 abox_readl(abox, ABOX_SPUS_SIFS_SEL(1)),
		 rdma_idx, abox_readl(abox, ABOX_SPUS_SBANK_RDMA(rdma_idx)));
	dev_info(dev, "%s: ABOX SPUS ASRC_ID0-2=%08x %08x %08x SIFS_CH_CTRL0=%08x SIFS_CH_SEL0=%08x FLUSH=%08x LATENCY0-1=%08x %08x SIFS_CNT1=%08x\n",
		 when, abox_readl(abox, ABOX_SPUS_ASRC_ID(0)),
		 abox_readl(abox, ABOX_SPUS_ASRC_ID(4)),
		 abox_readl(abox, ABOX_SPUS_ASRC_ID(8)),
		 abox_readl(abox, ABOX_SPUS_SIFS_CH_CTRL0),
		 abox_readl(abox, ABOX_SPUS_SIFS_CH_SEL0),
		 abox_readl(abox, ABOX_SPUS_CTRL_FLUSH),
		 abox_readl(abox, ABOX_SPUS_LATENCY_CTRL0),
		 abox_readl(abox, ABOX_SPUS_LATENCY_CTRL1),
		 abox_readl(abox, ABOX_SPUS_SIFS_CNT(1)));
	dev_info(dev, "%s: UAIF1 CTRL0=%08x CTRL1=%08x CTRL2=%08x VOL=%08x STATUS=%08x; UAIF6 CTRL0=%08x CTRL1=%08x\n",
		 when, abox_readl(abox, ABOX_UAIF_CTRL0(1)),
		 abox_readl(abox, ABOX_UAIF_CTRL1(1)),
		 abox_readl(abox, ABOX_UAIF_CTRL2(1)),
		 abox_readl(abox, ABOX_UAIF_SPK_VOL_FACTOR(1)),
		 abox_readl(abox, ABOX_UAIF_STATUS(1)),
		 abox_readl(abox, ABOX_UAIF_CTRL0(6)),
		 abox_readl(abox, ABOX_UAIF_CTRL1(6)));
	dev_info(dev, "%s: RDMA%d CTRL=%08x BIT=%08x VOL=%08x STATUS=%08x STATUS_ADD=%08x; WDMA%d CTRL=%08x STATUS=%08x; busy %#x\n",
		 when, rdma_idx, abox_readl(abox, ABOX_RDMA(rdma_idx) + ABOX_DMA_CTRL),
		 abox_readl(abox, ABOX_RDMA(rdma_idx) + ABOX_DMA_BIT_CTRL),
		 abox_readl(abox, ABOX_RDMA(rdma_idx) + ABOX_DMA_VOL_FACTOR),
		 abox_readl(abox, ABOX_RDMA(rdma_idx) + ABOX_DMA_STATUS),
		 abox_readl(abox, ABOX_RDMA(rdma_idx) + ABOX_DMA_STATUS_ADD),
		 nsrc_idx, abox_readl(abox, ABOX_WDMA(nsrc_idx) + ABOX_DMA_CTRL),
		 abox_readl(abox, ABOX_WDMA(nsrc_idx) + ABOX_DMA_STATUS),
		 abox_dmas_busy(abox));

	if (abox->sysmmu && !abox_sysmmu_readable(abox)) {
		dev_info(dev, "%s: SysMMU_AUD gated (CMU_AUD 0x2050 %08x, 0x2180 %08x): not read\n",
			 when, readl(abox->cmu + CMU_GATE_SMMU_APB),
			 readl(abox->cmu + CMU_GATE_SMMU_S1));
	} else if (abox->sysmmu) {
		abox_sysmmu_read(abox, mmu);
		dev_info(dev, "%s: SysMMU_AUD CTRL=%08x CFG=%08x STATUS=%08x VERSION=%08x CAPA1=%08x INT_STATUS=%08x FAULT_VA=%08x FAULT_INFO=%08x (%s)\n",
			 when, mmu[0], mmu[1], mmu[2], mmu[3], mmu[4], mmu[5],
			 mmu[6], mmu[7], mmu[4] & SYSMMU_CAPA1_VCR ?
			 "VM0's, CTRL_VM0/CFG_VM0 below" : "no VCR");
		if (mmu[4] & SYSMMU_CAPA1_VCR)
			dev_info(dev, "%s: SysMMU_AUD CTRL_VM0=%08x CFG_VM0=%08x\n",
				 when, mmu[8], mmu[9]);
	}
}

/* every running DMA's bit: RDMA0-11 in 0-11, WDMA0-11 in 16-27 */
static u32 abox_dmas_running(struct abox *abox)
{
	u32 on = 0;
	int i;

	for (i = 0; i < ABOX_NR_RDMA; i++)
		if (abox_readl(abox, ABOX_RDMA(i) + ABOX_DMA_CTRL) & ABOX_DMA_ENABLE)
			on |= BIT(i);
	for (i = 0; i < ABOX_NR_WDMA; i++)
		if (abox_readl(abox, ABOX_WDMA(i) + ABOX_DMA_CTRL) & ABOX_DMA_ENABLE)
			on |= BIT(16 + i);
	return on;
}

/*
 * Every DMA that is enabled or still in progress, the same bits: a DMA in
 * progress has a bus transfer pending, and AUD must not be switched off then
 */
static u32 abox_dmas_busy(struct abox *abox)
{
	u32 on = abox_dmas_running(abox);
	int i;

	for (i = 0; i < ABOX_NR_RDMA; i++)
		if (abox_readl(abox, ABOX_RDMA(i) + ABOX_DMA_STATUS) & ABOX_DMA_PROGRESS)
			on |= BIT(i);
	for (i = 0; i < ABOX_NR_WDMA; i++)
		if (abox_readl(abox, ABOX_WDMA(i) + ABOX_DMA_STATUS) & ABOX_DMA_PROGRESS)
			on |= BIT(16 + i);
	return on;
}

static int abox_dma_stop(struct abox *abox, u32 base)
{
	u32 val;
	int ret;

	abox_update(abox, base + ABOX_DMA_CTRL, ABOX_DMA_ENABLE, 0);
	/* the DMA drains its burst before PROGRESS drops */
	ret = readl_poll_timeout_atomic(abox->sfr + base + ABOX_DMA_STATUS, val,
					!(val & ABOX_DMA_PROGRESS), 10, 40000);
	if (ret)
		dev_warn_ratelimited(abox->dev, "DMA %#x still in progress: %08x\n",
				     base, val);
	return ret;
}

/*
 * Stock's abox_control_acp(): AINACT cleared while ABOX is enabled, set
 * again when it is disabled. Only a bit this driver cleared is set again.
 */
static void abox_acp(struct abox *abox, bool enable)
{
	u32 val, now;

	if (!abox->sysreg || (!enable && !abox->acp_cleared))
		return;
	if (abox_gate_off(abox, CMU_GATE_SYSREG)) {
		dev_info(abox->dev, "SYSREG_AUD PCLK held off (%08x): CA32_CON1 not touched\n",
			 readl(abox->cmu + CMU_GATE_SYSREG));
		return;
	}
	val = readl(abox->sysreg + SYSREG_CA32_CON1);
	if (enable && !(val & SYSREG_CA32_AINACT)) {
		dev_info(abox->dev, "SYSREG_AUD CA32_CON1 %08x: ACP already active (AINACT 0), not written; CA32_STATUS %08x\n",
			 val, readl(abox->sysreg + SYSREG_CA32_STATUS));
		return;
	}
	now = enable ? val & ~SYSREG_CA32_AINACT : val | SYSREG_CA32_AINACT;
	writel(now, abox->sysreg + SYSREG_CA32_CON1);
	abox->acp_cleared = enable;
	dev_info(abox->dev, "SYSREG_AUD CA32_CON1 %08x -> %08x, read back %08x (ACP %s, as stock's abox_control_acp)\n",
		 val, now, readl(abox->sysreg + SYSREG_CA32_CON1),
		 enable ? "active" : "inactive again");
}

/*
 * acp_qch: the read-modify-write of stock's abox_cleanup_qchannel_disable()
 * (abox.c:3298-3306), read back. Only a bit this driver set is cleared.
 */
static void abox_acp_qch(struct abox *abox, bool disable)
{
	u32 val, now;

	if (!disable && !abox->acp_qch_set)
		return;
	val = abox_readl(abox, ABOX_QCHANNEL_DISABLE);
	if (disable && (val & ABOX_QCH_CCLK_ACP)) {
		dev_info(abox->dev, "QCHANNEL_DISABLE %08x: CCLK_ACP Q-channel already disabled, not written\n",
			 val);
		return;
	}
	now = disable ? val | ABOX_QCH_CCLK_ACP : val & ~ABOX_QCH_CCLK_ACP;
	abox_writel(abox, ABOX_QCHANNEL_DISABLE, now);
	abox->acp_qch_set = disable;
	dev_info(abox->dev, "QCHANNEL_DISABLE %08x -> %08x, read back %08x (CCLK_ACP Q-channel %s)\n",
		 val, now, abox_readl(abox, ABOX_QCHANNEL_DISABLE),
		 disable ? "disabled: acp_qch" : "enabled again");
}

/*
 * The path's routing, written at the first runtime resume and, with the
 * firmware running, again at each prepare (diff: log what the firmware had
 * changed). Only the playback chain, SIFS1, UAIF1's route and the capture
 * NSRC are written; another chain pointing at SIFS1 is cut.
 */
/*
 * As abox_update(), without a write when the register holds the value
 * already: the path is set up again before every stream (with the
 * firmware), and a capture stream must not rewrite the registers of a
 * playback running beside it.
 */
static void abox_update_changed(struct abox *abox, u32 reg, u32 mask, u32 val)
{
	u32 old = abox_readl(abox, reg), now = (old & ~mask) | (val & mask);

	if (now != old)
		abox_writel(abox, reg, now);
}

static void abox_path_setup(struct abox *abox, bool diff)
{
	u32 regs[] = {
		ABOX_SPUS_SBANK_RDMA(rdma_idx), ABOX_SPUM_SBANK_NSRC(nsrc_idx),
		ABOX_SPUS_CTRL_FC(0), ABOX_SPUS_CTRL_FC(2), ABOX_SPUS_CTRL_FC(4),
		ABOX_SPUS_CTRL_FC(6), ABOX_SPUS_CTRL_FC(8), ABOX_SPUS_CTRL_FC(10),
		ABOX_SPUS_SIFS_SEL(1), ABOX_ROUTE_CTRL0,
		ABOX_SPUM_CTRL_FC(nsrc_idx), ABOX_ROUTE_CTRL_NSRC(nsrc_idx),
	};
	u32 old[ARRAY_SIZE(regs)];
	int i;

	for (i = 0; i < ARRAY_SIZE(regs); i++)
		old[i] = abox_readl(abox, regs[i]);

	/*
	 * SRAM banks, SIZE [29:20] in 16-byte units, START [13:4] in bytes:
	 * 512 bytes as stock's abox_cmpnt_adjust_sbank() (abox_cmpnt.c:7509-
	 * 7517) gives a 10 ms period or more, each RDMA at n * 512 as stock's
	 * reg_default_evt1 (abox_soc_4.c:964-975).
	 */
	abox_update_changed(abox, ABOX_SPUS_SBANK_RDMA(rdma_idx), ~0,
			    (SZ_512 << 16) | (rdma_idx * SZ_512));
	abox_update_changed(abox, ABOX_SPUM_SBANK_NSRC(nsrc_idx), ~0,
			    (SZ_512 << 16) | (nsrc_idx * SZ_512));

	/*
	 * RDMAn -> SPUS chain n (no ASRC, no tuning) -> SIFS1 (takes SPUS
	 * OUTn) -> UAIF1 SPK; any other chain that points at SIFS1 is cut.
	 */
	for (i = 0; i < ABOX_NR_RDMA; i++) {
		u32 reg = ABOX_SPUS_CTRL_FC(i), sh = ABOX_FC_SHIFT(i);
		u32 chain = (abox_readl(abox, reg) >> sh) & ABOX_FC_CHAIN;

		if (i == rdma_idx)
			abox_update_changed(abox, reg, ABOX_FC_CHAIN << sh,
				    FIELD_PREP(ABOX_FC_IN, 0) << sh |
				    FIELD_PREP(ABOX_FC_OUT, ABOX_FC_OUT_SIFS1) << sh);
		else if (FIELD_GET(ABOX_FC_OUT, chain) == ABOX_FC_OUT_SIFS1)
			abox_update_changed(abox, reg, ABOX_FC_OUT << sh, 0);
	}
	abox_update_changed(abox, ABOX_SPUS_SIFS_SEL(1),
		    ABOX_SIFS_SEL << ABOX_SIFS_SEL_SHIFT(1),
		    rdma_idx << ABOX_SIFS_SEL_SHIFT(1));
	abox_update_changed(abox, ABOX_ROUTE_CTRL0, ABOX_ROUTE_UAIF_SPK(ABOX_UAIF_AMP),
		    ABOX_ROUTE_SIFS1 << (8 * ABOX_UAIF_AMP));

	/* UAIF6 -> NSRCn -> SIFMn -> WDMAn, no ASRC */
	abox_update_changed(abox, ABOX_SPUM_CTRL_FC(nsrc_idx),
		    0xffff << ABOX_FC_SHIFT(nsrc_idx), 0);
	abox_update_changed(abox, ABOX_ROUTE_CTRL_NSRC(nsrc_idx),
		    ABOX_ROUTE_NSRC(nsrc_idx),
		    ABOX_ROUTE_NSRC_UAIF(ABOX_UAIF_MIC) << (8 * (nsrc_idx % 4)));

	if (!diff)
		return;
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		u32 now = abox_readl(abox, regs[i]);

		if (now != old[i])
			dev_info(abox->dev, "path: SFR %04x was %08x with the firmware, %08x again\n",
				 regs[i], old[i], now);
	}
}

static int abox_hw_init(struct abox *abox)
{
	struct device *dev = abox->dev;
	u32 r = ABOX_RDMA(rdma_idx), w = ABOX_WDMA(nsrc_idx), val, asrc;
	u32 rctrl, wctrl, off1, off2;
	int ret;

	ret = abox_accessible(abox, true);
	if (ret)
		return ret;

	val = abox_readl(abox, ABOX_IP_INDEX);
	if (val != ABOX_IP_INDEX_VAL) {
		dev_err(dev, "unexpected IP index 0x%08x\n", val);
		return -ENODEV;
	}

	/*
	 * A DMA stuck from an earlier start (its bus read never answered) is
	 * left alone: nothing of the path is written again under it.
	 */
	val = abox_dmas_busy(abox);
	if (val) {
		dev_err(dev, "DMAs %#x still busy from an earlier start: path not set up again; AUD stays on until a reboot\n",
			val);
		return -EBUSY;
	}
	if (fw_grant && abox->fw != FW_GRANTED) {
		dev_err(dev, "fw_grant=1 but the firmware step did not complete at probe: no path set up\n");
		return -EPERM;
	}

	/* stock's register defaults (see ABOX_DYN_CLOCK_OFF_DEFAULT) */
	val = abox_readl(abox, ABOX_DYN_CLOCK_OFF);
	off1 = abox_readl(abox, ABOX_DYN_CLOCK_OFF1);
	off2 = abox_readl(abox, ABOX_DYN_CLOCK_OFF2);
	abox_writel(abox, ABOX_DYN_CLOCK_OFF, ABOX_DYN_CLOCK_OFF_DEFAULT);
	abox_writel(abox, ABOX_DYN_CLOCK_OFF1, ABOX_DYN_CLOCK_OFF1_DEFAULT);
	abox_writel(abox, ABOX_DYN_CLOCK_OFF2, ABOX_DYN_CLOCK_OFF2_DEFAULT);
	dev_info(dev, "DYN_CLOCK_OFF/OFF1/OFF2 %08x %08x %08x -> %08x %08x %08x (stock's defaults)\n",
		 val, off1, off2, abox_readl(abox, ABOX_DYN_CLOCK_OFF),
		 abox_readl(abox, ABOX_DYN_CLOCK_OFF1),
		 abox_readl(abox, ABOX_DYN_CLOCK_OFF2));
	abox_acp(abox, true);

	/* a chain tied to an ASRC nobody set up stalls its RDMA: not started */
	val = abox_readl(abox, ABOX_SPUS_ASRC_ID(rdma_idx));
	asrc = (val >> ABOX_ASRC_ID_SHIFT(rdma_idx)) & ABOX_ASRC_ID;
	if (asrc < ABOX_NR_SPUS_ASRC) {
		dev_err(dev, "SPUS chain %d is tied to ASRC%u (ASRC_ID%d 0x%08x): RDMA%d would stall, path not started\n",
			rdma_idx, asrc, rdma_idx / 4, val, rdma_idx);
		return -EBUSY;
	}

	/*
	 * The UAIF clocks from CMU_TOP's AUDIF0, not the oscillator. A mux
	 * only switches with both inputs running: not with AUDIF0 gated off.
	 */
	if (abox_top_gate_off(abox, TOP_GATE_AUD_AUDIF0)) {
		dev_err(dev, "AUDIF0 gated off in CMU_TOP (0x1a322010 = 0x%08x): UAIFs would have no clock\n",
			readl(abox->top_gates + TOP_GATE_AUD_AUDIF0));
		return -EIO;
	}
	ret = abox_cmu_set(abox, CMU_AUDIF0_USER, CMU_USER_MUX_SEL,
			   CMU_USER_MUX_SEL);
	if (ret) {
		dev_err(dev, "AUDIF0_USER mux stuck busy\n");
		return ret;
	}

	/* not under a capture stream, whose state also holds UAIF1's pins */
	if (!abox->slif.pins_on) {
		ret = pinctrl_select_state(abox->pinctrl, abox->pins_active);
		if (ret)
			return ret;
	}

	/* stock abox.c:1104-1143 updates bit 0 only */
	abox_update(abox, ABOX_SYSPOWER_CTRL, ABOX_SYSPOWER_ON, ABOX_SYSPOWER_ON);
	ret = readl_poll_timeout(abox->sfr + ABOX_SYSPOWER_STATUS, val,
				 val & ABOX_SYSPOWER_ON, 10, ABOX_SYSPOWER_WAIT_US);
	if (ret) {
		dev_err(dev, "SYSPOWER did not come up: %08x\n", val);
		return ret;
	}
	if (acp_qch)
		abox_acp_qch(abox, true);

	abox_path_setup(abox, false);

	/* both DMAs are idle (checked above): stock's CTRL values */
	rctrl = abox_readl(abox, r + ABOX_DMA_CTRL);
	wctrl = abox_readl(abox, w + ABOX_DMA_CTRL);
	abox_writel(abox, r + ABOX_DMA_CTRL, ABOX_RDMA_CTRL_DEFAULT);
	abox_writel(abox, w + ABOX_DMA_CTRL, ABOX_WDMA_CTRL_DEFAULT);
	dev_info(dev, "RDMA%d CTRL %08x -> %08x, WDMA%d CTRL %08x -> %08x (stock's AXCACHE)\n",
		 rdma_idx, rctrl, abox_readl(abox, r + ABOX_DMA_CTRL),
		 nsrc_idx, wctrl, abox_readl(abox, w + ABOX_DMA_CTRL));

	abox->hw_ready = true;
	dev_info(dev, "path up: RDMA%d -> SPUS chain %d (ASRC ID %u: none) -> SIFS1 -> UAIF%d; UAIF%d -> NSRC%d -> WDMA%d\n",
		 rdma_idx, rdma_idx, asrc, ABOX_UAIF_AMP, ABOX_UAIF_MIC,
		 nsrc_idx, nsrc_idx);
	return 0;
}

static int abox_runtime_resume(struct device *dev)
{
	return abox_hw_init(dev_get_drvdata(dev));
}

static int abox_runtime_suspend(struct device *dev)
{
	struct abox *abox = dev_get_drvdata(dev);
	u32 on, val;
	int ret;

	/* the firmware holds a reference: never here once it was booted */
	if (READ_ONCE(abox->cal) != CAL_OFF)
		return 0;
	if (!abox->hw_ready || abox_accessible(abox, false))
		return 0;

	on = abox_dmas_busy(abox);
	if (on & BIT(rdma_idx))
		abox_dma_stop(abox, ABOX_RDMA(rdma_idx));
	if (on & BIT(16 + nsrc_idx))
		abox_dma_stop(abox, ABOX_WDMA(nsrc_idx));
	if (on & (BIT(rdma_idx) | BIT(16 + nsrc_idx)))
		dev_warn(dev, "DMAs %#x still ran at suspend: stopped\n", on);
	abox_update(abox, ABOX_UAIF_CTRL0(ABOX_UAIF_AMP),
		    ABOX_UAIF_SPK_ENABLE | ABOX_UAIF_MIC_ENABLE, 0);
	abox_update(abox, ABOX_UAIF_CTRL0(ABOX_UAIF_MIC),
		    ABOX_UAIF_SPK_ENABLE | ABOX_UAIF_MIC_ENABLE, 0);

	if (abox->pins_idle)
		pinctrl_select_state(abox->pinctrl, abox->pins_idle);
	/* abox_disable(), abox.c:3437-3469: SYSPOWER off and waited for */
	abox_update(abox, ABOX_SYSPOWER_CTRL, ABOX_SYSPOWER_ON, 0);
	ret = readl_poll_timeout(abox->sfr + ABOX_SYSPOWER_STATUS, val,
				 !(val & ABOX_SYSPOWER_ON), 10,
				 ABOX_SYSPOWER_WAIT_US);
	on = abox_dmas_busy(abox);
	if (ret || on) {
		dev_err(dev, "not idle at suspend: SYSPOWER_STATUS %08x, DMAs busy %#x; AUD must stay on\n",
			val, on);
		abox_log_state(abox, "not idle");
		/* the ACP and its Q-channel are left as they are under it */
		if (abox->acp_qch_set)
			dev_info(dev, "CCLK_ACP Q-channel left disabled (QCHANNEL_DISABLE %08x)\n",
				 abox_readl(abox, ABOX_QCHANNEL_DISABLE));
	} else {
		abox_acp(abox, false);
		abox_acp_qch(abox, false);
		dev_info(dev, "idle: SYSPOWER_STATUS %08x, no DMA enabled or in progress\n",
			 val);
	}
	abox->hw_ready = false;
	return 0;
}

/*
 * The firmware: ABOX's GIC through EL3, SysMMU_AUD, the IPC queues, and the
 * boot and stop, all from debugfs "firmware" and all under cal_lock.
 */

/* stock's exynos_smc_readsfr(): 0 in a0 means a2 holds the value */
static unsigned long abox_el3_readsfr(unsigned long addr, u32 *val)
{
	struct arm_smccc_res res;

	arm_smccc_smc(SMC_CMD_REG, SMC_REG_ID_SFR_R(addr), 0, 0, 0, 0, 0, 0,
		      &res);
	if (!res.a0)
		*val = res.a2;
	return res.a0;
}

/*
 * The only EL3 writes this driver makes, stock's (see ABOX_GICC_PHYS):
 * GICC_PMR 0xff, GICD_CTLR 3, GICC_CTLR 3, the watchdog's ISENABLER bit, the
 * IPC doorbell, and the watchdog's ITARGETSR byte set to the AP with the
 * word's other three bytes as EL3 reads them just before. Any other address
 * or value is refused and nothing is written.
 */
static int abox_el3_writesfr(struct abox *abox, unsigned long addr, u32 val)
{
	static const struct { unsigned long addr; u32 val; } ok[] = {
		{ ABOX_GICC_PMR, 0xff },
		{ ABOX_GICD_CTLR, 0x3 },
		{ ABOX_GICC_CTLR, 0x3 },
		{ ABOX_GICD_ISENABLER(ABOX_IRQ_WDT), BIT(ABOX_IRQ_WDT % 32) },
		{ ABOX_GICD_SGIR, ABOX_SGIR_IPC },
	};
	struct arm_smccc_res res;
	bool allowed = false;
	u32 cur = 0;
	int i;

	for (i = 0; i < ARRAY_SIZE(ok); i++)
		if (addr == ok[i].addr && val == ok[i].val)
			allowed = true;
	if (addr == ABOX_GICD_ITARGETSR(ABOX_IRQ_WDT) &&
	    (val & 0xff) == BIT(ABOX_GIC_AP) &&
	    !abox_el3_readsfr(addr, &cur) && (cur & ~0xffU) == (val & ~0xffU))
		allowed = true;
	if (!allowed) {
		dev_err(abox->dev, "EL3 write %#lx <- %08x refused: not one of stock's ABOX GIC writes\n",
			addr, val);
		return -EPERM;
	}
	arm_smccc_smc(SMC_CMD_REG, SMC_REG_ID_SFR_W(addr), val, 0, 0, 0, 0, 0,
		      &res);
	if (res.a0) {
		dev_err(abox->dev, "EL3 write %#lx <- %08x: a0 %#lx\n", addr, val,
			res.a0);
		return -EIO;
	}
	return 0;
}

/* the page table entry for iova, 0 if it is not mapped */
static u32 abox_mmu_pte(struct abox *abox, u32 iova)
{
	u32 l1 = abox->lv1 ? abox->lv1[iova >> 20] : 0;
	u64 l2pa;

	if ((l1 & SYSMMU_FLAG_MASK) != SYSMMU_SLPD_FLAG)
		return l1;
	l2pa = (u64)(l1 & ~0x3fU) << 4;
	if (l2pa < abox->lv2_dma ||
	    l2pa >= abox->lv2_dma + SYSMMU_LV2_POOL * SYSMMU_LV2_BYTES)
		return 0;
	return abox->lv2[(l2pa - abox->lv2_dma) / 4 + ((iova >> 12) & 0xff)];
}

/*
 * Map [iova, iova + size) to [pa, pa + size): 1 MiB sections where both are
 * aligned, 4 KiB pages elsewhere, as iommu_map() splits stock's maps. The
 * tables are uncached: what is written here is what the SysMMU walks.
 */
static int abox_mmu_map(struct abox *abox, u32 iova, u64 pa, u32 size)
{
	if (!size || (iova | pa | size) & (SZ_4K - 1) ||
	    pa + size > BIT_ULL(36) || (u64)iova + size > BIT_ULL(32))
		return -EINVAL;
	while (size) {
		u32 *l1 = &abox->lv1[iova >> 20], *l2;
		u32 step = SZ_4K;
		u64 l2pa;

		if (!(iova & (SZ_1M - 1)) && !(pa & (SZ_1M - 1)) && size >= SZ_1M) {
			if (*l1)
				return -EEXIST;
			*l1 = SYSMMU_PTE(pa, SYSMMU_SECT_FLAG);
			step = SZ_1M;
		} else {
			if (!*l1) {
				if (abox->lv2_used == SYSMMU_LV2_POOL)
					return -ENOSPC;
				l2pa = abox->lv2_dma + abox->lv2_used++ * SYSMMU_LV2_BYTES;
				*l1 = SYSMMU_PTE(l2pa, SYSMMU_SLPD_FLAG);
			}
			if ((*l1 & SYSMMU_FLAG_MASK) != SYSMMU_SLPD_FLAG)
				return -EEXIST;
			l2pa = (u64)(*l1 & ~0x3fU) << 4;
			l2 = &abox->lv2[(l2pa - abox->lv2_dma) / 4 + ((iova >> 12) & 0xff)];
			if (*l2)
				return -EEXIST;
			*l2 = SYSMMU_PTE(pa, SYSMMU_SPAGE_FLAG);
		}
		iova += step;
		pa += step;
		size -= step;
	}
	/* the entries in memory before the SysMMU may walk them */
	wmb();
	return 0;
}

/*
 * A PCM buffer's 4 KiB pages unmapped, then stock's range invalidation
 * (samsung-iommu.c:160-168, from iotlb_sync after an unmap)
 */
static void abox_mmu_unmap(struct abox *abox, u32 iova, u32 size)
{
	u32 a, *l1, *l2;
	u64 l2pa;

	for (a = iova; a < iova + size; a += SZ_4K) {
		l1 = &abox->lv1[a >> 20];
		if ((*l1 & SYSMMU_FLAG_MASK) != SYSMMU_SLPD_FLAG)
			continue;
		l2pa = (u64)(*l1 & ~0x3fU) << 4;
		l2 = &abox->lv2[(l2pa - abox->lv2_dma) / 4 + ((a >> 12) & 0xff)];
		*l2 = 0;
	}
	/* the cleared entries in memory before the TLB is invalidated */
	wmb();
	if (!abox->mmu_on || abox_cmu_readable(abox, false) ||
	    !abox_sysmmu_readable(abox)) {
		dev_err(abox->dev, "IOVA %08x+%#x unmapped, SysMMU_AUD not readable: TLB not invalidated\n",
			iova, size);
		return;
	}
	writel(iova & ~(SZ_4K - 1), abox->sysmmu + SYSMMU_RANGE_START_VM0);
	writel((iova + size - 1) & ~(SZ_4K - 1), abox->sysmmu + SYSMMU_RANGE_END_VM0);
	writel(1, abox->sysmmu + SYSMMU_RANGE_INV_VM0);
}

/* SysMMU_AUD as tests 9 and 10 read it, or the boot is refused (reads only) */
static int abox_mmu_check(struct abox *abox)
{
	void __iomem *m = abox->sysmmu;
	u32 ctrl, cfg, ver, capa0, capa1, st, cvm, cfgvm;

	if (!m || abox->sysmmu_size < 0x9000 || !abox_sysmmu_readable(abox)) {
		dev_err(abox->dev, "boot: SysMMU_AUD not mapped (0x9000 bytes) or its clocks held off\n");
		return -ENODEV;
	}
	ctrl = readl(m + SYSMMU_CTRL);
	cfg = readl(m + SYSMMU_CFG);
	ver = readl(m + SYSMMU_VERSION);
	capa0 = readl(m + SYSMMU_CAPA0);
	capa1 = readl(m + SYSMMU_CAPA1);
	st = readl(m + SYSMMU_INT_STATUS);
	cvm = readl(m + SYSMMU_CTRL_VM0);
	cfgvm = readl(m + SYSMMU_CFG_VM0);
	dev_info(abox->dev, "boot: SysMMU_AUD CTRL %08x CFG %08x VERSION %08x CAPA0 %08x CAPA1 %08x INT_STATUS %08x CTRL_VM0 %08x CFG_VM0 %08x\n",
		 ctrl, cfg, ver, capa0, capa1, st, cvm, cfgvm);
	if (ver != SYSMMU_VERSION_AUD || capa1 != SYSMMU_CAPA1_AUD ||
	    !(capa0 & SYSMMU_CAPA0_CAPA1) || !FIELD_GET(SYSMMU_CAPA0_NUM_VM, capa0) ||
	    FIELD_GET(SYSMMU_CAPA1_NUM_TLB, capa1) <= sysmmu_aud_tlb[ARRAY_SIZE(sysmmu_aud_tlb) - 1].index ||
	    ctrl != SYSMMU_CTRL_AUD_BYPASS || cfg != SYSMMU_CFG_AUD || cvm ||
	    cfgvm != SYSMMU_CFG_VM0_AUD || st) {
		dev_err(abox->dev, "boot: SysMMU_AUD not as expected (VERSION %08x CAPA1 %08x, CAPA0 with CAPA1 and a VM, CTRL %08x CFG %08x CTRL_VM0 0 CFG_VM0 %08x, no fault): refused\n",
			SYSMMU_VERSION_AUD, SYSMMU_CAPA1_AUD, SYSMMU_CTRL_AUD_BYPASS,
			SYSMMU_CFG_AUD, SYSMMU_CFG_VM0_AUD);
		return -ENODEV;
	}
	return 0;
}

/*
 * Stock's __sysmmu_enable() for this SysMMU (samsung-iommu.c:182-247):
 * no-block mode (CAPA1 bit 15), so no BLOCK write; the TLB properties, QoS,
 * VM0's first-level table and invalidation, the global enable, then VM0's
 * enable with stall-on-fault (no sysmmu,async-fault in the DT).
 */
static void abox_mmu_enable(struct abox *abox)
{
	void __iomem *m = abox->sysmmu;
	u32 ctrl = readl(m + SYSMMU_CTRL), cfg = readl(m + SYSMMU_CFG), vm;
	int i;

	writel(0, m + SYSMMU_TLB_CFG(0));
	for (i = 0; i < ARRAY_SIZE(sysmmu_aud_tlb); i++) {
		u32 n = sysmmu_aud_tlb[i].index;

		writel(sysmmu_aud_tlb[i].cfg & SYSMMU_TLB_CFG_MASK,
		       m + SYSMMU_TLB_CFG(n));
		writel(sysmmu_aud_tlb[i].match_cfg & SYSMMU_TLB_MATCH_CFG_MASK,
		       m + SYSMMU_TLB_MATCH_CFG(n));
		writel(sysmmu_aud_tlb[i].match_id, m + SYSMMU_TLB_MATCH_ID(n));
	}
	cfg &= ~SYSMMU_CFG_QOS;
	cfg |= SYSMMU_CFG_QOS_OVERRIDE | FIELD_PREP(SYSMMU_CFG_QOS, SYSMMU_AUD_QOS);
	writel(cfg, m + SYSMMU_CFG);
	writel(abox->lv1_dma >> 12, m + SYSMMU_FLPT_BASE_VM0);
	writel(1, m + SYSMMU_ALL_INV_VM0);
	ctrl |= SYSMMU_CTRL_ENABLE;
	writel(ctrl, m + SYSMMU_CTRL);
	vm = readl(m + SYSMMU_CTRL_VM0) | SYSMMU_CTRL_VM_FAULT_STALL | SYSMMU_CTRL_ENABLE;
	writel(vm, m + SYSMMU_CTRL_VM0);
	abox->mmu_on = true;
	dev_info(abox->dev, "boot: SysMMU_AUD enabled as stock: TLB_CFG0 0, TLB1-5 cfg/match/id from the DT, CFG <- %08x, FLPT_BASE <- %08x (table %pad), ALL_INV <- 1, CTRL <- %08x, CTRL_VM0 <- %08x; read back CTRL %08x CFG %08x FLPT_BASE %08x CTRL_VM0 %08x STATUS %08x INT_STATUS %08x\n",
		 cfg, (u32)(abox->lv1_dma >> 12), &abox->lv1_dma,
		 ctrl, vm, readl(m + SYSMMU_CTRL), readl(m + SYSMMU_CFG),
		 readl(m + SYSMMU_FLPT_BASE_VM0), readl(m + SYSMMU_CTRL_VM0),
		 readl(m + SYSMMU_STATUS), readl(m + SYSMMU_INT_STATUS));
}

/*
 * SysMMU_AUD's fault interrupt: every fault logged (the first 32 in full),
 * then cleared as stock's handler does when a client asks for a retry
 * (samsung-iommu-fault.c:470-475,549-553). Stock panics otherwise. With the
 * firmware failed, nothing is written: the interrupt is disabled instead,
 * and after 256 faults too.
 */
static irqreturn_t abox_mmu_irq(int irq, void *data)
{
	static const char * const type[] = { "PTW access", "page", "reserved", "access" };
	struct abox *abox = data;
	u32 st, va, info, pte;
	unsigned int n, bit;

	if (abox_cmu_readable(abox, false) || !abox_sysmmu_readable(abox)) {
		dev_err(abox->dev, "SysMMU_AUD fault interrupt, SysMMU not readable: interrupt disabled\n");
		goto off;
	}
	st = readl(abox->sysmmu + SYSMMU_INT_STATUS);
	if (!st)
		return IRQ_NONE;
	va = readl(abox->sysmmu + SYSMMU_VM_FAULT_VA);
	info = readl(abox->sysmmu + SYSMMU_VM_FAULT_INFO);
	pte = abox_mmu_pte(abox, va);
	bit = __ffs(st);
	n = abox->mmu_faults++;
	if (n < ARRAY_SIZE(abox->fault)) {
		abox->fault[n].ns = local_clock();
		abox->fault[n].status = st;
		abox->fault[n].va = va;
		abox->fault[n].info = info;
	}
	if (n < SYSMMU_FAULTS_LOGGED)
		dev_err(abox->dev, "SysMMU_AUD fault %u: %s fault, %s at FAULT_VA %08x (%s, PTE %08x), INT_STATUS %08x (VM%u), TRANS_INFO %08x\n",
			n + 1, type[bit % 4],
			info & SYSMMU_FAULT_WRITE ? "WRITE" : "READ", va,
			pte ? "mapped" : "not mapped", pte, st, bit / 4, info);
	if (READ_ONCE(abox->cal) == CAL_FAILED) {
		dev_err(abox->dev, "SysMMU_AUD fault with the firmware failed: not cleared, interrupt disabled\n");
		goto off;
	}
	if (abox->mmu_faults >= SYSMMU_FAULTS_MAX) {
		dev_err(abox->dev, "SysMMU_AUD: %u faults: the last one left uncleared, interrupt disabled\n",
			abox->mmu_faults);
		goto off;
	}
	writel(st, abox->sysmmu + SYSMMU_INT_CLEAR);
	return IRQ_HANDLED;
off:
	abox->mmu_irq_off = true;
	disable_irq_nosync(irq);
	return IRQ_HANDLED;
}

/* the cores' PMU status, all three on */
static bool abox_cores_powered(struct abox *abox)
{
	u32 v;
	int i;

	for (i = 0; i < ARRAY_SIZE(abox_cores); i++)
		if (regmap_read(abox->pmu, PMU_CORE_STATUS(abox_cores[i].pmu), &v) ||
		    !(v & PMU_CORE_ON))
			return false;
	return true;
}

/* the cores' PCs (GPR blocks), read only while all three are powered */
static bool abox_read_pcs(struct abox *abox, u32 *pc)
{
	int i;

	if (!abox_cores_powered(abox) || abox_accessible(abox, false))
		return false;
	for (i = 0; i < ARRAY_SIZE(abox_cores); i++)
		pc[i] = abox_readl(abox, abox_cores[i].pc);
	return true;
}

/* stock's atime: ABOX timer 1 in ns (abox.c:2544-2548) */
static u64 abox_atime(struct abox *abox)
{
	if (!abox->timer || abox_gate_off(abox, CMU_GATE_BCLK_CNT))
		return 0;
	return div_u64(readq_relaxed(abox->timer + TIMER_CURVALUD_LSB1) *
		       TIMER_NS_MUL, TIMER_NS_DIV);
}

/* the IPC doorbell: SGI 15 to core 0 */
static int abox_ipc_doorbell(struct abox *abox)
{
	return abox_el3_writesfr(abox, ABOX_GICD_SGIR, ABOX_SGIR_IPC);
}

/*
 * Stock's abox_ipc_send() and abox_msg_send() (abox_ipc.c:113-215,
 * abox_msg.c:49-133): the whole 768-byte message as one data record, the
 * command with the system message's type and parameters, then the doorbell.
 * sync: stock's flush, up to 200 ms for the firmware to take it, the
 * doorbell rung again every 10 ms as stock's retry does.
 */
static int abox_ipc_send(struct abox *abox, const struct abox_ipc_msg *m, bool sync)
{
	void *q = abox->dram + ABOX_IPC_TX;
	s32 *ds = q + Q_DATA_IDX_S, *de = q + Q_DATA_IDX_E;
	s32 *cs = q + Q_CMD_IDX_S, *ce = q + Q_CMD_IDX_E;
	struct abox_msg_cmd c = {
		.id = m->ipcid, .cmd = m->msgtype,
		.arg = { m->param1, m->param2, m->param3 },
	};
	u32 len, size = 4 + sizeof(*m);
	s32 s, e, blank;
	u64 end;
	int n, ret;

	lockdep_assert_held(&abox->cal_lock);
	len = READ_ONCE(*(u32 *)(q + Q_DATA_LEN));
	if (!len || len > Q_DATA_SIZE)
		return -EIO;
	c.time_put = sched_clock();
	end = local_clock() + ABOX_IPC_SEND_NS;
	for (;;) {
		s = READ_ONCE(*ds);
		e = READ_ONCE(*de);
		if ((u32)s >= len || (u32)e >= len)
			return -EIO;
		if (s > e) {
			blank = s - e;
		} else {
			blank = len - e;
			/* reset the end only if there is room at the start */
			if (blank < size && s >= size) {
				WRITE_ONCE(*de, 0);
				e = 0;
				blank = s;
			}
		}
		if (blank >= size)
			break;
		if (local_clock() > end)
			return -EBUSY;
		cpu_relax();
	}
	*(s32 *)(q + Q_DATA_ELEM + e) = sizeof(*m);
	memcpy(q + Q_DATA_ELEM + e + 4, m, sizeof(*m));
	WRITE_ONCE(*de, (e + size) % len);
	c.data_idx = e;
	for (;;) {
		s = READ_ONCE(*ce);
		if ((u32)s >= Q_CMD_LEN || (u32)READ_ONCE(*cs) >= Q_CMD_LEN)
			return -EIO;
		if (READ_ONCE(*cs) != (s + 1) % Q_CMD_LEN)
			break;
		if (local_clock() > end)
			return -EBUSY;
		cpu_relax();
	}
	memcpy(q + Q_CMD_ELEM(s), &c, sizeof(c));
	/* the command and its data before the end index publishes them */
	mb();
	WRITE_ONCE(*ce, (s + 1) % Q_CMD_LEN);
	abox->tx_count++;
	ret = abox_ipc_doorbell(abox);
	if (ret || !sync)
		return ret;
	end = local_clock() + ABOX_IPC_FLUSH_NS;
	for (n = 1; READ_ONCE(*cs) != READ_ONCE(*ce); n++) {
		if (local_clock() > end)
			return -ETIMEDOUT;
		usleep_range(500, 1000);
		if (!(n % 10)) {
			ret = abox_ipc_doorbell(abox);
			if (ret)
				return ret;
		}
	}
	return 0;
}

static int abox_ipc_system(struct abox *abox, s32 type, s32 p1, s32 p2, s32 p3,
			   const u64 *b, int nb, bool sync)
{
	struct abox_ipc_msg m = {
		.ipcid = IPC_SYSTEM, .msgtype = type,
		.param1 = p1, .param2 = p2, .param3 = p3,
	};
	int i, ret;

	for (i = 0; i < nb; i++)
		m.u64[i] = b[i];
	ret = abox_ipc_send(abox, &m, sync);
	if (ret)
		dev_err(abox->dev, "IPC system message %#x not %s: %d\n", type,
			sync ? "taken" : "sent", ret);
	return ret;
}

/* stock's abox_notify_cpu_gear() (abox.c:968-997), with the clock the cores have */
static void abox_changed_gear(struct abox *abox)
{
	unsigned long hz = abox->cpu_clk ? clk_get_rate(abox->cpu_clk) : 0;
	u32 khz = hz ? hz / 1000 : ABOX_CPU_KHZ_SBOOT;
	u64 t = sched_clock();
	u32 ns = do_div(t, NSEC_PER_SEC);

	abox_ipc_system(abox, ABOX_CHANGED_GEAR, khz, (s32)t, ns, NULL, 0, false);
	dev_info(abox->dev, "firmware: CHANGED_GEAR %u kHz (CMU_TOP's AUD_CPU%s)\n",
		 khz, hz ? "" : " as S-Boot leaves it");
}

static void abox_ipc_handle(struct abox *abox, const struct abox_ipc_msg *m)
{
	struct abox_rx_rec *r = &abox->rx_log[abox->rx_count % ARRAY_SIZE(abox->rx_log)];
	u32 pc[3];

	r->ns = local_clock();
	r->ipcid = m->ipcid;
	r->type = m->msgtype;
	r->p1 = m->param1;
	r->p2 = m->param2;
	r->p3 = m->param3;
	if (m->ipcid != IPC_SYSTEM) {
		dev_info_ratelimited(abox->dev, "firmware message: IPC %d, type %d, %d %d\n",
				     m->ipcid, m->msgtype, m->param1, m->param2);
		return;
	}
	switch (m->msgtype) {
	case ABOX_BOOT_DONE:
		abox->version = m->param3;
		abox->boot_done = true;
		break;
	case ABOX_CHANGE_GEAR:
		dev_info(abox->dev, "firmware: CHANGE_GEAR %d (id %#x): no DVFS here\n",
			 m->param1, m->param2);
		abox_changed_gear(abox);
		break;
	case ABOX_REQUEST_SYSCLK:
		dev_info_ratelimited(abox->dev, "firmware: REQUEST_SYSCLK %d %d %d: no DVFS here\n",
				     m->param1, m->param2, m->param3);
		break;
	case ABOX_REPORT_LOG:
		dev_info(abox->dev, "firmware: REPORT_LOG id %d at %#x\n",
			 m->param1, m->param2);
		if (abox->nr_logs < ABOX_LOG_MAX) {
			abox->log_id[abox->nr_logs] = m->param1;
			abox->log_addr[abox->nr_logs++] = m->param2;
		}
		break;
	case ABOX_REPORT_FAULT:
		abox->fw_fault[0] = m->param1;
		abox->fw_fault[1] = m->param2;
		abox->fw_fault[2] = m->param3;
		if (abox_read_pcs(abox, pc))
			dev_err(abox->dev, "firmware: REPORT_FAULT %#x %#x %#x (%#x %#x); PCs core2 %08x core0 %08x core1 %08x\n",
				m->param1, m->param2, m->param3, m->s32[0], m->s32[1],
				pc[0], pc[1], pc[2]);
		else
			dev_err(abox->dev, "firmware: REPORT_FAULT %#x %#x %#x (%#x %#x)\n",
				m->param1, m->param2, m->param3, m->s32[0], m->s32[1]);
		break;
	default:
		dev_info_ratelimited(abox->dev, "firmware: system message %#x %d %d %d\n",
				     m->msgtype, m->param1, m->param2, m->param3);
	}
}

/* stock's abox_msg_recv() (abox_msg.c:157-196), until the queue is empty */
static void abox_ipc_rx(struct abox *abox)
{
	void *q = abox->dram + ABOX_IPC_RX;
	struct abox_msg_cmd c;
	struct abox_ipc_msg m;
	s32 s, e, n;
	u32 len;
	int i;

	lockdep_assert_held(&abox->cal_lock);
	len = READ_ONCE(*(u32 *)(q + Q_DATA_LEN));
	if (!len || len > Q_DATA_SIZE) {
		abox->rx_bad++;
		dev_err_ratelimited(abox->dev, "firmware RX queue length %u\n", len);
		return;
	}
	for (i = 0; i < Q_CMD_LEN; i++) {
		s = READ_ONCE(*(s32 *)(q + Q_CMD_IDX_S));
		e = READ_ONCE(*(s32 *)(q + Q_CMD_IDX_E));
		if (s == e)
			break;
		if ((u32)s >= Q_CMD_LEN || (u32)e >= Q_CMD_LEN) {
			abox->rx_bad++;
			dev_err_ratelimited(abox->dev, "firmware RX queue indices %d %d\n", s, e);
			break;
		}
		/* the command after the end index that published it */
		rmb();
		memcpy(&c, q + Q_CMD_ELEM(s), sizeof(c));
		n = c.data_idx + 4 <= len ?
		    READ_ONCE(*(s32 *)(q + Q_DATA_ELEM + c.data_idx)) : -1;
		if (n >= 0 && c.data_idx + 4 + n <= len) {
			memset(&m, 0, sizeof(m));
			memcpy(&m, q + Q_DATA_ELEM + c.data_idx + 4,
			       min_t(u32, n, sizeof(m)));
			WRITE_ONCE(*(s32 *)(q + Q_DATA_IDX_S),
				   (c.data_idx + 4 + n) % len);
		} else {
			abox->rx_bad++;
			dev_err_ratelimited(abox->dev, "firmware RX record %u/%d (command %#x)\n",
					    c.data_idx, n, c.cmd);
			n = -1;
		}
		/* the record read before the firmware may reuse it */
		mb();
		WRITE_ONCE(*(s32 *)(q + Q_CMD_IDX_S), (s + 1) % Q_CMD_LEN);
		abox->rx_count++;
		if (n >= 0)
			abox_ipc_handle(abox, &m);
	}
}

/* no interrupt from ABOX's GIC is taken here: the queue is polled */
static void abox_rx_work(struct work_struct *work)
{
	struct abox *abox = container_of(to_delayed_work(work), struct abox, rx_work);

	mutex_lock(&abox->cal_lock);
	if (abox->cal == CAL_RUNNING) {
		abox_ipc_rx(abox);
		schedule_delayed_work(&abox->rx_work, msecs_to_jiffies(20));
	}
	mutex_unlock(&abox->cal_lock);
}

/* a DMA's registers, read only: the line after BOOT_DONE */
static void abox_log_dma(struct abox *abox, const char *name, int idx, u32 base)
{
	dev_info(abox->dev, "after BOOT_DONE: %s%d CTRL %08x BUF_STR %08x BUF_END %08x BUF_OFFSET %08x BIT_CTRL %08x STATUS %08x STATUS_ADD %08x\n",
		 name, idx, abox_readl(abox, base + ABOX_DMA_CTRL),
		 abox_readl(abox, base + ABOX_DMA_BUF_STR),
		 abox_readl(abox, base + ABOX_DMA_BUF_END),
		 abox_readl(abox, base + ABOX_DMA_BUF_OFFSET),
		 abox_readl(abox, base + ABOX_DMA_BIT_CTRL),
		 abox_readl(abox, base + ABOX_DMA_STATUS),
		 abox_readl(abox, base + ABOX_DMA_STATUS_ADD));
}

/* from the first write of the boot on: everything stays, nothing more is written */
static int abox_cal_fail(struct abox *abox, const char *why, int ret)
{
	u32 pc[3], v = 0;

	abox->cal = CAL_FAILED;
	abox->cal_why = why;
	if (abox->dram)
		dev_err(abox->dev, "firmware: %s: RX queue %d/%d, TX queue %d/%d, %u sent, %u received\n",
			why, *(s32 *)(abox->dram + ABOX_IPC_RX + Q_CMD_IDX_S),
			*(s32 *)(abox->dram + ABOX_IPC_RX + Q_CMD_IDX_E),
			*(s32 *)(abox->dram + ABOX_IPC_TX + Q_CMD_IDX_S),
			*(s32 *)(abox->dram + ABOX_IPC_TX + Q_CMD_IDX_E),
			abox->tx_count, abox->rx_count);
	if (abox_read_pcs(abox, pc))
		dev_err(abox->dev, "firmware: %s: PCs core2 %08x core0 %08x core1 %08x\n",
			why, pc[0], pc[1], pc[2]);
	if (abox->sysreg && !abox_accessible(abox, false) &&
	    !abox_gate_off(abox, CMU_GATE_SYSREG))
		v = readl(abox->sysreg + SYSREG_CA32_STATUS);
	dev_err(abox->dev, "firmware %s (%d): CA32_STATUS %08x, %u SysMMU faults; no further write: the cores, ABOX and AUD stay as they are until reboot\n",
		why, ret, v, abox->mmu_faults);
	return ret;
}

static void abox_cal_free(struct abox *abox)
{
	if (abox->vss)
		dma_free_coherent(abox->dev, ABOX_VSS_SIZE, abox->vss, abox->vss_dma);
	if (abox->lv2)
		dma_free_coherent(abox->dev, SYSMMU_LV2_POOL * SYSMMU_LV2_BYTES,
				  abox->lv2, abox->lv2_dma);
	if (abox->lv1)
		dma_free_coherent(abox->dev, SYSMMU_LV1_BYTES, abox->lv1, abox->lv1_dma);
	if (abox->dram)
		memunmap(abox->dram);
	abox->vss = NULL;
	abox->lv2 = NULL;
	abox->lv1 = NULL;
	abox->dram = NULL;
	abox->lv2_used = 0;
}

/* the reserved region, the tables and stock's maps, in memory only */
static int abox_cal_prepare_maps(struct abox *abox)
{
	struct device *dev = abox->dev;
	struct reserved_mem *rmem;
	int i, ret;

	rmem = of_reserved_mem_lookup(abox->dram_np);
	if (!rmem || rmem->base != ABOX_DRAM_PHYS || rmem->size != ABOX_DRAM_SIZE ||
	    !of_property_read_bool(abox->dram_np, "no-map")) {
		dev_err(dev, "boot: the firmware's DRAM is not stock's no-map %#llx + %#x\n",
			ABOX_DRAM_PHYS, ABOX_DRAM_SIZE);
		return -ENODEV;
	}
	abox->dram = memremap(rmem->base, rmem->size, MEMREMAP_WC);
	abox->lv1 = dma_alloc_coherent(dev, SYSMMU_LV1_BYTES, &abox->lv1_dma, GFP_KERNEL);
	abox->lv2 = dma_alloc_coherent(dev, SYSMMU_LV2_POOL * SYSMMU_LV2_BYTES,
				       &abox->lv2_dma, GFP_KERNEL);
	abox->vss = dma_alloc_coherent(dev, ABOX_VSS_SIZE, &abox->vss_dma, GFP_KERNEL);
	if (!abox->dram || !abox->lv1 || !abox->lv2 || !abox->vss) {
		dev_err(dev, "boot: no memory for the DRAM map, the page table or the VSS buffer\n");
		return -ENOMEM;
	}
	if (abox->lv1_dma & (SYSMMU_LV1_BYTES - 1) ||
	    abox->lv2_dma & (SYSMMU_LV2_BYTES - 1)) {
		dev_err(dev, "boot: page table %pad / %pad not aligned\n",
			&abox->lv1_dma, &abox->lv2_dma);
		return -EINVAL;
	}
	ret = abox_mmu_map(abox, IOVA_DRAM_FIRMWARE, rmem->base, ABOX_DRAM_SIZE);
	ret = ret ?: abox_mmu_map(abox, IOVA_VSS_FIRMWARE, abox->vss_dma, ABOX_VSS_SIZE);
	for (i = 0; !ret && i < ARRAY_SIZE(abox_identity_maps); i++)
		ret = abox_mmu_map(abox, abox_identity_maps[i].addr,
				   abox_identity_maps[i].addr, abox_identity_maps[i].size);
	if (ret) {
		dev_err(dev, "boot: page table not built: %d\n", ret);
		return ret;
	}
	dev_info(dev, "boot: page table %pad (+%u second-level tables at %pad): IOVA %08x -> %pa (%#x, the firmware's DRAM), %08x -> %pad (%#x, VSS, zeroed), %08x/%08x/%08x identity (4 KiB: %s, %s, %s)\n",
		 &abox->lv1_dma, abox->lv2_used, &abox->lv2_dma,
		 IOVA_DRAM_FIRMWARE, &rmem->base, ABOX_DRAM_SIZE,
		 IOVA_VSS_FIRMWARE, &abox->vss_dma, ABOX_VSS_SIZE,
		 abox_identity_maps[0].addr, abox_identity_maps[1].addr,
		 abox_identity_maps[2].addr, abox_identity_maps[0].name,
		 abox_identity_maps[1].name, abox_identity_maps[2].name);
	return 0;
}

/*
 * Every check of the boot, reads only: refused with nothing written if one
 * fails. sfw and dfw are the two images, both released by the caller.
 */
static int abox_cal_checks(struct abox *abox, const struct firmware **sfw,
			   const struct firmware **dfw)
{
	static const struct { u32 off; const char *name; } gates[] = {
		{ CMU_GATE_ABOX_ACLK_IRQ, "ABOX ACLK_IRQ (its GIC)" },
		{ CMU_GATE_BCLK_CNT, "ABOX BCLK_CNT (its timer)" },
		{ CMU_GATE_CCLK_ASB, "ABOX CCLK_ASB" },
		{ CMU_GATE_CCLK_CA32, "ABOX CCLK_CA32" },
		{ CMU_GATE_SYSREG, "SYSREG_AUD PCLK" },
	};
	struct device *dev = abox->dev;
	u32 conf, st, v;
	size_t i, bad = 0;
	int ret;

	if (abox->fw != FW_GRANTED) {
		dev_err(dev, "boot: needs fw_grant=1 and its grant at probe\n");
		return -EPERM;
	}
	if (!abox->timer || !abox->dram_np || !abox->sram || !abox->sysreg ||
	    !abox->sysmmu || abox->mmu_irq <= 0 || !abox->aud_power) {
		dev_err(dev, "boot: the DT gives no timer, firmware DRAM, SRAM, SYSREG_AUD, SysMMU or its interrupt, or AUD power helper\n");
		return -ENODEV;
	}
	if (abox->streams) {
		dev_err(dev, "boot: %u PCM streams open\n", abox->streams);
		return -EBUSY;
	}
	ret = abox_accessible(abox, true);
	if (ret)
		return ret;
	v = abox_dmas_busy(abox);
	if (v) {
		dev_err(dev, "boot: DMAs %#x busy\n", v);
		return -EBUSY;
	}
	for (i = 0; i < ARRAY_SIZE(abox_cores); i++) {
		regmap_read(abox->pmu, abox_cores[i].pmu, &conf);
		regmap_read(abox->pmu, PMU_CORE_STATUS(abox_cores[i].pmu), &st);
		dev_info(dev, "boot: core%d PMU+%04x CONF %08x STATUS %08x\n",
			 abox_cores[i].id, abox_cores[i].pmu, conf, st);
		if ((conf | st) & PMU_CORE_ON) {
			dev_err(dev, "boot: core%d already powered: one boot per phone boot\n",
				abox_cores[i].id);
			return -EBUSY;
		}
	}
	for (i = 0; i < ARRAY_SIZE(gates); i++) {
		if (abox_gate_off(abox, gates[i].off)) {
			dev_err(dev, "boot: CMU_AUD %04x (%s) held off: %08x\n",
				gates[i].off, gates[i].name,
				readl(abox->cmu + gates[i].off));
			return -EIO;
		}
	}
	if (abox_top_gate_off(abox, TOP_GATE_AUD_CPU)) {
		dev_err(dev, "boot: CMU_TOP AUD_CPU gate held off: %08x\n",
			readl(abox->top_gates + TOP_GATE_AUD_CPU));
		return -EIO;
	}
	v = readl(abox->sysreg + SYSREG_CA32_STATUS);
	st = readl(abox->timer + TIMER_PRESET_LSB1);
	dev_info(dev, "boot: SYSREG_AUD CA32_STATUS %08x CA32_CON1 %08x, timer 1 PRESET_LSB %08x, CMU_AUD CCLK_CA32 %08x CCLK_ASB %08x BCLK_CNT %08x\n",
		 v, readl(abox->sysreg + SYSREG_CA32_CON1), st,
		 readl(abox->cmu + CMU_GATE_CCLK_CA32),
		 readl(abox->cmu + CMU_GATE_CCLK_ASB),
		 readl(abox->cmu + CMU_GATE_BCLK_CNT));
	if ((v & SYSREG_CA32_STANDBY_ALL) != SYSREG_CA32_STANDBY_ALL || st) {
		dev_err(dev, "boot: the cores not all in standby, or timer 1 not at reset (stock's has_reset): refused\n");
		return -EBUSY;
	}
	ret = abox_mmu_check(abox);
	if (ret)
		return ret;

	/* the SRAM image is still the one EL2 verified at probe */
	ret = request_firmware_direct(sfw, ABOX_FW_NAME, dev);
	if (ret) {
		dev_err(dev, "boot: %s not found (%d)\n", ABOX_FW_NAME, ret);
		return ret;
	}
	if (!(*sfw)->size || (*sfw)->size > ABOX_FW_SRAM_SIZE || (*sfw)->size % 4)
		bad = 1;
	for (i = 0; !bad && i < (*sfw)->size; i += 4) {
		u32 want;

		memcpy(&want, (*sfw)->data + i, 4);
		if (readl(abox->sram + i) != le32_to_cpu(want))
			bad++;
	}
	if (bad) {
		dev_err(dev, "boot: ABOX SRAM no longer holds %s as verified (%zu words differ)\n",
			ABOX_FW_NAME, bad);
		return -EIO;
	}
	ret = request_firmware_direct(dfw, ABOX_DRAM_FW_NAME, dev);
	if (ret) {
		dev_err(dev, "boot: %s not found (%d; firmware_class.path)\n",
			ABOX_DRAM_FW_NAME, ret);
		return ret;
	}
	if ((*dfw)->size < 4 || (*dfw)->size > ABOX_IPC_TX) {
		dev_err(dev, "boot: %s is %zu bytes: must be 4..%#x (below the IPC queues)\n",
			ABOX_DRAM_FW_NAME, (*dfw)->size, ABOX_IPC_TX);
		return -EINVAL;
	}
	dev_info(dev, "boot: %s %zu bytes in SRAM unchanged since the grant; %s %zu bytes\n",
		 ABOX_FW_NAME, (*sfw)->size, ABOX_DRAM_FW_NAME, (*dfw)->size);
	return 0;
}

/*
 * Stock's cold abox_enable() (abox.c:3357-3435) once the checks pass:
 * SysMMU_AUD enabled with the page table, the pads out of retention (stock
 * writes PMU 0x18a0 bit 11 every time; here only if it is clear), the GIC
 * init and the watchdog's route, the DRAM cleared and its image copied,
 * the queues' lengths (stock sets them at probe, abox_msg.c:205-218, and
 * the clear wipes them), slogargs "0", then the cores powered in DT order
 * (abox_core_power(), abox_core.c:104-120). BOOT_DONE is then waited for and
 * answered as stock's boot-done work does (abox.c:2069-2080): RESUME with
 * the AP's and ABOX's clocks, then CHANGED_GEAR.
 */
static int abox_cal_boot(struct abox *abox)
{
	struct device *dev = abox->dev;
	const struct firmware *sfw = NULL, *dfw = NULL;
	struct module *aud_owner = NULL;
	u32 v, w, pc[3];
	u64 t0, b[2];
	bool on;
	int i, ret;

	lockdep_assert_held(&abox->cal_lock);
	if (abox->cal != CAL_OFF) {
		dev_err(dev, "boot: firmware %s: one boot per phone boot\n",
			abox_cal_name[abox->cal]);
		return -EALREADY;
	}
	ret = abox_cal_checks(abox, &sfw, &dfw);
	ret = ret ?: abox_cal_prepare_maps(abox);
	if (!ret) {
		struct device_driver *drv = READ_ONCE(abox->aud_power->driver);

		aud_owner = drv ? drv->owner : NULL;
		if (!drv || (aud_owner && !try_module_get(aud_owner))) {
			dev_err(dev, "boot: the AUD power helper is not bound\n");
			ret = -ENODEV;
		}
	}
	if (!ret) {
		ret = devm_request_threaded_irq(dev, abox->mmu_irq, NULL, abox_mmu_irq,
						IRQF_ONESHOT, "abox-sysmmu", abox);
		if (ret) {
			dev_err(dev, "boot: SysMMU fault interrupt %d: %d\n",
				abox->mmu_irq, ret);
			module_put(aud_owner);
		}
	}
	if (!ret) {
		ret = pm_runtime_resume_and_get(dev);
		if (ret) {
			dev_err(dev, "boot: the path did not come up: %d\n", ret);
			devm_free_irq(dev, abox->mmu_irq, abox);
			module_put(aud_owner);
		}
	}
	if (ret) {
		abox_cal_free(abox);
		release_firmware(sfw);
		release_firmware(dfw);
		return ret;
	}

	/* no undo from here on */
	abox->cal = CAL_BOOTING;
	__module_get(THIS_MODULE);
	dev_info(dev, "boot: from here on this module, the AUD power helper, AUD and the runtime PM reference stay until reboot\n");

	regmap_read(abox->pmu, PMU_AUD_PAD, &v);
	if (!(v & BIT(11))) {
		regmap_update_bits(abox->pmu, PMU_AUD_PAD, BIT(11), BIT(11));
		regmap_read(abox->pmu, PMU_AUD_PAD, &w);
		dev_info(dev, "boot: PMU+18a0 (pads) %08x -> %08x\n", v, w);
	} else {
		dev_info(dev, "boot: PMU+18a0 %08x: pads already out of retention, not written\n", v);
	}

	abox_mmu_enable(abox);

	ret = abox_el3_writesfr(abox, ABOX_GICC_PMR, 0xff);
	ret = ret ?: abox_el3_writesfr(abox, ABOX_GICD_CTLR, 0x3);
	ret = ret ?: abox_el3_writesfr(abox, ABOX_GICC_CTLR, 0x3);
	if (!ret && abox_el3_readsfr(ABOX_GICD_ITARGETSR(ABOX_IRQ_WDT), &v))
		ret = -EIO;
	if (!ret) {
		u32 t = (v & ~0xffU) | BIT(ABOX_GIC_AP);

		ret = abox_el3_writesfr(abox, ABOX_GICD_ITARGETSR(ABOX_IRQ_WDT), t);
		dev_info(dev, "boot: ABOX GIC: PMR ff, GICD_CTLR 3, GICC_CTLR 3; ITARGETSR %#x %08x -> %08x (IRQ_WDT to the AP)\n",
			 ABOX_GICD_ITARGETSR(ABOX_IRQ_WDT), v, t);
	}
	ret = ret ?: abox_el3_writesfr(abox, ABOX_GICD_ISENABLER(ABOX_IRQ_WDT),
				       BIT(ABOX_IRQ_WDT % 32));
	if (ret) {
		ret = abox_cal_fail(abox, "an ABOX GIC write through EL3 failed", ret);
		goto out;
	}

	memset(abox->dram, 0, ABOX_DRAM_SIZE);
	memcpy(abox->dram, dfw->data, dfw->size);
	if (memcmp(abox->dram, dfw->data, dfw->size)) {
		ret = abox_cal_fail(abox, "the DRAM image read back wrong", -EIO);
		goto out;
	}
	*(u32 *)(abox->dram + ABOX_IPC_TX + Q_DATA_LEN) = Q_DATA_SIZE;
	*(u32 *)(abox->dram + ABOX_IPC_RX + Q_DATA_LEN) = Q_DATA_SIZE;
	writel(ABOX_SLOGARGS_NONE, abox->sram + ABOX_SRAM_SLOGARGS);
	/* the image and the queue lengths in DRAM before the cores run */
	wmb();
	dev_info(dev, "boot: DRAM %#llx cleared (%#x), %s copied to offset 0 and read back, queue lengths %#x, slogargs \"0\"\n",
		 ABOX_DRAM_PHYS, ABOX_DRAM_SIZE, ABOX_DRAM_FW_NAME, Q_DATA_SIZE);

	for (i = 0; i < ARRAY_SIZE(abox_cores); i++)
		regmap_update_bits(abox->pmu, abox_cores[i].pmu, PMU_CORE_ON, PMU_CORE_ON);
	t0 = local_clock();
	ret = read_poll_timeout(abox_cores_powered, on, on, 10, 10000, false, abox);
	if (ret) {
		dev_err(dev, "boot: the cores' PMU status not on within 10 ms: their GPRs not read\n");
	} else {
		for (i = 0; i < ARRAY_SIZE(abox->pc); i++) {
			abox_read_pcs(abox, abox->pc[i]);
			udelay(20);
		}
		abox->pc_read = true;
		dev_info(dev, "boot: cores powered; PCs core2 %08x %08x %08x %08x core0 %08x %08x %08x %08x core1 %08x %08x %08x %08x\n",
			 abox->pc[0][0], abox->pc[1][0], abox->pc[2][0], abox->pc[3][0],
			 abox->pc[0][1], abox->pc[1][1], abox->pc[2][1], abox->pc[3][1],
			 abox->pc[0][2], abox->pc[1][2], abox->pc[2][2], abox->pc[3][2]);
	}

	for (i = 0; i < ABOX_BOOT_WAIT_MS / 10 && !abox->boot_done; i++) {
		usleep_range(10000, 10500);
		abox_ipc_rx(abox);
		if (!abox->mmu_faults && !abox_sysmmu_readable(abox))
			continue;
		v = readl(abox->sysmmu + SYSMMU_INT_STATUS);
		if (v && !abox->mmu_faults)
			dev_err_ratelimited(dev, "boot: SysMMU_AUD INT_STATUS %08x, FAULT_VA %08x, and no fault interrupt yet\n",
					    v, readl(abox->sysmmu + SYSMMU_VM_FAULT_VA));
	}
	abox->boot_ns = local_clock() - t0;
	if (!abox->boot_done) {
		ret = abox_cal_fail(abox, "no BOOT_DONE", -ETIMEDOUT);
		goto out;
	}
	dev_info(dev, "Calliope is ready to sing (version %08x \"%c%c%c%c\") after %llu ms; %u messages, %u SysMMU faults\n",
		 abox->version,
		 isprint(abox->version >> 24) ? abox->version >> 24 : '.',
		 isprint((abox->version >> 16) & 0xff) ? (abox->version >> 16) & 0xff : '.',
		 isprint((abox->version >> 8) & 0xff) ? (abox->version >> 8) & 0xff : '.',
		 isprint(abox->version & 0xff) ? abox->version & 0xff : '.',
		 div_u64(abox->boot_ns, NSEC_PER_MSEC), abox->rx_count, abox->mmu_faults);
	abox_log_dma(abox, "RDMA", rdma_idx, ABOX_RDMA(rdma_idx));
	abox_log_dma(abox, "WDMA", nsrc_idx, ABOX_WDMA(nsrc_idx));
	dev_info(dev, "after BOOT_DONE: DMAs busy %#x, SYSPOWER %08x, QCHANNEL_DISABLE %08x, CA32_STATUS %08x\n",
		 abox_dmas_busy(abox), abox_readl(abox, ABOX_SYSPOWER_STATUS),
		 abox_readl(abox, ABOX_QCHANNEL_DISABLE),
		 readl(abox->sysreg + SYSREG_CA32_STATUS));
	if (abox_read_pcs(abox, pc))
		dev_info(dev, "after BOOT_DONE: PCs core2 %08x core0 %08x core1 %08x\n",
			 pc[0], pc[1], pc[2]);

	b[0] = sched_clock();
	b[1] = abox_atime(abox);
	ret = abox_ipc_system(abox, ABOX_RESUME, 0, 0, 0, b, 2, true);
	if (ret) {
		ret = abox_cal_fail(abox, "RESUME not taken", ret);
		goto out;
	}
	abox_changed_gear(abox);
	abox->cal = CAL_RUNNING;
	schedule_delayed_work(&abox->rx_work, msecs_to_jiffies(20));
	dev_info(dev, "firmware running: RESUME taken (AP %llu ns, ABOX %llu ns)\n",
		 b[0], b[1]);
out:
	release_firmware(sfw);
	release_firmware(dfw);
	return ret;
}

/*
 * Stock's abox_disable() (abox.c:3437-3469) without the core power-off it
 * does not have either: the handshake flag, CCLK_ACP's Q-channel disabled,
 * the ACP inactive, SUSPEND, then the WFI and standby polls (100 ms each,
 * abox.c:2465-2489, abox_core.c:158-209). If they fail nothing more is
 * written (stock resets ABOX there); otherwise SYSPOWER off and the
 * Q-channel enabled again. The cores stay powered, in WFI.
 */
static int abox_cal_stop(struct abox *abox)
{
	struct device *dev = abox->dev;
	u32 v, q, con, st;
	u64 b[2];
	int ret;

	lockdep_assert_held(&abox->cal_lock);
	if (abox->cal != CAL_RUNNING) {
		dev_err(dev, "stop: firmware %s\n", abox_cal_name[abox->cal]);
		return -EINVAL;
	}
	if (abox->streams) {
		dev_err(dev, "stop: %u PCM streams open\n", abox->streams);
		return -EBUSY;
	}
	if (abox_accessible(abox, true) || abox_gate_off(abox, CMU_GATE_SYSREG) ||
	    abox_gate_off(abox, CMU_GATE_BCLK_CNT))
		return abox_cal_fail(abox, "stop: ABOX, SYSREG_AUD or the timer not readable", -EIO);
	/* SYSPOWER is not dropped under a busy DMA: refused, nothing written */
	v = abox_dmas_busy(abox);
	if (v) {
		dev_err(dev, "stop: DMAs %#x busy: not stopped, the firmware left running\n", v);
		return -EBUSY;
	}
	abox_ipc_rx(abox);

	writel(ABOX_HOST_SUSPEND_HOLD, abox->sram + ABOX_SRAM_HNDSHK);
	q = abox_readl(abox, ABOX_QCHANNEL_DISABLE);
	abox_writel(abox, ABOX_QCHANNEL_DISABLE, q | ABOX_QCH_CCLK_ACP);
	con = readl(abox->sysreg + SYSREG_CA32_CON1);
	writel(con | SYSREG_CA32_AINACT, abox->sysreg + SYSREG_CA32_CON1);
	dev_info(dev, "stop: handshake \"host\"; QCHANNEL_DISABLE %08x -> %08x; CA32_CON1 %08x -> %08x (ACP inactive)\n",
		 q, abox_readl(abox, ABOX_QCHANNEL_DISABLE), con,
		 readl(abox->sysreg + SYSREG_CA32_CON1));

	b[0] = sched_clock();
	b[1] = abox_atime(abox);
	ret = abox_ipc_system(abox, ABOX_SUSPEND, 0, 0, 0, b, 2, true);
	if (ret)
		return abox_cal_fail(abox, "SUSPEND not taken", ret);
	ret = readl_poll_timeout(abox->timer + TIMER_PRESET_LSB1, v,
				 v == TIMER_PRESET_WFI, 100, ABOX_STOP_WAIT_US);
	st = 0;
	ret = ret ?: readl_poll_timeout(abox->sysreg + SYSREG_CA32_STATUS, st,
					(st & SYSREG_CA32_STANDBY_ALL) == SYSREG_CA32_STANDBY_ALL,
					100, ABOX_STOP_WAIT_US);
	dev_info(dev, "stop: timer 1 PRESET_LSB %08x (WFI is fffffffe), CA32_STATUS %08x (standby %08x)\n",
		 readl(abox->timer + TIMER_PRESET_LSB1),
		 readl(abox->sysreg + SYSREG_CA32_STATUS), SYSREG_CA32_STANDBY_ALL);
	if (ret)
		return abox_cal_fail(abox, "stop: no WFI or standby", -ETIMEDOUT);
	abox_ipc_rx(abox);

	abox_update(abox, ABOX_SYSPOWER_CTRL, ABOX_SYSPOWER_ON, 0);
	ret = readl_poll_timeout(abox->sfr + ABOX_SYSPOWER_STATUS, v,
				 !(v & ABOX_SYSPOWER_ON), 10, ABOX_SYSPOWER_WAIT_US);
	q = abox_readl(abox, ABOX_QCHANNEL_DISABLE);
	abox_writel(abox, ABOX_QCHANNEL_DISABLE, q & ~ABOX_QCH_CCLK_ACP);
	abox->cal = CAL_STOPPED;
	abox->hw_ready = false;
	dev_info(dev, "stop: SYSPOWER_STATUS %08x%s, QCHANNEL_DISABLE %08x; firmware stopped, the cores powered in WFI until reboot, DMAs busy %#x\n",
		 v, ret ? " (did not drop)" : "", abox_readl(abox, ABOX_QCHANNEL_DISABLE),
		 abox_dmas_busy(abox));
	return 0;
}

/* a firmware address: DRAM by its IOVA, or SRAM (the CA32's 0) */
static bool abox_fw_read(struct abox *abox, u32 addr, void *buf, u32 len)
{
	if (abox->dram && addr >= IOVA_DRAM_FIRMWARE &&
	    (u64)addr - IOVA_DRAM_FIRMWARE + len <= ABOX_DRAM_SIZE) {
		memcpy(buf, abox->dram + addr - IOVA_DRAM_FIRMWARE, len);
		return true;
	}
	if (abox->sram && addr && (u64)addr + len <= abox->sram_size &&
	    !abox_accessible(abox, false)) {
		memcpy_fromio(buf, abox->sram + addr, len);
		return true;
	}
	return false;
}

/* debugfs "firmware": the state; write "boot" or "stop" */
static int abox_fw_show(struct seq_file *s, void *unused)
{
	struct abox *abox = s->private;
	u32 v, w, pc[3];
	unsigned int i, n;

	mutex_lock(&abox->cal_lock);
	seq_printf(s, "STATE %s\n", abox_cal_name[abox->cal]);
	seq_printf(s, "WHY %s\n", abox->cal_why ?: "-");
	seq_printf(s, "GRANT %s\n", abox->fw == FW_GRANTED ? "granted" :
		   abox->fw == FW_FAILED ? "failed" : "off");
	seq_printf(s, "VERSION %08x\n", abox->version);
	seq_printf(s, "BOOT_MS %llu\n", div_u64(abox->boot_ns, NSEC_PER_MSEC));
	seq_printf(s, "IPC sent %u received %u bad %u\n", abox->tx_count,
		   abox->rx_count, abox->rx_bad);
	if (abox->dram)
		seq_printf(s, "QUEUES tx %d/%d rx %d/%d\n",
			   *(s32 *)(abox->dram + ABOX_IPC_TX + Q_CMD_IDX_S),
			   *(s32 *)(abox->dram + ABOX_IPC_TX + Q_CMD_IDX_E),
			   *(s32 *)(abox->dram + ABOX_IPC_RX + Q_CMD_IDX_S),
			   *(s32 *)(abox->dram + ABOX_IPC_RX + Q_CMD_IDX_E));
	seq_printf(s, "FAULTS %u%s\n", abox->mmu_faults,
		   abox->mmu_irq_off ? " (interrupt disabled)" : "");
	for (i = 0; i < min_t(u32, abox->mmu_faults, ARRAY_SIZE(abox->fault)); i++)
		seq_printf(s, "FAULT %u at %llu.%06llu s: FAULT_VA %08x %s %s INT_STATUS %08x TRANS_INFO %08x\n",
			   i + 1, div_u64(abox->fault[i].ns, NSEC_PER_SEC),
			   div_u64(abox->fault[i].ns % NSEC_PER_SEC, NSEC_PER_USEC),
			   abox->fault[i].va,
			   abox->fault[i].info & SYSMMU_FAULT_WRITE ? "WRITE" : "READ",
			   abox_mmu_pte(abox, abox->fault[i].va) ? "mapped" : "unmapped",
			   abox->fault[i].status, abox->fault[i].info);
	n = min_t(u32, abox->rx_count, ARRAY_SIZE(abox->rx_log));
	for (i = 0; i < n; i++) {
		struct abox_rx_rec *r = &abox->rx_log[(abox->rx_count - n + i) %
						      ARRAY_SIZE(abox->rx_log)];

		seq_printf(s, "RX ipc %d type %#x %d %d %d\n", r->ipcid, r->type,
			   r->p1, r->p2, r->p3);
	}
	for (i = 0; i < abox->nr_logs; i++)
		seq_printf(s, "LOG %u at %#x\n", abox->log_id[i], abox->log_addr[i]);
	seq_printf(s, "FW_FAULT %#x %#x %#x\n", abox->fw_fault[0],
		   abox->fw_fault[1], abox->fw_fault[2]);
	for (i = 0; i < ARRAY_SIZE(abox_cores); i++) {
		regmap_read(abox->pmu, abox_cores[i].pmu, &v);
		regmap_read(abox->pmu, PMU_CORE_STATUS(abox_cores[i].pmu), &w);
		seq_printf(s, "CORE%d CONF %08x STATUS %08x\n", abox_cores[i].id, v, w);
	}
	if (abox->pc_read)
		for (i = 0; i < ARRAY_SIZE(abox->pc); i++)
			seq_printf(s, "BOOT_PC %u: %08x %08x %08x\n", i,
				   abox->pc[i][0], abox->pc[i][1], abox->pc[i][2]);
	if (abox_read_pcs(abox, pc))
		seq_printf(s, "PC core2 %08x core0 %08x core1 %08x\n", pc[0], pc[1], pc[2]);
	if (!abox_accessible(abox, false)) {
		if (abox->sysreg && !abox_gate_off(abox, CMU_GATE_SYSREG))
			seq_printf(s, "CA32_STATUS %08x\n",
				   readl(abox->sysreg + SYSREG_CA32_STATUS));
		if (abox->timer && !abox_gate_off(abox, CMU_GATE_BCLK_CNT))
			seq_printf(s, "TIMER1_PRESET %08x\n",
				   readl(abox->timer + TIMER_PRESET_LSB1));
		if (abox->sysmmu && abox_sysmmu_readable(abox))
			seq_printf(s, "SYSMMU CTRL %08x CTRL_VM0 %08x INT_STATUS %08x FAULT_VA %08x\n",
				   readl(abox->sysmmu + SYSMMU_CTRL),
				   readl(abox->sysmmu + SYSMMU_CTRL_VM0),
				   readl(abox->sysmmu + SYSMMU_INT_STATUS),
				   readl(abox->sysmmu + SYSMMU_VM_FAULT_VA));
	}
	mutex_unlock(&abox->cal_lock);
	return 0;
}

static int abox_fw_open(struct inode *inode, struct file *file)
{
	return single_open(file, abox_fw_show, inode->i_private);
}

static ssize_t abox_fw_write(struct file *file, const char __user *ubuf,
			     size_t len, loff_t *ppos)
{
	struct abox *abox = ((struct seq_file *)file->private_data)->private;
	char buf[8] = { };
	int ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	mutex_lock(&abox->cal_lock);
	if (sysfs_streq(buf, "boot"))
		ret = abox_cal_boot(abox);
	else if (sysfs_streq(buf, "stop"))
		ret = abox_cal_stop(abox);
	else
		ret = -EINVAL;
	mutex_unlock(&abox->cal_lock);
	return ret ?: len;
}

static const struct file_operations abox_fw_fops = {
	.owner = THIS_MODULE,
	.open = abox_fw_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
	.write = abox_fw_write,
};

/*
 * debugfs "calliope_log": the firmware's log rings (REPORT_LOG), read only:
 * the reader index is not moved, as stock's drain would
 */
static int abox_log_show(struct seq_file *s, void *unused)
{
	struct abox *abox = s->private;
	u32 hdr[3], at, off, n;
	char *buf;
	unsigned int i;

	buf = kmalloc(SZ_4K, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	mutex_lock(&abox->cal_lock);
	for (i = 0; i < abox->nr_logs; i++) {
		at = abox->log_addr[i];
		if (!abox_fw_read(abox, at, hdr, sizeof(hdr)) ||
		    !hdr[2] || hdr[2] > SZ_1M || hdr[0] >= hdr[2]) {
			seq_printf(s, "== log %u at %#x: not readable\n", abox->log_id[i], at);
			continue;
		}
		seq_printf(s, "== log %u at %#x: writer %u reader %u size %u\n",
			   abox->log_id[i], at, hdr[0], hdr[1], hdr[2]);
		/* oldest first: from the writer to the end, then from 0 */
		for (off = 0; off < hdr[2]; off += n) {
			u32 pos = (hdr[0] + off) % hdr[2], j;

			n = min3(hdr[2] - off, hdr[2] - pos, (u32)SZ_4K);
			if (!abox_fw_read(abox, at + ABOX_LOG_HDR + pos, buf, n))
				break;
			for (j = 0; j < n; j++)
				if (buf[j])
					seq_putc(s, buf[j]);
		}
		seq_putc(s, '\n');
	}
	mutex_unlock(&abox->cal_lock);
	kfree(buf);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(abox_log);

/* UAIF1: the amps, playback (ABOX clocks). UAIF6: the mics (VTS clocks) */

static int abox_uaif_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct abox *abox = snd_soc_dai_get_drvdata(dai);
	unsigned int clk = fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK;

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_DSP_A:
	case SND_SOC_DAIFMT_I2S:
		break;
	default:
		return -EINVAL;
	}

	if (dai->id == ABOX_UAIF_MIC ? clk != SND_SOC_DAIFMT_BC_FC :
				       clk != SND_SOC_DAIFMT_BP_FP)
		return -EINVAL;

	abox->fmt[dai->id] = fmt;
	return 0;
}

static int abox_uaif_hw_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params,
			       struct snd_soc_dai *dai)
{
	struct abox *abox = snd_soc_dai_get_drvdata(dai);
	unsigned int id = dai->id;
	unsigned int fmt = abox->fmt[id];
	bool provider = (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) ==
			SND_SOC_DAIFMT_BP_FP;
	unsigned int ch = params_channels(params);
	unsigned int width = params_physical_width(params);
	unsigned long bclk = params_rate(params) * ch * width;
	u32 ctrl1;
	int ret;

	if (width != 16 && width != 24 && width != 32)
		return -EINVAL;

	if (provider) {
		if (abox_top_gate_off(abox, TOP_GATE_AUD_AUDIF0)) {
			/* opening it is a CMU_TOP write: not this driver's */
			dev_err(abox->dev, "AUDIF0 gated off in CMU_TOP (0x1a322010 = 0x%08x): no BCLK for UAIF%u\n",
				readl(abox->top_gates + TOP_GATE_AUD_AUDIF0), id);
			return -EIO;
		}
		if (abox->audif_rate % bclk || abox->audif_rate / bclk > 512) {
			dev_err(abox->dev, "BCLK %lu Hz not reachable from %lu Hz\n",
				bclk, abox->audif_rate);
			return -EINVAL;
		}
		ret = abox_cmu_set(abox, CMU_MUX_UAIF(id), CMU_MUX_SEL,
				   CMU_MUX_UAIF_AUDIF0);
		ret = ret ?: abox_cmu_set(abox, CMU_DIV_UAIF(id), CMU_DIV_RATIO,
					  abox->audif_rate / bclk - 1);
		if (ret) {
			dev_err(abox->dev, "UAIF%u clock mux/divider stuck busy\n", id);
			return ret;
		}
	}

	ctrl1 = FIELD_PREP(ABOX_UAIF_FORMAT, (ch - 1) | ((width / 8 - 1) << 3)) |
		FIELD_PREP(ABOX_UAIF_SLOT_MAX, ch - 1) |
		FIELD_PREP(ABOX_UAIF_SBIT_MAX, width - 1);
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) == SND_SOC_DAIFMT_DSP_A)
		ctrl1 |= ABOX_UAIF_WS_MODE |
			 FIELD_PREP(ABOX_UAIF_VALID_STR, width - 1) |
			 FIELD_PREP(ABOX_UAIF_VALID_END, width - 1);
	/* as the stock driver maps it: normal BCLK sets the polarity bit */
	switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_NF:
		ctrl1 |= ABOX_UAIF_BCLK_POLARITY;
		break;
	case SND_SOC_DAIFMT_NB_IF:
		ctrl1 |= ABOX_UAIF_BCLK_POLARITY | ABOX_UAIF_WS_POLAR;
		break;
	case SND_SOC_DAIFMT_IB_NF:
		break;
	case SND_SOC_DAIFMT_IB_IF:
		ctrl1 |= ABOX_UAIF_WS_POLAR;
		break;
	default:
		return -EINVAL;
	}

	abox_writel(abox, ABOX_UAIF_CTRL1(id), ctrl1);
	abox_writel(abox, ABOX_UAIF_CTRL0(id), ABOX_UAIF_CTRL0_RESET |
		    (provider ? ABOX_UAIF_MODE_PROVIDER : 0));
	/* SIFS1 feeds a clocked UAIF: no count of its own, as stock resets it */
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		abox_writel(abox, ABOX_SPUS_SIFS_CNT(1), 0);
	/* keep the UAIF's BCLK running while it is in use */
	abox_update(abox, ABOX_QCHANNEL_DISABLE, ABOX_QCH_BCLK_UAIF(id),
		    ABOX_QCH_BCLK_UAIF(id));

	dev_info(abox->dev, "UAIF%u %u ch x %u bit, BCLK %lu Hz%s (div %lu), CTRL1 0x%08x\n",
		 id, ch, width, bclk, provider ? "" : " (in)",
		 provider ? abox->audif_rate / bclk : 0, ctrl1);
	return 0;
}

static int abox_uaif_trigger(struct snd_pcm_substream *substream, int cmd,
			     struct snd_soc_dai *dai)
{
	struct abox *abox = snd_soc_dai_get_drvdata(dai);
	u32 en = substream->stream == SNDRV_PCM_STREAM_PLAYBACK ?
		 ABOX_UAIF_SPK_ENABLE : ABOX_UAIF_MIC_ENABLE;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		abox_update(abox, ABOX_UAIF_CTRL0(dai->id), en, en);
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		abox_update(abox, ABOX_UAIF_CTRL0(dai->id), en, 0);
		return 0;
	}
	return -EINVAL;
}

static int abox_uaif_hw_free(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	struct abox *abox = snd_soc_dai_get_drvdata(dai);

	if (abox->hw_ready)
		abox_update(abox, ABOX_QCHANNEL_DISABLE,
			    ABOX_QCH_BCLK_UAIF(dai->id), 0);
	return 0;
}

static const struct snd_soc_dai_ops abox_uaif_ops = {
	.set_fmt	= abox_uaif_set_fmt,
	.hw_params	= abox_uaif_hw_params,
	.trigger	= abox_uaif_trigger,
	.hw_free	= abox_uaif_hw_free,
};

/*
 * The microphones: SERIAL_LIF and the DMIC_AUD0-2 decimators, the codec end
 * of the capture link (DAI "abox-slif"), in stock's order. Every write is
 * logged with the value it replaced and what reads back.
 */

static const char * const slif_dmic_name[SLIF_NR_DMIC] = {
	"DMIC_AUD0", "DMIC_AUD1", "DMIC_AUD2",
};

/* CMU_AUD gates, none of which this driver opens: PCLKs first */
static const struct { u32 off; const char *name; } slif_aud_gates[] = {
	{ CMU_GATE_SLIF_PCLK, "SERIAL_LIF PCLK" },
	{ CMU_GATE_DMIC_PCLK(0), "DMIC_AUD0 PCLK" },
	{ CMU_GATE_DMIC_PCLK(1), "DMIC_AUD1 PCLK" },
	{ CMU_GATE_DMIC_PCLK(2), "DMIC_AUD2 PCLK" },
	{ CMU_GATE_SYSREG, "SYSREG_AUD PCLK" },
	{ CMU_GATE_SLIF_ACLK, "SERIAL_LIF ACLK" },
	{ CMU_GATE_SLIF_BCLK, "SERIAL_LIF BCLK" },
	{ CMU_GATE_SLIF_CCLK, "SERIAL_LIF CCLK" },
	{ CMU_GATE_SLIF_RSTN, "RSTNSYNC SERIAL_LIF" },
	{ CMU_GATE_SLIF_RSTN_SR, "RSTNSYNC_SR SERIAL_LIF" },
	{ CMU_GATE_DMIC_CLK(0), "DMIC_AUD0 CLK" },
	{ CMU_GATE_DMIC_DIV2(0), "DMIC_AUD0 DIV2" },
	{ CMU_GATE_DMIC_CLK(1), "DMIC_AUD1 CLK" },
	{ CMU_GATE_DMIC_DIV2(1), "DMIC_AUD1 DIV2" },
	{ CMU_GATE_DMIC_CLK(2), "DMIC_AUD2 CLK" },
	{ CMU_GATE_DMIC_DIV2(2), "DMIC_AUD2 DIV2" },
};

/* CMU_VTS gates (read only: mainline's clk-exynos2200 has no VTS gates) */
static const struct { u32 off; const char *name; } slif_vts_gates[] = {
	{ VTS_GATE_SYSREG, "SYSREG_VTS PCLK" },
	{ VTS_GATE_GPIO, "GPIO_VTS PCLK" },
	{ VTS_GATE_AUD_DMIC0, "CLKVTS_AUD_DMIC0" },
	{ VTS_GATE_AUD_DMIC1, "CLKVTS_AUD_DMIC1" },
	{ VTS_GATE_GLUE_DMIC_AUD_DIV2, "VTS_GLUE DMIC_AUD_DIV2" },
	{ VTS_GATE_GLUE_PAD_CLK(0), "VTS_GLUE DMIC_IF_PAD_CLK0" },
	{ VTS_GATE_GLUE_PAD_CLK(1), "VTS_GLUE DMIC_IF_PAD_CLK1" },
	{ VTS_GATE_GLUE_PAD_CLK(2), "VTS_GLUE DMIC_IF_PAD_CLK2" },
};

static bool abox_vts_on(struct abox *abox)
{
	u32 st = 0;

	return !regmap_read(abox->pmu, PMU_VTS_STATUS, &st) &&
	       (st & PMU_VTS_STATUS_ON);
}

/*
 * Whether the capture side may be touched: CMU_AUD and ABOX readable, the
 * VTS domain on, and no gate held off by hand that clocks a register this
 * driver reads or writes or the path itself. A block whose clock is held
 * off hangs the bus when read; opening a gate is not this driver's.
 */
static int abox_slif_check(struct abox *abox, bool log)
{
	struct abox_slif *s = &abox->slif;
	u32 st = 0;
	int i, ret;

	ret = abox_accessible(abox, log);
	if (ret)
		return ret;
	regmap_read(abox->pmu, PMU_VTS_STATUS, &st);
	if (!(st & PMU_VTS_STATUS_ON)) {
		if (log)
			dev_err(abox->dev, "VTS power domain is off (PMU VTS_STATUS %08x): no microphones\n",
				st);
		return -ENODEV;
	}
	for (i = 0; i < ARRAY_SIZE(slif_aud_gates); i++)
		if (abox_gate_off(abox, slif_aud_gates[i].off)) {
			if (log)
				dev_err(abox->dev, "CMU_AUD %s gate held off (+%04x = %08x): no microphones\n",
					slif_aud_gates[i].name, slif_aud_gates[i].off,
					readl(abox->cmu + slif_aud_gates[i].off));
			return -EIO;
		}
	for (i = 0; i < ARRAY_SIZE(slif_vts_gates); i++)
		if (gate_held_off(readl(s->vts_cmu + slif_vts_gates[i].off))) {
			if (log)
				dev_err(abox->dev, "CMU_VTS %s gate held off (+%04x = %08x): no microphones\n",
					slif_vts_gates[i].name, slif_vts_gates[i].off,
					readl(s->vts_cmu + slif_vts_gates[i].off));
			return -EIO;
		}
	if (gate_held_off(readl(s->top_vts_gate))) {
		if (log)
			dev_err(abox->dev, "CMU_TOP GATE_CLKCMU_VTS_DMIC held off (0x1a32219c = %08x): no microphones\n",
				readl(s->top_vts_gate));
		return -EIO;
	}
	return 0;
}

/* a logged read-modify-write of a 32-bit register */
static void slif_w(struct abox *abox, void __iomem *base, u32 off, u32 mask,
		   u32 val, const char *blk, const char *name)
{
	u32 old = readl(base + off), now = (old & ~mask) | (val & mask);

	writel(now, base + off);
	dev_info(abox->dev, "W %s+%04x %s: %08x -> %08x, read back %08x\n",
		 blk, off, name, old, now, readl(base + off));
}

/* a logged CMU_AUD mux or divider change, waited for as abox_cmu_set() does */
static int slif_cmu(struct abox *abox, u32 reg, u32 mask, u32 val,
		    const char *name)
{
	u32 old = readl(abox->cmu + reg);
	int ret = abox_cmu_set(abox, reg, mask, val);

	dev_info(abox->dev, "W CMU_AUD+%04x %s: %08x -> field %#x, read back %08x%s\n",
		 reg, name, old, val, readl(abox->cmu + reg),
		 ret ? " BUSY DID NOT CLEAR IN 1 ms" : "");
	return ret;
}

/* a CMU_VTS divider through the clock framework, exact or refused */
static int slif_clk_rate(struct abox *abox, int id, unsigned long rate,
			 const char *name)
{
	struct clk *clk = abox->slif.clk[id];
	unsigned long old = clk_get_rate(clk), now;
	int ret = clk_set_rate(clk, rate);

	now = clk_get_rate(clk);
	dev_info(abox->dev, "clk %s: %lu -> %lu Hz (asked %lu): %d\n", name,
		 old, now, rate, ret);
	if (!ret && now != rate)
		ret = -ERANGE;
	return ret;
}

/* gpv0-0..5, the six DMIC pads: CON, PUD and CONPDN, as the pinctrl state sets them */
static const u32 gpv0_off[3] = { GPV0_CON, GPV0_PUD, GPV0_CONPDN };
static const u32 gpv0_mask[3] = { GPV0_MASK4, GPV0_MASK4, GPV0_MASK2 };

static bool slif_pins_readable(struct abox *abox)
{
	return abox_vts_on(abox) &&
	       !gate_held_off(readl(abox->slif.vts_cmu + VTS_GATE_GPIO));
}

/*
 * The pads back as they were before the stream. The pinctrl core only
 * forgets a state it leaves (pinmux_disable_setting() writes nothing) and
 * the boot DT has no idle state for these pins, so without this the clock
 * pins would stay DMIC outputs with the bias off. Stock's idle state
 * (dmic-bus-clk0-idle etc., dt-r0s.dts:12766-12800) is function 0, no
 * pull; what is restored here is what the pins read before.
 */
static void slif_gpv0_restore(struct abox *abox)
{
	struct abox_slif *s = &abox->slif;
	u32 cur[3], now[3];
	int i;

	if (!slif_pins_readable(abox)) {
		dev_err(abox->dev, "gpv0 not readable now (VTS off or GPIO_VTS gated): DMIC pads left as the stream set them\n");
		return;
	}
	for (i = 0; i < 3; i++) {
		cur[i] = readl(s->vts_pins + gpv0_off[i]);
		now[i] = (cur[i] & ~gpv0_mask[i]) | (s->gpv0_old[i] & gpv0_mask[i]);
		if (now[i] != cur[i])
			writel(now[i], s->vts_pins + gpv0_off[i]);
	}
	dev_info(abox->dev, "W VTS_PINS gpv0-0..5 back as before the stream: CON %08x -> %08x, PUD %08x -> %08x, CONPDN %08x -> %08x; read back %08x %08x %08x\n",
		 cur[0], now[0], cur[1], now[1], cur[2], now[2],
		 readl(s->vts_pins + GPV0_CON), readl(s->vts_pins + GPV0_PUD),
		 readl(s->vts_pins + GPV0_CONPDN));
}

/*
 * The microphone bias, LDO26 of the S2MPS25 (see S2MPS25_LDO26M_CTRL), as
 * stock's DAPM supplies MICBIAS1-3 switch it at stream start: regulator_
 * enable() -> s2m_enable(), the enable bits [7:6] to 0b11 (normal mode),
 * the voltage bits untouched, through ACPM only. Read first: nothing is
 * written unless the voltage is inside stock's constraints (1.6-1.9 V) and
 * the rail is off (it is then switched on here, and off at shutdown) or
 * already on in normal mode (left as it is, on and untouched).
 */
static int abox_slif_bias_on(struct abox *abox)
{
	struct abox_slif *s = &abox->slif;
	const struct acpm_pmic_ops *ops = &s->acpm->ops->pmic;
	unsigned int uv;
	u8 v = 0, rb = 0;
	int ret, rret;

	if (s->bias_on)
		return 0;
	ret = ops->read_reg(s->acpm, S2MPS25_ACPM_CHAN, S2MPS25_TYPE_PM1,
			    S2MPS25_LDO26M_CTRL, S2MPS25_SID, &v);
	if (ret) {
		dev_err(abox->dev, "MICBIAS: LDO26M_CTRL (S2MPS25 PM1 0xd2) not read through ACPM: %d; not switched\n",
			ret);
		return ret;
	}
	uv = S2MPS25_LDO_UV(v);
	if (uv < MICBIAS_MIN_UV || uv > MICBIAS_MAX_UV) {
		dev_err(abox->dev, "MICBIAS: LDO26M_CTRL %02x is %u uV, outside stock's 1.6-1.9 V: not switched\n",
			v, uv);
		return -ERANGE;
	}
	if ((v & S2MPS25_LDO_ENABLE) == S2MPS25_LDO_ON) {
		dev_info(abox->dev, "MICBIAS: LDO26M_CTRL %02x: already on in normal mode, %u uV; left as it is\n",
			 v, uv);
		return 0;
	}
	if (v & S2MPS25_LDO_ENABLE) {
		dev_err(abox->dev, "MICBIAS: LDO26M_CTRL %02x: enable bits %lu, not off and not stock's normal mode: not switched\n",
			v, FIELD_GET(S2MPS25_LDO_ENABLE, v));
		return -EBUSY;
	}

	/* from here on shutdown switches it off again, whatever the answer */
	s->bias_old = v;
	s->bias_on = true;
	ret = ops->update_reg(s->acpm, S2MPS25_ACPM_CHAN, S2MPS25_TYPE_PM1,
			      S2MPS25_LDO26M_CTRL, S2MPS25_SID, S2MPS25_LDO_ON,
			      S2MPS25_LDO_ENABLE);
	rret = ops->read_reg(s->acpm, S2MPS25_ACPM_CHAN, S2MPS25_TYPE_PM1,
			     S2MPS25_LDO26M_CTRL, S2MPS25_SID, &rb);
	dev_info(abox->dev, "W S2MPS25 PM1+d2 LDO26M_CTRL (vdd_ldo26, MICBIAS1-3) through ACPM: %02x -> update value %02x mask %02x: %d; read back %02x (%d), %u uV\n",
		 v, S2MPS25_LDO_ON, (unsigned int)S2MPS25_LDO_ENABLE, ret, rb, rret,
		 S2MPS25_LDO_UV(rb));
	if (ret || rret || (rb & S2MPS25_LDO_ENABLE) != S2MPS25_LDO_ON ||
	    (rb & S2MPS25_LDO_VSEL) != (v & S2MPS25_LDO_VSEL)) {
		dev_err(abox->dev, "MICBIAS did not come on as asked\n");
		return ret ?: -EIO;
	}
	/* s2mps25's enable_time: S2MPS25_ENABLE_TIME_LDO 128 us (s2mps25-regulator.h:570) */
	usleep_range(1000, 1100);
	return 0;
}

/* stock's s2m_disable_regmap(): the enable bits back to 0b00, the rail as it was */
static void abox_slif_bias_off(struct abox *abox)
{
	struct abox_slif *s = &abox->slif;
	const struct acpm_pmic_ops *ops;
	u8 rb = 0;
	int ret, rret;

	if (!s->bias_on)
		return;
	ops = &s->acpm->ops->pmic;
	ret = ops->update_reg(s->acpm, S2MPS25_ACPM_CHAN, S2MPS25_TYPE_PM1,
			      S2MPS25_LDO26M_CTRL, S2MPS25_SID,
			      s->bias_old & S2MPS25_LDO_ENABLE,
			      S2MPS25_LDO_ENABLE);
	rret = ops->read_reg(s->acpm, S2MPS25_ACPM_CHAN, S2MPS25_TYPE_PM1,
			     S2MPS25_LDO26M_CTRL, S2MPS25_SID, &rb);
	dev_info(abox->dev, "W S2MPS25 PM1+d2 LDO26M_CTRL (vdd_ldo26, MICBIAS1-3) through ACPM: update value %02x mask %02x: %d; read back %02x (%d), %02x before the stream: %s\n",
		 (unsigned int)(s->bias_old & S2MPS25_LDO_ENABLE),
		 (unsigned int)S2MPS25_LDO_ENABLE, ret, rb,
		 rret, s->bias_old, !ret && !rret && rb == s->bias_old ?
		 "as found" : "NOT AS FOUND");
	s->bias_on = false;
}

/*
 * The undo of startup, for shutdown and for a startup that failed half
 * way (ASoC calls shutdown only after a startup that succeeded).
 */
static void abox_slif_undo(struct abox *abox)
{
	struct abox_slif *s = &abox->slif;
	int i;

	if (s->pins_on) {
		/* UAIF1's pins stay claimed; the DMIC pins are let go */
		pinctrl_select_state(abox->pinctrl, abox->pins_active);
		s->pins_on = false;
	}
	if (s->gpv0_saved) {
		slif_gpv0_restore(abox);
		s->gpv0_saved = false;
	}
	if (s->clk_on) {
		for (i = SLIF_NR_CLK - 1; i >= 0; i--)
			clk_disable_unprepare(s->clk[i]);
		s->clk_on = false;
	}
	abox_slif_bias_off(abox);
	s->opened = false;
}

static int abox_slif_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct abox *abox = snd_soc_dai_get_drvdata(dai);

	/* stock DT link uaif6: dsp_a, bitclock-inversion, the LIF the provider */
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_DSP_A ||
	    (fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_IB_NF ||
	    (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_BP_FP)
		return -EINVAL;
	abox->slif.fmt = fmt;
	return 0;
}

/*
 * slif_soc_startup() (slif_soc.c:1382-1464): the pads ("dmic%d_default" for
 * all three, through dmic_en_put() -> vts_port_cfg(), vts_res.c:146-181),
 * the clocks in use, MUX_CLK_AUD_SERIAL_LIF from 73.728 MHz, and the
 * decimators' register values stock writes at probe (set_default_gain(),
 * slif_soc.c:269-281) and restores at every startup (regcache_sync(),
 * :873-883).
 */
static int abox_slif_startup(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	struct abox *abox = snd_soc_dai_get_drvdata(dai);
	struct abox_slif *s = &abox->slif;
	int i, ret;

	if (s->missing) {
		dev_err(abox->dev, "no microphones: %s not in the DT\n", s->missing);
		return -ENODEV;
	}
	/* WDMA4 needs the firmware's ACP as RDMA8 does (test 10) */
	if (READ_ONCE(abox->cal) != CAL_RUNNING) {
		dev_err(abox->dev, "microphones only with the firmware running (debugfs firmware: boot)\n");
		return -EPERM;
	}
	if (s->opened)
		return -EBUSY;
	ret = abox_slif_check(abox, true);
	if (ret)
		return ret;
	s->opened = true;

	for (i = 0; i < 3; i++)
		s->gpv0_old[i] = readl(s->vts_pins + gpv0_off[i]);
	s->gpv0_saved = true;
	ret = pinctrl_select_state(abox->pinctrl, s->pins);
	if (ret) {
		dev_err(abox->dev, "pin state \"dmic\": %d\n", ret);
		goto undo;
	}
	s->pins_on = true;
	dev_info(abox->dev, "VTS_PINS gpv0 for the DMICs (pin state \"dmic\"): CON %08x -> %08x, PUD %08x -> %08x, CONPDN %08x -> %08x\n",
		 s->gpv0_old[0], readl(s->vts_pins + GPV0_CON),
		 s->gpv0_old[1], readl(s->vts_pins + GPV0_PUD),
		 s->gpv0_old[2], readl(s->vts_pins + GPV0_CONPDN));

	for (i = 0; i < SLIF_NR_CLK; i++) {
		ret = clk_prepare_enable(s->clk[i]);
		if (ret) {
			while (--i >= 0)
				clk_disable_unprepare(s->clk[i]);
			goto undo;
		}
	}
	s->clk_on = true;

	/* clk_set_rate(clk_mux_serial_lif, 73728000), slif_soc.c:1409-1440 */
	ret = slif_cmu(abox, CMU_MUX_SERIAL_LIF, CMU_MUX_SEL,
		       CMU_MUX_SERIAL_LIF_AUDIF0, "CLK_CON_MUX_MUX_CLK_AUD_SERIAL_LIF");
	if (ret)
		goto undo;

	for (i = 0; i < SLIF_NR_DMIC; i++) {
		slif_w(abox, s->dmic[i], DMIC_AUD_GAIN_MODE, ~0,
		       DMIC_AUD_GAIN_MODE_DEFAULT, slif_dmic_name[i], "GAIN_MODE");
		slif_w(abox, s->dmic[i], DMIC_AUD_MAX_SCALE_GAIN, ~0,
		       DMIC_AUD_MAX_SCALE_GAIN_DEFAULT, slif_dmic_name[i],
		       "MAX_SCALE_GAIN");
		slif_w(abox, s->dmic[i], DMIC_AUD_CONTROL, ~0,
		       DMIC_AUD_CONTROL_DEFAULT, slif_dmic_name[i], "CONTROL");
	}
	/* the volumes stock's regcache assumes; written only if not there */
	for (i = 0; i < SLIF_NR_DMIC; i++) {
		if (readl(s->sfr + SLIF_VOL_SET(i)) != SLIF_VOL_DEFAULT)
			slif_w(abox, s->sfr, SLIF_VOL_SET(i), ~0,
			       SLIF_VOL_DEFAULT, "SLIF", "VOL_SET");
		if (readl(s->sfr + SLIF_VOL_CHANGE(i)) != SLIF_VOL_CHANGE_DEFAULT)
			slif_w(abox, s->sfr, SLIF_VOL_CHANGE(i), ~0,
			       SLIF_VOL_CHANGE_DEFAULT, "SLIF", "VOL_CHANGE");
	}
	return 0;

undo:
	abox_slif_undo(abox);
	return ret;
}

/*
 * slif_soc_hw_params() (slif_soc.c:1181-1380) with the clock table's 48K_16
 * entry: SYS_SEL 0, DMIC_AUD 12.288 MHz, its DIV2 3.072 MHz, the serial
 * LIF 6.144 MHz * channels / 8. Stock's DAI offers 16 kHz only
 * (slif.c:150-172); 48 kHz is its table's own entry, and the rate
 * vts_clk_aud_set_rate() gives the pads either way.
 */
static int abox_slif_hw_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params,
			       struct snd_soc_dai *dai)
{
	struct abox *abox = snd_soc_dai_get_drvdata(dai);
	struct abox_slif *s = &abox->slif;
	unsigned int ch = params_channels(params);
	unsigned long lif = SLIF_LIF_8CH_RATE * ch / 8, src;
	int i, ret;

	if (params_rate(params) != SLIF_RATE || params_width(params) != 16 ||
	    ch != 2)
		return -EINVAL;
	if (s->en) {
		dev_err(abox->dev, "SLIF hw_params while it runs\n");
		return -EBUSY;
	}
	if (abox->audif_rate % lif || abox->audif_rate / lif > 512)
		return -EINVAL;
	ret = abox_slif_check(abox, true);
	if (ret)
		return ret;

	/* stock asks 73.728 MHz of VTS_DMIC_USER and DMIC_PAD at startup */
	src = clk_get_rate(clk_get_parent(s->clk[SLIF_CLK_DMIC0]));
	if (src != VTS_DMIC_SRC_RATE) {
		dev_err(abox->dev, "CMU_VTS DMIC_PAD runs at %lu Hz, not %lu (DMIC_USER %08x, DMIC_PAD %08x): not changed here\n",
			src, VTS_DMIC_SRC_RATE,
			readl(s->vts_cmu + VTS_CMU_DMIC_USER),
			readl(s->vts_cmu + VTS_CMU_MUX_DMIC_PAD));
		return -EINVAL;
	}
	ret = slif_clk_rate(abox, SLIF_CLK_DMIC0, SLIF_DMIC_AUD_RATE,
			    "DOUT_CLKVTS_AUD_DMIC0 (stock dmic_aud)");
	ret = ret ?: slif_clk_rate(abox, SLIF_CLK_DMIC1, SLIF_DMIC_DIV2_RATE,
				   "DOUT_CLKVTS_AUD_DMIC1 (stock dmic_aud_div2)");
	if (ret)
		return ret;
	dev_info(abox->dev, "CMU_VTS DMIC_USER %08x DMIC_PAD %08x DIV_AUD_DMIC0 %08x DIV_AUD_DMIC1 %08x\n",
		 readl(s->vts_cmu + VTS_CMU_DMIC_USER),
		 readl(s->vts_cmu + VTS_CMU_MUX_DMIC_PAD),
		 readl(s->vts_cmu + VTS_CMU_DIV_AUD_DMIC0),
		 readl(s->vts_cmu + VTS_CMU_DIV_AUD_DMIC1));

	/* clk_set_rate(clk_mux_dmic_aud0/1, ...): CMU_AUD takes CMU_VTS's clocks */
	ret = slif_cmu(abox, CMU_DMIC0_USER, CMU_USER_MUX_SEL, CMU_USER_MUX_SEL,
		       "PLL_CON0_MUX_CLKVTS_AUD_DMIC0_USER");
	ret = ret ?: slif_cmu(abox, CMU_DMIC1_USER, CMU_USER_MUX_SEL,
			      CMU_USER_MUX_SEL, "PLL_CON0_MUX_CLKVTS_AUD_DMIC1_USER");
	/* clk_set_rate(clk_serial_lif, 6144000 * ch / 8): BCLK of the LIF */
	ret = ret ?: slif_cmu(abox, CMU_DIV_SERIAL_LIF, CMU_DIV_RATIO,
			      abox->audif_rate / lif - 1,
			      "CLK_CON_DIV_DIV_CLK_AUD_SERIAL_LIF");
	if (ret)
		return ret;

	for (i = 0; i < SLIF_NR_DMIC; i++)
		slif_w(abox, s->dmic[i], DMIC_AUD_CONTROL, DMIC_AUD_CONTROL_SYS_SEL,
		       FIELD_PREP(DMIC_AUD_CONTROL_SYS_SEL, SLIF_SYS_SEL),
		       slif_dmic_name[i], "CONTROL (SYS_SEL)");
	slif_w(abox, s->sfr, SLIF_CONFIG_MASTER, SLIF_CFG_OP_C | SLIF_CFG_OP_D,
	       FIELD_PREP(SLIF_CFG_OP_C, ch - 1) | FIELD_PREP(SLIF_CFG_OP_D, 1),
	       "SLIF", "CONFIG_MASTER (OP_C, OP_D)");
	slif_w(abox, s->sfr, SLIF_CONFIG_SLAVE, SLIF_CFG_OP_C | SLIF_CFG_OP_D,
	       FIELD_PREP(SLIF_CFG_OP_C, ch - 1) | FIELD_PREP(SLIF_CFG_OP_D, 1),
	       "SLIF", "CONFIG_SLAVE (OP_C, OP_D)");
	/* which inputs the two slots carry ("SLIF Ch0/Ch1 Source") */
	slif_w(abox, s->sfr, SLIF_CHANNEL_MAP, SLIF_CHANNEL_MAP_PAIR, s->chmap,
	       "SLIF", "CHANNEL_MAP");
	return 0;
}

/* the bias at stream start, before the LIF, as stock's DAPM supplies */
static int abox_slif_enable(struct abox *abox);

static int abox_slif_prepare(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	struct abox *abox = snd_soc_dai_get_drvdata(dai);
	int ret;

	ret = abox_slif_bias_on(abox);
	return ret ?: abox_slif_enable(abox);
}

/*
 * slif_soc_dma_en(1) (slif_soc.c:1525-1705), stock's mute_stream(unmute),
 * in its order, then UAIF6 onto the LIF's clock. Errors here fail the
 * prepare (it is called from .prepare; the unmute after it finds it done).
 */
static int abox_slif_enable(struct abox *abox)
{
	struct abox_slif *s = &abox->slif;
	u32 pol = 0, val = 0;
	int i, ret;

	if (s->en)
		return 0;
	ret = abox_slif_check(abox, true);
	if (ret)
		return ret;

	/* slif_soc_set_fmt_master() (slif_soc.c:942-958): IB_NF, both 0 */
	switch (s->fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_IF:
	case SND_SOC_DAIFMT_IB_IF:
		pol = SLIF_CFG_WS_POLAR | SLIF_CFG_BCLK_POLAR;
		break;
	}
	slif_w(abox, s->sfr, SLIF_CONFIG_MASTER,
	       SLIF_CFG_WS_POLAR | SLIF_CFG_BCLK_POLAR, pol, "SLIF",
	       "CONFIG_MASTER (polarity)");
	slif_w(abox, s->sfr, SLIF_CONFIG_DONE, SLIF_DONE_MASTER | SLIF_DONE_ALL,
	       SLIF_DONE_MASTER | SLIF_DONE_ALL, "SLIF", "CONFIG_DONE");

	/*
	 * vts_clk_aud_set_rate(5) (vts_res.c:394-480): DMIC_IF 6.144 MHz and
	 * DMIC_IF_DIV2 ("dmic_sync") 3.072 MHz. Its VTS CPU and NOC clocks
	 * (clk_sys, clk_sys_mux) and its RCO mux are for the VTS firmware,
	 * which does not run here: not touched.
	 */
	ret = slif_clk_rate(abox, SLIF_CLK_DMIC_IF, VTS_DMIC_IF_RATE,
			    "DOUT_CLK_VTS_DMIC_IF (stock dmic_if)");
	ret = ret ?: slif_clk_rate(abox, SLIF_CLK_DMIC_SYNC, VTS_DMIC_SYNC_RATE,
				   "DOUT_CLK_VTS_DMIC_IF_DIV2 (stock dmic_sync)");
	if (ret)
		return ret;

	/* vts_set_sel_pad(1) (vts_res.c:356-372): the pads to AUD's decimators */
	slif_w(abox, s->vts_sysreg, VTS_SEL_PAD_AUD, ~0, 0x7, "SYSREG_VTS",
	       "SEL_PAD_AUD");
	slif_w(abox, s->vts_sysreg, VTS_SEL_PDM_REQ, ~0, 0x7, "SYSREG_VTS",
	       "SEL_PDM_REQ");
	slif_w(abox, s->vts_sysreg, VTS_SEL_PDM, ~0, 0x0, "SYSREG_VTS",
	       "SEL_PDM");
	slif_w(abox, abox->sysreg, SYSREG_AUD_SLIF_SEL, ~0,
	       SYSREG_AUD_SLIF_SEL_VAL, "SYSREG_AUD", "0x520");

	/* vts_pad_retention(false) (vts_soc_v2.c:93-99), only if not released yet */
	regmap_read(abox->pmu, PMU_VTS_PAD, &val);
	if (!(val & PMU_VTS_PAD_RELEASE)) {
		regmap_update_bits(abox->pmu, PMU_VTS_PAD, PMU_VTS_PAD_RELEASE,
				   PMU_VTS_PAD_RELEASE);
		regmap_read(abox->pmu, PMU_VTS_PAD, &pol);
		dev_info(abox->dev, "W PMU+30a0 PAD_RETENTION_VTS_OPTION: %08x -> mask %08lx val %08lx, read back %08x\n",
			 val, PMU_VTS_PAD_RELEASE, PMU_VTS_PAD_RELEASE, pol);
	} else {
		dev_info(abox->dev, "PMU+30a0 PAD_RETENTION_VTS_OPTION %08x: VTS pads already released, not written\n",
			 val);
	}

	/* slif_soc_set_dmic_aud(1) (slif_soc.c:283-304, v1.1.2) */
	for (i = 0; i < SLIF_NR_DMIC; i++)
		slif_w(abox, s->dmic[i], DMIC_AUD_ENABLE, ~0, DMIC_AUD_ENABLE_ON,
		       slif_dmic_name[i], "ENABLE");
	/* mute_ms 0: the inputs at once (slif_soc.c:1612-1648) */
	slif_w(abox, s->sfr, SLIF_INPUT_EN, SLIF_INPUT_EN_012, SLIF_INPUT_EN_012,
	       "SLIF", "INPUT_EN");
	slif_w(abox, s->sfr, SLIF_CTRL, SLIF_CTRL_MASTER_IF_EN | SLIF_CTRL_SPU_EN,
	       SLIF_CTRL_MASTER_IF_EN | SLIF_CTRL_SPU_EN, "SLIF", "CTRL");
	s->en = true;

	/*
	 * UAIF6, a clock consumer, onto the LIF's BCLK: stock's
	 * abox_if_hw_params() asks MUX_CLK_AUD_UAIF6 for UAIF_RATE_MUX_SLAVE
	 * (100 MHz: IOCLK_AUDIOCDCLK6, cmucal-node.c:307-316, 4836) and its
	 * divider for the same rate (ratio 1) (abox_if.c:439-450, 497-545).
	 * Stock does that at hw_params; here it is done with the LIF already
	 * running, so that the mux, which only switches with both clocks
	 * running, has its new one. Put back before the LIF stops.
	 */
	s->uaif6_mux_old = readl(abox->cmu + CMU_MUX_UAIF(ABOX_UAIF_MIC)) & CMU_MUX_SEL;
	s->uaif6_div_old = readl(abox->cmu + CMU_DIV_UAIF(ABOX_UAIF_MIC)) & CMU_DIV_RATIO;
	s->uaif6_set = true;
	ret = slif_cmu(abox, CMU_MUX_UAIF(ABOX_UAIF_MIC), CMU_MUX_SEL,
		       CMU_MUX_UAIF_IOCLK, "CLK_CON_MUX_MUX_CLK_AUD_UAIF6");
	ret = ret ?: slif_cmu(abox, CMU_DIV_UAIF(ABOX_UAIF_MIC), CMU_DIV_RATIO, 0,
			      "CLK_CON_DIV_DIV_CLK_AUD_UAIF6");
	if (ret) {
		/* a mux still busy is not written again */
		s->uaif6_stuck = true;
		dev_err(abox->dev, "UAIF6 clock mux/divider stuck busy: no capture, left as it is until reboot\n");
		return ret;
	}
	dev_info(abox->dev, "SLIF running: SLIF CTRL %08x CONFIG_MASTER %08x CONFIG_DONE %08x INPUT_EN %08x CHANNEL_MAP %08x DBG %08x %08x\n",
		 readl(s->sfr + SLIF_CTRL), readl(s->sfr + SLIF_CONFIG_MASTER),
		 readl(s->sfr + SLIF_CONFIG_DONE), readl(s->sfr + SLIF_INPUT_EN),
		 readl(s->sfr + SLIF_CHANNEL_MAP), readl(s->sfr + SLIF_DBG_INFO0),
		 readl(s->sfr + SLIF_DBG_INFO1));
	return 0;
}

/* slif_soc_dma_en(0), with UAIF6's clock put back first */
static int abox_slif_disable(struct abox *abox)
{
	struct abox_slif *s = &abox->slif;
	int i;

	if (!s->en)
		return 0;
	if (abox_slif_check(abox, true)) {
		dev_err(abox->dev, "SLIF not readable at stop: left running\n");
		return -EIO;
	}
	if (s->uaif6_set && !s->uaif6_stuck) {
		if (slif_cmu(abox, CMU_DIV_UAIF(ABOX_UAIF_MIC), CMU_DIV_RATIO,
			     s->uaif6_div_old, "CLK_CON_DIV_DIV_CLK_AUD_UAIF6") ||
		    slif_cmu(abox, CMU_MUX_UAIF(ABOX_UAIF_MIC), CMU_MUX_SEL,
			     s->uaif6_mux_old, "CLK_CON_MUX_MUX_CLK_AUD_UAIF6"))
			s->uaif6_stuck = true;
	}
	s->uaif6_set = false;

	slif_w(abox, s->sfr, SLIF_CONFIG_DONE, SLIF_DONE_MASTER | SLIF_DONE_ALL,
	       0, "SLIF", "CONFIG_DONE");
	/* vts_set_sel_pad(0) (vts_res.c:373-386), abox_write_sysreg(0x7, 0x520) */
	slif_w(abox, s->vts_sysreg, VTS_SEL_PAD_AUD, ~0, 0, "SYSREG_VTS",
	       "SEL_PAD_AUD");
	slif_w(abox, s->vts_sysreg, VTS_SEL_PDM_REQ, ~0, 0, "SYSREG_VTS",
	       "SEL_PDM_REQ");
	slif_w(abox, s->vts_sysreg, VTS_SEL_PDM, ~0, 0, "SYSREG_VTS", "SEL_PDM");
	slif_w(abox, abox->sysreg, SYSREG_AUD_SLIF_SEL, ~0,
	       SYSREG_AUD_SLIF_SEL_VAL, "SYSREG_AUD", "0x520");
	/* slif_soc_set_dmic_aud(0) writes nothing on v1.1.2 */
	slif_w(abox, s->sfr, SLIF_INPUT_EN, SLIF_INPUT_EN_012, 0, "SLIF",
	       "INPUT_EN");
	slif_w(abox, s->sfr, SLIF_CTRL, SLIF_CTRL_MASTER_IF_EN | SLIF_CTRL_SPU_EN,
	       0, "SLIF", "CTRL");
	s->en = false;
	for (i = 0; i < SLIF_NR_DMIC; i++)
		dev_dbg(abox->dev, "%s ENABLE %08x\n", slif_dmic_name[i],
			readl(s->dmic[i] + DMIC_AUD_ENABLE));
	return 0;
}

static int abox_slif_mute(struct snd_soc_dai *dai, int mute, int stream)
{
	struct abox *abox = snd_soc_dai_get_drvdata(dai);

	if (stream != SNDRV_PCM_STREAM_CAPTURE)
		return 0;
	return mute ? abox_slif_disable(abox) : abox_slif_enable(abox);
}

/* slif_soc_shutdown() (slif_soc.c:1466-1512), then the bias, as DAPM does */
static void abox_slif_shutdown(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	struct abox *abox = snd_soc_dai_get_drvdata(dai);

	abox_slif_disable(abox);
	abox_slif_undo(abox);
}

static const struct snd_soc_dai_ops abox_slif_ops = {
	.set_fmt	= abox_slif_set_fmt,
	.startup	= abox_slif_startup,
	.shutdown	= abox_slif_shutdown,
	.hw_params	= abox_slif_hw_params,
	.prepare	= abox_slif_prepare,
	.mute_stream	= abox_slif_mute,
};

/*
 * "SLIF Ch0 Source", "SLIF Ch1 Source": the LIF input (0-7) each captured
 * channel carries, CHANNEL_MAP's two low nibbles, applied at the next
 * stream's hw_params. Each decimator gives two inputs (DMIC_AUD0: 0/1,
 * DMIC_AUD1: 2/3, DMIC_AUD2: 4/5).
 */
static int abox_slif_src_get(struct snd_kcontrol *kc,
			     struct snd_ctl_elem_value *uc)
{
	struct abox *abox = snd_soc_component_get_drvdata(snd_kcontrol_chip(kc));
	struct soc_mixer_control *mc = (struct soc_mixer_control *)kc->private_value;

	uc->value.integer.value[0] = (abox->slif.chmap >> mc->shift) & 0xf;
	return 0;
}

static int abox_slif_src_put(struct snd_kcontrol *kc,
			     struct snd_ctl_elem_value *uc)
{
	struct abox *abox = snd_soc_component_get_drvdata(snd_kcontrol_chip(kc));
	struct soc_mixer_control *mc = (struct soc_mixer_control *)kc->private_value;
	long val = uc->value.integer.value[0];
	u32 old = abox->slif.chmap;

	if (val < 0 || val > 7)
		return -EINVAL;
	abox->slif.chmap = (old & ~(0xf << mc->shift)) | (val << mc->shift);
	return abox->slif.chmap != old;
}

static const struct snd_kcontrol_new abox_controls[] = {
	SOC_SINGLE_EXT("SLIF Ch0 Source", SND_SOC_NOPM, 0, 7, 0,
		       abox_slif_src_get, abox_slif_src_put),
	SOC_SINGLE_EXT("SLIF Ch1 Source", SND_SOC_NOPM, 4, 7, 0,
		       abox_slif_src_get, abox_slif_src_put),
};

/* debugfs "slif": the capture side's registers, read only, each block only while it can be read */
static int abox_slif_show(struct seq_file *m, void *unused)
{
	static const u32 sregs[] = {
		SLIF_CTRL, SLIF_CONFIG_MASTER, SLIF_CONFIG_SLAVE, SLIF_CONFIG_DONE,
		SLIF_SAMPLE_PCNT, SLIF_INPUT_EN, SLIF_VOL_SET(0), SLIF_VOL_SET(1),
		SLIF_VOL_SET(2), SLIF_VOL_SET(3), SLIF_VOL_CHANGE(0),
		SLIF_VOL_CHANGE(1), SLIF_VOL_CHANGE(2), SLIF_VOL_CHANGE(3),
		SLIF_CHANNEL_MAP, SLIF_DBG_INFO0, SLIF_DBG_INFO1,
	};
	static const struct { u32 off; const char *name; } cmu[] = {
		{ CMU_MUX_SERIAL_LIF, "MUX_SERIAL_LIF" },
		{ CMU_DIV_SERIAL_LIF, "DIV_SERIAL_LIF" },
		{ CMU_DMIC0_USER, "DMIC0_USER" },
		{ CMU_DMIC1_USER, "DMIC1_USER" },
		{ CMU_MUX_UAIF(ABOX_UAIF_MIC), "MUX_UAIF6" },
		{ CMU_DIV_UAIF(ABOX_UAIF_MIC), "DIV_UAIF6" },
	}, vts[] = {
		{ VTS_CMU_DMIC_USER, "DMIC_USER" },
		{ VTS_CMU_MUX_DMIC_PAD, "MUX_DMIC_PAD" },
		{ VTS_CMU_MUX_AUD_DMIC1, "MUX_AUD_DMIC1" },
		{ VTS_CMU_DIV_AUD_DMIC0, "DIV_AUD_DMIC0" },
		{ VTS_CMU_DIV_AUD_DMIC1, "DIV_AUD_DMIC1" },
		{ VTS_CMU_DIV_DMIC_IF, "DIV_DMIC_IF" },
		{ VTS_CMU_DIV_DMIC_IF_DIV2, "DIV_DMIC_IF_DIV2" },
	};
	static const char * const clk_name[SLIF_NR_CLK] = {
		"dmic0", "dmic1", "dmic-if", "dmic-sync",
	};
	struct abox *abox = m->private;
	struct abox_slif *s = &abox->slif;
	u32 aud = 0, vtsst = 0, vpad = 0, apad = 0;
	bool vts_ok;
	int i, j, ret;
	u8 v;

	regmap_read(abox->pmu, PMU_AUD_STATUS, &aud);
	regmap_read(abox->pmu, PMU_VTS_STATUS, &vtsst);
	regmap_read(abox->pmu, PMU_VTS_PAD, &vpad);
	regmap_read(abox->pmu, PMU_AUD_PAD, &apad);
	seq_printf(m, "PMU AUD_STATUS %08x VTS_STATUS %08x VTS_PAD %08x AUD_PAD %08x\n",
		   aud, vtsst, vpad, apad);
	seq_printf(m, "MISSING %s\n", s->missing ?: "none");
	seq_printf(m, "STREAM opened %d pins %d clocks %d running %d uaif6_set %d uaif6_stuck %d bias_on %d chmap %02x\n",
		   s->opened, s->pins_on, s->clk_on, s->en, s->uaif6_set,
		   s->uaif6_stuck, s->bias_on, s->chmap);
	if (s->missing)
		return 0;

	if (s->acpm) {
		ret = s->acpm->ops->pmic.read_reg(s->acpm, S2MPS25_ACPM_CHAN,
						  S2MPS25_TYPE_PM1,
						  S2MPS25_LDO26M_CTRL,
						  S2MPS25_SID, &v);
		if (ret)
			seq_printf(m, "MICBIAS LDO26M_CTRL not read: %d\n", ret);
		else
			seq_printf(m, "MICBIAS LDO26M_CTRL %02x: enable %lu (%s), %u uV\n",
				   v, FIELD_GET(S2MPS25_LDO_ENABLE, v),
				   (v & S2MPS25_LDO_ENABLE) == S2MPS25_LDO_ON ? "on" :
				   (v & S2MPS25_LDO_ENABLE) ? "other mode" : "off",
				   S2MPS25_LDO_UV(v));
	}
	for (i = 0; i < SLIF_NR_CLK; i++)
		seq_printf(m, "CLK %-9s %lu Hz\n", clk_name[i],
			   clk_get_rate(s->clk[i]));
	seq_printf(m, "CLK dmic0 parent %lu Hz\n",
		   clk_get_rate(clk_get_parent(s->clk[SLIF_CLK_DMIC0])));

	if (abox_accessible(abox, false)) {
		seq_puts(m, "AUD off or not readable: CMU_AUD, SLIF, DMIC_AUD not read\n");
		return 0;
	}
	for (i = 0; i < ARRAY_SIZE(cmu); i++)
		seq_printf(m, "CMU_AUD %-15s %04x: %08x\n", cmu[i].name,
			   cmu[i].off, readl(abox->cmu + cmu[i].off));
	for (i = 0; i < ARRAY_SIZE(slif_aud_gates); i++)
		seq_printf(m, "CMU_AUD gate %-23s %04x: %08x%s\n",
			   slif_aud_gates[i].name, slif_aud_gates[i].off,
			   readl(abox->cmu + slif_aud_gates[i].off),
			   abox_gate_off(abox, slif_aud_gates[i].off) ? " HELD OFF" : "");
	vts_ok = vtsst & PMU_VTS_STATUS_ON;
	if (vts_ok) {
		for (i = 0; i < ARRAY_SIZE(vts); i++)
			seq_printf(m, "CMU_VTS %-16s %04x: %08x\n", vts[i].name,
				   vts[i].off, readl(s->vts_cmu + vts[i].off));
		for (i = 0; i < ARRAY_SIZE(slif_vts_gates); i++)
			seq_printf(m, "CMU_VTS gate %-25s %04x: %08x%s\n",
				   slif_vts_gates[i].name, slif_vts_gates[i].off,
				   readl(s->vts_cmu + slif_vts_gates[i].off),
				   gate_held_off(readl(s->vts_cmu + slif_vts_gates[i].off)) ?
				   " HELD OFF" : "");
	} else {
		seq_puts(m, "VTS off: CMU_VTS, SYSREG_VTS, gpv0 not read\n");
	}
	seq_printf(m, "CMU_TOP GATE_CLKCMU_VTS_DMIC 219c: %08x\n",
		   readl(s->top_vts_gate));

	if (!abox_gate_off(abox, CMU_GATE_SLIF_PCLK)) {
		for (i = 0; i < ARRAY_SIZE(sregs); i++)
			seq_printf(m, "SLIF %04x: %08x\n", sregs[i],
				   readl(s->sfr + sregs[i]));
	}
	for (i = 0; i < SLIF_NR_DMIC; i++) {
		if (abox_gate_off(abox, CMU_GATE_DMIC_PCLK(i)))
			continue;
		seq_printf(m, "%s", slif_dmic_name[i]);
		for (j = 0; j <= DMIC_AUD_MAX_SCALE_GAIN; j += 4)
			seq_printf(m, " %02x: %08x", j, readl(s->dmic[i] + j));
		seq_putc(m, '\n');
	}
	if (!abox_gate_off(abox, CMU_GATE_SYSREG))
		seq_printf(m, "SYSREG_AUD 0520: %08x\n",
			   readl(abox->sysreg + SYSREG_AUD_SLIF_SEL));
	if (vts_ok && !gate_held_off(readl(s->vts_cmu + VTS_GATE_SYSREG)))
		seq_printf(m, "SYSREG_VTS SEL_PDM 0940: %08x SEL_PDM_REQ 0944: %08x SEL_PAD_AUD 1010: %08x\n",
			   readl(s->vts_sysreg + VTS_SEL_PDM),
			   readl(s->vts_sysreg + VTS_SEL_PDM_REQ),
			   readl(s->vts_sysreg + VTS_SEL_PAD_AUD));
	if (slif_pins_readable(abox))
		seq_printf(m, "VTS_PINS gpv0 CON %08x DAT %08x PUD %08x DRV %08x CONPDN %08x PUDPDN %08x\n",
			   readl(s->vts_pins + 0x00), readl(s->vts_pins + 0x04),
			   readl(s->vts_pins + 0x08), readl(s->vts_pins + 0x0c),
			   readl(s->vts_pins + 0x10), readl(s->vts_pins + 0x14));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(abox_slif);

/*
 * The capture side's regions, clocks, pin state and ACPM handle, all looked
 * up in the node itself (an overlay may have added them to a node whose
 * device was made at boot) and only mapped: nothing is read or written
 * here. Without any of them the playback path is as before and "abox-slif"
 * refuses to start.
 */
static void abox_slif_probe(struct abox *abox)
{
	static const struct { const char *name; resource_size_t min; } regs[] = {
		{ "slif", SLIF_DBG_INFO1 + 4 },
		{ "dmic0", DMIC_AUD_MAX_SCALE_GAIN + 4 },
		{ "dmic1", DMIC_AUD_MAX_SCALE_GAIN + 4 },
		{ "dmic2", DMIC_AUD_MAX_SCALE_GAIN + 4 },
		{ "vts-sysreg", VTS_SEL_PAD_AUD + 4 },
		{ "vts-cmu", VTS_CMU_SIZE },
		{ "vts-pins", 0x18 },
		{ "top-vts-gate", 4 },
	};
	static const char * const clks[SLIF_NR_CLK] = {
		"dmic0", "dmic1", "dmic-if", "dmic-sync",
	};
	struct abox_slif *s = &abox->slif;
	struct device *dev = abox->dev;
	void __iomem *map[ARRAY_SIZE(regs)];
	struct resource r;
	int i, idx;

	s->chmap = SLIF_CHANNEL_MAP_FIRST;
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		idx = of_property_match_string(dev->of_node, "reg-names",
					       regs[i].name);
		if (idx < 0 || of_address_to_resource(dev->of_node, idx, &r) ||
		    resource_size(&r) < regs[i].min) {
			s->missing = regs[i].name;
			goto out;
		}
		map[i] = devm_ioremap(dev, r.start, resource_size(&r));
		if (!map[i]) {
			s->missing = regs[i].name;
			goto out;
		}
	}
	s->sfr = map[0];
	for (i = 0; i < SLIF_NR_DMIC; i++)
		s->dmic[i] = map[1 + i];
	s->vts_sysreg = map[4];
	s->vts_cmu = map[5];
	s->vts_pins = map[6];
	s->top_vts_gate = map[7];
	if (!abox->sysreg) {
		s->missing = "sysreg";
		goto out;
	}

	for (i = 0; i < SLIF_NR_CLK; i++) {
		s->clk[i] = devm_clk_get(dev, clks[i]);
		if (IS_ERR(s->clk[i])) {
			dev_warn(dev, "clock %s: %ld\n", clks[i], PTR_ERR(s->clk[i]));
			s->clk[i] = NULL;
			s->missing = clks[i];
			goto out;
		}
	}
	s->pins = pinctrl_lookup_state(abox->pinctrl, "dmic");
	if (IS_ERR(s->pins)) {
		s->pins = NULL;
		s->missing = "pin state dmic";
		goto out;
	}
	s->acpm = devm_acpm_get_by_phandle(dev);
	if (IS_ERR(s->acpm)) {
		dev_warn(dev, "samsung,acpm-ipc: %ld\n", PTR_ERR(s->acpm));
		s->acpm = NULL;
		s->missing = "samsung,acpm-ipc";
		goto out;
	}
out:
	if (s->missing)
		dev_info(dev, "microphones: not available (%s missing)\n", s->missing);
	else
		dev_info(dev, "microphones: SLIF, DMIC_AUD0-2, SYSREG_VTS, CMU_VTS (read only), gpv0 and the bias through ACPM found; capture only with the firmware running\n");
}

static struct snd_soc_dai_driver abox_dais[] = {
	{
		.name = "abox-uaif1",
		.id = ABOX_UAIF_AMP,
		.playback = {
			.stream_name = "UAIF1 Playback",
			.channels_min = 2,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S32_LE,
		},
		.ops = &abox_uaif_ops,
	},
	{
		.name = "abox-uaif6",
		.id = ABOX_UAIF_MIC,
		.capture = {
			.stream_name = "UAIF6 Capture",
			.channels_min = 2,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
		.ops = &abox_uaif_ops,
	},
	{
		/* the microphones, the codec end of UAIF6's link */
		.name = "abox-slif",
		.id = ABOX_DAI_SLIF,
		.capture = {
			.stream_name = "SLIF Capture",
			.channels_min = 2,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
		.ops = &abox_slif_ops,
	},
};

/* PCM: RDMA playback, WDMA capture, positions from a period timer */

static const struct snd_pcm_hardware abox_pcm_hw = {
	.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats = SNDRV_PCM_FMTBIT_S32_LE,
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = 48000,
	.rate_max = 48000,
	.channels_min = 2,
	.channels_max = 2,
	.buffer_bytes_max = ABOX_BUFFER_BYTES,
	.period_bytes_min = 1024,
	.period_bytes_max = ABOX_PERIOD_BYTES_MAX,
	.periods_min = 2,
	.periods_max = 32,
};

static const struct snd_pcm_hardware abox_pcm_hw_capture = {
	.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = 48000,
	.rate_max = 48000,
	.channels_min = 2,
	.channels_max = 2,
	.buffer_bytes_max = ABOX_BUFFER_BYTES,
	.period_bytes_min = 1024,
	.period_bytes_max = ABOX_PERIOD_BYTES_MAX,
	.periods_min = 2,
	.periods_max = 32,
};

static u32 abox_dma_read(struct abox_dma *dma, u32 reg)
{
	return abox_readl(dma->abox, dma->base + reg);
}

static void abox_dma_write(struct abox_dma *dma, u32 reg, u32 val)
{
	abox_writel(dma->abox, dma->base + reg, val);
}

/* the SRAM ring mirrors the PCM buffer: period p of one is period p of the other */
static void abox_sram_copy(struct abox_dma *dma, struct snd_pcm_substream *substream,
			   unsigned int period)
{
	size_t bytes = snd_pcm_lib_period_bytes(substream);
	size_t off = (size_t)period * bytes;

	memcpy_toio(dma->abox->sram + ABOX_SRAM_RING_OFF + off,
		    substream->runtime->dma_area + off, bytes);
}

static enum hrtimer_restart abox_period_timer(struct hrtimer *timer)
{
	struct abox_dma *dma = container_of(timer, struct abox_dma, timer);
	struct snd_pcm_substream *substream = READ_ONCE(dma->substream);

	if (!substream)
		return HRTIMER_NORESTART;

	if (dma->status_n < ARRAY_SIZE(dma->status_log))
		dma->status_log[dma->status_n++] = abox_dma_read(dma, ABOX_DMA_STATUS);
	/*
	 * SRAM ring: run n has freed period n-1 to the application, which
	 * refilled period n-2 during the run before; that one is copied now,
	 * at least two periods before the RDMA comes back to it.
	 */
	dma->ticks++;
	if (dma->use_sram && dma->ticks >= 2)
		abox_sram_copy(dma, substream,
			       (dma->ticks - 2) % substream->runtime->periods);
	dma->sw_pos += snd_pcm_lib_period_bytes(substream);
	dma->sw_pos %= snd_pcm_lib_buffer_bytes(substream);
	snd_pcm_period_elapsed(substream);
	hrtimer_forward_now(timer, dma->period);
	return HRTIMER_RESTART;
}

static int abox_pcm_close(struct snd_soc_component *component,
			  struct snd_pcm_substream *substream);

static int abox_pcm_open(struct snd_soc_component *component,
			 struct snd_pcm_substream *substream)
{
	struct abox *abox = snd_soc_component_get_drvdata(component);
	struct abox_dma *dma = &abox->dma[substream->stream];
	int ret;

	/* streams only without the firmware or with it running */
	mutex_lock(&abox->cal_lock);
	if (abox->cal != CAL_OFF && abox->cal != CAL_RUNNING) {
		dev_err(abox->dev, "firmware %s: no stream until reboot\n",
			abox_cal_name[abox->cal]);
		mutex_unlock(&abox->cal_lock);
		return -EBUSY;
	}
	abox->streams++;
	mutex_unlock(&abox->cal_lock);
	ret = pm_runtime_resume_and_get(abox->dev);
	if (ret) {
		mutex_lock(&abox->cal_lock);
		abox->streams--;
		mutex_unlock(&abox->cal_lock);
		return ret;
	}

	snd_soc_set_runtime_hwparams(substream,
				     substream->stream == SNDRV_PCM_STREAM_PLAYBACK ?
				     &abox_pcm_hw : &abox_pcm_hw_capture);
	/* DMA addresses are 16-byte units; keep periods aligned */
	snd_pcm_hw_constraint_step(substream->runtime, 0,
				   SNDRV_PCM_HW_PARAM_PERIOD_BYTES, 64);
	snd_pcm_hw_constraint_step(substream->runtime, 0,
				   SNDRV_PCM_HW_PARAM_BUFFER_BYTES, 64);
	/* RBUF_OFFSET counts periods in 8 bits */
	snd_pcm_hw_constraint_minmax(substream->runtime,
				     SNDRV_PCM_HW_PARAM_PERIODS, 2, 32);
	snd_pcm_hw_constraint_integer(substream->runtime,
				      SNDRV_PCM_HW_PARAM_PERIODS);

	dma->use_sram = false;
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK && READ_ONCE(sram)) {
		if (abox->fw != FW_OFF) {
			/* the image's region belongs to EL2's grant now */
			dev_err(abox->dev, "sram=1 refused: the firmware step has used ABOX SRAM\n");
			abox_pcm_close(component, substream);
			return -EPERM;
		}
		if (!abox->sram) {
			dev_err(abox->dev, "sram=1 but no \"sram\" region in the DT\n");
			abox_pcm_close(component, substream);
			return -ENODEV;
		}
		/* the ring's size, and time for the copy two periods ahead */
		snd_pcm_hw_constraint_minmax(substream->runtime,
					     SNDRV_PCM_HW_PARAM_BUFFER_BYTES,
					     ABOX_SRAM_PERIODS_MIN * 1024,
					     ABOX_SRAM_RING_BYTES);
		snd_pcm_hw_constraint_minmax(substream->runtime,
					     SNDRV_PCM_HW_PARAM_PERIOD_BYTES,
					     1024, ABOX_SRAM_PERIOD_MAX);
		snd_pcm_hw_constraint_minmax(substream->runtime,
					     SNDRV_PCM_HW_PARAM_PERIODS,
					     ABOX_SRAM_PERIODS_MIN, 32);
		dma->use_sram = true;
	}
	return 0;
}

static int abox_pcm_close(struct snd_soc_component *component,
			  struct snd_pcm_substream *substream)
{
	struct abox *abox = snd_soc_component_get_drvdata(component);

	pm_runtime_mark_last_busy(abox->dev);
	pm_runtime_put_autosuspend(abox->dev);
	mutex_lock(&abox->cal_lock);
	abox->streams--;
	mutex_unlock(&abox->cal_lock);
	return 0;
}

/* with the firmware: the buffer unmapped from its IOVA */
static int abox_pcm_hw_free(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream)
{
	struct abox *abox = snd_soc_component_get_drvdata(component);
	struct abox_dma *dma = &abox->dma[substream->stream];

	mutex_lock(&abox->cal_lock);
	if (dma->iova_size && abox->cal == CAL_RUNNING) {
		abox_mmu_unmap(abox, dma->iova, dma->iova_size);
		dma->iova_size = 0;
	}
	mutex_unlock(&abox->cal_lock);
	return 0;
}

/*
 * With the firmware running: the path's routing again (the firmware may
 * have changed it), and the buffer mapped at stock's IOVA for this DMA
 * (abox.h:39-42) with 4 KiB pages, as SysMMU_AUD now translates.
 */
static int abox_pcm_map(struct abox *abox, struct abox_dma *dma,
			struct snd_pcm_substream *substream, dma_addr_t *addr)
{
	bool play = substream->stream == SNDRV_PCM_STREAM_PLAYBACK;
	size_t size = PAGE_ALIGN(snd_pcm_lib_buffer_bytes(substream));
	u32 iova = play ? IOVA_RDMA_BUFFER(rdma_idx) : IOVA_WDMA_BUFFER(nsrc_idx);
	u32 val, asrc;
	int ret;

	abox_path_setup(abox, true);
	val = abox_readl(abox, ABOX_SPUS_ASRC_ID(rdma_idx));
	asrc = (val >> ABOX_ASRC_ID_SHIFT(rdma_idx)) & ABOX_ASRC_ID;
	if (play && asrc < ABOX_NR_SPUS_ASRC) {
		dev_err(abox->dev, "SPUS chain %d is tied to ASRC%u now (ASRC_ID %08x): not started\n",
			rdma_idx, asrc, val);
		return -EBUSY;
	}
	if (dma->iova_size) {
		abox_mmu_unmap(abox, dma->iova, dma->iova_size);
		dma->iova_size = 0;
	}
	if (size > SZ_1M || *addr & (SZ_4K - 1))
		return -EINVAL;
	ret = abox_mmu_map(abox, iova, *addr, size);
	if (ret) {
		dev_err(abox->dev, "IOVA %08x+%#zx not mapped: %d\n", iova, size, ret);
		return ret;
	}
	dma->iova = iova;
	dma->iova_size = size;
	dev_info(abox->dev, "%s%d buffer %pad mapped at IOVA %08x+%#zx\n",
		 play ? "RDMA" : "WDMA", play ? rdma_idx : nsrc_idx, addr, iova, size);
	*addr = iova;
	return 0;
}

static int abox_pcm_hw_params(struct snd_soc_component *component,
			      struct snd_pcm_substream *substream,
			      struct snd_pcm_hw_params *params)
{
	struct abox *abox = snd_soc_component_get_drvdata(component);
	struct abox_dma *dma = &abox->dma[substream->stream];

	dma->format = (params_channels(params) - 1) |
		      ((params_physical_width(params) / 8 - 1) << 3);
	dma->period = ns_to_ktime(div_u64((u64)NSEC_PER_SEC *
					  params_period_size(params),
					  params_rate(params)));
	return 0;
}

static int abox_pcm_prepare(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream)
{
	struct abox *abox = snd_soc_component_get_drvdata(component);
	struct abox_dma *dma = &abox->dma[substream->stream];
	dma_addr_t addr = substream->runtime->dma_addr, end;
	size_t bytes = snd_pcm_lib_buffer_bytes(substream);
	bool cal, play = substream->stream == SNDRV_PCM_STREAM_PLAYBACK;
	u32 ctrl, val;
	int ret = 0;

	mutex_lock(&abox->cal_lock);
	cal = abox->cal == CAL_RUNNING;
	if (abox->cal != CAL_OFF && !cal)
		ret = -EIO;
	else if (cal)
		ret = abox_pcm_map(abox, dma, substream, &addr);
	mutex_unlock(&abox->cal_lock);
	if (ret)
		return ret;

	if (dma->use_sram) {
		void __iomem *ring = abox->sram + ABOX_SRAM_RING_OFF;

		if (bytes > ABOX_SRAM_RING_BYTES)
			return -EINVAL;
		/* the CPU's side of the SRAM first: a word written, read back */
		writel(0x5aa5c33c, ring);
		val = readl(ring);
		if (val != 0x5aa5c33c) {
			dev_err(abox->dev, "SRAM at %pa+%#x reads %08x after 5aa5c33c was written: not used\n",
				&abox->sram_phys, ABOX_SRAM_RING_OFF, val);
			return -EIO;
		}
		memset_io(ring, 0, bytes);
		addr = abox->sram_phys + ABOX_SRAM_RING_OFF;
	}
	if (upper_32_bits(addr) || upper_32_bits(addr + bytes - 1)) {
		dev_err(abox->dev, "buffer %pad above 4 GiB\n", &addr);
		return -EINVAL;
	}

	/* a capture buffer starts as 0xa5: what WDMA never wrote shows */
	if (!play)
		memset(substream->runtime->dma_area, 0xa5, bytes);
	dma->sw_pos = 0;
	dma->status_n = 0;
	dma->ticks = 0;
	dma->dma_addr = addr;
	if (abox_dma_read(dma, ABOX_DMA_CTRL) & ABOX_DMA_ENABLE)
		abox_dma_stop(abox, dma->base);

	/* DRAM buffer, the stream's format, no fade, sync mode or dummy start */
	ctrl = abox_dma_read(dma, ABOX_DMA_CTRL);
	if (cal) {
		/* stock's burst and AXCACHE again, whatever the firmware left */
		val = play ? ABOX_RDMA_CTRL_DEFAULT : ABOX_WDMA_CTRL_DEFAULT;
		if ((ctrl & (ABOX_DMA_BURST_LEN | ABOX_DMA_AXCACHE)) != val)
			dev_info(abox->dev, "%s%d CTRL %08x with the firmware: stock's burst and AXCACHE again\n",
				 play ? "RDMA" : "WDMA", play ? rdma_idx : nsrc_idx, ctrl);
		ctrl = (ctrl & ~(ABOX_DMA_BURST_LEN | ABOX_DMA_AXCACHE)) | val;
	}
	ctrl &= ~(ABOX_DMA_ENABLE | ABOX_DMA_DUMMY_START | ABOX_DMA_BUF_TYPE |
		  ABOX_DMA_FORMAT | ABOX_DMA_PACKED | ABOX_DMA_AUTO_FADE_IN |
		  ABOX_DMA_FUNC | ABOX_DMA_SYNC_MODE);
	ctrl |= FIELD_PREP(ABOX_DMA_FORMAT, dma->format);
	abox_dma_write(dma, ABOX_DMA_CTRL, ctrl);
	/* END is exclusive, OFFSET is the period size, STR_POINT the start */
	abox_dma_write(dma, ABOX_DMA_BUF_STR, lower_32_bits(addr));
	abox_dma_write(dma, ABOX_DMA_BUF_END, lower_32_bits(addr + bytes));
	abox_dma_write(dma, ABOX_DMA_BUF_OFFSET,
		       snd_pcm_lib_period_bytes(substream) & ABOX_DMA_PERIOD);
	abox_dma_write(dma, ABOX_DMA_STR_POINT, lower_32_bits(addr));
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		abox_dma_write(dma, ABOX_DMA_VOL_FACTOR,
			       min_t(uint, READ_ONCE(rdma_vol), 0x800000));
	} else {
		abox_dma_write(dma, ABOX_DMA_VOL_FACTOR, 0x800000);
		abox_dma_write(dma, ABOX_DMA_VOL_CHANGE, 0x10000);
	}
	/* the sample width handed to SPUS / taken from SPUM */
	abox_dma_write(dma, ABOX_DMA_BIT_CTRL,
		       (abox_dma_read(dma, ABOX_DMA_BIT_CTRL) &
			~ABOX_DMA_DST_BIT_WIDTH) |
		       FIELD_PREP(ABOX_DMA_DST_BIT_WIDTH,
				  FIELD_GET(GENMASK(4, 3), dma->format)));
	if (buf_update && substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		/* ENABLE was cleared above; the register reads 0 */
		abox_dma_write(dma, ABOX_DMA_BUF_CTRL, ABOX_DMA_BUF_UPDATE);
		dev_info(abox->dev, "RDMA%d BUF_CTRL <- 00000001 (BUF_UPDATE: buf_update); CTRL %08x STATUS %08x\n",
			 rdma_idx, abox_dma_read(dma, ABOX_DMA_CTRL),
			 abox_dma_read(dma, ABOX_DMA_STATUS));
	}
	end = addr + bytes;
	dev_info(abox->dev, "%s%d buffer: %s %pad-%pad (%s), %zu bytes, period %zu; CTRL %08x\n",
		 substream->stream == SNDRV_PCM_STREAM_PLAYBACK ? "RDMA" : "WDMA",
		 substream->stream == SNDRV_PCM_STREAM_PLAYBACK ? rdma_idx : nsrc_idx,
		 dma->use_sram ? "SRAM ring (copied from the DRAM PCM buffer)" : "DRAM",
		 &addr, &end, cal ? "IOVA, through SysMMU_AUD's page table" :
		 "DMA address = physical, no IOMMU", bytes,
		 snd_pcm_lib_period_bytes(substream),
		 abox_dma_read(dma, ABOX_DMA_CTRL));
	return 0;
}

static int abox_pcm_trigger(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream, int cmd)
{
	struct abox *abox = snd_soc_component_get_drvdata(component);
	struct abox_dma *dma = &abox->dma[substream->stream];

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		if (READ_ONCE(abox->cal) != CAL_OFF && READ_ONCE(abox->cal) != CAL_RUNNING)
			return -EIO;
		/* what the application has written so far: the whole ring */
		if (dma->use_sram)
			memcpy_toio(abox->sram + ABOX_SRAM_RING_OFF,
				    substream->runtime->dma_area,
				    snd_pcm_lib_buffer_bytes(substream));
		WRITE_ONCE(dma->substream, substream);
		spin_lock(&abox->lock);
		abox_dma_write(dma, ABOX_DMA_CTRL,
			       abox_dma_read(dma, ABOX_DMA_CTRL) | ABOX_DMA_ENABLE);
		spin_unlock(&abox->lock);
		hrtimer_start(&dma->timer, dma->period, HRTIMER_MODE_REL);
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		hrtimer_try_to_cancel(&dma->timer);
		WRITE_ONCE(dma->substream, NULL);
		spin_lock(&abox->lock);
		abox_dma_stop(abox, dma->base);
		spin_unlock(&abox->lock);
		return 0;
	}
	return -EINVAL;
}

static snd_pcm_uframes_t abox_pcm_pointer(struct snd_soc_component *component,
					  struct snd_pcm_substream *substream)
{
	struct abox *abox = snd_soc_component_get_drvdata(component);
	struct abox_dma *dma = &abox->dma[substream->stream];
	size_t period = snd_pcm_lib_period_bytes(substream);
	unsigned int pos;
	u32 status;

	if (READ_ONCE(swpos)) {
		pos = dma->sw_pos;
	} else {
		/* Samsung's v4 reading: the period index, then bytes within it */
		status = abox_dma_read(dma, ABOX_DMA_STATUS);
		if (status & ABOX_DMA_PROGRESS)
			pos = FIELD_GET(ABOX_DMA_RBUF_OFFSET, status) * period +
			      FIELD_GET(ABOX_DMA_RBUF_CNT, status);
		else
			pos = dma->sw_pos;
	}

	return bytes_to_frames(substream->runtime,
			       pos % snd_pcm_lib_buffer_bytes(substream));
}

static int abox_pcm_new(struct snd_soc_component *component,
			struct snd_soc_pcm_runtime *rtd)
{
	struct abox *abox = snd_soc_component_get_drvdata(component);

	/* no IOMMU on dev: the 32-bit mask keeps the buffers below 4 GiB */
	snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_DEV, abox->dev,
				       ABOX_BUFFER_BYTES, ABOX_BUFFER_BYTES);
	return 0;
}

/* debugfs "regs": reads only, and only while the block can be read */
static int abox_regs_show(struct seq_file *s, void *unused)
{
	struct abox *abox = s->private;
	static const struct { const char *name; u32 off; } regs[] = {
		{ "IP_INDEX", ABOX_IP_INDEX },
		{ "VERSION", ABOX_VERSION },
		{ "SYSPOWER_CTRL", ABOX_SYSPOWER_CTRL },
		{ "SYSPOWER_STATUS", ABOX_SYSPOWER_STATUS },
		{ "DYN_CLOCK_OFF", ABOX_DYN_CLOCK_OFF },
		{ "DYN_CLOCK_OFF1", ABOX_DYN_CLOCK_OFF1 },
		{ "DYN_CLOCK_OFF2", ABOX_DYN_CLOCK_OFF2 },
		{ "QCHANNEL_DISABLE", ABOX_QCHANNEL_DISABLE },
		{ "ROUTE_CTRL0", ABOX_ROUTE_CTRL0 },
		{ "SPUS_FC0", 0x0200 },
		{ "SPUS_FC4", 0x0210 },
		{ "SIFS_SEL0", 0x0240 },
		{ "SIFS_CH_CTRL0", ABOX_SPUS_SIFS_CH_CTRL0 },
		{ "SPUS_FLUSH", ABOX_SPUS_CTRL_FLUSH },
		{ "SPUS_ASRC_ID0", 0x0280 },
		{ "SPUS_ASRC_ID1", 0x0284 },
		{ "SPUS_ASRC_ID2", 0x0288 },
		{ "SIFS_CH_SEL0", ABOX_SPUS_SIFS_CH_SEL0 },
		{ "SIFS_CNT1", 0x02a4 },
		{ "SPUS_LATENCY0", ABOX_SPUS_LATENCY_CTRL0 },
		{ "SPUS_LATENCY1", ABOX_SPUS_LATENCY_CTRL1 },
		{ "SBANK_RDMA0", 0x0300 },
		{ "SBANK_RDMA8", 0x0320 },
		{ "UAIF1_CTRL0", 0x0c20 },
		{ "UAIF1_CTRL1", 0x0c24 },
		{ "UAIF1_CTRL2", 0x0c28 },
		{ "UAIF1_STATUS", 0x0c3c },
		{ "UAIF6_CTRL0", 0x0cc0 },
		{ "UAIF6_CTRL1", 0x0cc4 },
		{ "UAIF6_STATUS", 0x0cdc },
		/* the capture side: NSRC4's route, SPUM chain 4, its SRAM bank */
		{ "ROUTE_NSRC4", 0x0074 },
		{ "SPUM_FC4", 0x0408 },
		{ "SPUM_SIFS_SEL", 0x0440 },
		{ "SPUM_FLUSH", 0x0460 },
		{ "SIFM_CH_CTRL0", 0x0464 },
		{ "SPUM_ASRC_ID0", 0x0480 },
		{ "SPUM_ASRC_ID1", 0x0484 },
		{ "SBANK_NSRC4", 0x0510 },
	};
	static const char * const dmaregs[] = {
		"CTRL", "BUF_CTRL", "BUF_STR", "BUF_END", "BUF_OFFSET",
		"STR_POINT", "VOL_FACTOR", "VOL_CHANGE", "SBANK_LIMIT",
		"BIT_CTRL", NULL, "RAW_CNT", "STATUS", NULL, "STATUS_ADD",
	};
	static const char * const mmuregs[SYSMMU_NR_REGS] = {
		"CTRL", "CFG", "STATUS", "VERSION", "CAPA1", "INT_STATUS",
		"FAULT_VA", "FAULT_INFO", "CTRL_VM0", "CFG_VM0",
	};
	u32 mmu[SYSMMU_NR_REGS];
	int i, d;

	if (abox_accessible(abox, false)) {
		seq_puts(s, "AUD power domain off or ABOX clock gated: not read\n");
		return 0;
	}
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		seq_printf(s, "%-18s %04x: %08x\n", regs[i].name, regs[i].off,
			   abox_readl(abox, regs[i].off));
	for (d = 0; d < 2; d++) {
		u32 base = d ? ABOX_WDMA(nsrc_idx) : ABOX_RDMA(rdma_idx);

		for (i = 0; i < ARRAY_SIZE(dmaregs); i++)
			if (dmaregs[i])
				seq_printf(s, "%s%d_%-11s %04x: %08x\n",
					   d ? "WDMA" : "RDMA",
					   d ? nsrc_idx : rdma_idx, dmaregs[i],
					   base + 4 * i, abox_readl(abox, base + 4 * i));
		seq_printf(s, "%s%d_BUFFER     %s %pad\n", d ? "WDMA" : "RDMA",
			   d ? nsrc_idx : rdma_idx,
			   abox->dma[d].use_sram ? "sram" : "dram",
			   &abox->dma[d].dma_addr);
		for (i = 0; i < abox->dma[d].status_n; i++)
			seq_printf(s, "  STATUS at period %d: %08x\n", i + 1,
				   abox->dma[d].status_log[i]);
	}
	seq_printf(s, "CMU MUX_UAIF1 %08x DIV_UAIF1 %08x AUDIF0_USER %08x\n",
		   readl(abox->cmu + CMU_MUX_UAIF(1)),
		   readl(abox->cmu + CMU_DIV_UAIF(1)),
		   readl(abox->cmu + CMU_AUDIF0_USER));
	seq_printf(s, "CMU MUX_UAIF6 %08x DIV_UAIF6 %08x MUX_SERIAL_LIF %08x DIV_SERIAL_LIF %08x\n",
		   readl(abox->cmu + CMU_MUX_UAIF(ABOX_UAIF_MIC)),
		   readl(abox->cmu + CMU_DIV_UAIF(ABOX_UAIF_MIC)),
		   readl(abox->cmu + CMU_MUX_SERIAL_LIF),
		   readl(abox->cmu + CMU_DIV_SERIAL_LIF));
	seq_printf(s, "CMU ABOX_ACLK %08x QCH_ACLK %08x SMMU_APB %08x SMMU_S1 %08x\n",
		   readl(abox->cmu + CMU_GATE_ABOX_ACLK),
		   readl(abox->cmu + CMU_QCH_ABOX_ACLK),
		   readl(abox->cmu + CMU_GATE_SMMU_APB),
		   readl(abox->cmu + CMU_GATE_SMMU_S1));
	if (abox->sysreg && !abox_gate_off(abox, CMU_GATE_SYSREG))
		seq_printf(s, "SYSREG_CA32_STATUS %08x\nSYSREG_CA32_CON1   %08x\n",
			   readl(abox->sysreg + SYSREG_CA32_STATUS),
			   readl(abox->sysreg + SYSREG_CA32_CON1));
	seq_printf(s, "FW_STEP %s\n", abox->fw == FW_GRANTED ? "granted" :
		   abox->fw == FW_FAILED ? "failed" : "off");
	seq_printf(s, "ACP_QCH %s\nBUF_UPDATE %s\n",
		   abox->acp_qch_set ? "set" : acp_qch ? "not set" : "off",
		   buf_update ? "on" : "off");
	/* RDMA0-11 in bits 0-11, WDMA0-11 in 16-27: enabled or in progress */
	seq_printf(s, "DMAS_BUSY %08x\n", abox_dmas_busy(abox));
	if (!abox->sysmmu || !abox_sysmmu_readable(abox)) {
		seq_puts(s, "SysMMU_AUD not mapped or gated: not read\n");
		return 0;
	}
	abox_sysmmu_read(abox, mmu);
	for (i = 0; i < SYSMMU_NR_REGS; i++)
		if (i < 8 || mmu[4] & SYSMMU_CAPA1_VCR)
			seq_printf(s, "SYSMMU_%-11s %08x\n", mmuregs[i], mmu[i]);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(abox_regs);

static int abox_rdma8_err_show(struct seq_file *s, void *unused)
{
	struct abox *abox = s->private;
	static const struct {
		const char *name;
		unsigned long addr;
		unsigned int irq[2];	/* 0: none */
		const char *irq_name[2];
	} w[] = {
		{ "ISPENDR", ABOX_GICD_ISPENDR(ABOX_IRQ_RDMA8_ERR),
		  { ABOX_IRQ_RDMA8_ERR }, { "RDMA8_ERR" } },
		{ "ISACTIVER", ABOX_GICD_ISACTIVER(ABOX_IRQ_RDMA8_ERR),
		  { ABOX_IRQ_RDMA8_ERR }, { "RDMA8_ERR" } },
		{ "ISPENDR", ABOX_GICD_ISPENDR(ABOX_IRQ_CA32_AXI_ERR),
		  { ABOX_IRQ_CA32_AXI_ERR, ABOX_IRQ_RDMA8_BUF_EMPTY },
		  { "CA32_AXI_ERR", "RDMA8_BUF_EMPTY" } },
		{ "ISACTIVER", ABOX_GICD_ISACTIVER(ABOX_IRQ_CA32_AXI_ERR),
		  { ABOX_IRQ_CA32_AXI_ERR, ABOX_IRQ_RDMA8_BUF_EMPTY },
		  { "CA32_AXI_ERR", "RDMA8_BUF_EMPTY" } },
	};
	unsigned long ret;
	u32 val;
	int i, j;

	if (abox_accessible(abox, false)) {
		seq_puts(s, "AUD power domain off or ABOX clock gated: not read\n");
		return 0;
	}
	if (abox_gate_off(abox, CMU_GATE_ABOX_ACLK_IRQ)) {
		seq_printf(s, "ABOX GIC clock held off (CMU_AUD 0x2004 = %08x): not read\n",
			   readl(abox->cmu + CMU_GATE_ABOX_ACLK_IRQ));
		return 0;
	}
	for (i = 0; i < ARRAY_SIZE(w); i++) {
		val = 0;
		ret = abox_el3_readsfr(w[i].addr, &val);
		if (ret) {
			seq_printf(s, "ABOX_GIC_%-9s %08lx: EL3 refused the read (a0 %#lx)\n",
				   w[i].name, w[i].addr, ret);
			continue;
		}
		seq_printf(s, "ABOX_GIC_%-9s %08lx: %08x", w[i].name,
			   w[i].addr, val);
		for (j = 0; j < ARRAY_SIZE(w[i].irq) && w[i].irq[j]; j++)
			seq_printf(s, " %s(%u) %u", w[i].irq_name[j],
				   w[i].irq[j], (val >> (w[i].irq[j] % 32)) & 1);
		seq_putc(s, '\n');
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(abox_rdma8_err);

static const struct snd_soc_component_driver abox_component = {
	.name		= "exynos2200-abox",
	.controls	= abox_controls,
	.num_controls	= ARRAY_SIZE(abox_controls),
	.open		= abox_pcm_open,
	.close		= abox_pcm_close,
	.hw_params	= abox_pcm_hw_params,
	.hw_free	= abox_pcm_hw_free,
	.prepare	= abox_pcm_prepare,
	.trigger	= abox_pcm_trigger,
	.pointer	= abox_pcm_pointer,
	.pcm_new	= abox_pcm_new,
};

static void abox_debugfs_remove(void *dir)
{
	debugfs_remove_recursive(dir);
}

/* at unbind, after runtime PM is off: power the path down if it was up */
static void abox_power_off(void *data)
{
	struct abox *abox = data;

	if (abox->cal != CAL_OFF) {
		dev_info(abox->dev, "unbind with the firmware %s: nothing written, ABOX and AUD stay as they are\n",
			 abox_cal_name[abox->cal]);
		return;
	}
	if (!pm_runtime_status_suspended(abox->dev)) {
		abox_runtime_suspend(abox->dev);
		pm_runtime_set_suspended(abox->dev);
	}
}

static void abox_timers_cancel(void *data)
{
	struct abox *abox = data;

	hrtimer_cancel(&abox->dma[0].timer);
	hrtimer_cancel(&abox->dma[1].timer);
	cancel_delayed_work_sync(&abox->rx_work);
}

static void abox_put_device(void *dev)
{
	put_device(dev);
}

static void abox_node_put(void *np)
{
	of_node_put(np);
}

/*
 * The AUD power helper (exynos2200-aud-power), when the DT names one: a
 * managed device link makes the driver core unbind ABOX before the helper
 * switches AUD off, whatever order the modules are removed in.
 */
static int abox_link_aud_power(struct abox *abox)
{
	struct device *dev = abox->dev;
	struct platform_device *sup;
	struct device_node *np;
	struct device_link *link;
	int ret;

	np = of_parse_phandle(dev->of_node, "samsung,aud-power", 0);
	if (!np)
		return 0;
	sup = of_find_device_by_node(np);
	of_node_put(np);
	if (!sup || !READ_ONCE(sup->dev.driver)) {
		if (sup)
			put_device(&sup->dev);
		return dev_err_probe(dev, -EPROBE_DEFER, "AUD power helper not bound\n");
	}
	link = device_link_add(dev, &sup->dev, DL_FLAG_AUTOREMOVE_CONSUMER);
	if (!link) {
		put_device(&sup->dev);
		return dev_err_probe(dev, -EINVAL, "no device link to the AUD power helper\n");
	}
	/* kept: a firmware boot pins the helper's module */
	ret = devm_add_action_or_reset(dev, abox_put_device, &sup->dev);
	if (ret)
		return ret;
	abox->aud_power = &sup->dev;
	return 0;
}

static unsigned long abox_hvc(unsigned long fid, unsigned long a1,
			      unsigned long a2, unsigned long a3,
			      unsigned long a4)
{
	struct arm_smccc_res res;

	arm_smccc_hvc(fid, a1, a2, a3, a4, 0, 0, 0, &res);
	return res.a0;
}

/*
 * Stock's firmware step, once, at probe, with the AUD domain on, ABOX's
 * clock not held off and no DMA running: SRAM cleared, the image copied to
 * SRAM offset 0 and read back, then the verify and the stage-2 request
 * HVCs. Any failure stops it before the next step; nothing is undone (stock
 * has no undo but the release HVC, which it never calls).
 */
static void abox_fw_grant(struct abox *abox)
{
	struct device *dev = abox->dev;
	const struct firmware *fw;
	unsigned long x1, x4, ret;
	size_t i, bad = 0;
	u32 first = 0;
	int err;

	abox->fw = FW_FAILED;
	if (!abox->sram || abox->sram_phys != ABOX_FW_SRAM_PHYS ||
	    abox->sram_size < ABOX_FW_SRAM_SIZE) {
		dev_err(dev, "firmware step: the \"sram\" region is not stock's %#x + %#x: not done\n",
			ABOX_FW_SRAM_PHYS, ABOX_FW_SRAM_SIZE);
		return;
	}
	if (abox_accessible(abox, true)) {
		dev_err(dev, "firmware step: ABOX not accessible: not done\n");
		return;
	}
	if (abox_dmas_busy(abox)) {
		dev_err(dev, "firmware step: DMAs %#x busy: not done\n",
			abox_dmas_busy(abox));
		return;
	}
	err = request_firmware_direct(&fw, ABOX_FW_NAME, dev);
	if (err) {
		dev_err(dev, "firmware step: %s not found (%d; firmware_class.path): not done\n",
			ABOX_FW_NAME, err);
		return;
	}
	if (!fw->size || fw->size > ABOX_FW_SRAM_SIZE || fw->size % 4) {
		dev_err(dev, "firmware step: %s is %zu bytes (must be 4..%u, a multiple of 4): not done\n",
			ABOX_FW_NAME, fw->size, ABOX_FW_SRAM_SIZE);
		goto out;
	}
	memset_io(abox->sram, 0, ABOX_FW_SRAM_SIZE);
	memcpy_toio(abox->sram, fw->data, fw->size);
	memcpy(&first, fw->data, 4);
	dev_info(dev, "firmware step: %s, %zu bytes, first word %08x; SRAM %pa cleared (%#x bytes), image copied to offset 0\n",
		 ABOX_FW_NAME, fw->size, le32_to_cpu(first), &abox->sram_phys,
		 ABOX_FW_SRAM_SIZE);
	for (i = 0; i < fw->size; i += 4) {
		u32 want;

		memcpy(&want, fw->data + i, 4);
		if (readl(abox->sram + i) != le32_to_cpu(want))
			bad++;
	}
	if (bad) {
		dev_err(dev, "firmware step: %zu of %zu words read back wrong from SRAM: no HVC made\n",
			bad, fw->size / 4);
		goto out;
	}

	x1 = (unsigned long)ABOX_FW_ID << SUBSYSTEM_FW_NUM_SHIFT |
	     (unsigned long)S2MPU_SUBSYS_ABOX << SUBSYSTEM_INDEX_SHIFT;
	x4 = ALIGN(fw->size, SZ_4K);
	dev_info(dev, "firmware step: image read back OK; HVC %#x (verify) x1 %#lx x2 %#x x3 %#zx x4 %#lx\n",
		 HVC_FID_VERIFY_SUBSYSTEM_FW, x1, ABOX_FW_SRAM_PHYS, fw->size, x4);
	ret = abox_hvc(HVC_FID_VERIFY_SUBSYSTEM_FW, x1, ABOX_FW_SRAM_PHYS,
		       fw->size, x4);
	dev_info(dev, "firmware step: HVC %#x (verify) returned %#lx\n",
		 HVC_FID_VERIFY_SUBSYSTEM_FW, ret);
	if (ret) {
		dev_err(dev, "firmware step: EL2 did not verify the image (%#lx): no request made, no path\n",
			ret);
		goto out;
	}
	ret = abox_hvc(HVC_FID_REQUEST_FW_STAGE2_AP, S2MPU_SUBSYS_ABOX, 0, 0, 0);
	dev_info(dev, "firmware step: HVC %#x (stage-2 request) x1 %#x returned %#lx\n",
		 HVC_FID_REQUEST_FW_STAGE2_AP, S2MPU_SUBSYS_ABOX, ret);
	if (ret) {
		dev_err(dev, "firmware step: EL2 refused ABOX's stage-2 request (%#lx): no path\n",
			ret);
		goto out;
	}
	abox->fw = FW_GRANTED;
	dev_info(dev, "firmware step: granted; kept until reboot, the CA32 cores not powered, SRAM not touched again\n");
out:
	release_firmware(fw);
}

static int abox_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dentry *dir;
	struct resource *res;
	struct abox *abox;
	u32 val;
	int i, ret;

	if (rdma_idx < 0 || rdma_idx >= ABOX_NR_RDMA ||
	    nsrc_idx < 0 || nsrc_idx >= ABOX_NR_WDMA)
		return -EINVAL;

	abox = devm_kzalloc(dev, sizeof(*abox), GFP_KERNEL);
	if (!abox)
		return -ENOMEM;
	abox->dev = dev;
	platform_set_drvdata(pdev, abox);
	spin_lock_init(&abox->lock);
	mutex_init(&abox->cal_lock);
	INIT_DELAYED_WORK(&abox->rx_work, abox_rx_work);

	abox->pmu = syscon_regmap_lookup_by_phandle(dev->of_node,
						    "samsung,pmu-syscon");
	if (IS_ERR(abox->pmu))
		return dev_err_probe(dev, PTR_ERR(abox->pmu), "no PMU\n");
	abox->sfr = devm_platform_ioremap_resource_byname(pdev, "sfr");
	if (IS_ERR(abox->sfr))
		return PTR_ERR(abox->sfr);
	abox->cmu = devm_platform_ioremap_resource_byname(pdev, "cmu");
	if (IS_ERR(abox->cmu))
		return PTR_ERR(abox->cmu);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "top-gates");
	if (res) {
		/* CMU_TOP belongs to the clock driver: mapped here, not requested */
		abox->top_gates = devm_ioremap(dev, res->start, resource_size(res));
		if (!abox->top_gates)
			return -ENOMEM;
	}
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sram");
	if (res) {
		/* not touched before a playback stream with sram=1 */
		abox->sram = devm_ioremap_resource(dev, res);
		if (IS_ERR(abox->sram))
			return PTR_ERR(abox->sram);
		abox->sram_phys = res->start;
		abox->sram_size = resource_size(res);
		if (abox->sram_size < ABOX_SRAM_RING_OFF + ABOX_SRAM_RING_BYTES)
			return dev_err_probe(dev, -EINVAL, "\"sram\" region too small\n");
	}
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sysreg");
	if (res) {
		/* the AUD power helper maps it too: mapped here, not requested */
		abox->sysreg = devm_ioremap(dev, res->start, resource_size(res));
		if (!abox->sysreg)
			return -ENOMEM;
	}
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sysmmu");
	if (res) {
		abox->sysmmu = devm_ioremap_resource(dev, res);
		if (IS_ERR(abox->sysmmu))
			return PTR_ERR(abox->sysmmu);
		abox->sysmmu_size = resource_size(res);
	}

	ret = abox_link_aud_power(abox);
	if (ret)
		return ret;

	/*
	 * For the firmware boot only, none of them touched before it: the
	 * timer block, the reserved DRAM (memory-region, or for the runtime
	 * overlay, which cannot reference an unlabelled node, its path in
	 * samsung,dram-region), SysMMU_AUD's fault interrupt and the CA32
	 * clock. All four are looked up in the node itself, not in the
	 * platform device's resources: an overlay may have added them to a
	 * node the device was made from at boot.
	 */
	ret = of_property_match_string(dev->of_node, "reg-names", "timer");
	if (ret >= 0) {
		struct resource r;

		ret = of_address_to_resource(dev->of_node, ret, &r);
		if (ret)
			return dev_err_probe(dev, ret, "timer region\n");
		abox->timer = devm_ioremap(dev, r.start, resource_size(&r));
		if (!abox->timer)
			return -ENOMEM;
	}
	abox->dram_np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!abox->dram_np) {
		const char *path;

		if (!of_property_read_string(dev->of_node, "samsung,dram-region", &path))
			abox->dram_np = of_find_node_by_path(path);
	}
	if (abox->dram_np) {
		ret = devm_add_action_or_reset(dev, abox_node_put, abox->dram_np);
		if (ret)
			return ret;
	}
	abox->mmu_irq = platform_get_irq_byname_optional(pdev, "sysmmu");
	abox->cpu_clk = devm_clk_get_optional(dev, "cpu");
	if (IS_ERR(abox->cpu_clk))
		return dev_err_probe(dev, PTR_ERR(abox->cpu_clk), "cpu clock\n");

	/* the PMU first: nothing else of the block is read while AUD is off */
	regmap_read(abox->pmu, PMU_AUD_STATUS, &val);
	if (!(val & PMU_AUD_STATUS_ON)) {
		abox_log_state(abox, "probe");
		return dev_err_probe(dev, -ENODEV,
				     "AUD power domain is off: load exynos2200-aud-power first\n");
	}
	abox_log_state(abox, "probe");
	ret = abox_accessible(abox, true);
	if (ret)
		return ret;
	val = abox_readl(abox, ABOX_IP_INDEX);
	if (val != ABOX_IP_INDEX_VAL)
		return dev_err_probe(dev, -ENODEV, "unexpected IP index 0x%08x\n", val);
	if (abox_sysmmu_readable(abox) &&
	    (readl(abox->sysmmu + SYSMMU_CTRL) & SYSMMU_CTRL_ENABLE))
		return dev_err_probe(dev, -ENODEV,
				     "SysMMU_AUD translates (CTRL 0x%08x): physical DMA addresses would fault\n",
				     readl(abox->sysmmu + SYSMMU_CTRL));
	val = abox_dmas_running(abox);
	if (val)
		dev_warn(dev, "DMAs %#x run from the bootloader\n", val);
	if (dump_only)
		return dev_err_probe(dev, -ENODEV, "dump_only: nothing registered\n");

	abox->audif = devm_clk_get_optional_enabled(dev, "audif");
	if (IS_ERR(abox->audif))
		return dev_err_probe(dev, PTR_ERR(abox->audif), "audif clock\n");
	abox->audif_rate = abox->audif ? clk_get_rate(abox->audif) : 0;
	if (abox->audif_rate != AUD_AUDIF0_RATE) {
		if (abox->audif_rate)
			dev_warn(dev, "AUDIF0 runs at %lu Hz, not %lu\n",
				 abox->audif_rate, AUD_AUDIF0_RATE);
		else
			abox->audif_rate = AUD_AUDIF0_RATE;
	}

	abox->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(abox->pinctrl))
		return dev_err_probe(dev, PTR_ERR(abox->pinctrl), "no pinctrl\n");
	abox->pins_active = pinctrl_lookup_state(abox->pinctrl, "active");
	if (IS_ERR(abox->pins_active))
		return dev_err_probe(dev, PTR_ERR(abox->pins_active),
				     "no active pin state\n");
	abox->pins_idle = pinctrl_lookup_state(abox->pinctrl, "idle");
	if (IS_ERR(abox->pins_idle))
		abox->pins_idle = NULL;
	abox_slif_probe(abox);

	/* the DMA address registers are 32 bit and nothing translates them */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	/* before the component exists, so no stream can open first */
	if (fw_grant)
		abox_fw_grant(abox);

	abox->dma[SNDRV_PCM_STREAM_PLAYBACK].base = ABOX_RDMA(rdma_idx);
	abox->dma[SNDRV_PCM_STREAM_CAPTURE].base = ABOX_WDMA(nsrc_idx);
	for (i = 0; i < 2; i++) {
		abox->dma[i].abox = abox;
		hrtimer_setup(&abox->dma[i].timer, abox_period_timer,
			      CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	}
	ret = devm_add_action_or_reset(dev, abox_timers_cancel, abox);
	if (ret)
		return ret;

	/* released after devm_pm_runtime_enable()'s action has disabled it */
	ret = devm_add_action_or_reset(dev, abox_power_off, abox);
	if (ret)
		return ret;
	pm_runtime_set_autosuspend_delay(dev, 3000);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	dir = debugfs_create_dir("exynos2200-abox", NULL);
	debugfs_create_file("regs", 0400, dir, abox, &abox_regs_fops);
	debugfs_create_file("rdma8_err", 0400, dir, abox, &abox_rdma8_err_fops);
	debugfs_create_file("firmware", 0600, dir, abox, &abox_fw_fops);
	debugfs_create_file("calliope_log", 0400, dir, abox, &abox_log_fops);
	debugfs_create_file("slif", 0400, dir, abox, &abox_slif_fops);
	ret = devm_add_action_or_reset(dev, abox_debugfs_remove, dir);
	if (ret)
		return ret;

	dev_info(dev, "playback RDMA%d -> SIFS1 -> UAIF%d, capture UAIF%d -> NSRC%d -> WDMA%d, AUDIF0 %lu Hz; SRAM ring %s; firmware step %s; firmware boot %s\n",
		 rdma_idx, ABOX_UAIF_AMP, ABOX_UAIF_MIC, nsrc_idx, nsrc_idx,
		 abox->audif_rate,
		 abox->fw != FW_OFF ? "off (firmware step)" :
		 abox->sram ? "available (sram=1)" : "not in the DT",
		 abox->fw == FW_GRANTED ? "granted" :
		 abox->fw == FW_FAILED ? "FAILED: no path will be set up" : "not asked",
		 abox->fw == FW_GRANTED && abox->timer && abox->dram_np &&
		 abox->mmu_irq > 0 ? "possible (debugfs firmware)" :
		 "not possible (needs fw_grant=1, timer, DRAM, SysMMU interrupt)");
	return devm_snd_soc_register_component(dev, &abox_component, abox_dais,
					       ARRAY_SIZE(abox_dais));
}

static const struct dev_pm_ops abox_pm_ops = {
	RUNTIME_PM_OPS(abox_runtime_suspend, abox_runtime_resume, NULL)
};

static const struct of_device_id abox_of_match[] = {
	{ .compatible = "samsung,exynos2200-abox" },
	{ }
};
MODULE_DEVICE_TABLE(of, abox_of_match);

static struct platform_driver abox_driver = {
	.driver = {
		.name = "exynos2200-abox",
		.of_match_table = abox_of_match,
		.pm = pm_ptr(&abox_pm_ops),
	},
	.probe = abox_probe,
};
module_platform_driver(abox_driver);

MODULE_DESCRIPTION("Exynos 2200 ABOX audio (RDMA/WDMA/UAIF, the calliope firmware optional)");
MODULE_LICENSE("GPL");
