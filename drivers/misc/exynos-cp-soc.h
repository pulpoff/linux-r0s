/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Per-SoC data for the Exynos CP (Shannon S5000AP) driver.
 *
 * PORT DATA (2026-12-27, values RESOLVED). The working driver is
 * drivers/misc/exynos9820-cp.c (S10e, Exynos 9820). To support the S22
 * (Exynos 2200 / s5e9925, same S5000AP CP family) the recommended shape is
 * ONE driver, drivers/misc/exynos-cp.c, with:
 *
 *   1. the SoC-independent body unchanged (SBD rings, SIPC5, PS/pktproc RX/TX,
 *      the umts_* / rmnet / wwan0at0 interface, boot ioctls);
 *   2. the values the 9820 driver HARDCODED from its DT moved to DT reads,
 *      because the 2200 stock DT already provides them as properties
 *      (mailbox slot/doorbell indices mif,int_* / mif,irq_*, the ISSR boxes
 *      ap2cp_* / cp2ap_*, the sbi_* status fields, ipc_version, the pktproc
 *      layout, ap2cp_cfg_addr, the two carve-outs) -- see
 *      exynos2200-r0s-cp.dtsi;
 *   3. the handful of things NOT in DT in this struct cp_soc_data, selected
 *      by of_match compatible.
 *
 * The s5e9925 values below were taken from the LineageOS S22 GPL kernel
 * (android_kernel_samsung_s5e9925, branch lineage-24.0), cloned at
 *   ref/lineage-s5e9925-cp/
 * Citations (file:line) are given per field. The PMU offsets are NOT guessed:
 * a wrong CP_CONFIGURATION/CTRL_S write can hang the SoC, so they come
 * verbatim from pmucal_cp_s5e9925.h.
 */
#ifndef _EXYNOS_CP_SOC_H
#define _EXYNOS_CP_SOC_H

struct cp_soc_data {
	const char *name;

	/* PMU CP control, offsets inside samsung,pmu-syscon (PMU_ALIVE base,
	 * 0x15860000 on s5e9925 -- supplied by the DT pmu-syscon phandle, so
	 * only the offsets live here).
	 * 9820: CONFIGURATION 0x3000, STATUS 0x3004, CTRL_S 0x3014,
	 *       OUT 0x3020, IN 0x3024 (pmucal_cp_exynos9820.h).
	 * 2200: all shifted +0x900, plus two extra regs (int_en, v_pwren).
	 *       Source: pmucal_cp_s5e9925.h (cp_init l.3-6, cp_reset_assert
	 *       l.14-23, cp_reset_release l.27-40, dump_pc l.46/50). */
	u32 pmu_cp_configuration;	/* bit0 = local power request        */
	u32 pmu_cp_status;		/* bit0 = power status               */
	u32 pmu_cp_ctrl_s;		/* bit3 = CP start (secure on 9820)  */
	u32 pmu_cp_out;			/* bit16 = dump_pc_no_pg             */
	u32 pmu_cp_in;			/* bit4 = CP ready / in-signal       */
	u32 pmu_cp_int_en;		/* 2200 only: bits 3,5; 0 on 9820   */
	u32 pmu_cp_v_pwren;		/* 2200 only: reset ramp; 0 on 9820 */

	/* EL3 service IDs. 9820: CP 0x82000700, SSS_CLK 0x82001011.
	 * s5e9925: IDENTICAL -- SMC_ID 0x82000700, SMC_ID_CLK 0x82001011,
	 * SSS_CLK_ENABLE 0 / DISABLE 1, confirmed in cpif/modem_v1.h:27-30 of
	 * the s5e9925 tree; the secure handshake loop (SMC_ID,mode / retry on
	 * CP_CHECK_SIGN_NOT_FINISH 0x100 with MODE_CP_CHECK_CONTINUE 0x8) in
	 * cpif/link_device.c:2849-2896 matches the 9820 driver's. */
	u32 smc_id_cp;
	u32 smc_id_sss_clk;

	/* chipid OTP block the driver copies to the CP at INIT_END (post-boot,
	 * so NOT needed for stage 1 "load, no CP boot").
	 * 9820: 0x1000a038 (+8). 2200: s5e9925 chipid base, to confirm from the
	 * s5e9925 exynos-chipid node before stage 3; left 0 = skip the copy. */
	phys_addr_t chipid_otp;
	size_t chipid_otp_len;

	/* where the IPC region (legacy map, cmsg words, SBD rings) starts.
	 * 9820: carve-out (memory-region 0) + CP_IPC_OFFSET 0x0b200000.
	 * 2200: the stock r0s cp_shmem node, regions/ipc: region,rmem = <1>,
	 *       region,offset = <0>, region,size = <0x800000>
	 *       (capture/dt-r0s.dts, cp_shmem), i.e. memory-region 1 (cp_rmem1)
	 *       + 0, so ipc_in_rmem1 and ipc_offset 0.
	 *       The 0x00380000 used before was the GNSS node's
	 *       shmem,ipc_offset (compatible "samsung,exynos-gnss"), not the CP's:
	 *       it pointed into the CP image region of cp_rmem. */
	u32 ipc_offset;
	bool ipc_in_rmem1;

	/* s5e9925 boot order: SECURITY_REQ, MODEM_ON, MODEM_OFF and MODEM_RESET
	 * follow the s5e9925 stock cpif. Stock 2200 issues NO PMU access in the
	 * security request (cpif/link_device.c:2819-2934) and powers the CP in
	 * MODEM_ON (power_on_cp, cpif/modem_ctrl_s5000ap.c:341-358: dump_pc_no_pg
	 * off, then cal_cp_init). The 9820 stock does cal_cp_init inside the
	 * first security request (modem_v1/link_device_shmem.c:2575-2586), which
	 * is what this driver did for both SoCs. */
	bool s5e9925_order;

	/* false while the stock s5e9925 BOOT_ON sequence (start_normal_boot,
	 * modem_ctrl_s5000ap.c:537-617: init_control_messages, the info-region
	 * offset words, init_legacy_link at the DT ring offsets, BOOT magic,
	 * AP2CP_CFG, cp_status wait, ap_status/pda_active) is not ported: BOOT_ON,
	 * DL_START, BOOT_OFF and CP message handling then refuse on this SoC. */
	bool boot_on_ported;

	/* the 2200 reset_release V_PWREN ramp exists only under the downstream
	 * CONFIG_PROJECT_NAME_R11 (pmucal_cp_s5e9925.h l.27 #if). r0s is NOT
	 * R11, so on r0s reset_release skips the ramp (CONFIGURATION bit0=1,
	 * wait STATUS, INT_EN, wait CP_IN). reset_assert ALWAYS ramps. */
	bool reset_release_ramp;

	/* true once the mailbox slot/doorbell map, sbi_* fields, pktproc and
	 * io_devices are read from DT (both SoCs once refactored). While false
	 * the driver uses its built-in 9820 tables. */
	bool map_from_dt;
};

static const struct cp_soc_data exynos9820_cp_soc = {
	.name			= "exynos9820",
	.pmu_cp_configuration	= 0x3000,
	.pmu_cp_status		= 0x3004,
	.pmu_cp_ctrl_s		= 0x3014,
	.pmu_cp_out		= 0x3020,
	.pmu_cp_in		= 0x3024,
	.pmu_cp_int_en		= 0,		/* n/a on 9820 */
	.pmu_cp_v_pwren		= 0,		/* n/a on 9820 */
	.smc_id_cp		= 0x82000700,
	.smc_id_sss_clk		= 0x82001011,
	.chipid_otp		= 0x1000a038,
	.chipid_otp_len		= 8,
	.ipc_offset		= 0x0b200000,
	.ipc_in_rmem1		= false,
	.s5e9925_order		= false,	/* 9820: init in SECURITY_REQ */
	.boot_on_ported		= true,
	.reset_release_ramp	= false,
	.map_from_dt		= false,
};

static const struct cp_soc_data exynos2200_cp_soc = {
	.name			= "exynos2200",
	/* pmucal_cp_s5e9925.h (PMU base 0x15860000) */
	.pmu_cp_configuration	= 0x3900,	/* cp_init l.4   */
	.pmu_cp_status		= 0x3904,	/* cp_init l.5   */
	.pmu_cp_ctrl_s		= 0x3914,	/* cp_init l.3   */
	.pmu_cp_out		= 0x3920,	/* dump_pc l.46  */
	.pmu_cp_in		= 0x3924,	/* cp_init l.6   */
	.pmu_cp_int_en		= 0x3934,	/* reset l.20-21 bits 3,5 */
	.pmu_cp_v_pwren		= 0x3ef0,	/* reset_assert ramp: bits 14,15,16 via SET alias */
	.smc_id_cp		= 0x82000700,	/* cpif/modem_v1.h:27 */
	.smc_id_sss_clk		= 0x82001011,	/* cpif/modem_v1.h:28 */
	.chipid_otp		= 0,		/* confirm s5e9925 chipid before stage 3 */
	.chipid_otp_len		= 8,
	.ipc_offset		= 0,		/* stock cp_shmem regions/ipc offset 0 */
	.ipc_in_rmem1		= true,		/* stock cp_shmem regions/ipc rmem 1 */
	.s5e9925_order		= true,		/* stock power_on_cp */
	.boot_on_ported		= false,	/* see DIAGNOSIS.md: IPC layout */
	.reset_release_ramp	= false,	/* r0s is not CONFIG_PROJECT_NAME_R11 */
	.map_from_dt		= true,		/* 2200 DT carries the full map */
};

/*
 * of_match to add to exynos-cp.c:
 *   { .compatible = "samsung,exynos9820-cp", .data = &exynos9820_cp_soc },
 *   { .compatible = "samsung,exynos2200-cp", .data = &exynos2200_cp_soc },
 *
 * probe(): soc = of_device_get_match_data(dev); then
 *   - use soc->pmu_cp_* in cp_pmu_init/reset_assert/reset_release and
 *     cp_ctrl_s_update instead of the PMU_CP_* macros; when pmu_cp_v_pwren
 *     is set, run the reset_assert V_PWREN ramp (write 0xe, 0xf, 0x10 with
 *     1 ms delays) and the CP_INT_EN bit3/bit5 clears/sets exactly as
 *     pmucal_cp_s5e9925.h cp_reset_assert / cp_reset_release do;
 *   - use soc->smc_id_* in cp_smc callers;
 *   - map soc->chipid_otp only when non-zero;
 *   - use soc->ipc_offset instead of CP_IPC_OFFSET;
 *   - when soc->map_from_dt, fill the mailbox-slot/doorbell indices, the
 *     ISSR boxes, the sbi_* masks, ipc_version, the pktproc layout and the
 *     cp_links[] io_devices from the DT properties (see the dtsi) instead of
 *     the built-in 9820 constants;
 *   - take BOTH memory-region entries (cp_rmem + cp_rmem1) for the 2200, and
 *     drop the hardcoded modem_spare@d0000000 lookup in favour of the DT
 *     pktproc_cp_base / regions.
 *
 * CP_CTRL_S (0x3914): the 9820 stock pmucal routes it through EL3
 * (pmucal_rae.c:406-408 -> pmucal_smc_write, READ_CTRL/WRITE_CTRL). The
 * s5e9925 stock pmucal_rae_handle_cp_seq (pmucal_rae.c:492-501) has NO such
 * routing: cp_init's CP_CTRL_S bit3 is a plain __raw_readl/__raw_writel, and
 * pmucal_smc_read/write (pmucal_cp.c:215-309) are never called (same in the
 * ExtremeXT, josip-k and r11s SDK s5e9925 trees). This driver still uses the
 * SMC form on the 2200 (owner rule: CP_CTRL_S only through EL3); on r0s the
 * first READ_CTRL answered 0x23 (2026-12-28). See DIAGNOSIS.md.
 *
 * 2200-only work beyond the table: the pktproc UL path and 36-bit
 * (pktproc_use_36bit_addr) addressing + the dedicated BAAW (CP_BOOT_EXT_BAAW
 * SMC, cpif/link_device.c:2917-2920) are richer than the 9820's DL-only
 * modem_spare pktproc; that RX/TX path needs extending.
 */
#endif /* _EXYNOS_CP_SOC_H */
