// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5K2LA camera sensor driver
 *
 * The ultrawide camera of the Samsung Galaxy S22 (SM-S901B, "r0s", Exynos 2200): I2C address
 * 0x10, MIPI C-PHY with 3 trios, RAW10, 19.2 MHz MCLK, a 4032x3024 dual pixel sensor. Five
 * frame sizes, from stock's 19.2 MHz register setfiles ("S5K2LA_EVT0.0_Ver_1.9_20210629",
 * [setA]:19), each at the highest frame rate stock gives it (lower rates through VBLANK):
 *
 *   4032x3024 @  60.05 fps  stock setfile 5, 1446.4 Msps, full (dtsi mode5)
 *   4032x2268 @  60.05 fps  stock setfile 1, 1446.4 Msps, full rows 384..2651 (dtsi mode1)
 *   2800x2100 @  30.03 fps  stock setfile 7, 1446.4 Msps, centre crop (dtsi mode10)
 *   2016x1512 @ 120.02 fps  stock setfile 6, 2329.6 Msps, 2x2 binning (dtsi mode8)
 *   2016x1134 @ 240.06 fps  stock setfile 3, 2329.6 Msps, 2x2 binning (dtsi mode3)
 *
 * Everything here (tables, timings, control ranges, power sequence, Bayer order, link
 * configuration) comes from Samsung's GPL-2.0 s5e9925 camera driver (LineageOS kernel tree),
 * cited as
 *   [2la.c]   drivers/media/platform/exynos/camera/sensor/module_framework/cis/is-cis-2la.c
 *   [2la.h]   .../cis/is-cis-2la.h
 *   [setA]    .../cis/is-cis-2la-setA-19p2.h
 *   [is-cis.c] .../cis/is-cis.c, [is-cis.h] .../cis/is-cis.h
 *   [peri.c]  .../module_framework/is-device-sensor-peri.c
 *   [dtsi]    drivers/media/platform/exynos/camera/vendor/mcd/rsv/module_2la.dtsi
 *   [isdt]    drivers/media/platform/exynos/camera/include/exynos_is_dt.h
 *   [vcfg]    .../camera/vendor/mcd/rsv/is-vendor-config_rsv_v01.h (the r0s's,
 *             CONFIG_CAMERA_RSV_V01, arch/arm64/configs/r0s.config:57)
 *   [pseq]    the work tree's ref/stock-power-seq.txt: stock's power sequences, from the
 *             phone's live device tree dt-r0s.dts
 *   [dt]      dt-r0s.dts line numbers
 * The register tables are copied entry for entry, in stock's order, from [setA]; every table
 * says which lines it is. They are 16-bit writes and delays only (no burst entries), written
 * one register per I2C message, as stock's sensor_cis_set_registers() does ([is-cis.c]:61-148).
 *
 * Stock's other setfiles and modes ([dtsi]:85-177, the sensor modes of is_sensor_2la [dt]:23599):
 *   setfile 0 (4032x3024 30 fps, dtsi mode0 and mode6) is setfile 5 with 0x0340 = 0x19f8: the
 *     4032x3024 size here at VBLANK 3624 (30.03 fps)
 *   setfile 2 (4032x2268 30 fps, dtsi mode2 and mode7) is setfile 1 with 0x0340 = 0x19f8: the
 *     4032x2268 size here at VBLANK 4380 (30.03 fps)
 *   setfile 4 (2016x1134 120 fps, dtsi mode4, stock's IS_SPECIAL_MODE_FASTAE) has a longer line
 *     (0x0342 = 0x2020) and five other values; its frame rate is the 2016x1134 size here at
 *     VBLANK 2658 (120.03 fps), with setfile 3's shorter line
 *   dtsi mode6, mode7 and mode9 are stock's EX_LIVEFOCUS ([isdt]:220) twins of mode0, mode2 and
 *     mode10 (the same setfiles): the same images
 *
 * The link (stock's "common" and vc0..vc3 of each mode, [dtsi]:86-87): CSI_MODE_VC_ONLY, the
 * image RAW10 on VC 0, and in every mode a PDAF stream (stock's vc2: "in" VC 1,
 * HW_FORMAT_RAW10_POTF) that stock only configures in the receiver (its "out" is VC_NOTHING), as
 * this driver's EXYNOS2200_CSIS_LINK_CFG answer says (s5k2la_command()). Stock's vc1 and vc3
 * have no input (HW_FORMAT_UNKNOWN on VC 2 and VC 3). LRTE is on in dtsi modes 0-2 and off in
 * the others ([dtsi]:89-170): of the modes used here only mode1 (4032x2268) has it.
 *
 * Power (stock's is_sensor_2la scenario_normal_on/off, [pseq]:119-139), the order and the delays
 * exactly as stock's and as drivers/misc/r0s-camid.c ran them on the phone (the rear kit):
 *   on:  vbuck, reset asserted, vana, vdig, vif, 1 ms, reset released, 2.24 ms,
 *        "default" pins, MCLK, 2.5 ms
 *   off: reset asserted, 1 ms, MCLK, vif, vdig, vana, vbuck
 * Stock also switches the I2C bus pins (on_i2c/off_i2c, [pseq]:136,123); those belong to the bus
 * (an i2c-gpio bus has none), only on_i2c's 1 ms stays here. Stock's power-off "pin" step is
 * PIN_OUTPUT without a GPIO ([pseq]:125), which does nothing (pin -1, drivers/media/platform/
 * exynos/camera/is-dt.c:1348-1350, ischain/setup-is-module.c:313-321): stock leaves the MCLK pin
 * in its clock function, and so does this driver (no "sleep" pin state). The ultrawide's power
 * table has no AF or OIS rail.
 *
 * Supplies (all on the S2MPB02 camera PMIC; voltages as stock's regulator nodes set them):
 *   vbuck-supply  S2MPB02 BUCK2 1.3 V   "S2MPB02_BUCK2"        ([dt]:441-445)
 *   vana-supply   S2MPB02 LDO12 2.8 V   "VDDA_2.8V_WIDESUB"    ([dt]:420-424) analogue
 *   vdig-supply   S2MPB02 LDO4  1.05 V  "VDDD_1.05V_WIDESUB"   ([dt]:448-452) digital core
 *   vif-supply    S2MPB02 LDO6  1.8 V   "VDDIO_1.8V_SUB"       ([dt]:528-532) interface
 * BUCK2 and VDDIO_1.8V_SUB are shared with the other cameras (stock's "share", [pseq]:131,135):
 * the regulator core counts the users. Their voltages must be fixed by the regulator nodes
 * (min = max microvolt): the driver only switches them.
 *
 * Device tree (no binding document yet). Stock's bus is HSI2C30 (hsi2c@14f60000, [dt]:3897,
 * pins gpm6-0 SCL / gpm6-1 SDA); the rear kit ran it as i2c-gpio on those pins at about
 * 25 kHz, which every transfer here suits: the largest is one 16-bit register write (two
 * address and two data bytes, about 2 ms at 25 kHz), and a mode table is 178 of them.
 *
 *	camera-sensor@10 {
 *		compatible = "samsung,s5k2la";
 *		reg = <0x10>;				// is-2la@10 ([dt]:3944)
 *		clocks = <&cis_clk 1>;			// CMU_TOP CIS_CLK1 ([dtsi]:47 mclk_ch 1)
 *		assigned-clocks = <&cis_clk 1>;
 *		assigned-clock-rates = <19200000>;	// [dtsi]:48 mclk_freq 19200 kHz
 *		reset-gpios = <&gpc0 1 GPIO_ACTIVE_LOW>;	// [pseq]:122, gpc0 [dt]:1095
 *		vbuck-supply = <&cam_buck2>;
 *		vana-supply = <&cam_ldo12>;
 *		vdig-supply = <&cam_ldo4>;
 *		vif-supply = <&cam_ldo6>;
 *		// optional: the MCLK pin's function as stock sets it at power-on ([dt]:758)
 *		pinctrl-names = "default";
 *		pinctrl-0 = <&sensor_mclk1_fn>;		// gpg1-1 function 2 (MCLK), no pull
 *		orientation = <1>;			// rear ([dtsi]:45 position 4, SP_REAR3)
 *
 *		port {
 *			endpoint {
 *				remote-endpoint = <&csis1_in>;
 *				bus-type = <MEDIA_BUS_TYPE_CSI2_CPHY>;
 *				data-lanes = <1 2 3>;	// 3 trios (CSI_DATA_LANES_3)
 *				link-frequencies = /bits/ 64 <1446000000 2329000000>;
 *			};
 *		};
 *	};
 *
 * The probe refuses a clock that is not at 19.2 MHz: the tables' PLL settings (EXTCLK
 * 0x0136 = 0x1300) are for 19.2 MHz only. Both link frequencies must be listed.
 *
 * Stream: a fresh power-on checks the revision and the model ID and writes stock's initial
 * and global tables once ([2la.c]:487-488, on the first mode change after power-on,
 * [peri.c]:1395-1424); every stream start then writes the mode table, stock's EMB header off
 * (0x0118 = 0, [2la.c]:458-462) and the controls, then 0x0100 = 0x0100 ([2la.c]:718) and waits
 * for the frame counter, as stock does. Stock waits 3 ms before every table
 * (sensor_cis_set_registers(), [is-cis.c]:88), so does this driver.
 * Not taken from stock: its group hold (unused by stock, USE_GROUP_PARAM_HOLD 0, [2la.h]:25),
 * its long exposure shifters (0x0702/0x0704 stay 0), its dual camera sync tables (r0s uses
 * software dual sync, USE_CAMERA_MCD_SW_DUAL_SYNC [vcfg]:112, so stock's stream on writes none,
 * [2la.c]:693-702) and its adaptive MIPI rates (stock's vendor code changes the rate only for a
 * known radio channel, drivers/media/platform/exynos/camera/vendor/mcd/is-vender.c:444-452,
 * 565-581; the tables' 1446.4 and 2329.6 Msps are its defaults, [setA]:1649-1721). Stock writes
 * no data from the module's EEPROM (rear2_eeprom@51, [dt]:3923) to the sensor.
 *
 * Copyright (C) 2016 Samsung Electronics Co., Ltd (the register tables and values)
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

#include <media/exynos2200-csis.h>
#include <media/mipi-csi2.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

/*
 * Revision: stock's rev_reg <0x02 0x02 0xa202> (is-2la@10, [dt]:3950), a 16-bit read of
 * 0x0002 retried 5 times 10 ms apart on an I2C error (sensor_cis_check_rev(), [is-cis.c]:
 * 274-334). Stock only logs another value (USE_CAMERA_CHECK_SENSOR_REV is off, [vcfg]:49).
 * Model ID: 0x0000 ("model_id" in stock's log list, [2la.c]:298), which stock never checks;
 * read on the phone through r0s-camid with stock's power sequence, right after its last delay:
 * 0x20ca, and 0x0002 = 0xa202 (the rear kit's results/rear/rear-result.txt:29).
 */
#define S5K2LA_REG_MODEL_ID		CCI_REG16(0x0000)
#define S5K2LA_MODEL_ID			0x20ca
#define S5K2LA_REG_REVISION		CCI_REG16(0x0002)
#define S5K2LA_REVISION			0xa202
#define S5K2LA_REV_TRIES		5
#define S5K2LA_REV_RETRY_US		10000

/*
 * Frame counter: 0xff in standby, 0x00..0xfe while streaming ([is-cis.c]:634-637, 783-786,
 * mainline ccs-regs.h:22 CCS_R_FRAME_COUNT)
 */
#define S5K2LA_REG_FRAME_COUNT		CCI_REG8(0x0005)
#define S5K2LA_FRAME_COUNT_STANDBY	0xff

/* Stream on/off: 16-bit writes of 0x0100 and 0x0000 ([2la.c]:718, 829) */
#define S5K2LA_REG_MODE_SELECT		CCI_REG16(0x0100)
#define S5K2LA_MODE_STANDBY		0x0000
#define S5K2LA_MODE_STREAMING		0x0100

/* "EMB Header off" after every mode table, an 8-bit write ([2la.c]:458-462) */
#define S5K2LA_REG_EMB_HEADER		CCI_REG8(0x0118)

/*
 * Exposure, coarse integration time in lines, with stock's WDR off before it and its CIT
 * shifter after it ([2la.c]:938-962). At least 0x10 (SENSOR_2LA_COARSE_INTEGRATION_TIME_MIN,
 * [2la.h]:22), at most frame length - margin (max_coarse, [2la.c]:1064, 1209): 0x20 in the
 * 2016x1134 modes, 0x10 in the others (sensor_2la_set_integration_max_margin(), [2la.c]:79-101;
 * setfiles 6 and 7 take its default branch, 0x10).
 */
#define S5K2LA_REG_WDR			CCI_REG16(0x021e)
#define S5K2LA_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5K2LA_REG_CIT_SHIFT		CCI_REG16(0x0704)
#define S5K2LA_EXPOSURE_MIN		0x10
#define S5K2LA_EXPOSURE_MARGIN		0x10
#define S5K2LA_EXPOSURE_MARGIN_2016X1134	0x20
/*
 * The default: no stock table writes 0x0202; 0x0100 is what it read after power-on on the
 * phone (results/rear/rear-result.txt:29)
 */
#define S5K2LA_EXPOSURE_DEFAULT		0x0100

/*
 * Analogue gain code X ([2la.c]:1438), gain = X / 32 (sensor_cis_calc_again_code/_permile(),
 * [is-cis.c]:341-350), X from 0x20 (1x, [2la.c]:1528) to 0x200 (16x, [2la.c]:1558)
 */
#define S5K2LA_REG_ANALOGUE_GAIN	CCI_REG16(0x0204)
#define S5K2LA_ANA_GAIN_MIN		0x0020
#define S5K2LA_ANA_GAIN_MAX		0x0200
#define S5K2LA_ANA_GAIN_DEFAULT		S5K2LA_ANA_GAIN_MIN

/*
 * Digital gain, 8.8 fixed point (sensor_cis_calc_dgain_code(), [is-cis.c]:353-360), written to
 * 0x020e only ([2la.c]:1639-1649), 0x100 (1x, [2la.c]:1744) to 0x1000 (16x, [2la.c]:1774)
 */
#define S5K2LA_REG_DIGITAL_GAIN		CCI_REG16(0x020e)
#define S5K2LA_DGTL_GAIN_MIN		0x0100
#define S5K2LA_DGTL_GAIN_MAX		0x1000
#define S5K2LA_DGTL_GAIN_DEFAULT	S5K2LA_DGTL_GAIN_MIN

/*
 * Frame length in lines, with stock's FLL shifter after it, an 8-bit write ([2la.c]:1197-1206).
 * Stock never makes a frame shorter than the mode's (min_frame_us_time, [2la.c]:118-120,
 * 1168-1171) and never writes more than 0xff00: longer frames go through its shifter
 * ([is-cis.c]:373).
 */
#define S5K2LA_REG_FRAME_LENGTH		CCI_REG16(0x0340)
#define S5K2LA_REG_FLL_SHIFT		CCI_REG8(0x0702)
#define S5K2LA_FRAME_LENGTH_MAX		0xff00

/*
 * Test pattern: stock writes 0x6226, 0xb004 = 0 and 0x0600, all 16-bit: 0, 0, 0 for off and
 * 1, 0, 1 for its "BLACK" (CCS solid colour: stock never writes the test data registers), and
 * only when the pattern changes ([2la.c]:761-787)
 */
#define S5K2LA_REG_TP_6226		CCI_REG16(0x6226)
#define S5K2LA_REG_TP_B004		CCI_REG16(0xb004)
#define S5K2LA_REG_TEST_PATTERN		CCI_REG16(0x0600)

/* MCLK, 19.2 MHz: [dtsi]:48 mclk_freq, [setA]:1546 etc. ext_clk, EXTCLK 0x0136 = 0x1300 */
#define S5K2LA_MCLK_RATE		19200000

/*
 * Pixel rate: stock's pclk "VT pix CLK * 2(this value is different by cis)", 2235.7 MHz in
 * every mode ([setA]:1548, 1557, 1566, 1575, 1584, 1593, 1602, 1611; all tables set the same
 * VT PLL: 19.2 MHz / 3 (0x0304) * 262 (0x0306) = 1676.8 MHz, / 6 (0x0300)). Line and frame
 * lengths are in its units: 2235.7 MHz / (11200 * 3324) = 60.05 fps, stock's 60.
 */
#define S5K2LA_PIXEL_RATE		2235700000LL

/*
 * Link: C-PHY, 3 trios (0x0114 = 0x0200, CSI_DATA_LANES_3 [dtsi]:89). The link frequency is the
 * symbol rate of one trio, as stock's "speed" in Msps ([dtsi]:89 etc.): stock names the rates
 * "1446.4 Msps" (OP PLL 19.2 MHz / 3 (0x030e) * 226 (0x0310 = 0xe2), 0x0312 = 1) and
 * "2329.6 Msps" (0x0310 = 0xb6, 0x0312 = 0) ([setA]:1655-1721).
 */
#define S5K2LA_LINK_FREQ_1446		1446000000LL
#define S5K2LA_LINK_FREQ_2329		2329000000LL
#define S5K2LA_NUM_LANES		3

/*
 * Pixel array. The tables address columns in units of half a pixel (both photodiodes of each
 * dual pixel: 0x0344 = 0x0010 to 0x0348 = 0x1f8f is 8064 for 4032 columns, with 0x0900 =
 * 0x0221, [setA]:1019-1020, 1115, 1120) and rows 0..3039 (0x034a = 0x0bdf, [setA]:1114). In
 * pixels: columns 0..4039 and rows 0..3039 are addressed; the active area, stock's
 * active_width/height 4032x3024 ([dtsi]:23-24, SENSOR_2LA_MAX_WIDTH/HEIGHT [2la.h]:17-18), is
 * the 4032x3024 window: columns 8..4039 and, of rows 0..3039, the 3024 output with 0x0352 = 8
 * ([setA]:1116-1117; every table's 0x0352 is half of its read rows minus its output rows, the
 * reading used for the crops here).
 */
#define S5K2LA_NATIVE_WIDTH		4040
#define S5K2LA_NATIVE_HEIGHT		3040
#define S5K2LA_ACTIVE_LEFT		8
#define S5K2LA_ACTIVE_TOP		8
#define S5K2LA_ACTIVE_WIDTH		4032
#define S5K2LA_ACTIVE_HEIGHT		3024

/*
 * Bayer order: stock's cis->bayer_order = OTF_INPUT_ORDER_BAYER_GR_BG ([2la.c]:1885), the same
 * for every mode; no table writes the orientation register 0x0101 (the stream on's 16-bit
 * write leaves it 0) and every window starts on an even row and column. Not yet checked on a
 * raw frame from the phone.
 */
#define S5K2LA_MBUS_CODE		MEDIA_BUS_FMT_SGRBG10_1X10

/*
 * sensor_cis_wait_streamon()/_streamoff(): a read every 2 ms, at most 250 ([is-cis.c]:600, 737;
 * CIS_STREAM_OFF/ON_WAIT_TIME, [is-cis.h]:19-20), and 1 ms more after the stream started
 * ([is-cis.c]:820-822, USE_CAMERA_SENSOR_RETENTION 1 in [vcfg]:16)
 */
#define S5K2LA_FRAME_COUNT_WAIT_US	2000
#define S5K2LA_FRAME_COUNT_TRIES	250
#define S5K2LA_STREAM_ON_WAIT_US	1000

/* sensor_cis_set_registers() before every table ([is-cis.c]:88) */
#define S5K2LA_TABLE_DELAY_US		3000

/*
 * An I2C_MODE_DELAY entry of a stock table, in microseconds ([is-cis.c]:113-115): a private
 * CCI flag, never written to the sensor
 */
#define S5K2LA_TABLE_DELAY		BIT(CCI_REG_PRIVATE_SHIFT)

/*
 * scenario_normal_on: on_i2c delay_us 1000, sen_rst high 2240, MCLK 2500 ([pseq]:136-139);
 * scenario_normal_off: sen_rst low 1000 ([pseq]:122)
 */
#define S5K2LA_ON_I2C_DELAY_US		1000
#define S5K2LA_RESET_ON_DELAY_US	2240
#define S5K2LA_MCLK_ON_DELAY_US		2500
#define S5K2LA_RESET_OFF_DELAY_US	1000

/* stock's *_POTF formats: the receiver ISP channel's PARALLEL_MODE (exynos2200-csis.h) */
#define S5K2LA_POTF_PARALLEL		3

/* In stock's power-on order ([pseq]:131-135); power-off is the reverse ([pseq]:126-129) */
enum s5k2la_supply {
	S5K2LA_SUPPLY_BUCK,	/* S2MPB02_BUCK2 */
	S5K2LA_SUPPLY_ANA,	/* VDDA_2.8V_WIDESUB */
	S5K2LA_SUPPLY_DIG,	/* VDDD_1.05V_WIDESUB */
	S5K2LA_SUPPLY_IF,	/* VDDIO_1.8V_SUB */
	S5K2LA_NUM_SUPPLIES
};

static const char * const s5k2la_supply_names[S5K2LA_NUM_SUPPLIES] = {
	[S5K2LA_SUPPLY_BUCK] = "vbuck",
	[S5K2LA_SUPPLY_ANA] = "vana",
	[S5K2LA_SUPPLY_DIG] = "vdig",
	[S5K2LA_SUPPLY_IF] = "vif",
};

enum s5k2la_link_freq {
	S5K2LA_LINK_FREQ_1446_IDX,
	S5K2LA_LINK_FREQ_2329_IDX,
};

struct s5k2la_mode {
	u32 width;
	u32 height;
	u32 fll;		/* frame_length_lines: the minimum and the default */
	u32 llp;		/* line_length_pck */
	u32 exposure_margin;	/* the exposure stays this many lines short of the frame */
	enum s5k2la_link_freq link_freq;
	struct v4l2_rect crop;	/* the analogue window, in pixel array coordinates */
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
	/* stock's module dtsi mode of this setfile: "common" fps and LRTE, vc2's "in" size */
	u32 fps;
	bool lrte;
	u16 pd_width;
	u16 pd_height;
};

struct s5k2la {
	struct device *dev;
	struct regmap *regmap;

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[S5K2LA_NUM_SUPPLIES];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	/* set at every power-on: the ID check and the initial and global tables are due */
	bool need_global;
	/* the test pattern the sensor has, as stock's cur_pattern_mode ([2la.c]:249, 761) */
	s32 cur_pattern;
};

/*
 * sensor_2la_setfile_A_19p2_initial_setting ("initial Sequence"), [setA]:22-35: entry n is [setA]
 * line 24 + n.
 */
static const struct cci_reg_sequence s5k2la_init_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6010), 0x0001 },
	{ S5K2LA_TABLE_DELAY, 30000 },
	{ CCI_REG16(0x6012), 0x0001 },
	{ CCI_REG16(0x7002), 0x0008 },
	{ CCI_REG16(0x7004), 0x12c0 },
	{ CCI_REG16(0x700c), 0x0d06 },
	{ CCI_REG16(0x6014), 0x0001 },
	{ S5K2LA_TABLE_DELAY, 10000 },
	{ CCI_REG16(0x6214), 0xf9f0 },
	{ CCI_REG16(0x6218), 0xf150 },
};

/*
 * sensor_2la_setfile_A_19p2_Global ("Global setting"), [setA]:37-42: entry n is [setA]
 * line 39 + n.
 */
static const struct cci_reg_sequence s5k2la_global_regs[] = {
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x11ac },
	{ CCI_REG16(0x6f12), 0x2500 },
};

/*
 * sensor_2la_setfile_A_19p2_4032x3024_60fps (stock setfile 5, "6_4032x3024 60fps"),
 * [setA]:954-1134: entry n is [setA] line 956 + n.
 */
static const struct cci_reg_sequence s5k2la_4032x3024_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x520c), 0x4b08 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0136), 0x1300 },
	{ CCI_REG16(0x013e), 0x00c8 },
	{ CCI_REG16(0xf454), 0x0011 },
	{ CCI_REG16(0xf456), 0x0011 },
	{ CCI_REG16(0xf458), 0x0018 },
	{ CCI_REG16(0xf45a), 0x0018 },
	{ CCI_REG16(0xf45c), 0x0013 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x15a4), 0x0006 },
	{ CCI_REG16(0x53c8), 0x0064 },
	{ CCI_REG16(0x53c6), 0x076c },
	{ CCI_REG16(0x53c4), 0x0530 },
	{ CCI_REG16(0x53cc), 0x06a0 },
	{ CCI_REG16(0x53c2), 0x06e9 },
	{ CCI_REG16(0x53ca), 0x076c },
	{ CCI_REG16(0x5620), 0x045b },
	{ CCI_REG16(0x5c5c), 0x0100 },
	{ CCI_REG16(0x5c5e), 0x0100 },
	{ CCI_REG16(0x5c60), 0x1000 },
	{ CCI_REG16(0x5c62), 0x1000 },
	{ CCI_REG16(0x5c64), 0x0fae },
	{ CCI_REG16(0x522e), 0x2000 },
	{ CCI_REG16(0x51d2), 0x0102 },
	{ CCI_REG16(0x5208), 0x0c02 },
	{ CCI_REG16(0x520a), 0x0418 },
	{ CCI_REG16(0x520e), 0x0806 },
	{ CCI_REG16(0x51de), 0x302e },
	{ CCI_REG16(0x51e2), 0x302e },
	{ CCI_REG16(0x51ea), 0x302e },
	{ CCI_REG16(0x5300), 0x876a },
	{ CCI_REG16(0x5302), 0x0214 },
	{ CCI_REG16(0x5304), 0x0080 },
	{ CCI_REG16(0x522a), 0x0080 },
	{ CCI_REG16(0x5232), 0x0040 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xf45e), 0x0000 },
	{ CCI_REG16(0xf43e), 0x0002 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x5230), 0xaa9b },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xf438), 0x0013 },
	{ CCI_REG16(0xf43a), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x51fe), 0x040a },
	{ CCI_REG16(0x51f6), 0x0404 },
	{ CCI_REG16(0x51fa), 0x0f0b },
	{ CCI_REG16(0x5202), 0x070f },
	{ CCI_REG16(0x521c), 0x4559 },
	{ CCI_REG16(0x521e), 0xfc55 },
	{ CCI_REG16(0x5220), 0xfcf3 },
	{ CCI_REG16(0x5222), 0xfcbf },
	{ CCI_REG16(0x5224), 0x0006 },
	{ CCI_REG16(0x1114), 0x0000 },
	{ CCI_REG16(0x531c), 0x000a },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xf630), 0x0fff },
	{ CCI_REG16(0xf632), 0x0fff },
	{ CCI_REG16(0x011c), 0x0101 },
	{ CCI_REG16(0x0344), 0x0010 },
	{ CCI_REG16(0x0348), 0x1f8f },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0404), 0x1000 },
	{ CCI_REG16(0x0402), 0x1010 },
	{ CCI_REG16(0x0304), 0x0003 },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x0306), 0x0106 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0300), 0x0006 },
	{ CCI_REG16(0x030e), 0x0003 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0b02), 0x0100 },
	{ CCI_REG16(0x0b80), 0x0000 },
	{ CCI_REG16(0x0114), 0x0200 },
	{ CCI_REG16(0x081c), 0x0018 },
	{ CCI_REG16(0x081e), 0x0f00 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x111e), 0x0008 },
	{ CCI_REG16(0x59b0), 0x0200 },
	{ CCI_REG16(0x13c6), 0x0100 },
	{ CCI_REG16(0x5310), 0x0000 },
	{ CCI_REG16(0x5228), 0x029b },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0902), 0x0001 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x6b90), 0x0000 },
	{ CCI_REG16(0x125e), 0x0101 },
	{ CCI_REG16(0x13f4), 0x0601 },
	{ CCI_REG16(0x2890), 0x0201 },
	{ CCI_REG16(0x2892), 0x0200 },
	{ CCI_REG16(0x13f6), 0x0348 },
	{ CCI_REG16(0x55f0), 0x0040 },
	{ CCI_REG16(0x6c98), 0x0100 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0b06), 0x0101 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x6ca4), 0x0100 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0fea), 0x2040 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x53ac), 0x1001 },
	{ CCI_REG16(0x12b8), 0x0000 },
	{ CCI_REG16(0x522c), 0x0608 },
	{ CCI_REG16(0x12bc), 0x0001 },
	{ CCI_REG16(0xeea8), 0x0001 },
	{ CCI_REG16(0xeeaa), 0x06b8 },
	{ CCI_REG16(0xeeac), 0x0100 },
	{ CCI_REG16(0xeeb6), 0x0000 },
	{ CCI_REG16(0xeeb8), 0x0000 },
	{ CCI_REG16(0xeeba), 0x0000 },
	{ CCI_REG16(0xeec0), 0x0000 },
	{ CCI_REG16(0xeec8), 0x0000 },
	{ CCI_REG16(0xeece), 0x0000 },
	{ CCI_REG16(0xeee2), 0x0101 },
	{ CCI_REG16(0xeee4), 0x0100 },
	{ CCI_REG16(0xeee6), 0x0100 },
	{ CCI_REG16(0xeee8), 0x0000 },
	{ CCI_REG16(0xeeea), 0x0001 },
	{ CCI_REG16(0xeeec), 0x0200 },
	{ CCI_REG16(0xeed8), 0x0000 },
	{ CCI_REG16(0xeeda), 0x0000 },
	{ CCI_REG16(0xeedc), 0x0000 },
	{ CCI_REG16(0xeede), 0x0000 },
	{ CCI_REG16(0xeee0), 0x0000 },
	{ CCI_REG16(0xeeb0), 0x0080 },
	{ CCI_REG16(0xeeb2), 0x8d04 },
	{ CCI_REG16(0xeeb4), 0x0000 },
	{ CCI_REG16(0x1454), 0x0009 },
	{ CCI_REG16(0x1468), 0x0012 },
	{ CCI_REG16(0x146c), 0x000f },
	{ CCI_REG16(0x1484), 0x003e },
	{ CCI_REG16(0x148c), 0x0016 },
	{ CCI_REG16(0x14ac), 0x0000 },
	{ CCI_REG16(0x14b4), 0x0003 },
	{ CCI_REG16(0x14b8), 0x000e },
	{ CCI_REG16(0x14c0), 0x0012 },
	{ CCI_REG16(0x1828), 0x0000 },
	{ CCI_REG16(0x1848), 0x006b },
	{ CCI_REG16(0x184c), 0x006b },
	{ CCI_REG16(0x1850), 0x006b },
	{ CCI_REG16(0x1854), 0x006b },
	{ CCI_REG16(0x1b84), 0x0000 },
	{ CCI_REG16(0x2852), 0x0606 },
	{ CCI_REG16(0x25f4), 0x02bc },
	{ CCI_REG16(0x52fe), 0xa6e2 },
	{ CCI_REG16(0x51ee), 0x0502 },
	{ CCI_REG16(0x51f2), 0x0504 },
	{ CCI_REG16(0x14cc), 0x006e },
	{ CCI_REG16(0x14d0), 0x0069 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0346), 0x0000 },
	{ CCI_REG16(0x034a), 0x0bdf },
	{ CCI_REG16(0x034c), 0x0fc0 },
	{ CCI_REG16(0x034e), 0x0bd0 },
	{ CCI_REG16(0x0352), 0x0008 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0900), 0x0221 },
	{ CCI_REG16(0x0312), 0x0001 },
	{ CCI_REG16(0x0310), 0x00e2 },
	{ CCI_REG16(0x0342), 0x2bc0 },
	{ CCI_REG16(0x0340), 0x0cfc },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x12c8), 0x0100 },
	{ CCI_REG16(0x12ba), 0x0008 },
	{ CCI_REG16(0xeeae), 0x0018 },
	{ CCI_REG16(0x13d2), 0x0070 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6214), 0xf9f0 },
	{ CCI_REG16(0x6218), 0xf9f0 },
	{ CCI_REG16(0x6000), 0x0085 },
};

/*
 * sensor_2la_setfile_A_19p2_4032x2268_60fps (stock setfile 1, "2_4032x2268 60fps"),
 * [setA]:226-406: entry n is [setA] line 228 + n.
 */
static const struct cci_reg_sequence s5k2la_4032x2268_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x520c), 0x4b08 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0136), 0x1300 },
	{ CCI_REG16(0x013e), 0x00c8 },
	{ CCI_REG16(0xf454), 0x0011 },
	{ CCI_REG16(0xf456), 0x0011 },
	{ CCI_REG16(0xf458), 0x0018 },
	{ CCI_REG16(0xf45a), 0x0018 },
	{ CCI_REG16(0xf45c), 0x0013 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x15a4), 0x0006 },
	{ CCI_REG16(0x53c8), 0x0064 },
	{ CCI_REG16(0x53c6), 0x076c },
	{ CCI_REG16(0x53c4), 0x0530 },
	{ CCI_REG16(0x53cc), 0x06a0 },
	{ CCI_REG16(0x53c2), 0x06e9 },
	{ CCI_REG16(0x53ca), 0x076c },
	{ CCI_REG16(0x5620), 0x045b },
	{ CCI_REG16(0x5c5c), 0x0100 },
	{ CCI_REG16(0x5c5e), 0x0100 },
	{ CCI_REG16(0x5c60), 0x1000 },
	{ CCI_REG16(0x5c62), 0x1000 },
	{ CCI_REG16(0x5c64), 0x0fae },
	{ CCI_REG16(0x522e), 0x2000 },
	{ CCI_REG16(0x51d2), 0x0102 },
	{ CCI_REG16(0x5208), 0x0c02 },
	{ CCI_REG16(0x520a), 0x0418 },
	{ CCI_REG16(0x520e), 0x0806 },
	{ CCI_REG16(0x51de), 0x302e },
	{ CCI_REG16(0x51e2), 0x302e },
	{ CCI_REG16(0x51ea), 0x302e },
	{ CCI_REG16(0x5300), 0x876a },
	{ CCI_REG16(0x5302), 0x0214 },
	{ CCI_REG16(0x5304), 0x0080 },
	{ CCI_REG16(0x522a), 0x0080 },
	{ CCI_REG16(0x5232), 0x0040 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xf45e), 0x0000 },
	{ CCI_REG16(0xf43e), 0x0002 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x5230), 0xaa9b },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xf438), 0x0013 },
	{ CCI_REG16(0xf43a), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x51fe), 0x040a },
	{ CCI_REG16(0x51f6), 0x0404 },
	{ CCI_REG16(0x51fa), 0x0f0b },
	{ CCI_REG16(0x5202), 0x070f },
	{ CCI_REG16(0x521c), 0x4559 },
	{ CCI_REG16(0x521e), 0xfc55 },
	{ CCI_REG16(0x5220), 0xfcf3 },
	{ CCI_REG16(0x5222), 0xfcbf },
	{ CCI_REG16(0x5224), 0x0006 },
	{ CCI_REG16(0x1114), 0x0000 },
	{ CCI_REG16(0x531c), 0x000a },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xf630), 0x0fff },
	{ CCI_REG16(0xf632), 0x0fff },
	{ CCI_REG16(0x011c), 0x0101 },
	{ CCI_REG16(0x0344), 0x0010 },
	{ CCI_REG16(0x0348), 0x1f8f },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0404), 0x1000 },
	{ CCI_REG16(0x0402), 0x1010 },
	{ CCI_REG16(0x0304), 0x0003 },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x0306), 0x0106 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0300), 0x0006 },
	{ CCI_REG16(0x030e), 0x0003 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0b02), 0x0100 },
	{ CCI_REG16(0x0b80), 0x0000 },
	{ CCI_REG16(0x0114), 0x0200 },
	{ CCI_REG16(0x081c), 0x0018 },
	{ CCI_REG16(0x081e), 0x0f00 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x111e), 0x0008 },
	{ CCI_REG16(0x59b0), 0x0200 },
	{ CCI_REG16(0x13c6), 0x0100 },
	{ CCI_REG16(0x5310), 0x0000 },
	{ CCI_REG16(0x5228), 0x029b },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0902), 0x0001 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x6b90), 0x0000 },
	{ CCI_REG16(0x125e), 0x0101 },
	{ CCI_REG16(0x13f4), 0x0601 },
	{ CCI_REG16(0x2890), 0x0201 },
	{ CCI_REG16(0x2892), 0x0200 },
	{ CCI_REG16(0x13f6), 0x0348 },
	{ CCI_REG16(0x55f0), 0x0040 },
	{ CCI_REG16(0x6c98), 0x0100 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0b06), 0x0101 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x6ca4), 0x0100 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0fea), 0x2040 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x53ac), 0x1001 },
	{ CCI_REG16(0x12b8), 0x0000 },
	{ CCI_REG16(0x522c), 0x0608 },
	{ CCI_REG16(0x12bc), 0x0001 },
	{ CCI_REG16(0xeea8), 0x0001 },
	{ CCI_REG16(0xeeaa), 0x06b8 },
	{ CCI_REG16(0xeeac), 0x0100 },
	{ CCI_REG16(0xeeb6), 0x0000 },
	{ CCI_REG16(0xeeb8), 0x0000 },
	{ CCI_REG16(0xeeba), 0x0000 },
	{ CCI_REG16(0xeec0), 0x0000 },
	{ CCI_REG16(0xeec8), 0x0000 },
	{ CCI_REG16(0xeece), 0x0000 },
	{ CCI_REG16(0xeee2), 0x0101 },
	{ CCI_REG16(0xeee4), 0x0100 },
	{ CCI_REG16(0xeee6), 0x0100 },
	{ CCI_REG16(0xeee8), 0x0000 },
	{ CCI_REG16(0xeeea), 0x0001 },
	{ CCI_REG16(0xeeec), 0x0200 },
	{ CCI_REG16(0xeed8), 0x0000 },
	{ CCI_REG16(0xeeda), 0x0000 },
	{ CCI_REG16(0xeedc), 0x0000 },
	{ CCI_REG16(0xeede), 0x0000 },
	{ CCI_REG16(0xeee0), 0x0000 },
	{ CCI_REG16(0xeeb0), 0x0080 },
	{ CCI_REG16(0xeeb2), 0x8d04 },
	{ CCI_REG16(0xeeb4), 0x0000 },
	{ CCI_REG16(0x1454), 0x0009 },
	{ CCI_REG16(0x1468), 0x0012 },
	{ CCI_REG16(0x146c), 0x000f },
	{ CCI_REG16(0x1484), 0x003e },
	{ CCI_REG16(0x148c), 0x0016 },
	{ CCI_REG16(0x14ac), 0x0000 },
	{ CCI_REG16(0x14b4), 0x0003 },
	{ CCI_REG16(0x14b8), 0x000e },
	{ CCI_REG16(0x14c0), 0x0012 },
	{ CCI_REG16(0x1828), 0x0000 },
	{ CCI_REG16(0x1848), 0x006b },
	{ CCI_REG16(0x184c), 0x006b },
	{ CCI_REG16(0x1850), 0x006b },
	{ CCI_REG16(0x1854), 0x006b },
	{ CCI_REG16(0x1b84), 0x0000 },
	{ CCI_REG16(0x2852), 0x0606 },
	{ CCI_REG16(0x25f4), 0x02bc },
	{ CCI_REG16(0x52fe), 0xa6e2 },
	{ CCI_REG16(0x51ee), 0x0502 },
	{ CCI_REG16(0x51f2), 0x0504 },
	{ CCI_REG16(0x14cc), 0x006e },
	{ CCI_REG16(0x14d0), 0x0069 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0346), 0x0180 },
	{ CCI_REG16(0x034a), 0x0a5b },
	{ CCI_REG16(0x034c), 0x0fc0 },
	{ CCI_REG16(0x034e), 0x08dc },
	{ CCI_REG16(0x0352), 0x0000 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0900), 0x0221 },
	{ CCI_REG16(0x0312), 0x0001 },
	{ CCI_REG16(0x0310), 0x00e2 },
	{ CCI_REG16(0x0342), 0x2bc0 },
	{ CCI_REG16(0x0340), 0x0cfc },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x12c8), 0x0100 },
	{ CCI_REG16(0x12ba), 0x0008 },
	{ CCI_REG16(0xeeae), 0x0018 },
	{ CCI_REG16(0x13d2), 0x0070 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6214), 0xf9f0 },
	{ CCI_REG16(0x6218), 0xf9f0 },
	{ CCI_REG16(0x6000), 0x0085 },
};

/*
 * sensor_2la_setfile_A_19p2_2800x2100_30fps (stock setfile 7, "12_2800x2100 30fps"),
 * [setA]:1318-1498: entry n is [setA] line 1320 + n.
 */
static const struct cci_reg_sequence s5k2la_2800x2100_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x520c), 0x4b08 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0136), 0x1300 },
	{ CCI_REG16(0x013e), 0x00c8 },
	{ CCI_REG16(0xf454), 0x0011 },
	{ CCI_REG16(0xf456), 0x0011 },
	{ CCI_REG16(0xf458), 0x0018 },
	{ CCI_REG16(0xf45a), 0x0018 },
	{ CCI_REG16(0xf45c), 0x0013 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x15a4), 0x0006 },
	{ CCI_REG16(0x53c8), 0x0064 },
	{ CCI_REG16(0x53c6), 0x076c },
	{ CCI_REG16(0x53c4), 0x0530 },
	{ CCI_REG16(0x53cc), 0x06a0 },
	{ CCI_REG16(0x53c2), 0x06e9 },
	{ CCI_REG16(0x53ca), 0x076c },
	{ CCI_REG16(0x5620), 0x045b },
	{ CCI_REG16(0x5c5c), 0x0100 },
	{ CCI_REG16(0x5c5e), 0x0100 },
	{ CCI_REG16(0x5c60), 0x1000 },
	{ CCI_REG16(0x5c62), 0x1000 },
	{ CCI_REG16(0x5c64), 0x0fae },
	{ CCI_REG16(0x522e), 0x2000 },
	{ CCI_REG16(0x51d2), 0x0102 },
	{ CCI_REG16(0x5208), 0x0c02 },
	{ CCI_REG16(0x520a), 0x0418 },
	{ CCI_REG16(0x520e), 0x0806 },
	{ CCI_REG16(0x51de), 0x302e },
	{ CCI_REG16(0x51e2), 0x302e },
	{ CCI_REG16(0x51ea), 0x302e },
	{ CCI_REG16(0x5300), 0x876a },
	{ CCI_REG16(0x5302), 0x0214 },
	{ CCI_REG16(0x5304), 0x0080 },
	{ CCI_REG16(0x522a), 0x0080 },
	{ CCI_REG16(0x5232), 0x0040 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xf45e), 0x0000 },
	{ CCI_REG16(0xf43e), 0x0002 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x5230), 0xaa9b },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xf438), 0x0013 },
	{ CCI_REG16(0xf43a), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x51fe), 0x040a },
	{ CCI_REG16(0x51f6), 0x0404 },
	{ CCI_REG16(0x51fa), 0x0f0b },
	{ CCI_REG16(0x5202), 0x070f },
	{ CCI_REG16(0x521c), 0x4559 },
	{ CCI_REG16(0x521e), 0xfc55 },
	{ CCI_REG16(0x5220), 0xfcf3 },
	{ CCI_REG16(0x5222), 0xfcbf },
	{ CCI_REG16(0x5224), 0x0006 },
	{ CCI_REG16(0x1114), 0x0000 },
	{ CCI_REG16(0x531c), 0x000a },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xf630), 0x0fff },
	{ CCI_REG16(0xf632), 0x0fff },
	{ CCI_REG16(0x011c), 0x0101 },
	{ CCI_REG16(0x0344), 0x04e0 },
	{ CCI_REG16(0x0348), 0x1abf },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0404), 0x1000 },
	{ CCI_REG16(0x0402), 0x1010 },
	{ CCI_REG16(0x0304), 0x0003 },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x0306), 0x0106 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0300), 0x0006 },
	{ CCI_REG16(0x030e), 0x0003 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0b02), 0x0100 },
	{ CCI_REG16(0x0b80), 0x0000 },
	{ CCI_REG16(0x0114), 0x0200 },
	{ CCI_REG16(0x081c), 0x0018 },
	{ CCI_REG16(0x081e), 0x0f00 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x111e), 0x0008 },
	{ CCI_REG16(0x59b0), 0x0200 },
	{ CCI_REG16(0x13c6), 0x0100 },
	{ CCI_REG16(0x5310), 0x0000 },
	{ CCI_REG16(0x5228), 0x029b },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0902), 0x0001 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x6b90), 0x0000 },
	{ CCI_REG16(0x125e), 0x0101 },
	{ CCI_REG16(0x13f4), 0x0601 },
	{ CCI_REG16(0x2890), 0x0201 },
	{ CCI_REG16(0x2892), 0x0200 },
	{ CCI_REG16(0x13f6), 0x0348 },
	{ CCI_REG16(0x55f0), 0x0040 },
	{ CCI_REG16(0x6c98), 0x0100 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0b06), 0x0101 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x6ca4), 0x0100 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0fea), 0x2040 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x53ac), 0x1001 },
	{ CCI_REG16(0x12b8), 0x0000 },
	{ CCI_REG16(0x522c), 0x0608 },
	{ CCI_REG16(0x12bc), 0x0001 },
	{ CCI_REG16(0xeea8), 0x0001 },
	{ CCI_REG16(0xeeaa), 0x06b8 },
	{ CCI_REG16(0xeeac), 0x0100 },
	{ CCI_REG16(0xeeb6), 0x0000 },
	{ CCI_REG16(0xeeb8), 0x0000 },
	{ CCI_REG16(0xeeba), 0x0000 },
	{ CCI_REG16(0xeec0), 0x0000 },
	{ CCI_REG16(0xeec8), 0x0000 },
	{ CCI_REG16(0xeece), 0x0000 },
	{ CCI_REG16(0xeee2), 0x0101 },
	{ CCI_REG16(0xeee4), 0x0100 },
	{ CCI_REG16(0xeee6), 0x0100 },
	{ CCI_REG16(0xeee8), 0x0000 },
	{ CCI_REG16(0xeeea), 0x0001 },
	{ CCI_REG16(0xeeec), 0x0200 },
	{ CCI_REG16(0xeed8), 0x0000 },
	{ CCI_REG16(0xeeda), 0x0000 },
	{ CCI_REG16(0xeedc), 0x0000 },
	{ CCI_REG16(0xeede), 0x0000 },
	{ CCI_REG16(0xeee0), 0x0000 },
	{ CCI_REG16(0xeeb0), 0x0080 },
	{ CCI_REG16(0xeeb2), 0x8d04 },
	{ CCI_REG16(0xeeb4), 0x0000 },
	{ CCI_REG16(0x1454), 0x0009 },
	{ CCI_REG16(0x1468), 0x0012 },
	{ CCI_REG16(0x146c), 0x000f },
	{ CCI_REG16(0x1484), 0x003e },
	{ CCI_REG16(0x148c), 0x0016 },
	{ CCI_REG16(0x14ac), 0x0000 },
	{ CCI_REG16(0x14b4), 0x0003 },
	{ CCI_REG16(0x14b8), 0x000e },
	{ CCI_REG16(0x14c0), 0x0012 },
	{ CCI_REG16(0x1828), 0x0000 },
	{ CCI_REG16(0x1848), 0x006b },
	{ CCI_REG16(0x184c), 0x006b },
	{ CCI_REG16(0x1850), 0x006b },
	{ CCI_REG16(0x1854), 0x006b },
	{ CCI_REG16(0x1b84), 0x0000 },
	{ CCI_REG16(0x2852), 0x0606 },
	{ CCI_REG16(0x25f4), 0x02bc },
	{ CCI_REG16(0x52fe), 0xa6e2 },
	{ CCI_REG16(0x51ee), 0x0502 },
	{ CCI_REG16(0x51f2), 0x0504 },
	{ CCI_REG16(0x14cc), 0x006e },
	{ CCI_REG16(0x14d0), 0x0069 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0346), 0x01c0 },
	{ CCI_REG16(0x034a), 0x0a1b },
	{ CCI_REG16(0x034c), 0x0af0 },
	{ CCI_REG16(0x034e), 0x0834 },
	{ CCI_REG16(0x0352), 0x0014 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0900), 0x0221 },
	{ CCI_REG16(0x0312), 0x0001 },
	{ CCI_REG16(0x0310), 0x00e2 },
	{ CCI_REG16(0x0342), 0x2bc0 },
	{ CCI_REG16(0x0340), 0x19f8 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x12c8), 0x0100 },
	{ CCI_REG16(0x12ba), 0x0008 },
	{ CCI_REG16(0xeeae), 0x0018 },
	{ CCI_REG16(0x13d2), 0x0070 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6214), 0xf9f0 },
	{ CCI_REG16(0x6218), 0xf9f0 },
	{ CCI_REG16(0x6000), 0x0085 },
};

/*
 * sensor_2la_setfile_A_19p2_2016x1512_120fps (stock setfile 6, "10_2016x1512 120fps"),
 * [setA]:1136-1316: entry n is [setA] line 1138 + n.
 */
static const struct cci_reg_sequence s5k2la_2016x1512_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x520c), 0x4b08 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0136), 0x1300 },
	{ CCI_REG16(0x013e), 0x00c8 },
	{ CCI_REG16(0xf454), 0x0011 },
	{ CCI_REG16(0xf456), 0x0011 },
	{ CCI_REG16(0xf458), 0x0018 },
	{ CCI_REG16(0xf45a), 0x0018 },
	{ CCI_REG16(0xf45c), 0x0013 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x15a4), 0x0006 },
	{ CCI_REG16(0x53c8), 0x0064 },
	{ CCI_REG16(0x53c6), 0x076c },
	{ CCI_REG16(0x53c4), 0x0530 },
	{ CCI_REG16(0x53cc), 0x06a0 },
	{ CCI_REG16(0x53c2), 0x06e9 },
	{ CCI_REG16(0x53ca), 0x076c },
	{ CCI_REG16(0x5620), 0x045b },
	{ CCI_REG16(0x5c5c), 0x0100 },
	{ CCI_REG16(0x5c5e), 0x0100 },
	{ CCI_REG16(0x5c60), 0x1000 },
	{ CCI_REG16(0x5c62), 0x1000 },
	{ CCI_REG16(0x5c64), 0x0fae },
	{ CCI_REG16(0x522e), 0x2000 },
	{ CCI_REG16(0x51d2), 0x0102 },
	{ CCI_REG16(0x5208), 0x0c02 },
	{ CCI_REG16(0x520a), 0x0418 },
	{ CCI_REG16(0x520e), 0x0806 },
	{ CCI_REG16(0x51de), 0x302e },
	{ CCI_REG16(0x51e2), 0x302e },
	{ CCI_REG16(0x51ea), 0x302e },
	{ CCI_REG16(0x5300), 0x876a },
	{ CCI_REG16(0x5302), 0x0214 },
	{ CCI_REG16(0x5304), 0x0080 },
	{ CCI_REG16(0x522a), 0x0080 },
	{ CCI_REG16(0x5232), 0x0040 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xf45e), 0x0000 },
	{ CCI_REG16(0xf43e), 0x0002 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x5230), 0xaa9b },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xf438), 0x0013 },
	{ CCI_REG16(0xf43a), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x51fe), 0x040a },
	{ CCI_REG16(0x51f6), 0x0404 },
	{ CCI_REG16(0x51fa), 0x0f0b },
	{ CCI_REG16(0x5202), 0x070f },
	{ CCI_REG16(0x521c), 0x4559 },
	{ CCI_REG16(0x521e), 0xfc55 },
	{ CCI_REG16(0x5220), 0xfcf3 },
	{ CCI_REG16(0x5222), 0xfcbf },
	{ CCI_REG16(0x5224), 0x0006 },
	{ CCI_REG16(0x1114), 0x0000 },
	{ CCI_REG16(0x531c), 0x000a },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xf630), 0x0fff },
	{ CCI_REG16(0xf632), 0x0fff },
	{ CCI_REG16(0x011c), 0x0101 },
	{ CCI_REG16(0x0344), 0x0010 },
	{ CCI_REG16(0x0348), 0x1f8f },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0404), 0x1000 },
	{ CCI_REG16(0x0402), 0x1010 },
	{ CCI_REG16(0x0304), 0x0003 },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x0306), 0x0106 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0300), 0x0006 },
	{ CCI_REG16(0x030e), 0x0003 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0b02), 0x0100 },
	{ CCI_REG16(0x0b80), 0x0000 },
	{ CCI_REG16(0x0114), 0x0200 },
	{ CCI_REG16(0x081c), 0x0018 },
	{ CCI_REG16(0x081e), 0x0f00 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x111e), 0x0008 },
	{ CCI_REG16(0x59b0), 0x0200 },
	{ CCI_REG16(0x13c6), 0x0100 },
	{ CCI_REG16(0x5310), 0x0000 },
	{ CCI_REG16(0x5228), 0x029b },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0902), 0x0001 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x6b90), 0x0000 },
	{ CCI_REG16(0x125e), 0x0101 },
	{ CCI_REG16(0x13f4), 0x0601 },
	{ CCI_REG16(0x2890), 0x0201 },
	{ CCI_REG16(0x2892), 0x0200 },
	{ CCI_REG16(0x13f6), 0x0348 },
	{ CCI_REG16(0x55f0), 0x0040 },
	{ CCI_REG16(0x6c98), 0x0100 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0b06), 0x0101 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x6ca4), 0x0100 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0fea), 0x2040 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x53ac), 0x1001 },
	{ CCI_REG16(0x12b8), 0x0000 },
	{ CCI_REG16(0x522c), 0x0608 },
	{ CCI_REG16(0x12bc), 0x0001 },
	{ CCI_REG16(0xeea8), 0x0001 },
	{ CCI_REG16(0xeeaa), 0x06b8 },
	{ CCI_REG16(0xeeac), 0x0100 },
	{ CCI_REG16(0xeeb6), 0x0000 },
	{ CCI_REG16(0xeeb8), 0x0000 },
	{ CCI_REG16(0xeeba), 0x0000 },
	{ CCI_REG16(0xeec0), 0x0000 },
	{ CCI_REG16(0xeec8), 0x0000 },
	{ CCI_REG16(0xeece), 0x0000 },
	{ CCI_REG16(0xeee2), 0x0101 },
	{ CCI_REG16(0xeee4), 0x0100 },
	{ CCI_REG16(0xeee6), 0x0100 },
	{ CCI_REG16(0xeee8), 0x0000 },
	{ CCI_REG16(0xeeea), 0x0001 },
	{ CCI_REG16(0xeeec), 0x0200 },
	{ CCI_REG16(0xeed8), 0x0000 },
	{ CCI_REG16(0xeeda), 0x0000 },
	{ CCI_REG16(0xeedc), 0x0000 },
	{ CCI_REG16(0xeede), 0x0000 },
	{ CCI_REG16(0xeee0), 0x0000 },
	{ CCI_REG16(0xeeb0), 0x0080 },
	{ CCI_REG16(0xeeb2), 0x8d04 },
	{ CCI_REG16(0xeeb4), 0x0000 },
	{ CCI_REG16(0x1454), 0x0001 },
	{ CCI_REG16(0x1468), 0x0007 },
	{ CCI_REG16(0x146c), 0x0005 },
	{ CCI_REG16(0x1484), 0x003e },
	{ CCI_REG16(0x148c), 0x0016 },
	{ CCI_REG16(0x14ac), 0xffdb },
	{ CCI_REG16(0x14b4), 0x0006 },
	{ CCI_REG16(0x14b8), 0x0034 },
	{ CCI_REG16(0x14c0), 0x000f },
	{ CCI_REG16(0x1828), 0xfff6 },
	{ CCI_REG16(0x1848), 0x003c },
	{ CCI_REG16(0x184c), 0x003c },
	{ CCI_REG16(0x1850), 0x003c },
	{ CCI_REG16(0x1854), 0x003c },
	{ CCI_REG16(0x1b84), 0xfff8 },
	{ CCI_REG16(0x2852), 0x2020 },
	{ CCI_REG16(0x25f4), 0x0266 },
	{ CCI_REG16(0x52fe), 0x86e2 },
	{ CCI_REG16(0x51ee), 0x050a },
	{ CCI_REG16(0x51f2), 0x0504 },
	{ CCI_REG16(0x14cc), 0x0050 },
	{ CCI_REG16(0x14d0), 0x004b },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0346), 0x0000 },
	{ CCI_REG16(0x034a), 0x0bdf },
	{ CCI_REG16(0x034c), 0x07e0 },
	{ CCI_REG16(0x034e), 0x05e8 },
	{ CCI_REG16(0x0352), 0x0004 },
	{ CCI_REG16(0x0382), 0x0003 },
	{ CCI_REG16(0x0386), 0x0003 },
	{ CCI_REG16(0x0900), 0x0242 },
	{ CCI_REG16(0x0312), 0x0000 },
	{ CCI_REG16(0x0310), 0x00b6 },
	{ CCI_REG16(0x0342), 0x1818 },
	{ CCI_REG16(0x0340), 0x0bcc },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x12c8), 0x0101 },
	{ CCI_REG16(0x12ba), 0x0010 },
	{ CCI_REG16(0xeeae), 0x0178 },
	{ CCI_REG16(0x13d2), 0x0540 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6214), 0xf9f0 },
	{ CCI_REG16(0x6218), 0xf9f0 },
	{ CCI_REG16(0x6000), 0x0085 },
};

/*
 * sensor_2la_setfile_A_19p2_2016x1134_240fps (stock setfile 3, "4_2016x1134 240fps"),
 * [setA]:590-770: entry n is [setA] line 592 + n.
 */
static const struct cci_reg_sequence s5k2la_2016x1134_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x520c), 0x4b08 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0136), 0x1300 },
	{ CCI_REG16(0x013e), 0x00c8 },
	{ CCI_REG16(0xf454), 0x0011 },
	{ CCI_REG16(0xf456), 0x0011 },
	{ CCI_REG16(0xf458), 0x0018 },
	{ CCI_REG16(0xf45a), 0x0018 },
	{ CCI_REG16(0xf45c), 0x0013 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x15a4), 0x0006 },
	{ CCI_REG16(0x53c8), 0x0064 },
	{ CCI_REG16(0x53c6), 0x076c },
	{ CCI_REG16(0x53c4), 0x0530 },
	{ CCI_REG16(0x53cc), 0x06a0 },
	{ CCI_REG16(0x53c2), 0x06e9 },
	{ CCI_REG16(0x53ca), 0x076c },
	{ CCI_REG16(0x5620), 0x045b },
	{ CCI_REG16(0x5c5c), 0x0100 },
	{ CCI_REG16(0x5c5e), 0x0100 },
	{ CCI_REG16(0x5c60), 0x1000 },
	{ CCI_REG16(0x5c62), 0x1000 },
	{ CCI_REG16(0x5c64), 0x0fae },
	{ CCI_REG16(0x522e), 0x2000 },
	{ CCI_REG16(0x51d2), 0x0102 },
	{ CCI_REG16(0x5208), 0x0c02 },
	{ CCI_REG16(0x520a), 0x0418 },
	{ CCI_REG16(0x520e), 0x0806 },
	{ CCI_REG16(0x51de), 0x302e },
	{ CCI_REG16(0x51e2), 0x302e },
	{ CCI_REG16(0x51ea), 0x302e },
	{ CCI_REG16(0x5300), 0x876a },
	{ CCI_REG16(0x5302), 0x0214 },
	{ CCI_REG16(0x5304), 0x0080 },
	{ CCI_REG16(0x522a), 0x0080 },
	{ CCI_REG16(0x5232), 0x0040 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xf45e), 0x0000 },
	{ CCI_REG16(0xf43e), 0x0002 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x5230), 0xaa9b },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xf438), 0x0013 },
	{ CCI_REG16(0xf43a), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x51fe), 0x040a },
	{ CCI_REG16(0x51f6), 0x0404 },
	{ CCI_REG16(0x51fa), 0x0f0b },
	{ CCI_REG16(0x5202), 0x070f },
	{ CCI_REG16(0x521c), 0x4559 },
	{ CCI_REG16(0x521e), 0xfc55 },
	{ CCI_REG16(0x5220), 0xfcf3 },
	{ CCI_REG16(0x5222), 0xfcbf },
	{ CCI_REG16(0x5224), 0x0006 },
	{ CCI_REG16(0x1114), 0x0000 },
	{ CCI_REG16(0x531c), 0x000a },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xf630), 0x0fff },
	{ CCI_REG16(0xf632), 0x0fff },
	{ CCI_REG16(0x011c), 0x0101 },
	{ CCI_REG16(0x0344), 0x0010 },
	{ CCI_REG16(0x0348), 0x1f8f },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0404), 0x1000 },
	{ CCI_REG16(0x0402), 0x1010 },
	{ CCI_REG16(0x0304), 0x0003 },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x0306), 0x0106 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0300), 0x0006 },
	{ CCI_REG16(0x030e), 0x0003 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0b02), 0x0100 },
	{ CCI_REG16(0x0b80), 0x0000 },
	{ CCI_REG16(0x0114), 0x0200 },
	{ CCI_REG16(0x081c), 0x0018 },
	{ CCI_REG16(0x081e), 0x0f00 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x111e), 0x0008 },
	{ CCI_REG16(0x59b0), 0x0200 },
	{ CCI_REG16(0x13c6), 0x0100 },
	{ CCI_REG16(0x5310), 0x0000 },
	{ CCI_REG16(0x5228), 0x029b },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0902), 0x0001 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x6b90), 0x0000 },
	{ CCI_REG16(0x125e), 0x0101 },
	{ CCI_REG16(0x13f4), 0x0601 },
	{ CCI_REG16(0x2890), 0x0201 },
	{ CCI_REG16(0x2892), 0x0200 },
	{ CCI_REG16(0x13f6), 0x0348 },
	{ CCI_REG16(0x55f0), 0x0040 },
	{ CCI_REG16(0x6c98), 0x0100 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0b06), 0x0101 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x6ca4), 0x0100 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0fea), 0x2040 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x53ac), 0x1001 },
	{ CCI_REG16(0x12b8), 0x0000 },
	{ CCI_REG16(0x522c), 0x0608 },
	{ CCI_REG16(0x12bc), 0x0001 },
	{ CCI_REG16(0xeea8), 0x0001 },
	{ CCI_REG16(0xeeaa), 0x06b8 },
	{ CCI_REG16(0xeeac), 0x0100 },
	{ CCI_REG16(0xeeb6), 0x0000 },
	{ CCI_REG16(0xeeb8), 0x0000 },
	{ CCI_REG16(0xeeba), 0x0000 },
	{ CCI_REG16(0xeec0), 0x0000 },
	{ CCI_REG16(0xeec8), 0x0000 },
	{ CCI_REG16(0xeece), 0x0000 },
	{ CCI_REG16(0xeee2), 0x0101 },
	{ CCI_REG16(0xeee4), 0x0100 },
	{ CCI_REG16(0xeee6), 0x0100 },
	{ CCI_REG16(0xeee8), 0x0000 },
	{ CCI_REG16(0xeeea), 0x0001 },
	{ CCI_REG16(0xeeec), 0x0200 },
	{ CCI_REG16(0xeed8), 0x0000 },
	{ CCI_REG16(0xeeda), 0x0000 },
	{ CCI_REG16(0xeedc), 0x0000 },
	{ CCI_REG16(0xeede), 0x0000 },
	{ CCI_REG16(0xeee0), 0x0000 },
	{ CCI_REG16(0xeeb0), 0x0080 },
	{ CCI_REG16(0xeeb2), 0x8d04 },
	{ CCI_REG16(0xeeb4), 0x0000 },
	{ CCI_REG16(0x1454), 0x0001 },
	{ CCI_REG16(0x1468), 0x0007 },
	{ CCI_REG16(0x146c), 0x0005 },
	{ CCI_REG16(0x1484), 0x0023 },
	{ CCI_REG16(0x148c), 0x0007 },
	{ CCI_REG16(0x14ac), 0xffdb },
	{ CCI_REG16(0x14b4), 0x0006 },
	{ CCI_REG16(0x14b8), 0x0034 },
	{ CCI_REG16(0x14c0), 0x000f },
	{ CCI_REG16(0x1828), 0xfff6 },
	{ CCI_REG16(0x1848), 0x003c },
	{ CCI_REG16(0x184c), 0x003c },
	{ CCI_REG16(0x1850), 0x003c },
	{ CCI_REG16(0x1854), 0x003c },
	{ CCI_REG16(0x1b84), 0xfff8 },
	{ CCI_REG16(0x2852), 0x2020 },
	{ CCI_REG16(0x25f4), 0x0266 },
	{ CCI_REG16(0x52fe), 0x86e2 },
	{ CCI_REG16(0x51ee), 0x050a },
	{ CCI_REG16(0x51f2), 0x0506 },
	{ CCI_REG16(0x14cc), 0x0050 },
	{ CCI_REG16(0x14d0), 0x004b },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0346), 0x0180 },
	{ CCI_REG16(0x034a), 0x0a5b },
	{ CCI_REG16(0x034c), 0x07e0 },
	{ CCI_REG16(0x034e), 0x046e },
	{ CCI_REG16(0x0352), 0x0000 },
	{ CCI_REG16(0x0382), 0x0003 },
	{ CCI_REG16(0x0386), 0x0003 },
	{ CCI_REG16(0x0900), 0x0242 },
	{ CCI_REG16(0x0312), 0x0000 },
	{ CCI_REG16(0x0310), 0x00b6 },
	{ CCI_REG16(0x0342), 0x1330 },
	{ CCI_REG16(0x0340), 0x0768 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x12c8), 0x0101 },
	{ CCI_REG16(0x12ba), 0x0010 },
	{ CCI_REG16(0xeeae), 0x0068 },
	{ CCI_REG16(0x13d2), 0x0070 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6214), 0xf9f0 },
	{ CCI_REG16(0x6218), 0xf9f0 },
	{ CCI_REG16(0x6000), 0x0085 },
};

static const struct s5k2la_mode s5k2la_modes[] = {
	{
		/* stock setfile 5, dtsi mode5 ([dtsi]:128-135) */
		.width = 4032,		/* 0x034c = 0x0fc0, [setA]:1115 */
		.height = 3024,		/* 0x034e = 0x0bd0, [setA]:1116 */
		.fll = 3324,		/* 0x0340 = 0x0cfc, [setA]:1124, 1594 */
		.llp = 11200,		/* 0x0342 = 0x2bc0, [setA]:1123, 1595 */
		.exposure_margin = S5K2LA_EXPOSURE_MARGIN,
		/* 0x0310 = 0x00e2, 0x0312 = 1, [setA]:1121-1122, 1592; [dtsi]:129 */
		.link_freq = S5K2LA_LINK_FREQ_1446_IDX,
		.crop = {		/* [setA]:1019-1020, 1113-1117 */
			.left = 8,
			.top = 8,
			.width = 4032,
			.height = 3024,
		},
		.regs = s5k2la_4032x3024_regs,
		.num_regs = ARRAY_SIZE(s5k2la_4032x3024_regs),
		.fps = 60,		/* [dtsi]:129 */
		.lrte = false,		/* LRTE_DISABLE, [dtsi]:129 */
		.pd_width = 2016,	/* vc2 "in", [dtsi]:132 */
		.pd_height = 284,
	},
	{
		/* stock setfile 1, dtsi mode1 ([dtsi]:96-103) */
		.width = 4032,		/* 0x034c = 0x0fc0, [setA]:387 */
		.height = 2268,		/* 0x034e = 0x08dc, [setA]:388 */
		.fll = 3324,		/* 0x0340 = 0x0cfc, [setA]:396, 1558 */
		.llp = 11200,		/* 0x0342 = 0x2bc0, [setA]:395, 1559 */
		.exposure_margin = S5K2LA_EXPOSURE_MARGIN,
		/* 0x0310 = 0x00e2, 0x0312 = 1, [setA]:393-394, 1556; [dtsi]:97 */
		.link_freq = S5K2LA_LINK_FREQ_1446_IDX,
		/* rows 0x0180..0x0a5b, 0x0352 = 0, [setA]:291-292, 385-389 */
		.crop = {
			.left = 8,
			.top = 384,
			.width = 4032,
			.height = 2268,
		},
		.regs = s5k2la_4032x2268_regs,
		.num_regs = ARRAY_SIZE(s5k2la_4032x2268_regs),
		.fps = 60,		/* [dtsi]:97 */
		.lrte = true,		/* LRTE_ENABLE, [dtsi]:97 */
		.pd_width = 4032,	/* vc2 "in", [dtsi]:100 */
		.pd_height = 756,
	},
	{
		/* stock setfile 7, dtsi mode10 ([dtsi]:169-176) */
		.width = 2800,		/* 0x034c = 0x0af0, [setA]:1479 */
		.height = 2100,		/* 0x034e = 0x0834, [setA]:1480 */
		.fll = 6648,		/* 0x0340 = 0x19f8, [setA]:1488, 1612 */
		.llp = 11200,		/* 0x0342 = 0x2bc0, [setA]:1487, 1613 */
		.exposure_margin = S5K2LA_EXPOSURE_MARGIN,
		/* 0x0310 = 0x00e2, 0x0312 = 1, [setA]:1485-1486, 1610; [dtsi]:170 */
		.link_freq = S5K2LA_LINK_FREQ_1446_IDX,
		/*
		 * columns 0x04e0..0x1abf (half pixels), rows 0x01c0..0x0a1b less 20 + 20
		 * (0x0352 = 0x0014), [setA]:1383-1384, 1477-1481
		 */
		.crop = {
			.left = 624,
			.top = 468,
			.width = 2800,
			.height = 2100,
		},
		.regs = s5k2la_2800x2100_regs,
		.num_regs = ARRAY_SIZE(s5k2la_2800x2100_regs),
		.fps = 30,		/* [dtsi]:170 */
		.lrte = false,		/* LRTE_DISABLE, [dtsi]:170 */
		.pd_width = 2016,	/* vc2 "in", [dtsi]:173 */
		.pd_height = 284,
	},
	{
		/* stock setfile 6, dtsi mode8 ([dtsi]:152-159) */
		.width = 2016,		/* 0x034c = 0x07e0, [setA]:1297 */
		.height = 1512,		/* 0x034e = 0x05e8, [setA]:1298 */
		.fll = 3020,		/* 0x0340 = 0x0bcc, [setA]:1306, 1603 */
		.llp = 6168,		/* 0x0342 = 0x1818, [setA]:1305, 1604 */
		.exposure_margin = S5K2LA_EXPOSURE_MARGIN,
		/* 0x0310 = 0x00b6, 0x0312 = 0, [setA]:1303-1304, 1601; [dtsi]:153 */
		.link_freq = S5K2LA_LINK_FREQ_2329_IDX,
		/*
		 * 2x2 binning (0x0900 = 0x0242, 0x0382 = 0x0386 = 3) of rows 0..0x0bdf, less
		 * 4 + 4 binned lines (0x0352 = 4), [setA]:1201-1202, 1295-1302
		 */
		.crop = {
			.left = 8,
			.top = 8,
			.width = 4032,
			.height = 3024,
		},
		.regs = s5k2la_2016x1512_regs,
		.num_regs = ARRAY_SIZE(s5k2la_2016x1512_regs),
		.fps = 120,		/* [dtsi]:153 */
		.lrte = false,		/* LRTE_DISABLE, [dtsi]:153 */
		.pd_width = 2016,	/* vc2 "in", [dtsi]:156 */
		.pd_height = 284,
	},
	{
		/* stock setfile 3, dtsi mode3 ([dtsi]:112-119) */
		.width = 2016,		/* 0x034c = 0x07e0, [setA]:751 */
		.height = 1134,		/* 0x034e = 0x046e, [setA]:752 */
		.fll = 1896,		/* 0x0340 = 0x0768, [setA]:760, 1576 */
		.llp = 4912,		/* 0x0342 = 0x1330, [setA]:759, 1577 */
		.exposure_margin = S5K2LA_EXPOSURE_MARGIN_2016X1134,
		/* 0x0310 = 0x00b6, 0x0312 = 0, [setA]:757-758, 1574; [dtsi]:113 */
		.link_freq = S5K2LA_LINK_FREQ_2329_IDX,
		/*
		 * 2x2 binning (0x0900 = 0x0242, 0x0382 = 0x0386 = 3) of rows 0x0180..0x0a5b,
		 * 0x0352 = 0, [setA]:655-656, 749-756
		 */
		.crop = {
			.left = 8,
			.top = 384,
			.width = 4032,
			.height = 2268,
		},
		.regs = s5k2la_2016x1134_regs,
		.num_regs = ARRAY_SIZE(s5k2la_2016x1134_regs),
		.fps = 240,		/* [dtsi]:113 */
		.lrte = false,		/* LRTE_DISABLE, [dtsi]:113 */
		.pd_width = 4032,	/* vc2 "in", [dtsi]:116 */
		.pd_height = 567,
	},
};

static const s64 s5k2la_link_freq_menu[] = {
	[S5K2LA_LINK_FREQ_1446_IDX] = S5K2LA_LINK_FREQ_1446,
	[S5K2LA_LINK_FREQ_2329_IDX] = S5K2LA_LINK_FREQ_2329,
};

static const char * const s5k2la_test_pattern_menu[] = {
	"Disabled",
	"Solid Colour",
};

/* 0x6226 and 0x0600 per menu entry (0xb004 is 0 in both), [2la.c]:766-768, 781-783 */
static const u16 s5k2la_test_pattern_6226[] = {
	0x0000,
	0x0001,
};

static const u16 s5k2la_test_pattern_val[] = {
	0x0000,
	0x0001,
};

static inline struct s5k2la *to_s5k2la(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5k2la, sd);
}

static const struct s5k2la_mode *
s5k2la_find_mode(const struct v4l2_mbus_framefmt *fmt)
{
	return v4l2_find_nearest_size(s5k2la_modes, ARRAY_SIZE(s5k2la_modes),
				      width, height, fmt->width, fmt->height);
}

/* -----------------------------------------------------------------------------
 * Controls
 */

static int s5k2la_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k2la *s5k2la = container_of(ctrl->handler, struct s5k2la, ctrls);
	const struct v4l2_mbus_framefmt *fmt;
	const struct s5k2la_mode *mode;
	struct v4l2_subdev_state *state;
	int ret = 0;

	/* LINK_FREQ and HBLANK follow the mode; nothing to write */
	if (ctrl->flags & V4L2_CTRL_FLAG_READ_ONLY)
		return 0;

	state = v4l2_subdev_get_locked_active_state(&s5k2la->sd);
	fmt = v4l2_subdev_state_get_format(state, 0);
	mode = s5k2la_find_mode(fmt);

	if (ctrl->id == V4L2_CID_VBLANK) {
		/* the exposure must stay the mode's margin short of the frame */
		s64 exposure_max = fmt->height + ctrl->val - mode->exposure_margin;

		ret = __v4l2_ctrl_modify_range(s5k2la->exposure,
					       s5k2la->exposure->minimum,
					       exposure_max,
					       s5k2la->exposure->step,
					       s5k2la->exposure->default_value);
		if (ret)
			return ret;
	}

	/* the registers are written only while streaming, and all at stream start */
	if (pm_runtime_get_if_in_use(s5k2la->dev) == 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(s5k2la->regmap, S5K2LA_REG_WDR, 0, &ret);
		cci_write(s5k2la->regmap, S5K2LA_REG_EXPOSURE, ctrl->val, &ret);
		cci_write(s5k2la->regmap, S5K2LA_REG_CIT_SHIFT, 0, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(s5k2la->regmap, S5K2LA_REG_ANALOGUE_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		cci_write(s5k2la->regmap, S5K2LA_REG_DIGITAL_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(s5k2la->regmap, S5K2LA_REG_FRAME_LENGTH,
			  fmt->height + ctrl->val, &ret);
		cci_write(s5k2la->regmap, S5K2LA_REG_FLL_SHIFT, 0, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		if (ctrl->val == s5k2la->cur_pattern)
			break;
		cci_write(s5k2la->regmap, S5K2LA_REG_TP_6226,
			  s5k2la_test_pattern_6226[ctrl->val], &ret);
		cci_write(s5k2la->regmap, S5K2LA_REG_TP_B004, 0x0000, &ret);
		cci_write(s5k2la->regmap, S5K2LA_REG_TEST_PATTERN,
			  s5k2la_test_pattern_val[ctrl->val], &ret);
		if (!ret)
			s5k2la->cur_pattern = ctrl->val;
		break;
	default:
		dev_err(s5k2la->dev, "control 0x%x is not handled\n", ctrl->id);
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(s5k2la->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5k2la_ctrl_ops = {
	.s_ctrl = s5k2la_set_ctrl,
};

static int s5k2la_init_controls(struct s5k2la *s5k2la)
{
	const struct s5k2la_mode *mode = &s5k2la_modes[0];
	struct v4l2_ctrl_handler *hdl = &s5k2la->ctrls;
	struct v4l2_fwnode_device_properties props;
	int ret;

	ret = v4l2_fwnode_device_parse(s5k2la->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 10);

	s5k2la->link_freq = v4l2_ctrl_new_int_menu(hdl, &s5k2la_ctrl_ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(s5k2la_link_freq_menu) - 1,
						   mode->link_freq,
						   s5k2la_link_freq_menu);
	if (s5k2la->link_freq)
		s5k2la->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, &s5k2la_ctrl_ops, V4L2_CID_PIXEL_RATE,
			  S5K2LA_PIXEL_RATE, S5K2LA_PIXEL_RATE, 1,
			  S5K2LA_PIXEL_RATE);

	/* the line length is the mode table's: only the frame length changes */
	s5k2la->hblank = v4l2_ctrl_new_std(hdl, &s5k2la_ctrl_ops,
					   V4L2_CID_HBLANK,
					   mode->llp - mode->width,
					   mode->llp - mode->width, 1,
					   mode->llp - mode->width);
	if (s5k2la->hblank)
		s5k2la->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	s5k2la->vblank = v4l2_ctrl_new_std(hdl, &s5k2la_ctrl_ops,
					   V4L2_CID_VBLANK,
					   mode->fll - mode->height,
					   S5K2LA_FRAME_LENGTH_MAX - mode->height, 1,
					   mode->fll - mode->height);

	s5k2la->exposure = v4l2_ctrl_new_std(hdl, &s5k2la_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K2LA_EXPOSURE_MIN,
					     mode->fll - mode->exposure_margin, 1,
					     S5K2LA_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std(hdl, &s5k2la_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5K2LA_ANA_GAIN_MIN, S5K2LA_ANA_GAIN_MAX, 1,
			  S5K2LA_ANA_GAIN_DEFAULT);

	v4l2_ctrl_new_std(hdl, &s5k2la_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  S5K2LA_DGTL_GAIN_MIN, S5K2LA_DGTL_GAIN_MAX, 1,
			  S5K2LA_DGTL_GAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(hdl, &s5k2la_ctrl_ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5k2la_test_pattern_menu) - 1,
				     0, 0, s5k2la_test_pattern_menu);

	v4l2_ctrl_new_fwnode_properties(hdl, &s5k2la_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		dev_err(s5k2la->dev, "failed to add the controls: %d\n", ret);
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	s5k2la->sd.ctrl_handler = hdl;

	return 0;
}

/* the link frequency, frame length and exposure limits of a newly set mode, at its default rate */
static int s5k2la_update_controls(struct s5k2la *s5k2la,
				  const struct s5k2la_mode *mode)
{
	u32 hblank = mode->llp - mode->width;
	u32 vblank = mode->fll - mode->height;
	int ret;

	ret = __v4l2_ctrl_s_ctrl(s5k2la->link_freq, mode->link_freq);
	if (ret)
		return ret;

	/* first the exposure: the old mode's value may be above the new maximum */
	ret = __v4l2_ctrl_modify_range(s5k2la->exposure, S5K2LA_EXPOSURE_MIN,
				       mode->fll - mode->exposure_margin, 1,
				       S5K2LA_EXPOSURE_DEFAULT);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_modify_range(s5k2la->vblank, vblank,
				       S5K2LA_FRAME_LENGTH_MAX - mode->height,
				       1, vblank);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl(s5k2la->vblank, vblank);
	if (ret)
		return ret;

	return __v4l2_ctrl_modify_range(s5k2la->hblank, hblank, hblank, 1,
					hblank);
}

/* -----------------------------------------------------------------------------
 * Streaming
 */

static int s5k2la_identify(struct s5k2la *s5k2la)
{
	unsigned int i;
	u64 id, rev;
	int ret;

	/* stock's revision check: the first access after power-on, retried on an I2C error */
	for (i = 0; i < S5K2LA_REV_TRIES; i++) {
		ret = cci_read(s5k2la->regmap, S5K2LA_REG_REVISION, &rev, NULL);
		if (!ret)
			break;

		usleep_range(S5K2LA_REV_RETRY_US, S5K2LA_REV_RETRY_US + 1000);
	}
	if (ret)
		return dev_err_probe(s5k2la->dev, ret,
				     "failed to read the revision\n");

	ret = cci_read(s5k2la->regmap, S5K2LA_REG_MODEL_ID, &id, NULL);
	if (ret)
		return dev_err_probe(s5k2la->dev, ret,
				     "failed to read the model ID\n");

	if (id != S5K2LA_MODEL_ID)
		return dev_err_probe(s5k2la->dev, -ENODEV,
				     "model ID 0x%04llx, not 0x%04x\n",
				     id, S5K2LA_MODEL_ID);

	if (rev != S5K2LA_REVISION)
		dev_warn(s5k2la->dev, "S5K2LA revision 0x%04llx, stock's is 0x%04x\n",
			 rev, S5K2LA_REVISION);
	else
		dev_dbg(s5k2la->dev, "S5K2LA revision 0x%04llx\n", rev);

	return 0;
}

/* sensor_cis_set_registers(): 3 ms, then the entries in order, its delays included */
static int s5k2la_write_table(struct s5k2la *s5k2la,
			      const struct cci_reg_sequence *regs,
			      unsigned int num_regs)
{
	unsigned int i;
	int ret = 0;

	usleep_range(S5K2LA_TABLE_DELAY_US, S5K2LA_TABLE_DELAY_US + 500);

	for (i = 0; i < num_regs && !ret; i++) {
		if (regs[i].reg & S5K2LA_TABLE_DELAY)
			fsleep(regs[i].val);
		else
			cci_write(s5k2la->regmap, regs[i].reg, regs[i].val, &ret);
	}

	return ret;
}

/*
 * Stock polls the frame counter after stream on until it leaves 0xff and after stream off
 * until it is 0xff again (sensor_cis_wait_streamon(), [is-cis.c]:730-840, and
 * sensor_cis_wait_streamoff(), [is-cis.c]:594-679).
 */
static int s5k2la_wait_frame_count(struct s5k2la *s5k2la, bool streaming)
{
	unsigned int i;
	u64 count;
	int ret = 0;

	for (i = 0; i < S5K2LA_FRAME_COUNT_TRIES; i++) {
		ret = cci_read(s5k2la->regmap, S5K2LA_REG_FRAME_COUNT, &count,
			       NULL);
		if (!ret) {
			bool running = count != S5K2LA_FRAME_COUNT_STANDBY;

			if (running == streaming)
				return 0;
		}

		usleep_range(S5K2LA_FRAME_COUNT_WAIT_US,
			     S5K2LA_FRAME_COUNT_WAIT_US + 500);
	}

	return ret ? ret : -ETIMEDOUT;
}

static int s5k2la_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5k2la *s5k2la = to_s5k2la(sd);
	const struct s5k2la_mode *mode;
	int ret;

	mode = s5k2la_find_mode(v4l2_subdev_state_get_format(state, 0));

	ret = pm_runtime_resume_and_get(s5k2la->dev);
	if (ret < 0)
		return ret;

	if (s5k2la->need_global) {
		ret = s5k2la_identify(s5k2la);
		if (ret)
			goto err_rpm_put;

		/* sensor_2la_cis_set_global_setting(), [2la.c]:487-488 */
		ret = s5k2la_write_table(s5k2la, s5k2la_init_regs,
					 ARRAY_SIZE(s5k2la_init_regs));
		if (!ret)
			ret = s5k2la_write_table(s5k2la, s5k2la_global_regs,
						 ARRAY_SIZE(s5k2la_global_regs));
		if (ret) {
			dev_err(s5k2la->dev, "failed to write the global tables: %d\n",
				ret);
			goto err_rpm_put;
		}

		s5k2la->need_global = false;
	}

	/* sensor_2la_cis_mode_change(), [2la.c]:451-462 */
	ret = s5k2la_write_table(s5k2la, mode->regs, mode->num_regs);
	if (ret) {
		dev_err(s5k2la->dev, "failed to write the %ux%u table: %d\n",
			mode->width, mode->height, ret);
		goto err_rpm_put;
	}

	ret = cci_write(s5k2la->regmap, S5K2LA_REG_EMB_HEADER, 0x00, NULL);
	if (ret)
		goto err_rpm_put;

	ret = __v4l2_ctrl_handler_setup(s5k2la->sd.ctrl_handler);
	if (ret)
		goto err_rpm_put;

	ret = cci_write(s5k2la->regmap, S5K2LA_REG_MODE_SELECT,
			S5K2LA_MODE_STREAMING, NULL);
	if (ret)
		goto err_rpm_put;

	/* as stock: no frame started, stream off again and fail */
	ret = s5k2la_wait_frame_count(s5k2la, true);
	if (ret) {
		dev_err(s5k2la->dev, "the sensor did not start streaming: %d\n",
			ret);
		cci_write(s5k2la->regmap, S5K2LA_REG_MODE_SELECT,
			  S5K2LA_MODE_STANDBY, NULL);
		s5k2la_wait_frame_count(s5k2la, false);
		goto err_rpm_put;
	}

	usleep_range(S5K2LA_STREAM_ON_WAIT_US, S5K2LA_STREAM_ON_WAIT_US + 100);

	return 0;

err_rpm_put:
	pm_runtime_put_autosuspend(s5k2la->dev);
	return ret;
}

/* sensor_2la_cis_stream_off() ([2la.c]:826-829, its log read of the frame count left out) */
static int s5k2la_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5k2la *s5k2la = to_s5k2la(sd);
	int ret;

	ret = cci_write(s5k2la->regmap, S5K2LA_REG_MODE_SELECT,
			S5K2LA_MODE_STANDBY, NULL);
	if (ret)
		dev_err(s5k2la->dev, "failed to stop streaming: %d\n", ret);
	else if (s5k2la_wait_frame_count(s5k2la, false))
		dev_warn(s5k2la->dev, "the frame counter is still running\n");

	pm_runtime_put_autosuspend(s5k2la->dev);

	return ret;
}

/* -----------------------------------------------------------------------------
 * Pad operations
 */

static void s5k2la_fill_format(const struct s5k2la_mode *mode,
			       struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = S5K2LA_MBUS_CODE;
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5k2la_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = S5K2LA_MBUS_CODE;

	return 0;
}

static int s5k2la_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->code != S5K2LA_MBUS_CODE ||
	    fse->index >= ARRAY_SIZE(s5k2la_modes))
		return -EINVAL;

	fse->min_width = s5k2la_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = s5k2la_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int s5k2la_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct s5k2la *s5k2la = to_s5k2la(sd);
	const struct s5k2la_mode *mode;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	mode = s5k2la_find_mode(&fmt->format);
	s5k2la_fill_format(mode, &fmt->format);

	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE)
		return s5k2la_update_controls(s5k2la, mode);

	return 0;
}

static int s5k2la_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;

	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = S5K2LA_NATIVE_WIDTH;
		sel->r.height = S5K2LA_NATIVE_HEIGHT;
		return 0;

	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = S5K2LA_ACTIVE_LEFT;
		sel->r.top = S5K2LA_ACTIVE_TOP;
		sel->r.width = S5K2LA_ACTIVE_WIDTH;
		sel->r.height = S5K2LA_ACTIVE_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

/* The image on virtual channel 0; stock's PDAF stream (VC 1) is not offered */
static int s5k2la_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
				 struct v4l2_mbus_frame_desc *fd)
{
	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
	fd->num_entries = 1;
	fd->entry[0].stream = 0;
	fd->entry[0].pixelcode = S5K2LA_MBUS_CODE;
	fd->entry[0].bus.csi2.vc = 0;
	fd->entry[0].bus.csi2.dt = MIPI_CSI2_DT_RAW10;

	return 0;
}

static int s5k2la_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.code = S5K2LA_MBUS_CODE,
			.width = s5k2la_modes[0].width,
			.height = s5k2la_modes[0].height,
		},
	};

	return s5k2la_set_pad_format(sd, state, &fmt);
}

/*
 * The receiver's question (include/media/exynos2200-csis.h): stock's dtsi mode of the current
 * format, all four of its vc entries. Every 2LA mode has the same channels but for the PDAF
 * size: interleave CSI_MODE_VC_ONLY; vc1 "in" VC 2 HW_FORMAT_UNKNOWN; vc2 "in" VC 1
 * HW_FORMAT_RAW10_POTF (RAW10 0x2b with POTF_EN, [isdt]:155-156, 181, 184), "out" VC_NOTHING;
 * vc3 "in" VC 3 HW_FORMAT_UNKNOWN ([dtsi]:97-101, 113-117, 129-133, 153-157, 170-174). No
 * mode has a VC_TAILPDAF, VC_EMBEDDED or VC_FRO output.
 */
static long s5k2la_command(struct v4l2_subdev *sd, unsigned int cmd, void *arg)
{
	struct exynos2200_csis_link_cfg *cfg = arg;
	const struct s5k2la_mode *mode;
	struct v4l2_subdev_state *state;

	if (cmd != EXYNOS2200_CSIS_LINK_CFG)
		return -ENOIOCTLCMD;

	state = v4l2_subdev_lock_and_get_active_state(sd);
	mode = s5k2la_find_mode(v4l2_subdev_state_get_format(state, 0));
	v4l2_subdev_unlock_state(state);

	memset(cfg, 0, sizeof(*cfg));
	cfg->fps = mode->fps;
	cfg->interleave = EXYNOS2200_CSIS_MODE_VC_ONLY;
	cfg->lrte = mode->lrte;
	cfg->n_side = 3;

	/* vc1: no input, VC 2 */
	cfg->side[0].isp_ch = 1;
	cfg->side[0].vc = 2;

	/* vc2: the PDAF stream, VC 1 RAW10, configured only */
	cfg->side[1].isp_ch = 2;
	cfg->side[1].vc = 1;
	cfg->side[1].dt = MIPI_CSI2_DT_RAW10;
	cfg->side[1].parallel = S5K2LA_POTF_PARALLEL;
	cfg->side[1].width = mode->pd_width;
	cfg->side[1].height = mode->pd_height;

	/* vc3: no input, VC 3 */
	cfg->side[2].isp_ch = 3;
	cfg->side[2].vc = 3;

	return 0;
}

static const struct v4l2_subdev_core_ops s5k2la_core_ops = {
	.command = s5k2la_command,
};

static const struct v4l2_subdev_video_ops s5k2la_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k2la_pad_ops = {
	.enum_mbus_code = s5k2la_enum_mbus_code,
	.enum_frame_size = s5k2la_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k2la_set_pad_format,
	.get_selection = s5k2la_get_selection,
	.get_frame_desc = s5k2la_get_frame_desc,
	.enable_streams = s5k2la_enable_streams,
	.disable_streams = s5k2la_disable_streams,
};

static const struct v4l2_subdev_ops s5k2la_subdev_ops = {
	.core = &s5k2la_core_ops,
	.video = &s5k2la_video_ops,
	.pad = &s5k2la_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k2la_internal_ops = {
	.init_state = s5k2la_init_state,
};

/* -----------------------------------------------------------------------------
 * Power management
 */

/* the first @enabled supplies in power-on order are on: switch them off in stock's order */
static void s5k2la_supplies_off(struct s5k2la *s5k2la, unsigned int enabled)
{
	while (enabled--)
		regulator_disable(s5k2la->supplies[enabled].consumer);
}

static int s5k2la_supply_on(struct s5k2la *s5k2la, unsigned int supply)
{
	int ret;

	ret = regulator_enable(s5k2la->supplies[supply].consumer);
	if (ret) {
		dev_err(s5k2la->dev, "failed to enable %s: %d\n",
			s5k2la->supplies[supply].supply, ret);
		s5k2la_supplies_off(s5k2la, supply);
	}

	return ret;
}

/* scenario_normal_on, [pseq]:130-139 */
static int s5k2la_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k2la *s5k2la = to_s5k2la(sd);
	int ret;

	/* S2MPB02_BUCK2 (:131), then sen_rst low (:132), no delays */
	ret = s5k2la_supply_on(s5k2la, S5K2LA_SUPPLY_BUCK);
	if (ret)
		return ret;
	gpiod_set_value_cansleep(s5k2la->reset_gpio, 1);

	/* VDDA_2.8V_WIDESUB, VDDD_1.05V_WIDESUB, VDDIO_1.8V_SUB (:133-135), no delays */
	ret = s5k2la_supply_on(s5k2la, S5K2LA_SUPPLY_ANA);
	if (!ret)
		ret = s5k2la_supply_on(s5k2la, S5K2LA_SUPPLY_DIG);
	if (!ret)
		ret = s5k2la_supply_on(s5k2la, S5K2LA_SUPPLY_IF);
	if (ret)
		return ret;

	/* on_i2c (:136): the bus's own pins; its 1 ms stays */
	usleep_range(S5K2LA_ON_I2C_DELAY_US, S5K2LA_ON_I2C_DELAY_US + 100);

	/* sen_rst high, then 2.24 ms (:137) */
	gpiod_set_value_cansleep(s5k2la->reset_gpio, 0);
	usleep_range(S5K2LA_RESET_ON_DELAY_US, S5K2LA_RESET_ON_DELAY_US + 100);

	/* "pin" act 2 (:138): pinctrl-2, sensor-mclk1-fn ([dt]:758) */
	ret = pinctrl_pm_select_default_state(dev);
	if (ret) {
		dev_err(dev, "failed to set the default pins: %d\n", ret);
		goto err_reset;
	}

	/* MCLK, then 2.5 ms (:139) */
	ret = clk_prepare_enable(s5k2la->mclk);
	if (ret) {
		dev_err(dev, "failed to enable the clock: %d\n", ret);
		goto err_reset;
	}
	usleep_range(S5K2LA_MCLK_ON_DELAY_US, S5K2LA_MCLK_ON_DELAY_US + 100);

	s5k2la->need_global = true;
	s5k2la->cur_pattern = 0;

	return 0;

err_reset:
	gpiod_set_value_cansleep(s5k2la->reset_gpio, 1);
	s5k2la_supplies_off(s5k2la, S5K2LA_NUM_SUPPLIES);
	return ret;
}

/* scenario_normal_off, [pseq]:121-129 */
static int s5k2la_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k2la *s5k2la = to_s5k2la(sd);

	/* sen_rst low, then 1 ms (:122) */
	gpiod_set_value_cansleep(s5k2la->reset_gpio, 1);
	usleep_range(S5K2LA_RESET_OFF_DELAY_US, S5K2LA_RESET_OFF_DELAY_US + 100);

	/* off_i2c (:123): the bus's own pins. MCLK (:124), no delay */
	clk_disable_unprepare(s5k2la->mclk);

	/*
	 * "pin" (:125) is PIN_OUTPUT without a GPIO, nothing in stock: the MCLK pin keeps its
	 * function. VDDIO_1.8V_SUB, VDDD_1.05V_WIDESUB, VDDA_2.8V_WIDESUB, S2MPB02_BUCK2
	 * (:126-129), no delays.
	 */
	s5k2la_supplies_off(s5k2la, S5K2LA_NUM_SUPPLIES);

	return 0;
}

/* -----------------------------------------------------------------------------
 * Probe and remove
 */

static int s5k2la_check_hwcfg(struct s5k2la *s5k2la)
{
	struct v4l2_fwnode_endpoint ep_cfg = {
		.bus_type = V4L2_MBUS_CSI2_CPHY,
	};
	struct fwnode_handle *endpoint;
	unsigned long link_freq_bitmap;
	int ret;

	endpoint = fwnode_graph_get_next_endpoint(dev_fwnode(s5k2la->dev), NULL);
	if (!endpoint)
		return dev_err_probe(s5k2la->dev, -EINVAL,
				     "endpoint node not found\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &ep_cfg);
	fwnode_handle_put(endpoint);
	if (ret)
		return dev_err_probe(s5k2la->dev, ret,
				     "failed to parse the C-PHY endpoint\n");

	if (ep_cfg.bus.mipi_csi2.num_data_lanes != S5K2LA_NUM_LANES) {
		ret = dev_err_probe(s5k2la->dev, -EINVAL,
				    "%u trios: the tables are for %u\n",
				    ep_cfg.bus.mipi_csi2.num_data_lanes,
				    S5K2LA_NUM_LANES);
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(s5k2la->dev, ep_cfg.link_frequencies,
				       ep_cfg.nr_of_link_frequencies,
				       s5k2la_link_freq_menu,
				       ARRAY_SIZE(s5k2la_link_freq_menu),
				       &link_freq_bitmap);
	if (ret)
		goto out;

	/* every mode is offered, so every rate the modes use must be allowed */
	if (link_freq_bitmap != GENMASK(ARRAY_SIZE(s5k2la_link_freq_menu) - 1, 0))
		ret = dev_err_probe(s5k2la->dev, -EINVAL,
				    "link-frequencies must list %lld and %lld\n",
				    S5K2LA_LINK_FREQ_1446, S5K2LA_LINK_FREQ_2329);

out:
	v4l2_fwnode_endpoint_free(&ep_cfg);
	return ret;
}

static int s5k2la_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5k2la *s5k2la;
	unsigned long rate;
	unsigned int i;
	int ret;

	s5k2la = devm_kzalloc(dev, sizeof(*s5k2la), GFP_KERNEL);
	if (!s5k2la)
		return -ENOMEM;

	s5k2la->dev = dev;

	v4l2_i2c_subdev_init(&s5k2la->sd, client, &s5k2la_subdev_ops);
	s5k2la->sd.internal_ops = &s5k2la_internal_ops;

	ret = s5k2la_check_hwcfg(s5k2la);
	if (ret)
		return ret;

	s5k2la->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5k2la->regmap))
		return dev_err_probe(dev, PTR_ERR(s5k2la->regmap),
				     "failed to initialize CCI\n");

	s5k2la->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(s5k2la->mclk))
		return dev_err_probe(dev, PTR_ERR(s5k2la->mclk),
				     "failed to get the clock\n");

	rate = clk_get_rate(s5k2la->mclk);
	if (rate != S5K2LA_MCLK_RATE)
		return dev_err_probe(dev, -EINVAL,
				     "clock at %lu Hz, the tables are for %u Hz\n",
				     rate, S5K2LA_MCLK_RATE);

	for (i = 0; i < S5K2LA_NUM_SUPPLIES; i++)
		s5k2la->supplies[i].supply = s5k2la_supply_names[i];

	ret = devm_regulator_bulk_get(dev, S5K2LA_NUM_SUPPLIES,
				      s5k2la->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the supplies\n");

	/*
	 * held in reset (low), as stock's parser sets every GPIO of a power table when its
	 * camera driver probes (drivers/media/platform/exynos/camera/is-dt.c:1355)
	 */
	s5k2la->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(s5k2la->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(s5k2la->reset_gpio),
				     "failed to get the reset GPIO\n");

	ret = s5k2la_power_on(dev);
	if (ret)
		return ret;

	ret = s5k2la_identify(s5k2la);
	if (ret)
		goto err_power_off;

	ret = s5k2la_init_controls(s5k2la);
	if (ret)
		goto err_power_off;

	s5k2la->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5k2la->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5k2la->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s5k2la->sd.entity, 1, &s5k2la->pad);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init the entity pads\n");
		goto err_free_ctrls;
	}

	s5k2la->sd.state_lock = s5k2la->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&s5k2la->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init the subdev\n");
		goto err_entity_cleanup;
	}

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&s5k2la->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register the subdev\n");
		goto err_pm_disable;
	}

	/* power off now; later on, stay powered for 1 s after streaming */
	pm_runtime_idle(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	return 0;

err_pm_disable:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&s5k2la->sd);
err_entity_cleanup:
	media_entity_cleanup(&s5k2la->sd.entity);
err_free_ctrls:
	v4l2_ctrl_handler_free(&s5k2la->ctrls);
err_power_off:
	s5k2la_power_off(dev);
	return ret;
}

static void s5k2la_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k2la *s5k2la = to_s5k2la(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s5k2la->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev)) {
		s5k2la_power_off(&client->dev);
		pm_runtime_set_suspended(&client->dev);
	}
	pm_runtime_dont_use_autosuspend(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(s5k2la_pm_ops, s5k2la_power_off,
				 s5k2la_power_on, NULL);

static const struct of_device_id s5k2la_of_match[] = {
	{ .compatible = "samsung,s5k2la" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5k2la_of_match);

static struct i2c_driver s5k2la_i2c_driver = {
	.driver = {
		.name = "s5k2la",
		.of_match_table = s5k2la_of_match,
		.pm = pm_ptr(&s5k2la_pm_ops),
	},
	.probe = s5k2la_probe,
	.remove = s5k2la_remove,
};
module_i2c_driver(s5k2la_i2c_driver);

MODULE_DESCRIPTION("Samsung S5K2LA camera sensor driver");
MODULE_LICENSE("GPL");
