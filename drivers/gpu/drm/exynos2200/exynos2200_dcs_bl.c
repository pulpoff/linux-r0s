// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 2200 panel brightness over the DSI link S-Boot left running.
 *
 * On the Galaxy S22 (r0s) S-Boot leaves DSIM0 and DECON0 driving the
 * S6E3FAC panel (command mode, DSC) and simpledrm scans out of its
 * framebuffer. Nothing here re-initialises that link: no clocks, PLLs,
 * power domains, DSIM enable or reset bits, and no DECON register is
 * written. The driver only queues DCS packets in DSIM0's SFR command FIFOs
 * (packet header and payload), which the link sends between frames, and
 * exposes the panel's DCS 51h brightness as a backlight.
 *
 * The backlight is "raw" and sits under the simpledrm connector: simpledrm's
 * connector is of type Unknown, which mutter does not count as built in, and
 * for such an output mutter only takes a raw backlight whose nearest
 * drm_connector ancestor is named "...-<output name>". mutter names DRM
 * connector type 0 "None" ("None-1") where the kernel says "Unknown"
 * ("card0-Unknown-1"), so the backlight hangs under a small drm-class device
 * of its own, "<name>-None-1" with devtype drm_connector, made a child of the
 * real connector. It has no device node and no attributes, and its name does
 * not start with "card", so udev's seat/uaccess rules and tools that walk
 * /sys/class/drm/card* do not see it.
 *
 * Every FIFO wait is bounded. A timeout fails that write and logs the link
 * state; later writes do not queue anything until the FIFOs are seen empty
 * again, and after max_timeouts the command path stays off until reload.
 *
 * As a module it creates its own platform device from dsim_base (no DT node
 * needed, so a test is insmod and rmmod); built in, it binds to a
 * "samsung,exynos2200-dsim-dcs-backlight" node that has no phandles, so
 * fw_devlink gives it no suppliers and simple-framebuffer none either.
 *
 * Register layout from Samsung's s5e9925 DSIM CAL (regs-dsim.h, GPL); the
 * r0s reads DSIM VERSION 02090000 (the CAL's EVT0 is 02080000, and its only
 * version branch, >= 02050000, is for video mode). PLL lock is the D-PHY's
 * PLL_STAT0, as in the CAL's dsim_reg_is_pll_stable().
 * the S6E3FAC sequence and brightness table from Samsung's
 * s6e3fac_rainbow_r0_panel.h and _panel_dimming.h (GPL).
 */

#include <linux/backlight.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <drm/drm_sysfs.h>
#include <video/mipi_display.h>

#define DRV_NAME		"exynos2200-dcs-bl"
#define DCSBL_COMPATIBLE	"samsung,exynos2200-dsim-dcs-backlight"

/* DSIM SFRs (s5e9925 regs-dsim.h) */
#define DSIM_VERSION		0x000
#define DSIM_LINK_STATUS0	0x008
#define DSIM_LINK_STATUS1	0x00c
#define DSIM_LINK_STATUS2	0x010
#define DSIM_LINK_STATUS3	0x014	/* logged only: not PLL lock on 0209 (reads a0) */
#define DSIM_MIPI_STATUS	0x018
#define DSIM_DPHY_STATUS	0x01c
#define  DSIM_DPHY_STATUS_ULPS_CLK		BIT(9)
#define  DSIM_DPHY_STATUS_ULPS_DATA		GENMASK(7, 4)
#define  DSIM_DPHY_STATUS_STOP_CLK		BIT(8)
#define  DSIM_DPHY_STATUS_STOP_DATA		GENMASK(3, 0)
#define DSIM_CLK_CTRL		0x020
#define  DSIM_CLK_CTRL_CLOCK_SEL		BIT(26)	/* 1: word clock (PLL) */
#define DSIM_TIMEOUT		0x028
#define DSIM_ESCMODE		0x02c
#define  DSIM_ESCMODE_FORCE_STOP_STATE		BIT(20)
#define  DSIM_ESCMODE_CMD_LPDT			BIT(7)
#define  DSIM_ESCMODE_TX_ULPS_DATA		BIT(3)
#define  DSIM_ESCMODE_TX_ULPS_CLK		BIT(1)
#define DSIM_RESOL		0x03c
#define DSIM_CONFIG		0x04c
#define  DSIM_CONFIG_PLL_SLEEP			BIT(29)
#define  DSIM_CONFIG_VIDEO_MODE			BIT(18)
#define  DSIM_CONFIG_LANES_EN			GENMASK(4, 0)
#define DSIM_INTSRC		0x050	/* write 1 to clear */
#define  DSIM_INTSRC_FRAME_DONE			BIT(24)
#define  DSIM_INTSRC_ABNORMAL_CMD_ST		BIT(22)
#define  DSIM_INTSRC_BTA_TOUT			BIT(20)
#define  DSIM_INTSRC_LPRX_TOUT			BIT(21)
#define  DSIM_INTSRC_RX_DATA_DONE		BIT(18)
#define DSIM_INTMSK		0x054
#define DSIM_PKTHDR		0x058	/* write: pushes the header FIFO */
#define  DSIM_PKTHDR_BTA			BIT(24)
#define DSIM_PAYLOAD		0x05c	/* write: pushes the payload FIFO */
#define DSIM_RXFIFO		0x060	/* read: pops the RX FIFO */
#define DSIM_SFR_CTRL		0x064
#define DSIM_FIFOCTRL		0x068
#define  DSIM_FIFOCTRL_NUM_PH(v)		(((v) >> 16) & 0x3f)
#define  DSIM_FIFOCTRL_EMPTY_RX			BIT(12)
#define  DSIM_FIFOCTRL_FULL_PH			BIT(11)
#define  DSIM_FIFOCTRL_EMPTY_PH			BIT(10)
#define  DSIM_FIFOCTRL_FULL_PL			BIT(9)
#define  DSIM_FIFOCTRL_EMPTY_PL			BIT(8)
#define DSIM_CPRS_CTRL		0x074
#define DSIM_SLICE01		0x078
#define DSIM_CMD_CONFIG		0x080
#define  DSIM_CMD_CONFIG_PKT_GO_RDY		BIT(17)
#define  DSIM_CMD_CONFIG_PKT_GO_EN		BIT(16)
#define DSIM_CMD_TE_CTRL0	0x084
#define DSIM_CMD_TE_CTRL1	0x088
#define DSIM_CMD_STATUS		0x08c
#define DSIM_TRANS_MODE		0x400	/* bit 0: command access, 1 = DSIMFC DMA */
#define  DSIM_TRANS_MODE_CMD_DMA		BIT(0)
#define DSIM_MAP_SIZE		0x1000

/* D-PHY (the stock DT's "dphy" range), read only (s5e9925 regs-dsim.h) */
#define DPHY_PLL_STAT0		0x040
#define  DPHY_PLL_STAT0_LOCK			BIT(0)
#define DPHY_MAP_SIZE		0x100

/* DECON0, read only (s5e9925 regs-decon.h) */
#define DECON_TRIG_CON		0x030
#define  DECON_TRIG_CON_HW_TRIG_EN		BIT(0)
#define  DECON_TRIG_CON_HW_TRIG_MASK		BIT(4)
#define DECON_PLL_SLEEP_CON	0x310
#define DECON_MAP_SIZE		0x1000

#define DCSBL_PH_THRESHOLD	32	/* header FIFO depth (s5e9925 CAL) */
#define DCSBL_POLL_US		50
#define DCSBL_RX_TIMEOUT_US	100000	/* Samsung's MIPI_RD_TIMEOUT */
#define DCSBL_RX_MAX_WORDS	16

/*
 * S6E3FAC on the r0s: DCS 51h (WRDISBV) per platform level 0..255, the normal
 * range only (2..500 nits, light linear in the code; 0x800..0xfff is HBM and
 * is never sent). Samsung's rainbow_r0_brt_table, first 256 rows.
 */
static const u16 s6e3fac_r0_dbv[256] = {
	0x008, 0x00a, 0x00c, 0x00e, 0x011, 0x014, 0x018, 0x01b,	/*   0 */
	0x01f, 0x022, 0x026, 0x02a, 0x02e, 0x033, 0x037, 0x03b,	/*   8 */
	0x040, 0x044, 0x049, 0x04e, 0x053, 0x057, 0x05c, 0x061,	/*  16 */
	0x066, 0x06c, 0x071, 0x076, 0x07b, 0x081, 0x086, 0x08c,	/*  24 */
	0x091, 0x097, 0x09d, 0x0a2, 0x0a8, 0x0ae, 0x0b4, 0x0ba,	/*  32 */
	0x0bf, 0x0c5, 0x0cb, 0x0d2, 0x0d8, 0x0de, 0x0e4, 0x0ea,	/*  40 */
	0x0f1, 0x0f7, 0x0fd, 0x104, 0x10a, 0x111, 0x117, 0x11e,	/*  48 */
	0x124, 0x12b, 0x131, 0x138, 0x13f, 0x146, 0x14c, 0x153,	/*  56 */
	0x15a, 0x161, 0x168, 0x16f, 0x176, 0x17d, 0x184, 0x18b,	/*  64 */
	0x192, 0x199, 0x1a0, 0x1a7, 0x1af, 0x1b6, 0x1bd, 0x1c4,	/*  72 */
	0x1cc, 0x1d3, 0x1db, 0x1e2, 0x1e9, 0x1f1, 0x1f8, 0x200,	/*  80 */
	0x207, 0x20f, 0x217, 0x21e, 0x226, 0x22d, 0x235, 0x23d,	/*  88 */
	0x245, 0x24c, 0x254, 0x25c, 0x264, 0x26c, 0x274, 0x27b,	/*  96 */
	0x283, 0x28b, 0x293, 0x29b, 0x2a3, 0x2ab, 0x2b3, 0x2bc,	/* 104 */
	0x2c4, 0x2cc, 0x2d4, 0x2dc, 0x2e4, 0x2ed, 0x2f5, 0x2fd,	/* 112 */
	0x305, 0x30e, 0x316, 0x31e, 0x327, 0x32f, 0x337, 0x340,	/* 120 */
	0x348, 0x351, 0x359, 0x362, 0x36a, 0x373, 0x37b, 0x384,	/* 128 */
	0x38d, 0x395, 0x39e, 0x3a6, 0x3af, 0x3b8, 0x3c1, 0x3c9,	/* 136 */
	0x3d2, 0x3db, 0x3e4, 0x3ec, 0x3f5, 0x3fe, 0x407, 0x410,	/* 144 */
	0x419, 0x422, 0x42b, 0x433, 0x43c, 0x445, 0x44e, 0x457,	/* 152 */
	0x460, 0x469, 0x473, 0x47c, 0x485, 0x48e, 0x497, 0x4a0,	/* 160 */
	0x4a9, 0x4b2, 0x4bc, 0x4c5, 0x4ce, 0x4d7, 0x4e1, 0x4ea,	/* 168 */
	0x4f3, 0x4fc, 0x506, 0x50f, 0x518, 0x522, 0x52b, 0x535,	/* 176 */
	0x53e, 0x548, 0x551, 0x55a, 0x564, 0x56d, 0x577, 0x580,	/* 184 */
	0x58a, 0x594, 0x59d, 0x5a7, 0x5b0, 0x5ba, 0x5c4, 0x5cd,	/* 192 */
	0x5d7, 0x5e0, 0x5ea, 0x5f4, 0x5fe, 0x607, 0x611, 0x61b,	/* 200 */
	0x625, 0x62e, 0x638, 0x642, 0x64c, 0x656, 0x660, 0x669,	/* 208 */
	0x673, 0x67d, 0x687, 0x691, 0x69b, 0x6a5, 0x6af, 0x6b9,	/* 216 */
	0x6c3, 0x6cd, 0x6d7, 0x6e1, 0x6eb, 0x6f5, 0x6ff, 0x709,	/* 224 */
	0x713, 0x71d, 0x727, 0x732, 0x73c, 0x746, 0x750, 0x75a,	/* 232 */
	0x764, 0x76f, 0x779, 0x783, 0x78d, 0x798, 0x7a2, 0x7ac,	/* 240 */
	0x7b7, 0x7c1, 0x7cb, 0x7d6, 0x7e0, 0x7ea, 0x7f5, 0x7ff,	/* 248 */
};

/* rainbow_r0_set_bl_cmdtbl, normal range at 60HS (Samsung's S6E3FAC r0) */
static const u8 s6e3fac_key1_on[] = { 0x9f, 0xa5, 0xa5 };
static const u8 s6e3fac_key2_on[] = { 0xf0, 0x5a, 0x5a };
static const u8 s6e3fac_gamma_update[] = { 0xf7, 0x0f };
static const u8 s6e3fac_key2_off[] = { 0xf0, 0xa5, 0xa5 };
static const u8 s6e3fac_key1_off[] = { 0x9f, 0x5a, 0x5a };

#define DCSBL_MAX_LEVEL		((int)ARRAY_SIZE(s6e3fac_r0_dbv) - 1)
#define DCSBL_REPORTED_LEVEL	128	/* sysfs before the first write: S-Boot's is unknown */

#ifdef MODULE
static unsigned long dsim_base = 0x19eb0000;
#else
static unsigned long dsim_base;	/* built in: the DT node only */
#endif
module_param(dsim_base, ulong, 0444);
MODULE_PARM_DESC(dsim_base, "DSIM0 SFR base for a device of the module's own (0: DT node only)");

static unsigned long decon_base = 0x19f00000;
module_param(decon_base, ulong, 0444);
MODULE_PARM_DESC(decon_base, "DECON0 base, only read for the state dump, never written (0: not mapped)");

static unsigned long dphy_base = 0x19ee0100;
module_param(dphy_base, ulong, 0444);
MODULE_PARM_DESC(dphy_base, "D-PHY base, only read for the PLL lock, never written (0: not mapped)");

static char *fb_path = "/chosen/framebuffer";
module_param(fb_path, charp, 0444);
MODULE_PARM_DESC(fb_path, "DT path of the simple-framebuffer whose connector gets the backlight");

static char *connector = "Unknown-1";
module_param(connector, charp, 0444);
MODULE_PARM_DESC(connector, "simpledrm connector name (card0-<connector>)");

static char *mutter_connector = "None-1";
module_param(mutter_connector, charp, 0444);
MODULE_PARM_DESC(mutter_connector, "mutter's name for the simpledrm output; the backlight goes under a drm_connector-typed <name>-<this> (empty: directly under the connector)");

static char *bl_name = "s6e3fac";
module_param_named(name, bl_name, charp, 0444);
MODULE_PARM_DESC(name, "backlight name in /sys/class/backlight");

static bool force;
module_param(force, bool, 0444);
MODULE_PARM_DESC(force, "register even if the link state check fails (a dead DSIM never)");

static bool dump_only;
module_param(dump_only, bool, 0444);
MODULE_PARM_DESC(dump_only, "only log the DSIM state and the checks, register nothing");

static bool verify;
module_param(verify, bool, 0644);
MODULE_PARM_DESC(verify, "read the panel back (0Ah power mode, 52h brightness) at load and after each level");

static bool verbose;
module_param(verbose, bool, 0644);
MODULE_PARM_DESC(verbose, "log every level sent");

static unsigned int fifo_timeout_ms = 50;
module_param(fifo_timeout_ms, uint, 0644);
MODULE_PARM_DESC(fifo_timeout_ms, "per FIFO wait, 1..1000 ms (Samsung's MIPI_WR_TIMEOUT is 50)");

static unsigned int max_timeouts = 3;
module_param(max_timeouts, uint, 0444);
MODULE_PARM_DESC(max_timeouts, "FIFO timeouts before the command path is shut off until reload");

static int wrctrld = 0x20;
module_param(wrctrld, int, 0444);
MODULE_PARM_DESC(wrctrld, "DCS 53h value sent before 51h, 0x20 = BCTRL as stock at 60HS (-1: not sent)");

static int initial = -1;
module_param(initial, int, 0444);
MODULE_PARM_DESC(initial, "level 0..255 to send once at load (-1: send nothing until the first write)");

static bool blank_off;
module_param(blank_off, bool, 0644);
MODULE_PARM_DESC(blank_off, "blanked: DCS 28h display off after the dimmest level; unblank: 29h first");

struct dcsbl {
	struct device *dev;
	void __iomem *dsim;
	resource_size_t dsim_size;
	void __iomem *decon;		/* read only; may be NULL */
	void __iomem *dphy;		/* read only; may be NULL */
	struct mutex lock;		/* the command FIFOs and the state below */
	int level;			/* the last level the panel took; -1 unknown */
	unsigned int timeouts;
	bool stuck;			/* a FIFO wait timed out, not seen empty since */
	bool dead;			/* max_timeouts reached: nothing is queued any more */
	bool display_off;		/* 28h sent, 29h not yet */
	struct mutex reg_lock;		/* bl and conn; never taken under the backlight's locks */
	struct backlight_device *bl;
	struct device *conn;		/* the simpledrm connector (ref) */
	struct device *alias;		/* <name>-None-1 under conn, the backlight's parent */
	struct device *fbdev;		/* the simple-framebuffer device (ref) */
	struct notifier_block nb;
	bool nb_registered;
};

static const struct {
	u16 off;
	const char *name;
} dcsbl_regs[] = {
	{ DSIM_VERSION, "VERSION" },		{ DSIM_LINK_STATUS0, "LINK_ST0" },
	{ DSIM_LINK_STATUS1, "LINK_ST1" },	{ DSIM_LINK_STATUS2, "LINK_ST2" },
	{ DSIM_LINK_STATUS3, "LINK_ST3" },	{ DSIM_MIPI_STATUS, "MIPI_ST" },
	{ DSIM_DPHY_STATUS, "DPHY_ST" },	{ DSIM_CLK_CTRL, "CLK_CTRL" },
	{ DSIM_TIMEOUT, "TIMEOUT" },		{ DSIM_ESCMODE, "ESCMODE" },
	{ DSIM_RESOL, "RESOL" },		{ DSIM_CONFIG, "CONFIG" },
	{ DSIM_INTSRC, "INTSRC" },		{ DSIM_INTMSK, "INTMSK" },
	{ DSIM_SFR_CTRL, "SFR_CTRL" },		{ DSIM_FIFOCTRL, "FIFOCTRL" },
	{ DSIM_CPRS_CTRL, "CPRS_CTRL" },	{ DSIM_SLICE01, "SLICE01" },
	{ DSIM_CMD_CONFIG, "CMD_CFG" },		{ DSIM_CMD_TE_CTRL0, "TE_CTRL0" },
	{ DSIM_CMD_TE_CTRL1, "TE_CTRL1" },	{ DSIM_CMD_STATUS, "CMD_ST" },
	{ DSIM_TRANS_MODE, "TRANS_MODE" },
};

static bool dcsbl_has(struct dcsbl *d, u16 off)
{
	return off + 4 <= d->dsim_size;
}

/* reads only; never the RX FIFO (a read pops it) or the write-only FIFOs */
static void dcsbl_dump(struct dcsbl *d, const char *why)
{
	char line[128];
	int i, n = 0;

	for (i = 0; i < ARRAY_SIZE(dcsbl_regs); i++) {
		if (!dcsbl_has(d, dcsbl_regs[i].off))
			continue;
		n += scnprintf(line + n, sizeof(line) - n, " %s=%08x", dcsbl_regs[i].name,
			       readl(d->dsim + dcsbl_regs[i].off));
		if (n > 80 || i == ARRAY_SIZE(dcsbl_regs) - 1) {
			dev_info(d->dev, "%s: dsim%s\n", why, line);
			n = 0;
		}
	}
	if (n)
		dev_info(d->dev, "%s: dsim%s\n", why, line);
	if (d->dphy)
		dev_info(d->dev, "%s: dphy PLL_STAT0=%08x (read only)\n", why,
			 readl(d->dphy + DPHY_PLL_STAT0));
	if (d->decon)
		dev_info(d->dev, "%s: decon TRIG_CON=%08x PLL_SLEEP_CON=%08x (read only)\n", why,
			 readl(d->decon + DECON_TRIG_CON), readl(d->decon + DECON_PLL_SLEEP_CON));
}

/*
 * Whether S-Boot's link takes SFR command packets as it is: the word clock
 * from a locked D-PHY PLL, lanes up and out of ULPS, command access by SFR
 * (TRANS_MODE 0, not DSIMFC DMA) and the command FIFOs empty. Nothing is
 * changed to make it so.
 */
static int dcsbl_check(struct dcsbl *d)
{
	u32 ver = readl(d->dsim + DSIM_VERSION);
	u32 clk = readl(d->dsim + DSIM_CLK_CTRL);
	u32 dphy = readl(d->dsim + DSIM_DPHY_STATUS);
	u32 src = readl(d->dsim + DSIM_INTSRC);
	u32 esc = readl(d->dsim + DSIM_ESCMODE);
	u32 cfg = readl(d->dsim + DSIM_CONFIG);
	u32 fifo = readl(d->dsim + DSIM_FIFOCTRL);
	u32 cmd = readl(d->dsim + DSIM_CMD_CONFIG);
	const u32 empty = DSIM_FIFOCTRL_EMPTY_PH | DSIM_FIFOCTRL_EMPTY_PL;
	int bad = 0;

	if (!ver || ver == ~0u) {
		dev_err(d->dev, "DSIM does not answer (VERSION %08x)\n", ver);
		return -ENODEV;
	}
	if (!(clk & DSIM_CLK_CTRL_CLOCK_SEL)) {
		dev_err(d->dev, "link on the OSC clock, not the PLL word clock (CLK_CTRL %08x)\n",
			clk);
		bad++;
	}
	if (d->dphy) {
		u32 pll = readl(d->dphy + DPHY_PLL_STAT0);

		if (!(pll & DPHY_PLL_STAT0_LOCK)) {
			dev_err(d->dev, "D-PHY PLL not locked (PLL_STAT0 %08x)\n", pll);
			bad++;
		}
	} else {
		dev_warn(d->dev, "D-PHY not mapped: PLL lock not checked\n");
	}
	if ((cfg & DSIM_CONFIG_LANES_EN) != DSIM_CONFIG_LANES_EN) {
		dev_err(d->dev, "not the clock and 4 data lanes enabled (CONFIG %08x)\n", cfg);
		bad++;
	}
	if (dphy & (DSIM_DPHY_STATUS_ULPS_CLK | DSIM_DPHY_STATUS_ULPS_DATA)) {
		dev_err(d->dev, "lanes in ULPS (DPHY_STATUS %08x)\n", dphy);
		bad++;
	}
	if (esc & (DSIM_ESCMODE_FORCE_STOP_STATE | DSIM_ESCMODE_TX_ULPS_DATA |
		   DSIM_ESCMODE_TX_ULPS_CLK)) {
		dev_err(d->dev, "lanes forced to stop or ULPS (ESCMODE %08x)\n", esc);
		bad++;
	}
	if (dcsbl_has(d, DSIM_TRANS_MODE) &&
	    (readl(d->dsim + DSIM_TRANS_MODE) & DSIM_TRANS_MODE_CMD_DMA)) {
		dev_err(d->dev, "command access is DSIMFC DMA: SFR packets would not go out\n");
		bad++;
	}
	if ((fifo & empty) != empty) {
		dev_err(d->dev, "stale packets in the command FIFOs (FIFOCTRL %08x, %u headers)\n",
			fifo, DSIM_FIFOCTRL_NUM_PH(fifo));
		bad++;
	}
	if (cfg & DSIM_CONFIG_PLL_SLEEP)
		dev_warn(d->dev, "DSIM PLL sleep is on: a packet may wait for the next frame\n");
	if (src & DSIM_INTSRC_ABNORMAL_CMD_ST)
		dev_info(d->dev, "abnormal command state flagged before load (CMD_STATUS %08x), left as it is\n",
			 readl(d->dsim + DSIM_CMD_STATUS));
	if (d->decon) {
		u32 trig = readl(d->decon + DECON_TRIG_CON);

		dev_info(d->dev, "DECON: hardware trigger %s%s, frames %s\n",
			 trig & DECON_TRIG_CON_HW_TRIG_EN ? "on" : "off",
			 trig & DECON_TRIG_CON_HW_TRIG_MASK ? " (masked)" : "",
			 src & DSIM_INTSRC_FRAME_DONE ? "going out" : "not seen");
	}
	dev_info(d->dev, "lanes: clock %s, data stop state %lx of f, %s\n",
		 dphy & DSIM_DPHY_STATUS_STOP_CLK ? "in stop state" : "busy",
		 FIELD_GET(DSIM_DPHY_STATUS_STOP_DATA, dphy),
		 clk & DSIM_CLK_CTRL_CLOCK_SEL ? "word clock" : "OSC clock");

	dev_info(d->dev, "link: DSIM %08x, %s mode, commands in %s, packet-go %s, TRANS_MODE %s: %s\n",
		 ver, cfg & DSIM_CONFIG_VIDEO_MODE ? "video" : "command",
		 esc & DSIM_ESCMODE_CMD_LPDT ? "LP" : "HS",
		 cmd & DSIM_CMD_CONFIG_PKT_GO_EN ? "on" : "off",
		 dcsbl_has(d, DSIM_TRANS_MODE) ? "read" : "not mapped",
		 bad ? "NOT usable as it is" : "usable as it is");
	return bad ? -EIO : 0;
}

static unsigned int dcsbl_timeout_us(void)
{
	/* 0 would make readl_poll_timeout() wait forever */
	return clamp(READ_ONCE(fifo_timeout_ms), 1U, 1000U) * USEC_PER_MSEC;
}

/* a bounded FIFOCTRL wait; a timeout marks the FIFOs stuck and is never retried here */
static int dcsbl_wait(struct dcsbl *d, u32 mask, u32 want, const char *what, u8 cmd)
{
	unsigned int us = dcsbl_timeout_us();
	u32 v;

	if (!readl_poll_timeout(d->dsim + DSIM_FIFOCTRL, v, (v & mask) == want,
				DCSBL_POLL_US, us))
		return 0;

	d->stuck = true;
	d->timeouts++;
	dev_err(d->dev, "DCS %02xh: no %s in %u ms (FIFOCTRL %08x), timeout %u of %u\n",
		cmd, what, us / 1000, v, d->timeouts, max_timeouts);
	dcsbl_dump(d, "timeout");
	if (d->timeouts >= max_timeouts) {
		d->dead = true;
		dev_err(d->dev, "command path off until the module is reloaded\n");
	}
	return -ETIMEDOUT;
}

/* nothing is queued behind a packet that did not go out */
static int dcsbl_ready(struct dcsbl *d)
{
	const u32 empty = DSIM_FIFOCTRL_EMPTY_PH | DSIM_FIFOCTRL_EMPTY_PL;
	u32 v;

	if (d->dead)
		return -EIO;
	if (!d->stuck)
		return 0;
	v = readl(d->dsim + DSIM_FIFOCTRL);
	if ((v & empty) != empty) {
		dev_err_ratelimited(d->dev, "command FIFOs still not empty (FIFOCTRL %08x): refused\n",
				    v);
		return -EBUSY;
	}
	dev_info(d->dev, "command FIFOs empty again since the timeout\n");
	d->stuck = false;
	return 0;
}

/*
 * One packet: wait for a header slot (and payload room), write the payload
 * words and then the header, release it if packet-go holds packets, and wait
 * until both FIFOs are empty, i.e. the packet is on the link.
 */
static int dcsbl_push(struct dcsbl *d, u32 hdr, const u8 *pl, size_t len, u8 cmd)
{
	u32 empty = DSIM_FIFOCTRL_EMPTY_PH | (len ? DSIM_FIFOCTRL_EMPTY_PL : 0);
	u32 cfg;
	size_t i, j;
	int ret;

	ret = dcsbl_ready(d);
	if (ret)
		return ret;
	ret = dcsbl_wait(d, DSIM_FIFOCTRL_FULL_PH, 0, "header FIFO slot", cmd);
	if (ret)
		return ret;
	if (len) {
		ret = dcsbl_wait(d, DSIM_FIFOCTRL_FULL_PL, 0, "payload FIFO room", cmd);
		if (ret)
			return ret;
		for (i = 0; i < len; i += 4) {
			u32 w = 0;

			for (j = 0; j < 4 && i + j < len; j++)
				w |= (u32)pl[i + j] << (8 * j);
			writel(w, d->dsim + DSIM_PAYLOAD);
		}
	}
	writel(hdr, d->dsim + DSIM_PKTHDR);

	cfg = readl(d->dsim + DSIM_CMD_CONFIG);
	if (cfg & DSIM_CMD_CONFIG_PKT_GO_EN)
		writel(cfg | DSIM_CMD_CONFIG_PKT_GO_RDY, d->dsim + DSIM_CMD_CONFIG);

	return dcsbl_wait(d, empty, empty, "transmission", cmd);
}

static int dcsbl_dcs_write(struct dcsbl *d, const u8 *buf, size_t len)
{
	switch (len) {
	case 1:
		return dcsbl_push(d, MIPI_DSI_DCS_SHORT_WRITE | buf[0] << 8, NULL, 0, buf[0]);
	case 2:
		return dcsbl_push(d, MIPI_DSI_DCS_SHORT_WRITE_PARAM | buf[0] << 8 | buf[1] << 16,
				  NULL, 0, buf[0]);
	case 3 ... 64:
		return dcsbl_push(d, MIPI_DSI_DCS_LONG_WRITE | len << 8, buf, len, buf[0]);
	default:
		return -EINVAL;
	}
}

/*
 * A short DCS read (1 or 2 bytes): maximum return size, the read with BTA,
 * then poll for RX data or a BTA/LP-RX timeout (no IRQ is used). Returns the
 * number of bytes read.
 */
static int dcsbl_dcs_read(struct dcsbl *d, u8 cmd, u8 *out, size_t len)
{
	ktime_t end;
	u32 fifo, src, rx;
	int i, ret;

	if (len < 1 || len > 2)
		return -EINVAL;

	for (i = 0; i < DCSBL_RX_MAX_WORDS &&
	     !(readl(d->dsim + DSIM_FIFOCTRL) & DSIM_FIFOCTRL_EMPTY_RX); i++)
		readl(d->dsim + DSIM_RXFIFO);
	if (!(readl(d->dsim + DSIM_FIFOCTRL) & DSIM_FIFOCTRL_EMPTY_RX))
		return -EBUSY;
	writel(DSIM_INTSRC_RX_DATA_DONE | DSIM_INTSRC_BTA_TOUT | DSIM_INTSRC_LPRX_TOUT,
	       d->dsim + DSIM_INTSRC);

	ret = dcsbl_push(d, MIPI_DSI_SET_MAXIMUM_RETURN_PACKET_SIZE | len << 8, NULL, 0, cmd);
	if (!ret)
		ret = dcsbl_push(d, MIPI_DSI_DCS_READ | cmd << 8 | DSIM_PKTHDR_BTA, NULL, 0, cmd);
	if (ret)
		return ret;

	end = ktime_add_us(ktime_get(), DCSBL_RX_TIMEOUT_US);
	for (;;) {
		fifo = readl(d->dsim + DSIM_FIFOCTRL);
		src = readl(d->dsim + DSIM_INTSRC);
		if (!(fifo & DSIM_FIFOCTRL_EMPTY_RX) ||
		    (src & (DSIM_INTSRC_BTA_TOUT | DSIM_INTSRC_LPRX_TOUT)))
			break;
		if (ktime_after(ktime_get(), end)) {
			dev_err(d->dev, "read %02xh: no answer in %u ms (INTSRC %08x)\n",
				cmd, DCSBL_RX_TIMEOUT_US / 1000, src);
			return -ETIMEDOUT;
		}
		usleep_range(50, 100);
	}
	if (fifo & DSIM_FIFOCTRL_EMPTY_RX) {
		writel(src & (DSIM_INTSRC_BTA_TOUT | DSIM_INTSRC_LPRX_TOUT), d->dsim + DSIM_INTSRC);
		dev_err(d->dev, "read %02xh: %s timeout (INTSRC %08x)\n", cmd,
			src & DSIM_INTSRC_BTA_TOUT ? "BTA" : "LP-RX", src);
		return -ETIMEDOUT;
	}

	ret = -ENODATA;
	for (i = 0; i < DCSBL_RX_MAX_WORDS &&
	     !(readl(d->dsim + DSIM_FIFOCTRL) & DSIM_FIFOCTRL_EMPTY_RX); i++) {
		rx = readl(d->dsim + DSIM_RXFIFO);
		if (ret != -ENODATA)
			continue;	/* drain what follows the answer */
		switch (rx & 0xff) {
		case MIPI_DSI_RX_END_OF_TRANSMISSION:
			break;
		case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_2BYTE:
		case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_2BYTE:
			out[0] = rx >> 8;
			if (len > 1)
				out[1] = rx >> 16;
			ret = len;
			break;
		case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_1BYTE:
		case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_1BYTE:
			out[0] = rx >> 8;
			ret = 1;
			break;
		case MIPI_DSI_RX_DCS_LONG_READ_RESPONSE:
		case MIPI_DSI_RX_GENERIC_LONG_READ_RESPONSE: {
			unsigned int wc = (rx >> 8) & 0xffff;
			u32 w = readl(d->dsim + DSIM_RXFIFO);

			i++;
			out[0] = w;
			if (len > 1)
				out[1] = w >> 8;
			ret = min_t(unsigned int, wc, len);
			break;
		}
		case MIPI_DSI_RX_ACKNOWLEDGE_AND_ERROR_REPORT:
			dev_err(d->dev, "read %02xh: panel reports error %04x\n", cmd,
				(rx >> 8) & 0xffff);
			ret = -EIO;
			break;
		default:
			dev_err(d->dev, "read %02xh: unexpected RX word %08x\n", cmd, rx);
			ret = -EPROTO;
			break;
		}
	}
	writel(DSIM_INTSRC_RX_DATA_DONE, d->dsim + DSIM_INTSRC);
	return ret;
}

static int dcsbl_level_of(u16 dbv)
{
	int i, best = 0;

	for (i = 1; i <= DCSBL_MAX_LEVEL; i++)
		if (abs(s6e3fac_r0_dbv[i] - dbv) < abs(s6e3fac_r0_dbv[best] - dbv))
			best = i;
	return best;
}

/* 52h as the panel has it; logs 0Ah too. Turns verify off when reads fail. */
static int dcsbl_read_back(struct dcsbl *d, u16 *dbv)
{
	u8 b[2] = { };
	int n;

	n = dcsbl_dcs_read(d, MIPI_DCS_GET_POWER_MODE, b, 1);
	if (n > 0)
		dev_info(d->dev, "panel 0Ah (power mode) = %02x\n", b[0]);
	if (n > 0)
		n = dcsbl_dcs_read(d, MIPI_DCS_GET_DISPLAY_BRIGHTNESS, b, 2);
	if (n < 0) {
		dev_warn(d->dev, "panel read failed (%d): verify off\n", n);
		WRITE_ONCE(verify, false);
		return n;
	}
	*dbv = n == 2 ? b[0] << 8 | b[1] : b[0];
	return 0;
}

static int dcsbl_send_level(struct dcsbl *d, int level)
{
	u16 dbv = s6e3fac_r0_dbv[level];
	u8 wrdisbv[] = { MIPI_DCS_SET_DISPLAY_BRIGHTNESS, dbv >> 8, dbv & 0xff };
	u8 bctrl[] = { MIPI_DCS_WRITE_CONTROL_DISPLAY, wrctrld };
	ktime_t t0 = ktime_get();
	u16 got;
	int ret;

	ret = dcsbl_dcs_write(d, s6e3fac_key1_on, sizeof(s6e3fac_key1_on));
	if (!ret)
		ret = dcsbl_dcs_write(d, s6e3fac_key2_on, sizeof(s6e3fac_key2_on));
	if (!ret && wrctrld >= 0)
		ret = dcsbl_dcs_write(d, bctrl, sizeof(bctrl));
	if (!ret)
		ret = dcsbl_dcs_write(d, wrdisbv, sizeof(wrdisbv));
	if (!ret)
		ret = dcsbl_dcs_write(d, s6e3fac_gamma_update, sizeof(s6e3fac_gamma_update));
	if (!ret)
		ret = dcsbl_dcs_write(d, s6e3fac_key2_off, sizeof(s6e3fac_key2_off));
	if (!ret)
		ret = dcsbl_dcs_write(d, s6e3fac_key1_off, sizeof(s6e3fac_key1_off));
	if (ret) {
		dev_err(d->dev, "level %d (51h %03xh) not set: %d\n", level, dbv, ret);
		return ret;
	}

	d->level = level;
	if (READ_ONCE(verbose))
		dev_info(d->dev, "level %d: 51h %03xh sent in %lld us\n", level, dbv,
			 ktime_us_delta(ktime_get(), t0));
	if (READ_ONCE(verify) && !dcsbl_read_back(d, &got))
		dev_info(d->dev, "panel 52h = %03xh: %s\n", got,
			 got == dbv ? "as sent" : "NOT as sent");
	return 0;
}

/*
 * DCS 28h/29h inside level key 1, as Samsung's rainbow_r0 display-off and
 * display-on sequences (no sleep-in: the panel keeps its settings and S-Boot's
 * frames keep flowing). Under d->lock.
 */
static int dcsbl_send_display(struct dcsbl *d, bool on)
{
	u8 cmd = on ? MIPI_DCS_SET_DISPLAY_ON : MIPI_DCS_SET_DISPLAY_OFF;
	int ret;

	ret = dcsbl_dcs_write(d, s6e3fac_key1_on, sizeof(s6e3fac_key1_on));
	if (!ret)
		ret = dcsbl_dcs_write(d, &cmd, 1);
	if (!ret)
		ret = dcsbl_dcs_write(d, s6e3fac_key1_off, sizeof(s6e3fac_key1_off));
	if (ret) {
		dev_err(d->dev, "display %s (%02xh) not sent: %d\n", on ? "on" : "off", cmd, ret);
		return ret;
	}
	d->display_off = !on;
	if (on)
		usleep_range(17000, 20000);	/* stock waits one frame after 29h */
	if (READ_ONCE(verbose))
		dev_info(d->dev, "display %s (%02xh)\n", on ? "on" : "off", cmd);
	return 0;
}

static int dcsbl_update_status(struct backlight_device *bl)
{
	struct dcsbl *d = bl_get_data(bl);
	/*
	 * blanked (bl_power, fb blank) is the dimmest level; with blank_off the
	 * panel's display is also switched off (28h) until the next unblank
	 */
	bool blank = backlight_is_blank(bl);
	int level = clamp(backlight_get_brightness(bl), 0, DCSBL_MAX_LEVEL);
	int ret = 0;

	mutex_lock(&d->lock);
	if (!blank && d->display_off)
		ret = dcsbl_send_display(d, true);
	if (!ret && level != d->level)
		ret = dcsbl_send_level(d, level);
	if (!ret && blank && READ_ONCE(blank_off) && !d->display_off)
		ret = dcsbl_send_display(d, false);
	mutex_unlock(&d->lock);
	return ret;
}

/* actual_brightness: the level the panel last took */
static int dcsbl_get_brightness(struct backlight_device *bl)
{
	struct dcsbl *d = bl_get_data(bl);
	int level;

	mutex_lock(&d->lock);
	level = d->level;
	mutex_unlock(&d->lock);
	return level >= 0 ? level : bl->props.brightness;
}

/* only simpledrm's framebuffer blanks this panel, not another fbdev (amdgpu's) */
static bool dcsbl_controls_device(struct backlight_device *bl, struct device *display_dev)
{
	struct dcsbl *d = bl_get_data(bl);

	return display_dev && display_dev == d->fbdev;
}

static const struct backlight_ops dcsbl_bl_ops = {
	.update_status = dcsbl_update_status,
	.get_brightness = dcsbl_get_brightness,
	.controls_device = dcsbl_controls_device,
};

static int dcsbl_match_card(struct device *dev, const void *data)
{
	const char *name = dev_name(dev);

	return !strncmp(name, "card", 4) && !strchr(name, '-');
}

/* /chosen/framebuffer -> its platform device -> cardN -> cardN-<connector> */
static int dcsbl_find_connector(struct dcsbl *d)
{
	struct platform_device *fb;
	struct device_node *np;
	struct device *card;
	char *cname;

	np = of_find_node_by_path(fb_path);
	if (!np)
		return -ENODEV;
	fb = of_find_device_by_node(np);
	of_node_put(np);
	if (!fb)
		return -EPROBE_DEFER;

	card = device_find_child(&fb->dev, NULL, dcsbl_match_card);
	if (!card)
		goto defer;
	cname = kasprintf(GFP_KERNEL, "%s-%s", dev_name(card), connector);
	d->conn = cname ? device_find_child_by_name(card, cname) : NULL;
	kfree(cname);
	put_device(card);
	if (!d->conn)
		goto defer;
	d->fbdev = &fb->dev;
	return 0;

defer:
	put_device(&fb->dev);
	return -EPROBE_DEFER;
}

static const struct device_type dcsbl_alias_type = {
	.name = "drm_connector",	/* what mutter's udev lookup asks of the parent */
};

static void dcsbl_alias_release(struct device *dev)
{
	kfree(dev);
}

/* a drm-class child of the real connector, named as mutter names the output */
static struct device *dcsbl_alias_add(struct dcsbl *d)
{
	struct device *a;
	int ret;

	a = kzalloc_obj(*a);
	if (!a)
		return ERR_PTR(-ENOMEM);
	a->parent = d->conn;
	a->type = &dcsbl_alias_type;
	a->release = dcsbl_alias_release;
	ret = dev_set_name(a, "%s-%s", bl_name, mutter_connector);
	if (ret) {
		kfree(a);
		return ERR_PTR(ret);
	}
	ret = drm_class_device_register(a);
	if (ret) {
		put_device(a);
		return ERR_PTR(ret);
	}
	return a;
}

static void dcsbl_unregister_bl(struct dcsbl *d)
{
	struct backlight_device *bl;
	struct device *alias, *conn;

	mutex_lock(&d->reg_lock);
	bl = d->bl;
	d->bl = NULL;
	mutex_unlock(&d->reg_lock);
	if (bl)
		backlight_device_unregister(bl);

	mutex_lock(&d->reg_lock);
	alias = d->alias;
	d->alias = NULL;
	conn = d->conn;
	d->conn = NULL;
	mutex_unlock(&d->reg_lock);
	if (alias)
		drm_class_device_unregister(alias);
	if (conn)
		put_device(conn);
}

/* simpledrm leaving takes its connector, the backlight's parent: remove the backlight first */
static int dcsbl_bus_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	struct dcsbl *d = container_of(nb, struct dcsbl, nb);
	struct device *dev = data;

	if (dev != d->fbdev ||
	    (action != BUS_NOTIFY_UNBIND_DRIVER && action != BUS_NOTIFY_DEL_DEVICE))
		return NOTIFY_DONE;

	dev_warn(d->dev, "%s is going away: backlight %s removed, reload " DRV_NAME
		 " once it is back\n", dev_name(dev), bl_name);
	dcsbl_unregister_bl(d);
	return NOTIFY_OK;
}

static int dcsbl_probe(struct platform_device *pdev)
{
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = DCSBL_MAX_LEVEL,
		.brightness = DCSBL_REPORTED_LEVEL,
		.scale = BACKLIGHT_SCALE_LINEAR,
	};
	struct device *dev = &pdev->dev;
	struct backlight_device *bl;
	struct resource *res;
	struct dcsbl *d;
	u16 dbv;
	int ret;

	if (wrctrld > 0xff || max_timeouts < 1 || initial > DCSBL_MAX_LEVEL) {
		dev_err(dev, "wrctrld -1..255, max_timeouts 1.., initial -1..%d\n",
			DCSBL_MAX_LEVEL);
		return -EINVAL;
	}

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->dev = dev;
	d->level = -1;
	mutex_init(&d->lock);
	mutex_init(&d->reg_lock);

	/* mapped, not claimed: the link is S-Boot's and the KMS drivers may want it */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dsim");
	if (!res)
		res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	d->dsim_size = min_t(resource_size_t, resource_size(res), DSIM_MAP_SIZE);
	d->dsim = devm_ioremap(dev, res->start, d->dsim_size);
	if (!d->dsim)
		return -ENOMEM;
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "decon");
	if (res) {
		d->decon = devm_ioremap(dev, res->start, DECON_MAP_SIZE);
		if (!d->decon)
			return -ENOMEM;
	}
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dphy");
	if (res) {
		d->dphy = devm_ioremap(dev, res->start, DPHY_MAP_SIZE);
		if (!d->dphy)
			return -ENOMEM;
	}

	/* the full dump on request or when the check fails; a boot load logs one line */
	if (verbose || dump_only)
		dcsbl_dump(d, "S-Boot state");
	ret = dcsbl_check(d);
	if (ret && !verbose && !dump_only)
		dcsbl_dump(d, "S-Boot state");
	if (ret == -ENODEV)
		return ret;
	if (ret && !force) {
		dev_err(dev, "the link does not take command packets as it is: nothing registered\n");
		return -ENODEV;
	}
	if (dump_only) {
		dev_info(dev, "dump_only: nothing registered\n");
		return -ENODEV;
	}

	ret = dcsbl_find_connector(d);
	if (ret && dev->of_node)
		return dev_err_probe(dev, ret, "no simpledrm connector %s yet\n", connector);
	if (ret)
		dev_warn(dev, "no connector %s under %s (%d): mutter will not pick the backlight up\n",
			 connector, fb_path, ret);

	if (READ_ONCE(verify)) {
		mutex_lock(&d->lock);
		if (!dcsbl_read_back(d, &dbv)) {
			d->level = dcsbl_level_of(dbv);
			props.brightness = d->level;
			dev_info(dev, "panel 52h = %03xh at load: level %d\n", dbv, d->level);
		}
		mutex_unlock(&d->lock);
	}

	if (d->fbdev) {
		d->nb.notifier_call = dcsbl_bus_notify;
		ret = bus_register_notifier(&platform_bus_type, &d->nb);
		if (ret)
			goto err_put;
		d->nb_registered = true;
	}

	if (d->conn && mutter_connector && *mutter_connector) {
		struct device *alias = dcsbl_alias_add(d);

		if (IS_ERR(alias)) {
			ret = PTR_ERR(alias);
			dev_err(dev, "no %s-%s under %s: %d\n", bl_name, mutter_connector,
				dev_name(d->conn), ret);
			goto err_nb;
		}
		d->alias = alias;
	}

	bl = backlight_device_register(bl_name, d->alias ?: d->conn, d, &dcsbl_bl_ops, &props);
	if (IS_ERR(bl)) {
		ret = PTR_ERR(bl);
		goto err_alias;
	}
	mutex_lock(&d->reg_lock);
	d->bl = bl;
	mutex_unlock(&d->reg_lock);
	platform_set_drvdata(pdev, d);

	dev_info(dev, "backlight %s: levels 0..%d (51h %03xh..%03xh), parent %s%s%s, %s\n",
		 bl_name, DCSBL_MAX_LEVEL, s6e3fac_r0_dbv[0], s6e3fac_r0_dbv[DCSBL_MAX_LEVEL],
		 d->alias ? dev_name(d->alias) : "", d->alias ? " under " : "",
		 d->conn ? dev_name(d->conn) : "none",
		 initial >= 0 ? "sending the initial level" : "nothing sent yet");

	if (initial >= 0 && initial <= DCSBL_MAX_LEVEL) {
		bl->props.brightness = initial;
		backlight_update_status(bl);
	}
	return 0;

err_alias:
	if (d->alias)
		drm_class_device_unregister(d->alias);
err_nb:
	if (d->nb_registered)
		bus_unregister_notifier(&platform_bus_type, &d->nb);
err_put:
	if (d->conn)
		put_device(d->conn);
	if (d->fbdev)
		put_device(d->fbdev);
	return ret;
}

static void dcsbl_remove(struct platform_device *pdev)
{
	struct dcsbl *d = platform_get_drvdata(pdev);

	if (d->nb_registered)
		bus_unregister_notifier(&platform_bus_type, &d->nb);
	dcsbl_unregister_bl(d);
	mutex_lock(&d->lock);
	if (d->display_off)
		dcsbl_send_display(d, true);
	mutex_unlock(&d->lock);
	if (d->fbdev)
		put_device(d->fbdev);
	dev_info(&pdev->dev, "removed; the panel keeps level %d\n", d->level);
}

static const struct of_device_id dcsbl_of_match[] = {
	{ .compatible = DCSBL_COMPATIBLE },
	{ }
};
MODULE_DEVICE_TABLE(of, dcsbl_of_match);

static struct platform_driver dcsbl_driver = {
	.driver = {
		.name = DRV_NAME,
		.of_match_table = dcsbl_of_match,
		.probe_type = PROBE_FORCE_SYNCHRONOUS,
	},
	.probe = dcsbl_probe,
	.remove = dcsbl_remove,
};

static struct platform_device *dcsbl_pdev;

static int __init dcsbl_init(void)
{
	struct resource res[3];
	struct device_node *np;
	unsigned int n = 0;
	int ret;

	ret = platform_driver_register(&dcsbl_driver);
	if (ret)
		return ret;

	np = of_find_compatible_node(NULL, NULL, DCSBL_COMPATIBLE);
	if (np) {
		bool avail = of_device_is_available(np);

		of_node_put(np);
		if (avail)
			return 0;
	}
	if (!dsim_base)
		return 0;

	/* no DT node: a device of our own, so a test is insmod and rmmod */
	res[n++] = DEFINE_RES_MEM_NAMED(dsim_base, DSIM_MAP_SIZE, "dsim");
	if (decon_base)
		res[n++] = DEFINE_RES_MEM_NAMED(decon_base, DECON_MAP_SIZE, "decon");
	if (dphy_base)
		res[n++] = DEFINE_RES_MEM_NAMED(dphy_base, DPHY_MAP_SIZE, "dphy");
	dcsbl_pdev = platform_device_register_simple(DRV_NAME, PLATFORM_DEVID_NONE, res, n);
	if (IS_ERR(dcsbl_pdev)) {
		ret = PTR_ERR(dcsbl_pdev);
		dcsbl_pdev = NULL;
		goto err_drv;
	}
	/* the probe ran synchronously; if it refused, so does insmod */
	if (!platform_get_drvdata(dcsbl_pdev)) {
		ret = -ENODEV;
		platform_device_unregister(dcsbl_pdev);
		dcsbl_pdev = NULL;
		goto err_drv;
	}
	return 0;

err_drv:
	platform_driver_unregister(&dcsbl_driver);
	return ret;
}
module_init(dcsbl_init);

static void __exit dcsbl_exit(void)
{
	if (dcsbl_pdev)
		platform_device_unregister(dcsbl_pdev);
	platform_driver_unregister(&dcsbl_driver);
}
module_exit(dcsbl_exit);

MODULE_DESCRIPTION("Exynos 2200 panel brightness by DCS over the DSI link S-Boot left running");
MODULE_LICENSE("GPL");
