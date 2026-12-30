// SPDX-License-Identifier: GPL-2.0
//
// Exynos 2200 (s5e9925) MIPI CSI-2 receiver and raw capture: V4L2 video
// node with a media controller graph (sensor -> video node), in the shape
// of the Galaxy S9's exynos9810-csis, for libcamera's simple pipeline.
// One instance drives one CSIS v8.0 link and one CSIS WDMA channel, and
// its port of the shared DCPHY through the generic PHY API (the provider
// is phy-exynos2200-dcphy, where the PHY code of this file went unchanged);
// frames go to vb2 dma-contig buffers (MMAP or DMABUF import/export,
// 32-bit addresses, contiguous: CMA, no SysMMU).
//
// The register layer, the hard check and every hardware sequence are
// exynos2200-csis-raw's (the bring-up kits' driver), unchanged and cited
// there line by line from Samsung's GPL s5e9925 kernel (LineageOS
// android_kernel_samsung_s5e9925 aa11d13):
//   v8c   drivers/media/platform/exynos/camera/csi/is-hw-csi-v8_0.c
//   v8h   .../csi/is-hw-csi-v8_0.h (register map, field positions)
//   csi4  .../is-device-csi_v4.c   (the stream-on/off order)
//   dma   .../is-device-camif-dma.c
//   phy   .../csi/is-hw-phy.c      (the PHY setfile, the rate rules)
//   mphy  .../hardware/phy-exynos-mipi.c (PHY power gating, defaults)
//   chain .../ischain/is-v10_1_0/is-hw-chain.c
//   iclk  .../ischain/is-v10_1_0/setup-is-sensor.c
//   ra    drivers/soc/samsung/cal-if/ra.c
//   sfr   drivers/soc/samsung/cal-if/s5e9925/cmucal/cmucal-sfr.c
//   soc   arch/arm64/boot/dts/exynos/s5e9925.dts
// What this file adds is stock's streaming model for buffers it does not
// own (csi4:1880-2050 is_isr_csi_dma, 720-831 csi_s_buf_addr): one address
// slot (ADDR1, the only slot FCNTSEQ enables), written for the next frame
// at each WDMA frame start, the DMA enable cleared for a frame with no
// buffer; frame end completes the buffer. The PHY rate comes from the
// sensor's link frequency; the PHY provider turns it into stock's timing
// (phy:22-72 and the settle tables).
//
// The PHY: phy_power_on, phy_configure and phy_power_off take the places of
// the PHY power-on, csi_hw_s_phy_set and the PHY power-off in the stream
// start and stop (csi4:2881, 3254), between the same link and WDMA writes.
// The CSIS_VERSION read that begins csi_hw_s_phy_set (phy:166) is the
// link's and stays here, right before phy_configure. The link's side of
// the PHY stays here too: LANE_NUMBER, ENABLE_DAT and PHY_SEL. Whether the
// port is C-PHY is the setfile cell of the "csis" PHY (phys = <&dcphy port
// setfile>: setfile 0 D-PHY, 1 and 2 C-PHY, as phy-exynos2200-dcphy
// documents them), read here from the phys property; the port cell must be
// the link's (CSISn takes port csin).
//
// HARD CHECK (exynos2200-csis-raw's): no camera block is read or written
// unless, read right before that very access, NOCL1C, CSIS and ALLCSIS
// read on in their PMU STATUS, CMU_TOP's bus gates to them are not held
// off, and the block's own clocks in CMU_CSIS / CMU_ALLCSIS are not held
// off (the DCPHY's own check went with it to the PHY provider). The power
// domains belong to exynos2200-cam-power (vibeos,cam-power), referenced
// while bound. In the interrupt handlers a refusal disables that interrupt
// (nothing could clear it).
//
// The link per mode: the sensor driver reports its current mode's link as
// stock's sensor DT has it (interleave, LRTE, the vc1..vc3 side channels,
// include/media/exynos2200-csis.h); the ISP channels are set from it
// (csi4:2894-2921) and a tail PDAF goes to memory as stock's internal VC
// buffers (csi4:368-406, 880-984), into this driver's own buffers (not
// exported: nothing on Linux reads PDAF yet; tail_pdaf=0 leaves it out).
//
// Not stock (each marked where it happens): the address slots other than
// ADDR1 (a side channel: other than its own) hold a scratch frame, so a
// moving frame pointer can only write there; link interrupts are masked after a burst until the next frame
// start; the WDMA common block, the first-open writes and the pattern
// generator are shared by every instance, refcounted here. The C-PHY lane
// enable is v8c:90-108's table, marked "TO DO" there but the same in every
// Samsung CSIS release (notes/research-cphy-pdaf.txt).
//
// DT (one node per receiver; reg = its link, as exynos2200-csis-raw):
//   compatible = "vibeos,exynos2200-csis"; reg = <0x17030000 0x1000>;
//   interrupts = <link SPI>, <WDMA channel SPI>; interrupt-names = "csis", "dma";
//   samsung,pmu-syscon, vibeos,cam-power, vibeos,link, vibeos,wdma,
//   phys = <&dcphy PORT SETFILE>; phy-names = "csis"; vibeos,interleave,
//   optional vibeos,lrte (both only for a sensor that does not report its
//   link), vibeos,descramble (stock's per-sensor "scramble");
//   port@0 { endpoint { remote-endpoint = <&sensor_ep>; data-lanes = <1 2 3 4>; }; };

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/string_choices.h>

#include <media/exynos2200-csis.h>
#include <media/media-device.h>
#include <media/mipi-csi2.h>
#include <media/v4l2-async.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mc.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>

#define CSIS_DRV_NAME		"exynos2200-csis"

static bool tpg;
module_param(tpg, bool, 0644);
MODULE_PARM_DESC(tpg, "stream the WDMA module's test pattern, without the PHY and the sensor");
static bool verbose = true;
module_param(verbose, bool, 0644);
MODULE_PARM_DESC(verbose, "log every register write of the stream setup (default on)");
static bool tail_pdaf = true;
module_param(tail_pdaf, bool, 0644);
MODULE_PARM_DESC(tail_pdaf, "write the sensor's tail PDAF channel into memory, as stock (default on)");

/* PMU (samsung,pmu-syscon): flexpmu_cal_local_s5e9925.h:400, 615, 617, 722 */
#define PMU_NOCL1C_STATUS	0x1a84
#define PMU_CSIS_STATUS		0x1f04
#define PMU_ALLCSIS_STATUS	0x2004
#define PMU_DCPHY_CONFIG	0x0710
#define PMU_PD_ON		BIT(0)
/* DCPHY port power gating (soc:15592-15626), only logged here: phy-exynos2200-dcphy's */
#define PMU_PG(port)		(0x0a88 + 4 * (port))

/* CLK_CON_GAT: CG_VAL 21, MANUAL 20 (sfr:8303-8304, 6632-6633) */
#define GATE_MANUAL		BIT(20)
#define GATE_CG_VAL		BIT(21)
/* QCH_CON: ENABLE 0, CLOCK_REQ 1 (sfr:13805-13806); ra:542-559 */
#define QCH_ENABLE		BIT(0)
#define QCH_CLOCK_REQ		BIT(1)

/* CSIS link (v8h:242-, fields v8h:505-640) */
#define L_VERSION		0x000
#define L_CMN_CTRL		0x004
#define  CMN_CSI_EN		BIT(0)
#define  CMN_SW_RESET		BIT(1)
#define  CMN_DESCRAMBLE		BIT(3)
#define  CMN_LANE_NUMBER	GENMASK(9, 8)
#define  CMN_INTERLEAVE		GENMASK(11, 10)
#define  CMN_QCHANNEL_EN	BIT(20)
#define  CMN_PHY_SEL		BIT(21)
#define L_UPD_SDW		0x00c
#define L_INT_MSK0		0x010
#define L_INT_SRC0		0x014
#define L_INT_MSK1		0x018
#define L_INT_SRC1		0x01c
#define L_FS_INT_SRC		0x024
#define L_FE_INT_SRC		0x02c
#define L_ISP_CONFIG(x)		(0x040 + 0x10 * (x))
#define L_ISP_RESOL(x)		(0x044 + 0x10 * (x))
#define  ISP_CFG_MASK		(GENMASK(20, 16) | GENMASK(15, 14) | GENMASK(13, 12) | \
				 BIT(9) | BIT(8) | GENMASK(7, 2))
#define L_FRM_CNT_CH0		0x500
#define L_LRTE_CONFIG		0x600
#define  LRTE_EPD_EN		BIT(31)
#define L_DBG_INTR_MSK		0x664
#define L_DBG_OPTION		0x690
#define  DBG_PIXEL_ALIGN_EN	BIT(23)
#define L_PHY_CMN_CTRL		0x704
#define  PHY_ENABLE_CLK		BIT(0)
#define  PHY_ENABLE_DAT		GENMASK(4, 1)
#define CSIS_IRQ_MASK0		0x01fff1ff	/* v8h:54 */
#define CSIS_IRQ_MASK1		0x0000007f	/* v8h:55 */
#define CSIS_DMA_IRQ_MASK	0x00f0fff0	/* v8h:66-113 */

/* WDMA module, "CSIS_CMN" (v8h:759-872, fields v8h:1026-1175) */
#define M_DMA_CTRL		0x008
#define  M_SW_RESET		BIT(0)
#define  M_IP_PROCESSING	BIT(1)
#define M_TP_ON			0x020
#define  TP_TESTPATTERN		BIT(31)
#define  TP_PPCMODE		BIT(30)
#define  TP_VBLANK		GENMASK(29, 0)
#define M_TP_CTRL		0x024
#define M_TP_SIZE		0x028
#define M_DMA_CFG(n)		(0x02c + 4 * (n))
#define  CFG_BUSINFO		GENMASK(25, 16)
#define  CFG_VOTF_EN_CH(v)	BIT(12 + (v))	/* v8h:1048-1051 */
#define  CFG_VOTF_EN_CH0	CFG_VOTF_EN_CH(0)
#define M_FRO_CSIS_MODE		0x060
#define  FRO_CSIS_SEL		GENMASK(9, 8)
#define  FRO_CSIS_MODE_BIT	BIT(0)
#define M_SECURITY(i)		(0x080 + 4 * (i))
#define M_QURGENT_EN		0x0a0
#define M_OVERFLOW_EN		0x0a8
#define M_OVERFLOW_SRC		0x0ac
#define M_DEBUG_EN		0x100
#define M_VCNT(n, v)		(0x104 + 0x20 * (n) + 4 * (v))
#define M_HDCNT(n, v)		(0x114 + 0x20 * (n) + 4 * (v))

/* WDMA channel n: VC v at +0x100*v (v8h:1232-1283), control at +0x400 (v8h:1453-1500) */
#define V(v)			(0x100 * (v))
#define V_CTRL			0x000
#define  V_DMA_ENABLE		BIT(0)
#define V_FMT			0x004
#define  V_FMT_DIM		BIT(6)
#define  V_FMT_DATAFORMAT	GENMASK(4, 0)
#define V_ADDR(i)		(0x010 + 4 * (i))	/* ADDR1..ADDR32 */
#define V_ACT_CTRL		0x090
#define V_RESOL			0x0a4
#define V_STRIDE		0x0a8
#define V_FCNTSEQ		0x0b0
#define V_FCNTSEQ_STAT		0x0b4
#define V_FRO_FRM		0x0b8
#define C_BASE			0x400
#define C_DATA_CTRL		(C_BASE + 0x000)
#define C_INT_ENABLE		(C_BASE + 0x004)
#define C_INT_SRC		(C_BASE + 0x008)
#define  DMA_FSTART(v)		BIT(4 + (v))
#define  DMA_FEND(v)		BIT(8 + (v))
#define  DMA_ABORT_DONE		BIT(13)
/*
 * The errors (v8c:1290-1318): FIFO_FULL (12), LASTDATA (14) and LASTADDR (15)
 * are not a VC's and stock gives them to VC0; OVERLAP (20 + VC) is per VC. The
 * enabled ones (CSIS_DMA_IRQ_MASK): a VC0 frame is in error on these, a side
 * channel's OVERLAP is only counted.
 */
#define  DMA_OVERLAP(v)		BIT(20 + (v))
#define  DMA_ERRORS		((u32)(BIT(12) | BIT(14) | BIT(15) | DMA_OVERLAP(0)))
#define  DMA_SIDE_ERRORS	((u32)GENMASK(23, 21))
#define C_CMN_CTRL		(C_BASE + 0x014)
#define  DMA_ABORT_REQ		BIT(0)
#define C_FRO_INT_FRAME_NUM	(C_BASE + 0x020)
#define C_SBWC_CTRL		(C_BASE + 0x040)

/* SYSREG_CSIS (chain:40-110; mphy:180-207; soc:15586-15590, 15787-15830) */
#define S_PHY_CON		0x500	/* MIPI_PHY_CON: bit n = MIPI_RESETN_DCPHY_Sn, 1 = released */
#define S_PDP_MUX(i)		(0x510 + 4 * (i))
#define S_WDMA_MUX(n)		((n) < 4 ? 0x520 + 4 * (n) : 0x490)
#define S_FRAME_ID_EN(ch)	(0x4a0 + 4 * (ch))
#define S_PDP_EN(i)		(0x530 + 4 * (i))
#define MUX_DISCONNECTED	0xffffffff

#define NLINKS			7
#define NSLOTS			32
#define POLL_US			100
#define GUARD_BYTES		SZ_1M
#define FILL			0xa5a5

enum csr_blk {
	B_LINK0, B_LINK6 = B_LINK0 + NLINKS - 1,
	B_SYSREG, B_WCMN, B_WDMA, B_FRO, B_CMU_CSIS, B_CMU_ALLCSIS,
	B_SMMU0, B_SMMU1, B_TOP, B_NR
};

struct csis_format {
	u32 code;
	u32 fourcc;
	u8 dt;
	u8 bpp;
	u8 wfmt;	/* the WDMA DATAFORMAT */
};

/*
 * The WDMA formats of v8c:292-310 (v8h:23-36): U10BIT_UNPACK_MSB_ZERO (6) and
 * U12BIT_UNPACK_MSB_ZERO (0xA), each pixel in a 16-bit little endian word,
 * the high bits zero, as V4L2's SXXXX10 and SXXXX12. Lines 256-byte aligned
 * (CSIS_STRIDE_ALIGN; stock's minimum is 32, is-hw-common-dma.c:772-790). The
 * packed WDMA formats wait until a frame shows their layout.
 */
#define WDMA_FMT_U10_UNPACK	0x6
#define WDMA_FMT_U12_UNPACK	0xa
static const struct csis_format csis_formats[] = {
	{ MEDIA_BUS_FMT_SBGGR10_1X10, V4L2_PIX_FMT_SBGGR10, MIPI_CSI2_DT_RAW10, 10, WDMA_FMT_U10_UNPACK },
	{ MEDIA_BUS_FMT_SGBRG10_1X10, V4L2_PIX_FMT_SGBRG10, MIPI_CSI2_DT_RAW10, 10, WDMA_FMT_U10_UNPACK },
	{ MEDIA_BUS_FMT_SGRBG10_1X10, V4L2_PIX_FMT_SGRBG10, MIPI_CSI2_DT_RAW10, 10, WDMA_FMT_U10_UNPACK },
	{ MEDIA_BUS_FMT_SRGGB10_1X10, V4L2_PIX_FMT_SRGGB10, MIPI_CSI2_DT_RAW10, 10, WDMA_FMT_U10_UNPACK },
	{ MEDIA_BUS_FMT_SBGGR12_1X12, V4L2_PIX_FMT_SBGGR12, MIPI_CSI2_DT_RAW12, 12, WDMA_FMT_U12_UNPACK },
	{ MEDIA_BUS_FMT_SGBRG12_1X12, V4L2_PIX_FMT_SGBRG12, MIPI_CSI2_DT_RAW12, 12, WDMA_FMT_U12_UNPACK },
	{ MEDIA_BUS_FMT_SGRBG12_1X12, V4L2_PIX_FMT_SGRBG12, MIPI_CSI2_DT_RAW12, 12, WDMA_FMT_U12_UNPACK },
	{ MEDIA_BUS_FMT_SRGGB12_1X12, V4L2_PIX_FMT_SRGGB12, MIPI_CSI2_DT_RAW12, 12, WDMA_FMT_U12_UNPACK },
};

#define CSIS_MIN_W		64
#define CSIS_MIN_H		64
#define CSIS_MAX_WH		0x3ff8	/* exynos2200-csis-raw's limits */
/*
 * The width a multiple of 4: the WDMA line is ALIGN(width, 8) (v8c:357-362)
 * and stock streams the front's 1988-pixel modes (module_imx374.dtsi:155-169);
 * the 32-byte aligned stride always holds the aligned line.
 */
#define CSIS_W_STEP		4
#define CSIS_ERR_BURST		64	/* link interrupts between two frame starts */

struct csis_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	dma_addr_t addr;
};

static inline struct csis_buffer *to_csis_buffer(struct vb2_v4l2_buffer *vb)
{
	return container_of(vb, struct csis_buffer, vb);
}

struct csr_isp_ch {
	u32 map, dt, w, h, par;
};

/*
 * A side channel the WDMA writes into memory (stock's VC_TAILPDAF): its own
 * buffers, rotated by the WDMA through FCNTSEQ (csis_s_vc_dma_multibuf,
 * csi4:368-406), in one allocation below 4 GiB.
 */
struct csr_side_dma {
	u32 ch;			/* the ISP channel = the WDMA VC (csi4:880-984) */
	u32 w, h, stride, nbuf;
	size_t frame;		/* stride * h */
	size_t offset;		/* of buffer 0 in the side allocation */
};

enum { ARM_NONE, ARM_TPG, ARM_SENSOR };

struct csr {
	struct device *dev;
	struct regmap *pmu;
	struct phy *phy;		/* this link's DCPHY port (phy-exynos2200-dcphy) */
	struct device *power;		/* exynos2200-cam-power, referenced while bound */
	struct module *power_owner;
	struct device_link *power_link;
	struct {
		const char *name;
		phys_addr_t base;
		u32 size;
		void __iomem *va;	/* only through csr_rd/csr_wr* */
	} m[B_NR];

	/* from the node; port and setfile are the cells of the "csis" PHY */
	u32 link, wdma, port, setfile, lanes, interleave;
	bool cphy, lrte, descramble;

	/* per stream (set before the hardware is touched) */
	u32 width, height, fmt, stride, tpg_fps;
	unsigned long phy_rate;		/* Hz: D-PHY bits a lane, C-PHY symbols a trio */
	struct csr_isp_ch isp[4];
	u32 n_isp;			/* ISP channels written: 1 for CH0_ONLY (csi4:2900-2921) */
	struct exynos2200_csis_link_cfg lcfg;	/* the sensor's, or the node's defaults */
	struct csr_side_dma side[EXYNOS2200_CSIS_MAX_SIDE];
	u32 n_side;			/* of side[] */
	void *side_mem;
	dma_addr_t side_addr;
	size_t side_size;
	bool side_pending;		/* their slots and DMA enables, at the first frame start */

	int armed;
	bool mod_on, phy_on, req_link_qch, common_held;	/* phy_on: phy_power_off owed */
	u32 qch_link_found;	/* this link's QCH_MIPI_PHY_LINK_WRAP as found at probe */
	unsigned int refused;

	/* V4L2 */
	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct media_pad vpad;
	struct vb2_queue queue;
	struct mutex lock;		/* the video node, and the hardware outside interrupts */
	struct v4l2_async_notifier notifier;
	struct v4l2_subdev *sensor;
	u16 sensor_pad;
	struct v4l2_pix_format pix;
	const struct csis_format *cfmt;
	int irq_link, irq_dma;

	/* the buffers and the per-frame state, under slock (taken in the interrupts) */
	spinlock_t slock;
	struct list_head queued;
	struct csis_buffer *active;	/* being written: latched at the last frame start */
	struct csis_buffer *next;	/* in ADDR1 for the next frame, or NULL: DMA off */
	bool dma_on, streaming, frame_err;
	void *scratch;			/* the other 31 slots (not stock) */
	dma_addr_t scratch_addr;
	size_t scratch_size;
	u32 sequence;

	/* per stream, logged when it stops */
	u32 cnt_fs, cnt_fe, cnt_drop, cnt_lost_fe, cnt_link, burst, err_dma, err_write;
	u32 seen_src0, seen_src1, last_dma_err;
	u32 cnt_side_fe[4], err_side, last_side_err;
	bool link_dead, dma_dead;	/* an interrupt the hard check refused: turned off */
	bool use_tpg;			/* this stream's "tpg", latched at its start */
};

/* shared by every instance: stock's WDMA module users (csi4:2219-2252 csi_s_power,
 * active_cnt), its first resource open (is-resourcemgr.c:1950-1966) */
static DEFINE_MUTEX(csis_glock);
static struct {
	unsigned int bound, users;
	bool first_open_done;
	bool req_dma_qch;	/* the common block's clock request, made for the first user */
	u32 qch_dma_found;	/* QCH_CSIS_PDP_DMA as found at the first bind */
} csis_g;

static const char * const csr_link_names[NLINKS] = {
	"LINK0", "LINK1", "LINK2", "LINK3", "LINK4", "LINK5", "LINK6"
};

/* ------------------------------------------------------------ the hard check */

static u32 csr_pmu_rd(struct csr *c, u32 off)
{
	u32 v = 0;

	if (regmap_read(c->pmu, off, &v))
		return 0;	/* reads as off */
	return v;
}

struct csr_clk {
	u8 cmu;
	u16 off;
	bool qch;
	const char *name;
};

/* the block's own clocks, read before every access to it */
static unsigned int csr_clks(struct csr *c, int b, struct csr_clk *o)
{
	unsigned int n = 0, k, w = c->wdma;

	if (b >= B_LINK0 && b <= B_LINK6) {
		k = b - B_LINK0;
		/* sfr:3336-3342 (QCH), the CSIS_LINK ACLK/PCLK gates (sfr, CMU_CSIS 0x201c-0x2050) */
		o[n++] = (struct csr_clk){ B_CMU_CSIS, 0x201c + 4 * k, false, "CSIS_LINK_ACLK" };
		o[n++] = (struct csr_clk){ B_CMU_CSIS, 0x2038 + 4 * k, false, "CSIS_LINK_PCLK" };
		o[n++] = (struct csr_clk){ B_CMU_CSIS, 0x3038 + 4 * k, true, "QCH_MIPI_PHY_LINK_WRAP" };
		return n;
	}
	switch (b) {
	case B_SYSREG:
		o[n++] = (struct csr_clk){ B_CMU_CSIS, 0x2074, false, "SYSREG_CSIS_PCLK" };
		o[n++] = (struct csr_clk){ B_CMU_CSIS, 0x3060, true, "QCH_SYSREG_CSIS" };	/* sfr:3346 */
		break;
	case B_WDMA:
		o[n++] = (struct csr_clk){ B_CMU_ALLCSIS, 0x2080 + 8 * w, false, "QE_CSIS_WDMA_ACLK" };
		o[n++] = (struct csr_clk){ B_CMU_ALLCSIS, 0x2084 + 8 * w, false, "QE_CSIS_WDMA_PCLK" };
		o[n++] = (struct csr_clk){ B_CMU_ALLCSIS, 0x30a0 + 4 * w, true, "QCH_QE_CSIS_WDMA" };
		fallthrough;
	case B_WCMN:
	case B_FRO:
		o[n++] = (struct csr_clk){ B_CMU_ALLCSIS, 0x2018, false, "CSIS_PDP_ACLK_DMA" };
		o[n++] = (struct csr_clk){ B_CMU_ALLCSIS, 0x3044, true, "QCH_CSIS_PDP_DMA" };	/* sfr:3009 */
		break;
	case B_SMMU0:
		o[n++] = (struct csr_clk){ B_CMU_ALLCSIS, 0x20dc, false, "SYSMMU_D0_CSIS_CLK_S1" };
		o[n++] = (struct csr_clk){ B_CMU_ALLCSIS, 0x30e8, true, "QCH_SYSMMU_D0_CSIS_S1" };
		break;
	case B_SMMU1:
		o[n++] = (struct csr_clk){ B_CMU_ALLCSIS, 0x20e4, false, "SYSMMU_D1_CSIS_CLK_S1" };
		o[n++] = (struct csr_clk){ B_CMU_ALLCSIS, 0x30f0, true, "QCH_SYSMMU_D1_CSIS_S1" };
		break;
	}
	return n;
}

static const struct { u16 off; const char *name; } csr_top_bus[] = {
	/* CMU_TOP, read only (as exynos2200-cam-power's gates_nocl1c/gates_csis_bus) */
	{ 0x2158, "GATE_CLKCMU_NOCL1C_NOC" },
	{ 0x215c, "GATE_CLKCMU_NOCL1C_NOC_SM" },
	{ 0x2088, "GATE_CLKCMU_CSIS_NOC" },
};

static int csr_refuse(struct csr *c, const char *why, const char *what, u32 v)
{
	c->refused++;
	dev_err_ratelimited(c->dev, "HARD CHECK: %s refused: %s (%08x)\n", why, what, v);
	return -EIO;
}

static int csr_may(struct csr *c, int b, u32 off, const char *what)
{
	static const struct { u32 off; const char *name; } pds[] = {
		{ PMU_NOCL1C_STATUS, "NOCL1C_STATUS" }, { PMU_CSIS_STATUS, "CSIS_STATUS" },
		{ PMU_ALLCSIS_STATUS, "ALLCSIS_STATUS" },
	};
	struct csr_clk clk[6];
	char why[48];
	unsigned int i, n;
	u32 v;

	if (WARN_ON(off + 4 > c->m[b].size))
		return -EINVAL;
	if (b == B_TOP)
		return 0;	/* always on, read only */
	snprintf(why, sizeof(why), "%s %s+%04x", what, c->m[b].name, off);
	for (i = 0; i < ARRAY_SIZE(pds); i++) {
		v = csr_pmu_rd(c, pds[i].off);
		if (!(v & PMU_PD_ON))
			return csr_refuse(c, why, pds[i].name, v);
	}
	for (i = 0; i < ARRAY_SIZE(csr_top_bus); i++) {
		v = readl(c->m[B_TOP].va + csr_top_bus[i].off);
		if ((v & GATE_MANUAL) && !(v & GATE_CG_VAL))
			return csr_refuse(c, why, csr_top_bus[i].name, v);
	}
	if (b == B_CMU_CSIS || b == B_CMU_ALLCSIS)
		return 0;
	n = csr_clks(c, b, clk);
	for (i = 0; i < n; i++) {
		v = readl(c->m[clk[i].cmu].va + clk[i].off);
		if (clk[i].qch ? !(v & (QCH_ENABLE | QCH_CLOCK_REQ)) :
				 (v & GATE_MANUAL) && !(v & GATE_CG_VAL))
			return csr_refuse(c, why, clk[i].name, v);
	}
	return 0;
}

static int csr_rd(struct csr *c, int b, u32 off, u32 *v)
{
	int ret = csr_may(c, b, off, "read");

	if (!ret)
		*v = readl(c->m[b].va + off);
	return ret;
}

/* read-modify-write under mask (stock's is_hw_set_field / update_bits / the
 * readl, change, writel of csi_hw_*); mask ~0 with plain: stock's writel
 * of the whole register (is_hw_set_reg), read before only for the log */
static int __csr_wr(struct csr *c, int b, u32 off, u32 mask, u32 val, bool quiet,
		    const char *name, const char *src)
{
	void __iomem *r = c->m[b].va + off;
	u32 old, new;
	int ret;

	ret = csr_may(c, b, off, "write");
	if (ret)
		return ret;
	old = readl(r);
	new = (old & ~mask) | (val & mask);
	writel(new, r);
	if (quiet || !verbose)
		return 0;
	ret = csr_may(c, b, off, "read back");
	if (ret) {
		dev_err(c->dev, "W %s+%04x %s: %08x -> %08x, not read back (%s)\n",
			c->m[b].name, off, name, old, new, src);
		return ret;
	}
	dev_info(c->dev, "W %s+%04x %s: %08x -> %08x, read back %08x (%s)\n",
		 c->m[b].name, off, name, old, new, readl(r), src);
	return 0;
}

#define csr_rmw(c, b, o, m, v, n, s)	__csr_wr(c, b, o, m, v, false, n, s)
#define csr_wr(c, b, o, v, n, s)	__csr_wr(c, b, o, ~0u, v, false, n, s)

/* write-1-to-clear of a status register, in the poll loop: not logged */
static int csr_w1c(struct csr *c, int b, u32 off, u32 *v)
{
	int ret = csr_rd(c, b, off, v);

	if (ret || !*v)
		return ret;
	ret = csr_may(c, b, off, "clear");
	if (!ret)
		writel(*v, c->m[b].va + off);
	return ret;
}

/* ------------------------------------------------------------ the DCPHY port */

/* csi_hw_s_phy_set, phy:156-200: its first access, the link's CSIS_VERSION (phy:166),
 * then the rest in phy-exynos2200-dcphy (phy_configure: the timing from the rate, the
 * reset, the setfile, the reset release) */
static int csis_phy_set(struct csr *c)
{
	union phy_configure_opts opts = {
		.mipi_dphy = { .hs_clk_rate = c->phy_rate, .lanes = c->lanes },
	};
	u32 v;
	int ret;

	ret = csr_rd(c, B_LINK0 + c->link, L_VERSION, &v);	/* phy:166, v8c:33-36 */
	if (ret)
		return ret;
	dev_info(c->dev, "R %s+0000 CSIS_VERSION %08x (phy:166)\n", c->m[B_LINK0 + c->link].name, v);
	return phy_configure(c->phy, &opts);
}

/* ------------------------------------------------------------ link and WDMA */

/* csi_hw_reset, v8c:50-79 */
static int csr_link_reset(struct csr *c)
{
	int b = B_LINK0 + c->link, i, ret;
	u32 v = 0;

	ret = csr_rmw(c, b, L_CMN_CTRL, CMN_SW_RESET, CMN_SW_RESET, "SW_RESET", "v8c:55-56");
	if (ret)
		return ret;
	for (i = 0; i < 9; i++) {
		udelay(10);
		ret = csr_rd(c, b, L_CMN_CTRL, &v);
		if (ret)
			return ret;
		if (!(v & CMN_SW_RESET))
			break;
	}
	dev_info(c->dev, "P %s+0004 SW_RESET %s after %d x 10 us (%08x) (v8c:58-63)\n",
		 c->m[b].name, v & CMN_SW_RESET ? "STILL SET" : "clear", i + 1, v);
	ret = csr_rmw(c, b, L_CMN_CTRL, CMN_QCHANNEL_EN, CMN_QCHANNEL_EN, "QCHANNEL_EN",
		      "v8c:66-69");
	return ret ?: (v & CMN_SW_RESET ? -ETIMEDOUT : 0);
}

/* stock's iclk_on / iclk_off for our channel: iclk:96-145 -> ra:542-559
 * (CLOCK_REQ is only written when the Q-channel ENABLE reads 0).
 * Not stock: a CLOCK_REQ already 1 is left alone, so the release gives back the value found.
 * On #15 the CMU comes up with ENABLE 0, CLOCK_REQ 1 (frame15's survey, 12-30), the state in
 * which K1 powered ALLCSIS off cleanly; stock's own CMU set-up, which would make stock's
 * iclk_off right, is not on this kernel. frame15's exynos2200-csis-raw cleared it, lost the
 * clock of every later access, IP_PROCESSING = 0 included, and ALLCSIS then stayed on.
 */
static int csr_qch_req(struct csr *c, int cmu, u32 off, bool *done, bool on, const char *name)
{
	u32 v;
	int ret = csr_rd(c, cmu, off, &v);

	if (ret)
		return ret;
	if (on) {
		*done = false;
		if (v & QCH_ENABLE) {
			dev_info(c->dev, "R %s+%04x %s %08x: ENABLE 1, no request (ra:548)\n",
				 c->m[cmu].name, off, name, v);
			return 0;
		}
		if (v & QCH_CLOCK_REQ) {
			dev_info(c->dev, "R %s+%04x %s %08x: CLOCK_REQ already 1 (as found): kept, not released\n",
				 c->m[cmu].name, off, name, v);
			return 0;
		}
		*done = true;
	} else if (!*done) {
		return 0;
	}
	ret = csr_rmw(c, cmu, off, QCH_CLOCK_REQ, on ? QCH_CLOCK_REQ : 0, name, "ra:549-556");
	if (!on && !ret)
		*done = false;
	return ret;
}

static int csr_mod_on(struct csr *c)
{
	if (c->mod_on)
		return 0;
	/* csi_hw_dma_common_reset(on=1), v8c:752-803 (csi4:2240-2244): no module reset */
	if (csr_rmw(c, B_WCMN, M_DMA_CTRL, M_IP_PROCESSING, M_IP_PROCESSING, "IP_PROCESSING",
		    "v8c:783-785") ||
	    csr_rmw(c, B_WCMN, M_DEBUG_EN, 0x3, 0x3, "DMA_CAPTURE_ONCE|DMA_DEBUG_ENABLE",
		    "v8c:788-791") ||
	    csr_wr(c, B_WCMN, M_OVERFLOW_EN, 0xfff, "OVERFLOW_INT_ENABLE", "v8c:794-795") ||
	    csr_rmw(c, B_WCMN, M_QURGENT_EN, BIT(0), BIT(0), "DMA_QURGENT_EN", "v8c:798-800"))
		return -EIO;
	c->mod_on = true;
	return 0;
}

static int csr_mod_off(struct csr *c)
{
	int i, ret;
	u32 v = 0;

	if (!c->mod_on)
		return 0;
	/* csi_hw_dma_common_reset(on=0), v8c:752-803 (csi4:2245-2249) */
	ret = csr_rmw(c, B_WCMN, M_DMA_CTRL, M_SW_RESET, M_SW_RESET, "SW_RESET", "v8c:760-762");
	for (i = 0; !ret && i < 9; i++) {
		ret = csr_rd(c, B_WCMN, M_DMA_CTRL, &v);
		if (ret || !(v & M_SW_RESET))
			break;
		udelay(10);
	}
	dev_info(c->dev, "P WCMN+0008 SW_RESET %s (%08x) (v8c:764-771)\n",
		 v & M_SW_RESET ? "STILL SET (stock only logs)" : "clear", v);
	ret = ret ?:
	      csr_rmw(c, B_WCMN, M_DMA_CTRL, M_IP_PROCESSING, 0, "IP_PROCESSING", "v8c:783-785") ?:
	      csr_rmw(c, B_WCMN, M_DEBUG_EN, 0x3, 0, "DMA_CAPTURE_ONCE|DMA_DEBUG_ENABLE",
		      "v8c:788-791") ?:
	      csr_wr(c, B_WCMN, M_OVERFLOW_EN, 0xfff, "OVERFLOW_INT_ENABLE", "v8c:794-795") ?:
	      csr_rmw(c, B_WCMN, M_QURGENT_EN, BIT(0), 0, "DMA_QURGENT_EN", "v8c:798-800");
	if (!ret)
		c->mod_on = false;
	return ret;
}

static int csis_common_get(struct csr *c);
static int csis_common_put(struct csr *c);
static int csis_hw_stop(struct csr *c, const char *why);

/* ------------------------------------------------------------ stream start and stop */

/* csr_arm of exynos2200-csis-raw with the stream's first buffer in ADDR1 */
static int csis_hw_start(struct csr *c, int mode, dma_addr_t first)
{
	int lk = B_LINK0 + c->link, v, i, ret;
	u32 r, dat;

	if (c->armed)
		return -EBUSY;
	c->armed = mode;	/* from here on, csis_hw_stop() undoes what was done */
	/*
	 * The sensor's internal clocks first, iclk:96-123 (is-device-sensor_v2.c:443-490): stock
	 * turns them on at the sensor's runtime resume (is-device-sensor_v2.c:4033), before any
	 * CSIS or WDMA access. frame15's exynos2200-csis-raw (12-30) read the WDMA before them and
	 * was refused once a stream before had released them. The common block's clock and its
	 * IP processing = 1 come with the first user (csis_common_get).
	 */
	ret = csr_qch_req(c, B_CMU_CSIS, 0x3038 + 4 * c->link, &c->req_link_qch, true,
			  "QCH_MIPI_PHY_LINK_WRAP") ?:
	      csis_common_get(c);
	if (ret)
		goto undo;
	/* open question 9 of the notes: a PDP fed from our link could back-pressure it */
	for (i = 0; i < 4; i++) {
		ret = csr_rd(c, B_SYSREG, S_PDP_EN(i), &r);
		if (ret)
			goto undo;
		if (r & BIT(c->link)) {
			ret = csr_refuse(c, "arm", "a PDP OTF output enable has our link's bit", r);
			goto undo;
		}
	}
	ret = csr_rd(c, B_WDMA, V(0) + V_CTRL, &r);		/* csi4:3480-3485 */
	if (ret)
		goto undo;
	if (r & V_DMA_ENABLE) {
		ret = csr_refuse(c, "arm", "WDMA VC0 DMA_ENABLE already set", r);
		goto undo;
	}
	ret = csr_link_reset(c);				/* csi4:2192-2217 */
	if (ret)
		goto undo;
	if (mode == ARM_SENSOR) {
		ret = phy_power_on(c->phy);			/* the DCPHY port's power-on */
		if (ret)
			goto undo;
		c->phy_on = true;
	}
	/* csi_dma_attach, csi4:80-140 -> v8c:564-577, 1036-1067 */
	for (v = 0; v < 4 && !ret; v++)
		ret = csr_wr(c, B_WDMA, V(v) + V_CTRL, 0, "CTRL", "v8c:570") ?:
		      csr_wr(c, B_WDMA, V(v) + V_FCNTSEQ, 0, "FCNTSEQ", "v8c:571") ?:
		      csr_wr(c, B_WDMA, V(v) + V_FRO_FRM, 0, "FRO_FRM", "v8c:572") ?:
		      csr_rmw(c, B_WDMA, C_FRO_INT_FRAME_NUM, GENMASK(4 * v + 3, 4 * v), 0,
			      "FRO_FRAME_NUM_CHv", "v8c:1036-1067");
	ret = ret ?:
	      csr_wr(c, lk, L_FRM_CNT_CH0, 0, "FRM_CNT_CH0", "csi4:2800, v8c:38-43") ?:
	      csr_rd(c, lk, L_FRM_CNT_CH0, &r) ?:
	      /* csi_s_fro, csi4:43-78 -> v8c:911-926 */
	      csr_rmw(c, B_WCMN, M_FRO_CSIS_MODE, FRO_CSIS_SEL | FRO_CSIS_MODE_BIT,
		      FIELD_PREP(FRO_CSIS_SEL, c->wdma), "FRO_CSIS_SEL|FRO_CSIS_MODE",
		      "v8c:911-926");
	if (ret)
		goto undo;
	/* the FRO flag enables, v8c:1669-1676: stock writes 0 into fields that reset to 0 */
	ret = csr_rd(c, B_FRO, 0x004, &r);
	if (!ret && (r & (GENMASK(3, 0) | GENMASK(11, 8))))
		ret = csr_rmw(c, B_FRO, 0x004, GENMASK(3, 0) | GENMASK(11, 8), 0,
			      "pdp/cstat_path_normal_flag_en", "v8c:1669-1676");
	ret = ret ?:
	      csr_wr(c, B_SYSREG, S_FRAME_ID_EN(c->link), 0, "CSISn_FRAME_ID_EN",
		     "chain:1314-1320") ?:
	      /* csi_request_irq's masks, csi4:2572-2631 -> v8c:412-442, 1266-1281 */
	      csr_wr(c, lk, L_INT_MSK0, CSIS_IRQ_MASK0, "INT_MSK0", "v8c:412-442") ?:
	      csr_wr(c, lk, L_INT_MSK1, CSIS_IRQ_MASK1, "INT_MSK1", "v8h:55") ?:
	      csr_wr(c, lk, L_DBG_INTR_MSK, 0xff00, "DBG_INTR_MSK", "v8c:437") ?:
	      csr_wr(c, B_WDMA, C_INT_ENABLE, CSIS_DMA_IRQ_MASK, "INT_ENABLE", "v8c:1266-1281");
	if (ret)
		goto undo;
	if (mode == ARM_SENSOR) {
		ret = csis_phy_set(c);				/* csi4:2881 */
		if (ret)
			goto undo;
	}
	/* lanes and controls, csi4:2894-2898 -> v8c:84-181 */
	if (c->cphy)		/* v8c:90-108, stock's "TO DO" C-PHY table */
		dat = c->lanes == 3 ? 0xf : 0x3;
	else			/* v8c:110-131 */
		dat = GENMASK(c->lanes - 1, 0);
	ret = csr_rmw(c, lk, L_CMN_CTRL, CMN_LANE_NUMBER, FIELD_PREP(CMN_LANE_NUMBER, c->lanes - 1),
		      "LANE_NUMBER", "v8c:84-88") ?:
	      csr_rmw(c, lk, L_PHY_CMN_CTRL, PHY_ENABLE_DAT, FIELD_PREP(PHY_ENABLE_DAT, dat),
		      "ENABLE_DAT", "v8c:90-136") ?:
	      csr_rmw(c, lk, L_CMN_CTRL, CMN_INTERLEAVE, FIELD_PREP(CMN_INTERLEAVE, c->lcfg.interleave),
		      "INTERLEAVE_MODE", "v8c:144-148") ?:
	      csr_rmw(c, lk, L_DBG_OPTION, DBG_PIXEL_ALIGN_EN, DBG_PIXEL_ALIGN_EN, "PIXEL_ALIGN_EN",
		      "v8c:170-173") ?:
	      csr_rmw(c, lk, L_LRTE_CONFIG, LRTE_EPD_EN, c->lcfg.lrte ? LRTE_EPD_EN : 0, "EPD_EN",
		      "v8c:174-177") ?:
	      csr_rmw(c, lk, L_CMN_CTRL, CMN_DESCRAMBLE, c->descramble ? CMN_DESCRAMBLE : 0,
		      "DESCRAMBLE_EN", "v8c:178-181");
	/* the ISP channels, csi4:2899-2921 -> csi_hw_s_config v8c:190-228 (channel 0 alone
	 * for CSI_MODE_CH0_ONLY, csi4:2900-2905) */
	for (i = 0; i < c->n_isp && !ret; i++) {
		const struct csr_isp_ch *x = &c->isp[i];
		u32 cfg = FIELD_PREP(GENMASK(20, 16), x->map) | FIELD_PREP(GENMASK(15, 14), x->par) |
			  FIELD_PREP(GENMASK(13, 12), 3) | FIELD_PREP(GENMASK(7, 2), x->dt & 0x3f);

		ret = csr_rmw(c, lk, L_ISP_CONFIG(i), ISP_CFG_MASK, cfg, "ISP_CONFIG_CHx",
			      "v8c:206-214") ?:
		      csr_wr(c, lk, L_ISP_RESOL(i), x->h << 16 | x->w, "ISP_RESOL_CHx",
			     "v8c:216-219");
	}
	if (ret)
		goto undo;
	/* csi_s_config_dma, csi4:834-986: path select, then DMA config (csi4:850-863) */
	ret = csr_wr(c, B_SYSREG, S_WDMA_MUX(c->wdma), c->link, "WDMA mux = csi_ch",
		     "csi4:850-863") ?:
	      csr_rmw(c, B_WCMN, M_DMA_CFG(c->wdma), CFG_VOTF_EN_CH0 | CFG_BUSINFO, 0,
		      "VOTF_EN_CH0|BUSINFO", "v8c:888-909") ?:
	      csr_rmw(c, B_WDMA, V(0) + V_FMT, V_FMT_DIM | V_FMT_DATAFORMAT, c->fmt, "FMT",
		      "v8c:352-355") ?:
	      csr_wr(c, B_WDMA, V(0) + V_RESOL, c->height << 16 | ALIGN(c->width, 8), "RESOL",
		     "v8c:357-362") ?:
	      csr_rmw(c, B_WDMA, C_SBWC_CTRL, GENMASK(2, 0), 0, "SBWC_ENABLE", "v8c:399-401") ?:
	      csr_wr(c, B_WDMA, V(0) + V_STRIDE, c->stride, "STRIDE", "v8c:404-406") ?:
	      csr_rmw(c, B_WDMA, C_DATA_CTRL, BIT(0), 0, "DMA_INPUT_PATH_CH0", "v8c:1325-1354");
	/*
	 * The side channels written to memory, the same loop's later VCs (csi4:880-984):
	 * vOTF off, csi_hw_s_config_dma with a VC_TAILPDAF's SBGGR16 (csi4:893-900: 2D,
	 * U10BIT_UNPACK_MSB_ZERO for RAW10_POTF, v8c:255-302), csi_hw_s_config_dma_cmn
	 * nothing for VC2-3 (v8c:1336-1349). Their slots and DMA enables follow at the
	 * first frame start, as stock's (csis_side_arm).
	 */
	for (i = 0; i < c->n_side && !ret; i++) {
		const struct csr_side_dma *d = &c->side[i];
		unsigned int k;

		ret = csr_rmw(c, B_WCMN, M_DMA_CFG(c->wdma), CFG_VOTF_EN_CH(d->ch) | CFG_BUSINFO, 0,
			      "VOTF_EN_CHn|BUSINFO", "v8c:888-909") ?:
		      csr_rmw(c, B_WDMA, V(d->ch) + V_FMT, V_FMT_DIM | V_FMT_DATAFORMAT,
			      WDMA_FMT_U10_UNPACK, "FMT", "v8c:352-355") ?:
		      csr_wr(c, B_WDMA, V(d->ch) + V_RESOL, d->h << 16 | ALIGN(d->w, 8), "RESOL",
			     "v8c:357-362") ?:
		      csr_wr(c, B_WDMA, V(d->ch) + V_STRIDE, d->stride, "STRIDE", "v8c:404-406");
		for (k = d->nbuf; k < NSLOTS && !ret; k++)	/* not stock: as VC0's other slots */
			ret = __csr_wr(c, B_WDMA, V(d->ch) + V_ADDR(k), ~0u, (u32)c->scratch_addr, true,
				       "ADDRn", "");
	}
	if (ret)
		goto undo;
	/* csi_s_buffer, csi4:3478-3491 -> csi_hw_s_dma_addr v8c:617-628 */
	ret = csr_wr(c, B_WDMA, V(0) + V_ADDR(0), (u32)first, "ADDR1", "v8c:617-628");
	for (i = 1; i < NSLOTS && !ret; i++)	/* not stock: the scratch frame, see the header */
		ret = __csr_wr(c, B_WDMA, V(0) + V_ADDR(i), ~0u, (u32)c->scratch_addr, true, "ADDRn", "");
	ret = ret ?:
	      csr_rd(c, B_WDMA, V(0) + V_FCNTSEQ, &r) ?:
	      csr_wr(c, B_WDMA, V(0) + V_FCNTSEQ, r | BIT(0), "FCNTSEQ |= slot 0", "v8c:622-627") ?:
	      csr_rmw(c, B_WDMA, V(0) + V_CTRL, V_DMA_ENABLE, V_DMA_ENABLE, "DMA_ENABLE",
		      "v8c:725-731");
	if (ret)
		goto undo;
	if (mode == ARM_SENSOR) {
		/* csi_hw_enable, v8c:1069-1099 (stock skips it for the test pattern, csi4:3033) */
		ret = csr_wr(c, lk, L_UPD_SDW, 0xffffffff, "UPDATE_SHADOW", "v8c:1072-1073") ?:
		      csr_rmw(c, lk, L_CMN_CTRL, CMN_PHY_SEL, c->cphy ? CMN_PHY_SEL : 0,
			      "PHY_SEL", "v8c:1076-1082") ?:
		      csr_rmw(c, lk, L_PHY_CMN_CTRL, PHY_ENABLE_CLK, PHY_ENABLE_CLK, "ENABLE_CLK",
			      "v8c:1085-1086") ?:
		      csr_rmw(c, lk, L_CMN_CTRL, CMN_QCHANNEL_EN, 0, "QCHANNEL_EN", "v8c:1090-1091") ?:
		      csr_rmw(c, lk, L_CMN_CTRL, CMN_CSI_EN, CMN_CSI_EN, "CSI_EN", "v8c:1095-1096");
		if (ret)
			goto undo;
	}
	dev_info(c->dev, "started (%s): link %u, port csi%u, WDMA%u VC0, first buffer %pad, stride %u, %u side channel%s to memory\n",
		 mode == ARM_SENSOR ? "sensor" : "test pattern", c->link, c->port, c->wdma, &first,
		 c->stride, c->n_side, c->n_side == 1 ? "" : "s");
	return 0;
undo:
	dev_err(c->dev, "stream start failed (%d): undoing\n", ret);
	csis_hw_stop(c, "start failed");
	return ret;
}

/* csi_stream_off, csi4:3075-3221, after the sensor stream-off */
static int csis_hw_stop(struct csr *c, const char *why)
{
	int lk = B_LINK0 + c->link, v, ret, err = 0;
	unsigned long end;
	u32 r = 0, votf;

	if (!c->armed)
		return 0;
	dev_info(c->dev, "stream stop (%s)\n", why);
	/* the pattern generator off first, v8c:882-886 */
	if (!csr_rd(c, B_WCMN, M_TP_ON, &r) && (r & TP_TESTPATTERN))
		err |= csr_rmw(c, B_WCMN, M_TP_ON, TP_TESTPATTERN, 0, "TESTPATTERN", "v8c:882-886");
	/* csi_hw_disable, v8c:1104-1117 (csi4:3123) */
	err |= csr_rmw(c, lk, L_PHY_CMN_CTRL, PHY_ENABLE_CLK, 0, "ENABLE_CLK", "v8c:1104-1105");
	err |= csr_rmw(c, lk, L_PHY_CMN_CTRL, PHY_ENABLE_DAT, 0, "ENABLE_DAT", "v8c:1106-1107");
	err |= csr_rmw(c, lk, L_CMN_CTRL, CMN_CSI_EN, 0, "CSI_EN", "v8c:1110-1111");
	err |= csr_rmw(c, lk, L_CMN_CTRL, CMN_QCHANNEL_EN, CMN_QCHANNEL_EN, "QCHANNEL_EN",
		       "v8c:1114-1117");
	err |= csr_link_reset(c);				/* csi4:3125 */
	/* csi4:3138-3157 */
	for (v = 0; v < 4; v++) {
		err |= csr_rmw(c, B_WDMA, V(v) + V_CTRL, V_DMA_ENABLE, 0, "DMA_ENABLE", "csi4:3144");
		err |= csr_wr(c, B_WDMA, V(v) + V_CTRL, 0, "CTRL", "v8c:570");
		err |= csr_wr(c, B_WDMA, V(v) + V_FCNTSEQ, 0, "FCNTSEQ", "v8c:571");
		err |= csr_wr(c, B_WDMA, V(v) + V_FRO_FRM, 0, "FRO_FRM", "v8c:572");
	}
	err |= csr_rmw(c, B_WDMA, C_CMN_CTRL, DMA_ABORT_REQ, DMA_ABORT_REQ, "DMA_ABORT_REQ",
		       "csi4:3157");
	/* ABORT_DONE, CSI_WAIT_ABORT_TIMEOUT = HZ/4 (csi4:3161-3165, is-device-csi.h:22) */
	end = jiffies + msecs_to_jiffies(250);
	do {
		ret = csr_w1c(c, B_WDMA, C_INT_SRC, &r);
		if (ret || (r & DMA_ABORT_DONE))
			break;
		usleep_range(POLL_US, 2 * POLL_US);
	} while (time_before(jiffies, end));
	dev_info(c->dev, "P WDMA INT_SRC ABORT_DONE: %s (last %08x) (csi4:3161-3165)\n",
		 r & DMA_ABORT_DONE ? "yes" : "NO, after 250 ms (stock only logs)", r);
	if (!csr_rd(c, B_WDMA, C_CMN_CTRL, &r))		/* open question 3 */
		dev_info(c->dev, "R WDMA CMN_CTRL after the abort: %08x (DMA_ABORT_REQ %s)\n", r,
			 r & DMA_ABORT_REQ ? "still 1" : "self-cleared");
	/* every VC this stream used, csi4:3168-3186 */
	votf = CFG_VOTF_EN_CH0 | CFG_BUSINFO;
	for (v = 0; v < c->n_side; v++)
		votf |= CFG_VOTF_EN_CH(c->side[v].ch);
	err |= csr_rmw(c, B_WCMN, M_DMA_CFG(c->wdma), votf, 0, "VOTF_EN_CHn|BUSINFO", "csi4:3168-3186");
	err |= csr_wr(c, B_SYSREG, S_WDMA_MUX(c->wdma), MUX_DISCONNECTED, "WDMA mux", "csi4:3189-3193");
	err |= csr_wr(c, B_WDMA, C_INT_ENABLE, 0, "INT_ENABLE", "v8c:1266-1281");
	err |= csr_wr(c, lk, L_INT_MSK0, 0, "INT_MSK0", "v8c:430-437");
	err |= csr_wr(c, lk, L_INT_MSK1, 0, "INT_MSK1", "v8c:430-437");
	err |= csr_wr(c, lk, L_DBG_INTR_MSK, 0xff00, "DBG_INTR_MSK", "v8c:437");
	if (c->phy_on) {					/* csi4:3254 */
		err |= phy_power_off(c->phy);
		c->phy_on = false;
	}
	/*
	 * csi_s_power(0)'s "For safe power-off: IP processing = 0" for the last user
	 * (csi4:2245-2249), with the common block's clock still on, BEFORE this link's clock goes:
	 * stock's runtime suspend calls the CSIS s_power(0), then the sensor's GPIO off, then
	 * iclk_off (is-device-sensor_v2.c:3960-3982).
	 */
	if (c->common_held)
		err |= csis_common_put(c);
	err |= csr_qch_req(c, B_CMU_CSIS, 0x3038 + 4 * c->link, &c->req_link_qch, false,
			   "QCH_MIPI_PHY_LINK_WRAP");		/* iclk:136-145 */
	c->armed = ARM_NONE;
	dev_info(c->dev, "stopped%s\n", err ? " WITH ERRORS (see above)" : "");
	return err ? -EIO : 0;
}

/* ------------------------------------------------------------ survey and power */

static int csr_survey(struct csr *c)
{
	static const struct { u8 b; u16 off; const char *name; } rd[] = {
		{ B_CMU_CSIS, 0x2058, "GATE RSTNSYNC_CLK_CSIS_DCPHY" },
		{ B_CMU_CSIS, 0x2074, "GATE SYSREG_CSIS_PCLK" },
		{ B_CMU_CSIS, 0x3060, "QCH SYSREG_CSIS" },
		{ B_CMU_ALLCSIS, 0x2018, "GATE CSIS_PDP_ACLK_DMA" },
		{ B_CMU_ALLCSIS, 0x3044, "QCH CSIS_PDP_DMA" },
		{ B_CMU_ALLCSIS, 0x20dc, "GATE SYSMMU_D0_CSIS_S1" },
		{ B_CMU_ALLCSIS, 0x30e8, "QCH SYSMMU_D0_CSIS_S1" },
		{ B_CMU_ALLCSIS, 0x20e4, "GATE SYSMMU_D1_CSIS_S1" },
		{ B_CMU_ALLCSIS, 0x30f0, "QCH SYSMMU_D1_CSIS_S1" },
		{ B_SYSREG, 0x180, "POWER_FAIL_DETECT" },
		{ B_SYSREG, S_PHY_CON, "MIPI_PHY_CON" },
		{ B_SYSREG, 0x490, "CSIS_PDP_SC_CON8 (WDMA4 mux)" },
		{ B_SYSREG, 0x510, "PDP0 mux" }, { B_SYSREG, 0x514, "PDP1 mux" },
		{ B_SYSREG, 0x518, "PDP2 mux" }, { B_SYSREG, 0x51c, "PDP3 mux" },
		{ B_SYSREG, 0x520, "WDMA0 mux" }, { B_SYSREG, 0x524, "WDMA1 mux" },
		{ B_SYSREG, 0x528, "WDMA2 mux" }, { B_SYSREG, 0x52c, "WDMA3 mux" },
		{ B_SYSREG, 0x530, "PDP0 en" }, { B_SYSREG, 0x534, "PDP1 en" },
		{ B_SYSREG, 0x538, "PDP2 en" }, { B_SYSREG, 0x53c, "PDP3 en" },
		{ B_WCMN, M_DMA_CTRL, "CSIS_CMN_DMA_CTRL" },
		{ B_WCMN, M_TP_ON, "TEST_PATTERN_ON" }, { B_WCMN, M_TP_CTRL, "TEST_PATTERN_CTRL" },
		{ B_WCMN, M_TP_SIZE, "TEST_PATTERN_SIZE" },
		{ B_WCMN, 0x02c, "DMA_CFG_CSIS0" }, { B_WCMN, 0x030, "DMA_CFG_CSIS1" },
		{ B_WCMN, 0x034, "DMA_CFG_CSIS2" }, { B_WCMN, 0x038, "DMA_CFG_CSIS3" },
		{ B_WCMN, 0x03c, "DMA_CFG_CSIS4" }, { B_WCMN, M_FRO_CSIS_MODE, "FRO_CSIS_MODE" },
		{ B_WCMN, 0x080, "SECURITY0" }, { B_WCMN, 0x084, "SECURITY1" },
		{ B_WCMN, 0x088, "SECURITY2" }, { B_WCMN, 0x08c, "SECURITY3" },
		{ B_WCMN, 0x090, "SECURITY4" }, { B_WCMN, 0x094, "SECURITY5" },
		{ B_WCMN, 0x098, "SECURITY6" }, { B_WCMN, 0x09c, "SECURITY7" },
		{ B_WCMN, M_QURGENT_EN, "QURGENT_EN" }, { B_WCMN, M_OVERFLOW_EN, "OVERFLOW_INT_ENABLE" },
		{ B_WCMN, M_OVERFLOW_SRC, "OVERFLOW_INT_SRC" }, { B_WCMN, M_DEBUG_EN, "DEBUG_EN" },
		{ B_WDMA, C_DATA_CTRL, "DATA_CTRL" }, { B_WDMA, C_INT_ENABLE, "INT_ENABLE" },
		{ B_WDMA, C_INT_SRC, "INT_SRC" }, { B_WDMA, C_CMN_CTRL, "CMN_CTRL" },
		{ B_WDMA, V_CTRL, "VC0 CTRL" }, { B_WDMA, V_FMT, "VC0 FMT" },
		{ B_WDMA, V_ADDR(0), "VC0 ADDR1" }, { B_WDMA, V_ACT_CTRL, "VC0 ACT_CTRL" },
		{ B_WDMA, V_RESOL, "VC0 RESOL" }, { B_WDMA, V_FCNTSEQ, "VC0 FCNTSEQ" },
		{ B_FRO, 0x004, "FRO flag enables" },
		/* SysMMU-v8, non-secure base: mainline v5-v7 layout (CTRL 0, CFG 4,
		 * STATUS 8, VERSION 0x34, VM0 CTRL 0x8000); open question 1 */
		{ B_SMMU0, 0x000, "CTRL" }, { B_SMMU0, 0x004, "CFG" }, { B_SMMU0, 0x008, "STATUS" },
		{ B_SMMU0, 0x034, "VERSION" }, { B_SMMU0, 0x8000, "VM0 CTRL" },
		{ B_SMMU1, 0x000, "CTRL" }, { B_SMMU1, 0x004, "CFG" }, { B_SMMU1, 0x008, "STATUS" },
		{ B_SMMU1, 0x034, "VERSION" }, { B_SMMU1, 0x8000, "VM0 CTRL" },
	};
	unsigned int i, p;
	int ret;
	u32 v;

	for (p = 0; p < 4; p++)
		dev_info(c->dev, "as found: PMU+%04x port csi%u power gating %08x\n", PMU_PG(p), p,
			 csr_pmu_rd(c, PMU_PG(p)));
	dev_info(c->dev, "as found: PMU+%04x MIPI_DCPHY_CONFIGURATION %08x\n", PMU_DCPHY_CONFIG,
		 csr_pmu_rd(c, PMU_DCPHY_CONFIG));
	for (i = 0; i < NLINKS; i++) {
		struct csr_clk clk[3];
		unsigned int j, n = csr_clks(c, B_LINK0 + i, clk);

		for (j = 0; j < n; j++) {
			ret = csr_rd(c, clk[j].cmu, clk[j].off, &v);
			if (ret)
				return ret;
			dev_info(c->dev, "as found: %s+%04x %s %s %08x\n", c->m[clk[j].cmu].name,
				 clk[j].off, csr_link_names[i], clk[j].name, v);
		}
	}
	for (i = 0; i < ARRAY_SIZE(rd); i++) {
		u32 off = rd[i].off + (rd[i].b == B_WDMA && rd[i].off < C_BASE ? V(0) : 0);

		ret = csr_rd(c, rd[i].b, off, &v);
		if (ret)
			return ret;
		dev_info(c->dev, "as found: %s+%04x %s %08x\n", c->m[rd[i].b].name, off,
			 rd[i].name, v);
	}
	for (i = 0; i < NLINKS; i++) {
		ret = csr_rd(c, B_LINK0 + i, L_CMN_CTRL, &v);
		if (ret)
			return ret;
		dev_info(c->dev, "as found: %s+0004 CMN_CTRL %08x\n", csr_link_names[i], v);
	}
	ret = csr_rd(c, B_LINK0 + c->link, L_VERSION, &v);
	if (!ret)
		dev_info(c->dev, "as found: %s+0000 CSIS_VERSION %08x\n", csr_link_names[c->link], v);
	return ret;
}

static int csr_get_power(struct csr *c)
{
	struct device_node *np = of_parse_phandle(c->dev->of_node, "vibeos,cam-power", 0);
	struct platform_device *pd;

	if (!np)
		return -EINVAL;
	pd = of_find_device_by_node(np);
	of_node_put(np);
	if (!pd)
		return -EPROBE_DEFER;
	c->power = &pd->dev;
	device_lock(c->power);
	if (!c->power->driver || !try_module_get(c->power->driver->owner)) {
		device_unlock(c->power);
		put_device(c->power);
		return dev_err_probe(c->dev, -EPROBE_DEFER, "exynos2200-cam-power not bound\n");
	}
	c->power_owner = c->power->driver->owner;
	device_unlock(c->power);
	/* stateless: deleted here at unbind; the module reference keeps the supplier */
	c->power_link = device_link_add(c->dev, c->power, DL_FLAG_STATELESS);
	if (!c->power_link) {
		module_put(c->power_owner);
		put_device(c->power);
		return -EINVAL;
	}
	return 0;
}

static void csr_put_power(struct csr *c)
{
	if (!c->power)
		return;
	device_link_del(c->power_link);
	module_put(c->power_owner);
	put_device(c->power);
	c->power = NULL;
}


/* ------------------------------------------------------------ shared blocks */

/* csi_s_power's WDMA module reference, csi4:2233-2249: IP processing on for the first
 * user, off for the last (stock counts sensor opens; here streams) */
static int csis_common_get(struct csr *c)
{
	int ret = 0;

	mutex_lock(&csis_glock);
	if (!csis_g.users) {
		/* the common block's clock (iclk:96-123), then IP processing = 1 (csi4:2240-2244) */
		ret = csr_qch_req(c, B_CMU_ALLCSIS, 0x3044, &csis_g.req_dma_qch, true,
				  "QCH_CSIS_PDP_DMA");
		c->mod_on = false;
		ret = ret ?: csr_mod_on(c);
		if (ret && csis_g.req_dma_qch)
			csr_qch_req(c, B_CMU_ALLCSIS, 0x3044, &csis_g.req_dma_qch, false,
				    "QCH_CSIS_PDP_DMA");
	}
	if (!ret) {
		csis_g.users++;
		c->common_held = true;
	}
	mutex_unlock(&csis_glock);
	return ret;
}

static int csis_common_put(struct csr *c)
{
	int ret = 0;

	mutex_lock(&csis_glock);
	c->common_held = false;
	if (!WARN_ON(!csis_g.users) && !--csis_g.users) {
		c->mod_on = true;	/* whoever turned it on: off with the last user */
		ret = csr_mod_off(c);
		/* then the common block's clock request, if one was made (iclk:136-145) */
		ret |= csr_qch_req(c, B_CMU_ALLCSIS, 0x3044, &csis_g.req_dma_qch, false,
				   "QCH_CSIS_PDP_DMA");
	}
	mutex_unlock(&csis_glock);
	return ret;
}

/* the pattern generator, csi_hw_s_dma_common_pattern_enable v8c:811-886 (csi4:2334-2365),
 * as exynos2200-csis-raw's capture */
static int csis_tpg(struct csr *c, bool on)
{
	u32 clk_mhz = 533, vvalid, vblank;

	if (!on)
		return csr_rmw(c, B_WCMN, M_TP_ON, TP_TESTPATTERN, 0, "TESTPATTERN", "v8c:882-886");
	vvalid = c->width * c->height / (clk_mhz * 2);
	vblank = 1000000 / c->tpg_fps > vvalid ? 1000000 / c->tpg_fps - vvalid : 1000;
	return csr_rmw(c, B_WCMN, M_TP_CTRL, GENMASK(23, 0), 0x14 << 16 | 0xff << 8 | 0x28,
		       "VTOHBLANK|HBLANK|HTOVBLANK", "v8c:857-861") ?:
	       csr_rmw(c, B_WCMN, M_TP_SIZE, GENMASK(29, 16) | GENMASK(13, 0),
		       c->height << 16 | c->width / 2, "TP_VSIZE|TP_HSIZE", "v8c:863-866") ?:
	       csr_rmw(c, B_WCMN, M_TP_ON, TP_PPCMODE | TP_VBLANK,
		       TP_PPCMODE | ((vblank * clk_mhz) & TP_VBLANK), "PPCMODE|VBLANK", "v8c:868-871") ?:
	       csr_rmw(c, B_WCMN, M_TP_ON, TP_TESTPATTERN, TP_TESTPATTERN, "TESTPATTERN",
		       "v8c:873-874");
}

/* ------------------------------------------------------------ buffers and interrupts */

/*
 * Under slock. The next frame's buffer into ADDR1 (csi_s_buf_addr, csi4:720-812, slot 0
 * for one buffer a frame), the DMA enable set for it (csi4:3491); with none queued the
 * DMA enable cleared, so that frame is not written (csi4:2033). Both latch at the next
 * WDMA frame start.
 */
static void csis_program_next(struct csr *c)
{
	struct csis_buffer *buf;
	int ret = 0;

	buf = list_first_entry_or_null(&c->queued, struct csis_buffer, list);
	if (buf) {
		ret = __csr_wr(c, B_WDMA, V(0) + V_ADDR(0), ~0u, (u32)buf->addr, true, "ADDR1", "");
		if (!ret && !c->dma_on)
			ret = __csr_wr(c, B_WDMA, V(0) + V_CTRL, V_DMA_ENABLE, V_DMA_ENABLE, true,
				       "DMA_ENABLE", "");
		if (!ret) {
			list_del(&buf->list);
			c->dma_on = true;
			c->next = buf;
			return;
		}
	} else if (c->dma_on) {
		ret = __csr_wr(c, B_WDMA, V(0) + V_CTRL, V_DMA_ENABLE, 0, true, "DMA_ENABLE", "");
		if (!ret)
			c->dma_on = false;
	}
	if (ret)
		c->err_write++;
	c->next = NULL;
}

/*
 * Under slock, at the first frame start: csis_s_vc_dma_multibuf (csi4:368-406, called
 * from every frame start and done once a stream, csi4:633-634). Each side buffer into
 * its slot with its FCNTSEQ bit (csi_hw_s_dma_addr, v8c:617-628), the VC's DMA enable
 * (csi_hw_s_output_dma, v8c:725-731).
 */
static void csis_side_arm(struct csr *c)
{
	unsigned int i, k;
	u32 r;

	for (i = 0; i < c->n_side; i++) {
		const struct csr_side_dma *d = &c->side[i];

		for (k = 0; k < d->nbuf; k++) {
			dma_addr_t a = c->side_addr + d->offset + k * d->frame;

			if (__csr_wr(c, B_WDMA, V(d->ch) + V_ADDR(k), ~0u, (u32)a, true, "ADDRn", "") ||
			    csr_rd(c, B_WDMA, V(d->ch) + V_FCNTSEQ, &r) ||
			    __csr_wr(c, B_WDMA, V(d->ch) + V_FCNTSEQ, ~0u, r | BIT(k), true, "FCNTSEQ", "") ||
			    __csr_wr(c, B_WDMA, V(d->ch) + V_CTRL, V_DMA_ENABLE, V_DMA_ENABLE, true,
				     "DMA_ENABLE", "")) {
				c->err_write++;
				return;
			}
		}
	}
}

static void csis_restore_link_irqs(struct csr *c)
{
	int lk = B_LINK0 + c->link;

	if (__csr_wr(c, lk, L_INT_MSK0, ~0u, CSIS_IRQ_MASK0, true, "INT_MSK0", "") ||
	    __csr_wr(c, lk, L_INT_MSK1, ~0u, CSIS_IRQ_MASK1, true, "INT_MSK1", ""))
		c->err_write++;
}

/* csi4:1880-2050: frame end completes the buffer, frame start moves to the next */
static irqreturn_t csis_dma_irq(int irq, void *data)
{
	struct csr *c = data;
	struct csis_buffer *buf;
	u32 src = 0;
	int v;

	spin_lock(&c->slock);
	if (csr_w1c(c, B_WDMA, C_INT_SRC, &src)) {
		/* refused by the hard check: nothing can clear it */
		disable_irq_nosync(irq);
		c->dma_dead = true;
		spin_unlock(&c->slock);
		return IRQ_HANDLED;
	}
	if (!src) {
		spin_unlock(&c->slock);
		return IRQ_NONE;
	}
	if (src & DMA_ERRORS) {
		c->err_dma++;
		c->last_dma_err = src;
		c->frame_err = true;
	}
	if (src & DMA_SIDE_ERRORS) {
		c->err_side++;
		c->last_side_err = src;
	}
	for (v = 1; v < 4; v++)		/* the side channels' frames: counted */
		if (src & DMA_FEND(v))
			c->cnt_side_fe[v]++;
	/* an end and the following start in one interrupt: the end first */
	if (src & DMA_FEND(0)) {
		c->cnt_fe++;
		buf = c->active;
		c->active = NULL;
		if (buf) {
			buf->vb.vb2_buf.timestamp = ktime_get_ns();
			buf->vb.sequence = c->sequence;
			buf->vb.field = V4L2_FIELD_NONE;
			vb2_buffer_done(&buf->vb.vb2_buf,
					c->frame_err ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
		}
		c->frame_err = false;
		c->sequence++;
	}
	if (src & DMA_FSTART(0)) {
		c->cnt_fs++;
		if (c->active) {	/* no end for the last frame: back to the queue */
			list_add(&c->active->list, &c->queued);
			c->cnt_lost_fe++;
		}
		c->active = c->next;
		if (!c->active)
			c->cnt_drop++;
		if (c->streaming)
			csis_program_next(c);
		if (c->streaming && c->side_pending) {
			csis_side_arm(c);
			c->side_pending = false;
		}
		if (c->burst >= CSIS_ERR_BURST)
			csis_restore_link_irqs(c);
		c->burst = 0;
	}
	spin_unlock(&c->slock);
	return IRQ_HANDLED;
}

/* the link's sources: counted and cleared (frame start/end are taken from the WDMA) */
static irqreturn_t csis_link_irq(int irq, void *data)
{
	struct csr *c = data;
	int lk = B_LINK0 + c->link;
	u32 s0 = 0, s1 = 0, fs = 0, fe = 0;

	spin_lock(&c->slock);
	if (csr_w1c(c, lk, L_INT_SRC0, &s0) || csr_w1c(c, lk, L_INT_SRC1, &s1) ||
	    csr_w1c(c, lk, L_FS_INT_SRC, &fs) || csr_w1c(c, lk, L_FE_INT_SRC, &fe)) {
		disable_irq_nosync(irq);
		c->link_dead = true;
		spin_unlock(&c->slock);
		return IRQ_HANDLED;
	}
	if (!s0 && !s1 && !fs && !fe) {
		spin_unlock(&c->slock);
		return IRQ_NONE;
	}
	c->cnt_link++;
	c->seen_src0 |= s0;
	c->seen_src1 |= s1;
	/* not stock: a source that keeps firing (a FIFO overflow) is masked until the next
	 * frame start, so it cannot starve the CPU */
	if (++c->burst == CSIS_ERR_BURST &&
	    (__csr_wr(c, lk, L_INT_MSK0, ~0u, 0, true, "INT_MSK0", "") ||
	     __csr_wr(c, lk, L_INT_MSK1, ~0u, 0, true, "INT_MSK1", "")))
		c->err_write++;
	spin_unlock(&c->slock);
	return IRQ_HANDLED;
}

/* ------------------------------------------------------------ videobuf2 */

static int csis_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			    unsigned int *nplanes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	struct csr *c = vb2_get_drv_priv(vq);

	if (*nplanes)
		return sizes[0] < c->pix.sizeimage ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = c->pix.sizeimage;
	return 0;
}

static int csis_buf_prepare(struct vb2_buffer *vb)
{
	struct csr *c = vb2_get_drv_priv(vb->vb2_queue);
	dma_addr_t addr = vb2_dma_contig_plane_dma_addr(vb, 0);

	if (vb2_plane_size(vb, 0) < c->pix.sizeimage)
		return -EINVAL;
	if (upper_32_bits(addr + c->pix.sizeimage - 1))	/* 32-bit WDMA addresses */
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, c->pix.sizeimage);
	to_csis_buffer(to_vb2_v4l2_buffer(vb))->addr = addr;
	return 0;
}

static void csis_buf_queue(struct vb2_buffer *vb)
{
	struct csr *c = vb2_get_drv_priv(vb->vb2_queue);
	struct csis_buffer *buf = to_csis_buffer(to_vb2_v4l2_buffer(vb));
	unsigned long flags;

	spin_lock_irqsave(&c->slock, flags);
	list_add_tail(&buf->list, &c->queued);
	/* the DMA was off for want of a buffer: this one takes the next frame */
	if (c->streaming && !c->next)
		csis_program_next(c);
	spin_unlock_irqrestore(&c->slock, flags);
}

static void csis_return_buffers(struct csr *c, enum vb2_buffer_state state)
{
	struct csis_buffer *buf, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&c->slock, flags);
	if (c->active)
		list_add_tail(&c->active->list, &c->queued);
	if (c->next)
		list_add_tail(&c->next->list, &c->queued);
	c->active = NULL;
	c->next = NULL;
	list_for_each_entry_safe(buf, tmp, &c->queued, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&c->slock, flags);
}

/* the scratch frame and the side channels' buffers */
static void csis_free_scratch(struct csr *c)
{
	if (c->scratch)
		dma_free_attrs(c->dev, c->scratch_size, c->scratch, c->scratch_addr,
			       DMA_ATTR_NO_KERNEL_MAPPING);
	c->scratch = NULL;
	if (c->side_mem)
		dma_free_attrs(c->dev, c->side_size, c->side_mem, c->side_addr,
			       DMA_ATTR_NO_KERNEL_MAPPING);
	c->side_mem = NULL;
}

/* the stream's PHY rate from the sensor, for phy_configure's hs_clk_rate (in Hz); the PHY
 * provider turns it into stock's timing (phy:22-71 and the settle table) */
static int csis_stream_timing(struct csr *c)
{
	struct media_pad *spad = &c->sensor->entity.pads[c->sensor_pad];
	s64 freq;

	if (c->cphy) {
		/*
		 * C-PHY: the rate is symbols a second per trio, the LINK_FREQ control of the
		 * S22's C-PHY sensor drivers (or the pixel rate at 16 bits in 7 symbols). The
		 * lane enable is v8c:90-108's table (the same in every Samsung CSIS release,
		 * notes/research-cphy-pdaf.txt).
		 */
		freq = v4l2_get_link_freq(spad, c->cfmt->bpp * 7, 16 * c->lanes);
		if (freq < 0) {
			dev_err(c->dev, "no link frequency from the sensor (%lld)\n", freq);
			return freq;
		}
		c->phy_rate = freq;
		return 0;
	}
	freq = v4l2_get_link_freq(spad, c->cfmt->bpp, 2 * c->lanes);
	if (freq < 0) {
		dev_err(c->dev, "no link frequency from the sensor (%lld)\n", freq);
		return freq;
	}
	c->phy_rate = freq * 2;		/* D-PHY: two bits a clock */
	return 0;
}

/*
 * The stream's link: the sensor's current mode as stock's sensor DT gives it
 * (core.command EXYNOS2200_CSIS_LINK_CFG, include/media/exynos2200-csis.h), or, from a
 * sensor that does not answer and for the test pattern, the node's interleave and LRTE
 * with channels 1-3 taking VC1-3 with no data type (stock's front mode12,
 * module_imx374.dtsi:195-202). VC0 the image into ISP channel 0 (csi4:2908-2920).
 */
static int csis_stream_layout(struct csr *c)
{
	struct exynos2200_csis_link_cfg *l = &c->lcfg;
	unsigned int i, seen = 0;
	size_t off = 0, side_max = 0;
	bool from_sensor = false;
	int ret = -ENOIOCTLCMD;

	c->width = c->pix.width;
	c->height = c->pix.height;
	c->fmt = c->cfmt->wfmt;
	c->stride = c->pix.bytesperline;
	c->n_side = 0;
	c->side_size = 0;

	memset(l, 0, sizeof(*l));
	if (!c->use_tpg)
		ret = v4l2_subdev_call(c->sensor, core, command, EXYNOS2200_CSIS_LINK_CFG, l);
	if (ret == -ENOIOCTLCMD) {
		memset(l, 0, sizeof(*l));
		l->interleave = c->interleave;
		l->lrte = c->lrte;
	} else if (ret) {
		dev_err(c->dev, "the sensor's link configuration: %d\n", ret);
		return ret;
	} else {
		from_sensor = true;
	}
	if (l->interleave > EXYNOS2200_CSIS_MODE_VC_DT || l->n_side > EXYNOS2200_CSIS_MAX_SIDE) {
		dev_err(c->dev, "sensor link configuration: interleave %u, %u side channels\n",
			l->interleave, l->n_side);
		return -EINVAL;
	}

	c->isp[0] = (struct csr_isp_ch){ 0, c->cfmt->dt, c->width, c->height, 0 };
	for (i = 1; i < 4; i++)
		c->isp[i] = (struct csr_isp_ch){ i, 0, 0, 0, 0 };
	c->n_isp = l->interleave == EXYNOS2200_CSIS_MODE_CH0_ONLY ? 1 : 4;

	for (i = 0; i < l->n_side; i++) {
		const struct exynos2200_csis_side_ch *x = &l->side[i];
		struct csr_side_dma *d;

		if (x->isp_ch < 1 || x->isp_ch > 3 || (seen & BIT(x->isp_ch)) || x->vc > 3 ||
		    x->dt > 0x3f || x->parallel > 3 || x->width > CSIS_MAX_WH ||
		    x->height > CSIS_MAX_WH) {
			dev_err(c->dev, "sensor side channel %u: ISP channel %u, VC%u, DT %#x, parallel %u, %ux%u\n",
				i, x->isp_ch, x->vc, x->dt, x->parallel, x->width, x->height);
			return -EINVAL;
		}
		seen |= BIT(x->isp_ch);
		c->isp[x->isp_ch] = (struct csr_isp_ch){ x->vc, x->dt, x->width, x->height,
							 x->parallel };
		dev_info(c->dev, "side channel: ISP channel %u <- VC%u DT %#x %ux%u parallel %u%s\n",
			 x->isp_ch, x->vc, x->dt, x->width, x->height, x->parallel,
			 !x->to_memory ? "" : tail_pdaf ? ", to memory" : ", to memory but tail_pdaf=0");
		if (!x->to_memory || !tail_pdaf)
			continue;
		/*
		 * Stock's VC_TAILPDAF: RAW10 written unpacked (csi4:893-900), on the WDMA VC of
		 * the channel's number; every S22 mode has it on channel 2. Channel 1 would
		 * also need DMA_INPUT_PATH_CH1 (v8c:1336-1349): refused, as any other format.
		 */
		if (x->dt != MIPI_CSI2_DT_RAW10 || x->isp_ch < 2 || !x->width || !x->height) {
			dev_err(c->dev, "side channel %u to memory: not a RAW10 tail PDAF on channel 2-3\n",
				i);
			return -EINVAL;
		}
		d = &c->side[c->n_side++];
		d->ch = x->isp_ch;
		d->w = x->width;
		d->h = x->height;
		d->stride = ALIGN(x->width * 2, 32);		/* is-hw-common-dma.c:772-790 */
		d->nbuf = l->fps <= 30 ? 3 : 8;			/* csi4:3379-3383 */
		d->frame = (size_t)d->stride * d->h;
		d->offset = off;
		off += d->nbuf * d->frame;
		side_max = max(side_max, d->frame);
	}
	c->side_size = PAGE_ALIGN(off);
	c->scratch_size = PAGE_ALIGN(max_t(size_t, c->pix.sizeimage, side_max));
	dev_info(c->dev, "link: %s, interleave %u, LRTE %s, %u fps, %u ISP channel%s, %u side channel%s to memory (%zu bytes)\n",
		 from_sensor ? "the sensor's mode" : "the node's defaults", l->interleave,
		 str_on_off(l->lrte), l->fps, c->n_isp, c->n_isp == 1 ? "" : "s", c->n_side,
		 c->n_side == 1 ? "" : "s", c->side_size);
	return 0;
}

/* both interrupts off and their handlers done; one a handler turned off itself is
 * left at the same depth as the other, for the next stream's enable_irq */
static void csis_irqs_off(struct csr *c)
{
	disable_irq(c->irq_link);
	disable_irq(c->irq_dma);
	if (READ_ONCE(c->link_dead))
		enable_irq(c->irq_link);
	if (READ_ONCE(c->dma_dead))
		enable_irq(c->irq_dma);
}

static int csis_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct csr *c = vb2_get_drv_priv(vq);
	struct csis_buffer *first;
	unsigned long flags;
	int ret;

	c->use_tpg = tpg;
	ret = video_device_pipeline_alloc_start(&c->vdev);
	if (ret)
		goto err_return;
	if (!c->use_tpg) {
		ret = csis_stream_timing(c);
		if (ret)
			goto err_pipe;
	}
	ret = csis_stream_layout(c);
	if (ret)
		goto err_pipe;
	if (c->use_tpg && c->width % 8) {	/* exynos2200-csis-raw's rule for the pattern */
		dev_err(c->dev, "the test pattern needs a width a multiple of 8\n");
		ret = -EINVAL;
		goto err_pipe;
	}

	c->scratch = dma_alloc_attrs(c->dev, c->scratch_size, &c->scratch_addr, GFP_KERNEL,
				     DMA_ATTR_NO_KERNEL_MAPPING);
	if (!c->scratch || upper_32_bits(c->scratch_addr + c->scratch_size - 1)) {
		dev_err(c->dev, "no scratch frame of %zu bytes below 4 GiB\n", c->scratch_size);
		ret = -ENOMEM;
		goto err_scratch;
	}
	if (c->side_size) {
		c->side_mem = dma_alloc_attrs(c->dev, c->side_size, &c->side_addr, GFP_KERNEL,
					      DMA_ATTR_NO_KERNEL_MAPPING);
		if (!c->side_mem || upper_32_bits(c->side_addr + c->side_size - 1)) {
			dev_err(c->dev, "no %zu bytes below 4 GiB for the side channels (tail_pdaf=0 leaves them out)\n",
				c->side_size);
			ret = -ENOMEM;
			goto err_scratch;
		}
	}

	spin_lock_irqsave(&c->slock, flags);
	c->sequence = 0;
	c->cnt_fs = c->cnt_fe = c->cnt_drop = c->cnt_lost_fe = 0;
	c->cnt_link = c->burst = c->err_dma = c->err_write = 0;
	c->seen_src0 = c->seen_src1 = c->last_dma_err = 0;
	memset(c->cnt_side_fe, 0, sizeof(c->cnt_side_fe));
	c->err_side = c->last_side_err = 0;
	c->side_pending = c->n_side > 0;
	c->link_dead = c->dma_dead = false;
	c->frame_err = false;
	c->active = NULL;
	first = list_first_entry_or_null(&c->queued, struct csis_buffer, list);
	if (first)
		list_del(&first->list);
	c->next = first;
	c->dma_on = !!first;
	spin_unlock_irqrestore(&c->slock, flags);
	if (!first) {
		ret = -EINVAL;
		goto err_scratch;
	}

	dev_info(c->dev, "stream: %ux%u %p4cc, %s%lu %s\n",
		 c->width, c->height, &c->pix.pixelformat, c->use_tpg ? "test pattern, " : "",
		 c->phy_rate, c->cphy ? "symbols/s a trio" : "bits/s a lane");
	ret = csis_hw_start(c, c->use_tpg ? ARM_TPG : ARM_SENSOR, first->addr);
	if (ret)
		goto err_scratch;

	spin_lock_irqsave(&c->slock, flags);
	c->streaming = true;
	spin_unlock_irqrestore(&c->slock, flags);
	enable_irq(c->irq_dma);
	enable_irq(c->irq_link);

	/* stock: the CSIS stream on before the sensor's (is-device-sensor_v2.c) */
	ret = c->use_tpg ? csis_tpg(c, true) :
		    v4l2_subdev_enable_streams(c->sensor, c->sensor_pad, BIT(0));
	if (ret) {
		dev_err(c->dev, "%s on failed: %d\n", c->use_tpg ? "test pattern" : "sensor stream", ret);
		goto err_hw;
	}
	return 0;

err_hw:
	spin_lock_irqsave(&c->slock, flags);
	c->streaming = false;
	spin_unlock_irqrestore(&c->slock, flags);
	csis_irqs_off(c);
	csis_hw_stop(c, "start failed");
err_scratch:
	csis_free_scratch(c);
err_pipe:
	video_device_pipeline_stop(&c->vdev);
err_return:
	csis_return_buffers(c, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void csis_stop_streaming(struct vb2_queue *vq)
{
	struct csr *c = vb2_get_drv_priv(vq);
	unsigned long flags;

	spin_lock_irqsave(&c->slock, flags);
	c->streaming = false;
	spin_unlock_irqrestore(&c->slock, flags);
	/* stock: the sensor stream off first, then csi_stream_off (csi4:3075-3221) */
	if (c->use_tpg)
		csis_tpg(c, false);
	else
		v4l2_subdev_disable_streams(c->sensor, c->sensor_pad, BIT(0));
	csis_irqs_off(c);
	csis_hw_stop(c, "stream off");

	dev_info(c->dev, "stream: %u frames, %u WDMA frame starts, %u ends, %u without a buffer, %u without an end, %u link interrupts (SRC0 %08x SRC1 %08x), %u DMA errors (last %08x), side frame ends VC1 %u VC2 %u VC3 %u, %u side errors (last %08x), %u failed writes%s\n",
		 c->sequence, c->cnt_fs, c->cnt_fe, c->cnt_drop, c->cnt_lost_fe, c->cnt_link,
		 c->seen_src0, c->seen_src1, c->err_dma, c->last_dma_err, c->cnt_side_fe[1],
		 c->cnt_side_fe[2], c->cnt_side_fe[3], c->err_side, c->last_side_err, c->err_write,
		 c->link_dead || c->dma_dead ? ", AN INTERRUPT WAS REFUSED BY THE HARD CHECK" : "");
	csis_return_buffers(c, VB2_BUF_STATE_ERROR);
	csis_free_scratch(c);
	video_device_pipeline_stop(&c->vdev);
}

static const struct vb2_ops csis_vb2_ops = {
	.queue_setup		= csis_queue_setup,
	.buf_prepare		= csis_buf_prepare,
	.buf_queue		= csis_buf_queue,
	.start_streaming	= csis_start_streaming,
	.stop_streaming		= csis_stop_streaming,
};

/* ------------------------------------------------------------ video node */

static const struct csis_format *csis_find_code(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(csis_formats); i++)
		if (csis_formats[i].code == code)
			return &csis_formats[i];
	return NULL;
}

static const struct csis_format *csis_find_fourcc(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(csis_formats); i++)
		if (csis_formats[i].fourcc == fourcc)
			return &csis_formats[i];
	return NULL;
}

/*
 * The width a multiple of CSIS_W_STEP. The stride is 256-byte aligned, more than stock's 32
 * (v8c:292-302, 404-406, is-hw-common-dma.c:772-790; STRIDE is a free register): the S22's
 * GPU (radeonsi) imports only linear dma-bufs with a 256-byte aligned pitch
 * (s22u-mainline NOTES.md 2026-11-26), and the frames go to its debayer zero-copy.
 */
#define CSIS_STRIDE_ALIGN	256
static void csis_fill_pix(struct v4l2_pix_format *pix, const struct csis_format *fmt)
{
	pix->width = clamp_t(u32, round_down(pix->width, CSIS_W_STEP), CSIS_MIN_W,
			     round_down(CSIS_MAX_WH, CSIS_W_STEP));
	pix->height = clamp_t(u32, pix->height, CSIS_MIN_H, CSIS_MAX_WH);
	pix->pixelformat = fmt->fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = ALIGN(pix->width * 2, CSIS_STRIDE_ALIGN);
	pix->sizeimage = pix->bytesperline * pix->height;
	pix->colorspace = V4L2_COLORSPACE_RAW;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	pix->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int csis_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, CSIS_DRV_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Exynos2200 CSIS", sizeof(cap->card));
	return 0;
}

static int csis_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	unsigned int i, n = 0;

	for (i = 0; i < ARRAY_SIZE(csis_formats); i++) {
		if (f->mbus_code && csis_formats[i].code != f->mbus_code)
			continue;
		if (n++ == f->index) {
			f->pixelformat = csis_formats[i].fourcc;
			return 0;
		}
	}
	return -EINVAL;
}

static int csis_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct csr *c = video_drvdata(file);

	f->fmt.pix = c->pix;
	return 0;
}

static int csis_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	const struct csis_format *fmt = csis_find_fourcc(f->fmt.pix.pixelformat);

	csis_fill_pix(&f->fmt.pix, fmt ?: &csis_formats[0]);
	return 0;
}

static int csis_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct csr *c = video_drvdata(file);

	if (vb2_is_busy(&c->queue))
		return -EBUSY;
	csis_try_fmt(file, fh, f);
	c->pix = f->fmt.pix;
	c->cfmt = csis_find_fourcc(c->pix.pixelformat);
	return 0;
}

static int csis_enum_framesizes(struct file *file, void *fh, struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index || !csis_find_fourcc(fsize->pixel_format))
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = CSIS_MIN_W;
	fsize->stepwise.max_width = CSIS_MAX_WH;
	fsize->stepwise.step_width = CSIS_W_STEP;
	fsize->stepwise.min_height = CSIS_MIN_H;
	fsize->stepwise.max_height = CSIS_MAX_WH;
	fsize->stepwise.step_height = 1;
	return 0;
}

/* cacheable MMAP buffers on request: libcamera's software ISP reads every frame on
 * the CPU (as exynos9810-csis) */
static int csis_reqbufs(struct file *file, void *fh, struct v4l2_requestbuffers *p)
{
	if (p->memory == V4L2_MEMORY_MMAP)
		p->flags |= V4L2_MEMORY_FLAG_NON_COHERENT;
	return vb2_ioctl_reqbufs(file, fh, p);
}

static int csis_create_bufs(struct file *file, void *fh, struct v4l2_create_buffers *p)
{
	if (p->memory == V4L2_MEMORY_MMAP)
		p->flags |= V4L2_MEMORY_FLAG_NON_COHERENT;
	return vb2_ioctl_create_bufs(file, fh, p);
}

static const struct v4l2_ioctl_ops csis_ioctl_ops = {
	.vidioc_querycap		= csis_querycap,
	.vidioc_enum_fmt_vid_cap	= csis_enum_fmt,
	.vidioc_g_fmt_vid_cap		= csis_g_fmt,
	.vidioc_s_fmt_vid_cap		= csis_s_fmt,
	.vidioc_try_fmt_vid_cap		= csis_try_fmt,
	.vidioc_enum_framesizes		= csis_enum_framesizes,
	.vidioc_reqbufs			= csis_reqbufs,
	.vidioc_create_bufs		= csis_create_bufs,
	.vidioc_prepare_buf		= vb2_ioctl_prepare_buf,
	.vidioc_querybuf		= vb2_ioctl_querybuf,
	.vidioc_qbuf			= vb2_ioctl_qbuf,
	.vidioc_dqbuf			= vb2_ioctl_dqbuf,
	.vidioc_expbuf			= vb2_ioctl_expbuf,
	.vidioc_streamon		= vb2_ioctl_streamon,
	.vidioc_streamoff		= vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations csis_fops = {
	.owner		= THIS_MODULE,
	.open		= v4l2_fh_open,
	.release	= vb2_fop_release,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= vb2_fop_mmap,
	.poll		= vb2_fop_poll,
};

static int csis_link_validate(struct media_link *link)
{
	struct csr *c = container_of(link->sink->entity, struct csr, vdev.entity);
	struct v4l2_subdev_format sfmt = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.pad = link->source->index,
	};
	const struct csis_format *fmt;
	int ret;

	ret = v4l2_subdev_call_state_active(c->sensor, pad, get_fmt, &sfmt);
	if (ret)
		return ret;
	fmt = csis_find_code(sfmt.format.code);
	if (!fmt || fmt != c->cfmt || sfmt.format.width != c->pix.width ||
	    sfmt.format.height != c->pix.height) {
		dev_dbg(c->dev, "sensor %ux%u %04x, video node %ux%u %p4cc\n",
			sfmt.format.width, sfmt.format.height, sfmt.format.code,
			c->pix.width, c->pix.height, &c->pix.pixelformat);
		return -EPIPE;
	}
	return 0;
}

static const struct media_entity_operations csis_entity_ops = {
	.link_validate = csis_link_validate,
};

/* ------------------------------------------------------------ sensor binding */

static int csis_notify_bound(struct v4l2_async_notifier *n, struct v4l2_subdev *sd,
			     struct v4l2_async_connection *asc)
{
	struct csr *c = container_of(n, struct csr, notifier);
	int pad;

	pad = media_entity_get_fwnode_pad(&sd->entity, asc->match.fwnode, MEDIA_PAD_FL_SOURCE);
	if (pad < 0)
		return pad;
	c->sensor = sd;
	c->sensor_pad = pad;
	return media_create_pad_link(&sd->entity, pad, &c->vdev.entity, 0,
				     MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
}

static int csis_notify_complete(struct v4l2_async_notifier *n)
{
	struct csr *c = container_of(n, struct csr, notifier);
	int ret;

	ret = v4l2_device_register_subdev_nodes(&c->v4l2_dev);
	if (ret)
		return ret;
	return media_device_register(&c->mdev);
}

static const struct v4l2_async_notifier_operations csis_notify_ops = {
	.bound		= csis_notify_bound,
	.complete	= csis_notify_complete,
};

static int csis_parse_endpoint(struct csr *c)
{
	struct v4l2_fwnode_endpoint vep = {
		.bus_type = c->cphy ? V4L2_MBUS_CSI2_CPHY : V4L2_MBUS_CSI2_DPHY,
	};
	struct v4l2_async_connection *asc;
	struct fwnode_handle *ep;
	int ret;

	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(c->dev), 0, 0, FWNODE_GRAPH_ENDPOINT_NEXT);
	if (!ep)
		return dev_err_probe(c->dev, -ENODEV, "no endpoint\n");
	ret = v4l2_fwnode_endpoint_parse(ep, &vep);
	if (ret) {
		fwnode_handle_put(ep);
		return dev_err_probe(c->dev, ret, "bad endpoint\n");
	}
	c->lanes = vep.bus.mipi_csi2.num_data_lanes;
	if (!c->lanes || c->lanes > (c->cphy ? 3 : 4)) {
		fwnode_handle_put(ep);
		return dev_err_probe(c->dev, -EINVAL, "%u data lanes\n", c->lanes);
	}
	asc = v4l2_async_nf_add_fwnode_remote(&c->notifier, ep, struct v4l2_async_connection);
	fwnode_handle_put(ep);
	return PTR_ERR_OR_ZERO(asc);
}

/* ------------------------------------------------------------ probe */

static int csis_of(struct csr *c)
{
	struct device_node *np = c->dev->of_node;
	struct of_phandle_args pa;
	int idx;

	if (of_property_read_u32(np, "vibeos,link", &c->link) || c->link > 3 ||
	    of_property_read_u32(np, "vibeos,wdma", &c->wdma) || c->wdma > 3 ||
	    of_property_read_u32(np, "vibeos,interleave", &c->interleave) || c->interleave > 3)
		return -EINVAL;
	/* the "csis" PHY's cells, <port setfile> of phy-exynos2200-dcphy: the port must be
	 * the link's, CSISn <- port csin (live DT phys, dt:7452/14380/3394/27059); setfile 0
	 * is "dphy", 1 "cphy-gn3" and 2 "cphy-2la", so C-PHY for 1 and 2 */
	idx = of_property_match_string(np, "phy-names", "csis");
	if (idx < 0 || of_parse_phandle_with_args(np, "phys", "#phy-cells", idx, &pa))
		return -EINVAL;
	of_node_put(pa.np);
	if (pa.args_count != 2 || pa.args[0] != c->link || pa.args[1] > 2)
		return -EINVAL;
	c->port = pa.args[0];
	c->setfile = pa.args[1];
	c->cphy = c->setfile != 0;
	c->lrte = of_property_read_bool(np, "vibeos,lrte");
	c->descramble = of_property_read_bool(np, "vibeos,descramble");
	c->tpg_fps = 30;
	return 0;
}

static int csis_register_video(struct csr *c)
{
	struct video_device *vdev = &c->vdev;
	struct vb2_queue *q = &c->queue;
	int ret;

	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = c;
	q->buf_struct_size = sizeof(struct csis_buffer);
	q->ops = &csis_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &c->lock;
	q->min_queued_buffers = 1;
	q->dev = c->dev;
	q->allow_cache_hints = 1;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	c->vpad.flags = MEDIA_PAD_FL_SINK | MEDIA_PAD_FL_MUST_CONNECT;
	vdev->entity.ops = &csis_entity_ops;
	ret = media_entity_pads_init(&vdev->entity, 1, &c->vpad);
	if (ret)
		return ret;

	snprintf(vdev->name, sizeof(vdev->name), "exynos2200-csis%u", c->link);
	vdev->fops = &csis_fops;
	vdev->ioctl_ops = &csis_ioctl_ops;
	vdev->v4l2_dev = &c->v4l2_dev;
	vdev->queue = q;
	vdev->lock = &c->lock;
	vdev->release = video_device_release_empty;
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING | V4L2_CAP_IO_MC;
	video_set_drvdata(vdev, c);
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		media_entity_cleanup(&vdev->entity);
	return ret;
}

static int csis_first_open(struct csr *c)
{
	unsigned int i;
	int ret = 0;

	mutex_lock(&csis_glock);
	if (!csis_g.first_open_done) {
		ret = csr_rd(c, B_CMU_ALLCSIS, 0x3044, &csis_g.qch_dma_found);
		/* once after the power-on: stock's first resource open (is-resourcemgr.c:1950-1966) */
		for (i = 0; i < NLINKS && !ret; i++)
			ret = csr_rmw(c, B_LINK0 + i, L_CMN_CTRL, CMN_QCHANNEL_EN, CMN_QCHANNEL_EN,
				      "QCHANNEL_EN", "chain:1470-1490");
		for (i = 0; i < 5 && !ret; i++)
			ret = csr_wr(c, B_SYSREG, S_WDMA_MUX(i), MUX_DISCONNECTED, "WDMAn mux",
				     "dma:105-118");
		csis_g.first_open_done = !ret;
	}
	if (!ret)
		csis_g.bound++;
	mutex_unlock(&csis_glock);
	return ret;
}

static void csis_last_close(struct csr *c)
{
	unsigned int i;
	u32 v;

	mutex_lock(&csis_glock);
	if (!WARN_ON(!csis_g.bound) && !--csis_g.bound) {
		/*
		 * Read only, before ALLCSIS can go off (stock powers the domains off after
		 * csi_s_power(0) and every stream off: csi4:2245-2249, v8c:1104-1117): every link
		 * CSI_EN 0 and QCHANNEL_EN 1, the WDMA common block IP_PROCESSING 0, the clocks
		 * as found. A line with NOT READY FOR POWER-OFF stops the kit before the power-off.
		 */
		for (i = 0; i < NLINKS; i++) {
			if (csr_rd(c, B_LINK0 + i, L_CMN_CTRL, &v)) {
				dev_info(c->dev, "%s CMN_CTRL refused: NOT READY FOR POWER-OFF\n",
					 csr_link_names[i]);
				continue;
			}
			dev_info(c->dev, "%s CMN_CTRL %08x%s\n", csr_link_names[i], v,
				 (v & CMN_CSI_EN) || !(v & CMN_QCHANNEL_EN) ?
				 " NOT READY FOR POWER-OFF" : "");
		}
		if (csr_rd(c, B_WCMN, M_DMA_CTRL, &v))
			dev_info(c->dev, "WDMA common DMA_CTRL refused: NOT READY FOR POWER-OFF\n");
		else
			dev_info(c->dev, "WDMA common DMA_CTRL %08x%s\n", v,
				 v & (M_IP_PROCESSING | M_SW_RESET) ? " NOT READY FOR POWER-OFF" : "");
		if (!csr_rd(c, B_CMU_ALLCSIS, 0x3044, &v))
			dev_info(c->dev, "CMU_ALLCSIS+3044 QCH_CSIS_PDP_DMA %08x (as found %08x)%s\n",
				 v, csis_g.qch_dma_found,
				 v != csis_g.qch_dma_found ? " NOT READY FOR POWER-OFF" : "");
		csis_g.first_open_done = false;	/* the domains may be power-cycled now */
	}
	if (!csr_rd(c, B_CMU_CSIS, 0x3038 + 4 * c->link, &v))
		dev_info(c->dev, "CMU_CSIS+%04x QCH_MIPI_PHY_LINK_WRAP %08x (as found %08x)%s\n",
			 0x3038 + 4 * c->link, v, c->qch_link_found,
			 v != c->qch_link_found ? " NOT READY FOR POWER-OFF" : "");
	mutex_unlock(&csis_glock);
}

static int csis_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	struct csr *c;
	unsigned int i;
	int ret;
	u32 v;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->dev = dev;
	mutex_init(&c->lock);
	spin_lock_init(&c->slock);
	INIT_LIST_HEAD(&c->queued);
	ret = csis_of(c);
	if (ret)
		return dev_err_probe(dev, ret, "bad vibeos,* or phys properties\n");
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != 0x17030000 + 0x10000 * c->link || resource_size(res) != 0x1000)
		return dev_err_probe(dev, -EINVAL, "reg must be CSIS%u's link, %#x size 0x1000\n",
				     c->link, 0x17030000 + 0x10000 * c->link);
	c->pmu = syscon_regmap_lookup_by_phandle(dev->of_node, "samsung,pmu-syscon");
	if (IS_ERR(c->pmu))
		return dev_err_probe(dev, PTR_ERR(c->pmu), "no PMU\n");
	c->phy = devm_phy_get(dev, "csis");
	if (IS_ERR(c->phy))
		return dev_err_probe(dev, PTR_ERR(c->phy), "no DCPHY port (phy-exynos2200-dcphy)\n");

	/* stock's addresses (soc:15474-15830, chain:1474-1477, sfr:19/53/7) */
	for (i = 0; i < NLINKS; i++)
		c->m[B_LINK0 + i] = (typeof(c->m[0])){ csr_link_names[i], 0x17030000 + 0x10000 * i, 0x1000 };
	c->m[B_SYSREG] = (typeof(c->m[0])){ "SYSREG_CSIS", 0x17020000, 0x1000 };
	c->m[B_WCMN] = (typeof(c->m[0])){ "WDMA_CMN", 0x17140000, 0x300 };
	c->m[B_WDMA] = (typeof(c->m[0])){ "WDMA", 0x17141000 + 0x1000 * c->wdma, 0x1000 };
	c->m[B_FRO] = (typeof(c->m[0])){ "FRO", 0x17150050, 0x10 };
	c->m[B_CMU_CSIS] = (typeof(c->m[0])){ "CMU_CSIS", 0x17000000, 0x4000 };
	c->m[B_CMU_ALLCSIS] = (typeof(c->m[0])){ "CMU_ALLCSIS", 0x170e0000, 0x4000 };
	c->m[B_SMMU0] = (typeof(c->m[0])){ "SYSMMU_D0_CSIS", 0x17170000, 0x9000 };
	c->m[B_SMMU1] = (typeof(c->m[0])){ "SYSMMU_D1_CSIS", 0x171a0000, 0x9000 };
	c->m[B_TOP] = (typeof(c->m[0])){ "CMU_TOP", 0x1a320000, 0x3000 };
	for (i = 0; i < B_NR; i++) {
		/* shared with exynos2200-cam-power, the clock driver and the other links */
		c->m[i].va = devm_ioremap(dev, c->m[i].base, c->m[i].size);
		if (!c->m[i].va)
			return -ENOMEM;
	}

	c->irq_link = platform_get_irq_byname(pdev, "csis");
	if (c->irq_link < 0)
		return c->irq_link;
	c->irq_dma = platform_get_irq_byname(pdev, "dma");
	if (c->irq_dma < 0)
		return c->irq_dma;
	/* only while streaming */
	ret = devm_request_irq(dev, c->irq_link, csis_link_irq, IRQF_NO_AUTOEN, dev_name(dev), c) ?:
	      devm_request_irq(dev, c->irq_dma, csis_dma_irq, IRQF_NO_AUTOEN, dev_name(dev), c);
	if (ret)
		return ret;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));	/* is-core.c:1352 */
	if (ret)
		return ret;

	ret = csr_get_power(c);
	if (ret)
		return ret;
	v = csr_pmu_rd(c, PMU_NOCL1C_STATUS) & csr_pmu_rd(c, PMU_CSIS_STATUS) &
	    csr_pmu_rd(c, PMU_ALLCSIS_STATUS);
	if (!(v & PMU_PD_ON)) {
		ret = dev_err_probe(dev, -ENODEV, "NOCL1C/CSIS/ALLCSIS not all on: nothing touched\n");
		goto put;
	}
	ret = csr_survey(c) ?:
	      csr_rd(c, B_CMU_CSIS, 0x3038 + 4 * c->link, &c->qch_link_found);
	if (ret) {
		dev_err(dev, "survey refused (%d): nothing written\n", ret);
		goto put;
	}
	ret = csis_first_open(c);
	if (ret) {
		dev_err(dev, "first-open writes refused (%d)\n", ret);
		goto put;
	}

	c->pix.width = 1824;
	c->pix.height = 1368;
	c->cfmt = &csis_formats[0];
	csis_fill_pix(&c->pix, c->cfmt);

	c->mdev.dev = dev;
	strscpy(c->mdev.model, "Exynos2200 CSIS", sizeof(c->mdev.model));
	media_device_init(&c->mdev);
	c->v4l2_dev.mdev = &c->mdev;
	ret = v4l2_device_register(dev, &c->v4l2_dev);
	if (ret)
		goto err_mdev;
	ret = csis_register_video(c);
	if (ret)
		goto err_v4l2;
	v4l2_async_nf_init(&c->notifier, &c->v4l2_dev);
	c->notifier.ops = &csis_notify_ops;
	ret = csis_parse_endpoint(c);
	if (ret)
		goto err_nf;
	ret = v4l2_async_nf_register(&c->notifier);
	if (ret)
		goto err_nf;
	platform_set_drvdata(pdev, c);
	dev_info(dev, "CSIS%u (port csi%u, setfile %u: %s, %u lanes, interleave %u%s%s) -> WDMA%u, %s\n",
		 c->link, c->port, c->setfile, c->cphy ? "C-PHY" : "D-PHY", c->lanes, c->interleave,
		 c->lrte ? ", LRTE" : "",
		 c->descramble ? ", descramble" : "", c->wdma, video_device_node_name(&c->vdev));
	return 0;

err_nf:
	v4l2_async_nf_cleanup(&c->notifier);
	video_unregister_device(&c->vdev);
	media_entity_cleanup(&c->vdev.entity);
err_v4l2:
	v4l2_device_unregister(&c->v4l2_dev);
err_mdev:
	media_device_cleanup(&c->mdev);
	csis_last_close(c);
put:
	csr_put_power(c);
	return ret;
}

static void csis_remove(struct platform_device *pdev)
{
	struct csr *c = platform_get_drvdata(pdev);

	media_device_unregister(&c->mdev);
	v4l2_async_nf_unregister(&c->notifier);
	v4l2_async_nf_cleanup(&c->notifier);
	video_unregister_device(&c->vdev);
	media_entity_cleanup(&c->vdev.entity);
	v4l2_device_unregister(&c->v4l2_dev);
	media_device_cleanup(&c->mdev);
	mutex_lock(&c->lock);
	csis_hw_stop(c, "unbind");	/* nothing, unless a stream was left on */
	mutex_unlock(&c->lock);
	csis_last_close(c);
	csr_put_power(c);
}

static const struct of_device_id csis_of_match[] = {
	{ .compatible = "vibeos,exynos2200-csis" },
	{ }
};
MODULE_DEVICE_TABLE(of, csis_of_match);

static struct platform_driver csis_driver = {
	.probe = csis_probe,
	.remove = csis_remove,
	.driver = {
		.name = CSIS_DRV_NAME,
		.of_match_table = csis_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(csis_driver);

MODULE_DESCRIPTION("Samsung Exynos2200 MIPI CSI-2 receiver and raw capture");
MODULE_LICENSE("GPL");
