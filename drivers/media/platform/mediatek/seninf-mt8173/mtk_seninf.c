// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT8173 sensor interface (seninf): MIPI CSI-2 receivers, the
 * muxes that feed the capture units, and the sensor master clocks.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include <media/media-device.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#include "mtk_seninf_regs.h"

#define MTK_SENINF_NAME			"mtk-seninf"
#define MTK_SENINF_MODEL		"mt8173-camera"

#define MTK_SENINF_NUM_CSI		3
#define MTK_SENINF_NUM_MUX		4
#define MTK_SENINF_NUM_MCLK		3

enum mtk_seninf_pad {
	MTK_SENINF_PAD_CSI0,
	MTK_SENINF_PAD_CSI1,
	MTK_SENINF_PAD_CSI2,
	MTK_SENINF_PAD_MUX1,
	MTK_SENINF_PAD_MUX2,
	MTK_SENINF_PAD_MUX3,
	MTK_SENINF_PAD_MUX4,
	MTK_SENINF_NUM_PADS,
};

/* Stock settle time for both sensors of the board, in ns */
#define MTK_SENINF_SETTLE_NS		85

/* Stock divider limit (HalSensor::setTgPhase) */
#define MTK_SENINF_MCLK_MAX_DIV		16
/* 24 MHz from the 48 MHz camtg parent */
#define MTK_SENINF_MCLK_DEFAULT_DIV	2

/* Even widths: a mux in two-pixel mode carries pixel pairs */
#define MTK_SENINF_MIN_WIDTH		2
#define MTK_SENINF_MAX_WIDTH		32766
#define MTK_SENINF_MIN_HEIGHT		1
#define MTK_SENINF_MAX_HEIGHT		8191

/*
 * Above this rate of active pixels, in kpixel/s, a mux sends two pixels per
 * clock (stock HalSensor::pixelModeArrange).
 */
#define MTK_SENINF_ONE_PIXEL_MAX_KPIX_RATE	300000

static const char * const mtk_seninf_clk_names[] = {
	"cam_smi", "cam_cam", "sen_tg", "sen_cam", "camtg",
};

static const char * const mtk_seninf_phy_names[MTK_SENINF_NUM_CSI] = {
	"csi0", "csi1", "csi2",
};

struct mtk_seninf_csi_info {
	unsigned int max_lanes;
	unsigned int settle_factor;
	bool cal_sw_ctrl;
};

/*
 * Settle factors 400/346 are the stock per-port scales. Stock skips the
 * calibration software control (CON38 bit 0, CON3C) on CSI1, for a reason
 * that is not known; keep that.
 */
static const struct mtk_seninf_csi_info mtk_seninf_csi_info[MTK_SENINF_NUM_CSI] = {
	{ .max_lanes = 4, .settle_factor = 400, .cal_sw_ctrl = true },
	{ .max_lanes = 4, .settle_factor = 346, .cal_sw_ctrl = false },
	{ .max_lanes = 2, .settle_factor = 346, .cal_sw_ctrl = true },
};

struct mtk_seninf_format {
	u32 code;
	u8 bpp;
};

static const struct mtk_seninf_format mtk_seninf_formats[] = {
	{ MEDIA_BUS_FMT_SBGGR10_1X10, 10 },
	{ MEDIA_BUS_FMT_SGBRG10_1X10, 10 },
	{ MEDIA_BUS_FMT_SGRBG10_1X10, 10 },
	{ MEDIA_BUS_FMT_SRGGB10_1X10, 10 },
};

struct mtk_seninf;

struct mtk_seninf_csi {
	struct phy *phy;
	unsigned int num_lanes;
	unsigned int users;
	struct v4l2_subdev *source;
	u32 source_pad;
};

struct mtk_seninf_mux {
	bool active;
	unsigned int port;
	/* Pixels per clock: reported for the next start, or running; 0: none */
	unsigned int ppc;
};

struct mtk_seninf_mclk {
	struct clk_hw hw;
	struct mtk_seninf *seninf;
	unsigned int id;
	unsigned int div;
	bool prepared;
};

struct mtk_seninf_async {
	struct v4l2_async_connection base;
	unsigned int port;
};

struct mtk_seninf {
	struct device *dev;
	void __iomem *base;
	struct clk_bulk_data clks[ARRAY_SIZE(mtk_seninf_clk_names)];

	/* Serialises read-modify-write of the MCLK registers */
	spinlock_t reg_lock;
	/* Protects csi[], mux[], sink_enabled and src_linked */
	struct mutex lock;

	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct v4l2_subdev sd;
	struct media_pad pads[MTK_SENINF_NUM_PADS];
	struct v4l2_async_notifier notifier;

	struct mtk_seninf_csi csi[MTK_SENINF_NUM_CSI];
	struct mtk_seninf_mux mux[MTK_SENINF_NUM_MUX];
	unsigned long sink_enabled;
	unsigned long src_linked;

	struct mtk_seninf_mclk mclk[MTK_SENINF_NUM_MCLK];
	struct clk_hw_onecell_data *clk_data;

	struct dentry *debugfs;
};

static inline struct mtk_seninf *sd_to_seninf(struct v4l2_subdev *sd)
{
	return container_of(sd, struct mtk_seninf, sd);
}

static inline struct mtk_seninf_mclk *hw_to_mclk(struct clk_hw *hw)
{
	return container_of(hw, struct mtk_seninf_mclk, hw);
}

static inline struct mtk_seninf_async *
to_seninf_async(struct v4l2_async_connection *asc)
{
	return container_of(asc, struct mtk_seninf_async, base);
}

static u32 mtk_seninf_read(struct mtk_seninf *seninf, u32 reg)
{
	return readl(seninf->base + reg);
}

static void mtk_seninf_write(struct mtk_seninf *seninf, u32 reg, u32 val)
{
	writel(val, seninf->base + reg);
}

static void mtk_seninf_rmw(struct mtk_seninf *seninf, u32 reg, u32 clr, u32 set)
{
	u32 val = readl(seninf->base + reg);

	writel((val & ~clr) | set, seninf->base + reg);
}

static u32 mtk_seninf_port_read(struct mtk_seninf *seninf, unsigned int port,
				u32 reg)
{
	return mtk_seninf_read(seninf, SENINF_PORT_REG(port, reg));
}

static void mtk_seninf_port_write(struct mtk_seninf *seninf, unsigned int port,
				  u32 reg, u32 val)
{
	mtk_seninf_write(seninf, SENINF_PORT_REG(port, reg), val);
}

static void mtk_seninf_port_rmw(struct mtk_seninf *seninf, unsigned int port,
				u32 reg, u32 clr, u32 set)
{
	mtk_seninf_rmw(seninf, SENINF_PORT_REG(port, reg), clr, set);
}

/* -----------------------------------------------------------------------------
 * Hardware: CSI-2 receiver and muxes
 */

static const u32 mtk_seninf_hsrx_force[] = {
	SENINF_NCSI2_HSRX_DBG_CLK_LANE,
	SENINF_NCSI2_HSRX_DBG_DATA_LANE(0),
	SENINF_NCSI2_HSRX_DBG_DATA_LANE(1),
	SENINF_NCSI2_HSRX_DBG_DATA_LANE(2),
	SENINF_NCSI2_HSRX_DBG_DATA_LANE(3),
};

static void mtk_seninf_csi_calibrate(struct mtk_seninf *seninf,
				     unsigned int port)
{
	const struct mtk_seninf_csi_info *info = &mtk_seninf_csi_info[port];
	u32 cal44, cal48;
	unsigned int i;

	/* Stock forces the receivers on one lane at a time. */
	for (i = 0; i < ARRAY_SIZE(mtk_seninf_hsrx_force); i++)
		mtk_seninf_port_rmw(seninf, port, SENINF_NCSI2_HSRX_DBG, 0,
				    mtk_seninf_hsrx_force[i]);

	if (info->cal_sw_ctrl) {
		mtk_seninf_port_rmw(seninf, port, MIPI_RX_CON38, 0,
				    MIPI_RX_CON38_CAL_SW_CTRL);
		mtk_seninf_port_write(seninf, port, MIPI_RX_CON3C,
				      MIPI_RX_CON3C_CAL_VAL);
	}

	mtk_seninf_port_rmw(seninf, port, MIPI_RX_CON38, 0,
			    MIPI_RX_CON38_CAL_START);
	fsleep(500);

	cal44 = mtk_seninf_port_read(seninf, port, MIPI_RX_CON44);
	cal48 = mtk_seninf_port_read(seninf, port, MIPI_RX_CON48);

	/* Stock only reports a failed calibration and carries on. */
	if (!(cal44 & MIPI_RX_CON44_CAL_STATUS) ||
	    !(cal48 & MIPI_RX_CON48_CAL_STATUS))
		dev_warn(seninf->dev,
			 "CSI%u offset calibration failed (0x%08x 0x%08x)\n",
			 port, cal44, cal48);
	else
		dev_dbg(seninf->dev, "CSI%u calibration status 0x%08x 0x%08x\n",
			port, cal44, cal48);

	if (info->cal_sw_ctrl)
		mtk_seninf_port_rmw(seninf, port, MIPI_RX_CON38,
				    MIPI_RX_CON38_CAL_SW_CTRL, 0);

	for (i = 0; i < ARRAY_SIZE(mtk_seninf_hsrx_force); i++)
		mtk_seninf_port_rmw(seninf, port, SENINF_NCSI2_HSRX_DBG,
				    mtk_seninf_hsrx_force[i], 0);
}

static void mtk_seninf_mux_reset(struct mtk_seninf *seninf, unsigned int mux)
{
	u32 val = mtk_seninf_port_read(seninf, mux, SENINF_MUX_CTRL);

	mtk_seninf_port_write(seninf, mux, SENINF_MUX_CTRL,
			      val | SENINF_MUX_CTRL_SW_RST);
	mtk_seninf_port_write(seninf, mux, SENINF_MUX_CTRL,
			      val & ~SENINF_MUX_CTRL_SW_RST);
}

static void mtk_seninf_set_ctrl(struct mtk_seninf *seninf, unsigned int n)
{
	mtk_seninf_port_rmw(seninf, n, SENINF_CTRL,
			    SENINF_CTRL_SRC_SEL | SENINF_CTRL_PAD2CAM_DATA_SEL,
			    SENINF_CTRL_SENINF_EN |
			    FIELD_PREP(SENINF_CTRL_SRC_SEL,
				       SENINF_SRC_SEL_NCSI2) |
			    FIELD_PREP(SENINF_CTRL_PAD2CAM_DATA_SEL,
				       SENINF_PAD2CAM_DATA_RAW));
}

static int mtk_seninf_csi_start(struct mtk_seninf *seninf, unsigned int port)
{
	const struct mtk_seninf_csi_info *info = &mtk_seninf_csi_info[port];
	struct mtk_seninf_csi *csi = &seninf->csi[port];
	u32 settle;
	int ret;

	/*
	 * Stock selects the NCSI2 source before the receiver comes up and
	 * again after the calibration.
	 */
	mtk_seninf_set_ctrl(seninf, port);

	ret = phy_power_on(csi->phy);
	if (ret) {
		dev_err(seninf->dev, "CSI%u: PHY power on failed: %d\n",
			port, ret);
		return ret;
	}

	mtk_seninf_csi_calibrate(seninf, port);

	mtk_seninf_set_ctrl(seninf, port);

	/* Manual settle mode, lane enables start from zero. */
	mtk_seninf_port_rmw(seninf, port, SENINF_NCSI2_CTL,
			    SENINF_NCSI2_CTL_HSRX_DET_EN |
			    SENINF_NCSI2_CTL_DATA_LANE_EN |
			    SENINF_NCSI2_CTL_CLOCK_LANE_EN, 0);

	settle = MTK_SENINF_SETTLE_NS * info->settle_factor / 1000;
	mtk_seninf_port_write(seninf, port, SENINF_NCSI2_LNRD_TIMING,
			      FIELD_PREP(SENINF_NCSI2_LNRD_TIMING_DATA_SETTLE,
					 settle));

	/* ED_SEL: both sensors report ECC order 1; bit 26: stock value. */
	mtk_seninf_port_rmw(seninf, port, SENINF_NCSI2_CTL, 0,
			    FIELD_PREP(SENINF_NCSI2_CTL_DATA_LANE_EN,
				       BIT(csi->num_lanes) - 1) |
			    SENINF_NCSI2_CTL_CLOCK_LANE_EN |
			    SENINF_NCSI2_CTL_ED_SEL |
			    SENINF_NCSI2_CTL_BIT26);

	mtk_seninf_port_write(seninf, port, SENINF_NCSI2_INT_EN,
			      SENINF_NCSI2_INT_EN_ALL);

	/* Debug port select of the stock deskew code: DBG_PORT ticks per packet. */
	mtk_seninf_port_write(seninf, port, SENINF_NCSI2_DGB_SEL,
			      SENINF_NCSI2_DGB_SEL_PKT);

	mtk_seninf_mux_reset(seninf, port);

	dev_dbg(seninf->dev, "CSI%u: %u lanes, settle count %u\n",
		port, csi->num_lanes, settle);

	return 0;
}

static void mtk_seninf_csi_stop(struct mtk_seninf *seninf, unsigned int port)
{
	mtk_seninf_port_rmw(seninf, port, SENINF_NCSI2_CTL,
			    SENINF_NCSI2_CTL_DATA_LANE_EN |
			    SENINF_NCSI2_CTL_CLOCK_LANE_EN, 0);
	mtk_seninf_port_rmw(seninf, port, SENINF_CSI2_CTRL,
			    SENINF_CSI2_CTRL_LANE_EN, 0);

	phy_power_off(seninf->csi[port].phy);
}

static void mtk_seninf_mux_config(struct mtk_seninf *seninf, unsigned int mux,
				  unsigned int pixels_per_clock)
{
	u32 val;

	/*
	 * Sync polarities 0: both sensors report active-low syncs and stock
	 * inverts them into these arguments. The FIFO settings do not depend
	 * on the pixel mode (stock setSeninf3MuxCtrl).
	 */
	val = mtk_seninf_port_read(seninf, mux, SENINF_MUX_CTRL);
	val &= SENINF_MUX_CTRL_KEEP;
	val |= SENINF_MUX_CTRL_MUX_EN |
	       FIELD_PREP(SENINF_MUX_CTRL_FIFO_FULL_WR_EN,
			  SENINF_MUX_FIFO_FULL_WR_EN_RAW) |
	       FIELD_PREP(SENINF_MUX_CTRL_FIFO_FLUSH_EN,
			  SENINF_MUX_FIFO_FLUSH_EN_RAW) |
	       FIELD_PREP(SENINF_MUX_CTRL_FIFO_PUSH_EN,
			  SENINF_MUX_FIFO_PUSH_EN_RAW) |
	       FIELD_PREP(SENINF_MUX_CTRL_SRC_SEL, SENINF_SRC_SEL_NCSI2);
	if (pixels_per_clock == 2)
		val |= SENINF_MUX_CTRL_PIX_SEL;
	mtk_seninf_port_write(seninf, mux, SENINF_MUX_CTRL, val);
}

static void mtk_seninf_mux_route(struct mtk_seninf *seninf, unsigned int mux,
				 unsigned int port)
{
	u32 val;

	/*
	 * Whether SENINFn_CTRL also qualifies mux n is unknown; SENINF3_CTRL
	 * is programmed for mux3 as a precaution.
	 * SENINF4 has no CSI-2 receiver and stock never selects NCSI2 on it,
	 * so SENINF4_CTRL is left alone for mux4.
	 */
	if (mux == MTK_SENINF_PAD_MUX3 - MTK_SENINF_PAD_MUX1 && mux != port)
		mtk_seninf_set_ctrl(seninf, mux);

	val = mtk_seninf_read(seninf, SENINF_TOP_MUX_CTRL);
	val &= SENINF_TOP_MUX_CTRL_USED & ~SENINF_TOP_MUX_CTRL_SRC_SEL(mux);
	val |= SENINF_TOP_MUX_CTRL_SRC(mux, port);
	mtk_seninf_write(seninf, SENINF_TOP_MUX_CTRL, val);

	mtk_seninf_mux_reset(seninf, mux);
}

/* -----------------------------------------------------------------------------
 * Routing
 */

/*
 * A capture mux takes its data from a sink pad with an enabled link: the n-th
 * source pad that has a capture unit attached takes the n-th enabled sink, so
 * that two sensors on CSI0 and CSI1 feed mux3 and mux4 respectively, and a
 * single sensor feeds mux3 alone. A mux without a sink is not routed, so the
 * media pipeline of one sensor does not reach (and validate) the idle capture
 * unit. A streaming mux keeps the route it was started with.
 */
static int mtk_seninf_route(struct mtk_seninf *seninf, unsigned int pad)
{
	unsigned int mux = pad - MTK_SENINF_PAD_MUX1;
	unsigned long sinks = seninf->sink_enabled;
	unsigned int idx, port;

	lockdep_assert_held(&seninf->lock);

	if (seninf->mux[mux].active)
		return seninf->mux[mux].port;

	if (!sinks || !(seninf->src_linked & BIT(pad)))
		return -ENOLINK;

	idx = hweight_long(seninf->src_linked & (BIT(pad) - 1));
	for_each_set_bit(port, &sinks, MTK_SENINF_NUM_CSI) {
		if (!idx--)
			return port;
	}

	return -ENOLINK;
}

static void mtk_seninf_propagate_fmt(struct mtk_seninf *seninf,
				     struct v4l2_subdev_state *state)
{
	unsigned int pad;
	int port;

	for (pad = MTK_SENINF_PAD_MUX1; pad < MTK_SENINF_NUM_PADS; pad++) {
		port = mtk_seninf_route(seninf, pad);
		if (port < 0)
			continue;

		*v4l2_subdev_state_get_format(state, pad) =
			*v4l2_subdev_state_get_format(state, port);
	}
}

/* The subdevice feeding a CSI port: the one streaming, else the one linked */
static struct v4l2_subdev *mtk_seninf_csi_source(struct mtk_seninf *seninf,
						 unsigned int port)
{
	struct media_pad *remote;

	lockdep_assert_held(&seninf->lock);

	if (seninf->csi[port].users)
		return seninf->csi[port].source;

	remote = media_pad_remote_pad_first(&seninf->pads[port]);
	if (!remote || !is_media_entity_v4l2_subdev(remote->entity))
		return NULL;

	return media_entity_to_v4l2_subdev(remote->entity);
}

/* -----------------------------------------------------------------------------
 * Pixel mode
 *
 * A mux sends one or two pixels per clock to its capture unit, which has to
 * be set up the same way. Stock decides from the active pixel rate of the
 * sensor (HalSensor::pixelModeArrange, RAW sensors):
 *
 *	(width * height / 1000) * fps > 300000
 *
 * in unsigned integers, fps truncated, width and height being the sensor
 * output size. fps is the highest frame rate of the sensor mode, at the
 * minimum horizontal and vertical blanking: the pixel mode stays for the
 * whole stream while the blanking may change. The decision then depends on
 * the sensor mode and its pixel rate only.
 *
 * Capture units read the mode of a mux with get_mbus_config before they start
 * it. The mux keeps what it reported, and enable_streams refuses to start if
 * the mode changed in between.
 */

static unsigned int mtk_seninf_rate_to_pixels_per_clock(u32 width, u32 height,
							u64 pixel_rate,
							u32 hblank, u32 vblank)
{
	u64 fps = div64_u64(pixel_rate,
			    ((u64)width + hblank) * ((u64)height + vblank));

	return (u64)(width * height / 1000) * fps >
	       MTK_SENINF_ONE_PIXEL_MAX_KPIX_RATE ? 2 : 1;
}

/* Missing blanking controls count as no blanking: the rate is higher */
static u32 mtk_seninf_min_blanking(struct v4l2_subdev *source, u32 id)
{
	struct v4l2_query_ext_ctrl qc = { .id = id };

	if (v4l2_query_ext_ctrl(source->ctrl_handler, &qc))
		return 0;

	return clamp_val(qc.minimum, 0, U32_MAX);
}

static int mtk_seninf_pixels_per_clock(struct mtk_seninf *seninf,
				       struct v4l2_subdev *source,
				       const struct v4l2_mbus_framefmt *fmt)
{
	struct v4l2_ctrl *ctrl;
	u32 hblank, vblank;
	s64 pixel_rate;

	if (!source)
		return -ENOLINK;

	/*
	 * The current value: the control is read-only and follows the sensor
	 * mode and link frequency. Its range is no usable bound.
	 */
	ctrl = v4l2_ctrl_find(source->ctrl_handler, V4L2_CID_PIXEL_RATE);
	if (!ctrl) {
		dev_err(seninf->dev, "%s has no pixel rate control\n",
			source->name);
		return -EPIPE;
	}
	pixel_rate = v4l2_ctrl_g_ctrl_int64(ctrl);

	hblank = mtk_seninf_min_blanking(source, V4L2_CID_HBLANK);
	vblank = mtk_seninf_min_blanking(source, V4L2_CID_VBLANK);

	return mtk_seninf_rate_to_pixels_per_clock(fmt->width, fmt->height,
						    max(pixel_rate, 0),
						    hblank, vblank);
}

/* -----------------------------------------------------------------------------
 * V4L2 subdev
 */

static const struct v4l2_mbus_framefmt mtk_seninf_default_fmt = {
	.code = MEDIA_BUS_FMT_SGRBG10_1X10,
	.width = 2048,
	.height = 1536,
	.field = V4L2_FIELD_NONE,
	.colorspace = V4L2_COLORSPACE_RAW,
	.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT,
	.quantization = V4L2_QUANTIZATION_FULL_RANGE,
	.xfer_func = V4L2_XFER_FUNC_NONE,
};

static const struct mtk_seninf_format *mtk_seninf_find_format(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mtk_seninf_formats); i++) {
		if (mtk_seninf_formats[i].code == code)
			return &mtk_seninf_formats[i];
	}

	return NULL;
}

static void mtk_seninf_fmt_adjust(struct v4l2_mbus_framefmt *fmt)
{
	if (!mtk_seninf_find_format(fmt->code))
		fmt->code = mtk_seninf_default_fmt.code;

	fmt->width = clamp_t(u32, round_down(fmt->width, 2),
			     MTK_SENINF_MIN_WIDTH, MTK_SENINF_MAX_WIDTH);
	fmt->height = clamp_t(u32, fmt->height, MTK_SENINF_MIN_HEIGHT,
			      MTK_SENINF_MAX_HEIGHT);
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int mtk_seninf_init_state(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state)
{
	unsigned int pad;

	for (pad = 0; pad < MTK_SENINF_NUM_PADS; pad++)
		*v4l2_subdev_state_get_format(state, pad) =
			mtk_seninf_default_fmt;

	return 0;
}

static int mtk_seninf_enum_mbus_code(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad >= MTK_SENINF_PAD_MUX1) {
		if (code->index)
			return -EINVAL;

		code->code = v4l2_subdev_state_get_format(state,
							  code->pad)->code;
		return 0;
	}

	if (code->index >= ARRAY_SIZE(mtk_seninf_formats))
		return -EINVAL;

	code->code = mtk_seninf_formats[code->index].code;

	return 0;
}

static int mtk_seninf_enum_frame_size(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *state,
				      struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || !mtk_seninf_find_format(fse->code))
		return -EINVAL;

	fse->min_width = MTK_SENINF_MIN_WIDTH;
	fse->max_width = MTK_SENINF_MAX_WIDTH;
	fse->min_height = MTK_SENINF_MIN_HEIGHT;
	fse->max_height = MTK_SENINF_MAX_HEIGHT;

	return 0;
}

static int mtk_seninf_set_fmt(struct v4l2_subdev *sd,
			      const struct v4l2_subdev_client_info *ci,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_format *fmt)
{
	struct mtk_seninf *seninf = sd_to_seninf(sd);
	int ret = 0;

	/* Source formats follow the routed sink. */
	if (fmt->pad >= MTK_SENINF_PAD_MUX1)
		return v4l2_subdev_get_fmt(sd, state, fmt);

	mutex_lock(&seninf->lock);

	/*
	 * Fixed from pipeline start on: the capture unit may have configured
	 * itself from it already.
	 */
	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    (seninf->csi[fmt->pad].users ||
	     media_pad_is_streaming(&seninf->pads[fmt->pad]))) {
		ret = -EBUSY;
		goto unlock;
	}

	mtk_seninf_fmt_adjust(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;
	mtk_seninf_propagate_fmt(seninf, state);

unlock:
	mutex_unlock(&seninf->lock);
	return ret;
}

static int mtk_seninf_enable_streams(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state, u32 pad,
				     u64 streams_mask)
{
	struct mtk_seninf *seninf = sd_to_seninf(sd);
	unsigned int mux = pad - MTK_SENINF_PAD_MUX1;
	const struct v4l2_mbus_framefmt *sink_fmt, *src_fmt;
	struct v4l2_subdev *source = NULL;
	struct mtk_seninf_csi *csi;
	struct media_pad *remote;
	u32 source_pad = 0;
	int port, ppc, ret;

	mutex_lock(&seninf->lock);

	port = mtk_seninf_route(seninf, pad);
	if (port < 0) {
		dev_err(seninf->dev, "mux%u: no CSI input routed\n", mux + 1);
		ret = -EPIPE;
		goto unlock;
	}
	csi = &seninf->csi[port];

	sink_fmt = v4l2_subdev_state_get_format(state, port);
	src_fmt = v4l2_subdev_state_get_format(state, pad);
	if (sink_fmt->code != src_fmt->code ||
	    sink_fmt->width != src_fmt->width ||
	    sink_fmt->height != src_fmt->height) {
		dev_err(seninf->dev, "mux%u: format differs from CSI%u\n",
			mux + 1, port);
		ret = -EPIPE;
		goto unlock;
	}

	if (!csi->users) {
		remote = media_pad_remote_pad_first(&seninf->pads[port]);
		if (!remote || !is_media_entity_v4l2_subdev(remote->entity)) {
			ret = -ENOLINK;
			goto unlock;
		}
		source = media_entity_to_v4l2_subdev(remote->entity);
		source_pad = remote->index;
	}

	ppc = mtk_seninf_pixels_per_clock(seninf,
					  mtk_seninf_csi_source(seninf, port),
					  sink_fmt);
	if (ppc < 0) {
		ret = ppc;
		goto unlock;
	}

	/* The capture unit is set up for what get_mbus_config reported */
	if (seninf->mux[mux].ppc && seninf->mux[mux].ppc != ppc) {
		dev_err(seninf->dev,
			"mux%u: %u pixel(s) per clock reported, %d now\n",
			mux + 1, seninf->mux[mux].ppc, ppc);
		ret = -EPIPE;
		goto unlock;
	}
	dev_dbg(seninf->dev, "mux%u: CSI%u, %d pixel(s) per clock\n",
		mux + 1, port, ppc);

	ret = pm_runtime_resume_and_get(seninf->dev);
	if (ret)
		goto unlock;

	mtk_seninf_mux_config(seninf, mux, ppc);

	if (!csi->users) {
		/*
		 * Stock powers the sensor and writes its init table, leaving
		 * it in standby, before the receiver and its offset
		 * calibration come up.
		 */
		ret = v4l2_subdev_call(source, video, pre_streamon,
				       V4L2_SUBDEV_PRE_STREAMON_FL_MANUAL_LP);
		if (ret && ret != -ENOIOCTLCMD) {
			dev_err(seninf->dev, "CSI%u: failed to prepare %s: %d\n",
				port, source->name, ret);
			goto err_pm_put;
		}

		ret = mtk_seninf_csi_start(seninf, port);
		if (ret)
			goto err_post_streamoff;
	}

	mtk_seninf_mux_route(seninf, mux, port);

	if (!csi->users) {
		ret = v4l2_subdev_enable_streams(source, source_pad, BIT_ULL(0));
		if (ret) {
			dev_err(seninf->dev,
				"CSI%u: failed to start %s: %d\n", port,
				source->name, ret);
			mtk_seninf_csi_stop(seninf, port);
			goto err_post_streamoff;
		}

		csi->source = source;
		csi->source_pad = source_pad;
	}

	csi->users++;
	seninf->mux[mux].active = true;
	seninf->mux[mux].port = port;
	seninf->mux[mux].ppc = ppc;

	mutex_unlock(&seninf->lock);
	return 0;

err_post_streamoff:
	v4l2_subdev_call(source, video, post_streamoff);
err_pm_put:
	pm_runtime_put(seninf->dev);
unlock:
	/* A report holds for one start only */
	seninf->mux[mux].ppc = 0;
	mutex_unlock(&seninf->lock);
	return ret;
}

/* Stop the sensor and power its receiver down; the muxes keep their users. */
static void mtk_seninf_csi_halt(struct mtk_seninf *seninf, unsigned int port)
{
	struct mtk_seninf_csi *csi = &seninf->csi[port];
	int ret;

	lockdep_assert_held(&seninf->lock);

	ret = v4l2_subdev_disable_streams(csi->source, csi->source_pad,
					  BIT_ULL(0));
	if (ret)
		dev_warn(seninf->dev, "CSI%u: failed to stop %s: %d\n",
			 port, csi->source->name, ret);

	mtk_seninf_csi_stop(seninf, port);
	v4l2_subdev_call(csi->source, video, post_streamoff);
	csi->source = NULL;
}

static int mtk_seninf_disable_streams(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *state, u32 pad,
				      u64 streams_mask)
{
	struct mtk_seninf *seninf = sd_to_seninf(sd);
	unsigned int mux = pad - MTK_SENINF_PAD_MUX1;
	struct mtk_seninf_csi *csi;
	unsigned int port;

	mutex_lock(&seninf->lock);

	if (!seninf->mux[mux].active) {
		mutex_unlock(&seninf->lock);
		return 0;
	}

	port = seninf->mux[mux].port;
	csi = &seninf->csi[port];
	seninf->mux[mux].active = false;
	seninf->mux[mux].ppc = 0;

	/* The source is gone already if the sensor was unbound meanwhile. */
	if (!--csi->users && csi->source)
		mtk_seninf_csi_halt(seninf, port);

	mutex_unlock(&seninf->lock);

	pm_runtime_put(seninf->dev);

	return 0;
}

/*
 * A mux drives a parallel bus to its capture unit: one sample per clock in
 * one-pixel mode, two side by side in two-pixel mode. bus_width tells which:
 * what the mux runs while active, else what its next start will run.
 */
static int mtk_seninf_get_mbus_config(struct v4l2_subdev *sd, unsigned int pad,
				      struct v4l2_mbus_config *cfg)
{
	struct mtk_seninf *seninf = sd_to_seninf(sd);
	const struct mtk_seninf_format *info;
	const struct v4l2_mbus_framefmt *fmt;
	struct v4l2_subdev_state *state;
	struct mtk_seninf_mux *mux;
	struct v4l2_subdev *source;
	int port, ret = 0;

	if (pad < MTK_SENINF_PAD_MUX1)
		return -EINVAL;
	mux = &seninf->mux[pad - MTK_SENINF_PAD_MUX1];

	state = v4l2_subdev_lock_and_get_active_state(sd);
	mutex_lock(&seninf->lock);

	port = mtk_seninf_route(seninf, pad);
	if (port < 0) {
		ret = port;
		goto unlock;
	}

	/* Sink formats always hold one of mtk_seninf_formats */
	fmt = v4l2_subdev_state_get_format(state, port);
	info = mtk_seninf_find_format(fmt->code);

	if (!mux->active) {
		source = mtk_seninf_csi_source(seninf, port);
		ret = mtk_seninf_pixels_per_clock(seninf, source, fmt);
		mux->ppc = max(ret, 0);
		if (ret < 0)
			goto unlock;
		ret = 0;
	}

	*cfg = (struct v4l2_mbus_config) {
		.type = V4L2_MBUS_PARALLEL,
		.bus.parallel.bus_width = mux->ppc * info->bpp,
	};

unlock:
	mutex_unlock(&seninf->lock);
	v4l2_subdev_unlock_state(state);

	return ret;
}

static const struct v4l2_subdev_pad_ops mtk_seninf_pad_ops = {
	.enum_mbus_code = mtk_seninf_enum_mbus_code,
	.enum_frame_size = mtk_seninf_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = mtk_seninf_set_fmt,
	.get_mbus_config = mtk_seninf_get_mbus_config,
	.enable_streams = mtk_seninf_enable_streams,
	.disable_streams = mtk_seninf_disable_streams,
};

static const struct v4l2_subdev_ops mtk_seninf_subdev_ops = {
	.pad = &mtk_seninf_pad_ops,
};

static const struct v4l2_subdev_internal_ops mtk_seninf_internal_ops = {
	.init_state = mtk_seninf_init_state,
};

/* -----------------------------------------------------------------------------
 * Media entity
 */

static int mtk_seninf_link_setup(struct media_entity *entity,
				 const struct media_pad *local,
				 const struct media_pad *remote, u32 flags)
{
	struct v4l2_subdev *sd = media_entity_to_v4l2_subdev(entity);
	struct mtk_seninf *seninf = sd_to_seninf(sd);
	struct v4l2_subdev_state *state;
	struct media_link *link;

	if (!(local->flags & MEDIA_PAD_FL_SINK))
		return 0;

	/* One source per CSI port. */
	if (flags & MEDIA_LNK_FL_ENABLED) {
		list_for_each_entry(link, &entity->links, list) {
			if (link->sink == local && link->source != remote &&
			    (link->flags & MEDIA_LNK_FL_ENABLED))
				return -EBUSY;
		}
	}

	state = v4l2_subdev_lock_and_get_active_state(sd);
	mutex_lock(&seninf->lock);

	if (flags & MEDIA_LNK_FL_ENABLED)
		seninf->sink_enabled |= BIT(local->index);
	else
		seninf->sink_enabled &= ~BIT(local->index);

	mtk_seninf_propagate_fmt(seninf, state);

	mutex_unlock(&seninf->lock);
	v4l2_subdev_unlock_state(state);

	return 0;
}

static bool mtk_seninf_has_pad_interdep(struct media_entity *entity,
					unsigned int pad0, unsigned int pad1)
{
	struct mtk_seninf *seninf =
		sd_to_seninf(media_entity_to_v4l2_subdev(entity));
	unsigned int sink = min(pad0, pad1);
	unsigned int src = max(pad0, pad1);
	bool ret;

	if (sink >= MTK_SENINF_PAD_MUX1 || src < MTK_SENINF_PAD_MUX1)
		return false;

	mutex_lock(&seninf->lock);
	ret = mtk_seninf_route(seninf, src) == sink;
	mutex_unlock(&seninf->lock);

	return ret;
}

static const struct media_entity_operations mtk_seninf_entity_ops = {
	.get_fwnode_pad = v4l2_subdev_get_fwnode_pad_1_to_1,
	.link_setup = mtk_seninf_link_setup,
	.link_validate = v4l2_subdev_link_validate,
	.has_pad_interdep = mtk_seninf_has_pad_interdep,
};

/* -----------------------------------------------------------------------------
 * Async notifier
 */

static int mtk_seninf_notifier_bound(struct v4l2_async_notifier *notifier,
				     struct v4l2_subdev *sd,
				     struct v4l2_async_connection *asc)
{
	struct mtk_seninf *seninf =
		container_of(notifier, struct mtk_seninf, notifier);
	unsigned int port = to_seninf_async(asc)->port;
	struct v4l2_subdev_state *state;
	bool enable = false;
	int pad, ret;

	if (port >= MTK_SENINF_PAD_MUX1) {
		pad = media_entity_get_fwnode_pad(&sd->entity, asc->match.fwnode,
						  MEDIA_PAD_FL_SINK);
		if (pad < 0) {
			dev_err(seninf->dev, "%s: no sink pad for port %u\n",
				sd->name, port);
			return pad;
		}

		ret = media_create_pad_link(&seninf->sd.entity, port,
					    &sd->entity, pad,
					    MEDIA_LNK_FL_ENABLED |
					    MEDIA_LNK_FL_IMMUTABLE);
		if (ret)
			return ret;
	} else {
		pad = media_entity_get_fwnode_pad(&sd->entity, asc->match.fwnode,
						  MEDIA_PAD_FL_SOURCE);
		if (pad < 0) {
			dev_err(seninf->dev, "%s: no source pad for CSI%u\n",
				sd->name, port);
			return pad;
		}

		mutex_lock(&seninf->lock);
		enable = !(seninf->sink_enabled & BIT(port));
		mutex_unlock(&seninf->lock);

		ret = media_create_pad_link(&sd->entity, pad,
					    &seninf->sd.entity, port,
					    enable ? MEDIA_LNK_FL_ENABLED : 0);
		if (ret)
			return ret;
	}

	state = v4l2_subdev_lock_and_get_active_state(&seninf->sd);
	mutex_lock(&seninf->lock);

	if (port >= MTK_SENINF_PAD_MUX1)
		seninf->src_linked |= BIT(port);
	else if (enable)
		seninf->sink_enabled |= BIT(port);

	mtk_seninf_propagate_fmt(seninf, state);

	mutex_unlock(&seninf->lock);
	v4l2_subdev_unlock_state(state);

	dev_dbg(seninf->dev, "bound %s on port %u\n", sd->name, port);

	return 0;
}

static void mtk_seninf_notifier_unbind(struct v4l2_async_notifier *notifier,
				       struct v4l2_subdev *sd,
				       struct v4l2_async_connection *asc)
{
	struct mtk_seninf *seninf =
		container_of(notifier, struct mtk_seninf, notifier);
	unsigned int port = to_seninf_async(asc)->port;
	struct mtk_seninf_csi *csi;

	mutex_lock(&seninf->lock);

	if (port >= MTK_SENINF_PAD_MUX1) {
		seninf->src_linked &= ~BIT(port);
	} else {
		seninf->sink_enabled &= ~BIT(port);

		/* A streaming sensor goes away: stop it while it still exists. */
		csi = &seninf->csi[port];
		if (csi->users && csi->source == sd)
			mtk_seninf_csi_halt(seninf, port);
	}

	mutex_unlock(&seninf->lock);
}

static int mtk_seninf_notifier_complete(struct v4l2_async_notifier *notifier)
{
	struct mtk_seninf *seninf =
		container_of(notifier, struct mtk_seninf, notifier);
	int ret;

	ret = v4l2_device_register_subdev_nodes(&seninf->v4l2_dev);
	if (ret)
		return ret;

	if (media_devnode_is_registered(seninf->mdev.devnode))
		return 0;

	return media_device_register(&seninf->mdev);
}

static const struct v4l2_async_notifier_operations mtk_seninf_notifier_ops = {
	.bound = mtk_seninf_notifier_bound,
	.unbind = mtk_seninf_notifier_unbind,
	.complete = mtk_seninf_notifier_complete,
};

static int mtk_seninf_parse_csi(struct mtk_seninf *seninf, unsigned int port,
				struct fwnode_handle *ep)
{
	struct v4l2_fwnode_endpoint vep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	const struct mtk_seninf_csi_info *info = &mtk_seninf_csi_info[port];
	struct mtk_seninf_csi *csi = &seninf->csi[port];
	struct device *dev = seninf->dev;
	unsigned int i, lanes;
	int ret;

	if (csi->num_lanes)
		return dev_err_probe(dev, -EINVAL,
				     "CSI%u: more than one endpoint\n", port);

	ret = v4l2_fwnode_endpoint_parse(ep, &vep);
	if (ret)
		return dev_err_probe(dev, ret, "CSI%u: invalid endpoint\n",
				     port);

	lanes = vep.bus.mipi_csi2.num_data_lanes;
	if (!lanes || lanes > info->max_lanes)
		return dev_err_probe(dev, -EINVAL,
				     "CSI%u: %u data lanes not supported\n",
				     port, lanes);

	/* The receiver has no lane swap or polarity control. */
	for (i = 0; i < lanes; i++) {
		if (vep.bus.mipi_csi2.data_lanes[i] != i + 1)
			return dev_err_probe(dev, -EINVAL,
					     "CSI%u: lane remapping not supported\n",
					     port);
	}
	for (i = 0; i <= lanes; i++) {
		if (vep.bus.mipi_csi2.lane_polarities[i])
			return dev_err_probe(dev, -EINVAL,
					     "CSI%u: lane polarity inversion not supported\n",
					     port);
	}

	csi->phy = devm_phy_get(dev, mtk_seninf_phy_names[port]);
	if (IS_ERR(csi->phy))
		return dev_err_probe(dev, PTR_ERR(csi->phy),
				     "CSI%u: failed to get PHY\n", port);

	csi->num_lanes = lanes;

	return 0;
}

static int mtk_seninf_parse_endpoints(struct mtk_seninf *seninf)
{
	struct device *dev = seninf->dev;

	fwnode_graph_for_each_endpoint_scoped(dev_fwnode(dev), ep) {
		struct mtk_seninf_async *asd;
		struct fwnode_endpoint fep;
		int ret;

		ret = fwnode_graph_parse_endpoint(ep, &fep);
		if (ret)
			return ret;

		if (fep.port >= MTK_SENINF_NUM_PADS) {
			dev_warn(dev, "ignoring endpoint on port %u\n",
				 fep.port);
			continue;
		}

		if (fep.port < MTK_SENINF_PAD_MUX1) {
			ret = mtk_seninf_parse_csi(seninf, fep.port, ep);
			if (ret)
				return ret;
		}

		asd = v4l2_async_nf_add_fwnode_remote(&seninf->notifier, ep,
						      struct mtk_seninf_async);
		if (IS_ERR(asd)) {
			ret = PTR_ERR(asd);
			if (ret == -ENOTCONN)
				continue;
			return dev_err_probe(dev, ret,
					     "port %u: failed to add remote\n",
					     fep.port);
		}

		asd->port = fep.port;
	}

	return 0;
}

/* -----------------------------------------------------------------------------
 * MCLK clock provider
 *
 * MCLKn uses the TG registers of SENINFn: rate = camtg / (CLKCNT + 1).
 * prepare sets PCEN and the divider, enable sets the output enable (bit 29).
 * Which of the two gates the pad is unknown; both are set.
 */

static unsigned int mtk_seninf_mclk_calc_div(unsigned long parent_rate,
					     unsigned long rate)
{
	if (!rate)
		return MTK_SENINF_MCLK_MAX_DIV;

	return clamp(DIV_ROUND_CLOSEST(parent_rate, rate), 1UL,
		     (unsigned long)MTK_SENINF_MCLK_MAX_DIV);
}

static void mtk_seninf_mclk_write_div(struct mtk_seninf_mclk *mclk)
{
	struct mtk_seninf *seninf = mclk->seninf;
	unsigned int cnt = mclk->div - 1;
	u32 ph = FIELD_PREP(SENINF_TG_PH_CNT_TGCLK_SEL, 1);

	lockdep_assert_held(&seninf->reg_lock);

	if (!(cnt & 1))
		ph |= SENINF_TG_PH_CNT_CLKFL_POL;

	mtk_seninf_port_rmw(seninf, mclk->id, SENINF_TG_SEN_CK,
			    SENINF_TG_SEN_CK_CLKFL | SENINF_TG_SEN_CK_CLKRS |
			    SENINF_TG_SEN_CK_CLKCNT,
			    FIELD_PREP(SENINF_TG_SEN_CK_CLKFL,
				       max(1U, mclk->div >> 1)) |
			    FIELD_PREP(SENINF_TG_SEN_CK_CLKCNT, cnt));

	/* TGCLK_SEL 1: stock value; clock and pixel clock polarity normal. */
	mtk_seninf_port_rmw(seninf, mclk->id, SENINF_TG_PH_CNT,
			    SENINF_TG_PH_CNT_TGCLK_SEL |
			    SENINF_TG_PH_CNT_CLKFL_POL |
			    SENINF_TG_PH_CNT_PAD_PCLK_INV |
			    SENINF_TG_PH_CNT_CLKPOL, ph);
}

static int mtk_seninf_mclk_prepare(struct clk_hw *hw)
{
	struct mtk_seninf_mclk *mclk = hw_to_mclk(hw);
	struct mtk_seninf *seninf = mclk->seninf;
	unsigned long flags;
	int ret;

	ret = pm_runtime_resume_and_get(seninf->dev);
	if (ret == -EACCES)
		return -EPROBE_DEFER;
	if (ret)
		return ret;

	spin_lock_irqsave(&seninf->reg_lock, flags);
	mtk_seninf_port_rmw(seninf, mclk->id, SENINF_TG_PH_CNT, 0,
			    SENINF_TG_PH_CNT_PCEN);
	mtk_seninf_rmw(seninf, SENINF_TOP_CTRL, 0,
		       SENINF_TOP_CTRL_SENINF1_PCLK_EN |
		       SENINF_TOP_CTRL_SENINF2_PCLK_EN);
	mtk_seninf_mclk_write_div(mclk);
	mclk->prepared = true;
	spin_unlock_irqrestore(&seninf->reg_lock, flags);

	fsleep(100);

	return 0;
}

static void mtk_seninf_mclk_unprepare(struct clk_hw *hw)
{
	struct mtk_seninf_mclk *mclk = hw_to_mclk(hw);
	struct mtk_seninf *seninf = mclk->seninf;
	unsigned long flags;

	spin_lock_irqsave(&seninf->reg_lock, flags);
	mclk->prepared = false;
	mtk_seninf_port_rmw(seninf, mclk->id, SENINF_TG_PH_CNT,
			    SENINF_TG_PH_CNT_PCEN, 0);
	mtk_seninf_port_rmw(seninf, mclk->id, SENINF_TG_SEN_CK,
			    SENINF_TG_SEN_CK_CLKFL, 0);
	spin_unlock_irqrestore(&seninf->reg_lock, flags);

	pm_runtime_put(seninf->dev);
}

static int mtk_seninf_mclk_enable(struct clk_hw *hw)
{
	struct mtk_seninf_mclk *mclk = hw_to_mclk(hw);
	struct mtk_seninf *seninf = mclk->seninf;
	unsigned long flags;

	spin_lock_irqsave(&seninf->reg_lock, flags);
	mtk_seninf_port_rmw(seninf, mclk->id, SENINF_TG_PH_CNT, 0,
			    SENINF_TG_PH_CNT_MCLK_EN);
	spin_unlock_irqrestore(&seninf->reg_lock, flags);

	return 0;
}

static void mtk_seninf_mclk_disable(struct clk_hw *hw)
{
	struct mtk_seninf_mclk *mclk = hw_to_mclk(hw);
	struct mtk_seninf *seninf = mclk->seninf;
	unsigned long flags;

	spin_lock_irqsave(&seninf->reg_lock, flags);
	mtk_seninf_port_rmw(seninf, mclk->id, SENINF_TG_PH_CNT,
			    SENINF_TG_PH_CNT_MCLK_EN, 0);
	spin_unlock_irqrestore(&seninf->reg_lock, flags);
}

static unsigned long mtk_seninf_mclk_recalc_rate(struct clk_hw *hw,
						 unsigned long parent_rate)
{
	return parent_rate / hw_to_mclk(hw)->div;
}

static int mtk_seninf_mclk_determine_rate(struct clk_hw *hw,
					  struct clk_rate_request *req)
{
	unsigned int div = mtk_seninf_mclk_calc_div(req->best_parent_rate,
						    req->rate);

	req->rate = req->best_parent_rate / div;

	return 0;
}

static int mtk_seninf_mclk_set_rate(struct clk_hw *hw, unsigned long rate,
				    unsigned long parent_rate)
{
	struct mtk_seninf_mclk *mclk = hw_to_mclk(hw);
	struct mtk_seninf *seninf = mclk->seninf;
	unsigned long flags;

	spin_lock_irqsave(&seninf->reg_lock, flags);
	mclk->div = mtk_seninf_mclk_calc_div(parent_rate, rate);
	if (mclk->prepared)
		mtk_seninf_mclk_write_div(mclk);
	spin_unlock_irqrestore(&seninf->reg_lock, flags);

	return 0;
}

static const struct clk_ops mtk_seninf_mclk_ops = {
	.prepare = mtk_seninf_mclk_prepare,
	.unprepare = mtk_seninf_mclk_unprepare,
	.enable = mtk_seninf_mclk_enable,
	.disable = mtk_seninf_mclk_disable,
	.recalc_rate = mtk_seninf_mclk_recalc_rate,
	.determine_rate = mtk_seninf_mclk_determine_rate,
	.set_rate = mtk_seninf_mclk_set_rate,
};

static int mtk_seninf_register_mclks(struct mtk_seninf *seninf)
{
	static const struct clk_parent_data parent = { .fw_name = "camtg" };
	struct device *dev = seninf->dev;
	unsigned int i;
	int ret;

	seninf->clk_data = devm_kzalloc(dev,
					struct_size(seninf->clk_data, hws,
						    MTK_SENINF_NUM_MCLK),
					GFP_KERNEL);
	if (!seninf->clk_data)
		return -ENOMEM;

	seninf->clk_data->num = MTK_SENINF_NUM_MCLK;

	for (i = 0; i < MTK_SENINF_NUM_MCLK; i++) {
		struct mtk_seninf_mclk *mclk = &seninf->mclk[i];
		struct clk_init_data init = {
			.ops = &mtk_seninf_mclk_ops,
			.parent_data = &parent,
			.num_parents = 1,
		};

		init.name = devm_kasprintf(dev, GFP_KERNEL, "%s-mclk%u",
					   dev_name(dev), i + 1);
		if (!init.name)
			return -ENOMEM;

		mclk->seninf = seninf;
		mclk->id = i;
		mclk->div = MTK_SENINF_MCLK_DEFAULT_DIV;
		mclk->hw.init = &init;

		ret = devm_clk_hw_register(dev, &mclk->hw);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to register MCLK%u\n",
					     i + 1);

		seninf->clk_data->hws[i] = &mclk->hw;
	}

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get,
					   seninf->clk_data);
}

/* -----------------------------------------------------------------------------
 * debugfs
 */

struct mtk_seninf_dump_reg {
	const char *name;
	u32 reg;
};

static const struct mtk_seninf_dump_reg mtk_seninf_csi_dump[] = {
	{ "CTRL", SENINF_CTRL },
	{ "CAL_CON44", MIPI_RX_CON44 },
	{ "CAL_CON48", MIPI_RX_CON48 },
	{ "NCSI2_CTL", SENINF_NCSI2_CTL },
	{ "NCSI2_LNRD_TIMING", SENINF_NCSI2_LNRD_TIMING },
	{ "NCSI2_INT_EN", SENINF_NCSI2_INT_EN },
	{ "NCSI2_INT_STATUS", SENINF_NCSI2_INT_STATUS },
	{ "NCSI2_DBG_PORT", SENINF_NCSI2_DBG_PORT },
};

static const struct mtk_seninf_dump_reg mtk_seninf_mux_dump[] = {
	{ "MUX_CTRL", SENINF_MUX_CTRL },
	{ "MUX_INT", SENINF_MUX_INT },
};

static const struct mtk_seninf_dump_reg mtk_seninf_mclk_dump[] = {
	{ "TG_PH_CNT", SENINF_TG_PH_CNT },
	{ "TG_SEN_CK", SENINF_TG_SEN_CK },
};

static void mtk_seninf_dump_port(struct seq_file *s, struct mtk_seninf *seninf,
				 const char *prefix, unsigned int label,
				 unsigned int port,
				 const struct mtk_seninf_dump_reg *regs,
				 unsigned int num_regs)
{
	unsigned int i;

	for (i = 0; i < num_regs; i++)
		seq_printf(s, "%s%u %-18s 0x%08x\n", prefix, label,
			   regs[i].name,
			   mtk_seninf_port_read(seninf, port, regs[i].reg));
}

static int mtk_seninf_status_show(struct seq_file *s, void *unused)
{
	struct mtk_seninf *seninf = s->private;
	unsigned int n;

	if (pm_runtime_get_if_in_use(seninf->dev) <= 0) {
		seq_puts(s, "powered off\n");
		return 0;
	}

	seq_printf(s, "TOP_CTRL     0x%08x\n",
		   mtk_seninf_read(seninf, SENINF_TOP_CTRL));
	seq_printf(s, "TOP_MUX_CTRL 0x%08x\n",
		   mtk_seninf_read(seninf, SENINF_TOP_MUX_CTRL));

	for (n = 0; n < MTK_SENINF_NUM_CSI; n++)
		mtk_seninf_dump_port(s, seninf, "CSI", n, n,
				     mtk_seninf_csi_dump,
				     ARRAY_SIZE(mtk_seninf_csi_dump));

	for (n = 0; n < MTK_SENINF_NUM_MUX; n++)
		mtk_seninf_dump_port(s, seninf, "MUX", n + 1, n,
				     mtk_seninf_mux_dump,
				     ARRAY_SIZE(mtk_seninf_mux_dump));

	for (n = 0; n < MTK_SENINF_NUM_MCLK; n++)
		mtk_seninf_dump_port(s, seninf, "MCLK", n + 1, n,
				     mtk_seninf_mclk_dump,
				     ARRAY_SIZE(mtk_seninf_mclk_dump));

	pm_runtime_put(seninf->dev);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_seninf_status);

static void mtk_seninf_dump_window(struct seq_file *s,
				   struct mtk_seninf *seninf, u32 from, u32 to)
{
	u32 off;

	for (off = from; off < to; off += 16)
		seq_printf(s, "%04x: %08x %08x %08x %08x\n", off,
			   mtk_seninf_read(seninf, off),
			   mtk_seninf_read(seninf, off + 4),
			   mtk_seninf_read(seninf, off + 8),
			   mtk_seninf_read(seninf, off + 12));
}

/* The top, and per SENINF its control/mux, TG and NCSI2 words */
static int mtk_seninf_regs_show(struct seq_file *s, void *unused)
{
	struct mtk_seninf *seninf = s->private;
	unsigned int n;

	if (pm_runtime_get_if_in_use(seninf->dev) <= 0) {
		seq_puts(s, "powered off\n");
		return 0;
	}

	mtk_seninf_dump_window(s, seninf, 0x000, 0x040);
	for (n = 0; n < MTK_SENINF_NUM_MUX; n++) {
		u32 base = SENINF_PORT_BASE(n);

		mtk_seninf_dump_window(s, seninf, base, base + 0x060);
		mtk_seninf_dump_window(s, seninf, base + 0x100, base + 0x120);
		if (n < MTK_SENINF_NUM_CSI)
			mtk_seninf_dump_window(s, seninf, base + 0x2a0,
					       base + 0x2e0);
	}

	pm_runtime_put(seninf->dev);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mtk_seninf_regs);

/* -----------------------------------------------------------------------------
 * Platform driver
 */

static int mtk_seninf_init_subdev(struct mtk_seninf *seninf)
{
	struct v4l2_subdev *sd = &seninf->sd;
	unsigned int i;
	int ret;

	v4l2_subdev_init(sd, &mtk_seninf_subdev_ops);
	sd->internal_ops = &mtk_seninf_internal_ops;
	sd->owner = THIS_MODULE;
	sd->dev = seninf->dev;
	sd->fwnode = dev_fwnode(seninf->dev);
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	strscpy(sd->name, MTK_SENINF_NAME, sizeof(sd->name));
	v4l2_set_subdevdata(sd, seninf);

	sd->entity.function = MEDIA_ENT_F_VID_IF_BRIDGE;
	sd->entity.ops = &mtk_seninf_entity_ops;

	for (i = 0; i < MTK_SENINF_NUM_PADS; i++)
		seninf->pads[i].flags = i < MTK_SENINF_PAD_MUX1 ?
					MEDIA_PAD_FL_SINK : MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sd->entity, MTK_SENINF_NUM_PADS,
				     seninf->pads);
	if (ret)
		return ret;

	ret = v4l2_subdev_init_finalize(sd);
	if (ret) {
		media_entity_cleanup(&sd->entity);
		return ret;
	}

	return 0;
}

/*
 * The capture video nodes of the camsv driver and the subdev nodes hold
 * references to the v4l2_device, and may outlive the unbinding of seninf.
 */
static void mtk_seninf_v4l2_release(struct v4l2_device *v4l2_dev)
{
	struct mtk_seninf *seninf =
		container_of(v4l2_dev, struct mtk_seninf, v4l2_dev);

	media_device_cleanup(&seninf->mdev);
	mutex_destroy(&seninf->lock);
	kfree(seninf);
}

static void mtk_seninf_v4l2_put(void *data)
{
	struct mtk_seninf *seninf = data;

	v4l2_device_unregister(&seninf->v4l2_dev);
	v4l2_device_put(&seninf->v4l2_dev);
}

static int mtk_seninf_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_seninf *seninf;
	unsigned int i;
	int ret;

	seninf = kzalloc_obj(*seninf);
	if (!seninf)
		return -ENOMEM;

	seninf->dev = dev;
	platform_set_drvdata(pdev, seninf);
	spin_lock_init(&seninf->reg_lock);
	mutex_init(&seninf->lock);

	seninf->mdev.dev = dev;
	strscpy(seninf->mdev.model, MTK_SENINF_MODEL,
		sizeof(seninf->mdev.model));
	media_device_init(&seninf->mdev);

	strscpy(seninf->v4l2_dev.name, MTK_SENINF_NAME,
		sizeof(seninf->v4l2_dev.name));
	seninf->v4l2_dev.mdev = &seninf->mdev;
	seninf->v4l2_dev.release = mtk_seninf_v4l2_release;

	ret = v4l2_device_register(dev, &seninf->v4l2_dev);
	if (ret) {
		media_device_cleanup(&seninf->mdev);
		mutex_destroy(&seninf->lock);
		kfree(seninf);
		return ret;
	}

	/* Registered first, so it runs after every other devres action. */
	ret = devm_add_action_or_reset(dev, mtk_seninf_v4l2_put, seninf);
	if (ret)
		return ret;

	seninf->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(seninf->base))
		return PTR_ERR(seninf->base);

	for (i = 0; i < ARRAY_SIZE(seninf->clks); i++)
		seninf->clks[i].id = mtk_seninf_clk_names[i];

	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(seninf->clks), seninf->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get clocks\n");

	v4l2_async_nf_init(&seninf->notifier, &seninf->v4l2_dev);
	seninf->notifier.ops = &mtk_seninf_notifier_ops;

	ret = mtk_seninf_parse_endpoints(seninf);
	if (ret)
		goto err_nf_cleanup;

	ret = mtk_seninf_init_subdev(seninf);
	if (ret)
		goto err_nf_cleanup;

	ret = v4l2_device_register_subdev(&seninf->v4l2_dev, &seninf->sd);
	if (ret)
		goto err_subdev_cleanup;

	/*
	 * Nothing below can defer, so a sensor never gets hold of an MCLK
	 * whose provider then goes away with a deferred probe. MCLK prepare
	 * returns -EPROBE_DEFER until runtime PM is enabled at the end.
	 */
	ret = mtk_seninf_register_mclks(seninf);
	if (ret)
		goto err_subdev_unregister;

	ret = v4l2_async_nf_register(&seninf->notifier);
	if (ret)
		goto err_subdev_unregister;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		goto err_nf_unregister;

	seninf->debugfs = debugfs_create_dir(dev_name(dev), NULL);
	debugfs_create_file("status", 0400, seninf->debugfs, seninf,
			    &mtk_seninf_status_fops);
	debugfs_create_file("regs", 0400, seninf->debugfs, seninf,
			    &mtk_seninf_regs_fops);

	return 0;

err_nf_unregister:
	v4l2_async_nf_unregister(&seninf->notifier);
err_subdev_unregister:
	v4l2_device_unregister_subdev(&seninf->sd);
err_subdev_cleanup:
	v4l2_subdev_cleanup(&seninf->sd);
	media_entity_cleanup(&seninf->sd.entity);
err_nf_cleanup:
	v4l2_async_nf_cleanup(&seninf->notifier);
	return ret;
}

static void mtk_seninf_remove(struct platform_device *pdev)
{
	struct mtk_seninf *seninf = platform_get_drvdata(pdev);

	debugfs_remove_recursive(seninf->debugfs);

	v4l2_async_nf_unregister(&seninf->notifier);
	v4l2_async_nf_cleanup(&seninf->notifier);

	v4l2_device_unregister_subdev(&seninf->sd);
	media_device_unregister(&seninf->mdev);
	v4l2_device_unregister(&seninf->v4l2_dev);

	v4l2_subdev_cleanup(&seninf->sd);
	media_entity_cleanup(&seninf->sd.entity);
}

static int mtk_seninf_runtime_suspend(struct device *dev)
{
	struct mtk_seninf *seninf = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(ARRAY_SIZE(seninf->clks), seninf->clks);

	return 0;
}

static int mtk_seninf_runtime_resume(struct device *dev)
{
	struct mtk_seninf *seninf = dev_get_drvdata(dev);
	unsigned int n;
	int ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(seninf->clks), seninf->clks);
	if (ret)
		return ret;

	/* Stock init state: all four muxes and SENINF1..3 enabled. */
	for (n = 0; n < MTK_SENINF_NUM_MUX; n++)
		mtk_seninf_port_rmw(seninf, n, SENINF_MUX_CTRL, 0,
				    SENINF_MUX_CTRL_MUX_EN);
	for (n = 0; n < MTK_SENINF_NUM_CSI; n++)
		mtk_seninf_port_rmw(seninf, n, SENINF_CTRL, 0,
				    SENINF_CTRL_SENINF_EN);

	return 0;
}

static DEFINE_RUNTIME_DEV_PM_OPS(mtk_seninf_pm_ops, mtk_seninf_runtime_suspend,
				 mtk_seninf_runtime_resume, NULL);

static const struct of_device_id mtk_seninf_of_match[] = {
	{ .compatible = "mediatek,mt8173-seninf" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_seninf_of_match);

static struct platform_driver mtk_seninf_driver = {
	.probe = mtk_seninf_probe,
	.remove = mtk_seninf_remove,
	.driver = {
		.name = MTK_SENINF_NAME,
		.of_match_table = mtk_seninf_of_match,
		.pm = pm_ptr(&mtk_seninf_pm_ops),
	},
};
module_platform_driver(mtk_seninf_driver);

MODULE_DESCRIPTION("MediaTek MT8173 sensor interface driver");
MODULE_LICENSE("GPL");
