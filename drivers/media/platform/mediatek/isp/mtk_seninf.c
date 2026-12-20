// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022 MediaTek Inc.
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/videodev2.h>
#include <media/media-device.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mc.h>
#include <media/v4l2-subdev.h>

#include "mtk_seninf_reg.h"

#define SENINF_TIMESTAMP_STEP		0x67
#define SENINF_SETTLE_DELAY		0x15
#define SENINF_HS_TRAIL_PARAMETER	0x8

#define SENINF_MAX_NUM_INPUTS		4
#define SENINF_MAX_NUM_OUTPUTS		6
#define SENINF_MAX_NUM_MUXES		6
#define SENINF_MAX_NUM_PADS		(SENINF_MAX_NUM_INPUTS + \
					 SENINF_MAX_NUM_OUTPUTS)

#define SENINF_DEFAULT_BUS_FMT		MEDIA_BUS_FMT_SGRBG10_1X10
#define SENINF_DEFAULT_WIDTH		1920
#define SENINF_DEFAULT_HEIGHT		1080

#define SENINF_PAD_10BIT		0

#define SENINF_TEST_MODEL		0
#define SENINF_NORMAL_MODEL		1
#define SENINF_ALL_ERR_IRQ_EN		0x7f
#define SENINF_IRQ_CLR_SEL		0x80000000

#define SENINF_MIPI_SENSOR		0x8

#define MTK_CSI_MAX_LANES 4

/* Port number in the device tree. */
enum mtk_seninf_port {
	CSI_PORT_0 = 0,	/* 4D1C or 2D1C */
	CSI_PORT_1,	/* 4D1C */
	CSI_PORT_2,	/* 4D1C */
	CSI_PORT_0B,	/* 2D1C */
};

enum mtk_seninf_id {
	SENINF_1 = 0,
	SENINF_2 = 1,
	SENINF_3 = 2,
	SENINF_5 = 4,
};

static const u32 port_to_seninf_id[] = {
	[CSI_PORT_0] = SENINF_1,
	[CSI_PORT_1] = SENINF_3,
	[CSI_PORT_2] = SENINF_5,
	[CSI_PORT_0B] = SENINF_2,
};

enum mtk_seninf_phy_mode {
	SENINF_PHY_MODE_NONE,
	SENINF_PHY_MODE_4D1C,
	SENINF_PHY_MODE_2D1C,
};

enum mtk_seninf_format_flag {
	MTK_SENINF_FORMAT_BAYER = BIT(0),
	MTK_SENINF_FORMAT_DPCM = BIT(1),
	MTK_SENINF_FORMAT_JPEG = BIT(2),
	MTK_SENINF_FORMAT_INPUT_ONLY = BIT(3),
};

/**
 * struct mtk_seninf_conf - Model-specific SENINF parameters
 * @model: Model description
 * @nb_inputs: Number of SENINF inputs
 * @nb_muxes: Number of SENINF MUX (FIFO) instances
 * @nb_outputs: Number of outputs (to CAM and CAMSV instances)
 */
struct mtk_seninf_conf {
	const char *model;
	u8 nb_inputs;
	u8 nb_muxes;
	u8 nb_outputs;
	bool is_mt8173;
	u32 stride;
	u8 mux_offset;
	const char * const *clk_names;
	u8 num_clks;
};

/**
 * struct mtk_seninf_format_info - Information about media bus formats
 * @code: V4L2 media bus code
 * @flags: Flags describing the format, as a combination of MTK_SENINF_FORMAT_*
 * @bpp: Bits per pixel
 */
struct mtk_seninf_format_info {
	u32 code;
	u32 uncompressed;
	u32 flags;
	u8 bpp;
};

/**
 * struct mtk_seninf_input - SENINF input block
 * @pad: DT port and media entity pad number
 * @seninf_id: SENINF hardware instance ID
 * @base: Memory mapped I/O based address
 * @seninf: Back pointer to the mtk_seninf
 * @phy: PHY connected to the input
 * @phy_mode: PHY operation mode (NONE when the input is not connected)
 * @bus: CSI-2 bus configuration from DT
 * @source_sd: Source subdev connected to the input
 * @source_pad: Source pad connected to the input
 */
struct mtk_seninf_input {
	enum mtk_seninf_port pad;
	enum mtk_seninf_id seninf_id;
	void __iomem *base;
	void __iomem *csi_ana;
	struct mtk_seninf *seninf;

	struct phy *phy;
	enum mtk_seninf_phy_mode phy_mode;

	struct v4l2_mbus_config_mipi_csi2 bus;

	struct v4l2_subdev *source_sd;
	struct media_pad *source_pad;
};

/**
 * struct mtk_seninf_mux - SENINF MUX channel
 * @pad: DT port and media entity pad number
 * @mux_id: MUX hardware instance ID
 * @base: Memory mapped I/O based address
 * @seninf: Back pointer to the mtk_seninf
 */
struct mtk_seninf_mux {
	unsigned int pad;
	unsigned int mux_id;
	void __iomem *base;
	struct mtk_seninf *seninf;
};

/**
 * struct mtk_seninf - Top-level SENINF device
 * @dev: The (platform) device
 * @phy: PHYs at the SENINF inputs
 * @num_clks: Number of clocks in the clks array
 * @clks: Clocks
 * @base: Memory mapped I/O base address
 * @media_dev: Media controller device
 * @v4l2_dev: V4L2 device
 * @subdev: V4L2 subdevice
 * @pads: Media entity pads
 * @notifier: V4L2 async notifier for source subdevs
 * @ctrl_handler: V4L2 controls handler
 * @inputs: Array of SENINF inputs
 * @muxes: Array of MUXes
 * @conf: Model-specific SENINF parameters
 */
struct mtk_seninf_mclk {
	struct clk_hw hw;
	struct mtk_seninf *priv;
	u8 idx;
};

struct mtk_seninf {
	struct device *dev;
	struct phy *phy[5];
	unsigned int num_clks;
	struct clk_bulk_data *clks;
	void __iomem *base;
	void __iomem *mipi_ana;
	void __iomem *mipi_cfg;

	struct mutex hw_lock;
	u32 mclk_mask;
	u32 stream_mask;
	struct mtk_seninf_mclk mclks[2];
	struct clk_hw_onecell_data *clk_data;

	struct media_device media_dev;
	struct v4l2_device v4l2_dev;
	struct v4l2_subdev subdev;
	struct media_pad pads[SENINF_MAX_NUM_PADS];
	struct v4l2_async_notifier notifier;
	struct v4l2_ctrl_handler ctrl_handler;

	struct mtk_seninf_input inputs[SENINF_MAX_NUM_INPUTS];
	struct mtk_seninf_mux muxes[SENINF_MAX_NUM_MUXES];

	const struct mtk_seninf_conf *conf;
};

inline struct mtk_seninf *sd_to_mtk_seninf(struct v4l2_subdev *sd)
{
	return container_of(sd, struct mtk_seninf, subdev);
}

static inline bool mtk_seninf_pad_is_sink(struct mtk_seninf *priv,
					  unsigned int pad)
{
	return pad < priv->conf->nb_inputs;
}

static inline bool mtk_seninf_pad_is_source(struct mtk_seninf *priv,
					    unsigned int pad)
{
	return !mtk_seninf_pad_is_sink(priv, pad);
}

/* -----------------------------------------------------------------------------
 * Formats
 */

static const struct mtk_seninf_format_info mtk_seninf_formats[] = {
	{
		.code = MEDIA_BUS_FMT_SBGGR8_1X8,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 8,
	}, {
		.code = MEDIA_BUS_FMT_SGBRG8_1X8,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 8,
	}, {
		.code = MEDIA_BUS_FMT_SGRBG8_1X8,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 8,
	}, {
		.code = MEDIA_BUS_FMT_SRGGB8_1X8,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 8,
	}, {
		.code = MEDIA_BUS_FMT_SGRBG10_1X10,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 10,
	}, {
		.code = MEDIA_BUS_FMT_SRGGB10_1X10,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 10,
	}, {
		.code = MEDIA_BUS_FMT_SBGGR10_1X10,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 10,
	}, {
		.code = MEDIA_BUS_FMT_SGBRG10_1X10,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 10,
	}, {
		.code = MEDIA_BUS_FMT_SBGGR12_1X12,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 12,
	}, {
		.code = MEDIA_BUS_FMT_SGBRG12_1X12,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 12,
	}, {
		.code = MEDIA_BUS_FMT_SGRBG12_1X12,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 12,
	}, {
		.code = MEDIA_BUS_FMT_SRGGB12_1X12,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 12,
	}, {
		.code = MEDIA_BUS_FMT_SBGGR14_1X14,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 14,
	}, {
		.code = MEDIA_BUS_FMT_SGBRG14_1X14,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 14,
	}, {
		.code = MEDIA_BUS_FMT_SGRBG14_1X14,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 14,
	}, {
		.code = MEDIA_BUS_FMT_SRGGB14_1X14,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 14,
	}, {
		.code = MEDIA_BUS_FMT_SBGGR16_1X16,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 16,
	}, {
		.code = MEDIA_BUS_FMT_SGBRG16_1X16,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 16,
	}, {
		.code = MEDIA_BUS_FMT_SGRBG16_1X16,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 16,
	}, {
		.code = MEDIA_BUS_FMT_SRGGB16_1X16,
		.flags = MTK_SENINF_FORMAT_BAYER,
		.bpp = 16,
	}, {
		.code = MEDIA_BUS_FMT_UYVY8_1X16,
		.bpp = 16,
	}, {
		.code = MEDIA_BUS_FMT_VYUY8_1X16,
		.bpp = 16,
	}, {
		.code = MEDIA_BUS_FMT_YUYV8_1X16,
		.bpp = 16,
	}, {
		.code = MEDIA_BUS_FMT_YVYU8_1X16,
		.bpp = 16,
	}, {
		.code = MEDIA_BUS_FMT_JPEG_1X8,
		.flags = MTK_SENINF_FORMAT_JPEG,
		.bpp = 8,
	}, {
		.code = MEDIA_BUS_FMT_S5C_UYVY_JPEG_1X8,
		.flags = MTK_SENINF_FORMAT_JPEG,
		.bpp = 8,
	},
	/* Keep the input-only formats last. */
	{
		.code = MEDIA_BUS_FMT_SGRBG10_DPCM8_1X8,
		.uncompressed = MEDIA_BUS_FMT_SGRBG10_1X10,
		.flags = MTK_SENINF_FORMAT_DPCM | MTK_SENINF_FORMAT_INPUT_ONLY,
		.bpp = 8,
	}, {
		.code = MEDIA_BUS_FMT_SRGGB10_DPCM8_1X8,
		.uncompressed = MEDIA_BUS_FMT_SRGGB10_1X10,
		.flags = MTK_SENINF_FORMAT_DPCM | MTK_SENINF_FORMAT_INPUT_ONLY,
		.bpp = 8,
	}, {
		.code = MEDIA_BUS_FMT_SBGGR10_DPCM8_1X8,
		.uncompressed = MEDIA_BUS_FMT_SBGGR10_1X10,
		.flags = MTK_SENINF_FORMAT_DPCM | MTK_SENINF_FORMAT_INPUT_ONLY,
		.bpp = 8,
	}, {
		.code = MEDIA_BUS_FMT_SGBRG10_DPCM8_1X8,
		.uncompressed = MEDIA_BUS_FMT_SGBRG10_1X10,
		.flags = MTK_SENINF_FORMAT_DPCM | MTK_SENINF_FORMAT_INPUT_ONLY,
		.bpp = 8,
	}
};

static const struct mtk_seninf_format_info *mtk_seninf_format_info(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mtk_seninf_formats); ++i) {
		if (mtk_seninf_formats[i].code == code)
			return &mtk_seninf_formats[i];
	}

	return NULL;
}

static u32 mtk_seninf_read(struct mtk_seninf *priv, u32 reg)
{
	return readl(priv->base + reg);
}

static void mtk_seninf_write(struct mtk_seninf *priv, u32 reg, u32 value)
{
	writel(value, priv->base + reg);
}

static void __mtk_seninf_update(struct mtk_seninf *priv, u32 reg,
				u32 mask, u32 value)
{
	u32 val = mtk_seninf_read(priv, reg);

	writel((val & ~mask) | (value & mask), priv->base + reg);
}

#define mtk_seninf_update(priv, reg, field, val)		\
	__mtk_seninf_update(priv, reg, reg##_##field,		\
			    FIELD_PREP(reg##_##field, val))

static u32 mtk_seninf_inuput_read(struct mtk_seninf_input *input, u32 reg)
{
	return readl(input->base + reg);
}

static void mtk_seninf_input_write(struct mtk_seninf_input *input, u32 reg,
				   u32 value)
{
	writel(value, input->base + reg);
}

static void __mtk_seninf_input_update(struct mtk_seninf_input *input, u32 reg,
				      u32 mask, u32 value)
{
	u32 val = mtk_seninf_inuput_read(input, reg);

	mtk_seninf_input_write(input, reg, (val & ~mask) | (value & mask));
}

#define mtk_seninf_input_update(input, reg, field, val)		\
	__mtk_seninf_input_update(input, reg, reg##_##field,	\
				  FIELD_PREP(reg##_##field, val))

static u32 mtk_seninf_mux_read(struct mtk_seninf_mux *mux, u32 reg)
{
	return readl(mux->base + reg);
}

static void mtk_seninf_mux_write(struct mtk_seninf_mux *mux, u32 reg,
				 u32 value)
{
	writel(value, mux->base + reg);
}

static void __mtk_seninf_mux_update(struct mtk_seninf_mux *mux, u32 reg,
				    u32 mask, u32 value)
{
	u32 val = mtk_seninf_mux_read(mux, reg);

	mtk_seninf_mux_write(mux, reg, (val & ~mask) | (value & mask));
}

#define mtk_seninf_mux_update(mux, reg, field, val)		\
	__mtk_seninf_mux_update(mux, reg, reg##_##field,	\
				FIELD_PREP(reg##_##field, val))

/* -----------------------------------------------------------------------------
 * Hardware Configuration
 *
 * The SENINF is the camera sensor interface. On the input side it contains
 * input channels (also named SENINF), each made of a CSI-2 receiver, an
 * interface for parallel sensors, and a test pattern generator. The inputs are
 * routed through a N:M crossbar switch (TOP MUX) to VC/DT filters with a FIFO
 * (MUX). The MUX are routed to another N:M crossbar switch (CAM MUX), whose
 * output is then connected to other IP cores.
 *
 *            +-------------------------------------------------------+
 *            | SENINF                                                |
 *            |                                                       |
 * +-------+  |   +----------+    TOP MUX                             |
 * |       |  |   |  SENINF  |      |\                        CAM MUX |
 * | D-PHY | ---> | CSI-2 RX | ---> | |      +------------+      |\   |
 * |       |  |   |   TPG    |   -> | | ---> | MUX (FIFO) | ---> | | ---> CAMSV
 * +-------+  |   +----------+   -> | |      +------------+   -> | |  |
 *            |                     |/                        -> | |  |
 *            |                                                  |/   |
 *            |                                                       |
 *    ...     |       ...                         ...                --->
 *            |                                                       |
 *            |                                                       |
 *            +-------------------------------------------------------+
 *
 * The number of PHYs, SENINF and MUX differ between SoCs. MT8167 has a single
 * MUX and thus no output CAM MUX crossbar switch.
 */

static void mtk_seninf_csi2_setup_phy(struct mtk_seninf *priv)
{
	/* CSI0 */
	if (priv->inputs[CSI_PORT_0].phy) {
		const struct mtk_seninf_input *input = &priv->inputs[CSI_PORT_0];

		mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI0,
				  DPHY_MODE, 0 /* 4D1C */);
		mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI0,
				  CK_SEL_1, input->bus.clock_lane);
		mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI0,
				  CK_SEL_2, 2);
		mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI0,
				  PHY_SENINF_LANE_MUX_CSI0_EN, 1);
	}

	/* CSI1 */
	if (priv->inputs[CSI_PORT_1].phy) {
		const struct mtk_seninf_input *input = &priv->inputs[CSI_PORT_1];

		mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI1,
				  DPHY_MODE, 0 /* 4D1C */);
		mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI1,
				  CK_SEL_1, input->bus.clock_lane);
		mtk_seninf_update(priv, SENINF_TOP_PHY_SENINF_CTL_CSI1,
				  PHY_SENINF_LANE_MUX_CSI1_EN, 1);
	}
}

static void mtk_seninf_input_setup_csi2_rx(struct mtk_seninf_input *input)
{
	unsigned int lanes[MTK_CSI_MAX_LANES] = { };
	unsigned int i;

	/*
	 * Configure data lane muxing. In 2D1C mode, lanes 0 to 2 correspond to
	 * CSIx[AB]_L{0,1,2}, and in 4D1C lanes 0 to 5 correspond to
	 * CSIxA_L{0,1,2}, CSIxB_L{0,1,2}.
	 *
	 * The clock lane must be skipped when calculating the index of the
	 * physical data lane. For instance, in 4D1C mode, the sensor clock
	 * lane is typically connected to lane 2 (CSIxA_L2), and the sensor
	 * data lanes 0-3 to lanes 1 (CSIxA_L1), 3 (CSIxB_L0), 0 (CSIxA_L0) and
	 * 4 (CSIxB_L1). The when skipping the clock lane, the data lane
	 * indices become 1, 2, 0 and 3.
	 */
	for (i = 0; i < input->bus.num_data_lanes; ++i) {
		lanes[i] = input->bus.data_lanes[i];
		if (lanes[i] > input->bus.clock_lane)
			lanes[i]--;
	}

	mtk_seninf_input_update(input, MIPI_RX_CON24_CSI0,
				CSI0_BIST_LN0_MUX, lanes[0]);
	mtk_seninf_input_update(input, MIPI_RX_CON24_CSI0,
				CSI0_BIST_LN1_MUX, lanes[1]);
	mtk_seninf_input_update(input, MIPI_RX_CON24_CSI0,
				CSI0_BIST_LN2_MUX, lanes[2]);
	mtk_seninf_input_update(input, MIPI_RX_CON24_CSI0,
				CSI0_BIST_LN3_MUX, lanes[3]);
}

static s64 mtk_seninf_get_clk_divider(struct mtk_seninf_input *input,
				      int pad_num, u8 bpp,
				      unsigned int num_data_lanes)
{
	struct media_entity *entity = &input->seninf->subdev.entity;
	struct media_pad *pad;
	struct v4l2_subdev *sd;
	s64 link_frequency, pixel_clock;

	pad = media_pad_remote_pad_first(&entity->pads[pad_num]);

	sd = media_entity_to_v4l2_subdev(pad->entity);
	link_frequency = v4l2_get_link_freq(input->source_pad, bpp,
					    num_data_lanes * 2);
	pixel_clock = div_u64(link_frequency * 2 * num_data_lanes, bpp);
	/*
	 * According to datasheet: Sensor master clock = ISP_clock/(CLKCNT +1)
	 * we also have the following constraint:
	 * pixel_clock >= Sensor master clock
	 */
	return div_u64(clk_get_rate(input->seninf->clks[0].clk), pixel_clock) - 1;
}

static void mtk_seninf_input_setup_csi2(struct mtk_seninf_input *input,
				       struct v4l2_subdev_state *state)
{
	const struct mtk_seninf_format_info *fmtinfo;
	const struct v4l2_mbus_framefmt *format;
	unsigned int num_data_lanes = input->bus.num_data_lanes;
	unsigned int val = 0;
	s64 clock_count;

	format = v4l2_subdev_state_get_format(state, input->pad, 0);
	fmtinfo = mtk_seninf_format_info(format->code);

	/* Configure timestamp */
	mtk_seninf_input_write(input, SENINF_TG1_TM_STP, SENINF_TIMESTAMP_STEP);

	/* HQ */
	/*
	 * Configure phase counter. Zero means:
	 * - Sensor master clock: ISP_CLK
	 * - Sensor clock polarity: Rising edge
	 * - Sensor reset deasserted
	 * - Sensor powered up
	 * - Pixel clock inversion disabled
	 * - Sensor master clock polarity disabled
	 * - Phase counter disabled
	 */
	mtk_seninf_input_write(input, SENINF_TG1_PH_CNT, 0x0);

	clock_count = mtk_seninf_get_clk_divider(input, input->pad,
						 fmtinfo->bpp,
						 num_data_lanes);

	clock_count = FIELD_PREP(SENINF_TG1_SEN_CK_CLKCNT, clock_count) | 0x1;
	mtk_seninf_input_write(input, SENINF_TG1_SEN_CK, clock_count);

	/* First Enable Sensor interface and select pad (0x1a04_0200) */
	mtk_seninf_input_update(input, SENINF_CTRL, SENINF_EN, 1);
	mtk_seninf_input_update(input, SENINF_CTRL, PAD2CAM_DATA_SEL,
				SENINF_PAD_10BIT);
	mtk_seninf_input_update(input, SENINF_CTRL, SENINF_SRC_SEL, 0);
	mtk_seninf_input_update(input, SENINF_CTRL_EXT, SENINF_CSI2_IP_EN, 1);
	mtk_seninf_input_update(input, SENINF_CTRL_EXT, SENINF_NCSI2_IP_EN, 0);

	/* DPCM Enable */
	if (fmtinfo->flags & MTK_SENINF_FORMAT_DPCM)
		val = SENINF_CSI2_DPCM_DI_2A_DPCM_EN;
	else
		val = SENINF_CSI2_DPCM_DI_30_DPCM_EN;
	mtk_seninf_input_write(input, SENINF_CSI2_DPCM, val);

	/* Settle delay */
	mtk_seninf_input_update(input, SENINF_CSI2_LNRD_TIMING,
				DATA_SETTLE_PARAMETER, SENINF_SETTLE_DELAY);

	/* CSI2 control */
	val = mtk_seninf_inuput_read(input, SENINF_CSI2_CTL)
	      | (FIELD_PREP(SENINF_CSI2_CTL_ED_SEL,
			    DATA_HEADER_ORDER_DI_WCL_WCH)
	      | SENINF_CSI2_CTL_CLOCK_LANE_EN | (BIT(num_data_lanes) - 1));
	mtk_seninf_input_write(input, SENINF_CSI2_CTL, val);

	mtk_seninf_input_update(input, SENINF_CSI2_RESYNC_MERGE_CTL,
				BYPASS_LANE_RESYNC, 0);
	mtk_seninf_input_update(input, SENINF_CSI2_RESYNC_MERGE_CTL,
				CDPHY_SEL, 0);
	mtk_seninf_input_update(input, SENINF_CSI2_RESYNC_MERGE_CTL,
				CPHY_LANE_RESYNC_CNT, 3);
	mtk_seninf_input_update(input, SENINF_CSI2_MODE, CSR_CSI2_MODE, 0);
	mtk_seninf_input_update(input, SENINF_CSI2_MODE, CSR_CSI2_HEADER_LEN,
				0);
	mtk_seninf_input_update(input, SENINF_CSI2_DPHY_SYNC, SYNC_SEQ_MASK_0,
				0xff00);
	mtk_seninf_input_update(input, SENINF_CSI2_DPHY_SYNC, SYNC_SEQ_PAT_0,
				0x001d);

	mtk_seninf_input_update(input, SENINF_CSI2_CTL, CLOCK_HS_OPTION, 0);
	mtk_seninf_input_update(input, SENINF_CSI2_CTL, HSRX_DET_EN, 0);
	mtk_seninf_input_update(input, SENINF_CSI2_CTL, HS_TRAIL_EN, 1);
	mtk_seninf_input_update(input, SENINF_CSI2_HS_TRAIL, HS_TRAIL_PARAMETER,
				SENINF_HS_TRAIL_PARAMETER);

	/* Set debug port to output packet number */
	mtk_seninf_input_update(input, SENINF_CSI2_DGB_SEL, DEBUG_EN, 1);
	mtk_seninf_input_update(input, SENINF_CSI2_DGB_SEL, DEBUG_SEL, 0x1a);

	/* HQ */
	mtk_seninf_input_write(input, SENINF_CSI2_SPARE0, 0xfffffffe);

	/* Reset the CSI2 to commit changes */
	mtk_seninf_input_update(input, SENINF_CTRL, CSI2_SW_RST, 1);
	udelay(1);
	mtk_seninf_input_update(input, SENINF_CTRL, CSI2_SW_RST, 0);
}

static void mtk_seninf_mux_setup(struct mtk_seninf_mux *mux,
				 struct mtk_seninf_input *input,
				 struct v4l2_subdev_state *state)
{
	const struct mtk_seninf_format_info *fmtinfo;
	const struct v4l2_mbus_framefmt *format;
	unsigned int pix_sel_ext;
	unsigned int pix_sel;
	unsigned int hs_pol = 0;
	unsigned int vs_pol = 0;
	unsigned int val;
	u32 rst_mask;

	format = v4l2_subdev_state_get_format(state, input->pad, 0);
	fmtinfo = mtk_seninf_format_info(format->code);

	/* Enable mux */
	mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, SENINF_MUX_EN, 1);
	mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, SENINF_SRC_SEL,
			      SENINF_MIPI_SENSOR);
	mtk_seninf_mux_update(mux, SENINF_MUX_CTRL_EXT, SENINF_SRC_SEL_EXT,
			      SENINF_NORMAL_MODEL);

	pix_sel_ext = 0;
	pix_sel = 1;
	mtk_seninf_mux_update(mux, SENINF_MUX_CTRL_EXT, SENINF_PIX_SEL_EXT,
			      pix_sel_ext);
	mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, SENINF_PIX_SEL, pix_sel);

	if (fmtinfo->flags & MTK_SENINF_FORMAT_JPEG) {
		mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, FIFO_FULL_WR_EN, 0);
		mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, FIFO_FLUSH_EN,
				      FIFO_FLUSH_EN_JPEG_2_PIXEL_MODE);
		mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, FIFO_PUSH_EN,
				      FIFO_PUSH_EN_JPEG_2_PIXEL_MODE);
	} else {
		mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, FIFO_FULL_WR_EN, 2);
		mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, FIFO_FLUSH_EN,
				      FIFO_FLUSH_EN_NORMAL_MODE);
		mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, FIFO_PUSH_EN,
				      FIFO_PUSH_EN_NORMAL_MODE);
	}

	mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, SENINF_HSYNC_POL, hs_pol);
	mtk_seninf_mux_update(mux, SENINF_MUX_CTRL, SENINF_VSYNC_POL, vs_pol);

	val = mtk_seninf_mux_read(mux, SENINF_MUX_CTRL);
	rst_mask = SENINF_MUX_CTRL_SENINF_IRQ_SW_RST |
		   SENINF_MUX_CTRL_SENINF_MUX_SW_RST;

	mtk_seninf_mux_write(mux, SENINF_MUX_CTRL, val | rst_mask);
	mtk_seninf_mux_write(mux, SENINF_MUX_CTRL, val & ~rst_mask);

	/* HQ */
	val = SENINF_FIFO_FULL_SEL;

	/* SPARE field meaning is unknown */
	val |= 0xc0000;
	mtk_seninf_mux_write(mux, SENINF_MUX_SPARE, val);
}

static void mtk_seninf_top_mux_setup(struct mtk_seninf *priv,
				     enum mtk_seninf_id seninf_id,
				     const struct mtk_seninf_mux *mux)
{
	unsigned int val;

	/*
	 * Use the top mux (from SENINF input to MUX) to configure routing, and
	 * hardcode a 1:1 mapping from the MUX instances to the SENINF outputs.
	 */
	val = mtk_seninf_read(priv, SENINF_TOP_MUX_CTRL)
		    & ~(0xf << (mux->mux_id * 4));
	val |= (seninf_id & 0xf) << (mux->mux_id * 4);
	mtk_seninf_write(priv, SENINF_TOP_MUX_CTRL, val);

	/*
	 * We currently support only seninf version 3.0
	 * where camsv0 and camsv1 are hardwired respectively to
	 * SENINF_CAM2 and SENINF_CAM3 i.e :
	 *  - SENINF_TOP_CAM_MUX_CTRL[11:8] = 0
	 *  - SENINF_TOP_CAM_MUX_CTRL[15:12] = 1
	 * so we hardcode it here
	 */
	mtk_seninf_update(priv, SENINF_TOP_CAM_MUX_CTRL,
			  SENINF_CAM2_MUX_SRC_SEL, 0);
	mtk_seninf_update(priv, SENINF_TOP_CAM_MUX_CTRL,
			  SENINF_CAM3_MUX_SRC_SEL, 1);
}

static void mtk_seninf_mt8173_phy_power_on(struct mtk_seninf_input *input)
{
	void __iomem *ana = input->csi_ana;
	u32 off;

	if (!ana)
		return;

	/* Exact sequence from Stock MT8173/MT8176 SeninfDrvImp::setSeninf{1,2}NCSI2 */
	writel(readl(ana + MT8173_MIPI_RX_ANA_CDPHY_4C) &
	       ~MT8173_MIPI_RX_ANA_CDPHY_MASK,
	       ana + MT8173_MIPI_RX_ANA_CDPHY_4C);
	writel(readl(ana + MT8173_MIPI_RX_ANA_CDPHY_50) &
	       ~MT8173_MIPI_RX_ANA_CDPHY_MASK,
	       ana + MT8173_MIPI_RX_ANA_CDPHY_50);

	for (off = MT8173_MIPI_RX_ANA_LN0; off <= MT8173_MIPI_RX_ANA_LN4; off += 4)
		writel(readl(ana + off) | BIT(3), ana + off);

	usleep_range(30, 50);

	writel(readl(ana + MT8173_MIPI_RX_ANA_LDO_CTRL1) | BIT(0),
	       ana + MT8173_MIPI_RX_ANA_LDO_CTRL1);
	writel(readl(ana + MT8173_MIPI_RX_ANA_LDO_CTRL0) | 0x3,
	       ana + MT8173_MIPI_RX_ANA_LDO_CTRL0);

	usleep_range(1, 10);

	for (off = MT8173_MIPI_RX_ANA_LN0; off <= MT8173_MIPI_RX_ANA_LN4; off += 4)
		writel(readl(ana + off) | BIT(0), ana + off);
}

static void mtk_seninf_mt8173_phy_power_off(struct mtk_seninf_input *input)
{
	void __iomem *ana = input->csi_ana;
	u32 off;

	if (!ana)
		return;

	writel(readl(ana + MT8173_MIPI_RX_ANA_LDO_CTRL1) & ~BIT(0),
	       ana + MT8173_MIPI_RX_ANA_LDO_CTRL1);
	writel(readl(ana + MT8173_MIPI_RX_ANA_LDO_CTRL0) & ~BIT(0),
	       ana + MT8173_MIPI_RX_ANA_LDO_CTRL0);

	for (off = MT8173_MIPI_RX_ANA_LN0; off <= MT8173_MIPI_RX_ANA_LN4; off += 4)
		writel(readl(ana + off) & ~BIT(0), ana + off);

	writel(readl(ana + MT8173_MIPI_RX_ANA_CDPHY_4C) |
	       MT8173_MIPI_RX_ANA_CDPHY_MASK,
	       ana + MT8173_MIPI_RX_ANA_CDPHY_4C);
	writel(readl(ana + MT8173_MIPI_RX_ANA_CDPHY_50) |
	       MT8173_MIPI_RX_ANA_CDPHY_MASK,
	       ana + MT8173_MIPI_RX_ANA_CDPHY_50);

	for (off = MT8173_MIPI_RX_ANA_LN0; off <= MT8173_MIPI_RX_ANA_LN4; off += 4)
		writel(readl(ana + off) & ~BIT(3), ana + off);
}

static void mtk_seninf_mt8173_start(struct mtk_seninf *priv,
				    struct mtk_seninf_input *input,
				    struct mtk_seninf_mux *mux)
{
	u32 settle = (input->pad == CSI_PORT_0) ? 0x22 : 0x20;
	u32 num_lanes = input->bus.num_data_lanes;
	u32 lane_mask = (num_lanes >= 4) ? 0x0f : ((1U << num_lanes) - 1U);
	u32 val, rst_mask;

	mtk_seninf_mt8173_phy_power_on(input);

	mutex_lock(&priv->hw_lock);

	/* Enable top PCLK for this SENINF input */
	val = mtk_seninf_read(priv, SENINF_TOP_CTRL);
	val |= BIT(10 + input->seninf_id);
	mtk_seninf_write(priv, SENINF_TOP_CTRL, val);

	/* Enable SENINF with MIPI/NCSI2 source (BIT(15) | BIT(0)) */
	val = mtk_seninf_inuput_read(input, MT8173_SENINF_CTRL);
	val |= MT8173_SENINF_CTRL_EN | MT8173_SENINF_CTRL_CSI2_SRC_SEL_MIPI;
	mtk_seninf_input_write(input, MT8173_SENINF_CTRL, val);

	/* Configure NCSI2 timing, lanes, and IRQ mask */
	mtk_seninf_input_write(input, MT8173_SENINF_NCSI2_LNRD_TIMING,
			       settle << 8);

	val = mtk_seninf_inuput_read(input, MT8173_SENINF_NCSI2_CTL);
	val &= ~(MT8173_SENINF_NCSI2_CTL_DATA_LANE_MASK |
		 MT8173_SENINF_NCSI2_CTL_CLK_LANE_EN |
		 MT8173_SENINF_NCSI2_CTL_HSRX_DET_EN);
	val |= lane_mask |
	       MT8173_SENINF_NCSI2_CTL_CLK_LANE_EN |
	       MT8173_SENINF_NCSI2_CTL_ED_SEL |
	       MT8173_SENINF_NCSI2_CTL_HS_OPTION;
	mtk_seninf_input_write(input, MT8173_SENINF_NCSI2_CTL, val);

	mtk_seninf_input_write(input, MT8173_SENINF_NCSI2_INT_EN,
			       MT8173_SENINF_NCSI2_INT_EN_VAL);

	/* Configure SENINF_MUX (MUX2 -> CAMSV0, MUX3 -> CAMSV1), 1-pixel NCSI2 */
	val = MT8173_SENINF_MUX_CTRL_EN |
	      FIELD_PREP(MT8173_SENINF_MUX_CTRL_FIFO_FULL_WR_EN, 1) |
	      FIELD_PREP(MT8173_SENINF_MUX_CTRL_FIFO_FLUSH_EN, 0x3b) |
	      FIELD_PREP(MT8173_SENINF_MUX_CTRL_FIFO_PUSH_EN, 0x3f) |
	      FIELD_PREP(MT8173_SENINF_MUX_CTRL_SRC_SEL, SENINF_MIPI_SENSOR) |
	      MT8173_SENINF_MUX_CTRL_HSYNC_MASK;
	rst_mask = MT8173_SENINF_MUX_CTRL_SW_RST |
		   MT8173_SENINF_MUX_CTRL_IRQ_SW_RST;
	mtk_seninf_mux_write(mux, MT8173_SENINF_MUX_CTRL, val | rst_mask);
	mtk_seninf_mux_write(mux, MT8173_SENINF_MUX_CTRL, val & ~rst_mask);
	mtk_seninf_mux_write(mux, MT8173_SENINF_MUX_INTEN,
			     SENINF_IRQ_CLR_SEL | SENINF_ALL_ERR_IRQ_EN);

	/* Route input->seninf_id into mux->mux_id in SENINF_TOP_MUX_CTRL */
	val = mtk_seninf_read(priv, SENINF_TOP_MUX_CTRL);
	val &= ~(0xfU << (mux->mux_id * 4));
	val |= (input->seninf_id & 0xfU) << (mux->mux_id * 4);
	mtk_seninf_write(priv, SENINF_TOP_MUX_CTRL, val);

	priv->stream_mask |= BIT(input->seninf_id);

	mutex_unlock(&priv->hw_lock);

	dev_dbg(priv->dev,
		"MT8173 start port=%u seninf=%u mux=%u lanes=%u settle=0x%x TOP=%08x MUX_TOP=%08x CTRL=%08x NCSI2=%08x MUX=%08x\n",
		 input->pad, input->seninf_id, mux->mux_id, num_lanes, settle,
		 mtk_seninf_read(priv, SENINF_TOP_CTRL),
		 mtk_seninf_read(priv, SENINF_TOP_MUX_CTRL),
		 mtk_seninf_inuput_read(input, MT8173_SENINF_CTRL),
		 mtk_seninf_inuput_read(input, MT8173_SENINF_NCSI2_CTL),
		 mtk_seninf_mux_read(mux, MT8173_SENINF_MUX_CTRL));
}

static void mtk_seninf_mt8173_stop(struct mtk_seninf *priv,
				   struct mtk_seninf_input *input)
{
	u32 val;

	mutex_lock(&priv->hw_lock);

	val = mtk_seninf_inuput_read(input, MT8173_SENINF_NCSI2_CTL);
	val &= ~(MT8173_SENINF_NCSI2_CTL_DATA_LANE_MASK |
		 MT8173_SENINF_NCSI2_CTL_CLK_LANE_EN);
	mtk_seninf_input_write(input, MT8173_SENINF_NCSI2_CTL, val);

	priv->stream_mask &= ~BIT(input->seninf_id);

	if (!(priv->mclk_mask & BIT(input->seninf_id))) {
		val = mtk_seninf_read(priv, SENINF_TOP_CTRL);
		val &= ~BIT(10 + input->seninf_id);
		mtk_seninf_write(priv, SENINF_TOP_CTRL, val);
	}

	mutex_unlock(&priv->hw_lock);

	mtk_seninf_mt8173_phy_power_off(input);
}

static int mtk_seninf_mclk_prepare(struct clk_hw *hw)
{
	struct mtk_seninf_mclk *mclk = container_of(hw, struct mtk_seninf_mclk, hw);
	struct mtk_seninf *priv = mclk->priv;
	void __iomem *ch_base = priv->base + priv->conf->stride * mclk->idx;
	u32 val;
	int ret;

	ret = pm_runtime_resume_and_get(priv->dev);
	if (ret < 0)
		return ret;

	mutex_lock(&priv->hw_lock);
	val = mtk_seninf_read(priv, SENINF_TOP_CTRL);
	val |= BIT(10 + mclk->idx);
	mtk_seninf_write(priv, SENINF_TOP_CTRL, val);

	val = readl(ch_base + MT8173_SENINF_CTRL);
	val |= MT8173_SENINF_CTRL_EN | MT8173_SENINF_CTRL_CSI2_SRC_SEL_MIPI;
	writel(val, ch_base + MT8173_SENINF_CTRL);

	writel(MT8173_SENINF_TG_PH_CNT_MCLK_EN, ch_base + MT8173_SENINF_TG_PH_CNT);
	writel(MT8173_SENINF_TG_SEN_CK_DIV2, ch_base + MT8173_SENINF_TG_SEN_CK);
	priv->mclk_mask |= BIT(mclk->idx);
	mutex_unlock(&priv->hw_lock);

	return 0;
}

static void mtk_seninf_mclk_unprepare(struct clk_hw *hw)
{
	struct mtk_seninf_mclk *mclk = container_of(hw, struct mtk_seninf_mclk, hw);
	struct mtk_seninf *priv = mclk->priv;
	void __iomem *ch_base = priv->base + priv->conf->stride * mclk->idx;
	u32 val;

	mutex_lock(&priv->hw_lock);
	priv->mclk_mask &= ~BIT(mclk->idx);
	writel(0, ch_base + MT8173_SENINF_TG_PH_CNT);
	if (!(priv->stream_mask & BIT(mclk->idx))) {
		val = mtk_seninf_read(priv, SENINF_TOP_CTRL);
		val &= ~BIT(10 + mclk->idx);
		mtk_seninf_write(priv, SENINF_TOP_CTRL, val);
	}
	mutex_unlock(&priv->hw_lock);

	pm_runtime_mark_last_busy(priv->dev);
	pm_runtime_put_autosuspend(priv->dev);
}

static int mtk_seninf_mclk_is_prepared(struct clk_hw *hw)
{
	struct mtk_seninf_mclk *mclk = container_of(hw, struct mtk_seninf_mclk, hw);

	return !!(mclk->priv->mclk_mask & BIT(mclk->idx));
}

static unsigned long mtk_seninf_mclk_recalc_rate(struct clk_hw *hw,
						 unsigned long parent_rate)
{
	return 24000000UL;
}

static const struct clk_ops mtk_seninf_mclk_ops = {
	.prepare = mtk_seninf_mclk_prepare,
	.unprepare = mtk_seninf_mclk_unprepare,
	.is_prepared = mtk_seninf_mclk_is_prepared,
	.recalc_rate = mtk_seninf_mclk_recalc_rate,
};

static int mtk_seninf_register_mclks(struct mtk_seninf *priv)
{
	static const char * const names[2] = { "seninf_mclk1", "seninf_mclk2" };
	struct device *dev = priv->dev;
	struct clk_init_data init = {};
	int i, ret;

	priv->clk_data = devm_kzalloc(dev, struct_size(priv->clk_data, hws, 2),
				      GFP_KERNEL);
	if (!priv->clk_data)
		return -ENOMEM;

	priv->clk_data->num = 2;

	for (i = 0; i < 2; i++) {
		init.name = names[i];
		init.ops = &mtk_seninf_mclk_ops;
		init.num_parents = 0;
		priv->mclks[i].priv = priv;
		priv->mclks[i].idx = i;
		priv->mclks[i].hw.init = &init;

		ret = devm_clk_hw_register(dev, &priv->mclks[i].hw);
		if (ret)
			return ret;

		priv->clk_data->hws[i] = &priv->mclks[i].hw;
	}

	return of_clk_add_hw_provider(dev->of_node, of_clk_hw_onecell_get,
				      priv->clk_data);
}

static void mtk_seninf_start(struct mtk_seninf *priv,
			    struct v4l2_subdev_state *state,
			    struct mtk_seninf_input *input,
			    struct mtk_seninf_mux *mux)
{
	if (priv->conf->is_mt8173) {
		mtk_seninf_mt8173_start(priv, input, mux);
		return;
	}

	phy_power_on(input->phy);

	mtk_seninf_input_setup_csi2_rx(input);
	mtk_seninf_input_setup_csi2(input, state);

	mtk_seninf_mux_setup(mux, input, state);
	mtk_seninf_top_mux_setup(priv, input->seninf_id, mux);
}

static void mtk_seninf_stop(struct mtk_seninf_input *input)
{
	unsigned int val;

	if (input->seninf->conf->is_mt8173) {
		mtk_seninf_mt8173_stop(input->seninf, input);
		return;
	}

	/* Disable CSI2(2.5G) first */
	val = mtk_seninf_inuput_read(input, SENINF_CSI2_CTL);
	val &= ~(SENINF_CSI2_CTL_CLOCK_LANE_EN |
		 SENINF_CSI2_CTL_DATA_LANE3_EN |
		 SENINF_CSI2_CTL_DATA_LANE2_EN |
		 SENINF_CSI2_CTL_DATA_LANE1_EN |
		 SENINF_CSI2_CTL_DATA_LANE0_EN);
	mtk_seninf_input_write(input, SENINF_CSI2_CTL, val);

	phy_power_off(input->phy);
}

/* -----------------------------------------------------------------------------
 * V4L2 Subdev Operations
 */

static int seninf_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct mtk_seninf *priv = sd_to_mtk_seninf(sd);
	struct mtk_seninf_input *input;
	struct mtk_seninf_mux *mux;
	struct v4l2_subdev *source;
	u32 sink_pad;
	int ret;

	/* Stream control can only operate on source pads. */
	if (pad < priv->conf->nb_inputs ||
	    pad >= priv->conf->nb_inputs + priv->conf->nb_outputs)
		return -EINVAL;

	/* Locate the SENINF input and MUX for the source pad. */
	ret = v4l2_subdev_routing_find_opposite_end(&state->routing, pad,
						    0, &sink_pad, NULL);
	if (ret) {
		dev_dbg(priv->dev, "No sink pad routed to source pad %u\n",
			pad);
		return ret;
	}

	input = &priv->inputs[sink_pad];
	mux = &priv->muxes[pad - priv->conf->nb_inputs];

	ret = pm_runtime_resume_and_get(priv->dev);
	if (ret < 0) {
		dev_err(priv->dev, "failed to get pm_runtime: %d\n", ret);
		return ret;
	}

	/* Start the SENINF first and then the source. */
	mtk_seninf_start(priv, state, input, mux);

	source = input->source_sd;
	ret = v4l2_subdev_enable_streams(source, input->source_pad->index, BIT(0));
	if (ret) {
		dev_err(priv->dev, "failed to start source %s: %d\n",
			source->entity.name, ret);
		goto err_no_stream;
	}

	return 0;

err_no_stream:
	mtk_seninf_stop(input);
	pm_runtime_mark_last_busy(priv->dev);
	pm_runtime_put_autosuspend(priv->dev);

	return ret;
}

static int seninf_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct mtk_seninf *priv = sd_to_mtk_seninf(sd);
	struct mtk_seninf_input *input;
	struct v4l2_subdev *source;
	u32 sink_pad;
	int ret;

	/* Stream control can only operate on source pads. */
	if (pad < priv->conf->nb_inputs ||
	    pad >= priv->conf->nb_inputs + priv->conf->nb_outputs)
		return -EINVAL;

	/* Locate the SENINF input.*/
	ret = v4l2_subdev_routing_find_opposite_end(&state->routing, pad,
						    0, &sink_pad, NULL);
	if (ret) {
		dev_dbg(priv->dev, "No sink pad routed to source pad %u\n",
			pad);
		return ret;
	}

	input = &priv->inputs[sink_pad];

	source = input->source_sd;
	ret = v4l2_subdev_disable_streams(source, input->source_pad->index, BIT(0));
	if (ret)
		dev_err(priv->dev,
			"failed to stop source %s: %d\n",
			source->entity.name, ret);

	mtk_seninf_stop(input);
	pm_runtime_mark_last_busy(priv->dev);
	pm_runtime_put_autosuspend(priv->dev);
	return ret;
}

static const struct v4l2_mbus_framefmt mtk_seninf_default_fmt = {
	.code = SENINF_DEFAULT_BUS_FMT,
	.width = SENINF_DEFAULT_WIDTH,
	.height = SENINF_DEFAULT_HEIGHT,
	.field = V4L2_FIELD_NONE,
	.colorspace = V4L2_COLORSPACE_SRGB,
	.xfer_func = V4L2_XFER_FUNC_DEFAULT,
	.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT,
	.quantization = V4L2_QUANTIZATION_DEFAULT,
};

static int __seninf_set_routing(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_krouting *routing)
{
	int ret;

	ret = v4l2_subdev_routing_validate(sd, routing,
					   V4L2_SUBDEV_ROUTING_ONLY_1_TO_1);
	if (ret)
		return ret;

	return v4l2_subdev_set_routing_with_fmt(sd, state, routing,
						&mtk_seninf_default_fmt);
}

static int seninf_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct mtk_seninf *priv = sd_to_mtk_seninf(sd);
	struct v4l2_subdev_route routes[SENINF_MAX_NUM_OUTPUTS] = { };
	struct v4l2_subdev_krouting routing = {
		.routes = routes,
		.num_routes = priv->conf->nb_outputs,
	};
	unsigned int i;

	/*
	 * Initialize one route for supported source pads.
	 * It is a single route from the first sink pad to the source pad,
	 * while on SENINF 5.0 the routing table will map sink pads to source
	 * pads connected to CAMSV 1:1 (skipping the first two source pads
	 * connected to the CAM instances).
	 */
	for (i = 0; i < routing.num_routes; i++) {
		struct v4l2_subdev_route *route = &routes[i];

		route->sink_pad = i;
		route->sink_stream = 0;
		route->source_pad = priv->conf->nb_inputs + i;
		route->source_stream = 0;
		route->flags = V4L2_SUBDEV_ROUTE_FL_ACTIVE;
	}

	return __seninf_set_routing(sd, state, &routing);
}

static int seninf_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	const struct mtk_seninf_format_info *fmtinfo;
	struct mtk_seninf *priv = sd_to_mtk_seninf(sd);

	if (code->index >= ARRAY_SIZE(mtk_seninf_formats))
		return -EINVAL;

	fmtinfo = &mtk_seninf_formats[code->index];
	if (fmtinfo->flags & MTK_SENINF_FORMAT_INPUT_ONLY &&
	    mtk_seninf_pad_is_source(priv, code->pad))
		return -EINVAL;

	code->code = fmtinfo->code;

	return 0;
}

static int seninf_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *client_info,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct mtk_seninf *priv = sd_to_mtk_seninf(sd);
	const struct mtk_seninf_format_info *fmtinfo;
	struct v4l2_mbus_framefmt *format;

	/*
	 * TODO (?): We should disallow setting formats on the source pad
	 * completely, as the SENINF can't perform any processing. This would
	 * however break usage of the test pattern generator, as there would be
	 * no way to configure formats at all when no active input is selected.
	 */

	/*
	 * Default to the first format if the requested media bus code isn't
	 * supported.
	 */
	fmtinfo = mtk_seninf_format_info(fmt->format.code);
	if (!fmtinfo) {
		fmtinfo = &mtk_seninf_formats[0];
		fmt->format.code = fmtinfo->code;
	}

	/* Interlaced formats are not supported yet. */
	fmt->format.field = V4L2_FIELD_NONE;

	/* Store the format. */
	format = v4l2_subdev_state_get_format(state, fmt->pad, fmt->stream);
	if (!format)
		return -EINVAL;

	*format = fmt->format;

	if (mtk_seninf_pad_is_source(priv, fmt->pad))
		return 0;

	/* Propagate the format to the corresponding source pad. */
	format = v4l2_subdev_state_get_opposite_stream_format(state, fmt->pad,
							      fmt->stream);
	if (!format)
		return -EINVAL;

	*format = fmt->format;

	if (fmtinfo->flags & MTK_SENINF_FORMAT_INPUT_ONLY)
		format->code = fmtinfo->uncompressed;

	return 0;
}

static int seninf_set_routing(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state,
			      enum v4l2_subdev_format_whence which,
			      struct v4l2_subdev_krouting *routing)
{
	return __seninf_set_routing(sd, state, routing);
}

static const struct v4l2_subdev_core_ops seninf_subdev_core_ops = {
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_pad_ops seninf_subdev_pad_ops = {
	.enum_mbus_code = seninf_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = seninf_set_fmt,
	.link_validate = v4l2_subdev_link_validate_default,
	.set_routing = seninf_set_routing,
	.enable_streams = seninf_enable_streams,
	.disable_streams = seninf_disable_streams,
};

static const struct v4l2_subdev_ops seninf_subdev_ops = {
	.core = &seninf_subdev_core_ops,
	.pad = &seninf_subdev_pad_ops,
};

static const struct v4l2_subdev_internal_ops seninf_subdev_internal_ops = {
	.init_state = seninf_init_state,
};

/* -----------------------------------------------------------------------------
 * Media Entity Operations
 */

static const struct media_entity_operations seninf_media_ops = {
	.get_fwnode_pad = v4l2_subdev_get_fwnode_pad_1_to_1,
	.link_validate = v4l2_subdev_link_validate,
	.has_pad_interdep = v4l2_subdev_has_pad_interdep,
};

static int seninf_subdev_init(struct mtk_seninf *priv)
{
	const unsigned int num_pads = priv->conf->nb_outputs
		+ priv->conf->nb_inputs;
	struct v4l2_subdev *sd = &priv->subdev;
	struct media_pad *pads = priv->pads;
	struct device *dev = priv->dev;
	unsigned int i;
	int ret;

	/* Initialize the entity. */
	for (i = 0; i < priv->conf->nb_inputs; i++)
		pads[i].flags = MEDIA_PAD_FL_SINK;
	for ( ; i < num_pads; i++)
		pads[i].flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&priv->subdev.entity, num_pads, pads);
	if (ret)
		return ret;

	/* Initialize the subdev and its controls. */
	v4l2_subdev_init(sd, &seninf_subdev_ops);
	sd->internal_ops = &seninf_subdev_internal_ops;
	sd->dev = priv->dev;
	sd->fwnode = dev_fwnode(priv->dev);
	sd->entity.function = MEDIA_ENT_F_VID_IF_BRIDGE;
	sd->entity.ops = &seninf_media_ops;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS |
		V4L2_SUBDEV_FL_STREAMS;
	strscpy(sd->name, dev_name(priv->dev), sizeof(sd->name));
	v4l2_set_subdevdata(sd, priv);

	ret = v4l2_device_register_subdev(&priv->v4l2_dev, sd);
	if (ret) {
		dev_err_probe(dev, ret, "Failed to register subdev\n");
		goto err_subdev;
	}

	ret = v4l2_subdev_init_finalize(sd);
	if (ret)
		goto err_free_handler;

	return 0;

err_free_handler:
	v4l2_ctrl_handler_free(&priv->ctrl_handler);
err_subdev:
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	return ret;
}

static void seninf_subdev_cleanup(struct mtk_seninf *priv)
{
	struct v4l2_subdev *sd = &priv->subdev;

	v4l2_ctrl_handler_free(&priv->ctrl_handler);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
}

/* -----------------------------------------------------------------------------
 * Async Subdev Notifier
 */

struct mtk_seninf_async_subdev {
	struct v4l2_async_connection asc;
	struct mtk_seninf_input *input;
	unsigned int port;
};

static int mtk_seninf_fwnode_parse(struct device *dev, unsigned int id)
{
	static const char * const phy_names[] = {
		"csi0", "csi1", "csi2", "csi0b"
	};
	struct mtk_seninf *priv = dev_get_drvdata(dev);
	struct fwnode_handle *ep, *fwnode;
	struct mtk_seninf_input *input;
	struct mtk_seninf_async_subdev *asd;
	struct v4l2_fwnode_endpoint vep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	unsigned int port;
	int ret;

	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(dev), id, 0, 0);
	if (!ep)
		return 0;

	fwnode = fwnode_graph_get_remote_endpoint(ep);
	ret = v4l2_fwnode_endpoint_parse(ep, &vep);
	if (ret) {
		dev_err(dev, "Failed to parse %p fw\n", to_of_node(fwnode));
		ret = -EINVAL;
		goto out;
	}

	asd = v4l2_async_nf_add_fwnode(&priv->notifier, fwnode,
				       struct mtk_seninf_async_subdev);
	if (IS_ERR(asd)) {
		ret = PTR_ERR(asd);
		goto out;
	}

	port = vep.base.port;
	asd->port = port;

	if (mtk_seninf_pad_is_source(priv, port)) {
		ret = 0;
		goto out;
	}

	input = &priv->inputs[port];

	input->pad = port;
	if (priv->conf->is_mt8173) {
		input->seninf_id = port;
		input->base = priv->base + priv->conf->stride * input->seninf_id;
		input->csi_ana = priv->mipi_ana + MT8173_MIPI_RX_ANA_STRIDE * port;
	} else {
		input->seninf_id = port_to_seninf_id[port];
		input->base = priv->base + priv->conf->stride * input->seninf_id;
	}
	input->seninf = priv;

	input->bus = vep.bus.mipi_csi2;

	if (!priv->conf->is_mt8173) {
		input->phy = devm_phy_get(dev, phy_names[port]);
		if (IS_ERR(input->phy)) {
			dev_err(dev, "failed to get phy: %ld\n", PTR_ERR(input->phy));
			ret = PTR_ERR(input->phy);
			goto out;
		}
	}
	input->phy_mode = (input->bus.num_data_lanes == 2) ?
		SENINF_PHY_MODE_2D1C : SENINF_PHY_MODE_4D1C;

	asd->input = input;

	ret = 0;
out:
	fwnode_handle_put(ep);
	fwnode_handle_put(fwnode);
	return ret;
}


static int mtk_seninf_notifier_bound(struct v4l2_async_notifier *notifier,
				     struct v4l2_subdev *sd,
				     struct v4l2_async_connection *asc)
{
	struct mtk_seninf *priv = container_of(notifier, struct mtk_seninf,
					       notifier);
	struct mtk_seninf_async_subdev *asd =
		container_of(asc, struct mtk_seninf_async_subdev, asc);
	struct device_link *link;
	int ret;

	dev_dbg(priv->dev, "%s bound to SENINF port %u\n", sd->entity.name,
		asd->port);

	if (mtk_seninf_pad_is_sink(priv, asd->port)) {
		struct mtk_seninf_input *input = asd->input;
		struct media_pad *source_pad;

		link = device_link_add(priv->dev, sd->dev,
				       priv->conf->is_mt8173 ?
				       DL_FLAG_STATELESS :
				       (DL_FLAG_PM_RUNTIME | DL_FLAG_STATELESS));
		if (!link) {
			dev_err(priv->dev,
				"Failed to create device link from source %s\n",
				sd->name);
			return -EINVAL;
		}

		ret = v4l2_create_fwnode_links_to_pad(sd,
						      &priv->pads[input->pad],
						      MEDIA_LNK_FL_IMMUTABLE |
						      MEDIA_LNK_FL_ENABLED);

		source_pad = media_pad_remote_pad_unique(&priv->pads[input->pad]);
		if (IS_ERR(source_pad)) {
			dev_err(priv->dev, "No connected sensor pad\n");
			return PTR_ERR(source_pad);
		}

		input->source_pad = source_pad;
		input->source_sd = sd;
	} else {
		link = device_link_add(sd->dev, priv->dev,
				       DL_FLAG_PM_RUNTIME | DL_FLAG_STATELESS);
		if (!link) {
			dev_err(priv->dev,
				"Failed to create device link to output %s\n",
				sd->name);
			return -EINVAL;
		}

		ret = media_create_pad_link(&priv->subdev.entity, asd->port,
					    &sd->entity, 0,
					    MEDIA_LNK_FL_IMMUTABLE |
					    MEDIA_LNK_FL_ENABLED);
		dev_dbg(priv->dev, "linked seninf:%u -> %s:0 (ret=%d)\n",
			 asd->port, sd->entity.name, ret);
	}

	if (ret) {
		dev_err(priv->dev, "Failed to create links between SENINF port %u and %s (%d)\n",
			asd->port, sd->entity.name, ret);
		return ret;
	}

	return 0;
}

static int mtk_seninf_notifier_complete(struct v4l2_async_notifier *notifier)
{
	struct mtk_seninf *priv = container_of(notifier, struct mtk_seninf,
					       notifier);
	int ret;

	ret = v4l2_device_register_subdev_nodes(&priv->v4l2_dev);
	if (ret) {
		dev_err(priv->dev, "Failed to register subdev nodes: %d\n",
			ret);
		return ret;
	}

	return 0;
}

static const struct v4l2_async_notifier_operations mtk_seninf_async_ops = {
	.bound = mtk_seninf_notifier_bound,
	.complete = mtk_seninf_notifier_complete,
};

static int mtk_seninf_v4l2_async_register(struct mtk_seninf *priv)
{
	const struct mtk_seninf_conf *conf = priv->conf;
	struct device *dev = priv->dev;
	unsigned int i;
	int ret;

	v4l2_async_nf_init(&priv->notifier, &priv->v4l2_dev);

	for (i = 0; i < conf->nb_inputs + conf->nb_outputs; ++i) {
		ret = mtk_seninf_fwnode_parse(dev, i);

		if (ret) {
			dev_err(dev,
				"Failed to parse endpoint at port %u: %d\n",
				i, ret);
			goto err_clean_notififer;
		}
	}

	priv->notifier.ops = &mtk_seninf_async_ops;
	ret = v4l2_async_nf_register(&priv->notifier);
	if (ret) {
		dev_err(dev, "Failed to register async notifier: %d\n", ret);
		goto err_clean_notififer;
	}
	return 0;

err_clean_notififer:
	v4l2_async_nf_cleanup(&priv->notifier);

	return ret;
}

/* -----------------------------------------------------------------------------
 * Probe & Remove
 */

static int mtk_seninf_v4l2_register(struct mtk_seninf *priv)
{
	struct device *dev = priv->dev;
	int ret;

	/* Initialize media device & v4l2_device. */
	struct media_device *media_dev = &priv->media_dev;
	const struct mtk_seninf_conf *conf = priv->conf;

	media_dev->dev = dev;
	strscpy(media_dev->model, conf->model, sizeof(media_dev->model));
	media_dev->hw_revision = 0;
	media_device_init(media_dev);

	priv->v4l2_dev.mdev = &priv->media_dev;

	ret = v4l2_device_register(dev, &priv->v4l2_dev);
	if (ret) {
		dev_err_probe(dev, ret, "Failed to register V4L2 device\n");
		goto err_clean_media;
	}

	 /* Initialize and register the SENINF subdev. */
	ret = seninf_subdev_init(priv);
	if (ret)
		goto err_unreg_v4l2;

	/* Set up async device */
	ret = mtk_seninf_v4l2_async_register(priv);
	if (ret) {
		dev_err_probe(dev, ret,
			      "Failed to register v4l2 async notifier\n");
		goto err_subdev_cleanup;
	}

	/* Register media device */
	ret = media_device_register(&priv->media_dev);
	if (ret) {
		dev_err_probe(dev, ret, "Failed to register media device\n");
		goto err_unreg_notifier;
	}

	return 0;

err_unreg_notifier:
	v4l2_async_nf_unregister(&priv->notifier);
err_subdev_cleanup:
	seninf_subdev_cleanup(priv);
err_unreg_v4l2:
	v4l2_device_unregister(&priv->v4l2_dev);
err_clean_media:
	media_device_cleanup(&priv->media_dev);
	return ret;
}

#ifdef CONFIG_PM
static int seninf_pm_suspend(struct device *dev)
{
	struct mtk_seninf *priv = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(priv->num_clks, priv->clks);

	return 0;
}

static int seninf_pm_resume(struct device *dev)
{
	struct mtk_seninf *priv = dev_get_drvdata(dev);
	int ret;

	ret = clk_bulk_prepare_enable(priv->num_clks, priv->clks);
	if (ret) {
		dev_err(dev, "failed to enable clocks: %d\n", ret);
		return ret;
	}

	if (!priv->conf->is_mt8173)
		mtk_seninf_csi2_setup_phy(priv);

	return 0;
}
#endif

static const struct dev_pm_ops runtime_pm_ops = {
	SET_RUNTIME_PM_OPS(seninf_pm_suspend, seninf_pm_resume, NULL)
	SET_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				pm_runtime_force_resume)
};

static const char * const seninf_8365_clks[] = { "camsys", "top_mux" };
static const char * const seninf_8173_clks[] = {
	"cam_smi", "cam_cam", "sen_tg", "sen_cam", "camtg_sel",
};

static int seninf_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_seninf *priv;
	unsigned int i;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->conf = device_get_match_data(dev);
	mutex_init(&priv->hw_lock);

	dev_set_drvdata(dev, priv);
	priv->dev = dev;

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	if (priv->conf->is_mt8173) {
		priv->mipi_ana = devm_platform_ioremap_resource(pdev, 1);
		if (IS_ERR(priv->mipi_ana))
			return dev_err_probe(dev, PTR_ERR(priv->mipi_ana),
					     "Failed to map mipi_ana\n");

		priv->mipi_cfg = devm_platform_ioremap_resource_byname(pdev, "mipi_cfg");
		if (IS_ERR(priv->mipi_cfg))
			priv->mipi_cfg = NULL;
	}

	priv->num_clks = priv->conf->num_clks;
	priv->clks = devm_kcalloc(dev, priv->num_clks,
				  sizeof(*priv->clks), GFP_KERNEL);
	if (!priv->clks)
		return -ENOMEM;

	for (i = 0; i < priv->num_clks; ++i)
		priv->clks[i].id = priv->conf->clk_names[i];

	ret = devm_clk_bulk_get(dev, priv->num_clks, priv->clks);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get seninf clocks\n");

	for (i = 0; i < priv->conf->nb_muxes; ++i) {
		struct mtk_seninf_mux *mux = &priv->muxes[i];

		mux->pad = priv->conf->nb_inputs + i;
		mux->mux_id = priv->conf->mux_offset + i;
		mux->base = priv->base + priv->conf->stride * mux->mux_id;
		mux->seninf = priv;
	}

	pm_runtime_set_autosuspend_delay(dev, 100);
	pm_runtime_use_autosuspend(dev);
	devm_pm_runtime_enable(dev);

	if (priv->conf->is_mt8173) {
		ret = mtk_seninf_register_mclks(priv);
		if (ret)
			return dev_err_probe(dev, ret,
					     "Failed to register MCLK provider\n");
	}

	ret = mtk_seninf_v4l2_register(priv);
	if (ret && priv->conf->is_mt8173)
		of_clk_del_provider(dev->of_node);

	return ret;
}

static void seninf_remove(struct platform_device *pdev)
{
	struct mtk_seninf *priv = dev_get_drvdata(&pdev->dev);

	if (priv->conf->is_mt8173)
		of_clk_del_provider(pdev->dev.of_node);

	media_device_unregister(&priv->media_dev);
	media_device_cleanup(&priv->media_dev);
	v4l2_async_nf_unregister(&priv->notifier);
	v4l2_async_nf_cleanup(&priv->notifier);
	v4l2_device_unregister_subdev(&priv->subdev);
	seninf_subdev_cleanup(priv);
	v4l2_device_unregister(&priv->v4l2_dev);
	mutex_destroy(&priv->hw_lock);
}

static const struct mtk_seninf_conf seninf_8365_conf = {
	.model = "mtk-camsys-3.0",
	.nb_inputs = 4,
	.nb_muxes = 6,
	.nb_outputs = 4,
	.is_mt8173 = false,
	.stride = 0x1000,
	.mux_offset = 0,
	.clk_names = seninf_8365_clks,
	.num_clks = ARRAY_SIZE(seninf_8365_clks),
};

static const struct mtk_seninf_conf seninf_8173_conf = {
	.model = "mtk-camsys-3.0",
	.nb_inputs = 2,
	.nb_muxes = 2,
	.nb_outputs = 2,
	.is_mt8173 = true,
	.stride = MT8173_SENINF_STRIDE,
	.mux_offset = 2,
	.clk_names = seninf_8173_clks,
	.num_clks = ARRAY_SIZE(seninf_8173_clks),
};

static const struct of_device_id mtk_seninf_of_match[] = {
	{ .compatible = "mediatek,mt8173-seninf", .data = &seninf_8173_conf },
	{ .compatible = "mediatek,mt8176-seninf", .data = &seninf_8173_conf },
	{ .compatible = "mediatek,mt8365-seninf", .data = &seninf_8365_conf },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, mtk_seninf_of_match);

static struct platform_driver seninf_pdrv = {
	.driver	= {
		.name = "mtk-seninf",
		.pm = &runtime_pm_ops,
		.of_match_table = mtk_seninf_of_match,
	},
	.probe	= seninf_probe,
	.remove	= seninf_remove,
};

module_platform_driver(seninf_pdrv);

MODULE_DESCRIPTION("MTK sensor interface driver");
MODULE_AUTHOR("Louis Kuo <louis.kuo@mediatek.com>");
MODULE_LICENSE("GPL");
