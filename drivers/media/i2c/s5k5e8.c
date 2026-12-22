// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5K5E8 5 Mpixel image sensor driver
 *
 * Based on s5k3m5.c, Copyright (c) 2025 Linaro Ltd.
 * Register tables are the stock values of MediaTek's GPL sensor driver
 * (s5k5e8yxmipiraw).
 *
 * The register map is close to MIPI CCS, with 8-bit registers on a 16-bit
 * address. Wider values are split over consecutive registers, MSB first.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define S5K5E8_LINK_FREQ_418MHZ		(418 * HZ_PER_MHZ)
#define S5K5E8_MCLK_FREQ_24MHZ		(24 * HZ_PER_MHZ)
/* Video timing pixel clock of the stock mode tables, stock value */
#define S5K5E8_PIXEL_RATE		(168 * HZ_PER_MHZ)
#define S5K5E8_DATA_LANES		2

#define S5K5E8_REG_CHIP_ID_HI		CCI_REG8(0x0000)
#define S5K5E8_REG_CHIP_ID_LO		CCI_REG8(0x0001)
#define S5K5E8_CHIP_ID			0x5e80

#define S5K5E8_REG_MODE_SELECT		CCI_REG8(0x0100)
#define S5K5E8_MODE_STANDBY		0x00
#define S5K5E8_MODE_STREAMING		0x01
/* Stock mode tables wait this long in standby before the PLL is set up */
#define S5K5E8_MODE_STANDBY_MS		33

#define S5K5E8_REG_ORIENTATION		CCI_REG8(0x0101)
#define S5K5E8_HFLIP			BIT(0)
#define S5K5E8_VFLIP			BIT(1)

/*
 * 0x0107 holds the I2C address of the sensor. Stock software moves the
 * sensor to 0x2d by writing it, which collides with the rear sensor.
 * It is never written by this driver.
 */

/* 16-bit quantities, written as two 8-bit registers */
#define S5K5E8_REG_EXPOSURE		0x0202
#define S5K5E8_EXPOSURE_MIN		2
#define S5K5E8_EXPOSURE_STEP		1
#define S5K5E8_EXPOSURE_MARGIN		6

#define S5K5E8_REG_AGAIN		0x0204
/* Gain code is 32 * gain; the upper limit is not known, 16x is assumed */
#define S5K5E8_AGAIN_MIN		0x0020
#define S5K5E8_AGAIN_MAX		0x0200
#define S5K5E8_AGAIN_STEP		1
#define S5K5E8_AGAIN_DEFAULT		0x0020

#define S5K5E8_REG_VTS			0x0340
#define S5K5E8_VTS_MAX			0xffff

#define S5K5E8_REG_TEST_PATTERN		CCI_REG8(0x0601)

/* Registers without a documented meaning, written as stock does */
#define S5K5E8_REG_3200			CCI_REG8(0x3200)
#define S5K5E8_REG_3C0D			CCI_REG8(0x3c0d)
#define S5K5E8_REG_PLL2_PD		CCI_REG8(0x3c16)
#define S5K5E8_REG_3C22			CCI_REG8(0x3c22)

#define to_s5k5e8(_sd)			container_of(_sd, struct s5k5e8, sd)

static const s64 s5k5e8_link_freq_menu[] = {
	S5K5E8_LINK_FREQ_418MHZ,
};

/* Indexed by (vflip << 1) | hflip */
static const u32 s5k5e8_mbus_formats[] = {
	MEDIA_BUS_FMT_SGRBG10_1X10,	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,	MEDIA_BUS_FMT_SGBRG10_1X10,
};

/*
 * The pixel array the sensor can address: its CCS limit registers read
 * x_addr_max 2607 and y_addr_max 1959 (0x1184, 0x1186).
 */
#define S5K5E8_NATIVE_WIDTH		2608
#define S5K5E8_NATIVE_HEIGHT		1960

/* Readout window of both modes and the active area: x 8..2599, y 8..1951 */
static const struct v4l2_rect s5k5e8_crop = {
	.left = 8,
	.top = 8,
	.width = 2592,
	.height = 1944,
};

struct s5k5e8_reg_list {
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct s5k5e8_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts;
	u32 exposure;

	const struct s5k5e8_reg_list reg_list;
	/* Written 1 ms after the stream-on command */
	const struct s5k5e8_reg_list stream_on_list;
};

static const char * const s5k5e8_test_pattern_menu[] = {
	"Disabled",
	"Solid colour",
	"Colour bars",
	"Fade to grey colour bars",
};

/* Power-up order of the stock power sequence */
static const char * const s5k5e8_supply_names[] = {
	"vdda",		/* Analogue power */
	"vddio",	/* Digital I/O power */
	"vddd",		/* Digital core power */
};

#define S5K5E8_NUM_SUPPLIES	ARRAY_SIZE(s5k5e8_supply_names)

struct s5k5e8 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *powerdown_gpio;
	struct regulator_bulk_data supplies[S5K5E8_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vflip;
	struct v4l2_ctrl *hflip;

	const struct s5k5e8_mode *mode;
	/* Init table written since the last power-on */
	bool initialized;
	bool powered;
};

/* Stock sensor_init, register meanings unknown */
static const struct cci_reg_sequence s5k5e8_init_regs[] = {
	{ S5K5E8_REG_MODE_SELECT, S5K5E8_MODE_STANDBY },
	{ CCI_REG8(0x3906), 0x7e },
	{ CCI_REG8(0x3c01), 0x0f },
	{ CCI_REG8(0x3c14), 0x00 },
	{ CCI_REG8(0x3235), 0x08 },
	{ CCI_REG8(0x3063), 0x2e },
	{ CCI_REG8(0x307a), 0x10 },
	{ CCI_REG8(0x307b), 0x0e },
	{ CCI_REG8(0x3079), 0x20 },
	{ CCI_REG8(0x3070), 0x05 },
	{ CCI_REG8(0x3067), 0x06 },
	{ CCI_REG8(0x3071), 0x62 },
	{ CCI_REG8(0x3203), 0x43 },
	{ CCI_REG8(0x3205), 0x43 },
	{ CCI_REG8(0x320b), 0x42 },
	{ CCI_REG8(0x3007), 0x00 },
	{ CCI_REG8(0x3008), 0x14 },
	{ CCI_REG8(0x3020), 0x58 },
	{ CCI_REG8(0x300d), 0x34 },
	{ CCI_REG8(0x300e), 0x17 },
	{ CCI_REG8(0x3021), 0x02 },
	{ CCI_REG8(0x3010), 0x59 },
	{ CCI_REG8(0x3002), 0x01 },
	{ CCI_REG8(0x3005), 0x01 },
	{ CCI_REG8(0x3008), 0x04 },
	{ CCI_REG8(0x300f), 0x70 },
	{ CCI_REG8(0x3010), 0x69 },
	{ CCI_REG8(0x3017), 0x10 },
	{ CCI_REG8(0x3019), 0x19 },
	{ CCI_REG8(0x300c), 0x62 },
	{ CCI_REG8(0x3064), 0x10 },
	{ CCI_REG8(0x3c08), 0x0e },
	{ CCI_REG8(0x3c09), 0x10 },
	{ CCI_REG8(0x3c31), 0x0d },
	{ CCI_REG8(0x3c32), 0xac },
	{ CCI_REG8(0x3931), 0x02 },
	{ CCI_REG8(0x3303), 0x02 },
};

/*
 * 24 MHz EXCK, 836 Mbps per lane (0x0820 = 0x0344), 2 lanes. PLL values
 * are stock; their arithmetic is not known.
 */
static const struct cci_reg_sequence s5k5e8_pll_836mbps_regs[] = {
	{ CCI_REG8(0x0136), 0x18 },
	{ CCI_REG8(0x0137), 0x00 },
	{ CCI_REG8(0x0305), 0x06 },
	{ CCI_REG8(0x0306), 0x18 },
	{ CCI_REG8(0x0307), 0xa8 },
	{ CCI_REG8(0x0308), 0x34 },
	{ CCI_REG8(0x0309), 0x42 },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x3c17), 0x00 },
	{ CCI_REG8(0x3c0b), 0x04 },
	{ CCI_REG8(0x3c1c), 0x47 },
	{ CCI_REG8(0x3c1d), 0x15 },
	{ CCI_REG8(0x3c14), 0x04 },
	{ S5K5E8_REG_PLL2_PD, 0x00 },
	{ CCI_REG8(0x0820), 0x03 },
	{ CCI_REG8(0x0821), 0x44 },
	{ CCI_REG8(0x0114), S5K5E8_DATA_LANES - 1 },
};

static const struct cci_reg_sequence s5k5e8_2592x1944_regs[] = {
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x08 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x08 },
	{ CCI_REG8(0x0348), 0x0a },
	{ CCI_REG8(0x0349), 0x27 },
	{ CCI_REG8(0x034a), 0x07 },
	{ CCI_REG8(0x034b), 0x9f },
	{ CCI_REG8(0x034c), 0x0a },
	{ CCI_REG8(0x034d), 0x20 },
	{ CCI_REG8(0x034e), 0x07 },
	{ CCI_REG8(0x034f), 0x98 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x00 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0340), 0x07 },
	{ CCI_REG8(0x0341), 0xb0 },
	{ CCI_REG8(0x0342), 0x0b },
	{ CCI_REG8(0x0343), 0x28 },
	{ CCI_REG8(0x0200), 0x00 },
	{ CCI_REG8(0x0201), 0x00 },
	{ CCI_REG8(0x0202), 0x03 },
	{ CCI_REG8(0x0203), 0xde },
};

/* 2x2 binning of the full window */
static const struct cci_reg_sequence s5k5e8_1296x972_regs[] = {
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x08 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x08 },
	{ CCI_REG8(0x0348), 0x0a },
	{ CCI_REG8(0x0349), 0x27 },
	{ CCI_REG8(0x034a), 0x07 },
	{ CCI_REG8(0x034b), 0x9f },
	{ CCI_REG8(0x034c), 0x05 },
	{ CCI_REG8(0x034d), 0x10 },
	{ CCI_REG8(0x034e), 0x03 },
	{ CCI_REG8(0x034f), 0xcc },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x03 },
	{ CCI_REG8(0x0340), 0x04 },
	{ CCI_REG8(0x0341), 0x26 },
	{ CCI_REG8(0x0342), 0x14 },
	{ CCI_REG8(0x0343), 0x50 },
	{ CCI_REG8(0x0200), 0x00 },
	{ CCI_REG8(0x0201), 0x00 },
	{ CCI_REG8(0x0202), 0x03 },
	{ CCI_REG8(0x0203), 0xde },
};

/* Stock tail of both mode tables, register meanings unknown */
static const struct cci_reg_sequence s5k5e8_mode_tail_regs[] = {
	{ CCI_REG8(0x3303), 0x02 },
	{ CCI_REG8(0x3400), 0x01 },
	{ CCI_REG8(0x323b), 0x02 },
	{ CCI_REG8(0x3301), 0x00 },
	{ CCI_REG8(0x3321), 0x04 },
	{ CCI_REG8(0x3306), 0x00 },
	{ CCI_REG8(0x3307), 0x08 },
	{ CCI_REG8(0x3308), 0x0a },
	{ CCI_REG8(0x3309), 0x27 },
	{ CCI_REG8(0x330a), 0x01 },
	{ CCI_REG8(0x330b), 0x01 },
	{ CCI_REG8(0x330e), 0x00 },
	{ CCI_REG8(0x330f), 0x08 },
	{ CCI_REG8(0x3310), 0x07 },
	{ CCI_REG8(0x3311), 0x9f },
	{ CCI_REG8(0x3312), 0x01 },
	{ CCI_REG8(0x3313), 0x01 },
};

/* Stock writes this only after starting the binned mode */
static const struct cci_reg_sequence s5k5e8_1296x972_stream_on_regs[] = {
	{ S5K5E8_REG_3C22, 0x00 },
};

static const struct s5k5e8_mode s5k5e8_supported_modes[] = {
	{
		.width = 2592,
		.height = 1944,
		.hts = 2856,
		.vts = 1968,
		.exposure = 990,
		.reg_list = {
			.regs = s5k5e8_2592x1944_regs,
			.num_regs = ARRAY_SIZE(s5k5e8_2592x1944_regs),
		},
	},
	{
		.width = 1296,
		.height = 972,
		.hts = 5200,
		.vts = 1062,
		.exposure = 990,
		.reg_list = {
			.regs = s5k5e8_1296x972_regs,
			.num_regs = ARRAY_SIZE(s5k5e8_1296x972_regs),
		},
		.stream_on_list = {
			.regs = s5k5e8_1296x972_stream_on_regs,
			.num_regs = ARRAY_SIZE(s5k5e8_1296x972_stream_on_regs),
		},
	},
};

static int s5k5e8_write16(struct s5k5e8 *s5k5e8, u16 reg, u16 val, int *err)
{
	cci_write(s5k5e8->regmap, CCI_REG8(reg), val >> 8, err);

	return cci_write(s5k5e8->regmap, CCI_REG8(reg + 1), val & 0xff, err);
}

static u32 s5k5e8_get_format_code(struct s5k5e8 *s5k5e8)
{
	unsigned int i;

	i = (s5k5e8->vflip->val ? 2 : 0) | (s5k5e8->hflip->val ? 1 : 0);

	return s5k5e8_mbus_formats[i];
}

/* Flips change the Bayer order: keep the active format in step */
static void s5k5e8_update_format_code(struct s5k5e8 *s5k5e8)
{
	struct v4l2_subdev_state *state;

	state = v4l2_subdev_get_locked_active_state(&s5k5e8->sd);
	if (state)
		v4l2_subdev_state_get_format(state, 0)->code =
			s5k5e8_get_format_code(s5k5e8);
}

static int s5k5e8_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k5e8 *s5k5e8 = container_of(ctrl->handler, struct s5k5e8,
					     ctrl_handler);
	const struct s5k5e8_mode *mode = s5k5e8->mode;
	s64 exposure_max;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		exposure_max = mode->height + ctrl->val - S5K5E8_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(s5k5e8->exposure,
					 s5k5e8->exposure->minimum,
					 exposure_max,
					 s5k5e8->exposure->step,
					 s5k5e8->exposure->default_value);
	}

	if (ctrl->id == V4L2_CID_HFLIP || ctrl->id == V4L2_CID_VFLIP)
		s5k5e8_update_format_code(s5k5e8);

	/* Controls are applied when the sensor is powered up for streaming */
	if (!pm_runtime_get_if_active(s5k5e8->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		s5k5e8_write16(s5k5e8, S5K5E8_REG_AGAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_EXPOSURE:
		s5k5e8_write16(s5k5e8, S5K5E8_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		s5k5e8_write16(s5k5e8, S5K5E8_REG_VTS,
			       mode->height + ctrl->val, &ret);
		break;
	case V4L2_CID_HBLANK:
		/* Follows the mode: the line length is in its register list */
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(s5k5e8->regmap, S5K5E8_REG_TEST_PATTERN,
			  ctrl->val, &ret);
		/* stock value */
		cci_write(s5k5e8->regmap, S5K5E8_REG_3200, 0x00, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_write(s5k5e8->regmap, S5K5E8_REG_ORIENTATION,
			  (s5k5e8->hflip->val ? S5K5E8_HFLIP : 0) |
			  (s5k5e8->vflip->val ? S5K5E8_VFLIP : 0), &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(s5k5e8->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5k5e8_ctrl_ops = {
	.s_ctrl = s5k5e8_set_ctrl,
};

static int s5k5e8_init_controls(struct s5k5e8 *s5k5e8)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &s5k5e8->ctrl_handler;
	const struct s5k5e8_mode *mode = s5k5e8->mode;
	struct v4l2_fwnode_device_properties props;
	s64 hblank, vblank, exposure_max;
	int ret;

	v4l2_ctrl_handler_init(ctrl_hdlr, 11);

	s5k5e8->link_freq =
		v4l2_ctrl_new_int_menu(ctrl_hdlr, &s5k5e8_ctrl_ops,
				       V4L2_CID_LINK_FREQ,
				       ARRAY_SIZE(s5k5e8_link_freq_menu) - 1,
				       0, s5k5e8_link_freq_menu);
	if (s5k5e8->link_freq)
		s5k5e8->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	s5k5e8->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e8_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       S5K5E8_PIXEL_RATE,
					       S5K5E8_PIXEL_RATE, 1,
					       S5K5E8_PIXEL_RATE);

	hblank = mode->hts - mode->width;
	s5k5e8->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e8_ctrl_ops,
					   V4L2_CID_HBLANK, hblank,
					   hblank, 1, hblank);
	if (s5k5e8->hblank)
		s5k5e8->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	s5k5e8->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e8_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   S5K5E8_VTS_MAX - mode->height, 1,
					   vblank);

	v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e8_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5K5E8_AGAIN_MIN, S5K5E8_AGAIN_MAX,
			  S5K5E8_AGAIN_STEP, S5K5E8_AGAIN_DEFAULT);

	exposure_max = mode->vts - S5K5E8_EXPOSURE_MARGIN;
	s5k5e8->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e8_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K5E8_EXPOSURE_MIN,
					     exposure_max,
					     S5K5E8_EXPOSURE_STEP,
					     mode->exposure);

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &s5k5e8_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5k5e8_test_pattern_menu) - 1,
				     0, 0, s5k5e8_test_pattern_menu);

	s5k5e8->hflip = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e8_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (s5k5e8->hflip)
		s5k5e8->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	s5k5e8->vflip = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e8_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (s5k5e8->vflip)
		s5k5e8->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		goto error_free_hdlr;
	}

	ret = v4l2_fwnode_device_parse(s5k5e8->dev, &props);
	if (ret)
		goto error_free_hdlr;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &s5k5e8_ctrl_ops,
					      &props);
	if (ret)
		goto error_free_hdlr;

	s5k5e8->sd.ctrl_handler = ctrl_hdlr;

	return 0;

error_free_hdlr:
	v4l2_ctrl_handler_free(ctrl_hdlr);

	return ret;
}

static int s5k5e8_write_init(struct s5k5e8 *s5k5e8)
{
	int ret;

	ret = cci_multi_reg_write(s5k5e8->regmap, s5k5e8_init_regs,
				  ARRAY_SIZE(s5k5e8_init_regs), NULL);
	if (ret)
		return ret;

	s5k5e8->initialized = true;

	return 0;
}

static int s5k5e8_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5k5e8 *s5k5e8 = to_s5k5e8(sd);
	const struct s5k5e8_mode *mode = s5k5e8->mode;
	int ret;

	ret = pm_runtime_resume_and_get(s5k5e8->dev);
	if (ret)
		return ret;

	/* Stock writes the init table once per power-up, at open */
	if (!s5k5e8->initialized) {
		ret = s5k5e8_write_init(s5k5e8);
		if (ret)
			goto error;
	}

	/* Every stock mode table starts in standby and waits before the PLL */
	cci_write(s5k5e8->regmap, S5K5E8_REG_MODE_SELECT, S5K5E8_MODE_STANDBY,
		  &ret);
	if (ret)
		goto error;
	msleep(S5K5E8_MODE_STANDBY_MS);

	cci_multi_reg_write(s5k5e8->regmap, s5k5e8_pll_836mbps_regs,
			    ARRAY_SIZE(s5k5e8_pll_836mbps_regs), &ret);
	cci_multi_reg_write(s5k5e8->regmap, mode->reg_list.regs,
			    mode->reg_list.num_regs, &ret);
	cci_multi_reg_write(s5k5e8->regmap, s5k5e8_mode_tail_regs,
			    ARRAY_SIZE(s5k5e8_mode_tail_regs), &ret);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(s5k5e8->sd.ctrl_handler);
	if (ret)
		goto error;

	/* Stock stream-on sequence */
	cci_write(s5k5e8->regmap, S5K5E8_REG_PLL2_PD, 0x00, &ret);
	cci_write(s5k5e8->regmap, S5K5E8_REG_3C0D, 0x04, &ret);
	cci_write(s5k5e8->regmap, S5K5E8_REG_MODE_SELECT,
		  S5K5E8_MODE_STREAMING, &ret);
	if (ret)
		goto error_stop;

	usleep_range(1000, 1100);

	if (mode->stream_on_list.num_regs)
		cci_multi_reg_write(s5k5e8->regmap, mode->stream_on_list.regs,
				    mode->stream_on_list.num_regs, &ret);
	cci_write(s5k5e8->regmap, S5K5E8_REG_3C0D, 0x00, &ret);
	if (ret)
		goto error_stop;

	__v4l2_ctrl_grab(s5k5e8->vflip, true);
	__v4l2_ctrl_grab(s5k5e8->hflip, true);

	return 0;

error_stop:
	cci_write(s5k5e8->regmap, S5K5E8_REG_MODE_SELECT,
		  S5K5E8_MODE_STANDBY, NULL);
error:
	dev_err(s5k5e8->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(s5k5e8->dev);

	return ret;
}

static int s5k5e8_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5k5e8 *s5k5e8 = to_s5k5e8(sd);
	const struct s5k5e8_mode *mode = s5k5e8->mode;
	u64 frame_us;
	int ret;

	ret = cci_write(s5k5e8->regmap, S5K5E8_REG_MODE_SELECT,
			S5K5E8_MODE_STANDBY, NULL);
	if (ret)
		dev_err(s5k5e8->dev, "failed to stop streaming: %d\n", ret);

	/* Stock waits one frame after stream off */
	frame_us = div_u64((u64)mode->hts *
			   (mode->height + s5k5e8->vblank->val) * USEC_PER_SEC,
			   S5K5E8_PIXEL_RATE);
	fsleep(frame_us);

	__v4l2_ctrl_grab(s5k5e8->vflip, false);
	__v4l2_ctrl_grab(s5k5e8->hflip, false);

	pm_runtime_put_autosuspend(s5k5e8->dev);

	return ret;
}

static void s5k5e8_update_pad_format(struct s5k5e8 *s5k5e8,
				     const struct s5k5e8_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = s5k5e8_get_format_code(s5k5e8);
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5k5e8_set_mode(struct s5k5e8 *s5k5e8,
			   const struct s5k5e8_mode *mode)
{
	const struct s5k5e8_mode *prev = s5k5e8->mode;
	s64 hblank, vblank, exposure_max;
	int ret;

	/* The control handlers below use the new mode */
	s5k5e8->mode = mode;

	hblank = mode->hts - mode->width;
	ret = __v4l2_ctrl_modify_range(s5k5e8->hblank, hblank, hblank, 1,
				       hblank);
	if (ret)
		goto restore;

	vblank = mode->vts - mode->height;
	ret = __v4l2_ctrl_modify_range(s5k5e8->vblank, vblank,
				       S5K5E8_VTS_MAX - mode->height, 1,
				       vblank);
	if (ret)
		goto restore;

	ret = __v4l2_ctrl_s_ctrl(s5k5e8->vblank, vblank);
	if (ret)
		goto restore;

	exposure_max = mode->vts - S5K5E8_EXPOSURE_MARGIN;
	ret = __v4l2_ctrl_modify_range(s5k5e8->exposure, S5K5E8_EXPOSURE_MIN,
				       exposure_max, S5K5E8_EXPOSURE_STEP,
				       mode->exposure);
	if (ret)
		goto restore;

	ret = __v4l2_ctrl_s_ctrl(s5k5e8->exposure, mode->exposure);
	if (ret)
		goto restore;

	return 0;

restore:
	s5k5e8->mode = prev;

	return ret;
}

static int s5k5e8_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct s5k5e8 *s5k5e8 = to_s5k5e8(sd);
	const struct s5k5e8_mode *mode;
	int ret;

	mode = v4l2_find_nearest_size(s5k5e8_supported_modes,
				      ARRAY_SIZE(s5k5e8_supported_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	s5k5e8_update_pad_format(s5k5e8, mode, &fmt->format);

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || s5k5e8->mode == mode)
		goto set_format;

	if (v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	ret = s5k5e8_set_mode(s5k5e8, mode);
	if (ret)
		return ret;

set_format:
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int s5k5e8_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct s5k5e8 *s5k5e8 = to_s5k5e8(sd);

	if (code->index > 0)
		return -EINVAL;

	code->code = s5k5e8_get_format_code(s5k5e8);

	return 0;
}

static int s5k5e8_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct s5k5e8 *s5k5e8 = to_s5k5e8(sd);

	if (fse->index >= ARRAY_SIZE(s5k5e8_supported_modes))
		return -EINVAL;

	if (fse->code != s5k5e8_get_format_code(s5k5e8))
		return -EINVAL;

	fse->min_width = s5k5e8_supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = s5k5e8_supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int s5k5e8_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r = s5k5e8_crop;
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = S5K5E8_NATIVE_WIDTH;
		sel->r.height = S5K5E8_NATIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5k5e8_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct s5k5e8 *s5k5e8 = to_s5k5e8(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = s5k5e8->mode->width,
			.height = s5k5e8->mode->height,
		},
	};

	return s5k5e8_set_pad_format(sd, NULL, state, &fmt);
}

/*
 * Stock powers the sensor and writes the init table, which leaves it in
 * standby, before the receiver is set up and calibrated.
 */
static int s5k5e8_pre_streamon(struct v4l2_subdev *sd, u32 flags)
{
	struct s5k5e8 *s5k5e8 = to_s5k5e8(sd);
	struct v4l2_subdev_state *state;
	int ret;

	ret = pm_runtime_resume_and_get(s5k5e8->dev);
	if (ret)
		return ret;

	state = v4l2_subdev_lock_and_get_active_state(sd);
	if (!s5k5e8->initialized)
		ret = s5k5e8_write_init(s5k5e8);
	v4l2_subdev_unlock_state(state);

	if (ret)
		pm_runtime_put_autosuspend(s5k5e8->dev);

	return ret;
}

static int s5k5e8_post_streamoff(struct v4l2_subdev *sd)
{
	pm_runtime_put_autosuspend(to_s5k5e8(sd)->dev);

	return 0;
}

static const struct v4l2_subdev_video_ops s5k5e8_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
	.pre_streamon = s5k5e8_pre_streamon,
	.post_streamoff = s5k5e8_post_streamoff,
};

static const struct v4l2_subdev_pad_ops s5k5e8_pad_ops = {
	.set_fmt = s5k5e8_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = s5k5e8_get_selection,
	.enum_mbus_code = s5k5e8_enum_mbus_code,
	.enum_frame_size = s5k5e8_enum_frame_size,
	.enable_streams = s5k5e8_enable_streams,
	.disable_streams = s5k5e8_disable_streams,
};

static const struct v4l2_subdev_ops s5k5e8_subdev_ops = {
	.video = &s5k5e8_video_ops,
	.pad = &s5k5e8_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k5e8_internal_ops = {
	.init_state = s5k5e8_init_state,
};

static const struct media_entity_operations s5k5e8_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int s5k5e8_identify_sensor(struct s5k5e8 *s5k5e8)
{
	u64 hi = 0, lo = 0;
	int ret = 0;
	u16 id;

	cci_read(s5k5e8->regmap, S5K5E8_REG_CHIP_ID_HI, &hi, &ret);
	cci_read(s5k5e8->regmap, S5K5E8_REG_CHIP_ID_LO, &lo, &ret);
	if (ret) {
		dev_err(s5k5e8->dev, "failed to read chip id: %d\n", ret);
		return ret;
	}

	id = (hi << 8) | lo;
	if (id != S5K5E8_CHIP_ID) {
		dev_err(s5k5e8->dev, "chip id mismatch: %x!=%x\n",
			S5K5E8_CHIP_ID, id);
		return -ENODEV;
	}

	return 0;
}

static int s5k5e8_check_hwcfg(struct s5k5e8 *s5k5e8)
{
	struct fwnode_handle *fwnode = dev_fwnode(s5k5e8->dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	unsigned long freq_bitmap;
	int ret;

	if (!fwnode)
		return -ENODEV;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5K5E8_DATA_LANES) {
		dev_err(s5k5e8->dev, "Invalid number of data lanes: %u\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto endpoint_free;
	}

	ret = v4l2_link_freq_to_bitmap(s5k5e8->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5k5e8_link_freq_menu,
				       ARRAY_SIZE(s5k5e8_link_freq_menu),
				       &freq_bitmap);

endpoint_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

/*
 * Stock order: the MCLK divider runs before the rails come up, the MCLK
 * output is enabled last, after reset release. 1 ms between steps.
 */
static int s5k5e8_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k5e8 *s5k5e8 = to_s5k5e8(sd);
	unsigned int i;
	int ret;

	if (s5k5e8->powered)
		return 0;

	s5k5e8->initialized = false;

	ret = clk_prepare(s5k5e8->mclk);
	if (ret)
		return ret;

	gpiod_set_value_cansleep(s5k5e8->powerdown_gpio, 1);
	usleep_range(1000, 1100);
	gpiod_set_value_cansleep(s5k5e8->reset_gpio, 1);
	usleep_range(1000, 1100);

	for (i = 0; i < S5K5E8_NUM_SUPPLIES; i++) {
		ret = regulator_enable(s5k5e8->supplies[i].consumer);
		if (ret)
			goto disable_regulators;
		usleep_range(1000, 1100);
	}

	gpiod_set_value_cansleep(s5k5e8->powerdown_gpio, 0);
	usleep_range(1000, 1100);
	gpiod_set_value_cansleep(s5k5e8->reset_gpio, 0);
	usleep_range(1000, 1100);

	ret = clk_enable(s5k5e8->mclk);
	if (ret)
		goto assert_gpios;

	/* 1 ms after MCLK plus 10 ms for the supplies to settle, stock values */
	usleep_range(11000, 12000);

	s5k5e8->powered = true;

	return 0;

assert_gpios:
	gpiod_set_value_cansleep(s5k5e8->reset_gpio, 1);
	gpiod_set_value_cansleep(s5k5e8->powerdown_gpio, 1);
disable_regulators:
	while (i--)
		regulator_disable(s5k5e8->supplies[i].consumer);
	clk_unprepare(s5k5e8->mclk);

	return ret;
}

static int s5k5e8_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k5e8 *s5k5e8 = to_s5k5e8(sd);
	unsigned int i;

	if (!s5k5e8->powered)
		return 0;

	clk_disable(s5k5e8->mclk);
	usleep_range(1000, 1100);
	gpiod_set_value_cansleep(s5k5e8->reset_gpio, 1);
	usleep_range(1000, 1100);
	gpiod_set_value_cansleep(s5k5e8->powerdown_gpio, 1);
	usleep_range(1000, 1100);

	for (i = S5K5E8_NUM_SUPPLIES; i-- > 0;) {
		regulator_disable(s5k5e8->supplies[i].consumer);
		usleep_range(1000, 1100);
	}

	clk_unprepare(s5k5e8->mclk);
	s5k5e8->initialized = false;
	s5k5e8->powered = false;

	return 0;
}

static int s5k5e8_probe(struct i2c_client *client)
{
	struct s5k5e8 *s5k5e8;
	unsigned long freq;
	unsigned int i;
	int ret;

	s5k5e8 = devm_kzalloc_obj(&client->dev, *s5k5e8);
	if (!s5k5e8)
		return -ENOMEM;

	s5k5e8->dev = &client->dev;
	v4l2_i2c_subdev_init(&s5k5e8->sd, client, &s5k5e8_subdev_ops);

	s5k5e8->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5k5e8->regmap))
		return dev_err_probe(s5k5e8->dev, PTR_ERR(s5k5e8->regmap),
				     "failed to init CCI\n");

	s5k5e8->mclk = devm_v4l2_sensor_clk_get(s5k5e8->dev, NULL);
	if (IS_ERR(s5k5e8->mclk))
		return dev_err_probe(s5k5e8->dev, PTR_ERR(s5k5e8->mclk),
				     "failed to get MCLK clock\n");

	freq = clk_get_rate(s5k5e8->mclk);
	if (freq != S5K5E8_MCLK_FREQ_24MHZ)
		return dev_err_probe(s5k5e8->dev, -EINVAL,
				     "MCLK clock frequency %lu is not supported\n",
				     freq);

	ret = s5k5e8_check_hwcfg(s5k5e8);
	if (ret)
		return dev_err_probe(s5k5e8->dev, ret,
				     "failed to check HW configuration\n");

	s5k5e8->reset_gpio = devm_gpiod_get_optional(s5k5e8->dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(s5k5e8->reset_gpio))
		return dev_err_probe(s5k5e8->dev, PTR_ERR(s5k5e8->reset_gpio),
				     "cannot get reset GPIO\n");

	s5k5e8->powerdown_gpio = devm_gpiod_get_optional(s5k5e8->dev,
							 "powerdown",
							 GPIOD_OUT_HIGH);
	if (IS_ERR(s5k5e8->powerdown_gpio))
		return dev_err_probe(s5k5e8->dev,
				     PTR_ERR(s5k5e8->powerdown_gpio),
				     "cannot get powerdown GPIO\n");

	for (i = 0; i < S5K5E8_NUM_SUPPLIES; i++)
		s5k5e8->supplies[i].supply = s5k5e8_supply_names[i];

	ret = devm_regulator_bulk_get(s5k5e8->dev, S5K5E8_NUM_SUPPLIES,
				      s5k5e8->supplies);
	if (ret)
		return dev_err_probe(s5k5e8->dev, ret,
				     "failed to get supply regulators\n");

	ret = s5k5e8_power_on(s5k5e8->dev);
	if (ret)
		return ret;

	ret = s5k5e8_identify_sensor(s5k5e8);
	if (ret) {
		dev_err_probe(s5k5e8->dev, ret, "failed to find sensor\n");
		goto power_off;
	}

	s5k5e8->mode = &s5k5e8_supported_modes[0];
	ret = s5k5e8_init_controls(s5k5e8);
	if (ret) {
		dev_err_probe(s5k5e8->dev, ret, "failed to init controls\n");
		goto power_off;
	}

	s5k5e8->sd.state_lock = s5k5e8->ctrl_handler.lock;
	s5k5e8->sd.internal_ops = &s5k5e8_internal_ops;
	s5k5e8->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5k5e8->sd.entity.ops = &s5k5e8_subdev_entity_ops;
	s5k5e8->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5k5e8->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s5k5e8->sd.entity, 1, &s5k5e8->pad);
	if (ret) {
		dev_err_probe(s5k5e8->dev, ret,
			      "failed to init media entity pads\n");
		goto v4l2_ctrl_handler_free;
	}

	ret = v4l2_subdev_init_finalize(&s5k5e8->sd);
	if (ret < 0) {
		dev_err_probe(s5k5e8->dev, ret,
			      "failed to init subdev state\n");
		goto media_entity_cleanup;
	}

	pm_runtime_set_active(s5k5e8->dev);
	pm_runtime_enable(s5k5e8->dev);

	ret = v4l2_async_register_subdev_sensor(&s5k5e8->sd);
	if (ret < 0) {
		dev_err_probe(s5k5e8->dev, ret,
			      "failed to register V4L2 subdev\n");
		goto subdev_cleanup;
	}

	pm_runtime_set_autosuspend_delay(s5k5e8->dev, 1000);
	pm_runtime_use_autosuspend(s5k5e8->dev);
	pm_runtime_idle(s5k5e8->dev);

	return 0;

subdev_cleanup:
	v4l2_subdev_cleanup(&s5k5e8->sd);
	pm_runtime_disable(s5k5e8->dev);
	pm_runtime_set_suspended(s5k5e8->dev);

media_entity_cleanup:
	media_entity_cleanup(&s5k5e8->sd.entity);

v4l2_ctrl_handler_free:
	v4l2_ctrl_handler_free(s5k5e8->sd.ctrl_handler);

power_off:
	s5k5e8_power_off(s5k5e8->dev);

	return ret;
}

static void s5k5e8_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k5e8 *s5k5e8 = to_s5k5e8(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(s5k5e8->dev);

	if (!pm_runtime_status_suspended(s5k5e8->dev)) {
		s5k5e8_power_off(s5k5e8->dev);
		pm_runtime_set_suspended(s5k5e8->dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(s5k5e8_pm_ops, s5k5e8_power_off,
				 s5k5e8_power_on, NULL);

static const struct of_device_id s5k5e8_of_match[] = {
	{ .compatible = "samsung,s5k5e8" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5k5e8_of_match);

static struct i2c_driver s5k5e8_i2c_driver = {
	.driver = {
		.name = "s5k5e8",
		.pm = pm_ptr(&s5k5e8_pm_ops),
		.of_match_table = s5k5e8_of_match,
	},
	.probe = s5k5e8_probe,
	.remove = s5k5e8_remove,
};

module_i2c_driver(s5k5e8_i2c_driver);

MODULE_DESCRIPTION("Samsung S5K5E8 image sensor driver");
MODULE_LICENSE("GPL");
