// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5K3L8 13 MP image sensor driver
 *
 * Based on s5k3m5.c, Copyright (c) 2025 Linaro Ltd.
 * Register tables are the stock values of MediaTek's GPL sensor driver
 * (s5k3l8mipiraw).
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

#define S5K3L8_LINK_FREQ_562MHZ		(562ULL * HZ_PER_MHZ)
#define S5K3L8_LINK_FREQ_400MHZ		(400ULL * HZ_PER_MHZ)
#define S5K3L8_MCLK_FREQ_24MHZ		(24 * HZ_PER_MHZ)
#define S5K3L8_DATA_LANES		4

/* Register map is similar to MIPI CCS compliant camera sensors */
#define S5K3L8_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5K3L8_CHIP_ID			0x30c8

/* Both streaming and flipping settings are controlled at the same time */
#define S5K3L8_REG_CTRL_MODE		CCI_REG16(0x0100)
#define S5K3L8_MODE_STREAMING		BIT(8)
#define S5K3L8_VFLIP			BIT(1)
#define S5K3L8_HFLIP			BIT(0)

#define S5K3L8_REG_FINE_INTEG		CCI_REG16(0x0200)

#define S5K3L8_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5K3L8_EXPOSURE_MIN		4
#define S5K3L8_EXPOSURE_STEP		1
#define S5K3L8_EXPOSURE_MARGIN		5
#define S5K3L8_EXPOSURE_DEFAULT		0x0200

/* Analogue gain code is 32 * gain, 1x to 16x */
#define S5K3L8_REG_AGAIN		CCI_REG16(0x0204)
#define S5K3L8_AGAIN_MIN		0x0020
#define S5K3L8_AGAIN_MAX		0x0200
#define S5K3L8_AGAIN_STEP		1
#define S5K3L8_AGAIN_DEFAULT		S5K3L8_AGAIN_MIN

#define S5K3L8_REG_VTS			CCI_REG16(0x0340)
#define S5K3L8_VTS_MAX			0xffff

#define S5K3L8_REG_HTS			CCI_REG16(0x0342)
#define S5K3L8_REG_X_ADDR_START		CCI_REG16(0x0344)
#define S5K3L8_REG_Y_ADDR_START		CCI_REG16(0x0346)
#define S5K3L8_REG_X_ADDR_END		CCI_REG16(0x0348)
#define S5K3L8_REG_Y_ADDR_END		CCI_REG16(0x034a)
#define S5K3L8_REG_X_OUTPUT_SIZE	CCI_REG16(0x034c)
#define S5K3L8_REG_Y_OUTPUT_SIZE	CCI_REG16(0x034e)

#define S5K3L8_REG_TEST_PATTERN		CCI_REG16(0x0600)
#define S5K3L8_TEST_PATTERN_ON		0x0308
#define S5K3L8_TEST_PATTERN_OFF		0x0300
#define S5K3L8_REG_TEST_PATTERN_CTRL	CCI_REG16(0x3734)
#define S5K3L8_TEST_PATTERN_CTRL_ON	0x0001
#define S5K3L8_TEST_PATTERN_CTRL_OFF	0x0010
#define S5K3L8_TEST_PATTERN_RAM_OFFSET	0x1082
#define S5K3L8_TEST_PATTERN_RAM_ON	0x0000
#define S5K3L8_TEST_PATTERN_RAM_OFF	0x8010

/* Indirect access: page, offset within the page, auto-incrementing data */
#define S5K3L8_REG_PAGE			CCI_REG16(0x6028)
#define S5K3L8_PAGE_RAM			0x2000
#define S5K3L8_REG_OFFSET		CCI_REG16(0x602a)
#define S5K3L8_REG_DATA			CCI_REG16(0x6f12)

/* 0x7d selects a continuous MIPI clock, 0x7c a gated one */
#define S5K3L8_REG_CLK_MODE		CCI_REG8(0xb0a0)

/* All modes read the same window, 8,8 to 4215,3127 */
#define S5K3L8_ACTIVE_LEFT		8
#define S5K3L8_ACTIVE_TOP		8
#define S5K3L8_ACTIVE_WIDTH		4208
#define S5K3L8_ACTIVE_HEIGHT		3120
/* Pixel array size is a guess: no stock table addresses beyond 4215,3127 */
#define S5K3L8_NATIVE_WIDTH		4216
#define S5K3L8_NATIVE_HEIGHT		3128

#define to_s5k3l8(_sd)			container_of(_sd, struct s5k3l8, sd)

enum {
	S5K3L8_LINK_FREQ_562MHZ_INDEX,
	S5K3L8_LINK_FREQ_400MHZ_INDEX,
};

static const s64 s5k3l8_link_freq_menu[] = {
	[S5K3L8_LINK_FREQ_562MHZ_INDEX] = S5K3L8_LINK_FREQ_562MHZ,
	[S5K3L8_LINK_FREQ_400MHZ_INDEX] = S5K3L8_LINK_FREQ_400MHZ,
};

/* List of supported formats to cover horizontal and vertical flip controls */
static const u32 s5k3l8_mbus_formats[] = {
	MEDIA_BUS_FMT_SGRBG10_1X10,	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,	MEDIA_BUS_FMT_SGBRG10_1X10,
};

struct s5k3l8_reg_list {
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct s5k3l8_mode {
	u32 width;			/* Frame width in pixels */
	u32 height;			/* Frame height in pixels */
	u32 hts;			/* Horizontal timing size */
	u32 vts;			/* Default vertical timing size */
	u64 pixel_rate;			/* Video timing pixel rate */
	unsigned int link_freq_index;

	const struct s5k3l8_reg_list reg_list;	/* Sensor register setting */
};

static const char * const s5k3l8_test_pattern_menu[] = {
	"Disabled",
	/* Stock has a single pattern, code 0x0308; what it shows is unknown */
	"Vendor test pattern",
};

/* In stock power-on order, each followed by its stock delay */
static const char * const s5k3l8_supply_names[] = {
	"vdda",		/* Analog power */
	"vddio",	/* Digital I/O power */
	"vddd",		/* Digital core power */
	"afvdd",	/* Autofocus actuator power, on the same module */
};

static const unsigned int s5k3l8_supply_delays_us[] = {
	1000,
	1000,
	10000,
	10000,
};

#define S5K3L8_NUM_SUPPLIES	ARRAY_SIZE(s5k3l8_supply_names)

/* Firmware patch and analogue setup, stock values of unknown meaning */
static const struct cci_reg_sequence s5k3l8_fw_patch_regs[] = {
	{ S5K3L8_REG_PAGE, 0x4000 },
	{ CCI_REG16(0x6214), 0xffff },
	{ CCI_REG16(0x6216), 0xffff },
	{ CCI_REG16(0x6218), 0x0000 },
	{ CCI_REG16(0x621a), 0x0000 },
	{ S5K3L8_REG_PAGE, 0x2000 },
	{ S5K3L8_REG_OFFSET, 0x2450 },
	{ S5K3L8_REG_DATA, 0x0448 },
	{ S5K3L8_REG_DATA, 0x0349 },
	{ S5K3L8_REG_DATA, 0x0160 },
	{ S5K3L8_REG_DATA, 0xc26a },
	{ S5K3L8_REG_DATA, 0x511a },
	{ S5K3L8_REG_DATA, 0x8180 },
	{ S5K3L8_REG_DATA, 0x00f0 },
	{ S5K3L8_REG_DATA, 0x48b8 },
	{ S5K3L8_REG_DATA, 0x2000 },
	{ S5K3L8_REG_DATA, 0x2588 },
	{ S5K3L8_REG_DATA, 0x2000 },
	{ S5K3L8_REG_DATA, 0x16c0 },
	{ S5K3L8_REG_DATA, 0x0000 },
	{ S5K3L8_REG_DATA, 0x0000 },
	{ S5K3L8_REG_DATA, 0x0000 },
	{ S5K3L8_REG_DATA, 0x0000 },
	{ S5K3L8_REG_DATA, 0x10b5 },
	{ S5K3L8_REG_DATA, 0x00f0 },
	{ S5K3L8_REG_DATA, 0x5df8 },
	{ S5K3L8_REG_DATA, 0x2748 },
	{ S5K3L8_REG_DATA, 0x4078 },
	{ S5K3L8_REG_DATA, 0x0028 },
	{ S5K3L8_REG_DATA, 0x0ad0 },
	{ S5K3L8_REG_DATA, 0x00f0 },
	{ S5K3L8_REG_DATA, 0x5cf8 },
	{ S5K3L8_REG_DATA, 0x2549 },
	{ S5K3L8_REG_DATA, 0xb1f8 },
	{ S5K3L8_REG_DATA, 0x1403 },
	{ S5K3L8_REG_DATA, 0x4200 },
	{ S5K3L8_REG_DATA, 0x2448 },
	{ S5K3L8_REG_DATA, 0x4282 },
	{ S5K3L8_REG_DATA, 0x91f8 },
	{ S5K3L8_REG_DATA, 0x9610 },
	{ S5K3L8_REG_DATA, 0x4187 },
	{ S5K3L8_REG_DATA, 0x10bd },
	{ S5K3L8_REG_DATA, 0x70b5 },
	{ S5K3L8_REG_DATA, 0x0446 },
	{ S5K3L8_REG_DATA, 0x2148 },
	{ S5K3L8_REG_DATA, 0x0022 },
	{ S5K3L8_REG_DATA, 0x4068 },
	{ S5K3L8_REG_DATA, 0x86b2 },
	{ S5K3L8_REG_DATA, 0x050c },
	{ S5K3L8_REG_DATA, 0x3146 },
	{ S5K3L8_REG_DATA, 0x2846 },
	{ S5K3L8_REG_DATA, 0x00f0 },
	{ S5K3L8_REG_DATA, 0x4cf8 },
	{ S5K3L8_REG_DATA, 0x2046 },
	{ S5K3L8_REG_DATA, 0x00f0 },
	{ S5K3L8_REG_DATA, 0x4ef8 },
	{ S5K3L8_REG_DATA, 0x14f8 },
	{ S5K3L8_REG_DATA, 0x680f },
	{ S5K3L8_REG_DATA, 0x6178 },
	{ S5K3L8_REG_DATA, 0x40ea },
	{ S5K3L8_REG_DATA, 0x4100 },
	{ S5K3L8_REG_DATA, 0x1749 },
	{ S5K3L8_REG_DATA, 0xc886 },
	{ S5K3L8_REG_DATA, 0x1848 },
	{ S5K3L8_REG_DATA, 0x2278 },
	{ S5K3L8_REG_DATA, 0x007c },
	{ S5K3L8_REG_DATA, 0x4240 },
	{ S5K3L8_REG_DATA, 0x1348 },
	{ S5K3L8_REG_DATA, 0xa230 },
	{ S5K3L8_REG_DATA, 0x8378 },
	{ S5K3L8_REG_DATA, 0x43ea },
	{ S5K3L8_REG_DATA, 0xc202 },
	{ S5K3L8_REG_DATA, 0x0378 },
	{ S5K3L8_REG_DATA, 0x4078 },
	{ S5K3L8_REG_DATA, 0x9b00 },
	{ S5K3L8_REG_DATA, 0x43ea },
	{ S5K3L8_REG_DATA, 0x4000 },
	{ S5K3L8_REG_DATA, 0x0243 },
	{ S5K3L8_REG_DATA, 0xd0b2 },
	{ S5K3L8_REG_DATA, 0x0882 },
	{ S5K3L8_REG_DATA, 0x3146 },
	{ S5K3L8_REG_DATA, 0x2846 },
	{ S5K3L8_REG_DATA, 0xbde8 },
	{ S5K3L8_REG_DATA, 0x7040 },
	{ S5K3L8_REG_DATA, 0x0122 },
	{ S5K3L8_REG_DATA, 0x00f0 },
	{ S5K3L8_REG_DATA, 0x2ab8 },
	{ S5K3L8_REG_DATA, 0x10b5 },
	{ S5K3L8_REG_DATA, 0x0022 },
	{ S5K3L8_REG_DATA, 0xaff2 },
	{ S5K3L8_REG_DATA, 0x8701 },
	{ S5K3L8_REG_DATA, 0x0b48 },
	{ S5K3L8_REG_DATA, 0x00f0 },
	{ S5K3L8_REG_DATA, 0x2df8 },
	{ S5K3L8_REG_DATA, 0x084c },
	{ S5K3L8_REG_DATA, 0x0022 },
	{ S5K3L8_REG_DATA, 0xaff2 },
	{ S5K3L8_REG_DATA, 0x6d01 },
	{ S5K3L8_REG_DATA, 0x2060 },
	{ S5K3L8_REG_DATA, 0x0848 },
	{ S5K3L8_REG_DATA, 0x00f0 },
	{ S5K3L8_REG_DATA, 0x25f8 },
	{ S5K3L8_REG_DATA, 0x6060 },
	{ S5K3L8_REG_DATA, 0x10bd },
	{ S5K3L8_REG_DATA, 0x0000 },
	{ S5K3L8_REG_DATA, 0x2000 },
	{ S5K3L8_REG_DATA, 0x0550 },
	{ S5K3L8_REG_DATA, 0x2000 },
	{ S5K3L8_REG_DATA, 0x0c60 },
	{ S5K3L8_REG_DATA, 0x4000 },
	{ S5K3L8_REG_DATA, 0xd000 },
	{ S5K3L8_REG_DATA, 0x2000 },
	{ S5K3L8_REG_DATA, 0x2580 },
	{ S5K3L8_REG_DATA, 0x2000 },
	{ S5K3L8_REG_DATA, 0x16f0 },
	{ S5K3L8_REG_DATA, 0x0000 },
	{ S5K3L8_REG_DATA, 0x2221 },
	{ S5K3L8_REG_DATA, 0x0000 },
	{ S5K3L8_REG_DATA, 0x2249 },
	{ S5K3L8_REG_DATA, 0x42f2 },
	{ S5K3L8_REG_DATA, 0x351c },
	{ S5K3L8_REG_DATA, 0xc0f2 },
	{ S5K3L8_REG_DATA, 0x000c },
	{ S5K3L8_REG_DATA, 0x6047 },
	{ S5K3L8_REG_DATA, 0x42f2 },
	{ S5K3L8_REG_DATA, 0xe11c },
	{ S5K3L8_REG_DATA, 0xc0f2 },
	{ S5K3L8_REG_DATA, 0x000c },
	{ S5K3L8_REG_DATA, 0x6047 },
	{ S5K3L8_REG_DATA, 0x40f2 },
	{ S5K3L8_REG_DATA, 0x077c },
	{ S5K3L8_REG_DATA, 0xc0f2 },
	{ S5K3L8_REG_DATA, 0x000c },
	{ S5K3L8_REG_DATA, 0x6047 },
	{ S5K3L8_REG_DATA, 0x42f2 },
	{ S5K3L8_REG_DATA, 0x492c },
	{ S5K3L8_REG_DATA, 0xc0f2 },
	{ S5K3L8_REG_DATA, 0x000c },
	{ S5K3L8_REG_DATA, 0x6047 },
	{ S5K3L8_REG_DATA, 0x4bf2 },
	{ S5K3L8_REG_DATA, 0x453c },
	{ S5K3L8_REG_DATA, 0xc0f2 },
	{ S5K3L8_REG_DATA, 0x000c },
	{ S5K3L8_REG_DATA, 0x6047 },
	{ S5K3L8_REG_DATA, 0x0000 },
	{ S5K3L8_REG_DATA, 0x0000 },
	{ S5K3L8_REG_DATA, 0x0000 },
	{ S5K3L8_REG_DATA, 0x0000 },
	{ S5K3L8_REG_DATA, 0x0000 },
	{ S5K3L8_REG_DATA, 0x0000 },
	{ S5K3L8_REG_DATA, 0x0000 },
	{ S5K3L8_REG_DATA, 0x30c8 },
	{ S5K3L8_REG_DATA, 0x0157 },
	{ S5K3L8_REG_DATA, 0x0000 },
	{ S5K3L8_REG_DATA, 0x0003 },
};

static const struct cci_reg_sequence s5k3l8_init_regs[] = {
	{ S5K3L8_REG_PAGE, 0x2000 },
	{ S5K3L8_REG_OFFSET, 0x1082 },
	{ S5K3L8_REG_DATA, 0x8010 },
	{ S5K3L8_REG_PAGE, 0x4000 },
	{ CCI_REG16(0x31ce), 0x0001 },
	{ S5K3L8_REG_FINE_INTEG, 0x00c6 },
	{ CCI_REG16(0x3734), 0x0010 },
	{ CCI_REG16(0x3736), 0x0001 },
	{ CCI_REG16(0x3738), 0x0001 },
	{ CCI_REG16(0x37cc), 0x0000 },
	{ CCI_REG16(0x3744), 0x0100 },
	{ CCI_REG16(0x3762), 0x0105 },
	{ CCI_REG16(0x3764), 0x0105 },
	{ CCI_REG16(0x376a), 0x00f0 },
	{ CCI_REG16(0x344a), 0x000f },
	{ CCI_REG16(0x344c), 0x003d },
	{ CCI_REG16(0xf460), 0x0020 },
	{ CCI_REG16(0xf414), 0x24c2 },
	{ CCI_REG16(0xf416), 0x0183 },
	{ CCI_REG16(0xf468), 0x0405 },
	{ CCI_REG16(0x3424), 0x0807 },
	{ CCI_REG16(0x3426), 0x0f07 },
	{ CCI_REG16(0x3428), 0x0f07 },
	{ CCI_REG16(0x341e), 0x0804 },
	{ CCI_REG16(0x3420), 0x0c0c },
	{ CCI_REG16(0x3422), 0x2d2d },
	{ CCI_REG16(0xf462), 0x003a },
	{ CCI_REG16(0x3450), 0x0010 },
	{ CCI_REG16(0x3452), 0x0010 },
	{ CCI_REG16(0xf446), 0x0020 },
	{ CCI_REG16(0xf44e), 0x000c },
	{ CCI_REG16(0x31fa), 0x0007 },
	{ CCI_REG16(0x31fc), 0x0161 },
	{ CCI_REG16(0x31fe), 0x0009 },
	{ CCI_REG16(0x3200), 0x000c },
	{ CCI_REG16(0x3202), 0x007f },
	{ CCI_REG16(0x3204), 0x00a2 },
	{ CCI_REG16(0x3206), 0x007d },
	{ CCI_REG16(0x3208), 0x00a4 },
	{ CCI_REG16(0x3334), 0x00a7 },
	{ CCI_REG16(0x3336), 0x00a5 },
	{ CCI_REG16(0x3338), 0x0033 },
	{ CCI_REG16(0x333a), 0x0006 },
	{ CCI_REG16(0x333c), 0x009f },
	{ CCI_REG16(0x333e), 0x008c },
	{ CCI_REG16(0x3340), 0x002d },
	{ CCI_REG16(0x3342), 0x000a },
	{ CCI_REG16(0x3344), 0x002f },
	{ CCI_REG16(0x3346), 0x0008 },
	{ CCI_REG16(0x3348), 0x009f },
	{ CCI_REG16(0x334a), 0x008c },
	{ CCI_REG16(0x334c), 0x002d },
	{ CCI_REG16(0x334e), 0x000a },
	{ CCI_REG16(0x3350), 0x000a },
	{ CCI_REG16(0x320a), 0x007b },
	{ CCI_REG16(0x320c), 0x0161 },
	{ CCI_REG16(0x320e), 0x007f },
	{ CCI_REG16(0x3210), 0x015f },
	{ CCI_REG16(0x3212), 0x007b },
	{ CCI_REG16(0x3214), 0x00b0 },
	{ CCI_REG16(0x3216), 0x0009 },
	{ CCI_REG16(0x3218), 0x0038 },
	{ CCI_REG16(0x321a), 0x0009 },
	{ CCI_REG16(0x321c), 0x0031 },
	{ CCI_REG16(0x321e), 0x0009 },
	{ CCI_REG16(0x3220), 0x0038 },
	{ CCI_REG16(0x3222), 0x0009 },
	{ CCI_REG16(0x3224), 0x007b },
	{ CCI_REG16(0x3226), 0x0001 },
	{ CCI_REG16(0x3228), 0x0010 },
	{ CCI_REG16(0x322a), 0x00a2 },
	{ CCI_REG16(0x322c), 0x00b1 },
	{ CCI_REG16(0x322e), 0x0002 },
	{ CCI_REG16(0x3230), 0x015d },
	{ CCI_REG16(0x3232), 0x0001 },
	{ CCI_REG16(0x3234), 0x015d },
	{ CCI_REG16(0x3236), 0x0001 },
	{ CCI_REG16(0x3238), 0x000b },
	{ CCI_REG16(0x323a), 0x0016 },
	{ CCI_REG16(0x323c), 0x000d },
	{ CCI_REG16(0x323e), 0x001c },
	{ CCI_REG16(0x3240), 0x000d },
	{ CCI_REG16(0x3242), 0x0054 },
	{ CCI_REG16(0x3244), 0x007b },
	{ CCI_REG16(0x3246), 0x00cc },
	{ CCI_REG16(0x3248), 0x015d },
	{ CCI_REG16(0x324a), 0x007e },
	{ CCI_REG16(0x324c), 0x0095 },
	{ CCI_REG16(0x324e), 0x0085 },
	{ CCI_REG16(0x3250), 0x009d },
	{ CCI_REG16(0x3252), 0x008d },
	{ CCI_REG16(0x3254), 0x009d },
	{ CCI_REG16(0x3256), 0x007e },
	{ CCI_REG16(0x3258), 0x0080 },
	{ CCI_REG16(0x325a), 0x0001 },
	{ CCI_REG16(0x325c), 0x0005 },
	{ CCI_REG16(0x325e), 0x0085 },
	{ CCI_REG16(0x3260), 0x009d },
	{ CCI_REG16(0x3262), 0x0001 },
	{ CCI_REG16(0x3264), 0x0005 },
	{ CCI_REG16(0x3266), 0x007e },
	{ CCI_REG16(0x3268), 0x0080 },
	{ CCI_REG16(0x326a), 0x0053 },
	{ CCI_REG16(0x326c), 0x007d },
	{ CCI_REG16(0x326e), 0x00cb },
	{ CCI_REG16(0x3270), 0x015e },
	{ CCI_REG16(0x3272), 0x0001 },
	{ CCI_REG16(0x3274), 0x0005 },
	{ CCI_REG16(0x3276), 0x0009 },
	{ CCI_REG16(0x3278), 0x000c },
	{ CCI_REG16(0x327a), 0x007e },
	{ CCI_REG16(0x327c), 0x0098 },
	{ CCI_REG16(0x327e), 0x0009 },
	{ CCI_REG16(0x3280), 0x000c },
	{ CCI_REG16(0x3282), 0x007e },
	{ CCI_REG16(0x3284), 0x0080 },
	{ CCI_REG16(0x3286), 0x0044 },
	{ CCI_REG16(0x3288), 0x0163 },
	{ CCI_REG16(0x328a), 0x0045 },
	{ CCI_REG16(0x328c), 0x0047 },
	{ CCI_REG16(0x328e), 0x007d },
	{ CCI_REG16(0x3290), 0x0080 },
	{ CCI_REG16(0x3292), 0x015f },
	{ CCI_REG16(0x3294), 0x0162 },
	{ CCI_REG16(0x3296), 0x007d },
	{ CCI_REG16(0x3298), 0x0000 },
	{ CCI_REG16(0x329a), 0x0000 },
	{ CCI_REG16(0x329c), 0x0000 },
	{ CCI_REG16(0x329e), 0x0000 },
	{ CCI_REG16(0x32a0), 0x0008 },
	{ CCI_REG16(0x32a2), 0x0010 },
	{ CCI_REG16(0x32a4), 0x0018 },
	{ CCI_REG16(0x32a6), 0x0020 },
	{ CCI_REG16(0x32a8), 0x0000 },
	{ CCI_REG16(0x32aa), 0x0008 },
	{ CCI_REG16(0x32ac), 0x0010 },
	{ CCI_REG16(0x32ae), 0x0018 },
	{ CCI_REG16(0x32b0), 0x0020 },
	{ CCI_REG16(0x32b2), 0x0020 },
	{ CCI_REG16(0x32b4), 0x0020 },
	{ CCI_REG16(0x32b6), 0x0020 },
	{ CCI_REG16(0x32b8), 0x0000 },
	{ CCI_REG16(0x32ba), 0x0000 },
	{ CCI_REG16(0x32bc), 0x0000 },
	{ CCI_REG16(0x32be), 0x0000 },
	{ CCI_REG16(0x32c0), 0x0000 },
	{ CCI_REG16(0x32c2), 0x0000 },
	{ CCI_REG16(0x32c4), 0x0000 },
	{ CCI_REG16(0x32c6), 0x0000 },
	{ CCI_REG16(0x32c8), 0x0000 },
	{ CCI_REG16(0x32ca), 0x0000 },
	{ CCI_REG16(0x32cc), 0x0000 },
	{ CCI_REG16(0x32ce), 0x0000 },
	{ CCI_REG16(0x32d0), 0x0000 },
	{ CCI_REG16(0x32d2), 0x0000 },
	{ CCI_REG16(0x32d4), 0x0000 },
	{ CCI_REG16(0x32d6), 0x0000 },
	{ CCI_REG16(0x32d8), 0x0000 },
	{ CCI_REG16(0x32da), 0x0000 },
	{ CCI_REG16(0x32dc), 0x0000 },
	{ CCI_REG16(0x32de), 0x0000 },
	{ CCI_REG16(0x32e0), 0x0000 },
	{ CCI_REG16(0x32e2), 0x0000 },
	{ CCI_REG16(0x32e4), 0x0000 },
	{ CCI_REG16(0x32e6), 0x0000 },
	{ CCI_REG16(0x32e8), 0x0000 },
	{ CCI_REG16(0x32ea), 0x0000 },
	{ CCI_REG16(0x32ec), 0x0000 },
	{ CCI_REG16(0x32ee), 0x0000 },
	{ CCI_REG16(0x32f0), 0x0000 },
	{ CCI_REG16(0x32f2), 0x0000 },
	{ CCI_REG16(0x32f4), 0x000a },
	{ CCI_REG16(0x32f6), 0x0002 },
	{ CCI_REG16(0x32f8), 0x0008 },
	{ CCI_REG16(0x32fa), 0x0010 },
	{ CCI_REG16(0x32fc), 0x0020 },
	{ CCI_REG16(0x32fe), 0x0028 },
	{ CCI_REG16(0x3300), 0x0038 },
	{ CCI_REG16(0x3302), 0x0040 },
	{ CCI_REG16(0x3304), 0x0050 },
	{ CCI_REG16(0x3306), 0x0058 },
	{ CCI_REG16(0x3308), 0x0068 },
	{ CCI_REG16(0x330a), 0x0070 },
	{ CCI_REG16(0x330c), 0x0080 },
	{ CCI_REG16(0x330e), 0x0088 },
	{ CCI_REG16(0x3310), 0x0098 },
	{ CCI_REG16(0x3312), 0x00a0 },
	{ CCI_REG16(0x3314), 0x00b0 },
	{ CCI_REG16(0x3316), 0x00b8 },
	{ CCI_REG16(0x3318), 0x00c8 },
	{ CCI_REG16(0x331a), 0x00d0 },
	{ CCI_REG16(0x331c), 0x00e0 },
	{ CCI_REG16(0x331e), 0x00e8 },
	{ CCI_REG16(0x3320), 0x0017 },
	{ CCI_REG16(0x3322), 0x002f },
	{ CCI_REG16(0x3324), 0x0047 },
	{ CCI_REG16(0x3326), 0x005f },
	{ CCI_REG16(0x3328), 0x0077 },
	{ CCI_REG16(0x332a), 0x008f },
	{ CCI_REG16(0x332c), 0x00a7 },
	{ CCI_REG16(0x332e), 0x00bf },
	{ CCI_REG16(0x3330), 0x00d7 },
	{ CCI_REG16(0x3332), 0x00ef },
	{ CCI_REG16(0x3352), 0x00a5 },
	{ CCI_REG16(0x3354), 0x00af },
	{ CCI_REG16(0x3356), 0x0187 },
	{ CCI_REG16(0x3358), 0x0000 },
	{ CCI_REG16(0x335a), 0x009e },
	{ CCI_REG16(0x335c), 0x016b },
	{ CCI_REG16(0x335e), 0x0015 },
	{ CCI_REG16(0x3360), 0x00a5 },
	{ CCI_REG16(0x3362), 0x00af },
	{ CCI_REG16(0x3364), 0x01fb },
	{ CCI_REG16(0x3366), 0x0000 },
	{ CCI_REG16(0x3368), 0x009e },
	{ CCI_REG16(0x336a), 0x016b },
	{ CCI_REG16(0x336c), 0x0015 },
	{ CCI_REG16(0x336e), 0x00a5 },
	{ CCI_REG16(0x3370), 0x00a6 },
	{ CCI_REG16(0x3372), 0x0187 },
	{ CCI_REG16(0x3374), 0x0000 },
	{ CCI_REG16(0x3376), 0x009e },
	{ CCI_REG16(0x3378), 0x016b },
	{ CCI_REG16(0x337a), 0x0015 },
	{ CCI_REG16(0x337c), 0x00a5 },
	{ CCI_REG16(0x337e), 0x00a6 },
	{ CCI_REG16(0x3380), 0x01fb },
	{ CCI_REG16(0x3382), 0x0000 },
	{ CCI_REG16(0x3384), 0x009e },
	{ CCI_REG16(0x3386), 0x016b },
	{ CCI_REG16(0x3388), 0x0015 },
	{ CCI_REG16(0x319a), 0x0005 },
	{ CCI_REG16(0x1006), 0x0005 },
	{ CCI_REG16(0x3416), 0x0001 },
	{ CCI_REG16(0x308c), 0x0008 },
	{ CCI_REG16(0x307c), 0x0240 },
	{ CCI_REG16(0x375e), 0x0050 },
	{ CCI_REG16(0x31ce), 0x0101 },
	{ CCI_REG16(0x374e), 0x0007 },
	{ CCI_REG16(0x3460), 0x0001 },
	{ CCI_REG16(0x3052), 0x0002 },
	{ CCI_REG16(0x3058), 0x0001 },
	{ S5K3L8_REG_PAGE, 0x2000 },
	{ S5K3L8_REG_OFFSET, 0x108a },
	{ S5K3L8_REG_DATA, 0x0359 },
	{ S5K3L8_REG_DATA, 0x0100 },
	{ S5K3L8_REG_PAGE, 0x4000 },
	{ CCI_REG16(0x1124), 0x4100 },
	{ CCI_REG16(0x1126), 0x0000 },
	{ CCI_REG16(0x112c), 0x4100 },
	{ CCI_REG16(0x112e), 0x0000 },
	{ CCI_REG16(0x3442), 0x0100 },
	{ S5K3L8_REG_PAGE, 0x4000 },
	{ S5K3L8_REG_OFFSET, 0xb0c8 },
	{ S5K3L8_REG_DATA, 0x0100 },
	{ S5K3L8_REG_CLK_MODE, 0x7d },
	{ S5K3L8_REG_CTRL_MODE, 0x0000 },
};

/* Stock mode tables, without their closing stream-on write */
static const struct cci_reg_sequence s5k3l8_4208x3120_30fps_regs[] = {
	{ S5K3L8_REG_CTRL_MODE, 0x0000 },
	{ S5K3L8_REG_PAGE, 0x2000 },
	{ S5K3L8_REG_OFFSET, 0x0f74 },
	{ S5K3L8_REG_DATA, 0x0040 },
	{ S5K3L8_REG_DATA, 0x0040 },
	{ S5K3L8_REG_PAGE, 0x4000 },
	{ S5K3L8_REG_X_ADDR_START, 0x0008 },
	{ S5K3L8_REG_Y_ADDR_START, 0x0008 },
	{ S5K3L8_REG_X_ADDR_END, 0x1077 },
	{ S5K3L8_REG_Y_ADDR_END, 0x0c37 },
	{ S5K3L8_REG_X_OUTPUT_SIZE, 0x1070 },
	{ S5K3L8_REG_Y_OUTPUT_SIZE, 0x0c30 },
	{ CCI_REG16(0x0900), 0x0011 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0400), 0x0000 },
	{ CCI_REG16(0x0404), 0x0010 },
	{ CCI_REG16(0x0114), 0x0300 },
	{ CCI_REG16(0x0110), 0x0002 },
	{ CCI_REG16(0x0136), 0x1800 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x0306), 0x00b1 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0300), 0x0005 },
	{ CCI_REG16(0x030c), 0x0006 },
	{ CCI_REG16(0x030e), 0x0119 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ S5K3L8_REG_HTS, 0x16b0 },
	{ S5K3L8_REG_VTS, 0x0ca2 },
	{ S5K3L8_REG_EXPOSURE, 0x0200 },
	{ S5K3L8_REG_FINE_INTEG, 0x00c6 },
	{ CCI_REG16(0x0b04), 0x0101 },
	{ CCI_REG16(0x0b08), 0x0000 },
	{ CCI_REG16(0x0b00), 0x0007 },
	{ CCI_REG16(0x316a), 0x00a0 },
};

static const struct cci_reg_sequence s5k3l8_2048x1536_30fps_regs[] = {
	{ S5K3L8_REG_CTRL_MODE, 0x0000 },
	{ S5K3L8_REG_PAGE, 0x2000 },
	{ S5K3L8_REG_OFFSET, 0x0f74 },
	{ S5K3L8_REG_DATA, 0x0040 },
	{ S5K3L8_REG_DATA, 0x0040 },
	{ S5K3L8_REG_PAGE, 0x4000 },
	{ S5K3L8_REG_X_ADDR_START, 0x0008 },
	{ S5K3L8_REG_Y_ADDR_START, 0x0008 },
	{ S5K3L8_REG_X_ADDR_END, 0x1077 },
	{ S5K3L8_REG_Y_ADDR_END, 0x0c37 },
	{ S5K3L8_REG_X_OUTPUT_SIZE, 0x0800 },
	{ S5K3L8_REG_Y_OUTPUT_SIZE, 0x0600 },
	{ CCI_REG16(0x0900), 0x0112 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0003 },
	{ CCI_REG16(0x0400), 0x0001 },
	{ CCI_REG16(0x0404), 0x0020 },
	{ CCI_REG16(0x0114), 0x0300 },
	{ CCI_REG16(0x0110), 0x0002 },
	{ CCI_REG16(0x0136), 0x1800 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x0306), 0x00b1 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0300), 0x0005 },
	{ CCI_REG16(0x030c), 0x0006 },
	{ CCI_REG16(0x030e), 0x0119 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ S5K3L8_REG_HTS, 0x16b0 },
	{ S5K3L8_REG_VTS, 0x0c86 },
	{ S5K3L8_REG_EXPOSURE, 0x0200 },
	{ S5K3L8_REG_FINE_INTEG, 0x00c6 },
	{ CCI_REG16(0x0b04), 0x0101 },
	{ CCI_REG16(0x0b08), 0x0000 },
	{ CCI_REG16(0x0b00), 0x0007 },
	{ CCI_REG16(0x316a), 0x00a0 },
};

static const struct cci_reg_sequence s5k3l8_4208x3120_15fps_regs[] = {
	{ S5K3L8_REG_CTRL_MODE, 0x0000 },
	{ S5K3L8_REG_PAGE, 0x2000 },
	{ S5K3L8_REG_OFFSET, 0x0f74 },
	{ S5K3L8_REG_DATA, 0x0040 },
	{ S5K3L8_REG_DATA, 0x0040 },
	{ S5K3L8_REG_PAGE, 0x4000 },
	{ S5K3L8_REG_X_ADDR_START, 0x0008 },
	{ S5K3L8_REG_Y_ADDR_START, 0x0008 },
	{ S5K3L8_REG_X_ADDR_END, 0x1077 },
	{ S5K3L8_REG_Y_ADDR_END, 0x0c37 },
	{ S5K3L8_REG_X_OUTPUT_SIZE, 0x1070 },
	{ S5K3L8_REG_Y_OUTPUT_SIZE, 0x0c30 },
	{ CCI_REG16(0x0900), 0x0011 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0400), 0x0000 },
	{ CCI_REG16(0x0404), 0x0010 },
	{ CCI_REG16(0x0114), 0x0300 },
	{ CCI_REG16(0x0110), 0x0002 },
	{ CCI_REG16(0x0136), 0x1800 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x0306), 0x007d },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0300), 0x0005 },
	{ CCI_REG16(0x030c), 0x0006 },
	{ CCI_REG16(0x030e), 0x00c8 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ S5K3L8_REG_HTS, 0x16b0 },
	{ S5K3L8_REG_VTS, 0x11ed },
	{ S5K3L8_REG_EXPOSURE, 0x0200 },
	{ S5K3L8_REG_FINE_INTEG, 0x00c6 },
	{ CCI_REG16(0x0b04), 0x0101 },
	{ CCI_REG16(0x0b08), 0x0000 },
	{ CCI_REG16(0x0b00), 0x0007 },
	{ CCI_REG16(0x316a), 0x00a0 },
};

/*
 * Video timing pixel rate: 24 MHz / pre_pll_div 6 * pll_multiplier /
 * vt_pix_clk_div 5 * 4.
 */
static const struct s5k3l8_mode s5k3l8_supported_modes[] = {
	{
		.width = 4208,
		.height = 3120,
		.hts = 5808,
		.vts = 3234,
		.pixel_rate = 566400000,
		.link_freq_index = S5K3L8_LINK_FREQ_562MHZ_INDEX,
		.reg_list = {
			.regs = s5k3l8_4208x3120_30fps_regs,
			.num_regs = ARRAY_SIZE(s5k3l8_4208x3120_30fps_regs),
		},
	},
	{
		.width = 2048,
		.height = 1536,
		.hts = 5808,
		.vts = 3206,
		.pixel_rate = 566400000,
		.link_freq_index = S5K3L8_LINK_FREQ_562MHZ_INDEX,
		.reg_list = {
			.regs = s5k3l8_2048x1536_30fps_regs,
			.num_regs = ARRAY_SIZE(s5k3l8_2048x1536_30fps_regs),
		},
	},
	{
		.width = 4208,
		.height = 3120,
		.hts = 5808,
		.vts = 4589,
		.pixel_rate = 400000000,
		.link_freq_index = S5K3L8_LINK_FREQ_400MHZ_INDEX,
		.reg_list = {
			.regs = s5k3l8_4208x3120_15fps_regs,
			.num_regs = ARRAY_SIZE(s5k3l8_4208x3120_15fps_regs),
		},
	},
};

struct s5k3l8 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[S5K3L8_NUM_SUPPLIES];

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

	/* Modes usable with the link frequencies of the endpoint */
	const struct s5k3l8_mode *modes[ARRAY_SIZE(s5k3l8_supported_modes)];
	unsigned int num_modes;
	const struct s5k3l8_mode *mode;
	unsigned long link_freq_bitmap;

	/* Stock power-on order: reset released before MCLK starts */
	bool reset_before_mclk;
	/* Firmware patch and init table written since the last power-on */
	bool initialized;
	bool powered;
};

static int s5k3l8_set_test_pattern(struct s5k3l8 *s5k3l8,
				   struct v4l2_ctrl *ctrl)
{
	bool enable = ctrl->val;
	int ret = 0;

	/* The init table leaves the pattern off */
	if (!enable && !ctrl->cur.val)
		return 0;

	cci_write(s5k3l8->regmap, S5K3L8_REG_PAGE, S5K3L8_PAGE_RAM, &ret);
	cci_write(s5k3l8->regmap, S5K3L8_REG_OFFSET,
		  S5K3L8_TEST_PATTERN_RAM_OFFSET, &ret);
	cci_write(s5k3l8->regmap, S5K3L8_REG_DATA,
		  enable ? S5K3L8_TEST_PATTERN_RAM_ON :
			   S5K3L8_TEST_PATTERN_RAM_OFF, &ret);
	cci_write(s5k3l8->regmap, S5K3L8_REG_TEST_PATTERN_CTRL,
		  enable ? S5K3L8_TEST_PATTERN_CTRL_ON :
			   S5K3L8_TEST_PATTERN_CTRL_OFF, &ret);
	cci_write(s5k3l8->regmap, S5K3L8_REG_TEST_PATTERN,
		  enable ? S5K3L8_TEST_PATTERN_ON : S5K3L8_TEST_PATTERN_OFF,
		  &ret);

	return ret;
}

static u32 s5k3l8_get_format_code(struct s5k3l8 *s5k3l8)
{
	unsigned int i;

	i = (s5k3l8->vflip->val ? 2 : 0) | (s5k3l8->hflip->val ? 1 : 0);

	return s5k3l8_mbus_formats[i];
}

/* Flips change the Bayer order: keep the active format in step */
static void s5k3l8_update_format_code(struct s5k3l8 *s5k3l8)
{
	struct v4l2_subdev_state *state;

	state = v4l2_subdev_get_locked_active_state(&s5k3l8->sd);
	if (state)
		v4l2_subdev_state_get_format(state, 0)->code =
			s5k3l8_get_format_code(s5k3l8);
}

static int s5k3l8_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k3l8 *s5k3l8 = container_of(ctrl->handler, struct s5k3l8,
					     ctrl_handler);
	const struct s5k3l8_mode *mode = s5k3l8->mode;
	s64 exposure_max;
	int ret = 0;

	switch (ctrl->id) {
	case V4L2_CID_LINK_FREQ:
	case V4L2_CID_PIXEL_RATE:
	case V4L2_CID_HBLANK:
		/* Follow the mode, nothing to write */
		return 0;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		/* The orientation settings are applied along with streaming */
		s5k3l8_update_format_code(s5k3l8);
		return 0;
	case V4L2_CID_VBLANK:
		/* Update max exposure while meeting expected vblanking */
		exposure_max = mode->height + ctrl->val - S5K3L8_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(s5k3l8->exposure,
					 s5k3l8->exposure->minimum,
					 exposure_max,
					 s5k3l8->exposure->step,
					 s5k3l8->exposure->default_value);
		break;
	}

	/* V4L2 controls are applied, when sensor is powered up for streaming */
	if (!pm_runtime_get_if_active(s5k3l8->dev))
		return 0;

	if (!s5k3l8->initialized)
		goto out;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(s5k3l8->regmap, S5K3L8_REG_AGAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(s5k3l8->regmap, S5K3L8_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(s5k3l8->regmap, S5K3L8_REG_VTS,
				ctrl->val + mode->height, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = s5k3l8_set_test_pattern(s5k3l8, ctrl);
		break;
	default:
		ret = -EINVAL;
		break;
	}

out:
	pm_runtime_put(s5k3l8->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5k3l8_ctrl_ops = {
	.s_ctrl = s5k3l8_set_ctrl,
};

static int s5k3l8_init_controls(struct s5k3l8 *s5k3l8)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &s5k3l8->ctrl_handler;
	const struct s5k3l8_mode *mode = s5k3l8->mode;
	s64 hblank, vblank, exposure_max;
	struct v4l2_fwnode_device_properties props;
	int ret;

	v4l2_ctrl_handler_init(ctrl_hdlr, 11);

	s5k3l8->link_freq =
		v4l2_ctrl_new_int_menu(ctrl_hdlr, &s5k3l8_ctrl_ops,
				       V4L2_CID_LINK_FREQ,
				       ARRAY_SIZE(s5k3l8_link_freq_menu) - 1,
				       mode->link_freq_index,
				       s5k3l8_link_freq_menu);
	if (s5k3l8->link_freq) {
		s5k3l8->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
		s5k3l8->link_freq->menu_skip_mask = ~s5k3l8->link_freq_bitmap;
	}

	s5k3l8->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3l8_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       mode->pixel_rate,
					       mode->pixel_rate, 1,
					       mode->pixel_rate);

	hblank = mode->hts - mode->width;
	s5k3l8->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3l8_ctrl_ops,
					   V4L2_CID_HBLANK, hblank,
					   hblank, 1, hblank);
	if (s5k3l8->hblank)
		s5k3l8->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/* Frame length is written before exposure, as stock does */
	vblank = mode->vts - mode->height;
	s5k3l8->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3l8_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   S5K3L8_VTS_MAX - mode->height, 1,
					   vblank);

	v4l2_ctrl_new_std(ctrl_hdlr, &s5k3l8_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5K3L8_AGAIN_MIN, S5K3L8_AGAIN_MAX,
			  S5K3L8_AGAIN_STEP, S5K3L8_AGAIN_DEFAULT);

	exposure_max = mode->vts - S5K3L8_EXPOSURE_MARGIN;
	s5k3l8->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3l8_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K3L8_EXPOSURE_MIN,
					     exposure_max,
					     S5K3L8_EXPOSURE_STEP,
					     S5K3L8_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &s5k3l8_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5k3l8_test_pattern_menu) - 1,
				     0, 0, s5k3l8_test_pattern_menu);

	s5k3l8->hflip = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3l8_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (s5k3l8->hflip)
		s5k3l8->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	s5k3l8->vflip = v4l2_ctrl_new_std(ctrl_hdlr, &s5k3l8_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (s5k3l8->vflip)
		s5k3l8->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		goto error_free_hdlr;
	}

	ret = v4l2_fwnode_device_parse(s5k3l8->dev, &props);
	if (ret)
		goto error_free_hdlr;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &s5k3l8_ctrl_ops,
					      &props);
	if (ret)
		goto error_free_hdlr;

	s5k3l8->sd.ctrl_handler = ctrl_hdlr;

	return 0;

error_free_hdlr:
	v4l2_ctrl_handler_free(ctrl_hdlr);

	return ret;
}

static int s5k3l8_write_init(struct s5k3l8 *s5k3l8)
{
	int ret = 0;

	cci_multi_reg_write(s5k3l8->regmap, s5k3l8_fw_patch_regs,
			    ARRAY_SIZE(s5k3l8_fw_patch_regs), &ret);
	cci_multi_reg_write(s5k3l8->regmap, s5k3l8_init_regs,
			    ARRAY_SIZE(s5k3l8_init_regs), &ret);
	if (ret)
		return ret;

	s5k3l8->initialized = true;

	return 0;
}

static int s5k3l8_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5k3l8 *s5k3l8 = to_s5k3l8(sd);
	const struct s5k3l8_reg_list *reg_list = &s5k3l8->mode->reg_list;
	int ret;

	ret = pm_runtime_resume_and_get(s5k3l8->dev);
	if (ret)
		return ret;

	/* Stock writes the init table once per power-up, at open */
	if (!s5k3l8->initialized) {
		ret = s5k3l8_write_init(s5k3l8);
		if (ret)
			goto error;
	}

	ret = cci_multi_reg_write(s5k3l8->regmap, reg_list->regs,
				  reg_list->num_regs, NULL);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(s5k3l8->sd.ctrl_handler);
	if (ret)
		goto error;

	ret = cci_write(s5k3l8->regmap, S5K3L8_REG_CTRL_MODE,
			S5K3L8_MODE_STREAMING |
			(s5k3l8->vflip->val ? S5K3L8_VFLIP : 0) |
			(s5k3l8->hflip->val ? S5K3L8_HFLIP : 0), NULL);
	if (ret)
		goto error;

	/* Flips change the Bayer order of the format in use */
	__v4l2_ctrl_grab(s5k3l8->vflip, true);
	__v4l2_ctrl_grab(s5k3l8->hflip, true);

	return 0;

error:
	dev_err(s5k3l8->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(s5k3l8->dev);

	return ret;
}

static int s5k3l8_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5k3l8 *s5k3l8 = to_s5k3l8(sd);
	int ret;

	ret = cci_write(s5k3l8->regmap, S5K3L8_REG_CTRL_MODE, 0, NULL);
	if (ret)
		dev_err(s5k3l8->dev, "failed to stop streaming: %d\n", ret);

	__v4l2_ctrl_grab(s5k3l8->vflip, false);
	__v4l2_ctrl_grab(s5k3l8->hflip, false);

	pm_runtime_put_autosuspend(s5k3l8->dev);

	return ret;
}

static void s5k3l8_update_pad_format(struct s5k3l8 *s5k3l8,
				     const struct s5k3l8_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = s5k3l8_get_format_code(s5k3l8);
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_SRGB;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static const struct s5k3l8_mode *
s5k3l8_find_mode(struct s5k3l8 *s5k3l8, u32 width, u32 height)
{
	const struct s5k3l8_mode *best = s5k3l8->modes[0];
	u64 best_error = U64_MAX;
	unsigned int i;

	for (i = 0; i < s5k3l8->num_modes; i++) {
		const struct s5k3l8_mode *mode = s5k3l8->modes[i];
		u64 error = abs((s64)mode->width - width) +
			    abs((s64)mode->height - height);

		if (error < best_error) {
			best = mode;
			best_error = error;
		}
	}

	return best;
}

static int s5k3l8_set_mode(struct s5k3l8 *s5k3l8,
			   const struct s5k3l8_mode *mode)
{
	s64 hblank, vblank, exposure_max;
	int ret;

	/* The control handlers below use the new mode */
	s5k3l8->mode = mode;

	ret = __v4l2_ctrl_s_ctrl(s5k3l8->link_freq, mode->link_freq_index);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_modify_range(s5k3l8->pixel_rate, mode->pixel_rate,
				       mode->pixel_rate, 1, mode->pixel_rate);
	if (ret)
		return ret;

	hblank = mode->hts - mode->width;
	ret = __v4l2_ctrl_modify_range(s5k3l8->hblank, hblank, hblank, 1,
				       hblank);
	if (ret)
		return ret;

	vblank = mode->vts - mode->height;
	ret = __v4l2_ctrl_modify_range(s5k3l8->vblank, vblank,
				       S5K3L8_VTS_MAX - mode->height, 1,
				       vblank);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl(s5k3l8->vblank, vblank);
	if (ret)
		return ret;

	exposure_max = mode->vts - S5K3L8_EXPOSURE_MARGIN;
	ret = __v4l2_ctrl_modify_range(s5k3l8->exposure, S5K3L8_EXPOSURE_MIN,
				       exposure_max, S5K3L8_EXPOSURE_STEP,
				       S5K3L8_EXPOSURE_DEFAULT);
	if (ret)
		return ret;

	return __v4l2_ctrl_s_ctrl(s5k3l8->exposure, S5K3L8_EXPOSURE_DEFAULT);
}

static int s5k3l8_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct s5k3l8 *s5k3l8 = to_s5k3l8(sd);
	const struct s5k3l8_mode *mode;
	int ret;

	mode = s5k3l8_find_mode(s5k3l8, fmt->format.width, fmt->format.height);

	s5k3l8_update_pad_format(s5k3l8, mode, &fmt->format);

	/* Format code could be updated with respect to flip controls */
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || s5k3l8->mode == mode)
		goto set_format;

	if (v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	ret = s5k3l8_set_mode(s5k3l8, mode);
	if (ret)
		return ret;

set_format:
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int s5k3l8_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct s5k3l8 *s5k3l8 = to_s5k3l8(sd);

	/* Media bus code index is constant, but code formats are not */
	if (code->index > 0)
		return -EINVAL;

	code->code = s5k3l8_get_format_code(s5k3l8);

	return 0;
}

static int s5k3l8_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct s5k3l8 *s5k3l8 = to_s5k3l8(sd);

	if (fse->index >= s5k3l8->num_modes)
		return -EINVAL;

	if (fse->code != s5k3l8_get_format_code(s5k3l8))
		return -EINVAL;

	fse->min_width = s5k3l8->modes[fse->index]->width;
	fse->max_width = fse->min_width;
	fse->min_height = s5k3l8->modes[fse->index]->height;
	fse->max_height = fse->min_height;

	return 0;
}

static int s5k3l8_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = S5K3L8_ACTIVE_LEFT;
		sel->r.top = S5K3L8_ACTIVE_TOP;
		sel->r.width = S5K3L8_ACTIVE_WIDTH;
		sel->r.height = S5K3L8_ACTIVE_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = S5K3L8_NATIVE_WIDTH;
		sel->r.height = S5K3L8_NATIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5k3l8_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct s5k3l8 *s5k3l8 = to_s5k3l8(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			/* Media bus code depends on current flip controls */
			.width = s5k3l8->mode->width,
			.height = s5k3l8->mode->height,
		},
	};

	s5k3l8_set_pad_format(sd, NULL, state, &fmt);

	return 0;
}

/*
 * Stock powers the sensor and writes the init table, which ends in standby,
 * before the receiver is set up and calibrated.
 */
static int s5k3l8_pre_streamon(struct v4l2_subdev *sd, u32 flags)
{
	struct s5k3l8 *s5k3l8 = to_s5k3l8(sd);
	struct v4l2_subdev_state *state;
	int ret;

	ret = pm_runtime_resume_and_get(s5k3l8->dev);
	if (ret)
		return ret;

	state = v4l2_subdev_lock_and_get_active_state(sd);
	if (!s5k3l8->initialized)
		ret = s5k3l8_write_init(s5k3l8);
	v4l2_subdev_unlock_state(state);

	if (ret)
		pm_runtime_put_autosuspend(s5k3l8->dev);

	return ret;
}

static int s5k3l8_post_streamoff(struct v4l2_subdev *sd)
{
	pm_runtime_put_autosuspend(to_s5k3l8(sd)->dev);

	return 0;
}

static const struct v4l2_subdev_video_ops s5k3l8_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
	.pre_streamon = s5k3l8_pre_streamon,
	.post_streamoff = s5k3l8_post_streamoff,
};

static const struct v4l2_subdev_pad_ops s5k3l8_pad_ops = {
	.set_fmt = s5k3l8_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = s5k3l8_get_selection,
	.enum_mbus_code = s5k3l8_enum_mbus_code,
	.enum_frame_size = s5k3l8_enum_frame_size,
	.enable_streams = s5k3l8_enable_streams,
	.disable_streams = s5k3l8_disable_streams,
};

static const struct v4l2_subdev_ops s5k3l8_subdev_ops = {
	.video = &s5k3l8_video_ops,
	.pad = &s5k3l8_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k3l8_internal_ops = {
	.init_state = s5k3l8_init_state,
};

static const struct media_entity_operations s5k3l8_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int s5k3l8_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3l8 *s5k3l8 = to_s5k3l8(sd);
	int i, ret;

	if (s5k3l8->powered)
		return 0;

	s5k3l8->initialized = false;

	/*
	 * In the stock order user space has set up the MCLK divider before
	 * the power list runs, and the output enable comes last.
	 */
	if (s5k3l8->reset_before_mclk) {
		ret = clk_prepare(s5k3l8->mclk);
		if (ret)
			return ret;
	}

	gpiod_set_value_cansleep(s5k3l8->reset_gpio, 1);
	fsleep(1000);

	for (i = 0; i < S5K3L8_NUM_SUPPLIES; i++) {
		ret = regulator_enable(s5k3l8->supplies[i].consumer);
		if (ret)
			goto disable_supplies;

		fsleep(s5k3l8_supply_delays_us[i]);
	}

	if (!s5k3l8->reset_before_mclk) {
		ret = clk_prepare_enable(s5k3l8->mclk);
		if (ret)
			goto disable_supplies;
	}

	gpiod_set_value_cansleep(s5k3l8->reset_gpio, 0);
	fsleep(5000);

	if (s5k3l8->reset_before_mclk) {
		ret = clk_enable(s5k3l8->mclk);
		if (ret)
			goto assert_reset;
	}

	/* Stock: 1 ms after MCLK, then 10 ms before the first access */
	fsleep(11000);

	s5k3l8->powered = true;

	return 0;

assert_reset:
	gpiod_set_value_cansleep(s5k3l8->reset_gpio, 1);
disable_supplies:
	while (--i >= 0)
		regulator_disable(s5k3l8->supplies[i].consumer);
	if (s5k3l8->reset_before_mclk)
		clk_unprepare(s5k3l8->mclk);

	return ret;
}

static int s5k3l8_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3l8 *s5k3l8 = to_s5k3l8(sd);
	int i;

	if (!s5k3l8->powered)
		return 0;

	/* Stock power list backwards, each step followed by the delay before it */
	if (s5k3l8->reset_before_mclk) {
		clk_disable(s5k3l8->mclk);
		fsleep(5000);
		gpiod_set_value_cansleep(s5k3l8->reset_gpio, 1);
	} else {
		gpiod_set_value_cansleep(s5k3l8->reset_gpio, 1);
		clk_disable_unprepare(s5k3l8->mclk);
	}

	fsleep(s5k3l8_supply_delays_us[S5K3L8_NUM_SUPPLIES - 1]);

	for (i = S5K3L8_NUM_SUPPLIES - 1; i >= 0; i--) {
		regulator_disable(s5k3l8->supplies[i].consumer);
		if (i)
			fsleep(s5k3l8_supply_delays_us[i - 1]);
	}

	if (s5k3l8->reset_before_mclk)
		clk_unprepare(s5k3l8->mclk);

	s5k3l8->initialized = false;
	s5k3l8->powered = false;

	return 0;
}

static int s5k3l8_identify_sensor(struct s5k3l8 *s5k3l8)
{
	u64 val;
	int ret;

	ret = cci_read(s5k3l8->regmap, S5K3L8_REG_CHIP_ID, &val, NULL);
	if (ret) {
		dev_dbg(s5k3l8->dev, "failed to read chip id: %d\n", ret);
		return ret;
	}

	if (val != S5K3L8_CHIP_ID) {
		dev_err(s5k3l8->dev, "chip id mismatch: %x!=%llx\n",
			S5K3L8_CHIP_ID, val);
		return -ENODEV;
	}

	return 0;
}

/* On success the sensor is left powered on */
static int s5k3l8_detect(struct s5k3l8 *s5k3l8)
{
	int ret;

	ret = s5k3l8_power_on(s5k3l8->dev);
	if (ret)
		return dev_err_probe(s5k3l8->dev, ret, "failed to power on\n");

	ret = s5k3l8_identify_sensor(s5k3l8);
	if (ret && ret != -ENODEV) {
		/* Which order the sensor needs is unknown; retry the stock one */
		s5k3l8_power_off(s5k3l8->dev);
		s5k3l8->reset_before_mclk = true;

		ret = s5k3l8_power_on(s5k3l8->dev);
		if (ret)
			return dev_err_probe(s5k3l8->dev, ret,
					     "failed to power on\n");

		ret = s5k3l8_identify_sensor(s5k3l8);
		if (!ret)
			dev_info(s5k3l8->dev,
				 "sensor answers with reset released before MCLK\n");
	}

	if (ret) {
		s5k3l8_power_off(s5k3l8->dev);
		return dev_err_probe(s5k3l8->dev, ret,
				     "failed to find sensor\n");
	}

	return 0;
}

static int s5k3l8_check_hwcfg(struct s5k3l8 *s5k3l8)
{
	struct fwnode_handle *fwnode = dev_fwnode(s5k3l8->dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus = {
			.mipi_csi2 = {
				.num_data_lanes = S5K3L8_DATA_LANES,
			},
		},
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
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

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5K3L8_DATA_LANES) {
		dev_err(s5k3l8->dev, "Invalid number of data lanes: %u\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto endpoint_free;
	}

	ret = v4l2_link_freq_to_bitmap(s5k3l8->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5k3l8_link_freq_menu,
				       ARRAY_SIZE(s5k3l8_link_freq_menu),
				       &s5k3l8->link_freq_bitmap);

endpoint_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

/*
 * Keep the modes whose link frequency the endpoint allows. Where two modes
 * share a size, the first one listed wins.
 */
static void s5k3l8_init_modes(struct s5k3l8 *s5k3l8)
{
	unsigned int i, j;

	for (i = 0; i < ARRAY_SIZE(s5k3l8_supported_modes); i++) {
		const struct s5k3l8_mode *mode = &s5k3l8_supported_modes[i];

		if (!(s5k3l8->link_freq_bitmap & BIT(mode->link_freq_index)))
			continue;

		for (j = 0; j < s5k3l8->num_modes; j++)
			if (s5k3l8->modes[j]->width == mode->width &&
			    s5k3l8->modes[j]->height == mode->height)
				break;

		if (j == s5k3l8->num_modes)
			s5k3l8->modes[s5k3l8->num_modes++] = mode;
	}
}

static int s5k3l8_probe(struct i2c_client *client)
{
	struct s5k3l8 *s5k3l8;
	unsigned long freq;
	unsigned int i;
	int ret;

	s5k3l8 = devm_kzalloc_obj(&client->dev, *s5k3l8);
	if (!s5k3l8)
		return -ENOMEM;

	s5k3l8->dev = &client->dev;
	v4l2_i2c_subdev_init(&s5k3l8->sd, client, &s5k3l8_subdev_ops);

	s5k3l8->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5k3l8->regmap))
		return dev_err_probe(s5k3l8->dev, PTR_ERR(s5k3l8->regmap),
				     "failed to init CCI\n");

	s5k3l8->mclk = devm_v4l2_sensor_clk_get(s5k3l8->dev, NULL);
	if (IS_ERR(s5k3l8->mclk))
		return dev_err_probe(s5k3l8->dev, PTR_ERR(s5k3l8->mclk),
				     "failed to get MCLK clock\n");

	freq = clk_get_rate(s5k3l8->mclk);
	if (freq != S5K3L8_MCLK_FREQ_24MHZ)
		return dev_err_probe(s5k3l8->dev, -EINVAL,
				     "MCLK clock frequency %lu is not supported\n",
				     freq);

	ret = s5k3l8_check_hwcfg(s5k3l8);
	if (ret)
		return dev_err_probe(s5k3l8->dev, ret,
				     "failed to check HW configuration\n");

	s5k3l8_init_modes(s5k3l8);

	s5k3l8->reset_gpio = devm_gpiod_get_optional(s5k3l8->dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(s5k3l8->reset_gpio))
		return dev_err_probe(s5k3l8->dev, PTR_ERR(s5k3l8->reset_gpio),
				     "cannot get reset GPIO\n");

	for (i = 0; i < S5K3L8_NUM_SUPPLIES; i++)
		s5k3l8->supplies[i].supply = s5k3l8_supply_names[i];

	ret = devm_regulator_bulk_get(s5k3l8->dev, S5K3L8_NUM_SUPPLIES,
				      s5k3l8->supplies);
	if (ret)
		return dev_err_probe(s5k3l8->dev, ret,
				     "failed to get supply regulators\n");

	/* The sensor must be powered on to read the CHIP_ID register */
	ret = s5k3l8_detect(s5k3l8);
	if (ret)
		return ret;

	s5k3l8->mode = s5k3l8->modes[0];
	ret = s5k3l8_init_controls(s5k3l8);
	if (ret) {
		dev_err_probe(s5k3l8->dev, ret, "failed to init controls\n");
		goto power_off;
	}

	s5k3l8->sd.state_lock = s5k3l8->ctrl_handler.lock;
	s5k3l8->sd.internal_ops = &s5k3l8_internal_ops;
	s5k3l8->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5k3l8->sd.entity.ops = &s5k3l8_subdev_entity_ops;
	s5k3l8->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5k3l8->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s5k3l8->sd.entity, 1, &s5k3l8->pad);
	if (ret) {
		dev_err_probe(s5k3l8->dev, ret,
			      "failed to init media entity pads\n");
		goto v4l2_ctrl_handler_free;
	}

	ret = v4l2_subdev_init_finalize(&s5k3l8->sd);
	if (ret < 0) {
		dev_err_probe(s5k3l8->dev, ret,
			      "failed to init subdev state\n");
		goto media_entity_cleanup;
	}

	pm_runtime_set_active(s5k3l8->dev);
	pm_runtime_enable(s5k3l8->dev);

	ret = v4l2_async_register_subdev_sensor(&s5k3l8->sd);
	if (ret < 0) {
		dev_err_probe(s5k3l8->dev, ret,
			      "failed to register V4L2 subdev\n");
		goto subdev_cleanup;
	}

	pm_runtime_set_autosuspend_delay(s5k3l8->dev, 1000);
	pm_runtime_use_autosuspend(s5k3l8->dev);
	pm_runtime_idle(s5k3l8->dev);

	return 0;

subdev_cleanup:
	v4l2_subdev_cleanup(&s5k3l8->sd);
	pm_runtime_disable(s5k3l8->dev);
	pm_runtime_set_suspended(s5k3l8->dev);

media_entity_cleanup:
	media_entity_cleanup(&s5k3l8->sd.entity);

v4l2_ctrl_handler_free:
	v4l2_ctrl_handler_free(s5k3l8->sd.ctrl_handler);

power_off:
	s5k3l8_power_off(s5k3l8->dev);

	return ret;
}

static void s5k3l8_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k3l8 *s5k3l8 = to_s5k3l8(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(s5k3l8->dev);

	if (!pm_runtime_status_suspended(s5k3l8->dev)) {
		s5k3l8_power_off(s5k3l8->dev);
		pm_runtime_set_suspended(s5k3l8->dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(s5k3l8_pm_ops, s5k3l8_power_off,
				 s5k3l8_power_on, NULL);

static const struct of_device_id s5k3l8_of_match[] = {
	{ .compatible = "samsung,s5k3l8" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5k3l8_of_match);

static struct i2c_driver s5k3l8_i2c_driver = {
	.driver = {
		.name = "s5k3l8",
		.pm = pm_ptr(&s5k3l8_pm_ops),
		.of_match_table = s5k3l8_of_match,
	},
	.probe = s5k3l8_probe,
	.remove = s5k3l8_remove,
};

module_i2c_driver(s5k3l8_i2c_driver);

MODULE_DESCRIPTION("Samsung S5K3L8 image sensor driver");
MODULE_LICENSE("GPL");
