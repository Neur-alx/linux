/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT8173 CAMSV register map
 */

#ifndef __MTK_CAMSV_REGS_H__
#define __MTK_CAMSV_REGS_H__

#include <linux/bits.h>

/* Offsets in the "camsv" window: unit top at 0x000, TG at 0x400 */

#define CAMSV_MODULE_EN				0x000
#define CAMSV_MODULE_EN_TG_EN			BIT(0)
#define CAMSV_MODULE_EN_PAK_EN			BIT(2)
#define CAMSV_MODULE_EN_PAK_SEL			BIT(3)
#define CAMSV_MODULE_EN_IMGO_EN			BIT(4)
#define CAMSV_MODULE_EN_DB_EN			BIT(30)

#define CAMSV_FMT_SEL				0x004
#define CAMSV_FMT_SEL_TG_FMT			GENMASK(2, 0)
#define CAMSV_FMT_SEL_TG_FMT_RAW8		0
#define CAMSV_FMT_SEL_TG_FMT_RAW10		1
#define CAMSV_FMT_SEL_TG_FMT_RAW12		2
#define CAMSV_FMT_SEL_IN_CLASS			GENMASK(17, 16)
#define CAMSV_FMT_SEL_IN_CLASS_BAYER		0
#define CAMSV_FMT_SEL_IMGO_BUS			GENMASK(27, 24)
#define CAMSV_FMT_SEL_IMGO_BUS_ONE_PIXEL	1
#define CAMSV_FMT_SEL_IMGO_BUS_TWO_PIXEL	3

#define CAMSV_INT_EN				0x008
#define CAMSV_INT_STATUS			0x00c
#define CAMSV_INT_VS1				BIT(0)
#define CAMSV_INT_TG_ST1			BIT(1)
#define CAMSV_INT_TG_ST2			BIT(2)
#define CAMSV_INT_EXPDON1			BIT(3)
#define CAMSV_INT_TG_ERR			BIT(4)
#define CAMSV_INT_TG_GBERR			BIT(5)
#define CAMSV_INT_TG_DROP			BIT(6)
#define CAMSV_INT_TG_SOF1			BIT(7)
#define CAMSV_INT_PASS1_DON			BIT(10)
#define CAMSV_INT_IMGO_ERR			BIT(16)
#define CAMSV_INT_IMGO_OVERR			BIT(17)
#define CAMSV_INT_IMGO_DROP			BIT(19)

#define CAMSV_SW_CTL				0x010
#define CAMSV_SW_CTL_IMGO_RST_TRIG		BIT(0)
#define CAMSV_SW_CTL_IMGO_RST_ST		BIT(1)
#define CAMSV_SW_CTL_SW_RST			BIT(2)

#define CAMSV_IMGO_FBC				0x01c
#define CAMSV_IMGO_FBC_FBC_CNT			GENMASK(3, 0)
#define CAMSV_IMGO_FBC_RCNT_INC			BIT(11)
#define CAMSV_IMGO_FBC_FBC_EN			BIT(14)
#define CAMSV_IMGO_FBC_LOCK_EN			BIT(15)
#define CAMSV_IMGO_FBC_FB_NUM			GENMASK(19, 16)
#define CAMSV_IMGO_FBC_RCNT			GENMASK(23, 20)
#define CAMSV_IMGO_FBC_WCNT			GENMASK(27, 24)
#define CAMSV_IMGO_FBC_DROP_CNT			GENMASK(31, 28)

#define CAMSV_CLK_EN				0x020
#define CAMSV_CLK_EN_TG_DP			BIT(0)
#define CAMSV_CLK_EN_PAK_DP			BIT(2)
#define CAMSV_CLK_EN_DMA_DP			BIT(15)

#define CAMSV_PAK				0x03c
#define CAMSV_PAK_MODE				GENMASK(1, 0)
#define CAMSV_PAK_MODE_RAW14			0
#define CAMSV_PAK_MODE_RAW12			1
#define CAMSV_PAK_MODE_RAW10			2
#define CAMSV_PAK_MODE_RAW8			3
#define CAMSV_PAK_DBL_MODE			BIT(2)

#define CAMSV_TG_SEN_MODE			0x410
#define CAMSV_TG_SEN_MODE_CMOS_EN		BIT(0)
#define CAMSV_TG_SEN_MODE_DBL_DATA_BUS		BIT(1)
/* Set by stock together with CMOS_EN; meaning unknown */
#define CAMSV_TG_SEN_MODE_STOCK_BIT2		BIT(2)

#define CAMSV_TG_VF_CON				0x414
#define CAMSV_TG_VF_CON_VFDATA_EN		BIT(0)
#define CAMSV_TG_VF_CON_SINGLE_MODE		BIT(1)
/* Set by stock in view-finder mode; meaning unknown */
#define CAMSV_TG_VF_CON_STOCK_BIT12		BIT(12)

#define CAMSV_TG_SEN_GRAB_PXL			0x418
#define CAMSV_TG_SEN_GRAB_PXL_S			GENMASK(14, 0)
#define CAMSV_TG_SEN_GRAB_PXL_E			GENMASK(30, 16)

#define CAMSV_TG_SEN_GRAB_LIN			0x41c
#define CAMSV_TG_SEN_GRAB_LIN_S			GENMASK(12, 0)
#define CAMSV_TG_SEN_GRAB_LIN_E			GENMASK(28, 16)

#define CAMSV_TG_PATH_CFG			0x420
#define CAMSV_TG_PATH_CFG_SEN_IN_LSB		GENMASK(1, 0)
#define CAMSV_TG_PATH_CFG_JPEG_IN		BIT(4)

#define CAMSV_TG_INTER_ST			0x44c

#define CAMSV_WINDOW_MIN_SIZE			(CAMSV_TG_INTER_ST + 4)

/* Offsets in the "dma" window (IMGO_SV for camsv0, IMGO_SV_D for camsv1) */

#define CAMSV_IMGO_BASE_ADDR			0x00
#define CAMSV_IMGO_OFST_ADDR			0x04

#define CAMSV_IMGO_XSIZE			0x08
#define CAMSV_IMGO_XSIZE_MASK			GENMASK(13, 0)

#define CAMSV_IMGO_YSIZE			0x0c
#define CAMSV_IMGO_YSIZE_MASK			GENMASK(12, 0)

#define CAMSV_IMGO_STRIDE			0x10
#define CAMSV_IMGO_STRIDE_STRIDE		GENMASK(13, 0)
#define CAMSV_IMGO_STRIDE_BUS_SIZE		GENMASK(17, 16)
#define CAMSV_IMGO_STRIDE_BUS_SIZE_16		1
#define CAMSV_IMGO_STRIDE_BUS_SIZE_EN		BIT(19)
#define CAMSV_IMGO_STRIDE_FORMAT		GENMASK(21, 20)
#define CAMSV_IMGO_STRIDE_FORMAT_EN		BIT(23)

#define CAMSV_IMGO_CON				0x14
#define CAMSV_IMGO_CON_FIFO_SIZE		GENMASK(7, 0)
/* Stock's thresholds, as pass-1 IMGO: [15:8] and [23:16] (names unknown) */
#define CAMSV_IMGO_CON_THRESHOLDS		GENMASK(23, 8)
#define CAMSV_IMGO_CON_MAX_BURST_LEN		GENMASK(31, 28)
/*
 * Stock writes 0x08404080 here, on a path it never runs: bits [27:24] do not
 * exist (they read back 0) and MAX_BURST_LEN stays 0, which keeps the DMA
 * from issuing a single request. Burst 8 as pass-1 IMGO (0x801010B0) and
 * the MT8365 driver (0x80000080).
 */
#define CAMSV_IMGO_CON_VALUE			(FIELD_PREP(CAMSV_IMGO_CON_MAX_BURST_LEN, 8) | \
						 FIELD_PREP(CAMSV_IMGO_CON_THRESHOLDS, 0x4040) | \
						 FIELD_PREP(CAMSV_IMGO_CON_FIFO_SIZE, 0x80))

#define CAMSV_IMGO_CON2				0x18
/* Stock value: pre-ultra FIFO thresholds 0x80 / 0x80 */
#define CAMSV_IMGO_CON2_STOCK			0x00808000

#define CAMSV_IMGO_CROP				0x1c
#define CAMSV_IMGO_CROP_X			GENMASK(15, 0)
#define CAMSV_IMGO_CROP_Y			GENMASK(31, 16)

#define CAMSV_DMA_WINDOW_MIN_SIZE		(CAMSV_IMGO_CROP + 4)

#endif /* __MTK_CAMSV_REGS_H__ */
