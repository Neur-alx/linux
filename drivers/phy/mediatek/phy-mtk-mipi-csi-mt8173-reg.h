/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek MT8173 MIPI CSI-2 receiver analog block registers
 *
 * Field meanings are inferred from the order in which the stock camera
 * software programs them; no public register description exists.
 */

#ifndef __PHY_MTK_MIPI_CSI_MT8173_REG_H__
#define __PHY_MTK_MIPI_CSI_MT8173_REG_H__

#include <linux/bits.h>

/* One register per lane: 0x00 clock lane, 0x04 + 4 * n data lane n */
#define MIPI_RX_ANA_LANE(n)		((n) * 4)
#define RG_CSI_LANE_LDO_EN		BIT(0)
#define RG_CSI_LANE_MIPI_SEL		BIT(3)

#define MIPI_RX_ANA20			0x20
#define RG_CSI_LDO_CORE_EN		BIT(0)
/* Set together with LDO_CORE_EN; meaning unknown, stock never clears it */
#define RG_CSI_LDO_CORE_AUX		BIT(1)

#define MIPI_RX_ANA24			0x24
#define RG_CSI_BG_EN			BIT(0)

/* Pad mode, five 6-bit fields per register: bit set = GPIO, clear = MIPI */
#define MIPI_RX_ANA4C			0x4c
#define MIPI_RX_ANA50			0x50
#define RG_CSI_PAD_GPIO_MODE		(BIT(0) | BIT(6) | BIT(12) | \
					 BIT(18) | BIT(24))

#endif
