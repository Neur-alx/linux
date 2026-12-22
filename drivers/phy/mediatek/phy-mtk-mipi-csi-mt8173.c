// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT8173 MIPI CSI-2 receiver D-PHY (analog block) driver
 *
 * One instance per analog block. The HS-RX offset calibration that the
 * vendor software runs right after power-up uses registers of the sensor
 * interface block and is therefore done by the seninf driver.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/property.h>

#include "phy-mtk-io.h"
#include "phy-mtk-mipi-csi-mt8173-reg.h"

struct mtk_csi_rx_phy {
	void __iomem *base;
	/* clock lane register plus one register per data lane */
	unsigned int num_lane_regs;
};

static void mtk_csi_rx_phy_lanes_set(struct mtk_csi_rx_phy *priv, u32 bits)
{
	unsigned int i;

	for (i = 0; i < priv->num_lane_regs; i++)
		mtk_phy_set_bits(priv->base + MIPI_RX_ANA_LANE(i), bits);
}

static void mtk_csi_rx_phy_lanes_clear(struct mtk_csi_rx_phy *priv, u32 bits)
{
	unsigned int i;

	for (i = 0; i < priv->num_lane_regs; i++)
		mtk_phy_clear_bits(priv->base + MIPI_RX_ANA_LANE(i), bits);
}

static int mtk_csi_rx_phy_power_on(struct phy *phy)
{
	struct mtk_csi_rx_phy *priv = phy_get_drvdata(phy);
	void __iomem *base = priv->base;

	mtk_phy_clear_bits(base + MIPI_RX_ANA4C, RG_CSI_PAD_GPIO_MODE);
	mtk_phy_clear_bits(base + MIPI_RX_ANA50, RG_CSI_PAD_GPIO_MODE);

	mtk_csi_rx_phy_lanes_set(priv, RG_CSI_LANE_MIPI_SEL);

	/* Band-gap first; 30 us and 1 us below are stock values */
	mtk_phy_set_bits(base + MIPI_RX_ANA24, RG_CSI_BG_EN);
	fsleep(30);

	mtk_phy_set_bits(base + MIPI_RX_ANA20,
			 RG_CSI_LDO_CORE_EN | RG_CSI_LDO_CORE_AUX);
	fsleep(1);

	mtk_csi_rx_phy_lanes_set(priv, RG_CSI_LANE_LDO_EN);

	return 0;
}

static int mtk_csi_rx_phy_power_off(struct phy *phy)
{
	struct mtk_csi_rx_phy *priv = phy_get_drvdata(phy);
	void __iomem *base = priv->base;

	mtk_phy_clear_bits(base + MIPI_RX_ANA24, RG_CSI_BG_EN);
	/* Stock clears only the core enable and leaves the aux bit set */
	mtk_phy_clear_bits(base + MIPI_RX_ANA20, RG_CSI_LDO_CORE_EN);

	mtk_csi_rx_phy_lanes_clear(priv, RG_CSI_LANE_LDO_EN);

	mtk_phy_set_bits(base + MIPI_RX_ANA4C, RG_CSI_PAD_GPIO_MODE);
	mtk_phy_set_bits(base + MIPI_RX_ANA50, RG_CSI_PAD_GPIO_MODE);

	mtk_csi_rx_phy_lanes_clear(priv, RG_CSI_LANE_MIPI_SEL);

	return 0;
}

static const struct phy_ops mtk_csi_rx_phy_ops = {
	.power_on	= mtk_csi_rx_phy_power_on,
	.power_off	= mtk_csi_rx_phy_power_off,
	.owner		= THIS_MODULE,
};

static int mtk_csi_rx_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct mtk_csi_rx_phy *priv;
	struct phy *phy;
	u32 num_lanes;
	int ret;

	priv = devm_kzalloc_obj(dev, *priv);
	if (!priv)
		return -ENOMEM;

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	ret = device_property_read_u32(dev, "num-lanes", &num_lanes);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read num-lanes\n");

	if (num_lanes != 2 && num_lanes != 4)
		return dev_err_probe(dev, -EINVAL,
				     "unsupported num-lanes %u\n", num_lanes);

	priv->num_lane_regs = num_lanes + 1;

	phy = devm_phy_create(dev, NULL, &mtk_csi_rx_phy_ops);
	if (IS_ERR(phy))
		return dev_err_probe(dev, PTR_ERR(phy),
				     "failed to create PHY\n");

	phy_set_drvdata(phy, priv);

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	if (IS_ERR(provider))
		return dev_err_probe(dev, PTR_ERR(provider),
				     "failed to register PHY provider\n");

	return 0;
}

static const struct of_device_id mtk_csi_rx_phy_of_match[] = {
	{ .compatible = "mediatek,mt8173-mipi-csi-rx-phy" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_csi_rx_phy_of_match);

static struct platform_driver mtk_csi_rx_phy_driver = {
	.probe = mtk_csi_rx_phy_probe,
	.driver = {
		.name = "mtk-mipi-csi-mt8173",
		.of_match_table = mtk_csi_rx_phy_of_match,
	},
};
module_platform_driver(mtk_csi_rx_phy_driver);

MODULE_DESCRIPTION("MediaTek MT8173 MIPI CSI-2 receiver D-PHY driver");
MODULE_LICENSE("GPL");
