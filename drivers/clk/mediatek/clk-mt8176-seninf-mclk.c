// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal CCF provider for MT8173/MT8176 SENINF sensor MCLK outputs
 * (MCLK1 on CMMCLK / MCLK2 on CM2MCLK).
 *
 * On MT8173/MT8176, topckgen camtg_sel runs at 48 MHz (univpll_d26) and
 * each SENINF timing-generator divides it by 2 to output 24 MHz.
 */

#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/mutex.h>

#define SENINF_TOP_CTRL			0x0000
#define SENINF_TOP_CTRL_PCLK_EN(idx)	BIT(10 + (idx))

#define SENINF_CTRL(idx)		(0x0100 + (idx) * 0x400)
#define SENINF_CTRL_EN			BIT(0)
#define SENINF_CTRL_CSI2_SRC_SEL_MIPI	BIT(15)

#define SENINF_TG_PH_CNT(idx)		(0x0200 + (idx) * 0x400)
#define SENINF_TG_SEN_CK(idx)		(0x0204 + (idx) * 0x400)
#define SENINF_TG_PH_CNT_MCLK_EN	(BIT(31) | BIT(29) | BIT(0))
#define SENINF_TG_SEN_CK_DIV2		0x00010001

#define MT8176_SENINF_NUM_MCLKS		2
#define MT8176_SENINF_MCLK_RATE		24000000UL

static const char * const mt8176_seninf_clk_names[] = {
	"camtg_sel",
	"img_cam_smi",
	"img_cam_cam",
	"img_sen_tg",
	"img_sen_cam",
};

struct mt8176_seninf_mclk_priv;

struct mt8176_seninf_mclk_ch {
	struct clk_hw hw;
	struct mt8176_seninf_mclk_priv *priv;
	unsigned int idx;
};

struct mt8176_seninf_mclk_priv {
	struct device *dev;
	void __iomem *base;
	struct clk_bulk_data clks[ARRAY_SIZE(mt8176_seninf_clk_names)];
	struct mutex lock;
	unsigned int active_mask;
	struct mt8176_seninf_mclk_ch ch[MT8176_SENINF_NUM_MCLKS];
	struct clk_hw_onecell_data *hw_data;
};

static inline struct mt8176_seninf_mclk_ch *to_mclk_ch(struct clk_hw *hw)
{
	return container_of(hw, struct mt8176_seninf_mclk_ch, hw);
}

static int mt8176_seninf_mclk_prepare(struct clk_hw *hw)
{
	struct mt8176_seninf_mclk_ch *ch = to_mclk_ch(hw);
	struct mt8176_seninf_mclk_priv *priv = ch->priv;
	u32 val;
	int ret = 0;

	mutex_lock(&priv->lock);
	if (!priv->active_mask) {
		ret = pm_runtime_resume_and_get(priv->dev);
		if (ret)
			goto out;

		ret = clk_bulk_prepare_enable(ARRAY_SIZE(priv->clks), priv->clks);
		if (ret) {
			pm_runtime_put_sync(priv->dev);
			goto out;
		}
	}

	val = readl(priv->base + SENINF_TOP_CTRL);
	val |= SENINF_TOP_CTRL_PCLK_EN(ch->idx);
	writel(val, priv->base + SENINF_TOP_CTRL);

	val = readl(priv->base + SENINF_CTRL(ch->idx));
	val |= SENINF_CTRL_CSI2_SRC_SEL_MIPI | SENINF_CTRL_EN;
	writel(val, priv->base + SENINF_CTRL(ch->idx));

	writel(SENINF_TG_SEN_CK_DIV2, priv->base + SENINF_TG_SEN_CK(ch->idx));
	val = readl(priv->base + SENINF_TG_PH_CNT(ch->idx));
	val |= SENINF_TG_PH_CNT_MCLK_EN;
	writel(val, priv->base + SENINF_TG_PH_CNT(ch->idx));

	priv->active_mask |= BIT(ch->idx);
out:
	mutex_unlock(&priv->lock);
	return ret;
}

static void mt8176_seninf_mclk_unprepare(struct clk_hw *hw)
{
	struct mt8176_seninf_mclk_ch *ch = to_mclk_ch(hw);
	struct mt8176_seninf_mclk_priv *priv = ch->priv;
	u32 val;

	mutex_lock(&priv->lock);
	if (!(priv->active_mask & BIT(ch->idx)))
		goto out;

	val = readl(priv->base + SENINF_TG_PH_CNT(ch->idx));
	val &= ~SENINF_TG_PH_CNT_MCLK_EN;
	writel(val, priv->base + SENINF_TG_PH_CNT(ch->idx));

	val = readl(priv->base + SENINF_CTRL(ch->idx));
	val &= ~SENINF_CTRL_CSI2_SRC_SEL_MIPI;
	writel(val, priv->base + SENINF_CTRL(ch->idx));

	val = readl(priv->base + SENINF_TOP_CTRL);
	val &= ~SENINF_TOP_CTRL_PCLK_EN(ch->idx);
	writel(val, priv->base + SENINF_TOP_CTRL);

	priv->active_mask &= ~BIT(ch->idx);
	if (!priv->active_mask) {
		clk_bulk_disable_unprepare(ARRAY_SIZE(priv->clks), priv->clks);
		pm_runtime_put_sync(priv->dev);
	}
out:
	mutex_unlock(&priv->lock);
}

static unsigned long mt8176_seninf_mclk_recalc_rate(struct clk_hw *hw,
						    unsigned long parent_rate)
{
	return MT8176_SENINF_MCLK_RATE;
}

static int mt8176_seninf_mclk_determine_rate(struct clk_hw *hw,
					     struct clk_rate_request *req)
{
	req->rate = MT8176_SENINF_MCLK_RATE;
	return 0;
}

static int mt8176_seninf_mclk_set_rate(struct clk_hw *hw, unsigned long rate,
				       unsigned long parent_rate)
{
	return rate == MT8176_SENINF_MCLK_RATE ? 0 : -EINVAL;
}

static const struct clk_ops mt8176_seninf_mclk_ops = {
	.prepare = mt8176_seninf_mclk_prepare,
	.unprepare = mt8176_seninf_mclk_unprepare,
	.recalc_rate = mt8176_seninf_mclk_recalc_rate,
	.determine_rate = mt8176_seninf_mclk_determine_rate,
	.set_rate = mt8176_seninf_mclk_set_rate,
};

static int mt8176_seninf_mclk_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt8176_seninf_mclk_priv *priv;
	static const char * const names[MT8176_SENINF_NUM_MCLKS] = {
		"seninf_mclk1", "seninf_mclk2"
	};
	unsigned int i;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	mutex_init(&priv->lock);

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	for (i = 0; i < ARRAY_SIZE(mt8176_seninf_clk_names); i++)
		priv->clks[i].id = mt8176_seninf_clk_names[i];

	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(priv->clks), priv->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get seninf clocks\n");

	priv->hw_data = devm_kzalloc(dev,
				     struct_size(priv->hw_data, hws,
						 MT8176_SENINF_NUM_MCLKS),
				     GFP_KERNEL);
	if (!priv->hw_data)
		return -ENOMEM;

	priv->hw_data->num = MT8176_SENINF_NUM_MCLKS;
	for (i = 0; i < MT8176_SENINF_NUM_MCLKS; i++) {
		struct clk_init_data init = {
			.name = names[i],
			.ops = &mt8176_seninf_mclk_ops,
		};

		priv->ch[i].priv = priv;
		priv->ch[i].idx = i;
		priv->ch[i].hw.init = &init;

		ret = devm_clk_hw_register(dev, &priv->ch[i].hw);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to register %s\n", names[i]);

		priv->hw_data->hws[i] = &priv->ch[i].hw;
	}

	platform_set_drvdata(pdev, priv);
	devm_pm_runtime_enable(dev);

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get,
					  priv->hw_data);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add clk provider\n");

	dev_info(dev, "registered MT8176 SENINF MCLK1/MCLK2 (24 MHz)\n");
	return 0;
}

static const struct of_device_id mt8176_seninf_mclk_of_match[] = {
	{ .compatible = "mediatek,mt8176-seninf-mclk" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt8176_seninf_mclk_of_match);

static struct platform_driver mt8176_seninf_mclk_driver = {
	.driver = {
		.name = "mt8176-seninf-mclk",
		.of_match_table = mt8176_seninf_mclk_of_match,
	},
	.probe = mt8176_seninf_mclk_probe,
};
module_platform_driver(mt8176_seninf_mclk_driver);

MODULE_DESCRIPTION("MediaTek MT8173/MT8176 SENINF sensor MCLK provider");
MODULE_LICENSE("GPL");
