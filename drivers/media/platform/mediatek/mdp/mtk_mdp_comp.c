// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Author: Ming Hsiu Tsai <minghsiu.tsai@mediatek.com>
 */

#include <linux/clk.h>
#include <linux/device.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include "mtk_mdp_comp.h"


int mtk_mdp_comp_clock_on(struct device *dev, struct mtk_mdp_comp *comp)
{
	int i, err;

	if (comp->dev) {
		err = pm_runtime_resume_and_get(comp->dev);
		if (err < 0) {
			dev_err(dev, "failed to power on, err %d. type:%d\n",
				err, comp->type);
			return err;
		}
	}

	for (i = 0; i < ARRAY_SIZE(comp->clk); i++) {
		if (IS_ERR(comp->clk[i]))
			continue;
		err = clk_prepare_enable(comp->clk[i]);
		if (err) {
			dev_err(dev,
			"failed to enable clock, err %d. type:%d i:%d\n",
				err, comp->type, i);
			goto err_clk;
		}
	}

	return 0;

err_clk:
	while (--i >= 0)
		if (!IS_ERR(comp->clk[i]))
			clk_disable_unprepare(comp->clk[i]);
	if (comp->dev)
		pm_runtime_put(comp->dev);

	return err;
}

void mtk_mdp_comp_clock_off(struct device *dev, struct mtk_mdp_comp *comp)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(comp->clk); i++) {
		if (IS_ERR(comp->clk[i]))
			continue;
		clk_disable_unprepare(comp->clk[i]);
	}

	if (comp->dev)
		pm_runtime_put(comp->dev);
}

/*
 * Each DMA engine reaches memory through an SMI larb, and the IOMMU driver
 * links the device of each engine to its larb, so that runtime PM of the
 * device powers the larb. The MDP device is RDMA0, behind larb0; the other
 * engines have no driver, and nothing powered their larb. The firmware
 * drives RDMA1 and WROT1, which are behind larb4: with larb4 off, their
 * memory requests stall, and every job ends without writing anything.
 * Power the other DMA engines through runtime PM of their own devices.
 */
static void mtk_mdp_comp_get_dev(struct device *dev, struct device_node *node,
				 struct mtk_mdp_comp *comp)
{
	struct platform_device *pdev;

	if (comp->type == MTK_MDP_RSZ || node == dev->of_node)
		return;

	pdev = of_find_device_by_node(node);
	if (!pdev) {
		dev_warn(dev, "no device for %pOF, its larb is not powered\n",
			 node);
		return;
	}

	comp->dev = &pdev->dev;
	pm_runtime_enable(comp->dev);
}

static void mtk_mdp_comp_put_dev(struct mtk_mdp_comp *comp)
{
	if (!comp->dev)
		return;

	pm_runtime_disable(comp->dev);
	put_device(comp->dev);
	comp->dev = NULL;
}

int mtk_mdp_comp_init(struct device *dev, struct device_node *node,
		      struct mtk_mdp_comp *comp,
		      enum mtk_mdp_comp_type comp_type)
{
	int ret;
	int i;

	comp->dev_node = of_node_get(node);
	comp->type = comp_type;

	for (i = 0; i < ARRAY_SIZE(comp->clk); i++) {
		comp->clk[i] = of_clk_get(node, i);
		if (IS_ERR(comp->clk[i])) {
			ret = dev_err_probe(dev, PTR_ERR(comp->clk[i]),
					    "Failed to get clock\n");
			goto put_dev;
		}

		/* Only RDMA needs two clocks */
		if (comp->type != MTK_MDP_RDMA)
			break;
	}

	mtk_mdp_comp_get_dev(dev, node, comp);

	return 0;

put_dev:
	of_node_put(comp->dev_node);

	return ret;
}

void mtk_mdp_comp_deinit(struct device *dev, struct mtk_mdp_comp *comp)
{
	mtk_mdp_comp_put_dev(comp);
	of_node_put(comp->dev_node);
}
