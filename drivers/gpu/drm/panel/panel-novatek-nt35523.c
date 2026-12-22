// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sharp 7.9" 1536x2048 panel with a Novatek NT35523 driver IC, as fitted to the
 * Xiaomi Mi Pad 3 (cappu). Sequences and timings are those of the vendor's
 * "nt35523_wqxga_dsi_vdo_sharp" driver.
 *
 * The panel has two 4-lane DSI ports, one per half of each line. The host owns the
 * split: this driver sees a single DSI device with the full 1536x2048 mode, and the
 * host sends every command down both links.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct nt35523 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator *vddio;
	struct regulator *vsp;
	struct regulator *vsn;
	struct gpio_descs *resets;
};

static inline struct nt35523 *to_nt35523(struct drm_panel *panel)
{
	return container_of(panel, struct nt35523, panel);
}

static void nt35523_reset(struct nt35523 *ctx, int value)
{
	unsigned int i;

	if (!ctx->resets)
		return;

	/* logical value: 1 holds the panel in reset */
	for (i = 0; i < ctx->resets->ndescs; i++)
		gpiod_set_value_cansleep(ctx->resets->desc[i], value);
}

static int nt35523_power_on(struct nt35523 *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ret = regulator_enable(ctx->vddio);
	if (ret) {
		dev_err(dev, "vddio: %d\n", ret);
		return ret;
	}
	msleep(12);

	ret = regulator_enable(ctx->vsp);
	if (ret) {
		dev_err(dev, "vsp: %d\n", ret);
		goto err_vddio;
	}
	msleep(14);

	ret = regulator_enable(ctx->vsn);
	if (ret) {
		dev_err(dev, "vsn: %d\n", ret);
		goto err_vsp;
	}
	msleep(26);

	/* Send a NOP so both links are in LP-11 before releasing reset. */
	ret = mipi_dsi_dcs_nop(ctx->dsi);
	if (ret < 0) {
		dev_err(dev, "NOP before reset: %d\n", ret);
		goto err_vsn;
	}
	usleep_range(1000, 2000);

	nt35523_reset(ctx, 0);
	msleep(12);
	nt35523_reset(ctx, 1);
	msleep(12);
	nt35523_reset(ctx, 0);
	msleep(32);

	return 0;

err_vsn:
	regulator_disable(ctx->vsn);
err_vsp:
	regulator_disable(ctx->vsp);
err_vddio:
	regulator_disable(ctx->vddio);
	return ret;
}

static void nt35523_power_off(struct nt35523 *ctx)
{
	nt35523_reset(ctx, 1);
	msleep(10);
	regulator_disable(ctx->vsn);
	msleep(10);
	regulator_disable(ctx->vsp);
	msleep(10);
	regulator_disable(ctx->vddio);
}

static int nt35523_prepare(struct drm_panel *panel)
{
	struct nt35523 *ctx = to_nt35523(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u8 mode = 0;
	int ret;

	ret = nt35523_power_on(ctx);
	if (ret)
		return ret;

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xce, 0xf0, 0x1f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xce, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd7, 0x00, 0x2f);
	/* panel-side brightness at full scale: the LP8556 sets the level */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x24);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x00, 0x00);
	if (dsi_ctx.accum_err) {
		nt35523_power_off(ctx);
		return dsi_ctx.accum_err;
	}

	/* 0x9c = booster on, sleep out, normal mode, display on (the vendor's ESD check) */
	ret = mipi_dsi_dcs_get_power_mode(ctx->dsi, &mode);
	dev_info(&ctx->dsi->dev, "panel initialised, power mode %#04x (read: %d)\n", mode, ret);

	return 0;
}

static int nt35523_unprepare(struct drm_panel *panel)
{
	struct nt35523 *ctx = to_nt35523(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x00);
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 100);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 10);

	msleep(140);
	nt35523_power_off(ctx);

	return 0;
}

/*
 * The vendor runs each link in burst mode at 790 Mbit/s per lane and gets 60.3 to
 * 60.5 Hz out of it (measured: 16.52 ms per frame). In burst mode the link sets the
 * frame time, so the horizontal blanking here is chosen to give the MediaTek host
 * the same line time at the same lane rate: per link, 768 active pixels in a
 * 1055-pixel line at 131.67 MHz. Vertical timings are the vendor's.
 */
static const struct drm_display_mode nt35523_mode = {
	.clock = 263333,
	.hdisplay = 1536,
	.hsync_start = 1536 + 424,
	.hsync_end = 1536 + 424 + 10,
	.htotal = 1536 + 424 + 10 + 140,
	.vdisplay = 2048,
	.vsync_start = 2048 + 23,
	.vsync_end = 2048 + 23 + 2,
	.vtotal = 2048 + 23 + 2 + 8,
	.width_mm = 120,
	.height_mm = 160,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int nt35523_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	/* RGB888 on the links: lets the host dither its wider pipeline down to 8 bits */
	connector->display_info.bpc = 8;

	return drm_connector_helper_get_modes_fixed(connector, &nt35523_mode);
}

static const struct drm_panel_funcs nt35523_funcs = {
	.prepare = nt35523_prepare,
	.unprepare = nt35523_unprepare,
	.get_modes = nt35523_get_modes,
};

/*
 * Panel status over DSI, for checking a link without looking at the glass:
 * power mode (0x0a), address mode (0x0b), pixel format (0x0c), display mode (0x0d),
 * signal mode (0x0e), self-diagnostic (0x0f) and the DSI error count (0x05).
 */
static ssize_t dsi_status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mipi_dsi_device *dsi = to_mipi_dsi_device(dev);
	static const u8 regs[] = { 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f, 0x05 };
	struct nt35523 *ctx = mipi_dsi_get_drvdata(dsi);
	ssize_t len = 0;
	unsigned int i;

	/* the host is powered down along with the panel */
	if (!ctx->panel.prepared)
		return sysfs_emit(buf, "off\n");

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		u8 val = 0;
		ssize_t ret = mipi_dsi_dcs_read(dsi, regs[i], &val, 1);

		if (ret < 0)
			len += sysfs_emit_at(buf, len, "%02x: error %zd\n", regs[i], ret);
		else
			len += sysfs_emit_at(buf, len, "%02x: %02x\n", regs[i], val);
	}

	return len;
}
static DEVICE_ATTR_RO(dsi_status);

static struct attribute *nt35523_attrs[] = {
	&dev_attr_dsi_status.attr,
	NULL
};
ATTRIBUTE_GROUPS(nt35523);

static int nt35523_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct nt35523 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct nt35523, panel, &nt35523_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	ctx->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(ctx->vddio))
		return dev_err_probe(dev, PTR_ERR(ctx->vddio), "vddio supply\n");

	ctx->vsp = devm_regulator_get(dev, "vsp");
	if (IS_ERR(ctx->vsp))
		return dev_err_probe(dev, PTR_ERR(ctx->vsp), "vsp supply\n");

	ctx->vsn = devm_regulator_get(dev, "vsn");
	if (IS_ERR(ctx->vsn))
		return dev_err_probe(dev, PTR_ERR(ctx->vsn), "vsn supply\n");

	/* asserted (in reset) only from the power-on sequence, not here */
	ctx->resets = devm_gpiod_get_array_optional(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->resets))
		return dev_err_probe(dev, PTR_ERR(ctx->resets), "reset GPIOs\n");

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_MODE_LPM | MIPI_DSI_CLOCK_NON_CONTINUOUS;

	/* the host must have the lanes in LP-11 before reset is released */
	ctx->panel.prepare_prev_first = true;

	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "DSI attach\n");
	}

	return 0;
}

static void nt35523_remove(struct mipi_dsi_device *dsi)
{
	struct nt35523 *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id nt35523_of_match[] = {
	{ .compatible = "xiaomi,cappu-nt35523" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, nt35523_of_match);

static struct mipi_dsi_driver nt35523_driver = {
	.probe = nt35523_probe,
	.remove = nt35523_remove,
	.driver = {
		.name = "panel-novatek-nt35523",
		.of_match_table = nt35523_of_match,
		.dev_groups = nt35523_groups,
	},
};
module_mipi_dsi_driver(nt35523_driver);

MODULE_DESCRIPTION("Sharp 1536x2048 dual-DSI panel with Novatek NT35523 (Xiaomi Mi Pad 3)");
MODULE_LICENSE("GPL");
