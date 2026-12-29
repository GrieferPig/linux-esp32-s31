// SPDX-License-Identifier: GPL-2.0-only
/*
 * Fitipower EK79007 7-inch 1024x600 MIPI-DSI panel driver.
 *
 * Init sequence and default timings from espressif esp-bsp
 * esp32_p4_function_ev_board and esp-iot-solution esp_lcd_ek79007
 * (EK79007_1024_600_PANEL_60HZ_CONFIG).
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

#define EK79007_PAD_CONTROL	0xb2
#define EK79007_DSI_2_LANE	0x10

struct ek79007 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset_gpio;
	struct regulator *supply;
	enum drm_panel_orientation orientation;
};

static inline struct ek79007 *panel_to_ek79007(struct drm_panel *panel)
{
	return container_of(panel, struct ek79007, panel);
}

static const struct drm_display_mode ek79007_default_mode = {
	/* 240 MHz / 5 = 48 MHz on ESP32-P4 (IDF asks for 52 MHz). */
	.clock		= 48000,

	.hdisplay	= 1024,
	.hsync_start	= 1024 + 160,
	.hsync_end	= 1024 + 160 + 10,
	.htotal		= 1024 + 160 + 10 + 160,

	.vdisplay	= 600,
	.vsync_start	= 600 + 12,
	.vsync_end	= 600 + 12 + 1,
	.vtotal		= 600 + 12 + 1 + 23,

	.width_mm	= 154,
	.height_mm	= 86,
};

static int ek79007_init_sequence(struct ek79007 *ctx)
{
	static const u8 init[][2] = {
		{ 0x80, 0x8b }, { 0x81, 0x78 }, { 0x82, 0x84 }, { 0x83, 0x88 },
		{ 0x84, 0xa8 }, { 0x85, 0xe3 }, { 0x86, 0x88 },
	};
	struct mipi_dsi_device *dsi = ctx->dsi;
	const u8 lane_cmd[2] = { EK79007_PAD_CONTROL, EK79007_DSI_2_LANE };
	size_t i;
	int ret, try;

	/* Retry the first write while the panel finishes waking up. */
	for (try = 0; try < 10; try++) {
		ret = mipi_dsi_dcs_write_buffer(dsi, lane_cmd, sizeof(lane_cmd));
		if (!ret)
			break;
		msleep(20);
	}
	if (ret < 0)
		return ret;

	for (i = 0; i < ARRAY_SIZE(init); i++) {
		ret = mipi_dsi_dcs_write_buffer(dsi, init[i], sizeof(init[i]));
		if (ret < 0)
			return ret;
	}

	ret = mipi_dsi_dcs_exit_sleep_mode(dsi);
	if (ret)
		return ret;
	msleep(120);

	return 0;
}

static int ek79007_prepare(struct drm_panel *panel)
{
	struct ek79007 *ctx = panel_to_ek79007(panel);
	int ret;

	ret = regulator_enable(ctx->supply);
	if (ret)
		return ret;

	if (ctx->reset_gpio) {
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		msleep(100);
		gpiod_set_value_cansleep(ctx->reset_gpio, 0);
		msleep(120);
	}

	ret = ek79007_init_sequence(ctx);
	if (ret) {
		regulator_disable(ctx->supply);
		return ret;
	}

	return 0;
}

static int ek79007_enable(struct drm_panel *panel)
{
	struct ek79007 *ctx = panel_to_ek79007(panel);

	return mipi_dsi_dcs_set_display_on(ctx->dsi);
}

static int ek79007_disable(struct drm_panel *panel)
{
	struct ek79007 *ctx = panel_to_ek79007(panel);

	return mipi_dsi_dcs_set_display_off(ctx->dsi);
}

static int ek79007_unprepare(struct drm_panel *panel)
{
	struct ek79007 *ctx = panel_to_ek79007(panel);

	mipi_dsi_dcs_enter_sleep_mode(ctx->dsi);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_disable(ctx->supply);

	return 0;
}

static int ek79007_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	struct ek79007 *ctx = panel_to_ek79007(panel);
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &ek79007_default_mode);
	if (!mode)
		return -ENOMEM;

	drm_mode_set_name(mode);
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_probed_add(connector, mode);

	connector->display_info.width_mm = mode->width_mm;
	connector->display_info.height_mm = mode->height_mm;
	drm_connector_set_panel_orientation(connector, ctx->orientation);

	return 1;
}

static enum drm_panel_orientation ek79007_get_orientation(struct drm_panel *panel)
{
	struct ek79007 *ctx = panel_to_ek79007(panel);

	return ctx->orientation;
}

static const struct drm_panel_funcs ek79007_funcs = {
	.prepare = ek79007_prepare,
	.enable = ek79007_enable,
	.disable = ek79007_disable,
	.unprepare = ek79007_unprepare,
	.get_modes = ek79007_get_modes,
	.get_orientation = ek79007_get_orientation,
};

static int ek79007_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct ek79007 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ek79007, panel, &ek79007_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	mipi_dsi_set_drvdata(dsi, ctx);
	ctx->dsi = dsi;

	ctx->supply = devm_regulator_get(dev, "power");
	if (IS_ERR(ctx->supply))
		return dev_err_probe(dev, PTR_ERR(ctx->supply),
				     "failed to get power regulator\n");

	ctx->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset GPIO\n");

	ret = of_drm_get_panel_orientation(dev->of_node, &ctx->orientation);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get orientation\n");

	ctx->panel.prepare_prev_first = true;

	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "failed to find backlight\n");

	drm_panel_add(&ctx->panel);

	dsi->lanes = 2;
	dsi->format = MIPI_DSI_FMT_RGB565;
	dsi->hs_rate = 1000000000;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_MODE_LPM;

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}

	return 0;
}

static void ek79007_remove(struct mipi_dsi_device *dsi)
{
	struct ek79007 *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id ek79007_of_match[] = {
	{ .compatible = "fitipower,ek79007" },
	{ .compatible = "espressif,ek79007-1024x600" },
	{ }
};
MODULE_DEVICE_TABLE(of, ek79007_of_match);

static struct mipi_dsi_driver ek79007_driver = {
	.probe = ek79007_probe,
	.remove = ek79007_remove,
	.driver = {
		.name = "panel-fitipower-ek79007",
		.of_match_table = ek79007_of_match,
	},
};
module_mipi_dsi_driver(ek79007_driver);

MODULE_DESCRIPTION("Fitipower EK79007 1024x600 MIPI-DSI panel driver");
MODULE_LICENSE("GPL");
