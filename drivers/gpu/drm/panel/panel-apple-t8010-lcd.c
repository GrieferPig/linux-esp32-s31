// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * The LCD of the A10 iPhones, behind the SoC's Synopsys DesignWare MIPI DSI
 * host
 *
 * iBoot sets up the DSI link and the panel, and the display pipe keeps
 * streaming video. As on iOS, this only puts the panel to sleep and wakes
 * it up, with DCS short writes through the host's generic packet interface,
 * while the link and the pipe keep running. The host sends the commands in
 * low power during video blanking (iBoot enables LP_CMD_EN in VID_MODE_CFG
 * and the GEN_*_LP bits of CMD_MODE_CFG).
 *
 * The delays are iOS's: 134 ms after "enter sleep", 100 ms between "exit
 * sleep" and "display on", and 84 ms before the backlight may come on. The
 * backlight, if the panel has one, goes off before the panel sleeps and on
 * after it woke.
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include <drm/drm_connector.h>
#include <drm/drm_panel.h>
#include <video/mipi_display.h>

#define DSI_GEN_HDR		0x6c
#define DSI_CMD_PKT_STATUS	0x74
#define  DSI_GEN_CMD_EMPTY	BIT(0)

struct t8010_lcd {
	struct drm_panel panel;
	struct device *dev;
	void __iomem *dsi;
	bool asleep;
};

static int t8010_lcd_dcs(struct t8010_lcd *lcd, u8 cmd)
{
	u32 st;
	int ret;

	writel(MIPI_DSI_DCS_SHORT_WRITE | cmd << 8, lcd->dsi + DSI_GEN_HDR);
	ret = readl_poll_timeout(lcd->dsi + DSI_CMD_PKT_STATUS, st,
				 st & DSI_GEN_CMD_EMPTY, 25, 100000);
	if (ret)
		dev_err(lcd->dev, "DCS %#04x not sent (status %#010x)\n", cmd, st);
	return ret;
}

static int t8010_lcd_disable(struct drm_panel *panel)
{
	struct t8010_lcd *lcd = container_of(panel, struct t8010_lcd, panel);

	if (lcd->asleep)
		return 0;
	t8010_lcd_dcs(lcd, MIPI_DCS_SET_DISPLAY_OFF);
	t8010_lcd_dcs(lcd, MIPI_DCS_ENTER_SLEEP_MODE);
	msleep(134);
	lcd->asleep = true;
	return 0;
}

static int t8010_lcd_enable(struct drm_panel *panel)
{
	struct t8010_lcd *lcd = container_of(panel, struct t8010_lcd, panel);

	if (!lcd->asleep)
		return 0;	/* iBoot left it on */
	t8010_lcd_dcs(lcd, MIPI_DCS_EXIT_SLEEP_MODE);
	msleep(100);
	t8010_lcd_dcs(lcd, MIPI_DCS_SET_DISPLAY_ON);
	msleep(84);
	lcd->asleep = false;
	return 0;
}

static const struct drm_panel_funcs t8010_lcd_funcs = {
	.disable = t8010_lcd_disable,
	.enable = t8010_lcd_enable,
};

static int t8010_lcd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct t8010_lcd *lcd;
	struct resource *res;
	int ret;

	lcd = devm_drm_panel_alloc(dev, struct t8010_lcd, panel, &t8010_lcd_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(lcd))
		return PTR_ERR(lcd);
	lcd->dev = dev;

	/* The DSI host is iBoot's, and shared: map it without claiming it. */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	lcd->dsi = devm_ioremap(dev, res->start, resource_size(res));
	if (!lcd->dsi)
		return -ENOMEM;

	ret = drm_panel_of_backlight(&lcd->panel);
	if (ret)
		return dev_err_probe(dev, ret, "backlight\n");

	return devm_drm_panel_add(dev, &lcd->panel);
}

static const struct of_device_id t8010_lcd_of_match[] = {
	{ .compatible = "apple,t8010-lcd" },
	{}
};
MODULE_DEVICE_TABLE(of, t8010_lcd_of_match);

static struct platform_driver t8010_lcd_driver = {
	.driver = {
		.name = "panel-apple-t8010-lcd",
		.of_match_table = t8010_lcd_of_match,
	},
	.probe = t8010_lcd_probe,
};
module_platform_driver(t8010_lcd_driver);

MODULE_DESCRIPTION("Apple A10 iPhone LCD sleep over the DSI link iBoot set up");
MODULE_LICENSE("Dual MIT/GPL");
