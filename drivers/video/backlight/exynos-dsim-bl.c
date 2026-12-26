// SPDX-License-Identifier: GPL-2.0-only
/*
 * Brightness and power of a command-mode MIPI DSI panel behind a Samsung
 * DSIM the bootloader has set up and keeps refreshing from a framebuffer.
 *
 * Only DCS commands are sent, through the DSIM's command FIFO: the link's
 * setup and the picture's path are left as they are.
 */

#include <linux/backlight.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include <video/mipi_display.h>

#define DSIM_PKTHDR		0x3c
#define DSIM_FIFOCTRL		0x4c
#define DSIM_SFR_HEADER_EMPTY	BIT(22)

#define DCS_BRIGHTNESS_CTRL	BIT(5)

struct dsim_bl {
	void __iomem *regs;
	bool on;
};

static int dsim_bl_wait(struct dsim_bl *bl)
{
	u32 val;

	return readl_poll_timeout(bl->regs + DSIM_FIFOCTRL, val,
				  val & DSIM_SFR_HEADER_EMPTY, 10, 50000);
}

static int dsim_bl_write(struct dsim_bl *bl, u8 type, u8 cmd, u8 param)
{
	int ret = dsim_bl_wait(bl);

	if (ret)
		return ret;

	writel(type | cmd << 8 | param << 16, bl->regs + DSIM_PKTHDR);

	return dsim_bl_wait(bl);
}

static int dsim_bl_update_status(struct backlight_device *bd)
{
	struct dsim_bl *bl = bl_get_data(bd);
	bool on = !backlight_is_blank(bd);
	int ret;

	if (on) {
		ret = dsim_bl_write(bl, MIPI_DSI_DCS_SHORT_WRITE_PARAM,
				    MIPI_DCS_WRITE_CONTROL_DISPLAY,
				    DCS_BRIGHTNESS_CTRL);
		if (ret)
			return ret;

		ret = dsim_bl_write(bl, MIPI_DSI_DCS_SHORT_WRITE_PARAM,
				    MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
				    bd->props.brightness);
		if (ret)
			return ret;
	}

	if (on == bl->on)
		return 0;

	ret = dsim_bl_write(bl, MIPI_DSI_DCS_SHORT_WRITE,
			    on ? MIPI_DCS_SET_DISPLAY_ON :
				 MIPI_DCS_SET_DISPLAY_OFF, 0);
	if (!ret)
		bl->on = on;

	return ret;
}

static const struct backlight_ops dsim_bl_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = dsim_bl_update_status,
};

static int dsim_bl_probe(struct platform_device *pdev)
{
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.scale = BACKLIGHT_SCALE_LINEAR,
		.max_brightness = 255,
		.brightness = 160,
	};
	struct device *dev = &pdev->dev;
	struct backlight_device *bd;
	struct dsim_bl *bl;
	struct clk *clk;

	bl = devm_kzalloc(dev, sizeof(*bl), GFP_KERNEL);
	if (!bl)
		return -ENOMEM;

	bl->on = true;
	bl->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(bl->regs))
		return PTR_ERR(bl->regs);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "no bus clock\n");

	bd = devm_backlight_device_register(dev, "panel", dev, bl,
					    &dsim_bl_ops, &props);
	if (IS_ERR(bd))
		return PTR_ERR(bd);

	return backlight_update_status(bd);
}

static const struct of_device_id dsim_bl_of_match[] = {
	{ .compatible = "samsung,exynos7420-dsim-backlight" },
	{ }
};
MODULE_DEVICE_TABLE(of, dsim_bl_of_match);

static struct platform_driver dsim_bl_driver = {
	.driver = {
		.name = "exynos-dsim-backlight",
		.of_match_table = dsim_bl_of_match,
	},
	.probe = dsim_bl_probe,
};
module_platform_driver(dsim_bl_driver);

MODULE_DESCRIPTION("Backlight of a panel behind a Samsung DSIM");
MODULE_LICENSE("GPL");
