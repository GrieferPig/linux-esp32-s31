// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * The A10 iPhone LCD and its Synopsys DesignWare MIPI DSI host.
 *
 * iBoot leaves the host streaming video. Ordinary blanking sends DCS
 * commands in low power during video blanking and leaves the link running.
 * After suspend to idle the panel no longer answers those commands, so for
 * system sleep the host and the panel are powered down as iOS does it. On
 * wake the panel supply comes back, the host is rebuilt in command mode from
 * iBoot's settings, saved at probe, and the panel leaves reset. Without the
 * reset line, the panel supply or a usable snapshot of iBoot's settings,
 * system sleep falls back to the DCS commands only.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/suspend.h>

#include <drm/drm_connector.h>
#include <drm/drm_panel.h>
#include <video/mipi_display.h>

#define DSI_PWR_UP		0x04
#define DSI_MODE_CFG		0x34
#define DSI_GEN_HDR		0x6c
#define DSI_CMD_PKT_STATUS	0x74
#define  DSI_GEN_CMD_EMPTY	BIT(0)
#define DSI_LPCLK_CTRL		0x94
#define DSI_PHY_RSTZ		0xa0
#define DSI_PHY_STATUS		0xb0
#define  DSI_LANES_STOPPED	0x94
#define DSI_PHY_TST_CTRL0	0xb4
#define DSI_INT_MSK0		0xc4
#define DSI_INT_MSK1		0xc8

#define TOP_STATUS		0x04
#define  TOP_PLL_LOCK		BIT(4)
#define TOP_PLL_CTRL		0x34
#define TOP_PLL_WORD		0x38

/* Only these registers belong to the iBoot snapshot. */
static const u16 core_regs[] = {
	0x08, 0x0c, 0x10, 0x14, 0x18, 0x2c, 0x38, 0x3c, 0x48, 0x4c,
	0x50, 0x54, 0x58, 0x5c, 0x60, 0x68, 0x80, 0x8c, 0x90, 0x98,
	0x9c, 0xa4, 0x108, DSI_INT_MSK0, DSI_INT_MSK1,
};
static const u16 top_regs[] = { 0x08, 0x0c, 0x10, TOP_PLL_CTRL, TOP_PLL_WORD };

struct t8010_lcd {
	struct drm_panel panel;
	struct device *dev;
	void __iomem *dsi, *top;
	struct gpio_desc *reset;
	struct regulator *power;
	bool power_on;
	u32 core_cfg[0x108 / 4 + 1], top_cfg[TOP_PLL_WORD / 4 + 1];
	bool snapshot_valid;
	bool asleep, lost;
	bool stopped;
	ktime_t display_on_at;
};

static void t8010_lcd_snapshot(struct t8010_lcd *lcd)
{
	u32 power = readl(lcd->dsi + DSI_PWR_UP);
	u32 mode = readl(lcd->dsi + DSI_MODE_CFG);
	u32 pll = lcd->top ? readl(lcd->top + TOP_STATUS) : 0;
	unsigned int i;

	if (!lcd->top || power != 1 || !(pll & TOP_PLL_LOCK) || mode != 0) {
		dev_warn(lcd->dev, "using DCS-only sleep: PWR_UP=%#x top status=%#x MODE_CFG=%#x\n",
			 power, pll, mode);
		return;
	}

	for (i = 0; i < ARRAY_SIZE(core_regs); i++)
		lcd->core_cfg[core_regs[i] / 4] = readl(lcd->dsi + core_regs[i]);
	for (i = 0; i < ARRAY_SIZE(top_regs); i++)
		lcd->top_cfg[top_regs[i] / 4] = readl(lcd->top + top_regs[i]);
	lcd->snapshot_valid = true;
}

static int t8010_lcd_lost(struct t8010_lcd *lcd, const char *step, int ret)
{
	dev_err(lcd->dev, "panel lost: %s (%d)\n", step, ret);
	lcd->lost = true;
	return ret;
}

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

static void t8010_stop_host(struct t8010_lcd *lcd)
{
	void __iomem *dsi = lcd->dsi;

	writel(readl(dsi + DSI_LPCLK_CTRL) & ~BIT(0), dsi + DSI_LPCLK_CTRL);
	writel(0, dsi + DSI_INT_MSK0);
	writel(0, dsi + DSI_INT_MSK1);
	writel(1, dsi + DSI_MODE_CFG);
	writel(1, dsi + DSI_PHY_TST_CTRL0);
	writel(readl(dsi + DSI_PHY_RSTZ) & ~0xd, dsi + DSI_PHY_RSTZ);
	udelay(1);
	writel(readl(dsi + DSI_PHY_RSTZ) & ~BIT(1), dsi + DSI_PHY_RSTZ);
	writel(0, dsi + DSI_PWR_UP);
}

static int t8010_lcd_unprepare(struct drm_panel *panel)
{
	struct t8010_lcd *lcd = container_of(panel, struct t8010_lcd, panel);
	int ret;

	if (pm_suspend_target_state == PM_SUSPEND_ON || !lcd->snapshot_valid ||
	    lcd->stopped)
		return 0;
	if (!lcd->reset || !lcd->power) {
		dev_warn_once(lcd->dev, "using DCS-only sleep: missing reset or panel supply\n");
		return 0;
	}

	t8010_stop_host(lcd);
	lcd->stopped = true;
	ret = gpiod_direction_output(lcd->reset, 1);
	if (ret)
		return t8010_lcd_lost(lcd, "assert reset", ret);
	ret = regulator_disable(lcd->power);
	if (ret)
		return t8010_lcd_lost(lcd, "disable panel supply", ret);
	lcd->power_on = false;
	return 0;
}

static void t8010_restore_core(struct t8010_lcd *lcd, u16 reg)
{
	writel(lcd->core_cfg[reg / 4], lcd->dsi + reg);
}

static int t8010_start_host(struct t8010_lcd *lcd)
{
	static const u16 video_regs[] = {
		0xa4, 0x2c, 0x0c, 0x10, 0x14, 0x38, 0x3c, 0x48,
		0x4c, 0x50, 0x54, 0x58, 0x60, 0x5c,
	};
	static const u16 cmd_regs[] = { 0x18, 0x90, 0x108, 0x9c, 0x98, 0x68 };
	void __iomem *dsi = lcd->dsi, *top = lcd->top;
	u32 f = 0x80000000 | (lcd->top_cfg[TOP_PLL_CTRL / 4] & 0x3f0);
	unsigned int i;
	u32 val;
	int ret;

	writel(0x80000000, top + TOP_PLL_CTRL);
	t8010_restore_core(lcd, 0x08);
	writel(1, dsi + DSI_MODE_CFG);
	for (i = 0; i < ARRAY_SIZE(video_regs); i++)
		t8010_restore_core(lcd, video_regs[i]);
	writel(0, dsi + DSI_LPCLK_CTRL);
	for (i = 0; i < ARRAY_SIZE(cmd_regs); i++)
		t8010_restore_core(lcd, cmd_regs[i]);
	writel(lcd->top_cfg[0x08 / 4], top + 0x08);
	writel(lcd->top_cfg[0x0c / 4], top + 0x0c);
	writel(lcd->top_cfg[0x10 / 4], top + 0x10);

	writel(0, dsi + DSI_PHY_TST_CTRL0);
	writel(0, dsi + DSI_PHY_TST_CTRL0);
	writel(1, dsi + DSI_PHY_TST_CTRL0);
	writel(0x90000000, top + TOP_PLL_CTRL);
	writel(1, dsi + DSI_PWR_UP);
	writel(4, dsi + DSI_PHY_RSTZ);
	writel(f | 0x12000000, top + TOP_PLL_CTRL);
	writel(f | 0x12000004, top + TOP_PLL_CTRL);
	ret = readl_poll_timeout(top + TOP_PLL_CTRL, val, !(val & BIT(2)), 1, 100000);
	if (ret)
		return t8010_lcd_lost(lcd, "PLL control handshake", ret);
	writel(lcd->top_cfg[TOP_PLL_WORD / 4], top + TOP_PLL_WORD);
	udelay(2);
	writel(f | 0x1a000000, top + TOP_PLL_CTRL);
	udelay(1);
	writel(f | 0x12000000, top + TOP_PLL_CTRL);
	udelay(1);
	writel(0xd, dsi + DSI_PHY_RSTZ);
	udelay(5);
	writel(0xf, dsi + DSI_PHY_RSTZ);
	ret = readl_poll_timeout(top + TOP_STATUS, val, val & TOP_PLL_LOCK, 5, 100000);
	if (ret)
		return t8010_lcd_lost(lcd, "PLL lock", ret);
	t8010_restore_core(lcd, 0x80);
	t8010_restore_core(lcd, 0x8c);
	ret = readl_poll_timeout(dsi + DSI_PHY_STATUS, val,
				 (val & DSI_LANES_STOPPED) == DSI_LANES_STOPPED, 5, 100000);
	if (ret)
		return t8010_lcd_lost(lcd, "PHY lane stop state", ret);
	t8010_restore_core(lcd, DSI_INT_MSK0);
	t8010_restore_core(lcd, DSI_INT_MSK1);
	return 0;
}

static void t8010_wait_until(ktime_t deadline)
{
	s64 us = ktime_us_delta(deadline, ktime_get());

	if (us > 0)
		fsleep(us + 1);
}

static int t8010_lcd_prepare(struct drm_panel *panel)
{
	struct t8010_lcd *lcd = container_of(panel, struct t8010_lcd, panel);
	ktime_t reset_at;
	int ret;

	if (lcd->lost)
		return -EIO;
	if (!lcd->stopped)
		return 0;
	if (!lcd->power_on) {
		ret = regulator_enable(lcd->power);
		if (ret)
			return t8010_lcd_lost(lcd, "enable panel supply", ret);
		lcd->power_on = true;
	}
	reset_at = ktime_add_ms(ktime_get(), 10);
	ret = t8010_start_host(lcd);
	if (ret)
		return ret;
	t8010_wait_until(reset_at);
	ret = gpiod_set_value_cansleep(lcd->reset, 0);
	if (ret)
		return t8010_lcd_lost(lcd, "release reset", ret);
	msleep(7);
	ret = t8010_lcd_dcs(lcd, MIPI_DCS_EXIT_SLEEP_MODE);
	if (ret)
		return t8010_lcd_lost(lcd, "exit sleep", ret);
	lcd->display_on_at = ktime_add_ms(ktime_get(), 100);
	return 0;
}

static int t8010_lcd_enable(struct drm_panel *panel)
{
	struct t8010_lcd *lcd = container_of(panel, struct t8010_lcd, panel);
	int ret;

	if (lcd->lost)
		return -EIO;
	if (!lcd->asleep)
		return 0;	/* iBoot left it on */
	if (!lcd->stopped) {
		t8010_lcd_dcs(lcd, MIPI_DCS_EXIT_SLEEP_MODE);
		msleep(100);
		t8010_lcd_dcs(lcd, MIPI_DCS_SET_DISPLAY_ON);
	} else {
		writel(readl(lcd->dsi + DSI_LPCLK_CTRL) | BIT(0), lcd->dsi + DSI_LPCLK_CTRL);
		t8010_wait_until(lcd->display_on_at);
		ret = t8010_lcd_dcs(lcd, MIPI_DCS_SET_DISPLAY_ON);
		if (ret)
			return t8010_lcd_lost(lcd, "display on", ret);
		writel(0, lcd->dsi + DSI_MODE_CFG);
		lcd->stopped = false;
	}
	msleep(84);
	lcd->asleep = false;
	return 0;
}

static const struct drm_panel_funcs t8010_lcd_funcs = {
	.disable = t8010_lcd_disable,
	.unprepare = t8010_lcd_unprepare,
	.prepare = t8010_lcd_prepare,
	.enable = t8010_lcd_enable,
};

static void t8010_put_power(void *data)
{
	struct t8010_lcd *lcd = data;

	if (lcd->power_on)
		regulator_disable(lcd->power);
}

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
	platform_set_drvdata(pdev, lcd);

	/* The DSI host is iBoot's, and shared: map it without claiming it. */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	lcd->dsi = devm_ioremap(dev, res->start, resource_size(res));
	if (!lcd->dsi)
		return -ENOMEM;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (res) {
		lcd->top = devm_ioremap(dev, res->start, resource_size(res));
		if (!lcd->top)
			return -ENOMEM;
	}
	ret = drm_panel_of_backlight(&lcd->panel);
	if (ret)
		return dev_err_probe(dev, ret, "backlight\n");

	lcd->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(lcd->reset))
		return dev_err_probe(dev, PTR_ERR(lcd->reset), "reset GPIO\n");
	if (IS_ENABLED(CONFIG_REGULATOR) && of_property_present(dev->of_node, "power-supply")) {
		lcd->power = devm_regulator_get_optional(dev, "power");
		if (IS_ERR(lcd->power))
			return dev_err_probe(dev, PTR_ERR(lcd->power), "panel supply\n");
		ret = regulator_enable(lcd->power);
		if (ret)
			return dev_err_probe(dev, ret, "adopting panel supply\n");
		lcd->power_on = true;
		ret = devm_add_action_or_reset(dev, t8010_put_power, lcd);
		if (ret)
			return ret;
	}

	t8010_lcd_snapshot(lcd);
	return devm_drm_panel_add(dev, &lcd->panel);
}

/* A CRTC blanked before suspend has already run its DRM callbacks. */
static int t8010_lcd_suspend(struct device *dev)
{
	struct t8010_lcd *lcd = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&lcd->panel.follower_lock);
	if (lcd->asleep && !lcd->lost)
		ret = t8010_lcd_unprepare(&lcd->panel);
	mutex_unlock(&lcd->panel.follower_lock);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(t8010_lcd_pm_ops, t8010_lcd_suspend, NULL);

static void t8010_lcd_shutdown(struct platform_device *pdev)
{
	struct t8010_lcd *lcd = platform_get_drvdata(pdev);

	/* ADBE has parked the pipe. Leave a live video link for warm kexec. */
	if (!lcd->asleep)
		return;
	if (lcd->lost) {
		t8010_stop_host(lcd);
		lcd->lost = false;
	}
	if (!t8010_lcd_prepare(&lcd->panel))
		t8010_lcd_enable(&lcd->panel);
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
		.pm = pm_sleep_ptr(&t8010_lcd_pm_ops),
	},
	.probe = t8010_lcd_probe,
	.shutdown = t8010_lcd_shutdown,
};
module_platform_driver(t8010_lcd_driver);

MODULE_DESCRIPTION("Apple A10 iPhone LCD and DSI host sleep control");
MODULE_LICENSE("Dual MIT/GPL");
