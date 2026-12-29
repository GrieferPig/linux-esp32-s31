// SPDX-License-Identifier: GPL-2.0-only
/*
 * Espressif ESP32-P4 / ESP32-S31 LCD_CAM parallel RGB atomic DRM/KMS driver.
 *
 * Drives a 16-bit RGB565 panel over AXI-GDMA cyclic DMA with standard
 * drm_plane + drm_crtc + drm_encoder + drm_panel (or DT panel-timing fallback)
 * and DRM fbdev emulation (drm_client_setup_with_fourcc).
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/rational.h>
#include <linux/reset.h>
#include <linux/sizes.h>

#include <video/of_display_timing.h>
#include <video/videomode.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_drv.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_of.h>
#include "espressif-drm-common.h"
#include <drm/drm_panel.h>
#include <drm/drm_plane.h>
#include <drm/drm_probe_helper.h>

/* LCD_CAM parallel RGB registers (shared between ESP32-P4 and ESP32-S31). */
#define LCD_CLOCK		0x00
#define LCD_PCLK_DIV		GENMASK(5, 0)
#define LCD_PCLK_NEGATIVE	BIT(8)
#define LCD_USER		0x14
#define LCD_ALWAYS_OUT		BIT(13)
#define LCD_BYTE_MODE		GENMASK(20, 19)
#define LCD_UPDATE		BIT(21)
#define LCD_DOUT		BIT(24)
#define LCD_START		BIT(27)
#define LCD_RESET		BIT(28)
#define LCD_MISC		0x18
#define LCD_RGB_MODE		BIT(3)
#define LCD_WIRE_MODE		GENMASK(5, 4)
#define LCD_NEXT_FRAME		BIT(25)
#define LCD_BLANK_ENABLE	BIT(26)
#define LCD_FIFO_RESET		BIT(27)
#define LCD_RGB_VERTICAL	0x1c
#define LCD_RGB_HORIZONTAL	0x20
#define LCD_RGB_BLANK		0x24
#define LCD_ACTIVE		GENMASK(15, 0)
#define LCD_TOTAL		GENMASK(31, 16)
#define LCD_HBLANK		GENMASK(15, 0)
#define LCD_VBLANK		GENMASK(31, 16)
#define LCD_RGB_CTRL		0x28
#define LCD_VSYNC_WIDTH		GENMASK(9, 0)
#define LCD_VSYNC_IDLE_HIGH	BIT(10)
#define LCD_DE_IDLE_HIGH	BIT(11)
#define LCD_HSYNC_IN_PORCH	BIT(12)
#define LCD_HSYNC_WIDTH		GENMASK(22, 16)
#define LCD_HSYNC_IDLE_HIGH	BIT(23)
#define LCD_TRANS_BUFF_CFG	0x3c
#define LCD_TRANS_BUFFER_EN	BIT(0)
#define LCD_INT_ENA		0x64
#define LCD_INT_STATUS		0x6c
#define LCD_INT_CLR		0x70
#define LCD_VSYNC		BIT(0)

/* ESP32-S31 TRM ch.24 LCD_CAM — HP_SYS_CLKRST_LCDCAM_*CTRL0. */
#define LCDCAM_CTRL		0x00
#define LCDCAM_APB_CLK_EN	BIT(0)
#define LCDCAM_APB_RST		BIT(1)
#define LCDCAM_SYS_CLK_EN	BIT(2)
#define LCDCAM_RST		BIT(3)
#define LCD_CLK_CTRL		0x04
#define LCDCAM_CLK_CTRL		0x08
#define LCD_CLK_SRC		GENMASK(1, 0)
#define LCD_CLK_EN		BIT(2)
#define LCD_CLK_DIV		GENMASK(10, 3)
#define LCD_CLK_NUM		GENMASK(18, 11)
#define LCD_CLK_DEN		GENMASK(26, 19)
#define LCD_PLL_F160		1
#define LCDCAM_PLL_F120		1

#define LCD_PIXEL_DIV		2
#define LCD_RGB_USER		(LCD_ALWAYS_OUT | FIELD_PREP(LCD_BYTE_MODE, 1) | LCD_DOUT)

struct espressif_rgb_cfg {
	bool has_clkrst;
	bool has_trans_buff_cfg;
	bool require_bus_width_16;
	const char *lcd_clk_name;
};

struct espressif_rgb_drm {
	struct drm_device drm;
	struct drm_plane primary;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
	struct drm_bridge *panel_bridge;
	struct drm_display_mode fixed_mode;
	bool has_fixed_mode;

	const struct espressif_rgb_cfg *cfg;
	void __iomem *base;
	void __iomem *clkrst;
	struct clk *lcd_clk;
	struct reset_control *reset;
	struct gpio_desc *enable;
	struct dma_chan *tx;
	struct completion first_vsync;
	int irq;
	bool running;
};

static inline struct espressif_rgb_drm *to_espressif_rgb(struct drm_device *drm)
{
	return container_of(drm, struct espressif_rgb_drm, drm);
}

static irqreturn_t espressif_rgb_irq(int irq, void *data)
{
	struct espressif_rgb_drm *rgb = data;

	if (!(readl(rgb->base + LCD_INT_STATUS) & LCD_VSYNC))
		return IRQ_NONE;
	writel(LCD_VSYNC, rgb->base + LCD_INT_CLR);
	complete(&rgb->first_vsync);
	return IRQ_HANDLED;
}

static int espressif_rgb_set_clocks(struct espressif_rgb_drm *rgb,
				    const struct drm_display_mode *mode)
{
	const u32 gates = LCDCAM_APB_CLK_EN | LCDCAM_SYS_CLK_EN;
	unsigned long rate, pclk, target, div, num, den;

	if (!rgb->cfg->has_clkrst)
		return 0;

	rate = clk_get_rate(rgb->lcd_clk);
	pclk = (unsigned long)mode->clock * 1000;
	if (check_mul_overflow(pclk, (unsigned long)LCD_PIXEL_DIV, &target) ||
	    !target || target > rate)
		return -EINVAL;

	div = rate / target;
	rational_best_approximation(rate % target, target,
				    FIELD_MAX(LCD_CLK_NUM),
				    FIELD_MAX(LCD_CLK_DEN), &num, &den);
	if (num == den) {
		div++;
		num = 0;
		den = 1;
	}
	if (!FIELD_FIT(LCD_CLK_DIV, div - 1))
		return -ERANGE;

	writel(LCD_CLK_EN | FIELD_PREP(LCD_CLK_SRC, LCDCAM_PLL_F120) |
	       FIELD_PREP(LCD_CLK_DIV, 1), rgb->clkrst + LCDCAM_CLK_CTRL);
	writel(LCD_CLK_EN | FIELD_PREP(LCD_CLK_SRC, LCD_PLL_F160) |
	       FIELD_PREP(LCD_CLK_DIV, div - 1) |
	       FIELD_PREP(LCD_CLK_NUM, num) |
	       FIELD_PREP(LCD_CLK_DEN, den), rgb->clkrst + LCD_CLK_CTRL);
	writel(gates | LCDCAM_APB_RST, rgb->clkrst + LCDCAM_CTRL);
	writel(gates, rgb->clkrst + LCDCAM_CTRL);
	writel(gates | LCDCAM_RST, rgb->clkrst + LCDCAM_CTRL);
	writel(gates, rgb->clkrst + LCDCAM_CTRL);

	writel(FIELD_PREP(LCD_PCLK_DIV, LCD_PIXEL_DIV - 1),
	       rgb->base + LCD_CLOCK);
	return 0;
}

static int espressif_rgb_program_mode(struct espressif_rgb_drm *rgb,
				      const struct drm_display_mode *mode)
{
	u32 hsa = mode->hsync_end - mode->hsync_start;
	u32 hbp = mode->htotal - mode->hsync_end;
	u32 vsa = mode->vsync_end - mode->vsync_start;
	u32 vbp = mode->vtotal - mode->vsync_end;
	u32 hblank = hsa + hbp;
	u32 vblank = vsa + vbp;
	u32 sync = LCD_HSYNC_IN_PORCH;

	if (!mode->hdisplay || !mode->vdisplay || !hsa || !vsa ||
	    mode->htotal > FIELD_MAX(LCD_TOTAL) + 1 ||
	    mode->vtotal > FIELD_MAX(LCD_TOTAL) + 1 ||
	    hsa > FIELD_MAX(LCD_HSYNC_WIDTH) + 1 ||
	    vsa > FIELD_MAX(LCD_VSYNC_WIDTH) + 1)
		return -EINVAL;

	if (!(mode->flags & DRM_MODE_FLAG_PHSYNC))
		sync |= LCD_HSYNC_IDLE_HIGH;
	if (!(mode->flags & DRM_MODE_FLAG_PVSYNC))
		sync |= LCD_VSYNC_IDLE_HIGH;

	writel(LCD_RESET, rgb->base + LCD_USER);
	writel(LCD_FIFO_RESET, rgb->base + LCD_MISC);
	writel(FIELD_PREP(LCD_ACTIVE, mode->hdisplay - 1) |
	       FIELD_PREP(LCD_TOTAL, mode->htotal - 1),
	       rgb->base + LCD_RGB_HORIZONTAL);
	writel(FIELD_PREP(LCD_ACTIVE, mode->vdisplay - 1) |
	       FIELD_PREP(LCD_TOTAL, mode->vtotal - 1),
	       rgb->base + LCD_RGB_VERTICAL);
	writel(FIELD_PREP(LCD_HBLANK, hblank - 1) |
	       FIELD_PREP(LCD_VBLANK, vblank - 1),
	       rgb->base + LCD_RGB_BLANK);
	writel(sync | FIELD_PREP(LCD_HSYNC_WIDTH, hsa - 1) |
	       FIELD_PREP(LCD_VSYNC_WIDTH, vsa - 1),
	       rgb->base + LCD_RGB_CTRL);
	writel(LCD_RGB_MODE | FIELD_PREP(LCD_WIRE_MODE, 1) |
	       LCD_NEXT_FRAME | LCD_BLANK_ENABLE,
	       rgb->base + LCD_MISC);
	if (rgb->cfg->has_trans_buff_cfg)
		writel(LCD_TRANS_BUFFER_EN, rgb->base + LCD_TRANS_BUFF_CFG);
	writel(LCD_RGB_USER | LCD_UPDATE, rgb->base + LCD_USER);
	return 0;
}

static void espressif_rgb_stop_hw(struct espressif_rgb_drm *rgb)
{
	if (!rgb->running)
		return;
	gpiod_set_value_cansleep(rgb->enable, 0);
	writel(readl(rgb->base + LCD_INT_ENA) & ~LCD_VSYNC,
	       rgb->base + LCD_INT_ENA);
	writel(LCD_RGB_USER | LCD_UPDATE, rgb->base + LCD_USER);
	dmaengine_terminate_sync(rgb->tx);
	if (rgb->cfg->has_clkrst) {
		writel(0, rgb->clkrst + LCDCAM_CTRL);
		writel(0, rgb->clkrst + LCD_CLK_CTRL);
		writel(0, rgb->clkrst + LCDCAM_CLK_CTRL);
	}
	rgb->running = false;
}

static int espressif_rgb_start_dma(struct espressif_rgb_drm *rgb,
				   dma_addr_t dma_addr, size_t size)
{
	struct dma_async_tx_descriptor *desc;
	dma_cookie_t cookie;

	desc = dmaengine_prep_dma_cyclic(rgb->tx, dma_addr, size, size,
					 DMA_MEM_TO_DEV, DMA_CTRL_ACK);
	if (!desc)
		return -EIO;
	cookie = dmaengine_submit(desc);
	if (dma_submit_error(cookie))
		return cookie;

	reinit_completion(&rgb->first_vsync);
	writel(LCD_VSYNC, rgb->base + LCD_INT_CLR);
	writel(readl(rgb->base + LCD_INT_ENA) | LCD_VSYNC,
	       rgb->base + LCD_INT_ENA);
	dma_async_issue_pending(rgb->tx);
	writel(LCD_RGB_USER | LCD_UPDATE | LCD_START, rgb->base + LCD_USER);
	if (!wait_for_completion_timeout(&rgb->first_vsync,
					 msecs_to_jiffies(1000)))
		return -ETIMEDOUT;
	gpiod_set_value_cansleep(rgb->enable, 1);
	rgb->running = true;
	return 0;
}

static int espressif_rgb_plane_check(struct drm_plane *plane,
				     struct drm_atomic_state *state)
{
	struct drm_plane_state *new_plane =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;

	if (!new_plane->crtc)
		return 0;
	crtc_state = drm_atomic_get_crtc_state(state, new_plane->crtc);
	if (IS_ERR(crtc_state))
		return PTR_ERR(crtc_state);
	return drm_atomic_helper_check_plane_state(new_plane, crtc_state,
						   DRM_PLANE_NO_SCALING,
						   DRM_PLANE_NO_SCALING,
						   false, true);
}

static void espressif_rgb_plane_update(struct drm_plane *plane,
				       struct drm_atomic_state *state)
{
	struct espressif_rgb_drm *rgb = to_espressif_rgb(plane->dev);
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	struct drm_plane_state *new = plane->state;

	if (!rgb->running || !new->fb || old->fb == new->fb)
		return;

	{
		struct drm_gem_dma_object *dma = drm_fb_dma_get_gem_obj(new->fb, 0);
		size_t size = new->fb->pitches[0] * new->fb->height;

		dmaengine_terminate_sync(rgb->tx);
		espressif_rgb_start_dma(rgb, dma->dma_addr, size);
	}
}

static const struct drm_plane_helper_funcs espressif_rgb_plane_helpers = {
	.atomic_check = espressif_rgb_plane_check,
	.atomic_update = espressif_rgb_plane_update,
};

static const struct drm_plane_funcs espressif_rgb_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static void espressif_rgb_crtc_enable(struct drm_crtc *crtc,
				      struct drm_atomic_state *state)
{
	struct espressif_rgb_drm *rgb = to_espressif_rgb(crtc->dev);
	struct drm_plane_state *ps = rgb->primary.state;
	struct drm_gem_dma_object *dma;
	size_t size;
	int ret;

	if (!ps || !ps->fb)
		return;

	ret = espressif_rgb_set_clocks(rgb, &crtc->state->adjusted_mode);
	if (!ret)
		ret = espressif_rgb_program_mode(rgb, &crtc->state->adjusted_mode);
	if (ret) {
		drm_err(&rgb->drm, "RGB mode setup failed: %d\n", ret);
		return;
	}

	dma = drm_fb_dma_get_gem_obj(ps->fb, 0);
	size = ps->fb->pitches[0] * ps->fb->height;
	ret = espressif_rgb_start_dma(rgb, dma->dma_addr, size);
	if (ret)
		drm_err(&rgb->drm, "RGB DMA start failed: %d\n", ret);
}

static void espressif_rgb_crtc_disable(struct drm_crtc *crtc,
				       struct drm_atomic_state *state)
{
	espressif_rgb_stop_hw(to_espressif_rgb(crtc->dev));
}

static const struct drm_crtc_helper_funcs espressif_rgb_crtc_helpers = {
	.atomic_enable = espressif_rgb_crtc_enable,
	.atomic_disable = espressif_rgb_crtc_disable,
};

static const struct drm_crtc_funcs espressif_rgb_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
};

static const struct drm_encoder_funcs espressif_rgb_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static int espressif_rgb_conn_get_modes(struct drm_connector *conn)
{
	struct espressif_rgb_drm *rgb = to_espressif_rgb(conn->dev);
	struct drm_display_mode *mode;

	if (!rgb->has_fixed_mode)
		return 0;
	mode = drm_mode_duplicate(conn->dev, &rgb->fixed_mode);
	if (!mode)
		return 0;
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_probed_add(conn, mode);
	return 1;
}

static const struct drm_connector_helper_funcs espressif_rgb_conn_helpers = {
	.get_modes = espressif_rgb_conn_get_modes,
};

static const struct drm_connector_funcs espressif_rgb_conn_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_mode_config_funcs espressif_rgb_mode_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

DEFINE_DRM_GEM_DMA_FOPS(espressif_rgb_fops);

static const struct drm_driver espressif_rgb_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.name = "espressif-rgb",
	.desc = "Espressif LCD_CAM parallel RGB DRM",
	.major = 1,
	.fops = &espressif_rgb_fops,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
};

static const struct espressif_rgb_cfg esp32s31_rgb_cfg = {
	.has_clkrst = true,
	.has_trans_buff_cfg = true,
	.require_bus_width_16 = true,
	.lcd_clk_name = "lcd",
};

static const struct espressif_rgb_cfg esp32p4_rgb_cfg = {
	.has_clkrst = false,
	.has_trans_buff_cfg = false,
	.require_bus_width_16 = false,
	.lcd_clk_name = "lcd",
};

static int espressif_rgb_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	static const u32 formats[] = { DRM_FORMAT_RGB565 };
	struct dma_slave_config dma_cfg = {
		.direction = DMA_MEM_TO_DEV,
		.dst_addr_width = DMA_SLAVE_BUSWIDTH_2_BYTES,
	};
	const struct espressif_rgb_cfg *cfg;
	struct drm_panel *panel = NULL;
	struct drm_bridge *bridge = NULL;
	struct espressif_rgb_drm *rgb;
	struct drm_device *drm;
	struct clk *core_clk;
	u32 bus_width = 16;
	int ret;

	cfg = device_get_match_data(dev) ?: &esp32s31_rgb_cfg;
	ret = device_property_read_u32(dev, "bus-width", &bus_width);
	if (cfg->require_bus_width_16 && (ret || bus_width != 16))
		return dev_err_probe(dev, -EINVAL, "expected a 16-bit RGB bus\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	rgb = devm_drm_dev_alloc(dev, &espressif_rgb_driver,
				 struct espressif_rgb_drm, drm);
	if (IS_ERR(rgb))
		return PTR_ERR(rgb);
	rgb->cfg = cfg;
	drm = &rgb->drm;
	init_completion(&rgb->first_vsync);

	if (cfg->has_clkrst) {
		rgb->base = devm_platform_ioremap_resource_byname(pdev, "lcdcam");
		if (IS_ERR(rgb->base))
			return PTR_ERR(rgb->base);
		rgb->clkrst = devm_platform_ioremap_resource_byname(pdev, "clkrst");
		if (IS_ERR(rgb->clkrst))
			return PTR_ERR(rgb->clkrst);

		core_clk = devm_clk_get_enabled(dev, "core");
		if (IS_ERR(core_clk))
			return PTR_ERR(core_clk);
	} else {
		rgb->base = devm_platform_ioremap_resource(pdev, 0);
		if (IS_ERR(rgb->base))
			return PTR_ERR(rgb->base);
		rgb->reset = devm_reset_control_get_optional_shared(dev, NULL);
		if (IS_ERR(rgb->reset))
			return PTR_ERR(rgb->reset);
		if (rgb->reset) {
			ret = reset_control_deassert(rgb->reset);
			if (ret)
				return ret;
		}
	}

	rgb->lcd_clk = devm_clk_get_enabled(dev, cfg->lcd_clk_name);
	if (IS_ERR(rgb->lcd_clk))
		return PTR_ERR(rgb->lcd_clk);

	rgb->enable = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(rgb->enable))
		return PTR_ERR(rgb->enable);

	rgb->irq = platform_get_irq(pdev, 0);
	if (rgb->irq < 0)
		return rgb->irq;

	rgb->tx = dma_request_chan(dev, "tx");
	if (IS_ERR(rgb->tx))
		return PTR_ERR(rgb->tx);
	ret = dmaengine_slave_config(rgb->tx, &dma_cfg);
	if (ret)
		goto err_dma;

	ret = devm_request_irq(dev, rgb->irq, espressif_rgb_irq, IRQF_SHARED,
			       "espressif-rgb-vsync", rgb);
	if (ret)
		goto err_dma;

	const struct espressif_drm_pipeline_cfg pipe_cfg = {
		.min_width = 64, .max_width = 1024,
		.min_height = 64, .max_height = 1024,
		.mode_funcs = &espressif_rgb_mode_funcs,
		.formats = formats, .num_formats = ARRAY_SIZE(formats),
		.plane_funcs = &espressif_rgb_plane_funcs,
		.plane_helpers = &espressif_rgb_plane_helpers,
		.crtc_funcs = &espressif_rgb_crtc_funcs,
		.crtc_helpers = &espressif_rgb_crtc_helpers,
		.encoder_funcs = &espressif_rgb_encoder_funcs,
		.encoder_type = DRM_MODE_ENCODER_DPI,
	};

	ret = espressif_drm_init_pipeline(drm, &rgb->primary, &rgb->crtc,
					  &rgb->encoder, &pipe_cfg);
	if (ret)
		goto err_dma;

	ret = drm_of_find_panel_or_bridge(dev->of_node, 0, 0, &panel, &bridge);
	if (!ret) {
		if (panel)
			bridge = devm_drm_panel_bridge_add_typed(dev, panel,
								 DRM_MODE_CONNECTOR_DPI);
		if (IS_ERR(bridge)) {
			ret = PTR_ERR(bridge);
			goto err_dma;
		}
		rgb->panel_bridge = bridge;
		ret = drm_bridge_attach(&rgb->encoder, bridge, NULL, 0);
		if (ret)
			goto err_dma;
	} else if (ret == -EPROBE_DEFER) {
		goto err_dma;
	} else {
		struct display_timing dt;
		struct videomode vm;

		ret = of_get_display_timing(dev->of_node, "panel-timing", &dt);
		if (ret)
			goto err_dma;
		videomode_from_timing(&dt, &vm);
		drm_display_mode_from_videomode(&vm, &rgb->fixed_mode);
		drm_mode_set_name(&rgb->fixed_mode);
		rgb->has_fixed_mode = true;

		drm_connector_helper_add(&rgb->connector, &espressif_rgb_conn_helpers);
		ret = drm_connector_init(drm, &rgb->connector,
					 &espressif_rgb_conn_funcs,
					 DRM_MODE_CONNECTOR_DPI);
		if (ret)
			goto err_dma;
		drm_connector_attach_encoder(&rgb->connector, &rgb->encoder);
	}

	platform_set_drvdata(pdev, rgb);

	ret = espressif_drm_register_rgb565(drm);
	if (ret)
		goto err_dma;
	return 0;

err_dma:
	dma_release_channel(rgb->tx);
	return ret;
}

static void espressif_rgb_remove(struct platform_device *pdev)
{
	struct espressif_rgb_drm *rgb = platform_get_drvdata(pdev);

	drm_dev_unplug(&rgb->drm);
	drm_atomic_helper_shutdown(&rgb->drm);
	dma_release_channel(rgb->tx);
}

static const struct of_device_id espressif_rgb_match[] = {
	{ .compatible = "espressif,esp32s31-lcd-rgb", .data = &esp32s31_rgb_cfg },
	{ .compatible = "espressif,esp32p4-lcd-rgb", .data = &esp32p4_rgb_cfg },
	{ }
};
MODULE_DEVICE_TABLE(of, espressif_rgb_match);

static struct platform_driver espressif_rgb_platform_driver = {
	.probe = espressif_rgb_probe,
	.remove = espressif_rgb_remove,
	.driver = {
		.name = "espressif-rgb-drm",
		.of_match_table = espressif_rgb_match,
	},
};
module_platform_driver(espressif_rgb_platform_driver);

MODULE_DESCRIPTION("Espressif ESP32-P4 / ESP32-S31 LCD_CAM parallel RGB DRM/KMS driver");
MODULE_LICENSE("GPL");
