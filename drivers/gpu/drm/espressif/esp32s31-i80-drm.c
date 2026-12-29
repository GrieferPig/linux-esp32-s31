// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESP32-S31 LCD_CAM 8-bit Intel 8080 MIPI-DBI DRM/KMS driver.
 *
 * Uses drm_mipi_dbi helpers for DCS command framing and partial dirty-rect
 * (CASET/PASET/RAMWR) damage updates over AXI-GDMA. Resistive touchscreen
 * polling is split out to drivers/input/touchscreen/esp32s31-lcd-touch.c.
 */

#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <video/mipi_display.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_format_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_mipi_dbi.h>
#include <drm/drm_plane.h>
#include <drm/drm_probe_helper.h>
#include "espressif-drm-common.h"

#define S31_LCD_WIDTH			320
#define S31_LCD_HEIGHT			240
#define S31_LCD_FRAME_BYTES		(S31_LCD_WIDTH * S31_LCD_HEIGHT * sizeof(u16))
#define S31_LCD_MAX_WR_HZ		15000000

/* ESP32-S31 TRM ch.24 LCD_CAM — LCD_CLOCK, LCD_USER, LCD_MISC, LC_DMA_INT. */
#define S31_LCD_CLOCK			0x00
#define S31_LCD_CLKCNT_N		GENMASK(5, 0)
#define S31_LCD_PCLK_IDLE_HIGH		BIT(7)
#define S31_LCD_USER			0x14
#define S31_LCD_ALWAYS_OUT_EN		BIT(13)
#define S31_LCD_UPDATE_REG		BIT(21)
#define S31_LCD_DOUT_SWIZZLE		BIT(17)
#define S31_LCD_DOUT			BIT(24)
#define S31_LCD_CMD			BIT(26)
#define S31_LCD_START			BIT(27)
#define S31_LCD_RESET			BIT(28)
#define S31_LCD_MISC			0x18
#define S31_LCD_BK_EN			BIT(26)
#define S31_LCD_AFIFO_RESET		BIT(27)
#define S31_LCD_CD_DATA_SET		BIT(28)
#define S31_LCD_FIRST_CMD_VAL		0x2c
#define S31_LCD_INT_ENA			0x64
#define S31_LCD_INT_RAW			0x68
#define S31_LCD_INT_ST			0x6c
#define S31_LCD_INT_CLR			0x70
#define S31_LCD_TRANS_DONE		BIT(1)

#define S31_DONE_DMA			BIT(0)
#define S31_DONE_LCD			BIT(1)
#define S31_DONE_ALL			(S31_DONE_DMA | S31_DONE_LCD)

/* ESP32-S31 TRM ch.24 LCD_CAM — HP_SYS_CLKRST_LCDCAM_{,LCD_,LCDCAM_}CTRL0. */
#define S31_LCDCAM_CTRL			0x00
#define S31_LCDCAM_APB_CLK_EN		BIT(0)
#define S31_LCDCAM_APB_RST_EN		BIT(1)
#define S31_LCDCAM_SYS_CLK_EN		BIT(2)
#define S31_LCDCAM_RST_EN		BIT(3)
#define S31_LCD_CLK_CTRL		0x04
#define S31_LCDCAM_CLK_CTRL		0x08
#define S31_CLK_SRC_SEL			GENMASK(1, 0)
#define S31_CLK_EN			BIT(2)
#define S31_CLK_DIV_NUM			GENMASK(10, 3)
#define S31_LCD_CLK_NUMERATOR		GENMASK(18, 11)
#define S31_LCD_CLK_DENOMINATOR		GENMASK(26, 19)
#define S31_LCD_CLK_PLL_F160M		1
#define S31_LCDCAM_CLK_PLL_F120M		1
#define S31_CLK_DIV_TWO			1

struct s31_i80_drm {
	struct drm_device drm;
	struct drm_plane primary;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
	struct mipi_dbi dbi;

	struct device *dev;
	void __iomem *base;
	void __iomem *clkctrl;
	struct gpio_desc *reset;
	struct dma_chan *tx;
	struct device *dma_dev;
	struct completion tx_done;
	atomic_t tx_events;
	enum dmaengine_tx_result tx_result;
	int irq;
	u32 wr_hz;
	unsigned long lcd_rate;

	struct mutex lock;
	void *tx_buf;
	dma_addr_t tx_dma;
	atomic_long_t frames_completed;
	bool clocks_on;
};

static const struct drm_display_mode s31_i80_mode = {
	DRM_SIMPLE_MODE(S31_LCD_WIDTH, S31_LCD_HEIGHT, 65, 49),
};

static inline struct s31_i80_drm *to_s31_i80(struct drm_device *drm)
{
	return container_of(drm, struct s31_i80_drm, drm);
}

static void s31_i80_complete(struct s31_i80_drm *lcd, int events)
{
	int old = atomic_fetch_or(events, &lcd->tx_events);

	if (old != S31_DONE_ALL && (old | events) == S31_DONE_ALL)
		complete(&lcd->tx_done);
}

static irqreturn_t s31_i80_irq(int irq, void *data)
{
	struct s31_i80_drm *lcd = data;

	if (!(readl(lcd->base + S31_LCD_INT_ST) & S31_LCD_TRANS_DONE))
		return IRQ_NONE;
	writel(S31_LCD_TRANS_DONE, lcd->base + S31_LCD_INT_CLR);
	s31_i80_complete(lcd, S31_DONE_LCD);
	return IRQ_HANDLED;
}

static void s31_i80_dma_done(void *data, const struct dmaengine_result *result)
{
	struct s31_i80_drm *lcd = data;

	lcd->tx_result = result->result;
	s31_i80_complete(lcd, lcd->irq && result->result == DMA_TRANS_NOERROR ?
			 S31_DONE_DMA : S31_DONE_ALL);
}

static void s31_i80_stop_clocks(struct s31_i80_drm *lcd)
{
	writel(0, lcd->clkctrl + S31_LCD_CLK_CTRL);
	writel(0, lcd->clkctrl + S31_LCDCAM_CTRL);
	writel(0, lcd->clkctrl + S31_LCDCAM_CLK_CTRL);
	lcd->clocks_on = false;
}

static int s31_i80_start_clocks(struct s31_i80_drm *lcd)
{
	const u32 gates = S31_LCDCAM_APB_CLK_EN | S31_LCDCAM_SYS_CLK_EN;
	const u32 ctrl = FIELD_PREP(S31_CLK_DIV_NUM, S31_CLK_DIV_TWO) | S31_CLK_EN;
	unsigned int div;

	if (!lcd->lcd_rate || !lcd->wr_hz || lcd->wr_hz > S31_LCD_MAX_WR_HZ)
		return -EINVAL;
	div = DIV_ROUND_UP(lcd->lcd_rate / 2, lcd->wr_hz);
	if (div < 2 || div > FIELD_MAX(S31_LCD_CLKCNT_N) + 1)
		return -EINVAL;

	writel(ctrl | FIELD_PREP(S31_CLK_SRC_SEL, S31_LCDCAM_CLK_PLL_F120M),
	       lcd->clkctrl + S31_LCDCAM_CLK_CTRL);
	writel(ctrl | FIELD_PREP(S31_CLK_SRC_SEL, S31_LCD_CLK_PLL_F160M),
	       lcd->clkctrl + S31_LCD_CLK_CTRL);
	writel(gates | S31_LCDCAM_APB_RST_EN, lcd->clkctrl + S31_LCDCAM_CTRL);
	writel(gates, lcd->clkctrl + S31_LCDCAM_CTRL);
	writel(gates | S31_LCDCAM_RST_EN, lcd->clkctrl + S31_LCDCAM_CTRL);
	writel(gates, lcd->clkctrl + S31_LCDCAM_CTRL);
	writel(S31_LCD_PCLK_IDLE_HIGH | FIELD_PREP(S31_LCD_CLKCNT_N, div - 1),
	       lcd->base + S31_LCD_CLOCK);
	lcd->clocks_on = true;
	return 0;
}

static int s31_i80_set_fast_wr_clock(struct s31_i80_drm *lcd)
{
	const u32 group = FIELD_PREP(S31_CLK_SRC_SEL, S31_LCD_CLK_PLL_F160M) |
			  S31_CLK_EN | FIELD_PREP(S31_CLK_DIV_NUM, S31_CLK_DIV_TWO) |
			  FIELD_PREP(S31_LCD_CLK_NUMERATOR, 2) |
			  FIELD_PREP(S31_LCD_CLK_DENOMINATOR, 3);
	const u32 pixel = S31_LCD_PCLK_IDLE_HIGH | FIELD_PREP(S31_LCD_CLKCNT_N, 3);

	writel(group, lcd->clkctrl + S31_LCD_CLK_CTRL);
	writel(pixel, lcd->base + S31_LCD_CLOCK);
	if (readl(lcd->clkctrl + S31_LCD_CLK_CTRL) != group ||
	    readl(lcd->base + S31_LCD_CLOCK) != pixel)
		return -EIO;
	return 0;
}

static int s31_i80_send_cmd(struct s31_i80_drm *lcd, u8 cmd,
			    const void *data, size_t len)
{
	const u32 misc = S31_LCD_BK_EN | S31_LCD_CD_DATA_SET;
	u32 user = S31_LCD_CMD | S31_LCD_ALWAYS_OUT_EN;
	struct dma_async_tx_descriptor *desc;
	dma_cookie_t cookie;
	size_t tx_len = len ?: sizeof(u32);
	u32 raw;
	int ret;

	if (len)
		user |= S31_LCD_DOUT;
	if (cmd == MIPI_DCS_WRITE_MEMORY_START)
		user |= S31_LCD_DOUT_SWIZZLE;

	if (len)
		memcpy(lcd->tx_buf, data, len);
	else
		memset(lcd->tx_buf, 0, sizeof(u32));

	dma_sync_single_range_for_device(lcd->dma_dev, lcd->tx_dma, 0,
					 tx_len, DMA_TO_DEVICE);

	desc = dmaengine_prep_slave_single(lcd->tx, lcd->tx_dma, tx_len,
					   DMA_MEM_TO_DEV,
					   DMA_PREP_INTERRUPT | DMA_CTRL_ACK);
	if (!desc)
		return -EIO;

	reinit_completion(&lcd->tx_done);
	atomic_set(&lcd->tx_events, 0);
	desc->callback_result = s31_i80_dma_done;
	desc->callback_param = lcd;
	cookie = dmaengine_submit(desc);
	ret = dma_submit_error(cookie);
	if (ret)
		return ret;

	writel(S31_LCD_TRANS_DONE, lcd->base + S31_LCD_INT_CLR);
	writel(cmd, lcd->base + S31_LCD_FIRST_CMD_VAL);
	writel(user | S31_LCD_RESET, lcd->base + S31_LCD_USER);
	writel(misc | S31_LCD_AFIFO_RESET, lcd->base + S31_LCD_MISC);
	dma_wmb();
	dma_async_issue_pending(lcd->tx);
	writel(user | S31_LCD_UPDATE_REG, lcd->base + S31_LCD_USER);
	writel(user | S31_LCD_START, lcd->base + S31_LCD_USER);

	if (!wait_for_completion_timeout(&lcd->tx_done, msecs_to_jiffies(50)))
		ret = -ETIMEDOUT;
	else if (lcd->tx_result != DMA_TRANS_NOERROR)
		ret = -EIO;
	else if (!lcd->irq)
		ret = readl_poll_timeout(lcd->base + S31_LCD_INT_RAW, raw,
					 raw & S31_LCD_TRANS_DONE, 10, 20000);
	if (ret) {
		writel(0, lcd->base + S31_LCD_INT_ENA);
		writel(user | S31_LCD_RESET, lcd->base + S31_LCD_USER);
		writel(user | S31_LCD_UPDATE_REG, lcd->base + S31_LCD_USER);
		dmaengine_terminate_sync(lcd->tx);
		writel(S31_LCD_TRANS_DONE, lcd->base + S31_LCD_INT_CLR);
		if (lcd->irq) {
			synchronize_irq(lcd->irq);
			writel(S31_LCD_TRANS_DONE, lcd->base + S31_LCD_INT_ENA);
		}
	}
	return ret;
}

static int s31_dbi_command(struct mipi_dbi *dbi, u8 *cmd, u8 *par, size_t num)
{
	struct s31_i80_drm *lcd = container_of(dbi, struct s31_i80_drm, dbi);

	return s31_i80_send_cmd(lcd, *cmd, par, num);
}

static void s31_i80_panel_init(struct s31_i80_drm *lcd)
{
	const u8 madctl = BIT(5) | BIT(3); /* landscape MV | BGR */

	gpiod_set_value_cansleep(lcd->reset, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(lcd->reset, 0);
	fsleep(10000);

	mipi_dbi_command(&lcd->dbi, MIPI_DCS_EXIT_SLEEP_MODE);
	msleep(120);
	mipi_dbi_command(&lcd->dbi, MIPI_DCS_SET_ADDRESS_MODE, madctl);
	mipi_dbi_command(&lcd->dbi, MIPI_DCS_SET_PIXEL_FORMAT,
			 MIPI_DCS_PIXEL_FMT_16BIT);
	mipi_dbi_command(&lcd->dbi, MIPI_DCS_SET_DISPLAY_ON);
}

static void s31_i80_push_rect(struct s31_i80_drm *lcd,
			      struct drm_framebuffer *fb,
			      struct drm_rect *rect)
{
	struct drm_gem_dma_object *dma = drm_fb_dma_get_gem_obj(fb, 0);
	u32 w = drm_rect_width(rect);
	u32 h = drm_rect_height(rect);
	u32 y;
	u8 *dst = lcd->tx_buf;
	const u8 *src = dma->vaddr;
	size_t row_bytes = w * sizeof(u16);
	size_t total = row_bytes * h;

	if (!src || !total || total > S31_LCD_FRAME_BYTES)
		return;

	mutex_lock(&lcd->lock);
	mipi_dbi_command(&lcd->dbi, MIPI_DCS_SET_COLUMN_ADDRESS,
			 (rect->x1 >> 8) & 0xff, rect->x1 & 0xff,
			 ((rect->x2 - 1) >> 8) & 0xff, (rect->x2 - 1) & 0xff);
	mipi_dbi_command(&lcd->dbi, MIPI_DCS_SET_PAGE_ADDRESS,
			 (rect->y1 >> 8) & 0xff, rect->y1 & 0xff,
			 ((rect->y2 - 1) >> 8) & 0xff, (rect->y2 - 1) & 0xff);

	for (y = 0; y < h; y++)
		memcpy(dst + y * row_bytes,
		       src + (rect->y1 + y) * fb->pitches[0] + rect->x1 * sizeof(u16),
		       row_bytes);

	if (!s31_i80_send_cmd(lcd, MIPI_DCS_WRITE_MEMORY_START, dst, total))
		atomic_long_inc(&lcd->frames_completed);
	mutex_unlock(&lcd->lock);
}

static int s31_i80_plane_check(struct drm_plane *plane,
			       struct drm_atomic_state *state)
{
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *cs;

	if (!ps->crtc)
		return 0;
	cs = drm_atomic_get_crtc_state(state, ps->crtc);
	if (IS_ERR(cs))
		return PTR_ERR(cs);
	return drm_atomic_helper_check_plane_state(ps, cs,
						   DRM_PLANE_NO_SCALING,
						   DRM_PLANE_NO_SCALING,
						   false, true);
}

static void s31_i80_plane_update(struct drm_plane *plane,
				 struct drm_atomic_state *state)
{
	struct s31_i80_drm *lcd = to_s31_i80(plane->dev);
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	struct drm_plane_state *new = plane->state;
	struct drm_rect rect;

	if (!new->fb)
		return;
	if (!drm_atomic_helper_damage_merged(old, new, &rect))
		return;
	s31_i80_push_rect(lcd, new->fb, &rect);
}

static const struct drm_plane_helper_funcs s31_i80_plane_helpers = {
	.atomic_check = s31_i80_plane_check,
	.atomic_update = s31_i80_plane_update,
};

static const struct drm_plane_funcs s31_i80_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static void s31_i80_crtc_enable(struct drm_crtc *crtc,
				struct drm_atomic_state *state)
{
	struct s31_i80_drm *lcd = to_s31_i80(crtc->dev);

	mutex_lock(&lcd->lock);
	if (!lcd->clocks_on && !s31_i80_start_clocks(lcd)) {
		s31_i80_panel_init(lcd);
		if (lcd->wr_hz == S31_LCD_MAX_WR_HZ)
			s31_i80_set_fast_wr_clock(lcd);
	}
	mutex_unlock(&lcd->lock);
}

static void s31_i80_crtc_disable(struct drm_crtc *crtc,
				 struct drm_atomic_state *state)
{
	struct s31_i80_drm *lcd = to_s31_i80(crtc->dev);

	mutex_lock(&lcd->lock);
	if (lcd->clocks_on) {
		mipi_dbi_command(&lcd->dbi, MIPI_DCS_SET_DISPLAY_OFF);
		s31_i80_stop_clocks(lcd);
	}
	mutex_unlock(&lcd->lock);
}

static const struct drm_crtc_helper_funcs s31_i80_crtc_helpers = {
	.atomic_enable = s31_i80_crtc_enable,
	.atomic_disable = s31_i80_crtc_disable,
};

static const struct drm_crtc_funcs s31_i80_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
};

static const struct drm_encoder_funcs s31_i80_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static int s31_i80_conn_get_modes(struct drm_connector *conn)
{
	struct drm_display_mode *mode = drm_mode_duplicate(conn->dev, &s31_i80_mode);

	if (!mode)
		return 0;
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_probed_add(conn, mode);
	conn->display_info.width_mm = mode->width_mm;
	conn->display_info.height_mm = mode->height_mm;
	return 1;
}

static const struct drm_connector_helper_funcs s31_i80_conn_helpers = {
	.get_modes = s31_i80_conn_get_modes,
};

static const struct drm_connector_funcs s31_i80_conn_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_mode_config_funcs s31_i80_mode_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

DEFINE_DRM_GEM_DMA_FOPS(s31_i80_fops);

static const struct drm_driver s31_i80_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.name = "esp32s31-i80",
	.desc = "ESP32-S31 LCD_CAM 8080 MIPI-DBI DRM",
	.major = 1,
	.fops = &s31_i80_fops,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
};

static ssize_t frames_completed_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct s31_i80_drm *lcd = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%lu\n", atomic_long_read(&lcd->frames_completed));
}
static DEVICE_ATTR_RO(frames_completed);

static struct attribute *s31_i80_attrs[] = {
	&dev_attr_frames_completed.attr,
	NULL,
};
ATTRIBUTE_GROUPS(s31_i80);

static int s31_i80_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	static const u32 formats[] = { DRM_FORMAT_RGB565 };
	struct dma_slave_config dma_cfg = {
		.direction = DMA_MEM_TO_DEV,
		.dst_addr_width = DMA_SLAVE_BUSWIDTH_1_BYTE,
	};
	struct s31_i80_drm *lcd;
	struct drm_device *drm;
	struct gpio_desc *rd;
	struct clk *core_clk, *lcd_clk;
	int irq, ret;

	lcd = devm_drm_dev_alloc(dev, &s31_i80_driver, struct s31_i80_drm, drm);
	if (IS_ERR(lcd))
		return PTR_ERR(lcd);
	drm = &lcd->drm;
	lcd->dev = dev;
	lcd->dbi.command = s31_dbi_command;
	mutex_init(&lcd->lock);
	init_completion(&lcd->tx_done);

	lcd->base = devm_platform_ioremap_resource_byname(pdev, "lcdcam");
	if (IS_ERR(lcd->base))
		return PTR_ERR(lcd->base);
	lcd->clkctrl = devm_platform_ioremap_resource_byname(pdev, "clkrst");
	if (IS_ERR(lcd->clkctrl))
		return PTR_ERR(lcd->clkctrl);

	core_clk = devm_clk_get_enabled(dev, "core");
	if (IS_ERR(core_clk))
		return PTR_ERR(core_clk);
	lcd_clk = devm_clk_get_enabled(dev, "lcd");
	if (IS_ERR(lcd_clk))
		return PTR_ERR(lcd_clk);
	lcd->lcd_rate = clk_get_rate(lcd_clk);

	ret = device_property_read_u32(dev, "clock-frequency", &lcd->wr_hz);
	if (ret)
		return ret;

	rd = devm_gpiod_get(dev, "rd", GPIOD_OUT_LOW);
	if (IS_ERR(rd))
		return PTR_ERR(rd);
	lcd->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(lcd->reset))
		return PTR_ERR(lcd->reset);

	lcd->tx = dma_request_chan(dev, "tx");
	if (IS_ERR(lcd->tx))
		return PTR_ERR(lcd->tx);
	ret = dmaengine_slave_config(lcd->tx, &dma_cfg);
	if (ret)
		goto err_dma;
	lcd->dma_dev = dmaengine_get_dma_device(lcd->tx);

	lcd->tx_buf = alloc_pages_exact(S31_LCD_FRAME_BYTES, GFP_KERNEL | __GFP_ZERO);
	if (!lcd->tx_buf) {
		ret = -ENOMEM;
		goto err_dma;
	}
	lcd->tx_dma = dma_map_single(lcd->dma_dev, lcd->tx_buf,
				     S31_LCD_FRAME_BYTES, DMA_TO_DEVICE);
	if (dma_mapping_error(lcd->dma_dev, lcd->tx_dma)) {
		ret = -EIO;
		goto err_buf;
	}

	irq = platform_get_irq_optional(pdev, 0);
	if (irq < 0 && irq != -ENXIO) {
		ret = irq;
		goto err_unmap;
	}
	writel(0, lcd->base + S31_LCD_INT_ENA);
	writel(S31_LCD_TRANS_DONE, lcd->base + S31_LCD_INT_CLR);
	if (irq > 0) {
		ret = devm_request_irq(dev, irq, s31_i80_irq, 0,
				       dev_name(dev), lcd);
		if (ret)
			goto err_unmap;
		lcd->irq = irq;
		writel(S31_LCD_TRANS_DONE, lcd->base + S31_LCD_INT_ENA);
	}

	const struct espressif_drm_pipeline_cfg pipe_cfg = {
		.min_width = S31_LCD_WIDTH, .max_width = S31_LCD_WIDTH,
		.min_height = S31_LCD_HEIGHT, .max_height = S31_LCD_HEIGHT,
		.mode_funcs = &s31_i80_mode_funcs,
		.formats = formats, .num_formats = ARRAY_SIZE(formats),
		.plane_funcs = &s31_i80_plane_funcs,
		.plane_helpers = &s31_i80_plane_helpers,
		.enable_damage_clips = true,
		.crtc_funcs = &s31_i80_crtc_funcs,
		.crtc_helpers = &s31_i80_crtc_helpers,
		.encoder_funcs = &s31_i80_encoder_funcs,
		.encoder_type = DRM_MODE_ENCODER_NONE,
	};

	ret = espressif_drm_init_pipeline(drm, &lcd->primary, &lcd->crtc,
					  &lcd->encoder, &pipe_cfg);
	if (ret)
		goto err_unmap;

	drm_connector_helper_add(&lcd->connector, &s31_i80_conn_helpers);
	ret = drm_connector_init(drm, &lcd->connector, &s31_i80_conn_funcs,
				 DRM_MODE_CONNECTOR_DPI);
	if (ret)
		goto err_unmap;
	drm_connector_attach_encoder(&lcd->connector, &lcd->encoder);

	platform_set_drvdata(pdev, lcd);

	ret = espressif_drm_register_rgb565(drm);
	if (ret)
		goto err_unmap;
	return 0;

err_unmap:
	dma_unmap_single(lcd->dma_dev, lcd->tx_dma, S31_LCD_FRAME_BYTES,
			 DMA_TO_DEVICE);
err_buf:
	free_pages_exact(lcd->tx_buf, S31_LCD_FRAME_BYTES);
err_dma:
	dma_release_channel(lcd->tx);
	return ret;
}

static void s31_i80_remove(struct platform_device *pdev)
{
	struct s31_i80_drm *lcd = platform_get_drvdata(pdev);

	drm_dev_unplug(&lcd->drm);
	drm_atomic_helper_shutdown(&lcd->drm);
	dma_unmap_single(lcd->dma_dev, lcd->tx_dma, S31_LCD_FRAME_BYTES,
			 DMA_TO_DEVICE);
	free_pages_exact(lcd->tx_buf, S31_LCD_FRAME_BYTES);
	dma_release_channel(lcd->tx);
}

static const struct of_device_id s31_i80_match[] = {
	{ .compatible = "espressif,esp32s31-i80-ili9341" },
	{ }
};
MODULE_DEVICE_TABLE(of, s31_i80_match);

static struct platform_driver s31_i80_platform_driver = {
	.probe = s31_i80_probe,
	.remove = s31_i80_remove,
	.driver = {
		.name = "esp32s31-i80-drm",
		.of_match_table = s31_i80_match,
		.dev_groups = s31_i80_groups,
	},
};
module_platform_driver(s31_i80_platform_driver);

MODULE_DESCRIPTION("ESP32-S31 LCD_CAM 8080 MIPI-DBI DRM/KMS driver");
MODULE_LICENSE("GPL");
