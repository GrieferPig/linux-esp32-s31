// SPDX-License-Identifier: GPL-2.0
#include <linux/esp32s31-rmt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/led-class-multicolor.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>

#define RMT_CH_CONF(ch)		(0x20 + (ch) * 4)
#define RMT_CH_STATUS(ch)	(0x50 + (ch) * 4)
#define RMT_CH_TX_LIM(ch)	(0xa0 + (ch) * 4)
#define RMT_INT_RAW		0x70
#define RMT_INT_CLR		0x7c
#define RMT_MEM_OFFSET(ch)	(0x800 + (ch) * 48 * sizeof(u32))
#define RMT_CH_TX_END(ch)	BIT(ch)
#define RMT_CH_TX_THR_EVENT(ch)	BIT(8 + (ch))

#define RMT_TX_START		BIT(0)
#define RMT_MEM_RD_RST		BIT(1)
#define RMT_APB_MEM_RST		BIT(2)
#define RMT_MEM_TX_WRAP_EN	BIT(4)
#define RMT_IDLE_OUT_EN		BIT(6)
#define RMT_DIV_CNT_SHIFT	8
#define RMT_MEM_SIZE_SHIFT	16
#define RMT_CARRIER_EFF_EN	BIT(20)
#define RMT_CARRIER_OUT_LV	BIT(22)
#define RMT_CONF_UPDATE		BIT(24)
#define RMT_LOOP_STOP_EN	BIT(21)
#define WS2812_TICK_RATE	10000000
#define WS2812_RESET_TICKS	1400
#define WS2812_NUM_COLORS	3

struct ws2812 {
	struct device *dev;
	struct esp32s31_rmt *rmt;
	unsigned int channel;
	struct mutex lock;
	struct led_classdev_mc mc_cdev;
	struct mc_subled subled_info[WS2812_NUM_COLORS];
};

static u32 ws2812_symbol(int bit)
{
	return (bit ? 9 | (6 << 16) : 3 | (9 << 16)) | BIT(15);
}

static void ws2812_rmt_send_byte(struct ws2812 *ws2812, u8 byte,
				 unsigned int *symbol_index)
{
	int bit;

	for (bit = 7; bit >= 0; bit--) {
		writel(ws2812_symbol(byte & BIT(bit)),
		       ws2812->rmt->base + RMT_MEM_OFFSET(ws2812->channel) + (*symbol_index) * sizeof(u32));
		(*symbol_index)++;
	}
}

static int ws2812_rmt_init(struct ws2812 *ws2812, unsigned long clk_rate)
{
	unsigned int divider = clk_rate / WS2812_TICK_RATE;
	u32 value;

	if (!divider || divider > 256 || clk_rate % WS2812_TICK_RATE)
		return -ERANGE;

	value = (divider << RMT_DIV_CNT_SHIFT) | (1 << RMT_MEM_SIZE_SHIFT) |
		RMT_IDLE_OUT_EN | RMT_MEM_TX_WRAP_EN |
		RMT_CARRIER_EFF_EN | RMT_CARRIER_OUT_LV;
	writel(value, ws2812->rmt->base + RMT_CH_CONF(ws2812->channel));
	writel(RMT_LOOP_STOP_EN | 24, ws2812->rmt->base + RMT_CH_TX_LIM(ws2812->channel));
	return 0;
}

static int ws2812_rmt_send_rgb(struct ws2812 *ws2812, const u8 rgb[3])
{
	unsigned int symbol_index = 0;
	u32 value;
	int ret;

	value = readl(ws2812->rmt->base + RMT_CH_CONF(ws2812->channel));
	value |= RMT_MEM_RD_RST | RMT_APB_MEM_RST;
	writel(value, ws2812->rmt->base + RMT_CH_CONF(ws2812->channel));
	value &= ~(RMT_MEM_RD_RST | RMT_APB_MEM_RST);
	writel(value, ws2812->rmt->base + RMT_CH_CONF(ws2812->channel));

	ws2812_rmt_send_byte(ws2812, rgb[1], &symbol_index);
	ws2812_rmt_send_byte(ws2812, rgb[0], &symbol_index);
	ws2812_rmt_send_byte(ws2812, rgb[2], &symbol_index);
	writel(WS2812_RESET_TICKS | (WS2812_RESET_TICKS << 16),
	       ws2812->rmt->base + RMT_MEM_OFFSET(ws2812->channel) + symbol_index++ * sizeof(u32));
	writel(0, ws2812->rmt->base + RMT_MEM_OFFSET(ws2812->channel) + symbol_index * sizeof(u32));

	writel(RMT_CH_TX_END(ws2812->channel) | RMT_CH_TX_THR_EVENT(ws2812->channel),
	       ws2812->rmt->base + RMT_INT_CLR);
	value |= RMT_CONF_UPDATE | RMT_TX_START;
	writel(value, ws2812->rmt->base + RMT_CH_CONF(ws2812->channel));

	ret = readl_poll_timeout(ws2812->rmt->base + RMT_INT_RAW, value,
				 value & RMT_CH_TX_END(ws2812->channel), 1000, 20000);
	writel(RMT_CH_TX_END(ws2812->channel) | RMT_CH_TX_THR_EVENT(ws2812->channel),
	       ws2812->rmt->base + RMT_INT_CLR);
	dev_dbg(ws2812->dev,
		"RMT conf0 %08x raw %08x status %08x lim %08x mem %08x %08x %08x %08x\n",
		readl(ws2812->rmt->base + RMT_CH_CONF(ws2812->channel)),
		readl(ws2812->rmt->base + RMT_INT_RAW),
		readl(ws2812->rmt->base + RMT_CH_STATUS(ws2812->channel)),
		readl(ws2812->rmt->base + RMT_CH_TX_LIM(ws2812->channel)),
		readl(ws2812->rmt->base + RMT_MEM_OFFSET(ws2812->channel)),
		readl(ws2812->rmt->base + RMT_MEM_OFFSET(ws2812->channel) + 4),
		readl(ws2812->rmt->base + RMT_MEM_OFFSET(ws2812->channel) + 8),
		readl(ws2812->rmt->base + RMT_MEM_OFFSET(ws2812->channel) + 12));
	if (ret) {
		dev_warn(ws2812->dev, "RMT transmission timed out\n");
		return -ETIMEDOUT;
	}
	return 0;
}

static int ws2812_brightness_set(struct led_classdev *cdev,
				 enum led_brightness brightness)
{
	struct ws2812 *ws2812 = container_of(cdev, struct ws2812,
					     mc_cdev.led_cdev);
	u8 rgb[WS2812_NUM_COLORS];
	int ret;

	led_mc_calc_color_components(&ws2812->mc_cdev, brightness);
	for (int i = 0; i < WS2812_NUM_COLORS; i++)
		rgb[i] = ws2812->subled_info[i].brightness;

	mutex_lock(&ws2812->lock);
	ret = ws2812_rmt_send_rgb(ws2812, rgb);
	mutex_unlock(&ws2812->lock);
	return ret;
}

static int ws2812_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct led_init_data init_data = {};
	struct esp32s31_rmt *rmt;
	struct ws2812 *ws2812;
	u32 addr, color;
	int count = 0;
	int ret;

	ws2812 = devm_kzalloc(dev, sizeof(*ws2812), GFP_KERNEL);
	if (!ws2812)
		return -ENOMEM;
	ws2812->dev = dev;
	rmt = dev_get_drvdata(dev->parent);
	if (!rmt)
		return -EPROBE_DEFER;
	ws2812->rmt = rmt;

	ret = of_property_read_u32(dev->of_node, "reg", &ws2812->channel);
	if (ret || ws2812->channel < 1 || ws2812->channel > 3)
		return dev_err_probe(dev, -EINVAL,
				     "'reg' must select TX channel 1, 2 or 3\n");

	device_for_each_child_node_scoped(dev, child) {
		if (count++)
			return dev_err_probe(dev, -EINVAL,
					     "only one multicolor LED is supported\n");
		ret = fwnode_property_read_u32(child, "reg", &addr);
		if (ret || addr)
			return dev_err_probe(dev, -EINVAL,
					     "multicolor LED 'reg' must be zero\n");
		ret = fwnode_property_read_u32(child, "color", &color);
		if (ret || color != LED_COLOR_ID_RGB)
			return dev_err_probe(dev, -EINVAL,
					     "'color' must be LED_COLOR_ID_RGB\n");
		init_data.fwnode = child;
	}
	if (!count)
		return -ENODEV;

	ret = ws2812_rmt_init(ws2812, rmt->clk_rate);
	if (ret)
		return dev_err_probe(dev, ret, "invalid RMT clock rate\n");

	ws2812->subled_info[0].color_index = LED_COLOR_ID_RED;
	ws2812->subled_info[0].channel = 0;
	ws2812->subled_info[1].color_index = LED_COLOR_ID_GREEN;
	ws2812->subled_info[1].channel = 1;
	ws2812->subled_info[2].color_index = LED_COLOR_ID_BLUE;
	ws2812->subled_info[2].channel = 2;
	ws2812->mc_cdev.num_colors = WS2812_NUM_COLORS;
	ws2812->mc_cdev.subled_info = ws2812->subled_info;
	ws2812->mc_cdev.led_cdev.max_brightness = U8_MAX;
	ws2812->mc_cdev.led_cdev.brightness_set_blocking = ws2812_brightness_set;

	mutex_init(&ws2812->lock);
	platform_set_drvdata(pdev, ws2812);
	ret = devm_led_classdev_multicolor_register_ext(dev, &ws2812->mc_cdev,
							 &init_data);
	if (ret)
		return ret;

	dev_info(dev, "WS2812 multicolor LED registered\n");
	return 0;
}

static const struct of_device_id ws2812_of_match[] = {
	{ .compatible = "worldsemi,ws2812b" },
	{ }
};
MODULE_DEVICE_TABLE(of, ws2812_of_match);

static struct platform_driver ws2812_driver = {
	.probe = ws2812_probe,
	.driver = {
		.name = "ws2812-rmt",
		.of_match_table = ws2812_of_match,
	},
};
module_platform_driver(ws2812_driver);

MODULE_AUTHOR("Robertino Benis <rbenis@icloud.com>");
MODULE_DESCRIPTION("ESP32-S31 RMT WS2812 multicolor LED driver");
MODULE_LICENSE("GPL");
