// SPDX-License-Identifier: GPL-2.0
/*
 * TI LM3534 backlight driver with Apple S5L DWI brightness updates (iPhone 5 / N42).
 *
 * On N42 (S5L8950X), the Dialog D1972 PMU has no white-LED strings; the display
 * backlight is driven by an external TI LM3534 on I2C0 (0x63, ADT "backlight,lm3534",
 * using-LM3534 = 1) paired with the SoC's DWI block (0x3f700000, version = 1):
 *
 *   - Enable/disable (AppleLMBacklight, 14G61 0x80e0c914): I2C register 0x10
 *     bit 0 switches the output; enabling is followed by a 600 us delay.
 *     Other bits of 0x10 (boost/OVP/DWI mode set up by iBoot) are preserved.
 *   - Brightness (AppleS5L8940XDWI::sendWLED, 14G61 0x812d2860): 11-bit level
 *     0..2047 encoded for DWI version 1 as (0xa0000000 | (level & 0x7ff)),
 *     written to DWI+0x14 after polling DWI+0x10 bit 0 clear, then triggered
 *     by writing 0x71 to DWI+0x10.
 */
#include <linux/backlight.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/regmap.h>

#define LM3534_REG_ENABLE		0x10
#define LM3534_ENABLE_BIT		BIT(0)
#define LM3534_ENABLE_DELAY_US		600

#define LM3534_MAX_BRIGHTNESS		2047
#define LM3534_DEFAULT_BRIGHTNESS	1024

#define DWI_SYNC_CTRL			0x10
#define DWI_SYNC_DATA			0x14
#define DWI_CTRL_BUSY			BIT(0)
#define DWI_CTRL_TRIGGER		0x71

struct apple_lm3534 {
	struct device *dev;
	struct regmap *regmap;
	void __iomem *dwi_base;
	struct clk *dwi_clk;
	u32 dwi_version;
	bool enabled;
};

static const struct regmap_config apple_lm3534_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
};

static u32 apple_dwi_encode_wled(u32 level, u32 version)
{
	level &= 0x7ff;
	if (version == 0)
		return 0x20000000u | ((level & 0x3u) << 9) | (level >> 2);
	return 0xa0000000u | level;
}

static int apple_lm3534_dwi_send(struct apple_lm3534 *bl, u32 level)
{
	u32 val, word;
	int ret;

	if (!bl->dwi_base)
		return 0;

	ret = readl_poll_timeout(bl->dwi_base + DWI_SYNC_CTRL, val,
				 !(val & DWI_CTRL_BUSY), 10, 10000);
	if (ret) {
		dev_warn_ratelimited(bl->dev, "DWI busy timeout (ctrl=0x%08x)\n", val);
		return ret;
	}

	word = apple_dwi_encode_wled(level, bl->dwi_version);
	writel(word, bl->dwi_base + DWI_SYNC_DATA);
	writel(DWI_CTRL_TRIGGER, bl->dwi_base + DWI_SYNC_CTRL);
	return 0;
}

static int apple_lm3534_set_enable(struct apple_lm3534 *bl, bool enable)
{
	int ret;

	if (bl->enabled == enable)
		return 0;

	ret = regmap_update_bits(bl->regmap, LM3534_REG_ENABLE,
				 LM3534_ENABLE_BIT,
				 enable ? LM3534_ENABLE_BIT : 0);
	if (ret)
		return ret;

	if (enable)
		usleep_range(LM3534_ENABLE_DELAY_US, LM3534_ENABLE_DELAY_US + 200);

	bl->enabled = enable;
	return 0;
}

static int apple_lm3534_update_status(struct backlight_device *bd)
{
	struct apple_lm3534 *bl = bl_get_data(bd);
	int level = backlight_get_brightness(bd);
	int ret;

	if (!level)
		return apple_lm3534_set_enable(bl, false);

	ret = apple_lm3534_set_enable(bl, true);
	if (ret)
		return ret;

	return apple_lm3534_dwi_send(bl, level);
}

static const struct backlight_ops apple_lm3534_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = apple_lm3534_update_status,
};

static void apple_lm3534_dwi_clk_cleanup(void *clk)
{
	clk_disable_unprepare(clk);
	clk_put(clk);
}

static int apple_lm3534_attach_dwi(struct apple_lm3534 *bl)
{
	struct device_node *dwi_np;
	struct resource res;
	int ret;

	dwi_np = of_parse_phandle(bl->dev->of_node, "apple,dwi", 0);
	if (!dwi_np) {
		dev_warn(bl->dev, "no apple,dwi phandle: only on/off control available\n");
		return 0;
	}

	bl->dwi_version = 1;
	of_property_read_u32(dwi_np, "apple,dwi-version", &bl->dwi_version);

	ret = of_address_to_resource(dwi_np, 0, &res);
	if (ret) {
		of_node_put(dwi_np);
		return ret;
	}

	bl->dwi_base = devm_ioremap_resource(bl->dev, &res);
	if (IS_ERR(bl->dwi_base)) {
		of_node_put(dwi_np);
		return PTR_ERR(bl->dwi_base);
	}

	bl->dwi_clk = of_clk_get(dwi_np, 0);
	of_node_put(dwi_np);
	if (IS_ERR(bl->dwi_clk)) {
		ret = PTR_ERR(bl->dwi_clk);
		if (ret == -ENOENT) {
			bl->dwi_clk = NULL;
			return 0;
		}
		return dev_err_probe(bl->dev, ret, "failed to get DWI clock\n");
	}

	ret = clk_prepare_enable(bl->dwi_clk);
	if (ret) {
		clk_put(bl->dwi_clk);
		bl->dwi_clk = NULL;
		return ret;
	}

	return devm_add_action_or_reset(bl->dev, apple_lm3534_dwi_clk_cleanup,
					bl->dwi_clk);
}

static int apple_lm3534_probe(struct i2c_client *i2c)
{
	struct backlight_properties props = {};
	struct backlight_device *bd;
	struct apple_lm3534 *bl;
	unsigned int reg_en = 0;
	u32 def_level = LM3534_DEFAULT_BRIGHTNESS;
	int ret;

	bl = devm_kzalloc(&i2c->dev, sizeof(*bl), GFP_KERNEL);
	if (!bl)
		return -ENOMEM;

	bl->dev = &i2c->dev;
	bl->regmap = devm_regmap_init_i2c(i2c, &apple_lm3534_regmap_config);
	if (IS_ERR(bl->regmap))
		return PTR_ERR(bl->regmap);

	ret = apple_lm3534_attach_dwi(bl);
	if (ret)
		return ret;

	ret = regmap_read(bl->regmap, LM3534_REG_ENABLE, &reg_en);
	if (ret)
		return dev_err_probe(&i2c->dev, ret, "failed to read LM3534 enable reg\n");

	bl->enabled = !!(reg_en & LM3534_ENABLE_BIT);
	of_property_read_u32(i2c->dev.of_node, "default-brightness-level", &def_level);
	if (def_level > LM3534_MAX_BRIGHTNESS)
		def_level = LM3534_MAX_BRIGHTNESS;

	props.type = BACKLIGHT_RAW;
	props.scale = BACKLIGHT_SCALE_NON_LINEAR;
	props.max_brightness = LM3534_MAX_BRIGHTNESS;
	props.brightness = bl->enabled ? def_level : 0;
	props.power = bl->enabled ? BACKLIGHT_POWER_ON : BACKLIGHT_POWER_OFF;

	bd = devm_backlight_device_register(&i2c->dev, "apple-lm3534", &i2c->dev, bl,
					    &apple_lm3534_ops, &props);
	if (IS_ERR(bd))
		return PTR_ERR(bd);

	i2c_set_clientdata(i2c, bd);
	dev_info(&i2c->dev, "LM3534 reg 0x10=0x%02x (%s), DWI v%u %s\n",
		 reg_en, bl->enabled ? "on" : "off", bl->dwi_version,
		 bl->dwi_base ? "attached" : "absent");
	return 0;
}

static const struct of_device_id apple_lm3534_of_match[] = {
	{ .compatible = "apple,lm3534-backlight" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_lm3534_of_match);

static struct i2c_driver apple_lm3534_driver = {
	.driver = {
		.name = "apple-lm3534",
		.of_match_table = apple_lm3534_of_match,
	},
	.probe = apple_lm3534_probe,
};
module_i2c_driver(apple_lm3534_driver);

MODULE_DESCRIPTION("Apple TI LM3534 + DWI display backlight driver");
MODULE_LICENSE("GPL");
