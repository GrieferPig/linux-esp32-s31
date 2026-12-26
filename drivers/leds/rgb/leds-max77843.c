// SPDX-License-Identifier: GPL-2.0-only
/*
 * RGB LED driver for the Maxim MAX77843
 *
 * The bootloader leaves the LED blinking; probing turns it off.
 */

#include <linux/led-class-multicolor.h>
#include <linux/leds.h>
#include <linux/mfd/max77693-common.h>
#include <linux/mfd/max77843-private.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define MAX77843_LED_CHANNELS		4
#define MAX77843_LED_MODE_MASK(n)	(3 << (2 * (n)))
#define MAX77843_LED_MODE_ON(n)		(1 << (2 * (n)))

struct max77843_led {
	struct regmap *regmap;
	struct led_classdev_mc mc;
	struct mc_subled subleds[MAX77843_LED_CHANNELS];
};

static int max77843_led_set(struct led_classdev *cdev, enum led_brightness brightness)
{
	struct led_classdev_mc *mc = lcdev_to_mccdev(cdev);
	struct max77843_led *led = container_of(mc, struct max77843_led, mc);
	unsigned int mask = 0, mode = 0;
	int i, ret;

	led_mc_calc_color_components(mc, brightness);

	for (i = 0; i < mc->num_colors; i++) {
		unsigned int channel = mc->subled_info[i].channel;

		mask |= MAX77843_LED_MODE_MASK(channel);
		if (!mc->subled_info[i].brightness)
			continue;

		mode |= MAX77843_LED_MODE_ON(channel);
		ret = regmap_write(led->regmap, MAX77843_LED_REG_LED0BRT + channel,
				   mc->subled_info[i].brightness);
		if (ret)
			return ret;
	}

	return regmap_update_bits(led->regmap, MAX77843_LED_REG_LEDEN, mask, mode);
}

static int max77843_led_probe(struct platform_device *pdev)
{
	struct max77693_dev *max77843 = dev_get_drvdata(pdev->dev.parent);
	struct device *dev = &pdev->dev;
	struct led_init_data init_data = { .fwnode = dev_fwnode(dev) };
	struct max77843_led *led;
	int ret;

	led = devm_kzalloc(dev, sizeof(*led), GFP_KERNEL);
	if (!led)
		return -ENOMEM;

	led->regmap = max77843->regmap;
	led->mc.subled_info = led->subleds;

	device_for_each_child_node_scoped(dev, child) {
		struct mc_subled *subled = &led->subleds[led->mc.num_colors];
		u32 channel, color;

		ret = fwnode_property_read_u32(child, "reg", &channel);
		if (ret || channel >= MAX77843_LED_CHANNELS ||
		    led->mc.num_colors == MAX77843_LED_CHANNELS)
			return dev_err_probe(dev, -EINVAL, "invalid channel\n");

		ret = fwnode_property_read_u32(child, "color", &color);
		if (ret)
			return dev_err_probe(dev, ret, "no color for channel %u\n", channel);

		subled->channel = channel;
		subled->color_index = color;
		subled->intensity = LED_FULL;
		led->mc.num_colors++;
	}

	ret = regmap_write(led->regmap, MAX77843_LED_REG_LEDEN, 0);
	if (ret)
		return dev_err_probe(dev, ret, "failed to turn off the LED\n");

	led->mc.led_cdev.max_brightness = LED_FULL;
	led->mc.led_cdev.brightness_set_blocking = max77843_led_set;

	return devm_led_classdev_multicolor_register_ext(dev, &led->mc, &init_data);
}

static const struct of_device_id max77843_led_of_match[] = {
	{ .compatible = "maxim,max77843-led" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77843_led_of_match);

static struct platform_driver max77843_led_driver = {
	.driver = {
		.name = "max77843-led",
		.of_match_table = max77843_led_of_match,
	},
	.probe = max77843_led_probe,
};
module_platform_driver(max77843_led_driver);

MODULE_DESCRIPTION("Maxim MAX77843 RGB LED driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:max77843-led");
