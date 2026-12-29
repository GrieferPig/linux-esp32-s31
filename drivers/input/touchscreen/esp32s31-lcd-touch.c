// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESP32-S31 resistive LCD touchscreen (shared-pin ADC + pinctrl polling).
 *
 * Split out from the legacy drivers/video/fbdev/esp32s31-i80.c so the DRM
 * display driver has no coupling to IIO or INPUT_TOUCHSCREEN.
 */

#include <linux/iio/consumer.h>
#include <linux/input.h>
#include <linux/input/touchscreen.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>

enum s31_touch_phase {
	S31_TOUCH_DETECT,
	S31_TOUCH_X,
	S31_TOUCH_X_REVERSE,
	S31_TOUCH_Y,
	S31_TOUCH_Y_REVERSE,
	S31_TOUCH_PHASES,
};

struct s31_lcd_touch {
	struct device *dev;
	struct input_dev *input;
	struct iio_channel *sense[2];
	struct pinctrl *pinctrl;
	struct pinctrl_state *display;
	struct pinctrl_state *phase[S31_TOUCH_PHASES];
	struct touchscreen_properties props;
	bool pressed;
};

static int s31_touch_read_mv(struct s31_lcd_touch *touch, unsigned int channel,
			     enum s31_touch_phase phase, int *mv)
{
	int code, ret;

	ret = pinctrl_select_state(touch->pinctrl, touch->phase[phase]);
	if (ret)
		return ret;
	ret = iio_read_channel_raw(touch->sense[channel], &code);
	if (ret < 0)
		return ret;
	if (code < 0 || code > 4393)
		return -ERANGE;
	code = channel ? code - 2197 : 2197 - code;
	*mv = max(0, DIV_ROUND_CLOSEST(code * 4000, 4393));
	return 0;
}

static int s31_touch_axis(struct s31_lcd_touch *touch, unsigned int sense,
			  enum s31_touch_phase phase, int *value)
{
	int forward, reverse, ret;

	ret = s31_touch_read_mv(touch, sense, phase, &forward);
	if (ret)
		return ret;
	ret = s31_touch_read_mv(touch, sense, phase + 1, &reverse);
	if (ret)
		return ret;
	if (forward < 1850 && reverse < 1850)
		*value = (forward + 3300 - reverse) / 2;
	else
		*value = forward < reverse ? forward : 3300 - reverse;
	return 0;
}

static void s31_touch_poll(struct input_dev *input)
{
	struct s31_lcd_touch *touch = input_get_drvdata(input);
	int detect, x, y, ret, restore;
	bool down = false;

	ret = s31_touch_read_mv(touch, 0, S31_TOUCH_DETECT, &detect);
	if (!ret && detect < 500) {
		ret = s31_touch_axis(touch, 0, S31_TOUCH_X, &x);
		if (!ret)
			ret = s31_touch_axis(touch, 1, S31_TOUCH_Y, &y);
		if (!ret)
			ret = s31_touch_read_mv(touch, 0, S31_TOUCH_DETECT, &detect);
		down = !ret && detect < 500;
	}

	restore = pinctrl_select_state(touch->pinctrl, touch->display);
	if (restore)
		dev_err_ratelimited(touch->dev,
				    "failed to restore LCD pinmux: %d\n", restore);
	if (down && !restore) {
		input_report_key(input, BTN_TOUCH, 1);
		touchscreen_report_pos(input, &touch->props,
				       clamp(x, 0, 3300), clamp(y, 0, 3300),
				       false);
		input_sync(input);
	} else if (touch->pressed) {
		input_report_key(input, BTN_TOUCH, 0);
		input_sync(input);
	}
	touch->pressed = down && !restore;
}

static int s31_touch_probe(struct platform_device *pdev)
{
	static const char * const names[S31_TOUCH_PHASES] = {
		"touch-detect", "touch-x", "touch-x-reverse",
		"touch-y", "touch-y-reverse",
	};
	struct device *dev = &pdev->dev;
	struct s31_lcd_touch *touch;
	unsigned int i;
	int ret;

	touch = devm_kzalloc(dev, sizeof(*touch), GFP_KERNEL);
	if (!touch)
		return -ENOMEM;
	touch->dev = dev;

	touch->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(touch->pinctrl))
		return PTR_ERR(touch->pinctrl);
	touch->display = pinctrl_lookup_state(touch->pinctrl, PINCTRL_STATE_DEFAULT);
	if (IS_ERR(touch->display))
		return PTR_ERR(touch->display);
	for (i = 0; i < S31_TOUCH_PHASES; i++) {
		touch->phase[i] = pinctrl_lookup_state(touch->pinctrl, names[i]);
		if (IS_ERR(touch->phase[i]))
			return PTR_ERR(touch->phase[i]);
	}

	touch->sense[0] = devm_iio_channel_get(dev, "gpio42");
	if (IS_ERR(touch->sense[0]))
		return PTR_ERR(touch->sense[0]);
	touch->sense[1] = devm_iio_channel_get(dev, "gpio43");
	if (IS_ERR(touch->sense[1]))
		return PTR_ERR(touch->sense[1]);

	touch->input = devm_input_allocate_device(dev);
	if (!touch->input)
		return -ENOMEM;
	touch->input->name = "HiLetgo ILI9341 resistive touchscreen";
	touch->input->id.bustype = BUS_HOST;
	input_set_drvdata(touch->input, touch);
	input_set_capability(touch->input, EV_KEY, BTN_TOUCH);
	__set_bit(INPUT_PROP_DIRECT, touch->input->propbit);
	input_set_abs_params(touch->input, ABS_X, 0, 3300, 12, 0);
	input_set_abs_params(touch->input, ABS_Y, 0, 3300, 12, 0);
	touchscreen_parse_properties(touch->input, false, &touch->props);

	ret = input_setup_polling(touch->input, s31_touch_poll);
	if (ret)
		return ret;
	input_set_poll_interval(touch->input, 20);
	return input_register_device(touch->input);
}

static const struct of_device_id s31_touch_match[] = {
	{ .compatible = "espressif,esp32s31-lcd-touch" },
	{ }
};
MODULE_DEVICE_TABLE(of, s31_touch_match);

static struct platform_driver s31_touch_driver = {
	.probe = s31_touch_probe,
	.driver = {
		.name = "esp32s31-lcd-touch",
		.of_match_table = s31_touch_match,
	},
};
module_platform_driver(s31_touch_driver);

MODULE_DESCRIPTION("ESP32-S31 shared-pin resistive LCD touchscreen");
MODULE_LICENSE("GPL");
