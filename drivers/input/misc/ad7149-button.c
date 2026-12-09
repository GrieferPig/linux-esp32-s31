// SPDX-License-Identifier: GPL-2.0-only
/*
 * A button read as force by an Analog Devices AD7147/AD7149
 * capacitance-to-digital converter, such as the iPhone 7's solid-state Home
 * button.
 *
 * Each input named in adi,cin-inputs gets a conversion stage of its own,
 * measured single-ended against the bias. The driver polls the stages' CDC
 * results, keeps a baseline for each while the button is up, and reports
 * the key while the sum of their rises stays above a threshold.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#define AD7149_PWR_CONTROL		0x000
#define AD7149_PWR_MODE_FULL		0
#define AD7149_PWR_MODE_SHUTDOWN	3
#define AD7149_PWR_SEQ_STAGE_NUM	GENMASK(7, 4)
#define AD7149_STAGE_CAL_EN		0x001
#define AD7149_CDC_RESULT_S(n)		(0x00b + (n))
#define AD7149_DEVICE_ID		0x017
#define AD7149_DEVICE_ID_MASK		GENMASK(15, 4)
#define AD7149_DEVICE_ID_AD7147		0x147
#define AD7149_DEVICE_ID_AD7149		0x149
#define AD7149_STAGE_CFG(n, i)		(0x080 + 8 * (n) + (i))

/* Two bits per CIN in the stage connection registers */
#define AD7149_CIN_POS			2
#define AD7149_CIN_BIAS			3
#define AD7149_CIN_MAX			12
#define AD7149_MAX_STAGES		12

#define AD7149_POLL_MS			20
#define AD7149_DISCARD_SAMPLES		5
#define AD7149_BASELINE_SAMPLES		8

struct ad7149_button {
	struct i2c_client *client;
	struct regmap *regmap;
	struct input_dev *input;
	u32 cin[AD7149_MAX_STAGES];
	unsigned int nr_stages;
	s32 baseline[AD7149_MAX_STAGES];
	unsigned int settle;
	u32 press, release;
	unsigned int code;
	bool pressed;
};

static const struct regmap_config ad7149_regmap_config = {
	.reg_bits = 16,
	.val_bits = 16,
	.max_register = 0x2ff,
};

static int ad7149_configure(struct ad7149_button *btn)
{
	unsigned int i;
	int ret;

	for (i = 0; i < btn->nr_stages; i++) {
		u16 conn[2] = { 0x3fff, 0x0fff };
		u32 c = btn->cin[i];
		u16 cfg[8];

		if (c < 7)
			conn[0] = (conn[0] & ~(3 << (2 * c))) | AD7149_CIN_POS << (2 * c);
		else
			conn[1] = (conn[1] & ~(3 << (2 * (c - 7)))) |
				  AD7149_CIN_POS << (2 * (c - 7));

		/* AFE offsets off, single-ended on the positive input */
		cfg[0] = conn[0] | 0xc000;
		cfg[1] = conn[1] | 0x1000;
		cfg[2] = 0;		/* no AFE offset */
		cfg[3] = 0x2626;	/* sensitivity, unused without interrupts */
		cfg[4] = 1600;		/* offset thresholds, likewise */
		cfg[5] = 1600;
		cfg[6] = 1600;
		cfg[7] = 1600;
		ret = regmap_bulk_write(btn->regmap, AD7149_STAGE_CFG(i, 0), cfg,
					ARRAY_SIZE(cfg));
		if (ret)
			return ret;
	}

	/* Raw results: the driver keeps the baselines itself. */
	ret = regmap_write(btn->regmap, AD7149_STAGE_CAL_EN, 0);
	if (ret)
		return ret;

	return regmap_write(btn->regmap, AD7149_PWR_CONTROL,
			    FIELD_PREP(AD7149_PWR_SEQ_STAGE_NUM, btn->nr_stages - 1) |
			    AD7149_PWR_MODE_FULL);
}

static int ad7149_read(struct ad7149_button *btn, u16 *res)
{
	return regmap_bulk_read(btn->regmap, AD7149_CDC_RESULT_S(0), res,
				btn->nr_stages);
}

static void ad7149_poll(struct input_dev *input)
{
	struct ad7149_button *btn = input_get_drvdata(input);
	u16 res[AD7149_MAX_STAGES];
	unsigned int i;
	s32 force = 0;

	if (ad7149_read(btn, res))
		return;

	if (btn->settle) {
		/*
		 * The results read low until the first conversion sequences
		 * finish. Skip those, then average the next samples into the
		 * baselines.
		 */
		if (btn->settle-- > AD7149_BASELINE_SAMPLES)
			return;
		for (i = 0; i < btn->nr_stages; i++)
			btn->baseline[i] += res[i];
		if (btn->settle == 0)
			for (i = 0; i < btn->nr_stages; i++)
				btn->baseline[i] /= AD7149_BASELINE_SAMPLES;
		return;
	}

	for (i = 0; i < btn->nr_stages; i++)
		force += (s32)res[i] - btn->baseline[i];

	if (!btn->pressed && force >= (s32)btn->press)
		btn->pressed = true;
	else if (btn->pressed && force <= (s32)btn->release)
		btn->pressed = false;

	/* Follow slow drift while the button is up and nearly at rest. */
	if (!btn->pressed && force < (s32)btn->release)
		for (i = 0; i < btn->nr_stages; i++)
			btn->baseline[i] += ((s32)res[i] - btn->baseline[i]) / 16;

	input_report_key(input, btn->code, btn->pressed);
	input_sync(input);
}

static int ad7149_open(struct input_dev *input)
{
	struct ad7149_button *btn = input_get_drvdata(input);
	unsigned int i;
	int ret;

	ret = ad7149_configure(btn);
	if (ret)
		return ret;

	for (i = 0; i < btn->nr_stages; i++)
		btn->baseline[i] = 0;
	btn->settle = AD7149_DISCARD_SAMPLES + AD7149_BASELINE_SAMPLES;
	btn->pressed = false;
	return 0;
}

static void ad7149_close(struct input_dev *input)
{
	struct ad7149_button *btn = input_get_drvdata(input);

	regmap_write(btn->regmap, AD7149_PWR_CONTROL, AD7149_PWR_MODE_SHUTDOWN);
}

static int ad7149_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ad7149_button *btn;
	unsigned int id, i;
	int n, ret;

	btn = devm_kzalloc(dev, sizeof(*btn), GFP_KERNEL);
	if (!btn)
		return -ENOMEM;
	btn->client = client;

	ret = devm_regulator_get_enable(dev, "vdd");
	if (ret)
		return dev_err_probe(dev, ret, "no vdd supply\n");
	/* power-on reset */
	usleep_range(50000, 60000);

	btn->regmap = devm_regmap_init_i2c(client, &ad7149_regmap_config);
	if (IS_ERR(btn->regmap))
		return PTR_ERR(btn->regmap);

	ret = regmap_read(btn->regmap, AD7149_DEVICE_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "no answer\n");
	id = FIELD_GET(AD7149_DEVICE_ID_MASK, id);
	if (id != AD7149_DEVICE_ID_AD7147 && id != AD7149_DEVICE_ID_AD7149)
		return dev_err_probe(dev, -ENODEV, "unknown device id %#x\n", id);

	n = device_property_count_u32(dev, "adi,cin-inputs");
	if (n <= 0 || n > AD7149_MAX_STAGES)
		return dev_err_probe(dev, -EINVAL, "adi,cin-inputs: 1 to %d inputs\n",
				     AD7149_MAX_STAGES);
	btn->nr_stages = n;
	ret = device_property_read_u32_array(dev, "adi,cin-inputs", btn->cin, n);
	if (ret)
		return ret;
	for (i = 0; i < btn->nr_stages; i++)
		if (btn->cin[i] > AD7149_CIN_MAX)
			return dev_err_probe(dev, -EINVAL, "no CIN%u\n", btn->cin[i]);

	ret = device_property_read_u32(dev, "adi,press-threshold", &btn->press);
	if (ret)
		return dev_err_probe(dev, ret, "no adi,press-threshold\n");
	ret = device_property_read_u32(dev, "adi,release-threshold", &btn->release);
	if (ret)
		return dev_err_probe(dev, ret, "no adi,release-threshold\n");
	if (btn->release >= btn->press)
		return dev_err_probe(dev, -EINVAL, "release threshold above press\n");

	btn->code = KEY_HOMEPAGE;
	device_property_read_u32(dev, "linux,code", &btn->code);

	/* Off until someone opens the input device. */
	ret = regmap_write(btn->regmap, AD7149_PWR_CONTROL, AD7149_PWR_MODE_SHUTDOWN);
	if (ret)
		return ret;

	btn->input = devm_input_allocate_device(dev);
	if (!btn->input)
		return -ENOMEM;
	btn->input->name = "Home Button";
	btn->input->id.bustype = BUS_I2C;
	btn->input->open = ad7149_open;
	btn->input->close = ad7149_close;
	input_set_capability(btn->input, EV_KEY, btn->code);
	input_set_drvdata(btn->input, btn);

	ret = input_setup_polling(btn->input, ad7149_poll);
	if (ret)
		return ret;
	input_set_poll_interval(btn->input, AD7149_POLL_MS);

	return input_register_device(btn->input);
}

static const struct of_device_id ad7149_of_match[] = {
	{ .compatible = "adi,ad7149" },
	{ .compatible = "adi,ad7147" },
	{ }
};
MODULE_DEVICE_TABLE(of, ad7149_of_match);

static const struct i2c_device_id ad7149_id[] = {
	{ "ad7149" },
	{ "ad7147" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ad7149_id);

static struct i2c_driver ad7149_driver = {
	.driver = {
		.name = "ad7149-button",
		.of_match_table = ad7149_of_match,
	},
	.probe = ad7149_probe,
	.id_table = ad7149_id,
};
module_i2c_driver(ad7149_driver);

MODULE_DESCRIPTION("AD7147/AD7149 force button");
MODULE_LICENSE("GPL");
