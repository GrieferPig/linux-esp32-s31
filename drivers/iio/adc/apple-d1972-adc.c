// SPDX-License-Identifier: GPL-2.0-only
/* Dialog D1972 temperature ADC used by the iPhone 5. */
#include <linux/apple-pmu-i2c.h>
#include <linux/iio/iio.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>

#define D1972_EVENT1		0x02
#define D1972_EVENT1_ADC_DONE	BIT(5)
#define D1972_ADC_CONTROL	0x48
#define D1972_ADC_START		BIT(5)
#define D1972_ADC_RESULT	0x49
#define D1972_TJUNC_TRIM	0x5a
#define D1972_TJUNC		0x08

struct d1972_adc {
	struct apple_pmu_i2c *pmu;
	bool pending;
	u8 flags;
};

/* Resistance in ohms at -40 through 125 degrees C, every 5 degrees. */
static const int ntc_ohms[] = {
	188500, 144290, 111330, 86560, 67790, 53460, 42450, 33930, 27280,
	22070, 17960, 14700, 12090, 10000, 8310, 6940, 5830, 4910, 4160,
	3540, 3020, 2590, 2230, 1920, 1670, 1450, 1270, 1110, 980, 860,
	760, 670, 600, 530,
};

static int d1972_ntc(int raw, int *mc)
{
	int r = (raw * 800000U) >> 16;
	unsigned int i;

	if (!raw || raw == 4095 || r > ntc_ohms[0])
		return -ERANGE;

	for (i = 1; i < ARRAY_SIZE(ntc_ohms); i++) {
		int hi = ntc_ohms[i - 1], lo = ntc_ohms[i];

		if (r >= lo) {
			*mc = -40000 + 5000 * (int)(i - 1) + 5000 * (hi - r) / (hi - lo);
			return 0;
		}
	}
	return -ERANGE;
}

static int d1972_convert(struct d1972_adc *adc, int channel, int *raw)
{
	struct apple_pmu_i2c *pmu = adc->pmu;
	struct regmap *map = pmu->regmap;
	unsigned int event;
	u8 result[2];
	int ret, finish;

	guard(mutex)(&pmu->adc_lock);
	if (pmu->powering_off)
		return -ESHUTDOWN;

	/*
	 * Event 0x120 is byte index 1, bit 5 of the read-to-clear bank
	 * starting at 0x01. No other child consumes this byte. Drain an
	 * inherited or late completion before starting a new conversion.
	 */
	ret = regmap_read(map, D1972_EVENT1, &event);
	if (ret)
		return ret;
	if (adc->pending && !(event & D1972_EVENT1_ADC_DONE))
		return -EAGAIN;

	adc->pending = true;
	ret = regmap_write(map, D1972_ADC_CONTROL, adc->flags | channel | D1972_ADC_START);
	if (!ret)
		ret = regmap_read_poll_timeout(map, D1972_EVENT1, event,
					       event & D1972_EVENT1_ADC_DONE, 1000, 1000000);
	if (!ret) {
		adc->pending = false;
		ret = regmap_bulk_read(map, D1972_ADC_RESULT, result, sizeof(result));
	}

	finish = regmap_write(map, D1972_ADC_CONTROL, channel);
	if (ret || finish)
		return ret ?: finish;
	*raw = (result[1] << 4) | (result[0] & 15);
	return 0;
}

static int d1972_read_raw(struct iio_dev *indio_dev, const struct iio_chan_spec *chan,
			  int *val, int *val2, long mask)
{
	struct d1972_adc *adc = iio_priv(indio_dev);
	int raw, trim, ret;
	u8 buf[2];

	if (mask != IIO_CHAN_INFO_RAW && mask != IIO_CHAN_INFO_PROCESSED)
		return -EINVAL;
	ret = d1972_convert(adc, chan->channel, &raw);
	if (ret)
		return ret;
	if (mask == IIO_CHAN_INFO_RAW) {
		*val = raw;
	} else if (chan->channel == D1972_TJUNC) {
		ret = regmap_bulk_read(adc->pmu->regmap, D1972_TJUNC_TRIM, buf, sizeof(buf));
		if (ret)
			return ret;
		trim = (buf[0] << 4) | (buf[1] & 15);
		if (trim < 1000 || trim > 1100)
			trim = 1048;
		*val = 26000 - 330 * (raw - trim);
	} else {
		ret = d1972_ntc(raw, val);
		if (ret)
			return ret;
	}
	return IIO_VAL_INT;
}

static int d1972_adc_read_label(struct iio_dev *indio_dev,
				struct iio_chan_spec const *chan,
				char *label)
{
	return sysfs_emit(label, "%s\n", chan->datasheet_name);
}

static int d1972_adc_fwnode_xlate(struct iio_dev *indio_dev,
				  const struct fwnode_reference_args *iiospec)
{
	unsigned int i;

	if (iiospec->nargs != 1)
		return -EINVAL;

	for (i = 0; i < indio_dev->num_channels; i++) {
		if (indio_dev->channels[i].channel == iiospec->args[0])
			return i;
	}

	return -EINVAL;
}

static const struct iio_info d1972_adc_info = {
	.read_raw = d1972_read_raw,
	.read_label = d1972_adc_read_label,
	.fwnode_xlate = d1972_adc_fwnode_xlate,
};

#define D1972_TEMP(_channel, _name) {					\
	.type = IIO_TEMP,						\
	.indexed = 1,							\
	.channel = _channel,						\
	.datasheet_name = _name,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) | BIT(IIO_CHAN_INFO_PROCESSED), \
}

static const struct iio_chan_spec d1972_channels[] = {
	D1972_TEMP(0x02, "tbat"),
	D1972_TEMP(D1972_TJUNC, "tjunc"),
	D1972_TEMP(0x0a, "tcal"),
	D1972_TEMP(0x0b, "tdev1"),
	D1972_TEMP(0x0c, "tdev2"),
	D1972_TEMP(0x0d, "tdev3"),
	D1972_TEMP(0x0e, "tdev4"),
};

static int d1972_adc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iio_dev *indio_dev;
	struct d1972_adc *adc;
	unsigned int control;
	int ret;

	if (!of_device_is_compatible(dev->parent->of_node, "apple,pmu-d1972"))
		return -ENODEV;
	indio_dev = devm_iio_device_alloc(dev, sizeof(*adc));
	if (!indio_dev)
		return -ENOMEM;
	adc = iio_priv(indio_dev);
	adc->pmu = dev_get_drvdata(dev->parent);
	ret = regmap_read(adc->pmu->regmap, D1972_ADC_CONTROL, &control);
	if (ret)
		return ret;
	adc->flags = control & GENMASK(7, 6);
	adc->pending = control & D1972_ADC_START;

	indio_dev->name = "apple-d1972-adc";
	indio_dev->info = &d1972_adc_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = d1972_channels;
	indio_dev->num_channels = ARRAY_SIZE(d1972_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id d1972_adc_of_match[] = {
	{ .compatible = "apple,d1972-adc" },
	{ }
};
MODULE_DEVICE_TABLE(of, d1972_adc_of_match);

static struct platform_driver d1972_adc_driver = {
	.probe = d1972_adc_probe,
	.driver = {
		.name = "apple-d1972-adc",
		.of_match_table = d1972_adc_of_match,
	},
};
module_platform_driver(d1972_adc_driver);

MODULE_DESCRIPTION("Apple D1972 PMIC temperature ADC driver");
MODULE_LICENSE("GPL");
