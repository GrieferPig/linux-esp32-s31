// SPDX-License-Identifier: GPL-2.0-only
/* Temperature channels of the Dialog D2333 PMIC used on Apple A10 devices. */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/iio/iio.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/sysfs.h>

#define D2333_ADC_CHAN_SEL		0x4000
#define D2333_ADC_RESULT_LO		0x4001
#define D2333_ADC_RESULT_ERR		BIT(7)
#define D2333_ADC_RESULT_LO_MASK	GENMASK(3, 0)
#define D2333_TDIE_TRIM_BASE		0x413e
#define D2333_TJUNC_TRIM_HI		0x414e
#define D2333_TJUNC_TRIM_LO		0x414f
#define D2333_EVENT_ADC			0x155
#define D2333_EVENT_ADC_EOC		BIT(0)
#define D2333_PMU_REG_964		0x964

#define D2333_TJUNC			0x58
#define D2333_TCAL			0x59
#define D2333_TDEV1			0x5a
#define D2333_TDEV2			0x5b
#define D2333_TDEV3			0x5c
#define D2333_TDEV4			0x5d
#define D2333_TDEV5			0x5e

/* d101 has no PMIC IRQ in Linux. iOS flags conversions slower than 30 ms. */
static unsigned short conversion_wait_ms = 30;
module_param(conversion_wait_ms, ushort, 0444);
MODULE_PARM_DESC(conversion_wait_ms, "Wait after channel selection, in milliseconds");

struct d2333_adc {
	struct device *dev;
	struct regmap *regmap;
	struct mutex lock;
	int tjunc_trim;
};

struct d2333_ntc_point {
	u32 r_ohm;
	int mdegc;
};

/* Generic 10 kOhm NTC B-curve matching the PMU thermistors. */
static const struct d2333_ntc_point d2333_ntc_lut[] = {
	{ 188500, -40000 }, { 144290, -35000 }, { 111330, -30000 },
	{  86560, -25000 }, {  67790, -20000 }, {  53460, -15000 },
	{  42450, -10000 }, {  33930,  -5000 }, {  27280,      0 },
	{  22070,   5000 }, {  17960,  10000 }, {  14700,  15000 },
	{  12090,  20000 }, {  10000,  25000 }, {   8310,  30000 },
	{   6940,  35000 }, {   5830,  40000 }, {   4910,  45000 },
	{   4160,  50000 }, {   3540,  55000 }, {   3020,  60000 },
	{   2590,  65000 }, {   2230,  70000 }, {   1920,  75000 },
	{   1670,  80000 }, {   1450,  85000 }, {   1270,  90000 },
	{   1110,  95000 }, {    980, 100000 }, {    860, 105000 },
	{    760, 110000 }, {    670, 115000 }, {    600, 120000 },
	{    530, 125000 }, { 0, 0 }, /* end marker */
};

static int d2333_adc_rntc_to_mdegc(u32 r_ohm)
{
	unsigned int n = ARRAY_SIZE(d2333_ntc_lut) - 1;
	unsigned int i;

	if (r_ohm >= d2333_ntc_lut[0].r_ohm)
		return d2333_ntc_lut[0].mdegc;
	if (r_ohm <= d2333_ntc_lut[n - 1].r_ohm)
		return d2333_ntc_lut[n - 1].mdegc;

	for (i = 0; i < n - 1; i++) {
		u32 r1 = d2333_ntc_lut[i].r_ohm;
		u32 r2 = d2333_ntc_lut[i + 1].r_ohm;

		if (r_ohm >= r2) {
			int t1 = d2333_ntc_lut[i].mdegc;
			int t2 = d2333_ntc_lut[i + 1].mdegc;

			return t2 - (int)div_s64((s64)(t2 - t1) * (r_ohm - r2),
						 r1 - r2);
		}
	}

	return d2333_ntc_lut[n - 1].mdegc;
}

static int d2333_adc_start_locked(struct d2333_adc *adc, int channel)
{
	lockdep_assert_held(&adc->lock);

	if (channel < D2333_TJUNC || channel > D2333_TDEV5)
		return -EINVAL;

	return regmap_write(adc->regmap, D2333_ADC_CHAN_SEL, channel);
}

static int d2333_adc_read_raw_locked(struct d2333_adc *adc, int channel, int *raw)
{
	unsigned int wait_us = conversion_wait_ms * USEC_PER_MSEC;
	int attempt, ret;
	u8 buf[2];

	for (attempt = 0; attempt < 2; attempt++) {
		ret = d2333_adc_start_locked(adc, channel);
		if (ret)
			return ret;

		usleep_range(wait_us, wait_us + 1000);
		ret = regmap_bulk_read(adc->regmap, D2333_ADC_RESULT_LO, buf, sizeof(buf));
		if (ret)
			return ret;
		if (!(buf[0] & D2333_ADC_RESULT_ERR)) {
			*raw = (buf[0] & D2333_ADC_RESULT_LO_MASK) | (buf[1] << 4);
			return 0;
		}
	}

	return -EAGAIN;
}

static int d2333_adc_read_raw(struct iio_dev *indio_dev, const struct iio_chan_spec *chan,
			      int *val, int *val2, long mask)
{
	struct d2333_adc *adc = iio_priv(indio_dev);
	int raw, ret;

	if (mask != IIO_CHAN_INFO_RAW && mask != IIO_CHAN_INFO_PROCESSED)
		return -EINVAL;
	if (chan->channel == D2333_TJUNC && adc->tjunc_trim < 0)
		return -ENODATA;

	mutex_lock(&adc->lock);
	ret = d2333_adc_read_raw_locked(adc, chan->channel, &raw);
	mutex_unlock(&adc->lock);
	if (ret) {
		if (ret != -EAGAIN)
			dev_err_ratelimited(adc->dev, "%s conversion failed (%d)\n",
					    chan->datasheet_name, ret);
		return ret;
	}

	if (mask == IIO_CHAN_INFO_RAW)
		*val = raw;
	else if (chan->channel == D2333_TJUNC)
		*val = 100000 - (raw - adc->tjunc_trim) * 444 / 5;
	else
		*val = d2333_adc_rntc_to_mdegc(((u64)raw * 1600000) >> 16);

	return IIO_VAL_INT;
}

static int d2333_adc_read_label(struct iio_dev *indio_dev,
				struct iio_chan_spec const *chan,
				char *label)
{
	return sysfs_emit(label, "%s\n", chan->datasheet_name);
}

static int d2333_adc_fwnode_xlate(struct iio_dev *indio_dev,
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

static const struct iio_info d2333_adc_info = {
	.read_raw = d2333_adc_read_raw,
	.read_label = d2333_adc_read_label,
	.fwnode_xlate = d2333_adc_fwnode_xlate,
};

#define D2333_TEMP(_channel, _name) {					\
	.type = IIO_TEMP,						\
	.indexed = 1,							\
	.channel = _channel,						\
	.datasheet_name = _name,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) | BIT(IIO_CHAN_INFO_PROCESSED), \
}

static const struct iio_chan_spec d2333_adc_channels[] = {
	D2333_TEMP(D2333_TJUNC, "tjunc"),
	D2333_TEMP(D2333_TCAL, "tcal"),
	D2333_TEMP(D2333_TDEV1, "tdev1"),
	D2333_TEMP(D2333_TDEV2, "tdev2"),
	D2333_TEMP(D2333_TDEV3, "tdev3"),
	D2333_TEMP(D2333_TDEV4, "tdev4"),
	D2333_TEMP(D2333_TDEV5, "tdev5"),
};

/* Keep result sampling independent of the masked event and of console latency. */
static void d2333_adc_probe_timing(struct d2333_adc *adc)
{
	static const unsigned int sample_ms[] = { 0, 1, 2, 5, 10, 30 };
	struct {
		s64 elapsed_us;
		u8 buf[2];
		int err;
	} samples[ARRAY_SIZE(sample_ms)];
	int before[2], event, after = -ENODATA;
	unsigned int i, value;
	s64 elapsed, next, event_us = 0;
	ktime_t start;
	int ret;

	mutex_lock(&adc->lock);
	for (i = 0; i < ARRAY_SIZE(before); i++) {
		ret = regmap_read(adc->regmap, D2333_EVENT_ADC, &value);
		before[i] = ret ?: !!(value & D2333_EVENT_ADC_EOC);
	}

	ret = d2333_adc_start_locked(adc, D2333_TJUNC);
	if (ret) {
		mutex_unlock(&adc->lock);
		dev_warn(adc->dev, "tjunc timing conversion failed (%d)\n", ret);
		return;
	}

	start = ktime_get();
	i = 0;
	event = 0;
	while (true) {
		elapsed = ktime_us_delta(ktime_get(), start);
		if (i < ARRAY_SIZE(samples) && elapsed >= sample_ms[i] * USEC_PER_MSEC) {
			samples[i].elapsed_us = elapsed;
			samples[i].err = regmap_bulk_read(adc->regmap, D2333_ADC_RESULT_LO,
							  samples[i].buf, sizeof(samples[i].buf));
			i++;
		}
		elapsed = ktime_us_delta(ktime_get(), start);
		if (!event && elapsed >= 50000) {
			event = -ETIMEDOUT;
			event_us = elapsed;
		} else if (!event) {
			ret = regmap_read(adc->regmap, D2333_EVENT_ADC, &value);
			event = ret ?: !!(value & D2333_EVENT_ADC_EOC);
			if (event)
				event_us = ktime_us_delta(ktime_get(), start);
			if (event == 1) {
				ret = regmap_read(adc->regmap, D2333_EVENT_ADC, &value);
				after = ret ?: !!(value & D2333_EVENT_ADC_EOC);
			}
		}

		elapsed = ktime_us_delta(ktime_get(), start);
		if (event && i == ARRAY_SIZE(samples))
			break;
		next = i < ARRAY_SIZE(samples) ? sample_ms[i] * USEC_PER_MSEC : 50000;
		if (!event)
			next = min(next, elapsed + 1000);

		if (next > elapsed)
			usleep_range(next - elapsed, next - elapsed + 100);
	}
	mutex_unlock(&adc->lock);

	dev_info(adc->dev, "tjunc 0x155 bit 0: before=%d,%d observed=%d elapsed=%lld us reread=%d (poll limit 50 ms)\n",
		 before[0], before[1], event, event_us, after);
	for (i = 0; i < ARRAY_SIZE(samples); i++) {
		if (samples[i].err)
			dev_info(adc->dev, "tjunc %u ms (%lld us): result read failed (%d)\n",
				 sample_ms[i], samples[i].elapsed_us, samples[i].err);
		else
			dev_info(adc->dev, "tjunc %u ms (%lld us): 0x4001=0x%02x 0x4002=0x%02x\n",
				 sample_ms[i], samples[i].elapsed_us,
				 samples[i].buf[0], samples[i].buf[1]);
	}
}

static int d2333_adc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	u8 trim[D2333_TJUNC_TRIM_LO - D2333_TJUNC_TRIM_HI + 1];
	struct iio_dev *indio_dev;
	struct d2333_adc *adc;
	unsigned int value;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*adc));
	if (!indio_dev)
		return -ENOMEM;

	adc = iio_priv(indio_dev);
	adc->dev = dev;
	adc->regmap = dev_get_regmap(dev->parent, NULL);
	if (!adc->regmap)
		return dev_err_probe(dev, -ENODEV, "parent PMIC regmap unavailable\n");

	ret = devm_mutex_init(dev, &adc->lock);
	if (ret)
		return ret;

	ret = regmap_bulk_read(adc->regmap, D2333_TJUNC_TRIM_HI, trim, sizeof(trim));
	if (ret) {
		adc->tjunc_trim = -ENODATA;
		dev_warn(dev, "tjunc trim read failed (%d)\n", ret);
	} else {
		adc->tjunc_trim = (trim[0] << 4) | (trim[1] & 0xf);
	}

	ret = regmap_read(adc->regmap, D2333_PMU_REG_964, &value);
	if (ret)
		dev_warn(dev, "PMIC 0x964 read failed (%d)\n", ret);
	else
		dev_info(dev, "PMIC 0x964=0x%02x\n", value);
	d2333_adc_probe_timing(adc);

	indio_dev->name = "apple-d2333-adc";
	indio_dev->info = &d2333_adc_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = d2333_adc_channels;
	indio_dev->num_channels = ARRAY_SIZE(d2333_adc_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id d2333_adc_of_match[] = {
	{ .compatible = "apple,d2333-adc" },
	{ }
};
MODULE_DEVICE_TABLE(of, d2333_adc_of_match);

static struct platform_driver d2333_adc_driver = {
	.probe = d2333_adc_probe,
	.driver = {
		.name = "apple-d2333-adc",
		.of_match_table = d2333_adc_of_match,
	},
};
module_platform_driver(d2333_adc_driver);

MODULE_DESCRIPTION("Apple D2333 PMIC temperature ADC driver");
MODULE_LICENSE("GPL");
