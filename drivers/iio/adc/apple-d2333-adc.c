// SPDX-License-Identifier: GPL-2.0-only
/* ADC channels of the Dialog D2333 and D2365 PMICs used by Apple. */

#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/apple-d2365.h>
#include <linux/iio/adc/apple-pmic.h>
#include <linux/iio/consumer.h>
#include <linux/iio/iio.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/sysfs.h>

#define D2333_ADC_CHAN_SEL		0x4000
#define D2333_ADC_RESULT_LO		0x4001
#define D2333_ADC_RESULT_ERR		BIT(7)
#define D2333_ADC_RESULT_LO_MASK	GENMASK(3, 0)
#define D2333_EVENT_ADC			0x155
#define D2333_EVENT_ADC_EOC		BIT(0)
#define D2365_TDIE0			0x70
#define D2365_TDIE_TRIM_BASE		0x413c

#define D2333_TJUNC			0x58
#define D2333_TCAL			0x59
#define D2333_TDEV1			0x5a
#define D2333_TDEV2			0x5b
#define D2333_TDEV3			0x5c
#define D2333_TDEV4			0x5d
#define D2333_TDEV5			0x5e

/* Fallback for an unreported EOC on a polled PMIC. */
static unsigned short conversion_wait_ms = 30;
module_param(conversion_wait_ms, ushort, 0444);
MODULE_PARM_DESC(conversion_wait_ms, "Additional wait after a status poll times out, in milliseconds");

struct d2333_adc_info {
	const char *name;
	const struct iio_chan_spec *channels;
	unsigned int num_channels;
	unsigned int ntc_scale;
	unsigned int tjunc_trim_reg;
	int tjunc_t0_mdegc, tjunc_num, tjunc_den;
	unsigned int diag_reg;
	unsigned int tdie0_trim_reg;
	bool event_probe;
};

struct d2333_adc {
	struct device *dev;
	struct regmap *regmap;
	const struct d2333_adc_info *info;
	struct mutex lock;
	int irq;
	struct completion done;
	atomic_t pending;
	struct blocking_notifier_head unsolicited;
	atomic_t unsolicited_count;
	u32 other_events[7];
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

/*
 * D101 has neither an interrupt-controller node nor event registers in
 * d2333_gpio_info. Byte 0x155 represents events 168..175. Only bit 0
 * (conversion done) is identified. Bits 1..7 have no Linux consumers;
 * keep per-bit counts of everything acknowledged by this read.
 */
static int d2333_adc_read_event(struct d2333_adc *adc, unsigned int *value)
{
	int ret, bit;

	lockdep_assert_held(&adc->lock);
	ret = regmap_read(adc->regmap, D2333_EVENT_ADC, value);
	if (ret)
		return ret;
	for (bit = 1; bit < 8; bit++) {
		if (*value & BIT(bit)) {
			adc->other_events[bit - 1]++;
			dev_info_ratelimited(adc->dev, "PMIC event %u observed (total %u)\n",
					     168 + bit, adc->other_events[bit - 1]);
		}
	}
	return 0;
}

static irqreturn_t d2333_adc_irq(int irq, void *data)
{
	struct d2333_adc *adc = data;

	if (atomic_xchg(&adc->pending, 0)) {
		complete(&adc->done);
	} else {
		int count = atomic_inc_return(&adc->unsolicited_count);

		dev_info_ratelimited(adc->dev, "unsolicited ADC completion (total %d)\n", count);
		blocking_notifier_call_chain(&adc->unsolicited, 0, NULL);
	}

	return IRQ_HANDLED;
}

static int d2333_adc_start_locked(struct d2333_adc *adc, int channel)
{
	unsigned int i;

	lockdep_assert_held(&adc->lock);
	for (i = 0; i < adc->info->num_channels; i++)
		if (adc->info->channels[i].channel == channel)
			break;

	/* The only internal channel is the D2365 probe-time trim check. */
	if (i == adc->info->num_channels &&
	    !(adc->info->tdie0_trim_reg && channel == D2365_TDIE0))
		return -EINVAL;

	return regmap_write(adc->regmap, D2333_ADC_CHAN_SEL, channel);
}

static int d2333_adc_sample_locked(struct d2333_adc *adc, int channel)
{
	unsigned int event, wait_us = conversion_wait_ms * USEC_PER_MSEC;
	int ret, err;

	lockdep_assert_held(&adc->lock);
	if (adc->irq) {
		reinit_completion(&adc->done);
		atomic_set(&adc->pending, 1);
	} else {
		/* A previous sample (including a timeout) may have left EOC set. */
		ret = d2333_adc_read_event(adc, &event);
		if (ret)
			return ret;
	}

	ret = d2333_adc_start_locked(adc, channel);
	if (ret) {
		if (adc->irq) {
			atomic_set(&adc->pending, 0);
			synchronize_irq(adc->irq);
		}
		return ret;
	}

	if (adc->irq) {
		if (!wait_for_completion_timeout(&adc->done, msecs_to_jiffies(1000))) {
			atomic_set(&adc->pending, 0);
			synchronize_irq(adc->irq);
			return -ETIMEDOUT;
		}
		return 0;
	}

	ret = read_poll_timeout(d2333_adc_read_event, err,
				err || (event & D2333_EVENT_ADC_EOC),
				250, 10000, false, adc, &event);
	if (err)
		return err;
	if (ret) {
		dev_warn_once(adc->dev, "ADC event timed out, waiting %u ms\n",
			      conversion_wait_ms);
		usleep_range(wait_us, wait_us + 1000);
	}
	return 0;
}

/* Called with a channel from match data, or D2365 tdie0 at probe. */
static int d2333_adc_convert_locked(struct d2333_adc *adc, int channel, int *raw)
{
	int attempt, ret;
	u8 buf[2];

	for (attempt = 0; attempt < 2; attempt++) {
		ret = d2333_adc_sample_locked(adc, channel);
		if (ret)
			return ret;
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

	if (mask != IIO_CHAN_INFO_RAW &&
	    (mask != IIO_CHAN_INFO_PROCESSED || chan->type != IIO_TEMP))
		return -EINVAL;
	if (mask == IIO_CHAN_INFO_PROCESSED && chan->channel == D2333_TJUNC && adc->tjunc_trim < 0)
		return -ENODATA;

	mutex_lock(&adc->lock);
	ret = d2333_adc_convert_locked(adc, chan->channel, &raw);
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
		*val = adc->info->tjunc_t0_mdegc -
			(raw - adc->tjunc_trim) * adc->info->tjunc_num / adc->info->tjunc_den;
	else
		*val = d2333_adc_rntc_to_mdegc(((u64)raw * adc->info->ntc_scale) >> 16);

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

static const struct iio_chan_spec d2365_adc_channels[] = {
	D2333_TEMP(D2333_TJUNC, "tjunc"),
	D2333_TEMP(D2333_TCAL, "tcal"),
	D2333_TEMP(D2333_TDEV1, "tdev1"),
	D2333_TEMP(D2333_TDEV2, "tdev2"),
	D2333_TEMP(D2333_TDEV3, "tdev3"),
	D2333_TEMP(D2333_TDEV4, "tdev4"),
	D2333_TEMP(D2333_TDEV5, "tdev5"),
	D2333_TEMP(0x5f, "tdev6"),
	D2333_TEMP(0x60, "tdev7"),
	D2333_TEMP(0x61, "tdev8"),
	{
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.channel = 1,
		.datasheet_name = "brick_id",
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
	},
};

static const struct d2333_adc_info d2333_info = {
	.name = "apple-d2333-adc",
	.channels = d2333_adc_channels,
	.num_channels = ARRAY_SIZE(d2333_adc_channels),
	.ntc_scale = 1600000,
	.tjunc_trim_reg = 0x414e,
	.tjunc_t0_mdegc = 100000,
	.tjunc_num = 444,
	.tjunc_den = 5,
	.diag_reg = 0x964,
	.event_probe = true,
};

static const struct d2333_adc_info d2365_info = {
	.name = "apple-d2365-adc",
	.channels = d2365_adc_channels,
	.num_channels = ARRAY_SIZE(d2365_adc_channels),
	.ntc_scale = 800000,
	.tjunc_trim_reg = 0x4148,
	.tjunc_t0_mdegc = 26000,
	.tjunc_num = 434,
	.tjunc_den = 25,
	.diag_reg = 0x967,
	.tdie0_trim_reg = D2365_TDIE_TRIM_BASE,
};

int apple_pmic_adc_register_notifier(struct iio_channel *channel, struct notifier_block *nb)
{
	struct d2333_adc *adc;

	if (channel->indio_dev->info != &d2333_adc_info ||
	    channel->channel->type != IIO_VOLTAGE || channel->channel->channel != 1)
		return -EINVAL;

	adc = iio_priv(channel->indio_dev);
	return blocking_notifier_chain_register(&adc->unsolicited, nb);
}
EXPORT_SYMBOL_GPL(apple_pmic_adc_register_notifier);

void apple_pmic_adc_unregister_notifier(struct iio_channel *channel, struct notifier_block *nb)
{
	struct d2333_adc *adc = iio_priv(channel->indio_dev);

	blocking_notifier_chain_unregister(&adc->unsolicited, nb);
}
EXPORT_SYMBOL_GPL(apple_pmic_adc_unregister_notifier);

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
		ret = d2333_adc_read_event(adc, &value);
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
			ret = d2333_adc_read_event(adc, &value);
			event = ret ?: !!(value & D2333_EVENT_ADC_EOC);
			if (event)
				event_us = ktime_us_delta(ktime_get(), start);
			if (event == 1) {
				ret = d2333_adc_read_event(adc, &value);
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

static void d2365_adc_probe_trims(struct d2333_adc *adc)
{
	unsigned int trim;
	int tjunc, tdie, ret;

	guard(mutex)(&adc->lock);
	ret = d2333_adc_convert_locked(adc, D2333_TJUNC, &tjunc);
	if (!ret)
		ret = regmap_read(adc->regmap, adc->info->tdie0_trim_reg, &trim);
	if (!ret)
		ret = d2333_adc_convert_locked(adc, D2365_TDIE0, &tdie);
	if (ret)
		dev_warn(adc->dev, "temperature trim check failed (%d)\n", ret);
	else
		dev_info(adc->dev, "tjunc raw=%d trim=%d; tdie0 raw=%d trim=%u (%d mC)\n",
			 tjunc, adc->tjunc_trim, tdie, trim,
			 100000 - (tdie - (int)trim * 16) * 868 / 5);
}

static int d2333_adc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	u8 trim[2];
	struct iio_dev *indio_dev;
	struct d2333_adc *adc;
	unsigned int value;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*adc));
	if (!indio_dev)
		return -ENOMEM;

	adc = iio_priv(indio_dev);
	adc->dev = dev;
	adc->info = device_get_match_data(dev);
	adc->regmap = dev_get_regmap(dev->parent, NULL);
	if (!adc->regmap)
		return dev_err_probe(dev, -ENODEV, "parent PMIC regmap unavailable\n");

	ret = devm_mutex_init(dev, &adc->lock);
	if (ret)
		return ret;

	init_completion(&adc->done);
	BLOCKING_INIT_NOTIFIER_HEAD(&adc->unsolicited);
	if (adc->info == &d2365_info || device_property_present(dev, "interrupts") ||
	    device_property_present(dev, "interrupts-extended")) {
		adc->irq = platform_get_irq(pdev, 0);
		if (adc->irq < 0)
			return adc->irq;
		ret = devm_apple_pmic_require_latched_event(dev, adc->irq);
		if (ret)
			return dev_err_probe(dev, ret, "cannot verify PMIC events\n");
		ret = devm_request_threaded_irq(dev, adc->irq, NULL, d2333_adc_irq,
						IRQF_ONESHOT, dev_name(dev), adc);
		if (ret)
			return dev_err_probe(dev, ret, "cannot request conversion IRQ\n");
	} else {
		struct device_node *gpio __free(device_node) =
			of_get_compatible_child(dev->parent->of_node, "apple,d2333-pmic-gpio");

		if (of_device_is_available(gpio) && of_property_read_bool(gpio, "interrupt-controller"))
			return dev_err_probe(dev, -EINVAL, "missing PMIC conversion IRQ\n");
	}

	ret = regmap_bulk_read(adc->regmap, adc->info->tjunc_trim_reg, trim, sizeof(trim));
	if (ret) {
		adc->tjunc_trim = -ENODATA;
		dev_warn(dev, "tjunc trim read failed (%d)\n", ret);
	} else {
		adc->tjunc_trim = (trim[0] << 4) | (trim[1] & 0xf);
	}

	ret = regmap_read(adc->regmap, adc->info->diag_reg, &value);
	if (ret)
		dev_warn(dev, "PMIC 0x%x read failed (%d)\n", adc->info->diag_reg, ret);
	else
		dev_info(dev, "PMIC 0x%x=0x%02x\n", adc->info->diag_reg, value);
	if (adc->info->event_probe && !adc->irq)
		d2333_adc_probe_timing(adc);
	if (adc->info->tdie0_trim_reg)
		d2365_adc_probe_trims(adc);

	indio_dev->name = adc->info->name;
	indio_dev->info = &d2333_adc_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = adc->info->channels;
	indio_dev->num_channels = adc->info->num_channels;

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id d2333_adc_of_match[] = {
	{ .compatible = "apple,d2333-adc", .data = &d2333_info },
	{ .compatible = "apple,d2365-adc", .data = &d2365_info },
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

MODULE_DESCRIPTION("Apple D2333 and D2365 PMIC ADC driver");
MODULE_LICENSE("GPL");
