// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Ambient light sensor served by the Apple Always-On Processor (AOP)
 *
 * The AOP firmware drives the light sensor on its own I2C bus and computes
 * the illuminance itself. The service answers an EPIC get-property call
 * (subtype 0xa) for tag 0xf with the sensor's name, takes the unit's
 * calibration as property 0xb and, once property 0 (the report interval in
 * microseconds) is set, sends one fake-HID report (EPIC subtype 0xc4) per
 * interval. The report carries the illuminance in lux as an IEEE 754 single
 * at an offset that depends on the sensor:
 *
 *   Redbird	(VD6286)	0x28
 *   FireFish	(CT709)		0x1d
 *   FireFish2	(CT720)		0x1d
 *   IceFish	(CT721)		0x25
 *   IceFish2	(CT723)		0x25 (assumed to match IceFish)
 *
 * The CT709, CT720 and CT721 report without a calibration only in test mode
 * (property 0xd), with the raw counts of their colour channels in the
 * report and no lux. In test mode the CT709 and CT720 take their gain from
 * property 7 (bit n for gain 2^n, at most 2^8 on CT709 and 2^9 on CT720);
 * the driver keeps the clear count between 400 and 40000 with it and offers
 * the clear count normalised to gain 2^11 and 256 integration cycles of
 * 2.78 ms as illuminance, with a scale that defaults to 0.002 lux and can
 * be set to a measured one. The report interval sets their integration
 * time: 256 cycles at most.
 *
 * The CT709's firmware on the A11 answers every calibration with the same
 * error, also one that it took. It takes one of 0x91 bytes for 4 channels.
 */

#include <linux/completion.h>
#include <linux/firmware.h>
#include <linux/iio/iio.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/printk.h>
#include <linux/slab.h>
#include <linux/soc/apple/aop.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/units.h>
#include <linux/workqueue.h>

#define AOP_GET_PROPERTY		0xa
#define AOP_REPORT_FAKEHID		0xc4

#define AOP_ALS_PROP_REPORT_INTERVAL	0x00
#define AOP_ALS_PROP_GAIN		0x07
#define AOP_ALS_PROP_RAW_CHANNELS	0x0a
#define AOP_ALS_PROP_CALIBRATION	0x0b
#define AOP_ALS_PROP_TEST_MODE		0x0d
#define AOP_ALS_PROP_NAME		0x0f

#define AOP_ALS_NAME_LEN		16
#define AOP_ALS_CAL_MAX			1024
#define AOP_ALS_CAL_FIRMWARE		"apple/aop-als-cal.bin"

#define AOP_ALS_CT721_CAL_LEN		220
#define AOP_ALS_CT721_CAL_CHANNELS	0x1a
#define AOP_ALS_CT72X_REPORT_ID		0xec
#define AOP_ALS_CT721_REPORT_LEN		75
#define AOP_ALS_CT72X_RAW_OFFSET	0x0d
#define AOP_ALS_CT721_NUM_CHANNELS	6
#define AOP_ALS_MAX_CHANNELS		6

/* CT720: the report has R, G, B and clear, then the gain and integration time */
#define AOP_ALS_CT720_CAL_LEN		0x91
#define AOP_ALS_CT709_CAL_CHANNELS	0x17
#define AOP_ALS_CT709_CAL_STATUS	0xe00002bc	/* taken or not */
#define AOP_ALS_CT720_REPORT_LEN	0x37
#define AOP_ALS_CT720_NUM_CHANNELS	4
#define AOP_ALS_CT720_CLEAR		3
#define AOP_ALS_CT720_GAIN		0x29	/* le16, the factor */
#define AOP_ALS_CT720_INTEGRATION	0x2f	/* le32, microseconds */
#define AOP_ALS_CT720_CYCLE_NS		2780000
#define AOP_ALS_CT720_MAX_US		(256 * AOP_ALS_CT720_CYCLE_NS / 1000)
#define AOP_ALS_CT709_GAIN_MAX		8
#define AOP_ALS_CT720_GAIN_MAX		9
#define AOP_ALS_CT720_GAIN_DEFAULT	6
#define AOP_ALS_CT720_GAIN_REF		11
#define AOP_ALS_CT720_SCALE_MICRO	2000

#define AOP_ALS_DEFAULT_US		200000	/* 5 Hz, as Asahi */
#define AOP_ALS_MIN_US			20000	/* 50 Hz */
#define AOP_ALS_MAX_US			1000000	/* 1 Hz */

struct apple_aop_als_sensor {
	const char *name;
	unsigned int lux_offset;
	/* Raw counts in the report, and a test mode to report without calibration */
	unsigned int num_raw;
	unsigned int report_len;
	unsigned int cal_len;
	unsigned int max_us;
	/* CT709/CT720: max gain exponent (2^n) in test mode, 0 if none */
	unsigned int gain_max;
	/* The answer to a calibration even if the firmware took it, 0 if none */
	u32 cal_status;
};

static const struct apple_aop_als_sensor apple_aop_als_sensors[] = {
	{ "Redbird", 0x28, .max_us = AOP_ALS_MAX_US },
	{ "FireFish", 0x1d, AOP_ALS_CT720_NUM_CHANNELS, AOP_ALS_CT720_REPORT_LEN,
	  AOP_ALS_CT720_CAL_LEN, AOP_ALS_CT720_MAX_US, AOP_ALS_CT709_GAIN_MAX,
	  AOP_ALS_CT709_CAL_STATUS },
	{ "FireFish2", 0x1d, AOP_ALS_CT720_NUM_CHANNELS, AOP_ALS_CT720_REPORT_LEN,
	  AOP_ALS_CT720_CAL_LEN, AOP_ALS_CT720_MAX_US, AOP_ALS_CT720_GAIN_MAX },
	{ "IceFish", 0x25, AOP_ALS_CT721_NUM_CHANNELS, AOP_ALS_CT721_REPORT_LEN,
	  AOP_ALS_CT721_CAL_LEN, AOP_ALS_MAX_US },
	{ "IceFish2", 0x25, AOP_ALS_CT721_NUM_CHANNELS, AOP_ALS_CT721_REPORT_LEN,
	  AOP_ALS_CT721_CAL_LEN, AOP_ALS_MAX_US },
};

struct apple_aop_als {
	struct device *dev;
	const struct apple_aop_service *service;
	const struct apple_aop_als_sensor *sensor;
	bool calibrated;

	struct mutex lock; /* serializes reads and interval changes */
	u32 interval_us;
	bool streaming;
	unsigned long idle_deadline;
	struct delayed_work idle_work;

	spinlock_t sample_lock; /* sample values and completion reset */
	u32 lux;
	u32 raw[AOP_ALS_MAX_CHANNELS];
	u32 gain;
	u32 integration_us;
	struct completion sample_ready;

	/* CT720 without calibration */
	struct work_struct gain_work;
	unsigned int gain_index;
	int scale_micro;
};

/*
 * The lux value as micro-lux, from an IEEE 754 single. Negative values and
 * NaN read as 0, values past what fits as S32_MAX lux.
 */
static void apple_aop_als_decode(u32 f, int *val, int *val2)
{
	int exp = (int)((f >> 23) & 0xff) - 127;
	u64 mant = (f & 0x7fffff) | 0x800000;
	unsigned int shift;

	*val = 0;
	*val2 = 0;
	if (f & BIT(31) || exp < -20 || (exp == 128 && f & 0x7fffff))
		return;
	if (exp >= 31) {
		*val = S32_MAX;
		return;
	}
	if (exp >= 23) {
		*val = mant << (exp - 23);
		return;
	}
	shift = 23 - exp;
	*val = mant >> shift;
	*val2 = ((mant & (BIT_ULL(shift) - 1)) * MICRO) >> shift;
}

static void apple_aop_als_report(void *cookie, u16 subtype, const void *data, size_t len)
{
	struct apple_aop_als *als = cookie;
	const u8 *report = data;
	unsigned long flags;
	unsigned int i;

	if (subtype != AOP_REPORT_FAKEHID)
		return;
	dev_dbg_ratelimited(als->dev, "report 0x%x, %zu bytes\n", subtype, len);

	/* A calibrated CT720 reports lux as it always has; test mode, raw counts */
	if (len < als->sensor->lux_offset + sizeof(u32) ||
	    (als->sensor->num_raw &&
	     (!als->sensor->gain_max || !als->calibrated) &&
	     (len < als->sensor->report_len || report[0] != AOP_ALS_CT72X_REPORT_ID))) {
		dev_dbg_ratelimited(als->dev, "invalid ALS report (%zu bytes)\n", len);
		return;
	}

	spin_lock_irqsave(&als->sample_lock, flags);
	for (i = 0; len >= als->sensor->report_len && i < als->sensor->num_raw; i++)
		als->raw[i] = get_unaligned_le32(report + AOP_ALS_CT72X_RAW_OFFSET +
						 i * sizeof(u32));
	if (als->sensor->gain_max && !als->calibrated) {
		als->gain = get_unaligned_le16(report + AOP_ALS_CT720_GAIN);
		als->integration_us = get_unaligned_le32(report + AOP_ALS_CT720_INTEGRATION);
	}
	if (als->calibrated)
		als->lux = get_unaligned_le32(report + als->sensor->lux_offset);
	complete_all(&als->sample_ready);
	spin_unlock_irqrestore(&als->sample_lock, flags);

	if (als->sensor->gain_max && !als->calibrated)
		schedule_work(&als->gain_work);
}

/* CT720 in test mode: keep the clear count between 400 and 40000 */
static void apple_aop_als_gain_work(struct work_struct *work)
{
	struct apple_aop_als *als = container_of(work, struct apple_aop_als, gain_work);
	unsigned int index = als->gain_index;
	unsigned long flags;
	u32 clear, gain;
	__le32 le;

	spin_lock_irqsave(&als->sample_lock, flags);
	clear = als->raw[AOP_ALS_CT720_CLEAR];
	gain = als->gain;
	spin_unlock_irqrestore(&als->sample_lock, flags);

	/* The last change has not reached the reports yet */
	if (gain != BIT(index))
		return;
	if (clear > 40000 && index > 0)
		index = index > 2 ? index - 2 : 0;
	else if (clear < 400 && index < als->sensor->gain_max)
		index = min_t(unsigned int, index + 2, als->sensor->gain_max);
	if (index == als->gain_index)
		return;

	le = cpu_to_le32(BIT(index));
	if (!apple_aop_set_property(als->service, AOP_ALS_PROP_GAIN, &le, sizeof(le)))
		als->gain_index = index;
}

/* CT720: the clear count at gain 2^11 and 256 cycles */
static u32 apple_aop_als_ct720_normalised(struct apple_aop_als *als)
{
	u64 count = (u64)als->raw[AOP_ALS_CT720_CLEAR] << AOP_ALS_CT720_GAIN_REF;

	count = div64_u64(count * 256 * AOP_ALS_CT720_CYCLE_NS,
			  (u64)max(als->gain, 1U) * max(als->integration_us, 1U) *
			  NSEC_PER_USEC);
	return min_t(u64, count, INT_MAX);
}

static int apple_aop_als_set_u32(struct apple_aop_als *als, u32 key, u32 value)
{
	__le32 le = cpu_to_le32(value);

	return apple_aop_set_property(als->service, key, &le, sizeof(le));
}

static void apple_aop_als_arm_idle(struct apple_aop_als *als)
{
	/* Leave a full second past two sample periods for consecutive reads. */
	unsigned int idle_ms = 2 * (als->interval_us / USEC_PER_MSEC) + 1000;
	unsigned long delay = msecs_to_jiffies(idle_ms);

	als->idle_deadline = jiffies + delay;
	mod_delayed_work(system_dfl_wq, &als->idle_work, delay);
}

static void apple_aop_als_idle_work(struct work_struct *work)
{
	struct apple_aop_als *als = container_of(to_delayed_work(work),
						struct apple_aop_als, idle_work);
	int ret;

	mutex_lock(&als->lock);
	if (als->streaming && time_after_eq(jiffies, als->idle_deadline)) {
		ret = apple_aop_als_set_u32(als, AOP_ALS_PROP_REPORT_INTERVAL, 0);
		if (ret)
			dev_dbg(als->dev, "failed to stop reports: %d\n", ret);
		else
			als->streaming = false;
	}
	mutex_unlock(&als->lock);
}

static int apple_aop_als_read_sample(struct apple_aop_als *als,
				     const struct iio_chan_spec *chan, u32 *sample)
{
	unsigned long flags, timeout;
	long ret;

	ret = mutex_lock_interruptible(&als->lock);
	if (ret)
		return ret;

	/* Only one reader can be waiting; discard any earlier completion. */
	spin_lock_irqsave(&als->sample_lock, flags);
	reinit_completion(&als->sample_ready);
	spin_unlock_irqrestore(&als->sample_lock, flags);

	/*
	 * The shared AOP stream helper also programs the motion sensors'
	 * batch and raw intervals, which this service does not support.
	 */
	if (!als->streaming) {
		ret = apple_aop_als_set_u32(als, AOP_ALS_PROP_REPORT_INTERVAL,
					    als->interval_us);
		if (ret)
			goto out_unlock;
		als->streaming = true;
	}

	timeout = usecs_to_jiffies(2 * als->interval_us) + msecs_to_jiffies(500);
	ret = wait_for_completion_interruptible_timeout(&als->sample_ready, timeout);
	if (ret > 0) {
		spin_lock_irqsave(&als->sample_lock, flags);
		if (chan->type != IIO_LIGHT)
			*sample = als->raw[chan->channel];
		else if (als->calibrated)
			*sample = als->lux;
		else
			*sample = apple_aop_als_ct720_normalised(als);
		spin_unlock_irqrestore(&als->sample_lock, flags);
		ret = 0;
	} else if (!ret) {
		ret = -EAGAIN;
	}
	apple_aop_als_arm_idle(als);

out_unlock:
	mutex_unlock(&als->lock);
	return ret;
}

static int apple_aop_als_read_raw(struct iio_dev *indio_dev,
				  struct iio_chan_spec const *chan,
				  int *val, int *val2, long mask)
{
	struct apple_aop_als *als = iio_priv(indio_dev);
	u32 interval_us, sample;
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_PROCESSED:
		if (!als->calibrated)
			return -ENODATA;
		ret = apple_aop_als_read_sample(als, chan, &sample);
		if (ret)
			return ret;
		apple_aop_als_decode(sample, val, val2);
		return IIO_VAL_INT_PLUS_MICRO;
	case IIO_CHAN_INFO_RAW:
		ret = apple_aop_als_read_sample(als, chan, &sample);
		if (ret)
			return ret;
		*val = sample;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SAMP_FREQ:
		interval_us = READ_ONCE(als->interval_us);
		*val = USEC_PER_SEC / interval_us;
		*val2 = (u64)(USEC_PER_SEC % interval_us) * USEC_PER_SEC / interval_us;
		return IIO_VAL_INT_PLUS_MICRO;
	case IIO_CHAN_INFO_SCALE:
		*val = READ_ONCE(als->scale_micro);
		*val2 = MICRO;
		return IIO_VAL_FRACTIONAL;
	default:
		return -EINVAL;
	}
}

static int apple_aop_als_write_raw(struct iio_dev *indio_dev,
				   struct iio_chan_spec const *chan,
				   int val, int val2, long mask)
{
	struct apple_aop_als *als = iio_priv(indio_dev);
	u64 micro_hz;
	u32 interval;
	int ret = 0;

	if (val < 0 || val2 < 0)
		return -EINVAL;
	if (mask == IIO_CHAN_INFO_SCALE && chan->type == IIO_LIGHT) {
		if ((s64)val * MICRO + val2 > INT_MAX)
			return -EINVAL;
		WRITE_ONCE(als->scale_micro, val * MICRO + val2);
		return 0;
	}
	if (mask != IIO_CHAN_INFO_SAMP_FREQ)
		return -EINVAL;

	micro_hz = (u64)val * USEC_PER_SEC + val2;
	if (!micro_hz)
		return -EINVAL;
	interval = clamp_t(u64, div64_u64((u64)USEC_PER_SEC * USEC_PER_SEC, micro_hz),
			   AOP_ALS_MIN_US,
			   als->calibrated ? AOP_ALS_MAX_US : als->sensor->max_us);

	mutex_lock(&als->lock);
	if (als->streaming)
		ret = apple_aop_als_set_u32(als, AOP_ALS_PROP_REPORT_INTERVAL, interval);
	if (!ret) {
		WRITE_ONCE(als->interval_us, interval);
		if (als->streaming)
			apple_aop_als_arm_idle(als);
	}
	mutex_unlock(&als->lock);
	return ret;
}

#define AOP_ALS_RAW_CHAN(idx) {					\
	.type = IIO_INTENSITY,					\
	.indexed = 1,						\
	.channel = (idx),					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),		\
	.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
}

static const struct iio_chan_spec apple_aop_als_channels[] = {
	{
		.type = IIO_LIGHT,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
		.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),
	},
	AOP_ALS_RAW_CHAN(0),
	AOP_ALS_RAW_CHAN(1),
	AOP_ALS_RAW_CHAN(2),
	AOP_ALS_RAW_CHAN(3),
	AOP_ALS_RAW_CHAN(4),
	AOP_ALS_RAW_CHAN(5),
};

/* CT720 without calibration: the normalised clear count */
static const struct iio_chan_spec apple_aop_als_ct720_channels[] = {
	{
		.type = IIO_LIGHT,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) | BIT(IIO_CHAN_INFO_SCALE),
		.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),
	},
	AOP_ALS_RAW_CHAN(0),
	AOP_ALS_RAW_CHAN(1),
	AOP_ALS_RAW_CHAN(2),
	AOP_ALS_RAW_CHAN(3),
};

static int apple_aop_als_write_raw_get_fmt(struct iio_dev *indio_dev,
					   struct iio_chan_spec const *chan, long mask)
{
	return IIO_VAL_INT_PLUS_MICRO;
}

static const struct iio_info apple_aop_als_info = {
	.read_raw = apple_aop_als_read_raw,
	.write_raw = apple_aop_als_write_raw,
	.write_raw_get_fmt = apple_aop_als_write_raw_get_fmt,
};

static int apple_aop_als_identify(struct apple_aop_als *als)
{
	u8 req[8] = { }, name[AOP_ALS_NAME_LEN + 1] = { };
	unsigned int i;
	u32 status;
	int ret;

	put_unaligned_le32(AOP_ALS_PROP_NAME, req + 4);
	ret = apple_aop_call_status(als->service, AOP_GET_PROPERTY, req, sizeof(req),
				    name, AOP_ALS_NAME_LEN, &status);
	if (ret)
		return dev_err_probe(als->dev, ret, "failed to get the sensor name\n");

	dev_dbg(als->dev, "sensor name property, status 0x%x:\n", status);
	print_hex_dump_debug("apple-aop-als: ", DUMP_PREFIX_OFFSET, 16, 1,
			     name, AOP_ALS_NAME_LEN, true);
	if (status)
		return dev_err_probe(als->dev, -EIO, "sensor name rejected: %#x\n", status);

	for (i = 0; i < ARRAY_SIZE(apple_aop_als_sensors); i++) {
		if (!strcmp(name, apple_aop_als_sensors[i].name)) {
			als->sensor = &apple_aop_als_sensors[i];
			dev_dbg(als->dev, "detected %s\n", name);
			return 0;
		}
	}

	dev_warn(als->dev, "unknown sensor \"%s\"\n", name);
	return -ENODEV;
}

static int apple_aop_als_send_calibration(struct apple_aop_als *als, const u8 *blob,
					  size_t len)
{
	u32 status;
	u8 *buf;
	int ret;

	if (!len || len > AOP_ALS_CAL_MAX)
		return -EINVAL;
	/* The CT720's calibration goes in as it always has */
	if (!als->sensor->gain_max && als->sensor->cal_len && len != als->sensor->cal_len)
		return -EINVAL;
	if (als->sensor->num_raw == AOP_ALS_CT721_NUM_CHANNELS &&
	    blob[AOP_ALS_CT721_CAL_CHANNELS] != AOP_ALS_CT721_NUM_CHANNELS)
		return -EINVAL;
	/* The CT709's firmware makes these checks, but does not tell the result */
	if (als->sensor->cal_status &&
	    (len != als->sensor->cal_len ||
	     blob[AOP_ALS_CT709_CAL_CHANNELS] != als->sensor->num_raw))
		return -EINVAL;
	buf = kmalloc(8 + len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	put_unaligned_le32(0, buf);
	put_unaligned_le32(AOP_ALS_PROP_CALIBRATION, buf + 4);
	memcpy(buf + 8, blob, len);

	/* Larger than apple_aop_set_property() takes */
	ret = apple_aop_call_status(als->service, APPLE_AOP_SET_PROPERTY, buf, 8 + len,
				    NULL, 0, &status);
	kfree(buf);
	if (ret)
		return ret;
	if (status && status == als->sensor->cal_status)
		return 0;
	/*
	 * A calibration the firmware did not take leaves the sensor
	 * uncalibrated: the CT720 then runs in test mode (its firmware on the
	 * A12Z answers 0xe00002bc), the others not at all.
	 */
	return status ? -EIO : 0;
}

/*
 * Accept the unit's calibration from device tree or a firmware file, as
 * on Asahi Linux. The source of Apple's calibration on A12 is unknown.
 */
static bool apple_aop_als_calibrate(struct apple_aop_als *als)
{
	const struct firmware *fw;
	const u8 *blob;
	int len, ret;

	blob = of_get_property(als->dev->of_node, "apple,als-calibration", &len);
	if (blob) {
		ret = apple_aop_als_send_calibration(als, blob, len);
		if (!ret) {
			dev_dbg(als->dev, "applied device tree calibration\n");
			return true;
		}
		dev_dbg(als->dev, "device tree calibration not applied: %d\n", ret);
	}

	ret = firmware_request_nowarn(&fw, AOP_ALS_CAL_FIRMWARE, als->dev);
	if (ret)
		return false;

	ret = apple_aop_als_send_calibration(als, fw->data, fw->size);
	if (ret)
		dev_dbg(als->dev, "calibration from %s not applied: %d\n",
			AOP_ALS_CAL_FIRMWARE, ret);
	else
		dev_dbg(als->dev, "applied calibration from %s\n", AOP_ALS_CAL_FIRMWARE);
	release_firmware(fw);
	return !ret;
}

static void apple_aop_als_stop(void *data)
{
	struct apple_aop_als *als = data;
	int ret;

	cancel_delayed_work_sync(&als->idle_work);
	if (als->streaming)
		apple_aop_als_set_u32(als, AOP_ALS_PROP_REPORT_INTERVAL, 0);
	apple_aop_unlisten(als->service);
	cancel_work_sync(&als->gain_work);
	if (als->sensor->num_raw) {
		ret = apple_aop_als_set_u32(als, AOP_ALS_PROP_TEST_MODE, 0);
		if (ret)
			dev_dbg(als->dev, "failed to clear test mode: %d\n", ret);
	}
}

static int apple_aop_als_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct apple_aop_service *service = dev_get_platdata(dev);
	struct apple_aop_als *als;
	struct iio_dev *indio_dev;
	int ret;

	if (!service)
		return -ENODEV;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*als));
	if (!indio_dev)
		return -ENOMEM;
	als = iio_priv(indio_dev);
	als->dev = dev;
	als->service = service;
	als->interval_us = AOP_ALS_DEFAULT_US;
	als->gain_index = AOP_ALS_CT720_GAIN_DEFAULT;
	als->scale_micro = AOP_ALS_CT720_SCALE_MICRO;
	INIT_WORK(&als->gain_work, apple_aop_als_gain_work);
	mutex_init(&als->lock);
	spin_lock_init(&als->sample_lock);
	init_completion(&als->sample_ready);
	INIT_DELAYED_WORK(&als->idle_work, apple_aop_als_idle_work);

	ret = apple_aop_als_identify(als);
	if (ret)
		return ret;

	als->calibrated = apple_aop_als_calibrate(als);
	if (!als->sensor->num_raw && !als->calibrated)
		return dev_err_probe(dev, -ENODEV, "sensor requires calibration\n");

	ret = apple_aop_listen(service, apple_aop_als_report, als);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, apple_aop_als_stop, als);
	if (ret)
		return ret;

	if (als->sensor->num_raw) {
		/* Without calibration the firmware only reports in test mode. */
		ret = apple_aop_als_set_u32(als, AOP_ALS_PROP_TEST_MODE, !als->calibrated);
		if (ret)
			return dev_err_probe(dev, ret, "failed to set test mode\n");

		/* Test mode has just set the reference gain; ask for ours */
		if (als->sensor->gain_max && !als->calibrated) {
			ret = apple_aop_als_set_u32(als, AOP_ALS_PROP_GAIN,
						    BIT(als->gain_index));
			if (ret)
				return dev_err_probe(dev, ret, "failed to set the gain\n");
		}

		if (als->calibrated) {
			/* Disassembly suggests this selects raw rather than scaled channels. */
			ret = apple_aop_als_set_u32(als, AOP_ALS_PROP_RAW_CHANNELS, 1);
			if (ret)
				return dev_err_probe(dev, ret, "failed to select raw channels\n");
		} else {
			dev_dbg(dev, "no calibration, reporting raw counts only\n");
		}
	}

	indio_dev->name = "apple-aop-als";
	indio_dev->info = &apple_aop_als_info;
	indio_dev->channels = apple_aop_als_channels;
	indio_dev->num_channels = 1;
	if (als->sensor->gain_max && !als->calibrated) {
		indio_dev->channels = apple_aop_als_ct720_channels;
		indio_dev->num_channels = ARRAY_SIZE(apple_aop_als_ct720_channels);
	} else if (als->sensor->num_raw) {
		indio_dev->num_channels = 1 + als->sensor->num_raw;
		if (!als->calibrated) {
			indio_dev->channels++;
			indio_dev->num_channels--;
		}
	}
	indio_dev->modes = INDIO_DIRECT_MODE;

	platform_set_drvdata(pdev, als);
	return devm_iio_device_register(dev, indio_dev);
}

/*
 * Stop the reports before sleep and forget that they ran, so the first read
 * after resume programs the report interval again instead of waiting for
 * reports from a stream that did not survive the sleep.
 */
static int apple_aop_als_suspend(struct device *dev)
{
	struct apple_aop_als *als = dev_get_drvdata(dev);
	int ret;

	cancel_delayed_work_sync(&als->idle_work);
	cancel_work_sync(&als->gain_work);

	mutex_lock(&als->lock);
	if (als->streaming) {
		ret = apple_aop_als_set_u32(als, AOP_ALS_PROP_REPORT_INTERVAL, 0);
		if (ret)
			dev_dbg(dev, "failed to stop reports on suspend: %d\n", ret);
		als->streaming = false;
	}
	mutex_unlock(&als->lock);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(apple_aop_als_pm_ops, apple_aop_als_suspend, NULL);

static const struct of_device_id apple_aop_als_of_match[] = {
	{ .compatible = "apple,t8015-aop-als" },
	{ .compatible = "apple,t8020-aop-als" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_aop_als_of_match);

static struct platform_driver apple_aop_als_driver = {
	.driver = {
		.name = "apple-aop-als",
		.of_match_table = apple_aop_als_of_match,
		.pm = pm_sleep_ptr(&apple_aop_als_pm_ops),
	},
	.probe = apple_aop_als_probe,
};
module_platform_driver(apple_aop_als_driver);

MODULE_DESCRIPTION("Apple AOP ambient light sensor driver");
MODULE_LICENSE("Dual MIT/GPL");
MODULE_FIRMWARE(AOP_ALS_CAL_FIRMWARE);
