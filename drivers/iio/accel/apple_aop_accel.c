// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Accelerometer served by the Apple Always-On Processor (AOP)
 *
 * The AOP firmware samples the accelerometer itself and, once its batch, raw
 * and report intervals are set (EPIC set-property tags 0x16, 0x5c and 0, in
 * that order, as iPadOS does), sends one motion report (EPIC subtype 0xc2)
 * per report interval:
 *
 *   0  u32 sequence
 *   4  u16 reserved
 *   6  s32 x, y, z in 1/65536 g
 *  18  u32 timestamp
 *
 * Both take the unit's factory calibration first; the S8000's firmware sends
 * no reports without it. The T8010's firmware reports in the device frame
 * (x right, y up, z out of the screen; +1 g opposite to gravity), the S8000's
 * in the sensor's frame; the board's mount-matrix maps it.
 */

#include <linux/completion.h>
#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/kfifo_buf.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/soc/apple/aop.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define AOP_PROP_REPORT_INTERVAL	0x00
#define AOP_PROP_BATCH_INTERVAL		0x16
#define AOP_PROP_RAW_INTERVAL		0x5c

#define AOP_REPORT_MOTION		0xc2
#define AOP_MOTION_LEN			22
#define AOP_MOTION_XYZ			6

#define AOP_ACCEL_DEFAULT_US		100000	/* 10 Hz */
#define AOP_ACCEL_MIN_US		10000	/* 100 Hz */
#define AOP_ACCEL_MAX_US		1000000	/* 1 Hz */
#define AOP_ACCEL_IDLE_MS		2000

/* 9.80665 m/s^2 / 65536 */
#define AOP_ACCEL_SCALE_NANO		149637

struct apple_aop_accel_hw {
	/* No separate raw sample stream (raw interval 0) */
	bool no_raw_stream;
};

struct apple_aop_accel {
	struct device *dev;
	const struct apple_aop_accel_hw *hw;
	const struct apple_aop_service *service;
	struct iio_mount_matrix orientation;

	struct mutex lock; /* interval, streaming, buffer_active */
	u32 interval_us;
	bool streaming;
	bool buffer_active;
	struct delayed_work idle_work;

	spinlock_t sample_lock; /* sample, have_sample */
	s32 sample[3];
	bool have_sample;
	struct completion sample_ready;

	IIO_DECLARE_BUFFER_WITH_TS(s32, scan, 3);
};

static int apple_aop_accel_set_property(struct apple_aop_accel *accel, u32 tag, u32 value)
{
	__le32 le = cpu_to_le32(value);

	return apple_aop_set_property(accel->service, tag, &le, sizeof(le));
}

static int apple_aop_accel_set_interval(struct apple_aop_accel *accel, u32 interval_us)
{
	static const u32 tags[] = {
		AOP_PROP_BATCH_INTERVAL, AOP_PROP_RAW_INTERVAL, AOP_PROP_REPORT_INTERVAL,
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(tags); i++) {
		ret = apple_aop_accel_set_property(accel, tags[i],
						   tags[i] == AOP_PROP_RAW_INTERVAL &&
						   accel->hw->no_raw_stream ? 0 : interval_us);
		if (ret)
			return ret;
	}
	accel->interval_us = interval_us;
	accel->streaming = true;
	return 0;
}

static void apple_aop_accel_stop_streaming(struct apple_aop_accel *accel)
{
	unsigned long flags;

	apple_aop_accel_set_property(accel, AOP_PROP_REPORT_INTERVAL, 0);
	accel->streaming = false;
	spin_lock_irqsave(&accel->sample_lock, flags);
	accel->have_sample = false;
	reinit_completion(&accel->sample_ready);
	spin_unlock_irqrestore(&accel->sample_lock, flags);
}

static void apple_aop_accel_idle_work(struct work_struct *work)
{
	struct apple_aop_accel *accel = container_of(work, struct apple_aop_accel,
						     idle_work.work);

	mutex_lock(&accel->lock);
	if (!accel->buffer_active && accel->streaming)
		apple_aop_accel_stop_streaming(accel);
	mutex_unlock(&accel->lock);
}

static int apple_aop_accel_ensure_sample(struct apple_aop_accel *accel)
{
	unsigned long flags;
	bool need_wait = false;
	unsigned int wait_ms;
	int ret = 0;

	mutex_lock(&accel->lock);
	wait_ms = max(500U, 2 * (accel->interval_us / USEC_PER_MSEC));
	if (!accel->streaming) {
		spin_lock_irqsave(&accel->sample_lock, flags);
		accel->have_sample = false;
		reinit_completion(&accel->sample_ready);
		spin_unlock_irqrestore(&accel->sample_lock, flags);

		ret = apple_aop_accel_set_interval(accel, accel->interval_us);
		if (ret) {
			mutex_unlock(&accel->lock);
			return ret;
		}
		need_wait = true;
	} else {
		spin_lock_irqsave(&accel->sample_lock, flags);
		need_wait = !accel->have_sample;
		spin_unlock_irqrestore(&accel->sample_lock, flags);
	}
	if (!accel->buffer_active)
		mod_delayed_work(system_dfl_wq, &accel->idle_work,
				 msecs_to_jiffies(AOP_ACCEL_IDLE_MS));
	mutex_unlock(&accel->lock);

	if (need_wait) {
		long rem = wait_for_completion_interruptible_timeout(
				&accel->sample_ready, msecs_to_jiffies(wait_ms));
		if (rem < 0)
			return rem;
		if (!rem)
			return -EAGAIN;
	}

	return 0;
}

static void apple_aop_accel_report(void *cookie, u16 subtype, const void *data, size_t len)
{
	struct iio_dev *indio_dev = cookie;
	struct apple_aop_accel *accel = iio_priv(indio_dev);
	unsigned long flags;
	int i;

	if (subtype != AOP_REPORT_MOTION || len < AOP_MOTION_LEN)
		return;

	spin_lock_irqsave(&accel->sample_lock, flags);
	for (i = 0; i < 3; i++)
		accel->sample[i] = get_unaligned_le32(data + AOP_MOTION_XYZ + 4 * i);
	accel->have_sample = true;
	complete_all(&accel->sample_ready);
	spin_unlock_irqrestore(&accel->sample_lock, flags);

	if (iio_buffer_enabled(indio_dev)) {
		memcpy(accel->scan, accel->sample, sizeof(accel->sample));
		iio_push_to_buffers_with_ts(indio_dev, accel->scan, sizeof(accel->scan),
					    iio_get_time_ns(indio_dev));
	}
}

static int apple_aop_accel_read_raw(struct iio_dev *indio_dev,
				    struct iio_chan_spec const *chan,
				    int *val, int *val2, long mask)
{
	struct apple_aop_accel *accel = iio_priv(indio_dev);
	unsigned long flags;
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = apple_aop_accel_ensure_sample(accel);
		if (ret)
			return ret;
		spin_lock_irqsave(&accel->sample_lock, flags);
		*val = accel->sample[chan->scan_index];
		ret = accel->have_sample ? IIO_VAL_INT : -EAGAIN;
		spin_unlock_irqrestore(&accel->sample_lock, flags);
		return ret;
	case IIO_CHAN_INFO_SCALE:
		*val = 0;
		*val2 = AOP_ACCEL_SCALE_NANO;
		return IIO_VAL_INT_PLUS_NANO;
	case IIO_CHAN_INFO_SAMP_FREQ:
		mutex_lock(&accel->lock);
		*val = USEC_PER_SEC / accel->interval_us;
		*val2 = (u64)(USEC_PER_SEC % accel->interval_us) * USEC_PER_SEC /
			accel->interval_us;
		mutex_unlock(&accel->lock);
		return IIO_VAL_INT_PLUS_MICRO;
	default:
		return -EINVAL;
	}
}

static int apple_aop_accel_write_raw(struct iio_dev *indio_dev,
				     struct iio_chan_spec const *chan,
				     int val, int val2, long mask)
{
	struct apple_aop_accel *accel = iio_priv(indio_dev);
	u64 micro_hz;
	u32 interval;
	int ret;

	if (mask != IIO_CHAN_INFO_SAMP_FREQ)
		return -EINVAL;
	if (val < 0 || val2 < 0)
		return -EINVAL;

	micro_hz = (u64)val * USEC_PER_SEC + val2;
	if (!micro_hz)
		return -EINVAL;
	interval = clamp_t(u64, div64_u64((u64)USEC_PER_SEC * USEC_PER_SEC, micro_hz),
			   AOP_ACCEL_MIN_US, AOP_ACCEL_MAX_US);

	mutex_lock(&accel->lock);
	if (accel->streaming) {
		ret = apple_aop_accel_set_interval(accel, interval);
	} else {
		accel->interval_us = interval;
		ret = 0;
	}
	mutex_unlock(&accel->lock);
	return ret;
}

static const struct iio_mount_matrix *
apple_aop_accel_get_mount_matrix(const struct iio_dev *indio_dev,
				 const struct iio_chan_spec *chan)
{
	struct apple_aop_accel *accel = iio_priv(indio_dev);

	return &accel->orientation;
}

static const struct iio_chan_spec_ext_info apple_aop_accel_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_TYPE, apple_aop_accel_get_mount_matrix),
	{ }
};

#define APPLE_AOP_ACCEL_CHANNEL(axis, index) {				\
	.type = IIO_ACCEL,						\
	.modified = 1,							\
	.channel2 = IIO_MOD_##axis,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	.scan_index = index,						\
	.scan_type = {							\
		.sign = 's',						\
		.realbits = 32,						\
		.storagebits = 32,					\
		.endianness = IIO_CPU,					\
	},								\
	.ext_info = apple_aop_accel_ext_info,				\
}

/* Firmware reports always contain all three axes. */
static const unsigned long apple_aop_accel_scan_masks[] = { GENMASK(2, 0), 0 };

static const struct iio_chan_spec apple_aop_accel_channels[] = {
	APPLE_AOP_ACCEL_CHANNEL(X, 0),
	APPLE_AOP_ACCEL_CHANNEL(Y, 1),
	APPLE_AOP_ACCEL_CHANNEL(Z, 2),
	IIO_CHAN_SOFT_TIMESTAMP(3),
};

static const struct iio_info apple_aop_accel_info = {
	.read_raw = apple_aop_accel_read_raw,
	.write_raw = apple_aop_accel_write_raw,
};

/* Offset at low temperature, sensitivity (either), interrupt calibration */
static const struct apple_aop_calibration apple_aop_accel_calibration[] = {
	{ "apple,low-temp-accel-offset", 0x1a, 1 },
	{ "apple,accel-sensitivity-calibration", 0x0b, 2 },
	{ "apple,accel-range-sensitivity-cal", 0x27, 2 },
	{ "apple,accel-interrupt-calibration", 0x19, 3 },
};

static int apple_aop_accel_buffer_postenable(struct iio_dev *indio_dev)
{
	struct apple_aop_accel *accel = iio_priv(indio_dev);
	int ret = 0;

	mutex_lock(&accel->lock);
	accel->buffer_active = true;
	cancel_delayed_work(&accel->idle_work);
	if (!accel->streaming)
		ret = apple_aop_accel_set_interval(accel, accel->interval_us);
	if (ret)
		accel->buffer_active = false;
	mutex_unlock(&accel->lock);
	return ret;
}

static int apple_aop_accel_buffer_predisable(struct iio_dev *indio_dev)
{
	struct apple_aop_accel *accel = iio_priv(indio_dev);

	mutex_lock(&accel->lock);
	accel->buffer_active = false;
	if (accel->streaming)
		apple_aop_accel_stop_streaming(accel);
	mutex_unlock(&accel->lock);
	return 0;
}

static const struct iio_buffer_setup_ops apple_aop_accel_buffer_ops = {
	.postenable = apple_aop_accel_buffer_postenable,
	.predisable = apple_aop_accel_buffer_predisable,
};

static void apple_aop_accel_stop(void *data)
{
	struct apple_aop_accel *accel = data;

	cancel_delayed_work_sync(&accel->idle_work);
	mutex_lock(&accel->lock);
	if (accel->streaming)
		apple_aop_accel_stop_streaming(accel);
	mutex_unlock(&accel->lock);
	apple_aop_unlisten(accel->service);
}

static int apple_aop_accel_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct apple_aop_service *service = dev_get_platdata(dev);
	struct apple_aop_accel *accel;
	struct iio_dev *indio_dev;
	int ret;

	if (!service)
		return -ENODEV;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*accel));
	if (!indio_dev)
		return -ENOMEM;
	accel = iio_priv(indio_dev);
	accel->dev = dev;
	accel->hw = device_get_match_data(dev);
	accel->service = service;
	accel->interval_us = AOP_ACCEL_DEFAULT_US;
	mutex_init(&accel->lock);
	spin_lock_init(&accel->sample_lock);
	init_completion(&accel->sample_ready);
	INIT_DELAYED_WORK(&accel->idle_work, apple_aop_accel_idle_work);

	ret = iio_read_mount_matrix(dev, &accel->orientation);
	if (ret)
		return ret;

	indio_dev->name = "apple-aop-accel";
	indio_dev->info = &apple_aop_accel_info;
	indio_dev->available_scan_masks = apple_aop_accel_scan_masks;
	indio_dev->channels = apple_aop_accel_channels;
	indio_dev->num_channels = ARRAY_SIZE(apple_aop_accel_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;

	ret = devm_iio_kfifo_buffer_setup(dev, indio_dev, &apple_aop_accel_buffer_ops);
	if (ret)
		return ret;

	ret = apple_aop_listen(service, apple_aop_accel_report, indio_dev);
	if (ret)
		return ret;

	/*
	 * Without the calibration state the S8000's firmware stays silent; the
	 * T8010's reports anyway, so carry on either way.
	 */
	ret = apple_aop_calibrate(service, dev, apple_aop_accel_calibration,
				  ARRAY_SIZE(apple_aop_accel_calibration));
	if (ret)
		dev_warn(dev, "calibration state not set: %d\n", ret);

	ret = devm_add_action_or_reset(dev, apple_aop_accel_stop, accel);
	if (ret)
		return ret;

	return devm_iio_device_register(dev, indio_dev);
}

static const struct apple_aop_accel_hw apple_aop_accel_s8000 = {
	.no_raw_stream = true,
};

static const struct apple_aop_accel_hw apple_aop_accel_t8010 = { };

static const struct of_device_id apple_aop_accel_of_match[] = {
	{ .compatible = "apple,s8000-aop-accel", .data = &apple_aop_accel_s8000 },
	{ .compatible = "apple,t8010-aop-accel", .data = &apple_aop_accel_t8010 },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_aop_accel_of_match);

static struct platform_driver apple_aop_accel_driver = {
	.driver = {
		.name = "apple-aop-accel",
		.of_match_table = apple_aop_accel_of_match,
	},
	.probe = apple_aop_accel_probe,
};
module_platform_driver(apple_aop_accel_driver);

MODULE_AUTHOR("Henrik Klee <henrik@goat-code.com>");
MODULE_DESCRIPTION("Apple AOP accelerometer driver");
MODULE_LICENSE("Dual MIT/GPL");
