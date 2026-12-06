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

#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/kfifo_buf.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/soc/apple/aop.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>

#define AOP_REPORT_MOTION		0xc2
#define AOP_MOTION_LEN			22
#define AOP_MOTION_XYZ			6

#define AOP_ACCEL_DEFAULT_US		100000	/* 10 Hz */
#define AOP_ACCEL_MIN_US		10000	/* 100 Hz */
#define AOP_ACCEL_MAX_US		1000000	/* 1 Hz */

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
	struct apple_aop_stream stream;

	s32 sample[3];

	IIO_DECLARE_BUFFER_WITH_TS(s32, scan, 3);
};

static void apple_aop_accel_report(void *cookie, u16 subtype, const void *data, size_t len)
{
	struct iio_dev *indio_dev = cookie;
	struct apple_aop_accel *accel = iio_priv(indio_dev);
	unsigned long flags;
	s32 sample[3];
	int i;

	if (subtype != AOP_REPORT_MOTION || len < AOP_MOTION_LEN)
		return;

	for (i = 0; i < 3; i++)
		sample[i] = get_unaligned_le32(data + AOP_MOTION_XYZ + 4 * i);

	spin_lock_irqsave(&accel->stream.sample_lock, flags);
	memcpy(accel->sample, sample, sizeof(sample));
	apple_aop_stream_sample_ready(&accel->stream);
	spin_unlock_irqrestore(&accel->stream.sample_lock, flags);

	if (apple_aop_stream_push_begin(&accel->stream)) {
		memcpy(accel->scan, sample, sizeof(sample));
		iio_push_to_buffers_with_ts(indio_dev, accel->scan, sizeof(accel->scan),
					    iio_get_time_ns(indio_dev));
		apple_aop_stream_push_end(&accel->stream);
	}
}

static int apple_aop_accel_read_raw(struct iio_dev *indio_dev,
				    struct iio_chan_spec const *chan,
				    int *val, int *val2, long mask)
{
	struct apple_aop_accel *accel = iio_priv(indio_dev);
	unsigned long flags;
	u32 interval_us;
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = apple_aop_stream_sample_get(&accel->stream);
		if (ret)
			return ret;
		spin_lock_irqsave(&accel->stream.sample_lock, flags);
		*val = accel->sample[chan->scan_index];
		ret = accel->stream.have_sample ? IIO_VAL_INT : -EAGAIN;
		spin_unlock_irqrestore(&accel->stream.sample_lock, flags);
		apple_aop_stream_sample_put(&accel->stream);
		return ret;
	case IIO_CHAN_INFO_SCALE:
		*val = 0;
		*val2 = AOP_ACCEL_SCALE_NANO;
		return IIO_VAL_INT_PLUS_NANO;
	case IIO_CHAN_INFO_SAMP_FREQ:
		interval_us = apple_aop_stream_get_interval(&accel->stream);
		*val = USEC_PER_SEC / interval_us;
		*val2 = (u64)(USEC_PER_SEC % interval_us) * USEC_PER_SEC / interval_us;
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

	if (mask != IIO_CHAN_INFO_SAMP_FREQ)
		return -EINVAL;
	if (val < 0 || val2 < 0)
		return -EINVAL;

	micro_hz = (u64)val * USEC_PER_SEC + val2;
	if (!micro_hz)
		return -EINVAL;
	interval = clamp_t(u64, div64_u64((u64)USEC_PER_SEC * USEC_PER_SEC, micro_hz),
			   AOP_ACCEL_MIN_US, AOP_ACCEL_MAX_US);

	return apple_aop_stream_set_interval(&accel->stream, interval);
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

	return apple_aop_stream_buffer_enable(&accel->stream);
}

static int apple_aop_accel_buffer_predisable(struct iio_dev *indio_dev)
{
	struct apple_aop_accel *accel = iio_priv(indio_dev);

	apple_aop_stream_buffer_disable(&accel->stream);
	return 0;
}

static const struct iio_buffer_setup_ops apple_aop_accel_buffer_ops = {
	.postenable = apple_aop_accel_buffer_postenable,
	.predisable = apple_aop_accel_buffer_predisable,
};

static void apple_aop_accel_stop(void *data)
{
	struct apple_aop_accel *accel = data;

	apple_aop_stream_stop(&accel->stream);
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
	apple_aop_stream_init(&accel->stream, service, AOP_ACCEL_DEFAULT_US,
			      !accel->hw->no_raw_stream);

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

	platform_set_drvdata(pdev, accel);
	return devm_iio_device_register(dev, indio_dev);
}

static int apple_aop_accel_suspend(struct device *dev)
{
	struct apple_aop_accel *accel = dev_get_drvdata(dev);

	apple_aop_stream_suspend(&accel->stream);
	return 0;
}

static int apple_aop_accel_resume(struct device *dev)
{
	struct apple_aop_accel *accel = dev_get_drvdata(dev);

	apple_aop_stream_resume(&accel->stream);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(apple_aop_accel_pm_ops,
				apple_aop_accel_suspend,
				apple_aop_accel_resume);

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
		.pm = pm_sleep_ptr(&apple_aop_accel_pm_ops),
	},
	.probe = apple_aop_accel_probe,
};
module_platform_driver(apple_aop_accel_driver);

MODULE_AUTHOR("Henrik Klee <henrik@goat-code.com>");
MODULE_DESCRIPTION("Apple AOP accelerometer driver");
MODULE_LICENSE("Dual MIT/GPL");
