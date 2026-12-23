// SPDX-License-Identifier: GPL-2.0-only

#include <linux/device.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/rtc.h>

/*
 * iOS 8.4.1 (12H321), AppleD1946PMU at 0x80ecd970 and
 * AppleD1946PMURTC at 0x80ed0e7c: a four-byte seconds counter and
 * a four-byte calendar offset in seconds.  The fractional part of the
 * offset does not change the whole seconds reported here.
 */
#define D1946_RTC_COUNTER		0x5d
#define D1946_RTC_OFFSET_SECONDS	0xa4
#define D1946_RTC_COUNTER_RETRIES	3

static int apple_d1946_rtc_read_counter(struct regmap *map, u32 *seconds)
{
	__le32 previous, sample;
	int ret, i;

	ret = regmap_bulk_read(map, D1946_RTC_COUNTER, &previous,
			       sizeof(previous));
	if (ret)
		return ret;

	/* Like iOS, accept the counter only after two matching reads. */
	for (i = 0; i < D1946_RTC_COUNTER_RETRIES; i++) {
		ret = regmap_bulk_read(map, D1946_RTC_COUNTER, &sample,
				       sizeof(sample));
		if (ret)
			return ret;

		if (previous == sample) {
			*seconds = le32_to_cpu(sample);
			return 0;
		}

		previous = sample;
	}

	return -EIO;
}

static int apple_d1946_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct regmap *map = dev_get_drvdata(dev);
	__le32 offset_seconds;
	u32 offset, seconds;
	int ret;

	ret = regmap_bulk_read(map, D1946_RTC_OFFSET_SECONDS, &offset_seconds,
			       sizeof(offset_seconds));
	if (ret)
		return ret;

	/* An unset offset reads as all zeroes or all ones. */
	offset = le32_to_cpu(offset_seconds);
	if (!offset || offset == U32_MAX) {
		dev_warn_once(dev, "calendar offset %#x is not set\n", offset);
		return -EINVAL;
	}

	ret = apple_d1946_rtc_read_counter(map, &seconds);
	if (ret)
		return ret;

	/* The iOS calendar routine at 0x80ed1498 returns 32-bit seconds. */
	rtc_time64_to_tm((u32)(seconds + offset), tm);

	return 0;
}

static const struct rtc_class_ops apple_d1946_rtc_ops = {
	.read_time = apple_d1946_rtc_read_time,
};

static int apple_d1946_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rtc_device *rtc;
	struct regmap *map;

	map = dev_get_regmap(dev->parent, NULL);
	if (!map)
		return -ENODEV;

	platform_set_drvdata(pdev, map);

	rtc = devm_rtc_allocate_device(dev);
	if (IS_ERR(rtc))
		return PTR_ERR(rtc);

	rtc->ops = &apple_d1946_rtc_ops;
	rtc->range_max = U32_MAX;

	return devm_rtc_register_device(rtc);
}

static const struct of_device_id apple_d1946_rtc_of_match[] = {
	{ .compatible = "apple,pmu-d1946-rtc" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_d1946_rtc_of_match);

static struct platform_driver apple_d1946_rtc_driver = {
	.probe = apple_d1946_rtc_probe,
	.driver = {
		.name = "apple-d1946-rtc",
		.of_match_table = apple_d1946_rtc_of_match,
	},
};
module_platform_driver(apple_d1946_rtc_driver);

MODULE_DESCRIPTION("Apple D1946 PMU RTC driver");
MODULE_LICENSE("GPL");
