// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple S8000/S8003 (A9), T8010 (A10) and T8015 (A11) die sensors.
 *
 * The register interface follows iOS's AppleT700XTempSensor ("tempsensor,
 * s8000"): AppleT700XTempSensor_start at 0xfffffff005f1a424 and
 * AppleT700XTempSensor_readQ6 at 0xfffffff005f1b938 in the J71t 20H350
 * kernelcache. The hardware converts with the calibration the boot chain
 * programs; this driver never writes the trim parameters, CTL1/CTL2, the
 * alarm registers or the SoCHOT thresholds.
 *
 * Each sensor accumulates samples between a "start" (CTL0 set, bit 3) and a
 * "freeze" (CTL0 clear, bit 3). A read freezes the accumulator, reads the
 * result word (BK: bit 31 valid, signed Q6 degrees Celsius in the low bits)
 * and the sample count, and starts the next interval, as iOS's timer
 * callback does.
 *
 * The A10 (T8010, "tempsensor,t8010" in the Apple device tree) has the same
 * sensor blocks, matched to the same iOS class, at other offsets: the result
 * registers sit at 0x4000 in each page, and the CPU complex page has 64-bit
 * registers ("reg-64-bit"), which this driver accesses 64 bits wide as iOS
 * does.
 */

#include <linux/bits.h>
#include <linux/io.h>
#include <linux/io-64-nonatomic-lo-hi.h>
#include <linux/jiffies.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

#include "apple_s8003_thermal.h"
#include "thermal_hwmon.h"

#define S8003_CTL0_ENABLE	BIT(0)
#define S8003_CTL0_ACCUMULATE	BIT(3)
#define S8003_BK_VALID		BIT(31)
#define S8003_COUNT_OVERFLOW	BIT(31)
/* Shorter intervals may not have accumulated a sample yet. */
#define S8003_MIN_INTERVAL_MS	100

enum s8003_page {
	S8003_PAGE_SOC,		/* PMGR sensors */
	S8003_PAGE_TCC,		/* ACC sensors */
	S8003_PAGES,
};

/**
 * struct s8003_sensor_desc - one sensor channel
 * @page: register page
 * @ctl_set: CTL0 set register
 * @ctl_clear: CTL0 clear register
 * @bk: result register
 * @count: accumulated sample count
 * @sign_bit: sign bit of the Q6 value (14 for sensor-accuracy 2, else 15)
 */
struct s8003_sensor_desc {
	enum s8003_page page;
	u16 ctl_set;
	u16 ctl_clear;
	u16 bk;
	u16 count;
	u8 sign_bit;
};

/*
 * Sensor IDs are the hardware channels: SOC0..SOC2, then TCC0..TCC2.
 * SOC0, SOC1 and TCC2 have been checked against live readings on J71t,
 * TCC0 and TCC1 on an iPhone 6s Plus (N66), where TCC1 is the hottest of
 * the CPU complex sensors under load. SOC2 never reads valid on the N66
 * and is not exposed.
 */
static const struct s8003_sensor_desc s8003_sensors[] = {
	[0] = { S8003_PAGE_SOC, 0x000, 0x004, 0x018, 0x024, 14 },
	[1] = { S8003_PAGE_SOC, 0x100, 0x104, 0x118, 0x124, 14 },
	[3] = { S8003_PAGE_TCC, 0x000, 0x408, 0x020, 0x038, 15 },
	[4] = { S8003_PAGE_TCC, 0x040, 0x438, 0x060, 0x078, 15 },
	[5] = { S8003_PAGE_TCC, 0x200, 0x468, 0x220, 0x238, 15 },
};

/*
 * The T8010 offsets are the J171 (iPad 7) and D101 (iPhone 7) device trees'
 * sensor-offset-* properties: CTL0 set and clear and the sample count as on
 * the A9, the result (readBK) at 0x4000 + 0x10 per sensor. iOS registers
 * SOC2 with its die temperature controller on the A10, so it is exposed
 * here for that controller; no device tree gives it a thermal zone.
 */
static const struct s8003_sensor_desc t8010_sensors[] = {
	[0] = { S8003_PAGE_SOC, 0x000, 0x004, 0x4000, 0x01c, 14 },
	[1] = { S8003_PAGE_SOC, 0x100, 0x104, 0x4010, 0x11c, 14 },
	[2] = { S8003_PAGE_SOC, 0x200, 0x204, 0x4020, 0x21c, 14 },
	[3] = { S8003_PAGE_TCC, 0x000, 0x408, 0x4000, 0x038, 15 },
	[4] = { S8003_PAGE_TCC, 0x040, 0x438, 0x4010, 0x078, 15 },
	[5] = { S8003_PAGE_TCC, 0x200, 0x468, 0x4020, 0x238, 15 },
};

/*
 * T8015 (A11), D211 ADT tempsensor0..6. The four PMGR channels are
 * 0x200 apart, including their result words. The count comes after the
 * sum at offset 0x20. The ACC registers are still 64 bits wide. All
 * seven channels specify sensor-accuracy 2 (sign bit 14), including ACC.
 */
static const struct s8003_sensor_desc t8015_sensors[] = {
	[0] = { S8003_PAGE_SOC, 0x000, 0x004, 0x4000, 0x020, 14 },
	[1] = { S8003_PAGE_SOC, 0x200, 0x204, 0x4200, 0x220, 14 },
	[2] = { S8003_PAGE_SOC, 0x400, 0x404, 0x4400, 0x420, 14 },
	[3] = { S8003_PAGE_SOC, 0x600, 0x604, 0x4600, 0x620, 14 },
	[4] = { S8003_PAGE_TCC, 0x000, 0x408, 0x4000, 0x038, 14 },
	[5] = { S8003_PAGE_TCC, 0x040, 0x438, 0x4010, 0x078, 14 },
	[6] = { S8003_PAGE_TCC, 0x200, 0x468, 0x4020, 0x238, 14 },
};

/**
 * struct s8003_thermal_data - one SoC's sensor blocks
 * @sensors: sensor channels, indexed by sensor ID; unused IDs have no @bk
 * @num_sensors: number of channel slots, including any unused IDs
 * @tcc_64bit: the CPU complex page has 64-bit registers
 */
struct s8003_thermal_data {
	const struct s8003_sensor_desc *sensors;
	unsigned int num_sensors;
	bool tcc_64bit;
};

static const struct s8003_thermal_data s8003_data = {
	.sensors = s8003_sensors,
	.num_sensors = ARRAY_SIZE(s8003_sensors),
};

static const struct s8003_thermal_data t8010_data = {
	.sensors = t8010_sensors,
	.num_sensors = ARRAY_SIZE(t8010_sensors),
	.tcc_64bit = true,
};

static const struct s8003_thermal_data t8015_data = {
	.sensors = t8015_sensors,
	.num_sensors = ARRAY_SIZE(t8015_sensors),
	.tcc_64bit = true,
};

struct s8003_thermal;

struct s8003_sensor {
	struct s8003_thermal *priv;
	const struct s8003_sensor_desc *desc;
	struct mutex lock;	/* serializes freeze, read and restart */
	unsigned long sampled;	/* jiffies of the last valid sample */
	int temp;		/* millidegrees Celsius */
	bool valid;
};

struct s8003_thermal {
	void __iomem *page[S8003_PAGES];
	bool wide[S8003_PAGES];
	unsigned int num_sensors;
	struct s8003_sensor sensor[] __counted_by(num_sensors);
};

/* The registers' bits are all in the low 32 bits, also on a 64-bit page. */
static u32 s8003_read(struct s8003_thermal *priv, enum s8003_page page,
		      u16 reg)
{
	if (priv->wide[page])
		return lower_32_bits(readq(priv->page[page] + reg));
	return readl(priv->page[page] + reg);
}

static void s8003_write(struct s8003_thermal *priv, enum s8003_page page,
			u16 reg, u32 val)
{
	if (priv->wide[page])
		writeq(val, priv->page[page] + reg);
	else
		writel(val, priv->page[page] + reg);
}

static int s8003_sample(struct s8003_sensor *s)
{
	const struct s8003_sensor_desc *d = s->desc;
	struct s8003_thermal *priv = s->priv;
	u32 ctl, bk, count;
	int temp;

	s8003_write(priv, d->page, d->ctl_clear, S8003_CTL0_ACCUMULATE);
	ctl = s8003_read(priv, d->page, d->ctl_set);
	bk = s8003_read(priv, d->page, d->bk);
	count = s8003_read(priv, d->page, d->count);
	s8003_write(priv, d->page, d->ctl_set, S8003_CTL0_ACCUMULATE);

	if (!(ctl & S8003_CTL0_ENABLE) || !(bk & S8003_BK_VALID) ||
	    !count || (count & S8003_COUNT_OVERFLOW))
		return -EAGAIN;

	temp = sign_extend32(bk, d->sign_bit) * 1000 / 64;
	/*
	 * The last code, as iOS reports it: AppleT700XTempSensor_readQ6 reads
	 * only sensor-offset-readBK. iOS publishes the interval maximum (BK1)
	 * and average as separate "Max:"/"Avg:" sensors, not as the reading.
	 */
	/*
	 * Reject impossible codes; iOS substitutes 30 C instead. Except a
	 * code above 150 C right after a reading of 100 C or more: that is
	 * a sensor at the end of its range (the TCC sensors read 160.8 C
	 * just before an N66 reset itself), so report 150 C and keep the
	 * zone hot instead of failing its reads. A lone high code from a
	 * cool sensor stays an error, so it cannot trip the critical trip.
	 */
	if (temp < -40000)
		return -ERANGE;
	if (temp > 150000) {
		if (!s->valid || s->temp < 100000)
			return -ERANGE;
		temp = 150000;
	}

	s->temp = temp;
	s->sampled = jiffies;
	s->valid = true;
	return 0;
}

/*
 * Sample at most every S8003_MIN_INTERVAL_MS, or, for @fresh, also as soon
 * as the sensor has converted since the last sample: the count register
 * counts the conversions since the accumulator started, so a non-zero
 * count means a newer code. A zero count leaves the accumulator alone, so a
 * fast reader cannot keep restarting it before a conversion completes.
 */
static int s8003_read_temp(struct s8003_sensor *s, int *temp, bool fresh)
{
	const struct s8003_sensor_desc *d = s->desc;
	unsigned long interval = msecs_to_jiffies(S8003_MIN_INTERVAL_MS);
	int ret = 0;

	mutex_lock(&s->lock);
	if (!s->valid || time_after_eq(jiffies, s->sampled + interval) ||
	    (fresh && s8003_read(s->priv, d->page, d->count)))
		ret = s8003_sample(s);
	/* A too-short interval keeps the previous sample if there is one. */
	if (ret == -EAGAIN && s->valid &&
	    time_before(jiffies, s->sampled + 2 * interval))
		ret = 0;
	if (!ret)
		*temp = s->temp;
	mutex_unlock(&s->lock);

	return ret;
}

static int s8003_get_temp(struct thermal_zone_device *tz, int *temp)
{
	return s8003_read_temp(thermal_zone_device_priv(tz), temp, false);
}

/**
 * apple_s8003_thermal_get() - look up a sensor for the die temperature controller
 * @consumer: the controller's device
 * @spec: the sensor's thermal-sensors specifier
 *
 * Links @consumer to the sensor driver, so that it is unbound first.
 *
 * Return: the sensor, or an ERR_PTR(); -EPROBE_DEFER until the sensor
 * driver has bound.
 */
struct s8003_sensor *apple_s8003_thermal_get(struct device *consumer,
					     const struct of_phandle_args *spec)
{
	struct platform_device *pdev;
	struct s8003_thermal *priv;
	struct s8003_sensor *s;

	if (spec->args_count != 1)
		return ERR_PTR(-EINVAL);

	pdev = of_find_device_by_node(spec->np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);
	if (!device_link_add(consumer, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		put_device(&pdev->dev);
		return ERR_PTR(-EINVAL);
	}
	priv = platform_get_drvdata(pdev);
	put_device(&pdev->dev);
	if (!priv)
		return ERR_PTR(-EPROBE_DEFER);

	if (spec->args[0] >= priv->num_sensors)
		return ERR_PTR(-EINVAL);
	s = &priv->sensor[spec->args[0]];
	if (!s->desc)
		return ERR_PTR(-ENODEV);
	return s;
}
EXPORT_SYMBOL_GPL(apple_s8003_thermal_get);

/**
 * apple_s8003_thermal_read() - read a sensor's latest temperature
 * @s: the sensor
 * @temp: the temperature in millidegrees Celsius
 *
 * Samples the sensor again whenever it has converted since the last sample,
 * else returns the last sample.
 *
 * Return: 0, or a negative error code if the sensor has no valid sample.
 */
int apple_s8003_thermal_read(struct s8003_sensor *s, int *temp)
{
	return s8003_read_temp(s, temp, true);
}
EXPORT_SYMBOL_GPL(apple_s8003_thermal_read);

static const struct thermal_zone_device_ops s8003_thermal_ops = {
	.get_temp = s8003_get_temp,
};

static int s8003_thermal_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct s8003_thermal_data *data;
	struct s8003_thermal *priv;
	unsigned int i;
	int ret;

	data = of_device_get_match_data(dev);
	if (!data)
		return -ENODEV;

	priv = devm_kzalloc(dev, struct_size(priv, sensor, data->num_sensors), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->num_sensors = data->num_sensors;
	priv->wide[S8003_PAGE_TCC] = data->tcc_64bit;

	priv->page[S8003_PAGE_SOC] = devm_platform_ioremap_resource_byname(pdev, "soc");
	if (IS_ERR(priv->page[S8003_PAGE_SOC]))
		return PTR_ERR(priv->page[S8003_PAGE_SOC]);
	priv->page[S8003_PAGE_TCC] = devm_platform_ioremap_resource_byname(pdev, "tcc");
	if (IS_ERR(priv->page[S8003_PAGE_TCC]))
		return PTR_ERR(priv->page[S8003_PAGE_TCC]);

	for (i = 0; i < priv->num_sensors; i++) {
		const struct s8003_sensor_desc *d = &data->sensors[i];
		struct s8003_sensor *s = &priv->sensor[i];
		struct thermal_zone_device *tz;

		if (!d->bk)
			continue;

		s->priv = priv;
		s->desc = d;
		ret = devm_mutex_init(dev, &s->lock);
		if (ret)
			return ret;

		/* Enable conversion and start accumulating, as iOS does. */
		s8003_write(priv, d->page, d->ctl_set,
			    S8003_CTL0_ENABLE | S8003_CTL0_ACCUMULATE);

		tz = devm_thermal_of_zone_register(dev, i, s, &s8003_thermal_ops);
		if (IS_ERR(tz)) {
			if (PTR_ERR(tz) == -ENODEV)
				continue;
			return dev_err_probe(dev, PTR_ERR(tz),
					     "failed to register sensor %u\n", i);
		}

		ret = devm_thermal_add_hwmon_sysfs(dev, tz);
		if (ret)
			dev_warn(dev, "failed to add hwmon for sensor %u: %d\n",
				 i, ret);
	}

	platform_set_drvdata(pdev, priv);
	return 0;
}

static const struct of_device_id s8003_thermal_of_match[] = {
	{ .compatible = "apple,s8003-thermal", .data = &s8003_data },
	{ .compatible = "apple,t8010-thermal", .data = &t8010_data },
	{ .compatible = "apple,t8015-thermal", .data = &t8015_data },
	{ }
};
MODULE_DEVICE_TABLE(of, s8003_thermal_of_match);

static struct platform_driver s8003_thermal_driver = {
	.probe = s8003_thermal_probe,
	.driver = {
		.name = "apple-s8003-thermal",
		.of_match_table = s8003_thermal_of_match,
	},
};
module_platform_driver(s8003_thermal_driver);

MODULE_DESCRIPTION("Apple A9, A10 and A11 on-die temperature sensors");
MODULE_AUTHOR("Berkay Kösebay <brkosebay@users.noreply.github.com>");
MODULE_LICENSE("GPL");
