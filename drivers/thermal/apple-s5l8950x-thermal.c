// SPDX-License-Identifier: GPL-2.0-only
/* Apple A6 PMGR die windows and DVFM SCC thermometers. */
#include <linux/hwmon.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#include "apple-s5l8950x-thermal.h"

#define BANK_STRIDE	0x40
#define CTL0		0x00
#define ENABLE		BIT(0)
#define STATS		BIT(4)
#define BK		0x10
#define BK1		0x14
#define SUM		0x18
#define CNT		0x1c
#define SCC_CAL		0x1600
#define SCC_RESULT(n)	(0x1684 + 4 * (n))
#define WINDOW_MS	4000

struct apple_die_bank {
	struct apple_die *die;
	void __iomem *base;
	u32 saved_ctl;
	s32 count, sum;
	s16 maximum;
	unsigned long expires;
};

struct apple_die {
	struct regmap *pmgr;
	struct mutex lock;	/* serializes bank snapshots against readers and PM */
	struct delayed_work work;
	struct apple_die_bank banks[2];
	bool running;
};

static const char * const labels[] = {
	"TH0h", "TH1h", "TH2h", "TH3h", "TH4h", "TH5h", "TH6h", "TH7h",
};

static void apple_die_sample(struct work_struct *work)
{
	struct apple_die *die = container_of(to_delayed_work(work), struct apple_die, work);
	unsigned long interval = msecs_to_jiffies(WINDOW_MS);
	unsigned int i;

	guard(mutex)(&die->lock);
	for (i = 0; i < ARRAY_SIZE(die->banks); i++) {
		struct apple_die_bank *b = &die->banks[i];
		u32 ctl = readl(b->base + CTL0);

		/* Freeze both statistics from the same interval. */
		writel(ctl & ~STATS, b->base + CTL0);
		b->count = (ctl & ENABLE) && (ctl & STATS) ? (s32)readl(b->base + CNT) : 0;
		b->sum = readl(b->base + SUM);
		b->maximum = (s32)readl(b->base + BK1) >> 16;
		writel(ctl | ENABLE | STATS, b->base + CTL0);
		b->expires = jiffies + interval;
	}
	schedule_delayed_work(&die->work, interval);
}

/* BK tracks the latest conversion independently of the statistics window. */
int apple_die_bank_read(struct apple_die_bank *b, int *mc)
{
	u32 raw;

	guard(mutex)(&b->die->lock);
	if (!b->die->running || !(readl(b->base + CTL0) & ENABLE))
		return -EAGAIN;
	raw = (u16)readl(b->base + BK);
	if (!raw && !readl(b->base + CNT))
		return -EAGAIN;
	*mc = raw * 1000 / 64;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_die_bank_read);

struct apple_die_bank *apple_die_bank_get(struct device *consumer,
					  const struct of_phandle_args *spec)
{
	struct platform_device *pdev;
	struct apple_die *die;

	if (!of_device_is_compatible(spec->np, "apple,s5l8950x-thermal") ||
	    spec->args_count != 1 || (spec->args[0] != 0 && spec->args[0] != 3))
		return ERR_PTR(-EINVAL);

	pdev = of_find_device_by_node(spec->np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);
	if (!device_link_add(consumer, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		put_device(&pdev->dev);
		return ERR_PTR(-EINVAL);
	}
	die = platform_get_drvdata(pdev);
	put_device(&pdev->dev);
	return die ? &die->banks[spec->args[0] / 3] : ERR_PTR(-EPROBE_DEFER);
}
EXPORT_SYMBOL_GPL(apple_die_bank_get);

static int apple_die_scc(struct apple_die *die, unsigned int index, long *val)
{
	unsigned int cal, result;
	int k, ret;

	ret = regmap_read(die->pmgr, SCC_CAL, &cal);
	if (ret)
		return ret;
	ret = regmap_read(die->pmgr, SCC_RESULT(index), &result);
	if (ret)
		return ret;
	if (!(result & BIT(31)))
		return -ENODATA;

	k = (cal >> (14 + 7 * index)) & 127;
	k = 59 - ((59 - k) & 127);
	*val = (11801 * ((int)(result & 255) + k) - 441580) / 10;
	return 0;
}

static int apple_die_read(struct device *dev, enum hwmon_sensor_types type,
			  u32 attr, int channel, long *val)
{
	struct apple_die *die = dev_get_drvdata(dev);
	struct apple_die_bank *b;
	s64 mc;
	int ret, latest;

	if (channel < 6 && channel % 3 == 0) {
		ret = apple_die_bank_read(&die->banks[channel / 3], &latest);
		if (!ret)
			*val = latest;
		return ret;
	}

	guard(mutex)(&die->lock);
	if (!die->running)
		return -ENODATA;
	if (channel >= 6)
		return apple_die_scc(die, channel - 6, val);

	b = &die->banks[channel / 3];
	if (b->count <= 0 || time_after(jiffies, b->expires))
		return -ENODATA;
	mc = channel % 3 == 1 ? b->sum / b->count : b->maximum;
	mc = div_s64(mc * 1000, 64);
	if (mc < INT_MIN || mc > INT_MAX)
		return -ERANGE;
	*val = mc;
	return 0;
}

static umode_t apple_die_visible(const void *data, enum hwmon_sensor_types type,
				 u32 attr, int channel)
{
	return type == hwmon_temp ? 0444 : 0;
}

static int apple_die_label(struct device *dev, enum hwmon_sensor_types type,
			   u32 attr, int channel, const char **str)
{
	*str = labels[channel];
	return 0;
}

#define TEMP_ATTRS (HWMON_T_INPUT | HWMON_T_LABEL)
static const struct hwmon_channel_info * const apple_die_channels[] = {
	HWMON_CHANNEL_INFO(chip, HWMON_C_REGISTER_TZ),
	HWMON_CHANNEL_INFO(temp, TEMP_ATTRS, TEMP_ATTRS, TEMP_ATTRS, TEMP_ATTRS,
			   TEMP_ATTRS, TEMP_ATTRS, TEMP_ATTRS, TEMP_ATTRS),
	NULL
};

static const struct hwmon_ops apple_die_ops = {
	.is_visible = apple_die_visible,
	.read = apple_die_read,
	.read_string = apple_die_label,
};

static const struct hwmon_chip_info apple_die_chip = {
	.ops = &apple_die_ops,
	.info = apple_die_channels,
};

static int apple_die_start(struct device *dev)
{
	struct apple_die *die = dev_get_drvdata(dev);
	unsigned int i;

	guard(mutex)(&die->lock);
	for (i = 0; i < ARRAY_SIZE(die->banks); i++) {
		struct apple_die_bank *b = &die->banks[i];

		b->saved_ctl = readl(b->base + CTL0);
		writel((b->saved_ctl | ENABLE) & ~STATS, b->base + CTL0);
		writel(b->saved_ctl | ENABLE | STATS, b->base + CTL0);
		b->count = 0;
	}
	die->running = true;
	schedule_delayed_work(&die->work, msecs_to_jiffies(WINDOW_MS));
	return 0;
}

static int apple_die_stop(struct device *dev)
{
	struct apple_die *die = dev_get_drvdata(dev);
	unsigned int i;

	cancel_delayed_work_sync(&die->work);
	guard(mutex)(&die->lock);
	if (die->running)
		for (i = 0; i < ARRAY_SIZE(die->banks); i++)
			writel(die->banks[i].saved_ctl, die->banks[i].base + CTL0);
	die->running = false;
	return 0;
}

static void apple_die_cleanup(void *dev)
{
	apple_die_stop(dev);
}

static int apple_die_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev, *hwmon;
	struct apple_die *die;
	void __iomem *base;
	unsigned int i;
	int ret;

	die = devm_kzalloc(dev, sizeof(*die), GFP_KERNEL);
	if (!die)
		return -ENOMEM;
	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);
	die->pmgr = syscon_regmap_lookup_by_phandle(dev->of_node, "apple,pmgr");
	if (IS_ERR(die->pmgr))
		return dev_err_probe(dev, PTR_ERR(die->pmgr), "PMGR syscon\n");

	for (i = 0; i < ARRAY_SIZE(die->banks); i++) {
		die->banks[i].die = die;
		die->banks[i].base = base + i * BANK_STRIDE;
	}
	mutex_init(&die->lock);
	INIT_DELAYED_WORK(&die->work, apple_die_sample);
	platform_set_drvdata(pdev, die);
	apple_die_start(dev);
	ret = devm_add_action_or_reset(dev, apple_die_cleanup, dev);
	if (ret)
		return ret;
	hwmon = devm_hwmon_device_register_with_info(dev, "s5l8950x_die", die,
						     &apple_die_chip, NULL);
	return PTR_ERR_OR_ZERO(hwmon);
}

static DEFINE_SIMPLE_DEV_PM_OPS(apple_die_pm, apple_die_stop, apple_die_start);
static const struct of_device_id apple_die_match[] = {
	{ .compatible = "apple,s5l8950x-thermal" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_die_match);

static struct platform_driver apple_die_driver = {
	.probe = apple_die_probe,
	.driver = {
		.name = "apple-s5l8950x-thermal",
		.of_match_table = apple_die_match,
		.pm = pm_sleep_ptr(&apple_die_pm),
	},
};
module_platform_driver(apple_die_driver);

MODULE_DESCRIPTION("Apple S5L8950X PMGR thermal sensors");
MODULE_LICENSE("GPL");
