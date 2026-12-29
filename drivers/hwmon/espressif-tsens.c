// SPDX-License-Identifier: GPL-2.0-only
/* Espressif on-chip temperature sensor. */

#include <linux/bitfield.h>
#include <linux/hwmon.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/espressif/esp32p4-analog.h>

#define ESP32S31_MODEM_SYSCON_CLK	0x20109c04
#define ESP32S31_MODEM_LPCON_CLK	0x2010f018
#define ESP32S31_ANA_I2C		0x20111800
#define MODEM_I2C_CLK_EN		BIT(2)
#define MODEM_I2C_CLK_160M		BIT(12)
#define REGI2C_BUSY			BIT(25)
#define REGI2C_WRITE			BIT(24)
#define REGI2C_PERIF_ID			0x69
#define REGI2C_PERIF_SEL			BIT(9)
#define REGI2C_CONF1			0x1c
#define REGI2C_CONF2			0x20
#define REGI2C_TSENS_DAC			0x06
#define REGI2C_TSENS_ENABLE		0x07
#define TSENS_CTRL			0x00
#define TSENS_INT_ST			0x0c
#define TSENS_INT_CLR			0x14
#define TSENS_CLK_CONF			0x18
#define TSENS_INT_ENA_W1TS		0x1c
#define TSENS_INT_ENA_W1TC		0x20
#define TSENS_WAKEUP_CTRL		0x24
#define TSENS_SAMPLE_RATE		0x28
#define TSENS_READY			BIT(8)
#define TSENS_CLK_DIV			GENMASK(21, 14)
#define TSENS_SAMPLE			BIT(9)
#define TSENS_INT_ENABLE		BIT(12)
#define TSENS_POWER			BIT(22)
#define TSENS_REG_CLK			BIT(0)
#define TSENS_WAKE_INT			BIT(0)
#define TSENS_WAKE_LOW			GENMASK(7, 0)
#define TSENS_WAKE_HIGH		GENMASK(21, 14)
#define TSENS_WAKE_OVER_HIGH		BIT(29)
#define TSENS_WAKE_ENABLE		BIT(30)
#define TSENS_WAKE_RELATIVE		BIT(31)
#define LP_TSENS_CLK_EN			BIT(30)
#define LP_TSENS_RST			BIT(31)

/* P4 TRM ch.12 Reset and Clock: LPPERI_CLK_EN and LPPERI_RESET_EN. */
#define P4_LPPERI_RESET_EN		0x08
#define P4_LPPERI_CK_EN_LP_TSENS	BIT(17)
#define P4_LPPERI_RST_EN_LP_TSENS	BIT(18)
#define P4_LPPERI_CK_EN_LP_I2CMST	BIT(27)

/* P4 TRM ch.16 Low-Power Management: PMU_RF_PWC. */
#define P4_PMU_PERIF_I2C_RSTB		BIT(26)
#define P4_PMU_XPD_PERIF_I2C		BIT(27)

/* P4 TRM ch.49 Analog I2C: ANA_I2C_MST_I2C0_CTRL and ANA_CONF2. */
#define P4_ANA_I2C_CONF_MASK		GENMASK(23, 0)
#define P4_ANA_I2C_SAR_MST_SEL		BIT(7)
#define P4_ANA_I2C_CLK160M		0x34
#define P4_ANA_I2C_CLK_SEL_160M		BIT(0)

struct esp_tsens_range {
	u8 dac;
	s8 offset;
	long min_mc;
	long max_mc;
};

/* Official ESP-IDF temperature_sensor_attributes ranges. */
static const struct esp_tsens_range espressif_tsens_ranges[] = {
	{ .dac = 5,  .offset = -2, .min_mc =  50000, .max_mc = 125000 },
	{ .dac = 7,  .offset = -1, .min_mc =  20000, .max_mc = 100000 },
	{ .dac = 15, .offset =  0, .min_mc = -10000, .max_mc =  80000 },
	{ .dac = 11, .offset =  1, .min_mc = -30000, .max_mc =  50000 },
	{ .dac = 10, .offset =  2, .min_mc = -40000, .max_mc =  20000 },
};

struct esp_tsens_layout {
	const char *name;
	int (*setup)(struct platform_device *pdev, void __iomem *base,
		     void __iomem *clkrst, u8 dac);
};

struct esp32p4_tsens_power {
	void __iomem *base;
	void __iomem *clkrst;
	void __iomem *pmu;
	struct regmap *lpperi;
	u32 old_clock;
	u32 clock_mask;
	u32 old_power;
};

struct espressif_tsens {
	void __iomem *base;
	struct device *hwmon;
	struct mutex lock;
	const struct esp_tsens_range *range;
	long low_mc;
	long high_mc;
	int irq;
};

static long espressif_tsens_raw_to_mc(const struct espressif_tsens *tsens, u8 raw)
{
	/* IDF formula: C = 0.4386 * raw - 27.88 * offset - 20.52. */
	return ((long)raw * 4386 - (long)tsens->range->offset * 278800 - 205200) / 10;
}

static u8 espressif_tsens_mc_to_raw(const struct espressif_tsens *tsens, long value)
{
	long raw = DIV_ROUND_CLOSEST(value * 10 + (long)tsens->range->offset * 278800 +
				     205200, 4386);

	return clamp_val(raw, 0, U8_MAX);
}

static void espressif_tsens_program_thresholds(struct espressif_tsens *tsens)
{
	u32 ctrl = FIELD_PREP(TSENS_WAKE_LOW,
			      espressif_tsens_mc_to_raw(tsens, tsens->low_mc)) |
		   FIELD_PREP(TSENS_WAKE_HIGH,
			      espressif_tsens_mc_to_raw(tsens, tsens->high_mc)) |
		   TSENS_WAKE_ENABLE;

	/* Absolute comparison mode; relative/delta mode is not a hwmon ABI. */
	ctrl &= ~TSENS_WAKE_RELATIVE;
	writel(ctrl, tsens->base + TSENS_WAKEUP_CTRL);
}

static irqreturn_t espressif_tsens_irq(int irq, void *data)
{
	struct espressif_tsens *tsens = data;
	u32 status = readl(tsens->base + TSENS_INT_ST);
	u32 wake;

	if (!(status & TSENS_WAKE_INT))
		return IRQ_NONE;
	wake = readl(tsens->base + TSENS_WAKEUP_CTRL);
	/*
	 * The wake comparator is level-sensitive.  Leave it masked after the
	 * notification so a sustained over/under-temperature condition cannot
	 * monopolize the CPU.  Reprogramming either limit acknowledges the event
	 * and arms the comparator again.
	 */
	writel(TSENS_WAKE_INT, tsens->base + TSENS_INT_ENA_W1TC);
	writel(TSENS_WAKE_INT, tsens->base + TSENS_INT_CLR);
	hwmon_notify_event(tsens->hwmon, hwmon_temp,
			   wake & TSENS_WAKE_OVER_HIGH ?
			   hwmon_temp_max_alarm : hwmon_temp_min_alarm, 0);
	return IRQ_HANDLED;
}

static int esp32s31_tsens_set_range(struct device *dev, u8 range)
{
	void __iomem *i2c, *lpcon, *syscon;
	u32 ctrl, reg;
	unsigned int bus;
	int ret;

	i2c = devm_ioremap(dev, ESP32S31_ANA_I2C, 0x40);
	lpcon = devm_ioremap(dev, ESP32S31_MODEM_LPCON_CLK, 4);
	syscon = devm_ioremap(dev, ESP32S31_MODEM_SYSCON_CLK, 4);
	if (!i2c || !lpcon || !syscon)
		return -ENOMEM;

	writel(readl(lpcon) | MODEM_I2C_CLK_EN, lpcon);
	writel(readl(syscon) | MODEM_I2C_CLK_160M, syscon);
	bus = !!(readl(i2c + REGI2C_CONF2) & (REGI2C_PERIF_SEL << 4));
	/* Same slave routing operation as IDF regi2c_enable_block(). */
	writel((~(REGI2C_PERIF_SEL << 2)) & GENMASK(23, 0),
	       i2c + REGI2C_CONF1);
	ret = readl_poll_timeout(i2c + bus * 4, ctrl,
				 !(ctrl & REGI2C_BUSY), 1, 10000);
	if (ret)
		return ret;
	writel(REGI2C_PERIF_ID | (REGI2C_TSENS_DAC << 8), i2c + bus * 4);
	ret = readl_poll_timeout(i2c + bus * 4, ctrl,
				 !(ctrl & REGI2C_BUSY), 1, 10000);
	if (ret)
		return ret;
	reg = (ctrl >> 16) & 0xff;
	reg = (reg & ~GENMASK(3, 0)) | (range & GENMASK(3, 0));
	writel(REGI2C_PERIF_ID | (REGI2C_TSENS_DAC << 8) |
	       (reg << 16) | REGI2C_WRITE, i2c + bus * 4);
	ret = readl_poll_timeout(i2c + bus * 4, ctrl,
				 !(ctrl & REGI2C_BUSY), 1, 10000);
	if (ret)
		return ret;
	/* Route the analog temperature sensor output into the SAR peripheral. */
	writel(REGI2C_PERIF_ID | (REGI2C_TSENS_ENABLE << 8),
	       i2c + bus * 4);
	ret = readl_poll_timeout(i2c + bus * 4, ctrl,
				 !(ctrl & REGI2C_BUSY), 1, 10000);
	if (ret)
		return ret;
	reg = ((ctrl >> 16) & 0xff) | BIT(2);
	writel(REGI2C_PERIF_ID | (REGI2C_TSENS_ENABLE << 8) |
	       (reg << 16) | REGI2C_WRITE, i2c + bus * 4);
	return readl_poll_timeout(i2c + bus * 4, ctrl,
				  !(ctrl & REGI2C_BUSY), 1, 10000);
}

static umode_t espressif_tsens_is_visible(const void *data,
					 enum hwmon_sensor_types type,
					 u32 attr, int channel)
{
	if (type != hwmon_temp)
		return 0;
	switch (attr) {
	case hwmon_temp_input:
	case hwmon_temp_min_alarm:
	case hwmon_temp_max_alarm:
		return 0444;
	case hwmon_temp_min:
	case hwmon_temp_max:
		return 0644;
	default:
		return 0;
	}
}

static int espressif_tsens_read(struct device *dev,
			       enum hwmon_sensor_types type,
			       u32 attr, int channel, long *value)
{
	struct espressif_tsens *tsens = dev_get_drvdata(dev);
	u32 ctrl, raw;

	if (type != hwmon_temp)
		return -EOPNOTSUPP;
	ctrl = readl(tsens->base + TSENS_CTRL);
	raw = ctrl & 0xff;
	switch (attr) {
	case hwmon_temp_input:
		*value = espressif_tsens_raw_to_mc(tsens, raw);
		return 0;
	case hwmon_temp_min:
		*value = READ_ONCE(tsens->low_mc);
		return 0;
	case hwmon_temp_max:
		*value = READ_ONCE(tsens->high_mc);
		return 0;
	case hwmon_temp_min_alarm:
		*value = raw < espressif_tsens_mc_to_raw(tsens, READ_ONCE(tsens->low_mc));
		return 0;
	case hwmon_temp_max_alarm:
		*value = raw > espressif_tsens_mc_to_raw(tsens, READ_ONCE(tsens->high_mc));
		return 0;
	default:
		return -EOPNOTSUPP;
	}
}

static int espressif_tsens_write(struct device *dev,
				enum hwmon_sensor_types type,
				u32 attr, int channel, long value)
{
	struct espressif_tsens *tsens = dev_get_drvdata(dev);
	int ret = 0;

	if (type != hwmon_temp ||
	    (attr != hwmon_temp_min && attr != hwmon_temp_max))
		return -EOPNOTSUPP;
	if (value < espressif_tsens_raw_to_mc(tsens, 0) ||
	    value > espressif_tsens_raw_to_mc(tsens, U8_MAX))
		return -ERANGE;

	mutex_lock(&tsens->lock);
	if ((attr == hwmon_temp_min && value >= tsens->high_mc) ||
	    (attr == hwmon_temp_max && value <= tsens->low_mc)) {
		ret = -EINVAL;
		goto out;
	}
	if (attr == hwmon_temp_min)
		tsens->low_mc = value;
	else
		tsens->high_mc = value;
	espressif_tsens_program_thresholds(tsens);
	writel(TSENS_WAKE_INT, tsens->base + TSENS_INT_CLR);
	writel(TSENS_WAKE_INT, tsens->base + TSENS_INT_ENA_W1TS);
out:
	mutex_unlock(&tsens->lock);
	return ret;
}

static const struct hwmon_ops espressif_tsens_ops = {
	.is_visible = espressif_tsens_is_visible,
	.read = espressif_tsens_read,
	.write = espressif_tsens_write,
};

static const struct hwmon_channel_info * const espressif_tsens_info[] = {
	HWMON_CHANNEL_INFO(temp, HWMON_T_INPUT | HWMON_T_MIN | HWMON_T_MAX |
			   HWMON_T_MIN_ALARM | HWMON_T_MAX_ALARM),
	NULL
};

static const struct hwmon_chip_info espressif_tsens_chip_info = {
	.ops = &espressif_tsens_ops,
	.info = espressif_tsens_info,
};

static int esp32s31_tsens_setup(struct platform_device *pdev, void __iomem *base,
			      void __iomem *clkrst, u8 dac)
{
	int ret;

	ret = devm_regulator_get_enable(&pdev->dev, "analog");
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "analog I2C power unavailable\n");

	writel(readl(clkrst) | LP_TSENS_CLK_EN | LP_TSENS_RST, clkrst);
	writel(readl(clkrst) & ~LP_TSENS_RST, clkrst);
	writel(TSENS_REG_CLK, base + TSENS_CLK_CONF);
	ret = esp32s31_tsens_set_range(&pdev->dev, dac);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "analog range setup failed\n");

	return 0;
}

static void esp32p4_tsens_power_release(void *data)
{
	const struct esp32p4_tsens_power *power = data;
	u32 mask;

	mask = TSENS_POWER | TSENS_SAMPLE | TSENS_INT_ENABLE;
	writel(readl(power->base + TSENS_CTRL) & ~mask, power->base + TSENS_CTRL);

	mask = power->clock_mask;
	if (power->lpperi) {
		int ret;

		ret = regmap_update_bits(power->lpperi, 0, mask, power->old_clock);
		if (ret)
			pr_err("esp32p4-tsens: failed to restore clock gates: %d\n", ret);
		return;
	}
	writel((readl(power->clkrst) & ~mask) | (power->old_clock & mask),
	       power->clkrst);
	mask = P4_PMU_XPD_PERIF_I2C | P4_PMU_PERIF_I2C_RSTB;
	writel((readl(power->pmu) & ~mask) | (power->old_power & mask),
	       power->pmu);
}

static int esp32p4_tsens_set_range(void __iomem *ana, u8 dac)
{
	u32 conf1, conf2, clock, ctrl, cmd;
	int ret;

	ret = readl_poll_timeout(ana, ctrl, !(ctrl & REGI2C_BUSY), 1, 10000);
	if (ret)
		return ret;

	/*
	 * IDF regi2c_enable_block() selects master 0 for SARADC.
	 * Preserve the firmware routes and clock source when the transfer ends.
	 */
	conf1 = readl(ana + REGI2C_CONF1) & P4_ANA_I2C_CONF_MASK;
	conf2 = readl(ana + REGI2C_CONF2) & P4_ANA_I2C_CONF_MASK;
	clock = readl(ana + P4_ANA_I2C_CLK160M);
	writel(clock | P4_ANA_I2C_CLK_SEL_160M, ana + P4_ANA_I2C_CLK160M);
	writel(0, ana + REGI2C_CONF1);
	writel(P4_ANA_I2C_SAR_MST_SEL, ana + REGI2C_CONF2);

	cmd = REGI2C_PERIF_ID | (REGI2C_TSENS_DAC << 8);
	writel(cmd, ana);
	ret = readl_poll_timeout(ana, ctrl, !(ctrl & REGI2C_BUSY), 1, 10000);
	if (!ret) {
		ctrl = (ctrl & GENMASK(23, 20)) | FIELD_PREP(GENMASK(19, 16), dac);
		writel(cmd | REGI2C_WRITE | ctrl, ana);
		ret = readl_poll_timeout(ana, ctrl, !(ctrl & REGI2C_BUSY), 1, 10000);
	}
	writel(conf1, ana + REGI2C_CONF1);
	writel(conf2, ana + REGI2C_CONF2);
	writel(clock, ana + P4_ANA_I2C_CLK160M);
	return ret;
}

static int esp32p4_tsens_setup(struct platform_device *pdev, void __iomem *base,
			     void __iomem *clkrst, u8 dac)
{
	struct device *dev = &pdev->dev;
	struct esp32p4_tsens_power *power;
	struct regmap *analog = NULL;
	void __iomem *ana = NULL;
	u32 mask, reset;
	int ret;

	if (of_property_present(dev->of_node, "espressif,analog-i2c")) {
		analog = esp32p4_analog_get(dev);
		if (IS_ERR(analog))
			return PTR_ERR(analog);
	} else {
		ana = devm_platform_ioremap_resource_byname(pdev, "analog-i2c");
		if (IS_ERR(ana))
			return PTR_ERR(ana);
	}

	power = devm_kzalloc(dev, sizeof(*power), GFP_KERNEL);
	if (!power)
		return -ENOMEM;
	power->base = base;
	power->clock_mask = P4_LPPERI_CK_EN_LP_TSENS;
	if (!analog)
		power->clock_mask |= P4_LPPERI_CK_EN_LP_I2CMST;
	if (!clkrst) {
		power->lpperi = syscon_regmap_lookup_by_phandle(dev->of_node,
							      "espressif,lpperi");
		if (IS_ERR(power->lpperi))
			return PTR_ERR(power->lpperi);

		ret = devm_regulator_get_enable(dev, "analog");
		if (ret)
			return dev_err_probe(dev, ret, "analog supply unavailable\n");
		ret = regmap_read(power->lpperi, 0, &power->old_clock);
		if (ret)
			return ret;
		mask = power->clock_mask;
		ret = regmap_update_bits(power->lpperi, 0, mask, mask);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(dev, esp32p4_tsens_power_release, power);
		if (ret)
			return ret;
		ret = regmap_update_bits(power->lpperi, P4_LPPERI_RESET_EN,
					 P4_LPPERI_RST_EN_LP_TSENS,
					 P4_LPPERI_RST_EN_LP_TSENS);
		if (ret)
			return ret;
		ret = regmap_update_bits(power->lpperi, P4_LPPERI_RESET_EN,
					 P4_LPPERI_RST_EN_LP_TSENS, 0);
		if (ret)
			return ret;
	} else {
		power->pmu = devm_platform_ioremap_resource_byname(pdev, "analog-power");
		if (IS_ERR(power->pmu))
			return PTR_ERR(power->pmu);
		power->clkrst = clkrst;
		power->old_clock = readl(clkrst);
		power->old_power = readl(power->pmu);
		writel(power->old_clock | P4_LPPERI_CK_EN_LP_TSENS |
		       P4_LPPERI_CK_EN_LP_I2CMST, clkrst);
		ret = devm_add_action_or_reset(dev, esp32p4_tsens_power_release, power);
		if (ret)
			return ret;

		reset = readl(clkrst + P4_LPPERI_RESET_EN);
		writel(reset | P4_LPPERI_RST_EN_LP_TSENS, clkrst + P4_LPPERI_RESET_EN);
		writel(reset & ~P4_LPPERI_RST_EN_LP_TSENS, clkrst + P4_LPPERI_RESET_EN);

		/* P4 regi2c_ctrl_ll_i2c_sar_periph_enable() powers SAR while reset. */
		mask = P4_PMU_XPD_PERIF_I2C | P4_PMU_PERIF_I2C_RSTB;
		if ((power->old_power & mask) != mask) {
			writel(power->old_power & ~P4_PMU_PERIF_I2C_RSTB, power->pmu);
			udelay(1);
			writel((power->old_power & ~P4_PMU_PERIF_I2C_RSTB) |
			       P4_PMU_XPD_PERIF_I2C, power->pmu);
			writel(power->old_power | mask, power->pmu);
		}
	}

	if (analog)
		ret = regmap_update_bits(analog, REGI2C_TSENS_DAC, GENMASK(3, 0), dac);
	else
		ret = esp32p4_tsens_set_range(ana, dac);
	if (ret)
		return dev_err_probe(dev, ret, "analog range setup timed out\n");
	return 0;
}

static const struct esp_tsens_layout esp32s31_tsens_layout = {
	.name = "esp32s31_tsens",
	.setup = esp32s31_tsens_setup,
};

static const struct esp_tsens_layout esp32p4_tsens_layout = {
	.name = "esp32p4_tsens",
	.setup = esp32p4_tsens_setup,
};

static int espressif_tsens_probe(struct platform_device *pdev)
{
	const struct esp_tsens_layout *layout = device_get_match_data(&pdev->dev);
	struct espressif_tsens *tsens;
	void __iomem *clkrst;
	struct device *hwmon;
	u32 range_idx = 2; /* Default: -10..80 C (offset 0, DAC 15). */
	int ret;

	if (!layout)
		return -ENODEV;

	tsens = devm_kzalloc(&pdev->dev, sizeof(*tsens), GFP_KERNEL);
	if (!tsens)
		return -ENOMEM;
	device_property_read_u32(&pdev->dev, "espressif,range-index", &range_idx);
	if (range_idx >= ARRAY_SIZE(espressif_tsens_ranges))
		return -EINVAL;
	tsens->range = &espressif_tsens_ranges[range_idx];
	mutex_init(&tsens->lock);
	tsens->low_mc = tsens->range->min_mc;
	tsens->high_mc = tsens->range->max_mc;
	tsens->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(tsens->base))
		return PTR_ERR(tsens->base);
	clkrst = NULL;
	if (!of_device_is_compatible(pdev->dev.of_node, "espressif,esp32p4-tsens") ||
	    !of_property_present(pdev->dev.of_node, "espressif,lpperi")) {
		clkrst = devm_platform_ioremap_resource(pdev, 1);
		if (IS_ERR(clkrst))
			return PTR_ERR(clkrst);
	}

	ret = layout->setup(pdev, tsens->base, clkrst, tsens->range->dac);
	if (ret)
		return ret;
	/* P4 TRM ch.66 Temperature Sensor: TSENS_POWER_UP, TSENS_SAMPLE_EN. */
	writel(FIELD_PREP(TSENS_CLK_DIV, 6) | TSENS_SAMPLE | TSENS_INT_ENABLE |
	       TSENS_POWER,
	       tsens->base + TSENS_CTRL);
	writel(20, tsens->base + TSENS_SAMPLE_RATE);
	espressif_tsens_program_thresholds(tsens);
	writel(TSENS_WAKE_INT, tsens->base + TSENS_INT_CLR);
	/* TRM ch.66: TSENS_XPD_WAIT defaults to two clocks, then settle. */
	udelay(300);
	platform_set_drvdata(pdev, tsens);
	hwmon = devm_hwmon_device_register_with_info(&pdev->dev,
						     layout->name, tsens,
						     &espressif_tsens_chip_info,
						     NULL);
	if (IS_ERR(hwmon))
		return PTR_ERR(hwmon);
	tsens->hwmon = hwmon;
	tsens->irq = platform_get_irq(pdev, 0);
	if (tsens->irq < 0)
		return tsens->irq;
	ret = devm_request_irq(&pdev->dev, tsens->irq, espressif_tsens_irq,
			       0, dev_name(&pdev->dev), tsens);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "threshold interrupt unavailable\n");
	writel(TSENS_WAKE_INT, tsens->base + TSENS_INT_ENA_W1TS);
	return 0;
}

static void espressif_tsens_remove(struct platform_device *pdev)
{
	struct espressif_tsens *tsens = platform_get_drvdata(pdev);

	writel(TSENS_WAKE_INT, tsens->base + TSENS_INT_ENA_W1TC);
	writel(TSENS_WAKE_INT, tsens->base + TSENS_INT_CLR);
}

static const struct of_device_id espressif_tsens_of_match[] = {
	{ .compatible = "espressif,esp32s31-tsens", .data = &esp32s31_tsens_layout },
	{ .compatible = "espressif,esp32p4-tsens", .data = &esp32p4_tsens_layout },
	{ }
};
MODULE_DEVICE_TABLE(of, espressif_tsens_of_match);

static struct platform_driver espressif_tsens_driver = {
	.probe = espressif_tsens_probe,
	.remove = espressif_tsens_remove,
	.driver = {
		.name = "espressif-tsens",
		.of_match_table = espressif_tsens_of_match,
	},
};
module_platform_driver(espressif_tsens_driver);
MODULE_DESCRIPTION("Espressif ESP32-S31 and ESP32-P4 temperature sensor");
MODULE_LICENSE("GPL");
