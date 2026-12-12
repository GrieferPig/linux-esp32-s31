// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6357 fuel gauge: the battery voltage from the PMIC AUXADC (BATADC), the
 * battery current from the fuel gauge ADC (FGADC) and the capacity estimated
 * from the open-circuit voltage by adc-battery-helper. Optionally the
 * temperature from the battery NTC (AUXADC BAT_TEMP), pulled up to a fixed
 * voltage, with a resistance table from the device tree.
 *
 * The current is read as the MediaTek vendor driver does it
 * (mt6357_gauge.c, fgauge_read_current): ask the FGADC to latch
 * FG_CURRENT_OUT, wait for the latch, read it and clear the latch. The
 * driver writes nothing else; the FGADC is expected to be running
 * (FG_ON, left set by the bootloader).
 */

#include <linux/bits.h>
#include <linux/iio/consumer.h>
#include <linux/math64.h>
#include <linux/mfd/mt6357/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>

#include "adc-battery-helper.h"

#define MT6357_FG_ON			BIT(0)
#define MT6357_FG_SW_CMD		GENMASK(3, 0)
#define MT6357_FG_SW_READ_PRE		0x1
#define MT6357_FG_SW_CLEAR		0x8
#define MT6357_FG_LATCHDATA_ST		BIT(15)

#define MT6357_FG_POLL_US		50
#define MT6357_FG_TIMEOUT_US		20000

/*
 * FG_CURRENT_OUT is a signed count, positive while charging, of
 * 314331 / 100000 * 0.1 mA with a 10 mOhm sense resistor (vendor
 * UNIT_FGCURRENT).
 */
#define MT6357_FG_CURRENT_UNIT		314331
#define MT6357_FG_CURRENT_DIV		1000	/* to uA: x 100 / 100000 */

/* BATADC: 15 bits, BAT_TEMP: 12 bits */
#define MT6357_BATADC_BITS		15
#define MT6357_BAT_TEMP_BITS		12

#define MT6357_NTC_MAX_POINTS		32

struct mt6357_ntc_point {
	s32 celsius;
	u32 ohms;
};

struct mt6357_battery {
	/* Must be the first member (adc-battery-helper) */
	struct adc_battery_helper helper;
	struct device *dev;
	struct regmap *regmap;
	struct iio_channel *batadc;
	struct iio_channel *bat_temp;
	struct power_supply *psy;
	/* Board current gain in permille (vendor CAR_TUNE_VALUE x 10) */
	u32 current_gain;
	/* NTC: pull-up and resistance by rising temperature */
	u32 ntc_pull_up_ohms;
	u32 ntc_pull_up_uv;
	struct mt6357_ntc_point ntc[MT6357_NTC_MAX_POINTS];
	int ntc_points;
};

static const enum power_supply_property mt6357_battery_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_SCOPE,
	POWER_SUPPLY_PROP_TEMP,
};

static int mt6357_battery_read_current(struct mt6357_battery *bat, int *ua)
{
	unsigned int val, st, raw = 0;
	int ret, err;
	s64 cur;

	ret = regmap_update_bits(bat->regmap, MT6357_FGADC_CON1,
				 MT6357_FG_SW_CMD, MT6357_FG_SW_READ_PRE);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(bat->regmap, MT6357_FGADC_CON1, val,
				       val & MT6357_FG_LATCHDATA_ST,
				       MT6357_FG_POLL_US, MT6357_FG_TIMEOUT_US);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_FGADC_CUR_CON0, &raw);

	/* Clear the latch even when the read failed */
	err = regmap_update_bits(bat->regmap, MT6357_FGADC_CON1,
				 MT6357_FG_SW_CMD, MT6357_FG_SW_CLEAR);
	if (!err)
		err = regmap_read_poll_timeout(bat->regmap, MT6357_FGADC_CON1,
					       st, !(st & MT6357_FG_LATCHDATA_ST),
					       MT6357_FG_POLL_US,
					       MT6357_FG_TIMEOUT_US);
	if (!err)
		err = regmap_update_bits(bat->regmap, MT6357_FGADC_CON1,
					 MT6357_FG_SW_CMD, 0);
	if (ret)
		return ret;
	if (err)
		return err;

	cur = (s64)(s16)raw * MT6357_FG_CURRENT_UNIT * bat->current_gain;
	*ua = div_s64(cur, MT6357_FG_CURRENT_DIV * 1000);

	return 0;
}

static int mt6357_battery_get_voltage_and_current_now(struct power_supply *psy,
						      int *volt, int *curr)
{
	struct mt6357_battery *bat = power_supply_get_drvdata(psy);
	int raw, scale, ret;

	ret = iio_read_channel_raw(bat->batadc, &raw);
	if (ret < 0)
		return ret;

	ret = iio_read_channel_scale(bat->batadc, &scale, NULL);
	if (ret != IIO_VAL_INT)
		return ret < 0 ? ret : -EINVAL;

	*volt = div_s64((s64)raw * scale * 1000, BIT(MT6357_BATADC_BITS));

	return mt6357_battery_read_current(bat, curr);
}

/* Battery temperature in tenths of a degree Celsius */
static int mt6357_battery_read_temp(struct mt6357_battery *bat, int *decic)
{
	const struct mt6357_ntc_point *lo, *hi;
	int raw, scale, ret, i;
	s64 uv, ohms;

	ret = iio_read_channel_raw(bat->bat_temp, &raw);
	if (ret < 0)
		return ret;

	ret = iio_read_channel_scale(bat->bat_temp, &scale, NULL);
	if (ret != IIO_VAL_INT)
		return ret < 0 ? ret : -EINVAL;

	uv = div_s64((s64)raw * scale * 1000, BIT(MT6357_BAT_TEMP_BITS));
	if (uv >= bat->ntc_pull_up_uv)
		return -ENODATA;	/* open: no battery NTC */

	ohms = div64_s64(uv * bat->ntc_pull_up_ohms, bat->ntc_pull_up_uv - uv);

	if (ohms >= bat->ntc[0].ohms) {
		*decic = bat->ntc[0].celsius * 10;
		return 0;
	}

	for (i = 1; i < bat->ntc_points; i++)
		if (ohms >= bat->ntc[i].ohms)
			break;

	if (i == bat->ntc_points) {
		*decic = bat->ntc[i - 1].celsius * 10;
		return 0;
	}

	lo = &bat->ntc[i - 1];
	hi = &bat->ntc[i];
	*decic = lo->celsius * 10 +
		 div64_s64((s64)(hi->celsius - lo->celsius) * 10 * (lo->ohms - ohms),
			   lo->ohms - hi->ohms);

	return 0;
}

static int mt6357_battery_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct mt6357_battery *bat = power_supply_get_drvdata(psy);

	if (psp == POWER_SUPPLY_PROP_TEMP) {
		if (!bat->bat_temp)
			return -ENODATA;
		return mt6357_battery_read_temp(bat, &val->intval);
	}

	return adc_battery_helper_get_property(psy, psp, val);
}

static const struct power_supply_desc mt6357_battery_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = mt6357_battery_props,
	.num_properties = ARRAY_SIZE(mt6357_battery_props),
	.get_property = mt6357_battery_get_property,
	.external_power_changed = adc_battery_helper_external_power_changed,
};

static int mt6357_battery_init_ntc(struct mt6357_battery *bat)
{
	struct device *dev = bat->dev;
	u32 table[MT6357_NTC_MAX_POINTS * 2];
	int n, i;

	bat->bat_temp = devm_iio_channel_get(dev, "temp");
	if (IS_ERR(bat->bat_temp)) {
		if (PTR_ERR(bat->bat_temp) == -ENODEV) {
			bat->bat_temp = NULL;
			return 0;
		}
		return dev_err_probe(dev, PTR_ERR(bat->bat_temp),
				     "no battery temperature channel\n");
	}

	n = device_property_count_u32(dev, "mediatek,ntc-table");
	if (n < 4 || n % 2 || n > ARRAY_SIZE(table) ||
	    device_property_read_u32_array(dev, "mediatek,ntc-table", table, n) ||
	    device_property_read_u32(dev, "mediatek,ntc-pull-up-ohms",
				     &bat->ntc_pull_up_ohms) ||
	    device_property_read_u32(dev, "mediatek,ntc-pull-up-microvolt",
				     &bat->ntc_pull_up_uv) ||
	    !bat->ntc_pull_up_uv)
		return dev_err_probe(dev, -EINVAL, "bad NTC description\n");

	bat->ntc_points = n / 2;
	for (i = 0; i < bat->ntc_points; i++) {
		bat->ntc[i].celsius = (s32)table[2 * i];
		bat->ntc[i].ohms = table[2 * i + 1];
		if (i && (bat->ntc[i].celsius <= bat->ntc[i - 1].celsius ||
			  bat->ntc[i].ohms >= bat->ntc[i - 1].ohms))
			return dev_err_probe(dev, -EINVAL,
					     "NTC table not monotonic at %d\n", i);
	}

	return 0;
}

static int mt6357_battery_probe(struct platform_device *pdev)
{
	struct mt6397_chip *pmic = dev_get_drvdata(pdev->dev.parent);
	struct power_supply_config psy_cfg = {};
	struct device *dev = &pdev->dev;
	struct mt6357_battery *bat;
	unsigned int con0;
	int ret;

	bat = devm_kzalloc(dev, sizeof(*bat), GFP_KERNEL);
	if (!bat)
		return -ENOMEM;

	bat->dev = dev;
	bat->regmap = pmic->regmap;
	bat->current_gain = 1000;
	device_property_read_u32(dev, "mediatek,current-gain-permille",
				 &bat->current_gain);

	ret = regmap_read(bat->regmap, MT6357_FGADC_CON0, &con0);
	if (ret)
		return ret;
	if (!(con0 & MT6357_FG_ON))
		return dev_err_probe(dev, -ENODEV,
				     "fuel gauge is off (FGADC_CON0 0x%x)\n", con0);

	bat->batadc = devm_iio_channel_get(dev, "voltage");
	if (IS_ERR(bat->batadc))
		return dev_err_probe(dev, PTR_ERR(bat->batadc),
				     "no battery voltage channel\n");

	ret = mt6357_battery_init_ntc(bat);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, bat);

	psy_cfg.drv_data = bat;
	psy_cfg.fwnode = dev_fwnode(dev);
	bat->psy = devm_power_supply_register(dev, &mt6357_battery_desc, &psy_cfg);
	if (IS_ERR(bat->psy))
		return dev_err_probe(dev, PTR_ERR(bat->psy),
				     "failed to register the battery\n");

	ret = adc_battery_helper_init(&bat->helper, bat->psy,
				      mt6357_battery_get_voltage_and_current_now,
				      NULL);
	if (ret)
		return ret;

	dev_info(dev, "FGADC_CON0 0x%x, current gain %u/1000\n", con0,
		 bat->current_gain);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6357_battery_pm_ops,
				adc_battery_helper_suspend,
				adc_battery_helper_resume);

static const struct of_device_id mt6357_battery_of_match[] = {
	{ .compatible = "mediatek,mt6357-battery" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6357_battery_of_match);

static struct platform_driver mt6357_battery_driver = {
	.probe = mt6357_battery_probe,
	.driver = {
		.name = "mt6357-battery",
		.of_match_table = mt6357_battery_of_match,
		.pm = pm_sleep_ptr(&mt6357_battery_pm_ops),
	},
};
module_platform_driver(mt6357_battery_driver);

MODULE_DESCRIPTION("MediaTek MT6357 fuel gauge");
MODULE_LICENSE("GPL");
