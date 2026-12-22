// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6357 fuel gauge: the battery voltage from the PMIC AUXADC (BATADC), the
 * battery current from the fuel gauge ADC (FGADC) and the capacity counted by
 * its coulomb counter (FG_CAR), started from and corrected toward the
 * open-circuit voltage that adc-battery-helper estimates. Optionally the
 * temperature from the battery NTC (AUXADC BAT_TEMP), pulled up to a fixed
 * voltage, with a resistance table from the device tree.
 *
 * The current is read as the MediaTek vendor driver does it
 * (mt6357_gauge.c, fgauge_read_current): ask the FGADC to latch
 * FG_CURRENT_OUT, wait for the latch, read it and clear the latch. The
 * coulomb counter is latched by the same command (fgauge_get_coulomb).
 * The driver writes nothing else and never resets the counter: it counts
 * from its first reading. The FGADC is expected to be running (FG_ON, left
 * set by the bootloader).
 */

#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/devm-helpers.h>
#include <linux/iio/consumer.h>
#include <linux/math64.h>
#include <linux/mfd/mt6357/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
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

/*
 * FG_CAR (32 bits, signed, positive while charging) counts 19.646 uC with a
 * 10 mOhm sense resistor (vendor UNIT_FGCAR_ZCV, UNIT_FGCAR = 19646 * 2^11 /
 * 3600 for the counter without its low 11 bits).
 */
#define MT6357_FG_CAR_NC		19646
#define MT6357_NC_PER_UAH		3600000

/*
 * Capacity correction, every MT6357_SOC_POLL. Below MT6357_REST_UA for
 * MT6357_REST_POLLS polls (5 minutes) the open-circuit voltage is trusted:
 * a counted capacity more than MT6357_SOC_DEADBAND_PCT away from it moves
 * toward it by at most MT6357_SOC_STEP_PCT a poll. Near empty
 * (MT6357_SOC_LOW_PCT by the voltage) a higher count moves down at any
 * current, so that a drifted count cannot run the battery flat while
 * showing charge left.
 */
#define MT6357_SOC_POLL			(30 * HZ)
#define MT6357_REST_UA			50000
#define MT6357_REST_POLLS		10
#define MT6357_SOC_DEADBAND_PCT		3
#define MT6357_SOC_STEP_PCT		1
#define MT6357_SOC_LOW_PCT		5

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
	/* The FGADC latch; taken after helper.lock when both are held */
	struct mutex fg_lock;
	/* Coulomb counter: charge at the last reading of FG_CAR */
	struct delayed_work soc_work;
	u32 car_last;
	s64 charge_uah;
	int charge_full_uah;
	int rest_polls;
	int soc_reported;
	bool counting;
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
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
};

/* Charge in uAh of a change of FG_CAR */
static s64 mt6357_car_to_uah(s32 delta, u32 gain_permille)
{
	/* The divisor does not fit in the 32 bits of div_s64() */
	return div64_s64((s64)delta * MT6357_FG_CAR_NC * gain_permille,
			 (s64)MT6357_NC_PER_UAH * 1000);
}

/*
 * The counted charge after one correction step: full when the helper sees
 * the battery full, toward the open-circuit voltage at rest or near empty,
 * and never outside 0..full.
 */
static s64 mt6357_soc_correct(s64 charge, int full, int ocv_pct, bool is_full,
			      int rest_polls)
{
	s64 target = div_s64((s64)full * ocv_pct, 100);
	s64 step = div_s64((s64)full * MT6357_SOC_STEP_PCT, 100);
	s64 deadband = div_s64((s64)full * MT6357_SOC_DEADBAND_PCT, 100);

	if (is_full)
		return full;

	if (ocv_pct <= MT6357_SOC_LOW_PCT && charge > target)
		charge -= min(charge - target, step);
	else if (rest_polls >= MT6357_REST_POLLS &&
		 abs(charge - target) > deadband)
		charge += clamp(target - charge, -step, step);

	return clamp_t(s64, charge, 0, full);
}

/* Percent shown: 100 only once the helper reports the battery full */
static int mt6357_soc_percent(s64 charge, int full, bool is_full)
{
	int pct = div_s64(charge * 100 + full / 2, full);

	if (is_full)
		return 100;
	return clamp(pct, 0, 99);
}

/* Latch the FGADC and read the current and the coulomb counter */
static int mt6357_battery_latch(struct mt6357_battery *bat, int *ua, u32 *car)
{
	unsigned int val, st, raw = 0, car_lo = 0, car_hi = 0;
	int ret, err;
	s64 cur;

	guard(mutex)(&bat->fg_lock);

	ret = regmap_update_bits(bat->regmap, MT6357_FGADC_CON1,
				 MT6357_FG_SW_CMD, MT6357_FG_SW_READ_PRE);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(bat->regmap, MT6357_FGADC_CON1, val,
				       val & MT6357_FG_LATCHDATA_ST,
				       MT6357_FG_POLL_US, MT6357_FG_TIMEOUT_US);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_FGADC_CUR_CON0, &raw);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_FGADC_CAR_CON0, &car_lo);
	if (!ret)
		ret = regmap_read(bat->regmap, MT6357_FGADC_CAR_CON1, &car_hi);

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
	*car = (car_hi & 0xffff) << 16 | (car_lo & 0xffff);

	return 0;
}

/* Add the charge counted since the last reading; with fg_lock not held */
static int mt6357_battery_count(struct mt6357_battery *bat, int *ua)
{
	int ret, dummy;
	u32 car;

	ret = mt6357_battery_latch(bat, ua ? ua : &dummy, &car);
	if (ret)
		return ret;

	scoped_guard(mutex, &bat->fg_lock) {
		bat->charge_uah += mt6357_car_to_uah((s32)(car - bat->car_last),
						     bat->current_gain);
		bat->car_last = car;
	}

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

	return mt6357_battery_count(bat, curr);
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
	bool is_full;
	s64 charge;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_TEMP:
		if (!bat->bat_temp)
			return -ENODATA;
		return mt6357_battery_read_temp(bat, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_FULL:
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = bat->charge_full_uah;
		return 0;
	case POWER_SUPPLY_PROP_CAPACITY:
	case POWER_SUPPLY_PROP_CHARGE_NOW:
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		/* Not counting yet: probe has not started from the voltage */
		if (!smp_load_acquire(&bat->counting))
			return -ENODATA;
		scoped_guard(mutex, &bat->helper.lock) {
			ret = mt6357_battery_count(bat, NULL);
			if (ret)
				return ret;
			is_full = bat->helper.status == POWER_SUPPLY_STATUS_FULL;
			scoped_guard(mutex, &bat->fg_lock)
				charge = clamp_t(s64, bat->charge_uah, 0,
						 bat->charge_full_uah);
		}
		if (psp == POWER_SUPPLY_PROP_CAPACITY)
			val->intval = mt6357_soc_percent(charge,
							 bat->charge_full_uah,
							 is_full);
		else
			val->intval = charge;
		return 0;
	default:
		return adc_battery_helper_get_property(psy, psp, val);
	}
}

static void mt6357_battery_soc_work(struct work_struct *work)
{
	struct mt6357_battery *bat = container_of(work, struct mt6357_battery,
						  soc_work.work);
	struct adc_battery_helper *help = &bat->helper;
	bool is_full, changed;
	int pct;

	scoped_guard(mutex, &help->lock) {
		if (mt6357_battery_count(bat, NULL))
			goto out;

		if (abs(help->curr_ua) < MT6357_REST_UA)
			bat->rest_polls++;
		else
			bat->rest_polls = 0;

		is_full = help->status == POWER_SUPPLY_STATUS_FULL;
		scoped_guard(mutex, &bat->fg_lock) {
			bat->charge_uah = mt6357_soc_correct(bat->charge_uah,
							     bat->charge_full_uah,
							     help->capacity,
							     is_full,
							     bat->rest_polls);
			pct = mt6357_soc_percent(bat->charge_uah,
						 bat->charge_full_uah, is_full);
		}
		dev_dbg(bat->dev, "%lld uAh %d %%, OCV %d %%, rest %d\n",
			bat->charge_uah, pct, help->capacity, bat->rest_polls);
	}

	changed = pct != bat->soc_reported;
	bat->soc_reported = pct;
	if (changed)
		power_supply_changed(bat->psy);
out:
	queue_delayed_work(system_percpu_wq, &bat->soc_work, MT6357_SOC_POLL);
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
	ret = devm_mutex_init(dev, &bat->fg_lock);
	if (ret)
		return ret;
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

	bat->charge_full_uah = bat->psy->battery_info ?
			       bat->psy->battery_info->charge_full_design_uah : -EINVAL;
	if (bat->charge_full_uah <= 0)
		return dev_err_probe(dev, -EINVAL,
				     "no charge-full-design-microamp-hours\n");

	ret = devm_delayed_work_autocancel(dev, &bat->soc_work,
					   mt6357_battery_soc_work);
	if (ret)
		return ret;

	bat->helper.strict_full = true;

	ret = adc_battery_helper_init(&bat->helper, bat->psy,
				      mt6357_battery_get_voltage_and_current_now,
				      NULL);
	if (ret)
		return ret;

	/* Start counting from the capacity of the first open-circuit voltage */
	scoped_guard(mutex, &bat->helper.lock) {
		ret = mt6357_battery_count(bat, NULL);
		scoped_guard(mutex, &bat->fg_lock)
			bat->charge_uah = div_s64((s64)bat->charge_full_uah *
						  bat->helper.capacity, 100);
	}
	if (ret)
		return ret;
	/* Pairs with get_property: the start and full charge are set */
	smp_store_release(&bat->counting, true);
	queue_delayed_work(system_percpu_wq, &bat->soc_work, MT6357_SOC_POLL);

	dev_info(dev, "FGADC_CON0 0x%x, current gain %u/1000, start %d %%\n",
		 con0, bat->current_gain, bat->helper.capacity);

	return 0;
}

static int mt6357_battery_suspend(struct device *dev)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&bat->soc_work);
	return adc_battery_helper_suspend(dev);
}

/* The counter ran through the suspend: the next reading adds its charge */
static int mt6357_battery_resume(struct device *dev)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	int ret;

	ret = adc_battery_helper_resume(dev);
	bat->rest_polls = 0;
	queue_delayed_work(system_percpu_wq, &bat->soc_work, 0);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6357_battery_pm_ops,
				mt6357_battery_suspend,
				mt6357_battery_resume);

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
MODULE_IMPORT_NS("IIO_CONSUMER");
