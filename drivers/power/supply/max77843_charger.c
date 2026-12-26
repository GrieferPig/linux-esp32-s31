// SPDX-License-Identifier: GPL-2.0
/*
 * Battery charger of the Maxim MAX77843 companion PMIC
 *
 * The chip regulates the battery's voltage and current by itself, but does not
 * know the battery's temperature: this driver reads it from the board's sensor
 * and lets the chip charge only inside the battery's operating range. It also
 * feeds the charger's watchdog, so charging stops if the kernel does.
 *
 * Register values follow Samsung's Exynos 7420 kernel.
 */

#include <linux/bitfield.h>
#include <linux/devm-helpers.h>
#include <linux/extcon.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/mfd/max77693-common.h>
#include <linux/mfd/max77843-private.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>

#define CNFG_00_WDTEN			BIT(4)
#define CNFG_01_FCHGTIME		GENMASK(2, 0)
#define CNFG_01_FCHGTIME_12H		5
#define CNFG_01_RSTRT			GENMASK(5, 4)
#define CNFG_01_RSTRT_100MV		0
#define CNFG_03_TO_TIME			GENMASK(5, 3)
#define CNFG_03_TO_TIME_70MIN		7
#define CNFG_04_CV_PRM			GENMASK(5, 0)
#define CNFG_04_CV_4340MV		0x1c
#define CNFG_06_WDTCLR			GENMASK(1, 0)
#define CNFG_06_WDTCLR_FEED		1
#define CNFG_09_CHGIN_LIM		GENMASK(6, 0)

#define INPUT_CURRENT_SDP_UA		500000
#define INPUT_CURRENT_CDP_UA		1500000
#define INPUT_CURRENT_DCP_UA		1800000

/* The watchdog runs out after 80 s. */
#define POLL_INTERVAL			(10 * HZ)
/* Degrees Celsius back inside the operating range before charging resumes. */
#define TEMP_HYSTERESIS			3
#define CHARGE_CURRENT_ALERT_UA		500000

struct max77843_charger {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct power_supply_battery_info *info;
	struct iio_channel *temp;
	struct extcon_dev *edev;
	struct delayed_work work;
	struct mutex lock; /* the fields below and the registers behind them */
	int input_current_ua;
	bool online;
	bool charging;
	bool stopped;
	bool temp_ok;
	bool temp_good;
};

static const enum power_supply_property max77843_charger_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
};

static const struct regmap_irq max77843_charger_irqs[] = {
	{ .reg_offset = 0, .mask = MAX77843_CHG_CHGIN_I, },
};

static const struct regmap_irq_chip max77843_charger_irq_chip = {
	.name		= "max77843-charger",
	.status_base	= MAX77843_CHG_REG_CHG_INT,
	.mask_base	= MAX77843_CHG_REG_CHG_INT_MASK,
	.num_regs	= 1,
	.irqs		= max77843_charger_irqs,
	.num_irqs	= ARRAY_SIZE(max77843_charger_irqs),
};

/* 25 mV steps from 3.65 V, with 4.34 V put in between two of them. */
static unsigned int max77843_voltage_to_reg(int uv)
{
	uv = clamp(uv, 3650000, 4700000);
	if (uv >= 4350000)
		return (uv - 3650000) / 25000 + 1;
	if (uv >= 4340000)
		return CNFG_04_CV_4340MV;
	return (uv - 3650000) / 25000;
}

static int max77843_reg_to_voltage(unsigned int reg)
{
	if (reg == CNFG_04_CV_4340MV)
		return 4340000;
	if (reg > CNFG_04_CV_4340MV)
		reg--;
	return 3650000 + reg * 25000;
}

static int max77843_set_input_current(struct max77843_charger *chg, int ua)
{
	int ret;

	if (chg->input_current_ua == ua)
		return 0;

	/* Three steps to 100 mA. */
	ret = regmap_update_bits(chg->regmap, MAX77843_CHG_REG_CHG_CNFG_09,
				 CNFG_09_CHGIN_LIM, ua / 100000 * 3);
	if (!ret)
		chg->input_current_ua = ua;

	return ret;
}

static int max77843_input_current(struct max77843_charger *chg)
{
	if (chg->edev) {
		if (extcon_get_state(chg->edev, EXTCON_CHG_USB_DCP) > 0)
			return INPUT_CURRENT_DCP_UA;
		if (extcon_get_state(chg->edev, EXTCON_CHG_USB_CDP) > 0)
			return INPUT_CURRENT_CDP_UA;
	}

	return INPUT_CURRENT_SDP_UA;
}

static bool max77843_temp_within(int temp, int min, int max, bool within)
{
	int margin = within ? 0 : TEMP_HYSTERESIS;

	/* A limit the battery does not have is INT_MIN or INT_MAX. */
	return (min == INT_MIN || temp >= (min + margin) * 1000) &&
	       (max == INT_MAX || temp <= (max - margin) * 1000);
}

static void max77843_check_temp(struct max77843_charger *chg)
{
	struct power_supply_battery_info *info = chg->info;
	int temp, ret;

	/* The channel gives millidegrees. */
	ret = iio_read_channel_processed(chg->temp, &temp);
	if (ret < 0) {
		dev_err_ratelimited(chg->dev, "no battery temperature: %d\n", ret);
		chg->temp_ok = false;
		return;
	}

	chg->temp_ok = max77843_temp_within(temp, info->temp_min, info->temp_max,
					    chg->temp_ok);
	chg->temp_good = max77843_temp_within(temp, info->temp_alert_min,
					      info->temp_alert_max, chg->temp_good);
}

/* Full current only while the battery is neither cool nor warm. */
static int max77843_set_charge_current(struct max77843_charger *chg)
{
	int ua = chg->info->constant_charge_current_max_ua;

	if (!chg->temp_good)
		ua = min(ua, CHARGE_CURRENT_ALERT_UA);
	ua = clamp(ua, MAX77843_CHG_FAST_CHG_CURRENT_MIN,
		   MAX77843_CHG_FAST_CHG_CURRENT_MAX);

	return regmap_update_bits(chg->regmap, MAX77843_CHG_REG_CHG_CNFG_02,
				  MAX77843_CHG_FAST_CHG_CURRENT_MASK,
				  ua / MAX77843_CHG_FAST_CHG_CURRENT_STEP);
}

static int max77843_set_charging(struct max77843_charger *chg, bool on)
{
	int ret;

	ret = regmap_update_bits(chg->regmap, MAX77843_CHG_REG_CHG_CNFG_00,
				 MAX77843_CHG_MASK, on ? MAX77843_CHG_MASK : 0);
	if (!ret)
		chg->charging = on;

	return ret;
}

static void max77843_charger_work(struct work_struct *work)
{
	struct max77843_charger *chg =
		container_of(work, struct max77843_charger, work.work);
	bool online, changed;
	unsigned int ok;
	int ret;

	mutex_lock(&chg->lock);
	if (chg->stopped) {
		mutex_unlock(&chg->lock);
		return;
	}

	/* Always written: feeding is the write, not the value. */
	ret = regmap_write_bits(chg->regmap, MAX77843_CHG_REG_CHG_CNFG_06,
				CNFG_06_WDTCLR, CNFG_06_WDTCLR_FEED);
	if (!ret)
		ret = regmap_read(chg->regmap, MAX77843_CHG_REG_CHG_INT_OK, &ok);
	online = !ret && (ok & MAX77843_CHG_CHGIN_OK);
	max77843_check_temp(chg);

	changed = online != chg->online || (online && chg->temp_ok) != chg->charging;
	chg->online = online;
	if (!ret)
		ret = max77843_set_input_current(chg, max77843_input_current(chg));
	if (!ret)
		ret = max77843_set_charge_current(chg);
	if (max77843_set_charging(chg, !ret && online && chg->temp_ok) || ret)
		dev_err_ratelimited(chg->dev, "charger does not answer\n");
	mutex_unlock(&chg->lock);

	if (changed)
		power_supply_changed(chg->psy);

	queue_delayed_work(system_freezable_wq, &chg->work, POLL_INTERVAL);
}

static irqreturn_t max77843_charger_irq(int irq, void *data)
{
	struct max77843_charger *chg = data;

	mod_delayed_work(system_freezable_wq, &chg->work, 0);

	return IRQ_HANDLED;
}

static int max77843_get_status(struct max77843_charger *chg, int *val)
{
	unsigned int details;
	int ret;

	if (!chg->online) {
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	}
	if (!chg->charging) {
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	}

	ret = regmap_read(chg->regmap, MAX77843_CHG_REG_CHG_DTLS_01, &details);
	if (ret)
		return ret;

	switch (details & MAX77843_CHG_DTLS_MASK) {
	case MAX77843_CHG_PQ_MODE:
	case MAX77843_CHG_CC_MODE:
	case MAX77843_CHG_CV_MODE:
		*val = POWER_SUPPLY_STATUS_CHARGING;
		break;
	case MAX77843_CHG_TO_MODE:
	case MAX77843_CHG_DO_MODE:
		*val = POWER_SUPPLY_STATUS_FULL;
		break;
	default:
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	}

	return 0;
}

static int max77843_charger_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	struct max77843_charger *chg = power_supply_get_drvdata(psy);
	unsigned int reg;
	int ret;

	guard(mutex)(&chg->lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = chg->online;
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		return max77843_get_status(chg, &val->intval);
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = chg->temp_ok ? POWER_SUPPLY_HEALTH_GOOD :
					     POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
		return 0;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = chg->input_current_ua;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = regmap_read(chg->regmap, MAX77843_CHG_REG_CHG_CNFG_02, &reg);
		if (ret)
			return ret;
		val->intval = (reg & MAX77843_CHG_FAST_CHG_CURRENT_MASK) *
			      MAX77843_CHG_FAST_CHG_CURRENT_STEP;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = regmap_read(chg->regmap, MAX77843_CHG_REG_CHG_CNFG_04, &reg);
		if (ret)
			return ret;
		val->intval = max77843_reg_to_voltage(reg & CNFG_04_CV_PRM);
		return 0;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "MAX77843";
		return 0;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Maxim Integrated";
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc max77843_charger_desc = {
	.name		= "max77843-charger",
	.type		= POWER_SUPPLY_TYPE_USB,
	.properties	= max77843_charger_props,
	.num_properties	= ARRAY_SIZE(max77843_charger_props),
	.get_property	= max77843_charger_get_property,
};

static int max77843_charger_init_chip(struct max77843_charger *chg)
{
	struct power_supply_battery_info *info = chg->info;
	int term_ua = clamp(info->charge_term_current_ua,
			    MAX77843_CHG_TOP_OFF_CURRENT_MIN,
			    MAX77843_CHG_TOP_OFF_CURRENT_MAX);
	const struct reg_sequence settings[] = {
		{ MAX77843_CHG_REG_CHG_CNFG_01,
		  FIELD_PREP(CNFG_01_FCHGTIME, CNFG_01_FCHGTIME_12H) |
		  FIELD_PREP(CNFG_01_RSTRT, CNFG_01_RSTRT_100MV) },
		{ MAX77843_CHG_REG_CHG_CNFG_03,
		  FIELD_PREP(CNFG_03_TO_TIME, CNFG_03_TO_TIME_70MIN) |
		  (term_ua - MAX77843_CHG_TOP_OFF_CURRENT_MIN) /
		  MAX77843_CHG_TOP_OFF_CURRENT_STEP },
	};
	int ret;

	ret = max77843_set_charging(chg, false);
	if (ret)
		return ret;

	ret = regmap_update_bits(chg->regmap, MAX77843_CHG_REG_CHG_CNFG_06,
				 MAX77843_CHG_WRITE_CAP_UNBLOCK,
				 MAX77843_CHG_WRITE_CAP_UNBLOCK);
	if (ret)
		return ret;

	ret = regmap_multi_reg_write(chg->regmap, settings, ARRAY_SIZE(settings));
	if (ret)
		return ret;

	ret = max77843_set_charge_current(chg);
	if (ret)
		return ret;

	ret = regmap_update_bits(chg->regmap, MAX77843_CHG_REG_CHG_CNFG_04,
				 CNFG_04_CV_PRM,
				 max77843_voltage_to_reg(info->voltage_max_design_uv));
	if (ret)
		return ret;

	ret = max77843_set_input_current(chg, INPUT_CURRENT_SDP_UA);
	if (ret)
		return ret;

	return regmap_update_bits(chg->regmap, MAX77843_CHG_REG_CHG_CNFG_00,
				  CNFG_00_WDTEN, CNFG_00_WDTEN);
}

/* As the bootloader leaves it: the system runs from USB, the battery rests. */
static void max77843_charger_stop(void *data)
{
	struct max77843_charger *chg = data;

	mutex_lock(&chg->lock);
	chg->stopped = true;
	regmap_update_bits(chg->regmap, MAX77843_CHG_REG_CHG_CNFG_00,
			   MAX77843_CHG_MASK | CNFG_00_WDTEN, 0);
	mutex_unlock(&chg->lock);
}

static int max77843_charger_probe(struct platform_device *pdev)
{
	struct max77693_dev *max77843 = dev_get_drvdata(pdev->dev.parent);
	struct power_supply_config config = {};
	struct device *dev = &pdev->dev;
	struct regmap_irq_chip_data *irq_data;
	struct max77843_charger *chg;
	int ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = dev;
	chg->regmap = max77843->regmap_chg;
	platform_set_drvdata(pdev, chg);
	ret = devm_mutex_init(dev, &chg->lock);
	if (ret)
		return ret;

	chg->temp = devm_iio_channel_get(dev, "battery-temp");
	if (IS_ERR(chg->temp))
		return dev_err_probe(dev, PTR_ERR(chg->temp), "no battery temperature\n");

	if (of_property_present(dev->of_node, "extcon")) {
		chg->edev = extcon_get_edev_by_phandle(dev, 0);
		if (IS_ERR(chg->edev))
			return dev_err_probe(dev, PTR_ERR(chg->edev), "no cable detection\n");
	}

	config.drv_data = chg;
	config.fwnode = dev_fwnode(dev);
	chg->psy = devm_power_supply_register(dev, &max77843_charger_desc, &config);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy), "cannot register\n");

	ret = power_supply_get_battery_info(chg->psy, &chg->info);
	if (ret)
		return dev_err_probe(dev, ret, "no battery description\n");
	if (chg->info->voltage_max_design_uv <= 0 ||
	    chg->info->constant_charge_current_max_ua <= 0 ||
	    chg->info->temp_min == INT_MIN || chg->info->temp_max == INT_MAX)
		return dev_err_probe(dev, -EINVAL,
				     "the battery's voltage, current or temperature limits are missing\n");

	ret = max77843_charger_init_chip(chg);
	if (ret)
		return dev_err_probe(dev, ret, "cannot set up the charger\n");

	ret = devm_add_action_or_reset(dev, max77843_charger_stop, chg);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &chg->work, max77843_charger_work);
	if (ret)
		return ret;

	ret = devm_regmap_add_irq_chip(dev, chg->regmap, max77843->irq,
				       IRQF_TRIGGER_LOW | IRQF_ONESHOT | IRQF_SHARED,
				       0, &max77843_charger_irq_chip, &irq_data);
	if (ret)
		return dev_err_probe(dev, ret, "cannot add interrupts\n");

	ret = devm_request_threaded_irq(dev, regmap_irq_get_virq(irq_data, 0), NULL,
					max77843_charger_irq, IRQF_ONESHOT,
					"max77843-chgin", chg);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request the interrupt\n");

	queue_delayed_work(system_freezable_wq, &chg->work, 0);

	return 0;
}

static void max77843_charger_shutdown(struct platform_device *pdev)
{
	max77843_charger_stop(platform_get_drvdata(pdev));
}

static const struct of_device_id max77843_charger_of_match[] = {
	{ .compatible = "maxim,max77843-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77843_charger_of_match);

static struct platform_driver max77843_charger_driver = {
	.driver = {
		.name = "max77843-charger",
		.of_match_table = max77843_charger_of_match,
	},
	.probe = max77843_charger_probe,
	.shutdown = max77843_charger_shutdown,
};
module_platform_driver(max77843_charger_driver);

MODULE_DESCRIPTION("Maxim MAX77843 charger driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
