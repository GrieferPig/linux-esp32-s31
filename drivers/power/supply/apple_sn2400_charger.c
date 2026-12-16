// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple SN2400 USB charger driver
 *
 * Copyright (c) 2026 Paul Praschl <praschlpaul@g-p.at>
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/hwmon.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/limits.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/mux/consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#include "apple_tristar_accessory.h"

#define SN2400_REG_STATUS		0x07
#define SN2400_STATUS_VBUS		BIT(5)
#define SN2400_STATUS_CHARGING		BIT(7)

#define SN2400_REG_INPUT_LIMIT		0x09
/*
 * iOS AppleSN2400ChargerFunction writes the battery charge-current cap here,
 * min(mA, 2550) / 10, and 0 to stop charging while the input stays on: that
 * is how AppleARMPMUCharger's chargeLimit 0 (IsCharging false,
 * PredictiveChargingInhibit, the PoSM SoC hold) reaches the charger.
 */
#define SN2400_REG_CHARGE_LIMIT		0x0d
#define SN2400_REG_CONTROL		0x10
#define SN2400_CONTROL_SPREAD_SPECTRUM	GENMASK(1, 0)
#define SN2400_CONTROL_RESERVED		BIT(2)
#define SN2400_CONTROL_OFF		BIT(3)

#define SN2400_REG_ADC_CONTROL		0x11
#define SN2400_ADC_CHANNEL_MASK		GENMASK(3, 1)
#define SN2400_ADC_CHANNEL_VBUS		0
#define SN2400_ADC_CHANNEL_IBUS		BIT(1)
/* iOS names channel 6 both "vdd_main" and "vbat": 2.5 V + 10 mV/LSB */
#define SN2400_ADC_CHANNEL_VDD_MAIN	6
/* iOS "tjunc": the die, about 1.8276 K/LSB from 0 K */
#define SN2400_ADC_CHANNEL_TJUNC		8
#define SN2400_ADC_START			BIT(4)
#define SN2400_REG_ADC_DATA		0x12

#define SN2400_INPUT_MIN_UA		90000
#define SN2400_INPUT_START_UA		300000
#define SN2400_INPUT_STEP_UA		25000
#define SN2400_INPUT_HW_MAX_UA		2000000
#define SN2400_INPUT_REG_STEP_UA	10000

#define SN2400_MAX_VBUS_DROOP_UV	400000
/* Below this a droop counts; above it VBUS is healthy whatever the no-load value */
#define SN2400_DROOP_FLOOR_UV		4600000
/* A limit learned from a droop is tried again after this long without one */
#define SN2400_RELEARN_MS		120000
#define SN2400_MIN_VBUS_UV		4000000
#define SN2400_FAST_POLL_MS		300
#define SN2400_STABLE_POLL_MS		2000
#define SN2400_VBUS_DETACH_MS		5000
/* USB 2.0: 2.5 mA suspended, 100 mA until a configuration is set */
#define SN2400_USB_SUSPEND_UA		2500
#define SN2400_USB_UNCONFIGURED_UA	100000
/* A host configures within a second or two of a reset */
#define SN2400_USB_ENUM_MS		10000
#define SN2400_ADC_POLL_US		5000
#define SN2400_ADC_TIMEOUT_US		100000

#define SN2400_REG_HDQ			0x1d

/*
 * The battery's temperature, from the gauge that monitors the same battery,
 * against the monitored battery's operating-range-celsius (outside it: no
 * input, the phone runs on its battery) and alert-celsius (outside it: the
 * input is held at SN2400_THERMAL_REDUCED_UA). Each limit is left only
 * SN2400_THERMAL_HYST_DC inside it. Without a reading for
 * SN2400_THERMAL_STALE_MS the input is reduced, never cut off.
 */
#define SN2400_THERMAL_POLL_MS		5000
#define SN2400_THERMAL_STALE_MS		60000
#define SN2400_THERMAL_HYST_DC		20
#define SN2400_THERMAL_REDUCED_UA	500000

/*
 * Charge control from userspace (control mode without apple,keep-charge-limit):
 * constant_charge_current caps 0x0d between SN2400_CHARGE_MIN_UA and the
 * monitored battery's constant-charge-current-max (iOS's own ceiling, ADT
 * charge-limits[0]); charge_behaviour inhibit-charge writes 0x0d = 0 and keeps
 * the input on, force-discharge also turns the input off. The charge limit
 * (charge_end, charge_start) holds the charge the same way. Anything but
 * normal charging needs a gauge capacity no older than
 * SN2400_THERMAL_STALE_MS and above SN2400_CHARGE_FLOOR_PCT; without one the
 * charger charges as normal.
 */
#define SN2400_CHARGE_MIN_UA		100000
#define SN2400_CHARGE_FLOOR_PCT		10
#define SN2400_CHARGE_FLOOR_HYST_PCT	5
#define SN2400_CHARGE_BEHAVIOURS \
	(BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) | \
	 BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) | \
	 BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE))

/*
 * A board whose charger node has "apple,read-only" gets a driver that only
 * reads the status, input-limit and control registers and leaves the charger
 * as the bootloader programmed it: no foldback, no ADC, nothing written on
 * remove, shutdown or suspend. Every other board keeps the full charging
 * policy. This parameter overrides the DT for testing; it is read at probe,
 * so a built-in driver applies a new value when the device is bound again.
 */
static int control = -1;
module_param(control, int, 0644);
MODULE_PARM_DESC(control,
		 "Charger control: -1 = follow the DT (default), 0 = read-only, 1 = run the charging policy");

/*
 * Charge limit, opt-in: with VBUS present, battery charging stops at the end
 * threshold (the charge current limit 0x0d goes to 0; the input still
 * powers the phone, so the battery is neither charged nor drained) and
 * resumes below the start threshold. A lithium-ion cell kept full ages
 * faster; iOS calls this optimized charging. The thresholds are added to
 * the monitored battery's power supply as charge_control_{start,end}_threshold,
 * where UPower and desktop battery settings look for them. Off by default
 * (end 100); these parameters set the values at probe.
 */
static unsigned int charge_end = 100;
module_param(charge_end, uint, 0444);
MODULE_PARM_DESC(charge_end, "Stop charging at this battery percentage (default 100 = no limit)");

static unsigned int charge_start = 75;
module_param(charge_start, uint, 0444);
MODULE_PARM_DESC(charge_start, "Resume charging below this battery percentage (default 75; at most the end)");

enum sn2400_thermal_level {
	SN2400_THERMAL_NORMAL,
	SN2400_THERMAL_REDUCED,
	SN2400_THERMAL_OFF,
};

enum sn2400_charge_mode {
	SN2400_CHARGE_NORMAL,
	SN2400_CHARGE_INHIBIT,
	SN2400_CHARGE_DISCHARGE,
};

enum sn2400_foldback_state {
	SN2400_FOLDBACK_IDLE,
	SN2400_FOLDBACK_NOLOAD,
	SN2400_FOLDBACK_PROBE,
	SN2400_FOLDBACK_DEBOUNCE,
	SN2400_FOLDBACK_SETTLE,
};

struct sn2400_charger {
	struct device *dev;
	struct regmap *regmap;
	struct mux_state *hdq_mux;
	struct power_supply *psy;
	struct delayed_work work;
	/* Protects cached power-supply data and the stopped flag. */
	struct mutex lock;
	/* Serializes conversions: the work and hwmon share 0x11/0x12. */
	struct mutex adc_lock;
	/*
	 * Lightning accessory policy (USB host mode for the camera adapter),
	 * on boards whose charger names the Tristar and the role switch. Its
	 * lock serializes the policy's Tristar accesses and the calls below.
	 */
	struct tristar_accessory *acc;
	struct mutex acc_lock;
	enum sn2400_foldback_state state;
	unsigned int max_input_ua;
	unsigned int session_max_input_ua;
	/* The USB session ended (grant 0): learn the next source anew */
	bool session_reset;
	/* What the USB host allows (dwc2 vbus_draw); 0 = no USB session */
	unsigned int usb_grant_ua;
	/* When VBUS last drooped (the limit was lowered) */
	unsigned long droop_at;
	/* The cap the probe stopped at; 0 when VBUS droop stopped it */
	unsigned int settle_cap_ua;
	/* A USB host configured the device during this VBUS session */
	bool usb_configured;
	/* Whether the last cap came from a USB host (-1 none yet), for the log */
	int usb_host_logged;
	unsigned long vbus_since;
	unsigned int max_charge_ua;
	unsigned int target_limit_ua;
	unsigned int input_limit_ua;
	unsigned int vbus_noload_uv;
	unsigned int status;
	int status_error;
	int vbus_uv;
	int ibus_ua;
	unsigned long vbus_absent_since;
	bool vbus_absent;
	bool stopped;
	bool control;
	/* Battery temperature limits in 0.1 C; thermal: any are given */
	int temp_min, temp_max, temp_alert_min, temp_alert_max;
	bool thermal;
	struct fwnode_handle *battery;
	struct power_supply *gauge;
	enum sn2400_thermal_level thermal_level;
	unsigned long thermal_checked;
	unsigned long temp_read_at;
	bool temp_read;
	/* Charge limit: thresholds in percent, and whether it holds now */
	unsigned int charge_start, charge_end;
	bool charge_held;
	/* The thresholds were offered on the gauge's power supply... */
	bool charge_ext;
	/* ... and are registered there, with their remove action */
	bool charge_ext_reg;
	/* The input is known to be off (0x10 OFF, 0x09 = 0) */
	bool input_off;
	/* 0x0d may be changed at runtime: control mode, no keep-charge-limit */
	bool charge_control;
	/* Userspace settings, under lock */
	unsigned int charge_ua;
	enum power_supply_charge_behaviour behaviour;
	/* Work state: last 0x0d written (-1 unknown), the applied mode */
	int charge_reg;
	enum sn2400_charge_mode mode;
	/* At or below SN2400_CHARGE_FLOOR_PCT; cleared a little above it */
	bool low;
	int capacity;
	unsigned long capacity_read_at;
	bool capacity_read;
};

static int sn2400_read_adc(struct sn2400_charger *charger,
			   unsigned int channel, int *result)
{
	unsigned int value;
	int ret;

	mutex_lock(&charger->adc_lock);
	ret = regmap_write(charger->regmap, SN2400_REG_ADC_CONTROL,
			   (channel & SN2400_ADC_CHANNEL_MASK) |
			   SN2400_ADC_START);
	if (!ret)
		ret = regmap_read_poll_timeout(charger->regmap,
					       SN2400_REG_ADC_CONTROL, value,
					       !(value & SN2400_ADC_START),
					       SN2400_ADC_POLL_US,
					       SN2400_ADC_TIMEOUT_US);
	if (!ret)
		ret = regmap_read(charger->regmap, SN2400_REG_ADC_DATA,
				  &value);
	mutex_unlock(&charger->adc_lock);
	if (ret)
		return ret;

	switch (channel) {
	case SN2400_ADC_CHANNEL_VBUS:
		*result = value * 25000;
		break;
	case SN2400_ADC_CHANNEL_IBUS:
		/* iOS AppleSN2400Charger: 78/10000 A per LSB */
		*result = value * 7800;
		break;
	case SN2400_ADC_CHANNEL_VDD_MAIN:
		*result = 2500000 + value * 10000;
		break;
	case SN2400_ADC_CHANNEL_TJUNC:
		/* iOS: (value * 3900 - 581300) / 2134.4, in degrees C */
		*result = value * 1827553 / 1000 - 272399;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int sn2400_read_vbus(struct sn2400_charger *charger, int *vbus_uv)
{
	int ret;

	ret = sn2400_read_adc(charger, SN2400_ADC_CHANNEL_VBUS, vbus_uv);
	if (ret)
		return ret;

	return *vbus_uv >= SN2400_MIN_VBUS_UV ? 0 : -ERANGE;
}

static unsigned int sn2400_encode_input_limit(unsigned int input_ua)
{
	return (input_ua - SN2400_INPUT_MIN_UA) /
		SN2400_INPUT_REG_STEP_UA;
}

static unsigned int sn2400_decode_input_limit(unsigned int value)
{
	return SN2400_INPUT_MIN_UA + value * SN2400_INPUT_REG_STEP_UA;
}

static int sn2400_set_input_limit(struct sn2400_charger *charger,
				  unsigned int input_ua,
				  unsigned int *applied_ua)
{
	unsigned int input_reg = 0;
	unsigned int control;
	int deselect_ret;
	int ret;

	if (input_ua) {
		input_ua = clamp(input_ua, SN2400_INPUT_MIN_UA,
				 SN2400_INPUT_HW_MAX_UA);
		input_reg = sn2400_encode_input_limit(input_ua);
		input_ua = sn2400_decode_input_limit(input_reg);
	}

	if (!input_ua) {
		control = SN2400_CONTROL_RESERVED | SN2400_CONTROL_OFF;
		ret = regmap_write(charger->regmap, SN2400_REG_CONTROL,
				   control);
		if (!ret)
			ret = regmap_write(charger->regmap,
					   SN2400_REG_INPUT_LIMIT, 0);
		charger->input_off = !ret;
		if (!ret)
			*applied_ua = 0;

		return ret;
	}

	charger->input_off = false;

	/*
	 * Give the charger the HDQ bus before enabling its input path. The
	 * control-before-limit order is required by the D111 firmware sequence.
	 */
	ret = mux_state_select(charger->hdq_mux);
	if (ret)
		return ret;

	control = SN2400_CONTROL_SPREAD_SPECTRUM |
		  SN2400_CONTROL_RESERVED;
	ret = regmap_write(charger->regmap, SN2400_REG_CONTROL, control);
	if (ret)
		goto disable;

	ret = regmap_write(charger->regmap, SN2400_REG_INPUT_LIMIT, input_reg);
	if (ret)
		goto disable;

	goto out_deselect;

disable:
	regmap_write(charger->regmap, SN2400_REG_CONTROL,
		     SN2400_CONTROL_RESERVED | SN2400_CONTROL_OFF);
	input_ua = 0;

out_deselect:
	deselect_ret = mux_state_deselect(charger->hdq_mux);
	if (!ret && deselect_ret) {
		regmap_write(charger->regmap, SN2400_REG_CONTROL,
			     SN2400_CONTROL_RESERVED | SN2400_CONTROL_OFF);
		input_ua = 0;
		ret = deselect_ret;
	}

	if (!ret)
		*applied_ua = input_ua;

	return ret;
}

static int sn2400_disable_input(struct sn2400_charger *charger)
{
	unsigned int applied_ua;

	return sn2400_set_input_limit(charger, 0, &applied_ua);
}

static void sn2400_cache(struct sn2400_charger *charger, int error,
			 unsigned int status, int vbus_uv, int ibus_ua,
			 unsigned int input_limit_ua)
{
	bool changed;

	mutex_lock(&charger->lock);
	changed = charger->status_error != error ||
		  (!error && (charger->status != status ||
			      charger->vbus_uv != vbus_uv ||
			      charger->ibus_ua != ibus_ua ||
			      charger->input_limit_ua != input_limit_ua));
	charger->status_error = error;
	if (!error) {
		charger->status = status;
		charger->vbus_uv = vbus_uv;
		charger->ibus_ua = ibus_ua;
		charger->input_limit_ua = input_limit_ua;
	}
	mutex_unlock(&charger->lock);

	if (changed && charger->psy)
		power_supply_changed(charger->psy);
}

static void sn2400_schedule(struct sn2400_charger *charger,
			    unsigned int delay_ms)
{
	mutex_lock(&charger->lock);
	if (!charger->stopped)
		schedule_delayed_work(&charger->work,
				      msecs_to_jiffies(delay_ms));
	mutex_unlock(&charger->lock);
}

/*
 * A source droops when VBUS falls well below its no-load value and also out of
 * the healthy range. Hub and dock ports often sit at 5.2-5.3 V unloaded: 0.4 V
 * below that is still a good 4.9 V, and backing off there capped the iPhone 7
 * at 270 mA on a port that grants 500.
 */
static bool sn2400_vbus_drooped(struct sn2400_charger *charger, int vbus_uv)
{
	bool drooped = vbus_uv < SN2400_DROOP_FLOOR_UV &&
		       charger->vbus_noload_uv > vbus_uv &&
		       charger->vbus_noload_uv - vbus_uv > SN2400_MAX_VBUS_DROOP_UV;

	if (drooped)
		dev_info_ratelimited(charger->dev,
				     "VBUS droop: %d mV, %d mV unloaded: lowering the input limit\n",
				     vbus_uv / 1000, charger->vbus_noload_uv / 1000);
	return drooped;
}

/*
 * Whether a USB host is behind VBUS. The device controller reports 0 mA
 * without a session and 2 mA when the bus is suspended, which is also what
 * it reports on a dedicated charger: nothing enumerates the device there and
 * the idle lines look like a suspended bus. So a suspended bus is a host only
 * if a host configured the device during this VBUS session. A reset without
 * a configuration (100 mA) counts as a host for SN2400_USB_ENUM_MS.
 */
static bool sn2400_usb_host(struct sn2400_charger *charger, unsigned int grant)
{
	if (!grant)
		return false;
	if (READ_ONCE(charger->usb_configured))
		return true;
	if (grant <= SN2400_USB_SUSPEND_UA)
		return false;

	return time_is_after_jiffies(charger->vbus_since +
				     msecs_to_jiffies(SN2400_USB_ENUM_MS));
}

/*
 * A USB host session caps the input at what the host allows (500 mA from a
 * USB 2.0 port, more after an Apple host's grant). Without a host, as on a
 * wall adapter, the VBUS-droop foldback alone finds the limit.
 */
static unsigned int sn2400_input_cap(struct sn2400_charger *charger)
{
	unsigned int grant = READ_ONCE(charger->usb_grant_ua);
	unsigned int cap = charger->session_max_input_ua;

	if (sn2400_usb_host(charger, grant))
		cap = min(cap, grant);
	if (charger->acc) {
		unsigned int ma = 0;

		mutex_lock(&charger->acc_lock);
		if (tristar_accessory_holds(charger->acc, &ma) && ma)
			cap = min(cap, ma * 1000);
		mutex_unlock(&charger->acc_lock);
	}
	if (charger->thermal_level == SN2400_THERMAL_REDUCED)
		cap = min(cap, SN2400_THERMAL_REDUCED_UA);

	return cap;
}

/* Tell the accessory policy what the USB host allows, once per poll. */
static void sn2400_accessory_report(struct sn2400_charger *charger)
{
	if (!charger->acc)
		return;
	mutex_lock(&charger->acc_lock);
	tristar_accessory_report(charger->acc,
				 READ_ONCE(charger->usb_grant_ua) / 1000, false);
	mutex_unlock(&charger->acc_lock);
}

static void sn2400_put_tristar(void *data)
{
	put_device(&((struct i2c_client *)data)->dev);
}

/*
 * The Lightning accessory policy runs on boards whose charger names the
 * Tristar (apple,tristar) and the port's role switch
 * (apple,usb-role-switch). The SN2400 itself never touches the Tristar.
 */
static int sn2400_accessory_probe(struct sn2400_charger *charger)
{
	struct device *dev = charger->dev;
	struct i2c_client *tristar;
	struct device_node *np;
	int ret;

	if (!IS_ENABLED(CONFIG_APPLE_TRISTAR_ACCESSORY) ||
	    !IS_REACHABLE(CONFIG_APPLE_TRISTAR_CHARGER))
		return 0;
	np = of_parse_phandle(dev->of_node, "apple,tristar", 0);
	if (!np)
		return 0;
	tristar = of_find_i2c_device_by_node(np);
	of_node_put(np);
	if (!tristar)
		return dev_err_probe(dev, -EPROBE_DEFER, "Tristar not available yet\n");
	ret = devm_add_action_or_reset(dev, sn2400_put_tristar, tristar);
	if (ret)
		return ret;

	return tristar_accessory_probe(dev, tristar, &charger->acc_lock,
				       &charger->acc);
}

/*
 * The level for battery temperature @temp (0.1 C), coming from @level: a
 * limit is crossed at the limit, and left SN2400_THERMAL_HYST_DC inside it.
 */
static enum sn2400_thermal_level
sn2400_thermal_level(const struct sn2400_charger *charger,
		     enum sn2400_thermal_level level, int temp)
{
	int hyst;

	hyst = level == SN2400_THERMAL_OFF ? SN2400_THERMAL_HYST_DC : 0;
	if (temp <= charger->temp_min + hyst ||
	    temp >= charger->temp_max - hyst)
		return SN2400_THERMAL_OFF;

	hyst = level != SN2400_THERMAL_NORMAL ? SN2400_THERMAL_HYST_DC : 0;
	if (temp <= charger->temp_alert_min + hyst ||
	    temp >= charger->temp_alert_max - hyst)
		return SN2400_THERMAL_REDUCED;

	return SN2400_THERMAL_NORMAL;
}

struct sn2400_gauge_match {
	struct fwnode_handle *battery;
	struct power_supply *psy;
};

static int sn2400_match_gauge(struct power_supply *psy, void *data)
{
	struct sn2400_gauge_match *match = data;
	struct fwnode_handle *battery;

	if (psy->desc->type != POWER_SUPPLY_TYPE_BATTERY || !psy->dev.fwnode)
		return 0;

	battery = fwnode_find_reference(psy->dev.fwnode, "monitored-battery", 0);
	if (IS_ERR(battery))
		return 0;
	fwnode_handle_put(battery);
	if (battery != match->battery)
		return 0;

	get_device(&psy->dev);
	match->psy = psy;
	return 1;
}

static const enum power_supply_property sn2400_charge_limit_props[] = {
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
};

/*
 * Userspace charge control, shared by the charger and the gauge's battery.
 * The work applies it at once; the limits are checked here.
 */
static int sn2400_set_charge_control(struct sn2400_charger *charger,
				     enum power_supply_property psp, int value)
{
	if (!charger->charge_control)
		return -EPERM;

	switch (psp) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		/* Never above the battery's limit, iOS's own ceiling. */
		if (value < SN2400_CHARGE_MIN_UA ||
		    value > charger->max_charge_ua)
			return -EINVAL;
		value -= value % SN2400_INPUT_REG_STEP_UA;
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		if (value < 0 ||
		    value > POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE ||
		    !(SN2400_CHARGE_BEHAVIOURS & BIT(value)))
			return -EINVAL;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (value < 0 || value > 100)
			return -EINVAL;
		break;
	default:
		return -EINVAL;
	}

	/* The start applies up to the end: either may be written first. */
	mutex_lock(&charger->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		charger->charge_ua = value;
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		charger->behaviour = value;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		charger->charge_start = value;
		break;
	default:
		charger->charge_end = value;
		break;
	}
	/* Read the capacity and apply the change at the next run, now. */
	WRITE_ONCE(charger->thermal_checked, 0);
	if (!charger->stopped)
		mod_delayed_work(system_percpu_wq, &charger->work, 0);
	mutex_unlock(&charger->lock);

	power_supply_changed(charger->psy);
	return 0;
}

static int sn2400_charge_limit_get(struct power_supply *psy,
				   const struct power_supply_ext *ext,
				   void *data, enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct sn2400_charger *charger = data;

	mutex_lock(&charger->lock);
	if (psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD)
		val->intval = charger->charge_start;
	else if (psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD)
		val->intval = charger->charge_end;
	else
		val->intval = charger->behaviour;
	mutex_unlock(&charger->lock);
	return 0;
}

static int sn2400_charge_limit_set(struct power_supply *psy,
				   const struct power_supply_ext *ext,
				   void *data, enum power_supply_property psp,
				   const union power_supply_propval *val)
{
	return sn2400_set_charge_control(data, psp, val->intval);
}

static int sn2400_charge_limit_writeable(struct power_supply *psy,
					 const struct power_supply_ext *ext,
					 void *data, enum power_supply_property psp)
{
	return 1;
}

static const struct power_supply_ext sn2400_charge_limit_ext = {
	.name = "apple-sn2400-charge-limit",
	.charge_behaviours = SN2400_CHARGE_BEHAVIOURS,
	.properties = sn2400_charge_limit_props,
	.num_properties = ARRAY_SIZE(sn2400_charge_limit_props),
	.get_property = sn2400_charge_limit_get,
	.set_property = sn2400_charge_limit_set,
	.property_is_writeable = sn2400_charge_limit_writeable,
};

static void sn2400_charge_limit_unregister(void *data)
{
	struct sn2400_charger *charger = data;

	/* A gauge being unregistered has taken its sysfs files along */
	if (!READ_ONCE(charger->gauge->removing))
		power_supply_unregister_extension(charger->gauge,
						  &sn2400_charge_limit_ext);
}

/* The thresholds on the gauge's power supply, once it is found */
static void sn2400_charge_limit_register(struct sn2400_charger *charger)
{
	int ret;

	if (charger->charge_ext || !charger->gauge || !charger->charge_control)
		return;
	charger->charge_ext = true;
	ret = power_supply_register_extension(charger->gauge,
					      &sn2400_charge_limit_ext,
					      charger->dev, charger);
	if (!ret)
		ret = devm_add_action_or_reset(charger->dev,
					       sn2400_charge_limit_unregister,
					       charger);
	charger->charge_ext_reg = !ret;
	if (ret)
		dev_warn(charger->dev, "no charge limit on %s: %pe\n",
			 charger->gauge->desc->name, ERR_PTR(ret));
}

/*
 * The gauge of the monitored battery, once it has registered. A charger that
 * may change its charge limit then gives the gauge's battery the thresholds
 * and charge_behaviour, where desktops look for them.
 */
/*
 * The gauge was unregistered (its driver unbound, its 1-Wire slave removed):
 * let it go, so that the gauge registered after it is found. Its power
 * supply is gone from sysfs, the charge limit's files with it, so the
 * extension is not unregistered from it (that would remove the files
 * again); its small registration stays with the old power supply.
 */
static void sn2400_drop_gauge(struct sn2400_charger *charger)
{
	if (charger->charge_ext_reg)
		devm_remove_action(charger->dev, sn2400_charge_limit_unregister,
				   charger);
	charger->charge_ext = false;
	charger->charge_ext_reg = false;
	/* (its driver may be gone too: the device's name, not its desc) */
	dev_info(charger->dev, "gauge %s went away\n",
		 dev_name(&charger->gauge->dev));
	put_device(&charger->gauge->dev);
	charger->gauge = NULL;
}

static void sn2400_find_gauge(struct sn2400_charger *charger)
{
	if (charger->gauge && READ_ONCE(charger->gauge->removing))
		sn2400_drop_gauge(charger);
	if (!charger->gauge) {
		struct sn2400_gauge_match match = { .battery = charger->battery };

		power_supply_for_each_psy(&match, sn2400_match_gauge);
		charger->gauge = match.psy;
	}
	sn2400_charge_limit_register(charger);
}

/*
 * Follow the battery temperature, read from the gauge by
 * sn2400_update_gauge(). Returns whether the level changed.
 */
static bool sn2400_update_thermal(struct sn2400_charger *charger)
{
	enum sn2400_thermal_level level = charger->thermal_level;
	union power_supply_propval val;
	int ret = -ENODEV;

	if (charger->gauge)
		ret = power_supply_get_property(charger->gauge,
						POWER_SUPPLY_PROP_TEMP, &val);

	if (!ret) {
		charger->temp_read = true;
		charger->temp_read_at = jiffies;
		level = sn2400_thermal_level(charger, level, val.intval);
	} else if (!charger->temp_read ||
		   time_is_before_jiffies(charger->temp_read_at +
					  msecs_to_jiffies(SN2400_THERMAL_STALE_MS))) {
		/* No temperature: charge, but slowly; off stays off. */
		if (level == SN2400_THERMAL_NORMAL)
			level = SN2400_THERMAL_REDUCED;
	}

	if (level == charger->thermal_level)
		return false;

	if (ret)
		dev_warn(charger->dev,
			 "no battery temperature (%d): input up to %u mA\n",
			 ret, SN2400_THERMAL_REDUCED_UA / 1000);
	else if (level == SN2400_THERMAL_OFF)
		dev_warn(charger->dev, "battery at %s%d.%d C: input off\n",
			 val.intval < 0 ? "-" : "", abs(val.intval) / 10,
			 abs(val.intval) % 10);
	else if (level == SN2400_THERMAL_REDUCED)
		dev_info(charger->dev, "battery at %s%d.%d C: input up to %u mA\n",
			 val.intval < 0 ? "-" : "", abs(val.intval) / 10,
			 abs(val.intval) % 10, SN2400_THERMAL_REDUCED_UA / 1000);
	else
		dev_info(charger->dev, "battery at %s%d.%d C: input as allowed\n",
			 val.intval < 0 ? "-" : "", abs(val.intval) / 10,
			 abs(val.intval) % 10);
	charger->thermal_level = level;

	return true;
}

static bool sn2400_charge_control_active(struct sn2400_charger *charger)
{
	bool active;

	mutex_lock(&charger->lock);
	active = charger->behaviour != POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO ||
		 charger->charge_end < 100;
	mutex_unlock(&charger->lock);

	return active;
}

static void sn2400_read_capacity(struct sn2400_charger *charger)
{
	union power_supply_propval val;
	int ret = -ENODEV;

	if (charger->gauge)
		ret = power_supply_get_property(charger->gauge,
						POWER_SUPPLY_PROP_CAPACITY,
						&val);
	if (ret || val.intval < 0 || val.intval > 100)
		return;

	charger->capacity = val.intval;
	charger->capacity_read_at = jiffies;
	charger->capacity_read = true;
}

/*
 * Every SN2400_THERMAL_POLL_MS: the battery temperature for the guard, and
 * the capacity while charge control needs it.
 */
static void sn2400_update_gauge(struct sn2400_charger *charger)
{
	unsigned long checked = READ_ONCE(charger->thermal_checked);

	if (!charger->thermal && !charger->charge_control)
		return;
	if (checked && time_is_after_jiffies(checked +
				msecs_to_jiffies(SN2400_THERMAL_POLL_MS)))
		return;
	WRITE_ONCE(charger->thermal_checked, jiffies ?: 1);

	sn2400_find_gauge(charger);
	if (charger->charge_control && sn2400_charge_control_active(charger))
		sn2400_read_capacity(charger);
	if (charger->thermal)
		sn2400_update_thermal(charger);
}

static bool sn2400_capacity_fresh(struct sn2400_charger *charger)
{
	return charger->capacity_read &&
	       time_is_after_jiffies(charger->capacity_read_at +
				     msecs_to_jiffies(SN2400_THERMAL_STALE_MS));
}

/*
 * What userspace asked for, as far as the battery allows it: anything but
 * normal charging needs a fresh capacity above SN2400_CHARGE_FLOOR_PCT. The
 * charge limit holds the charge from the end threshold until the capacity
 * falls below the start threshold.
 */
static enum sn2400_charge_mode sn2400_charge_mode(struct sn2400_charger *charger)
{
	enum power_supply_charge_behaviour behaviour;
	unsigned int start, end;

	if (!charger->charge_control)
		return SN2400_CHARGE_NORMAL;

	mutex_lock(&charger->lock);
	behaviour = charger->behaviour;
	end = charger->charge_end;
	start = min(charger->charge_start, end);
	mutex_unlock(&charger->lock);

	if (end >= 100)
		charger->charge_held = false;
	if (behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO && end >= 100)
		return SN2400_CHARGE_NORMAL;
	if (!sn2400_capacity_fresh(charger))
		return SN2400_CHARGE_NORMAL;
	if (charger->capacity <= SN2400_CHARGE_FLOOR_PCT)
		charger->low = true;
	else if (charger->capacity >
		 SN2400_CHARGE_FLOOR_PCT + SN2400_CHARGE_FLOOR_HYST_PCT)
		charger->low = false;
	if (charger->low)
		return SN2400_CHARGE_NORMAL;

	if (behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE)
		return SN2400_CHARGE_DISCHARGE;
	if (behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE)
		return SN2400_CHARGE_INHIBIT;

	if (charger->capacity >= end)
		charger->charge_held = true;
	else if (charger->capacity < start)
		charger->charge_held = false;

	return charger->charge_held ? SN2400_CHARGE_INHIBIT :
				      SN2400_CHARGE_NORMAL;
}

/* Asleep nothing re-checks the capacity: do not charge through the band. */
static bool sn2400_in_band(struct sn2400_charger *charger)
{
	unsigned int start, end;

	mutex_lock(&charger->lock);
	end = charger->charge_end;
	start = min(charger->charge_start, end);
	mutex_unlock(&charger->lock);

	return charger->charge_control && end < 100 &&
	       sn2400_capacity_fresh(charger) && !charger->low &&
	       charger->capacity >= start;
}

static void sn2400_log_charge_mode(struct sn2400_charger *charger,
				   enum sn2400_charge_mode mode)
{
	bool fresh = sn2400_capacity_fresh(charger);
	unsigned int start, end;

	mutex_lock(&charger->lock);
	end = charger->charge_end;
	start = min(charger->charge_start, end);
	mutex_unlock(&charger->lock);

	if (mode == SN2400_CHARGE_DISCHARGE)
		dev_info(charger->dev,
			 "battery at %d %%: input off, running from the battery\n",
			 charger->capacity);
	else if (mode == SN2400_CHARGE_INHIBIT && charger->charge_held)
		dev_info(charger->dev,
			 "battery at %d %%: charging held (charge limit %u..%u %%)\n",
			 charger->capacity, start, end);
	else if (mode == SN2400_CHARGE_INHIBIT)
		dev_info(charger->dev,
			 "battery at %d %%: charging inhibited, running from the input\n",
			 charger->capacity);
	else if (sn2400_charge_control_active(charger) &&
		 (!fresh || charger->low))
		dev_warn(charger->dev,
			 "battery %s: charging as normal despite charge control\n",
			 fresh ? "low" : "capacity unknown");
	else
		dev_info(charger->dev, "charging resumed\n");
}

/*
 * 0x0d: the charge-current cap, or 0 to stop charging with the input on. The
 * suspend handler's choice is quiet: it is undone at resume.
 */
static int sn2400_apply_charge_mode(struct sn2400_charger *charger,
				    enum sn2400_charge_mode mode, bool quiet)
{
	int max_reg = charger->max_charge_ua / SN2400_INPUT_REG_STEP_UA;
	unsigned int charge_ua;
	int reg;
	int ret;

	if (!charger->charge_control)
		return 0;

	mutex_lock(&charger->lock);
	charge_ua = min(charger->charge_ua, charger->max_charge_ua);
	mutex_unlock(&charger->lock);

	reg = mode == SN2400_CHARGE_NORMAL ?
		charge_ua / SN2400_INPUT_REG_STEP_UA : 0;

	/*
	 * A held charge or a lowered cap must stay: check that nothing reset
	 * 0x0d. The default, the full limit, is left alone as before.
	 */
	if (charger->charge_reg >= 0 && charger->charge_reg != max_reg) {
		unsigned int now;

		if (!regmap_read(charger->regmap, SN2400_REG_CHARGE_LIMIT,
				 &now) && now != charger->charge_reg) {
			dev_warn_ratelimited(charger->dev,
					     "charge limit %#04x became %#04x\n",
					     charger->charge_reg, now);
			charger->charge_reg = -1;
		}
	}

	if (reg != charger->charge_reg) {
		ret = regmap_write(charger->regmap, SN2400_REG_CHARGE_LIMIT,
				   reg);
		if (ret) {
			charger->charge_reg = -1;
			return ret;
		}
		charger->charge_reg = reg;
	}

	if (!quiet && mode != charger->mode) {
		WRITE_ONCE(charger->mode, mode);
		sn2400_log_charge_mode(charger, mode);
		power_supply_changed(charger->psy);
	}

	return 0;
}

static void sn2400_log_usb_host(struct sn2400_charger *charger)
{
	unsigned int grant = READ_ONCE(charger->usb_grant_ua);
	bool host = sn2400_usb_host(charger, grant);

	if (charger->usb_host_logged == host)
		return;
	charger->usb_host_logged = host;
	if (host)
		dev_info(charger->dev, "USB host: input up to %u mA\n",
			 sn2400_input_cap(charger) / 1000);
	else
		dev_info(charger->dev,
			 "no USB host (%u mA reported, not configured): VBUS foldback up to %u mA\n",
			 grant / 1000, sn2400_input_cap(charger) / 1000);
}

static int sn2400_raise_input_limit(struct sn2400_charger *charger,
				    unsigned int *input_limit_ua)
{
	unsigned int requested;
	int ret;

	requested = min(charger->target_limit_ua + SN2400_INPUT_STEP_UA,
			sn2400_input_cap(charger));
	ret = sn2400_set_input_limit(charger, requested, input_limit_ua);
	if (!ret)
		charger->target_limit_ua = requested;

	return ret;
}

static int sn2400_lower_input_limit(struct sn2400_charger *charger,
				    unsigned int *input_limit_ua)
{
	unsigned int requested;
	int ret;

	if (charger->target_limit_ua <= SN2400_INPUT_MIN_UA)
		requested = 0;
	else
		requested = max(charger->target_limit_ua - SN2400_INPUT_STEP_UA,
				SN2400_INPUT_MIN_UA);

	ret = sn2400_set_input_limit(charger, requested, input_limit_ua);
	if (!ret)
		charger->target_limit_ua = requested;

	return ret;
}

static void sn2400_charger_work(struct work_struct *work)
{
	struct sn2400_charger *charger =
		container_of(to_delayed_work(work), struct sn2400_charger, work);
	unsigned int input_limit_ua = charger->input_limit_ua;
	unsigned int next_poll_ms = SN2400_STABLE_POLL_MS;
	enum sn2400_charge_mode mode;
	unsigned int status;
	int ibus_ua = 0;
	int vbus_uv = 0;
	int ret;

	sn2400_accessory_report(charger);

	ret = regmap_read(charger->regmap, SN2400_REG_STATUS, &status);
	if (ret)
		goto fail_safe;

	/* Give the battery its charge thresholds even before a cable comes. */
	if (charger->charge_control)
		sn2400_find_gauge(charger);

	if (!(status & SN2400_STATUS_VBUS)) {
		if (input_limit_ua) {
			ret = sn2400_disable_input(charger);
			if (ret)
				goto fail_safe;
			input_limit_ua = 0;
		}
		charger->state = SN2400_FOLDBACK_IDLE;
		charger->target_limit_ua = 0;
		/* A new cable needs a new configuration to count as a host. */
		WRITE_ONCE(charger->usb_configured, false);
		if (!charger->vbus_absent) {
			charger->vbus_absent = true;
			charger->vbus_absent_since = jiffies;
		} else if (time_is_before_jiffies(charger->vbus_absent_since +
				msecs_to_jiffies(SN2400_VBUS_DETACH_MS))) {
			/* A sustained detach starts a new input-current session. */
			charger->session_max_input_ua = charger->max_input_ua;
		}
		sn2400_cache(charger, 0, status, 0, 0, 0);
		goto out_schedule;
	}
	if (charger->vbus_absent &&
	    time_is_before_jiffies(charger->vbus_absent_since +
				   msecs_to_jiffies(SN2400_VBUS_DETACH_MS)))
		charger->session_max_input_ua = charger->max_input_ua;
	if (charger->vbus_absent)
		charger->vbus_since = jiffies;
	charger->vbus_absent = false;
	/*
	 * A cable moved between ports faster than SN2400_VBUS_DETACH_MS still
	 * ends the USB session: the old port's droop limit says nothing about
	 * the new one. Probe again from the full limit.
	 */
	if (READ_ONCE(charger->session_reset)) {
		WRITE_ONCE(charger->session_reset, false);
		charger->session_max_input_ua = charger->max_input_ua;
		charger->settle_cap_ua = 0;
		charger->target_limit_ua = 0;
		charger->state = SN2400_FOLDBACK_IDLE;
	}
	sn2400_log_usb_host(charger);

	sn2400_update_gauge(charger);
	mode = sn2400_charge_mode(charger);
	ret = sn2400_apply_charge_mode(charger, mode, false);
	if (ret)
		goto fail_safe;

	/*
	 * A hot or cold battery, or force-discharge: no input, the phone runs
	 * on its battery. Off until allowed again, then probe anew.
	 */
	if (charger->thermal_level == SN2400_THERMAL_OFF ||
	    mode == SN2400_CHARGE_DISCHARGE) {
		if (!charger->input_off) {
			ret = sn2400_disable_input(charger);
			if (ret)
				goto fail_safe;
		}
		input_limit_ua = 0;
		charger->state = SN2400_FOLDBACK_IDLE;
		charger->target_limit_ua = 0;
		sn2400_cache(charger, 0, status, 0, 0, 0);
		goto out_schedule;
	}

	/* The USB host or the battery temperature lowered the cap: follow it at once. */
	if (charger->state != SN2400_FOLDBACK_IDLE &&
	    charger->state != SN2400_FOLDBACK_NOLOAD &&
	    charger->target_limit_ua > sn2400_input_cap(charger)) {
		ret = sn2400_set_input_limit(charger, sn2400_input_cap(charger),
					     &input_limit_ua);
		if (ret)
			goto fail_safe;
		charger->target_limit_ua = sn2400_input_cap(charger);
		charger->state = SN2400_FOLDBACK_PROBE;
		next_poll_ms = SN2400_FAST_POLL_MS;
		sn2400_cache(charger, 0, status, 0, 0, input_limit_ua);
		goto out_schedule;
	}

	switch (charger->state) {
	case SN2400_FOLDBACK_IDLE:
		ret = sn2400_disable_input(charger);
		if (ret)
			goto fail_safe;
		input_limit_ua = 0;
		charger->state = SN2400_FOLDBACK_NOLOAD;
		next_poll_ms = SN2400_FAST_POLL_MS;
		break;
	case SN2400_FOLDBACK_NOLOAD:
		ret = sn2400_read_vbus(charger, &vbus_uv);
		if (ret)
			goto fail_safe;
		charger->vbus_noload_uv = vbus_uv;
		charger->target_limit_ua = min(sn2400_input_cap(charger),
					       SN2400_INPUT_START_UA);
		ret = sn2400_set_input_limit(charger, charger->target_limit_ua,
					     &input_limit_ua);
		if (ret)
			goto fail_safe;
		charger->state = SN2400_FOLDBACK_PROBE;
		next_poll_ms = SN2400_FAST_POLL_MS;
		break;
	case SN2400_FOLDBACK_PROBE:
		ret = sn2400_read_vbus(charger, &vbus_uv);
		if (ret)
			goto fail_safe;
		ret = sn2400_read_adc(charger, SN2400_ADC_CHANNEL_IBUS,
				      &ibus_ua);
		if (ret)
			goto fail_safe;
		if (sn2400_vbus_drooped(charger, vbus_uv)) {
			charger->state = SN2400_FOLDBACK_DEBOUNCE;
		} else if (input_limit_ua >= sn2400_input_cap(charger)) {
			charger->settle_cap_ua = sn2400_input_cap(charger);
			charger->state = SN2400_FOLDBACK_SETTLE;
		} else {
			ret = sn2400_raise_input_limit(charger, &input_limit_ua);
			if (ret)
				goto fail_safe;
		}
		next_poll_ms = SN2400_FAST_POLL_MS;
		break;
	case SN2400_FOLDBACK_DEBOUNCE:
		ret = sn2400_read_vbus(charger, &vbus_uv);
		if (ret)
			goto fail_safe;
		ret = sn2400_read_adc(charger, SN2400_ADC_CHANNEL_IBUS,
				      &ibus_ua);
		if (ret)
			goto fail_safe;
		if (sn2400_vbus_drooped(charger, vbus_uv)) {
			ret = sn2400_lower_input_limit(charger, &input_limit_ua);
			if (ret)
				goto fail_safe;
			charger->droop_at = jiffies;
			charger->settle_cap_ua = 0;
			charger->state = input_limit_ua ?
				SN2400_FOLDBACK_SETTLE : SN2400_FOLDBACK_NOLOAD;
		} else {
			charger->state = SN2400_FOLDBACK_PROBE;
		}
		next_poll_ms = SN2400_FAST_POLL_MS;
		break;
	case SN2400_FOLDBACK_SETTLE:
		ret = sn2400_read_vbus(charger, &vbus_uv);
		if (ret)
			goto fail_safe;
		ret = sn2400_read_adc(charger, SN2400_ADC_CHANNEL_IBUS,
				      &ibus_ua);
		if (ret)
			goto fail_safe;
		if (sn2400_vbus_drooped(charger, vbus_uv)) {
			ret = sn2400_lower_input_limit(charger, &input_limit_ua);
			if (ret)
				goto fail_safe;
			charger->droop_at = jiffies;
			charger->settle_cap_ua = 0;
			if (!input_limit_ua)
				charger->state = SN2400_FOLDBACK_NOLOAD;
		} else if (charger->settle_cap_ua) {
			/*
			 * The probe stopped at the cap, not at a droop. If the
			 * USB host has since allowed more (100 mA unconfigured,
			 * then bMaxPower), probe on up to it. The host's limit
			 * says nothing about the source: do not learn it.
			 */
			if (sn2400_input_cap(charger) > charger->settle_cap_ua) {
				charger->state = SN2400_FOLDBACK_PROBE;
				next_poll_ms = SN2400_FAST_POLL_MS;
			}
		} else if (charger->target_limit_ua) {
			/*
			 * VBUS droop found this source's limit: keep it, for a
			 * while. A droop can also be the phone's own load step
			 * (the camera flash) on a source that gives more:
			 * after SN2400_RELEARN_MS without one, probe up again.
			 */
			charger->session_max_input_ua =
				min(charger->session_max_input_ua,
				    charger->target_limit_ua);
			if (charger->session_max_input_ua < charger->max_input_ua &&
			    time_is_before_jiffies(charger->droop_at +
					msecs_to_jiffies(SN2400_RELEARN_MS))) {
				dev_info(charger->dev,
					 "no VBUS droop for %u s: probing above %u mA again\n",
					 SN2400_RELEARN_MS / 1000,
					 charger->session_max_input_ua / 1000);
				charger->session_max_input_ua = charger->max_input_ua;
				charger->state = SN2400_FOLDBACK_PROBE;
				next_poll_ms = SN2400_FAST_POLL_MS;
			}
		}
		break;
	}

	sn2400_cache(charger, 0, status, vbus_uv, ibus_ua,
		     input_limit_ua);
	goto out_schedule;

fail_safe:
	if (sn2400_disable_input(charger))
		dev_err_ratelimited(charger->dev,
				    "failed to disable USB input after error\n");
	charger->state = SN2400_FOLDBACK_IDLE;
	charger->target_limit_ua = 0;
	sn2400_cache(charger, ret, 0, 0, 0, 0);

out_schedule:
	sn2400_schedule(charger, next_poll_ms);
}

static unsigned int sn2400_monitor_input_limit(unsigned int control_reg,
					       unsigned int input_reg)
{
	if (control_reg & SN2400_CONTROL_OFF)
		return 0;

	return sn2400_decode_input_limit(input_reg);
}

/* Read-only polling: never writes a charger register. */
static void sn2400_charger_monitor_work(struct work_struct *work)
{
	struct sn2400_charger *charger =
		container_of(to_delayed_work(work), struct sn2400_charger, work);
	unsigned int status, input_reg, control_reg;
	int ret;

	sn2400_accessory_report(charger);

	ret = regmap_read(charger->regmap, SN2400_REG_STATUS, &status);
	if (!ret)
		ret = regmap_read(charger->regmap, SN2400_REG_INPUT_LIMIT,
				  &input_reg);
	if (!ret)
		ret = regmap_read(charger->regmap, SN2400_REG_CONTROL,
				  &control_reg);

	if (ret)
		sn2400_cache(charger, ret, 0, 0, 0, 0);
	else
		sn2400_cache(charger, 0, status, 0, 0,
			     sn2400_monitor_input_limit(control_reg,
							input_reg));

	sn2400_schedule(charger, SN2400_STABLE_POLL_MS);
}

static void sn2400_put_battery(void *data)
{
	struct sn2400_charger *charger = data;

	/*
	 * sn2400_match_gauge() took a device reference only, not a power
	 * supply one: power_supply_put() would also drop the gauge's use
	 * count, after which all its properties read -ENODEV.
	 */
	if (charger->gauge)
		put_device(&charger->gauge->dev);
	fwnode_handle_put(charger->battery);
}

static int sn2400_charger_get_property(struct power_supply *psy,
				       enum power_supply_property property,
				       union power_supply_propval *val)
{
	struct sn2400_charger *charger = power_supply_get_drvdata(psy);
	int ret = 0;

	mutex_lock(&charger->lock);
	switch (property) {
	case POWER_SUPPLY_PROP_STATUS:
		ret = charger->status_error;
		if (ret)
			break;
		/*
		 * The status bit stays set while charge control holds the
		 * charge (0x0d = 0): report what the driver applied.
		 */
		if (!(charger->status & SN2400_STATUS_VBUS) ||
		    READ_ONCE(charger->mode) == SN2400_CHARGE_DISCHARGE)
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (READ_ONCE(charger->mode) == SN2400_CHARGE_INHIBIT)
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		else if (charger->status & SN2400_STATUS_CHARGING)
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case POWER_SUPPLY_PROP_ONLINE:
		ret = charger->status_error;
		if (ret)
			break;
		val->intval = !!(charger->status & SN2400_STATUS_VBUS);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = charger->status_error;
		if (ret)
			break;
		/* The ADC needs a register write to convert. */
		if (!charger->control) {
			ret = -ENODATA;
			break;
		}
		val->intval = charger->vbus_uv;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = charger->status_error;
		if (ret)
			break;
		if (!charger->control) {
			ret = -ENODATA;
			break;
		}
		val->intval = charger->ibus_ua;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		ret = charger->status_error;
		if (ret)
			break;
		val->intval = charger->input_limit_ua;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = charger->max_charge_ua;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		val->intval = charger->charge_ua;
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		val->intval = charger->behaviour;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = charger->usb_grant_ua;
		break;
	default:
		ret = -EINVAL;
		break;
	}

	mutex_unlock(&charger->lock);
	return ret;
}

static const enum power_supply_property sn2400_charger_properties[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
};

static int sn2400_charger_property_is_writeable(struct power_supply *psy,
						enum power_supply_property property)
{
	struct sn2400_charger *charger = power_supply_get_drvdata(psy);

	/* input_current_limit stays the USB controller's, kernel only. */
	switch (property) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return charger->charge_control;
	default:
		return 0;
	}
}

/*
 * The USB device controller reports what the host allows (usb-psy-name):
 * 0 without a session, 100 mA unconfigured, bMaxPower when configured, more
 * after an Apple host's grant. Kernel only; sysfs keeps it read-only. A
 * read-only charger only records it.
 */
static int sn2400_charger_set_property(struct power_supply *psy,
				       enum power_supply_property property,
				       const union power_supply_propval *val)
{
	struct sn2400_charger *charger = power_supply_get_drvdata(psy);
	unsigned int grant;

	if (property != POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT)
		return sn2400_set_charge_control(charger, property, val->intval);

	grant = max(val->intval, 0);
	mutex_lock(&charger->lock);
	if (grant > SN2400_USB_UNCONFIGURED_UA)
		WRITE_ONCE(charger->usb_configured, true);
	else if (!grant)
		WRITE_ONCE(charger->usb_configured, false);
	if (charger->usb_grant_ua == grant) {
		mutex_unlock(&charger->lock);
		return 0;
	}
	if (!grant)
		WRITE_ONCE(charger->session_reset, true);
	WRITE_ONCE(charger->usb_grant_ua, grant);
	dev_dbg(charger->dev, "USB host allows %u mA\n", grant / 1000);
	if (charger->control && !charger->stopped)
		mod_delayed_work(system_percpu_wq, &charger->work, 0);
	mutex_unlock(&charger->lock);

	power_supply_changed(psy);
	return 0;
}

static const struct power_supply_desc sn2400_charger_desc = {
	.name = "usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = sn2400_charger_properties,
	.num_properties = ARRAY_SIZE(sn2400_charger_properties),
	.get_property = sn2400_charger_get_property,
	.set_property = sn2400_charger_set_property,
	.property_is_writeable = sn2400_charger_property_is_writeable,
	.charge_behaviours = SN2400_CHARGE_BEHAVIOURS,
};

static int sn2400_charger_stop(struct sn2400_charger *charger)
{
	int max_reg = charger->max_charge_ua / SN2400_INPUT_REG_STEP_UA;
	bool changed;
	int ret;

	tristar_accessory_stop(charger->acc);
	mutex_lock(&charger->lock);
	charger->stopped = true;
	mutex_unlock(&charger->lock);
	cancel_delayed_work_sync(&charger->work);

	if (!charger->control)
		return 0;

	/*
	 * Whatever runs next (a kexec'd kernel, iBoot) finds full charging: a
	 * 0 would survive into iBoot and the next kernel.
	 */
	if (charger->charge_control && charger->charge_reg != max_reg) {
		if (regmap_write(charger->regmap, SN2400_REG_CHARGE_LIMIT,
				 max_reg))
			dev_err(charger->dev,
				"failed to restore the charge limit\n");
		else
			charger->charge_reg = max_reg;
	}

	ret = sn2400_disable_input(charger);
	mutex_lock(&charger->lock);
	changed = charger->status_error != ret ||
		  (!ret && charger->input_limit_ua);
	charger->status_error = ret;
	if (!ret)
		charger->input_limit_ua = 0;
	mutex_unlock(&charger->lock);

	if (changed && charger->psy)
		power_supply_changed(charger->psy);

	return ret;
}

static void sn2400_charger_start(struct sn2400_charger *charger,
				 int status_error)
{
	mutex_lock(&charger->lock);
	charger->state = SN2400_FOLDBACK_IDLE;
	charger->target_limit_ua = 0;
	charger->status_error = status_error;
	charger->stopped = false;
	mutex_unlock(&charger->lock);

	if (charger->psy)
		power_supply_changed(charger->psy);
	schedule_delayed_work(&charger->work,
			      msecs_to_jiffies(SN2400_FAST_POLL_MS));
}

static void sn2400_charger_cache_suspend(struct sn2400_charger *charger,
					 unsigned int status,
					 unsigned int input_limit_ua)
{
	bool changed;

	mutex_lock(&charger->lock);
	changed = charger->status_error || charger->status != status ||
		  charger->input_limit_ua != input_limit_ua ||
		  (!(status & SN2400_STATUS_VBUS) &&
		   (charger->vbus_uv || charger->ibus_ua));
	charger->status_error = 0;
	charger->status = status;
	charger->input_limit_ua = input_limit_ua;
	charger->state = SN2400_FOLDBACK_IDLE;
	charger->target_limit_ua = input_limit_ua;
	if (!(status & SN2400_STATUS_VBUS)) {
		charger->vbus_uv = 0;
		charger->ibus_ua = 0;
	}
	mutex_unlock(&charger->lock);

	if (changed && charger->psy)
		power_supply_changed(charger->psy);
}

/*
 * In control mode, the charger's own ADC on demand: VBUS, VDD_MAIN (which
 * iOS also reports as the battery voltage) and the die temperature. A
 * charge test can watch these when the gauge cannot be read. Each read
 * starts a conversion (a write to 0x11), so read-only boards have none.
 */
static const u8 sn2400_hwmon_in[] = {
	SN2400_ADC_CHANNEL_VBUS, SN2400_ADC_CHANNEL_VDD_MAIN,
};
static const char *const sn2400_hwmon_in_label[] = { "vbus", "vdd_main" };

static umode_t sn2400_hwmon_is_visible(const void *data,
				       enum hwmon_sensor_types type,
				       u32 attr, int channel)
{
	return 0444;
}

static int sn2400_hwmon_read(struct device *dev, enum hwmon_sensor_types type,
			     u32 attr, int channel, long *val)
{
	struct sn2400_charger *charger = dev_get_drvdata(dev);
	int result, ret;

	if (type == hwmon_temp) {
		ret = sn2400_read_adc(charger, SN2400_ADC_CHANNEL_TJUNC,
				      &result);
		if (!ret)
			*val = result;
		return ret;
	}

	ret = sn2400_read_adc(charger, sn2400_hwmon_in[channel], &result);
	if (!ret)
		*val = result / 1000;
	return ret;
}

static int sn2400_hwmon_read_string(struct device *dev,
				    enum hwmon_sensor_types type, u32 attr,
				    int channel, const char **str)
{
	*str = type == hwmon_temp ? "tjunc" : sn2400_hwmon_in_label[channel];
	return 0;
}

static const struct hwmon_ops sn2400_hwmon_ops = {
	.is_visible = sn2400_hwmon_is_visible,
	.read = sn2400_hwmon_read,
	.read_string = sn2400_hwmon_read_string,
};

static const struct hwmon_channel_info *const sn2400_hwmon_info[] = {
	HWMON_CHANNEL_INFO(in, HWMON_I_INPUT | HWMON_I_LABEL,
			   HWMON_I_INPUT | HWMON_I_LABEL),
	HWMON_CHANNEL_INFO(temp, HWMON_T_INPUT | HWMON_T_LABEL),
	NULL
};

static const struct hwmon_chip_info sn2400_hwmon_chip = {
	.ops = &sn2400_hwmon_ops,
	.info = sn2400_hwmon_info,
};

static int sn2400_charger_probe(struct platform_device *pdev)
{
	struct power_supply_battery_info *battery_info;
	struct power_supply_config psy_config = {};
	struct sn2400_charger *charger;
	struct device *hwmon;
	u32 input_limit_ua;
	unsigned int status, boot_reg;
	bool keep;
	int ret;

	charger = devm_kzalloc(&pdev->dev, sizeof(*charger), GFP_KERNEL);
	if (!charger)
		return -ENOMEM;

	charger->dev = &pdev->dev;
	charger->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!charger->regmap)
		return dev_err_probe(&pdev->dev, -ENODEV,
				     "failed to get parent regmap\n");

	charger->hdq_mux = devm_mux_state_get(&pdev->dev, "hdq");
	if (IS_ERR(charger->hdq_mux))
		return dev_err_probe(&pdev->dev, PTR_ERR(charger->hdq_mux),
				     "failed to get charger HDQ mux state\n");

	ret = device_property_read_u32(&pdev->dev,
				       "input-current-limit-microamp",
				       &input_limit_ua);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "missing input current limit\n");
	if (input_limit_ua < SN2400_INPUT_START_UA ||
	    input_limit_ua > SN2400_INPUT_HW_MAX_UA)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "invalid input current limit %u uA\n",
				     input_limit_ua);
	input_limit_ua =
		sn2400_decode_input_limit(sn2400_encode_input_limit(input_limit_ua));
	charger->max_input_ua = input_limit_ua;
	charger->session_max_input_ua = input_limit_ua;
	charger->vbus_since = jiffies;
	charger->usb_host_logged = -1;
	charger->charge_reg = -1;

	ret = devm_mutex_init(&pdev->dev, &charger->adc_lock);
	if (ret)
		return ret;
	ret = devm_mutex_init(&pdev->dev, &charger->lock);
	if (ret)
		return ret;
	ret = devm_mutex_init(&pdev->dev, &charger->acc_lock);
	if (ret)
		return ret;
	ret = sn2400_accessory_probe(charger);
	if (ret)
		return ret;

	if (control >= 0)
		charger->control = control;
	else
		charger->control = !device_property_read_bool(&pdev->dev,
							      "apple,read-only");

	INIT_DELAYED_WORK(&charger->work, charger->control ?
			  sn2400_charger_work : sn2400_charger_monitor_work);
	charger->state = SN2400_FOLDBACK_IDLE;
	charger->status_error = -EAGAIN;
	charger->stopped = true;
	platform_set_drvdata(pdev, charger);

	ret = regmap_read(charger->regmap, SN2400_REG_STATUS, &status);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to read initial charger status\n");
	charger->status = status;
	charger->status_error = 0;

	/*
	 * The power-supply core sets the sysfs modes from
	 * property_is_writeable() at registration: decide now whether
	 * userspace may change the charge limit.
	 */
	keep = device_property_read_bool(&pdev->dev, "apple,keep-charge-limit");
	charger->charge_control = charger->control && !keep;

	psy_config.drv_data = charger;
	psy_config.fwnode = dev_fwnode(&pdev->dev);
	psy_config.no_wakeup_source = true;
	charger->charge_end = min(charge_end, 100u);
	charger->charge_start = min(charge_start, 100u);
	charger->psy = devm_power_supply_register(&pdev->dev,
						  &sn2400_charger_desc,
						 &psy_config);
	if (IS_ERR(charger->psy))
		return PTR_ERR(charger->psy);

	ret = power_supply_get_battery_info(charger->psy, &battery_info);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to get monitored battery limits\n");
	charger->max_charge_ua = battery_info->constant_charge_current_max_ua;
	charger->temp_min = battery_info->temp_min == INT_MIN ?
		INT_MIN + SN2400_THERMAL_HYST_DC : battery_info->temp_min * 10;
	charger->temp_max = battery_info->temp_max == INT_MAX ?
		INT_MAX - SN2400_THERMAL_HYST_DC : battery_info->temp_max * 10;
	charger->temp_alert_min = battery_info->temp_alert_min == INT_MIN ?
		charger->temp_min : battery_info->temp_alert_min * 10;
	charger->temp_alert_max = battery_info->temp_alert_max == INT_MAX ?
		charger->temp_max : battery_info->temp_alert_max * 10;
	charger->thermal = battery_info->temp_min != INT_MIN ||
			   battery_info->temp_max != INT_MAX ||
			   battery_info->temp_alert_min != INT_MIN ||
			   battery_info->temp_alert_max != INT_MAX;
	power_supply_put_battery_info(charger->psy, battery_info);
	/* The gauge of the same battery: temperature and capacity. */
	charger->battery = fwnode_find_reference(dev_fwnode(&pdev->dev),
						 "monitored-battery", 0);
	if (IS_ERR(charger->battery))
		return dev_err_probe(&pdev->dev, PTR_ERR(charger->battery),
				     "no monitored battery\n");
	ret = devm_add_action_or_reset(&pdev->dev, sn2400_put_battery, charger);
	if (ret)
		return ret;
	if (charger->thermal) {
		dev_info(&pdev->dev,
			 "battery %d..%d C, full input %d..%d C\n",
			 charger->temp_min / 10, charger->temp_max / 10,
			 charger->temp_alert_min / 10,
			 charger->temp_alert_max / 10);
	}
	if (charger->max_charge_ua < SN2400_INPUT_REG_STEP_UA ||
	    charger->max_charge_ua > U8_MAX * SN2400_INPUT_REG_STEP_UA)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "invalid battery charge current limit %u uA\n",
				     charger->max_charge_ua);
	charger->max_charge_ua -=
		charger->max_charge_ua % SN2400_INPUT_REG_STEP_UA;

	if (!charger->control) {
		unsigned int input_reg, charge_reg, control_reg, hdq_reg;

		ret = regmap_read(charger->regmap, SN2400_REG_INPUT_LIMIT,
				  &input_reg);
		if (!ret)
			ret = regmap_read(charger->regmap,
					  SN2400_REG_CHARGE_LIMIT, &charge_reg);
		if (!ret)
			ret = regmap_read(charger->regmap, SN2400_REG_CONTROL,
					  &control_reg);
		if (!ret)
			ret = regmap_read(charger->regmap, SN2400_REG_HDQ,
					  &hdq_reg);
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
					     "failed to read charger state\n");

		dev_info(&pdev->dev,
			 "read-only: status %#04x input %#04x control %#04x charge %#04x hdq %#04x\n",
			 status, input_reg, control_reg, charge_reg, hdq_reg);
		/* Report the limit the bootloader left (D111 encoding: 10 mA steps). */
		if (!charge_reg)
			dev_warn(&pdev->dev,
				 "charging is stopped (0x0d = 0), likely left by a crashed kernel; a controlling boot restores it\n");
		charger->max_charge_ua = charge_reg * SN2400_INPUT_REG_STEP_UA;
		charger->charge_ua = charger->max_charge_ua;
		sn2400_cache(charger, 0, status, 0, 0,
			     sn2400_monitor_input_limit(control_reg,
							input_reg));
		goto start;
	}

	/*
	 * "apple,keep-charge-limit": leave 0x0d as the bootloader set it, as
	 * the iPhone 6s Plus's iOS driver does, and report what it holds.
	 *
	 * Except a 0, which is how charge control stops charging. Nothing
	 * restores it when a kernel dies with charging held (a panic or an
	 * emergency restart skips shutdown, and the I2C controller has no
	 * atomic transfers for a restart handler), and iBoot may not either.
	 * A controlling probe never keeps a 0, whatever the mode.
	 */
	ret = regmap_read(charger->regmap, SN2400_REG_CHARGE_LIMIT, &boot_reg);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to read charge limit\n");
	if (!boot_reg)
		dev_warn(&pdev->dev,
			 "charging was left stopped (0x0d = 0), likely by a crashed kernel: restoring %u mA\n",
			 charger->max_charge_ua / 1000);

	if (keep && boot_reg) {
		charger->max_charge_ua = boot_reg * SN2400_INPUT_REG_STEP_UA;
	} else {
		ret = regmap_write(charger->regmap, SN2400_REG_CHARGE_LIMIT,
				   charger->max_charge_ua /
				    SN2400_INPUT_REG_STEP_UA);
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
					     "failed to program battery charge current limit\n");
		charger->charge_reg =
			charger->max_charge_ua / SN2400_INPUT_REG_STEP_UA;
	}
	charger->charge_ua = charger->max_charge_ua;

	hwmon = devm_hwmon_device_register_with_info(&pdev->dev, "sn2400",
						     charger,
						     &sn2400_hwmon_chip, NULL);
	if (IS_ERR(hwmon))
		dev_warn(&pdev->dev, "no hwmon: %pe\n", hwmon);
	power_supply_changed(charger->psy);

start:
	mutex_lock(&charger->lock);
	charger->stopped = false;
	mutex_unlock(&charger->lock);
	schedule_delayed_work(&charger->work,
			      msecs_to_jiffies(SN2400_FAST_POLL_MS));
	tristar_accessory_start(charger->acc);

	return 0;
}

static void sn2400_charger_remove(struct platform_device *pdev)
{
	struct sn2400_charger *charger = platform_get_drvdata(pdev);

	if (sn2400_charger_stop(charger))
		dev_warn(&pdev->dev, "failed to disable USB input on remove\n");
}

static void sn2400_charger_shutdown(struct platform_device *pdev)
{
	struct sn2400_charger *charger = platform_get_drvdata(pdev);

	if (sn2400_charger_stop(charger))
		dev_warn(&pdev->dev, "failed to disable USB input on shutdown\n");
}

static int sn2400_charger_suspend(struct device *dev)
{
	struct sn2400_charger *charger = dev_get_drvdata(dev);
	enum sn2400_charge_mode mode;
	unsigned int input_limit_ua;
	unsigned int status;
	int ret;

	tristar_accessory_stop(charger->acc);
	mutex_lock(&charger->lock);
	charger->stopped = true;
	mutex_unlock(&charger->lock);
	cancel_delayed_work_sync(&charger->work);

	if (!charger->control)
		return 0;

	ret = regmap_read(charger->regmap, SN2400_REG_STATUS, &status);
	if (ret)
		goto restart;

	/*
	 * Asleep the work does not run. Hold the charge from the start
	 * threshold up, so a night on a charger does not pass the end
	 * threshold; below it the phone charges and may.
	 */
	mode = sn2400_charge_mode(charger);
	if (mode == SN2400_CHARGE_NORMAL && sn2400_in_band(charger))
		mode = SN2400_CHARGE_INHIBIT;
	ret = sn2400_apply_charge_mode(charger, mode, true);
	if (ret)
		goto restart;

	/* A hot or cold battery, or force-discharge, gets no input. */
	if ((status & SN2400_STATUS_VBUS) &&
	    charger->thermal_level != SN2400_THERMAL_OFF &&
	    mode != SN2400_CHARGE_DISCHARGE) {
		input_limit_ua = min(charger->session_max_input_ua,
				     SN2400_INPUT_START_UA);
		ret = sn2400_set_input_limit(charger, input_limit_ua,
					     &input_limit_ua);
	} else {
		ret = sn2400_set_input_limit(charger, 0, &input_limit_ua);
	}
	if (ret)
		goto restart;

	sn2400_charger_cache_suspend(charger, status, input_limit_ua);
	return 0;

restart:
	sn2400_charger_start(charger, ret);
	tristar_accessory_start(charger->acc);

	return ret;
}

static int sn2400_charger_resume(struct device *dev)
{
	struct sn2400_charger *charger = dev_get_drvdata(dev);

	/*
	 * jiffies stood still asleep: the last capacity is as old as the
	 * sleep. Read the gauge before deciding anything.
	 */
	charger->capacity_read = false;
	WRITE_ONCE(charger->thermal_checked, 0);
	sn2400_charger_start(charger, -EAGAIN);
	tristar_accessory_start(charger->acc);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sn2400_charger_pm_ops,
				 sn2400_charger_suspend,
				 sn2400_charger_resume);

static const struct of_device_id sn2400_charger_of_match[] = {
	{ .compatible = "apple,sn2400-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, sn2400_charger_of_match);

static struct platform_driver sn2400_charger_driver = {
	.probe = sn2400_charger_probe,
	.remove = sn2400_charger_remove,
	.shutdown = sn2400_charger_shutdown,
	.driver = {
		.name = "apple-sn2400-charger",
		.of_match_table = sn2400_charger_of_match,
		.pm = pm_sleep_ptr(&sn2400_charger_pm_ops),
	},
};
module_platform_driver(sn2400_charger_driver);

MODULE_AUTHOR("Paul Praschl <praschlpaul@g-p.at>");
MODULE_DESCRIPTION("Apple SN2400 USB charger driver");
MODULE_LICENSE("GPL");
