// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple A12 (T8020) Tristar (CBTL1612) charger identification helper.
 *
 * On A12 iPads (e.g. J217), battery/AC charging is managed by SMC
 * (macsmc-ac). When a source is attached, this driver reads the CBTL1612
 * capability frame, routes the oriented D+/D- or USB-C CC lines through the
 * mux to the SMC BrickID ADC key ('aBID', falling back to 'aD2D'), decodes
 * Apple USB-A BrickID, USB-C CC, or BC1.2 CDP/DCP advertisements, and offers
 * macsmc-ac's POWER_SUPPLY_PROP_CURRENT_MAX up to the board limit.
 */

#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/math64.h>
#include <linux/mfd/macsmc.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/workqueue.h>

#include "apple_tristar_cbtl.h"

#define CBTL1612_REG_ID			0x00
#define CBTL1612_REG_FAULT		0x0a	/* clear-on-read fault/event */
#define CBTL1612_REG_EVENT1		0x0d	/* clear-on-read event 1 */
#define CBTL1612_REG_EVENT2		0x0e	/* clear-on-read event 2 */

#define T8020_TRISTAR_POLL_MS		2000
#define T8020_TRISTAR_RETRY_MS		500
#define T8020_TRISTAR_MAX_TRIES		5
#define T8020_TRISTAR_DEFAULT_MAX_UA	2400000

#define FLT_EXP_BIAS			127
#define FLT_MANT_BIAS			23
#define FLT_MANT_MASK			GENMASK(22, 0)
#define FLT_SIGN_MASK			BIT(31)

struct apple_t8020_tristar {
	struct device *dev;
	struct i2c_client *client;
	struct apple_smc *smc;
	struct delayed_work work;
	struct mutex lock; /* protects chip state, mux, and ident flags */
	u32 max_input_ua;
	smc_key brick_key;
	struct apple_smc_key_info brick_info;
	bool identified;
	bool vbus_present;
	unsigned int ident_tries;
	u32 last_offer_ua;
};

static unsigned int tristar_f32_to_mv(u32 fval)
{
	u64 val;
	int exp;

	if (fval & FLT_SIGN_MASK)
		return 0;
	val = (u64)((fval & FLT_MANT_MASK) | BIT(23)) * 1000;
	exp = ((fval >> 23) & 0xff) - FLT_EXP_BIAS - FLT_MANT_BIAS;
	if (exp > 31)
		return UINT_MAX;
	if (exp < -63)
		return 0;
	val = exp < 0 ? val >> -exp : val << exp;
	return min_t(u64, val, UINT_MAX);
}

static int tristar_read_brick_mv(struct apple_t8020_tristar *ts, unsigned int *mv)
{
	int ret;

	if (!ts->smc || !ts->brick_key)
		return -ENODEV;

	switch (ts->brick_info.type_code) {
	case __SMC_KEY('u', 'i', '3', '2'):
	case __SMC_KEY('s', 'i', '3', '2'): {
		u32 raw = 0;

		ret = apple_smc_read_u32(ts->smc, ts->brick_key, &raw);
		if (!ret)
			/* J217 SMC 'aBID' (ui32) is Q16.16 Volts. */
			*mv = ts->brick_key == SMC_KEY(aBID) ?
			      (unsigned int)mul_u64_u32_div(raw, 1000, 65536) : raw;
		return ret;
	}
	case __SMC_KEY('u', 'i', '1', '6'):
	case __SMC_KEY('s', 'i', '1', '6'): {
		u16 raw = 0;

		ret = apple_smc_read_u16(ts->smc, ts->brick_key, &raw);
		if (!ret)
			*mv = raw;
		return ret;
	}
	case __SMC_KEY('i', 'o', 'f', 't'): {
		u64 raw = 0;

		ret = apple_smc_read_u64(ts->smc, ts->brick_key, &raw);
		if (!ret)
			*mv = (unsigned int)mul_u64_u32_div(raw, 1000, 65536);
		return ret;
	}
	case __SMC_KEY('f', 'l', 't', ' '): {
		u32 raw = 0;

		ret = apple_smc_read_u32(ts->smc, ts->brick_key, &raw);
		if (!ret)
			*mv = tristar_f32_to_mv(raw);
		return ret;
	}
	default:
		return -EOPNOTSUPP;
	}
}

static int tristar_mux_sample(struct apple_t8020_tristar *ts, const u8 *routes,
			      unsigned int count, u8 excite, unsigned int *mv)
{
	unsigned int i;
	int ret = 0, restore = 0;
	u8 state = 0;

	for (i = 0; i < count && !ret; i++)
		ret = cbtl_i2c_write(ts->client, CBTL_MUX_ROUTE, routes[i]);
	if (!ret) {
		usleep_range(5000, 6000);
		if (excite) {
			ret = cbtl_i2c_write(ts->client, CBTL_MUX_STATE, excite);
			if (!ret)
				msleep(40);
		}
		if (!ret)
			ret = tristar_read_brick_mv(ts, mv);
	}
	if (excite)
		restore = cbtl_i2c_write(ts->client, CBTL_MUX_STATE, 0);
	if (!restore)
		restore = cbtl_i2c_write(ts->client, CBTL_MUX_ROUTE, 0);
	if (!restore)
		restore = cbtl_i2c_read(ts->client, CBTL_MUX_STATE, &state, 1);
	if (!restore && state)
		restore = -EIO;
	if (restore) {
		dev_crit(ts->dev, "CBTL1612 mux restore unverified (%d)\n", restore);
		return -EUCLEAN;
	}
	return ret;
}

static int tristar_identify_bc12(struct apple_t8020_tristar *ts,
				 unsigned int bank, unsigned int *ma)
{
	unsigned int dm, dp;
	int ret;

	ret = tristar_mux_sample(ts, tristar_dminus[bank], 2, 9 + 2 * bank, &dm);
	if (ret || dm < 326 || dm > 899)
		return ret;
	ret = tristar_mux_sample(ts, tristar_dplus[bank], 2, 10 + 2 * bank, &dp);
	if (!ret)
		*ma = 1500;
	return ret;
}

static int tristar_identify_usbc(struct apple_t8020_tristar *ts,
				 unsigned int orientation, unsigned int *ma)
{
	static const u8 lanes[2] = { 0xc0, 0x0c };
	unsigned int sel = orientation == 2 ? 1 : 0, mv, cc_ma, bc_ma = 0;
	int ret;

	ret = tristar_mux_sample(ts, &lanes[sel], 1, 0, &mv);
	if (ret)
		return ret;
	cc_ma = tristar_cc_ma(mv);
	if (cc_ma < 1500) {
		ret = tristar_identify_bc12(ts, orientation - 1, &bc_ma);
		if (ret)
			return ret;
	}
	*ma = max(cc_ma, bc_ma);
	return 0;
}

static int tristar_identify_usba(struct apple_t8020_tristar *ts,
				 unsigned int orientation, unsigned int *ma)
{
	unsigned int bank_ma[2] = { 0, 0 }, bank_id[2] = { 0, 0 };
	unsigned int dp, dm;
	int ret, bank;

	for (bank = 0; bank < 2; bank++) {
		ret = tristar_mux_sample(ts, tristar_dminus[bank], 2, 0, &dm);
		if (!ret)
			ret = tristar_mux_sample(ts, tristar_dplus[bank], 2, 0, &dp);
		if (ret)
			return ret;
		bank_ma[bank] = tristar_brick_ma(dp, dm, &bank_id[bank]);
	}
	if (bank_ma[0] && bank_ma[1] && bank_id[0] != bank_id[1])
		*ma = min(bank_ma[0], bank_ma[1]);
	else
		*ma = bank_ma[bank_ma[0] ? 0 : 1];
	if (*ma)
		return 0;
	return tristar_identify_bc12(ts, orientation - 1, ma);
}

static void tristar_offer_current(struct apple_t8020_tristar *ts, u32 ua)
{
	struct power_supply *ac;
	union power_supply_propval val = { .intval = ua };
	int ret;

	if (ua == ts->last_offer_ua)
		return;
	ac = power_supply_get_by_name("macsmc-ac");
	if (!ac)
		return;
	ret = power_supply_set_property(ac, POWER_SUPPLY_PROP_CURRENT_MAX, &val);
	if (!ret) {
		ts->last_offer_ua = ua;
		dev_info(ts->dev, "offered %u mA to macsmc-ac\n", ua / 1000);
	} else {
		dev_warn(ts->dev, "failed to offer %u mA to macsmc-ac: %d\n",
			 ua / 1000, ret);
	}
	power_supply_put(ac);
}

static int tristar_identify_locked(struct apple_t8020_tristar *ts)
{
	unsigned int orientation, ma = 0;
	bool usbc = false;
	u8 route, dcp;
	int ret;

	if (!ts->brick_key)
		return -ENODEV;
	ret = cbtl_i2c_read(ts->client, CBTL_MUX_ROUTE, &route, 1);
	if (!ret)
		ret = cbtl_i2c_read(ts->client, CBTL_MUX_STATE, &dcp, 1);
	if (ret)
		return ret;
	if (route || dcp)
		return -EBUSY;

	ret = cbtl_read_capability(ts->client, &usbc, &orientation);
	if (ret && ret != -EBADMSG)
		return ret;
	if (usbc)
		ret = tristar_identify_usbc(ts, orientation, &ma);
	else
		ret = tristar_identify_usba(ts, orientation, &ma);
	if (ret)
		return ret;

	ts->identified = true;
	tristar_offer_current(ts, min(ma * 1000U, ts->max_input_ua));
	return 0;
}

static void tristar_work(struct work_struct *wrk)
{
	struct apple_t8020_tristar *ts = container_of(to_delayed_work(wrk),
						      struct apple_t8020_tristar,
						      work);
	unsigned int delay_ms = T8020_TRISTAR_POLL_MS;
	u32 chis = 0;

	mutex_lock(&ts->lock);
	if (ts->smc && !apple_smc_read_u32(ts->smc, SMC_KEY(CHIS), &chis) && chis) {
		if (!ts->vbus_present) {
			ts->vbus_present = true;
			ts->identified = false;
			ts->ident_tries = 0;
		}
		if (!ts->identified && ts->ident_tries < T8020_TRISTAR_MAX_TRIES) {
			int ret;

			ts->ident_tries++;
			ret = tristar_identify_locked(ts);
			if (ret && ret != -EUCLEAN &&
			    ts->ident_tries < T8020_TRISTAR_MAX_TRIES)
				delay_ms = T8020_TRISTAR_RETRY_MS;
		}
	} else if (ts->vbus_present) {
		ts->vbus_present = false;
		ts->identified = false;
		ts->ident_tries = 0;
		ts->last_offer_ua = 0;
	}
	mutex_unlock(&ts->lock);
	queue_delayed_work(system_dfl_wq, &ts->work, msecs_to_jiffies(delay_ms));
}

static unsigned int tristar_clear_events_locked(struct apple_t8020_tristar *ts)
{
	int ev1 = cbtl_i2c_read_u8(ts->client, CBTL1612_REG_EVENT1);
	int ev2 = cbtl_i2c_read_u8(ts->client, CBTL1612_REG_EVENT2);
	int flt = cbtl_i2c_read_u8(ts->client, CBTL1612_REG_FAULT);
	unsigned int mask = 0;

	if (ev1 > 0)
		mask |= (unsigned int)ev1;
	if (ev2 > 0)
		mask |= (unsigned int)ev2 << 8;
	if (flt > 0)
		mask |= (unsigned int)flt << 16;
	return mask;
}

static irqreturn_t tristar_irq(int irq, void *data)
{
	struct apple_t8020_tristar *ts = data;
	unsigned int events;

	mutex_lock(&ts->lock);
	events = tristar_clear_events_locked(ts);
	mutex_unlock(&ts->lock);
	if (!events)
		return IRQ_NONE;
	queue_delayed_work(system_dfl_wq, &ts->work, msecs_to_jiffies(150));
	return IRQ_HANDLED;
}

static void tristar_probe_brick_key(struct apple_t8020_tristar *ts)
{
	static const smc_key candidates[] = { SMC_KEY(aBID), SMC_KEY(aD2D) };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(candidates); i++) {
		if (!apple_smc_get_key_info(ts->smc, candidates[i],
					    &ts->brick_info)) {
			ts->brick_key = candidates[i];
			return;
		}
	}
	dev_warn(ts->dev, "no SMC BrickID key found (tried aBID, aD2D)\n");
}

static int apple_t8020_tristar_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct device_node *smc_np;
	struct apple_t8020_tristar *ts;
	int id, ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	mutex_init(&ts->lock);
	ts->dev = dev;
	ts->client = i2c;
	ts->max_input_ua = T8020_TRISTAR_DEFAULT_MAX_UA;
	device_property_read_u32(dev, "input-current-limit-microamp",
				 &ts->max_input_ua);
	i2c_set_clientdata(i2c, ts);

	ret = devm_delayed_work_autocancel(dev, &ts->work, tristar_work);
	if (ret)
		return ret;

	id = cbtl_i2c_read_u8(i2c, CBTL1612_REG_ID);
	if (id < 0)
		return dev_err_probe(dev, id, "failed to read CBTL1612 ID\n");

	smc_np = of_parse_phandle(dev->of_node, "apple,smc", 0);
	if (smc_np) {
		struct platform_device *smc_pdev = of_find_device_by_node(smc_np);

		of_node_put(smc_np);
		if (!smc_pdev)
			return -EPROBE_DEFER;
		ts->smc = platform_get_drvdata(smc_pdev);
		if (!ts->smc) {
			put_device(&smc_pdev->dev);
			return -EPROBE_DEFER;
		}
		device_link_add(dev, &smc_pdev->dev,
				DL_FLAG_AUTOREMOVE_CONSUMER);
		put_device(&smc_pdev->dev);
		tristar_probe_brick_key(ts);
	}

	mutex_lock(&ts->lock);
	tristar_clear_events_locked(ts);
	mutex_unlock(&ts->lock);

	if (i2c->irq > 0) {
		ret = devm_request_threaded_irq(dev, i2c->irq, NULL, tristar_irq,
						IRQF_ONESHOT | IRQF_TRIGGER_FALLING,
						dev_name(dev), ts);
		if (ret)
			dev_warn(dev, "IRQ %d unavailable (%d), polling only\n",
				 i2c->irq, ret);
	}

	queue_delayed_work(system_dfl_wq, &ts->work, msecs_to_jiffies(300));
	return 0;
}

static const struct of_device_id apple_t8020_tristar_of_match[] = {
	{ .compatible = "apple,t8020-tristar" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_t8020_tristar_of_match);

static struct i2c_driver apple_t8020_tristar_driver = {
	.driver = {
		.name = "apple-t8020-tristar",
		.of_match_table = apple_t8020_tristar_of_match,
	},
	.probe = apple_t8020_tristar_probe,
};
module_i2c_driver(apple_t8020_tristar_driver);

MODULE_DESCRIPTION("Apple T8020 Tristar (CBTL1612) charger ID helper");
MODULE_LICENSE("GPL");
