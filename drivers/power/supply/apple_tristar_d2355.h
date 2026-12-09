/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * D2355 hardware operations for the shared Tristar charging policy, and for
 * the D2231, which programs its input current the same way at other
 * registers.
 */
#include "apple_d2355_current.h"

#define D2355_TRISTAR_STATUS_ONLINE	0x42
/*
 * D2355 hardware input-limit collapse (iOS 16.7.16 AppleD2355PMUPowerSource::
 * handleInterrupt): when a verified limit >= 200 mA (raw >= 0x14) collapses
 * the source, the D2355 drops control_base + 0xb (0x44e) to 0x0a (100 mA)
 * while status[1] (0x81) bit 7 stays set. AppleD2231PMUPowerSource tests the
 * same on the D2231, with 0x66 bit 0 as the status bit.
 */
#define D2355_IIN_COLLAPSE_MIN_RAW	0x14
#define D2355_IIN_COLLAPSE_RAW		0x0a

/*
 * Where the charger registers sit, relative to the status and control banks.
 * On both chips, control + 0 bit 2 disables the input. Bit 1 of the
 * high-voltage register enables a high-voltage input, which this driver
 * never does: it is the same register as the input control on the D2355.
 */
struct tristar_d2355_regs {
	unsigned int limit;		/* control: input-current limit code */
	unsigned int hv;		/* control: bit 1 high-voltage input */
	unsigned int online;		/* status: a source is attached */
	u8 online_bit;
	unsigned int collapse;		/* status: set with a collapsed limit */
	u8 collapse_bit;
};

/* iOS 16.7.16 AppleD2355PMUPowerSource */
static const struct tristar_d2355_regs tristar_d2355_regs = {
	.limit = 0xb,
	.hv = 0,
	.online = 1,
	.online_bit = BIT(7),
	.collapse = 1,
	.collapse_bit = BIT(7),
};

/*
 * iOS 16.7.16 AppleD2231PMUPowerSource, with the control bank at 0x10: the
 * input control 0x10, the limit 0x1ec (written after 0x10, in 10 mA steps
 * as on the D2355) and the high-voltage control 0x1fd. A source is attached
 * while 0x60 bit 3 is set; bit 0 is not tested.
 */
static const struct tristar_d2355_regs tristar_d2231_regs = {
	.limit = 0x1ec - 0x10,
	.hv = 0x1fd - 0x10,
	.online = 0,
	.online_bit = BIT(3),
	.collapse = 6,
	.collapse_bit = BIT(0),
};

struct tristar_d2355 {
	const struct tristar_d2355_regs *regs;
	struct d2355_calibration calibration;
	struct mutex io_lock;
	s32 pack_limits[6];
	unsigned int requested;
	unsigned int collapse_ma;
	u8 raw, control;
	bool verified, fault;
};

/* Caller holds hw->io_lock. */
static bool tristar_d2355_hw_collapsed(struct tristar_charger *chg)
{
	struct tristar_d2355 *hw = chg->chip_data;
	unsigned int control, raw, status;

	if (!hw->verified || hw->raw < D2355_IIN_COLLAPSE_MIN_RAW ||
	    (hw->control & BIT(2)))
		return false;
	if (regmap_read(chg->regmap, chg->control_base, &control) ||
	    regmap_read(chg->regmap, chg->control_base + hw->regs->limit, &raw) ||
	    regmap_read(chg->regmap, chg->status_base + hw->regs->collapse, &status))
		return false;
	return !(control & BIT(2)) && raw == D2355_IIN_COLLAPSE_RAW &&
	       (status & hw->regs->collapse_bit);
}

/* Is a high-voltage input enabled? @control is the input control byte. */
static int tristar_d2355_hv(struct tristar_charger *chg, unsigned int control,
			    bool *hv)
{
	struct tristar_d2355 *hw = chg->chip_data;
	int ret = 0;

	if (hw->regs->hv)
		ret = regmap_read(chg->regmap, chg->control_base + hw->regs->hv,
				  &control);
	*hv = control & BIT(1);
	return ret;
}

static int tristar_d2355_disable(struct tristar_charger *chg)
{
	unsigned int control, check;
	int ret;

	ret = regmap_read(chg->regmap, chg->control_base, &control);
	if (!ret)
		ret = regmap_write(chg->regmap, chg->control_base, control | BIT(2));
	if (!ret)
		ret = regmap_read(chg->regmap, chg->control_base, &check);
	if (!ret && check != (control | BIT(2)))
		ret = -EIO;
	return ret;
}

static int tristar_d2355_read_limit(struct tristar_charger *chg, unsigned int *code)
{
	struct tristar_d2355 *hw = chg->chip_data;
	unsigned int before, raw, after, result;
	bool hv;
	int ret;

	mutex_lock(&hw->io_lock);
	ret = regmap_read(chg->regmap, chg->control_base, &before);
	if (!ret)
		ret = regmap_read(chg->regmap, chg->control_base + hw->regs->limit, &raw);
	if (!ret)
		ret = regmap_read(chg->regmap, chg->control_base, &after);
	if (!ret)
		ret = tristar_d2355_hv(chg, after, &hv);
	if (ret)
		goto out;
	if (before != after) {
		ret = -ESTALE;
		goto out;
	}
	if (after & BIT(2)) {
		result = 0;
	} else if (hv) {
		ret = -EOPNOTSUPP; /* Only verified low-voltage range zero. */
		goto out;
	} else if (hw->verified) {
		if (raw != hw->raw || after != hw->control) {
			ret = -ESTALE;
			goto out;
		}
		result = hw->requested;
	} else {
		/* Initial handoff setting only; never adopt a higher grant. */
		result = max(raw, 8U);
	}
	*code = result;
out:
	mutex_unlock(&hw->io_lock);
	return ret;
}

static unsigned int tristar_d2355_code_ma(struct tristar_charger *chg,
					unsigned int code)
{
	return code * 10;
}

static unsigned int tristar_d2355_ma_code(struct tristar_charger *chg,
					unsigned int ma)
{
	return ma < 80 ? 0 : min(ma / 10, 254U);
}

static int tristar_d2355_write_limit(struct tristar_charger *chg, unsigned int code)
{
	struct tristar_d2355 *hw = chg->chip_data;
	unsigned int control, check, epoch = atomic_read(&chg->epoch);
	unsigned int allowance;
	u8 raw = 8;
	bool disabled, hv;
	int ret, recovery;

	if (code > 254)
		return -ERANGE;
	mutex_lock(&hw->io_lock);
	if (hw->fault && code) {
		ret = -EIO;
		goto out;
	}
	if (code > chg->chip->fallback_code) {
		allowance = max(chg->source_ma, tristar_usb_ma(chg));
		if (!chg->present || epoch != chg->epoch_seen ||
		    code * 10 > min(allowance, chg->max_ma)) {
			ret = -ESTALE;
			goto out;
		}
	}
	ret = regmap_read(chg->regmap, chg->control_base, &control);
	if (!ret)
		ret = tristar_d2355_hv(chg, control, &hv);
	if (ret)
		goto out;
	if (code && hv) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	if (code) {
		ret = d2355_current_encode(&hw->calibration, 0, code * 10,
					  &raw, &disabled);
		if (ret)
			goto out;
		if (disabled) {
			ret = -ERANGE;
			goto out;
		}
	}
	if (!code) {
		hw->collapse_ma = 0;
	} else if (code <= chg->chip->fallback_code &&
		   tristar_d2355_hw_collapsed(chg)) {
		unsigned int ma = hw->requested * 10;

		hw->collapse_ma = hw->collapse_ma ? min(hw->collapse_ma, ma) : ma;
		dev_dbg(chg->dev, "D2355 collapsed input limit at %u mA before withdrawal\n",
			ma);
	}
	hw->verified = false;
	ret = tristar_d2355_disable(chg);
	if (ret) {
		hw->fault = true;
		goto out;
	}
	if (!code)
		goto verified;
	ret = regmap_write(chg->regmap, chg->control_base + hw->regs->limit, raw);
	if (!ret)
		ret = regmap_read(chg->regmap, chg->control_base + hw->regs->limit, &check);
	if (!ret && check != raw)
		ret = -EIO;
	if (!ret)
		ret = regmap_read(chg->regmap, chg->control_base, &check);
	if (!ret && check != (control | BIT(2)))
		ret = -ESTALE;
	if (!ret && code > chg->chip->fallback_code &&
	    epoch != atomic_read(&chg->epoch))
		ret = -ESTALE;
	if (!ret)
		ret = regmap_write(chg->regmap, chg->control_base, control & ~BIT(2));
	if (!ret)
		ret = regmap_read(chg->regmap, chg->control_base, &check);
	if (!ret && check != (control & ~BIT(2)))
		ret = -EIO;
	/* Publish before the final epoch check: an IRQ must see the grant and
	 * wait for io_lock, or invalidate this check and force recovery below.
	 */
	if (!ret) {
		WRITE_ONCE(chg->code, code);
		smp_mb(); /* Pairs with invalidation before IRQ withdrawal. */
	}
	if (!ret && code > chg->chip->fallback_code &&
	    epoch != atomic_read(&chg->epoch))
		ret = -ESTALE;
	if (ret) {
		recovery = tristar_d2355_disable(chg);
		if (recovery)
			hw->fault = true;
		else
			WRITE_ONCE(chg->code, 0);
		goto out;
	}
verified:
	hw->requested = code;
	hw->raw = raw;
	hw->control = code ? control & ~BIT(2) : control | BIT(2);
	hw->verified = true;
	WRITE_ONCE(chg->code, code);
out:
	mutex_unlock(&hw->io_lock);
	return ret;
}

static int tristar_d2355_read_status(struct tristar_charger *chg, unsigned int *status)
{
	struct tristar_d2355 *hw = chg->chip_data;
	u8 bytes[10];
	int ret;

	if (WARN_ON(chg->chip->status_size > sizeof(bytes)))
		return -EINVAL;
	ret = regmap_bulk_read(chg->regmap, chg->status_base, bytes,
			       chg->chip->status_size);
	/*
	 * Attachment starts source identification. Register 0x86 bit 5 is
	 * charger feedback and can be clear while the input limit is set.
	 */
	if (!ret)
		*status = bytes[hw->regs->online] & hw->regs->online_bit ?
			  D2355_TRISTAR_STATUS_ONLINE : 0;
	return ret;
}

static bool tristar_d2355_pack_allows(struct tristar_charger *chg,
				     const struct tristar_pack *pack)
{
	struct tristar_d2355 *hw = chg->chip_data;

	/*
	 * The gauge's full flag remains valid when the pack supplies power.
	 * Only the charge current is bounded: a discharge is the system's own
	 * load, which more input only reduces (see tristar_pack_allows_grant()).
	 */
	return !pack->full &&
	       pack->temp >= hw->pack_limits[0] && pack->temp <= hw->pack_limits[1] &&
	       pack->voltage_uv >= hw->pack_limits[2] &&
	       pack->voltage_uv <= (chg->pack_vmax_uv ?: hw->pack_limits[3]) &&
	       pack->current_ua <= hw->pack_limits[5];
}

static int tristar_d2355_prepare_regs(struct tristar_charger *chg,
				      const struct tristar_d2355_regs *regs)
{
	struct device *dev = chg->dev;
	struct tristar_d2355 *hw;
	struct device_node *np;
	struct i2c_client *adc;
	const void *table;
	u32 limits[6];
	int len;
	unsigned int i;
	int ret;

	if (chg->max_ma > 2540 || chg->max_ma < 80)
		return -EINVAL;
	hw = devm_kzalloc(dev, sizeof(*hw), GFP_KERNEL);
	if (!hw)
		return -ENOMEM;
	hw->regs = regs;
	ret = devm_mutex_init(dev, &hw->io_lock);
	if (ret)
		return ret;
	ret = device_property_read_u32_array(dev, "apple,pack-limits", limits, 6);
	if (ret)
		return ret;
	for (i = 0; i < 6; i++)
		hw->pack_limits[i] = (s32)limits[i];
	for (i = 0; i < 6; i += 2)
		if (hw->pack_limits[i] > hw->pack_limits[i + 1])
			return -EINVAL;
	if (hw->pack_limits[2] <= 0)
		return -EINVAL;
	/* The unit's ADT /charger table, copied by the boot loader */
	table = of_get_property(dev->of_node, "apple,usb-input-limit-calibration-hv", &len);
	if (table) {
		ret = d2355_calibration_parse_hv(table, len, &hw->calibration);
	} else {
		table = of_get_property(dev->of_node, "apple,usb-input-limit-calibration", &len);
		if (!table)
			return -ENOENT;
		ret = d2355_calibration_parse_lv(table, len, &hw->calibration);
	}
	if (ret)
		return ret;
	np = of_parse_phandle(dev->of_node, "apple,adc-pmic", 0);
	if (!np)
		return -EINVAL;
	adc = of_find_i2c_device_by_node(np);
	of_node_put(np);
	if (!adc)
		return -EPROBE_DEFER;
	ret = devm_add_action_or_reset(dev, tristar_put_client, adc);
	if (ret)
		return ret;
	chg->adc_regmap = dev_get_regmap(&adc->dev, NULL);
	if (!chg->adc_regmap)
		return -EPROBE_DEFER;
	if (!device_link_add(dev, &adc->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		return -ENOMEM;
	chg->chip_data = hw;
	return 0;
}

static int tristar_d2355_prepare(struct tristar_charger *chg)
{
	return tristar_d2355_prepare_regs(chg, &tristar_d2355_regs);
}

static int tristar_d2231_prepare(struct tristar_charger *chg)
{
	return tristar_d2355_prepare_regs(chg, &tristar_d2231_regs);
}

static enum tristar_sag tristar_d2355_input_sag(struct tristar_charger *chg,
						unsigned int *at_ma)
{
	struct tristar_d2355 *hw = chg->chip_data;
	enum tristar_sag sag = tristar_vbus_sag(chg, at_ma);

	if (sag != TRISTAR_SAG_NONE)
		return sag;

	mutex_lock(&hw->io_lock);
	if (hw->collapse_ma) {
		*at_ma = hw->collapse_ma;
		if (chg->sag_seen)
			hw->collapse_ma = 0;
		sag = TRISTAR_SAG_DROOP;
	} else if (tristar_d2355_hw_collapsed(chg)) {
		dev_dbg(chg->dev, "D2355 collapsed input limit at %u mA\n",
			hw->requested * 10);
		sag = TRISTAR_SAG_DROOP;
	}
	mutex_unlock(&hw->io_lock);
	return sag;
}

static void tristar_d2355_reset_sag(struct tristar_charger *chg)
{
	struct tristar_d2355 *hw = chg->chip_data;

	mutex_lock(&hw->io_lock);
	hw->collapse_ma = 0;
	mutex_unlock(&hw->io_lock);
}

static const struct tristar_chip_info tristar_d2355_chip = {
	.input_sag = tristar_d2355_input_sag,
	.reset_sag = tristar_d2355_reset_sag,
	.prepare = tristar_d2355_prepare,
	.pack_allows = tristar_d2355_pack_allows,
	.status_size = 10,
	.control_size = 12,
	.adc_error_mask = 0xc0,
	.strict_limit_errors = true,
	.require_pack_telemetry = true,
	.invalidate_on_line = true,
	.read_limit = tristar_d2355_read_limit,
	.write_limit = tristar_d2355_write_limit,
	.code_ma = tristar_d2355_code_ma,
	.ma_code = tristar_d2355_ma_code,
	.read_status = tristar_d2355_read_status,
	.handoff_code = 8, /* 80 mA baseline; disabling input (0) blanks status 0x81 bit 7. */
	.attach_code = 8,
	.online_status = D2355_TRISTAR_STATUS_ONLINE,
	.ramp_step_ms = 500,
	.fallback_code = 8, /* Preserve measured J120 80 mA baseline until identified. */
};

/*
 * The D2231 (J98a, J99a): the D2355's encoding, calibration and collapse
 * test at its own registers, with the Aria's ADC as on the J127. iBoot
 * leaves 100 mA (0x0a) and the chip sets 90 mA (0x09) itself on attach;
 * the 80 mA baseline lies below both.
 */
static const struct tristar_chip_info tristar_d2231_chip = {
	.input_sag = tristar_d2355_input_sag,
	.reset_sag = tristar_d2355_reset_sag,
	.prepare = tristar_d2231_prepare,
	.pack_allows = tristar_d2355_pack_allows,
	.status_size = 7,
	.control_size = 0x1fd - 0x10 + 1,
	.adc_error_mask = 0xc0,
	.strict_limit_errors = true,
	.require_pack_telemetry = true,
	.invalidate_on_line = true,
	.read_limit = tristar_d2355_read_limit,
	.write_limit = tristar_d2355_write_limit,
	.code_ma = tristar_d2355_code_ma,
	.ma_code = tristar_d2355_ma_code,
	.read_status = tristar_d2355_read_status,
	.handoff_code = 8,
	.attach_code = 8,
	.online_status = D2355_TRISTAR_STATUS_ONLINE,
	.ramp_step_ms = 500,
	.fallback_code = 8,
};
