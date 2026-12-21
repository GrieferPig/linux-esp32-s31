// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SMC power switches
 *
 * On the A11 to A13 iPhones the SMC switches some peripheral supplies on
 * and off through write-only keys. A plain key takes 1 for on and 0 for off.
 * A function key (the ADT's pKW4 functions) takes the function's code from
 * the ADT with the state in its lowest bit; any other value, a plain 0
 * included, is an invalid code. A read of these keys fails, so the driver
 * keeps the state it last wrote.
 *
 * Which keys exist is a property of the SMC firmware, so the table lives
 * here, selected by compatible, instead of in the device tree.
 */

#include <linux/mfd/macsmc.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

struct macsmc_rail {
	const char *name;
	smc_key key;
	u32 on;
	u32 off;
	bool described;		/* only if the device tree has its node */
};

struct macsmc_regulator {
	struct apple_smc *smc;
	const struct macsmc_rail *rail;
	bool enabled;
};

static int macsmc_regulator_write(struct regulator_dev *rdev, bool on)
{
	struct macsmc_regulator *reg = rdev_get_drvdata(rdev);
	u32 val = on ? reg->rail->on : reg->rail->off;
	int ret;

	ret = apple_smc_write(reg->smc, reg->rail->key, &val, sizeof(val));
	if (ret)
		return ret;

	reg->enabled = on;
	return 0;
}

static int macsmc_regulator_enable(struct regulator_dev *rdev)
{
	return macsmc_regulator_write(rdev, true);
}

static int macsmc_regulator_disable(struct regulator_dev *rdev)
{
	return macsmc_regulator_write(rdev, false);
}

static int macsmc_regulator_is_enabled(struct regulator_dev *rdev)
{
	struct macsmc_regulator *reg = rdev_get_drvdata(rdev);

	return reg->enabled;
}

static const struct regulator_ops macsmc_regulator_ops = {
	.enable = macsmc_regulator_enable,
	.disable = macsmc_regulator_disable,
	.is_enabled = macsmc_regulator_is_enabled,
};

/* iPhone 8 / 8 Plus: the Touch ID sensor's supplies */
static const struct macsmc_rail macsmc_t8015_rails[] = {
	{ .name = "mesa-1v8", .key = SMC_KEY(rLDc), .on = 1 },
	{ .name = "mesa-3v0", .key = SMC_KEY(rLDa), .on = 1 },
	{ }
};

/*
 * iPhone XR: the touch controller's core supply and the enable of its clock,
 * the ADT multi-touch node's function-power_ldo = pKW4('rBK3', 0x5020000)
 * and function-clock_enable = pKW4('gP00', 0x8000000).
 *
 * iPad 8: the touch controller's analog and LDO supplies, the ADT
 * multi-touch node's function-power_ana = pKW4('rLD5', 0) and
 * function-power_ldo = pKW4('rLDn', 0). A board's SMC has only its own
 * keys; the others are skipped.
 */
static const struct macsmc_rail macsmc_t8020_rails[] = {
	{ .name = "touch-core", .key = SMC_KEY(rBK3),
	  .on = 0x05020001, .off = 0x05020000 },
	{ .name = "touch-clock", .key = SMC_KEY(gP00),
	  .on = 0x08000001, .off = 0x08000000 },
	{ .name = "touch-ana", .key = SMC_KEY(rLD5), .on = 1 },
	{ .name = "touch-ldo", .key = SMC_KEY(rLDn), .on = 1 },
	/*
	 * iPad 8: the cameras' supplies, the ADT isp node's
	 * function-cam_avdd_ldo = pKW4('rLDb', 0), -cam_avdd_ldo2 = 'rLDd',
	 * -cam0_ldo = 'rLDi' and -cam1_ldo = 'rLDh'. Other A12 boards
	 * (the XR's camera PMU supplies its sensors) leave them out.
	 */
	{ .name = "cam-avdd", .key = SMC_KEY(rLDb), .on = 1, .described = true },
	{ .name = "cam-avdd2", .key = SMC_KEY(rLDd), .on = 1, .described = true },
	{ .name = "cam0", .key = SMC_KEY(rLDi), .on = 1, .described = true },
	{ .name = "cam1", .key = SMC_KEY(rLDh), .on = 1, .described = true },
	{ }
};

/*
 * A12X/Z iPad Pro (J320): Bluetooth power (bluetooth function-power_enable =
 * pKW4('gp0f', 0)), Wi-Fi module power (amfm function-reg_on =
 * pKW4('gp10', 0)), and touchscreen analog/LDO supplies (multi-touch
 * function-power_ana = pKW4('rLDi', 0) and function-power_ldo =
 * pKW4('rLDd', 0)). Register bt-power before wlan-reg-on so gp0f is enabled
 * before wlan-reg-on is published to pci-pwrctrl-apple-wifi.
 */
static const struct macsmc_rail macsmc_t8027_rails[] = {
	{ .name = "bt-power", .key = SMC_KEY(gp0f),
	  .on = 0x00000001, .off = 0x00000000 },
	{ .name = "wlan-reg-on", .key = SMC_KEY(gp10),
	  .on = 0x00000001, .off = 0x00000000 },
	{ .name = "touch-ana", .key = SMC_KEY(rLDi), .on = 1 },
	{ .name = "touch-ldo", .key = SMC_KEY(rLDd), .on = 1 },
	{ }
};

/*
 * A13 iPhones, from their ADTs: the iPhone 11, 11 Pro and 11 Pro Max touch
 * controller's core supply and clock enable, as on the iPhone XR, and on
 * every A13 iPhone the Wi-Fi and Bluetooth module's power, the amfm node's
 * function-reg_on = pKW4('gP11', 0). The SE (2nd generation) clocks its
 * touch controller from the PMGR instead; where a key is missing, the rail
 * is skipped.
 */
static const struct macsmc_rail macsmc_t8030_rails[] = {
	{ .name = "touch-core", .key = SMC_KEY(rBK3),
	  .on = 0x05020001, .off = 0x05020000 },
	{ .name = "touch-clock", .key = SMC_KEY(gP00),
	  .on = 0x08000001, .off = 0x08000000 },
	{ .name = "wlan-reg-on", .key = SMC_KEY(gP11),
	  .on = 0x00000001, .off = 0x00000000 },
	{ }
};

static int macsmc_regulator_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_smc *smc = dev_get_drvdata(dev->parent);
	const struct macsmc_rail *rail = of_device_get_match_data(dev);

	if (!smc || !rail)
		return -ENODEV;

	for (; rail->name; rail++) {
		struct regulator_config config = { .dev = dev };
		struct regulator_desc *desc;
		struct macsmc_regulator *reg;
		struct regulator_dev *rdev;

		if (rail->described) {
			struct device_node *np = of_get_child_by_name(dev->of_node, rail->name);

			of_node_put(np);
			if (!np)
				continue;
		}
		if (!apple_smc_key_exists(smc, rail->key)) {
			dev_warn(dev, "%s: SMC key %p4ch missing, skipped\n",
				 rail->name, &rail->key);
			continue;
		}

		desc = devm_kzalloc(dev, sizeof(*desc), GFP_KERNEL);
		reg = devm_kzalloc(dev, sizeof(*reg), GFP_KERNEL);
		if (!desc || !reg)
			return -ENOMEM;

		reg->smc = smc;
		reg->rail = rail;

		desc->name = rail->name;
		desc->of_match = rail->name;
		desc->type = REGULATOR_VOLTAGE;
		desc->owner = THIS_MODULE;
		desc->ops = &macsmc_regulator_ops;

		config.driver_data = reg;
		rdev = devm_regulator_register(dev, desc, &config);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev),
					     "%s: register failed\n", rail->name);
	}

	return 0;
}

static const struct of_device_id macsmc_regulator_of_match[] = {
	{ .compatible = "apple,t8015-smc-regulator", .data = macsmc_t8015_rails },
	{ .compatible = "apple,t8020-smc-regulator", .data = macsmc_t8020_rails },
	{ .compatible = "apple,t8027-smc-regulator", .data = macsmc_t8027_rails },
	{ .compatible = "apple,t8030-smc-regulator", .data = macsmc_t8030_rails },
	{ }
};
MODULE_DEVICE_TABLE(of, macsmc_regulator_of_match);

static struct platform_driver macsmc_regulator_driver = {
	.driver = {
		.name = "macsmc-regulator",
		.of_match_table = macsmc_regulator_of_match,
	},
	.probe = macsmc_regulator_probe,
};
module_platform_driver(macsmc_regulator_driver);

MODULE_DESCRIPTION("Apple SMC power switches");
MODULE_LICENSE("Dual MIT/GPL");
MODULE_ALIAS("platform:macsmc-regulator");
