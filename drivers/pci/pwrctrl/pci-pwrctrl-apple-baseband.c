// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple PCIe baseband power control
 *
 * The Qualcomm modem of the iPhone 6s and 6s Plus ("Mav13",
 * 17cb:0300) sits behind an apcie port that iOS keeps off until the modem
 * has been powered: the ADT marks the port "manual-enable". This driver is
 * the pci-pwrctrl endpoint that powers the modem before the port trains,
 * in the order the iOS baseband driver uses (ADT /baseband functions and
 * its `config` words: 500 ms power key, 100 ms reset readback, 100 ms
 * settle, 250 ms power-cycle low time):
 *
 *   bb_on high (kept high from init on), coredump low, bb_rst and radio_on
 *   released (inputs), 110 ms; radio_on asserted for 500 ms, released;
 *   10 ms; then bb_rst read back until the modem lets it go high (up to
 *   100 ms in 10 ms steps), and 100 ms to settle before the link trains.
 *
 * Power off is iOS's power cycle without the restart: bb_on low.
 * bb_ldo is left alone: iOS's kernel never raises it either (only its
 * userspace does, for the USB side of the modem).
 */
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pci-pwrctrl.h>
#include <linux/platform_device.h>

#define APPLE_BB_POWER_KEY_MS		500	/* ADT config[1] */
#define APPLE_BB_MAV13_RESET_US		100000	/* ADT config[5] */
#define APPLE_BB_ICE18_RESET_US		1000000
#define APPLE_BB_SETTLE_MS		100	/* ADT config[9] */
#define APPLE_BB_OFF_MS			250	/* ADT config[0] */

struct apple_bb_pwrctrl_data {
	bool has_radio_on;
	bool has_ldo;
	bool exton_output;
	bool power_cycle;
	bool on_demand;
	unsigned int reset_timeout_us;
	int (*power_on)(struct pci_pwrctrl *pwrctrl);
	int (*power_off)(struct pci_pwrctrl *pwrctrl);
};

struct apple_bb_pwrctrl {
	struct pci_pwrctrl pwrctrl;
	const struct apple_bb_pwrctrl_data *data;
	struct gpio_desc *bb_on;	/* PMU GPIO, output */
	struct gpio_desc *bb_ldo;	/* optional PMU GPIO, output (XMM7360) */
	struct gpio_desc *sw_sdn;	/* optional, output: asserted = modem shut down */
	struct gpio_desc *radio_on;	/* power key: asserted = driven, released = input */
	struct gpio_desc *bb_rst;	/* reset: released = input, read back */
	struct gpio_desc *coredump;	/* optional, output */
	struct gpio_desc *reset_det;	/* optional, input: asserted = modem in reset */
	struct gpio_desc *exton;	/* optional, input (wake) or output (XMM7360) */
};

/* An Apple "release" leaves the pin to the modem: input, never driven inactive. */
static int apple_bb_release(struct gpio_desc *gpio)
{
	return gpio ? gpiod_direction_input(gpio) : 0;
}

static int apple_bb_assert(struct gpio_desc *gpio)
{
	return gpio ? gpiod_direction_output(gpio, 1) : 0;
}

static int apple_bb_power_on(struct pci_pwrctrl *pwrctrl)
{
	struct apple_bb_pwrctrl *bb =
		container_of(pwrctrl, struct apple_bb_pwrctrl, pwrctrl);
	struct device *dev = pwrctrl->dev;
	int ret, rst;

	if (bb->sw_sdn) {
		ret = gpiod_set_value_cansleep(bb->sw_sdn, 0);
		if (ret)
			return ret;
	}

	ret = gpiod_set_value_cansleep(bb->bb_on, 1);
	if (ret)
		return ret;
	if (bb->coredump)
		gpiod_set_value_cansleep(bb->coredump, 0);

	ret = apple_bb_release(bb->bb_rst) ?: apple_bb_release(bb->radio_on);
	if (ret)
		return ret;

	if (bb->data->has_radio_on) {
		msleep(110);

		ret = apple_bb_assert(bb->radio_on);
		if (ret)
			return ret;
		msleep(APPLE_BB_POWER_KEY_MS);
		ret = apple_bb_release(bb->radio_on);
		if (ret)
			return ret;
		usleep_range(10000, 11000);
	}

	/* bb_rst is active low: logical 0 = the modem left reset */
	ret = read_poll_timeout(gpiod_get_value_cansleep, rst, rst <= 0,
				10000, bb->data->reset_timeout_us, false,
				bb->bb_rst);
	if (rst < 0)
		return rst;
	if (ret)
		dev_warn(dev, "modem held bb_rst low for %u ms\n",
			 bb->data->reset_timeout_us / 1000);

	msleep(APPLE_BB_SETTLE_MS);

	if (bb->reset_det || bb->exton)
		dev_info(dev, "powered on, reset_det %s%s\n",
			 bb->reset_det ?
				(gpiod_get_value_cansleep(bb->reset_det) ?
					"in reset" : "alive") : "n/a",
			 bb->exton ?
				(gpiod_get_value_cansleep(bb->exton) ?
					", exton high" : ", exton low") : "");
	return 0;
}

static int apple_bb_power_off(struct pci_pwrctrl *pwrctrl)
{
	struct apple_bb_pwrctrl *bb =
		container_of(pwrctrl, struct apple_bb_pwrctrl, pwrctrl);
	int ret;

	if (bb->sw_sdn) {
		gpiod_set_value_cansleep(bb->sw_sdn, 1);
		msleep(500);
	}
	apple_bb_release(bb->radio_on);
	apple_bb_release(bb->bb_rst);
	ret = gpiod_set_value_cansleep(bb->bb_on, 0);
	msleep(APPLE_BB_OFF_MS);
	return ret;
}

/*
 * XMM7480 has a shutdown request instead of a power key. Allow the
 * modem to shut down before asserting reset and dropping the supply.
 * Drive the dump line low while powered off to avoid back-powering it.
 */
static int apple_xmm7480_power_off(struct pci_pwrctrl *pwrctrl)
{
	struct apple_bb_pwrctrl *bb =
		container_of(pwrctrl, struct apple_bb_pwrctrl, pwrctrl);
	int ret, reset, power, dump;

	ret = apple_bb_assert(bb->sw_sdn);
	msleep(100);
	reset = apple_bb_assert(bb->bb_rst);
	power = gpiod_set_value_cansleep(bb->bb_on, 0);
	dump = gpiod_set_value_cansleep(bb->coredump, 1);
	msleep(350);

	return ret ?: reset ?: power ?: dump;
}

static int apple_xmm7480_power_on(struct pci_pwrctrl *pwrctrl)
{
	struct apple_bb_pwrctrl *bb =
		container_of(pwrctrl, struct apple_bb_pwrctrl, pwrctrl);
	int ret;

	/* The boot loader may have left the endpoint running. */
	ret = apple_xmm7480_power_off(pwrctrl);
	if (ret)
		return ret;

	ret = apple_bb_release(bb->sw_sdn);
	if (ret)
		return ret;

	ret = gpiod_set_value_cansleep(bb->bb_on, 1);
	if (ret)
		goto power_off;

	ret = gpiod_set_value_cansleep(bb->coredump, 0);
	if (ret)
		goto power_off;

	ret = apple_bb_release(bb->bb_rst);
	if (ret)
		goto power_off;

	msleep(100);
	return 0;

power_off:
	apple_xmm7480_power_off(pwrctrl);
	return ret;
}

static int apple_xmm7360_power_off(struct pci_pwrctrl *pwrctrl)
{
	struct apple_bb_pwrctrl *bb =
		container_of(pwrctrl, struct apple_bb_pwrctrl, pwrctrl);
	int ret = 0, err;

	err = gpiod_set_value_cansleep(bb->sw_sdn, 1);
	ret = ret ?: err;
	usleep_range(2000, 3000);

	err = gpiod_set_value_cansleep(bb->bb_rst, 1);
	ret = ret ?: err;
	err = gpiod_set_value_cansleep(bb->bb_on, 0);
	ret = ret ?: err;
	if (bb->bb_ldo) {
		err = gpiod_set_value_cansleep(bb->bb_ldo, 0);
		ret = ret ?: err;
	}
	if (bb->exton) {
		err = gpiod_set_value_cansleep(bb->exton, 0);
		ret = ret ?: err;
	}
	if (bb->coredump) {
		err = gpiod_set_value_cansleep(bb->coredump, 0);
		ret = ret ?: err;
	}

	msleep(APPLE_BB_OFF_MS);
	return ret;
}

static int apple_xmm7360_power_on(struct pci_pwrctrl *pwrctrl)
{
	struct apple_bb_pwrctrl *bb =
		container_of(pwrctrl, struct apple_bb_pwrctrl, pwrctrl);
	struct device *dev = pwrctrl->dev;
	int ret;

	if (bb->coredump) {
		ret = gpiod_set_value_cansleep(bb->coredump, 0);
		if (ret)
			goto power_off;
	}

	if (bb->exton) {
		ret = gpiod_set_value_cansleep(bb->exton, 1);
		if (ret)
			goto power_off;
		usleep_range(2000, 3000);
	}

	if (bb->bb_ldo) {
		ret = gpiod_set_value_cansleep(bb->bb_ldo, 1);
		if (ret)
			goto power_off;
		usleep_range(1000, 2000);
	}

	ret = gpiod_set_value_cansleep(bb->bb_on, 1);
	if (ret)
		goto power_off;
	usleep_range(10000, 12000);

	ret = gpiod_set_value_cansleep(bb->sw_sdn, 0);
	if (ret)
		goto power_off;
	usleep_range(2000, 3000);

	ret = gpiod_set_value_cansleep(bb->bb_rst, 1);
	if (ret)
		goto power_off;
	usleep_range(10000, 12000);
	ret = gpiod_set_value_cansleep(bb->bb_rst, 0);
	if (ret)
		goto power_off;

	msleep(APPLE_BB_SETTLE_MS);

	if (bb->reset_det)
		dev_info(dev, "powered on, reset_det %s\n",
			 gpiod_get_value_cansleep(bb->reset_det) ?
				"in reset" : "alive");
	return 0;

power_off:
	apple_xmm7360_power_off(pwrctrl);
	return ret;
}

static int apple_bb_pwrctrl_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_bb_pwrctrl *bb;
	enum gpiod_flags flags;
	int ret;

	bb = devm_kzalloc(dev, sizeof(*bb), GFP_KERNEL);
	if (!bb)
		return -ENOMEM;

	bb->data = of_device_get_match_data(dev);
	if (!bb->data)
		return -ENODEV;

	/* XMM7480, XMM7360 and Mav16 start with the power rail disabled. */
	flags = (bb->data->power_cycle || bb->data->has_ldo ||
		 bb->data->on_demand) ? GPIOD_OUT_LOW : GPIOD_OUT_HIGH;
	bb->bb_on = devm_gpiod_get(dev, "bb-on", flags);
	if (IS_ERR(bb->bb_on))
		return dev_err_probe(dev, PTR_ERR(bb->bb_on), "bb-on GPIO\n");
	if (bb->data->has_ldo) {
		bb->bb_ldo = devm_gpiod_get(dev, "bb-ldo", GPIOD_OUT_LOW);
		if (IS_ERR(bb->bb_ldo))
			return dev_err_probe(dev, PTR_ERR(bb->bb_ldo),
					     "bb-ldo GPIO\n");
	}
	if (bb->data->power_cycle)
		bb->sw_sdn = devm_gpiod_get(dev, "shutdown", GPIOD_IN);
	else if (bb->data->has_ldo)
		bb->sw_sdn = devm_gpiod_get(dev, "shutdown", GPIOD_OUT_HIGH);
	else
		bb->sw_sdn = devm_gpiod_get_optional(dev, "shutdown", GPIOD_OUT_HIGH);
	if (IS_ERR(bb->sw_sdn))
		return dev_err_probe(dev, PTR_ERR(bb->sw_sdn), "shutdown GPIO\n");
	if (bb->data->has_radio_on) {
		bb->radio_on = devm_gpiod_get(dev, "radio-on", GPIOD_IN);
		if (IS_ERR(bb->radio_on))
			return dev_err_probe(dev, PTR_ERR(bb->radio_on),
					     "radio-on GPIO\n");
	}
	flags = bb->data->has_ldo ? GPIOD_OUT_HIGH : GPIOD_IN;
	bb->bb_rst = devm_gpiod_get(dev, "reset", flags);
	if (IS_ERR(bb->bb_rst))
		return dev_err_probe(dev, PTR_ERR(bb->bb_rst), "reset GPIO\n");
	flags = bb->data->power_cycle ? GPIOD_OUT_HIGH : GPIOD_OUT_LOW;
	bb->coredump = devm_gpiod_get_optional(dev, "coredump", flags);
	if (IS_ERR(bb->coredump))
		return dev_err_probe(dev, PTR_ERR(bb->coredump), "coredump GPIO\n");
	bb->reset_det = devm_gpiod_get_optional(dev, "reset-detect", GPIOD_IN);
	if (IS_ERR(bb->reset_det))
		return dev_err_probe(dev, PTR_ERR(bb->reset_det), "reset-detect GPIO\n");
	flags = bb->data->exton_output ? GPIOD_OUT_LOW : GPIOD_IN;
	bb->exton = devm_gpiod_get_optional(dev, "exton", flags);
	if (IS_ERR(bb->exton))
		return dev_err_probe(dev, PTR_ERR(bb->exton), "exton GPIO\n");

	bb->pwrctrl.power_on = bb->data->power_on;
	bb->pwrctrl.power_off = bb->data->power_off;
	bb->pwrctrl.on_demand = bb->data->on_demand;
	pci_pwrctrl_init(&bb->pwrctrl, dev);

	ret = devm_pci_pwrctrl_device_set_ready(dev, &bb->pwrctrl);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register power control\n");

	return 0;
}

static const struct apple_bb_pwrctrl_data apple_bb_mav13_data = {
	.has_radio_on = true,
	.reset_timeout_us = APPLE_BB_MAV13_RESET_US,
	.power_on = apple_bb_power_on,
	.power_off = apple_bb_power_off,
};

/*
 * The iPhone 7's Mav16 (MDM9x45). iOS drives it with the iPhone 6s's driver
 * and the same timing. Left off until its slot is powered, as the XMM7360.
 */
static const struct apple_bb_pwrctrl_data apple_bb_mav16_data = {
	.has_radio_on = true,
	.on_demand = true,
	.reset_timeout_us = APPLE_BB_MAV13_RESET_US,
	.power_on = apple_bb_power_on,
	.power_off = apple_bb_power_off,
};

static const struct apple_bb_pwrctrl_data apple_bb_ice18_data = {
	.has_radio_on = false,
	.reset_timeout_us = APPLE_BB_ICE18_RESET_US,
	.power_on = apple_bb_power_on,
	.power_off = apple_bb_power_off,
};

static const struct apple_bb_pwrctrl_data apple_bb_xmm7480_data = {
	.power_cycle = true,
	.power_on = apple_xmm7480_power_on,
	.power_off = apple_xmm7480_power_off,
};

/*
 * The XMM7360 draws about 42 mA as soon as it is powered, before any firmware
 * is loaded (iPhone 7, screen off: 237.8 mA idle powered, 193.5 mA off), and
 * only its user can tell whether it is needed: the AP sees no SIM. So it is
 * powered on demand, when userspace switches its port on (T8010's host
 * controller offers the port as a PCI hotplug slot). The other modems are
 * still powered at boot: their host controllers power each port they bring
 * up, and offer no switch for a port left off.
 */
static const struct apple_bb_pwrctrl_data apple_bb_xmm7360_data = {
	.has_ldo = true,
	.exton_output = true,
	.on_demand = true,
	.power_on = apple_xmm7360_power_on,
	.power_off = apple_xmm7360_power_off,
};

static const struct of_device_id apple_bb_pwrctrl_of_match[] = {
	/* Qualcomm MDM9x35, iPhone 6s and 6s Plus */
	{ .compatible = "pci17cb,300", .data = &apple_bb_mav13_data },
	/* Qualcomm MDM9x45, iPhone 7 */
	{ .compatible = "pci17cb,301", .data = &apple_bb_mav16_data },
	/* Qualcomm MDM9655 ("Mav17"), iPhone 8 / 8 Plus / X Global */
	{ .compatible = "pci17cb,302", .data = &apple_bb_mav16_data },
	{ .compatible = "pci8086,7360", .data = &apple_bb_xmm7360_data },
	{ .compatible = "pci8086,7480", .data = &apple_bb_xmm7480_data },
	/* Intel XMM7560 ("ice18"), Apple A12 iPhones */
	{ .compatible = "apple,ice18", .data = &apple_bb_ice18_data },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_bb_pwrctrl_of_match);

static struct platform_driver apple_bb_pwrctrl_driver = {
	.driver = {
		.name = "pci-pwrctrl-apple-baseband",
		.of_match_table = apple_bb_pwrctrl_of_match,
	},
	.probe = apple_bb_pwrctrl_probe,
};
module_platform_driver(apple_bb_pwrctrl_driver);

MODULE_DESCRIPTION("Apple PCIe baseband power control driver");
MODULE_LICENSE("GPL");
