// SPDX-License-Identifier: GPL-2.0
/* Broadcom BCM4773 family GNSS UART transport */

#include <linux/delay.h>
#include <linux/gnss.h>
#include <linux/gpio/consumer.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/serdev.h>

#include "serial.h"

struct bcm_data {
	struct gpio_desc *enable;
	struct gpio_desc *wake;
	bool active;
	bool retained;
};

static int bcm_standby(struct bcm_data *data)
{
	int ret;

	if (!data->active)
		return 0;

	ret = gpiod_set_value_cansleep(data->enable, 0);
	if (!ret && data->wake) {
		/* Hold wake until the receiver has entered standby. */
		msleep(20);
		ret = gpiod_set_value_cansleep(data->wake, 0);
	}
	/* After any other error, runtime PM would refuse the device for good. */
	if (ret)
		return -EAGAIN;

	data->active = false;

	return 0;
}

static int bcm_set_power(struct gnss_serial *gserial,
			 enum gnss_serial_pm_state state)
{
	struct bcm_data *data = gnss_serial_get_drvdata(gserial);
	int ret;

	if (state != GNSS_SERIAL_ACTIVE)
		return bcm_standby(data);

	/* Leave the bootloader's pin states alone until first use. */
	ret = gpiod_direction_output(data->enable, 0);
	if (ret)
		return ret;
	if (data->wake) {
		/* Without wake, CTS drops when the receiver starts up. */
		ret = gpiod_direction_output(data->wake, 1);
		if (ret)
			return ret;
	}
	data->active = true;
	msleep(20);

	/* Release standby and let the receiver reach autobaud. */
	ret = gpiod_set_value_cansleep(data->enable, 1);
	if (ret) {
		bcm_standby(data);
		return ret;
	}
	msleep(100);
	gserial->last_rx = 0;

	return 0;
}

/*
 * Standby erases the firmware that userspace has loaded. A receiver that
 * userspace has stopped keeps it and sleeps by itself once wake is released, so
 * leave that one enabled. One that still listens would go on during system
 * sleep. It is never silent for more than about a second, so two seconds of
 * silence tell the two apart.
 */
static int bcm_suspend(struct gnss_serial *gserial)
{
	struct bcm_data *data = gnss_serial_get_drvdata(gserial);

	data->retained = data->wake && gserial->last_rx &&
			 time_after(jiffies, gserial->last_rx + 2 * HZ);
	if (!data->retained)
		return bcm_standby(data);

	return gpiod_set_value_cansleep(data->wake, 0);
}

static int bcm_resume(struct gnss_serial *gserial)
{
	struct bcm_data *data = gnss_serial_get_drvdata(gserial);

	if (!data->retained)
		return bcm_set_power(gserial, GNSS_SERIAL_ACTIVE);

	return gpiod_set_value_cansleep(data->wake, 1);
}

static const struct gnss_serial_ops bcm_ops = {
	.set_power = bcm_set_power,
	.suspend = bcm_suspend,
	.resume = bcm_resume,
};

static int bcm_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	struct gnss_serial *gserial;
	struct bcm_data *data;
	u32 speed;
	int ret;

	if (device_property_read_u32(dev, "current-speed", &speed) || !speed)
		return dev_err_probe(dev, -EINVAL, "missing or invalid baud rate\n");

	gserial = gnss_serial_allocate(serdev, sizeof(*data));
	if (IS_ERR(gserial))
		return PTR_ERR(gserial);

	gserial->ops = &bcm_ops;
	gserial->gdev->type = GNSS_TYPE_BCM;
	gserial->speed = speed;
	gserial->flow_control = true;
	/* A powered-down or missing chip can leave CTS deasserted. */
	gserial->write_timeout = msecs_to_jiffies(500);

	data = gnss_serial_get_drvdata(gserial);
	data->enable = devm_gpiod_get(dev, "enable", GPIOD_ASIS);
	if (IS_ERR(data->enable)) {
		ret = dev_err_probe(dev, PTR_ERR(data->enable), "no enable GPIO\n");
		goto err_free;
	}

	data->wake = devm_gpiod_get_optional(dev, "device-wakeup", GPIOD_ASIS);
	if (IS_ERR(data->wake)) {
		ret = dev_err_probe(dev, PTR_ERR(data->wake), "cannot get wake GPIO\n");
		goto err_free;
	}

	ret = gnss_serial_register(gserial);
	if (ret) {
		bcm_standby(data);
		goto err_free;
	}

	return 0;

err_free:
	gnss_serial_free(gserial);
	return ret;
}

static void bcm_remove(struct serdev_device *serdev)
{
	struct gnss_serial *gserial = serdev_device_get_drvdata(serdev);
	struct bcm_data *data = gnss_serial_get_drvdata(gserial);
	int ret;

	gnss_serial_deregister(gserial);
	/* Disabling runtime PM may have cancelled a pending suspend. */
	ret = bcm_standby(data);
	if (ret)
		dev_warn(&serdev->dev, "failed to enter standby: %d\n", ret);
	gnss_serial_free(gserial);
}

static const struct of_device_id bcm_of_match[] = {
	{ .compatible = "brcm,bcm4773" },
	{ }
};
MODULE_DEVICE_TABLE(of, bcm_of_match);

static struct serdev_device_driver bcm_driver = {
	.driver = {
		.name = "gnss-bcm",
		.of_match_table = bcm_of_match,
		.pm = &gnss_serial_pm_ops,
	},
	.probe = bcm_probe,
	.remove = bcm_remove,
};
module_serdev_device_driver(bcm_driver);

MODULE_DESCRIPTION("Broadcom BCM4773 family serial GNSS receiver");
MODULE_LICENSE("GPL");
