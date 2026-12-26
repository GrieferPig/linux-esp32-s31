// SPDX-License-Identifier: GPL-2.0-only
/*
 * Lightning Camera Adapter on the T8020 Lightning port.
 * The CBTL1612 routes the pins. The FAN53740 on a separate AP bus
 * supplies the accessory. Charging and VBUS policy stay with the SMC.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/timer.h>
#include <linux/usb/apple-tristar.h>

#include "apple-t8020.h"

#define TRI_DX			0x01
#define TRI_ACC			0x02
#define TRI_CTRL		0x05
#define TRI_DIG_ID		0x06
#define TRI_FAULT		0x0a
#define TRI_STATUS		0x0c
#define TRI_STATUS_VBUS		GENMASK(1, 0)
#define TRI_REVISION		0x0f

/* Time for the whole start, and between two passed checks in a session. */
#define CAMERA_START_MS		20000
#define CAMERA_WATCHDOG_MS	5000

#define FAN_MODE		0x20
#define FAN_OFF			0
#define FAN_LDO			1
#define FAN_BYPASS		3
#define FAN_BUCK_VOLTAGE	0x30
#define FAN_BUCK_CURRENT	0x31
#define FAN_LDO_VOLTAGE		0x40
#define FAN_LDO_3300		0x73
#define FAN_PREPARE		0x50

struct camera_pins {
	u8 status;
	u8 first;
	u8 dx;
	u8 acc;
};

/* The complete status byte includes both VBUS and orientation. */
static const struct camera_pins camera_pins[] = {
	{ 0xa0, 0x81, 0xa1, 0x30 },	/* no VBUS from the adapter */
	{ 0xe0, 0x18, 0x1a, 0x03 },
	{ 0xa3, 0x81, 0xa1, 0x30 },
	{ 0xe3, 0x18, 0x1a, 0x03 },
};

/* Accessories that are a USB device or lead to one. Never a cable to a computer. */
struct camera_type {
	const char *name;
	u8 id[8];
	/* Fourth byte of the 0x73 state reply. */
	u8 state;
	/* Runs from the 3.3 V LDO, and only without VBUS. */
	bool ldo_only;
};

static const struct camera_type camera_types[] = {
	{ "camera adapter", { 0x75, 0x11, 0xf0, 0, 0, 0, 0, 0xd6 }, 0xc0, false },
	/* RODE Lightning to USB-C lead */
	{ "accessory lead", { 0x75, 0x08, 0xf1, 0, 0, 0, 0, 0xd6 }, 0xf0, true },
};

struct apple_camera {
	struct device *dev;
	struct i2c_client *tri;
	struct i2c_client *fan;
	struct gpio_desc *afe;
	struct gpio_desc *reset;
	const struct camera_pins *pins;
	const struct camera_type *type;
	struct timer_list cutoff;
	bool expired;
	bool afe_idle;
	bool reset_idle;
	bool routed;
	bool dx_touched;
	bool acc;
	bool prepared;
	bool requested;
};

/* Bind the two suppliers without touching either bus at boot. */
static int camera_i2c_probe(struct i2c_client *client)
{
	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C | I2C_FUNC_SMBUS_BYTE_DATA))
		return -EOPNOTSUPP;
	return 0;
}

static const struct of_device_id camera_i2c_ids[] = {
	{ .compatible = "apple,tristar-cbtl1612" },
	{ .compatible = "fcs,fan53740" },
	{}
};
MODULE_DEVICE_TABLE(of, camera_i2c_ids);

struct i2c_driver apple_camera_i2c_driver = {
	.probe = camera_i2c_probe,
	.driver = {
		.name = "apple-camera-power",
		.of_match_table = camera_i2c_ids,
	},
};

static struct i2c_client *camera_client(struct device *dev, const char *prop,
					const char *compatible)
{
	struct device_node *np __free(device_node) = of_parse_phandle(dev->of_node, prop, 0);
	struct i2c_client *client;
	bool ready;

	if (!np || !of_device_is_compatible(np, compatible))
		return ERR_PTR(-EINVAL);
	client = of_find_i2c_device_by_node(np);
	if (!client)
		return ERR_PTR(-EPROBE_DEFER);

	/* A managed link keeps both suppliers bound through our teardown. */
	device_lock(&client->dev);
	ready = device_is_bound(&client->dev) &&
		client->dev.driver == &apple_camera_i2c_driver.driver &&
		device_link_add(dev, &client->dev, DL_FLAG_AUTOREMOVE_CONSUMER);
	device_unlock(&client->dev);
	put_device(&client->dev);
	return ready ? client : ERR_PTR(-EPROBE_DEFER);
}

static int camera_read(struct i2c_client *client, u8 reg)
{
	return i2c_smbus_read_byte_data(client, reg);
}

static int camera_write(struct i2c_client *client, u8 reg, u8 value)
{
	int ret;

	ret = i2c_smbus_write_byte_data(client, reg, value);
	if (ret)
		return ret;
	ret = camera_read(client, reg);
	if (ret < 0)
		return ret;
	return ret == value ? 0 : -EIO;
}

static bool camera_powered(const struct apple_camera *cam)
{
	return cam->pins->status & TRI_STATUS_VBUS;
}

/* The SMC reports the external input some time after the plug. */
static bool camera_input_online(void)
{
	union power_supply_propval val;
	struct power_supply *psy;
	bool ok;

	psy = power_supply_get_by_name("macsmc-ac");
	if (!psy)
		return false;
	ok = !power_supply_get_property(psy, POWER_SUPPLY_PROP_ONLINE, &val) &&
	     val.intval == 1;
	power_supply_put(psy);
	return ok;
}

/* Wants a cool, healthy battery, and external input if the adapter has VBUS. */
static bool camera_supply_ok(const struct apple_camera *cam)
{
	union power_supply_propval val;
	struct power_supply *psy;
	bool ok;

	if (camera_powered(cam) && !camera_input_online())
		return false;

	psy = power_supply_get_by_name("macsmc-battery");
	if (!psy)
		return false;
	ok = !power_supply_get_property(psy, POWER_SUPPLY_PROP_HEALTH, &val) &&
	     val.intval == POWER_SUPPLY_HEALTH_GOOD &&
	     !power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP, &val) &&
	     val.intval >= 150 && val.intval < 380;
	power_supply_put(psy);
	return ok;
}

static bool camera_present(struct apple_camera *cam)
{
	return !READ_ONCE(cam->expired) &&
	       camera_read(cam->tri, TRI_STATUS) == cam->pins->status &&
	       camera_read(cam->tri, TRI_FAULT) == 0 &&
	       camera_read(cam->tri, TRI_CTRL) == 0 &&
	       camera_read(cam->tri, TRI_DIG_ID) == cam->type->id[1];
}

static bool camera_route_ok(struct apple_camera *cam, u8 acc)
{
	return camera_present(cam) && gpiod_get_value(cam->reset) == 0 &&
	       gpiod_get_value_cansleep(cam->afe) == 0 &&
	       camera_read(cam->tri, TRI_DX) == cam->pins->dx &&
	       camera_read(cam->tri, TRI_ACC) == acc;
}

static bool camera_fan_idle(struct apple_camera *cam)
{
	return camera_read(cam->fan, FAN_MODE) == FAN_OFF &&
	       camera_read(cam->fan, FAN_PREPARE) == 1 &&
	       camera_read(cam->fan, FAN_LDO_VOLTAGE) == FAN_LDO_3300 &&
	       camera_read(cam->fan, FAN_BUCK_VOLTAGE) == 0x7b &&
	       camera_read(cam->fan, FAN_BUCK_CURRENT) == 0x0d;
}

/* Which known accessory answers? Changes nothing in the session state. */
static const struct camera_type *camera_ask(struct apple_camera *cam)
{
	static const u8 cmd[] = { 0x74, 0x00, 0x02 };
	u8 id[sizeof(camera_types[0].id)];
	int ret, i;

	ret = apple_cbtl1612_command(cam->tri, cmd, sizeof(cmd), id, sizeof(id));
	if (ret)
		return ERR_PTR(ret);
	for (i = 0; i < ARRAY_SIZE(camera_types); i++)
		if (!memcmp(id, camera_types[i].id, sizeof(id)))
			return &camera_types[i];
	return ERR_PTR(-ENODEV);
}

/* It must stay the accessory the session was routed for. */
static int camera_identify(struct apple_camera *cam)
{
	const struct camera_type *type = camera_ask(cam);

	if (IS_ERR(type))
		return PTR_ERR(type);
	return type == cam->type ? 0 : -ENODEV;
}

static int camera_interface(struct apple_camera *cam)
{
	static const u8 cmd = 0x76;
	u8 interface[12];

	return apple_cbtl1612_command(cam->tri, &cmd, 1, interface, sizeof(interface));
}

static int camera_state(struct apple_camera *cam, bool on)
{
	static const u8 cmd = 0x72;
	u8 expected[] = { 0x73, on ? 0xc0 : 0x80, 0, cam->type->state, 0 };
	u8 state[sizeof(expected) + 1];
	int ret;

	ret = apple_cbtl1612_command(cam->tri, &cmd, 1, state, sizeof(state));
	if (ret)
		return ret;
	/* Some camera adapters ACK the request but their state stays 80. */
	if (on && !cam->type->ldo_only && state[1] == 0x80)
		expected[1] = 0x80;
	return memcmp(state, expected, sizeof(expected)) ? -EPROTO : 0;
}

static int camera_request(struct apple_camera *cam, bool on)
{
	const u8 cmd[] = { 0x70, on ? 0xc0 : 0x80, 0 };
	u8 ack[2];
	int ret;

	if (!camera_route_ok(cam, cam->pins->acc))
		return -ENODEV;
	ret = apple_cbtl1612_command(cam->tri, cmd, sizeof(cmd), ack, sizeof(ack));
	if (ret)
		return ret;
	return camera_state(cam, on);
}

/* Independent of the sleeping I2C path and the HCD probe workqueues. */
static void camera_cutoff(struct timer_list *timer)
{
	struct apple_camera *cam = timer_container_of(cam, timer, cutoff);

	WRITE_ONCE(cam->expired, true);
	gpiod_set_value(cam->reset, 1);
}

int apple_camera_status(struct apple_camera *cam)
{
	return camera_read(cam->tri, TRI_STATUS);
}

/*
 * Is a known accessory plugged in? 0 if so, -ENODEV for anything else, and
 * -EAGAIN while the external input of a powered one is not online yet. With
 * VBUS (a charger, a computer) only the ID the CBTL1612 has cached is read,
 * so an ordinary cable never sees an extra request. The LDO-only lead is
 * refused with VBUS.
 */
int apple_camera_detect(struct apple_camera *cam, int status)
{
	int i;

	if (!(status & TRI_STATUS_VBUS))
		return PTR_ERR_OR_ZERO(camera_ask(cam));
	for (i = 0; i < 3; i++) {
		int val = camera_read(cam->tri, 0x20 + i);

		if (val < 0)
			return val;
		if (val != camera_types[0].id[i])
			return -ENODEV;
	}
	return camera_input_online() ? 0 : -EAGAIN;
}

const char *apple_camera_name(struct apple_camera *cam)
{
	return cam->type ? cam->type->name : "accessory";
}

int apple_camera_route(struct apple_camera *cam)
{
	const struct camera_type *type;
	int status, ret, i, afe, reset;

	if (camera_read(cam->tri, TRI_REVISION) != 0x89 ||
	    camera_read(cam->tri, TRI_DX) != 0 || camera_read(cam->tri, TRI_ACC) != 0 ||
	    camera_read(cam->tri, 0x04) != 0 || camera_read(cam->tri, 0x07) != 0 ||
	    gpiod_get_direction(cam->afe) || gpiod_get_direction(cam->reset))
		return -EBUSY;

	status = camera_read(cam->tri, TRI_STATUS);
	for (i = 0; i < ARRAY_SIZE(camera_pins); i++)
		if (status == camera_pins[i].status)
			break;
	if (i == ARRAY_SIZE(camera_pins))
		return -ENODEV;
	cam->pins = &camera_pins[i];
	if (!camera_supply_ok(cam))
		return -EBUSY;
	if (camera_read(cam->tri, TRI_FAULT) != 0 || camera_read(cam->tri, TRI_CTRL) != 0)
		return -EBUSY;
	type = camera_ask(cam);
	if (IS_ERR(type))
		return PTR_ERR(type);
	if (type->ldo_only && camera_powered(cam))
		return -ENODEV;
	cam->type = type;
	if (!camera_present(cam))
		return -ENODEV;
	ret = camera_interface(cam);
	if (!ret)
		ret = camera_state(cam, false);
	if (!ret)
		ret = camera_identify(cam);
	if (ret || !camera_present(cam))
		return ret ?: -ENODEV;

	/* Firmware can leave the enable lines low on a fresh boot. */
	afe = gpiod_get_value_cansleep(cam->afe);
	reset = gpiod_get_value(cam->reset);
	if (afe < 0 || reset < 0)
		return -EIO;
	cam->afe_idle = afe;
	cam->reset_idle = reset;
	cam->routed = true;
	if (reset) {
		ret = gpiod_set_value(cam->reset, 0);
		if (ret)
			return ret;
		msleep(60);
	}
	if (gpiod_get_value(cam->reset) != 0 || !camera_fan_idle(cam))
		return -EBUSY;
	ret = gpiod_set_value_cansleep(cam->afe, 0);
	if (ret || gpiod_get_value_cansleep(cam->afe) != 0 || !camera_present(cam))
		return -EIO;
	cam->dx_touched = true;
	ret = camera_write(cam->tri, TRI_DX, cam->pins->first);
	if (ret || !camera_present(cam))
		return -EIO;
	return camera_write(cam->tri, TRI_DX, cam->pins->dx);
}

bool apple_camera_valid(struct apple_camera *cam)
{
	return camera_route_ok(cam, cam->pins->acc) &&
	       camera_read(cam->fan, FAN_MODE) == (cam->type->ldo_only ? FAN_LDO : FAN_BYPASS) &&
	       camera_read(cam->fan, FAN_LDO_VOLTAGE) == FAN_LDO_3300 &&
	       camera_supply_ok(cam);
}

/* The cutoff is a watchdog: the role switch renews it while checks pass. */
void apple_camera_keepalive(struct apple_camera *cam)
{
	if (!READ_ONCE(cam->expired))
		mod_timer(&cam->cutoff, jiffies + msecs_to_jiffies(CAMERA_WATCHDOG_MS));
}

int apple_camera_start(struct apple_camera *cam)
{
	int ret, val;

	if (!camera_supply_ok(cam) || !camera_route_ok(cam, 0) || !camera_fan_idle(cam))
		return -EBUSY;
	ret = camera_identify(cam);
	if (ret || !camera_route_ok(cam, 0))
		return ret ?: -ENODEV;

	/* Backstop even if the controller probe or an I2C transaction stalls. */
	mod_timer(&cam->cutoff, jiffies + msecs_to_jiffies(CAMERA_START_MS));
	cam->acc = true;
	ret = camera_write(cam->tri, TRI_ACC, cam->pins->acc);
	if (ret || !camera_route_ok(cam, cam->pins->acc))
		return ret ?: -EIO;

	cam->prepared = true;
	ret = i2c_smbus_write_byte_data(cam->fan, FAN_PREPARE, 3);
	if (ret)
		return ret;
	val = camera_read(cam->fan, FAN_PREPARE);
	if ((val != 1 && val != 3) || camera_read(cam->fan, FAN_MODE) != FAN_OFF ||
	    !camera_route_ok(cam, cam->pins->acc))
		return -EIO;

	/* Reassert the verified startup LDO code. Never program the buck. */
	ret = camera_write(cam->fan, FAN_LDO_VOLTAGE, FAN_LDO_3300);
	if (ret || !camera_route_ok(cam, cam->pins->acc))
		return ret ?: -EIO;
	ret = camera_write(cam->fan, FAN_MODE, FAN_LDO);
	if (ret || camera_read(cam->fan, FAN_LDO_VOLTAGE) != FAN_LDO_3300 ||
	    !camera_route_ok(cam, cam->pins->acc))
		return ret ?: -EIO;
	if (!cam->type->ldo_only) {
		ret = camera_write(cam->fan, FAN_MODE, FAN_BYPASS);
		if (ret)
			return ret;
	}
	msleep(135);
	if (!apple_camera_valid(cam))
		return -ENODEV;

	ret = camera_interface(cam);
	if (!ret)
		ret = camera_state(cam, false);
	if (ret)
		return ret;
	cam->requested = true;
	ret = camera_request(cam, true);
	if (ret)
		return ret;
	msleep(125);
	return apple_camera_valid(cam) ? 0 : -ENODEV;
}

static int camera_off(struct i2c_client *client, u8 reg)
{
	int i;

	for (i = 0; i < 3; i++)
		if (camera_read(client, reg) == 0 || !camera_write(client, reg, 0))
			return 0;
	return -EIO;
}

int apple_camera_stop(struct apple_camera *cam)
{
	int ret = 0, err = 0;

	if (cam->requested && camera_present(cam)) {
		ret = camera_state(cam, true);
		if (camera_request(cam, false))
			ret = -EIO;
	}
	cam->requested = false;

	/* A lost IDBus ACK must never prevent local power removal. */
	if (cam->prepared)
		err = camera_off(cam->fan, FAN_MODE);
	if (cam->acc && camera_off(cam->tri, TRI_ACC))
		err = -EIO;
	timer_delete_sync(&cam->cutoff);
	if (err || READ_ONCE(cam->expired)) {
		gpiod_set_value(cam->reset, 1);
		dev_err(cam->dev, "accessory cutoff, leaving FAN53740 in reset\n");
		return -EIO;
	}
	cam->acc = false;
	if (!cam->prepared)
		return ret;

	/* PREPARE can stay set after OFF. Reset only after both OFF reads. */
	cam->prepared = false;
	if (!camera_fan_idle(cam)) {
		if (gpiod_set_value(cam->reset, 1))
			return -EIO;
		msleep(60);
		if (gpiod_get_value(cam->reset) != 1 || gpiod_set_value(cam->reset, 0))
			return -EIO;
		msleep(60);
		if (gpiod_get_value(cam->reset) != 0 || !camera_fan_idle(cam)) {
			gpiod_set_value(cam->reset, 1);
			return -EIO;
		}
	}
	return ret;
}

int apple_camera_disconnect(struct apple_camera *cam)
{
	int ret;

	if (!cam->routed)
		return 0;

	ret = cam->dx_touched ? camera_off(cam->tri, TRI_DX) : 0;
	if (gpiod_set_value_cansleep(cam->afe, cam->afe_idle) ||
	    gpiod_get_value_cansleep(cam->afe) != cam->afe_idle)
		ret = -EIO;
	if (cam->reset_idle && gpiod_set_value(cam->reset, 1))
		ret = -EIO;
	if (!ret) {
		cam->routed = false;
		cam->dx_touched = false;
	}
	return ret;
}

struct apple_camera *apple_camera_get(struct device *dev)
{
	struct apple_camera *cam;

	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return ERR_PTR(-ENOMEM);
	cam->dev = dev;
	cam->tri = camera_client(dev, "apple,tristar", "apple,tristar-cbtl1612");
	if (IS_ERR(cam->tri))
		return ERR_CAST(cam->tri);
	cam->fan = camera_client(dev, "apple,accessory-power", "fcs,fan53740");
	if (IS_ERR(cam->fan))
		return ERR_CAST(cam->fan);
	cam->afe = devm_gpiod_get(dev, "eis-afe", GPIOD_ASIS);
	if (IS_ERR(cam->afe))
		return ERR_CAST(cam->afe);
	cam->reset = devm_gpiod_get(dev, "acc-reset", GPIOD_ASIS);
	if (IS_ERR(cam->reset))
		return ERR_CAST(cam->reset);
	if (gpiod_cansleep(cam->reset))
		return ERR_PTR(-EOPNOTSUPP);
	timer_setup(&cam->cutoff, camera_cutoff, 0);
	return cam;
}
