// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple A12 Lightning port. DWC2 and the EHCI/OHCI pair share one PHY.
 * Device mode is the default. Enter host mode while a known USB accessory
 * is attached, or when userspace asks for it.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/of_platform.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/usb.h>
#include <linux/usb/apple-usbcomplex.h>
#include <linux/usb/gadget.h>
#include <linux/usb/hcd.h>
#include <linux/usb/role.h>
#include <linux/workqueue.h>

#include "apple-t8020.h"

#define CAMERA_POLL_MS		65
#define PORT_WATCH_MS		1000
#define PORT_DEBOUNCE_MS	300
#define PORT_ID_TRIES		10
#define TRI_PRESENT		BIT(7)

struct t8020_role {
	struct device *dev;
	struct device *udc;
	struct phy *phy;
	struct apple_camera *cam;
	struct platform_device *ehci;
	struct platform_device *ohci;
	struct usb_role_switch *sw;
	struct delayed_work poll;
	struct delayed_work watch;
	struct notifier_block usb_nb;
	int plug;
	int id_tries;
	bool plug_done;
	/* Serializes the switch callbacks, poll work and teardown. */
	struct mutex lock;
	bool detached;
	bool powered;
	bool selected;
	bool active;
	bool blocked;
	bool failed;
};

static int t8020_is_gadget(struct device *dev, const void *data)
{
	return dev->bus && !strcmp(dev->bus->name, "gadget");
}

static bool t8020_idle(struct t8020_role *port)
{
	struct device *gadget;
	bool idle;

	gadget = device_find_child(port->udc, NULL, t8020_is_gadget);
	if (!gadget)
		return false;
	device_lock(gadget);
	idle = !gadget->driver && dev_to_usb_gadget(gadget)->state == USB_STATE_NOTATTACHED;
	device_unlock(gadget);
	put_device(gadget);
	return idle;
}

static bool t8020_bound(struct device *dev)
{
	bool bound;

	device_lock(dev);
	bound = device_is_bound(dev);
	device_unlock(dev);
	return bound;
}

/* Hold just this temporary root hub awake until controller teardown. */
static bool t8020_hub_ready(struct device *dev)
{
	struct usb_device *hub = NULL;
	struct usb_hcd *hcd;

	device_lock(dev);
	if (device_is_bound(dev)) {
		hcd = dev_get_drvdata(dev);
		if (hcd)
			hub = usb_get_dev(hcd->self.root_hub);
	}
	device_unlock(dev);
	if (!hub)
		return false;

	usb_lock_device(hub);
	/*
	 * hub_probe() allows autosuspend again, so forbidding it here does not
	 * last. This reference does, and goes away with the root hub.
	 */
	pm_runtime_get_sync(&hub->dev);
	usb_unlock_device(hub);
	usb_put_dev(hub);
	return true;
}

/*
 * An empty hub runtime suspends as soon as it is set up. On the iPhone XR
 * that resets the phone, although both root hubs stay awake. Hold the device
 * on the port active, too. The reference goes away with the device.
 */
static int t8020_usb_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	struct t8020_role *port = container_of(nb, struct t8020_role, usb_nb);
	struct usb_device *udev = data;

	/* The USB core still holds the new device active here. */
	if (action == USB_DEVICE_ADD && udev->parent && !udev->parent->parent &&
	    udev->bus->controller->parent == port->dev)
		pm_runtime_get_noresume(&udev->dev);
	return NOTIFY_OK;
}

static int t8020_add_hc(struct t8020_role *port, const char *compat,
			struct platform_device **hc)
{
	struct device_node *np __free(device_node) =
		of_get_compatible_child(port->dev->of_node, compat);
	unsigned long deadline = jiffies + msecs_to_jiffies(2000);

	if (!np)
		return -ENODEV;
	*hc = of_platform_device_create(np, NULL, port->dev);
	if (!*hc)
		return -ENODEV;

	/* Both platform HCDs may probe asynchronously. */
	do {
		if (!apple_camera_valid(port->cam))
			return -ENODEV;
		if (t8020_hub_ready(&(*hc)->dev))
			return 0;
		msleep(20);
	} while (time_before(jiffies, deadline));
	return -ETIMEDOUT;
}

static void t8020_remove_hc(struct platform_device **hc)
{
	if (*hc) {
		of_platform_device_destroy(&(*hc)->dev, NULL);
		*hc = NULL;
	}
}

/* Also unwind a partially completed request. Never switch a live HCD. */
static int t8020_restore(struct t8020_role *port)
{
	int ret, select_err = 0;

	port->active = false;
	cancel_delayed_work(&port->poll);
	ret = apple_camera_stop(port->cam);
	t8020_remove_hc(&port->ohci);
	t8020_remove_hc(&port->ehci);
	if (port->selected) {
		select_err = apple_usbcomplex_set_host(port->dev->parent, port->phy, false);
		if (!select_err)
			port->selected = false;
	}
	if (port->powered) {
		if (phy_set_mode(port->phy, PHY_MODE_USB_DEVICE))
			ret = -EIO;
		phy_power_off(port->phy);
		phy_exit(port->phy);
		port->powered = false;
	}
	if (apple_camera_disconnect(port->cam))
		ret = -EIO;
	if (port->detached && !select_err) {
		if (device_attach(port->udc) > 0)
			port->detached = false;
		else
			ret = -ENODEV;
	}
	if (ret || select_err) {
		port->failed = true;
		dev_err(port->dev, "port recovery failed (%d, client %d)\n", ret, select_err);
	}
	return ret ?: select_err;
}

static void t8020_poll(struct work_struct *work)
{
	struct t8020_role *port = container_of(to_delayed_work(work), struct t8020_role, poll);

	guard(mutex)(&port->lock);
	if (!port->active)
		return;
	if (!apple_camera_valid(port->cam)) {
		dev_info(port->dev, "ending host session\n");
		t8020_restore(port);
		return;
	}
	apple_camera_keepalive(port->cam);
	schedule_delayed_work(&port->poll, msecs_to_jiffies(CAMERA_POLL_MS));
}

static int t8020_start(struct t8020_role *port, bool automatic)
{
	int ret;

	/* A known accessory is not a computer: any gadget session is stale. */
	if (!automatic && !t8020_idle(port))
		return -EBUSY;
	ret = apple_camera_route(port->cam);
	if (ret)
		goto fail;

	/* A soft disconnect still leaves a device client on this PHY. */
	device_release_driver(port->udc);
	port->detached = true;
	msleep(100);
	if (t8020_bound(port->udc)) {
		ret = -EBUSY;
		goto fail;
	}

	ret = apple_camera_start(port->cam);
	if (ret)
		goto fail;
	ret = phy_init(port->phy);
	if (ret)
		goto fail;
	ret = phy_power_on(port->phy);
	if (ret) {
		phy_exit(port->phy);
		goto fail;
	}
	port->powered = true;
	ret = phy_set_mode(port->phy, PHY_MODE_USB_HOST);
	if (ret)
		goto fail;
	if (t8020_bound(port->udc) || !apple_camera_valid(port->cam)) {
		ret = -EBUSY;
		goto fail;
	}
	port->selected = true;
	ret = apple_usbcomplex_set_host(port->dev->parent, port->phy, true);
	if (ret)
		goto fail;

	ret = t8020_add_hc(port, "generic-ehci", &port->ehci);
	if (ret)
		goto fail;
	ret = t8020_add_hc(port, "generic-ohci", &port->ohci);
	if (ret)
		goto fail;
	port->active = true;
	apple_camera_keepalive(port->cam);
	schedule_delayed_work(&port->poll, msecs_to_jiffies(CAMERA_POLL_MS));
	return 0;

fail:
	t8020_restore(port);
	return ret;
}

/* One attempt per plug: a session that ended needs a new plug to restart. */
static void t8020_watch(struct work_struct *work)
{
	struct t8020_role *port = container_of(to_delayed_work(work), struct t8020_role, watch);
	unsigned int next = PORT_WATCH_MS;
	int status, ret;

	guard(mutex)(&port->lock);
	if (port->blocked || port->failed)
		return;
	if (port->active)
		goto out;

	status = apple_camera_status(port->cam);
	if (status < 0)
		goto out;
	if (!(status & TRI_PRESENT)) {
		port->plug = 0;
		port->id_tries = 0;
		port->plug_done = false;
		goto out;
	}
	if (port->plug_done)
		goto out;
	next = PORT_DEBOUNCE_MS;
	if (status != port->plug) {
		port->plug = status;
		goto out;
	}

	ret = apple_camera_detect(port->cam, status);
	if (ret && ret != -ENODEV && ++port->id_tries < PORT_ID_TRIES)
		goto out;
	port->plug_done = true;
	next = PORT_WATCH_MS;
	if (ret) {
		dev_info(port->dev, "plug %02x is not a known USB accessory (%d)\n", status, ret);
		goto out;
	}
	ret = t8020_start(port, true);
	dev_info(port->dev, "%s, plug %02x: host %s (%d)\n",
		 apple_camera_name(port->cam), status,
		 ret ? "failed" : "on", ret);
	if (port->failed)
		return;
out:
	queue_delayed_work(system_freezable_power_efficient_wq, &port->watch,
			   msecs_to_jiffies(next));
}

static int t8020_set(struct usb_role_switch *sw, enum usb_role role)
{
	struct t8020_role *port = usb_role_switch_get_drvdata(sw);

	guard(mutex)(&port->lock);
	if (port->blocked)
		return -EBUSY;
	if (role != USB_ROLE_HOST)
		return port->active || port->failed ? t8020_restore(port) : 0;
	if (port->failed)
		return -EIO;
	port->plug_done = true;
	return port->active ? 0 : t8020_start(port, false);
}

static enum usb_role t8020_get(struct usb_role_switch *sw)
{
	struct t8020_role *port = usb_role_switch_get_drvdata(sw);

	guard(mutex)(&port->lock);
	if (port->detached && !port->active)
		return USB_ROLE_NONE;
	return port->active ? USB_ROLE_HOST : USB_ROLE_DEVICE;
}

static void t8020_put_device(void *dev)
{
	put_device(dev);
}

static int t8020_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *node __free(device_node) =
		of_parse_phandle(dev->of_node, "apple,usb-device", 0);
	struct usb_role_switch_desc desc = {
		.name = "apple-t8020",
		.fwnode = dev_fwnode(dev),
		.allow_userspace_control = true,
		.set = t8020_set,
		.get = t8020_get,
	};
	struct platform_device *udc;
	struct t8020_role *port;
	int ret;

	if (!node || !of_device_is_compatible(node, "apple,t8020-dwc2"))
		return -EINVAL;
	port = devm_kzalloc(dev, sizeof(*port), GFP_KERNEL);
	if (!port)
		return -ENOMEM;
	ret = devm_mutex_init(dev, &port->lock);
	if (ret)
		return ret;
	port->dev = dev;
	INIT_DELAYED_WORK(&port->poll, t8020_poll);
	INIT_DELAYED_WORK(&port->watch, t8020_watch);
	port->phy = devm_phy_get(dev, "usb2-phy");
	if (IS_ERR(port->phy))
		return dev_err_probe(dev, PTR_ERR(port->phy), "USB2 PHY\n");
	udc = of_find_device_by_node(node);
	if (!udc)
		return -EPROBE_DEFER;
	port->udc = &udc->dev;
	ret = devm_add_action_or_reset(dev, t8020_put_device, port->udc);
	if (ret)
		return ret;
	port->cam = apple_camera_get(dev);
	if (IS_ERR(port->cam))
		return dev_err_probe(dev, PTR_ERR(port->cam), "camera supplies\n");
	platform_set_drvdata(pdev, port);
	desc.driver_data = port;
	port->sw = usb_role_switch_register(dev, &desc);
	if (IS_ERR(port->sw))
		return PTR_ERR(port->sw);
	port->usb_nb.notifier_call = t8020_usb_notify;
	usb_register_notify(&port->usb_nb);
	queue_delayed_work(system_freezable_power_efficient_wq, &port->watch, 0);
	return 0;
}

static void t8020_shutdown(struct platform_device *pdev)
{
	struct t8020_role *port = platform_get_drvdata(pdev);

	scoped_guard(mutex, &port->lock) {
		port->blocked = true;
		if (port->active || port->failed)
			t8020_restore(port);
	}
	cancel_delayed_work_sync(&port->poll);
	cancel_delayed_work_sync(&port->watch);
}

static void t8020_remove(struct platform_device *pdev)
{
	struct t8020_role *port = platform_get_drvdata(pdev);

	t8020_shutdown(pdev);
	usb_unregister_notify(&port->usb_nb);
	usb_role_switch_unregister(port->sw);
}

static int t8020_prepare(struct device *dev)
{
	struct t8020_role *port = dev_get_drvdata(dev);

	guard(mutex)(&port->lock);
	if (port->active || port->detached)
		return -EBUSY;
	port->blocked = true;
	return 0;
}

static void t8020_complete(struct device *dev)
{
	struct t8020_role *port = dev_get_drvdata(dev);

	guard(mutex)(&port->lock);
	port->blocked = false;
	if (!port->failed)
		mod_delayed_work(system_freezable_power_efficient_wq, &port->watch,
				 msecs_to_jiffies(PORT_WATCH_MS));
}

static const struct dev_pm_ops t8020_pm_ops = {
	.prepare = pm_sleep_ptr(t8020_prepare),
	.complete = pm_sleep_ptr(t8020_complete),
};

static const struct of_device_id t8020_role_ids[] = {
	{ .compatible = "apple,t8020-usb-role-switch" },
	{}
};
MODULE_DEVICE_TABLE(of, t8020_role_ids);

static struct platform_driver t8020_role_driver = {
	.probe = t8020_probe,
	.remove = t8020_remove,
	.shutdown = t8020_shutdown,
	.driver = {
		.name = "apple-t8020-usb-role",
		.of_match_table = t8020_role_ids,
		.pm = pm_ptr(&t8020_pm_ops),
	},
};

static int __init t8020_init(void)
{
	int ret;

	ret = i2c_add_driver(&apple_camera_i2c_driver);
	if (ret)
		return ret;
	ret = platform_driver_register(&t8020_role_driver);
	if (ret)
		i2c_del_driver(&apple_camera_i2c_driver);
	return ret;
}
module_init(t8020_init);

static void __exit t8020_exit(void)
{
	platform_driver_unregister(&t8020_role_driver);
	i2c_del_driver(&apple_camera_i2c_driver);
}
module_exit(t8020_exit);

MODULE_DESCRIPTION("Apple T8020 Lightning camera adapter role switch");
MODULE_LICENSE("GPL");
