// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple T7000 (A8), S8000 (A9) and T8010 (A10) Lightning port USB role switch.
 *
 * The A8, A9 and A10 USB complex has a device-only DWC2 and a separate EHCI +
 * OHCI host pair, all behind one AUSB PHY. iOS drives all three with one
 * driver, AppleS5L8960XUSBArbitrator; USB_CTL is the second register range
 * of the ADT's otgphyctrl node. For a USB device on the port, iOS
 * keeps the device controller and publishes EHCI and OHCI next to it. The
 * USB_CTL register bank moves the PHY to the host pair with bit 0; bit 1 is
 * set while the PHY is powered for the host pair.
 *
 * Device mode is the default. The Lightning accessory policy of the Tristar
 * charger sets the host role while the camera adapter is attached (see
 * <linux/usb/apple-s8000-role.h>). Host entry also powers the accessory
 * through the PMIC's accessory LDO (LDO5) and its switch, after routing the
 * Tristar ACC pin to the power rail, as iOS does.
 *
 * The A10X (T8011) has only an xHCI, whose PHYs program USB_CTL themselves.
 * There the data lanes are routed only when the accessory asks for a host
 * (apple_s8000_usb_role_connect_usb()): the USB 3 camera adapter talks over
 * the ID bus first.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/usb/apple-s8000-role.h>
#include <linux/usb/gadget.h>
#include <linux/usb/role.h>

#include "apple-s8000-tristar-route.h"

/* USB_CTL */
#define USB_CTL_HOST			0x00
#define USB_CTL_HOST_EN			BIT(0)
/* Set while the PHY is powered for the host pair. */
#define USB_CTL_PHY_ON			BIT(1)

/*
 * USB complex DMA remap words, owned and programmed at probe by the parent
 * usb-complex driver.
 */
#define REMAP_EHCI0			0x3c
#define REMAP_OHCI0			0x5c
#define REMAP_EN			BIT(8)
#define REMAP_UPPER			GENMASK(3, 0)
/* DRAM is at 0x8_0000_0000; the bus dma-ranges hand out 32-bit addresses. */
#define REMAP_TO_DRAM			(REMAP_EN | FIELD_PREP(REMAP_UPPER, 0x8))

/*
 * Where the PMIC keeps the accessory LDO (LDO5) and its switch. The ADT's
 * dock node names both for every board: function-acc_pwr is pmuL(5), LDO
 * index 5, and function-acc_sw_en pmuL(0x80000005), the same LDO's switch.
 * Each PMIC's iOS driver (_setLDO) turns the index into registers.
 */
struct apple_usb_role_pmic {
	u16 ldo5;
	/* The enable bit in the LDO5 register */
	u8 ldo5_en;
	u16 ldo5_switch;
	/* The switch's bit; 0 if iOS writes the whole register, 1 or 0. */
	u8 ldo5_switch_mask;
	/* Keeps the rail up while the system sleeps; 0 if not used. */
	u8 ldo5_sleep;
};

/* D2400 (iPad Pro 2), from AppleD2400PMU::_setLDO. iBoot sets the rail to 3.3 V. */
static const struct apple_usb_role_pmic apple_usb_role_d2400 = {
	.ldo5 = 0x030e,
	.ldo5_en = BIT(0),
	.ldo5_switch = 0x2503,
};

/* D2365 (iPad 5, iPad 6) */
static const struct apple_usb_role_pmic apple_usb_role_d2365 = {
	.ldo5 = 0x0310,
	.ldo5_en = BIT(0),
	.ldo5_switch = 0x2603,
	.ldo5_sleep = GENMASK(3, 1),
};

/*
 * D2333 (iPhone 7): one register below the D2365 for both. 0x0310 is
 * another LDO here, left on by iBoot. The rail's voltage, 0x2600 = 0xb4
 * (3.3 V), is set by iBoot.
 */
static const struct apple_usb_role_pmic apple_usb_role_d2333 = {
	.ldo5 = 0x030f,
	.ldo5_en = BIT(0),
	.ldo5_switch = 0x2602,
};

/*
 * D2255 (iPhone 6s, 6s Plus, SE): one register below the D2333 for the LDO,
 * the D2333's switch. iOS 15.8.8 (19H422) AppleD2255PMU::_setLDO at
 * 0xfffffff0069337f4 reads 12-byte entries at 0xfffffff0059cc58e; entry 5
 * enables with register 0x030e bit 0, and its switch is the entry's voltage
 * register, 0x2600, plus the entry's offset 2, written whole with 1 or 0.
 * The same decoding gives the D2333's 0x030f and 0x2602 above.
 */
static const struct apple_usb_role_pmic apple_usb_role_d2255 = {
	.ldo5 = 0x030e,
	.ldo5_en = BIT(0),
	.ldo5_switch = 0x2602,
};

/*
 * D2186 (iPhone 6, 6 Plus): an older register map, with LDO enables
 * packed into shared registers. iOS 12.5.1 (16H22) AppleD2186PMU::_setLDO
 * at 0xfffffff007ff530c reads 12-byte entries at 0xfffffff007051ba8;
 * entry 5 enables with register 0x82 bit 6, and the switch of LDO 1 and 5
 * is the entry's bit, here bit 6, of register 0x380, read-modify-write.
 */
static const struct apple_usb_role_pmic apple_usb_role_d2186 = {
	.ldo5 = 0x0082,
	.ldo5_en = BIT(6),
	.ldo5_switch = 0x0380,
	.ldo5_switch_mask = BIT(6),
};

static const struct of_device_id apple_usb_role_pmic_match[] = {
	{ .compatible = "apple,angel-pmic", .data = &apple_usb_role_d2365 },
	{ .compatible = "apple,august-pmic", .data = &apple_usb_role_d2400 },
	{ .compatible = "apple,adelyn-pmic", .data = &apple_usb_role_d2333 },
	{ .compatible = "apple,antigua-pmic", .data = &apple_usb_role_d2255 },
	{ .compatible = "apple,adi-pmic", .data = &apple_usb_role_d2186 },
	{ }
};

/* CBTL1610 (Tristar) */
#define TRISTAR_DX_CONTROL		0x01
#define TRISTAR_ACC_CTRL		0x02
#define TRISTAR_STATUS			0x0c
#define TRISTAR_REVISION		0x0f
/*
 * The revisions whose ACC and route encoding is implemented here: 0x8a, and
 * 0x89 on the A7 and A8 boards, which uses the same registers.
 */
#define TRISTAR_CBTL1610_REVISION	0x8a
#define TRISTAR_CBTL1610_REVISION_A8	0x89
#define TRISTAR_ROUTE_SETTLE_MS		5
/* How long host entry waits for a controller whose PHY driver is still loading */
#define APPLE_USB_ROLE_BIND_MS		5000

/**
 * struct apple_usb_role_soc - how a USB complex hosts the Lightning port
 * @xhci: one xHCI, whose PHYs own USB_CTL; else an EHCI/OHCI pair behind
 *	  the switch's USB_CTL and the complex's DMA remap words
 * @route: the Tristar data route of the host-role accessory
 */
struct apple_usb_role_soc {
	bool xhci;
	bool t8020;
	const struct tristar_route_targets *route;
};

static const struct apple_usb_role_soc apple_usb_role_s8000 = {
	.route = &tristar_route_camera,
};

static const struct apple_usb_role_soc apple_usb_role_t8011 = {
	.xhci = true,
	.route = &tristar_route_usb_only,
};

static const struct apple_usb_role_soc apple_usb_role_t8020 = {
	.t8020 = true,
	.route = &tristar_route_camera,
};

#define USB_CTL_MODE_MASK_T8020	GENMASK(2, 0)
#define USB_CTL_DEV_EN_T8020	BIT(0)
#define USB_CTL_HOST_EN_T8020	BIT(1)

/*
 * The port has one switch. The accessory API checks a switch handed to it
 * against this instance, under the lock, so that an unbound switch is never
 * dereferenced.
 */
static DEFINE_MUTEX(apple_usb_role_instance_lock);
static struct apple_usb_role *apple_usb_role_instance;

struct apple_usb_role {
	struct device *dev;
	const struct apple_usb_role_soc *soc;
	void __iomem *usb_ctl;
	/* Shared, not claimed: the usb-complex driver owns the remap words. */
	void __iomem *remap;

	struct phy *phy;
	struct platform_device *udc;
	struct device_node *ehci_np;
	struct device_node *ohci_np;
	struct device_node *xhci_np;
	struct gpio_desc *hs_enable;
	struct regmap *pmic;
	const struct apple_usb_role_pmic *pmic_regs;
	struct i2c_client *tristar;

	struct usb_role_switch *sw;

	/* Serializes role changes, accessory power and the state below. */
	struct mutex lock;
	enum usb_role role;
	struct device *gadget;
	struct platform_device *ehci;
	struct platform_device *ohci;
	struct platform_device *xhci;
	bool usb_connected;
	bool phy_held;
	bool ctl_host;
	bool ctl_phy_on;
	/* LDO5 and its switch were (perhaps partly) turned on. */
	bool acc_power;
	bool sleep_power_on;
	/* Accessory power was applied before the policy's ID-bus reads. */
	bool accessory_power_prepared;
	/* Tristar 0x01/0x02 were changed for the adapter; the saved bytes restore them. */
	bool acc_applied;
	u8 acc_saved;
	u8 dx_saved;
	bool dying;
	bool monitor_fault;
};

static void apple_usb_role_iounmap(void *addr)
{
	iounmap(addr);
}

/* Map a register range without claiming it: another driver claims it. */
static void __iomem *apple_usb_role_view(struct apple_usb_role *ur,
					 struct device_node *np, int index)
{
	void __iomem *base = of_iomap(np, index);

	if (!base || devm_add_action_or_reset(ur->dev, apple_usb_role_iounmap,
					      (void __force *)base))
		return NULL;
	return base;
}

/* -------------------------------------------------------------------- */
/* Accessory power */

static int apple_usb_role_tristar_read(struct apple_usb_role *ur, u8 reg)
{
	struct i2c_client *client = ur->tristar;
	union i2c_smbus_data data;
	int ret;

	/* Register selector and STOP, then a separate read. */
	i2c_lock_bus(client->adapter, I2C_LOCK_SEGMENT);
	ret = __i2c_smbus_xfer(client->adapter, client->addr, client->flags,
			       I2C_SMBUS_WRITE, reg, I2C_SMBUS_BYTE, NULL);
	if (!ret)
		ret = __i2c_smbus_xfer(client->adapter, client->addr, client->flags,
				       I2C_SMBUS_READ, 0, I2C_SMBUS_BYTE, &data);
	i2c_unlock_bus(client->adapter, I2C_LOCK_SEGMENT);
	return ret ?: data.byte;
}

static int apple_usb_role_tristar_write(struct apple_usb_role *ur, u8 reg, u8 val)
{
	int ret;

	ret = i2c_smbus_write_byte_data(ur->tristar, reg, val);
	if (ret)
		return ret;
	msleep(TRISTAR_ROUTE_SETTLE_MS);
	ret = apple_usb_role_tristar_read(ur, reg);
	if (ret < 0)
		return ret;
	return ret == val ? 0 : -EIO;
}

static int apple_usb_role_ldo5(struct apple_usb_role *ur, bool on)
{
	u8 en = ur->pmic_regs->ldo5_en;

	return regmap_update_bits(ur->pmic, ur->pmic_regs->ldo5, en,
				  on ? en : 0);
}

static int apple_usb_role_ldo5_switch(struct apple_usb_role *ur, bool on)
{
	u8 mask = ur->pmic_regs->ldo5_switch_mask;

	if (mask)
		return regmap_update_bits(ur->pmic, ur->pmic_regs->ldo5_switch,
					  mask, on ? mask : 0);
	/* iOS writes the whole register: 1 or 0. */
	return regmap_write(ur->pmic, ur->pmic_regs->ldo5_switch, on);
}

static int apple_usb_role_ldo5_sleep(struct apple_usb_role *ur, bool on)
{
	u8 mask = ur->pmic_regs->ldo5_sleep;

	if (!mask)
		return 0;
	return regmap_update_bits(ur->pmic, ur->pmic_regs->ldo5, mask,
				  on ? mask : 0);
}

/*
 * iOS applies the ACC and route configuration when the accessory attaches
 * and again before it enables accessory power, so that the ACC pin carries
 * the power rail (apwr) before LDO5 comes on. The values and the dxctrl
 * write order are in apple-s8000-tristar-route.h.
 */
static int apple_usb_role_acc_config(struct apple_usb_role *ur)
{
	struct tristar_route_plan plan;
	int ret, status;

	if (ur->acc_applied)
		return 0;
	if (!ur->tristar)
		return -ENODEV;
	ret = apple_usb_role_tristar_read(ur, TRISTAR_REVISION);
	if (ret < 0)
		return ret;
	if (ret != TRISTAR_CBTL1610_REVISION &&
	    ret != TRISTAR_CBTL1610_REVISION_A8)
		return -ENODEV;
	status = apple_usb_role_tristar_read(ur, TRISTAR_STATUS);
	if (status < 0)
		return status;
	ret = apple_usb_role_tristar_read(ur, TRISTAR_DX_CONTROL);
	if (ret < 0)
		return ret;
	ur->dx_saved = ret;
	ret = apple_usb_role_tristar_read(ur, TRISTAR_ACC_CTRL);
	if (ret < 0)
		return ret;
	ur->acc_saved = ret;
	if (!tristar_route_plan_for(status, ur->dx_saved, ur->soc->route, &plan)) {
		dev_warn(ur->dev, "Tristar reports no plug (status %#04x)\n", status);
		return -ENOLINK;
	}
	/* From the first write on, teardown restores both registers. */
	ur->acc_applied = true;
	ret = 0;
	/* On the xHCI ports the data lanes wait for the accessory's request. */
	if (plan.dx_write && !ur->soc->xhci) {
		if (plan.dx_two_steps)
			ret = apple_usb_role_tristar_write(ur, TRISTAR_DX_CONTROL, plan.dx_first);
		if (!ret)
			ret = apple_usb_role_tristar_write(ur, TRISTAR_DX_CONTROL, plan.dx_target);
		if (ret)
			return ret;
	}
	if (ur->acc_saved != plan.acc)
		ret = apple_usb_role_tristar_write(ur, TRISTAR_ACC_CTRL, plan.acc);
	dev_dbg(ur->dev, "orientation %u: dxctrl %#04x -> %#04x, ACC_CTRL %#04x -> %#04x (%d)\n",
		plan.orientation, ur->dx_saved, plan.dx_target, ur->acc_saved,
		plan.acc, ret);
	return ret;
}

static void apple_usb_role_acc_restore_reg(struct apple_usb_role *ur, u8 reg, u8 saved)
{
	int ret = apple_usb_role_tristar_read(ur, reg);

	if (ret == saved)
		return;
	if (ret >= 0)
		ret = apple_usb_role_tristar_write(ur, reg, saved);
	if (ret < 0)
		dev_err(ur->dev, "Tristar register %#04x restore: %d\n", reg, ret);
}

static void apple_usb_role_acc_restore(struct apple_usb_role *ur)
{
	if (!ur->acc_applied)
		return;
	ur->acc_applied = false;
	/* ACC_CTRL, then dxctrl */
	apple_usb_role_acc_restore_reg(ur, TRISTAR_ACC_CTRL, ur->acc_saved);
	apple_usb_role_acc_restore_reg(ur, TRISTAR_DX_CONTROL, ur->dx_saved);
}

static void apple_usb_role_acc_power_off(struct apple_usb_role *ur)
{
	int ret;

	if (ur->acc_power) {
		if (ur->sleep_power_on) {
			ret = apple_usb_role_ldo5_sleep(ur, false);
			if (ret)
				dev_err(ur->dev, "LDO5 sleep power off: %d\n", ret);
			ur->sleep_power_on = false;
		}
		ret = apple_usb_role_ldo5_switch(ur, false);
		if (ret)
			dev_err(ur->dev, "LDO5 switch off: %d\n", ret);
		ret = apple_usb_role_ldo5(ur, false);
		if (ret)
			dev_err(ur->dev, "LDO5 off: %d\n", ret);
		ur->acc_power = false;
	}
	apple_usb_role_acc_restore(ur);
}

/*
 * The power iOS gives the camera adapter: ACC pin routing first, then the
 * rail, its switch and its sleep enable, before the hub enumerates. Without
 * a PMIC there is nothing to switch.
 */
static int apple_usb_role_acc_power_on(struct apple_usb_role *ur)
{
	int ret;

	if (!ur->pmic)
		return 0;
	ret = apple_usb_role_acc_config(ur);
	if (ret) {
		dev_err(ur->dev, "Tristar ACC configuration: %d\n", ret);
		return ret;
	}
	ur->acc_power = true;
	ret = apple_usb_role_ldo5(ur, true);
	if (!ret)
		ret = apple_usb_role_ldo5_switch(ur, true);
	if (!ret) {
		ret = apple_usb_role_ldo5_sleep(ur, true);
		if (!ret)
			ur->sleep_power_on = true;
	}
	if (ret)
		dev_err(ur->dev, "accessory power (LDO5): %d\n", ret);
	return ret;
}

/* As iOS does on the adapter's request. Teardown restores the saved dxctrl. */
static int apple_usb_role_route_usb(struct apple_usb_role *ur)
{
	struct tristar_route_plan plan;
	int ret, status, dx;

	if (ur->usb_connected)
		return 0;
	ret = apple_usb_role_acc_config(ur);
	if (ret)
		return ret;
	status = apple_usb_role_tristar_read(ur, TRISTAR_STATUS);
	if (status < 0)
		return status;
	dx = apple_usb_role_tristar_read(ur, TRISTAR_DX_CONTROL);
	if (dx < 0)
		return dx;
	if (!tristar_route_plan_for(status, dx, ur->soc->route, &plan))
		return -ENOLINK;
	if (ur->hs_enable) {
		gpiod_set_value_cansleep(ur->hs_enable, 1);
		usleep_range(1000, 1500);
		gpiod_set_value_cansleep(ur->hs_enable, 0);
	}
	ret = 0;
	if (plan.dx_write) {
		if (plan.dx_two_steps)
			ret = apple_usb_role_tristar_write(ur, TRISTAR_DX_CONTROL, plan.dx_first);
		if (!ret)
			ret = apple_usb_role_tristar_write(ur, TRISTAR_DX_CONTROL, plan.dx_target);
	}
	if (!ret)
		ur->usb_connected = true;
	dev_dbg(ur->dev, "USB route, orientation %u: dxctrl %#04x -> %#04x (%d)\n",
		plan.orientation, dx, plan.dx_target, ret);
	return ret;
}

/* -------------------------------------------------------------------- */
/* Role changes */

static int apple_usb_role_is_gadget(struct device *dev, const void *data)
{
	return dev->bus && !strcmp(dev->bus->name, "gadget");
}

/*
 * iOS leaves the device controller published while its host controllers
 * are active. Keep the gadget driver bound and drop only its pull-up.
 */
static int apple_usb_role_release_gadget(struct apple_usb_role *ur)
{
	struct device *gadget;
	int ret;

	gadget = device_find_child(&ur->udc->dev, NULL, apple_usb_role_is_gadget);
	if (!gadget)
		return 0;
	if (!gadget->driver) {
		/* Nothing to give back later either. */
		put_device(gadget);
		return 0;
	}
	ret = usb_gadget_disconnect(dev_to_usb_gadget(gadget));
	if (ret) {
		dev_err(ur->dev, "gadget soft disconnect: %d\n", ret);
		put_device(gadget);
		return ret;
	}
	ur->gadget = gadget;
	return 0;
}

static void apple_usb_role_restore_gadget(struct apple_usb_role *ur)
{
	int ret;

	if (!ur->gadget)
		return;
	ret = usb_gadget_connect(dev_to_usb_gadget(ur->gadget));
	if (ret)
		dev_err(ur->dev, "gadget soft reconnect: %d\n", ret);
	put_device(ur->gadget);
	ur->gadget = NULL;
}

/* Only repairs a value lost since the usb-complex driver's probe. */
static void apple_usb_role_remap(struct apple_usb_role *ur, unsigned int offset)
{
	if (readl(ur->remap + offset) != REMAP_TO_DRAM)
		writel(REMAP_TO_DRAM, ur->remap + offset);
}

static struct platform_device *apple_usb_role_add_hc(struct apple_usb_role *ur,
						     struct device_node *np)
{
	struct platform_device *pdev = of_platform_device_create(np, NULL, ur->dev);
	unsigned long end = jiffies + msecs_to_jiffies(APPLE_USB_ROLE_BIND_MS);

	if (!pdev) {
		dev_err(ur->dev, "%pOFn: could not create the controller\n", np);
		return NULL;
	}
	/* ehci/ohci-platform prefer asynchronous probing. */
	wait_for_device_probe();
	/*
	 * A PHY built as a module may still be loading, e.g. with the adapter
	 * attached at boot; the controller's probe defers until it binds.
	 */
	while (!pdev->dev.driver && time_before(jiffies, end)) {
		msleep(100);
		wait_for_device_probe();
	}
	if (!pdev->dev.driver) {
		dev_err(ur->dev, "%s: no driver bound\n", dev_name(&pdev->dev));
		of_platform_device_destroy(&pdev->dev, NULL);
		return NULL;
	}
	return pdev;
}

static int apple_usb_role_add_hcs(struct apple_usb_role *ur)
{
	/* EHCI before its OHCI companion, as for any companion pair. */
	ur->ehci = apple_usb_role_add_hc(ur, ur->ehci_np);
	if (!ur->ehci)
		return -ENODEV;
	ur->ohci = apple_usb_role_add_hc(ur, ur->ohci_np);
	if (!ur->ohci)
		dev_warn(ur->dev, "no OHCI: low/full-speed devices will not work\n");
	return 0;
}

static void apple_usb_role_ctl_clear(struct apple_usb_role *ur)
{
	if (!ur->usb_ctl)
		return;
	if (ur->soc->t8020) {
		u32 val = readl(ur->usb_ctl + USB_CTL_HOST);

		val = (val & ~USB_CTL_MODE_MASK_T8020) | USB_CTL_DEV_EN_T8020;
		writel(val, ur->usb_ctl + USB_CTL_HOST);
		ur->ctl_host = false;
		ur->ctl_phy_on = false;
		return;
	}
	/* As iOS leaves host mode: host select first, then bit 1. */
	if (ur->ctl_host) {
		writel(readl(ur->usb_ctl + USB_CTL_HOST) & ~USB_CTL_HOST_EN,
		       ur->usb_ctl + USB_CTL_HOST);
		ur->ctl_host = false;
	}
	if (ur->ctl_phy_on) {
		writel(readl(ur->usb_ctl + USB_CTL_HOST) & ~USB_CTL_PHY_ON,
		       ur->usb_ctl + USB_CTL_HOST);
		ur->ctl_phy_on = false;
	}
}

/* Undo whatever enter_host() got to, in reverse order. Idempotent. */
static void apple_usb_role_host_off(struct apple_usb_role *ur)
{
	int ret;

	if (ur->xhci) {
		of_platform_device_destroy(&ur->xhci->dev, NULL);
		ur->xhci = NULL;
	}
	ur->usb_connected = false;
	if (ur->ohci) {
		of_platform_device_destroy(&ur->ohci->dev, NULL);
		ur->ohci = NULL;
	}
	if (ur->ehci) {
		of_platform_device_destroy(&ur->ehci->dev, NULL);
		ur->ehci = NULL;
	}
	apple_usb_role_ctl_clear(ur);
	if (ur->phy_held) {
		ret = phy_set_mode(ur->phy, PHY_MODE_USB_DEVICE);
		if (ret)
			dev_err(ur->dev, "PHY device mode: %d\n", ret);
		phy_power_off(ur->phy);
		phy_exit(ur->phy);
		ur->phy_held = false;
	}
	apple_usb_role_acc_power_off(ur);
	ur->accessory_power_prepared = false;
}

/* The ID-bus exchange works only with the xHCI already running. */
static int apple_usb_role_enter_host_xhci(struct apple_usb_role *ur)
{
	int ret;

	ret = apple_usb_role_release_gadget(ur);
	if (ret)
		goto fail;
	ur->xhci = apple_usb_role_add_hc(ur, ur->xhci_np);
	if (!ur->xhci) {
		ret = -ENODEV;
		goto fail;
	}
	ret = apple_usb_role_acc_power_on(ur);
	if (ret)
		goto fail;
	dev_dbg(ur->dev, "host mode (xHCI)\n");
	return 0;

fail:
	apple_usb_role_host_off(ur);
	apple_usb_role_restore_gadget(ur);
	return ret;
}

static int apple_usb_role_enter_host(struct apple_usb_role *ur)
{
	u32 ctl;
	int ret;

	if (ur->soc->xhci)
		return apple_usb_role_enter_host_xhci(ur);

	ret = apple_usb_role_release_gadget(ur);
	if (ret)
		goto fail;

	ret = apple_usb_role_acc_power_on(ur);
	if (ret)
		goto fail;

	if (!ur->soc->t8020) {
		apple_usb_role_remap(ur, REMAP_EHCI0);
		apple_usb_role_remap(ur, REMAP_OHCI0);
	}

	ret = phy_init(ur->phy);
	if (ret)
		goto fail;
	ret = phy_power_on(ur->phy);
	if (ret) {
		phy_exit(ur->phy);
		goto fail;
	}
	ur->phy_held = true;

	/*
	 * iOS creates EHCI and OHCI before it selects host mode, so their
	 * power domains are on when USB_CTL bit 1 is written: with the domains
	 * still off the hardware discards the bit.
	 */
	ret = apple_usb_role_add_hcs(ur);
	if (ret)
		goto fail;
	if (ur->soc->t8020) {
		ctl = readl(ur->usb_ctl + USB_CTL_HOST);
		ctl = (ctl & ~USB_CTL_MODE_MASK_T8020) | USB_CTL_HOST_EN_T8020;
		writel(ctl, ur->usb_ctl + USB_CTL_HOST);
		ur->ctl_host = true;
		ur->ctl_phy_on = true;
	} else {
		ctl = readl(ur->usb_ctl + USB_CTL_HOST);
		if (!(ctl & USB_CTL_PHY_ON)) {
			writel(ctl | USB_CTL_PHY_ON, ur->usb_ctl + USB_CTL_HOST);
			ur->ctl_phy_on = true;
		}

		/* Host select, then the PHY's host tunables and reset. */
		ctl = readl(ur->usb_ctl + USB_CTL_HOST);
		writel(ctl | USB_CTL_PHY_ON | USB_CTL_HOST_EN, ur->usb_ctl + USB_CTL_HOST);
		ur->ctl_host = true;
	}
	ret = phy_set_mode(ur->phy, PHY_MODE_USB_HOST);
	if (ret)
		goto fail;

	/* If something dropped bit 1 on the way, assert it once more. */
	ctl = readl(ur->usb_ctl + USB_CTL_HOST);
	if (!(ctl & USB_CTL_PHY_ON))
		writel(ctl | USB_CTL_PHY_ON, ur->usb_ctl + USB_CTL_HOST);

	dev_dbg(ur->dev, "host mode\n");
	return 0;

fail:
	apple_usb_role_host_off(ur);
	apple_usb_role_restore_gadget(ur);
	return ret;
}

static void apple_usb_role_enter_device(struct apple_usb_role *ur)
{
	apple_usb_role_host_off(ur);
	apple_usb_role_restore_gadget(ur);
	dev_dbg(ur->dev, "device mode\n");
}

static int apple_usb_role_set(struct usb_role_switch *sw, enum usb_role role)
{
	struct apple_usb_role *ur = usb_role_switch_get_drvdata(sw);
	int ret = 0;

	/* There is no idle state: the gadget is the resting role. */
	if (role == USB_ROLE_NONE)
		role = USB_ROLE_DEVICE;

	mutex_lock(&ur->lock);
	if (ur->dying) {
		ret = -ESHUTDOWN;
	} else if (role == USB_ROLE_HOST && ur->monitor_fault) {
		ret = -EUCLEAN;
	} else if (role == USB_ROLE_HOST && ur->role != USB_ROLE_HOST) {
		ret = apple_usb_role_enter_host(ur);
		if (!ret) {
			WRITE_ONCE(ur->role, USB_ROLE_HOST);
			ur->accessory_power_prepared = false;
		}
	} else if (role == USB_ROLE_DEVICE && ur->role != USB_ROLE_DEVICE) {
		apple_usb_role_enter_device(ur);
		WRITE_ONCE(ur->role, USB_ROLE_DEVICE);
	}
	mutex_unlock(&ur->lock);
	return ret;
}

static enum usb_role apple_usb_role_get(struct usb_role_switch *sw)
{
	struct apple_usb_role *ur = usb_role_switch_get_drvdata(sw);

	return READ_ONCE(ur->role);
}

/* Caller holds apple_usb_role_instance_lock, which keeps the instance alive. */
static struct apple_usb_role *apple_usb_role_from_switch(struct usb_role_switch *sw)
{
	struct apple_usb_role *ur;

	lockdep_assert_held(&apple_usb_role_instance_lock);
	if (IS_ERR_OR_NULL(sw) || !apple_usb_role_instance)
		return NULL;
	ur = usb_role_switch_get_drvdata(sw);
	return ur == apple_usb_role_instance ? ur : NULL;
}

/**
 * apple_s8000_usb_role_accessory_power - apply or release accessory power
 * @sw: the Lightning role switch
 * @on: apply before ID-bus identification, or unwind after a failed sequence
 *
 * iOS powers the accessory before it reads the accessory's information or
 * changes the USB mode. This only sets up the local PMIC and Tristar state;
 * it sends nothing on the ID bus. A successful host entry takes the power
 * over, and leaving host mode turns it off.
 *
 * Return: 0, -EBUSY outside the device role, -ESHUTDOWN while the switch
 * goes away, -ENODEV if @sw is not this driver's switch, or the error of a
 * failed PMIC or Tristar access.
 */
int apple_s8000_usb_role_accessory_power(struct usb_role_switch *sw, bool on)
{
	struct apple_usb_role *ur;
	int ret = -ENODEV;

	mutex_lock(&apple_usb_role_instance_lock);
	ur = apple_usb_role_from_switch(sw);
	if (ur) {
		mutex_lock(&ur->lock);
		if (ur->dying) {
			ret = -ESHUTDOWN;
		} else if (ur->role != USB_ROLE_DEVICE) {
			ret = -EBUSY;
		} else if (on && !ur->accessory_power_prepared) {
			ret = apple_usb_role_acc_power_on(ur);
			if (ret)
				apple_usb_role_acc_power_off(ur);
			else
				ur->accessory_power_prepared = true;
		} else if (!on && ur->accessory_power_prepared) {
			apple_usb_role_acc_power_off(ur);
			ur->accessory_power_prepared = false;
			ret = 0;
		} else {
			ret = 0;
		}
		mutex_unlock(&ur->lock);
	}
	mutex_unlock(&apple_usb_role_instance_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_s8000_usb_role_accessory_power);

/**
 * apple_s8000_usb_role_connect_usb - route the USB data lanes to the host
 * @sw: the Lightning role switch, in the host role
 *
 * On the xHCI ports the host role starts without the data lanes; the
 * policy calls this when the accessory asks for a USB host. Elsewhere host
 * entry has routed them already, and this does nothing.
 *
 * Return: 0, -EBUSY outside the host role, -ENODEV if @sw is not this
 * driver's switch, or the error of a failed Tristar access.
 */
int apple_s8000_usb_role_connect_usb(struct usb_role_switch *sw)
{
	struct apple_usb_role *ur;
	int ret = -ENODEV;

	mutex_lock(&apple_usb_role_instance_lock);
	ur = apple_usb_role_from_switch(sw);
	if (ur) {
		mutex_lock(&ur->lock);
		if (ur->dying)
			ret = -ESHUTDOWN;
		else if (ur->role != USB_ROLE_HOST)
			ret = -EBUSY;
		else if (!ur->soc->xhci)
			ret = 0;
		else
			ret = apple_usb_role_route_usb(ur);
		mutex_unlock(&ur->lock);
	}
	mutex_unlock(&apple_usb_role_instance_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_s8000_usb_role_connect_usb);

/**
 * apple_s8000_usb_role_monitor - serialize a Tristar sample with role changes
 * @sw: the Lightning role switch
 * @sample: sleepable callback; must not query or change the USB role
 * @data: callback argument
 *
 * Lock order: instance, role, then the caller's locks taken in @sample. The
 * callback must restore DX_CONTROL before it returns. If it returns -EUCLEAN
 * (route left broken), host entry is refused until a later callback succeeds.
 * No role change can overlap the callback.
 *
 * Return: the callback's result, -EBUSY outside the device role, or -ENODEV
 * if @sw is not this driver's switch.
 */
int apple_s8000_usb_role_monitor(struct usb_role_switch *sw,
				 int (*sample)(void *data), void *data)
{
	struct apple_usb_role *ur;
	int ret = -ENODEV;

	mutex_lock(&apple_usb_role_instance_lock);
	ur = apple_usb_role_from_switch(sw);
	if (ur) {
		mutex_lock(&ur->lock);
		if (ur->dying || ur->role != USB_ROLE_DEVICE) {
			ret = -EBUSY;
		} else {
			ret = sample(data);
			ur->monitor_fault = ret == -EUCLEAN;
		}
		mutex_unlock(&ur->lock);
	}
	mutex_unlock(&apple_usb_role_instance_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_s8000_usb_role_monitor);

/* -------------------------------------------------------------------- */
/* Probe */

static void apple_usb_role_put_device(void *data)
{
	put_device(data);
}

static void apple_usb_role_put_node(void *data)
{
	of_node_put(data);
}

static void apple_usb_role_unregister(void *data)
{
	usb_role_switch_unregister(data);
}

static int apple_usb_role_get_pmic(struct apple_usb_role *ur)
{
	const struct of_device_id *match;
	struct device_node *np;
	struct i2c_client *client;
	int ret;

	np = of_parse_phandle(ur->dev->of_node, "apple,pmic", 0);
	if (!np)
		return 0;
	match = of_match_node(apple_usb_role_pmic_match, np);
	if (!match) {
		dev_err(ur->dev, "no accessory LDO known for %pOF\n", np);
		of_node_put(np);
		return -ENODEV;
	}
	ur->pmic_regs = match->data;
	client = of_find_i2c_device_by_node(np);
	of_node_put(np);
	if (!client)
		return -EPROBE_DEFER;
	ret = devm_add_action_or_reset(ur->dev, apple_usb_role_put_device, &client->dev);
	if (ret)
		return ret;
	ur->pmic = dev_get_regmap(&client->dev, NULL);
	if (!ur->pmic)
		return -EPROBE_DEFER;
	if (!device_link_add(ur->dev, &client->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		return -EINVAL;
	return 0;
}

static int apple_usb_role_get_tristar(struct apple_usb_role *ur)
{
	struct device_node *np;

	np = of_parse_phandle(ur->dev->of_node, "apple,tristar", 0);
	if (!np)
		return 0;
	ur->tristar = of_find_i2c_device_by_node(np);
	of_node_put(np);
	if (!ur->tristar)
		return -EPROBE_DEFER;
	return devm_add_action_or_reset(ur->dev, apple_usb_role_put_device,
					&ur->tristar->dev);
}

/* The remap words belong to the parent usb-complex, whose driver claims them. */
static int apple_usb_role_get_complex(struct apple_usb_role *ur)
{
	struct device_node *complex = of_get_parent(ur->dev->of_node);

	if (complex && of_device_is_compatible(complex, "apple,s5l8960x-usb-complex"))
		ur->remap = apple_usb_role_view(ur, complex, 0);
	of_node_put(complex);
	return ur->remap ? 0 : -ENODEV;
}

static int apple_usb_role_get_udc(struct apple_usb_role *ur)
{
	struct device_node *np;

	np = of_parse_phandle(ur->dev->of_node, "apple,usb-device", 0);
	if (!np)
		return -EINVAL;
	ur->udc = of_find_device_by_node(np);
	of_node_put(np);
	if (!ur->udc)
		return -EPROBE_DEFER;
	return devm_add_action_or_reset(ur->dev, apple_usb_role_put_device, &ur->udc->dev);
}

static int apple_usb_role_get_hcs(struct apple_usb_role *ur)
{
	struct device_node *np = ur->dev->of_node;
	int ret;

	if (ur->soc->xhci) {
		ur->xhci_np = of_get_compatible_child(np, "generic-xhci");
		if (!ur->xhci_np)
			return -ENODEV;
		return devm_add_action_or_reset(ur->dev, apple_usb_role_put_node, ur->xhci_np);
	}

	ur->ehci_np = of_get_compatible_child(np, "generic-ehci");
	if (!ur->ehci_np)
		return -ENODEV;
	ret = devm_add_action_or_reset(ur->dev, apple_usb_role_put_node, ur->ehci_np);
	if (ret)
		return ret;
	ur->ohci_np = of_get_compatible_child(np, "generic-ohci");
	if (!ur->ohci_np)
		return -ENODEV;
	return devm_add_action_or_reset(ur->dev, apple_usb_role_put_node, ur->ohci_np);
}

static void apple_usb_role_teardown(void *data)
{
	struct apple_usb_role *ur = data;

	mutex_lock(&apple_usb_role_instance_lock);
	if (apple_usb_role_instance == ur)
		apple_usb_role_instance = NULL;
	mutex_unlock(&apple_usb_role_instance_lock);

	mutex_lock(&ur->lock);
	ur->dying = true;
	if (ur->role == USB_ROLE_HOST) {
		apple_usb_role_enter_device(ur);
		WRITE_ONCE(ur->role, USB_ROLE_DEVICE);
	}
	mutex_unlock(&ur->lock);
}

static int apple_usb_role_probe(struct platform_device *pdev)
{
	struct usb_role_switch_desc desc = {};
	struct device *dev = &pdev->dev;
	struct apple_usb_role *ur;
	int ret;

	ur = devm_kzalloc(dev, sizeof(*ur), GFP_KERNEL);
	if (!ur)
		return -ENOMEM;
	ur->dev = dev;
	ur->soc = of_device_get_match_data(dev);
	ur->role = USB_ROLE_DEVICE;
	platform_set_drvdata(pdev, ur);
	ret = devm_mutex_init(dev, &ur->lock);
	if (ret)
		return ret;

	if (ur->soc->t8020) {
		/*
		 * USB_CTL sits inside the parent usb-complex simple-pm-bus
		 * register range (0x39000000..0x39000060), so map it without
		 * requesting an exclusive resource.
		 */
		void __iomem *ctl_map = of_iomap(dev->of_node, 0);

		if (!ctl_map)
			return -ENOMEM;
		ret = devm_add_action_or_reset(dev, apple_usb_role_iounmap, ctl_map);
		if (ret)
			return ret;
		ur->usb_ctl = ctl_map;

		ur->phy = devm_phy_get(dev, "usb2-phy");
		if (IS_ERR(ur->phy))
			return dev_err_probe(dev, PTR_ERR(ur->phy), "PHY\n");
	} else if (!ur->soc->xhci) {
		ur->usb_ctl = devm_platform_ioremap_resource(pdev, 0);
		if (IS_ERR(ur->usb_ctl))
			return PTR_ERR(ur->usb_ctl);
		ret = apple_usb_role_get_complex(ur);
		if (ret)
			return dev_err_probe(dev, ret, "usb-complex registers\n");

		ur->phy = devm_phy_get(dev, "usb2-phy");
		if (IS_ERR(ur->phy))
			return dev_err_probe(dev, PTR_ERR(ur->phy), "PHY\n");
	} else {
		ur->hs_enable = devm_gpiod_get_optional(dev, "apple,usb-hs-enable",
							GPIOD_OUT_LOW);
		if (IS_ERR(ur->hs_enable))
			return dev_err_probe(dev, PTR_ERR(ur->hs_enable), "usb_hs_enable\n");
	}

	ret = apple_usb_role_get_udc(ur);
	if (ret)
		return dev_err_probe(dev, ret, "device controller\n");
	ret = apple_usb_role_get_hcs(ur);
	if (ret)
		return dev_err_probe(dev, ret, "host controller nodes\n");
	ret = apple_usb_role_get_pmic(ur);
	if (ret)
		return dev_err_probe(dev, ret, "PMIC\n");
	ret = apple_usb_role_get_tristar(ur);
	if (ret)
		return dev_err_probe(dev, ret, "Tristar\n");

	/* No register access here: device mode must work as without the switch. */
	desc.fwnode = dev_fwnode(dev);
	desc.name = "lightning";
	desc.set = apple_usb_role_set;
	desc.get = apple_usb_role_get;
	desc.driver_data = ur;
	ur->sw = usb_role_switch_register(dev, &desc);
	if (IS_ERR(ur->sw))
		return dev_err_probe(dev, PTR_ERR(ur->sw), "role switch\n");
	ret = devm_add_action_or_reset(dev, apple_usb_role_unregister, ur->sw);
	if (ret)
		return ret;
	/* Runs before the switch goes away: no role change can race it. */
	ret = devm_add_action_or_reset(dev, apple_usb_role_teardown, ur);
	if (ret)
		return ret;

	mutex_lock(&apple_usb_role_instance_lock);
	apple_usb_role_instance = ur;
	mutex_unlock(&apple_usb_role_instance_lock);
	dev_info(dev, "Lightning port in device role%s\n",
		 ur->pmic ? ", accessory power available" : "");
	return 0;
}

/*
 * The accessory rail and the Tristar mux keep their state across an SoC
 * reset, and the boot loader brings the port up as a device again: put the
 * shared hardware back. The host controllers, children of this device, are
 * already shut down.
 */
static void apple_usb_role_shutdown(struct platform_device *pdev)
{
	struct apple_usb_role *ur = platform_get_drvdata(pdev);

	mutex_lock(&ur->lock);
	ur->dying = true;
	apple_usb_role_ctl_clear(ur);
	if (ur->phy_held)
		phy_set_mode(ur->phy, PHY_MODE_USB_DEVICE);
	apple_usb_role_acc_power_off(ur);
	mutex_unlock(&ur->lock);
}

static int apple_usb_role_prepare(struct device *dev)
{
	struct apple_usb_role *ur = dev_get_drvdata(dev);

	/* The role cannot change mid-suspend. */
	if (READ_ONCE(ur->role) == USB_ROLE_HOST) {
		dev_warn(dev, "host mode: return to device mode before suspending\n");
		return -EBUSY;
	}
	return 0;
}

static const struct dev_pm_ops apple_usb_role_pm_ops = {
	.prepare = pm_sleep_ptr(apple_usb_role_prepare),
};

static const struct of_device_id apple_usb_role_of_match[] = {
	{ .compatible = "apple,s8000-usb-role-switch", .data = &apple_usb_role_s8000 },
	{ .compatible = "apple,t8011-usb-role-switch", .data = &apple_usb_role_t8011 },
	{ .compatible = "apple,t8020-usb-role-switch", .data = &apple_usb_role_t8020 },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_usb_role_of_match);

static struct platform_driver apple_usb_role_driver = {
	.probe = apple_usb_role_probe,
	.shutdown = apple_usb_role_shutdown,
	.driver = {
		.name = "apple-s8000-usb-role",
		.of_match_table = apple_usb_role_of_match,
		.pm = pm_ptr(&apple_usb_role_pm_ops),
	},
};
module_platform_driver(apple_usb_role_driver);

MODULE_DESCRIPTION("Apple S8000 Lightning port USB role switch");
MODULE_LICENSE("GPL");
