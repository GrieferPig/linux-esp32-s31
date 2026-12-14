// SPDX-License-Identifier: GPL-2.0 OR BSD-2-Clause
/*
 * Apple AUSB PHY
 *
 * Copyright (C) 2025 Nick Chan
 */


#include <linux/kernel.h>
#include <linux/bitfield.h>
#include <linux/soc/apple/tunable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/errno.h>
#include <linux/platform_device.h>
#include <linux/phy/phy.h>
#include <linux/delay.h>

/* These look similar to ATC's USB2PHY_CTL and USB2PHY_SIG */
#define AUSB_CTL			0x00
#define AUSB_CTL_RESET			BIT(0)
#define AUSB_CTL_PWRDOWN		BIT(2)
#define AUSB_CTL_SIDDQ   		BIT(3)

#define AUSB_SIG			0x04
#define AUSB_SIG_VBUSDET_FORCE_EN	BIT(1)
#define AUSB_SIG_CABLE_CONNECTED	BIT(8)
#define AUSB_SIG_HOST			(7 << 12)

/* Tunable registers */
#define AUSB_CFG0			0x08
#define AUSB_CFG1			0x0c
#define AUSB_TRIM			0x1c

/* T8020 jitter errata: TRIM values iOS steps through after reset */
#define AUSB_TRIM_ERRATA_T8020		0x388
#define AUSB_TRIM_ERRATA_PULSE_T8020	0x2388

/*
 * T8027: the port's control register ("ctl"), the first register of the
 * ADT's atc-phy0. Bits 2:0 select who drives the USB2 lines.
 */
#define AUSB_PORT_CTL			0x00
#define AUSB_PORT_CTL_MODE		GENMASK(2, 0)
/* DMA enables of both directions and the address splice of bits 35:32 */
#define AUSB_PORT_REMAP			0x48
#define AUSB_PORT_REMAP_FIELDS		0x030000ff
#define AUSB_PORT_REMAP_DMA_EN		(BIT(24) | BIT(25))

struct ausb_usbphy_hw {
	void (*errata)(void __iomem *base);
	bool sig_host;
	/* The port is shared with a dwc3 through the "ctl" register. */
	bool port_ctl;
};

struct ausb_usbphy {
	struct device *dev;
	struct phy *phy;
	void __iomem *base;
	void __iomem *ctl;
	struct phy_provider *phy_provider;
	const struct ausb_usbphy_hw *hw;
	u32 cfg0_device;
	u32 cfg1_device;
	u32 cfg0_host;
	u32 cfg1_host;
	/* Serialized by the PHY core's phy->mutex. */
	bool host;
	bool powered;
};

static inline void mask32(void __iomem *reg, u32 mask, u32 set)
{
	u32 value = readl(reg);
	value &= ~mask;
	value |= set;
	writel(value, reg);
}

static inline void set32(void __iomem *reg, u32 set)
{
	mask32(reg, 0, set);
}

static inline void clear32(void __iomem *reg, u32 clear)
{
	mask32(reg, clear, 0);
}

static void ausb_phy_write_tunables(struct ausb_usbphy *aphy)
{
	if (aphy->hw && aphy->hw->sig_host)
		mask32(aphy->base + AUSB_SIG, AUSB_SIG_HOST,
		       aphy->host ? AUSB_SIG_HOST : 0);
	writel(aphy->host ? aphy->cfg0_host : aphy->cfg0_device,
	       aphy->base + AUSB_CFG0);
	writel(aphy->host ? aphy->cfg1_host : aphy->cfg1_device,
	       aphy->base + AUSB_CFG1);
}

/*
 * Role change on a running PHY, as iOS does it in both directions: mode
 * tunables, trim word 0, then a reset pulse. AUSB_SIG is left alone.
 */
static int ausb_phy_usb2_set_mode(struct phy *phy, enum phy_mode mode,
				  int submode)
{
	struct ausb_usbphy *aphy = phy_get_drvdata(phy);
	bool host;

	switch (mode) {
	case PHY_MODE_USB_HOST:
	case PHY_MODE_USB_HOST_LS:
	case PHY_MODE_USB_HOST_FS:
	case PHY_MODE_USB_HOST_HS:
	case PHY_MODE_USB_HOST_SS:
		host = true;
		break;
	case PHY_MODE_USB_DEVICE:
	case PHY_MODE_USB_DEVICE_LS:
	case PHY_MODE_USB_DEVICE_FS:
	case PHY_MODE_USB_DEVICE_HS:
	case PHY_MODE_USB_DEVICE_SS:
		host = false;
		break;
	default:
		dev_err(aphy->dev, "Unknown mode for usb2 phy: %d\n", mode);
		return -EINVAL;
	}

	/* A second host-side user must not pulse the reset again. */
	if (host == aphy->host)
		return 0;
	aphy->host = host;
	/* A powered-down PHY picks the mode up at its next power-on. */
	if (!aphy->powered)
		return 0;

	ausb_phy_write_tunables(aphy);
	writel(0, aphy->base + AUSB_TRIM);
	set32(aphy->base + AUSB_CTL, AUSB_CTL_RESET);
	usleep_range(20, 40);
	clear32(aphy->base + AUSB_CTL, AUSB_CTL_RESET);
	usleep_range(1000, 1500);
	dev_dbg(aphy->dev, "%s mode\n", host ? "host" : "device");

	return 0;
}

/*
 * AppleT8020USBPhy runs this on every power-up when the ADT's otgphyctrl
 * node has errata = 1, as it does on every A12 board: pulse bit 13 of the
 * trim register once the PHY is out of reset.
 */
static void ausb_phy_errata_t8020(void __iomem *base)
{
	writel(AUSB_TRIM_ERRATA_T8020, base + AUSB_TRIM);
	udelay(10);
	writel(AUSB_TRIM_ERRATA_PULSE_T8020, base + AUSB_TRIM);
	udelay(10);
	writel(AUSB_TRIM_ERRATA_T8020, base + AUSB_TRIM);
}

/*
 * T8027 (A12Z): the dwc2 and a dwc3 share this PHY. iBSS clears the mode
 * bits of the port control register before it runs DFU on the dwc2; with
 * bit 0 set, as on the T8020, the dwc2 sees bus resets but its replies
 * never reach the wire. The DMA enables of the remap register go on with
 * an address splice of zero: the DART behind it is what reaches DRAM.
 */
static void ausb_phy_port_to_dwc2(struct ausb_usbphy *aphy)
{
	clear32(aphy->ctl + AUSB_PORT_CTL, AUSB_PORT_CTL_MODE);
	mask32(aphy->ctl + AUSB_PORT_REMAP, AUSB_PORT_REMAP_FIELDS,
	       AUSB_PORT_REMAP_DMA_EN);
}

static int ausb_phy_usb2_power_on(struct phy *phy)
{
	struct ausb_usbphy *aphy = phy_get_drvdata(phy);

	if (aphy->ctl)
		ausb_phy_port_to_dwc2(aphy);

	/* set a sane tunable: device mode unless a host user asked first */
	ausb_phy_write_tunables(aphy);

	set32(aphy->base + AUSB_CTL, AUSB_CTL_RESET);
	udelay(20);
	clear32(aphy->base, AUSB_CTL_PWRDOWN | AUSB_CTL_SIDDQ);
	udelay(20);
	clear32(aphy->base + AUSB_CTL, AUSB_CTL_RESET);
	udelay(1500);
	if (aphy->hw && aphy->hw->errata)
		aphy->hw->errata(aphy->base);
	set32(aphy->base + AUSB_SIG, AUSB_SIG_VBUSDET_FORCE_EN);
	aphy->powered = true;

	return 0;
}

static int ausb_phy_usb2_power_off(struct phy *phy)
{
	struct ausb_usbphy *aphy = phy_get_drvdata(phy);

	set32(aphy->base + AUSB_CTL, AUSB_CTL_RESET);
	udelay(20);
	set32(aphy->base, AUSB_CTL_PWRDOWN | AUSB_CTL_SIDDQ);
	udelay(20);
	clear32(aphy->base + AUSB_CTL, AUSB_CTL_RESET);
	udelay(1500);
	clear32(aphy->base + AUSB_SIG, AUSB_SIG_VBUSDET_FORCE_EN);
	aphy->powered = false;
	/* The device controller never sets a mode: default it for the next user. */
	aphy->host = false;

	return 0;
}


static const struct phy_ops ausb_phy_usb2_ops = {
	.owner = THIS_MODULE,
	.set_mode = ausb_phy_usb2_set_mode,
	.init = ausb_phy_usb2_power_on,
	.exit = ausb_phy_usb2_power_off,
};

static int ausb_usbphy_probe(struct platform_device *pdev) {
	struct ausb_usbphy *aphy;
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct resource *res;

	aphy = devm_kzalloc(&pdev->dev, sizeof(*aphy), GFP_KERNEL);
	if (!aphy)
		return -ENOMEM;

	if (of_property_read_u32(np, "apple,cfg0-device", &aphy->cfg0_device))
		return -ENODEV;
	if (of_property_read_u32(np, "apple,cfg1-device", &aphy->cfg1_device))
		return -ENODEV;
	if (of_property_read_u32(np, "apple,cfg0-host", &aphy->cfg0_host))
		return -ENODEV;
	if (of_property_read_u32(np, "apple,cfg1-host", &aphy->cfg1_host))
		return -ENODEV;

	aphy->dev = dev;
	aphy->hw = of_device_get_match_data(dev);

	aphy->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(aphy->base))
		return PTR_ERR(aphy->base);

	if (aphy->hw && aphy->hw->port_ctl) {
		aphy->ctl = devm_platform_ioremap_resource_byname(pdev, "ctl");
		if (IS_ERR(aphy->ctl))
			return PTR_ERR(aphy->ctl);
	}

	aphy->phy = devm_phy_create(aphy->dev, NULL, &ausb_phy_usb2_ops);
	if (IS_ERR(aphy->phy))
		return PTR_ERR(aphy->phy);

	phy_set_drvdata(aphy->phy, aphy);

	aphy->phy_provider = devm_of_phy_provider_register(&pdev->dev,
		of_phy_simple_xlate);

	return PTR_ERR_OR_ZERO(aphy->phy_provider);
}

static const struct ausb_usbphy_hw ausb_usbphy_t8020 = {
	.errata = ausb_phy_errata_t8020,
};

static const struct ausb_usbphy_hw ausb_usbphy_t8027 = {
	.sig_host = true,
	.port_ctl = true,
};

static const struct of_device_id ausb_usbphy_of_match[] = {
	{ .compatible = "apple,t8020-ausb-phy", .data = &ausb_usbphy_t8020 },
	{ .compatible = "apple,t8027-ausb-phy", .data = &ausb_usbphy_t8027 },
	{ .compatible = "apple,ausb-phy" },
	{},
};

static struct platform_driver ausb_usbphy_driver = {
	.probe = ausb_usbphy_probe,
	.driver = {
		.of_match_table = ausb_usbphy_of_match,
		.name = "phy-apple-ausb",
	}

};

module_platform_driver(ausb_usbphy_driver);
