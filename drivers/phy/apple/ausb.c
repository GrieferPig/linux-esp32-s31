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
#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/iopoll.h>
#include <linux/mutex.h>
#include <linux/unaligned.h>
#include <linux/usb/role.h>
#include <linux/workqueue.h>
#include <dt-bindings/phy/phy.h>

/* These look similar to ATC's USB2PHY_CTL and USB2PHY_SIG */
#define AUSB_CTL			0x00
#define AUSB_CTL_RESET			BIT(0)
#define AUSB_CTL_PWRDOWN		BIT(2)
#define AUSB_CTL_SIDDQ   		BIT(3)

#define AUSB_SIG			0x04
#define AUSB_SIG_VBUSDET_FORCE_EN	BIT(1)
/* AppleT8011USBPhy::enableDeviceMode(); clear for the host role */
#define AUSB_SIG_DEVICE_T8011		GENMASK(5, 4)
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
/* Bit 1 of the mode, "RUN" in the M1's USB2PHY_USBCTL: the dwc3 has the port */
#define AUSB_PORT_CTL_MODE_DRD		BIT(1)

/* AUSB_SIG bits the tested host sequence sets besides the role */
#define AUSB_SIG_HOST_OVERRIDES		(BIT(2) | BIT(3))

struct ausb_usbphy_hw {
	void (*errata)(void __iomem *base);
	bool sig_host;
	/* The port is shared with a dwc3 through the "ctl" register. */
	bool port_ctl;
	bool sig_device_bits;
};

struct ausb_usbphy {
	struct device *dev;
	struct phy *phy;
	void __iomem *base;
	void __iomem *ctl;
	struct phy_provider *phy_provider;
	const struct ausb_usbphy_hw *hw;
	/*
	 * T8027: the same port as seen by the dwc3, and its USB3 PHY, see
	 * ausb_phy_drd_init().
	 */
	struct phy *phy_drd;
	void __iomem *usb3_ctl;
	void __iomem *usb3_pipe;
	void __iomem *usb3_cfg;
	void __iomem *usb3_sram;
	resource_size_t usb3_sram_size;
	const struct firmware *usb3_sram_fw;
	bool usb3_sram_warned;
	/*
	 * Both PHYs drive the same registers: serialises their callbacks and
	 * the decisions on want_host and host_active.
	 */
	struct mutex lock;
	/* The data role asks for the dwc3, and the dwc3 has the port. */
	bool want_host;
	bool host_active;
	/* The role from the Type-C controller, applied by rebinding the dwc3 */
	struct usb_role_switch *role_sw;
	struct device *drd_dev;
	struct work_struct role_work;
	enum usb_role role;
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

	guard(mutex)(&aphy->lock);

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

	if (host && aphy->hw && aphy->hw->sig_device_bits) {
		clear32(aphy->base + AUSB_SIG, AUSB_SIG_DEVICE_T8011);
		clear32(aphy->base + AUSB_SIG, AUSB_SIG_VBUSDET_FORCE_EN);
	}
	ausb_phy_write_tunables(aphy);
	writel(0, aphy->base + AUSB_TRIM);
	set32(aphy->base + AUSB_CTL, AUSB_CTL_RESET);
	usleep_range(20, 40);
	clear32(aphy->base + AUSB_CTL, AUSB_CTL_RESET);
	usleep_range(1000, 1500);
	if (!host && aphy->hw && aphy->hw->sig_device_bits) {
		set32(aphy->base + AUSB_SIG, AUSB_SIG_VBUSDET_FORCE_EN);
		set32(aphy->base + AUSB_SIG, AUSB_SIG_DEVICE_T8011);
	}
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

	guard(mutex)(&aphy->lock);

	/* T8027: the port belongs to the dwc3, do not take it back */
	if (aphy->host_active || aphy->want_host)
		return 0;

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

	guard(mutex)(&aphy->lock);

	if (aphy->host_active)
		return 0;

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

/*
 * T8027 (A12X/A12Z), USB host. The port's USB2 lines go to the dwc2 (device
 * only) or to the dwc3 (xHCI); bit 1 of the port control register hands
 * them to the dwc3. The dwc3 also needs the USB3 PHY powered and in USB
 * mode: without it its port registers ignore every write (GSTS shows a CSR
 * timeout), although the connect status still follows the line. Sequence
 * and values from AppleT8027TypeCPhy and AppleT8027USB3Phy of iPadOS 18.6.2.
 *
 * The role comes from the Type-C controller through the role switch below;
 * without a switch the port stays with the dwc2.
 */
#define USB3PHY_CTL			0x00
#define USB3PHY_CTL_PWRDOWN		BIT(0)
#define USB3PHY_CTL_RESET		BIT(1)
#define USB3PHY_CTL_UNK4		BIT(4)
#define USB3PHY_CTL_CLK_EN		BIT(5)
#define USB3PHY_CTL_SRAM_LOAD_DONE	BIT(7)
#define USB3PHY_CTL_SRAM_INIT_DONE	BIT(31)
/* Lane 0 mode in the pipe block, low five bits: 0x1c off, 2 USB */
#define USB3PHY_PIPE_LANE0_MODE		0x08
#define USB3PHY_PIPE_MODE_MASK		GENMASK(4, 0)
#define USB3PHY_PIPE_MODE_OFF		0x1c
#define USB3PHY_PIPE_MODE_USB		0x02

static const struct {
	u32 offset, mask, value;
} usb3phy_tunables[] = {
	{ 0x104, 0x1, 0x1 }, { 0x11c, 0x1, 0x1 }, { 0x148, 0x7bfff, 0x40808 },
	{ 0x19c, 0x7, 0x3 }, { 0x1b0, 0x1, 0x1 }, { 0x1b8, 0x1, 0x1 },
	{ 0x1e4, 0xf, 0x6 }, { 0x20c, 0x1, 0x1 }, { 0x214, 0x1, 0x1 },
	{ 0x240, 0xf, 0x6 },
};

/*
 * The SRAM patch of the USB3 PHY, needed for SuperSpeed. It is Apple's, so
 * it comes as a file made from the user's own iPadOS image: records of a
 * little-endian u16 offset, a u16 count and count u16 values. Without it
 * USB 2 still works.
 */
#define AUSB_USB3_SRAM_FW		"apple/t8027-usb3-sram.bin"

static bool ausb_usb3_sram_valid(struct ausb_usbphy *aphy,
				 const struct firmware *fw)
{
	size_t pos = 0;

	while (pos + 4 <= fw->size) {
		unsigned int offset = get_unaligned_le16(fw->data + pos);
		unsigned int count = get_unaligned_le16(fw->data + pos + 2);

		if ((offset & 3) || offset + 4 * count > aphy->usb3_sram_size ||
		    pos + 4 + 2 * count > fw->size)
			break;
		pos += 4 + 2 * count;
	}

	return fw->size && pos == fw->size;
}

/* Loaded on first use: the host role comes long after probe. */
static void ausb_usb3_sram_load(struct ausb_usbphy *aphy)
{
	const struct firmware *fw;

	if (aphy->usb3_sram_fw || !aphy->usb3_sram)
		return;

	if (firmware_request_nowarn(&fw, AUSB_USB3_SRAM_FW, aphy->dev)) {
		if (!aphy->usb3_sram_warned)
			dev_warn(aphy->dev, "no %s: no SuperSpeed\n",
				 AUSB_USB3_SRAM_FW);
		aphy->usb3_sram_warned = true;
		return;
	}

	if (!ausb_usb3_sram_valid(aphy, fw)) {
		dev_err(aphy->dev, "%s is malformed\n", AUSB_USB3_SRAM_FW);
		release_firmware(fw);
		return;
	}

	aphy->usb3_sram_fw = fw;
}

static void ausb_usb3_sram_write(struct ausb_usbphy *aphy)
{
	const u8 *p = aphy->usb3_sram_fw->data;
	const u8 *end = p + aphy->usb3_sram_fw->size;

	mask32(aphy->usb3_cfg + 0x078, 0xfff, 1);
	mask32(aphy->usb3_cfg + 0x478, 0xfff, 1);

	while (p < end) {
		unsigned int offset = get_unaligned_le16(p);
		unsigned int n, count = get_unaligned_le16(p + 2);

		for (n = 0, p += 4; n < count; n++, p += 2)
			mask32(aphy->usb3_sram + offset + 4 * n, 0xffff,
			       get_unaligned_le16(p));
	}
}

static int ausb_usb3phy_on(struct ausb_usbphy *aphy)
{
	unsigned int i;
	u32 val;
	int ret;

	if (readl(aphy->usb3_ctl + USB3PHY_CTL) & USB3PHY_CTL_SRAM_LOAD_DONE)
		return 0;

	/* The pipe block hangs the bus until these three are done. */
	clear32(aphy->usb3_ctl + USB3PHY_CTL, USB3PHY_CTL_PWRDOWN);
	clear32(aphy->usb3_ctl + USB3PHY_CTL, USB3PHY_CTL_UNK4);
	set32(aphy->usb3_ctl + USB3PHY_CTL, USB3PHY_CTL_CLK_EN);

	for (i = 0; i < ARRAY_SIZE(usb3phy_tunables); i++)
		mask32(aphy->usb3_pipe + usb3phy_tunables[i].offset,
		       usb3phy_tunables[i].mask, usb3phy_tunables[i].value);

	set32(aphy->usb3_ctl + USB3PHY_CTL, USB3PHY_CTL_RESET);
	udelay(20);
	clear32(aphy->usb3_ctl + USB3PHY_CTL, USB3PHY_CTL_RESET);

	ret = readl_poll_timeout(aphy->usb3_ctl + USB3PHY_CTL, val,
				 val & USB3PHY_CTL_SRAM_INIT_DONE, 100, 1000000);
	if (ret) {
		dev_err(aphy->dev, "USB3 PHY SRAM init timed out (ctl %#010x)\n",
			val);
		return ret;
	}

	if (aphy->usb3_cfg && aphy->usb3_sram_fw)
		ausb_usb3_sram_write(aphy);
	set32(aphy->usb3_ctl + USB3PHY_CTL, USB3PHY_CTL_SRAM_LOAD_DONE);

	return 0;
}

static int ausb_phy_drd_init(struct phy *phy)
{
	struct ausb_usbphy *aphy = phy_get_drvdata(phy);
	int ret;

	guard(mutex)(&aphy->lock);

	if (!aphy->want_host)
		return 0;

	ausb_usb3_sram_load(aphy);
	ret = ausb_usb3phy_on(aphy);
	if (ret)
		return ret;
	mask32(aphy->usb3_pipe + USB3PHY_PIPE_LANE0_MODE,
	       USB3PHY_PIPE_MODE_MASK, USB3PHY_PIPE_MODE_USB);

	aphy->host = true;
	ausb_phy_write_tunables(aphy);

	set32(aphy->base + AUSB_CTL, AUSB_CTL_RESET);
	udelay(20);
	clear32(aphy->base, AUSB_CTL_PWRDOWN | AUSB_CTL_SIDDQ);
	udelay(20);
	clear32(aphy->base + AUSB_CTL, AUSB_CTL_RESET);
	udelay(1500);

	/* Host role and the VBUS overrides, as tested */
	set32(aphy->base + AUSB_SIG, AUSB_SIG_HOST | AUSB_SIG_HOST_OVERRIDES |
	      AUSB_SIG_VBUSDET_FORCE_EN);
	mask32(aphy->ctl + AUSB_PORT_CTL, AUSB_PORT_CTL_MODE,
	       AUSB_PORT_CTL_MODE_DRD);

	aphy->host_active = true;
	aphy->powered = true;
	dev_dbg(aphy->dev, "port on the dwc3 (USB host)\n");

	return 0;
}

static int ausb_phy_drd_exit(struct phy *phy)
{
	struct ausb_usbphy *aphy = phy_get_drvdata(phy);

	guard(mutex)(&aphy->lock);

	if (!aphy->host_active)
		return 0;

	/* Back to the dwc2: what ausb_phy_usb2_power_on() leaves */
	clear32(aphy->ctl + AUSB_PORT_CTL, AUSB_PORT_CTL_MODE);
	clear32(aphy->base + AUSB_SIG, AUSB_SIG_HOST | AUSB_SIG_HOST_OVERRIDES);
	aphy->host = false;
	ausb_phy_write_tunables(aphy);
	mask32(aphy->usb3_pipe + USB3PHY_PIPE_LANE0_MODE,
	       USB3PHY_PIPE_MODE_MASK, USB3PHY_PIPE_MODE_OFF);

	aphy->host_active = false;
	dev_dbg(aphy->dev, "port back on the dwc2 (USB device)\n");

	return 0;
}

static const struct phy_ops ausb_phy_drd_ops = {
	.owner = THIS_MODULE,
	.init = ausb_phy_drd_init,
	.exit = ausb_phy_drd_exit,
};

static struct phy *ausb_phy_xlate(struct device *dev,
				  const struct of_phandle_args *args)
{
	struct ausb_usbphy *aphy = dev_get_drvdata(dev);

	/* PHY_TYPE_USB3: the dwc3's view of the port (T8027) */
	if (args->args_count && args->args[0] == PHY_TYPE_USB3) {
		if (!aphy->phy_drd)
			return ERR_PTR(-ENODEV);
		return aphy->phy_drd;
	}

	return aphy->phy;
}

/*
 * The Type-C controller reports the data role through this switch. The dwc3
 * has to be initialised after the port is switched, so a role change is
 * applied by unbinding and binding it; its PHY init and exit above do the
 * rest. No partner (USB_ROLE_NONE) counts as device, which keeps the gadget.
 * aphy->lock is not held across the unbind and bind: they call the PHY ops.
 */
static void ausb_role_work(struct work_struct *work)
{
	struct ausb_usbphy *aphy = container_of(work, struct ausb_usbphy,
						role_work);
	bool host = READ_ONCE(aphy->role) == USB_ROLE_HOST;

	scoped_guard(mutex, &aphy->lock) {
		if (host == aphy->want_host && host == aphy->host_active)
			return;
	}

	dev_info(aphy->dev, "data role %s\n", host ? "host" : "device");
	device_release_driver(aphy->drd_dev);
	scoped_guard(mutex, &aphy->lock)
		aphy->want_host = host;
	if (device_attach(aphy->drd_dev) < 0)
		dev_err(aphy->dev, "dwc3 did not bind again\n");
}

static int ausb_role_set(struct usb_role_switch *sw, enum usb_role role)
{
	struct ausb_usbphy *aphy = usb_role_switch_get_drvdata(sw);

	WRITE_ONCE(aphy->role, role);
	schedule_work(&aphy->role_work);

	return 0;
}

static enum usb_role ausb_role_get(struct usb_role_switch *sw)
{
	struct ausb_usbphy *aphy = usb_role_switch_get_drvdata(sw);

	return READ_ONCE(aphy->role);
}

/* devm actions run in reverse: the switch goes before the provider */
static void ausb_role_teardown(void *data)
{
	struct ausb_usbphy *aphy = data;

	usb_role_switch_unregister(aphy->role_sw);
	cancel_work_sync(&aphy->role_work);
}

static void ausb_put_device(void *data)
{
	put_device(data);
}

static void ausb_release_firmware(void *data)
{
	struct ausb_usbphy *aphy = data;

	release_firmware(aphy->usb3_sram_fw);
}

static int ausb_usbphy_probe_drd(struct platform_device *pdev,
				 struct ausb_usbphy *aphy)
{
	struct device *dev = &pdev->dev;
	struct device_node *drd;
	struct platform_device *drd_pdev;
	struct resource *res;
	int ret;

	aphy->usb3_ctl = devm_platform_ioremap_resource_byname(pdev, "usb3-ctl");
	if (IS_ERR(aphy->usb3_ctl))
		return PTR_ERR(aphy->usb3_ctl);
	aphy->usb3_pipe = devm_platform_ioremap_resource_byname(pdev, "usb3-pipe");
	if (IS_ERR(aphy->usb3_pipe))
		return PTR_ERR(aphy->usb3_pipe);

	/* The SRAM patch's two ranges are optional: USB 2 works without. */
	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "usb3-sram")) {
		aphy->usb3_cfg = devm_platform_ioremap_resource_byname(pdev, "usb3-cfg");
		if (IS_ERR(aphy->usb3_cfg))
			return PTR_ERR(aphy->usb3_cfg);
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "usb3-sram");
		aphy->usb3_sram = devm_ioremap_resource(dev, res);
		if (IS_ERR(aphy->usb3_sram))
			return PTR_ERR(aphy->usb3_sram);
		aphy->usb3_sram_size = resource_size(res);
		ret = devm_add_action_or_reset(dev, ausb_release_firmware, aphy);
		if (ret)
			return ret;
	}

	aphy->phy_drd = devm_phy_create(dev, NULL, &ausb_phy_drd_ops);
	if (IS_ERR(aphy->phy_drd))
		return PTR_ERR(aphy->phy_drd);
	phy_set_drvdata(aphy->phy_drd, aphy);

	if (!of_property_present(dev->of_node, "usb-role-switch"))
		return 0;
	if (!IS_REACHABLE(CONFIG_USB_ROLE_SWITCH)) {
		dev_warn(dev, "no role switch support, the port stays with the dwc2\n");
		return 0;
	}

	drd = of_parse_phandle(dev->of_node, "apple,drd", 0);
	if (!drd)
		return dev_err_probe(dev, -EINVAL, "usb-role-switch needs apple,drd\n");
	drd_pdev = of_find_device_by_node(drd);
	of_node_put(drd);
	if (!drd_pdev)
		return -EPROBE_DEFER;
	aphy->drd_dev = &drd_pdev->dev;

	return devm_add_action_or_reset(dev, ausb_put_device, aphy->drd_dev);
}

static int ausb_usbphy_register_role_sw(struct ausb_usbphy *aphy)
{
	struct usb_role_switch_desc desc = { };

	aphy->role = USB_ROLE_DEVICE;
	INIT_WORK(&aphy->role_work, ausb_role_work);
	desc.fwnode = dev_fwnode(aphy->dev);
	desc.set = ausb_role_set;
	desc.get = ausb_role_get;
	desc.driver_data = aphy;
	desc.allow_userspace_control = true;

	aphy->role_sw = usb_role_switch_register(aphy->dev, &desc);
	if (IS_ERR(aphy->role_sw))
		return PTR_ERR(aphy->role_sw);

	return devm_add_action_or_reset(aphy->dev, ausb_role_teardown, aphy);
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
	int ret;

	aphy = devm_kzalloc(&pdev->dev, sizeof(*aphy), GFP_KERNEL);
	if (!aphy)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &aphy->lock);
	if (ret)
		return ret;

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
	platform_set_drvdata(pdev, aphy);

	/* Everything that can defer comes before the provider. */
	if (aphy->ctl && platform_get_resource_byname(pdev, IORESOURCE_MEM,
						      "usb3-ctl")) {
		ret = ausb_usbphy_probe_drd(pdev, aphy);
		if (ret)
			return ret;
	}

	aphy->phy_provider = devm_of_phy_provider_register(&pdev->dev,
		ausb_phy_xlate);
	if (IS_ERR(aphy->phy_provider))
		return PTR_ERR(aphy->phy_provider);

	/* The switch after the provider: a role change rebinds the dwc3. */
	if (aphy->drd_dev)
		return ausb_usbphy_register_role_sw(aphy);

	return 0;
}

static const struct ausb_usbphy_hw ausb_usbphy_t8020 = {
	.errata = ausb_phy_errata_t8020,
};

static const struct ausb_usbphy_hw ausb_usbphy_t8027 = {
	.sig_host = true,
	.port_ctl = true,
};

static const struct ausb_usbphy_hw ausb_usbphy_t8011 = {
	.sig_device_bits = true,
};

static const struct of_device_id ausb_usbphy_of_match[] = {
	{ .compatible = "apple,t8020-ausb-phy", .data = &ausb_usbphy_t8020 },
	{ .compatible = "apple,t8027-ausb-phy", .data = &ausb_usbphy_t8027 },
	{ .compatible = "apple,t8011-ausb-phy", .data = &ausb_usbphy_t8011 },
	{ .compatible = "apple,ausb-phy" },
	{},
};

static struct platform_driver ausb_usbphy_driver = {
	.probe = ausb_usbphy_probe,
	.driver = {
		.of_match_table = ausb_usbphy_of_match,
		.name = "phy-apple-ausb",
		/* A PHY provider and role switch with users cannot go away. */
		.suppress_bind_attrs = true,
	}

};

module_platform_driver(ausb_usbphy_driver);
