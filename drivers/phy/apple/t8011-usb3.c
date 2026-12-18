// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple T8011 (A10X) USB3 PHY, for the xHCI behind the Lightning port.
 *
 * The power-up sequence is iPadOS 17.7.11's AppleT8011USBPhy::setPower().
 * The PHY block stalls the bus if read before the control word wakes it.
 * The xHCI's tunables are applied here because the host core powers its
 * PHYs before the controller's first reset.
 */

#include <linux/bitfield.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>

#define USB_CTL_MODE		GENMASK(2, 0)
/* What the usb-complex driver leaves in USB_CTL for the device controller */
#define USB_CTL_MODE_LINUX	1

#define CTL_BIT0		BIT(0)
#define CTL_BIT1		BIT(1)
#define CTL_REQ			BIT(27)
#define CTL_ACK			BIT(28)

#define PHY_STATE		0x3001c
#define PHY_STATE_ON		BIT(0)
#define PHY_STATE_REQ		BIT(2)
#define PHY_STATE_ACK		BIT(3)

#define POLL_US			10

#define POLL_TIMEOUT_US		(1000 * USEC_PER_MSEC)

/* iOS's host value; with 2 the xHCI never leaves reset */
#define USB_CTL_MODE_HOST	3

struct t8011_usb3 {
	struct device *dev;
	void __iomem *ctl;
	void __iomem *phy;
	void __iomem *usb_ctl;
	void __iomem *xhci;
	resource_size_t phy_size;
	resource_size_t xhci_size;
	const u32 *tunables;
	int ntunables;
	const u32 *xhci_tunables;
	int nxhci_tunables;
	struct phy *usb2;
};

static void t8011_usb3_mask(void __iomem *reg, u32 clear, u32 set)
{
	writel((readl(reg) & ~clear) | set, reg);
}

static void t8011_usb3_tunables(void __iomem *base, const u32 *t, int n)
{
	int i;

	for (i = 0; i + 2 < n; i += 3)
		t8011_usb3_mask(base + t[i], t[i + 1], t[i + 2] & t[i + 1]);
}

static void t8011_usb3_down(struct t8011_usb3 *u)
{
	t8011_usb3_mask(u->ctl, 0, CTL_BIT0 | CTL_BIT1);
	t8011_usb3_mask(u->ctl, CTL_REQ, 0);
	t8011_usb3_mask(u->usb_ctl, USB_CTL_MODE, FIELD_PREP(USB_CTL_MODE, USB_CTL_MODE_LINUX));
	pm_runtime_put(u->dev);

	/* The host core leaves the USB2 PHY in host mode; the gadget needs it back. */
	if (u->usb2)
		phy_set_mode(u->usb2, PHY_MODE_USB_DEVICE);
}

static int t8011_usb3_power_on(struct phy *phy)
{
	struct t8011_usb3 *u = phy_get_drvdata(phy);
	bool phy_awake = false;
	u32 val;
	int ret;

	ret = pm_runtime_resume_and_get(u->dev);
	if (ret)
		return ret;

	t8011_usb3_mask(u->usb_ctl, USB_CTL_MODE, FIELD_PREP(USB_CTL_MODE, USB_CTL_MODE_HOST));

	t8011_usb3_mask(u->ctl, CTL_BIT1, 0);
	t8011_usb3_mask(u->ctl, 0, CTL_REQ);
	ret = readl_poll_timeout(u->ctl, val, val & CTL_ACK, POLL_US, POLL_TIMEOUT_US);
	if (ret) {
		dev_err(u->dev, "no acknowledge in the control word (%08x)\n", val);
		goto fail;
	}

	t8011_usb3_mask(u->phy + PHY_STATE, 0, PHY_STATE_REQ);
	phy_awake = true;
	t8011_usb3_mask(u->ctl, CTL_BIT0, 0);
	ret = readl_poll_timeout(u->phy + PHY_STATE, val, val & PHY_STATE_ACK, POLL_US,
				 POLL_TIMEOUT_US);
	if (ret) {
		dev_err(u->dev, "USB3 PHY did not come up (%08x)\n", val);
		goto fail;
	}

	t8011_usb3_tunables(u->phy, u->tunables, u->ntunables);
	t8011_usb3_mask(u->phy + PHY_STATE, PHY_STATE_REQ, 0);
	t8011_usb3_mask(u->phy + PHY_STATE, 0, PHY_STATE_ON);

	if (u->xhci)
		t8011_usb3_tunables(u->xhci, u->xhci_tunables, u->nxhci_tunables);
	dev_dbg(u->dev, "up: USB_CTL %08x ctl %08x phy state %08x\n",
		readl(u->usb_ctl), readl(u->ctl), readl(u->phy + PHY_STATE));
	return 0;

fail:
	if (phy_awake)
		t8011_usb3_mask(u->phy + PHY_STATE, PHY_STATE_REQ | PHY_STATE_ON, 0);
	t8011_usb3_down(u);
	return ret;
}

static int t8011_usb3_power_off(struct phy *phy)
{
	struct t8011_usb3 *u = phy_get_drvdata(phy);

	t8011_usb3_mask(u->phy + PHY_STATE, PHY_STATE_ON, 0);
	t8011_usb3_down(u);
	return 0;
}

static const struct phy_ops t8011_usb3_ops = {
	.owner = THIS_MODULE,
	.power_on = t8011_usb3_power_on,
	.power_off = t8011_usb3_power_off,
};

/* <offset mask value> triples, each offset a register inside the @size window */
static int t8011_usb3_get_tunables(struct device *dev, const char *name, resource_size_t size,
				   const u32 **t)
{
	int i, n = of_property_count_u32_elems(dev->of_node, name);
	u32 *buf;

	if (n <= 0)
		return 0;
	if (n % 3)
		return -EINVAL;
	buf = devm_kcalloc(dev, n, sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	if (of_property_read_u32_array(dev->of_node, name, buf, n))
		return -EINVAL;
	for (i = 0; i < n; i += 3)
		if (buf[i] % 4 || size < 4 || buf[i] > size - 4)
			return -EINVAL;
	*t = buf;
	return n;
}

static int t8011_usb3_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct resource *res;
	struct t8011_usb3 *u;
	struct phy *phy;
	int ret;

	u = devm_kzalloc(dev, sizeof(*u), GFP_KERNEL);
	if (!u)
		return -ENOMEM;
	u->dev = dev;

	u->ctl = devm_platform_ioremap_resource_byname(pdev, "ctl");
	if (IS_ERR(u->ctl))
		return PTR_ERR(u->ctl);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "phy");
	u->phy = devm_ioremap_resource(dev, res);
	if (IS_ERR(u->phy))
		return PTR_ERR(u->phy);
	u->phy_size = resource_size(res);
	/* USB_CTL and the xHCI window are claimed by their own drivers: map only. */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "usb-ctl");
	if (!res)
		return -EINVAL;
	u->usb_ctl = devm_ioremap(dev, res->start, resource_size(res));
	if (!u->usb_ctl)
		return -ENOMEM;
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "xhci");
	if (res) {
		u->xhci = devm_ioremap(dev, res->start, resource_size(res));
		if (!u->xhci)
			return -ENOMEM;
		u->xhci_size = resource_size(res);
	}

	ret = t8011_usb3_get_tunables(dev, "apple,tunables", u->phy_size, &u->tunables);
	if (ret < 0)
		return dev_err_probe(dev, ret, "apple,tunables\n");
	u->ntunables = ret;
	ret = t8011_usb3_get_tunables(dev, "apple,xhci-tunables", u->xhci_size,
				      &u->xhci_tunables);
	if (ret < 0)
		return dev_err_probe(dev, ret, "apple,xhci-tunables\n");
	u->nxhci_tunables = ret;

	if (of_property_present(dev->of_node, "phys")) {
		u->usb2 = devm_of_phy_get_by_index(dev, dev->of_node, 0);
		if (IS_ERR(u->usb2))
			return dev_err_probe(dev, PTR_ERR(u->usb2), "USB2 PHY\n");
	}

	if (of_count_phandle_with_args(dev->of_node, "power-domains",
				       "#power-domain-cells") > 1) {
		struct dev_pm_domain_list *pds;

		ret = devm_pm_domain_attach_list(dev, NULL, &pds);
		if (ret < 0)
			return dev_err_probe(dev, ret, "power domains\n");
	}

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	phy = devm_phy_create(dev, NULL, &t8011_usb3_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);
	phy_set_drvdata(phy, u);

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id t8011_usb3_of_match[] = {
	{ .compatible = "apple,t8011-usb3-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, t8011_usb3_of_match);

static struct platform_driver t8011_usb3_driver = {
	.probe = t8011_usb3_probe,
	.driver = {
		.name = "apple-t8011-usb3-phy",
		.of_match_table = t8011_usb3_of_match,
	},
};
module_platform_driver(t8011_usb3_driver);

MODULE_DESCRIPTION("Apple T8011 USB3 PHY");
MODULE_LICENSE("GPL");
