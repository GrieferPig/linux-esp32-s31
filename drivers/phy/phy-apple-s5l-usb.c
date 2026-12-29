// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple S5L USB PHY driver (otgphyctrl,s5l8940x).
 * Firmware can hand over after powering the PHY down. Initialize the common
 * clocks and PHY before either the gadget or the HSIC host uses the block.
 */

#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/phy/apple-s5l-usb.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>

#define OPHYPWR		0x00
#define OPHYCLK		0x04
#define ORSTCON	0x08
#define OPHYUNK1	0x1C
#define OPHYUNK4	0x60

#define OPHYPWR_ACTIVE			0x6
#define OPHYCLK_CLKSEL_MASK		0x3
#define OPHYCLK_CLKSEL_24MHZ		0x1
#define ORSTCON_PHYSWRESET		BIT(0)

/* S5L8942X values from the native PHY power-on sequence. */
#define OPHYUNK4_START			0x200
#define OPHYUNK1_START			0x4
#define OPHYUNK1_OTG_ENABLE		BIT(1)
#define OPHY_UOTGTUNE1			0x40
#define OPHY_UOTGTUNE2			0x44
#define OPHY_DMON			0x48
#define OPHY_DMON_MASK			0x7e06
#define OPHY_DMON_DP			0x0002
#define OPHY_DMON_DM			0x0004
#define OPHY_DMON_BC12_DCD		0x6602
#define OPHY_DMON_BC12_PRIMARY		0x1e04
#define OPHY_UOTGTUNE1_DEVICE		0x549
#define OPHY_UOTGTUNE1_S5L8950X_DEVICE	0x749
#define OPHY_UOTGTUNE2_DEVICE		0x2ff3
/* PHY version 4 (S5L8950X): ADT otgphyctrl hsic-tuning-val, written to +0x5c
 * by AppleS5L8930XUSBPhy (14G61). */
#define OPHY_HSICTUNE			0x5c
#define OPHY_HSICTUNE_S5L8950X		0xa30a3a3

#define PMGR_BASE		0x3F100000
#define PMGR_GATE_ON		0xF

/* usb-complex's power-state registers.
 *
 * The ADT gives usb-complex `clock-gates = <88 89 90 91 87>`, and those ids do
 * NOT index the register array.  Every id has its own register index in the
 * pmgr node's `device-clocks` table, and the id-to-index difference is not a
 * constant -- it is 10 across ids 56..83 and something else either side, so
 * *any* `base + id * 4` formula is a shortcut that holds in one neighbourhood
 * and silently misses everywhere else.  USB is one of the places it misses.
 * scripts/adt-pmgr-map.py prints the table; docs/research/p105-pmgr-gates.md
 * has the story.
 *
 *   id 88  USB-OTG    0x3f101084   the gadget: the console and the network
 *   id 89  USB-EHCI   0x3f101088   the host side, the Wi-Fi chip behind it
 *   id 90  USB-OHCI0  0x3f101090   EHCI's companion
 *   id 91  USB-OHCI1  0x3f101094
 *   id 87  USB-PHY    --           index 0: no register, nothing to gate
 *
 * This used to be `0x3F101008 + id * 4`, which put ids 88..91 at 0x1168..
 * 0x1174 -- addresses with no register behind them, which swallow writes and
 * read back zero.  The boot log said so all along: `PHY gate 87/88/89
 * pre=0x00000000` for three gates iBoot leaves ON and which must read ~0x2ff.
 * None of the five was ever switched; USB worked because iBoot leaves USB-OTG
 * on for its own DFU.
 *
 * `clock-ids` is a different property in a different namespace -- a reference
 * to a clock source, not to a gate.  otgphyctrl's `clock-ids = <5>` is
 * PREDIV3-CLK (clock register 0x3f10001c); usb-complex's `clock-ids = <292>`
 * is not a device-clocks entry at all.  Writing a gate value at `base + 5 * 4`
 * and `base + 292 * 4`, as this driver did, hit PERFCNT's gate and an empty
 * address respectively.  Neither has anything to do with USB. */
/* Native firmware enables UPERF, OTG and USBREG in this order. The ADT
 * confirms UPERF (id 40, index 0x20) and USBREG (id 42, index 0x26) as
 * USB's parents. USB-PHY's zero register index does not remove its parents.
 * iBEC's jump to a kernel turns all three off; a DFU boot leaves them on.
 */
#define PMGR_UPERF		0x1080
#define PMGR_USB_OTG		0x1084
#define PMGR_USBREG		0x1098
#define PMGR_USB_EHCI		0x1088
#define PMGR_USB_OHCI0		0x1090

/* The host side: EHCI and its HSIC port, where the Wi-Fi chip is.
 *
 *   PMGR +0x1088   USB-EHCI's power-state register (ADT clock-gates id 89).
 *                  iBoot leaves it off, and EHCI and OHCI then read as
 *                  nothing at all; switched on, EHCI answers (HCIVERSION
 *                  0x0100, three ports).  Measured 2026-09-26.  The register
 *                  is right; the reasoning that first reached it -- 'reset
 *                  ids sit ten above the gate numbering' -- was not, see the
 *                  device-clocks note above.
 *   PMGR +0x1090   USB-OHCI0 (id 90), EHCI's companion controller, the other
 *                  usb-complex gate iBoot leaves off.  This used to be
 *                  +0x1140, read as 'gate 90' through the old formula; that
 *                  register is MCA, an audio block, and switching it on is
 *                  what actually happened every time EHCI came up.
 *   usb-complex    +0 bit 2: HSIC enable.  AppleS5L8930XUSBArbitrator's
 *                  _configureHSIC ORs the ADT's usb_ctl (0x64) into this
 *                  register (iOS 6.1 kernelcache 0x808afffc); bits 5/6 there
 *                  are clock-off bits it clears again for active clients, so
 *                  bit 2 is what it leaves.  Bit 7 is the OTG PHY's own
 *                  (set on power-up, 0x344 on the same object) -- not ours.
 *   hsic-supply    the Wi-Fi chip's REG_ON, PMU GPIO3.  With all three on
 *                  and the port powered, PORTSC3 read 0x1803: connected.
 *
 * The regulator is taken when the host PHY powers on, not at probe: the PMU
 * sits behind I2C and may come later, and the OTG PHY -- the gadget, the
 * console, the network -- must not wait for it. */
#define USBCPLX_HSIC_EN		BIT(2)

struct s5l_usbphy_soc_data {
	bool cold_init;
	bool dmon_bc12;		/* phy-version >= 4: BC1.2 DMON modes in +0x48 */
	u32 pmgr_uperf;
	u32 pmgr_usb_otg;
	u32 pmgr_usbreg;
	u32 pmgr_usbreg2;	/* optional second USBREG power-state register */
	u32 pmgr_usb_ehci;
	u32 pmgr_usb_ohci0;
	u32 uotgtune1_device;
	u32 uotgtune2_device;	/* 0 selects OPHY_UOTGTUNE2_DEVICE */
	u32 hsic_tuning;	/* OPHY_HSICTUNE, when non-zero */
};

static const struct s5l_usbphy_soc_data s5l8940x_usbphy_data = {
	.cold_init = false,
	.pmgr_uperf = PMGR_UPERF,
	.pmgr_usb_otg = PMGR_USB_OTG,
	.pmgr_usbreg = PMGR_USBREG,
	.pmgr_usb_ehci = PMGR_USB_EHCI,
	.pmgr_usb_ohci0 = PMGR_USB_OHCI0,
	.uotgtune1_device = OPHY_UOTGTUNE1_DEVICE,
};

static const struct s5l_usbphy_soc_data s5l8942x_usbphy_data = {
	.cold_init = true,
	.pmgr_uperf = PMGR_UPERF,
	.pmgr_usb_otg = PMGR_USB_OTG,
	.pmgr_usbreg = PMGR_USBREG,
	.pmgr_usb_ehci = PMGR_USB_EHCI,
	.pmgr_usb_ohci0 = PMGR_USB_OHCI0,
	.uotgtune1_device = OPHY_UOTGTUNE1_DEVICE,
};

/*
 * S5L8945X (Apple A5X): from the J2A ADT (iOS 8.4.1 / 12H321), pmgr
 * device-clocks with 44-byte entries:
 *   UPERF0     id 44  index 0x20        -> PMGR + 0x1080
 *   USB-OTG    id 88  index 0x22        -> PMGR + 0x1088
 *   USB-EHCI   id 89  index 0x23        -> PMGR + 0x108c
 *   USB0-REG   id 46  indices 0x24,0x27 -> PMGR + 0x1090, 0x109c
 *   USB-OHCI0  id 90  index 0x25        -> PMGR + 0x1094
 * otgphyctrl0 gives uotgtune1-device 0x349 and uotgtune2-device 0x733.
 */
static const struct s5l_usbphy_soc_data s5l8945x_usbphy_data = {
	.cold_init = true,
	.pmgr_uperf = 0x1080,
	.pmgr_usb_otg = 0x1088,
	.pmgr_usbreg = 0x1090,
	.pmgr_usbreg2 = 0x109c,
	.pmgr_usb_ehci = 0x108c,
	.pmgr_usb_ohci0 = 0x1094,
	.uotgtune1_device = 0x349,
	.uotgtune2_device = 0x733,
};

/*
 * S5L8950X (Apple A6): verified from iPhone5,2 iOS 8.4.1 ADT device-clocks
 * (81 entries x 44 bytes) and iBEC USB init:
 *   UPERF    id 0x04, idx 0x21 -> PMGR + 0x1084
 *   USB-OTG  id 0x35, idx 0x22 -> PMGR + 0x1088
 *   USB-EHCI id 0x36, idx 0x23 -> PMGR + 0x108c
 *   OHCI0    id 0x37, idx 0x25 -> PMGR + 0x1094
 *   USBREG   id 0x06, idx 0x27 -> PMGR + 0x109c
 *   OPHY_UOTGTUNE1 = 0x749, OPHY_UOTGTUNE2 = 0x2ff3.
 */
static const struct s5l_usbphy_soc_data s5l8950x_usbphy_data = {
	.cold_init = true,
	.dmon_bc12 = true,
	.pmgr_uperf = 0x1084,
	.pmgr_usb_otg = 0x1088,
	.pmgr_usbreg = 0x109c,
	.pmgr_usb_ehci = 0x108c,
	.pmgr_usb_ohci0 = 0x1094,
	.uotgtune1_device = OPHY_UOTGTUNE1_S5L8950X_DEVICE,
	.hsic_tuning = OPHY_HSICTUNE_S5L8950X,
};

/*
 * S5L8955X (Apple A6X): the A6's USB power-state registers.  From the P103
 * ADT (iOS 10.3.4), pmgr device-clocks with 44-byte entries:
 *   UPERF           id  4  index 0x21  +0x1084
 *   USBOTG0         id 53  index 0x22  +0x1088
 *   USB2HOST0       id 54  index 0x23  +0x108c
 *   USB2HOST0_OHCI  id 55  index 0x25  +0x1094
 *   USBREG0         id  6  index 0x27  +0x109c
 * usb-complex's clock-gates begin <53 54 55 56 52>.  otgphyctrl gives
 * uotgtune1-device 0x649 and uotgtune2-device 0x2ff3, and no hsic-tuning-val.
 *
 * The P103's iBEC (14G61) starts this PHY as the A6's is started: the same
 * three gates in the same order, OPHYUNK4, OPHYPWR, OPHYUNK1, the two tuning
 * values, then the reference clock, which its clock table fixes at 24 MHz
 * (select 1).  So it takes the same cold start.
 */
static const struct s5l_usbphy_soc_data s5l8955x_usbphy_data = {
	.cold_init = true,
	.dmon_bc12 = true,
	.pmgr_uperf = 0x1084,
	.pmgr_usb_otg = 0x1088,
	.pmgr_usbreg = 0x109c,
	.pmgr_usb_ehci = 0x108c,
	.pmgr_usb_ohci0 = 0x1094,
	.uotgtune1_device = 0x649,
};

struct s5l_usbphy {
	void __iomem *base;
	void __iomem *pmgr;
	void __iomem *usbcplx;		/* NULL without a second reg */
	struct regulator *hsic_supply;
	bool hsic_supply_on;
	bool hsic_supply_cycled;	/* the chip was reset once */
	struct regulator *lpo_supply;	/* the chip's 32 kHz sleep clock */
	bool lpo_supply_on;
	struct device *dev;
	struct clk *refclk;
	struct clk_bulk_data gates[3];	/* uperf, otg, usbreg; optional */
	const struct s5l_usbphy_soc_data *data;
	u32 uotgtune1_device;
	u32 uotgtune2_device;
	struct mutex lock;
	unsigned int init_users;
	struct phy *phys[3];		/* [0] OTG, [1] host/HSIC, [2] OHCI0 */
	/* The OTG PHY's two tuning registers (+0x40, +0x44) for each role,
	 * from the device tree (apple,tune-host / apple,tune-device, the ADT's
	 * uotgtune1/2-host and -device); have_tunes is 0 without them.
	 * otg_role (sysfs) writes them. */
	u32 tune_host[2], tune_device[2];
	bool have_tunes;
};

/* XNU's clock_gate_switch: request the state in bits 3:0, wait for bits 7:4
 * to follow.  Bit 8 is cleared with the request, as XNU does. */
static int s5l_pmgr_on(struct s5l_usbphy *p, u32 off)
{
	u32 v = readl(p->pmgr + off);
	int n;

	writel((v & ~0x10f) | PMGR_GATE_ON, p->pmgr + off);
	for (n = 0; n < 1000; n++) {
		v = readl(p->pmgr + off);
		if ((v & 0xff) == 0xff)
			return 0;
		udelay(1);
	}
	dev_err(p->dev, "PMGR +0x%x stuck at 0x%08x\n", off, v);
	return -ETIMEDOUT;
}

/*
 * The OTG side's PMGR gates, when the tree names them as clocks (S5L8950X:
 * UPERF, USB-OTG and USBREG, ADT ids 0x04, 0x35 and 0x06): switched on at
 * probe in the order native firmware uses, and held from then on.  The
 * gadget is the console and the network, so they are never switched off,
 * not on a failed probe and not on unbind; the enable count also keeps
 * clk_disable_unused away from them.  s5l_usbphy_init() still checks the
 * same registers directly, which is all a tree without these clocks gets.
 */
static const char * const s5l_usbphy_gate_names[] = { "uperf", "otg", "usbreg" };

static int s5l_usbphy_hold_gates(struct s5l_usbphy *p)
{
	int i, n = ARRAY_SIZE(s5l_usbphy_gate_names), ret;
	bool any = false;

	BUILD_BUG_ON(ARRAY_SIZE(s5l_usbphy_gate_names) != ARRAY_SIZE(p->gates));
	for (i = 0; i < n; i++)
		p->gates[i].id = s5l_usbphy_gate_names[i];
	ret = devm_clk_bulk_get_optional(p->dev, n, p->gates);
	if (ret)
		return dev_err_probe(p->dev, ret, "PMGR gates\n");
	for (i = 0; i < n; i++)
		any |= !!p->gates[i].clk;
	if (!any)
		return 0;

	for (i = 0; i < n; i++)
		if (p->gates[i].clk)
			dev_dbg(p->dev, "PMGR gate %s was %s\n",
				__clk_get_name(p->gates[i].clk),
				__clk_is_enabled(p->gates[i].clk) ? "on" : "off");
	ret = clk_bulk_prepare_enable(n, p->gates);
	if (ret)
		return dev_err_probe(p->dev, ret, "enabling the PMGR gates\n");
	return 0;
}

static int s5l_usbphy_clk_sel(unsigned long rate)
{
	switch (rate) {
	case 12000000:
		return 0;
	case 24000000:
		return 1;
	case 48000000:
		return 2;
	default:
		return -EINVAL;
	}
}

static bool s5l_usbphy_is_ready(struct s5l_usbphy *p)
{
	int clksel = s5l_usbphy_clk_sel(clk_get_rate(p->refclk));

	return clksel >= 0 &&
	       (readl(p->base + OPHYCLK) & OPHYCLK_CLKSEL_MASK) == clksel &&
	       readl(p->base + OPHYPWR) == OPHYPWR_ACTIVE &&
	       !(readl(p->base + ORSTCON) & ORSTCON_PHYSWRESET) &&
	       readl(p->base + OPHY_UOTGTUNE1) == p->uotgtune1_device &&
	       readl(p->base + OPHY_UOTGTUNE2) == p->uotgtune2_device &&
	       readl(p->base + OPHYUNK4) == OPHYUNK4_START;
}

static int s5l_usbphy_cold_init(struct s5l_usbphy *p)
{
	unsigned long rate = clk_get_rate(p->refclk);
	int clksel = s5l_usbphy_clk_sel(rate);
	u32 v;

	if (clksel < 0) {
		dev_err(p->dev, "unsupported PHY reference clock: %lu Hz\n", rate);
		return clksel;
	}

	writel(OPHYUNK4_START, p->base + OPHYUNK4);
	writel(OPHYPWR_ACTIVE, p->base + OPHYPWR);
	writel(OPHYUNK1_START, p->base + OPHYUNK1);
	writel(p->uotgtune1_device, p->base + OPHY_UOTGTUNE1);
	writel(p->uotgtune2_device, p->base + OPHY_UOTGTUNE2);
	if (p->data->hsic_tuning)
		writel(p->data->hsic_tuning, p->base + OPHY_HSICTUNE);
	udelay(10);

	v = readl(p->base + OPHYCLK);
	writel((v & ~OPHYCLK_CLKSEL_MASK) | clksel, p->base + OPHYCLK);
	v = readl(p->base + OPHYCLK);
	if ((v & OPHYCLK_CLKSEL_MASK) != clksel) {
		dev_err(p->dev, "PHY reference clock selection did not latch: OPHYCLK 0x%08x OPHYPWR 0x%08x PMGR uperf 0x%08x otg 0x%08x usbreg 0x%08x\n",
			v, readl(p->base + OPHYPWR),
			readl(p->pmgr + p->data->pmgr_uperf),
			readl(p->pmgr + p->data->pmgr_usb_otg),
			readl(p->pmgr + p->data->pmgr_usbreg));
		return -EIO;
	}

	return 0;
}

static int s5l_usbphy_init(struct phy *phy)
{
	struct s5l_usbphy *p = phy_get_drvdata(phy);
	u32 v;
	int ret = 0;

	mutex_lock(&p->lock);
	if (p->init_users) {
		p->init_users++;
		goto out;
	}

	if (p->data->cold_init) {
		ret = clk_prepare_enable(p->refclk);
		if (ret)
			goto out;
	}

	/* Native firmware enables these parents in this order. */
	if ((readl(p->pmgr + p->data->pmgr_uperf) & 0xff) != 0xff ||
	    (readl(p->pmgr + p->data->pmgr_usb_otg) & 0xff) != 0xff ||
	    (readl(p->pmgr + p->data->pmgr_usbreg) & 0xff) != 0xff ||
	    (p->data->pmgr_usbreg2 &&
	     (readl(p->pmgr + p->data->pmgr_usbreg2) & 0xff) != 0xff))
		usleep_range(10000, 11000);

	/* The legacy compatibles also name the A5X, whose power-state registers
	 * are elsewhere: for them a parent that does not answer is not fatal. */
	ret = s5l_pmgr_on(p, p->data->pmgr_uperf);
	if (ret && p->data->cold_init)
		goto disable_clock;
	ret = s5l_pmgr_on(p, p->data->pmgr_usb_otg);
	if (ret)
		goto disable_clock;
	ret = s5l_pmgr_on(p, p->data->pmgr_usbreg);
	if (ret && p->data->cold_init)
		goto disable_clock;
	if (p->data->pmgr_usbreg2) {
		ret = s5l_pmgr_on(p, p->data->pmgr_usbreg2);
		if (ret && p->data->cold_init)
			goto disable_clock;
	}
	ret = 0;
	udelay(100);

	if (p->data->cold_init) {
		if (!s5l_usbphy_is_ready(p)) {
			ret = s5l_usbphy_cold_init(p);
			if (ret)
				goto disable_clock;
		} else if (p->data->hsic_tuning) {
			writel(p->data->hsic_tuning, p->base + OPHY_HSICTUNE);
		}
	} else if (readl(p->base + OPHYPWR) != OPHYPWR_ACTIVE) {
		/* Legacy compatibles keep the tuning firmware leaves, unless
		 * the boot loader powered the PHY down (iBEC's jump to a kernel
		 * from the NAND): then the values a DFU boot leaves. */
		dev_info(p->dev, "PHY left off by the boot loader: programming it\n");
		writel(OPHYCLK_CLKSEL_24MHZ, p->base + OPHYCLK);
		writel(0xc, p->base + 0x14);
		writel(OPHYUNK1_START | OPHYUNK1_OTG_ENABLE, p->base + OPHYUNK1);
		writel(0xc00, p->base + 0x20);
		writel(p->uotgtune1_device, p->base + OPHY_UOTGTUNE1);
		writel(p->uotgtune2_device, p->base + OPHY_UOTGTUNE2);
		writel(OPHYUNK4_START, p->base + OPHYUNK4);
		writel(OPHYPWR_ACTIVE, p->base + OPHYPWR);
		udelay(100);
	}
	udelay(10);

	writel(readl(p->base + ORSTCON) | ORSTCON_PHYSWRESET,
	       p->base + ORSTCON);
	udelay(20);
	writel(readl(p->base + ORSTCON) & ~ORSTCON_PHYSWRESET,
	       p->base + ORSTCON);
	udelay(1000);
	ret = readl_poll_timeout(p->base + ORSTCON, v,
				 !(v & ORSTCON_PHYSWRESET), 1, 1000);
	if (ret) {
		dev_err(p->dev, "PHY reset did not clear: 0x%08x\n", v);
		goto disable_clock;
	}
	if (p->data->cold_init && !s5l_usbphy_is_ready(p)) {
		dev_err(p->dev, "PHY power or tuning did not latch\n");
		ret = -EIO;
		goto disable_clock;
	}
	p->init_users = 1;
	goto out;

disable_clock:
	if (p->data->cold_init)
		clk_disable_unprepare(p->refclk);
out:
	mutex_unlock(&p->lock);
	return ret;
}

static int s5l_usbphy_exit(struct phy *phy)
{
	struct s5l_usbphy *p = phy_get_drvdata(phy);

	mutex_lock(&p->lock);
	if (p->init_users && !--p->init_users &&
	    p->data && p->data->cold_init)
		clk_disable_unprepare(p->refclk);
	mutex_unlock(&p->lock);
	return 0;
}

/*
 * Who has the OTG PHY -- the Lightning port: dwc2, the gadget (the default,
 * what iBoot leaves), or EHCI port 1 with OHCI0 as its companion, the host.
 * usb-complex USB_CTL bit 0 picks, as iOS's AppleS5L8930XUSBArbitrator
 * (handleUSBCableTypeChange, 12H321 0x80b3a238) sets it from the cable type:
 * USB_CTL = (USB_CTL & ~1) | host.  The PHY gets the role's tuning with it
 * (ADT otgphyctrl uotgtune1/2-host and -device, from the device tree) and a
 * reset, as at init.  dwc2 must be unbound before the PHY goes to the host
 * (/usr/bin/usb-host does it).  docs/research/p105-usb-host.md.
 */
#define USBCPLX_OTG_TO_HOST	BIT(0)

static void s5l_usbphy_tune(struct s5l_usbphy *p, const u32 *t)
{
	if (!p->have_tunes ||
	    (readl(p->base + OPHY_UOTGTUNE1) == t[0] &&
	     readl(p->base + OPHY_UOTGTUNE2) == t[1]))
		return;
	writel(t[0], p->base + OPHY_UOTGTUNE1);
	writel(t[1], p->base + OPHY_UOTGTUNE2);
}

static ssize_t otg_role_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct s5l_usbphy *p = dev_get_drvdata(dev);

	if (!p->usbcplx)
		return sysfs_emit(buf, "device\n");
	return sysfs_emit(buf, "%s\n", readl(p->usbcplx) & USBCPLX_OTG_TO_HOST ?
			  "host" : "device");
}

static ssize_t otg_role_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t n)
{
	struct s5l_usbphy *p = dev_get_drvdata(dev);
	bool host;
	u32 v;

	if (sysfs_streq(buf, "host"))
		host = true;
	else if (sysfs_streq(buf, "device"))
		host = false;
	else
		return -EINVAL;
	if (!p->usbcplx)
		return -ENODEV;

	mutex_lock(&p->lock);
	v = readl(p->usbcplx);
	writel((v & ~USBCPLX_OTG_TO_HOST) | (host ? USBCPLX_OTG_TO_HOST : 0),
	       p->usbcplx);
	s5l_usbphy_tune(p, host ? p->tune_host : p->tune_device);
	writel(readl(p->base + ORSTCON) | ORSTCON_PHYSWRESET, p->base + ORSTCON);
	udelay(20);
	writel(readl(p->base + ORSTCON) & ~ORSTCON_PHYSWRESET, p->base + ORSTCON);
	udelay(1000);
	dev_info(dev, "OTG PHY to the %s: USB_CTL 0x%08x -> 0x%08x, R40=0x%x U44=0x%x\n",
		 host ? "host (EHCI port 1)" : "gadget (dwc2)", v, readl(p->usbcplx),
		 readl(p->base + OPHY_UOTGTUNE1), readl(p->base + OPHY_UOTGTUNE2));
	mutex_unlock(&p->lock);
	return n;
}
static DEVICE_ATTR_RW(otg_role);
/* Native USB connect enables the OTG PHY before clearing DCTL's soft
 * disconnect. Initializing the shared PHY alone leaves this bit clear.
 * Keep it in the OTG output's power callbacks so HSIC remains independent.
 */
static int s5l_usbphy_set_otg(struct phy *phy, bool enable)
{
	struct s5l_usbphy *p = phy_get_drvdata(phy);
	u32 value, expected;
	int ret = 0;

	if (!p->data || !p->data->cold_init)
		return 0;

	mutex_lock(&p->lock);
	if (!p->init_users) {
		ret = -EIO;
		goto out;
	}
	value = readl(p->base + OPHYUNK1);
	expected = enable ? OPHYUNK1_OTG_ENABLE : 0;
	writel((value & ~OPHYUNK1_OTG_ENABLE) | expected,
	       p->base + OPHYUNK1);
	if ((readl(p->base + OPHYUNK1) & OPHYUNK1_OTG_ENABLE) != expected) {
		dev_err(p->dev, "OTG PHY power state did not latch\n");
		ret = -EIO;
	}
out:
	mutex_unlock(&p->lock);
	return ret;
}

static int s5l_usbphy_power_on(struct phy *phy)
{
	return s5l_usbphy_set_otg(phy, true);
}

static int s5l_usbphy_power_off(struct phy *phy)
{
	return s5l_usbphy_set_otg(phy, false);
}

static const struct phy_ops s5l_usbphy_ops = {
	.init      = s5l_usbphy_init,
	.exit      = s5l_usbphy_exit,
	.power_on  = s5l_usbphy_power_on,
	.power_off = s5l_usbphy_power_off,
	.owner     = THIS_MODULE,
};

/*
 * Route USB D+/D- (and, on phy-version >= 4, BC1.2 test sources) to the PMU
 * ADC via otgphyctrl +0x48 (AppleS5L8930XUSBPhy DMON).  Callers must only
 * enable a monitor mode when no USB host session is active, and must always
 * restore APPLE_S5L_USBPHY_DMON_OFF after sampling.
 */
int apple_s5l_usbphy_set_dmon(struct phy *phy,
			      enum apple_s5l_usbphy_dmon_mode mode)
{
	struct s5l_usbphy *p;
	u32 val, bits;
	int ret = 0;

	if (!phy || phy->ops != &s5l_usbphy_ops)
		return -EINVAL;

	p = phy_get_drvdata(phy);
	switch (mode) {
	case APPLE_S5L_USBPHY_DMON_OFF:
		bits = 0;
		break;
	case APPLE_S5L_USBPHY_DMON_DP:
		bits = OPHY_DMON_DP;
		break;
	case APPLE_S5L_USBPHY_DMON_DM:
		bits = OPHY_DMON_DM;
		break;
	case APPLE_S5L_USBPHY_DMON_BC12_DCD:
		if (!p->data || !p->data->dmon_bc12)
			return -EOPNOTSUPP;
		bits = OPHY_DMON_BC12_DCD;
		break;
	case APPLE_S5L_USBPHY_DMON_BC12_PRIMARY:
		if (!p->data || !p->data->dmon_bc12)
			return -EOPNOTSUPP;
		bits = OPHY_DMON_BC12_PRIMARY;
		break;
	default:
		return -EINVAL;
	}

	mutex_lock(&p->lock);
	if (!p->init_users) {
		ret = s5l_pmgr_on(p, p->data->pmgr_usb_otg);
		if (ret)
			goto out;
		if (p->data->cold_init) {
			ret = s5l_pmgr_on(p, p->data->pmgr_usbreg);
			if (ret)
				goto out;
			if (p->data->pmgr_usbreg2) {
				ret = s5l_pmgr_on(p, p->data->pmgr_usbreg2);
				if (ret)
					goto out;
			}
		}
	}
	val = readl(p->base + OPHY_DMON);
	val = (val & ~OPHY_DMON_MASK) | bits;
	writel(val, p->base + OPHY_DMON);
out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_s5l_usbphy_set_dmon);

static int s5l_hostphy_power_on(struct phy *phy)
{
	struct s5l_usbphy *p = phy_get_drvdata(phy);
	bool lpo_enabled = false, hsic_enabled = false;
	int ret;

	/* The 32 kHz clock first, the way a chip expects its sleep clock
	 * before it is let out of reset.  Optional like hsic-supply. */
	if (!p->lpo_supply) {
		struct regulator *r = devm_regulator_get_optional(p->dev, "lpo");

		if (IS_ERR(r)) {
			if (PTR_ERR(r) == -EPROBE_DEFER)
				return -EPROBE_DEFER;
		} else {
			p->lpo_supply = r;
		}
	}
	if (p->lpo_supply && !p->lpo_supply_on) {
		ret = regulator_enable(p->lpo_supply);
		if (ret)
			return ret;
		p->lpo_supply_on = true;
		lpo_enabled = true;
		msleep(10);
	}

	if (!p->hsic_supply) {
		struct regulator *r = devm_regulator_get_optional(p->dev, "hsic");

		if (IS_ERR(r)) {
			if (PTR_ERR(r) == -EPROBE_DEFER) {
				ret = -EPROBE_DEFER;
				goto err_disable_lpo;
			}
			dev_warn(p->dev, "no hsic-supply (%ld): the HSIC device stays unpowered\n",
				 PTR_ERR(r));
		} else {
			p->hsic_supply = r;
		}
	}
	if (p->hsic_supply && !p->hsic_supply_on) {
		ret = regulator_enable(p->hsic_supply);
		if (ret)
			goto err_disable_lpo;
		/*
		 * iOS can hand the chip over powered, and then the enable
		 * changes nothing and the chip never enumerates.  The PMU
		 * switch does not say what firmware left, so take the supply
		 * down once whatever it was.
		 */
		if (!p->hsic_supply_cycled) {
			ret = regulator_disable(p->hsic_supply);
			if (ret) {
				dev_warn(p->dev, "hsic-supply not cycled: %d\n", ret);
			} else {
				msleep(100);
				ret = regulator_enable(p->hsic_supply);
				if (ret)
					goto err_disable_lpo;
			}
			p->hsic_supply_cycled = true;
		}
		p->hsic_supply_on = true;
		hsic_enabled = true;
		/*
		 * The Wi-Fi chip's boot ROM needs time after REG_ON before its
		 * HSIC port answers.  At probe the EHCI bus comes up later and
		 * gives it that time; at resume the root hub resets the port
		 * right after this, before the chip is listening.
		 */
		msleep(200);
	}

	ret = s5l_pmgr_on(p, p->data->pmgr_usb_ehci);
	if (ret)
		goto err_disable_hsic;
	ret = s5l_pmgr_on(p, p->data->pmgr_usb_ohci0);
	if (ret)
		goto err_disable_hsic;
	if (p->usbcplx)
		writel(readl(p->usbcplx) | USBCPLX_HSIC_EN, p->usbcplx);

	dev_dbg(p->dev, "host PHY on: EHCI=0x%08x OHCI0=0x%08x usb-complex=0x%08x\n",
		readl(p->pmgr + p->data->pmgr_usb_ehci),
		readl(p->pmgr + p->data->pmgr_usb_ohci0),
		p->usbcplx ? readl(p->usbcplx) : 0);
	return 0;

err_disable_hsic:
	if (hsic_enabled) {
		regulator_disable(p->hsic_supply);
		p->hsic_supply_on = false;
	}
err_disable_lpo:
	if (lpo_enabled) {
		regulator_disable(p->lpo_supply);
		p->lpo_supply_on = false;
	}
	return ret;
}

static int s5l_hostphy_power_off(struct phy *phy)
{
	struct s5l_usbphy *p = phy_get_drvdata(phy);

	if (p->hsic_supply_on) {
		regulator_disable(p->hsic_supply);
		p->hsic_supply_on = false;
	}
	if (p->lpo_supply_on) {
		regulator_disable(p->lpo_supply);
		p->lpo_supply_on = false;
	}
	return 0;
}


static int s5l_hostphy_init(struct phy *phy)
{
	struct s5l_usbphy *p = phy_get_drvdata(phy);

	return p->data && p->data->cold_init ? s5l_usbphy_init(phy) : 0;
}

static int s5l_hostphy_exit(struct phy *phy)
{
	struct s5l_usbphy *p = phy_get_drvdata(phy);

	return p->data && p->data->cold_init ? s5l_usbphy_exit(phy) : 0;
}

static const struct phy_ops s5l_hostphy_ops = {
	.init      = s5l_hostphy_init,
	.exit      = s5l_hostphy_exit,
	.power_on  = s5l_hostphy_power_on,
	.power_off = s5l_hostphy_power_off,
	.owner     = THIS_MODULE,
};

/*
 * <&otgphy 2>: OHCI0, EHCI's companion for port 1 (the Lightning port as a
 * host, usb-host on).  It needs the two controllers' PMGR states and nothing
 * of the Wi-Fi chip's: on the host PHY above it would hold that PHY powered,
 * and `wifi reset` -- EHCI unbound and bound again, the host PHY's power_off
 * dropping REG_ON -- would no longer power-cycle the chip.  Nothing is
 * switched off again; the gates stay on as the host PHY leaves them.
 */
static int s5l_ohciphy_power_on(struct phy *phy)
{
	struct s5l_usbphy *p = phy_get_drvdata(phy);
	int ret;

	ret = s5l_pmgr_on(p, p->data->pmgr_usb_ehci);
	if (ret)
		return ret;
	return s5l_pmgr_on(p, p->data->pmgr_usb_ohci0);
}

static const struct phy_ops s5l_ohciphy_ops = {
	.power_on = s5l_ohciphy_power_on,
	.owner    = THIS_MODULE,
};

/*
 * The A5X's second USB complex (iPad3,1: the Wi-Fi's HSIC port), a PHY of
 * its own -- ADT otgphyctrl1 at 0x36800000 -- that iBoot leaves off, with
 * its EHCI at 0x36c00000.  This is what iOS's setPower(1) does, measured on
 * the J1 (docs/research/j1-a5x.md, "Wi-Fi"):
 *
 *   clocks       the PMGR power states USB1-REG (0x3f1010b4, the PHY's
 *                parent: without it the PHY reads bus junk) and USB1-EHCI
 *                (0x3f1010a4), in that order
 *   reg 1        usb1-complex USB_CTL (0x3f109000) = 0x84: HSIC on, no
 *                automatic clock gating
 *   reg 0        the PHY: all resets asserted, the 24 MHz reference and
 *                tuning, then reset bit 1 released and, 1 ms later, bit 3
 *                (port 2)
 *   hsic-supply  the BCM4330's REG_ON (PMU GPIO 3), last; its boot ROM then
 *                connects on port 2 as 0a5c:bd19
 *
 * EHCI's +0xb0, which the hand bring-up also wrote (0x2), is not needed:
 * with it at 0 the chip enumerates and its firmware comes up the same.
 */
#define USB1_CTL_HSIC_ON	0x84
#define USB1_RST_ALL		0x3f
#define USB1_RST_PHY		BIT(1)
#define USB1_RST_PORT2		BIT(3)

struct s5l_usb1phy {
	void __iomem *base;
	void __iomem *ctl;
	struct clk_bulk_data *clks;
	int num_clks;
	struct regulator *hsic_supply;
	bool on;
};

static int s5l_usb1phy_power_on(struct phy *phy)
{
	struct s5l_usb1phy *p = phy_get_drvdata(phy);
	int ret;

	if (p->on)
		return 0;
	ret = clk_bulk_prepare_enable(p->num_clks, p->clks);
	if (ret)
		return ret;

	writel(USB1_CTL_HSIC_ON, p->ctl);
	writel(readl(p->base + ORSTCON) | USB1_RST_ALL, p->base + ORSTCON);
	writel(0x2e0, p->base + OPHYUNK4);
	writel(0x0f, p->base + OPHYPWR);
	writel(0x11, p->base + OPHYCLK);	/* 24 MHz reference */
	writel(0x349, p->base + 0x40);
	writel(0x733, p->base + OPHY_UOTGTUNE2);
	udelay(20);
	writel(readl(p->base + ORSTCON) & ~USB1_RST_PHY, p->base + ORSTCON);
	usleep_range(1000, 1500);
	writel(readl(p->base + ORSTCON) & ~USB1_RST_PORT2, p->base + ORSTCON);

	ret = regulator_enable(p->hsic_supply);
	if (ret) {
		writel(readl(p->base + ORSTCON) | USB1_RST_ALL, p->base + ORSTCON);
		clk_bulk_disable_unprepare(p->num_clks, p->clks);
		return ret;
	}
	p->on = true;
	dev_info(&phy->dev, "usb1 PHY on: PWR=0x%x CLK=0x%x RST=0x%x USB_CTL=0x%x\n",
		 readl(p->base + OPHYPWR), readl(p->base + OPHYCLK),
		 readl(p->base + ORSTCON), readl(p->ctl));
	return 0;
}

static int s5l_usb1phy_power_off(struct phy *phy)
{
	struct s5l_usb1phy *p = phy_get_drvdata(phy);

	if (!p->on)
		return 0;
	regulator_disable(p->hsic_supply);
	writel(readl(p->base + ORSTCON) | USB1_RST_ALL, p->base + ORSTCON);
	clk_bulk_disable_unprepare(p->num_clks, p->clks);
	p->on = false;
	return 0;
}

static const struct phy_ops s5l_usb1phy_ops = {
	.power_on  = s5l_usb1phy_power_on,
	.power_off = s5l_usb1phy_power_off,
	.owner     = THIS_MODULE,
};

static int s5l_usb1phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct s5l_usb1phy *p;
	struct phy *phy;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(p->base))
		return PTR_ERR(p->base);
	p->ctl = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(p->ctl))
		return PTR_ERR(p->ctl);
	p->num_clks = devm_clk_bulk_get_all(dev, &p->clks);
	if (p->num_clks < 0)
		return dev_err_probe(dev, p->num_clks, "power states\n");
	/* The PMU is behind I2C: wait for it.  EHCI waits for this PHY. */
	p->hsic_supply = devm_regulator_get(dev, "hsic");
	if (IS_ERR(p->hsic_supply))
		return dev_err_probe(dev, PTR_ERR(p->hsic_supply), "hsic-supply\n");

	phy = devm_phy_create(dev, NULL, &s5l_usb1phy_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);
	phy_set_drvdata(phy, p);
	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	return PTR_ERR_OR_ZERO(provider);
}

/* <&otgphy 0> is the OTG PHY dwc2 has always had, <&otgphy 1> the host
 * side, <&otgphy 2> OHCI0's gates.  With #phy-cells = <0> there are no args,
 * and that is the OTG PHY. */
static struct phy *s5l_usbphy_xlate(struct device *dev,
				    const struct of_phandle_args *args)
{
	struct s5l_usbphy *p = dev_get_drvdata(dev);
	unsigned int idx = args->args_count ? args->args[0] : 0;

	if (idx >= ARRAY_SIZE(p->phys))
		return ERR_PTR(-EINVAL);
	return p->phys[idx];
}

static int s5l_usbphy_probe(struct platform_device *pdev)
{
	struct s5l_usbphy *p;
	struct phy *phy;
	struct phy_provider *provider;
	int ret;

	if (of_device_is_compatible(pdev->dev.of_node, "apple,s5l8945x-usb1-phy"))
		return s5l_usb1phy_probe(pdev);

	p = devm_kzalloc(&pdev->dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;

	p->dev = &pdev->dev;
	p->data = device_get_match_data(&pdev->dev);
	if (!p->data)
		p->data = &s5l8940x_usbphy_data;
	p->uotgtune1_device = p->data->uotgtune1_device;
	p->uotgtune2_device = p->data->uotgtune2_device ?: OPHY_UOTGTUNE2_DEVICE;
	of_property_read_u32(pdev->dev.of_node, "apple,uotgtune1-device",
			     &p->uotgtune1_device);
	of_property_read_u32(pdev->dev.of_node, "apple,uotgtune2-device",
			     &p->uotgtune2_device);
	mutex_init(&p->lock);
	if (p->data->cold_init) {
		p->refclk = devm_clk_get(&pdev->dev, "ref");
		if (IS_ERR(p->refclk))
			return dev_err_probe(&pdev->dev, PTR_ERR(p->refclk),
					     "failed to get PHY reference clock\n");
	}

	p->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(p->base)) {
		dev_err(&pdev->dev, "failed to ioremap PHY regs\n");
		return PTR_ERR(p->base);
	}

	p->pmgr = devm_ioremap(&pdev->dev, PMGR_BASE, 0x2000);
	if (!p->pmgr) {
		dev_err(&pdev->dev, "failed to ioremap PMGR\n");
		return -ENOMEM;
	}

	ret = s5l_usbphy_hold_gates(p);
	if (ret)
		return ret;

	/* usb-complex, for the HSIC enable bit: optional, the second reg. */
	if (platform_get_resource(pdev, IORESOURCE_MEM, 1)) {
		p->usbcplx = devm_platform_ioremap_resource(pdev, 1);
		if (IS_ERR(p->usbcplx))
			p->usbcplx = NULL;
	}
	platform_set_drvdata(pdev, p);

	p->have_tunes =
		!of_property_read_u32_array(pdev->dev.of_node, "apple,tune-host",
					    p->tune_host, 2) &&
		!of_property_read_u32_array(pdev->dev.of_node, "apple,tune-device",
					    p->tune_device, 2);

	phy = devm_phy_create(&pdev->dev, NULL, &s5l_usbphy_ops);
	if (IS_ERR(phy)) {
		dev_err(&pdev->dev, "failed to create PHY\n");
		return PTR_ERR(phy);
	}
	phy_set_drvdata(phy, p);
	p->phys[0] = phy;

	phy = devm_phy_create(&pdev->dev, NULL, &s5l_hostphy_ops);
	if (IS_ERR(phy)) {
		dev_err(&pdev->dev, "failed to create host PHY\n");
		return PTR_ERR(phy);
	}
	phy_set_drvdata(phy, p);
	p->phys[1] = phy;

	phy = devm_phy_create(&pdev->dev, NULL, &s5l_ohciphy_ops);
	if (IS_ERR(phy)) {
		dev_err(&pdev->dev, "failed to create OHCI PHY\n");
		return PTR_ERR(phy);
	}
	phy_set_drvdata(phy, p);
	p->phys[2] = phy;

	provider = devm_of_phy_provider_register(&pdev->dev, s5l_usbphy_xlate);
	if (IS_ERR(provider))
		return PTR_ERR(provider);

	if (p->usbcplx) {
		int ret = device_create_file(&pdev->dev, &dev_attr_otg_role);

		if (ret)
			dev_warn(&pdev->dev, "no otg_role (%d)\n", ret);
	}

	return 0;
}

static const struct of_device_id s5l_usbphy_of_match[] = {
	{ .compatible = "apple,s5l8950x-otgphy", .data = &s5l8950x_usbphy_data },
	{ .compatible = "apple,s5l8955x-otgphy", .data = &s5l8955x_usbphy_data },
	{ .compatible = "apple,s5l8945x-otgphy", .data = &s5l8945x_usbphy_data },
	{ .compatible = "apple,s5l8942x-otgphy", .data = &s5l8942x_usbphy_data },
	{ .compatible = "apple,s5l8940x-otgphy", .data = &s5l8940x_usbphy_data },
	{ .compatible = "apple,s5l8930x-otgphy", .data = &s5l8940x_usbphy_data },
	{ .compatible = "apple,s5l8945x-usb1-phy" },
	{ },
};
MODULE_DEVICE_TABLE(of, s5l_usbphy_of_match);

static struct platform_driver s5l_usbphy_driver = {
	.probe  = s5l_usbphy_probe,
	.driver = {
		.name           = "phy-apple-s5l-usb",
		.of_match_table = s5l_usbphy_of_match,
	},
};
module_platform_driver(s5l_usbphy_driver);

MODULE_DESCRIPTION("Apple S5L USB PHY driver");
MODULE_LICENSE("GPL v2");
