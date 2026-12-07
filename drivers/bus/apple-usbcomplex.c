// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Apple USB Complex
 *
 * Copyright (C) 2025 Nick Chan
 */

#include <linux/clk.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_platform.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>

/* S5L8960X remap registers */
#define USBX_REMAP_EN_S5L8960X		BIT(8)
#define USBX_REMAP_VAL_MASK_S5L8960X 	GENMASK(3, 0)
#define USBX_USBDEV_REMAP_S5L8960X	0x1c
#define USBX_EHCI0_REMAP_S5L8960X	0x3c
#define USBX_OHCI0_REMAP_S5L8960X	0x5c
#define USBX_EHCI1_REMAP_S5L8960X	0x7c
/* T7000/S8000/S8003 only, ignored by other hardware */
#define USBX_EHCI2_REMAP_T7000		0x9c

/* T8011/T8015 remap register values */
#define USBX_CTL_T8011			0x00
#define USBX_CTL_EN_T8011		BIT(0)
#define USBX_REMAP_EN1_T8011		BIT(24)
#define USBX_REMAP_EN2_T8011		BIT(25)
#define USBX_REMAP_VAL_MASK1_T8011	GENMASK(3, 0)
#define USBX_REMAP_VAL_MASK2_T8011	GENMASK(7, 4)
#define USBX_REMAP_VAL_SHIFT1_T8011	0
#define USBX_REMAP_VAL_SHIFT2_T8011	4
#define USBX_REMAP_FIELDS_T8011		(USBX_REMAP_EN1_T8011 | \
					 USBX_REMAP_EN2_T8011 | \
					 USBX_REMAP_VAL_MASK1_T8011 | \
					 USBX_REMAP_VAL_MASK2_T8011)
#define USBX_CTL_MODE_MASK_T8011	GENMASK(2, 0)

/* T8011 remap registers */
#define USBX_USB3DEV_REMAP_CTL_T8011	0x18
#define USBX_USB2DEV_REMAP_CTL_T8011	0x24
#define USBX_EHCI_REMAP_CTL_T8011	0x14 /* 0x74 */
#define USBX_XHCI_REMAP_CTL_T8011	0x24 /* 0x84 */

/* T8015 remap registers */
#define USBX_EHCI0_REMAP_CTL_T8015	0x18
#define USBX_OHCI0_REMAP_CTL_T8015	0x28
#define USBX_EHCI1_REMAP_CTL_T8015	0x38
#define USBX_USBDEV_REMAP_CTL_T8015	0x48

/* T8020 remap registers, as listed by the ADT's usb_widget_with_mask */
#define USBX_REMAP0_CTL_T8020		0x28
#define USBX_REMAP1_CTL_T8020		0x38
#define USBX_REMAP2_CTL_T8020		0x48
/* Address bits iOS programs on T8020, whose DMA goes through a DART */
#define USBX_IOMMU_HI_BITS_T8020	0x8

#define USBX_REMAP_ADDR_MASK		GENMASK(35, 32)

struct apple_usbcomplex_hw {
	u32 remap_regs[5];
	u32 hi_remap_regs[2];
	/* If nonzero, only these bits of each remap register are updated. */
	u32 remap_mask;
	/*
	 * Behind an IOMMU the node has no dma-ranges; program these address
	 * bits instead.
	 */
	u32 iommu_hi_bits;
	bool behind_iommu;
	/* Program the remap registers before enabling the complex. */
	bool enable_after_remap;
	u32 (*remap_reg_value)(u32 hi_bits);
	void (*enable)(void __iomem *base);
};

struct apple_usbcomplex {
	void __iomem *base;
	void __iomem *hi_remap_regs;
	struct clk_bulk_data *clks;
	const struct apple_usbcomplex_hw *hw;
	u32 hi_bits;
	int num_clks;
	bool initialized;
};

static u32 apple_usbcomplex_remap_reg_value_s5l8960x(u32 hi_bits)
{
	return (hi_bits & USBX_REMAP_VAL_MASK_S5L8960X) | USBX_REMAP_EN_S5L8960X;
}

static u32 apple_usbcomplex_remap_reg_value_t8011(u32 hi_bits)
{
	return ((hi_bits << USBX_REMAP_VAL_SHIFT1_T8011) & USBX_REMAP_VAL_MASK1_T8011)
		| ((hi_bits << USBX_REMAP_VAL_SHIFT2_T8011) & USBX_REMAP_VAL_MASK2_T8011)
		| USBX_REMAP_EN1_T8011 | USBX_REMAP_EN2_T8011;
}

static bool apple_usbcomplex_is_initialized(struct apple_usbcomplex *complex)
{
	if (complex->hw->enable)
		return readl(complex->base + USBX_CTL_T8011) & USBX_CTL_EN_T8011;

	return readl(complex->base + complex->hw->remap_regs[0]) ==
	       complex->hw->remap_reg_value(complex->hi_bits);
}

static void apple_usbcomplex_enable_t8011(void __iomem *base)
{
	writel(USBX_CTL_EN_T8011, base + USBX_CTL_T8011);
}

/* T8020 keeps the upper bits of USBX_CTL, as iOS does. */
static void apple_usbcomplex_enable_t8020(void __iomem *base)
{
	u32 val = readl(base + USBX_CTL_T8011);

	val &= ~USBX_CTL_MODE_MASK_T8011;
	writel(val | USBX_CTL_EN_T8011, base + USBX_CTL_T8011);
}

static void apple_usbcomplex_init(struct apple_usbcomplex *complex)
{
	const struct apple_usbcomplex_hw *hw = complex->hw;
	u32 remap_val = hw->remap_reg_value(complex->hi_bits);
	unsigned int i;

	if (hw->enable && !hw->enable_after_remap)
		hw->enable(complex->base);

	for (i = 0; i < ARRAY_SIZE(hw->remap_regs); i++) {
		u32 reg = hw->remap_regs[i];
		u32 val = remap_val;

		if (!reg)
			continue;
		if (hw->remap_mask)
			val |= readl(complex->base + reg) & ~hw->remap_mask;
		writel(val, complex->base + reg);
	}

	if (!complex->hi_remap_regs)
		goto out;

	for (i = 0; i < ARRAY_SIZE(complex->hw->hi_remap_regs); i++) {
		u32 reg = complex->hw->hi_remap_regs[i];

		if (reg)
			writel(remap_val, complex->hi_remap_regs + reg);
	}
out:
	if (hw->enable && hw->enable_after_remap)
		hw->enable(complex->base);

	complex->initialized = true;
}

static void apple_usbcomplex_pm_put(void *data)
{
	pm_runtime_put_sync(data);
}

static void apple_usbcomplex_clk_disable(void *data)
{
	struct apple_usbcomplex *complex = data;

	clk_bulk_disable_unprepare(complex->num_clks, complex->clks);
}

static int apple_usbcomplex_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct resource *res;
	struct of_range_parser parser;
	struct of_range range;
	struct apple_usbcomplex *complex;
	int ret;

	complex = devm_kzalloc(dev, sizeof(*complex), GFP_KERNEL);
	if (!complex)
		return -ENOMEM;

	complex->hw = of_device_get_match_data(dev);
	if (!complex->hw)
		return -ENODEV;

	ret = of_dma_range_parser_init(&parser, np);
	if (ret == -ENOENT && complex->hw->behind_iommu) {
		/* An IOMMU translates; program the address bits iOS uses. */
		complex->hi_bits = complex->hw->iommu_hi_bits;
	} else if (ret < 0) {
		return ret;
	} else {
		ret = -EINVAL;
		for_each_of_range(&parser, &range) {
			if (range.size != BIT(32) || range.cpu_addr & U32_MAX ||
			    range.bus_addr != 0)
				return -EINVAL;

			complex->hi_bits = FIELD_GET(USBX_REMAP_ADDR_MASK,
						     range.cpu_addr);
			ret = 0;
			break;
		}
		if (ret)
			return ret;
	}

	complex->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(complex->base))
		return PTR_ERR(complex->base);
	if (complex->hw->hi_remap_regs[0]) {
		complex->hi_remap_regs = devm_platform_get_and_ioremap_resource(pdev, 1, &res);
		if (IS_ERR(complex->hi_remap_regs))
			return PTR_ERR(complex->hi_remap_regs);
	}

	complex->num_clks = devm_clk_bulk_get_all(dev, &complex->clks);
	if (complex->num_clks < 0)
		return dev_err_probe(dev, complex->num_clks, "failed to get clocks\n");

	dev_set_drvdata(dev, complex);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, apple_usbcomplex_pm_put, dev);
	if (ret)
		return ret;

	if (!IS_ENABLED(CONFIG_PM)) {
		ret = clk_bulk_prepare_enable(complex->num_clks, complex->clks);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(dev, apple_usbcomplex_clk_disable, complex);
		if (ret)
			return ret;
		apple_usbcomplex_init(complex);
	}

	return devm_of_platform_populate(dev);
}

static int apple_usbcomplex_runtime_suspend(struct device *dev)
{
	struct apple_usbcomplex *complex = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(complex->num_clks, complex->clks);

	return 0;
}

static int apple_usbcomplex_runtime_resume(struct device *dev)
{
	struct apple_usbcomplex *complex = dev_get_drvdata(dev);
	int ret;

	ret = clk_bulk_prepare_enable(complex->num_clks, complex->clks);
	if (ret) {
		dev_err(dev, "failed to enable clocks: %d\n", ret);
		return ret;
	}

	if (!complex->initialized || !apple_usbcomplex_is_initialized(complex))
		apple_usbcomplex_init(complex);

	return 0;
}

static const struct dev_pm_ops apple_usbcomplex_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
	RUNTIME_PM_OPS(apple_usbcomplex_runtime_suspend,
		       apple_usbcomplex_runtime_resume, NULL)
};

static const struct apple_usbcomplex_hw s5l8960x_usbcomplex = {
	.remap_regs = {
	  USBX_USBDEV_REMAP_S5L8960X,
	  USBX_EHCI0_REMAP_S5L8960X,
	  USBX_OHCI0_REMAP_S5L8960X,
	  USBX_EHCI1_REMAP_S5L8960X,
	  USBX_EHCI2_REMAP_T7000
	},
	.remap_reg_value = &apple_usbcomplex_remap_reg_value_s5l8960x,
};

static const struct apple_usbcomplex_hw t8011_usbcomplex = {
	.remap_regs = {
	  USBX_USB3DEV_REMAP_CTL_T8011,
	  USBX_USB2DEV_REMAP_CTL_T8011
	},
	.hi_remap_regs = {
	  USBX_EHCI_REMAP_CTL_T8011,
	  USBX_XHCI_REMAP_CTL_T8011
	},
	.remap_reg_value = &apple_usbcomplex_remap_reg_value_t8011,
	.enable = apple_usbcomplex_enable_t8011,
};

static const struct apple_usbcomplex_hw t8015_usbcomplex = {
	.remap_regs = {
	  USBX_EHCI0_REMAP_CTL_T8015,
	  USBX_OHCI0_REMAP_CTL_T8015,
	  USBX_EHCI1_REMAP_CTL_T8015,
	  USBX_USBDEV_REMAP_CTL_T8015
	},
	.remap_reg_value = &apple_usbcomplex_remap_reg_value_t8011,
	.enable = apple_usbcomplex_enable_t8011,
};

static const struct apple_usbcomplex_hw t8020_usbcomplex = {
	.remap_regs = {
	  USBX_REMAP0_CTL_T8020,
	  USBX_REMAP1_CTL_T8020,
	  USBX_REMAP2_CTL_T8020
	},
	.remap_mask = USBX_REMAP_FIELDS_T8011,
	.behind_iommu = true,
	.iommu_hi_bits = USBX_IOMMU_HI_BITS_T8020,
	.enable_after_remap = true,
	.remap_reg_value = &apple_usbcomplex_remap_reg_value_t8011,
	.enable = apple_usbcomplex_enable_t8020,
};

static const struct of_device_id apple_usbcomplex_of_match[] = {
	{ .compatible = "apple,s5l8960x-usb-complex", .data = &s5l8960x_usbcomplex },
	{ .compatible = "apple,t8011-usb-complex", .data = &t8011_usbcomplex },
	{ .compatible = "apple,t8015-usb-complex", .data = &t8015_usbcomplex },
	{ .compatible = "apple,t8020-usb-complex", .data = &t8020_usbcomplex },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, apple_usbcomplex_of_match);

static struct platform_driver apple_usbcomplex_driver = {
	.probe = apple_usbcomplex_probe,
	.driver = {
		.name = "apple-usb-complex",
		.of_match_table = apple_usbcomplex_of_match,
		.pm = pm_ptr(&apple_usbcomplex_pm_ops),
	},
};

module_platform_driver(apple_usbcomplex_driver);

MODULE_DESCRIPTION("Apple USB Complex Remapper");
MODULE_AUTHOR("Nick Chan <towinchenmi@gmail.com>");
