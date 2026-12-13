// SPDX-License-Identifier: GPL-2.0-only
/*
 * Shared ESP32-P4 MIPI CSI/DSI resources: the LDO3 PHY rail and VDMA.
 *
 * TRM ch.16 PMU_EXT_LDO_P1_0P2A_REG: LDO3 (logical unit 2) feeds
 * VDD_MIPI_DPHY at 2.5 V. Use the same eFuse calibration and inrush
 * sequence as ESP-IDF esp_ldo channel 3. TRM ch.7 VDMA: controller
 * reset and global enable are separate from each consumer's channel.
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/limits.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/soc/espressif/esp32p4-mipi.h>

#define P4_MIPI_COMPAT			"espressif,esp32p4-mipi-fabric"
#define P4_VDMA_CFG			0x10
#define P4_VDMA_CHEN			0x18
#define P4_VDMA_CH_ACTIVE		GENMASK(3, 0)
#define P4_VDMA_EN			BIT(0)
#define P4_VDMA_INT_EN			BIT(1)
#define P4_VDMA_RESET			0x58
#define P4_VDMA_RESET_REQ		BIT(0)

#define P4_LDO_TIEH_SEL			GENMASK(11, 9)
#define P4_LDO_XPD			BIT(8)
#define P4_LDO_FORCE_TIEH		BIT(7)
#define P4_LDO_TIEH			BIT(14)
#define P4_LDO_MUL			GENMASK(25, 23)
#define P4_LDO_VDET			BIT(26)
#define P4_LDO_CUR_LIM			BIT(27)
#define P4_LDO_DREF			GENMASK(31, 28)

struct p4_mipi_fabric {
	struct device *dev;
	void __iomem *vdma;
	void __iomem *ldo;
	void __iomem *cal;
	struct clk *clk;
	struct reset_control *reset;
	struct mutex lock;
	unsigned int users;
	bool enabled;
};

static void p4_mipi_update(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

static void p4_mipi_ldo_on(struct p4_mipi_fabric *mipi)
{
	u32 sys2 = readl(mipi->cal), sys3 = readl(mipi->cal + 4);
	int k = 1000, vos = 0, c = 1000;
	int best = INT_MAX;
	unsigned int dref, mul, best_dref = 0, best_mul = 0;

	if (FIELD_GET(GENMASK(12, 11), sys2)) {
		u32 ek = FIELD_GET(GENMASK(13, 6), sys3);
		u32 evos = FIELD_GET(GENMASK(19, 14), sys3);
		u32 ec = FIELD_GET(GENMASK(25, 20), sys3);

		if (ek)
			k = 975 + (ek & BIT(7) ? -(int)(ek & 0x7f) : (int)ek);
		if (evos)
			vos = -3 + (evos & BIT(5) ? -(int)(evos & 0x1f) :
				    (int)evos);
		if (ec)
			c = 990 + (ec & BIT(5) ? -(int)(ec & 0x1f) : (int)ec);
	}

	for (dref = 0; dref < 16; dref++) {
		int vref = dref < 9 ? 10 + dref : 20 + (dref - 9) * 2;

		for (mul = 0; mul < 8; mul++) {
			int vout = (vref * k + 20 * vos) * (4000 + (int)mul * c);
			int delta = abs(2500 * 80000 - vout);

			if (delta < best) {
				best = delta;
				best_dref = dref;
				best_mul = mul;
			}
		}
	}
	p4_mipi_update(mipi->ldo + 4, P4_LDO_CUR_LIM, P4_LDO_CUR_LIM);
	p4_mipi_update(mipi->ldo + 4, P4_LDO_DREF | P4_LDO_MUL | P4_LDO_VDET,
		       FIELD_PREP(P4_LDO_DREF, best_dref) |
		       FIELD_PREP(P4_LDO_MUL, best_mul) | P4_LDO_VDET);
	p4_mipi_update(mipi->ldo, P4_LDO_TIEH | P4_LDO_TIEH_SEL |
		       P4_LDO_FORCE_TIEH, P4_LDO_FORCE_TIEH);
	p4_mipi_update(mipi->ldo, P4_LDO_XPD, P4_LDO_XPD);
	p4_mipi_update(mipi->ldo + 4, P4_LDO_CUR_LIM, 0);
	dev_info(mipi->dev, "MIPI PHY rail 2500 mV (dref=%u mul=%u)\n",
		 best_dref, best_mul);
}

static void p4_mipi_disable(struct p4_mipi_fabric *mipi)
{
	writel(0, mipi->vdma + P4_VDMA_CFG);
	p4_mipi_update(mipi->ldo, P4_LDO_XPD, 0);
	clk_disable_unprepare(mipi->clk);
	mipi->enabled = false;
}

static int p4_mipi_get(struct p4_mipi_fabric *mipi)
{
	u32 val;
	int ret = 0;

	mutex_lock(&mipi->lock);
	if (mipi->enabled)
		goto incref;

	ret = clk_prepare_enable(mipi->clk);
	if (ret)
		goto unlock;
	/* Never reset a VDMA channel left running by another owner. */
	if (readl(mipi->vdma + P4_VDMA_CHEN) & P4_VDMA_CH_ACTIVE) {
		ret = -EBUSY;
		goto disable_clk;
	}
	ret = reset_control_reset(mipi->reset);
	if (ret)
		goto disable_clk;
	writel(P4_VDMA_RESET_REQ, mipi->vdma + P4_VDMA_RESET);
	ret = readl_poll_timeout(mipi->vdma + P4_VDMA_RESET, val,
				 !(val & P4_VDMA_RESET_REQ), 1, 1000);
	if (ret)
		goto disable_clk;

	p4_mipi_ldo_on(mipi);
	writel(P4_VDMA_EN | P4_VDMA_INT_EN, mipi->vdma + P4_VDMA_CFG);
	mipi->enabled = true;
incref:
	mipi->users++;
	goto unlock;
disable_clk:
	clk_disable_unprepare(mipi->clk);
unlock:
	mutex_unlock(&mipi->lock);
	return ret;
}

static void p4_mipi_put(void *data)
{
	struct p4_mipi_fabric *mipi = data;

	mutex_lock(&mipi->lock);
	if (!--mipi->users) {
		if (readl(mipi->vdma + P4_VDMA_CHEN) & P4_VDMA_CH_ACTIVE)
			dev_warn(mipi->dev, "VDMA busy on last put; leaving fabric powered\n");
		else
			p4_mipi_disable(mipi);
	}
	mutex_unlock(&mipi->lock);
}

int devm_esp32p4_mipi_fabric_get(struct device *consumer)
{
	struct p4_mipi_fabric *mipi;
	struct platform_device *supplier;
	struct device_node *np;
	int ret = -EPROBE_DEFER;

	np = of_parse_phandle(consumer->of_node, "espressif,mipi-supplier", 0);
	if (!np)
		return -ENOENT;
	if (!of_device_is_compatible(np, P4_MIPI_COMPAT)) {
		of_node_put(np);
		return -ENOENT;
	}
	supplier = of_find_device_by_node(np);
	of_node_put(np);
	if (!supplier)
		return -EPROBE_DEFER;
	if (!device_trylock(&supplier->dev))
		goto put;
	if (!device_is_bound(&supplier->dev))
		goto unlock;
	mipi = platform_get_drvdata(supplier);
	if (!device_link_add(consumer, &supplier->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		goto unlock;
	ret = p4_mipi_get(mipi);
	if (!ret)
		ret = devm_add_action_or_reset(consumer, p4_mipi_put, mipi);
unlock:
	device_unlock(&supplier->dev);
put:
	put_device(&supplier->dev);
	return ret;
}

static int p4_mipi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct p4_mipi_fabric *mipi;
	struct resource *cal;

	mipi = devm_kzalloc(dev, sizeof(*mipi), GFP_KERNEL);
	if (!mipi)
		return -ENOMEM;
	mipi->dev = dev;
	mutex_init(&mipi->lock);
	mipi->vdma = devm_platform_ioremap_resource_byname(pdev, "vdma");
	if (IS_ERR(mipi->vdma))
		return PTR_ERR(mipi->vdma);
	mipi->ldo = devm_platform_ioremap_resource_byname(pdev, "ldo");
	if (IS_ERR(mipi->ldo))
		return PTR_ERR(mipi->ldo);
	/* The NVMEM driver may also map this read-only eFuse range. */
	cal = platform_get_resource_byname(pdev, IORESOURCE_MEM, "efuse-cal");
	if (!cal || resource_size(cal) < 8)
		return -EINVAL;
	mipi->cal = devm_ioremap(dev, cal->start, 8);
	if (!mipi->cal)
		return -ENOMEM;
	mipi->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(mipi->clk))
		return dev_err_probe(dev, PTR_ERR(mipi->clk), "VDMA clock\n");
	mipi->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(mipi->reset))
		return dev_err_probe(dev, PTR_ERR(mipi->reset), "VDMA reset\n");

	platform_set_drvdata(pdev, mipi);
	dev_info(dev, "shared MIPI CSI/DSI resources ready\n");
	return 0;
}

static const struct of_device_id p4_mipi_of_match[] = {
	{ .compatible = P4_MIPI_COMPAT },
	{}
};

static struct platform_driver p4_mipi_driver = {
	.probe = p4_mipi_probe,
	.driver = {
		.name = "esp32p4-mipi-fabric",
		.of_match_table = p4_mipi_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(p4_mipi_driver);
