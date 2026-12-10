// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Synopsys DesignWare Multimedia Card Interface driver
 *
 * Copyright (C) 2009 NXP Semiconductors
 * Copyright (C) 2009, 2010 Imagination Technologies Ltd.
 */

#include <linux/err.h>
#include <linux/bitfield.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/mfd/altera-sysmgr.h>
#include <linux/regmap.h>

#include "dw_mmc.h"
#include "dw_mmc-pltfm.h"

#define SOCFPGA_DW_MMC_CLK_PHASE_STEP	45
#define SYSMGR_SDMMC_CTRL_SET(smplsel, drvsel, reg_shift) \
	((((smplsel) & 0x7) << reg_shift) | (((drvsel) & 0x7) << 0))

#define ESP32S31_SDMMC_DLL_CLK_CONF	0x808
#define ESP32S31_SDMMC_DLL_CLK_EN	GENMASK(2, 0)
#define ESP32S31_SDMMC_SAMPLE_PHASE	GENMASK(20, 15)
#define ESP32S31_SDMMC_TAPS		64
#define ESP32S31_SDMMC_ALL_INT_CLR	0x1ffff

int dw_mci_pltfm_register(struct platform_device *pdev,
			  const struct dw_mci_drv_data *drv_data)
{
	struct dw_mci *host;
	struct resource	*regs;

	host = devm_kzalloc(&pdev->dev, sizeof(struct dw_mci), GFP_KERNEL);
	if (!host)
		return -ENOMEM;

	host->irq = platform_get_irq(pdev, 0);
	if (host->irq < 0)
		return host->irq;

	host->drv_data = drv_data;
	host->dev = &pdev->dev;
	host->irq_flags = 0;
	host->pdata = pdev->dev.platform_data;

	host->regs = devm_platform_get_and_ioremap_resource(pdev, 0, &regs);
	if (IS_ERR(host->regs))
		return PTR_ERR(host->regs);

	/* Get registers' physical base address */
	host->phy_regs = regs->start;

	platform_set_drvdata(pdev, host);
	return dw_mci_probe(host);
}
EXPORT_SYMBOL_GPL(dw_mci_pltfm_register);

const struct dev_pm_ops dw_mci_pltfm_pmops = {
	SET_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				pm_runtime_force_resume)
	SET_RUNTIME_PM_OPS(dw_mci_runtime_suspend,
			   dw_mci_runtime_resume,
			   NULL)
};
EXPORT_SYMBOL_GPL(dw_mci_pltfm_pmops);

static int dw_mci_espressif_slots_init(struct dw_mci *host)
{
	u32 slot_id = 0;
	u32 num_slots = 1;

	of_property_read_u32(host->dev->of_node, "espressif,slot-id", &slot_id);
	of_property_read_u32(host->dev->of_node, "espressif,num-slots", &num_slots);
	if (slot_id > 1)
		return dev_err_probe(host->dev, -EINVAL,
				     "invalid physical slot %u\n", slot_id);
	if (!num_slots || num_slots > 2 || slot_id + num_slots > 2)
		return dev_err_probe(host->dev, -EINVAL,
				     "invalid slot range %u+%u\n",
				     slot_id, num_slots);
	host->slot_id = slot_id;
	host->num_slots = num_slots;

	return 0;
}

static int dw_mci_esp32s31_priv_init(struct dw_mci *host)
{
	int ret = dw_mci_espressif_slots_init(host);

	if (ret)
		return ret;
	host->quirks |= DW_MMC_QUIRK_IDMAC_DESC_NONCOHERENT |
			DW_MMC_QUIRK_LOST_IRQ_POLL | DW_MMC_QUIRK_IDMAC_SHORT_SCR;
	return 0;
}

static void dw_mci_esp32p4_remove_slot_device(void *data)
{
	of_platform_device_destroy(data, NULL);
}

/*
 * TRM ch.59 SD/MMC Host Controller - the two card buses share the controller
 * and IDMAC, while the MMC core owns a separate regulator and power sequence
 * for each physical slot.
 */
static struct device *dw_mci_esp32p4_slot_device(struct dw_mci *host,
					       unsigned int slot)
{
	struct device_node *np = host->dev->of_node;
	struct platform_device *pdev;
	char name[48];
	u32 reg;
	int ret;

	for_each_available_child_of_node_scoped(np, child) {
		if (of_property_read_u32(child, "reg", &reg) || reg != slot)
			continue;

		snprintf(name, sizeof(name), "%s.slot%u", dev_name(host->dev), slot);
		pdev = of_platform_device_create(child, name, host->dev);
		if (!pdev)
			return ERR_PTR(-ENODEV);
		ret = devm_add_action_or_reset(host->dev,
					      dw_mci_esp32p4_remove_slot_device,
					      &pdev->dev);
		return ret ? ERR_PTR(ret) : &pdev->dev;
	}

	/* Keep the single-slot DT ABI with properties on the controller. */
	if (host->num_slots == 1)
		return host->dev;
	return ERR_PTR(dev_err_probe(host->dev, -EINVAL,
				      "missing node for physical slot %u\n", slot));
}

static int dw_mci_esp32p4_priv_init(struct dw_mci *host)
{
	int ret = dw_mci_espressif_slots_init(host);

	if (ret)
		return ret;

	host->quirks |= DW_MMC_QUIRK_SDIO_EDGE_IRQ | DW_MMC_QUIRK_ESP32P4_PROFILE |
			DW_MMC_QUIRK_IDMAC_SHORT_SCR;
	return 0;
}

static const struct dw_mci_drv_data esp32p4_drv_data = {
	.init = dw_mci_esp32p4_priv_init,
	.slot_device = dw_mci_esp32p4_slot_device,
};

static void dw_mci_esp32s31_set_sample_tap(struct dw_mci *host,
					   unsigned int tap)
{
	u32 val = readl(host->regs + ESP32S31_SDMMC_DLL_CLK_CONF);

	val &= ~ESP32S31_SDMMC_SAMPLE_PHASE;
	val |= FIELD_PREP(ESP32S31_SDMMC_SAMPLE_PHASE, tap) |
	       ESP32S31_SDMMC_DLL_CLK_EN;
	writel(val, host->regs + ESP32S31_SDMMC_DLL_CLK_CONF);
}

static int dw_mci_esp32s31_execute_tuning(struct dw_mci_slot *slot,
					  u32 opcode)
{
	struct dw_mci *host = slot->host;
	u64 good = 0;
	unsigned int best_len = 0, best_end = 0, len = 0;
	unsigned int tap, best;

	for (tap = 0; tap < ESP32S31_SDMMC_TAPS; tap++) {
		dw_mci_esp32s31_set_sample_tap(host, tap);
		mci_writel(host, RINTSTS, ESP32S31_SDMMC_ALL_INT_CLR);
		if (!mmc_send_tuning(slot->mmc, opcode, NULL))
			good |= BIT_ULL(tap);
	}
	if (!good)
		return dev_err_probe(host->dev, -EIO,
				     "no valid SDMMC sampling tap\n");

	/* Find the middle of the longest valid window, including wraparound. */
	for (tap = 0; tap < ESP32S31_SDMMC_TAPS * 2; tap++) {
		if (good & BIT_ULL(tap % ESP32S31_SDMMC_TAPS)) {
			if (len < ESP32S31_SDMMC_TAPS)
				len++;
			if (len > best_len) {
				best_len = len;
				best_end = tap;
			}
		} else {
			len = 0;
		}
	}
	best = (best_end + ESP32S31_SDMMC_TAPS - best_len / 2) %
		ESP32S31_SDMMC_TAPS;
	dw_mci_esp32s31_set_sample_tap(host, best);
	mci_writel(host, RINTSTS, ESP32S31_SDMMC_ALL_INT_CLR);
	dev_info(host->dev, "SDMMC tuning selected tap %u from %u-tap window\n",
		 best, best_len);
	return 0;
}

static const struct dw_mci_drv_data esp32s31_drv_data = {
	.init		= dw_mci_esp32s31_priv_init,
	.execute_tuning = dw_mci_esp32s31_execute_tuning,
};

static int dw_mci_socfpga_priv_init(struct dw_mci *host)
{
	struct device_node *np = host->dev->of_node;
	struct regmap *sys_mgr_base_addr;
	u32 clk_phase[2] = {0}, reg_offset, reg_shift;
	int i, rc, hs_timing;

	rc = of_property_read_variable_u32_array(np, "clk-phase-sd-hs", &clk_phase[0], 2, 0);
	if (rc < 0)
		return 0;

	sys_mgr_base_addr = altr_sysmgr_regmap_lookup_by_phandle(np, "altr,sysmgr-syscon");
	if (IS_ERR(sys_mgr_base_addr)) {
		dev_warn(host->dev, "clk-phase-sd-hs was specified, but failed to find altr,sys-mgr regmap!\n");
		return 0;
	}

	of_property_read_u32_index(np, "altr,sysmgr-syscon", 1, &reg_offset);
	of_property_read_u32_index(np, "altr,sysmgr-syscon", 2, &reg_shift);

	for (i = 0; i < ARRAY_SIZE(clk_phase); i++)
		clk_phase[i] /= SOCFPGA_DW_MMC_CLK_PHASE_STEP;

	hs_timing = SYSMGR_SDMMC_CTRL_SET(clk_phase[0], clk_phase[1], reg_shift);
	regmap_write(sys_mgr_base_addr, reg_offset, hs_timing);

	return 0;
}

static const struct dw_mci_drv_data socfpga_drv_data = {
	.init		= dw_mci_socfpga_priv_init,
};

static const struct of_device_id dw_mci_pltfm_match[] = {
	{ .compatible = "espressif,esp32s31-dw-mshc", .data = &esp32s31_drv_data, },
	{ .compatible = "espressif,esp32p4-dw-mshc", .data = &esp32p4_drv_data, },
	{ .compatible = "snps,dw-mshc", },
	{ .compatible = "altr,socfpga-dw-mshc", .data = &socfpga_drv_data, },
	{ .compatible = "img,pistachio-dw-mshc", },
	{},
};
MODULE_DEVICE_TABLE(of, dw_mci_pltfm_match);

static int dw_mci_pltfm_probe(struct platform_device *pdev)
{
	const struct dw_mci_drv_data *drv_data = NULL;
	const struct of_device_id *match;

	if (pdev->dev.of_node) {
		match = of_match_node(dw_mci_pltfm_match, pdev->dev.of_node);
		drv_data = match->data;
	}

	return dw_mci_pltfm_register(pdev, drv_data);
}

void dw_mci_pltfm_remove(struct platform_device *pdev)
{
	struct dw_mci *host = platform_get_drvdata(pdev);

	dw_mci_remove(host);
}
EXPORT_SYMBOL_GPL(dw_mci_pltfm_remove);

static struct platform_driver dw_mci_pltfm_driver = {
	.probe		= dw_mci_pltfm_probe,
	.remove		= dw_mci_pltfm_remove,
	.driver		= {
		.name		= "dw_mmc",
		.probe_type	= PROBE_PREFER_ASYNCHRONOUS,
		.of_match_table	= dw_mci_pltfm_match,
		.pm		= &dw_mci_pltfm_pmops,
	},
};

module_platform_driver(dw_mci_pltfm_driver);

MODULE_DESCRIPTION("DW Multimedia Card Interface driver");
MODULE_AUTHOR("NXP Semiconductor VietNam");
MODULE_AUTHOR("Imagination Technologies Ltd");
MODULE_LICENSE("GPL v2");
