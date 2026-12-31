// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Espressif ESP32-P4 / ESP32-S31 Specific Extensions for Synopsys DW MCI
 */

#include <linux/bitfield.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>

#include "dw_mmc.h"
#include "dw_mmc-pltfm.h"

#define ESP32S31_SDMMC_DLL_CLK_CONF	0x808
#define ESP32S31_SDMMC_DLL_CLK_EN	GENMASK(2, 0)
#define ESP32S31_SDMMC_SAMPLE_PHASE	GENMASK(20, 15)
#define ESP32S31_SDMMC_TAPS		64
#define ESP32S31_SDMMC_ALL_INT_CLR	0x1ffff
#define ESP32P4_SDMMC_MAX_SEGS		64

static int dw_mci_espressif_slots_init(struct dw_mci *host)
{
	u32 slot_id = 0;
	u32 num_slots = 1;

	of_property_read_u32(host->dev->of_node, "espressif,slot-id", &slot_id);
	of_property_read_u32(host->dev->of_node, "espressif,num-slots",
			     &num_slots);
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
	return dw_mci_espressif_slots_init(host);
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

		snprintf(name, sizeof(name), "%s.slot%u", dev_name(host->dev),
			 slot);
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
				     "missing node for physical slot %u\n",
				     slot));
}

static void dw_mci_esp32p4_release_dma(void *data)
{
	of_reserved_mem_device_release(data);
}

static int dw_mci_esp32p4_priv_init(struct dw_mci *host)
{
	int ret = dw_mci_espressif_slots_init(host);

	if (ret)
		return ret;

	if (of_property_present(host->dev->of_node, "memory-region")) {
		ret = of_reserved_mem_device_init(host->dev);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(host->dev,
					       dw_mci_esp32p4_release_dma,
					       host->dev);
		if (ret)
			return ret;
	}
	host->quirks |= DW_MMC_QUIRK_SDIO_EDGE_IRQ;
	return 0;
}

static void dw_mci_esp32p4_set_ios(struct dw_mci *host, struct mmc_ios *ios)
{
	unsigned int i;

	/*
	 * Upstream dw_mmc sizes the IDMAC ring to PAGE_SIZE (4096 descriptors
	 * on 64 KiB-page P4), which makes mmc_mq_init_request() allocate a
	 * 64 KiB scatterlist per blk-mq request (~12.2 MiB in kmalloc-64k).
	 * Cap max_segs on every slot before card discovery creates its queue.
	 */
	for (i = 0; i < host->num_slots; i++) {
		struct dw_mci_slot *slot = host->slots[i];
		struct mmc_host *mmc = slot ? slot->mmc : NULL;

		if (mmc && mmc->max_segs > ESP32P4_SDMMC_MAX_SEGS) {
			mmc->max_segs = ESP32P4_SDMMC_MAX_SEGS;
			mmc->max_req_size = min_t(unsigned int,
						  mmc->max_req_size,
						  mmc->max_seg_size *
						  ESP32P4_SDMMC_MAX_SEGS);
			mmc->max_blk_count = min_t(unsigned int,
						   mmc->max_blk_count,
						   mmc->max_req_size / 512);
		}
	}
}

static const struct dw_mci_drv_data esp32p4_drv_data = {
	.init		= dw_mci_esp32p4_priv_init,
	.slot_device	= dw_mci_esp32p4_slot_device,
	.set_ios	= dw_mci_esp32p4_set_ios,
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

static const struct of_device_id dw_mci_espressif_match[] = {
	{ .compatible = "espressif,esp32s31-dw-mshc", .data = &esp32s31_drv_data },
	{ .compatible = "espressif,esp32p4-dw-mshc", .data = &esp32p4_drv_data },
	{},
};
MODULE_DEVICE_TABLE(of, dw_mci_espressif_match);

static int dw_mci_espressif_probe(struct platform_device *pdev)
{
	const struct dw_mci_drv_data *drv_data;
	const struct of_device_id *match;

	match = of_match_node(dw_mci_espressif_match, pdev->dev.of_node);
	drv_data = match->data;
	return dw_mci_pltfm_register(pdev, drv_data);
}

static struct platform_driver dw_mci_espressif_driver = {
	.probe		= dw_mci_espressif_probe,
	.remove		= dw_mci_pltfm_remove,
	.driver		= {
		.name		= "dwmmc_espressif",
		.probe_type	= PROBE_PREFER_ASYNCHRONOUS,
		.of_match_table	= dw_mci_espressif_match,
		.pm		= &dw_mci_pltfm_pmops,
	},
};
module_platform_driver(dw_mci_espressif_driver);

MODULE_DESCRIPTION("Espressif ESP32-P4/S31 Specific DW-MSHC Driver Extension");
MODULE_LICENSE("GPL");
