// SPDX-License-Identifier: GPL-2.0-only
/*
 * Espressif ESP32-S31 DWMAC platform glue driver
 */

#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/genalloc.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/stmmac.h>

#include "stmmac.h"
#include "stmmac_platform.h"

#define ESP32S31_PSRAM_CACHED_BASE	0x50000000UL
#define ESP32S31_PSRAM_DIRECT_BASE	0xc0000000UL
#define ESP32S31_PSRAM_SIZE		0x01000000UL

struct esp32s31_dwmac {
	struct device *dev;
	struct clk *clk_tx;
};

/*
 * Sv32 has no S31 memory-type PTE bits, so dma_alloc_coherent() cannot turn a
 * normal 0x50000000 PSRAM mapping into an uncached mapping.  The SoC provides
 * a hardware direct alias at 0xc0000000 for the same PSRAM storage.  Keep the
 * cached address only for DMA map/free bookkeeping and use the direct alias
 * for CPU descriptor ownership accesses.
 */
static void *esp32s31_dwmac_alloc_desc(struct device *dev, size_t size,
				       dma_addr_t *dma_addr, void **alloc)
{
	struct gen_pool *pool;
	phys_addr_t phys, direct;
	void __iomem *uncached;
	void *cached;

	pool = of_gen_pool_get(dev->of_node, "sram", 0);
	if (pool) {
		void *sram = gen_pool_dma_alloc_align(pool, size, dma_addr, 64);

		if (sram) {
			memset(sram, 0, size);
			*alloc = pool;
			return sram;
		}
	}

	cached = kzalloc(size, GFP_KERNEL);
	if (!cached)
		return NULL;

	phys = virt_to_phys(cached);
	if (phys < ESP32S31_PSRAM_CACHED_BASE ||
	    phys + size > ESP32S31_PSRAM_CACHED_BASE + ESP32S31_PSRAM_SIZE)
		goto err_free;

	*dma_addr = dma_map_single(dev, cached, size, DMA_BIDIRECTIONAL);
	if (dma_mapping_error(dev, *dma_addr))
		goto err_free;

	direct = ESP32S31_PSRAM_DIRECT_BASE +
		 (phys - ESP32S31_PSRAM_CACHED_BASE);
	uncached = ioremap(direct, size);
	if (!uncached)
		goto err_unmap;

	*alloc = cached;
	return (__force void *)uncached;

err_unmap:
	dma_unmap_single(dev, *dma_addr, size, DMA_BIDIRECTIONAL);
err_free:
	kfree(cached);
	return NULL;
}

static void esp32s31_dwmac_free_desc(struct device *dev, size_t size,
				     void *addr, dma_addr_t dma_addr,
				     void *alloc)
{
	struct gen_pool *pool;

	if (!alloc) {
		dma_free_coherent(dev, size, addr, dma_addr);
		return;
	}

	pool = of_gen_pool_get(dev->of_node, "sram", 0);
	if (pool && alloc == pool &&
	    gen_pool_has_addr(pool, (unsigned long)addr, size)) {
		gen_pool_free(pool, (unsigned long)addr, size);
		return;
	}

	iounmap((void __iomem __force *)addr);
	dma_unmap_single(dev, dma_addr, size, DMA_BIDIRECTIONAL);
	kfree(alloc);
}

static void esp32s31_dwmac_fix_mac_speed(void *priv, int speed,
					 unsigned int mode)
{
	struct esp32s31_dwmac *dwmac = priv;
	unsigned long rate;
	int ret;

	if (!dwmac->clk_tx)
		return;

	switch (speed) {
	case SPEED_1000:
		rate = 125000000;
		break;
	case SPEED_100:
		rate = 25000000;
		break;
	case SPEED_10:
		rate = 2500000;
		break;
	default:
		return;
	}

	ret = clk_set_rate(dwmac->clk_tx, rate);
	if (ret)
		dev_warn(dwmac->dev, "failed to set S31 RGMII TX clock: %d\n",
			 ret);
}

static int esp32s31_dwmac_probe(struct platform_device *pdev)
{
	struct plat_stmmacenet_data *plat_dat;
	struct stmmac_resources stmmac_res;
	struct esp32s31_dwmac *dwmac;
	int ret;

	ret = stmmac_get_platform_resources(pdev, &stmmac_res);
	if (ret)
		return ret;

	plat_dat = devm_stmmac_probe_config_dt(pdev, stmmac_res.mac);
	if (IS_ERR(plat_dat))
		return PTR_ERR(plat_dat);

	dwmac = devm_kzalloc(&pdev->dev, sizeof(*dwmac), GFP_KERNEL);
	if (!dwmac)
		return -ENOMEM;

	dwmac->dev = &pdev->dev;
	dwmac->clk_tx = plat_dat->clk_tx;

	plat_dat->bsp_priv = dwmac;
	plat_dat->alloc_desc = esp32s31_dwmac_alloc_desc;
	plat_dat->free_desc = esp32s31_dwmac_free_desc;
	plat_dat->fix_mac_speed = esp32s31_dwmac_fix_mac_speed;

	/*
	 * S31's checksum insertion corrupts some TCP packets (notably pure
	 * ACKs), and the DWMAC1000 RX FIFO is only 256 bytes.  Keep RX in
	 * threshold mode, TX in store-and-forward for PSRAM buffers, and avoid
	 * 32-beat AXI bursts.
	 */
	plat_dat->disable_tx_coe = true;
	plat_dat->disable_rx_coe = true;
	plat_dat->force_thresh_dma_mode = 1;
	plat_dat->force_sf_dma_mode = 0;
	plat_dat->force_tx_sf_rx_thresh_mode = true;
	plat_dat->disable_features = NETIF_F_CSUM_MASK | NETIF_F_TSO |
				     NETIF_F_TSO6 | NETIF_F_GSO_UDP_L4;

	if (plat_dat->dma_cfg) {
		plat_dat->dma_cfg->pbl = 16;
		plat_dat->dma_cfg->txpbl = 0;
		plat_dat->dma_cfg->rxpbl = 0;
		plat_dat->dma_cfg->pblx8 = false;
		plat_dat->dma_cfg->mixed_burst = true;
		plat_dat->dma_cfg->aal = true;
		plat_dat->dma_cfg->fixed_burst = false;
	}

	return stmmac_dvr_probe(&pdev->dev, plat_dat, &stmmac_res);
}

static const struct of_device_id esp32s31_dwmac_match[] = {
	{ .compatible = "espressif,esp32s31-gmac" },
	{ }
};
MODULE_DEVICE_TABLE(of, esp32s31_dwmac_match);

static struct platform_driver esp32s31_dwmac_driver = {
	.probe	= esp32s31_dwmac_probe,
	.remove	= stmmac_pltfr_remove,
	.driver	= {
		.name		= "esp32s31-dwmac",
		.pm		= &stmmac_pltfr_pm_ops,
		.of_match_table	= esp32s31_dwmac_match,
	},
};
module_platform_driver(esp32s31_dwmac_driver);

MODULE_DESCRIPTION("Espressif ESP32-S31 DWMAC platform glue driver");
MODULE_LICENSE("GPL");
