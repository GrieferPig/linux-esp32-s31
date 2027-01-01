// SPDX-License-Identifier: GPL-2.0-only
/*
 * Espressif DWMAC platform glue driver for ESP32-P4 (RMII) and ESP32-S31 (RGMII).
 */

#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/genalloc.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/stmmac.h>

#include "stmmac.h"
#include "stmmac_platform.h"

struct espressif_dwmac;

struct espressif_dwmac_ops {
	int (*setup)(struct platform_device *pdev, struct espressif_dwmac *dwmac,
		     struct plat_stmmacenet_data *plat);
	void (*fix_mac_speed)(void *priv, int speed, unsigned int mode);
};

struct espressif_dwmac {
	struct device *dev;
	struct clk *clk;
	struct notifier_block netdev_notifier;
	const struct espressif_dwmac_ops *ops;
};

static unsigned long espressif_dwmac_speed_rate(int speed, bool allow_gigabit)
{
	switch (speed) {
	case SPEED_1000:
		return allow_gigabit ? 125000000UL : 0;
	case SPEED_100:
		return 25000000UL;
	case SPEED_10:
		return 2500000UL;
	default:
		return 0;
	}
}

#if IS_ENABLED(CONFIG_DWMAC_ESP32P4)
static void esp32p4_dwmac_set_speed(void *data, int speed, unsigned int mode)
{
	struct espressif_dwmac *dwmac = data;
	unsigned long rate = espressif_dwmac_speed_rate(speed, false);
	int ret;

	/* TRM ch.57 EMAC - RX/TX clocks divide the external 50 MHz RMII clock. */
	if (!rate) {
		dev_err(dwmac->dev, "invalid RMII speed %d\n", speed);
		return;
	}
	ret = clk_set_rate(dwmac->clk, rate);
	if (ret)
		dev_err(dwmac->dev, "failed to set RMII rate %lu: %d\n", rate, ret);
}

#endif

static int espressif_dwmac_netdev_event(struct notifier_block *notifier,
					unsigned long event, void *ptr)
{
	struct espressif_dwmac *dwmac = container_of(notifier, struct espressif_dwmac,
						     netdev_notifier);
	struct net_device *netdev = netdev_notifier_info_to_dev(ptr);
	struct stmmac_priv *priv;

	if (netdev->dev.parent != dwmac->dev)
		return NOTIFY_DONE;

	priv = netdev_priv(netdev);
	if (event == NETDEV_PRE_UP) {
		/*
		 * Set ring sizes before stmmac_open() calls stmmac_setup_dma_desc():
		 * the 512-entry defaults exceed the SRAM descriptor pools.
		 * Streaming packet buffers remain in PSRAM.
		 */
		priv->dma_conf.dma_rx_size = 16;
		priv->dma_conf.dma_tx_size = 16;
		return NOTIFY_DONE;
	}
	if (event != NETDEV_UP)
		return NOTIFY_DONE;

	/*
	 * TRM ch.57 EMAC: TDES0.IC signals TX completion. The default
	 * 25-frame interval exceeds the 16-slot TX ring, leaving
	 * reclamation to the TX timer. Apply half-ring coalescing after
	 * stmmac initializes coalescing.
	 */
	WRITE_ONCE(priv->tx_coal_frames[0], 8);
	return NOTIFY_DONE;
}

static void espressif_dwmac_unregister_notifier(void *data)
{
	struct espressif_dwmac *dwmac = data;

	unregister_netdevice_notifier(&dwmac->netdev_notifier);
}

static void espressif_dwmac_release_dma(void *data)
{
	of_reserved_mem_device_release(data);
}

static int espressif_dwmac_setup_dma(struct espressif_dwmac *dwmac)
{
	struct device *dev = dwmac->dev;
	int ret;

	if (of_property_present(dev->of_node, "memory-region")) {
		ret = of_reserved_mem_device_init(dev);
		if (ret)
			return dev_err_probe(dev, ret, "could not attach EMAC DMA pool\n");

		ret = devm_add_action_or_reset(dev, espressif_dwmac_release_dma, dev);
		if (ret)
			return ret;
	}

	dwmac->netdev_notifier.notifier_call = espressif_dwmac_netdev_event;
	ret = register_netdevice_notifier(&dwmac->netdev_notifier);
	if (ret)
		return dev_err_probe(dev, ret, "could not register netdev notifier\n");

	return devm_add_action_or_reset(dev, espressif_dwmac_unregister_notifier, dwmac);
}

#if IS_ENABLED(CONFIG_DWMAC_ESP32P4)
static int esp32p4_dwmac_setup(struct platform_device *pdev,
			       struct espressif_dwmac *dwmac,
			       struct plat_stmmacenet_data *plat)
{
	struct device *dev = &pdev->dev;
	int ret;

	dwmac->clk = devm_clk_get_enabled(dev, "rmii");
	if (IS_ERR(dwmac->clk))
		return dev_err_probe(dev, PTR_ERR(dwmac->clk), "RMII clock unavailable\n");
	ret = clk_set_rate(dwmac->clk, 25000000);
	if (ret)
		return dev_err_probe(dev, ret, "could not set initial RMII rate\n");

	plat->has_gmac = 1;
	plat->force_thresh_dma_mode = 1;
	plat->maxmtu = ETH_DATA_LEN;

	return 0;
}

static const struct espressif_dwmac_ops esp32p4_dwmac_ops = {
	.setup = esp32p4_dwmac_setup,
	.fix_mac_speed = esp32p4_dwmac_set_speed,
};
#endif

#if IS_ENABLED(CONFIG_DWMAC_ESP32S31)
static void esp32s31_dwmac_fix_mac_speed(void *priv, int speed,
					 unsigned int mode)
{
	struct espressif_dwmac *dwmac = priv;
	unsigned long rate = espressif_dwmac_speed_rate(speed, true);
	int ret;

	if (!dwmac->clk || !rate)
		return;

	ret = clk_set_rate(dwmac->clk, rate);
	if (ret)
		dev_warn(dwmac->dev, "failed to set S31 RGMII TX clock: %d\n",
			 ret);
}

static int esp32s31_dwmac_setup(struct platform_device *pdev,
				struct espressif_dwmac *dwmac,
				struct plat_stmmacenet_data *plat_dat)
{
	dwmac->clk = devm_clk_get_optional_enabled(&pdev->dev, "tx");
	if (IS_ERR(dwmac->clk))
		return PTR_ERR(dwmac->clk);

	plat_dat->has_gmac = 1;
	plat_dat->tx_coe = 0;
	plat_dat->rx_coe = 0;
	plat_dat->force_thresh_dma_mode = 1;
	plat_dat->force_tx_sf_rx_thresh_mode = true;
	plat_dat->force_sf_dma_mode = 0;

	if (plat_dat->dma_cfg) {
		plat_dat->dma_cfg->pbl = 16;
		plat_dat->dma_cfg->txpbl = 0;
		plat_dat->dma_cfg->rxpbl = 0;
		plat_dat->dma_cfg->pblx8 = false;
		plat_dat->dma_cfg->mixed_burst = true;
		plat_dat->dma_cfg->aal = true;
		plat_dat->dma_cfg->fixed_burst = false;
	}

	return 0;
}

static const struct espressif_dwmac_ops esp32s31_dwmac_ops = {
	.setup = esp32s31_dwmac_setup,
	.fix_mac_speed = esp32s31_dwmac_fix_mac_speed,
};
#endif

static int espressif_dwmac_probe(struct platform_device *pdev)
{
	const struct espressif_dwmac_ops *ops = of_device_get_match_data(&pdev->dev);
	struct plat_stmmacenet_data *plat;
	struct stmmac_resources res;
	struct espressif_dwmac *dwmac;
	int ret;

	if (!ops)
		return -ENODEV;

	ret = stmmac_get_platform_resources(pdev, &res);
	if (ret)
		return ret;

	plat = devm_stmmac_probe_config_dt(pdev, res.mac);
	if (IS_ERR(plat))
		return PTR_ERR(plat);

	dwmac = devm_kzalloc(&pdev->dev, sizeof(*dwmac), GFP_KERNEL);
	if (!dwmac)
		return -ENOMEM;

	dwmac->dev = &pdev->dev;
	dwmac->ops = ops;
	plat->bsp_priv = dwmac;
	plat->fix_mac_speed = ops->fix_mac_speed;

	ret = ops->setup(pdev, dwmac, plat);
	if (ret)
		return ret;

	ret = espressif_dwmac_setup_dma(dwmac);
	if (ret)
		return ret;

	return devm_stmmac_pltfr_probe(pdev, plat, &res);
}

static const struct of_device_id espressif_dwmac_match[] = {
#if IS_ENABLED(CONFIG_DWMAC_ESP32P4)
	{ .compatible = "espressif,esp32p4-dwmac", .data = &esp32p4_dwmac_ops },
#endif
#if IS_ENABLED(CONFIG_DWMAC_ESP32S31)
	{ .compatible = "espressif,esp32s31-gmac", .data = &esp32s31_dwmac_ops },
#endif
	{ }
};
MODULE_DEVICE_TABLE(of, espressif_dwmac_match);

static struct platform_driver espressif_dwmac_driver = {
	.probe = espressif_dwmac_probe,
	.driver = {
		.name = "dwmac-espressif",
		.of_match_table = espressif_dwmac_match,
		.pm = &stmmac_pltfr_pm_ops,
	},
};
module_platform_driver(espressif_dwmac_driver);

MODULE_DESCRIPTION("Espressif ESP32-P4/ESP32-S31 DWMAC platform glue driver");
MODULE_LICENSE("GPL");
