// SPDX-License-Identifier: GPL-2.0-only
/*
 * Espressif watchdog driver for TIMG MWDT and LP/RTC RWDT blocks.
 *
 * Register layouts verified against ESP-IDF a602e67b (timer_group_reg.h,
 * lp_wdt_reg.h, and rtc_wdt_reg.h). Note that TIMG WDT DT nodes map starting
 * at TIMG + 0x48 (WDTCONFIG0), so both families start at offset 0x00 here.
 */

#include <linux/clk.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include <linux/watchdog.h>

#define ESP_WDT_CONFIG0			0x00
#define ESP_WDT_CONFIG1			0x04
#define ESP_WDT_CONFIG2			0x08
#define ESP_WDT_ENABLE			BIT(31)
#define ESP_WDT_DATE_CLK_EN		BIT(31)
#define ESP_WDT_WKEY			0x50d83aa1

#define ESP_WDT_STAGE_OFF		0
#define ESP_WDT_STAGE_RESET_SYSTEM	3
#define ESP_WDT_STAGE_RESET_RTC		4

#define ESP_WDT_DEFAULT_TIMEOUT		30U
#define ESP_WDT_TIMG_PRESCALER		20000U
#define ESP_WDT_TIMG_TICKS_PER_SEC	2000U
#define ESP_WDT_TIMG_PRESCALE_MASK	GENMASK(31, 16)
#define ESP32P4_WDT_DIVCNT_RST		BIT(0)

static inline u32 esp_wdt_prep(u32 mask, u32 val)
{
	return (val << __ffs(mask)) & mask;
}

struct esp_wdt_layout {
	u16 feed_off;
	u16 wprotect_off;
	u16 date_off;
	u32 feed_val;
	u32 pause_in_sleep;
	u32 appcpu_reset_en;
	u32 procpu_reset_en;
	u32 flashboot_en;
	u32 sys_reset_len;
	u32 cpu_reset_len;
	u32 conf_update_en;
	u32 stg3_mask;
	u32 stg2_mask;
	u32 stg1_mask;
	u32 stg0_mask;
	bool is_timg;
};

static const struct esp_wdt_layout esp_wdt_rtc_layout = {
	.feed_off = 0x14,
	.wprotect_off = 0x18,
	.date_off = 0x3fc,
	.feed_val = BIT(31),
	.pause_in_sleep = BIT(9),
	.appcpu_reset_en = BIT(10),
	.procpu_reset_en = BIT(11),
	.flashboot_en = BIT(12),
	.sys_reset_len = GENMASK(15, 13),
	.cpu_reset_len = GENMASK(18, 16),
	.stg3_mask = GENMASK(21, 19),
	.stg2_mask = GENMASK(24, 22),
	.stg1_mask = GENMASK(27, 25),
	.stg0_mask = GENMASK(30, 28),
	.is_timg = false,
};

static const struct esp_wdt_layout esp_wdt_timg_layout = {
	.feed_off = 0x18,
	.wprotect_off = 0x1c,
	.feed_val = 1,
	.appcpu_reset_en = BIT(12),
	.procpu_reset_en = BIT(13),
	.flashboot_en = BIT(14),
	.sys_reset_len = GENMASK(17, 15),
	.cpu_reset_len = GENMASK(20, 18),
	.conf_update_en = BIT(22),
	.stg3_mask = GENMASK(24, 23),
	.stg2_mask = GENMASK(26, 25),
	.stg1_mask = GENMASK(28, 27),
	.stg0_mask = GENMASK(30, 29),
	.is_timg = true,
};

#define ESP_WDT_OPTIONS	(WDIOF_SETTIMEOUT | WDIOF_KEEPALIVEPING | WDIOF_MAGICCLOSE)

struct esp_wdt_soc {
	struct watchdog_info info;
	const struct esp_wdt_layout *layout;
	u32 tick_hz;
	u32 expected_clk_hz;
	u32 prescaler_reset;
	u8 stg0_action;
};

static const struct esp_wdt_soc esp32s31_rtc_wdt_soc = {
	.info = {
		.identity = "ESP32-S31 RTC watchdog",
		.options = ESP_WDT_OPTIONS,
	},
	.layout = &esp_wdt_rtc_layout,
	.tick_hz = 32768U,
	.stg0_action = ESP_WDT_STAGE_RESET_SYSTEM,
};

static const struct esp_wdt_soc esp32p4_lp_wdt_soc = {
	.info = {
		.identity = "ESP32-P4 LP watchdog",
		.options = ESP_WDT_OPTIONS,
	},
	.layout = &esp_wdt_rtc_layout,
	.tick_hz = 136000U,
	.stg0_action = ESP_WDT_STAGE_RESET_RTC,
};

static const struct esp_wdt_soc esp32s31_timg_wdt_soc = {
	.info = {
		.identity = "ESP32-S31 timer-group watchdog",
		.options = ESP_WDT_OPTIONS,
	},
	.layout = &esp_wdt_timg_layout,
	.tick_hz = ESP_WDT_TIMG_TICKS_PER_SEC,
	.stg0_action = ESP_WDT_STAGE_RESET_SYSTEM,
};

static const struct esp_wdt_soc esp32p4_timg_wdt_soc = {
	.info = {
		.identity = "ESP32-P4 timer-group watchdog",
		.options = ESP_WDT_OPTIONS,
	},
	.layout = &esp_wdt_timg_layout,
	.tick_hz = ESP_WDT_TIMG_TICKS_PER_SEC,
	.expected_clk_hz = 40000000U,
	.prescaler_reset = ESP32P4_WDT_DIVCNT_RST,
	.stg0_action = ESP_WDT_STAGE_RESET_SYSTEM,
};

struct esp_wdt {
	void __iomem *base;
	struct clk *clk;
	spinlock_t lock;
	const struct esp_wdt_soc *soc;
	struct watchdog_device wdd;
};

static void esp_wdt_unlock(struct esp_wdt *priv)
{
	writel(ESP_WDT_WKEY, priv->base + priv->soc->layout->wprotect_off);
}

static void esp_wdt_lock(struct esp_wdt *priv)
{
	writel(0, priv->base + priv->soc->layout->wprotect_off);
}

static u32 esp_wdt_config0(const struct esp_wdt_soc *soc, bool enable)
{
	const struct esp_wdt_layout *l = soc->layout;
	u32 val;

	val = l->pause_in_sleep | l->appcpu_reset_en | l->procpu_reset_en |
	      l->conf_update_en |
	      esp_wdt_prep(l->sys_reset_len, 7) |
	      esp_wdt_prep(l->cpu_reset_len, 7) |
	      esp_wdt_prep(l->stg0_mask, soc->stg0_action);
	if (enable)
		val |= ESP_WDT_ENABLE;

	/* Flash-boot mode is independent of WDT_EN and must stay disabled. */
	return val & ~(l->flashboot_en | l->stg1_mask |
		       l->stg2_mask | l->stg3_mask);
}

static void esp_wdt_program(struct esp_wdt *priv, bool enable)
{
	const struct esp_wdt_soc *soc = priv->soc;
	const struct esp_wdt_layout *l = soc->layout;

	if (l->is_timg) {
		writel(esp_wdt_prep(ESP_WDT_TIMG_PRESCALE_MASK,
				    ESP_WDT_TIMG_PRESCALER) |
		       soc->prescaler_reset,
		       priv->base + ESP_WDT_CONFIG1);
		writel(priv->wdd.timeout * soc->tick_hz,
		       priv->base + ESP_WDT_CONFIG2);
	} else {
		/*
		 * Stage 0 has an eFuse-selected x2/x4/x8/x16 implicit multiplier.
		 * Use the minimum multiplier so a timeout can never fire early.
		 */
		u64 ticks = (u64)priv->wdd.timeout * soc->tick_hz;

		writel(min_t(u64, DIV_ROUND_UP_ULL(ticks, 2), U32_MAX),
		       priv->base + ESP_WDT_CONFIG1);
	}

	writel(esp_wdt_config0(soc, enable), priv->base + ESP_WDT_CONFIG0);
	writel(l->feed_val, priv->base + l->feed_off);
}

static int esp_wdt_start(struct watchdog_device *wdd)
{
	struct esp_wdt *priv = watchdog_get_drvdata(wdd);
	const struct esp_wdt_layout *l = priv->soc->layout;
	unsigned long flags;

	spin_lock_irqsave(&priv->lock, flags);
	esp_wdt_unlock(priv);
	if (l->date_off)
		writel(readl(priv->base + l->date_off) | ESP_WDT_DATE_CLK_EN,
		       priv->base + l->date_off);
	esp_wdt_program(priv, true);
	esp_wdt_lock(priv);
	spin_unlock_irqrestore(&priv->lock, flags);
	return 0;
}

static int esp_wdt_stop(struct watchdog_device *wdd)
{
	struct esp_wdt *priv = watchdog_get_drvdata(wdd);
	unsigned long flags;

	spin_lock_irqsave(&priv->lock, flags);
	esp_wdt_unlock(priv);
	writel(esp_wdt_config0(priv->soc, false), priv->base + ESP_WDT_CONFIG0);
	esp_wdt_lock(priv);
	spin_unlock_irqrestore(&priv->lock, flags);
	return 0;
}

static int esp_wdt_ping(struct watchdog_device *wdd)
{
	struct esp_wdt *priv = watchdog_get_drvdata(wdd);
	const struct esp_wdt_layout *l = priv->soc->layout;
	unsigned long flags;

	spin_lock_irqsave(&priv->lock, flags);
	esp_wdt_unlock(priv);
	writel(l->feed_val, priv->base + l->feed_off);
	esp_wdt_lock(priv);
	spin_unlock_irqrestore(&priv->lock, flags);
	return 0;
}

static int esp_wdt_set_timeout(struct watchdog_device *wdd,
			       unsigned int timeout)
{
	struct esp_wdt *priv = watchdog_get_drvdata(wdd);
	const struct esp_wdt_layout *l = priv->soc->layout;
	unsigned long flags;

	wdd->timeout = timeout;
	if (!watchdog_active(wdd))
		return 0;

	spin_lock_irqsave(&priv->lock, flags);
	esp_wdt_unlock(priv);
	if (l->is_timg) {
		writel(timeout * priv->soc->tick_hz,
		       priv->base + ESP_WDT_CONFIG2);
		writel(readl(priv->base + ESP_WDT_CONFIG0) | l->conf_update_en,
		       priv->base + ESP_WDT_CONFIG0);
		writel(l->feed_val, priv->base + l->feed_off);
	} else {
		esp_wdt_program(priv, true);
	}
	esp_wdt_lock(priv);
	spin_unlock_irqrestore(&priv->lock, flags);
	return 0;
}

static const struct watchdog_ops esp_wdt_ops = {
	.owner = THIS_MODULE,
	.start = esp_wdt_start,
	.stop = esp_wdt_stop,
	.ping = esp_wdt_ping,
	.set_timeout = esp_wdt_set_timeout,
};

static int esp_wdt_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct esp_wdt_soc *soc;
	struct esp_wdt *priv;
	int ret;

	soc = device_get_match_data(dev);
	if (!soc)
		return -EINVAL;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->soc = soc;
	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	if (soc->layout->is_timg) {
		priv->clk = devm_clk_get_enabled(dev, NULL);
		if (IS_ERR(priv->clk))
			return dev_err_probe(dev, PTR_ERR(priv->clk),
					     "failed to enable watchdog clock\n");
		if (soc->expected_clk_hz &&
		    clk_get_rate(priv->clk) != soc->expected_clk_hz)
			return dev_err_probe(dev, -EINVAL,
					     "expected %u Hz watchdog clock\n",
					     soc->expected_clk_hz);
	}

	spin_lock_init(&priv->lock);
	priv->wdd.info = &soc->info;
	priv->wdd.ops = &esp_wdt_ops;
	priv->wdd.parent = dev;
	priv->wdd.min_timeout = 1;
	priv->wdd.max_timeout = U32_MAX / soc->tick_hz;
	priv->wdd.timeout = ESP_WDT_DEFAULT_TIMEOUT;

	watchdog_set_drvdata(&priv->wdd, priv);
	watchdog_set_nowayout(&priv->wdd, WATCHDOG_NOWAYOUT);
	watchdog_stop_on_reboot(&priv->wdd);
	watchdog_stop_on_unregister(&priv->wdd);

	ret = watchdog_init_timeout(&priv->wdd, 0, dev);
	if (ret)
		return ret;

	esp_wdt_stop(&priv->wdd);
	return devm_watchdog_register_device(dev, &priv->wdd);
}

static const struct of_device_id esp_wdt_of_match[] = {
	{ .compatible = "espressif,esp32s31-rtc-wdt", .data = &esp32s31_rtc_wdt_soc },
	{ .compatible = "espressif,esp32p4-lp-wdt", .data = &esp32p4_lp_wdt_soc },
	{ .compatible = "espressif,esp32s31-timg-wdt", .data = &esp32s31_timg_wdt_soc },
	{ .compatible = "espressif,esp32p4-timg-wdt", .data = &esp32p4_timg_wdt_soc },
	{ }
};
MODULE_DEVICE_TABLE(of, esp_wdt_of_match);

static struct platform_driver esp_wdt_driver = {
	.probe = esp_wdt_probe,
	.driver = {
		.name = "espressif-wdt",
		.of_match_table = esp_wdt_of_match,
	},
};
module_platform_driver(esp_wdt_driver);

MODULE_DESCRIPTION("Espressif TIMG and LP/RTC watchdog driver");
MODULE_LICENSE("GPL");
