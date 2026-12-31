// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESP32-P4 MIPI DSI host, D-PHY, DSI bridge and DW-GDMA/VDMA backend.
 *
 * Registers a standard struct mipi_dsi_host so upstream and standalone
 * drm_panel drivers (e.g., panel-ilitek-ili9881c, panel-fitipower-ek79007)
 * own reset GPIOs, panel init tables and backlights.
 *
 * Register provenance (ESP-IDF a602e67b0bf9ee0806dc4e1df7afc9affedf5c33)
 * and ESP32-P4 TRM v1.0: ch.44 (MIPI DSI), ch.7 (VDMA), ch.12 (CLKRST),
 * ch.16 (PMU EXT_LDO), ch.10 (eFuse).
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/gcd.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/math64.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/soc/espressif/esp32p4-mipi.h>
#include <linux/spinlock.h>
#include <linux/types.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <video/mipi_display.h>

#include <linux/soc/espressif/esp32p4-dw-gdma.h>

#include "esp32p4-dsi.h"
#include "esp32p4-dsi-regs.h"

/* DSI host/bridge offsets and DMA FIFO target from ESP32-P4 TRM v1.0. */
#define DSI_BRIDGE_OFFSET		0x800
#define DSI_BRIDGE_MEM_BASE		0x50105000

#define HP_SYS_HP_RST_EN0		0xc0
#define HP_SYS_DSI_BRG_RST_EN		BIT(26)
#define HP_SYS_GDMA_RST_EN		BIT(21)

#define PMU_EXT_LDO_OFFSET		0x1b8
#define PMU_EXT_LDO_STRIDE		8
#define PMU_LDO_XPD			BIT(8)
#define PMU_LDO_FORCE_TIEH_SEL		BIT(7)
#define PMU_LDO_TIEH_SEL_MASK		GENMASK(11, 9)
#define PMU_LDO_TIEH			BIT(14)
#define PMU_LDO_ANA_MUL_MASK		GENMASK(25, 23)
#define PMU_LDO_ANA_VDET		BIT(26)
#define PMU_LDO_ANA_CUR_LIM		BIT(27)
#define PMU_LDO_ANA_DREF_MASK		GENMASK(31, 28)

#define EFUSE_RD_MAC_SYS2		0x4c
#define EFUSE_RD_MAC_SYS3		0x50
#define EFUSE_RD_MAC_SYS4		0x54
#define EFUSE_BLK_VERSION_MAJOR		GENMASK(12, 11)

#define DSI_PHY_REF_MHZ			20
#define DSI_DPI_CLK_SRC_MHZ		240
#define DSI_DPI_TIMEOUT_CLK_MHZ		10
#define DSI_DPI_ESCAPE_CLK_MHZ		18
#define DSI_DEFAULT_LANE_MBPS		800

#define DSI_GDMA_CHANNEL		0
#define DSI_GDMA_HW_HANDSHAKE_DSI	0
#define DSI_GDMA_MASTER_PORT_MEMORY	1
#define DSI_GDMA_MASTER_PORT_DSI	0
#define DSI_DMA_EVENT_FRAME_DONE	BIT(1)
#define DSI_DMA_EVENT_ERRORS		GENMASK(13, 5)
#define DSI_GDMA_LLI_ALIGN		64
#define DSI_DMA_MULTBLK_LINKED		3
#define DSI_GDMA_HWIRQ			24

#define DSI_BRIDGE_FIFO_WORDS		1024
#define DSI_BRIDGE_BURST_WORDS		256
#define DSI_BRIDGE_PREFILL_WORDS	(DSI_BRIDGE_FIFO_WORDS - DSI_BRIDGE_BURST_WORDS)
#define DSI_BRIDGE_PREFILL_US		2000

#define DSI_FIFO_TIMEOUT_US		100000

#define DSI_LL_FLOW_CONTROLLER_DMA	0
#define DSI_LL_VIDEO_BURST_SYNC_PULSES	2
#define DSI_LL_TRANS_SPEED_LP		1
#define DSI_COLOR_CODE_16BIT_CONFIG1	0

struct soc_mipi_dsi_phy_pll_range {
	u16 start_mbps;
	u16 end_mbps;
	u8 hs_freq_sel;
};

static const struct soc_mipi_dsi_phy_pll_range dsi_phy_pll_ranges[] = {
	{ 80, 89, 0x00 },	{ 90, 99, 0x10 },	{ 100, 109, 0x20 },
	{ 110, 129, 0x01 },	{ 130, 139, 0x11 },	{ 140, 149, 0x21 },
	{ 150, 169, 0x02 },	{ 170, 179, 0x12 },	{ 180, 199, 0x22 },
	{ 200, 219, 0x03 },	{ 220, 239, 0x13 },	{ 240, 249, 0x23 },
	{ 250, 269, 0x04 },	{ 270, 299, 0x14 },	{ 300, 329, 0x05 },
	{ 330, 359, 0x15 },	{ 360, 399, 0x25 },	{ 400, 449, 0x06 },
	{ 450, 499, 0x16 },	{ 500, 549, 0x07 },	{ 550, 599, 0x17 },
	{ 600, 649, 0x08 },	{ 650, 699, 0x18 },	{ 700, 749, 0x09 },
	{ 750, 799, 0x19 },	{ 800, 849, 0x29 },	{ 850, 899, 0x39 },
	{ 900, 949, 0x0a },	{ 950, 999, 0x1a },	{ 1000, 1049, 0x2a },
	{ 1050, 1099, 0x3a },	{ 1100, 1149, 0x0b },	{ 1150, 1199, 0x1b },
	{ 1200, 1249, 0x2b },	{ 1250, 1299, 0x3b },	{ 1300, 1349, 0x0c },
	{ 1350, 1399, 0x1c },	{ 1400, 1449, 0x2c },	{ 1450, 1500, 0x3c },
};

struct esp32p4_dsi {
	struct device *dev;
	struct mipi_dsi_host dsi_host;
	const struct esp32p4_dsi_ops *ops;
	void *priv;

	struct mipi_dsi_device *device;
	struct drm_panel *panel;

	struct clk_bulk_data *clocks;
	void __iomem *host_base;
	void __iomem *bridge_base;
	void __iomem *clkrst;
	void __iomem *gdma_base;
	void __iomem *gdma_ch;
	void __iomem *pmu;
	void __iomem *efuse;

	struct esp32p4_dw_gdma_lli *lli;
	dma_addr_t lli_dma;

	dma_addr_t fb_dma;
	dma_addr_t pending_dma;
	u32 width;
	u32 height;
	u32 lanes;
	u32 lane_mbps;
	u32 dpi_mhz;
	u32 block_size;
	unsigned int irq;

	spinlock_t lock;	/* protects started/fatal and VDMA channel */
	struct mutex cmd_lock;	/* serializes DCS/generic host transfers */
	bool host_registered;
	bool started;
	bool fatal;
	bool ldo_on;
	bool fabric_managed;
	bool hw_ready;
	bool dma_ready;
};

static inline struct esp32p4_dsi *host_to_p4_dsi(struct mipi_dsi_host *host)
{
	return container_of(host, struct esp32p4_dsi, dsi_host);
}

static inline u32 dsi_round_div(u64 num, u64 den)
{
	return (u32)div64_u64(num + den / 2, den);
}

static inline u32 dsi_field_prep(u32 val, u32 mask)
{
	return (val << __ffs(mask)) & mask;
}

static void dsi_update_bits(void __iomem *addr, u32 mask, u32 val)
{
	u32 tmp = readl(addr);

	writel((tmp & ~mask) | (val & mask), addr);
}

/* ------------------------------------------------------------------------- */
/* PHY test port & PLL                                                       */
/* ------------------------------------------------------------------------- */

static void dsi_phy_write_reg(struct esp32p4_dsi *dsi, u8 reg, u8 val)
{
	writel(0, dsi->host_base + DSI_HOST_PHY_TST_CTRL0);
	writel(BIT(16) | reg, dsi->host_base + DSI_HOST_PHY_TST_CTRL1);
	writel(2, dsi->host_base + DSI_HOST_PHY_TST_CTRL0);
	writel(0, dsi->host_base + DSI_HOST_PHY_TST_CTRL0);
	writel(val, dsi->host_base + DSI_HOST_PHY_TST_CTRL1);
	writel(2, dsi->host_base + DSI_HOST_PHY_TST_CTRL0);
	writel(0, dsi->host_base + DSI_HOST_PHY_TST_CTRL0);
}

static int dsi_pll_find_mn(u32 ref_mhz, u32 rate_mbps, u16 *out_m, u8 *out_n)
{
	u32 min_n = max_t(u32, 1, ref_mhz / 40);
	u32 max_n = ref_mhz / 5;
	u32 best_m = 0, best_n = 0, best_delta_milli = U32_MAX;
	u32 n;

	for (n = min_n; n <= max_n; n++) {
		u32 m = rate_mbps * n / ref_mhz;
		u64 diff, delta_milli;

		if (m & 1)
			continue;

		diff = abs_diff((u64)rate_mbps * n, (u64)ref_mhz * m);
		delta_milli = div_u64(diff * 1000, n);
		if (delta_milli < best_delta_milli) {
			best_delta_milli = delta_milli;
			best_m = m;
			best_n = n;
			if (delta_milli < 10)
				break;
		}
	}

	if (!best_m || !best_n)
		return -EINVAL;

	*out_m = best_m;
	*out_n = best_n;
	return 0;
}

static u8 dsi_pll_hs_freq_sel(u32 rate_mbps)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(dsi_phy_pll_ranges); i++) {
		if (rate_mbps >= dsi_phy_pll_ranges[i].start_mbps &&
		    rate_mbps <= dsi_phy_pll_ranges[i].end_mbps)
			return dsi_phy_pll_ranges[i].hs_freq_sel;
	}
	return 0;
}

static int dsi_configure_phy_pll(struct esp32p4_dsi *dsi, u32 ref_mhz,
				 u32 rate_mbps)
{
	u16 pll_m;
	u8 pll_n, hs_freq_sel;
	u32 real;
	int ret;

	ret = dsi_pll_find_mn(ref_mhz, rate_mbps, &pll_m, &pll_n);
	if (ret)
		return ret;

	hs_freq_sel = dsi_pll_hs_freq_sel(rate_mbps);
	dsi_phy_write_reg(dsi, 0x44, hs_freq_sel << 1);
	dsi_phy_write_reg(dsi, 0x19, 0x30);
	dsi_phy_write_reg(dsi, 0x17, pll_n - 1);
	dsi_phy_write_reg(dsi, 0x18, (pll_m - 1) & 0x1f);
	dsi_phy_write_reg(dsi, 0x18, 0x80 | (((pll_m - 1) >> 5) & 0x0f));

	real = dsi_round_div((u64)ref_mhz * pll_m, pll_n);
	dev_info(dsi->dev,
		 "phy pll: ref=%u MHz M=%u N=%u hs_freq_sel=0x%02x rate=%u Mbps (ref*M/N=%u)\n",
		 ref_mhz, pll_m, pll_n, hs_freq_sel, rate_mbps, real);
	return 0;
}

/* ------------------------------------------------------------------------- */
/* LDO (esp_ldo channel 3, unit 2, 2500 mV)                                  */
/* ------------------------------------------------------------------------- */

static const u8 dsi_ldo_unit_to_pmu_index[4] = { 0, 3, 1, 4 };

static void dsi_ldo_voltage_to_dref_mul(struct esp32p4_dsi *dsi, int unit,
					int voltage_mv, u8 *dref, u8 *mul,
					bool *use_rail_voltage)
{
	u32 sys2 = readl(dsi->efuse + EFUSE_RD_MAC_SYS2);
	u32 sys3 = readl(dsi->efuse + EFUSE_RD_MAC_SYS3);
	u32 sys4 = readl(dsi->efuse + EFUSE_RD_MAC_SYS4);
	u32 blk_version = FIELD_GET(EFUSE_BLK_VERSION_MAJOR, sys2);
	int k_1000 = 1000, vos_1000 = 0, c_1000 = 1000;
	u8 efuse_k = 0, efuse_vos = 0, efuse_c = 0;
	int best_diff = 400000000;
	u8 best_dref = 0, best_mul = 0;
	u8 dref_val, mul_val;

	if (blk_version >= 1) {
		if (unit == 2) {
			efuse_k = FIELD_GET(GENMASK(13, 6), sys3);
			efuse_vos = FIELD_GET(GENMASK(19, 14), sys3);
			efuse_c = FIELD_GET(GENMASK(25, 20), sys3);
		}
		if (unit == 3) {
			efuse_k = (FIELD_GET(GENMASK(1, 0), sys4) << 6) |
				  FIELD_GET(GENMASK(31, 26), sys3);
			efuse_vos = FIELD_GET(GENMASK(7, 2), sys4);
			efuse_c = FIELD_GET(GENMASK(13, 8), sys4);
		}
		if (efuse_k)
			k_1000 = efuse_k & 0x80 ? -1 * (efuse_k & 0x7f) + 975 :
						  efuse_k + 975;
		if (efuse_vos)
			vos_1000 = efuse_vos & 0x20 ?
				   -1 * (efuse_vos & 0x1f) - 3 :
				   efuse_vos - 3;
		if (efuse_c)
			c_1000 = efuse_c & 0x20 ?
				 -1 * (efuse_c & 0x1f) + 990 :
				 efuse_c + 990;
	}

	for (dref_val = 0; dref_val < 16; dref_val++) {
		int vref_20 = dref_val < 9 ? 10 + dref_val :
					     20 + (dref_val - 9) * 2;

		for (mul_val = 0; mul_val < 8; mul_val++) {
			int vout = (vref_20 * k_1000 + 20 * vos_1000) *
				   (4000 + mul_val * c_1000);
			int diff = abs(voltage_mv * 80000 - vout);

			if (diff < best_diff) {
				best_diff = diff;
				best_dref = dref_val;
				best_mul = mul_val;
			}
		}
	}

	*dref = best_dref;
	*mul = best_mul;
	*use_rail_voltage = voltage_mv == 3300;
}

static void dsi_ldo_enable(struct esp32p4_dsi *dsi, int voltage_mv)
{
	int unit = 2;
	void __iomem *base = dsi->pmu + PMU_EXT_LDO_OFFSET +
			     dsi_ldo_unit_to_pmu_index[unit] * PMU_EXT_LDO_STRIDE;
	u8 dref, mul;
	bool rail;

	dsi_ldo_voltage_to_dref_mul(dsi, unit, voltage_mv, &dref, &mul, &rail);

	dsi_update_bits(base + 4, PMU_LDO_ANA_CUR_LIM, PMU_LDO_ANA_CUR_LIM);
	dsi_update_bits(base + 4, PMU_LDO_ANA_DREF_MASK,
			dsi_field_prep(dref, PMU_LDO_ANA_DREF_MASK));
	dsi_update_bits(base + 4, PMU_LDO_ANA_MUL_MASK,
			dsi_field_prep(mul, PMU_LDO_ANA_MUL_MASK));
	dsi_update_bits(base, PMU_LDO_TIEH, rail ? PMU_LDO_TIEH : 0);
	dsi_update_bits(base, PMU_LDO_FORCE_TIEH_SEL | PMU_LDO_TIEH_SEL_MASK,
			PMU_LDO_FORCE_TIEH_SEL);
	dsi_update_bits(base + 4, PMU_LDO_ANA_VDET, PMU_LDO_ANA_VDET);
	dsi_update_bits(base, PMU_LDO_XPD, PMU_LDO_XPD);
	dsi_update_bits(base + 4, PMU_LDO_ANA_CUR_LIM, 0);

	dsi->ldo_on = true;
	dev_info(dsi->dev, "phy ldo: %d mV (dref=%u mul=%u)\n", voltage_mv, dref, mul);
}

static void dsi_ldo_disable(struct esp32p4_dsi *dsi)
{
	int unit = 2;
	void __iomem *base;

	if (!dsi->ldo_on)
		return;
	base = dsi->pmu + PMU_EXT_LDO_OFFSET +
	       dsi_ldo_unit_to_pmu_index[unit] * PMU_EXT_LDO_STRIDE;
	dsi_update_bits(base, PMU_LDO_XPD, 0);
	dsi->ldo_on = false;
}

static void dsi_reset_pulse(void __iomem *reg, u32 bit)
{
	dsi_update_bits(reg, bit, bit);
	dsi_update_bits(reg, bit, 0);
}

/* ------------------------------------------------------------------------- */
/* MIPI DSI host init & generic/DCS transfer                                 */
/* ------------------------------------------------------------------------- */

static int dsi_host_init(struct esp32p4_dsi *dsi)
{
	void __iomem *host = dsi->host_base;
	u32 mask = BIT(2) | BIT(4) | BIT(7);
	u32 to_div, esc_div;
	int i, ret;

	/* Word write: byte write to PHY_STOP_WAIT_TIME clears N_LANES on rev1.3. */
	writel(1, host + DSI_HOST_PWR_UP);
	writel((0x3f << 8) | (dsi->lanes - 1), host + DSI_HOST_PHY_IF_CFG);
	dsi_update_bits(host + DSI_HOST_PHY_RSTZ,
			DSI_HOST_PHY_SHUTDOWNZ | DSI_HOST_PHY_RSTZ_RST,
			DSI_HOST_PHY_SHUTDOWNZ);
	dsi_update_bits(host + DSI_HOST_PHY_RSTZ,
			DSI_HOST_PHY_RSTZ_RST | DSI_HOST_PHY_ENABLECLK |
			DSI_HOST_PHY_FORCEPLL,
			DSI_HOST_PHY_RSTZ_RST | DSI_HOST_PHY_ENABLECLK |
			DSI_HOST_PHY_FORCEPLL);
	dsi_update_bits(dsi->bridge_base + DSI_BRG_EN, DSI_BRG_EN_RST,
			DSI_BRG_EN_RST);
	dsi_update_bits(dsi->bridge_base + DSI_BRG_EN, DSI_BRG_EN_RST, 0);

	ret = dsi_configure_phy_pll(dsi, DSI_PHY_REF_MHZ, dsi->lane_mbps);
	if (ret)
		return ret;

	for (i = 0; i < 100 && !(readl(host + DSI_HOST_PHY_STATUS) & DSI_HOST_PHY_STATUS_LOCK); i++)
		msleep(1);
	if (!(readl(host + DSI_HOST_PHY_STATUS) & DSI_HOST_PHY_STATUS_LOCK)) {
		dev_err(dsi->dev, "PHY PLL did not lock\n");
		return -ETIMEDOUT;
	}

	for (i = 0; i < 100 && (readl(host + DSI_HOST_PHY_STATUS) & mask) != mask; i++)
		msleep(1);
	if ((readl(host + DSI_HOST_PHY_STATUS) & mask) != mask) {
		dev_err(dsi->dev, "DSI lanes did not reach stop state\n");
		return -ETIMEDOUT;
	}

	dsi_update_bits(host + DSI_HOST_MODE_CFG, DSI_HOST_MODE_CFG_CMD_VIDEO,
			DSI_HOST_MODE_CFG_CMD_VIDEO);
	dsi_update_bits(host + DSI_HOST_LPCLK_CTRL,
			DSI_HOST_LPCLK_AUTO_CLKLANE | DSI_HOST_LPCLK_TXREQUESTCLKHS,
			DSI_HOST_LPCLK_AUTO_CLKLANE | DSI_HOST_LPCLK_TXREQUESTCLKHS);
	dsi_update_bits(host + DSI_HOST_PHY_TMR_CFG,
			DSI_HOST_PHY_TMR_HS2LP | DSI_HOST_PHY_TMR_LP2HS,
			FIELD_PREP(DSI_HOST_PHY_TMR_HS2LP, 50) |
			FIELD_PREP(DSI_HOST_PHY_TMR_LP2HS, 104));
	dsi_update_bits(host + DSI_HOST_PHY_TMR_LPCLK_CFG,
			DSI_HOST_PHY_TMR_CLKHS2LP | DSI_HOST_PHY_TMR_CLKLP2HS,
			FIELD_PREP(DSI_HOST_PHY_TMR_CLKHS2LP, 46) |
			FIELD_PREP(DSI_HOST_PHY_TMR_CLKLP2HS, 128));
	dsi_update_bits(host + DSI_HOST_PCKHDL_CFG,
			DSI_HOST_PCKHDL_CRC_RX_EN | DSI_HOST_PCKHDL_ECC_RX_EN |
			DSI_HOST_PCKHDL_EOTP_TX_EN | DSI_HOST_PCKHDL_EOTP_TX_LP_EN,
			DSI_HOST_PCKHDL_CRC_RX_EN | DSI_HOST_PCKHDL_ECC_RX_EN |
			DSI_HOST_PCKHDL_EOTP_TX_EN);

	to_div = dsi_round_div((u64)dsi->lane_mbps, 8 * DSI_DPI_TIMEOUT_CLK_MHZ);
	esc_div = dsi_round_div((u64)dsi->lane_mbps, 8 * DSI_DPI_ESCAPE_CLK_MHZ);
	writel((to_div << 8) | esc_div, host + DSI_HOST_CLKMGR_CFG);

	writel(0, host + DSI_HOST_TO_CNT_CFG);
	writel(0, host + DSI_HOST_HS_RD_TO_CNT);
	writel(0, host + DSI_HOST_LP_RD_TO_CNT);
	writel(0, host + DSI_HOST_HS_WR_TO_CNT);
	writel(0, host + DSI_HOST_LP_WR_TO_CNT);
	writel(0, host + DSI_HOST_BTA_TO_CNT);
	dsi_update_bits(host + DSI_HOST_PHY_TMR_RD_CFG, GENMASK(14, 0), 6000);

	dsi_update_bits(host + DSI_HOST_CMD_MODE_CFG,
			BIT(0) | DSI_HOST_CMD_ACK_RQST_EN | DSI_HOST_CMD_ALL_LP_TX,
			DSI_HOST_CMD_ACK_RQST_EN | DSI_HOST_CMD_ALL_LP_TX);

	dev_info(dsi->dev, "DSI host up: %u lanes @ %u Mbps\n",
		 dsi->lanes, dsi->lane_mbps);
	return 0;
}

int esp32p4_dsi_host_power_on(struct esp32p4_dsi *dsi)
{
	int ret;

	if (dsi->hw_ready)
		return 0;

	if (!dsi->fabric_managed) {
		ret = devm_esp32p4_mipi_fabric_get(dsi->dev);
		if (!ret)
			dsi->fabric_managed = true;
		else if (ret == -ENOENT)
			dsi_ldo_enable(dsi, 2500);
		else
			return dev_err_probe(dsi->dev, ret, "MIPI fabric power\n");
	}

	dsi_reset_pulse(dsi->clkrst + HP_SYS_HP_RST_EN0, HP_SYS_DSI_BRG_RST_EN);
	if (!dsi->fabric_managed)
		dsi_reset_pulse(dsi->clkrst + HP_SYS_HP_RST_EN0, HP_SYS_GDMA_RST_EN);

	ret = dsi_host_init(dsi);
	if (ret)
		return ret;

	dsi->hw_ready = true;
	return 0;
}

void esp32p4_dsi_power_off(struct esp32p4_dsi *dsi)
{
	if (dsi->hw_ready) {
		dsi_update_bits(dsi->bridge_base + DSI_BRG_EN, DSI_BRG_EN_DSI_EN, 0);
		writel(0, dsi->host_base + DSI_HOST_PWR_UP);
		dsi->hw_ready = false;
	}
	dsi_ldo_disable(dsi);
}

static int dsi_wait_fifo(struct esp32p4_dsi *dsi, u32 busy)
{
	u32 status;

	return readl_poll_timeout_atomic(dsi->host_base + DSI_HOST_CMD_PKT_STATUS,
					 status, !(status & busy), 1, DSI_FIFO_TIMEOUT_US);
}

static void dsi_gen_set_header(struct esp32p4_dsi *dsi, u8 vc, u8 dt,
			       u8 msb, u8 lsb)
{
	writel((msb << 16) | (lsb << 8) | (vc << 6) | dt,
	       dsi->host_base + DSI_HOST_GEN_HDR);
}

static int dsi_gen_write_payload(struct esp32p4_dsi *dsi, u32 word)
{
	int ret = dsi_wait_fifo(dsi, DSI_HOST_CMD_GEN_PLD_W_FULL);

	if (ret)
		return ret;
	writel(word, dsi->host_base + DSI_HOST_GEN_PLD_DATA);
	return 0;
}

static ssize_t dsi_write_packet(struct esp32p4_dsi *dsi,
				const struct mipi_dsi_msg *msg)
{
	const u8 *tx = msg->tx_buf;
	size_t len = msg->tx_len;
	u8 dt = msg->type;
	u8 lsb = 0, msb = 0;
	int ret;

	if (len > 2 || dt == MIPI_DSI_DCS_LONG_WRITE ||
	    dt == MIPI_DSI_GENERIC_LONG_WRITE) {
		size_t remain = len;
		const u8 *p = tx;

		while (remain >= 4) {
			u32 word;

			memcpy(&word, p, 4);
			ret = dsi_gen_write_payload(dsi, word);
			if (ret)
				return ret;
			p += 4;
			remain -= 4;
		}
		if (remain) {
			u32 word = 0;

			memcpy(&word, p, remain);
			ret = dsi_gen_write_payload(dsi, word);
			if (ret)
				return ret;
		}
		lsb = len & 0xff;
		msb = (len >> 8) & 0xff;
	} else {
		if (len >= 1)
			lsb = tx[0];
		if (len >= 2)
			msb = tx[1];
	}

	ret = dsi_wait_fifo(dsi, DSI_HOST_CMD_GEN_CMD_FULL);
	if (ret)
		return ret;
	dsi_gen_set_header(dsi, msg->channel, dt, msb, lsb);
	return len;
}

static ssize_t dsi_read_packet(struct esp32p4_dsi *dsi,
			       const struct mipi_dsi_msg *msg)
{
	u8 *rx = msg->rx_buf;
	u16 len = msg->rx_len;
	const u8 *tx = msg->tx_buf;
	bool is_zero_param = (msg->type == MIPI_DSI_GENERIC_READ_REQUEST_0_PARAM);
	bool was_video_mode;
	u8 lsb = 0, msb = 0;
	u32 data, i, counter = 0;
	int ret;

	if (!rx || !len)
		return -EINVAL;
	if (!is_zero_param && (!tx || msg->tx_len < 1))
		return -EINVAL;
	if (!is_zero_param) {
		lsb = tx[0];
		if (msg->tx_len >= 2)
			msb = tx[1];
	}

	ret = dsi_wait_fifo(dsi, DSI_HOST_CMD_GEN_CMD_FULL);
	if (ret)
		return ret;
	dsi_gen_set_header(dsi, msg->channel,
			   MIPI_DSI_SET_MAXIMUM_RETURN_PACKET_SIZE,
			   (len >> 8) & 0xff, len & 0xff);

	was_video_mode = !(readl(dsi->host_base + DSI_HOST_MODE_CFG) &
			   DSI_HOST_MODE_CFG_CMD_VIDEO);
	dsi_update_bits(dsi->host_base + DSI_HOST_MODE_CFG,
			DSI_HOST_MODE_CFG_CMD_VIDEO, DSI_HOST_MODE_CFG_CMD_VIDEO);
	dsi_update_bits(dsi->host_base + DSI_HOST_PCKHDL_CFG,
			DSI_HOST_PCKHDL_BTA_EN, DSI_HOST_PCKHDL_BTA_EN);
	dsi_update_bits(dsi->host_base + DSI_HOST_GEN_VCID,
			GENMASK(1, 0), msg->channel);

	ret = dsi_wait_fifo(dsi, DSI_HOST_CMD_GEN_CMD_FULL);
	if (ret)
		goto out_restore;
	dsi_gen_set_header(dsi, msg->channel, msg->type, msb, lsb);

	ret = dsi_wait_fifo(dsi, DSI_HOST_CMD_GEN_RD_CMD_BUSY |
			    DSI_HOST_CMD_GEN_PLD_R_EMPTY);
	if (ret)
		goto out_restore;

	while (!(readl(dsi->host_base + DSI_HOST_CMD_PKT_STATUS) &
		 DSI_HOST_CMD_GEN_PLD_R_EMPTY)) {
		data = readl(dsi->host_base + DSI_HOST_GEN_PLD_DATA);
		for (i = 0; i < 4 && counter < len; i++)
			rx[counter++] = (data >> (8 * i)) & 0xff;
		if (counter >= len)
			break;
	}

	for (i = 0; i < 64 &&
	     !(readl(dsi->host_base + DSI_HOST_CMD_PKT_STATUS) &
	       DSI_HOST_CMD_GEN_PLD_R_EMPTY); i++)
		(void)readl(dsi->host_base + DSI_HOST_GEN_PLD_DATA);

	ret = counter < len ? -EIO : counter;

out_restore:
	if (was_video_mode)
		dsi_update_bits(dsi->host_base + DSI_HOST_MODE_CFG,
				DSI_HOST_MODE_CFG_CMD_VIDEO, 0);
	return ret;
}

static ssize_t esp32p4_dsi_transfer(struct mipi_dsi_host *host,
				    const struct mipi_dsi_msg *msg)
{
	struct esp32p4_dsi *dsi = host_to_p4_dsi(host);
	ssize_t ret;

	mutex_lock(&dsi->cmd_lock);
	if (!dsi->hw_ready) {
		ret = esp32p4_dsi_host_power_on(dsi);
		if (ret)
			goto out;
	}

	switch (msg->type) {
	case MIPI_DSI_DCS_SHORT_WRITE:
	case MIPI_DSI_DCS_SHORT_WRITE_PARAM:
	case MIPI_DSI_DCS_LONG_WRITE:
	case MIPI_DSI_GENERIC_SHORT_WRITE_0_PARAM:
	case MIPI_DSI_GENERIC_SHORT_WRITE_1_PARAM:
	case MIPI_DSI_GENERIC_SHORT_WRITE_2_PARAM:
	case MIPI_DSI_GENERIC_LONG_WRITE:
	case MIPI_DSI_SET_MAXIMUM_RETURN_PACKET_SIZE:
		ret = dsi_write_packet(dsi, msg);
		break;
	case MIPI_DSI_DCS_READ:
	case MIPI_DSI_GENERIC_READ_REQUEST_0_PARAM:
	case MIPI_DSI_GENERIC_READ_REQUEST_1_PARAM:
	case MIPI_DSI_GENERIC_READ_REQUEST_2_PARAM:
		ret = dsi_read_packet(dsi, msg);
		break;
	default:
		ret = -EINVAL;
		break;
	}
out:
	mutex_unlock(&dsi->cmd_lock);
	return ret;
}

static int esp32p4_dsi_attach(struct mipi_dsi_host *host,
			      struct mipi_dsi_device *device)
{
	struct esp32p4_dsi *dsi = host_to_p4_dsi(host);
	struct drm_panel *panel;

	if (dsi->device)
		return -EBUSY;

	if (device->lanes < 1 || device->lanes > 2) {
		dev_err(dsi->dev, "unsupported lane count %u\n", device->lanes);
		return -EINVAL;
	}

	panel = of_drm_find_panel(device->dev.of_node);
	if (IS_ERR(panel))
		return PTR_ERR(panel);

	dsi->device = device;
	dsi->panel = panel;
	dsi->lanes = device->lanes;
	dsi->lane_mbps = device->hs_rate ?
		div_u64(device->hs_rate, 1000000) : DSI_DEFAULT_LANE_MBPS;

	dev_info(dsi->dev, "attached panel %pOF (%u lanes, %u Mbps/lane)\n",
		 device->dev.of_node, dsi->lanes, dsi->lane_mbps);

	if (dsi->ops && dsi->ops->panel_attached)
		dsi->ops->panel_attached(dsi->priv, panel);
	return 0;
}

static int esp32p4_dsi_detach(struct mipi_dsi_host *host,
			      struct mipi_dsi_device *device)
{
	struct esp32p4_dsi *dsi = host_to_p4_dsi(host);

	if (dsi->device != device)
		return -EINVAL;

	if (dsi->ops && dsi->ops->panel_detached)
		dsi->ops->panel_detached(dsi->priv);

	dsi->panel = NULL;
	dsi->device = NULL;
	return 0;
}

static const struct mipi_dsi_host_ops esp32p4_dsi_host_ops = {
	.attach = esp32p4_dsi_attach,
	.detach = esp32p4_dsi_detach,
	.transfer = esp32p4_dsi_transfer,
};

/* ------------------------------------------------------------------------- */
/* DPI timing and VDMA                                                       */
/* ------------------------------------------------------------------------- */

int esp32p4_dsi_configure_mode(struct esp32p4_dsi *dsi,
			       const struct drm_display_mode *mode)
{
	void __iomem *host = dsi->host_base;
	void __iomem *brg = dsi->bridge_base;
	u32 hsa = mode->hsync_end - mode->hsync_start;
	u32 hbp = mode->htotal - mode->hsync_end;
	u32 vsa = mode->vsync_end - mode->vsync_start;
	u32 vbp = mode->vtotal - mode->vsync_end;
	u32 vfp = mode->vsync_start - mode->vdisplay;
	u32 dpi_bits_mhz, dpi_line_unit, htotal, host_hsw, host_hbp;
	u32 pixel_bits, block_size;
	u64 frame_bytes;
	int ret;

	dsi->width = mode->hdisplay;
	dsi->height = mode->vdisplay;
	dsi->dpi_mhz = mode->clock ? DIV_ROUND_CLOSEST(mode->clock, 1000) : 48;
	frame_bytes = (u64)dsi->width * dsi->height * 2;
	if (!frame_bytes || (frame_bytes % 8))
		return -EINVAL;
	block_size = frame_bytes / 8;
	if (!block_size || block_size > GENMASK(21, 0))
		return -EINVAL;
	dsi->block_size = block_size;

	if (!dsi->hw_ready) {
		ret = esp32p4_dsi_host_power_on(dsi);
		if (ret)
			return ret;
	}

	dsi_update_bits(host + DSI_HOST_DPI_VCID, GENMASK(1, 0), 0);
	dsi_update_bits(host + DSI_HOST_DPI_COLOR_CODING, GENMASK(3, 0),
			DSI_COLOR_CODE_16BIT_CONFIG1);
	writel(0, host + DSI_HOST_DPI_CFG_POL);

	dsi_update_bits(host + DSI_HOST_VID_MODE_CFG,
			DSI_HOST_VID_LP_HBP_EN | DSI_HOST_VID_LP_HFP_EN |
			DSI_HOST_VID_LP_VSA_EN | DSI_HOST_VID_LP_VBP_EN |
			DSI_HOST_VID_LP_VFP_EN | DSI_HOST_VID_LP_VACT_EN |
			DSI_HOST_VID_LP_CMD_EN | DSI_HOST_VID_FRAME_BTA_ACK_EN |
			DSI_HOST_VID_MODE_TYPE,
			DSI_HOST_VID_LP_HBP_EN | DSI_HOST_VID_LP_HFP_EN |
			DSI_HOST_VID_LP_VSA_EN | DSI_HOST_VID_LP_VBP_EN |
			DSI_HOST_VID_LP_VFP_EN | DSI_HOST_VID_LP_VACT_EN |
			DSI_HOST_VID_LP_CMD_EN | DSI_HOST_VID_FRAME_BTA_ACK_EN |
			FIELD_PREP(DSI_HOST_VID_MODE_TYPE, DSI_LL_VIDEO_BURST_SYNC_PULSES));
	writel(dsi->width, host + DSI_HOST_VID_PKT_SIZE);
	writel(0, host + DSI_HOST_VID_NUM_CHUNKS);
	writel(0, host + DSI_HOST_VID_NULL_SIZE);

	dpi_bits_mhz = dsi->dpi_mhz * 8;
	dpi_line_unit = dpi_bits_mhz / gcd(dpi_bits_mhz, dsi->lane_mbps);
	htotal = roundup(mode->htotal, dpi_line_unit);
	host_hsw = dsi_round_div((u64)hsa * dsi->lane_mbps, dpi_bits_mhz);
	host_hbp = dsi_round_div((u64)hbp * dsi->lane_mbps, dpi_bits_mhz);

	writel(host_hsw, host + DSI_HOST_VID_HSA_TIME);
	writel(host_hbp, host + DSI_HOST_VID_HBP_TIME);
	writel(div_u64((u64)htotal * dsi->lane_mbps, dpi_bits_mhz),
	       host + DSI_HOST_VID_HLINE_TIME);

	writel(FIELD_PREP(DSI_BRG_CFG_HI_MASK, dsi->width) |
	       FIELD_PREP(DSI_BRG_CFG_LO_MASK, htotal), brg + DSI_BRG_DPI_H_CFG0);
	writel(FIELD_PREP(DSI_BRG_CFG_HI_MASK, hsa) |
	       FIELD_PREP(DSI_BRG_CFG_LO_MASK, hbp), brg + DSI_BRG_DPI_H_CFG1);

	writel(vsa, host + DSI_HOST_VID_VSA_LINES);
	writel(vbp, host + DSI_HOST_VID_VBP_LINES);
	writel(dsi->height, host + DSI_HOST_VID_VACTIVE_LINES);
	writel(vfp, host + DSI_HOST_VID_VFP_LINES);

	writel(FIELD_PREP(DSI_BRG_CFG_HI_MASK, dsi->height) |
	       FIELD_PREP(DSI_BRG_CFG_LO_MASK, vsa + vbp + dsi->height + vfp),
	       brg + DSI_BRG_DPI_V_CFG0);
	writel(FIELD_PREP(DSI_BRG_CFG_HI_MASK, vsa) |
	       FIELD_PREP(DSI_BRG_CFG_LO_MASK, vbp), brg + DSI_BRG_DPI_V_CFG1);

	pixel_bits = dsi->width * dsi->height * 16;
	writel(FIELD_PREP(DSI_BRG_RAW_NUM_TOTAL, (pixel_bits + 63) / 64) |
	       (pixel_bits % 64 ? DSI_BRG_UNALIGN_64BIT_EN : 0) |
	       DSI_BRG_RAW_NUM_TOTAL_SET, brg + DSI_BRG_RAW_NUM_CFG);
	dsi_update_bits(brg + DSI_BRG_DPI_MISC_CFG,
			DSI_BRG_FIFO_UNDERRUN_DISCARD | DSI_BRG_DPI_EN, 0);
	dsi_update_bits(brg + DSI_BRG_PIXEL_TYPE,
			DSI_BRG_PIXEL_RAW_TYPE | DSI_BRG_PIXEL_DATA_IN_TYPE |
			DSI_BRG_PIXEL_DPI_TYPE | DSI_BRG_PIXEL_DPI_CONFIG,
			FIELD_PREP(DSI_BRG_PIXEL_RAW_TYPE, 2) |
			FIELD_PREP(DSI_BRG_PIXEL_DPI_TYPE, 2));
	dsi_update_bits(brg + DSI_BRG_DMA_FLOW_CTRL,
			DSI_BRG_DMA_FLOW_CTRL_BIT | DSI_BRG_DMA_FLOW_MULTIBLK_NUM,
			FIELD_PREP(DSI_BRG_DMA_FLOW_CTRL_BIT, DSI_LL_FLOW_CONTROLLER_DMA) |
			FIELD_PREP(DSI_BRG_DMA_FLOW_MULTIBLK_NUM, 1));
	dsi_update_bits(brg + DSI_BRG_DMA_FRAME_INTERVAL,
			DSI_BRG_DMA_MULTIBLK_EN, 0);
	dsi_update_bits(brg + DSI_BRG_DMA_REQ_CFG,
			DSI_BRG_DMA_BURST_LEN,
			FIELD_PREP(DSI_BRG_DMA_BURST_LEN, DSI_BRIDGE_BURST_WORDS));
	dsi_update_bits(brg + DSI_BRG_RAW_BUF_AE_THRD,
			DSI_BRG_RAW_BUF_AE_THRD_MASK,
			FIELD_PREP(DSI_BRG_RAW_BUF_AE_THRD_MASK, DSI_BRIDGE_PREFILL_WORDS));
	dsi_update_bits(brg + DSI_BRG_EN, DSI_BRG_EN_DSI_EN, DSI_BRG_EN_DSI_EN);
	writel(0, brg + DSI_BRG_INT_ENA);
	writel(UINT_MAX, brg + DSI_BRG_INT_CLR);
	dsi_update_bits(brg + DSI_BRG_DPI_CFG_UPDATE,
			DSI_BRG_DPI_CFG_UPDATE_BIT, DSI_BRG_DPI_CFG_UPDATE_BIT);

	if (!dsi->dma_ready) {
		void __iomem *ch = dsi->gdma_ch;

		if (!dsi->fabric_managed) {
			u32 status;
			int ret;

			dsi_update_bits(dsi->gdma_base + DW_GDMA_RESET0,
					DW_GDMA_RESET0_RST, DW_GDMA_RESET0_RST);
			ret = readl_poll_timeout_atomic(dsi->gdma_base + DW_GDMA_RESET0,
							status, !(status & DW_GDMA_RESET0_RST),
							1, 1000);
			if (ret)
				return ret;
			dsi_update_bits(dsi->gdma_base + DW_GDMA_CFG0,
					DW_GDMA_CFG0_EN | DW_GDMA_CFG0_INT_EN,
					DW_GDMA_CFG0_EN | DW_GDMA_CFG0_INT_EN);
		}
		dsi_update_bits(ch + DW_GDMA_CH_CFG0,
				DW_GDMA_CFG0_SRC_MULTBLK_TYPE | DW_GDMA_CFG0_DST_MULTBLK_TYPE,
				FIELD_PREP(DW_GDMA_CFG0_SRC_MULTBLK_TYPE, DSI_DMA_MULTBLK_LINKED) |
				FIELD_PREP(DW_GDMA_CFG0_DST_MULTBLK_TYPE, DSI_DMA_MULTBLK_LINKED));
		dsi_update_bits(ch + DW_GDMA_CH_CFG1,
				DW_GDMA_CFG1_TT_FC | DW_GDMA_CFG1_HS_SEL_SRC |
				DW_GDMA_CFG1_HS_SEL_DST | DW_GDMA_CFG1_SRC_PER |
				DW_GDMA_CFG1_DST_PER | DW_GDMA_CFG1_CH_PRIOR |
				DW_GDMA_CFG1_SRC_OSR_LMT | DW_GDMA_CFG1_DST_OSR_LMT,
				FIELD_PREP(DW_GDMA_CFG1_TT_FC, 1) |
				FIELD_PREP(DW_GDMA_CFG1_SRC_PER, DSI_GDMA_HW_HANDSHAKE_DSI) |
				FIELD_PREP(DW_GDMA_CFG1_DST_PER, DSI_GDMA_HW_HANDSHAKE_DSI) |
				FIELD_PREP(DW_GDMA_CFG1_CH_PRIOR, 3) |
				FIELD_PREP(DW_GDMA_CFG1_SRC_OSR_LMT, 5 - 1) |
				FIELD_PREP(DW_GDMA_CFG1_DST_OSR_LMT, 2 - 1));
		writel(0, ch + DW_GDMA_CH_SSTATAR0);
		writel(0, ch + DW_GDMA_CH_DSTATAR0);
		esp32p4_dw_gdma_ch_irq_mask(ch, 0, 0);
		esp32p4_dw_gdma_ch_irq_clear(ch, U32_MAX);
		dsi->dma_ready = true;
	}

	dev_info(dsi->dev,
		 "DPI configured %ux%u RGB565, dpi=%u MHz, htotal=%u vtotal=%u\n",
		 dsi->width, dsi->height, dsi->dpi_mhz,
		 htotal, vsa + vbp + dsi->height + vfp);
	return 0;
}

static void dsi_channel_disable(struct esp32p4_dsi *dsi)
{
	esp32p4_dw_gdma_ch_disable(dsi->gdma_base, DSI_GDMA_CHANNEL);
}

static void dsi_channel_enable(struct esp32p4_dsi *dsi)
{
	esp32p4_dw_gdma_ch_enable(dsi->gdma_base, DSI_GDMA_CHANNEL);
}

static void dsi_lli_rearm(struct esp32p4_dsi *dsi)
{
	struct esp32p4_dw_gdma_lli *lli = dsi->lli;

	lli->sar_lo = lower_32_bits(dsi->fb_dma);
	lli->ctl_hi |= DW_GDMA_CTL1_LLI_LAST | DW_GDMA_CTL1_LLI_VALID;
	dma_wmb();

	writel(FIELD_PREP(DW_GDMA_LLP0_LMS, DSI_GDMA_MASTER_PORT_MEMORY) |
	       (lower_32_bits(dsi->lli_dma) & DW_GDMA_LLP0_LOC0),
	       dsi->gdma_ch + DW_GDMA_CH_LLP0);
	writel(0, dsi->gdma_ch + DW_GDMA_CH_LLP1);
	dsi_channel_enable(dsi);
}

static void dsi_dma_program(struct esp32p4_dsi *dsi)
{
	u32 ctl0 = FIELD_PREP(DW_GDMA_CTL0_SMS, DSI_GDMA_MASTER_PORT_MEMORY) |
		   FIELD_PREP(DW_GDMA_CTL0_DMS, DSI_GDMA_MASTER_PORT_DSI) |
		   DW_GDMA_CTL0_DINC |
		   FIELD_PREP(DW_GDMA_CTL0_SRC_TR_WIDTH, 3) |
		   FIELD_PREP(DW_GDMA_CTL0_DST_TR_WIDTH, 3) |
		   FIELD_PREP(DW_GDMA_CTL0_SRC_MSIZE, 8) |
		   FIELD_PREP(DW_GDMA_CTL0_DST_MSIZE, 7);
	u32 ctl1 = DW_GDMA_CTL1_ARLEN_EN |
		   FIELD_PREP(DW_GDMA_CTL1_ARLEN, 16 - 1) |
		   DW_GDMA_CTL1_AWLEN_EN |
		   FIELD_PREP(DW_GDMA_CTL1_AWLEN, 16 - 1) |
		   DW_GDMA_CTL1_LLI_LAST | DW_GDMA_CTL1_LLI_VALID;
	struct esp32p4_dw_gdma_lli *lli = dsi->lli;

	memset(lli, 0, sizeof(*lli));
	lli->sar_lo = lower_32_bits(dsi->fb_dma);
	lli->dar_lo = DSI_BRIDGE_MEM_BASE;
	lli->block_ts_lo = FIELD_PREP(DW_GDMA_CH_BLOCK_TS_MASK, dsi->block_size - 1);
	lli->ctl_lo = ctl0;
	lli->ctl_hi = ctl1;
	lli->llp_lo = FIELD_PREP(DW_GDMA_LLP0_LMS, DSI_GDMA_MASTER_PORT_MEMORY);
	dma_wmb();
}

int esp32p4_dsi_start(struct esp32p4_dsi *dsi)
{
	u32 events = DSI_DMA_EVENT_ERRORS | DSI_DMA_EVENT_FRAME_DONE;
	unsigned long flags;
	u32 depth;
	int ret = 0;

	spin_lock_irqsave(&dsi->lock, flags);
	if (!dsi->hw_ready || !dsi->dma_ready) {
		ret = -ENODEV;
		goto out;
	}
	if (dsi->started || dsi->fatal) {
		ret = dsi->fatal ? -EIO : 0;
		goto out;
	}
	if (!dsi->fb_dma) {
		ret = -EINVAL;
		goto out;
	}

	writel(UINT_MAX, dsi->bridge_base + DSI_BRG_INT_CLR);
	dma_wmb();
	esp32p4_dw_gdma_ch_irq_clear(dsi->gdma_ch, UINT_MAX);
	esp32p4_dw_gdma_ch_irq_mask(dsi->gdma_ch, events, events);
	dsi_dma_program(dsi);
	dsi_lli_rearm(dsi);

	ret = readl_poll_timeout_atomic(dsi->bridge_base + DSI_BRG_FIFO_FLOW_STATUS,
					depth, (depth & GENMASK(13, 0)) >=
					DSI_BRIDGE_PREFILL_WORDS,
					1, DSI_BRIDGE_PREFILL_US);
	if (ret) {
		dsi_channel_disable(dsi);
		esp32p4_dw_gdma_ch_irq_mask(dsi->gdma_ch, events, 0);
		esp32p4_dw_gdma_ch_irq_clear(dsi->gdma_ch, UINT_MAX);
		dev_err(dsi->dev, "VDMA failed to prefill DSI FIFO (depth %u)\n",
			depth);
		goto out;
	}

	dsi_update_bits(dsi->host_base + DSI_HOST_MODE_CFG,
			DSI_HOST_MODE_CFG_CMD_VIDEO, 0);
	dsi_update_bits(dsi->bridge_base + DSI_BRG_DPI_MISC_CFG,
			DSI_BRG_DPI_EN, DSI_BRG_DPI_EN);
	dsi_update_bits(dsi->bridge_base + DSI_BRG_DPI_CFG_UPDATE,
			DSI_BRG_DPI_CFG_UPDATE_BIT, DSI_BRG_DPI_CFG_UPDATE_BIT);
	dsi->started = true;
out:
	spin_unlock_irqrestore(&dsi->lock, flags);
	return ret;
}

int esp32p4_dsi_queue_frame(struct esp32p4_dsi *dsi, dma_addr_t dma)
{
	unsigned long flags;
	u64 bytes = (u64)dsi->width * dsi->height * 2;
	int ret = 0;

	if (!dma || (dma & 7) || dma > U32_MAX ||
	    bytes > (u64)U32_MAX + 1 - dma)
		return -EINVAL;

	spin_lock_irqsave(&dsi->lock, flags);
	if (dsi->fatal)
		ret = -EIO;
	else if (dsi->started)
		dsi->pending_dma = dma;
	else
		dsi->fb_dma = dma;
	spin_unlock_irqrestore(&dsi->lock, flags);
	return ret;
}

int esp32p4_dsi_stop(struct esp32p4_dsi *dsi)
{
	unsigned long flags;
	int ret;

	if (!dsi->hw_ready)
		return 0;

	spin_lock_irqsave(&dsi->lock, flags);
	esp32p4_dw_gdma_ch_irq_mask(dsi->gdma_ch, 0, 0);
	dsi_update_bits(dsi->bridge_base + DSI_BRG_DPI_MISC_CFG,
			DSI_BRG_DPI_EN, 0);
	dsi_update_bits(dsi->bridge_base + DSI_BRG_DPI_CFG_UPDATE,
			DSI_BRG_DPI_CFG_UPDATE_BIT, DSI_BRG_DPI_CFG_UPDATE_BIT);
	ret = esp32p4_dw_gdma_ch_stop_poll(dsi->gdma_base, DSI_GDMA_CHANNEL, 1000);
	dsi_update_bits(dsi->host_base + DSI_HOST_MODE_CFG,
			DSI_HOST_MODE_CFG_CMD_VIDEO, DSI_HOST_MODE_CFG_CMD_VIDEO);
	esp32p4_dw_gdma_ch_irq_clear(dsi->gdma_ch, UINT_MAX);
	if (dsi->lli) {
		dsi->lli->ctl_hi &= ~DW_GDMA_CTL1_LLI_VALID;
		dma_wmb();
	}
	dsi->started = false;
	dsi->pending_dma = 0;
	spin_unlock_irqrestore(&dsi->lock, flags);
	return ret;
}

int esp32p4_dsi_irq(struct esp32p4_dsi *dsi)
{
	void __iomem *ch = dsi->gdma_ch;
	unsigned long flags;
	u32 status;
	int ret = 0;

	spin_lock_irqsave(&dsi->lock, flags);
	if (!dsi->started)
		goto out;
	status = esp32p4_dw_gdma_ch_irq_status(ch);
	if (!status)
		goto out;
	esp32p4_dw_gdma_ch_irq_clear(ch, status);

	if (status & DSI_DMA_EVENT_ERRORS) {
		dev_err_ratelimited(dsi->dev, "VDMA error, status=0x%08x\n",
				    status);
		esp32p4_dw_gdma_ch_irq_mask(ch, 0, 0);
		dsi_update_bits(dsi->bridge_base + DSI_BRG_DPI_MISC_CFG,
				DSI_BRG_DPI_EN, 0);
		dsi_update_bits(dsi->bridge_base + DSI_BRG_DPI_CFG_UPDATE,
				DSI_BRG_DPI_CFG_UPDATE_BIT, DSI_BRG_DPI_CFG_UPDATE_BIT);
		dsi_channel_disable(dsi);
		dsi->fatal = true;
		ret = -EIO;
		goto out;
	}

	if (!(status & DSI_DMA_EVENT_FRAME_DONE))
		goto out;

	if (dsi->pending_dma) {
		dsi->fb_dma = dsi->pending_dma;
		dsi->pending_dma = 0;
	}
	dsi_lli_rearm(dsi);
	ret = 1;
out:
	spin_unlock_irqrestore(&dsi->lock, flags);
	return ret;
}

unsigned int esp32p4_dsi_irq_number(struct esp32p4_dsi *dsi)
{
	return dsi->irq;
}

struct drm_panel *esp32p4_dsi_get_panel(struct esp32p4_dsi *dsi)
{
	return dsi->panel;
}

unsigned int esp32p4_dsi_get_lanes(struct esp32p4_dsi *dsi)
{
	return dsi->lanes;
}

unsigned int esp32p4_dsi_get_lane_mbps(struct esp32p4_dsi *dsi)
{
	return dsi->lane_mbps;
}

void esp32p4_dsi_report_link(struct esp32p4_dsi *dsi)
{
	u8 errors, power;
	struct mipi_dsi_msg msg = {
		.channel = 0,
		.type = MIPI_DSI_DCS_READ,
		.tx_len = 1,
		.rx_len = 1,
	};
	u8 cmd;

	cmd = 0x05;
	msg.tx_buf = &cmd;
	msg.rx_buf = &errors;
	if (esp32p4_dsi_transfer(&dsi->dsi_host, &msg) < 0)
		return;
	cmd = 0x0a;
	msg.rx_buf = &power;
	if (esp32p4_dsi_transfer(&dsi->dsi_host, &msg) < 0)
		return;
	dev_info(dsi->dev, "panel DSI error count %#02x, power mode %#02x\n",
		 errors, power);
}

static int dsi_map_irq(struct esp32p4_dsi *dsi)
{
	struct device_node *np = dsi->dev->of_node;
	struct device_node *parent = of_irq_find_parent(np);
	struct irq_domain *domain = parent ? irq_find_host(parent) : NULL;
	unsigned int irq;

	of_node_put(parent);
	if (domain) {
		irq = irq_create_mapping(domain, DSI_GDMA_HWIRQ);
		if (irq) {
			irq_set_irq_type(irq, IRQ_TYPE_LEVEL_HIGH);
			dsi->irq = irq;
			return 0;
		}
	}

	irq = platform_get_irq(to_platform_device(dsi->dev), 0);
	if ((int)irq < 0)
		return irq;
	dsi->irq = irq;
	return 0;
}

static void __iomem *dsi_ioremap_shared(struct platform_device *pdev,
					const char *name,
					resource_size_t min_size)
{
	struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	if (!res || resource_size(res) < min_size)
		return NULL;
	/* Non-exclusive mapping: clkrst/vdma/pmu/efuse are shared across blocks. */
	return devm_ioremap(&pdev->dev, res->start, resource_size(res));
}

struct esp32p4_dsi *esp32p4_dsi_create(struct device *dev,
				       const struct esp32p4_dsi_ops *ops,
				       void *priv)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct esp32p4_dsi *dsi;
	int ret;

	dsi = devm_kzalloc(dev, sizeof(*dsi), GFP_KERNEL);
	if (!dsi)
		return ERR_PTR(-ENOMEM);

	dsi->dev = dev;
	dsi->ops = ops;
	dsi->priv = priv;
	dsi->lanes = 2;
	dsi->lane_mbps = DSI_DEFAULT_LANE_MBPS;
	spin_lock_init(&dsi->lock);
	mutex_init(&dsi->cmd_lock);

	ret = devm_clk_bulk_get_all_enabled(dev, &dsi->clocks);
	if (ret < 0)
		return ERR_PTR(ret);

	dsi->host_base = dsi_ioremap_shared(pdev, "host", 0x1000);
	dsi->clkrst = dsi_ioremap_shared(pdev, "clkrst", 0x1000);
	dsi->gdma_base = dsi_ioremap_shared(pdev, "vdma", 0x500);
	dsi->pmu = dsi_ioremap_shared(pdev, "pmu", 0x400);
	dsi->efuse = dsi_ioremap_shared(pdev, "efuse", 0x100);
	if (!dsi->host_base || !dsi->clkrst || !dsi->gdma_base ||
	    !dsi->pmu || !dsi->efuse)
		return ERR_PTR(-ENODEV);

	dsi->bridge_base = dsi->host_base + DSI_BRIDGE_OFFSET;
	dsi->gdma_ch = dsi->gdma_base + DW_GDMA_CH_BASE(DSI_GDMA_CHANNEL);

	ret = dma_set_coherent_mask(dev, DMA_BIT_MASK(32));
	if (ret)
		return ERR_PTR(ret);

	dsi->lli = dma_alloc_coherent(dev, sizeof(*dsi->lli), &dsi->lli_dma,
				      GFP_KERNEL);
	if (!dsi->lli)
		return ERR_PTR(-ENOMEM);

	ret = dsi_map_irq(dsi);
	if (ret) {
		dma_free_coherent(dev, sizeof(*dsi->lli), dsi->lli, dsi->lli_dma);
		dsi->lli = NULL;
		return ERR_PTR(ret);
	}

	dsi->dsi_host.dev = dev;
	dsi->dsi_host.ops = &esp32p4_dsi_host_ops;
	return dsi;
}

int esp32p4_dsi_register_host(struct esp32p4_dsi *dsi)
{
	int ret;

	if (dsi->host_registered)
		return 0;
	ret = mipi_dsi_host_register(&dsi->dsi_host);
	if (ret)
		return ret;
	dsi->host_registered = true;
	return 0;
}

void esp32p4_dsi_unregister_host(struct esp32p4_dsi *dsi)
{
	if (!dsi->host_registered)
		return;
	/*
	 * Unregister any attached DSI child before mipi_dsi_host_unregister():
	 * upstream mipi_dsi_remove_device_fn() detaches first and then calls
	 * panel->remove(), which triggers WARN_ON(!dsi->attached) inside
	 * mipi_dsi_detach() for panel drivers that detach on remove.
	 */
	if (dsi->device) {
		struct mipi_dsi_device *dev = dsi->device;

		get_device(&dev->dev);
		mipi_dsi_device_unregister(dev);
		put_device(&dev->dev);
	}
	mipi_dsi_host_unregister(&dsi->dsi_host);
	dsi->host_registered = false;
}

int esp32p4_dsi_destroy(struct esp32p4_dsi *dsi)
{
	int ret = 0;

	if (!dsi)
		return 0;

	esp32p4_dsi_unregister_host(dsi);
	if (dsi->hw_ready)
		ret = esp32p4_dsi_stop(dsi);
	esp32p4_dsi_power_off(dsi);

	if (!ret && dsi->lli)
		dma_free_coherent(dsi->dev, sizeof(*dsi->lli), dsi->lli,
				  dsi->lli_dma);
	return ret;
}
