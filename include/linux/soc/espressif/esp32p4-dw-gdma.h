/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Minimal Synopsys DW-AXI-DMAC (DW-GDMA) register definitions for ESP32-P4.
 * Shared by MIPI-DSI and MIPI-CSI until migrated onto dmaengine.
 */
#ifndef _ESP32P4_DW_GDMA_H
#define _ESP32P4_DW_GDMA_H

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/types.h>

#define DW_GDMA_CFG0			0x0010
#define DW_GDMA_CFG0_EN			BIT(0)
#define DW_GDMA_CFG0_INT_EN		BIT(1)
#define DW_GDMA_CHEN0			0x0018
#define DW_GDMA_RESET0			0x0058
#define DW_GDMA_RESET0_RST		BIT(0)

#define DW_GDMA_CH_BASE(ch)		(0x0100 + (ch) * 0x0100)
#define DW_GDMA_CH_SAR0			0x0000
#define DW_GDMA_CH_SAR1			0x0004
#define DW_GDMA_CH_DAR0			0x0008
#define DW_GDMA_CH_DAR1			0x000c
#define DW_GDMA_CH_BLOCK_TS0		0x0010
#define DW_GDMA_CH_BLOCK_TS_MASK	GENMASK(21, 0)
#define DW_GDMA_CH_CTL0			0x0018
#define DW_GDMA_CH_CTL1			0x001c
#define DW_GDMA_CH_CFG0			0x0020
#define DW_GDMA_CH_CFG1			0x0024
#define DW_GDMA_CH_LLP0			0x0028
#define DW_GDMA_CH_LLP1			0x002c
#define DW_GDMA_CH_SSTATAR0		0x0070
#define DW_GDMA_CH_DSTATAR0		0x0078
#define DW_GDMA_CH_INT_ST_ENA0		0x0080
#define DW_GDMA_CH_INT_ST0		0x0088
#define DW_GDMA_CH_INT_SIG_ENA0		0x0090
#define DW_GDMA_CH_INT_CLR0		0x0098

#define DW_GDMA_CFG0_SRC_MULTBLK_TYPE	GENMASK(1, 0)
#define DW_GDMA_CFG0_DST_MULTBLK_TYPE	GENMASK(3, 2)

#define DW_GDMA_CFG1_TT_FC		GENMASK(2, 0)
#define DW_GDMA_CFG1_HS_SEL_SRC		BIT(3)
#define DW_GDMA_CFG1_HS_SEL_DST		BIT(4)
#define DW_GDMA_CFG1_SRC_PER		GENMASK(8, 7)
#define DW_GDMA_CFG1_DST_PER		GENMASK(13, 12)
#define DW_GDMA_CFG1_CH_PRIOR		GENMASK(19, 17)
#define DW_GDMA_CFG1_SRC_OSR_LMT	GENMASK(26, 23)
#define DW_GDMA_CFG1_DST_OSR_LMT	GENMASK(30, 27)

#define DW_GDMA_CTL0_SMS		BIT(0)
#define DW_GDMA_CTL0_DMS		BIT(2)
#define DW_GDMA_CTL0_SINC		BIT(4)
#define DW_GDMA_CTL0_DINC		BIT(6)
#define DW_GDMA_CTL0_SRC_TR_WIDTH	GENMASK(10, 8)
#define DW_GDMA_CTL0_DST_TR_WIDTH	GENMASK(13, 11)
#define DW_GDMA_CTL0_SRC_MSIZE		GENMASK(17, 14)
#define DW_GDMA_CTL0_DST_MSIZE		GENMASK(21, 18)

#define DW_GDMA_CTL1_ARLEN_EN		BIT(6)
#define DW_GDMA_CTL1_ARLEN		GENMASK(14, 7)
#define DW_GDMA_CTL1_AWLEN_EN		BIT(15)
#define DW_GDMA_CTL1_AWLEN		GENMASK(23, 16)
#define DW_GDMA_CTL1_IOC_BLKTFR		BIT(26)
#define DW_GDMA_CTL1_LLI_LAST		BIT(30)
#define DW_GDMA_CTL1_LLI_VALID		BIT(31)

#define DW_GDMA_LLP0_LMS		BIT(0)
#define DW_GDMA_LLP0_LOC0		GENMASK(31, 6)

struct esp32p4_dw_gdma_lli {
	u32 sar_lo;
	u32 sar_hi;
	u32 dar_lo;
	u32 dar_hi;
	u32 block_ts_lo;
	u32 reserved_14;
	u32 llp_lo;
	u32 llp_hi;
	u32 ctl_lo;
	u32 ctl_hi;
	u32 sstat;
	u32 dstat;
	u32 status_lo;
	u32 status_hi;
	u32 reserved_38;
	u32 reserved_3c;
} __aligned(64);

static inline void esp32p4_dw_gdma_ch_enable(void __iomem *base, unsigned int ch)
{
	writel(0x101U << ch, base + DW_GDMA_CHEN0);
}

static inline void esp32p4_dw_gdma_ch_disable(void __iomem *base, unsigned int ch)
{
	writel(0x100U << ch, base + DW_GDMA_CHEN0);
}

static inline int esp32p4_dw_gdma_ch_stop_poll(void __iomem *base, unsigned int ch,
					       unsigned long timeout_us)
{
	u32 status;

	esp32p4_dw_gdma_ch_disable(base, ch);
	return readl_poll_timeout_atomic(base + DW_GDMA_CHEN0, status,
					 !(status & BIT(ch)), 1, timeout_us);
}

static inline u32 esp32p4_dw_gdma_ch_irq_status(void __iomem *ch_base)
{
	return readl(ch_base + DW_GDMA_CH_INT_ST0);
}

static inline void esp32p4_dw_gdma_ch_irq_clear(void __iomem *ch_base, u32 mask)
{
	writel(mask, ch_base + DW_GDMA_CH_INT_CLR0);
}

static inline void esp32p4_dw_gdma_ch_irq_mask(void __iomem *ch_base, u32 st_ena,
					       u32 sig_ena)
{
	writel(st_ena, ch_base + DW_GDMA_CH_INT_ST_ENA0);
	writel(sig_ena, ch_base + DW_GDMA_CH_INT_SIG_ENA0);
}

#endif /* _ESP32P4_DW_GDMA_H */
