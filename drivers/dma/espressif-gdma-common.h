/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Shared Espressif GDMA descriptor control bits and linked-list helpers
 * used by both AXI GDMA and AHB GDMA drivers.
 */
#ifndef _ESPRESSIF_GDMA_COMMON_H
#define _ESPRESSIF_GDMA_COMMON_H

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/dmaengine.h>
#include <linux/io.h>
#include <linux/types.h>

#define ESPRESSIF_GDMA_DESC_SIZE	GENMASK(11, 0)
#define ESPRESSIF_GDMA_DESC_LENGTH	GENMASK(23, 12)
#define ESPRESSIF_GDMA_DESC_SUC_EOF	BIT(30)
#define ESPRESSIF_GDMA_DESC_OWNER_DMA	BIT(31)

static inline u32 espressif_gdma_desc_ctl(u32 size, u32 len, bool eof)
{
	return FIELD_PREP(ESPRESSIF_GDMA_DESC_SIZE, size) |
	       FIELD_PREP(ESPRESSIF_GDMA_DESC_LENGTH, len) |
	       (eof ? ESPRESSIF_GDMA_DESC_SUC_EOF : 0) |
	       ESPRESSIF_GDMA_DESC_OWNER_DMA;
}

static inline void espressif_gdma_write_desc(void __iomem *hw, u32 ctl,
					     dma_addr_t buf, dma_addr_t next)
{
	writel(ctl, hw);
	writel(lower_32_bits(buf), hw + 4);
	writel(lower_32_bits(next), hw + 8);
}

#endif /* _ESPRESSIF_GDMA_COMMON_H */
