/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef ESP32P4_ISP_H
#define ESP32P4_ISP_H

#include <linux/io.h>

#if IS_ENABLED(CONFIG_VIDEO_ESP32P4_ISP)
void esp32p4_isp_update_bits(void __iomem *reg, u32 mask, u32 value);
#else
static inline void esp32p4_isp_update_bits(void __iomem *reg, u32 mask, u32 value)
{
	writel((readl(reg) & ~mask) | (value & mask), reg);
}
#endif

#endif
