/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef __SOC_MEDIATEK_MT8127_MMSYS_H
#define __SOC_MEDIATEK_MT8127_MMSYS_H

/*
 * MT8127 display output selection, from the vendor kernel's register map
 * (DISP_OUT_SEL, DISP_UFOE_SEL, DPI1_SEL). The DPI at 0x14014000 that
 * drives HDMI is the vendor's DPI1 and DDP_COMPONENT_DPI0 here.
 */
#define MT8127_DISP_REG_CONFIG_DISP_OUT_SEL	0x04c
#define MT8127_DISP_REG_CONFIG_DISP_UFOE_SEL	0x050
#define MT8127_DISP_REG_CONFIG_DPI1_SEL		0x064

#define MT8127_RDMA1_OUT_MASK			GENMASK(3, 2)
#define MT8127_RDMA1_OUT_TO_DPI1		(2 << 2)
#define MT8127_UFOE_SEL_MASK			BIT(0)
#define MT8127_UFOE_SEL_NOT_RDMA1		0
#define MT8127_DPI1_SEL_MASK			BIT(0)
#define MT8127_DPI1_SEL_IN_RDMA1		BIT(0)

static const struct mtk_mmsys_routes mt8127_mmsys_routing_table[] = {
	MMSYS_ROUTE(RDMA, 1, DPI, 0,
		    MT8127_DISP_REG_CONFIG_DISP_OUT_SEL,
		    MT8127_RDMA1_OUT_MASK, MT8127_RDMA1_OUT_TO_DPI1),
	/*
	 * With UFOE_SEL left at 1 the DPI pulls pixels from RDMA1 through
	 * the blanking intervals as well, which skews every line.
	 */
	MMSYS_ROUTE(RDMA, 1, DPI, 0,
		    MT8127_DISP_REG_CONFIG_DISP_UFOE_SEL,
		    MT8127_UFOE_SEL_MASK, MT8127_UFOE_SEL_NOT_RDMA1),
	MMSYS_ROUTE(RDMA, 1, DPI, 0,
		    MT8127_DISP_REG_CONFIG_DPI1_SEL,
		    MT8127_DPI1_SEL_MASK, MT8127_DPI1_SEL_IN_RDMA1),
};

#endif /* __SOC_MEDIATEK_MT8127_MMSYS_H */
