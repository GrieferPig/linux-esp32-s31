/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Shared Espressif CLIC core register layout (ESP32-P4 and ESP32-S31).
 * Verified against ESP-IDF a602e67b clic_reg.h.
 */
#ifndef _IRQ_ESP_CLIC_H
#define _IRQ_ESP_CLIC_H

#include <linux/bits.h>

#define CLIC_INT_CONFIG_OFF		0x0000U
#define CLIC_INT_INFO_OFF		0x0004U
#define CLIC_INT_THRESH_OFF		0x0008U

#define CLIC_CTRL_OFF			0x1000U
#define CLIC_CTRL_REG(slot)		(CLIC_CTRL_OFF + 4U * (slot))

/* Per-source byte layout within CLIC_CTRL_REG(slot): */
#define CLIC_INTIP_OFF(s)		(CLIC_CTRL_REG(s) + 0U)
#define CLIC_INTIE_OFF(s)		(CLIC_CTRL_REG(s) + 1U)
#define CLIC_INTATTR_OFF(s)		(CLIC_CTRL_REG(s) + 2U)
#define CLIC_INTCTL_OFF(s)		(CLIC_CTRL_REG(s) + 3U)

/* Hart-relative view: +64 KiB selects the peer hart bank. */
#define CLIC_OTHER_HART_OFF		0x10000U

#define CLIC_NLBITS			3U
#define CLIC_EXT_INTR_NUM_OFFSET	16U

#define CLIC_ATTR_SHV			BIT(0)
#define CLIC_ATTR_TRIG_MASK		GENMASK(2, 1)
#define CLIC_ATTR_TRIG_LEVEL		0x0U
#define CLIC_ATTR_TRIG_EDGE		BIT(1)
#define CLIC_ATTR_MODE_MASK		GENMASK(7, 6)
#define CLIC_ATTR_MODE_S		0x40U
#define CLIC_ATTR_MODE_M		0xc0U

#define CLIC_CTL_MAX_PRIO		0xe0U

#endif /* _IRQ_ESP_CLIC_H */
