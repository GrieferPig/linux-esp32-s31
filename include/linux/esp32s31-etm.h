/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_ESP32S31_ETM_H
#define _LINUX_ESP32S31_ETM_H

#include <linux/types.h>

/* Hardware event and task IDs from the ESP32-S31 ETM matrix. */
#define ESP32S31_ETM_TG0_T0_COMPARE	73
#define ESP32S31_ETM_TG0_T1_COMPARE	74
#define ESP32S31_ETM_TG1_T0_COMPARE	75
#define ESP32S31_ETM_TG1_T1_COMPARE	76
#define ESP32S31_ETM_GPIO_SET(slot)	(1U + (slot))
#define ESP32S31_ETM_GPIO_CLEAR(slot)	(9U + (slot))
#define ESP32S31_ETM_GPIO_TOGGLE(slot)	(17U + (slot))

struct esp32s31_etm_route {
	u32 channel;
	u32 event;
	u32 task;
};

struct device;

/*
 * The ETM device must remain referenced during these calls. The caller
 * supplies an ownership token and unbinds before releasing that token.
 */
int esp32s31_etm_bind(struct device *dev, const struct esp32s31_etm_route *route,
		      const void *owner);
int esp32s31_etm_unbind(struct device *dev, unsigned int channel, const void *owner);

#endif
