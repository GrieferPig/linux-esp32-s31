/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef ESP32_FLASH_GEOMETRY_H
#define ESP32_FLASH_GEOMETRY_H

#include <linux/types.h>

/*
 * The ROM reports the 0x9f bytes as manufacturer, type, density (MSB
 * first). Accept conventional exponential densities through 256 Mbit.
 * Do not infer a data-path capability (in particular 4-byte commands)
 * from this value. Densities beyond this range need SFDP or a chip table.
 */
static inline u32 esp32_flash_jedec_size(u32 id)
{
	u8 manufacturer = id >> 16;
	u8 type = id >> 8;
	u8 density = id;

	if (id >> 24 || !manufacturer || manufacturer == 0xff ||
	    !type || type == 0xff || density < 0x14 || density > 0x19)
		return 0;

	return 1U << density;
}

#endif
