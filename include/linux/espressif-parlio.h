/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_ESPRESSIF_PARLIO_H
#define _LINUX_ESPRESSIF_PARLIO_H

#include <linux/types.h>

struct device;

/*
 * Transfer one parallel-I/O frame over DMA. Either @rx or @tx may be NULL
 * to disable that direction. Pass @width == 0 for the board default width.
 * Returns transferred byte count on success or a negative errno.
 */
ssize_t espressif_parlio_xfer(struct device *dev, void *rx, const void *tx,
			      size_t length, unsigned int width);

#endif
