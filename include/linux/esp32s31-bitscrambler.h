/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_ESP32S31_BITSCRAMBLER_H
#define _LINUX_ESP32S31_BITSCRAMBLER_H

#include <linux/types.h>

struct device;

/*
 * Run an ESP-IDF bsasm V1 BitScrambler program over internal AXI GDMA
 * loopback. @dst_len holds the destination buffer capacity on entry and
 * is updated with the actual produced byte count on success.
 */
int esp32s31_bitscrambler_run(struct device *dev, const void *program,
			      size_t program_len, const void *src,
			      size_t src_len, void *dst, size_t *dst_len);

#endif
