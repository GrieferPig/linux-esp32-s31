/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SIMPLEDRM_NEON_H
#define SIMPLEDRM_NEON_H

#include <linux/types.h>

/*
 * One tile of a scanout turned 90 degrees, through NEON 4x4 transposes:
 * dst[r * dst_stride + j] = upright pixel (r, h - 1 - j) of the w x h tile at
 * src (XRGB8888, src_pitch bytes a line), w and h multiples of 4.  Between
 * kernel_neon_begin() and kernel_neon_end().
 */
void simpledrm_neon_turn90_tile(u32 *dst, unsigned int dst_stride, const u8 *src,
				unsigned int src_pitch, unsigned int w, unsigned int h);

#endif
