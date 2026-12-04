// SPDX-License-Identifier: GPL-2.0-only
/*
 * simpledrm's turned copy, the gathering half, with NEON: four upright rows
 * of four pixels loaded, transposed in registers, and stored as four runs of
 * a scanout row.  The scalar loop spent about 23 cycles a pixel on an A5X
 * (Cortex-A9) at 1536x2048; this does a 4x4 block in a handful of
 * instructions.  Built with the kernel's CC_FLAGS_FPU, called between
 * kernel_neon_begin() and kernel_neon_end().
 */

/*
 * Only the compiler's arm_neon.h here: its stdint.h and the kernel's types do
 * not mix, as in crypto/aegis128-neon-inner.c.  uint32_t is u32 on ARM.
 */
#include <arm_neon.h>

void simpledrm_neon_turn90_tile(uint32_t *dst, unsigned int dst_stride, const uint8_t *src,
				unsigned int src_pitch, unsigned int w, unsigned int h);

void simpledrm_neon_turn90_tile(uint32_t *dst, unsigned int dst_stride, const uint8_t *src,
				unsigned int src_pitch, unsigned int w, unsigned int h)
{
	unsigned int bx, by, i;

	for (by = 0; by < h; by += 4) {
		/* the block's rows bottom up: lane order is then the scanout's */
		const uint8_t *r3 = src + (by + 3) * src_pitch, *r2 = src + (by + 2) * src_pitch;
		const uint8_t *r1 = src + (by + 1) * src_pitch, *r0 = src + by * src_pitch;
		uint32_t *out = dst + (h - 4 - by);

		for (bx = 0; bx < w; bx += 4) {
			uint32x4_t a = vld1q_u32((const uint32_t *)(r3 + bx * 4));
			uint32x4_t b = vld1q_u32((const uint32_t *)(r2 + bx * 4));
			uint32x4_t c = vld1q_u32((const uint32_t *)(r1 + bx * 4));
			uint32x4_t d = vld1q_u32((const uint32_t *)(r0 + bx * 4));
			uint32x4x2_t ab = vtrnq_u32(a, b), cd = vtrnq_u32(c, d);
			uint32x4_t col[4];

			col[0] = vcombine_u32(vget_low_u32(ab.val[0]), vget_low_u32(cd.val[0]));
			col[1] = vcombine_u32(vget_low_u32(ab.val[1]), vget_low_u32(cd.val[1]));
			col[2] = vcombine_u32(vget_high_u32(ab.val[0]), vget_high_u32(cd.val[0]));
			col[3] = vcombine_u32(vget_high_u32(ab.val[1]), vget_high_u32(cd.val[1]));
			for (i = 0; i < 4; i++)
				vst1q_u32(out + (bx + i) * dst_stride, col[i]);
		}
	}
}
