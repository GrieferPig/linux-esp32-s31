/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * ARM64 NEON XRGB8888 to XRGB2101010 framebuffer conversion.
 *
 * Processes 16 pixels (64 bytes) per iteration using only caller-saved
 * NEON registers (v0-v7, v16-v27), issuing contiguous 64-byte stores
 * suitable for write-combining framebuffers.
 */

#include <linux/linkage.h>
#include <asm/assembler.h>

/*
 * void drm_fb_xrgb8888_to_xrgb2101010_neon(void *dst, const void *src,
 *					    unsigned int pixels)
 *
 * Caller must hold kernel_neon_begin(), ensure dst is 16-byte aligned,
 * and pass a pixel count that is a multiple of 4.
 */
SYM_FUNC_START(drm_fb_xrgb8888_to_xrgb2101010_neon)
	/* Order non-temporal source loads (ldnp) after prior Load-Acquire handoff. */
	dmb	ishld
	cmp	w2, #4
	b.lo	.Ldone

	mov	w3, #0x000003fc
	dup	v4.4s, w3
	mov	w3, #0x000ff000
	dup	v5.4s, w3
	mov	w3, #0x3fc00000
	dup	v6.4s, w3
	mov	w3, #0x0c03
	movk	w3, #0x0030, lsl #16
	dup	v7.4s, w3

	cmp	w2, #16
	b.lo	.Ltail4

	.p2align 4
.Lloop16:
	prfm	pldl1strm, [x1, #256]
	ldnp	q0, q16, [x1, #0]
	ldnp	q20, q24, [x1, #32]
	add	x1, x1, #64
	sub	w2, w2, #16

	shl	v1.4s, v0.4s, #2
	shl	v17.4s, v16.4s, #2
	shl	v21.4s, v20.4s, #2
	shl	v25.4s, v24.4s, #2

	shl	v2.4s, v0.4s, #4
	shl	v18.4s, v16.4s, #4
	shl	v22.4s, v20.4s, #4
	shl	v26.4s, v24.4s, #4

	shl	v3.4s, v0.4s, #6
	shl	v19.4s, v16.4s, #6
	shl	v23.4s, v20.4s, #6
	shl	v27.4s, v24.4s, #6

	and	v1.16b, v1.16b, v4.16b
	and	v17.16b, v17.16b, v4.16b
	and	v21.16b, v21.16b, v4.16b
	and	v25.16b, v25.16b, v4.16b

	bit	v1.16b, v2.16b, v5.16b
	bit	v17.16b, v18.16b, v5.16b
	bit	v21.16b, v22.16b, v5.16b
	bit	v25.16b, v26.16b, v5.16b

	bit	v1.16b, v3.16b, v6.16b
	bit	v17.16b, v19.16b, v6.16b
	bit	v21.16b, v23.16b, v6.16b
	bit	v25.16b, v27.16b, v6.16b

	ushr	v2.4s, v1.4s, #8
	ushr	v18.4s, v17.4s, #8
	ushr	v22.4s, v21.4s, #8
	ushr	v26.4s, v25.4s, #8

	bit	v1.16b, v2.16b, v7.16b
	bit	v17.16b, v18.16b, v7.16b
	bit	v21.16b, v22.16b, v7.16b
	bit	v25.16b, v26.16b, v7.16b

	stnp	q1, q17, [x0, #0]
	stnp	q21, q25, [x0, #32]
	add	x0, x0, #64
	cmp	w2, #16
	b.hs	.Lloop16

.Ltail4:
	cmp	w2, #4
	b.lo	.Ldone
.Lloop4:
	ldr	q0, [x1], #16
	sub	w2, w2, #4
	shl	v1.4s, v0.4s, #2
	shl	v2.4s, v0.4s, #4
	shl	v3.4s, v0.4s, #6
	and	v1.16b, v1.16b, v4.16b
	bit	v1.16b, v2.16b, v5.16b
	bit	v1.16b, v3.16b, v6.16b
	ushr	v2.4s, v1.4s, #8
	bit	v1.16b, v2.16b, v7.16b
	str	q1, [x0], #16
	cmp	w2, #4
	b.hs	.Lloop4

.Ldone:
	ret
SYM_FUNC_END(drm_fb_xrgb8888_to_xrgb2101010_neon)

/*
 * void drm_fb_memcpy_neon(void *dst, const void *src, size_t bytes)
 *
 * Streaming copy into write-combining framebuffer memory using non-temporal
 * 16-byte loads/stores (64 bytes per iteration, caller-saved v0-v3 only).
 * Caller must hold kernel_neon_begin(), ensure dst is 16-byte aligned,
 * and pass a byte count that is a multiple of 16.
 */
SYM_FUNC_START(drm_fb_memcpy_neon)
	/* Order non-temporal source loads (ldnp) after prior Load-Acquire handoff. */
	dmb	ishld
	cmp	x2, #16
	b.lo	.Lcopy_done

	cmp	x2, #64
	b.lo	.Lcopy_tail16

	.p2align 4
.Lcopy_loop64:
	prfm	pldl1strm, [x1, #256]
	ldnp	q0, q1, [x1, #0]
	ldnp	q2, q3, [x1, #32]
	add	x1, x1, #64
	sub	x2, x2, #64
	stnp	q0, q1, [x0, #0]
	stnp	q2, q3, [x0, #32]
	add	x0, x0, #64
	cmp	x2, #64
	b.hs	.Lcopy_loop64

.Lcopy_tail16:
	cmp	x2, #16
	b.lo	.Lcopy_done
.Lcopy_loop16:
	ldr	q0, [x1], #16
	sub	x2, x2, #16
	str	q0, [x0], #16
	cmp	x2, #16
	b.hs	.Lcopy_loop16

.Lcopy_done:
	ret
SYM_FUNC_END(drm_fb_memcpy_neon)
