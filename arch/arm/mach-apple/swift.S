/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Apple Swift (A6, A6X): the implementation-defined tuning registers, in the
 * sequence iOS's kernel runs at every core's start (iOS 8.4.1, 12H321, xnu's
 * start code, the path for variant 3 and later).  iBoot leaves them at their
 * reset values.  The one that matters most is the write to c15,c2,0: it
 * switches the L2 cache on.  On an iPad 4 a load that hits the L2 took
 * 180 ns without it and 28 ns with it.
 *
 * A core that comes out of reset has lost them, so this runs for the boot
 * CPU (apple.c), at a secondary's start and at its return from power-down
 * idle (headsmp.S).  With the L2 on, the kernel has to keep it coherent
 * itself: apple.c's outer cache operations.
 */
#include <linux/linkage.h>
#include <asm/assembler.h>

	.arm

/* Does nothing on other cores and on Swift before variant 3.  Corrupts r0, r1. */
ENTRY(apple_s5l_swift_tune)
	mrc	p15, 0, r0, c0, c0, 0		@ MIDR
	lsr	r1, r0, #24
	cmp	r1, #0x61			@ implementer: Apple
	retne	lr
	ubfx	r0, r0, #20, #4			@ variant
	cmp	r0, #3
	retlo	lr
	mrc	p15, 3, r1, c15, c0, 3
	orr	r1, r1, #0x08000000
	mcr	p15, 3, r1, c15, c0, 3
	isb
	mrc	p15, 1, r1, c15, c0, 2
	orr	r1, r1, #0x800
	mcr	p15, 1, r1, c15, c0, 2
	isb
	mrc	p15, 1, r1, c15, c0, 1
	orr	r1, r1, #1
	mcr	p15, 1, r1, c15, c0, 1
	isb
	mrc	p15, 1, r1, c15, c2, 2
	orr	r1, r1, #0xe000
	mcr	p15, 1, r1, c15, c2, 2
	isb
	ldr	r1, =0xff00ff01			@ the L2 enable
	mcr	p15, 1, r1, c15, c2, 0
	isb
	mrc	p15, 1, r1, c15, c0, 1
	orr	r1, r1, #0x01000000
	mcr	p15, 1, r1, c15, c0, 1
	isb
	mrc	p15, 1, r1, c15, c3, 6
	orr	r1, r1, #4
	mcr	p15, 1, r1, c15, c3, 6
	isb
	mrc	p15, 1, r1, c15, c0, 3
	orr	r1, r1, #0x00080000
	orr	r1, r1, #0x01800000
	orr	r1, r1, #0x80000000
	mcr	p15, 1, r1, c15, c0, 3
	isb
	ret	lr
ENDPROC(apple_s5l_swift_tune)
	.ltorg
