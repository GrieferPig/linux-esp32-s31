/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Where a core coming out of reset lands, through the trampoline in the first
 * page of DRAM (platsmp.c).  MMU and caches are off; the core is not in SMP
 * mode yet.
 */
#include <linux/linkage.h>
#include <asm/assembler.h>

	.arm

/*
 * Invalidate this core's duplicate tags in the SCU (SCU + 0x0c, four bits
 * per core), as iBoot does when it resets a core: nothing the SCU remembers
 * about this core's L1 from before the power went is true any more.
 * Cortex-A9 only (Apple Swift has an integrated L2 and no A9 SCU/CBAR).
 * Corrupts r0-r2.
 */
apple_s5l_scu_inv_self:
	mrc	p15, 0, r0, c0, c0, 0		@ MIDR
	ubfx	r1, r0, #4, #12			@ primary part number
	movw	r2, #0xc09			@ ARM_CPU_PART_CORTEX_A9 >> 4
	cmp	r1, r2
	retne	lr
	mrc	p15, 4, r0, c15, c0, 0		@ CBAR: the SCU
	mrc	p15, 0, r1, c0, c0, 5		@ MPIDR
	and	r1, r1, #3
	lsl	r1, r1, #2
	mov	r2, #0xf
	lsl	r2, r2, r1
	str	r2, [r0, #0x0c]
	dsb
	ret	lr

/*
 * Cortex-A9 errata 743622 (r2p*, diagnostic bit 6) and 751472 (before r3p0,
 * bit 11), which multi_v7 leaves out: the diagnostic register is secure-only,
 * and this kernel runs secure.  apple.c does the same for CPU0.  Skipped on
 * non-A9 cores such as Apple Swift.  Corrupts r0-r2.
 */
apple_s5l_a9_errata:
	mrc	p15, 0, r0, c0, c0, 0		@ MIDR
	ubfx	r1, r0, #4, #12			@ primary part number
	movw	r2, #0xc09			@ ARM_CPU_PART_CORTEX_A9 >> 4
	cmp	r1, r2
	retne	lr
	ubfx	r1, r0, #20, #4			@ variant
	mrc	p15, 0, r2, c15, c0, 1		@ diagnostic register
	cmp	r1, #2
	orreq	r2, r2, #(1 << 6)
	cmp	r1, #3
	orrlt	r2, r2, #(1 << 11)
	mcr	p15, 0, r2, c15, c0, 1
	ret	lr

/* First start of a secondary: __v7_ca9mp_setup cleans its L1 itself. */
ENTRY(apple_s5l_secondary_startup)
	bl	apple_s5l_swift_tune		@ Swift only (swift.S)
	bl	apple_s5l_a9_errata
	bl	apple_s5l_scu_inv_self
	b	secondary_startup
ENDPROC(apple_s5l_secondary_startup)

/*
 * Back from power-down idle: L1 holds garbage (an A9's L1 is not cleared by
 * reset), so invalidate it before cpu_resume turns SMP and the caches on.
 */
ENTRY(apple_s5l_cpu_resume)
	bl	apple_s5l_swift_tune		@ a reset Swift core has lost these
	bl	apple_s5l_a9_errata
	bl	v7_invalidate_l1
	bl	apple_s5l_scu_inv_self
	b	cpu_resume
ENDPROC(apple_s5l_cpu_resume)
