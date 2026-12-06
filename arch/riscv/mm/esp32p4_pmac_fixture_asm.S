/* SPDX-License-Identifier: GPL-2.0-only */
/* Local bounded U-mode fixture. Not linked into a release kernel. */
#include <linux/linkage.h>

.text
/*
 * Trigger exactly one branch-free fixture instruction sequence in U-mode.
 * a0 = entry, a1 = owned data address, a2 = written value, a3 = output buffer.
 * Caller has already blocked CLIC delivery on this hart.
 */
.balign 64
SYM_FUNC_START(p4_pmac_fixture_enter)
	addi sp, sp, -32
	csrr t0, mtvec
	sw t0, 0(sp)
	csrr t0, mstatus
	sw t0, 4(sp)
	csrr t0, mscratch
	sw t0, 8(sp)
	csrr t0, mepc
	sw t0, 12(sp)
	csrr t0, mcause
	sw t0, 16(sp)
	sw a3, 20(sp)

	la t0, .Ltrap_entry
	ori t0, t0, 3
	csrw mtvec, t0
	csrr t1, mtvec
	bne t0, t1, .Lcannot_enter
	csrw mscratch, sp
	csrw mepc, a0
	li t0, 0x21888		/* MPRV, MPP, MPIE, MIE */
	csrc mstatus, t0
	mv a0, a1
	mv a1, a2
	mv sp, zero		/* No stack or kernel addresses in U-mode */
	mret

.Lcannot_enter:
	lw t0, 20(sp)
	li t1, -1
	sw t1, 0(t0)
	sw zero, 4(t0)
	sw zero, 8(t0)
	sw zero, 12(t0)
	j .Lrestore

	.balign 64
.Ltrap_entry:
	csrrw sp, mscratch, sp
	lw t0, 20(sp)
	csrr t1, mcause
	sw t1, 0(t0)
	csrr t1, mtval
	sw t1, 4(t0)
	csrr t1, mepc
	sw t1, 8(t0)
	sw a0, 12(t0)

.Lrestore:
	lw t0, 0(sp)
	csrw mtvec, t0
	lw t0, 8(sp)
	csrw mscratch, t0
	lw t0, 12(sp)
	csrw mepc, t0
	lw t0, 16(sp)
	csrw mcause, t0
	lw t0, 4(sp)
	csrw mstatus, t0
	addi sp, sp, 32
	ret
SYM_FUNC_END(p4_pmac_fixture_enter)

/* Own code snippets copied verbatim into one zeroed fixture page. */
.option push
.option norvc
.globl p4_pmac_fixture_exec, p4_pmac_fixture_exec_end
p4_pmac_fixture_exec:
	li a0, 0x2e
	ecall
p4_pmac_fixture_exec_end:
.globl p4_pmac_fixture_read, p4_pmac_fixture_read_end
p4_pmac_fixture_read:
	lw a0, 0(a0)
	ecall
p4_pmac_fixture_read_end:
.globl p4_pmac_fixture_write, p4_pmac_fixture_write_end
p4_pmac_fixture_write:
	sw a1, 0(a0)
	ecall
p4_pmac_fixture_write_end:
.option pop
