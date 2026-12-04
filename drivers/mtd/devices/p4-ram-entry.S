/* SPDX-License-Identifier: GPL-2.0-only */
.section .text.entry, "ax"
.balign 4
.global p4_nor_enter
p4_nor_enter:
    mv t0, sp
    addi sp, a1, -32
    sw t0, 0(sp)
    sw ra, 4(sp)
    csrr t0, mtvec
    sw t0, 8(sp)
    lla t1, nor_fault
    csrw mtvec, t1
    call p4_nor_worker
    lw t0, 8(sp)
    csrw mtvec, t0
    lw ra, 4(sp)
    lw sp, 0(sp)
    ret
.global p4_nor_park
p4_nor_park:
    mv t0, sp
    addi sp, a1, -32
    sw t0, 0(sp)
    sw ra, 4(sp)
    csrr t0, mtvec
    sw t0, 8(sp)
    lla t1, nor_fault
    csrw mtvec, t1
    call p4_nor_peer
    lw t0, 8(sp)
    csrw mtvec, t0
    lw ra, 4(sp)
    lw sp, 0(sp)
    ret
.balign 4
nor_fault:
    li t0, 0x4fc00094
    jalr ra, t0, 0
1:  wfi
    j 1b
