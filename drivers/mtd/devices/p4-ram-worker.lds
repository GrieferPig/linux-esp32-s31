/* SPDX-License-Identifier: GPL-2.0-only */
OUTPUT_ARCH(riscv)
ENTRY(p4_nor_enter)
SECTIONS {
    . = 0x4ff7d000;
    .text : { *(.text.entry) *(.text.nor) }
    /DISCARD/ : { *(.note.* .comment .eh_frame .riscv.attributes) }
    ASSERT(p4_nor_park - p4_nor_enter == 0x30, "P4 NOR park ABI changed")
    ASSERT(SIZEOF(.text) <= 0x1000, "P4 NOR worker exceeds first SRAM page")
    ASSERT(SIZEOF(.data) == 0 && SIZEOF(.bss) == 0, "NOR worker cannot depend on data/BSS")
}
