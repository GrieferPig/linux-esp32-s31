/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ASM_RISCV_ESP32P4_MMU_LAYOUT_H
#define _ASM_RISCV_ESP32P4_MMU_LAYOUT_H

#include <linux/const.h>

/*
 * TRM ch.9.3.3.1 System and Memory - MMU-mapped external RAM aperture.
 * ESP-IDF mmu_ll_get_entry_id() uses address bits [25:16] for 64 KiB slots.
 *   0x48000000..0x49ffffff: up to 32 MiB of linear PSRAM, including DT reservations
 *   0x4a000000..0x4bbfffff: 28 MiB of remappable user addresses
 *   0x4bc00000..0x4bffffff: 4 MiB of kernel vmalloc addresses
 */
#define P4_MMU_PSRAM_BASE	_AC(0x48000000, UL)
#define P4_MMU_PSRAM_END	_AC(0x4c000000, UL)
#define P4_MMU_SLOT_SHIFT	16
#define P4_MMU_SLOT_COUNT	((P4_MMU_PSRAM_END - P4_MMU_PSRAM_BASE) >> P4_MMU_SLOT_SHIFT)

#define P4_MMU_LINEAR_SIZE	_AC(0x02000000, UL)
#define P4_MMU_LINEAR_END	(P4_MMU_PSRAM_BASE + P4_MMU_LINEAR_SIZE)

#define P4_MMU_VMALLOC_START	_AC(0x4bc00000, UL)
#define P4_MMU_VMALLOC_END	P4_MMU_PSRAM_END

#define P4_MMU_USER_START	P4_MMU_LINEAR_END
#define P4_MMU_USER_END		P4_MMU_VMALLOC_START
#define P4_MMU_USER_SLOT_BASE	((P4_MMU_USER_START - P4_MMU_PSRAM_BASE) >> P4_MMU_SLOT_SHIFT)
#define P4_MMU_USER_SLOTS	((P4_MMU_USER_END - P4_MMU_USER_START) >> P4_MMU_SLOT_SHIFT)

/*
 * TRM ch.9.3.3.1: Read-only 1:1 Flash XIP rootfs partition (0x40b10000..0x40e80000)
 * plus split-aperture PIE offset (+160 MiB) placing .data/.bss inside PSRAM user VA.
 */
#define P4_MMU_FLASH_XIP_START	_AC(0x40b10000, UL)
#define P4_MMU_FLASH_XIP_END	_AC(0x40e80000, UL)
#define P4_MMU_FLASH_XIP_SLOTS	((P4_MMU_FLASH_XIP_END - P4_MMU_FLASH_XIP_START) >> P4_MMU_SLOT_SHIFT)
#define P4_XIP_DATA_OFFSET	_AC(0x0a000000, UL)

#if defined(CONFIG_ESP32P4_MMU) && !defined(__ASSEMBLER__)
struct page;
struct vm_area_struct;

#define __HAVE_ARCH_COPY_USER_HIGHPAGE
void copy_user_highpage(struct page *to, struct page *from,
			unsigned long addr, struct vm_area_struct *vma);
#endif

#endif /* _ASM_RISCV_ESP32P4_MMU_LAYOUT_H */
