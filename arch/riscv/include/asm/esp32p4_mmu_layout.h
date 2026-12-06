/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ASM_RISCV_ESP32P4_MMU_LAYOUT_H
#define _ASM_RISCV_ESP32P4_MMU_LAYOUT_H

#include <linux/const.h>

/*
 * TRM ch.9.3.3.1 System and Memory - MMU-mapped external RAM aperture.
 * ESP-IDF mmu_ll_get_entry_id() uses address bits [25:16] for 64 KiB slots.
 *   0x48000000..0x49ffffff: up to 32 MiB of linear PSRAM, including DT reservations
 *   0x48800000..VMALLOC_START: potential user slots, excluding kernel/DT holes
 *   VMALLOC_START..0x4bffffff: kernel vmalloc addresses
 */
#define P4_MMU_PSRAM_BASE	_AC(0x48000000, UL)
#define P4_MMU_PSRAM_END	_AC(0x4c000000, UL)
#define P4_MMU_SLOT_SHIFT	16
#define P4_MMU_SLOT_COUNT	((P4_MMU_PSRAM_END - P4_MMU_PSRAM_BASE) >> P4_MMU_SLOT_SHIFT)

#define P4_MMU_LINEAR_SIZE	_AC(0x02000000, UL)
#define P4_MMU_LINEAR_END	(P4_MMU_PSRAM_BASE + P4_MMU_LINEAR_SIZE)
#define P4_MMU_HIGHMEM_LINEAR_END	_AC(0x48800000, UL)

#define P4_MMU_USER_START	_AC(0x48800000, UL)
#define P4_MMU_USER_END		P4_MMU_VMALLOC_START
#define P4_MMU_USER_SLOT_BASE	((P4_MMU_USER_START - P4_MMU_PSRAM_BASE) >> P4_MMU_SLOT_SHIFT)
#define P4_MMU_USER_SLOTS	((P4_MMU_USER_END - P4_MMU_USER_START) >> P4_MMU_SLOT_SHIFT)
#define P4_MMU_USER_SLOT_CAP	((P4_MMU_VMALLOC_START_HEADLESS - P4_MMU_USER_START) >> P4_MMU_SLOT_SHIFT)

/*
 * Reserve kernel VA, not physical PSRAM. An active display may need a
 * framebuffer alias and DRM's fbdev client can also have a shadow.
 * Keep the tested high addresses for GDMA zeroing, scratch and kmap.
 */
#define P4_MMU_VMALLOC_START_DRM		_AC(0x4b800000, UL)
#define P4_MMU_VMALLOC_START_FB		_AC(0x4ba00000, UL)
#define P4_MMU_VMALLOC_START_HEADLESS	_AC(0x4bc00000, UL)
#define P4_MMU_VMALLOC_START		esp32p4_vmalloc_start
#define P4_MMU_VMALLOC_END	_AC(0x4bd60000, UL)
#define P4_MMU_ZERO_DMA_VA	_AC(0x4bd60000, UL)
#define P4_MMU_SCRATCH_START	_AC(0x4bd70000, UL)
#define P4_MMU_PKMAP_START	_AC(0x4bd80000, UL)
#define P4_MMU_PKMAP_END	_AC(0x4be00000, UL)
#define P4_MMU_KMAP_START	_AC(0x4be00000, UL)
#define P4_MMU_KMAP_END		P4_MMU_PSRAM_END

/*
 * User-executable part of the SPL identity NOR aperture; not a partition.
 * The hardware mapping in this image ends at 16 MiB even on larger parts.
 * Individual Flash pages still need a valid mapping from the MTD filesystem.
 */
#define P4_MMU_FLASH_XIP_START	_AC(0x40500000, UL)
#define P4_MMU_FLASH_XIP_END	_AC(0x41000000, UL)
#define P4_MMU_FLASH_XIP_SLOTS	((P4_MMU_FLASH_XIP_END - P4_MMU_FLASH_XIP_START) >> P4_MMU_SLOT_SHIFT)

#if defined(CONFIG_ESP32P4_MMU) && !defined(__ASSEMBLER__)
extern unsigned long esp32p4_vmalloc_start;

struct page;
struct vm_area_struct;

#define __HAVE_ARCH_COPY_USER_HIGHPAGE
void copy_user_highpage(struct page *to, struct page *from,
			unsigned long addr, struct vm_area_struct *vma);
#endif

#endif /* _ASM_RISCV_ESP32P4_MMU_LAYOUT_H */
