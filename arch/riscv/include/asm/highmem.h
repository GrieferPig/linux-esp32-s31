/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ASM_RISCV_HIGHMEM_H
#define _ASM_RISCV_HIGHMEM_H

#include <asm/fixmap.h>
#include <asm/esp32p4_mmu_layout.h>

#define PKMAP_BASE	P4_MMU_PKMAP_START
#define LAST_PKMAP	((P4_MMU_PKMAP_END - PKMAP_BASE) >> PAGE_SHIFT)
#define LAST_PKMAP_MASK	(LAST_PKMAP - 1)
#define PKMAP_NR(addr)	(((addr) - PKMAP_BASE) >> PAGE_SHIFT)
#define PKMAP_ADDR(nr)	(PKMAP_BASE + ((nr) << PAGE_SHIFT))
#define kmap_prot	PAGE_KERNEL

extern pte_t *pkmap_page_table;
pte_t *esp32p4_kmap_pte(unsigned long addr);
bool esp32p4_kmap_addr_is_linear(unsigned long addr);
#define arch_kmap_local_get_pte(addr) esp32p4_kmap_pte(addr)
#define arch_kmap_addr_is_linear(addr) esp32p4_kmap_addr_is_linear(addr)

/* Per-slot cache maintenance is handled by the kernel PTE update hook. */
static inline void flush_cache_kmaps(void) {}

#endif
