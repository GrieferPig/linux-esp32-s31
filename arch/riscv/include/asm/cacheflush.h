/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2015 Regents of the University of California
 */

#ifndef _ASM_RISCV_CACHEFLUSH_H
#define _ASM_RISCV_CACHEFLUSH_H

#include <linux/mm.h>
#include <linux/soc/espressif/esp32s31-cache.h>
#include <linux/soc/espressif/esp32p4.h>

#ifdef CONFIG_SOC_ESP32P4
void esp32p4_flush_icache_range(unsigned long start, unsigned long end);
#endif

static inline void local_flush_icache_all(void)
{
	asm volatile ("fence.i" ::: "memory");
	/* S31's split external I/D caches are outside fence.i's reach. */
	esp32s31_cache_sync_all_for_exec();
#ifdef CONFIG_SOC_ESP32P4
	esp32p4_cache_sync_all_for_exec();
#endif
}

static inline void local_flush_icache_range(unsigned long start,
					    unsigned long end)
{
#ifdef CONFIG_SOC_ESP32P4
	esp32p4_cache_sync_for_exec(start, end);
#else
	local_flush_icache_all();
#endif
}

#define PG_dcache_clean PG_arch_1

#ifdef CONFIG_ESP32P4_MMU
void esp32p4_mmu_flush_dcache_folio(unsigned long pfn, unsigned int nr_pages);
void esp32p4_mmu_flush_icache_user_page(struct vm_area_struct *vma,
					struct page *pg, unsigned long addr,
					unsigned long len);
#endif

static inline void flush_dcache_folio(struct folio *folio)
{
#ifdef CONFIG_ESP32P4_MMU
	esp32p4_mmu_flush_dcache_folio(folio_pfn(folio), folio_nr_pages(folio));
#endif
	if (test_bit(PG_dcache_clean, &folio->flags.f))
		clear_bit(PG_dcache_clean, &folio->flags.f);
}
#define flush_dcache_folio flush_dcache_folio
#define ARCH_IMPLEMENTS_FLUSH_DCACHE_PAGE 1

static inline void flush_dcache_page(struct page *page)
{
	flush_dcache_folio(page_folio(page));
}

/*
 * RISC-V doesn't have an instruction to flush parts of the instruction cache,
 * so instead we just flush the whole thing.
 */
#ifdef CONFIG_ESP32P4_MMU
#define flush_icache_user_page(vma, pg, addr, len) \
	esp32p4_mmu_flush_icache_user_page((vma), (pg), (addr), (len))
#elif defined(CONFIG_SOC_ESP32P4)
/* noMMU access_remote_vm deliberately passes a NULL struct page. */
#define flush_icache_user_page(vma, pg, addr, len) \
do { \
	if ((vma)->vm_flags & VM_EXEC) \
		esp32p4_flush_icache_range((addr), (addr) + (len)); \
} while (0)
#else
#define flush_icache_user_page(vma, pg, addr, len)		\
do {								\
	if (vma->vm_flags & VM_EXEC) {				\
		esp32s31_cache_sync_for_exec(page_to_phys(pg), PAGE_SIZE); \
	}							\
} while (0)

#endif

#ifdef CONFIG_64BIT
extern u64 new_vmalloc[NR_CPUS / sizeof(u64) + 1];
extern char _end[];
#define flush_cache_vmap flush_cache_vmap
static inline void flush_cache_vmap(unsigned long start, unsigned long end)
{
	if (is_vmalloc_or_module_addr((void *)start)) {
		int i;

		/*
		 * We don't care if concurrently a cpu resets this value since
		 * the only place this can happen is in handle_exception() where
		 * an sfence.vma is emitted.
		 */
		for (i = 0; i < ARRAY_SIZE(new_vmalloc); ++i)
			new_vmalloc[i] = -1ULL;
	}
}
#define flush_cache_vmap_early(start, end)	local_flush_tlb_kernel_range(start, end)
#endif

#ifndef CONFIG_SMP

#define flush_icache_all() local_flush_icache_all()
#define flush_icache_mm(mm, local) flush_icache_all()

#else /* CONFIG_SMP */

void flush_icache_all(void);
void flush_icache_mm(struct mm_struct *mm, bool local);

#endif /* CONFIG_SMP */

/*
 * RISC-V doesn't have an instruction to flush parts of the instruction cache,
 * so instead we just flush the whole thing.
 */
#define flush_icache_range flush_icache_range
static inline void flush_icache_range(unsigned long start, unsigned long end)
{
#ifdef CONFIG_SOC_ESP32P4
	esp32p4_flush_icache_range(start, end);
#else
	flush_icache_all();
#endif
}

extern unsigned int riscv_cbom_block_size;
extern unsigned int riscv_cboz_block_size;
extern unsigned int riscv_cbop_block_size;
void riscv_init_cbo_blocksizes(void);

#ifdef CONFIG_RISCV_DMA_NONCOHERENT
void riscv_noncoherent_supported(void);
void __init riscv_set_dma_cache_alignment(void);
#else
static inline void riscv_noncoherent_supported(void) {}
static inline void riscv_set_dma_cache_alignment(void) {}
#endif

/*
 * Bits in sys_riscv_flush_icache()'s flags argument.
 */
#define SYS_RISCV_FLUSH_ICACHE_LOCAL 1UL
#define SYS_RISCV_FLUSH_ICACHE_ALL   (SYS_RISCV_FLUSH_ICACHE_LOCAL)

#include <asm-generic/cacheflush.h>

#endif /* _ASM_RISCV_CACHEFLUSH_H */
