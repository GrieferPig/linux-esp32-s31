/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ASM_RISCV_ESP32P4_MMU_H
#define _ASM_RISCV_ESP32P4_MMU_H

#include <asm/esp32p4_mmu_layout.h>

#ifndef __ASSEMBLER__
#include <linux/types.h>
#include <linux/bitops.h>
#include <linux/spinlock.h>
#include <asm/esp32p4_pmp_range.h>

struct mm_struct;

struct pt_regs;
struct vm_area_struct;
struct task_struct;

#define P4_PMAC_MAX_SLOTS	16
#define P4_TRUSTED_CACHE_CPUS	2
/* Per-ctx dirty_bm tracks changed slots incrementally across multi-page ops. */

struct p4_trusted_entry {
	u32 addr;
	u8 cfg;
};

struct p4_pmac_entry {
	u32 addr;
	u32 cfg;
};

struct p4_trusted_cpu_plan {
	u32 map_gen;
	u32 perm_gen;
	u32 hw_gen;
	u32 va_resv_gen;
	u16 base_first;
	u16 base_end;
	u16 valid_pages;
	u8 pmp_ng;
	u8 pmac_active;
	u8 ro_slots;
	u8 deny_slots;
	u8 pmp_budget;
	u8 pmac_nr;
	bool valid;
	bool ok;
	struct p4_trusted_entry pmp_plan[P4_PMP_DYN_MAX];
	struct p4_pmac_entry pmac_plan[P4_PMAC_MAX_SLOTS];
	DECLARE_BITMAP(pmac_deny_bm, P4_MMU_USER_SLOT_CAP);
	DECLARE_BITMAP(pmac_ro_bm, P4_MMU_USER_SLOT_CAP);
};

#define P4_TRUSTED_CACHE_MAX_RUNS	64

struct p4_trusted_cached_run {
	u16 first;
	u16 end;
	u8 perms;
	u8 napot;
};

struct p4_trusted_ctx_cache {
	DECLARE_BITMAP(valid_bm, P4_MMU_USER_SLOT_CAP);
	DECLARE_BITMAP(cow_bm, P4_MMU_USER_SLOT_CAP);
	u32 cls_map_gen;
	u32 cls_perm_gen;
	u32 cls_hw_gen;
	u32 cls_va_resv_gen;
	DECLARE_BITMAP(dirty_bm, P4_MMU_USER_SLOT_CAP);
	bool dirty_all;
	u16 valid_pages;
	u16 first_valid;
	u16 last_valid;
	u16 nr_runs;
	bool cls_valid;
	bool runs_valid;
	struct p4_trusted_cached_run runs[P4_TRUSTED_CACHE_MAX_RUNS];
	struct p4_trusted_cpu_plan plan[P4_TRUSTED_CACHE_CPUS];
};

/* Per-mm metadata for the remappable user aperture. */
struct esp32p4_mmu_ctx {
	DECLARE_BITMAP(trusted_user_bm, P4_MMU_USER_SLOT_CAP);
	DECLARE_BITMAP(vma_write_bm, P4_MMU_USER_SLOT_CAP);
	DECLARE_BITMAP(hw_flush_bm, P4_MMU_USER_SLOT_CAP);
	raw_spinlock_t lock;
	u32 map_gen;
	u32 perm_gen;
	u32 revoke_gen;
	struct p4_pmp_perm_map perm_map;
	struct p4_pmp_perm_map xip_perm_map;
	bool xip_cap_cached;
	bool xip_cap_allowed;
	DECLARE_BITMAP(va_resv_bm, P4_MMU_USER_SLOT_CAP);
	u32 va_resv_gen;
	unsigned long stack_top;
	u16 stack_resv_start;
	u16 stack_resv_nr;
	u16 brk_resv_start;
	u16 brk_resv_nr;
	bool layout_ready;
	bool effective_map_valid; /* protected by lock */
	u16 slot_phys[P4_MMU_USER_SLOT_CAP];
	struct p4_trusted_ctx_cache tcache;
};

extern const u32 esp32p4_sigreturn_trampoline[];

void __init esp32p4_mmu_prepare_ram(phys_addr_t *limit);
phys_addr_t __init esp32p4_boot_psram_size(void);
phys_addr_t __init esp32p4_highmem_linear_end(void);
void __init esp32p4_mmu_init_boot(void);
bool esp32p4_mmu_user_va_reserved(unsigned long addr, unsigned long len);
int esp32p4_mmu_map_media(phys_addr_t base, size_t size);
void esp32p4_mmu_unmap_media(phys_addr_t base, size_t size);
int esp32p4_mmu_invalidate_media(phys_addr_t base, size_t size);
int esp32p4_mmu_sync_dma_aliases(phys_addr_t base, size_t size, bool for_device);
bool esp32p4_mmu_media_is_high(phys_addr_t base, size_t size);

struct esp32p4_media_buffer {
	struct page *first;
	void *vaddr;
	phys_addr_t phys;
	size_t size;
};

int esp32p4_media_buffer_alloc(struct esp32p4_media_buffer *buf, size_t size,
			       bool cpu_map);
int esp32p4_media_buffer_vmap(struct esp32p4_media_buffer *buf);
void esp32p4_media_buffer_vunmap(struct esp32p4_media_buffer *buf);
int esp32p4_media_buffer_zero(struct esp32p4_media_buffer *buf);
int esp32p4_media_buffer_invalidate(const struct esp32p4_media_buffer *buf);
void esp32p4_media_buffer_free(struct esp32p4_media_buffer *buf);
void esp32p4_mmu_init_secondary_cpu(void);

int esp32p4_mmu_init_new_context(struct task_struct *tsk, struct mm_struct *mm);
void esp32p4_mmu_destroy_context(struct mm_struct *mm);
int esp32p4_mmu_dup_mmap(struct mm_struct *oldmm, struct mm_struct *mm);
void esp32p4_mmu_exit_mmap(struct mm_struct *mm);
unsigned long esp32p4_mmu_stack_top(void);
void esp32p4_mmu_switch_mm(struct mm_struct *prev, struct mm_struct *next,
			   unsigned int cpu);
void esp32p4_mmu_user_return_check(void);
#define ESP32P4_CSR_MEXSTATUS	0x7e1

bool esp32p4_mmu_handle_fault(struct pt_regs *regs, unsigned long mexstatus,
			     unsigned long hartid);
bool esp32p4_mmu_fast_ecall(struct pt_regs *regs);
void esp32p4_mmu_clear_linear_clean(unsigned long pfn);
void esp32p4_mmu_flush_dcache_folio(unsigned long pfn, unsigned int nr_pages);
void esp32p4_mmu_flush_icache_user_page(struct vm_area_struct *vma,
					struct page *pg, unsigned long addr,
					unsigned long len);
void esp32p4_mmu_sync_user_icache(void);

/* Software PTE -> hardware MMU / PMP synchronization hooks */
void esp32p4_mmu_update_pte(struct mm_struct *mm, unsigned long addr,
			    unsigned long pte_val_raw);
void esp32p4_mmu_update_kernel_pte(unsigned long addr, unsigned long pte_val_raw);
void esp32p4_mmu_flush_tlb_all(void);
void esp32p4_mmu_flush_tlb_mm(struct mm_struct *mm);
void esp32p4_mmu_flush_tlb_range(struct mm_struct *mm, unsigned long start,
				 unsigned long end);
void esp32p4_mmu_flush_tlb_kernel_range(unsigned long start, unsigned long end);

/* Compact PGD & 4 KiB PTE allocation */
void *esp32p4_pgd_alloc(void);
void esp32p4_pgd_free(void *pgd);
void *esp32p4_pte_alloc_one(struct mm_struct *mm);
void *esp32p4_pte_alloc_one_kernel(void);
void esp32p4_pte_free(struct mm_struct *mm, void *pte);
void esp32p4_pte_free_kernel(void *pte);
void esp32p4_pte_free_raw(void *table);

/* Complete M-mode uaccess & futex atomics */
unsigned long esp32p4_mmu_copy_from_user(void *to, const void __user *from,
					 unsigned long n);
unsigned long esp32p4_mmu_copy_to_user(void __user *to, const void *from,
				       unsigned long n);
unsigned long esp32p4_mmu_clear_user(void __user *to, unsigned long n);
int esp32p4_mmu_futex_atomic_op(int op, int oparg, int *oval, u32 __user *uaddr);
int esp32p4_mmu_futex_cmpxchg(u32 *uval, u32 __user *uaddr, u32 oldval, u32 newval);

/* Scheduler compatibility query (for M4 dual-core conflict-aware scheduling) */
bool esp32p4_mmu_task_compatible_with_cpu(struct task_struct *p, int cpu);
int esp32p4_mmu_select_compat_cpu(struct task_struct *p, int new_cpu);
void esp32p4_mmu_record_sched_pick(bool compat_pick);
bool esp32p4_mmu_trusted_active(void);

#endif /* __ASSEMBLER__ */
#endif /* _ASM_RISCV_ESP32P4_MMU_H */
