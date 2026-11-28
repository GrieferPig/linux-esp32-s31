/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ASM_RISCV_ESP32P4_MMU_H
#define _ASM_RISCV_ESP32P4_MMU_H

#include <asm/esp32p4_mmu_layout.h>

#ifndef __ASSEMBLER__
#include <linux/types.h>
#include <linux/bitops.h>
#include <linux/spinlock.h>

struct mm_struct;
struct pt_regs;
struct vm_area_struct;
struct task_struct;

/* Compact per-mm metadata for the remappable user aperture. */
struct esp32p4_mmu_ctx {
	raw_spinlock_t lock;
	u32 map_gen;
	u32 perm_gen;
	DECLARE_BITMAP(slot_bm, P4_MMU_USER_SLOTS);
	u16 slot_phys[P4_MMU_USER_SLOTS];
	u8  slot_perms[P4_MMU_USER_SLOTS];
};

extern const u32 esp32p4_sigreturn_trampoline[16];

void __init esp32p4_mmu_init_boot(void);
void esp32p4_mmu_init_secondary_cpu(void);

int esp32p4_mmu_init_new_context(struct task_struct *tsk, struct mm_struct *mm);
void esp32p4_mmu_destroy_context(struct mm_struct *mm);
void esp32p4_mmu_switch_mm(struct mm_struct *prev, struct mm_struct *next,
			   unsigned int cpu);
void esp32p4_mmu_user_return_check(void);
bool esp32p4_mmu_handle_fault(struct pt_regs *regs);

/* Software PTE -> hardware MMU / PMP synchronization hooks */
void esp32p4_mmu_update_pte(struct mm_struct *mm, unsigned long addr,
			    unsigned long pte_val_raw);
void esp32p4_mmu_update_kernel_pte(unsigned long addr, unsigned long pte_val_raw);
void esp32p4_mmu_flush_tlb_all(void);
void esp32p4_mmu_flush_tlb_mm(struct mm_struct *mm);
void esp32p4_mmu_flush_tlb_range(struct mm_struct *mm, unsigned long start,
				 unsigned long end);
void esp32p4_mmu_flush_tlb_kernel_range(unsigned long start, unsigned long end);

/* Compact kmem_cache page-table allocators (256B PGD, 4KiB PTE table) */
void *esp32p4_pgd_alloc(void);
void esp32p4_pgd_free(void *pgd);
void *esp32p4_pte_alloc(void);
void esp32p4_pte_free(void *pte);

/* Complete M-mode uaccess & futex atomics */
unsigned long esp32p4_mmu_copy_from_user(void *to, const void __user *from,
					 unsigned long n);
unsigned long esp32p4_mmu_copy_to_user(void __user *to, const void *from,
				       unsigned long n);
unsigned long esp32p4_mmu_clear_user(void __user *to, unsigned long n);
int esp32p4_mmu_futex_atomic_op(int op, int oparg, int *oval, u32 __user *uaddr);
int esp32p4_mmu_futex_cmpxchg(u32 *uval, u32 __user *uaddr, u32 oldval, u32 newval);

/* Scheduler compatibility query (for M4 dual-core conflict-aware scheduling) */
bool esp32p4_mmu_mms_compatible(struct mm_struct *a, struct mm_struct *b);
bool esp32p4_mmu_task_compatible_with_cpu(struct task_struct *p, int cpu);
int esp32p4_mmu_select_compat_cpu(struct task_struct *p, int new_cpu);
void esp32p4_mmu_record_sched_pick(bool compat_pick);

#endif /* __ASSEMBLER__ */
#endif /* _ASM_RISCV_ESP32P4_MMU_H */
