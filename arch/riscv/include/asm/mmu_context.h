/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2012 Regents of the University of California
 * Copyright (C) 2017 SiFive
 */

#ifndef _ASM_RISCV_MMU_CONTEXT_H
#define _ASM_RISCV_MMU_CONTEXT_H

#include <linux/mm_types.h>
#ifndef CONFIG_ESP32P4_MMU
#include <asm-generic/mm_hooks.h>
#endif

#include <linux/mm.h>
#include <linux/sched.h>

void switch_mm(struct mm_struct *prev, struct mm_struct *next,
	struct task_struct *task);

#define activate_mm activate_mm
static inline void activate_mm(struct mm_struct *prev,
			       struct mm_struct *next)
{
#ifdef CONFIG_RISCV_ISA_SUPM
	next->context.pmlen = 0;
#endif
	switch_mm(prev, next, NULL);
}

#ifdef CONFIG_ESP32P4_MMU
#include <asm/esp32p4_mmu.h>

static inline int arch_dup_mmap(struct mm_struct *oldmm,
				struct mm_struct *mm)
{
	return esp32p4_mmu_dup_mmap(oldmm, mm);
}

static inline void arch_exit_mmap(struct mm_struct *mm)
{
	esp32p4_mmu_exit_mmap(mm);
}

static inline bool arch_vma_access_permitted(struct vm_area_struct *vma,
		bool write, bool execute, bool foreign)
{
	return true;
}
#endif

#define init_new_context init_new_context
static inline int init_new_context(struct task_struct *tsk,
			struct mm_struct *mm)
{
#ifdef CONFIG_MMU
	atomic_long_set(&mm->context.id, 0);
#endif
#ifdef CONFIG_ESP32P4_MMU
	return esp32p4_mmu_init_new_context(tsk, mm);
#else
	if (IS_ENABLED(CONFIG_RISCV_ISA_SUPM))
		clear_bit(MM_CONTEXT_LOCK_PMLEN, &mm->context.flags);
	return 0;
#endif
}

DECLARE_STATIC_KEY_FALSE(use_asid_allocator);

#ifdef CONFIG_RISCV_ISA_SUPM
#define mm_untag_mask mm_untag_mask
static inline unsigned long mm_untag_mask(struct mm_struct *mm)
{
	return -1UL >> mm->context.pmlen;
}
#endif

#ifdef CONFIG_ESP32P4_MMU
#define destroy_context destroy_context
static inline void destroy_context(struct mm_struct *mm)
{
	esp32p4_mmu_destroy_context(mm);
}
#endif

#include <asm-generic/mmu_context.h>

#endif /* _ASM_RISCV_MMU_CONTEXT_H */
