// SPDX-License-Identifier: GPL-2.0-only
/*
 * Native ESP32-P4 Linux MMU Backend (CONFIG_MMU=y, CONFIG_RISCV_M_MODE=y)
 *
 * Hardware model:
 *  - Linux runs in M-mode with identity-mapped Flash XIP and detected PSRAM.
 *  - See esp32p4_mmu_layout.h for the linear, userspace and vmalloc apertures.
 *  - Linux 64 KiB software page tables (PGDIR_SHIFT=26, 1024 PTEs = 4 KiB) are
 *    the sole authoritative source of VA->PA translations and permissions.
 *  - Hardware PSRAM MSPI0 MMU acts as a shared translation cache; per-hart PMP
 *    acts as a software-managed permission cache. One available entry
 *    grants R+X to the sigreturn trampoline. Other available entries hold
 *    dynamic user grants, with no global RAM grant.
 */

#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/mman.h>
#include <linux/slab.h>
#include <linux/sched.h>
#include <linux/sched/mm.h>
#include <linux/smp.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/uaccess.h>
#include <linux/futex.h>
#include <linux/highmem.h>
#include <linux/kmsan.h>
#include <linux/pagemap.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/memblock.h>
#include <linux/notifier.h>
#include <linux/oom.h>
#include <linux/vmstat.h>
#include <linux/soc/espressif/esp32p4.h>
#include <asm/csr.h>
#include <asm/pgtable.h>
#include <asm/pgalloc.h>
#include <asm/tlbflush.h>
#include <asm/cacheflush.h>
#include <asm/entry-common.h>
#include <asm/esp32p4_mmu.h>
#include <asm/unistd.h>

/* ---- ESP32-P4 MSPI0 PSRAM MMU hardware registers ---- */
#define P4_MSPI0_BASE		0x5008E000UL
#define P4_MMU_ITEM_CONTENT	((volatile u32 __iomem *)(P4_MSPI0_BASE + 0x37CU))
#define P4_MMU_ITEM_INDEX	((volatile u32 __iomem *)(P4_MSPI0_BASE + 0x380U))
#define P4_MMU_POWER_CTRL	((volatile u32 __iomem *)(P4_MSPI0_BASE + 0x384U))
#define P4_MMU_VALID_BIT	BIT(11)
#define P4_MMU_ACCESS_BIT	BIT(10)
#define P4_MMU_PAGE_MASK	0x3FFU

/* ---- Per-hart PMP configuration (constants via <asm/esp32p4_pmp_range.h>) ---- */

/*
 * ESP32-P4 v1.0 TRM ch.2.10.1, Standard Physical Memory Protection:
 * PMP has a 128-byte minimum granule. Pad the grant to that granule so
 * it contains only the U-mode trampoline (li a7, 139; ecall; unimp...).
 */
const u32 __aligned(P4_PMP_GRANULE)
esp32p4_sigreturn_trampoline[P4_PMP_GRANULE / sizeof(u32)] = {
	0x08b00893U, /* addi a7, x0, 139 (__NR_rt_sigreturn) */
	0x00000073U, /* ecall */
};

/* ---- Admission & Hardware State ---- */

enum p4_cpu_adm_state {
	P4_CPU_IDLE = 0,
	P4_CPU_ADMITTED = 1,
	P4_CPU_WITHDRAWN = 2,
};

struct p4_cpu_state {
	enum p4_cpu_adm_state state;
	struct mm_struct *admitted_mm;
	struct esp32p4_mmu_ctx *admitted_ctx;
	u32 admitted_map_gen;
	u32 admitted_perm_gen;
	struct p4_pmp_table_state pmp_table;
	u32 pmp_cfg_static[P4_PMP_CFG_WORDS];
	u8 pmp_nr_slots;
	u8 pmp_slots[P4_PMP_DYN_MAX];
	ktime_t lease_until;
};

static DEFINE_MUTEX(p4_txn_mutex);
static DEFINE_RAW_SPINLOCK(p4_hw_lock);

static struct p4_cpu_state p4_cpus[NR_CPUS];
static DECLARE_BITMAP(p4_hw_installed_bm, P4_MMU_USER_SLOTS);
static u16 p4_hw_installed_phys[P4_MMU_USER_SLOTS];
static struct p4_pmp_perm_map p4_eff_perm_map; /* guarded by p4_hw_lock */
static enum p4_pmp_evict_policy p4_pmp_evict_policy = P4_PMP_EVICT_SIZE_LRU;
#define P4_WITHDRAW_TIMEOUT_US	50000
#define P4_ADMISSION_LEASE_US	1000

static DECLARE_BITMAP(p4_pending_unmaps, P4_MMU_USER_SLOTS);
static cpumask_t p4_pending_harts;

/* Compact slab caches for software page tables */
static struct kmem_cache *p4_pgd_cache;
static struct kmem_cache *p4_ctx_cache;

/* Telemetry counters exposed at /proc/p4mmu_stats */
static atomic_t st_switch_mm;
static atomic_t st_fastpath_same_mm;
static atomic_t st_fastpath_unchanged_map;
static atomic_t st_pmp_loads;
static atomic_t st_pmp_refills;
static atomic_t st_mmu_writes;
static atomic_t st_mapping_txns;
static atomic_t st_compat_admits;
static atomic_t st_conflict_withdraws;
static atomic_t st_withdraw_timeouts;
static atomic_t st_concurrent_compat_pairs;
static atomic_t st_page_faults;
static atomic_t st_pmp_fast_faults;
static atomic_t st_uaccess_calls;
static atomic_t st_uaccess_faults;
static atomic_t st_uaccess_cow_faults;
static atomic_t st_cache_attempts;
static atomic_t st_cache_ok;
static atomic_t st_cache_errors;
static atomic_t st_tlb_flushes;
static atomic_t st_sched_compat_picks;
static atomic_t st_sched_conflict_defers;

/* Coalescing and eviction telemetry protected by p4_hw_lock */
static u64 st_pmp_refill_pages;
static u64 st_pmp_load_grants;
static u64 st_pmp_load_pages;
static u64 st_pmp_consolidations;
static u64 st_pmp_freed_slots;
static u64 st_pmp_evictions;
static u64 st_pmp_evicted_pages;
static u64 st_pmp_refill_cycles_total;
static u32 st_pmp_refill_cycles_max;
static u32 st_pmp_order_hist[P4_PMP_MAX_ORDER + 1];

/* ---- Low-level PMP CSR helpers ---- */

static inline u32 p4_pmp_napot(u32 base, u32 size)
{
	return p4_pmp_napot_addr(base, size);
}

static inline void p4_write_pmpaddr(int idx, u32 val)
{
	switch (idx) {
	case 0:  asm volatile("csrw pmpaddr0,  %0" :: "r"(val)); break;
	case 1:  asm volatile("csrw pmpaddr1,  %0" :: "r"(val)); break;
	case 2:  asm volatile("csrw pmpaddr2,  %0" :: "r"(val)); break;
	case 3:  asm volatile("csrw pmpaddr3,  %0" :: "r"(val)); break;
	case 4:  asm volatile("csrw pmpaddr4,  %0" :: "r"(val)); break;
	case 5:  asm volatile("csrw pmpaddr5,  %0" :: "r"(val)); break;
	case 6:  asm volatile("csrw pmpaddr6,  %0" :: "r"(val)); break;
	case 7:  asm volatile("csrw pmpaddr7,  %0" :: "r"(val)); break;
	case 8:  asm volatile("csrw pmpaddr8,  %0" :: "r"(val)); break;
	case 9:  asm volatile("csrw pmpaddr9,  %0" :: "r"(val)); break;
	case 10: asm volatile("csrw pmpaddr10, %0" :: "r"(val)); break;
	case 11: asm volatile("csrw pmpaddr11, %0" :: "r"(val)); break;
	case 12: asm volatile("csrw pmpaddr12, %0" :: "r"(val)); break;
	case 13: asm volatile("csrw pmpaddr13, %0" :: "r"(val)); break;
	case 14: asm volatile("csrw pmpaddr14, %0" :: "r"(val)); break;
	case 15: asm volatile("csrw pmpaddr15, %0" :: "r"(val)); break;
	default: break;
	}
}

static u32 p4_read_pmpaddr(unsigned int slot)
{
#define P4_READ_PMPADDR(n) case n: return csr_read(CSR_PMPADDR0 + n)
	switch (slot) {
	P4_READ_PMPADDR(0);
	P4_READ_PMPADDR(1);
	P4_READ_PMPADDR(2);
	P4_READ_PMPADDR(3);
	P4_READ_PMPADDR(4);
	P4_READ_PMPADDR(5);
	P4_READ_PMPADDR(6);
	P4_READ_PMPADDR(7);
	P4_READ_PMPADDR(8);
	P4_READ_PMPADDR(9);
	P4_READ_PMPADDR(10);
	P4_READ_PMPADDR(11);
	P4_READ_PMPADDR(12);
	P4_READ_PMPADDR(13);
	P4_READ_PMPADDR(14);
	P4_READ_PMPADDR(15);
	default: return 0;
	}
#undef P4_READ_PMPADDR
}

static inline u32 p4_read_pmpcfg(int word)
{
	u32 v = 0;

	switch (word) {
	case 0: asm volatile("csrr %0, pmpcfg0" : "=r"(v)); break;
	case 1: asm volatile("csrr %0, pmpcfg1" : "=r"(v)); break;
	case 2: asm volatile("csrr %0, pmpcfg2" : "=r"(v)); break;
	case 3: asm volatile("csrr %0, pmpcfg3" : "=r"(v)); break;
	default: break;
	}
	return v;
}

static inline void p4_write_pmpcfg(int word, u32 val)
{
	switch (word) {
	case 0: asm volatile("csrw pmpcfg0, %0" :: "r"(val)); break;
	case 1: asm volatile("csrw pmpcfg1, %0" :: "r"(val)); break;
	case 2: asm volatile("csrw pmpcfg2, %0" :: "r"(val)); break;
	case 3: asm volatile("csrw pmpcfg3, %0" :: "r"(val)); break;
	default: break;
	}
}

static void p4_pmp_clear_slot(int idx)
{
	int word = idx >> 2;
	int shift = (idx & 3) * 8;
	u32 cur = p4_read_pmpcfg(word);

	if (cur & (0xFFU << shift)) {
		cur &= ~(0xFFU << shift);
		p4_write_pmpcfg(word, cur);
	}
}

static void p4_pmp_set(int idx, u32 pmpaddr, u8 cfg)
{
	int word = idx >> 2;
	int shift = (idx & 3) * 8;
	u32 cur = p4_read_pmpcfg(word);

	/*
	 * Per ESP32-P4 TRM v1.0 ch.2.10.1.3, unlocked PMP entries are not
	 * enforced in M-mode, and p4_hw_lock holds IRQs disabled until fence + mret.
	 */
	cur &= ~(0xFFU << shift);
	cur |= ((u32)cfg << shift);
	p4_write_pmpaddr(idx, pmpaddr);
	p4_write_pmpcfg(word, cur);
}

static void p4_pmp_clear_dyn(unsigned int cpu)
{
	struct p4_cpu_state *state = &p4_cpus[cpu];
	unsigned int word;

	for (word = 0; word < P4_PMP_CFG_WORDS; word++)
		p4_write_pmpcfg(word, state->pmp_cfg_static[word]);

	p4_pmp_table_reset(&state->pmp_table, state->pmp_nr_slots);
	asm volatile("fence iorw, iorw" ::: "memory");
}

static void p4_pmp_init_cpu(unsigned int cpu)
{
	struct p4_cpu_state *state = &p4_cpus[cpu];
	const u8 rx = P4_PMP_A_NAPOT | P4_PMP_R | P4_PMP_X;
	u32 tramp = (u32)(unsigned long)esp32p4_sigreturn_trampoline;
	u32 napot = p4_pmp_napot(tramp, P4_PMP_GRANULE);
	unsigned long available = GENMASK(P4_PMP_SLOTS - 1, 0);
	unsigned long slot, sig_slot;
	unsigned int word;

	/*
	 * ESP32-P4 TRM v1.0 ch.2.10.1.5, Register 2.116 pmpXcfg (L/XL/A).
	 * The bootloader owns any L or XL locked entries. A locked TOR entry
	 * also fixes the preceding pmpaddr as lower bound.
	 */
	for (word = 0; word < P4_PMP_CFG_WORDS; word++) {
		u32 cfg = p4_read_pmpcfg(word);
		unsigned int index;

		state->pmp_cfg_static[word] = 0;
		for (index = 0; index < 4; index++) {
			u8 entry = cfg >> (index * 8);

			if (!(entry & (P4_PMP_L | P4_PMP_XL)))
				continue;
			slot = word * 4 + index;
			__clear_bit(slot, &available);
			if (slot && (entry & P4_PMP_A_MASK) == P4_PMP_A_TOR)
				__clear_bit(slot - 1, &available);
			state->pmp_cfg_static[word] |= (u32)entry << (index * 8);
		}
	}

	/* One trampoline, plus space for user PC, SP and a refill. */
	if (hweight_long(available) < 4)
		panic("ESP32-P4 MMU: CPU%u has too few writable PMP entries", cpu);

	p4_pmp_clear_dyn(cpu);
	sig_slot = __ffs(available);
	__clear_bit(sig_slot, &available);
	p4_pmp_set(sig_slot, napot, rx);

	word = sig_slot / 4;
	state->pmp_cfg_static[word] |= (u32)rx << ((sig_slot % 4) * 8);
	if (p4_read_pmpaddr(sig_slot) != napot ||
	    p4_read_pmpcfg(word) != state->pmp_cfg_static[word])
		panic("ESP32-P4 MMU: CPU%u PMP trampoline readback failed", cpu);

	state->pmp_nr_slots = 0;
	for_each_set_bit(slot, &available, P4_PMP_SLOTS)
		state->pmp_slots[state->pmp_nr_slots++] = slot;
	p4_pmp_table_reset(&state->pmp_table, state->pmp_nr_slots);

	asm volatile("fence iorw, iorw" ::: "memory");
}

/* ---- Hardware PSRAM MSPI0 MMU helpers ---- */

static inline void p4_hw_mmu_write_slot(u32 hw_slot, u32 phys_page)
{
	u32 val = (phys_page & P4_MMU_PAGE_MASK) | P4_MMU_ACCESS_BIT | P4_MMU_VALID_BIT;

	*P4_MMU_ITEM_INDEX = hw_slot;
	*P4_MMU_ITEM_CONTENT = val;
	asm volatile("fence iorw, iorw" ::: "memory");
	atomic_inc(&st_mmu_writes);
}

static inline void p4_hw_mmu_clear_slot(u32 hw_slot)
{
	*P4_MMU_ITEM_INDEX = hw_slot;
	*P4_MMU_ITEM_CONTENT = 0;
	asm volatile("fence iorw, iorw" ::: "memory");
	atomic_inc(&st_mmu_writes);
}

static int p4_cache_wb_inval_va(u32 va, u32 size)
{
	int ret;

	atomic_inc(&st_cache_attempts);
	ret = esp32p4_vm_cache_wb_inval(va, size);
	if (ret == 0)
		atomic_inc(&st_cache_ok);
	else
		atomic_inc(&st_cache_errors);
	return ret;
}

static unsigned int p4_find_resident_page_locked(u16 phys_page)
{
	unsigned int slot;

	lockdep_assert_held(&p4_hw_lock);
	for_each_set_bit(slot, p4_hw_installed_bm, P4_MMU_USER_SLOTS)
		if (p4_hw_installed_phys[slot] == phys_page)
			return slot;
	return P4_MMU_USER_SLOTS;
}

static bool p4_slot_matches_locked(u32 slot, u16 phys_page)
{
	return test_bit(slot, p4_hw_installed_bm) &&
	       p4_hw_installed_phys[slot] == phys_page;
}

static struct page *p4_resident_page(u16 phys_page)
{
	return pfn_to_page(PFN_DOWN(P4_MMU_PSRAM_BASE) + phys_page);
}

static int p4_hw_user_unmap_locked(u32 slot)
{
	u32 va = P4_MMU_USER_START + (slot << PAGE_SHIFT);
	int ret;

	if (!test_bit(slot, p4_hw_installed_bm))
		return 0;
	ret = p4_cache_wb_inval_va(va, PAGE_SIZE);
	if (ret)
		return ret;
	p4_hw_mmu_clear_slot(P4_MMU_USER_SLOT_BASE + slot);
	__clear_bit(slot, p4_hw_installed_bm);
	put_page(p4_resident_page(p4_hw_installed_phys[slot]));
	return 0;
}

static int p4_hw_user_map_locked(u32 slot, u16 phys_page)
{
	u32 hw_slot = P4_MMU_USER_SLOT_BASE + slot;
	u32 va = P4_MMU_USER_START + (slot << PAGE_SHIFT);
	u32 linear = P4_MMU_PSRAM_BASE + ((u32)phys_page << PAGE_SHIFT);
	struct page *page = p4_resident_page(phys_page);
	unsigned int alias;
	int ret;

	if (p4_slot_matches_locked(slot, phys_page))
		return 0;

	/* Keep the backing frame alive through an IRQ-off deferred unmap. */
	if (!get_page_unless_zero(&page_folio(page)->page))
		return -EAGAIN;

	/*
	 * TRM ch.9.3.3.3 System and Memory — Cache Operations (Write-back and
	 * Manual-Invalidate): publish the old alias before moving a frame, then
	 * invalidate the new virtual address after programming MSPI0.
	 */
	alias = p4_find_resident_page_locked(phys_page);
	if (alias != P4_MMU_USER_SLOTS)
		ret = p4_hw_user_unmap_locked(alias);
	else
		ret = p4_cache_wb_inval_va(linear, PAGE_SIZE);
	if (ret)
		goto put;
	ret = p4_hw_user_unmap_locked(slot);
	if (ret)
		goto put;

	p4_hw_mmu_write_slot(hw_slot, phys_page);
	atomic_inc(&st_cache_attempts);
	ret = esp32p4_vm_cache_invalidate(va, PAGE_SIZE);
	if (ret) {
		atomic_inc(&st_cache_errors);
		p4_hw_mmu_clear_slot(hw_slot);
		goto put;
	}
	atomic_inc(&st_cache_ok);
	p4_hw_installed_phys[slot] = phys_page;
	__set_bit(slot, p4_hw_installed_bm);
	return 0;
put:
	put_page(page);
	return ret;
}

/* ---- Software PTE -> PMP / Phys decoding ---- */

static inline u8 p4_pte_to_pmp_perms(unsigned long pte_raw)
{
	u8 cfg = 0;

	if (!(pte_raw & _PAGE_PRESENT) || !(pte_raw & _PAGE_USER))
		return 0;
	if (!(pte_raw & _PAGE_ACCESSED))
		return 0;
	if (pte_raw & _PAGE_READ)
		cfg |= P4_PMP_R;
	if ((pte_raw & _PAGE_WRITE) && (pte_raw & _PAGE_DIRTY))
		cfg |= P4_PMP_W;
	if (pte_raw & _PAGE_EXEC)
		cfg |= P4_PMP_X;
	return cfg;
}

static inline bool p4_pfn_to_psram_page(unsigned long pfn, u16 *out_page)
{
	unsigned long pa = pfn << PAGE_SHIFT;

	if (pa < P4_MMU_PSRAM_BASE || pa >= P4_MMU_LINEAR_END)
		return false;
	*out_page = (u16)((pa - P4_MMU_PSRAM_BASE) >> PAGE_SHIFT);
	return true;
}

/*
 * Shared coalesced PMP range programmer (load + fault refill).
 * Caller must hold p4_hw_lock with IRQs disabled.
 */
static bool p4_pmp_apply_range_locked(struct p4_cpu_state *state,
				      const struct p4_pmp_range *range,
				      unsigned long keep_pc,
				      unsigned long keep_sp,
				      bool is_refill, u32 t0_cycle)
{
	struct p4_pmp_install_plan plan;
	u32 cm;

	lockdep_assert_held(&p4_hw_lock);
	if (!p4_pmp_plan_install(&state->pmp_table, range,
				 (u32)keep_pc, (u32)keep_sp,
				 READ_ONCE(p4_pmp_evict_policy),
				 PAGE_SHIFT, &plan))
		return false;

	if (!plan.already_exact) {
		cm = plan.clear_mask;
		while (cm) {
			u32 k = p4_pmp_ctz32(cm);

			cm &= ~(1U << k);
			p4_pmp_clear_slot(state->pmp_slots[k]);
		}
		p4_pmp_set(state->pmp_slots[plan.target_idx],
			   p4_pmp_napot_addr(range->base, range->size),
			   P4_PMP_A_NAPOT | range->perms);
		if (range->order <= P4_PMP_MAX_ORDER)
			st_pmp_order_hist[range->order]++;
		if (is_refill)
			asm volatile("fence iorw, iorw" ::: "memory");
	}

	if (is_refill) {
		u32 dt = (u32)csr_read(CSR_CYCLE) - t0_cycle;

		if (!plan.already_exact) {
			atomic_inc(&st_pmp_refills);
			st_pmp_refill_pages += range->nr_slots;
		}
		if (plan.consolidated) {
			st_pmp_consolidations++;
			st_pmp_freed_slots += plan.freed_slots;
		}
		if (plan.evicted) {
			st_pmp_evictions++;
			st_pmp_evicted_pages += plan.evicted_pages;
		}
		st_pmp_refill_cycles_total += dt;
		if (dt > st_pmp_refill_cycles_max)
			st_pmp_refill_cycles_max = dt;
	}
	return !plan.already_exact;
}

static bool p4_pmp_slot_covered_locked(const struct p4_pmp_table_state *t,
				       u32 uslot, u32 *next_slot)
{
	u32 va = P4_MMU_USER_START + (uslot << PAGE_SHIFT);
	u32 bm = t->valid_bm;

	while (bm) {
		u32 i = p4_pmp_ctz32(bm);

		bm &= ~(1U << i);
		if (p4_pmp_addr_in_range(va, t->base[i], t->size[i])) {
			if (next_slot)
				*next_slot = ((t->base[i] - P4_MMU_USER_START) +
					      t->size[i]) >> PAGE_SHIFT;
			return true;
		}
	}
	return false;
}

static const struct p4_pmp_perm_map *
p4_pmp_effective_map_locked(const struct esp32p4_mmu_ctx *ctx)
{
	u32 w, s;

	lockdep_assert_held(&p4_hw_lock);
	p4_eff_perm_map = ctx->perm_map;
	for (w = 0; w < P4_PMP_WORDS; w++)
		p4_eff_perm_map.present[w] &= ((const u32 *)p4_hw_installed_bm)[w];

	s = 0;
	while ((s = find_next_bit((const unsigned long *)p4_eff_perm_map.present,
				  P4_MMU_USER_SLOTS, s)) < P4_MMU_USER_SLOTS) {
		if (!p4_slot_matches_locked(s, ctx->slot_phys[s]))
			p4_pmp_perm_map_set(&p4_eff_perm_map, s, false, 0);
		s++;
	}
	return &p4_eff_perm_map;
}

/*
 * Program per-hart dynamic PMP slots from ctx using shared maximal-NAPOT
 * coalescing, prioritizing hint_slot/PC/SP before sweeping the aperture.
 */
static void p4_pmp_load_ctx_locked(unsigned int cpu, struct esp32p4_mmu_ctx *ctx,
				   u32 hint_slot, unsigned long keep_pc,
				   unsigned long keep_sp)
{
	struct p4_cpu_state *state = &p4_cpus[cpu];
	const struct p4_pmp_perm_map *eff_map;
	struct p4_pmp_range range;
	u32 seeds[3];
	int nr_seeds = 0, i;
	u32 s = 0, bm;

	p4_pmp_clear_dyn(cpu);
	if (!ctx)
		return;

	eff_map = p4_pmp_effective_map_locked(ctx);

	if (hint_slot < P4_MMU_USER_SLOTS)
		seeds[nr_seeds++] = hint_slot;
	if (p4_pmp_addr_in_range((u32)keep_pc, P4_MMU_USER_START,
				 P4_MMU_USER_END - P4_MMU_USER_START))
		seeds[nr_seeds++] = ((u32)keep_pc - P4_MMU_USER_START) >> PAGE_SHIFT;
	if (p4_pmp_addr_in_range((u32)keep_sp, P4_MMU_USER_START,
				 P4_MMU_USER_END - P4_MMU_USER_START))
		seeds[nr_seeds++] = ((u32)keep_sp - P4_MMU_USER_START) >> PAGE_SHIFT;

	for (i = 0; i < nr_seeds &&
		    state->pmp_table.used < state->pmp_table.nr_slots; i++) {
		if (!p4_pmp_slot_covered_locked(&state->pmp_table, seeds[i], NULL) &&
		    p4_pmp_select_range(eff_map, P4_MMU_USER_START,
					P4_MMU_USER_SLOTS, PAGE_SHIFT,
					seeds[i], &range))
			p4_pmp_apply_range_locked(state, &range, keep_pc, keep_sp,
						  false, 0);
	}

	while (s < P4_MMU_USER_SLOTS &&
	       state->pmp_table.used < state->pmp_table.nr_slots) {
		u32 jump = s + 1U;

		s = find_next_bit((const unsigned long *)eff_map->present,
				  P4_MMU_USER_SLOTS, s);
		if (s >= P4_MMU_USER_SLOTS)
			break;
		if (p4_pmp_slot_covered_locked(&state->pmp_table, s, &jump)) {
			s = jump;
			continue;
		}
		if (!p4_pmp_select_range(eff_map, P4_MMU_USER_START,
					 P4_MMU_USER_SLOTS, PAGE_SHIFT, s, &range)) {
			s++;
			continue;
		}
		p4_pmp_apply_range_locked(state, &range, keep_pc, keep_sp, false, 0);
		s = range.start_slot + range.nr_slots;
	}

	st_pmp_load_grants += state->pmp_table.used;
	bm = state->pmp_table.valid_bm;
	while (bm) {
		u32 idx = p4_pmp_ctz32(bm);

		bm &= ~(1U << idx);
		st_pmp_load_pages += state->pmp_table.size[idx] >> PAGE_SHIFT;
	}
	atomic_inc(&st_pmp_loads);
	asm volatile("fence iorw, iorw" ::: "memory");
}

static bool p4_pmp_refill_coalesced_locked(unsigned int cpu,
					   struct esp32p4_mmu_ctx *ctx,
					   u32 uslot, unsigned long keep_pc,
					   unsigned long keep_sp)
{
	struct p4_cpu_state *state = &p4_cpus[cpu];
	const struct p4_pmp_perm_map *eff_map;
	struct p4_pmp_range range;
	u32 t0 = (u32)csr_read(CSR_CYCLE);

	lockdep_assert_held(&ctx->lock);
	lockdep_assert_held(&p4_hw_lock);

	eff_map = p4_pmp_effective_map_locked(ctx);
	if (!p4_pmp_select_range(eff_map, P4_MMU_USER_START,
				 P4_MMU_USER_SLOTS, PAGE_SHIFT, uslot, &range))
		return false;

	p4_pmp_apply_range_locked(state, &range, keep_pc, keep_sp, true, t0);
	return true;
}

/* ---- Compatibility & Quiescence ---- */

static bool p4_ctxs_compatible_locked(const struct esp32p4_mmu_ctx *a,
				      const struct esp32p4_mmu_ctx *b)
{
	unsigned long s = 0;
	const unsigned long *a_bm, *b_bm;

	if (!a || !b || a == b)
		return true;

	a_bm = (const unsigned long *)a->perm_map.present;
	b_bm = (const unsigned long *)b->perm_map.present;
	while ((s = find_next_bit(a_bm, P4_MMU_USER_SLOTS, s)) < P4_MMU_USER_SLOTS) {
		if (test_bit(s, b_bm) && a->slot_phys[s] != b->slot_phys[s])
			return false;
		s++;
	}
	return true;
}

static bool p4_ctx_compatible_with_peers_locked(unsigned int cpu,
						const struct esp32p4_mmu_ctx *ctx)
{
	unsigned int peer;

	lockdep_assert_held(&p4_hw_lock);
	for_each_online_cpu(peer) {
		struct esp32p4_mmu_ctx *pctx;
		bool compat;

		if (peer == cpu || p4_cpus[peer].state != P4_CPU_ADMITTED)
			continue;
		pctx = p4_cpus[peer].admitted_ctx;
		if (!pctx || pctx == ctx)
			continue;
		if (!raw_spin_trylock(&pctx->lock))
			return false;
		compat = p4_ctxs_compatible_locked(ctx, pctx);
		raw_spin_unlock(&pctx->lock);
		if (!compat)
			return false;
	}
	return true;
}

static bool p4_ctx_hw_matches_locked(const struct esp32p4_mmu_ctx *ctx)
{
	unsigned long s = 0;
	const unsigned long *bm = (const unsigned long *)ctx->perm_map.present;

	while ((s = find_next_bit(bm, P4_MMU_USER_SLOTS, s)) < P4_MMU_USER_SLOTS) {
		if (!test_bit(s, p4_hw_installed_bm) ||
		    p4_hw_installed_phys[s] != ctx->slot_phys[s])
			return false;
		s++;
	}
	return true;
}

static void p4_revoke_local_locked(unsigned int cpu)
{
	p4_pmp_clear_dyn(cpu);
	p4_cpus[cpu].state = P4_CPU_WITHDRAWN;
	p4_cpus[cpu].admitted_mm = NULL;
	p4_cpus[cpu].admitted_ctx = NULL;
}

static void p4_complete_unmaps_locked(void)
{
	unsigned int slot;

	if (!cpumask_empty(&p4_pending_harts))
		return;
	for_each_set_bit(slot, p4_pending_unmaps, P4_MMU_USER_SLOTS)
		if (p4_hw_user_unmap_locked(slot))
			panic("ESP32-P4 MMU: cannot invalidate user slot %u", slot);
	bitmap_zero(p4_pending_unmaps, P4_MMU_USER_SLOTS);
}

static void p4_quiesce_local_locked(unsigned int cpu)
{
	p4_revoke_local_locked(cpu);
	asm volatile("fence.i" ::: "memory");
	cpumask_clear_cpu(cpu, &p4_pending_harts);
	p4_complete_unmaps_locked();
}

static void p4_ipi_quiesce(void *unused)
{
	unsigned int cpu = smp_processor_id();
	unsigned long flags;

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	if (cpumask_test_cpu(cpu, &p4_pending_harts))
		p4_quiesce_local_locked(cpu);
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
}

#ifdef CONFIG_SMP
static DEFINE_PER_CPU(call_single_data_t, p4_quiesce_csd) =
	CSD_INIT(p4_ipi_quiesce, NULL);
#endif

static void p4_request_quiesce_locked(unsigned int cpu)
{
#ifdef CONFIG_SMP
	int ret;

	if (cpumask_test_cpu(cpu, &p4_pending_harts))
		return;
	cpumask_set_cpu(cpu, &p4_pending_harts);
	ret = smp_call_function_single_async(cpu, &per_cpu(p4_quiesce_csd, cpu));
	/* An already queued callback can service the new request. */
	if (ret && ret != -EBUSY)
		panic("ESP32-P4 MMU: cannot quiesce hart %u: %d", cpu, ret);
#endif
}

static bool p4_cpu_grants_slot_locked(unsigned int cpu, unsigned int slot)
{
	return p4_pmp_slot_covered_locked(&p4_cpus[cpu].pmp_table, slot, NULL);
}

static bool p4_peer_conflicts_locked(unsigned int peer,
				     const struct esp32p4_mmu_ctx *ctx,
				     unsigned int slot)
{
	struct esp32p4_mmu_ctx *pctx = p4_cpus[peer].admitted_ctx;
	bool compat;

	if (p4_cpus[peer].state != P4_CPU_ADMITTED || !pctx)
		return false;
	if (!p4_slot_matches_locked(slot, ctx->slot_phys[slot])) {
		unsigned int alias = p4_find_resident_page_locked(ctx->slot_phys[slot]);

		/* Threads in the same mm can also contend for different aliases. */
		if (p4_cpu_grants_slot_locked(peer, slot) ||
		    (alias != P4_MMU_USER_SLOTS &&
		     p4_cpu_grants_slot_locked(peer, alias)))
			return true;
	}
	if (ctx == pctx)
		return false;
	if (!raw_spin_trylock(&pctx->lock))
		return true;
	compat = p4_ctxs_compatible_locked(ctx, pctx);
	raw_spin_unlock(&pctx->lock);
	return !compat;
}

static int p4_wait_for_quiesce(unsigned int cpu)
{
	ktime_t deadline = ktime_add_us(ktime_get(), P4_WITHDRAW_TIMEOUT_US);
	unsigned long flags;
	bool pending;

	do {
		raw_spin_lock_irqsave(&p4_hw_lock, flags);
		pending = cpumask_test_cpu(cpu, &p4_pending_harts);
		raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
		if (!pending)
			return 0;
		usleep_range(20, 50);
	} while (ktime_before(ktime_get(), deadline));

	atomic_inc(&st_withdraw_timeouts);
	return -ETIMEDOUT;
}

static int p4_admit_mm_txn(struct mm_struct *mm, u32 slot, u8 need_perm,
			   unsigned long pc, unsigned long sp)
{
	struct esp32p4_mmu_ctx *ctx = READ_ONCE(mm->context.p4_mmu);
	unsigned long flags, s;
	unsigned int cpu, peer;
	s64 delay_us = 0;
	bool new_admission;
	bool contended = false;
	int ret;

	mutex_lock(&p4_txn_mutex);
retry:
	ret = 0;
	cpu = get_cpu();
	raw_spin_lock_irqsave(&ctx->lock, flags);
	raw_spin_lock(&p4_hw_lock);
	if (!(p4_pmp_perm_map_get(&ctx->perm_map, slot) & need_perm)) {
		ret = -EAGAIN;
		goto out;
	}

	if (cpumask_test_cpu(cpu, &p4_pending_harts))
		p4_quiesce_local_locked(cpu);
	for_each_online_cpu(peer) {
		if (peer == cpu)
			continue;
		if (cpumask_test_cpu(peer, &p4_pending_harts))
			goto wait;
		if (!p4_peer_conflicts_locked(peer, ctx, slot))
			continue;
		delay_us = ktime_us_delta(p4_cpus[peer].lease_until, ktime_get());
		if (delay_us > 0) {
			ret = -EAGAIN;
			goto out;
		}
		contended = true;
		atomic_inc(&st_conflict_withdraws);
		p4_request_quiesce_locked(peer);
		goto wait;
	}

	new_admission = p4_cpus[cpu].admitted_mm != mm;
	if (p4_ctx_hw_matches_locked(ctx)) {
		atomic_inc(&st_fastpath_unchanged_map);
	} else {
		atomic_inc(&st_mapping_txns);
		p4_pmp_clear_dyn(cpu);
		ret = p4_hw_user_map_locked(slot, ctx->slot_phys[slot]);
		if (ret)
			goto revoke;

		/* Never move an alias just to prefill a non-faulting VA. */
		for_each_set_bit(s, (const unsigned long *)ctx->perm_map.present,
				 P4_MMU_USER_SLOTS) {
			u16 phys = ctx->slot_phys[s];

			if (test_bit(s, p4_hw_installed_bm) ||
			    p4_find_resident_page_locked(phys) != P4_MMU_USER_SLOTS)
				continue;
			ret = p4_hw_user_map_locked(s, phys);
			if (ret)
				goto revoke;
		}
		asm volatile("fence.i" ::: "memory");
	}
	p4_pmp_load_ctx_locked(cpu, ctx, slot, pc, sp);
	p4_cpus[cpu].state = P4_CPU_ADMITTED;
	p4_cpus[cpu].admitted_mm = mm;
	p4_cpus[cpu].admitted_ctx = ctx;
	p4_cpus[cpu].admitted_map_gen = ctx->map_gen;
	p4_cpus[cpu].admitted_perm_gen = ctx->perm_gen;
	/*
	 * Bound cross-hart evictions to one per lease window per direction
	 * without letting continuous non-conflicting faults renew the lease.
	 */
	if (new_admission || contended)
		p4_cpus[cpu].lease_until = ktime_add_us(ktime_get(), P4_ADMISSION_LEASE_US);

	for_each_online_cpu(peer) {
		if (peer != cpu && p4_cpus[peer].state == P4_CPU_ADMITTED &&
		    p4_cpus[peer].admitted_mm != mm) {
			atomic_inc(&st_compat_admits);
			atomic_inc(&st_concurrent_compat_pairs);
		}
	}
	goto out;

revoke:
	p4_revoke_local_locked(cpu);
out:
	raw_spin_unlock(&p4_hw_lock);
	raw_spin_unlock_irqrestore(&ctx->lock, flags);
	put_cpu();
	mutex_unlock(&p4_txn_mutex);
	if (delay_us > 0)
		usleep_range(delay_us, delay_us + 100);
	return ret;

wait:
	raw_spin_unlock(&p4_hw_lock);
	raw_spin_unlock_irqrestore(&ctx->lock, flags);
	put_cpu();
	ret = p4_wait_for_quiesce(peer);
	if (!ret)
		goto retry;
	mutex_unlock(&p4_txn_mutex);
	return ret;
}

/* ---- Context Lifecycle & switch_mm ---- */

int esp32p4_mmu_init_new_context(struct task_struct *tsk, struct mm_struct *mm)
{
	struct esp32p4_mmu_ctx *ctx;

	ctx = kmem_cache_zalloc(p4_ctx_cache, GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	raw_spin_lock_init(&ctx->lock);
	ctx->map_gen = 1;
	ctx->perm_gen = 1;
	WRITE_ONCE(mm->context.p4_mmu, ctx);
	return 0;
}

void esp32p4_mmu_destroy_context(struct mm_struct *mm)
{
	struct esp32p4_mmu_ctx *ctx;
	unsigned long flags;
	unsigned int c;

	if (!mm)
		return;
	ctx = xchg(&mm->context.p4_mmu, NULL);
	if (!ctx)
		return;

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	for (c = 0; c < nr_cpu_ids; c++) {
		if (p4_cpus[c].admitted_ctx == ctx) {
			p4_cpus[c].state = P4_CPU_WITHDRAWN;
			p4_cpus[c].admitted_mm = NULL;
			p4_cpus[c].admitted_ctx = NULL;
		}
	}
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);

	kmem_cache_free(p4_ctx_cache, ctx);
}

/*
 * Called from switch_mm() with IRQs disabled.
 * NEVER synchronously waits for a peer IPI.
 */
void esp32p4_mmu_switch_mm(struct mm_struct *prev, struct mm_struct *next,
			   unsigned int cpu)
{
	struct esp32p4_mmu_ctx *ctx;
	unsigned long flags;

	atomic_inc(&st_switch_mm);
	if (!next || next == &init_mm) {
		raw_spin_lock_irqsave(&p4_hw_lock, flags);
		p4_pmp_clear_dyn(cpu);
		p4_cpus[cpu].state = P4_CPU_IDLE;
		p4_cpus[cpu].admitted_mm = NULL;
		p4_cpus[cpu].admitted_ctx = NULL;
		raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
		return;
	}

	ctx = READ_ONCE(next->context.p4_mmu);
	if (!ctx) {
		raw_spin_lock_irqsave(&p4_hw_lock, flags);
		p4_pmp_clear_dyn(cpu);
		p4_cpus[cpu].state = P4_CPU_IDLE;
		p4_cpus[cpu].admitted_mm = NULL;
		p4_cpus[cpu].admitted_ctx = NULL;
		raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
		return;
	}

	raw_spin_lock_irqsave(&ctx->lock, flags);
	raw_spin_lock(&p4_hw_lock);
	if (cpumask_test_cpu(cpu, &p4_pending_harts))
		p4_quiesce_local_locked(cpu);
	if (!cpumask_empty(&p4_pending_harts))
		goto revoke;

	/* Fast path 1: same mm & unchanged generations */
	if (p4_cpus[cpu].state == P4_CPU_ADMITTED &&
	    p4_cpus[cpu].admitted_mm == next &&
	    p4_cpus[cpu].admitted_map_gen == ctx->map_gen &&
	    p4_cpus[cpu].admitted_perm_gen == ctx->perm_gen) {
		atomic_inc(&st_fastpath_same_mm);
		raw_spin_unlock(&p4_hw_lock);
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		return;
	}

	/* Fast path 2: compatible with peers and HW MMU already matches */
	if (p4_ctx_hw_matches_locked(ctx) &&
	    p4_ctx_compatible_with_peers_locked(cpu, ctx)) {
		if (p4_cpus[cpu].admitted_mm != next)
			p4_cpus[cpu].lease_until =
				ktime_add_us(ktime_get(), P4_ADMISSION_LEASE_US);
		p4_pmp_load_ctx_locked(cpu, ctx, P4_MMU_USER_SLOTS, 0, 0);
		p4_cpus[cpu].state = P4_CPU_ADMITTED;
		p4_cpus[cpu].admitted_mm = next;
		p4_cpus[cpu].admitted_ctx = ctx;
		p4_cpus[cpu].admitted_map_gen = ctx->map_gen;
		p4_cpus[cpu].admitted_perm_gen = ctx->perm_gen;
		atomic_inc(&st_fastpath_unchanged_map);
		raw_spin_unlock(&p4_hw_lock);
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		return;
	}

revoke:
	p4_revoke_local_locked(cpu);
	raw_spin_unlock(&p4_hw_lock);
	raw_spin_unlock_irqrestore(&ctx->lock, flags);
}

void esp32p4_mmu_user_return_check(void)
{
	unsigned int cpu = smp_processor_id();
	struct mm_struct *mm = current->mm;
	struct esp32p4_mmu_ctx *ctx = mm ? READ_ONCE(mm->context.p4_mmu) : NULL;
	unsigned long flags;

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	if (cpumask_test_cpu(cpu, &p4_pending_harts))
		p4_quiesce_local_locked(cpu);
	else if (ctx && (p4_cpus[cpu].state != P4_CPU_ADMITTED ||
			 p4_cpus[cpu].admitted_mm != mm ||
			 p4_cpus[cpu].admitted_map_gen != READ_ONCE(ctx->map_gen) ||
			 p4_cpus[cpu].admitted_perm_gen != READ_ONCE(ctx->perm_gen)))
		p4_revoke_local_locked(cpu);
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
}

/* ---- Software PTE & Kernel vmalloc Synchronization ---- */

void esp32p4_mmu_update_kernel_pte(unsigned long addr, unsigned long pte_raw)
{
	unsigned long flags;
	u32 va = addr & PAGE_MASK;
	u32 hw_slot, old, entry = 0;
	u16 phys_page = 0;
	int ret = 0;

	if (addr < P4_MMU_VMALLOC_START || addr >= P4_MMU_VMALLOC_END)
		return;
	if (pte_raw & _PAGE_PRESENT) {
		if (!p4_pfn_to_psram_page(__page_val_to_pfn(pte_raw), &phys_page))
			panic("esp32p4-mmu: invalid vmalloc PTE %#lx at %#x",
			      pte_raw, va);
		entry = phys_page | P4_MMU_ACCESS_BIT | P4_MMU_VALID_BIT;
	}

	hw_slot = (va - P4_MMU_PSRAM_BASE) >> PAGE_SHIFT;
	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	/* ESP-IDF mmu_ll_read_entry(): index and content share one port. */
	writel(hw_slot, P4_MMU_ITEM_INDEX);
	old = readl(P4_MMU_ITEM_CONTENT);
	if (old == entry)
		goto out;

	/*
	 * TRM ch.9.3.3.3 System and Memory — Write-back and Manual-Invalidate.
	 * Finish writes through the old VA while it still maps its frame.
	 * The page allocator initializes new frames through the linear alias.
	 * Publish those writes before using the vmalloc VA, then discard its
	 * cached translation's data as in ESP-IDF s_do_mapping().
	 */
	if (old & P4_MMU_VALID_BIT) {
		ret = p4_cache_wb_inval_va(va, PAGE_SIZE);
		if (ret)
			goto out;
	}
	if (!entry) {
		p4_hw_mmu_clear_slot(hw_slot);
		goto out;
	}
	ret = p4_cache_wb_inval_va(P4_MMU_PSRAM_BASE +
				   ((u32)phys_page << PAGE_SHIFT), PAGE_SIZE);
	if (ret)
		goto out;
	p4_hw_mmu_write_slot(hw_slot, phys_page);
	ret = esp32p4_vm_cache_invalidate(va, PAGE_SIZE);
out:
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	/* A kernel PTE update cannot return an error to its caller. */
	if (ret)
		panic("esp32p4-mmu: vmalloc cache sync at %#x failed: %d", va, ret);
}

void esp32p4_mmu_update_pte(struct mm_struct *mm, unsigned long addr,
			    unsigned long pte_raw)
{
	struct esp32p4_mmu_ctx *ctx;
	unsigned long flags;
	u32 uslot;
	u16 phys_page;
	u8 perms;

	if (!mm || mm == &init_mm) {
		esp32p4_mmu_update_kernel_pte(addr, pte_raw);
		return;
	}
	if (addr < P4_MMU_USER_START || addr >= P4_MMU_USER_END)
		return;

	ctx = READ_ONCE(mm->context.p4_mmu);
	if (!ctx)
		return;

	uslot = (u32)((addr - P4_MMU_USER_START) >> PAGE_SHIFT);
	raw_spin_lock_irqsave(&ctx->lock, flags);
	if ((pte_raw & _PAGE_PRESENT) && (pte_raw & _PAGE_USER) &&
	    p4_pfn_to_psram_page(__page_val_to_pfn(pte_raw), &phys_page) &&
	    (perms = p4_pte_to_pmp_perms(pte_raw)) != 0) {
		u8 old_perms = p4_pmp_perm_map_get(&ctx->perm_map, uslot);
		bool old_pres = p4_pmp_perm_map_test(&ctx->perm_map, uslot);

		if (!old_pres || ctx->slot_phys[uslot] != phys_page)
			WRITE_ONCE(ctx->map_gen, ctx->map_gen + 1U);
		if (old_perms != perms)
			WRITE_ONCE(ctx->perm_gen, ctx->perm_gen + 1U);
		p4_pmp_perm_map_set(&ctx->perm_map, uslot, true, perms);
		ctx->slot_phys[uslot] = phys_page;
	} else {
		if (p4_pmp_perm_map_test(&ctx->perm_map, uslot)) {
			p4_pmp_perm_map_set(&ctx->perm_map, uslot, false, 0);
			ctx->slot_phys[uslot] = 0;
			WRITE_ONCE(ctx->map_gen, ctx->map_gen + 1U);
			WRITE_ONCE(ctx->perm_gen, ctx->perm_gen + 1U);
		}
	}
	raw_spin_unlock_irqrestore(&ctx->lock, flags);
}

/* ---- TLB Invalidation Backend (Atomic-context safe!) ---- */

static void p4_flush_user_slots(struct mm_struct *mm, unsigned int first,
				unsigned int end)
{
	bool sync = !irqs_disabled();
	cpumask_t pending;
	unsigned long flags;
	unsigned int cpu, peer, slot;

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	cpu = smp_processor_id();
	for (slot = first; slot < end; slot++) {
		if (!test_bit(slot, p4_hw_installed_bm))
			continue;
		for_each_online_cpu(peer)
			if (mm && p4_cpus[peer].admitted_mm != mm &&
			    p4_cpu_grants_slot_locked(peer, slot))
				break;
		if (peer >= nr_cpu_ids)
			__set_bit(slot, p4_pending_unmaps);
	}
	for_each_online_cpu(peer)
		if (peer != cpu && p4_cpus[peer].state == P4_CPU_ADMITTED &&
		    (!mm || p4_cpus[peer].admitted_mm == mm))
			p4_request_quiesce_locked(peer);

	/*
	 * TRM ch.9.3.3.1 System and Memory — External Memory Address Mapping:
	 * the external RAM MMU mapping is shared (TRM does not cover MSPI0
	 * slot registers or IPI ordering). Keep entries resident until all
	 * affected harts have revoked PMP; IRQ-off callers queue the async IPI
	 * and defer unmapping until quiescence completes.
	 */
	if (cpumask_test_cpu(cpu, &p4_pending_harts) || !mm || p4_cpus[cpu].admitted_mm == mm)
		p4_quiesce_local_locked(cpu);
	else
		p4_complete_unmaps_locked();
	if (sync)
		cpumask_copy(&pending, &p4_pending_harts);
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	if (sync && !cpumask_empty(&pending))
		on_each_cpu_mask(&pending, p4_ipi_quiesce, NULL, 1);
}

void esp32p4_mmu_flush_tlb_all(void)
{
	atomic_inc(&st_tlb_flushes);
	p4_flush_user_slots(NULL, 0, P4_MMU_USER_SLOTS);
}

void esp32p4_mmu_flush_tlb_mm(struct mm_struct *mm)
{
	esp32p4_mmu_flush_tlb_range(mm, P4_MMU_USER_START, P4_MMU_USER_END);
}

void esp32p4_mmu_flush_tlb_range(struct mm_struct *mm, unsigned long start,
				 unsigned long end)
{
	atomic_inc(&st_tlb_flushes);
	if (!mm || mm == &init_mm) {
		esp32p4_mmu_flush_tlb_kernel_range(start, end);
		return;
	}
	start = max(start, P4_MMU_USER_START);
	end = min(end, P4_MMU_USER_END);
	if (start < end)
		p4_flush_user_slots(mm, (start - P4_MMU_USER_START) >> PAGE_SHIFT,
				    PAGE_ALIGN(end - P4_MMU_USER_START) >> PAGE_SHIFT);
}

void esp32p4_mmu_flush_tlb_kernel_range(unsigned long start, unsigned long end)
{
	unsigned long a;

	atomic_inc(&st_tlb_flushes);
	if (start < P4_MMU_VMALLOC_START)
		start = P4_MMU_VMALLOC_START;
	if (end > P4_MMU_VMALLOC_END)
		end = P4_MMU_VMALLOC_END;
	for (a = start & PAGE_MASK; a < end; a += PAGE_SIZE)
		p4_cache_wb_inval_va((u32)a, PAGE_SIZE);
	asm volatile("fence.i" ::: "memory");
}

/* ---- Software Page Table Walk Helper ---- */

static pte_t *p4_walk_user_pte(struct mm_struct *mm, unsigned long addr,
			       pte_t *out_pte)
{
	pgd_t *pgdp;
	p4d_t *p4dp;
	pud_t *pudp;
	pmd_t *pmdp;
	pte_t *ptep;

	if (!mm || addr < P4_MMU_USER_START || addr >= P4_MMU_USER_END)
		return NULL;
	pgdp = pgd_offset(mm, addr);
	if (pgd_none(pgdp_get(pgdp)))
		return NULL;
	p4dp = p4d_offset(pgdp, addr);
	if (p4d_none(p4dp_get(p4dp)))
		return NULL;
	pudp = pud_offset(p4dp, addr);
	if (pud_none(pudp_get(pudp)))
		return NULL;
	pmdp = pmd_offset(pudp, addr);
	if (pmd_none(pmdp_get(pmdp)))
		return NULL;
	ptep = pte_offset_kernel(pmdp, addr);
	if (out_pte)
		*out_pte = ptep_get(ptep);
	return ptep;
}

/* ---- Native Linux Page Fault & PMP Refill Handler ---- */

bool esp32p4_mmu_handle_fault(struct pt_regs *regs)
{
	struct mm_struct *mm = current->mm;
	struct esp32p4_mmu_ctx *ctx;
	unsigned long addr = regs->badaddr;
	unsigned long orig_cause = regs->cause;
	unsigned long pg_cause;
	u8 need_perm, perms;
	u32 uslot;
	unsigned int cpu;
	unsigned long flags;
	bool need_mm_fault;
	int ret;

	if (!user_mode(regs) || !mm)
		return false;

	atomic_inc(&st_page_faults);

	/* Strict aperture enforcement: kernel/alias/MMIO faults are immediate SIGSEGV */
	if (addr < P4_MMU_USER_START || addr >= P4_MMU_USER_END)
		return false;

	ctx = READ_ONCE(mm->context.p4_mmu);
	if (!ctx)
		return false;

	if (orig_cause == EXC_INST_ACCESS) {
		pg_cause = EXC_INST_PAGE_FAULT;
		need_perm = P4_PMP_X;
	} else if (orig_cause == EXC_LOAD_ACCESS) {
		pg_cause = EXC_LOAD_PAGE_FAULT;
		need_perm = P4_PMP_R;
	} else if (orig_cause == EXC_STORE_ACCESS) {
		pg_cause = EXC_STORE_PAGE_FAULT;
		need_perm = P4_PMP_W;
	} else {
		return false;
	}

	uslot = (u32)((addr - P4_MMU_USER_START) >> PAGE_SHIFT);

	/*
	 * Fast path: consult only ctx metadata updated synchronously under PTL
	 * by RISC-V PTE mutators (never write back an unlocked pte snapshot).
	 */
	cpu = get_cpu();
	raw_spin_lock_irqsave(&ctx->lock, flags);
	perms = p4_pmp_perm_map_get(&ctx->perm_map, uslot);
	if (perms & need_perm) {
		raw_spin_lock(&p4_hw_lock);
		if (cpumask_empty(&p4_pending_harts) &&
		    p4_cpus[cpu].state == P4_CPU_ADMITTED &&
		    p4_cpus[cpu].admitted_mm == mm &&
		    p4_cpus[cpu].admitted_map_gen == ctx->map_gen &&
		    p4_cpus[cpu].admitted_perm_gen == ctx->perm_gen &&
		    test_bit(uslot, (const unsigned long *)ctx->perm_map.present) &&
		    p4_slot_matches_locked(uslot, ctx->slot_phys[uslot])) {
			/* Pure PMP eviction refill: coalesce without invalidating sibling grants */
			p4_pmp_refill_coalesced_locked(cpu, ctx, uslot,
						       regs->epc, regs->sp);
			raw_spin_unlock(&p4_hw_lock);
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
			put_cpu();
			atomic_inc(&st_pmp_fast_faults);
			return true;
		}
		raw_spin_unlock(&p4_hw_lock);
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		put_cpu();

		ret = p4_admit_mm_txn(mm, uslot, need_perm, regs->epc, regs->sp);
		switch (ret) {
		case 0:
			atomic_inc(&st_pmp_fast_faults);
			return true;
		case -EAGAIN:
		case -ETIMEDOUT:
			return true;
		default:
			return false;
		}
	}
	raw_spin_unlock_irqrestore(&ctx->lock, flags);
	put_cpu();

	/*
	 * Slow path: invoke standard Linux handle_page_fault() -> handle_mm_fault()
	 * for demand allocation, file-backed page cache faults, genuine COW, or SIGSEGV.
	 */
	regs->cause = pg_cause;
	handle_page_fault(regs);
	regs->cause = orig_cause;

	/*
	 * Re-check ctx under ctx->lock (populated by Linux under PTL); do not
	 * synthesize ctx updates from an unlocked PTE walk.
	 */
	raw_spin_lock_irqsave(&ctx->lock, flags);
	need_mm_fault = (p4_pmp_perm_map_get(&ctx->perm_map, uslot) & need_perm) != 0;
	raw_spin_unlock_irqrestore(&ctx->lock, flags);

	if (need_mm_fault)
		p4_admit_mm_txn(mm, uslot, need_perm, regs->epc, regs->sp);
	/* handle_page_fault() already delivered SIGSEGV/SIGBUS on error */
	return true;
}

/* ---- Complete M-Mode Kernel Uaccess (Software PTE Walk + COW + Atomic-Safe) ---- */

static int p4_resolve_user_page(struct mm_struct *mm, unsigned long uaddr,
				bool write, struct page **out_page,
				void **out_kaddr)
{
	pte_t pte;
	pte_t *ptep;
	unsigned long pfn;
	bool can_sleep = !faulthandler_disabled() && !in_atomic() && !irqs_disabled();

retry:
	if (uaddr < P4_MMU_USER_START || uaddr >= P4_MMU_USER_END)
		return -EFAULT;

	/* Fast check of current software PTE */
	rcu_read_lock();
	ptep = p4_walk_user_pte(mm, uaddr, &pte);
	if (ptep && pte_present(pte) && (pte_val(pte) & _PAGE_USER)) {
		bool ok = write ? (pte_write(pte) && pte_dirty(pte)) :
				  (pte_val(pte) & (_PAGE_READ | _PAGE_WRITE));
		if (ok) {
			pfn = pte_pfn(pte);
			if (pfn_valid(pfn)) {
				struct page *pg = pfn_to_page(pfn);

				if (get_page_unless_zero(pg)) {
					rcu_read_unlock();
					*out_page = pg;
					*out_kaddr = page_address(pg) + (uaddr & ~PAGE_MASK);
					return 0;
				}
			}
		}
	}
	rcu_read_unlock();

	if (!can_sleep)
		return -EFAULT;

	/* Sleepable path: invoke genuine Linux handle_mm_fault (demand alloc / COW / A+D) */
	{
		struct vm_area_struct *vma;
		vm_fault_t fault;
		unsigned int flags = FAULT_FLAG_USER | (write ? FAULT_FLAG_WRITE : 0);

		mmap_read_lock(mm);
		vma = find_vma(mm, uaddr);
		if (!vma || vma->vm_start > uaddr) {
			mmap_read_unlock(mm);
			return -EFAULT;
		}
		if (write && !(vma->vm_flags & VM_WRITE)) {
			mmap_read_unlock(mm);
			return -EFAULT;
		}
		if (!write && !(vma->vm_flags & (VM_READ | VM_WRITE))) {
			mmap_read_unlock(mm);
			return -EFAULT;
		}
		if (write)
			atomic_inc(&st_uaccess_cow_faults);
		fault = handle_mm_fault(vma, uaddr, flags, NULL);
		mmap_read_unlock(mm);
		if (fault & VM_FAULT_ERROR)
			return -EFAULT;
		goto retry;
	}
}

/*
 * ESP32-P4 v1.3 TRM ch.7.3.3.1-3, External Memory and Cache Operations.
 * The two virtual aliases can cache different contents for the same PSRAM
 * frame. Pin the selected MSPI mapping with p4_hw_lock while accessing it.
 * The software PTE has already authorized and pinned the backing page.
 */
static void *p4_uaccess_alias_locked(struct page *page, unsigned long addr,
				    void *linear)
{
	unsigned int slot = (addr - P4_MMU_USER_START) >> PAGE_SHIFT;
	u16 phys_page;

	lockdep_assert_held(&p4_hw_lock);
	if (!p4_pfn_to_psram_page(page_to_pfn(page), &phys_page))
		return linear;
	if (slot < P4_MMU_USER_SLOTS && test_bit(slot, p4_hw_installed_bm) &&
	    p4_hw_installed_phys[slot] == phys_page)
		return (void *)addr;

	slot = p4_find_resident_page_locked(phys_page);
	if (slot == P4_MMU_USER_SLOTS)
		return linear;
	return (void *)(P4_MMU_USER_START + (slot << PAGE_SHIFT) +
			offset_in_page(addr));
}

void copy_user_highpage(struct page *to, struct page *from,
			unsigned long addr, struct vm_area_struct *vma)
{
	void *dest = page_address(to);
	void *src = page_address(from);
	unsigned long flags;

	/*
	 * TRM ch.9.3.3.1-3 System and Memory: the PSRAM remap can leave
	 * dirty user data absent from the cached linear alias. Keep the
	 * resident translation stable while copying the COW source.
	 */
	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	src = p4_uaccess_alias_locked(from, addr & PAGE_MASK, src);
	memcpy(dest, src, PAGE_SIZE);
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	kmsan_unpoison_memory(dest, PAGE_SIZE);
}

static unsigned long p4_uaccess_common(void *kbuf, unsigned long uaddr,
				       unsigned long n, int mode)
{
	struct mm_struct *mm = current->mm;
	unsigned long rem = n;

	if (!n)
		return 0;
	atomic_inc(&st_uaccess_calls);
	if (!mm || uaddr < P4_MMU_USER_START || uaddr >= P4_MMU_USER_END ||
	    n > P4_MMU_USER_END - uaddr) {
		atomic_inc(&st_uaccess_faults);
		return n;
	}

	while (rem > 0) {
		unsigned long chunk = min_t(unsigned long, rem,
					    PAGE_SIZE - (uaddr & ~PAGE_MASK));
		struct page *pg = NULL;
		void *kaddr = NULL;
		unsigned long flags;

		if (p4_resolve_user_page(mm, uaddr, mode != 0, &pg, &kaddr) != 0) {
			atomic_inc(&st_uaccess_faults);
			return rem;
		}

		raw_spin_lock_irqsave(&p4_hw_lock, flags);
		kaddr = p4_uaccess_alias_locked(pg, uaddr, kaddr);
		if (mode == 0)
			memcpy(kbuf, kaddr, chunk);
		else if (mode == 1)
			memcpy(kaddr, kbuf, chunk);
		else
			memset(kaddr, 0, chunk);
		raw_spin_unlock_irqrestore(&p4_hw_lock, flags);

		put_page(pg);
		if (kbuf)
			kbuf = (u8 *)kbuf + chunk;
		uaddr += chunk;
		rem -= chunk;
	}
	return 0;
}

unsigned long esp32p4_mmu_copy_from_user(void *to, const void __user *from,
					 unsigned long n)
{
	return p4_uaccess_common(to, (unsigned long)from, n, 0);
}
EXPORT_SYMBOL(esp32p4_mmu_copy_from_user);

unsigned long esp32p4_mmu_copy_to_user(void __user *to, const void *from,
				       unsigned long n)
{
	return p4_uaccess_common((void *)from, (unsigned long)to, n, 1);
}
EXPORT_SYMBOL(esp32p4_mmu_copy_to_user);

unsigned long esp32p4_mmu_clear_user(void __user *to, unsigned long n)
{
	return p4_uaccess_common(NULL, (unsigned long)to, n, 2);
}
EXPORT_SYMBOL(esp32p4_mmu_clear_user);

int esp32p4_mmu_futex_atomic_op(int op, int oparg, int *oval, u32 __user *uaddr)
{
	struct mm_struct *mm = current->mm;
	unsigned long addr = (unsigned long)uaddr;
	struct page *pg = NULL;
	void *kaddr = NULL;
	u32 *kp;
	unsigned long flags;
	int oldval = 0, ret = 0;

	if (!mm || (addr & 3UL) || addr < P4_MMU_USER_START ||
	    addr > P4_MMU_USER_END - sizeof(u32))
		return -EFAULT;

	/* Must NOT sleep inside futex atomic section; return -EFAULT so core faults in */
	pagefault_disable();
	ret = p4_resolve_user_page(mm, addr, true, &pg, &kaddr);
	pagefault_enable();
	if (ret)
		return -EFAULT;

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	kp = p4_uaccess_alias_locked(pg, addr, kaddr);
	switch (op) {
	case FUTEX_OP_SET:
		asm volatile("amoswap.w.aqrl %0, %2, (%1)" : "=r"(oldval) : "r"(kp), "r"(oparg) : "memory");
		break;
	case FUTEX_OP_ADD:
		asm volatile("amoadd.w.aqrl %0, %2, (%1)" : "=r"(oldval) : "r"(kp), "r"(oparg) : "memory");
		break;
	case FUTEX_OP_OR:
		asm volatile("amoor.w.aqrl %0, %2, (%1)" : "=r"(oldval) : "r"(kp), "r"(oparg) : "memory");
		break;
	case FUTEX_OP_ANDN:
		asm volatile("amoand.w.aqrl %0, %2, (%1)" : "=r"(oldval) : "r"(kp), "r"(~oparg) : "memory");
		break;
	case FUTEX_OP_XOR:
		asm volatile("amoxor.w.aqrl %0, %2, (%1)" : "=r"(oldval) : "r"(kp), "r"(oparg) : "memory");
		break;
	default:
		ret = -ENOSYS;
		break;
	}
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	put_page(pg);
	if (!ret)
		*oval = oldval;
	return ret;
}

int esp32p4_mmu_futex_cmpxchg(u32 *uval, u32 __user *uaddr, u32 oldval, u32 newval)
{
	struct mm_struct *mm = current->mm;
	unsigned long addr = (unsigned long)uaddr;
	struct page *pg = NULL;
	void *kaddr = NULL;
	u32 *kp, val;
	uintptr_t tmp;
	unsigned long flags;
	int ret;

	if (!mm || (addr & 3UL) || addr < P4_MMU_USER_START ||
	    addr > P4_MMU_USER_END - sizeof(u32))
		return -EFAULT;

	pagefault_disable();
	ret = p4_resolve_user_page(mm, addr, true, &pg, &kaddr);
	pagefault_enable();
	if (ret)
		return -EFAULT;

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	kp = p4_uaccess_alias_locked(pg, addr, kaddr);
	asm volatile(
		"1: lr.w %[v], (%[p])\n\t"
		"   bne %[v], %z[ov], 2f\n\t"
		"   sc.w.aqrl %[t], %z[nv], (%[p])\n\t"
		"   bnez %[t], 1b\n\t"
		"2:\n\t"
		: [v] "=&r"(val), [t] "=&r"(tmp)
		: [p] "r"(kp), [ov] "Jr"((long)(int)oldval), [nv] "Jr"(newval)
		: "memory");
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	put_page(pg);
	*uval = val;
	return 0;
}

/* ---- User VA Aperture Placement (strictly [P4_MMU_USER_START, P4_MMU_USER_END)) ---- */

unsigned long arch_get_unmapped_area(struct file *filp, unsigned long addr,
				     unsigned long len, unsigned long pgoff,
				     unsigned long flags, vm_flags_t vm_flags)
{
	struct mm_struct *mm = current->mm;
	struct vm_area_struct *vma;
	struct vm_unmapped_area_info info = {};
	unsigned long area;

	if (len > P4_MMU_USER_END - P4_MMU_USER_START)
		return -ENOMEM;

	if (flags & MAP_FIXED) {
		if (addr < P4_MMU_USER_START || addr >= P4_MMU_USER_END ||
		    len > P4_MMU_USER_END - addr)
			return -EINVAL;
		return addr;
	}

	if (addr) {
		addr = PAGE_ALIGN(addr);
		if (addr >= P4_MMU_USER_START && addr < P4_MMU_USER_END &&
		    len <= P4_MMU_USER_END - addr) {
			vma = find_vma(mm, addr);
			if (!vma || addr + len <= vm_start_gap(vma))
				return addr;
		}
	}

	info.length = len;
	info.low_limit = max_t(unsigned long, mm->mmap_base, P4_MMU_USER_START);
	info.high_limit = P4_MMU_USER_END;
	area = vm_unmapped_area(&info);
	if (area == -ENOMEM && info.low_limit > P4_MMU_USER_START) {
		info.low_limit = P4_MMU_USER_START;
		area = vm_unmapped_area(&info);
	}
	return area;
}

/* ---- Compact Software Page-Table Slab Allocators ---- */

void *esp32p4_pgd_alloc(void)
{
	return kmem_cache_zalloc(p4_pgd_cache, GFP_KERNEL);
}

void esp32p4_pgd_free(void *pgd)
{
	kmem_cache_free(p4_pgd_cache, pgd);
}

/* ---- Scheduler Compatibility Queries (M4 Dual-Core Support) ---- */

bool esp32p4_mmu_task_compatible_with_cpu(struct task_struct *p, int cpu)
{
	struct esp32p4_mmu_ctx *ctx;
	unsigned long flags;
	bool compat = true;

	if (!IS_ENABLED(CONFIG_SMP) || num_online_cpus() < 2 || !p || !p->mm)
		return true;
	ctx = READ_ONCE(p->mm->context.p4_mmu);
	if (!ctx)
		return true;

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	if (raw_spin_trylock(&ctx->lock)) {
		compat = p4_ctx_compatible_with_peers_locked(cpu, ctx);
		raw_spin_unlock(&ctx->lock);
	} else {
		compat = false;
	}
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	return compat;
}

int esp32p4_mmu_select_compat_cpu(struct task_struct *p, int new_cpu)
{
	int alt;

	if (!IS_ENABLED(CONFIG_SMP) || num_online_cpus() < 2 || !p || !p->mm)
		return new_cpu;
	if (esp32p4_mmu_task_compatible_with_cpu(p, new_cpu))
		return new_cpu;
	for_each_cpu_and(alt, p->cpus_ptr, cpu_online_mask) {
		if (alt == new_cpu)
			continue;
		if (esp32p4_mmu_task_compatible_with_cpu(p, alt)) {
			atomic_inc(&st_sched_compat_picks);
			return alt;
		}
	}
	return new_cpu;
}

void esp32p4_mmu_record_sched_pick(bool compat_pick)
{
	if (compat_pick)
		atomic_inc(&st_sched_compat_picks);
	else
		atomic_inc(&st_sched_conflict_defers);
}

/* ---- Boot Initialization & /proc/p4mmu_stats ---- */

void __init esp32p4_mmu_init_boot(void)
{
	phys_addr_t ram_start = memblock_start_of_DRAM();
	phys_addr_t ram_end = memblock_end_of_DRAM();
	u32 pwr, s, linear_slots;

	static_assert(PAGE_SHIFT == P4_MMU_SLOT_SHIFT);
	static_assert(sizeof(unsigned long) == sizeof(u32));
	/*
	 * Retain the standard 1 MiB stack guard with the 64 KiB PSRAM
	 * pages used by the mapping in TRM ch.7.3.3.1. Command-line
	 * parsing runs later and can set an explicit page count.
	 */
	stack_guard_gap = 1UL << 20;
	if (ram_start != P4_MMU_PSRAM_BASE || ram_end <= ram_start ||
	    ram_end > P4_MMU_LINEAR_END || !IS_ALIGNED(ram_end, PAGE_SIZE))
		panic("esp32p4-mmu: unsupported PSRAM range [%pa, %pa)\n",
		      &ram_start, &ram_end);
	linear_slots = (ram_end - ram_start) >> PAGE_SHIFT;

	/* Configure MSPI0 PSRAM MMU for 64 KiB pages, powered up */
	pwr = *P4_MMU_POWER_CTRL;
	pwr &= ~(3U << 3);
	pwr |= BIT(2);
	pwr &= ~BIT(1);
	*P4_MMU_POWER_CTRL = pwr;

	/*
	 * ESP-IDF mmu_ll_write_entry() programs the PSRAM index and content
	 * registers. Keep each installed physical page at its linear address;
	 * the DT reservations inside that range remain reserved by memblock.
	 */
	for (s = 0; s < linear_slots; s++)
		p4_hw_mmu_write_slot(s, s);
	for (; s < P4_MMU_SLOT_COUNT; s++)
		p4_hw_mmu_clear_slot(s);

	bitmap_zero(p4_hw_installed_bm, P4_MMU_USER_SLOTS);
	p4_pmp_init_cpu(0);

	pr_info("esp32p4-mmu: %u MiB linear PSRAM, %u identity slots, 64 KiB pages\n",
		linear_slots >> (20 - PAGE_SHIFT), linear_slots);
	pr_info("esp32p4-mmu: user VA [%#lx, %#lx), vmalloc [%#lx, %#lx)\n",
		P4_MMU_USER_START, P4_MMU_USER_END,
		P4_MMU_VMALLOC_START, P4_MMU_VMALLOC_END);
}

void __init pgtable_cache_init(void)
{
	p4_pgd_cache = kmem_cache_create("p4_pgd", PTRS_PER_PGD * sizeof(pgd_t),
					 PTRS_PER_PGD * sizeof(pgd_t),
					 SLAB_PANIC, NULL);
	p4_ctx_cache = kmem_cache_create("p4_mmu_ctx", sizeof(struct esp32p4_mmu_ctx),
					 0, SLAB_PANIC, NULL);
}

void esp32p4_mmu_init_secondary_cpu(void)
{
	p4_pmp_init_cpu(smp_processor_id());
}

static const char *const p4_evict_policy_names[P4_PMP_EVICT_NR] = {
	[P4_PMP_EVICT_RR] = "rr",
	[P4_PMP_EVICT_LRU] = "lru",
	[P4_PMP_EVICT_SIZE_LRU] = "size_lru",
	[P4_PMP_EVICT_COST_AGE] = "cost_age",
};

static int p4mmu_stats_show(struct seq_file *m, void *v)
{
	unsigned long flags;
	u64 refill_pages, load_grants, load_pages, consolidations, freed_slots;
	u64 evictions, evicted_pages, refill_cycles_total;
	u32 refill_cycles_max, hist[P4_PMP_MAX_ORDER + 1];
	enum p4_pmp_evict_policy pol;
	int o;

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	refill_pages = st_pmp_refill_pages;
	load_grants = st_pmp_load_grants;
	load_pages = st_pmp_load_pages;
	consolidations = st_pmp_consolidations;
	freed_slots = st_pmp_freed_slots;
	evictions = st_pmp_evictions;
	evicted_pages = st_pmp_evicted_pages;
	refill_cycles_total = st_pmp_refill_cycles_total;
	refill_cycles_max = st_pmp_refill_cycles_max;
	pol = READ_ONCE(p4_pmp_evict_policy);
	for (o = 0; o <= (int)P4_PMP_MAX_ORDER; o++)
		hist[o] = st_pmp_order_hist[o];
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);

	seq_printf(m, "switch_mm=%d\n", atomic_read(&st_switch_mm));
	seq_printf(m, "fastpath_same_mm=%d\n", atomic_read(&st_fastpath_same_mm));
	seq_printf(m, "fastpath_unchanged_map=%d\n", atomic_read(&st_fastpath_unchanged_map));
	seq_printf(m, "pmp_loads=%d\n", atomic_read(&st_pmp_loads));
	seq_printf(m, "pmp_refills=%d\n", atomic_read(&st_pmp_refills));
	seq_printf(m, "mmu_writes=%d\n", atomic_read(&st_mmu_writes));
	seq_printf(m, "mapping_txns=%d\n", atomic_read(&st_mapping_txns));
	seq_printf(m, "compat_admits=%d\n", atomic_read(&st_compat_admits));
	seq_printf(m, "conflict_withdraws=%d\n", atomic_read(&st_conflict_withdraws));
	seq_printf(m, "withdraw_timeouts=%d\n", atomic_read(&st_withdraw_timeouts));
	seq_printf(m, "concurrent_compat_pairs=%d\n", atomic_read(&st_concurrent_compat_pairs));
	seq_printf(m, "page_faults=%d\n", atomic_read(&st_page_faults));
	seq_printf(m, "pmp_fast_faults=%d\n", atomic_read(&st_pmp_fast_faults));
	seq_printf(m, "uaccess_calls=%d\n", atomic_read(&st_uaccess_calls));
	seq_printf(m, "uaccess_faults=%d\n", atomic_read(&st_uaccess_faults));
	seq_printf(m, "uaccess_cow_faults=%d\n", atomic_read(&st_uaccess_cow_faults));
	seq_printf(m, "cache_attempts=%d\n", atomic_read(&st_cache_attempts));
	seq_printf(m, "cache_ok=%d\n", atomic_read(&st_cache_ok));
	seq_printf(m, "cache_errors=%d\n", atomic_read(&st_cache_errors));
	seq_printf(m, "tlb_flushes=%d\n", atomic_read(&st_tlb_flushes));
	seq_printf(m, "sched_compat_picks=%d\n", atomic_read(&st_sched_compat_picks));
	seq_printf(m, "sched_conflict_defers=%d\n", atomic_read(&st_sched_conflict_defers));
	seq_printf(m, "pmp_refill_pages=%llu\n", refill_pages);
	seq_printf(m, "pmp_load_grants=%llu\n", load_grants);
	seq_printf(m, "pmp_load_pages=%llu\n", load_pages);
	seq_printf(m, "pmp_consolidations=%llu\n", consolidations);
	seq_printf(m, "pmp_freed_slots=%llu\n", freed_slots);
	seq_printf(m, "pmp_evictions=%llu\n", evictions);
	seq_printf(m, "pmp_evicted_pages=%llu\n", evicted_pages);
	seq_printf(m, "pmp_refill_cycles_total=%llu\n", refill_cycles_total);
	seq_printf(m, "pmp_refill_cycles_max=%u\n", refill_cycles_max);
	seq_printf(m, "pmp_evict_policy=%s\n",
		   (pol < P4_PMP_EVICT_NR) ? p4_evict_policy_names[pol] : "unknown");
	seq_printf(m, "pmp_order_hist=%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
		   hist[0], hist[1], hist[2], hist[3], hist[4],
		   hist[5], hist[6], hist[7], hist[8]);
	return 0;
}

static int p4mmu_evict_policy_show(struct seq_file *m, void *v)
{
	enum p4_pmp_evict_policy pol = READ_ONCE(p4_pmp_evict_policy);

	seq_printf(m, "%u (%s)\n", (unsigned int)pol,
		   (pol < P4_PMP_EVICT_NR) ? p4_evict_policy_names[pol] : "unknown");
	return 0;
}

static int p4mmu_evict_policy_open(struct inode *inode, struct file *file)
{
	return single_open(file, p4mmu_evict_policy_show, NULL);
}

static ssize_t p4mmu_evict_policy_write(struct file *file, const char __user *ubuf,
					size_t count, loff_t *ppos)
{
	char buf[32];
	size_t len = min(count, sizeof(buf) - 1);
	unsigned int val;
	int i;

	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';
	strim(buf);

	for (i = 0; i < P4_PMP_EVICT_NR; i++) {
		if (strcmp(buf, p4_evict_policy_names[i]) == 0) {
			WRITE_ONCE(p4_pmp_evict_policy, (enum p4_pmp_evict_policy)i);
			return count;
		}
	}
	if (kstrtouint(buf, 10, &val) == 0 && val < P4_PMP_EVICT_NR) {
		WRITE_ONCE(p4_pmp_evict_policy, (enum p4_pmp_evict_policy)val);
		return count;
	}
	return -EINVAL;
}

static const struct proc_ops p4mmu_evict_policy_ops = {
	.proc_open = p4mmu_evict_policy_open,
	.proc_read = seq_read,
	.proc_write = p4mmu_evict_policy_write,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static int __init esp32p4_mmu_proc_init(void)
{
	proc_create_single("p4mmu_stats", 0444, NULL, p4mmu_stats_show);
	proc_create("p4mmu_evict_policy", 0644, NULL, &p4mmu_evict_policy_ops);
	return 0;
}
late_initcall(esp32p4_mmu_proc_init);

static int p4_mmu_reclaim_pcp(struct notifier_block *nb, unsigned long action,
			      void *data)
{
	unsigned long *freed = data;
	unsigned long recovered = 0;
	struct zone *zone;

	/*
	 * The P4 PSRAM mapping uses 64 KiB pages (TRM ch.9.3.3.1, External
	 * Memory Address Mapping). The per-CPU lists can hold MiB of usable
	 * memory in a small PSRAM zone. Direct reclaim skips the normal
	 * drain when it reclaims nothing, so return those free pages to the
	 * buddy allocator before OOM selects a victim.
	 */
	for_each_populated_zone(zone) {
		unsigned long before, after;

		if (!managed_zone(zone))
			continue;
		before = zone_page_state_snapshot(zone, NR_FREE_PAGES);
		drain_all_pages(zone);
		after = zone_page_state_snapshot(zone, NR_FREE_PAGES);
		if (after > before)
			recovered += after - before;
	}

	*freed += recovered;
	return recovered ? NOTIFY_OK : NOTIFY_DONE;
}

static struct notifier_block p4_mmu_oom_notifier = {
	.notifier_call = p4_mmu_reclaim_pcp,
};

static int __init p4_mmu_register_oom_notifier(void)
{
	return register_oom_notifier(&p4_mmu_oom_notifier);
}
late_initcall(p4_mmu_register_oom_notifier);

/* ---- Required Linux MMU arch symbols for M-mode ESP32-P4 ---- */
#include <linux/binfmts.h>
#include <asm/fixmap.h>

pgprot_t vm_get_page_prot(vm_flags_t vm_flags)
{
	static const pgprot_t p4_prot_map[16] = {
		[VM_NONE]                                   = PAGE_NONE,
		[VM_READ]                                   = PAGE_READ,
		[VM_WRITE]                                  = PAGE_COPY,
		[VM_WRITE | VM_READ]                        = PAGE_COPY,
		[VM_EXEC]                                   = PAGE_EXEC,
		[VM_EXEC | VM_READ]                         = PAGE_READ_EXEC,
		[VM_EXEC | VM_WRITE]                        = PAGE_COPY_EXEC,
		[VM_EXEC | VM_WRITE | VM_READ]              = PAGE_COPY_EXEC,
		[VM_SHARED]                                 = PAGE_NONE,
		[VM_SHARED | VM_READ]                       = PAGE_READ,
		[VM_SHARED | VM_WRITE]                      = PAGE_SHARED,
		[VM_SHARED | VM_WRITE | VM_READ]            = PAGE_SHARED,
		[VM_SHARED | VM_EXEC]                       = PAGE_EXEC,
		[VM_SHARED | VM_EXEC | VM_READ]             = PAGE_READ_EXEC,
		[VM_SHARED | VM_EXEC | VM_WRITE]            = PAGE_SHARED_EXEC,
		[VM_SHARED | VM_EXEC | VM_WRITE | VM_READ]  = PAGE_SHARED_EXEC,
	};

	return p4_prot_map[vm_flags & (VM_READ | VM_WRITE | VM_EXEC | VM_SHARED)];
}
EXPORT_SYMBOL(vm_get_page_prot);

int arch_setup_additional_pages(struct linux_binprm *bprm, int uses_interp)
{
	return 0;
}

void __set_fixmap(enum fixed_addresses idx, phys_addr_t phys, pgprot_t prot)
{
}

void __meminit create_pgd_mapping(pgd_t *pgdp, uintptr_t va, phys_addr_t pa,
				  phys_addr_t sz, pgprot_t prot)
{
}
