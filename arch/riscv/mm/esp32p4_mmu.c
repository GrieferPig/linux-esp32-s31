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

/* ---- Per-hart PMP configuration ---- */
#define P4_PMP_R		0x01U
#define P4_PMP_W		0x02U
#define P4_PMP_X		0x04U
#define P4_PMP_A_TOR		0x08U
#define P4_PMP_A_NAPOT		0x18U
#define P4_PMP_A_MASK		0x18U
#define P4_PMP_L		0x80U
#define P4_PMP_SLOTS		16
#define P4_PMP_CFG_WORDS		(P4_PMP_SLOTS / 4)
#define P4_PMP_DYN_MAX		(P4_PMP_SLOTS - 1)
#define P4_PMP_GRANULE		128U

/*
 * ESP32-P4 v1.3 TRM ch.1.10.1, Standard Physical Memory Protection:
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
	u32 pmp_cursor;
	u32 pmp_used;
	u32 pmp_cfg_static[P4_PMP_CFG_WORDS];
	u8 pmp_nr_slots;
	u8 pmp_slots[P4_PMP_DYN_MAX];
	u32 pmp_base[P4_PMP_DYN_MAX];
	u32 pmp_size[P4_PMP_DYN_MAX];
	u8 pmp_valid[P4_PMP_DYN_MAX];
	atomic_t uaccess_depth;
	atomic_t withdraw_req_seq;
	atomic_t withdraw_ack_seq;
	atomic_t quiesce_pending; /* persisted obligation if timeout occurred */
};

static DEFINE_MUTEX(p4_txn_mutex);
static DEFINE_RAW_SPINLOCK(p4_hw_lock);

static struct p4_cpu_state p4_cpus[NR_CPUS];
static DECLARE_BITMAP(p4_hw_installed_bm, P4_MMU_USER_SLOTS);
static u16 p4_hw_installed_phys[P4_MMU_USER_SLOTS];
static u32 __maybe_unused p4_withdraw_timeout_ms = 50;

/* Compact slab caches for software page tables */
static struct kmem_cache *p4_pgd_cache;
static struct kmem_cache *p4_pte_cache;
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

/* ---- Low-level PMP CSR helpers ---- */

static inline u32 p4_pmp_napot(u32 base, u32 size)
{
	return (base >> 2) | ((size >> 3) - 1U);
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

static void p4_pmp_set(int idx, u32 pmpaddr, u8 cfg)
{
	int word = idx >> 2;
	int shift = (idx & 3) * 8;
	u32 cur = p4_read_pmpcfg(word);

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

	memset(state->pmp_valid, 0, sizeof(state->pmp_valid));
	state->pmp_used = 0;
	state->pmp_cursor = 0;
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
	 * ESP32-P4 v1.3 TRM ch.1.10.1, pmpXcfg.L and .A. The SPL owns
	 * any locked entries. A locked TOR entry also fixes the preceding
	 * pmpaddr, so that address cannot be used for a NAPOT grant.
	 */
	for (word = 0; word < P4_PMP_CFG_WORDS; word++) {
		u32 cfg = p4_read_pmpcfg(word);
		unsigned int index;

		state->pmp_cfg_static[word] = 0;
		for (index = 0; index < 4; index++) {
			u8 entry = cfg >> (index * 8);

			if (!(entry & P4_PMP_L))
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

static int p4_hw_user_map_locked(u32 uslot, u16 phys_page)
{
	u32 hw_slot = P4_MMU_USER_SLOT_BASE + uslot;
	u32 va = P4_MMU_USER_START + (uslot << PAGE_SHIFT);
	int ret;

	if (test_bit(uslot, p4_hw_installed_bm)) {
		if (p4_hw_installed_phys[uslot] == phys_page)
			return 0;
		ret = p4_cache_wb_inval_va(va, PAGE_SIZE);
		if (ret)
			return ret;
	}
	/*
	 * ESP32-P4 v1.3 TRM ch.7.3.3.3, Write-back and Invalidate.
	 * Publish the contents written through the linear alias before
	 * this frame is first accessed through a cached user alias.
	 */
	if (p4_find_resident_page_locked(phys_page) == P4_MMU_USER_SLOTS) {
		u32 linear = P4_MMU_PSRAM_BASE + ((u32)phys_page << PAGE_SHIFT);

		ret = p4_cache_wb_inval_va(linear, PAGE_SIZE);
		if (ret)
			return ret;
	}
	p4_hw_mmu_write_slot(hw_slot, phys_page);
	/*
	 * ESP32-P4 v1.3 TRM ch.7.3.3.3, Manual-Invalidate.
	 * Follow ESP-IDF s_do_mapping(): invalidate this VA after changing
	 * its translation. A previously invalid slot can leave stale cache
	 * lines in L1I, L1D or L2 even on the first installation.
	 */
	atomic_inc(&st_cache_attempts);
	ret = esp32p4_vm_cache_invalidate(va, PAGE_SIZE);
	if (ret) {
		atomic_inc(&st_cache_errors);
		p4_hw_mmu_clear_slot(hw_slot);
		__clear_bit(uslot, p4_hw_installed_bm);
		return ret;
	}
	atomic_inc(&st_cache_ok);
	__set_bit(uslot, p4_hw_installed_bm);
	p4_hw_installed_phys[uslot] = phys_page;
	return 0;
}

static void p4_hw_user_unmap_locked(u32 uslot)
{
	u32 hw_slot = P4_MMU_USER_SLOT_BASE + uslot;
	u32 va = P4_MMU_USER_START + (uslot << PAGE_SHIFT);

	if (!test_bit(uslot, p4_hw_installed_bm))
		return;
	p4_cache_wb_inval_va(va, PAGE_SIZE);
	p4_hw_mmu_clear_slot(hw_slot);
	__clear_bit(uslot, p4_hw_installed_bm);
	p4_hw_installed_phys[uslot] = 0;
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
 * Program per-hart PMP slots 1..15 from ctx using absolute-address NAPOT coalescing.
 * NEVER grants outside [P4_MMU_USER_START, P4_MMU_USER_END) and NEVER merges across
 * holes or different permissions.
 */
static void p4_pmp_load_ctx_locked(unsigned int cpu, struct esp32p4_mmu_ctx *ctx)
{
	struct p4_cpu_state *state = &p4_cpus[cpu];
	u32 s = 0, grant = 0;

	p4_pmp_clear_dyn(cpu);
	if (!ctx)
		return;

	while (s < P4_MMU_USER_SLOTS && grant < state->pmp_nr_slots) {
		u32 base, max_run = 1U;
		u8 p0;

		s = find_next_bit(ctx->slot_bm, P4_MMU_USER_SLOTS, s);
		if (s >= P4_MMU_USER_SLOTS)
			break;
		p0 = ctx->slot_perms[s];
		if (!p0) {
			s++;
			continue;
		}
		base = P4_MMU_USER_START + (s << PAGE_SHIFT);

		while ((s + max_run * 2U) <= P4_MMU_USER_SLOTS) {
			u32 next_size = (max_run * 2U) << PAGE_SHIFT;
			u32 k;
			bool ok = true;

			/* Absolute NAPOT alignment check */
			if (base & (next_size - 1U))
				break;
			for (k = max_run; k < max_run * 2U; k++) {
				if (!test_bit(s + k, ctx->slot_bm) ||
				    ctx->slot_perms[s + k] != p0) {
					ok = false;
					break;
				}
			}
			if (!ok)
				break;
			max_run *= 2U;
		}

		p4_pmp_set(state->pmp_slots[grant],
			   p4_pmp_napot(base, max_run << PAGE_SHIFT),
			   P4_PMP_A_NAPOT | p0);
		state->pmp_base[grant] = base;
		state->pmp_size[grant] = max_run << PAGE_SHIFT;
		state->pmp_valid[grant] = 1;
		grant++;
		s += max_run;
	}
	state->pmp_used = grant;
	state->pmp_cursor = 0;
	atomic_inc(&st_pmp_loads);
	asm volatile("fence iorw, iorw" ::: "memory");
}

static bool p4_pmp_install_single_locked(unsigned int cpu, u32 uslot, u8 perms,
					 unsigned long keep_pc, unsigned long keep_sp)
{
	struct p4_cpu_state *state = &p4_cpus[cpu];
	u32 base = P4_MMU_USER_START + (uslot << PAGE_SHIFT);
	u32 victim, i, tries;

	if (!perms)
		return false;

	/* Check if already covered by an existing grant */
	for (i = 0; i < state->pmp_nr_slots; i++) {
		if (state->pmp_valid[i] &&
		    base >= state->pmp_base[i] &&
		    base < state->pmp_base[i] + state->pmp_size[i]) {
			/* Replace in place (narrows coalesced grant to this page if perms changed) */
			p4_pmp_set(state->pmp_slots[i],
				   p4_pmp_napot(base, PAGE_SIZE),
				   P4_PMP_A_NAPOT | perms);
			state->pmp_base[i] = base;
			state->pmp_size[i] = PAGE_SIZE;
			asm volatile("fence iorw, iorw" ::: "memory");
			return true;
		}
	}

	if (state->pmp_used < state->pmp_nr_slots) {
		victim = state->pmp_used++;
	} else {
		victim = state->pmp_cursor % state->pmp_nr_slots;
		/* Avoid evicting the faulting instruction's text or stack page */
		for (tries = 0; tries < state->pmp_nr_slots; tries++) {
			u32 cand = (victim + tries) % state->pmp_nr_slots;
			u32 cb = state->pmp_base[cand];
			u32 ce = cb + state->pmp_size[cand];
			bool pin_pc = keep_pc >= cb && keep_pc < ce;
			bool pin_sp = keep_sp >= cb && keep_sp < ce;

			if (!pin_pc && !pin_sp) {
				victim = cand;
				break;
			}
		}
		state->pmp_cursor = (victim + 1U) % state->pmp_nr_slots;
	}

	p4_pmp_set(state->pmp_slots[victim],
		   p4_pmp_napot(base, PAGE_SIZE),
		   P4_PMP_A_NAPOT | perms);
	state->pmp_base[victim] = base;
	state->pmp_size[victim] = PAGE_SIZE;
	state->pmp_valid[victim] = 1;
	atomic_inc(&st_pmp_refills);
	asm volatile("fence iorw, iorw" ::: "memory");
	return true;
}

/* ---- Compatibility & Quiescence ---- */

static bool p4_ctxs_compatible_locked(const struct esp32p4_mmu_ctx *a,
				      const struct esp32p4_mmu_ctx *b)
{
	unsigned long s = 0;

	if (!a || !b || a == b)
		return true;

	while ((s = find_next_bit(a->slot_bm, P4_MMU_USER_SLOTS, s)) < P4_MMU_USER_SLOTS) {
		if (test_bit(s, b->slot_bm) && a->slot_phys[s] != b->slot_phys[s])
			return false;
		s++;
	}
	return true;
}

static bool p4_ctx_hw_matches_locked(const struct esp32p4_mmu_ctx *ctx)
{
	unsigned long s = 0;

	while ((s = find_next_bit(ctx->slot_bm, P4_MMU_USER_SLOTS, s)) < P4_MMU_USER_SLOTS) {
		if (!test_bit(s, p4_hw_installed_bm) ||
		    p4_hw_installed_phys[s] != ctx->slot_phys[s])
			return false;
		s++;
	}
	return true;
}

static void p4_try_complete_quiesce(unsigned int cpu)
{
	u32 req = atomic_read(&p4_cpus[cpu].withdraw_req_seq);

	if (atomic_read(&p4_cpus[cpu].withdraw_ack_seq) < req &&
	    atomic_read(&p4_cpus[cpu].uaccess_depth) == 0) {
		smp_wmb();
		atomic_set(&p4_cpus[cpu].withdraw_ack_seq, req);
		atomic_set(&p4_cpus[cpu].quiesce_pending, 0);
	}
}

#ifdef CONFIG_SMP
static void p4_ipi_withdraw_cb(void *info)
{
	unsigned int cpu = smp_processor_id();
	unsigned long flags;

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	p4_pmp_clear_dyn(cpu);
	p4_cpus[cpu].state = P4_CPU_WITHDRAWN;
	p4_cpus[cpu].admitted_mm = NULL;
	p4_cpus[cpu].admitted_ctx = NULL;
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);

	p4_try_complete_quiesce(cpu);
}

static int p4_withdraw_peer_locked(unsigned int peer)
{
	u32 seq;
	unsigned long waited_us = 0;
	unsigned long limit_us = p4_withdraw_timeout_ms * 1000UL;

	if (peer >= nr_cpu_ids || !cpu_online(peer))
		return 0;

	atomic_inc(&st_conflict_withdraws);
	atomic_set(&p4_cpus[peer].quiesce_pending, 1);
	seq = atomic_inc_return(&p4_cpus[peer].withdraw_req_seq);
	smp_wmb();

	smp_call_function_single(peer, p4_ipi_withdraw_cb, NULL, 0);

	while (atomic_read(&p4_cpus[peer].withdraw_ack_seq) < seq) {
		if (waited_us >= limit_us) {
			atomic_inc(&st_withdraw_timeouts);
			/* Obligation stays persisted in quiesce_pending! */
			return -ETIMEDOUT;
		}
		udelay(20);
		waited_us += 20;
	}
	smp_rmb();
	return 0;
}
#else
static int p4_withdraw_peer_locked(unsigned int peer)
{
	return 0;
}
#endif

/*
 * Slow-path admission transaction (sleepable context only).
 * Ensures peer compatibility (withdrawing conflicting peer with fail-closed timeout),
 * updates shared hardware PSRAM MMU slots, loads local PMP, and publishes ADMITTED.
 */
static int p4_admit_mm_txn(struct mm_struct *mm)
{
	struct esp32p4_mmu_ctx *ctx;
	unsigned int cpu, peer;
	unsigned long flags;

	if (!mm)
		return -EINVAL;
	ctx = READ_ONCE(mm->context.p4_mmu);
	if (!ctx)
		return 0;

	mutex_lock(&p4_txn_mutex);
retry_txn:
	cpu = get_cpu();
	peer = cpu ^ 1U;
	raw_spin_lock_irqsave(&ctx->lock, flags);
	raw_spin_lock(&p4_hw_lock);

	/* Check whether peer holds a conflicting admission */
	if (IS_ENABLED(CONFIG_SMP) && peer < nr_cpu_ids &&
	    p4_cpus[peer].state == P4_CPU_ADMITTED &&
	    p4_cpus[peer].admitted_ctx &&
	    p4_cpus[peer].admitted_ctx != ctx) {
		struct esp32p4_mmu_ctx *pctx = p4_cpus[peer].admitted_ctx;
		bool compat;

		if (raw_spin_trylock(&pctx->lock)) {
			compat = p4_ctxs_compatible_locked(ctx, pctx);
			raw_spin_unlock(&pctx->lock);
		} else {
			compat = false;
		}

		if (!compat) {
			int ret;

			raw_spin_unlock(&p4_hw_lock);
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
			put_cpu();

			ret = p4_withdraw_peer_locked(peer);
			if (ret) {
				mutex_unlock(&p4_txn_mutex);
				return ret;
			}
			goto retry_txn;
		}
		atomic_inc(&st_compat_admits);
	}

	/* Install any missing or differing hardware PSRAM MMU slots for ctx */
	if (p4_ctx_hw_matches_locked(ctx)) {
		atomic_inc(&st_fastpath_unchanged_map);
	} else {
		unsigned long s = 0;

		atomic_inc(&st_mapping_txns);
		p4_pmp_clear_dyn(cpu);
		while ((s = find_next_bit(ctx->slot_bm, P4_MMU_USER_SLOTS, s)) < P4_MMU_USER_SLOTS) {
			if (p4_hw_user_map_locked((u32)s, ctx->slot_phys[s]) != 0) {
				p4_pmp_clear_dyn(cpu);
				p4_cpus[cpu].state = P4_CPU_WITHDRAWN;
				p4_cpus[cpu].admitted_mm = NULL;
				p4_cpus[cpu].admitted_ctx = NULL;
				raw_spin_unlock(&p4_hw_lock);
				raw_spin_unlock_irqrestore(&ctx->lock, flags);
				put_cpu();
				mutex_unlock(&p4_txn_mutex);
				return -EIO;
			}
			s++;
		}
		asm volatile("fence.i" ::: "memory");
	}

	p4_pmp_load_ctx_locked(cpu, ctx);
	p4_cpus[cpu].state = P4_CPU_ADMITTED;
	p4_cpus[cpu].admitted_mm = mm;
	p4_cpus[cpu].admitted_ctx = ctx;
	p4_cpus[cpu].admitted_map_gen = ctx->map_gen;
	p4_cpus[cpu].admitted_perm_gen = ctx->perm_gen;

	if (IS_ENABLED(CONFIG_SMP) && peer < nr_cpu_ids &&
	    p4_cpus[peer].state == P4_CPU_ADMITTED &&
	    p4_cpus[peer].admitted_mm &&
	    p4_cpus[peer].admitted_mm != mm)
		atomic_inc(&st_concurrent_compat_pairs);

	raw_spin_unlock(&p4_hw_lock);
	raw_spin_unlock_irqrestore(&ctx->lock, flags);
	put_cpu();

	mutex_unlock(&p4_txn_mutex);
	return 0;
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
	unsigned int peer = cpu ^ 1U;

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

	/* Honor any persisted quiescence obligation before admitting */
	if (atomic_read(&p4_cpus[cpu].quiesce_pending)) {
		raw_spin_lock_irqsave(&p4_hw_lock, flags);
		p4_pmp_clear_dyn(cpu);
		p4_cpus[cpu].state = P4_CPU_WITHDRAWN;
		p4_cpus[cpu].admitted_mm = NULL;
		p4_cpus[cpu].admitted_ctx = NULL;
		raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
		p4_try_complete_quiesce(cpu);
		return;
	}

	raw_spin_lock_irqsave(&ctx->lock, flags);
	raw_spin_lock(&p4_hw_lock);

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

	/* Fast path 2: compatible with peer and HW MMU already matches */
	if (p4_ctx_hw_matches_locked(ctx)) {
		bool compat = true;

		if (IS_ENABLED(CONFIG_SMP) && peer < nr_cpu_ids &&
		    p4_cpus[peer].state == P4_CPU_ADMITTED &&
		    p4_cpus[peer].admitted_ctx &&
		    p4_cpus[peer].admitted_ctx != ctx) {
			struct esp32p4_mmu_ctx *pctx = p4_cpus[peer].admitted_ctx;

			if (raw_spin_trylock(&pctx->lock)) {
				compat = p4_ctxs_compatible_locked(ctx, pctx);
				raw_spin_unlock(&pctx->lock);
			} else {
				compat = false;
			}
		}

		if (compat) {
			p4_pmp_load_ctx_locked(cpu, ctx);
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
	}

	/* Conflict or missing HW translations: defer to trap/fault re-admission */
	p4_pmp_clear_dyn(cpu);
	p4_cpus[cpu].state = P4_CPU_WITHDRAWN;
	p4_cpus[cpu].admitted_mm = NULL;
	p4_cpus[cpu].admitted_ctx = NULL;
	raw_spin_unlock(&p4_hw_lock);
	raw_spin_unlock_irqrestore(&ctx->lock, flags);
}

void esp32p4_mmu_user_return_check(void)
{
	unsigned int cpu = smp_processor_id();
	struct mm_struct *mm = current->mm;
	struct esp32p4_mmu_ctx *ctx;

	if (!mm)
		return;
	ctx = READ_ONCE(mm->context.p4_mmu);
	if (!ctx)
		return;

	if (atomic_read(&p4_cpus[cpu].quiesce_pending) ||
	    p4_cpus[cpu].state != P4_CPU_ADMITTED ||
	    p4_cpus[cpu].admitted_mm != mm ||
	    p4_cpus[cpu].admitted_map_gen != READ_ONCE(ctx->map_gen) ||
	    p4_cpus[cpu].admitted_perm_gen != READ_ONCE(ctx->perm_gen)) {
		p4_pmp_clear_dyn(cpu);
		p4_cpus[cpu].state = P4_CPU_WITHDRAWN;
		p4_cpus[cpu].admitted_mm = NULL;
		p4_cpus[cpu].admitted_ctx = NULL;
		p4_try_complete_quiesce(cpu);
	}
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
	    p4_pfn_to_psram_page(__page_val_to_pfn(pte_raw), &phys_page)) {
		perms = p4_pte_to_pmp_perms(pte_raw);
		if (!test_bit(uslot, ctx->slot_bm) || ctx->slot_phys[uslot] != phys_page)
			ctx->map_gen++;
		if (ctx->slot_perms[uslot] != perms)
			ctx->perm_gen++;
		__set_bit(uslot, ctx->slot_bm);
		ctx->slot_phys[uslot] = phys_page;
		ctx->slot_perms[uslot] = perms;
	} else {
		if (test_bit(uslot, ctx->slot_bm)) {
			__clear_bit(uslot, ctx->slot_bm);
			ctx->slot_phys[uslot] = 0;
			ctx->slot_perms[uslot] = 0;
			ctx->map_gen++;
			ctx->perm_gen++;
		}
	}
	raw_spin_unlock_irqrestore(&ctx->lock, flags);
}

/* ---- TLB Invalidation Backend (Atomic-context safe!) ---- */

static void p4_ipi_invalidate_cpu_cb(void *info)
{
	unsigned int cpu = smp_processor_id();
	struct mm_struct *target_mm = info;
	unsigned long flags;

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	if (!target_mm || p4_cpus[cpu].admitted_mm == target_mm) {
		p4_pmp_clear_dyn(cpu);
		p4_cpus[cpu].state = P4_CPU_WITHDRAWN;
		p4_cpus[cpu].admitted_mm = NULL;
		p4_cpus[cpu].admitted_ctx = NULL;
	}
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	asm volatile("fence.i" ::: "memory");
}

void esp32p4_mmu_flush_tlb_all(void)
{
	unsigned long flags;
	unsigned int s;

	atomic_inc(&st_tlb_flushes);
	if (!irqs_disabled()) {
		on_each_cpu(p4_ipi_invalidate_cpu_cb, NULL, 1);
	} else {
		p4_ipi_invalidate_cpu_cb(NULL);
		if (IS_ENABLED(CONFIG_SMP)) {
			unsigned int peer = smp_processor_id() ^ 1U;
			if (peer < nr_cpu_ids)
				atomic_set(&p4_cpus[peer].quiesce_pending, 1);
		}
	}

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	for (s = 0; s < P4_MMU_USER_SLOTS; s++)
		p4_hw_user_unmap_locked(s);
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	asm volatile("fence.i" ::: "memory");
}

void esp32p4_mmu_flush_tlb_mm(struct mm_struct *mm)
{
	esp32p4_mmu_flush_tlb_range(mm, P4_MMU_USER_START, P4_MMU_USER_END);
}

void esp32p4_mmu_flush_tlb_range(struct mm_struct *mm, unsigned long start,
				 unsigned long end)
{
	unsigned long flags, a;

	atomic_inc(&st_tlb_flushes);
	if (!mm || mm == &init_mm) {
		esp32p4_mmu_flush_tlb_kernel_range(start, end);
		return;
	}

	/* Step 1: Synchronously revoke obsolete PMP grants on all CPUs admitting mm */
	if (!irqs_disabled()) {
		on_each_cpu(p4_ipi_invalidate_cpu_cb, mm, 1);
	} else {
		p4_ipi_invalidate_cpu_cb(mm);
		if (IS_ENABLED(CONFIG_SMP)) {
			unsigned int peer = smp_processor_id() ^ 1U;
			if (peer < nr_cpu_ids)
				atomic_set(&p4_cpus[peer].quiesce_pending, 1);
		}
	}

	/* Step 2: Unmap & writeback-invalidate affected hardware PSRAM MMU slots */
	if (start < P4_MMU_USER_START)
		start = P4_MMU_USER_START;
	if (end > P4_MMU_USER_END)
		end = P4_MMU_USER_END;
	if (start >= end)
		return;

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	for (a = start & PAGE_MASK; a < end; a += PAGE_SIZE) {
		u32 uslot = (u32)((a - P4_MMU_USER_START) >> PAGE_SHIFT);
		bool in_use_by_other = false;
		unsigned int c;

		for (c = 0; c < nr_cpu_ids; c++) {
			if (p4_cpus[c].state == P4_CPU_ADMITTED &&
			    p4_cpus[c].admitted_ctx &&
			    test_bit(uslot, p4_cpus[c].admitted_ctx->slot_bm)) {
				in_use_by_other = true;
				break;
			}
		}
		if (!in_use_by_other)
			p4_hw_user_unmap_locked(uslot);
	}
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	asm volatile("fence.i" ::: "memory");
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
	u8 need_perm;
	pte_t pte;
	pte_t *ptep;
	u16 phys_page;
	u32 uslot;
	unsigned int cpu;
	unsigned long flags;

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

	/* Fast path: check if software PTE already grants this access (PMP miss / re-admit) */
	ptep = p4_walk_user_pte(mm, addr, &pte);
	if (ptep && (p4_pte_to_pmp_perms(pte_val(pte)) & need_perm) &&
	    p4_pfn_to_psram_page(pte_pfn(pte), &phys_page)) {
		u8 perms = p4_pte_to_pmp_perms(pte_val(pte));
		bool already_admitted = false;

		esp32p4_mmu_update_pte(mm, addr, pte_val(pte));
		cpu = get_cpu();
		raw_spin_lock_irqsave(&ctx->lock, flags);
		raw_spin_lock(&p4_hw_lock);
		if (p4_cpus[cpu].state == P4_CPU_ADMITTED &&
		    p4_cpus[cpu].admitted_mm == mm &&
		    p4_cpus[cpu].admitted_map_gen == ctx->map_gen &&
		    p4_cpus[cpu].admitted_perm_gen == ctx->perm_gen &&
		    test_bit(uslot, p4_hw_installed_bm) &&
		    p4_hw_installed_phys[uslot] == phys_page) {
			/* Pure PMP eviction refill: preserve existing PMP grants! */
			p4_pmp_install_single_locked(cpu, uslot, perms, regs->epc, regs->sp);
			already_admitted = true;
		}
		raw_spin_unlock(&p4_hw_lock);
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		put_cpu();
		if (already_admitted) {
			atomic_inc(&st_pmp_fast_faults);
			return true;
		}

		if (p4_admit_mm_txn(mm) == 0) {
			cpu = get_cpu();
			raw_spin_lock_irqsave(&ctx->lock, flags);
			raw_spin_lock(&p4_hw_lock);
			if (p4_cpus[cpu].state == P4_CPU_ADMITTED &&
			    p4_cpus[cpu].admitted_mm == mm) {
				p4_hw_user_map_locked(uslot, phys_page);
				p4_pmp_install_single_locked(cpu, uslot, perms, regs->epc, regs->sp);
			}
			raw_spin_unlock(&p4_hw_lock);
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
			put_cpu();
			atomic_inc(&st_pmp_fast_faults);
			return true;
		}
		return false;
	}

	/*
	 * Slow path: invoke standard Linux handle_page_fault() -> handle_mm_fault()
	 * for demand allocation, file-backed page cache faults, genuine COW, or SIGSEGV!
	 */
	regs->cause = pg_cause;
	handle_page_fault(regs);
	regs->cause = orig_cause;

	/* If Linux resolved the fault (PTE now present & permitted), install HW MMU + PMP */
	ptep = p4_walk_user_pte(mm, addr, &pte);
	if (ptep && (p4_pte_to_pmp_perms(pte_val(pte)) & need_perm) &&
	    p4_pfn_to_psram_page(pte_pfn(pte), &phys_page)) {
		u8 perms = p4_pte_to_pmp_perms(pte_val(pte));

		esp32p4_mmu_update_pte(mm, addr, pte_val(pte));
		if (p4_admit_mm_txn(mm) == 0) {
			cpu = get_cpu();
			raw_spin_lock_irqsave(&ctx->lock, flags);
			raw_spin_lock(&p4_hw_lock);
			if (p4_cpus[cpu].state == P4_CPU_ADMITTED &&
			    p4_cpus[cpu].admitted_mm == mm) {
				p4_hw_user_map_locked(uslot, phys_page);
				p4_pmp_install_single_locked(cpu, uslot, perms, regs->epc, regs->sp);
			}
			raw_spin_unlock(&p4_hw_lock);
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
			put_cpu();
		}
	}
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

void *esp32p4_pte_alloc(void)
{
	return kmem_cache_zalloc(p4_pte_cache, GFP_PGTABLE_USER);
}

void esp32p4_pte_free(void *pte)
{
	kmem_cache_free(p4_pte_cache, pte);
}

/* ---- Scheduler Compatibility Queries (M4 Dual-Core Support) ---- */

bool esp32p4_mmu_mms_compatible(struct mm_struct *a, struct mm_struct *b)
{
	struct esp32p4_mmu_ctx *ca, *cb;
	unsigned long flags;
	bool compat = true;

	if (!a || !b || a == b || a == &init_mm || b == &init_mm)
		return true;
	ca = READ_ONCE(a->context.p4_mmu);
	cb = READ_ONCE(b->context.p4_mmu);
	if (!ca || !cb)
		return true;

	/* Lock in deterministic pointer order to prevent ABBA deadlock */
	if (ca < cb) {
		raw_spin_lock_irqsave(&ca->lock, flags);
		raw_spin_lock(&cb->lock);
		compat = p4_ctxs_compatible_locked(ca, cb);
		raw_spin_unlock(&cb->lock);
		raw_spin_unlock_irqrestore(&ca->lock, flags);
	} else {
		raw_spin_lock_irqsave(&cb->lock, flags);
		raw_spin_lock(&ca->lock);
		compat = p4_ctxs_compatible_locked(ca, cb);
		raw_spin_unlock(&ca->lock);
		raw_spin_unlock_irqrestore(&cb->lock, flags);
	}
	return compat;
}

bool esp32p4_mmu_task_compatible_with_cpu(struct task_struct *p, int cpu)
{
	int peer = cpu ^ 1;
	struct esp32p4_mmu_ctx *ctx, *pctx;
	unsigned long flags;
	bool compat = true;

	if (!IS_ENABLED(CONFIG_SMP) || peer >= nr_cpu_ids || !p || !p->mm)
		return true;
	ctx = READ_ONCE(p->mm->context.p4_mmu);
	if (!ctx)
		return true;

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	if (p4_cpus[peer].state == P4_CPU_ADMITTED &&
	    p4_cpus[peer].admitted_ctx &&
	    p4_cpus[peer].admitted_ctx != ctx) {
		pctx = p4_cpus[peer].admitted_ctx;
		if (raw_spin_trylock(&ctx->lock)) {
			if (raw_spin_trylock(&pctx->lock)) {
				compat = p4_ctxs_compatible_locked(ctx, pctx);
				raw_spin_unlock(&pctx->lock);
			} else {
				compat = false;
			}
			raw_spin_unlock(&ctx->lock);
		} else {
			compat = false;
		}
	}
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	return compat;
}

int esp32p4_mmu_select_compat_cpu(struct task_struct *p, int new_cpu)
{
	int alt;

	if (!IS_ENABLED(CONFIG_SMP) || nr_cpu_ids < 2 || !p || !p->mm)
		return new_cpu;
	alt = new_cpu ^ 1;
	if (alt >= nr_cpu_ids || !cpu_online(alt) || !cpumask_test_cpu(alt, p->cpus_ptr))
		return new_cpu;
	if (!esp32p4_mmu_task_compatible_with_cpu(p, new_cpu) &&
	    esp32p4_mmu_task_compatible_with_cpu(p, alt)) {
		atomic_inc(&st_sched_compat_picks);
		return alt;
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

static int p4mmu_stats_show(struct seq_file *m, void *v)
{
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
	return 0;
}

static int __init esp32p4_mmu_proc_init(void)
{
	proc_create_single("p4mmu_stats", 0444, NULL, p4mmu_stats_show);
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
