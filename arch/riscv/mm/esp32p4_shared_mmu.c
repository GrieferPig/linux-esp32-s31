// SPDX-License-Identifier: GPL-2.0-only
/*
 * Experimental ESP32-P4 Shared PSRAM Remapper + Per-Hart PMP Protection
 *
 * Correctness Model & Locking Order:
 *   1. p4vm_txn_mutex   (mutex: serializes slow-path MMU transactions & IPI quiescence)
 *   2. p4vm_share_lock  (mutex: protects shared-page token table)
 *   3. ctx->lock        (raw_spinlock_t: protects per-mm bitmap, frames, perms, gens)
 *   4. p4vm_hw_lock     (raw_spinlock_t: protects installed MMU table & per-CPU admission)
 *   5. p4_cache_engine_lock (inside drivers/cache/esp32p4_cache.c)
 *
 * Invariants:
 *   - A hart has active dynamic PMP grants or may perform dynamic uaccess ONLY while
 *     p4vm_cpus[cpu].state == P4VM_CPU_ADMITTED with matching map_gen and installed HW MMU.
 *   - switch_mm() (IRQ-disabled) NEVER waits synchronously for a peer IPI; if the incoming
 *     mm conflicts with the peer's active admission, switch_mm() marks this CPU WITHDRAWN
 *     and clears dynamic PMP slots 8..15. On the first dynamic access, the trap handler
 *     runs with IRQs enabled and performs a coherent readmission transaction.
 *   - Withdrawal quiescence requires BOTH PMP revocation AND uaccess_depth == 0 on the peer.
 *     If withdrawal or permission-invalidation times out, the operation FAILS CLOSED without
 *     mutating the hardware MMU or releasing outgoing frames.
 *   - Backing 64 KiB pages are allocated as compound order-4 pages (__GFP_COMP) wrapped in
 *     refcounted struct p4vm_phys_frame objects so all 16 subpages are freed cleanly on last put.
 *   - B1 mode (CONFIG_ESP32P4_PMP_PROTECT_ONLY) statically maps slots 320..351 once at boot
 *     (runtime mmu_writes=0) and enforces explicit per-slot ownership (private MAP claims
 *     exclusive ownership or returns -EBUSY; shared MAP requires matching share_id; COW on
 *     a shared B1 slot is unsupported without dynamic MMU remapping).
 */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gfp.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/mutex.h>
#include <linux/proc_fs.h>
#include <linux/refcount.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/smp.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/soc/espressif/esp32p4.h>
#include <asm/cacheflush.h>
#include <asm/csr.h>
#include <asm/esp32p4_vm.h>
#include <asm/ptrace.h>

/* Hardware PSRAM MSPI0 MMU registers (TRM / ESP-IDF spi_mem_s_reg.h) */
#define P4_MMU_ITEM_CONTENT_REG   ((void __iomem *)0x5008E37CU)
#define P4_MMU_ITEM_INDEX_REG     ((void __iomem *)0x5008E380U)
#define P4_MMU_PSRAM_VALID        BIT(11)
#define P4_MMU_PSRAM_ACCESS       BIT(10)
#define P4_MMU_PSRAM_PAGE_MASK    0x3FFU

/* PMP dynamic user slots: 8..15 (8 entries), leaving bootloader/SPL slots 0..7 intact */
#define P4_PMP_DYN_START          8
#define P4_PMP_DYN_COUNT          8

#define P4VM_MAX_SHARE_TOKENS     16U
#define P4VM_DEFAULT_TIMEOUT_MS   50U

enum p4vm_cpu_adm_state {
	P4VM_CPU_IDLE      = 0,
	P4VM_CPU_ADMITTED  = 1,
	P4VM_CPU_WITHDRAWN = 2,
};

struct p4vm_phys_frame {
	struct page *page;      /* compound order-4 (64 KiB) PSRAM page */
	u16 phys_page;          /* (page_to_phys(page) - 0x48000000) >> 16 */
	refcount_t refs;
};

struct p4vm_slot_entry {
	struct p4vm_phys_frame *frame;
	u8 perms;               /* P4VM_PERM_* */
};

struct esp32p4_vm_ctx {
	raw_spinlock_t lock;
	u32 mm_id;
	u32 resident_bitmap;
	struct p4vm_slot_entry slots[P4VM_DYN_SLOTS];
	u32 map_gen;
	u32 perm_gen;
};

struct p4vm_cpu_state {
	enum p4vm_cpu_adm_state state;
	struct mm_struct *admitted_mm;
	struct esp32p4_vm_ctx *admitted_ctx;
	u32 admitted_map_gen;
	u32 admitted_perm_gen;
	u32 pmp_cursor;
	u32 pmp_base[P4_PMP_DYN_COUNT];
	u32 pmp_size[P4_PMP_DYN_COUNT];
	u8  pmp_valid[P4_PMP_DYN_COUNT];
	atomic_t uaccess_depth;
	atomic_t withdraw_req_seq;
	atomic_t withdraw_ack_seq;
	atomic_t perm_inv_req_seq;
	atomic_t perm_inv_ack_seq;
	atomic_t debug_hold_active;
};

struct p4vm_share_token {
	u32 token;
	struct p4vm_phys_frame *frame;
};

static DEFINE_MUTEX(p4vm_txn_mutex);
static DEFINE_MUTEX(p4vm_share_lock);
static DEFINE_RAW_SPINLOCK(p4vm_hw_lock);

static struct p4vm_cpu_state p4vm_cpus[2];
static u32 p4vm_installed_bitmap;
static u16 p4vm_installed_phys[P4VM_DYN_SLOTS];
static struct p4vm_share_token p4vm_shares[P4VM_MAX_SHARE_TOKENS];
static atomic_t p4vm_next_mm_id = ATOMIC_INIT(1);

#ifndef CONFIG_ESP32P4_SHARED_MMU_DYNAMIC
static struct p4vm_phys_frame *p4vm_b1_static_frames[P4VM_DYN_SLOTS];
static struct esp32p4_vm_ctx *p4vm_b1_slot_owner[P4VM_DYN_SLOTS];
static u32 p4vm_b1_slot_share_id[P4VM_DYN_SLOTS];
static u32 p4vm_b1_slot_sharers[P4VM_DYN_SLOTS];
#endif

/* Debug / adversarial test knobs */
static u32 p4vm_debug_flags;
static u32 p4vm_withdraw_timeout_ms = P4VM_DEFAULT_TIMEOUT_MS;

/* Atomic kernel telemetry counters */
static atomic_t st_switch_mm_calls;
static atomic_t st_same_mm_fastpath;
static atomic_t st_unchanged_map_fastpath;
static atomic_t st_pmp_loads;
static atomic_t st_pmp_refills;
static atomic_t st_mmu_writes;
static atomic_t st_mapping_txns;
static atomic_t st_rendezvous_count;
static atomic_t st_cow_breaks;
static atomic_t st_sigsegv_faults;
static atomic_t st_uaccess_calls;
static atomic_t st_uaccess_faults;
static atomic_t st_cache_maint_attempts;
static atomic_t st_cache_maint_ok;
static atomic_t st_cache_maint_errors;
static atomic_t st_compat_admits;
static atomic_t st_conflict_withdraws;
static atomic_t st_withdraw_timeouts;
static atomic_t st_readmit_faults;
static atomic_t st_uaccess_cow_breaks;
static atomic_t st_pages_allocated;
static atomic_t st_pages_freed;
static atomic_t st_concurrent_compat_pairs;

/* ---- Compound order-4 frame lifetime helpers ---- */

static struct p4vm_phys_frame *p4vm_frame_alloc(void)
{
	struct p4vm_phys_frame *f;
	struct page *pg;

	f = kzalloc(sizeof(*f), GFP_KERNEL);
	if (!f)
		return NULL;
	pg = alloc_pages(GFP_KERNEL | __GFP_ZERO | __GFP_COMP, 4);
	if (!pg) {
		kfree(f);
		return NULL;
	}
	f->page = pg;
	f->phys_page = (u16)((page_to_phys(pg) - ESP32P4_RAM_START) >> P4VM_PAGE_SHIFT);
	refcount_set(&f->refs, 1);
	atomic_inc(&st_pages_allocated);
	return f;
}

static inline void p4vm_frame_get(struct p4vm_phys_frame *f)
{
	if (f)
		refcount_inc(&f->refs);
}

static inline void p4vm_frame_put(struct p4vm_phys_frame *f)
{
	if (f && refcount_dec_and_test(&f->refs)) {
		__free_pages(f->page, 4);
		atomic_inc(&st_pages_freed);
		kfree(f);
	}
}

static void p4vm_share_release_if_orphan(struct p4vm_phys_frame *f)
{
	u32 i;
	struct p4vm_phys_frame *drop = NULL;

	if (!f)
		return;
	mutex_lock(&p4vm_share_lock);
	for (i = 0; i < P4VM_MAX_SHARE_TOKENS; i++) {
		if (p4vm_shares[i].frame == f && refcount_read(&f->refs) == 2) {
			p4vm_shares[i].token = 0;
			p4vm_shares[i].frame = NULL;
			drop = f;
			break;
		}
	}
	mutex_unlock(&p4vm_share_lock);
	if (drop)
		p4vm_frame_put(drop);
}

/* ---- Cache maintenance wrapper with attempt/ok/error accounting ---- */

static int p4vm_cache_wb_inval_slot(u32 dyn_slot)
{
	u32 va = P4VM_VADDR_BASE + dyn_slot * P4VM_PAGE_SIZE;
	int ret;

	atomic_inc(&st_cache_maint_attempts);
	ret = esp32p4_vm_cache_wb_inval(va, P4VM_PAGE_SIZE);
	if (ret == 0)
		atomic_inc(&st_cache_maint_ok);
	else
		atomic_inc(&st_cache_maint_errors);
	return ret;
}

/* ---- Low-level PMP CSR helpers (slots 8..15 live in pmpcfg2/3, pmpaddr8..15) ---- */

static inline u32 pmp_napot_encode(u32 base, u32 size)
{
	return (base >> 2) | ((size >> 3) - 1U);
}

static void p4_write_pmpaddr(int idx, u32 val)
{
	switch (idx) {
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

static u32 p4_read_pmpcfg_word(int word)
{
	u32 v = 0;

	if (word == 2)
		asm volatile("csrr %0, pmpcfg2" : "=r"(v));
	else if (word == 3)
		asm volatile("csrr %0, pmpcfg3" : "=r"(v));
	return v;
}

static void p4_write_pmpcfg_word(int word, u32 val)
{
	if (word == 2)
		asm volatile("csrw pmpcfg2, %0" :: "r"(val));
	else if (word == 3)
		asm volatile("csrw pmpcfg3, %0" :: "r"(val));
}

static void p4_pmp_set(int idx, u32 addr, u8 cfg)
{
	int word = idx >> 2;
	int shift = (idx & 3) * 8;
	u32 cur = p4_read_pmpcfg_word(word);

	cur &= ~(0xFFU << shift);
	cur |= ((u32)cfg << shift);
	p4_write_pmpaddr(idx, addr);
	p4_write_pmpcfg_word(word, cur);
}

static void p4_pmp_clear_dyn(unsigned int cpu)
{
	int i;

	p4_write_pmpcfg_word(2, 0);
	p4_write_pmpcfg_word(3, 0);
	for (i = 0; i < P4_PMP_DYN_COUNT; i++)
		p4vm_cpus[cpu].pmp_valid[i] = 0;
	p4vm_cpus[cpu].pmp_cursor = 0;
	asm volatile("fence iorw, iorw" ::: "memory");
}

static u8 p4_perms_to_pmp(u8 perms)
{
	u8 cfg = PMP_A_NAPOT;

	if (perms & P4VM_PERM_R)
		cfg |= PMP_R;
	if ((perms & P4VM_PERM_W) && !(perms & P4VM_PERM_COW))
		cfg |= PMP_W;
	if (perms & P4VM_PERM_X)
		cfg |= PMP_X;
	return cfg;
}

/*
 * Program PMP slots 8..15 for ctx on the current CPU.
 * Uses ABSOLUTE virtual address alignment ((base & (next_size - 1)) == 0)
 * so NAPOT merging can never over-grant beyond the window boundary.
 * Caller must hold ctx->lock (or be in an exclusive snapshot) with preemption disabled.
 */
static void p4_pmp_load_ctx_locked(unsigned int cpu, struct esp32p4_vm_ctx *ctx)
{
	u32 s = 0, g = 0;

	p4_pmp_clear_dyn(cpu);
	if (!ctx)
		return;

	while (s < P4VM_DYN_SLOTS && g < P4_PMP_DYN_COUNT) {
		u8 p0;
		u32 run = 1;
		u32 base = P4VM_VADDR_BASE + s * P4VM_PAGE_SIZE;

		if (!(ctx->resident_bitmap & BIT(s))) {
			s++;
			continue;
		}
		p0 = p4_perms_to_pmp(ctx->slots[s].perms);
		while ((s + run * 2U) <= P4VM_DYN_SLOTS) {
			u32 next_size = (run * 2U) * P4VM_PAGE_SIZE;
			u32 k;
			bool ok = true;

			if ((base & (next_size - 1U)) != 0U)
				break;
			for (k = run; k < run * 2U; k++) {
				if (!(ctx->resident_bitmap & BIT(s + k)) ||
				    p4_perms_to_pmp(ctx->slots[s + k].perms) != p0) {
					ok = false;
					break;
				}
			}
			if (!ok)
				break;
			run *= 2U;
		}
		p4vm_cpus[cpu].pmp_base[g] = base;
		p4vm_cpus[cpu].pmp_size[g] = run * P4VM_PAGE_SIZE;
		p4vm_cpus[cpu].pmp_valid[g] = 1;
		p4_pmp_set(P4_PMP_DYN_START + g,
			   pmp_napot_encode(base, run * P4VM_PAGE_SIZE),
			   p0);
		g++;
		s += run;
	}
	atomic_inc(&st_pmp_loads);
	asm volatile("fence iorw, iorw" ::: "memory");
}

/* ---- Shared PSRAM MMU hardware operations (caller holds p4vm_hw_lock) ---- */

static inline void p4_hw_mmu_map_locked(u32 dyn_slot, u16 phys_page)
{
	u32 val = (phys_page & P4_MMU_PSRAM_PAGE_MASK) |
		  P4_MMU_PSRAM_ACCESS | P4_MMU_PSRAM_VALID;

	writel(P4VM_DYN_SLOT_BASE + dyn_slot, P4_MMU_ITEM_INDEX_REG);
	writel(val, P4_MMU_ITEM_CONTENT_REG);
	asm volatile("fence iorw, iorw" ::: "memory");
	p4vm_installed_bitmap |= BIT(dyn_slot);
	p4vm_installed_phys[dyn_slot] = phys_page;
	atomic_inc(&st_mmu_writes);
}

static inline void p4_hw_mmu_unmap_locked(u32 dyn_slot)
{
	writel(P4VM_DYN_SLOT_BASE + dyn_slot, P4_MMU_ITEM_INDEX_REG);
	writel(0, P4_MMU_ITEM_CONTENT_REG);
	asm volatile("fence iorw, iorw" ::: "memory");
	p4vm_installed_bitmap &= ~BIT(dyn_slot);
	p4vm_installed_phys[dyn_slot] = 0;
	atomic_inc(&st_mmu_writes);
}

/*
 * Translation compatibility between two contexts:
 * Compatible iff every overlapping resident slot maps to the exact same phys_page.
 * Per-hart PMP permissions (R/W/X) remain completely independent.
 */
static bool p4_ctxs_compatible_locked(const struct esp32p4_vm_ctx *a,
				      const struct esp32p4_vm_ctx *b)
{
	u32 overlap;

	if (!a || !b || a == b)
		return true;
	if (p4vm_debug_flags & P4VM_DBG_IGNORE_COMPAT)
		return true;
	overlap = a->resident_bitmap & b->resident_bitmap;
	while (overlap) {
		u32 s = __ffs(overlap);

		overlap &= ~BIT(s);
		if (!a->slots[s].frame || !b->slots[s].frame)
			return false;
		if (a->slots[s].frame->phys_page != b->slots[s].frame->phys_page)
			return false;
	}
	return true;
}

static bool p4_ctx_installed_matches_locked(const struct esp32p4_vm_ctx *ctx)
{
	u32 bm;

	if (!ctx)
		return true;
	bm = ctx->resident_bitmap;
	if ((bm & p4vm_installed_bitmap) != bm)
		return false;
	while (bm) {
		u32 s = __ffs(bm);

		bm &= ~BIT(s);
		if (!ctx->slots[s].frame ||
		    p4vm_installed_phys[s] != ctx->slots[s].frame->phys_page)
			return false;
	}
	return true;
}

/* ---- Quiescence & IPI callbacks ---- */

static void p4vm_try_complete_quiesce(unsigned int cpu)
{
	int req = atomic_read(&p4vm_cpus[cpu].withdraw_req_seq);
	int ack = atomic_read(&p4vm_cpus[cpu].withdraw_ack_seq);

	if (req > ack &&
	    atomic_read(&p4vm_cpus[cpu].uaccess_depth) == 0 &&
	    atomic_read(&p4vm_cpus[cpu].debug_hold_active) == 0) {
		smp_wmb();
		atomic_set(&p4vm_cpus[cpu].withdraw_ack_seq, req);
	}
}

static void p4_ipi_withdraw_cb(void *info)
{
	unsigned int cpu = smp_processor_id();
	unsigned long flags;

	raw_spin_lock_irqsave(&p4vm_hw_lock, flags);
	p4_pmp_clear_dyn(cpu);
	p4vm_cpus[cpu].state = P4VM_CPU_WITHDRAWN;
	p4vm_cpus[cpu].admitted_mm = NULL;
	p4vm_cpus[cpu].admitted_ctx = NULL;
	asm volatile("fence.i" ::: "memory");
	raw_spin_unlock_irqrestore(&p4vm_hw_lock, flags);

	p4vm_try_complete_quiesce(cpu);
}

struct p4_perm_inv_arg {
	struct mm_struct *mm;
	int seq;
};

static void p4_ipi_perm_inv_cb(void *info)
{
	struct p4_perm_inv_arg *arg = info;
	unsigned int cpu = smp_processor_id();
	unsigned long flags;

	if (p4vm_debug_flags & P4VM_DBG_RETAIN_STALE_PMP) {
		atomic_set(&p4vm_cpus[cpu].perm_inv_ack_seq, arg->seq);
		return;
	}

	raw_spin_lock_irqsave(&p4vm_hw_lock, flags);
	if (p4vm_cpus[cpu].state == P4VM_CPU_ADMITTED &&
	    p4vm_cpus[cpu].admitted_mm == arg->mm &&
	    p4vm_cpus[cpu].admitted_ctx) {
		struct esp32p4_vm_ctx *ctx = p4vm_cpus[cpu].admitted_ctx;

		/* Clear PMP & mark withdrawn if uaccess not active, or reload safely */
		p4_pmp_clear_dyn(cpu);
		p4vm_cpus[cpu].state = P4VM_CPU_WITHDRAWN;
		p4vm_cpus[cpu].admitted_mm = NULL;
		p4vm_cpus[cpu].admitted_ctx = NULL;
		(void)ctx;
	}
	asm volatile("fence.i" ::: "memory");
	raw_spin_unlock_irqrestore(&p4vm_hw_lock, flags);

	if (atomic_read(&p4vm_cpus[cpu].uaccess_depth) == 0 &&
	    atomic_read(&p4vm_cpus[cpu].debug_hold_active) == 0) {
		smp_wmb();
		atomic_set(&p4vm_cpus[cpu].perm_inv_ack_seq, arg->seq);
	}
}

/*
 * Request peer hart withdrawal and wait for true quiescence (PMP cleared AND uaccess_depth == 0).
 * Caller MUST hold p4vm_txn_mutex and MUST NOT hold spinlocks or have IRQs disabled.
 * Returns 0 on verified quiescence, or -ETIMEDOUT (fail closed!) on timeout.
 */
static int p4vm_withdraw_peer_locked(unsigned int peer)
{
	int seq;
	unsigned long waited_us = 0;
	unsigned long limit_us = p4vm_withdraw_timeout_ms * 1000UL;

	if (!cpu_online(peer))
		return 0;

	atomic_inc(&st_conflict_withdraws);
	atomic_inc(&st_rendezvous_count);

	seq = atomic_inc_return(&p4vm_cpus[peer].withdraw_req_seq);
	smp_wmb();

	if (p4vm_debug_flags & P4VM_DBG_SKIP_WITHDRAW_ACK)
		return 0;

	/* Async IPI so we control timeout and never deadlock if peer is in uaccess/hold */
	smp_call_function_single(peer, p4_ipi_withdraw_cb, NULL, 0);

	while (atomic_read(&p4vm_cpus[peer].withdraw_ack_seq) < seq) {
		if (waited_us >= limit_us) {
			atomic_inc(&st_withdraw_timeouts);
			return -ETIMEDOUT;
		}
		udelay(20);
		waited_us += 20;
	}
	smp_rmb();
	return 0;
}

/*
 * Synchronous permission invalidation on peer hart (distinct from scheduling admission).
 * Caller holds p4vm_txn_mutex, IRQs enabled. Fails closed with -ETIMEDOUT on timeout.
 */
static int p4vm_perm_invalidate_peer_locked(unsigned int peer, struct mm_struct *mm)
{
	struct p4_perm_inv_arg arg;
	unsigned long waited_us = 0;
	unsigned long limit_us = p4vm_withdraw_timeout_ms * 1000UL;

	if (!cpu_online(peer))
		return 0;

	atomic_inc(&st_rendezvous_count);
	arg.mm = mm;
	arg.seq = atomic_inc_return(&p4vm_cpus[peer].perm_inv_req_seq);
	smp_wmb();

	smp_call_function_single(peer, p4_ipi_perm_inv_cb, &arg, 0);

	while (atomic_read(&p4vm_cpus[peer].perm_inv_ack_seq) < arg.seq) {
		if (waited_us >= limit_us) {
			atomic_inc(&st_withdraw_timeouts);
			return -ETIMEDOUT;
		}
		udelay(20);
		waited_us += 20;
	}
	smp_rmb();
	return 0;
}

/*
 * Coherent slow-path admission of mm on the current CPU.
 * Acquires p4vm_txn_mutex, checks compatibility with peer, withdraws peer if needed
 * (failing closed on timeout), writes back & updates HW MMU slots, loads PMP, and
 * publishes P4VM_CPU_ADMITTED.
 */
static int p4vm_admit_mm_txn(struct mm_struct *mm)
{
	struct esp32p4_vm_ctx *ctx;
	unsigned int cpu, peer __maybe_unused;
	unsigned long flags;
	bool need_withdraw __maybe_unused = false;
	int ret __maybe_unused = 0;
	int retries __maybe_unused = 8;

	if (!mm)
		return -EINVAL;
	ctx = READ_ONCE(mm->context.p4_vm);
	if (!ctx)
		return 0;

	mutex_lock(&p4vm_txn_mutex);
retry_txn:
	need_withdraw = false;

#ifdef CONFIG_ESP32P4_SHARED_MMU_DYNAMIC
	/* Step 1: Check whether peer holds an incompatible or conflicting admission */
	cpu = get_cpu();
	peer = cpu ^ 1U;
	raw_spin_lock_irqsave(&ctx->lock, flags);
	raw_spin_lock(&p4vm_hw_lock);

	if (p4vm_cpus[peer].state == P4VM_CPU_ADMITTED &&
	    p4vm_cpus[peer].admitted_ctx &&
	    p4vm_cpus[peer].admitted_ctx != ctx) {
		struct esp32p4_vm_ctx *pctx = p4vm_cpus[peer].admitted_ctx;

		/* Lock ordering: we don't nest two ctx->locks; inspect peer's installed conflict */
		if (!p4_ctxs_compatible_locked(ctx, pctx)) {
			need_withdraw = true;
		} else {
			/* Also check if any slot we need to write conflicts with currently installed HW */
			u32 bm = ctx->resident_bitmap & p4vm_installed_bitmap;

			while (bm) {
				u32 s = __ffs(bm);

				bm &= ~BIT(s);
				if (ctx->slots[s].frame &&
				    p4vm_installed_phys[s] != ctx->slots[s].frame->phys_page) {
					need_withdraw = true;
					break;
				}
			}
		}
	}
	raw_spin_unlock(&p4vm_hw_lock);
	raw_spin_unlock_irqrestore(&ctx->lock, flags);
	put_cpu();

	/* Step 2: Withdraw peer if needed (IRQs enabled, fail closed on timeout!) */
	if (need_withdraw) {
		ret = p4vm_withdraw_peer_locked(peer);
		if (ret) {
			/* Fail closed: clear local PMP, mark withdrawn, touch zero MMU slots */
			cpu = get_cpu();
			raw_spin_lock_irqsave(&p4vm_hw_lock, flags);
			p4_pmp_clear_dyn(cpu);
			p4vm_cpus[cpu].state = P4VM_CPU_WITHDRAWN;
			p4vm_cpus[cpu].admitted_mm = NULL;
			p4vm_cpus[cpu].admitted_ctx = NULL;
			raw_spin_unlock_irqrestore(&p4vm_hw_lock, flags);
			put_cpu();
			mutex_unlock(&p4vm_txn_mutex);
			return ret;
		}
	} else {
		atomic_inc(&st_compat_admits);
	}

	/* Step 3: Pin CPU, revalidate, perform cache WB/INV + HW MMU update + PMP load */
	cpu = get_cpu();
	peer = cpu ^ 1U;
	raw_spin_lock_irqsave(&ctx->lock, flags);
	raw_spin_lock(&p4vm_hw_lock);

	/* Revalidate peer didn't race into an incompatible admission while we dropped locks */
	if (p4vm_cpus[peer].state == P4VM_CPU_ADMITTED &&
	    p4vm_cpus[peer].admitted_ctx &&
	    !(p4vm_debug_flags & P4VM_DBG_SKIP_WITHDRAW_ACK) &&
	    !p4_ctxs_compatible_locked(ctx, p4vm_cpus[peer].admitted_ctx)) {
		p4_pmp_clear_dyn(cpu);
		p4vm_cpus[cpu].state = P4VM_CPU_WITHDRAWN;
		p4vm_cpus[cpu].admitted_mm = NULL;
		p4vm_cpus[cpu].admitted_ctx = NULL;
		raw_spin_unlock(&p4vm_hw_lock);
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		put_cpu();
		if (retries-- > 0)
			goto retry_txn;
		mutex_unlock(&p4vm_txn_mutex);
		return -EAGAIN;
	}

	if (p4_ctx_installed_matches_locked(ctx)) {
		atomic_inc(&st_unchanged_map_fastpath);
	} else {
		u32 bm = ctx->resident_bitmap;

		/* Revoke local PMP before mutating shared MMU */
		p4_pmp_clear_dyn(cpu);
		atomic_inc(&st_mapping_txns);
		while (bm) {
			u32 s = __ffs(bm);

			bm &= ~BIT(s);
			if (!ctx->slots[s].frame)
				continue;
			if (!(p4vm_installed_bitmap & BIT(s)) ||
			    p4vm_installed_phys[s] != ctx->slots[s].frame->phys_page) {
				if (p4vm_installed_bitmap & BIT(s))
					p4vm_cache_wb_inval_slot(s);
				p4_hw_mmu_map_locked(s, ctx->slots[s].frame->phys_page);
			}
		}
		asm volatile("fence.i" ::: "memory");
	}

	p4_pmp_load_ctx_locked(cpu, ctx);
	p4vm_cpus[cpu].state = P4VM_CPU_ADMITTED;
	p4vm_cpus[cpu].admitted_mm = mm;
	p4vm_cpus[cpu].admitted_ctx = ctx;
	p4vm_cpus[cpu].admitted_map_gen = ctx->map_gen;
	p4vm_cpus[cpu].admitted_perm_gen = ctx->perm_gen;

	if (p4vm_cpus[peer].state == P4VM_CPU_ADMITTED &&
	    p4vm_cpus[peer].admitted_ctx &&
	    p4vm_cpus[peer].admitted_ctx != ctx)
		atomic_inc(&st_concurrent_compat_pairs);

	raw_spin_unlock(&p4vm_hw_lock);
	raw_spin_unlock_irqrestore(&ctx->lock, flags);
	put_cpu();
#else
	/* B1 static mode: 0 runtime MMU writes, just load PMP under lock */
	cpu = get_cpu();
	raw_spin_lock_irqsave(&ctx->lock, flags);
	raw_spin_lock(&p4vm_hw_lock);
	p4_pmp_load_ctx_locked(cpu, ctx);
	p4vm_cpus[cpu].state = P4VM_CPU_ADMITTED;
	p4vm_cpus[cpu].admitted_mm = mm;
	p4vm_cpus[cpu].admitted_ctx = ctx;
	p4vm_cpus[cpu].admitted_map_gen = ctx->map_gen;
	p4vm_cpus[cpu].admitted_perm_gen = ctx->perm_gen;
	raw_spin_unlock(&p4vm_hw_lock);
	raw_spin_unlock_irqrestore(&ctx->lock, flags);
	put_cpu();
#endif

	mutex_unlock(&p4vm_txn_mutex);
	return 0;
}

/* ---- Synchronized COW break (used by both trap handler and real Linux uaccess) ---- */

static int p4vm_break_cow_slot(struct mm_struct *mm, u32 slot)
{
	struct esp32p4_vm_ctx *ctx;
	struct p4vm_phys_frame *old_frame = NULL, *new_frame = NULL;
	unsigned long flags;
	u8 perms;
	bool need_copy = false;
	int ret = 0;

	if (!mm || slot >= P4VM_DYN_SLOTS)
		return -EINVAL;
	ctx = READ_ONCE(mm->context.p4_vm);
	if (!ctx)
		return -EINVAL;

	/* Step 1: Snapshot old_frame with a stable reference before sleeping/allocating */
	raw_spin_lock_irqsave(&ctx->lock, flags);
	if (!(ctx->resident_bitmap & BIT(slot)) || !ctx->slots[slot].frame) {
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		return -EFAULT;
	}
	perms = ctx->slots[slot].perms;
	if (!(perms & P4VM_PERM_COW)) {
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		return 0; /* Already broken by a racing thread! */
	}
	old_frame = ctx->slots[slot].frame;
	p4vm_frame_get(old_frame);
	raw_spin_unlock_irqrestore(&ctx->lock, flags);

#ifndef CONFIG_ESP32P4_SHARED_MMU_DYNAMIC
	/*
	 * B1 static-mapping semantics:
	 * Cannot remap to a private copy when another mm shares this static slot.
	 * Exclusive owner may promote W in place; shared B1 slot returns -EOPNOTSUPP.
	 */
	mutex_lock(&p4vm_txn_mutex);
	raw_spin_lock_irqsave(&ctx->lock, flags);
	if (!(ctx->resident_bitmap & BIT(slot)) || ctx->slots[slot].frame != old_frame) {
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		mutex_unlock(&p4vm_txn_mutex);
		p4vm_share_release_if_orphan(old_frame);
		p4vm_frame_put(old_frame);
		return 0;
	}
	if (p4vm_b1_slot_sharers[slot] > 1U) {
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		mutex_unlock(&p4vm_txn_mutex);
		p4vm_share_release_if_orphan(old_frame);
		p4vm_frame_put(old_frame);
		return -EOPNOTSUPP;
	}
	atomic_inc(&st_cow_breaks);
	ctx->slots[slot].perms = (ctx->slots[slot].perms & ~P4VM_PERM_COW) | P4VM_PERM_W;
	ctx->perm_gen++;
	raw_spin_unlock_irqrestore(&ctx->lock, flags);
	mutex_unlock(&p4vm_txn_mutex);
	p4vm_frame_put(old_frame);
	return p4vm_admit_mm_txn(mm);
#else
	/* Step 2: Prepare private 64 KiB copy OUTSIDE locks if frame is shared */
	if (refcount_read(&old_frame->refs) > 2) {
		need_copy = true;
		new_frame = p4vm_frame_alloc();
		if (!new_frame) {
			p4vm_share_release_if_orphan(old_frame);
		p4vm_frame_put(old_frame);
			return -ENOMEM;
		}
		memcpy(page_address(new_frame->page),
		       page_address(old_frame->page), P4VM_PAGE_SIZE);
		esp32p4_vm_cache_wb((u32)page_to_phys(new_frame->page), P4VM_PAGE_SIZE);
	}

	/* Step 3: Acquire txn mutex + ctx->lock and RECHECK against racing threads */
	mutex_lock(&p4vm_txn_mutex);
	raw_spin_lock_irqsave(&ctx->lock, flags);
	if (!(ctx->resident_bitmap & BIT(slot)) ||
	    ctx->slots[slot].frame != old_frame ||
	    !(ctx->slots[slot].perms & P4VM_PERM_COW)) {
		/* Another thread already broke COW or unmapped this slot */
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		mutex_unlock(&p4vm_txn_mutex);
		p4vm_frame_put(new_frame);
		p4vm_share_release_if_orphan(old_frame);
		p4vm_frame_put(old_frame);
		return p4vm_admit_mm_txn(mm);
	}

	/* Re-check exclusivity under lock (our temp ref + slot ref = 2) */
	if (refcount_read(&old_frame->refs) <= 2) {
		ctx->slots[slot].perms = (ctx->slots[slot].perms & ~P4VM_PERM_COW) | P4VM_PERM_W;
		ctx->perm_gen++;
		atomic_inc(&st_cow_breaks);
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		mutex_unlock(&p4vm_txn_mutex);
		p4vm_frame_put(new_frame);
		p4vm_share_release_if_orphan(old_frame);
		p4vm_frame_put(old_frame);
		return p4vm_admit_mm_txn(mm);
	}

	if (!new_frame) {
		/* Became shared while unlocked: drop and allocate */
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		mutex_unlock(&p4vm_txn_mutex);
		new_frame = p4vm_frame_alloc();
		if (!new_frame) {
			p4vm_share_release_if_orphan(old_frame);
		p4vm_frame_put(old_frame);
			return -ENOMEM;
		}
		memcpy(page_address(new_frame->page),
		       page_address(old_frame->page), P4VM_PAGE_SIZE);
		esp32p4_vm_cache_wb((u32)page_to_phys(new_frame->page), P4VM_PAGE_SIZE);
		mutex_lock(&p4vm_txn_mutex);
		raw_spin_lock_irqsave(&ctx->lock, flags);
		if (!(ctx->resident_bitmap & BIT(slot)) ||
		    ctx->slots[slot].frame != old_frame ||
		    !(ctx->slots[slot].perms & P4VM_PERM_COW)) {
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
			mutex_unlock(&p4vm_txn_mutex);
			p4vm_frame_put(new_frame);
			p4vm_share_release_if_orphan(old_frame);
		p4vm_frame_put(old_frame);
			return p4vm_admit_mm_txn(mm);
		}
	}

	/* Commit replacement frame into logical descriptor */
	ctx->slots[slot].frame = new_frame;
	ctx->slots[slot].perms = (ctx->slots[slot].perms & ~P4VM_PERM_COW) | P4VM_PERM_W;
	ctx->map_gen++;
	ctx->perm_gen++;
	atomic_inc(&st_cow_breaks);
	raw_spin_unlock_irqrestore(&ctx->lock, flags);
	mutex_unlock(&p4vm_txn_mutex);

	/* Install new mapping coherently (withdraws incompatible peer + cache WB/INV) */
	ret = p4vm_admit_mm_txn(mm);

	/* Outgoing frame stays alive until hardware transition & cache ops finish */
	p4vm_frame_put(old_frame); /* drop our temp ref */
	p4vm_share_release_if_orphan(old_frame);
	p4vm_frame_put(old_frame); /* drop slot's ref */
	return ret;
#endif
}

/* ---- Context lifecycle & switch_mm / exit-to-user hooks ---- */

static struct esp32p4_vm_ctx *p4vm_get_or_alloc_ctx(struct mm_struct *mm)
{
	struct esp32p4_vm_ctx *ctx;

	if (!mm)
		return NULL;
	ctx = READ_ONCE(mm->context.p4_vm);
	if (ctx)
		return ctx;
	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return NULL;
	raw_spin_lock_init(&ctx->lock);
	ctx->mm_id = (u32)atomic_inc_return(&p4vm_next_mm_id);
	ctx->map_gen = 1;
	ctx->perm_gen = 1;
	if (cmpxchg(&mm->context.p4_vm, NULL, ctx) != NULL) {
		kfree(ctx);
		return READ_ONCE(mm->context.p4_vm);
	}
	return ctx;
}

void esp32p4_vm_destroy_context(struct mm_struct *mm)
{
	struct esp32p4_vm_ctx *ctx;
	struct p4vm_phys_frame *to_free[P4VM_DYN_SLOTS];
	unsigned long flags;
	u32 s, n_free = 0;

	if (!mm)
		return;
	ctx = xchg(&mm->context.p4_vm, NULL);
	if (!ctx)
		return;

	/* Ensure no CPU still references ctx in its admission state */
	mutex_lock(&p4vm_txn_mutex);
	raw_spin_lock_irqsave(&p4vm_hw_lock, flags);
	for (s = 0; s < 2; s++) {
		if (p4vm_cpus[s].admitted_ctx == ctx) {
			p4vm_cpus[s].state = P4VM_CPU_WITHDRAWN;
			p4vm_cpus[s].admitted_mm = NULL;
			p4vm_cpus[s].admitted_ctx = NULL;
		}
	}
	raw_spin_unlock_irqrestore(&p4vm_hw_lock, flags);

	raw_spin_lock_irqsave(&ctx->lock, flags);
	for (s = 0; s < P4VM_DYN_SLOTS; s++) {
		if (ctx->resident_bitmap & BIT(s)) {
#ifndef CONFIG_ESP32P4_SHARED_MMU_DYNAMIC
			if (p4vm_b1_slot_owner[s] == ctx)
				p4vm_b1_slot_owner[s] = NULL;
			if (p4vm_b1_slot_sharers[s] > 0) {
				p4vm_b1_slot_sharers[s]--;
				if (p4vm_b1_slot_sharers[s] == 0)
					p4vm_b1_slot_share_id[s] = 0;
			}
#endif
			if (ctx->slots[s].frame)
				to_free[n_free++] = ctx->slots[s].frame;
			ctx->slots[s].frame = NULL;
		}
	}
	ctx->resident_bitmap = 0;
	raw_spin_unlock_irqrestore(&ctx->lock, flags);
	mutex_unlock(&p4vm_txn_mutex);

	for (s = 0; s < n_free; s++) {
		p4vm_share_release_if_orphan(to_free[s]);
		p4vm_frame_put(to_free[s]);
	}
	kfree(ctx);
}

/*
 * Called from switch_mm() with IRQs disabled and runqueue lock held.
 * NEVER waits synchronously for peer IPI.
 * - Compatible & installed -> fast-path admit + load PMP.
 * - Conflicting -> clear dynamic PMP, mark WITHDRAWN; first dynamic access traps with IRQs on.
 */
void esp32p4_vm_switch_mm(struct mm_struct *prev, struct mm_struct *next,
			  unsigned int cpu)
{
	struct esp32p4_vm_ctx *ctx;
	unsigned int peer = cpu ^ 1U;
	unsigned long flags;

	if (cpu >= 2)
		return;
	atomic_inc(&st_switch_mm_calls);

	if (!next || next == &init_mm) {
		raw_spin_lock_irqsave(&p4vm_hw_lock, flags);
		p4_pmp_clear_dyn(cpu);
		p4vm_cpus[cpu].state = P4VM_CPU_IDLE;
		p4vm_cpus[cpu].admitted_mm = NULL;
		p4vm_cpus[cpu].admitted_ctx = NULL;
		raw_spin_unlock_irqrestore(&p4vm_hw_lock, flags);
		return;
	}

	ctx = READ_ONCE(next->context.p4_vm);
	if (!ctx) {
		raw_spin_lock_irqsave(&p4vm_hw_lock, flags);
		p4_pmp_clear_dyn(cpu);
		p4vm_cpus[cpu].state = P4VM_CPU_IDLE;
		p4vm_cpus[cpu].admitted_mm = next;
		p4vm_cpus[cpu].admitted_ctx = NULL;
		raw_spin_unlock_irqrestore(&p4vm_hw_lock, flags);
		return;
	}

	raw_spin_lock_irqsave(&ctx->lock, flags);
	raw_spin_lock(&p4vm_hw_lock);

	if (p4vm_cpus[cpu].state == P4VM_CPU_ADMITTED &&
	    p4vm_cpus[cpu].admitted_mm == next &&
	    p4vm_cpus[cpu].admitted_ctx == ctx &&
	    p4vm_cpus[cpu].admitted_map_gen == ctx->map_gen &&
	    p4vm_cpus[cpu].admitted_perm_gen == ctx->perm_gen) {
		atomic_inc(&st_same_mm_fastpath);
		raw_spin_unlock(&p4vm_hw_lock);
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		return;
	}

#ifdef CONFIG_ESP32P4_SHARED_MMU_DYNAMIC
	/* Only admit inline in switch_mm if compatible with peer AND all slots already installed */
	if (p4_ctx_installed_matches_locked(ctx) &&
	    (p4vm_cpus[peer].state != P4VM_CPU_ADMITTED ||
	     p4_ctxs_compatible_locked(ctx, p4vm_cpus[peer].admitted_ctx))) {
		p4_pmp_load_ctx_locked(cpu, ctx);
		p4vm_cpus[cpu].state = P4VM_CPU_ADMITTED;
		p4vm_cpus[cpu].admitted_mm = next;
		p4vm_cpus[cpu].admitted_ctx = ctx;
		p4vm_cpus[cpu].admitted_map_gen = ctx->map_gen;
		p4vm_cpus[cpu].admitted_perm_gen = ctx->perm_gen;
		atomic_inc(&st_unchanged_map_fastpath);
		if (p4vm_cpus[peer].state == P4VM_CPU_ADMITTED &&
		    p4vm_cpus[peer].admitted_ctx &&
		    p4vm_cpus[peer].admitted_ctx != ctx)
			atomic_inc(&st_concurrent_compat_pairs);
	} else {
		/* Defer conflicting/uninstalled admission safely: clear PMP, mark WITHDRAWN */
		p4_pmp_clear_dyn(cpu);
		p4vm_cpus[cpu].state = P4VM_CPU_WITHDRAWN;
		p4vm_cpus[cpu].admitted_mm = NULL;
		p4vm_cpus[cpu].admitted_ctx = NULL;
	}
#else
	p4_pmp_load_ctx_locked(cpu, ctx);
	p4vm_cpus[cpu].state = P4VM_CPU_ADMITTED;
	p4vm_cpus[cpu].admitted_mm = next;
	p4vm_cpus[cpu].admitted_ctx = ctx;
	p4vm_cpus[cpu].admitted_map_gen = ctx->map_gen;
	p4vm_cpus[cpu].admitted_perm_gen = ctx->perm_gen;
#endif

	raw_spin_unlock(&p4vm_hw_lock);
	raw_spin_unlock_irqrestore(&ctx->lock, flags);
}

/*
 * Return-to-userspace gate called with IRQs disabled in arch_exit_to_user_mode_prepare().
 * Guarantees a withdrawn or stale task NEVER re-enters U-mode with active dynamic PMP grants.
 */
void esp32p4_vm_user_return_check(void)
{
	unsigned int cpu = smp_processor_id();
	struct mm_struct *mm = current->mm;
	struct esp32p4_vm_ctx *ctx;

	if (cpu >= 2 || !mm)
		return;
	ctx = READ_ONCE(mm->context.p4_vm);
	if (!ctx)
		return;

	if (p4vm_cpus[cpu].state != P4VM_CPU_ADMITTED ||
	    p4vm_cpus[cpu].admitted_mm != mm ||
	    p4vm_cpus[cpu].admitted_ctx != ctx ||
	    p4vm_cpus[cpu].admitted_map_gen != READ_ONCE(ctx->map_gen) ||
	    p4vm_cpus[cpu].admitted_perm_gen != READ_ONCE(ctx->perm_gen)) {
		p4_pmp_clear_dyn(cpu);
		p4vm_cpus[cpu].state = P4VM_CPU_WITHDRAWN;
	}
}

/* ---- Trap handler: readmission, COW break, and verified PMP capacity refill ---- */

bool esp32p4_vm_handle_fault(struct pt_regs *regs)
{
	unsigned long addr = regs->badaddr;
	unsigned long cause = regs->cause & 0xFFFUL;
	struct mm_struct *mm = current->mm;
	struct esp32p4_vm_ctx *ctx;
	unsigned int cpu;
	unsigned long flags;
	u32 slot, base;
	u8 perms;
	bool need_readmit = false;
	bool is_cow = false;

	/* Explicitly deny uncached alias bypass */
	if (addr >= P4VM_UNCACHED_BASE && addr < P4VM_UNCACHED_END)
		goto deny;
	if (addr < P4VM_VADDR_BASE || addr >= P4VM_VADDR_END)
		return false;
	if (!mm)
		goto deny;
	ctx = READ_ONCE(mm->context.p4_vm);
	if (!ctx)
		goto deny;

	slot = (addr - P4VM_VADDR_BASE) >> P4VM_PAGE_SHIFT;

	/* Step 1: Check logical validity, COW, and admission state under locks */
	cpu = get_cpu();
	raw_spin_lock_irqsave(&ctx->lock, flags);
	raw_spin_lock(&p4vm_hw_lock);

	if (!(ctx->resident_bitmap & BIT(slot)) || !ctx->slots[slot].frame) {
		raw_spin_unlock(&p4vm_hw_lock);
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		put_cpu();
		goto deny;
	}
	perms = ctx->slots[slot].perms;

	if (cause == 7UL && (perms & P4VM_PERM_COW)) {
		is_cow = true;
	} else {
		if (cause == 5UL && !(perms & P4VM_PERM_R)) {
			raw_spin_unlock(&p4vm_hw_lock);
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
			put_cpu();
			goto deny;
		}
		if (cause == 7UL && (!(perms & P4VM_PERM_W) || (perms & P4VM_PERM_COW))) {
			raw_spin_unlock(&p4vm_hw_lock);
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
			put_cpu();
			goto deny;
		}
		if (cause == 1UL && !(perms & P4VM_PERM_X)) {
			raw_spin_unlock(&p4vm_hw_lock);
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
			put_cpu();
			goto deny;
		}
	}

	/* Verify admission, generation, AND installed HW translation before any PMP refill */
	if (p4vm_cpus[cpu].state != P4VM_CPU_ADMITTED ||
	    p4vm_cpus[cpu].admitted_mm != mm ||
	    p4vm_cpus[cpu].admitted_ctx != ctx ||
	    p4vm_cpus[cpu].admitted_map_gen != ctx->map_gen ||
	    p4vm_cpus[cpu].admitted_perm_gen != ctx->perm_gen ||
	    !(p4vm_installed_bitmap & BIT(slot)) ||
	    p4vm_installed_phys[slot] != ctx->slots[slot].frame->phys_page) {
		need_readmit = true;
	}

	if (!is_cow && !need_readmit) {
		/* Verified PMP capacity refill via round-robin victim slot */
		u32 v = p4vm_cpus[cpu].pmp_cursor % P4_PMP_DYN_COUNT;

		base = P4VM_VADDR_BASE + slot * P4VM_PAGE_SIZE;
		p4vm_cpus[cpu].pmp_cursor = (v + 1U) % P4_PMP_DYN_COUNT;
		p4vm_cpus[cpu].pmp_base[v] = base;
		p4vm_cpus[cpu].pmp_size[v] = P4VM_PAGE_SIZE;
		p4vm_cpus[cpu].pmp_valid[v] = 1;
		p4_pmp_set(P4_PMP_DYN_START + v,
			   pmp_napot_encode(base, P4VM_PAGE_SIZE),
			   p4_perms_to_pmp(perms));
		asm volatile("fence iorw, iorw" ::: "memory");
		atomic_inc(&st_pmp_refills);
		raw_spin_unlock(&p4vm_hw_lock);
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		put_cpu();
		return true;
	}

	raw_spin_unlock(&p4vm_hw_lock);
	raw_spin_unlock_irqrestore(&ctx->lock, flags);
	put_cpu();

	/* Step 2: Handle COW break or coherent readmission with IRQs enabled */
	if (is_cow) {
		if (p4vm_break_cow_slot(mm, slot) != 0)
			goto deny;
		return true;
	}

	atomic_inc(&st_readmit_faults);
	if (p4vm_admit_mm_txn(mm) != 0)
		goto deny;
	return true;

deny:
	atomic_inc(&st_sigsegv_faults);
	return false;
}

/* ---- Real Linux Architecture uaccess paths (raw_copy_*, __clear_user) ---- */

static inline bool p4vm_range_touches_window(unsigned long addr, unsigned long n)
{
	unsigned long end = addr + n;

	if (n == 0)
		return false;
	if (end < addr)
		return true; /* overflow -> must validate & fail */
	if (addr < P4VM_VADDR_END && end > P4VM_VADDR_BASE)
		return true;
	if (addr < P4VM_UNCACHED_END && end > P4VM_UNCACHED_BASE)
		return true;
	return false;
}

static unsigned long p4vm_uaccess_common(unsigned long uaddr, void *kbuf,
					 unsigned long n, int mode)
{
	/* mode: 0 = copy_from_user, 1 = copy_to_user, 2 = clear_user */
	struct mm_struct *mm = current->mm;
	struct esp32p4_vm_ctx *ctx;
	unsigned long cur = uaddr;
	unsigned long rem = n;
	u8 *kp = kbuf;

	if (n == 0)
		return 0;

	/* Fast path for regular fixed-RAM addresses outside dynamic window/alias */
	if (!p4vm_range_touches_window(uaddr, n)) {
		if (mode == 0)
			memcpy(kp, (const void *)uaddr, n);
		else if (mode == 1)
			memcpy((void *)uaddr, kp, n);
		else
			memset((void *)uaddr, 0, n);
		return 0;
	}

	atomic_inc(&st_uaccess_calls);

	/* Reject address wraparound or uncached alias access */
	if (uaddr + n < uaddr) {
		atomic_inc(&st_uaccess_faults);
		return n;
	}
	if (uaddr < P4VM_UNCACHED_END && (uaddr + n) > P4VM_UNCACHED_BASE) {
		atomic_inc(&st_uaccess_faults);
		return n;
	}

	if (!mm) {
		atomic_inc(&st_uaccess_faults);
		return n;
	}
	ctx = READ_ONCE(mm->context.p4_vm);

	while (rem > 0) {
		unsigned long chunk;
		unsigned int cpu;
		unsigned long flags;
		u32 slot;
		struct p4vm_phys_frame *frame = NULL;
		u8 perms;

		/* Handle prefix/suffix outside dynamic window (cross-window boundary) */
		if (cur < P4VM_VADDR_BASE) {
			chunk = min(rem, P4VM_VADDR_BASE - cur);
			if (mode == 0)
				memcpy(kp, (const void *)cur, chunk);
			else if (mode == 1)
				memcpy((void *)cur, kp, chunk);
			else
				memset((void *)cur, 0, chunk);
			cur += chunk;
			if (kp)
				kp += chunk;
			rem -= chunk;
			continue;
		}
		if (cur >= P4VM_VADDR_END) {
			/* Crossing past P4VM_VADDR_END into unmapped gap -> fail partial */
			atomic_inc(&st_uaccess_faults);
			return rem;
		}

		if (!ctx) {
			atomic_inc(&st_uaccess_faults);
			return rem;
		}

		slot = (cur - P4VM_VADDR_BASE) >> P4VM_PAGE_SHIFT;
		chunk = min(rem, P4VM_PAGE_SIZE - (cur & (P4VM_PAGE_SIZE - 1UL)));

retry_slot:
		cpu = get_cpu();
		atomic_inc(&p4vm_cpus[cpu].uaccess_depth);
		smp_mb__after_atomic();

		raw_spin_lock_irqsave(&ctx->lock, flags);
		raw_spin_lock(&p4vm_hw_lock);

		if (!(ctx->resident_bitmap & BIT(slot)) || !ctx->slots[slot].frame) {
			raw_spin_unlock(&p4vm_hw_lock);
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
			atomic_dec(&p4vm_cpus[cpu].uaccess_depth);
			p4vm_try_complete_quiesce(cpu);
			put_cpu();
			atomic_inc(&st_uaccess_faults);
			return rem;
		}

		perms = ctx->slots[slot].perms;
		if (mode == 0 && !(perms & P4VM_PERM_R)) {
			raw_spin_unlock(&p4vm_hw_lock);
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
			atomic_dec(&p4vm_cpus[cpu].uaccess_depth);
			p4vm_try_complete_quiesce(cpu);
			put_cpu();
			atomic_inc(&st_uaccess_faults);
			return rem;
		}
		if (mode != 0 && (perms & P4VM_PERM_COW)) {
			/* Kernel write/clear to COW user page -> break COW coherently! */
			raw_spin_unlock(&p4vm_hw_lock);
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
			atomic_dec(&p4vm_cpus[cpu].uaccess_depth);
			p4vm_try_complete_quiesce(cpu);
			put_cpu();
			atomic_inc(&st_uaccess_cow_breaks);
			if (p4vm_break_cow_slot(mm, slot) != 0) {
				atomic_inc(&st_uaccess_faults);
				return rem;
			}
			goto retry_slot;
		}
		if (mode != 0 && !(perms & P4VM_PERM_W)) {
			raw_spin_unlock(&p4vm_hw_lock);
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
			atomic_dec(&p4vm_cpus[cpu].uaccess_depth);
			p4vm_try_complete_quiesce(cpu);
			put_cpu();
			atomic_inc(&st_uaccess_faults);
			return rem;
		}

		/* Verify admission & installed HW translation */
		if (p4vm_cpus[cpu].state != P4VM_CPU_ADMITTED ||
		    p4vm_cpus[cpu].admitted_mm != mm ||
		    p4vm_cpus[cpu].admitted_ctx != ctx ||
		    p4vm_cpus[cpu].admitted_map_gen != ctx->map_gen ||
		    !(p4vm_installed_bitmap & BIT(slot)) ||
		    p4vm_installed_phys[slot] != ctx->slots[slot].frame->phys_page) {
			raw_spin_unlock(&p4vm_hw_lock);
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
			atomic_dec(&p4vm_cpus[cpu].uaccess_depth);
			p4vm_try_complete_quiesce(cpu);
			put_cpu();
			if (p4vm_admit_mm_txn(mm) != 0) {
				atomic_inc(&st_uaccess_faults);
				return rem;
			}
			goto retry_slot;
		}

		/* Pin frame lifetime across the copy while uaccess_depth > 0 blocks peer remap */
		frame = ctx->slots[slot].frame;
		p4vm_frame_get(frame);
		raw_spin_unlock(&p4vm_hw_lock);
		raw_spin_unlock_irqrestore(&ctx->lock, flags);

		if (mode == 0)
			memcpy(kp, (const void *)cur, chunk);
		else if (mode == 1)
			memcpy((void *)cur, kp, chunk);
		else
			memset((void *)cur, 0, chunk);

		atomic_dec(&p4vm_cpus[cpu].uaccess_depth);
		p4vm_try_complete_quiesce(cpu);
		put_cpu();
		p4vm_frame_put(frame);

		cur += chunk;
		if (kp)
			kp += chunk;
		rem -= chunk;
	}
	return 0;
}

unsigned long esp32p4_vm_copy_from_user(void *to, const void __user *from,
					unsigned long n)
{
	return p4vm_uaccess_common((unsigned long)from, to, n, 0);
}
EXPORT_SYMBOL(esp32p4_vm_copy_from_user);

unsigned long esp32p4_vm_copy_to_user(void __user *to, const void *from,
				      unsigned long n)
{
	return p4vm_uaccess_common((unsigned long)to, (void *)from, n, 1);
}
EXPORT_SYMBOL(esp32p4_vm_copy_to_user);

unsigned long esp32p4_vm_clear_user(void __user *to, unsigned long n)
{
	return p4vm_uaccess_common((unsigned long)to, NULL, n, 2);
}
EXPORT_SYMBOL(esp32p4_vm_clear_user);

/* ---- /dev/p4vm ioctl interface ---- */

static long p4vm_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct mm_struct *mm = current->mm;

	if (!mm)
		return -EINVAL;

	switch (cmd) {
	case P4VM_IOC_MAP: {
		struct p4vm_map_req req;
		struct esp32p4_vm_ctx *ctx;
		struct p4vm_phys_frame *frame = NULL, *old_frame = NULL;
		unsigned long flags;
		int ret;

		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;
		if (req.slot >= P4VM_DYN_SLOTS)
			return -EINVAL;

		ctx = p4vm_get_or_alloc_ctx(mm);
		if (!ctx)
			return -ENOMEM;

#ifndef CONFIG_ESP32P4_SHARED_MMU_DYNAMIC
		/*
		 * Explicit B1 static-slot ownership:
		 * - Private MAP (share_id == 0): exclusive owner only (-EBUSY if owned by another mm).
		 * - Shared MAP (share_id > 0): allowed if unowned or matching share_id.
		 */
		mutex_lock(&p4vm_share_lock);
		if (req.share_id == 0) {
			if ((p4vm_b1_slot_owner[req.slot] && p4vm_b1_slot_owner[req.slot] != ctx) ||
			    p4vm_b1_slot_share_id[req.slot] != 0) {
				mutex_unlock(&p4vm_share_lock);
				return -EBUSY;
			}
			frame = p4vm_b1_static_frames[req.slot];
			if (!frame) {
				mutex_unlock(&p4vm_share_lock);
				return -ENOMEM;
			}
			p4vm_b1_slot_owner[req.slot] = ctx;
			p4vm_b1_slot_sharers[req.slot] = 1;
			memset(page_address(frame->page), 0, P4VM_PAGE_SIZE);
			p4vm_frame_get(frame);
		} else {
			if (p4vm_b1_slot_owner[req.slot] && p4vm_b1_slot_share_id[req.slot] == 0) {
				mutex_unlock(&p4vm_share_lock);
				return -EBUSY;
			}
			if (p4vm_b1_slot_share_id[req.slot] != 0 &&
			    p4vm_b1_slot_share_id[req.slot] != req.share_id) {
				mutex_unlock(&p4vm_share_lock);
				return -EBUSY;
			}
			frame = p4vm_b1_static_frames[req.slot];
			if (!frame) {
				mutex_unlock(&p4vm_share_lock);
				return -ENOMEM;
			}
			if (p4vm_b1_slot_share_id[req.slot] == 0) {
				p4vm_b1_slot_share_id[req.slot] = req.share_id;
				memset(page_address(frame->page), 0, P4VM_PAGE_SIZE);
			}
			if (!(ctx->resident_bitmap & BIT(req.slot)))
				p4vm_b1_slot_sharers[req.slot]++;
			p4vm_frame_get(frame);
		}
		mutex_unlock(&p4vm_share_lock);
#else
		if (req.share_id > 0) {
			u32 i;

			mutex_lock(&p4vm_share_lock);
			for (i = 0; i < P4VM_MAX_SHARE_TOKENS; i++) {
				if (p4vm_shares[i].token == req.share_id && p4vm_shares[i].frame) {
					frame = p4vm_shares[i].frame;
					p4vm_frame_get(frame);
					break;
				}
			}
			if (!frame) {
				frame = p4vm_frame_alloc();
				if (!frame) {
					mutex_unlock(&p4vm_share_lock);
					return -ENOMEM;
				}
				for (i = 0; i < P4VM_MAX_SHARE_TOKENS; i++) {
					if (p4vm_shares[i].token == 0) {
						p4vm_shares[i].token = req.share_id;
						p4vm_shares[i].frame = frame;
						p4vm_frame_get(frame);
						break;
					}
				}
			}
			mutex_unlock(&p4vm_share_lock);
		} else {
			frame = p4vm_frame_alloc();
			if (!frame)
				return -ENOMEM;
		}
#endif

		raw_spin_lock_irqsave(&ctx->lock, flags);
		if (ctx->resident_bitmap & BIT(req.slot))
			old_frame = ctx->slots[req.slot].frame;
		ctx->slots[req.slot].frame = frame;
		ctx->slots[req.slot].perms = (u8)req.perms;
		ctx->resident_bitmap |= BIT(req.slot);
		ctx->map_gen++;
		ctx->perm_gen++;
		raw_spin_unlock_irqrestore(&ctx->lock, flags);

		ret = p4vm_admit_mm_txn(mm);
		p4vm_share_release_if_orphan(old_frame);
		p4vm_frame_put(old_frame);
		if (ret)
			return ret;

		req.vaddr_out = P4VM_VADDR_BASE + req.slot * P4VM_PAGE_SIZE;
		if (copy_to_user((void __user *)arg, &req, sizeof(req)))
			return -EFAULT;
		return 0;
	}

	case P4VM_IOC_UNMAP: {
		u32 slot;
		struct esp32p4_vm_ctx *ctx = READ_ONCE(mm->context.p4_vm);
		struct p4vm_phys_frame *old_frame = NULL;
		unsigned int cpu, peer;
		unsigned long flags;
		int ret;

		if (copy_from_user(&slot, (void __user *)arg, sizeof(slot)))
			return -EFAULT;
		if (!ctx || slot >= P4VM_DYN_SLOTS)
			return -EINVAL;

		mutex_lock(&p4vm_txn_mutex);
		raw_spin_lock_irqsave(&ctx->lock, flags);
		if (!(ctx->resident_bitmap & BIT(slot))) {
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
			mutex_unlock(&p4vm_txn_mutex);
			return -EINVAL;
		}
		old_frame = ctx->slots[slot].frame;
		ctx->resident_bitmap &= ~BIT(slot);
		ctx->slots[slot].frame = NULL;
		ctx->slots[slot].perms = 0;
		ctx->map_gen++;
		ctx->perm_gen++;
		raw_spin_unlock_irqrestore(&ctx->lock, flags);

		/* Quiesce peer BEFORE releasing backing frame */
		cpu = get_cpu();
		peer = cpu ^ 1U;
		put_cpu();
		ret = p4vm_perm_invalidate_peer_locked(peer, mm);
		if (ret) {
			/* Fail closed: restore slot & do NOT free frame! */
			raw_spin_lock_irqsave(&ctx->lock, flags);
			ctx->slots[slot].frame = old_frame;
			ctx->resident_bitmap |= BIT(slot);
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
			mutex_unlock(&p4vm_txn_mutex);
			return ret;
		}

#ifdef CONFIG_ESP32P4_SHARED_MMU_DYNAMIC
		cpu = get_cpu();
		raw_spin_lock_irqsave(&ctx->lock, flags);
		raw_spin_lock(&p4vm_hw_lock);
		if (p4vm_installed_bitmap & BIT(slot)) {
			if (p4vm_cpus[peer].state != P4VM_CPU_ADMITTED ||
			    !p4vm_cpus[peer].admitted_ctx ||
			    !(p4vm_cpus[peer].admitted_ctx->resident_bitmap & BIT(slot))) {
				p4vm_cache_wb_inval_slot(slot);
				p4_hw_mmu_unmap_locked(slot);
			}
		}
		p4_pmp_load_ctx_locked(cpu, ctx);
		p4vm_cpus[cpu].admitted_map_gen = ctx->map_gen;
		p4vm_cpus[cpu].admitted_perm_gen = ctx->perm_gen;
		raw_spin_unlock(&p4vm_hw_lock);
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		put_cpu();
#else
		mutex_lock(&p4vm_share_lock);
		if (p4vm_b1_slot_owner[slot] == ctx)
			p4vm_b1_slot_owner[slot] = NULL;
		if (p4vm_b1_slot_sharers[slot] > 0) {
			p4vm_b1_slot_sharers[slot]--;
			if (p4vm_b1_slot_sharers[slot] == 0)
				p4vm_b1_slot_share_id[slot] = 0;
		}
		mutex_unlock(&p4vm_share_lock);
		cpu = get_cpu();
		raw_spin_lock_irqsave(&ctx->lock, flags);
		p4_pmp_load_ctx_locked(cpu, ctx);
		p4vm_cpus[cpu].admitted_map_gen = ctx->map_gen;
		p4vm_cpus[cpu].admitted_perm_gen = ctx->perm_gen;
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		put_cpu();
#endif
		mutex_unlock(&p4vm_txn_mutex);

		p4vm_share_release_if_orphan(old_frame);
		p4vm_frame_put(old_frame);
		return 0;
	}

	case P4VM_IOC_MPROTECT: {
		struct p4vm_mprotect_req req;
		struct esp32p4_vm_ctx *ctx = READ_ONCE(mm->context.p4_vm);
		unsigned int cpu, peer;
		unsigned long flags;
		u8 old_perms;
		int ret;

		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;
		if (!ctx || req.slot >= P4VM_DYN_SLOTS)
			return -EINVAL;

		mutex_lock(&p4vm_txn_mutex);
		raw_spin_lock_irqsave(&ctx->lock, flags);
		if (!(ctx->resident_bitmap & BIT(req.slot))) {
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
			mutex_unlock(&p4vm_txn_mutex);
			return -EINVAL;
		}
		old_perms = ctx->slots[req.slot].perms;
		ctx->slots[req.slot].perms = (u8)req.perms;
		ctx->perm_gen++;
		raw_spin_unlock_irqrestore(&ctx->lock, flags);

		cpu = get_cpu();
		peer = cpu ^ 1U;
		put_cpu();
		ret = p4vm_perm_invalidate_peer_locked(peer, mm);
		if (ret) {
			raw_spin_lock_irqsave(&ctx->lock, flags);
			ctx->slots[req.slot].perms = old_perms;
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
			mutex_unlock(&p4vm_txn_mutex);
			return ret;
		}

		cpu = get_cpu();
		raw_spin_lock_irqsave(&ctx->lock, flags);
		raw_spin_lock(&p4vm_hw_lock);
		if (p4vm_cpus[cpu].state == P4VM_CPU_ADMITTED &&
		    p4vm_cpus[cpu].admitted_mm == mm) {
			p4_pmp_load_ctx_locked(cpu, ctx);
			p4vm_cpus[cpu].admitted_perm_gen = ctx->perm_gen;
		}
		raw_spin_unlock(&p4vm_hw_lock);
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		put_cpu();

		mutex_unlock(&p4vm_txn_mutex);
		return 0;
	}

	case P4VM_IOC_UACCESS_TEST: {
		struct p4vm_uaccess_req req;
		u8 kbuf[64];
		unsigned long total, done = 0, rem = 0;

		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;

		total = req.len;
		if (total > 2UL * P4VM_PAGE_SIZE)
			return -EINVAL;

		/* Exercise the REAL Linux architecture uaccess implementation across full req.len! */
		if (req.write == 2) {
			rem = clear_user((void __user *)(uintptr_t)req.uaddr, total);
			req.result = (rem == 0) ? 0 : -EFAULT;
		} else {
			req.result = 0;
			while (done < total) {
				unsigned long chunk = min_t(unsigned long, total - done, sizeof(kbuf));
				unsigned long addr = req.uaddr + done;

				if (req.write == 0) {
					memset(kbuf, 0, chunk);
					rem = copy_from_user(kbuf, (const void __user *)(uintptr_t)addr, chunk);
					if (rem != 0) {
						req.result = -EFAULT;
						break;
					}
					if (done == 0)
						memcpy(&req.val, kbuf, min_t(unsigned long, chunk, 4));
				} else {
					memset(kbuf, (u8)(req.val & 0xFFU), chunk);
					if (done == 0 && total <= 4)
						memcpy(kbuf, &req.val, chunk);
					rem = copy_to_user((void __user *)(uintptr_t)addr, kbuf, chunk);
					if (rem != 0) {
						req.result = -EFAULT;
						break;
					}
				}
				done += chunk;
			}
		}

		if (copy_to_user((void __user *)arg, &req, sizeof(req)))
			return -EFAULT;
		return 0;
	}

	case P4VM_IOC_GET_MM_INFO: {
		struct p4vm_mm_info info;
		struct esp32p4_vm_ctx *ctx = p4vm_get_or_alloc_ctx(mm);
		unsigned int cpu;

		if (!ctx)
			return -ENOMEM;
		cpu = get_cpu();
		info.mm_id = ctx->mm_id;
		info.cpu_id = cpu;
		info.mode = IS_ENABLED(CONFIG_ESP32P4_SHARED_MMU_DYNAMIC) ? 2U : 1U;
		info.adm_state = (u32)p4vm_cpus[cpu].state;
		put_cpu();
		if (copy_to_user((void __user *)arg, &info, sizeof(info)))
			return -EFAULT;
		return 0;
	}

	case P4VM_IOC_GET_PHYS_INFO: {
		struct p4vm_phys_info info;
		struct esp32p4_vm_ctx *ctx = READ_ONCE(mm->context.p4_vm);
		unsigned long flags;

		if (copy_from_user(&info, (void __user *)arg, sizeof(info)))
			return -EFAULT;
		if (!ctx || info.slot >= P4VM_DYN_SLOTS)
			return -EINVAL;
		raw_spin_lock_irqsave(&ctx->lock, flags);
		if (!(ctx->resident_bitmap & BIT(info.slot)) || !ctx->slots[info.slot].frame) {
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
			return -ENOENT;
		}
		info.phys_page = ctx->slots[info.slot].frame->phys_page;
		info.fixed_ram_alias = (u32)page_to_phys(ctx->slots[info.slot].frame->page);
		info.uncached_alias = P4VM_UNCACHED_BASE + info.slot * P4VM_PAGE_SIZE;
		info.refcount = refcount_read(&ctx->slots[info.slot].frame->refs);
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		if (copy_to_user((void __user *)arg, &info, sizeof(info)))
			return -EFAULT;
		return 0;
	}

	case P4VM_IOC_DEBUG_CTL: {
		struct p4vm_debug_req req;
		unsigned int cpu;

		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;
		if (req.op == 0) {
			p4vm_debug_flags = req.flags;
			p4vm_withdraw_timeout_ms = req.timeout_ms ? req.timeout_ms : P4VM_DEFAULT_TIMEOUT_MS;
		} else if (req.op == 1) {
			/* Hold current CPU in simulated delayed-ack critical section */
			u32 ms = req.hold_ms ? min(req.hold_ms, 500U) : 40U;

			cpu = get_cpu();
			atomic_set(&p4vm_cpus[cpu].debug_hold_active, 1);
			smp_wmb();
			put_cpu();

			mdelay(ms);

			cpu = get_cpu();
			atomic_set(&p4vm_cpus[cpu].debug_hold_active, 0);
			p4vm_try_complete_quiesce(cpu);
			put_cpu();
		} else if (req.op == 2) {
			req.armed_out = (u32)(atomic_read(&p4vm_cpus[0].debug_hold_active) |
					      (atomic_read(&p4vm_cpus[1].debug_hold_active) << 1));
		}
		if (copy_to_user((void __user *)arg, &req, sizeof(req)))
			return -EFAULT;
		return 0;
	}

	case P4VM_IOC_RESET_STATS:
		atomic_set(&st_switch_mm_calls, 0);
		atomic_set(&st_same_mm_fastpath, 0);
		atomic_set(&st_unchanged_map_fastpath, 0);
		atomic_set(&st_pmp_loads, 0);
		atomic_set(&st_pmp_refills, 0);
		atomic_set(&st_mmu_writes, 0);
		atomic_set(&st_mapping_txns, 0);
		atomic_set(&st_rendezvous_count, 0);
		atomic_set(&st_cow_breaks, 0);
		atomic_set(&st_sigsegv_faults, 0);
		atomic_set(&st_uaccess_calls, 0);
		atomic_set(&st_uaccess_faults, 0);
		atomic_set(&st_cache_maint_attempts, 0);
		atomic_set(&st_cache_maint_ok, 0);
		atomic_set(&st_cache_maint_errors, 0);
		atomic_set(&st_compat_admits, 0);
		atomic_set(&st_conflict_withdraws, 0);
		atomic_set(&st_withdraw_timeouts, 0);
		atomic_set(&st_readmit_faults, 0);
		atomic_set(&st_uaccess_cow_breaks, 0);
		atomic_set(&st_concurrent_compat_pairs, 0);
		return 0;

	case P4VM_IOC_GET_STATS: {
		struct p4vm_stats st;
		u32 ins = 0;

		asm volatile("csrr %0, minstret" : "=r"(ins));
		st.mode = IS_ENABLED(CONFIG_ESP32P4_SHARED_MMU_DYNAMIC) ? 2U : 1U;
		st.switch_mm_calls = atomic_read(&st_switch_mm_calls);
		st.same_mm_fastpath = atomic_read(&st_same_mm_fastpath);
		st.unchanged_map_fastpath = atomic_read(&st_unchanged_map_fastpath);
		st.pmp_loads = atomic_read(&st_pmp_loads);
		st.pmp_refills = atomic_read(&st_pmp_refills);
		st.mmu_writes = atomic_read(&st_mmu_writes);
		st.mapping_txns = atomic_read(&st_mapping_txns);
		st.rendezvous_count = atomic_read(&st_rendezvous_count);
		st.cow_breaks = atomic_read(&st_cow_breaks);
		st.sigsegv_faults = atomic_read(&st_sigsegv_faults);
		st.uaccess_calls = atomic_read(&st_uaccess_calls);
		st.uaccess_faults = atomic_read(&st_uaccess_faults);
		st.cache_maint_attempts = atomic_read(&st_cache_maint_attempts);
		st.cache_maint_ok = atomic_read(&st_cache_maint_ok);
		st.cache_maint_errors = atomic_read(&st_cache_maint_errors);
		st.compat_admits = atomic_read(&st_compat_admits);
		st.conflict_withdraws = atomic_read(&st_conflict_withdraws);
		st.withdraw_timeouts = atomic_read(&st_withdraw_timeouts);
		st.readmit_faults = atomic_read(&st_readmit_faults);
		st.uaccess_cow_breaks = atomic_read(&st_uaccess_cow_breaks);
		st.pages_allocated = atomic_read(&st_pages_allocated);
		st.pages_freed = atomic_read(&st_pages_freed);
		st.concurrent_compat_pairs = atomic_read(&st_concurrent_compat_pairs);
		st.minstret_lo = ins;
		if (copy_to_user((void __user *)arg, &st, sizeof(st)))
			return -EFAULT;
		return 0;
	}
	default:
		return -ENOTTY;
	}
}

static const struct file_operations p4vm_fops = {
	.owner          = THIS_MODULE,
	.unlocked_ioctl = p4vm_ioctl,
};

static struct miscdevice p4vm_miscdev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name  = "p4vm",
	.fops  = &p4vm_fops,
};

static int p4vm_proc_show(struct seq_file *m, void *v)
{
	u32 ins = 0;

	asm volatile("csrr %0, minstret" : "=r"(ins));
	seq_printf(m, "mode=%u\n", IS_ENABLED(CONFIG_ESP32P4_SHARED_MMU_DYNAMIC) ? 2U : 1U);
	seq_printf(m, "switch_mm_calls=%d\n", atomic_read(&st_switch_mm_calls));
	seq_printf(m, "same_mm_fastpath=%d\n", atomic_read(&st_same_mm_fastpath));
	seq_printf(m, "unchanged_map_fastpath=%d\n", atomic_read(&st_unchanged_map_fastpath));
	seq_printf(m, "pmp_loads=%d\n", atomic_read(&st_pmp_loads));
	seq_printf(m, "pmp_refills=%d\n", atomic_read(&st_pmp_refills));
	seq_printf(m, "mmu_writes=%d\n", atomic_read(&st_mmu_writes));
	seq_printf(m, "mapping_txns=%d\n", atomic_read(&st_mapping_txns));
	seq_printf(m, "rendezvous_count=%d\n", atomic_read(&st_rendezvous_count));
	seq_printf(m, "cow_breaks=%d\n", atomic_read(&st_cow_breaks));
	seq_printf(m, "sigsegv_faults=%d\n", atomic_read(&st_sigsegv_faults));
	seq_printf(m, "uaccess_calls=%d\n", atomic_read(&st_uaccess_calls));
	seq_printf(m, "uaccess_faults=%d\n", atomic_read(&st_uaccess_faults));
	seq_printf(m, "cache_maint_attempts=%d\n", atomic_read(&st_cache_maint_attempts));
	seq_printf(m, "cache_maint_ok=%d\n", atomic_read(&st_cache_maint_ok));
	seq_printf(m, "cache_maint_errors=%d\n", atomic_read(&st_cache_maint_errors));
	seq_printf(m, "compat_admits=%d\n", atomic_read(&st_compat_admits));
	seq_printf(m, "conflict_withdraws=%d\n", atomic_read(&st_conflict_withdraws));
	seq_printf(m, "withdraw_timeouts=%d\n", atomic_read(&st_withdraw_timeouts));
	seq_printf(m, "readmit_faults=%d\n", atomic_read(&st_readmit_faults));
	seq_printf(m, "uaccess_cow_breaks=%d\n", atomic_read(&st_uaccess_cow_breaks));
	seq_printf(m, "pages_allocated=%d\n", atomic_read(&st_pages_allocated));
	seq_printf(m, "pages_freed=%d\n", atomic_read(&st_pages_freed));
	seq_printf(m, "concurrent_compat_pairs=%d\n", atomic_read(&st_concurrent_compat_pairs));
	seq_printf(m, "minstret_lo=%u\n", ins);
	return 0;
}

static int __init esp32p4_shared_mmu_init(void)
{
	int ret;

#ifndef CONFIG_ESP32P4_SHARED_MMU_DYNAMIC
	{
		u32 s;

		for (s = 0; s < P4VM_DYN_SLOTS; s++) {
			struct p4vm_phys_frame *f = p4vm_frame_alloc();
			u32 val;

			if (!f) {
				pr_err("esp32p4-vm: B1 static window alloc failed at slot %u\n", s);
				return -ENOMEM;
			}
			p4vm_b1_static_frames[s] = f;
			val = (f->phys_page & P4_MMU_PSRAM_PAGE_MASK) |
			      P4_MMU_PSRAM_ACCESS | P4_MMU_PSRAM_VALID;
			writel(P4VM_DYN_SLOT_BASE + s, P4_MMU_ITEM_INDEX_REG);
			writel(val, P4_MMU_ITEM_CONTENT_REG);
			p4vm_installed_bitmap |= BIT(s);
			p4vm_installed_phys[s] = f->phys_page;
		}
		asm volatile("fence iorw, iorw" ::: "memory");
		asm volatile("fence.i" ::: "memory");
	}
#endif

	ret = misc_register(&p4vm_miscdev);
	if (ret) {
		pr_err("esp32p4-vm: failed to register /dev/p4vm (%d)\n", ret);
		return ret;
	}
	proc_create_single("p4vm_stats", 0444, NULL, p4vm_proc_show);
	pr_info("esp32p4-vm: initialized (%s mode, window 0x%08x..0x%08x, 64KiB slots%s)\n",
		IS_ENABLED(CONFIG_ESP32P4_SHARED_MMU_DYNAMIC) ? "B2-dynamic" : "B1-pmp-only",
		P4VM_VADDR_BASE, P4VM_VADDR_END,
		IS_ENABLED(CONFIG_ESP32P4_SHARED_MMU_DYNAMIC) ? "" : ", statically mapped");
	return 0;
}
device_initcall(esp32p4_shared_mmu_init);
