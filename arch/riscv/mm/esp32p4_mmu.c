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
#include <linux/sizes.h>
#include <linux/sched.h>
#include <linux/sched/mm.h>
#include <linux/sched/signal.h>
#include <linux/cpu.h>
#include <linux/smp.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/timekeeping.h>
#include <uapi/linux/time.h>
#include <linux/uaccess.h>
#include <linux/futex.h>
#include <linux/highmem.h>
#include <linux/kmsan.h>
#include <linux/pagemap.h>
#include <linux/proc_fs.h>
#include <linux/capability.h>
#include <linux/moduleparam.h>
#include <linux/seq_file.h>
#include <linux/memblock.h>
#include <linux/libfdt.h>
#include <linux/of.h>
#include <linux/of_fdt.h>
#include <linux/notifier.h>
#include <linux/oom.h>
#include <linux/vmalloc.h>
#include <linux/vmstat.h>
#include <linux/dmaengine.h>
#include <linux/workqueue.h>
#include <linux/soc/espressif/esp32p4.h>
#include <asm/csr.h>
#include <asm/pgtable.h>
#include <asm/pgalloc.h>
#include <asm/tlbflush.h>
#include <asm/cacheflush.h>
#include <asm/entry-common.h>
#include <asm/esp32p4_mmu.h>
#include <asm/unistd.h>

#ifdef CONFIG_ESP32P4_XIP
#define __p4_sram_text __section(".p4_sram.text") noinline
#else
#define __p4_sram_text
#endif

/* ---- ESP32-P4 MSPI0 PSRAM MMU hardware registers ---- */
#define P4_MSPI0_BASE		0x5008E000UL
#define P4_MMU_ITEM_CONTENT	((volatile u32 __iomem *)(P4_MSPI0_BASE + 0x37CU))
#define P4_MMU_ITEM_INDEX	((volatile u32 __iomem *)(P4_MSPI0_BASE + 0x380U))
#define P4_MMU_POWER_CTRL	((volatile u32 __iomem *)(P4_MSPI0_BASE + 0x384U))
#define P4_MMU_VALID_BIT	BIT(11)
#define P4_MMU_ACCESS_BIT	BIT(10)
#define P4_MMU_PAGE_MASK	GENMASK(9, 0)
#define P4_MMU_ENTRY_MASK	(P4_MMU_PAGE_MASK | P4_MMU_ACCESS_BIT | P4_MMU_VALID_BIT)
#define P4_MMU_POWER_FORCE_UP	BIT(2)
#define P4_MMU_POWER_FORCE_DOWN	BIT(1)
#define P4_MMU_PAGE_SIZE_MASK	GENMASK(4, 3)

/* ESP-IDF hw_ver1 spi_mem_s_reg.h: SMEM_AXI_ADDR_CTRL status fields. */
#define P4_MSPI0_AXI_STATE	((void __iomem *)(P4_MSPI0_BASE + 0x178U))
#define P4_MSPI0_SPI_AXI_IDLE	BIT(26)
#define P4_MSPI0_AXI_AFIFO_IDLE	BIT(31)

static u32 p4_boot_linear_slots __ro_after_init;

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
	P4_CPU_LAZY = 3,
};

/* Verified spare PMA entries from SPL. Rule 2 remains reserved when XIP uses it. */
#define P4_PMAC_GAP_NR		P4_PMAC_MAX_SLOTS
#define P4_PMAC_GAP_FIRST	8
#define P4_PMAC_GAP_SECOND	2
#define P4_PMAC_GAP_CFG		0xbc8
#define P4_PMAC_GAP_ADDR	0xbd8
#define P4_PMAC_AUX_CFG		0xbc2
#define P4_PMAC_AUX_ADDR	0xbd2
#define P4_PMAC_GAP_OFF		0x08000000U
#define P4_PMAC_GAP_DENY	0xc0000001U
#define P4_PMAC_GAP_RO		0xc0000011U
#define P4_PMAC_GAP_RX		0xc0000015U
struct p4_pmac_gap_plan {
	struct p4_pmp_range grant;
	u32 hole;
	u32 nr_holes;
	bool readonly;
};

struct p4_cpu_state {
	enum p4_cpu_adm_state state;
	struct mm_struct *admitted_mm;
	struct esp32p4_mmu_ctx *admitted_ctx;
	u32 admitted_map_gen;
	u32 admitted_perm_gen;
	u32 admitted_revoke_gen;
	struct p4_pmp_table_state pmp_table;
	u32 pmp_cfg_static[P4_PMP_CFG_WORDS];
	struct p4_pmac_gap_plan pmac_gap[P4_PMAC_GAP_NR];
	DECLARE_BITMAP(pmac_gap_scanned, P4_MMU_USER_SLOT_CAP);
	const struct esp32p4_mmu_ctx *pmac_scan_ctx;
	u32 pmac_scan_map_gen, pmac_scan_perm_gen, pmac_scan_hw_gen;
	u8 pmp_nr_slots;
	u8 pmp_slots[P4_PMP_DYN_MAX];
	u8 trusted_guards, trusted_wide;
	u8 trusted_ro_slots, trusted_deny_slots;
	u16 trusted_base_first, trusted_base_end;
	u8 pmac_trusted_nr;
	u8 pmac_trusted_slots[P4_PMAC_MAX_SLOTS];
	struct p4_pmac_entry pmac_trusted_plan[P4_PMAC_MAX_SLOTS];
	struct p4_trusted_entry trusted_guard_plan[P4_PMP_DYN_MAX];
	u64 trusted_since_ns, trusted_active_ns;
	struct esp32p4_mmu_ctx *trusted_peer_ctx;
	DECLARE_BITMAP(trusted_covered, P4_MMU_USER_SLOT_CAP);
	DECLARE_BITMAP(trusted_ro, P4_MMU_USER_SLOT_CAP);
	DECLARE_BITMAP(trusted_deny, P4_MMU_USER_SLOT_CAP);
	DECLARE_BITMAP(pmac_trusted_deny, P4_MMU_USER_SLOT_CAP);
	DECLARE_BITMAP(pmac_trusted_ro, P4_MMU_USER_SLOT_CAP);
	ktime_t lease_until;
};

static DEFINE_MUTEX(p4_txn_mutex);
static DEFINE_RAW_SPINLOCK(p4_hw_lock);

static struct p4_cpu_state p4_cpus[NR_CPUS];
static unsigned int p4_pmp_hw_slots __ro_after_init;
static DEFINE_MUTEX(p4_trusted_mode_lock);
/* Wide PMP admission requires a separately validated fault path. */
static bool p4_trusted_enabled, p4_cow_only, p4_trusted_stopping;
static bool p4_has_zbb;
static u16 p4_user_bm_first_word, p4_user_bm_end_word;

bool esp32p4_mmu_trusted_active(void)
{
	return READ_ONCE(p4_trusted_enabled);
}
static u64 p4_cow_only_since_ns, p4_cow_only_ns;
static u64 p4_trusted_freed_slots_samples, p4_trusted_freed_slots_sum;
static u32 p4_trusted_freed_slots_max;
static atomic_t p4_trusted_fallback_fault_path = ATOMIC_INIT(0);
static atomic_t p4_trusted_fallback_not_worth = ATOMIC_INIT(0);
static atomic_t p4_trusted_perm_guards = ATOMIC_INIT(0);
static atomic_t st_mspi_hw_error = ATOMIC_INIT(0);
static atomic_t st_cpu_psram_bus_faults = ATOMIC_INIT(0);
static atomic_t st_cpu_psram_mixed_faults = ATOMIC_INIT(0);
static atomic_t p4_trusted_activations = ATOMIC_INIT(0);
static atomic_t p4_trusted_ranges = ATOMIC_INIT(0);
static atomic_t p4_trusted_rwx_ranges = ATOMIC_INIT(0);
static atomic_t p4_trusted_hart_activations[NR_CPUS];
static unsigned int p4_trusted_max_range_pages;
static atomic_t p4_trusted_pages = ATOMIC_INIT(0);
static atomic_t p4_trusted_foreign_pages = ATOMIC_INIT(0);
static atomic_t p4_trusted_guard_installs = ATOMIC_INIT(0);
static atomic_t p4_trusted_budget_fallbacks = ATOMIC_INIT(0);
static atomic_t p4_trusted_readback_fallbacks = ATOMIC_INIT(0);
static atomic_t p4_trusted_withdrawals = ATOMIC_INIT(0);
static atomic_t p4_trusted_plan_cache_hits = ATOMIC_INIT(0);
static atomic_t p4_trusted_direct_patches = ATOMIC_INIT(0);
static atomic_t p4_trusted_run_inc_hits = ATOMIC_INIT(0);
static atomic_t p4_trusted_cls_inc_hits = ATOMIC_INIT(0);
static atomic_t p4_trusted_cls_full_scans = ATOMIC_INIT(0);
static unsigned int p4_trusted_peak_guards;
static unsigned int p4_trusted_peak_deny_guards;
static unsigned int p4_trusted_peak_xip_slots;
static unsigned int p4_trusted_budget_needed;
static u64 p4_trusted_plain_file_ro_pages, p4_trusted_cow_file_pages;
static u64 p4_trusted_cow_zero_pages, p4_trusted_cow_anon_pages;
static u64 p4_trusted_cow_other_pages;
static unsigned int p4_trusted_peak_plain_file_ro_pages, p4_trusted_peak_cow_file_pages;
static unsigned int p4_trusted_peak_cow_zero_pages, p4_trusted_peak_cow_anon_pages;
static unsigned int p4_trusted_peak_cow_other_pages;
static unsigned int p4_trusted_peak_cow_file_slots, p4_trusted_peak_cow_zero_slots;
static unsigned int p4_trusted_peak_cow_anon_slots, p4_trusted_peak_cow_other_slots;
static atomic_t p4_trusted_deny_installs = ATOMIC_INIT(0);
static atomic_t p4_trusted_fixed_retained = ATOMIC_INIT(0);
static atomic_t p4_trusted_fixed_guard_writes = ATOMIC_INIT(0);
static atomic_t p4_trusted_pmac_guards = ATOMIC_INIT(0);
static atomic_t p4_trusted_pmac_writes = ATOMIC_INIT(0);

static atomic_t p4_trusted_uncertified_fallbacks = ATOMIC_INIT(0);

enum p4_trusted_uncertified_reason {
	P4_TRUSTED_PEER_LOCK,
	P4_TRUSTED_PEER_MAP_GEN,
	P4_TRUSTED_PEER_PERM_GEN,
	P4_TRUSTED_ORPHAN_UNMAP,
	P4_TRUSTED_KERNEL_OR_GAP,
	P4_TRUSTED_LOCAL_PHYS,
	P4_TRUSTED_PEER_PHYS,
	P4_TRUSTED_HW_MMU,
	P4_TRUSTED_COW_WRITABLE,
	P4_TRUSTED_INVALID_HINT,
	P4_TRUSTED_STD_REFILL,
	P4_TRUSTED_REASON_NR,
};

static const char * const p4_trusted_reason_name[P4_TRUSTED_REASON_NR] = {
	[P4_TRUSTED_PEER_LOCK] = "peer_lock",
	[P4_TRUSTED_PEER_MAP_GEN] = "peer_map_gen",
	[P4_TRUSTED_PEER_PERM_GEN] = "peer_perm_gen",
	[P4_TRUSTED_ORPHAN_UNMAP] = "orphan_unmap",
	[P4_TRUSTED_KERNEL_OR_GAP] = "kernel_or_gap",
	[P4_TRUSTED_LOCAL_PHYS] = "local_phys",
	[P4_TRUSTED_PEER_PHYS] = "peer_phys",
	[P4_TRUSTED_HW_MMU] = "hw_mmu",
	[P4_TRUSTED_COW_WRITABLE] = "cow_writable",
	[P4_TRUSTED_INVALID_HINT] = "invalid_hint",
	[P4_TRUSTED_STD_REFILL] = "std_refill",
};
static atomic_t p4_trusted_uncertified_reason[P4_TRUSTED_REASON_NR];

static void p4_trusted_uncertified(enum p4_trusted_uncertified_reason reason)
{
	atomic_inc(&p4_trusted_uncertified_fallbacks);
	atomic_inc(&p4_trusted_uncertified_reason[reason]);
}
static atomic_t p4_trusted_psram_dyn_attempts = ATOMIC_INIT(0);
static cpumask_t p4_trusted_full_harts;
static u64 p4_trusted_enabled_since_ns, p4_trusted_enabled_ns;
static u64 p4_trusted_all_since_ns, p4_trusted_all_ns;

static void p4_trusted_full_enter_locked(unsigned int cpu, u64 now)
{
	cpumask_set_cpu(cpu, &p4_trusted_full_harts);
	if (cpumask_equal(&p4_trusted_full_harts, cpu_online_mask))
		p4_trusted_all_since_ns = now;
}

static void p4_trusted_full_exit_locked(unsigned int cpu)
{
	struct p4_cpu_state *state = &p4_cpus[cpu];
	u64 now;

	if (!state->trusted_since_ns)
		return;
	now = ktime_get_mono_fast_ns();
	state->trusted_active_ns += now - state->trusted_since_ns;
	state->trusted_since_ns = 0;
	cpumask_clear_cpu(cpu, &p4_trusted_full_harts);
	if (p4_trusted_all_since_ns) {
		p4_trusted_all_ns += now - p4_trusted_all_since_ns;
		p4_trusted_all_since_ns = 0;
	}
}

static bool p4_trusted_covers(const struct p4_cpu_state *state, u32 slot)
{
	return state->trusted_wide && slot < P4_MMU_USER_SLOTS &&
	       test_bit(slot, state->trusted_covered);
}
static unsigned long p4_pmac_gap_verified[P4_PMAC_GAP_NR];
static atomic_t p4_pmac_rw_installs = ATOMIC_INIT(0);
static atomic_t p4_pmac_rw_wide_installs = ATOMIC_INIT(0);
static atomic_t p4_pmac_data_gap_installs = ATOMIC_INIT(0);
/* The installed-slot geometry and this generation share p4_hw_lock. */
#define P4_HW_RING_BITS 6
#define P4_HW_RING_SIZE (1U << P4_HW_RING_BITS)
#define P4_HW_RING_MASK (P4_HW_RING_SIZE - 1U)
static u32 p4_pmac_hw_gen;
static u32 p4_hw_full_gen;
static u16 p4_hw_ring_slot[P4_HW_RING_SIZE];

static __p4_sram_text void p4_hw_gen_bump_slot(u32 slot)
{
	p4_pmac_hw_gen++;
	p4_hw_ring_slot[p4_pmac_hw_gen & P4_HW_RING_MASK] = (u16)slot;
}

static __p4_sram_text void p4_hw_gen_bump_all(void)
{
	p4_pmac_hw_gen++;
	p4_hw_full_gen = p4_pmac_hw_gen;
}
static atomic_t p4_pmac_retry_generations = ATOMIC_INIT(0);
static atomic_t p4_pmac_retry_released = ATOMIC_INIT(0);
static unsigned long p4_pmac_ro_verified[P4_PMAC_GAP_NR] __ro_after_init;
static atomic_t p4_pmac_gap_double = ATOMIC_INIT(0);
static atomic_t p4_pmac_gap_installs = ATOMIC_INIT(0);
static atomic_t p4_pmac_gap_uses = ATOMIC_INIT(0);
static atomic_t p4_pmac_gap_searches = ATOMIC_INIT(0);
static atomic_t p4_pmac_gap_releases = ATOMIC_INIT(0);

static bool p4_pmac_gap_contains(const struct p4_cpu_state *state, u32 slot)
{
	unsigned int i;

	for (i = 0; i < P4_PMAC_GAP_NR; i++) {
		const struct p4_pmac_gap_plan *p = &state->pmac_gap[i];

		if (slot >= p->hole && slot - p->hole < p->nr_holes)
			return true;
	}
	return false;
}
static atomic_t st_pmp_extended_grants = ATOMIC_INIT(0);

/* eFuse RD_MAC_SYS_2: wafer major at bit 23 and bits [5:4], minor [3:0]. */
#define P4_EFUSE_RD_MAC_SYS_2	0x5012d04cUL

static unsigned int __init p4_pmp_detect_slots(void)
{
	u32 reg = readl((void __iomem *)P4_EFUSE_RD_MAC_SYS_2);
	u32 major = (((reg >> 23) & 1U) << 2) | ((reg >> 4) & 3U);
	u32 rev = major * 100 + (reg & 0xf);
	unsigned int slots;

	/*
	 * ESP32-P4 Chip Revision v3.x User Guide: v3 adds 16 PMP entries.
	 * v1.0 silicon (e.g. early ESP32-P4-Function-EV-Board) behaves like
	 * v1.3 here; treat every v1.x part as the legacy layout.
	 */
	if (rev == 103 || major == 1)
		slots = P4_PMP_LEGACY_SLOTS;
	else if (major == 3)
		slots = P4_PMP_SLOTS;
	else
		panic("esp32p4-mmu: unsupported PMP silicon revision v%u.%u\n",
		      major, rev % 100);
	pr_info("esp32p4-mmu: silicon v%u.%u, %u PMP entries per hart\n",
		major, rev % 100, slots);
	return slots;
}
#define P4_MMU_LINEAR_SLOTS	(P4_MMU_LINEAR_SIZE >> P4_MMU_SLOT_SHIFT)
static DECLARE_BITMAP(p4_hw_installed_bm, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_hw_verified_bm, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_hw_installed_writable, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_hw_installed_pinned, P4_MMU_USER_SLOT_CAP);
static u16 p4_hw_installed_phys[P4_MMU_USER_SLOT_CAP];
static u16 p4_phys_alias_cnt[P4_MMU_LINEAR_SLOTS];
static DECLARE_BITMAP(p4_phys_linear_clean_bm, P4_MMU_LINEAR_SLOTS);
static u16 p4_write_claim_phys;
static u32 p4_write_claim_slot;
static ktime_t p4_write_claim_until;

static inline bool p4_cpu_has_grants_locked(unsigned int cpu)
{
	enum p4_cpu_adm_state st = p4_cpus[cpu].state;

	return st == P4_CPU_ADMITTED || st == P4_CPU_LAZY;
}
/* The cached context pointer and hardware snapshot are guarded by p4_hw_lock. */
static struct p4_pmp_perm_map p4_eff_perm_map;
static const struct esp32p4_mmu_ctx *p4_eff_perm_ctx;
static u32 p4_eff_perm_hits, p4_eff_perm_misses;
static enum p4_pmp_evict_policy p4_pmp_evict_policy = P4_PMP_EVICT_LRU;
static u32 p4_pmp_random_seed __ro_after_init = 1U;

static u32 p4_pmp_seed_for_cpu(unsigned int cpu)
{
	u32 seed = p4_pmp_random_seed ^ (cpu * 0x9e3779b9U);

	return seed ? seed : 0x6d2b79f5U;
}
#define P4_WITHDRAW_TIMEOUT_US	50000
#define P4_ADMISSION_LEASE_US	1000

static DECLARE_BITMAP(p4_pending_unmaps, P4_MMU_USER_SLOT_CAP);
static cpumask_t p4_pending_harts;

/* Global VA slot reservation tracker (leaf lock: never take ctx->lock or p4_hw_lock inside) */
static DEFINE_RAW_SPINLOCK(p4_va_lock);
static u16 p4_va_slot_refcnt[P4_MMU_USER_SLOT_CAP];
#define P4_VA_STACK_SLOTS		4U	/* 256 KiB per process stack */
#define P4_VA_STACK_MIN_SLOTS		2U	/* 128 KiB tight-fit fallback */
#define P4_VA_STACK_MIN_BASE		128U	/* Keep bottom 8 MiB for ELF + guard */
#define P4_VA_BRK_HEADROOM_SLOTS	6U	/* Gap + 320 KiB disjoint brk headroom */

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
static atomic_t st_pmp_xip_refills;
static atomic_t st_pmp_xip_full_refills;
static atomic_t st_pmp_psram_refills;
static atomic_t st_pmp_psram_full_refills;
static atomic_t st_mmu_writes;
static atomic_t st_mspi_safe_aborts;
static atomic_t st_mspi_unconfirmed_aborts;
static atomic_t st_mspi_split_writebacks;
static atomic_t st_vmalloc_slot_installs;
static atomic_t st_vmalloc_slot_retires;
static atomic_t st_kernel_flush_unmapped_skips;
static atomic_t st_mapping_txns;
static atomic_t st_compat_admits;
static atomic_t st_conflict_withdraws;
static atomic_t st_withdraw_timeouts;
static atomic_t st_concurrent_compat_pairs;
static atomic_t st_page_faults;
static atomic_t st_pmp_fast_faults;
static atomic_t st_uaccess_calls;
static atomic_t st_uaccess_faults;
static atomic_t st_retiring_alias_waits;
static atomic_t st_uaccess_cow_faults;
static atomic_t st_cache_attempts;
static atomic_t st_cache_ok;
static atomic_t st_cache_errors;
static atomic_t st_tlb_flushes;
static atomic_t st_sched_compat_picks;
static atomic_t st_sched_conflict_defers;
static atomic_t st_va_disjoint_allocs;
static atomic_t st_va_overlap_fallbacks;
static atomic_t st_ro_alias_shares;
static atomic_t st_linear_clean_skips;
static atomic_t st_fast_ecalls;
static atomic_t st_write_claim_yields;
static atomic_t st_dcache_alias_flushes;

/* Coalescing and eviction telemetry protected by p4_hw_lock */
static u64 st_pmp_refill_pages;
static u64 st_pmp_load_grants;
static u64 st_pmp_grants_programmed;
static u64 st_pmp_load_pages;
static u64 st_pmp_consolidations;
static u64 st_pmp_freed_slots;
static u64 st_pmp_evictions;
static u64 st_pmp_xip_evictions;
static u64 st_pmp_xip_full_evictions;
static u64 st_pmp_psram_evictions;
static u64 st_pmp_psram_full_evictions;
static u64 st_pmp_evicted_pages;
static u64 st_pmp_refill_cycles_total;
static u32 st_pmp_refill_cycles_max;
static u32 st_pmp_order_hist[P4_PMP_MAX_ORDER + 1];

/* ---- Low-level PMP CSR helpers ---- */

static inline void p4_write_pmpaddr(int idx, u32 val)
{
#define P4_WRITE_PMPADDR(n) case n: csr_write(CSR_PMPADDR0 + n, val); break
	switch (idx) {
	P4_WRITE_PMPADDR(0);
	P4_WRITE_PMPADDR(1);
	P4_WRITE_PMPADDR(2);
	P4_WRITE_PMPADDR(3);
	P4_WRITE_PMPADDR(4);
	P4_WRITE_PMPADDR(5);
	P4_WRITE_PMPADDR(6);
	P4_WRITE_PMPADDR(7);
	P4_WRITE_PMPADDR(8);
	P4_WRITE_PMPADDR(9);
	P4_WRITE_PMPADDR(10);
	P4_WRITE_PMPADDR(11);
	P4_WRITE_PMPADDR(12);
	P4_WRITE_PMPADDR(13);
	P4_WRITE_PMPADDR(14);
	P4_WRITE_PMPADDR(15);
	P4_WRITE_PMPADDR(16);
	P4_WRITE_PMPADDR(17);
	P4_WRITE_PMPADDR(18);
	P4_WRITE_PMPADDR(19);
	P4_WRITE_PMPADDR(20);
	P4_WRITE_PMPADDR(21);
	P4_WRITE_PMPADDR(22);
	P4_WRITE_PMPADDR(23);
	P4_WRITE_PMPADDR(24);
	P4_WRITE_PMPADDR(25);
	P4_WRITE_PMPADDR(26);
	P4_WRITE_PMPADDR(27);
	P4_WRITE_PMPADDR(28);
	P4_WRITE_PMPADDR(29);
	P4_WRITE_PMPADDR(30);
	P4_WRITE_PMPADDR(31);
	default: break;
	}
#undef P4_WRITE_PMPADDR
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
	P4_READ_PMPADDR(16);
	P4_READ_PMPADDR(17);
	P4_READ_PMPADDR(18);
	P4_READ_PMPADDR(19);
	P4_READ_PMPADDR(20);
	P4_READ_PMPADDR(21);
	P4_READ_PMPADDR(22);
	P4_READ_PMPADDR(23);
	P4_READ_PMPADDR(24);
	P4_READ_PMPADDR(25);
	P4_READ_PMPADDR(26);
	P4_READ_PMPADDR(27);
	P4_READ_PMPADDR(28);
	P4_READ_PMPADDR(29);
	P4_READ_PMPADDR(30);
	P4_READ_PMPADDR(31);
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
	case 4: asm volatile("csrr %0, pmpcfg4" : "=r"(v)); break;
	case 5: asm volatile("csrr %0, pmpcfg5" : "=r"(v)); break;
	case 6: asm volatile("csrr %0, pmpcfg6" : "=r"(v)); break;
	case 7: asm volatile("csrr %0, pmpcfg7" : "=r"(v)); break;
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
	case 4: asm volatile("csrw pmpcfg4, %0" :: "r"(val)); break;
	case 5: asm volatile("csrw pmpcfg5, %0" :: "r"(val)); break;
	case 6: asm volatile("csrw pmpcfg6, %0" :: "r"(val)); break;
	case 7: asm volatile("csrw pmpcfg7, %0" :: "r"(val)); break;
	default: break;
	}
}

static u8 p4_pmp_read_byte(unsigned int idx)
{
	return p4_read_pmpcfg(idx >> 2) >> ((idx & 3) * 8);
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
	if (idx >= P4_PMP_LEGACY_SLOTS && cfg)
		atomic_inc(&st_pmp_extended_grants);
}

static __p4_sram_text u32 p4_read_pma(unsigned int slot, bool address)
{
	switch (slot) {
	case 0: return address ? csr_read(0xbd0) : csr_read(0xbc0);
	case 1: return address ? csr_read(0xbd1) : csr_read(0xbc1);
	case 2: return address ? csr_read(0xbd2) : csr_read(0xbc2);
	case 3: return address ? csr_read(0xbd3) : csr_read(0xbc3);
	case 4: return address ? csr_read(0xbd4) : csr_read(0xbc4);
	case 5: return address ? csr_read(0xbd5) : csr_read(0xbc5);
	case 6: return address ? csr_read(0xbd6) : csr_read(0xbc6);
	case 7: return address ? csr_read(0xbd7) : csr_read(0xbc7);
	case 8: return address ? csr_read(0xbd8) : csr_read(0xbc8);
	case 9: return address ? csr_read(0xbd9) : csr_read(0xbc9);
	case 10: return address ? csr_read(0xbda) : csr_read(0xbca);
	case 11: return address ? csr_read(0xbdb) : csr_read(0xbcb);
	case 12: return address ? csr_read(0xbdc) : csr_read(0xbcc);
	case 13: return address ? csr_read(0xbdd) : csr_read(0xbcd);
	case 14: return address ? csr_read(0xbde) : csr_read(0xbce);
	case 15: return address ? csr_read(0xbdf) : csr_read(0xbcf);
	default: return 0;
	}
}

static __p4_sram_text void p4_write_pma(unsigned int slot, bool address, u32 val)
{
	switch (slot) {
	case 0: if (address) csr_write(0xbd0, val); else csr_write(0xbc0, val); break;
	case 1: if (address) csr_write(0xbd1, val); else csr_write(0xbc1, val); break;
	case 2: if (address) csr_write(0xbd2, val); else csr_write(0xbc2, val); break;
	case 3: if (address) csr_write(0xbd3, val); else csr_write(0xbc3, val); break;
	case 4: if (address) csr_write(0xbd4, val); else csr_write(0xbc4, val); break;
	case 5: if (address) csr_write(0xbd5, val); else csr_write(0xbc5, val); break;
	case 6: if (address) csr_write(0xbd6, val); else csr_write(0xbc6, val); break;
	case 7: if (address) csr_write(0xbd7, val); else csr_write(0xbc7, val); break;
	case 8: if (address) csr_write(0xbd8, val); else csr_write(0xbc8, val); break;
	case 9: if (address) csr_write(0xbd9, val); else csr_write(0xbc9, val); break;
	case 10: if (address) csr_write(0xbda, val); else csr_write(0xbca, val); break;
	case 11: if (address) csr_write(0xbdb, val); else csr_write(0xbcb, val); break;
	case 12: if (address) csr_write(0xbdc, val); else csr_write(0xbcc, val); break;
	case 13: if (address) csr_write(0xbdd, val); else csr_write(0xbcd, val); break;
	case 14: if (address) csr_write(0xbde, val); else csr_write(0xbce, val); break;
	case 15: if (address) csr_write(0xbdf, val); else csr_write(0xbcf, val); break;
	default: break;
	}
}

static __p4_sram_text bool p4_pmac_set_slot(unsigned int hw_slot, u32 cfg, u32 addr)
{
	if (cfg == P4_PMAC_GAP_OFF) {
		p4_write_pma(hw_slot, false, cfg);
		p4_write_pma(hw_slot, true, addr);
	} else {
		p4_write_pma(hw_slot, true, addr);
		p4_write_pma(hw_slot, false, cfg);
	}
	asm volatile("fence iorw, iorw" ::: "memory");
	return true;
}

static void p4_pmac_gap_program(struct p4_cpu_state *state, unsigned int i, u32 cfg, u32 addr)
{
	unsigned int hw = state->pmac_trusted_slots[i];

	if (cfg == P4_PMAC_GAP_OFF) {
		p4_write_pma(hw, false, cfg);
		p4_write_pma(hw, true, addr);
	} else {
		p4_write_pma(hw, true, addr);
		p4_write_pma(hw, false, cfg);
	}
	asm volatile("fence iorw, iorw" ::: "memory");
}

static bool p4_pmac_gap_readback(struct p4_cpu_state *state, unsigned int i, u32 cfg, u32 addr)
{
	unsigned int hw = state->pmac_trusted_slots[i];

	return p4_read_pma(hw, false) == cfg &&
	       p4_read_pma(hw, true) == addr;
}

static void p4_pmac_gap_clear(struct p4_cpu_state *state, unsigned int i)
{
	/* Call only after all hardware PMP entries overlapping this hole are gone. */
	asm volatile("fence iorw, iorw" ::: "memory");
	p4_pmac_gap_program(state, i, P4_PMAC_GAP_OFF, 0);
	{
		const struct p4_pmp_range *r = &state->pmac_gap[i].grant;

		bitmap_clear(state->pmac_gap_scanned, r->start_slot, r->nr_slots);
		atomic_inc(&p4_pmac_retry_released);
	}
	state->pmac_gap[i].nr_holes = 0;
	p4_hw_gen_bump_all();
}

/*
 * The optional umbrella has lower priority than all its protective rules.
 * Verify it is gone before any such rule can be removed.
 */
static __p4_sram_text void p4_pmp_clear_dyn(unsigned int cpu)
{
	struct p4_cpu_state *state = &p4_cpus[cpu];
	u32 random_state = state->pmp_table.random_state;
	unsigned int word;

	if (state->trusted_wide) {
		unsigned int start = state->pmp_nr_slots - state->trusted_wide;
		unsigned int end = state->pmp_nr_slots;

		/* Remove the permissive umbrella before clearing any PMP/PMAC guard. */
		for (word = start; word < end; word++)
			p4_pmp_clear_slot(state->pmp_slots[word]);
		asm volatile("fence iorw, iorw" ::: "memory");
		for (word = start; word < end; word++)
			if (p4_pmp_read_byte(state->pmp_slots[word]))
				panic("ESP32-P4: trusted PMP withdrawal failed on CPU%u", cpu);
		p4_trusted_full_exit_locked(cpu);
		atomic_inc(&p4_trusted_withdrawals);
	}
	for (word = 0; word < state->pmac_trusted_nr; word++) {
		if (state->pmac_trusted_plan[word].cfg != P4_PMAC_GAP_OFF ||
		    state->pmac_trusted_plan[word].addr != 0) {
			p4_pmac_set_slot(state->pmac_trusted_slots[word],
					 P4_PMAC_GAP_OFF, 0);
			state->pmac_trusted_plan[word].cfg = P4_PMAC_GAP_OFF;
			state->pmac_trusted_plan[word].addr = 0;
		}
	}
	for (word = 0; word < p4_pmp_hw_slots / 4; word++)
		p4_write_pmpcfg(word, state->pmp_cfg_static[word]);
	state->trusted_wide = 0;
	state->trusted_guards = 0;
	state->trusted_base_first = 0;
	state->trusted_base_end = 0;
	state->trusted_ro_slots = 0;
	state->trusted_deny_slots = 0;
	state->trusted_peer_ctx = NULL;
	bitmap_zero(state->trusted_covered, P4_MMU_USER_SLOTS);
	bitmap_zero(state->trusted_ro, P4_MMU_USER_SLOTS);
	bitmap_zero(state->trusted_deny, P4_MMU_USER_SLOTS);
	bitmap_zero(state->pmac_trusted_deny, P4_MMU_USER_SLOTS);
	bitmap_zero(state->pmac_trusted_ro, P4_MMU_USER_SLOTS);

	for (unsigned int i = 0; i < P4_PMAC_GAP_NR; i++)
		if (state->pmac_gap[i].nr_holes)
			p4_pmac_gap_clear(state, i);
	bitmap_zero(state->pmac_gap_scanned, P4_MMU_USER_SLOTS);
	p4_pmp_table_reset(&state->pmp_table, state->pmp_nr_slots);
	state->pmp_table.random_state = random_state;
	asm volatile("fence iorw, iorw" ::: "memory");
}

static void p4_pmp_init_cpu(unsigned int cpu)
{
	struct p4_cpu_state *state = &p4_cpus[cpu];
	unsigned long available = GENMASK(p4_pmp_hw_slots - 1, 0);
	unsigned long slot;
	unsigned int word;

	/*
	 * ESP32-P4 TRM v1.0 ch.2.10.1.5, Register 2.116 pmpXcfg (L/XL/A).
	 * The bootloader owns any L or XL locked entries. A locked TOR entry
	 * also fixes the preceding pmpaddr as lower bound.
	 */
	for (word = 0; word < p4_pmp_hw_slots / 4; word++) {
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

	/* Space for user PC, SP and a refill. */
	if (hweight_long(available) < 3)
		panic("ESP32-P4 MMU: CPU%u has too few writable PMP entries", cpu);

	p4_pmp_clear_dyn(cpu);
	state->pmp_nr_slots = 0;
	for_each_set_bit(slot, &available, p4_pmp_hw_slots)
		state->pmp_slots[state->pmp_nr_slots++] = slot;
	p4_pmp_table_reset(&state->pmp_table, state->pmp_nr_slots);
	state->pmp_table.random_state = p4_pmp_seed_for_cpu(cpu);
	pr_info("esp32p4-mmu: CPU%u: %u dynamic PMP slots\n", cpu, state->pmp_nr_slots);

	asm volatile("fence iorw, iorw" ::: "memory");
}

/*
 * PSRAM uses the MSPI0 S-table, not the NOR flash C-table.
 * TRM rev1.3 7.3.3.1-3 documents the aperture and the cache operations;
 * ESP-IDF esp32p4 mmu_ll_{read,write}_entry() documents the indirect port.
 *
 * Access to the index/content pair is serialized by p4_hw_lock at runtime.
 * Early boot is single-hart. Keep this MMIO leaf in HP SRAM in the XIP build.
 * It does not disable a cache or change the active stack's linear mapping.
 */
static __always_inline u32 p4_mspi0_read(u32 slot)
{
	writel_relaxed(slot, P4_MMU_ITEM_INDEX);
	mb(); /* The index write must reach the peripheral before content read. */
	return readl(P4_MMU_ITEM_CONTENT);
}

static u32 __p4_sram_text p4_mspi0_write(u32 slot, u32 entry)
{
	writel_relaxed(slot, P4_MMU_ITEM_INDEX);
	mb();
	writel_relaxed(entry, P4_MMU_ITEM_CONTENT);
	mb();
	return readl(P4_MMU_ITEM_CONTENT);
}

static u32 p4_hw_mmu_read_slot(u32 slot)
{
	lockdep_assert_held(&p4_hw_lock);
	if (unlikely(slot >= P4_MMU_SLOT_COUNT))
		panic("esp32p4-mmu: invalid MSPI0 slot %u", slot);

	return p4_mspi0_read(slot);
}

static void p4_mspi0_commit(u32 slot, u32 entry)
{
	u32 observed, mask = entry ? P4_MMU_ENTRY_MASK : P4_MMU_VALID_BIT;

	if (unlikely(slot >= P4_MMU_SLOT_COUNT))
		panic("esp32p4-mmu: invalid MSPI0 slot %u", slot);

	/*
	 * This is an ordered register transaction, not a controller command
	 * with a completion interrupt. If the translation cannot be read
	 * back, no software/PMP state may publish it or release its frame.
	 */
	observed = p4_mspi0_write(slot, entry);
	if (unlikely((observed & mask) != entry))
		panic("esp32p4-mmu: MSPI0 slot %u: wrote %#x read %#x",
		      slot, entry, observed);
}

static void p4_hw_mmu_commit_locked(u32 slot, u32 entry)
{
	lockdep_assert_held(&p4_hw_lock);
	/* The boot linear slots back the active kernel stack and data. */
	if (unlikely(slot < max_t(u32, p4_boot_linear_slots,
				  P4_MMU_USER_SLOT_BASE)))
		panic("esp32p4-mmu: attempted to update linear MSPI0 slot %u", slot);

	p4_mspi0_commit(slot, entry);
	if (slot - P4_MMU_USER_SLOT_BASE < P4_MMU_USER_SLOTS)
		__clear_bit(slot - P4_MMU_USER_SLOT_BASE, p4_hw_verified_bm);
	atomic_inc(&st_mmu_writes);
}

static void p4_hw_mmu_write_slot(u32 slot, u32 phys_page)
{
	if (unlikely(phys_page >= P4_MMU_LINEAR_SLOTS))
		panic("esp32p4-mmu: invalid MSPI0 physical page %u", phys_page);
	p4_hw_mmu_commit_locked(slot, phys_page | P4_MMU_ACCESS_BIT |
				 P4_MMU_VALID_BIT);
}

static void p4_hw_mmu_clear_slot(u32 slot)
{
	p4_hw_mmu_commit_locked(slot, 0);
}

static void p4_hw_mmu_abort_new_locked(u32 first, u32 end, u32 va, int ret)
{
	lockdep_assert_held(&p4_hw_lock);
	/*
	 * -EINVAL is the cache address preflight failure: no command was
	 * issued. A timeout is not cancellation. Do not remove a translation
	 * that an outstanding cache command may still need, or let its
	 * caller release the backing frame.
	 */
	if (ret != -EINVAL)
		panic("esp32p4-mmu: cache completion unconfirmed at %#x (%d), retaining mapping; count=%d",
		      va, ret, atomic_inc_return(&st_mspi_unconfirmed_aborts));

	atomic_inc(&st_mspi_safe_aborts);
	for (; first < end; first++)
		p4_hw_mmu_clear_slot(first);
}

static int p4_cache_wb_inval_va_mode(u32 va, u32 size, bool remap)
{
	int ret;

	atomic_inc(&st_cache_attempts);
	ret = remap ? esp32p4_vm_cache_wb_inval_remap(va, size) :
	      va == P4_MMU_SCRATCH_START ?
	      esp32p4_vm_cache_wb_inval_scratch(va, size) :
	      esp32p4_vm_cache_wb_inval(va, size);
	if (ret == 0) {
		atomic_inc(&st_cache_ok);
		if (remap)
			atomic_inc(&st_mspi_split_writebacks);
	} else {
		atomic_inc(&st_cache_errors);
	}
	return ret;
}

static int p4_cache_wb_inval_va(u32 va, u32 size)
{
	return p4_cache_wb_inval_va_mode(va, size, false);
}

/*
 * The boot DT describes physical PSRAM before memblock is capped. Media
 * ranges beyond the cap have no struct page and cannot enter the buddy
 * allocator, the user aperture, or vmalloc. Drivers claim a dedicated DT
 * no-map resource first and retain that claim until DMA and CPU access end.
 * Use its own numeric VA slot, not an alias in the user/vmalloc apertures.
 */
static phys_addr_t p4_media_ram_end __ro_after_init;
static phys_addr_t p4_media_linear_end __ro_after_init;
static phys_addr_t p4_boot_ram_size __initdata;
static phys_addr_t p4_boot_highmem_start __initdata;
static unsigned long p4_kernel_va_bm[BITS_TO_LONGS(P4_MMU_USER_SLOT_CAP)] __ro_after_init;
static unsigned long p4_media_va_bm[BITS_TO_LONGS(P4_MMU_USER_SLOT_CAP)] __ro_after_init;
static DECLARE_BITMAP(p4_media_active_bm, P4_MMU_USER_SLOT_CAP);

static bool p4_user_range_usable(unsigned long addr, unsigned long len)
{
	return addr >= P4_MMU_USER_START && addr < P4_MMU_USER_END &&
	       len <= P4_MMU_USER_END - addr &&
	       !esp32p4_mmu_user_va_reserved(addr, len);
}

bool esp32p4_mmu_user_va_reserved(unsigned long addr, unsigned long len)
{
	unsigned long start, end;

	if (!len || addr >= P4_MMU_USER_END)
		return false;
	end = addr + min(len, P4_MMU_USER_END - addr);
	if (end <= P4_MMU_USER_START)
		return false;
	start = (max(addr, P4_MMU_USER_START) - P4_MMU_USER_START) >> PAGE_SHIFT;
	end = PAGE_ALIGN(end - P4_MMU_USER_START) >> PAGE_SHIFT;
	return find_next_bit(p4_kernel_va_bm, end, start) < end;
}

static void __init p4_va_mark_boot_range(unsigned long *bm, u64 base, u64 size)
{
	u64 hi = min_t(u64, base + size, P4_MMU_USER_END);
	u64 lo = max_t(u64, base, P4_MMU_USER_START);
	unsigned int first, last;

	if (!size || lo >= hi)
		return;
	first = (lo - P4_MMU_USER_START) >> PAGE_SHIFT;
	last = PAGE_ALIGN((unsigned long)(hi - P4_MMU_USER_START)) >> PAGE_SHIFT;
	bitmap_set(bm, first, last - first);
}

static void __init p4_va_setup_kernel_holes(phys_addr_t ram_end)
{
	int node, reserved;
	unsigned int ac, sc, cells;
	struct memblock_region *r;
	const void *fdt = initial_boot_params;

	if (ram_end == P4_MMU_HIGHMEM_LINEAR_END && IS_ENABLED(CONFIG_HIGHMEM)) {
		/* Scratch, pkmap and kmap live above P4_MMU_USER_END. */
	} else {
		/*
		 * Expansion is for the 8 MiB split. On full-linear boots keep
		 * direct RAM, larger linear caps and media-only identity VA out.
		 */
		p4_va_mark_boot_range(p4_kernel_va_bm, P4_MMU_USER_START,
				      P4_MMU_LINEAR_END - P4_MMU_USER_START);
	}

	/* Include physical reservations that came from the FDT header or bootmem. */
	for_each_reserved_mem_region(r)
		p4_va_mark_boot_range(p4_kernel_va_bm, r->base, r->size);
	for_each_mem_region(r)
		if (memblock_is_nomap(r))
			p4_va_mark_boot_range(p4_kernel_va_bm, r->base, r->size);

	if (!fdt)
		return;
	reserved = fdt_path_offset(fdt, "/reserved-memory");
	if (reserved < 0)
		return;
	ac = fdt_address_cells(fdt, reserved);
	sc = fdt_size_cells(fdt, reserved);
	if (!ac || ac > 2 || !sc || sc > 2) {
		/* Never issue grants for unclassified PSRAM aliases. */
		p4_va_mark_boot_range(p4_kernel_va_bm, P4_MMU_USER_START,
				      P4_MMU_LINEAR_END - P4_MMU_USER_START);
		return;
	}
	cells = ac + sc;
	fdt_for_each_subnode(node, fdt, reserved) {
		const fdt32_t *reg;
		const char *status;
		bool nomap;
		int n, pos, len;

		status = fdt_getprop(fdt, node, "status", &len);
		if (status && !((len == 5 && !memcmp(status, "okay", 5)) ||
				(len == 3 && !memcmp(status, "ok", 3))))
			continue;
		reg = fdt_getprop(fdt, node, "reg", &n);
		if (!reg || n < cells * sizeof(*reg) || n % (cells * sizeof(*reg)))
			continue;
		nomap = !!fdt_get_property(fdt, node, "no-map", NULL);
		for (pos = 0; pos < n / sizeof(*reg); pos += cells) {
			u64 phys = of_read_number(reg + pos, ac);
			u64 size = of_read_number(reg + pos + ac, sc);

			/* Saturate before addition, then intersect with the aperture. */
			size = min(size, U64_MAX - phys);
			p4_va_mark_boot_range(p4_kernel_va_bm, phys, size);
			if (nomap)
				p4_va_mark_boot_range(p4_media_va_bm, phys, size);
		}
	}
}

static bool p4_media_va_reserved(phys_addr_t base, size_t size)
{
	unsigned int first, end;

	if (base < P4_MMU_USER_START || base >= P4_MMU_USER_END ||
	    size > P4_MMU_USER_END - base)
		return false;
	first = (base - P4_MMU_USER_START) >> PAGE_SHIFT;
	end = first + (size >> PAGE_SHIFT);
	return find_next_zero_bit(p4_media_va_bm, end, first) >= end;
}

phys_addr_t __init esp32p4_boot_psram_size(void)
{
	return p4_boot_ram_size;
}

phys_addr_t __init esp32p4_highmem_linear_end(void)
{
	return p4_boot_highmem_start;
}

static bool p4_has_linear_page(phys_addr_t pa)
{
	return pa >= P4_MMU_PSRAM_BASE && pa < p4_media_linear_end;
}

static int p4_sync_linear_page(phys_addr_t pa)
{
	return p4_has_linear_page(pa) ? p4_cache_wb_inval_va(pa, PAGE_SIZE) : 0;
}


void __init esp32p4_mmu_prepare_ram(phys_addr_t *limit)
{
	const fdt32_t *prop;
	phys_addr_t end = memblock_end_of_DRAM();
	int chosen, len;

	p4_boot_ram_size = end - P4_MMU_PSRAM_BASE;
	end = min_t(phys_addr_t, end, P4_MMU_LINEAR_END);
	if (end > P4_MMU_PSRAM_BASE &&
	    memblock_is_region_memory(P4_MMU_PSRAM_BASE, end - P4_MMU_PSRAM_BASE))
		p4_media_ram_end = end;

	if (!initial_boot_params)
		return;
	chosen = fdt_path_offset(initial_boot_params, "/chosen");
	prop = fdt_getprop(initial_boot_params, chosen,
			  "espressif,linear-psram-limit", &len);
	if (prop && len == sizeof(*prop)) {
		u32 size = fdt32_to_cpu(*prop);

		if (IS_ENABLED(CONFIG_HIGHMEM) && size == SZ_8M &&
		    *limit > size && p4_media_ram_end > P4_MMU_HIGHMEM_LINEAR_END) {
			p4_boot_highmem_start = P4_MMU_HIGHMEM_LINEAR_END;
			return;
		}
		if (size >= SZ_8M && size <= P4_MMU_LINEAR_SIZE &&
		    IS_ALIGNED(size, PAGE_SIZE))
			*limit = min_t(phys_addr_t, *limit, size);
	}
}

bool esp32p4_mmu_media_is_high(phys_addr_t base, size_t size)
{
	return size && IS_ALIGNED(base, PAGE_SIZE) &&
		IS_ALIGNED(size, PAGE_SIZE) && base >= p4_media_linear_end &&
		base >= P4_MMU_USER_START &&
		base < p4_media_ram_end && size <= p4_media_ram_end - base &&
		p4_media_va_reserved(base, size);
}
EXPORT_SYMBOL_GPL(esp32p4_mmu_media_is_high);

static atomic_t p4_media_live_pages = ATOMIC_INIT(0);

/*
 * Make a physically contiguous media buffer accessible through the
 * kernel MSPI0 window. PSRAM bus masters that use MSPI0 need a live
 * mapping too; an unmapped HighMem PFN is not a usable bus address.
 * The caller owns DMA/cache and VMA lifetimes.
 */
int esp32p4_media_buffer_vmap(struct esp32p4_media_buffer *buf)
{
	struct page **pages;
	unsigned int i, nr;

	if (!buf->first || buf->vaddr)
		return -EINVAL;
	if (!PageHighMem(buf->first)) {
		/*
		 * TRM ch.9 Internal Memory / MSPI0 MMU: linear PSRAM pages are
		 * permanently identity-mapped in the MSPI0 linear window, so
		 * CPU and PSRAM bus masters can scan them out directly.
		 */
		buf->vaddr = page_address(buf->first);
		return 0;
	}
	nr = buf->size >> PAGE_SHIFT;
	pages = kcalloc(nr, sizeof(*pages), GFP_KERNEL);
	if (!pages)
		return -ENOMEM;
	for (i = 0; i < nr; i++)
		pages[i] = pfn_to_page(page_to_pfn(buf->first) + i);
	buf->vaddr = vmap(pages, nr, VM_MAP, PAGE_KERNEL);
	kfree(pages);
	return buf->vaddr ? 0 : -ENOMEM;
}
EXPORT_SYMBOL_GPL(esp32p4_media_buffer_vmap);

void esp32p4_media_buffer_vunmap(struct esp32p4_media_buffer *buf)
{
	if (buf->vaddr) {
		if (is_vmalloc_addr(buf->vaddr)) {
			vunmap(buf->vaddr);
			vm_unmap_aliases();
		}
		buf->vaddr = NULL;
	}
}
EXPORT_SYMBOL_GPL(esp32p4_media_buffer_vunmap);

int esp32p4_media_buffer_alloc(struct esp32p4_media_buffer *buf, size_t size,
			       bool cpu_map)
{
	struct page *first;
	unsigned int nr, order, i;
	int ret;

	if (!size || size > P4_MMU_LINEAR_SIZE || buf->first)
		return -EINVAL;

	nr = DIV_ROUND_UP(size, PAGE_SIZE);
	order = get_order(size);
	/*
	 * TRM ch.9 MSPI0 MMU: prefer HighMem when the split linear/HighMem
	 * layout is active so media buffers do not starve LowMem. When all
	 * PSRAM is mapped linearly (totalhigh_pages() == 0), allow contiguous
	 * ZONE_NORMAL pages for direct linear scanout.
	 */
	first = alloc_pages(GFP_USER | __GFP_HIGHMEM | __GFP_NOWARN, order);
	if (!first)
		return -ENOMEM;
	if (!PageHighMem(first) && totalhigh_pages()) {
		__free_pages(first, order);
		return -ENOMEM;
	}

	if (order)
		split_page(first, order);
	for (i = nr; i < (1U << order); i++)
		__free_page(pfn_to_page(page_to_pfn(first) + i));

	buf->first = first;
	buf->phys = page_to_phys(first);
	buf->size = (size_t)nr << PAGE_SHIFT;
	atomic_add(nr, &p4_media_live_pages);
	if (cpu_map) {
		ret = esp32p4_media_buffer_vmap(buf);
		if (ret) {
			esp32p4_media_buffer_free(buf);
			return ret;
		}
	}
	return 0;
}
EXPORT_SYMBOL_GPL(esp32p4_media_buffer_alloc);

void esp32p4_media_buffer_free(struct esp32p4_media_buffer *buf)
{
	unsigned int i;

	if (!buf->first)
		return;
	esp32p4_media_buffer_vunmap(buf);
	for (i = 0; i < buf->size >> PAGE_SHIFT; i++)
		__free_page(pfn_to_page(page_to_pfn(buf->first) + i));
	atomic_sub(buf->size >> PAGE_SHIFT, &p4_media_live_pages);
	*buf = (struct esp32p4_media_buffer){};
}
EXPORT_SYMBOL_GPL(esp32p4_media_buffer_free);

static void p4_revoke_local_locked(unsigned int cpu);
static bool p4_cpu_grants_slot_locked(unsigned int cpu, unsigned int slot);
static void p4_request_quiesce_locked(unsigned int cpu);
static int p4_wait_for_quiesce(unsigned int cpu);

int esp32p4_mmu_map_media(phys_addr_t base, size_t size)
{
	unsigned long flags;
	u32 slot, first, end;
	unsigned int cpu, peer;
	int ret = 0;

	if (!esp32p4_mmu_media_is_high(base, size))
		return -EINVAL;

	first = (base - P4_MMU_PSRAM_BASE) >> PAGE_SHIFT;
	end = first + (size >> PAGE_SHIFT);
retry:
	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	cpu = smp_processor_id();
	for_each_online_cpu(peer) {
		if (p4_cpus[peer].trusted_wide) {
			if (peer == cpu) {
				p4_revoke_local_locked(peer);
			} else {
				p4_request_quiesce_locked(peer);
				raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
				ret = p4_wait_for_quiesce(peer);
				if (ret)
					return ret;
				goto retry;
			}
		}
	}
	for (slot = first; slot < end; slot++) {
		if (p4_hw_mmu_read_slot(slot) & P4_MMU_VALID_BIT) {
			ret = -EBUSY;
			goto out;
		}
	}
	for (slot = first; slot < end; slot++)
		p4_hw_mmu_write_slot(slot, slot);

	ret = esp32p4_vm_cache_invalidate(base, size);
	if (ret) {
		p4_hw_mmu_abort_new_locked(first, end, base, ret);
		goto out;
	}
	if (first >= P4_MMU_USER_SLOT_BASE &&
	    end - P4_MMU_USER_SLOT_BASE <= P4_MMU_USER_SLOTS) {
		bitmap_set(p4_media_active_bm, first - P4_MMU_USER_SLOT_BASE,
			   end - first);
		p4_hw_gen_bump_all();
	}
out:
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(esp32p4_mmu_map_media);

void esp32p4_mmu_unmap_media(phys_addr_t base, size_t size)
{
	unsigned long flags;
	u32 slot, first, end;
	int ret;

	if (WARN_ON_ONCE(!esp32p4_mmu_media_is_high(base, size)))
		return;

	/* The pixels are disposable. Do not write stale CPU lines over DMA. */
	first = (base - P4_MMU_PSRAM_BASE) >> PAGE_SHIFT;
	end = first + (size >> PAGE_SHIFT);
	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	ret = esp32p4_vm_cache_invalidate(base, size);
	if (ret)
		panic("esp32p4-mmu: media alias cache invalidate failed: %d", ret);
	for (slot = first; slot < end; slot++)
		p4_hw_mmu_clear_slot(slot);
	if (first >= P4_MMU_USER_SLOT_BASE &&
	    end - P4_MMU_USER_SLOT_BASE <= P4_MMU_USER_SLOTS) {
		bitmap_clear(p4_media_active_bm, first - P4_MMU_USER_SLOT_BASE,
			     end - first);
		p4_hw_gen_bump_all();
	}
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
}
EXPORT_SYMBOL_GPL(esp32p4_mmu_unmap_media);

static bool p4_slot_matches_locked(u32 slot, u16 phys_page)
{
	return test_bit(slot, p4_hw_installed_bm) &&
	       p4_hw_installed_phys[slot] == phys_page;
}

static bool p4_slot_matches_perms_locked(u32 slot, u16 phys_page, u8 perms)
{
	if (!p4_slot_matches_locked(slot, phys_page))
		return false;
	if ((perms & P4_PMP_W) && !test_bit(slot, p4_hw_installed_writable))
		return false;
	return true;
}

static bool p4_phys_has_other_alias_locked(u16 phys_page, u32 skip_slot)
{
	u16 cnt;

	if (phys_page >= P4_MMU_LINEAR_SLOTS)
		return true;
	cnt = p4_phys_alias_cnt[phys_page];
	if (cnt == 0)
		return false;
	if (cnt == 1 && skip_slot < P4_MMU_USER_SLOTS &&
	    p4_slot_matches_locked(skip_slot, phys_page))
		return false;
	return true;
}

static unsigned int p4_find_any_alias_locked(u16 phys_page, u32 skip_slot)
{
	unsigned int slot;

	lockdep_assert_held(&p4_hw_lock);
	if (!p4_phys_has_other_alias_locked(phys_page, skip_slot))
		return P4_MMU_USER_SLOTS;
	for_each_set_bit(slot, p4_hw_installed_bm, P4_MMU_USER_SLOTS)
		if (slot != skip_slot && p4_hw_installed_phys[slot] == phys_page)
			return slot;
	return P4_MMU_USER_SLOTS;
}

static unsigned int p4_find_writable_alias_locked(u16 phys_page, u32 skip_slot)
{
	unsigned int slot;

	lockdep_assert_held(&p4_hw_lock);
	if (!p4_phys_has_other_alias_locked(phys_page, skip_slot))
		return P4_MMU_USER_SLOTS;
	for_each_set_bit(slot, p4_hw_installed_bm, P4_MMU_USER_SLOTS)
		if (slot != skip_slot &&
		    p4_hw_installed_phys[slot] == phys_page &&
		    test_bit(slot, p4_hw_installed_writable))
			return slot;
	return P4_MMU_USER_SLOTS;
}

static struct page *p4_resident_page(u16 phys_page)
{
	return pfn_to_page(PFN_DOWN(P4_MMU_PSRAM_BASE) + phys_page);
}

enum p4_retire_sample_step {
	P4_RETIRE_PEER_HELD,
	P4_RETIRE_PEER_REVOKED,
	P4_RETIRE_CACHE_BEGIN,
	P4_RETIRE_CACHE_END,
	P4_RETIRE_TABLE_RETIRED,
	P4_ADMISSION_REQUESTED,
	P4_ADMISSION_ACKNOWLEDGED,
	P4_RETIRE_NR_STEPS,
};

struct p4_retire_point {
	u32 order;
	u32 hart_seq;
	u32 fifo;
	unsigned int hart;
	int result;
};

struct p4_retire_sample {
	struct p4_retire_point step[P4_RETIRE_NR_STEPS];
	u32 slot;
	u16 frame;
	unsigned int peer;
};

/*
 * First observed ordinary slot retirements with and without a remote grant.
 * p4_hw_lock serializes the snapshots and the driver state they describe.
 * The FIFO flags belong to the whole MSPI0 interface, not to this slot or
 * hart; they are observations, never a wait condition or permission check.
 */
static struct p4_retire_sample p4_retire_local, p4_retire_peer, p4_admission_peer;
static u32 p4_retire_order;
static DEFINE_PER_CPU(u32, p4_retire_hart_seq);

static void p4_retire_mark_locked(struct p4_retire_sample *sample,
				  enum p4_retire_sample_step step, int result)
{
	struct p4_retire_point *p = &sample->step[step];

	lockdep_assert_held(&p4_hw_lock);
	if (p->order)
		return;

	p->hart = smp_processor_id();
	p->hart_seq = this_cpu_inc_return(p4_retire_hart_seq);
	p->order = ++p4_retire_order;
	p->fifo = readl(P4_MSPI0_AXI_STATE) &
		  (P4_MSPI0_SPI_AXI_IDLE | P4_MSPI0_AXI_AFIFO_IDLE);
	p->result = result;
}

static void p4_retire_peer_held_locked(u32 slot, u16 frame, unsigned int peer)
{
	if (likely(p4_retire_peer.step[P4_RETIRE_PEER_HELD].order))
		return;

	p4_retire_peer.slot = slot;
	p4_retire_peer.frame = frame;
	p4_retire_peer.peer = peer;
	p4_retire_mark_locked(&p4_retire_peer, P4_RETIRE_PEER_HELD, 0);
}

static bool p4_retire_sample_matches(const struct p4_retire_sample *sample,
				      u32 slot, u16 frame)
{
	return sample->step[P4_RETIRE_PEER_HELD].order &&
	       !sample->step[P4_RETIRE_CACHE_END].order &&
	       sample->slot == slot && sample->frame == frame;
}

static __p4_sram_text void p4_pmac_trusted_clear_local_if_denied(unsigned int cpu, u32 slot)
{
	if (slot < P4_MMU_USER_SLOTS &&
	    (test_bit(slot, p4_cpus[cpu].pmac_trusted_deny) ||
	     test_bit(slot, p4_cpus[cpu].pmac_trusted_ro))) {
		p4_revoke_local_locked(cpu);
		asm volatile("fence iorw, iorw" ::: "memory");
	}
}

static int p4_hw_user_unmap_locked_impl(u32 slot, bool skip_local_revoke)
{
	u32 va = P4_MMU_USER_START + (slot << PAGE_SHIFT);
	unsigned int cpu = smp_processor_id(), peer;
	struct p4_retire_sample *sample = NULL;
	u16 phys_page;
	int ret;

	if (!test_bit(slot, p4_hw_installed_bm))
		return 0;
	phys_page = p4_hw_installed_phys[slot];
	for_each_online_cpu(peer) {
		if (peer == cpu || !p4_cpu_grants_slot_locked(peer, slot))
			continue;
		p4_retire_peer_held_locked(slot, phys_page, peer);
		/* A retiring context can still have live PMP entries until its IPI. */
		if (!p4_cpu_has_grants_locked(peer))
			atomic_inc(&st_retiring_alias_waits);
		p4_request_quiesce_locked(peer);
		return -EAGAIN;
	}
	if (!skip_local_revoke && p4_cpu_grants_slot_locked(cpu, slot)) {
		p4_revoke_local_locked(cpu);
		asm volatile("fence.i" ::: "memory");
	}
	if (unlikely(p4_retire_sample_matches(&p4_retire_peer, slot, phys_page)))
		sample = &p4_retire_peer;
	else if (unlikely(!p4_retire_local.step[P4_RETIRE_CACHE_BEGIN].order))
		sample = &p4_retire_local;
	if (sample)
		p4_retire_mark_locked(sample, P4_RETIRE_CACHE_BEGIN, 0);
	p4_pmac_trusted_clear_local_if_denied(cpu, slot);
	/* Finish D writeback and both I banks with the old VA still valid. */
	ret = p4_cache_wb_inval_va_mode(va, PAGE_SIZE, true);
	if (sample)
		p4_retire_mark_locked(sample, P4_RETIRE_CACHE_END, ret);
	if (ret)
		return ret;
	p4_hw_mmu_clear_slot(P4_MMU_USER_SLOT_BASE + slot);
	if (sample)
		p4_retire_mark_locked(sample, P4_RETIRE_TABLE_RETIRED, 0);
	p4_eff_perm_ctx = NULL;
	__clear_bit(slot, p4_hw_installed_bm);
	__clear_bit(slot, p4_hw_installed_writable);
	p4_hw_gen_bump_slot(slot);
	if (phys_page < P4_MMU_LINEAR_SLOTS && p4_phys_alias_cnt[phys_page]) {
		p4_phys_alias_cnt[phys_page]--;
		if (!p4_phys_alias_cnt[phys_page])
			clear_bit(phys_page, p4_phys_linear_clean_bm);
	}
	if (test_and_clear_bit(slot, p4_hw_installed_pinned))
		put_page(p4_resident_page(phys_page));
	return 0;
}

static int p4_hw_user_unmap_locked(u32 slot)
{
	return p4_hw_user_unmap_locked_impl(slot, false);
}

static bool p4_pmac_gap_slot_held(u32 slot)
{
	unsigned int cpu;

	lockdep_assert_held(&p4_hw_lock);
	for_each_online_cpu(cpu)
		if (p4_pmac_gap_contains(&p4_cpus[cpu], slot))
			return true;
	return false;
}

static bool p4_slot_would_expose_peer_locked(unsigned int local_cpu, u32 slot,
					     const struct esp32p4_mmu_ctx *owner_ctx,
					     bool writable, u8 new_perms)
{
	unsigned int c;

	lockdep_assert_held(&p4_hw_lock);
	for_each_online_cpu(c) {
		bool compat;

		if (c == local_cpu || !p4_trusted_covers(&p4_cpus[c], slot))
			continue;
		compat = owner_ctx && p4_cpus[c].admitted_ctx == owner_ctx &&
			 (writable || test_bit(slot, p4_cpus[c].trusted_ro));
		if (!compat)
			return true;
	}
	return false;
}

/*
 * Ensure no active wide PMP umbrella on any hart exposes a newly installed or
 * upgraded slot before MSPI0 MMU hardware writes complete.
 */
static int p4_slot_exposed_locked(unsigned int local_cpu, u32 slot,
				  const struct esp32p4_mmu_ctx *owner_ctx,
				  bool writable, u8 new_perms)
{
	unsigned int c;

	lockdep_assert_held(&p4_hw_lock);
	for_each_online_cpu(c) {
		bool compat;

		if (c == local_cpu || !p4_trusted_covers(&p4_cpus[c], slot))
			continue;
		compat = owner_ctx && p4_cpus[c].admitted_ctx == owner_ctx &&
			 (writable || test_bit(slot, p4_cpus[c].trusted_ro));
		if (compat)
			continue;
		if (c != local_cpu) {
			p4_request_quiesce_locked(c);
			return -EAGAIN;
		}
		p4_revoke_local_locked(local_cpu);
		asm volatile("fence.i" ::: "memory");
	}
	return 0;
}

static int p4_hw_user_map_impl_locked(u32 slot, u16 phys_page, bool writable,
				      const struct esp32p4_mmu_ctx *owner_ctx,
				      u8 new_perms)
{
	u32 hw_slot = P4_MMU_USER_SLOT_BASE + slot;
	u32 va = P4_MMU_USER_START + (slot << PAGE_SHIFT);
	u32 linear = P4_MMU_PSRAM_BASE + ((u32)phys_page << PAGE_SHIFT);
	struct page *page = p4_resident_page(phys_page);
	bool already_mapped;
	bool had_ro_alias = false;
	bool pinned = false;
	unsigned int s;
	int ret;

	if (WARN_ON_ONCE(slot >= P4_MMU_USER_SLOTS || test_bit(slot, p4_kernel_va_bm)))
		return -EFAULT;
	if (p4_pmac_gap_slot_held(slot))
		return -EAGAIN;
	p4_pmac_trusted_clear_local_if_denied(smp_processor_id(), slot);
	already_mapped = p4_slot_matches_locked(slot, phys_page);
	if (already_mapped && (!writable || test_bit(slot, p4_hw_installed_writable)))
		return 0;

	ret = p4_slot_exposed_locked(smp_processor_id(), slot, owner_ctx,
				     writable, new_perms);
	if (ret)
		return ret;

	/* Keep the backing frame alive through an IRQ-off deferred unmap. */
	if (!already_mapped) {
		if (get_page_unless_zero(&page_folio(page)->page)) {
			pinned = true;
		} else if (owner_ctx &&
			   !test_bit(slot, owner_ctx->trusted_user_bm)) {
			/*
			 * Non-compound tail pages from dma_alloc_noncontiguous()
			 * mapped with remap_pfn_range()/pte_special have refcount 0;
			 * their lifetime is owned by the VMA/driver. Do not pin or
			 * call put_page() on unmap.
			 */
			pinned = false;
		} else {
			return -EAGAIN;
		}
	}

	/*
	 * TRM ch.9.3.3.1-3 System and Memory — External Memory Address Mapping
	 * and Cache Operations (Write-back, Manual-Invalidate): allow multiple
	 * read-only user aliases simultaneously (e.g., PIE .text/.rodata across
	 * harts), while enforcing single-writer exclusivity by flushing and
	 * evicting conflicting aliases whenever a writable mapping is installed
	 * or an existing writable alias is superseded.
	 */
	if (p4_phys_has_other_alias_locked(phys_page, slot)) {
		for_each_set_bit(s, p4_hw_installed_bm, P4_MMU_USER_SLOTS) {
			if (s == slot || p4_hw_installed_phys[s] != phys_page)
				continue;
			if (writable || test_bit(s, p4_hw_installed_writable)) {
				ret = p4_hw_user_unmap_locked(s);
				if (ret)
					goto put;
			} else {
				had_ro_alias = true;
			}
		}
	}

	if (already_mapped) {
		/* Upgrading an existing RO slot to writable after alias eviction. */
		ret = p4_sync_linear_page(linear);
		if (ret)
			goto put;
		if (phys_page < P4_MMU_LINEAR_SLOTS)
			set_bit(phys_page, p4_phys_linear_clean_bm);
		atomic_inc(&st_cache_attempts);
		ret = esp32p4_vm_cache_invalidate_remap(va, PAGE_SIZE);
		if (ret) {
			atomic_inc(&st_cache_errors);
			goto put;
		}
		atomic_inc(&st_cache_ok);
		p4_eff_perm_ctx = NULL;
		__set_bit(slot, p4_hw_installed_writable);
		p4_hw_gen_bump_slot(slot);
		return 0;
	}

	if (!writable && phys_page < P4_MMU_LINEAR_SLOTS &&
	    p4_phys_alias_cnt[phys_page] > 0 &&
	    test_bit(phys_page, p4_phys_linear_clean_bm)) {
		atomic_inc(&st_linear_clean_skips);
	} else {
		ret = p4_sync_linear_page(linear);
		if (ret)
			goto put;
		if (phys_page < P4_MMU_LINEAR_SLOTS)
			set_bit(phys_page, p4_phys_linear_clean_bm);
	}
	ret = p4_hw_user_unmap_locked(slot);
	if (ret)
		goto put;

	p4_hw_mmu_write_slot(hw_slot, phys_page);
	atomic_inc(&st_cache_attempts);
	ret = esp32p4_vm_cache_invalidate_remap(va, PAGE_SIZE);
	if (ret) {
		atomic_inc(&st_cache_errors);
		p4_hw_mmu_abort_new_locked(hw_slot, hw_slot + 1, va, ret);
		goto put;
	}
	atomic_inc(&st_cache_ok);
	p4_hw_installed_phys[slot] = phys_page;
	p4_eff_perm_ctx = NULL;
	__set_bit(slot, p4_hw_installed_bm);
	__assign_bit(slot, p4_hw_installed_pinned, pinned);
	p4_hw_gen_bump_slot(slot);
	if (phys_page < P4_MMU_LINEAR_SLOTS)
		p4_phys_alias_cnt[phys_page]++;
	if (writable)
		__set_bit(slot, p4_hw_installed_writable);
	else
		__clear_bit(slot, p4_hw_installed_writable);
	if (!writable && had_ro_alias)
		atomic_inc(&st_ro_alias_shares);
	return 0;
put:
	if (!already_mapped && pinned)
		put_page(page);
	return ret;
}

static int p4_hw_user_map_locked(u32 slot, u16 phys_page, bool writable,
				 const struct esp32p4_mmu_ctx *owner_ctx,
				 u8 new_perms)
{
	return p4_hw_user_map_impl_locked(slot, phys_page, writable,
					  owner_ctx, new_perms);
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

static inline bool p4_write_claim_blocks_slot_locked(u16 phys_page, u32 slot)
{
	lockdep_assert_held(&p4_hw_lock);
	if (!ktime_to_ns(p4_write_claim_until))
		return false;
	if (p4_write_claim_phys != phys_page || p4_write_claim_slot == slot)
		return false;
	if (ktime_after(ktime_get(), p4_write_claim_until)) {
		p4_write_claim_until = 0;
		return false;
	}
	return true;
}

/*
 * DMA has updated a read-only media buffer. Invalidate its kernel mapping
 * (if mapped) and installed user aliases without writing stale data back.
 */
static int p4_invalidate_media_aliases(phys_addr_t base, size_t size,
				       unsigned long kernel_va)
{
	unsigned long flags;
	unsigned int slot, first, end;
	int ret = 0;

	first = (base - P4_MMU_PSRAM_BASE) >> PAGE_SHIFT;
	end = first + (size >> PAGE_SHIFT);

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	if (kernel_va) {
		ret = esp32p4_vm_cache_invalidate(kernel_va, size);
		if (ret)
			goto out;
	}
	for_each_set_bit(slot, p4_hw_installed_bm, P4_MMU_USER_SLOTS) {
		unsigned int page = p4_hw_installed_phys[slot];

		if (page < first || page >= end)
			continue;
		if (WARN_ON_ONCE(test_bit(slot, p4_hw_installed_writable))) {
			ret = -EPERM;
			break;
		}
		ret = esp32p4_vm_cache_invalidate(P4_MMU_USER_START +
						  (slot << PAGE_SHIFT), PAGE_SIZE);
		if (ret)
			break;
	}
out:
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	return ret;
}

int esp32p4_mmu_invalidate_media(phys_addr_t base, size_t size)
{
	if (!esp32p4_mmu_media_is_high(base, size))
		return -EINVAL;
	return p4_invalidate_media_aliases(base, size, base);
}
EXPORT_SYMBOL_GPL(esp32p4_mmu_invalidate_media);

int esp32p4_media_buffer_invalidate(const struct esp32p4_media_buffer *buf)
{
	if (!buf->first)
		return -EINVAL;
	return p4_invalidate_media_aliases(buf->phys, buf->size,
					  (unsigned long)buf->vaddr);
}
EXPORT_SYMBOL_GPL(esp32p4_media_buffer_invalidate);

int esp32p4_media_buffer_zero(struct esp32p4_media_buffer *buf)
{
	unsigned int i;
	int ret;

	if (!buf->first)
		return -EINVAL;
	if (buf->vaddr) {
		memset(buf->vaddr, 0, buf->size);
		return esp32p4_vm_cache_wb_inval((unsigned long)buf->vaddr,
						buf->size);
	}

	for (i = 0; i < buf->size >> PAGE_SHIFT; i++) {
		void *va = kmap_local_page(pfn_to_page(page_to_pfn(buf->first) + i));

		memset(va, 0, PAGE_SIZE);
		ret = esp32p4_vm_cache_wb_inval((unsigned long)va, PAGE_SIZE);
		kunmap_local(va);
		if (ret)
			return ret;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(esp32p4_media_buffer_zero);

/*
 * Handoff for CPU-mapped, noncoherent DMA buffers in PSRAM. The DMA API
 * covers the physical/linear view; a P4 user remap can have independent
 * cache lines. The caller owns every cache line this range touches and
 * excludes CPU access while the device owns the buffer.
 *
 * Preserve CPU writes before device ownership (also for a partial device
 * write). After DMA only invalidate: writing back a stale CPU line could
 * overwrite newly arrived device data. Keep the slot stable during each
 * page's maintenance, without holding IRQs off for a whole image.
 */
int esp32p4_mmu_sync_dma_aliases(phys_addr_t base, size_t size, bool for_device)
{
	if (!size || base >= P4_MMU_LINEAR_END)
		return 0;
	if (base < P4_MMU_PSRAM_BASE)
		return size <= P4_MMU_PSRAM_BASE - base ? 0 : -EINVAL;
	if (size > P4_MMU_LINEAR_END - base)
		return -EINVAL;

	while (size) {
		unsigned int off = offset_in_page(base);
		size_t len = min_t(size_t, size, PAGE_SIZE - off);
		unsigned int slot;
		unsigned long flags;
		u16 page = (base - P4_MMU_PSRAM_BASE) >> PAGE_SHIFT;
		int ret = 0;

		raw_spin_lock_irqsave(&p4_hw_lock, flags);
		clear_bit(page, p4_phys_linear_clean_bm);
		if (p4_has_linear_page(base)) {
			if (for_device)
				ret = esp32p4_vm_cache_wb_inval(base, len);
			else
				ret = esp32p4_vm_cache_invalidate(base, len);
		}
		if (ret || !p4_phys_alias_cnt[page])
			goto unlock;

		for_each_set_bit(slot, p4_hw_installed_bm, P4_MMU_USER_SLOTS) {
			u32 va;

			if (p4_hw_installed_phys[slot] != page)
				continue;
			va = P4_MMU_USER_START + (slot << PAGE_SHIFT) + off;
			if (for_device && test_bit(slot, p4_hw_installed_writable))
				ret = esp32p4_vm_cache_wb_inval(va, len);
			else
				ret = esp32p4_vm_cache_invalidate(va, len);
			if (ret)
				break;
		}
unlock:
		raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
		if (ret)
			return ret;
		base += len;
		size -= len;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(esp32p4_mmu_sync_dma_aliases);

void esp32p4_mmu_clear_linear_clean(unsigned long pfn)
{
	u16 phys_page;

	if (p4_pfn_to_psram_page(pfn, &phys_page))
		clear_bit(phys_page, p4_phys_linear_clean_bm);
}
EXPORT_SYMBOL(esp32p4_mmu_clear_linear_clean);

void esp32p4_mmu_flush_dcache_folio(unsigned long pfn, unsigned int nr_pages)
{
	unsigned long flags;
	bool need_lock = false;
	unsigned int i, s;

	for (i = 0; i < nr_pages; i++) {
		u16 phys_page;

		if (!p4_pfn_to_psram_page(pfn + i, &phys_page))
			continue;
		clear_bit(phys_page, p4_phys_linear_clean_bm);
		if (READ_ONCE(p4_phys_alias_cnt[phys_page]) > 0)
			need_lock = true;
	}
	smp_mb();
	if (!need_lock) {
		for (i = 0; i < nr_pages; i++) {
			u16 phys_page;

			if (p4_pfn_to_psram_page(pfn + i, &phys_page) &&
			    READ_ONCE(p4_phys_alias_cnt[phys_page]) > 0) {
				need_lock = true;
				break;
			}
		}
	}
	if (!need_lock)
		return;

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	for (i = 0; i < nr_pages; i++) {
		u16 phys_page;
		u32 linear;

		if (!p4_pfn_to_psram_page(pfn + i, &phys_page))
			continue;
		clear_bit(phys_page, p4_phys_linear_clean_bm);
		if (!p4_phys_alias_cnt[phys_page])
			continue;
		atomic_inc(&st_dcache_alias_flushes);
		linear = P4_MMU_PSRAM_BASE + ((u32)phys_page << PAGE_SHIFT);

		for_each_set_bit(s, p4_hw_installed_bm, P4_MMU_USER_SLOTS) {
			if (p4_hw_installed_phys[s] == phys_page &&
			    test_bit(s, p4_hw_installed_writable))
				p4_cache_wb_inval_va(P4_MMU_USER_START +
						     ((u32)s << PAGE_SHIFT),
						     PAGE_SIZE);
		}
		p4_sync_linear_page(linear);
		for_each_set_bit(s, p4_hw_installed_bm, P4_MMU_USER_SLOTS) {
			if (p4_hw_installed_phys[s] == phys_page)
				esp32p4_vm_cache_invalidate(P4_MMU_USER_START +
							    ((u32)s << PAGE_SHIFT),
							    PAGE_SIZE);
		}
	}
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
}
EXPORT_SYMBOL(esp32p4_mmu_flush_dcache_folio);

void esp32p4_mmu_flush_icache_user_page(struct vm_area_struct *vma,
					struct page *pg, unsigned long addr,
					unsigned long len)
{
	phys_addr_t pa;

	if (!vma || !(vma->vm_flags & VM_EXEC))
		return;
	if (pg) {
		esp32p4_mmu_flush_dcache_folio(page_to_pfn(pg), 1);
		pa = page_to_phys(pg);
		if (pa >= ESP32P4_RAM_START &&
		    p4_has_linear_page(pa))
			esp32p4_flush_icache_range((unsigned long)pa,
						   (unsigned long)pa + PAGE_SIZE);
	}
}
EXPORT_SYMBOL(esp32p4_mmu_flush_icache_user_page);

void esp32p4_mmu_sync_user_icache(void)
{
	unsigned long flags;
	unsigned int s;

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	for_each_set_bit(s, p4_hw_installed_bm, P4_MMU_USER_SLOTS) {
		u32 va = P4_MMU_USER_START + (s << PAGE_SHIFT);
		bool wb = test_bit(s, p4_hw_installed_writable);

		if (esp32p4_vm_cache_sync_exec(va, PAGE_SIZE, wb))
			atomic_inc(&st_cache_errors);
	}
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	asm volatile("fence.i" ::: "memory");
}
EXPORT_SYMBOL(esp32p4_mmu_sync_user_icache);

static void p4_pmac_gap_release_unused(struct p4_cpu_state *state, unsigned int guard)
{
	const struct p4_pmp_table_state *t = &state->pmp_table;
	const struct p4_pmac_gap_plan *p = &state->pmac_gap[guard];
	u32 first, end, bm;

	lockdep_assert_held(&p4_hw_lock);
	if (!p->nr_holes)
		return;
	first = P4_MMU_USER_START + (p->hole << PAGE_SHIFT);
	end = first + (p->nr_holes << PAGE_SHIFT);
	bm = t->valid_bm;
	while (bm) {
		u32 i = p4_pmp_ctz32(bm);

		bm &= ~(1U << i);
		if (t->base[i] < end && t->base[i] + t->size[i] > first)
			return;
	}
	/*
	 * The software table describes the completed hardware update.
	 * Do not keep a deny slot after the last enclosing grant is gone.
	 */
	p4_pmac_gap_clear(state, guard);
	atomic_inc(&p4_pmac_gap_releases);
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
	unsigned int fixed = state->trusted_guards;
	u32 cm;

	lockdep_assert_held(&p4_hw_lock);
	/* Any PSRAM range must be resolved by the fixed plan or by fallback. */
	if (state->trusted_wide &&
	    range->base >= P4_MMU_USER_START && range->base < P4_MMU_USER_END) {
		atomic_inc(&p4_trusted_psram_dyn_attempts);
		return false;
	}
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
			p4_pmp_clear_slot(state->pmp_slots[fixed + k]);
		}
		p4_pmp_set(state->pmp_slots[fixed + plan.target_idx],
			   p4_pmp_napot_addr(range->base, range->size),
			   P4_PMP_A_NAPOT | range->perms);
		if (plan.evicted || plan.consolidated)
			for (unsigned int i = 0; i < P4_PMAC_GAP_NR; i++)
				p4_pmac_gap_release_unused(state, i);
		st_pmp_grants_programmed++;
		if (range->order <= P4_PMP_MAX_ORDER)
			st_pmp_order_hist[range->order]++;
		if (is_refill)
			asm volatile("fence iorw, iorw" ::: "memory");
	}

	if (is_refill) {
		u32 dt = (u32)csr_read(CSR_CYCLE) - t0_cycle;
		bool is_xip = range->base >= P4_MMU_FLASH_XIP_START &&
			      range->base < P4_MMU_FLASH_XIP_END;

		if (!plan.already_exact) {
			atomic_inc(&st_pmp_refills);
			if (is_xip) {
				atomic_inc(&st_pmp_xip_refills);
				if (state->trusted_wide)
					atomic_inc(&st_pmp_xip_full_refills);
			} else {
				atomic_inc(&st_pmp_psram_refills);
				if (state->trusted_wide)
					atomic_inc(&st_pmp_psram_full_refills);
			}
			st_pmp_refill_pages += range->nr_slots;
		}
		if (plan.consolidated) {
			st_pmp_consolidations++;
			st_pmp_freed_slots += plan.freed_slots;
		}
		if (plan.evicted) {
			st_pmp_evictions++;
			if (is_xip) {
				st_pmp_xip_evictions++;
				if (state->trusted_wide)
					st_pmp_xip_full_evictions++;
			} else {
				st_pmp_psram_evictions++;
				if (state->trusted_wide)
					st_pmp_psram_full_evictions++;
			}
			st_pmp_evicted_pages += plan.evicted_pages;
		}
		if (is_xip) {
			u32 xip_used = 0, bm = state->pmp_table.valid_bm;

			while (bm) {
				u32 idx = p4_pmp_ctz32(bm);

				bm &= ~(1U << idx);
				if (state->pmp_table.base[idx] >= P4_MMU_FLASH_XIP_START &&
				    state->pmp_table.base[idx] < P4_MMU_FLASH_XIP_END)
					xip_used++;
			}
			p4_trusted_peak_xip_slots = max(p4_trusted_peak_xip_slots, xip_used);
		}
		st_pmp_refill_cycles_total += dt;
		if (dt > st_pmp_refill_cycles_max)
			st_pmp_refill_cycles_max = dt;
	}
	return !plan.already_exact;
}

static bool p4_pmp_addr_covered_locked(const struct p4_pmp_table_state *t,
				       u32 ap_base, u32 uslot, u32 *next_slot)
{
	u32 va = ap_base + (uslot << PAGE_SHIFT);
	u32 bm = t->valid_bm;

	while (bm) {
		u32 i = p4_pmp_ctz32(bm);

		bm &= ~(1U << i);
		if (p4_pmp_addr_in_range(va, t->base[i], t->size[i])) {
			if (next_slot && t->base[i] >= ap_base)
				*next_slot = ((t->base[i] - ap_base) +
					      t->size[i]) >> PAGE_SHIFT;
			return true;
		}
	}
	return false;
}

static bool p4_pmp_slot_covered_locked(const struct p4_pmp_table_state *t,
				       u32 uslot, u32 *next_slot)
{
	return p4_pmp_addr_covered_locked(t, P4_MMU_USER_START, uslot, next_slot);
}

static inline u8 p4_pmp_addr_perms_locked(const struct p4_pmp_table_state *t,
					   u32 ap_base, u32 uslot)
{
	u32 va = ap_base + (uslot << PAGE_SHIFT);
	u32 bm = t->valid_bm;

	while (bm) {
		u32 i = p4_pmp_ctz32(bm);

		bm &= ~(1U << i);
		if (p4_pmp_addr_in_range(va, t->base[i], t->size[i]))
			return t->perms[i];
	}
	return 0;
}

static inline u8 p4_pmp_slot_perms_locked(const struct p4_pmp_table_state *t,
					   u32 uslot)
{
	const struct p4_cpu_state *state = container_of(t, struct p4_cpu_state, pmp_table);

	u8 perms = p4_pmp_addr_perms_locked(t, P4_MMU_USER_START, uslot);

	if (p4_trusted_covers(state, uslot))
		perms = (P4_PMP_R | P4_PMP_X) |
			(test_bit(uslot, state->trusted_ro) ? 0 : P4_PMP_W);
	for (unsigned int i = 0; i < P4_PMAC_GAP_NR; i++) {
		const struct p4_pmac_gap_plan *p = &state->pmac_gap[i];

		if (uslot >= p->hole && uslot - p->hole < p->nr_holes)
			perms &= p->readonly ? P4_PMP_R : 0;
	}
	return perms;
}

static const struct p4_pmp_perm_map *
p4_pmp_effective_map_locked(struct esp32p4_mmu_ctx *ctx)
{
	u32 w, s;

	lockdep_assert_held(&p4_hw_lock);
	lockdep_assert_held(&ctx->lock);
	if (ctx == p4_eff_perm_ctx && ctx->effective_map_valid) {
		p4_eff_perm_hits++;
		return &p4_eff_perm_map;
	}
	p4_eff_perm_map = ctx->perm_map;
	for (w = 0; w < P4_PMP_WORDS; w++)
		p4_eff_perm_map.present[w] &= ((const u32 *)p4_hw_installed_bm)[w];

	s = 0;
	while ((s = find_next_bit((const unsigned long *)p4_eff_perm_map.present,
				  P4_MMU_USER_SLOTS, s)) < P4_MMU_USER_SLOTS) {
		u8 perms = p4_pmp_perm_map_get(&ctx->perm_map, s);

		if (!perms || !p4_slot_matches_perms_locked(s, ctx->slot_phys[s], perms))
			p4_pmp_perm_map_set(&p4_eff_perm_map, s, false, 0);
		s++;
	}
	p4_eff_perm_misses++;
	ctx->effective_map_valid = true;
	p4_eff_perm_ctx = ctx;
	return &p4_eff_perm_map;
}

/*
 * Plan candidate PSRAM grants with naturally aligned deny subranges.
 * A nonresident but authorized page, a peer's installed mapping, or a
 * kernel-reserved VA cannot be treated as an empty guard. The caller
 * installs a plan only on a hart with verified PMAC priority.
 */
static unsigned int p4_pmac_psram_gap_plan(
			const struct esp32p4_mmu_ctx *ctx,
			const struct p4_pmp_perm_map *map, u32 slot,
			struct p4_pmac_gap_plan *plan, u8 wanted)
{
	const u32 base = P4_MMU_USER_START >> PAGE_SHIFT;
	u32 n, best = 0;

	if (slot >= P4_MMU_USER_SLOTS ||
	    p4_pmp_perm_map_get(map, slot) != wanted)
		return 0;

	for (n = 2; n <= 64; n <<= 1) {
		u32 abs_base = (base + slot) & ~(n - 1);
		u32 first, end, i, hole = 0, hole_n = 0, grants = 0;

		if (abs_base < base)
			continue;
		first = abs_base - base;
		end = first + n;
		if (end > P4_MMU_USER_SLOTS)
			continue;
		for (i = first; i < end; i++) {
			if (p4_pmp_perm_map_get(map, i) == wanted)
				continue;
			if (p4_pmp_perm_map_test(&ctx->perm_map, i) ||
			    test_bit(i, p4_hw_installed_bm) ||
			    test_bit(i, p4_kernel_va_bm) ||
			    (hole_n && i != hole + hole_n))
				break;
			if (!hole_n)
				hole = i;
			hole_n++;
		}
		if (i != end || !is_power_of_2(hole_n) ||
		    !IS_ALIGNED(base + hole, hole_n))
			continue;

		for (i = first; i < end;) {
			struct p4_pmp_range r;

			if (i == hole) {
				i += hole_n;
				continue;
			}
			if (!p4_pmp_select_range(map, P4_MMU_USER_START,
						 P4_MMU_USER_SLOTS, PAGE_SHIFT, i, &r) ||
			    r.start_slot != i || r.nr_slots > end - i)
				break;
			grants++;
			i += r.nr_slots;
		}
		if (i == end && grants > 1 && grants - 1 > best) {
			best = grants - 1;
			if (plan) {
				plan->grant = (struct p4_pmp_range) {
					.start_slot = first, .nr_slots = n,
					.base = abs_base << PAGE_SHIFT,
					.size = n << PAGE_SHIFT,
					.order = ilog2(n), .perms = wanted,
				};
				plan->hole = hole;
				plan->nr_holes = hole_n;
				plan->readonly = false;
			}
		}
	}
	return best;
}

/*
 * Fixed Flash CPU-address descriptor supplied at boot as base,ro_size,total_size.
 * TRM v1.3 1.10.2: locked R PMA caps an aligned R prefix of an aligned
 * RX PMP grant. PTEs continue to authorize every page of the complete grant.
 * No PMA CSR is read on the refill path.
 */
#define P4_XIP_PMAC_CFG 0xbc2
#define P4_XIP_PMAC_ADDR 0xbd2
#define P4_XIP_RO_LOCKED 0xe0000011U

static u32 p4_xip_cap_base __ro_after_init;
static u32 p4_xip_cap_size __ro_after_init;
static u32 p4_xip_grant_size __ro_after_init;
static bool p4_xip_full_merge;
static unsigned long p4_xip_verified_harts __ro_after_init;
static u64 p4_xip_cap_checks, p4_xip_cap_hits;
static bool p4_xip_test_merge;

static bool p4_xip_local_cap(void)
{
	return p4_xip_cap_size &&
	       csr_read(P4_XIP_PMAC_CFG) == P4_XIP_RO_LOCKED &&
	       csr_read(P4_XIP_PMAC_ADDR) ==
			p4_pmp_napot_addr(p4_xip_cap_base, p4_xip_cap_size);
}

static bool p4_pmp_select_xip_range(struct esp32p4_mmu_ctx *ctx,
				   u32 slot, struct p4_pmp_range *range)
{
	u32 first = (p4_xip_cap_base - P4_MMU_FLASH_XIP_START) >> PAGE_SHIFT;
	u32 pages = p4_xip_grant_size >> PAGE_SHIFT;
	u32 ro_pages = p4_xip_cap_size >> PAGE_SHIFT;
	u32 grant_pages = READ_ONCE(p4_xip_full_merge) ? pages : min(pages, 2 * ro_pages);
	u32 i;

	lockdep_assert_held(&ctx->lock);
	lockdep_assert_held(&p4_hw_lock);
	if (!READ_ONCE(p4_xip_test_merge) || !pages ||
	    !test_bit(smp_processor_id(), &p4_xip_verified_harts) ||
	    slot < first || slot - first >= grant_pages)
		goto ordinary;
	if (!ctx->xip_cap_cached) {
		p4_xip_cap_checks++;
		ctx->xip_cap_allowed = true;
		for (i = 0; i < pages; i++) {
			u8 want = i < ro_pages ? P4_PMP_R : P4_PMP_R | P4_PMP_X;

			if (p4_pmp_perm_map_get(&ctx->xip_perm_map, first + i) != want) {
				ctx->xip_cap_allowed = false;
				break;
			}
		}
		ctx->xip_cap_cached = true;
	}
	if (!ctx->xip_cap_allowed)
		goto ordinary;
	p4_xip_cap_hits++;
	*range = (struct p4_pmp_range) {
		.start_slot = first, .nr_slots = grant_pages,
		.base = p4_xip_cap_base, .size = grant_pages << PAGE_SHIFT,
		.order = ilog2(grant_pages), .perms = P4_PMP_R | P4_PMP_X,
	};
	return true;
ordinary:
	return p4_pmp_select_range(&ctx->xip_perm_map, P4_MMU_FLASH_XIP_START,
				   P4_MMU_FLASH_XIP_SLOTS, PAGE_SHIFT, slot, range);
}

static bool p4_trusted_fault_path_ready(void)
{
	/* Packed mapped-only trusted RWX leaves unmapped holes outside PMP. */
	return true;
}

/*
 * COW-only trusted mode: a fixed RWX TOR base covers [P4_MMU_USER_START, P4_MMU_USER_END).
 * Empty slots are guarded by invalid (zero) MSPI0 MMU entries, kernel scratch/
 * pkmap/kmap live in [0x4bc00000, 0x4c000000), and active media reservations
 * receive an explicit TOR deny boundary. Dynamic PSRAM PMP write-guards (R|X)
 * are installed only for COW-eligible pages (zero page, file cache, and
 * non-exclusive shared anon pages) and are never evicted while the wide RWX
 * base is active.
 */
/* Scratch, used only with p4_hw_lock held. */
static const struct p4_pmp_perm_map p4_trusted_empty_map;
static struct p4_trusted_entry p4_trusted_plan[P4_PMP_DYN_MAX + P4_PMAC_MAX_SLOTS];
static struct p4_trusted_entry p4_trusted_pmp_plan[P4_PMP_DYN_MAX];
static struct p4_pmac_entry p4_trusted_pmac_plan[P4_PMAC_MAX_SLOTS];
static DECLARE_BITMAP(p4_t_valid, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_cow, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_cow_file, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_cow_zero, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_cow_anon, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_cow_other, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_media_deny, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_foreign, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_pmac_deny, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_pmac_ro, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_demand_holes, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_guard_union, P4_MMU_USER_SLOT_CAP);
static DECLARE_BITMAP(p4_t_work_dirty, P4_MMU_USER_SLOT_CAP);

/*
 * Active-window (14-word) bitmap engine accelerated with RISC-V Zbb
 * bit-manipulation instructions (ctz, clz, cpop, andn) on Rev3+ silicon,
 * with fast word-level fallback on Rev1.3 silicon.
 */
static __always_inline u32 p4_ctz32(u32 x)
{
	if (p4_has_zbb) {
		u32 r;
		asm(".option push\n\t.option arch, +zbb\n\tctz %0, %1\n\t.option pop"
		    : "=r"(r) : "r"(x));
		return r;
	}
	return __ffs(x);
}

static __always_inline u32 p4_clz32(u32 x)
{
	if (p4_has_zbb) {
		u32 r;
		asm(".option push\n\t.option arch, +zbb\n\tclz %0, %1\n\t.option pop"
		    : "=r"(r) : "r"(x));
		return r;
	}
	return 31U - __fls(x);
}

static __always_inline u32 p4_cpop32(u32 x)
{
	if (p4_has_zbb) {
		u32 r;
		asm(".option push\n\t.option arch, +zbb\n\tcpop %0, %1\n\t.option pop"
		    : "=r"(r) : "r"(x));
		return r;
	}
	return hweight32(x);
}

static __always_inline u32 p4_andn32(u32 a, u32 b)
{
	if (p4_has_zbb) {
		u32 r;
		asm(".option push\n\t.option arch, +zbb\n\tandn %0, %1, %2\n\t.option pop"
		    : "=r"(r) : "r"(a), "r"(b));
		return r;
	}
	return a & ~b;
}

static __always_inline void p4_tbm_copy(unsigned long *dst, const unsigned long *src)
{
	u32 w, w0 = p4_user_bm_first_word, w1 = p4_user_bm_end_word;
	for (w = w0; w < w1; w++)
		dst[w] = src[w];
}

static __always_inline void p4_tbm_zero(unsigned long *dst)
{
	u32 w, w0 = p4_user_bm_first_word, w1 = p4_user_bm_end_word;
	for (w = w0; w < w1; w++)
		dst[w] = 0;
}

static __always_inline u32 p4_tbm_weight(const unsigned long *src)
{
	u32 w, w0 = p4_user_bm_first_word, w1 = p4_user_bm_end_word, tot = 0;
	for (w = w0; w < w1; w++) {
		u32 v = (u32)src[w];
		if (v)
			tot += p4_cpop32(v);
	}
	return tot;
}

static __p4_sram_text unsigned int p4_tbm_find_last_bit(const unsigned long *bm)
{
	u32 w0 = p4_user_bm_first_word, w = p4_user_bm_end_word;

	while (w > w0) {
		u32 v = (u32)bm[--w];
		if (v)
			return (w << 5) + (31U - (u32)__builtin_clz(v));
	}
	return P4_MMU_USER_SLOTS;
}

static __always_inline void p4_tbm_build_guards(unsigned long *demand_holes,
						unsigned long *guard_union,
						u32 first_valid, u32 last_valid,
						const unsigned long *valid,
						const unsigned long *cow)
{
	u32 w, w0 = p4_user_bm_first_word, w1 = p4_user_bm_end_word;
	u32 fw = first_valid >> 5, lw = (last_valid - 1U) >> 5;

	for (w = w0; w < w1; w++) {
		u32 mask = 0;
		u32 h;

		if (w >= fw && w <= lw) {
			mask = ~0U;
			if (w == fw)
				mask &= (~0U << (first_valid & 31U));
			if (w == lw && (last_valid & 31U))
				mask &= ((1U << (last_valid & 31U)) - 1U);
		}
		h = p4_andn32(mask, (u32)valid[w]);
		demand_holes[w] = h;
		guard_union[w] = h | ((u32)cow[w] & mask);
	}
}

static __p4_sram_text unsigned int p4_tbm_find_next_bit(const unsigned long *bm,
							unsigned int end_bit,
							unsigned int start_bit)
{
	unsigned int min_bit = (unsigned int)p4_user_bm_first_word << 5;
	unsigned int w, w1 = p4_user_bm_end_word;
	u32 word;

	if (start_bit < min_bit)
		start_bit = min_bit;
	if (start_bit >= end_bit)
		return end_bit;
	w = start_bit >> 5;
	word = (u32)bm[w] & (~0U << (start_bit & 31));
	while (!word) {
		if (++w >= w1)
			return end_bit;
		word = (u32)bm[w];
	}
	start_bit = (w << 5) + p4_ctz32(word);
	return start_bit < end_bit ? start_bit : end_bit;
}

static __p4_sram_text unsigned int p4_tbm_find_next_zero_bit(const unsigned long *bm,
							     unsigned int end_bit,
							     unsigned int start_bit)
{
	unsigned int w, w1 = p4_user_bm_end_word;
	u32 word;

	if (start_bit >= end_bit)
		return end_bit;
	w = start_bit >> 5;
	word = ~(u32)bm[w] & (~0U << (start_bit & 31));
	while (!word) {
		if (++w >= w1)
			return end_bit;
		word = ~(u32)bm[w];
	}
	start_bit = (w << 5) + p4_ctz32(word);
	return start_bit < end_bit ? start_bit : end_bit;
}

enum p4_trusted_slot_class {
	P4_TSLOT_NONE = 0,
	P4_TSLOT_PLAIN_FILE_RO,
	P4_TSLOT_COW_ZERO,
	P4_TSLOT_COW_FILE,
	P4_TSLOT_COW_ANON,
	P4_TSLOT_COW_OTHER,
};

/*
 * Classify a mapped user PSRAM slot for the controlled COW-only experiment:
 * - Ordinary non-writable file mappings (no VM_WRITE in VMA, regardless of
 *   VM_MAYWRITE) share the wide RWX base with no write-guard.
 * - Currently writable private/file mappings with RO PTEs, shared zero pages,
 *   and forked non-exclusive anonymous pages retain COW write-guards.
 * - Exclusive writable private pages need no guard.
 */
static __p4_sram_text enum p4_trusted_slot_class
p4_trusted_classify_slot(struct esp32p4_mmu_ctx *ctx, u32 slot)
{
	u8 perms = p4_pmp_perm_map_get(&ctx->perm_map, slot);
	unsigned long pfn;
	struct folio *folio;
	struct page *page;

	if (!(perms & P4_PMP_R))
		return P4_TSLOT_NONE;
	if (!test_bit(slot, ctx->trusted_user_bm) ||
	    !p4_slot_matches_perms_locked(slot, ctx->slot_phys[slot], perms))
		return P4_TSLOT_COW_OTHER;
	if (perms & P4_PMP_W)
		return P4_TSLOT_NONE;
	pfn = PFN_DOWN(P4_MMU_PSRAM_BASE) + ctx->slot_phys[slot];
	if (!pfn_valid(pfn))
		return P4_TSLOT_COW_OTHER;
	if (is_zero_pfn(pfn))
		return P4_TSLOT_COW_ZERO;
	page = pfn_to_page(pfn);
	folio = page_folio(page);
	if (PageReserved(page) || folio_test_slab(folio))
		return P4_TSLOT_COW_OTHER;
	if (!folio_test_anon(folio))
		return test_bit(slot, ctx->vma_write_bm) ?
			P4_TSLOT_COW_FILE : P4_TSLOT_PLAIN_FILE_RO;
	return PageAnonExclusive(page) ? P4_TSLOT_NONE : P4_TSLOT_COW_ANON;
}

static __always_inline u32 p4_trusted_napot_pages(u32 slot, u32 remaining)
{
	u32 page = (P4_MMU_USER_START >> PAGE_SHIFT) + slot;
	u32 aligned = 1U << p4_ctz32(page);
	u32 max_pow2 = 1U << (31U - p4_clz32(remaining));

	return min(aligned, max_pow2);
}

static __p4_sram_text bool p4_trusted_program(struct p4_cpu_state *state, unsigned int index,
			       const struct p4_trusted_entry *entry)
{
	unsigned int slot = state->pmp_slots[index];

	p4_pmp_set(slot, entry->addr, entry->cfg);
	return p4_read_pmpaddr(slot) == entry->addr &&
	       p4_pmp_read_byte(slot) == entry->cfg;
}

/*
 * Compute the cheapest disjoint encoding. A TOR upper bound is also the
 * next entry's lower bound, so two touching guards can share a boundary.
 * NAPOT entries cannot supply that bound. The two-state recurrence tracks
 * whether the previous run ended with TOR; a gap always needs a new anchor.
 */
#define P4_TRUSTED_PLAN_INF (2 * P4_MMU_USER_SLOT_CAP + 1)
#define P4_TRUSTED_PLAN_SAMPLES 32

struct p4_trusted_run {
	u16 first, end;
	u8 perms, napot, prev[2], method;
};

struct p4_trusted_sample {
	u64 ns;
	u16 cpu, old, packed, budget, deny, ro, anchors;
	u16 kernel, holes, unknown, zero, anon_shared, file, other_ro;
};

static struct p4_trusted_run p4_trusted_runs[P4_MMU_USER_SLOT_CAP];
static struct p4_trusted_sample p4_trusted_samples[P4_TRUSTED_PLAN_SAMPLES];
static unsigned int p4_trusted_samples_total;
static u64 p4_trusted_paired_plans, p4_trusted_paired_old_fails;
static u64 p4_trusted_paired_saved, p4_trusted_paired_rescued;

static u8 p4_trusted_napot_count(u32 first, u32 end)
{
	u32 a = p4_trusted_napot_pages(first, end - first);

	if (first + a == end)
		return 1;
	return p4_trusted_napot_pages(first + a, end - first - a) == end - first - a ? 2 : 0;
}

static __p4_sram_text unsigned int p4_trusted_napot_total(u32 first, u32 end, unsigned int cap)
{
	unsigned int cnt = 0;

	while (first < end) {
		u32 pages = p4_trusted_napot_pages(first, end - first);

		cnt++;
		if (cnt > cap)
			return cap + 1;
		first += pages;
	}
	return cnt;
}

static __p4_sram_text unsigned int p4_trusted_plan_runs(unsigned int nr,
					unsigned int budget, unsigned int *deny,
					unsigned int *ro, unsigned int *anchors)
{
	unsigned int prev[2] = { 0, P4_TRUSTED_PLAN_INF };
	unsigned int i, total, last_end = P4_MMU_USER_SLOTS;
	unsigned int method, out = 0;
	bool anchored = false;

	if (!nr)
		return 0;

	for (i = 0; i < nr; i++) {
		struct p4_trusted_run *r = &p4_trusted_runs[i];
		unsigned int cheapest = prev[1] < prev[0];
		unsigned int tor0 = prev[0] + 2;
		unsigned int tor1 = prev[1] + (last_end == r->first ? 1 : 2);

		r->prev[0] = cheapest;
		r->prev[1] = tor1 < tor0;
		prev[0] = r->napot ? prev[cheapest] + r->napot : P4_TRUSTED_PLAN_INF;
		prev[1] = min(tor0, tor1);
		last_end = r->end;
	}

	method = prev[1] < prev[0];
	total = prev[method];
	for (i = nr; i-- > 0;) {
		struct p4_trusted_run *r = &p4_trusted_runs[i];

		r->method = method;
		method = r->prev[method];
	}

	last_end = P4_MMU_USER_SLOTS;
	for (i = 0; i < nr; i++) {
		const struct p4_trusted_run *r = &p4_trusted_runs[i];
		unsigned int before = out;

		if (r->method) {
			if (!anchored || last_end != r->first) {
				if (total <= budget)
					p4_trusted_plan[out] = (struct p4_trusted_entry) {
						(P4_MMU_USER_START + ((u32)r->first << PAGE_SHIFT)) >> 2, 0,
					};
				out++;
				(*anchors)++;
			}
			if (total <= budget)
				p4_trusted_plan[out] = (struct p4_trusted_entry) {
					(P4_MMU_USER_START + ((u32)r->end << PAGE_SHIFT)) >> 2,
					P4_PMP_A_TOR | r->perms,
				};
			out++;
		} else {
			u32 first = r->first;

			while (first < r->end) {
				u32 pages = p4_trusted_napot_pages(first, r->end - first);

				if (total <= budget)
					p4_trusted_plan[out] = (struct p4_trusted_entry) {
						p4_pmp_napot_addr(P4_MMU_USER_START + (first << PAGE_SHIFT),
								  pages << PAGE_SHIFT),
						P4_PMP_A_NAPOT | r->perms,
					};
				out++;
				first += pages;
			}
		}
		anchored = r->method;
		last_end = r->end;
		if (r->perms)
			*ro += out - before;
		else
			*deny += out - before;
	}
	return total;
}

static void p4_trusted_record_sample(unsigned int cpu, struct p4_trusted_sample row,
				     const unsigned long *media_deny,
				     const unsigned long *cow,
				     const unsigned long *valid)
{
	unsigned int s;

	for (s = 0; s < P4_MMU_USER_SLOTS; s++) {
		if (test_bit(s, media_deny) || test_bit(s, p4_kernel_va_bm))
			row.kernel++;
		else if (!test_bit(s, valid))
			row.holes++;

		if (test_bit(s, cow) && test_bit(s, p4_hw_installed_bm)) {
			unsigned long pfn = PFN_DOWN(P4_MMU_PSRAM_BASE) + p4_hw_installed_phys[s];
			struct page *page = pfn_to_page(pfn);
			struct folio *folio = page_folio(page);

			if (is_zero_pfn(pfn))
				row.zero++;
			else if (!folio_test_anon(folio))
				row.file++;
			else if (!PageAnonExclusive(page))
				row.anon_shared++;
			else
				row.other_ro++;
		}
	}
	row.cpu = cpu;
	row.ns = ktime_get_mono_fast_ns();
	p4_trusted_samples[p4_trusted_samples_total++ % P4_TRUSTED_PLAN_SAMPLES] = row;
}

static int p4_trusted_samples_show(struct seq_file *m, void *unused)
{
	struct p4_trusted_sample *samples;
	unsigned long flags;
	unsigned int n, first, i;

	samples = kmalloc_array(P4_TRUSTED_PLAN_SAMPLES, sizeof(*samples), GFP_KERNEL);
	if (!samples)
		return -ENOMEM;
	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	n = min(p4_trusted_samples_total, (unsigned int)P4_TRUSTED_PLAN_SAMPLES);
	first = p4_trusted_samples_total - n;
	for (i = 0; i < n; i++)
		samples[i] = p4_trusted_samples[(first + i) % P4_TRUSTED_PLAN_SAMPLES];
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	seq_puts(m, "time_ns cpu old_fixed packed_fixed budget_fixed deny_slots ro_slots tor_anchors kernel_pages uninstalled_pages uncertified_pages zero_pages shared_anon_ro_pages file_ro_pages other_ro_pages\n");
	for (i = 0; i < n; i++) {
		const struct p4_trusted_sample *r = &samples[i];

		seq_printf(m, "%llu %u %u %u %u %u %u %u %u %u %u %u %u %u %u\n",
			   r->ns, r->cpu, r->old, r->packed, r->budget, r->deny, r->ro,
			   r->anchors, r->kernel, r->holes, r->unknown, r->zero,
			   r->anon_shared, r->file, r->other_ro);
	}
	kfree(samples);
	return 0;
}

static __p4_sram_text int p4_pmac_alloc_chain(const struct p4_cpu_state *state,
					      u32 used_bm, unsigned int len)
{
	unsigned int j, k;

	if (len > state->pmac_trusted_nr)
		return -1;
	for (j = 0; j + len <= state->pmac_trusted_nr; j++) {
		bool ok = true;

		for (k = 0; k < len; k++) {
			if (used_bm & BIT(j + k)) {
				ok = false;
				break;
			}
			if (k > 0 && state->pmac_trusted_slots[j + k] !=
			    state->pmac_trusted_slots[j + k - 1] + 1) {
				ok = false;
				break;
			}
		}
		if (ok)
			return (int)j;
	}
	return -1;
}

static __p4_sram_text bool p4_tcache_run_remove_one(struct p4_trusted_ctx_cache *tc, u16 s)
{
	u16 i;

	for (i = 0; i < tc->nr_runs; i++) {
		struct p4_trusted_cached_run *r = &tc->runs[i];

		if (s < r->first)
			return true;
		if (s >= r->end)
			continue;
		if (r->first == s && r->end == s + 1) {
			if (i + 1 < tc->nr_runs)
				memmove(r, r + 1, (tc->nr_runs - i - 1) * sizeof(*r));
			tc->nr_runs--;
		} else if (r->first == s) {
			r->first = s + 1;
			r->napot = p4_trusted_napot_count(r->first, r->end);
		} else if (r->end == s + 1) {
			r->end = s;
			r->napot = p4_trusted_napot_count(r->first, r->end);
		} else {
			u16 old_end = r->end;

			if (tc->nr_runs >= P4_TRUSTED_CACHE_MAX_RUNS)
				return false;
			if (i + 1 < tc->nr_runs)
				memmove(r + 2, r + 1, (tc->nr_runs - i - 1) * sizeof(*r));
			r->end = s;
			r->napot = p4_trusted_napot_count(r->first, s);
			r[1].first = s + 1;
			r[1].end = old_end;
			r[1].perms = r->perms;
			r[1].napot = p4_trusted_napot_count(s + 1, old_end);
			tc->nr_runs++;
		}
		return true;
	}
	return true;
}

static __p4_sram_text bool p4_tcache_run_insert_range(struct p4_trusted_ctx_cache *tc,
						      u16 f, u16 e, u8 perms)
{
	u16 idx = 0;
	bool merge_left, merge_right;

	if (f >= e)
		return true;
	while (idx < tc->nr_runs && tc->runs[idx].first < e)
		idx++;
	merge_left = idx > 0 && tc->runs[idx - 1].end == f &&
		     tc->runs[idx - 1].perms == perms;
	merge_right = idx < tc->nr_runs && tc->runs[idx].first == e &&
		      tc->runs[idx].perms == perms;
	if (merge_left && merge_right) {
		tc->runs[idx - 1].end = tc->runs[idx].end;
		tc->runs[idx - 1].napot = p4_trusted_napot_count(tc->runs[idx - 1].first,
								tc->runs[idx - 1].end);
		if (idx + 1 < tc->nr_runs)
			memmove(&tc->runs[idx], &tc->runs[idx + 1],
				(tc->nr_runs - idx - 1) * sizeof(tc->runs[0]));
		tc->nr_runs--;
	} else if (merge_left) {
		tc->runs[idx - 1].end = e;
		tc->runs[idx - 1].napot = p4_trusted_napot_count(tc->runs[idx - 1].first, e);
	} else if (merge_right) {
		tc->runs[idx].first = f;
		tc->runs[idx].napot = p4_trusted_napot_count(f, tc->runs[idx].end);
	} else {
		if (tc->nr_runs >= P4_TRUSTED_CACHE_MAX_RUNS)
			return false;
		if (idx < tc->nr_runs)
			memmove(&tc->runs[idx + 1], &tc->runs[idx],
				(tc->nr_runs - idx) * sizeof(tc->runs[0]));
		tc->runs[idx] = (struct p4_trusted_cached_run){
			.first = f, .end = e, .perms = perms,
			.napot = p4_trusted_napot_count(f, e),
		};
		tc->nr_runs++;
	}
	return true;
}

static __p4_sram_text void p4_tcache_update_slot_runs(struct p4_trusted_ctx_cache *tc,
						      u16 ds, bool in_resv, bool old_v, bool old_c,
						      bool new_v, bool new_c)
{
	bool ok = true;
	u8 old_g = old_v ? (old_c ? 2 : 0) : (in_resv ? 1 : 0);
	u8 new_g = new_v ? (new_c ? 2 : 0) : (in_resv ? 1 : 0);

	if (!tc->runs_valid || old_g == new_g)
		return;
	if (old_g != 0)
		ok = p4_tcache_run_remove_one(tc, ds);
	if (ok && new_g == 1)
		ok = p4_tcache_run_insert_range(tc, ds, ds + 1, 0);
	else if (ok && new_g == 2)
		ok = p4_tcache_run_insert_range(tc, ds, ds + 1, P4_PMP_R | P4_PMP_X);
	if (!ok)
		tc->runs_valid = false;
}

static __p4_sram_text bool p4_trusted_install_locked(unsigned int cpu, struct esp32p4_mmu_ctx *ctx,
					      u32 hint_slot, bool keep_wide)
{
	struct p4_cpu_state *state = &p4_cpus[cpu];
	struct esp32p4_mmu_ctx *other = NULL;
	unsigned long *valid = p4_t_valid;
	unsigned long *cow = p4_t_cow;
	unsigned long *cow_file_bm = p4_t_cow_file;
	unsigned long *cow_zero_bm = p4_t_cow_zero;
	unsigned long *cow_anon_bm = p4_t_cow_anon;
	unsigned long *cow_other_bm = p4_t_cow_other;
	unsigned long *media_deny = p4_t_media_deny;
	unsigned long *foreign = p4_t_foreign;
	unsigned int peer, ng, deny = 0, ro = 0, anchors = 0, s;
	unsigned int pmp_budget, total_budget, pmp_ng = 0, pmac_active = 0;
	unsigned int nr = 0, old = 0, base_idx, old_ng = 0;
	unsigned int first_valid, last_valid;
	unsigned int plain_file_ro_cnt = 0, cow_file_cnt = 0;
	unsigned int cow_zero_cnt = 0, cow_anon_cnt = 0, cow_other_cnt = 0;
	u32 pmac_used_bm = 0, cur_va_gen;
	bool same_pmp = false, same_pmac = false, base_changed = false;
	struct p4_trusted_entry base_lo, base_hi;
	u64 now;

	(void)peer;
	if (!p4_trusted_enabled || READ_ONCE(p4_trusted_stopping) ||
	    !READ_ONCE(ctx->layout_ready) ||
	    !cpumask_empty(&p4_pending_harts) ||
	    state->pmp_nr_slots < 5 ||
	    state->pmp_slots[state->pmp_nr_slots - 1] !=
		    state->pmp_slots[state->pmp_nr_slots - 2] + 1 ||
	    (keep_wide && !state->trusted_wide))
		return false;

	/* Top 2 PMP slots hold bounding-box TOR RWX umbrella [first_valid, last_valid); reserve 2 for XIP/sigreturn. */
	pmp_budget = state->pmp_nr_slots - 4;
	total_budget = pmp_budget + state->pmac_trusted_nr;
	base_idx = state->pmp_nr_slots - 2;
	old_ng = keep_wide ? state->trusted_guards : 0;
	cur_va_gen = READ_ONCE(ctx->va_resv_gen);
	p4_tbm_copy(media_deny, p4_media_active_bm);

	/* Tier-1 fast path: reuse cached compiled PMAC+PMP plan on unchanged mm+hw. */
	if (cpu < P4_TRUSTED_CACHE_CPUS) {
		struct p4_trusted_cpu_plan *cplan = &ctx->tcache.plan[cpu];

		if (cplan->valid &&
		    cplan->map_gen == ctx->map_gen &&
		    cplan->perm_gen == ctx->perm_gen &&
		    cplan->hw_gen == p4_pmac_hw_gen &&
		    cplan->pmp_budget == pmp_budget &&
		    cplan->pmac_nr == state->pmac_trusted_nr) {
use_cached_plan:
			if (!cplan->ok) {
				atomic_inc(&p4_trusted_budget_fallbacks);
				return false;
			}
			if (hint_slot < P4_MMU_USER_SLOTS &&
			    !test_bit(hint_slot, ctx->tcache.valid_bm)) {
				p4_trusted_uncertified(P4_TRUSTED_INVALID_HINT);
				return false;
			}
			first_valid = cplan->base_first;
			last_valid = cplan->base_end;
			pmp_ng = cplan->pmp_ng;
			pmac_active = cplan->pmac_active;
			ro = cplan->ro_slots;
			deny = cplan->deny_slots;
			if (pmp_ng)
				memcpy(p4_trusted_pmp_plan, cplan->pmp_plan,
				       pmp_ng * sizeof(p4_trusted_pmp_plan[0]));
			if (state->pmac_trusted_nr)
				memcpy(p4_trusted_pmac_plan, cplan->pmac_plan,
				       state->pmac_trusted_nr * sizeof(p4_trusted_pmac_plan[0]));
			p4_tbm_copy(p4_t_pmac_deny, cplan->pmac_deny_bm);
			p4_tbm_copy(p4_t_pmac_ro, cplan->pmac_ro_bm);
			p4_tbm_copy(valid, ctx->tcache.valid_bm);
			p4_tbm_copy(cow, ctx->tcache.cow_bm);
			atomic_inc(&p4_trusted_plan_cache_hits);
			goto apply_plan;
		}
	}

	/*
	 * Tier-2 fast path: incremental re-classification using the 64-entry HW slot
	 * ring buffer + per-ctx dirty_slot (covers single-slot swaps, demand faults,
	 * and ping-pong context switches without scanning all 1024 HW slots).
	 */
	{
		struct p4_trusted_ctx_cache *tc = &ctx->tcache;
		u32 prev_map_gen = tc->cls_map_gen;
		u32 prev_perm_gen = tc->cls_perm_gen;
		u32 prev_hw_gen = tc->cls_hw_gen;
		u32 hw_delta = p4_pmac_hw_gen - prev_hw_gen;
		bool hw_ring_ok = hw_delta <= P4_HW_RING_SIZE &&
				  (s32)(p4_hw_full_gen - prev_hw_gen) <= 0;
		bool va_changed = false;
		bool inc_ok = tc->cls_valid && !tc->dirty_all && hw_ring_ok;

		if (inc_ok) {
			u32 num_changed = 0, ch_slot = P4_MMU_USER_SLOTS;
			bool ch_old_v = false, ch_old_c = false, ch_new_v = false, ch_new_c = false;
			u32 step, w, w0 = p4_user_bm_first_word, w1 = p4_user_bm_end_word;

			if (va_changed)
				tc->runs_valid = false;
			p4_tbm_copy(p4_t_work_dirty, tc->dirty_bm);
			p4_tbm_zero(tc->dirty_bm);
			for (step = 1; step <= hw_delta; step++) {
				u32 rs = p4_hw_ring_slot[(prev_hw_gen + step) & P4_HW_RING_MASK];
				if (rs < P4_MMU_USER_SLOTS)
					__set_bit(rs, p4_t_work_dirty);
			}

			for (w = w0; w < w1; w++) {
				u32 word = (u32)p4_t_work_dirty[w];

				while (word) {
					u32 ds = (w << 5) + p4_ctz32(word);
					bool old_v, old_c, new_v, new_c;

					word &= word - 1U;
					if (ds >= P4_MMU_USER_SLOTS)
						break;
					old_v = test_bit(ds, tc->valid_bm);
					old_c = test_bit(ds, tc->cow_bm);
					new_v = test_bit(ds, p4_hw_installed_bm) &&
						p4_pmp_perm_map_test(&ctx->perm_map, ds) &&
						ctx->slot_phys[ds] == p4_hw_installed_phys[ds] &&
						!test_bit(ds, p4_kernel_va_bm) &&
						!test_bit(ds, media_deny) &&
						!p4_pmac_gap_slot_held(ds);

					if (new_v) {
						u32 hw, want;
						enum p4_trusted_slot_class cls;

						if (!test_bit(ds, p4_hw_verified_bm)) {
							want = p4_hw_installed_phys[ds] |
							       P4_MMU_ACCESS_BIT | P4_MMU_VALID_BIT;
							writel(P4_MMU_USER_SLOT_BASE + ds, P4_MMU_ITEM_INDEX);
							hw = readl(P4_MMU_ITEM_CONTENT);
							if (hw != want) {
								tc->cls_valid = false;
								tc->runs_valid = false;
								p4_trusted_uncertified(P4_TRUSTED_HW_MMU);
								goto unlock;
							}
							__set_bit(ds, p4_hw_verified_bm);
						}
						cls = p4_trusted_classify_slot(ctx, ds);
						new_c = cls >= P4_TSLOT_COW_ZERO;
						if (!old_v) {
							__set_bit(ds, tc->valid_bm);
							tc->valid_pages++;
						}
						if (new_c != old_c)
							__assign_bit(ds, tc->cow_bm, new_c);
					} else {
						new_c = false;
						if (old_v) {
							__clear_bit(ds, tc->valid_bm);
							if (tc->valid_pages)
								tc->valid_pages--;
						}
						if (old_c)
							__clear_bit(ds, tc->cow_bm);
					}
					if (new_v != old_v || new_c != old_c) {
						if (tc->runs_valid) {
							if (tc->first_valid >= tc->last_valid ||
							    ds < tc->first_valid || ds >= tc->last_valid ||
							    (old_v && !new_v &&
							     (ds == tc->first_valid || ds + 1 == tc->last_valid))) {
								tc->runs_valid = false;
							} else {
								p4_tcache_update_slot_runs(tc, (u16)ds, true,
											   old_v, old_c, new_v, new_c);
							}
						}
						num_changed++;
						ch_slot = ds;
						ch_old_v = old_v;
						ch_old_c = old_c;
						ch_new_v = new_v;
						ch_new_c = new_c;
					}
				}
			}
			tc->cls_map_gen = ctx->map_gen;
			tc->cls_perm_gen = ctx->perm_gen;
			tc->cls_hw_gen = p4_pmac_hw_gen;
			tc->cls_va_resv_gen = cur_va_gen;

			if (num_changed == 0 && !va_changed && cpu < P4_TRUSTED_CACHE_CPUS) {
				struct p4_trusted_cpu_plan *cplan = &ctx->tcache.plan[cpu];

				if (cplan->valid &&
				    cplan->map_gen == prev_map_gen &&
				    cplan->perm_gen == prev_perm_gen &&
				    cplan->hw_gen == prev_hw_gen &&
				    cplan->pmp_budget == pmp_budget &&
				    cplan->pmac_nr == state->pmac_trusted_nr) {
					cplan->map_gen = ctx->map_gen;
					cplan->perm_gen = ctx->perm_gen;
					cplan->hw_gen = p4_pmac_hw_gen;
					cplan->va_resv_gen = cur_va_gen;
					goto use_cached_plan;
				}
			}

			/*
			 * Direct single-slot PMP patch: when exactly 1 slot cleared or installed a
			 * single-page NAPOT guard (demand-paging DENY or COW R|X) on an already-armed
			 * umbrella, patch that one PMP slot in place without re-planning or shifting.
			 */
			if (num_changed == 1 && !va_changed && keep_wide && state->trusted_wide &&
			    state->admitted_ctx == ctx &&
			    tc->runs_valid && cpu < P4_TRUSTED_CACHE_CPUS &&
			    !test_bit(ch_slot, state->pmac_trusted_deny) &&
			    !test_bit(ch_slot, state->pmac_trusted_ro) &&
			    ch_slot >= tc->first_valid && ch_slot < tc->last_valid &&
			    !(ch_old_v && !ch_new_v && (ch_slot == tc->first_valid || ch_slot + 1 == tc->last_valid)) &&
			    state->trusted_base_first == tc->first_valid &&
			    state->trusted_base_end == tc->last_valid &&
			    (hint_slot >= P4_MMU_USER_SLOTS || test_bit(hint_slot, tc->valid_bm))) {
				struct p4_trusted_cpu_plan *cplan = &ctx->tcache.plan[cpu];

				if (cplan->valid && cplan->ok &&
				    cplan->map_gen == prev_map_gen &&
				    cplan->perm_gen == prev_perm_gen &&
				    cplan->hw_gen == prev_hw_gen &&
				    cplan->pmp_budget == pmp_budget &&
				    cplan->pmac_nr == state->pmac_trusted_nr &&
				    cplan->pmp_ng == state->trusted_guards) {
					u32 want_addr = p4_pmp_napot_addr(
						P4_MMU_USER_START + (ch_slot << PAGE_SHIFT), PAGE_SIZE);
					unsigned int p;

					if (ch_new_v && !ch_new_c &&
					    ((!ch_old_v && !ch_old_c) || (ch_old_v && ch_old_c))) {
						u8 want_cfg = (!ch_old_v) ? P4_PMP_A_NAPOT :
							      (P4_PMP_A_NAPOT | P4_PMP_R | P4_PMP_X);

						for (p = 0; p < state->trusted_guards; p++) {
							if (state->trusted_guard_plan[p].cfg != want_cfg ||
							    state->trusted_guard_plan[p].addr != want_addr)
								continue;
							if (p + 1 < state->trusted_guards &&
							    (state->trusted_guard_plan[p + 1].cfg & P4_PMP_A_MASK) == P4_PMP_A_TOR)
								continue;
							p4_pmp_clear_slot(state->pmp_slots[p]);
							state->trusted_guard_plan[p] = (struct p4_trusted_entry){ 0, 0 };
							cplan->pmp_plan[p] = (struct p4_trusted_entry){ 0, 0 };
							__set_bit(ch_slot, state->trusted_covered);
							__clear_bit(ch_slot, state->trusted_ro);
							if (!ch_old_v) {
								if (cplan->deny_slots)
									cplan->deny_slots--;
								if (state->trusted_deny_slots)
									state->trusted_deny_slots--;
							} else {
								if (cplan->ro_slots)
									cplan->ro_slots--;
								if (state->trusted_ro_slots)
									state->trusted_ro_slots--;
							}
							cplan->map_gen = ctx->map_gen;
							cplan->perm_gen = ctx->perm_gen;
							cplan->hw_gen = p4_pmac_hw_gen;
							asm volatile("fence iorw, iorw" ::: "memory");
							atomic_inc(&p4_trusted_direct_patches);
							atomic_inc(&p4_trusted_fixed_guard_writes);
							atomic_inc(&p4_trusted_fixed_retained);
							atomic_inc(&p4_trusted_activations);
							atomic_inc(&p4_trusted_ranges);
							atomic_inc(&p4_trusted_rwx_ranges);
							atomic_inc(&p4_trusted_hart_activations[cpu]);
							atomic_add(tc->valid_pages, &p4_trusted_pages);
							return true;
						}
					} else if (ch_old_v && !ch_old_c &&
						   (!ch_new_v || (ch_new_v && ch_new_c))) {
						u8 new_cfg = (!ch_new_v) ? P4_PMP_A_NAPOT :
							     (P4_PMP_A_NAPOT | P4_PMP_R | P4_PMP_X);
						struct p4_trusted_entry ent = { want_addr, new_cfg };

						for (p = 0; p < state->trusted_guards; p++) {
							if (state->trusted_guard_plan[p].cfg != 0 ||
							    state->trusted_guard_plan[p].addr != 0)
								continue;
							if (p + 1 < state->trusted_guards &&
							    (state->trusted_guard_plan[p + 1].cfg & P4_PMP_A_MASK) == P4_PMP_A_TOR)
								continue;
							if (!p4_trusted_program(state, p, &ent))
								goto readback_failure;
							state->trusted_guard_plan[p] = ent;
							cplan->pmp_plan[p] = ent;
							if (!ch_new_v) {
								__clear_bit(ch_slot, state->trusted_covered);
								cplan->deny_slots++;
								state->trusted_deny_slots++;
							} else {
								__set_bit(ch_slot, state->trusted_ro);
								cplan->ro_slots++;
								state->trusted_ro_slots++;
							}
							cplan->map_gen = ctx->map_gen;
							cplan->perm_gen = ctx->perm_gen;
							cplan->hw_gen = p4_pmac_hw_gen;
							asm volatile("fence iorw, iorw" ::: "memory");
							atomic_inc(&p4_trusted_direct_patches);
							atomic_inc(&p4_trusted_fixed_guard_writes);
							atomic_inc(&p4_trusted_fixed_retained);
							atomic_inc(&p4_trusted_activations);
							atomic_inc(&p4_trusted_ranges);
							atomic_inc(&p4_trusted_rwx_ranges);
							atomic_inc(&p4_trusted_hart_activations[cpu]);
							atomic_add(tc->valid_pages, &p4_trusted_pages);
							return true;
						}
					}
				}
			}

			/*
			 * Direct single-guard PMAC patch: when exactly 1 interior slot opened or
			 * closed a single-page DENY hole on an already-armed umbrella, patch that
			 * single PMAC slot in-place with zero bitmap scan and zero full repack.
			 */
			if (num_changed == 1 && !va_changed && keep_wide && state->trusted_wide &&
			    state->admitted_ctx == ctx &&
			    tc->runs_valid && cpu < P4_TRUSTED_CACHE_CPUS &&
			    state->pmac_trusted_nr &&
			    ch_slot >= tc->first_valid && ch_slot < tc->last_valid &&
			    !(ch_old_v && !ch_new_v && (ch_slot == tc->first_valid || ch_slot + 1 == tc->last_valid)) &&
			    state->trusted_base_first == tc->first_valid &&
			    state->trusted_base_end == tc->last_valid &&
			    (hint_slot >= P4_MMU_USER_SLOTS || test_bit(hint_slot, tc->valid_bm))) {
				struct p4_trusted_cpu_plan *cplan = &ctx->tcache.plan[cpu];

				if (cplan->valid && cplan->ok &&
				    cplan->map_gen == prev_map_gen &&
				    cplan->perm_gen == prev_perm_gen &&
				    cplan->hw_gen == prev_hw_gen &&
				    cplan->pmp_budget == pmp_budget &&
				    cplan->pmac_nr == state->pmac_trusted_nr) {
					u32 want_addr = p4_pmp_napot_addr(
						P4_MMU_USER_START + (ch_slot << PAGE_SHIFT), PAGE_SIZE);
					unsigned int p;

					if (!ch_old_v && ch_new_v && !ch_new_c &&
					    test_bit(ch_slot, state->pmac_trusted_deny)) {
						for (p = 0; p < state->pmac_trusted_nr; p++) {
							if (state->pmac_trusted_plan[p].cfg == P4_PMAC_GAP_DENY &&
							    state->pmac_trusted_plan[p].addr == want_addr) {
								if (!p4_pmac_set_slot(state->pmac_trusted_slots[p],
										      P4_PMAC_GAP_OFF, 0))
									goto readback_failure;
								state->pmac_trusted_plan[p] = (struct p4_pmac_entry){ 0, P4_PMAC_GAP_OFF };
								cplan->pmac_plan[p] = (struct p4_pmac_entry){ 0, P4_PMAC_GAP_OFF };
								__clear_bit(ch_slot, state->pmac_trusted_deny);
								__clear_bit(ch_slot, cplan->pmac_deny_bm);
								__set_bit(ch_slot, state->trusted_covered);
								if (cplan->pmac_active)
									cplan->pmac_active--;
								if (cplan->deny_slots)
									cplan->deny_slots--;
								if (state->trusted_deny_slots)
									state->trusted_deny_slots--;
								cplan->map_gen = ctx->map_gen;
								cplan->perm_gen = ctx->perm_gen;
								cplan->hw_gen = p4_pmac_hw_gen;
								asm volatile("fence iorw, iorw" ::: "memory");
								atomic_inc(&p4_trusted_direct_patches);
								atomic_inc(&p4_trusted_pmac_writes);
								atomic_inc(&p4_trusted_fixed_retained);
								atomic_inc(&p4_trusted_activations);
								atomic_inc(&p4_trusted_ranges);
								atomic_inc(&p4_trusted_rwx_ranges);
								atomic_inc(&p4_trusted_hart_activations[cpu]);
								atomic_add(tc->valid_pages, &p4_trusted_pages);
								return true;
							}
						}
					} else if (ch_old_v && ch_old_c && ch_new_v && !ch_new_c &&
						   test_bit(ch_slot, state->pmac_trusted_ro)) {
						for (p = 0; p < state->pmac_trusted_nr; p++) {
							if (state->pmac_trusted_plan[p].cfg == P4_PMAC_GAP_RX &&
							    state->pmac_trusted_plan[p].addr == want_addr) {
								if (!p4_pmac_set_slot(state->pmac_trusted_slots[p],
										      P4_PMAC_GAP_OFF, 0))
									goto readback_failure;
								state->pmac_trusted_plan[p] = (struct p4_pmac_entry){ 0, P4_PMAC_GAP_OFF };
								cplan->pmac_plan[p] = (struct p4_pmac_entry){ 0, P4_PMAC_GAP_OFF };
								__clear_bit(ch_slot, state->pmac_trusted_ro);
								__clear_bit(ch_slot, cplan->pmac_ro_bm);
								__clear_bit(ch_slot, state->trusted_ro);
								if (cplan->pmac_active)
									cplan->pmac_active--;
								if (cplan->ro_slots)
									cplan->ro_slots--;
								if (state->trusted_ro_slots)
									state->trusted_ro_slots--;
								cplan->map_gen = ctx->map_gen;
								cplan->perm_gen = ctx->perm_gen;
								cplan->hw_gen = p4_pmac_hw_gen;
								asm volatile("fence iorw, iorw" ::: "memory");
								atomic_inc(&p4_trusted_direct_patches);
								atomic_inc(&p4_trusted_pmac_writes);
								atomic_inc(&p4_trusted_fixed_retained);
								atomic_inc(&p4_trusted_activations);
								atomic_inc(&p4_trusted_ranges);
								atomic_inc(&p4_trusted_rwx_ranges);
								atomic_inc(&p4_trusted_hart_activations[cpu]);
								atomic_add(tc->valid_pages, &p4_trusted_pages);
								return true;
							}
						}
					} else if ((cplan->pmac_active || state->trusted_guards >= pmp_budget) &&
						   ch_old_v && !ch_old_c &&
						   (!ch_new_v || (ch_new_v && ch_new_c))) {
						u32 new_cfg = (!ch_new_v) ? P4_PMAC_GAP_DENY : P4_PMAC_GAP_RX;
						for (p = 0; p < state->pmac_trusted_nr; p++) {
							if (state->pmac_trusted_plan[p].cfg == P4_PMAC_GAP_OFF &&
							    state->pmac_trusted_plan[p].addr == 0) {
								if (!p4_pmac_set_slot(state->pmac_trusted_slots[p],
										      new_cfg, want_addr))
									goto readback_failure;
								state->pmac_trusted_plan[p] = (struct p4_pmac_entry){ want_addr, new_cfg };
								cplan->pmac_plan[p] = (struct p4_pmac_entry){ want_addr, new_cfg };
								if (!ch_new_v) {
									__set_bit(ch_slot, state->pmac_trusted_deny);
									__set_bit(ch_slot, cplan->pmac_deny_bm);
									__clear_bit(ch_slot, state->trusted_covered);
									cplan->deny_slots++;
									state->trusted_deny_slots++;
								} else {
									__set_bit(ch_slot, state->pmac_trusted_ro);
									__set_bit(ch_slot, cplan->pmac_ro_bm);
									__set_bit(ch_slot, state->trusted_ro);
									cplan->ro_slots++;
									state->trusted_ro_slots++;
								}
								cplan->pmac_active++;
								cplan->map_gen = ctx->map_gen;
								cplan->perm_gen = ctx->perm_gen;
								cplan->hw_gen = p4_pmac_hw_gen;
								asm volatile("fence iorw, iorw" ::: "memory");
								atomic_inc(&p4_trusted_direct_patches);
								atomic_inc(&p4_trusted_pmac_writes);
								atomic_inc(&p4_trusted_fixed_retained);
								atomic_inc(&p4_trusted_activations);
								atomic_inc(&p4_trusted_ranges);
								atomic_inc(&p4_trusted_rwx_ranges);
								atomic_inc(&p4_trusted_hart_activations[cpu]);
								atomic_add(tc->valid_pages, &p4_trusted_pages);
								return true;
							}
						}
					}
				}
			}

			p4_tbm_copy(valid, tc->valid_bm);
			p4_tbm_copy(cow, tc->cow_bm);
			atomic_inc(&p4_trusted_cls_inc_hits);
			if (tc->runs_valid) {
				u16 i;

				if (hint_slot < P4_MMU_USER_SLOTS && !test_bit(hint_slot, valid)) {
					p4_trusted_uncertified(P4_TRUSTED_INVALID_HINT);
					goto unlock;
				}
				first_valid = tc->first_valid;
				last_valid = tc->last_valid;
				nr = tc->nr_runs;
				for (i = 0; i < nr; i++) {
					p4_trusted_runs[i] = (struct p4_trusted_run){
						.first = tc->runs[i].first,
						.end = tc->runs[i].end,
						.perms = tc->runs[i].perms,
						.napot = tc->runs[i].napot,
					};
					old += tc->runs[i].napot ?: 2;
				}
				atomic_inc(&p4_trusted_run_inc_hits);
				goto have_runs;
			}
			goto have_classified;
		}
	}

	/*
	 * Full scan fallback: unmapped/orphan HW slots stay outside `valid` and are
	 * blocked by the umbrella bounding box or one-off hole DENY guards.
	 */
	atomic_inc(&p4_trusted_cls_full_scans);
	p4_tbm_zero(valid);
	p4_tbm_zero(cow);
	for (s = p4_tbm_find_next_bit(p4_hw_installed_bm, P4_MMU_USER_SLOTS, 0);
	     s < P4_MMU_USER_SLOTS;
	     s = p4_tbm_find_next_bit(p4_hw_installed_bm, P4_MMU_USER_SLOTS, s + 1)) {
		bool in_ctx = p4_pmp_perm_map_test(&ctx->perm_map, s);
		bool in_other = other && p4_pmp_perm_map_test(&other->perm_map, s);
		bool ctx_match = in_ctx && ctx->slot_phys[s] == p4_hw_installed_phys[s];
		bool other_match = in_other && other->slot_phys[s] == p4_hw_installed_phys[s];
		u32 hw, want;
		bool need_cow;

		if (!ctx_match && !other_match)
			continue;
		if (test_bit(s, p4_kernel_va_bm) || p4_pmac_gap_slot_held(s))
			continue;
		if (!test_bit(s, p4_hw_verified_bm)) {
			want = p4_hw_installed_phys[s] | P4_MMU_ACCESS_BIT | P4_MMU_VALID_BIT;
			writel(P4_MMU_USER_SLOT_BASE + s, P4_MMU_ITEM_INDEX);
			hw = readl(P4_MMU_ITEM_CONTENT);
			if (hw != want) {
				p4_trusted_uncertified(P4_TRUSTED_HW_MMU);
				goto unlock;
			}
			__set_bit(s, p4_hw_verified_bm);
		}
		enum p4_trusted_slot_class cls_ctx = in_ctx ?
			p4_trusted_classify_slot(ctx, s) : P4_TSLOT_NONE;
		enum p4_trusted_slot_class cls_other = in_other ?
			p4_trusted_classify_slot(other, s) : P4_TSLOT_NONE;
		enum p4_trusted_slot_class cls = max(cls_ctx, cls_other);

		need_cow = cls >= P4_TSLOT_COW_ZERO;
		__set_bit(s, valid);
		if (need_cow) {
			__set_bit(s, cow);
			if (cls == P4_TSLOT_COW_FILE) {
				if (!cow_file_cnt++)
					bitmap_zero(cow_file_bm, P4_MMU_USER_SLOTS);
				__set_bit(s, cow_file_bm);
			} else if (cls == P4_TSLOT_COW_ZERO) {
				if (!cow_zero_cnt++)
					bitmap_zero(cow_zero_bm, P4_MMU_USER_SLOTS);
				__set_bit(s, cow_zero_bm);
			} else if (cls == P4_TSLOT_COW_ANON) {
				if (!cow_anon_cnt++)
					bitmap_zero(cow_anon_bm, P4_MMU_USER_SLOTS);
				__set_bit(s, cow_anon_bm);
			} else {
				if (!cow_other_cnt++)
					bitmap_zero(cow_other_bm, P4_MMU_USER_SLOTS);
				__set_bit(s, cow_other_bm);
			}
		} else if (cls == P4_TSLOT_PLAIN_FILE_RO) {
			plain_file_ro_cnt++;
		}
		if (!in_ctx)
			__set_bit(s, foreign);
	}

	/* Clear media_deny bits from valid so the bounding box excludes outer holes. */
	{
		u32 w, w0 = p4_user_bm_first_word, w1 = p4_user_bm_end_word;
		for (w = w0; w < w1; w++) {
			valid[w] = p4_andn32((u32)valid[w], (u32)media_deny[w]);
			ctx->tcache.valid_bm[w] = valid[w];
			ctx->tcache.cow_bm[w] = cow[w];
			ctx->tcache.dirty_bm[w] = 0;
		}
	}
	ctx->tcache.cls_map_gen = ctx->map_gen;
	ctx->tcache.cls_perm_gen = ctx->perm_gen;
	ctx->tcache.cls_hw_gen = p4_pmac_hw_gen;
	ctx->tcache.cls_va_resv_gen = cur_va_gen;
	ctx->tcache.valid_pages = (u16)p4_tbm_weight(valid);
	ctx->tcache.dirty_all = false;
	ctx->tcache.cls_valid = true;
	ctx->tcache.runs_valid = false;

have_classified:
	if (hint_slot < P4_MMU_USER_SLOTS && !test_bit(hint_slot, valid)) {
		p4_trusted_uncertified(P4_TRUSTED_INVALID_HINT);
		goto unlock;
	}
	first_valid = p4_tbm_find_next_bit(valid, P4_MMU_USER_SLOTS, 0);
	if (first_valid >= P4_MMU_USER_SLOTS)
		goto unlock;
	last_valid = p4_tbm_find_last_bit(valid) + 1;

	p4_trusted_plain_file_ro_pages += plain_file_ro_cnt;
	p4_trusted_cow_file_pages += cow_file_cnt;
	p4_trusted_cow_zero_pages += cow_zero_cnt;
	p4_trusted_cow_anon_pages += cow_anon_cnt;
	p4_trusted_cow_other_pages += cow_other_cnt;
	p4_trusted_peak_plain_file_ro_pages = max(p4_trusted_peak_plain_file_ro_pages, plain_file_ro_cnt);
	p4_trusted_peak_cow_file_pages = max(p4_trusted_peak_cow_file_pages, cow_file_cnt);
	p4_trusted_peak_cow_zero_pages = max(p4_trusted_peak_cow_zero_pages, cow_zero_cnt);
	p4_trusted_peak_cow_anon_pages = max(p4_trusted_peak_cow_anon_pages, cow_anon_cnt);
	p4_trusted_peak_cow_other_pages = max(p4_trusted_peak_cow_other_pages, cow_other_cnt);

	/*
	 * Correctness-only trusted mode: a single persistent TOR RWX umbrella covers
	 * [P4_MMU_USER_START, P4_MMU_USER_END). Guard ONLY:
	 *   1. Unmapped demand-paging slots belonging to this process (va_resv_bm & ~valid) -> DENY
	 *   2. Copy-on-write pages (valid & cow) -> R|X
	 * Everything else (empty gaps, foreign processes' pages) stays unguarded.
	 */
	p4_tbm_build_guards(p4_t_demand_holes, p4_t_guard_union,
			    first_valid, last_valid, valid, cow);

	for (s = p4_tbm_find_next_bit(p4_t_guard_union, P4_MMU_USER_SLOTS, 0);
	     s < P4_MMU_USER_SLOTS;
	     s = p4_tbm_find_next_bit(p4_t_guard_union, P4_MMU_USER_SLOTS, s)) {
		struct p4_trusted_run *r = &p4_trusted_runs[nr];
		u32 end;
		u8 perms;

		if (test_bit(s, p4_t_demand_holes)) {
			end = p4_tbm_find_next_zero_bit(p4_t_demand_holes, P4_MMU_USER_SLOTS, s + 1);
			perms = 0;
		} else {
			end = p4_tbm_find_next_zero_bit(cow, P4_MMU_USER_SLOTS, s + 1);
			perms = P4_PMP_R | P4_PMP_X;
		}
		*r = (struct p4_trusted_run) {
			.first = s, .end = end, .perms = perms,
			.napot = p4_trusted_napot_count(s, end),
		};
		old += r->napot ?: 2;
		nr++;
		s = end;
	}
	if (nr <= P4_TRUSTED_CACHE_MAX_RUNS) {
		unsigned int ri;

		ctx->tcache.first_valid = (u16)first_valid;
		ctx->tcache.last_valid = (u16)last_valid;
		ctx->tcache.nr_runs = (u16)nr;
		for (ri = 0; ri < nr; ri++) {
			ctx->tcache.runs[ri] = (struct p4_trusted_cached_run){
				.first = (u16)p4_trusted_runs[ri].first,
				.end = (u16)p4_trusted_runs[ri].end,
				.perms = p4_trusted_runs[ri].perms,
				.napot = (u8)p4_trusted_runs[ri].napot,
			};
		}
		ctx->tcache.runs_valid = true;
	} else {
		ctx->tcache.runs_valid = false;
	}

have_runs:
	p4_tbm_zero(p4_t_pmac_deny);
	p4_tbm_zero(p4_t_pmac_ro);
	for (s = 0; s < state->pmac_trusted_nr; s++)
		p4_trusted_pmac_plan[s] = (struct p4_pmac_entry){ 0, P4_PMAC_GAP_OFF };

	/* Stage 1: Try packing all runs into PMP first (zero PMAC overhead when it fits). */
	ng = p4_trusted_plan_runs(nr, pmp_budget, &deny, &ro, &anchors);

	/*
	 * Stage 2 (Spill-only): Only offload DENY and R|X guards to PMAC when the
	 * PMP budget overflows, starting with the cheapest NAPOT runs first.
	 */
	if (ng > pmp_budget && state->pmac_trusted_nr && nr) {
		unsigned int pmac_free = state->pmac_trusted_nr;
		unsigned int pass, i, keep = 0;

		deny = 0;
		ro = 0;
		anchors = 0;
		for (pass = 1; pass <= 4 && pmac_free >= pass; pass++) {
			for (i = 0; i < nr && pmac_free >= pass; i++) {
				struct p4_trusted_run *r = &p4_trusted_runs[i];
				unsigned int ncnt, chk;
				bool m_safe = true;
				u32 pmac_cfg;

				if (r->first == r->end ||
				    (r->perms != 0 && r->perms != (P4_PMP_R | P4_PMP_X)))
					continue;
				/* Never restrict kernel or media VAs in PMAC (PMAC applies to M-mode). */
				for (chk = r->first; chk < r->end; chk++) {
					if (test_bit(chk, p4_kernel_va_bm) || test_bit(chk, media_deny)) {
						m_safe = false;
						break;
					}
				}
				if (!m_safe)
					continue;
				ncnt = p4_trusted_napot_total(r->first, r->end, pass);
				if (ncnt != pass)
					continue;
				pmac_cfg = r->perms ? P4_PMAC_GAP_RX : P4_PMAC_GAP_DENY;
				{
					u32 f = r->first;

					while (f < r->end) {
						u32 pages = p4_trusted_napot_pages(f, r->end - f);
						int pos = p4_pmac_alloc_chain(state, pmac_used_bm, 1);

						if (pos < 0)
							break;
						p4_trusted_pmac_plan[pos] = (struct p4_pmac_entry){
							.addr = p4_pmp_napot_addr(P4_MMU_USER_START + (f << PAGE_SHIFT),
										  pages << PAGE_SHIFT),
							.cfg = pmac_cfg,
						};
						pmac_used_bm |= BIT(pos);
						pmac_active++;
						pmac_free--;
						if (r->perms)
							ro++;
						else
							deny++;
						f += pages;
					}
					if (f > r->first)
						bitmap_set(r->perms ? p4_t_pmac_ro : p4_t_pmac_deny,
							   r->first, f - r->first);
					r->first = f;
				}
			}
		}
		for (i = 0; i < nr; i++) {
			if (p4_trusted_runs[i].first < p4_trusted_runs[i].end)
				p4_trusted_runs[keep++] = p4_trusted_runs[i];
		}
		nr = keep;
		ng = p4_trusted_plan_runs(nr, pmp_budget, &deny, &ro, &anchors);
	}
	p4_trusted_paired_plans++;
	p4_trusted_paired_saved += (old > ng + pmac_active) ? (old - (ng + pmac_active)) : 0;
	if (old > total_budget) {
		p4_trusted_paired_old_fails++;
		if (ng <= pmp_budget)
			p4_trusted_paired_rescued++;
	}
	if (ng > pmp_budget) {
		struct p4_trusted_sample row = {
			.old = old + 1, .packed = ng + pmac_active + 1, .budget = pmp_budget + pmac_active + 1,
			.deny = deny, .ro = ro, .anchors = anchors,
		};

		p4_trusted_record_sample(cpu, row, media_deny, cow, valid);
		goto no_budget;
	}
	for (s = 0; s < ng; s++) {
		if ((p4_trusted_plan[s].cfg & P4_PMP_A_MASK) == P4_PMP_A_TOR &&
		    (!pmp_ng || state->pmp_slots[pmp_ng] != state->pmp_slots[pmp_ng - 1] + 1))
			goto no_budget;
		p4_trusted_pmp_plan[pmp_ng++] = p4_trusted_plan[s];
	}

	if (cpu < P4_TRUSTED_CACHE_CPUS) {
		struct p4_trusted_cpu_plan *cplan = &ctx->tcache.plan[cpu];

		cplan->map_gen = ctx->map_gen;
		cplan->perm_gen = ctx->perm_gen;
		cplan->hw_gen = p4_pmac_hw_gen;
		cplan->va_resv_gen = cur_va_gen;
		cplan->base_first = first_valid;
		cplan->base_end = last_valid;
		cplan->pmp_ng = pmp_ng;
		cplan->pmac_active = pmac_active;
		cplan->ro_slots = ro;
		cplan->deny_slots = deny;
		cplan->pmp_budget = pmp_budget;
		cplan->pmac_nr = state->pmac_trusted_nr;
		if (pmp_ng)
			memcpy(cplan->pmp_plan, p4_trusted_pmp_plan,
			       pmp_ng * sizeof(p4_trusted_pmp_plan[0]));
		if (state->pmac_trusted_nr)
			memcpy(cplan->pmac_plan, p4_trusted_pmac_plan,
			       state->pmac_trusted_nr * sizeof(p4_trusted_pmac_plan[0]));
		bitmap_copy(cplan->pmac_deny_bm, p4_t_pmac_deny, P4_MMU_USER_SLOTS);
		bitmap_copy(cplan->pmac_ro_bm, p4_t_pmac_ro, P4_MMU_USER_SLOTS);
		cplan->ok = true;
		cplan->valid = true;
	}

apply_plan:
	/* Bounding-box TOR RWX umbrella covering [first_valid, last_valid). */
	base_lo = (struct p4_trusted_entry){
		(P4_MMU_USER_START + ((u32)first_valid << PAGE_SHIFT)) >> 2, 0,
	};
	base_hi = (struct p4_trusted_entry){
		(P4_MMU_USER_START + ((u32)last_valid << PAGE_SHIFT)) >> 2,
		P4_PMP_A_TOR | P4_PMP_R | P4_PMP_W | P4_PMP_X,
	};
	base_changed = !keep_wide ||
		       state->trusted_base_first != first_valid ||
		       state->trusted_base_end != last_valid;
	same_pmp = keep_wide && pmp_ng == old_ng &&
		   (!pmp_ng || !memcmp(state->trusted_guard_plan, p4_trusted_pmp_plan,
				       pmp_ng * sizeof(p4_trusted_pmp_plan[0])));
	same_pmac = keep_wide &&
		    (!state->pmac_trusted_nr ||
		     !memcmp(state->pmac_trusted_plan, p4_trusted_pmac_plan,
			     state->pmac_trusted_nr * sizeof(p4_trusted_pmac_plan[0])));

	if (keep_wide && !same_pmp && pmp_ng != old_ng) {
		/* Clear dynamic XIP/sigreturn slots if PMP guard count shifted. */
		for (s = old_ng; s < base_idx; s++)
			p4_pmp_clear_slot(state->pmp_slots[s]);
		p4_pmp_table_reset(&state->pmp_table, state->pmp_nr_slots - pmp_ng - 2);
		state->pmp_table.random_state = p4_pmp_seed_for_cpu(cpu);
	}

	/* Step A: install/update active PMP and PMAC guards before widening the umbrella. */
	if (!same_pmp) {
		for (s = 0; s < pmp_ng; s++) {
			if (keep_wide && s < old_ng &&
			    state->trusted_guard_plan[s].addr == p4_trusted_pmp_plan[s].addr &&
			    state->trusted_guard_plan[s].cfg == p4_trusted_pmp_plan[s].cfg)
				continue;
			if (!p4_trusted_program(state, s, &p4_trusted_pmp_plan[s]))
				goto readback_failure;
			atomic_inc(&p4_trusted_fixed_guard_writes);
		}
	}
	if (!same_pmac) {
		for (s = 0; s < state->pmac_trusted_nr; s++) {
			if (p4_trusted_pmac_plan[s].cfg == P4_PMAC_GAP_OFF &&
			    p4_trusted_pmac_plan[s].addr == 0)
				continue;
			if (keep_wide &&
			    state->pmac_trusted_plan[s].addr == p4_trusted_pmac_plan[s].addr &&
			    state->pmac_trusted_plan[s].cfg == p4_trusted_pmac_plan[s].cfg)
				continue;
			if (!p4_pmac_set_slot(state->pmac_trusted_slots[s],
					      p4_trusted_pmac_plan[s].cfg,
					      p4_trusted_pmac_plan[s].addr))
				goto readback_failure;
			atomic_inc(&p4_trusted_pmac_writes);
		}
	}

	/* Step B: arm or update the bounding-box TOR RWX umbrella. */
	if (base_changed) {
		asm volatile("fence iorw, iorw" ::: "memory");
		if (!p4_trusted_program(state, base_idx, &base_lo) ||
		    !p4_trusted_program(state, base_idx + 1, &base_hi))
			goto readback_failure;
	}

	/* Step C: remove stale PMP/PMAC guards (e.g., holes that are now mapped). */
	if (!same_pmp) {
		if (keep_wide && pmp_ng < old_ng) {
			asm volatile("fence iorw, iorw" ::: "memory");
			for (s = pmp_ng; s < old_ng; s++)
				p4_pmp_clear_slot(state->pmp_slots[s]);
		}
		if (pmp_ng)
			memcpy(state->trusted_guard_plan, p4_trusted_pmp_plan,
			       pmp_ng * sizeof(p4_trusted_pmp_plan[0]));
	}
	if (!same_pmac) {
		for (s = 0; s < state->pmac_trusted_nr; s++) {
			if (p4_trusted_pmac_plan[s].cfg != P4_PMAC_GAP_OFF ||
			    p4_trusted_pmac_plan[s].addr != 0)
				continue;
			if (state->pmac_trusted_plan[s].cfg == P4_PMAC_GAP_OFF &&
			    state->pmac_trusted_plan[s].addr == 0)
				continue;
			if (!p4_pmac_set_slot(state->pmac_trusted_slots[s],
					      P4_PMAC_GAP_OFF, 0))
				goto readback_failure;
			atomic_inc(&p4_trusted_pmac_writes);
		}
		if (state->pmac_trusted_nr)
			memcpy(state->pmac_trusted_plan, p4_trusted_pmac_plan,
			       state->pmac_trusted_nr * sizeof(p4_trusted_pmac_plan[0]));
	}

	state->trusted_guards = pmp_ng;
	state->trusted_base_first = first_valid;
	state->trusted_base_end = last_valid;
	if (keep_wide) {
		atomic_inc(&p4_trusted_fixed_retained);
	} else {
		state->trusted_wide = 1;
		p4_pmp_table_reset(&state->pmp_table, state->pmp_nr_slots - pmp_ng - 2);
		state->pmp_table.random_state = p4_pmp_seed_for_cpu(cpu);
		now = ktime_get_mono_fast_ns();
		state->trusted_since_ns = now;
		p4_trusted_full_enter_locked(cpu, now);
	}
	bitmap_copy(state->trusted_covered, valid, P4_MMU_USER_SLOTS);
	bitmap_copy(state->trusted_ro, cow, P4_MMU_USER_SLOTS);
	bitmap_copy(state->trusted_deny, media_deny, P4_MMU_USER_SLOTS);
	bitmap_copy(state->pmac_trusted_deny, p4_t_pmac_deny, P4_MMU_USER_SLOTS);
	bitmap_copy(state->pmac_trusted_ro, p4_t_pmac_ro, P4_MMU_USER_SLOTS);
	state->trusted_peer_ctx = other;
	atomic_inc(&p4_trusted_activations);
	atomic_inc(&p4_trusted_ranges);
	atomic_inc(&p4_trusted_rwx_ranges);
	atomic_inc(&p4_trusted_hart_activations[cpu]);
	p4_trusted_max_range_pages = P4_MMU_USER_SLOTS;
	atomic_add(ctx->tcache.cls_valid ? ctx->tcache.valid_pages :
		   bitmap_weight(valid, P4_MMU_USER_SLOTS), &p4_trusted_pages);
	if (other)
		atomic_add(bitmap_weight(foreign, P4_MMU_USER_SLOTS), &p4_trusted_foreign_pages);
	atomic_add(ro, &p4_trusted_guard_installs);
	atomic_add(deny, &p4_trusted_deny_installs);
	if (pmac_active)
		atomic_add(pmac_active, &p4_trusted_pmac_guards);
	state->trusted_ro_slots = ro;
	state->trusted_deny_slots = deny;
	p4_trusted_peak_guards = max(p4_trusted_peak_guards, ro);
	p4_trusted_peak_deny_guards = max(p4_trusted_peak_deny_guards, deny);
	if (!same_pmp || !same_pmac || base_changed)
		asm volatile("fence iorw, iorw; fence.i" ::: "memory");
	if (other)
		raw_spin_unlock(&other->lock);
	return true;

no_budget:
	if (cpu < P4_TRUSTED_CACHE_CPUS) {
		struct p4_trusted_cpu_plan *cplan = &ctx->tcache.plan[cpu];

		cplan->map_gen = ctx->map_gen;
		cplan->perm_gen = ctx->perm_gen;
		cplan->hw_gen = p4_pmac_hw_gen;
		cplan->va_resv_gen = cur_va_gen;
		cplan->pmp_budget = pmp_budget;
		cplan->pmac_nr = state->pmac_trusted_nr;
		cplan->ok = false;
		cplan->valid = true;
	}
	p4_trusted_budget_needed = max(p4_trusted_budget_needed, ng + 2);
	atomic_inc(&p4_trusted_budget_fallbacks);
	goto unlock;

readback_failure:
	if (cpu < P4_TRUSTED_CACHE_CPUS)
		ctx->tcache.plan[cpu].valid = false;
	atomic_inc(&p4_trusted_readback_fallbacks);
	for (s = 0; s < state->pmac_trusted_nr; s++) {
		p4_pmac_set_slot(state->pmac_trusted_slots[s], P4_PMAC_GAP_OFF, 0);
		state->pmac_trusted_plan[s] = (struct p4_pmac_entry){ 0, P4_PMAC_GAP_OFF };
	}
	bitmap_zero(state->pmac_trusted_deny, P4_MMU_USER_SLOTS);
	bitmap_zero(state->pmac_trusted_ro, P4_MMU_USER_SLOTS);
	p4_pmp_clear_dyn(cpu);
unlock:
	if (other)
		raw_spin_unlock(&other->lock);
	return false;
}


/*
 * Program per-hart dynamic PMP slots from ctx using shared maximal-NAPOT
 * coalescing, prioritizing hint_slot/xip_hint_slot/PC/SP before sweeping apertures.
 */
static __p4_sram_text void p4_pmp_load_ctx_locked(unsigned int cpu, struct esp32p4_mmu_ctx *ctx,
				   u32 hint_slot, u32 xip_hint_slot,
				   unsigned long keep_pc, unsigned long keep_sp)
{
	struct p4_cpu_state *state = &p4_cpus[cpu];
	const struct p4_pmp_perm_map *eff_map;
	struct p4_pmp_range range;
	u32 seeds[3], xseeds[2];
	int nr_seeds = 0, nr_xseeds = 0, i;
	u32 s = 0, xs = 0, bm;

	if (READ_ONCE(p4_trusted_enabled) && state->trusted_wide && ctx) {
		if (p4_trusted_install_locked(cpu, ctx, hint_slot, true)) {
			if (state->pmp_table.used > 0 &&
			    (xip_hint_slot >= P4_MMU_FLASH_XIP_SLOTS ||
			     p4_pmp_addr_covered_locked(&state->pmp_table,
							P4_MMU_FLASH_XIP_START,
							xip_hint_slot, NULL)))
				return;
		} else {
			p4_pmp_clear_dyn(cpu);
		}
	} else {
		p4_pmp_clear_dyn(cpu);
		if (!ctx)
			return;
		p4_trusted_install_locked(cpu, ctx, hint_slot, false);
	}
	eff_map = state->trusted_wide ? &p4_trusted_empty_map :
		  p4_pmp_effective_map_locked(ctx);

	if (xip_hint_slot < P4_MMU_FLASH_XIP_SLOTS)
		xseeds[nr_xseeds++] = xip_hint_slot;
	if (p4_pmp_addr_in_range((u32)keep_pc, P4_MMU_FLASH_XIP_START,
				 P4_MMU_FLASH_XIP_END - P4_MMU_FLASH_XIP_START))
		xseeds[nr_xseeds++] = ((u32)keep_pc - P4_MMU_FLASH_XIP_START) >> PAGE_SHIFT;
	for (i = 0; i < nr_xseeds &&
		    state->pmp_table.used < state->pmp_table.nr_slots; i++) {
		if (!p4_pmp_addr_covered_locked(&state->pmp_table,
						P4_MMU_FLASH_XIP_START,
						xseeds[i], NULL) &&
		    p4_pmp_select_xip_range(ctx, xseeds[i], &range))
			p4_pmp_apply_range_locked(state, &range, keep_pc, keep_sp,
						  false, 0);
	}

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

	while (xs < P4_MMU_FLASH_XIP_SLOTS &&
	       state->pmp_table.used < state->pmp_table.nr_slots) {
		u32 jump = xs + 1U;

		xs = find_next_bit((const unsigned long *)ctx->xip_perm_map.present,
				   P4_MMU_FLASH_XIP_SLOTS, xs);
		if (xs >= P4_MMU_FLASH_XIP_SLOTS)
			break;
		if (p4_pmp_addr_covered_locked(&state->pmp_table,
					       P4_MMU_FLASH_XIP_START, xs, &jump)) {
			xs = jump;
			continue;
		}
		if (!p4_pmp_select_xip_range(ctx, xs, &range)) {
			xs++;
			continue;
		}
		p4_pmp_apply_range_locked(state, &range, keep_pc, keep_sp, false, 0);
		xs = range.start_slot + range.nr_slots;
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

/*
 * Both adjacent pages must be installed in the current context. Restrict
 * precisely the R half with PMAC before installing the common RW PMP.
 * A missing, executable, remapped or kernel-reserved page is not eligible.
 */
/*
 * Represent a fully mapped aligned extent as RW PMP plus one naturally
 * aligned PMAC read-only subrange. No executable or absent pages are
 * admitted. Both the grant and the guard must fit NAPOT exactly.
 */
static bool p4_pmac_rw_plan(const struct p4_pmp_perm_map *map, u32 slot,
			  u32 nr, struct p4_pmac_gap_plan *plan)
{
	const u8 rw = P4_PMP_R | P4_PMP_W;
	const u32 base = P4_MMU_USER_START >> PAGE_SHIFT;
	u32 first, i, ro = 0, count = 0;

	if (slot >= P4_MMU_USER_SLOTS || (nr != 2 && nr != 4))
		return false;
	first = ((base + slot) & ~(nr - 1)) - base;
	if (first > P4_MMU_USER_SLOTS - nr)
		return false;
	for (i = first; i < first + nr; i++) {
		u8 perm = p4_pmp_perm_map_get(map, i);

		if (test_bit(i, p4_kernel_va_bm))
			return false;
		if (perm == P4_PMP_R) {
			if (!count)
				ro = i;
			else if (ro + count != i)
				return false;
			count++;
		} else if (perm != rw) {
			return false;
		}
	}
	if (!count || count == nr || !is_power_of_2(count) ||
	    ((base + ro) & (count - 1)))
		return false;

	*plan = (struct p4_pmac_gap_plan) {
		.grant = {
			.start_slot = first, .nr_slots = nr,
			.base = (base + first) << PAGE_SHIFT,
			.size = nr << PAGE_SHIFT, .order = ilog2(nr), .perms = rw,
		},
		.hole = ro, .nr_holes = count, .readonly = true,
	};
	return true;
}

static bool p4_pmac_gap_select_locked(unsigned int cpu,
				      const struct esp32p4_mmu_ctx *ctx,
				      const struct p4_pmp_perm_map *map,
				      u32 slot, struct p4_pmp_range *range)
{
	struct p4_cpu_state *state = &p4_cpus[cpu];
	struct p4_pmac_gap_plan plan;
	unsigned int free = P4_PMAC_GAP_NR, i;
	u32 lo, size, addr, cfg;
	u8 wanted;

	lockdep_assert_held(&ctx->lock);
	lockdep_assert_held(&p4_hw_lock);
	if (p4_pmp_hw_slots != 16 || !test_bit(cpu, &p4_pmac_gap_verified[0]))
		return false;

	for (i = 0; i < min_t(unsigned int, state->pmac_trusted_nr, 2U); i++) {
		struct p4_pmac_gap_plan *p = &state->pmac_gap[i];
		u32 first, end, hole, after;

		if (!p->nr_holes) {
			if (free == P4_PMAC_GAP_NR && test_bit(cpu, &p4_pmac_gap_verified[i]))
				free = i;
			continue;
		}
		first = p->grant.start_slot;
		end = first + p->grant.nr_slots;
		hole = p->hole;
		after = hole + p->nr_holes;
		if (slot < first || slot >= end)
			continue;
		if (p->readonly) {
			struct p4_pmac_gap_plan exact;

			if (!p4_pmac_rw_plan(map, slot, p->grant.nr_slots, &exact) ||
			    exact.grant.base != p->grant.base || exact.hole != hole ||
			    exact.nr_holes != p->nr_holes) {
				p4_pmp_clear_dyn(cpu);
				return false;
			}
			*range = p->grant;
			return true;
		}
		if (slot >= hole && slot < after)
			return false;
		wanted = p->grant.perms;
		if ((first < hole &&
		     !p4_pmp_buddy_match_words(map, first, hole - first,
					       wanted & P4_PMP_R ? ~0U : 0,
					       wanted & P4_PMP_W ? ~0U : 0,
					       wanted & P4_PMP_X ? ~0U : 0)) ||
		    (after < end &&
		     !p4_pmp_buddy_match_words(map, after, end - after,
					       wanted & P4_PMP_R ? ~0U : 0,
					       wanted & P4_PMP_W ? ~0U : 0,
					       wanted & P4_PMP_X ? ~0U : 0)) ||
		    find_next_bit((const unsigned long *)ctx->perm_map.present,
				  after, hole) < after ||
		    find_next_bit(p4_hw_installed_bm, after, hole) < after) {
			p4_pmp_clear_dyn(cpu);
			return false;
		}
		*range = p->grant;
		return true;
	}

	/*
	 * A negative scan is useful only until permissions or remapped
	 * slots change. This drops search hints, never PMP permissions.
	 */
	if (state->pmac_scan_ctx != ctx ||
	    state->pmac_scan_map_gen != ctx->map_gen ||
	    state->pmac_scan_perm_gen != ctx->perm_gen ||
	    state->pmac_scan_hw_gen != p4_pmac_hw_gen) {
		bitmap_zero(state->pmac_gap_scanned, P4_MMU_USER_SLOTS);
		state->pmac_scan_ctx = ctx;
		state->pmac_scan_map_gen = ctx->map_gen;
		state->pmac_scan_perm_gen = ctx->perm_gen;
		state->pmac_scan_hw_gen = p4_pmac_hw_gen;
		atomic_inc(&p4_pmac_retry_generations);
	}

	/* Search each candidate page at most once for these unchanged inputs. */
	if (free == P4_PMAC_GAP_NR || slot >= P4_MMU_USER_SLOTS)
		return false;
	wanted = p4_pmp_perm_map_get(map, slot);
	if (wanted != (P4_PMP_R | P4_PMP_X) &&
	    wanted != P4_PMP_R && wanted != (P4_PMP_R | P4_PMP_W))
		return false;
	if (__test_and_set_bit(slot, state->pmac_gap_scanned))
		return false;
	atomic_inc(&p4_pmac_gap_searches);
	if (wanted == (P4_PMP_R | P4_PMP_X)) {
		if (!p4_pmac_psram_gap_plan(ctx, map, slot, &plan, wanted))
			return false;
	} else {
		struct p4_pmac_gap_plan data_gap;
		unsigned int saves = p4_pmac_psram_gap_plan(ctx, map, slot,
							    &data_gap, wanted);

		/*
		 * When the empty-gap plan saves multiple PMP entries, prefer
		 * it over spending a guard on a mixed pair.
		 */
		if (saves > 1 ||
		    (!p4_pmac_rw_plan(map, slot, 4, &plan) &&
		     !p4_pmac_rw_plan(map, slot, 2, &plan))) {
			if (!saves)
				return false;
			plan = data_gap;
		}
		if (plan.readonly) {
			unsigned int ro_guard;

			for (ro_guard = 0; ro_guard < min_t(unsigned int, state->pmac_trusted_nr, 2U); ro_guard++)
				if (!state->pmac_gap[ro_guard].nr_holes &&
				    test_bit(cpu, &p4_pmac_gap_verified[ro_guard]) &&
				    test_bit(cpu, &p4_pmac_ro_verified[ro_guard]))
					break;
			if (ro_guard == min_t(unsigned int, state->pmac_trusted_nr, 2U)) {
				if (!saves)
					return false;
				plan = data_gap;
			} else {
				free = ro_guard;
			}
		}
	}

	/*
	 * Do not shrink an already useful PMP range extending past an R/RW
	 * pair just to consume a PMAC slot.
	 */
	if (plan.readonly) {
		const struct p4_pmp_table_state *t = &state->pmp_table;
		u32 end = plan.grant.base + plan.grant.size;
		u32 bm = t->valid_bm;

		while (bm) {
			u32 index = p4_pmp_ctz32(bm);
			u32 start = t->base[index];
			u32 stop = start + t->size[index];

			bm &= ~(1U << index);
			if (start < end && plan.grant.base < stop &&
			    (start < plan.grant.base || end < stop))
				return false;
		}
	}
	/* Do not let one guarded grant depend on another PMA's lifetime. */
	for (i = 0; i < P4_PMAC_GAP_NR; i++) {
		const struct p4_pmac_gap_plan *p = &state->pmac_gap[i];

		if (p->nr_holes &&
		    p->grant.base < plan.grant.base + plan.grant.size &&
		    plan.grant.base < p->grant.base + p->grant.size)
			return false;
	}
	lo = P4_MMU_USER_START + (plan.hole << PAGE_SHIFT);
	size = plan.nr_holes << PAGE_SHIFT;
	addr = p4_pmp_napot_addr(lo, size);
	cfg = plan.readonly ? P4_PMAC_GAP_RO : P4_PMAC_GAP_DENY;
	p4_pmac_gap_program(state, free, cfg, addr);
	state->pmac_gap[free] = plan;
	p4_hw_gen_bump_all();
	if (plan.readonly) {
		atomic_inc(&p4_pmac_rw_installs);
		if (plan.grant.nr_slots == 4)
			atomic_inc(&p4_pmac_rw_wide_installs);
	} else if (plan.grant.perms != (P4_PMP_R | P4_PMP_X)) {
		atomic_inc(&p4_pmac_data_gap_installs);
	}
	*range = plan.grant;
	atomic_inc(&p4_pmac_gap_installs);
	return true;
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

	/* A fault here while full means the address needs the standard path. */
	if (state->trusted_wide) {
		p4_trusted_uncertified(P4_TRUSTED_STD_REFILL);
		p4_pmp_clear_dyn(cpu);
	}
	eff_map = p4_pmp_effective_map_locked(ctx);
	if (!state->trusted_wide && p4_pmac_gap_select_locked(cpu, ctx, eff_map, uslot, &range)) {
		bool changed = p4_pmp_apply_range_locked(state, &range, keep_pc, keep_sp,
							true, t0);

		if (changed || p4_pmp_slot_perms_locked(&state->pmp_table, uslot)) {
			atomic_inc(&p4_pmac_gap_uses);
			if (state->pmac_gap[0].nr_holes && state->pmac_gap[1].nr_holes)
				atomic_inc(&p4_pmac_gap_double);
			return true;
		}
		p4_pmp_clear_dyn(cpu);
	}
	if (!p4_pmp_select_range(eff_map, P4_MMU_USER_START,
				 P4_MMU_USER_SLOTS, PAGE_SHIFT, uslot, &range))
		return false;

	p4_pmp_apply_range_locked(state, &range, keep_pc, keep_sp, true, t0);
	return true;
}

static bool p4_pmp_refill_xip_locked(unsigned int cpu,
				     struct esp32p4_mmu_ctx *ctx,
				     u32 xslot, unsigned long keep_pc,
				     unsigned long keep_sp)
{
	struct p4_cpu_state *state = &p4_cpus[cpu];
	struct p4_pmp_range range;
	u32 t0 = (u32)csr_read(CSR_CYCLE);

	lockdep_assert_held(&ctx->lock);
	lockdep_assert_held(&p4_hw_lock);

	if (!p4_pmp_select_xip_range(ctx, xslot, &range))
		return false;

	p4_pmp_apply_range_locked(state, &range, keep_pc, keep_sp, true, t0);
	return true;
}

/* Out-of-aperture hint; never use it to index either software map. */
#define P4_PMP_SIGRETURN_HINT (P4_MMU_FLASH_XIP_SLOTS + 1U)
static atomic_t st_sigreturn_grants;

static bool p4_pmp_refill_sigreturn_locked(unsigned int cpu,
					  unsigned long pc, unsigned long sp)
{
	const struct p4_pmp_range range = {
		.base = (u32)(unsigned long)esp32p4_sigreturn_trampoline,
		.size = P4_PMP_GRANULE,
		.perms = P4_PMP_R | P4_PMP_X,
	};

	/* Keep exactly the old minimum-granule RX grant, never a wider range. */
	if (!p4_pmp_apply_range_locked(&p4_cpus[cpu], &range, pc, sp, false, 0))
		return false;
	asm volatile("fence iorw, iorw" ::: "memory");
	atomic_inc(&st_sigreturn_grants);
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

		if (peer == cpu || !p4_cpu_has_grants_locked(peer))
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

static __p4_sram_text bool p4_ctx_hw_matches_locked(const struct esp32p4_mmu_ctx *ctx)
{
	unsigned long s = 0;
	const unsigned long *bm = (const unsigned long *)ctx->perm_map.present;

	while ((s = find_next_bit(bm, P4_MMU_USER_SLOTS, s)) < P4_MMU_USER_SLOTS) {
		if (!p4_slot_matches_perms_locked(s, ctx->slot_phys[s],
						  p4_pmp_perm_map_get(&ctx->perm_map, s)))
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

static bool p4_complete_unmaps_impl_locked(bool skip_local_revoke)
{
	unsigned int slot;
	bool did_unmap = false;

	if (!cpumask_empty(&p4_pending_harts))
		return false;
	for_each_set_bit(slot, p4_pending_unmaps, P4_MMU_USER_SLOTS) {
		int ret = p4_hw_user_unmap_locked_impl(slot, skip_local_revoke);

		/* The unmap queued a new withdrawal; leave this slot for its IPI. */
		if (ret == -EAGAIN && !cpumask_empty(&p4_pending_harts))
			return did_unmap;
		if (ret)
			panic("ESP32-P4 MMU: cannot invalidate user slot %u: %d", slot, ret);
		__clear_bit(slot, p4_pending_unmaps);
		did_unmap = true;
	}
	return did_unmap;
}

static void p4_complete_unmaps_locked(void)
{
	p4_complete_unmaps_impl_locked(false);
}

static void p4_quiesce_local_locked(unsigned int cpu)
{
	p4_revoke_local_locked(cpu);
	asm volatile("fence.i" ::: "memory");
	if (unlikely(p4_retire_peer.step[P4_RETIRE_PEER_HELD].order &&
		     !p4_retire_peer.step[P4_RETIRE_PEER_REVOKED].order &&
		     !p4_retire_peer.step[P4_RETIRE_CACHE_BEGIN].order &&
		     p4_retire_peer.peer == cpu &&
		     p4_slot_matches_locked(p4_retire_peer.slot, p4_retire_peer.frame) &&
		     !p4_cpu_grants_slot_locked(cpu, p4_retire_peer.slot)))
		p4_retire_mark_locked(&p4_retire_peer, P4_RETIRE_PEER_REVOKED, 0);
	if (unlikely(p4_admission_peer.step[P4_ADMISSION_REQUESTED].order &&
		     !p4_admission_peer.step[P4_ADMISSION_ACKNOWLEDGED].order &&
		     p4_admission_peer.peer == cpu &&
		     cpumask_test_cpu(cpu, &p4_pending_harts) &&
		     !p4_cpu_has_grants_locked(cpu)))
		p4_retire_mark_locked(&p4_admission_peer, P4_ADMISSION_ACKNOWLEDGED, 0);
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

/*
 * Called under the PTE shadow lock, before committing changed shadow state.
 * The IPI path clears and checks the CSR before dropping its pending bit.
 * The existing TLB flush completes remote revocation and defers remaps.
 */
static void p4_trusted_pte_changed_locked(const struct esp32p4_mmu_ctx *ctx,
					  u32 slot)
{
	unsigned int cpu = smp_processor_id(), peer;

	raw_spin_lock(&p4_hw_lock);
	for_each_online_cpu(peer)
		if (peer != cpu && p4_trusted_covers(&p4_cpus[peer], slot) &&
		    (test_bit(slot, p4_hw_installed_bm) ||
		     p4_cpus[peer].admitted_ctx == ctx))
			p4_request_quiesce_locked(peer);
	if (p4_trusted_covers(&p4_cpus[cpu], slot))
		p4_revoke_local_locked(cpu);
	raw_spin_unlock(&p4_hw_lock);
}

static void p4_trusted_cow_shared_locked(const struct esp32p4_mmu_ctx *ctx,
					 u32 slot)
{
	unsigned int cpu = smp_processor_id(), peer;

	raw_spin_lock(&p4_hw_lock);
	for_each_online_cpu(peer) {
		struct p4_cpu_state *p = &p4_cpus[peer];

		if (!p4_trusted_covers(p, slot) || test_bit(slot, p->trusted_ro))
			continue;
		if (p->admitted_ctx && p->admitted_ctx != ctx) {
			WRITE_ONCE(p->admitted_ctx->perm_gen,
				   p->admitted_ctx->perm_gen + 1U);
			WRITE_ONCE(p->admitted_ctx->revoke_gen,
				   p->admitted_ctx->revoke_gen + 1U);
			WRITE_ONCE(p->admitted_ctx->tcache.dirty_all, true);
		}
		if (peer == cpu)
			p4_revoke_local_locked(peer);
		else
			p4_request_quiesce_locked(peer);
	}
	raw_spin_unlock(&p4_hw_lock);
}

static void p4_trusted_owner_switch_locked(unsigned int cpu)
{
	const struct esp32p4_mmu_ctx *ctx = p4_cpus[cpu].admitted_ctx;
	unsigned int peer;

	if (!READ_ONCE(p4_trusted_enabled) || !ctx)
		return;
	for_each_online_cpu(peer)
		if (peer != cpu && p4_cpus[peer].trusted_peer_ctx == ctx)
			p4_request_quiesce_locked(peer);
}

static bool p4_cpu_grants_slot_locked(unsigned int cpu, unsigned int slot)
{
	return p4_trusted_covers(&p4_cpus[cpu], slot) ||
	       p4_pmp_slot_covered_locked(&p4_cpus[cpu].pmp_table, slot, NULL);
}

static bool p4_peer_conflicts_locked(unsigned int peer,
				     const struct esp32p4_mmu_ctx *ctx,
				     unsigned int slot)
{
	struct esp32p4_mmu_ctx *pctx = p4_cpus[peer].admitted_ctx;
	bool compat;

	if (slot < P4_MMU_USER_SLOTS &&
	    p4_pmac_gap_contains(&p4_cpus[peer], slot))
		return true;
	if (!p4_cpu_has_grants_locked(peer) || !pctx)
		return false;
	if (slot < P4_MMU_USER_SLOTS &&
	    !p4_slot_matches_perms_locked(slot, ctx->slot_phys[slot],
					  p4_pmp_perm_map_get(&ctx->perm_map, slot))) {
		u16 phys = ctx->slot_phys[slot];
		bool want_write = !!(p4_pmp_perm_map_get(&ctx->perm_map, slot) & P4_PMP_W);
		unsigned int s;

		/* Threads or peers using the displaced VA slot or conflicting aliases. */
		if (!p4_slot_matches_locked(slot, phys) &&
		    p4_cpu_grants_slot_locked(peer, slot))
			return true;
		if (p4_phys_has_other_alias_locked(phys, slot)) {
			for_each_set_bit(s, p4_hw_installed_bm, P4_MMU_USER_SLOTS) {
				if (s == slot || p4_hw_installed_phys[s] != phys)
					continue;
				if ((want_write || test_bit(s, p4_hw_installed_writable)) &&
				    p4_cpu_grants_slot_locked(peer, s))
					return true;
			}
		}
	}
	if (ctx == pctx)
		return false;
	if (!raw_spin_trylock(&pctx->lock))
		return true;
	compat = p4_ctxs_compatible_locked(ctx, pctx);
	raw_spin_unlock(&pctx->lock);
	return !compat;
}

static int p4_wait_for_quiesce_impl(unsigned int cpu)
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

static int p4_wait_for_quiesce(unsigned int cpu)
{
	return p4_wait_for_quiesce_impl(cpu);
}

static __p4_sram_text int p4_admit_mm_txn_impl(struct mm_struct *mm, u32 slot, u32 xip_slot,
			   u8 need_perm, unsigned long pc, unsigned long sp)
{
	struct esp32p4_mmu_ctx *ctx = READ_ONCE(mm->context.p4_mmu);
	unsigned long flags, s;
	unsigned int cpu, peer;
	s64 delay_us = 0;
	bool new_admission;
	bool sigreturn = slot == P4_MMU_USER_SLOTS && xip_slot == P4_PMP_SIGRETURN_HINT;
	bool contended = false;
	int ret;

	mutex_lock(&p4_txn_mutex);
retry:
	ret = 0;
	cpu = get_cpu();
	raw_spin_lock_irqsave(&ctx->lock, flags);
	raw_spin_lock(&p4_hw_lock);
	if (slot < P4_MMU_USER_SLOTS) {
		if (!(p4_pmp_perm_map_get(&ctx->perm_map, slot) & need_perm)) {
			ret = -EAGAIN;
			goto out;
		}
	} else if (sigreturn ? (need_perm != P4_PMP_R && need_perm != P4_PMP_X) :
		   (xip_slot >= P4_MMU_FLASH_XIP_SLOTS ||
		    !(p4_pmp_perm_map_get(&ctx->xip_perm_map, xip_slot) & need_perm))) {
		ret = -EAGAIN;
		goto out;
	}

	if (cpumask_test_cpu(cpu, &p4_pending_harts))
		p4_quiesce_local_locked(cpu);
	if (slot < P4_MMU_USER_SLOTS &&
	    p4_write_claim_blocks_slot_locked(ctx->slot_phys[slot], slot)) {
		atomic_inc(&st_write_claim_yields);
		ret = -EAGAIN;
		goto out;
	}
	for_each_online_cpu(peer) {
		if (peer == cpu)
			continue;
		if (cpumask_test_cpu(peer, &p4_pending_harts))
			goto wait;
		if (!p4_peer_conflicts_locked(peer, ctx, slot))
			continue;
		if (p4_cpus[peer].state == P4_CPU_ADMITTED) {
			delay_us = ktime_us_delta(p4_cpus[peer].lease_until, ktime_get());
			if (delay_us > 0) {
				ret = -EAGAIN;
				goto out;
			}
		}
		contended = true;
		atomic_inc(&st_conflict_withdraws);
		if (unlikely(!p4_admission_peer.step[P4_ADMISSION_REQUESTED].order)) {
			p4_admission_peer.peer = peer;
			p4_retire_mark_locked(&p4_admission_peer, P4_ADMISSION_REQUESTED, 0);
		}
		/*
		 * An admission conflict need not touch this VA. Tie it to a
		 * retirement only when the peer has the exact installed slot
		 * and this context needs a different backing frame.
		 */
		if (unlikely(!p4_retire_peer.step[P4_RETIRE_PEER_HELD].order) &&
		    slot < P4_MMU_USER_SLOTS &&
		    test_bit(slot, p4_hw_installed_bm) &&
		    p4_hw_installed_phys[slot] != ctx->slot_phys[slot] &&
		    p4_cpu_grants_slot_locked(peer, slot))
			p4_retire_peer_held_locked(slot, p4_hw_installed_phys[slot], peer);
		p4_request_quiesce_locked(peer);
		goto wait;
	}

	new_admission = p4_cpus[cpu].admitted_mm != mm;
	{
		bool trusted_active = READ_ONCE(p4_trusted_enabled);
		bool preserve_pmp = !new_admission && !contended &&
				    p4_cpus[cpu].state == P4_CPU_ADMITTED &&
				    p4_cpus[cpu].admitted_ctx == ctx &&
				    p4_cpus[cpu].admitted_revoke_gen == ctx->revoke_gen &&
				    !trusted_active &&
				    slot < P4_MMU_USER_SLOTS &&
				    p4_cpus[cpu].pmp_table.used > 0;

		if (p4_ctx_hw_matches_locked(ctx)) {
			atomic_inc(&st_fastpath_unchanged_map);
		} else {
			atomic_inc(&st_mapping_txns);
			if (!preserve_pmp && !(trusted_active &&
					       p4_cpus[cpu].trusted_wide))
				p4_pmp_clear_dyn(cpu);
			if (slot < P4_MMU_USER_SLOTS) {
				u8 fperm = p4_pmp_perm_map_get(&ctx->perm_map, slot);

				ret = p4_hw_user_map_locked(slot, ctx->slot_phys[slot],
							    !!(fperm & P4_PMP_W),
							    ctx, fperm);
				if (ret == -EAGAIN) {
					if (!cpumask_empty(&p4_pending_harts)) {
						peer = cpumask_first(&p4_pending_harts);
						atomic_inc(&st_conflict_withdraws);
						goto wait;
					}
					goto revoke;
				}
				if (ret)
					goto revoke;
			}

			/* Never move or displace a conflicting alias just to prefill a non-faulting VA. */
			for_each_set_bit(s, (const unsigned long *)ctx->perm_map.present,
					 P4_MMU_USER_SLOTS) {
				u16 phys = ctx->slot_phys[s];
				u8 sp = p4_pmp_perm_map_get(&ctx->perm_map, s);
				bool w = !!(sp & P4_PMP_W);

				if (p4_pmac_gap_slot_held(s))
					continue;
				if (p4_slot_matches_perms_locked(s, phys, sp))
					continue;
				if (!p4_slot_matches_locked(s, phys) && test_bit(s, p4_hw_installed_bm))
					continue;
				if (!w && p4_write_claim_blocks_slot_locked(phys, s))
					continue;
				if (w ? (p4_find_any_alias_locked(phys, s) != P4_MMU_USER_SLOTS) :
					(p4_find_writable_alias_locked(phys, s) != P4_MMU_USER_SLOTS))
					continue;
				if (p4_slot_would_expose_peer_locked(cpu, s, ctx, w, sp))
					continue;
				ret = p4_hw_user_map_locked(s, phys, w, ctx, sp);
				if (ret == -EAGAIN)
					continue;
				if (ret)
					goto revoke;
			}
			asm volatile("fence.i" ::: "memory");
		}
		if (preserve_pmp) {
			if (!p4_pmp_refill_coalesced_locked(cpu, ctx, slot, pc, sp) ||
			    !p4_pmp_slot_covered_locked(&p4_cpus[cpu].pmp_table, slot, NULL))
				p4_pmp_load_ctx_locked(cpu, ctx, slot, xip_slot, pc, sp);
		} else {
			p4_pmp_load_ctx_locked(cpu, ctx, slot, xip_slot, pc, sp);
		}
	}
	if (sigreturn && !p4_pmp_refill_sigreturn_locked(cpu, pc, sp)) {
		ret = -EFAULT;
		goto revoke;
	}
	p4_cpus[cpu].state = P4_CPU_ADMITTED;
	p4_cpus[cpu].admitted_mm = mm;
	p4_cpus[cpu].admitted_ctx = ctx;
	p4_cpus[cpu].admitted_map_gen = ctx->map_gen;
	p4_cpus[cpu].admitted_perm_gen = ctx->perm_gen;
	p4_cpus[cpu].admitted_revoke_gen = ctx->revoke_gen;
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

static int p4_admit_mm_txn(struct mm_struct *mm, u32 slot, u32 xip_slot,
			   u8 need_perm, unsigned long pc, unsigned long sp)
{
	return p4_admit_mm_txn_impl(mm, slot, xip_slot, need_perm, pc, sp);
}

/* ---- Global VA Slot Reservation & Disjoint Allocator ---- */

static void p4_va_reserve_slots_locked(struct esp32p4_mmu_ctx *ctx,
				       unsigned int start, unsigned int nr)
{
	unsigned int s, end = min_t(unsigned int, start + nr, P4_MMU_USER_SLOTS);
	bool changed = false;

	lockdep_assert_held(&p4_va_lock);
	for (s = start; s < end; s++) {
		if (test_bit(s, p4_kernel_va_bm))
			continue;
		if (!__test_and_set_bit(s, ctx->va_resv_bm)) {
			p4_va_slot_refcnt[s]++;
			changed = true;
		}
	}
	if (changed)
		WRITE_ONCE(ctx->va_resv_gen, ctx->va_resv_gen + 1U);
}

static void p4_va_release_slots_locked(struct esp32p4_mmu_ctx *ctx,
				       unsigned int start, unsigned int nr)
{
	unsigned int s, end = min_t(unsigned int, start + nr, P4_MMU_USER_SLOTS);
	bool changed = false;

	lockdep_assert_held(&p4_va_lock);
	for (s = start; s < end; s++) {
		if (__test_and_clear_bit(s, ctx->va_resv_bm)) {
			WARN_ON_ONCE(p4_va_slot_refcnt[s] == 0);
			if (p4_va_slot_refcnt[s] > 0)
				p4_va_slot_refcnt[s]--;
			changed = true;
		}
	}
	if (changed)
		WRITE_ONCE(ctx->va_resv_gen, ctx->va_resv_gen + 1U);
}

static void p4_va_release_all(struct esp32p4_mmu_ctx *ctx)
{
	unsigned long flags;
	unsigned int s;

	raw_spin_lock_irqsave(&p4_va_lock, flags);
	for_each_set_bit(s, ctx->va_resv_bm, P4_MMU_USER_SLOTS) {
		WARN_ON_ONCE(p4_va_slot_refcnt[s] == 0);
		if (p4_va_slot_refcnt[s] > 0)
			p4_va_slot_refcnt[s]--;
	}
	bitmap_zero(ctx->va_resv_bm, P4_MMU_USER_SLOTS);
	ctx->stack_resv_start = 0;
	ctx->stack_resv_nr = 0;
	ctx->brk_resv_start = 0;
	ctx->brk_resv_nr = 0;
	ctx->layout_ready = false;
	WRITE_ONCE(ctx->va_resv_gen, ctx->va_resv_gen + 1U);
	raw_spin_unlock_irqrestore(&p4_va_lock, flags);
}

static void p4_va_mark_range(unsigned long *bm, unsigned long start, unsigned long end)
{
	unsigned int s0, s1;

	start = max(start, P4_MMU_USER_START);
	end = min(end, P4_MMU_USER_END);
	if (start >= end)
		return;
	s0 = (start - P4_MMU_USER_START) >> PAGE_SHIFT;
	s1 = PAGE_ALIGN(end - P4_MMU_USER_START) >> PAGE_SHIFT;
	if (s1 > P4_MMU_USER_SLOTS)
		s1 = P4_MMU_USER_SLOTS;
	if (s1 > s0)
		bitmap_set(bm, s0, s1 - s0);
}

static void p4_va_build_vma_bitmap(struct mm_struct *mm, unsigned long *bm,
				   bool with_gaps)
{
	VMA_ITERATOR(vmi, mm, 0);
	struct vm_area_struct *vma;

	bitmap_zero(bm, P4_MMU_USER_SLOTS);
	for_each_vma(vmi, vma) {
		unsigned long start = with_gaps ? vm_start_gap(vma) : vma->vm_start;
		unsigned long end = with_gaps ? vm_end_gap(vma) : vma->vm_end;

		p4_va_mark_range(bm, start, end);
	}
	if (with_gaps)
		bitmap_or(bm, bm, p4_kernel_va_bm, P4_MMU_USER_SLOTS);
}

static void p4_va_sync_mm_resv(struct mm_struct *mm, struct esp32p4_mmu_ctx *ctx)
{
	DECLARE_BITMAP(want, P4_MMU_USER_SLOT_CAP);
	DECLARE_BITMAP(pte_bm, P4_MMU_USER_SLOT_CAP);
	unsigned long flags;
	unsigned int s;

	p4_va_build_vma_bitmap(mm, want, false);

	raw_spin_lock_irqsave(&ctx->lock, flags);
	bitmap_copy(pte_bm, (const unsigned long *)ctx->perm_map.present,
		    P4_MMU_USER_SLOTS);
	raw_spin_unlock_irqrestore(&ctx->lock, flags);
	bitmap_or(want, want, pte_bm, P4_MMU_USER_SLOTS);

	raw_spin_lock_irqsave(&p4_va_lock, flags);
	if (ctx->stack_resv_nr)
		bitmap_set(want, ctx->stack_resv_start,
			   min_t(unsigned int, ctx->stack_resv_nr,
				 P4_MMU_USER_SLOTS - ctx->stack_resv_start));
	if (ctx->brk_resv_nr)
		bitmap_set(want, ctx->brk_resv_start,
			   min_t(unsigned int, ctx->brk_resv_nr,
				 P4_MMU_USER_SLOTS - ctx->brk_resv_start));
	bitmap_andnot(want, want, p4_kernel_va_bm, P4_MMU_USER_SLOTS);
	{
		bool changed = false;

		for (s = 0; s < P4_MMU_USER_SLOTS; s++) {
			bool had = test_bit(s, ctx->va_resv_bm);
			bool need = test_bit(s, want);

			if (had && !need) {
				__clear_bit(s, ctx->va_resv_bm);
				if (p4_va_slot_refcnt[s] > 0)
					p4_va_slot_refcnt[s]--;
				changed = true;
			} else if (!had && need) {
				__set_bit(s, ctx->va_resv_bm);
				p4_va_slot_refcnt[s]++;
				changed = true;
			}
		}
		if (changed)
			WRITE_ONCE(ctx->va_resv_gen, ctx->va_resv_gen + 1U);
		raw_spin_unlock_irqrestore(&p4_va_lock, flags);
	}
}

static bool p4_va_range_mm_free(const unsigned long *mm_used_bm,
				unsigned int s, unsigned int nr)
{
	if (!mm_used_bm)
		return true;
	return find_next_bit(mm_used_bm, s + nr, s) >= s + nr;
}

static bool p4_va_find_aligned_range_locked(const unsigned long *mm_used_bm,
					    unsigned int min_slot, unsigned int max_slot,
					    unsigned int nr, unsigned int align,
					    unsigned int residue, bool topdown,
					    unsigned int *out_slot, bool *out_disjoint)
{
	unsigned int best_slot = 0, best_max = UINT_MAX, best_sum = UINT_MAX;
	unsigned int first, last, mask = align - 1;
	bool found = false;
	unsigned int s, k;

	lockdep_assert_held(&p4_va_lock);
	if (!nr || max_slot <= min_slot || nr > max_slot - min_slot)
		return false;

	if (!mm_used_bm)
		mm_used_bm = p4_kernel_va_bm;

	/* The first slot of a legal range must have the requested alignment residue. */
	first = min_slot + ((residue - min_slot) & mask);
	last = max_slot - nr;
	if (first > last)
		return false;
	last -= (last - residue) & mask;

	/* First zero-overlap range wins. Otherwise minimize peak, then sum. */
	for (s = topdown ? last : first; ; s = topdown ? s - align : s + align) {
		unsigned int mx = 0, sum = 0;

		if (p4_va_range_mm_free(mm_used_bm, s, nr)) {
			for (k = 0; k < nr; k++) {
				unsigned int r = p4_va_slot_refcnt[s + k];

				mx = max(mx, r);
				sum += r;
				if (mx > best_max || (mx == best_max && sum >= best_sum))
					break;
			}
			if (k == nr) {
				best_slot = s;
				best_max = mx;
				best_sum = sum;
				found = true;
				if (!mx)
					break;
			}
		}
		if (s == (topdown ? first : last))
			break;
	}

	if (!found)
		return false;
	*out_slot = best_slot;
	*out_disjoint = !best_max;
	return true;
}

static bool p4_va_find_range_locked(const unsigned long *mm_used_bm,
				    unsigned int min_slot, unsigned int max_slot,
				    unsigned int nr, bool topdown,
				    unsigned int *out_slot, bool *out_disjoint)
{
	return p4_va_find_aligned_range_locked(mm_used_bm, min_slot, max_slot,
					      nr, 1, 0, topdown, out_slot,
					      out_disjoint);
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
	ctx->revoke_gen = 1;
	ctx->tcache.dirty_all = true;
	WRITE_ONCE(mm->context.p4_mmu, ctx);
	return 0;
}

int esp32p4_mmu_dup_mmap(struct mm_struct *oldmm, struct mm_struct *mm)
{
	struct esp32p4_mmu_ctx *old_ctx = oldmm ? READ_ONCE(oldmm->context.p4_mmu) : NULL;
	struct esp32p4_mmu_ctx *ctx = mm ? READ_ONCE(mm->context.p4_mmu) : NULL;
	unsigned long flags;
	unsigned int s;

	if (!old_ctx || !ctx)
		return 0;

	raw_spin_lock_irqsave(&p4_va_lock, flags);
	ctx->stack_top = old_ctx->stack_top;
	ctx->stack_resv_start = old_ctx->stack_resv_start;
	ctx->stack_resv_nr = old_ctx->stack_resv_nr;
	ctx->brk_resv_start = old_ctx->brk_resv_start;
	ctx->brk_resv_nr = old_ctx->brk_resv_nr;
	ctx->layout_ready = old_ctx->layout_ready;
	for_each_set_bit(s, old_ctx->va_resv_bm, P4_MMU_USER_SLOTS) {
		if (!__test_and_set_bit(s, ctx->va_resv_bm))
			p4_va_slot_refcnt[s]++;
	}
	raw_spin_unlock_irqrestore(&p4_va_lock, flags);
	if (READ_ONCE(p4_trusted_enabled)) {
		bool need_wait = false;
		unsigned int cpu, peer;

		raw_spin_lock_irqsave(&old_ctx->lock, flags);
		old_ctx->effective_map_valid = false;
		old_ctx->tcache.cls_valid = false;
		old_ctx->tcache.runs_valid = false;
		old_ctx->tcache.dirty_all = true;
		WRITE_ONCE(old_ctx->perm_gen, old_ctx->perm_gen + 1U);
		WRITE_ONCE(old_ctx->revoke_gen, old_ctx->revoke_gen + 1U);
		raw_spin_unlock_irqrestore(&old_ctx->lock, flags);

retry_dup_quiesce:
		raw_spin_lock_irqsave(&p4_hw_lock, flags);
		cpu = smp_processor_id();
		for_each_online_cpu(peer) {
			if (!p4_cpus[peer].trusted_wide ||
			    p4_cpus[peer].admitted_mm != oldmm)
				continue;
			if (peer == cpu) {
				p4_revoke_local_locked(peer);
			} else {
				p4_request_quiesce_locked(peer);
				need_wait = true;
				break;
			}
		}
		raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
		if (need_wait) {
			need_wait = false;
			if (!p4_wait_for_quiesce(peer))
				goto retry_dup_quiesce;
		}
	}
	return 0;
}

void esp32p4_mmu_exit_mmap(struct mm_struct *mm)
{
	struct esp32p4_mmu_ctx *ctx;

	if (!mm)
		return;
	ctx = READ_ONCE(mm->context.p4_mmu);
	if (ctx)
		p4_va_release_all(ctx);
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

	p4_va_release_all(ctx);

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	if (p4_eff_perm_ctx == ctx)
		p4_eff_perm_ctx = NULL;
	for (c = 0; c < nr_cpu_ids; c++) {
		if (p4_cpus[c].admitted_ctx == ctx || p4_cpus[c].trusted_peer_ctx == ctx) {
			if (c == smp_processor_id() && p4_cpu_has_grants_locked(c))
				p4_pmp_clear_dyn(c);
			else if (p4_cpu_has_grants_locked(c))
				p4_request_quiesce_locked(c);
			if (p4_cpus[c].admitted_ctx == ctx) {
				p4_cpus[c].state = P4_CPU_WITHDRAWN;
				p4_cpus[c].admitted_mm = NULL;
				p4_cpus[c].admitted_ctx = NULL;
			}
			if (p4_cpus[c].trusted_peer_ctx == ctx)
				p4_cpus[c].trusted_peer_ctx = NULL;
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
		if (cpumask_test_cpu(cpu, &p4_pending_harts)) {
			p4_quiesce_local_locked(cpu);
		} else if (p4_cpus[cpu].state == P4_CPU_ADMITTED) {
			p4_cpus[cpu].state = P4_CPU_LAZY;
		} else if (p4_cpus[cpu].state != P4_CPU_LAZY) {
			p4_pmp_clear_dyn(cpu);
			p4_cpus[cpu].state = P4_CPU_IDLE;
			p4_cpus[cpu].admitted_mm = NULL;
			p4_cpus[cpu].admitted_ctx = NULL;
		}
		raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
		return;
	}

	ctx = READ_ONCE(next->context.p4_mmu);
	if (!ctx) {
		raw_spin_lock_irqsave(&p4_hw_lock, flags);
		p4_trusted_owner_switch_locked(cpu);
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

	if (p4_cpus[cpu].admitted_mm != next) {
		p4_trusted_owner_switch_locked(cpu);
		if (!cpumask_empty(&p4_pending_harts))
			goto revoke;
	}

	/* Fast path 1: same mm (active or lazy) & unchanged generations */
	if (p4_cpu_has_grants_locked(cpu) &&
	    p4_cpus[cpu].admitted_mm == next &&
	    p4_cpus[cpu].admitted_map_gen == ctx->map_gen &&
	    p4_cpus[cpu].admitted_perm_gen == ctx->perm_gen) {
		p4_cpus[cpu].state = P4_CPU_ADMITTED;
		atomic_inc(&st_fastpath_same_mm);
		raw_spin_unlock(&p4_hw_lock);
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		return;
	}

	/* Fast path 2: compatible with peers and HW MMU already matches */
	if (p4_ctx_hw_matches_locked(ctx) &&
	    p4_ctx_compatible_with_peers_locked(cpu, ctx)) {
		bool new_admission = (p4_cpus[cpu].admitted_mm != next);
		unsigned int peer;

		if (new_admission)
			p4_cpus[cpu].lease_until =
				ktime_add_us(ktime_get(), P4_ADMISSION_LEASE_US);
		p4_pmp_load_ctx_locked(cpu, ctx, P4_MMU_USER_SLOTS,
				       P4_MMU_FLASH_XIP_SLOTS, 0, 0);
		p4_cpus[cpu].state = P4_CPU_ADMITTED;
		p4_cpus[cpu].admitted_mm = next;
		p4_cpus[cpu].admitted_ctx = ctx;
		p4_cpus[cpu].admitted_map_gen = ctx->map_gen;
		p4_cpus[cpu].admitted_perm_gen = ctx->perm_gen;
		p4_cpus[cpu].admitted_revoke_gen = ctx->revoke_gen;
		atomic_inc(&st_fastpath_unchanged_map);
		if (new_admission) {
			for_each_online_cpu(peer) {
				if (peer != cpu &&
				    p4_cpus[peer].state == P4_CPU_ADMITTED &&
				    p4_cpus[peer].admitted_mm != next) {
					atomic_inc(&st_compat_admits);
					atomic_inc(&st_concurrent_compat_pairs);
				}
			}
		}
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

	/*
	 * Called with IRQs disabled on trap/syscall return to U-mode. Only
	 * `cpu` itself modifies p4_cpus[cpu] while `mm` is live; remote
	 * quiesce requests set p4_pending_harts and queue an async IPI that
	 * runs once MIE is re-enabled on mret, while PTE mutators advance
	 * ctx->map_gen/perm_gen. Skip p4_hw_lock on the unchanged fast path.
	 */
	smp_rmb();
	if (!cpumask_test_cpu(cpu, &p4_pending_harts) &&
	    (!ctx ||
	     (READ_ONCE(p4_cpus[cpu].state) == P4_CPU_ADMITTED &&
	      READ_ONCE(p4_cpus[cpu].admitted_mm) == mm &&
	      ((READ_ONCE(p4_cpus[cpu].admitted_map_gen) == READ_ONCE(ctx->map_gen) &&
		READ_ONCE(p4_cpus[cpu].admitted_perm_gen) == READ_ONCE(ctx->perm_gen)) ||
	       (READ_ONCE(p4_cpus[cpu].trusted_wide) &&
		READ_ONCE(p4_cpus[cpu].admitted_revoke_gen) == READ_ONCE(ctx->revoke_gen))))))
		return;

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	if (cpumask_test_cpu(cpu, &p4_pending_harts))
		p4_quiesce_local_locked(cpu);
	else if (ctx && (p4_cpus[cpu].state != P4_CPU_ADMITTED ||
			 p4_cpus[cpu].admitted_mm != mm ||
			 ((p4_cpus[cpu].admitted_map_gen != READ_ONCE(ctx->map_gen) ||
			   p4_cpus[cpu].admitted_perm_gen != READ_ONCE(ctx->perm_gen)) &&
			  !(p4_cpus[cpu].trusted_wide &&
			    p4_cpus[cpu].admitted_revoke_gen == READ_ONCE(ctx->revoke_gen)))))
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
	bool in_vmalloc = addr >= P4_MMU_VMALLOC_START && addr < P4_MMU_VMALLOC_END;
	int ret = 0;

	if (!in_vmalloc &&
	    !(IS_ENABLED(CONFIG_HIGHMEM) &&
	      p4_media_linear_end == P4_MMU_HIGHMEM_LINEAR_END &&
	      addr >= P4_MMU_PKMAP_START && addr < P4_MMU_KMAP_END))
		return;
	if (pte_raw & _PAGE_PRESENT) {
		if (!p4_pfn_to_psram_page(__page_val_to_pfn(pte_raw), &phys_page))
			panic("esp32p4-mmu: invalid vmalloc PTE %#lx at %#x",
			      pte_raw, va);
		entry = phys_page | P4_MMU_ACCESS_BIT | P4_MMU_VALID_BIT;
	}

	hw_slot = (va - P4_MMU_PSRAM_BASE) >> PAGE_SHIFT;
	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	old = p4_hw_mmu_read_slot(hw_slot) & P4_MMU_ENTRY_MASK;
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
		ret = p4_cache_wb_inval_va_mode(va, PAGE_SIZE, true);
		if (ret)
			goto out;
	}
	if (!entry) {
		p4_hw_mmu_clear_slot(hw_slot);
		if (in_vmalloc)
			atomic_inc(&st_vmalloc_slot_retires);
		goto out;
	}
	ret = p4_sync_linear_page(P4_MMU_PSRAM_BASE +
				  ((u32)phys_page << PAGE_SHIFT));
	if (ret)
		goto out;
	p4_hw_mmu_write_slot(hw_slot, phys_page);
	ret = esp32p4_vm_cache_invalidate_remap(va, PAGE_SIZE);
	if (!ret && in_vmalloc)
		atomic_inc(&st_vmalloc_slot_installs);
out:
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	/* A kernel PTE update cannot return an error to its caller. */
	if (ret)
		panic("esp32p4-mmu: vmalloc cache sync at %#x failed: %d", va, ret);
}

void __p4_sram_text esp32p4_mmu_update_pte(struct mm_struct *mm, unsigned long addr,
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

	ctx = READ_ONCE(mm->context.p4_mmu);
	if (!ctx)
		return;

	if (addr >= P4_MMU_FLASH_XIP_START && addr < P4_MMU_FLASH_XIP_END) {
		u32 xslot = (u32)((addr - P4_MMU_FLASH_XIP_START) >> PAGE_SHIFT);

		raw_spin_lock_irqsave(&ctx->lock, flags);
		if ((pte_raw & _PAGE_PRESENT) && (pte_raw & _PAGE_USER) &&
		    !(pte_raw & _PAGE_WRITE) &&
		    (__page_val_to_pfn(pte_raw) << PAGE_SHIFT) == (addr & PAGE_MASK) &&
		    (perms = p4_pte_to_pmp_perms(pte_raw)) != 0) {
			u8 old_perms = p4_pmp_perm_map_get(&ctx->xip_perm_map, xslot);

			if (old_perms != perms) {
				WRITE_ONCE(ctx->perm_gen, ctx->perm_gen + 1U);
				if (old_perms & ~perms)
					WRITE_ONCE(ctx->revoke_gen, ctx->revoke_gen + 1U);
			}
			ctx->xip_cap_cached = false;
			p4_pmp_perm_map_set(&ctx->xip_perm_map, xslot, true, perms);
		} else if (p4_pmp_perm_map_test(&ctx->xip_perm_map, xslot)) {
			ctx->xip_cap_cached = false;
			p4_pmp_perm_map_set(&ctx->xip_perm_map, xslot, false, 0);
			WRITE_ONCE(ctx->perm_gen, ctx->perm_gen + 1U);
			WRITE_ONCE(ctx->revoke_gen, ctx->revoke_gen + 1U);
		}
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		return;
	}

	if (!p4_user_range_usable(addr, 1))
		return;

	uslot = (u32)((addr - P4_MMU_USER_START) >> PAGE_SHIFT);
	{
		bool vma_writable = true;

		if ((pte_raw & _PAGE_PRESENT) && (pte_raw & _PAGE_USER)) {
			struct vm_area_struct *vma;

			rcu_read_lock();
			vma = vma_lookup(mm, addr);
			if (vma)
				vma_writable = !!(READ_ONCE(vma->vm_flags) & VM_WRITE);
			rcu_read_unlock();
		}
		raw_spin_lock_irqsave(&ctx->lock, flags);
		if ((pte_raw & _PAGE_PRESENT) && (pte_raw & _PAGE_USER) &&
		    p4_pfn_to_psram_page(__page_val_to_pfn(pte_raw), &phys_page) &&
		    (perms = p4_pte_to_pmp_perms(pte_raw)) != 0) {
			u8 old_perms = p4_pmp_perm_map_get(&ctx->perm_map, uslot);
			bool old_pres = p4_pmp_perm_map_test(&ctx->perm_map, uslot);
			bool old_vma_write = test_bit(uslot, ctx->vma_write_bm);
			bool trusted_user = !pte_special(__pte(pte_raw)) ||
					    is_zero_pfn(__page_val_to_pfn(pte_raw));

			if (!old_pres || ctx->slot_phys[uslot] != phys_page || old_perms != perms ||
			    trusted_user != test_bit(uslot, ctx->trusted_user_bm) ||
			    old_vma_write != vma_writable) {
				if (READ_ONCE(p4_trusted_enabled))
					p4_trusted_pte_changed_locked(ctx, uslot);
				ctx->effective_map_valid = false;
				__set_bit(uslot, ctx->tcache.dirty_bm);
			}
			if (READ_ONCE(p4_trusted_enabled) && !(perms & P4_PMP_W)) {
				unsigned long pfn = __page_val_to_pfn(pte_raw);

				if (pfn_valid(pfn) && !is_zero_pfn(pfn)) {
					struct page *page = pfn_to_page(pfn);
					struct folio *folio = page_folio(page);

					if (folio_test_anon(folio) && !PageAnonExclusive(page))
						p4_trusted_cow_shared_locked(ctx, uslot);
				}
			}
			__assign_bit(uslot, ctx->trusted_user_bm, trusted_user);
			__assign_bit(uslot, ctx->vma_write_bm, vma_writable);
			if (old_pres && ctx->slot_phys[uslot] != phys_page)
				__set_bit(uslot, ctx->hw_flush_bm);
			if (!old_pres || ctx->slot_phys[uslot] != phys_page)
				WRITE_ONCE(ctx->map_gen, ctx->map_gen + 1U);
			if (old_perms != perms || old_vma_write != vma_writable)
				WRITE_ONCE(ctx->perm_gen, ctx->perm_gen + 1U);
			if ((old_pres && ctx->slot_phys[uslot] != phys_page) ||
			    (old_perms & ~perms) ||
			    (!old_vma_write && vma_writable && !(perms & P4_PMP_W)) ||
			    (old_pres && test_bit(uslot, ctx->trusted_user_bm) && !trusted_user))
				WRITE_ONCE(ctx->revoke_gen, ctx->revoke_gen + 1U);
			p4_pmp_perm_map_set(&ctx->perm_map, uslot, true, perms);
			ctx->slot_phys[uslot] = phys_page;
			if (!old_pres && READ_ONCE(ctx->layout_ready)) {
				raw_spin_lock(&p4_va_lock);
				if (ctx->layout_ready)
					p4_va_reserve_slots_locked(ctx, uslot, 1);
				raw_spin_unlock(&p4_va_lock);
			}
		} else {
			if (p4_pmp_perm_map_test(&ctx->perm_map, uslot)) {
				if (READ_ONCE(p4_trusted_enabled))
					p4_trusted_pte_changed_locked(ctx, uslot);
				__set_bit(uslot, ctx->hw_flush_bm);
				__clear_bit(uslot, ctx->trusted_user_bm);
				__clear_bit(uslot, ctx->vma_write_bm);
				ctx->effective_map_valid = false;
				__set_bit(uslot, ctx->tcache.dirty_bm);
				p4_pmp_perm_map_set(&ctx->perm_map, uslot, false, 0);
				ctx->slot_phys[uslot] = 0;
				WRITE_ONCE(ctx->map_gen, ctx->map_gen + 1U);
				WRITE_ONCE(ctx->perm_gen, ctx->perm_gen + 1U);
				WRITE_ONCE(ctx->revoke_gen, ctx->revoke_gen + 1U);
			}
		}
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
	}
}

/* ---- TLB Invalidation Backend (Atomic-context safe!) ---- */

static void p4_flush_user_slots(struct mm_struct *mm, unsigned int first,
				unsigned int end)
{
	struct esp32p4_mmu_ctx *ctx = mm ? mm->context.p4_mmu : NULL;
	bool sync = !irqs_disabled();
	bool queued_any = false;
	cpumask_t pending;
	unsigned long flags;
	unsigned int cpu, peer, slot;

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	cpu = smp_processor_id();
	for (slot = first; slot < end; slot++) {
		if (ctx) {
			if (!test_bit(slot, ctx->hw_flush_bm))
				continue;
			__clear_bit(slot, ctx->hw_flush_bm);
		}
		if (!test_bit(slot, p4_hw_installed_bm))
			continue;
		for_each_online_cpu(peer) {
			if (!mm || p4_cpus[peer].admitted_mm == mm)
				continue;
			if (p4_cpus[peer].trusted_wide) {
				if (p4_cpus[peer].admitted_ctx &&
				    p4_pmp_perm_map_test(&p4_cpus[peer].admitted_ctx->perm_map, slot))
					break;
			} else if (p4_cpu_grants_slot_locked(peer, slot)) {
				break;
			}
		}
		if (peer >= nr_cpu_ids) {
			__set_bit(slot, p4_pending_unmaps);
			queued_any = true;
		}
	}
	for_each_online_cpu(peer)
		if (peer != cpu && p4_cpu_has_grants_locked(peer) &&
		    (!mm || p4_cpus[peer].admitted_mm == mm ||
		     (queued_any && p4_cpus[peer].trusted_wide)))
			p4_request_quiesce_locked(peer);

	/*
	 * TRM ch.9.3.3.1 System and Memory — External Memory Address Mapping:
	 * the external RAM MMU mapping is shared (TRM does not cover MSPI0
	 * slot registers or IPI ordering). Keep entries resident until all
	 * affected harts have revoked PMP; IRQ-off callers queue the async IPI
	 * and defer unmapping until quiescence completes.
	 */
	if (mm && ctx && p4_cpus[cpu].admitted_mm == mm &&
	    p4_cpus[cpu].trusted_wide && READ_ONCE(p4_trusted_enabled) &&
	    !cpumask_test_cpu(cpu, &p4_pending_harts) &&
	    cpumask_empty(&p4_pending_harts)) {
		bool did_unmap = p4_complete_unmaps_impl_locked(true);

		if (cpumask_empty(&p4_pending_harts) &&
		    p4_trusted_install_locked(cpu, ctx, P4_MMU_USER_SLOTS, true)) {
			if (did_unmap)
				asm volatile("fence.i" ::: "memory");
		} else {
			p4_quiesce_local_locked(cpu);
		}
	} else if (cpumask_test_cpu(cpu, &p4_pending_harts) || !mm ||
		   p4_cpus[cpu].admitted_mm == mm) {
		p4_quiesce_local_locked(cpu);
	} else {
		p4_complete_unmaps_locked();
	}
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
	unsigned int first, end_slot;
	unsigned long orig_start = start, orig_end = end;

	atomic_inc(&st_tlb_flushes);
	if (!mm || mm == &init_mm) {
		esp32p4_mmu_flush_tlb_kernel_range(start, end);
		return;
	}
	if (orig_start < P4_MMU_FLASH_XIP_END &&
	    orig_end > P4_MMU_FLASH_XIP_START)
		p4_flush_user_slots(mm, P4_MMU_USER_SLOTS, P4_MMU_USER_SLOTS);
	start = max(orig_start, P4_MMU_USER_START);
	end = min(orig_end, P4_MMU_USER_END);
	if (start < end) {
		struct esp32p4_mmu_ctx *ctx = READ_ONCE(mm->context.p4_mmu);

		first = (start - P4_MMU_USER_START) >> PAGE_SHIFT;
		end_slot = PAGE_ALIGN(end - P4_MMU_USER_START) >> PAGE_SHIFT;
		p4_flush_user_slots(mm, first, end_slot);

		if (ctx && !(mm == current->mm && current->in_execve)) {
			DECLARE_BITMAP(present_bm, P4_MMU_USER_SLOT_CAP);
			unsigned long flags;
			unsigned int s;

			raw_spin_lock_irqsave(&ctx->lock, flags);
			bitmap_copy(present_bm,
				    (const unsigned long *)ctx->perm_map.present,
				    P4_MMU_USER_SLOTS);
			raw_spin_unlock_irqrestore(&ctx->lock, flags);

			raw_spin_lock_irqsave(&p4_va_lock, flags);
			if (ctx->layout_ready) {
				for (s = first; s < end_slot; s++) {
					bool keep_stack = ctx->stack_resv_nr &&
						s >= ctx->stack_resv_start &&
						s < ctx->stack_resv_start + ctx->stack_resv_nr;
					bool keep_brk = ctx->brk_resv_nr &&
						s >= ctx->brk_resv_start &&
						s < ctx->brk_resv_start + ctx->brk_resv_nr;

					if (!keep_stack && !keep_brk &&
					    !test_bit(s, present_bm))
						p4_va_release_slots_locked(ctx, s, 1);
				}
			}
			raw_spin_unlock_irqrestore(&p4_va_lock, flags);
		}
	}
}

void esp32p4_mmu_flush_tlb_kernel_range(unsigned long start, unsigned long end)
{
	unsigned long a;

	atomic_inc(&st_tlb_flushes);
	if (start < P4_MMU_VMALLOC_START)
		start = P4_MMU_VMALLOC_START;
	if (end > P4_MMU_PSRAM_END)
		end = P4_MMU_PSRAM_END;
	for (a = start & PAGE_MASK; a < end; a += PAGE_SIZE) {
		u32 slot = (a - P4_MMU_PSRAM_BASE) >> PAGE_SHIFT;
		unsigned long flags;
		int ret = 0;

		/*
		 * vunmap clears each PTE before issuing this range flush.
		 * A cleared slot already had its cache retired while valid.
		 * Keep any remaining live slot stable while flushing it.
		 */
		raw_spin_lock_irqsave(&p4_hw_lock, flags);
		if (p4_hw_mmu_read_slot(slot) & P4_MMU_VALID_BIT)
			ret = p4_cache_wb_inval_va_mode(a, PAGE_SIZE, true);
		else
			atomic_inc(&st_kernel_flush_unmapped_skips);
		raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
		if (ret)
			panic("esp32p4-mmu: kernel range cache flush failed at %#lx: %d", a, ret);
	}
	asm volatile("fence.i" ::: "memory");
}

/* ---- Native Linux Page Fault & PMP Refill Handler ---- */

/*
 * Do not treat an MSPI0 bus error as a recoverable translation miss.
 * P4 rev1.3 TRM register 1.56 (mexstatus) distinguishes CPU bus faults
 * and load/store protection faults, not the peripheral or transaction.
 * The ESP-IDF hw_ver1 spi_mem_s_reg.h AXI_ERR_ADDR register is a shared
 * first-error address latch; it carries neither a hart nor an MMU-miss
 * cause. A matching address is not evidence of a retryable CPU fault.
 *
 * Publish a verified S-table translation before granting access in PMP.
 * Normal demand allocation and COW flow through the Linux fault handler.
 * An access fault with both grants already present must not republish
 * the mapping or broaden access solely on the basis of a CPU bus error.
 */

/* ESP32-P4 TRM rev1.3 Reg. 1.56; also rev3 TRM Reg. 2.67. */
#define P4_MEXSTATUS_EXPT_VLD	BIT(4)
#define P4_MEXSTATUS_BUS_ERR	BIT(8)
#define P4_MEXSTATUS_PMP_ERR	BIT(9)
#define P4_MEXSTATUS_FETCH_ERR	BIT(12)

static void p4_record_cpu_psram_fault(const struct pt_regs *regs,
				     unsigned long mexstatus, unsigned long hartid)
{
	atomic_t *count;
	bool mixed;

	if (!(mexstatus & P4_MEXSTATUS_EXPT_VLD))
		return;
	if (regs->cause == EXC_INST_ACCESS) {
		if (!(mexstatus & P4_MEXSTATUS_FETCH_ERR))
			return;
		mixed = false;
	} else {
		if (!(mexstatus & P4_MEXSTATUS_BUS_ERR))
			return;
		mixed = !!(mexstatus & P4_MEXSTATUS_PMP_ERR);
	}
	count = mixed ? &st_cpu_psram_mixed_faults : &st_cpu_psram_bus_faults;
	if (atomic_inc_return(count) == 1)
		pr_warn("esp32p4-mmu: first %sCPU fault in user PSRAM aperture: hart=%lu cause=%lu epc=%#lx badaddr=%#lx mexstatus=%#lx (downstream source unknown)\n",
			mixed ? "mixed bus/protection " : "bus ", hartid,
			regs->cause, regs->epc, regs->badaddr, mexstatus);
}

static void p4_handle_linux_fault(struct pt_regs *regs)
{
	handle_page_fault(regs);
}

bool __p4_sram_text esp32p4_mmu_handle_fault(struct pt_regs *regs,
					  unsigned long mexstatus,
					  unsigned long hartid)
{
	struct mm_struct *mm = current->mm;
	struct esp32p4_mmu_ctx *ctx;
	unsigned long orig_badaddr = regs->badaddr;
	unsigned long addr = orig_badaddr;
	unsigned long orig_cause = regs->cause;
	unsigned long pg_cause;
	u8 need_perm, perms;
	u32 uslot, admit_slot;
	unsigned int cpu;
	unsigned long flags;
	bool need_mm_fault;
	int ret;

	if (!user_mode(regs) || !mm)
		return false;

	atomic_inc(&st_page_faults);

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

	if (p4_pmp_addr_in_range((u32)addr,
				 (u32)(unsigned long)esp32p4_sigreturn_trampoline,
				 P4_PMP_GRANULE)) {
		bool admitted, granted = false;

		if (need_perm == P4_PMP_W)
			return false;
		cpu = get_cpu();
		raw_spin_lock_irqsave(&ctx->lock, flags);
		raw_spin_lock(&p4_hw_lock);
		admitted = cpumask_empty(&p4_pending_harts) &&
			   p4_cpus[cpu].state == P4_CPU_ADMITTED &&
			   p4_cpus[cpu].admitted_mm == mm &&
			   p4_cpus[cpu].admitted_map_gen == ctx->map_gen &&
			   p4_cpus[cpu].admitted_perm_gen == ctx->perm_gen;
		if (admitted)
			granted = p4_pmp_refill_sigreturn_locked(cpu, regs->epc, regs->sp);
		raw_spin_unlock(&p4_hw_lock);
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		put_cpu();
		if (admitted)
			return granted;
		ret = p4_admit_mm_txn(mm, P4_MMU_USER_SLOTS, P4_PMP_SIGRETURN_HINT,
				      need_perm, regs->epc, regs->sp);
		return !ret || ret == -EAGAIN || ret == -ETIMEDOUT;
	}

	/* 1:1 Read-only Flash XIP rootfs aperture */
	if (addr >= P4_MMU_FLASH_XIP_START && addr < P4_MMU_FLASH_XIP_END) {
		u32 xslot, admit_xslot;

		if (need_perm == P4_PMP_W)
			return false;

		xslot = (u32)((addr - P4_MMU_FLASH_XIP_START) >> PAGE_SHIFT);
		admit_xslot = xslot;

		cpu = get_cpu();
		raw_spin_lock_irqsave(&ctx->lock, flags);
		perms = p4_pmp_perm_map_get(&ctx->xip_perm_map, xslot);
		if (perms & need_perm) {
			raw_spin_lock(&p4_hw_lock);
			if (cpumask_empty(&p4_pending_harts) &&
			    p4_cpus[cpu].state == P4_CPU_ADMITTED &&
			    p4_cpus[cpu].admitted_mm == mm &&
			    p4_cpus[cpu].admitted_map_gen == ctx->map_gen &&
			    p4_cpus[cpu].admitted_perm_gen == ctx->perm_gen &&
			    test_bit(xslot, (const unsigned long *)ctx->xip_perm_map.present)) {
				u32 refill_xslot = xslot;

				if (p4_pmp_addr_perms_locked(&p4_cpus[cpu].pmp_table,
							     P4_MMU_FLASH_XIP_START,
							     xslot) & need_perm) {
					if ((addr & ~PAGE_MASK) >= PAGE_SIZE - 8 &&
					    xslot + 1U < P4_MMU_FLASH_XIP_SLOTS) {
						u8 nperms = p4_pmp_perm_map_get(&ctx->xip_perm_map,
										  xslot + 1U);

						if (!(nperms & need_perm)) {
							raw_spin_unlock(&p4_hw_lock);
							raw_spin_unlock_irqrestore(&ctx->lock, flags);
							put_cpu();
							addr = (addr & PAGE_MASK) + PAGE_SIZE;
							xslot++;
							admit_xslot = xslot;
							goto slow_fault_xip;
						}
						if (p4_pmp_addr_perms_locked(&p4_cpus[cpu].pmp_table,
									     P4_MMU_FLASH_XIP_START,
									     xslot + 1U) & need_perm) {
							refill_xslot = P4_MMU_FLASH_XIP_SLOTS;
						} else {
							refill_xslot = xslot + 1U;
						}
					} else {
						refill_xslot = P4_MMU_FLASH_XIP_SLOTS;
					}
				}
				if (refill_xslot >= P4_MMU_FLASH_XIP_SLOTS) {
					raw_spin_unlock(&p4_hw_lock);
					raw_spin_unlock_irqrestore(&ctx->lock, flags);
					put_cpu();
					return false;
				}
				p4_pmp_refill_xip_locked(cpu, ctx, refill_xslot,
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

			ret = p4_admit_mm_txn(mm, P4_MMU_USER_SLOTS, admit_xslot,
					      need_perm, regs->epc, regs->sp);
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

slow_fault_xip:
		regs->badaddr = addr;
		regs->cause = pg_cause;
		p4_handle_linux_fault(regs);
		regs->cause = orig_cause;
		regs->badaddr = orig_badaddr;

		raw_spin_lock_irqsave(&ctx->lock, flags);
		need_mm_fault = (p4_pmp_perm_map_get(&ctx->xip_perm_map, admit_xslot) & need_perm) != 0;
		raw_spin_unlock_irqrestore(&ctx->lock, flags);

		if (need_mm_fault)
			p4_admit_mm_txn(mm, P4_MMU_USER_SLOTS, admit_xslot,
					need_perm, regs->epc, regs->sp);
		return true;
	}

	/* Strict aperture enforcement: kernel/alias/MMIO faults are immediate SIGSEGV */
	if (!p4_user_range_usable(addr, 1))
		return false;

	/*
	 * The GPR/trap frame and the early CPU status describe the same
	 * entry. Nothing here reads or acknowledges shared downstream
	 * state, and this telemetry does not alter the refill policy.
	 */
	p4_record_cpu_psram_fault(regs, mexstatus, hartid);
	uslot = (u32)((addr - P4_MMU_USER_START) >> PAGE_SHIFT);
	admit_slot = uslot;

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
		    p4_slot_matches_perms_locked(uslot, ctx->slot_phys[uslot], perms)) {
			u32 refill_slot = uslot;

			if (p4_pmp_slot_perms_locked(&p4_cpus[cpu].pmp_table, uslot) & need_perm) {
				if ((addr & ~PAGE_MASK) >= PAGE_SIZE - 8 &&
				    uslot + 1U < P4_MMU_USER_SLOTS) {
					u8 nperms = p4_pmp_perm_map_get(&ctx->perm_map,
									  uslot + 1U);

					if (!(nperms & need_perm)) {
						raw_spin_unlock(&p4_hw_lock);
						raw_spin_unlock_irqrestore(&ctx->lock, flags);
						put_cpu();
						addr = (addr & PAGE_MASK) + PAGE_SIZE;
						uslot++;
						admit_slot = uslot;
						goto slow_fault;
					}
					if (p4_pmp_slot_perms_locked(&p4_cpus[cpu].pmp_table,
								     uslot + 1U) & need_perm) {
						refill_slot = P4_MMU_USER_SLOTS;
					} else if (p4_slot_matches_perms_locked(uslot + 1U,
										ctx->slot_phys[uslot + 1U],
										nperms)) {
						refill_slot = uslot + 1U;
					} else {
						admit_slot = uslot + 1U;
						goto need_admit;
					}
				} else {
					refill_slot = P4_MMU_USER_SLOTS;
				}
			}
			if (refill_slot >= P4_MMU_USER_SLOTS) {
				raw_spin_unlock(&p4_hw_lock);
				raw_spin_unlock_irqrestore(&ctx->lock, flags);
				put_cpu();
				atomic_inc(&st_mspi_hw_error);
				pr_err_ratelimited("esp32p4-mmu: unexpected hardware access fault cpu=%d cause=%lu epc=%#lx badaddr=%#lx\n",
						   cpu, orig_cause, regs->epc, orig_badaddr);
				force_sig_fault(SIGBUS, BUS_ADRERR,
						(void __user *)orig_badaddr);
				return true;
			}
			/* Pure PMP eviction refill: coalesce without invalidating sibling grants */
			p4_pmp_refill_coalesced_locked(cpu, ctx, refill_slot,
						       regs->epc, regs->sp);
			raw_spin_unlock(&p4_hw_lock);
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
			put_cpu();
			atomic_inc(&st_pmp_fast_faults);
			return true;
		}
need_admit:
		raw_spin_unlock(&p4_hw_lock);
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		put_cpu();

		ret = p4_admit_mm_txn(mm, admit_slot, P4_MMU_FLASH_XIP_SLOTS,
				      need_perm, regs->epc, regs->sp);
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

slow_fault:
	/*
	 * Slow path: invoke standard Linux handle_page_fault() -> handle_mm_fault()
	 * for demand allocation, file-backed page cache faults, genuine COW, or SIGSEGV.
	 */
	regs->badaddr = addr;
	regs->cause = pg_cause;
	p4_handle_linux_fault(regs);
	regs->cause = orig_cause;
	regs->badaddr = orig_badaddr;

	/*
	 * Re-check ctx under ctx->lock (populated by Linux under PTL); do not
	 * synthesize ctx updates from an unlocked PTE walk.
	 */
	raw_spin_lock_irqsave(&ctx->lock, flags);
	need_mm_fault = (p4_pmp_perm_map_get(&ctx->perm_map, admit_slot) & need_perm) != 0;
	raw_spin_unlock_irqrestore(&ctx->lock, flags);

	if (need_mm_fault) {
		p4_admit_mm_txn(mm, admit_slot, P4_MMU_FLASH_XIP_SLOTS,
				need_perm, regs->epc, regs->sp);
		return true;
	}
	/*
	 * A present VM_IO/VM_PFNMAP mapping outside PSRAM cannot be backed by
	 * P4's PSRAM PMP table. Return false so Linux delivers SIGSEGV instead
	 * of re-executing the faulting instruction in an infinite trap loop.
	 */
	{
		struct vm_area_struct *vma;
		bool unbackable = false;

		if (mmap_read_trylock(mm)) {
			vma = vma_lookup(mm, addr);
			if (vma && (vma->vm_flags & (VM_IO | VM_PFNMAP)))
				unbackable = true;
			mmap_read_unlock(mm);
		}
		if (unbackable)
			return false;
	}
	/* handle_page_fault() already delivered SIGSEGV/SIGBUS on error */
	return true;
}

int phys_mem_access_prot_allowed(struct file *file, unsigned long pfn,
				 unsigned long size, pgprot_t *vma_prot)
{
	unsigned long end_pfn;
	u16 phys_page;

	if (!size)
		return 1;
	end_pfn = pfn + DIV_ROUND_UP(size, PAGE_SIZE);
	if (end_pfn < pfn)
		return 0;

	/* Allow /dev/mem mmap only for apertures P4's PMP can map to U-mode. */
	if (pfn >= (P4_MMU_FLASH_XIP_START >> PAGE_SHIFT) &&
	    end_pfn <= (P4_MMU_FLASH_XIP_END >> PAGE_SHIFT))
		return 1;
	while (pfn < end_pfn) {
		if (!p4_pfn_to_psram_page(pfn, &phys_page))
			return 0;
		pfn++;
	}
	return 1;
}

/* ---- Complete M-Mode Kernel Uaccess (Software PTE Walk + COW + Atomic-Safe) ---- */

static int p4_fault_in_user_page(struct mm_struct *mm, unsigned long uaddr,
				 bool write)
{
	struct vm_area_struct *vma;
	vm_fault_t fault;
	unsigned int flags = FAULT_FLAG_USER | (write ? FAULT_FLAG_WRITE : 0);
	int tries = 0;

	for (;;) {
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
		if (!(fault & VM_FAULT_RETRY) || ++tries >= 4)
			return 0;
		if (fatal_signal_pending(current))
			return -EFAULT;
	}
}

static int p4_resolve_user_page(struct mm_struct *mm, unsigned long uaddr,
				bool write, struct page **out_page,
				void **out_kaddr)
{
	bool can_sleep = !faulthandler_disabled() && !in_atomic() && !irqs_disabled();
	int faulted = 0;

retry:
	if (!p4_user_range_usable(uaddr, 1))
		return -EFAULT;

	/*
	 * GUP-fast style lockless PTE walk: take a folio reference first, then
	 * re-verify PMD and PTE unchanged before returning the page.
	 */
	rcu_read_lock();
	{
		pgd_t *pgdp = pgd_offset(mm, uaddr);
		p4d_t *p4dp;
		pud_t *pudp;
		pmd_t *pmdp, pmd;
		pte_t *ptep, pte;

		if (!pgd_none(pgdp_get(pgdp))) {
			p4dp = p4d_offset(pgdp, uaddr);
			if (!p4d_none(p4dp_get(p4dp))) {
				pudp = pud_offset(p4dp, uaddr);
				if (!pud_none(pudp_get(pudp))) {
					pmdp = pmd_offset(pudp, uaddr);
					pmd = pmdp_get_lockless(pmdp);
					if (!pmd_none(pmd)) {
						ptep = pte_offset_kernel(pmdp, uaddr);
						pte = ptep_get_lockless(ptep);
						if (pte_present(pte) &&
						    (pte_val(pte) & _PAGE_USER) &&
						    (pte_val(pte) & _PAGE_ACCESSED)) {
							bool ok = write ? (pte_write(pte) && pte_dirty(pte)) :
									  (pte_val(pte) & (_PAGE_READ | _PAGE_WRITE));
							unsigned long pfn = pte_pfn(pte);

							if (ok && pfn_valid(pfn)) {
								struct page *pg = pfn_to_page(pfn);
								struct folio *folio = page_folio(pg);

								if (folio_try_get(folio)) {
									smp_rmb();
									if (likely(pmd_val(pmd) == pmd_val(pmdp_get(pmdp)) &&
										   pte_val(pte) == pte_val(ptep_get(ptep)))) {
										rcu_read_unlock();
										*out_page = pg;
										*out_kaddr = page_address(pg);
										if (*out_kaddr)
											*out_kaddr += offset_in_page(uaddr);
										return 0;
									}
									folio_put(folio);
									rcu_read_unlock();
									goto retry;
								}
							}
						}
					}
				}
			}
		}
	}
	rcu_read_unlock();

	if (!can_sleep || faulted >= 2)
		return -EFAULT;

	if (p4_fault_in_user_page(mm, uaddr, write) != 0)
		return -EFAULT;
	faulted++;
	goto retry;
}

/*
 * ESP32-P4 v1.3 TRM ch.7.3.3.1-3, External Memory and Cache Operations.
 * The two virtual aliases can cache different contents for the same PSRAM
 * frame. Pin the selected MSPI mapping with p4_hw_lock while accessing it.
 * The software PTE has already authorized and pinned the backing page.
 */
static void *p4_uaccess_alias_phys_locked(u16 phys_page, unsigned long addr,
					 void *linear, bool write)
{
	unsigned int slot = (addr - P4_MMU_USER_START) >> PAGE_SHIFT;
	unsigned int keep = P4_MMU_USER_SLOTS;

	lockdep_assert_held(&p4_hw_lock);
	if (slot < P4_MMU_USER_SLOTS && p4_slot_matches_locked(slot, phys_page))
		keep = slot;

	if (!write) {
		if (keep != P4_MMU_USER_SLOTS) {
			p4_pmac_trusted_clear_local_if_denied(smp_processor_id(), keep);
			return (void *)addr;
		}
		keep = p4_find_writable_alias_locked(phys_page, P4_MMU_USER_SLOTS);
		if (keep == P4_MMU_USER_SLOTS)
			return linear;
		p4_pmac_trusted_clear_local_if_denied(smp_processor_id(), keep);
		return (void *)(P4_MMU_USER_START + (keep << PAGE_SHIFT) +
				offset_in_page(addr));
	}

	if (ktime_to_ns(p4_write_claim_until) &&
	    p4_write_claim_phys == phys_page)
		p4_write_claim_until = 0;

	if (keep != P4_MMU_USER_SLOTS && test_bit(keep, p4_hw_installed_writable)) {
		p4_pmac_trusted_clear_local_if_denied(smp_processor_id(), keep);
		return (void *)addr;
	}

	/*
	 * Never leave another VA slot silently promoted to writable while a peer
	 * hart may still hold an RO PMP grant on it: keep only `slot` itself if
	 * resident, otherwise flush/unmap aliases (already quiesced) and write linear.
	 */
	if (p4_phys_has_other_alias_locked(phys_page, keep))
		return ERR_PTR(-EAGAIN);
	if (keep == P4_MMU_USER_SLOTS) {
		if (phys_page < P4_MMU_LINEAR_SLOTS)
			clear_bit(phys_page, p4_phys_linear_clean_bm);
		return linear;
	}
	p4_eff_perm_ctx = NULL;
	__set_bit(keep, p4_hw_installed_writable);
	p4_hw_gen_bump_slot(keep);
	p4_pmac_trusted_clear_local_if_denied(smp_processor_id(), keep);
	return (void *)addr;
}

static void *p4_uaccess_alias_locked(struct page *page, unsigned long addr,
				    void *linear, bool write)
{
	u16 phys_page;

	lockdep_assert_held(&p4_hw_lock);
	if (!p4_pfn_to_psram_page(page_to_pfn(page), &phys_page))
		return linear;
	return p4_uaccess_alias_phys_locked(phys_page, addr, linear, write);
}

/* Returns an error, or 0 with peer_wait set if hardware withdrawal is pending. */
static int p4_uaccess_prepare_write_phys_locked(u16 phys_page, unsigned long addr,
					       int *peer_wait)
{
	unsigned int slot = (addr - P4_MMU_USER_START) >> PAGE_SHIFT;
	unsigned int keep, s, peer;
	int ret;

	lockdep_assert_held(&p4_hw_lock);
	*peer_wait = -1;
	if (slot < P4_MMU_USER_SLOTS &&
	    p4_slot_matches_perms_locked(slot, phys_page, P4_PMP_W))
		return 0;
	keep = (slot < P4_MMU_USER_SLOTS && p4_slot_matches_locked(slot, phys_page)) ?
		slot : P4_MMU_USER_SLOTS;
	if (keep == P4_MMU_USER_SLOTS ?
	    !p4_phys_has_other_alias_locked(phys_page, P4_MMU_USER_SLOTS) :
	    !p4_phys_has_other_alias_locked(phys_page, keep))
		return 0;

	for_each_set_bit(s, p4_hw_installed_bm, P4_MMU_USER_SLOTS) {
		bool peer_active = false;

		if (s == keep || p4_hw_installed_phys[s] != phys_page)
			continue;
		for_each_online_cpu(peer) {
			if (!p4_cpu_grants_slot_locked(peer, s))
				continue;
			if (peer == smp_processor_id()) {
				p4_revoke_local_locked(peer);
				asm volatile("fence.i" ::: "memory");
				continue;
			}
			if (!p4_cpu_has_grants_locked(peer))
				atomic_inc(&st_retiring_alias_waits);
			p4_request_quiesce_locked(peer);
			if (*peer_wait < 0)
				*peer_wait = (int)peer;
			peer_active = true;
		}
		if (peer_active) {
			__set_bit(s, p4_pending_unmaps);
		} else {
			ret = p4_hw_user_unmap_locked(s);
			if (ret)
				return ret;
		}
	}
	if (*peer_wait >= 0) {
		p4_write_claim_phys = phys_page;
		p4_write_claim_slot = keep;
		p4_write_claim_until = ktime_add_us(ktime_get(), 500);
	}
	return 0;
}

static int p4_uaccess_prepare_write_locked(struct page *page, unsigned long addr,
					 int *peer_wait)
{
	u16 phys_page;

	lockdep_assert_held(&p4_hw_lock);
	*peer_wait = -1;
	if (!p4_pfn_to_psram_page(page_to_pfn(page), &phys_page))
		return 0;
	return p4_uaccess_prepare_write_phys_locked(phys_page, addr, peer_wait);
}

void copy_user_highpage(struct page *to, struct page *from,
			unsigned long addr, struct vm_area_struct *vma)
{
	void *dest = kmap_local_page(to);
	void *fallback = kmap_local_page(from);
	void *src;
	unsigned long flags;

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	src = p4_uaccess_alias_locked(from, addr & PAGE_MASK, fallback, false);
	memcpy(dest, src, PAGE_SIZE);
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	kmsan_unpoison_memory(dest, PAGE_SIZE);
	kunmap_local(fallback);
	kunmap_local(dest);
	esp32p4_mmu_clear_linear_clean(page_to_pfn(to));
}

static __always_inline void p4_uaccess_copy_bytes(void *kbuf, void *uptr,
						  unsigned long chunk, int mode)
{
	if (mode == 0) {
		if (chunk <= 16 &&
		    (((unsigned long)kbuf | (unsigned long)uptr | chunk) & 3) == 0) {
			u32 *d = kbuf;
			const u32 *s = uptr;

			d[0] = s[0];
			if (chunk >= 8)
				d[1] = s[1];
			if (chunk >= 12)
				d[2] = s[2];
			if (chunk == 16)
				d[3] = s[3];
		} else if (chunk == 1) {
			*(u8 *)kbuf = *(const u8 *)uptr;
		} else if (chunk == 2 &&
			   (((unsigned long)kbuf | (unsigned long)uptr) & 1) == 0) {
			*(u16 *)kbuf = *(const u16 *)uptr;
		} else {
			memcpy(kbuf, uptr, chunk);
		}
	} else if (mode == 1) {
		if (chunk <= 16 &&
		    (((unsigned long)kbuf | (unsigned long)uptr | chunk) & 3) == 0) {
			u32 *d = uptr;
			const u32 *s = kbuf;

			d[0] = s[0];
			if (chunk >= 8)
				d[1] = s[1];
			if (chunk >= 12)
				d[2] = s[2];
			if (chunk == 16)
				d[3] = s[3];
		} else if (chunk == 1) {
			*(u8 *)uptr = *(const u8 *)kbuf;
		} else if (chunk == 2 &&
			   (((unsigned long)kbuf | (unsigned long)uptr) & 1) == 0) {
			*(u16 *)uptr = *(const u16 *)kbuf;
		} else {
			memcpy(uptr, kbuf, chunk);
		}
	} else {
		if (chunk <= 16 && (((unsigned long)uptr | chunk) & 3) == 0) {
			u32 *d = uptr;

			d[0] = 0;
			if (chunk >= 8)
				d[1] = 0;
			if (chunk >= 12)
				d[2] = 0;
			if (chunk == 16)
				d[3] = 0;
		} else {
			memset(uptr, 0, chunk);
		}
	}
}

/* One kernel-only data alias, used only while holding p4_hw_lock. */
static int p4_user_ptr_locked(u16 phys_page, unsigned long addr, bool write,
			      void **ptr, bool *scratch)
{
	phys_addr_t pa = P4_MMU_PSRAM_BASE + ((u32)phys_page << PAGE_SHIFT);
	const u32 va = P4_MMU_SCRATCH_START;
	const u32 slot = (va - P4_MMU_PSRAM_BASE) >> PAGE_SHIFT;
	void *linear = NULL;
	int ret;

	lockdep_assert_held(&p4_hw_lock);
	*scratch = false;
	if (p4_has_linear_page(pa))
		linear = (void *)(unsigned long)(pa + offset_in_page(addr));
	*ptr = p4_uaccess_alias_phys_locked(phys_page, addr, linear, write);
	if (IS_ERR(*ptr))
		return PTR_ERR(*ptr);
	if (*ptr)
		return 0;
	if (!IS_ENABLED(CONFIG_HIGHMEM) || p4_media_linear_end != P4_MMU_HIGHMEM_LINEAR_END)
		return -EFAULT;
	p4_hw_mmu_write_slot(slot, phys_page);
	ret = esp32p4_vm_cache_invalidate_scratch(va, PAGE_SIZE);
	if (ret) {
		p4_hw_mmu_abort_new_locked(slot, slot + 1, va, ret);
		return ret;
	}
	*scratch = true;
	*ptr = (void *)(unsigned long)(va + offset_in_page(addr));
	return 0;
}

static void p4_user_ptr_release_locked(bool scratch)
{
	const u32 va = P4_MMU_SCRATCH_START;
	int ret;

	if (!scratch)
		return;
	ret = p4_cache_wb_inval_va(va, PAGE_SIZE);
	if (ret)
		panic("esp32p4-mmu: temporary user page cache sync failed: %d", ret);
	p4_hw_mmu_clear_slot((va - P4_MMU_PSRAM_BASE) >> PAGE_SHIFT);
}

static __p4_sram_text int p4_copy_psram_locked(void *kbuf, u16 phys_page, unsigned long addr,
				unsigned long count, int mode)
{
	void *ptr;
	bool scratch;
	int ret;

	ret = p4_user_ptr_locked(phys_page, addr, mode != 0, &ptr, &scratch);
	if (ret)
		return ret;
	p4_uaccess_copy_bytes(kbuf, ptr, count, mode);
	p4_user_ptr_release_locked(scratch);
	return 0;
}

static __p4_sram_text unsigned long p4_uaccess_common(void *kbuf, unsigned long uaddr,
				       unsigned long n, int mode)
{
	struct mm_struct *mm = current->mm;
	struct esp32p4_mmu_ctx *ctx;
	unsigned long rem = n;
	bool write = (mode != 0);
	u8 need_perm = write ? P4_PMP_W : (P4_PMP_R | P4_PMP_W);

	if (!n)
		return 0;
	atomic_inc(&st_uaccess_calls);
	if (!mm) {
		atomic_inc(&st_uaccess_faults);
		return n;
	}
	ctx = READ_ONCE(mm->context.p4_mmu);

	/* 1:1 Read-only Flash XIP rootfs aperture */
	if (uaddr >= P4_MMU_FLASH_XIP_START && uaddr < P4_MMU_FLASH_XIP_END) {
		if (write || n > P4_MMU_FLASH_XIP_END - uaddr || !ctx) {
			atomic_inc(&st_uaccess_faults);
			return n;
		}
		while (rem > 0) {
			unsigned long chunk = min_t(unsigned long, rem,
						    PAGE_SIZE - (uaddr & ~PAGE_MASK));
			unsigned int xslot = (uaddr - P4_MMU_FLASH_XIP_START) >> PAGE_SHIFT;
			bool can_sleep = !faulthandler_disabled() && !in_atomic() && !irqs_disabled();
			bool faulted_chunk = false;
			unsigned long flags;
			bool ok = false;

			for (;;) {
				raw_spin_lock_irqsave(&ctx->lock, flags);
				ok = p4_pmp_perm_map_test(&ctx->xip_perm_map, xslot) &&
				     (p4_pmp_perm_map_get(&ctx->xip_perm_map, xslot) & P4_PMP_R);
				if (ok) {
					p4_uaccess_copy_bytes(kbuf, (void *)uaddr, chunk, 0);
					raw_spin_unlock_irqrestore(&ctx->lock, flags);
					break;
				}
				raw_spin_unlock_irqrestore(&ctx->lock, flags);
				if (!can_sleep || faulted_chunk) {
					atomic_inc(&st_uaccess_faults);
					return rem;
				}
				if (p4_fault_in_user_page(mm, uaddr, false) != 0) {
					atomic_inc(&st_uaccess_faults);
					return rem;
				}
				faulted_chunk = true;
			}
			kbuf = (u8 *)kbuf + chunk;
			uaddr += chunk;
			rem -= chunk;
		}
		return 0;
	}

	if (uaddr < P4_MMU_USER_START || uaddr >= P4_MMU_USER_END ||
	    n > P4_MMU_USER_END - uaddr) {
		atomic_inc(&st_uaccess_faults);
		return n;
	}

	while (rem > 0) {
		unsigned long chunk = min_t(unsigned long, rem,
					    PAGE_SIZE - (uaddr & ~PAGE_MASK));
		unsigned int slot = (uaddr - P4_MMU_USER_START) >> PAGE_SHIFT;
		bool can_sleep = !faulthandler_disabled() && !in_atomic() && !irqs_disabled();
		struct page *pg = NULL;
		void *kaddr = NULL;
		unsigned long flags;
		u16 phys_page;
		int ret = 0;

		if (test_bit(slot, p4_kernel_va_bm)) {
			atomic_inc(&st_uaccess_faults);
			return rem;
		}

		if (ctx) {
			unsigned int cpu;
			bool fp0_ok = false;

			raw_spin_lock_irqsave(&p4_hw_lock, flags);
			cpu = smp_processor_id();
			smp_rmb();
			if (!cpumask_test_cpu(cpu, &p4_pending_harts) &&
			    p4_cpus[cpu].state == P4_CPU_ADMITTED &&
			    p4_cpus[cpu].admitted_mm == mm &&
			    p4_cpus[cpu].admitted_map_gen == READ_ONCE(ctx->map_gen) &&
			    p4_cpus[cpu].admitted_perm_gen == READ_ONCE(ctx->perm_gen) &&
			    (p4_pmp_slot_perms_locked(&p4_cpus[cpu].pmp_table, slot) & need_perm) &&
			    test_bit(slot, p4_hw_installed_bm)) {
				if (!write ||
				    (test_bit(slot, p4_hw_installed_writable) &&
				     p4_hw_installed_phys[slot] < P4_MMU_LINEAR_SLOTS &&
				     p4_phys_alias_cnt[p4_hw_installed_phys[slot]] <= 1)) {
					p4_uaccess_copy_bytes(kbuf, (void *)uaddr,
							      chunk, mode);
					fp0_ok = true;
				}
			}
			raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
			if (fp0_ok)
				goto next_chunk;

			bool faulted_chunk = false;

			for (;;) {
				int peer_wait = -1;
				bool hit;

				raw_spin_lock_irqsave(&ctx->lock, flags);
				hit = p4_pmp_perm_map_test(&ctx->perm_map, slot) &&
				      (p4_pmp_perm_map_get(&ctx->perm_map, slot) & need_perm);
				if (hit) {
					phys_page = ctx->slot_phys[slot];
					raw_spin_lock(&p4_hw_lock);
					ret = write ? p4_uaccess_prepare_write_phys_locked(
							phys_page, uaddr, &peer_wait) : 0;
					if (ret || peer_wait >= 0) {
						raw_spin_unlock(&p4_hw_lock);
						raw_spin_unlock_irqrestore(&ctx->lock, flags);
						if (ret || !can_sleep || p4_wait_for_quiesce(peer_wait)) {
							atomic_inc(&st_uaccess_faults);
							return rem;
						}
						continue;
					}
					ret = p4_copy_psram_locked(kbuf, phys_page, uaddr, chunk, mode);
					raw_spin_unlock(&p4_hw_lock);
					raw_spin_unlock_irqrestore(&ctx->lock, flags);
					if (ret)
						return rem;
					goto next_chunk;
				}
				raw_spin_unlock_irqrestore(&ctx->lock, flags);
				if (!can_sleep || faulted_chunk)
					break;
				if (p4_fault_in_user_page(mm, uaddr, write) != 0) {
					atomic_inc(&st_uaccess_faults);
					return rem;
				}
				faulted_chunk = true;
			}
		}

		if (p4_resolve_user_page(mm, uaddr, write, &pg, &kaddr) != 0) {
			atomic_inc(&st_uaccess_faults);
			return rem;
		}

		for (;;) {
			int peer_wait = -1;

			raw_spin_lock_irqsave(&p4_hw_lock, flags);
			ret = write ? p4_uaccess_prepare_write_locked(pg, uaddr, &peer_wait) : 0;
			if (!ret && peer_wait < 0)
				break;
			raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
			if (ret || !can_sleep || p4_wait_for_quiesce(peer_wait)) {
				put_page(pg);
				atomic_inc(&st_uaccess_faults);
				return rem;
			}
		}
		if (ctx && p4_pfn_to_psram_page(page_to_pfn(pg), &phys_page)) {
			int peer_wait = -1;

			raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
			raw_spin_lock_irqsave(&ctx->lock, flags);
			if (!(p4_pmp_perm_map_get(&ctx->perm_map, slot) & need_perm) ||
			    ctx->slot_phys[slot] != phys_page) {
				raw_spin_unlock_irqrestore(&ctx->lock, flags);
				put_page(pg);
				atomic_inc(&st_uaccess_faults);
				return rem;
			}
			raw_spin_lock(&p4_hw_lock);
			ret = write ? p4_uaccess_prepare_write_phys_locked(phys_page, uaddr, &peer_wait) : 0;
			if (ret || peer_wait >= 0) {
				raw_spin_unlock(&p4_hw_lock);
				raw_spin_unlock_irqrestore(&ctx->lock, flags);
				put_page(pg);
				atomic_inc(&st_uaccess_faults);
				return rem;
			}
			ret = p4_copy_psram_locked(kbuf, phys_page, uaddr, chunk, mode);
			raw_spin_unlock(&p4_hw_lock);
			raw_spin_unlock_irqrestore(&ctx->lock, flags);
		} else {
			if (p4_pfn_to_psram_page(page_to_pfn(pg), &phys_page))
				ret = p4_copy_psram_locked(kbuf, phys_page, uaddr, chunk, mode);
			else if (kaddr)
				p4_uaccess_copy_bytes(kbuf, kaddr, chunk, mode);
			else
				ret = -EFAULT;
			raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
		}

		put_page(pg);
		if (ret)
			return rem;
next_chunk:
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

struct p4_fast_timespec64 {
	s64 tv_sec;
	s64 tv_nsec;
};

bool esp32p4_mmu_fast_ecall(struct pt_regs *regs)
{
	unsigned long flags;
	long syscall = regs->a7;
	unsigned int cpu;
	struct mm_struct *mm;
	struct esp32p4_mmu_ctx *ctx;

	if (unlikely(READ_ONCE(current_thread_info()->flags) ||
		     READ_ONCE(current_thread_info()->syscall_work)))
		return false;

#ifdef __NR_getpid
	if (syscall == __NR_getpid) {
		mm = current->mm;
		ctx = mm ? READ_ONCE(mm->context.p4_mmu) : NULL;
		cpu = smp_processor_id();
		smp_rmb();
		if (unlikely(cpumask_test_cpu(cpu, &p4_pending_harts)))
			return false;
		if (ctx && unlikely(READ_ONCE(p4_cpus[cpu].state) != P4_CPU_ADMITTED ||
				    READ_ONCE(p4_cpus[cpu].admitted_mm) != mm ||
				    READ_ONCE(p4_cpus[cpu].admitted_map_gen) != READ_ONCE(ctx->map_gen) ||
				    READ_ONCE(p4_cpus[cpu].admitted_perm_gen) != READ_ONCE(ctx->perm_gen)))
			return false;
		regs->a0 = task_tgid_vnr(current);
		atomic_inc(&st_fast_ecalls);
		return true;
	}
#endif

#ifdef __NR_clock_gettime64
	if (syscall == __NR_clock_gettime64) {
		clockid_t clk = (clockid_t)regs->a0;
		unsigned long uaddr = (unsigned long)regs->a1;
		struct timespec64 ts64;
		struct p4_fast_timespec64 out;
		unsigned int slot;
		u16 phys_page;
		bool ok = false;

		if (clk != CLOCK_MONOTONIC && clk != CLOCK_REALTIME)
			return false;
		if (uaddr < P4_MMU_USER_START ||
		    uaddr > P4_MMU_USER_END - sizeof(out) ||
		    (uaddr & PAGE_MASK) != ((uaddr + sizeof(out) - 1) & PAGE_MASK))
			return false;
		mm = current->mm;
		ctx = mm ? READ_ONCE(mm->context.p4_mmu) : NULL;
		if (!mm || !ctx)
			return false;
		cpu = smp_processor_id();
		smp_rmb();
		if (unlikely(cpumask_test_cpu(cpu, &p4_pending_harts) ||
			     READ_ONCE(p4_cpus[cpu].state) != P4_CPU_ADMITTED ||
			     READ_ONCE(p4_cpus[cpu].admitted_mm) != mm ||
			     READ_ONCE(p4_cpus[cpu].admitted_map_gen) != READ_ONCE(ctx->map_gen) ||
			     READ_ONCE(p4_cpus[cpu].admitted_perm_gen) != READ_ONCE(ctx->perm_gen)))
			return false;

		if (clk == CLOCK_MONOTONIC)
			ktime_get_ts64(&ts64);
		else
			ktime_get_real_ts64(&ts64);
		out.tv_sec = (s64)ts64.tv_sec;
		out.tv_nsec = (s64)ts64.tv_nsec;

		slot = (uaddr - P4_MMU_USER_START) >> PAGE_SHIFT;
		raw_spin_lock_irqsave(&p4_hw_lock, flags);
		cpu = smp_processor_id();
		smp_rmb();
		if (!cpumask_test_cpu(cpu, &p4_pending_harts) &&
		    p4_cpus[cpu].state == P4_CPU_ADMITTED &&
		    p4_cpus[cpu].admitted_mm == mm &&
		    p4_cpus[cpu].admitted_map_gen == READ_ONCE(ctx->map_gen) &&
		    p4_cpus[cpu].admitted_perm_gen == READ_ONCE(ctx->perm_gen) &&
		    (p4_pmp_slot_perms_locked(&p4_cpus[cpu].pmp_table, slot) & P4_PMP_W) &&
		    test_bit(slot, p4_hw_installed_bm) &&
		    test_bit(slot, p4_hw_installed_writable)) {
			phys_page = p4_hw_installed_phys[slot];
			if (phys_page < P4_MMU_LINEAR_SLOTS &&
			    p4_phys_alias_cnt[phys_page] <= 1) {
				p4_uaccess_copy_bytes(&out, (void *)uaddr,
						      sizeof(out), 1);
				ok = true;
			}
		}
		raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
		if (!ok)
			return false;

		regs->a0 = 0;
		atomic_inc(&st_fast_ecalls);
		return true;
	}
#endif

	return false;
}

static int p4_futex_acquire_write_locked(struct mm_struct *mm,
					 unsigned long addr,
					 struct esp32p4_mmu_ctx **out_ctx,
					 unsigned long *out_flags,
					 u32 **out_kp, bool *scratch)
{
	struct esp32p4_mmu_ctx *ctx = READ_ONCE(mm->context.p4_mmu);
	unsigned int slot = (addr - P4_MMU_USER_START) >> PAGE_SHIFT;
	u16 phys_page;
	void *ptr;
	int ret, peer_wait;
	unsigned long flags;

	if (!ctx)
		return -EFAULT;

	raw_spin_lock_irqsave(&ctx->lock, flags);
	if (!p4_pmp_perm_map_test(&ctx->perm_map, slot) ||
	    !(p4_pmp_perm_map_get(&ctx->perm_map, slot) & P4_PMP_W)) {
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		return -EFAULT;
	}
	phys_page = ctx->slot_phys[slot];
	raw_spin_lock(&p4_hw_lock);
	ret = p4_uaccess_prepare_write_phys_locked(phys_page, addr, &peer_wait);
	if (ret || peer_wait >= 0) {
		raw_spin_unlock(&p4_hw_lock);
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		return ret ?: -EAGAIN;
	}
	ret = p4_user_ptr_locked(phys_page, addr, true, &ptr, scratch);
	if (ret) {
		raw_spin_unlock(&p4_hw_lock);
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		return ret;
	}
	*out_kp = ptr;
	*out_ctx = ctx;
	*out_flags = flags;
	/* Locks remain held by the caller until it calls raw_spin_unlock(). */
	__release(&p4_hw_lock);
	__release(&ctx->lock);
	return 0;
}

int esp32p4_mmu_futex_atomic_op(int op, int oparg, int *oval, u32 __user *uaddr)
{
	struct mm_struct *mm = current->mm;
	unsigned long addr = (unsigned long)uaddr;
	struct esp32p4_mmu_ctx *ctx = NULL;
	u32 *kp;
	unsigned long flags;
	bool scratch;
	int oldval = 0, ret = 0;

	if (!mm || (addr & 3UL) || addr < P4_MMU_USER_START ||
	    addr > P4_MMU_USER_END - sizeof(u32))
		return -EFAULT;

	ret = p4_futex_acquire_write_locked(mm, addr, &ctx, &flags, &kp, &scratch);
	if (ret)
		return ret;
	__acquire(&ctx->lock);
	__acquire(&p4_hw_lock);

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
	p4_user_ptr_release_locked(scratch);
	raw_spin_unlock(&p4_hw_lock);
	raw_spin_unlock_irqrestore(&ctx->lock, flags);
	if (!ret)
		*oval = oldval;
	return ret;
}

int esp32p4_mmu_futex_cmpxchg(u32 *uval, u32 __user *uaddr, u32 oldval, u32 newval)
{
	struct mm_struct *mm = current->mm;
	unsigned long addr = (unsigned long)uaddr;
	struct esp32p4_mmu_ctx *ctx = NULL;
	u32 *kp, val;
	uintptr_t tmp;
	bool scratch;
	unsigned long flags;
	int ret;

	if (!mm || (addr & 3UL) || addr < P4_MMU_USER_START ||
	    addr > P4_MMU_USER_END - sizeof(u32))
		return -EFAULT;

	ret = p4_futex_acquire_write_locked(mm, addr, &ctx, &flags, &kp, &scratch);
	if (ret)
		return ret;
	__acquire(&ctx->lock);
	__acquire(&p4_hw_lock);

	asm volatile(
		"1: lr.w %[v], (%[p])\n\t"
		"   bne %[v], %z[ov], 2f\n\t"
		"   sc.w.aqrl %[t], %z[nv], (%[p])\n\t"
		"   bnez %[t], 1b\n\t"
		"2:\n\t"
		: [v] "=&r"(val), [t] "=&r"(tmp)
		: [p] "r"(kp), [ov] "Jr"((long)(int)oldval), [nv] "Jr"(newval)
		: "memory");
	p4_user_ptr_release_locked(scratch);
	raw_spin_unlock(&p4_hw_lock);
	raw_spin_unlock_irqrestore(&ctx->lock, flags);
	*uval = val;
	return 0;
}

/* ---- User VA Aperture Placement (strictly [P4_MMU_USER_START, P4_MMU_USER_END)) ---- */

void arch_pick_mmap_layout(struct mm_struct *mm, const struct rlimit *rlim_stack)
{
	struct esp32p4_mmu_ctx *ctx = mm ? READ_ONCE(mm->context.p4_mmu) : NULL;
	unsigned int temp_slots = 1;
	unsigned int want_nr, chosen_nr, s = 0;
	bool disjoint = false;
	struct vm_area_struct *vma;
	unsigned long flags;

	mm_flags_clear(MMF_TOPDOWN, mm);
	mm->mmap_base = P4_MMU_USER_START;
	if (!ctx)
		return;

	mmap_read_lock(mm);
	vma = find_vma(mm, 0);
	if (vma && vma->vm_end > vma->vm_start)
		temp_slots = PAGE_ALIGN(vma->vm_end - vma->vm_start) >> PAGE_SHIFT;
	mmap_read_unlock(mm);

	want_nr = max_t(unsigned int, P4_VA_STACK_SLOTS, temp_slots + 2U);
	want_nr = min_t(unsigned int, want_nr, P4_MMU_USER_SLOTS - P4_VA_STACK_MIN_BASE);
	chosen_nr = want_nr;

	raw_spin_lock_irqsave(&p4_va_lock, flags);
	if (ctx->stack_resv_nr) {
		p4_va_release_slots_locked(ctx, ctx->stack_resv_start, ctx->stack_resv_nr);
		ctx->stack_resv_start = 0;
		ctx->stack_resv_nr = 0;
	}

	if (!p4_va_find_range_locked(NULL, P4_VA_STACK_MIN_BASE, P4_MMU_USER_SLOTS,
				     chosen_nr, true, &s, &disjoint))
		disjoint = false;

	if (!disjoint) {
		unsigned int min_nr = max_t(unsigned int, P4_VA_STACK_MIN_SLOTS,
					    temp_slots + 1U);

		min_nr = min_t(unsigned int, min_nr,
			       P4_MMU_USER_SLOTS - P4_VA_STACK_MIN_BASE);
		if (min_nr < chosen_nr &&
		    p4_va_find_range_locked(NULL, P4_VA_STACK_MIN_BASE,
					    P4_MMU_USER_SLOTS, min_nr, true,
					    &s, &disjoint) &&
		    disjoint) {
			chosen_nr = min_nr;
		} else if (!p4_va_find_range_locked(NULL, P4_VA_STACK_MIN_BASE,
						    P4_MMU_USER_SLOTS, chosen_nr,
						    true, &s, &disjoint)) {
			chosen_nr = min_nr;
			s = P4_MMU_USER_SLOTS - chosen_nr;
			disjoint = false;
		}
	}

	p4_va_reserve_slots_locked(ctx, s, chosen_nr);
	ctx->stack_resv_start = s;
	ctx->stack_resv_nr = chosen_nr;
	ctx->stack_top = P4_MMU_USER_START + (((unsigned long)s + chosen_nr) << PAGE_SHIFT);
	ctx->layout_ready = true;
	raw_spin_unlock_irqrestore(&p4_va_lock, flags);

	if (disjoint)
		atomic_inc(&st_va_disjoint_allocs);
	else
		atomic_inc(&st_va_overlap_fallbacks);
}

unsigned long esp32p4_mmu_stack_top(void)
{
	struct mm_struct *mm = current->mm;
	struct esp32p4_mmu_ctx *ctx = mm ? READ_ONCE(mm->context.p4_mmu) : NULL;

	if (ctx && READ_ONCE(ctx->stack_top))
		return READ_ONCE(ctx->stack_top);
	return P4_MMU_USER_END;
}

/*
 * Pick the first PT_LOAD's page-aligned address. Its offset modulo alignment
 * must match the first PT_LOAD vaddr so every segment retains its alignment.
 * exec serializes construction of this mm. Reserve the chosen whole image
 * under the same lock as mmap so other mms see the ownership immediately.
 */
unsigned long esp32p4_mmu_elf_dyn_addr(unsigned long first_vaddr,
				      unsigned long len, unsigned long alignment,
				      bool reserve_brk)
{
	struct mm_struct *mm = current->mm;
	struct esp32p4_mmu_ctx *ctx = READ_ONCE(mm->context.p4_mmu);
	DECLARE_BITMAP(mm_used_bm, P4_MMU_USER_SLOT_CAP);
	unsigned int nr, align, residue, s, with_brk, headroom = 0;
	bool disjoint, brk_disjoint = false, found, found_brk = false;
	unsigned long flags;

	if (!ctx || !len || len > P4_MMU_USER_END - P4_MMU_USER_START)
		return -ENOMEM;

	alignment = max_t(unsigned long, alignment, PAGE_SIZE);
	if (!is_power_of_2(alignment))
		return -EINVAL;
	nr = PAGE_ALIGN(len) >> PAGE_SHIFT;
	align = alignment >> PAGE_SHIFT;
	residue = ((first_vaddr - P4_MMU_USER_START) & (alignment - 1)) >>
		  PAGE_SHIFT;

	mmap_read_lock(mm);
	p4_va_build_vma_bitmap(mm, mm_used_bm, true);
	raw_spin_lock_irqsave(&p4_va_lock, flags);
	if (ctx->brk_resv_nr)
		bitmap_set(mm_used_bm, ctx->brk_resv_start, ctx->brk_resv_nr);

	if (reserve_brk)
		found_brk = p4_va_find_aligned_range_locked(mm_used_bm, 0,
				P4_MMU_USER_SLOTS, nr + P4_VA_BRK_HEADROOM_SLOTS,
				align, residue, false, &with_brk, &brk_disjoint);
	if (found_brk && brk_disjoint) {
		s = with_brk;
		disjoint = true;
		found = true;
	} else {
		found = p4_va_find_aligned_range_locked(mm_used_bm, 0,
				P4_MMU_USER_SLOTS, nr, align, residue, false,
				&s, &disjoint);
	}
	if (found) {
		/*
		 * Optional future brk room must not force an otherwise avoidable
		 * overlap or replace the minimum-overlap image under pressure.
		 */
		if (found_brk && s == with_brk)
			headroom = P4_VA_BRK_HEADROOM_SLOTS;
		p4_va_reserve_slots_locked(ctx, s, nr + headroom);
		if (headroom) {
			ctx->brk_resv_start = s + nr;
			ctx->brk_resv_nr = headroom;
		}
	}
	raw_spin_unlock_irqrestore(&p4_va_lock, flags);
	mmap_read_unlock(mm);
	if (!found)
		return -ENOMEM;

	if (disjoint)
		atomic_inc(&st_va_disjoint_allocs);
	else
		atomic_inc(&st_va_overlap_fallbacks);
	return P4_MMU_USER_START + ((unsigned long)s << PAGE_SHIFT);
}

static unsigned long p4_get_unmapped_area_common(struct file *filp,
						 unsigned long addr,
						 unsigned long len,
						 unsigned long flags,
						 vm_flags_t vm_flags,
						 bool topdown)
{
	struct mm_struct *mm = current->mm;
	struct esp32p4_mmu_ctx *ctx = mm ? READ_ONCE(mm->context.p4_mmu) : NULL;
	DECLARE_BITMAP(mm_used_bm, P4_MMU_USER_SLOT_CAP);
	unsigned int len_slots, s = 0;
	unsigned long irq_flags;
	bool disjoint = false;

	if (len > P4_MMU_USER_END - P4_MMU_USER_START)
		return -ENOMEM;

	len_slots = PAGE_ALIGN(len) >> PAGE_SHIFT;
	if (!len_slots)
		len_slots = 1;

	if (flags & MAP_FIXED) {
		if (addr >= P4_MMU_FLASH_XIP_START && addr < P4_MMU_FLASH_XIP_END) {
			if (!filp || (vm_flags & VM_WRITE) ||
			    len > P4_MMU_FLASH_XIP_END - addr)
				return -EINVAL;
			return addr;
		}
		if (!p4_user_range_usable(addr, len ?: PAGE_SIZE))
			return -EINVAL;
		if (ctx && (!(flags & MAP_FIXED_NOREPLACE) ||
			    !find_vma_intersection(mm, addr, addr + PAGE_ALIGN(len)))) {
			unsigned int s0 = (addr - P4_MMU_USER_START) >> PAGE_SHIFT;

			raw_spin_lock_irqsave(&p4_va_lock, irq_flags);
			p4_va_reserve_slots_locked(ctx, s0, len_slots);
			raw_spin_unlock_irqrestore(&p4_va_lock, irq_flags);
		}
		return addr;
	}

	if (ctx && !current->in_execve)
		p4_va_sync_mm_resv(mm, ctx);

	p4_va_build_vma_bitmap(mm, mm_used_bm, true);
	if (ctx && ctx->brk_resv_nr)
		bitmap_set(mm_used_bm, ctx->brk_resv_start, ctx->brk_resv_nr);

	if (addr) {
		addr = PAGE_ALIGN(addr);
		if (addr >= P4_MMU_USER_START && addr < P4_MMU_USER_END &&
		    len <= P4_MMU_USER_END - addr) {
			unsigned int hs = (addr - P4_MMU_USER_START) >> PAGE_SHIFT;

			if (p4_va_range_mm_free(mm_used_bm, hs, len_slots)) {
				bool free_global = true;
				unsigned int k;

				raw_spin_lock_irqsave(&p4_va_lock, irq_flags);
				for (k = 0; k < len_slots; k++) {
					if (p4_va_slot_refcnt[hs + k] != 0) {
						free_global = false;
						break;
					}
				}
				if (free_global) {
					if (ctx)
						p4_va_reserve_slots_locked(ctx, hs, len_slots);
					raw_spin_unlock_irqrestore(&p4_va_lock, irq_flags);
					atomic_inc(&st_va_disjoint_allocs);
					return addr;
				}
				raw_spin_unlock_irqrestore(&p4_va_lock, irq_flags);
			}
		}
	}

	raw_spin_lock_irqsave(&p4_va_lock, irq_flags);

	if (!p4_va_find_range_locked(mm_used_bm, 0, P4_MMU_USER_SLOTS,
				     len_slots, topdown, &s, &disjoint)) {
		raw_spin_unlock_irqrestore(&p4_va_lock, irq_flags);
		return -ENOMEM;
	}

	if (ctx)
		p4_va_reserve_slots_locked(ctx, s, len_slots);
	raw_spin_unlock_irqrestore(&p4_va_lock, irq_flags);

	if (disjoint)
		atomic_inc(&st_va_disjoint_allocs);
	else
		atomic_inc(&st_va_overlap_fallbacks);

	return P4_MMU_USER_START + ((unsigned long)s << PAGE_SHIFT);
}

unsigned long arch_get_unmapped_area(struct file *filp, unsigned long addr,
				     unsigned long len, unsigned long pgoff,
				     unsigned long flags, vm_flags_t vm_flags)
{
	return p4_get_unmapped_area_common(filp, addr, len, flags,
					   vm_flags, false);
}

unsigned long arch_get_unmapped_area_topdown(struct file *filp,
					     unsigned long addr,
					     unsigned long len,
					     unsigned long pgoff,
					     unsigned long flags,
					     vm_flags_t vm_flags)
{
	return p4_get_unmapped_area_common(filp, addr, len, flags,
					   vm_flags, true);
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

void *esp32p4_pte_alloc_one(struct mm_struct *mm)
{
	return kmem_cache_zalloc(p4_pte_cache, GFP_KERNEL);
}

void *esp32p4_pte_alloc_one_kernel(void)
{
	if (likely(p4_pte_cache))
		return kmem_cache_zalloc(p4_pte_cache, GFP_KERNEL);
	return (void *)__get_free_pages(GFP_KERNEL | __GFP_ZERO, 0);
}

void esp32p4_pte_free_raw(void *table)
{
	if (!table)
		return;
	if (unlikely(!p4_pte_cache || !folio_test_slab(virt_to_folio(table)))) {
		free_page((unsigned long)table);
		return;
	}
	kmem_cache_free(p4_pte_cache, table);
}

void esp32p4_pte_free(struct mm_struct *mm, void *pte)
{
	esp32p4_pte_free_raw(pte);
}

void esp32p4_pte_free_kernel(void *pte)
{
	esp32p4_pte_free_raw(pte);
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

#ifdef CONFIG_HIGHMEM
static pte_t p4_pkmap_entries[LAST_PKMAP];
#endif

unsigned long esp32p4_vmalloc_start __ro_after_init = P4_MMU_VMALLOC_START_HEADLESS;
EXPORT_SYMBOL(esp32p4_vmalloc_start);

static void __init p4_init_va_split(void)
{
	/* Reserve 4 MiB at the top of PSRAM for kernel VA (0x4bc00000..0x4c000000). */
	esp32p4_vmalloc_start = P4_MMU_VMALLOC_START_HEADLESS;
}

void __init esp32p4_mmu_init_boot(void)
{
	phys_addr_t ram_start = memblock_start_of_DRAM();
	phys_addr_t ram_end = PFN_PHYS(max_low_pfn);
	u32 pwr, s, linear_slots;

	static_assert(PAGE_SHIFT == P4_MMU_SLOT_SHIFT);
	static_assert(sizeof(unsigned long) == sizeof(u32));
	static_assert(P4_MMU_USER_SLOT_CAP <= P4_PMP_MAX_SLOTS_CAP);
	static_assert(P4_MMU_USER_SLOT_CAP <= U16_MAX);
	static_assert(P4_MMU_VMALLOC_START_HEADLESS > P4_MMU_LINEAR_END);
	static_assert(P4_MMU_VMALLOC_START_HEADLESS < P4_MMU_VMALLOC_END);
	static_assert(P4_MMU_VMALLOC_END <= P4_MMU_SCRATCH_START);
	static_assert(P4_MMU_SCRATCH_START + PAGE_SIZE <= P4_MMU_PKMAP_START);
	static_assert(P4_MMU_PKMAP_END <= P4_MMU_KMAP_START);
	static_assert(P4_MMU_KMAP_END <= P4_MMU_PSRAM_END);
	static_assert((P4_MMU_KMAP_END - P4_MMU_KMAP_START) >=
		      ((unsigned long)KM_MAX_IDX * NR_CPUS * PAGE_SIZE));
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
	p4_boot_linear_slots = linear_slots;
	p4_media_linear_end = ram_end;
	p4_init_va_split();
	p4_va_setup_kernel_holes(ram_end);
#ifdef CONFIG_HIGHMEM
	pkmap_page_table = p4_pkmap_entries;
#endif

	/* The active PSRAM stack already depends on SPL's page geometry. */
	pwr = readl(P4_MMU_POWER_CTRL);
	if (pwr & P4_MMU_PAGE_SIZE_MASK)
		panic("esp32p4-mmu: SPL did not configure 64 KiB MSPI0 pages");
	if ((pwr & (P4_MMU_POWER_FORCE_DOWN | P4_MMU_POWER_FORCE_UP)) !=
	    P4_MMU_POWER_FORCE_UP)
		writel((pwr & ~P4_MMU_POWER_FORCE_DOWN) | P4_MMU_POWER_FORCE_UP,
		       P4_MMU_POWER_CTRL);
	if ((readl(P4_MMU_POWER_CTRL) &
	     (P4_MMU_PAGE_SIZE_MASK | P4_MMU_POWER_FORCE_DOWN |
	      P4_MMU_POWER_FORCE_UP)) != P4_MMU_POWER_FORCE_UP)
		panic("esp32p4-mmu: MSPI0 is not powered with 64 KiB pages");

	/*
	 * ESP-IDF mmu_ll_write_entry() programs the PSRAM index and content
	 * registers. Keep each installed physical page at its linear address;
	 * the DT reservations inside that range remain reserved by memblock.
	 */
	for (s = 0; s < linear_slots; s++) {
		u32 expected = s | P4_MMU_ACCESS_BIT | P4_MMU_VALID_BIT;
		u32 actual = p4_mspi0_read(s) & P4_MMU_ENTRY_MASK;

		/* Do not rewrite a live identity mapping established by SPL. */
		if (actual == expected)
			continue;
		if (actual & P4_MMU_VALID_BIT)
			panic("esp32p4-mmu: non-identity boot MSPI0 slot %u: %#x",
			      s, actual);
		p4_mspi0_commit(s, expected);
	}
	for (; s < P4_MMU_SLOT_COUNT; s++)
		if (p4_mspi0_read(s) & P4_MMU_VALID_BIT)
			p4_mspi0_commit(s, 0);

	bitmap_zero(p4_hw_installed_bm, P4_MMU_USER_SLOTS);
	bitmap_zero(p4_hw_installed_writable, P4_MMU_USER_SLOTS);
	memset(p4_phys_alias_cnt, 0, sizeof(p4_phys_alias_cnt));
	bitmap_zero(p4_phys_linear_clean_bm, P4_MMU_LINEAR_SLOTS);
	p4_pmp_hw_slots = p4_pmp_detect_slots();
	p4_has_zbb = (p4_pmp_hw_slots >= 32);
	p4_user_bm_first_word = (u16)(find_first_zero_bit(p4_kernel_va_bm, P4_MMU_USER_SLOTS) >> 5);
	p4_user_bm_end_word = (u16)DIV_ROUND_UP(P4_MMU_USER_SLOTS, 32);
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
	p4_pte_cache = kmem_cache_create("p4_pte", PTRS_PER_PTE * sizeof(pte_t),
					 PTRS_PER_PTE * sizeof(pte_t),
					 SLAB_PANIC, NULL);
	p4_ctx_cache = kmem_cache_create("p4_mmu_ctx", sizeof(struct esp32p4_mmu_ctx),
					 0, SLAB_PANIC, NULL);
}

/*
 * Ensure CPU1 spare PMA slots match the unlocked OFF encoding (0x08000000)
 * when mask ROM left them zeroed and the following slot is not TOR.
 * TRM ch.2 §2.10.2.5 — pma_cfgn (A[31:30], ATTRIBUTE[27], TYPE[0]).
 */
static void p4_pmac_init_secondary_spares(void)
{
	bool gap, aux;

	if (p4_pmp_hw_slots != 16 ||
	    smp_processor_id() != 1 || IS_ENABLED(CONFIG_HOTPLUG_CPU))
		return;

	gap = !csr_read(P4_PMAC_GAP_CFG) && !csr_read(P4_PMAC_GAP_ADDR) &&
	      (csr_read(0xbc9) >> 30) != 1;
	aux = !p4_xip_cap_size && !csr_read(P4_PMAC_AUX_CFG) &&
	      !csr_read(P4_PMAC_AUX_ADDR) && (csr_read(0xbc3) >> 30) != 1;
	if (gap)
		csr_write(P4_PMAC_GAP_CFG, P4_PMAC_GAP_OFF);
	if (aux)
		csr_write(P4_PMAC_AUX_CFG, P4_PMAC_GAP_OFF);
	if (gap || aux) {
		asm volatile("fence iorw, iorw" ::: "memory");
		pr_info("esp32p4-pmac: CPU1 spare init attempted=%u,%u verified=%u,%u\n",
			gap, aux,
			csr_read(P4_PMAC_GAP_CFG) == P4_PMAC_GAP_OFF && csr_read(P4_PMAC_GAP_ADDR) == 0,
			csr_read(P4_PMAC_AUX_CFG) == P4_PMAC_GAP_OFF && csr_read(P4_PMAC_AUX_ADDR) == 0);
	}
}

void esp32p4_mmu_init_secondary_cpu(void)
{
	p4_pmac_init_secondary_spares();
	/*
	 * Scratch image only: ROM leaves slot2 OFF and unlocked on CPU1.
	 * The sole new cap is for the reserved immutable test packaging's permanently reserved hole.
	 * Never rewrite an in-use/locked slot or change the ROM broad grant.
	 */
	if (p4_xip_cap_size && p4_pmp_hw_slots == 16 && smp_processor_id() == 1 &&
	    csr_read(P4_XIP_PMAC_CFG) == 0x08000000U &&
	    csr_read(P4_XIP_PMAC_ADDR) == 0 &&
	    csr_read(0xbcf) == 0xc000001dU &&
	    csr_read(0xbdf) == 0x11ffffffU) {
		csr_write(P4_XIP_PMAC_ADDR, p4_pmp_napot_addr(p4_xip_cap_base, p4_xip_cap_size));
		csr_write(P4_XIP_PMAC_CFG, P4_XIP_RO_LOCKED);
		asm volatile("fence iorw, iorw" ::: "memory");
	}
	p4_pmp_init_cpu(smp_processor_id());
}

static u32 p4_xip_read_pma(unsigned int slot, bool address)
{
	switch (slot) {
	case 0: return address ? csr_read(0xbd0) : csr_read(0xbc0);
	case 1: return address ? csr_read(0xbd1) : csr_read(0xbc1);
	case 2: return address ? csr_read(0xbd2) : csr_read(0xbc2);
	case 3: return address ? csr_read(0xbd3) : csr_read(0xbc3);
	case 4: return address ? csr_read(0xbd4) : csr_read(0xbc4);
	case 5: return address ? csr_read(0xbd5) : csr_read(0xbc5);
	case 6: return address ? csr_read(0xbd6) : csr_read(0xbc6);
	case 7: return address ? csr_read(0xbd7) : csr_read(0xbc7);
	case 8: return address ? csr_read(0xbd8) : csr_read(0xbc8);
	case 9: return address ? csr_read(0xbd9) : csr_read(0xbc9);
	case 10: return address ? csr_read(0xbda) : csr_read(0xbca);
	case 11: return address ? csr_read(0xbdb) : csr_read(0xbcb);
	case 12: return address ? csr_read(0xbdc) : csr_read(0xbcc);
	case 13: return address ? csr_read(0xbdd) : csr_read(0xbcd);
	case 14: return address ? csr_read(0xbde) : csr_read(0xbce);
	case 15: return address ? csr_read(0xbdf) : csr_read(0xbcf);
	default: return 0;
	}
}

static void p4_pmac_verify_gap_cpu(void *unused)
{
	struct p4_cpu_state *state = &p4_cpus[smp_processor_id()];
	unsigned int i;

	for (i = 0; i < state->pmac_trusted_nr; i++)
		set_bit(smp_processor_id(), &p4_pmac_gap_verified[i]);
}

static int p4_pmac_gap_cpu_online(unsigned int cpu)
{
	if (p4_cpus[cpu].pmac_trusted_nr)
		p4_pmac_verify_gap_cpu(NULL);
	return 0;
}

static int p4_pmac_gap_cpu_offline(unsigned int cpu)
{
	unsigned int i;

	for (i = 0; i < P4_PMAC_GAP_NR; i++)
		clear_bit(cpu, &p4_pmac_gap_verified[i]);
	return 0;
}

/*
 * v1.3 TRM 1.10.2.5: keep cacheable write-back attributes, select
 * unlocked NAPOT and valid memory, and set only the read permission.
 * Test on a reserved kernel scratch alias of an owned page, never a user
 * grant. Success here is necessary but not sufficient for R/RW grouping.
 */

static void __init p4_pmac_verify_ro_cpu(void *arg)
{
	const unsigned long va = P4_MMU_SCRATCH_START;
	const unsigned int slot = (va - P4_MMU_PSRAM_BASE) >> PAGE_SHIFT;
	const u16 page = *(u16 *)arg;
	const u32 first = 0x635a14c7, next = 0x984bd253;
	unsigned int cpu = smp_processor_id(), i;
	u32 saved, read, addr = p4_pmp_napot_addr(va, PAGE_SIZE);
	void *p = (void *)va;
	unsigned long flags;
	u8 prep[P4_PMAC_GAP_NR] = { 0 }, stages[P4_PMAC_GAP_NR] = { 0 };
	int stores[P4_PMAC_GAP_NR] = { -ENODATA, -ENODATA };
	u32 after[P4_PMAC_GAP_NR] = { 0 };
	int map_ret;

	if (va < P4_MMU_PSRAM_BASE || va >= P4_MMU_PSRAM_END) {
		pr_info("esp32p4-pmac-ro: CPU%u skip scratch %#lx linear %pa\n",
			cpu, va, &p4_media_linear_end);
		return;
	}

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	p4_hw_mmu_write_slot(slot, page);
	map_ret = esp32p4_vm_cache_invalidate_scratch(va, PAGE_SIZE);
	if (map_ret)
		goto out;

	for (i = 0; i < p4_cpus[cpu].pmac_trusted_nr; i++) {
		struct p4_cpu_state *state = &p4_cpus[cpu];
		bool cap_ok, denied, preserved, recovered;

		if (!test_bit(cpu, &p4_pmac_gap_verified[i]))
			prep[i] = 1;
		else if (!p4_pmac_gap_readback(state, i, P4_PMAC_GAP_OFF, 0))
			prep[i] = 2;
		else if (copy_to_kernel_nofault(p, &first, sizeof(first)))
			prep[i] = 3;
		else if (copy_from_kernel_nofault(&saved, p, sizeof(saved)))
			prep[i] = 4;
		else if (saved != first)
			prep[i] = 5;
		else if (p4_cache_wb_inval_va(va, PAGE_SIZE))
			prep[i] = 6;
		if (prep[i])
			continue;

		p4_pmac_gap_program(state, i, P4_PMAC_GAP_RO, addr);
		cap_ok = p4_pmac_gap_readback(state, i, P4_PMAC_GAP_RO, addr) &&
			 !copy_from_kernel_nofault(&read, p, sizeof(read)) &&
			 read == first;
		if (cap_ok)
			stores[i] = copy_to_kernel_nofault(p, &next, sizeof(next));
		denied = cap_ok && stores[i] != 0;
		read = 0;
		preserved = !copy_from_kernel_nofault(&read, p, sizeof(read)) &&
			denied && read == first;
		after[i] = read;

		if (i == 0 && preserved) {
			bool rx_ok;
			p4_pmac_gap_program(state, i, P4_PMAC_GAP_RX, addr);
			rx_ok = p4_pmac_gap_readback(state, i, P4_PMAC_GAP_RX, addr) &&
				!copy_from_kernel_nofault(&read, p, sizeof(read)) &&
				read == first &&
				copy_to_kernel_nofault(p, &next, sizeof(next)) != 0;
			pr_info("esp32p4-pmac-rx: CPU%u ok=%d\n", cpu, rx_ok);
		}

		p4_pmac_gap_program(state, i, P4_PMAC_GAP_OFF, 0);
		if (!p4_pmac_gap_readback(state, i, P4_PMAC_GAP_OFF, 0))
			panic("esp32p4-pmac: failed to restore scratch permission");
		recovered = !copy_to_kernel_nofault(p, &next, sizeof(next)) &&
			    !copy_from_kernel_nofault(&read, p, sizeof(read)) &&
			    read == next;
		stages[i] = cap_ok | (denied << 1) | (preserved << 2) | (recovered << 3);
		if (p4_cache_wb_inval_va(va, PAGE_SIZE))
			goto out;
		if (preserved && recovered)
			set_bit(cpu, &p4_pmac_ro_verified[i]);
	}
out:
	if (p4_cache_wb_inval_va(va, PAGE_SIZE))
		panic("esp32p4-pmac: scratch cache cleanup failed");
	p4_hw_mmu_clear_slot(slot);
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	for (i = 0; i < min_t(unsigned int, p4_cpus[cpu].pmac_trusted_nr, 2); i++)
		pr_info("esp32p4-pmac-ro: CPU%u guard%u map=%d prep=%u stages=%#x store=%d after=%#x\n",
			cpu, i, map_ret, prep[i], stages[i], stores[i], after[i]);
}

static void __init p4_pmac_verify_ro(void)
{
	struct page *page;
	phys_addr_t phys;
	u16 ppn;

	/* Use an owned highmem page without a permanent cacheable alias. */
	/*
	 * This temporary owned page has the same allocation class as a user
	 * page-cache page. Neither GFP mask guarantees HighMem: keep the
	 * PageHighMem gate and report the actual result instead of touching
	 * a lowmem alias as if it were an independent scratch mapping.
	 */
	pr_info("esp32p4-pmac-ro: request=%#x allowed=%#x zone=%u\n",
		(__force unsigned int)(GFP_HIGHUSER_MOVABLE | __GFP_HIGHMEM),
		(__force unsigned int)gfp_allowed_mask,
		gfp_zone((GFP_HIGHUSER_MOVABLE | __GFP_HIGHMEM)));
	page = alloc_page((GFP_HIGHUSER_MOVABLE | __GFP_HIGHMEM));
	if (!page) {
		pr_info("esp32p4-pmac-ro: skip allocation failure\n");
		return;
	}
	phys = page_to_phys(page);
	pr_info("esp32p4-pmac-ro: owned page %pa highmem=%u linear=%pa max-page=%#lx\n",
		&phys, PageHighMem(page), &p4_media_linear_end, P4_MMU_PAGE_MASK);
	if (phys >= P4_MMU_PSRAM_BASE &&
	    phys - P4_MMU_PSRAM_BASE <= (P4_MMU_PAGE_MASK << PAGE_SHIFT)) {
		ppn = (phys - P4_MMU_PSRAM_BASE) >> PAGE_SHIFT;
		on_each_cpu(p4_pmac_verify_ro_cpu, &ppn, 1);
	}
	__free_page(page);
	pr_info("esp32p4-pmac-ro: verified harts %#lx aux %#lx\n",
		p4_pmac_ro_verified[0], p4_pmac_ro_verified[1]);
}
static bool __init p4_pmac_slot_safe_for_trusted(unsigned int slot)
{
	u64 previous = 0;
	const u64 start = P4_MMU_USER_START, end = P4_MMU_USER_END;
	u32 cfg, addr;
	unsigned int i;
	bool covered = false;

	if (slot >= P4_PMAC_MAX_SLOTS - 1)
		return false;
	if (slot == 2 && p4_xip_cap_size)
		return false;
	cfg = p4_read_pma(slot, false);
	addr = p4_read_pma(slot, true);
	if ((cfg >> 30) != 0 || (cfg & BIT(29)) || addr != 0)
		return false;
	if ((p4_read_pma(slot + 1, false) >> 30) == 1)
		return false;

	for (i = 0; i < P4_PMAC_MAX_SLOTS; i++) {
		u32 c = p4_read_pma(i, false);
		u32 a = p4_read_pma(i, true);
		u64 lo = previous, hi = (u64)a << 2;
		u32 mode = c >> 30;

		previous = hi;
		if (!mode)
			continue;
		if (mode == 3) {
			u64 size = 1ULL << (min_t(unsigned int,
						  __builtin_ctz(~a | BIT(29)), 29) + 3);
			lo = ((u64)a << 2) & ~(size - 1);
			hi = lo + size;
		} else if (mode != 1) {
			return false;
		}
		if (hi <= start || lo >= end)
			continue;
		if (i <= slot || (c & GENMASK(27, 24)) || (c & 0x1d) != 0x1d)
			return false;
		if (lo <= start && hi >= end)
			covered = true;
	}
	if (!covered)
		return false;
	p4_pmac_set_slot(slot, P4_PMAC_GAP_OFF, 0);
	if (p4_read_pma(slot, false) != P4_PMAC_GAP_OFF || p4_read_pma(slot, true) != 0)
		return false;
	return true;
}

static u32 p4_cpu0_boot_pma_cfg[P4_PMAC_MAX_SLOTS];
static u32 p4_cpu0_boot_pma_addr[P4_PMAC_MAX_SLOTS];
static u8 p4_cpu0_boot_pmac_slots[P4_PMAC_MAX_SLOTS];
static unsigned int p4_cpu0_boot_pmac_nr;
static bool p4_cpu0_pmac_unlocked;
static bool p4_cpu0_pmac_trusted_active;
static u32 p4_cpu1_pma15_cfg, p4_cpu1_pma15_addr;
static bool p4_cpu1_pma15_valid;

static __p4_sram_text void p4_cpu0_pmac_trusted_switch_cpu(void *arg)
{
	bool enable = *(bool *)arg;
	struct p4_cpu_state *state = &p4_cpus[0];
	unsigned long flags;
	unsigned int s;

	if (smp_processor_id() != 0)
		return;
	local_irq_save(flags);
	raw_spin_lock(&p4_hw_lock);
	if (enable && !p4_cpu0_pmac_trusted_active && p4_cpu0_pmac_unlocked) {
		/*
		 * Install NAPOT 0x40000000..0x4fffffff RWX+cacheable in slot 15
		 * (covers Flash XIP, PSRAM, ROM, cached SRAM while keeping
		 * 0x50000000.. peripherals and 0x8ff00000.. uncached DMA SRAM
		 * non-cacheable), then free all 15 slots 0..14 for userspace.
		 */
		p4_write_pma(15, false, P4_PMAC_GAP_OFF);
		asm volatile("fence iorw, iorw" ::: "memory");
		p4_write_pma(15, true, 0x11ffffffU);
		p4_write_pma(15, false, 0xc000001dU);
		asm volatile("fence iorw, iorw" ::: "memory");
		for (s = P4_PMAC_MAX_SLOTS - 1; s > 0; s--) {
			p4_write_pma(s - 1, false, P4_PMAC_GAP_OFF);
			p4_write_pma(s - 1, true, 0);
		}
		asm volatile("fence iorw, iorw" ::: "memory");
		for (s = 0; s < P4_PMAC_MAX_SLOTS - 1; s++) {
			state->pmac_trusted_slots[s] = s;
			state->pmac_trusted_plan[s] = (struct p4_pmac_entry){ 0, P4_PMAC_GAP_OFF };
		}
		state->pmac_trusted_nr = P4_PMAC_MAX_SLOTS - 1;
		p4_cpu0_pmac_trusted_active = true;
	} else if (!enable && p4_cpu0_pmac_trusted_active) {
		for (s = 0; s < P4_PMAC_MAX_SLOTS - 1; s++) {
			p4_write_pma(s, true, p4_cpu0_boot_pma_addr[s]);
			p4_write_pma(s, false, p4_cpu0_boot_pma_cfg[s]);
		}
		asm volatile("fence iorw, iorw" ::: "memory");
		p4_write_pma(15, false, P4_PMAC_GAP_OFF);
		p4_write_pma(15, true, p4_cpu0_boot_pma_addr[15]);
		p4_write_pma(15, false, p4_cpu0_boot_pma_cfg[15]);
		asm volatile("fence iorw, iorw" ::: "memory");
		for (s = 0; s < p4_cpu0_boot_pmac_nr; s++) {
			state->pmac_trusted_slots[s] = p4_cpu0_boot_pmac_slots[s];
			state->pmac_trusted_plan[s] = (struct p4_pmac_entry){ 0, P4_PMAC_GAP_OFF };
		}
		state->pmac_trusted_nr = p4_cpu0_boot_pmac_nr;
		p4_cpu0_pmac_trusted_active = false;
	}
	raw_spin_unlock(&p4_hw_lock);
	local_irq_restore(flags);
}

static void __init p4_pmac_discover_trusted_cpu(void *unused)
{
	unsigned int cpu = smp_processor_id();
	struct p4_cpu_state *state = &p4_cpus[cpu];
	unsigned int slot, nr = 0;

	if (cpu == 0) {
		bool all_unlocked = true;

		for (slot = 0; slot < P4_PMAC_MAX_SLOTS; slot++) {
			u32 c = p4_read_pma(slot, false);
			u32 a = p4_read_pma(slot, true);

			p4_cpu0_boot_pma_cfg[slot] = c;
			p4_cpu0_boot_pma_addr[slot] = a;
			if (c & BIT(29))
				all_unlocked = false;
		}
		p4_cpu0_pmac_unlocked = all_unlocked;
	} else if (cpu == 1) {
		u32 c = p4_read_pma(15, false);
		u32 a = p4_read_pma(15, true);

		p4_cpu1_pma15_cfg = c & ~BIT(29);
		p4_cpu1_pma15_addr = a;
		if ((c >> 30) != 0 && !(c & GENMASK(27, 24)) && (c & 0x1d) == 0x1d)
			p4_cpu1_pma15_valid = true;
	}

	for (slot = 0; slot < P4_PMAC_MAX_SLOTS - 1; slot++) {
		if (!p4_pmac_slot_safe_for_trusted(slot))
			continue;
		state->pmac_trusted_slots[nr] = slot;
		state->pmac_trusted_plan[nr] = (struct p4_pmac_entry){ 0, P4_PMAC_GAP_OFF };
		nr++;
	}
	state->pmac_trusted_nr = nr;
	if (cpu == 0) {
		memcpy(p4_cpu0_boot_pmac_slots, state->pmac_trusted_slots, nr);
		p4_cpu0_boot_pmac_nr = nr;
	}
	pr_info("esp32p4-pmac-trusted: CPU%u discovered %u free PMAC slots (unlocked=%d)\n",
		cpu, nr, cpu == 0 ? p4_cpu0_pmac_unlocked : 1);
}

static int __init p4_pmac_verify_gap(void)
{
	int ret;

	on_each_cpu(p4_pmac_discover_trusted_cpu, NULL, 1);
	if (IS_ENABLED(CONFIG_HOTPLUG_CPU)) {
		ret = cpuhp_setup_state(CPUHP_AP_ONLINE_DYN,
					"riscv/esp32p4-pmac-gap:online",
					p4_pmac_gap_cpu_online,
					p4_pmac_gap_cpu_offline);
		if (ret < 0)
			pr_warn("esp32p4-pmac-gap: cpuhp setup failed: %d\n", ret);
	} else {
		if (num_online_cpus() != 2)
			return 0;
		on_each_cpu(p4_pmac_verify_gap_cpu, NULL, 1);
	}
	/* Per-CPU verified PMAC slots (CPU0=2, CPU1=15). */
	pr_info("esp32p4-pmac-gap: verified harts %#lx aux %#lx\n",
		p4_pmac_gap_verified[0], p4_pmac_gap_verified[1]);
	p4_pmac_verify_ro();
	return 0;
}
late_initcall(p4_pmac_verify_gap);

static void __init p4_xip_verify_cpu(void *unused)
{
	u64 previous = 0;
	u64 start = p4_xip_cap_base, split = start + p4_xip_cap_size;
	u64 end = start + p4_xip_grant_size;
	unsigned int i;
	bool covered = false;

	if (!p4_xip_local_cap())
		return;
	/*
	 * Check the complete priority chain in the CPU address domain.
	 * Every overlapping entry must preserve the intended R/RX access
	 * and cacheable write-back attributes. The R-only cap is locked.
	 * Reject unsupported modes and partial permission conflicts.
	 */
	for (i = 0; i < 16; i++) {
		u32 cfg = p4_xip_read_pma(i, false);
		u32 addr = p4_xip_read_pma(i, true);
		u32 mode = cfg >> 30;
		u64 lo, hi;

		lo = previous;
		hi = (u64)addr << 2;
		previous = hi;
		if (!mode)
			continue;
		if (mode == 3) {
			u64 size = 1ULL << (min_t(unsigned int,
						 __builtin_ctz(~addr | BIT(29)), 29) + 3);

			lo = ((u64)addr << 2) & ~(size - 1);
			hi = lo + size;
		} else if (mode != 1) {
			return;
		}
		if (hi <= start || lo >= end)
			continue;
		if ((cfg & GENMASK(27, 24)) || !(cfg & BIT(0)) ||
		    !(cfg & BIT(4)))
			return;
		if (hi > split && !(cfg & BIT(2)))
			return;
		if (lo <= start && hi >= end)
			covered = true;
	}
	if (covered)
		set_bit(smp_processor_id(), &p4_xip_verified_harts);
}

static int __init p4_xip_verify(void)
{
	if (!p4_xip_cap_size || p4_pmp_hw_slots != 16 || num_online_cpus() != 2)
		return 0;
	on_each_cpu(p4_xip_verify_cpu, NULL, 1);
	pr_info("esp32p4-pmac-xip: base=%#x size=%#x verified=%#lx\\n",
		p4_xip_cap_base, p4_xip_cap_size, p4_xip_verified_harts);
	return 0;
}
late_initcall(p4_xip_verify);

static const char *const p4_evict_policy_names[P4_PMP_EVICT_NR] = {
	[P4_PMP_EVICT_RR] = "rr",
	[P4_PMP_EVICT_LRU] = "lru",
	[P4_PMP_EVICT_SIZE_LRU] = "size_lru",
	[P4_PMP_EVICT_COST_AGE] = "cost_age",
	[P4_PMP_EVICT_EXEC_LRU] = "exec_lru",
	[P4_PMP_EVICT_RANDOM] = "random",
};

/*
 * Async AXI GDMA pre-zeroed HighMem page pool (TRM ch.3 GDMA — AXI GDMA
 * memory-to-memory DMA_MEMSET to PSRAM 0x48000000..0x49ffffff).
 * HighMem pages have no permanent linear VA; p4_hw_user_unmap_locked() and
 * kunmap_local() always writeback+invalidate before freeing, and
 * p4_hw_user_map_impl_locked() / kmap_local_page() always invalidate on map.
 * Keeping at most 1 in-flight 64 KiB DMA_MEMSET uses ~2.4 KiB of the 8 KiB
 * AXI GDMA descriptor pool and overlaps page zeroing with CPU execution.
 */
#define P4_ZERO_POOL_TARGET	8U
#define P4_ZERO_LOW_WATER	4U
#define P4_ZERO_MAX_INFLIGHT	1U
#define P4_MMU_ZERO_DMA_SLOT	((P4_MMU_ZERO_DMA_VA - P4_MMU_PSRAM_BASE) >> PAGE_SHIFT)

static DEFINE_SPINLOCK(p4_zero_lock);
static LIST_HEAD(p4_zero_ready_list);
static unsigned int p4_zero_ready_cnt;
static unsigned int p4_zero_inflight_cnt;
static struct dma_chan *p4_zero_dma_chan;
static bool p4_zero_pool_ready;
static struct work_struct p4_zero_refill_work;
static atomic_t st_zero_pool_hits = ATOMIC_INIT(0);
static atomic_t st_zero_pool_misses = ATOMIC_INIT(0);
static atomic_t st_zero_pool_dma_ok = ATOMIC_INIT(0);
static atomic_t st_zero_pool_dma_err = ATOMIC_INIT(0);
static atomic_t st_zero_pool_drained = ATOMIC_INIT(0);

static void p4_zero_dma_done(void *param);

static bool p4_zero_submit_one(gfp_t gfp)
{
	struct dma_async_tx_descriptor *tx;
	struct page *page;
	unsigned long flags;
	dma_cookie_t cookie;
	phys_addr_t pa;
	u16 phys_page;

	if (!READ_ONCE(p4_zero_pool_ready) || !p4_zero_dma_chan)
		return false;

	spin_lock_irqsave(&p4_zero_lock, flags);
	if (p4_zero_inflight_cnt >= P4_ZERO_MAX_INFLIGHT ||
	    p4_zero_ready_cnt + p4_zero_inflight_cnt >= P4_ZERO_POOL_TARGET) {
		spin_unlock_irqrestore(&p4_zero_lock, flags);
		return true;
	}
	p4_zero_inflight_cnt++;
	spin_unlock_irqrestore(&p4_zero_lock, flags);

	page = alloc_pages(gfp, 0);
	if (!page) {
		spin_lock_irqsave(&p4_zero_lock, flags);
		p4_zero_inflight_cnt--;
		spin_unlock_irqrestore(&p4_zero_lock, flags);
		return false;
	}

	pa = page_to_phys(page);
	if (!p4_pfn_to_psram_page(page_to_pfn(page), &phys_page)) {
		spin_lock_irqsave(&p4_zero_lock, flags);
		p4_zero_inflight_cnt--;
		spin_unlock_irqrestore(&p4_zero_lock, flags);
		__free_page(page);
		return false;
	}

	if (p4_has_linear_page(pa)) {
		/*
		 * Clean and invalidate any stale CPU D-cache lines for this
		 * linearly mapped PSRAM page before AXI GDMA zeroes it directly.
		 */
		p4_sync_linear_page(pa);
		tx = dmaengine_prep_dma_memset(p4_zero_dma_chan,
					       (dma_addr_t)pa, 0,
					       PAGE_SIZE, DMA_PREP_INTERRUPT);
	} else {
		/*
		 * HighMem pages have no linear mapping, so map the page into the
		 * dedicated kernel-only P4_MMU_ZERO_DMA_VA slot for the duration
		 * of this single in-flight DMA_MEMSET.
		 */
		raw_spin_lock_irqsave(&p4_hw_lock, flags);
		p4_hw_mmu_write_slot(P4_MMU_ZERO_DMA_SLOT, phys_page);
		raw_spin_unlock_irqrestore(&p4_hw_lock, flags);

		tx = dmaengine_prep_dma_memset(p4_zero_dma_chan,
					       (dma_addr_t)P4_MMU_ZERO_DMA_VA, 0,
					       PAGE_SIZE, DMA_PREP_INTERRUPT);
	}
	if (!tx) {
		if (!p4_has_linear_page(pa)) {
			raw_spin_lock_irqsave(&p4_hw_lock, flags);
			p4_hw_mmu_clear_slot(P4_MMU_ZERO_DMA_SLOT);
			raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
		}
		spin_lock_irqsave(&p4_zero_lock, flags);
		p4_zero_inflight_cnt--;
		spin_unlock_irqrestore(&p4_zero_lock, flags);
		atomic_inc(&st_zero_pool_dma_err);
		__free_page(page);
		return false;
	}
	tx->callback = p4_zero_dma_done;
	tx->callback_param = page;

	cookie = dmaengine_submit(tx);
	if (dma_submit_error(cookie)) {
		if (!p4_has_linear_page(pa)) {
			raw_spin_lock_irqsave(&p4_hw_lock, flags);
			p4_hw_mmu_clear_slot(P4_MMU_ZERO_DMA_SLOT);
			raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
		}
		spin_lock_irqsave(&p4_zero_lock, flags);
		p4_zero_inflight_cnt--;
		spin_unlock_irqrestore(&p4_zero_lock, flags);
		atomic_inc(&st_zero_pool_dma_err);
		__free_page(page);
		return false;
	}
	dma_async_issue_pending(p4_zero_dma_chan);
	return true;
}

static void p4_zero_dma_done(void *param)
{
	struct page *page = param;
	unsigned long flags;
	bool need_more;

	if (!p4_has_linear_page(page_to_phys(page))) {
		raw_spin_lock_irqsave(&p4_hw_lock, flags);
		p4_hw_mmu_clear_slot(P4_MMU_ZERO_DMA_SLOT);
		raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	}

	spin_lock_irqsave(&p4_zero_lock, flags);
	p4_zero_inflight_cnt--;
	list_add_tail(&page->lru, &p4_zero_ready_list);
	p4_zero_ready_cnt++;
	need_more = READ_ONCE(p4_zero_pool_ready) &&
		    p4_zero_ready_cnt + p4_zero_inflight_cnt < P4_ZERO_POOL_TARGET &&
		    p4_zero_inflight_cnt < P4_ZERO_MAX_INFLIGHT;
	spin_unlock_irqrestore(&p4_zero_lock, flags);
	atomic_inc(&st_zero_pool_dma_ok);
	if (need_more)
		p4_zero_submit_one(GFP_NOWAIT | __GFP_HIGHMEM | __GFP_MOVABLE |
				   __GFP_NOWARN | __GFP_NORETRY);
}

static void p4_zero_refill_fn(struct work_struct *work)
{
	p4_zero_submit_one(GFP_HIGHUSER_MOVABLE | __GFP_HIGHMEM |
			   __GFP_NOWARN | __GFP_NORETRY);
}

static unsigned long p4_zero_pool_drain(void)
{
	LIST_HEAD(local);
	struct page *page, *tmp;
	unsigned long flags, freed = 0;

	spin_lock_irqsave(&p4_zero_lock, flags);
	list_splice_init(&p4_zero_ready_list, &local);
	p4_zero_ready_cnt = 0;
	spin_unlock_irqrestore(&p4_zero_lock, flags);

	list_for_each_entry_safe(page, tmp, &local, lru) {
		list_del_init(&page->lru);
		__free_page(page);
		freed++;
	}
	if (freed)
		atomic_add((int)freed, &st_zero_pool_drained);
	return freed;
}

struct folio * __p4_sram_text
esp32p4_vma_alloc_zeroed_movable_folio(struct vm_area_struct *vma,
				       unsigned long vaddr)
{
	struct page *page = NULL;
	struct folio *folio;
	unsigned long flags;
	bool need_refill = false;

	if (likely(READ_ONCE(p4_zero_pool_ready))) {
		spin_lock_irqsave(&p4_zero_lock, flags);
		if (!list_empty(&p4_zero_ready_list)) {
			page = list_first_entry(&p4_zero_ready_list, struct page, lru);
			list_del_init(&page->lru);
			p4_zero_ready_cnt--;
		}
		need_refill = p4_zero_ready_cnt <= P4_ZERO_LOW_WATER &&
			      p4_zero_inflight_cnt < P4_ZERO_MAX_INFLIGHT;
		spin_unlock_irqrestore(&p4_zero_lock, flags);

		if (need_refill &&
		    !p4_zero_submit_one(GFP_NOWAIT | __GFP_HIGHMEM | __GFP_MOVABLE |
					__GFP_NOWARN | __GFP_NORETRY))
			schedule_work(&p4_zero_refill_work);
		if (likely(page)) {
			atomic_inc(&st_zero_pool_hits);
			return page_folio(page);
		}
		atomic_inc(&st_zero_pool_misses);
	}

	folio = vma_alloc_folio(GFP_HIGHUSER_MOVABLE | __GFP_HIGHMEM, 0, vma, vaddr);
	if (folio && user_alloc_needs_zeroing())
		clear_user_highpage(&folio->page, vaddr);
	return folio;
}
EXPORT_SYMBOL_GPL(esp32p4_vma_alloc_zeroed_movable_folio);

static int __init p4_zero_pool_init(void)
{
	dma_cap_mask_t mask;

	dma_cap_zero(mask);
	dma_cap_set(DMA_MEMSET, mask);
	p4_zero_dma_chan = dma_request_channel(mask, NULL, NULL);
	if (!p4_zero_dma_chan) {
		pr_warn("ESP32-P4 MMU: no DMA_MEMSET channel for async zero-page pool\n");
		return 0;
	}
	INIT_WORK(&p4_zero_refill_work, p4_zero_refill_fn);
	WRITE_ONCE(p4_zero_pool_ready, true);
	schedule_work(&p4_zero_refill_work);
	pr_info("ESP32-P4 MMU: async GDMA zero-page pool active (chan=%s target=%u)\n",
		dma_chan_name(p4_zero_dma_chan), P4_ZERO_POOL_TARGET);
	return 0;
}
late_initcall(p4_zero_pool_init);

struct p4_pm_usage_sample {
	u8 pmp_used[NR_CPUS];
	u8 pmp_cap[NR_CPUS];
	u8 pmac_used[NR_CPUS];
	u8 pmac_cap[NR_CPUS];
};

static void p4_sample_pm_usage_cpu(void *data)
{
	struct p4_pm_usage_sample *u = data;
	unsigned int cpu = smp_processor_id();
	unsigned int i, pmp_cnt = 0, pmac_cnt = 0;

	for (i = 0; i < p4_pmp_hw_slots; i++) {
		if (p4_pmp_read_byte(i) & P4_PMP_A_MASK)
			pmp_cnt++;
	}
	for (i = 0; i < 16; i++) {
		if ((p4_xip_read_pma(i, false) >> 30) != 0)
			pmac_cnt++;
	}
	u->pmp_used[cpu] = pmp_cnt;
	u->pmp_cap[cpu] = p4_pmp_hw_slots;
	u->pmac_used[cpu] = pmac_cnt;
	u->pmac_cap[cpu] = 16;
}

static int p4_mspi_lifecycle_show(struct seq_file *m, void *v)
{
	static const char * const names[] = {
		"peer_held", "peer_revoked", "cache_begin", "cache_end", "table_retired",
		"requested", "acknowledged",
	};
	static const char * const groups[] = { "local", "peer", "admission" };
	struct p4_retire_sample samples[ARRAY_SIZE(groups)];
	unsigned long flags;
	unsigned int i, j;

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	samples[0] = p4_retire_local;
	samples[1] = p4_retire_peer;
	samples[2] = p4_admission_peer;
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	for (i = 0; i < ARRAY_SIZE(samples); i++) {
		for (j = 0; j < P4_RETIRE_NR_STEPS; j++) {
			const struct p4_retire_point *p = &samples[i].step[j];

			if (!p->order)
				continue;
			seq_printf(m,
				   "%s %s order=%u hart=%u hart_seq=%u spi_axi_idle=%u axi_afifo_idle=%u result=%d\n",
				   groups[i], names[j], p->order,
				   p->hart, p->hart_seq,
				   !!(p->fifo & P4_MSPI0_SPI_AXI_IDLE),
				   !!(p->fifo & P4_MSPI0_AXI_AFIFO_IDLE), p->result);
		}
	}
	return 0;
}

static int p4mmu_stats_show(struct seq_file *m, void *v)
{
	struct p4_pm_usage_sample pm_usage = {};
	unsigned long flags;
	unsigned int cpu, pmp_capacity = 0, pmp_grants_active = 0;
	unsigned int s, slots_in_use = 0;
	unsigned long slots_refsum = 0;
	u64 refill_pages, load_grants, load_pages, consolidations, freed_slots;
	u64 grants_programmed, cap_checks, cap_hits;
	u64 evictions, evicted_pages, refill_cycles_total;
	u64 freed_samples, freed_sum;
	u32 freed_max;
	u32 refill_cycles_max, hist[P4_PMP_MAX_ORDER + 1];
	enum p4_pmp_evict_policy pol;
	int o;

	on_each_cpu(p4_sample_pm_usage_cpu, &pm_usage, 1);

	raw_spin_lock_irqsave(&p4_va_lock, flags);
	for (s = 0; s < P4_MMU_USER_SLOTS; s++) {
		u16 r = p4_va_slot_refcnt[s];

		if (r) {
			slots_in_use++;
			slots_refsum += r;
		}
	}
	raw_spin_unlock_irqrestore(&p4_va_lock, flags);

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	refill_pages = st_pmp_refill_pages;
	load_grants = st_pmp_load_grants;
	grants_programmed = st_pmp_grants_programmed;
	cap_checks = p4_xip_cap_checks;
	cap_hits = p4_xip_cap_hits;
	for_each_online_cpu(cpu) {
		pmp_capacity += p4_cpus[cpu].pmp_nr_slots;
		pmp_grants_active += p4_cpus[cpu].pmp_table.used;
	}
	load_pages = st_pmp_load_pages;
	consolidations = st_pmp_consolidations;
	freed_slots = st_pmp_freed_slots;
	freed_samples = p4_trusted_freed_slots_samples;
	freed_sum = p4_trusted_freed_slots_sum;
	freed_max = p4_trusted_freed_slots_max;
	evictions = st_pmp_evictions;
	evicted_pages = st_pmp_evicted_pages;
	refill_cycles_total = st_pmp_refill_cycles_total;
	refill_cycles_max = st_pmp_refill_cycles_max;
	pol = READ_ONCE(p4_pmp_evict_policy);
	for (o = 0; o <= (int)P4_PMP_MAX_ORDER; o++)
		hist[o] = st_pmp_order_hist[o];
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);

	seq_printf(m, "media_live_pages: %d\n", atomic_read(&p4_media_live_pages));
	seq_printf(m, "user_va_slots=%lu\n", P4_MMU_USER_SLOTS);
	seq_printf(m, "user_va_usable_slots=%lu\n", P4_MMU_USER_SLOTS -
		   bitmap_weight(p4_kernel_va_bm, P4_MMU_USER_SLOTS));
	seq_printf(m, "user_mm_ctx_bytes=%zu\n", sizeof(struct esp32p4_mmu_ctx));
	for (s = 0; s < P4_MMU_USER_SLOTS; ) {
		unsigned int end;

		s = find_next_zero_bit(p4_kernel_va_bm, P4_MMU_USER_SLOTS, s);
		if (s == P4_MMU_USER_SLOTS)
			break;
		end = find_next_bit(p4_kernel_va_bm, P4_MMU_USER_SLOTS, s);
		seq_printf(m, "user_va_window=%#lx-%#lx\n",
			   P4_MMU_USER_START + ((unsigned long)s << PAGE_SHIFT),
			   P4_MMU_USER_START + ((unsigned long)end << PAGE_SHIFT));
		s = end;
	}
	seq_printf(m, "switch_mm=%d\n", atomic_read(&st_switch_mm));
	seq_printf(m, "fastpath_same_mm=%d\n", atomic_read(&st_fastpath_same_mm));
	seq_printf(m, "fastpath_unchanged_map=%d\n", atomic_read(&st_fastpath_unchanged_map));
	seq_printf(m, "pmp_hw_slots=%u\n", p4_pmp_hw_slots);
	seq_printf(m, "pmp_extended_grants=%d\n", atomic_read(&st_pmp_extended_grants));
	seq_printf(m, "pmp_loads=%d\n", atomic_read(&st_pmp_loads));
	seq_printf(m, "pmp_refills=%d\n", atomic_read(&st_pmp_refills));
	seq_printf(m, "pmp_xip_refills=%d\n", atomic_read(&st_pmp_xip_refills));
	seq_printf(m, "pmp_xip_full_refills=%d\n", atomic_read(&st_pmp_xip_full_refills));
	seq_printf(m, "pmp_psram_refills=%d\n", atomic_read(&st_pmp_psram_refills));
	seq_printf(m, "pmp_psram_full_refills=%d\n", atomic_read(&st_pmp_psram_full_refills));
	seq_printf(m, "mmu_writes=%d\n", atomic_read(&st_mmu_writes));
	seq_printf(m, "pmac_effective_map_hits=%u\n", READ_ONCE(p4_eff_perm_hits));
	seq_printf(m, "pmac_effective_map_misses=%u\n", READ_ONCE(p4_eff_perm_misses));
	seq_printf(m, "mapping_txns=%d\n", atomic_read(&st_mapping_txns));
	seq_printf(m, "pmp_sigreturn_grants=%d\n", atomic_read(&st_sigreturn_grants));
	seq_printf(m, "compat_admits=%d\n", atomic_read(&st_compat_admits));
	seq_printf(m, "conflict_withdraws=%d\n", atomic_read(&st_conflict_withdraws));
	seq_printf(m, "withdraw_timeouts=%d\n", atomic_read(&st_withdraw_timeouts));
	seq_printf(m, "concurrent_compat_pairs=%d\n", atomic_read(&st_concurrent_compat_pairs));
	seq_printf(m, "page_faults=%d\n", atomic_read(&st_page_faults));
	seq_printf(m, "pmp_fast_faults=%d\n", atomic_read(&st_pmp_fast_faults));
	seq_printf(m, "uaccess_calls=%d\n", atomic_read(&st_uaccess_calls));
	seq_printf(m, "uaccess_faults=%d\n", atomic_read(&st_uaccess_faults));
	seq_printf(m, "retiring_alias_waits=%d\n", atomic_read(&st_retiring_alias_waits));
	seq_printf(m, "uaccess_cow_faults=%d\n", atomic_read(&st_uaccess_cow_faults));
	seq_printf(m, "cache_attempts=%d\n", atomic_read(&st_cache_attempts));
	seq_printf(m, "cache_ok=%d\n", atomic_read(&st_cache_ok));
	seq_printf(m, "cache_errors=%d\n", atomic_read(&st_cache_errors));
	seq_printf(m, "tlb_flushes=%d\n", atomic_read(&st_tlb_flushes));
	seq_printf(m, "sched_compat_picks=%d\n", atomic_read(&st_sched_compat_picks));
	seq_printf(m, "sched_conflict_defers=%d\n", atomic_read(&st_sched_conflict_defers));
	seq_printf(m, "pmp_refill_pages=%llu\n", refill_pages);
	seq_printf(m, "pmp_load_grants=%llu\n", load_grants);
	seq_printf(m, "pmp_grants_programmed=%llu\n", grants_programmed);
	seq_printf(m, "pmac_xip_checks=%llu\n", cap_checks);
	seq_printf(m, "pmac_xip_hits=%llu\n", cap_hits);
	seq_printf(m, "pmac_rw_installs=%d\n", atomic_read(&p4_pmac_rw_installs));
	seq_printf(m, "pmac_rw_wide_installs=%d\n",
		   atomic_read(&p4_pmac_rw_wide_installs));
	seq_printf(m, "pmac_data_gap_installs=%d\n",
		   atomic_read(&p4_pmac_data_gap_installs));
	seq_printf(m, "pmac_retry_generations=%d\n",
		   atomic_read(&p4_pmac_retry_generations));
	seq_printf(m, "pmac_retry_released=%d\n",
		   atomic_read(&p4_pmac_retry_released));
	seq_printf(m, "pmac_ro_verified=%#lx,%#lx\n", p4_pmac_ro_verified[0], p4_pmac_ro_verified[1]);
	seq_printf(m, "pmac_gap_verified=%#lx\n", p4_pmac_gap_verified[0]);
	seq_printf(m, "pmac_gap_aux_verified=%#lx\n", p4_pmac_gap_verified[1]);
	seq_printf(m, "pmac_gap_double=%d\n", atomic_read(&p4_pmac_gap_double));
	seq_printf(m, "pmac_gap_installs=%d\n", atomic_read(&p4_pmac_gap_installs));
	seq_printf(m, "pmac_gap_uses=%d\n", atomic_read(&p4_pmac_gap_uses));
	seq_printf(m, "pmac_gap_searches=%d\n", atomic_read(&p4_pmac_gap_searches));
	seq_printf(m, "pmac_gap_releases=%d\n", atomic_read(&p4_pmac_gap_releases));
	seq_printf(m, "pmp_grants_active=%u\n", pmp_grants_active);
	seq_printf(m, "pmp_slot_capacity=%u\n", pmp_capacity);
	seq_printf(m, "pmp_random_seed=%u\n", p4_pmp_random_seed);
	seq_printf(m, "pmp_load_pages=%llu\n", load_pages);
	seq_printf(m, "pmp_consolidations=%llu\n", consolidations);
	seq_printf(m, "pmp_freed_slots=%llu\n", freed_slots);
	seq_printf(m, "pmp_evictions=%llu\n", evictions);
	seq_printf(m, "pmp_xip_evictions=%llu\n", st_pmp_xip_evictions);
	seq_printf(m, "pmp_xip_full_evictions=%llu\n", st_pmp_xip_full_evictions);
	seq_printf(m, "pmp_psram_evictions=%llu\n", st_pmp_psram_evictions);
	seq_printf(m, "pmp_psram_full_evictions=%llu\n", st_pmp_psram_full_evictions);
	seq_printf(m, "pmp_evicted_pages=%llu\n", evicted_pages);
	seq_printf(m, "pmp_refill_cycles_total=%llu\n", refill_cycles_total);
	seq_printf(m, "pmp_refill_cycles_max=%u\n", refill_cycles_max);
	seq_printf(m, "pmp_evict_policy=%s\n",
		   (pol < P4_PMP_EVICT_NR) ? p4_evict_policy_names[pol] : "unknown");
	seq_printf(m, "pmp_order_hist=%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
		   hist[0], hist[1], hist[2], hist[3], hist[4],
		   hist[5], hist[6], hist[7], hist[8]);
	seq_printf(m, "va_disjoint_allocs=%d\n", atomic_read(&st_va_disjoint_allocs));
	seq_printf(m, "va_overlap_fallbacks=%d\n", atomic_read(&st_va_overlap_fallbacks));
	seq_printf(m, "va_slots_in_use=%u\n", slots_in_use);
	seq_printf(m, "va_slots_refsum=%lu\n", slots_refsum);
	seq_printf(m, "ro_alias_shares=%d\n", atomic_read(&st_ro_alias_shares));
	seq_printf(m, "linear_clean_skips=%d\n", atomic_read(&st_linear_clean_skips));
	seq_printf(m, "fast_ecalls=%d\n", atomic_read(&st_fast_ecalls));
	seq_printf(m, "write_claim_yields=%d\n", atomic_read(&st_write_claim_yields));
	seq_printf(m, "dcache_alias_flushes=%d\n", atomic_read(&st_dcache_alias_flushes));
	seq_printf(m, "zero_pool_ready=%u\nzero_pool_inflight=%u\n",
		   READ_ONCE(p4_zero_ready_cnt), READ_ONCE(p4_zero_inflight_cnt));
	seq_printf(m, "zero_pool_hits=%d\nzero_pool_misses=%d\n",
		   atomic_read(&st_zero_pool_hits), atomic_read(&st_zero_pool_misses));
	seq_printf(m, "zero_pool_dma_ok=%d\nzero_pool_dma_err=%d\nzero_pool_drained=%d\n",
		   atomic_read(&st_zero_pool_dma_ok), atomic_read(&st_zero_pool_dma_err),
		   atomic_read(&st_zero_pool_drained));
	seq_printf(m, "hybrid_enabled=%u\ncow_only=%u\n",
		   READ_ONCE(p4_trusted_enabled), READ_ONCE(p4_cow_only));
	seq_printf(m, "mspi_hw_error=%d\n", atomic_read(&st_mspi_hw_error));
	seq_printf(m, "cpu_psram_bus_faults=%d\ncpu_psram_mixed_faults=%d\n",
		   atomic_read(&st_cpu_psram_bus_faults),
		   atomic_read(&st_cpu_psram_mixed_faults));
	seq_printf(m, "vmalloc_slot_installs=%d\nvmalloc_slot_retires=%d\n",
		   atomic_read(&st_vmalloc_slot_installs),
		   atomic_read(&st_vmalloc_slot_retires));
	seq_printf(m, "kernel_flush_unmapped_skips=%d\nmspi_split_writebacks=%d\n",
		   atomic_read(&st_kernel_flush_unmapped_skips),
		   atomic_read(&st_mspi_split_writebacks));
	seq_printf(m, "mspi_safe_aborts=%d\nmspi_unconfirmed_aborts=%d\n",
		   atomic_read(&st_mspi_safe_aborts),
		   atomic_read(&st_mspi_unconfirmed_aborts));
	seq_printf(m, "pmac_fixed_migrated=0\n");
	seq_printf(m, "freed_pmp_slots_samples=%llu\nfreed_pmp_slots_sum=%llu\nfreed_pmp_slots_max=%u\n",
		   freed_samples, freed_sum, freed_max);
	for_each_online_cpu(cpu)
		seq_printf(m, "cpu%u_pmp_used=%u\ncpu%u_pmp_cap=%u\ncpu%u_pmac_used=%u\ncpu%u_pmac_cap=%u\n",
			   cpu, pm_usage.pmp_used[cpu], cpu, pm_usage.pmp_cap[cpu],
			   cpu, pm_usage.pmac_used[cpu], cpu, pm_usage.pmac_cap[cpu]);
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

static void p4_trusted_mode_revoke(void *unused)
{
	unsigned long flags;
	unsigned int cpu = smp_processor_id();

	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	p4_revoke_local_locked(cpu);
	asm volatile("fence.i" ::: "memory");
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
}

/* Runtime control for the COW-only overlay inside the unified hybrid path. */
static ssize_t p4_trusted_mode_write(struct file *file, const char __user *buf,
				     size_t count, loff_t *pos)
{
	unsigned long flags;
	bool enable;
	int err;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	err = kstrtobool_from_user(buf, count, &enable);
	if (err)
		return err;
	mutex_lock(&p4_trusted_mode_lock);
	if (enable && !p4_trusted_fault_path_ready()) {
		mutex_unlock(&p4_trusted_mode_lock);
		return -EOPNOTSUPP;
	}
	if (enable != READ_ONCE(p4_trusted_enabled)) {
		mutex_lock(&p4_txn_mutex);
		raw_spin_lock_irqsave(&p4_hw_lock, flags);
		p4_trusted_stopping = !enable;
		raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
		on_each_cpu(p4_trusted_mode_revoke, NULL, 1);
		smp_call_function_single(0, p4_cpu0_pmac_trusted_switch_cpu, &enable, 1);
		raw_spin_lock_irqsave(&p4_hw_lock, flags);
		if (enable) {
			p4_cow_only_since_ns = ktime_get_mono_fast_ns();
			p4_trusted_enabled_since_ns = p4_cow_only_since_ns;
		} else {
			u64 now = ktime_get_mono_fast_ns();
			if (p4_cow_only_since_ns) {
				p4_cow_only_ns += now - p4_cow_only_since_ns;
				p4_cow_only_since_ns = 0;
			}
			if (p4_trusted_enabled_since_ns) {
				p4_trusted_enabled_ns += now - p4_trusted_enabled_since_ns;
				p4_trusted_enabled_since_ns = 0;
			}
		}
		WRITE_ONCE(p4_cow_only, enable);
		WRITE_ONCE(p4_trusted_enabled, enable);
		WRITE_ONCE(p4_trusted_stopping, false);
		raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
		mutex_unlock(&p4_txn_mutex);
	}
	mutex_unlock(&p4_trusted_mode_lock);
	return count;
}

static int p4_trusted_mode_show(struct seq_file *m, void *unused)
{
	struct p4_pm_usage_sample pm_usage = {};
	unsigned int active = 0, guards = 0, denies = 0, pages = 0, peak, needed;
	unsigned int psram_dyn = 0, xip_dyn = 0;
	u64 now, enabled, cow_ns, full, per_hart[NR_CPUS] = {};
	u64 plans, old_fails, rescued, saved, freed_samples, freed_sum;
	u32 freed_max;
	unsigned long flags;
	unsigned int cpu;

	on_each_cpu(p4_sample_pm_usage_cpu, &pm_usage, 1);
	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	now = ktime_get_mono_fast_ns();
	enabled = p4_trusted_enabled_ns;
	if (p4_trusted_enabled_since_ns)
		enabled += now - p4_trusted_enabled_since_ns;
	cow_ns = p4_cow_only_ns;
	if (p4_cow_only_since_ns)
		cow_ns += now - p4_cow_only_since_ns;
	full = p4_trusted_all_ns;
	if (p4_trusted_all_since_ns)
		full += now - p4_trusted_all_since_ns;
	for_each_online_cpu(cpu) {
		const struct p4_cpu_state *state = &p4_cpus[cpu];
		const struct p4_pmp_table_state *t = &state->pmp_table;
		unsigned int i;

		per_hart[cpu] = state->trusted_active_ns;
		if (!state->trusted_wide)
			continue;
		if (state->trusted_since_ns)
			per_hart[cpu] += now - state->trusted_since_ns;
		active++;
		guards += state->trusted_ro_slots;
		denies += state->trusted_deny_slots;
		pages += bitmap_weight(state->trusted_covered, P4_MMU_USER_SLOTS);
		for (i = 0; i < t->nr_slots; i++) {
			if (!(t->valid_bm & BIT(i)))
				continue;
			if (t->base[i] >= P4_MMU_USER_START && t->base[i] < P4_MMU_USER_END)
				psram_dyn++;
			if (t->base[i] >= P4_MMU_FLASH_XIP_START && t->base[i] < P4_MMU_FLASH_XIP_END)
				xip_dyn++;
		}
	}
	peak = p4_trusted_peak_guards;
	needed = p4_trusted_budget_needed;
	plans = p4_trusted_paired_plans;
	old_fails = p4_trusted_paired_old_fails;
	rescued = p4_trusted_paired_rescued;
	saved = p4_trusted_paired_saved;
	freed_samples = p4_trusted_freed_slots_samples;
	freed_sum = p4_trusted_freed_slots_sum;
	freed_max = p4_trusted_freed_slots_max;
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	seq_printf(m, "trusted_enabled=%u\nhybrid_enabled=%u\ncow_only=%u\ncow_only_ns=%llu\n",
		   READ_ONCE(p4_cow_only), READ_ONCE(p4_trusted_enabled),
		   READ_ONCE(p4_cow_only), cow_ns);
	seq_printf(m, "mspi_hw_error=%d\n", atomic_read(&st_mspi_hw_error));
	seq_printf(m, "freed_pmp_slots_samples=%llu\nfreed_pmp_slots_sum=%llu\nfreed_pmp_slots_max=%u\n",
		   freed_samples, freed_sum, freed_max);
	seq_printf(m, "trusted_perm_guards=%d\ntrusted_fallback_fault_path=%d\ntrusted_fallback_not_worth=%d\n",
		   atomic_read(&p4_trusted_perm_guards),
		   atomic_read(&p4_trusted_fallback_fault_path),
		   atomic_read(&p4_trusted_fallback_not_worth));
	for_each_online_cpu(cpu)
		seq_printf(m, "cpu%u_pmp_used=%u\ncpu%u_pmp_cap=%u\ncpu%u_pmac_used=%u\ncpu%u_pmac_cap=%u\n",
			   cpu, pm_usage.pmp_used[cpu], cpu, pm_usage.pmp_cap[cpu],
			   cpu, pm_usage.pmac_used[cpu], cpu, pm_usage.pmac_cap[cpu]);
	seq_printf(m, "trusted_active_ranges=%u\ntrusted_active_pages=%u\ntrusted_active_guards=%u\n",
		   active, pages, guards);
	seq_printf(m, "trusted_active_deny_slots=%u\ntrusted_full_psram_dynamic=%u\ntrusted_full_xip_dynamic=%u\n",
		   denies, psram_dyn, xip_dyn);
	seq_printf(m, "trusted_peak_guards_per_hart=%u\ntrusted_overbudget_fixed_slots=%u\n",
		   peak, needed);
	seq_printf(m, "trusted_peak_other_guards=%u\ntrusted_peak_xip_slots=%u\n",
		   p4_trusted_peak_deny_guards, p4_trusted_peak_xip_slots);
	seq_printf(m, "trusted_paired_plans=%llu\ntrusted_paired_old_fails=%llu\ntrusted_paired_rescued=%llu\ntrusted_paired_saved_slots=%llu\n",
		   plans, old_fails, rescued, saved);
	seq_printf(m, "trusted_enabled_ns=%llu\ntrusted_all_harts_full_ns=%llu\n",
		   enabled, full);
	for_each_online_cpu(cpu) {
		seq_printf(m, "trusted_cpu%u_activations=%d\n", cpu,
			   atomic_read(&p4_trusted_hart_activations[cpu]));
		seq_printf(m, "trusted_cpu%u_full_ns=%llu\n", cpu, per_hart[cpu]);
		seq_printf(m, "trusted_cpu%u_nonfull_ns=%llu\n", cpu, enabled - per_hart[cpu]);
	}
	seq_printf(m, "trusted_rwx_ranges_installed=%d\ntrusted_max_range_pages=%u\n",
		   atomic_read(&p4_trusted_rwx_ranges), READ_ONCE(p4_trusted_max_range_pages));
	seq_printf(m, "trusted_activations=%d\ntrusted_ranges_installed=%d\ntrusted_pages_installed=%d\n",
		   atomic_read(&p4_trusted_activations), atomic_read(&p4_trusted_ranges),
		   atomic_read(&p4_trusted_pages));
	seq_printf(m, "trusted_fixed_retained=%d\ntrusted_fixed_guard_writes=%d\ntrusted_pmac_guards=%d\ntrusted_pmac_writes=%d\n",
		   atomic_read(&p4_trusted_fixed_retained),
		   atomic_read(&p4_trusted_fixed_guard_writes),
		   atomic_read(&p4_trusted_pmac_guards),
		   atomic_read(&p4_trusted_pmac_writes));
	for_each_online_cpu(cpu)
		seq_printf(m, "cpu%u_pmac_trusted_slots=%u\n", cpu, p4_cpus[cpu].pmac_trusted_nr);
	seq_printf(m, "trusted_foreign_pages_installed=%d\ntrusted_guards_installed=%d\ntrusted_deny_installs=%d\n",
		   atomic_read(&p4_trusted_foreign_pages), atomic_read(&p4_trusted_guard_installs),
		   atomic_read(&p4_trusted_deny_installs));
	seq_printf(m, "trusted_budget_fallbacks=%d\ntrusted_uncertified_fallbacks=%d\n",
		   atomic_read(&p4_trusted_budget_fallbacks), atomic_read(&p4_trusted_uncertified_fallbacks));
	for (cpu = 0; cpu < P4_TRUSTED_REASON_NR; cpu++)
		seq_printf(m, "trusted_uncertified_%s=%d\n",
			   p4_trusted_reason_name[cpu],
			   atomic_read(&p4_trusted_uncertified_reason[cpu]));
	seq_printf(m, "trusted_readback_fallbacks=%d\ntrusted_withdrawals=%d\n",
		   atomic_read(&p4_trusted_readback_fallbacks), atomic_read(&p4_trusted_withdrawals));
	seq_printf(m, "trusted_plan_cache_hits=%d\ntrusted_direct_patches=%d\ntrusted_run_inc_hits=%d\ntrusted_cls_inc_hits=%d\ntrusted_cls_full_scans=%d\n",
		   atomic_read(&p4_trusted_plan_cache_hits),
		   atomic_read(&p4_trusted_direct_patches),
		   atomic_read(&p4_trusted_run_inc_hits),
		   atomic_read(&p4_trusted_cls_inc_hits),
		   atomic_read(&p4_trusted_cls_full_scans));
	seq_printf(m, "trusted_zbb_accel=%d\ntrusted_bm_words=%u..%u\ncpu0_pmac_slots=%u\ncpu1_pmac_slots=%u\ncpu0_pmac_trusted_active=%d\n",
		   p4_has_zbb ? 1 : 0, p4_user_bm_first_word, p4_user_bm_end_word,
		   p4_cpus[0].pmac_trusted_nr, p4_cpus[1].pmac_trusted_nr,
		   p4_cpu0_pmac_trusted_active ? 1 : 0);
	seq_printf(m, "trusted_psram_dyn_attempts=%d\n",
		   atomic_read(&p4_trusted_psram_dyn_attempts));
	seq_printf(m, "trusted_plain_file_ro_pages=%llu\ntrusted_peak_plain_file_ro_pages=%u\n",
		   p4_trusted_plain_file_ro_pages, p4_trusted_peak_plain_file_ro_pages);
	seq_printf(m, "trusted_cow_file_pages=%llu\ntrusted_peak_cow_file_pages=%u\ntrusted_peak_cow_file_slots=%u\n",
		   p4_trusted_cow_file_pages, p4_trusted_peak_cow_file_pages, p4_trusted_peak_cow_file_slots);
	seq_printf(m, "trusted_cow_zero_pages=%llu\ntrusted_peak_cow_zero_pages=%u\ntrusted_peak_cow_zero_slots=%u\n",
		   p4_trusted_cow_zero_pages, p4_trusted_peak_cow_zero_pages, p4_trusted_peak_cow_zero_slots);
	seq_printf(m, "trusted_cow_anon_pages=%llu\ntrusted_peak_cow_anon_pages=%u\ntrusted_peak_cow_anon_slots=%u\n",
		   p4_trusted_cow_anon_pages, p4_trusted_peak_cow_anon_pages, p4_trusted_peak_cow_anon_slots);
	seq_printf(m, "trusted_cow_other_pages=%llu\ntrusted_peak_cow_other_pages=%u\ntrusted_peak_cow_other_slots=%u\n",
		   p4_trusted_cow_other_pages, p4_trusted_peak_cow_other_pages, p4_trusted_peak_cow_other_slots);
	return 0;
}

static int p4_trusted_mode_open(struct inode *inode, struct file *file)
{
	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	return single_open(file, p4_trusted_mode_show, NULL);
}

static const struct proc_ops p4_trusted_mode_ops = {
	.proc_open = p4_trusted_mode_open,
	.proc_read = seq_read,
	.proc_write = p4_trusted_mode_write,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static int __init esp32p4_mmu_proc_init(void)
{
	proc_create_single("p4mmu_stats", 0444, NULL, p4mmu_stats_show);
	proc_create_single("p4mspi_lifecycle", 0400, NULL, p4_mspi_lifecycle_show);
	proc_create("p4mmu_trusted_rwx", 0600, NULL, &p4_trusted_mode_ops);
	proc_create_single("p4mmu_trusted_plan", 0400, NULL, p4_trusted_samples_show);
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

	recovered += p4_zero_pool_drain();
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
#ifdef CONFIG_HIGHMEM
#include <asm/highmem.h>

static pte_t p4_local_entries[KM_MAX_IDX * NR_CPUS];

bool esp32p4_kmap_addr_is_linear(unsigned long addr)
{
	/* With a larger linear window, these addresses are not kmap slots. */
	return p4_has_linear_page(addr);
}

pte_t *esp32p4_kmap_pte(unsigned long addr)
{
	unsigned long i = (P4_MMU_KMAP_END - addr) / PAGE_SIZE - 1;

	VM_BUG_ON(i >= ARRAY_SIZE(p4_local_entries));
	return &p4_local_entries[i];
}
#endif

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

/*
 * ESP32-P4 M-mode has no hardware virtual translation for fixed MMIO
 * aliases: kernel flash/RAM and peripherals are identity-mapped.
 * Populating a shadow PTE here would still leave the fixmap virtual
 * address inaccessible to the CPU. Architectures using this backend
 * therefore must not select CONFIG_FIX_EARLYCON_MEM (see arch/riscv/Kconfig);
 * earlycon_map() then takes its ioremap() path, which is the identity on P4.
 */
void __set_fixmap(enum fixed_addresses idx, phys_addr_t phys, pgprot_t prot)
{
}

void __meminit create_pgd_mapping(pgd_t *pgdp, uintptr_t va, phys_addr_t pa,
				  phys_addr_t sz, pgprot_t prot)
{
}
