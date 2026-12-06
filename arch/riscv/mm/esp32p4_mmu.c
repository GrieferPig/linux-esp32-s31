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
#include <linux/seq_file.h>
#include <linux/memblock.h>
#include <linux/libfdt.h>
#include <linux/of.h>
#include <linux/of_fdt.h>
#include <linux/notifier.h>
#include <linux/oom.h>
#include <linux/vmalloc.h>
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
	P4_CPU_LAZY = 3,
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
static unsigned int p4_pmp_hw_slots __ro_after_init;
static atomic_t st_pmp_extended_grants = ATOMIC_INIT(0);

/* eFuse RD_MAC_SYS_2: wafer major at bit 23 and bits [5:4], minor [3:0]. */
#define P4_EFUSE_RD_MAC_SYS_2	0x5012d04cUL

static unsigned int __init p4_pmp_detect_slots(void)
{
	u32 reg = readl((void __iomem *)P4_EFUSE_RD_MAC_SYS_2);
	u32 major = (((reg >> 23) & 1U) << 2) | ((reg >> 4) & 3U);
	u32 rev = major * 100 + (reg & 0xf);
	unsigned int slots;

	/* ESP32-P4 Chip Revision v3.x User Guide: v3 adds 16 PMP entries. */
	if (rev == 103)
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
static DECLARE_BITMAP(p4_hw_installed_bm, P4_MMU_USER_SLOTS);
static DECLARE_BITMAP(p4_hw_installed_writable, P4_MMU_USER_SLOTS);
static u16 p4_hw_installed_phys[P4_MMU_USER_SLOTS];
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
static struct p4_pmp_perm_map p4_eff_perm_map; /* guarded by p4_hw_lock */
static enum p4_pmp_evict_policy p4_pmp_evict_policy = P4_PMP_EVICT_SIZE_LRU;
#define P4_WITHDRAW_TIMEOUT_US	50000
#define P4_ADMISSION_LEASE_US	1000

static DECLARE_BITMAP(p4_pending_unmaps, P4_MMU_USER_SLOTS);
static cpumask_t p4_pending_harts;

/* Global VA slot reservation tracker (leaf lock: never take ctx->lock or p4_hw_lock inside) */
static DEFINE_RAW_SPINLOCK(p4_va_lock);
static u16 p4_va_slot_refcnt[P4_MMU_USER_SLOTS];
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

static void p4_pmp_clear_dyn(unsigned int cpu)
{
	struct p4_cpu_state *state = &p4_cpus[cpu];
	unsigned int word;

	for (word = 0; word < p4_pmp_hw_slots / 4; word++)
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
	unsigned long available = GENMASK(p4_pmp_hw_slots - 1, 0);
	unsigned long slot, sig_slot;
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
	for_each_set_bit(slot, &available, p4_pmp_hw_slots)
		state->pmp_slots[state->pmp_nr_slots++] = slot;
	p4_pmp_table_reset(&state->pmp_table, state->pmp_nr_slots);
	pr_info("esp32p4-mmu: CPU%u: %u dynamic PMP slots\n", cpu, state->pmp_nr_slots);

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
static unsigned long p4_kernel_va_bm[BITS_TO_LONGS(P4_MMU_USER_SLOTS)] __ro_after_init;
static unsigned long p4_media_va_bm[BITS_TO_LONGS(P4_MMU_USER_SLOTS)] __ro_after_init;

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

	if (ram_end == P4_MMU_SCRATCH_START && IS_ENABLED(CONFIG_HIGHMEM)) {
		p4_va_mark_boot_range(p4_kernel_va_bm, P4_MMU_SCRATCH_START, PAGE_SIZE);
		p4_va_mark_boot_range(p4_kernel_va_bm, P4_MMU_PKMAP_START,
				      P4_MMU_KMAP_END - P4_MMU_PKMAP_START);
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
		    *limit > size && p4_media_ram_end > P4_MMU_SCRATCH_START) {
			p4_boot_highmem_start = P4_MMU_SCRATCH_START;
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
		(p4_media_linear_end != P4_MMU_SCRATCH_START || base >= P4_MMU_KMAP_END) &&
		base < p4_media_ram_end && size <= p4_media_ram_end - base &&
		p4_media_va_reserved(base, size);
}
EXPORT_SYMBOL_GPL(esp32p4_mmu_media_is_high);

static atomic_t p4_media_live_pages = ATOMIC_INIT(0);

/*
 * VDMA needs a continuous PSRAM bus address. CPU access uses a separate
 * kernel VA; the physical address need not have a spare identity slot.
 * Drop the unused buddy tail before mapping, and never keep a low-memory
 * allocation as a fallback. The caller owns DMA/cache and VMA lifetimes.
 */
int esp32p4_media_buffer_vmap(struct esp32p4_media_buffer *buf)
{
	struct page **pages;
	unsigned int i, nr;

	if (!buf->first || buf->vaddr)
		return -EINVAL;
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
		vunmap(buf->vaddr);
		vm_unmap_aliases();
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
	if (!IS_ENABLED(CONFIG_HIGHMEM))
		return -EOPNOTSUPP;

	nr = DIV_ROUND_UP(size, PAGE_SIZE);
	order = get_order(size);
	/* P4's GFP_HIGHUSER deliberately excludes highmem by default. */
	first = alloc_pages(GFP_USER | __GFP_HIGHMEM | __GFP_NOWARN, order);
	if (!first)
		return -ENOMEM;
	if (!PageHighMem(first)) {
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

int esp32p4_mmu_map_media(phys_addr_t base, size_t size)
{
	unsigned long flags;
	u32 slot, first, end;
	int ret = 0;

	if (!esp32p4_mmu_media_is_high(base, size))
		return -EINVAL;

	first = (base - P4_MMU_PSRAM_BASE) >> PAGE_SHIFT;
	end = first + (size >> PAGE_SHIFT);
	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	for (slot = first; slot < end; slot++) {
		writel(slot, P4_MMU_ITEM_INDEX);
		if (readl(P4_MMU_ITEM_CONTENT) & P4_MMU_VALID_BIT) {
			ret = -EBUSY;
			goto out;
		}
	}
	for (slot = first; slot < end; slot++)
		p4_hw_mmu_write_slot(slot, slot);

	ret = esp32p4_vm_cache_invalidate(base, size);
	if (ret)
		for (slot = first; slot < end; slot++)
			p4_hw_mmu_clear_slot(slot);
out:
	raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(esp32p4_mmu_map_media);

void esp32p4_mmu_unmap_media(phys_addr_t base, size_t size)
{
	unsigned long flags;
	u32 slot, first, end;

	if (WARN_ON_ONCE(!esp32p4_mmu_media_is_high(base, size)))
		return;

	/* The pixels are disposable. Do not write stale CPU lines over DMA. */
	first = (base - P4_MMU_PSRAM_BASE) >> PAGE_SHIFT;
	end = first + (size >> PAGE_SHIFT);
	raw_spin_lock_irqsave(&p4_hw_lock, flags);
	WARN_ON_ONCE(esp32p4_vm_cache_invalidate(base, size));
	for (slot = first; slot < end; slot++)
		p4_hw_mmu_clear_slot(slot);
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

static void p4_revoke_local_locked(unsigned int cpu);
static bool p4_cpu_grants_slot_locked(unsigned int cpu, unsigned int slot);

static int p4_hw_user_unmap_locked(u32 slot)
{
	u32 va = P4_MMU_USER_START + (slot << PAGE_SHIFT);
	unsigned int cpu = smp_processor_id();
	u16 phys_page;
	int ret;

	if (!test_bit(slot, p4_hw_installed_bm))
		return 0;
	if (p4_cpu_has_grants_locked(cpu) &&
	    p4_cpu_grants_slot_locked(cpu, slot)) {
		p4_revoke_local_locked(cpu);
		asm volatile("fence.i" ::: "memory");
	}
	ret = p4_cache_wb_inval_va(va, PAGE_SIZE);
	if (ret)
		return ret;
	p4_hw_mmu_clear_slot(P4_MMU_USER_SLOT_BASE + slot);
	phys_page = p4_hw_installed_phys[slot];
	__clear_bit(slot, p4_hw_installed_bm);
	__clear_bit(slot, p4_hw_installed_writable);
	if (phys_page < P4_MMU_LINEAR_SLOTS && p4_phys_alias_cnt[phys_page]) {
		p4_phys_alias_cnt[phys_page]--;
		if (!p4_phys_alias_cnt[phys_page])
			clear_bit(phys_page, p4_phys_linear_clean_bm);
	}
	put_page(p4_resident_page(phys_page));
	return 0;
}

static int p4_hw_user_map_locked(u32 slot, u16 phys_page, bool writable)
{
	u32 hw_slot = P4_MMU_USER_SLOT_BASE + slot;
	u32 va = P4_MMU_USER_START + (slot << PAGE_SHIFT);
	u32 linear = P4_MMU_PSRAM_BASE + ((u32)phys_page << PAGE_SHIFT);
	struct page *page = p4_resident_page(phys_page);
	bool already_mapped;
	bool had_ro_alias = false;
	unsigned int s;
	int ret;

	if (WARN_ON_ONCE(slot >= P4_MMU_USER_SLOTS || test_bit(slot, p4_kernel_va_bm)))
		return -EFAULT;
	already_mapped = p4_slot_matches_locked(slot, phys_page);
	if (already_mapped && (!writable || test_bit(slot, p4_hw_installed_writable)))
		return 0;

	/* Keep the backing frame alive through an IRQ-off deferred unmap. */
	if (!already_mapped && !get_page_unless_zero(&page_folio(page)->page))
		return -EAGAIN;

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
		ret = esp32p4_vm_cache_invalidate(va, PAGE_SIZE);
		if (ret) {
			atomic_inc(&st_cache_errors);
			goto put;
		}
		atomic_inc(&st_cache_ok);
		__set_bit(slot, p4_hw_installed_writable);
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
	ret = esp32p4_vm_cache_invalidate(va, PAGE_SIZE);
	if (ret) {
		atomic_inc(&st_cache_errors);
		p4_hw_mmu_clear_slot(hw_slot);
		goto put;
	}
	atomic_inc(&st_cache_ok);
	p4_hw_installed_phys[slot] = phys_page;
	__set_bit(slot, p4_hw_installed_bm);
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
	if (!already_mapped)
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
	return p4_pmp_addr_perms_locked(t, P4_MMU_USER_START, uslot);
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
		u8 perms = p4_pmp_perm_map_get(&ctx->perm_map, s);

		if (!perms || !p4_slot_matches_perms_locked(s, ctx->slot_phys[s], perms))
			p4_pmp_perm_map_set(&p4_eff_perm_map, s, false, 0);
		s++;
	}
	return &p4_eff_perm_map;
}

/*
 * Program per-hart dynamic PMP slots from ctx using shared maximal-NAPOT
 * coalescing, prioritizing hint_slot/xip_hint_slot/PC/SP before sweeping apertures.
 */
static void p4_pmp_load_ctx_locked(unsigned int cpu, struct esp32p4_mmu_ctx *ctx,
				   u32 hint_slot, u32 xip_hint_slot,
				   unsigned long keep_pc, unsigned long keep_sp)
{
	struct p4_cpu_state *state = &p4_cpus[cpu];
	const struct p4_pmp_perm_map *eff_map;
	struct p4_pmp_range range;
	u32 seeds[3], xseeds[2];
	int nr_seeds = 0, nr_xseeds = 0, i;
	u32 s = 0, xs = 0, bm;

	p4_pmp_clear_dyn(cpu);
	if (!ctx)
		return;

	eff_map = p4_pmp_effective_map_locked(ctx);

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
		    p4_pmp_select_range(&ctx->xip_perm_map,
					P4_MMU_FLASH_XIP_START,
					P4_MMU_FLASH_XIP_SLOTS, PAGE_SHIFT,
					xseeds[i], &range))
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
		if (!p4_pmp_select_range(&ctx->xip_perm_map,
					 P4_MMU_FLASH_XIP_START,
					 P4_MMU_FLASH_XIP_SLOTS, PAGE_SHIFT,
					 xs, &range)) {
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

	if (!p4_pmp_select_range(&ctx->xip_perm_map, P4_MMU_FLASH_XIP_START,
				 P4_MMU_FLASH_XIP_SLOTS, PAGE_SHIFT,
				 xslot, &range))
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

static bool p4_ctx_hw_matches_locked(const struct esp32p4_mmu_ctx *ctx)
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

static int p4_admit_mm_txn(struct mm_struct *mm, u32 slot, u32 xip_slot,
			   u8 need_perm, unsigned long pc, unsigned long sp)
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
	if (slot < P4_MMU_USER_SLOTS) {
		if (!(p4_pmp_perm_map_get(&ctx->perm_map, slot) & need_perm)) {
			ret = -EAGAIN;
			goto out;
		}
	} else if (xip_slot >= P4_MMU_FLASH_XIP_SLOTS ||
		   !(p4_pmp_perm_map_get(&ctx->xip_perm_map, xip_slot) & need_perm)) {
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
		p4_request_quiesce_locked(peer);
		goto wait;
	}

	new_admission = p4_cpus[cpu].admitted_mm != mm;
	if (p4_ctx_hw_matches_locked(ctx)) {
		atomic_inc(&st_fastpath_unchanged_map);
	} else {
		atomic_inc(&st_mapping_txns);
		p4_pmp_clear_dyn(cpu);
		if (slot < P4_MMU_USER_SLOTS) {
			ret = p4_hw_user_map_locked(slot, ctx->slot_phys[slot],
						    !!(p4_pmp_perm_map_get(&ctx->perm_map, slot) & P4_PMP_W));
			if (ret)
				goto revoke;
		}

		/* Never move or displace a conflicting alias just to prefill a non-faulting VA. */
		for_each_set_bit(s, (const unsigned long *)ctx->perm_map.present,
				 P4_MMU_USER_SLOTS) {
			u16 phys = ctx->slot_phys[s];
			u8 sp = p4_pmp_perm_map_get(&ctx->perm_map, s);
			bool w = !!(sp & P4_PMP_W);

			if (p4_slot_matches_perms_locked(s, phys, sp))
				continue;
			if (!p4_slot_matches_locked(s, phys) && test_bit(s, p4_hw_installed_bm))
				continue;
			if (!w && p4_write_claim_blocks_slot_locked(phys, s))
				continue;
			if (w ? (p4_find_any_alias_locked(phys, s) != P4_MMU_USER_SLOTS) :
				(p4_find_writable_alias_locked(phys, s) != P4_MMU_USER_SLOTS))
				continue;
			ret = p4_hw_user_map_locked(s, phys, w);
			if (ret)
				goto revoke;
		}
		asm volatile("fence.i" ::: "memory");
	}
	p4_pmp_load_ctx_locked(cpu, ctx, slot, xip_slot, pc, sp);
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

/* ---- Global VA Slot Reservation & Disjoint Allocator ---- */

static void p4_va_reserve_slots_locked(struct esp32p4_mmu_ctx *ctx,
				       unsigned int start, unsigned int nr)
{
	unsigned int s, end = min_t(unsigned int, start + nr, P4_MMU_USER_SLOTS);

	lockdep_assert_held(&p4_va_lock);
	for (s = start; s < end; s++) {
		if (test_bit(s, p4_kernel_va_bm))
			continue;
		if (!__test_and_set_bit(s, ctx->va_resv_bm))
			p4_va_slot_refcnt[s]++;
	}
}

static void p4_va_release_slots_locked(struct esp32p4_mmu_ctx *ctx,
				       unsigned int start, unsigned int nr)
{
	unsigned int s, end = min_t(unsigned int, start + nr, P4_MMU_USER_SLOTS);

	lockdep_assert_held(&p4_va_lock);
	for (s = start; s < end; s++) {
		if (__test_and_clear_bit(s, ctx->va_resv_bm)) {
			WARN_ON_ONCE(p4_va_slot_refcnt[s] == 0);
			if (p4_va_slot_refcnt[s] > 0)
				p4_va_slot_refcnt[s]--;
		}
	}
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
	DECLARE_BITMAP(want, P4_MMU_USER_SLOTS);
	DECLARE_BITMAP(pte_bm, P4_MMU_USER_SLOTS);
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
	for (s = 0; s < P4_MMU_USER_SLOTS; s++) {
		bool had = test_bit(s, ctx->va_resv_bm);
		bool need = test_bit(s, want);

		if (had && !need) {
			__clear_bit(s, ctx->va_resv_bm);
			if (p4_va_slot_refcnt[s] > 0)
				p4_va_slot_refcnt[s]--;
		} else if (!had && need) {
			__set_bit(s, ctx->va_resv_bm);
			p4_va_slot_refcnt[s]++;
		}
	}
	raw_spin_unlock_irqrestore(&p4_va_lock, flags);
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
	for (c = 0; c < nr_cpu_ids; c++) {
		if (p4_cpus[c].admitted_ctx == ctx) {
			if (c == smp_processor_id() && p4_cpu_has_grants_locked(c))
				p4_pmp_clear_dyn(c);
			else if (p4_cpu_has_grants_locked(c))
				p4_request_quiesce_locked(c);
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
	      READ_ONCE(p4_cpus[cpu].admitted_map_gen) == READ_ONCE(ctx->map_gen) &&
	      READ_ONCE(p4_cpus[cpu].admitted_perm_gen) == READ_ONCE(ctx->perm_gen))))
		return;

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

	if ((addr < P4_MMU_VMALLOC_START || addr >= P4_MMU_VMALLOC_END) &&
	    !(IS_ENABLED(CONFIG_HIGHMEM) &&
	      p4_media_linear_end == P4_MMU_SCRATCH_START &&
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
	ret = p4_sync_linear_page(P4_MMU_PSRAM_BASE +
				  ((u32)phys_page << PAGE_SHIFT));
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

			if (old_perms != perms)
				WRITE_ONCE(ctx->perm_gen, ctx->perm_gen + 1U);
			p4_pmp_perm_map_set(&ctx->xip_perm_map, xslot, true, perms);
		} else if (p4_pmp_perm_map_test(&ctx->xip_perm_map, xslot)) {
			p4_pmp_perm_map_set(&ctx->xip_perm_map, xslot, false, 0);
			WRITE_ONCE(ctx->perm_gen, ctx->perm_gen + 1U);
		}
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		return;
	}

	if (!p4_user_range_usable(addr, 1))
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
		if (!old_pres && READ_ONCE(ctx->layout_ready)) {
			raw_spin_lock(&p4_va_lock);
			if (ctx->layout_ready)
				p4_va_reserve_slots_locked(ctx, uslot, 1);
			raw_spin_unlock(&p4_va_lock);
		}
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
		if (peer != cpu && p4_cpu_has_grants_locked(peer) &&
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
			DECLARE_BITMAP(present_bm, P4_MMU_USER_SLOTS);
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
	if (end > P4_MMU_VMALLOC_END)
		end = P4_MMU_VMALLOC_END;
	for (a = start & PAGE_MASK; a < end; a += PAGE_SIZE)
		p4_cache_wb_inval_va((u32)a, PAGE_SIZE);
	asm volatile("fence.i" ::: "memory");
}

/* ---- Native Linux Page Fault & PMP Refill Handler ---- */

bool esp32p4_mmu_handle_fault(struct pt_regs *regs)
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
		handle_page_fault(regs);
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
				return false;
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
	handle_page_fault(regs);
	regs->cause = orig_cause;
	regs->badaddr = orig_badaddr;

	/*
	 * Re-check ctx under ctx->lock (populated by Linux under PTL); do not
	 * synthesize ctx updates from an unlocked PTE walk.
	 */
	raw_spin_lock_irqsave(&ctx->lock, flags);
	need_mm_fault = (p4_pmp_perm_map_get(&ctx->perm_map, admit_slot) & need_perm) != 0;
	raw_spin_unlock_irqrestore(&ctx->lock, flags);

	if (need_mm_fault)
		p4_admit_mm_txn(mm, admit_slot, P4_MMU_FLASH_XIP_SLOTS,
				need_perm, regs->epc, regs->sp);
	/* handle_page_fault() already delivered SIGSEGV/SIGBUS on error */
	return true;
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
		if (keep != P4_MMU_USER_SLOTS)
			return (void *)addr;
		keep = p4_find_writable_alias_locked(phys_page, P4_MMU_USER_SLOTS);
		if (keep == P4_MMU_USER_SLOTS)
			return linear;
		return (void *)(P4_MMU_USER_START + (keep << PAGE_SHIFT) +
				offset_in_page(addr));
	}

	if (ktime_to_ns(p4_write_claim_until) &&
	    p4_write_claim_phys == phys_page)
		p4_write_claim_until = 0;

	if (keep != P4_MMU_USER_SLOTS && test_bit(keep, p4_hw_installed_writable))
		return (void *)addr;

	/*
	 * Never leave another VA slot silently promoted to writable while a peer
	 * hart may still hold an RO PMP grant on it: keep only `slot` itself if
	 * resident, otherwise flush/unmap aliases (already quiesced) and write linear.
	 */
	if (p4_phys_has_other_alias_locked(phys_page, keep)) {
		for (;;) {
			unsigned int extra = p4_find_any_alias_locked(phys_page, keep);

			if (extra == P4_MMU_USER_SLOTS)
				break;
			if (p4_hw_user_unmap_locked(extra))
				break;
		}
	}
	if (keep == P4_MMU_USER_SLOTS) {
		if (phys_page < P4_MMU_LINEAR_SLOTS)
			clear_bit(phys_page, p4_phys_linear_clean_bm);
		return linear;
	}
	__set_bit(keep, p4_hw_installed_writable);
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

static int p4_uaccess_prepare_write_phys_locked(u16 phys_page, unsigned long addr)
{
	unsigned int slot = (addr - P4_MMU_USER_START) >> PAGE_SHIFT;
	unsigned int keep, s, peer;
	int first_peer = -1;

	lockdep_assert_held(&p4_hw_lock);
	if (slot < P4_MMU_USER_SLOTS &&
	    p4_slot_matches_perms_locked(slot, phys_page, P4_PMP_W))
		return -1;
	keep = (slot < P4_MMU_USER_SLOTS && p4_slot_matches_locked(slot, phys_page)) ?
		slot : P4_MMU_USER_SLOTS;
	if (keep == P4_MMU_USER_SLOTS ?
	    !p4_phys_has_other_alias_locked(phys_page, P4_MMU_USER_SLOTS) :
	    !p4_phys_has_other_alias_locked(phys_page, keep))
		return -1;

	for_each_set_bit(s, p4_hw_installed_bm, P4_MMU_USER_SLOTS) {
		bool peer_active = false;

		if (s == keep || p4_hw_installed_phys[s] != phys_page)
			continue;
		for_each_online_cpu(peer) {
			if (!p4_cpu_has_grants_locked(peer) ||
			    !p4_cpu_grants_slot_locked(peer, s))
				continue;
			if (peer == smp_processor_id()) {
				p4_revoke_local_locked(peer);
				asm volatile("fence.i" ::: "memory");
				continue;
			}
			p4_request_quiesce_locked(peer);
			if (first_peer < 0)
				first_peer = (int)peer;
			peer_active = true;
		}
		if (peer_active)
			__set_bit(s, p4_pending_unmaps);
		else
			p4_hw_user_unmap_locked(s);
	}
	if (first_peer >= 0) {
		p4_write_claim_phys = phys_page;
		p4_write_claim_slot = keep;
		p4_write_claim_until = ktime_add_us(ktime_get(), 500);
	}
	return first_peer;
}

static int p4_uaccess_prepare_write_locked(struct page *page, unsigned long addr)
{
	u16 phys_page;

	lockdep_assert_held(&p4_hw_lock);
	if (!p4_pfn_to_psram_page(page_to_pfn(page), &phys_page))
		return -1;
	return p4_uaccess_prepare_write_phys_locked(phys_page, addr);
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

/* One kernel-only fallback slot, used only while holding p4_hw_lock. */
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
	if (*ptr)
		return 0;
	if (!IS_ENABLED(CONFIG_HIGHMEM) || p4_media_linear_end != va)
		return -EFAULT;
	p4_hw_mmu_write_slot(slot, phys_page);
	ret = esp32p4_vm_cache_invalidate(va, PAGE_SIZE);
	if (ret) {
		p4_hw_mmu_clear_slot(slot);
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

static int p4_copy_psram_locked(void *kbuf, u16 phys_page, unsigned long addr,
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

static unsigned long p4_uaccess_common(void *kbuf, unsigned long uaddr,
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
					if (write)
						peer_wait = p4_uaccess_prepare_write_phys_locked(phys_page, uaddr);
					if (peer_wait >= 0) {
						raw_spin_unlock(&p4_hw_lock);
						raw_spin_unlock_irqrestore(&ctx->lock, flags);
						if (!can_sleep) {
							atomic_inc(&st_uaccess_faults);
							return rem;
						}
						p4_wait_for_quiesce((unsigned int)peer_wait);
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
			if (write)
				peer_wait = p4_uaccess_prepare_write_locked(pg, uaddr);
			if (peer_wait < 0)
				break;
			raw_spin_unlock_irqrestore(&p4_hw_lock, flags);
			if (!can_sleep) {
				put_page(pg);
				atomic_inc(&st_uaccess_faults);
				return rem;
			}
			p4_wait_for_quiesce((unsigned int)peer_wait);
		}
		if (ctx && p4_pfn_to_psram_page(page_to_pfn(pg), &phys_page)) {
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
			if (write && p4_uaccess_prepare_write_phys_locked(phys_page, uaddr) >= 0) {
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
	int ret;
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
	if (p4_uaccess_prepare_write_phys_locked(phys_page, addr) >= 0) {
		raw_spin_unlock(&p4_hw_lock);
		raw_spin_unlock_irqrestore(&ctx->lock, flags);
		return -EAGAIN;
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
	DECLARE_BITMAP(mm_used_bm, P4_MMU_USER_SLOTS);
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
						 unsigned long pgoff,
						 unsigned long flags,
						 vm_flags_t vm_flags,
						 bool topdown)
{
	struct mm_struct *mm = current->mm;
	struct esp32p4_mmu_ctx *ctx = mm ? READ_ONCE(mm->context.p4_mmu) : NULL;
	DECLARE_BITMAP(mm_used_bm, P4_MMU_USER_SLOTS);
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
	return p4_get_unmapped_area_common(filp, addr, len, pgoff, flags,
					   vm_flags, false);
}

unsigned long arch_get_unmapped_area_topdown(struct file *filp,
					     unsigned long addr,
					     unsigned long len,
					     unsigned long pgoff,
					     unsigned long flags,
					     vm_flags_t vm_flags)
{
	return p4_get_unmapped_area_common(filp, addr, len, pgoff, flags,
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

void __init esp32p4_mmu_init_boot(void)
{
	phys_addr_t ram_start = memblock_start_of_DRAM();
	phys_addr_t ram_end = PFN_PHYS(max_low_pfn);
	u32 pwr, s, linear_slots;

	static_assert(PAGE_SHIFT == P4_MMU_SLOT_SHIFT);
	static_assert(sizeof(unsigned long) == sizeof(u32));
	static_assert(P4_MMU_USER_SLOTS <= P4_PMP_MAX_SLOTS_CAP);
	static_assert(P4_MMU_USER_SLOTS <= U16_MAX);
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
	p4_media_linear_end = ram_end;
	p4_va_setup_kernel_holes(ram_end);
#ifdef CONFIG_HIGHMEM
	pkmap_page_table = p4_pkmap_entries;
#endif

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
	bitmap_zero(p4_hw_installed_writable, P4_MMU_USER_SLOTS);
	memset(p4_phys_alias_cnt, 0, sizeof(p4_phys_alias_cnt));
	bitmap_zero(p4_phys_linear_clean_bm, P4_MMU_LINEAR_SLOTS);
	p4_pmp_hw_slots = p4_pmp_detect_slots();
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
	unsigned int s, slots_in_use = 0;
	unsigned long slots_refsum = 0;
	u64 refill_pages, load_grants, load_pages, consolidations, freed_slots;
	u64 evictions, evicted_pages, refill_cycles_total;
	u32 refill_cycles_max, hist[P4_PMP_MAX_ORDER + 1];
	enum p4_pmp_evict_policy pol;
	int o;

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
	seq_printf(m, "va_disjoint_allocs=%d\n", atomic_read(&st_va_disjoint_allocs));
	seq_printf(m, "va_overlap_fallbacks=%d\n", atomic_read(&st_va_overlap_fallbacks));
	seq_printf(m, "va_slots_in_use=%u\n", slots_in_use);
	seq_printf(m, "va_slots_refsum=%lu\n", slots_refsum);
	seq_printf(m, "ro_alias_shares=%d\n", atomic_read(&st_ro_alias_shares));
	seq_printf(m, "linear_clean_skips=%d\n", atomic_read(&st_linear_clean_skips));
	seq_printf(m, "fast_ecalls=%d\n", atomic_read(&st_fast_ecalls));
	seq_printf(m, "write_claim_yields=%d\n", atomic_read(&st_write_claim_yields));
	seq_printf(m, "dcache_alias_flushes=%d\n", atomic_read(&st_dcache_alias_flushes));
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

void __set_fixmap(enum fixed_addresses idx, phys_addr_t phys, pgprot_t prot)
{
}

void __meminit create_pgd_mapping(pgd_t *pgdp, uintptr_t va, phys_addr_t pa,
				  phys_addr_t sz, pgprot_t prot)
{
}
