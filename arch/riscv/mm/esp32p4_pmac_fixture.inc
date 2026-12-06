/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Isolated, opt-in ESP32-P4 v1.3 HIL fixture. Neither the test slot nor
 * these snippets are exposed to ordinary userspace. Do not ship in
 * production: the matching test SPL must reserve PMAC slot 2 before lock.
 */
#include <linux/io.h>
#include <linux/workqueue.h>
#include <linux/vmalloc.h>

#define P4_FIX_PMAC_CFG	0xbc2
#define P4_FIX_PMAC_ADDR	0xbd2
#define P4_FIX_CLIC_BASE	0x350
#define P4_FIX_CLIC_THRESHOLD 8U
#define P4_FIX_MAX_THRESHOLD 0xff000000U
#define P4_FIX_PMAC_A	GENMASK(31, 30)
#define P4_FIX_PMAC_LOCK BIT(29)
#define P4_FIX_PMAC_NAPOT (3U << 30)
#define P4_FIX_PMAC_TYPE BIT(0)
#define P4_FIX_PMAC_R BIT(4)
#define P4_FIX_RET	0x2eU
#define P4_FIX_VALUE	0x13572468U
#define P4_FIX_U_ECALL	8U
#define P4_FIX_I_ACCESS 1U
#define P4_FIX_L_ACCESS 5U
#define P4_FIX_S_ACCESS 7U

struct p4_fixture_result { u32 cause, address, pc, value; };
struct p4_fixture_plan { u32 offset, size; u8 perms; };

extern void p4_pmac_fixture_enter(unsigned long pc, unsigned long address,
						  u32 value, struct p4_fixture_result *result);
extern const u8 p4_pmac_fixture_exec[], p4_pmac_fixture_exec_end[];
extern const u8 p4_pmac_fixture_read[], p4_pmac_fixture_read_end[];
extern const u8 p4_pmac_fixture_write[], p4_pmac_fixture_write_end[];

static bool p4_pmac_fixture_requested __initdata;
static int __init p4_pmac_fixture_setup(char *arg)
{
	p4_pmac_fixture_requested = true;
	return 0;
}
early_param("esp32p4.pmac_fixture", p4_pmac_fixture_setup);

static u8 p4_fixture_get_pmp_cfg(unsigned int slot)
{
	return (p4_read_pmpcfg(slot / 4) >> ((slot % 4) * 8)) & 0xff;
}

static int p4_fixture_install(const struct p4_fixture_plan *plan, unsigned int n,
				    const unsigned int *slots, unsigned long base)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		u32 a = p4_pmp_napot_addr(base + plan[i].offset, plan[i].size);
		u8 cfg = P4_PMP_A_NAPOT | plan[i].perms;

		if (!is_power_of_2(plan[i].size) ||
		    !IS_ALIGNED(base + plan[i].offset, plan[i].size) ||
		    plan[i].offset + plan[i].size > PAGE_SIZE)
			return -EINVAL;
		p4_pmp_set(slots[i], a, cfg);
		if (p4_fixture_get_pmp_cfg(slots[i]) != cfg ||
		    p4_read_pmpaddr(slots[i]) != a)
			return -EIO;
	}
	asm volatile("fence iorw, iorw; fence.i" ::: "memory");
	return 0;
}

static void p4_fixture_clear(const unsigned int *slots)
{
	unsigned int i;

	for (i = 0; i < 3; i++)
		p4_pmp_clear_slot(slots[i]);
	asm volatile("fence iorw, iorw; fence.i" ::: "memory");
}

static int p4_fixture_probe(unsigned long pc, unsigned long address,
				  u32 cause, u32 val)
{
	struct p4_fixture_result result = {};
	u32 actual;

	p4_pmac_fixture_enter(pc, address, ~P4_FIX_VALUE, &result);
	actual = result.cause & 0xfffU;
	if (!(result.cause & BIT(31)) && actual == cause &&
	    ((cause == P4_FIX_U_ECALL && result.value == val) ||
	     (cause == P4_FIX_I_ACCESS && result.pc == pc) ||
	     ((cause == P4_FIX_L_ACCESS || cause == P4_FIX_S_ACCESS) &&
	      result.address == address)))
		return 0;

	pr_err("esp32p4-pmac-fixture: probe mismatch cpu=%u want=%u got=%#x trap_pc=%#x trap_address=%#x value=%#x\n",
	       smp_processor_id(), cause, result.cause, result.pc,
	       result.address, result.value);
	return -EIO;
}

static int p4_fixture_rx_r(unsigned long base)
{
	unsigned long data = base + 0x1200;

	return p4_fixture_probe(base, 0, P4_FIX_U_ECALL, P4_FIX_RET) ?:
		p4_fixture_probe(base + 0x100, data, P4_FIX_U_ECALL, P4_FIX_VALUE) ?:
		p4_fixture_probe(base + 0x1000, 0, P4_FIX_I_ACCESS, 0) ?:
		p4_fixture_probe(base + 0x180, data, P4_FIX_S_ACCESS, 0);
}

static int p4_fixture_gap(unsigned long base)
{
	unsigned long hole = base + 0x2200;

	return p4_fixture_probe(base, 0, P4_FIX_U_ECALL, P4_FIX_RET) ?:
		p4_fixture_probe(base + 0x4000, 0, P4_FIX_U_ECALL, P4_FIX_RET) ?:
		p4_fixture_probe(base + 0x8000, 0, P4_FIX_U_ECALL, P4_FIX_RET) ?:
		p4_fixture_probe(base + 0x100, hole, P4_FIX_L_ACCESS, 0) ?:
		p4_fixture_probe(base + 0x2000, 0, P4_FIX_I_ACCESS, 0) ?:
		p4_fixture_probe(base + 0x180, hole, P4_FIX_S_ACCESS, 0);
}

static int p4_fixture_limit(unsigned long base, unsigned int size, u32 perms)
{
	u32 a = p4_pmp_napot_addr(base, size);
	u32 cfg = P4_FIX_PMAC_NAPOT | P4_FIX_PMAC_TYPE | perms;

	csr_write(P4_FIX_PMAC_ADDR, a);
	csr_write(P4_FIX_PMAC_CFG, cfg);
	asm volatile("fence iorw,iorw; fence.i" ::: "memory");
	return csr_read(P4_FIX_PMAC_CFG) == cfg && csr_read(P4_FIX_PMAC_ADDR) == a ? 0 : -EIO;
}

static void p4_fixture_restore_pmac(u32 cfg, u32 address)
{
	csr_write(P4_FIX_PMAC_CFG, cfg);
	csr_write(P4_FIX_PMAC_ADDR, address);
	asm volatile("fence iorw,iorw; fence.i" ::: "memory");
}

static long p4_fixture_hart(void *arg)
{
	static const struct p4_fixture_plan rx_baseline[] = {
		{ 0,  0x1000, P4_PMP_R | P4_PMP_X },
		{ 0x1000, 0x1000, P4_PMP_R },
	};
	static const struct p4_fixture_plan rx_combined[] = {
		{ 0, 0x2000, P4_PMP_R | P4_PMP_X },
	};
	static const struct p4_fixture_plan gap_baseline[] = {
		{ 0, 0x2000, P4_PMP_R | P4_PMP_X },
		{ 0x4000, 0x4000, P4_PMP_R | P4_PMP_X },
		{ 0x8000, 0x8000, P4_PMP_R | P4_PMP_X },
	};
	static const struct p4_fixture_plan gap_combined[] = {
		{ 0, 0x10000, P4_PMP_R | P4_PMP_X },
	};
	unsigned long base = (unsigned long)arg, flags, clic;
	unsigned int cpu, i, slots[3];
	u32 old_cfg, old_address, old_thresh, old_slots[3];
	void __iomem *threshold;
	long rc = -EIO;
	const char *phase = "preflight";
	bool programming = false, threshold_changed = false;
	struct p4_cpu_state *state;

	local_irq_save(flags);
	cpu = smp_processor_id();
	state = &p4_cpus[cpu];
	old_cfg = csr_read(P4_FIX_PMAC_CFG);
	old_address = csr_read(P4_FIX_PMAC_ADDR);
	clic = csr_read(P4_FIX_CLIC_BASE);
	if ((old_cfg & (P4_FIX_PMAC_A | P4_FIX_PMAC_LOCK)) ||
	    state->pmp_nr_slots < ARRAY_SIZE(slots) || state->pmp_table.used ||
	    clic != 0x20800000UL)
		goto out_flags;

	for (i = 0; i < ARRAY_SIZE(slots); i++) {
		slots[i] = state->pmp_slots[i];
		if (p4_fixture_get_pmp_cfg(slots[i]))
			goto out_flags;
		old_slots[i] = p4_read_pmpaddr(slots[i]);
	}

	/* ESP32-P4 v1.3 TRM §1.9.2.7: machine CLIC threshold bits 31..24. */
	threshold = (void __iomem *)(clic + P4_FIX_CLIC_THRESHOLD);
	old_thresh = readl(threshold);
	writel((old_thresh & ~P4_FIX_MAX_THRESHOLD) | P4_FIX_MAX_THRESHOLD, threshold);
	threshold_changed = true;
	if ((readl(threshold) & P4_FIX_MAX_THRESHOLD) != P4_FIX_MAX_THRESHOLD)
		goto out;

	programming = true;
	phase = "rx-r-baseline";
	if (p4_fixture_install(rx_baseline, ARRAY_SIZE(rx_baseline), slots, base) ||
	    p4_fixture_rx_r(base))
		goto out;
	p4_fixture_clear(slots);
	phase = "rx-r-combined";
	if (p4_fixture_limit(base + 0x1000, 0x1000, P4_FIX_PMAC_R) ||
	    p4_fixture_install(rx_combined, ARRAY_SIZE(rx_combined), slots, base) ||
	    p4_fixture_rx_r(base))
		goto out;
	p4_fixture_clear(slots);
	p4_fixture_restore_pmac(old_cfg, old_address);

	phase = "gap-baseline";
	if (p4_fixture_install(gap_baseline, ARRAY_SIZE(gap_baseline), slots, base) ||
	    p4_fixture_gap(base))
		goto out;
	p4_fixture_clear(slots);
	phase = "gap-combined";
	if (p4_fixture_limit(base + 0x2000, 0x2000, 0) ||
	    p4_fixture_install(gap_combined, ARRAY_SIZE(gap_combined), slots, base) ||
	    p4_fixture_gap(base))
		goto out;
	rc = 0;
out:
	if (programming) {
		p4_fixture_clear(slots);
		for (i = 0; i < ARRAY_SIZE(slots); i++)
			p4_write_pmpaddr(slots[i], old_slots[i]);
		p4_fixture_restore_pmac(old_cfg, old_address);
		if (csr_read(P4_FIX_PMAC_CFG) != old_cfg ||
		    csr_read(P4_FIX_PMAC_ADDR) != old_address)
			panic("p4-pmac fixture could not restore unlocked PMAC");
		for (i = 0; i < ARRAY_SIZE(slots); i++) {
			if (p4_fixture_get_pmp_cfg(slots[i]) ||
			    p4_read_pmpaddr(slots[i]) != old_slots[i])
				panic("p4-pmac fixture could not restore PMP slot");
		}
	}
	if (threshold_changed)
		writel(old_thresh, threshold);
out_flags:
	local_irq_restore(flags);
	if (rc)
		pr_err("esp32p4-pmac-fixture: CPU%u FAIL addr=%#lx phase=%s pmac=%#x clic=%#lx\n",
		       cpu, base, phase, old_cfg, clic);
	else
		pr_info("esp32p4-pmac-fixture: CPU%u PASS addr=%#lx actual RX/R 2->1 PMP, fixed hole 3->1 PMP; restored\n",
			cpu, base);
	return rc;
}

static int __init p4_fixture_start(void)
{
	struct page *backing;
	void *alias;
	unsigned long base;
	unsigned int i, online = 0, alias_harts = 0;
	int fails = 0;
	static const unsigned int exec_offsets[] = { 0, 0x1000, 0x2000, 0x4000, 0x8000 };

	if (!p4_pmac_fixture_requested)
		return 0;
	if (p4_pmp_hw_slots != 16 || num_online_cpus() != 2 || PAGE_SIZE != 0x10000)
		return -ENODEV;

	base = __get_free_page(GFP_KERNEL | __GFP_ZERO);
	if (!base)
		return -ENOMEM;
	/* Allocation exclusive, within the Normal cached direct map. */
	if (!IS_ALIGNED(base, PAGE_SIZE) || base < P4_MMU_PSRAM_BASE ||
	    base + PAGE_SIZE > p4_media_linear_end) {
		free_page(base);
		return -ERANGE;
	}
	for (i = 0; i < ARRAY_SIZE(exec_offsets); i++)
		memcpy((void *)base + exec_offsets[i], p4_pmac_fixture_exec,
		       p4_pmac_fixture_exec_end - p4_pmac_fixture_exec);
	memcpy((void *)base + 0x100, p4_pmac_fixture_read,
	       p4_pmac_fixture_read_end - p4_pmac_fixture_read);
	memcpy((void *)base + 0x180, p4_pmac_fixture_write,
	       p4_pmac_fixture_write_end - p4_pmac_fixture_write);
	*(u32 *)(base + 0x1200) = P4_FIX_VALUE;
	*(u32 *)(base + 0x2200) = P4_FIX_VALUE;
	flush_icache_range(base, base + PAGE_SIZE);
	for_each_online_cpu(i) {
		fails += work_on_cpu(i, p4_fixture_hart, (void *)base) != 0;
		online++;
	}
	/*
	 * A different CPU address mapped to the same backing page
	 * distinguishes an aperture check from a backing-address check.
	 */
	backing = virt_to_page(base);
	alias = vmap(&backing, 1, VM_MAP, PAGE_KERNEL_EXEC);
	if (!alias || (unsigned long)alias == base ||
	    !IS_ALIGNED((unsigned long)alias, PAGE_SIZE) ||
	    READ_ONCE(*(u32 *)(alias + 0x1200)) != P4_FIX_VALUE) {
		pr_err("esp32p4-pmac-fixture: REMAPPER alias unavailable or invalid\n");
		fails++;
	} else {
		pr_info("esp32p4-pmac-fixture: REMAPPER direct=%#lx alias=%#lx\n",
			base, (unsigned long)alias);
		flush_icache_range((unsigned long)alias, (unsigned long)alias + PAGE_SIZE);
		for_each_online_cpu(i) {
			fails += work_on_cpu(i, p4_fixture_hart, alias) != 0;
			alias_harts++;
		}
	}
	if (alias)
		vunmap(alias);
	free_page(base);
	pr_info("esp32p4-pmac-fixture: RESULT harts=%u alias_harts=%u failed=%d\n",
		online, alias_harts, fails);
	return fails ? -EIO : 0;
}
late_initcall(p4_fixture_start);
