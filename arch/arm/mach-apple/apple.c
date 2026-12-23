// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple 32-bit S5L SoC support (S5L8940X / S5L8942X, "A5"; S5L8950X, "A6";
 * S5L8955X, "A6X").
 */

#include <linux/init.h>
#include <linux/io.h>
#include <linux/irqchip.h>
#include <linux/sizes.h>
#include <linux/irq.h>
#include <linux/bits.h>
#include <linux/memblock.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <asm/barrier.h>
#include <asm/cputype.h>
#include <asm/mach/arch.h>
#include <asm/memory.h>
#include <asm/outercache.h>

void __init apple_s5l_pmccntr_enable_counter(void);
bool apple_s5l_has_pmccntr(void);
void __init apple_s5l_pmccntr_init(unsigned long rate);
unsigned long __init apple_s5l_calibrate_cpu_hz(void);
void __init apple_s5l_wdt_clocksource_init(void);
void __init apple_s5l_pmu_clkevt_init(unsigned long cpu_hz);

/* P105AP recovery scanout address. */
#define P105_FB_PHYS	0x9f6fc000

static void __init apple_s5l_reserve(void)
{
	phys_addr_t phys = P105_FB_PHYS & ~(SZ_1M - 1);

	/*
	 * The A6 and A6X boards (both "apple,s5l8950x") describe iBoot's
	 * scanout in reserved-memory, which m1n1 fills in; this range is
	 * ordinary RAM there.
	 */
	if (of_machine_is_compatible("apple,s5l8950x"))
		return;

	memblock_remove(phys, P105_FB_PHYS - phys);
}

/*
 * Cortex-A9 errata that multi_v7 cannot apply for us -- the workaround is a
 * write to the diagnostic register, which only secure code may make, and
 * this kernel runs secure.  The A5's cores are r2p8:
 *   743622 (r2p*): faulty hazard checking in the store buffer can corrupt
 *                  data -- diagnostic bit 6;
 *   751472 (before r3p0, SMP): an interrupted ICIALLUIS may never complete,
 *                  and the core waiting on it hangs -- bit 11.
 * CPU1 sets the same bits in headsmp.S; cpu_resume restores the register
 * after power-down idle.
 */
static void __init apple_s5l_a9_errata(void)
{
	u32 midr = read_cpuid_id(), variant = (midr >> 20) & 0xf, diag;

	if (read_cpuid_part() != ARM_CPU_PART_CORTEX_A9)
		return;
	asm volatile("mrc p15, 0, %0, c15, c0, 1" : "=r" (diag));
	if (variant == 2)
		diag |= BIT(6);
	if (variant < 3)
		diag |= BIT(11);
	asm volatile("mcr p15, 0, %0, c15, c0, 1" : : "r" (diag));
	pr_info("Cortex-A9 r%up%u: errata 743622/751472, diagnostic register %#x\n",
		variant, midr & 0xf, diag);
}

void apple_s5l_swift_tune(void);

/*
 * Swift's L2 as an outer cache.  The ARM cache-by-address operations reach
 * only the L1 here: with the L2 on and nothing more, USB DMA data was read
 * stale out of it on an iPad 4 (22% of received TCP segments failed their
 * checksum).  iOS's kernel keeps the L2 coherent with two whole-cache
 * operations after its L1 loops: c15,c10,2 cleans the L2, c15,c14,2 cleans
 * and invalidates it.  There is no version by range, so every outer cache
 * call is the whole cache, and an invalidate has to be a clean and
 * invalidate, or a dirty line would be lost.
 */
static void apple_s5l_swift_l2_clean(unsigned long start, unsigned long end)
{
	dsb(sy);
	asm volatile("mcr p15, 0, %0, c15, c10, 2" : : "r" (0) : "memory");
	dsb(sy);
}

static void apple_s5l_swift_l2_flush(unsigned long start, unsigned long end)
{
	dsb(sy);
	asm volatile("mcr p15, 0, %0, c15, c14, 2" : : "r" (0) : "memory");
	dsb(sy);
}

static void apple_s5l_swift_l2_flush_all(void)
{
	apple_s5l_swift_l2_flush(0, 0);
}

/*
 * The boot CPU's share of the Swift tuning (the others get theirs in
 * headsmp.S), and the outer cache operations whenever the L2 is on after
 * it, whoever switched it on.
 */
static void __init apple_s5l_swift_l2_on(void)
{
	u32 midr = read_cpuid_id(), before, after;

	if (read_cpuid_implementor() != 0x61)	/* Apple */
		return;
	asm volatile("mrc p15, 1, %0, c15, c2, 0" : "=r" (before));
	apple_s5l_swift_tune();
	asm volatile("mrc p15, 1, %0, c15, c2, 0" : "=r" (after));
	pr_info("Swift r%up%u: L2 control %#x -> %#x\n",
		(midr >> 20) & 0xf, midr & 0xf, before, after);
	if (!(after & BIT(0)))
		return;
	outer_cache.inv_range = apple_s5l_swift_l2_flush;
	outer_cache.clean_range = apple_s5l_swift_l2_clean;
	outer_cache.flush_range = apple_s5l_swift_l2_flush;
	outer_cache.flush_all = apple_s5l_swift_l2_flush_all;
}

static void __init apple_s5l_init_early(void)
{
	apple_s5l_a9_errata();
	apple_s5l_swift_l2_on();
}

/*
 * The L2's other half.  The ADT's pl310 node has two register blocks: the
 * PL310 itself and Apple's CIF at 0x3fd00000.  iOS 6.1's AppleS5L8940XPL310,
 * enabling the L2 (its 'pmtc' platform function), configures the PL310 and
 * then, right before the enable bit, writes CIF+0x1020 = 1 and CIF+0x1120 =
 * 0x80000100.  Without them one core ran fine with the L2 on, and two cores
 * under load froze the whole machine, silently, within a minute.
 * init_IRQ() enables the L2 as soon as the machine's init_irq returns.
 */
static void __init apple_s5l_cif_l2_on(void)
{
	struct device_node *np;
	void __iomem *cif;

	np = of_find_compatible_node(NULL, NULL, "arm,pl310-cache");
	if (!np || !of_device_is_available(np))
		goto out;
	cif = of_iomap(np, 1);
	if (!cif) {
		pr_warn("L2 CIF: no second reg in the cache-controller node\n");
		goto out;
	}
	pr_info("L2 CIF: +0x1020 %#x -> 0x1, +0x1120 %#x -> 0x80000100\n",
		readl_relaxed(cif + 0x1020), readl_relaxed(cif + 0x1120));
	writel(1, cif + 0x1020);
	writel(0x80000100, cif + 0x1120);
	iounmap(cif);
out:
	of_node_put(np);
}

static void __init apple_s5l_init_irq(void)
{
	irqchip_init();
	apple_s5l_cif_l2_on();
}

static void __init apple_s5l_init_time(void)
{
	unsigned long cpu_hz;

	/*
	 * The A6's Swift cores are Apple's own (MIDR implementer 'a', 0x613f0001
	 * on the iPhone 5) and have no ARM PMU: the first CP15 c9 write is an
	 * undefined instruction, and Linux died on it in time_init. They get the
	 * 24 MHz watchdog counter only (clocksource, sched_clock); the tick
	 * comes from the AIC timer.
	 */
	if (!apple_s5l_has_pmccntr()) {
		pr_info("No ARM PMU on this core (MIDR %#x): no cycle counter, no PMU tick\n",
			read_cpuid_id());
		apple_s5l_wdt_clocksource_init();
		return;
	}

	/* Enable the cycle counter first, then measure it against the watchdog's
	 * exact 24 MHz reference, and only then register the clocksource -- its
	 * rate used to be a hardcoded 1 GHz guess, which made all wall-clock time
	 * wrong.  The same measured figure is what the PMU tick is scaled by. */
	apple_s5l_pmccntr_enable_counter();
	cpu_hz = apple_s5l_calibrate_cpu_hz();

	/* Wall time comes from the 24 MHz watchdog counter, NOT from PMCCNTR:
	 * PMCCNTR stops in WFI, so with it as the clocksource ktime only advanced
	 * while the CPU was busy and sleep(1) took ~13 real seconds. */
	apple_s5l_wdt_clocksource_init();
	apple_s5l_pmccntr_init(cpu_hz);

	/* Tick from the PMU overflow interrupt; it self-tests at late_initcall and
	 * leaves the system exactly as tickless as before if the IRQ never lands. */
	apple_s5l_pmu_clkevt_init(cpu_hz);
}

/*
 * The A6X (S5L8955X) is of the A6 family (its ADT names s5l8950x, never the
 * A5's s5l8940x) and has Apple Swift cores, not Cortex-A9: no PL310, SCU, TWD
 * or global timer.  What this machine does should still fit it: the A9 errata
 * step checks the part number, the L2 and CIF steps need a pl310 node, and
 * the PMU tick a pmu-timer node, none of which its device trees have; the
 * watchdog counter is the same wdt-version 1 block, and the AIC the same
 * "aic,1".  Swift has no cycle counter, so init_time gives it the watchdog
 * counter and the AIC timer, as on the A6.
 */
static const char * const apple_s5l_dt_compat[] __initconst = {
	"apple,s5l8940x",
	"apple,s5l8942x",
	"apple,s5l8950x",
	"apple,s5l8955x",
	NULL
};

DT_MACHINE_START(APPLE_S5L, "Apple S5L (Device Tree)")
	.dt_compat	= apple_s5l_dt_compat,
	.reserve	= apple_s5l_reserve,
	.init_early	= apple_s5l_init_early,
	.init_irq	= apple_s5l_init_irq,
	.init_time	= apple_s5l_init_time,
	/* Keep iBoot's AUX (16 x 64 KB); a mask at all is what makes
	 * init_IRQ() bring the PL310 up from the DT (dts: cache-controller). */
	.l2c_aux_val	= 0,
	.l2c_aux_mask	= ~0,
MACHINE_END
