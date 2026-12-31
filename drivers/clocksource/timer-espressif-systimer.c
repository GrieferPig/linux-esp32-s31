// SPDX-License-Identifier: GPL-2.0-only
/*
 * Espressif SYSTIMER clocksource/clockevent driver (ESP32-P4 and ESP32-S31).
 *
 * Register layout is identical across ESP32-P4 (hw_ver1/hw_ver3) and
 * ESP32-S31 (verified against ESP-IDF a602e67b systimer_reg.h):
 *   - 52-bit XTAL-derived 16 MHz counter (P4 uses unit 0, S31 uses unit 1)
 *   - INT_RAW is at 0x68, INT_CLR at 0x6c, INT_ST (masked) at 0x70
 */
#define pr_fmt(fmt) "espressif-systimer: " fmt

#include <linux/clockchips.h>
#include <linux/clocksource.h>
#include <linux/clocksource/timer-espressif-systimer.h>
#include <linux/export.h>
#include <linux/cpu.h>
#include <linux/cpuhotplug.h>
#include <linux/hardirq.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/sched_clock.h>
#include <linux/seqlock.h>
#include <linux/smp.h>
#include <linux/spinlock.h>
#include <linux/syscore_ops.h>
#include <linux/timekeeping.h>
#include <asm/irqflags.h>

#ifdef CONFIG_ESP32P4_SYSTIMER
#include <asm/smp.h>
#endif

#ifdef CONFIG_ESP32S31_SYSTIMER
#include <linux/irqdomain.h>
#include <asm/csr.h>
#include <asm/fixmap.h>
#include <asm/irq.h>
#endif


#define SYSTIMER_CONF			0x00
#define SYSTIMER_UNIT_OP(u)		(0x04 + (u) * 4)
#define SYSTIMER_TARGET_HI(n)		(0x1c + (n) * 8)
#define SYSTIMER_TARGET_LO(n)		(0x20 + (n) * 8)
#define SYSTIMER_TARGET_CONF(n)		(0x34 + (n) * 4)
#define SYSTIMER_UNIT_VALUE_HI(u)	(0x40 + (u) * 8)
#define SYSTIMER_UNIT_VALUE_LO(u)	(0x44 + (u) * 8)
#define SYSTIMER_COMP_LOAD(n)		(0x50 + (n) * 4)
#define SYSTIMER_INT_ENA		0x64
#define SYSTIMER_INT_RAW		0x68
#define SYSTIMER_INT_CLR		0x6c
#define SYSTIMER_INT_ST			0x70

#define SYSTIMER_CONF_CLK_EN		BIT(31)
#define SYSTIMER_CONF_UNIT0_WORK_EN	BIT(30)
#define SYSTIMER_CONF_UNIT1_WORK_EN	BIT(29)
#define SYSTIMER_CONF_UNIT0_STALL_EN	BIT(28)
#define SYSTIMER_CONF_UNIT0_STALL_C1	BIT(27)
#define SYSTIMER_CONF_UNIT1_STALL_EN	BIT(26)
#define SYSTIMER_CONF_UNIT1_STALL_C1	BIT(25)
#define SYSTIMER_ALL_TARGET_EN		GENMASK(24, 22)
#define SYSTIMER_TARGET_EN(n)		BIT(24 - (n))

#define SYSTIMER_UPDATE			BIT(30)
#define SYSTIMER_VALUE_VALID		BIT(29)
#define SYSTIMER_COUNTER_HI_MASK	GENMASK(19, 0)
#define SYSTIMER_TARGET_UNIT1		BIT(31)
#define SYSTIMER_ALL_TARGETS		GENMASK(2, 0)

#ifdef CONFIG_ESP32S31_SYSTIMER
#define SYSTIMER_ACTIVE_UNIT		1
#define SYSTIMER_ACK_REG		SYSTIMER_INT_RAW
#define SYSTIMER_TARGET_UNIT_SEL	SYSTIMER_TARGET_UNIT1
#else
#define SYSTIMER_ACTIVE_UNIT		0
#define SYSTIMER_ACK_REG		SYSTIMER_INT_ST
#define SYSTIMER_TARGET_UNIT_SEL	0
#endif

static void __iomem *esp_systimer_base;
static DEFINE_RAW_SPINLOCK(esp_systimer_lock);
static u64 esp_systimer_last;
/*
 * Serialized writers publish two copies so a nested NMI never waits on its
 * interrupted snapshot owner or observes an RV32 half-written u64.
 */
static seqcount_latch_t esp_systimer_seq = SEQCNT_LATCH_ZERO(esp_systimer_seq);
static u64 esp_systimer_cache[2];

static u64 notrace esp_systimer_cached_counter(void)
{
	unsigned int seq;
	u64 value;

	do {
		seq = read_seqcount_latch(&esp_systimer_seq);
		value = READ_ONCE(esp_systimer_cache[seq & 1]);
	} while (read_seqcount_latch_retry(&esp_systimer_seq, seq));
	return value;
}

static void notrace esp_systimer_publish_counter(u64 value)
{
	raw_write_seqcount_latch(&esp_systimer_seq);
	WRITE_ONCE(esp_systimer_cache[0], value);
	raw_write_seqcount_latch(&esp_systimer_seq);
	WRITE_ONCE(esp_systimer_cache[1], value);
}

static __always_inline int esp_systimer_snapshot(void __iomem *base,
					       unsigned int unit, u64 *value)
{
	u32 hi, lo;
	unsigned int tries;

	/* VALUE_VALID is W1C. Discard stale snapshots before polling. */
	writel_relaxed(SYSTIMER_UPDATE | SYSTIMER_VALUE_VALID,
		       base + SYSTIMER_UNIT_OP(unit));
	for (tries = 0; tries < 1000; tries++) {
		if (readl_relaxed(base + SYSTIMER_UNIT_OP(unit)) &
		    SYSTIMER_VALUE_VALID)
			break;
		cpu_relax();
	}
	if (unlikely(tries == 1000))
		return -ETIMEDOUT;

	hi = readl_relaxed(base + SYSTIMER_UNIT_VALUE_HI(unit)) &
	     SYSTIMER_COUNTER_HI_MASK;
	lo = readl_relaxed(base + SYSTIMER_UNIT_VALUE_LO(unit));
	*value = ((u64)hi << 32) | lo;
	return 0;
}

static u64 notrace esp_systimer_read_counter_locked(void)
{
	u64 value;

	if (esp_systimer_snapshot(esp_systimer_base, SYSTIMER_ACTIVE_UNIT, &value))
		return esp_systimer_last;
	esp_systimer_last = value;
	esp_systimer_publish_counter(value);
	return value;
}

static u64 notrace esp_systimer_read(struct clocksource *cs)
{
	unsigned long flags;
	u64 value;

	if (unlikely(in_nmi()))
		return esp_systimer_cached_counter();
	raw_spin_lock_irqsave(&esp_systimer_lock, flags);
	value = esp_systimer_read_counter_locked();
	raw_spin_unlock_irqrestore(&esp_systimer_lock, flags);
	return value;
}

/*
 * sched_clock is called under runqueue/timer locks and noinstr paths.
 * Use arch_spin_trylock with the latch cache fallback so a concurrent
 * lock holder cannot stall or trigger lockdep recursion.
 */
static u64 notrace esp_systimer_sched_clock(void)
{
	unsigned long flags;
	u64 value;

	if (unlikely(in_nmi()))
		return esp_systimer_cached_counter();
	flags = arch_local_irq_save();
	if (arch_spin_trylock(&esp_systimer_lock.raw_lock)) {
		value = esp_systimer_read_counter_locked();
		arch_spin_unlock(&esp_systimer_lock.raw_lock);
	} else {
		value = esp_systimer_cached_counter();
	}
	arch_local_irq_restore(flags);
	return value;
}

static void esp_systimer_disarm_locked(unsigned int id, bool disable_int)
{
	u32 val;

	val = readl(esp_systimer_base + SYSTIMER_CONF);
	writel(val & ~SYSTIMER_TARGET_EN(id), esp_systimer_base + SYSTIMER_CONF);
	(void)readl(esp_systimer_base + SYSTIMER_CONF);
	if (disable_int) {
		val = readl(esp_systimer_base + SYSTIMER_INT_ENA);
		writel(val & ~BIT(id), esp_systimer_base + SYSTIMER_INT_ENA);
	}
	writel(BIT(id), esp_systimer_base + SYSTIMER_INT_CLR);
	(void)readl(esp_systimer_base + SYSTIMER_ACK_REG);
}

static void esp_systimer_program_target_locked(unsigned int id,
					       unsigned long delta)
{
	u64 target;
	u32 val;

	esp_systimer_disarm_locked(id, true);
	target = (esp_systimer_read_counter_locked() +
		  max_t(unsigned long, delta, 2)) & CLOCKSOURCE_MASK(52);
	writel(upper_32_bits(target) & SYSTIMER_COUNTER_HI_MASK,
	       esp_systimer_base + SYSTIMER_TARGET_HI(id));
	writel(lower_32_bits(target),
	       esp_systimer_base + SYSTIMER_TARGET_LO(id));
	writel(SYSTIMER_TARGET_UNIT_SEL,
	       esp_systimer_base + SYSTIMER_TARGET_CONF(id));
	writel(1, esp_systimer_base + SYSTIMER_COMP_LOAD(id));
	val = readl(esp_systimer_base + SYSTIMER_INT_ENA);
	writel(val | BIT(id), esp_systimer_base + SYSTIMER_INT_ENA);
	val = readl(esp_systimer_base + SYSTIMER_CONF);
	writel(val | SYSTIMER_TARGET_EN(id), esp_systimer_base + SYSTIMER_CONF);
}

#ifdef CONFIG_ESP32P4_SYSTIMER

#define P4_SOC_CLK_CTRL2		0x1c
#define P4_PERI_CLK_CTRL21		0x98
#define P4_APB_ENABLE			BIT(23)
#define P4_CLK_SOURCE_RC_FAST		BIT(29)
#define P4_CLK_ENABLE			BIT(30)

struct p4_timer_event {
	struct clock_event_device ce;
	unsigned int hart;
	unsigned int irq;
};

static struct p4_timer_event p4_events[2];

static struct clocksource p4_clocksource = {
	.name = "esp32p4-systimer",
	.rating = 300,
	.read = esp_systimer_read,
	.mask = CLOCKSOURCE_MASK(52),
	.flags = CLOCK_SOURCE_IS_CONTINUOUS,
};

static int p4_event_shutdown(struct clock_event_device *ce)
{
	struct p4_timer_event *event = container_of(ce, struct p4_timer_event, ce);
	unsigned long flags;

	raw_spin_lock_irqsave(&esp_systimer_lock, flags);
	esp_systimer_disarm_locked(event->hart, true);
	raw_spin_unlock_irqrestore(&esp_systimer_lock, flags);
	return 0;
}

static int p4_event_next(unsigned long delta, struct clock_event_device *ce)
{
	struct p4_timer_event *event = container_of(ce, struct p4_timer_event, ce);
	unsigned long flags;

	raw_spin_lock_irqsave(&esp_systimer_lock, flags);
	esp_systimer_program_target_locked(event->hart, delta);
	raw_spin_unlock_irqrestore(&esp_systimer_lock, flags);
	return 0;
}

static irqreturn_t p4_timer_interrupt(int irq, void *dev_id)
{
	struct p4_timer_event *event = dev_id;
	unsigned int hart = event->hart;
	unsigned long flags;

	raw_spin_lock_irqsave(&esp_systimer_lock, flags);
	if (!(readl(esp_systimer_base + SYSTIMER_INT_ST) & BIT(hart))) {
		raw_spin_unlock_irqrestore(&esp_systimer_lock, flags);
		return IRQ_NONE;
	}
	esp_systimer_disarm_locked(hart, false);
	raw_spin_unlock_irqrestore(&esp_systimer_lock, flags);
	event->ce.event_handler(&event->ce);
	return IRQ_HANDLED;
}

static int p4_timer_starting_cpu(unsigned int cpu)
{
	unsigned int hart = cpuid_to_hartid_map(cpu);
	struct p4_timer_event *event;
	int ret;

	if (hart > 1)
		return -EINVAL;
	event = &p4_events[hart];
	/*
	 * Program the route after the target hart has initialized its CLIC.
	 * At power-on the peer window can fault while that hart is in reset.
	 */
	ret = irq_force_affinity(event->irq, cpumask_of(cpu));
	if (ret)
		return ret;
	event->ce.cpumask = cpumask_of(cpu);
	clockevents_config_and_register(&event->ce, ESPRESSIF_SYSTIMER_RATE, 100, ULONG_MAX);
	enable_irq(event->irq);
	return 0;
}

static int p4_timer_dying_cpu(unsigned int cpu)
{
	unsigned int hart = cpuid_to_hartid_map(cpu);
	struct p4_timer_event *event;
	unsigned long flags;

	if (hart > 1)
		return -EINVAL;
	event = &p4_events[hart];
	raw_spin_lock_irqsave(&esp_systimer_lock, flags);
	esp_systimer_disarm_locked(hart, true);
	raw_spin_unlock_irqrestore(&esp_systimer_lock, flags);
	disable_irq_nosync(event->irq);
	return 0;
}

static int __init p4_timer_init(struct device_node *node)
{
	void __iomem *clkrst;
	unsigned int cpu, hart;
	struct p4_timer_event *event;
	unsigned long flags;
	u32 val;
	int ret;

	esp_systimer_base = of_iomap(node, 0);
	clkrst = of_iomap(node, 1);
	if (!esp_systimer_base || !clkrst)
		return -ENOMEM;
	/*
	 * +0x1c BIT23 is the SYSTIMER bus gate on both P4 revisions.
	 * +0x30 BIT23 is a PSRAM divider: never write it here.
	 */
	val = readl(clkrst + P4_SOC_CLK_CTRL2);
	writel(val | P4_APB_ENABLE, clkrst + P4_SOC_CLK_CTRL2);
	val = readl(clkrst + P4_PERI_CLK_CTRL21);
	writel((val | P4_CLK_ENABLE) & ~P4_CLK_SOURCE_RC_FAST,
	       clkrst + P4_PERI_CLK_CTRL21);
	readl(clkrst + P4_PERI_CLK_CTRL21);
	iounmap(clkrst);

	writel(0, esp_systimer_base + SYSTIMER_INT_ENA);
	writel(SYSTIMER_ALL_TARGETS, esp_systimer_base + SYSTIMER_INT_CLR);
	val = readl(esp_systimer_base + SYSTIMER_CONF);
	val &= ~(SYSTIMER_ALL_TARGET_EN | SYSTIMER_CONF_UNIT0_STALL_EN |
		 SYSTIMER_CONF_UNIT0_STALL_C1);
	val |= SYSTIMER_CONF_CLK_EN | SYSTIMER_CONF_UNIT0_WORK_EN;
	writel(val, esp_systimer_base + SYSTIMER_CONF);

	for_each_possible_cpu(cpu) {
		hart = cpuid_to_hartid_map(cpu);
		if (hart > 1)
			return -EINVAL;
		event = &p4_events[hart];
		event->hart = hart;
		event->ce.name = "esp32p4-clockevent";
		event->ce.rating = 300;
		event->ce.features = CLOCK_EVT_FEAT_ONESHOT;
		event->ce.set_next_event = p4_event_next;
		event->ce.set_state_shutdown = p4_event_shutdown;
		event->ce.set_state_oneshot = p4_event_shutdown;
		event->ce.tick_resume = p4_event_shutdown;
		event->irq = irq_of_parse_and_map(node, hart);
		if (!event->irq)
			return -EINVAL;
		ret = request_irq(event->irq, p4_timer_interrupt,
				  IRQF_TIMER | IRQF_NOBALANCING | IRQF_NO_AUTOEN | IRQF_PERCPU,
				  event->ce.name, event);
		if (ret)
			return ret;
	}

	raw_spin_lock_irqsave(&esp_systimer_lock, flags);
	esp_systimer_read_counter_locked();
	raw_spin_unlock_irqrestore(&esp_systimer_lock, flags);
	ret = clocksource_register_hz(&p4_clocksource, ESPRESSIF_SYSTIMER_RATE);
	if (ret)
		return ret;
	sched_clock_register(esp_systimer_sched_clock, 52, ESPRESSIF_SYSTIMER_RATE);
	ret = cpuhp_setup_state(CPUHP_AP_RISCV_TIMER_STARTING,
				"clockevents/esp32p4:starting",
				p4_timer_starting_cpu, p4_timer_dying_cpu);
	if (ret)
		return ret;
	pr_info("ESP32-P4 16 MHz unit0 clocksource, two per-hart one-shot comparators\n");
	return 0;
}
TIMER_OF_DECLARE(esp32p4_systimer, "espressif,esp32p4-systimer", p4_timer_init);

#endif /* CONFIG_ESP32P4_SYSTIMER */

#ifdef CONFIG_ESP32S31_SYSTIMER

#define S31_SYSTIMER_PHYS		0x20399000U
#define S31_HP_CLKRST_PHYS		0x20587000U
#define S31_RTC_TIMER_PHYS		0x20800000U
#define S31_HP_CLKRST_SYSTIMER_CTRL0	0x120
#define S31_SYSTIMER_APB_CLK_EN		BIT(0)
#define S31_SYSTIMER_RST_EN		BIT(1)
#define S31_SYSTIMER_CLK_SRC_SEL	BIT(3)
#define S31_SYSTIMER_FUNC_CLK_EN	BIT(4)

#define S31_RTC_TIMER_UPDATE		0x10
#define S31_RTC_TIMER_COUNTER0_LO	0x14
#define S31_RTC_TIMER_COUNTER0_HI	0x18
#define S31_RTC_TIMER_DATE		0x3fc
#define S31_RTC_TIMER_SNAPSHOT		BIT(27)
#define S31_RTC_TIMER_SYS_STALL		BIT(30)
#define S31_RTC_TIMER_SYS_RST		BIT(31)
#define S31_RTC_TIMER_CLK_EN		BIT(31)
#define S31_RTC_TIMER_HI_MASK		GENMASK(15, 0)
#define S31_RTC_SLOW_RATE		32768U

static void __iomem *s31_rtc_timer_base;

static void s31_rtc_timer_ensure_mmio(void)
{
	u32 val;

	if (likely(s31_rtc_timer_base))
		return;

	set_fixmap_io(FIX_S31_RTC_TIMER, S31_RTC_TIMER_PHYS);
	s31_rtc_timer_base = (void __iomem *)fix_to_virt(FIX_S31_RTC_TIMER);
	val = readl(s31_rtc_timer_base + S31_RTC_TIMER_DATE);
	writel(val | S31_RTC_TIMER_CLK_EN,
	       s31_rtc_timer_base + S31_RTC_TIMER_DATE);
	val = readl(s31_rtc_timer_base + S31_RTC_TIMER_UPDATE);
	val &= ~(S31_RTC_TIMER_SYS_STALL | S31_RTC_TIMER_SYS_RST);
	writel(val, s31_rtc_timer_base + S31_RTC_TIMER_UPDATE);
}

static DEFINE_RAW_SPINLOCK(s31_rtc_lock);

static u64 notrace s31_rtc_snapshot(void __iomem *base, unsigned int unit)
{
	u32 val, hi, lo;

	val = readl(base + S31_RTC_TIMER_UPDATE);
	writel(val | S31_RTC_TIMER_SNAPSHOT, base + S31_RTC_TIMER_UPDATE);
	lo = readl(base + S31_RTC_TIMER_COUNTER0_LO + unit * 8);
	hi = readl(base + S31_RTC_TIMER_COUNTER0_HI + unit * 8) &
	     S31_RTC_TIMER_HI_MASK;
	return ((u64)hi << 32) | lo;
}

static u64 notrace s31_rtc_timer_read_counter(void)
{
	unsigned long flags;
	u64 value;

	raw_spin_lock_irqsave(&s31_rtc_lock, flags);
	s31_rtc_timer_ensure_mmio();
	value = s31_rtc_snapshot(s31_rtc_timer_base, 0);
	raw_spin_unlock_irqrestore(&s31_rtc_lock, flags);
	return value;
}

/* Counter and timekeeping share both the latch and the enable registers. */
int esp32s31_counter_snapshot(void __iomem *base, bool rtc, unsigned int unit,
			      u64 *value)
{
	unsigned long flags;
	int ret = 0;

	if (unit > 1)
		return -EINVAL;
	if (rtc) {
		raw_spin_lock_irqsave(&s31_rtc_lock, flags);
		*value = s31_rtc_snapshot(base, unit);
		raw_spin_unlock_irqrestore(&s31_rtc_lock, flags);
	} else {
		raw_spin_lock_irqsave(&esp_systimer_lock, flags);
		ret = esp_systimer_snapshot(base, unit, value);
		raw_spin_unlock_irqrestore(&esp_systimer_lock, flags);
	}
	return ret;
}
EXPORT_SYMBOL_GPL(esp32s31_counter_snapshot);

void esp32s31_counter_enable(void __iomem *base, bool rtc)
{
	unsigned long flags;
	u32 val;

	if (rtc) {
		raw_spin_lock_irqsave(&s31_rtc_lock, flags);
		val = readl(base + S31_RTC_TIMER_DATE);
		writel(val | S31_RTC_TIMER_CLK_EN, base + S31_RTC_TIMER_DATE);
		raw_spin_unlock_irqrestore(&s31_rtc_lock, flags);
	} else {
		raw_spin_lock_irqsave(&esp_systimer_lock, flags);
		val = readl(base + SYSTIMER_CONF);
		writel(val | SYSTIMER_CONF_CLK_EN | SYSTIMER_CONF_UNIT0_WORK_EN |
		       SYSTIMER_CONF_UNIT1_WORK_EN, base + SYSTIMER_CONF);
		raw_spin_unlock_irqrestore(&esp_systimer_lock, flags);
	}
}
EXPORT_SYMBOL_GPL(esp32s31_counter_enable);

void read_persistent_clock64(struct timespec64 *ts)
{
	u64 cycles = s31_rtc_timer_read_counter();
	u32 rem;

	ts->tv_sec = div_u64_rem(cycles, S31_RTC_SLOW_RATE, &rem);
	ts->tv_nsec = div_u64((u64)rem * NSEC_PER_SEC, S31_RTC_SLOW_RATE);
}

static void s31_systimer_program_clkrst_and_conf(void)
{
	void __iomem *clkrst;
	u32 conf;

	clkrst = (void __iomem *)fix_to_virt(FIX_S31_CLKRST);
	conf = readl(clkrst + S31_HP_CLKRST_SYSTIMER_CTRL0);
	conf |= S31_SYSTIMER_APB_CLK_EN | S31_SYSTIMER_FUNC_CLK_EN;
	/* ESP-IDF maps clk_src_sel=0 to XTAL and 1 to RC_FAST. */
	conf &= ~(S31_SYSTIMER_RST_EN | S31_SYSTIMER_CLK_SRC_SEL);
	writel(conf, clkrst + S31_HP_CLKRST_SYSTIMER_CTRL0);
	readl(clkrst + S31_HP_CLKRST_SYSTIMER_CTRL0);

	writel(0, esp_systimer_base + SYSTIMER_INT_ENA);
	writel(SYSTIMER_ALL_TARGETS, esp_systimer_base + SYSTIMER_INT_CLR);
	readl(esp_systimer_base + SYSTIMER_INT_RAW);
	conf = readl(esp_systimer_base + SYSTIMER_CONF);
	conf &= ~(SYSTIMER_ALL_TARGET_EN | SYSTIMER_CONF_UNIT1_STALL_EN |
		  SYSTIMER_CONF_UNIT1_STALL_C1);
	conf |= SYSTIMER_CONF_CLK_EN | SYSTIMER_CONF_UNIT1_WORK_EN;
	writel(conf, esp_systimer_base + SYSTIMER_CONF);
}

static void s31_systimer_ensure_mmio(void)
{
	if (likely(esp_systimer_base))
		return;

	set_fixmap_io(FIX_S31_CLKRST, S31_HP_CLKRST_PHYS);
	set_fixmap_io(FIX_S31_SYSTIMER, S31_SYSTIMER_PHYS);
	esp_systimer_base = (void __iomem *)fix_to_virt(FIX_S31_SYSTIMER);
	s31_systimer_program_clkrst_and_conf();
}

static void s31_systimer_syscore_resume(void)
{
	if (!esp_systimer_base)
		return;
	s31_systimer_program_clkrst_and_conf();
}

static struct syscore_ops s31_systimer_syscore_ops = {
	.resume = s31_systimer_syscore_resume,
};

void esp32s31_systimer_stop(void)
{
	unsigned int cpu = raw_smp_processor_id();
	unsigned long flags;

	if (WARN_ON_ONCE(cpu > 1))
		return;

	s31_systimer_ensure_mmio();
	raw_spin_lock_irqsave(&esp_systimer_lock, flags);
	esp_systimer_disarm_locked(cpu, true);
	raw_spin_unlock_irqrestore(&esp_systimer_lock, flags);
}

bool esp32s31_systimer_irq_pending(unsigned int cpu)
{
	if (WARN_ON_ONCE(cpu > 1))
		return false;

	s31_systimer_ensure_mmio();
	return readl(esp_systimer_base + SYSTIMER_INT_RAW) & BIT(cpu);
}

int esp32s31_systimer_set_next_event(unsigned long delta)
{
	unsigned int cpu = raw_smp_processor_id();
	unsigned long flags;

	if (WARN_ON_ONCE(cpu > 1))
		return -EINVAL;

	s31_systimer_ensure_mmio();
	raw_spin_lock_irqsave(&esp_systimer_lock, flags);
	esp_systimer_program_target_locked(cpu, delta);
	raw_spin_unlock_irqrestore(&esp_systimer_lock, flags);
	return 0;
}

static struct clocksource s31_systimer_clocksource = {
	.name = "esp32s31_systimer",
	.rating = 450,
	.mask = CLOCKSOURCE_MASK(52),
	.flags = CLOCK_SOURCE_IS_CONTINUOUS,
	.read = esp_systimer_read,
	.vdso_clock_mode = VDSO_CLOCKMODE_NONE,
};

static unsigned int s31_timer_irq;
static DEFINE_PER_CPU(struct clock_event_device, s31_clock_event);

static int s31_ce_next_event(unsigned long delta, struct clock_event_device *ce)
{
	return esp32s31_systimer_set_next_event(delta);
}

static int s31_ce_shutdown(struct clock_event_device *ce)
{
	esp32s31_systimer_stop();
	return 0;
}

void esp32s31_riscv_timer_interrupt(void)
{
	struct clock_event_device *ce = this_cpu_ptr(&s31_clock_event);

	esp32s31_systimer_stop();
	if (likely(ce->event_handler))
		ce->event_handler(ce);
}

static irqreturn_t s31_timer_interrupt(int irq, void *dev_id)
{
	esp32s31_riscv_timer_interrupt();
	return IRQ_HANDLED;
}

static int s31_timer_starting_cpu(unsigned int cpu)
{
	struct clock_event_device *ce = per_cpu_ptr(&s31_clock_event, cpu);

	ce->name = "esp32s31_systimer";
	ce->features = CLOCK_EVT_FEAT_ONESHOT;
	ce->rating = 450;
	ce->set_next_event = s31_ce_next_event;
	ce->set_state_shutdown = s31_ce_shutdown;
	ce->cpumask = cpumask_of(cpu);
	ce->irq = s31_timer_irq;

	esp32s31_systimer_stop();
	clockevents_config_and_register(ce, ESPRESSIF_SYSTIMER_RATE, 100,
					ULONG_MAX);
	enable_percpu_irq(s31_timer_irq, irq_get_trigger_type(s31_timer_irq));
	return esp32s31_systimer_irq_starting(cpu);
}

static int s31_timer_dying_cpu(unsigned int cpu)
{
	esp32s31_systimer_irq_dying(cpu);
	disable_percpu_irq(s31_timer_irq);
	esp32s31_systimer_stop();
	return 0;
}

static int __init s31_systimer_init(struct device_node *np)
{
	struct irq_domain *domain;
	int ret;

	s31_systimer_ensure_mmio();
	ret = clocksource_register_hz(&s31_systimer_clocksource,
				     ESPRESSIF_SYSTIMER_RATE);
	if (ret) {
		pr_err("failed to register clocksource: %d\n", ret);
		return ret;
	}
	sched_clock_register(esp_systimer_sched_clock, 52,
			     ESPRESSIF_SYSTIMER_RATE);

	domain = irq_find_matching_fwnode(riscv_get_intc_hwnode(),
					  DOMAIN_BUS_ANY);
	if (!domain) {
		pr_err("failed to find root intc domain for S31 timer\n");
		return -ENODEV;
	}
	s31_timer_irq = irq_create_mapping(domain, RV_IRQ_TIMER);
	if (!s31_timer_irq) {
		pr_err("failed to map RV_IRQ_TIMER\n");
		return -ENODEV;
	}
	ret = request_percpu_irq(s31_timer_irq, s31_timer_interrupt,
				 "esp32s31-systimer", &s31_clock_event);
	if (ret) {
		pr_err("failed to request S31 timer IRQ: %d\n", ret);
		return ret;
	}
	ret = cpuhp_setup_state(CPUHP_AP_RISCV_TIMER_STARTING,
				"clockevents/esp32s31:starting",
				s31_timer_starting_cpu, s31_timer_dying_cpu);
	if (ret) {
		pr_err("failed to register S31 timer cpuhp: %d\n", ret);
		return ret;
	}
	pr_info("ESP32-S31 registered 16 MHz unit1 clocksource and clockevent\n");
	register_syscore_ops(&s31_systimer_syscore_ops);
	return 0;
}
TIMER_OF_DECLARE(esp32s31_systimer, "espressif,esp32s31-systimer",
		 s31_systimer_init);

#endif /* CONFIG_ESP32S31_SYSTIMER */
