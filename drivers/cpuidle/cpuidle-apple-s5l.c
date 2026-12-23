// SPDX-License-Identifier: GPL-2.0-only
/*
 * CPU idle for 32-bit Apple S5L SoCs (A5 / A5X / A6 / A6X), which have no
 * PSCI.
 *
 * Without a cpuidle driver the idle loop never reaches the s2idle path, so
 * suspend-to-idle keeps the tick running and does not suspend timekeeping:
 * CLOCK_MONOTONIC counts the sleep, and service watchdogs armed before a
 * long sleep expire on wake. The core only enters a state above index 0 for
 * s2idle, and only one with a non-zero exit latency, hence the second state.
 *
 * Delegates to arch_cpu_idle() so secondary cores continue to enter the
 * PMGR power-down path (apple_s5l_idle -> cpu_suspend) instead of plain WFI,
 * which loses CPU1's L1 state on S5L894x/S5L895x.
 *
 * The governor also chooses CPU1's idle. CPU0 keeps its state in WFI and
 * keeps the driver above; CPU1 gets its own driver with a poll that retains
 * L1 and a power-down state, so it powers down only when it will stay idle
 * long enough.
 *
 * iOS decides CPU1's idle the same way, from the next deadline: with less
 * than its allowance left it returns without WFI and looks again; with more
 * it saves context, notifies the PMGR and powers the core down. Here that
 * allowance is the power-down state's exit latency and target residency,
 * and the poll lasts up to that target before the governor chooses again.
 */

#include <linux/cpu.h>
#include <linux/cpuidle.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/sched.h>
#include <linux/soc/apple/s5l-idle.h>

#include <asm/cputype.h>
#include <asm/smp_plat.h>

static __cpuidle int apple_s5l_cpuidle_enter(struct cpuidle_device *dev,
					     struct cpuidle_driver *drv,
					     int index)
{
	arch_cpu_idle();
	return index;
}

static struct cpuidle_driver apple_s5l_cpuidle_driver = {
	.name = "apple_s5l_cpuidle",
	.owner = THIS_MODULE,
	.states = {
		{
			.enter = apple_s5l_cpuidle_enter,
			.exit_latency = 1,
			.target_residency = 1,
			.name = "WFI",
			.desc = "Apple S5L idle",
		},
		{
			.enter = apple_s5l_cpuidle_enter,
			.enter_s2idle = apple_s5l_cpuidle_enter,
			.exit_latency = 1,
			.target_residency = 1000,
			.name = "WFI-S2IDLE",
			.desc = "Apple S5L idle (s2idle)",
		},
	},
	.state_count = 2,
};

static __cpuidle int apple_s5l_cpu1_poll(struct cpuidle_device *dev,
					 struct cpuidle_driver *drv, int index)
{
	/* as long as power-down would not pay for itself, then choose again */
	ktime_t end = ktime_add_ns(ktime_get(), drv->states[1].target_residency_ns);

	dev->poll_time_limit = false;
	raw_local_irq_enable();
	while (!need_resched()) {
		if (ktime_compare(ktime_get(), end) >= 0) {
			dev->poll_time_limit = true;
			break;
		}
		cpu_relax();
	}
	raw_local_irq_disable();
	return index;
}

static __cpuidle int apple_s5l_cpu1_powerdown(struct cpuidle_device *dev,
					      struct cpuidle_driver *drv,
					      int index)
{
	int ret = apple_s5l_idle_powerdown();

	return ret ? ret : index;
}

static struct cpuidle_driver apple_s5l_cpu1_driver = {
	.name = "apple_s5l_cpuidle_cpu1",
	.owner = THIS_MODULE,
	.states = {
		{
			.enter = apple_s5l_cpu1_poll,
			.flags = CPUIDLE_FLAG_POLLING,
			.name = "POLL",
			.desc = "Poll with L1 retained",
		},
		{
			.enter = apple_s5l_cpu1_powerdown,
			.enter_s2idle = apple_s5l_cpu1_powerdown,
			/* exit latency and target residency: the SoC's allowance */
			.name = "Power-down",
			.desc = "Save context and power down",
		},
	},
	.state_count = 2,
};

/*
 * The allowance iOS's platform driver gives a core to come back from
 * power-down. It stores it, in ns, at processor-info +0x30; XNU converts
 * it to timebase ticks and backs the next deadline up by it. The A5's
 * AppleS5L8940X and the A5X's AppleS5L8945X store 70,000 ns (iOS 8.4.1
 * 12H321, iPad2,1, iPad2,5 and iPad3,1), the A6's AppleS5L8950X 110,500 ns
 * (12H321, iPhone5,2). The A6X runs the same AppleS5L8950X (iOS 10.3.3
 * 14G60, iPad3,4); it boots one core today, so its entry applies once CPU1
 * is enabled there. Most specific SoC first.
 */
static const struct {
	const char *compatible;
	u32 allowance_ns;
} apple_s5l_socs[] __initconst = {
	{ "apple,s5l8955x", 110500 },	/* A6X */
	{ "apple,s5l8950x", 110500 },	/* A6 */
	{ "apple,s5l8945x", 70000 },	/* A5X */
	{ "apple,s5l8942x", 70000 },	/* A5 */
	{ "apple,s5l8940x", 70000 },	/* A5 */
};

/*
 * The arch hook keeps a core with MPIDR Aff0 0 in WFI and powers the
 * others down; the A5 and A5X carry a cluster id in Aff1 (0x900/0x901,
 * 0xa00/0xa01). Each driver here is bound to a logical CPU, so logical
 * CPU n must be the core with Aff0 n.
 */
static bool __init apple_s5l_cpu1_own_driver(void)
{
	return apple_s5l_idle_ready() && num_possible_cpus() == 2 &&
	       MPIDR_AFFINITY_LEVEL(cpu_logical_map(0), 0) == 0 &&
	       MPIDR_AFFINITY_LEVEL(cpu_logical_map(1), 0) == 1;
}

static int __init apple_s5l_cpuidle_init(void)
{
	struct cpuidle_state *powerdown = &apple_s5l_cpu1_driver.states[1];
	u32 allowance_ns = 0;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(apple_s5l_socs); i++) {
		if (of_machine_is_compatible(apple_s5l_socs[i].compatible)) {
			allowance_ns = apple_s5l_socs[i].allowance_ns;
			break;
		}
	}
	if (!allowance_ns)
		return -ENODEV;

	if (!apple_s5l_cpu1_own_driver())
		return cpuidle_register(&apple_s5l_cpuidle_driver, NULL);

	powerdown->exit_latency_ns = allowance_ns;
	powerdown->target_residency_ns = allowance_ns;
	apple_s5l_cpuidle_driver.cpumask = (struct cpumask *)cpumask_of(0);
	apple_s5l_cpu1_driver.cpumask = (struct cpumask *)cpumask_of(1);
	ret = cpuidle_register(&apple_s5l_cpuidle_driver, NULL);
	if (ret)
		return ret;
	ret = cpuidle_register(&apple_s5l_cpu1_driver, NULL);
	if (ret) {
		/* CPU1 keeps the shared driver, with its s2idle state. */
		cpuidle_unregister(&apple_s5l_cpuidle_driver);
		apple_s5l_cpu1_driver.cpumask = NULL;
		apple_s5l_cpuidle_driver.cpumask = NULL;
		return cpuidle_register(&apple_s5l_cpuidle_driver, NULL);
	}
	return 0;
}
module_init(apple_s5l_cpuidle_init);

static void __exit apple_s5l_cpuidle_exit(void)
{
	if (apple_s5l_cpu1_driver.cpumask)
		cpuidle_unregister(&apple_s5l_cpu1_driver);
	cpuidle_unregister(&apple_s5l_cpuidle_driver);
}
module_exit(apple_s5l_cpuidle_exit);

MODULE_DESCRIPTION("CPU idle for 32-bit Apple S5L SoCs");
MODULE_LICENSE("GPL");
