// SPDX-License-Identifier: GPL-2.0-only
/* CPU performance domain shared by the Apple A6 Swift cores. */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define PMGR_PLL(slot)		(0x1400 + (slot) * 0x20)
#define PMGR_PERF_CTL		0x1700
#define PERF_BUSY		BIT(31)
#define PERF_CPU_REQUEST	BIT(25)
#define PERF_CPU_A		GENMASK(14, 12)
#define PERF_CPU_B		GENMASK(18, 16)
#define PERF_CPU_C		GENMASK(22, 20)
#define PERF_CPU_FIELDS		(PERF_CPU_A | PERF_CPU_B | PERF_CPU_C)
#define AMC_FIRST		0x20c
#define AMC_SECOND		0x438

#define BOOT_SLOT		2
#define NOMINAL_SLOT		4
/* Software polling bound. The transition latency has not been measured. */
#define IDLE_RETRIES		1000

struct s5l_cpufreq {
	struct cpufreq_driver driver;
	struct regmap *pmgr;
	void __iomem *amc;
	u32 low[2], high[2];
	u32 boot_fields;
	unsigned int last_slot;
	bool uncertain;
	struct delayed_work readback;
	struct mutex lock;
	cpumask_t cpus;
	unsigned int khz[NOMINAL_SLOT + 1];
	struct cpufreq_frequency_table *table;
};

static unsigned int s5l_fields(unsigned int slot)
{
	return FIELD_PREP(PERF_CPU_A, slot) | FIELD_PREP(PERF_CPU_B, slot) |
	       FIELD_PREP(PERF_CPU_C, slot);
}

static int s5l_wait_idle(struct s5l_cpufreq *s, unsigned int *ctl)
{
	unsigned int first, i;
	int ret;

	for (i = 0; i <= IDLE_RETRIES; i++) {
		ret = regmap_read(s->pmgr, PMGR_PERF_CTL, &first);
		if (ret)
			return ret;
		ret = regmap_read(s->pmgr, PMGR_PERF_CTL, ctl);
		if (ret)
			return ret;
		if (!((first | *ctl) & PERF_BUSY))
			return 0;
		if (i < IDLE_RETRIES)
			udelay(1);
	}
	return -ETIMEDOUT;
}

static void s5l_set_amc(struct s5l_cpufreq *s, unsigned int slot)
{
	const u32 *pair = slot == BOOT_SLOT ? s->low : s->high;

	writel(pair[0], s->amc + AMC_FIRST);
	writel(pair[1], s->amc + AMC_SECOND);
}

/* Never send another command while a previous command's outcome is unknown. */
static int s5l_read_slot(struct s5l_cpufreq *s, unsigned int *slot)
{
	unsigned int ctl, fields;
	int ret;

	ret = s5l_wait_idle(s, &ctl);
	if (ret)
		return ret;

	*slot = FIELD_GET(PERF_CPU_C, ctl);
	if (*slot > NOMINAL_SLOT || !s->khz[*slot])
		return -EIO;
	if (s->uncertain) {
		fields = ctl & PERF_CPU_FIELDS;
		if (fields != s5l_fields(*slot) && fields != s->boot_fields)
			return -EIO;
		s5l_set_amc(s, *slot);
		s->last_slot = *slot;
		s->uncertain = false;
	}
	return 0;
}

static unsigned int s5l_get(unsigned int cpu)
{
	struct s5l_cpufreq *s = cpufreq_get_driver_data();
	unsigned int slot;
	int ret;

	mutex_lock(&s->lock);
	ret = s5l_read_slot(s, &slot);
	mutex_unlock(&s->lock);
	return ret ? 0 : s->khz[slot];
}

/*
 * CPUFreq retains the old policy frequency on a failed target_index(). A
 * late completion must reach the core even if the governor next requests
 * that cached frequency and the core consequently skips target_index().
 */
static void s5l_readback(struct work_struct *work)
{
	struct s5l_cpufreq *s = container_of(to_delayed_work(work),
					     struct s5l_cpufreq, readback);
	unsigned int cpu = cpumask_any_and(&s->cpus, cpu_online_mask);

	if (cpu < nr_cpu_ids && cpufreq_get(cpu))
		return;

	schedule_delayed_work(&s->readback, HZ);
}

static int s5l_target_index(struct cpufreq_policy *policy, unsigned int index)
{
	struct s5l_cpufreq *s = policy->driver_data;
	unsigned int slot = s->table[index].driver_data;
	unsigned int fields = s5l_fields(slot), ctl;
	int ret;

	mutex_lock(&s->lock);
	if (s->uncertain) {
		unsigned int actual;

		ret = s5l_read_slot(s, &actual);
		if (ret)
			goto unlock;
	}

	s5l_set_amc(s, slot);
	ret = s5l_wait_idle(s, &ctl);
	if (ret) {
		/* No command issued: restore the settings for the old slot. */
		s5l_set_amc(s, s->last_slot);
		goto fault;
	}
	ret = regmap_write_bits(s->pmgr, PMGR_PERF_CTL,
				PERF_CPU_REQUEST | PERF_CPU_FIELDS,
				PERF_CPU_REQUEST | fields);
	if (ret)
		goto fault;
	ret = s5l_wait_idle(s, &ctl);
	if (!ret && (ctl & PERF_CPU_FIELDS) != fields)
		ret = -EIO;
	if (ret)
		goto fault;

	s->last_slot = slot;
	goto unlock;

fault:
	/* A timed-out command can still land. Do not write a rollback. */
	s->uncertain = true;
	schedule_delayed_work(&s->readback, 1);
	pr_err_ratelimited("apple-s5l-cpufreq: request for slot %u failed (%d), awaiting idle selector\n",
			   slot, ret);
unlock:
	mutex_unlock(&s->lock);
	return ret;
}

static int s5l_policy_init(struct cpufreq_policy *policy)
{
	struct s5l_cpufreq *s = cpufreq_get_driver_data();

	if (!cpumask_test_cpu(policy->cpu, &s->cpus))
		return -ENODEV;

	cpumask_copy(policy->cpus, &s->cpus);
	policy->driver_data = s;
	policy->freq_table = s->table;
	policy->dvfs_possible_from_any_cpu = true;
	policy->cpuinfo.transition_latency = CPUFREQ_ETERNAL;
	/* Use the core's normal governor interval for an unmeasured latency. */
	policy->transition_delay_us = USEC_PER_MSEC;
	return 0;
}

static const struct cpufreq_driver s5l_driver = {
	.name = "apple-s5l",
	.flags = CPUFREQ_IS_COOLING_DEV,
	.init = s5l_policy_init,
	.verify = cpufreq_generic_frequency_table_verify,
	.get = s5l_get,
	.target_index = s5l_target_index,
	.attr = cpufreq_generic_attr,
};

static int s5l_validate_table(struct s5l_cpufreq *s, struct device *cpu,
			      unsigned long ref_hz)
{
	struct cpufreq_frequency_table *entry;

	cpufreq_for_each_valid_entry(entry, s->table) {
		unsigned long hz = entry->frequency * 1000UL;
		struct dev_pm_opp *opp;
		unsigned int slot, pll, valid, mul, div;
		int ret;

		opp = dev_pm_opp_find_freq_exact(cpu, hz, true);
		if (IS_ERR(opp))
			return PTR_ERR(opp);
		slot = dev_pm_opp_get_level(opp);
		dev_pm_opp_put(opp);
		if (slot < BOOT_SLOT || slot > NOMINAL_SLOT || s->khz[slot])
			return -EINVAL;

		ret = regmap_read(s->pmgr, PMGR_PLL(slot), &pll);
		if (ret)
			return ret;
		ret = regmap_read(s->pmgr, PMGR_PLL(slot) + 4, &valid);
		if (ret)
			return ret;
		mul = FIELD_GET(GENMASK(26, 18), pll) + 1;
		div = (FIELD_GET(GENMASK(17, 9), pll) + 1) *
		      (FIELD_GET(GENMASK(8, 0), pll) + 1);
		if (!(valid & 0xff) || (u64)ref_hz * mul != (u64)hz * div)
			return dev_err_probe(cpu, -EINVAL,
					     "PMGR slot %u does not validate at %lu Hz\n",
					     slot, hz);

		s->khz[slot] = entry->frequency;
		entry->driver_data = slot;
	}

	return s->khz[BOOT_SLOT] == 600000 ? 0 : -EINVAL;
}

static int s5l_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev, *cpu = get_cpu_device(0);
	struct s5l_cpufreq *s;
	struct clk *ref;
	unsigned int ctl;
	int ret;

	if (!cpu)
		return -EPROBE_DEFER;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	mutex_init(&s->lock);
	INIT_DELAYED_WORK(&s->readback, s5l_readback);
	s->pmgr = syscon_regmap_lookup_by_phandle(dev->of_node, "apple,pmgr");
	if (IS_ERR(s->pmgr))
		return dev_err_probe(dev, PTR_ERR(s->pmgr), "PMGR syscon\n");
	s->amc = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(s->amc))
		return PTR_ERR(s->amc);
	ref = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(ref))
		return dev_err_probe(dev, PTR_ERR(ref), "PLL reference clock\n");
	ret = of_property_read_u32_array(dev->of_node, "apple,amc-high-values",
					 s->high, ARRAY_SIZE(s->high));
	if (ret)
		return ret;

	ret = s5l_wait_idle(s, &ctl);
	if (ret)
		return dev_err_probe(dev, ret, "PMGR busy at handoff\n");
	s->last_slot = FIELD_GET(PERF_CPU_C, ctl);
	if (s->last_slot != BOOT_SLOT)
		return dev_err_probe(dev, -EINVAL, "unexpected handoff slot %u\n",
				     s->last_slot);
	/* iBEC handoff only populates slot C. Save the actual AMC pair. */
	s->boot_fields = ctl & PERF_CPU_FIELDS;
	s->low[0] = readl(s->amc + AMC_FIRST);
	s->low[1] = readl(s->amc + AMC_SECOND);

	ret = dev_pm_opp_of_get_sharing_cpus(cpu, &s->cpus);
	if (ret || !cpumask_equal(&s->cpus, cpu_possible_mask))
		return dev_err_probe(dev, ret ?: -EINVAL, "expected shared CPU OPP table\n");
	ret = dev_pm_opp_of_cpumask_add_table(&s->cpus);
	if (ret)
		return ret;
	ret = dev_pm_opp_init_cpufreq_table(cpu, &s->table);
	if (ret)
		goto remove_opps;
	ret = s5l_validate_table(s, cpu, clk_get_rate(ref));
	if (ret)
		goto free_table;

	s->driver = s5l_driver;
	s->driver.driver_data = s;
	platform_set_drvdata(pdev, s);
	ret = cpufreq_register_driver(&s->driver);
	if (!ret)
		return 0;
	disable_delayed_work_sync(&s->readback);

free_table:
	dev_pm_opp_free_cpufreq_table(cpu, &s->table);
remove_opps:
	dev_pm_opp_of_cpumask_remove_table(&s->cpus);
	return ret;
}

static void s5l_remove(struct platform_device *pdev)
{
	struct s5l_cpufreq *s = platform_get_drvdata(pdev);

	disable_delayed_work_sync(&s->readback);
	cpufreq_unregister_driver(&s->driver);
	dev_pm_opp_free_cpufreq_table(get_cpu_device(0), &s->table);
	dev_pm_opp_of_cpumask_remove_table(&s->cpus);
}

static const struct of_device_id s5l_of_match[] = {
	{ .compatible = "apple,s5l8950x-cpufreq" },
	{}
};
MODULE_DEVICE_TABLE(of, s5l_of_match);

static struct platform_driver s5l_cpufreq_driver = {
	.probe = s5l_probe,
	.remove = s5l_remove,
	.driver = {
		.name = "apple-s5l-cpufreq",
		.of_match_table = s5l_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(s5l_cpufreq_driver);

MODULE_DESCRIPTION("Apple S5L8950X shared CPU frequency scaling");
MODULE_LICENSE("GPL");
