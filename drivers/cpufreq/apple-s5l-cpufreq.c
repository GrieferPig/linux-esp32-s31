// SPDX-License-Identifier: GPL-2.0-only
/* CPU performance domain shared by Apple S5L8940X (A5) and S5L8950X (A6) cores. */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/math64.h>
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
#define MAX_SLOT		5
/* Software polling bound. The transition latency has not been measured. */
#define IDLE_RETRIES		1000

/*
 * Apple A5 (S5L8940X) PMGR registers, verified against iOS 9.3.5 iBEC
 * disassembly and live K93AP silicon readback:
 *   - PLLn (+n * 8): f = (2 * ref_hz) * M / (P * 2^S) when EN=1 and OFF=0.
 *   - CPU_CLK_CFG (+0x38): SRC=[29:28] (1 = PLL0, 2 = PLL1), BUSY=BIT(30),
 *     DIV=[4:0].
 *
 * The iPad 2 is handed over on PLL0 (1000 MHz), the iPhone 4S on PLL1
 * (800 MHz). Divider-only mode stays on the PLL the CPUs were booted from, at
 * the boot voltage (never touching the PLLs or DWI Buck0), and refuses any OPP
 * above the boot frequency.
 */
#define A5_PMGR_PLL(src)	(((src) - 1) * 8)
#define A5_PLL_EN		BIT(31)
#define A5_PLL_OFF_MASK		0x40800000U
#define A5_PLL_P_MASK		GENMASK(19, 14)
#define A5_PLL_M_MASK		GENMASK(12, 3)
#define A5_PLL_S_MASK		GENMASK(2, 0)

#define A5_PMGR_CPU_CLK_CFG	0x0038
#define A5_CPU_CLK_BUSY		BIT(30)
#define A5_CPU_CLK_SRC_MASK	GENMASK(29, 28)
#define A5_CPU_CLK_SRC_PLL0	1U
#define A5_CPU_CLK_SRC_PLL1	2U
#define A5_CPU_CLK_DIV_MASK	GENMASK(4, 0)
#define A5_CPU_CLK_MAX_DIV	31U

struct s5l_cpufreq;

struct s5l_soc_data {
	int (*probe_hw)(struct platform_device *pdev, struct s5l_cpufreq *s,
			struct device *cpu, unsigned long ref_hz);
	const struct cpufreq_driver *driver_ops;
};

struct s5l_cpufreq {
	struct cpufreq_driver driver;
	struct regmap *pmgr;
	void __iomem *amc;
	u32 low[2], high[2];
	u32 boot_fields;
	unsigned int last_slot;
	bool uncertain;
	u64 a5_pll_hz;
	unsigned int a5_src;
	unsigned int a5_boot_div;
	struct delayed_work readback;
	struct mutex lock;
	cpumask_t cpus;
	unsigned int khz[MAX_SLOT + 1];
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
	if (*slot > MAX_SLOT || !s->khz[*slot])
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
	/* The latency is not measured: the core's default, and its normal governor interval. */
	policy->cpuinfo.transition_latency = CPUFREQ_DEFAULT_TRANSITION_LATENCY_NS;
	policy->transition_delay_us = USEC_PER_MSEC;
	return 0;
}

static int a5_wait_idle(struct s5l_cpufreq *s, unsigned int *cfg)
{
	unsigned int first, i;
	int ret;

	for (i = 0; i <= IDLE_RETRIES; i++) {
		ret = regmap_read(s->pmgr, A5_PMGR_CPU_CLK_CFG, &first);
		if (ret)
			return ret;
		ret = regmap_read(s->pmgr, A5_PMGR_CPU_CLK_CFG, cfg);
		if (ret)
			return ret;
		if (!((first | *cfg) & A5_CPU_CLK_BUSY))
			return 0;
		if (i < IDLE_RETRIES)
			udelay(1);
	}
	return -ETIMEDOUT;
}

static unsigned int a5_get(unsigned int cpu)
{
	struct s5l_cpufreq *s = cpufreq_get_driver_data();
	unsigned int cfg, src, div;
	int ret;

	mutex_lock(&s->lock);
	ret = a5_wait_idle(s, &cfg);
	mutex_unlock(&s->lock);
	if (ret)
		return 0;

	src = FIELD_GET(A5_CPU_CLK_SRC_MASK, cfg);
	div = FIELD_GET(A5_CPU_CLK_DIV_MASK, cfg);
	if (src != s->a5_src || !div)
		return 0;

	return div64_u64(s->a5_pll_hz, (u64)div * 1000ULL);
}

static int a5_target_index(struct cpufreq_policy *policy, unsigned int index)
{
	struct s5l_cpufreq *s = policy->driver_data;
	unsigned int div = s->table[index].driver_data;
	unsigned int cfg;
	int ret;

	if (!div || div < s->a5_boot_div || div > A5_CPU_CLK_MAX_DIV)
		return -EINVAL;

	mutex_lock(&s->lock);
	ret = a5_wait_idle(s, &cfg);
	if (ret)
		goto unlock;
	if (FIELD_GET(A5_CPU_CLK_SRC_MASK, cfg) != s->a5_src) {
		ret = -EIO;
		goto unlock;
	}

	/* Divider-only update: keep SRC and all upper bits intact. */
	ret = regmap_write_bits(s->pmgr, A5_PMGR_CPU_CLK_CFG,
				A5_CPU_CLK_DIV_MASK,
				FIELD_PREP(A5_CPU_CLK_DIV_MASK, div));
	if (ret)
		goto unlock;

	ret = a5_wait_idle(s, &cfg);
	if (!ret && (FIELD_GET(A5_CPU_CLK_SRC_MASK, cfg) != s->a5_src ||
		     FIELD_GET(A5_CPU_CLK_DIV_MASK, cfg) != div))
		ret = -EIO;
	if (ret)
		pr_err_ratelimited("apple-s5l-cpufreq: A5 divider %u failed (%d, cfg=0x%08x)\n",
				   div, ret, cfg);

unlock:
	mutex_unlock(&s->lock);
	return ret;
}

static const struct cpufreq_driver s5l_driver = {
	.name = "apple-s5l",
	.flags = CPUFREQ_IS_COOLING_DEV,
	.init = s5l_policy_init,
	.verify = cpufreq_generic_frequency_table_verify,
	.get = s5l_get,
	.target_index = s5l_target_index,
};

static const struct cpufreq_driver a5_driver = {
	.name = "apple-s5l",
	.flags = CPUFREQ_IS_COOLING_DEV,
	.init = s5l_policy_init,
	.verify = cpufreq_generic_frequency_table_verify,
	.get = a5_get,
	.target_index = a5_target_index,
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
		if (slot < BOOT_SLOT || slot > MAX_SLOT || s->khz[slot])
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

static int s5l8950x_probe_hw(struct platform_device *pdev, struct s5l_cpufreq *s,
			     struct device *cpu, unsigned long ref_hz)
{
	struct device *dev = &pdev->dev;
	unsigned int ctl;
	int ret;

	s->amc = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(s->amc))
		return PTR_ERR(s->amc);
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

	return s5l_validate_table(s, cpu, ref_hz);
}

static int s5l8940x_probe_hw(struct platform_device *pdev, struct s5l_cpufreq *s,
			     struct device *cpu, unsigned long ref_hz)
{
	struct device *dev = &pdev->dev;
	struct cpufreq_frequency_table *entry;
	unsigned int pll, m, p, shift, cfg;
	unsigned long seen_divs = 0;
	bool has_boot_div = false;
	int ret;

	ret = a5_wait_idle(s, &cfg);
	if (ret)
		return dev_err_probe(dev, ret, "PMGR CPU_CLK_CFG busy at handoff\n");
	s->a5_src = FIELD_GET(A5_CPU_CLK_SRC_MASK, cfg);
	s->a5_boot_div = FIELD_GET(A5_CPU_CLK_DIV_MASK, cfg);
	if ((s->a5_src != A5_CPU_CLK_SRC_PLL0 && s->a5_src != A5_CPU_CLK_SRC_PLL1) ||
	    !s->a5_boot_div)
		return dev_err_probe(dev, -EINVAL,
				     "unexpected A5 handoff src=%u div=%u (cfg=0x%08x)\n",
				     s->a5_src, s->a5_boot_div, cfg);

	ret = regmap_read(s->pmgr, A5_PMGR_PLL(s->a5_src), &pll);
	if (ret)
		return ret;
	if (!(pll & A5_PLL_EN) || (pll & A5_PLL_OFF_MASK))
		return dev_err_probe(dev, -EINVAL, "PLL%u not enabled (0x%08x)\n",
				     s->a5_src - 1, pll);

	m = FIELD_GET(A5_PLL_M_MASK, pll);
	p = FIELD_GET(A5_PLL_P_MASK, pll);
	shift = FIELD_GET(A5_PLL_S_MASK, pll);
	if (!m || !p)
		return dev_err_probe(dev, -EINVAL, "invalid PLL%u params (0x%08x)\n",
				     s->a5_src - 1, pll);
	s->a5_pll_hz = div64_u64((u64)ref_hz * 2ULL * m, (u64)p << shift);

	cpufreq_for_each_valid_entry(entry, s->table) {
		unsigned long hz = entry->frequency * 1000UL;
		struct dev_pm_opp *opp;
		unsigned int div;
		u64 expected_hz;

		opp = dev_pm_opp_find_freq_exact(cpu, hz, true);
		if (IS_ERR(opp))
			return PTR_ERR(opp);
		div = dev_pm_opp_get_level(opp);
		dev_pm_opp_put(opp);

		if (!div || div > A5_CPU_CLK_MAX_DIV || test_and_set_bit(div, &seen_divs))
			return dev_err_probe(dev, -EINVAL,
					     "invalid or duplicate A5 divider %u\n", div);
		if (div < s->a5_boot_div)
			return dev_err_probe(dev, -EINVAL,
					     "OPP %lu Hz (div %u) exceeds boot clock (div %u)\n",
					     hz, div, s->a5_boot_div);

		expected_hz = div64_u64(s->a5_pll_hz, div);
		if (expected_hz != (u64)hz)
			return dev_err_probe(dev, -EINVAL,
					     "PLL%u %llu Hz / %u = %llu Hz != OPP %lu Hz\n",
					     s->a5_src - 1, s->a5_pll_hz, div, expected_hz, hz);

		if (div == s->a5_boot_div)
			has_boot_div = true;
		entry->driver_data = div;
	}

	if (!has_boot_div)
		return dev_err_probe(dev, -EINVAL,
				     "OPP table missing boot divider %u\n", s->a5_boot_div);

	dev_info(dev, "S5L8940X A5 divider-only cpufreq: PLL%u=%llu Hz, boot_div=%u\n",
		 s->a5_src - 1, s->a5_pll_hz, s->a5_boot_div);
	return 0;
}

static const struct s5l_soc_data s5l8950x_soc_data = {
	.probe_hw = s5l8950x_probe_hw,
	.driver_ops = &s5l_driver,
};

static const struct s5l_soc_data s5l8940x_soc_data = {
	.probe_hw = s5l8940x_probe_hw,
	.driver_ops = &a5_driver,
};

static int s5l_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev, *cpu = get_cpu_device(0);
	const struct s5l_soc_data *soc;
	struct s5l_cpufreq *s;
	struct clk *ref;
	int ret;

	if (!cpu)
		return -EPROBE_DEFER;

	soc = of_device_get_match_data(dev);
	if (!soc)
		return -EINVAL;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	mutex_init(&s->lock);
	INIT_DELAYED_WORK(&s->readback, s5l_readback);
	s->pmgr = syscon_regmap_lookup_by_phandle(dev->of_node, "apple,pmgr");
	if (IS_ERR(s->pmgr))
		return dev_err_probe(dev, PTR_ERR(s->pmgr), "PMGR syscon\n");
	ref = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(ref))
		return dev_err_probe(dev, PTR_ERR(ref), "PLL reference clock\n");

	ret = dev_pm_opp_of_get_sharing_cpus(cpu, &s->cpus);
	if (ret || !cpumask_equal(&s->cpus, cpu_possible_mask))
		return dev_err_probe(dev, ret ?: -EINVAL, "expected shared CPU OPP table\n");
	ret = dev_pm_opp_of_cpumask_add_table(&s->cpus);
	if (ret)
		return ret;
	ret = dev_pm_opp_init_cpufreq_table(cpu, &s->table);
	if (ret)
		goto remove_opps;

	ret = soc->probe_hw(pdev, s, cpu, clk_get_rate(ref));
	if (ret)
		goto free_table;

	s->driver = *soc->driver_ops;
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
	{ .compatible = "apple,s5l8950x-cpufreq", .data = &s5l8950x_soc_data },
	{ .compatible = "apple,s5l8940x-cpufreq", .data = &s5l8940x_soc_data },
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

MODULE_DESCRIPTION("Apple S5L8940X/S5L8950X shared CPU frequency scaling");
MODULE_LICENSE("GPL");
