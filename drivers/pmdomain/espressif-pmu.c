// SPDX-License-Identifier: GPL-2.0-only
/*
 * Espressif ESP32-S31 / ESP32-P4 PMU generic power domains.
 *
 * Both SoCs expose identical FORCE_{RESET,ISO,PU,NO_RESET,NO_ISO,PD} bits
 * in PMU_POWER_PD_*_CNTL_REG. Only the connectivity domain is controllable
 * and requires an explicit DT opt-in.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/reboot.h>
#include <linux/smp.h>
#include <linux/sysfs.h>
#include <linux/syscore_ops.h>

#ifdef CONFIG_SOC_ESP32S31
#include <linux/esp32s31-radio.h>
#include <linux/soc/espressif/esp32s31-pmu.h>
#include <dt-bindings/power/esp32s31-power.h>
#endif

#ifdef CONFIG_SOC_ESP32P4
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <dt-bindings/power/esp32p4-power.h>
#endif

#define ESP_PMU_MAX_DOMAINS	7

/* Shared PMU_POWER_PD_*_CNTL_REG force bits (S31 and P4 rev1). */
#define PMU_FORCE_RESET		BIT(0)
#define PMU_FORCE_ISO		BIT(1)
#define PMU_FORCE_PU		BIT(2)
#define PMU_FORCE_NO_RESET	BIT(3)
#define PMU_FORCE_NO_ISO	BIT(4)
#define PMU_FORCE_PD		BIT(5)

/* ESP32-P4 HP active regulator (TRM / hw_ver1/soc/pmu_reg.h). */
#define P4_PMU_HP_ACTIVE_REG0	0x28
#define P4_PMU_LP_DBIAS_VOL	GENMASK(8, 4)
#define P4_PMU_HP_DBIAS_VOL	GENMASK(13, 9)
#define P4_PMU_DBIAS_SEL	BIT(14)
#define P4_PMU_DBIAS_MASK	GENMASK(31, 27)
#define P4_PMU_DBIAS_MIN	16
#define P4_PMU_DBIAS_MAX	28

/* ESP32-P4 LP_WDT (hw_ver1/soc/lp_wdt_reg.h, hal/lpwdt_ll.h). */
#define P4_LP_WDT_CONFIG0		0x00
#define P4_LP_WDT_CONFIG1		0x04
#define P4_LP_WDT_FEED			0x14
#define P4_LP_WDT_WPROTECT		0x18
#define P4_LP_WDT_DATE			0x3fc

#define P4_LP_WDT_WKEY			0x50d83aa1
#define P4_LP_WDT_FEED_BIT		BIT(31)
#define P4_LP_WDT_CLK_EN		BIT(31)

#define P4_LP_WDT_APPCPU_RESET_EN	BIT(10)
#define P4_LP_WDT_PROCPU_RESET_EN	BIT(11)
#define P4_LP_WDT_FLASHBOOT_MOD_EN	BIT(12)
#define P4_LP_WDT_SYS_RESET_LENGTH	GENMASK(15, 13)
#define P4_LP_WDT_CPU_RESET_LENGTH	GENMASK(18, 16)
#define P4_LP_WDT_STG3			GENMASK(21, 19)
#define P4_LP_WDT_STG2			GENMASK(24, 22)
#define P4_LP_WDT_STG1			GENMASK(27, 25)
#define P4_LP_WDT_STG0			GENMASK(30, 28)
#define P4_LP_WDT_EN			BIT(31)

#define P4_LP_WDT_STG_RESET_RTC		4

struct espressif_pmu_soc {
	const char *driver_label;
	const char *allow_off_prop;
	const char *const *names;
	const u16 *regs;
	const s8 *parents;	/* -1 = root domain */
	u8 num_domains;
	u8 controllable_idx;
	bool has_radio_vote;
	bool has_hp_dbias;
	bool has_lp_wdt_reset;
};

struct espressif_pmu;

struct espressif_domain {
	struct generic_pm_domain genpd;
	struct espressif_pmu *pmu;
	u16 reg;
	bool controllable;
	bool powered;
	u32 power_on_count;
	u32 power_off_count;
	u32 reclaim_count;
	u32 transition_errors;
};

struct espressif_pmu {
	struct device *dev;
	void __iomem *base;
#ifdef CONFIG_SOC_ESP32P4
	void __iomem *lp_wdt;
#endif
	struct mutex lock;
	const struct espressif_pmu_soc *soc;
	struct espressif_domain domains[ESP_PMU_MAX_DOMAINS];
	struct generic_pm_domain *domain_ptrs[ESP_PMU_MAX_DOMAINS];
	struct genpd_onecell_data onecell;
	bool allow_cnnt_off;
	bool radio_active;
	u32 early_resume_count;
};

#ifdef CONFIG_SOC_ESP32S31
static struct espressif_pmu *espressif_pmu_owner;
#endif

#define to_espressif_domain(_genpd) \
	container_of(_genpd, struct espressif_domain, genpd)

static void espressif_pmu_update(struct espressif_pmu *pmu, u16 reg,
				 u32 clear, u32 set)
{
	u32 value = readl(pmu->base + reg);

	value &= ~clear;
	value |= set;
	writel(value, pmu->base + reg);
	readl(pmu->base + reg);
}

static int __espressif_domain_power_on(struct espressif_domain *domain)
{
	struct espressif_pmu *pmu = domain->pmu;
	u32 ctrl;

	/* Power first, then remove isolation, finally release reset. */
	espressif_pmu_update(pmu, domain->reg, PMU_FORCE_PD, PMU_FORCE_PU);
	udelay(2);
	espressif_pmu_update(pmu, domain->reg, PMU_FORCE_ISO,
			     PMU_FORCE_NO_ISO);
	udelay(1);
	espressif_pmu_update(pmu, domain->reg, PMU_FORCE_RESET,
			     PMU_FORCE_NO_RESET);
	ctrl = readl(pmu->base + domain->reg);
	if ((ctrl & (PMU_FORCE_PU | PMU_FORCE_NO_ISO |
		     PMU_FORCE_NO_RESET)) !=
		    (PMU_FORCE_PU | PMU_FORCE_NO_ISO | PMU_FORCE_NO_RESET) ||
	    (ctrl & (PMU_FORCE_PD | PMU_FORCE_ISO | PMU_FORCE_RESET))) {
		domain->transition_errors++;
		dev_err(pmu->dev, "%s power-on force readback failed: 0x%08x\n",
			domain->genpd.name, ctrl);
		return -EIO;
	}
	domain->powered = true;
	return 0;
}

static int __espressif_domain_power_off(struct espressif_domain *domain)
{
	struct espressif_pmu *pmu = domain->pmu;
	u32 ctrl;

	/* Reset before isolation; only then request power-down. */
	espressif_pmu_update(pmu, domain->reg, PMU_FORCE_NO_RESET,
			     PMU_FORCE_RESET);
	udelay(1);
	espressif_pmu_update(pmu, domain->reg, PMU_FORCE_NO_ISO,
			     PMU_FORCE_ISO);
	udelay(1);
	espressif_pmu_update(pmu, domain->reg, PMU_FORCE_PU, PMU_FORCE_PD);
	ctrl = readl(pmu->base + domain->reg);
	if ((ctrl & (PMU_FORCE_PD | PMU_FORCE_ISO | PMU_FORCE_RESET)) !=
		    (PMU_FORCE_PD | PMU_FORCE_ISO | PMU_FORCE_RESET) ||
	    (ctrl & (PMU_FORCE_PU | PMU_FORCE_NO_ISO |
		     PMU_FORCE_NO_RESET))) {
		domain->transition_errors++;
		dev_err(pmu->dev, "%s power-off force readback failed: 0x%08x\n",
			domain->genpd.name, ctrl);
		return -EIO;
	}
	domain->powered = false;
	return 0;
}

#ifdef CONFIG_SOC_ESP32S31
static int esp32s31_pmu_syscore_suspend(void)
{
	struct espressif_pmu *pmu = READ_ONCE(espressif_pmu_owner);

	if (!pmu || !pmu->soc->has_radio_vote)
		return 0;
	return __espressif_domain_power_on(&pmu->domains[pmu->soc->controllable_idx]);
}

static void esp32s31_pmu_syscore_resume(void)
{
	struct espressif_pmu *pmu = READ_ONCE(espressif_pmu_owner);

	if (!pmu || !pmu->soc->has_radio_vote)
		return;
	if (__espressif_domain_power_on(&pmu->domains[pmu->soc->controllable_idx]))
		panic("espressif-pmu: cannot restore CPU restart connectivity");
	pmu->early_resume_count++;
}

static struct syscore_ops esp32s31_pmu_syscore_ops = {
	.suspend = esp32s31_pmu_syscore_suspend,
	.resume = esp32s31_pmu_syscore_resume,
};

static void esp32s31_pmu_syscore_remove(void *opaque)
{
	unregister_syscore_ops(&esp32s31_pmu_syscore_ops);
	if (READ_ONCE(espressif_pmu_owner) == opaque)
		WRITE_ONCE(espressif_pmu_owner, NULL);
}

void s31_linux_pmu_reclaim_after_radio_init(void)
{
	struct espressif_pmu *pmu = READ_ONCE(espressif_pmu_owner);
	struct espressif_domain *domain;

	if (!pmu || !pmu->soc->has_radio_vote)
		return;

	domain = &pmu->domains[pmu->soc->controllable_idx];
	mutex_lock(&pmu->lock);
	domain->reclaim_count++;
	if (domain->powered)
		(void)__espressif_domain_power_on(domain);
	else
		(void)__espressif_domain_power_off(domain);
	mutex_unlock(&pmu->lock);
}
EXPORT_SYMBOL_GPL(s31_linux_pmu_reclaim_after_radio_init);

void s31_linux_pmu_radio_vote(bool active)
{
	struct espressif_pmu *pmu = READ_ONCE(espressif_pmu_owner);

	if (!pmu || !pmu->soc->has_radio_vote)
		return;
	mutex_lock(&pmu->lock);
	pmu->radio_active = active;
	if (active)
		(void)__espressif_domain_power_on(
			&pmu->domains[pmu->soc->controllable_idx]);
	mutex_unlock(&pmu->lock);
}
EXPORT_SYMBOL_GPL(s31_linux_pmu_radio_vote);

static const char * const esp32s31_domain_names[ESP32S31_PD_NR] = {
	[ESP32S31_PD_TOP] = "top",
	[ESP32S31_PD_HPALIVE] = "hp-alive",
	[ESP32S31_PD_MODEMPWR] = "modem-power",
	[ESP32S31_PD_HPCPU] = "hp-cpu",
	[ESP32S31_PD_HPCNNT] = "hp-connectivity",
	[ESP32S31_PD_MODEM] = "modem",
	[ESP32S31_PD_LP_PERI] = "lp-peripheral",
};

static const u16 esp32s31_domain_regs[ESP32S31_PD_NR] = {
	[ESP32S31_PD_TOP] = 0x120,
	[ESP32S31_PD_HPALIVE] = 0x124,
	[ESP32S31_PD_MODEMPWR] = 0x128,
	[ESP32S31_PD_HPCPU] = 0x12c,
	[ESP32S31_PD_HPCNNT] = 0x130,
	[ESP32S31_PD_MODEM] = 0x134,
	[ESP32S31_PD_LP_PERI] = 0x138,
};

static const s8 esp32s31_domain_parents[ESP32S31_PD_NR] = {
	[ESP32S31_PD_TOP] = -1,
	[ESP32S31_PD_HPALIVE] = ESP32S31_PD_TOP,
	[ESP32S31_PD_MODEMPWR] = ESP32S31_PD_TOP,
	[ESP32S31_PD_HPCPU] = ESP32S31_PD_TOP,
	[ESP32S31_PD_HPCNNT] = ESP32S31_PD_TOP,
	[ESP32S31_PD_MODEM] = ESP32S31_PD_MODEMPWR,
	[ESP32S31_PD_LP_PERI] = -1,
};

static const struct espressif_pmu_soc esp32s31_pmu_soc = {
	.driver_label = "HPCNNT",
	.allow_off_prop = "espressif,allow-hpcnnt-power-off",
	.names = esp32s31_domain_names,
	.regs = esp32s31_domain_regs,
	.parents = esp32s31_domain_parents,
	.num_domains = ESP32S31_PD_NR,
	.controllable_idx = ESP32S31_PD_HPCNNT,
	.has_radio_vote = true,
};
#endif

#ifdef CONFIG_SOC_ESP32P4
static const char * const esp32p4_domain_names[ESP32P4_PD_NR] = {
	[ESP32P4_PD_TOP] = "top",
	[ESP32P4_PD_CNNT] = "connectivity",
	[ESP32P4_PD_HPMEM] = "hp-memory",
	[ESP32P4_PD_LPPERI] = "lp-peripheral",
};

static const u16 esp32p4_domain_regs[ESP32P4_PD_NR] = {
	[ESP32P4_PD_TOP] = 0x0f4,
	[ESP32P4_PD_CNNT] = 0x0f8,
	[ESP32P4_PD_HPMEM] = 0x0fc,
	[ESP32P4_PD_LPPERI] = 0x110,
};

static const s8 esp32p4_domain_parents[ESP32P4_PD_NR] = {
	[ESP32P4_PD_TOP] = -1,
	[ESP32P4_PD_CNNT] = ESP32P4_PD_TOP,
	[ESP32P4_PD_HPMEM] = ESP32P4_PD_TOP,
	[ESP32P4_PD_LPPERI] = -1,
};

static int esp32p4_pmu_restart(struct sys_off_data *data)
{
	struct espressif_pmu *pmu = data->cb_data;
	void __iomem *wdt = pmu->lp_wdt;
	u32 cfg;

	/* Let emergency reboot console text drain before resetting the chip. */
	mdelay(20);
	local_irq_disable();
	writel(P4_LP_WDT_WKEY, wdt + P4_LP_WDT_WPROTECT);
	writel(readl(wdt + P4_LP_WDT_DATE) | P4_LP_WDT_CLK_EN,
	       wdt + P4_LP_WDT_DATE);
	writel(1, wdt + P4_LP_WDT_CONFIG1);
	cfg = P4_LP_WDT_EN |
	      P4_LP_WDT_APPCPU_RESET_EN |
	      P4_LP_WDT_PROCPU_RESET_EN |
	      FIELD_PREP(P4_LP_WDT_SYS_RESET_LENGTH, 7) |
	      FIELD_PREP(P4_LP_WDT_CPU_RESET_LENGTH, 7) |
	      FIELD_PREP(P4_LP_WDT_STG0, P4_LP_WDT_STG_RESET_RTC);
	writel(cfg, wdt + P4_LP_WDT_CONFIG0);
	writel(P4_LP_WDT_FEED_BIT, wdt + P4_LP_WDT_FEED);
	readl(wdt + P4_LP_WDT_CONFIG0);
	writel(0, wdt + P4_LP_WDT_WPROTECT);

	mdelay(1000);
	pr_emerg("esp32p4-pmu: LP_WDT reset did not trigger\n");
	return NOTIFY_DONE;
}

static int esp32p4_pmu_power_off(struct sys_off_data *data)
{
	struct espressif_pmu *pmu = data->cb_data;
	void __iomem *wdt = pmu->lp_wdt;
	u32 cfg;

	writel(P4_LP_WDT_WKEY, wdt + P4_LP_WDT_WPROTECT);
	cfg = readl(wdt + P4_LP_WDT_CONFIG0);
	cfg &= ~(P4_LP_WDT_EN | P4_LP_WDT_FLASHBOOT_MOD_EN |
		 P4_LP_WDT_STG0 | P4_LP_WDT_STG1 |
		 P4_LP_WDT_STG2 | P4_LP_WDT_STG3);
	writel(cfg, wdt + P4_LP_WDT_CONFIG0);
	readl(wdt + P4_LP_WDT_CONFIG0);
	writel(0, wdt + P4_LP_WDT_WPROTECT);

	pr_emerg("esp32p4-pmu: system halted; waiting in WFI\n");
	smp_send_stop();
	local_irq_disable();
	for (;;)
		asm volatile("wfi" ::: "memory");
	return NOTIFY_DONE;
}

static const struct espressif_pmu_soc esp32p4_pmu_soc = {
	.driver_label = "CNNT",
	.allow_off_prop = "espressif,allow-cnnt-power-off",
	.names = esp32p4_domain_names,
	.regs = esp32p4_domain_regs,
	.parents = esp32p4_domain_parents,
	.num_domains = ESP32P4_PD_NR,
	.controllable_idx = ESP32P4_PD_CNNT,
	.has_hp_dbias = true,
	.has_lp_wdt_reset = true,
};
#endif

static int espressif_domain_power_on(struct generic_pm_domain *genpd)
{
	struct espressif_domain *domain = to_espressif_domain(genpd);
	int ret;

	if (!domain->controllable)
		return 0;

	mutex_lock(&domain->pmu->lock);
	ret = __espressif_domain_power_on(domain);
	if (!ret)
		domain->power_on_count++;
	mutex_unlock(&domain->pmu->lock);
	return ret;
}

static int espressif_domain_power_off(struct generic_pm_domain *genpd)
{
	struct espressif_domain *domain = to_espressif_domain(genpd);
	int ret;

	if (!domain->controllable)
		return -EBUSY;

	mutex_lock(&domain->pmu->lock);
	if (domain->pmu->soc->has_radio_vote && domain->pmu->radio_active) {
		mutex_unlock(&domain->pmu->lock);
		return -EBUSY;
	}
	ret = __espressif_domain_power_off(domain);
	if (!ret)
		domain->power_off_count++;
	mutex_unlock(&domain->pmu->lock);
	return ret;
}

static const char *espressif_force_state(u32 ctrl)
{
	if (ctrl & PMU_FORCE_PD)
		return "off";
	if (ctrl & PMU_FORCE_PU)
		return "on";
	return "firmware-auto";
}

static ssize_t domains_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct espressif_pmu *pmu = dev_get_drvdata(dev);
	ssize_t len = 0;
	int i;

	mutex_lock(&pmu->lock);
	for (i = 0; i < pmu->soc->num_domains; i++) {
		struct espressif_domain *domain = &pmu->domains[i];
		u32 ctrl = readl(pmu->base + domain->reg);

		len += sysfs_emit_at(buf, len,
			"%s policy=%s software=%s hardware=%s force=0x%02x on=%u off=%u reclaim=%u errors=%u radio-vote=%u early-resume=%u\n",
			domain->genpd.name,
			(domain->genpd.flags & GENPD_FLAG_ALWAYS_ON) ?
				"always-on" : "automatic",
			domain->powered ? "on" : "off",
			espressif_force_state(ctrl),
			(unsigned int)(ctrl & GENMASK(5, 0)),
			domain->power_on_count,
			domain->power_off_count, domain->reclaim_count,
			domain->transition_errors,
			i == pmu->soc->controllable_idx && pmu->radio_active,
			i == pmu->soc->controllable_idx ? pmu->early_resume_count : 0);
	}
	mutex_unlock(&pmu->lock);
	return len;
}
static DEVICE_ATTR_RO(domains);

static ssize_t hp_dbias_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct espressif_pmu *pmu = dev_get_drvdata(dev);

	if (!pmu->soc->has_hp_dbias)
		return -ENODEV;
	return sysfs_emit(buf, "%u\n",
			  (unsigned int)FIELD_GET(P4_PMU_DBIAS_MASK,
						  readl(pmu->base + P4_PMU_HP_ACTIVE_REG0)));
}

static ssize_t hp_dbias_store(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct espressif_pmu *pmu = dev_get_drvdata(dev);
	unsigned int val;
	u32 reg;
	int ret;

	if (!pmu->soc->has_hp_dbias)
		return -ENODEV;
	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;
	if (val < P4_PMU_DBIAS_MIN || val > P4_PMU_DBIAS_MAX)
		return -EINVAL;

	mutex_lock(&pmu->lock);
	reg = readl(pmu->base + P4_PMU_HP_ACTIVE_REG0);
	reg &= ~P4_PMU_DBIAS_MASK;
	reg |= P4_PMU_DBIAS_SEL | FIELD_PREP(P4_PMU_DBIAS_MASK, val);
	writel(reg, pmu->base + P4_PMU_HP_ACTIVE_REG0);
	readl(pmu->base + P4_PMU_HP_ACTIVE_REG0);
	mutex_unlock(&pmu->lock);
	return count;
}
static DEVICE_ATTR_RW(hp_dbias);

static ssize_t hp_dbias_info_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct espressif_pmu *pmu = dev_get_drvdata(dev);
	u32 reg;

	if (!pmu->soc->has_hp_dbias)
		return -ENODEV;
	reg = readl(pmu->base + P4_PMU_HP_ACTIVE_REG0);
	return sysfs_emit(buf, "sel=%u target=%u active_vol=%u lp_vol=%u\n",
			  !!(reg & P4_PMU_DBIAS_SEL),
			  (unsigned int)FIELD_GET(P4_PMU_DBIAS_MASK, reg),
			  (unsigned int)FIELD_GET(P4_PMU_HP_DBIAS_VOL, reg),
			  (unsigned int)FIELD_GET(P4_PMU_LP_DBIAS_VOL, reg));
}
static DEVICE_ATTR_RO(hp_dbias_info);

static struct attribute *espressif_pmu_attrs[] = {
	&dev_attr_domains.attr,
	&dev_attr_hp_dbias.attr,
	&dev_attr_hp_dbias_info.attr,
	NULL,
};

static umode_t espressif_pmu_attr_visible(struct kobject *kobj,
					  struct attribute *attr, int n)
{
	struct device *dev = kobj_to_dev(kobj);
	struct espressif_pmu *pmu = dev_get_drvdata(dev);

	if ((attr == &dev_attr_hp_dbias.attr ||
	     attr == &dev_attr_hp_dbias_info.attr) &&
	    !pmu->soc->has_hp_dbias)
		return 0;
	return attr->mode;
}

static const struct attribute_group espressif_pmu_attr_group = {
	.attrs = espressif_pmu_attrs,
	.is_visible = espressif_pmu_attr_visible,
};

#ifdef CONFIG_SOC_ESP32P4
static const struct regulator_ops esp32p4_hp_dig_reg_ops = {
	.list_voltage = regulator_list_voltage_linear,
};

static const struct regulator_desc esp32p4_hp_dig_reg_desc = {
	.name = "esp32p4-hp-dig",
	.type = REGULATOR_VOLTAGE,
	.ops = &esp32p4_hp_dig_reg_ops,
	.owner = THIS_MODULE,
	.n_voltages = 1,
	.min_uV = 1150000,
	.fixed_uV = 1150000,
};

static struct regulator_init_data esp32p4_hp_dig_init_data = {
	.constraints = {
		.name = "esp32p4-hp-dig",
		.always_on = 1,
	},
};
#endif

static int espressif_pmu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct espressif_pmu_soc *soc;
	struct espressif_pmu *pmu;
	struct resource *res;
	int i, ret;

	soc = device_get_match_data(dev);
	if (!soc)
		return -EINVAL;

	pmu = devm_kzalloc(dev, sizeof(*pmu), GFP_KERNEL);
	if (!pmu)
		return -ENOMEM;

	pmu->dev = dev;
	pmu->soc = soc;
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "pmu");
	if (!res)
		res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	/* Child regulator / LP nodes share non-overlapping words in this aperture. */
	pmu->base = devm_ioremap(dev, res->start, resource_size(res));
	if (!pmu->base)
		return -ENOMEM;
	mutex_init(&pmu->lock);

	pmu->allow_cnnt_off = of_property_read_bool(dev->of_node, soc->allow_off_prop);

#ifdef CONFIG_SOC_ESP32P4
	if (soc->has_hp_dbias) {
		struct regulator_config rcfg = {
			.dev = dev,
			.init_data = &esp32p4_hp_dig_init_data,
			.driver_data = pmu,
		};
		struct regulator_dev *rdev;

		rdev = devm_regulator_register(dev, &esp32p4_hp_dig_reg_desc, &rcfg);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev),
					     "failed to register hp-dig regulator\n");
		dev_info(dev, "registered hp-dig regulator (nominal 1.15V, raw dbias %u..%u)\n",
			 P4_PMU_DBIAS_MIN, P4_PMU_DBIAS_MAX);
	}
#endif

	for (i = 0; i < soc->num_domains; i++) {
		struct espressif_domain *domain = &pmu->domains[i];

		domain->pmu = pmu;
		domain->reg = soc->regs[i];
		domain->powered = true;
		domain->controllable = (i == soc->controllable_idx);
		domain->genpd.name = soc->names[i];
		domain->genpd.power_on = espressif_domain_power_on;
		domain->genpd.power_off = espressif_domain_power_off;
		if (!domain->controllable || !pmu->allow_cnnt_off)
			domain->genpd.flags |= GENPD_FLAG_ALWAYS_ON;

		ret = pm_genpd_init(&domain->genpd, NULL, false);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to initialize domain %s\n",
					     domain->genpd.name);
		pmu->domain_ptrs[i] = &domain->genpd;
	}

	pmu->onecell.domains = pmu->domain_ptrs;
	pmu->onecell.num_domains = soc->num_domains;
	ret = of_genpd_add_provider_onecell(dev->of_node, &pmu->onecell);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register power-domain provider\n");

	for (i = 0; i < soc->num_domains; i++) {
		s8 p = soc->parents[i];

		if (p >= 0)
			pm_genpd_add_subdomain(&pmu->domains[p].genpd,
					       &pmu->domains[i].genpd);
	}

	/* Take explicit force ownership of the controllable domain. */
	mutex_lock(&pmu->lock);
	ret = __espressif_domain_power_on(&pmu->domains[soc->controllable_idx]);
	if (!ret)
		pmu->domains[soc->controllable_idx].power_on_count++;
	mutex_unlock(&pmu->lock);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to take %s force ownership\n",
				     soc->driver_label);

	platform_set_drvdata(pdev, pmu);
	ret = devm_device_add_group(dev, &espressif_pmu_attr_group);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to add domain state attributes\n");

#ifdef CONFIG_SOC_ESP32S31
	if (soc->has_radio_vote) {
		WRITE_ONCE(espressif_pmu_owner, pmu);
		register_syscore_ops(&esp32s31_pmu_syscore_ops);
		ret = devm_add_action_or_reset(dev, esp32s31_pmu_syscore_remove, pmu);
		if (ret)
			return ret;
	}
#endif

#ifdef CONFIG_SOC_ESP32P4
	if (soc->has_lp_wdt_reset) {
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "lp-wdt");
		if (!res) {
			dev_warn(dev, "missing lp-wdt reg; restart/halt handlers not registered\n");
		} else {
			pmu->lp_wdt = devm_ioremap(dev, res->start,
						   resource_size(res));
			if (!pmu->lp_wdt)
				return -ENOMEM;

			ret = devm_register_sys_off_handler(dev,
							    SYS_OFF_MODE_RESTART,
							    SYS_OFF_PRIO_HIGH,
							    esp32p4_pmu_restart,
							    pmu);
			if (ret)
				return dev_err_probe(dev, ret,
						     "failed to register restart handler\n");

			ret = devm_register_power_off_handler(dev,
							      esp32p4_pmu_power_off,
							      pmu);
			if (ret)
				return dev_err_probe(dev, ret,
						     "failed to register power-off handler\n");

			dev_info(dev, "LP_WDT restart/halt handlers registered\n");
		}
	}
#endif

	dev_info(dev, "%s runtime power-off %s (%u domains registered)\n",
		 soc->driver_label,
		 pmu->allow_cnnt_off ? "enabled" : "guarded",
		 soc->num_domains);
	return 0;
}

static const struct of_device_id espressif_pmu_of_match[] = {
#ifdef CONFIG_SOC_ESP32S31
	{ .compatible = "espressif,esp32s31-pmu", .data = &esp32s31_pmu_soc },
#endif
#ifdef CONFIG_SOC_ESP32P4
	{ .compatible = "espressif,esp32p4-pmu", .data = &esp32p4_pmu_soc },
#endif
	{ }
};
MODULE_DEVICE_TABLE(of, espressif_pmu_of_match);

static struct platform_driver espressif_pmu_driver = {
	.probe = espressif_pmu_probe,
	.driver = {
		.name = "espressif-pmu",
		.of_match_table = espressif_pmu_of_match,
	},
};
builtin_platform_driver(espressif_pmu_driver);

MODULE_DESCRIPTION("Espressif ESP32-S31/P4 PMU power domains");
MODULE_LICENSE("GPL");
