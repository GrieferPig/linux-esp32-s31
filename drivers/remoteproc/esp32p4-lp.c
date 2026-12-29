// SPDX-License-Identifier: GPL-2.0-only
/*
 * Espressif ESP32-P4 LP-core remoteproc driver.
 *
 * Loads standard RISC-V ELF firmware into LP SRAM (0x50108000, 32 KiB) and
 * boots/stops the LP RISC-V core via LP_SYS, LPPERI, and PMU registers
 * (ESP32-P4 hw_ver1 TRM / ESP-IDF lp_core_ll.h).
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/remoteproc.h>
#include <linux/sysfs.h>

#include "remoteproc_internal.h"

/* LP_SYS (0x50110000) */
#define LP_SYS_SYS_CTRL			0x008
#define  LP_SYS_LP_CORE_DISABLE		BIT(0)
#define LP_SYS_LP_CORE_BOOT_ADDR	0x018
#define LP_SYS_BOOT_ADDR_HP_LP		0x028
#define LP_SYS_STORE(n)			(0x02c + (n) * 4)

/* LPPERI (0x50120000, syscon) */
#define LPPERI_CLK_EN			0x000
#define  LPPERI_CK_EN_LP_CORE		BIT(31)
#define LPPERI_RESET_EN			0x008
#define  LPPERI_RST_EN_LP_CORE		BIT(31)
#define LPPERI_CPU			0x00c
#define  LPPERI_LPCORE_DBGM_UNAVAIL	BIT(31)

/* PMU (0x50115000, shared non-exclusive mapping) */
#define PMU_LP_CPU_PWR0			0x184
#define  PMU_LP_CPU_WAITI_RDY		BIT(0)
#define  PMU_LP_CPU_STALL_RDY		BIT(1)
#define  PMU_LP_CPU_FORCE_STALL		BIT(18)
#define  PMU_LP_CPU_SLP_STALL_EN	BIT(29)
#define  PMU_LP_CPU_SLP_RESET_EN	BIT(30)
#define PMU_LP_CPU_PWR2			0x18c
#define  PMU_LP_WAKE_LP_TIMER1		BIT(18)
#define  PMU_LP_WAKE_HP_CPU		BIT(22)
#define PMU_HP_LP_CPU_COMM		0x19c
#define  PMU_LP_TRIGGER_HP		BIT(30)
#define  PMU_HP_TRIGGER_LP		BIT(31)

struct esp32p4_lp {
	struct device *dev;
	struct rproc *rproc;
	void __iomem *sram;
	void __iomem *lp_sys;
	void __iomem *pmu;
	struct regmap *lpperi;
	u32 sram_da;
	size_t sram_size;
	u32 last_boot_addr;
};

static void *esp32p4_lp_da_to_va(struct rproc *rproc, u64 da, size_t len,
				 bool *is_iomem)
{
	struct esp32p4_lp *lp = rproc->priv;

	if (len == 0 || da < lp->sram_da ||
	    da + len > (u64)lp->sram_da + lp->sram_size)
		return NULL;

	if (is_iomem)
		*is_iomem = true;
	return (__force void *)(lp->sram + (da - lp->sram_da));
}

static int esp32p4_lp_parse_fw(struct rproc *rproc, const struct firmware *fw)
{
	int ret;

	ret = rproc_elf_sanity_check(rproc, fw);
	if (ret)
		return ret;
	/* Bare-metal LP firmware ELFs do not require a virtio resource table. */
	ret = rproc_elf_load_rsc_table(rproc, fw);
	if (ret == -EINVAL)
		return 0;
	return ret;
}

static int esp32p4_lp_start(struct rproc *rproc)
{
	struct esp32p4_lp *lp = rproc->priv;
	u32 boot_addr = rproc->bootaddr;
	u32 val;

	if (boot_addr < lp->sram_da ||
	    boot_addr >= lp->sram_da + lp->sram_size) {
		dev_err(lp->dev, "boot address 0x%08x outside LP SRAM [0x%08x..0x%08zx)\n",
			boot_addr, lp->sram_da, lp->sram_da + lp->sram_size);
		return -EINVAL;
	}

	/* Ensure all ELF writes reach LP SRAM before releasing LP reset. */
	wmb();

	writel(boot_addr, lp->lp_sys + LP_SYS_LP_CORE_BOOT_ADDR);
	writel(boot_addr, lp->lp_sys + LP_SYS_BOOT_ADDR_HP_LP);
	lp->last_boot_addr = boot_addr;

	val = readl(lp->lp_sys + LP_SYS_SYS_CTRL);
	writel(val & ~LP_SYS_LP_CORE_DISABLE, lp->lp_sys + LP_SYS_SYS_CTRL);

	regmap_set_bits(lp->lpperi, LPPERI_RESET_EN, LPPERI_RST_EN_LP_CORE);
	udelay(1);
	regmap_clear_bits(lp->lpperi, LPPERI_RESET_EN, LPPERI_RST_EN_LP_CORE);
	regmap_set_bits(lp->lpperi, LPPERI_CLK_EN, LPPERI_CK_EN_LP_CORE);
	regmap_clear_bits(lp->lpperi, LPPERI_CPU, LPPERI_LPCORE_DBGM_UNAVAIL);

	val = readl(lp->pmu + PMU_LP_CPU_PWR0);
	val &= ~PMU_LP_CPU_FORCE_STALL;
	val |= PMU_LP_CPU_SLP_STALL_EN | PMU_LP_CPU_SLP_RESET_EN;
	writel(val, lp->pmu + PMU_LP_CPU_PWR0);

	writel(PMU_LP_WAKE_HP_CPU | PMU_LP_WAKE_LP_TIMER1,
	       lp->pmu + PMU_LP_CPU_PWR2);
	writel(PMU_HP_TRIGGER_LP, lp->pmu + PMU_HP_LP_CPU_COMM);

	dev_info(lp->dev, "started LP core at 0x%08x\n", boot_addr);
	return 0;
}

static int esp32p4_lp_stop(struct rproc *rproc)
{
	struct esp32p4_lp *lp = rproc->priv;
	u32 val;

	writel(0, lp->pmu + PMU_LP_CPU_PWR2);
	val = readl(lp->pmu + PMU_LP_CPU_PWR0);
	writel(val | PMU_LP_CPU_FORCE_STALL, lp->pmu + PMU_LP_CPU_PWR0);
	readl_poll_timeout_atomic(lp->pmu + PMU_LP_CPU_PWR0, val,
				  val & PMU_LP_CPU_STALL_RDY, 10, 1000);

	regmap_set_bits(lp->lpperi, LPPERI_RESET_EN, LPPERI_RST_EN_LP_CORE);
	regmap_clear_bits(lp->lpperi, LPPERI_CLK_EN, LPPERI_CK_EN_LP_CORE);

	dev_info(lp->dev, "stopped LP core\n");
	return 0;
}

static const struct rproc_ops esp32p4_lp_ops = {
	.start = esp32p4_lp_start,
	.stop = esp32p4_lp_stop,
	.da_to_va = esp32p4_lp_da_to_va,
	.parse_fw = esp32p4_lp_parse_fw,
	.load = rproc_elf_load_segments,
	.get_boot_addr = rproc_elf_get_boot_addr,
	.sanity_check = rproc_elf_sanity_check,
};

static ssize_t lp_status_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct esp32p4_lp *lp = dev_get_drvdata(dev);
	u32 pwr0 = readl(lp->pmu + PMU_LP_CPU_PWR0);
	u32 wake = readl(lp->pmu + PMU_LP_CPU_PWR2);
	u32 clk_en = 0, rst_en = 0;

	regmap_read(lp->lpperi, LPPERI_CLK_EN, &clk_en);
	regmap_read(lp->lpperi, LPPERI_RESET_EN, &rst_en);

	return sysfs_emit(buf,
		"boot_addr=0x%08x pwr0=0x%08x waiti=%u stall=%u wakeup=0x%08x clk_en=%u rst_en=%u store0=0x%08x store1=0x%08x store2=0x%08x store3=0x%08x\n",
		lp->last_boot_addr, pwr0,
		!!(pwr0 & PMU_LP_CPU_WAITI_RDY),
		!!(pwr0 & PMU_LP_CPU_STALL_RDY),
		wake,
		!!(clk_en & LPPERI_CK_EN_LP_CORE),
		!!(rst_en & LPPERI_RST_EN_LP_CORE),
		readl(lp->lp_sys + LP_SYS_STORE(0)),
		readl(lp->lp_sys + LP_SYS_STORE(1)),
		readl(lp->lp_sys + LP_SYS_STORE(2)),
		readl(lp->lp_sys + LP_SYS_STORE(3)));
}
static DEVICE_ATTR_RO(lp_status);

static ssize_t trigger_lp_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct esp32p4_lp *lp = dev_get_drvdata(dev);

	writel(PMU_HP_TRIGGER_LP, lp->pmu + PMU_HP_LP_CPU_COMM);
	return count;
}
static DEVICE_ATTR_WO(trigger_lp);

static ssize_t store_show(struct device *dev,
			  struct device_attribute *attr, char *buf)
{
	struct esp32p4_lp *lp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "0x%08x 0x%08x 0x%08x 0x%08x\n",
			  readl(lp->lp_sys + LP_SYS_STORE(0)),
			  readl(lp->lp_sys + LP_SYS_STORE(1)),
			  readl(lp->lp_sys + LP_SYS_STORE(2)),
			  readl(lp->lp_sys + LP_SYS_STORE(3)));
}

static ssize_t store_store(struct device *dev,
			   struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct esp32p4_lp *lp = dev_get_drvdata(dev);
	unsigned int idx;
	u32 val;

	if (sscanf(buf, "%u %x", &idx, &val) != 2 || idx > 3)
		return -EINVAL;
	writel(val, lp->lp_sys + LP_SYS_STORE(idx));
	return count;
}
static DEVICE_ATTR_RW(store);

static ssize_t lp_sram_read(struct file *filp, struct kobject *kobj,
			    const struct bin_attribute *attr, char *buf,
			    loff_t off, size_t count)
{
	struct esp32p4_lp *lp = dev_get_drvdata(kobj_to_dev(kobj));

	if (off < 0 || off >= lp->sram_size)
		return 0;
	if (count > lp->sram_size - off)
		count = lp->sram_size - off;
	memcpy_fromio(buf, lp->sram + off, count);
	return count;
}

static ssize_t lp_sram_write(struct file *filp, struct kobject *kobj,
			     const struct bin_attribute *attr, char *buf,
			     loff_t off, size_t count)
{
	struct esp32p4_lp *lp = dev_get_drvdata(kobj_to_dev(kobj));

	if (off < 0 || off >= lp->sram_size)
		return -EINVAL;
	if (count > lp->sram_size - off)
		count = lp->sram_size - off;
	memcpy_toio(lp->sram + off, buf, count);
	wmb();
	return count;
}

static BIN_ATTR_RW(lp_sram, 0);

static struct attribute *esp32p4_lp_attrs[] = {
	&dev_attr_lp_status.attr,
	&dev_attr_trigger_lp.attr,
	&dev_attr_store.attr,
	NULL,
};

static const struct bin_attribute *const esp32p4_lp_bin_attrs[] = {
	&bin_attr_lp_sram,
	NULL,
};

static const struct attribute_group esp32p4_lp_attr_group = {
	.attrs = esp32p4_lp_attrs,
	.bin_attrs = esp32p4_lp_bin_attrs,
};

static int esp32p4_lp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const char *fw_name = "esp32p4-lp.elf";
	struct resource *sram_res, *sys_res, *pmu_res;
	struct esp32p4_lp *lp;
	struct rproc *rproc;
	int ret;

	of_property_read_string(dev->of_node, "firmware-name", &fw_name);

	rproc = devm_rproc_alloc(dev, dev_name(dev), &esp32p4_lp_ops,
				 fw_name, sizeof(*lp));
	if (!rproc)
		return -ENOMEM;

	rproc->has_iommu = false;
	rproc->auto_boot = false;

	lp = rproc->priv;
	lp->dev = dev;
	lp->rproc = rproc;

	sram_res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sram");
	sys_res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "lp-sys");
	pmu_res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "pmu");
	if (!sram_res || !sys_res || !pmu_res)
		return dev_err_probe(dev, -EINVAL, "missing sram/lp-sys/pmu resources\n");

	lp->sram_da = sram_res->start;
	lp->sram_size = resource_size(sram_res);
	lp->sram = devm_ioremap_resource(dev, sram_res);
	if (IS_ERR(lp->sram))
		return PTR_ERR(lp->sram);

	/* Shared apertures with clock, regulator, and PMU drivers. */
	lp->lp_sys = devm_ioremap(dev, sys_res->start, resource_size(sys_res));
	lp->pmu = devm_ioremap(dev, pmu_res->start, resource_size(pmu_res));
	if (!lp->lp_sys || !lp->pmu)
		return -ENOMEM;

	lp->lpperi = syscon_regmap_lookup_by_phandle(dev->of_node, "espressif,lpperi");
	if (IS_ERR(lp->lpperi))
		return dev_err_probe(dev, PTR_ERR(lp->lpperi), "missing espressif,lpperi\n");

	platform_set_drvdata(pdev, lp);
	bin_attr_lp_sram.size = lp->sram_size;
	ret = devm_device_add_group(dev, &esp32p4_lp_attr_group);
	if (ret)
		return ret;

	ret = devm_rproc_add(dev, rproc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add remoteproc\n");

	dev_info(dev, "LP-core remoteproc ready (SRAM 0x%08x, %zu bytes, fw=%s)\n",
		 lp->sram_da, lp->sram_size, fw_name);
	return 0;
}

static const struct of_device_id esp32p4_lp_of_match[] = {
	{ .compatible = "espressif,esp32p4-lp-core" },
	{ }
};
MODULE_DEVICE_TABLE(of, esp32p4_lp_of_match);

static struct platform_driver esp32p4_lp_driver = {
	.probe = esp32p4_lp_probe,
	.driver = {
		.name = "esp32p4-lp",
		.of_match_table = esp32p4_lp_of_match,
	},
};
module_platform_driver(esp32p4_lp_driver);

MODULE_DESCRIPTION("ESP32-P4 LP-core remoteproc firmware driver");
MODULE_LICENSE("GPL");
