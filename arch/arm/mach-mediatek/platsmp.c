// SPDX-License-Identifier: GPL-2.0-only
/*
 * arch/arm/mach-mediatek/platsmp.c
 *
 * Copyright (c) 2014 Mediatek Inc.
 * Author: Shunli Wang <shunli.wang@mediatek.com>
 *         Yingjoe Chen <yingjoe.chen@mediatek.com>
 */
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/sizes.h>
#include <linux/memblock.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/string.h>
#include <linux/threads.h>
#include <asm/proc-fns.h>

#define MTK_MAX_CPU		8
#define MTK_SMP_REG_SIZE	0x1000

struct mtk_smp_boot_info {
	unsigned long smp_base;
	unsigned int jump_reg;
	unsigned int core_keys[MTK_MAX_CPU - 1];
	unsigned int core_regs[MTK_MAX_CPU - 1];
};

static const struct mtk_smp_boot_info mtk_mt8135_tz_boot = {
	0x80002000, 0x3fc,
	{ 0x534c4131, 0x4c415332, 0x41534c33 },
	{ 0x3f8, 0x3f8, 0x3f8 },
};

static const struct mtk_smp_boot_info mtk_mt6572_boot = {
	0x10001400, 0x08,
	{ 0x534c4131 },
	{ 0x0c },
};

static const struct mtk_smp_boot_info mtk_mt6589_boot = {
	0x10002000, 0x34,
	{ 0x534c4131, 0x4c415332, 0x41534c33 },
	{ 0x38, 0x3c, 0x40 },
};

static const struct mtk_smp_boot_info mtk_mt7623_boot = {
	0x10202000, 0x34,
	{ 0x534c4131, 0x4c415332, 0x41534c33 },
	{ 0x38, 0x3c, 0x40 },
};

static const struct of_device_id mtk_tz_smp_boot_infos[] __initconst = {
	{ .compatible   = "mediatek,mt8135", .data = &mtk_mt8135_tz_boot },
	{ .compatible   = "mediatek,mt8127", .data = &mtk_mt8135_tz_boot },
	{ .compatible   = "mediatek,mt2701", .data = &mtk_mt8135_tz_boot },
	{},
};

static const struct of_device_id mtk_smp_boot_infos[] __initconst = {
	{ .compatible   = "mediatek,mt6572", .data = &mtk_mt6572_boot },
	{ .compatible   = "mediatek,mt6582", .data = &mtk_mt7623_boot },
	{ .compatible   = "mediatek,mt6589", .data = &mtk_mt6589_boot },
	{ .compatible   = "mediatek,mt7623", .data = &mtk_mt7623_boot },
	{ .compatible   = "mediatek,mt7629", .data = &mtk_mt7623_boot },
	{},
};

static void __iomem *mtk_smp_base;
static const struct mtk_smp_boot_info *mtk_smp_info;

static int mtk_boot_secondary(unsigned int cpu, struct task_struct *idle)
{
	if (!mtk_smp_base)
		return -EINVAL;

	if (!mtk_smp_info->core_keys[cpu-1])
		return -EINVAL;

	writel_relaxed(mtk_smp_info->core_keys[cpu-1],
		mtk_smp_base + mtk_smp_info->core_regs[cpu-1]);

	arch_send_wakeup_ipi_mask(cpumask_of(cpu));

	return 0;
}

static void __init __mtk_smp_prepare_cpus(unsigned int max_cpus, int trustzone)
{
	int i, num;
	const struct of_device_id *infos;

	if (trustzone) {
		num = ARRAY_SIZE(mtk_tz_smp_boot_infos);
		infos = mtk_tz_smp_boot_infos;
	} else {
		num = ARRAY_SIZE(mtk_smp_boot_infos);
		infos = mtk_smp_boot_infos;
	}

	/* Find smp boot info for this SoC */
	for (i = 0; i < num; i++) {
		if (of_machine_is_compatible(infos[i].compatible)) {
			mtk_smp_info = infos[i].data;
			break;
		}
	}

	if (!mtk_smp_info) {
		pr_err("%s: Device is not supported\n", __func__);
		return;
	}

	if (trustzone) {
		/* smp_base(trustzone-bootinfo) is reserved by device tree */
		mtk_smp_base = phys_to_virt(mtk_smp_info->smp_base);
	} else {
		mtk_smp_base = ioremap(mtk_smp_info->smp_base, MTK_SMP_REG_SIZE);
		if (!mtk_smp_base) {
			pr_err("%s: Can't remap %lx\n", __func__,
				mtk_smp_info->smp_base);
			return;
		}
	}

	/*
	 * write the address of slave startup address into the system-wide
	 * jump register
	 */
	writel_relaxed(__pa_symbol(secondary_startup_arm),
			mtk_smp_base + mtk_smp_info->jump_reg);
}

static void __init mtk_tz_smp_prepare_cpus(unsigned int max_cpus)
{
	__mtk_smp_prepare_cpus(max_cpus, 1);
}

static void __init mtk_smp_prepare_cpus(unsigned int max_cpus)
{
	__mtk_smp_prepare_cpus(max_cpus, 0);
}

static const struct smp_operations mt81xx_tz_smp_ops __initconst = {
	.smp_prepare_cpus = mtk_tz_smp_prepare_cpus,
	.smp_boot_secondary = mtk_boot_secondary,
};
CPU_METHOD_OF_DECLARE(mt81xx_tz_smp, "mediatek,mt81xx-tz-smp", &mt81xx_tz_smp_ops);

static const struct smp_operations mt6589_smp_ops __initconst = {
	.smp_prepare_cpus = mtk_smp_prepare_cpus,
	.smp_boot_secondary = mtk_boot_secondary,
};
CPU_METHOD_OF_DECLARE(mt6589_smp, "mediatek,mt6589-smp", &mt6589_smp_ops);

/*
 * MT8127 started without secure-world firmware (straight from its preloader):
 * the secondary cores are powered, but have left the boot ROM's wait for an
 * entry address on whatever stale value its SRAM word held. Reset the core
 * through the SPM (the vendor kernel's spm_mtcmos_ctrl_cpuN registers) with
 * its reset vector (INFRACFG_AO BOOT_ADDR) and the boot ROM's word both
 * pointing at the kernel.
 */
#define MT8127_BOOT_ADDR		0x10001800
#define MT8127_ROM_ENTRY		0x00102658
#define MT8127_SPM_BASE			0x10006000
#define MT8127_SPM_POWERON_CONFIG_SET	0x000
#define MT8127_SPM_FC_PWR_CON(cpu)	(0x218 + ((cpu) - 1) * 4)
#define MT8127_SPM_PROJECT_CODE		0xb16

#define PWR_RST_B		BIT(0)

static void __iomem *mt8127_spm;
static void __iomem *mt8127_boot_addr;
static void __iomem *mt8127_rom_entry;

static void mt8127_spm_rmw(unsigned int reg, u32 clear, u32 set)
{
	void __iomem *addr = mt8127_spm + reg;

	writel((readl(addr) & ~clear) | set, addr);
}

static int mt8127_boot_secondary(unsigned int cpu, struct task_struct *idle)
{
	unsigned int con = MT8127_SPM_FC_PWR_CON(cpu);
	u32 entry = __pa_symbol(secondary_startup_arm);

	if (!mt8127_spm || !mt8127_boot_addr || !mt8127_rom_entry ||
	    cpu < 1 || cpu > 3)
		return -EINVAL;

	/*
	 * Out of reset the core starts at BOOT_ADDR, or in the boot ROM,
	 * which waits for this word to turn from zero to an address.
	 */
	writel(entry, mt8127_boot_addr);
	writel(0, mt8127_rom_entry);
	writel((MT8127_SPM_PROJECT_CODE << 16) | BIT(0),
	       mt8127_spm + MT8127_SPM_POWERON_CONFIG_SET);

	/* Reset the powered core: it runs no kernel code. */
	mt8127_spm_rmw(con, PWR_RST_B, 0);
	udelay(10);
	mt8127_spm_rmw(con, 0, PWR_RST_B);
	udelay(100);

	writel(entry, mt8127_rom_entry);
	dsb_sev();

	return 0;
}

static void __init mt8127_smp_prepare_cpus(unsigned int max_cpus)
{
	mt8127_spm = ioremap(MT8127_SPM_BASE, SZ_4K);
	mt8127_boot_addr = ioremap(MT8127_BOOT_ADDR, 4);
	mt8127_rom_entry = ioremap(MT8127_ROM_ENTRY, 4);
	if (!mt8127_spm || !mt8127_boot_addr || !mt8127_rom_entry)
		pr_err("%s: can't map the SPM or BOOT_ADDR\n", __func__);
}

#ifdef CONFIG_HOTPLUG_CPU
/* A core taken offline waits; bringing it online resets it. */
static void mt8127_cpu_die(unsigned int cpu)
{
	for (;;)
		cpu_do_idle();
}

static int mt8127_cpu_kill(unsigned int cpu)
{
	return 1;
}
#endif

static const struct smp_operations mt8127_smp_ops __initconst = {
	.smp_prepare_cpus = mt8127_smp_prepare_cpus,
	.smp_boot_secondary = mt8127_boot_secondary,
#ifdef CONFIG_HOTPLUG_CPU
	.cpu_die = mt8127_cpu_die,
	.cpu_kill = mt8127_cpu_kill,
#endif
};
CPU_METHOD_OF_DECLARE(mt8127_smp, "mediatek,mt8127-smp", &mt8127_smp_ops);
