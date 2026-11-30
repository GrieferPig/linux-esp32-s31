// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple AOP-SMC link
 *
 * From the A12 on, the AOP and the SMC talk to each other directly, through a
 * pair of rings in memory with a doorbell register in each direction. The
 * application processor only sets the link up: the AOP's "smc-control"
 * service gets both rings and doorbells as property 0xd1 and is enabled with
 * property 0xd0, and the SMC gets the same as key AOPc and is enabled with
 * key AOPe. Until the SMC reports the link ready, the AOP firmware queues its
 * SMC requests; the first one (the speaker amplifier's, at startup) arms a
 * 60 s timer after which the firmware stops with "SMC-AOP Link failed to be
 * ready in time".
 *
 * On iOS, iBoot reserves the rings at the end of the AOP's SRAM
 * (smc-shared-region-base/-size in the AOP nub), the AOP sends on the first
 * half and receives on the second.
 */

#include <linux/io.h>
#include <linux/mfd/macsmc.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/soc/apple/aop.h>
#include <linux/unaligned.h>

#define AOP_SMC_PROP_ENABLE		0xd0
#define AOP_SMC_PROP_CONFIG		0xd1
#define AOP_SMC_CONFIG_SIZE		0x48

#define AOP_SMC_KEY_SIZE		64

struct apple_aop_smc_doorbell {
	u64 reg;
	u32 value;
	u32 irq;
};

struct apple_aop_smc {
	const struct apple_aop_service *service;
	struct apple_smc *smc;
	struct device *smc_dev;
	u64 region;
	u32 region_size;
	struct apple_aop_smc_doorbell to_smc;
	struct apple_aop_smc_doorbell to_aop;
};

static int apple_aop_smc_read_doorbell(struct device *dev, const char *name,
				       struct apple_aop_smc_doorbell *db)
{
	u32 cells[4];
	int ret;

	ret = of_property_read_u32_array(dev->of_node, name, cells, ARRAY_SIZE(cells));
	if (ret)
		return dev_err_probe(dev, ret, "no %s\n", name);
	db->reg = (u64)cells[0] << 32 | cells[1];
	db->value = cells[2];
	db->irq = cells[3];
	return 0;
}

/* The AOP's view: its own doorbell and interrupt, the SMC's doorbell, both rings */
static int apple_aop_smc_configure_aop(struct apple_aop_smc *link)
{
	u32 half = link->region_size / 2;
	u8 cfg[AOP_SMC_CONFIG_SIZE] = {};

	put_unaligned_le64(link->to_smc.reg, cfg + 0x08);
	put_unaligned_le32(link->to_smc.value, cfg + 0x10);
	put_unaligned_le64(link->region, cfg + 0x18);
	put_unaligned_le32(half, cfg + 0x20);
	put_unaligned_le64(link->to_aop.reg, cfg + 0x28);
	put_unaligned_le32(link->to_aop.value, cfg + 0x30);
	put_unaligned_le32(link->to_aop.irq, cfg + 0x34);
	put_unaligned_le64(link->region + half, cfg + 0x38);
	put_unaligned_le32(half, cfg + 0x40);

	return apple_aop_set_property(link->service, AOP_SMC_PROP_CONFIG, cfg, sizeof(cfg));
}

/* The SMC's view, as AppleSMC writes it: the AOP's sending side first */
static int apple_aop_smc_configure_smc(struct apple_aop_smc *link)
{
	u32 half = link->region_size / 2;
	u8 key[AOP_SMC_KEY_SIZE];
	int ret;

	ret = apple_smc_read(link->smc, SMC_KEY(AOPc), key, sizeof(key));
	if (ret < 0)
		return ret;

	put_unaligned_le64(link->to_smc.reg, key + 0x04);
	put_unaligned_le32(link->to_smc.value, key + 0x0c);
	put_unaligned_le32(link->to_smc.irq, key + 0x10);
	put_unaligned_le32(half, key + 0x14);
	put_unaligned_le64(link->to_aop.reg, key + 0x18);
	put_unaligned_le32(link->to_aop.value, key + 0x20);
	put_unaligned_le32(link->to_aop.irq, key + 0x24);
	put_unaligned_le32(half, key + 0x28);
	put_unaligned_le64(link->region, key + 0x30);
	put_unaligned_le64(link->region_size, key + 0x38);

	ret = apple_smc_write(link->smc, SMC_KEY(AOPc), key, sizeof(key));
	return ret < 0 ? ret : 0;
}

static void apple_aop_smc_disable(void *data)
{
	struct apple_aop_smc *link = data;
	u8 off = 0;

	apple_smc_write(link->smc, SMC_KEY(AOPe), &off, sizeof(off));
	apple_aop_set_property(link->service, AOP_SMC_PROP_ENABLE, &off, sizeof(off));
}

static void apple_aop_smc_put_smc(void *data)
{
	put_device(data);
}

static int apple_aop_smc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_aop_smc *link;
	struct platform_device *smc_pdev;
	struct device_node *np;
	void __iomem *rings;
	u64 region[2];
	u8 on = 1;
	int ret;

	link = devm_kzalloc(dev, sizeof(*link), GFP_KERNEL);
	if (!link)
		return -ENOMEM;
	link->service = dev_get_platdata(dev);
	if (!link->service)
		return -EINVAL;

	ret = of_property_read_u64_array(dev->of_node, "apple,shared-region", region, 2);
	if (ret)
		return dev_err_probe(dev, ret, "no apple,shared-region\n");
	if (!region[1] || region[1] > U32_MAX || region[1] % 2)
		return dev_err_probe(dev, -EINVAL, "invalid apple,shared-region\n");
	link->region = region[0];
	link->region_size = region[1];

	ret = apple_aop_smc_read_doorbell(dev, "apple,smc-doorbell", &link->to_smc);
	if (!ret)
		ret = apple_aop_smc_read_doorbell(dev, "apple,aop-doorbell", &link->to_aop);
	if (ret)
		return ret;

	np = of_parse_phandle(dev->of_node, "apple,smc", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "no apple,smc\n");
	smc_pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!smc_pdev)
		return -EPROBE_DEFER;
	ret = devm_add_action_or_reset(dev, apple_aop_smc_put_smc, &smc_pdev->dev);
	if (ret)
		return ret;
	link->smc = platform_get_drvdata(smc_pdev);
	if (!link->smc)
		return -EPROBE_DEFER;

	/* The firmware takes property 0xd1 once per start; from here on, no retry */
	rings = ioremap_np(link->region, link->region_size);
	if (!rings)
		return -ENOMEM;
	memset_io(rings, 0, link->region_size);
	iounmap(rings);

	ret = apple_aop_smc_configure_aop(link);
	if (ret)
		return dev_err_probe(dev, ret, "failed to configure the AOP's side\n");
	ret = apple_aop_smc_configure_smc(link);
	if (ret)
		return dev_err_probe(dev, ret, "failed to configure the SMC's side\n");

	ret = apple_aop_set_property(link->service, AOP_SMC_PROP_ENABLE, &on, sizeof(on));
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable the AOP's side\n");
	ret = apple_smc_write(link->smc, SMC_KEY(AOPe), &on, sizeof(on));
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to enable the SMC's side\n");

	return devm_add_action_or_reset(dev, apple_aop_smc_disable, link);
}

static const struct of_device_id apple_aop_smc_of_match[] = {
	{ .compatible = "apple,t8020-aop-smc-control" },
	{}
};
MODULE_DEVICE_TABLE(of, apple_aop_smc_of_match);

static struct platform_driver apple_aop_smc_driver = {
	.driver = {
		.name = "apple-aop-smc-control",
		.of_match_table = apple_aop_smc_of_match,
		/* A second configuration would stop the AOP firmware */
		.suppress_bind_attrs = true,
	},
	.probe = apple_aop_smc_probe,
};
module_platform_driver(apple_aop_smc_driver);

MODULE_DESCRIPTION("Apple AOP-SMC link");
MODULE_LICENSE("Dual MIT/GPL");
