// SPDX-License-Identifier: GPL-2.0-only
/*
 * Memory cache of the A7 to A11 memory controllers (MCC).
 *
 * The boot loader hands over with the cache's ways powered but the cache off.
 * iOS turns it on when its memory cache driver starts, with everything else
 * running, and off again before a sleep or a restart. The tables below are
 * those two sequences, read from iOS 12.5.7 (A7), 15.8 (A8 to A10) and
 * 16.7 (A11), with the values of the first mode in the ADT's config-data.
 * The A9X and A10X have no memory cache.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#define MCC_CTRL_ENABLE		BIT(0)

#define MCC_WAYS		GENMASK(4, 0)
#define MCC_WAYS_ALL		16

#define MCC_STATUS_TAG_WAYS	GENMASK(9, 5)
#define MCC_STATUS_DATA_WAYS	GENMASK(25, 21)

#define MCC_TIMEOUT_US		100000

enum mcc_op_type {
	MCC_UPDATE,	/* clear bits, then set bits */
	MCC_FILL,	/* the same for count registers, reg apart, from reg on */
	MCC_POWER,	/* as MCC_UPDATE, setting the board's apple,power-config */
	MCC_WAIT,	/* until the bits in clear read as set */
};

struct mcc_op {
	enum mcc_op_type type;
	u32 reg;
	u32 clear;
	u32 set;
	unsigned int count;
};

#define OP_UPDATE(r, c, s)	{ .type = MCC_UPDATE, .reg = (r), .clear = (c), .set = (s) }
#define OP_WRITE(r, v)		OP_UPDATE(r, ~0U, v)
#define OP_FILL(r, n, c, s)	{ .type = MCC_FILL, .reg = (r), .clear = (c), .set = (s), \
				  .count = (n) }
#define OP_POWER(r, c)		{ .type = MCC_POWER, .reg = (r), .clear = (c) }
#define OP_WAIT(r, m, v)	{ .type = MCC_WAIT, .reg = (r), .clear = (m), .set = (v) }
#define OP_WAIT_WAYS(r, n)	OP_WAIT(r, MCC_STATUS_TAG_WAYS | MCC_STATUS_DATA_WAYS, \
					FIELD_PREP_CONST(MCC_STATUS_TAG_WAYS, n) | \
					FIELD_PREP_CONST(MCC_STATUS_DATA_WAYS, n))

struct apple_mcc_info {
	u32 ctrl;
	const struct mcc_op *on;
	const struct mcc_op *off;
	unsigned int num_on;
	unsigned int num_off;
	bool has_power_config;
};

struct apple_mcc {
	struct device *dev;
	void __iomem *base;
	const struct apple_mcc_info *info;
	u32 power_config;
};

static const struct mcc_op s5l8960x_on[] = {
	OP_WRITE(0x850, 0x1110),
	OP_WRITE(0x838, 0x08008ca0),
	OP_UPDATE(0x83c, GENMASK(9, 0), 0x1e),
	OP_UPDATE(0x830, MCC_WAYS, MCC_WAYS_ALL),
	OP_WAIT_WAYS(0x834, MCC_WAYS_ALL),
	OP_UPDATE(0x800, 0, MCC_CTRL_ENABLE),
	OP_UPDATE(0x830, BIT(8), 0),
	OP_UPDATE(0x10, 0, 0x101),
	OP_UPDATE(0x800, 0xf0, 0x90),
	OP_UPDATE(0x83c, 0, BIT(15)),
	OP_WRITE(0x854, 0x020028b1),
	OP_UPDATE(0x870, 0, BIT(31)),
	OP_WRITE(0x884, 0x2030),
	OP_WRITE(0x888, 0x080c),
	OP_WRITE(0x88c, 0x080c),
	OP_FILL(0x1000, 12, ~0U, 0),
	OP_WRITE(0xd000, 0x66),
	OP_WRITE(0xe000, 0x61),
	OP_WRITE(0xf000, 0x60),
};

static const struct mcc_op s5l8960x_off[] = {
	OP_UPDATE(0x830, MCC_WAYS, BIT(8)),
	OP_WAIT_WAYS(0x834, 0),
	OP_UPDATE(0x800, MCC_CTRL_ENABLE, 0),
};

static const struct mcc_op t7000_on[] = {
	OP_UPDATE(0x780, BIT(1), 0),
	OP_WRITE(0x7c4, 0x1110),
	OP_WRITE(0x79c, 0x95f),
	OP_WRITE(0x7a0, 0x0a000a01),
	OP_UPDATE(0x7a4, GENMASK(16, 0), 1000),
	OP_UPDATE(0x7a8, GENMASK(21, 0), 100000),
	OP_WRITE(0x7ac, 100),
	OP_WRITE(0x884, 0x55),
	OP_UPDATE(0x794, MCC_WAYS, MCC_WAYS_ALL),
	OP_WAIT_WAYS(0x798, MCC_WAYS_ALL),
	OP_UPDATE(0x780, 0, MCC_CTRL_ENABLE),
	OP_UPDATE(0x794, BIT(8), 0),
	OP_UPDATE(0x100010, 0, 0x101),
	OP_UPDATE(0x780, 0xe0, 0x290),
	OP_WRITE(0x7c8, 0x020028b1),
	OP_UPDATE(0x7d4, 0, BIT(31)),
	OP_WRITE(0x7d8, 0x6d686761),
	OP_WRITE(0x804, 0x2030),
	OP_WRITE(0x808, 0x080c),
	OP_WRITE(0x80c, 0x080c),
	OP_POWER(0x880, ~0U),
	OP_FILL(0x1000, 11, 0x7f, 0),
	OP_UPDATE(0xc000, 0x7f, 0xc0),
	OP_UPDATE(0xd000, 0x7f, 0x68),
	OP_UPDATE(0xe000, 0x7f, 0x61),
	OP_UPDATE(0xf000, 0x7f, 0x60),
};

static const struct mcc_op t7000_off[] = {
	OP_UPDATE(0x794, MCC_WAYS, 0),
	OP_WAIT_WAYS(0x798, 0),
	OP_UPDATE(0x780, MCC_CTRL_ENABLE, 0),
};

static const struct mcc_op s8000_on[] = {
	OP_UPDATE(0x780, BIT(1), 0),
	OP_WRITE(0x7c8, 0x1110),
	OP_WRITE(0x884, 0x55),
	OP_UPDATE(0x798, MCC_WAYS, MCC_WAYS_ALL),
	OP_WAIT_WAYS(0x79c, MCC_WAYS_ALL),
	OP_UPDATE(0x780, 0, MCC_CTRL_ENABLE),
	OP_UPDATE(0x780, 0, BIT(16)),
	OP_UPDATE(0x798, 0, BIT(8)),
	OP_UPDATE(0x4, BIT(0), 0),
	OP_UPDATE(0x8, BIT(29), BIT(28)),
	OP_UPDATE(0x100, 0x000f0700, 0),
	OP_UPDATE(0x104, 0x001f001f, 0x00180018),
	OP_UPDATE(0x108, 0x1f1f, 0x1416),
	OP_UPDATE(0x780, 0xe0, 0x290),
	OP_UPDATE(0x7a0, GENMASK(11, 0), 0x95f),
	OP_UPDATE(0x7a4, 0x7f00ff1f, 0x0a000a01),
	OP_UPDATE(0x7a8, GENMASK(16, 0), BIT(25) | 1000),
	OP_UPDATE(0x7ac, GENMASK(21, 0), BIT(25) | 100000),
	OP_UPDATE(0x7b0, GENMASK(13, 0), 100),
	OP_UPDATE(0x7cc, GENMASK(31, 4), 0x020028b1),
	OP_UPDATE(0x7d0, 0x1f1f, 0x0c0e),
	OP_UPDATE(0x7d4, 0x1f1f, 0x1012),
	OP_UPDATE(0x7d8, 0, BIT(31)),
	OP_UPDATE(0x800, 0x13f, 0),
	OP_UPDATE(0x804, 0x3f3f, 0x2030),
	OP_UPDATE(0x808, 0x0f0f, 0x080c),
	OP_UPDATE(0x80c, 0x1f1f, 0x080c),
	OP_POWER(0x880, BIT(2) | BIT(0)),
	OP_FILL(0x4000, 11, 0x7f, 0),
	OP_UPDATE(0x30000, 0x3f, 0xc0),
	OP_UPDATE(0x34000, 0x1f, 0x64),
	OP_UPDATE(0x38000, 0x1f, 0x68),
	OP_UPDATE(0x3c000, 0x1f, 0x60),
};

static const struct mcc_op s8000_off[] = {
	OP_UPDATE(0x20, 0, BIT(0)),
	OP_UPDATE(0x648, GENMASK(30, 28), 0x30000000),
	OP_UPDATE(0x64c, GENMASK(30, 28), 0x30000000),
	OP_WAIT(0x650, GENMASK(24, 16), 0),
	OP_WAIT(0x65c, GENMASK(24, 16), 0),
	OP_UPDATE(0x798, MCC_WAYS, 0),
	OP_WAIT_WAYS(0x79c, 0),
	OP_UPDATE(0x20, BIT(0), 0),
	OP_UPDATE(0x780, MCC_CTRL_ENABLE, 0),
};

static const struct mcc_op t8010_on[] = {
	OP_UPDATE(0x7c8, 0, 0x1010),
	OP_UPDATE(0x780, 0, MCC_CTRL_ENABLE),
	OP_UPDATE(0x798, MCC_WAYS, BIT(8) | MCC_WAYS_ALL),
	OP_UPDATE(0x4, 0, BIT(0)),
	OP_UPDATE(0x8, 0, BIT(29) | BIT(28)),
	OP_UPDATE(0x780, 0xe0, 0x90),
	OP_UPDATE(0x20, 0, BIT(8)),
	OP_UPDATE(0x798, BIT(24), 0),
	OP_UPDATE(0x7d8, 0, BIT(31)),
	OP_UPDATE(0x804, 0x3f3f, 0x2030),
	OP_UPDATE(0x808, 0x0f0f, 0x080c),
	OP_UPDATE(0x80c, 0x1f1f, 0x080c),
	OP_FILL(0x4000, 11, 0x7f, 0),
	OP_UPDATE(0x30000, 0xff, 0xc0),
	OP_UPDATE(0x34000, 0x0f, 0),
	OP_UPDATE(0x38000, 0x0f, 0),
	OP_UPDATE(0x3c000, 0x7f, 0x60),
	OP_WAIT_WAYS(0x79c, MCC_WAYS_ALL),
};

static const struct mcc_op t8015_on[] = {
	OP_UPDATE(0x7c8, 0, 0x1010),
	OP_UPDATE(0x780, 0, MCC_CTRL_ENABLE),
	OP_UPDATE(0x798, MCC_WAYS, BIT(8) | MCC_WAYS_ALL),
	OP_UPDATE(0x4, 0, BIT(0)),
	OP_UPDATE(0x8, 0, BIT(29) | BIT(28)),
	OP_UPDATE(0x20, BIT(0), BIT(8)),
	OP_UPDATE(0x114, 0xffff, 0x1008),
	OP_UPDATE(0x780, 0xe0, 0x290),
	OP_UPDATE(0x798, BIT(24), 0),
	OP_UPDATE(0x7d8, 0, BIT(31)),
	OP_UPDATE(0x804, 0x3f3f, 0x2030),
	OP_UPDATE(0x808, 0x0f0f, 0x080c),
	OP_UPDATE(0x80c, 0x1f1f, 0x080c),
	OP_UPDATE(0x81c, 0x7f7f, 0x0402),
	OP_FILL(0x4000, 11, 0x7f, 0),
	OP_UPDATE(0x30000, 0xff, 0xc0),
	OP_UPDATE(0x34000, 0x0f, 0),
	OP_UPDATE(0x38000, 0x0f, 0),
	OP_UPDATE(0x3c000, 0x0f, 0x40),
	OP_WAIT_WAYS(0x79c, MCC_WAYS_ALL),
};

/* The A10 and the A11. */
static const struct mcc_op t8010_off[] = {
	OP_UPDATE(0x798, MCC_WAYS, 0),
	OP_WAIT_WAYS(0x79c, 0),
	OP_UPDATE(0x780, MCC_CTRL_ENABLE, 0),
};

#define MCC_OPS(_on, _off) \
	.on = (_on), .num_on = ARRAY_SIZE(_on), .off = (_off), .num_off = ARRAY_SIZE(_off)

static const struct apple_mcc_info s5l8960x_info = {
	.ctrl = 0x800,
	MCC_OPS(s5l8960x_on, s5l8960x_off),
};

static const struct apple_mcc_info t7000_info = {
	.ctrl = 0x780,
	MCC_OPS(t7000_on, t7000_off),
	.has_power_config = true,
};

static const struct apple_mcc_info s8000_info = {
	.ctrl = 0x780,
	MCC_OPS(s8000_on, s8000_off),
	.has_power_config = true,
};

static const struct apple_mcc_info t8010_info = {
	.ctrl = 0x780,
	MCC_OPS(t8010_on, t8010_off),
};

static const struct apple_mcc_info t8015_info = {
	.ctrl = 0x780,
	MCC_OPS(t8015_on, t8010_off),
};

static void apple_mcc_update(struct apple_mcc *mcc, u32 reg, u32 clear, u32 set)
{
	u32 val = 0;

	if (clear != ~0U)
		val = readl(mcc->base + reg) & ~clear;
	writel(val | set, mcc->base + reg);
}

static int apple_mcc_run(struct apple_mcc *mcc, const struct mcc_op *ops, unsigned int num)
{
	const struct mcc_op *op;
	unsigned int i;
	u32 val;
	int ret;

	for (op = ops; op < ops + num; op++) {
		switch (op->type) {
		case MCC_UPDATE:
			apple_mcc_update(mcc, op->reg, op->clear, op->set);
			break;
		case MCC_FILL:
			for (i = 1; i <= op->count; i++)
				apple_mcc_update(mcc, i * op->reg, op->clear, op->set);
			break;
		case MCC_POWER:
			apple_mcc_update(mcc, op->reg, op->clear, mcc->power_config);
			break;
		case MCC_WAIT:
			ret = readl_poll_timeout_atomic(mcc->base + op->reg, val,
							(val & op->clear) == op->set,
							10, MCC_TIMEOUT_US);
			if (ret) {
				dev_err(mcc->dev, "%#x reads %#x, want %#x in %#x\n",
					op->reg, val, op->set, op->clear);
				return ret;
			}
			break;
		}
	}

	return 0;
}

static int apple_mcc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_mcc *mcc;
	int ret;

	mcc = devm_kzalloc(dev, sizeof(*mcc), GFP_KERNEL);
	if (!mcc)
		return -ENOMEM;

	mcc->dev = dev;
	mcc->info = of_device_get_match_data(dev);
	mcc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mcc->base))
		return PTR_ERR(mcc->base);

	if (mcc->info->has_power_config) {
		ret = of_property_read_u32(dev->of_node, "apple,power-config", &mcc->power_config);
		if (ret)
			return dev_err_probe(dev, ret, "no apple,power-config\n");
	}

	platform_set_drvdata(pdev, mcc);

	if (readl(mcc->base + mcc->info->ctrl) & MCC_CTRL_ENABLE) {
		dev_info(dev, "memory cache was already on\n");
		return 0;
	}

	ret = apple_mcc_run(mcc, mcc->info->on, mcc->info->num_on);
	if (ret)
		return ret;

	dev_info(dev, "memory cache on\n");
	return 0;
}

static void apple_mcc_shutdown(struct platform_device *pdev)
{
	struct apple_mcc *mcc = platform_get_drvdata(pdev);

	apple_mcc_run(mcc, mcc->info->off, mcc->info->num_off);
}

static const struct of_device_id apple_mcc_of_match[] = {
	{ .compatible = "apple,s5l8960x-mcc", .data = &s5l8960x_info },
	{ .compatible = "apple,t7000-mcc", .data = &t7000_info },
	{ .compatible = "apple,s8000-mcc", .data = &s8000_info },
	{ .compatible = "apple,t8010-mcc", .data = &t8010_info },
	{ .compatible = "apple,t8015-mcc", .data = &t8015_info },
	{ }
};

static struct platform_driver apple_mcc_driver = {
	.probe = apple_mcc_probe,
	.shutdown = apple_mcc_shutdown,
	.driver = {
		.name = "apple-mcc-s5l8960x",
		.of_match_table = apple_mcc_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(apple_mcc_driver);
