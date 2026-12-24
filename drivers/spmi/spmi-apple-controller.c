// SPDX-License-Identifier: GPL-2.0
/*
 * Apple SoC SPMI device driver
 *
 * Copyright The Asahi Linux Contributors
 *
 * Inspired by:
 *		OpenBSD support Copyright (c) 2021 Mark Kettenis <kettenis@openbsd.org>
 *		Correllium support Copyright (C) 2021 Corellium LLC
 *		hisi-spmi-controller.c
 *		spmi-pmic-arb.c Copyright (c) 2021, The Linux Foundation.
 */

#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/irqdomain.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/spinlock.h>
#include <linux/spmi.h>

/* SPMI Controller Registers */
#define SPMI_STATUS_REG 0
#define SPMI_CMD_REG 0x4
#define SPMI_RSP_REG 0x8

/*
 * The devices on the bus raise the interrupts 0 to 255 with a message to the
 * controller. The last word has the events of the controller itself. A flag
 * is set whether its interrupt is enabled or not, and writing a one clears it.
 */
#define SPMI_IRQ_ENABLE_REG(word) (0x20 + 4 * (word))
#define SPMI_IRQ_FLAG_REG(word) (0x60 + 4 * (word))
#define SPMI_IRQ_WORDS 9
#define SPMI_IRQS_PER_WORD 32
#define SPMI_NR_IRQS (SPMI_IRQ_WORDS * SPMI_IRQS_PER_WORD)

#define SPMI_RX_FIFO_EMPTY BIT(24)

#define REG_POLL_INTERVAL_US 10000
#define REG_POLL_TIMEOUT_US (REG_POLL_INTERVAL_US * 5)

struct apple_spmi {
	void __iomem *regs;
	struct irq_domain *irq_domain;
	raw_spinlock_t irq_lock; /* protects the interrupt enable registers */
	int irq;
};

#define poll_reg(spmi, reg, val, cond) \
	readl_poll_timeout((spmi)->regs + (reg), (val), (cond), \
			   REG_POLL_INTERVAL_US, REG_POLL_TIMEOUT_US)

static inline u32 apple_spmi_pack_cmd(u8 opc, u8 sid, u16 saddr, size_t len)
{
	return opc | sid << 8 | saddr << 16 | (len - 1) | (1 << 15);
}

/* Wait for Rx FIFO to have something */
static int apple_spmi_wait_rx_not_empty(struct spmi_controller *ctrl)
{
	struct apple_spmi *spmi = spmi_controller_get_drvdata(ctrl);
	int ret;
	u32 status;

	ret = poll_reg(spmi, SPMI_STATUS_REG, status, !(status & SPMI_RX_FIFO_EMPTY));
	if (ret) {
		dev_err(&ctrl->dev,
			"failed to wait for RX FIFO not empty\n");
		return ret;
	}

	return 0;
}

static int spmi_read_cmd(struct spmi_controller *ctrl, u8 opc, u8 sid,
			 u16 saddr, u8 *buf, size_t len)
{
	struct apple_spmi *spmi = spmi_controller_get_drvdata(ctrl);
	u32 spmi_cmd = apple_spmi_pack_cmd(opc, sid, saddr, len);
	u32 rsp;
	size_t len_read = 0;
	u8 i;
	int ret;

	writel(spmi_cmd, spmi->regs + SPMI_CMD_REG);

	ret = apple_spmi_wait_rx_not_empty(ctrl);
	if (ret)
		return ret;

	/* Discard SPMI reply status */
	readl(spmi->regs + SPMI_RSP_REG);

	/* Read SPMI data reply */
	while (len_read < len) {
		rsp = readl(spmi->regs + SPMI_RSP_REG);
		i = 0;
		while ((len_read < len) && (i < 4)) {
			buf[len_read++] = ((0xff << (8 * i)) & rsp) >> (8 * i);
			i += 1;
		}
	}

	return 0;
}

static int spmi_write_cmd(struct spmi_controller *ctrl, u8 opc, u8 sid,
			  u16 saddr, const u8 *buf, size_t len)
{
	struct apple_spmi *spmi = spmi_controller_get_drvdata(ctrl);
	u32 spmi_cmd = apple_spmi_pack_cmd(opc, sid, saddr, len);
	size_t i = 0, j;
	int ret;

	writel(spmi_cmd, spmi->regs + SPMI_CMD_REG);

	while (i < len) {
		j = 0;
		spmi_cmd = 0;
		while ((j < 4) & (i < len))
			spmi_cmd |= buf[i++] << (j++ * 8);

		writel(spmi_cmd, spmi->regs + SPMI_CMD_REG);
	}

	ret = apple_spmi_wait_rx_not_empty(ctrl);
	if (ret)
		return ret;

	/* Discard */
	readl(spmi->regs + SPMI_RSP_REG);

	return 0;
}

static void apple_spmi_irq_ack(struct irq_data *data)
{
	struct apple_spmi *spmi = irq_data_get_irq_chip_data(data);
	irq_hw_number_t hwirq = irqd_to_hwirq(data);

	writel(BIT(hwirq % SPMI_IRQS_PER_WORD),
	       spmi->regs + SPMI_IRQ_FLAG_REG(hwirq / SPMI_IRQS_PER_WORD));
}

static void apple_spmi_irq_enable(struct irq_data *data, bool enable)
{
	struct apple_spmi *spmi = irq_data_get_irq_chip_data(data);
	irq_hw_number_t hwirq = irqd_to_hwirq(data);
	void __iomem *reg = spmi->regs +
			    SPMI_IRQ_ENABLE_REG(hwirq / SPMI_IRQS_PER_WORD);
	u32 bit = BIT(hwirq % SPMI_IRQS_PER_WORD);
	u32 val;

	guard(raw_spinlock_irqsave)(&spmi->irq_lock);

	val = readl(reg);
	if (enable)
		val |= bit;
	else
		val &= ~bit;
	writel(val, reg);
}

static void apple_spmi_irq_mask(struct irq_data *data)
{
	apple_spmi_irq_enable(data, false);
}

static void apple_spmi_irq_unmask(struct irq_data *data)
{
	apple_spmi_irq_enable(data, true);
}

static const struct irq_chip apple_spmi_irq_chip = {
	.name		= "apple-spmi",
	.irq_ack	= apple_spmi_irq_ack,
	.irq_mask	= apple_spmi_irq_mask,
	.irq_unmask	= apple_spmi_irq_unmask,
	/*
	 * There is nothing to arm for a wakeup: the controller and the
	 * interrupt controller it is chained to stay up in suspend-to-idle.
	 */
	.flags		= IRQCHIP_SKIP_SET_WAKE,
};

static int apple_spmi_irq_map(struct irq_domain *domain, unsigned int virq,
			      irq_hw_number_t hwirq)
{
	/* The flags latch a message, so the interrupts behave like edges. */
	irq_domain_set_info(domain, virq, hwirq, &apple_spmi_irq_chip,
			    domain->host_data, handle_edge_irq, NULL, NULL);
	return 0;
}

static const struct irq_domain_ops apple_spmi_irq_domain_ops = {
	.map	= apple_spmi_irq_map,
	.xlate	= irq_domain_xlate_onecell,
};

static void apple_spmi_irq_handler(struct irq_desc *desc)
{
	struct apple_spmi *spmi = irq_desc_get_handler_data(desc);
	struct irq_chip *chip = irq_desc_get_chip(desc);
	unsigned long pending;
	unsigned int word, bit;

	chained_irq_enter(chip, desc);

	for (word = 0; word < SPMI_IRQ_WORDS; word++) {
		pending = readl(spmi->regs + SPMI_IRQ_ENABLE_REG(word));
		if (!pending)
			continue;

		pending &= readl(spmi->regs + SPMI_IRQ_FLAG_REG(word));
		for_each_set_bit(bit, &pending, SPMI_IRQS_PER_WORD)
			generic_handle_domain_irq(spmi->irq_domain,
						  word * SPMI_IRQS_PER_WORD + bit);
	}

	chained_irq_exit(chip, desc);
}

static void apple_spmi_irq_teardown(void *data)
{
	struct apple_spmi *spmi = data;
	unsigned int hwirq;

	/* The SPMI devices have already been removed. */
	irq_set_chained_handler_and_data(spmi->irq, NULL, NULL);
	synchronize_irq(spmi->irq);
	for (hwirq = 0; hwirq < SPMI_NR_IRQS; hwirq++)
		irq_dispose_mapping(irq_find_mapping(spmi->irq_domain, hwirq));
	irq_domain_remove(spmi->irq_domain);
}

static int apple_spmi_irq_init(struct platform_device *pdev,
			       struct apple_spmi *spmi)
{
	unsigned int word;

	/* Older device trees do not describe the interrupts. */
	if (!device_property_present(&pdev->dev, "interrupt-controller"))
		return 0;

	spmi->irq = platform_get_irq(pdev, 0);
	if (spmi->irq < 0)
		return spmi->irq;

	raw_spin_lock_init(&spmi->irq_lock);

	for (word = 0; word < SPMI_IRQ_WORDS; word++) {
		writel(0, spmi->regs + SPMI_IRQ_ENABLE_REG(word));
		writel(U32_MAX, spmi->regs + SPMI_IRQ_FLAG_REG(word));
	}

	spmi->irq_domain = irq_domain_create_linear(dev_fwnode(&pdev->dev),
						    SPMI_NR_IRQS,
						    &apple_spmi_irq_domain_ops,
						    spmi);
	if (!spmi->irq_domain)
		return -ENOMEM;

	irq_set_chained_handler_and_data(spmi->irq, apple_spmi_irq_handler,
					 spmi);

	return devm_add_action_or_reset(&pdev->dev, apple_spmi_irq_teardown,
					spmi);
}

static int apple_spmi_probe(struct platform_device *pdev)
{
	struct apple_spmi *spmi;
	struct spmi_controller *ctrl;
	int ret;

	ctrl = devm_spmi_controller_alloc(&pdev->dev, sizeof(*spmi));
	if (IS_ERR(ctrl))
		return -ENOMEM;

	spmi = spmi_controller_get_drvdata(ctrl);

	spmi->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(spmi->regs))
		return PTR_ERR(spmi->regs);

	ctrl->dev.of_node = pdev->dev.of_node;

	ctrl->read_cmd = spmi_read_cmd;
	ctrl->write_cmd = spmi_write_cmd;

	/* The devices on the bus need the interrupts, so register them first. */
	ret = apple_spmi_irq_init(pdev, spmi);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to set up the interrupts\n");

	ret = devm_spmi_controller_add(&pdev->dev, ctrl);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "spmi_controller_add failed\n");

	return 0;
}

static const struct of_device_id apple_spmi_match_table[] = {
	{ .compatible = "apple,t8103-spmi", },
	{ .compatible = "apple,spmi", },
	{}
};
MODULE_DEVICE_TABLE(of, apple_spmi_match_table);

static struct platform_driver apple_spmi_driver = {
	.probe		= apple_spmi_probe,
	.driver		= {
		.name	= "apple-spmi",
		.of_match_table = apple_spmi_match_table,
	},
};
module_platform_driver(apple_spmi_driver);

MODULE_AUTHOR("Jean-Francois Bortolotti <jeff@borto.fr>");
MODULE_DESCRIPTION("Apple SoC SPMI driver");
MODULE_LICENSE("GPL");
