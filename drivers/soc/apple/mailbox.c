// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple mailbox driver
 *
 * Copyright The Asahi Linux Contributors
 *
 * This driver adds support for the mailbox variants called ASC and M3 by Apple,
 * found in Apple SoCs such as the M1, and the older A7 IOP variant (AppleA7IOP
 * V2) found in A9/A10 SoCs. ASC and M3 consist of two FIFOs used to exchange
 * 64+32 bit messages between the main CPU and a co-processor. The A7 IOP
 * variant moves a single 64-bit word, with the endpoint in its top byte.
 * Various coprocessors implement different IPC protocols based on these simple
 * messages and shared memory buffers.
 *
 * Both the main CPU and the co-processor see the same set of registers but
 * the first FIFO (A2I) is always used to transfer messages from the application
 * processor (us) to the I/O processor and the second one (I2A) for the
 * other direction.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include "mailbox.h"

#define APPLE_AKF_MBOX_IRQ_MASK		0x0
#define APPLE_AKF_MBOX_IRQ_ENABLE	0x4

#define APPLE_AKF_MBOX_IRQ_A2I_EMPTY BIT(0)
#define APPLE_AKF_MBOX_IRQ_A2I_NOT_EMPTY BIT(4)
#define APPLE_AKF_MBOX_IRQ_I2A_EMPTY BIT(8)
#define APPLE_AKF_MBOX_IRQ_I2A_NOT_EMPTY BIT(12)

#define APPLE_AKF_MBOX_CONTROL_ENABLE	BIT(0)
#define APPLE_AKF_MBOX_CONTROL_FULL	BIT(16)
#define APPLE_AKF_MBOX_CONTROL_EMPTY	BIT(17)

#define APPLE_AKF_MBOX_A2I_CONTROL	0x8
#define APPLE_AKF_MBOX_A2I_SEND0	0x10
#define APPLE_AKF_MBOX_A2I_SEND1	0x14
#define APPLE_AKF_MBOX_A2I_RECV0	0x18
#define APPLE_AKF_MBOX_A2I_RECV1	0x1c

#define APPLE_AKF_MBOX_I2A_CONTROL	0x20
#define APPLE_AKF_MBOX_I2A_SEND0	0x30
#define APPLE_AKF_MBOX_I2A_SEND1	0x34
#define APPLE_AKF_MBOX_I2A_RECV0	0x38
#define APPLE_AKF_MBOX_I2A_RECV1	0x3c

#define APPLE_ASC_MBOX_CONTROL_FULL BIT(16)
#define APPLE_ASC_MBOX_CONTROL_EMPTY BIT(17)

#define APPLE_ASC_MBOX_A2I_CONTROL 0x110
#define APPLE_ASC_MBOX_A2I_SEND0 0x800
#define APPLE_ASC_MBOX_A2I_SEND1 0x808
#define APPLE_ASC_MBOX_A2I_RECV0 0x810
#define APPLE_ASC_MBOX_A2I_RECV1 0x818

#define APPLE_ASC_MBOX_I2A_CONTROL 0x114
#define APPLE_ASC_MBOX_I2A_SEND0 0x820
#define APPLE_ASC_MBOX_I2A_SEND1 0x828
#define APPLE_ASC_MBOX_I2A_RECV0 0x830
#define APPLE_ASC_MBOX_I2A_RECV1 0x838

#define APPLE_T8015_MBOX_A2I_CONTROL	0x108
#define APPLE_T8015_MBOX_I2A_CONTROL	0x10c

#define APPLE_M3_MBOX_CONTROL_FULL BIT(16)
#define APPLE_M3_MBOX_CONTROL_EMPTY BIT(17)

#define APPLE_M3_MBOX_A2I_CONTROL 0x50
#define APPLE_M3_MBOX_A2I_SEND0 0x60
#define APPLE_M3_MBOX_A2I_SEND1 0x68
#define APPLE_M3_MBOX_A2I_RECV0 0x70
#define APPLE_M3_MBOX_A2I_RECV1 0x78

#define APPLE_M3_MBOX_I2A_CONTROL 0x80
#define APPLE_M3_MBOX_I2A_SEND0 0x90
#define APPLE_M3_MBOX_I2A_SEND1 0x98
#define APPLE_M3_MBOX_I2A_RECV0 0xa0
#define APPLE_M3_MBOX_I2A_RECV1 0xa8

#define APPLE_M3_MBOX_IRQ_ENABLE 0x48
#define APPLE_M3_MBOX_IRQ_ACK 0x4c
#define APPLE_M3_MBOX_IRQ_A2I_EMPTY BIT(0)
#define APPLE_M3_MBOX_IRQ_A2I_NOT_EMPTY BIT(1)
#define APPLE_M3_MBOX_IRQ_I2A_EMPTY BIT(2)
#define APPLE_M3_MBOX_IRQ_I2A_NOT_EMPTY BIT(3)

/*
 * A7 IOP mailbox. Its interrupts are masked through a set/clear register pair
 * and each FIFO has to be enabled in its control register.
 */
#define APPLE_A7IOP_MBOX_IRQ_MASK_SET 0x00
#define APPLE_A7IOP_MBOX_IRQ_MASK_CLEAR 0x04
#define APPLE_A7IOP_MBOX_IRQ_A2I_EMPTY BIT(0)
#define APPLE_A7IOP_MBOX_IRQ_A2I_NOT_EMPTY BIT(4)
#define APPLE_A7IOP_MBOX_IRQ_I2A_EMPTY BIT(8)
#define APPLE_A7IOP_MBOX_IRQ_I2A_NOT_EMPTY BIT(12)
#define APPLE_A7IOP_MBOX_IRQ_ALL                                          \
	(APPLE_A7IOP_MBOX_IRQ_A2I_EMPTY | APPLE_A7IOP_MBOX_IRQ_A2I_NOT_EMPTY | \
	 APPLE_A7IOP_MBOX_IRQ_I2A_EMPTY | APPLE_A7IOP_MBOX_IRQ_I2A_NOT_EMPTY)
#define APPLE_A7IOP_MBOX_A2I_CONTROL 0x08
#define APPLE_A7IOP_MBOX_A2I_SEND 0x10
#define APPLE_A7IOP_MBOX_I2A_CONTROL 0x20
#define APPLE_A7IOP_MBOX_I2A_RECV 0x38
#define APPLE_A7IOP_MBOX_CONTROL_ENABLE BIT(0)
#define APPLE_A7IOP_MBOX_CONTROL_FULL BIT(16)
#define APPLE_A7IOP_MBOX_CONTROL_EMPTY BIT(17)
#define APPLE_A7IOP_MBOX_MSG_ENDPOINT GENMASK_ULL(63, 56)
#define APPLE_A7IOP_MBOX_MSG_PAYLOAD GENMASK_ULL(55, 0)

#define APPLE_MBOX_MSG1_OUTCNT GENMASK(56, 52)
#define APPLE_MBOX_MSG1_INCNT GENMASK(51, 48)
#define APPLE_MBOX_MSG1_OUTPTR GENMASK(47, 44)
#define APPLE_MBOX_MSG1_INPTR GENMASK(43, 40)
#define APPLE_MBOX_MSG1_MSG GENMASK(31, 0)

#define APPLE_MBOX_TX_TIMEOUT 500

enum irq_control_type {
	APPLE_MBOX_IRQ_CTL_NONE = 0,
	APPLE_MBOX_IRQ_CTL_ACK,
	APPLE_MBOX_IRQ_CTL_MASK,
};

struct apple_mbox_hw {
	unsigned int control_full;
	unsigned int control_empty;
	unsigned int control_enable;

	bool is_96bit;
	unsigned int a2i_control;
	unsigned int a2i_send0;
	unsigned int a2i_send1;

	unsigned int i2a_control;
	unsigned int i2a_recv0;
	unsigned int i2a_recv1;

	/* One 64-bit word per message, endpoint (msg1) in bits 63:56 */
	bool packed_endpoint;
	/* FIFOs must be enabled through APPLE_A7IOP_MBOX_CONTROL_ENABLE */
	bool needs_enable;

	enum irq_control_type irq_control_type;
	unsigned int irq_enable;
	unsigned int irq_ack;

	bool has_irq_mask;
	unsigned int irq_mask_set;
	unsigned int irq_mask_clear;
	unsigned int irq_mask_all;

	unsigned int irq_bit_recv_not_empty;
	unsigned int irq_bit_send_empty;
};

static void apple_mbox_disarm_tx_irq(struct apple_mbox *mbox)
{
	lockdep_assert_held(&mbox->tx_lock);

	if (mbox->tx_irq_armed) {
		disable_irq_nosync(mbox->irq_send_empty);
		mbox->tx_irq_armed = false;
	}
}

static int apple_mbox_send_locked(struct apple_mbox *mbox,
				  const struct apple_mbox_msg msg, bool atomic)
{
	unsigned long flags;
	int ret;
	u32 mbox_ctrl;
	long t;

	if (mbox->hw->packed_endpoint &&
	    ((msg.msg0 & ~APPLE_A7IOP_MBOX_MSG_PAYLOAD) ||
	     msg.msg1 > FIELD_MAX(APPLE_A7IOP_MBOX_MSG_ENDPOINT)))
		return -EINVAL;

	spin_lock_irqsave(&mbox->tx_lock, flags);
	mbox_ctrl = readl_relaxed(mbox->regs + mbox->hw->a2i_control);

	while (mbox_ctrl & mbox->hw->control_full) {
		if (atomic) {
			ret = readl_poll_timeout_atomic(
				mbox->regs + mbox->hw->a2i_control, mbox_ctrl,
				!(mbox_ctrl & mbox->hw->control_full), 100,
				APPLE_MBOX_TX_TIMEOUT * 1000);

			if (ret) {
				spin_unlock_irqrestore(&mbox->tx_lock, flags);
				return ret;
			}

			break;
		}
		/*
		 * The interrupt is level triggered and will keep firing as long as the
		 * FIFO is empty. It will also keep firing if the FIFO was empty
		 * at any point in the past until it has been acknowledged at the
		 * mailbox level. By acknowledging it here we can ensure that we will
		 * only get the interrupt once the FIFO has been cleared again.
		 * If the FIFO is already empty before the ack it will fire again
		 * immediately after the ack.
		 */
		if (mbox->hw->irq_control_type == APPLE_MBOX_IRQ_CTL_ACK)
			writel_relaxed(mbox->hw->irq_bit_send_empty,
				       mbox->regs + mbox->hw->irq_ack);

		reinit_completion(&mbox->tx_empty);
		mbox->tx_irq_armed = true;
		enable_irq(mbox->irq_send_empty);
		spin_unlock_irqrestore(&mbox->tx_lock, flags);

		t = wait_for_completion_interruptible_timeout(
			&mbox->tx_empty,
			msecs_to_jiffies(APPLE_MBOX_TX_TIMEOUT));
		spin_lock_irqsave(&mbox->tx_lock, flags);
		if (t <= 0) {
			apple_mbox_disarm_tx_irq(mbox);
			spin_unlock_irqrestore(&mbox->tx_lock, flags);
			/* Drain a handler already dispatched before the disable. */
			synchronize_irq(mbox->irq_send_empty);
			return t < 0 ? t : -ETIMEDOUT;
		}
		mbox_ctrl = readl_relaxed(mbox->regs + mbox->hw->a2i_control);
	}

	if (mbox->hw->packed_endpoint) {
		writeq_relaxed(FIELD_PREP(APPLE_A7IOP_MBOX_MSG_ENDPOINT, msg.msg1) |
				       msg.msg0,
			       mbox->regs + mbox->hw->a2i_send0);
	} else {
		writeq_relaxed(msg.msg0, mbox->regs + mbox->hw->a2i_send0);
		if (mbox->is_96bit)
			writeq_relaxed(FIELD_PREP(APPLE_MBOX_MSG1_MSG, msg.msg1),
				       mbox->regs + mbox->hw->a2i_send1);
	}

	spin_unlock_irqrestore(&mbox->tx_lock, flags);

	return 0;
}

int apple_mbox_send(struct apple_mbox *mbox, const struct apple_mbox_msg msg,
		    bool atomic)
{
	int ret;

	if (atomic)
		return apple_mbox_send_locked(mbox, msg, true);

	mutex_lock(&mbox->tx_mutex);
	ret = apple_mbox_send_locked(mbox, msg, false);
	mutex_unlock(&mbox->tx_mutex);

	return ret;
}
EXPORT_SYMBOL(apple_mbox_send);

static irqreturn_t apple_mbox_send_empty_irq(int irq, void *data)
{
	struct apple_mbox *mbox = data;

	/*
	 * We don't need to acknowledge the interrupt at the mailbox level
	 * here even if supported by the hardware. It will keep firing but that
	 * doesn't matter since it's disabled at the main interrupt controller.
	 * apple_mbox_send will acknowledge it before enabling
	 * it at the main controller again.
	 */
	spin_lock(&mbox->tx_lock);
	if (mbox->tx_irq_armed) {
		apple_mbox_disarm_tx_irq(mbox);
		complete(&mbox->tx_empty);
	}
	spin_unlock(&mbox->tx_lock);

	return IRQ_HANDLED;
}

static int apple_mbox_poll_locked(struct apple_mbox *mbox)
{
	struct apple_mbox_msg msg;
	int ret = 0;

	u32 mbox_ctrl = readl_relaxed(mbox->regs + mbox->hw->i2a_control);

	while (!(mbox_ctrl & mbox->hw->control_empty)) {
		if (mbox->hw->packed_endpoint) {
			u64 word = readq_relaxed(mbox->regs + mbox->hw->i2a_recv0);

			msg.msg0 = FIELD_GET(APPLE_A7IOP_MBOX_MSG_PAYLOAD, word);
			msg.msg1 = FIELD_GET(APPLE_A7IOP_MBOX_MSG_ENDPOINT, word);
		} else {
			msg.msg0 = readq_relaxed(mbox->regs + mbox->hw->i2a_recv0);
			if (mbox->is_96bit)
				msg.msg1 = FIELD_GET(APPLE_MBOX_MSG1_MSG,
					   readq_relaxed(mbox->regs +
							 mbox->hw->i2a_recv1));
		}

		mbox->rx(mbox, msg, mbox->cookie);
		ret++;
		mbox_ctrl = readl_relaxed(mbox->regs + mbox->hw->i2a_control);
	}

	/*
	 * The interrupt will keep firing even if there are no more messages
	 * unless we also acknowledge it at the mailbox level here.
	 * There's no race if a message comes in between the check in the while
	 * loop above and the ack below: If a new messages arrives inbetween
	 * those two the interrupt will just fire again immediately after the
	 * ack since it's level triggered.
	 */
	if (mbox->hw->irq_control_type == APPLE_MBOX_IRQ_CTL_ACK)
		writel_relaxed(mbox->hw->irq_bit_recv_not_empty,
			       mbox->regs + mbox->hw->irq_ack);

	return ret;
}

static irqreturn_t apple_mbox_recv_irq(int irq, void *data)
{
	struct apple_mbox *mbox = data;

	spin_lock(&mbox->rx_lock);
	apple_mbox_poll_locked(mbox);
	spin_unlock(&mbox->rx_lock);

	return IRQ_HANDLED;
}

int apple_mbox_poll(struct apple_mbox *mbox)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&mbox->rx_lock, flags);
	ret = apple_mbox_poll_locked(mbox);
	spin_unlock_irqrestore(&mbox->rx_lock, flags);

	return ret;
}
EXPORT_SYMBOL(apple_mbox_poll);

int apple_mbox_start(struct apple_mbox *mbox)
{
	int ret;

	if (mbox->active)
		return 0;

	ret = pm_runtime_resume_and_get(mbox->dev);
	if (ret)
		return ret;

	/*
	 * Only some variants of this mailbox HW provide interrupt control
	 * at the mailbox level. We therefore need to handle enabling/disabling
	 * interrupts at the main interrupt controller anyway for hardware that
	 * doesn't. Just always keep the interrupts we care about enabled at
	 * the mailbox level so that both hardware revisions behave almost
	 * the same.
	 */
	if (mbox->hw->irq_control_type)
		writel_relaxed(mbox->hw->irq_bit_recv_not_empty |
				       mbox->hw->irq_bit_send_empty,
			       mbox->regs + mbox->hw->irq_enable);

	/*
	 * Variants with an interrupt mask get the same treatment: only the two
	 * interrupts used here are unmasked. This state is set up on every
	 * start because the coprocessor's power domain may have been off.
	 */
	if (mbox->hw->has_irq_mask) {
		writel_relaxed(mbox->hw->irq_mask_all,
			       mbox->regs + mbox->hw->irq_mask_set);
		writel_relaxed(mbox->hw->irq_bit_recv_not_empty |
				       mbox->hw->irq_bit_send_empty,
			       mbox->regs + mbox->hw->irq_mask_clear);
	}

	if (mbox->hw->needs_enable) {
		writel_relaxed(readl_relaxed(mbox->regs + mbox->hw->a2i_control) |
				       APPLE_A7IOP_MBOX_CONTROL_ENABLE,
			       mbox->regs + mbox->hw->a2i_control);
		writel_relaxed(readl_relaxed(mbox->regs + mbox->hw->i2a_control) |
				       APPLE_A7IOP_MBOX_CONTROL_ENABLE,
			       mbox->regs + mbox->hw->i2a_control);
	}

	enable_irq(mbox->irq_recv_not_empty);
	mbox->active = true;
	return 0;
}
EXPORT_SYMBOL(apple_mbox_start);

void apple_mbox_stop(struct apple_mbox *mbox)
{
	if (!mbox->active)
		return;

	mbox->active = false;
	disable_irq(mbox->irq_recv_not_empty);
	pm_runtime_mark_last_busy(mbox->dev);
	pm_runtime_put_autosuspend(mbox->dev);
}
EXPORT_SYMBOL(apple_mbox_stop);

/* Terminal shutdown retains all callback storage until the CPUs stop. */
void apple_mbox_stop_nowait(struct apple_mbox *mbox)
{
	if (!mbox->active)
		return;
	mbox->active = false;
	disable_irq_nosync(mbox->irq_recv_not_empty);
	pm_runtime_put_noidle(mbox->dev);
}
EXPORT_SYMBOL_GPL(apple_mbox_stop_nowait);

struct apple_mbox *apple_mbox_get(struct device *dev, int index)
{
	struct of_phandle_args args;
	struct platform_device *pdev;
	struct apple_mbox *mbox;
	int ret;

	ret = of_parse_phandle_with_args(dev->of_node, "mboxes", "#mbox-cells",
					 index, &args);
	if (ret || !args.np)
		return ERR_PTR(ret);

	pdev = of_find_device_by_node(args.np);
	of_node_put(args.np);

	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	mbox = platform_get_drvdata(pdev);
	if (!mbox) {
		mbox = ERR_PTR(-EPROBE_DEFER);
		goto out_put_pdev;
	}

	if (!device_link_add(dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		mbox = ERR_PTR(-ENODEV);
		goto out_put_pdev;
	}

out_put_pdev:
	put_device(&pdev->dev);

	return mbox;
}
EXPORT_SYMBOL(apple_mbox_get);

struct apple_mbox *apple_mbox_get_byname(struct device *dev, const char *name)
{
	int index;

	index = of_property_match_string(dev->of_node, "mbox-names", name);
	if (index < 0)
		return ERR_PTR(index);

	return apple_mbox_get(dev, index);
}
EXPORT_SYMBOL(apple_mbox_get_byname);

static int apple_mbox_probe(struct platform_device *pdev)
{
	int ret;
	char *irqname;
	struct apple_mbox *mbox;
	struct device *dev = &pdev->dev;

	mbox = devm_kzalloc_obj(dev, *mbox);
	if (!mbox)
		return -ENOMEM;

	mbox->dev = &pdev->dev;
	mbox->hw = of_device_get_match_data(dev);
	if (!mbox->hw)
		return -EINVAL;

	mbox->is_96bit = mbox->hw->is_96bit;

	mbox->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mbox->regs))
		return PTR_ERR(mbox->regs);

	mbox->irq_recv_not_empty =
		platform_get_irq_byname(pdev, "recv-not-empty");
	if (mbox->irq_recv_not_empty < 0)
		return -ENODEV;

	mbox->irq_send_empty = platform_get_irq_byname(pdev, "send-empty");
	if (mbox->irq_send_empty < 0)
		return -ENODEV;

	spin_lock_init(&mbox->rx_lock);
	spin_lock_init(&mbox->tx_lock);
	mutex_init(&mbox->tx_mutex);
	init_completion(&mbox->tx_empty);

	irqname = devm_kasprintf(dev, GFP_KERNEL, "%s-recv", dev_name(dev));
	if (!irqname)
		return -ENOMEM;

	ret = devm_request_irq(dev, mbox->irq_recv_not_empty,
			       apple_mbox_recv_irq,
			       IRQF_NO_AUTOEN | IRQF_NO_SUSPEND, irqname, mbox);
	if (ret)
		return ret;

	irqname = devm_kasprintf(dev, GFP_KERNEL, "%s-send", dev_name(dev));
	if (!irqname)
		return -ENOMEM;

	ret = devm_request_irq(dev, mbox->irq_send_empty,
			       apple_mbox_send_empty_irq,
			       IRQF_NO_AUTOEN | IRQF_NO_SUSPEND, irqname, mbox);
	if (ret)
		return ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, mbox);

	if (mbox->hw->control_enable) {
		writel(mbox->hw->control_enable, mbox->regs +
		       mbox->hw->a2i_control);
		writel(mbox->hw->control_enable, mbox->regs +
		       mbox->hw->i2a_control);
	}
	return 0;
}

static const struct apple_mbox_hw apple_mbox_t8015_hw = {
	.control_full = APPLE_ASC_MBOX_CONTROL_FULL,
	.control_empty = APPLE_ASC_MBOX_CONTROL_EMPTY,

	.is_96bit = true,
	.a2i_control = APPLE_T8015_MBOX_A2I_CONTROL,
	.a2i_send0 = APPLE_ASC_MBOX_A2I_SEND0,
	.a2i_send1 = APPLE_ASC_MBOX_A2I_SEND1,

	.i2a_control = APPLE_T8015_MBOX_I2A_CONTROL,
	.i2a_recv0 = APPLE_ASC_MBOX_I2A_RECV0,
	.i2a_recv1 = APPLE_ASC_MBOX_I2A_RECV1,

	.irq_control_type = APPLE_MBOX_IRQ_CTL_NONE,
};

static const struct apple_mbox_hw __maybe_unused apple_mbox_akf_hw = {
	.control_full = APPLE_AKF_MBOX_CONTROL_FULL,
	.control_empty = APPLE_AKF_MBOX_CONTROL_EMPTY,
	.control_enable = APPLE_AKF_MBOX_CONTROL_ENABLE,

	.is_96bit = false,
	.a2i_control = APPLE_AKF_MBOX_A2I_CONTROL,
	.a2i_send0 = APPLE_AKF_MBOX_A2I_SEND0,

	.i2a_control = APPLE_AKF_MBOX_I2A_CONTROL,
	.i2a_recv0 = APPLE_AKF_MBOX_I2A_RECV0,

	.irq_control_type = APPLE_MBOX_IRQ_CTL_MASK,
	.irq_enable = APPLE_AKF_MBOX_IRQ_ENABLE,
	.irq_bit_recv_not_empty = APPLE_AKF_MBOX_IRQ_I2A_NOT_EMPTY,
	.irq_bit_send_empty = APPLE_AKF_MBOX_IRQ_A2I_EMPTY,
};

static const struct apple_mbox_hw apple_mbox_a7iop_hw = {
	.control_full = APPLE_A7IOP_MBOX_CONTROL_FULL,
	.control_empty = APPLE_A7IOP_MBOX_CONTROL_EMPTY,

	.a2i_control = APPLE_A7IOP_MBOX_A2I_CONTROL,
	.a2i_send0 = APPLE_A7IOP_MBOX_A2I_SEND,

	.i2a_control = APPLE_A7IOP_MBOX_I2A_CONTROL,
	.i2a_recv0 = APPLE_A7IOP_MBOX_I2A_RECV,

	/*
	 * The endpoint is split from the word here, so clients (RTKit) see the
	 * same message and endpoint pair as from the 96-bit variants.
	 */
	.is_96bit = true,
	.packed_endpoint = true,
	.needs_enable = true,
	.irq_control_type = APPLE_MBOX_IRQ_CTL_NONE,

	.has_irq_mask = true,
	.irq_mask_set = APPLE_A7IOP_MBOX_IRQ_MASK_SET,
	.irq_mask_clear = APPLE_A7IOP_MBOX_IRQ_MASK_CLEAR,
	.irq_mask_all = APPLE_A7IOP_MBOX_IRQ_ALL,
	.irq_bit_recv_not_empty = APPLE_A7IOP_MBOX_IRQ_I2A_NOT_EMPTY,
	.irq_bit_send_empty = APPLE_A7IOP_MBOX_IRQ_A2I_EMPTY,
};

/*
 * S5L8960X ANS1 uses AppleA7IOP V1. Unlike the A9/A10 V2 mailbox, its
 * interrupt setup is a single enable write at +0x04 (irq_control_type MASK).
 * Its FIFOs must be enabled at probe, before the client starts the IOP
 * (control_enable); the V2 setup instead enables them when starting mailbox
 * communication. They are enabled again on every start too (needs_enable):
 * after system sleep the A7's ANS mailbox comes back with its FIFOs off.
 * The 64-bit endpoint/payload format and FIFO locations are shared.
 */
static const struct apple_mbox_hw apple_mbox_a7iop_v1_hw = {
	.control_full = APPLE_A7IOP_MBOX_CONTROL_FULL,
	.control_empty = APPLE_A7IOP_MBOX_CONTROL_EMPTY,
	.control_enable = APPLE_A7IOP_MBOX_CONTROL_ENABLE,
	/* The endpoint is split here; clients see a message and endpoint pair. */
	.is_96bit = true,
	.a2i_control = APPLE_A7IOP_MBOX_A2I_CONTROL,
	.a2i_send0 = APPLE_A7IOP_MBOX_A2I_SEND,
	.i2a_control = APPLE_A7IOP_MBOX_I2A_CONTROL,
	.i2a_recv0 = APPLE_A7IOP_MBOX_I2A_RECV,
	.packed_endpoint = true,
	.needs_enable = true,
	.irq_control_type = APPLE_MBOX_IRQ_CTL_MASK,
	.irq_enable = 0x04,
	.irq_bit_recv_not_empty = APPLE_A7IOP_MBOX_IRQ_I2A_NOT_EMPTY,
	.irq_bit_send_empty = APPLE_A7IOP_MBOX_IRQ_A2I_EMPTY,
};

static const struct apple_mbox_hw apple_mbox_asc_hw = {
	.control_full = APPLE_ASC_MBOX_CONTROL_FULL,
	.control_empty = APPLE_ASC_MBOX_CONTROL_EMPTY,

	.is_96bit = true,
	.a2i_control = APPLE_ASC_MBOX_A2I_CONTROL,
	.a2i_send0 = APPLE_ASC_MBOX_A2I_SEND0,
	.a2i_send1 = APPLE_ASC_MBOX_A2I_SEND1,

	.i2a_control = APPLE_ASC_MBOX_I2A_CONTROL,
	.i2a_recv0 = APPLE_ASC_MBOX_I2A_RECV0,
	.i2a_recv1 = APPLE_ASC_MBOX_I2A_RECV1,

	.irq_control_type = APPLE_MBOX_IRQ_CTL_NONE,
};

static const struct apple_mbox_hw apple_mbox_m3_hw = {
	.control_full = APPLE_M3_MBOX_CONTROL_FULL,
	.control_empty = APPLE_M3_MBOX_CONTROL_EMPTY,

	.is_96bit = true,
	.a2i_control = APPLE_M3_MBOX_A2I_CONTROL,
	.a2i_send0 = APPLE_M3_MBOX_A2I_SEND0,
	.a2i_send1 = APPLE_M3_MBOX_A2I_SEND1,

	.i2a_control = APPLE_M3_MBOX_I2A_CONTROL,
	.i2a_recv0 = APPLE_M3_MBOX_I2A_RECV0,
	.i2a_recv1 = APPLE_M3_MBOX_I2A_RECV1,

	.irq_control_type = APPLE_MBOX_IRQ_CTL_ACK,
	.irq_enable = APPLE_M3_MBOX_IRQ_ENABLE,
	.irq_ack = APPLE_M3_MBOX_IRQ_ACK,
	.irq_bit_recv_not_empty = APPLE_M3_MBOX_IRQ_I2A_NOT_EMPTY,
	.irq_bit_send_empty = APPLE_M3_MBOX_IRQ_A2I_EMPTY,
};

static const struct of_device_id apple_mbox_of_match[] = {
	{ .compatible = "apple,asc-mailbox-v4", .data = &apple_mbox_asc_hw },
	{ .compatible = "apple,t8015-asc-mailbox", .data = &apple_mbox_t8015_hw },
	{ .compatible = "apple,t8010-a7iop-mailbox", .data = &apple_mbox_a7iop_hw },
	/* The A7's ANS mailbox needs the V1 setup; listed before its fallback. */
	{ .compatible = "apple,s5l8960x-akf-mailbox-v1", .data = &apple_mbox_a7iop_v1_hw },
	/*
	 * A7-A8X ANS/AKF coprocessors: same FIFO, mask and packing layout as
	 * A7IOP. apple_mbox_akf_hw describes the same registers with the
	 * endpoint left in the message word for RTKit to split.
	 */
	{ .compatible = "apple,akf-mailbox-v1", .data = &apple_mbox_a7iop_hw },
	{ .compatible = "apple,m3-mailbox-v2", .data = &apple_mbox_m3_hw },
	{}
};
MODULE_DEVICE_TABLE(of, apple_mbox_of_match);

static struct platform_driver apple_mbox_driver = {
	.driver = {
		.name = "apple-mailbox",
		.of_match_table = apple_mbox_of_match,
	},
	.probe = apple_mbox_probe,
};
module_platform_driver(apple_mbox_driver);

MODULE_LICENSE("Dual MIT/GPL");
MODULE_AUTHOR("Sven Peter <sven@svenpeter.dev>");
MODULE_DESCRIPTION("Apple Mailbox driver");
