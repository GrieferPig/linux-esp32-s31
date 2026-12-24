// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple PMIC RTC driver
 *
 * Based on rtc-pm8xxx.c
 *
 * Copyright (c) 2010-2011, Code Aurora Forum. All rights reserved.
 * Copyright (c) 2023, Linaro Limited
 * Copyright (c) 2025, Nick Chan
 */
#include <linux/cleanup.h>
#include <linux/of.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/rtc.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>

#include <asm/byteorder.h>

#define RTC_COUNTER_SIZE 6
#define RTC_ALARM_SIZE 4
#define RTC_CONTROL_RUN BIT(0)
#define RTC_CONTROL_ALARM BIT(6)
#define RTC_EVENT_ALARM BIT(0)

/**
 * struct apple_pmic_rtc_regs -	RTC Hardware registers
 * @control:			RTC Control
 * @counter:			Time Counter
 * @alarm:			Alarm seconds counter
 * @event:			RTC events, cleared by writing a one
 * @event_mask:			RTC events which do not raise the interrupt
 * @has_alarm:			Alarm registers are present
 * @has_event:			Event registers are present
 */

struct apple_pmic_rtc_regs {
	u32 control;
	u32 counter;
	u32 alarm;
	u32 event;
	u32 event_mask;
	bool has_alarm;
	bool has_event;
};

/**
 * struct apple_pmic_rtc -  RTC driver internal structure
 * @rtc:		RTC device
 * @regmap:		regmap used to access registers
 * @dev:		device used for logging and wake setup
 * @nvmem_cell:		nvmem cell for offset
 * @regs:		hardware registers
 * @base:		RTC base address
 * @offset:		offset from epoch in seconds
 * @offset_dirty:	offset needs to be stored on shutdown
 * @alarm_irq:		alarm PMU event interrupt, 0 without one
 * @wake_armed:		the alarm is armed as a wake source for this sleep
 */
struct apple_pmic_rtc {
	struct rtc_device *rtc;
	struct regmap *regmap;
	struct device *dev;
	struct nvmem_cell *nvmem_cell;
	const struct apple_pmic_rtc_regs *regs;
	u32 base;
	int offset;
	bool offset_dirty;
	int alarm_irq;
	bool wake_armed;
};

static int apple_pmic_rtc_read_nvmem_offset(struct apple_pmic_rtc *ap_rtc)
{
	size_t len;
	void *buf;
	int rc;

	buf = nvmem_cell_read(ap_rtc->nvmem_cell, &len);
	if (IS_ERR(buf)) {
		rc = PTR_ERR(buf);
		dev_dbg(ap_rtc->dev, "failed to read nvmem offset: %d\n", rc);
		return rc;
	}

	if (len != sizeof(int)) {
		dev_dbg(ap_rtc->dev, "unexpected nvmem cell size %zu\n", len);
		kfree(buf);
		return -EINVAL;
	}

	ap_rtc->offset = get_unaligned_le32(buf);

	kfree(buf);

	return 0;
}

static int apple_pmic_rtc_write_nvmem_offset(struct apple_pmic_rtc *ap_rtc, int offset)
{
	u8 buf[sizeof(u32)];
	int rc;

	put_unaligned_le32(offset, buf);

	rc = nvmem_cell_write(ap_rtc->nvmem_cell, buf, sizeof(buf));
	if (rc < 0) {
		dev_dbg(ap_rtc->dev, "failed to write nvmem offset: %d\n", rc);
		return rc;
	}

	return 0;
}

static int apple_pmic_rtc_read_raw(struct apple_pmic_rtc *ap_rtc, u32 *secs)
{
	u64 value;
	int rc;

	rc = regmap_bulk_read(ap_rtc->regmap,
		ap_rtc->base + ap_rtc->regs->counter, &value, RTC_COUNTER_SIZE);
	if (rc)
		return rc;

	*secs = (u32)(value >> 16);
	return 0;
}

static int apple_pmic_rtc_update_offset(struct apple_pmic_rtc *ap_rtc, int secs)
{
	u32 raw_secs;
	int offset;
	int rc;

	rc = apple_pmic_rtc_read_raw(ap_rtc, &raw_secs);
	if (rc)
		return rc;

	offset = secs - raw_secs;

	if (offset == ap_rtc->offset)
		return 0;

	/*
	 * Reduce wear by deferring updates due to clock drift until shutdown.
	 */
	if (abs_diff(offset, ap_rtc->offset) < 30) {
		ap_rtc->offset_dirty = true;
		goto out;
	}

	rc = apple_pmic_rtc_write_nvmem_offset(ap_rtc, offset);

	if (rc)
		return rc;

	ap_rtc->offset_dirty = false;
out:
	ap_rtc->offset = offset;

	return 0;
}

static int apple_pmic_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct apple_pmic_rtc *ap_rtc = dev_get_drvdata(dev);
	int secs;
	int rc;

	secs = rtc_tm_to_time64(tm);

	rc = apple_pmic_rtc_update_offset(ap_rtc, secs);
	if (rc)
		return rc;

	dev_dbg(dev, "set time: %ptRd %ptRt (%u + %u)\n", tm, tm,
			secs - ap_rtc->offset, ap_rtc->offset);
	return 0;
}

static int apple_pmic_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct apple_pmic_rtc *ap_rtc = dev_get_drvdata(dev);
	int secs;
	int rc;

	rc = apple_pmic_rtc_read_raw(ap_rtc, &secs);
	if (rc)
		return rc;

	secs += ap_rtc->offset;
	rtc_time64_to_tm(secs, tm);

	dev_dbg(dev, "read time: %ptRd %ptRt (%u + %u)\n", tm, tm,
			secs - ap_rtc->offset, ap_rtc->offset);
	return 0;
}

/* The D2422 alarm event is write-one-to-clear. */
static int apple_pmic_rtc_clear_event(struct apple_pmic_rtc *ap_rtc)
{
	if (!ap_rtc->regs->has_event)
		return 0;

	return regmap_write(ap_rtc->regmap, ap_rtc->base + ap_rtc->regs->event,
			    RTC_EVENT_ALARM);
}

static int apple_pmic_rtc_program_alarm(struct apple_pmic_rtc *ap_rtc,
					const u8 *seconds, bool enabled)
{
	int rc;

	rc = apple_pmic_rtc_clear_event(ap_rtc);
	if (rc)
		return rc;

	if (seconds) {
		rc = regmap_bulk_write(ap_rtc->regmap,
				       ap_rtc->base + ap_rtc->regs->alarm,
				       seconds, RTC_ALARM_SIZE);
		if (rc)
			return rc;
	}

	if (ap_rtc->regs->has_event) {
		rc = regmap_update_bits(ap_rtc->regmap,
					ap_rtc->base + ap_rtc->regs->event_mask,
					RTC_EVENT_ALARM, enabled ? 0 : RTC_EVENT_ALARM);
		if (rc)
			return rc;
	}

	/*
	 * AppleD2365PMU 0xfffffff006bbbc1c writes these exact values, and
	 * AppleD2186PMU (iOS 12) the same 0x41 and 0x01 to its 0x5c4.
	 */
	return regmap_write(ap_rtc->regmap,
			    ap_rtc->base + ap_rtc->regs->control,
			    RTC_CONTROL_RUN |
			    (enabled ? RTC_CONTROL_ALARM : 0));
}

static int apple_pmic_rtc_alarm_irq_enable(struct device *dev,
					   unsigned int enabled)
{
	return apple_pmic_rtc_program_alarm(dev_get_drvdata(dev), NULL, enabled);
}

static int apple_pmic_rtc_read_alarm(struct device *dev,
				     struct rtc_wkalrm *alarm)
{
	struct apple_pmic_rtc *ap_rtc = dev_get_drvdata(dev);
	u8 buf[RTC_ALARM_SIZE];
	unsigned int control;
	time64_t secs;
	int rc;

	rc = regmap_bulk_read(ap_rtc->regmap,
			      ap_rtc->base + ap_rtc->regs->alarm,
			      buf, sizeof(buf));
	if (rc)
		return rc;
	rc = regmap_read(ap_rtc->regmap,
			 ap_rtc->base + ap_rtc->regs->control, &control);
	if (rc)
		return rc;

	secs = (time64_t)get_unaligned_le32(buf) + ap_rtc->offset;
	rtc_time64_to_tm(secs, &alarm->time);
	alarm->enabled = !!(control & RTC_CONTROL_ALARM);
	alarm->pending = 0;
	return 0;
}

static int apple_pmic_rtc_set_alarm(struct device *dev,
				    struct rtc_wkalrm *alarm)
{
	struct apple_pmic_rtc *ap_rtc = dev_get_drvdata(dev);
	u8 buf[RTC_ALARM_SIZE];
	time64_t secs;

	if (!alarm->enabled)
		return apple_pmic_rtc_alarm_irq_enable(dev, 0);

	secs = rtc_tm_to_time64(&alarm->time) - ap_rtc->offset;
	if (secs <= 0 || secs > U32_MAX)
		return -ERANGE;
	put_unaligned_le32(secs, buf);

	return apple_pmic_rtc_program_alarm(ap_rtc, buf, true);
}

static irqreturn_t apple_pmic_rtc_alarm_irq(int irq, void *data)
{
	struct apple_pmic_rtc *ap_rtc = data;
	int rc;

	if (ap_rtc->regs->has_event) {
		unsigned int event;

		/* A delayed interrupt must not disarm a newly set alarm. */
		guard(mutex)(&ap_rtc->rtc->ops_lock);
		rc = regmap_read(ap_rtc->regmap,
				 ap_rtc->base + ap_rtc->regs->event, &event);
		if (rc) {
			dev_warn_ratelimited(ap_rtc->dev,
					     "failed to read the alarm event: %d\n", rc);
			return IRQ_NONE;
		}
		if (!(event & RTC_EVENT_ALARM))
			return IRQ_NONE;

		rc = apple_pmic_rtc_program_alarm(ap_rtc, NULL, false);
	} else {
		/* The PMU event read is the acknowledge on these devices. */
		rc = regmap_update_bits(ap_rtc->regmap,
					ap_rtc->base + ap_rtc->regs->control,
					RTC_CONTROL_ALARM, 0);
	}
	if (rc)
		dev_warn_ratelimited(ap_rtc->dev,
				     "failed to disable fired alarm: %d\n", rc);
	rtc_update_irq(ap_rtc->rtc, 1, RTC_IRQF | RTC_AF);
	return IRQ_HANDLED;
}

static const struct rtc_class_ops apple_pmic_rtc_ops = {
	.read_time	= apple_pmic_rtc_read_time,
	.set_time	= apple_pmic_rtc_set_time,
};

static const struct rtc_class_ops apple_pmic_rtc_alarm_ops = {
	.read_time	= apple_pmic_rtc_read_time,
	.set_time	= apple_pmic_rtc_set_time,
	.read_alarm	= apple_pmic_rtc_read_alarm,
	.set_alarm	= apple_pmic_rtc_set_alarm,
	.alarm_irq_enable = apple_pmic_rtc_alarm_irq_enable,
};

static const struct apple_pmic_rtc_regs amber_regs = {
	.counter = 0x6
};

static const struct apple_pmic_rtc_regs antigua_regs = {
	.control = 0x0,
	.counter = 0x2,
	.alarm = 0x8,
	.has_alarm = true,
};

/*
 * D2186 (Adi), as iOS 12 AppleD2186PMU uses it: the alarm seconds at
 * 0x5c0, written as a 32-bit word, the control byte at 0x5c4 (0x41 arms
 * the alarm, 0x01 disarms it, bit 6 is cleared after it fired) and the
 * counter at 0x5c6, whose 6 bytes shifted right by 16 are the seconds the
 * alarm is compared with.
 */
static const struct apple_pmic_rtc_regs adi_regs = {
	.control = 0x4,
	.counter = 0x6,
	.alarm = 0x0,
	.has_alarm = true,
};

/*
 * D2422 (Agnes), as iOS 16 AppleD2422PMURTC uses it: the registers of the
 * D2365 at 0x1400, and an event and a mask byte at 0x14c0 and 0x14c2 which
 * the RTC has for itself. Bit 0 is the alarm in both. iOS clears an old event
 * by writing it back, writes the alarm seconds, unmasks the event and then
 * arms the alarm in the control byte.
 */
static const struct apple_pmic_rtc_regs agnes_regs = {
	.control = 0x0,
	.counter = 0x2,
	.alarm = 0x8,
	.event = 0xc0,
	.event_mask = 0xc2,
	.has_alarm = true,
	.has_event = true,
};

static const struct apple_pmic_rtc_regs calpe_regs = {
	.counter = 0x5
};

static const struct of_device_id apple_pmic_id_table[] = {
	{ .compatible = "apple,adi-pmic-rtc", .data = &adi_regs },
	{ .compatible = "apple,agnes-pmic-rtc", .data = &agnes_regs },
	{ .compatible = "apple,amber-pmic-rtc", .data = &amber_regs },
	/*
	 * D2207 (Arabela): iOS 15.8 AppleD2207PMU programs the alarm as
	 * AppleD2186PMU does, at the same registers, and unmasks the same
	 * PMU event 0x58 after arming it.
	 */
	{ .compatible = "apple,arabela-pmic-rtc", .data = &adi_regs },
	{ .compatible = "apple,antigua-pmic-rtc", .data = &antigua_regs },
	{ .compatible = "apple,calpe-pmic-rtc", .data = &calpe_regs },
	{ },
};
MODULE_DEVICE_TABLE(of, apple_pmic_id_table);

static int apple_pmic_rtc_probe_offset(struct apple_pmic_rtc *ap_rtc)
{
	int rc;

	ap_rtc->nvmem_cell = devm_nvmem_cell_get(ap_rtc->dev, "rtc_offset");
	if (IS_ERR(ap_rtc->nvmem_cell)) {
		rc = PTR_ERR(ap_rtc->nvmem_cell);
		if (rc != -ENOENT)
			return rc;
		ap_rtc->nvmem_cell = NULL;
	} else {
		return apple_pmic_rtc_read_nvmem_offset(ap_rtc);
	}

	return 0;
}

static int apple_pmic_rtc_probe(struct platform_device *pdev)
{
	struct device_node *node = pdev->dev.of_node;
	const struct of_device_id *match;
	struct apple_pmic_rtc *ap_rtc;
	int irq;
	int rc;

	match = of_match_node(apple_pmic_id_table, node);
	if (!match)
		return -ENXIO;

	ap_rtc = devm_kzalloc(&pdev->dev, sizeof(*ap_rtc), GFP_KERNEL);
	if (ap_rtc == NULL)
		return -ENOMEM;

	rc = of_property_read_u32_index(node, "reg", 0, &ap_rtc->base);
	if (rc)
		return -ENXIO;

	ap_rtc->dev = &pdev->dev;
	ap_rtc->regs = match->data;

	ap_rtc->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!ap_rtc->regmap)
		return -ENXIO;

	rc = apple_pmic_rtc_probe_offset(ap_rtc);
	if (rc)
		return rc;

	platform_set_drvdata(pdev, ap_rtc);

	ap_rtc->rtc = devm_rtc_allocate_device(&pdev->dev);
	if (IS_ERR(ap_rtc->rtc))
		return PTR_ERR(ap_rtc->rtc);

	ap_rtc->rtc->ops = &apple_pmic_rtc_ops;
	ap_rtc->rtc->range_min = INT_MIN;
	ap_rtc->rtc->range_max = INT_MAX;
	if (ap_rtc->regs->has_alarm) {
		irq = platform_get_irq_optional(pdev, 0);
		if (irq == -EPROBE_DEFER)
			return irq;
		if (irq > 0) {
			/* An alarm from before the start must not hold the line. */
			rc = apple_pmic_rtc_clear_event(ap_rtc);
			if (rc)
				return dev_err_probe(&pdev->dev, rc,
						     "cannot clear the alarm event\n");
			rc = devm_request_threaded_irq(&pdev->dev, irq, NULL,
						       apple_pmic_rtc_alarm_irq,
						IRQF_ONESHOT,
						"apple-pmic-rtc", ap_rtc);
			if (rc)
				return dev_err_probe(&pdev->dev, rc,
						     "cannot request alarm IRQ\n");
			device_init_wakeup(&pdev->dev, true);
			ap_rtc->alarm_irq = irq;
			ap_rtc->rtc->ops = &apple_pmic_rtc_alarm_ops;
			dev_info(&pdev->dev,
				 "alarm at 0x%03x on PMU event IRQ %d\n",
				 ap_rtc->base + ap_rtc->regs->alarm, irq);
		} else if (irq != -ENXIO) {
			return irq;
		}
	}

	return devm_rtc_register_device(ap_rtc->rtc);
}

static void apple_pmic_shutdown(struct platform_device *pdev)
{
	struct apple_pmic_rtc *ap_rtc = platform_get_drvdata(pdev);

	if (ap_rtc->offset_dirty)
		apple_pmic_rtc_write_nvmem_offset(ap_rtc, ap_rtc->offset);
}

/*
 * The alarm is a PMU event, and the PMU event controller writes its sleep
 * mask in its own suspend callback: only events armed for wake by then stay
 * unmasked. A dedicated wake IRQ (dev_pm_set_wake_irq()) is armed later, at
 * the start of the noirq phase, so the alarm event stayed masked and never
 * woke the system. Arm it here instead: as a consumer of the controller's
 * interrupt, this device suspends before the controller does.
 */
static int apple_pmic_rtc_suspend(struct device *dev)
{
	struct apple_pmic_rtc *ap_rtc = dev_get_drvdata(dev);

	if (ap_rtc->alarm_irq > 0 && device_may_wakeup(dev))
		ap_rtc->wake_armed = !enable_irq_wake(ap_rtc->alarm_irq);
	return 0;
}

static int apple_pmic_rtc_resume(struct device *dev)
{
	struct apple_pmic_rtc *ap_rtc = dev_get_drvdata(dev);

	if (ap_rtc->wake_armed) {
		disable_irq_wake(ap_rtc->alarm_irq);
		ap_rtc->wake_armed = false;
	}
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(apple_pmic_rtc_pm_ops, apple_pmic_rtc_suspend,
				apple_pmic_rtc_resume);

static struct platform_driver apple_pmic_rtc_driver = {
	.probe		= apple_pmic_rtc_probe,
	.shutdown	= apple_pmic_shutdown,
	.driver	= {
		.name		= "rtc-apple-pmic",
		.of_match_table	= apple_pmic_id_table,
		.pm		= pm_sleep_ptr(&apple_pmic_rtc_pm_ops),
	},
};

module_platform_driver(apple_pmic_rtc_driver);

MODULE_ALIAS("platform:rtc-apple-pmic");
MODULE_DESCRIPTION("Apple PMIC RTC driver");
MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("Nick Chan <towinchenmi@gmail.com>");
