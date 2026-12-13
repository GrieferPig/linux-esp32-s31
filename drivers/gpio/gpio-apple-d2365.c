// SPDX-License-Identifier: GPL-2.0-only
/*
 * GPIO and PMU event interrupt driver for Apple/Dialog PMICs used with the
 * A7, A8, A8X, A9 and A10 SoCs.
 *
 * The D2365 latches 240 PMU events, the D2207 112 and the D2186 104 in a
 * read-to-clear block. Any unmasked pending event pulls the PMU interrupt
 * line to the AP low; reading the block acknowledges everything and
 * releases the line. Every PMU client shares that block, so this driver
 * owns it and hands each event to its consumer as an ordinary interrupt.
 * PMIC GPIO line N is event 0x30 + N on the D2365 and 0x18 + N on the
 * D2207 and D2186.
 * One more interrupt, numbered after the last event, is the line itself: its
 * consumers run before the block is read, for a consumer that must act
 * within the shortest time after an assertion (charger withdrawal).
 *
 * GPIO events listed in apple,wake-events have no consumer: they stay
 * masked while the system is awake and are unmasked only while it sleeps.
 * An event latches whether it is masked or not, so the block is read
 * before they are unmasked, or a move from before the suspend (the cover
 * close that started it) would end the sleep at once.
 */

#include <linux/bitmap.h>
#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/gpio/driver.h>
#include <linux/gpio/apple-d2365.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/workqueue.h>

/*
 * D2186, as iOS AppleD2186PMU accesses it: the configuration byte of line n
 * (0-20) is 0x400 + 2 * n (_index2GPIOAddress). Bits 7:4 are the mode;
 * _setGPIODirection() writes 0 for output and BIT(7) for input. Bit 1 is
 * the output level: _setGPIOFunction() sets (old & 0x05) | (val ? 0x02 : 0).
 * Input levels are bit n % 8 of 0x63 + n / 8 (_getGPIO).
 */
#define D2186_GPIO_CFG_BASE	0x400
#define D2186_GPIO_VALUE	BIT(1)
#define D2186_GPIO_MODE_MASK	GENMASK(7, 4)
#define D2186_GPIO_OUTPUT	0
#define D2186_GPIO_INPUT	BIT(7)

/*
 * D2186 PMU events, laid out as on the D2207 with one byte less. iOS
 * AppleD2186PMU reads the 13 bytes at 0x50 to take (and so clear) the
 * events, sets the 13 mask bytes at 0x70 (set = masked) and masks or
 * unmasks one event with a single byte write to 0x70 + n / 8. GPIO line n
 * is event 0x18 + n: its wake reason decoding names event 0x18 + n
 * "gpio(n + 1)" and maps it back to the configuration byte of line n.
 */
#define D2186_EVENTS		0x50
#define D2186_EVENT_MASK	0x70
#define D2186_EVENT_BYTES	13
#define D2186_GPIO_EVENT	0x18

/*
 * D2207, as iOS AppleD2207PMU accesses it: the configuration byte of line n
 * is 0x400 + n for lines 0-16 and 0x3e0 + 3 * n for lines 17-20
 * (_index2GPIOAddress). Bits 7:5 are the mode; _setGPIODirection() writes
 * mode 0 for output and mode 3 for input and keeps bits 4:0. Bit 1 is the
 * output level: _setGPIOFunction() drives a line high with
 * (old & 0x1d) | 0x02. Input levels are bit n % 8 of 0x63 + n / 8.
 */
#define D2207_GPIO_SPLIT		17
#define D2207_GPIO_CFG_0_16	0x400
#define D2207_GPIO_CFG_17_20	0x3e0
#define D2207_GPIO_VALUE		BIT(1)
#define D2207_GPIO_MODE_MASK		GENMASK(7, 5)
#define D2207_GPIO_OUTPUT		0
#define D2207_GPIO_INPUT		(3 << 5)

/*
 * D2207 PMU events, laid out as on the D2365. iOS AppleD2207PMU reads all
 * 14 bytes at 0x50 in its interrupt handler and dispatches every set bit
 * (event n: byte n / 8, bit n % 8) without writing them back; dropping the
 * events before standby is a plain read as well. 0x70 is the interrupt
 * mask (set = masked): iOS sets it to all ones at start and masks or
 * unmasks one event with a single byte write to 0x70 + n / 8. GPIO line n
 * is event 0x18 + n, as its wake reason decoding names them.
 */
#define D2207_EVENTS		0x50
#define D2207_EVENT_MASK	0x70
#define D2207_EVENT_BYTES	14
#define D2207_GPIO_EVENT	0x18

/*
 * D2089 PMU events, as iOS 12 AppleD2089PMU accesses them: the same block
 * as the D2207. The interrupt handler reads all 14 bytes at 0x50 and
 * dispatches every set bit without writing them back; start writes all
 * ones to the 14 mask bytes at 0x70 and subscribes events by number (ADC
 * conversion complete is event 89, as on the D2207). Which events the
 * GPIO lines raise is not established, so the lines have no interrupt.
 */
#define D2089_EVENTS		0x50
#define D2089_EVENT_MASK	0x70
#define D2089_EVENT_BYTES	14

/*
 * D2089 GPIO lines, as iOS 12 AppleD2089PMU accesses them: the
 * configuration byte of line n (0-16) is 0x400 + n (_index2GPIOAddress),
 * as on the D2207. Bits 7:5 are the mode. Its direction setter treats any
 * byte at or above 0x60 as an input and then writes nothing; it makes a
 * line an input with (old & 0x1f) | 0x60 and an output with old & 0x1f.
 * Bit 1 is the output level: _setGPIOFunction() keeps old & 0x1d. Input
 * levels are bit n % 8 of 0x63 + n / 8 (_getGPIO).
 */
#define D2089_NGPIO		17

/*
 * D2045 (iPhone 5s), as iOS 12 AppleD2045PMU accesses it: the D2089's code
 * with a smaller block. The interrupt handler reads the 12 bytes at 0x50
 * and start masks the 12 bytes at 0x70 (AppleD2045PMU::start, mov w3,#0xc);
 * ADC conversion complete is event 89. The configuration byte of line n
 * (0-15) is 0x400 + n, with the D2089's bit layout.
 */
#define D2045_EVENT_BYTES	12
#define D2045_NGPIO		16

#define D2365_GPIO_SPLIT		18
#define D2365_GPIO_CFG_0_17	0x900
#define D2365_GPIO_CFG_18_23	0x8bd

#define D2365_GPIO_VALUE		BIT(0)
#define D2365_GPIO_INPUT		BIT(3)
#define D2365_GPIO_FUNCTION	BIT(4)

#define D2333_GPIO_VALUE		BIT(0)
#define D2333_GPIO_DIRECTION_MASK	GENMASK(7, 6)
#define D2333_GPIO_INPUT		0
#define D2333_GPIO_OUTPUT	BIT(7)

/*
 * D2255 (A9 iPhones), as iOS AppleD2255PMU accesses it: the configuration
 * byte of line n is 0x900 + 2 * n for lines 0-16 and 0x8c0 + 6 * n for
 * lines 17-20 (_index2GPIOAddress). Bits 7:6 are the mode as on the D2333,
 * and bit 0 is the output level; input levels are bit n % 8 of
 * 0x186 + n / 8 (_getGPIOValue). The lines iBoot leaves as outputs read
 * 0x80, as on the D2333.
 */
#define D2255_GPIO_SPLIT		17
#define D2255_GPIO_CFG_0_16	0x900
#define D2255_GPIO_CFG_17_20	0x8c0

/*
 * D2365 PMU events, one bit each (event n: byte n / 8, bit n % 8). iOS
 * fetches them by reading all 30 bytes at 0x140 (clear on read); 0x1c0 is
 * the matching interrupt mask (set = masked), which iOS sets to all ones at
 * probe before unmasking what has a subscriber.
 */
#define D2365_EVENTS		0x140
#define D2365_EVENT_MASK	0x1c0
#define D2365_EVENT_BYTES	30
#define D2365_GPIO_EVENT	0x30

#define APPLE_PMIC_EVENT_BYTES_MAX	32
#define APPLE_PMIC_EVENTS_MAX		(APPLE_PMIC_EVENT_BYTES_MAX * 8)
/* The events plus the line interrupt, hwirq nevents. */
#define APPLE_PMIC_IRQS_MAX		(APPLE_PMIC_EVENTS_MAX + 1)

/* More PMU interrupts than this per second means the line is stuck. */
#define APPLE_PMIC_IRQ_BURST	64
#define APPLE_PMIC_IRQ_RETRIES	5

struct apple_pmic_event_info {
	unsigned int status_base;
	unsigned int mask_base;
	unsigned int bytes;
	unsigned int gpio_event;
};

struct apple_pmic_gpio_info {
	const char *label;
	unsigned int ngpio;
	unsigned int input_base;
	unsigned int value_mask;
	unsigned int direction_mask;
	unsigned int input_mode;
	unsigned int output_mode;
	unsigned int function_mask;
	/* Some PMICs only have a verified, boot-configured output mode. */
	bool preserve_boot_direction;
	/* Any mode other than input_mode is a boot-configured output. */
	bool output_any_mode;
	/*
	 * A mode a boot path that never powered the line leaves it in, which
	 * direction_output() may turn into output_mode (D2401, see below).
	 */
	unsigned int idle_mode;
	bool has_idle_mode;
	/* No known configuration registers: inputs read at input_base only. */
	bool input_only;
	/*
	 * Every mode from input_mode up is an input, and direction_input()
	 * leaves a line that is one as it is (D2089).
	 */
	bool inputs_from_mode;
	unsigned int output_update_mask;
	unsigned int (*config_reg)(unsigned int offset);
	const struct apple_pmic_event_info *events;
};

struct apple_pmic_gpio {
	struct gpio_chip chip;
	struct regmap *regmap;
	const struct apple_pmic_gpio_info *info;

	/* PMU event interrupt controller, NULL without one. */
	struct irq_domain *domain;
	unsigned int nevents;
	int parent_irq;
	/* Serializes the mask registers, the event thread and the PM gate. */
	struct mutex irq_lock;
	struct delayed_work irq_retry;
	DECLARE_BITMAP(enabled, APPLE_PMIC_IRQS_MAX);	/* unmasked while awake */
	DECLARE_BITMAP(require_latched, APPLE_PMIC_EVENTS_MAX);
	DECLARE_BITMAP(wake, APPLE_PMIC_EVENTS_MAX);	/* unmasked while asleep */
	DECLARE_BITMAP(wake_only, APPLE_PMIC_EVENTS_MAX); /* apple,wake-events */
	DECLARE_BITMAP(sleep_armed, APPLE_PMIC_EVENTS_MAX); /* unmasked for this sleep */
	u8 mask[APPLE_PMIC_EVENT_BYTES_MAX];		/* as last written */
	u8 boot_mask[APPLE_PMIC_EVENT_BYTES_MAX];
	int wake_delta;			/* parent wake references to apply */
	unsigned long irq_window;
	unsigned int irq_burst;
	unsigned int retries;
	bool suspended;
	bool irq_held;
	bool removing;
	bool shutting_down;
	bool wake_only_armed;		/* wake_only unmasked for this sleep */
	bool parent_wake_armed;		/* our own wake reference on the line */
};

static bool apple_pmic_gpio_is_input(const struct apple_pmic_gpio_info *info,
				     unsigned int config)
{
	unsigned int mode = config & info->direction_mask;

	if (info->inputs_from_mode)
		return mode >= info->input_mode;
	return mode == info->input_mode;
}

static unsigned int d2186_gpio_config_reg(unsigned int offset)
{
	return D2186_GPIO_CFG_BASE + 2 * offset;
}

static unsigned int d2207_gpio_config_reg(unsigned int offset)
{
	if (offset < D2207_GPIO_SPLIT)
		return D2207_GPIO_CFG_0_16 + offset;

	return D2207_GPIO_CFG_17_20 + 3 * offset;
}

static unsigned int d2365_gpio_config_reg(unsigned int offset)
{
	if (offset < D2365_GPIO_SPLIT)
		return D2365_GPIO_CFG_0_17 + 2 * offset;

	return D2365_GPIO_CFG_18_23 + 6 * offset;
}

static unsigned int d2255_gpio_config_reg(unsigned int offset)
{
	if (offset < D2255_GPIO_SPLIT)
		return D2255_GPIO_CFG_0_16 + 2 * offset;

	return D2255_GPIO_CFG_17_20 + 6 * offset;
}

static const unsigned int d2333_gpio_config_regs[] = {
	0x900, 0x902, 0x904, 0x906, 0x908, 0x90a, 0x90c,
	0x90e, 0x910, 0x912, 0x914, 0x916, 0x918, 0x91a,
	0x91c, 0x91e, 0x920, 0x927, 0x92d, 0x933, 0x939,
};

static unsigned int d2333_gpio_config_reg(unsigned int offset)
{
	return d2333_gpio_config_regs[offset];
}

/* ---- PMU event interrupt controller ---- */

/* Write the mask bytes that differ from @unmasked. Caller holds irq_lock. */
static int apple_pmic_event_sync(struct apple_pmic_gpio *gpio,
				 const unsigned long *unmasked)
{
	const struct apple_pmic_event_info *ev = gpio->info->events;
	unsigned int byte, bit;
	int ret, err = 0;
	u8 mask;

	for (byte = 0; byte < ev->bytes; byte++) {
		mask = 0xff;
		for (bit = 0; bit < 8; bit++)
			if (test_bit(byte * 8 + bit, unmasked))
				mask &= ~BIT(bit);
		if (mask == gpio->mask[byte])
			continue;
		ret = regmap_write(gpio->regmap, ev->mask_base + byte, mask);
		if (ret)
			err = ret;
		else
			gpio->mask[byte] = mask;
	}
	return err;
}

static void apple_pmic_irq_bus_lock(struct irq_data *data)
{
	struct apple_pmic_gpio *gpio = irq_data_get_irq_chip_data(data);

	mutex_lock(&gpio->irq_lock);
}

static void apple_pmic_irq_bus_sync_unlock(struct irq_data *data)
{
	struct apple_pmic_gpio *gpio = irq_data_get_irq_chip_data(data);
	int delta = gpio->wake_delta;
	int ret;

	gpio->wake_delta = 0;
	/* Power-off preparation owns the PMIC masks after shutdown. */
	if (gpio->shutting_down) {
		mutex_unlock(&gpio->irq_lock);
		return;
	}
	/* No bus access between our suspend and resume callbacks. */
	if (!gpio->suspended) {
		ret = apple_pmic_event_sync(gpio, gpio->enabled);
		if (ret)
			dev_err_ratelimited(gpio->chip.parent,
					    "event mask write failed: %d\n", ret);
	}
	mutex_unlock(&gpio->irq_lock);

	/*
	 * A cascaded domain has no hierarchical parent for
	 * irq_chip_set_wake_parent(). Count the wake references on the shared
	 * PMU line here, outside the child descriptor lock, so that
	 * suspend_device_irqs() leaves that line armed.
	 */
	for (; delta > 0; delta--) {
		ret = irq_set_irq_wake(gpio->parent_irq, 1);
		if (ret)
			dev_err(gpio->chip.parent,
				"cannot arm the PMU interrupt for wake: %d\n", ret);
	}
	for (; delta < 0; delta++)
		irq_set_irq_wake(gpio->parent_irq, 0);
}

static void apple_pmic_irq_mask(struct irq_data *data)
{
	struct apple_pmic_gpio *gpio = irq_data_get_irq_chip_data(data);

	clear_bit(irqd_to_hwirq(data), gpio->enabled);
}

static void apple_pmic_irq_unmask(struct irq_data *data)
{
	struct apple_pmic_gpio *gpio = irq_data_get_irq_chip_data(data);

	set_bit(irqd_to_hwirq(data), gpio->enabled);
}

static int apple_pmic_irq_set_type(struct irq_data *data, unsigned int type)
{
	/*
	 * Events are latched; what triggers one (for a GPIO line, the edge
	 * configuration the boot firmware left) is not changed here.
	 */
	return type & IRQ_TYPE_LEVEL_MASK ? -EINVAL : 0;
}

/* Called with the bus lock held; the parent follows in sync_unlock. */
static int apple_pmic_irq_set_wake(struct irq_data *data, unsigned int on)
{
	struct apple_pmic_gpio *gpio = irq_data_get_irq_chip_data(data);
	irq_hw_number_t hwirq = irqd_to_hwirq(data);

	/* The line interrupt only runs while the system is awake. */
	if (hwirq >= gpio->nevents)
		return -EINVAL;
	/*
	 * The sleep mask was written in our suspend callback and the bus is
	 * not used again before resume: a wake request arriving now (a
	 * dedicated wake IRQ, armed at the start of the noirq phase) leaves
	 * its event masked. Its consumer must arm it in its own suspend.
	 */
	if (on && gpio->suspended && !test_bit(hwirq, gpio->wake))
		dev_dbg(gpio->chip.parent,
			"event 0x%lx armed for wake after the sleep mask was written: it cannot wake this sleep\n",
			hwirq);
	if (on && !test_bit(hwirq, gpio->wake)) {
		__set_bit(hwirq, gpio->wake);
		gpio->wake_delta++;
	} else if (!on && test_bit(hwirq, gpio->wake)) {
		__clear_bit(hwirq, gpio->wake);
		gpio->wake_delta--;
	}
	return 0;
}

static const struct irq_chip apple_pmic_irq_chip = {
	.name = "apple-pmic-event",
	.irq_bus_lock = apple_pmic_irq_bus_lock,
	.irq_bus_sync_unlock = apple_pmic_irq_bus_sync_unlock,
	.irq_mask = apple_pmic_irq_mask,
	.irq_unmask = apple_pmic_irq_unmask,
	.irq_set_type = apple_pmic_irq_set_type,
	.irq_set_wake = apple_pmic_irq_set_wake,
};

static void apple_pmic_allow_unknown_event(void *arg)
{
	struct irq_data *data = arg;
	struct apple_pmic_gpio *gpio = irq_data_get_irq_chip_data(data);

	clear_bit(irqd_to_hwirq(data), gpio->require_latched);
}

/* Some consumers need proof of completion, even during event read failures. */
int devm_apple_pmic_require_latched_event(struct device *dev, unsigned int irq)
{
	struct irq_data *data = irq_get_irq_data(irq);
	struct apple_pmic_gpio *gpio;
	unsigned int event;

	if (!data || irq_data_get_irq_chip(data) != &apple_pmic_irq_chip)
		return -EINVAL;
	gpio = irq_data_get_irq_chip_data(data);
	event = irqd_to_hwirq(data);
	if (event >= gpio->nevents)
		return -EINVAL;
	if (test_and_set_bit(event, gpio->require_latched))
		return -EBUSY;

	return devm_add_action_or_reset(dev, apple_pmic_allow_unknown_event, data);
}
EXPORT_SYMBOL_GPL(devm_apple_pmic_require_latched_event);

static int apple_pmic_irq_map(struct irq_domain *domain, unsigned int irq,
			      irq_hw_number_t hwirq)
{
	struct apple_pmic_gpio *gpio = domain->host_data;

	if (hwirq > gpio->nevents)
		return -EINVAL;
	/* Unmasked while awake, a hall sensor holds the PMU line. */
	if (hwirq < gpio->nevents && test_bit(hwirq, gpio->wake_only))
		return -EINVAL;

	irq_set_chip_data(irq, gpio);
	irq_set_chip_and_handler(irq, &apple_pmic_irq_chip, handle_simple_irq);
	irq_set_nested_thread(irq, 1);
	irq_set_parent(irq, gpio->parent_irq);
	irq_set_noprobe(irq);
	return 0;
}

static const struct irq_domain_ops apple_pmic_irq_domain_ops = {
	.map = apple_pmic_irq_map,
	.xlate = irq_domain_xlate_twocell,
};

/* Called with irq_lock held, including from the event thread. */
static void apple_pmic_irq_hold(struct apple_pmic_gpio *gpio, bool retry)
{
	if (!gpio->irq_held) {
		disable_irq_nosync(gpio->parent_irq);
		gpio->irq_held = true;
	}
	if (!retry || gpio->shutting_down)
		return;
	if (gpio->retries < APPLE_PMIC_IRQ_RETRIES) {
		gpio->retries++;
		mod_delayed_work(system_dfl_wq, &gpio->irq_retry,
				 msecs_to_jiffies(100 << gpio->retries));
	} else {
		dev_err(gpio->chip.parent,
			"PMU interrupt held until the next resume\n");
	}
}

static void apple_pmic_irq_retry(struct work_struct *work)
{
	struct apple_pmic_gpio *gpio = container_of(to_delayed_work(work),
						    struct apple_pmic_gpio,
						    irq_retry);

	mutex_lock(&gpio->irq_lock);
	if (!gpio->suspended && !gpio->removing && !gpio->shutting_down &&
	    gpio->irq_held) {
		gpio->irq_held = false;
		enable_irq(gpio->parent_irq);
	}
	mutex_unlock(&gpio->irq_lock);
}

/* May the event thread use the bus? Caller holds irq_lock. */
static bool apple_pmic_event_gate(struct apple_pmic_gpio *gpio)
{
	if (gpio->removing || gpio->shutting_down)
		return false;
	if (gpio->suspended) {
		/*
		 * resume_device_irqs() runs before our I2C ancestors resume.
		 * Leave the events latched and the level line held until
		 * ->resume. A wake event in the window before
		 * suspend_device_irqs() must abort the transition, as the armed
		 * interrupt does afterwards.
		 */
		if (!bitmap_empty(gpio->wake, gpio->nevents) ||
		    gpio->wake_only_armed)
			pm_system_wakeup();
		apple_pmic_irq_hold(gpio, false);
		return false;
	}
	return true;
}

static void apple_pmic_dispatch(struct apple_pmic_gpio *gpio,
				irq_hw_number_t hwirq)
{
	unsigned int child = irq_find_mapping(gpio->domain, hwirq);

	if (child)
		handle_nested_irq(child);
}

/*
 * Read (and so clear) the event block: @latched gets every set event,
 * @pending the ones with a consumer. Caller holds irq_lock.
 */
static int apple_pmic_event_read(struct apple_pmic_gpio *gpio,
				 unsigned long *latched, unsigned long *pending)
{
	const struct apple_pmic_event_info *ev = gpio->info->events;
	u8 events[APPLE_PMIC_EVENT_BYTES_MAX];
	unsigned int hwirq;
	int ret;

	bitmap_zero(latched, APPLE_PMIC_EVENTS_MAX);
	bitmap_zero(pending, APPLE_PMIC_EVENTS_MAX);
	ret = regmap_bulk_read(gpio->regmap, ev->status_base, events, ev->bytes);
	if (ret)
		return ret;

	for (hwirq = 0; hwirq < gpio->nevents; hwirq++)
		if (events[hwirq / 8] & BIT(hwirq % 8))
			__set_bit(hwirq, latched);
	bitmap_and(pending, latched, gpio->enabled, gpio->nevents);
	return 0;
}

/* Consumers may mask their interrupt, which takes the bus lock. */
static void apple_pmic_dispatch_events(struct apple_pmic_gpio *gpio,
				       const unsigned long *pending, bool confirmed)
{
	unsigned int hwirq;

	for_each_set_bit(hwirq, pending, gpio->nevents) {
		if (confirmed || !test_bit(hwirq, gpio->require_latched))
			apple_pmic_dispatch(gpio, hwirq);
	}
}

/*
 * Per assertion of the PMU line: first the consumers of the line itself,
 * then one read of the event block; every set event with a consumer is then
 * dispatched in ascending event order, so a consumer with several events
 * sees the lower-numbered ones first.
 *
 * When the events are unknown (read error, storm), every unmasked event is
 * dispatched unless its consumer requires a latched event. The others
 * treat a spurious call as "something may have changed". An assertion with nothing unmasked latched reaches only the
 * consumers of the line.
 */
static irqreturn_t apple_pmic_event_thread(int irq, void *data)
{
	struct apple_pmic_gpio *gpio = data;
	DECLARE_BITMAP(latched, APPLE_PMIC_EVENTS_MAX);
	DECLARE_BITMAP(pending, APPLE_PMIC_EVENTS_MAX);
	int ret;

	bitmap_zero(pending, APPLE_PMIC_EVENTS_MAX);

	mutex_lock(&gpio->irq_lock);
	if (!apple_pmic_event_gate(gpio))
		goto unlock;
	mutex_unlock(&gpio->irq_lock);

	/* Before the read, which takes an I2C transfer of the whole block. */
	if (test_bit(gpio->nevents, gpio->enabled))
		apple_pmic_dispatch(gpio, gpio->nevents);

	mutex_lock(&gpio->irq_lock);
	if (!apple_pmic_event_gate(gpio))
		goto unlock;

	if (time_after(jiffies, gpio->irq_window + HZ)) {
		gpio->irq_window = jiffies;
		gpio->irq_burst = 0;
	}
	if (++gpio->irq_burst > APPLE_PMIC_IRQ_BURST) {
		ret = -ELOOP;
		goto hold;
	}

	/* Reading the events clears them and releases the line. */
	ret = apple_pmic_event_read(gpio, latched, pending);
	if (ret)
		goto hold;
	gpio->retries = 0;
	mutex_unlock(&gpio->irq_lock);
	goto dispatch;

hold:
	dev_err_ratelimited(gpio->chip.parent,
			    "PMU event read failed or storm (%d), holding the line, retry %u/%u\n",
			    ret, gpio->retries + 1, APPLE_PMIC_IRQ_RETRIES);
	apple_pmic_irq_hold(gpio, true);
	bitmap_copy(pending, gpio->enabled, gpio->nevents);
	mutex_unlock(&gpio->irq_lock);

dispatch:
	apple_pmic_dispatch_events(gpio, pending, !ret);
	return IRQ_HANDLED;

unlock:
	mutex_unlock(&gpio->irq_lock);
	return IRQ_HANDLED;
}

static int apple_pmic_gpio_to_irq(struct gpio_chip *chip, unsigned int offset)
{
	struct apple_pmic_gpio *gpio = gpiochip_get_data(chip);
	unsigned int irq;

	irq = irq_create_mapping(gpio->domain,
				 gpio->info->events->gpio_event + offset);
	return irq ?: -ENXIO;
}

static void apple_pmic_event_restore_mask(void *data)
{
	struct apple_pmic_gpio *gpio = data;
	int ret;

	ret = regmap_bulk_write(gpio->regmap, gpio->info->events->mask_base,
				gpio->boot_mask, gpio->info->events->bytes);
	if (ret)
		dev_err(gpio->chip.parent, "failed to restore the event mask: %d\n", ret);
}

static void apple_pmic_event_remove_domain(void *data)
{
	struct apple_pmic_gpio *gpio = data;
	unsigned int hwirq, irq;

	for (hwirq = 0; hwirq <= gpio->nevents; hwirq++) {
		irq = irq_find_mapping(gpio->domain, hwirq);
		if (irq)
			irq_dispose_mapping(irq);
	}
	irq_domain_remove(gpio->domain);
}

static void apple_pmic_event_stop(void *data)
{
	struct apple_pmic_gpio *gpio = data;

	mutex_lock(&gpio->irq_lock);
	gpio->removing = true;
	mutex_unlock(&gpio->irq_lock);
	cancel_delayed_work_sync(&gpio->irq_retry);
	free_irq(gpio->parent_irq, gpio);
}

static void apple_pmic_wake_only_parse(struct apple_pmic_gpio *gpio)
{
	const struct apple_pmic_event_info *ev = gpio->info->events;
	struct device *dev = gpio->chip.parent;
	u32 events[APPLE_PMIC_EVENTS_MAX / 8];
	int count, i;

	count = device_property_count_u32(dev, "apple,wake-events");
	if (count <= 0)
		return;
	if (count > gpio->info->ngpio ||
	    device_property_read_u32_array(dev, "apple,wake-events", events,
					   count)) {
		dev_warn(dev, "ignoring unreadable apple,wake-events\n");
		return;
	}
	for (i = 0; i < count; i++) {
		if (events[i] < ev->gpio_event ||
		    events[i] >= ev->gpio_event + gpio->info->ngpio ||
		    events[i] >= gpio->nevents) {
			dev_warn(dev, "ignoring wake event 0x%x: not a GPIO event\n",
				 events[i]);
			continue;
		}
		__set_bit(events[i], gpio->wake_only);
	}
}

static int apple_pmic_event_probe(struct platform_device *pdev,
				  struct apple_pmic_gpio *gpio)
{
	const struct apple_pmic_event_info *ev = gpio->info->events;
	struct device *dev = &pdev->dev;
	u8 buf[APPLE_PMIC_EVENT_BYTES_MAX];
	int ret;

	if (!ev || !device_property_read_bool(dev, "interrupt-controller"))
		return 0;

	gpio->parent_irq = platform_get_irq(pdev, 0);
	if (gpio->parent_irq < 0)
		return gpio->parent_irq;
	gpio->nevents = ev->bytes * 8;
	apple_pmic_wake_only_parse(gpio);

	ret = devm_mutex_init(dev, &gpio->irq_lock);
	if (ret)
		return ret;
	INIT_DELAYED_WORK(&gpio->irq_retry, apple_pmic_irq_retry);

	ret = regmap_bulk_read(gpio->regmap, ev->mask_base, gpio->boot_mask,
			       ev->bytes);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the event mask\n");

	/* A failed bulk write can still change part of the mask. */
	ret = devm_add_action(dev, apple_pmic_event_restore_mask, gpio);
	if (ret)
		return ret;

	/* As iOS does at probe: mask all, unmask only what has a consumer. */
	memset(gpio->mask, 0xff, sizeof(gpio->mask));
	ret = regmap_bulk_write(gpio->regmap, ev->mask_base, gpio->mask,
				ev->bytes);
	if (ret)
		return dev_err_probe(dev, ret, "failed to mask the events\n");

	/* The events, then the line interrupt (hwirq nevents). */
	gpio->domain = irq_domain_create_linear(dev_fwnode(dev),
						gpio->nevents + 1,
						&apple_pmic_irq_domain_ops,
						gpio);
	if (!gpio->domain)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, apple_pmic_event_remove_domain,
				       gpio);
	if (ret)
		return ret;

	/* Drop stale events so the line is released before it goes live. */
	ret = regmap_bulk_read(gpio->regmap, ev->status_base, buf, ev->bytes);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the events\n");

	ret = request_threaded_irq(gpio->parent_irq, NULL,
				   apple_pmic_event_thread, IRQF_ONESHOT,
				   dev_name(dev), gpio);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to request the PMU interrupt\n");
	return devm_add_action_or_reset(dev, apple_pmic_event_stop, gpio);
}

static struct platform_driver d2365_gpio_driver;

bool apple_d2365_gpio_events_ready(struct device *dev)
{
	struct apple_pmic_gpio *gpio;

	if (dev->driver != &d2365_gpio_driver.driver)
		return false;
	gpio = dev_get_drvdata(dev);
	return gpio && gpio->domain;
}
EXPORT_SYMBOL_GPL(apple_d2365_gpio_events_ready);

void apple_d2365_gpio_quiesce(struct device *dev)
{
	struct apple_pmic_gpio *gpio = dev_get_drvdata(dev);

	if (!gpio->domain)
		return;

	/* Stop new reads and mask updates before the power-off handler runs. */
	mutex_lock(&gpio->irq_lock);
	gpio->shutting_down = true;
	apple_pmic_irq_hold(gpio, false);
	mutex_unlock(&gpio->irq_lock);

	/* Drain any thread which passed the gate before closing it. */
	synchronize_irq(gpio->parent_irq);
	cancel_delayed_work_sync(&gpio->irq_retry);
	/* Keep the IRQ allocated: devres still owns its eventual free_irq(). */
}
EXPORT_SYMBOL_GPL(apple_d2365_gpio_quiesce);

/*
 * Drop what latched while awake before the wake-only events are unmasked,
 * with the event thread stopped. Consumer events in that read are run as
 * the thread would have run them; a wake source among them ends this
 * transition, as it would once the line is armed.
 *
 * Some wake-only events are level events: a Smart Cover hall sensor latches
 * its event again at once for as long as it reads "open". Armed, such an
 * event would end the suspend immediately, and it has nothing to wake for
 * (the cover is already open). Read the block a second time and leave out
 * every wake-only event that latched again; @quiet gets the rest.
 */
static void apple_pmic_wake_only_drop(struct apple_pmic_gpio *gpio,
				      unsigned long *quiet)
{
	struct device *dev = gpio->chip.parent;
	DECLARE_BITMAP(latched, APPLE_PMIC_EVENTS_MAX);
	DECLARE_BITMAP(pending, APPLE_PMIC_EVENTS_MAX);
	DECLARE_BITMAP(again, APPLE_PMIC_EVENTS_MAX);
	int pass, ret;

	bitmap_copy(quiet, gpio->wake_only, gpio->nevents);
	for (pass = 0; pass < 2; pass++) {
		mutex_lock(&gpio->irq_lock);
		ret = apple_pmic_event_read(gpio, latched, pending);
		mutex_unlock(&gpio->irq_lock);
		if (ret) {
			/* Unknown: as the thread does, every consumer may have an event. */
			dev_warn(dev, "cannot drop the latched events: %d\n", ret);
			bitmap_copy(pending, gpio->enabled, gpio->nevents);
			bitmap_zero(latched, APPLE_PMIC_EVENTS_MAX);
		}
		if (bitmap_intersects(pending, gpio->wake, gpio->nevents))
			pm_system_wakeup();
		apple_pmic_dispatch_events(gpio, pending, !ret);
		if (pass && bitmap_and(again, latched, gpio->wake_only, gpio->nevents)) {
			bitmap_andnot(quiet, quiet, again, gpio->nevents);
			dev_dbg(dev, "%*pb: wake-only events active now, not armed\n",
				gpio->nevents, again);
		}
	}
}

static int apple_pmic_gpio_suspend(struct device *dev)
{
	struct apple_pmic_gpio *gpio = dev_get_drvdata(dev);
	DECLARE_BITMAP(armed, APPLE_PMIC_EVENTS_MAX);
	DECLARE_BITMAP(quiet, APPLE_PMIC_EVENTS_MAX);
	bool wake_only = false, gated = false;
	int ret;

	if (!gpio->domain)
		return 0;

	cancel_delayed_work_sync(&gpio->irq_retry);
	bitmap_zero(quiet, APPLE_PMIC_EVENTS_MAX);
	if (!bitmap_empty(gpio->wake_only, gpio->nevents)) {
		gated = true;
		disable_irq(gpio->parent_irq);
		apple_pmic_wake_only_drop(gpio, quiet);
		wake_only = !bitmap_empty(quiet, gpio->nevents);
	}

	mutex_lock(&gpio->irq_lock);
	/* Only wake-enabled events may pull the line while asleep. */
	bitmap_or(armed, gpio->wake, quiet, gpio->nevents);
	ret = apple_pmic_event_sync(gpio, armed);
	if (ret)
		goto unwind;
	bitmap_copy(gpio->sleep_armed, armed, gpio->nevents);
	gpio->suspended = true;
	gpio->wake_only_armed = wake_only;
	mutex_unlock(&gpio->irq_lock);
	if (gated)
		enable_irq(gpio->parent_irq);
	/* A thread that passed the gate before it closed has finished now. */
	synchronize_irq(gpio->parent_irq);

	if (wake_only) {
		/* No child interrupt takes a wake reference for these. */
		ret = irq_set_irq_wake(gpio->parent_irq, 1);
		if (ret) {
			dev_err(dev, "cannot arm the PMU interrupt for wake: %d\n",
				ret);
			mutex_lock(&gpio->irq_lock);
			gpio->suspended = false;
			gpio->wake_only_armed = false;
			bitmap_zero(gpio->sleep_armed, APPLE_PMIC_EVENTS_MAX);
			goto unwind_enabled;
		}
		gpio->parent_wake_armed = true;
	}
	return 0;

unwind:
	/* resume() will not run for this device: mask the halls again here. */
	if (gated)
		enable_irq(gpio->parent_irq);
unwind_enabled:
	if (apple_pmic_event_sync(gpio, gpio->enabled))
		dev_err(dev, "event mask restore failed\n");
	/* A line held while gated is not re-enabled by a resume of ours. */
	if (gpio->irq_held) {
		gpio->irq_held = false;
		enable_irq(gpio->parent_irq);
	}
	mutex_unlock(&gpio->irq_lock);
	return ret;
}

/*
 * Every event unmasked for the sleep can end it, and the PM core can only
 * name the PMU line (one interrupt for all of them). Read the block here,
 * still gated, so the log names the events that ended the sleep; the others
 * latched in sleep (a hall line that moves with the sleep power state, a
 * charger status event) could not have woken it and are named apart.
 */
static void apple_pmic_wake_report(struct apple_pmic_gpio *gpio,
				   const unsigned long *latched)
{
	struct device *dev = gpio->chip.parent;
	DECLARE_BITMAP(woke, APPLE_PMIC_EVENTS_MAX);
	DECLARE_BITMAP(other, APPLE_PMIC_EVENTS_MAX);

	bitmap_and(woke, latched, gpio->sleep_armed, gpio->nevents);
	bitmap_andnot(other, latched, gpio->sleep_armed, gpio->nevents);
	if (!bitmap_empty(woke, gpio->nevents))
		dev_dbg(dev, "wake: PMU event(s) %*pbl\n", gpio->nevents, woke);
	if (!bitmap_empty(other, gpio->nevents))
		dev_dbg(dev, "PMU event(s) %*pbl latched in sleep, not armed\n",
			gpio->nevents, other);
}

static int apple_pmic_gpio_resume(struct device *dev)
{
	struct apple_pmic_gpio *gpio = dev_get_drvdata(dev);
	DECLARE_BITMAP(latched, APPLE_PMIC_EVENTS_MAX);
	DECLARE_BITMAP(pending, APPLE_PMIC_EVENTS_MAX);
	bool armed, read = false;
	int ret;

	if (!gpio->domain)
		return 0;

	/* Our I2C ancestors have completed their resume callbacks. */
	mutex_lock(&gpio->irq_lock);
	ret = apple_pmic_event_sync(gpio, gpio->enabled);
	if (ret)
		dev_warn(dev, "event mask write failed: %d\n", ret);
	armed = !bitmap_empty(gpio->sleep_armed, gpio->nevents);
	gpio->wake_only_armed = false;
	bitmap_zero(pending, APPLE_PMIC_EVENTS_MAX);
	if (armed) {
		/* Still gated: the thread cannot take the wake reason first. */
		read = !apple_pmic_event_read(gpio, latched, pending);
		if (read)
			apple_pmic_wake_report(gpio, latched);
	}
	bitmap_zero(gpio->sleep_armed, APPLE_PMIC_EVENTS_MAX);
	gpio->suspended = false;
	gpio->retries = 0;
	/* An event that arrived while gated is still latched, unless read here. */
	if (gpio->irq_held) {
		gpio->irq_held = false;
		enable_irq(gpio->parent_irq);
	}
	mutex_unlock(&gpio->irq_lock);

	if (armed) {
		if (!read) {
			/* Unknown: every consumer may have an event. */
			bitmap_copy(pending, gpio->enabled, gpio->nevents);
		}
		if (gpio->parent_wake_armed) {
			irq_set_irq_wake(gpio->parent_irq, 0);
			gpio->parent_wake_armed = false;
		}
		apple_pmic_dispatch_events(gpio, pending, read);
	}
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(apple_pmic_gpio_pm_ops, apple_pmic_gpio_suspend,
				apple_pmic_gpio_resume);

/* ---- GPIO ---- */

/* D2401: only alter the level/function bits used by native _setGPIOFunction. */
static bool apple_pmic_gpio_is_boot_output(const struct apple_pmic_gpio_info *info,
					   unsigned int config)
{
	unsigned int mode = config & info->direction_mask;

	if (info->output_any_mode)
		return mode != info->input_mode;

	return mode == info->output_mode;
}

static int apple_pmic_gpio_set_boot_output(struct apple_pmic_gpio *gpio,
					   unsigned int offset, int value)
{
	const struct apple_pmic_gpio_info *info = gpio->info;
	unsigned int config;
	int ret;

	ret = regmap_read(gpio->regmap, info->config_reg(offset), &config);
	if (ret)
		return ret;
	if (info->has_idle_mode &&
	    (config & info->direction_mask) == info->idle_mode) {
		dev_dbg(gpio->chip.parent,
			"line %u config %#04x, claimed as output, level %d\n",
			offset, config, !!value);
		return regmap_update_bits(gpio->regmap,
					  info->config_reg(offset),
					  info->direction_mask |
					  info->value_mask,
					  info->output_mode |
					  (value ? info->value_mask : 0));
	}
	if (!apple_pmic_gpio_is_boot_output(info, config))
		return -EOPNOTSUPP;

	dev_dbg(gpio->chip.parent, "line %u config %#04x, level %d\n",
		offset, config, !!value);

	return regmap_update_bits(gpio->regmap, info->config_reg(offset),
				  info->output_update_mask,
				  value ? info->value_mask : 0);
}

static int apple_pmic_gpio_get_direction(struct gpio_chip *chip,
					 unsigned int offset)
{
	struct apple_pmic_gpio *gpio = gpiochip_get_data(chip);
	const struct apple_pmic_gpio_info *info = gpio->info;
	unsigned int value;
	int ret;

	if (info->input_only)
		return GPIO_LINE_DIRECTION_IN;

	ret = regmap_read(gpio->regmap, info->config_reg(offset), &value);
	if (ret)
		return ret;
	if (value & info->function_mask)
		return -EINVAL;
	if (info->preserve_boot_direction) {
		if (apple_pmic_gpio_is_boot_output(info, value))
			return GPIO_LINE_DIRECTION_OUT;
		if (info->input_base && apple_pmic_gpio_is_input(info, value))
			return GPIO_LINE_DIRECTION_IN;
		return -EOPNOTSUPP;
	}

	if (apple_pmic_gpio_is_input(info, value))
		return GPIO_LINE_DIRECTION_IN;
	if ((value & info->direction_mask) == info->output_mode)
		return GPIO_LINE_DIRECTION_OUT;

	return -EINVAL;
}

static int apple_pmic_gpio_direction_input(struct gpio_chip *chip,
					   unsigned int offset)
{
	struct apple_pmic_gpio *gpio = gpiochip_get_data(chip);
	const struct apple_pmic_gpio_info *info = gpio->info;
	unsigned int value;
	int ret;

	if (info->input_only)
		return 0;
	if (info->preserve_boot_direction) {
		if (!info->input_base)
			return -EOPNOTSUPP;
		ret = regmap_read(gpio->regmap, info->config_reg(offset),
				  &value);
		if (ret)
			return ret;
		return apple_pmic_gpio_is_input(info, value) ? 0 : -EOPNOTSUPP;
	}

	/* As iOS: an input stays as it is, a mode change keeps bits 4:0. */
	if (info->inputs_from_mode) {
		ret = regmap_read(gpio->regmap, info->config_reg(offset),
				  &value);
		if (ret)
			return ret;
		if (apple_pmic_gpio_is_input(info, value))
			return 0;
		return regmap_update_bits(gpio->regmap,
					  info->config_reg(offset),
					  info->direction_mask,
					  info->input_mode);
	}

	return regmap_update_bits(gpio->regmap,
				  info->config_reg(offset),
				  info->direction_mask | info->value_mask,
				  info->input_mode);
}

static int apple_pmic_gpio_direction_output(struct gpio_chip *chip,
					    unsigned int offset, int value)
{
	struct apple_pmic_gpio *gpio = gpiochip_get_data(chip);
	const struct apple_pmic_gpio_info *info = gpio->info;

	if (info->input_only)
		return -EOPNOTSUPP;
	if (info->preserve_boot_direction)
		return apple_pmic_gpio_set_boot_output(gpio, offset, value);

	return regmap_update_bits(gpio->regmap,
				  info->config_reg(offset),
				  info->direction_mask | info->value_mask,
				  info->output_mode |
				  (value ? info->value_mask : 0));
}

static int apple_pmic_gpio_get(struct gpio_chip *chip, unsigned int offset)
{
	struct apple_pmic_gpio *gpio = gpiochip_get_data(chip);
	const struct apple_pmic_gpio_info *info = gpio->info;
	unsigned int value;
	int ret;

	if (info->input_only)
		goto read_input;
	ret = regmap_read(gpio->regmap, info->config_reg(offset), &value);
	if (ret)
		return ret;
	if (info->preserve_boot_direction) {
		if (apple_pmic_gpio_is_boot_output(info, value))
			return !!(value & info->value_mask);
		if (info->input_base && apple_pmic_gpio_is_input(info, value))
			goto read_input;
		return -EOPNOTSUPP;
	}
	if ((value & info->direction_mask) == info->output_mode)
		return !!(value & info->value_mask);
	if (!apple_pmic_gpio_is_input(info, value))
		return -EINVAL;

read_input:
	ret = regmap_read(gpio->regmap, info->input_base + offset / 8,
			  &value);
	if (ret)
		return ret;

	return !!(value & BIT(offset % 8));
}

static int apple_pmic_gpio_set(struct gpio_chip *chip, unsigned int offset,
			       int value)
{
	struct apple_pmic_gpio *gpio = gpiochip_get_data(chip);
	const struct apple_pmic_gpio_info *info = gpio->info;

	if (info->input_only)
		return -EOPNOTSUPP;
	if (info->preserve_boot_direction)
		return apple_pmic_gpio_set_boot_output(gpio, offset, value);

	return regmap_update_bits(gpio->regmap,
				  info->config_reg(offset),
				  info->value_mask,
				  value ? info->value_mask : 0);
}

static int apple_pmic_gpio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_pmic_gpio *gpio;
	int ret;

	gpio = devm_kzalloc(dev, sizeof(*gpio), GFP_KERNEL);
	if (!gpio)
		return -ENOMEM;
	platform_set_drvdata(pdev, gpio);

	gpio->info = device_get_match_data(dev);
	if (!gpio->info)
		return -EINVAL;

	gpio->regmap = dev_get_regmap(dev->parent, NULL);
	if (!gpio->regmap)
		return dev_err_probe(dev, -ENODEV, "parent regmap unavailable\n");
	gpio->chip.parent = dev;

	ret = apple_pmic_event_probe(pdev, gpio);
	if (ret)
		return ret;
	/*
	 * A PMIC described only by its PMU events has no GPIO chip, nor has a
	 * D2089 node that is no GPIO controller.
	 */
	if (!gpio->info->ngpio ||
	    !device_property_read_bool(dev, "gpio-controller"))
		return 0;

	gpio->chip.label = gpio->info->label;
	gpio->chip.owner = THIS_MODULE;
	gpio->chip.base = -1;
	gpio->chip.ngpio = gpio->info->ngpio;
	gpio->chip.can_sleep = true;
	gpio->chip.get_direction = apple_pmic_gpio_get_direction;
	gpio->chip.direction_input = apple_pmic_gpio_direction_input;
	gpio->chip.direction_output = apple_pmic_gpio_direction_output;
	gpio->chip.get = apple_pmic_gpio_get;
	gpio->chip.set = apple_pmic_gpio_set;
	/* Only where the event of each line is known. */
	if (gpio->domain && gpio->info->events->gpio_event)
		gpio->chip.to_irq = apple_pmic_gpio_to_irq;

	return devm_gpiochip_add_data(dev, &gpio->chip, gpio);
}

static const struct apple_pmic_event_info d2089_event_info = {
	.status_base = D2089_EVENTS,
	.mask_base = D2089_EVENT_MASK,
	.bytes = D2089_EVENT_BYTES,
};

static const struct apple_pmic_gpio_info d2089_gpio_info = {
	.label = "d2089-pmic-gpio",
	.ngpio = D2089_NGPIO,
	.input_base = 0x63,
	.value_mask = D2207_GPIO_VALUE,
	.direction_mask = D2207_GPIO_MODE_MASK,
	.input_mode = D2207_GPIO_INPUT,
	.output_mode = D2207_GPIO_OUTPUT,
	.inputs_from_mode = true,
	.config_reg = d2207_gpio_config_reg,
	.events = &d2089_event_info,
};

static const struct apple_pmic_event_info d2045_event_info = {
	.status_base = D2089_EVENTS,
	.mask_base = D2089_EVENT_MASK,
	.bytes = D2045_EVENT_BYTES,
};

static const struct apple_pmic_gpio_info d2045_gpio_info = {
	.label = "d2045-pmic-gpio",
	.ngpio = D2045_NGPIO,
	.input_base = 0x63,
	.value_mask = D2207_GPIO_VALUE,
	.direction_mask = D2207_GPIO_MODE_MASK,
	.input_mode = D2207_GPIO_INPUT,
	.output_mode = D2207_GPIO_OUTPUT,
	.inputs_from_mode = true,
	.config_reg = d2207_gpio_config_reg,
	.events = &d2045_event_info,
};

static const struct apple_pmic_event_info d2186_event_info = {
	.status_base = D2186_EVENTS,
	.mask_base = D2186_EVENT_MASK,
	.bytes = D2186_EVENT_BYTES,
	.gpio_event = D2186_GPIO_EVENT,
};

static const struct apple_pmic_gpio_info d2186_gpio_info = {
	.label = "d2186-pmic-gpio",
	.ngpio = 21,
	.input_base = 0x63,
	.value_mask = D2186_GPIO_VALUE,
	.direction_mask = D2186_GPIO_MODE_MASK,
	.input_mode = D2186_GPIO_INPUT,
	.output_mode = D2186_GPIO_OUTPUT,
	.config_reg = d2186_gpio_config_reg,
	.events = &d2186_event_info,
};

static const struct apple_pmic_event_info d2207_event_info = {
	.status_base = D2207_EVENTS,
	.mask_base = D2207_EVENT_MASK,
	.bytes = D2207_EVENT_BYTES,
	.gpio_event = D2207_GPIO_EVENT,
};

static const struct apple_pmic_gpio_info d2207_gpio_info = {
	.label = "d2207-pmic-gpio",
	.ngpio = 21,
	.input_base = 0x63,
	.value_mask = D2207_GPIO_VALUE,
	.direction_mask = D2207_GPIO_MODE_MASK,
	.input_mode = D2207_GPIO_INPUT,
	.output_mode = D2207_GPIO_OUTPUT,
	.config_reg = d2207_gpio_config_reg,
	.events = &d2207_event_info,
};

static const struct apple_pmic_gpio_info d2255_gpio_info = {
	.label = "d2255-pmic-gpio",
	.ngpio = 21,
	.input_base = 0x186,
	.value_mask = D2333_GPIO_VALUE,
	.direction_mask = D2333_GPIO_DIRECTION_MASK,
	.input_mode = D2333_GPIO_INPUT,
	.output_mode = D2333_GPIO_OUTPUT,
	.config_reg = d2255_gpio_config_reg,
	/*
	 * iOS AppleD2255PMU counts any mode from 0x40 up as an output and
	 * drives one only through cfg = (cfg & ~0x19) | level; on boards
	 * without an ADT gpio-pin-config it never writes bits 7:6.
	 */
	.preserve_boot_direction = true,
	.output_any_mode = true,
	.output_update_mask = BIT(4) | BIT(3) | BIT(0),
};

/*
 * Aria/D2257 (A9X): 31 event bytes at 0x140/0x1c0 (248 events),
 * GPIO line N is event 0x30 + N, and ADC completion is event 184 (0xb8).
 */
static const struct apple_pmic_event_info d2257_event_info = {
	.status_base = 0x140,
	.mask_base = 0x1c0,
	.bytes = 31,
	.gpio_event = 0x30,
};

/*
 * D2257 has 22 GPIOs whose input levels sit at 0x186 (eight lines per byte)
 * and whose configuration slots match the D2365's split layout (0x900 + 2*n
 * for lines 0..17, 0x8bc + 6*n for lines 18..21). iOS AppleD2257PMU counts
 * any mode from 0x40 up as an output and drives one via
 * cfg = (cfg & ~0x19) | level, preserving boot-configured directions.
 */
static const struct apple_pmic_gpio_info d2257_gpio_info = {
	.label = "d2257-pmic-gpio",
	.ngpio = 22,
	.input_base = 0x186,
	.value_mask = D2333_GPIO_VALUE,
	.direction_mask = D2333_GPIO_DIRECTION_MASK,
	.input_mode = D2333_GPIO_INPUT,
	.output_mode = D2333_GPIO_OUTPUT,
	.config_reg = d2365_gpio_config_reg,
	.preserve_boot_direction = true,
	.output_any_mode = true,
	.output_update_mask = BIT(4) | BIT(3) | BIT(0),
	.events = &d2257_event_info,
};

/*
 * D2333 (A10 iPhones): 28 event registers from 0x140, masks 0x80 above, the
 * PMU GPIOs from event 48 on. The RTC alarm is event 16.
 */
static const struct apple_pmic_event_info d2333_event_info = {
	.status_base = 0x140,
	.mask_base = 0x1c0,
	.bytes = 28,
	.gpio_event = 0x30,
};

static const struct apple_pmic_gpio_info d2333_gpio_info = {
	.label = "d2333-pmic-gpio",
	.ngpio = ARRAY_SIZE(d2333_gpio_config_regs),
	.input_base = 0x186,
	.value_mask = D2333_GPIO_VALUE,
	.direction_mask = D2333_GPIO_DIRECTION_MASK,
	.input_mode = D2333_GPIO_INPUT,
	.output_mode = D2333_GPIO_OUTPUT,
	.config_reg = d2333_gpio_config_reg,
	.events = &d2333_event_info,
};

static const struct apple_pmic_event_info d2365_event_info = {
	.status_base = D2365_EVENTS,
	.mask_base = D2365_EVENT_MASK,
	.bytes = D2365_EVENT_BYTES,
	.gpio_event = D2365_GPIO_EVENT,
};

static const struct apple_pmic_event_info d2355_event_info = {
	.status_base = 0x060,
	.mask_base = 0x0a0,
	.bytes = 10,
};

/* The D2355 charger PMU: events only, as on the D2089. */
static const struct apple_pmic_gpio_info d2355_gpio_info = {
	.label = "d2355-pmic-gpio",
	.events = &d2355_event_info,
};

/*
 * The D2231 charger PMU of the 12.9-inch A9X iPad Pro, as iOS 16
 * AppleD2231Charger (an AppleDialogPMU) accesses it: it reads the 6 event
 * bytes at 0x50 without writing them back, which clears them, and sets the
 * 6 mask bytes at 0x70 to all ones at start (set = masked). Events only.
 */
static const struct apple_pmic_event_info d2231_event_info = {
	.status_base = 0x50,
	.mask_base = 0x70,
	.bytes = 6,
};

static const struct apple_pmic_gpio_info d2231_gpio_info = {
	.label = "d2231-pmic-gpio",
	.events = &d2231_event_info,
};

/* GPIO N is event 0x30 + N, as on the D2365 (ADT /buttons hall sensors). */
static const struct apple_pmic_event_info d2400_event_info = {
	.status_base = 0x140,
	.mask_base = 0x1c0,
	.bytes = 32,
	.gpio_event = 0x30,
};

/*
 * D2400: the input levels at 0x186, eight lines per byte, as on the D2333
 * and D2365. Its configuration registers are not known, so the lines are
 * inputs as the boot loader left them (the Smart Cover hall sensors on
 * GPIO 0 and 10 of the iPad Pro 2 boards, ADT /buttons).
 */
static const struct apple_pmic_gpio_info d2400_gpio_info = {
	.label = "d2400-pmic-gpio",
	.ngpio = 16,
	.input_base = 0x186,
	.input_only = true,
	.events = &d2400_event_info,
};

static const struct apple_pmic_gpio_info d2365_gpio_info = {
	.label = "d2365-pmic-gpio",
	.ngpio = 24,
	.input_base = 0x186,
	.value_mask = D2365_GPIO_VALUE,
	.direction_mask = D2365_GPIO_INPUT | D2365_GPIO_FUNCTION,
	.input_mode = D2365_GPIO_INPUT,
	.output_mode = 0,
	.function_mask = D2365_GPIO_FUNCTION,
	.config_reg = d2365_gpio_config_reg,
	.events = &d2365_event_info,
};

/*
 * Autumn/D2401 has 20 GPIOs with linear, two-byte configuration slots.
 * J120 radio enables inherit mode 0x80. Direction switching is not established;
 * preserve that mode, reject other modes and leave the PMU event block alone.
 * On J105a booted through checkm8, the Wi-Fi enable (line 0) and Bluetooth
 * power (line 3) are left at mode 0x40 (config 0x40 0x08). Writing mode 0x80
 * there made the BCM4357's Bluetooth answer on UART4, so a line in mode 0x40
 * is claimed as an output in mode 0x80 when a consumer asks for one.
 */
static unsigned int d2401_gpio_config_reg(unsigned int offset)
{
	return 0x900 + 2 * offset;
}

static const struct apple_pmic_gpio_info d2401_gpio_info = {
	.label = "d2401-pmic-gpio",
	.ngpio = 20,
	.value_mask = BIT(0),
	.direction_mask = GENMASK(7, 6),
	.output_mode = BIT(7),
	.idle_mode = BIT(6),
	.has_idle_mode = true,
	.config_reg = d2401_gpio_config_reg,
	.preserve_boot_direction = true,
	.output_update_mask = BIT(4) | BIT(3) | BIT(0),
};

static const struct of_device_id d2365_gpio_of_match[] = {
	{
		.compatible = "apple,d2045-pmic-gpio",
		.data = &d2045_gpio_info,
	},
	{
		.compatible = "apple,d2089-pmic-gpio",
		.data = &d2089_gpio_info,
	},
	{
		.compatible = "apple,d2186-pmic-gpio",
		.data = &d2186_gpio_info,
	},
	{
		.compatible = "apple,d2231-pmic-gpio",
		.data = &d2231_gpio_info,
	},
	{
		.compatible = "apple,d2355-pmic-gpio",
		.data = &d2355_gpio_info,
	},
	{
		.compatible = "apple,d2400-pmic-gpio",
		.data = &d2400_gpio_info,
	},
	{
		.compatible = "apple,d2401-pmic-gpio",
		.data = &d2401_gpio_info,
	},
	{
		.compatible = "apple,d2207-pmic-gpio",
		.data = &d2207_gpio_info,
	},
	{
		.compatible = "apple,d2255-pmic-gpio",
		.data = &d2255_gpio_info,
	},
	{
		.compatible = "apple,d2257-pmic-gpio",
		.data = &d2257_gpio_info,
	},
	{
		.compatible = "apple,d2333-pmic-gpio",
		.data = &d2333_gpio_info,
	},
	{
		.compatible = "apple,d2365-pmic-gpio",
		.data = &d2365_gpio_info,
	},
	{ }
};
MODULE_DEVICE_TABLE(of, d2365_gpio_of_match);

static struct platform_driver d2365_gpio_driver = {
	.probe = apple_pmic_gpio_probe,
	.driver = {
		.name = "apple-d2365-pmic-gpio",
		.of_match_table = d2365_gpio_of_match,
		.pm = pm_sleep_ptr(&apple_pmic_gpio_pm_ops),
	},
};
module_platform_driver(d2365_gpio_driver);

MODULE_DESCRIPTION("Apple A7/A8/A8X/A9/A10 PMIC GPIO and event interrupt driver");
MODULE_LICENSE("GPL");
