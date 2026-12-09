// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple S5L894x watchdog counter -- CPU frequency calibration.
 *
 * This file used to try to build a clockevent out of the watchdog's bark.  That
 * is a dead end on this silicon, and the negative result is worth keeping:
 *
 *   0x3F103020 is the WHOLE watchdog.  WD0/WD1 at +0x000/+0x010, which later
 *   revisions of this IP have, do not exist here: writes are dropped and reads
 *   return 0.  The ADT's reg = 0x0F103020 size 0x10 was literally the device.
 *
 *   +0x00 CUR_TIME   free-running at 24 MHz, writable
 *   +0x04 BITE_TIME  works: armed with CTRL bit 2 and a 30 s compare, the
 *                    machine reset on schedule -- so the COMPARATOR IS FINE
 *   +0x08 BARK_TIME  second compare
 *   +0x0c CTRL       implemented-bit mask 0x0d; bit 1 is write-1-clear status,
 *                    bit 2 is RESET_EN (proven), bits 0 and 3 stick but do
 *                    nothing observable
 *
 *   Every combination of {compare at +0x04 or +0x08} x {CTRL 0x1, 0x8, 0x9,
 *   0xc} was tried: IRQ_STATUS never latched and AIC hwirq 4 never fired.  The
 *   PMGR gate for the wdt's clock-id 4 reads 0x2ff (on), so it is not gating,
 *   and a scan of all 7168 words of the PMGR window found this counter to be
 *   the only free-running register in the entire 28 KB.  The compare and reset
 *   halves work; the interrupt half simply is not wired on wdt-version 1.
 *
 * What the counter is still good for: it is an exact, known 24 MHz reference,
 * which is precisely what this platform lacked.  PMCCNTR's rate was a hardcoded
 * "fixed 1 GHz guess" that made all wall-clock time wrong.  Measuring PMCCNTR
 * against this counter gives the real CPU frequency, which then feeds both the
 * clocksource and the PMU clockevent.
 *
 * The 24 MHz figure is not a datasheet number: BITE_TIME = 0x2aea5400
 * (719,479,296 ticks) reset the machine in exactly 30 s => 23.98 MHz.
 */

#define pr_fmt(fmt) "apple-wdt: " fmt

#include <linux/clocksource.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/printk.h>
#include <linux/reboot.h>
#include <linux/seq_file.h>
#include <linux/suspend.h>
#include <linux/sched_clock.h>
#include <linux/watchdog.h>

#include <asm/delay.h>
#include <linux/processor.h>

#define WDT_CUR_TIME		0x00
#define WDT_BITE_TIME		0x04
#define WDT_CTRL		0x0c
#define WDT_CTRL_RESET_EN	BIT(2)
#define WDT_CTRL_ENABLE		BIT(3)
#define APPLE_WDT_REF_HZ	24000000UL

static inline u32 apple_pmccntr(void)
{
	u32 v;

	asm volatile("mrc p15, 0, %0, c9, c13, 0" : "=r"(v));
	return v;
}

/*
 * The mapping is kept for the lifetime of the system: this counter is the
 * clocksource.  NOTHING writes CUR_TIME any more -- the clockevent attempt that
 * used to zero it on every arm is gone -- so it is a pure free-running counter.
 * Do not poke 0x3F103020 from userspace unless you want to break wall time.
 */
static void __iomem *wdt_base;

static u64 notrace apple_wdt_sched_read(void)
{
	return readl_relaxed(wdt_base + WDT_CUR_TIME);
}

static u64 apple_wdt_cs_read(struct clocksource *cs)
{
	return readl_relaxed(wdt_base + WDT_CUR_TIME);
}

static struct clocksource apple_wdt_cs = {
	.name	= "apple-wdt-24m",
	/* Above pmccntr (250).  PMCCNTR counts CPU cycles and therefore STOPS in
	 * WFI: with it as the clocksource, ktime only advanced while the system
	 * was busy, so sleep(1) took 13 real seconds of mostly-idle time before
	 * the kernel agreed a second had passed.  This counter runs off the 24 MHz
	 * reference and does not care what the core is doing. */
	.rating	= 350,
	.read	= apple_wdt_cs_read,
	.mask	= CLOCKSOURCE_MASK(32),
	.flags	= CLOCK_SOURCE_IS_CONTINUOUS,
};

static unsigned long apple_wdt_delay_read(void)
{
	return readl_relaxed(wdt_base + WDT_CUR_TIME);
}

/* udelay's timer too: one counter for every CPU.  PMCCNTR, which had this job,
 * is each core's own cycle counter -- and not even running on CPU1, whose
 * first udelay would then spin for ever. */
static struct delay_timer apple_wdt_delay = {
	.read_current_timer	= apple_wdt_delay_read,
	.freq			= APPLE_WDT_REF_HZ,
};

/*
 * The A6 family's watchdog counter runs only while WDT_CTRL_ENABLE is set,
 * and its bite needs ENABLE with RESET_EN.  The A6X (S5L8955X) is of that
 * family -- its ADT pmgr names "pmgr,s5l8950x" after its own -- and has the
 * same wdt-version 1 block, so it gets the A6's handling too.
 */
static bool apple_wdt_counter_gated(void)
{
	return of_machine_is_compatible("apple,s5l8950x") ||
	       of_machine_is_compatible("apple,s5l8955x");
}

/*
 * Map the watchdog's 24 MHz counter (once). The A5 does this from the CPU
 * calibration; the A6 has no cycle counter to calibrate, so its clocksource
 * init maps it here directly.
 */
static bool __init apple_wdt_map(void)
{
	struct device_node *np;

	if (wdt_base)
		return true;
	np = of_find_compatible_node(NULL, NULL, "apple,s5l8940x-wdt-timer");
	if (!np) {
		pr_err("no wdt node\n");
		return false;
	}

	wdt_base = of_iomap(np, 0);
	of_node_put(np);
	if (!wdt_base) {
		pr_err("cannot map wdt counter\n");
		return false;
	}

	/*
	 * On S5L8950X (A6), WDT_CUR_TIME only ticks while WDT_CTRL_ENABLE (bit 3)
	 * is set. If the bootloader left CTRL=0 (no watchdog armed), enable the
	 * counter without RESET_EN so calibration and the clocksource tick; if
	 * a boot watchdog is already armed (0xc), leave it intact.
	 */
	if (apple_wdt_counter_gated()) {
		u32 ctrl = readl_relaxed(wdt_base + WDT_CTRL);

		if (!(ctrl & WDT_CTRL_ENABLE)) {
			writel(ctrl | WDT_CTRL_ENABLE, wdt_base + WDT_CTRL);
			(void)readl(wdt_base + WDT_CTRL);
		}
	}
	return true;
}

/**
 * apple_s5l_wdt_clocksource_init - wall time that survives idle
 *
 * Also takes over sched_clock for the same reason.  sched_clock_register()
 * refuses a lower rate than one already registered, so pmccntr.c must not
 * register it first -- see the comment there.
 */
void __init apple_s5l_wdt_clocksource_init(void)
{
	if (!apple_wdt_map()) {
		pr_err("CS: counter not mapped, wall time stays on PMCCNTR (wrong in idle)\n");
		return;
	}

	clocksource_register_hz(&apple_wdt_cs, APPLE_WDT_REF_HZ);
	sched_clock_register(apple_wdt_sched_read, 32, APPLE_WDT_REF_HZ);
	register_current_timer_delay(&apple_wdt_delay);
	pr_err("CS: 24 MHz watchdog counter is now the clocksource, sched_clock and delay timer\n");
}

/**
 * apple_s5l_calibrate_cpu_hz - measure PMCCNTR against the 24 MHz watchdog counter
 *
 * Must run with the cycle counter already enabled.  Returns 0 if the watchdog
 * node is missing, in which case the caller should fall back to its guess.
 */
unsigned long __init apple_s5l_calibrate_cpu_hz(void)
{
	u32 w0, w1, c0, c1, wd, cd;
	u64 hz;

	if (!apple_wdt_map())
		return 0;

	/* ~50 ms of reference ticks is plenty and costs nothing at boot. */
	w0 = readl_relaxed(wdt_base + WDT_CUR_TIME);
	c0 = apple_pmccntr();
	{
		u32 guard = 0;

		while ((u32)(readl_relaxed(wdt_base + WDT_CUR_TIME) - w0) < APPLE_WDT_REF_HZ / 20 &&
		       ++guard < 50000000U)
			cpu_relax();
	}
	w1 = readl_relaxed(wdt_base + WDT_CUR_TIME);
	c1 = apple_pmccntr();
	/* deliberately not unmapped: the clocksource lives on this counter */

	wd = w1 - w0;
	cd = c1 - c0;
	if (!wd) {
		pr_err("CALIB: watchdog counter is not running\n");
		return 0;
	}

	hz = mul_u32_u32(cd, APPLE_WDT_REF_HZ);
	do_div(hz, wd);

	pr_err("CALIB: %u CPU cycles per %u ticks of 24 MHz => CPU = %llu Hz\n",
	       cd, wd, hz);

	return (unsigned long)hz;
}

/*
 * Restart: the watchdog's bite, a millisecond from now.  The comparator and
 * RESET_EN are the proven half of this block (the header above): armed this
 * way the machine resets, and iBoot boots whatever it boots on its own --
 * iOS, on an iPad started by kDFU -- with no button pressed.  On the K93 the
 * same two writes from userspace (pongo/k93_user_watchdog.S) brought the
 * iPad back to iOS by themselves.  CUR_TIME is left alone: it is the
 * clocksource, and mdelay() below runs on it.
 */
static int apple_wdt_restart(struct sys_off_data *data)
{
	if (apple_wdt_counter_gated()) {
		/*
		 * S5L8950X (A6) requires both WDT_CTRL_ENABLE and WDT_CTRL_RESET_EN
		 * (0xc), following iBEC's wdt_enable() sequence.
		 */
		writel(0, wdt_base + WDT_CTRL);
		writel(APPLE_WDT_REF_HZ / 1000, wdt_base + WDT_BITE_TIME);
		writel(0x80000000U, wdt_base + WDT_CUR_TIME);
		writel(WDT_CTRL_ENABLE | WDT_CTRL_RESET_EN, wdt_base + WDT_CTRL);
		writel(0, wdt_base + WDT_CUR_TIME);
		(void)readl(wdt_base + WDT_CTRL);
	} else {
		u32 now = readl_relaxed(wdt_base + WDT_CUR_TIME);

		writel_relaxed(now + APPLE_WDT_REF_HZ / 1000, wdt_base + WDT_BITE_TIME);
		writel(WDT_CTRL_RESET_EN, wdt_base + WDT_CTRL);
		(void)readl(wdt_base + WDT_CTRL);
	}
	mdelay(500);
	pr_emerg("the watchdog did not reset the machine\n");
	return NOTIFY_DONE;
}

/*
 * A safety net for the way there: a restart goes through every driver's
 * shutdown first, and one that hangs (seen once on the iPad 2, 2026-11-09:
 * no console, no ssh, still on the bus) leaves the machine dead until
 * someone holds the buttons.  So the bite is armed 10 s ahead before any of
 * that runs; the restart handler then brings it forward to 1 ms.
 */
static int apple_wdt_reboot_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	if (action == SYS_RESTART || action == SYS_POWER_OFF || action == SYS_HALT) {
		u32 now = readl_relaxed(wdt_base + WDT_CUR_TIME);
		u32 ctrl = apple_wdt_counter_gated() ?
			(WDT_CTRL_ENABLE | WDT_CTRL_RESET_EN) : WDT_CTRL_RESET_EN;

		writel_relaxed(now + 10 * APPLE_WDT_REF_HZ, wdt_base + WDT_BITE_TIME);
		writel(ctrl, wdt_base + WDT_CTRL);
		pr_info("%s: the watchdog will reset the machine in 10 s at the latest\n",
			action == SYS_RESTART ? "restart" : action == SYS_POWER_OFF ? "power off" : "halt");
	}
	return NOTIFY_DONE;
}

/*
 * Power off: this board has no way to cut its own power, and a phone booted
 * from iOS that "powers off" belongs back in iOS. So a power off is the
 * restart, at once -- at a low priority, so a real power-off driver wins.
 */
static int apple_wdt_power_off(struct sys_off_data *data)
{
	pr_emerg("power off: no power-off control here; restarting through the watchdog\n");
	return apple_wdt_restart(data);
}

static struct notifier_block apple_wdt_reboot_nb = {
	.notifier_call = apple_wdt_reboot_notify,
	.priority = INT_MAX,		/* before anything else gets to hang */
};

#if IS_REACHABLE(CONFIG_WATCHDOG_CORE)
/*
 * /dev/watchdog on the same bite.  CUR_TIME is the clocksource, so a ping
 * moves BITE_TIME ahead of it instead of restarting the count.  The counter
 * wraps every 2^32 / 24 MHz = 178.9 s, which bounds the timeout.
 */
static int apple_wdt_ping(struct watchdog_device *wdd)
{
	writel(readl_relaxed(wdt_base + WDT_CUR_TIME) + wdd->timeout * APPLE_WDT_REF_HZ,
	       wdt_base + WDT_BITE_TIME);
	return 0;
}

static int apple_wdt_start(struct watchdog_device *wdd)
{
	apple_wdt_ping(wdd);
	writel(WDT_CTRL_RESET_EN, wdt_base + WDT_CTRL);
	return 0;
}

static int apple_wdt_stop(struct watchdog_device *wdd)
{
	writel(0, wdt_base + WDT_CTRL);
	return 0;
}

static int apple_wdt_set_timeout(struct watchdog_device *wdd, unsigned int timeout)
{
	wdd->timeout = timeout;
	if (watchdog_active(wdd))
		apple_wdt_ping(wdd);
	return 0;
}

static const struct watchdog_info apple_wdt_info = {
	.options	= WDIOF_SETTIMEOUT | WDIOF_KEEPALIVEPING | WDIOF_MAGICCLOSE,
	.identity	= "Apple S5L8940X watchdog",
};

static const struct watchdog_ops apple_wdt_ops = {
	.owner		= THIS_MODULE,
	.start		= apple_wdt_start,
	.stop		= apple_wdt_stop,
	.ping		= apple_wdt_ping,
	.set_timeout	= apple_wdt_set_timeout,
};

static struct watchdog_device apple_wdt_dev = {
	.info		= &apple_wdt_info,
	.ops		= &apple_wdt_ops,
	.timeout	= 60,
	.min_timeout	= 1,
	.max_timeout	= 170,
};

/* Only the iPad 2 has run this; the other boards keep restart alone. */
static void __init apple_wdt_device_init(void)
{
	int ret;

	if (!of_machine_is_compatible("apple,k93ap"))
		return;
	/*
	 * A bite armed before this kernel (a kexec from a kernel whose
	 * watchdog was open) is still pending: report the watchdog as
	 * running. Let the core handle keepalives so a diagnostic boot
	 * with watchdog.handle_boot_enabled=0 keeps its original deadline.
	 */
	if (readl(wdt_base + WDT_CTRL) & WDT_CTRL_RESET_EN)
		set_bit(WDOG_HW_RUNNING, &apple_wdt_dev.status);
	ret = watchdog_register_device(&apple_wdt_dev);
	if (ret)
		pr_err("no watchdog device: %d\n", ret);
}
#else
static inline void apple_wdt_device_init(void) { }
#endif

static int __init apple_wdt_restart_init(void)
{
	struct sys_off_handler *h;

	if (!wdt_base)
		return 0;
	apple_wdt_device_init();
	register_reboot_notifier(&apple_wdt_reboot_nb);
	h = register_sys_off_handler(SYS_OFF_MODE_RESTART, SYS_OFF_PRIO_DEFAULT,
				     apple_wdt_restart, NULL);
	if (IS_ERR(h))
		pr_err("no restart handler: %ld\n", PTR_ERR(h));
	else
		pr_info("restart through the watchdog's bite\n");
	h = register_sys_off_handler(SYS_OFF_MODE_POWER_OFF, SYS_OFF_PRIO_LOW,
				     apple_wdt_power_off, NULL);
	if (IS_ERR(h))
		pr_err("no power-off handler: %ld\n", PTR_ERR(h));
	return 0;
}
device_initcall(apple_wdt_restart_init);

/*
 * The watchdog as a watchdog: /dev/watchdog for systemd (RuntimeWatchdogSec=)
 * and the kernel's own pinger until userspace opens it, so a healthy system
 * runs for ever and a hung one is reset -- into iOS, on a phone started from
 * it -- within the timeout, with no button pressed.
 *
 * A ping moves the bite forward: BITE_TIME = CUR_TIME + timeout.  CUR_TIME is
 * never written: it is the clocksource.  The comparator fires when the counter
 * reaches BITE_TIME, not while it is above it (iBoot enables RESET_EN with
 * CUR_TIME at 0x80000000 and a small BITE_TIME, and nothing resets), so a bite
 * past the 32-bit wrap (about every 179 s) is simply where the counter gets to
 * after wrapping; the reboot notifier above relies on the same.  Timeouts stop
 * at 178 s, one turn of the counter.
 *
 * It is started at boot whatever the boot loader left (m1n1 hands over with a
 * window armed), and it has no way out: a poweroff or halt, which this
 * hardware cannot do, ends in the bite too.  apple_wdt_timeout=0 on the
 * command line leaves the watchdog as the boot loader left it, for debugging.
 */
static unsigned int apple_wdt_timeout = 60;
core_param(apple_wdt_timeout, apple_wdt_timeout, uint, 0444);

static u32 apple_wdt_ctrl_on(void)
{
	/* the A6 family's counter only runs with ENABLE (see apple_wdt_map()) */
	return apple_wdt_counter_gated() ? WDT_CTRL_ENABLE : 0;
}

static int apple_wdt_ping(struct watchdog_device *wdd)
{
	u32 now = readl_relaxed(wdt_base + WDT_CUR_TIME);
	u32 bite = now + wdd->timeout * APPLE_WDT_REF_HZ;

	writel(bite, wdt_base + WDT_BITE_TIME);
	/* the bite lies past the counter's wrap: every ping in the last
	 * timeout before the wrap, so only for debugging */
	if (bite < now)
		pr_debug("watchdog: ping across the wrap: CUR %#010x BITE %#010x\n", now, bite);
	return 0;
}

/* debugfs apple-wdt/state: the counter, the bite and CTRL, for the flights */
static int apple_wdt_state_show(struct seq_file *s, void *unused)
{
	seq_printf(s, "cur %#010x bite %#010x ctrl %#x\n", readl_relaxed(wdt_base + WDT_CUR_TIME),
		   readl_relaxed(wdt_base + WDT_BITE_TIME), readl_relaxed(wdt_base + WDT_CTRL));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(apple_wdt_state);

static int apple_wdt_start(struct watchdog_device *wdd)
{
	apple_wdt_ping(wdd);
	writel(apple_wdt_ctrl_on() | WDT_CTRL_RESET_EN, wdt_base + WDT_CTRL);
	(void)readl(wdt_base + WDT_CTRL);
	return 0;
}

static int apple_wdt_stop(struct watchdog_device *wdd)
{
	writel(apple_wdt_ctrl_on(), wdt_base + WDT_CTRL);
	(void)readl(wdt_base + WDT_CTRL);
	return 0;
}

static int apple_wdt_set_timeout(struct watchdog_device *wdd, unsigned int timeout)
{
	wdd->timeout = timeout;
	return apple_wdt_ping(wdd);
}

static const struct watchdog_ops apple_wdt_ops = {
	.owner		= THIS_MODULE,
	.start		= apple_wdt_start,
	.stop		= apple_wdt_stop,
	.ping		= apple_wdt_ping,
	.set_timeout	= apple_wdt_set_timeout,
};

static const struct watchdog_info apple_wdt_info = {
	.identity	= "Apple S5L wdt-version 1",
	.options	= WDIOF_SETTIMEOUT | WDIOF_KEEPALIVEPING | WDIOF_MAGICCLOSE,
};

static struct watchdog_device apple_wdt_wdd = {
	.info		= &apple_wdt_info,
	.ops		= &apple_wdt_ops,
	.min_timeout	= 1,
	.max_timeout	= U32_MAX / APPLE_WDT_REF_HZ,	/* 178 s */
};

static int apple_wdt_pm_notify(struct notifier_block *nb, unsigned long action,
			       void *data)
{
	if (!wdt_base || !watchdog_hw_running(&apple_wdt_wdd))
		return NOTIFY_DONE;

	switch (action) {
	case PM_SUSPEND_PREPARE:
		apple_wdt_stop(&apple_wdt_wdd);
		break;
	case PM_POST_SUSPEND:
		apple_wdt_start(&apple_wdt_wdd);
		break;
	}
	return NOTIFY_DONE;
}

static struct notifier_block apple_wdt_pm_nb = {
	.notifier_call = apple_wdt_pm_notify,
};

static int __init apple_wdt_watchdog_init(void)
{
	u32 ctrl;
	int ret;

	if (!wdt_base)
		return 0;
	ctrl = readl_relaxed(wdt_base + WDT_CTRL);
	if (!apple_wdt_timeout) {
		pr_info("watchdog: left as the boot loader left it (CTRL %#x)\n", ctrl);
		return 0;
	}
	apple_wdt_wdd.timeout = clamp(apple_wdt_timeout, apple_wdt_wdd.min_timeout,
				      apple_wdt_wdd.max_timeout);
	watchdog_set_nowayout(&apple_wdt_wdd, true);
	/* No watchdog_stop_on_reboot(): a halt or poweroff must still end in the
	 * bite, and a restart keeps the 10 s net the reboot notifier arms. */
	apple_wdt_start(&apple_wdt_wdd);
	set_bit(WDOG_HW_RUNNING, &apple_wdt_wdd.status);
	ret = watchdog_register_device(&apple_wdt_wdd);
	if (ret) {
		/* nobody would pet it: back to what the boot loader left */
		writel(ctrl, wdt_base + WDT_CTRL);
		pr_err("watchdog: not registered (%d); CTRL back to %#x\n", ret, ctrl);
		return 0;
	}
	pr_info("watchdog: armed, %u s, petted by the kernel until userspace opens /dev/watchdog (boot CTRL %#x)\n",
		apple_wdt_wdd.timeout, ctrl);
	register_pm_notifier(&apple_wdt_pm_nb);
	debugfs_create_file("state", 0444, debugfs_create_dir("apple-wdt", NULL), NULL,
			    &apple_wdt_state_fops);
	return 0;
}
device_initcall(apple_wdt_watchdog_init);
