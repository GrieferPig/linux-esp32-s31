// SPDX-License-Identifier: GPL-2.0-only
/*
 * Display controller state over system sleep on the Apple A7 (S5L8960X)
 * iPads, whose display the boot loader set up and simpledrm scans out.
 *
 * With this driver the display power domains (DISP0, and DP below it) may
 * go off in system sleep: about 0.4 W on an iPad mini 2. Powering DISP0 off
 * resets the display pipe (AppleH4DisplayPipe), the back end with its
 * timing generator (ADBE0) and the eDP transmitter (an Analogix DP core).
 * Nothing here programs a mode: the boot loader's register values are saved
 * before sleep and written back on wake.
 *
 * The order on wake is iOS's (AppleMobileADBE0::powerUpHardware_gated in the
 * iOS 12.5.8 kernelcache for the iPad mini 2): the pipe first, with its
 * parameter FIFO flushed, then the back end with timings stopped, then the
 * start bit on its own, then the transmitter. Three things cannot be taken
 * from the saved values:
 *
 * - The flush is a strobe that reads back 0.
 * - Bit 15 of the back end's mode register reads 1 after reset and clears
 *   itself once timings run, so the saved value has it 0. Written as 0
 *   before the start, the timing generator stalls on its first frame and
 *   cannot be stopped again. iOS sets it before every start.
 * - The colour manager keeps two banks of tables and after a power loss
 *   runs from the one that was never loaded, which shows as wrong colours.
 *   The table area reads the idle bank, so nothing there tells. The banks
 *   are switched once the timings run; the gamma tables are loaded again
 *   then too, as iOS does.
 *
 * The pipe's layer must be enabled (ADP_ENABLE bit 8) before the start, or
 * the pipe never fetches. The transmitter gets no link training here: the
 * panel is off during system sleep (simpledrm switches its supply) and locks
 * to the running link when it powers up.
 *
 * Sleep and wake run in the late and early phases, so the panel is already
 * off when timings stop and still off when they start again.
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>

/* Display pipe ("adp"). Page 0 and everything from 0x7000 hang the bus when read. */
#define ADP_FIRST		0x1000
#define ADP_LAST		0x7000
#define ADP_PARMST		0x101c	/* parameter FIFO state */
#define ADP_INTEN		0x1028
#define ADP_STATUS		0x102c	/* write 1 to clear */
#define ADP_SIZE		0x1030	/* 0x00010001 after reset */
#define ADP_FRAME		0x1034	/* frame counter */
#define ADP_ENABLE		0x1038	/* bit 0 pipe, bit 8 layer 0 */
#define ADP_FIFO_PTR		0x1040
#define ADP_FIFO_LEVEL		0x1044
#define ADP_FIFO_AUTO		0x104c
#define ADP_FIFO_FLUSH		0x1050	/* write 1; reads 0 */
#define ADP_PKT			0x10c0	/* parameter FIFO push port */
#define ADP_FETCH		0x4094	/* layer 0 fetch pointer */
#define ADP_IDX(off)		(((off) - ADP_FIRST) / 4)

/*
 * Back end ("be"): the timing generator and the colour manager, then at
 * 0x80000 the pixel backlight block, which holds the panel's gamma
 * correction, and at 0xc0000 the dither block. The colour manager's tables
 * (0x400-0xfff, 0x1200-0x3fff) are not saved: what they read is the bank
 * that is not in use.
 */
#define BE_MODE			0x04
#define  BE_MODE_START		BIT(31)
#define  BE_MODE_ARM		BIT(15)
#define  BE_MODE_STATUS		GENMASK(7, 0)	/* bit 0: timings running */
#define  BE_MODE_RUNNING	BIT(0)
#define BE_IRQ			0x30	/* write 1 to clear */
#define CM_BANK			0x103c	/* a nibble for each of the six tables */
#define  CM_BANK_OPEN		0x222222
#define  CM_BANK_SWAP		0xcccccc
#define  CM_BANK_BUSY		0x888888
#define DPB_CTRL		0x80000	/* bit 5: gamma correction on */
#define DPB_COMMIT		0x8001c	/* reads 0 once applied */
#define  DPB_COMMIT_GAMMA	0x3c00	/* the control word and the three tables */
#define  DPB_COMMIT_BUSY	0x3c7f
#define DPB_IRQ			0x80068	/* write back to clear */
#define DPB_GAMMA		0x83000

/* eDP transmitter ("dp"), Analogix register names where they are known. */
#define DP_PLL_LOCK		0x6c0
#define  DP_PLL_LOCKED		BIT(4)

struct apple_a7_disp_range {
	u32 start, end;
};

static const struct apple_a7_disp_range be_ranges[] = {
	{ 0x00000, 0x00400 },	/* timing generator */
	{ 0x01000, 0x01200 },	/* colour manager matrices */
	{ 0x80000, 0x80078 },	/* pixel backlight; 0x80078 hangs the bus when read */
	{ 0x83000, 0x83204 },	/* gamma tables, 129 entries a channel */
	{ 0x83400, 0x83604 },
	{ 0x83800, 0x83a04 },
	{ 0xc0000, 0xc0100 },	/* dither */
};

/* The order in which the transmitter's PLL locks; 0 marks the wait before the function enables. */
static const u16 dp_regs[] = {
	0x1d4, 0x370, 0x374, 0x37c, 0x390, 0x788, 0x720, 0x71c, 0x680, 0x684,
	0x68c, 0x690, 0x694, 0x698, 0, 0x1c, 0x18, 0x604, 0x640, 0x3ec, 0x688,
	0x20,
};

struct apple_a7_disp {
	struct device *dev;
	void __iomem *adp, *be, *dp;
	u32 *adp_saved;				/* ADP_FIRST..ADP_LAST */
	u32 *be_saved[ARRAY_SIZE(be_ranges)];
	u32 dp_saved[ARRAY_SIZE(dp_regs)];
	u32 dpb_ctrl;
	bool saved;
};

/* Status, counters, strobes and the words the wake sequence writes itself. */
static bool adp_plain(u32 off)
{
	switch (off) {
	case ADP_PARMST:
	case ADP_INTEN:
	case ADP_STATUS:
	case ADP_FRAME:
	case ADP_ENABLE:
	case ADP_FIFO_PTR:
	case ADP_FIFO_LEVEL:
	case ADP_FIFO_AUTO:
	case ADP_FIFO_FLUSH:
	case ADP_PKT:
	case ADP_FETCH:
		return false;
	}
	return true;
}

static bool be_plain(u32 off)
{
	return off != BE_MODE && off != BE_IRQ && off != DPB_CTRL &&
	       off != DPB_COMMIT && off != DPB_IRQ;
}

/* Write back the words that the power loss changed. */
static void apple_a7_disp_restore_range(void __iomem *base, const u32 *saved,
					u32 start, u32 end, bool (*plain)(u32))
{
	u32 off;

	for (off = start; off < end; off += 4, saved++)
		if (plain(off) && readl(base + off) != *saved)
			writel(*saved, base + off);
}

static int apple_a7_disp_timings(struct apple_a7_disp *d, bool on)
{
	u32 v = readl(d->be + BE_MODE) & ~BE_MODE_STATUS;

	writel(on ? v | BE_MODE_START : v & ~BE_MODE_START, d->be + BE_MODE);
	return readl_poll_timeout(d->be + BE_MODE, v, !(v & BE_MODE_RUNNING) == !on,
				  1000, 100000);
}

static int apple_a7_disp_suspend(struct device *dev)
{
	struct apple_a7_disp *d = dev_get_drvdata(dev);
	u32 off, *p;
	int i, ret;

	d->saved = false;
	if (!(readl(d->be + BE_MODE) & BE_MODE_RUNNING)) {
		dev_warn(dev, "timings not running; display left as it is\n");
		return 0;
	}

	for (off = ADP_FIRST, p = d->adp_saved; off < ADP_LAST; off += 4)
		*p++ = readl(d->adp + off);
	for (i = 0; i < ARRAY_SIZE(be_ranges); i++)
		for (off = be_ranges[i].start, p = d->be_saved[i]; off < be_ranges[i].end; off += 4)
			*p++ = readl(d->be + off);
	d->dpb_ctrl = readl(d->be + DPB_CTRL);
	for (i = 0; i < ARRAY_SIZE(dp_regs); i++)
		d->dp_saved[i] = readl(d->dp + dp_regs[i]);

	/* The panel is off by now. Stopped timings also start cleanly if power stays on. */
	ret = apple_a7_disp_timings(d, false);
	if (ret) {
		dev_err(dev, "timings did not stop\n");
		return ret;
	}
	d->saved = true;
	return 0;
}

static void apple_a7_disp_restore_pipe(struct apple_a7_disp *d)
{
	const u32 *adp = d->adp_saved;
	u32 mode;
	int i;

	/* The layers and the blend unit first, then the control page. */
	apple_a7_disp_restore_range(d->adp, &adp[ADP_IDX(0x2000)], 0x2000, ADP_LAST, adp_plain);
	apple_a7_disp_restore_range(d->adp, adp, ADP_FIRST, 0x2000, adp_plain);
	writel(adp[ADP_IDX(ADP_ENABLE)], d->adp + ADP_ENABLE);
	writel(1, d->adp + ADP_FIFO_FLUSH);
	writel(adp[ADP_IDX(ADP_FIFO_AUTO)], d->adp + ADP_FIFO_AUTO);
	writel(~0, d->adp + ADP_STATUS);
	writel(adp[ADP_IDX(ADP_INTEN)], d->adp + ADP_INTEN);

	for (i = 0; i < ARRAY_SIZE(be_ranges); i++)
		apple_a7_disp_restore_range(d->be, d->be_saved[i], be_ranges[i].start,
					    be_ranges[i].end, be_plain);
	mode = d->be_saved[0][BE_MODE / 4] & ~(BE_MODE_START | BE_MODE_STATUS);
	writel(mode | BE_MODE_ARM, d->be + BE_MODE);
}

/* Colour state that is loaded with a strobe; the timings must be running. */
static void apple_a7_disp_restore_colour(struct apple_a7_disp *d)
{
	u32 off, v;
	int i;

	/*
	 * The colour manager has two banks of tables. After a power loss it
	 * runs from one that was never loaded, while the other holds the reset
	 * curves: switch to those, which is what the boot loader runs with.
	 */
	writel(CM_BANK_OPEN, d->be + CM_BANK);
	writel(CM_BANK_OPEN | CM_BANK_SWAP, d->be + CM_BANK);
	if (readl_poll_timeout(d->be + CM_BANK, v, !(v & CM_BANK_BUSY), 1000, 100000))
		dev_warn(d->dev, "colour tables not switched\n");
	writel(0, d->be + CM_BANK);

	/*
	 * The gamma tables are written whole: they read back right after a
	 * power loss, loaded or not. One commit takes them and the control word.
	 */
	for (i = 0; i < ARRAY_SIZE(be_ranges); i++) {
		if (be_ranges[i].start < DPB_GAMMA)
			continue;
		for (off = be_ranges[i].start; off < be_ranges[i].end; off += 4)
			writel(d->be_saved[i][(off - be_ranges[i].start) / 4], d->be + off);
	}
	writel(d->dpb_ctrl, d->be + DPB_CTRL);
	writel(DPB_COMMIT_GAMMA, d->be + DPB_COMMIT);
	if (readl_poll_timeout(d->be + DPB_COMMIT, v, !(v & DPB_COMMIT_BUSY), 1000, 100000))
		dev_warn(d->dev, "gamma correction not applied\n");
}

static void apple_a7_disp_restore_dp(struct apple_a7_disp *d)
{
	u32 v;
	int i;

	for (i = 0; i < ARRAY_SIZE(dp_regs); i++) {
		if (dp_regs[i])
			writel(d->dp_saved[i], d->dp + dp_regs[i]);
		else
			msleep(50);
	}
	if (readl_poll_timeout(d->dp + DP_PLL_LOCK, v, v & DP_PLL_LOCKED, 1000, 100000))
		dev_err(d->dev, "transmitter PLL did not lock\n");
}

static int apple_a7_disp_resume(struct device *dev)
{
	struct apple_a7_disp *d = dev_get_drvdata(dev);
	bool lost;
	int i, ret;

	if (!d->saved)
		return 0;

	/* Reset leaves a 1x1 pipe; if the size survived, so did everything else. */
	lost = readl(d->adp + ADP_SIZE) != d->adp_saved[ADP_IDX(ADP_SIZE)];
	if (lost)
		apple_a7_disp_restore_pipe(d);
	ret = apple_a7_disp_timings(d, true);
	if (ret)
		dev_err(dev, "timings did not start\n");
	else if (lost)
		apple_a7_disp_restore_colour(d);

	/* DP can lose power only together with DISP0, its parent. */
	for (i = 0; lost && i < ARRAY_SIZE(dp_regs); i++) {
		if (dp_regs[i] && readl(d->dp + dp_regs[i]) != d->dp_saved[i]) {
			apple_a7_disp_restore_dp(d);
			break;
		}
	}
	dev_dbg(dev, "display %s over sleep\n", lost ? "restored" : "kept");
	return ret;
}

static const struct dev_pm_ops apple_a7_disp_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(apple_a7_disp_suspend, apple_a7_disp_resume)
};

static int apple_a7_disp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dev_pm_domain_list *pd_list;
	struct apple_a7_disp *d;
	int i, ret;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->dev = dev;

	d->adp = devm_platform_ioremap_resource_byname(pdev, "adp");
	if (IS_ERR(d->adp))
		return PTR_ERR(d->adp);
	d->be = devm_platform_ioremap_resource_byname(pdev, "be");
	if (IS_ERR(d->be))
		return PTR_ERR(d->be);
	d->dp = devm_platform_ioremap_resource_byname(pdev, "dp");
	if (IS_ERR(d->dp))
		return PTR_ERR(d->dp);

	d->adp_saved = devm_kcalloc(dev, (ADP_LAST - ADP_FIRST) / 4, sizeof(u32), GFP_KERNEL);
	if (!d->adp_saved)
		return -ENOMEM;
	for (i = 0; i < ARRAY_SIZE(be_ranges); i++) {
		d->be_saved[i] = devm_kcalloc(dev, (be_ranges[i].end - be_ranges[i].start) / 4,
					      sizeof(u32), GFP_KERNEL);
		if (!d->be_saved[i])
			return -ENOMEM;
	}

	/* Keep the display's domains on while awake, whoever else uses them. */
	ret = devm_pm_domain_attach_list(dev, NULL, &pd_list);
	if (ret < 0)
		return dev_err_probe(dev, ret, "no power domains\n");
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, d);
	return 0;
}

static const struct of_device_id apple_a7_disp_of_match[] = {
	{ .compatible = "apple,s5l8960x-display-pipe" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_a7_disp_of_match);

static struct platform_driver apple_a7_disp_driver = {
	.probe = apple_a7_disp_probe,
	.driver = {
		.name = "apple-s5l8960x-disp-pm",
		/* Unbinding would let the next sleep reset a display nobody restores. */
		.suppress_bind_attrs = true,
		.of_match_table = apple_a7_disp_of_match,
		.pm = pm_sleep_ptr(&apple_a7_disp_pm_ops),
	},
};
module_platform_driver(apple_a7_disp_driver);

MODULE_DESCRIPTION("Apple A7 display controller state over system sleep");
MODULE_LICENSE("GPL");
