// SPDX-License-Identifier: GPL-2.0
/*
 * The iPad mini 1's battery gauge: a TI bq27540 on HDQ, its one-wire bus,
 * driven through UART5 the way iOS (AppleHDQGasGauge) and iBoot do it.
 *
 * UART5 is set up by iBoot for exactly this -- 57600 baud, 8 data bits, two
 * stop bits, pin 196 muxed to it -- and this driver writes the same values
 * again rather than trusting them.  One UART frame is then 11 bits, 191 us,
 * one HDQ bit cycle, and a bit is the length of the low pulse: the host
 * sends 0xFE for a 1 (start bit + one low data bit, ~35 us) and 0xE0 for a 0
 * (start + five, ~104 us).  The line is shared, so the receiver sees the host's
 * own 8 bits and then the gauge's 8, each again a low pulse whose length
 * leaves bit 2 of the received byte set for a 1 and clear for a 0.
 * A transaction starts with a break (UCON bit 4: one frame low).
 *
 * On the iPad 3 (J1) iBoot leaves UART5's power state off, with its registers
 * already set; the node's optional clock is that PMGR switch.
 *
 * Only reads (command bit 7 clear) are ever sent: register numbers are the
 * bq27541 family's standard commands, 16 bits as two 8-bit reads.
 * README ("Battery gauge") has the summary.
 *
 * The iPhone 5 (S5L8950X, N42) uses the transaction exactly as Apple writes
 * it, in its iBEC (12H321, 0xbff143b4 / 0xbff14554 / 0xbff14248) and in iOS
 * (AppleHDQGasGaugeControl 109.30.4: _sendBreak, _hdqRead8, hdqRead16):
 *
 *  - break: UCON bit 4 set, 200 us, cleared by hand, 40 us, RX drained;
 *  - a 0 is sent as 0xC0 (start + six low bits, ~121 us), a 1 as 0xFE;
 *  - the 8 echoed frames are read back one by one and must equal what was
 *    sent, then 8 more are the gauge's: a frame of 0xF9 or more is a 1.
 *    Frames with a receive error (UERSTAT) are dropped, as iBEC does;
 *  - one 8-bit read is tried up to 4 times, 70 us apart (iOS);
 *  - a 16-bit value is read hi, lo, hi and taken only when both hi reads
 *    agree, up to 10 times (iBEC and iOS alike).
 *
 * That path is selected by "apple,s5l8950x-hdq-battery"; the A5 boards keep
 * the original one unchanged.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>

#define ULCON		0x00
#define UCON		0x04
#define  UCON_SBREAK	BIT(4)
#define UFCON		0x08
#define UTRSTAT		0x10
#define  UTRSTAT_RXRDY	BIT(0)	/* Apple's UFSTAT layout differs from Samsung's */
#define UERSTAT		0x14	/* error of the frame at the RX FIFO head */
#define UTXH		0x20
#define URXH		0x24
#define UBRDIV		0x28
#define UFRACVAL	0x2c

/* iBoot's setup: 8N2, RX/TX polled, FIFO on, 24 MHz / 16 / 26 = 57692 baud */
#define HDQ_ULCON	0x07
#define HDQ_UCON	0x405
#define HDQ_UFCON	0x01
#define HDQ_UBRDIV	25

/* bq27541-family standard commands */
#define BQ_TEMP		0x06	/* 0.1 K */
#define BQ_VOLT		0x08	/* mV */
#define BQ_FLAGS	0x0a
#define  BQ_FLAG_DSG	BIT(0)
#define  BQ_FLAG_FC	BIT(9)
#define BQ_RM		0x10	/* mAh */
#define BQ_FCC		0x12	/* mAh */
#define BQ_AI		0x14	/* mA, signed; negative discharging */
#define BQ_CYCT		0x2a
#define BQ_SOC		0x2c	/* % */
#define BQ_DCAP		0x3c	/* mAh */

struct hdq_variant {
	bool apple_txn;		/* iBEC/iOS transaction (S5L8950X) */
};

static const struct hdq_variant hdq_s5l8940x = { .apple_txn = false };
static const struct hdq_variant hdq_s5l8950x = { .apple_txn = true };

/* Apple transaction (S5L8950X path) */
#define HDQ_TX1			0xFE
#define HDQ_TX0			0xC0
#define HDQ_RX1_MIN		0xF9
#define HDQ_BREAK_US		200
#define HDQ_BREAK_REC_US	40
#define HDQ_READ8_TRIES		4
#define HDQ_READ8_GAP_US	70
#define HDQ_READ16_TRIES	10
#define HDQ_TXN_DEADLINE_US	10000	/* 16 frames are ~4 ms */
#define HDQ_TRACE_LEN		24	/* 16 frames + dropped error frames */
#define HDQ_STALE_OK		(30 * HZ)	/* last good values stay served */

/* the last failed (or rejected) 8-bit transaction, for the log */
struct hdq_trace {
	u8 reg;
	u8 n;
	const char *why;
	u8 rx[HDQ_TRACE_LEN];
	u8 err[HDQ_TRACE_LEN];
};

struct hdq_regs {
	int soc, volt, ai, temp, rm, fcc, flags, cyct, dcap;
};

struct hdq_battery {
	struct device *dev;
	void __iomem *base;
	struct mutex lock;
	struct power_supply *psy;
	unsigned long stamp;		/* jiffies of the last refresh */
	int soc, volt, ai, temp, rm, fcc, flags, cyct, dcap;
	bool valid;
	/* S5L8950X path only */
	const struct hdq_variant *var;
	unsigned long fail_stamp;	/* jiffies of the last failed refresh */
	int fail_ret;
	unsigned int fails, retries;
	struct hdq_trace trace;
};

static void hdq_drain(struct hdq_battery *b)
{
	int i;

	for (i = 0; i < 512 && (readl(b->base + UTRSTAT) & UTRSTAT_RXRDY); i++)
		readl(b->base + URXH);
}

/* one 8-bit register; -EIO if the gauge did not answer */
static int hdq_read8(struct hdq_battery *b, u8 reg)
{
	u8 rx[40];
	unsigned long end;
	int i, n = 0, v = 0;

	hdq_drain(b);
	writel(readl(b->base + UCON) | UCON_SBREAK, b->base + UCON);
	end = jiffies + msecs_to_jiffies(5);
	while ((readl(b->base + UCON) & UCON_SBREAK) && time_before(jiffies, end))
		udelay(10);
	udelay(200);			/* break recovery */
	hdq_drain(b);

	for (i = 0; i < 8; i++)		/* LSB first; bit 7 clear: read */
		writel(((reg >> i) & 1) ? 0xFE : 0xE0, b->base + UTXH);

	/* 8 echoed bits (1.5 ms), a turnaround, the gauge's 8 (1.7 ms) */
	usleep_range(4500, 5000);
	while (n < ARRAY_SIZE(rx) && (readl(b->base + UTRSTAT) & UTRSTAT_RXRDY))
		rx[n++] = readl(b->base + URXH) & 0xff;
	if (n < 16)
		return -EIO;
	for (i = 0; i < 8; i++)		/* the last 8 are the gauge's */
		v |= ((rx[n - 8 + i] & 0x04) ? 1 : 0) << i;
	return v;
}

static int hdq_read16(struct hdq_battery *b, u8 reg)
{
	int lo, hi, tries;

	for (tries = 0; tries < 3; tries++) {
		lo = hdq_read8(b, reg);
		hi = lo < 0 ? lo : hdq_read8(b, reg + 1);
		if (lo >= 0 && hi >= 0)
			return lo | hi << 8;
	}
	return -EIO;
}

/* --- S5L8950X: Apple's transaction ------------------------------------- */

static void hdq_apple_drain(struct hdq_battery *b)
{
	int i;

	for (i = 0; i < 512 && (readl(b->base + UTRSTAT) & UTRSTAT_RXRDY); i++) {
		readl(b->base + UERSTAT);
		readl(b->base + URXH);
	}
}

/* iBEC 0xbff14554, iOS _sendBreak: the break bit is held and cleared by hand */
static void hdq_apple_break(struct hdq_battery *b)
{
	writel(readl(b->base + UCON) | UCON_SBREAK, b->base + UCON);
	udelay(HDQ_BREAK_US);
	writel(readl(b->base + UCON) & ~UCON_SBREAK, b->base + UCON);
	udelay(HDQ_BREAK_REC_US);
	hdq_apple_drain(b);
}

/* one frame and its UERSTAT (read first, as iBEC does), or -ETIMEDOUT */
static int hdq_apple_rx(struct hdq_battery *b, ktime_t deadline, u8 *c, u8 *err)
{
	for (;;) {
		if (readl(b->base + UTRSTAT) & UTRSTAT_RXRDY) {
			*err = readl(b->base + UERSTAT) & 0xff;
			*c = readl(b->base + URXH) & 0xff;
			return 0;
		}
		if (ktime_after(ktime_get(), deadline))
			return -ETIMEDOUT;
		/* the 16-deep FIFO holds a whole transaction */
		usleep_range(100, 200);
	}
}

/* one transaction: break, 8 command bits, their echo, the gauge's 8 bits */
static int hdq_apple_txn8(struct hdq_battery *b, u8 reg, u8 *val)
{
	struct hdq_trace *t = &b->trace;
	ktime_t deadline;
	u8 tx[8], c, e;
	int i, got = 0, v = 0;

	t->reg = reg;
	t->n = 0;
	t->why = NULL;
	for (i = 0; i < 8; i++)		/* LSB first; bit 7 clear: read */
		tx[i] = ((reg >> i) & 1) ? HDQ_TX1 : HDQ_TX0;

	hdq_apple_break(b);
	for (i = 0; i < 8; i++)
		writel(tx[i], b->base + UTXH);

	deadline = ktime_add_us(ktime_get(), HDQ_TXN_DEADLINE_US);
	while (got < 16) {
		if (t->n >= HDQ_TRACE_LEN) {
			t->why = "too many error frames";
			return -EIO;
		}
		if (hdq_apple_rx(b, deadline, &c, &e)) {
			t->why = got < 8 ? "echo timeout" : "no answer";
			return -EIO;
		}
		t->rx[t->n] = c;
		t->err[t->n] = e;
		t->n++;
		if (e)
			continue;	/* dropped, as iBEC's uart_getc does */
		if (got < 8 && c != tx[got]) {
			t->why = "echo mismatch";
			return -EIO;
		}
		if (got >= 8 && c >= HDQ_RX1_MIN)
			v |= 1 << (got - 8);
		got++;
	}
	*val = v;
	return 0;
}

/* iOS _hdqRead8 around it: up to 4 tries, 70 us apart */
static int hdq_apple_read8(struct hdq_battery *b, u8 reg)
{
	u8 v;
	int i;

	for (i = 0; i < HDQ_READ8_TRIES; i++) {
		if (i) {
			b->retries++;
			udelay(HDQ_READ8_GAP_US);
		}
		if (!hdq_apple_txn8(b, reg, &v))
			return v;
	}
	return -EIO;
}

/* iBEC 0xbff14248, iOS hdqRead16: hi, lo, hi again until both hi agree */
static int hdq_apple_read16(struct hdq_battery *b, u8 reg)
{
	int hi, lo, hi2, i;

	for (i = 0; i < HDQ_READ16_TRIES; i++) {
		if (i) {
			b->retries++;
			udelay(10);
		}
		hi = hdq_apple_read8(b, reg + 1);
		if (hi < 0)
			return hi;
		lo = hdq_apple_read8(b, reg);
		if (lo < 0)
			return lo;
		hi2 = hdq_apple_read8(b, reg + 1);
		if (hi2 < 0)
			return hi2;
		if (hi == hi2)
			return lo | hi << 8;
	}
	b->trace.reg = reg;
	b->trace.why = "high byte unstable (hi lo hi)";
	b->trace.n = 3;
	b->trace.rx[0] = hi;
	b->trace.rx[1] = lo;
	b->trace.rx[2] = hi2;
	memset(b->trace.err, 0, 3);
	return -EIO;
}

/* a value no bq27540 reports means the wire lied, whatever the echo said */
static const char *hdq_apple_implausible(const struct hdq_regs *r)
{
	if (r->soc > 100)
		return "soc";
	if (r->volt < 2500 || r->volt > 5000)
		return "volt";
	if (r->temp < 2731 - 400 || r->temp > 2731 + 900)	/* -40..+90 C */
		return "temp";
	if (r->rm > 0x7fff || r->fcc > 0x7fff)
		return "charge";
	if (r->dcap < 100 || r->dcap > 0x7fff)
		return "dcap";
	if (r->cyct > 10000)
		return "cycles";
	return NULL;
}

/*
 * Everything at once into temporaries, checked, then committed together.
 * After a failure the bus is left alone for 5 s, and the last good values
 * are served for up to 30 s, so one bad transaction reaches no consumer.
 */
static int hdq_apple_refresh(struct hdq_battery *b)
{
	struct hdq_regs r;
	struct { u8 reg; int *dst; } m[] = {
		{ BQ_SOC, &r.soc }, { BQ_VOLT, &r.volt }, { BQ_AI, &r.ai },
		{ BQ_TEMP, &r.temp }, { BQ_RM, &r.rm }, { BQ_FCC, &r.fcc },
		{ BQ_FLAGS, &r.flags }, { BQ_CYCT, &r.cyct }, { BQ_DCAP, &r.dcap },
	};
	const struct hdq_trace *t = &b->trace;
	const char *bad;
	int i, v;

	if (b->valid && time_before(jiffies, b->stamp + 5 * HZ))
		return 0;
	if (b->fail_ret && time_before(jiffies, b->fail_stamp + 5 * HZ))
		goto stale;

	for (i = 0; i < ARRAY_SIZE(m); i++) {
		v = hdq_apple_read16(b, m[i].reg);
		if (v < 0) {
			b->fails++;
			dev_warn_ratelimited(b->dev,
				"refresh failed: reg %#04x (byte %#04x) %s; rx %u: %*ph; uerstat: %*ph; fails %u retries %u\n",
				m[i].reg, t->reg, t->why ?: "?", t->n, t->n, t->rx,
				t->n, t->err, b->fails, b->retries);
			b->fail_ret = v;
			goto failed;
		}
		*m[i].dst = v;
	}

	bad = hdq_apple_implausible(&r);
	if (bad) {
		b->fails++;
		dev_warn_ratelimited(b->dev,
			"refresh rejected (%s): soc %04x volt %04x ai %04x temp %04x rm %04x fcc %04x flags %04x cyc %04x dcap %04x; fails %u retries %u\n",
			bad, r.soc, r.volt, r.ai, r.temp, r.rm, r.fcc, r.flags,
			r.cyct, r.dcap, b->fails, b->retries);
		b->fail_ret = -EIO;
		goto failed;
	}

	b->soc = r.soc;
	b->volt = r.volt;
	b->ai = (s16)r.ai;
	b->temp = r.temp;
	b->rm = r.rm;
	b->fcc = r.fcc;
	b->flags = r.flags;
	b->cyct = r.cyct;
	b->dcap = r.dcap;
	b->stamp = jiffies;
	b->valid = true;
	b->fail_ret = 0;
	return 0;

failed:
	b->fail_stamp = jiffies;
stale:
	if (b->valid && time_before(jiffies, b->stamp + HDQ_STALE_OK))
		return 0;
	return b->fail_ret;
}

/* everything at once, at most every 5 s: a 16-bit read is ~10 ms of bus */
static int hdq_refresh(struct hdq_battery *b)
{
	struct { u8 reg; int *dst; } r[] = {
		{ BQ_SOC, &b->soc }, { BQ_VOLT, &b->volt }, { BQ_AI, &b->ai },
		{ BQ_TEMP, &b->temp }, { BQ_RM, &b->rm }, { BQ_FCC, &b->fcc },
		{ BQ_FLAGS, &b->flags }, { BQ_CYCT, &b->cyct }, { BQ_DCAP, &b->dcap },
	};
	int i, v;

	if (b->var->apple_txn)
		return hdq_apple_refresh(b);
	if (b->valid && time_before(jiffies, b->stamp + 5 * HZ))
		return 0;
	for (i = 0; i < ARRAY_SIZE(r); i++) {
		v = hdq_read16(b, r[i].reg);
		if (v < 0) {
			dev_warn_ratelimited(b->dev, "no answer for %#x\n", r[i].reg);
			return v;
		}
		*r[i].dst = v;
	}
	b->ai = (s16)b->ai;
	b->stamp = jiffies;
	b->valid = true;
	return 0;
}

static int hdq_get_property(struct power_supply *psy, enum power_supply_property psp,
			    union power_supply_propval *val)
{
	struct hdq_battery *b = power_supply_get_drvdata(psy);
	int ret;

	if (psp == POWER_SUPPLY_PROP_TECHNOLOGY) {
		val->intval = POWER_SUPPLY_TECHNOLOGY_LIPO;
		return 0;
	}
	mutex_lock(&b->lock);
	ret = hdq_refresh(b);
	if (ret)
		goto out;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		if (b->flags & BQ_FLAG_FC)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else if (b->ai > 0)
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else if (b->flags & BQ_FLAG_DSG)
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = b->soc;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = b->volt * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = b->ai * 1000;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		/* An all-ones temperature would imply 6280.4 degrees Celsius. */
		if (b->temp == 0xffff)
			ret = -ENODATA;
		else
			val->intval = b->temp - 2731;
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		val->intval = b->rm * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = b->fcc * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = b->dcap * 1000;
		break;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		val->intval = b->cyct;
		break;
	default:
		ret = -EINVAL;
	}
out:
	mutex_unlock(&b->lock);
	return ret;
}

static const enum power_supply_property hdq_props[] = {
	POWER_SUPPLY_PROP_STATUS, POWER_SUPPLY_PROP_PRESENT, POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY, POWER_SUPPLY_PROP_VOLTAGE_NOW, POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP, POWER_SUPPLY_PROP_CHARGE_NOW, POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN, POWER_SUPPLY_PROP_CYCLE_COUNT,
};

static const struct power_supply_desc hdq_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = hdq_props,
	.num_properties = ARRAY_SIZE(hdq_props),
	.get_property = hdq_get_property,
};

static int hdq_probe(struct platform_device *pdev)
{
	struct power_supply_config cfg = {};
	struct hdq_battery *b;
	struct clk *clk;
	int soc;

	b = devm_kzalloc(&pdev->dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	b->dev = &pdev->dev;
	b->var = of_device_get_match_data(&pdev->dev);
	if (!b->var)
		b->var = &hdq_s5l8940x;
	mutex_init(&b->lock);
	b->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(b->base))
		return PTR_ERR(b->base);

	/* UART5's power state, where iBoot does not leave it on */
	clk = devm_clk_get_optional_enabled(&pdev->dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(&pdev->dev, PTR_ERR(clk), "UART5 power\n");

	writel(HDQ_ULCON, b->base + ULCON);
	writel(HDQ_UFCON, b->base + UFCON);
	writel(HDQ_UBRDIV, b->base + UBRDIV);
	writel(0, b->base + UFRACVAL);
	writel(HDQ_UCON, b->base + UCON);

	mutex_lock(&b->lock);
	soc = hdq_refresh(b) ? -1 : b->soc;
	mutex_unlock(&b->lock);
	if (soc < 0)
		dev_warn(&pdev->dev, "the gauge does not answer yet\n");
	else if (b->var->apple_txn)
		dev_info(&pdev->dev, "bq27540: %d%%, %d mV, %d mA, %s%d.%d C, %d/%d mAh (design %d), %d cycles, flags %#06x, retries %u\n",
			 b->soc, b->volt, b->ai, b->temp < 2731 ? "-" : "",
			 abs(b->temp - 2731) / 10, abs(b->temp - 2731) % 10,
			 b->rm, b->fcc, b->dcap,
			 b->cyct, b->flags, b->retries);
	else
		dev_info(&pdev->dev, "bq27540: %d%%, %d mV, %d mA, %d/%d mAh, %d cycles\n",
			 b->soc, b->volt, b->ai, b->rm, b->fcc, b->cyct);

	cfg.drv_data = b;
	cfg.fwnode = dev_fwnode(&pdev->dev);
	b->psy = devm_power_supply_register(&pdev->dev, &hdq_desc, &cfg);
	return PTR_ERR_OR_ZERO(b->psy);
}

static const struct of_device_id hdq_of_match[] = {
	{ .compatible = "apple,s5l8950x-hdq-battery", .data = &hdq_s5l8950x },
	{ .compatible = "apple,s5l8940x-hdq-battery", .data = &hdq_s5l8940x },
	{ }
};
MODULE_DEVICE_TABLE(of, hdq_of_match);

static struct platform_driver hdq_driver = {
	.probe = hdq_probe,
	.driver = {
		.name = "apple-hdq-battery",
		.of_match_table = hdq_of_match,
	},
};
module_platform_driver(hdq_driver);

MODULE_DESCRIPTION("bq27540 gas gauge on HDQ through UART5 (A5 iPads, iPhone 5)");
MODULE_LICENSE("GPL");
