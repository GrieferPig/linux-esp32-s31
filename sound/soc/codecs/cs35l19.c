// SPDX-License-Identifier: GPL-2.0-only
/*
 * Cirrus Logic CS35L19 boosted class-D speaker amplifier (iPad mini 1 and 2,
 * iPhone 6s and 6s Plus).
 *
 * The CS35L19 is the CS35L33's sibling -- the register map matches it reset
 * value for reset value -- with Apple's power-on sequence, which is what this
 * driver runs, taken from iOS 8.4.1's AppleCS35L19Amp (12H321, text
 * 0x80af4de0; docs/research/p105-audio.md):
 *
 *   - the amp needs MCLK (12.000 MHz) before it leaves power-down: without it
 *     INT_STATUS_2 keeps PDN_DONE whatever else is right;
 *   - it watches a KEEPALIVE input and stops when nobody toggles it; iOS
 *     flips the pin every 20 ms, and so does this driver;
 *   - its serial port is a TDM receiver: the audio slot's byte offset and
 *     depth go in RX_AUD (0x36), the sense outputs (0x2d..0x35) stay off.
 *
 * Both amps of the iPad share one reset line and one keep-alive line; the
 * reset is requested non-exclusively, and only the node that carries the
 * keep-alive GPIO toggles it.
 *
 * On the iPad mini 2 the SoC is a consumer of the TDM frame: one amp drives
 * it from MCLK, and the other reads it. The link says which one, by the
 * clock provider flags of that amp's endpoint.
 *
 * The iPhone 6s and 6s Plus have a second one for the Taptic Engine, a
 * linear resonant actuator (apple,actuator), on the speaker's TDM frame.
 * iOS keeps it in its limits with the amp's voltage and current sense,
 * which Linux does not read. Here its gain stops at -6 dB, and its path
 * has a "Haptics" switch, off by default. Run time and duty are bounded
 * where the samples pass, in the MCA driver (apple/s8000-mca.c), since a
 * sound server keeps the stream running whether the actuator plays or not.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#define CS35L19_DEVID_AB	0x01
#define CS35L19_REV_ID		0x05
#define CS35L19_PWRCTL1		0x06
#define CS35L19_PWRCTL2		0x07
#define CS35L19_CLK_CTL		0x08
#define CS35L19_BST_PEAK	0x09
#define CS35L19_PROTECT_CTL	0x0a
#define CS35L19_BST_CTL1	0x0b
#define CS35L19_BST_CTL2	0x0c
#define CS35L19_ADSP_CTL	0x0d
#define  CS35L19_ADSP_PROVIDER	BIT(6)	/* drive BCLK and FSYNC */
#define CS35L19_ADC_CTL		0x0e
#define CS35L19_DAC_CTL		0x0f
#define CS35L19_DIG_VOL		0x10
#define CS35L19_CLASSD_CTL	0x11
#define CS35L19_AMP_CTL		0x12
#define CS35L19_INT_STATUS_1	0x15
#define CS35L19_INT_STATUS_2	0x16
#define CS35L19_INT_OTE		BIT(0)	/* INT_STATUS_1: over-temperature shutdown */
#define CS35L19_INT_OTW		BIT(1)	/* over-temperature warning */
#define CS35L19_INT_AMP_SHORT	BIT(2)	/* output short shutdown */
#define CS35L19_PDN_AMP		BIT(7)	/* PWRCTL1 */
#define CS35L19_WATCH_MS	500
#define CS35L19_TX_VMON		0x2d	/* .. 0x31: V, I, VP, VBST, FLAG */
#define CS35L19_TX_EN1		0x32	/* .. 0x35 */
#define CS35L19_RX_AUD		0x36
#define CS35L19_RX_SPLY		0x37
#define CS35L19_RX_ALIVE	0x38
#define CS35L19_MAX_REG		0x7f

#define CS35L19_VOL_MUTE	0x19	/* what iOS writes to mute */
#define CS35L19_VOL_0DB		0x00
#define CS35L19_CFG_LEN		20

#define CS35L19_ACT_VOL_MAX	0xf4	/* -6 dB */
#define CS35L19_ACT_VOL_DEFAULT	0xd8	/* -20 dB */

/* The ADT's speaker-config for P105AP, the same for both amps. */
static const u8 cs35l19_default_cfg[CS35L19_CFG_LEN] = {
	0xff, 0x26, 0x02, 0x70, 0x6a, 0x80, 0x30, 0x1e, 0x02, 0x04,
	0x0c, 0x8a, 0x8a, 0x10, 0x74, 0x03, 0x05, 0x00, 0x00, 0x00,
};

struct cs35l19 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;		/* held while the amp is powered */
	struct gpio_desc *reset;
	struct gpio_desc *keepalive;
	struct delayed_work alive_work;
	struct hrtimer alive_timer;
	bool alive_level;
	bool independent_reset;		/* cirrus,independent-reset */
	struct mutex lock;		/* gain changes and power sequencing */
	bool powered;
	u8 volume;			/* DIG_VOL as set; the amp may be in reset */
	struct delayed_work watch_work;
	bool faulted;			/* OTE or AMP_SHORT seen: amp held off */
	u8 cfg[CS35L19_CFG_LEN];
	unsigned int rev;
	unsigned int rate_code;
	unsigned int slot;		/* TDM slot index */
	unsigned int slot_bytes;	/* TDM slot width in bytes, 2 or 4 */
	bool provider;			/* drives the TDM frame */
	bool actuator;			/* apple,actuator */
	u8 vol_limit;			/* cirrus,volume-limit as a DIG_VOL code; 0: none */
	struct snd_kcontrol_new vol_ctl;	/* this amp's "Speaker Volume" */
	struct soc_mixer_control vol_mc;
};

/*
 * DIG_VOL counts 0.5 dB steps: 0x34 is -102 dB, 0xff -0.5 dB, 0x00 0 dB and
 * 0x18 +12 dB; 0x19 is iOS's mute. iOS may go above 0 dB because its speaker
 * protection (the amp's V/I sense, read back on the serial port) keeps the
 * speaker in its limits. Linux has no speaker protection yet, so the gain
 * stays at 0 dB or below: a positive gain, however it got into the register,
 * becomes 0 dB, and the codes above +12 dB become the mute. An actuator's
 * gain stops at -6 dB instead, and a board may give its speaker a lower top
 * than 0 dB (cirrus,volume-limit).
 */
static unsigned int cs35l19_safe_vol(struct cs35l19 *cs, unsigned int vol)
{
	vol &= 0xff;
	if (vol > CS35L19_VOL_0DB && vol < CS35L19_VOL_MUTE)
		vol = CS35L19_VOL_0DB;
	else if (vol >= CS35L19_VOL_MUTE && vol < 0x34)
		return CS35L19_VOL_MUTE;
	if (cs->actuator && (vol == CS35L19_VOL_0DB || vol > CS35L19_ACT_VOL_MAX))
		return CS35L19_ACT_VOL_MAX;
	if (cs->vol_limit && (vol == CS35L19_VOL_0DB || vol > cs->vol_limit))
		return cs->vol_limit;
	return vol;
}

static void cs35l19_alive(struct work_struct *work)
{
	struct cs35l19 *cs = container_of(to_delayed_work(work), struct cs35l19,
					  alive_work);

	cs->alive_level = !cs->alive_level;
	gpiod_set_value_cansleep(cs->keepalive, cs->alive_level);
	schedule_delayed_work(&cs->alive_work, msecs_to_jiffies(20));
}

/*
 * A KEEPALIVE on a SoC GPIO (the iPhone 5's) is flipped from a timer, so its
 * edges don't depend on system workqueue latency during playback.
 */
static enum hrtimer_restart cs35l19_alive_tick(struct hrtimer *timer)
{
	struct cs35l19 *cs = container_of(timer, struct cs35l19, alive_timer);

	cs->alive_level = !cs->alive_level;
	gpiod_set_value(cs->keepalive, cs->alive_level);
	hrtimer_forward_now(timer, ms_to_ktime(20));
	return HRTIMER_RESTART;
}

static void cs35l19_alive_start(struct cs35l19 *cs)
{
	if (!cs->keepalive)
		return;
	if (gpiod_cansleep(cs->keepalive))
		schedule_delayed_work(&cs->alive_work, 0);
	else
		hrtimer_start(&cs->alive_timer, 0, HRTIMER_MODE_REL);
}

static void cs35l19_alive_stop(struct cs35l19 *cs)
{
	if (!cs->keepalive)
		return;
	hrtimer_cancel(&cs->alive_timer);
	cancel_delayed_work_sync(&cs->alive_work);
}

/* Retain the first failed register in an ordered initialization sequence. */
struct cs35l19_seq {
	struct cs35l19 *cs;
	int error;
};

static void cs35l19_update(struct cs35l19_seq *seq, u8 reg, u8 mask, u8 val)
{
	if (seq->error)
		return;
	if (mask == 0xff)
		seq->error = regmap_write(seq->cs->regmap, reg, val);
	else
		seq->error = regmap_update_bits(seq->cs->regmap, reg, mask, val);
	if (seq->error)
		dev_err(seq->cs->dev, "register %02x write failed: %d\n", reg, seq->error);
}

static void cs35l19_write(struct cs35l19_seq *seq, u8 reg, u8 val)
{
	cs35l19_update(seq, reg, 0xff, val);
}

/*
 * The amp's own protections: on over-temperature (OTE) or a shorted output
 * (AMP_SHORT) it shuts its output down by itself, and it stays down until
 * the release bits in AMP_CTL[3:0] are toggled, which this driver never
 * does (power_on changes only AMP_CTL[7:4]). INT_MASK_1/2 gate only the INT
 * pin, not the protections; they stay at their reset value, all masked, as
 * iOS leaves them, and no interrupt is wired here. The status bits are
 * sticky and clear on read: poll them while the amp is on, warn on any of
 * the three, and on OTE or AMP_SHORT also mute and power the amp stage down
 * until the stream stops, so that nothing (not even the volume control)
 * brings the output back during this stream.
 */
static void cs35l19_watch(struct work_struct *work)
{
	struct cs35l19 *cs = container_of(to_delayed_work(work), struct cs35l19,
					  watch_work);
	struct regmap *map = cs->regmap;
	unsigned int st1;

	mutex_lock(&cs->lock);
	if (cs->powered && !regmap_read(map, CS35L19_INT_STATUS_1, &st1)) {
		if (st1 & CS35L19_INT_OTW)
			dev_warn(cs->dev, "over-temperature warning (status %02x)\n",
				 st1);
		if ((st1 & (CS35L19_INT_OTE | CS35L19_INT_AMP_SHORT)) &&
		    !cs->faulted) {
			dev_warn(cs->dev, "%s (status %02x): muted until the stream stops\n",
				 st1 & CS35L19_INT_AMP_SHORT ? "output short" :
							       "over-temperature shutdown",
				 st1);
			cs->faulted = true;
			regmap_write(map, CS35L19_DIG_VOL, CS35L19_VOL_MUTE);
			regmap_update_bits(map, CS35L19_PWRCTL1, CS35L19_PDN_AMP,
					   CS35L19_PDN_AMP);
		}
	}
	mutex_unlock(&cs->lock);
	schedule_delayed_work(&cs->watch_work, msecs_to_jiffies(CS35L19_WATCH_MS));
}

/*
 * AppleCS35L19Amp's power-on (0x80af55d4) and serial port (0x80af5be0), and
 * CS35L19_updatePower (iPhone 5 iOS 8.4.1, 0x80b41678). The sequence stops
 * at the first register write that fails. Called with cs->lock held.
 */
static int cs35l19_power_on(struct cs35l19 *cs)
{
	struct cs35l19_seq seq = { .cs = cs };
	struct regmap *map = cs->regmap;
	const u8 *cfg = cs->cfg;
	unsigned int st1, st2, i;
	int ret;

	if (cs->rev >= 0xb0) {
		cs35l19_write(&seq, 0x00, 0x99);
		cs35l19_write(&seq, 0x45, 0x3f);
		cs35l19_write(&seq, 0x46, cfg[16]);
		cs35l19_write(&seq, 0x51, 0xff);
		cs35l19_write(&seq, 0x59, 0x0a);
		cs35l19_write(&seq, 0x6b, 0x20);
		if (cfg[18])
			cs35l19_write(&seq, 0x54, cfg[18]);
		cs35l19_write(&seq, 0x00, 0x00);
	}
	if (cfg[17]) {
		cs35l19_write(&seq, 0x00, 0x99);
		cs35l19_write(&seq, 0x66, cfg[17]);
		cs35l19_write(&seq, 0x00, 0x00);
	}
	cs35l19_write(&seq, CS35L19_BST_CTL1, cfg[1] & 0x3f);
	cs35l19_update(&seq, CS35L19_BST_CTL2, 0x03, cfg[2] & 0x03);
	/*
	 * Without a keep-alive line (the iPhone 6s Plus has none) the alive
	 * watchdog trips (INT_STATUS_1 bit 5) and mutes the output; turn it
	 * off the way cs35l33 does.
	 */
	if (!cs->keepalive) {
		cs35l19_update(&seq, CS35L19_PROTECT_CTL, 0x0c, 0x08);
		cs35l19_update(&seq, CS35L19_BST_CTL2, 0x08, 0x08);
	}

	cs35l19_write(&seq, CS35L19_PWRCTL1, 0x80);	/* all on but the amp */
	cs35l19_write(&seq, CS35L19_PWRCTL2, 0xf8);	/* no V/I/VP/VBST sense, TDM */
	cs35l19_update(&seq, CS35L19_CLK_CTL, 0xc0, 0x40);	/* MCLK / 2 */
	cs35l19_write(&seq, CS35L19_BST_PEAK, cfg[0]);
	cs35l19_write(&seq, CS35L19_DIG_VOL, CS35L19_VOL_MUTE);
	cs35l19_update(&seq, CS35L19_DAC_CTL, 0x10, 0);
	cs35l19_write(&seq, CS35L19_CLASSD_CTL, 0x1c);	/* calibrate */
	cs35l19_update(&seq, CS35L19_ADC_CTL, 0xcf, 0xc4);
	cs35l19_update(&seq, CS35L19_AMP_CTL, 0xf0, cfg[3] & 0xf0);
	for (i = 0; i < 4; i++)
		cs35l19_write(&seq, 0x3a + i, cfg[12 + i]);
	if (seq.error)
		return seq.error;
	usleep_range(10000, 11000);
	cs35l19_write(&seq, CS35L19_PWRCTL1, 0x00);
	if (seq.error)
		return seq.error;
	usleep_range(8000, 9000);

	/* the first read returns the latched events, the second what persists */
	ret = regmap_read(map, CS35L19_INT_STATUS_1, &st1);
	if (!ret)
		ret = regmap_read(map, CS35L19_INT_STATUS_1, &st1);
	if (!ret)
		ret = regmap_read(map, CS35L19_INT_STATUS_2, &st2);
	if (!ret)
		ret = regmap_read(map, CS35L19_INT_STATUS_2, &st2);
	if (ret)
		return ret;
	if (st2 & 0x01)
		dev_warn(cs->dev, "still powered down after power-up (status %02x %02x): no MCLK?\n",
			 st1, st2);

	for (i = 0; i < 8; i++)
		cs35l19_write(&seq, 0x23 + i, cfg[4 + i]);
	cs35l19_update(&seq, 0x29, 0x7f, 0x14);
	cs35l19_write(&seq, CS35L19_CLASSD_CTL, 0x14);	/* calibration done */

	/* the serial port: the audio slot only, nothing sent back */
	for (i = 0; i < 5; i++)
		cs35l19_write(&seq, CS35L19_TX_VMON + i, 0x80);
	for (i = 0; i < 4; i++)
		cs35l19_write(&seq, CS35L19_TX_EN1 + i, 0);
	cs35l19_write(&seq, CS35L19_ADSP_CTL,
		      3 | (cs->provider ? CS35L19_ADSP_PROVIDER : 0));
	cs35l19_write(&seq, CS35L19_CLK_CTL, cs->rate_code);
	/* RX_AUD: [4:0] byte offset of the slot, [6:5] its width in bytes - 1 */
	cs35l19_write(&seq, CS35L19_RX_AUD, (cs->slot * cs->slot_bytes) |
		      ((cs->slot_bytes - 1) << 5));
	cs35l19_write(&seq, CS35L19_RX_SPLY, 0x80);
	cs35l19_write(&seq, CS35L19_RX_ALIVE, 0x80);
	if (cs->independent_reset) {
		/* the end of iOS's sequence on the iPhone 5 */
		cs35l19_update(&seq, CS35L19_BST_CTL1, 0x40, 0);
		cs35l19_update(&seq, CS35L19_BST_CTL2, 0x10, 0);
	}
	if (seq.error)
		return seq.error;

	/* an amp with its own reset is kept alive once it is powered */
	if (cs->independent_reset)
		cs35l19_alive_start(cs);
	return regmap_write(map, CS35L19_DIG_VOL, cs35l19_safe_vol(cs, cs->volume));
}

/* Called with cs->lock held. */
static void cs35l19_power_off(struct cs35l19 *cs)
{
	struct regmap *map = cs->regmap;

	cs->faulted = false;
	regmap_write(map, CS35L19_DIG_VOL, CS35L19_VOL_MUTE);
	regmap_update_bits(map, CS35L19_PWRCTL1, 0x80, 0x80);
	regmap_write(map, CS35L19_PWRCTL2, 0xfe);
	usleep_range(1000, 2000);
	regmap_write(map, CS35L19_PWRCTL1, 0x87);
	usleep_range(4000, 5000);
	/* an amp that stays out of reset shows the gain that is set */
	if (!cs->independent_reset)
		regmap_write(map, CS35L19_DIG_VOL,
			     cs35l19_safe_vol(cs, cs->volume));
}

static int cs35l19_amp_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct cs35l19 *cs = snd_soc_component_get_drvdata(component);
	struct clk *mclk;
	int ret;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/*
		 * Taken for each power-up, not held from probe: MCLK's provider
		 * is the MCA, which can be unbound and bound again while this
		 * driver stays bound, and a clock kept across that only fails.
		 */
		mclk = clk_get(cs->dev, "mclk");
		if (IS_ERR(mclk))
			return dev_err_probe(cs->dev, PTR_ERR(mclk), "no MCLK\n");
		ret = clk_prepare_enable(mclk);
		if (ret) {
			clk_put(mclk);
			return ret;
		}
		mutex_lock(&cs->lock);
		/*
		 * An amp with its own reset (the iPhone 5's) leaves reset only
		 * while it is powered and gets KEEPALIVE once it is, as iOS's
		 * CS35L19_updatePower does; amps on a shared reset (the iPad
		 * mini's) are kept alive from before power-on.
		 */
		if (cs->independent_reset) {
			gpiod_set_value_cansleep(cs->reset, 0);
			usleep_range(2000, 3000);
		} else {
			cs35l19_alive_start(cs);
		}
		ret = cs35l19_power_on(cs);
		if (ret) {
			cs35l19_alive_stop(cs);
			/* back down from wherever the sequence stopped */
			regmap_write(cs->regmap, 0x00, 0x00);
			cs35l19_power_off(cs);
			if (cs->independent_reset)
				gpiod_set_value_cansleep(cs->reset, 1);
			mutex_unlock(&cs->lock);
			clk_disable_unprepare(mclk);
			clk_put(mclk);
			return ret;
		}
		cs->powered = true;
		cs->mclk = mclk;
		mutex_unlock(&cs->lock);
		schedule_delayed_work(&cs->watch_work,
				      msecs_to_jiffies(CS35L19_WATCH_MS));
		return 0;
	case SND_SOC_DAPM_POST_PMD:
		/* DAPM powers a widget down even when its power-up failed */
		if (!cs->mclk)
			return 0;
		cancel_delayed_work_sync(&cs->watch_work);
		mutex_lock(&cs->lock);
		cs35l19_power_off(cs);
		cs35l19_alive_stop(cs);
		if (cs->independent_reset)
			gpiod_set_value_cansleep(cs->reset, 1);
		cs->powered = false;
		mutex_unlock(&cs->lock);
		clk_disable_unprepare(cs->mclk);
		clk_put(cs->mclk);
		cs->mclk = NULL;
		return 0;
	}
	return 0;
}

/*
 * -102 dB (0x34) up to 0 dB (0x00), 204 steps of 0.5 dB: the amp could go to
 * +12 dB, but without speaker protection 0 dB is the top (cs35l19_safe_vol).
 */
static const DECLARE_TLV_DB_SCALE(cs35l19_vol_tlv, -10200, 50, 0);

/*
 * The gain is kept here and written while the amp is powered: an amp with
 * its own reset loses its registers between streams, and a fault mute must
 * not be undone by the control. The control counts 0.5 dB steps from -102 dB.
 */
static int cs35l19_volume_get(struct snd_kcontrol *k, struct snd_ctl_elem_value *v)
{
	struct cs35l19 *cs = snd_soc_component_get_drvdata(snd_kcontrol_chip(k));

	mutex_lock(&cs->lock);
	v->value.integer.value[0] = (u8)(cs->volume - 0x34);
	mutex_unlock(&cs->lock);
	return 0;
}

static int cs35l19_volume_put(struct snd_kcontrol *k, struct snd_ctl_elem_value *v)
{
	struct cs35l19 *cs = snd_soc_component_get_drvdata(snd_kcontrol_chip(k));
	struct soc_mixer_control *mc = (struct soc_mixer_control *)k->private_value;
	long gain = v->value.integer.value[0];
	u8 volume = gain + 0x34;
	int ret = 0;

	if (gain < 0 || gain > mc->max)
		return -EINVAL;
	mutex_lock(&cs->lock);
	if (cs->volume != volume) {
		/* not into a fault mute, and not to an amp held in reset */
		if (!cs->faulted && (cs->powered || !cs->independent_reset))
			ret = regmap_write(cs->regmap, CS35L19_DIG_VOL,
					   cs35l19_safe_vol(cs, volume));
		if (!ret) {
			cs->volume = volume;
			ret = 1;
		}
	}
	mutex_unlock(&cs->lock);
	return ret;
}

static const struct snd_kcontrol_new cs35l19_controls[] = {
	SOC_SINGLE_EXT_TLV("Speaker Volume", SND_SOC_NOPM, 0, 0xcc, 0,
			   cs35l19_volume_get, cs35l19_volume_put, cs35l19_vol_tlv),
};

static const struct snd_soc_dapm_widget cs35l19_widgets[] = {
	SND_SOC_DAPM_AIF_IN("SDIN", "Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_OUT_DRV_E("AMP", SND_SOC_NOPM, 0, 0, NULL, 0,
			       cs35l19_amp_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("SPK"),
};

/* -102 dB (0x34) up to the actuator's -6 dB (0xf4) */
static const struct snd_kcontrol_new cs35l19_act_controls[] = {
	SOC_SINGLE_EXT_TLV("Speaker Volume", SND_SOC_NOPM, 0,
			   CS35L19_ACT_VOL_MAX - 0x34, 0,
			   cs35l19_volume_get, cs35l19_volume_put, cs35l19_vol_tlv),
};

/*
 * Each amplifier gets its own copy of the control, so that its top can be
 * the board's limit for that amplifier.
 */
static int cs35l19_component_probe(struct snd_soc_component *component)
{
	struct cs35l19 *cs = snd_soc_component_get_drvdata(component);
	const struct snd_kcontrol_new *ctl = cs->actuator ? cs35l19_act_controls :
							     cs35l19_controls;

	cs->vol_ctl = *ctl;
	cs->vol_mc = *(struct soc_mixer_control *)ctl->private_value;
	if (cs->vol_limit)
		cs->vol_mc.max = cs->vol_limit - 0x34;
	cs->vol_ctl.private_value = (unsigned long)&cs->vol_mc;
	return snd_soc_add_component_controls(component, &cs->vol_ctl, 1);
}

static const struct snd_kcontrol_new cs35l19_haptics_switch =
	SOC_DAPM_SINGLE_VIRT("Switch", 1);

static const struct snd_soc_dapm_route cs35l19_routes[] = {
	{ "AMP", NULL, "SDIN" },
	{ "SPK", NULL, "AMP" },
};

static const struct snd_soc_dapm_widget cs35l19_act_widgets[] = {
	SND_SOC_DAPM_AIF_IN("SDIN", "Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_SWITCH("Haptics", SND_SOC_NOPM, 0, 0,
			    &cs35l19_haptics_switch),
	SND_SOC_DAPM_OUT_DRV_E("AMP", SND_SOC_NOPM, 0, 0, NULL, 0,
			       cs35l19_amp_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("SPK"),
};

static const struct snd_soc_dapm_route cs35l19_act_routes[] = {
	{ "Haptics", "Switch", "SDIN" },
	{ "AMP", NULL, "Haptics" },
	{ "SPK", NULL, "AMP" },
};

static int cs35l19_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct cs35l19 *cs = snd_soc_component_get_drvdata(dai->component);

	/* the rate codes iOS writes to CLK_CTL, with MCLK = 12 MHz */
	switch (params_rate(params)) {
	case 48000:
		cs->rate_code = 0x49;
		break;
	case 44100:
		cs->rate_code = 0x4b;
		break;
	case 32000:
		cs->rate_code = 0x4d;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int cs35l19_set_tdm_slot(struct snd_soc_dai *dai, unsigned int tx_mask,
				unsigned int rx_mask, int slots, int slot_width)
{
	struct cs35l19 *cs = snd_soc_component_get_drvdata(dai->component);

	if ((slot_width != 16 && slot_width != 32) || !rx_mask)
		return -EINVAL;
	cs->slot = __ffs(rx_mask);
	cs->slot_bytes = slot_width / 8;
	if (cs->slot * cs->slot_bytes > 0x1f)
		return -EINVAL;
	return 0;
}

/*
 * The amp either reads the frame (the iPad mini 1 and the iPhones, where
 * the SoC drives it) or drives it from MCLK for the SoC and the other amp
 * (the iPad mini 2's first amp, as iOS sets ADSP_CTL to 0x43 there).
 */
static int cs35l19_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct cs35l19 *cs = snd_soc_component_get_drvdata(dai->component);

	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_DSP_A)
		return -EINVAL;

	switch (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) {
	case SND_SOC_DAIFMT_CBC_CFC:
		cs->provider = false;
		return 0;
	case SND_SOC_DAIFMT_CBP_CFP:
		cs->provider = true;
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct snd_soc_dai_ops cs35l19_dai_ops = {
	.set_fmt = cs35l19_set_fmt,
	.hw_params = cs35l19_hw_params,
	.set_tdm_slot = cs35l19_set_tdm_slot,
};

static struct snd_soc_dai_driver cs35l19_dai = {
	.name = "cs35l19",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 |
			 SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S32_LE,
	},
	.ops = &cs35l19_dai_ops,
};

static const struct snd_soc_component_driver cs35l19_component = {
	.probe = cs35l19_component_probe,
	.dapm_widgets = cs35l19_widgets,
	.num_dapm_widgets = ARRAY_SIZE(cs35l19_widgets),
	.dapm_routes = cs35l19_routes,
	.num_dapm_routes = ARRAY_SIZE(cs35l19_routes),
	.use_pmdown_time = 1,
	.endianness = 1,
};

static const struct snd_soc_component_driver cs35l19_act_component = {
	.probe = cs35l19_component_probe,
	.dapm_widgets = cs35l19_act_widgets,
	.num_dapm_widgets = ARRAY_SIZE(cs35l19_act_widgets),
	.dapm_routes = cs35l19_act_routes,
	.num_dapm_routes = ARRAY_SIZE(cs35l19_act_routes),
	.use_pmdown_time = 1,
	.endianness = 1,
};

static const struct regmap_config cs35l19_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = CS35L19_MAX_REG,
	.cache_type = REGCACHE_NONE,
	/* the amp does not step the register address within a transfer */
	.use_single_read = true,
	.use_single_write = true,
};

static int cs35l19_i2c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct cs35l19 *cs;
	u32 limit;
	u8 id[3];
	int ret, n;

	cs = devm_kzalloc(dev, sizeof(*cs), GFP_KERNEL);
	if (!cs)
		return -ENOMEM;
	cs->dev = dev;
	cs->rate_code = 0x49;
	cs->slot = client->addr & 1;
	cs->slot_bytes = 4;
	mutex_init(&cs->lock);
	INIT_DELAYED_WORK(&cs->alive_work, cs35l19_alive);
	hrtimer_setup(&cs->alive_timer, cs35l19_alive_tick, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	INIT_DELAYED_WORK(&cs->watch_work, cs35l19_watch);
	cs->actuator = of_property_read_bool(dev->of_node, "apple,actuator");
	cs->independent_reset = of_property_read_bool(dev->of_node,
						      "cirrus,independent-reset");
	/* steps of 0.5 dB from -102 dB; 204 is 0 dB, the top without a limit */
	if (!cs->actuator &&
	    !of_property_read_u32(dev->of_node, "cirrus,volume-limit", &limit) &&
	    limit < 0xcc)
		cs->vol_limit = 0x34 + limit;
	i2c_set_clientdata(client, cs);

	cs->regmap = devm_regmap_init_i2c(client, &cs35l19_regmap);
	if (IS_ERR(cs->regmap))
		return PTR_ERR(cs->regmap);

	/*
	 * Shared by both amps: out of reset, and left there. An amp with a
	 * reset line of its own holds it alone, and is out of reset only for
	 * this probe and while it is powered.
	 */
	if (cs->independent_reset)
		cs->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	else
		cs->reset = devm_gpiod_get_optional(dev, "reset",
						    GPIOD_OUT_LOW | GPIOD_FLAGS_BIT_NONEXCLUSIVE);
	if (IS_ERR(cs->reset))
		return dev_err_probe(dev, PTR_ERR(cs->reset), "reset GPIO\n");
	cs->keepalive = devm_gpiod_get_optional(dev, "cirrus,keepalive",
						GPIOD_OUT_LOW);
	if (IS_ERR(cs->keepalive))
		return dev_err_probe(dev, PTR_ERR(cs->keepalive), "keep-alive GPIO\n");
	if (cs->reset)
		usleep_range(2000, 3000);

	memcpy(cs->cfg, cs35l19_default_cfg, sizeof(cs->cfg));
	n = of_property_count_u8_elems(dev->of_node, "apple,speaker-config");
	if (n == CS35L19_CFG_LEN)
		of_property_read_u8_array(dev->of_node, "apple,speaker-config",
					  cs->cfg, CS35L19_CFG_LEN);

	ret = regmap_bulk_read(cs->regmap, CS35L19_DEVID_AB, id, 3);
	if (ret)
		return dev_err_probe(dev, ret, "no answer\n");
	/* iOS's AppleCS35L19Amp drives the CS35L21 (35 A2 1x) the same way. */
	if (id[0] != 0x35 || !((id[1] == 0xa1 && (id[2] & 0xf0) == 0x90) ||
			       (id[1] == 0xa2 && (id[2] & 0xf0) == 0x10)))
		return dev_err_probe(dev, -ENODEV, "device ID %02x%02x%02x, not a CS35L19 or CS35L21\n",
				     id[0], id[1], id[2]);
	ret = regmap_read(cs->regmap, CS35L19_REV_ID, &cs->rev);
	if (ret)
		return ret;
	dev_info(dev, "CS35L%s revision %02x%s\n", id[1] == 0xa2 ? "21" : "19",
		 cs->rev, cs->actuator ? ", actuator" : "");

	if (cs->actuator) {
		/* start low; the control and power-on keep it under the cap */
		cs->volume = CS35L19_ACT_VOL_DEFAULT;
		ret = regmap_write(cs->regmap, CS35L19_DIG_VOL, cs->volume);
		if (ret)
			return ret;
	} else {
		unsigned int vol;

		ret = regmap_read(cs->regmap, CS35L19_DIG_VOL, &vol);
		if (ret)
			return ret;
		cs->volume = cs35l19_safe_vol(cs, vol);
		/* the control has no step for the mute code */
		if (cs->volume == CS35L19_VOL_MUTE)
			cs->volume = 0x34;
	}
	if (cs->independent_reset)
		gpiod_set_value_cansleep(cs->reset, 1);

	return devm_snd_soc_register_component(dev, cs->actuator ?
					       &cs35l19_act_component :
					       &cs35l19_component,
					       &cs35l19_dai, 1);
}

static void cs35l19_i2c_remove(struct i2c_client *client)
{
	struct cs35l19 *cs = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&cs->watch_work);
	hrtimer_cancel(&cs->alive_timer);
	cancel_delayed_work_sync(&cs->alive_work);
}

static const struct of_device_id cs35l19_of_match[] = {
	{ .compatible = "cirrus,cs35l19" },
	{ }
};
MODULE_DEVICE_TABLE(of, cs35l19_of_match);

static const struct i2c_device_id cs35l19_id[] = {
	{ "cs35l19" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, cs35l19_id);

static struct i2c_driver cs35l19_i2c_driver = {
	.driver = {
		.name = "cs35l19",
		.of_match_table = cs35l19_of_match,
	},
	.id_table = cs35l19_id,
	.probe = cs35l19_i2c_probe,
	.remove = cs35l19_i2c_remove,
};
module_i2c_driver(cs35l19_i2c_driver);

MODULE_DESCRIPTION("Cirrus Logic CS35L19 speaker amplifier driver");
MODULE_LICENSE("GPL");
