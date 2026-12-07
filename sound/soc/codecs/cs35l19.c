// SPDX-License-Identifier: GPL-2.0-only
/*
 * Cirrus Logic CS35L19 boosted class-D speaker amplifier (iPad mini 1, iPhone 5).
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
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/i2c.h>
#include <linux/module.h>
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
#define CS35L19_BST_CTL1	0x0b
#define CS35L19_BST_CTL2	0x0c
#define CS35L19_ADSP_CTL	0x0d
#define CS35L19_ADC_CTL		0x0e
#define CS35L19_DAC_CTL		0x0f
#define CS35L19_DIG_VOL		0x10
#define CS35L19_CLASSD_CTL	0x11
#define CS35L19_AMP_CTL		0x12
#define CS35L19_INT_STATUS_1	0x15
#define CS35L19_INT_STATUS_2	0x16
#define CS35L19_TX_VMON		0x2d	/* .. 0x31: V, I, VP, VBST, FLAG */
#define CS35L19_TX_EN1		0x32	/* .. 0x35 */
#define CS35L19_RX_AUD		0x36
#define CS35L19_RX_SPLY		0x37
#define CS35L19_RX_ALIVE	0x38
#define CS35L19_MAX_REG		0x7f

#define CS35L19_VOL_MUTE	0x19	/* what iOS writes to mute */
#define CS35L19_CFG_LEN		20

/* The ADT's speaker-config for P105AP, the same for both amps. */
static const u8 cs35l19_default_cfg[CS35L19_CFG_LEN] = {
	0xff, 0x26, 0x02, 0x70, 0x6a, 0x80, 0x30, 0x1e, 0x02, 0x04,
	0x0c, 0x8a, 0x8a, 0x10, 0x74, 0x03, 0x05, 0x00, 0x00, 0x00,
};

struct cs35l19 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset;
	struct gpio_desc *keepalive;
	struct delayed_work alive_work;
	struct hrtimer alive_timer;
	struct mutex lock;	/* gain changes and power sequencing */
	bool alive_level;
	bool independent_reset;
	bool powered;
	bool clock_provider;
	u8 volume;
	u8 slot_bytes;
	u8 cfg[CS35L19_CFG_LEN];
	unsigned int rev;
	unsigned int rate_code;
	unsigned int slot;		/* TDM slot index (slots are 32 bits) */
};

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
 * The first read returns the latched events, the second the faults that
 * persist.  Status 2 bit 0 still set after power-up means the amp stayed
 * powered down, most likely without MCLK.
 */
static int cs35l19_status(struct cs35l19 *cs)
{
	unsigned int latched[2], current_status[2];
	int ret, i;

	for (i = 0; i < 2; i++) {
		ret = regmap_read(cs->regmap, CS35L19_INT_STATUS_1 + i, &latched[i]);
		if (ret)
			return ret;
		ret = regmap_read(cs->regmap, CS35L19_INT_STATUS_1 + i, &current_status[i]);
		if (ret)
			return ret;
	}
	if (current_status[1] & 0x01)
		dev_warn(cs->dev, "still powered down after power-up (status %02x %02x): no MCLK?\n",
			 current_status[0], current_status[1]);
	else
		dev_dbg(cs->dev, "power-up faults latched %02x/%02x current %02x/%02x\n",
			latched[0], latched[1], current_status[0], current_status[1]);
	return 0;
}

static void cs35l19_serial(struct cs35l19 *cs, struct cs35l19_seq *seq)
{
	unsigned int i;

	for (i = 0; i < 5; i++)
		cs35l19_write(seq, CS35L19_TX_VMON + i, 0x80);
	cs35l19_write(seq, CS35L19_ADSP_CTL, cs->clock_provider ? 0x43 : 3);
	cs35l19_write(seq, CS35L19_CLK_CTL, cs->rate_code);
	for (i = 0; i < 4; i++)
		cs35l19_write(seq, CS35L19_TX_EN1 + i, 0);
	cs35l19_write(seq, CS35L19_RX_AUD, cs->slot * cs->slot_bytes |
			     ((cs->slot_bytes - 1) << 5));
	cs35l19_write(seq, CS35L19_RX_ALIVE, 0x80);
	cs35l19_write(seq, CS35L19_RX_SPLY, 0x80);
	cs35l19_update(seq, CS35L19_BST_CTL1, 0x40, 0);
	cs35l19_update(seq, CS35L19_BST_CTL2, 0x10, 0);
}

/* CS35L19_updatePower (iPhone 5 iOS 8.4.1, 0x80b41678). */
static int cs35l19_power_on(struct cs35l19 *cs)
{
	struct cs35l19_seq seq = { .cs = cs };
	const u8 *cfg = cs->cfg;
	ktime_t deadline;
	s64 remaining;
	unsigned int i;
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

	cs35l19_write(&seq, CS35L19_PWRCTL1, 0x80);	/* all on but the amp */
	deadline = ktime_add_ms(ktime_get(), 10);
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
	remaining = ktime_us_delta(deadline, ktime_get());
	if (remaining > 0)
		usleep_range(remaining, remaining + 500);
	cs35l19_write(&seq, CS35L19_PWRCTL1, 0x00);
	usleep_range(8000, 9000);

	if (seq.error)
		return seq.error;
	ret = cs35l19_status(cs);
	if (ret)
		return ret;

	for (i = 0; i < 8; i++)
		cs35l19_write(&seq, 0x23 + i, cfg[4 + i]);
	cs35l19_update(&seq, 0x29, 0x7f, 0x14);
	cs35l19_write(&seq, CS35L19_CLASSD_CTL, 0x14);	/* calibration done */

	cs35l19_serial(cs, &seq);
	if (seq.error)
		return seq.error;
	if (cs->independent_reset)
		cs35l19_alive_start(cs);
	return regmap_write(cs->regmap, CS35L19_DIG_VOL, cs->volume);
}

static void cs35l19_power_off(struct cs35l19 *cs)
{
	struct regmap *map = cs->regmap;

	regmap_write(map, CS35L19_DIG_VOL, CS35L19_VOL_MUTE);
	regmap_update_bits(map, CS35L19_PWRCTL1, 0x80, 0x80);
	regmap_write(map, CS35L19_PWRCTL2, 0xfe);
	usleep_range(1000, 2000);
	regmap_write(map, CS35L19_PWRCTL1, 0x87);
	usleep_range(4000, 5000);
}

static int cs35l19_amp_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct cs35l19 *cs = snd_soc_component_get_drvdata(component);
	int ret;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/*
		 * Looked up here, not at probe: MCLK's provider is the sound
		 * card's own driver, which waits for this one to probe.
		 */
		if (!cs->mclk) {
			struct clk *mclk = devm_clk_get(cs->dev, "mclk");

			if (IS_ERR(mclk))
				return dev_err_probe(cs->dev, PTR_ERR(mclk), "no MCLK\n");
			cs->mclk = mclk;
		}
		ret = clk_prepare_enable(cs->mclk);
		if (ret)
			return ret;
		mutex_lock(&cs->lock);
		/*
		 * An amp with its own reset (the iPhone 5's) gets KEEPALIVE once
		 * it is powered, as iOS's CS35L19_updatePower does; amps on a
		 * shared reset (the iPad mini's) are kept alive from before
		 * power-on, as this driver always did for them.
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
			regmap_write(cs->regmap, 0x00, 0x00);
			cs35l19_power_off(cs);
			if (cs->independent_reset)
				gpiod_set_value_cansleep(cs->reset, 1);
			clk_disable_unprepare(cs->mclk);
		} else {
			cs->powered = true;
		}
		mutex_unlock(&cs->lock);
		return ret;
	case SND_SOC_DAPM_POST_PMD:
		mutex_lock(&cs->lock);
		if (cs->powered) {
			cs35l19_power_off(cs);
			cs35l19_alive_stop(cs);
			if (cs->independent_reset)
				gpiod_set_value_cansleep(cs->reset, 1);
			clk_disable_unprepare(cs->mclk);
			cs->powered = false;
		}
		mutex_unlock(&cs->lock);
		return 0;
	}
	return 0;
}

/* 0.5 dB steps around 0 dB: 0x34 is -102 dB, 0x00 0 dB, 0x18 +12 dB */
static const DECLARE_TLV_DB_SCALE(cs35l19_vol_tlv, -10200, 50, 0);

static int cs35l19_volume_get(struct snd_kcontrol *k, struct snd_ctl_elem_value *v)
{
	struct cs35l19 *cs = snd_soc_component_get_drvdata(snd_soc_kcontrol_component(k));

	mutex_lock(&cs->lock);
	v->value.integer.value[0] = (u8)(cs->volume - 0x34);
	mutex_unlock(&cs->lock);
	return 0;
}

static int cs35l19_volume_put(struct snd_kcontrol *k, struct snd_ctl_elem_value *v)
{
	struct cs35l19 *cs = snd_soc_component_get_drvdata(snd_soc_kcontrol_component(k));
	long gain = v->value.integer.value[0];
	u8 volume = gain + 0x34;
	int ret = 0;

	if (gain < 0 || gain > 0xe4)
		return -EINVAL;
	mutex_lock(&cs->lock);
	if (cs->volume != volume) {
		if (cs->powered)
			ret = regmap_write(cs->regmap, CS35L19_DIG_VOL, volume);
		if (!ret) {
			cs->volume = volume;
			ret = 1;
		}
	}
	mutex_unlock(&cs->lock);
	return ret;
}

static const struct snd_kcontrol_new cs35l19_controls[] = {
	SOC_SINGLE_EXT_TLV("Speaker Volume", SND_SOC_NOPM, 0, 0xe4, 0,
			   cs35l19_volume_get, cs35l19_volume_put, cs35l19_vol_tlv),
};

static const struct snd_soc_dapm_widget cs35l19_widgets[] = {
	SND_SOC_DAPM_AIF_IN("SDIN", "Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_OUT_DRV_E("AMP", SND_SOC_NOPM, 0, 0, NULL, 0,
			       cs35l19_amp_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("SPK"),
};

static const struct snd_soc_dapm_route cs35l19_routes[] = {
	{ "AMP", NULL, "SDIN" },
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

	if ((slot_width != 32 && slot_width != 16) || !rx_mask)
		return -EINVAL;
	cs->slot = __ffs(rx_mask);
	cs->slot_bytes = slot_width / 8;
	return 0;
}

static int cs35l19_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct cs35l19 *cs = snd_soc_component_get_drvdata(dai->component);

	switch (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) {
	case SND_SOC_DAIFMT_CBP_CFP:
		cs->clock_provider = true;
		return 0;
	case SND_SOC_DAIFMT_CBC_CFC:
		cs->clock_provider = false;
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
	.controls = cs35l19_controls,
	.num_controls = ARRAY_SIZE(cs35l19_controls),
	.dapm_widgets = cs35l19_widgets,
	.num_dapm_widgets = ARRAY_SIZE(cs35l19_widgets),
	.dapm_routes = cs35l19_routes,
	.num_dapm_routes = ARRAY_SIZE(cs35l19_routes),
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
	u8 id[3];
	unsigned int vol;
	int ret, n;

	cs = devm_kzalloc(dev, sizeof(*cs), GFP_KERNEL);
	if (!cs)
		return -ENOMEM;
	cs->dev = dev;
	cs->rate_code = 0x49;
	cs->slot = client->addr & 1;
	cs->slot_bytes = 4;
	mutex_init(&cs->lock);
	cs->independent_reset = device_property_read_bool(dev, "cirrus,independent-reset");
	hrtimer_init(&cs->alive_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	cs->alive_timer.function = cs35l19_alive_tick;
	INIT_DELAYED_WORK(&cs->alive_work, cs35l19_alive);
	i2c_set_clientdata(client, cs);

	cs->regmap = devm_regmap_init_i2c(client, &cs35l19_regmap);
	if (IS_ERR(cs->regmap))
		return PTR_ERR(cs->regmap);

	/* shared by both amps: out of reset, and left there */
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
	if (id[0] != 0x35 || id[1] != 0xa1 || (id[2] & 0xf0) != 0x90)
		return dev_err_probe(dev, -ENODEV, "device ID %02x%02x%02x, not a CS35L19\n",
				     id[0], id[1], id[2]);
	ret = regmap_read(cs->regmap, CS35L19_REV_ID, &cs->rev);
	if (ret)
		return ret;
	ret = regmap_read(cs->regmap, CS35L19_DIG_VOL, &vol);
	if (ret)
		return ret;
	cs->volume = vol > 0x18 && vol < 0x34 ? 0x34 : vol;
	if (cs->independent_reset)
		gpiod_set_value_cansleep(cs->reset, 1);
	dev_info(dev, "CS35L19 revision %02x\n", cs->rev);

	return devm_snd_soc_register_component(dev, &cs35l19_component,
					       &cs35l19_dai, 1);
}

static void cs35l19_i2c_remove(struct i2c_client *client)
{
	struct cs35l19 *cs = i2c_get_clientdata(client);

	cs35l19_alive_stop(cs);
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

MODULE_DESCRIPTION("Cirrus Logic CS35L19 speaker amplifier (iPad mini 1, iPhone 5)");
MODULE_LICENSE("GPL");
