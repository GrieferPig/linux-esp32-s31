// SPDX-License-Identifier: GPL-2.0-only
/*
 * Cirrus Logic CS35L26 boosted speaker amplifier (iPhone 7)
 *
 * The iPhone 7's top speaker, which is also its earpiece, has a CS35L26 on
 * the AP's I2C bus. There is no public datasheet. The register map has 8-bit
 * addresses and data and resembles the CS35L35's, and the sequences below
 * are the values iOS writes. The amplifier comes out of reset set up for the
 * board's buses, so neither iOS nor this driver touch the clock and serial
 * format registers.
 *
 * It has two inputs. The PDM input carries the CS42L71 codec's receiver
 * output (the earpiece). The TDM input carries the top speaker's slot of
 * the loudspeaker frame, which the Maggie FPGA clocks. Both need the 12 MHz
 * MCLK, which the Always-On Processor switches. iOS keeps the amplifier in
 * reset whenever it is not playing, and so does this driver.
 *
 * The speaker monitor next to it (I2C address 0x21) is put in standby
 * whenever the amplifier powers up, as iOS does.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <sound/soc.h>

#define CS35L26_CHIP_ID		0x01	/* 0x35 0xa2 0x6x */
#define CS35L26_PWR_CTL1	0x06
#define CS35L26_PWR_CTL2	0x07
#define CS35L26_PWR_CTL3	0x08
#define CS35L26_AMP_INP		0x14
#define CS35L26_BST_VOL		0x1d
#define CS35L26_TDM_RX_SLOT	0x5e
#define CS35L26_STATUS		0x74	/* 0x74..0x77, read to clear */
#define CS35L26_STATUS2		0x75
#define  CS35L26_PDN_DONE	BIT(4)

/* The top speaker's slot in the loudspeaker frame (slot 1) */
#define CS35L26_TDM_SLOT_TOP	0x24

#define CS35L26_CFG_LEN		14
#define CS35L26_BST_PATCHED	0x3a	/* the boost voltage that needs patch B first */

#define CS35L26_MONITOR_ADDR	0x21
#define CS35L26_MONITOR_STANDBY	0x02

struct cs35l26 {
	struct i2c_client *i2c;
	struct i2c_client *monitor;
	struct gpio_desc *reset;
	struct clk *mclk;
	struct mutex lock;	/* the power state below */
	bool on;
	bool tdm;		/* on with the TDM input (speaker), else PDM (earpiece) */
	/*
	 * Apple's speaker-config for the board ("apple,speaker-config"), which
	 * iOS's AppleCS35L26Amp takes the amplifier's setup from: 0 volume
	 * (0x16), 1 and 2 registers 0x17 and 0x1e, 7-10 registers 0x3a-0x3d,
	 * 11 the boost voltage (0x1d), 12 whether the setup needs patch A.
	 */
	u8 cfg[CS35L26_CFG_LEN];
	bool has_cfg;
	u8 rx_slot;		/* TDM_RX_SLOT's value, from set_tdm_slot */
};

static int cs35l26_write(struct cs35l26 *amp, u8 reg, u8 val)
{
	int ret = i2c_smbus_write_byte_data(amp->i2c, reg, val);

	if (ret)
		dev_err(&amp->i2c->dev, "write %#04x = %#04x: %d\n", reg, val, ret);
	return ret;
}

static int cs35l26_read(struct cs35l26 *amp, u8 reg)
{
	return i2c_smbus_read_byte_data(amp->i2c, reg);
}

static int cs35l26_write_seq(struct cs35l26 *amp, const u8 (*seq)[2], unsigned int n)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; i < n && !ret; i++)
		ret = cs35l26_write(amp, seq[i][0], seq[i][1]);
	return ret;
}

static void cs35l26_clear_status(struct cs35l26 *amp)
{
	int i, j;

	for (i = 0; i < 2; i++)
		for (j = 0; j < 4; j++)
			cs35l26_read(amp, CS35L26_STATUS + j);
}

/* Out of reset with MCLK running, the speaker monitor in standby */
static int cs35l26_wake(struct cs35l26 *amp)
{
	int ret;

	ret = clk_prepare_enable(amp->mclk);
	if (ret)
		return ret;
	gpiod_set_value_cansleep(amp->reset, 0);
	usleep_range(1000, 2000);
	return 0;
}

static void cs35l26_sleep(struct cs35l26 *amp)
{
	gpiod_set_value_cansleep(amp->reset, 1);
	clk_disable_unprepare(amp->mclk);
}

static void cs35l26_monitor_standby(struct cs35l26 *amp)
{
	/* The iPhone 8's monitor (an AD81006) does not answer while idle */
	if (amp->monitor && !amp->has_cfg)
		i2c_smbus_write_byte_data(amp->monitor, 0x00, CS35L26_MONITOR_STANDBY);
}

/* The PDM input: the codec's receiver output, for the earpiece */
static int cs35l26_pdm_on(struct cs35l26 *amp)
{
	static const u8 seq[][2] = {
		{ CS35L26_PWR_CTL3, 0x3e }, { CS35L26_AMP_INP, 0x41 },
		{ CS35L26_PWR_CTL2, 0xfb }, { 0x17, 0x0d }, { CS35L26_PWR_CTL1, 0x00 },
		{ CS35L26_PWR_CTL2, 0xfa },
	};
	int ret;

	ret = cs35l26_wake(amp);
	if (ret)
		return ret;
	cs35l26_monitor_standby(amp);
	ret = cs35l26_write_seq(amp, seq, ARRAY_SIZE(seq));
	if (ret) {
		cs35l26_sleep(amp);
		return ret;
	}
	fsleep(8000);
	cs35l26_clear_status(amp);
	amp->on = true;
	amp->tdm = false;
	return 0;
}

/*
 * The TDM input as iOS sets it up from a board's speaker-config, without the
 * voltage and current sense slots (nothing reads them here).
 */
static int cs35l26_tdm_on_cfg(struct cs35l26 *amp)
{
	static const u8 off[][2] = {
		{ 0x52, 0x80 }, { 0x53, 0x80 }, { 0x54, 0x80 }, { 0x55, 0x80 },
		{ 0x56, 0x80 }, { 0x57, 0x80 }, { 0x58, 0x80 }, { 0x59, 0x80 },
		{ 0x61, 0x80 }, { 0x5a, 0x00 }, { 0x5b, 0x00 }, { 0x5c, 0x00 }, { 0x5d, 0x00 },
	};
	static const u8 patch_a[][2] = {
		{ 0x7f, 0x99 }, { 0x00, 0x99 }, { 0x6b, 0x9c }, { 0x00, 0x00 }, { 0x7f, 0x00 },
	};
	static const u8 patch_b[][2] = {
		{ 0x7f, 0x99 }, { 0x00, 0x99 }, { 0x19, 0x42 }, { 0x62, 0x50 },
		{ 0x00, 0x00 }, { 0x7f, 0x00 },
	};
	const u8 *c = amp->cfg;
	const u8 seq1[][2] = {
		{ 0x1e, c[2] }, { 0x17, c[1] }, { 0x15, 0x00 },
		{ 0x3a, c[7] }, { 0x3b, c[8] }, { 0x3c, c[9] }, { 0x3d, c[10] },
	};
	const u8 seq2[][2] = {
		{ CS35L26_TDM_RX_SLOT, amp->rx_slot ?: CS35L26_TDM_SLOT_TOP },
		{ 0x5f, 0x80 }, { 0x60, 0x80 },
		{ CS35L26_PWR_CTL3, 0x3c }, { 0x16, c[0] }, { CS35L26_PWR_CTL1, 0x00 },
		{ CS35L26_PWR_CTL2, 0xc8 },
	};
	int ret;

	ret = cs35l26_wake(amp);
	if (ret)
		return ret;
	ret = cs35l26_write_seq(amp, seq1, ARRAY_SIZE(seq1)) ?:
	      cs35l26_write_seq(amp, off, ARRAY_SIZE(off));
	if (!ret && c[12])
		ret = cs35l26_write_seq(amp, patch_a, ARRAY_SIZE(patch_a));
	if (!ret)
		ret = cs35l26_write_seq(amp, seq2, ARRAY_SIZE(seq2));
	if (ret) {
		cs35l26_sleep(amp);
		return ret;
	}
	fsleep(8000);
	if (c[11] == CS35L26_BST_PATCHED)
		cs35l26_write_seq(amp, patch_b, ARRAY_SIZE(patch_b));
	cs35l26_write(amp, CS35L26_BST_VOL, c[11]);
	cs35l26_clear_status(amp);
	amp->on = true;
	amp->tdm = true;
	return 0;
}

/* The TDM input: the top speaker's slot of the loudspeaker frame */
static int cs35l26_tdm_on(struct cs35l26 *amp)
{
	static const u8 seq1[][2] = {
		{ 0x1e, 0x0b }, { 0x17, 0x0d }, { 0x15, 0x00 },
		{ 0x3a, 0x08 }, { 0x3b, 0xf0 }, { 0x3c, 0xe8 }, { 0x3d, 0x40 },
		{ 0x52, 0x80 }, { 0x53, 0x80 }, { 0x54, 0x80 }, { 0x55, 0x80 },
		{ 0x56, 0x80 }, { 0x57, 0x80 }, { 0x58, 0x80 }, { 0x59, 0x80 },
		{ 0x61, 0x80 }, { 0x5a, 0x00 }, { 0x5b, 0x00 }, { 0x5c, 0x00 }, { 0x5d, 0x00 },
		{ CS35L26_TDM_RX_SLOT, CS35L26_TDM_SLOT_TOP },
	};
	static const u8 seq2[][2] = {
		{ 0x5f, 0x80 }, { 0x60, 0x80 },
		{ CS35L26_PWR_CTL3, 0x3c }, { 0x16, 0x00 }, { CS35L26_PWR_CTL1, 0x00 },
		{ CS35L26_PWR_CTL2, 0xc8 },
	};
	int ret;

	if (amp->has_cfg)
		return cs35l26_tdm_on_cfg(amp);

	ret = cs35l26_wake(amp);
	if (ret)
		return ret;
	ret = cs35l26_write_seq(amp, seq1, ARRAY_SIZE(seq1));
	if (!ret) {
		cs35l26_monitor_standby(amp);
		ret = cs35l26_write_seq(amp, seq2, ARRAY_SIZE(seq2));
	}
	if (ret) {
		cs35l26_sleep(amp);
		return ret;
	}
	fsleep(8000);
	cs35l26_write(amp, CS35L26_BST_VOL, 0x30);
	cs35l26_clear_status(amp);
	amp->on = true;
	amp->tdm = true;
	return 0;
}

static void cs35l26_off(struct cs35l26 *amp)
{
	int i, v;

	if (!amp->on)
		return;
	v = cs35l26_read(amp, CS35L26_PWR_CTL3);
	if (v >= 0)
		cs35l26_write(amp, CS35L26_PWR_CTL3, v | 0x04);
	cs35l26_write(amp, CS35L26_PWR_CTL2, 0xfb);
	cs35l26_write(amp, CS35L26_PWR_CTL1, 0x01);
	for (i = 0; i < 10; i++) {
		v = cs35l26_read(amp, CS35L26_STATUS2);
		if (v < 0 || v & CS35L26_PDN_DONE)
			break;
		usleep_range(5000, 6000);
	}
	cs35l26_write(amp, CS35L26_PWR_CTL3, 0xbe);
	cs35l26_sleep(amp);
	amp->on = false;
	amp->tdm = false;
}

static int cs35l26_pdm_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kc,
			     int event)
{
	struct cs35l26 *amp = snd_soc_component_get_drvdata(snd_soc_dapm_to_component(w->dapm));
	int ret = 0;

	mutex_lock(&amp->lock);
	if (SND_SOC_DAPM_EVENT_ON(event)) {
		/* the loudspeakers keep the amplifier while they play */
		if (!amp->on)
			ret = cs35l26_pdm_on(amp);
	} else if (amp->on && !amp->tdm) {
		cs35l26_off(amp);
	}
	mutex_unlock(&amp->lock);
	return ret;
}

static int cs35l26_tdm_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kc,
			     int event)
{
	struct cs35l26 *amp = snd_soc_component_get_drvdata(snd_soc_dapm_to_component(w->dapm));
	int ret = 0;

	mutex_lock(&amp->lock);
	if (SND_SOC_DAPM_EVENT_ON(event)) {
		/* the loudspeakers take the amplifier from the earpiece */
		if (amp->on && !amp->tdm)
			cs35l26_off(amp);
		ret = cs35l26_tdm_on(amp);
	} else if (amp->on && amp->tdm) {
		cs35l26_off(amp);
	}
	mutex_unlock(&amp->lock);
	return ret;
}

static const struct snd_soc_dapm_widget cs35l26_widgets[] = {
	SND_SOC_DAPM_INPUT("PDMIN"),
	SND_SOC_DAPM_OUT_DRV_E("PDM Amp", SND_SOC_NOPM, 0, 0, NULL, 0, cs35l26_pdm_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_INPUT("TDMIN"),
	SND_SOC_DAPM_OUT_DRV_E("TDM Amp", SND_SOC_NOPM, 0, 0, NULL, 0, cs35l26_tdm_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("SPK"),
};

static const struct snd_soc_dapm_route cs35l26_routes[] = {
	{ "PDM Amp", NULL, "PDMIN" },
	{ "SPK", NULL, "PDM Amp" },
	{ "TDM Amp", NULL, "TDMIN" },
	{ "SPK", NULL, "TDM Amp" },
};

static const struct snd_soc_component_driver cs35l26_component = {
	.name = "cs35l26",
	.dapm_widgets = cs35l26_widgets,
	.num_dapm_widgets = ARRAY_SIZE(cs35l26_widgets),
	.dapm_routes = cs35l26_routes,
	.num_dapm_routes = ARRAY_SIZE(cs35l26_routes),
	.endianness = 1,
};

/*
 * As a codec of a speaker card (the iPhone 8, where the amplifier sits on the
 * CS42L75's bus): the stream switches the TDM input on, and the card gives
 * the amplifier's slot. iOS writes the slot's first byte in the frame, with
 * the slot's width in bytes above it.
 */
static int cs35l26_set_tdm_slot(struct snd_soc_dai *dai, unsigned int tx_mask,
				unsigned int rx_mask, int slots, int slot_width)
{
	struct cs35l26 *amp = snd_soc_component_get_drvdata(dai->component);
	unsigned int bytes = slot_width / 8, slot;

	if (!rx_mask || !bytes || bytes > 4)
		return -EINVAL;
	slot = __ffs(rx_mask);
	if (slot * bytes > 0x1f)
		return -EINVAL;
	amp->rx_slot = slot ? (((bytes << 5) + 0xe0) | (slot * bytes)) & 0xff : 0xc0;
	return 0;
}

static const struct snd_soc_dai_ops cs35l26_dai_ops = {
	.set_tdm_slot = cs35l26_set_tdm_slot,
};

static struct snd_soc_dai_driver cs35l26_dai = {
	.name = "cs35l26-tdm",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 1,
		.channels_max = 16,
		.rates = SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
	.ops = &cs35l26_dai_ops,
};

static const struct snd_soc_dapm_widget cs35l26_dai_widgets[] = {
	SND_SOC_DAPM_AIF_IN("TDM RX", "Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_OUT_DRV_E("TDM Amp", SND_SOC_NOPM, 0, 0, NULL, 0, cs35l26_tdm_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("SPK"),
};

static const struct snd_soc_dapm_route cs35l26_dai_routes[] = {
	{ "TDM Amp", NULL, "TDM RX" },
	{ "SPK", NULL, "TDM Amp" },
};

static const struct snd_soc_component_driver cs35l26_dai_component = {
	.name = "cs35l26",
	.dapm_widgets = cs35l26_dai_widgets,
	.num_dapm_widgets = ARRAY_SIZE(cs35l26_dai_widgets),
	.dapm_routes = cs35l26_dai_routes,
	.num_dapm_routes = ARRAY_SIZE(cs35l26_dai_routes),
	.endianness = 1,
};

static int cs35l26_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct cs35l26 *amp;
	int id[3], i;

	amp = devm_kzalloc(dev, sizeof(*amp), GFP_KERNEL);
	if (!amp)
		return -ENOMEM;
	amp->i2c = i2c;
	mutex_init(&amp->lock);
	i2c_set_clientdata(i2c, amp);

	amp->mclk = devm_clk_get(dev, "mclk");
	if (IS_ERR(amp->mclk))
		return dev_err_probe(dev, PTR_ERR(amp->mclk), "MCLK\n");
	amp->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(amp->reset))
		return dev_err_probe(dev, PTR_ERR(amp->reset), "reset GPIO\n");

	/* The ID registers answer in reset release without MCLK. */
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(amp->reset, 0);
	usleep_range(1000, 2000);
	for (i = 0; i < 3; i++)
		id[i] = cs35l26_read(amp, CS35L26_CHIP_ID + i);
	gpiod_set_value_cansleep(amp->reset, 1);
	if (id[0] != 0x35 || id[1] != 0xa2)
		return dev_err_probe(dev, -ENODEV, "unexpected ID %02x %02x %02x\n",
				     id[0], id[1], id[2]);
	dev_info(dev, "CS35L26, ID %02x%02x%02x\n", id[0], id[1], id[2]);

	amp->monitor = devm_i2c_new_dummy_device(dev, i2c->adapter, CS35L26_MONITOR_ADDR);
	if (IS_ERR(amp->monitor))
		amp->monitor = NULL;

	if (of_property_present(dev->of_node, "apple,speaker-config")) {
		if (of_property_read_u8_array(dev->of_node, "apple,speaker-config", amp->cfg,
					      CS35L26_CFG_LEN))
			return dev_err_probe(dev, -EINVAL, "apple,speaker-config\n");
		amp->has_cfg = true;
	}

	if (of_property_present(dev->of_node, "#sound-dai-cells"))
		return devm_snd_soc_register_component(dev, &cs35l26_dai_component,
						       &cs35l26_dai, 1);
	return devm_snd_soc_register_component(dev, &cs35l26_component, NULL, 0);
}

static void cs35l26_remove(struct i2c_client *i2c)
{
	struct cs35l26 *amp = i2c_get_clientdata(i2c);

	mutex_lock(&amp->lock);
	cs35l26_off(amp);
	mutex_unlock(&amp->lock);
}

static const struct of_device_id cs35l26_of_match[] = {
	{ .compatible = "cirrus,cs35l26" },
	{}
};
MODULE_DEVICE_TABLE(of, cs35l26_of_match);

static const struct i2c_device_id cs35l26_id[] = {
	{ "cs35l26" },
	{}
};
MODULE_DEVICE_TABLE(i2c, cs35l26_id);

static struct i2c_driver cs35l26_driver = {
	.driver = {
		.name = "cs35l26",
		.of_match_table = cs35l26_of_match,
	},
	.id_table = cs35l26_id,
	.probe = cs35l26_probe,
	.remove = cs35l26_remove,
};
module_i2c_driver(cs35l26_driver);

MODULE_DESCRIPTION("Cirrus Logic CS35L26 speaker amplifier (iPhone 7)");
MODULE_LICENSE("GPL");
