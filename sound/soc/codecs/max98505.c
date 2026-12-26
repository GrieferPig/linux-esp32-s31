// SPDX-License-Identifier: GPL-2.0-only
/*
 * MAX98505 mono class-D speaker amplifier with a boost converter
 *
 * Copyright 2011-2012 Maxim Integrated Products
 */

#include <linux/bitfield.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#define MAX98505_DAI_CLK_MODE1		0x1a
#define MAX98505_DAI_CLK_SOURCE_BCLK	BIT(6)
#define MAX98505_DAI_CLK_MODE2		0x1b
#define MAX98505_DAI_SR			GENMASK(7, 4)
#define MAX98505_DAI_PROVIDER		BIT(3)
#define MAX98505_DAI_BSEL		GENMASK(2, 0)
#define MAX98505_DAI_BSEL_32		0
#define MAX98505_DAI_BSEL_64		2
#define MAX98505_FORMAT			0x20
#define MAX98505_DAI_CHANSZ		GENMASK(7, 6)
#define MAX98505_DAI_CHANSZ_16		1
#define MAX98505_DAI_CHANSZ_32		3
#define MAX98505_DAI_WCI		BIT(3)
#define MAX98505_DAI_BCI		BIT(2)
#define MAX98505_DAI_DLY		BIT(1)
#define MAX98505_TDM_SLOT_SELECT	0x21
#define MAX98505_DOUT_HIZ_CFG1		0x27
#define MAX98505_DOUT_HIZ_CFG2		0x28
#define MAX98505_DOUT_HIZ_CFG3		0x29
#define MAX98505_DOUT_HIZ_CFG4		0x2a
#define MAX98505_FILTERS		0x2c
#define MAX98505_GAIN			0x2d
#define MAX98505_DAC_IN_SEL		GENMASK(6, 5)
#define MAX98505_DAC_IN_SEL_DIV2_SUM	3
#define MAX98505_SPK_GAIN_SHIFT		0
#define MAX98505_ALC_CONFIGURATION	0x34
#define MAX98505_BLOCK_ENABLE		0x36
#define MAX98505_BST_EN_SHIFT		7
#define MAX98505_SPK_EN_SHIFT		4
#define MAX98505_CONFIGURATION		0x37
#define MAX98505_GLOBAL_ENABLE		0x38
#define MAX98505_EN_SHIFT		7
#define MAX98505_BOOST_LIMITER		0x3a
#define MAX98505_VERSION		0xff

/* The highest gain (20 dB) phones use it with. */
#define MAX98505_SPK_GAIN_MAX		0x14

struct max98505 {
	struct regmap *regmap;
};

static const struct reg_sequence max98505_init[] = {
	{ MAX98505_GLOBAL_ENABLE, 0x00 },
	{ MAX98505_DAI_CLK_MODE1, MAX98505_DAI_CLK_SOURCE_BCLK },
	{ MAX98505_TDM_SLOT_SELECT, 0xc8 },
	/* It sends nothing: its data line stays released. */
	{ MAX98505_DOUT_HIZ_CFG1, 0xff },
	{ MAX98505_DOUT_HIZ_CFG2, 0xff },
	{ MAX98505_DOUT_HIZ_CFG3, 0xff },
	{ MAX98505_DOUT_HIZ_CFG4, 0xf0 },
	{ MAX98505_FILTERS, 0xd9 },
	{ MAX98505_ALC_CONFIGURATION, 0x12 },
	/* Nothing watches the speaker: the lowest boost voltage, 6.5 V. */
	{ MAX98505_CONFIGURATION, 0x80 },
	{ MAX98505_BOOST_LIMITER, 0xf8 },
	/* Mono: half the sum of both channels, at 10 dB. */
	{ MAX98505_GAIN, FIELD_PREP_CONST(MAX98505_DAC_IN_SEL,
					  MAX98505_DAC_IN_SEL_DIV2_SUM) | 0x0a },
	{ MAX98505_BLOCK_ENABLE, 0x00 },
};

static const DECLARE_TLV_DB_SCALE(max98505_spk_tlv, 0, 100, 0);

static const struct snd_kcontrol_new max98505_controls[] = {
	SOC_SINGLE_TLV("Volume", MAX98505_GAIN, MAX98505_SPK_GAIN_SHIFT,
		       MAX98505_SPK_GAIN_MAX, 0, max98505_spk_tlv),
};

static const struct snd_soc_dapm_widget max98505_widgets[] = {
	SND_SOC_DAPM_AIF_IN("AIF1RX", "Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_SUPPLY("Global Enable", MAX98505_GLOBAL_ENABLE,
			    MAX98505_EN_SHIFT, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY("Boost", MAX98505_BLOCK_ENABLE,
			    MAX98505_BST_EN_SHIFT, 0, NULL, 0),
	SND_SOC_DAPM_OUT_DRV("Amplifier", MAX98505_BLOCK_ENABLE,
			     MAX98505_SPK_EN_SHIFT, 0, NULL, 0),
	SND_SOC_DAPM_OUTPUT("SPKOUT"),
};

static const struct snd_soc_dapm_route max98505_routes[] = {
	{ "Amplifier", NULL, "AIF1RX" },
	{ "Amplifier", NULL, "Boost" },
	{ "Amplifier", NULL, "Global Enable" },
	{ "SPKOUT", NULL, "Amplifier" },
};

static int max98505_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct max98505 *max98505 = snd_soc_dai_get_drvdata(dai);
	unsigned int val = MAX98505_DAI_DLY;

	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBC_CFC ||
	    (fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S)
		return -EINVAL;

	switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_NF:
		break;
	case SND_SOC_DAIFMT_NB_IF:
		val |= MAX98505_DAI_WCI;
		break;
	case SND_SOC_DAIFMT_IB_NF:
		val |= MAX98505_DAI_BCI;
		break;
	case SND_SOC_DAIFMT_IB_IF:
		val |= MAX98505_DAI_BCI | MAX98505_DAI_WCI;
		break;
	default:
		return -EINVAL;
	}

	return regmap_update_bits(max98505->regmap, MAX98505_FORMAT,
				  MAX98505_DAI_DLY | MAX98505_DAI_BCI |
				  MAX98505_DAI_WCI, val);
}

static int max98505_hw_params(struct snd_pcm_substream *substream,
			      struct snd_pcm_hw_params *params,
			      struct snd_soc_dai *dai)
{
	static const unsigned int rates[] = {
		8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000,
	};
	struct max98505 *max98505 = snd_soc_dai_get_drvdata(dai);
	bool wide = params_physical_width(params) == 32;
	unsigned int sr;
	int ret;

	for (sr = 0; sr < ARRAY_SIZE(rates); sr++)
		if (rates[sr] == params_rate(params))
			break;
	if (sr == ARRAY_SIZE(rates))
		return -EINVAL;

	ret = regmap_update_bits(max98505->regmap, MAX98505_FORMAT,
				 MAX98505_DAI_CHANSZ,
				 FIELD_PREP(MAX98505_DAI_CHANSZ, wide ?
					    MAX98505_DAI_CHANSZ_32 :
					    MAX98505_DAI_CHANSZ_16));
	if (ret)
		return ret;

	return regmap_update_bits(max98505->regmap, MAX98505_DAI_CLK_MODE2,
				  MAX98505_DAI_SR | MAX98505_DAI_PROVIDER |
				  MAX98505_DAI_BSEL,
				  FIELD_PREP(MAX98505_DAI_SR, sr) |
				  FIELD_PREP(MAX98505_DAI_BSEL, wide ?
					     MAX98505_DAI_BSEL_64 :
					     MAX98505_DAI_BSEL_32));
}

static const struct snd_soc_dai_ops max98505_dai_ops = {
	.set_fmt	= max98505_set_fmt,
	.hw_params	= max98505_hw_params,
};

static struct snd_soc_dai_driver max98505_dai = {
	.name = "max98505-aif1",
	.playback = {
		.stream_name	= "Playback",
		.channels_min	= 1,
		.channels_max	= 2,
		.rates		= SNDRV_PCM_RATE_8000_48000,
		.formats	= SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
				  SNDRV_PCM_FMTBIT_S32_LE,
	},
	.ops = &max98505_dai_ops,
};

static const struct snd_soc_component_driver max98505_component = {
	.controls		= max98505_controls,
	.num_controls		= ARRAY_SIZE(max98505_controls),
	.dapm_widgets		= max98505_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(max98505_widgets),
	.dapm_routes		= max98505_routes,
	.num_dapm_routes	= ARRAY_SIZE(max98505_routes),
	.endianness		= 1,
};

static const struct regmap_config max98505_regmap = {
	.reg_bits	= 8,
	.val_bits	= 8,
	.max_register	= MAX98505_VERSION,
};

static int max98505_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct max98505 *max98505;
	unsigned int version;
	int ret;

	max98505 = devm_kzalloc_obj(dev, *max98505);
	if (!max98505)
		return -ENOMEM;
	i2c_set_clientdata(client, max98505);

	max98505->regmap = devm_regmap_init_i2c(client, &max98505_regmap);
	if (IS_ERR(max98505->regmap))
		return PTR_ERR(max98505->regmap);

	ret = regmap_read(max98505->regmap, MAX98505_VERSION, &version);
	if (ret)
		return dev_err_probe(dev, ret, "no answer\n");

	switch (version) {
	case 0x51:
	case 0x80:
	case 0x8a:
	case 0x8b:
		break;
	default:
		return dev_err_probe(dev, -ENODEV, "unknown version %#x\n", version);
	}

	ret = regmap_multi_reg_write(max98505->regmap, max98505_init,
				     ARRAY_SIZE(max98505_init));
	if (ret)
		return dev_err_probe(dev, ret, "can't set it up\n");

	return devm_snd_soc_register_component(dev, &max98505_component,
					       &max98505_dai, 1);
}

static const struct of_device_id max98505_of_match[] = {
	{ .compatible = "maxim,max98505" },
	{ }
};
MODULE_DEVICE_TABLE(of, max98505_of_match);

static struct i2c_driver max98505_driver = {
	.driver = {
		.name = "max98505",
		.of_match_table = max98505_of_match,
	},
	.probe = max98505_probe,
};
module_i2c_driver(max98505_driver);

MODULE_DESCRIPTION("MAX98505 speaker amplifier driver");
MODULE_LICENSE("GPL");
