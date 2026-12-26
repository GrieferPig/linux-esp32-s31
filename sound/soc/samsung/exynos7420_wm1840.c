// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sound card of Exynos 7420 phones (Galaxy S6): the audio block's I2S to a
 * WM1840 (CS47L85) codec, and from the codec's fourth interface to a MAX98505
 * speaker amplifier.
 */

#include <linux/mfd/madera/core.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "../codecs/madera.h"

/* The codec's MCLK1 is XCLKOUT, set to the 24 MHz oscillator. */
#define MCLK_RATE	24000000U
#define SYSCLK_RATE	98304000U

static int wm1840_card_start_sysclk(struct snd_soc_component *codec)
{
	int ret;

	ret = snd_soc_component_set_pll(codec, MADERA_FLL1_REFCLK,
					MADERA_FLL_SRC_MCLK1, MCLK_RATE,
					SYSCLK_RATE);
	if (ret) {
		dev_err(codec->dev, "can't start FLL1: %d\n", ret);
		return ret;
	}

	ret = snd_soc_component_set_sysclk(codec, MADERA_CLK_SYSCLK_1,
					   MADERA_CLK_SRC_FLL1, SYSCLK_RATE,
					   SND_SOC_CLOCK_IN);
	if (ret)
		dev_err(codec->dev, "can't set SYSCLK: %d\n", ret);

	return ret;
}

static int wm1840_card_set_bias_level(struct snd_soc_card *card,
				      struct snd_soc_dapm_context *dapm,
				      enum snd_soc_bias_level level)
{
	struct snd_soc_pcm_runtime *rtd;
	struct snd_soc_dai *codec_dai;

	rtd = snd_soc_get_pcm_runtime(card, &card->dai_link[0]);
	codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	if (snd_soc_dapm_to_dev(dapm) != codec_dai->dev)
		return 0;

	switch (level) {
	case SND_SOC_BIAS_STANDBY:
		if (snd_soc_dapm_get_bias_level(dapm) == SND_SOC_BIAS_OFF)
			return wm1840_card_start_sysclk(codec_dai->component);
		break;
	case SND_SOC_BIAS_OFF:
		return snd_soc_component_set_pll(codec_dai->component,
						 MADERA_FLL1_REFCLK,
						 MADERA_FLL_SRC_NONE, 0, 0);
	default:
		break;
	}

	return 0;
}

static const struct snd_soc_pcm_stream speaker_params = {
	.formats	= SNDRV_PCM_FMTBIT_S16_LE,
	.rate_min	= 48000,
	.rate_max	= 48000,
	.channels_min	= 2,
	.channels_max	= 2,
};

SND_SOC_DAILINK_DEFS(primary,
	DAILINK_COMP_ARRAY(COMP_CPU("samsung-i2s")),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "cs47l85-aif1")),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(speaker,
	DAILINK_COMP_ARRAY(COMP_CPU("cs47l85-aif4")),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "max98505-aif1")));

static struct snd_soc_dai_link wm1840_card_links[] = {
	{
		.name		= "Primary",
		.stream_name	= "Primary",
		.dai_fmt	= SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
				  SND_SOC_DAIFMT_CBP_CFP,
		SND_SOC_DAILINK_REG(primary),
	}, {
		.name		= "Speaker",
		.stream_name	= "Speaker Link",
		.dai_fmt	= SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
				  SND_SOC_DAIFMT_CBC_CFC,
		.c2c_params	= &speaker_params,
		.num_c2c_params	= 1,
		SND_SOC_DAILINK_REG(speaker),
	},
};

static const struct snd_soc_dapm_widget wm1840_card_widgets[] = {
	SND_SOC_DAPM_SPK("Speaker", NULL),
	SND_SOC_DAPM_SPK("Earpiece", NULL),
	SND_SOC_DAPM_HP("Headphone", NULL),
	SND_SOC_DAPM_MIC("Main Mic", NULL),
	SND_SOC_DAPM_MIC("Sub Mic", NULL),
	SND_SOC_DAPM_MIC("Third Mic", NULL),
	SND_SOC_DAPM_MIC("Headset Mic", NULL),
};

static const struct snd_kcontrol_new wm1840_card_controls[] = {
	SOC_DAPM_PIN_SWITCH("Speaker"),
	SOC_DAPM_PIN_SWITCH("Earpiece"),
	SOC_DAPM_PIN_SWITCH("Headphone"),
	SOC_DAPM_PIN_SWITCH("Main Mic"),
	SOC_DAPM_PIN_SWITCH("Sub Mic"),
	SOC_DAPM_PIN_SWITCH("Third Mic"),
	SOC_DAPM_PIN_SWITCH("Headset Mic"),
};

static struct snd_soc_card wm1840_card = {
	.owner			= THIS_MODULE,
	.driver_name		= "exynos-wm1840",
	.dai_link		= wm1840_card_links,
	.num_links		= ARRAY_SIZE(wm1840_card_links),
	.dapm_widgets		= wm1840_card_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(wm1840_card_widgets),
	.controls		= wm1840_card_controls,
	.num_controls		= ARRAY_SIZE(wm1840_card_controls),
	.set_bias_level		= wm1840_card_set_bias_level,
	.fully_routed		= true,
};

static void wm1840_card_put_node(void *node)
{
	of_node_put(node);
}

static struct device_node *wm1840_card_node(struct device *dev, const char *name)
{
	struct device_node *node = of_parse_phandle(dev->of_node, name, 0);
	int ret;

	if (!node)
		return ERR_PTR(dev_err_probe(dev, -EINVAL, "no %s\n", name));

	ret = devm_add_action_or_reset(dev, wm1840_card_put_node, node);

	return ret ? ERR_PTR(ret) : node;
}

static int wm1840_card_probe(struct platform_device *pdev)
{
	struct snd_soc_dai_link *links = wm1840_card_links;
	struct device_node *i2s, *codec, *amplifier;
	struct snd_soc_card *card = &wm1840_card;
	struct device *dev = &pdev->dev;
	int ret;

	card->dev = dev;

	ret = snd_soc_of_parse_card_name(card, "model");
	if (ret)
		return ret;

	ret = snd_soc_of_parse_audio_routing(card, "audio-routing");
	if (ret)
		return ret;

	i2s = wm1840_card_node(dev, "i2s-controller");
	if (IS_ERR(i2s))
		return PTR_ERR(i2s);
	codec = wm1840_card_node(dev, "audio-codec");
	if (IS_ERR(codec))
		return PTR_ERR(codec);
	amplifier = wm1840_card_node(dev, "audio-amplifier");
	if (IS_ERR(amplifier))
		return PTR_ERR(amplifier);

	links[0].cpus->of_node = i2s;
	links[0].platforms->of_node = i2s;
	links[0].codecs->of_node = codec;
	links[1].cpus->of_node = codec;
	links[1].codecs->of_node = amplifier;

	ret = devm_snd_soc_register_card(dev, card);
	if (ret)
		return dev_err_probe(dev, ret, "can't register the card\n");

	return 0;
}

static const struct of_device_id wm1840_card_of_match[] = {
	{ .compatible = "samsung,exynos7420-wm1840" },
	{ }
};
MODULE_DEVICE_TABLE(of, wm1840_card_of_match);

static struct platform_driver wm1840_card_driver = {
	.driver = {
		.name = "exynos7420-wm1840",
		.pm = &snd_soc_pm_ops,
		.of_match_table = wm1840_card_of_match,
	},
	.probe = wm1840_card_probe,
};
module_platform_driver(wm1840_card_driver);

MODULE_DESCRIPTION("Exynos 7420 sound card with a WM1840 codec");
MODULE_LICENSE("GPL");
