// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple A12 speaker card
 *
 * The A12's MCA (apple-mca, the M1's cluster design) splits each cluster into
 * a front end, which moves samples through DMA, and a back end, the serial
 * port the amplifiers listen on. This card links one cluster's front end to
 * its back end with DPCM, as Asahi's macaudio does on the Macs, and runs the
 * port as iOS does: the MCA drives the clocks, DSP_A frames of
 * apple,bclk-ratio bit clocks at 48 kHz with the samples in TDM slots, and
 * the bit clock is the amplifiers' MCLK (on the iPhone XR 12 MHz, 250 bit
 * clocks a frame).
 *
 *	sound {
 *		compatible = "apple,t8020-speakers";
 *		model = "...";
 *		apple,bclk-ratio = <250>;
 *		apple,tdm-slots = <4>;
 *		apple,tdm-slot-width = <16>;
 *		cpu { sound-dai = <&mca FRONT>, <&mca BACK>; };
 *		codec {
 *			sound-dai = <&amp>;
 *			dai-tdm-slot-rx-mask = <0 1 0 0>;	(the amplifier's slot)
 *		};
 *	};
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

#define SPEAKERS_RATE	48000

#define SPEAKERS_MAX_PERIODS	16
#define SPEAKERS_FMT	(SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_NB_NF)

struct t8020_speakers {
	struct snd_soc_card card;
	struct snd_soc_dai_link links[2];
	struct snd_soc_dapm_route routes[1];
	char route_sink[32], route_source[32];
	u32 bclk_ratio, slots, slot_width;
	/* The amplifiers' own slots (dai-tdm-slot-*-mask in the codec node) */
	unsigned int codec_tx_mask, codec_rx_mask;
	/* The SoC's slots (dai-tdm-slot-*-mask in the cpu node), all if unset */
	unsigned int cpu_tx_mask, cpu_rx_mask;
};

static int t8020_speakers_fixup(struct snd_soc_pcm_runtime *rtd,
				struct snd_pcm_hw_params *params)
{
	hw_param_interval(params, SNDRV_PCM_HW_PARAM_RATE)->min = SPEAKERS_RATE;
	hw_param_interval(params, SNDRV_PCM_HW_PARAM_RATE)->max = SPEAKERS_RATE;
	return 0;
}

static int t8020_speakers_fe_init(struct snd_soc_pcm_runtime *rtd)
{
	struct t8020_speakers *sp = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);
	unsigned int mask = BIT(sp->slots) - 1;
	int ret;

	ret = snd_soc_dai_set_tdm_slot(cpu, sp->cpu_tx_mask ?: mask, sp->cpu_rx_mask ?: mask,
				       sp->slots, sp->slot_width);
	if (ret)
		return ret;
	return snd_soc_dai_set_bclk_ratio(cpu, sp->bclk_ratio);
}

static int t8020_speakers_be_init(struct snd_soc_pcm_runtime *rtd)
{
	struct t8020_speakers *sp = snd_soc_card_get_drvdata(rtd->card);
	unsigned int mask = BIT(sp->slots) - 1;
	struct snd_soc_dai *codec;
	int i, ret;

	for_each_rtd_codec_dais(rtd, i, codec) {
		ret = snd_soc_dai_set_tdm_slot(codec, sp->codec_tx_mask,
					       sp->codec_rx_mask ?: mask, sp->slots,
					       sp->slot_width);
		if (ret && ret != -ENOTSUPP)
			return ret;
	}
	return 0;
}

static int t8020_speakers_fe_startup(struct snd_pcm_substream *substream)
{
	int ret;

	ret = snd_pcm_hw_constraint_single(substream->runtime, SNDRV_PCM_HW_PARAM_RATE,
					   SPEAKERS_RATE);
	if (ret < 0)
		return ret;
	/*
	 * SmartIO keeps one descriptor per period in a table of 64 that all its
	 * channels (SPI, UART, audio) share.
	 */
	return snd_pcm_hw_constraint_minmax(substream->runtime, SNDRV_PCM_HW_PARAM_PERIODS,
					    2, SPEAKERS_MAX_PERIODS);
}

static const struct snd_soc_ops t8020_speakers_fe_ops = {
	.startup = t8020_speakers_fe_startup,
};

static int t8020_speakers_dlc(struct device *dev, struct device_node *np, int index,
			      struct snd_soc_dai_link_component *dlc, u32 *arg)
{
	struct of_phandle_args args;
	int ret;

	ret = of_parse_phandle_with_args(np, "sound-dai", "#sound-dai-cells", index, &args);
	if (ret)
		return ret;
	if (arg)
		*arg = args.args_count ? args.args[0] : 0;
	dlc->of_node = args.np;
	ret = snd_soc_get_dlc(&args, dlc);
	if (ret)
		of_node_put(args.np);
	return ret;
}

static int t8020_speakers_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct snd_soc_dai_link_component *fe_cpu, *be_cpu, *platform, *codecs;
	struct device_node *cpu_np, *codec_np;
	struct snd_soc_dai_link *fe, *be;
	struct t8020_speakers *sp;
	int ncodecs, i, ret;
	u32 cluster = 0;
	unsigned int fe_no, be_no;

	sp = devm_kzalloc(dev, sizeof(*sp), GFP_KERNEL);
	fe_cpu = devm_kzalloc(dev, sizeof(*fe_cpu), GFP_KERNEL);
	be_cpu = devm_kzalloc(dev, sizeof(*be_cpu), GFP_KERNEL);
	platform = devm_kzalloc(dev, sizeof(*platform), GFP_KERNEL);
	if (!sp || !fe_cpu || !be_cpu || !platform)
		return -ENOMEM;

	if (of_property_read_u32(dev->of_node, "apple,bclk-ratio", &sp->bclk_ratio) ||
	    of_property_read_u32(dev->of_node, "apple,tdm-slots", &sp->slots) ||
	    of_property_read_u32(dev->of_node, "apple,tdm-slot-width", &sp->slot_width) ||
	    !sp->slots || sp->slots > 32)
		return dev_err_probe(dev, -EINVAL, "missing or bad TDM layout\n");

	cpu_np = of_get_child_by_name(dev->of_node, "cpu");
	codec_np = of_get_child_by_name(dev->of_node, "codec");
	if (!cpu_np || !codec_np) {
		ret = dev_err_probe(dev, -EINVAL, "needs cpu and codec nodes\n");
		goto out;
	}

	ret = t8020_speakers_dlc(dev, cpu_np, 0, fe_cpu, NULL);
	if (!ret)
		ret = t8020_speakers_dlc(dev, cpu_np, 1, be_cpu, &cluster);
	if (ret) {
		dev_err_probe(dev, ret, "cpu needs the front and back end DAIs\n");
		goto out;
	}
	platform->of_node = fe_cpu->of_node;

	ret = snd_soc_of_parse_tdm_slot(codec_np, &sp->codec_tx_mask, &sp->codec_rx_mask,
					NULL, NULL);
	if (!ret)
		ret = snd_soc_of_parse_tdm_slot(cpu_np, &sp->cpu_tx_mask, &sp->cpu_rx_mask,
						NULL, NULL);
	if (ret)
		goto out;

	ncodecs = of_count_phandle_with_args(codec_np, "sound-dai", "#sound-dai-cells");
	if (ncodecs <= 0) {
		ret = dev_err_probe(dev, -EINVAL, "no codecs\n");
		goto out;
	}
	codecs = devm_kcalloc(dev, ncodecs, sizeof(*codecs), GFP_KERNEL);
	if (!codecs) {
		ret = -ENOMEM;
		goto out;
	}
	for (i = 0; i < ncodecs; i++) {
		ret = t8020_speakers_dlc(dev, codec_np, i, &codecs[i], NULL);
		if (ret) {
			dev_err_probe(dev, ret, "codec %d\n", i);
			goto out;
		}
	}

	fe = &sp->links[0];
	fe->name = "Speakers";
	fe->stream_name = "Speakers";
	fe->cpus = fe_cpu;
	fe->num_cpus = 1;
	fe->codecs = &snd_soc_dummy_dlc;
	fe->num_codecs = 1;
	fe->platforms = platform;
	fe->num_platforms = 1;
	fe->dynamic = 1;
	fe->playback_only = 1;
	/*
	 * apple,codec-clock-provider: the codec in front of the amplifiers
	 * drives the port's bit clock and frame (the iPhone XR's CS42L75, as
	 * iOS runs it); the SoC sends on the bit clock's other edge then.
	 */
	if (of_property_read_bool(dev->of_node, "apple,codec-clock-provider"))
		fe->dai_fmt = SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_IB_NF |
			      SND_SOC_DAIFMT_CBP_CFP;
	else
		fe->dai_fmt = SPEAKERS_FMT | SND_SOC_DAIFMT_CBC_CFC;
	fe->init = t8020_speakers_fe_init;
	fe->ops = &t8020_speakers_fe_ops;
	fe->trigger[0] = SND_SOC_DPCM_TRIGGER_POST;

	be = &sp->links[1];
	be->name = "Speaker Amplifiers";
	be->cpus = be_cpu;
	be->num_cpus = 1;
	be->codecs = codecs;
	be->num_codecs = ncodecs;
	be->no_pcm = 1;
	be->playback_only = 1;
	be->dai_fmt = SPEAKERS_FMT | SND_SOC_DAIFMT_CBC_CFC;
	be->be_hw_params_fixup = t8020_speakers_fixup;
	be->init = t8020_speakers_be_init;

	/* The front end's stream feeds the back end's: "PCMn TX" -> "I2Sn TX" */
	if (!be_cpu->dai_name || sscanf(be_cpu->dai_name, "mca-i2s-%u", &be_no) != 1 ||
	    !fe_cpu->dai_name || sscanf(fe_cpu->dai_name, "mca-pcm-%u", &fe_no) != 1) {
		ret = dev_err_probe(dev, -EINVAL, "cpu DAIs are not an MCA front and back end\n");
		goto out;
	}
	snprintf(sp->route_sink, sizeof(sp->route_sink), "I2S%u TX", be_no);
	snprintf(sp->route_source, sizeof(sp->route_source), "PCM%u TX", fe_no);
	sp->routes[0].sink = sp->route_sink;
	sp->routes[0].source = sp->route_source;
	sp->card.dapm_routes = sp->routes;
	sp->card.num_dapm_routes = ARRAY_SIZE(sp->routes);
	sp->card.num_links = ARRAY_SIZE(sp->links);

	sp->card.dev = dev;
	sp->card.owner = THIS_MODULE;
	sp->card.dai_link = sp->links;
	ret = snd_soc_of_parse_card_name(&sp->card, "model");
	if (ret)
		goto out;
	if (!sp->card.name)
		sp->card.name = "Speakers";
	sp->card.driver_name = "t8020-speakers";
	snd_soc_card_set_drvdata(&sp->card, sp);

	ret = devm_snd_soc_register_card(dev, &sp->card);
	if (ret)
		dev_err_probe(dev, ret, "registering the card\n");
out:
	of_node_put(cpu_np);
	of_node_put(codec_np);
	return ret;
}

static const struct of_device_id t8020_speakers_of_match[] = {
	{ .compatible = "apple,t8020-speakers" },
	{}
};
MODULE_DEVICE_TABLE(of, t8020_speakers_of_match);

static struct platform_driver t8020_speakers_driver = {
	.driver = {
		.name = "t8020-speakers",
		.of_match_table = t8020_speakers_of_match,
	},
	.probe = t8020_speakers_probe,
};
module_platform_driver(t8020_speakers_driver);

MODULE_DESCRIPTION("Apple A12 speaker card");
MODULE_LICENSE("Dual MIT/GPL");
