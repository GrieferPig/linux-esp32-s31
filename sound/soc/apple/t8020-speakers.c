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

#include <linux/bitops.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

#define SPEAKERS_RATE	48000

#define SPEAKERS_MAX_PERIODS	16
#define SPEAKERS_MAX_BES	2
#define SPEAKERS_FMT	(SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_NB_NF)

/* An optional microphone link (the "mic" node): its own TDM layout */
struct t8020_mic {
	u32 bclk_ratio, slots, slot_width;
	unsigned int rx_mask;
	char route_sink[32], route_source[32];
	struct snd_soc_dai_link_component fe_cpu, be_cpu, platform, codec;
};

struct t8020_speakers {
	struct snd_soc_card card;
	struct snd_soc_dai_link links[5];
	struct snd_soc_dapm_route routes[3];
	char route_sink[SPEAKERS_MAX_BES][32], route_source[32];
	struct t8020_mic mic;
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

/*
 * The Taptic Engine's channel: on the A12 iPhones (XR, XS and XS Max,
 * t8020-iphone-audio.dtsi) the SoC sends it in a third TX slot after the
 * speakers' two, and the codec passes it on to the actuator's amplifier.
 * The device tree's cpu TX mask says so: three adjacent 16-bit slots with a
 * free slot below them.
 */
static bool t8020_speakers_has_haptics(const struct t8020_speakers *sp)
{
	unsigned int mask = sp->cpu_tx_mask;
	unsigned int first;

	if (hweight32(mask) != 3 || sp->slot_width != 16)
		return false;
	first = __ffs(mask);
	return first > 0 && mask == GENMASK(first + 2, first);
}

/*
 * A leading pad in the free slot below the three makes the haptic stream
 * four S16 samples per frame, keeping the MCA channels aligned. Keep the
 * original slots for applications opening fewer channels.
 */
static int haptic_set_tx_slots(struct snd_pcm_substream *substream, bool padded)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct t8020_speakers *sp = snd_soc_card_get_drvdata(rtd->card);
	unsigned int pad = BIT(__ffs(sp->cpu_tx_mask) - 1);
	unsigned int mask = sp->cpu_tx_mask | (padded ? pad : 0);

	return snd_soc_dai_set_tdm_slot(snd_soc_rtd_to_cpu(rtd, 0), mask,
					sp->cpu_rx_mask ?: BIT(sp->slots) - 1,
					sp->slots, sp->slot_width);
}

static int haptic_speakers_startup(struct snd_pcm_substream *substream)
{
	int ret = t8020_speakers_fe_startup(substream);

	if (ret < 0)
		return ret;
	/* MCA derives the channel-count constraint from this mask at open. */
	return haptic_set_tx_slots(substream, true);
}

static int haptic_speakers_hw_params(struct snd_pcm_substream *substream,
				     struct snd_pcm_hw_params *params)
{
	return haptic_set_tx_slots(substream, params_channels(params) == 4);
}

static const struct snd_soc_ops haptic_speakers_ops = {
	.startup = haptic_speakers_startup,
	.hw_params = haptic_speakers_hw_params,
};

static const struct snd_soc_ops t8020_speakers_fe_ops = {
	.startup = t8020_speakers_fe_startup,
};

static int t8020_mic_fe_init(struct snd_soc_pcm_runtime *rtd)
{
	struct t8020_speakers *sp = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);
	int ret;

	ret = snd_soc_dai_set_tdm_slot(cpu, 0, sp->mic.rx_mask, sp->mic.slots,
				       sp->mic.slot_width);
	if (ret)
		return ret;
	return snd_soc_dai_set_bclk_ratio(cpu, sp->mic.bclk_ratio);
}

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

/*
 * mic { apple,bclk-ratio, apple,tdm-slots, apple,tdm-slot-width;
 *       cpu { sound-dai = <FRONT>, <BACK>; dai-tdm-slot-rx-mask; };
 *       codec { sound-dai = <&codec>; }; }
 * A capture link pair, the codec providing the clocks (the iPhone XR's
 * CS42L75 on switch port 4, as iOS records).
 */
static int t8020_mic_links(struct device *dev, struct t8020_speakers *sp)
{
	struct device_node *np = of_get_child_by_name(dev->of_node, "mic");
	struct device_node *cpu_np = NULL, *codec_np = NULL;
	struct t8020_mic *mic = &sp->mic;
	struct snd_soc_dai_link *fe = &sp->links[sp->card.num_links];
	struct snd_soc_dai_link *be = &sp->links[sp->card.num_links + 1];
	unsigned int fe_no, be_no, tx;
	int ret = 0;

	if (!np)
		return 0;
	cpu_np = of_get_child_by_name(np, "cpu");
	codec_np = of_get_child_by_name(np, "codec");
	if (of_property_read_u32(np, "apple,bclk-ratio", &mic->bclk_ratio) ||
	    of_property_read_u32(np, "apple,tdm-slots", &mic->slots) ||
	    of_property_read_u32(np, "apple,tdm-slot-width", &mic->slot_width) ||
	    !mic->slots || mic->slots > 32 || !cpu_np || !codec_np) {
		ret = dev_err_probe(dev, -EINVAL, "bad mic node\n");
		goto out;
	}
	ret = t8020_speakers_dlc(dev, cpu_np, 0, &mic->fe_cpu, NULL) ?:
	      t8020_speakers_dlc(dev, cpu_np, 1, &mic->be_cpu, NULL) ?:
	      t8020_speakers_dlc(dev, codec_np, 0, &mic->codec, NULL) ?:
	      snd_soc_of_parse_tdm_slot(cpu_np, &tx, &mic->rx_mask, NULL, NULL);
	if (ret)
		goto out;
	if (!mic->rx_mask)
		mic->rx_mask = BIT(mic->slots) - 1;
	if (!mic->be_cpu.dai_name || sscanf(mic->be_cpu.dai_name, "mca-i2s-%u", &be_no) != 1 ||
	    !mic->fe_cpu.dai_name || sscanf(mic->fe_cpu.dai_name, "mca-pcm-%u", &fe_no) != 1) {
		ret = dev_err_probe(dev, -EINVAL, "mic DAIs are not an MCA front and back end\n");
		goto out;
	}
	mic->platform.of_node = mic->fe_cpu.of_node;

	fe->name = "Microphone";
	fe->stream_name = "Microphone";
	fe->cpus = &mic->fe_cpu;
	fe->num_cpus = 1;
	fe->codecs = &snd_soc_dummy_dlc;
	fe->num_codecs = 1;
	fe->platforms = &mic->platform;
	fe->num_platforms = 1;
	fe->dynamic = 1;
	fe->capture_only = 1;
	fe->dai_fmt = SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_IB_NF | SND_SOC_DAIFMT_CBP_CFP;
	fe->init = t8020_mic_fe_init;
	fe->ops = &t8020_speakers_fe_ops;
	fe->trigger[1] = SND_SOC_DPCM_TRIGGER_POST;
	/* offer only the sample formats the codec sends (24 bits in 32) */
	fe->dpcm_merged_format = 1;

	be->name = "Microphone Codec";
	be->cpus = &mic->be_cpu;
	be->num_cpus = 1;
	be->codecs = &mic->codec;
	be->num_codecs = 1;
	be->no_pcm = 1;
	be->capture_only = 1;
	be->be_hw_params_fixup = t8020_speakers_fixup;

	/* The back end's stream feeds the front end's: "I2Sn RX" -> "PCMn RX" */
	snprintf(mic->route_sink, sizeof(mic->route_sink), "PCM%u RX", fe_no);
	snprintf(mic->route_source, sizeof(mic->route_source), "I2S%u RX", be_no);
	sp->routes[sp->card.num_dapm_routes].sink = mic->route_sink;
	sp->routes[sp->card.num_dapm_routes].source = mic->route_source;
	sp->card.num_dapm_routes++;
	sp->card.num_links += 2;
out:
	of_node_put(cpu_np);
	of_node_put(codec_np);
	of_node_put(np);
	return ret;
}

static int t8020_speakers_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct snd_soc_dai_link_component *fe_cpu, *be_cpus, *platform, *codecs;
	struct device_node *cpu_np, *codec_np;
	struct snd_soc_dai_link *fe, *be;
	struct t8020_speakers *sp;
	int ncpus, nbe, ncodecs, i, ret;
	unsigned int fe_no, be_no;

	sp = devm_kzalloc(dev, sizeof(*sp), GFP_KERNEL);
	fe_cpu = devm_kzalloc(dev, sizeof(*fe_cpu), GFP_KERNEL);
	platform = devm_kzalloc(dev, sizeof(*platform), GFP_KERNEL);
	if (!sp || !fe_cpu || !platform)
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

	ncpus = of_count_phandle_with_args(cpu_np, "sound-dai", "#sound-dai-cells");
	if (ncpus < 2 || ncpus > 1 + SPEAKERS_MAX_BES) {
		ret = dev_err_probe(dev, -EINVAL,
				    "cpu needs one front end and 1-%u back end DAIs\n",
				    SPEAKERS_MAX_BES);
		goto out;
	}
	nbe = ncpus - 1;
	be_cpus = devm_kcalloc(dev, nbe, sizeof(*be_cpus), GFP_KERNEL);
	if (!be_cpus) {
		ret = -ENOMEM;
		goto out;
	}

	ret = t8020_speakers_dlc(dev, cpu_np, 0, fe_cpu, NULL);
	for (i = 0; !ret && i < nbe; i++)
		ret = t8020_speakers_dlc(dev, cpu_np, 1 + i, &be_cpus[i], NULL);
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
	/*
	 * Otherwise the MCA drives the clocks to the amplifiers (the iPad 8's
	 * MAX98357A bank) and, as iOS runs that port, sends with the SERDES
	 * bit clock polarity bit clear: the inverted-clock format here. With
	 * the bit set the amplifiers sound harsh and noisy.
	 */
	if (of_property_read_bool(dev->of_node, "apple,codec-clock-provider"))
		fe->dai_fmt = SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_IB_NF |
			      SND_SOC_DAIFMT_CBP_CFP;
	else
		fe->dai_fmt = SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_IB_NF |
			      SND_SOC_DAIFMT_CBC_CFC;
	fe->init = t8020_speakers_fe_init;
	fe->ops = &t8020_speakers_fe_ops;
	if (t8020_speakers_has_haptics(sp)) {
		fe->ops = &haptic_speakers_ops;
		sp->card.components = "cfg-haptic-pcm:4";
	}
	fe->trigger[0] = SND_SOC_DPCM_TRIGGER_POST;
	/* offer only the sample formats the amplifiers take (16 and 24 bits) */
	fe->dpcm_merged_format = 1;

	if (!fe_cpu->dai_name || sscanf(fe_cpu->dai_name, "mca-pcm-%u", &fe_no) != 1) {
		ret = dev_err_probe(dev, -EINVAL, "cpu DAI 0 is not an MCA front end\n");
		goto out;
	}
	snprintf(sp->route_source, sizeof(sp->route_source), "PCM%u TX", fe_no);

	for (i = 0; i < nbe; i++) {
		if (!be_cpus[i].dai_name ||
		    sscanf(be_cpus[i].dai_name, "mca-i2s-%u", &be_no) != 1) {
			ret = dev_err_probe(dev, -EINVAL,
					    "cpu DAI %d is not an MCA back end\n", 1 + i);
			goto out;
		}

		be = &sp->links[1 + i];
		be->name = i == 0 ? "Speaker Amplifiers" : "Speaker Amplifiers 2";
		be->cpus = &be_cpus[i];
		be->num_cpus = 1;
		if (i == 0) {
			be->codecs = codecs;
			be->num_codecs = ncodecs;
			be->init = t8020_speakers_be_init;
		} else {
			be->codecs = &snd_soc_dummy_dlc;
			be->num_codecs = 1;
		}
		be->no_pcm = 1;
		be->playback_only = 1;
		be->dai_fmt = SPEAKERS_FMT | SND_SOC_DAIFMT_CBC_CFC;
		be->be_hw_params_fixup = t8020_speakers_fixup;

		/* The front end's stream feeds each back end: "PCMn TX" -> "I2Sn TX" */
		snprintf(sp->route_sink[i], sizeof(sp->route_sink[i]), "I2S%u TX", be_no);
		sp->routes[i].sink = sp->route_sink[i];
		sp->routes[i].source = sp->route_source;
	}

	sp->card.dapm_routes = sp->routes;
	sp->card.num_dapm_routes = nbe;
	sp->card.num_links = 1 + nbe;

	ret = t8020_mic_links(dev, sp);
	if (ret)
		goto out;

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
