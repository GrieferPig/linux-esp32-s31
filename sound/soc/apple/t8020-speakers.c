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
 *
 * Amplifiers on more than one port (the 2020 iPad Pro's eight, four on each
 * of two ports) take a back end per port: the cpu node lists the front end
 * and then every back end, and codec@N nodes the amplifiers of back end N.
 * The frame format then comes from dai-format, bitclock-inversion and
 * frame-inversion, auxiliary devices (boost converters) from aux-devs and
 * the routes between their widgets from audio-routing.
 */

#include <linux/bitops.h>
#include <linux/dmaengine.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

#define SPEAKERS_RATE	48000

#define SPEAKERS_MAX_PERIODS	16
#define SPEAKERS_FMT	(SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_NB_NF)
#define SPEAKERS_MAX_BES	4

/*
 * Some boards' speakers need protection the card does not give: a limiter,
 * a thermal and excursion model, the amplifiers' voltage and current sense
 * feedback and a crossover between tweeter and woofer (the 2020 iPad Pro's;
 * iPadOS protects them in software). Their device trees say so, and their
 * card binds only when asked for.
 */
static bool unsafe_speakers;
module_param(unsafe_speakers, bool, 0444);
MODULE_PARM_DESC(unsafe_speakers,
		 "Bind speaker cards that need protection this driver does not give (can damage the speakers)");

/* An optional microphone link (the "mic" node): its own TDM layout */
struct t8020_mic {
	u32 bclk_ratio, slots, slot_width;
	unsigned int rx_mask;
	char route_sink[32], route_source[32];
	struct snd_soc_dai_link_component fe_cpu, be_cpu, platform, codec;
};

/*
 * An optional link to the modem's voice port (the "baseband" node): both
 * directions on one front end
 */
struct t8020_baseband {
	u32 slots, slot_width;
	char tx_sink[32], tx_source[32], rx_sink[32], rx_source[32];
	struct snd_soc_dai_link_component fe_cpu, be_cpu, platform;
};

struct t8020_headphone {
	u32 bclk_ratio, slots, slot_width;
	unsigned int fe_no;
	bool present;
	char route_sink[32], route_source[32];
	struct snd_soc_dai_link_component fe_cpu, be_cpu, codec, platform;
};

struct t8020_speakers {
	struct snd_soc_card card;
	/* Speaker front end and ports, then optional mic, baseband and headphone pairs */
	struct snd_soc_dai_link links[1 + SPEAKERS_MAX_BES + 2 + 2 + 2];
	struct snd_soc_dapm_route routes[SPEAKERS_MAX_BES + 1 + 2 + 1];
	char route_sink[SPEAKERS_MAX_BES][32], route_source[32];
	struct t8020_mic mic;
	struct t8020_baseband bb;
	struct t8020_headphone hp;
	u32 bclk_ratio, slots, slot_width;
	/* The amplifiers' own slots (dai-tdm-slot-*-mask in a codec node) */
	unsigned int codec_tx_mask[SPEAKERS_MAX_BES], codec_rx_mask[SPEAKERS_MAX_BES];
	unsigned int nbes;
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
	unsigned int n = rtd->dai_link - &sp->links[1];
	struct snd_soc_dai *codec;
	int i, ret;

	for_each_rtd_codec_dais(rtd, i, codec) {
		ret = snd_soc_dai_set_tdm_slot(codec, sp->codec_tx_mask[n],
					       sp->codec_rx_mask[n] ?: mask, sp->slots,
					       sp->slot_width);
		if (ret && ret != -ENOTSUPP)
			return ret;
		ret = snd_soc_dai_set_bclk_ratio(codec, sp->bclk_ratio);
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

/*
 * Channel maps for a front end with more than two channels (the 2020 iPad
 * Pro's woofer pair, then its tweeter pair), so the stream is not taken for
 * surround with rear speakers: the first two are front left and right, the
 * others have no standard position and are left unknown, so a channel mixer
 * does not upmix into them.
 */
static const struct snd_pcm_chmap_elem t8020_speakers_chmaps[] = {
	{ .channels = 1, .map = { SNDRV_CHMAP_MONO } },
	{ .channels = 2, .map = { SNDRV_CHMAP_FL, SNDRV_CHMAP_FR } },
	{ .channels = 3, .map = { SNDRV_CHMAP_FL, SNDRV_CHMAP_FR,
				  SNDRV_CHMAP_UNKNOWN } },
	{ .channels = 4, .map = { SNDRV_CHMAP_FL, SNDRV_CHMAP_FR,
				  SNDRV_CHMAP_UNKNOWN, SNDRV_CHMAP_UNKNOWN } },
	{ }
};

/* The front end's PCM exists only once every link is set up. */
static int t8020_speakers_late_probe(struct snd_soc_card *card)
{
	struct t8020_speakers *sp = snd_soc_card_get_drvdata(card);
	unsigned int chans = hweight32(sp->cpu_tx_mask);
	struct snd_soc_component *comp;
	struct snd_soc_pcm_runtime *rtd;
	int ret;

	for_each_card_components(card, comp) {
		int type = snd_soc_component_get_jack_type(comp);
		struct snd_soc_jack *jack;

		if (type <= 0)
			continue;
		jack = devm_kzalloc(card->dev, sizeof(*jack), GFP_KERNEL);
		if (!jack)
			return -ENOMEM;
		ret = snd_soc_card_jack_new(card, "Headphone Jack", type, jack);
		if (ret)
			return ret;
		ret = snd_soc_component_set_jack(comp, jack, NULL);
		if (ret)
			return ret;
	}

	if (chans < 3 || chans > 4 || t8020_speakers_has_haptics(sp))
		return 0;

	for_each_card_rtds(card, rtd) {
		if (rtd->dai_link != &sp->links[0] || !rtd->pcm)
			continue;
		return snd_pcm_add_chmap_ctls(rtd->pcm, SNDRV_PCM_STREAM_PLAYBACK,
					      t8020_speakers_chmaps, chans, 0, NULL);
	}
	return 0;
}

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

static void t8020_speakers_put_node(void *data)
{
	of_node_put(data);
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
	if (ret) {
		of_node_put(args.np);
		return ret;
	}

	return devm_add_action_or_reset(dev, t8020_speakers_put_node, args.np);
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
	struct snd_soc_dai_link *be = fe + 1;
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

/* The amplifiers of back end n, from its codec node */
static int t8020_speakers_be_codecs(struct device *dev, struct t8020_speakers *sp,
				    struct device_node *codec_np, unsigned int n)
{
	struct snd_soc_dai_link *be = &sp->links[1 + n];
	struct snd_soc_dai_link_component *codecs;
	int ncodecs, i, ret;

	if (be->num_codecs)
		return dev_err_probe(dev, -EINVAL, "%pOF: back end %u has codecs already\n",
				     codec_np, n);

	ret = snd_soc_of_parse_tdm_slot(codec_np, &sp->codec_tx_mask[n],
					&sp->codec_rx_mask[n], NULL, NULL);
	if (ret)
		return ret;

	ncodecs = of_count_phandle_with_args(codec_np, "sound-dai", "#sound-dai-cells");
	if (ncodecs <= 0)
		return dev_err_probe(dev, -EINVAL, "%pOF: no codecs\n", codec_np);
	codecs = devm_kcalloc(dev, ncodecs, sizeof(*codecs), GFP_KERNEL);
	if (!codecs)
		return -ENOMEM;
	for (i = 0; i < ncodecs; i++) {
		ret = t8020_speakers_dlc(dev, codec_np, i, &codecs[i], NULL);
		if (ret)
			return dev_err_probe(dev, ret, "%pOF: codec %d\n", codec_np, i);
	}
	be->codecs = codecs;
	be->num_codecs = ncodecs;
	return 0;
}

/* codec (back end 0) or codec@N (back end N) */
static int t8020_speakers_codecs(struct device *dev, struct t8020_speakers *sp)
{
	struct device_node *child;
	unsigned int n;
	int ret;

	for_each_child_of_node(dev->of_node, child) {
		if (!of_node_name_eq(child, "codec"))
			continue;
		n = 0;
		of_property_read_u32(child, "reg", &n);
		if (n >= sp->nbes) {
			of_node_put(child);
			return dev_err_probe(dev, -EINVAL, "%pOF: no back end %u\n", child, n);
		}
		ret = t8020_speakers_be_codecs(dev, sp, child, n);
		if (ret) {
			of_node_put(child);
			return ret;
		}
	}

	if (!sp->links[1].num_codecs)
		return dev_err_probe(dev, -EINVAL, "no codecs for back end 0\n");

	/*
	 * A further back end without amplifiers of its own still has to run
	 * for its switch port to be driven: it takes the dummy codec.
	 */
	for (n = 1; n < sp->nbes; n++) {
		if (sp->links[1 + n].num_codecs)
			continue;
		sp->links[1 + n].codecs = &snd_soc_dummy_dlc;
		sp->links[1 + n].num_codecs = 1;
	}
	return 0;
}

static const unsigned int t8020_baseband_rates[] = { 8000, 16000, 24000 };

static const struct snd_pcm_hw_constraint_list t8020_baseband_rate_list = {
	.count = ARRAY_SIZE(t8020_baseband_rates),
	.list = t8020_baseband_rates,
};

static int t8020_baseband_fe_startup(struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	int ret;

	/* The two I2S slots are available independently on the PCM. */
	ret = snd_pcm_hw_constraint_mask64(runtime, SNDRV_PCM_HW_PARAM_FORMAT,
					   SNDRV_PCM_FMTBIT_S16_LE);
	if (ret < 0)
		return ret;
	ret = snd_pcm_hw_constraint_list(runtime, 0, SNDRV_PCM_HW_PARAM_RATE,
					 &t8020_baseband_rate_list);
	if (ret < 0)
		return ret;
	return snd_pcm_hw_constraint_minmax(runtime, SNDRV_PCM_HW_PARAM_PERIODS,
					   2, SPEAKERS_MAX_PERIODS);
}

static const struct snd_soc_ops t8020_baseband_fe_ops = {
	.startup = t8020_baseband_fe_startup,
};

static int t8020_baseband_fe_init(struct snd_soc_pcm_runtime *rtd)
{
	struct t8020_speakers *sp = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);
	unsigned int mask = GENMASK(sp->bb.slots - 1, 0);
	int ret;

	ret = snd_soc_dai_set_tdm_slot(cpu, mask, mask, sp->bb.slots, sp->bb.slot_width);
	if (ret)
		return ret;
	return snd_soc_dai_set_bclk_ratio(cpu, sp->bb.slots * sp->bb.slot_width);
}

/*
 * The modem's voice port (ADT audio-baseband-voice): frames at the
 * vocoder's rate (8, 16 or 24 kHz) carry the downlink from the modem and
 * the uplink to it on the same front end. The baseband provides both clocks
 * on the two-way voice link. The AP must leave those pins as inputs.
 */
static int t8020_baseband_links(struct device *dev, struct t8020_speakers *sp)
{
	struct device_node *np = of_get_child_by_name(dev->of_node, "baseband");
	struct device_node *cpu_np = NULL;
	struct t8020_baseband *bb = &sp->bb;
	struct snd_soc_dai_link *fe, *be;
	unsigned int fe_no, be_no, fmt;
	int ret = 0;

	if (!np)
		return 0;
	cpu_np = of_get_child_by_name(np, "cpu");
	ret = snd_soc_of_parse_tdm_slot(np, NULL, NULL, &bb->slots, &bb->slot_width);
	if (ret || !cpu_np || !bb->slots || bb->slots > 32 ||
	    !bb->slot_width || bb->slot_width > 32) {
		ret = dev_err_probe(dev, -EINVAL, "bad baseband node\n");
		goto out;
	}
	ret = t8020_speakers_dlc(dev, cpu_np, 0, &bb->fe_cpu, NULL) ?:
	      t8020_speakers_dlc(dev, cpu_np, 1, &bb->be_cpu, NULL);
	if (ret)
		goto out;
	if (!bb->be_cpu.dai_name || sscanf(bb->be_cpu.dai_name, "mca-i2s-%u", &be_no) != 1 ||
	    !bb->fe_cpu.dai_name || sscanf(bb->fe_cpu.dai_name, "mca-pcm-%u", &fe_no) != 1) {
		ret = dev_err_probe(dev, -EINVAL, "invalid baseband DAIs\n");
		goto out;
	}
	snd_soc_dlc_use_cpu_as_platform(&bb->platform, &bb->fe_cpu);

	fmt = snd_soc_daifmt_parse_format(np, NULL);
	if (!(fmt & SND_SOC_DAIFMT_FORMAT_MASK))
		fmt |= SND_SOC_DAIFMT_I2S;
	fmt &= SND_SOC_DAIFMT_FORMAT_MASK | SND_SOC_DAIFMT_INV_MASK;
	fmt |= SND_SOC_DAIFMT_CBP_CFP;

	fe = &sp->links[sp->card.num_links++];
	be = &sp->links[sp->card.num_links++];

	fe->name = "Baseband";
	fe->stream_name = "Baseband";
	fe->cpus = &bb->fe_cpu;
	fe->num_cpus = 1;
	fe->codecs = &snd_soc_dummy_dlc;
	fe->num_codecs = 1;
	fe->platforms = &bb->platform;
	fe->num_platforms = 1;
	fe->dynamic = 1;
	fe->dai_fmt = fmt;
	/*
	 * MCA enforces the rate on the CPU DAI. The dummy codec is shared
	 * with the 48 kHz speaker and microphone front ends.
	 */
	fe->init = t8020_baseband_fe_init;
	fe->ops = &t8020_baseband_fe_ops;
	fe->trigger[0] = SND_SOC_DPCM_TRIGGER_POST;
	fe->trigger[1] = SND_SOC_DPCM_TRIGGER_POST;

	be->name = "Baseband Port";
	be->cpus = &bb->be_cpu;
	be->num_cpus = 1;
	be->codecs = &snd_soc_dummy_dlc;
	be->num_codecs = 1;
	be->no_pcm = 1;
	be->dai_fmt = fmt;

	/* "PCMn TX" -> "I2Sn TX" to the modem, "I2Sn RX" -> "PCMn RX" from it */
	snprintf(bb->tx_sink, sizeof(bb->tx_sink), "I2S%u TX", be_no);
	snprintf(bb->tx_source, sizeof(bb->tx_source), "PCM%u TX", fe_no);
	snprintf(bb->rx_sink, sizeof(bb->rx_sink), "PCM%u RX", fe_no);
	snprintf(bb->rx_source, sizeof(bb->rx_source), "I2S%u RX", be_no);
	sp->routes[sp->card.num_dapm_routes].sink = bb->tx_sink;
	sp->routes[sp->card.num_dapm_routes++].source = bb->tx_source;
	sp->routes[sp->card.num_dapm_routes].sink = bb->rx_sink;
	sp->routes[sp->card.num_dapm_routes++].source = bb->rx_source;
out:
	of_node_put(cpu_np);
	of_node_put(np);
	return ret;
}

static int t8020_headphone_fe_init(struct snd_soc_pcm_runtime *rtd)
{
	struct t8020_speakers *sp = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);
	int ret;

	if (sp->hp.slots) {
		unsigned int mask = GENMASK(sp->hp.slots - 1, 0);

		ret = snd_soc_dai_set_tdm_slot(cpu, mask, mask, sp->hp.slots,
					       sp->hp.slot_width);
		if (ret)
			return ret;
	}
	return snd_soc_dai_set_bclk_ratio(cpu, sp->hp.bclk_ratio);
}

static int t8020_headphone_be_init(struct snd_soc_pcm_runtime *rtd)
{
	struct t8020_speakers *sp = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *codec;
	int i, ret;

	for_each_rtd_codec_dais(rtd, i, codec) {
		ret = snd_soc_dai_set_bclk_ratio(codec, sp->hp.bclk_ratio);
		if (ret && ret != -ENOTSUPP)
			return ret;
	}
	return 0;
}

static int t8020_headphone_links(struct device *dev, struct t8020_speakers *sp)
{
	struct device_node *np = of_get_child_by_name(dev->of_node, "headphone");
	struct device_node *cpu_np = NULL, *codec_np = NULL;
	struct t8020_headphone *hp = &sp->hp;
	struct snd_soc_dai_link *fe, *be;
	unsigned int fe_no, be_no, fmt;
	int ret = 0;

	if (!np)
		return 0;
	cpu_np = of_get_child_by_name(np, "cpu");
	codec_np = of_get_child_by_name(np, "codec");
	if (of_property_read_u32(np, "apple,bclk-ratio", &hp->bclk_ratio) ||
	    !cpu_np || !codec_np) {
		ret = dev_err_probe(dev, -EINVAL, "bad headphone node\n");
		goto out;
	}
	of_property_read_u32(np, "apple,tdm-slots", &hp->slots);
	of_property_read_u32(np, "apple,tdm-slot-width", &hp->slot_width);
	if (hp->slots > 32) {
		ret = dev_err_probe(dev, -EINVAL, "bad headphone tdm-slots\n");
		goto out;
	}
	ret = t8020_speakers_dlc(dev, cpu_np, 0, &hp->fe_cpu, NULL) ?:
	      t8020_speakers_dlc(dev, cpu_np, 1, &hp->be_cpu, NULL) ?:
	      t8020_speakers_dlc(dev, codec_np, 0, &hp->codec, NULL);
	if (ret)
		goto out;
	if (!hp->be_cpu.dai_name || sscanf(hp->be_cpu.dai_name, "mca-i2s-%u", &be_no) != 1 ||
	    !hp->fe_cpu.dai_name || sscanf(hp->fe_cpu.dai_name, "mca-pcm-%u", &fe_no) != 1) {
		ret = dev_err_probe(dev, -EINVAL,
				    "headphone DAIs are not an MCA front and back end\n");
		goto out;
	}
	hp->fe_no = fe_no;
	hp->present = true;
	hp->platform.of_node = hp->fe_cpu.of_node;

	fmt = snd_soc_daifmt_parse_format(np, NULL);
	if (!(fmt & SND_SOC_DAIFMT_FORMAT_MASK))
		fmt |= SND_SOC_DAIFMT_I2S;
	fmt &= SND_SOC_DAIFMT_FORMAT_MASK | SND_SOC_DAIFMT_INV_MASK;
	fmt |= SND_SOC_DAIFMT_CBC_CFC;

	fe = &sp->links[sp->card.num_links++];
	be = &sp->links[sp->card.num_links++];

	fe->name = "Headphones";
	fe->stream_name = "Headphones";
	fe->cpus = &hp->fe_cpu;
	fe->num_cpus = 1;
	fe->codecs = &snd_soc_dummy_dlc;
	fe->num_codecs = 1;
	fe->platforms = &hp->platform;
	fe->num_platforms = 1;
	fe->dynamic = 1;
	fe->playback_only = 1;
	fe->dai_fmt = fmt;
	fe->init = t8020_headphone_fe_init;
	fe->ops = &t8020_speakers_fe_ops;
	fe->trigger[0] = SND_SOC_DPCM_TRIGGER_POST;
	fe->dpcm_merged_format = 1;

	be->name = "Headphone Codec";
	be->cpus = &hp->be_cpu;
	be->num_cpus = 1;
	be->codecs = &hp->codec;
	be->num_codecs = 1;
	be->no_pcm = 1;
	be->playback_only = 1;
	be->dai_fmt = fmt;
	be->be_hw_params_fixup = t8020_speakers_fixup;
	be->init = t8020_headphone_be_init;

	snprintf(hp->route_source, sizeof(hp->route_source), "PCM%u TX", fe_no);
	snprintf(hp->route_sink, sizeof(hp->route_sink), "I2S%u TX", be_no);
	sp->routes[sp->card.num_dapm_routes].sink = hp->route_sink;
	sp->routes[sp->card.num_dapm_routes++].source = hp->route_source;
out:
	of_node_put(cpu_np);
	of_node_put(codec_np);
	of_node_put(np);
	return ret;
}

static int t8020_speakers_check_dma(struct device_node *mca_np,
				    unsigned int fe_no, bool is_tx)
{
	struct platform_device *pdev;
	struct dma_chan *chan;
	char name[16];

	pdev = of_find_device_by_node(mca_np);
	if (!pdev)
		return -EPROBE_DEFER;
	snprintf(name, sizeof(name), "%s%ua", is_tx ? "tx" : "rx", fe_no);
	chan = dma_request_chan(&pdev->dev, name);
	put_device(&pdev->dev);
	if (IS_ERR(chan))
		return PTR_ERR(chan);
	dma_release_channel(chan);
	return 0;
}

static int t8020_speakers_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct snd_soc_dai_link_component *fe_cpu, *be_cpus, *platform;
	struct device_node *np = dev->of_node;
	struct device_node *cpu_np;
	struct snd_soc_dai_link *fe, *be;
	unsigned int fe_fmt, be_fmt, clocks;
	struct t8020_speakers *sp;
	unsigned int fe_no, be_no, n;
	int ncpus, ret;

	if (of_property_read_bool(np, "apple,needs-speaker-protection") && !unsafe_speakers) {
		dev_warn(dev, "speakers not enabled: they need protection (limiter, V/I sense feedback, crossover) that this driver does not give, so loud audio can damage them; boot with snd_soc_apple_t8020_speakers.unsafe_speakers=1 to enable them anyway\n");
		return -ENODEV;
	}

	sp = devm_kzalloc(dev, sizeof(*sp), GFP_KERNEL);
	fe_cpu = devm_kzalloc(dev, sizeof(*fe_cpu), GFP_KERNEL);
	platform = devm_kzalloc(dev, sizeof(*platform), GFP_KERNEL);
	if (!sp || !fe_cpu || !platform)
		return -ENOMEM;
	sp->card.dev = dev;

	if (of_property_read_u32(np, "apple,bclk-ratio", &sp->bclk_ratio) ||
	    of_property_read_u32(np, "apple,tdm-slots", &sp->slots) ||
	    of_property_read_u32(np, "apple,tdm-slot-width", &sp->slot_width) ||
	    !sp->slots || sp->slots > 32)
		return dev_err_probe(dev, -EINVAL, "missing or bad TDM layout\n");

	cpu_np = of_get_child_by_name(np, "cpu");
	if (!cpu_np)
		return dev_err_probe(dev, -EINVAL, "needs a cpu node\n");

	ncpus = of_count_phandle_with_args(cpu_np, "sound-dai", "#sound-dai-cells");
	if (ncpus < 2 || ncpus > 1 + SPEAKERS_MAX_BES) {
		ret = dev_err_probe(dev, -EINVAL,
				    "cpu needs the front end and one to %d back ends\n",
				    SPEAKERS_MAX_BES);
		goto out;
	}
	sp->nbes = ncpus - 1;
	be_cpus = devm_kcalloc(dev, sp->nbes, sizeof(*be_cpus), GFP_KERNEL);
	if (!be_cpus) {
		ret = -ENOMEM;
		goto out;
	}

	ret = t8020_speakers_dlc(dev, cpu_np, 0, fe_cpu, NULL);
	for (n = 0; !ret && n < sp->nbes; n++)
		ret = t8020_speakers_dlc(dev, cpu_np, 1 + n, &be_cpus[n], NULL);
	if (ret) {
		dev_err_probe(dev, ret, "cpu needs the front and back end DAIs\n");
		goto out;
	}
	platform->of_node = fe_cpu->of_node;
	if (!fe_cpu->dai_name || sscanf(fe_cpu->dai_name, "mca-pcm-%u", &fe_no) != 1) {
		ret = dev_err_probe(dev, -EINVAL, "cpu DAIs are not an MCA front and back end\n");
		goto out;
	}

	ret = snd_soc_of_parse_tdm_slot(cpu_np, &sp->cpu_tx_mask, &sp->cpu_rx_mask,
					NULL, NULL);
	if (ret)
		goto out;

	ret = t8020_speakers_codecs(dev, sp);
	if (ret)
		goto out;

	/*
	 * apple,codec-clock-provider: the codec in front of the amplifiers
	 * drives the port's bit clock and frame (the iPhone XR's CS42L75, as
	 * iOS runs it); the SoC sends on the bit clock's other edge then.
	 *
	 * Otherwise the MCA drives the clocks to the amplifiers (the iPad 8's
	 * MAX98357A bank) and, as iOS runs that port, sends with the SERDES
	 * bit clock polarity bit clear: the inverted-clock format here. With
	 * the bit set the amplifiers sound harsh and noisy.
	 *
	 * A dai-format in the device tree sets the frame format of both ends
	 * instead (the 2020 iPad Pro's amplifiers take I2S with the frame
	 * inverted).
	 */
	if (of_property_read_bool(np, "apple,codec-clock-provider"))
		clocks = SND_SOC_DAIFMT_CBP_CFP;
	else
		clocks = SND_SOC_DAIFMT_CBC_CFC;
	if (of_property_present(np, "dai-format")) {
		fe_fmt = snd_soc_daifmt_parse_format(np, NULL);
		be_fmt = fe_fmt;
	} else {
		fe_fmt = SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_IB_NF;
		be_fmt = SPEAKERS_FMT;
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
	fe->dai_fmt = fe_fmt | clocks;
	fe->init = t8020_speakers_fe_init;
	fe->ops = &t8020_speakers_fe_ops;
	if (t8020_speakers_has_haptics(sp)) {
		fe->ops = &haptic_speakers_ops;
		sp->card.components = "cfg-haptic-pcm:4";
	}
	fe->trigger[0] = SND_SOC_DPCM_TRIGGER_POST;
	/* offer only the sample formats the amplifiers take */
	fe->dpcm_merged_format = 1;

	/* The front end's stream feeds each back end's: "PCMn TX" -> "I2Sm TX" */
	snprintf(sp->route_source, sizeof(sp->route_source), "PCM%u TX", fe_no);
	for (n = 0; n < sp->nbes; n++) {
		be = &sp->links[1 + n];
		if (sp->nbes == 1)
			be->name = "Speaker Amplifiers";
		else
			be->name = devm_kasprintf(dev, GFP_KERNEL, "Speaker Amplifiers %u",
						  n + 1);
		if (!be->name) {
			ret = -ENOMEM;
			goto out;
		}
		be->cpus = &be_cpus[n];
		be->num_cpus = 1;
		be->no_pcm = 1;
		be->playback_only = 1;
		be->dai_fmt = be_fmt | SND_SOC_DAIFMT_CBC_CFC;
		be->be_hw_params_fixup = t8020_speakers_fixup;
		be->init = t8020_speakers_be_init;

		if (!be_cpus[n].dai_name ||
		    sscanf(be_cpus[n].dai_name, "mca-i2s-%u", &be_no) != 1) {
			ret = dev_err_probe(dev, -EINVAL,
					    "cpu DAIs are not an MCA front and back end\n");
			goto out;
		}
		snprintf(sp->route_sink[n], sizeof(sp->route_sink[n]), "I2S%u TX", be_no);
		sp->routes[n].sink = sp->route_sink[n];
		sp->routes[n].source = sp->route_source;
	}
	sp->card.dapm_routes = sp->routes;
	sp->card.num_dapm_routes = sp->nbes;
	sp->card.num_links = 1 + sp->nbes;

	ret = t8020_mic_links(dev, sp) ?:
	      t8020_baseband_links(dev, sp) ?:
	      t8020_headphone_links(dev, sp);
	if (ret)
		goto out;

	/* Boost converters and the routes from their supplies */
	ret = snd_soc_of_parse_aux_devs(&sp->card, "aux-devs");
	if (ret)
		goto out;
	if (of_property_present(np, "widgets")) {
		ret = snd_soc_of_parse_audio_simple_widgets(&sp->card, "widgets");
		if (ret)
			goto out;
	}
	if (of_property_present(np, "audio-routing")) {
		ret = snd_soc_of_parse_audio_routing(&sp->card, "audio-routing");
		if (ret)
			goto out;
	}

	sp->card.owner = THIS_MODULE;
	sp->card.dai_link = sp->links;
	sp->card.late_probe = t8020_speakers_late_probe;
	ret = snd_soc_of_parse_card_name(&sp->card, "model");
	if (ret)
		goto out;
	if (!sp->card.name)
		sp->card.name = "Speakers";
	sp->card.driver_name = "t8020-speakers";
	snd_soc_card_set_drvdata(&sp->card, sp);

	ret = t8020_speakers_check_dma(fe_cpu->of_node, fe_no, true);
	if (!ret && sp->hp.present)
		ret = t8020_speakers_check_dma(sp->hp.fe_cpu.of_node,
					       sp->hp.fe_no, true);
	if (ret == -EPROBE_DEFER)
		goto out;

	ret = devm_snd_soc_register_card(dev, &sp->card);
	if (ret)
		dev_err_probe(dev, ret, "registering the card\n");
out:
	of_node_put(cpu_np);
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
