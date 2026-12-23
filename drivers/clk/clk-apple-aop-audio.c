// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple AOP audio service: the PDM microphone clock
 *
 * On the A10 the built-in microphones are recorded by the application
 * processor's PDM controller, but their clock comes from the Always-On
 * Processor. iPadOS's PDM driver asks for it through a platform function
 * of the AOP audio driver, which sets property 201 of the audio service's
 * "pdm0" device: a start word and the clock rate to run the clock, a stop
 * word to halt it. The calls are wrapped audio calls, as on the M1's AOP.
 *
 * The firmware talks to its devices only after they were attached, so the
 * driver attaches "pdm0" when it binds on A10. A10X firmware instead
 * accepts a direct clock command with a source index and a rate in Hz.
 *
 * On the A12 the service clocks the iPhone XR's audio codec instead: its
 * second, 24 MHz master clock (the ADT's function-external_24mhz_mclk,
 * "mckE"), switched by property 201 of the "mca0" device. iOS's calls carry
 * the XOR of their payload words, which the A12 firmware gets too.
 *
 * The A12's AOP also runs the iPhone XR's bottom speaker amplifier with a
 * driver of its own: it brings the amplifier up when it starts (with the
 * amplifier's MCLK already running) and switches it on and off when its
 * "AmpM" device's property 201 says so. That switch is an ASoC component
 * here, so the speaker card turns the amplifier on with the stream.
 *
 * The same AmpManager runs the Taptic Engine's amplifier ('arc '), whose
 * requests go to property 200 in the same form. It listens on the codec's
 * amplifier bus like the loudspeaker, so the component offers it as a second
 * output behind a "Haptics" switch: while that is on, a playing stream turns
 * the actuator's amplifier on too.
 *
 * Other parts of the service, such as the A12Z's microphones, are child
 * nodes of the service's node, with drivers of their own; this driver
 * creates their devices. The A12Z's service has no clock to offer here.
 */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/soc/apple/aop.h>
#include <sound/soc.h>

#define AOP_AUDIO_COMMAND		0x20
#define AOP_AUDIO_CALL_ATTACH		0xc3000002
#define AOP_AUDIO_CALL_SET_PROP		0xc3000005

#define AOP_AUDIO_DEV_PDM0		0x70646d30	/* 'pdm0' */
#define AOP_AUDIO_DEV_MCA0		0x6d636130	/* 'mca0' */
#define AOP_AUDIO_PROP_MCLK		201
#define AOP_T8020_MCLK_RATE		24000000
#define AOP_AUDIO_DEV_AMPM		0x416d704d	/* 'AmpM' */
#define AOP_AUDIO_PROP_AMP_ARC		200		/* the Taptic Engine amplifier's requests */
#define AOP_AUDIO_PROP_AMP_BTM		201		/* the bottom amplifier's requests */
#define AOP_AUDIO_AMP_REQUEST		0x10000		/* requester 1 */
#define AOP_AUDIO_AMP_ON		3		/* "pwrd", fully on */
#define AOP_AUDIO_PROP_PDM_CLOCK	201
#define AOP_AUDIO_PDM_CLOCK_START	0x78693020	/* 'xi0 ' */
#define AOP_AUDIO_PDM_CLOCK_STOP	0x6f666620	/* 'off ' */

#define AOP_T8011_CLOCK_DISABLE		0
#define AOP_T8011_CLOCK_XIO		1

struct aop_t8011_clock_config {
	__le32 reserved;	/* EPIC prefix before the clock payload */
	__le32 source;
	__le32 rate;
};

struct aop_audio_call_hdr {
	__le32 zero0;
	__le32 target;		/* 0xffffffff */
	__le32 type;
	u8 zero1[16];
	__le32 checksum;	/* A12: XOR of the payload's 32-bit words */
	__le64 len;		/* size of the call minus 4 */
} __packed;

struct aop_audio_attach {
	struct aop_audio_call_hdr hdr;
	__le32 dev;
	__le32 zero;
} __packed;

struct aop_audio_mclk {
	struct aop_audio_call_hdr hdr;
	__le32 dev;
	__le32 prop;
	__le32 size;
	__le32 on;
} __packed;

struct aop_audio_pdm_clock {
	struct aop_audio_call_hdr hdr;
	__le32 dev;
	__le32 prop;
	__le32 size;
	__le32 mode;
	__le32 rate;
} __packed;

struct aop_audio {
	struct device *dev;
	struct apple_aop_service service;
	struct clk_hw hw;
	unsigned long rate;
	bool direct_clock;
	bool t8020;
};

static void aop_audio_hdr(struct aop_audio_call_hdr *hdr, u32 type, size_t size)
{
	*hdr = (struct aop_audio_call_hdr) {
		.target = cpu_to_le32(0xffffffff),
		.type = cpu_to_le32(type),
		.len = cpu_to_le64(size - 4),
	};
}

static int aop_audio_call(struct aop_audio *audio, void *call, size_t size,
			  const char *what)
{
	int ret;

	if (audio->t8020 && size > sizeof(struct aop_audio_call_hdr)) {
		struct aop_audio_call_hdr *hdr = call;
		const __le32 *word = (const __le32 *)(hdr + 1);
		size_t i, n = (size - sizeof(*hdr)) / sizeof(*word);
		u32 sum = 0;

		for (i = 0; i < n; i++)
			sum ^= le32_to_cpu(word[i]);
		hdr->checksum = cpu_to_le32(sum);
	}

	ret = apple_aop_call(&audio->service, AOP_AUDIO_COMMAND, call, size,
			     NULL, 0);
	if (ret > 0) {
		dev_err(audio->dev, "%s: firmware returned %#x\n", what, ret);
		return -EIO;
	}
	if (ret < 0)
		dev_err(audio->dev, "%s: %d\n", what, ret);
	return ret;
}

static int aop_audio_pdm_clock(struct aop_audio *audio, u32 mode, u32 rate)
{
	struct aop_audio_pdm_clock call = {
		.dev = cpu_to_le32(AOP_AUDIO_DEV_PDM0),
		.prop = cpu_to_le32(AOP_AUDIO_PROP_PDM_CLOCK),
		.size = cpu_to_le32(2 * sizeof(__le32)),
		.mode = cpu_to_le32(mode),
		.rate = cpu_to_le32(rate),
	};
	const char *what = mode == AOP_AUDIO_PDM_CLOCK_STOP ?
			   "stop PDM clock" : "start PDM clock";

	if (audio->direct_clock) {
		struct aop_t8011_clock_config config = {
			.source = cpu_to_le32(rate ? AOP_T8011_CLOCK_XIO :
					      AOP_T8011_CLOCK_DISABLE),
			.rate = cpu_to_le32(rate),
		};

		return aop_audio_call(audio, &config, sizeof(config), what);
	}

	aop_audio_hdr(&call.hdr, AOP_AUDIO_CALL_SET_PROP, sizeof(call));
	return aop_audio_call(audio, &call, sizeof(call), what);
}

static struct aop_audio *to_aop_audio(struct clk_hw *hw)
{
	return container_of(hw, struct aop_audio, hw);
}

static int aop_audio_mclk(struct aop_audio *audio, bool on)
{
	struct aop_audio_mclk call = {
		.dev = cpu_to_le32(AOP_AUDIO_DEV_MCA0),
		.prop = cpu_to_le32(AOP_AUDIO_PROP_MCLK),
		.size = cpu_to_le32(sizeof(__le32)),
		.on = cpu_to_le32(on),
	};

	aop_audio_hdr(&call.hdr, AOP_AUDIO_CALL_SET_PROP, sizeof(call));
	return aop_audio_call(audio, &call, sizeof(call),
			      on ? "start codec MCLK" : "stop codec MCLK");
}

static int aop_audio_attach_dev(struct aop_audio *audio, u32 dev, const char *what)
{
	struct aop_audio_attach attach = { .dev = cpu_to_le32(dev) };

	aop_audio_hdr(&attach.hdr, AOP_AUDIO_CALL_ATTACH, sizeof(attach));
	return aop_audio_call(audio, &attach, sizeof(attach), what);
}

/* An AmpManager amplifier on (state 3) or off (0), as iOS's AmpS */
static int aop_audio_amp_request(struct aop_audio *audio, u32 prop, bool on,
				 const char *what)
{
	struct aop_audio_mclk call = {
		.dev = cpu_to_le32(AOP_AUDIO_DEV_AMPM),
		.prop = cpu_to_le32(prop),
		.size = cpu_to_le32(sizeof(__le32)),
		.on = cpu_to_le32(AOP_AUDIO_AMP_REQUEST | (on ? AOP_AUDIO_AMP_ON : 0)),
	};

	aop_audio_hdr(&call.hdr, AOP_AUDIO_CALL_SET_PROP, sizeof(call));
	return aop_audio_call(audio, &call, sizeof(call), what);
}

static int aop_audio_amp(struct aop_audio *audio, bool on)
{
	return aop_audio_amp_request(audio, AOP_AUDIO_PROP_AMP_BTM, on,
				     on ? "bottom amplifier on" : "bottom amplifier off");
}

static int aop_audio_amp_event(struct snd_soc_dapm_widget *w,
			       struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct aop_audio *audio = snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		return aop_audio_amp(audio, true);
	case SND_SOC_DAPM_POST_PMD:
		aop_audio_amp(audio, false);
		return 0;
	}
	return 0;
}

static int aop_audio_haptic_event(struct snd_soc_dapm_widget *w,
				  struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct aop_audio *audio = snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		return aop_audio_amp_request(audio, AOP_AUDIO_PROP_AMP_ARC, true,
					     "haptic amplifier on");
	case SND_SOC_DAPM_POST_PMD:
		aop_audio_amp_request(audio, AOP_AUDIO_PROP_AMP_ARC, false,
				      "haptic amplifier off");
		return 0;
	}
	return 0;
}

/* Off by default: the actuator plays only what is meant for it */
static const struct snd_kcontrol_new aop_audio_haptic_switch =
	SOC_DAPM_SINGLE_VIRT("Switch", 1);

static const struct snd_soc_dapm_widget aop_audio_amp_widgets[] = {
	SND_SOC_DAPM_AIF_IN("RX", "Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_OUT_DRV_E("AMP", SND_SOC_NOPM, 0, 0, NULL, 0, aop_audio_amp_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("SPK"),
	SND_SOC_DAPM_SWITCH("Haptics", SND_SOC_NOPM, 0, 0, &aop_audio_haptic_switch),
	SND_SOC_DAPM_OUT_DRV_E("HAPTIC AMP", SND_SOC_NOPM, 0, 0, NULL, 0,
			       aop_audio_haptic_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("HAPTIC"),
};

static const struct snd_soc_dapm_route aop_audio_amp_routes[] = {
	{ "AMP", NULL, "RX" },
	{ "SPK", NULL, "AMP" },
	{ "Haptics", "Switch", "RX" },
	{ "HAPTIC AMP", NULL, "Haptics" },
	{ "HAPTIC", NULL, "HAPTIC AMP" },
};

static const struct snd_soc_component_driver aop_audio_amp_component = {
	.dapm_widgets = aop_audio_amp_widgets,
	.num_dapm_widgets = ARRAY_SIZE(aop_audio_amp_widgets),
	.dapm_routes = aop_audio_amp_routes,
	.num_dapm_routes = ARRAY_SIZE(aop_audio_amp_routes),
};

/* The amplifier listens on the codec's bus as the AOP set it up itself */
static struct snd_soc_dai_driver aop_audio_amp_dai = {
	.name = "aop-bottom-amp",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 1,
		.channels_max = 16,
		.rates = SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
};

static int aop_audio_mclk_prepare(struct clk_hw *hw)
{
	return aop_audio_mclk(to_aop_audio(hw), true);
}

static void aop_audio_mclk_unprepare(struct clk_hw *hw)
{
	aop_audio_mclk(to_aop_audio(hw), false);
}

static unsigned long aop_audio_mclk_recalc_rate(struct clk_hw *hw,
						unsigned long parent_rate)
{
	return AOP_T8020_MCLK_RATE;
}

static const struct clk_ops aop_audio_mclk_ops = {
	.prepare = aop_audio_mclk_prepare,
	.unprepare = aop_audio_mclk_unprepare,
	.recalc_rate = aop_audio_mclk_recalc_rate,
};

static int aop_audio_clk_prepare(struct clk_hw *hw)
{
	struct aop_audio *audio = to_aop_audio(hw);

	if (!audio->rate)
		return -EINVAL;
	return aop_audio_pdm_clock(audio, AOP_AUDIO_PDM_CLOCK_START, audio->rate);
}

static void aop_audio_clk_unprepare(struct clk_hw *hw)
{
	aop_audio_pdm_clock(to_aop_audio(hw), AOP_AUDIO_PDM_CLOCK_STOP, 0);
}

static unsigned long aop_audio_clk_recalc_rate(struct clk_hw *hw,
					       unsigned long parent_rate)
{
	return to_aop_audio(hw)->rate;
}

static int aop_audio_clk_determine_rate(struct clk_hw *hw,
					struct clk_rate_request *req)
{
	req->rate = clamp_t(unsigned long, req->rate, 1, U32_MAX);
	return 0;
}

static int aop_audio_clk_set_rate(struct clk_hw *hw, unsigned long rate,
				  unsigned long parent_rate)
{
	to_aop_audio(hw)->rate = rate;
	return 0;
}

static const struct clk_ops aop_audio_clk_ops = {
	.prepare = aop_audio_clk_prepare,
	.unprepare = aop_audio_clk_unprepare,
	.recalc_rate = aop_audio_clk_recalc_rate,
	.determine_rate = aop_audio_clk_determine_rate,
	.set_rate = aop_audio_clk_set_rate,
};

static int aop_audio_probe(struct platform_device *pdev)
{
	const struct apple_aop_service *service = dev_get_platdata(&pdev->dev);
	struct device *dev = &pdev->dev;
	struct clk_init_data init = {
		.ops = &aop_audio_clk_ops,
		/* the rate goes to the firmware with the start word */
		.flags = CLK_SET_RATE_GATE,
	};
	struct aop_audio_attach attach = {};
	bool amp;
	struct aop_audio *audio;
	int ret;

	if (!service)
		return -ENODEV;

	/* The A12Z: only the children */
	if (of_device_is_compatible(dev->of_node, "apple,t8027-aop-audio") ||
	    (of_device_is_compatible(dev->of_node, "apple,t8020-aop-audio") &&
	     !of_property_present(dev->of_node, "#clock-cells") &&
	     !of_property_present(dev->of_node, "#sound-dai-cells")))
		return devm_of_platform_populate(dev);

	audio = devm_kzalloc(dev, sizeof(*audio), GFP_KERNEL);
	if (!audio)
		return -ENOMEM;
	audio->dev = dev;
	audio->service = *service;
	/* The A10X firmware takes the clock as a direct command. */
	audio->direct_clock = of_device_is_compatible(dev->of_node,
						       "apple,t8011-aop-audio");
	/* The A11's firmware clocks the iPhone 8's codec the same way. */
	audio->t8020 = of_device_is_compatible(dev->of_node, "apple,t8020-aop-audio") ||
		       of_device_is_compatible(dev->of_node, "apple,t8015-aop-audio");

	if (!audio->direct_clock) {
		u32 target = audio->t8020 ? AOP_AUDIO_DEV_MCA0 : AOP_AUDIO_DEV_PDM0;

		attach.dev = cpu_to_le32(target);
		aop_audio_hdr(&attach.hdr, AOP_AUDIO_CALL_ATTACH, sizeof(attach));
		ret = aop_audio_call(audio, &attach, sizeof(attach),
				     audio->t8020 ? "attach mca0" : "attach pdm0");
		/*
		 * The firmware refuses a second attach and knows no detach: a
		 * device attached by an earlier bind of this driver stays so.
		 */
		if (ret == -EIO && audio->t8020)
			dev_dbg(dev, "mca0 was attached before\n");
		else if (ret)
			return ret;
	}
	if (audio->t8020) {
		init.ops = &aop_audio_mclk_ops;
		init.flags = 0;
	}
	platform_set_drvdata(pdev, audio);

	/* A board whose AOP runs a speaker amplifier says so with #sound-dai-cells */
	amp = audio->t8020 && of_property_present(dev->of_node, "#sound-dai-cells");
	if (amp) {
		ret = aop_audio_attach_dev(audio, AOP_AUDIO_DEV_AMPM, "attach AmpM");
		/* as mca0: attached by an earlier bind, it stays so */
		if (ret == -EIO)
			dev_dbg(dev, "AmpM was attached before\n");
		else if (ret)
			return ret;
		ret = devm_snd_soc_register_component(dev, &aop_audio_amp_component,
						      &aop_audio_amp_dai, 1);
		if (ret)
			return dev_err_probe(dev, ret, "failed to register the amplifier\n");
	}

	init.name = devm_kasprintf(dev, GFP_KERNEL, audio->t8020 ? "%s-mclk" : "%s-pdm",
				   dev_name(dev));
	if (!init.name)
		return -ENOMEM;
	audio->hw.init = &init;
	ret = devm_clk_hw_register(dev, &audio->hw);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the clock\n");

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &audio->hw);
	if (ret)
		return ret;

	return devm_of_platform_populate(dev);
}

static const struct of_device_id aop_audio_of_match[] = {
	{ .compatible = "apple,t8010-aop-audio" },
	{ .compatible = "apple,t8015-aop-audio" },
	{ .compatible = "apple,t8020-aop-audio" },
	{ .compatible = "apple,t8027-aop-audio" },
	{}
};
MODULE_DEVICE_TABLE(of, aop_audio_of_match);

static struct platform_driver aop_audio_driver = {
	.driver = {
		.name = "apple-aop-audio",
		.of_match_table = aop_audio_of_match,
	},
	.probe = aop_audio_probe,
};
module_platform_driver(aop_audio_driver);

MODULE_DESCRIPTION("Apple AOP audio service clocks");
MODULE_LICENSE("Dual MIT/GPL");
