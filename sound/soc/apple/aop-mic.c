// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Microphones of the 2020 iPad Pro through the AOP audio firmware (service
 * "aop-audio", endpoint 0x29), after Asahi's snd_soc_apple_aop. The device
 * is a child of the service's node; the service's driver creates it.
 *
 * The five PDM microphones hang off the AOP. The AP tells the AOP audio
 * firmware (iPad8bAudio, AppleAOPAudioFirmware-610.18) what to run with
 * wrapped calls (EPIC 0x20): attach the devices 'pdm0', 'hpai' and 'lpai'
 * (call 0xc3000002), set the PDM configuration with the decimator (property
 * 200 on pdm0, at most 631 bytes), the low power channels (301 on lpai),
 * and switch power with property 202 on hpai ('pw1 ' idle, 'pwrd' on,
 * 'idle' off; 48 bytes). This firmware has no property 210.
 *
 * From 'pw1 ' on the firmware runs the stream through its LEAP DSP block
 * and a DMA shim; the samples reach the AP through SIO channel 0x8d
 * (AOP_LEAP0_RX): five channels of 32 bit float at 48 kHz. The SIO needs
 * a mapping of the shim in its DART for that (device tree).
 *
 * Values from the J417 ADT (audio-pdm2, dc-800000): 800 kHz PDM clock,
 * 24 MHz PDMC/slow/fast clocks, polarity 0x00010001, 2 bytes per sample,
 * decimator 5/5/2 with latency 21 and filter lengths 17/44/84. Stage 1 is
 * a sinc^4 for 5, here computed (round((2^27 - 1) * k / 625)); stages 2
 * and 3 are those of Asahi's table (identical to the ADT's).
 *
 * Which channel is which microphone is not known, and the firmware does
 * no beamforming.
 *
 * The iPad 8 (A12) records the same way with its two PDM microphones and
 * firmware iPad11bAudio (aop-audio v346.16): the J171a ADT's audio-pdm2 and
 * dc-800000 have the same clocks and decimator, with channel polarity 0x100,
 * and its audio-lp-mic-in enables, supports and keeps history for channels
 * 0 and 1, voice trigger on channel 1 (mask 2). Its alc0 stream is two
 * channels at 48 kHz on the same SIO channel; the mini-PMGR words of the
 * LEAP block sit where the A12Z has them.
 */
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/dmaengine.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/soc/apple/aop.h>
#include <sound/core.h>
#include <sound/initval.h>
#include <sound/dmaengine_pcm.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>

#define FOURCC(a, b, c, d)	((u32)(a) << 24 | (u32)(b) << 16 | (u32)(c) << 8 | (u32)(d))

#define AUDIO_DEV_PDM0		FOURCC('p', 'd', 'm', '0')
#define AUDIO_DEV_HPAI		FOURCC('h', 'p', 'a', 'i')
#define AUDIO_DEV_LPAI		FOURCC('l', 'p', 'a', 'i')

#define AUDIO_COMMAND		0x20	/* the EPIC subtype of a wrapped call */
#define CALL_ATTACH_DEVICE	0xc3000002
#define CALL_SET_PROP		0xc3000005
#define RC_ATTACHED		0xe00002d5	/* attached by an earlier bind */

#define PROP_PDM_CONFIG		200
#define PROP_POWER		202
#define PROP_LPAI_CHANNELS	301

#define PSTATE_OFF		FOURCC('i', 'd', 'l', 'e')
#define PSTATE_IDLE		FOURCC('p', 'w', '1', ' ')
#define PSTATE_ON		FOURCC('p', 'w', 'r', 'd')

#define DECIM_NUM_COEFFS	120


/*
 * Stages 2 and 3 of the decimator (22 and 42 coefficients, halves of
 * symmetric FIRs), entries 36..99 of the table in Asahi's aop_audio.rs
 * (Dual MIT/GPL), the same values as in the J417 ADT (dc-800000).
 */
static const s32 aop_mic_stage23[64] = {
	9546, 44876, 133056, 301381, 558234, 866429, 1120863, 1147353,
	738432, -268914, -1887542, -3881134, -5718874, -6625661, -5743688, -2380181,
	3725543, 12206628, 22028339, 31644782, 39330626, 43601964, -1329, -62893,
	-318618, -770400, -1021722, -576072, 322646, 631607, -76800, -679048,
	-82173, 775556, 265150, -895918, -508051, 1015749, 827110, -1113223,
	-1231915, 1167852, 1730941, -1157674, -2333048, 1058391, 3050951, -840062,
	-3905181, 461005, 4928565, 139695, -6179197, -1059358, 7773076, 2480115,
	-9962241, -4805405, 13376338, 9144892, -20116321, -20158372, 43566413, 117165954,
};

/* What differs between the SoCs' microphones */
struct aop_mic_hw {
	/*
	 * The card's id and name: userspace sets up the stream by them, and
	 * the boards' microphones differ in number
	 */
	const char *id;
	const char *name;
	/* Registers of the mini-PMGR the LEAP reset touches */
	unsigned int leap_clkcfg;	/* the LEAP clock mux */
	unsigned int leap_block;	/* the block of the power states below */
	/* The stream the AP reads (ADT "leap-mic"): channels of float at 48 kHz */
	unsigned int channels;
	/* ADT audio-pdm2 channelPolaritySelect */
	u32 polarity;
	/* ADT audio-lp-mic-in: the channel masks */
	u32 lpai_enabled;
	u32 lpai_voice_trigger;
	/* ipad11aop rejects PROP_LPAI_CHANNELS (0xe00002c2); skip LPAI setup */
	bool skip_lpai;
};

struct aop_mic {
	struct device *dev;
	const struct aop_mic_hw *hw;
	const struct apple_aop_service *svc;
	struct regmap *pmgr;
	struct dma_chan *chan;
	struct snd_card *card;
	u32 cookie;
	/* the LEAP clock mux as found, put back when capture ends */
	u32 leap_clkcfg;
};

/* The wrapped calls */
struct aop_attach {
	__le32 zero;		/* EPIC command prefix */
	__le32 unk0;		/* 0xffffffff */
	__le32 calltype;
	u8 zero0[16];
	__le32 pad0;
	__le64 len;		/* 0x2c */
	__le32 dev_id;
	__le32 pad1;
} __packed;

struct aop_set_prop_hdr {
	__le32 zero;		/* EPIC command prefix */
	__le32 unk0;		/* 0xffffffff */
	__le32 calltype;
	u8 zero0[16];
	__le32 pad0;
	__le32 len;		/* size of the data + 0x30 */
	__le32 pad1;
	__le32 dev_id;
	__le32 modifier;	/* the property */
	__le32 len2;		/* size of the data */
} __packed;

struct aop_decimator {
	__le32 latency;
	u8 ratio[3];
	u8 pad;
	__le32 filter_lengths;
	__le32 coeff_bulk;	/* 120 */
	__le32 coeffs[DECIM_NUM_COEFFS];
} __packed;

struct aop_pdm_config {
	__le32 bytes_per_sample;
	__le32 clock_source;
	__le32 pdm_frequency;
	__le32 pdmc_frequency;
	__le32 slow_clock_speed;
	__le32 fast_clock_speed;
	__le32 channel_polarity_select;
	u8 unk1;
	__le32 channel_phase_select;
	u8 unk2;
	struct aop_decimator decim;
	__le32 mic_turn_on_time_valid;
	__le32 mic_turn_on_time_ms;
	u8 zero0[16];
	__le32 mic_settle_time_valid;
	__le32 mic_settle_time_ms;
	u8 zero1[69];	/* the firmware takes at most 631 bytes */
} __packed;

struct aop_lpai_channels {
	__le32 enabled;
	__le32 supported;
	__le32 voice_trigger;
	__le32 history;
} __packed;

struct aop_power {
	__le32 dev_id;
	__le32 cookie;
	__le32 unk0;
	u8 zero0[8];
	__le32 target_pstate;
	__le32 unk1;
	u8 zero1[20];
} __packed;

static_assert(sizeof(struct aop_attach) == 0x30);
static_assert(sizeof(struct aop_set_prop_hdr) == 0x34);
static_assert(sizeof(struct aop_power) == 0x30);
static_assert(sizeof(struct aop_decimator) == 16 + 4 * DECIM_NUM_COEFFS);
static_assert(sizeof(struct aop_pdm_config) == 34 + sizeof(struct aop_decimator) + 32 + 69);

static int aop_mic_wrapped(struct aop_mic *mic, const void *msg, size_t len,
			   const char *what)
{
	u32 rc = 0;
	int ret;

	ret = apple_aop_call_status(mic->svc, AUDIO_COMMAND, msg, len, NULL, 0, &rc);
	/* attached before (a driver that was bound earlier): the firmware keeps it */
	if (!ret && rc == RC_ATTACHED && !strcmp(what, "attach"))
		return 0;
	if (!ret && rc)
		ret = -EIO;
	if (ret)
		dev_err(mic->dev, "%s: %d (firmware %#x)\n", what, ret, rc);
	return ret;
}

static int aop_mic_attach(struct aop_mic *mic, u32 dev_id)
{
	struct aop_attach msg = {
		.unk0 = cpu_to_le32(0xffffffff),
		.calltype = cpu_to_le32(CALL_ATTACH_DEVICE),
		.len = cpu_to_le64(sizeof(msg) - 4),
		.dev_id = cpu_to_le32(dev_id),
	};

	return aop_mic_wrapped(mic, &msg, sizeof(msg), "attach");
}

static int aop_mic_set_prop(struct aop_mic *mic, u32 dev_id, u32 prop,
			    const void *data, size_t len)
{
	struct aop_set_prop_hdr *hdr;
	int ret;

	hdr = kzalloc(sizeof(*hdr) + len, GFP_KERNEL);
	if (!hdr)
		return -ENOMEM;
	hdr->unk0 = cpu_to_le32(0xffffffff);
	hdr->calltype = cpu_to_le32(CALL_SET_PROP);
	hdr->len = cpu_to_le32(sizeof(*hdr) - 4 + len);
	hdr->dev_id = cpu_to_le32(dev_id);
	hdr->modifier = cpu_to_le32(prop);
	hdr->len2 = cpu_to_le32(len);
	memcpy(hdr + 1, data, len);
	ret = aop_mic_wrapped(mic, hdr, sizeof(*hdr) + len, "set property");
	kfree(hdr);
	return ret;
}

static int aop_mic_power(struct aop_mic *mic, u32 pstate, u32 unk1)
{
	struct aop_power p = {
		.dev_id = cpu_to_le32(AUDIO_DEV_HPAI),
		.cookie = cpu_to_le32(++mic->cookie),
		.target_pstate = cpu_to_le32(pstate),
		.unk1 = cpu_to_le32(unk1),
	};

	return aop_mic_set_prop(mic, AUDIO_DEV_HPAI, PROP_POWER, &p, sizeof(p));
}

static void aop_mic_decimator(struct aop_decimator *d)
{
	static const u8 sinc4[9] = { 1, 4, 10, 20, 35, 52, 68, 80, 85 };
	int i, n = 0;

	d->latency = cpu_to_le32(21);
	d->ratio[0] = 5;
	/* sinc^4 for 5: 17 taps summing to 2^27 - 1, first half */
	for (i = 0; i < ARRAY_SIZE(sinc4); i++)
		d->coeffs[n++] = cpu_to_le32(DIV_ROUND_CLOSEST_ULL((u64)(BIT(27) - 1) *
								   sinc4[i], 625));
	d->ratio[1] = 5;
	d->ratio[2] = 2;
	d->filter_lengths = cpu_to_le32(0x00542c11);
	d->coeff_bulk = cpu_to_le32(DECIM_NUM_COEFFS);
	for (i = 0; i < 64; i++)
		d->coeffs[n++] = cpu_to_le32(aop_mic_stage23[i]);
}

static int aop_mic_setup(struct aop_mic *mic)
{
	struct aop_lpai_channels lpai = {
		.enabled = cpu_to_le32(mic->hw->lpai_enabled),
		.supported = cpu_to_le32(mic->hw->lpai_enabled),
		.voice_trigger = cpu_to_le32(mic->hw->lpai_voice_trigger),
		.history = cpu_to_le32(mic->hw->lpai_enabled),
	};
	struct aop_pdm_config *cfg;
	int ret;

	ret = aop_mic_attach(mic, AUDIO_DEV_PDM0) ?:
	      aop_mic_attach(mic, AUDIO_DEV_HPAI);
	if (ret)
		return ret;
	if (!mic->hw->skip_lpai) {
		ret = aop_mic_attach(mic, AUDIO_DEV_LPAI) ?:
		      aop_mic_set_prop(mic, AUDIO_DEV_LPAI, PROP_LPAI_CHANNELS, &lpai,
				       sizeof(lpai));
		if (ret)
			return ret;
	}

	cfg = kzalloc_obj(*cfg);
	if (!cfg)
		return -ENOMEM;
	cfg->bytes_per_sample = cpu_to_le32(2);
	cfg->clock_source = cpu_to_le32(FOURCC('p', 'l', 'l', ' '));
	cfg->pdm_frequency = cpu_to_le32(800000);
	cfg->pdmc_frequency = cpu_to_le32(24000000);
	cfg->slow_clock_speed = cpu_to_le32(24000000);
	cfg->fast_clock_speed = cpu_to_le32(24000000);
	cfg->channel_polarity_select = cpu_to_le32(mic->hw->polarity);
	aop_mic_decimator(&cfg->decim);
	cfg->mic_turn_on_time_valid = cpu_to_le32(1);
	cfg->mic_turn_on_time_ms = cpu_to_le32(20);
	cfg->mic_settle_time_valid = cpu_to_le32(1);
	cfg->mic_settle_time_ms = cpu_to_le32(50);

	/*
	 * The decimator is part of the PDM configuration; the iPad firmware has
	 * no separate decimator property (210 fails with "valuePtr == nullptr").
	 */
	ret = aop_mic_set_prop(mic, AUDIO_DEV_PDM0, PROP_PDM_CONFIG, cfg, sizeof(*cfg));
	kfree(cfg);
	return ret;
}

/*
 * The firmware powers the LEAP block down with a reset pulse while the LEAP
 * clock is stopped (first at its boot). After that the LEAP cores no longer
 * answer on the bus, and the firmware's next power-up hangs the AOP on its
 * first read. Reset the block once more with the clock running before every
 * power-up; the firmware switches clock and power state off again itself.
 * In the mini-PMGR: the LEAP clock mux, and in one block the power states of
 * the PDM reference clocks (0x50, 0x58), the LEAP clock gate (0xc0), LEAP
 * (0xc8) and the audio shim (0xd0).
 */
#define LEAP_CLKCFG_ON		0x81100000
#define LEAP_PS			0xc8
#define PS_TARGET		GENMASK(3, 0)
#define PS_ACTUAL		GENMASK(7, 4)
#define PS_AUTO			GENMASK(9, 8)
#define PS_DEV_DISABLE		BIT(10)
#define PS_RESET		BIT(31)

static const u8 aop_mic_leap_pre[] = { 0x50, 0x58, 0xc0, 0xd0 };

static int aop_mic_leap_reset(struct aop_mic *mic)
{
	const u8 *pre = aop_mic_leap_pre;
	unsigned int ps = mic->hw->leap_block + LEAP_PS;
	u32 v;
	int i, ret;

	ret = regmap_read(mic->pmgr, mic->hw->leap_clkcfg, &mic->leap_clkcfg);
	if (ret)
		return ret;
	ret = regmap_write(mic->pmgr, mic->hw->leap_clkcfg, LEAP_CLKCFG_ON);
	if (ret)
		return ret;
	usleep_range(10000, 11000);
	for (i = 0; i < ARRAY_SIZE(aop_mic_leap_pre); i++)
		regmap_update_bits(mic->pmgr, mic->hw->leap_block + pre[i], PS_TARGET,
				   PS_TARGET);
	regmap_update_bits(mic->pmgr, ps, PS_AUTO | PS_TARGET, PS_TARGET);
	ret = regmap_read_poll_timeout(mic->pmgr, ps, v,
				       FIELD_GET(PS_ACTUAL, v) == 0xf, 1000, 100000);
	if (ret) {
		dev_err(mic->dev, "LEAP power state did not come up: %#x\n", v);
		return ret;
	}
	usleep_range(10000, 11000);
	regmap_set_bits(mic->pmgr, ps, PS_DEV_DISABLE);
	regmap_set_bits(mic->pmgr, ps, PS_RESET);
	usleep_range(1000, 2000);
	regmap_clear_bits(mic->pmgr, ps, PS_RESET);
	regmap_clear_bits(mic->pmgr, ps, PS_DEV_DISABLE);
	usleep_range(10000, 11000);
	return 0;
}

/*
 * After the firmware has powered LEAP off: switch off what the reset
 * switched on, the PDM reference clocks, the LEAP clock gate and the audio
 * shim, and put the LEAP clock mux back as it was.
 */
static void aop_mic_leap_off(struct aop_mic *mic)
{
	int i;

	for (i = ARRAY_SIZE(aop_mic_leap_pre) - 1; i >= 0; i--)
		regmap_update_bits(mic->pmgr, mic->hw->leap_block + aop_mic_leap_pre[i],
				   PS_TARGET, 0);
	regmap_write(mic->pmgr, mic->hw->leap_clkcfg, mic->leap_clkcfg);
}

static int aop_mic_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params)
{
	struct aop_mic *mic = snd_pcm_substream_chip(substream);
	struct dma_slave_config cfg = {};
	int ret;

	ret = snd_hwparams_to_dma_slave_config(substream, params, &cfg);
	if (ret)
		return ret;
	cfg.src_port_window_size = 4;
	return dmaengine_slave_config(mic->chan, &cfg);
}

static int aop_mic_open(struct snd_pcm_substream *substream)
{
	struct aop_mic *mic = snd_pcm_substream_chip(substream);
	struct snd_dmaengine_dai_dma_data dma_data = {};
	struct snd_pcm_hardware hw = {
		.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
			SNDRV_PCM_INFO_INTERLEAVED,
		.formats = SNDRV_PCM_FMTBIT_FLOAT_LE,
		.rates = SNDRV_PCM_RATE_48000,
		.rate_min = 48000,
		.rate_max = 48000,
		.channels_min = mic->hw->channels,
		.channels_max = mic->hw->channels,
		.periods_min = 2,
		/* the SIO driver has 32 descriptors per channel */
		.periods_max = 16,
		.period_bytes_min = 256,
		.period_bytes_max = 0x4000,
		.buffer_bytes_max = SIZE_MAX,
		.fifo_size = 16,
	};
	int ret;

	ret = aop_mic_leap_reset(mic);
	if (ret)
		return ret;
	ret = aop_mic_power(mic, PSTATE_IDLE, 0);
	if (ret)
		return ret;
	ret = snd_dmaengine_pcm_refine_runtime_hwparams(substream, &dma_data, &hw, mic->chan);
	if (ret)
		goto off;
	ret = aop_mic_power(mic, PSTATE_ON, 1);
	if (ret)
		goto off;
	substream->runtime->hw = hw;
	ret = snd_dmaengine_pcm_open(substream, mic->chan);
	if (!ret)
		return 0;
	aop_mic_power(mic, PSTATE_IDLE, 1);
off:
	aop_mic_power(mic, PSTATE_OFF, 0);
	aop_mic_leap_off(mic);
	return ret;
}

static int aop_mic_close(struct snd_pcm_substream *substream)
{
	struct aop_mic *mic = snd_pcm_substream_chip(substream);

	aop_mic_power(mic, PSTATE_IDLE, 1);
	snd_dmaengine_pcm_close(substream);
	aop_mic_power(mic, PSTATE_OFF, 0);
	aop_mic_leap_off(mic);
	return 0;
}

static int aop_mic_prepare(struct snd_pcm_substream *substream)
{
	return 0;
}

static const struct snd_pcm_ops aop_mic_ops = {
	.prepare = aop_mic_prepare,
	.open = aop_mic_open,
	.close = aop_mic_close,
	.hw_params = aop_mic_hw_params,
	.trigger = snd_dmaengine_pcm_trigger,
	.pointer = snd_dmaengine_pcm_pointer,
	.sync_stop = snd_dmaengine_pcm_sync_stop,
};

static void aop_mic_release_chan(void *chan)
{
	dma_release_channel(chan);
}

/*
 * The card's index: like an ASoC card without a "sound" alias, one after the
 * highest alias, so that the board's speaker card (sound0) stays card 0, the
 * default device of ALSA, when it binds after the microphones.
 */
static int aop_mic_card_index(void)
{
	int highest = of_alias_get_highest_id("sound");

	if (highest < 0 || highest >= 31)
		return SNDRV_DEFAULT_IDX1;
	return (int)(~0U << (highest + 1));
}

static int aop_mic_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct snd_pcm *pcm;
	struct aop_mic *mic;
	int ret;

	mic = devm_kzalloc(dev, sizeof(*mic), GFP_KERNEL);
	if (!mic)
		return -ENOMEM;
	mic->dev = dev;
	mic->hw = of_device_get_match_data(dev);

	/* The service's device is the parent */
	mic->svc = dev->parent ? dev_get_platdata(dev->parent) : NULL;
	if (!mic->svc)
		return dev_err_probe(dev, -ENODEV, "not below the AOP audio service\n");

	mic->pmgr = syscon_regmap_lookup_by_phandle(dev->of_node, "apple,pmgr");
	if (IS_ERR(mic->pmgr))
		return dev_err_probe(dev, PTR_ERR(mic->pmgr), "no mini-PMGR\n");

	mic->chan = dma_request_chan(dev, "rx");
	if (IS_ERR(mic->chan))
		return dev_err_probe(dev, PTR_ERR(mic->chan), "no DMA channel\n");
	ret = devm_add_action_or_reset(dev, aop_mic_release_chan, mic->chan);
	if (ret)
		return ret;

	ret = aop_mic_setup(mic);
	if (ret)
		return dev_err_probe(dev, ret, "AOP audio setup failed\n");
	ret = snd_devm_card_new(dev, aop_mic_card_index(), mic->hw->id, THIS_MODULE,
				0, &mic->card);
	if (ret)
		return ret;
	strscpy(mic->card->driver, "apple-aop-mic", sizeof(mic->card->driver));
	strscpy(mic->card->shortname, mic->hw->name, sizeof(mic->card->shortname));
	snprintf(mic->card->longname, sizeof(mic->card->longname), "Apple %s",
		 mic->hw->name);

	ret = snd_pcm_new(mic->card, "AOP mic", 0, 0, 1, &pcm);
	if (ret)
		return ret;
	pcm->private_data = mic;
	strscpy(pcm->name, mic->hw->name, sizeof(pcm->name));
	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_CAPTURE, &aop_mic_ops);
	snd_pcm_set_managed_buffer_all(pcm, SNDRV_DMA_TYPE_DEV, mic->chan->device->dev,
				       0, 512 * 1024);

	ret = snd_card_register(mic->card);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, mic);
	return 0;
}

static const struct aop_mic_hw aop_mic_ipad11aop = {
	.id = "iPad11Mic",
	.name = "iPad A12 microphones",
	.leap_clkcfg = 0x40004,
	.leap_block = 0x84000,
	.channels = 2,
	.polarity = 0x00000001,
	.skip_lpai = true,
};

static const struct aop_mic_hw aop_mic_t8020 = {
	.id = "iPad8Mic",
	.name = "iPad 8 microphones",
	.leap_clkcfg = 0x40004,
	.leap_block = 0x84000,
	.channels = 2,
	.polarity = 0x00000100,
	.lpai_enabled = 0x3,
	.lpai_voice_trigger = 0x2,
};

static const struct aop_mic_hw aop_mic_t8027 = {
	.id = "AOPMic",
	.name = "AOP microphones",
	.leap_clkcfg = 0x40004,
	.leap_block = 0x84000,
	.channels = 5,
	.polarity = 0x00010001,
	.lpai_enabled = 0xf,
	.lpai_voice_trigger = 0x1,
};

static const struct of_device_id aop_mic_of_match[] = {
	{ .compatible = "apple,ipad11aop-mic", .data = &aop_mic_ipad11aop },
	{ .compatible = "apple,t8020-aop-mic", .data = &aop_mic_t8020 },
	{ .compatible = "apple,t8027-aop-mic", .data = &aop_mic_t8027 },
	{ }
};
MODULE_DEVICE_TABLE(of, aop_mic_of_match);

static struct platform_driver aop_mic_driver = {
	.driver = {
		.name = "apple-aop-mic",
		.of_match_table = aop_mic_of_match,
	},
	.probe = aop_mic_probe,
};
module_platform_driver(aop_mic_driver);

MODULE_DESCRIPTION("Apple AOP microphones");
MODULE_LICENSE("Dual MIT/GPL");
