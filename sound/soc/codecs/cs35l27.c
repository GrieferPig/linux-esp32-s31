// SPDX-License-Identifier: GPL-2.0-only
/*
 * Cirrus Logic CS35L27 boosted class-D speaker amplifier (iPhone XR top
 * speaker).
 *
 * The register sequence is Apple's, from two drivers of iOS 17 (21H16):
 * the AP kext AppleCS35L27Amp, which drives the iPhone XR's top amp, and
 * the AOP firmware's own CS35L27 driver (CS35L27Amp.cpp, base 0x1000000),
 * which drives the bottom amp and whose assert strings name each register.
 * Where they differ, this driver follows the kext. Addresses in the
 * comments are the kext's (0xfffffff0089xxxxx, given as 0x9xxxxx) unless
 * they say AOP.
 *
 * The register map is a sibling of the CS35L41's: GLOBAL_FS 3 is 48 kHz,
 * the PLL register has the same open-loop bit, reference select and
 * frequency codes (12 MHz is 0x32), and the serial port format register
 * the same provider, inversion and format fields. Where this driver names
 * a field by that likeness rather than by Apple's code, the comment says
 * so.
 *
 * Kept out: the on-chip DSP (PAC) firmware and the IMON calibration that
 * iOS loads on revisions after A0, memory playback, and the status
 * interrupt.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#define CS35L27_DEVID			0x0000
#define CS35L27_REVID			0x0004
#define CS35L27_SW_ID			0x0010	/* OTP revision in [3:0] */
#define CS35L27_TEST_MODE		0x0060
#define CS35L27_PCM_1C08		0x1c08	/* unnamed; iOS clears bit 0 */
#define CS35L27_GLOBAL_ENABLE		0x2000
#define  CS35L27_GLOBAL_EN		BIT(0)
#define CS35L27_BLOCK_ENABLES		0x2008
#define CS35L27_OTP_TRIM_OPTIONS	0x2404
#define  CS35L27_AMP_STBY_HIZ		BIT(3)
#define CS35L27_PLL_CONFIG		0x3000
#define  CS35L27_PLL_OPEN_LOOP		BIT(11)
#define  CS35L27_PLL_REFCLK		GENMASK(10, 0)	/* FREQ [10:5], SEL [2:0] */
#define CS35L27_GLOBAL_SAMPLE_RATE	0x3004
#define CS35L27_VBST_RATIO_CTL		0x3800
#define CS35L27_CLASSG_CONFIG		0x3820
#define CS35L27_CLASSG_HDRM_CONFIG	0x3824
#define CS35L27_A0_STARTUP_1		0x3874
#define CS35L27_A0_BOOST_1		0x38a4
#define CS35L27_A0_BOOST_2		0x38cc
#define CS35L27_A0_STARTUP_2		0x38ec
#define CS35L27_A0_ECO12_27		0x38f0
#define CS35L27_AMP_ERROR_VOL_SEL	0x4000
#define CS35L27_NG_CONFIG		0x4404
#define CS35L27_AMP_SW_CONTROL		0x4800
#define CS35L27_AMP_PCM_CONTROL		0x5000
#define  CS35L27_AMP_VOL_PCM		GENMASK(10, 0)
#define CS35L27_AMP_PDM_CONTROL		0x5400
#define CS35L27_AMP_GAIN		0x5800
#define CS35L27_AMP_PDM_PCM_CFG		0x5c00
#define CS35L27_AMP_MUTE		0x5c04	/* bit 0: muted */
#define CS35L27_A0_ECO6			0x5c4c
#define CS35L27_AMP_PCM_RX_SEL		0x7000
#define  CS35L27_SRC_ASP_RX1		0x08
#define  CS35L27_SRC_VMON		0x18
#define  CS35L27_SRC_IMON		0x19
#define CS35L27_ASP_TX_SEL(n)		(0x7020 + 4 * (n))
#define CS35L27_ASP_CH_ENABLES		0x7200
#define  CS35L27_ASP_TX_EN(n)		BIT(n)
#define  CS35L27_ASP_RX1_EN		BIT(16)
#define CS35L27_ASP_CLK_CTRL		0x7208
#define CS35L27_ASP_SDOUT_CTRL		0x720c
#define CS35L27_ASP_TX_LOC(n)		(0x7210 + 4 * ((n) / 2))
#define CS35L27_ASP_RX_LOC		0x7230
#define CS35L27_ASP_TX_WIDTH		0x7250
#define CS35L27_ASP_RX_WIDTH		0x7258
#define CS35L27_SYNC_TX_RX_ENABLES	0x7400
#define CS35L27_SDOUT_PAD_CONTROL	0x7c18
#define CS35L27_MAX_REG			0x7c30

#define CS35L27_DEVID_VAL		0x0035a270
#define CS35L27_REVID_A0		0xa0

/*
 * GLOBAL_BLOCK_ENABLES: iOS's default set (0x90c52c, the same as the AOP's
 * 0x5300090d at 0x10692d4), then ClassG on (0x90dffc); the two sense blocks
 * follow the sense channels (0x912cbc, 0x912cc4).
 */
#define CS35L27_BLOCKS_DEFAULT		0x5300090d
#define CS35L27_BLOCK_CLASSG		BIT(10)
#define CS35L27_BLOCK_VMON		BIT(20)
#define CS35L27_BLOCK_IMON		BIT(21)

/*
 * The top amp's slot-config in Apple's device tree (i2c2/audio-speaker-top,
 * "10 00 70 80 ff ff ff ff", read at 0x91b554): the location of ASP RX1 and
 * of the two sense channels, VMON on TX1 and IMON on TX2. A location is an
 * 8-bit offset in the frame; that it counts bit clocks (16 = slot 1, 0x70 =
 * slot 7 and 0x80 = slot 8 of 16-bit slots) is inferred from the 250-clock
 * frame and the SoC reading sense data on slots 5 to 8.
 */
#define CS35L27_RX1_LOC_DEFAULT		0x10
#define CS35L27_VMON_LOC_DEFAULT	0x70
#define CS35L27_IMON_LOC_DEFAULT	0x80

/*
 * AMP_VOL_PCM is 11-bit two's complement in 1/8 dB, as on the CS35L41 and
 * CS35L45 (inferred). iOS writes -3 (0x7fd, 0x90f4c4 from the config's
 * 0x07fd); this driver starts at -40 dB.
 */
#define CS35L27_VOL_SAFE		(0x800 - 320)

struct cs35l27 {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *reset;
	struct clk *mclk;
	unsigned int rev;
	unsigned int width_code;	/* ASP channel width, (bits - 8) / 4 */
	unsigned int rx1_loc;
	unsigned int tx_loc[2];		/* VMON, IMON */
	bool sense;			/* drive VMON and IMON back */
};

struct cs35l27_update {
	unsigned int reg;
	unsigned int mask;
	unsigned int val;
};

/*
 * _applyEarlySiliconWorkArounds (0x915f1c) on revision A0: unlock the test
 * registers, write the fixups, lock again. ECO6 only from OTP revision 3.
 */
static const struct reg_sequence cs35l27_a0_fixups[] = {
	{ CS35L27_TEST_MODE,	0x00000055 },	/* 0x91614c */
	{ CS35L27_TEST_MODE,	0x000000aa },	/* 0x91618c */
	{ CS35L27_A0_BOOST_1,	0x00008000 },	/* 0x9161cc */
	{ CS35L27_A0_BOOST_2,	0x09625896 },	/* 0x91620c */
	{ CS35L27_A0_STARTUP_1,	0x00025683 },	/* 0x916250 */
	{ CS35L27_A0_STARTUP_2,	0x490276a9 },	/* 0x916294 */
	{ CS35L27_A0_ECO12_27,	0x00034000 },	/* 0x9162d8 */
};

static const struct reg_sequence cs35l27_a0_eco6[] = {
	{ CS35L27_A0_ECO6,	0x4a1201c8 },	/* 0x916324 */
};

static const struct reg_sequence cs35l27_test_lock[] = {
	{ CS35L27_TEST_MODE,	0x000000cc },	/* 0x916368 */
	{ CS35L27_TEST_MODE,	0x00000033 },	/* 0x9163a8 */
};

/*
 * _configureAllAmps (0x909da0) with the top amp's built-in configuration
 * (0x9075c4..0x9076f8: no override in the device tree), in iOS's order.
 * The power block writes, the volume, the ASP widths and locations and
 * the PLL are done by the caller.
 */
static const struct cs35l27_update cs35l27_cfg_pre_blocks[] = {
	/* _applyPowerUpWorkArounds: hi-Z output in standby */
	{ CS35L27_OTP_TRIM_OPTIONS, CS35L27_AMP_STBY_HIZ, CS35L27_AMP_STBY_HIZ },
};

static const struct cs35l27_update cs35l27_cfg_boost[] = {
	/* _configureSwitchingControl: config 0x42 = 0 */
	{ CS35L27_AMP_SW_CONTROL, 0xffffffff, 0x00000000 },		/* 0x90cf18 */
	/* _configureClassG from the class-G bytes 0a 09 00 07 */
	{ CS35L27_CLASSG_CONFIG, 0x0000ff3f, 0x0000a907 },		/* 0x90e7d0 */
	{ CS35L27_CLASSG_HDRM_CONFIG, 0x3f3f3f3f, 0x11070f0a },	/* 0x90e820 */
};

static const struct cs35l27_update cs35l27_cfg_post_classg[] = {
	/* _configureBoostConverter; BST_IVP_LIM and 0x3808 not set here */
	{ CS35L27_VBST_RATIO_CTL, 0x130, 0x110 },			/* 0x90e048 */
	/* _configureNoiseGateControls */
	{ CS35L27_NG_CONFIG, 0x20000, 0x20000 },			/* 0x90db7c */
	/* _configureMDSyncControls: config 0x0d low nibble 0xc */
	{ CS35L27_SYNC_TX_RX_ENABLES, 0x300, 0x300 },			/* 0x90d464 */
	{ CS35L27_AMP_ERROR_VOL_SEL, 0x1, 0x1 },			/* 0x90d4b4 */
	/* _updateSampleRate: 48 kHz only */
	{ CS35L27_GLOBAL_SAMPLE_RATE, 0x1f, 0x3 },			/* 0x90ef9c */
	/* _selectAudioInputMode(PCM) */
	{ CS35L27_VBST_RATIO_CTL, 0x30, 0x10 },				/* 0x9103cc */
	{ CS35L27_AMP_PDM_PCM_CFG, 0x1, 0x0 },				/* 0x910414 */
};

static const struct cs35l27_update cs35l27_cfg_pcm[] = {
	/* _configurePcmAndPdmControls, rest */
	{ CS35L27_AMP_PDM_CONTROL, 0x1177ff, 0x1007e8 },		/* 0x90f578 */
	{ CS35L27_AMP_GAIN, 0x1f1f, 0x0f03 },				/* 0x90f5d4 */
	{ CS35L27_PCM_1C08, 0x1, 0x0 },					/* 0x90f624 */
	/* _configureASPBus */
	{ CS35L27_AMP_PDM_PCM_CFG, 0x1, 0x0 },				/* 0x910afc */
	/*
	 * Consumer of bit clock and frame, format 4, bit clock inverted:
	 * in CS35L41 terms (inferred) TDM 1.5 with SCLK_INV.
	 */
	{ CS35L27_ASP_CLK_CTRL, 0x751, 0x440 },				/* 0x910b50 */
};

static const struct cs35l27_update cs35l27_cfg_asp_tail[] = {
	/* _selectSpeakerInputSource(ASP_RX1), after the RX1 enable */
	{ CS35L27_AMP_PCM_RX_SEL, 0x7f, CS35L27_SRC_ASP_RX1 },		/* 0x911868 */
	/* SDOUT drive strength, the default 4 */
	{ CS35L27_SDOUT_PAD_CONTROL, 0x6, 0x4 },			/* 0x910d6c */
	/* SDOUT hi-Z outside the driven slots */
	{ CS35L27_ASP_SDOUT_CTRL, 0x3, 0x3 },				/* 0x910dbc */
};

static int cs35l27_apply(struct cs35l27 *cs, const struct cs35l27_update *u,
			 unsigned int n)
{
	unsigned int i;
	int ret;

	for (i = 0; i < n; i++) {
		ret = regmap_update_bits(cs->regmap, u[i].reg, u[i].mask, u[i].val);
		if (ret)
			return ret;
	}
	return 0;
}

static unsigned int cs35l27_blocks(struct cs35l27 *cs)
{
	unsigned int blocks = CS35L27_BLOCKS_DEFAULT | CS35L27_BLOCK_CLASSG;

	if (cs->sense)
		blocks |= CS35L27_BLOCK_VMON | CS35L27_BLOCK_IMON;
	return blocks;
}

/*
 * _configureInputRefClock(MCLK, 12 MHz) (0x913480): open the loop, select
 * MCLK (5) at 12 MHz (0x32 << 5), close the loop.
 */
static int cs35l27_pll(struct cs35l27 *cs)
{
	struct regmap *map = cs->regmap;
	int ret;

	ret = regmap_update_bits(map, CS35L27_PLL_CONFIG, CS35L27_PLL_OPEN_LOOP,
				 CS35L27_PLL_OPEN_LOOP);
	if (ret)
		return ret;
	ret = regmap_update_bits(map, CS35L27_PLL_CONFIG, 0x7e7, 0x645);
	if (ret)
		return ret;
	return regmap_update_bits(map, CS35L27_PLL_CONFIG, CS35L27_PLL_OPEN_LOOP, 0);
}

/* The ASP channel widths, 3 bits per channel (0x9045ec). */
static int cs35l27_set_widths(struct cs35l27 *cs)
{
	unsigned int tx = 0, i;
	int ret;

	for (i = 0; i < 6; i++)
		tx |= cs->width_code << (4 * i);
	ret = regmap_update_bits(cs->regmap, CS35L27_ASP_TX_WIDTH, 0x777777, tx);
	if (ret)
		return ret;
	return regmap_update_bits(cs->regmap, CS35L27_ASP_RX_WIDTH, 0x77,
				  cs->width_code * 0x11);
}

static int cs35l27_configure(struct cs35l27 *cs)
{
	struct regmap *map = cs->regmap;
	unsigned int otp;
	int ret;

	/* _applyEarlySiliconWorkArounds */
	if (cs->rev == CS35L27_REVID_A0) {
		ret = regmap_read(map, CS35L27_SW_ID, &otp);
		if (ret)
			return ret;
		ret = regmap_multi_reg_write(map, cs35l27_a0_fixups,
					     ARRAY_SIZE(cs35l27_a0_fixups));
		if (!ret && (otp & 0xf) >= 3)
			ret = regmap_multi_reg_write(map, cs35l27_a0_eco6,
						     ARRAY_SIZE(cs35l27_a0_eco6));
		if (!ret)
			ret = regmap_multi_reg_write(map, cs35l27_test_lock,
						     ARRAY_SIZE(cs35l27_test_lock));
		if (ret)
			return ret;
	}

	ret = cs35l27_apply(cs, cs35l27_cfg_pre_blocks,
			    ARRAY_SIZE(cs35l27_cfg_pre_blocks));
	if (ret)
		return ret;
	/* _configureDefaultPowerBlockEnables, applied at once (0x90cd44) */
	ret = regmap_write(map, CS35L27_BLOCK_ENABLES, CS35L27_BLOCKS_DEFAULT);
	if (ret)
		return ret;
	ret = cs35l27_apply(cs, cs35l27_cfg_boost, ARRAY_SIZE(cs35l27_cfg_boost));
	if (ret)
		return ret;
	/* _enablePowerBlock(ClassG, on, apply) in _configureBoostConverter */
	ret = regmap_write(map, CS35L27_BLOCK_ENABLES,
			   CS35L27_BLOCKS_DEFAULT | CS35L27_BLOCK_CLASSG);
	if (ret)
		return ret;
	ret = cs35l27_apply(cs, cs35l27_cfg_post_classg,
			    ARRAY_SIZE(cs35l27_cfg_post_classg));
	if (ret)
		return ret;
	/*
	 * AMP_PCM_CONTROL (0x90f514): iOS writes 0x1007fd under 0x1177ff,
	 * [20] from the config; the volume starts low here instead.
	 */
	ret = regmap_update_bits(map, CS35L27_AMP_PCM_CONTROL, 0x1177ff,
				 0x100000 | CS35L27_VOL_SAFE);
	if (ret)
		return ret;
	ret = cs35l27_apply(cs, cs35l27_cfg_pcm, ARRAY_SIZE(cs35l27_cfg_pcm));
	if (ret)
		return ret;
	ret = cs35l27_set_widths(cs);					/* 0x910c14, 0x910cd0 */
	if (ret)
		return ret;
	/* _enableSpeakerInputSource(ASP_RX1, on) (0x911e0c) */
	ret = regmap_update_bits(map, CS35L27_ASP_RX_LOC, 0xff, cs->rx1_loc);
	if (ret)
		return ret;
	ret = regmap_update_bits(map, CS35L27_ASP_CH_ENABLES, CS35L27_ASP_RX1_EN,
				 CS35L27_ASP_RX1_EN);			/* 0x9122a0 */
	if (ret)
		return ret;
	ret = cs35l27_apply(cs, cs35l27_cfg_asp_tail,
			    ARRAY_SIZE(cs35l27_cfg_asp_tail));
	if (ret)
		return ret;
	return cs35l27_pll(cs);
}

/*
 * _enableAmpInputMonitoring (0x912a5c): VMON on TX1 and IMON on TX2, each
 * a source select, a location and a channel enable; the matching blocks go
 * in with the next GLOBAL_BLOCK_ENABLES write.
 */
static int cs35l27_sense(struct cs35l27 *cs, bool on)
{
	static const unsigned int src[2] = { CS35L27_SRC_VMON, CS35L27_SRC_IMON };
	struct regmap *map = cs->regmap;
	unsigned int i, shift;
	int ret;

	for (i = 0; i < 2; i++) {
		if (on) {
			shift = 16 * (i & 1);
			ret = regmap_update_bits(map, CS35L27_ASP_TX_SEL(i),
						 0x7f, src[i]);
			if (!ret)
				ret = regmap_update_bits(map, CS35L27_ASP_TX_LOC(i),
							 0xff << shift,
							 cs->tx_loc[i] << shift);
			if (ret)
				return ret;
		}
		ret = regmap_update_bits(map, CS35L27_ASP_CH_ENABLES,
					 CS35L27_ASP_TX_EN(i),
					 on ? CS35L27_ASP_TX_EN(i) : 0);
		if (ret)
			return ret;
	}
	return 0;
}

/*
 * _enableDevice (0x914efc): the power blocks, then GLOBAL_EN, then 1 ms;
 * off: GLOBAL_EN clear, then 5 ms. The PLL sequence is run again first:
 * iOS runs it once at configuration, but here MCLK only runs from now on.
 */
static int cs35l27_power_on(struct cs35l27 *cs)
{
	struct regmap *map = cs->regmap;
	int ret;

	ret = cs35l27_pll(cs);
	if (ret)
		return ret;
	if (cs->sense) {
		ret = cs35l27_sense(cs, true);
		if (ret)
			return ret;
	}
	ret = regmap_write(map, CS35L27_BLOCK_ENABLES, cs35l27_blocks(cs));
	if (ret)
		return ret;
	ret = regmap_update_bits(map, CS35L27_GLOBAL_ENABLE, CS35L27_GLOBAL_EN,
				 CS35L27_GLOBAL_EN);
	usleep_range(1000, 1100);
	return ret;
}

static void cs35l27_power_off(struct cs35l27 *cs)
{
	regmap_update_bits(cs->regmap, CS35L27_GLOBAL_ENABLE, CS35L27_GLOBAL_EN, 0);
	usleep_range(5000, 5100);
	if (cs->sense)
		cs35l27_sense(cs, false);
}

static int cs35l27_amp_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct cs35l27 *cs = snd_soc_component_get_drvdata(component);
	int ret;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		ret = clk_prepare_enable(cs->mclk);
		if (ret)
			return ret;
		ret = cs35l27_power_on(cs);
		if (ret) {
			cs35l27_power_off(cs);
			clk_disable_unprepare(cs->mclk);
		}
		return ret;
	case SND_SOC_DAPM_POST_PMD:
		cs35l27_power_off(cs);
		clk_disable_unprepare(cs->mclk);
		return 0;
	}
	return 0;
}

/*
 * -102.25 dB up to 0 dB in 1/4 dB steps (bit 0, 1/8 dB, left alone, as
 * cs35l45 does). The amp could go above 0 dB, but without speaker
 * protection 0 dB is the top.
 */
static const DECLARE_TLV_DB_SCALE(cs35l27_vol_tlv, -10225, 25, 0);

static const struct snd_kcontrol_new cs35l27_controls[] = {
	SOC_SINGLE_S_TLV("Speaker Volume", CS35L27_AMP_PCM_CONTROL, 1,
			 -409, 0, 9, 0, cs35l27_vol_tlv),
	/* _muteOutput (0x912634): AMP_MUTE bit 0 set mutes */
	SOC_SINGLE("Speaker Switch", CS35L27_AMP_MUTE, 0, 1, 1),
};

static const struct snd_soc_dapm_widget cs35l27_widgets[] = {
	SND_SOC_DAPM_AIF_IN("ASPRX1", "Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_OUT_DRV_E("AMP", SND_SOC_NOPM, 0, 0, NULL, 0,
			       cs35l27_amp_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("SPK"),
};

static const struct snd_soc_dapm_route cs35l27_routes[] = {
	{ "AMP", NULL, "ASPRX1" },
	{ "SPK", NULL, "AMP" },
};

static int cs35l27_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct cs35l27 *cs = snd_soc_component_get_drvdata(dai->component);
	int width = params_width(params);

	/* iOS takes 48 kHz only (_updateSampleRate, 0x90ef68) */
	if (params_rate(params) != 48000)
		return -EINVAL;
	/* (width - 8) / 4, for 8 to 24 bits in steps of 4 (0x9045ec) */
	if (width < 8 || width > 24 || width % 4)
		return -EINVAL;
	cs->width_code = (width - 8) / 4;
	return cs35l27_set_widths(cs);
}

/*
 * The slots of the amp's own frame: RX1 plays the first slot of rx_mask,
 * VMON and IMON go to the first two of tx_mask (none: no sense data).
 */
static int cs35l27_set_tdm_slot(struct snd_soc_dai *dai, unsigned int tx_mask,
				unsigned int rx_mask, int slots, int slot_width)
{
	struct cs35l27 *cs = snd_soc_component_get_drvdata(dai->component);
	unsigned int loc[2] = { 0, 0 }, i;

	if (!rx_mask || slot_width <= 0 || (__ffs(rx_mask) + 1) * slot_width > 0x100)
		return -EINVAL;
	if (tx_mask && hweight32(tx_mask) < 2)
		return -EINVAL;
	for (i = 0; i < 2 && tx_mask; i++) {
		loc[i] = __ffs(tx_mask) * slot_width;
		if (loc[i] + slot_width > 0x100)
			return -EINVAL;
		tx_mask &= tx_mask - 1;
	}

	cs->rx1_loc = __ffs(rx_mask) * slot_width;
	cs->sense = i == 2;
	if (cs->sense) {
		cs->tx_loc[0] = loc[0];
		cs->tx_loc[1] = loc[1];
	}
	return regmap_update_bits(cs->regmap, CS35L27_ASP_RX_LOC, 0xff,
				  cs->rx1_loc);
}

/*
 * iOS's link only: the SoC drives bit clock and frame, ASP_CLK_CTRL 0x440.
 * That is DSP_A with normal clocks in the S8000 MCA's terms (inferred).
 */
static int cs35l27_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBC_CFC ||
	    (fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_DSP_A ||
	    (fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_NB_NF)
		return -EINVAL;
	return 0;
}

static const struct snd_soc_dai_ops cs35l27_dai_ops = {
	.set_fmt = cs35l27_set_fmt,
	.hw_params = cs35l27_hw_params,
	.set_tdm_slot = cs35l27_set_tdm_slot,
};

static struct snd_soc_dai_driver cs35l27_dai = {
	.name = "cs35l27",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE,
	},
	.ops = &cs35l27_dai_ops,
};

static const struct snd_soc_component_driver cs35l27_component = {
	.controls = cs35l27_controls,
	.num_controls = ARRAY_SIZE(cs35l27_controls),
	.dapm_widgets = cs35l27_widgets,
	.num_dapm_widgets = ARRAY_SIZE(cs35l27_widgets),
	.dapm_routes = cs35l27_routes,
	.num_dapm_routes = ARRAY_SIZE(cs35l27_routes),
	.use_pmdown_time = 1,
	.endianness = 1,
};

/* 32-bit big-endian register addresses and values (AOP _readMRegs 0x106afc4) */
static const struct regmap_config cs35l27_regmap = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = CS35L27_MAX_REG,
	.cache_type = REGCACHE_NONE,
};

static int cs35l27_i2c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct cs35l27 *cs;
	unsigned int devid;
	int ret;

	cs = devm_kzalloc(dev, sizeof(*cs), GFP_KERNEL);
	if (!cs)
		return -ENOMEM;
	cs->dev = dev;
	cs->width_code = 2;	/* 16 bits */
	cs->rx1_loc = CS35L27_RX1_LOC_DEFAULT;
	cs->tx_loc[0] = CS35L27_VMON_LOC_DEFAULT;
	cs->tx_loc[1] = CS35L27_IMON_LOC_DEFAULT;
	cs->sense = true;
	i2c_set_clientdata(client, cs);

	cs->regmap = devm_regmap_init_i2c(client, &cs35l27_regmap);
	if (IS_ERR(cs->regmap))
		return PTR_ERR(cs->regmap);

	cs->mclk = devm_clk_get_optional(dev, "mclk");
	if (IS_ERR(cs->mclk))
		return dev_err_probe(dev, PTR_ERR(cs->mclk), "MCLK\n");

	/*
	 * Held in reset for 2 ms, then 2 ms to come up: the CS35L41's times
	 * (inferred; iOS resets through its platform function).
	 */
	cs->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(cs->reset))
		return dev_err_probe(dev, PTR_ERR(cs->reset), "reset GPIO\n");
	if (cs->reset) {
		usleep_range(2000, 2100);
		gpiod_set_value_cansleep(cs->reset, 0);
		usleep_range(2000, 2100);
	}

	ret = regmap_read(cs->regmap, CS35L27_DEVID, &devid);
	if (ret)
		return dev_err_probe(dev, ret, "no answer\n");
	/* the kext's Ping (0x907950) */
	if (devid != CS35L27_DEVID_VAL)
		return dev_err_probe(dev, -ENODEV, "device ID %06x, not a CS35L27\n",
				     devid);
	ret = regmap_read(cs->regmap, CS35L27_REVID, &cs->rev);
	if (ret)
		return ret;
	dev_info(dev, "CS35L27 revision %02x\n", cs->rev);

	ret = cs35l27_configure(cs);
	if (ret)
		return dev_err_probe(dev, ret, "configuration failed\n");

	return devm_snd_soc_register_component(dev, &cs35l27_component,
					       &cs35l27_dai, 1);
}

static void cs35l27_i2c_remove(struct i2c_client *client)
{
	struct cs35l27 *cs = i2c_get_clientdata(client);

	gpiod_set_value_cansleep(cs->reset, 1);
}

static const struct of_device_id cs35l27_of_match[] = {
	{ .compatible = "cirrus,cs35l27" },
	{ }
};
MODULE_DEVICE_TABLE(of, cs35l27_of_match);

static const struct i2c_device_id cs35l27_id[] = {
	{ "cs35l27" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, cs35l27_id);

static struct i2c_driver cs35l27_i2c_driver = {
	.driver = {
		.name = "cs35l27",
		.of_match_table = cs35l27_of_match,
	},
	.id_table = cs35l27_id,
	.probe = cs35l27_i2c_probe,
	.remove = cs35l27_i2c_remove,
};
module_i2c_driver(cs35l27_i2c_driver);

MODULE_DESCRIPTION("Cirrus Logic CS35L27 speaker amplifier driver");
MODULE_LICENSE("GPL");
