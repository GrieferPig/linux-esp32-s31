// SPDX-License-Identifier: GPL-2.0-only
/*
 * Maxim MAX98728 smart speaker amplifier driver (Apple A12 iPads, e.g. J217).
 *
 * Register map and initialization sequence derived from AppleMAX98728Amp
 * (iPadOS 17.7, 21H16 kernelcache.release.ipad11) and J217 device tree.
 * Wire format: 16-bit big-endian register address, 8-bit register value.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

/* Core / control registers (16-bit BE address) */
#define MAX98728_REG_SW_RESET		0x0501
#define MAX98728_REG_GLOBAL_EN		0x0500
#define MAX98728_REG_SPK_OUT_EN		0x0039
#define MAX98728_SPK_OUT_ENABLE		0x81

#define MAX98728_REG_DIG_VOL		0x003a
#define MAX98728_REG_VOL_CTRL		0x003b

/* PCM / TDM registers */
#define MAX98728_REG_RX_SLOT_EN		0x0018
#define MAX98728_REG_RX_SLOT_HI		0x0019
#define MAX98728_REG_DOUT_CTRL1		0x001a
#define MAX98728_REG_DOUT_CTRL2		0x001b
#define MAX98728_REG_DOUT_CTRL3		0x001c
#define MAX98728_REG_DOUT_CTRL4		0x001d
#define MAX98728_REG_DOUT_CTRL5		0x001e
#define MAX98728_REG_DOUT_CTRL6		0x001f

#define MAX98728_REG_PCM_MODE		0x0023
#define MAX98728_REG_PCM_CLK_SETUP	0x0024
#define MAX98728_REG_PCM_BCLK_SETUP	0x0025
#define MAX98728_REG_PCM_SR1		0x0026
#define MAX98728_REG_PCM_SR2		0x0027
#define MAX98728_REG_RX_SLOT_SEL	0x0028

/* Protection & speaker-config registers */
#define MAX98728_REG_SPK_2A		0x002a
#define MAX98728_REG_SPK_2C		0x002c
#define MAX98728_REG_SPK_2D		0x002d
#define MAX98728_REG_SPK_2E		0x002e
#define MAX98728_REG_SPK_2F		0x002f
#define MAX98728_REG_SPK_30		0x0030
#define MAX98728_REG_SPK_31		0x0031
#define MAX98728_REG_SPK_36		0x0036
#define MAX98728_REG_SPK_37		0x0037
#define MAX98728_REG_SPK_3C		0x003c
#define MAX98728_REG_SPK_3E		0x003e

/* Path-config registers */
#define MAX98728_REG_PATH_3F		0x003f
#define MAX98728_REG_PATH_41		0x0041
#define MAX98728_REG_PATH_42		0x0042
#define MAX98728_REG_PATH_43		0x0043
#define MAX98728_REG_PATH_44		0x0044
#define MAX98728_REG_PATH_47		0x0047
#define MAX98728_REG_PATH_48		0x0048
#define MAX98728_REG_PATH_11		0x0011
#define MAX98728_REG_PATH_73		0x0073
#define MAX98728_REG_PATH_79		0x0079
#define MAX98728_REG_PATH_7C		0x007c

/* BDE (Brownout/Excursion protection) registers */
#define MAX98728_REG_BDE_52		0x0052
#define MAX98728_REG_BDE_55		0x0055
#define MAX98728_REG_BDE_6F		0x006f

#define MAX98728_TDM_CFG_LEN		12
#define MAX98728_PATH_CFG_LEN		16
#define MAX98728_BDE_CFG_LEN		32
#define MAX98728_SPK_CFG_LEN		20

/* Moderate safe attenuation default (~ -12 dB if 0.5 dB/step) */
#define MAX98728_DEFAULT_VOL_ATTEN	0x18

struct max98728_priv {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *reset_gpio;
	u8 tdm_cfg[MAX98728_TDM_CFG_LEN];
	u8 path_cfg[MAX98728_PATH_CFG_LEN];
	u8 bde_cfg[MAX98728_BDE_CFG_LEN];
	u8 spk_cfg[MAX98728_SPK_CFG_LEN];
	bool has_tdm_cfg;
	bool has_path_cfg;
	bool has_bde_cfg;
	bool has_spk_cfg;
	u32 rx_slot;
	unsigned int dig_vol;
	unsigned int sample_rate;
};

static const struct regmap_config max98728_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = 0x05ff,
	.cache_type = REGCACHE_NONE,
};

static int max98728_sr_to_code(unsigned int rate)
{
	switch (rate) {
	case 8000:
		return 0;
	case 11025:
		return 1;
	case 12000:
		return 2;
	case 16000:
		return 3;
	case 22050:
		return 4;
	case 24000:
		return 5;
	case 32000:
		return 6;
	case 44100:
		return 7;
	case 48000:
		return 8;
	default:
		return -EINVAL;
	}
}

static int max98728_set_sample_rate(struct max98728_priv *max, unsigned int rate)
{
	int code = max98728_sr_to_code(rate);
	int ret;

	if (code < 0)
		return code;

	ret = regmap_update_bits(max->regmap, MAX98728_REG_PCM_SR1, 0x0f, code);
	if (ret)
		return ret;
	ret = regmap_write(max->regmap, MAX98728_REG_PCM_SR2,
			   ((u8)code << 4) | (u8)code);
	if (ret)
		return ret;

	max->sample_rate = rate;
	return 0;
}

static int max98728_set_rx_slot(struct max98728_priv *max, unsigned int slot)
{
	u8 mask = slot < 8 ? BIT(slot) : 0;
	int ret;

	if (slot >= 16)
		return -EINVAL;

	ret = regmap_write(max->regmap, MAX98728_REG_RX_SLOT_EN, mask);
	if (ret)
		return ret;
	ret = regmap_write(max->regmap, MAX98728_REG_RX_SLOT_HI,
			   slot >= 8 ? BIT(slot - 8) : 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(max->regmap, MAX98728_REG_RX_SLOT_SEL,
				 0xcf, slot & 0x0f);
	if (ret)
		return ret;

	max->rx_slot = slot;
	return 0;
}

static int max98728_hw_init(struct max98728_priv *max)
{
	unsigned int i;
	u8 val;
	int ret;

	/* Software reset */
	ret = regmap_write(max->regmap, MAX98728_REG_SW_RESET, 0x01);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	/* Keep global enable & speaker output disabled during configuration */
	ret = regmap_write(max->regmap, MAX98728_REG_GLOBAL_EN, 0x00);
	if (ret)
		return ret;
	ret = regmap_write(max->regmap, MAX98728_REG_SPK_OUT_EN, 0x00);
	if (ret)
		return ret;

	/* TDM / PCM mode registers from apple,tdm-config */
	if (max->has_tdm_cfg) {
		const u8 *b = max->tdm_cfg;

		val = ((b[1] << 6) | ((b[0] & 0x07) << 3) |
		       ((b[2] & 0x01) << 2) | ((b[3] & 0x01) << 1)) & 0xfe;
		ret = regmap_write(max->regmap, MAX98728_REG_PCM_MODE, val);
		if (ret)
			return ret;

		val = (b[4] & 0x03) | ((b[6] & 0x0f) << 2) | ((b[5] & 0x01) << 6);
		ret = regmap_write(max->regmap, MAX98728_REG_PCM_CLK_SETUP, val);
		if (ret)
			return ret;

		val = (u8)((b[7] << 4) | (b[7] & 0x0f));
		ret = regmap_write(max->regmap, MAX98728_REG_PCM_BCLK_SETUP, val);
		if (ret)
			return ret;
	}

	/* Set safe initial (or saved across suspend) volume attenuation */
	ret = regmap_write(max->regmap, MAX98728_REG_DIG_VOL, max->dig_vol);
	if (ret)
		return ret;
	ret = regmap_update_bits(max->regmap, MAX98728_REG_VOL_CTRL, 0x07, 0x01);
	if (ret)
		return ret;

	/* RX slot selection */
	ret = max98728_set_rx_slot(max, max->rx_slot);
	if (ret)
		return ret;

	/* IV-sense DOUT disabled / Hi-Z */
	ret = regmap_write(max->regmap, MAX98728_REG_DOUT_CTRL1, 0x00) ?:
	      regmap_write(max->regmap, MAX98728_REG_DOUT_CTRL2, 0xff) ?:
	      regmap_write(max->regmap, MAX98728_REG_DOUT_CTRL3, 0x00) ?:
	      regmap_write(max->regmap, MAX98728_REG_DOUT_CTRL4, 0x00) ?:
	      regmap_write(max->regmap, MAX98728_REG_DOUT_CTRL5, 0x00) ?:
	      regmap_write(max->regmap, MAX98728_REG_DOUT_CTRL6, 0x00);
	if (ret)
		return ret;

	/* Path configuration */
	if (max->has_path_cfg) {
		const u8 *p = max->path_cfg;

		ret = regmap_update_bits(max->regmap, MAX98728_REG_PATH_3F,
					 0x1f, p[0]);
		if (ret)
			return ret;
		ret = regmap_write(max->regmap, MAX98728_REG_PATH_41, 0x40);
		if (ret)
			return ret;
		for (i = 0; i < 3; i++) {
			ret = regmap_write(max->regmap, MAX98728_REG_PATH_79 + i,
					   p[1 + i]);
			if (ret)
				return ret;
		}
		for (i = 0; i < 5; i++) {
			ret = regmap_write(max->regmap, MAX98728_REG_PATH_73 + i,
					   p[4 + i]);
			if (ret)
				return ret;
		}
		ret = regmap_write(max->regmap, MAX98728_REG_PATH_43, 0x00) ?:
		      regmap_write(max->regmap, MAX98728_REG_PATH_44, 0x17) ?:
		      regmap_write(max->regmap, MAX98728_REG_PATH_47, 0x09) ?:
		      regmap_write(max->regmap, MAX98728_REG_PATH_48, 0x0b) ?:
		      regmap_write(max->regmap, MAX98728_REG_PATH_42, 0x05) ?:
		      regmap_write(max->regmap, MAX98728_REG_PATH_11, 0x03) ?:
		      regmap_write(max->regmap, MAX98728_REG_SPK_3C, p[10]);
		if (ret)
			return ret;
		for (i = 0; i < 4; i++) {
			ret = regmap_write(max->regmap, MAX98728_REG_PATH_7C + i,
					   p[11 + i]);
			if (ret)
				return ret;
		}
		ret = regmap_update_bits(max->regmap, MAX98728_REG_SPK_36,
					 0x7f, p[9]);
		if (ret)
			return ret;
	}

	/* BDE protection parameters */
	if (max->has_bde_cfg) {
		const u8 *bde = max->bde_cfg;

		ret = regmap_write(max->regmap, MAX98728_REG_BDE_52, bde[0]);
		if (ret)
			return ret;
		for (i = 0; i < 25; i++) {
			ret = regmap_write(max->regmap, MAX98728_REG_BDE_55 + i,
					   bde[1 + i]);
			if (ret)
				return ret;
		}
		for (i = 0; i < 4; i++) {
			ret = regmap_write(max->regmap, MAX98728_REG_BDE_6F + i,
					   bde[26 + i]);
			if (ret)
				return ret;
		}
	}

	/* Speaker protection parameters */
	if (max->has_spk_cfg) {
		const u8 *s = max->spk_cfg;

		ret = regmap_write(max->regmap, MAX98728_REG_SPK_3E, s[0]) ?:
		      regmap_write(max->regmap, MAX98728_REG_SPK_37, s[9]) ?:
		      regmap_write(max->regmap, MAX98728_REG_SPK_2A, s[13]) ?:
		      regmap_write(max->regmap, MAX98728_REG_SPK_2C, s[14]) ?:
		      regmap_write(max->regmap, MAX98728_REG_SPK_2D, s[17]) ?:
		      regmap_write(max->regmap, MAX98728_REG_SPK_2E, s[15]) ?:
		      regmap_write(max->regmap, MAX98728_REG_SPK_31, s[16]) ?:
		      regmap_write(max->regmap, MAX98728_REG_SPK_2F, s[14]) ?:
		      regmap_write(max->regmap, MAX98728_REG_SPK_30, s[17]);
		if (ret)
			return ret;
	}

	return max98728_set_sample_rate(max, 48000);
}

static const DECLARE_TLV_DB_SCALE(max98728_dig_tlv, -6350, 50, 0);

static const struct snd_kcontrol_new max98728_snd_controls[] = {
	SOC_SINGLE_TLV("Speaker Volume", MAX98728_REG_DIG_VOL, 0, 0x7f, 1,
		       max98728_dig_tlv),
};

static const struct snd_soc_dapm_widget max98728_dapm_widgets[] = {
	SND_SOC_DAPM_DAC("DAC", "Playback", SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_OUTPUT("SPK"),
};

static const struct snd_soc_dapm_route max98728_dapm_routes[] = {
	{ "SPK", NULL, "DAC" },
};

static int max98728_hw_params(struct snd_pcm_substream *substream,
			      struct snd_pcm_hw_params *params,
			      struct snd_soc_dai *dai)
{
	struct max98728_priv *max = snd_soc_component_get_drvdata(dai->component);

	return max98728_set_sample_rate(max, params_rate(params));
}

static int max98728_set_tdm_slot(struct snd_soc_dai *dai,
				 unsigned int tx_mask, unsigned int rx_mask,
				 int slots, int slot_width)
{
	struct max98728_priv *max = snd_soc_component_get_drvdata(dai->component);

	/*
	 * If a board has separate left/right amps on one BE, each node sets
	 * apple,rx-slot in DT; only override from rx_mask when a single slot
	 * is requested.
	 */
	if (hweight32(rx_mask) == 1)
		return max98728_set_rx_slot(max, __ffs(rx_mask));

	return max98728_set_rx_slot(max, max->rx_slot);
}

static int max98728_mute_stream(struct snd_soc_dai *dai, int mute, int stream)
{
	struct max98728_priv *max = snd_soc_component_get_drvdata(dai->component);
	int ret;

	if (stream != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;

	if (!mute) {
		ret = regmap_write(max->regmap, MAX98728_REG_SPK_OUT_EN,
				   MAX98728_SPK_OUT_ENABLE);
		if (ret)
			return ret;
		usleep_range(1000, 2000);
		ret = regmap_write(max->regmap, MAX98728_REG_GLOBAL_EN, 0x01);
		usleep_range(1000, 2000);
		return ret;
	}

	ret = regmap_write(max->regmap, MAX98728_REG_SPK_OUT_EN, 0x00);
	usleep_range(1000, 2000);
	if (ret)
		return ret;
	ret = regmap_write(max->regmap, MAX98728_REG_GLOBAL_EN, 0x00);
	usleep_range(1000, 2000);
	return ret;
}

static const struct snd_soc_dai_ops max98728_dai_ops = {
	.hw_params = max98728_hw_params,
	.set_tdm_slot = max98728_set_tdm_slot,
	.mute_stream = max98728_mute_stream,
};

#define MAX98728_RATES (SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_11025 | \
			SNDRV_PCM_RATE_12000 | SNDRV_PCM_RATE_16000 | \
			SNDRV_PCM_RATE_22050 | SNDRV_PCM_RATE_24000 | \
			SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 | \
			SNDRV_PCM_RATE_48000)

/* J217 configures 16-bit TDM slots and hw_params does not change word size. */
#define MAX98728_FORMATS SNDRV_PCM_FMTBIT_S16_LE

static struct snd_soc_dai_driver max98728_dai = {
	.name = "max98728-aif1",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 1,
		.channels_max = 2,
		.rates = MAX98728_RATES,
		.formats = MAX98728_FORMATS,
	},
	.ops = &max98728_dai_ops,
};

static const struct snd_soc_component_driver max98728_component_driver = {
	.controls = max98728_snd_controls,
	.num_controls = ARRAY_SIZE(max98728_snd_controls),
	.dapm_widgets = max98728_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(max98728_dapm_widgets),
	.dapm_routes = max98728_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(max98728_dapm_routes),
	.idle_bias_on = 1,
	.use_pmdown_time = 1,
	.endianness = 1,
};

static void max98728_read_dt_bytes(struct device *dev, const char *prop,
				   u8 *buf, size_t len, bool *present)
{
	int ret;

	ret = device_property_read_u8_array(dev, prop, buf, len);
	if (!ret) {
		*present = true;
		return;
	}
	if (ret != -EINVAL)
		dev_warn(dev, "ignoring invalid %s (%d)\n", prop, ret);
}

static int max98728_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct max98728_priv *max;
	int ret;

	max = devm_kzalloc(dev, sizeof(*max), GFP_KERNEL);
	if (!max)
		return -ENOMEM;

	max->dev = dev;
	max->dig_vol = MAX98728_DEFAULT_VOL_ATTEN;
	i2c_set_clientdata(i2c, max);

	max->regmap = devm_regmap_init_i2c(i2c, &max98728_regmap_config);
	if (IS_ERR(max->regmap))
		return dev_err_probe(dev, PTR_ERR(max->regmap),
				     "failed to init regmap\n");

	max->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						  GPIOD_OUT_LOW |
						  GPIOD_FLAGS_BIT_NONEXCLUSIVE);
	if (IS_ERR(max->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(max->reset_gpio),
				     "failed to get reset GPIO\n");
	if (max->reset_gpio) {
		/* Pulse reset and release to run */
		gpiod_set_value_cansleep(max->reset_gpio, 1);
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(max->reset_gpio, 0);
		usleep_range(5000, 6000);
	}

	device_property_read_u32(dev, "apple,rx-slot", &max->rx_slot);
	max98728_read_dt_bytes(dev, "apple,tdm-config", max->tdm_cfg,
			       sizeof(max->tdm_cfg), &max->has_tdm_cfg);
	max98728_read_dt_bytes(dev, "apple,path-config", max->path_cfg,
			       sizeof(max->path_cfg), &max->has_path_cfg);
	max98728_read_dt_bytes(dev, "apple,bde-config", max->bde_cfg,
			       sizeof(max->bde_cfg), &max->has_bde_cfg);
	max98728_read_dt_bytes(dev, "apple,speaker-config", max->spk_cfg,
			       sizeof(max->spk_cfg), &max->has_spk_cfg);

	ret = max98728_hw_init(max);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize MAX98728\n");

	return devm_snd_soc_register_component(dev, &max98728_component_driver,
					       &max98728_dai, 1);
}

static int max98728_suspend(struct device *dev)
{
	struct max98728_priv *max = dev_get_drvdata(dev);
	unsigned int vol;

	if (!regmap_read(max->regmap, MAX98728_REG_DIG_VOL, &vol))
		max->dig_vol = vol;
	regmap_write(max->regmap, MAX98728_REG_SPK_OUT_EN, 0x00);
	regmap_write(max->regmap, MAX98728_REG_GLOBAL_EN, 0x00);
	return 0;
}

static int max98728_resume(struct device *dev)
{
	struct max98728_priv *max = dev_get_drvdata(dev);

	return max98728_hw_init(max);
}

static DEFINE_SIMPLE_DEV_PM_OPS(max98728_pm_ops, max98728_suspend, max98728_resume);

static const struct of_device_id max98728_of_match[] = {
	{ .compatible = "maxim,max98728" },
	{ }
};
MODULE_DEVICE_TABLE(of, max98728_of_match);

static const struct i2c_device_id max98728_i2c_id[] = {
	{ "max98728" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, max98728_i2c_id);

static struct i2c_driver max98728_i2c_driver = {
	.driver = {
		.name = "max98728",
		.of_match_table = max98728_of_match,
		.pm = pm_sleep_ptr(&max98728_pm_ops),
	},
	.probe = max98728_i2c_probe,
	.id_table = max98728_i2c_id,
};
module_i2c_driver(max98728_i2c_driver);

MODULE_DESCRIPTION("ASoC Maxim MAX98728 speaker amplifier driver");
MODULE_LICENSE("GPL");
