// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Cirrus Logic CS42L67 audio codec, capture path (iPhone 5s).
 *
 * The iPhone 5s's CS42L67 sits on SPI3 and takes MCLK from MCA0. Only the
 * built-in microphone is driven: AIN1 into ADC1A, out on the XSP serial port
 * to MCA0 as an I2S stream in which the codec is the clock consumer.
 *
 * Register addresses are 16 bits, page in the high byte. The SPI frame is
 * five bytes: 0x6c (write) or 0x6d (read), the page, the register, a zero
 * byte, then the value; a read clocks the value back in the fifth byte.
 * Bit 7 of the register byte is never set.
 *
 * The power-on and capture sequences below are the ones that brought the
 * microphone up on an N51 (Omarchy A, 2026-12-04).
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/spi/spi.h>
#include <linux/uaccess.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#define CS42L67_SPI_WRITE	0x6c
#define CS42L67_SPI_READ	0x6d
#define CS42L67_SPI_LEN		5

#define CS42L67_ID1		0x0001
#define CS42L67_ID2		0x0002
#define CS42L67_ID3		0x0003
#define CS42L67_REVISION	0x0005
#define CS42L67_ID_GATE		0x0007

#define CS42L67_DEFAULT_RATE	48000
#define CS42L67_RATE_CODE_48K	12
#define CS42L67_DEFAULT_PGA	0x9f

struct cs42l67 {
	struct device *dev;
	struct spi_device *spi;
	struct regmap *regmap;
	struct clk *mclk;
	u8 *buf;		/* SPI transfer buffer: 5 bytes out, 5 in */
	unsigned int rate;
	unsigned int rate_code;
	unsigned int slot_bytes;	/* bytes per XSP slot: 2 or 4 */
	unsigned int mic_bias;	/* cirrus,mic-bias: 1, 3 or 4 */
	unsigned int bias_mv;
	unsigned int pga;
	unsigned int capture;	/* Capture Switch: 1 = unmuted */
	bool core_on;
	bool adc_on;
	struct dentry *debugfs;
};

/* --- SPI bus --------------------------------------------------------------- */

static int cs42l67_bus_write(void *context, unsigned int reg, unsigned int val)
{
	struct cs42l67 *priv = context;
	u8 *buf = priv->buf;
	struct spi_transfer xfer = {
		.tx_buf = buf,
		.len = CS42L67_SPI_LEN,
	};

	buf[0] = CS42L67_SPI_WRITE;
	buf[1] = reg >> 8;
	buf[2] = reg & 0x7f;
	buf[3] = 0;
	buf[4] = val;

	return spi_sync_transfer(priv->spi, &xfer, 1);
}

static int cs42l67_bus_read(void *context, unsigned int reg, unsigned int *val)
{
	struct cs42l67 *priv = context;
	u8 *buf = priv->buf;
	struct spi_transfer xfer = {
		.tx_buf = buf,
		.rx_buf = buf + CS42L67_SPI_LEN,
		.len = CS42L67_SPI_LEN,
	};
	int ret;

	buf[0] = CS42L67_SPI_READ;
	buf[1] = reg >> 8;
	buf[2] = reg & 0x7f;
	memset(buf + 3, 0, 4);

	ret = spi_sync_transfer(priv->spi, &xfer, 1);
	if (!ret)
		*val = buf[CS42L67_SPI_LEN + 4];

	return ret;
}

static const struct regmap_bus cs42l67_bus = {
	.reg_write = cs42l67_bus_write,
	.reg_read = cs42l67_bus_read,
};

static bool cs42l67_valid_reg(struct device *dev, unsigned int reg)
{
	return !(reg & 0x80);
}

static const struct regmap_config cs42l67_regmap = {
	.reg_bits = 16,
	.val_bits = 8,
	.writeable_reg = cs42l67_valid_reg,
	.readable_reg = cs42l67_valid_reg,
	.max_register = 0xffff,
	.cache_type = REGCACHE_NONE,
};

/* --- Capture setup -------------------------------------------------------- */

static void cs42l67_set_rate(struct cs42l67 *priv)
{
	struct regmap *regmap = priv->regmap;
	unsigned int speed;

	regmap_write(regmap, 0x015e, priv->rate_code);
	regmap_update_bits(regmap, 0x0015, 0x80,
			   priv->rate_code != CS42L67_RATE_CODE_48K ? 0x80 : 0);

	switch (priv->rate) {
	case 8000:
		speed = 1;
		break;
	case 11025:
		speed = 2;
		break;
	case 12000:
		speed = 3;
		break;
	case 16000:
		speed = 4;
		break;
	case 22050:
		speed = 5;
		break;
	case 24000:
		speed = 6;
		break;
	case 32000:
		speed = 7;
		break;
	case 44100:
		speed = 8;
		break;
	default:
		speed = 9;
		break;
	}

	regmap_update_bits(regmap, 0x0012, 0x8f, speed);
}

/* The XSP transmits ADC1A in slot 0; every other slot is off. */
static void cs42l67_set_xsp_tx(struct cs42l67 *priv)
{
	struct regmap *regmap = priv->regmap;
	unsigned int bytes = priv->slot_bytes;
	unsigned int i;
	u32 mask;

	regmap_write(regmap, 0x0016, 0);
	regmap_write(regmap, 0x0141, 2);
	regmap_write(regmap, 0x0017, bytes);
	regmap_write(regmap, 0x0142, 2);
	for (i = 0; i < 8; i++) {
		regmap_write(regmap, 0x0018 + i, 0x80);
		regmap_write(regmap, 0x0143 + i, 0);
	}

	mask = GENMASK(2 * bytes - 1, 0);
	regmap_write(regmap, 0x0020, (mask >> 24) & 0xff);
	regmap_write(regmap, 0x0021, (mask >> 16) & 0xff);
	regmap_write(regmap, 0x0022, (mask >> 8) & 0xff);
	regmap_write(regmap, 0x0023, mask & 0xff);
}

static void cs42l67_write_gain(struct cs42l67 *priv)
{
	regmap_write(priv->regmap, 0x0206, priv->pga);
	regmap_write(priv->regmap, 0x0208, priv->capture ? 0 : 0x80);
}

/* Mic bias: 1 uses register 0x0e, 3 and 4 use 0x0f; 4 is its upper field. */
static void cs42l67_bias_field(struct cs42l67 *priv, unsigned int *reg,
			       unsigned int *mask, unsigned int *on)
{
	bool high = priv->bias_mv > 2249;

	*reg = priv->mic_bias == 1 ? 0x000e : 0x000f;
	if (priv->mic_bias == 4) {
		*mask = 0x0c;
		*on = high ? 0x08 : 0x04;
	} else {
		*mask = 0x03;
		*on = high ? 0x02 : 0x01;
	}
}

/* --- Controls ------------------------------------------------------------- */

static struct cs42l67 *cs42l67_from_kcontrol(struct snd_kcontrol *kcontrol)
{
	return snd_soc_component_get_drvdata(snd_kcontrol_chip(kcontrol));
}

static int cs42l67_pga_get(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	ucontrol->value.integer.value[0] = cs42l67_from_kcontrol(kcontrol)->pga;
	return 0;
}

static int cs42l67_pga_put(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	unsigned long val = ucontrol->value.integer.value[0];
	struct cs42l67 *priv;

	if (val > 0xff)
		return -EINVAL;

	priv = cs42l67_from_kcontrol(kcontrol);
	if (val == priv->pga)
		return 0;

	priv->pga = val;
	if (priv->adc_on)
		cs42l67_write_gain(priv);

	return 1;
}

static int cs42l67_switch_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	ucontrol->value.integer.value[0] = cs42l67_from_kcontrol(kcontrol)->capture;
	return 0;
}

static int cs42l67_switch_put(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct cs42l67 *priv = cs42l67_from_kcontrol(kcontrol);
	unsigned int on = !!ucontrol->value.integer.value[0];

	if (on == priv->capture)
		return 0;

	priv->capture = on;
	if (priv->adc_on)
		cs42l67_write_gain(priv);

	return 1;
}

static const struct snd_kcontrol_new cs42l67_controls[] = {
	SOC_SINGLE_EXT("Mic PGA", SND_SOC_NOPM, 0, 0xff, 0,
		       cs42l67_pga_get, cs42l67_pga_put),
	SOC_SINGLE_EXT("Capture Switch", SND_SOC_NOPM, 0, 1, 0,
		       cs42l67_switch_get, cs42l67_switch_put),
};

/* --- DAPM ----------------------------------------------------------------- */

static int cs42l67_core_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct cs42l67 *priv = snd_soc_component_get_drvdata(component);
	struct regmap *regmap = priv->regmap;
	unsigned int rev;
	int ret;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		ret = clk_prepare_enable(priv->mclk);
		if (ret) {
			dev_err(priv->dev, "failed to enable MCLK: %d\n", ret);
			return ret;
		}

		regmap_write(regmap, 0x9901, 0xa5);
		usleep_range(10000, 12500);
		regmap_write(regmap, 0x9901, 0);

		ret = regmap_read(regmap, CS42L67_REVISION, &rev);
		if (ret) {
			dev_err(priv->dev, "failed to read the revision: %d\n", ret);
			clk_disable_unprepare(priv->mclk);
			return ret;
		}

		regmap_write(regmap, 0xc952, 0x88);
		regmap_update_bits(regmap, 0x0007, 0xc4, 0x04);
		regmap_write(regmap, 0x0011, 0x11);
		regmap_write(regmap, 0x0014, 0x11);
		regmap_write(regmap, 0x002f, 0);
		regmap_update_bits(regmap, 0x0013, 0x80, 0);
		regmap_update_bits(regmap, 0x002e, 0x80, 0);
		regmap_update_bits(regmap, 0x0006, 0x80, 0);
		regmap_write(regmap, 0x0201, 0xe0);
		regmap_write(regmap, 0x0202, 0);
		regmap_write(regmap, 0x0239, 0);
		regmap_update_bits(regmap, 0x0243, 0x20, 0x20);
		regmap_write(regmap, 0x0130, 0xa0);
		regmap_update_bits(regmap, 0x0010, 0xc0, 0xc0);
		regmap_write(regmap, 0x0203, 0xc6);
		regmap_write(regmap, 0x0217, 0xc6);
		priv->core_on = true;
		break;
	case SND_SOC_DAPM_POST_PMD:
		if (priv->core_on) {
			priv->core_on = false;
			clk_disable_unprepare(priv->mclk);
		}
		break;
	}

	return 0;
}

static int cs42l67_adc_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct cs42l67 *priv = snd_soc_component_get_drvdata(component);
	struct regmap *regmap = priv->regmap;
	unsigned int bias_reg, bias_mask, bias_on;

	cs42l67_bias_field(priv, &bias_reg, &bias_mask, &bias_on);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		cs42l67_set_rate(priv);
		cs42l67_set_xsp_tx(priv);
		regmap_update_bits(regmap, 0x0010, 0x40, 0);
		regmap_update_bits(regmap, bias_reg, bias_mask, bias_on);
		msleep(50);

		regmap_write(regmap, 0x0203, 0x86);
		regmap_write(regmap, 0x0204, 0);
		regmap_write(regmap, 0x0205, 0);
		cs42l67_write_gain(priv);
		regmap_write(regmap, 0x0234, 0);
		regmap_update_bits(regmap, 0x0103, 0x60, 0);
		regmap_write(regmap, 0x0104, 0);
		regmap_update_bits(regmap, 0x0108, 0x60, 0);
		regmap_write(regmap, 0x0109, 0);
		regmap_update_bits(regmap, 0x0301, 0x4c, 0x4c);
		priv->adc_on = true;
		break;
	case SND_SOC_DAPM_PRE_PMD:
		priv->adc_on = false;
		regmap_write(regmap, 0x0104, 0x3f);
		regmap_write(regmap, 0x0109, 0x3f);
		regmap_write(regmap, 0x0203, 0xc6);
		regmap_update_bits(regmap, bias_reg, bias_mask, 0);
		regmap_update_bits(regmap, 0x0010, 0x40, 0x40);
		break;
	}

	return 0;
}

static const struct snd_soc_dapm_widget cs42l67_widgets[] = {
	SND_SOC_DAPM_SUPPLY("Core", SND_SOC_NOPM, 0, 0, cs42l67_core_event,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_INPUT("AIN1"),
	SND_SOC_DAPM_ADC_E("ADC1A", NULL, SND_SOC_NOPM, 0, 0, cs42l67_adc_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_AIF_OUT("XSP TX", "XSP Capture", 0, SND_SOC_NOPM, 0, 0),
};

static const struct snd_soc_dapm_route cs42l67_routes[] = {
	{ "ADC1A", NULL, "AIN1" },
	{ "ADC1A", NULL, "Core" },
	{ "XSP TX", NULL, "ADC1A" },
};

/* --- DAI ------------------------------------------------------------------ */

static int cs42l67_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	/* I2S, normal clocks, the codec a consumer of both clocks */
	if ((fmt & (SND_SOC_DAIFMT_FORMAT_MASK | SND_SOC_DAIFMT_INV_MASK |
		    SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK)) !=
	    (SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_CBC_CFC))
		return -EINVAL;

	return 0;
}

static int cs42l67_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct cs42l67 *priv = snd_soc_component_get_drvdata(dai->component);
	unsigned int rate = params_rate(params);
	unsigned int code, bytes;
	int width;

	switch (rate) {
	case 8000:
		code = 1;
		break;
	case 11025:
		code = 2;
		break;
	case 12000:
		code = 4;
		break;
	case 16000:
		code = 5;
		break;
	case 22050:
		code = 6;
		break;
	case 24000:
		code = 8;
		break;
	case 32000:
		code = 9;
		break;
	case 44100:
		code = 10;
		break;
	case 48000:
		code = CS42L67_RATE_CODE_48K;
		break;
	default:
		return -EINVAL;
	}

	width = params_physical_width(params);
	if (width != 16 && width != 32)
		return -EINVAL;

	bytes = width / 8;
	if (rate == priv->rate && bytes == priv->slot_bytes)
		return 0;

	priv->rate = rate;
	priv->rate_code = code;
	priv->slot_bytes = bytes;
	if (priv->adc_on) {
		cs42l67_set_rate(priv);
		cs42l67_set_xsp_tx(priv);
	}

	return 0;
}

static const struct snd_soc_dai_ops cs42l67_dai_ops = {
	.set_fmt = cs42l67_set_fmt,
	.hw_params = cs42l67_hw_params,
};

static struct snd_soc_dai_driver cs42l67_dai = {
	.name = "cs42l67-xsp",
	.capture = {
		.stream_name = "XSP Capture",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
	.ops = &cs42l67_dai_ops,
};

static const struct snd_soc_component_driver cs42l67_component = {
	.controls = cs42l67_controls,
	.num_controls = ARRAY_SIZE(cs42l67_controls),
	.dapm_widgets = cs42l67_widgets,
	.num_dapm_widgets = ARRAY_SIZE(cs42l67_widgets),
	.dapm_routes = cs42l67_routes,
	.num_dapm_routes = ARRAY_SIZE(cs42l67_routes),
	.endianness = 1,
};

/* --- debugfs: "REG" reads, "REG VAL" writes, in hex ------------------------ */

static ssize_t cs42l67_debugfs_write(struct file *file, const char __user *ubuf,
				     size_t count, loff_t *ppos)
{
	struct cs42l67 *priv = file->private_data;
	unsigned int reg, val;
	char buf[32];
	int n, ret;

	if (count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';

	n = sscanf(buf, "%x %x", &reg, &val);
	if (n < 1 || (reg & ~0xff7f))
		return -EINVAL;

	if (n == 2) {
		ret = regmap_write(priv->regmap, reg, val & 0xff);
		dev_info(priv->dev, "debugfs: %04x <- %02x (%d)\n", reg,
			 val & 0xff, ret);
	} else {
		ret = regmap_read(priv->regmap, reg, &val);
		dev_info(priv->dev, "debugfs: %04x = %02x (%d)\n", reg, val, ret);
	}

	return ret ? ret : count;
}

static const struct file_operations cs42l67_debugfs_fops = {
	.open = simple_open,
	.write = cs42l67_debugfs_write,
	.llseek = noop_llseek,
};

/* --- Probe ---------------------------------------------------------------- */

static int cs42l67_read_id(struct cs42l67 *priv, unsigned int id[3])
{
	struct regmap *regmap = priv->regmap;
	unsigned int gate;
	int ret;

	ret = regmap_read(regmap, CS42L67_ID_GATE, &gate);
	if (ret)
		return ret;
	ret = regmap_write(regmap, CS42L67_ID_GATE, gate & 0x7f);
	if (ret)
		return ret;

	ret = regmap_read(regmap, CS42L67_ID1, &id[0]);
	if (!ret)
		ret = regmap_read(regmap, CS42L67_ID2, &id[1]);
	if (!ret)
		ret = regmap_read(regmap, CS42L67_ID3, &id[2]);
	if (ret)
		return ret;

	regmap_write(regmap, CS42L67_ID_GATE, gate);
	return 0;
}

static int cs42l67_spi_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	unsigned int id[3] = { 0 };
	struct cs42l67 *priv;
	u32 bias[2];
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->dev = dev;
	priv->spi = spi;

	priv->buf = devm_kzalloc(dev, 2 * CS42L67_SPI_LEN, GFP_KERNEL);
	if (!priv->buf)
		return -ENOMEM;
	spi_set_drvdata(spi, priv);

	priv->regmap = devm_regmap_init(dev, &cs42l67_bus, priv, &cs42l67_regmap);
	if (IS_ERR(priv->regmap))
		return dev_err_probe(dev, PTR_ERR(priv->regmap),
				     "failed to init regmap\n");

	priv->mclk = devm_clk_get(dev, "mclk");
	if (IS_ERR(priv->mclk))
		return dev_err_probe(dev, PTR_ERR(priv->mclk), "failed to get MCLK\n");

	/* cirrus,mic-bias = <which bias, millivolts> */
	priv->mic_bias = 3;
	priv->bias_mv = 2700;
	if (!device_property_read_u32_array(dev, "cirrus,mic-bias", bias, 2)) {
		if (bias[0] > 4 || !(BIT(bias[0]) & (BIT(1) | BIT(3) | BIT(4))))
			return dev_err_probe(dev, -EINVAL, "bias %u is not 1, 3 or 4\n",
					     bias[0]);
		priv->mic_bias = bias[0];
		priv->bias_mv = bias[1];
	}

	priv->slot_bytes = 2;
	priv->rate = CS42L67_DEFAULT_RATE;
	priv->rate_code = CS42L67_RATE_CODE_48K;
	priv->pga = CS42L67_DEFAULT_PGA;
	priv->capture = 1;

	ret = clk_prepare_enable(priv->mclk);
	if (ret)
		return dev_err_probe(priv->dev, ret, "failed to enable MCLK\n");

	ret = cs42l67_read_id(priv, id);
	clk_disable_unprepare(priv->mclk);
	if (ret)
		return dev_err_probe(priv->dev, ret, "failed to read the ID\n");

	if (id[0] != 0x42 || id[1] != 0xa6 || (id[2] & 0xf0) != 0x70)
		return dev_err_probe(priv->dev, -ENODEV,
				     "unexpected ID %02x %02x %02x\n",
				     id[0], id[1], id[2]);
	dev_info(priv->dev, "CS42L67, ID %02x %02x %02x\n", id[0], id[1], id[2]);

	priv->debugfs = debugfs_create_dir(dev_name(dev), NULL);
	debugfs_create_file("write", 0200, priv->debugfs, priv,
			    &cs42l67_debugfs_fops);

	return devm_snd_soc_register_component(dev, &cs42l67_component,
					       &cs42l67_dai, 1);
}

static void cs42l67_spi_remove(struct spi_device *spi)
{
	struct cs42l67 *priv = spi_get_drvdata(spi);

	debugfs_remove(priv->debugfs);
}

static const struct of_device_id cs42l67_of_match[] = {
	{ .compatible = "cirrus,cs42l67" },
	{ }
};
MODULE_DEVICE_TABLE(of, cs42l67_of_match);

static const struct spi_device_id cs42l67_spi_ids[] = {
	{ "cs42l67" },
	{ }
};
MODULE_DEVICE_TABLE(spi, cs42l67_spi_ids);

static struct spi_driver cs42l67_spi_driver = {
	.driver = {
		.name = "cs42l67",
		.of_match_table = cs42l67_of_match,
	},
	.id_table = cs42l67_spi_ids,
	.probe = cs42l67_spi_probe,
	.remove = cs42l67_spi_remove,
};
module_spi_driver(cs42l67_spi_driver);

MODULE_DESCRIPTION("Cirrus Logic CS42L67 codec driver");
MODULE_LICENSE("Dual MIT/GPL");
