// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Cirrus Logic CS42L67 audio codec (capture, headphone, earpiece and jack)
 *
 * The CS42L67 sits on SPI and takes MCLK from MCA0. The codec is a consumer
 * of the XSP serial port bit and frame clocks (I2S, driven by MCA0).
 *
 * Register addresses are 16 bits, page in the high byte. The SPI frame is
 * five bytes: 0x6c (write) or 0x6d (read), the page, the register, a zero
 * byte, then the value; a read clocks the value back in the fifth byte.
 * Bit 7 of the register byte is never set.
 *
 * The power-on, capture, playback, earpiece and jack-detect sequences below
 * were reconstructed from iOS 12.5.8 (16H88) AppleCS42L67Audio and
 * AppleCS42L67Mikey, and verified on an N51 (capture) and N56.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/input-event-codes.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/spi/spi.h>
#include <linux/workqueue.h>
#include <sound/jack.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#define CS42L67_SPI_WRITE	0x6c
#define CS42L67_SPI_READ	0x6d
#define CS42L67_SPI_LEN		5

#define CS42L67_ID1		0x0001
#define CS42L67_ID2		0x0002
#define CS42L67_ID3		0x0003
#define CS42L67_REVISION	0x0005
#define CS42L67_PWR_CTL1	0x0006
#define CS42L67_ID_GATE		0x0007
#define CS42L67_PATH_PWR	0x0010
#define CS42L67_PATH_PWR_DAC	BIT(7)
#define CS42L67_PATH_PWR_ADC	BIT(6)
#define CS42L67_XSP_PWR		0x0013
#define CS42L67_XSP_PWR_TX	BIT(6)
#define CS42L67_XSP_PWR_RX	BIT(4)
#define CS42L67_PDN_STATUS	0x004b

/* AppleCS42L67Mikey headset / plug-detection registers (0x006a + offset) */
#define CS42L67_HTD_CTL0	0x006a
#define CS42L67_HTD_CTL1	0x006b
#define CS42L67_HTD_CTL2	0x006d
#define CS42L67_HTD_MODE	0x006e
#define CS42L67_HTD_CTL3	0x006f
#define CS42L67_HTD_CTL4	0x0070
#define CS42L67_HTD_PRESENT	0x0071	/* bit 7: plug present */
#define CS42L67_HTD_CLASS	0x0072
#define CS42L67_HTD_IRQ_MASK1	0x0073	/* bits 7:5, 1 = masked */
#define CS42L67_HTD_IRQ_MASK2	0x0074
#define CS42L67_HTD_IRQ_STAT1	0x0075	/* clear on read */
#define CS42L67_HTD_IRQ_STAT2	0x0076
#define CS42L67_HTD_PLUG_MASK	(BIT(6) | BIT(5))	/* 6: in, 5: out */

#define CS42L67_SW_OFF		0
#define CS42L67_SW_CTIA		1
#define CS42L67_SW_OMTP		2
#define CS42L67_SW_SENSE	3

#define CS42L67_MIC_AUTO	0
#define CS42L67_MIC_INTERNAL	1
#define CS42L67_MIC_HEADSET	2

#define CS42L67_JACK_DEBOUNCE_MS	200
#define CS42L67_JACK_POLL_MS		500
#define CS42L67_IRQ_STORM		50

#define CS42L67_XSP_SLOTS	10

#define CS42L67_DEFAULT_RATE	48000
#define CS42L67_RATE_CODE_48K	12
#define CS42L67_DEFAULT_PGA	0x9f

#define CS42L67_HP_VOL_MIN_DB	(-50)
#define CS42L67_HP_VOL_MAX	50	/* 1 dB steps: -50 dB .. 0 dB */
#define CS42L67_HP_VOL_DEFAULT	30	/* -20 dB */
#define CS42L67_HP_MUTE		0x40

#define CS42L67_RCV_VOL_MAX	204	/* 0.5 dB steps: -102 dB .. 0 dB */
#define CS42L67_RCV_VOL_DEFAULT	180	/* -12 dB */
#define CS42L67_RCV_VOL_OFFSET	0x34
#define CS42L67_RCV_MUTE	0x19

struct cs42l67 {
	struct device *dev;
	struct spi_device *spi;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *ext_sw1;
	struct gpio_desc *ext_sw2;
	struct mutex lock;	/* protects regmap sequences and state */
	u8 *buf;		/* SPI transfer buffer: 5 bytes out, 5 in */

	unsigned int rate;
	unsigned int rate_code;
	unsigned int slot_bytes;	/* bytes per XSP slot: 2 or 4 */
	unsigned int mic_bias;		/* cirrus,mic-bias: 1, 3 or 4 */
	unsigned int bias_mv;
	unsigned int pga;
	unsigned int capture;		/* Capture Switch: 1 = unmuted */
	unsigned int mic_src;		/* CS42L67_MIC_* */

	unsigned int hp_vol;		/* 0..CS42L67_HP_VOL_MAX */
	unsigned int hp_switch;		/* Headphone Playback Switch */
	unsigned int rcv_vol;		/* 0..CS42L67_RCV_VOL_MAX */
	bool rcv_analog;		/* cirrus,analog-receiver */

	bool core_on;
	bool adc_on;
	bool play_on;
	bool cap_on;
	bool cap_headset;
	bool hp_on;
	bool rcv_on;

	struct snd_soc_jack jack;
	struct delayed_work jack_work;
	bool has_jack;
	bool jack_ready;
	int jack_state;			/* -1: unknown, 0: out, 1: in */
	int jack_type;
	bool jack_omtp;
	int irq;
	bool polling;
	unsigned long irq_window;
	unsigned int irq_count;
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

/* --- Core power & clocks -------------------------------------------------- */

static void cs42l67_mute_outputs(struct cs42l67 *priv)
{
	struct regmap *regmap = priv->regmap;

	regmap_write(regmap, 0x0246, CS42L67_HP_MUTE);
	regmap_write(regmap, 0x0247, CS42L67_HP_MUTE);
	regmap_write(regmap, 0x0248, CS42L67_HP_MUTE);
	regmap_write(regmap, 0x0249, CS42L67_HP_MUTE);
	regmap_write(regmap, 0x0244, CS42L67_RCV_MUTE);
	regmap_write(regmap, 0x0245, CS42L67_RCV_MUTE);
	regmap_write(regmap, 0x0252, CS42L67_RCV_MUTE);
	regmap_write(regmap, 0x0253, CS42L67_RCV_MUTE);
}

static int cs42l67_core_init(struct cs42l67 *priv)
{
	struct regmap *regmap = priv->regmap;
	unsigned int rev;
	int ret;

	regmap_write(regmap, 0x9901, 0xa5);
	usleep_range(10000, 12500);
	regmap_write(regmap, 0x9901, 0);

	ret = regmap_read(regmap, CS42L67_REVISION, &rev);
	if (ret) {
		dev_err(priv->dev, "failed to read the revision: %d\n", ret);
		return ret;
	}

	regmap_write(regmap, 0xc952, 0x88);
	regmap_update_bits(regmap, CS42L67_ID_GATE, 0xc4, 0x04);
	regmap_write(regmap, 0x0011, 0x11);
	regmap_write(regmap, 0x0014, 0x11);
	regmap_write(regmap, 0x002f, 0);
	regmap_update_bits(regmap, CS42L67_XSP_PWR, 0x80 | CS42L67_XSP_PWR_TX |
			   CS42L67_XSP_PWR_RX,
			   CS42L67_XSP_PWR_TX | CS42L67_XSP_PWR_RX);
	regmap_update_bits(regmap, 0x002e, 0x80, 0);
	regmap_update_bits(regmap, CS42L67_PWR_CTL1, 0x80, 0);
	regmap_write(regmap, 0x0201, 0xe0);
	regmap_write(regmap, 0x0202, 0);
	regmap_write(regmap, 0x0239, 0);
	/* Bit 5 gangs HP L/R volume updates; bit 3 holds HP DAC powered down. */
	regmap_update_bits(regmap, 0x0243, 0x28, 0x28);
	regmap_write(regmap, 0x0130, 0xa0);
	regmap_update_bits(regmap, CS42L67_PATH_PWR,
			   CS42L67_PATH_PWR_DAC | CS42L67_PATH_PWR_ADC,
			   CS42L67_PATH_PWR_DAC | CS42L67_PATH_PWR_ADC);
	regmap_write(regmap, 0x0203, 0xc6);
	regmap_write(regmap, 0x0217, 0xc6);

	cs42l67_mute_outputs(priv);
	regmap_write(regmap, 0x0242, 0x28);	/* HP + Line drivers down */
	regmap_write(regmap, 0x024f, 0x60);	/* RCV + HAC drivers down */

	priv->core_on = true;
	return 0;
}

static int cs42l67_core_power_up(struct cs42l67 *priv)
{
	int ret;

	ret = clk_prepare_enable(priv->mclk);
	if (ret) {
		dev_err(priv->dev, "failed to enable MCLK: %d\n", ret);
		return ret;
	}

	ret = cs42l67_core_init(priv);
	if (ret)
		clk_disable_unprepare(priv->mclk);

	return ret;
}

static void cs42l67_core_power_down_locked(struct cs42l67 *priv)
{
	struct regmap *regmap = priv->regmap;
	unsigned int val;
	int ret;

	if (!priv->core_on)
		return;
	priv->core_on = false;

	gpiod_set_value_cansleep(priv->ext_sw1, 0);
	gpiod_set_value_cansleep(priv->ext_sw2, 0);

	cs42l67_mute_outputs(priv);
	regmap_write(regmap, 0x0242, 0x28);
	regmap_write(regmap, 0x024f, 0x60);

	regmap_update_bits(regmap, CS42L67_PWR_CTL1, 0x80, 0x80);
	ret = regmap_read_poll_timeout(regmap, CS42L67_PDN_STATUS, val,
				       val & BIT(7), 10000, 500000);
	if (ret)
		dev_warn(priv->dev, "timed out waiting for codec shutdown\n");

	regmap_update_bits(regmap, CS42L67_PWR_CTL1, 0x40, 0x40);
	usleep_range(10000, 12500);
	regmap_write(regmap, 0x9901, 0xa5);
	clk_disable_unprepare(priv->mclk);
}

static void cs42l67_core_power_down(void *data)
{
	struct cs42l67 *priv = data;

	mutex_lock(&priv->lock);
	cs42l67_core_power_down_locked(priv);
	mutex_unlock(&priv->lock);
}

static void cs42l67_core_maybe_power_down(struct cs42l67 *priv)
{
	if (!priv->has_jack && !priv->adc_on && !priv->play_on && !priv->rcv_on)
		cs42l67_core_power_down_locked(priv);
}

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

/* --- XSP TX / Capture ----------------------------------------------------- */

static bool cs42l67_use_headset_mic(struct cs42l67 *priv)
{
	return priv->mic_src == CS42L67_MIC_HEADSET ||
	       (priv->mic_src == CS42L67_MIC_AUTO &&
		priv->jack_type == SND_JACK_HEADSET);
}

/* The XSP transmits ADC1A (internal) or ADC1B (headset) in slots 0 and 1. */
static void cs42l67_set_xsp_tx(struct cs42l67 *priv)
{
	struct regmap *regmap = priv->regmap;
	unsigned int bytes = priv->slot_bytes;
	unsigned int slot_src = priv->cap_headset ? 3 : 2;
	unsigned int i;
	u32 mask;

	regmap_write(regmap, 0x0016, 0);
	regmap_write(regmap, 0x0141, slot_src);
	regmap_write(regmap, 0x0017, bytes);
	regmap_write(regmap, 0x0142, slot_src);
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
	unsigned int mute = priv->capture ? 0 : 0x80;

	if (priv->cap_headset) {
		regmap_write(priv->regmap, 0x0208, 0x80);
		regmap_write(priv->regmap, 0x0207, priv->pga);
		regmap_write(priv->regmap, 0x0209, mute);
	} else {
		regmap_write(priv->regmap, 0x0209, 0x80);
		regmap_write(priv->regmap, 0x0206, priv->pga);
		regmap_write(priv->regmap, 0x0208, mute);
	}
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

static void cs42l67_adc_apply(struct cs42l67 *priv)
{
	struct regmap *regmap = priv->regmap;
	unsigned int bias_reg, bias_mask, bias_on;
	unsigned int mux;

	cs42l67_bias_field(priv, &bias_reg, &bias_mask, &bias_on);
	priv->cap_headset = cs42l67_use_headset_mic(priv);
	mux = priv->cap_headset ? 0x20 : 0x00;

	/* XSP TX slot/mask registers must be updated while TX is powered down */
	regmap_update_bits(regmap, CS42L67_XSP_PWR,
			   CS42L67_XSP_PWR_TX, CS42L67_XSP_PWR_TX);
	cs42l67_set_xsp_tx(priv);
	regmap_update_bits(regmap, CS42L67_PATH_PWR, CS42L67_PATH_PWR_ADC, 0);
	regmap_update_bits(regmap, CS42L67_XSP_PWR, CS42L67_XSP_PWR_TX, 0);

	if (priv->cap_headset) {
		regmap_update_bits(regmap, bias_reg, bias_mask, 0);
		regmap_write(regmap, 0x0203, 0x46);
		regmap_write(regmap, 0x0204, 0);
		regmap_write(regmap, 0x0205, 0x40);
	} else {
		regmap_update_bits(regmap, bias_reg, bias_mask, bias_on);
		msleep(50);
		regmap_write(regmap, 0x0203, 0x86);
		regmap_write(regmap, 0x0204, 0);
		regmap_write(regmap, 0x0205, 0);
	}
	cs42l67_write_gain(priv);
	regmap_write(regmap, 0x0234, 0);
	regmap_update_bits(regmap, 0x0103, 0x60, mux);
	regmap_write(regmap, 0x0104, 0);
	regmap_update_bits(regmap, 0x0108, 0x60, mux);
	regmap_write(regmap, 0x0109, 0);
	regmap_update_bits(regmap, 0x0301, 0x4c, 0x4c);
}

/* --- XSP RX / Playback (Headphone & Earpiece) ----------------------------- */

static void cs42l67_set_xsp_rx(struct cs42l67 *priv)
{
	struct regmap *regmap = priv->regmap;
	unsigned int b = priv->slot_bytes;
	unsigned int i;

	for (i = 0; i < CS42L67_XSP_SLOTS; i++)
		regmap_write(regmap, 0x0024 + i,
			     ((i * b) | ((b - 1) << 5)) & 0xff);

	/* Mixer buses mb00 / mb01 from XSP RX slots 0 / 1 */
	regmap_write(regmap, 0x0137, 0x19);
	regmap_write(regmap, 0x0138, 0x1a);

	/* Playback mixer base routing, sidetone muted */
	regmap_write(regmap, 0x0121, 0x00);
	regmap_write(regmap, 0x0126, 0x20);
	regmap_write(regmap, 0x012b, 0x40);
	regmap_write(regmap, 0x0130, 0x60);
	regmap_write(regmap, 0x0122, 0x3f);
	regmap_write(regmap, 0x0127, 0x3f);
	regmap_write(regmap, 0x0131, 0x3f);
}

static void cs42l67_rx_start(struct cs42l67 *priv)
{
	cs42l67_set_rate(priv);
	cs42l67_set_xsp_rx(priv);
	regmap_update_bits(priv->regmap, CS42L67_XSP_PWR, CS42L67_XSP_PWR_RX, 0);
	regmap_update_bits(priv->regmap, CS42L67_PATH_PWR,
			   CS42L67_PATH_PWR_DAC, 0);
	priv->play_on = true;
}

static void cs42l67_rx_stop(struct cs42l67 *priv)
{
	struct regmap *regmap = priv->regmap;

	priv->play_on = false;
	regmap_update_bits(regmap, CS42L67_XSP_PWR, CS42L67_XSP_PWR_RX,
			   CS42L67_XSP_PWR_RX);
	regmap_update_bits(regmap, CS42L67_PATH_PWR, CS42L67_PATH_PWR_DAC,
			   CS42L67_PATH_PWR_DAC);
	regmap_write(regmap, 0x0121, 0x80);
	regmap_write(regmap, 0x0126, 0xa0);
	regmap_write(regmap, 0x0130, 0xa0);
}

static void cs42l67_set_clamp(struct cs42l67 *priv, bool clamp)
{
	regmap_update_bits(priv->regmap, 0x0242, 0x40, clamp ? 0x40 : 0x00);
	regmap_write(priv->regmap, 0x9906, clamp ? 0x80 : 0x00);
}

static void cs42l67_apply_jack_switch(struct cs42l67 *priv, unsigned int mode)
{
	struct regmap *regmap = priv->regmap;
	bool has_ext = priv->ext_sw1 || priv->ext_sw2;

	switch (mode) {
	case CS42L67_SW_CTIA:
		if (has_ext) {
			gpiod_set_value_cansleep(priv->ext_sw2, 0);
			gpiod_set_value_cansleep(priv->ext_sw1, 1);
			msleep(50);
			regmap_write(regmap, 0x000a, 0xa4);
		} else {
			regmap_write(regmap, 0x000a, 0xa6);
		}
		regmap_write(regmap, 0x0009, 0x00);
		regmap_update_bits(regmap, 0x000c, 0x0c, 0x00);
		break;
	case CS42L67_SW_OMTP:
		if (has_ext) {
			gpiod_set_value_cansleep(priv->ext_sw1, 0);
			gpiod_set_value_cansleep(priv->ext_sw2, 1);
			msleep(50);
			regmap_write(regmap, 0x000a, 0x58);
		} else {
			regmap_write(regmap, 0x000a, 0x59);
		}
		regmap_write(regmap, 0x0009, 0x10);
		regmap_update_bits(regmap, 0x000c, 0x0c, 0x00);
		break;
	case CS42L67_SW_SENSE:
		gpiod_set_value_cansleep(priv->ext_sw1, 0);
		gpiod_set_value_cansleep(priv->ext_sw2, 0);
		regmap_write(regmap, 0x000a, 0xf3);
		regmap_write(regmap, 0x0009, 0x20);
		regmap_update_bits(regmap, 0x000c, 0x0c, 0x00);
		break;
	default:
		regmap_write(regmap, 0x000a, 0x00);
		regmap_write(regmap, 0x0009, 0x20);
		regmap_update_bits(regmap, 0x000c, 0x0c, 0x00);
		gpiod_set_value_cansleep(priv->ext_sw1, 0);
		gpiod_set_value_cansleep(priv->ext_sw2, 0);
		break;
	}
}

static void cs42l67_apply_hp_vol(struct cs42l67 *priv)
{
	unsigned int val = CS42L67_HP_MUTE;

	if (!priv->hp_on)
		return;

	if (priv->hp_switch) {
		int db = (int)priv->hp_vol + CS42L67_HP_VOL_MIN_DB;

		val = db & 0x7f;
	}

	regmap_write(priv->regmap, 0x0246, val);
	regmap_write(priv->regmap, 0x0247, val);
}

static void cs42l67_hp_on(struct cs42l67 *priv)
{
	struct regmap *regmap = priv->regmap;

	if (priv->jack_state != 1)
		cs42l67_apply_jack_switch(priv, CS42L67_SW_CTIA);

	/* Release headphone clamp (iOS AppleCS42L67Mikey::setClamp(false)) */
	cs42l67_set_clamp(priv, false);

	/* Route mb00 -> HP L, mb01 -> HP R */
	regmap_write(regmap, 0x0123, 0x00);
	regmap_write(regmap, 0x0124, 0x3f);
	regmap_write(regmap, 0x0128, 0x40);
	regmap_write(regmap, 0x0129, 0x7f);

	/* Power up HP DAC and set digital gain to 0 dB */
	regmap_update_bits(regmap, 0x0243, 0x08, 0x00);
	regmap_write(regmap, 0x0244, 0x00);
	regmap_write(regmap, 0x0245, 0x00);

	priv->hp_on = true;
	cs42l67_apply_hp_vol(priv);

	/* Power up HP driver (bit 5 = 0), keep Line driver off (bit 3 = 1) */
	regmap_update_bits(regmap, 0x0242, 0xa8, 0x08);
}

static void cs42l67_hp_off(struct cs42l67 *priv)
{
	struct regmap *regmap = priv->regmap;

	priv->hp_on = false;
	regmap_write(regmap, 0x0246, CS42L67_HP_MUTE);
	regmap_write(regmap, 0x0247, CS42L67_HP_MUTE);
	regmap_update_bits(regmap, 0x0242, 0x20, 0x20);
	regmap_write(regmap, 0x0244, CS42L67_RCV_MUTE);
	regmap_write(regmap, 0x0245, CS42L67_RCV_MUTE);
	regmap_update_bits(regmap, 0x0243, 0x08, 0x08);
	regmap_write(regmap, 0x0123, 0x3f);
	regmap_write(regmap, 0x0128, 0x7f);

	if (priv->jack_state != 1)
		cs42l67_apply_jack_switch(priv, CS42L67_SW_OFF);
}

static void cs42l67_apply_rcv_vol(struct cs42l67 *priv)
{
	unsigned int val = (priv->rcv_vol + CS42L67_RCV_VOL_OFFSET) & 0xff;

	regmap_write(priv->regmap, 0x0252, val);
}

static void cs42l67_rcv_on(struct cs42l67 *priv)
{
	struct regmap *regmap = priv->regmap;

	/* Route mb00/mb01 mono mix -> receiver */
	regmap_write(regmap, 0x012d, 0x80);
	regmap_write(regmap, 0x012e, 0xbf);
	regmap_write(regmap, 0x0132, 0x80);
	regmap_write(regmap, 0x0133, 0xbf);

	cs42l67_apply_rcv_vol(priv);

	/* Power up receiver driver (bit 5 = 0), keep HAC driver off (bit 6 = 1) */
	regmap_update_bits(regmap, 0x024f, 0x60, 0x40);
	regmap_update_bits(regmap, 0x0251, 0x03, 0x01);
	priv->rcv_on = true;
}

static void cs42l67_rcv_off(struct cs42l67 *priv)
{
	struct regmap *regmap = priv->regmap;

	priv->rcv_on = false;
	regmap_write(regmap, 0x0252, CS42L67_RCV_MUTE);
	regmap_update_bits(regmap, 0x024f, 0x20, 0x20);
	regmap_write(regmap, 0x012d, 0xbf);
	regmap_write(regmap, 0x0132, 0xbf);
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
	mutex_lock(&priv->lock);
	if (val == priv->pga) {
		mutex_unlock(&priv->lock);
		return 0;
	}

	priv->pga = val;
	if (priv->adc_on)
		cs42l67_write_gain(priv);
	mutex_unlock(&priv->lock);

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

	mutex_lock(&priv->lock);
	if (on == priv->capture) {
		mutex_unlock(&priv->lock);
		return 0;
	}

	priv->capture = on;
	if (priv->adc_on)
		cs42l67_write_gain(priv);
	mutex_unlock(&priv->lock);

	return 1;
}

static const DECLARE_TLV_DB_SCALE(cs42l67_hp_tlv,
				  CS42L67_HP_VOL_MIN_DB * 100, 100, 0);

static int cs42l67_hp_vol_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	ucontrol->value.integer.value[0] = cs42l67_from_kcontrol(kcontrol)->hp_vol;
	return 0;
}

static int cs42l67_hp_vol_put(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct cs42l67 *priv = cs42l67_from_kcontrol(kcontrol);
	long val = ucontrol->value.integer.value[0];

	if (val < 0 || val > CS42L67_HP_VOL_MAX)
		return -EINVAL;

	mutex_lock(&priv->lock);
	if (val == priv->hp_vol) {
		mutex_unlock(&priv->lock);
		return 0;
	}

	priv->hp_vol = val;
	cs42l67_apply_hp_vol(priv);
	mutex_unlock(&priv->lock);

	return 1;
}

static int cs42l67_hp_sw_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	ucontrol->value.integer.value[0] = cs42l67_from_kcontrol(kcontrol)->hp_switch;
	return 0;
}

static int cs42l67_hp_sw_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct cs42l67 *priv = cs42l67_from_kcontrol(kcontrol);
	unsigned int on = !!ucontrol->value.integer.value[0];

	mutex_lock(&priv->lock);
	if (on == priv->hp_switch) {
		mutex_unlock(&priv->lock);
		return 0;
	}

	priv->hp_switch = on;
	cs42l67_apply_hp_vol(priv);
	mutex_unlock(&priv->lock);

	return 1;
}

static const DECLARE_TLV_DB_SCALE(cs42l67_rcv_tlv,
				  -50 * CS42L67_RCV_VOL_MAX, 50, 0);

static int cs42l67_rcv_vol_get(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	ucontrol->value.integer.value[0] = cs42l67_from_kcontrol(kcontrol)->rcv_vol;
	return 0;
}

static int cs42l67_rcv_vol_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct cs42l67 *priv = cs42l67_from_kcontrol(kcontrol);
	long val = ucontrol->value.integer.value[0];

	if (val < 0 || val > CS42L67_RCV_VOL_MAX)
		return -EINVAL;

	mutex_lock(&priv->lock);
	if (val == priv->rcv_vol) {
		mutex_unlock(&priv->lock);
		return 0;
	}

	priv->rcv_vol = val;
	if (priv->rcv_on)
		cs42l67_apply_rcv_vol(priv);
	mutex_unlock(&priv->lock);

	return 1;
}

static const char * const cs42l67_mic_texts[] = {
	"Auto", "Internal", "Headset",
};

static SOC_ENUM_SINGLE_EXT_DECL(cs42l67_mic_enum, cs42l67_mic_texts);

static int cs42l67_mic_src_get(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	ucontrol->value.enumerated.item[0] = cs42l67_from_kcontrol(kcontrol)->mic_src;
	return 0;
}

static int cs42l67_mic_src_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct cs42l67 *priv = cs42l67_from_kcontrol(kcontrol);
	unsigned int val = ucontrol->value.enumerated.item[0];

	if (val >= ARRAY_SIZE(cs42l67_mic_texts))
		return -EINVAL;

	mutex_lock(&priv->lock);
	if (val == priv->mic_src) {
		mutex_unlock(&priv->lock);
		return 0;
	}

	priv->mic_src = val;
	if (priv->adc_on && cs42l67_use_headset_mic(priv) != priv->cap_headset)
		cs42l67_adc_apply(priv);
	mutex_unlock(&priv->lock);

	return 1;
}

static const struct snd_kcontrol_new cs42l67_controls[] = {
	SOC_SINGLE_EXT("Mic PGA", SND_SOC_NOPM, 0, 0xff, 0,
		       cs42l67_pga_get, cs42l67_pga_put),
	SOC_SINGLE_EXT("Capture Switch", SND_SOC_NOPM, 0, 1, 0,
		       cs42l67_switch_get, cs42l67_switch_put),
	SOC_ENUM_EXT("Capture Source", cs42l67_mic_enum,
		     cs42l67_mic_src_get, cs42l67_mic_src_put),
	SOC_SINGLE_EXT_TLV("Headphone Playback Volume", SND_SOC_NOPM, 0,
			   CS42L67_HP_VOL_MAX, 0,
			   cs42l67_hp_vol_get, cs42l67_hp_vol_put,
			   cs42l67_hp_tlv),
	SOC_SINGLE_EXT("Headphone Playback Switch", SND_SOC_NOPM, 0, 1, 0,
		       cs42l67_hp_sw_get, cs42l67_hp_sw_put),
};

/* --- DAPM ----------------------------------------------------------------- */

static int cs42l67_adc_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct cs42l67 *priv = snd_soc_component_get_drvdata(component);
	struct regmap *regmap = priv->regmap;
	unsigned int bias_reg, bias_mask, bias_on;
	int ret;

	cs42l67_bias_field(priv, &bias_reg, &bias_mask, &bias_on);

	mutex_lock(&priv->lock);
	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		if (!priv->core_on) {
			ret = cs42l67_core_power_up(priv);
			if (ret) {
				mutex_unlock(&priv->lock);
				return ret;
			}
		}
		cs42l67_set_rate(priv);
		cs42l67_adc_apply(priv);
		priv->adc_on = true;
		break;
	case SND_SOC_DAPM_PRE_PMD:
		priv->adc_on = false;
		regmap_write(regmap, 0x0104, 0x3f);
		regmap_write(regmap, 0x0109, 0x3f);
		regmap_write(regmap, 0x0208, 0x80);
		regmap_write(regmap, 0x0209, 0x80);
		regmap_write(regmap, 0x0203, 0xc6);
		regmap_update_bits(regmap, bias_reg, bias_mask, 0);
		regmap_update_bits(regmap, CS42L67_XSP_PWR,
				   CS42L67_XSP_PWR_TX, CS42L67_XSP_PWR_TX);
		regmap_update_bits(regmap, CS42L67_PATH_PWR,
				   CS42L67_PATH_PWR_ADC, CS42L67_PATH_PWR_ADC);
		cs42l67_core_maybe_power_down(priv);
		break;
	}
	mutex_unlock(&priv->lock);

	return 0;
}

static int cs42l67_rcv_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct cs42l67 *priv = snd_soc_component_get_drvdata(component);

	mutex_lock(&priv->lock);
	if (SND_SOC_DAPM_EVENT_ON(event)) {
		if (!priv->core_on) {
			int ret = cs42l67_core_power_up(priv);

			if (ret) {
				mutex_unlock(&priv->lock);
				return ret;
			}
		}
		if (priv->hp_on)
			cs42l67_hp_off(priv);
		cs42l67_rcv_on(priv);
	} else {
		cs42l67_rcv_off(priv);
		if (priv->play_on && !priv->hp_on)
			cs42l67_hp_on(priv);
		cs42l67_core_maybe_power_down(priv);
	}
	mutex_unlock(&priv->lock);

	return 0;
}

static const struct snd_soc_dapm_widget cs42l67_widgets[] = {
	SND_SOC_DAPM_OUTPUT("Headphone"),
	SND_SOC_DAPM_AIF_IN("XSP RX", "XSP Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_INPUT("AIN1"),
	SND_SOC_DAPM_INPUT("Headset Mic"),
	SND_SOC_DAPM_ADC_E("ADC1A", NULL, SND_SOC_NOPM, 0, 0, cs42l67_adc_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_AIF_OUT("XSP TX", "XSP Capture", 0, SND_SOC_NOPM, 0, 0),
};

/*
 * Headphone is not statically routed from XSP RX so disabling the jack pin
 * while unplugged does not block forced playback (same as cs42l71).
 */
static const struct snd_soc_dapm_route cs42l67_routes[] = {
	{ "ADC1A", NULL, "AIN1" },
	{ "XSP TX", NULL, "ADC1A" },
};

static const struct snd_soc_dapm_widget cs42l67_rcv_widgets[] = {
	SND_SOC_DAPM_OUT_DRV_E("RCV", SND_SOC_NOPM, 0, 0, NULL, 0,
			       cs42l67_rcv_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("Earpiece"),
};

static const struct snd_soc_dapm_route cs42l67_rcv_routes[] = {
	{ "RCV", NULL, "XSP RX" },
	{ "Earpiece", NULL, "RCV" },
};

static const struct snd_kcontrol_new cs42l67_rcv_controls[] = {
	SOC_SINGLE_EXT_TLV("Receiver Playback Volume", SND_SOC_NOPM, 0,
			   CS42L67_RCV_VOL_MAX, 0,
			   cs42l67_rcv_vol_get, cs42l67_rcv_vol_put,
			   cs42l67_rcv_tlv),
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Earpiece Switch",
		.info = snd_soc_dapm_info_pin_switch,
		.get = snd_soc_dapm_get_component_pin_switch,
		.put = snd_soc_dapm_put_component_pin_switch,
		.private_value = (unsigned long)"Earpiece",
	},
};

static struct snd_soc_jack_pin cs42l67_jack_pins[] = {
	{ .pin = "Headphone", .mask = SND_JACK_HEADPHONE },
	{ .pin = "Headset Mic", .mask = SND_JACK_MICROPHONE },
};

/* --- Jack detection (AppleCS42L67Mikey) ----------------------------------- */

static void cs42l67_htd_masks(struct cs42l67 *priv, u8 mask1, u8 mask2)
{
	regmap_update_bits(priv->regmap, CS42L67_HTD_IRQ_MASK1, 0xe0, mask1);
	regmap_update_bits(priv->regmap, CS42L67_HTD_IRQ_MASK2, 0xfb, mask2);
}

static void cs42l67_htd_clear(struct cs42l67 *priv)
{
	unsigned int v;

	regmap_read(priv->regmap, CS42L67_HTD_IRQ_STAT1, &v);
	regmap_read(priv->regmap, CS42L67_HTD_IRQ_STAT2, &v);
	regmap_read(priv->regmap, CS42L67_HTD_IRQ_STAT2, &v);
}

static void cs42l67_htd_mode(struct cs42l67 *priv, u8 mode, u8 ctl0)
{
	struct regmap *regmap = priv->regmap;

	regmap_write(regmap, CS42L67_HTD_CTL0, 0x01);
	regmap_update_bits(regmap, CS42L67_HTD_CTL1, 0xc0, 0xc0);
	regmap_write(regmap, CS42L67_HTD_MODE, mode);
	if (mode & 4)
		msleep(35);
	else if (mode & 1)
		usleep_range(10000, 12500);
	else
		usleep_range(15000, 17500);

	if (ctl0 != 0x01)
		regmap_write(regmap, CS42L67_HTD_CTL0, ctl0);
}

static void cs42l67_htd_idle(struct cs42l67 *priv)
{
	cs42l67_htd_mode(priv, 0x03, 0x01);
	cs42l67_htd_clear(priv);
	cs42l67_htd_masks(priv,
			  priv->irq ? (0xe0 & ~CS42L67_HTD_PLUG_MASK) : 0xe0,
			  0xfb);
}

static void cs42l67_htd_headset(struct cs42l67 *priv)
{
	regmap_update_bits(priv->regmap, CS42L67_HTD_CTL3, 0x3f, 0x36);
	cs42l67_htd_mode(priv, 0x1f, 0xc1);
	cs42l67_htd_clear(priv);
	cs42l67_htd_masks(priv, priv->irq ? 0x00 : 0xe0,
			  priv->irq ? 0xf8 : 0xfb);
}

static void cs42l67_htd_on(struct cs42l67 *priv)
{
	struct regmap *regmap = priv->regmap;

	regmap_update_bits(regmap, CS42L67_HTD_CTL3, 0xc0, 0x80);
	regmap_write(regmap, CS42L67_HTD_CTL2, 0xc0);
	regmap_update_bits(regmap, CS42L67_HTD_CTL1, 0x21, 0x20);
	regmap_write(regmap, CS42L67_HTD_CTL4, 0x8f);
	regmap_update_bits(regmap, 0x0009, 0x04, 0x04);

	cs42l67_htd_mode(priv, 0x03, 0x01);
	cs42l67_htd_masks(priv, 0xe0, 0xfb);
}

static int cs42l67_mic_detect(struct cs42l67 *priv)
{
	struct regmap *regmap = priv->regmap;
	unsigned int done = 0, r = 0, q = 0;
	unsigned int pass, t;

	regmap_write(regmap, 0x0008, 0xd7);
	cs42l67_apply_jack_switch(priv, CS42L67_SW_SENSE);
	cs42l67_htd_mode(priv, 0x06, 0x01);
	cs42l67_htd_masks(priv, 0x80, 0xfb);
	regmap_read(regmap, CS42L67_PDN_STATUS, &done);

	for (pass = 0; pass < 2; pass++) {
		cs42l67_set_clamp(priv, true);
		usleep_range(100, 150);
		regmap_write(regmap, 0x0009, 0xe0);
		usleep_range(1000, 1200);
		regmap_read(regmap, CS42L67_PDN_STATUS, &done);
		regmap_read(regmap, 0x000b, &r);
		dev_dbg(priv->dev, "mic sense %u: 0x004b = %#04x, 0x000b = %#04x\n",
			pass, done, r);
		r = (done & BIT(6)) ? (r & 0x03) : 0;
		if (r == 3 && pass == 0) {
			cs42l67_apply_jack_switch(priv, CS42L67_SW_SENSE);
			cs42l67_set_clamp(priv, false);
			usleep_range(100, 150);
			continue;
		}
		cs42l67_set_clamp(priv, false);
		usleep_range(100, 150);
		break;
	}
	priv->jack_omtp = (r == 1);

	cs42l67_apply_jack_switch(priv, priv->jack_omtp ?
				  CS42L67_SW_OMTP : CS42L67_SW_CTIA);
	cs42l67_htd_mode(priv, 0x03, 0x01);
	regmap_update_bits(regmap, CS42L67_HTD_CTL3, 0x3f, 0x36);
	cs42l67_htd_clear(priv);

	regmap_update_bits(regmap, CS42L67_HTD_MODE, 0x7f, 0x1e);
	regmap_write(regmap, CS42L67_HTD_CTL4, 0x80);
	usleep_range(1000, 1200);
	regmap_write(regmap, CS42L67_HTD_MODE, 0x9e);
	regmap_write(regmap, CS42L67_HTD_CTL4, 0x8f);
	cs42l67_htd_clear(priv);
	regmap_write(regmap, CS42L67_HTD_CTL0, 0x01);
	msleep(35);

	for (t = 0; t < 50; t++) {
		unsigned int st2 = 0, q0 = q;

		regmap_read(regmap, CS42L67_HTD_IRQ_STAT2, &st2);
		if (regmap_read(regmap, CS42L67_HTD_CLASS, &q))
			break;
		if (st2 || q != q0)
			dev_dbg(priv->dev, "classify %u ms: 0x0076 = %#04x, 0x0072 = %#04x\n",
				35 + 20 * t, st2, q);
		if (st2 & 0x18)
			break;
		msleep(20);
	}
	dev_info(priv->dev, "plug: mic sense %u (%s), 0x0072 = %#04x %s after %u ms\n",
		 r, priv->jack_omtp ? "OMTP" : "CTIA", q,
		 t < 50 ? "done" : "timeout", 35 + 20 * t);

	if (q & BIT(0))
		return SND_JACK_HEADPHONE;
	if ((q & BIT(1)) || (((q >> 4) & 7) >= 1 && ((q >> 4) & 7) <= 4))
		return SND_JACK_HEADSET;
	return SND_JACK_HEADPHONE;
}

static void cs42l67_jack_update(struct cs42l67 *priv)
{
	unsigned int v = 0;
	int present, type = 0;

	mutex_lock(&priv->lock);
	if (regmap_read(priv->regmap, CS42L67_HTD_PRESENT, &v)) {
		mutex_unlock(&priv->lock);
		return;
	}
	present = !!(v & BIT(7));
	if (present == priv->jack_state) {
		mutex_unlock(&priv->lock);
		return;
	}
	priv->jack_state = present;

	if (!present) {
		priv->jack_omtp = false;
		priv->jack_type = 0;
		cs42l67_htd_idle(priv);
		if (!priv->hp_on)
			cs42l67_apply_jack_switch(priv, CS42L67_SW_OFF);
	} else {
		bool resume_hp = priv->hp_on;

		if (resume_hp)
			cs42l67_hp_off(priv);
		type = cs42l67_mic_detect(priv);
		priv->jack_type = type;
		if (type == SND_JACK_HEADSET)
			cs42l67_htd_headset(priv);
		else
			cs42l67_htd_idle(priv);
		if (resume_hp)
			cs42l67_hp_on(priv);
	}
	if (priv->adc_on && cs42l67_use_headset_mic(priv) != priv->cap_headset)
		cs42l67_adc_apply(priv);
	mutex_unlock(&priv->lock);

	dev_info(priv->dev, "%s (0x0071 = %#04x)\n",
		 !present ? "unplugged" :
		 type == SND_JACK_HEADSET ? "headset with mic" : "headphones",
		 v);
	/*
	 * Report outside priv->lock: snd_soc_jack_report() takes the card's
	 * dapm_mutex, and DAPM events take priv->lock under dapm_mutex.
	 */
	snd_soc_jack_report(&priv->jack, type, SND_JACK_HEADSET | SND_JACK_BTN_0);
}

static void cs42l67_jack_work(struct work_struct *work)
{
	struct cs42l67 *priv = container_of(to_delayed_work(work),
					    struct cs42l67, jack_work);

	cs42l67_jack_update(priv);
	if (priv->polling)
		schedule_delayed_work(&priv->jack_work,
				      msecs_to_jiffies(CS42L67_JACK_POLL_MS));
}

static irqreturn_t cs42l67_irq(int irq, void *data)
{
	struct cs42l67 *priv = data;
	unsigned int st1 = 0, st2 = 0;

	mutex_lock(&priv->lock);
	regmap_read(priv->regmap, CS42L67_HTD_IRQ_STAT1, &st1);
	regmap_read(priv->regmap, CS42L67_HTD_IRQ_STAT2, &st2);
	mutex_unlock(&priv->lock);

	if (time_after(jiffies, priv->irq_window + HZ)) {
		priv->irq_window = jiffies;
		priv->irq_count = 0;
	}
	if (++priv->irq_count > CS42L67_IRQ_STORM) {
		dev_warn(priv->dev,
			 "interrupt storm (0x0075 = %#04x), polling jack instead\n",
			 st1);
		disable_irq_nosync(irq);
		priv->polling = true;
		schedule_delayed_work(&priv->jack_work, 0);
		return IRQ_HANDLED;
	}

	if (!st1 && !st2)
		return IRQ_NONE;

	if (st1 & CS42L67_HTD_PLUG_MASK)
		mod_delayed_work(system_percpu_wq, &priv->jack_work,
				 msecs_to_jiffies(CS42L67_JACK_DEBOUNCE_MS));

	if (priv->jack_type == SND_JACK_HEADSET && (st2 & 0x03)) {
		bool down = (st2 & BIT(0)) && !(st2 & BIT(1));

		snd_soc_jack_report(&priv->jack, down ? SND_JACK_BTN_0 : 0,
				    SND_JACK_BTN_0);
	}

	return IRQ_HANDLED;
}

static int cs42l67_component_probe(struct snd_soc_component *component)
{
	struct cs42l67 *priv = snd_soc_component_get_drvdata(component);
	struct snd_soc_dapm_context *dapm = snd_soc_component_to_dapm(component);
	int ret;

	if (priv->rcv_analog) {
		ret = snd_soc_dapm_new_controls(dapm, cs42l67_rcv_widgets,
						ARRAY_SIZE(cs42l67_rcv_widgets));
		if (!ret)
			ret = snd_soc_dapm_add_routes(dapm, cs42l67_rcv_routes,
						      ARRAY_SIZE(cs42l67_rcv_routes));
		if (!ret)
			ret = snd_soc_add_component_controls(component,
							     cs42l67_rcv_controls,
							     ARRAY_SIZE(cs42l67_rcv_controls));
		if (ret)
			return ret;
		snd_soc_dapm_disable_pin(dapm, "Earpiece");
	}

	if (!priv->has_jack)
		return 0;

	ret = snd_soc_card_jack_new_pins(component->card, "Headset",
					 SND_JACK_HEADSET | SND_JACK_BTN_0,
					 &priv->jack, cs42l67_jack_pins,
					 ARRAY_SIZE(cs42l67_jack_pins));
	if (ret)
		return ret;
	snd_jack_set_key(priv->jack.jack, SND_JACK_BTN_0, KEY_PLAYPAUSE);

	priv->jack_state = -1;
	priv->polling = true;

	if (priv->spi->irq > 0) {
		mutex_lock(&priv->lock);
		cs42l67_htd_clear(priv);
		mutex_unlock(&priv->lock);

		priv->irq_window = jiffies;
		ret = request_threaded_irq(priv->spi->irq, NULL, cs42l67_irq,
					   IRQF_ONESHOT, "cs42l67", priv);
		if (ret) {
			dev_warn(priv->dev, "no jack interrupt (%d), polling\n",
				 ret);
		} else {
			priv->irq = priv->spi->irq;
			mutex_lock(&priv->lock);
			cs42l67_htd_masks(priv, 0xe0 & ~CS42L67_HTD_PLUG_MASK,
					  0xfb);
			mutex_unlock(&priv->lock);
			priv->polling = false;
		}
	}

	mutex_lock(&priv->lock);
	priv->jack_ready = true;
	mutex_unlock(&priv->lock);

	schedule_delayed_work(&priv->jack_work, 0);
	return 0;
}

static void cs42l67_component_remove(struct snd_soc_component *component)
{
	struct cs42l67 *priv = snd_soc_component_get_drvdata(component);

	if (!priv->has_jack)
		return;

	mutex_lock(&priv->lock);
	priv->jack_ready = false;
	if (priv->irq)
		cs42l67_htd_masks(priv, 0xe0, 0xfb);
	mutex_unlock(&priv->lock);

	if (priv->irq) {
		free_irq(priv->irq, priv);
		priv->irq = 0;
	}
	priv->polling = false;
	cancel_delayed_work_sync(&priv->jack_work);
}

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
	bool playback = substream->stream == SNDRV_PCM_STREAM_PLAYBACK;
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

	mutex_lock(&priv->lock);
	priv->rate = rate;
	priv->rate_code = code;
	priv->slot_bytes = bytes;

	if (playback) {
		if (!priv->core_on) {
			int ret = cs42l67_core_power_up(priv);

			if (ret) {
				mutex_unlock(&priv->lock);
				return ret;
			}
		}
		cs42l67_rx_start(priv);
	} else if (priv->adc_on) {
		cs42l67_set_rate(priv);
		regmap_update_bits(priv->regmap, CS42L67_XSP_PWR,
				   CS42L67_XSP_PWR_TX, CS42L67_XSP_PWR_TX);
		cs42l67_set_xsp_tx(priv);
		regmap_update_bits(priv->regmap, CS42L67_XSP_PWR,
				   CS42L67_XSP_PWR_TX, 0);
	}
	if (!playback)
		priv->cap_on = true;
	mutex_unlock(&priv->lock);

	return 0;
}

static int cs42l67_hw_free(struct snd_pcm_substream *substream,
			   struct snd_soc_dai *dai)
{
	struct cs42l67 *priv = snd_soc_component_get_drvdata(dai->component);
	bool playback = substream->stream == SNDRV_PCM_STREAM_PLAYBACK;

	mutex_lock(&priv->lock);
	if (playback && priv->play_on) {
		if (priv->hp_on)
			cs42l67_hp_off(priv);
		cs42l67_rx_stop(priv);
		cs42l67_core_maybe_power_down(priv);
	} else if (!playback && priv->cap_on) {
		priv->cap_on = false;
	}
	mutex_unlock(&priv->lock);

	return 0;
}

static int cs42l67_mute_stream(struct snd_soc_dai *dai, int mute, int stream)
{
	struct snd_soc_component *component = dai->component;
	struct cs42l67 *priv = snd_soc_component_get_drvdata(component);
	struct snd_soc_dapm_context *dapm = snd_soc_component_to_dapm(component);

	if (stream != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;

	mutex_lock(&priv->lock);
	if (!mute) {
		bool earpiece = priv->rcv_analog &&
				snd_soc_dapm_get_pin_status(dapm, "Earpiece");

		if (!earpiece && !priv->hp_on && !priv->rcv_on)
			cs42l67_hp_on(priv);
	} else if (priv->hp_on) {
		cs42l67_hp_off(priv);
	}
	mutex_unlock(&priv->lock);

	return 0;
}

static const struct snd_soc_dai_ops cs42l67_dai_ops = {
	.set_fmt = cs42l67_set_fmt,
	.hw_params = cs42l67_hw_params,
	.hw_free = cs42l67_hw_free,
	.mute_stream = cs42l67_mute_stream,
	.no_capture_mute = 1,
};

static struct snd_soc_dai_driver cs42l67_dai = {
	.name = "cs42l67-xsp",
	.playback = {
		.stream_name = "XSP Playback",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
	.capture = {
		.stream_name = "XSP Capture",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
	.ops = &cs42l67_dai_ops,
	.symmetric_rate = 1,
	.symmetric_sample_bits = 1,
};

static const struct snd_soc_component_driver cs42l67_component = {
	.probe = cs42l67_component_probe,
	.remove = cs42l67_component_remove,
	.controls = cs42l67_controls,
	.num_controls = ARRAY_SIZE(cs42l67_controls),
	.dapm_widgets = cs42l67_widgets,
	.num_dapm_widgets = ARRAY_SIZE(cs42l67_widgets),
	.dapm_routes = cs42l67_routes,
	.num_dapm_routes = ARRAY_SIZE(cs42l67_routes),
	.endianness = 1,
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
	mutex_init(&priv->lock);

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
		return dev_err_probe(dev, PTR_ERR(priv->mclk),
				     "failed to get MCLK\n");

	priv->ext_sw1 = devm_gpiod_get_optional(dev, "cirrus,ext-sw1",
						GPIOD_OUT_LOW);
	if (IS_ERR(priv->ext_sw1))
		return dev_err_probe(dev, PTR_ERR(priv->ext_sw1),
				     "failed to get ext-sw1 GPIO\n");

	priv->ext_sw2 = devm_gpiod_get_optional(dev, "cirrus,ext-sw2",
						GPIOD_OUT_LOW);
	if (IS_ERR(priv->ext_sw2))
		return dev_err_probe(dev, PTR_ERR(priv->ext_sw2),
				     "failed to get ext-sw2 GPIO\n");

	/* cirrus,mic-bias = <which bias, millivolts> */
	priv->mic_bias = 3;
	priv->bias_mv = 2700;
	if (!device_property_read_u32_array(dev, "cirrus,mic-bias", bias, 2)) {
		if (bias[0] > 4 || !(BIT(bias[0]) & (BIT(1) | BIT(3) | BIT(4))))
			return dev_err_probe(dev, -EINVAL,
					     "bias %u is not 1, 3 or 4\n",
					     bias[0]);
		priv->mic_bias = bias[0];
		priv->bias_mv = bias[1];
	}

	priv->rcv_analog = device_property_read_bool(dev, "cirrus,analog-receiver");
	priv->has_jack = spi->irq > 0 || priv->ext_sw1 || priv->ext_sw2;
	INIT_DELAYED_WORK(&priv->jack_work, cs42l67_jack_work);
	priv->slot_bytes = 2;
	priv->rate = CS42L67_DEFAULT_RATE;
	priv->rate_code = CS42L67_RATE_CODE_48K;
	priv->pga = CS42L67_DEFAULT_PGA;
	priv->capture = 1;
	priv->hp_vol = CS42L67_HP_VOL_DEFAULT;
	priv->hp_switch = 1;
	priv->rcv_vol = CS42L67_RCV_VOL_DEFAULT;

	ret = clk_prepare_enable(priv->mclk);
	if (ret)
		return dev_err_probe(priv->dev, ret, "failed to enable MCLK\n");

	ret = cs42l67_read_id(priv, id);
	if (ret) {
		clk_disable_unprepare(priv->mclk);
		return dev_err_probe(priv->dev, ret, "failed to read the ID\n");
	}

	if (id[0] != 0x42 || id[1] != 0xa6 || (id[2] & 0xf0) != 0x70) {
		clk_disable_unprepare(priv->mclk);
		return dev_err_probe(priv->dev, -ENODEV,
				     "unexpected ID %02x %02x %02x\n",
				     id[0], id[1], id[2]);
	}
	dev_info(priv->dev, "CS42L67, ID %02x %02x %02x\n", id[0], id[1], id[2]);

	if (priv->has_jack) {
		ret = cs42l67_core_init(priv);
		if (ret) {
			clk_disable_unprepare(priv->mclk);
			return ret;
		}
	} else {
		clk_disable_unprepare(priv->mclk);
	}

	ret = devm_add_action_or_reset(dev, cs42l67_core_power_down, priv);
	if (ret)
		return ret;

	if (priv->has_jack) {
		mutex_lock(&priv->lock);
		cs42l67_htd_on(priv);
		mutex_unlock(&priv->lock);
	}

	return devm_snd_soc_register_component(dev, &cs42l67_component,
					       &cs42l67_dai, 1);
}

static int cs42l67_resume(struct device *dev)
{
	struct cs42l67 *priv = dev_get_drvdata(dev);
	bool ready;

	if (!priv->has_jack)
		return 0;

	mutex_lock(&priv->lock);
	ready = priv->jack_ready;
	if (ready)
		priv->jack_state = -1;
	mutex_unlock(&priv->lock);

	if (ready)
		schedule_delayed_work(&priv->jack_work, 0);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(cs42l67_pm_ops, NULL, cs42l67_resume);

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
		.pm = pm_sleep_ptr(&cs42l67_pm_ops),
	},
	.id_table = cs42l67_spi_ids,
	.probe = cs42l67_spi_probe,
};
module_spi_driver(cs42l67_spi_driver);

MODULE_DESCRIPTION("Cirrus Logic CS42L67 codec driver");
MODULE_LICENSE("Dual MIT/GPL");
