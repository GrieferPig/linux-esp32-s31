// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple "Maggie" FPGA: the iPhone 7's loudspeaker frame
 *
 * The iPhone 7's loudspeakers and Taptic Engine sit behind a Lattice iCE5LP4K
 * FPGA ("Maggie") on SPI1 chip select 1. It provides the TDM clocks of MCA1
 * (fifteen 16-bit slots and ten idle bit clocks per frame, 12 MHz at
 * 48 kHz) and passes the bottom speaker's slot to its amplifier, a CS35L25
 * that the Always-On Processor drives, and the top speaker's slot to the
 * CS35L26 on the AP's I2C bus.
 *
 * The FPGA has no flash. Its bitstream is the payload of the restore image's
 * Firmware/Maggie/AppleMaggieFirmwareImage.im4p, and it is loaded the way
 * iOS loads it: CRESET_B low, the chip select low with eight clocks,
 * CRESET_B high, the image, then a CRC check, its read back, the re-sync and
 * wake-up commands, and dummy clocks until CDONE goes high. It then runs
 * while the AOP provides its MCLK and its enable.
 *
 * Its registers have 16-bit addresses and data. A write is {A_hi, A_lo, 0,
 * D_hi, D_lo, ...}, with the address counting up for bursts of up to 128
 * words, and a read is {A_hi, A_lo, 0x80}, followed by the value. Everything
 * below 0x7000 is write-only. The register port is slower than the
 * configuration port: above 6 MHz a read comes back one to three bits late,
 * so the registers are accessed at 4 MHz.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/soc/apple/aop-spuapp.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <sound/soc.h>

#define MAGGIE_CRC		0x70ac
#define MAGGIE_REG_VERSION	0x7000
#define MAGGIE_REG_ID		0x7002
#define MAGGIE_ID		0x2e8b
#define MAGGIE_REG_HZ		4000000
#define MAGGIE_LOAD_TRIES	5
#define MAGGIE_FW_WAITS		60	/* seconds for the root file system */

struct maggie {
	struct spi_device *spi;
	struct device *dev;
	struct gpio_desc *reset, *cdone;
	struct clk *mclk, *enable;
	struct apple_spuapp *spuapp;
	const char *fw_name;
	struct mutex lock;		/* loading the FPGA */
	struct delayed_work load_work;
	unsigned int load_waits;
	bool loaded;
};

static int maggie_xfer(struct maggie *mg, const void *tx, void *rx, size_t len, bool keep_cs)
{
	struct spi_transfer t = {
		.tx_buf = tx, .rx_buf = rx, .len = len, .cs_change = keep_cs,
	};
	struct spi_message m;

	spi_message_init_with_transfers(&m, &t, 1);
	return spi_sync_locked(mg->spi, &m);
}

/*
 * Apple's image ends with the CRC check and wake-up commands, 22 <CRC> 01 06
 * 00. The load sends them itself, with a read back of the CRC in between,
 * so they stay out of the image and the CRC comes from them. An image
 * without them is sent whole and checked against the known CRC.
 */
static size_t maggie_image_size(const struct firmware *fw, u16 *crc)
{
	const u8 *tail = fw->data + fw->size - 6;

	if (fw->size > 6 && tail[0] == 0x22 && tail[3] == 0x01 && tail[4] == 0x06 &&
	    !tail[5]) {
		*crc = get_unaligned_be16(tail + 1);
		return fw->size - 6;
	}
	*crc = MAGGIE_CRC;
	return fw->size;
}

static int maggie_load_once(struct maggie *mg, const struct firmware *fw)
{
	static const u8 crc_rd[] = { 0x01, 0x0c, 0x00, 0xff, 0xff };
	static const u8 resync[] = { 0x7e, 0xaa, 0x99, 0x7e, 0x01, 0x0b };
	static const u8 wakeup[] = { 0x01, 0x06 };
	u8 *buf, *crc, rx[5] = {};
	bool done = false;
	size_t size;
	int ret, i;
	u16 want;
	u32 back;

	/* 15 zero bytes of dummy clocks, then the CRC check command */
	buf = kzalloc(16 + 3, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	size = maggie_image_size(fw, &want);
	crc = buf + 16;
	crc[0] = 0x22;
	put_unaligned_be16(want, crc + 1);
	spi_bus_lock(mg->spi->controller);
	gpiod_set_value_cansleep(mg->reset, 1);			/* CRESET_B low */
	usleep_range(1000, 1500);
	ret = maggie_xfer(mg, buf, NULL, 1, true);		/* CS low, 8 clocks */
	udelay(1);
	gpiod_set_value_cansleep(mg->reset, 0);			/* SPI configuration mode */
	usleep_range(1000, 1500);
	ret = ret ?: maggie_xfer(mg, fw->data, NULL, size, true);
	ret = ret ?: maggie_xfer(mg, crc, NULL, 3, true);
	ret = ret ?: maggie_xfer(mg, crc_rd, rx, sizeof(crc_rd), true);
	ret = ret ?: maggie_xfer(mg, resync, NULL, sizeof(resync), true);
	ret = ret ?: maggie_xfer(mg, wakeup, NULL, sizeof(wakeup), true);
	for (i = 0; !ret && i < 5 && !done; i++) {
		ret = maggie_xfer(mg, buf, NULL, 15, true);	/* 120 dummy clocks */
		done = gpiod_get_value_cansleep(mg->cdone) == 1;
		if (!done)
			usleep_range(10000, 11000);
	}
	maggie_xfer(mg, NULL, NULL, 0, false);			/* CS high */
	spi_bus_unlock(mg->spi->controller);
	kfree(buf);
	if (ret)
		return ret;

	back = ((rx[2] << 16 | rx[3] << 8 | rx[4]) >> 6) & 0xffff;
	if (back != want)
		dev_warn(mg->dev, "CRC read back %#x, expected %#x\n", back, want);
	return done ? 0 : -EIO;
}

static int maggie_read(struct maggie *mg, u16 addr, u16 *val)
{
	u8 tx[5] = { addr >> 8, addr & 0xff, 0x80 }, rx[5];
	struct spi_transfer t = {
		.tx_buf = tx, .rx_buf = rx, .len = sizeof(tx), .speed_hz = MAGGIE_REG_HZ,
	};
	int ret = spi_sync_transfer(mg->spi, &t, 1);

	if (!ret)
		*val = rx[3] << 8 | rx[4];
	return ret;
}

static void maggie_load_work(struct work_struct *work)
{
	struct maggie *mg = container_of(to_delayed_work(work), struct maggie, load_work);
	const struct firmware *fw;
	int ret, i;

	ret = request_firmware_direct(&fw, mg->fw_name, mg->dev);
	if (ret == -ENOENT && ++mg->load_waits < MAGGIE_FW_WAITS) {
		schedule_delayed_work(&mg->load_work, HZ);	/* no root file system yet */
		return;
	}
	if (ret) {
		dev_err(mg->dev, "firmware %s: %d\n", mg->fw_name, ret);
		return;
	}

	mutex_lock(&mg->lock);
	for (i = 0; i < MAGGIE_LOAD_TRIES; i++) {
		ret = maggie_load_once(mg, fw);
		if (!ret)
			break;
	}
	if (ret) {
		dev_err(mg->dev, "configuration failed: %d\n", ret);
	} else {
		WRITE_ONCE(mg->loaded, true);
		dev_info(mg->dev, "FPGA configured (%zu bytes)\n", fw->size);
	}
	mutex_unlock(&mg->lock);
	release_firmware(fw);
}

static int maggie_wait_loaded(struct maggie *mg)
{
	int i;

	for (i = 0; i < 100 && !READ_ONCE(mg->loaded); i++)
		msleep(50);
	return READ_ONCE(mg->loaded) ? 0 : -ENODEV;
}

/* The AOP's MCLK and enable for the FPGA, and the frame with them */
static int maggie_power(struct maggie *mg, bool on)
{
	int ret;

	if (!on) {
		clk_disable_unprepare(mg->enable);
		clk_disable_unprepare(mg->mclk);
		return 0;
	}
	ret = clk_prepare_enable(mg->mclk);
	if (ret)
		return ret;
	ret = clk_prepare_enable(mg->enable);
	if (ret)
		clk_disable_unprepare(mg->mclk);
	return ret;
}

static int maggie_frame_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kc,
			      int event)
{
	struct maggie *mg = snd_soc_component_get_drvdata(snd_soc_dapm_to_component(w->dapm));
	u16 id = 0, ver = 0;
	int ret;

	if (!SND_SOC_DAPM_EVENT_ON(event))
		return maggie_power(mg, false);

	ret = maggie_wait_loaded(mg);
	if (ret)
		return ret;
	ret = maggie_power(mg, true);
	if (ret)
		return ret;
	/* the first read after the enable returns 0 */
	maggie_read(mg, MAGGIE_REG_VERSION, &ver);
	if (!maggie_read(mg, MAGGIE_REG_ID, &id) && id != MAGGIE_ID) {
		maggie_read(mg, MAGGIE_REG_VERSION, &ver);
		dev_warn(mg->dev, "ID %#06x, version %#06x\n", id, ver);
	}
	return 0;
}

/* The bottom speaker's amplifier, which the AOP drives */
static int maggie_bottom_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kc,
			       int event)
{
	struct maggie *mg = snd_soc_component_get_drvdata(snd_soc_dapm_to_component(w->dapm));

	return apple_spuapp_amp_state(mg->spuapp, "btmspk",
				      SND_SOC_DAPM_EVENT_ON(event) ? APPLE_SPUAPP_AMP_PLAY :
								     APPLE_SPUAPP_AMP_OFF);
}

static const struct snd_soc_dapm_widget maggie_widgets[] = {
	SND_SOC_DAPM_AIF_IN("TDM RX", "Speaker Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_PGA_E("Frame", SND_SOC_NOPM, 0, 0, NULL, 0, maggie_frame_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUT_DRV_E("Bottom Amp", SND_SOC_NOPM, 0, 0, NULL, 0, maggie_bottom_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("BOTSPK"),
	SND_SOC_DAPM_OUTPUT("TDMOUT"),
};

static const struct snd_soc_dapm_route maggie_routes[] = {
	{ "Frame", NULL, "TDM RX" },
	{ "Bottom Amp", NULL, "Frame" },
	{ "BOTSPK", NULL, "Bottom Amp" },
	{ "TDMOUT", NULL, "Frame" },
};

static const struct snd_soc_component_driver maggie_component = {
	.name = "maggie",
	.dapm_widgets = maggie_widgets,
	.num_dapm_widgets = ARRAY_SIZE(maggie_widgets),
	.dapm_routes = maggie_routes,
	.num_dapm_routes = ARRAY_SIZE(maggie_routes),
	.endianness = 1,
};

static struct snd_soc_dai_driver maggie_dai = {
	.name = "maggie-tdm",
	.playback = {
		.stream_name = "Speaker Playback",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
};

static int maggie_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct maggie *mg;
	int ret;

	mg = devm_kzalloc(dev, sizeof(*mg), GFP_KERNEL);
	if (!mg)
		return -ENOMEM;
	mg->spi = spi;
	mg->dev = dev;
	mutex_init(&mg->lock);
	INIT_DELAYED_WORK(&mg->load_work, maggie_load_work);
	spi_set_drvdata(spi, mg);

	ret = of_property_read_string(dev->of_node, "firmware-name", &mg->fw_name);
	if (ret)
		return dev_err_probe(dev, ret, "firmware-name\n");
	mg->spuapp = devm_apple_spuapp_get(dev);
	if (IS_ERR(mg->spuapp))
		return dev_err_probe(dev, PTR_ERR(mg->spuapp), "AOP SPUApp service\n");
	mg->mclk = devm_clk_get(dev, "mclk");
	if (IS_ERR(mg->mclk))
		return dev_err_probe(dev, PTR_ERR(mg->mclk), "MCLK\n");
	mg->enable = devm_clk_get(dev, "enable");
	if (IS_ERR(mg->enable))
		return dev_err_probe(dev, PTR_ERR(mg->enable), "enable\n");
	/* iOS holds the FPGA in reset (CRESET_B low) until it loads it */
	mg->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(mg->reset))
		return dev_err_probe(dev, PTR_ERR(mg->reset), "reset GPIO\n");
	mg->cdone = devm_gpiod_get(dev, "cdone", GPIOD_IN);
	if (IS_ERR(mg->cdone))
		return dev_err_probe(dev, PTR_ERR(mg->cdone), "CDONE GPIO\n");

	ret = devm_snd_soc_register_component(dev, &maggie_component, &maggie_dai, 1);
	if (ret)
		return ret;
	schedule_delayed_work(&mg->load_work, 0);
	return 0;
}

static void maggie_remove(struct spi_device *spi)
{
	struct maggie *mg = spi_get_drvdata(spi);

	cancel_delayed_work_sync(&mg->load_work);
}

static const struct of_device_id maggie_of_match[] = {
	{ .compatible = "apple,t8010-maggie" },
	{}
};
MODULE_DEVICE_TABLE(of, maggie_of_match);

static const struct spi_device_id maggie_spi_id[] = {
	{ "t8010-maggie" },
	{}
};
MODULE_DEVICE_TABLE(spi, maggie_spi_id);

static struct spi_driver maggie_driver = {
	.driver = {
		.name = "apple-maggie",
		.of_match_table = maggie_of_match,
	},
	.id_table = maggie_spi_id,
	.probe = maggie_probe,
	.remove = maggie_remove,
};
module_spi_driver(maggie_driver);

MODULE_DESCRIPTION("Apple Maggie FPGA (iPhone 7 loudspeakers)");
MODULE_LICENSE("Dual MIT/GPL");
