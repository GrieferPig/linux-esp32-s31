// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Cirrus Logic CS42L75 audio codec on SPI, as the iPhone XR has it
 *
 * The XR's speaker amplifiers sit on the codec's ASP1, which the codec's
 * speaker protection DSP (CLP) drives; the SoC's playback arrives on its
 * ASP3, from MCA switch pin 0, with the codec providing that port's clocks.
 * This driver starts the codec the way iOS (AppleCS42L75Audio,
 * AppleCSSPIv2Audio) does for the speakers: its clocks and power, the CLP
 * with its firmware, then the path from ASP3 through the mixer to the top
 * amplifier's slot on ASP1. It is not an ASoC component yet: the speaker
 * card's amplifiers and the MCA are, and the codec runs from probe on.
 *
 * The SPI side is a byte-command bridge: 0x80 + 24-bit register address,
 * 0x81 + 16-bit count, 0xb5 + data (write, byte mode), 0xc6 (read, byte
 * mode), 0x90 status (0x10 bus write ready, 0x80 SPI ready, 0x40 read
 * ready), 0xa1 bridge control (0x40 address auto-increment, 0x20 bridge PLL,
 * 0x04 control I2C), 0x91 bridge control read. Codec registers are
 * page << 16 | register, little-endian on the wire.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/unaligned.h>
#include <linux/spi/spi.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

#define CMD_ADDR	0x80
#define CMD_COUNT	0x81
#define CMD_STATUS	0x90
#define CMD_CTRL_RD	0x91
#define CMD_CTRL_WR	0xa1
#define CMD_WRITE_B	0xb5
#define CMD_READ_B	0xc6

#define ST_WRITE_OK	0x90
#define ST_READ_OK	0x50

#define CTRL_AUTOINC	0x40

#define POLLS		10
/*
 * Once the codec runs on MCLK (12 MHz) instead of its oscillator, its SPI
 * bridge no longer keeps up with a 12 MHz bus: reads return the byte of the
 * read before, and the start fails at random. At a third of MCLK it is exact.
 */
#define CS42L75_MAX_SPI_HZ	4000000

struct cs42l75 {
	struct clk *mclk, *mclk2;
	struct spi_device *spi;
	struct gpio_desc *reset;
	struct mutex lock;
	u8 ctrl;
	u8 tx[64], rx[64];
	bool mclk2_on;
};

static int cs42l75_xfer(struct cs42l75 *cs, size_t len)
{
	struct spi_transfer t = { .tx_buf = cs->tx, .rx_buf = cs->rx, .len = len };

	return spi_sync_transfer(cs->spi, &t, 1);
}

/* Status bytes answer in the slot after each 0x90 */
static bool cs42l75_status_ok(struct cs42l75 *cs, size_t from, size_t len, u8 want)
{
	size_t i;

	for (i = from; i + 1 < len; i += 2)
		if (cs->tx[i] == CMD_STATUS && (cs->rx[i + 1] & want) == want)
			return true;
	return false;
}

static size_t cs42l75_put_polls(struct cs42l75 *cs, size_t n, int count)
{
	while (count--) {
		cs->tx[n++] = CMD_STATUS;
		cs->tx[n++] = 0;
	}
	return n;
}

static int cs42l75_read(struct cs42l75 *cs, u32 reg, u8 *val);

static int cs42l75_write_raw(struct cs42l75 *cs, u32 reg, u8 val);

/* A write whose status replies were missed still counts if it reads back right */
static int cs42l75_write(struct cs42l75 *cs, u32 reg, u8 val)
{
	u8 back;
	int ret = cs42l75_write_raw(cs, reg, val);

	if (ret != -EIO)
		return ret;
	if (cs42l75_read(cs, reg, &back))
		return ret;
	return back == val ? 0 : ret;
}

static int cs42l75_write_raw(struct cs42l75 *cs, u32 reg, u8 val)
{
	struct spi_transfer t[2] = {};
	struct spi_message m;
	size_t n = 0, d;
	int ret, retry;

	guard(mutex)(&cs->lock);
	cs->tx[n++] = CMD_ADDR;
	cs->tx[n++] = reg;
	cs->tx[n++] = reg >> 8;
	cs->tx[n++] = reg >> 16;
	cs->tx[n++] = CMD_COUNT;
	cs->tx[n++] = 1;
	cs->tx[n++] = 0;
	n = cs42l75_put_polls(cs, n, POLLS);
	d = n;
	cs->tx[n++] = CMD_WRITE_B;
	cs->tx[n++] = val;
	n = cs42l75_put_polls(cs, n, POLLS);

	t[0].tx_buf = cs->tx;
	t[0].rx_buf = cs->rx;
	t[0].len = d;
	t[0].cs_change = 0;
	t[1].tx_buf = cs->tx + d;
	t[1].rx_buf = cs->rx + d;
	t[1].len = n - d;
	spi_message_init_with_transfers(&m, t, 2);
	ret = spi_sync(cs->spi, &m);
	if (ret)
		return ret;
	for (retry = 0; retry < 5; retry++) {
		if (cs42l75_status_ok(cs, 7, d, ST_WRITE_OK) &&
		    cs42l75_status_ok(cs, d + 2, n, ST_WRITE_OK))
			return 0;
		n = cs42l75_put_polls(cs, 0, POLLS);
		ret = cs42l75_xfer(cs, n);
		if (ret)
			return ret;
		if (cs42l75_status_ok(cs, 0, n, ST_WRITE_OK))
			return 0;
	}
	dev_warn(&cs->spi->dev, "write %#08x: status not OK\n", reg);
	return -EIO;
}

/*
 * A register read as iOS does it, in one chip select assertion: the address
 * and count, then 0xc6 "read" commands whose reply bytes are only status,
 * re-polled ("00 00 00 00 c6 00") until the last status has 0x50; then a
 * second transfer of three bytes whose FIRST reply byte is the value. (The
 * reply bytes of the first transfer still hold the previous value.)
 */
static int cs42l75_read(struct cs42l75 *cs, u32 reg, u8 *val)
{
	static const u8 head[] = { CMD_ADDR, 0, 0, 0, CMD_COUNT, 1, 0, CMD_READ_B, 0, 0, 0,
				   CMD_READ_B, 0 };
	static const u8 repoll[] = { 0, 0, 0, 0, CMD_READ_B, 0 };
	struct spi_transfer t[2] = {};
	int ret, polls, k;
	size_t n;

	guard(mutex)(&cs->lock);
	for (polls = 0; polls <= 24; polls = polls ? polls * 2 : 3) {
		memcpy(cs->tx, head, sizeof(head));
		cs->tx[1] = reg;
		cs->tx[2] = reg >> 8;
		cs->tx[3] = reg >> 16;
		n = sizeof(head);
		for (k = 0; k < polls; k++) {
			memcpy(cs->tx + n, repoll, sizeof(repoll));
			n += sizeof(repoll);
		}
		memset(cs->tx + n, 0, 3);
		t[0].tx_buf = cs->tx;
		t[0].rx_buf = cs->rx;
		t[0].len = n;
		t[1].tx_buf = cs->tx + n;
		t[1].rx_buf = cs->rx + n;
		t[1].len = 3;
		ret = spi_sync_transfer(cs->spi, t, 2);
		if (ret)
			return ret;
		if ((cs->rx[n - 1] & ST_READ_OK) == ST_READ_OK) {
			*val = cs->rx[n];
			return 0;
		}
	}
	dev_warn(&cs->spi->dev, "read %#08x: not ready (%#x)\n", reg, cs->rx[n - 1]);
	return -EIO;
}

static int cs42l75_update(struct cs42l75 *cs, u32 reg, u8 mask, u8 val)
{
	u8 old;
	int ret;

	ret = cs42l75_read(cs, reg, &old);
	if (ret)
		return ret;
	return cs42l75_write(cs, reg, (old & ~mask) | (val & mask));
}

/*
 * The bridge init, as iOS does it: one chip select assertion for "a1 v",
 * then "90 00" polls 1 ms apart until the status has all of want, then
 * (optionally) "a1 v2", chip select released only at the end.
 */
static int cs42l75_held(struct cs42l75 *cs, u8 v, u8 want, int polls, int v2)
{
	struct spi_transfer *t;
	struct spi_message m;
	u8 *buf;
	int i, n = polls + 1 + (v2 >= 0), ret, hit = -1;

	t = kcalloc(n, sizeof(*t), GFP_KERNEL);
	buf = kzalloc(4 * n, GFP_KERNEL);
	if (!t || !buf) {
		kfree(t);
		kfree(buf);
		return -ENOMEM;
	}
	spi_message_init(&m);
	for (i = 0; i < n; i++) {
		u8 *tx = buf + 4 * i;

		if (i == 0) {
			tx[0] = CMD_CTRL_WR;
			tx[1] = v;
		} else if (v2 >= 0 && i == n - 1) {
			tx[0] = CMD_CTRL_WR;
			tx[1] = v2;
		} else {
			tx[0] = CMD_STATUS;
			t[i].delay.value = 1000;
			t[i].delay.unit = SPI_DELAY_UNIT_USECS;
		}
		t[i].tx_buf = tx;
		t[i].rx_buf = tx + 2;
		t[i].len = 2;
		spi_message_add_tail(&t[i], &m);
	}
	scoped_guard(mutex, &cs->lock)
		ret = spi_sync(cs->spi, &m);
	for (i = 1; !ret && i < n; i++)
		if (buf[4 * i] == CMD_STATUS && (buf[4 * i + 3] & want) == want) {
			hit = i;
			break;
		}
	dev_dbg(&cs->spi->dev, "a1 %02x: %s after %d polls (last status %02x)\n", v,
		hit > 0 ? "ok" : "no", hit, buf[4 * (n - 1 - (v2 >= 0)) + 3]);
	kfree(t);
	kfree(buf);
	if (ret)
		return ret;
	return hit > 0 ? 0 : -ETIMEDOUT;
}

/*
 * Reset and identify, as iOS's enableAudioHW starts on the CS42L75. iOS
 * skips the SPI bridge's PLL and I2C steps for this codec (its "uses bridge
 * PLL" check returns false), so the bridge control register is only ever
 * written as 0x50 / 0x40 by the bridge init.
 */
static int cs42l75_wake(struct cs42l75 *cs)
{
	u8 id[4];
	int ret;

	if (cs->reset) {
		gpiod_set_value_cansleep(cs->reset, 1);
		usleep_range(10000, 11000);
		gpiod_set_value_cansleep(cs->reset, 0);
		usleep_range(5000, 6000);
	}
	cs->ctrl = 0;

	ret = cs42l75_read(cs, 0x000000, &id[0]);
	if (!ret)
		ret = cs42l75_read(cs, 0x000001, &id[1]);
	if (!ret)
		ret = cs42l75_read(cs, 0x000002, &id[2]);
	if (!ret)
		ret = cs42l75_read(cs, 0x000004, &id[3]);
	if (ret)
		return ret;
	if (id[0] != 0x42 || id[1] != 0xa7 || id[2] != 0x50)
		return -ENODEV;
	dev_info(&cs->spi->dev, "CS42L75 revision %02x\n", id[3]);
	return 0;
}

/* Router sources: ASP3 RX channel n (ch8 0x3a and ch9 0x3b feed the mixer) */
#define CS42L75_SRC_ASP3_RX(n)	(0x32 + (n))

struct cs42l75_op {
	char kind;	/* 'W' write, 'M' update, 'R' read, 'B' bridge init */
	u32 reg;
	u8 mask, val;
};

/*
 * Clocks and power, as iOS starts the codec awake: off its internal
 * oscillator onto MCLK1 (the SoC's MCA, switch pin 0), the bridge, power,
 * then Cirrus's fixed patch.
 */
static const struct cs42l75_op cs42l75_power_ops[] = {
	{ 'M', 0x020000, 0x31, 0x10 }, { 'M', 0x000005, 0x06, 0x00 },	/* MCLK1 */
	{ 'B' },					/* bridge init */
	{ 'M', 0x010000, 0x01, 0x00 },			/* PDN_ALL off */
	{ 'M', 0x020000, 0x08, 0x00 }, { 'M', 0x010000, 0x10, 0x10 },	/* RCO off */
	{ 'M', 0x000007, 0x02, 0x00 }, { 'W', 0x00000f, 0, 0x99 },
	{ 'W', 0x12002d, 0, 0x66 }, { 'W', 0x13002d, 0, 0x66 },
	{ 'W', 0x00000f, 0, 0x00 }, { 'W', 0x03000f, 0, 0x00 },
};

/* The speaker path, as iOS plays through the top speaker */
static const struct cs42l75_op cs42l75_speaker_ops[] = {
	/* ASP1, the amplifiers' bus: codec master, 12 MHz, 250 BCLK a frame */
	{ 'M', 0x000011, 0x03, 0x02 }, { 'M', 0x010000, 0x02, 0x02 },
	{ 'M', 0x01000c, 0x20, 0x20 }, { 'M', 0x010011, 0x03, 0x00 },
	{ 'M', 0x410014, 0x04, 0x00 },
	{ 'W', 0x020001, 0, 0x01 }, { 'W', 0x020002, 0, 0x01 }, { 'W', 0x020003, 0, 0x00 },
	{ 'W', 0x020004, 0, 0xf9 }, { 'W', 0x020005, 0, 0x38 }, { 'W', 0x020006, 0, 0x82 },
	{ 'M', 0x410014, 0x04, 0x04 }, { 'M', 0x010011, 0x03, 0x03 },
	/* TX ch1, the amplifier's slot 1, with both enables (iOS) */
	{ 'W', 0x410001, 0, 0x10 }, { 'W', 0x41000b, 0, 0x0d },
	/*
	 * ASP3, the SoC's (MCA pin 0), as iOS plays: the codec drives the
	 * clocks (setup registers at 0x020001 + 6 * (ASP - 1)), 250 BCLK a
	 * frame; the SoC's samples arrive on RX channels 8 and 9 at bit clocks
	 * 192 and 208, 16-bit; channels 0 and 1 stay off.
	 */
	{ 'W', 0x02000d, 0, 0x01 }, { 'W', 0x02000e, 0, 0x01 }, { 'W', 0x02000f, 0, 0x00 },
	{ 'W', 0x020010, 0, 0xf9 }, { 'W', 0x020011, 0, 0x38 }, { 'W', 0x020012, 0, 0x82 },
	{ 'W', 0x460008, 0, 0xc0 }, { 'W', 0x460012, 0, 0x05 },
	{ 'W', 0x460009, 0, 0xd0 }, { 'W', 0x460013, 0, 0x05 },
	{ 'W', 0x46000a, 0, 0x02 }, { 'W', 0x46000b, 0, 0x02 },
	{ 'M', 0x010009, 0x10, 0x10 },			/* ASP3 SDIN on */
	/*
	 * iOS's route, through the codec's hardware mixer: ASP3 RX ch9 (slot
	 * 13, the top speaker) into mixer input 0, ch8 (the bottom) into input
	 * 2; the mixer's outputs 0x58 / 0x59 to ASP1 TX ch1 (the top amplifier)
	 * and ch0.
	 */
	{ 'W', 0x32002a, 0, 0x3b }, { 'W', 0x300000, 0, 0x00 },
	{ 'W', 0x32002c, 0, 0x3a }, { 'W', 0x300002, 0, 0x00 }, { 'W', 0x300003, 0, 0x00 },
	{ 'M', 0x010004, 0x20, 0x20 },			/* mixer on */
	{ 'W', 0x320001, 0, 0x58 }, { 'W', 0x320000, 0, 0x59 },
	{ 'W', 0x41000a, 0, 0x0d },
	/*
	 * The Taptic Engine: the SoC's third channel (ASP3 RX ch7, slot 14 at
	 * bit clock 224) straight to ASP1 TX ch2 at bit clock 0xa0 (slot 10),
	 * where the AOP's 'arc ' amplifier listens (its RX location in the AOP
	 * firmware's amplifier table). The actuator's amplifier is the AOP's
	 * to switch; here it only gets its samples.
	 */
	{ 'W', 0x460007, 0, 0xe0 }, { 'W', 0x460011, 0, 0x05 },
	{ 'W', 0x320002, 0, CS42L75_SRC_ASP3_RX(7) },
	{ 'W', 0x410002, 0, 0xa0 }, { 'W', 0x41000c, 0, 0x0d },
	/* tdmC(TopS) */
	{ 'W', 0x410014, 0, 0x04 }, { 'M', 0x010009, 0x03, 0x03 },
	{ 'R', 0x030006 }, { 'R', 0x030005 },
	{ 'M', 0x030046, 0x0f, 0x00 }, { 'M', 0x030045, 0x1f, 0x00 },
	{ 'M', 0x000005, 0x20, 0x20 },			/* iOS, while audio plays */
};

static int cs42l75_run(struct cs42l75 *cs, const struct cs42l75_op *ops, int n)
{
	u8 v;
	int i, ret;

	for (i = 0; i < n; i++) {
		const struct cs42l75_op *op = &ops[i];

		switch (op->kind) {
		case 'W':
			ret = cs42l75_write(cs, op->reg, op->val);
			break;
		case 'M':
			ret = cs42l75_update(cs, op->reg, op->mask, op->val);
			break;
		case 'B':
			ret = cs42l75_held(cs, 0x50, ST_WRITE_OK, 49, CTRL_AUTOINC);
			break;
		default:
			ret = cs42l75_read(cs, op->reg, &v);
			break;
		}
		if (ret) {
			dev_err(&cs->spi->dev, "step %d (%c %#08x): %d\n", i, op->kind, op->reg,
				ret);
			return ret;
		}
	}
	return 0;
}

/*
 * The speaker protection core (CLP), the DSP that owns ASP1, the
 * amplifiers' bus: it runs only once its firmware is in the codec's DSP
 * memory. Apple ships it in the IPSW as Firmware/N841_CallanFirmware.im4p
 * (HapticsFirmware: PRAM0/1, XRAM0/1); Orchard's firmware recipe turns that
 * into "CLP1", u32 count, then per section u32 word address, u32 length in
 * bytes and the bytes.
 */
#define CLP_FW_NAME	"apple/cs42l75-clp.bin"
#define CLP_CHUNK	0x80
#define CLP_POLLS	10

/* One section, as iOS writes it: header, then B2 + 0x80 bytes chunks, one CS assertion */
static int cs42l75_bulk_write(struct cs42l75 *cs, u32 addr, const u8 *data, size_t len)
{
	size_t chunks = len / CLP_CHUNK, hlen = 7 + 2 * CLP_POLLS;
	size_t clen = 1 + CLP_CHUNK + 2 * CLP_POLLS;
	struct spi_transfer *t;
	struct spi_message m;
	u8 *tx, *rx;
	size_t i, k, words = len / 4;
	int ret = 0;

	if (!len || len % CLP_CHUNK || words > 0xffff)
		return -EINVAL;
	t = kcalloc(chunks + 1, sizeof(*t), GFP_KERNEL);
	tx = kzalloc(hlen + chunks * clen, GFP_KERNEL);
	rx = kzalloc(hlen + chunks * clen, GFP_KERNEL);
	if (!t || !tx || !rx) {
		ret = -ENOMEM;
		goto out;
	}
	tx[0] = CMD_ADDR;
	tx[1] = addr;
	tx[2] = addr >> 8;
	tx[3] = addr >> 16;
	tx[4] = CMD_COUNT;
	tx[5] = words;
	tx[6] = words >> 8;
	for (k = 0; k < CLP_POLLS; k++)
		tx[7 + 2 * k] = CMD_STATUS;
	spi_message_init(&m);
	t[0].tx_buf = tx;
	t[0].rx_buf = rx;
	t[0].len = hlen;
	spi_message_add_tail(&t[0], &m);
	for (i = 0; i < chunks; i++) {
		u8 *c = tx + hlen + i * clen;

		c[0] = 0xb2;
		memcpy(c + 1, data + i * CLP_CHUNK, CLP_CHUNK);
		for (k = 0; k < CLP_POLLS; k++)
			c[1 + CLP_CHUNK + 2 * k] = CMD_STATUS;
		t[i + 1].tx_buf = c;
		t[i + 1].rx_buf = rx + hlen + i * clen;
		t[i + 1].len = clen;
		spi_message_add_tail(&t[i + 1], &m);
	}
	scoped_guard(mutex, &cs->lock)
		ret = spi_sync(cs->spi, &m);
	if (ret)
		goto out;
	/* each part needs one status reply with 0x90 after its polls */
	for (i = 0; i <= chunks; i++) {
		size_t off = i ? hlen + (i - 1) * clen + 1 + CLP_CHUNK : 7;
		bool ok = false;

		for (k = 0; k < CLP_POLLS; k++)
			ok |= (rx[off + 2 * k + 1] & 0x90) == 0x90;
		if (!ok) {
			dev_err(&cs->spi->dev, "CLP load %#x: part %zu not acknowledged\n",
				addr, i);
			ret = -EIO;
			break;
		}
	}
out:
	kfree(t);
	kfree(tx);
	kfree(rx);
	return ret;
}

static int cs42l75_poll(struct cs42l75 *cs, u32 reg, u8 mask, const u8 *ok, int nok, int tries,
			u8 *last)
{
	int i, k;

	for (i = 0; i < tries; i++) {
		if (cs42l75_read(cs, reg, last))
			*last = 0xff;
		else
			for (k = 0; k < nok; k++)
				if ((*last & mask) == ok[k])
					return 0;
		usleep_range(1000, 1200);
	}
	return -ETIMEDOUT;
}

/*
 * Load the CLP firmware and start the CLP, as iOS's firmware download and
 * _enableCLP do. CLP state (0x02001a low nibble): 2 running, 3-5 booted.
 */
static int cs42l75_clp_boot(struct cs42l75 *cs)
{
	struct device *dev = &cs->spi->dev;
	static const u8 booted[] = { 2, 3, 4, 5 }, bit4[] = { 0x10 };
	const struct firmware *fw;
	const u8 *p, *end;
	u8 r, st;
	u32 n, i;
	int ret;

	ret = request_firmware(&fw, CLP_FW_NAME, dev);
	if (ret)
		return ret;
	p = fw->data;
	end = fw->data + fw->size;
	if (fw->size < 8 || memcmp(p, "CLP1", 4)) {
		ret = -EINVAL;
		goto out;
	}
	n = get_unaligned_le32(p + 4);
	p += 8;

	/* halt and prepare the DSP for the download (iOS's sequence) */
	ret = cs42l75_update(cs, 0x010001, 0x1c, 0x00) ?:
	      cs42l75_update(cs, 0x010001, 0x20, 0x20) ?:
	      cs42l75_update(cs, 0x010001, 0x03, 0x01) ?:
	      cs42l75_update(cs, 0x010001, 0x18, 0x08);
	if (ret)
		goto out;
	if (cs42l75_poll(cs, 0x03000c, 0x10, bit4, 1, 50, &st))
		dev_warn(dev, "CLP: DSP not ready for download (03000c %02x)\n", st);

	for (i = 0; i < n; i++) {
		u32 addr, len;

		if (end - p < 8) {
			ret = -EINVAL;
			goto out;
		}
		addr = get_unaligned_le32(p);
		len = get_unaligned_le32(p + 4);
		p += 8;
		if (end - p < len) {
			ret = -EINVAL;
			goto out;
		}
		ret = cs42l75_bulk_write(cs, addr, p, len);
		if (ret)
			goto out;
		p += len;
	}
	ret = cs42l75_write(cs, 0x320086, 0x0b) ?:
	      cs42l75_update(cs, 0x010001, 0x03, 0x02) ?:
	      cs42l75_update(cs, 0x010001, 0x20, 0x00);
	if (ret)
		goto out;

	/* start (iOS _enableCLP): enable, release, wait for the boot */
	ret = cs42l75_read(cs, 0x010001, &r);
	if (!ret && !(r & 0x08))
		ret = cs42l75_write(cs, 0x010001, r | 0x08);
	if (!ret)
		ret = cs42l75_write(cs, 0x010001, (r | 0x08) & ~0x10);
	if (ret)
		goto out;
	ret = cs42l75_poll(cs, 0x02001a, 0x0f, booted, ARRAY_SIZE(booted), 11, &st);
	if (ret) {
		dev_err(dev, "CLP did not boot (state %02x)\n", st);
		goto out;
	}
	/* first start: clock doubler (on MCLK2), CLP ready, release */
	ret = cs42l75_update(cs, 0x010017, 0x02, 0x00) ?:
	      cs42l75_update(cs, 0x010017, 0x02, 0x02) ?:
	      cs42l75_update(cs, 0x010001, 0x07, 0x02) ?:
	      cs42l75_update(cs, 0x010001, 0x10, 0x10);
out:
	release_firmware(fw);
	return ret;
}

/*
 * Recording from the four microphones, each on its own ADC, as iOS records
 * a video: 48 kHz on ASP2, the codec providing its clocks, the samples
 * 24-bit in slots 0-3 (ADC1-4) of a 96-clock frame, which the SoC's MCA
 * takes on switch port 4. On the iPhone XR: ADC1 the main microphone
 * (bottom, left of the connector), ADC2 the rear one by the camera, ADC3
 * the front one at the earpiece, ADC4 the one by the loudspeaker. A voice
 * memo uses only the main microphone, ADC1 in slot 0.
 */
struct cs42l75_reg {
	u32 reg;
	u8 val;
};

/* What iOS has in the ADC and filter pages while it records (gain, HPF) */
static const struct cs42l75_reg cs42l75_record_regs[] = {
	/* ADC2-4, as iOS sets them up for a video */
	{ 0x030004, 0xf0 },
	{ 0x030019, 0x03 },
	{ 0x030023, 0x03 },
	{ 0x030027, 0x10 },
	{ 0x030049, 0x1f },
	{ 0x140002, 0x3c },
	{ 0x140004, 0x70 },
	{ 0x140005, 0x3c },
	{ 0x140007, 0x70 },
	{ 0x140008, 0x01 },
	{ 0x140009, 0x8b },
	{ 0x14000b, 0x05 },
	{ 0x14000c, 0xf6 },
	{ 0x14000d, 0x05 },
	{ 0x14000e, 0xf6 },
	{ 0x140010, 0x03 },
	{ 0x14001b, 0x02 },
	{ 0x14001c, 0x0f },
	{ 0x14001d, 0x28 },
	{ 0x14001e, 0x2d },
	{ 0x14001f, 0x05 },
	{ 0x140020, 0x40 },
	{ 0x140021, 0x0c },
	{ 0x140022, 0x10 },
	{ 0x140024, 0x15 },
	{ 0x140026, 0x0f },
	{ 0x140027, 0x80 },
	{ 0x140028, 0x17 },
	{ 0x140029, 0x30 },
	{ 0x140032, 0x01 },
	{ 0x140033, 0x8b },
	{ 0x14003a, 0x03 },
	{ 0x140045, 0x02 },
	{ 0x14004a, 0x40 },
	{ 0x150002, 0x24 },
	{ 0x150004, 0x40 },
	{ 0x150005, 0x40 },
	{ 0x150006, 0x33 },
	{ 0x150011, 0x03 },
	{ 0x150017, 0x20 },
};

static struct cs42l75 *cs42l75_from_widget(struct snd_soc_dapm_widget *w)
{
	return snd_soc_component_get_drvdata(snd_soc_dapm_to_component(w->dapm));
}

static int cs42l75_micbias_event(struct snd_soc_dapm_widget *w,
				 struct snd_kcontrol *kcontrol, int event)
{
	struct cs42l75 *cs = cs42l75_from_widget(w);

	if (SND_SOC_DAPM_EVENT_ON(event)) {
		int ret = cs42l75_write(cs, 0x01000a, 0xaa);	/* bias 1-4 */

		usleep_range(10000, 11000);
		return ret;
	}
	return cs42l75_write(cs, 0x01000a, 0x00);
}

static int cs42l75_adc_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct cs42l75 *cs = cs42l75_from_widget(w);
	int i, ret;

	if (!SND_SOC_DAPM_EVENT_ON(event))
		return cs42l75_update(cs, 0x010003, 0x0f, 0x0f);	/* ADC1-4 down */
	for (i = 0; i < ARRAY_SIZE(cs42l75_record_regs); i++) {
		ret = cs42l75_write(cs, cs42l75_record_regs[i].reg, cs42l75_record_regs[i].val);
		if (ret)
			return ret;
	}
	return cs42l75_update(cs, 0x010003, 0x0f, 0x00);		/* ADC1-4 up */
}

static int cs42l75_asp2_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kcontrol, int event)
{
	static const u8 setup[] = { 0x30, 0x7d, 0x00, 0x5f, 0x38, 0x82 };
	struct cs42l75 *cs = cs42l75_from_widget(w);
	int i, ret = 0;

	if (!SND_SOC_DAPM_EVENT_ON(event)) {
		for (i = 0; !ret && i < 4; i++)
			ret = cs42l75_write(cs, 0x32000a + i, 0x00);
		return ret ?: cs42l75_update(cs, 0x010009, 0x08, 0x00);
	}
	/* ASP2: N/M 0x30/0x7d of 12 MHz, 96 clocks a frame, the codec master */
	for (i = 0; !ret && i < ARRAY_SIZE(setup); i++)
		ret = cs42l75_write(cs, 0x020007 + i, setup[i]);
	/* TX ch0-3 at clocks 0, 24, 48, 72, 24-bit, from ADC1-4 */
	for (i = 0; !ret && i < 4; i++)
		ret = cs42l75_write(cs, 0x420000 + i, 24 * i) ?:
		      cs42l75_write(cs, 0x42000a + i, 0x06) ?:
		      cs42l75_write(cs, 0x32000a + i, 0x04 + i);
	return ret ?:
	       cs42l75_update(cs, 0x420014, 0x04, 0x04) ?:
	       cs42l75_update(cs, 0x010009, 0x08, 0x08);	/* ASP2 data out */
}

static const struct snd_soc_dapm_widget cs42l75_widgets[] = {
	SND_SOC_DAPM_INPUT("MICS"),
	SND_SOC_DAPM_SUPPLY("MICBIAS", SND_SOC_NOPM, 0, 0, cs42l75_micbias_event,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_ADC_E("ADCS", NULL, SND_SOC_NOPM, 0, 0, cs42l75_adc_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_AIF_OUT_E("ASP2 TX", "Capture", 0, SND_SOC_NOPM, 0, 0,
			       cs42l75_asp2_event, SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
};

static const struct snd_soc_dapm_route cs42l75_routes[] = {
	{ "ADCS", NULL, "MICS" },
	{ "ADCS", NULL, "MICBIAS" },
	{ "ASP2 TX", NULL, "ADCS" },
};

static const struct snd_soc_component_driver cs42l75_component = {
	.dapm_widgets = cs42l75_widgets,
	.num_dapm_widgets = ARRAY_SIZE(cs42l75_widgets),
	.dapm_routes = cs42l75_routes,
	.num_dapm_routes = ARRAY_SIZE(cs42l75_routes),
};

static struct snd_soc_dai_driver cs42l75_dai = {
	.name = "cs42l75-asp2",
	.capture = {
		.stream_name = "Capture",
		.channels_min = 1,
		.channels_max = 4,
		.rates = SNDRV_PCM_RATE_48000,
		/* ASP2 sends 24 bits per slot. The receiver may take fewer. */
		.sig_bits = 24,
		.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
			   SNDRV_PCM_FMTBIT_S32_LE,
	},
};

/*
 * Into reset and the clocks off: the next bind starts from scratch. This is
 * a devm action registered before the component, so it runs only once the
 * component is unregistered and nothing talks to the codec any more.
 */
static void cs42l75_shutdown(void *data)
{
	struct cs42l75 *cs = data;

	if (cs->reset)
		gpiod_set_value_cansleep(cs->reset, 1);
	if (cs->mclk2_on)
		clk_disable_unprepare(cs->mclk2);
	cs->mclk2_on = false;
	clk_disable_unprepare(cs->mclk);
}

/*
 * The whole start: reset, clocks and power, the CLP with its firmware, the
 * speaker path. The CLP often needs more than one go, so up to three.
 */
static int cs42l75_start(struct cs42l75 *cs)
{
	struct device *dev = &cs->spi->dev;
	static const u8 running[] = { 2 };
	int ret = 0, try;
	u8 st;

	for (try = 0; try < 3; try++) {
		if (try) {
			gpiod_set_value_cansleep(cs->reset, 1);
			msleep(100);
		}
		ret = cs42l75_wake(cs);
		if (ret) {
			dev_err(dev, "no CS42L75\n");
			break;
		}
		ret = cs42l75_run(cs, cs42l75_power_ops, ARRAY_SIZE(cs42l75_power_ops));
		if (ret) {
			dev_info(dev, "codec start failed (%d), starting again\n", ret);
			continue;
		}
		if (!cs->mclk2_on) {
			ret = clk_prepare_enable(cs->mclk2);
			if (ret)
				break;
			cs->mclk2_on = true;
		}
		ret = cs42l75_clp_boot(cs);
		if (ret == -ETIMEDOUT) {
			dev_info(dev, "CLP did not boot, starting the codec again\n");
			continue;
		}
		if (ret)
			break;
		ret = cs42l75_run(cs, cs42l75_speaker_ops, ARRAY_SIZE(cs42l75_speaker_ops));
		if (ret) {
			dev_err(dev, "speaker path\n");
			break;
		}
		/* with its port set up, the CLP runs (state 2, as iOS plays) */
		if (!cs42l75_poll(cs, 0x02001a, 0x0f, running, 1, 20, &st))
			break;
		dev_info(dev, "CLP not running (state %02x), starting the codec again\n", st);
		ret = -ETIMEDOUT;
	}
	return ret;
}

/*
 * System sleep takes the MCA's power, and with it MCLK, which the codec and
 * its SPI bridge run on once they leave the oscillator: afterwards no read
 * completes ("not ready"), no port clocks, neither playback nor recording.
 * The MCA gives MCLK back first (we consume it); then start the codec over,
 * as at probe. The firmware is cached across the sleep by the firmware core.
 */
static int cs42l75_suspend(struct device *dev)
{
	struct cs42l75 *cs = dev_get_drvdata(dev);

	if (cs->reset)
		gpiod_set_value_cansleep(cs->reset, 1);
	if (cs->mclk2_on) {
		clk_disable_unprepare(cs->mclk2);
		cs->mclk2_on = false;
	}
	clk_disable_unprepare(cs->mclk);
	return 0;
}

static int cs42l75_resume(struct device *dev)
{
	struct cs42l75 *cs = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(cs->mclk);
	if (ret) {
		dev_err(dev, "MCLK after resume: %d\n", ret);
		return 0;
	}
	ret = cs42l75_start(cs);
	if (ret)
		dev_err(dev, "codec start after resume: %d\n", ret);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(cs42l75_pm_ops, cs42l75_suspend, cs42l75_resume);

static int cs42l75_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct cs42l75 *cs;
	int ret;

	cs = devm_kzalloc(dev, sizeof(*cs), GFP_KERNEL);
	if (!cs)
		return -ENOMEM;
	cs->spi = spi;
	mutex_init(&cs->lock);
	spi_set_drvdata(spi, cs);

	cs->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(cs->reset))
		return dev_err_probe(dev, PTR_ERR(cs->reset), "reset GPIO\n");
	/* MCLK1, which the codec runs on once it leaves its oscillator */
	cs->mclk = devm_clk_get(dev, "mclk");
	if (IS_ERR(cs->mclk))
		return dev_err_probe(dev, PTR_ERR(cs->mclk), "MCLK\n");
	/* MCLK2, for the CLP's clock doubler */
	cs->mclk2 = devm_clk_get(dev, "mclk2");
	if (IS_ERR(cs->mclk2))
		return dev_err_probe(dev, PTR_ERR(cs->mclk2), "MCLK2\n");

	if (spi->max_speed_hz > CS42L75_MAX_SPI_HZ) {
		spi->max_speed_hz = CS42L75_MAX_SPI_HZ;
		ret = spi_setup(spi);
		if (ret)
			return dev_err_probe(dev, ret, "SPI setup\n");
	}

	/*
	 * The speaker path runs through the CLP, which drives ASP1, the
	 * amplifiers' bus; it takes its firmware once the codec runs on MCLK
	 * with its power up, and its clock doubler runs from the AOP's MCLK2.
	 */
	ret = clk_prepare_enable(cs->mclk);
	if (ret)
		return dev_err_probe(dev, ret, "MCLK\n");
	ret = devm_add_action_or_reset(dev, cs42l75_shutdown, cs);
	if (ret)
		return ret;

	ret = cs42l75_start(cs);
	if (!ret)
		ret = devm_snd_soc_register_component(dev, &cs42l75_component, &cs42l75_dai, 1);
	if (ret)
		return dev_err_probe(dev, ret, "codec start (%s)\n", CLP_FW_NAME);
	return 0;
}

static const struct of_device_id cs42l75_of_match[] = {
	{ .compatible = "cirrus,cs42l75" },
	{}
};
MODULE_DEVICE_TABLE(of, cs42l75_of_match);

static const struct spi_device_id cs42l75_id[] = {
	{ "cs42l75" },
	{}
};
MODULE_DEVICE_TABLE(spi, cs42l75_id);

static struct spi_driver cs42l75_driver = {
	.driver = {
		.name = "cs42l75",
		.of_match_table = cs42l75_of_match,
		.pm = pm_sleep_ptr(&cs42l75_pm_ops),
	},
	.probe = cs42l75_probe,
	.id_table = cs42l75_id,
};
module_spi_driver(cs42l75_driver);

MODULE_DESCRIPTION("Cirrus Logic CS42L75 audio codec (iPhone XR speakers)");
MODULE_FIRMWARE(CLP_FW_NAME);
MODULE_LICENSE("Dual MIT/GPL");
