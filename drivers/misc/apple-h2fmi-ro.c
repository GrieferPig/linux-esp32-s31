// SPDX-License-Identifier: GPL-2.0-only
/*
 * apple-h2fmi-ro: access to the S5L8945X (A5X) H2FMI and its PPN NAND
 * packages, as measured on a 32 GB iPad3,3: read-only as MTDs, and for the
 * SFTL also program and erase where a package's sequences are measured.
 *
 * Derived from OrchardLinux/linux armv7 drivers/mtd/devices/mtd-apple-h2fmi.c
 * (register use and command sequences from iBEC by way of Orchard and Project
 * Cascadia), cut down to the read sequences and generalised to any CE and any
 * page size.
 *
 * At probe it brings the bus up (SDR, unless iBoot left it in DDR), checks
 * every package the CE bitmap lists against the iPad3,3 geometry measured on
 * 2026-12-02, and registers 16 READ-ONLY MTDs: j2a-lane0..7 (normal view, 256
 * pages a block) and j2a-lane0..7-slc (SLC view, 128 pages a block), 8192
 * data + 32 OOB bytes a page. They have no write or erase method and no
 * MTD_WRITEABLE flag, so the MTD core answers every write with -EROFS. With
 * CONFIG_MTD_APPLE_SFTL it also registers a page provider for Orchard's SFTL.
 * A package geometry whose program and erase sequences are measured (struct
 * ro_geom, mutable) also gets program_page and erase_block; the others get
 * read_page only, so their disk is read-only. A package with any other
 * geometry (another capacity) is left alone after its parameter page, and
 * nothing is registered.
 *
 * What it can NOT do, by construction:
 *   - program or erase outside the SFTL provider: 8A / 17 and 6A D7 are
 *     refused unless issued by ro_lane_program() and ro_lane_erase(), which
 *     the MTDs cannot reach. Which blocks the SFTL may change is its
 *     decision, from the medium's own tables;
 *   - set feature: EF is refused unless issued by sdr_set_power(), which only
 *     writes feature 0x180 = 2 (the volatile interface power state).
 * Addressing a CE that the device tree does not list (apple,ce-bitmap) is
 * refused, because on the P105 that wedges the FMC.
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mtd/mtd.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#define RO_BUSES		2
#define RO_RESULT_MAX		16448
#define RO_PARAMS_SIZE		512
#define RO_SDR_SECTOR		1028
#define RO_ID_SIZE		8
#define RO_GATES		4

#define FMI_CONFIG		0x00
#define FMI_CONTROL		0x04
#define FMI_STATUS		0x0c
#define FMI_INTEN		0x10
#define FMI_DATA		0x14
#define FMI_DMA_STATUS		0x1c
#define FMI_PIO_CONFIG		0x34

#define FMC_ON			0x00
#define FMC_IF_CTRL		0x08
#define FMC_CE_CTRL		0x0c
#define FMC_RW_CTRL		0x10
#define FMC_CMD			0x14
#define FMC_ADDR0		0x18
#define FMC_ADDR1		0x1c
#define FMC_ADDRNUM		0x20
#define FMC_DATANUM		0x24
#define FMC_INTMASK		0x40
#define FMC_STATUS		0x44
#define FMC_NAND_STATUS		0x48
#define FMC_STATUS_MASK		0x4c

#define ECC_INIT		0x14
#define FMI_ALL_EVENTS		0x10f
#define FMI_POLL_DONE		BIT(8)
#define FMC_ON_SDR		1
#define FMC_ON_DDR		5

#define IF_CTRL_LOW_POWER	0xffff
#define IF_CTRL_SDR		0x23210
#define FEATURE_POWER		0x0180
#define POWER_ASYNC		2

#define PPN_ST_GOOD		0x40
#define PPN_ST_REFRESH		0x42
#define PPN_ST_ERASED		0x49

/* The only NAND command sequences this driver can put on the bus. */
static const u8 ro_ops[][2] = {
	{ 0x92, 0x97 },		/* PPN device parameters */
	{ 0x77, 0x7d },		/* PPN operation status */
	{ 0x77, 0x00 },		/* PPN end of operation */
	{ 0x7a, 0x00 },		/* PPN data out */
	{ 0x0a, 0x37 },		/* PPN page read */
	{ 0xee, 0xe7 },		/* PPN get feature */
	{ 0x90, 0x00 },		/* read ID (SDR bring-up) */
	{ 0xff, 0x00 },		/* NAND reset (SDR bring-up) */
	{ 0xef, 0x00 },		/* set feature: only via sdr_set_power() */
	{ 0xe7, 0x00 },		/* set feature confirm */
	{ 0x8a, 0x00 },		/* PPN program: only via ro_lane_program() */
	{ 0x17, 0x00 },		/* PPN program confirm */
	{ 0x6a, 0xd7 },		/* PPN block erase: only via ro_lane_erase() */
	{ 0x79, 0x00 },		/* PPN mutation status */
};

enum ro_mode { RO_UNKNOWN, RO_NONE, RO_DDR, RO_SDR };

struct ro_bus {
	void __iomem *fmi, *fmc, *ecc;
	enum ro_mode mode;
	u32 if_ctrl;		/* SDR timing */
};

struct ro_geom {
	u32 caus;
	u32 cau_bits;
	u32 blocks;
	u32 block_bits;
	u32 pages;
	u32 slc_pages;
	u32 page_bits;
	u32 lanes;
	u8 row_bytes;
	u8 full_bytes;
	bool mutable;		/* program and erase sequences are measured */
};

struct ro {
	struct device *dev;
	struct ro_bus bus[RO_BUSES];
	void __iomem *ps;	/* four PMGR power-state registers */
	u32 ce_bitmap;
	const struct ro_geom *geom;
	bool set_power_ok;
	bool program_ok;
	bool erase_ok;
	bool failed;
	struct mutex lock;
	u8 *res;
	size_t res_len;
};

static int ro_wait(struct ro *ro, void __iomem *base, u32 off, u32 mask, u32 want)
{
	u32 v;
	int ret = readl_poll_timeout(base + off, v, (v & mask) == want, 0, 100000);

	if (ret) {
		dev_err(ro->dev, "timeout: reg +0x%x = 0x%08x, wanted 0x%x/0x%x\n",
			off, v, mask, want);
		return ret;
	}
	writel(want, base + off);
	return 0;
}

static int ro_cmd_write(struct ro *ro, struct ro_bus *b, u8 op, u8 op2)
{
	int i;

	if (op == 0xef && !ro->set_power_ok)
		goto refuse;
	if ((op == 0x8a || op == 0x17) && !ro->program_ok)
		goto refuse;
	if (op == 0x6a && !ro->erase_ok)
		goto refuse;
	if (op == 0x79 && !ro->program_ok && !ro->erase_ok)
		goto refuse;
	for (i = 0; i < ARRAY_SIZE(ro_ops); i++)
		if (ro_ops[i][0] == op && ro_ops[i][1] == op2) {
			writel(op | op2 << 8, b->fmc + FMC_CMD);
			return 0;
		}
refuse:
	dev_err(ro->dev, "refusing NAND opcodes %02x %02x\n", op, op2);
	return -EPERM;
}

static void ro_clear_irqs(struct ro_bus *b)
{
	writel(0, b->fmc + FMC_INTMASK);
	writel(0, b->fmi + FMI_INTEN);
	writel(0x31ffff, b->fmc + FMC_STATUS);
	writel(0xf, b->fmi + FMI_STATUS);
}

static int ro_cmd1(struct ro *ro, struct ro_bus *b, u8 op)
{
	int ret = ro_cmd_write(ro, b, op, 0);

	if (ret)
		return ret;
	writel(1, b->fmc + FMC_RW_CTRL);
	return ro_wait(ro, b->fmc, FMC_STATUS, 1, 1);
}

static int ro_cmd_addr_cmd(struct ro *ro, struct ro_bus *b, u8 op, u8 op2,
			   u32 addr, int naddr)
{
	int ret;

	if (naddr < 1 || naddr > 4)
		return -EINVAL;
	ret = ro_cmd_write(ro, b, op, op2);
	if (ret)
		return ret;
	writel(addr, b->fmc + FMC_ADDR0);
	writel((naddr + 7) & 7, b->fmc + FMC_ADDRNUM);
	writel(0xb, b->fmc + FMC_RW_CTRL);
	return ro_wait(ro, b->fmc, FMC_STATUS, 0xb, 0xb);
}

static int ro_cmd_addr(struct ro *ro, struct ro_bus *b, u8 op, u32 addr, int naddr)
{
	int ret = ro_cmd_write(ro, b, op, 0);

	if (ret)
		return ret;
	writel(addr, b->fmc + FMC_ADDR0);
	writel((naddr + 7) & 7, b->fmc + FMC_ADDRNUM);
	writel(9, b->fmc + FMC_RW_CTRL);
	return ro_wait(ro, b->fmc, FMC_STATUS, 9, 9);
}

/* ---- DDR, as iBoot left it ---- */

static int ro_ddr_poll(struct ro *ro, struct ro_bus *b, u8 *st)
{
	u32 v;
	int ret;

	ro_clear_irqs(b);
	writel(0x100, b->fmi + FMI_INTEN);
	writel(readl(b->fmc + FMC_IF_CTRL) & ~0x100000u, b->fmc + FMC_IF_CTRL);
	writel(0x4040, b->fmc + FMC_STATUS_MASK);
	writel(0, b->fmc + FMC_DATANUM);
	writel(0x20, b->fmc + FMC_INTMASK);
	writel(0x50, b->fmc + FMC_RW_CTRL);
	ret = readl_poll_timeout(b->fmc + FMC_STATUS, v, v & 0x20, 0, 2000000);
	if (ret)
		dev_err(ro->dev, "status timeout: FMC+0x44 0x%08x FMI+0xc 0x%08x byte 0x%02x\n",
			v, readl(b->fmi + FMI_STATUS), (u8)readl(b->fmc + FMC_NAND_STATUS));
	else
		*st = readl(b->fmc + FMC_NAND_STATUS);
	writel(0, b->fmc + FMC_RW_CTRL);
	ro_clear_irqs(b);
	return ret;
}

static int ro_ddr_status(struct ro *ro, struct ro_bus *b, u8 *st)
{
	int ret = ro_cmd_write(ro, b, 0x77, 0x7d);

	if (ret)
		return ret;
	writel(3, b->fmc + FMC_RW_CTRL);
	ret = ro_wait(ro, b->fmc, FMC_STATUS, 3, 3);
	return ret ? ret : ro_ddr_poll(ro, b, st);
}

static int ro_pio_read(struct ro *ro, struct ro_bus *b, u8 *dst, u32 bytes)
{
	u32 v, i;
	int ret = readl_poll_timeout(b->fmi + FMI_DMA_STATUS, v, v & 0x18, 0, 100000);

	if (ret) {
		dev_err(ro->dev, "PIO timeout: FMI+0x1c = 0x%08x\n", v);
		return ret;
	}
	for (i = 0; i < bytes; i += 4)
		put_unaligned_le32(readl(b->fmi + FMI_DATA), dst + i);
	return 0;
}

static int ro_ddr_data_out(struct ro *ro, struct ro_bus *b, u8 *buf, u32 len)
{
	u32 off;
	int ret = ro_cmd1(ro, b, 0x7a);

	for (off = 0; !ret && off < len; ) {
		u32 n = min_t(u32, len - off, 0x400);
		u32 nw = n < 4 ? 4 : n & ~3u;

		writel(5, b->fmi + FMI_CONFIG);
		writel((nw << 8 & 0x7fc00) | 1, b->fmi + FMI_PIO_CONFIG);
		writel(3, b->fmi + FMI_CONTROL);
		ret = ro_pio_read(ro, b, buf + off, nw);
		off += nw;
	}
	return ret;
}

/* One read-type transaction in inherited DDR: command + address, status,
 * data out when the status allows it, end of operation, and the FMC put back
 * exactly as found. */
static int ro_ddr_get(struct ro *ro, struct ro_bus *b, unsigned int ce, u8 op, u8 op2,
		      u32 addr, int naddr, u8 *buf, u32 len, bool page, u8 *st)
{
	u32 on = readl(b->fmc + FMC_ON), if_ctrl = readl(b->fmc + FMC_IF_CTRL);
	int ret, end_ret;

	*st = 0;
	if (on != FMC_ON_DDR)
		return -EIO;
	writel(1u << ce, b->fmc + FMC_CE_CTRL);
	ro_clear_irqs(b);
	ret = ro_cmd_addr_cmd(ro, b, op, op2, addr, naddr);
	if (!ret)
		ret = ro_ddr_status(ro, b, st);
	if (!ret && (*st == PPN_ST_GOOD ||
		     (page && (*st == PPN_ST_ERASED || *st == PPN_ST_REFRESH))))
		ret = ro_ddr_data_out(ro, b, buf, len);
	writel(6, b->fmi + FMI_CONTROL);
	end_ret = ro_cmd1(ro, b, 0x77);
	writel(0, b->fmc + FMC_CE_CTRL);
	writel(6, b->fmi + FMI_CONTROL);
	writel(on, b->fmc + FMC_ON);
	writel(if_ctrl, b->fmc + FMC_IF_CTRL);
	return ret ? ret : end_ret;
}

/* ---- SDR, after this driver's own bring-up ---- */

static void ro_sdr_reset(struct ro_bus *b)
{
	writel(6, b->fmi + FMI_CONTROL);
	writel(FMC_ON_SDR, b->fmc + FMC_ON);
	writel(b->if_ctrl, b->fmc + FMC_IF_CTRL);
}

static void ro_sdr_clear(struct ro_bus *b)
{
	writel(0, b->fmc + FMC_INTMASK);
	writel(0, b->fmi + FMI_INTEN);
	writel(0x31ffff, b->fmc + FMC_STATUS);
	writel(FMI_ALL_EVENTS, b->fmi + FMI_STATUS);
}

static int ro_sdr_poll(struct ro *ro, struct ro_bus *b, u8 *st)
{
	ktime_t end = ktime_add_us(ktime_get(), 2000000);

	ro_sdr_clear(b);
	writel(b->if_ctrl & ~0x100000u, b->fmc + FMC_IF_CTRL);
	writel(0x4040, b->fmc + FMC_STATUS_MASK);
	writel(0, b->fmc + FMC_DATANUM);
	writel(0x20, b->fmc + FMC_INTMASK);
	writel(0x50, b->fmc + FMC_RW_CTRL);
	while (!(readl(b->fmi + FMI_STATUS) & FMI_POLL_DONE)) {
		if (ktime_after(ktime_get(), end)) {
			writel(0, b->fmc + FMC_RW_CTRL);
			writel(b->if_ctrl, b->fmc + FMC_IF_CTRL);
			dev_err(ro->dev, "SDR status timeout\n");
			return -ETIMEDOUT;
		}
		cpu_relax();
	}
	*st = readl(b->fmc + FMC_NAND_STATUS);
	writel(FMI_POLL_DONE, b->fmi + FMI_STATUS);
	writel(0, b->fmc + FMC_RW_CTRL);
	writel(b->if_ctrl, b->fmc + FMC_IF_CTRL);
	return 0;
}

static int ro_sdr_status(struct ro *ro, struct ro_bus *b, u8 *st)
{
	int ret = ro_cmd_write(ro, b, 0x77, 0x7d);

	if (ret)
		return ret;
	writel(3, b->fmc + FMC_RW_CTRL);
	ret = ro_wait(ro, b->fmc, FMC_STATUS, 3, 3);
	return ret ? ret : ro_sdr_poll(ro, b, st);
}

static int ro_sdr_fifo(struct ro *ro, struct ro_bus *b)
{
	u32 v;
	int ret = readl_poll_timeout(b->fmi + FMI_DMA_STATUS, v, v & 0x18, 0, 100000);

	if (ret)
		dev_err(ro->dev, "SDR PIO timeout: FMI+0x1c = 0x%08x\n", v);
	return ret;
}

/* Page data in units of four 1028-byte sectors, receive only. */
static int ro_sdr_receive(struct ro *ro, struct ro_bus *b, u8 *raw, u32 len)
{
	unsigned int sector, word;
	int ret;

	for (sector = 0; sector < len / RO_SDR_SECTOR; sector++) {
		u8 *p = raw + sector * RO_SDR_SECTOR;

		if (!(sector % 4)) {
			ro_sdr_clear(b);
			writel(5, b->fmi + FMI_CONFIG);
			writel(RO_SDR_SECTOR << 8 | 4, b->fmi + FMI_PIO_CONFIG);
			writel(3, b->fmi + FMI_CONTROL);
		}
		ret = ro_sdr_fifo(ro, b);
		if (ret)
			return ret;
		for (word = 0; word < RO_SDR_SECTOR; word += 4)
			put_unaligned_le32(readl(b->fmi + FMI_DATA), p + word);
	}
	return 0;
}

/* At most 1024 bytes in, as parameters and features move. */
static int ro_sdr_burst_in(struct ro *ro, struct ro_bus *b, u8 *buf, u32 bytes)
{
	u32 word;
	int ret;

	writel(5, b->fmi + FMI_CONFIG);
	writel((bytes << 8 & 0x7fc00) | 1, b->fmi + FMI_PIO_CONFIG);
	writel(3, b->fmi + FMI_CONTROL);
	ret = ro_sdr_fifo(ro, b);
	if (ret)
		return ret;
	for (word = 0; word < bytes; word += 4)
		put_unaligned_le32(readl(b->fmi + FMI_DATA), buf + word);
	return 0;
}

static int ro_sdr_get(struct ro *ro, struct ro_bus *b, unsigned int ce, u8 op, u8 op2,
		      u32 addr, int naddr, u8 *buf, u32 len, u8 *st)
{
	u32 done = 0;
	int ret;

	*st = 0;
	ro_sdr_reset(b);
	writel(1u << ce, b->fmc + FMC_CE_CTRL);
	ro_sdr_clear(b);
	ret = ro_cmd_addr_cmd(ro, b, op, op2, addr, naddr);
	if (!ret)
		ret = ro_sdr_status(ro, b, st);
	if (!ret && *st != PPN_ST_GOOD)
		ret = -EIO;
	if (!ret)
		ret = ro_cmd1(ro, b, 0x7a);
	while (!ret && done < len) {
		u32 bytes = min_t(u32, len - done, 0x400);
		u8 tail[4];

		if (bytes >= 4) {
			bytes &= ~3u;
			ret = ro_sdr_burst_in(ro, b, buf + done, bytes);
		} else {
			ret = ro_sdr_burst_in(ro, b, tail, 4);
			memcpy(buf + done, tail, bytes);
		}
		done += bytes;
	}
	writel(6, b->fmi + FMI_CONTROL);
	if (!ret)
		ret = ro_cmd1(ro, b, 0x77);
	writel(0, b->fmc + FMC_CE_CTRL);
	ro_sdr_reset(b);
	return ret;
}

/* Page read in SDR: the full address is a u16 byte count, u16 column, row. */
static int ro_sdr_page(struct ro *ro, struct ro_bus *b, unsigned int ce, u32 row,
		       unsigned int full_bytes, u8 *buf, u32 len, u8 *st)
{
	int ret, end_ret = 0;

	*st = 0;
	ro_sdr_reset(b);
	writel(1u << ce, b->fmc + FMC_CE_CTRL);
	ro_sdr_clear(b);
	ret = ro_cmd_write(ro, b, 0x0a, 0x37);
	if (!ret) {
		writel(len & 0xffff, b->fmc + FMC_ADDR0);
		writel(row, b->fmc + FMC_ADDR1);
		writel((full_bytes + 7) & 7, b->fmc + FMC_ADDRNUM);
		writel(0xb, b->fmc + FMC_RW_CTRL);
		ret = ro_wait(ro, b->fmc, FMC_STATUS, 0xb, 0xb);
	}
	if (!ret)
		ret = ro_sdr_status(ro, b, st);
	if (!ret && !(*st & BIT(4))) {
		ret = ro_cmd1(ro, b, 0x7a);
		if (!ret)
			ret = ro_sdr_receive(ro, b, buf, len);
		end_ret = ro_cmd1(ro, b, 0x77);
	}
	writel(0, b->fmc + FMC_CE_CTRL);
	ro_sdr_reset(b);
	return ret ? ret : end_ret;
}

/* Feature 0x180 = 2, the volatile interface power state; nothing else. */
static int ro_sdr_set_power(struct ro *ro, struct ro_bus *b, unsigned int ce)
{
	u8 st = 0;
	int ret;

	writel(1u << ce, b->fmc + FMC_CE_CTRL);
	writel(6, b->fmi + FMI_CONTROL);
	ro->set_power_ok = true;
	ret = ro_cmd_addr(ro, b, 0xef, FEATURE_POWER, 2);
	ro->set_power_ok = false;
	if (!ret) {
		ro_sdr_clear(b);
		writel(5, b->fmi + FMI_CONFIG);
		writel((4 << 8 & 0x7fc00) | 1, b->fmi + FMI_PIO_CONFIG);
		writel(5, b->fmi + FMI_CONTROL);
		ret = ro_sdr_fifo(ro, b);
		if (!ret) {
			writel(POWER_ASYNC, b->fmi + FMI_DATA);
			ret = ro_wait(ro, b->fmi, FMI_STATUS, 2, 2);
		}
	}
	if (!ret)
		ret = ro_cmd1(ro, b, 0xe7);
	if (!ret)
		ret = ro_sdr_status(ro, b, &st);
	if (!ret && st != PPN_ST_GOOD)
		ret = -EIO;
	if (!ret)
		ret = ro_cmd1(ro, b, 0x77);
	writel(6, b->fmi + FMI_CONTROL);
	writel(0, b->fmc + FMC_CE_CTRL);
	ro_sdr_reset(b);
	return ret;
}

static int ro_sdr_id(struct ro *ro, struct ro_bus *b, unsigned int ce, u8 *id)
{
	u32 v;
	int ret;

	writel(1u << ce, b->fmc + FMC_CE_CTRL);
	ro_sdr_clear(b);
	ret = ro_cmd_addr(ro, b, 0x90, 0, 1);
	if (!ret) {
		writel(0, b->fmi + FMI_CONFIG);
		writel(RO_ID_SIZE << 8 | 1, b->fmi + FMI_PIO_CONFIG);
		writel(3, b->fmi + FMI_CONTROL);
		ret = readl_poll_timeout(b->fmi + FMI_STATUS, v, v & 2, 0, 100000);
	}
	if (!ret) {
		put_unaligned_le32(readl(b->fmi + FMI_DATA), id);
		put_unaligned_le32(readl(b->fmi + FMI_DATA), id + 4);
	}
	writel(0, b->fmc + FMC_CE_CTRL);
	ro_sdr_reset(b);
	return ret;
}

/* ---- commands ---- */

static bool ro_ce_ok(struct ro *ro, unsigned int bus, unsigned int ce)
{
	return bus < RO_BUSES && ce < 8 && (ro->ce_bitmap >> (bus * 8 + ce) & 1);
}

static bool ro_gates_on(struct ro *ro)
{
	int i;

	for (i = 0; i < RO_GATES; i++)
		if ((readl(ro->ps + 4 * i) >> 4 & 15) != 15)
			return false;
	return true;
}

static void ro_learn_mode(struct ro *ro)
{
	int i;

	for (i = 0; i < RO_BUSES; i++)
		if (ro->bus[i].mode == RO_UNKNOWN)
			ro->bus[i].mode = readl(ro->bus[i].fmc + FMC_ON) == FMC_ON_DDR ?
					  RO_DDR : RO_NONE;
}

static int ro_out(struct ro *ro, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	ro->res_len += vscnprintf(ro->res + ro->res_len, RO_RESULT_MAX - ro->res_len, fmt, ap);
	va_end(ap);
	return 0;
}

static int ro_do_bringup(struct ro *ro)
{
	u8 id[RO_ID_SIZE];
	unsigned int i, ce;
	int ret;

	ro_learn_mode(ro);
	if (ro->bus[0].mode == RO_DDR || ro->bus[1].mode == RO_DDR) {
		ro_out(ro, "refused: a bus is in iBoot's DDR; use it as it is\n");
		return -EBUSY;
	}
	for (i = 0; i < RO_BUSES; i++) {
		struct ro_bus *b = &ro->bus[i];

		b->mode = RO_SDR;
		b->if_ctrl = 0;
		ro_sdr_reset(b);
		writel(0, b->ecc + ECC_INIT);
	}
	for (i = 0; i < RO_BUSES; i++) {
		struct ro_bus *b = &ro->bus[i];

		for (ce = 0; ce < 8; ce++) {
			if (!ro_ce_ok(ro, i, ce))
				continue;
			b->if_ctrl = 0;
			ro_sdr_reset(b);
			writel(1u << ce, b->fmc + FMC_CE_CTRL);
			udelay(10);
			ret = ro_cmd1(ro, b, 0xff);
			writel(0, b->fmc + FMC_CE_CTRL);
			if (ret)
				goto fail;
			msleep(50);
			b->if_ctrl = IF_CTRL_LOW_POWER;
			writel(b->if_ctrl, b->fmc + FMC_IF_CTRL);
			ret = ro_sdr_id(ro, b, ce, id);
			ro_out(ro, "bus %u ce %u: reset ok, ID %*ph (%d)\n", i, ce, RO_ID_SIZE, id, ret);
			if (ret)
				goto fail;
		}
	}
	for (i = 0; i < RO_BUSES; i++)
		for (ce = 0; ce < 8; ce++) {
			if (!ro_ce_ok(ro, i, ce))
				continue;
			ret = ro_sdr_set_power(ro, &ro->bus[i], ce);
			ro_out(ro, "bus %u ce %u: power async %d\n", i, ce, ret);
			if (ret)
				goto fail;
		}
	for (i = 0; i < RO_BUSES; i++) {
		ro->bus[i].if_ctrl = IF_CTRL_SDR;
		writel(IF_CTRL_SDR, ro->bus[i].fmc + FMC_IF_CTRL);
	}
	return 0;
fail:
	for (i = 0; i < RO_BUSES; i++)
		ro->bus[i].mode = RO_NONE;
	return ret;
}

static int ro_do_get(struct ro *ro, unsigned int bus, unsigned int ce, u8 op, u8 op2,
		     u32 addr, int naddr, u32 len, bool page)
{
	struct ro_bus *b;
	u8 st = 0;
	int ret;

	if (!ro_ce_ok(ro, bus, ce) || !len || len > RO_RESULT_MAX || len % 4)
		return -EINVAL;
	ro_learn_mode(ro);
	b = &ro->bus[bus];
	memset(ro->res, 0, len);
	if (b->mode == RO_DDR) {
		ret = ro_ddr_get(ro, b, ce, op, op2, addr, naddr, ro->res, len, page, &st);
	} else if (b->mode == RO_SDR) {
		if (page && len % RO_SDR_SECTOR)
			return -EINVAL;
		ret = page ? ro_sdr_page(ro, b, ce, addr,
					 ro->geom ? ro->geom->full_bytes : 8,
					 ro->res, len, &st) :
			     ro_sdr_get(ro, b, ce, op, op2, addr, naddr, ro->res, len, &st);
	} else {
		return -ENODEV;
	}
	dev_info(ro->dev, "%02x%02x bus %u ce %u addr 0x%x len %u: ret %d status 0x%02x\n",
		 op, op2, bus, ce, addr, len, ret, st);
	if (!ret)
		ro->res_len = len;
	return ret;
}

/* ---- read-only MTD view (needs CONFIG_MTD) ----
 *
 * Measured iPad3,3 geometries (four packages, CE0 and CE1 on both buses,
 * 8 KiB data + 32 B OOB pages):
 *   - 32 GB PPN 1.6: 2 CAUs/CE (cau_bits 3), 2048 blocks (11 bits), 8 lanes
 *   - 64 GB PPN 1.3: 4 CAUs/CE (cau_bits 2), 2064 blocks (12 bits), 16 lanes
 *
 * Each lane is a read-only MTD twice: the normal (MLC) view and the SLC view
 * the VFL and FTL context use. lane = bus + 2 * (caus * ce + cau).
 */
#define J2A_RAW			8224
#define J2A_CHUNKS		2
#define J2A_CHUNK_LO		1024
#define J2A_CHUNK_META		16
#define J2A_CHUNK_RAW		4112
#define J2A_DATA		8192
#define J2A_OOB			32
static_assert(J2A_DATA == 1 << 13 && J2A_RAW % RO_SDR_SECTOR == 0);

static const struct ro_geom ro_geoms[] = {
	{ /* 32 GB PPN 1.6 */
		.caus = 2, .cau_bits = 3, .blocks = 2048, .block_bits = 11,
		.pages = 256, .slc_pages = 128, .page_bits = 8, .lanes = 8,
		.row_bytes = 4, .full_bytes = 8,
	},
	{ /* 64 GB PPN 1.3 */
		.caus = 4, .cau_bits = 2, .blocks = 2064, .block_bits = 12,
		.pages = 256, .slc_pages = 128, .page_bits = 8, .lanes = 16,
		.row_bytes = 3, .full_bytes = 7,
		/* linux#167: programs, erases and iOS round trips on a j2a */
		.mutable = true,
	},
};

/* One raw page of one lane; caller holds ro->lock. */
static int ro_lane_page(struct ro *ro, unsigned int lane, bool slc, u32 block, u32 page,
			u8 *raw, u8 *st)
{
	const struct ro_geom *g = ro->geom;
	unsigned int bus = lane & 1, idx = lane >> 1;
	unsigned int ce, cau;
	struct ro_bus *b = &ro->bus[bus];
	u32 row;

	if (!g || lane >= g->lanes)
		return -EINVAL;
	ce = idx / g->caus;
	cau = idx % g->caus;
	if (block >= g->blocks || page >= (slc ? g->slc_pages : g->pages) ||
	    !ro_ce_ok(ro, bus, ce))
		return -EINVAL;
	row = page | block << g->page_bits | cau << (g->page_bits + g->block_bits) |
	      (slc ? 1u << (g->page_bits + g->block_bits + g->cau_bits) : 0);
	if (b->mode == RO_SDR)
		return ro_sdr_page(ro, b, ce, row, g->full_bytes, raw, J2A_RAW, st);
	if (b->mode == RO_DDR)
		return ro_ddr_get(ro, b, ce, 0x0a, 0x37, row, g->row_bytes, raw, J2A_RAW, true, st);
	return -ENODEV;
}


struct ro_lane_mtd {
	struct mtd_info mtd;
	struct ro *ro;
	u8 lane;
	bool slc;
};

static struct ro_lane_mtd *ro_mtds;
static u8 *ro_mtd_raw;

static const struct ro_geom *ro_match_params(const u8 *p, int *err)
{
	unsigned int g, i;

	if (memcmp(p, "PPN Device Info", 15)) {
		*err = -ENODEV;
		return NULL;
	}
	for (g = 0; g < ARRAY_SIZE(ro_geoms); g++) {
		const struct ro_geom *cand = &ro_geoms[g];
		const u32 want[] = {
			cand->caus, cand->cau_bits, cand->blocks, cand->block_bits,
			cand->pages, cand->slc_pages, cand->page_bits,
			1, J2A_CHUNKS, J2A_RAW,
		};

		for (i = 0; i < ARRAY_SIZE(want); i++)
			if (get_unaligned_le32(p + 0x10 + 4 * i) != want[i])
				break;
		if (i == ARRAY_SIZE(want)) {
			*err = 0;
			return cand;
		}
	}
	*err = -EOPNOTSUPP;
	return NULL;
}

static void ro_split(const u8 *raw, u8 *data, u8 *oob)
{
	int c;

	for (c = 0; c < J2A_CHUNKS; c++) {
		const u8 *src = raw + c * J2A_CHUNK_RAW;

		if (data) {
			memcpy(data + c * 4096, src, J2A_CHUNK_LO);
			memcpy(data + c * 4096 + J2A_CHUNK_LO, src + J2A_CHUNK_LO + J2A_CHUNK_META,
			       4096 - J2A_CHUNK_LO);
		}
		if (oob)
			memcpy(oob + c * J2A_CHUNK_META, src + J2A_CHUNK_LO, J2A_CHUNK_META);
	}
}

/* 0x40 good, 0x42 wants refresh (one notional bitflip), 0x49 erased (data must be blank),
 * anything else (0x45 retired, errors) is an I/O error with no data returned. */
static int ro_mtd_read_page(struct ro_lane_mtd *m, loff_t ofs, u8 *data, u8 *oob)
{
	const struct ro_geom *g = m->ro->geom;
	u32 pages = m->slc ? g->slc_pages : g->pages;
	u32 index = (u32)(ofs >> 13);	/* J2A_DATA = 8192 */
	u8 st = 0;
	int ret;

	mutex_lock(&m->ro->lock);
	ret = ro_lane_page(m->ro, m->lane, m->slc, index / pages, index % pages, ro_mtd_raw, &st);
	if (!ret) {
		if (st == PPN_ST_GOOD || st == PPN_ST_REFRESH ||
		    (st == PPN_ST_ERASED && !memchr_inv(ro_mtd_raw, 0xff, J2A_RAW)))
			ro_split(ro_mtd_raw, data, oob);
		else
			ret = -EIO;
	}
	mutex_unlock(&m->ro->lock);
	if (ret)
		dev_dbg(m->ro->dev, "%s: page %u status 0x%02x: %d\n", m->mtd.name, index, st, ret);
	return ret ? ret : st == PPN_ST_REFRESH;
}

static int ro_mtd_read_oob(struct mtd_info *mtd, loff_t from, struct mtd_oob_ops *ops)
{
	struct ro_lane_mtd *m = container_of(mtd, struct ro_lane_mtd, mtd);
	size_t len = ops->len, ooblen = ops->ooblen, oobavail = mtd_oobavail(mtd, ops);
	u8 *datbuf = ops->datbuf, *oobbuf = ops->oobbuf, *page = NULL, oob[J2A_OOB];
	u32 ooboffs = ops->ooboffs;
	int maxbf = 0, ret = 0;

	ops->retlen = 0;
	ops->oobretlen = 0;
	while (len || ooblen) {
		loff_t base = from & ~(loff_t)(J2A_DATA - 1);
		u32 skip = (u32)(from - base);
		bool direct = len && !skip && len >= J2A_DATA;
		int bf;

		if (len && !direct && !page) {
			page = kmalloc(J2A_DATA, GFP_KERNEL);
			if (!page) {
				ret = -ENOMEM;
				break;
			}
		}
		bf = ro_mtd_read_page(m, base, len ? (direct ? datbuf : page) : NULL, oob);
		if (bf < 0) {
			mtd->ecc_stats.failed++;
			ret = bf;
			break;
		}
		maxbf = max(maxbf, bf);
		if (len) {
			size_t n = min_t(size_t, len, J2A_DATA - skip);

			if (!direct)
				memcpy(datbuf, page + skip, n);
			datbuf += n;
			len -= n;
			ops->retlen += n;
		}
		if (ooblen) {
			size_t n = min_t(size_t, ooblen, oobavail - ooboffs);

			memcpy(oobbuf, oob + ooboffs, n);
			oobbuf += n;
			ooblen -= n;
			ops->oobretlen += n;
			ooboffs = 0;
		}
		from = base + J2A_DATA;
		if (from >= mtd->size)
			break;
	}
	kfree(page);
	return ret ? ret : maxbf;
}

static int ro_mtd_isbad(struct mtd_info *mtd, loff_t ofs)
{
	struct ro_lane_mtd *m = container_of(mtd, struct ro_lane_mtd, mtd);
	int ret = ro_mtd_read_page(m, ofs & ~(loff_t)(mtd->erasesize - 1), NULL, NULL);

	return ret == -EIO ? 1 : (ret < 0 ? ret : 0);
}

/* Bring the bus up (SDR unless iBoot left DDR), check every package, register. */
static int ro_mtd_init(struct ro *ro)
{
	const struct ro_geom *geom = NULL;
	unsigned int bus, ce, i;
	int ret;

	if (!ro_gates_on(ro))
		return dev_err_probe(ro->dev, -ENXIO, "FMI clock gates are off: no MTD\n");
	mutex_lock(&ro->lock);
	ro_learn_mode(ro);
	ro->res_len = 0;
	ret = (ro->bus[0].mode == RO_NONE || ro->bus[1].mode == RO_NONE) ? ro_do_bringup(ro) : 0;
	if (ret)
		dev_err(ro->dev, "SDR bring-up: %d\n%.*s", ret, (int)ro->res_len, ro->res);
	for (bus = 0; !ret && bus < RO_BUSES; bus++)
		for (ce = 0; !ret && ce < 8; ce++) {
			const struct ro_geom *cand;

			if (!ro_ce_ok(ro, bus, ce))
				continue;
			ret = ro_do_get(ro, bus, ce, 0x92, 0x97, 0, 1, RO_PARAMS_SIZE, false);
			if (!ret) {
				cand = ro_match_params(ro->res, &ret);
				if (!ret && geom && cand != geom)
					ret = -EOPNOTSUPP;
				else if (!ret)
					geom = cand;
			}
			if (ret)
				dev_err(ro->dev, "bus %u ce %u: parameters %d: unsupported J2A geometry\n",
					bus, ce, ret);
		}
	ro->res_len = 0;
	mutex_unlock(&ro->lock);
	if (ret)
		return ret;
	if (!geom)
		return -ENODEV;
	ro->geom = geom;

	ro_mtd_raw = devm_kmalloc(ro->dev, J2A_RAW, GFP_KERNEL);
	ro_mtds = devm_kcalloc(ro->dev, 2 * geom->lanes, sizeof(*ro_mtds), GFP_KERNEL);
	if (!ro_mtd_raw || !ro_mtds)
		return -ENOMEM;
	for (i = 0; i < 2 * geom->lanes; i++) {
		struct ro_lane_mtd *m = &ro_mtds[i];
		struct mtd_info *mtd = &m->mtd;
		u32 pages;

		m->ro = ro;
		m->lane = i % geom->lanes;
		m->slc = i >= geom->lanes;
		pages = m->slc ? geom->slc_pages : geom->pages;
		mtd->name = devm_kasprintf(ro->dev, GFP_KERNEL, "j2a-lane%u%s", m->lane,
					   m->slc ? "-slc" : "");
		if (!mtd->name)
			return -ENOMEM;
		mtd->dev.parent = ro->dev;
		mtd->owner = THIS_MODULE;
		mtd->type = MTD_NANDFLASH;
		mtd->flags = MTD_NO_ERASE;	/* and no MTD_WRITEABLE: the core returns -EROFS */
		mtd->erasesize = pages * J2A_DATA;
		mtd->size = (u64)geom->blocks * mtd->erasesize;
		mtd->writesize = J2A_DATA;
		mtd->writebufsize = J2A_DATA;
		mtd->oobsize = J2A_OOB;
		mtd->oobavail = J2A_OOB;
		mtd->ecc_strength = 1;
		mtd->bitflip_threshold = 1;
		mtd->_read_oob = ro_mtd_read_oob;
		mtd->_block_isbad = ro_mtd_isbad;
		ret = mtd_device_register(mtd, NULL, 0);
		if (ret) {
			while (i--)
				mtd_device_unregister(&ro_mtds[i].mtd);
			return ret;
		}
	}
	dev_info(ro->dev, "%u read-only MTDs: lanes 0-%u normal (%u pages) and SLC (%u pages), %u blocks\n",
		 2 * geom->lanes, geom->lanes - 1, geom->pages, geom->slc_pages, geom->blocks);
	return 0;
}
#if IS_REACHABLE(CONFIG_MTD_APPLE_SFTL)
#include <linux/mtd/apple-ppn.h>
#include <linux/mtd/apple-ppn-access.h>

static struct apple_ppn_access ro_ppn_access;
static struct apple_ppn_ops ro_ppn_ops;

/*
 * The SFTL's (bus, cau) is a lane: lane = bus + 2 * cau, cau counting the
 * bus's CAUs across its populated CEs. Status as Orchard's h2fmi_ppn_read:
 * GOOD, REFRESH and a truly blank ERASED page return data; RETIRED returns
 * zeros and its status; anything else is an I/O error. There is no program
 * or erase operation.
 */
static int ro_ppn_read(void *priv, unsigned int bus, unsigned int cau, unsigned int block,
		       unsigned int page, bool context, u8 *data, u8 *oob, u8 *status)
{
	struct ro *ro = priv;
	int ret;

	if (!ro->geom || bus > 1 || cau >= ro->geom->lanes / 2 || !data || !oob || !status)
		return -EINVAL;
	memset(data, 0, J2A_DATA);
	memset(oob, 0, J2A_OOB);
	mutex_lock(&ro->lock);
	ret = ro_lane_page(ro, bus + 2 * cau, context, block, page, ro_mtd_raw, status);
	if (!ret) {
		if (*status == PPN_ST_GOOD || *status == PPN_ST_REFRESH ||
		    (*status == PPN_ST_ERASED && !memchr_inv(ro_mtd_raw, 0xff, J2A_RAW)))
			ro_split(ro_mtd_raw, data, oob);
		else if (*status != 0x45)
			ret = -EIO;
	}
	mutex_unlock(&ro->lock);
	return ret;
}

static void ro_join(u8 *raw, const u8 *data, const u8 *oob)
{
	int c;

	for (c = 0; c < J2A_CHUNKS; c++) {
		u8 *dst = raw + c * J2A_CHUNK_RAW;
		const u8 *src = data + c * 4096;

		memcpy(dst, src, J2A_CHUNK_LO);
		memcpy(dst + J2A_CHUNK_LO, oob + c * J2A_CHUNK_META, J2A_CHUNK_META);
		memcpy(dst + J2A_CHUNK_LO + J2A_CHUNK_META, src + J2A_CHUNK_LO,
		       4096 - J2A_CHUNK_LO);
	}
}

static int ro_sdr_transmit(struct ro *ro, struct ro_bus *b, const u8 *raw, u32 len)
{
	unsigned int sector, word;
	int ret;

	for (sector = 0; sector < len / RO_SDR_SECTOR; sector++) {
		const u8 *p = raw + sector * RO_SDR_SECTOR;

		if (!(sector % 4)) {
			ro_sdr_clear(b);
			writel(5, b->fmi + FMI_CONFIG);
			writel(RO_SDR_SECTOR << 8 | 4, b->fmi + FMI_PIO_CONFIG);
			writel(5, b->fmi + FMI_CONTROL);
		}
		ret = ro_sdr_fifo(ro, b);
		if (ret)
			return ret;
		for (word = 0; word < RO_SDR_SECTOR; word += 4)
			writel(get_unaligned_le32(p + word), b->fmi + FMI_DATA);
		if (sector % 4 == 3) {
			ret = ro_wait(ro, b->fmi, FMI_STATUS, 2, 2);
			if (ret)
				return ret;
		}
	}
	return 0;
}

static int ro_ddr_data_in(struct ro *ro, struct ro_bus *b, const u8 *buf, u32 len)
{
	u32 off, i, v;
	int ret;

	if (!len || len & 3)
		return -EINVAL;
	for (off = 0; off < len; ) {
		u32 bytes = min_t(u32, len - off, 0x400);

		writel(5, b->fmi + FMI_CONFIG);
		writel((bytes << 8 & 0x7fc00) | 1, b->fmi + FMI_PIO_CONFIG);
		writel(5, b->fmi + FMI_CONTROL);
		ret = readl_poll_timeout(b->fmi + FMI_DMA_STATUS, v, v & 0x18, 0, 100000);
		if (ret)
			return ret;
		for (i = 0; i < bytes; i += 4)
			writel(get_unaligned_le32(buf + off + i), b->fmi + FMI_DATA);
		ret = ro_wait(ro, b->fmi, FMI_STATUS, 2, 2);
		if (ret)
			return ret;
		off += bytes;
	}
	return 0;
}

static int ro_program_status(u8 st)
{
	if (!(st & BIT(6)) || (st & (BIT(0) | BIT(4))))
		return -EIO;
	return 0;
}

/* One 64 GB PPN 1.3 page program; caller holds ro->lock. */
static int ro_lane_program(struct ro *ro, unsigned int lane, u32 block, u32 page,
			   const u8 *expected)
{
	const struct ro_geom *g = ro->geom;
	unsigned int bus = lane & 1, idx = lane >> 1;
	unsigned int ce, cau;
	struct ro_bus *b = &ro->bus[bus];
	u32 row, on, if_ctrl;
	u8 st = 0;
	int ret;

	if (ro->failed)
		return -EIO;
	if (!g->mutable || lane >= g->lanes)
		return -EINVAL;
	ce = idx / g->caus;
	cau = idx % g->caus;
	/* Which blocks may change is the SFTL's decision, from the medium. */
	if (block >= g->blocks || page >= g->pages || !ro_ce_ok(ro, bus, ce))
		return -EINVAL;

	/* Verify target page is truly erased before putting 0x8a on the bus. */
	ret = ro_lane_page(ro, lane, false, block, page, ro_mtd_raw, &st);
	if (ret)
		return ret;
	if (st != PPN_ST_ERASED || memchr_inv(ro_mtd_raw, 0xff, J2A_RAW))
		return -EEXIST;

	row = page | block << g->page_bits | cau << (g->page_bits + g->block_bits);
	ro->program_ok = true;
	if (b->mode == RO_SDR) {
		ro_sdr_reset(b);
		writel(1u << ce, b->fmc + FMC_CE_CTRL);
		ro_sdr_clear(b);
		ret = ro_cmd_addr(ro, b, 0x8a, row, g->row_bytes);
		if (!ret)
			ret = ro_sdr_transmit(ro, b, expected, J2A_RAW);
		if (!ret)
			ret = ro_cmd1(ro, b, 0x17);
		if (!ret)
			ret = ro_cmd1(ro, b, 0x79);
		if (!ret)
			ret = ro_sdr_poll(ro, b, &st);
		if (!ret)
			ret = ro_program_status(st);
		writel(0, b->fmc + FMC_CE_CTRL);
		ro_sdr_reset(b);
	} else if (b->mode == RO_DDR) {
		on = readl(b->fmc + FMC_ON);
		if_ctrl = readl(b->fmc + FMC_IF_CTRL);
		if (on != FMC_ON_DDR) {
			ret = -EIO;
		} else {
			writel(1u << ce, b->fmc + FMC_CE_CTRL);
			ro_clear_irqs(b);
			ret = ro_cmd_addr(ro, b, 0x8a, row, g->row_bytes);
			if (!ret)
				ret = ro_ddr_data_in(ro, b, expected, J2A_RAW);
			if (!ret)
				ret = ro_cmd1(ro, b, 0x17);
			if (!ret)
				ret = ro_cmd1(ro, b, 0x79);
			if (!ret)
				ret = ro_ddr_poll(ro, b, &st);
			if (!ret)
				ret = ro_program_status(st);
			writel(0, b->fmc + FMC_CE_CTRL);
			writel(6, b->fmi + FMI_CONTROL);
			writel(on, b->fmc + FMC_ON);
			writel(if_ctrl, b->fmc + FMC_IF_CTRL);
		}
	} else {
		ret = -ENODEV;
	}
	ro->program_ok = false;
	if (ret) {
		ro->failed = true;
		dev_err(ro->dev, "PPN program lane %u blk %u pg %u row 0x%06x: st 0x%02x err %d\n",
			lane, block, page, row, st, ret);
		return ret;
	}

	/* Mandatory byte-for-byte readback verification. */
	ret = ro_lane_page(ro, lane, false, block, page, ro_mtd_raw, &st);
	if (ret || st != PPN_ST_GOOD || memcmp(ro_mtd_raw, expected, J2A_RAW)) {
		ro->failed = true;
		ret = ret ? ret : -EIO;
		dev_err(ro->dev, "PPN readback lane %u blk %u pg %u: st 0x%02x err %d\n",
			lane, block, page, st, ret);
		return ret;
	}
	return 0;
}

static int ro_ppn_program(void *priv, unsigned int bus, unsigned int cau,
			  unsigned int block, unsigned int page,
			  const u8 *data, const u8 *oob)
{
	struct ro *ro = priv;
	u8 *expected;
	int ret;

	if (!ro->geom || !ro->geom->mutable || bus > 1 ||
	    cau >= ro->geom->lanes / 2 || !data || !oob)
		return -EINVAL;
	expected = kmalloc(J2A_RAW, GFP_KERNEL);
	if (!expected)
		return -ENOMEM;
	ro_join(expected, data, oob);
	mutex_lock(&ro->lock);
	ret = ro_lane_program(ro, bus + 2 * cau, block, page, expected);
	mutex_unlock(&ro->lock);
	kfree(expected);
	return ret;
}

/* One 64 GB PPN 1.3 block erase; caller holds ro->lock. */
static int ro_lane_erase(struct ro *ro, unsigned int lane, u32 block)
{
	const struct ro_geom *g = ro->geom;
	unsigned int bus = lane & 1, idx = lane >> 1;
	unsigned int ce, cau, page;
	struct ro_bus *b = &ro->bus[bus];
	u32 row, on, if_ctrl;
	u8 queued = 0, completed = 0, st = 0;
	int ret;

	if (ro->failed)
		return -EIO;
	if (!g->mutable || lane >= g->lanes)
		return -EINVAL;
	ce = idx / g->caus;
	cau = idx % g->caus;
	if (block >= g->blocks || !ro_ce_ok(ro, bus, ce))
		return -EINVAL;

	row = block << g->page_bits | cau << (g->page_bits + g->block_bits);
	ro->erase_ok = true;
	if (b->mode == RO_SDR) {
		ro_sdr_reset(b);
		writel(1u << ce, b->fmc + FMC_CE_CTRL);
		ro_sdr_clear(b);
		ret = ro_cmd_addr_cmd(ro, b, 0x6a, 0xd7, row, g->row_bytes);
		if (!ret)
			ret = ro_cmd1(ro, b, 0x79);
		if (!ret)
			ret = ro_sdr_poll(ro, b, &queued);
		if (!ret)
			ret = ro_sdr_status(ro, b, &completed);
		if (!ret)
			ret = ro_cmd1(ro, b, 0x77);
		writel(0, b->fmc + FMC_CE_CTRL);
		ro_sdr_reset(b);
	} else if (b->mode == RO_DDR) {
		on = readl(b->fmc + FMC_ON);
		if_ctrl = readl(b->fmc + FMC_IF_CTRL);
		if (on != FMC_ON_DDR) {
			ret = -EIO;
		} else {
			writel(1u << ce, b->fmc + FMC_CE_CTRL);
			ro_clear_irqs(b);
			ret = ro_cmd_addr_cmd(ro, b, 0x6a, 0xd7, row, g->row_bytes);
			if (!ret)
				ret = ro_cmd1(ro, b, 0x79);
			if (!ret)
				ret = ro_ddr_poll(ro, b, &queued);
			if (!ret)
				ret = ro_ddr_status(ro, b, &completed);
			if (!ret)
				ret = ro_cmd1(ro, b, 0x77);
			writel(0, b->fmc + FMC_CE_CTRL);
			writel(6, b->fmi + FMI_CONTROL);
			writel(on, b->fmc + FMC_ON);
			writel(if_ctrl, b->fmc + FMC_IF_CTRL);
		}
	} else {
		ret = -ENODEV;
	}
	ro->erase_ok = false;
	/*
	 * CMD 79 returns NAND mutation/queue status: on PPN 1.3 (64 GB j2a),
	 * erase queue status returns 0x64 (BIT(6) ready, BIT(0)|BIT(4) clear),
	 * followed by 0x77 0x7d completion status 0x40 (PPN_ST_GOOD).
	 */
	if (!ret && (ro_program_status(queued) || completed != PPN_ST_GOOD))
		ret = -EIO;
	if (ret) {
		ro->failed = true;
		dev_err(ro->dev, "PPN erase lane %u blk %u row 0x%06x: q 0x%02x c 0x%02x err %d\n",
			lane, block, row, queued, completed, ret);
		return ret;
	}

	/* Verify every page of the erased block reads back erased (0x49 + all 0xff). */
	for (page = 0; page < g->pages; page++) {
		ret = ro_lane_page(ro, lane, false, block, page, ro_mtd_raw, &st);
		if (ret || st != PPN_ST_ERASED || memchr_inv(ro_mtd_raw, 0xff, J2A_RAW)) {
			ro->failed = true;
			ret = ret ? ret : -EIO;
			dev_err(ro->dev, "PPN erase readback lane %u blk %u pg %u: st 0x%02x err %d\n",
				lane, block, page, st, ret);
			return ret;
		}
	}
	return 0;
}

static int ro_ppn_erase(void *priv, unsigned int bus, unsigned int cau,
			unsigned int block)
{
	struct ro *ro = priv;
	int ret;

	if (!ro->geom || !ro->geom->mutable || bus > 1 ||
	    cau >= ro->geom->lanes / 2)
		return -EINVAL;
	mutex_lock(&ro->lock);
	ret = ro_lane_erase(ro, bus + 2 * cau, block);
	mutex_unlock(&ro->lock);
	return ret;
}

static int ro_sftl_init(struct ro *ro)
{
	struct apple_ppn provider = {
		.dev = ro->dev, .ops = &ro_ppn_ops, .priv = ro, .access = &ro_ppn_access,
		.buses = 2, .caus = ro->geom->lanes / 2, .blocks = ro->geom->blocks,
		.pages = ro->geom->pages, .page_size = J2A_DATA, .oob_size = J2A_OOB,
	};
	struct platform_device *pdev;

	apple_ppn_access_init(&ro_ppn_access);
	ro_ppn_ops.read_page = ro_ppn_read;
	ro_ppn_ops.program_page = NULL;
	ro_ppn_ops.erase_block = NULL;
	if (ro->geom->mutable) {
		ro_ppn_ops.program_page = ro_ppn_program;
		ro_ppn_ops.erase_block = ro_ppn_erase;
	}
	pdev = platform_device_register_data(ro->dev, "apple-sftl", PLATFORM_DEVID_AUTO,
					     &provider, sizeof(provider));
	if (IS_ERR(pdev))
		return PTR_ERR(pdev);
	dev_info(ro->dev, "%s PPN provider registered for the SFTL\n",
		 ro_ppn_ops.program_page ? "program and erase" : "read-only");
	return 0;
}
#else
static int ro_sftl_init(struct ro *ro)
{
	return 0;	/* no SFTL disk without CONFIG_MTD_APPLE_SFTL; the MTDs stay */
}
#endif

static int ro_probe(struct platform_device *pdev)
{
	struct ro *ro;
	struct resource *r;
	int i, ret;

	ro = devm_kzalloc(&pdev->dev, sizeof(*ro), GFP_KERNEL);
	if (!ro)
		return -ENOMEM;
	ro->dev = &pdev->dev;
	mutex_init(&ro->lock);
	ro->res = devm_kzalloc(&pdev->dev, RO_RESULT_MAX, GFP_KERNEL);
	if (!ro->res)
		return -ENOMEM;
	if (of_property_read_u32(pdev->dev.of_node, "apple,ce-bitmap", &ro->ce_bitmap))
		return dev_err_probe(&pdev->dev, -EINVAL, "no apple,ce-bitmap\n");

	for (i = 0; i < RO_BUSES; i++) {
		struct ro_bus *b = &ro->bus[i];

		b->fmi = devm_platform_ioremap_resource(pdev, i * 3 + 0);
		if (IS_ERR(b->fmi))
			return PTR_ERR(b->fmi);
		b->fmc = devm_platform_ioremap_resource(pdev, i * 3 + 1);
		if (IS_ERR(b->fmc))
			return PTR_ERR(b->fmc);
		b->ecc = devm_platform_ioremap_resource(pdev, i * 3 + 2);
		if (IS_ERR(b->ecc))
			return PTR_ERR(b->ecc);
	}
	/* The PMGR window is shared with the clock-gate drivers: map, don't claim. */
	r = platform_get_resource(pdev, IORESOURCE_MEM, 6);
	if (!r || resource_size(r) < 4 * RO_GATES)
		return dev_err_probe(&pdev->dev, -EINVAL, "no PMGR power-state window\n");
	ro->ps = devm_ioremap(&pdev->dev, r->start, resource_size(r));
	if (!ro->ps)
		return -ENOMEM;

	platform_set_drvdata(pdev, ro);
	/* Bring the bus up now and publish the read-only MTDs, then the
	 * read-only SFTL disk on top of the same checked bring-up. */
	ret = ro_mtd_init(ro);
	if (ret) {
		dev_err(&pdev->dev, "no MTDs (%d)\n", ret);
		return 0;
	}
	ret = ro_sftl_init(ro);
	if (ret)
		dev_err(&pdev->dev, "no SFTL provider (%d)\n", ret);
	return 0;
}

static const struct of_device_id ro_of_match[] = {
	{ .compatible = "apple,s5l8945x-fmi" },
	{ }
};
MODULE_DEVICE_TABLE(of, ro_of_match);

static struct platform_driver ro_driver = {
	.probe = ro_probe,
	.driver = {
		.name = "apple-h2fmi-ro",
		.of_match_table = ro_of_match,
		/* the MTDs and the SFTL provider are never torn down */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(ro_driver);

MODULE_DESCRIPTION("Read-only access to the Apple S5L8945X H2FMI / PPN NAND");
MODULE_LICENSE("GPL");
