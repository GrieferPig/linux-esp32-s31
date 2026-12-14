// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple S5L H2FMI + Hynix PPN NAND.
 *
 * The iPad mini 1 has two PPN packages, one on CE0 of each of the SoC's two
 * flash buses.  "PPN" means the package has its own controller: it does the
 * ECC and part of the bad-block work itself, so this is a *managed* NAND and
 * deliberately NOT a driver on top of drivers/mtd/nand/raw -- that framework
 * assumes the host computes ECC and would have to be fought the whole way.
 * What it is instead is a plain mtd_info per die with its own _read.
 *
 * Every register use and every command sequence here comes from iBEC's own
 * disassembly (H2fmi.c, H2fmi_ppn.c, fmiss_ppn.c) by way of the userspace tool
 * this is a port of, tools/nand/ppn.c, which read the whole NAND bit-for-bit
 * repeatably.  docs/research/p105-nand.md is the notebook.  When iBoot did not
 * leave the interface in DDR, the SDR bring-up and transfer shapes follow
 * Project Cascadia's PIO driver (apple_ppn.c) and its specification.
 *
 * Geometry is read from each PPN package before registering any MTDs.
 * The supported packages have one CE per bus and either two or eight CAUs.
 * A page has 16448 bytes: four chunks of 1024 data bytes, 16 metadata
 * bytes and 3072 more data bytes.  The metadata is the FTL's, and becomes MTD's OOB; strip it and a
 * page is 16 KiB of data with 64 bytes of OOB. One MTD is exported per
 * CAU. Raw MTD offsets are independent of the iOS logical block addresses.
 *
 * Pages are read and programmed whole, data and metadata together.  The
 * raw MTD devices provide no erase. A page is only programmed when it
 * reads back erased, and every program is read back and compared.  After a
 * failed transaction the packages are reset before the next one.
 * Logical-address translation and allocation belong to the FTL above.
 */

#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fault-inject.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/mm.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/panic.h>
#include <linux/workqueue.h>
#include <linux/vmalloc.h>
#include <linux/mtd/apple-ppn-access.h>
#include <linux/mtd/apple-ppn.h>
#include <linux/ktime.h>
#include <linux/mtd/mtd.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/sched/mm.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include "mtd-apple-h2fmi.h"

/*
 * Per-SoC policy.  Whether a package is programmed and erased at all is
 * its geometry's (h2fmi_geometry_writable()).  sftl_only: program and
 * erase reach the package only through the SFTL provider, whose writer
 * fences them; the raw MTDs stay read-only.  no_sdr_reset: the packages
 * are never reset to SDR (NAND reset 0xff, set feature 0xef), neither at
 * probe nor to recover from a failed transaction. The driver only runs on
 * the DDR interface iBoot leaves, and a failed transaction stops it.
 * ibec_erase_status: an erase is judged by the ready and failure bits of
 * its queue and completion statuses, as the 12H321 iBEC judges them.
 */
struct h2fmi_soc {
	bool sftl_only;
	bool no_sdr_reset;
	bool clean_by_status;	/* status 49 means erased (h2fmi_clean_by_status()) */
	bool ibec_erase_status;
	bool cdma;		/* page data may move by the CDMA engine (cdma-version 5) */
};

/* A5 (P105): the measured platform, writes and SDR recovery as before. */
static const struct h2fmi_soc h2fmi_s5l8940x = { };

/* A6 (iPhone 5, N42). */
static const struct h2fmi_soc h2fmi_s5l8950x = {
	.sftl_only = true,
	.no_sdr_reset = true,
	.clean_by_status = true,
	.ibec_erase_status = true,
	.cdma = true,
};

/*
 * Page data by CDMA instead of the PIO FIFO, in both directions: reads in
 * the sequence of iBEC's raw page receive (h2fmi_read_raw_page), programs
 * through the same engine and FIFO the other way (iBEC only transmits
 * through the FMI sequencer, so this pairing is inferred). The iPhone 5 has
 * moved its page data this way since its installs of 2026-11-30. Without
 * the CDMA window and "apple,dma-channels" in the node, PIO.
 */
#define H2FMI_DMA_READ		BIT(0)
#define H2FMI_DMA_PROGRAM	BIT(1)
#define H2FMI_DMA		(H2FMI_DMA_READ | H2FMI_DMA_PROGRAM)

/*
 * The first H2FMI_DMA_VERIFY good pages each bus reads by CDMA one at a
 * time are read again by PIO and compared.  A CDMA transfer that fails,
 * or a page that differs, turns CDMA off until the next boot and the page
 * is read by PIO: the PIO path stays the reference.
 */
#define H2FMI_DMA_VERIFY	64

/*
 * Transfer counters for measuring a flight, read from debugfs
 * (apple-h2fmi/stats). Data-phase time and pages are [0] PIO and [1] CDMA;
 * status waits [0] program/erase (79 and its 77/7D) and [1] reads: count,
 * time and, for interrupt waits, misses (the interrupt did not come in time
 * and the poll took over). Erases are counted apart from programs.
 */
static ulong xfer_multi_reads, xfer_multi_read_pages, xfer_multi_read_us;
static ulong xfer_read_us[2], xfer_read_pages[2], xfer_prog_us[2], xfer_prog_pages[2];
static ulong xfer_wait_us[2], xfer_waits[2], xfer_irq_waits[2], xfer_irq_misses;
static ulong xfer_bus_resets;
static ulong xfer_erases, xfer_erase_us;
/* Whole single-page read transactions (0A 37 to 77), and CDMA transfers
 * that failed or pages that differed from their PIO read. */
static ulong xfer_pages, xfer_page_us, xfer_dma_fallbacks;
/* CDMA completion waits woken by their interrupt; 16 misses in a row with
 * none turn the CDMA interrupt waits off (the waits then poll, as before). */
static ulong xfer_dma_irqs;
static unsigned int dma_irq_miss_run;
/* The buses run at once: counters are updated under this. */
static DEFINE_SPINLOCK(h2fmi_stats_lock);
static unsigned int xfer_multi_max_pages;
/* Wall time with both buses' read commands outstanding. A single 64-bit
 * total, with a coherent snapshot on 32-bit ARM.
 */
static u64 h2fmi_overlap_us;

struct h2fmi_command_time {
	ktime_t submit, complete;
};

/* Wall time common to the two observed submit-to-completion intervals.
 * Excludes software staging before submission, cleanup and recovery.
 */
static void h2fmi_count_overlap(const struct h2fmi_command_time *a,
				const struct h2fmi_command_time *b)
{
	s64 us = ktime_us_delta(min(a->complete, b->complete), max(a->submit, b->submit));

	if (us > 0) {
		spin_lock(&h2fmi_stats_lock);
		h2fmi_overlap_us += us;
		spin_unlock(&h2fmi_stats_lock);
	}
}

static void h2fmi_count(ulong *us, ulong *n, ktime_t start)
{
	ulong delta = ktime_us_delta(ktime_get(), start);

	spin_lock(&h2fmi_stats_lock);
	*us += delta;
	(*n)++;
	spin_unlock(&h2fmi_stats_lock);
}

static int h2fmi_stats_show(struct seq_file *m, void *unused)
{
	spin_lock(&h2fmi_stats_lock);
	seq_printf(m, "multi_reads %lu pages %lu us %lu max_pages %u overlap_us %llu\n",
		   xfer_multi_reads, xfer_multi_read_pages, xfer_multi_read_us,
		   xfer_multi_max_pages, h2fmi_overlap_us);
	seq_printf(m, "read_pages pio %lu cdma %lu us pio %lu cdma %lu\n",
		   xfer_read_pages[0], xfer_read_pages[1], xfer_read_us[0], xfer_read_us[1]);
	seq_printf(m, "prog_pages pio %lu cdma %lu us pio %lu cdma %lu\n",
		   xfer_prog_pages[0], xfer_prog_pages[1], xfer_prog_us[0], xfer_prog_us[1]);
	seq_printf(m, "waits mutate %lu read %lu us mutate %lu read %lu irq %lu %lu misses %lu\n",
		   xfer_waits[0], xfer_waits[1], xfer_wait_us[0], xfer_wait_us[1],
		   xfer_irq_waits[0], xfer_irq_waits[1], xfer_irq_misses);
	seq_printf(m, "erases %lu us %lu dma_irqs %lu bus_resets %lu\n",
		   xfer_erases, xfer_erase_us, xfer_dma_irqs, xfer_bus_resets);
	seq_printf(m, "page_reads %lu us %lu dma_fallbacks %lu\n",
		   xfer_pages, xfer_page_us, xfer_dma_fallbacks);
	spin_unlock(&h2fmi_stats_lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(h2fmi_stats);

/*
 * The same counters as module parameters, writable so a test can zero
 * them: xfer_pages/xfer_page_us, xfer_read_pages/xfer_read_us ([0] PIO,
 * [1] CDMA), xfer_waits/xfer_wait_us ([0] program/erase, [1] reads) and
 * xfer_dma_fallbacks.
 */
module_param(xfer_pages, ulong, 0644);
module_param(xfer_page_us, ulong, 0644);
module_param_array(xfer_waits, ulong, NULL, 0644);
module_param_array(xfer_wait_us, ulong, NULL, 0644);
module_param_array(xfer_read_pages, ulong, NULL, 0644);
module_param_array(xfer_read_us, ulong, NULL, 0644);
module_param(xfer_dma_fallbacks, ulong, 0444);

/*
 * Status waits on the FMC interrupt, as iBEC does (h2fmi_wait_status,
 * 0xbff05b04, waits on an event the ISR at 0xbff060fc signals).  Bit 0:
 * program and erase status, bit 1: read status.  Both poll, the flown path.
 * Bit 2: the multi-page read paths wait for their CDMA channels on the
 * channel interrupt. Apple's CDMA driver completes a channel from its
 * interrupt handler (iBEC 0xbff022ee: reread CSR, ack 0x80000, check the
 * residual, advance the chain or mark done); its synchronous waiter
 * (0xbff06cb4) runs that handler on a masked poll. Here a miss or a timeout
 * polls CSR, so a completion is never lost, and 16 misses in a row with no
 * wake turn bit 2 off for good.
 */
#define H2FMI_IRQ_MUTATE	BIT(0)
#define H2FMI_IRQ_READ		BIT(1)
#define H2FMI_IRQ_CDMA		BIT(2)
static unsigned int irq_wait = H2FMI_IRQ_CDMA;
/* Milliseconds to wait for an interrupt before polling the comparison. */
#define H2FMI_IRQ_WAIT_MS	50U

/*
 * The sequencer has no result or FIFO-room interrupt in Apple's PPN paths:
 * the IOP firmware polls the result level and yields to its scheduler
 * between checks (0x80cb1a00 -> 0x80cb1720 -> task yield 0x80cb3d70). On
 * the AP a cond_resched() spin keeps a core busy when nothing else is
 * runnable, so sleep between checks instead. The FIFOs hold about two
 * pages of work, several hundred microseconds per bus.
 */
#define H2FMI_SEQ_SLEEP_US	40U

static void h2fmi_seq_pause(void)
{
	usleep_range(H2FMI_SEQ_SLEEP_US, H2FMI_SEQ_SLEEP_US + H2FMI_SEQ_SLEEP_US / 2);
}

#define CDMA_CHAIN_ROWS		31
#define SEQ_DEPTH		32
#define SEQ_CMD			0x00
#define SEQ_CMD_LEVEL		0x04
#define SEQ_EVENT_DATA		0x10
#define SEQ_ARG			0x14
#define SEQ_ARG_LEVEL		0x18
#define SEQ_EVENT		0x20
#define SEQ_CLOCK		0x2c
#define SEQ_RESULT		0x30
#define SEQ_RESULT_LEVEL	0x34
#define SEQ_RAM			0x1000
#define SEQ_CMD_RAM		0x2000
#define SEQ_ARG_RAM		0x3000
#define SEQ_SELECT		0x09000000
#define SEQ_DATA		0x0b000000
#define SEQ_DELAY		0x0e000000
#define SEQ_ROW_STATUS		0x11000a04
#define SEQ_WAIT_US		2000000

#define H2FMI_BUSES		2
#define H2FMI_PAGE_MASK		(H2FMI_PAGE_DATA - 1)

/* The ADT's ce-bitmap is 0x101: CE0 on each bus, and nothing else.  Addressing
 * a CE with no chip behind it wedges the FMC in DDR -- it waits for a DQS that
 * never comes -- so this is never computed, only ever CE0. */
#define H2FMI_CE			0

/* FMI: the DMA/PIO side.  FMC: the NAND bus.  Offsets as iBEC uses them. */
#define FMI_CONFIG		0x00
#define FMI_CONTROL		0x04
#define FMI_STATUS		0x0c
#define FMI_INTEN		0x10
#define FMI_DATA		0x14	/* PIO FIFO; a read pops it */
#define FMI_DMA_STATUS		0x1c
#define FMI_PIO_CONFIG		0x34

#define FMC_ON			0x00
#define FMC_IF_CTRL		0x08
#define FMC_CE_CTRL		0x0c
#define FMC_RW_CTRL		0x10
#define FMC_CMD			0x14
#define FMC_ADDR0		0x18
#define FMC_ADDRNUM		0x20
#define FMC_DATANUM		0x24
#define FMC_INTMASK		0x40
#define FMC_STATUS		0x44
#define FMC_NAND_STATUS		0x48
#define FMC_STATUS_MASK		0x4c
#define FMC_DDR_TIMING0		0x70	/* three consecutive timing words */
#define FMC_ADDR1		0x1c

#define ECC_INIT		0x14	/* FMI + 0x80014 */
#define FMI_ALL_EVENTS		0x10f
#define FMI_POLL_DONE		BIT(8)
#define FMC_ON_SDR		1
#define FMC_ON_DDR		5

/* Direct FMC commands. The S5L8950X's PPN sequencer (h2fmi_seq_ram) also
 * issues the package operations iBEC uses for its multi-page reads. */
static const u8 h2fmi_ops[][2] = {
	{ 0x70, 0x00 },		/* read status */
	{ 0x92, 0x97 },		/* PPN device parameters */
	{ 0x77, 0x7d },		/* PPN operation status */
	{ 0x77, 0x00 },		/* PPN end of operation */
	{ 0x7a, 0x00 },		/* PPN data out */
	{ 0x0a, 0x37 },		/* PPN page read */
	{ 0x8a, 0x00 },		/* PPN program, address phase */
	{ 0x17, 0x00 },		/* PPN program confirm */
	{ 0x79, 0x00 },		/* PPN mutation status */
	{ 0x6a, 0xd7 },		/* PPN erase, one normal row */
	{ 0xff, 0x00 },		/* NAND reset (SDR bring-up) */
	{ 0x90, 0x00 },		/* read ID (SDR bring-up) */
	{ 0xee, 0xe7 },		/* PPN get feature */
	{ 0xef, 0x00 },		/* PPN set feature, address phase */
	{ 0xe7, 0x00 },		/* PPN set feature confirm */
};

struct h2fmi_ddr_state {
	u32 on, if_ctrl, timing[3];
	bool status_timeout;
};

/* DMA storage belongs to the bus, including during cancellation. */
struct h2fmi_multi {
	__le32 *desc[2];	/* data, metadata */
	dma_addr_t desc_addr[2], meta_addr;
	u8 *meta;
	dma_addr_t data_addr[4 * APPLE_PPN_READ_MAX_PER_BUS];
	u16 data_len[4 * APPLE_PPN_READ_MAX_PER_BUS];
	u32 row[APPLE_PPN_READ_MAX_PER_BUS];
};

struct h2fmi_dma_irq {
	int irq;
	atomic_t armed;
	struct completion done;
};

struct h2fmi_bus {
	struct h2fmi_dma_irq dma_irq[2];
	struct h2fmi_multi *multi;
	void __iomem *gate;	/* S5L8950X FMI PMGR gate */
	void __iomem *fmi;
	void __iomem *fmc;
	void __iomem *ecc;
	struct mutex lock;	/* one command sequence on this bus at a time */
	u8 *page;		/* one raw page; only touched under lock */
	__le32 *cmds;		/* CDMA command list; NULL: PIO only */
	dma_addr_t cmds_bus;
	u32 fifo;		/* bus address of FMI_DATA */
	u32 dma_ch, dma_req;
	u8 *verify;		/* a page read by CDMA, while it is checked */
	unsigned int verify_left;	/* CDMA pages still to check, under lock */
	void __iomem *seq;
	u32 seq_clock, delay100, delay60;
	bool seq_loaded;
	struct h2fmi_geometry geometry;
	u32 if_ctrl;		/* SDR timing restored by every software reset */
	bool sdr;		/* this driver reset the package to SDR */
	bool failed;		/* block further I/O in this driver instance */
	int irq;		/* FMC interrupt; 0: none requested */
	atomic_t irq_armed;	/* winner masks the Linux IRQ line */
	u32 irq_status;		/* FMI_STATUS as the ISR found it */
	struct completion irq_done;
};

/* Resets after failed transactions in one driver instance. */
#define H2FMI_MAX_RESETS	8

/*
 * Test-only failure injection (CONFIG_MTD_APPLE_H2FMI_FAULT_INJECT), as
 * Cascadia's driver offers it for exercising the translation layer's
 * failure paths on a tablet: debugfs apple-h2fmi/fail_program makes a page
 * program fail without programming, fail_program_landed reports failure
 * after the page was programmed and read back, and fail_erase fails a
 * block erase before it starts. Each takes the usual fault-injection
 * attributes (probability, interval, times, ...).
 */
#ifdef CONFIG_MTD_APPLE_H2FMI_FAULT_INJECT
static DECLARE_FAULT_ATTR(h2fmi_fail_program);
static DECLARE_FAULT_ATTR(h2fmi_fail_program_landed);
static DECLARE_FAULT_ATTR(h2fmi_fail_erase);

#define h2fmi_inject(attr)	should_fail(&(attr), 1)
#else
#define h2fmi_inject(attr)	false
#endif

static void h2fmi_remove_debugfs(void *dir)
{
	debugfs_remove_recursive(dir);
}

/* apple-h2fmi/stats, and the failure injection where it is built in. */
static int h2fmi_debugfs_init(struct device *dev)
{
	struct dentry *dir = debugfs_create_dir("apple-h2fmi", NULL);

	debugfs_create_file("stats", 0444, dir, NULL, &h2fmi_stats_fops);
#ifdef CONFIG_MTD_APPLE_H2FMI_FAULT_INJECT
	fault_create_debugfs_attr("fail_program", dir, &h2fmi_fail_program);
	fault_create_debugfs_attr("fail_program_landed", dir, &h2fmi_fail_program_landed);
	fault_create_debugfs_attr("fail_erase", dir, &h2fmi_fail_erase);
	dev_warn(dev, "test-only failure injection is built in\n");
#endif
	return devm_add_action_or_reset(dev, h2fmi_remove_debugfs, dir);
}

struct h2fmi_die {
	struct h2fmi *fmi;
	u8 bus;
	u8 cau;
};

struct h2fmi {
	struct device *dev;
	struct workqueue_struct *wq;	/* independent bus requests */
	struct h2fmi_bus bus[H2FMI_BUSES];
	void __iomem *cdma;	/* the CDMA engine; NULL: PIO only */
	unsigned long dma_off;	/* bit 0: CDMA failed in this boot, PIO only */
	struct mtd_info *mtd;
	struct h2fmi_die *die;
	unsigned int ndies;
	struct platform_device *sftl;
	struct apple_ppn_ops ppn_ops;
	struct apple_ppn_access access;
	struct clk_bulk_data *clks;
	int nclks;
	bool reset_needed;	/* a transaction failed; reset before the next */
	unsigned int resets;
	bool read_only;		/* no program/erase command ever reaches a package */
	bool raw_read_only;	/* the raw MTDs never program */
	/* The S5L8950X's FMI: its CDMA channels and PPN sequencer as 12H321's
	 * iBEC drives them (h2fmi_dma_init(), h2fmi_seq_init()). */
	bool a6;
	bool sdr_allowed;	/* the packages may be reset to SDR */
	bool clean_by_status;	/* a 49 page is erased; bounded disturb if writable */
	bool ibec_erase_status;	/* erase statuses judged by bits 6 and 4 */
	unsigned int clean_logged;
};

/*
 * h2fmi_wait_done: poll until (reg & mask) == want, then write want back --
 * these bits are write-one-to-clear.  iBEC gives up after 100 ms and so do we.
 */
static int h2fmi_wait(struct h2fmi *fmi, void __iomem *base, u32 off,
		      u32 mask, u32 want)
{
	u32 v;
	int ret;

	ret = readl_poll_timeout(base + off, v, (v & mask) == want, 0, 100000);
	if (ret) {
		dev_err(fmi->dev, "timeout: reg +0x%x = 0x%08x, wanted 0x%x/0x%x\n",
			off, v, mask, want);
		return ret;
	}
	writel(want, base + off);
	return 0;
}

/*
 * FMC_CMD holds the first command byte, and the second one in bits 15:8.
 * Direct command helpers use the opcode list above.
 */
static int h2fmi_cmd_write(struct h2fmi *fmi, struct h2fmi_bus *b, u8 op, u8 op2)
{
	int i;

	/*
	 * Read-only: program (8A, 17), its status (79) and erase (6A D7)
	 * never leave the controller.  Without SDR permission neither does
	 * the reset (FF) or set feature (EF, E7) the SDR bring-up needs.
	 */
	if (fmi->read_only && (op == 0x8a || op == 0x17 || op == 0x79 || op == 0x6a)) {
		dev_err(fmi->dev, "read-only: refusing NAND opcodes %02x %02x\n", op, op2);
		return -EROFS;
	}
	if (!fmi->sdr_allowed && (op == 0xff || op == 0xef || op == 0xe7)) {
		dev_err(fmi->dev, "no SDR reset on this platform: refusing NAND opcodes %02x %02x\n",
			op, op2);
		return -EPERM;
	}
	for (i = 0; i < ARRAY_SIZE(h2fmi_ops); i++)
		if (h2fmi_ops[i][0] == op && h2fmi_ops[i][1] == op2) {
			writel(op | op2 << 8, b->fmc + FMC_CMD);
			return 0;
		}

	dev_err(fmi->dev, "refusing NAND opcodes %02x %02x\n", op, op2);
	return -EPERM;
}

static void h2fmi_clear_irqs(struct h2fmi_bus *b)
{
	writel(0, b->fmc + FMC_INTMASK);
	writel(0, b->fmi + FMI_INTEN);
	writel(0x31ffff, b->fmc + FMC_STATUS);
	writel(0xf, b->fmi + FMI_STATUS);
}

/* single command, FMC_RW_CTRL bit 0 */
static int h2fmi_cmd1(struct h2fmi *fmi, struct h2fmi_bus *b, u8 op)
{
	int ret = h2fmi_cmd_write(fmi, b, op, 0);

	if (ret)
		return ret;
	writel(1, b->fmc + FMC_RW_CTRL);
	return h2fmi_wait(fmi, b->fmc, FMC_STATUS, 1, 1);
}

/* command, address bytes, second command: RW_CTRL 0xb */
static int h2fmi_cmd_addr_cmd(struct h2fmi *fmi, struct h2fmi_bus *b,
			      u8 op, u8 op2, u32 addr, int naddr)
{
	int ret;

	if (naddr < 1 || naddr > sizeof(addr))
		return -EINVAL;
	ret = h2fmi_cmd_write(fmi, b, op, op2);
	if (ret)
		return ret;
	writel(addr, b->fmc + FMC_ADDR0);
	writel((naddr + 7) & 7, b->fmc + FMC_ADDRNUM);
	writel(0xb, b->fmc + FMC_RW_CTRL);
	return h2fmi_wait(fmi, b->fmc, FMC_STATUS, 0xb, 0xb);
}

/* One disable per enable, whether the first IRQ or the waiter gets here first. */
static bool h2fmi_mask_irq(int irq, atomic_t *armed)
{
	unsigned long flags;
	bool masked;

	/* A level IRQ must not preempt its new mask owner before the disable. */
	local_irq_save(flags);
	masked = atomic_xchg(armed, 0);
	if (masked)
		disable_irq_nosync(irq);
	local_irq_restore(flags);
	return masked;
}

static irqreturn_t h2fmi_dma_irq(int irq, void *data)
{
	struct h2fmi_dma_irq *line = data;

	if (h2fmi_mask_irq(irq, &line->armed))
		complete(&line->done);
	return IRQ_HANDLED;
}

/* Level-triggered halt/error is left pending in CSR. The normal channel
 * owner still acknowledges it, checks the residual and advances the chain.
 */
static void h2fmi_wait_dma_irq(struct h2fmi *fmi, struct h2fmi_bus *b, unsigned int stream,
			       unsigned int mask)
{
	struct h2fmi_dma_irq *line = &b->dma_irq[stream];
	void __iomem *ch = fmi->cdma + CDMA_CH(b->dma_ch + stream);
	unsigned long signaled;

	if (!line->irq || !(READ_ONCE(irq_wait) & mask) || (readl(ch + CDMA_CSR) & CDMA_CSR_CLEAR))
		return;
	reinit_completion(&line->done);
	atomic_set(&line->armed, 1);
	enable_irq(line->irq);
	signaled = wait_for_completion_timeout(&line->done,
			msecs_to_jiffies(H2FMI_IRQ_WAIT_MS));
	h2fmi_mask_irq(line->irq, &line->armed);
	synchronize_irq(line->irq);
	spin_lock(&h2fmi_stats_lock);
	if (!signaled || !(readl(ch + CDMA_CSR) & CDMA_CSR_CLEAR)) {
		xfer_irq_misses++;
		if (!xfer_dma_irqs && ++dma_irq_miss_run >= 16 &&
		    (READ_ONCE(irq_wait) & H2FMI_IRQ_CDMA)) {
			WRITE_ONCE(irq_wait, READ_ONCE(irq_wait) & ~H2FMI_IRQ_CDMA);
			spin_unlock(&h2fmi_stats_lock);
			dev_warn(fmi->dev, "CDMA completion interrupt never arrived in 16 waits; polling (irq_wait=%#x)\n",
				 READ_ONCE(irq_wait));
			return;
		}
	} else {
		xfer_dma_irqs++;
		dma_irq_miss_run = 0;
	}
	spin_unlock(&h2fmi_stats_lock);
}

static irqreturn_t h2fmi_irq(int irq, void *data)
{
	struct h2fmi_bus *b = data;

	if (h2fmi_mask_irq(b->irq, &b->irq_armed)) {
		/* iBEC saves bit 8 before W1C. The polling fallback also needs
		 * FMC bit 5, so only the waiter performs the Apple mask/W1C.
		 */
		WRITE_ONCE(b->irq_status, readl(b->fmi + FMI_STATUS));
		complete(&b->irq_done);
	}
	return IRQ_HANDLED;
}

enum { H2FMI_WAIT_MUTATE, H2FMI_WAIT_READ };

/*
 * h2fmi_ppn_get_operation_status + h2fmi_get_nand_status: 77 7D, then let the
 * FMC poll the status byte until it is ready.  By default this polls
 * FMC_STATUS bit 5, as the userspace tool does.  With irq_wait it sleeps
 * on the interrupt as iBEC does; the line is enabled only for that wait, so
 * a polled wait never meets the handler.  If the interrupt does not come
 * with bit 8 before the deadline, poll the same comparison with the line masked.
 * Recovery passes no transaction state and always polls the fresh comparator.
 */
static int h2fmi_poll_status(struct h2fmi *fmi, struct h2fmi_bus *b, u8 *st,
			     unsigned int kind, struct h2fmi_ddr_state *state)
{
	bool by_irq = state && b->irq &&
		      (READ_ONCE(irq_wait) & (kind == H2FMI_WAIT_READ ? H2FMI_IRQ_READ :
								 H2FMI_IRQ_MUTATE));
	ktime_t start = ktime_get();
	int ret;
	u32 v;

	h2fmi_clear_irqs(b);
	if (by_irq) {
		reinit_completion(&b->irq_done);
		WRITE_ONCE(b->irq_status, 0);
	}
	writel(FMI_POLL_DONE, b->fmi + FMI_INTEN);
	writel(readl(b->fmc + FMC_IF_CTRL) & ~0x100000u, b->fmc + FMC_IF_CTRL);
	writel(0x4040, b->fmc + FMC_STATUS_MASK);
	writel(0, b->fmc + FMC_DATANUM);
	writel(0x20, b->fmc + FMC_INTMASK);
	writel(0x50, b->fmc + FMC_RW_CTRL);

	if (by_irq) {
		atomic_set(&b->irq_armed, 1);
		enable_irq(b->irq);
		wait_for_completion_timeout(&b->irq_done,
					    msecs_to_jiffies(H2FMI_IRQ_WAIT_MS));
		h2fmi_mask_irq(b->irq, &b->irq_armed);
		synchronize_irq(b->irq);
		if (READ_ONCE(b->irq_status) & FMI_POLL_DONE) {
			spin_lock(&h2fmi_stats_lock);
			xfer_irq_waits[kind]++;
			spin_unlock(&h2fmi_stats_lock);
			goto ready;
		}
		/* Even an unrelated wake leaves the live FMC latch intact. */
		spin_lock(&h2fmi_stats_lock);
		xfer_irq_misses++;
		spin_unlock(&h2fmi_stats_lock);
	}

	ret = readl_poll_timeout(b->fmc + FMC_STATUS, v, v & 0x20, 0, 2000000);
	if (ret) {
		if (state) {
			state->status_timeout = true;
			dev_err(fmi->dev, "status timeout: FMC+0x44 0x%08x FMI+0xc 0x%08x byte 0x%02x\n",
				v, readl(b->fmi + FMI_STATUS),
				(u8)readl(b->fmc + FMC_NAND_STATUS));
		}
		writel(0, b->fmc + FMC_RW_CTRL);
		if (b->gate)
			writel(0, b->fmc + FMC_CE_CTRL);
		h2fmi_clear_irqs(b);
		return ret;
	}

ready:
	*st = readl(b->fmc + FMC_NAND_STATUS);
	writel(0, b->fmc + FMC_RW_CTRL);
	h2fmi_clear_irqs(b);
	if (state)
		h2fmi_count(&xfer_wait_us[kind], &xfer_waits[kind], start);
	return 0;
}

static int h2fmi_status(struct h2fmi *fmi, struct h2fmi_bus *b, u8 *st,
			unsigned int kind, struct h2fmi_ddr_state *state)
{
	int ret = h2fmi_cmd_write(fmi, b, 0x77, 0x7d);

	if (ret)
		return ret;
	writel(3, b->fmc + FMC_RW_CTRL);
	ret = h2fmi_wait(fmi, b->fmc, FMC_STATUS, 3, 3);
	if (ret)
		return ret;
	return h2fmi_poll_status(fmi, b, st, kind, state);
}

static int h2fmi_pio_read(struct h2fmi *fmi, struct h2fmi_bus *b,
			  u32 *dst, u32 bytes)
{
	u32 v;
	int ret;
	u32 i;

	ret = readl_poll_timeout(b->fmi + FMI_DMA_STATUS, v, v & 0x18, 0, 100000);
	if (ret) {
		dev_err(fmi->dev, "PIO timeout: FMI+0x1c = 0x%08x\n", v);
		return ret;
	}
	for (i = 0; i < bytes / 4; i++)
		dst[i] = readl(b->fmi + FMI_DATA);
	return 0;
}

static void h2fmi_cdma_clock(struct h2fmi *fmi, unsigned int channel, bool on)
{
	writel(BIT(channel % 32),
	       fmi->cdma + (on ? CDMA_CLK_ON : CDMA_CLK_OFF) + 4 * (channel / 32));
}

/* dma_cancel: stop a channel that is still running, and gate it. */
static int h2fmi_cdma_cancel(struct h2fmi *fmi, unsigned int channel)
{
	void __iomem *ch = fmi->cdma + CDMA_CH(channel);
	u32 v;
	int ret = 0;

	h2fmi_cdma_clock(fmi, channel, true);
	if ((readl(ch + CDMA_CSR) & CDMA_CSR_STATE) == CDMA_CSR_RUNNING) {
		writel(CDMA_CSR_ABORT, ch + CDMA_CSR);
		ret = readl_poll_timeout(ch + CDMA_CSR, v,
				       (v & CDMA_CSR_STATE) != CDMA_CSR_RUNNING, 0, 10000);
		if (ret)
			dev_err(fmi->dev, "CDMA channel %u did not stop: CSR %08x\n",
				channel, v);
	}
	h2fmi_cdma_clock(fmi, channel, false);
	return ret;
}

static void h2fmi_cdma_start(struct h2fmi *fmi, unsigned int channel, u32 dcr,
			     u32 fifo, u32 len, dma_addr_t commands)
{
	void __iomem *ch = fmi->cdma + CDMA_CH(channel);

	h2fmi_cdma_clock(fmi, channel, true);
	writel(CDMA_CSR_ABORT, ch + CDMA_CSR);
	writel(dcr, ch + CDMA_DCR);
	writel(fifo, ch + CDMA_DAR);
	writel(len, ch + CDMA_DBR);
	dma_wmb();
	writel(commands, ch + CDMA_CAR);
	writel(CDMA_CSR_START, ch + CDMA_CSR);
}

/*
 * One run of page data between the FMI FIFO and memory, in iBEC's order
 * (0xbff063ac): start the channel (dma_execute_cmd, dma_continue_async),
 * start the FMI, wait for its last sector, then for the channel, which
 * iBEC polls for 2 s with the interrupt masked.  Caller holds b->lock and
 * has mapped the memory.  -EAGAIN: the run failed and the channel is
 * stopped; -EIO: the channel would not stop, and CDMA is off until reboot.
 */
static int h2fmi_dma_run(struct h2fmi *fmi, struct h2fmi_bus *b, u32 addr,
			 u32 len, bool tx, u32 config, u32 burst)
{
	void __iomem *ch = fmi->cdma + CDMA_CH(b->dma_ch);
	u32 dcr, size, csr = 0;
	int ret;

	ret = h2fmi_cdma_dcr(b->dma_req, 4, burst, tx, &dcr);
	if (!ret)
		ret = h2fmi_data_size(len, &size);
	if (!ret)
		ret = h2fmi_cdma_commands(b->cmds, b->cmds_bus, addr, len, tx);
	if (ret)
		return -EAGAIN;

	h2fmi_cdma_start(fmi, b->dma_ch, dcr, b->fifo, len, b->cmds_bus);

	writel(config, b->fmi + FMI_CONFIG);
	writel(size, b->fmi + FMI_PIO_CONFIG);
	writel(tx ? 5 : 3, b->fmi + FMI_CONTROL);
	ret = h2fmi_wait(fmi, b->fmi, FMI_STATUS, 2, 2);
	if (!ret)
		ret = readl_poll_timeout(ch + CDMA_CSR, csr,
					 csr & (CDMA_CSR_ERROR | CDMA_CSR_HALTED),
					 0, 2000000);
	if (!ret && ((csr & CDMA_CSR_ERROR) || readl(ch + CDMA_DBR)))
		ret = -EIO;
	if (ret) {
		dev_err(fmi->dev,
			"CDMA channel %u %s %u bytes failed (%d): CSR %08x DCR %08x DBR %08x MAR %08x CAR %08x ERR %08x, FMI status %08x fifo %08x\n",
			b->dma_ch, tx ? "to FMI" : "from FMI", len, ret,
			readl(ch + CDMA_CSR), readl(ch + CDMA_DCR),
			readl(ch + CDMA_DBR), readl(ch + CDMA_MAR),
			readl(ch + CDMA_CAR), readl(ch + CDMA_ERR),
			readl(b->fmi + FMI_STATUS), readl(b->fmi + FMI_DMA_STATUS));
		if (!h2fmi_cdma_cancel(fmi, b->dma_ch))
			return -EAGAIN;
		/* A channel that may still write: no more CDMA, and the
		 * transaction fails as any other. */
		set_bit(0, &fmi->dma_off);
		return -EIO;
	}
	writel(CDMA_CSR_HALTED, ch + CDMA_CSR);
	h2fmi_cdma_clock(fmi, b->dma_ch, false);
	return 0;
}

static bool h2fmi_dma_on(struct h2fmi *fmi, struct h2fmi_bus *b)
{
	return b->cmds && !test_bit(0, &fmi->dma_off);
}

/* CDMA moves whole raw pages only, and only out of the linear map. */
static bool h2fmi_dma_ok(struct h2fmi *fmi, struct h2fmi_bus *b, const u8 *buf,
			 u32 len, unsigned int direction)
{
	return (H2FMI_DMA & direction) && h2fmi_dma_on(fmi, b) &&
	       len == H2FMI_PAGE_RAW && virt_addr_valid(buf) &&
	       virt_addr_valid(buf + len - 1);
}

/*
 * A raw page in, in the two runs of iBEC's h2fmi_read_raw_page
 * (0xbff063ac): whole 1024-byte sectors with FMI_CONFIG 5 and bursts of 32
 * words, then the rest as one short sector with FMI_CONFIG 0 and
 * single-word requests.  iBEC takes the two lengths from its fmi state
 * (+0x38 and +0x24 rounded up to words); here they are the 16384 and 64
 * bytes the PIO path already splits a page into.  The same error
 * convention as h2fmi_dma_run.
 */
static int h2fmi_dma_page_in(struct h2fmi *fmi, struct h2fmi_bus *b, u8 *buf)
{
	dma_addr_t addr;
	int ret;

	addr = dma_map_single(fmi->dev, buf, H2FMI_PAGE_RAW, DMA_FROM_DEVICE);
	if (dma_mapping_error(fmi->dev, addr))
		return -EAGAIN;
	ret = h2fmi_dma_run(fmi, b, addr, H2FMI_DMA_BODY, false, 5, 32);
	if (!ret)
		ret = h2fmi_dma_run(fmi, b, addr + H2FMI_DMA_BODY, H2FMI_DMA_TAIL,
				    false, 0, 1);
	dma_unmap_single(fmi->dev, addr, H2FMI_PAGE_RAW, DMA_FROM_DEVICE);
	return ret;
}

/*
 * h2fmi_ppn_read_data_out: 7A, then the bytes: a whole page by CDMA where
 * the caller asks for it and the node has it, else by PIO in runs of at
 * most 0x400.  FMI_PIO_CONFIG is (bytes << 8) | sectors.
 */
static int h2fmi_data_out(struct h2fmi *fmi, struct h2fmi_bus *b,
			  u8 *buf, u32 len, bool dma)
{
	bool by_dma = dma && h2fmi_dma_ok(fmi, b, buf, len, H2FMI_DMA_READ);
	ktime_t start;
	u32 off;
	int ret;

	ret = h2fmi_cmd1(fmi, b, 0x7a);
	if (ret)
		return ret;

	start = ktime_get();
	if (by_dma) {
		ret = h2fmi_dma_page_in(fmi, b, buf);
		if (ret)
			return ret;
		goto done;
	}

	for (off = 0; off < len; ) {
		u32 n = min_t(u32, len - off, 0x400);
		u32 nw = n < 4 ? 4 : n & ~3u;

		writel(5, b->fmi + FMI_CONFIG);
		writel((nw << 8 & 0x7fc00) | 1, b->fmi + FMI_PIO_CONFIG);
		writel(3, b->fmi + FMI_CONTROL);
		ret = h2fmi_pio_read(fmi, b, (u32 *)(buf + off), nw);
		if (ret)
			return ret;
		off += nw;
	}
done:
	if (len == H2FMI_PAGE_RAW) {
		h2fmi_count(&xfer_read_us[by_dma], &xfer_read_pages[by_dma], start);
	}
	return 0;
}

static void h2fmi_save_ddr(struct h2fmi_bus *b, struct h2fmi_ddr_state *state)
{
	unsigned int i;

	state->on = readl(b->fmc + FMC_ON);
	state->if_ctrl = readl(b->fmc + FMC_IF_CTRL);
	state->status_timeout = false;
	if (b->gate)
		for (i = 0; i < ARRAY_SIZE(state->timing); i++)
			state->timing[i] = readl(b->fmc + FMC_DDR_TIMING0 + i * sizeof(u32));
}

/* Normally just stop the FMI and restore the inherited interface. On a
 * status timeout iBEC also pulses PMGR bit 31 and restores the DDR timings.
 */
static void h2fmi_device_reset(struct h2fmi_bus *b, const struct h2fmi_ddr_state *state,
			       bool pulse)
{
	unsigned int i;

	if (pulse) {
		b->seq_loaded = false;
		writel(readl(b->gate) | BIT(31), b->gate);
		readl(b->gate);
		udelay(1);
		writel(readl(b->gate) & ~BIT(31), b->gate);
		readl(b->gate);
		spin_lock(&h2fmi_stats_lock);
		xfer_bus_resets++;
		spin_unlock(&h2fmi_stats_lock);
	}
	writel(6, b->fmi + FMI_CONTROL);
	writel(state->on, b->fmc + FMC_ON);
	if (pulse)
		for (i = 0; i < ARRAY_SIZE(state->timing); i++)
			writel(state->timing[i], b->fmc + FMC_DDR_TIMING0 + i * sizeof(u32));
	writel(state->if_ctrl, b->fmc + FMC_IF_CTRL);
}

/*
 * SDR operation. Cascadia's driver resets the package and runs it in SDR,
 * where every operation starts and ends with a software reset of the bus,
 * a status poll completes on FMI status bit 8 and a page moves as four
 * units of 4112 bytes, each one start of four 1028-byte sectors. A page read
 * sends the full address and clocks the page out unless the package reports
 * a general error.
 */
static void h2fmi_sdr_reset(struct h2fmi_bus *b)
{
	writel(6, b->fmi + FMI_CONTROL);
	writel(FMC_ON_SDR, b->fmc + FMC_ON);
	writel(b->if_ctrl, b->fmc + FMC_IF_CTRL);
}

static void h2fmi_sdr_clear(struct h2fmi_bus *b)
{
	writel(0, b->fmc + FMC_INTMASK);
	writel(0, b->fmi + FMI_INTEN);
	writel(0x31ffff, b->fmc + FMC_STATUS);
	writel(FMI_ALL_EVENTS, b->fmi + FMI_STATUS);
}

static int h2fmi_sdr_poll(struct h2fmi *fmi, struct h2fmi_bus *b, u8 *status)
{
	ktime_t end = ktime_add_us(ktime_get(), 2000000);

	h2fmi_sdr_clear(b);
	writel(b->if_ctrl & ~0x100000u, b->fmc + FMC_IF_CTRL);
	writel(0x4040, b->fmc + FMC_STATUS_MASK);
	writel(0, b->fmc + FMC_DATANUM);
	writel(0x20, b->fmc + FMC_INTMASK);
	writel(0x50, b->fmc + FMC_RW_CTRL);
	while (!(readl(b->fmi + FMI_STATUS) & FMI_POLL_DONE)) {
		if (ktime_after(ktime_get(), end)) {
			writel(0, b->fmc + FMC_RW_CTRL);
			writel(b->if_ctrl, b->fmc + FMC_IF_CTRL);
			dev_err(fmi->dev, "SDR status timeout\n");
			return -ETIMEDOUT;
		}
		cpu_relax();
	}
	*status = readl(b->fmc + FMC_NAND_STATUS);
	writel(FMI_POLL_DONE, b->fmi + FMI_STATUS);
	writel(0, b->fmc + FMC_RW_CTRL);
	writel(b->if_ctrl, b->fmc + FMC_IF_CTRL);
	return 0;
}

/* Operation status (77 7D) and its poll. */
static int h2fmi_sdr_status(struct h2fmi *fmi, struct h2fmi_bus *b, u8 *status)
{
	int ret = h2fmi_cmd_write(fmi, b, 0x77, 0x7d);

	if (ret)
		return ret;
	writel(3, b->fmc + FMC_RW_CTRL);
	ret = h2fmi_wait(fmi, b->fmc, FMC_STATUS, 3, 3);
	return ret ? ret : h2fmi_sdr_poll(fmi, b, status);
}

static int h2fmi_sdr_fifo(struct h2fmi *fmi, struct h2fmi_bus *b)
{
	u32 v;
	int ret;

	ret = readl_poll_timeout(b->fmi + FMI_DMA_STATUS, v, v & 0x18, 0, 100000);
	if (ret)
		dev_err(fmi->dev, "SDR PIO timeout: FMI+0x1c = 0x%08x\n", v);
	return ret;
}

/* One start per 4112-byte unit: four sectors of 1028 bytes. */
static void h2fmi_sdr_unit_start(struct h2fmi_bus *b, bool transmit)
{
	h2fmi_sdr_clear(b);
	writel(5, b->fmi + FMI_CONFIG);
	writel(H2FMI_SDR_SECTOR << 8 | 4, b->fmi + FMI_PIO_CONFIG);
	writel(transmit ? 5 : 3, b->fmi + FMI_CONTROL);
}

/* The units arrive in the stream order of the raw page. */
static int h2fmi_sdr_receive(struct h2fmi *fmi, struct h2fmi_bus *b, u8 *raw)
{
	unsigned int sector, word;
	int ret;

	for (sector = 0; sector < H2FMI_PAGE_RAW / H2FMI_SDR_SECTOR; sector++) {
		u8 *p = raw + sector * H2FMI_SDR_SECTOR;

		if (!(sector % 4))
			h2fmi_sdr_unit_start(b, false);
		ret = h2fmi_sdr_fifo(fmi, b);
		if (ret)
			return ret;
		for (word = 0; word < H2FMI_SDR_SECTOR; word += 4)
			put_unaligned_le32(readl(b->fmi + FMI_DATA), p + word);
	}
	return 0;
}

/* Transmit mirrors the receive; each unit ends with the done bit. */
static int h2fmi_sdr_transmit(struct h2fmi *fmi, struct h2fmi_bus *b, const u8 *raw)
{
	unsigned int sector, word;
	int ret;

	for (sector = 0; sector < H2FMI_PAGE_RAW / H2FMI_SDR_SECTOR; sector++) {
		const u8 *p = raw + sector * H2FMI_SDR_SECTOR;

		if (!(sector % 4))
			h2fmi_sdr_unit_start(b, true);
		ret = h2fmi_sdr_fifo(fmi, b);
		if (ret)
			return ret;
		for (word = 0; word < H2FMI_SDR_SECTOR; word += 4)
			writel(get_unaligned_le32(p + word), b->fmi + FMI_DATA);
		if (sector % 4 == 3) {
			ret = h2fmi_wait(fmi, b->fmi, FMI_STATUS, 2, 2);
			if (ret)
				return ret;
		}
	}
	return 0;
}

/* One transfer of at most 1024 bytes, as feature data moves. */
static int h2fmi_sdr_burst(struct h2fmi *fmi, struct h2fmi_bus *b, u8 *buf, u32 bytes,
			   bool transmit)
{
	u32 word;
	int ret;

	writel(5, b->fmi + FMI_CONFIG);
	writel((bytes << 8 & 0x7fc00) | 1, b->fmi + FMI_PIO_CONFIG);
	writel(transmit ? 5 : 3, b->fmi + FMI_CONTROL);
	ret = h2fmi_sdr_fifo(fmi, b);
	if (ret)
		return ret;
	for (word = 0; word < bytes; word += 4) {
		if (transmit)
			writel(get_unaligned_le32(buf + word), b->fmi + FMI_DATA);
		else
			put_unaligned_le32(readl(b->fmi + FMI_DATA), buf + word);
	}
	return transmit ? h2fmi_wait(fmi, b->fmi, FMI_STATUS, 2, 2) : 0;
}

static int h2fmi_cmd_addr(struct h2fmi *fmi, struct h2fmi_bus *b, u8 op, u32 addr, int naddr)
{
	int ret = h2fmi_cmd_write(fmi, b, op, 0);

	if (ret)
		return ret;
	writel(addr, b->fmc + FMC_ADDR0);
	writel((naddr + 7) & 7, b->fmc + FMC_ADDRNUM);
	writel(9, b->fmc + FMC_RW_CTRL);
	return h2fmi_wait(fmi, b->fmc, FMC_STATUS, 9, 9);
}

/* Parameters (92 97) or a feature (EE E7): status, 7A, data, 77. A tail
 * shorter than a word moves as one more 4-byte transfer.
 */
static int h2fmi_sdr_get(struct h2fmi *fmi, struct h2fmi_bus *b, u8 op, u8 op2, u32 address,
			 int naddr, u8 *buf, u32 length)
{
	u32 done = 0;
	u8 status = 0;
	int ret;

	writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
	h2fmi_sdr_clear(b);
	ret = h2fmi_cmd_addr_cmd(fmi, b, op, op2, address, naddr);
	if (!ret)
		ret = h2fmi_sdr_status(fmi, b, &status);
	if (!ret && status != PPN_ST_GOOD)
		ret = -EIO;
	if (!ret)
		ret = h2fmi_cmd1(fmi, b, 0x7a);
	while (!ret && done < length) {
		u32 bytes = min_t(u32, length - done, 0x400);
		u8 tail[4];

		if (bytes >= 4) {
			bytes &= ~3u;
			ret = h2fmi_sdr_burst(fmi, b, buf + done, bytes, false);
		} else {
			ret = h2fmi_sdr_burst(fmi, b, tail, 4, false);
			memcpy(buf + done, tail, bytes);
		}
		done += bytes;
	}
	writel(6, b->fmi + FMI_CONTROL);
	if (!ret)
		ret = h2fmi_cmd1(fmi, b, 0x77);
	writel(0, b->fmc + FMC_CE_CTRL);
	return ret;
}

/* Set feature: EF and two address bytes, one word out, E7, status, 77. */
static int h2fmi_sdr_set(struct h2fmi *fmi, struct h2fmi_bus *b, u16 feature, u32 value)
{
	u8 word[4], status = 0;
	int ret;

	put_unaligned_le32(value, word);
	writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
	writel(6, b->fmi + FMI_CONTROL);
	ret = h2fmi_cmd_addr(fmi, b, 0xef, feature, 2);
	if (!ret) {
		h2fmi_sdr_clear(b);
		ret = h2fmi_sdr_burst(fmi, b, word, sizeof(word), true);
	}
	if (!ret)
		ret = h2fmi_cmd1(fmi, b, 0xe7);
	if (!ret)
		ret = h2fmi_sdr_status(fmi, b, &status);
	if (!ret && status != PPN_ST_GOOD)
		ret = -EIO;
	if (!ret)
		ret = h2fmi_cmd1(fmi, b, 0x77);
	writel(6, b->fmi + FMI_CONTROL);
	writel(0, b->fmc + FMC_CE_CTRL);
	h2fmi_sdr_reset(b);
	return ret;
}

static int h2fmi_sdr_id(struct h2fmi *fmi, struct h2fmi_bus *b, u8 *id)
{
	u32 v;
	int ret;

	writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
	h2fmi_sdr_clear(b);
	ret = h2fmi_cmd_addr(fmi, b, 0x90, 0, 1);
	if (!ret) {
		writel(0, b->fmi + FMI_CONFIG);
		writel(H2FMI_ID_SIZE << 8 | 1, b->fmi + FMI_PIO_CONFIG);
		writel(3, b->fmi + FMI_CONTROL);
		ret = readl_poll_timeout(b->fmi + FMI_STATUS, v, v & 2, 0, 100000);
	}
	if (!ret) {
		put_unaligned_le32(readl(b->fmi + FMI_DATA), id);
		put_unaligned_le32(readl(b->fmi + FMI_DATA), id + 4);
	}
	writel(0, b->fmc + FMC_CE_CTRL);
	h2fmi_sdr_reset(b);
	return ret;
}

/*
 * Bring both packages up in SDR in the order Cascadia's driver read the
 * whole 16 GB device with: software resets, the ECC window's init register,
 * a NAND reset of the populated CE at the low-power timing, read ID, the
 * parameters, the asynchronous power state on each CE once both are reset
 * (without it every array read fails), the working timing, the firmware
 * version and every CAU's bad-block table. Caller holds both bus locks.
 * After a failure, expect is the geometry already in use.
 */
static int h2fmi_sdr_bringup(struct h2fmi *fmi, const struct h2fmi_geometry *expect)
{
	struct h2fmi_geometry g;
	u8 id[H2FMI_ID_SIZE], firmware[H2FMI_FIRMWARE_SIZE];
	unsigned int i, cau;
	int ret;

	for (i = 0; i < H2FMI_BUSES; i++) {
		struct h2fmi_bus *b = &fmi->bus[i];

		b->sdr = true;
		b->if_ctrl = 0;
		h2fmi_sdr_reset(b);
		writel(0, b->ecc + ECC_INIT);
	}
	for (i = 0; i < H2FMI_BUSES; i++) {
		struct h2fmi_bus *b = &fmi->bus[i];

		writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
		udelay(10);
		ret = h2fmi_cmd1(fmi, b, 0xff);
		writel(0, b->fmc + FMC_CE_CTRL);
		if (ret)
			return ret;
		msleep(50);
		b->if_ctrl = H2FMI_IF_CTRL_LOW_POWER;
		writel(b->if_ctrl, b->fmc + FMC_IF_CTRL);
		ret = h2fmi_sdr_id(fmi, b, id);
		if (ret)
			return ret;
		if (!h2fmi_ppn_id(id)) {
			dev_err(fmi->dev, "bus %u: ID %*ph is not PPN 1.5\n", i, H2FMI_ID_SIZE, id);
			return -ENODEV;
		}
	}
	ret = h2fmi_sdr_get(fmi, &fmi->bus[0], 0x92, 0x97, 0, 1, fmi->bus[0].page,
			    H2FMI_PARAMS_SIZE);
	if (!ret)
		ret = h2fmi_parse_geometry(fmi->bus[0].page, H2FMI_PARAMS_SIZE, &g);
	if (ret)
		return ret;
	/* After a failure, the parameters must describe the package in use. */
	if (expect && memcmp(expect, &g, sizeof(g)))
		return -ENODEV;
	for (i = 0; i < H2FMI_BUSES; i++) {
		ret = h2fmi_sdr_set(fmi, &fmi->bus[i], H2FMI_FEATURE_POWER, H2FMI_POWER_ASYNC);
		if (ret) {
			dev_err(fmi->dev, "bus %u: power state: %d\n", i, ret);
			return ret;
		}
	}
	for (i = 0; i < H2FMI_BUSES; i++) {
		fmi->bus[i].if_ctrl = H2FMI_IF_CTRL_SDR;
		writel(H2FMI_IF_CTRL_SDR, fmi->bus[i].fmc + FMC_IF_CTRL);
	}
	ret = h2fmi_sdr_get(fmi, &fmi->bus[0], 0xee, 0xe7, H2FMI_FEATURE_FIRMWARE, 2,
			    firmware, sizeof(firmware));
	if (ret)
		return ret;
	for (i = 0; i < H2FMI_BUSES; i++)
		for (cau = 0; cau < g.caus; cau++) {
			ret = h2fmi_sdr_get(fmi, &fmi->bus[i], 0xee, 0xe7,
					    h2fmi_bad_block_feature(cau), 2, fmi->bus[i].page,
					    h2fmi_bad_block_bytes(&g));
			if (ret) {
				dev_err(fmi->dev, "bus %u CAU %u: bad-block table: %d\n",
					i, cau, ret);
				return ret;
			}
		}
	dev_info(fmi->dev, "PPN %*ph, firmware %*pE, SDR\n", H2FMI_ID_SIZE, id,
		 H2FMI_FIRMWARE_SIZE, firmware);
	return 0;
}

/*
 * A failed transaction leaves the package state unknown. iBEC and Cascadia
 * recover by resetting the packages and running the bring-up again; the
 * failed operation itself is still reported. Caller holds b->lock.
 */
static void h2fmi_fail(struct h2fmi *fmi)
{
	WRITE_ONCE(fmi->reset_needed, true);
}

/* The comparator timeout has already stopped RW_CTRL, dropped CE and
 * cleared the latches. Verify CE0 with a fresh PPN operation-status cycle.
 * Its response establishes communication only; the caller keeps its error.
 */
static int h2fmi_revalidate_bus(struct h2fmi *fmi, struct h2fmi_bus *b,
				const struct h2fmi_ddr_state *state)
{
	u8 status;
	int ret;

	h2fmi_device_reset(b, state, true);
	h2fmi_clear_irqs(b);
	writel(BIT(H2FMI_CE), b->fmc + FMC_CE_CTRL);
	ret = h2fmi_status(fmi, b, &status, H2FMI_WAIT_READ, NULL);
	if (!ret) {
		ret = h2fmi_cmd1(fmi, b, 0x77);
		if (!ret && (!(status & BIT(6)) || (status & BIT(4))))
			ret = -EIO;
	}
	writel(0, b->fmc + FMC_CE_CTRL);
	h2fmi_device_reset(b, state, false);
	return ret;
}

static void h2fmi_finish_transaction(struct h2fmi *fmi, struct h2fmi_bus *b,
				     const struct h2fmi_ddr_state *state, int ret)
{
	if (!b->sdr) {
		if (state->status_timeout && b->gate) {
			int err = h2fmi_revalidate_bus(fmi, b, state);

			if (!err)
				return;
			dev_err(fmi->dev, "bus %ld: DDR reset revalidation failed (%d)\n",
				(long)(b - fmi->bus), err);
		} else {
			writel(0, b->fmc + FMC_CE_CTRL);
			h2fmi_device_reset(b, state, false);
		}
	}
	if (ret)
		h2fmi_fail(fmi);
}

static int h2fmi_recover(struct h2fmi *fmi)
{
	unsigned int i;
	int ret = 0;

	mutex_lock(&fmi->bus[0].lock);
	mutex_lock_nested(&fmi->bus[1].lock, SINGLE_DEPTH_NESTING);
	if (fmi->bus[0].failed || fmi->bus[1].failed) {
		ret = -EIO;
	} else if (fmi->reset_needed && !fmi->sdr_allowed) {
		/* Recovery is a reset to SDR, which this platform does not do. */
		for (i = 0; i < H2FMI_BUSES; i++)
			fmi->bus[i].failed = true;
		dev_err(fmi->dev, "PPN transaction failed and no reset is allowed, stopping\n");
		fmi->reset_needed = false;
		ret = -EIO;
	} else if (fmi->reset_needed) {
		ret = fmi->resets++ < H2FMI_MAX_RESETS ?
		      h2fmi_sdr_bringup(fmi, &fmi->bus[0].geometry) : -EIO;
		for (i = 0; ret && i < H2FMI_BUSES; i++)
			fmi->bus[i].failed = true;
		if (ret)
			dev_err(fmi->dev, "PPN reset %u failed (%d), stopping\n", fmi->resets, ret);
		else
			dev_warn(fmi->dev, "PPN packages reset after a failed transaction (%u)\n",
				 fmi->resets);
		fmi->reset_needed = false;
	}
	mutex_unlock(&fmi->bus[1].lock);
	mutex_unlock(&fmi->bus[0].lock);
	return ret;
}

/* Take a bus for one transaction, resetting the packages first if needed. */
static int h2fmi_lock(struct h2fmi *fmi, struct h2fmi_bus *b)
{
	int ret;

	mutex_lock(&b->lock);
	while (READ_ONCE(fmi->reset_needed)) {
		mutex_unlock(&b->lock);
		ret = h2fmi_recover(fmi);
		if (ret)
			return ret;
		mutex_lock(&b->lock);
	}
	return 0;
}

/* Caller holds b->lock. A page read in SDR, or the parameters. */
static int h2fmi_sdr_read(struct h2fmi *fmi, struct h2fmi_bus *b, u8 op, u32 row,
			  u8 *buffer, u32 length, u8 *status)
{
	u32 addr0, addr1;
	int ret, end_ret = 0;

	if (op == 0x92) {
		h2fmi_sdr_reset(b);
		ret = h2fmi_sdr_get(fmi, b, 0x92, 0x97, 0, 1, buffer, length);
		*status = ret ? 0 : PPN_ST_GOOD;
		h2fmi_sdr_reset(b);
		return ret;
	}
	if (length != H2FMI_PAGE_RAW)
		return -EINVAL;
	h2fmi_full_address(row, &addr0, &addr1);
	h2fmi_sdr_reset(b);
	writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
	h2fmi_sdr_clear(b);
	ret = h2fmi_cmd_write(fmi, b, 0x0a, 0x37);
	if (!ret) {
		writel(addr0, b->fmc + FMC_ADDR0);
		writel(addr1, b->fmc + FMC_ADDR1);
		writel((8 + 7) & 7, b->fmc + FMC_ADDRNUM);
		writel(0xb, b->fmc + FMC_RW_CTRL);
		ret = h2fmi_wait(fmi, b->fmc, FMC_STATUS, 0xb, 0xb);
	}
	if (!ret)
		ret = h2fmi_sdr_status(fmi, b, status);
	/* The package has committed to the data unless it reports a general error. */
	if (!ret && !(*status & BIT(4))) {
		ret = h2fmi_cmd1(fmi, b, 0x7a);
		if (!ret)
			ret = h2fmi_sdr_receive(fmi, b, buffer);
		end_ret = h2fmi_cmd1(fmi, b, 0x77);
	}
	writel(0, b->fmc + FMC_CE_CTRL);
	h2fmi_sdr_reset(b);
	return ret ? ret : end_ret;
}

/*
 * Caller holds b->lock. All exits release CE and restore inherited state.
 * by_dma: a whole raw page read in DDR moves by CDMA.  -EAGAIN: the CDMA
 * data phase failed but the operation still ended cleanly (77), so the
 * package is not suspect and no reset is asked for; the caller reads the
 * page again by PIO.
 */
static int h2fmi_read_transaction(struct h2fmi *fmi, struct h2fmi_bus *b,
				  u8 op, u8 op2, u32 address, int naddr,
				  u8 *buffer, u32 length, u8 *status, bool by_dma)
{
	bool page = op == 0x0a && length == H2FMI_PAGE_RAW;
	struct h2fmi_ddr_state state;
	ktime_t start = ktime_get();
	int ret, end_ret;

	*status = 0;
	if (b->failed)
		return -EIO;
	if (b->sdr) {
		ret = h2fmi_sdr_read(fmi, b, op, address, buffer, length, status);
		if (ret)
			h2fmi_fail(fmi);
		return ret;
	}
	h2fmi_save_ddr(b, &state);
	if (state.on != FMC_ON_DDR) {
		h2fmi_fail(fmi);
		return -EIO;
	}

	writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
	h2fmi_clear_irqs(b);
	ret = h2fmi_cmd_addr_cmd(fmi, b, op, op2, address, naddr);
	if (!ret)
		ret = h2fmi_status(fmi, b, status, H2FMI_WAIT_READ, &state);
	/* An error status has no data phase. Device parameters require GOOD;
	 * normal pages also admit REFRESH and ERASED. Keep the status for the
	 * MTD reader and bad-block query without copying a stale page buffer.
	 */
	if (!ret && (op == 0x92 ? *status == PPN_ST_GOOD :
		     h2fmi_page_status(*status) >= 0))
		ret = h2fmi_data_out(fmi, b, buffer, length, by_dma && page);

	/* A status timeout goes directly to controller recovery. */
	if (!(state.status_timeout && b->gate)) {
		writel(6, b->fmi + FMI_CONTROL);
		end_ret = h2fmi_cmd1(fmi, b, 0x77);
		if (!ret || (ret == -EAGAIN && end_ret))
			ret = end_ret;
	}
	h2fmi_finish_transaction(fmi, b, &state, ret == -EAGAIN ? 0 : ret);
	if (!ret && page)
		h2fmi_count(&xfer_page_us, &xfer_pages, start);
	return ret;
}

static void h2fmi_dma_disable(struct h2fmi *fmi, struct h2fmi_bus *b, u32 row,
			      const char *why)
{
	spin_lock(&h2fmi_stats_lock);
	xfer_dma_fallbacks++;
	spin_unlock(&h2fmi_stats_lock);
	if (!test_and_set_bit(0, &fmi->dma_off))
		dev_warn(fmi->dev, "bus %u row %08x: %s; page data by PIO until reboot\n",
			 (unsigned int)(b - fmi->bus), row, why);
}

/*
 * Caller holds b->lock. A normal page read into b->page, by CDMA where it
 * is on.  A CDMA transfer that fails, or one of the first verify_left good
 * pages that differs from the same page read again by PIO, turns CDMA off
 * until reboot; the PIO read is then the answer.  A PIO read that fails
 * is a failed transaction as before.
 */
static int h2fmi_read_raw_page(struct h2fmi *fmi, struct h2fmi_bus *b, u32 row, u8 *st)
{
	bool fallback = false;
	u8 first_st;
	int ret;

	if (!h2fmi_dma_on(fmi, b))
		return h2fmi_read_transaction(fmi, b, 0x0a, 0x37, row, 4,
					      b->page, H2FMI_PAGE_RAW, st, false);
	ret = h2fmi_read_transaction(fmi, b, 0x0a, 0x37, row, 4,
				     b->page, H2FMI_PAGE_RAW, st, true);
	if (ret == -EAGAIN) {
		h2fmi_dma_disable(fmi, b, row, "a CDMA transfer failed");
		/* What an aborted run leaves in the FMI is not known: the page
		 * is read twice by PIO, and the two reads must agree. */
		fallback = true;
		ret = h2fmi_read_transaction(fmi, b, 0x0a, 0x37, row, 4,
					     b->page, H2FMI_PAGE_RAW, st, false);
		if (ret)
			return ret;
	} else if (ret || !b->verify_left ||
		   (*st != PPN_ST_GOOD && *st != PPN_ST_REFRESH)) {
		return ret;
	}

	first_st = *st;
	memcpy(b->verify, b->page, H2FMI_PAGE_RAW);
	ret = h2fmi_read_transaction(fmi, b, 0x0a, 0x37, row, 4,
				     b->page, H2FMI_PAGE_RAW, st, false);
	if (ret)
		return ret;
	if (*st == first_st && !memcmp(b->verify, b->page, H2FMI_PAGE_RAW)) {
		if (!fallback && !--b->verify_left)
			dev_info(fmi->dev, "bus %u: %u CDMA pages matched their PIO reads\n",
				 (unsigned int)(b - fmi->bus), H2FMI_DMA_VERIFY);
		return 0;
	}
	if (!fallback) {
		h2fmi_dma_disable(fmi, b, row, "a CDMA page differs from its PIO read");
		return 0;
	}
	dev_err(fmi->dev, "bus %u row %08x: two PIO reads after a CDMA failure disagree\n",
		(unsigned int)(b - fmi->bus), row);
	h2fmi_fail(fmi);
	return -EIO;
}

static int h2fmi_read_geometry(struct h2fmi *fmi, struct h2fmi_bus *b)
{
	u8 status = 0;
	int ret;

	mutex_lock(&b->lock);
	ret = h2fmi_read_transaction(fmi, b, 0x92, 0x97, 0, 1,
				     b->page, H2FMI_PARAMS_SIZE, &status, false);
	if (!ret && status != PPN_ST_GOOD)
		ret = -EIO;
	if (!ret) {
		ret = h2fmi_parse_geometry(b->page, H2FMI_PARAMS_SIZE,
					   &b->geometry);
		/* Keep what the package said, so a new profile can be added. */
		if (ret)
			dev_err(fmi->dev, "unsupported PPN parameters: %*ph\n",
				64, b->page);
	}
	mutex_unlock(&b->lock);
	return ret;
}

/* Strip the FTL's metadata out of a raw page: 4 x (1024 data, 16 meta, 3072
 * data) becomes 16384 of data and, if asked, 64 of OOB. */
static void h2fmi_split_page(const u8 *raw, u8 *data, u8 *oob)
{
	int c;

	for (c = 0; c < H2FMI_CHUNKS; c++) {
		const u8 *src = raw + c * H2FMI_CHUNK_RAW;

		if (data) {
			u8 *dst = data + c * (H2FMI_CHUNK_LO + H2FMI_CHUNK_HI);

			memcpy(dst, src, H2FMI_CHUNK_LO);
			memcpy(dst + H2FMI_CHUNK_LO,
			       src + H2FMI_CHUNK_LO + H2FMI_CHUNK_META,
			       H2FMI_CHUNK_HI);
		}
		if (oob)
			memcpy(oob + c * H2FMI_CHUNK_META,
			       src + H2FMI_CHUNK_LO, H2FMI_CHUNK_META);
	}
}

/* Four row-address cycles follow the PPN program command. */
static int h2fmi_write_address(struct h2fmi *fmi, struct h2fmi_bus *b,
			       u32 row)
{
	int ret = h2fmi_cmd_write(fmi, b, 0x8a, 0);

	if (ret)
		return ret;
	writel(row, b->fmc + FMC_ADDR0);
	writel(3, b->fmc + FMC_ADDRNUM);
	writel(9, b->fmc + FMC_RW_CTRL);
	return h2fmi_wait(fmi, b->fmc, FMC_STATUS, 9, 9);
}

/* Same PIO FIFO used by iBEC's feature writer, with CONTROL=5 for data in.
 * Every chunk must finish before the next one or the program confirm.
 * With dma bit 1, CDMA fills the FIFO for the sixteen whole sectors: the
 * channel, FIFO, FMI_CONFIG 5 and burst iBEC's fmiss_ppn_write_multi
 * transmits with (0xbff0afda), started by CONTROL=5 as here.  The last 64
 * bytes stay PIO.
 */
static int h2fmi_data_in(struct h2fmi *fmi, struct h2fmi_bus *b,
			 const u8 *buffer, u32 length)
{
	bool by_dma = h2fmi_dma_ok(fmi, b, buffer, length, H2FMI_DMA_PROGRAM);
	ktime_t start = ktime_get();
	u32 offset = 0, index, value;
	int ret;

	if (!length || length & 3)
		return -EINVAL;
	if (by_dma) {
		dma_addr_t addr = dma_map_single(fmi->dev, (void *)buffer,
						 H2FMI_DMA_BODY, DMA_TO_DEVICE);

		if (dma_mapping_error(fmi->dev, addr))
			return -ENOMEM;
		ret = h2fmi_dma_run(fmi, b, addr, H2FMI_DMA_BODY, true, 5, 32);
		dma_unmap_single(fmi->dev, addr, H2FMI_DMA_BODY, DMA_TO_DEVICE);
		/* A program whose data phase failed is a failed program. */
		if (ret)
			return ret == -EAGAIN ? -EIO : ret;
		offset = H2FMI_DMA_BODY;
	}
	for (; offset < length; ) {
		u32 bytes = min_t(u32, length - offset, 0x400);

		writel(5, b->fmi + FMI_CONFIG);
		writel((bytes << 8 & 0x7fc00) | 1,
		       b->fmi + FMI_PIO_CONFIG);
		writel(5, b->fmi + FMI_CONTROL);
		ret = readl_poll_timeout(b->fmi + FMI_DMA_STATUS, value,
					 value & 0x18, 0, 100000);
		if (ret)
			return ret;
		for (index = 0; index < bytes; index += 4)
			writel(get_unaligned_le32(buffer + offset + index),
			       b->fmi + FMI_DATA);
		ret = h2fmi_wait(fmi, b->fmi, FMI_STATUS, 2, 2);
		if (ret)
			return ret;
		offset += bytes;
	}
	if (length == H2FMI_PAGE_RAW) {
		h2fmi_count(&xfer_prog_us[by_dma], &xfer_prog_pages[by_dma], start);
	}
	return 0;
}

/* Both page programming and the iBEC erase queue use status command 79. */
static int h2fmi_write_status(struct h2fmi *fmi, struct h2fmi_bus *b, u8 *status,
			      struct h2fmi_ddr_state *state)
{
	int ret = h2fmi_cmd1(fmi, b, 0x79);

	if (ret)
		return ret;
	return h2fmi_poll_status(fmi, b, status, H2FMI_WAIT_MUTATE, state);
}

/* Caller holds the bus lock through completion and any timeout recovery. */
static int h2fmi_program_transaction(struct h2fmi *fmi, struct h2fmi_bus *b,
				     u32 row, const u8 *raw)
{
	struct h2fmi_ddr_state state;
	u8 status = 0;
	int ret;

	if (b->failed)
		return -EIO;
	if (b->sdr) {
		/* The confirm follows the last unit with no stop in between. */
		h2fmi_sdr_reset(b);
		writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
		h2fmi_sdr_clear(b);
		ret = h2fmi_write_address(fmi, b, row);
		if (!ret)
			ret = h2fmi_sdr_transmit(fmi, b, raw);
		if (!ret)
			ret = h2fmi_cmd1(fmi, b, 0x17);
		if (!ret)
			ret = h2fmi_cmd1(fmi, b, 0x79);
		if (!ret)
			ret = h2fmi_sdr_poll(fmi, b, &status);
		if (!ret)
			ret = h2fmi_program_status(status);
		writel(0, b->fmc + FMC_CE_CTRL);
		h2fmi_sdr_reset(b);
		goto done;
	}
	h2fmi_save_ddr(b, &state);
	if (state.on != FMC_ON_DDR) {
		h2fmi_fail(fmi);
		return -EIO;
	}
	writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
	h2fmi_clear_irqs(b);
	ret = h2fmi_write_address(fmi, b, row);
	if (!ret)
		ret = h2fmi_data_in(fmi, b, raw, H2FMI_PAGE_RAW);
	if (!ret)
		ret = h2fmi_cmd1(fmi, b, 0x17);
	if (!ret)
		ret = h2fmi_write_status(fmi, b, &status, &state);
	/* CMD 79 returns NAND write status, not the managed read result.
	 * iBEC 12H321 tests failure bits 0 and 4 after ready bit 6.
	 */
	if (!ret)
		ret = h2fmi_program_status(status);
done:
	h2fmi_finish_transaction(fmi, b, &state, ret);
	if (ret) {
		dev_err(fmi->dev, "PPN program row %08x: status %02x, error %d\n",
			row, status, ret);
	}
	return ret;
}

static void h2fmi_join_page(u8 *raw, const u8 *data, const u8 *oob)
{
	unsigned int chunk;

	for (chunk = 0; chunk < H2FMI_CHUNKS; chunk++) {
		u8 *dst = raw + chunk * H2FMI_CHUNK_RAW;
		const u8 *src = data + chunk * 4096;

		memcpy(dst, src, H2FMI_CHUNK_LO);
		memcpy(dst + H2FMI_CHUNK_LO, oob + chunk * H2FMI_CHUNK_META,
		       H2FMI_CHUNK_META);
		memcpy(dst + H2FMI_CHUNK_LO + H2FMI_CHUNK_META,
		       src + H2FMI_CHUNK_LO, H2FMI_CHUNK_HI);
	}
}

/* Erased as this controller reads it: see h2fmi_clean_by_status(). */
static bool h2fmi_page_erased(const struct h2fmi *fmi, u8 status, const u8 *raw)
{
	if (!fmi->clean_by_status)
		return h2fmi_raw_page_erased(status, raw);
	return h2fmi_raw_page_erased_bounded(status, raw,
					     H2FMI_CLEAN_MAX_NON_FF_BYTES,
					     H2FMI_CLEAN_MAX_ZERO_BITS);
}

/* Canonical data and metadata form one complete PPN program unit. */
static int h2fmi_program_page(struct h2fmi *fmi, struct h2fmi_bus *b,
			      unsigned int cau, unsigned int block,
			      unsigned int page, const u8 *data, const u8 *oob)
{
	u32 row;
	u8 status, *expected;
	int ret;

	if (fmi->read_only)
		return -EROFS;
	if (!data || !oob)
		return -EINVAL;
	/* The boot block and the package's reserved tail stay as they are. */
	ret = h2fmi_program_row(&b->geometry, cau, block, page, &row);
	if (ret)
		return ret;
	expected = kmalloc(H2FMI_PAGE_RAW, GFP_KERNEL);
	if (!expected)
		return -ENOMEM;
	h2fmi_join_page(expected, data, oob);
	/* Long SFTL jobs reach the NAND page by page: let the scheduler (and the
	 * watchdog's pinger) run between pages on a non-preemptible kernel. */
	cond_resched();
	ret = h2fmi_lock(fmi, b);
	if (ret) {
		kfree(expected);
		return ret;
	}
	ret = h2fmi_read_raw_page(fmi, b, row, &status);
	if (ret)
		goto out;
	if (!h2fmi_page_erased(fmi, status, b->page)) {
		ret = -EEXIST;
		goto out;
	}
	if (h2fmi_inject(h2fmi_fail_program)) {
		dev_warn(fmi->dev, "PPN program row %08x: injected failure\n", row);
		ret = -EIO;
		goto out;
	}
	ret = h2fmi_program_transaction(fmi, b, row, expected);
	if (ret)
		goto landed;
	ret = h2fmi_read_raw_page(fmi, b, row, &status);
	if (ret || status != PPN_ST_GOOD ||
	    memcmp(b->page, expected, H2FMI_PAGE_RAW)) {
		if (!ret) {
			h2fmi_fail(fmi);
			ret = -EIO;
		}
		dev_err(fmi->dev, "PPN readback row %08x: status %02x, error %d\n",
			row, status, ret);
		goto out;
	}
landed:
	if (!ret && h2fmi_inject(h2fmi_fail_program_landed)) {
		dev_warn(fmi->dev, "PPN program row %08x: injected failure after programming\n",
			 row);
		h2fmi_fail(fmi);
		ret = -EIO;
	}
out:
	mutex_unlock(&b->lock);
	kfree(expected);
	return ret;
}

/* Publish MTD progress after the whole data/OOB unit passes readback. */
static int h2fmi_mtd_write_oob(struct mtd_info *mtd, loff_t to,
			       struct mtd_oob_ops *ops)
{
	struct h2fmi_die *die = mtd->priv;
	struct h2fmi *fmi = die->fmi;
	struct h2fmi_bus *b = &fmi->bus[die->bus];
	u64 page = (u64)to >> H2FMI_PAGE_SHIFT;
	u32 block = page >> b->geometry.page_bits;
	u32 pg = page & (b->geometry.pages - 1);
	int ret;

	ops->retlen = 0;
	ops->oobretlen = 0;
	if (to < 0 || to >= mtd->size || to & H2FMI_PAGE_MASK ||
	    ops->mode != MTD_OPS_PLACE_OOB || ops->len != H2FMI_PAGE_DATA ||
	    ops->ooblen != H2FMI_PAGE_OOB || ops->ooboffs ||
	    !ops->datbuf || !ops->oobbuf)
		return -EINVAL;
	ret = apple_ppn_begin_raw_write(&fmi->access);
	if (ret)
		return ret;
	ret = h2fmi_program_page(fmi, b, die->cau, block, pg,
				 ops->datbuf, ops->oobbuf);
	apple_ppn_end_raw_write(&fmi->access);
	if (!ret) {
		ops->retlen = H2FMI_PAGE_DATA;
		ops->oobretlen = H2FMI_PAGE_OOB;
	}
	return ret;
}

/*
 * A page the package reports clean (49) whose data phase was not all FF.
 * On the A5 an erased page always read back FF, and the driver insists on
 * it, since erase and program verification rely on it.  The iPhone 5's
 * SanDisk package does not: its first boot read 49 with other bytes on a
 * block the VFL lists.  iBEC (N42 12H321, single-page PPN read at
 * 0xbff09810, status switch at 0xbff09914) never looks at the data of a 49
 * page: 40 is good, 42 good with a refresh note, 43..45 an error, 49
 * "clean".  Where clean_by_status is set (the S5L8950X, or the SanDisk
 * package wherever it is fitted on a read-only instance,
 * h2fmi_clean_by_status_package()), do the same: the page is erased and
 * its data and metadata read as FF.  An instance that also programs and
 * erases takes a 49 page as erased only when its data phase is within the
 * bounded read disturb of h2fmi_raw_page_erased_bounded(); one with more
 * than that is a programmed or torn page and is refused.  A read-only
 * instance changes nothing on the disk and takes 49 alone, as iBEC does.
 * The first few accepted pages and every refused one are logged with what
 * the data phase really held.
 * Caller holds b->lock.
 */
static bool h2fmi_clean_by_status(struct h2fmi *fmi, struct h2fmi_bus *b, u32 row)
{
	unsigned int i, ff = 0, zero = 0;
	bool bounded;

	if (!fmi->clean_by_status)
		return false;
	/* Bounded where the instance also programs and erases. */
	bounded = fmi->read_only ||
		  h2fmi_raw_page_erased_bounded(PPN_ST_ERASED, b->page,
						 H2FMI_CLEAN_MAX_NON_FF_BYTES,
						 H2FMI_CLEAN_MAX_ZERO_BITS);
	if (!bounded || fmi->clean_logged < 8) {
		for (i = 0; i < H2FMI_PAGE_RAW; i++) {
			ff += b->page[i] == 0xff;
			zero += !b->page[i];
		}
		if (!bounded) {
			dev_err(fmi->dev,
				"row %08x status 49 refused: %u FF, %u 00 of %u bytes, data %16ph meta %16ph\n",
				row, ff, zero, H2FMI_PAGE_RAW, b->page,
				b->page + H2FMI_CHUNK_LO);
			return false;
		}
		fmi->clean_logged++;
		dev_dbg(fmi->dev,
			"row %08x status 49 with data: %u FF, %u 00 of %u bytes, data %16ph meta %16ph; taken as erased (%u/8)\n",
			row, ff, zero, H2FMI_PAGE_RAW, b->page, b->page + H2FMI_CHUNK_LO,
			fmi->clean_logged);
	}
	memset(b->page, 0xff, H2FMI_PAGE_RAW);
	return true;
}

static int h2fmi_read_page_at(struct mtd_info *mtd, loff_t from,
			      u8 *data, u8 *oob, u8 *stp)
{
	struct h2fmi_die *die = mtd->priv;
	struct h2fmi *fmi = die->fmi;
	struct h2fmi_bus *b = &fmi->bus[die->bus];
	u64 page = (u64)from >> H2FMI_PAGE_SHIFT;
	u32 blk = page >> b->geometry.page_bits;
	u32 pg = page & (b->geometry.pages - 1);
	u32 row;
	u8 st = 0;
	int ret;

	if (from < 0 || from >= mtd->size || (from & H2FMI_PAGE_MASK))
		return -EINVAL;
	ret = h2fmi_page_row(&b->geometry, die->cau, blk, pg, &row);
	if (ret)
		return ret;

	/* Long SFTL jobs reach the NAND page by page: let the scheduler (and the
	 * watchdog's pinger) run between pages on a non-preemptible kernel. */
	cond_resched();
	ret = h2fmi_lock(fmi, b);
	if (ret)
		return ret;
	/* Supported PPN 1.5 packages require four row cycles, even when the
	 * fourth byte is zero. This is independent of the geometry's width.
	 */
	ret = h2fmi_read_raw_page(fmi, b, row, &st);
	if (!ret && h2fmi_page_status(st) >= 0) {
		if (st == PPN_ST_ERASED &&
		    memchr_inv(b->page, 0xff, H2FMI_PAGE_RAW) &&
		    !h2fmi_clean_by_status(fmi, b, row)) {
			dev_err_ratelimited(fmi->dev, "%s: row %08x: status 49 with data that is not erased\n",
					    mtd->name, row);
			ret = -EBADMSG;
		} else
			h2fmi_split_page(b->page, data, oob);
	}
	mutex_unlock(&b->lock);

	*stp = st;
	return ret;
}

/* Canonical normal/context reads share the same complete transaction lock. */
static int h2fmi_ppn_read(void *priv, unsigned int bus, unsigned int cau,
			unsigned int block, unsigned int page, bool context,
			u8 *data, u8 *oob, u8 *status)
{
	struct h2fmi *fmi = priv;
	struct h2fmi_bus *b;
	u32 row;
	int ret;

	if (bus >= H2FMI_BUSES || !data || !oob || !status)
		return -EINVAL;
	b = &fmi->bus[bus];
	if (context)
		ret = h2fmi_slc_row(&b->geometry, cau, block, page, &row);
	else
		ret = h2fmi_page_row(&b->geometry, cau, block, page, &row);
	if (ret)
		return ret;

	/* Retired pages have no data phase. Never return a stale page buffer. */
	memset(data, 0, H2FMI_PAGE_DATA);
	memset(oob, 0, H2FMI_PAGE_OOB);
	/* Long SFTL jobs reach the NAND page by page: let the scheduler (and the
	 * watchdog's pinger) run between pages on a non-preemptible kernel. */
	cond_resched();
	ret = h2fmi_lock(fmi, b);
	if (ret)
		return ret;
	ret = h2fmi_read_raw_page(fmi, b, row, status);
	if (!ret && h2fmi_page_status(*status) >= 0) {
		if (*status == PPN_ST_ERASED && memchr_inv(b->page, 0xff, H2FMI_PAGE_RAW) &&
		    !h2fmi_clean_by_status(fmi, b, row)) {
			dev_warn_ratelimited(fmi->dev,
					     "bus %u CAU %u block %u page %u%s: status 49 with data that is not erased\n",
					     bus, cau, block, page, context ? " (SLC)" : "");
			ret = -EIO;
		} else {
			h2fmi_split_page(b->page, data, oob);
		}
	} else if (!ret && *status != PPN_ST_RETIRED) {
		dev_warn_ratelimited(fmi->dev, "bus %u CAU %u block %u page %u%s: page status %#04x\n",
				     bus, cau, block, page, context ? " (SLC)" : "", *status);
		ret = -EIO;
	} else if (ret) {
		dev_warn_ratelimited(fmi->dev, "bus %u CAU %u block %u page %u%s: read failed (%d)\n",
				     bus, cau, block, page, context ? " (SLC)" : "", ret);
	}
	mutex_unlock(&b->lock);
	return ret;
}

/* N42 iBEC 12H321, fmiss channel program RAM at 0xbff45248. */
static const u32 h2fmi_seq_ram[] = {
	0x08000077, 0x0800007d, SEQ_DELAY, 0x0a004040, 0x14040048,
	0x08000079, SEQ_DELAY, 0x0a004040, 0x0cff0000, 0x0d000000,
	0x08000079, SEQ_DELAY, 0x0a015140, 0x14040048,
	0x10040020, 0x10040018, 0x1004001c, 0x10040014, 0x0f040010,
	0x0000000b, 0x12040044, 0x0000000b, 0x0000000b, 0x0f040044,
	0x0000000b, SEQ_DELAY | 1,
	0x10040018, 0x10040014, 0x0f040010, 9, 0x12040044, 9, 9, 0x0f040044, 9,
	0x0f040014, 0xb0, 0x10040018, 0x0f040020, 2, 0x0f040010, 9,
	0x12040044, 9, 9, 0x0f040044, 9,
};

static void h2fmi_seq_load(struct h2fmi_bus *b)
{
	unsigned int i;

	lockdep_assert_held(&b->lock);
	if (b->seq_loaded)
		return;
	for (i = 0; i < ARRAY_SIZE(h2fmi_seq_ram); i++) {
		u32 word = h2fmi_seq_ram[i];

		if (word == SEQ_DELAY)
			word = b->delay100;
		else if (word == (SEQ_DELAY | 1))
			word = b->delay60;
		writel(word, b->seq + SEQ_RAM + 4 * i);
	}
	b->seq_loaded = true;
}

/* Each transaction supplies its own entry mode and clears pending events. */
static void h2fmi_seq_start(struct h2fmi_bus *b, u32 control)
{
	writel(b->seq_clock, b->seq + SEQ_CLOCK);
	writel(control, b->fmi + FMI_CONTROL);
	writel(U32_MAX, b->seq + SEQ_EVENT);
}

/* Both batch engines stop their DMA streams before resetting the controller. */
static void h2fmi_seq_recover(struct h2fmi *fmi, struct h2fmi_bus *b,
			      const struct h2fmi_ddr_state *state)
{
	writel(0x300, b->fmi + FMI_CONTROL);
	writel(0, b->fmc + FMC_RW_CTRL);
	writel(0, b->fmc + FMC_CE_CTRL);
	h2fmi_clear_irqs(b);
	if (h2fmi_revalidate_bus(fmi, b, state))
		h2fmi_fail(fmi);
}

struct h2fmi_read_job {
	struct h2fmi_command_time time;
	struct work_struct work;
	struct h2fmi *fmi;
	struct h2fmi_bus *b;
	struct apple_ppn_read *pages;
	unsigned int n, segments, next_dma, cmd_level, arg_level, results;
	void (*scatter)(void *);
	void *scatter_ctx;
	unsigned long deadline;
	bool active[2];
	int ret;
};

/* A logical data transfer can cross several 1 KiB hardware command lists.
 * DBR describes the entire stream and is programmed only on first start.
 */
static void h2fmi_read_chain(struct h2fmi_read_job *j, unsigned int stream)
{
	struct h2fmi_multi *m = j->b->multi;
	void __iomem *ch = j->fmi->cdma + CDMA_CH(j->b->dma_ch + stream);
	__le32 *d = m->desc[stream];
	u32 base = m->desc_addr[stream];
	unsigned int count = stream ? 1 : min(j->segments - j->next_dma, (unsigned int)CDMA_CHAIN_ROWS);
	unsigned int i;

	for (i = 0; i < count; i++, d += CDMA_CMD_SIZE / sizeof(*d)) {
		u32 flags = CDMA_ATTR_RX << 24 | CDMA_CMD_MEM;

		if (i + 1 == count)
			flags |= CDMA_CMD_LAST;
		d[0] = cpu_to_le32(base + (i + 1) * CDMA_CMD_SIZE);
		d[1] = cpu_to_le32(flags);
		d[2] = cpu_to_le32(stream ? m->meta_addr : m->data_addr[j->next_dma]);
		d[3] = cpu_to_le32(stream ? j->n * H2FMI_PAGE_OOB : m->data_len[j->next_dma++]);
	}
	d[1] = 0;
	dma_wmb();
	writel(base, ch + CDMA_CAR);
	writel(CDMA_CSR_START, ch + CDMA_CSR);
}

static void h2fmi_read_dma_start(struct h2fmi_read_job *j, unsigned int stream)
{
	struct h2fmi_bus *b = j->b;
	unsigned int channel = b->dma_ch + stream;
	void __iomem *ch = j->fmi->cdma + CDMA_CH(channel);

	if (!(readl(j->fmi->cdma + CDMA_CLK_STATUS) & BIT(channel)))
		h2fmi_cdma_clock(j->fmi, channel, true);
	writel(CDMA_CSR_ABORT, ch + CDMA_CSR);
	writel(((b->dma_req + stream) << 16) | (stream ? 0x28 : 0x38), ch + CDMA_DCR);
	writel(b->fifo + 4 * stream, ch + CDMA_DAR);
	writel(j->n * (stream ? H2FMI_PAGE_OOB : H2FMI_PAGE_DATA), ch + CDMA_DBR);
	j->active[stream] = true;
	h2fmi_read_chain(j, stream);
}

static int h2fmi_read_dma_poll(struct h2fmi_read_job *j, unsigned int stream)
{
	unsigned int channel = j->b->dma_ch + stream;
	void __iomem *ch = j->fmi->cdma + CDMA_CH(channel);
	u32 csr;

	if (!j->active[stream])
		return 0;
	csr = readl(ch + CDMA_CSR);
	if (csr & (CDMA_CSR_ERROR | CDMA_CSR_CMD_IRQ))
		return -EIO;
	if (!(csr & CDMA_CSR_HALTED))
		return 0;
	writel(CDMA_CSR_HALTED, ch + CDMA_CSR);
	if (!stream && j->next_dma < j->segments) {
		h2fmi_read_chain(j, stream);
		return 0;
	}
	if (readl(ch + CDMA_DBR))
		return -EIO;
	h2fmi_cdma_clock(j->fmi, channel, false);
	j->active[stream] = false;
	return 0;
}

static int h2fmi_read_service(struct h2fmi_read_job *j)
{
	if (readl(j->b->seq + SEQ_EVENT) & BIT(7))
		return -EIO;
	if (time_after_eq(jiffies, j->deadline))
		return -ETIMEDOUT;
	h2fmi_seq_pause();
	/* Data can stop at descriptor 31 while the sequencer waits for its
	 * FIFO to drain. Service that halt even inside a FIFO-space wait.
	 */
	return h2fmi_read_dma_poll(j, 0);
}

static int h2fmi_read_push(struct h2fmi_read_job *j, unsigned int port, u32 word)
{
	void __iomem *seq = j->b->seq;
	unsigned int *level = port == SEQ_ARG ? &j->arg_level : &j->cmd_level;
	int ret;

	while (*level >= SEQ_DEPTH) {
		*level = readl(seq + port + 4) & 0x3f;
		if (*level < SEQ_DEPTH)
			break;
		ret = h2fmi_read_service(j);
		if (ret)
			return ret;
	}
	writel(word, seq + port);
	(*level)++;
	return 0;
}

static int h2fmi_read_issue(struct h2fmi_read_job *j, unsigned int i)
{
	const u32 args[] = { 7, H2FMI_PAGE_RAW, j->b->multi->row[i],
			     i + 1 == j->n ? 0x370a : 0x3707 };
	unsigned int k;
	int ret;

	ret = h2fmi_read_push(j, SEQ_CMD, SEQ_SELECT | BIT(H2FMI_CE));
	for (k = 0; !ret && k < ARRAY_SIZE(args); k++)
		ret = h2fmi_read_push(j, SEQ_ARG, args[k]);
	return ret ?: h2fmi_read_push(j, SEQ_CMD, 0x11000e0c);
}

static int h2fmi_read_result(struct h2fmi_read_job *j, unsigned int i)
{
	struct apple_ppn_read *p = &j->pages[i];
	void __iomem *seq = j->b->seq;
	int ret;

	while (!j->results) {
		j->results = readl(seq + SEQ_RESULT_LEVEL) & 0x3f;
		if (j->results)
			break;
		ret = h2fmi_read_service(j);
		if (ret)
			return ret;
	}
	p->status = readl(seq + SEQ_RESULT);
	j->results--;
	switch (p->status) {
	case 0x40:
	case 0x42:
	case 0x44:
	case 0x49:
		p->ret = 0;
		break;
	default:
		p->ret = -EBADMSG;
	}
	return p->status & BIT(4) ? -EIO : 0;
}

static int h2fmi_read_output(struct h2fmi_read_job *j)
{
	struct h2fmi_bus *b = j->b;
	/* Toggle DDR has no inter-unit delay (bff05ab4-bff05acc). */
	const u32 words[] = {
		0x11000005, b->delay100, 0x0800007a, b->delay60,
		SEQ_DATA, SEQ_DATA, SEQ_DATA, SEQ_DATA, b->delay100,
	};
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(words); i++) {
		ret = h2fmi_read_push(j, SEQ_CMD, words[i]);
		if (ret)
			return ret;
	}
	return 0;
}

static int h2fmi_read_sequence(struct h2fmi_read_job *j)
{
	struct h2fmi_bus *b = j->b;
	unsigned int issued = 0, consumed = 0, i, stream;
	int ret;

	h2fmi_seq_load(b);
	writel(6, b->fmi + FMI_CONTROL);
	writel(0x2403, b->fmi + FMI_CONFIG);
	writel(0x20840004, b->fmi + FMI_PIO_CONFIG);
	h2fmi_seq_start(b, 0x5302);
	j->time.submit = ktime_get();

	j->deadline = jiffies + 2 * HZ;
	for (i = 0; i < j->n; i++) {
		while (issued < j->n && issued - i < SEQ_DEPTH) {
			ret = h2fmi_read_issue(j, issued++);
			if (ret)
				return ret;
		}
		if (!i) {
			h2fmi_read_dma_start(j, 0);
			h2fmi_read_dma_start(j, 1);
			if (j->scatter)
				j->scatter(j->scatter_ctx);
		}
		ret = h2fmi_read_push(j, SEQ_CMD, SEQ_SELECT | BIT(H2FMI_CE));
		if (!ret && i >= SEQ_DEPTH)
			ret = h2fmi_read_result(j, consumed++);
		if (!ret)
			ret = h2fmi_read_output(j);
		if (ret)
			return ret;
	}
	ret = h2fmi_read_push(j, SEQ_CMD, SEQ_SELECT | BIT(H2FMI_CE));
	if (!ret)
		ret = h2fmi_read_push(j, SEQ_CMD, 0x08000077);
	if (!ret)
		ret = h2fmi_read_push(j, SEQ_CMD, SEQ_SELECT);
	while (!ret && consumed < j->n)
		ret = h2fmi_read_result(j, consumed++);
	for (stream = 0; !ret && stream < 2; stream++) {
		j->deadline = jiffies + 2 * HZ;
		while (!ret && j->active[stream]) {
			h2fmi_wait_dma_irq(j->fmi, b, stream, H2FMI_IRQ_CDMA);
			ret = h2fmi_read_dma_poll(j, stream);
			if (!ret && j->active[stream])
				ret = h2fmi_read_service(j);
		}
	}
	return ret;
}

static void h2fmi_read_bus(struct h2fmi_read_job *j)
{
	struct h2fmi_bus *b = j->b;
	struct h2fmi_multi *m = b->multi;
	struct h2fmi_ddr_state state;
	unsigned int i, k;
	int ret;

	ret = h2fmi_lock(j->fmi, b);
	if (ret)
		goto failed;
	if (b->failed || b->sdr) {
		ret = -EIO;
		goto unlock;
	}
	for (i = 0; i < j->n; i++) {
		struct apple_ppn_read *p = &j->pages[i];

		ret = h2fmi_page_row(&b->geometry, p->cau, p->block, p->page, &m->row[i]);
		if (ret)
			goto unmap;
		if (!p->target[0] && !p->target[1] && !p->target[2] && !p->target[3]) {
			dma_addr_t addr = dma_map_page(j->fmi->dev, virt_to_page(p->data),
						      offset_in_page(p->data), H2FMI_PAGE_DATA, DMA_FROM_DEVICE);

			if (dma_mapping_error(j->fmi->dev, addr)) {
				ret = -ENOMEM;
				goto unmap;
			}
			m->data_len[j->segments] = H2FMI_PAGE_DATA;
			m->data_addr[j->segments++] = addr;
			continue;
		}
		for (k = 0; k < 4; k++) {
			u8 *bounce = p->data ? p->data + k * 4096 : NULL;
			struct page *dest = p->target[k] ?: virt_to_page(bounce);
			unsigned int off = p->target[k] ? 0 : offset_in_page(bounce);
			dma_addr_t addr = dma_map_page(j->fmi->dev, dest, off, 4096, DMA_FROM_DEVICE);

			if (dma_mapping_error(j->fmi->dev, addr)) {
				ret = -ENOMEM;
				goto unmap;
			}
			m->data_len[j->segments] = 4096;
			m->data_addr[j->segments++] = addr;
		}
	}
	h2fmi_save_ddr(b, &state);
	ret = h2fmi_read_sequence(j);
	j->time.complete = ktime_get();
	if (ret) {
		for (i = 2; i-- > 0; )
			if (j->active[i] && h2fmi_cdma_cancel(j->fmi, b->dma_ch + i))
				b->failed = true;
		h2fmi_seq_recover(j->fmi, b, &state);
	} else {
		dma_rmb();
		for (i = 0; i < j->n; i++)
			memcpy(j->pages[i].oob, m->meta + i * H2FMI_PAGE_OOB, H2FMI_PAGE_OOB);
	}
unmap:
	for (i = 0; i < j->segments; i++)
		dma_unmap_page(j->fmi->dev, m->data_addr[i], m->data_len[i], DMA_FROM_DEVICE);
unlock:
	mutex_unlock(&b->lock);
failed:
	j->ret = ret;
	if (ret)
		for (i = 0; i < j->n; i++)
			j->pages[i].ret = ret;
}

static void h2fmi_read_work(struct work_struct *work)
{
	struct h2fmi_read_job *j = container_of(work, struct h2fmi_read_job, work);
	unsigned int noio = memalloc_noio_save();

	h2fmi_read_bus(j);
	memalloc_noio_restore(noio);
}

static bool h2fmi_multi_read_enabled(void *priv)
{
	struct h2fmi *fmi = priv;

	return (H2FMI_DMA & H2FMI_DMA_READ) && !test_bit(0, &fmi->dma_off) &&
	       !READ_ONCE(fmi->bus[0].sdr) && !READ_ONCE(fmi->bus[1].sdr);
}

static int h2fmi_ppn_read_overlap(void *priv, struct apple_ppn_read *pages, unsigned int n,
				  void (*scatter)(void *), void *ctx)
{
	struct h2fmi *fmi = priv;
	struct h2fmi_read_job jobs[H2FMI_BUSES] = {};
	unsigned int bus, i;
	ktime_t start = ktime_get();

	if (!h2fmi_multi_read_enabled(fmi))
		return -EOPNOTSUPP;
	if (!pages || !n || n > H2FMI_BUSES * APPLE_PPN_READ_MAX_PER_BUS)
		return -EINVAL;
	for (i = 0; i < n; i++) {
		struct apple_ppn_read *p = &pages[i];
		struct h2fmi_read_job *j;

		bus = p->bus;
		if (bus >= H2FMI_BUSES || (i && pages[i - 1].bus > bus) || !p->oob ||
		    (!p->data && (!p->target[0] || !p->target[1] || !p->target[2] || !p->target[3])))
			return -EINVAL;
		j = &jobs[bus];
		if (!j->n) {
			j->b = &fmi->bus[bus];
			j->fmi = fmi;
			j->pages = p;
		}
		if (++j->n > APPLE_PPN_READ_MAX_PER_BUS)
			return -E2BIG;
		p->status = 0;
		p->ret = -ECANCELED;
	}
	jobs[!jobs[0].n].scatter = scatter;
	jobs[!jobs[0].n].scatter_ctx = ctx;
	if (jobs[0].n && jobs[1].n) {
		INIT_WORK_ONSTACK(&jobs[1].work, h2fmi_read_work);
		queue_work(fmi->wq, &jobs[1].work);
		h2fmi_read_bus(&jobs[0]);
		flush_work(&jobs[1].work);
		destroy_work_on_stack(&jobs[1].work);
	} else {
		h2fmi_read_bus(jobs[0].n ? &jobs[0] : &jobs[1]);
	}
	h2fmi_count_overlap(&jobs[0].time, &jobs[1].time);
	spin_lock(&h2fmi_stats_lock);
	for (bus = 0; bus < H2FMI_BUSES; bus++)
		if (jobs[bus].time.submit)
			xfer_multi_max_pages = max(xfer_multi_max_pages, jobs[bus].n);
	xfer_multi_reads++;
	xfer_multi_read_pages += n;
	xfer_multi_read_us += ktime_us_delta(ktime_get(), start);
	spin_unlock(&h2fmi_stats_lock);
	return jobs[0].ret ?: jobs[1].ret;
}

static int h2fmi_ppn_read_pages(void *priv, struct apple_ppn_read *pages, unsigned int n)
{
	return h2fmi_ppn_read_overlap(priv, pages, n, NULL, NULL);
}

/* A sequencer exception can end the data stream before every row has
 * produced bytes. In that case the caller retries the window individually.
 * For exceptional rows of a completed stream use the canonical reader:
 * it owns retirement, uECC and the bounded clean-status normalization.
 */
static int h2fmi_ppn_read_scan_pages(void *priv, struct apple_ppn_read *pages, unsigned int n)
{
	unsigned int i;
	int ret = h2fmi_ppn_read_pages(priv, pages, n);

	if (ret)
		return ret;
	for (i = 0; i < n; i++) {
		struct apple_ppn_read *p = &pages[i];

		/* Status belongs to this row of a transport-complete command.
		 * These three VFL results carry the uncorrectable bit. A general
		 * error (0x51) has already taken the controller recovery path.
		 */
		if (p->status == 0x43 || p->status == PPN_ST_RETIRED || p->status == 0xc1) {
			p->ret = -EBADMSG;
			continue;
		}
		if (!p->ret && (p->status == PPN_ST_GOOD || p->status == PPN_ST_REFRESH ||
		    (p->status == PPN_ST_ERASED && !memchr_inv(p->data, 0xff, H2FMI_PAGE_DATA) &&
		     !memchr_inv(p->oob, 0xff, H2FMI_PAGE_OOB))))
			continue;
		p->ret = h2fmi_ppn_read(priv, p->bus, p->cau, p->block, p->page, false,
					p->data, p->oob, &p->status);
	}
	return 0;
}

static int h2fmi_ppn_program(void *priv, unsigned int bus, unsigned int cau,
			     unsigned int block, unsigned int page,
			     const u8 *data, const u8 *oob)
{
	struct h2fmi *fmi = priv;

	if (bus >= H2FMI_BUSES)
		return -EINVAL;
	return h2fmi_program_page(fmi, &fmi->bus[bus], cau, block, page, data, oob);
}

/*
 * The single-row iBEC erase queue sends 6A/D7, checks queue status (79)
 * and operation status (77/7D), then ends the operation (77). Do not
 * retry an uncertain erase. The caller holds the bus lock through readback.
 */
static int h2fmi_erase_transaction(struct h2fmi *fmi, struct h2fmi_bus *b, u32 row)
{
	struct h2fmi_ddr_state state;
	u8 queued = 0, completed = 0;
	int ret;

	if (b->failed)
		return -EIO;
	if (b->sdr) {
		h2fmi_sdr_reset(b);
		writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
		h2fmi_sdr_clear(b);
		ret = h2fmi_cmd_addr_cmd(fmi, b, 0x6a, 0xd7, row, 4);
		if (!ret)
			ret = h2fmi_cmd1(fmi, b, 0x79);
		if (!ret)
			ret = h2fmi_sdr_poll(fmi, b, &queued);
		if (!ret)
			ret = h2fmi_sdr_status(fmi, b, &completed);
		if (!ret)
			ret = h2fmi_cmd1(fmi, b, 0x77);
		writel(0, b->fmc + FMC_CE_CTRL);
		h2fmi_sdr_reset(b);
		goto done;
	}
	h2fmi_save_ddr(b, &state);
	if (state.on != FMC_ON_DDR) {
		h2fmi_fail(fmi);
		return -EIO;
	}

	writel(1u << H2FMI_CE, b->fmc + FMC_CE_CTRL);
	h2fmi_clear_irqs(b);
	ret = h2fmi_cmd_addr_cmd(fmi, b, 0x6a, 0xd7, row, 4);
	if (!ret)
		ret = h2fmi_write_status(fmi, b, &queued, &state);
	if (!ret)
		ret = h2fmi_status(fmi, b, &completed, H2FMI_WAIT_MUTATE, &state);
	if (!ret)
		ret = h2fmi_cmd1(fmi, b, 0x77);
done:
	if (!ret && fmi->ibec_erase_status) {
		/*
		 * As the 12H321 iBEC's erase queue judges it (0xbff08204,
		 * 0xbff079a4): a status counts once ready (40) is set, and
		 * the erase failed only if bit 4 (10) is set in the queue or
		 * the completion status. The iPhone 5's package answers the
		 * queue with 44 on almost every erase, a pass there. Every
		 * erased page is still read back afterwards.
		 */
		if (!(queued & PPN_ST_GOOD) || (queued & 0x10) ||
		    !(completed & PPN_ST_GOOD) || (completed & 0x10)) {
			dev_err(fmi->dev, "PPN erase row %08x: queue %02x, completion %02x\n",
				row, queued, completed);
			ret = -EIO;
		}
	} else if (!ret && (queued != PPN_ST_GOOD || completed != PPN_ST_GOOD)) {
		dev_err(fmi->dev, "PPN erase row %08x: queue %02x, completion %02x\n",
			row, queued, completed);
		ret = -EIO;
	}
	h2fmi_finish_transaction(fmi, b, &state, ret);
	return ret;
}

static int h2fmi_ppn_erase(void *priv, unsigned int bus, unsigned int cau,
			   unsigned int block)
{
	struct h2fmi *fmi = priv;
	struct h2fmi_bus *b;
	unsigned int page;
	ktime_t start;
	u32 row;
	u8 status;
	int ret;

	if (fmi->read_only)
		return -EROFS;
	if (bus >= H2FMI_BUSES)
		return -EINVAL;
	b = &fmi->bus[bus];
	ret = h2fmi_erase_row(&b->geometry, cau, block, &row);
	if (ret)
		return ret;

	if (h2fmi_inject(h2fmi_fail_erase)) {
		dev_warn(fmi->dev, "PPN erase row %08x: injected failure\n", row);
		return -EIO;
	}
	/* Long SFTL jobs reach the NAND page by page: let the scheduler (and the
	 * watchdog's pinger) run between pages on a non-preemptible kernel. */
	cond_resched();
	ret = h2fmi_lock(fmi, b);
	if (ret)
		return ret;
	start = ktime_get();
	ret = h2fmi_erase_transaction(fmi, b, row);
	for (page = 0; !ret && page < b->geometry.pages; page++) {
		ret = h2fmi_read_raw_page(fmi, b, row + page, &status);
		if (!ret && !h2fmi_page_erased(fmi, status, b->page)) {
			h2fmi_fail(fmi);
			dev_err(fmi->dev, "PPN erase readback row %08x: status %02x\n",
				row + page, status);
			ret = -EIO;
		}
	}
	if (!ret)
		h2fmi_count(&xfer_erase_us, &xfer_erases, start);
	mutex_unlock(&b->lock);
	return ret;
}

struct h2fmi_erase_work {
	struct work_struct work;
	struct h2fmi *fmi;
	unsigned long deadline;
	unsigned int block, bus;
	u16 lanes;
	int ret;
};

static void h2fmi_erase_bus(struct h2fmi_erase_work *job)
{
	unsigned int lane;

	for (lane = job->bus; lane < 4; lane += 2) {
		if (!(job->lanes & BIT(lane)))
			continue;
		if (time_after_eq(jiffies, job->deadline)) {
			job->ret = -ETIMEDOUT;
			return;
		}
		job->ret = h2fmi_ppn_erase(job->fmi, job->bus, lane >> 1, job->block);
		if (job->ret)
			return;
	}
}

static void h2fmi_erase_worker(struct work_struct *work)
{
	struct h2fmi_erase_work *job = container_of(work, struct h2fmi_erase_work, work);
	unsigned int noio = memalloc_noio_save();

	h2fmi_erase_bus(job);
	memalloc_noio_restore(noio);
}

static int h2fmi_erase_lanes(void *priv, unsigned int block, u16 lanes, unsigned long deadline)
{
	struct h2fmi *fmi = priv;
	struct h2fmi_erase_work a = { .fmi = fmi, .deadline = deadline, .block = block, .lanes = lanes };
	struct h2fmi_erase_work b = a;

	if (!lanes || (lanes & ~0xf))
		return -EINVAL;
	b.bus = 1;
	if (fmi->wq && (lanes & 5) && (lanes & 10)) {
		INIT_WORK_ONSTACK(&b.work, h2fmi_erase_worker);
		queue_work(fmi->wq, &b.work);
		h2fmi_erase_bus(&a);
		flush_work(&b.work);
		destroy_work_on_stack(&b.work);
	} else {
		h2fmi_erase_bus(&a);
		if (!a.ret)
			h2fmi_erase_bus(&b);
	}
	return a.ret ?: b.ret;
}

static void h2fmi_destroy_wq(void *wq)
{
	destroy_workqueue(wq);
}

static bool h2fmi_read_dma_init(struct h2fmi *fmi)
{
	struct device *dev = fmi->dev;
	unsigned int i, stream;

	for (i = 0; i < H2FMI_BUSES; i++) {
		struct h2fmi_bus *b = &fmi->bus[i];
		struct h2fmi_multi *m;

		if (!b->seq)
			return false;
		m = devm_kzalloc(dev, sizeof(*m), GFP_KERNEL);
		if (!m)
			return false;
		for (stream = 0; stream < 2; stream++) {
			m->desc[stream] = dmam_alloc_coherent(dev, 0x400, &m->desc_addr[stream],
							     GFP_KERNEL);
			if (!m->desc[stream])
				return false;
		}
		m->meta = dmam_alloc_coherent(dev, APPLE_PPN_READ_MAX_PER_BUS * H2FMI_PAGE_OOB,
					     &m->meta_addr, GFP_KERNEL);
		if (!m->meta)
			return false;
		b->multi = m;
	}
	return true;
}

static int h2fmi_register_sftl(struct h2fmi *fmi)
{
	const struct h2fmi_geometry *g = &fmi->bus[0].geometry;
	struct apple_ppn provider = {
		.dev = fmi->dev,
		.ops = &fmi->ppn_ops,
		.priv = fmi,
		.access = &fmi->access,
		.buses = H2FMI_BUSES,
		.caus = g->caus,
		.blocks = g->blocks,
		.pages = g->pages,
	};

	/* The recovery supports the measured 64 GB and 16 GB profiles. */
	if (!IS_ENABLED(CONFIG_MTD_APPLE_SFTL) ||
	    !((g->caus == 8 && g->blocks == 2088 && g->pages == 128 && g->slc_pages == 64) ||
	      (g->caus == 2 && g->blocks == 1064 && g->pages == 256 && g->slc_pages == 128) ||
	      (g->caus == 2 && g->blocks == 1056 && g->pages == 256 && g->slc_pages == 128)))
		return 0;
	fmi->ppn_ops.read_page = h2fmi_ppn_read;
	if (fmi->a6)
		fmi->wq = alloc_workqueue("h2fmi", WQ_MEM_RECLAIM | WQ_UNBOUND | WQ_HIGHPRI, 1);
	if (fmi->wq && devm_add_action_or_reset(fmi->dev, h2fmi_destroy_wq, fmi->wq))
		fmi->wq = NULL;
	if (fmi->wq && h2fmi_read_dma_init(fmi))
		fmi->ppn_ops.read_pages = h2fmi_ppn_read_scan_pages;
	/* A read-only provider has neither program nor erase: SFTL stays read-only. */
	if (fmi->read_only)
		goto publish;
	fmi->ppn_ops.program_page = h2fmi_ppn_program;
	/*
	 * Erase follows the discovered geometry. SFTL verifies every erased
	 * block blank in both views and checks its accounting before reuse.
	 */
	if (h2fmi_erase_geometry_valid(g)) {
		fmi->ppn_ops.erase_block = h2fmi_ppn_erase;
		if (fmi->a6 && g->blocks == H2FMI_SANDISK_BLOCKS && g->caus == 2)
			fmi->ppn_ops.erase_lanes = h2fmi_erase_lanes;
	} else
		dev_info(fmi->dev,
			 "PPN geometry %u CAUs x %u blocks x %u pages: erase disabled; reclamation stays off\n",
			 g->caus, g->blocks, g->pages);
publish:
	fmi->sftl = platform_device_register_data(fmi->dev, "apple-sftl",
						 PLATFORM_DEVID_AUTO,
						 &provider, sizeof(provider));
	if (IS_ERR(fmi->sftl))
		return PTR_ERR(fmi->sftl);
	return 0;
}

/*
 * Turn the PPN's status byte into what MTD expects back from _read_oob: a
 * count of corrected bitflips, or a negative errno.
 *
 * The package corrects its own data and will not say how much it had to
 * correct, only whether the page wants rewriting -- so "wants rewriting"
 * becomes one bitflip, which is bitflip_threshold, which is what makes
 * mtd_read_oob() hand the caller -EUCLEAN.  That is the signal UBI scrubs on.
 * An erased page is not an error; a retired block is.
 */
static int h2fmi_bitflips(struct mtd_info *mtd, u8 st)
{
	int ret = h2fmi_page_status(st);

	if (ret < 0)
		dev_err_ratelimited(mtd->dev.parent,
				    "%s: page status 0x%02x\n", mtd->name, st);
	return ret;
}

/*
 * The whole read path.  mtd_read() builds an mtd_oob_ops and comes through
 * here too, so this has to cope with an unaligned start, any length, and
 * either buffer on its own -- a driver may implement _read or _read_oob but
 * not both, and _read_oob is the one that can carry the metadata.
 */
static int h2fmi_mtd_read_oob(struct mtd_info *mtd, loff_t from,
			      struct mtd_oob_ops *ops)
{
	size_t oobavail = mtd_oobavail(mtd, ops);
	size_t len = ops->len, ooblen = ops->ooblen;
	u8 *datbuf = ops->datbuf, *oobbuf = ops->oobbuf;
	u32 ooboffs = ops->ooboffs;
	u8 oob[H2FMI_PAGE_OOB];
	int maxbitflips = 0;
	u8 *page = NULL;
	int ret = 0;

	ops->retlen = 0;
	ops->oobretlen = 0;
	if (!len && !ooblen)
		return 0;

	while (len || ooblen) {
		loff_t base = from & ~(loff_t)H2FMI_PAGE_MASK;
		u32 skip = (u32)(from - base);
		bool direct = false;
		u8 *dst = NULL;
		u8 st = 0;
		int bf;

		/* A whole aligned page -- which is every page of a large read,
		 * and so nearly all of them -- is split straight into the
		 * caller's buffer.  The bounce is only for a partial page, and
		 * is only allocated if one turns up. */
		if (len) {
			if (!skip && len >= H2FMI_PAGE_DATA) {
				dst = datbuf;
				direct = true;
			} else {
				if (!page) {
					page = kmalloc(H2FMI_PAGE_DATA, GFP_KERNEL);
					if (!page) {
						ret = -ENOMEM;
						break;
					}
				}
				dst = page;
			}
		}

		ret = h2fmi_read_page_at(mtd, base, dst, oob, &st);
		if (ret) {
			/* MEMREAD retries ECC errors. No bytes were returned, so
			 * report a terminal error instead of repeating this page.
			 */
			if (ret == -EBADMSG)
				ret = -EIO;
			break;
		}

		bf = h2fmi_bitflips(mtd, st);
		if (bf < 0) {
			mtd->ecc_stats.failed++;
			ret = -EIO;
			break;
		}
		mtd->ecc_stats.corrected += bf;
		maxbitflips = max(maxbitflips, bf);

		if (len) {
			size_t n = min_t(size_t, len, H2FMI_PAGE_DATA - skip);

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

		from = base + H2FMI_PAGE_DATA;
		if (from >= mtd->size)
			break;
	}

	kfree(page);
	return ret ? ret : maxbitflips;
}

/*
 * A retired block answers 0x45 on every page, which is the PPN saying so
 * directly -- there is no marker to interpret and no table to keep.
 */
static int h2fmi_mtd_block_isbad(struct mtd_info *mtd, loff_t ofs)
{
	u8 st = 0;
	int ret;

	ofs &= ~(loff_t)(mtd->erasesize - 1);
	ret = h2fmi_read_page_at(mtd, ofs, NULL, NULL, &st);
	if (ret)
		return ret;
	if (st == PPN_ST_RETIRED)
		return 1;
	return h2fmi_page_status(st) < 0 ? -EIO : 0;
}

static int h2fmi_setup_mtd(struct h2fmi *fmi, int idx)
{
	struct mtd_info *mtd = &fmi->mtd[idx];
	struct h2fmi_die *die = &fmi->die[idx];
	const struct h2fmi_geometry *g = &fmi->bus[0].geometry;

	die->fmi = fmi;
	die->bus = idx / g->caus;
	die->cau = idx % g->caus;

	mtd->priv = die;
	mtd->dev.parent = fmi->dev;
	mtd->owner = THIS_MODULE;
	mtd->name = devm_kasprintf(fmi->dev, GFP_KERNEL, "apple-nand%d", idx);
	if (!mtd->name)
		return -ENOMEM;

	mtd->type = MTD_NANDFLASH;
	/* Page metadata is MTD OOB.  Pages are programmed whole, data and OOB
	 * together; there is no erase.  A read-only instance has no write
	 * method at all, so the MTD core answers every write with an error. */
	mtd->flags = fmi->raw_read_only ? MTD_NO_ERASE : MTD_WRITEABLE | MTD_NO_ERASE;
	mtd->erasesize = g->pages * H2FMI_PAGE_DATA;
	mtd->size = (u64)g->blocks * mtd->erasesize;
	mtd->writesize = H2FMI_PAGE_DATA;
	mtd->writebufsize = H2FMI_PAGE_DATA;
	mtd->oobsize = H2FMI_PAGE_OOB;
	mtd->oobavail = H2FMI_PAGE_OOB;
	/* The package corrects its own data and never says by how much, only
	 * whether the page wants rewriting.  So: one notional bit of strength,
	 * a threshold of one, and _read_oob returns 1 for "wants rewriting" --
	 * which mtd_read_oob() then reports to the caller as -EUCLEAN.  With
	 * ecc_strength left at 0 the core treats the device as having no ECC
	 * and throws that signal away. */
	mtd->ecc_strength = 1;
	mtd->bitflip_threshold = 1;

	/* _read_oob only: add_mtd_device() rejects a driver that has both. */
	mtd->_read_oob = h2fmi_mtd_read_oob;
	if (!fmi->raw_read_only)
		mtd->_write_oob = h2fmi_mtd_write_oob;
	mtd->_block_isbad = h2fmi_mtd_block_isbad;

	return mtd_device_register(mtd, NULL, 0);
}

/*
 * The PMGR gates listed in the node's clocks (S5L8950X: FMI0, FMI0-BCH,
 * FMI1, FMI1-BCH, FMI-DLL) are switched on before the first register
 * access: on the A6 a read of a gated block stalls the bus without an
 * abort.  Each gate's state as iBoot left it is logged.  A node without
 * clocks (P105) is unchanged: nothing is switched.
 *
 * They are never switched off again, not after a failed probe and not on
 * unbind: the ADT lists the same ids as power gates, so switching them off
 * would drop the DDR and DLL state iBoot trained, which only a reboot
 * restores, and would turn any later access into a bus stall.  The enable
 * count is kept, so clk_disable_unused leaves them alone too.
 */
static int h2fmi_clocks(struct h2fmi *fmi)
{
	int i, ret;

	fmi->nclks = devm_clk_bulk_get_all(fmi->dev, &fmi->clks);
	if (fmi->nclks < 0)
		return dev_err_probe(fmi->dev, fmi->nclks, "PMGR gates\n");
	if (!fmi->nclks)
		return 0;
	for (i = 0; i < fmi->nclks; i++)
		dev_info(fmi->dev, "PMGR gate %s was %s\n",
			 __clk_get_name(fmi->clks[i].clk),
			 __clk_is_enabled(fmi->clks[i].clk) ? "on" : "off");
	ret = clk_bulk_prepare_enable(fmi->nclks, fmi->clks);
	if (ret)
		return dev_err_probe(fmi->dev, ret, "enabling the PMGR gates\n");
	return 0;
}

/*
 * CDMA for page data: the node's seventh window and one <channel request>
 * pair per bus in "apple,dma-channels".  Anything missing leaves PIO.
 */
static void h2fmi_dma_init(struct platform_device *pdev, struct h2fmi *fmi,
			   const struct h2fmi_soc *soc)
{
	struct device *dev = &pdev->dev;
	struct resource *cdma, *res;
	u32 pair[2 * H2FMI_BUSES];
	int i;

	if (!soc->cdma)
		return;
	cdma = platform_get_resource(pdev, IORESOURCE_MEM, H2FMI_BUSES * 3);
	if (!cdma || of_property_read_u32_array(dev->of_node, "apple,dma-channels",
						pair, ARRAY_SIZE(pair))) {
		dev_info(dev, "no CDMA in the node: page data by PIO\n");
		return;
	}
	for (i = 0; i < H2FMI_BUSES; i++)
		if (!pair[2 * i] || pair[2 * i + 1] > 0x3f ||
		    CDMA_CH(pair[2 * i] + 1) > resource_size(cdma)) {
			dev_warn(dev, "bad apple,dma-channels: page data by PIO\n");
			return;
		}
	if (dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32)))
		return;
	/* devm_ioremap, not _resource: the engine serves other blocks too. */
	fmi->cdma = devm_ioremap(dev, cdma->start, resource_size(cdma));
	if (!fmi->cdma)
		return;
	for (i = 0; i < H2FMI_BUSES; i++) {
		struct h2fmi_bus *b = &fmi->bus[i];

		res = platform_get_resource(pdev, IORESOURCE_MEM, i * 3);
		b->fifo = res->start + FMI_DATA;
		b->dma_ch = pair[2 * i];
		b->dma_req = pair[2 * i + 1];
		b->verify_left = H2FMI_DMA_VERIFY;
		b->verify = devm_kmalloc(dev, H2FMI_PAGE_RAW, GFP_KERNEL);
		b->cmds = dmam_alloc_coherent(dev, CDMA_CMD_BYTES, &b->cmds_bus,
					      GFP_KERNEL);
		if (!b->verify || !b->cmds) {
			fmi->bus[0].cmds = NULL;
			fmi->bus[1].cmds = NULL;
			dev_warn(dev, "no CDMA memory: page data by PIO\n");
			return;
		}
		dev_info(dev, "bus %d: CDMA channel %u, request %u, FIFO 0x%08x\n",
			 i, b->dma_ch, b->dma_req, b->fifo);
	}
	dev_info(dev, "CDMA channel clocks 0x%08x\n",
		 readl(fmi->cdma + CDMA_CLK_STATUS));
}

static void h2fmi_seq_init(struct platform_device *pdev, struct h2fmi *fmi, unsigned int bus)
{
	struct h2fmi_bus *b = &fmi->bus[bus];
	struct resource *cdma = platform_get_resource(pdev, IORESOURCE_MEM, H2FMI_BUSES * 3);
	struct resource *base = platform_get_resource(pdev, IORESOURCE_MEM, bus * 3);
	struct device *dev = fmi->dev;

	if (!b->gate || b->sdr || !b->cmds ||
	    b->geometry.blocks != H2FMI_SANDISK_BLOCKS || b->dma_ch != 5 + 2 * bus ||
	    b->dma_req != 2 * bus || CDMA_CH(b->dma_ch + 2) > resource_size(cdma))
		return;

	b->seq = devm_ioremap(dev, base->start + 0xc0000, 0x4000);
	if (!b->seq) {
		dev_warn(dev, "bus %u: sequencer mapping failed, using single pages\n", bus);
		return;
	}
	/* Keep the clock iBoot programmed. The N42 ADT identifies the FMI
	 * clock as 0x12a, arm-io/clock-frequencies[0x2a] = 256500000 Hz.
	 */
	b->seq_clock = readl(b->seq + SEQ_CLOCK) ?: 256500000;
	b->delay100 = SEQ_DELAY | ((b->seq_clock / 1000) * 100 / 1000000);
	b->delay60 = SEQ_DELAY | ((b->seq_clock / 1000) * 60 / 1000000);
}

/*
 * The FMC interrupts (ADT: 33 for bus 0, 34 for bus 1), for irq_wait.  They
 * stay disabled except during an interrupt status wait.  Without them the
 * waits poll, as before.
 */
static void h2fmi_request_irqs(struct platform_device *pdev, struct h2fmi *fmi)
{
	int i, irq, ret;

	for (i = 0; i < H2FMI_BUSES; i++) {
		struct h2fmi_bus *b = &fmi->bus[i];

		unsigned int stream;

		for (stream = 0; b->seq && stream < 2; stream++) {
			struct h2fmi_dma_irq *line = &b->dma_irq[stream];

			irq = platform_get_irq_optional(pdev, 2 + i * 2 + stream);
			if (irq <= 0)
				continue;
			init_completion(&line->done);
			/* AIC1 masks a line as it delivers it, behind the core's
			 * back: after a lazy disable the core thinks the line is
			 * unmasked and enable_irq() never opens it again (round 1:
			 * one interrupt per line per boot). Disable by masking.
			 */
			irq_set_status_flags(irq, IRQ_DISABLE_UNLAZY);
			ret = devm_request_irq(&pdev->dev, irq, h2fmi_dma_irq, IRQF_NO_AUTOEN,
					       "h2fmi-cdma", line);
			if (!ret)
				line->irq = irq;
		}

		irq = platform_get_irq_optional(pdev, i);
		if (irq <= 0) {
			dev_warn(&pdev->dev, "bus %d: no interrupt (%d); status waits poll\n", i, irq);
			continue;
		}
		irq_set_status_flags(irq, IRQ_DISABLE_UNLAZY);
		ret = devm_request_irq(&pdev->dev, irq, h2fmi_irq, IRQF_NO_AUTOEN,
				       i ? "h2fmi1" : "h2fmi0", b);
		if (ret) {
			dev_warn(&pdev->dev, "bus %d: interrupt %d not requested (%d); status waits poll\n",
				 i, irq, ret);
			continue;
		}
		b->irq = irq;
		dev_info(&pdev->dev, "bus %d: FMC interrupt %d, CDMA interrupts %d %d (irq_wait=%#x)\n",
			 i, irq, b->dma_irq[0].irq, b->dma_irq[1].irq, irq_wait);
	}
}

static int h2fmi_probe(struct platform_device *pdev)
{
	const struct h2fmi_soc *soc;
	struct h2fmi *fmi;
	int i, ret;

	BUILD_BUG_ON(H2FMI_PAGE_DATA != (1 << H2FMI_PAGE_SHIFT));
	BUILD_BUG_ON(H2FMI_PAGE_RAW != 16448);

	soc = of_device_get_match_data(&pdev->dev);
	if (!soc)
		return -ENODEV;
	fmi = devm_kzalloc(&pdev->dev, sizeof(*fmi), GFP_KERNEL);
	if (!fmi)
		return -ENOMEM;
	fmi->dev = &pdev->dev;
	fmi->a6 = soc == &h2fmi_s5l8950x;
	/* Both guards hold from the first command on: nothing is programmed
	 * or erased before the geometry table has said the package may be. */
	fmi->read_only = true;
	fmi->sdr_allowed = !soc->no_sdr_reset;
	fmi->clean_by_status = soc->clean_by_status;
	fmi->ibec_erase_status = soc->ibec_erase_status;
	apple_ppn_access_init(&fmi->access);

	ret = h2fmi_clocks(fmi);
	if (ret)
		return ret;

	/* Six regions, in the ADT's order: FMI, FMC, ECC for bus 0, then bus 1. */
	for (i = 0; i < H2FMI_BUSES; i++) {
		struct h2fmi_bus *b = &fmi->bus[i];

		b->fmi = devm_platform_ioremap_resource(pdev, i * 3 + 0);
		if (IS_ERR(b->fmi))
			return PTR_ERR(b->fmi);
		b->fmc = devm_platform_ioremap_resource(pdev, i * 3 + 1);
		if (IS_ERR(b->fmc))
			return PTR_ERR(b->fmc);
		b->ecc = devm_platform_ioremap_resource(pdev, i * 3 + 2);
		if (IS_ERR(b->ecc))
			return PTR_ERR(b->ecc);

		/* The A6X binds through the A6's entry; its PMGR is elsewhere. */
		if (soc == &h2fmi_s5l8950x &&
		    !of_device_is_compatible(pdev->dev.of_node, "apple,s5l8955x-fmi")) {
			/* S5L8950X PMGR indices 0x32 (FMI0) and 0x34 (FMI1). */
			b->gate = devm_ioremap(&pdev->dev, 0x3f1010c8 + 8 * i, sizeof(u32));
			if (!b->gate)
				return -ENOMEM;
		}
		mutex_init(&b->lock);
		init_completion(&b->irq_done);
		b->page = devm_kzalloc(&pdev->dev, H2FMI_PAGE_RAW, GFP_KERNEL);
		if (!b->page)
			return -ENOMEM;

		/* iBoot read the NAND to boot and leaves the block clocked and
		 * in DDR.  Only gates named in the node are switched on (see
		 * h2fmi_clocks()).  If the interface is not in DDR, the packages
		 * are reset and run in SDR where the platform allows it. */
		dev_info(&pdev->dev, "bus %d: FMC_ON=0x%08x IF_CTRL=0x%08x\n",
			 i, readl(b->fmc + FMC_ON), readl(b->fmc + FMC_IF_CTRL));
	}

	h2fmi_dma_init(pdev, fmi, soc);

	/* Without iBoot's DDR state, bring both packages up in SDR first. */
	if (readl(fmi->bus[0].fmc + FMC_ON) != FMC_ON_DDR ||
	    readl(fmi->bus[1].fmc + FMC_ON) != FMC_ON_DDR) {
		if (!fmi->sdr_allowed)
			return dev_err_probe(&pdev->dev, -ENODEV,
					     "interface not in DDR and no SDR reset allowed\n");
		mutex_lock(&fmi->bus[0].lock);
		mutex_lock_nested(&fmi->bus[1].lock, SINGLE_DEPTH_NESTING);
		ret = h2fmi_sdr_bringup(fmi, NULL);
		mutex_unlock(&fmi->bus[1].lock);
		mutex_unlock(&fmi->bus[0].lock);
		if (ret)
			return dev_err_probe(&pdev->dev, ret, "PPN SDR bring-up failed\n");
	}

	/* Query both packages before publishing any part of the inventory. */
	for (i = 0; i < H2FMI_BUSES; i++) {
		ret = h2fmi_read_geometry(fmi, &fmi->bus[i]);
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
					     "bus %d: PPN discovery failed\n", i);
		if (i && memcmp(&fmi->bus[0].geometry, &fmi->bus[i].geometry,
				sizeof(fmi->bus[0].geometry)))
			return dev_err_probe(&pdev->dev, -EINVAL,
					     "PPN package geometries disagree\n");
	}
	fmi->read_only = !h2fmi_instance_writable(&fmi->bus[0].geometry, fmi->a6);
	fmi->raw_read_only = fmi->read_only || soc->sftl_only;
	if (fmi->read_only && h2fmi_clean_by_status_package(&fmi->bus[0].geometry))
		fmi->clean_by_status = true;
	if (fmi->a6) {
		for (i = 0; i < H2FMI_BUSES; i++)
			h2fmi_seq_init(pdev, fmi, i);
		/* Disabled until a wait arms them. */
		h2fmi_request_irqs(pdev, fmi);
	}
	fmi->ndies = H2FMI_BUSES * fmi->bus[0].geometry.caus;
	fmi->mtd = devm_kcalloc(&pdev->dev, fmi->ndies, sizeof(*fmi->mtd), GFP_KERNEL);
	fmi->die = devm_kcalloc(&pdev->dev, fmi->ndies, sizeof(*fmi->die), GFP_KERNEL);
	if (!fmi->mtd || !fmi->die)
		return -ENOMEM;

	for (i = 0; i < fmi->ndies; i++) {
		ret = h2fmi_setup_mtd(fmi, i);
		if (ret) {
			while (--i >= 0)
				mtd_device_unregister(&fmi->mtd[i]);
			return ret;
		}
	}

	ret = h2fmi_debugfs_init(&pdev->dev);
	if (!ret)
		ret = h2fmi_register_sftl(fmi);
	if (ret) {
		for (i = 0; i < fmi->ndies; i++)
			mtd_device_unregister(&fmi->mtd[i]);
		return ret;
	}

	platform_set_drvdata(pdev, fmi);
	dev_info(&pdev->dev, "%u CAUs, %u blocks of %u KiB each%s\n",
		 fmi->ndies, fmi->bus[0].geometry.blocks,
		 fmi->mtd[0].erasesize / 1024,
		 fmi->read_only ? ", read-only" :
		 fmi->raw_read_only ? ", program and erase for the SFTL only" : "");
	return 0;
}

static void h2fmi_remove(struct platform_device *pdev)
{
	struct h2fmi *fmi = platform_get_drvdata(pdev);
	int i;

	if (fmi->sftl)
		platform_device_unregister(fmi->sftl);
	for (i = 0; i < fmi->ndies; i++)
		mtd_device_unregister(&fmi->mtd[i]);
}

static const struct of_device_id h2fmi_of_match[] = {
	{ .compatible = "apple,s5l8940x-fmi", .data = &h2fmi_s5l8940x },
	/* No fallback to s5l8940x-fmi in the DT: an older driver would bind it writable. */
	{ .compatible = "apple,s5l8950x-fmi", .data = &h2fmi_s5l8950x },
	{ }
};
MODULE_DEVICE_TABLE(of, h2fmi_of_match);

static struct platform_driver h2fmi_driver = {
	.probe = h2fmi_probe,
	.remove = h2fmi_remove,
	.driver = {
		.name = "apple-h2fmi",
		.of_match_table = h2fmi_of_match,
	},
};
module_platform_driver(h2fmi_driver);

MODULE_DESCRIPTION("Apple S5L H2FMI / Hynix PPN NAND");
MODULE_LICENSE("GPL");
