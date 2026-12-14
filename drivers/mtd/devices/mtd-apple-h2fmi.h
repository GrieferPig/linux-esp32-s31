/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MTD_APPLE_H2FMI_H
#define MTD_APPLE_H2FMI_H

#include <asm/byteorder.h>
#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/math.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#define H2FMI_PARAMS_SIZE	512
#define H2FMI_CHUNKS		4
#define H2FMI_J2A_CHUNKS	2
#define H2FMI_CHUNK_LO		1024
#define H2FMI_CHUNK_META		16
#define H2FMI_CHUNK_HI		3072
#define H2FMI_CHUNK_RAW		4112
#define H2FMI_PAGE_RAW		16448
#define H2FMI_PAGE_DATA		16384
#define H2FMI_PAGE_OOB		64
#define H2FMI_PAGE_SHIFT		14
#define H2FMI_J2A_PAGE_RAW	8224
#define H2FMI_J2A_PAGE_DATA	8192
#define H2FMI_J2A_PAGE_OOB	32
#define H2FMI_PPN13_ROW_BYTES	3
#define H2FMI_PPN13_FULL_BYTES	7

#define PPN_ST_GOOD		0x40
#define PPN_ST_REFRESH		0x42
#define PPN_ST_RETIRED		0x45
#define PPN_ST_ERASED		0x49

struct h2fmi_geometry {
	u32 caus;
	u32 blocks;
	u32 pages;
	u32 page_bits;
	u32 block_bits;
	u32 cau_bits;
	u32 slc_pages;
};

/* Restrict discovery to the two measured PPN 1.5 package profiles. The
 * parameter response does not identify a PPN protocol revision. The existing
 * platform compatible continues to select that protocol explicitly.
 */
static inline int h2fmi_parse_geometry(const u8 *params, size_t len,
				       struct h2fmi_geometry *geometry)
{
	struct h2fmi_geometry g;
	u32 cell_bits, cells, raw_bytes;

	if (len != H2FMI_PARAMS_SIZE ||
	    memcmp(params, "PPN Device Info", sizeof("PPN Device Info") - 1))
		return -EINVAL;

	g.caus = get_unaligned_le32(params + 0x10);
	g.cau_bits = get_unaligned_le32(params + 0x14);
	g.blocks = get_unaligned_le32(params + 0x18);
	g.block_bits = get_unaligned_le32(params + 0x1c);
	g.pages = get_unaligned_le32(params + 0x20);
	g.slc_pages = get_unaligned_le32(params + 0x24);
	g.page_bits = get_unaligned_le32(params + 0x28);
	cell_bits = get_unaligned_le32(params + 0x2c);
	cells = get_unaligned_le32(params + 0x30);
	raw_bytes = get_unaligned_le32(params + 0x34);
	if (raw_bytes != H2FMI_PAGE_RAW || cell_bits != 1 || cells != 2)
		return -EOPNOTSUPP;
	if (g.caus == 2 && g.cau_bits == 4 && g.blocks == 1064 &&
	    g.block_bits == 11 && g.pages == 256 && g.slc_pages == 128 &&
	    g.page_bits == 8) {
		*geometry = g;
		return 0;
	}
	if (g.caus == 8 && g.cau_bits == 3 && g.blocks == 2088 &&
	    g.block_bits == 12 && g.pages == 128 && g.slc_pages == 64 &&
	    g.page_bits == 7) {
		*geometry = g;
		return 0;
	}
	/*
	 * iPhone 5 (N42) SanDisk 1Xnm64GeX2, PPN 1.5.5: the P105 16 GB
	 * address layout with 1056 instead of 1064 blocks per CAU (live
	 * 12H321 ADT flash-controller0/disk: caus 2, cau-bits 4,
	 * blocks-per-cau 1056, block-bits 11, page-address-bits 8, 256 MLC
	 * and 128 SLC pages, page-size 16448).
	 */
	if (g.caus == 2 && g.cau_bits == 4 && g.blocks == 1056 &&
	    g.block_bits == 11 && g.pages == 256 && g.slc_pages == 128 &&
	    g.page_bits == 8) {
		*geometry = g;
		return 0;
	}
	return -EOPNOTSUPP;
}

/*
 * The SanDisk package (1056 blocks a CAU) answers 49, clean, for pages
 * whose data phase is not all FF: on the iPhone 5 and, with the same
 * package, on an iPad mini 1 (linux#333, two blocks of one unit). iBEC
 * never looks at the data of a 49 page. It is the package that does this,
 * so a read-only driver takes 49 alone as erased wherever it is fitted.
 */
static inline bool h2fmi_clean_by_status_package(const struct h2fmi_geometry *g)
{
	return g->caus == 2 && g->blocks == 1056;
}

/*
 * Program and erase are offered only on the profiles they were measured on:
 * the two P105 packages and the iPhone 5's SanDisk package (1056 blocks),
 * whose single-page program and single-row erase were run with read-back
 * through several Linux installs and iOS 8.4.1 round trips. Any other
 * accepted profile is read-only whatever the platform compatible says.
 * The SanDisk package was measured on the S5L8950X only: on any other SoC
 * (an iPad mini 1 fitted with it, linux#333) it stays read-only
 * (h2fmi_instance_writable()).
 */
static inline bool h2fmi_geometry_writable(const struct h2fmi_geometry *g)
{
	return (g->caus == 2 && g->blocks == 1064) ||
	       (g->caus == 8 && g->blocks == 2088) ||
	       (g->caus == 2 && g->blocks == 1056);
}

static inline bool h2fmi_instance_writable(const struct h2fmi_geometry *g, bool s5l8950x)
{
	return h2fmi_geometry_writable(g) &&
	       (s5l8950x || !h2fmi_clean_by_status_package(g));
}

static inline int h2fmi_page_row(const struct h2fmi_geometry *g,
				 unsigned int cau, unsigned int block,
				 unsigned int page, u32 *row)
{
	if (cau >= g->caus || block >= g->blocks || page >= g->pages)
		return -EINVAL;
	*row = page | block << g->page_bits |
	       cau << (g->page_bits + g->block_bits);
	return 0;
}

/* SLC-view bootstrap members may occupy any of the last 32 blocks. */
#define H2FMI_BOOTSTRAP_BLOCKS	32

/*
 * The iPhone 5's SanDisk package (1056 blocks a CAU) keeps a different
 * tail: blocks 1046..1053 are the 8-block BFN area (effaceable storage,
 * NVRAM, syscfg and firmware) and 1054..1055 hold the VFL, as the 12H321
 * FTL's 1046 superblocks and the VFL member list on the medium say.
 * Everything below 1046 may be a superblock, so the P105's 32-block
 * bootstrap window would refuse erases the FTL needs.
 */
#define H2FMI_SANDISK_BLOCKS	1056U
#define H2FMI_SANDISK_TAIL	10U

/* Exclusive upper bound on the blocks a page program may address. */
static inline u32 h2fmi_program_block_limit(const struct h2fmi_geometry *g)
{
	if (g->caus == 2 && g->blocks == H2FMI_SANDISK_BLOCKS)
		return g->blocks - H2FMI_SANDISK_TAIL;
	/* The boot block and both package-reserved tail blocks stay. */
	return g->blocks > 2 ? g->blocks - 2 : 0;
}

/* Exclusive upper bound on the blocks a single-row erase may address. */
static inline u32 h2fmi_erase_block_limit(const struct h2fmi_geometry *g)
{
	if (g->caus == 2 && g->blocks == H2FMI_SANDISK_BLOCKS)
		return g->blocks - H2FMI_SANDISK_TAIL;
	return g->blocks > H2FMI_BOOTSTRAP_BLOCKS ?
	       g->blocks - H2FMI_BOOTSTRAP_BLOCKS : 0;
}

static inline int h2fmi_program_row(const struct h2fmi_geometry *g,
				    unsigned int cau, unsigned int block,
				    unsigned int page, u32 *row)
{
	if (cau >= g->caus || block >= g->blocks || page >= g->pages)
		return -EINVAL;
	if (!block || block >= h2fmi_program_block_limit(g))
		return -EPERM;
	return h2fmi_page_row(g, cau, block, page, row);
}

/*
 * A single-row erase clears one block of one CAU: the row of its first
 * normal-view page, and the pages behind it. Both follow from the geometry
 * the package reports, so erase is offered only when that geometry is
 * self-consistent: the page, block and CAU fields fit their address bits,
 * the SLC view aliases half of the normal pages, and there are blocks below
 * the bootstrap window.
 */
static inline bool h2fmi_erase_geometry_valid(const struct h2fmi_geometry *g)
{
	return g->page_bits < 32 && g->block_bits < 32 && g->cau_bits < 32 &&
	       g->page_bits + g->block_bits + g->cau_bits < 32 &&
	       g->pages && g->pages == BIT(g->page_bits) &&
	       g->slc_pages * 2 == g->pages &&
	       g->blocks > H2FMI_BOOTSTRAP_BLOCKS + 1 &&
	       g->blocks <= BIT(g->block_bits) &&
	       g->caus && g->caus <= BIT(g->cau_bits);
}

static inline int h2fmi_erase_row(const struct h2fmi_geometry *g,
				 unsigned int cau, unsigned int block, u32 *row)
{
	if (!h2fmi_erase_geometry_valid(g))
		return -EOPNOTSUPP;
	if (cau >= g->caus || block >= g->blocks)
		return -EINVAL;
	if (!block || block >= h2fmi_erase_block_limit(g))
		return -EPERM;
	return h2fmi_page_row(g, cau, block, 0, row);
}

/* The VFL bootstrap's packed requests set the bit above the CAU field.
 * Keep this view separate from normal MTD offsets. Its address encoding
 * follows the saved firmware; live context selection is a separate step.
 */
static inline int h2fmi_slc_row(const struct h2fmi_geometry *g,
				unsigned int cau, unsigned int block,
				unsigned int page, u32 *row)
{
	u32 value;
	int ret;

	if (page >= g->slc_pages)
		return -EINVAL;
	ret = h2fmi_page_row(g, cau, block, page, &value);
	if (ret)
		return ret;
	*row = value | 1u << (g->page_bits + g->block_bits + g->cau_bits);
	return 0;
}

/* Unknown statuses must never lead to a data-out command or a good block. */
static inline int h2fmi_page_status(u8 status)
{
	switch (status) {
	case PPN_ST_GOOD:
	case PPN_ST_ERASED:
		return 0;
	case PPN_ST_REFRESH:
		return 1;
	default:
		return -EBADMSG;
	}
}

static inline bool h2fmi_raw_page_erased(u8 status, const u8 *raw)
{
	return status == PPN_ST_ERASED && !memchr_inv(raw, 0xff, H2FMI_PAGE_RAW);
}

/*
 * The iPhone 5's SanDisk package (PPN 1.5.5) reports an erased page by
 * status 49, and iBEC 12H321 (0xbff09908) and AppleSwissPPNFTL (s_read.c,
 * 0x80dd52ba) take the status without scanning the data. Its erased pages
 * can show read disturb: once in more than 2,500 status-49 reads, 16,447
 * of 16,448 bytes were FF. Where a controller takes status 49 as erased,
 * allow that much disturb and no more, so that a programmed or torn page
 * that reports 49 is still refused.
 */
#define H2FMI_CLEAN_MAX_NON_FF_BYTES	8U
#define H2FMI_CLEAN_MAX_ZERO_BITS	16U

static inline bool h2fmi_raw_page_erased_bounded(u8 status, const u8 *raw,
						 unsigned int max_non_ff,
						 unsigned int max_zero_bits)
{
	unsigned int i, non_ff = 0, zero_bits = 0;

	if (status != PPN_ST_ERASED)
		return false;
	if (!max_non_ff)
		return !memchr_inv(raw, 0xff, H2FMI_PAGE_RAW);
	for (i = 0; i < H2FMI_PAGE_RAW; i++) {
		if (raw[i] == 0xff)
			continue;
		if (++non_ff > max_non_ff)
			return false;
		zero_bits += hweight8((u8)~raw[i]);
		if (zero_bits > max_zero_bits)
			return false;
	}
	return true;
}

/*
 * SDR operation, as Cascadia's PIO driver runs the A5 controller after its own
 * NAND reset: the package is held at the low-power interface timing until
 * feature 0x180 selects the asynchronous interface, then runs at the working
 * timing measured on the P105 (dc 2, rs 3, rh 2, ws 1, wh 0).
 */
#define H2FMI_IF_CTRL_LOW_POWER	0xffff
#define H2FMI_IF_CTRL_SDR	0x23210
#define H2FMI_FEATURE_POWER	0x0180
#define H2FMI_POWER_ASYNC	2
#define H2FMI_FEATURE_FIRMWARE	0x9080
#define H2FMI_FIRMWARE_SIZE	16
#define H2FMI_FEATURE_BAD_BLOCKS	0x84
#define H2FMI_ID_SIZE		8
#define H2FMI_SDR_SECTOR	1028	/* a page unit moves as four sectors */

/* Read ID answers "PPN" and the protocol version; both packages are PPN 1.5. */
static inline bool h2fmi_ppn_id(const u8 *id)
{
	return !memcmp(id, "PPN", 3) && id[3] == 1 && id[4] == 5;
}

/* iPad 3 (j2a) 64 GB packages report PPN 1.3 (3-byte row, 7-byte full addr). */
static inline bool h2fmi_ppn13_id(const u8 *id)
{
	return !memcmp(id, "PPN", 3) && id[3] == 1 && id[4] == 3;
}

/* Measured 64 GB PPN 1.3 package on iPad3,3 (j2a): 4 CAUs x 2064 blocks x
 * 256 MLC / 128 SLC pages of 8224 raw bytes (2 x 4112 B chunks).
 */
static inline int h2fmi_parse_ppn13_64gb_geometry(const u8 *params, size_t len,
						  struct h2fmi_geometry *geometry)
{
	struct h2fmi_geometry g;
	u32 cell_bits, cells, raw_bytes;

	if (len != H2FMI_PARAMS_SIZE ||
	    memcmp(params, "PPN Device Info", sizeof("PPN Device Info") - 1))
		return -EINVAL;
	g.caus = get_unaligned_le32(params + 0x10);
	g.cau_bits = get_unaligned_le32(params + 0x14);
	g.blocks = get_unaligned_le32(params + 0x18);
	g.block_bits = get_unaligned_le32(params + 0x1c);
	g.pages = get_unaligned_le32(params + 0x20);
	g.slc_pages = get_unaligned_le32(params + 0x24);
	g.page_bits = get_unaligned_le32(params + 0x28);
	cell_bits = get_unaligned_le32(params + 0x2c);
	cells = get_unaligned_le32(params + 0x30);
	raw_bytes = get_unaligned_le32(params + 0x34);
	if (raw_bytes != H2FMI_J2A_PAGE_RAW || cell_bits != 1 || cells != 2)
		return -EOPNOTSUPP;
	if (g.caus == 4 && g.cau_bits == 2 && g.blocks == 2064 &&
	    g.block_bits == 12 && g.pages == 256 && g.slc_pages == 128 &&
	    g.page_bits == 8) {
		*geometry = g;
		return 0;
	}
	return -EOPNOTSUPP;
}

static inline void h2fmi_full_address_raw(u32 raw_bytes, u32 row,
					  u32 *addr0, u32 *addr1)
{
	*addr0 = raw_bytes & 0xffff;
	*addr1 = row;
}

static inline void h2fmi_split_chunks(const u8 *raw, u8 *data, u8 *oob,
				      unsigned int chunks)
{
	unsigned int c;

	for (c = 0; c < chunks; c++) {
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

static inline void h2fmi_join_chunks(u8 *raw, const u8 *data, const u8 *oob,
				     unsigned int chunks)
{
	unsigned int c;

	for (c = 0; c < chunks; c++) {
		u8 *dst = raw + c * H2FMI_CHUNK_RAW;
		const u8 *src = data + c * (H2FMI_CHUNK_LO + H2FMI_CHUNK_HI);

		memcpy(dst, src, H2FMI_CHUNK_LO);
		memcpy(dst + H2FMI_CHUNK_LO, oob + c * H2FMI_CHUNK_META,
		       H2FMI_CHUNK_META);
		memcpy(dst + H2FMI_CHUNK_LO + H2FMI_CHUNK_META,
		       src + H2FMI_CHUNK_LO, H2FMI_CHUNK_HI);
	}
}

/* Feature 0x84 | cau << 8 returns one bit per block of that CAU. */
static inline u32 h2fmi_bad_block_bytes(const struct h2fmi_geometry *g)
{
	return DIV_ROUND_UP(g->blocks, 8);
}

static inline u16 h2fmi_bad_block_feature(unsigned int cau)
{
	return H2FMI_FEATURE_BAD_BLOCKS | cau << 8;
}

/* An SDR page read sends the full address: u16 byte count, u16 column, row. */
static inline void h2fmi_full_address(u32 row, u32 *addr0, u32 *addr1)
{
	*addr0 = H2FMI_PAGE_RAW;
	*addr1 = row;
}

/*
 * An erase's queue (79) and completion (77/7D) statuses, as the 12H321 iBEC's
 * erase queue judges them (0xbff08204, 0xbff079a4): each counts once ready
 * (bit 6) is set, and the erase failed only if bit 4 is set in either. The
 * other bits are the package's own: the iPhone 5's SanDisk package answers
 * the queue with 44, the iPad mini 1's 64 GB Hynix package with 64
 * (linux#333), both passes, and Project Cascadia's reader takes the 64 GB
 * package's erases by the completion status alone. Every erased page is
 * read back afterwards whatever the statuses said.
 */
static inline int h2fmi_erase_status(u8 queued, u8 completed)
{
	return (queued & BIT(6)) && !(queued & BIT(4)) &&
	       (completed & BIT(6)) && !(completed & BIT(4)) ? 0 : -EIO;
}

/* CMD 79 reports ready at bit 6 and program failure at bits 0 and 4. */
static inline int h2fmi_program_status(u8 status)
{
	return (status & BIT(6)) && !(status & (BIT(0) | BIT(4))) ? 0 : -EIO;
}

/*
 * CDMA, the SoC's DMA engine, as iBEC's h2fmi drives it for page data
 * (N42 iBEC 12H321: drivers/apple/cdma/cdma.c dma_execute_cmd 0xbff01c60,
 * dma_continue_async 0xbff01f8c, dma_int_handler 0xbff022dc, dma_cancel
 * 0xbff02458; H2fmi_dma_iboot.c h2fmi_dma_execute_async 0xbff06c44),
 * and the same encoding in the IOP firmware the iPad 4's iOS 10.2.1
 * carries (EmbeddedIOP for s5l8950xiop: dma_execute_cmd at 0xcde0).
 * A channel is a 0x1000 window at channel * 0x1000; window 0 holds the
 * channel clock words.
 */
#define CDMA_CLK_ON		0x00	/* write a channel's bit: clock on */
#define CDMA_CLK_OFF		0x08	/* write a channel's bit: clock off */
#define CDMA_CLK_STATUS		0x10
#define CDMA_CH(ch)		(0x1000 * (ch))
#define CDMA_CSR		0x00
#define CDMA_DCR		0x04
#define CDMA_DAR		0x08	/* the device FIFO, full bus address */
#define CDMA_DBR		0x0c	/* bytes left */
#define CDMA_MAR		0x10
#define CDMA_CAR		0x14	/* bus address of the first command */
#define CDMA_ERR		0x18
#define CDMA_CSR_RUN		BIT(0)
#define CDMA_CSR_ABORT		BIT(1)
#define CDMA_CSR_HALT_IE	BIT(3)
#define CDMA_CSR_STATE		(BIT(16) | BIT(17))
#define CDMA_CSR_RUNNING	BIT(16)
#define CDMA_CSR_ERROR		BIT(18)
#define CDMA_CSR_HALTED		BIT(19)	/* the command list ran to its end */
#define CDMA_CSR_CMD_IRQ	BIT(20)
#define CDMA_CSR_CLEAR		(BIT(18) | BIT(19) | BIT(20))
/* cdma-version 5: attribute 0xb in the CSR and in memory-to-device commands,
 * 6 in device-to-memory commands (iBEC's per-channel defaults). */
#define CDMA_ATTR_CSR		0xb
#define CDMA_ATTR_TX		0xb
#define CDMA_ATTR_RX		0x6
#define CDMA_CSR_START		(CDMA_ATTR_CSR << 24 | CDMA_CSR_CLEAR | \
				 CDMA_CSR_HALT_IE | CDMA_CSR_RUN)
#define CDMA_DCR_TX		BIT(1)	/* memory to device */
#define CDMA_CMD_MEM		0x3	/* a memory segment */
#define CDMA_CMD_LAST		BIT(8)	/* halt after this segment */
#define CDMA_CMD_SIZE		32
#define CDMA_CMD_BYTES		(4 * CDMA_CMD_SIZE)	/* a command list */
#define CDMA_SEGMENT_MAX	0x1000000

/* FMI data FIFO channels and request lines out of iBEC's table at
 * 0xbff42c3c: FMI0 data 5/0 (meta 6/1), FMI1 data 7/2 (meta 8/3). */
#define H2FMI_DMA_SECTOR	1024
#define H2FMI_DMA_BODY		16384	/* sixteen sectors, burst 32 */
/* h2fmi_wait_done (0xbff052d4) is (register, mask, value) and writes the
 * value back; h2fmi_read_raw_page waits FMI +0xc for 2/2, then the channel. */
#define H2FMI_DMA_TAIL		(H2FMI_PAGE_RAW - H2FMI_DMA_BODY)

/* DCR: request line, word size and burst as dma_execute_cmd encodes them. */
static inline int h2fmi_cdma_dcr(u32 req, u32 word, u32 burst, bool tx, u32 *dcr)
{
	u32 v;

	if (req > 0x3f)
		return -EINVAL;
	switch (word) {
	case 1:
		v = 0x0;
		break;
	case 2:
		v = 0x4;
		break;
	case 4:
		v = 0x8;
		break;
	default:
		return -EINVAL;
	}
	switch (burst) {
	case 1:
		break;
	case 2:
		v |= 0x10;
		break;
	case 4:
		v |= 0x20;
		break;
	case 8:
		v |= 0x30;
		break;
	case 16:
		v |= 0x40;
		break;
	case 32:
		v |= 0x50;
		break;
	default:
		return -EINVAL;
	}
	*dcr = req << 16 | v | (tx ? CDMA_DCR_TX : 0);
	return 0;
}

/*
 * One memory segment and the halt command behind it, as dma_continue_async
 * lays them out: next command, control, bus address, length.  cmds_bus is
 * where the list itself sits; the list is CDMA_CMD_BYTES of zeroed
 * coherent memory.
 */
static inline int h2fmi_cdma_commands(__le32 *cmds, u32 cmds_bus, u32 addr,
				      u32 len, bool tx)
{
	if (!len || len > CDMA_SEGMENT_MAX)
		return -EINVAL;
	cmds[0] = cpu_to_le32(cmds_bus + CDMA_CMD_SIZE);
	cmds[1] = cpu_to_le32((tx ? CDMA_ATTR_TX : CDMA_ATTR_RX) << 24 |
			      CDMA_CMD_LAST | CDMA_CMD_MEM);
	cmds[2] = cpu_to_le32(addr);
	cmds[3] = cpu_to_le32(len);
	cmds[8] = cpu_to_le32(cmds_bus + 2 * CDMA_CMD_SIZE);
	cmds[9] = 0;
	return 0;
}

/* FMI +0x34: whole 1024-byte sectors, or one short sector of whole words. */
static inline int h2fmi_data_size(u32 bytes, u32 *reg)
{
	if (!bytes || bytes & 3)
		return -EINVAL;
	if (bytes < H2FMI_DMA_SECTOR) {
		*reg = bytes << 8 | 1;
		return 0;
	}
	if (bytes % H2FMI_DMA_SECTOR || bytes / H2FMI_DMA_SECTOR > 0xff)
		return -EINVAL;
	*reg = H2FMI_DMA_SECTOR << 8 | bytes / H2FMI_DMA_SECTOR;
	return 0;
}

#endif
