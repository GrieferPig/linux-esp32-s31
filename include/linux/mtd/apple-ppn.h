/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_MTD_APPLE_PPN_H
#define _LINUX_MTD_APPLE_PPN_H

#include <linux/types.h>

struct device;
struct page;
struct apple_ppn_access;
struct apple_sftl_checkpoint_ops;

#define APPLE_PPN_PAGE_SIZE 16384
#define APPLE_PPN_OOB_SIZE 64

/* The iPhone 5's FIL takes 128 records a bus, with commands on both buses. */
#define APPLE_PPN_READ_MAX_PER_BUS 128

/* One page of a read_pages call. status and ret are set by the provider. */
struct apple_ppn_read {
	unsigned int bus, cau, block, page;
	u8 *data, *oob;
	struct page *target[4]; /* optional direct 4 KiB destinations */
	u8 status;	/* raw PPN status, including refresh, retirement and clean */
	int ret;
};

/* All buffers have canonical data/OOB layout, including context reads. */
struct apple_ppn_ops {
	/* Success means the complete page and metadata passed exact readback. */
	int (*program_page)(void *priv, unsigned int bus, unsigned int cau,
			    unsigned int block, unsigned int page,
			    const u8 *data, const u8 *oob);
	int (*read_page)(void *priv, unsigned int bus, unsigned int cau,
			 unsigned int block, unsigned int page, bool context,
			 u8 *data, u8 *oob, u8 *status);
	/* Optional. Caller owns the complete physical erase extent in all views.
	 * Success means one normal-view CAU/block was erased and every byte
	 * of data and OOB read back blank. On failure the extent may have
	 * changed and must not be returned to the allocator.
	 */
	int (*erase_block)(void *priv, unsigned int bus, unsigned int cau,
			   unsigned int block);
	/* Optional. Normal-view reads of up to APPLE_PPN_READ_MAX_PER_BUS pages
	 * a bus, grouped by ascending bus; the buses run at once. Each data
	 * buffer is a separate DMA-mappable full page. A row read cleanly
	 * (status 40 or 42, or 49 with every byte FF) has ret 0. Any other row
	 * has a nonzero ret or another status; callers that need read_page's
	 * exact outcome read such a row again with read_page. A nonzero return
	 * means the command did not complete and no row is valid; -EOPNOTSUPP
	 * means nothing was sent.
	 */
	int (*read_pages)(void *priv, struct apple_ppn_read *pages, unsigned int n);
	/* Optional. erase_block of @block on each lane in @lanes (lane = cau *
	 * buses + bus), one bus after the other within a bus and both buses at
	 * once, with erase_block's meaning of success on every lane.
	 */
	int (*erase_lanes)(void *priv, unsigned int block, u16 lanes, unsigned long deadline);
};

struct apple_ppn {
	struct device *dev;
	const struct apple_ppn_ops *ops;
	void *priv;
	u16 buses;
	u16 caus;
	u16 blocks;
	u16 pages;
	/* Data and OOB bytes per page; 0 means 16384 and 64 (the P105 layouts). */
	u16 page_size;
	u16 oob_size;
	/*
	 * The provider reads a page the package reports clean (status 49) as
	 * erased whatever its data phase held. Such a page may not take a
	 * program as it is: the SFTL writer erases a block before its first
	 * program.
	 */
	bool clean_by_status;
	/* Shared by all raw writers on media also exposed through SFTL. */
	struct apple_ppn_access *access;
	/* Optional checkpoint policy for the bound disk. Callbacks use priv
	 * and must remain valid until the provider unregisters its child.
	 */
	const struct apple_sftl_checkpoint_ops *checkpoint_ops;
};

#endif
