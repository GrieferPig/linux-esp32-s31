// SPDX-License-Identifier: GPL-2.0-only
/*
 * The checkpoint policy of SwissPPNFTL in iOS 8.4.1 (12H321), for layouts
 * whose context names a single site. The core writes and verifies the save;
 * this completes its block table the way 12H321's own save leaves it.
 *
 * 12H321's cxtSave (s_cxt_save, 0x80dd10e0) writes the base, statistics,
 * block table, closed-block user sequences, read counts and map into the
 * sites it allocated, then erases the previous sites. Each 8-byte table
 * entry is its RAM superblock: type, summary flags, valid count, 0, wear.
 * The RAM types it saves are those of a running FTL:
 *  - a closed or open data block whose last valid page went is retired
 *    without an erase, to 9 when it has a summary (flags > 1), else to 2
 *    (0x80dd670c at runtime, s_sb_boot_retire_empty 0x80dd65e4 at boot);
 *  - an erased block is clean (1) with one more wear (0x80dd650c);
 *  - the new and the previous context sites are both 7 while it saves.
 * At boot only a clean entry matters: s_cxt_boot keeps a block clean, and
 * the allocator programs it without an erase, when its saved type is 1 and
 * its first page reads blank. Every other block is typed from its own first
 * and last pages (s_cxt_scan_diff, 0x80dd010c). So a programmed block is
 * never saved clean here.
 */
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/unaligned.h>

#include "apple-sftl.h"
#include "apple-sftl-account.h"

#define SFTL_SB_ENTRY		8U
#define SFTL_CLEAN		1U
#define SFTL_DIRTY		2U
#define SFTL_CLOSED		3U
#define SFTL_OPEN		4U
#define SFTL_GC_VICTIM		5U
#define SFTL_CONTEXT		7U
#define SFTL_RETIRED		9U
#define SFTL_WEAR_LIMIT		0xfffeU

static u8 *sftl_entry(struct apple_sftl_checkpoint *image,
		      const struct apple_sftl_layout *layout, u32 block, u32 start, u32 size)
{
	u32 per = APPLE_SFTL_CHUNK / size;

	return image->records[start + block / per].data + block % per * size;
}

/* Name the entry the save cannot hold, for the core's log line. */
static int sftl_refuse(const struct apple_sftl_save *save, u32 block, u8 type)
{
	if (save->refused_block)
		*save->refused_block = block;
	if (save->refused_type)
		*save->refused_type = type;
	return -EBADMSG;
}

/* A block that held data and holds no valid page now. */
static void sftl_retire(u8 *entry, u8 flags)
{
	entry[0] = flags > 1 ? SFTL_RETIRED : SFTL_DIRTY;
	entry[1] = flags;
}

static int sftl_12h321_prepare_save(void *priv, struct apple_sftl_checkpoint *image,
				    const struct apple_sftl_save *save)
{
	struct apple_sftl_layout layout;
	u32 block;

	if (!image || !save || !save->blocks ||
	    !apple_sftl_records_layout(image->records, image->count, &layout) ||
	    save->nr_blocks != layout.subblocks || image->count <= layout.opaque_records ||
	    !save->site || save->site >= layout.subblocks || !save->old_site ||
	    save->old_site >= layout.subblocks || save->site == save->old_site ||
	    save->blocks[save->site].fixed || get_unaligned_le32(image->records[0].data) != 1 ||
	    get_unaligned_le32(image->records[0].data + 4) != save->site ||
	    get_unaligned_le32(image->records[layout.lpp - 1].data + APPLE_SFTL_CHUNK - 4) !=
	    layout.subblocks)
		return -EOPNOTSUPP;
	for (block = 1; block < layout.subblocks; block++) {
		const struct apple_sftl_save_block *b = &save->blocks[block];
		u8 *entry = sftl_entry(image, &layout, block, layout.sb_start, SFTL_SB_ENTRY);
		u8 *reads = sftl_entry(image, &layout, block, layout.read_count_start, 4);
		u8 *user = sftl_entry(image, &layout, block, layout.user_seq_start,
				      sizeof(struct apple_sftl_user_seq));
		u16 valid = get_unaligned_le16(entry + 2);

		if (b->fixed || block == save->old_site)
			continue;
		if (b->wear >= SFTL_WEAR_LIMIT && (b->erased || block == save->site))
			return -EOVERFLOW;
		put_unaligned_le16(b->wear, entry + 6);
		/* An erase clears the read count (0x80dd650c). */
		if (b->erased)
			put_unaligned_le32(0, reads);
		if (block == save->site) {
			if (valid || (!b->erased && !b->blank_head && entry[0] != SFTL_CONTEXT))
				return sftl_refuse(save, block, entry[0]);
			entry[0] = SFTL_CONTEXT;
			entry[1] = 0;
			put_unaligned_le32(0, reads);
			memset(user, 0, sizeof(struct apple_sftl_user_seq));
			continue;
		}
		if (b->written) {
			/* Opened after the selected save: data or retired, never
			 * clean. Its summary sequences came from its close.
			 */
			if (valid) {
				entry[0] = SFTL_CLOSED;
				entry[1] = b->summary;
			} else {
				sftl_retire(entry, b->summary);
			}
			if (!b->closed)
				memset(user, 0, sizeof(struct apple_sftl_user_seq));
			continue;
		}
		if (b->erased) {
			/* Erased and verified blank in full, then left unused. */
			if (valid)
				return sftl_refuse(save, block, entry[0]);
			entry[0] = SFTL_CLEAN;
			entry[1] = 0;
			memset(user, 0, sizeof(struct apple_sftl_user_seq));
			continue;
		}
		switch (entry[0]) {
		case SFTL_CLEAN:
		case SFTL_DIRTY:
		case SFTL_RETIRED:
			/* Written by iOS after the selected save, or retired by it
			 * with the flags of the summary its scan found.
			 */
			if (valid) {
				entry[0] = SFTL_CLOSED;
				entry[1] = b->summary;
			} else if (b->summary || (entry[0] == SFTL_CLEAN && !b->blank_head)) {
				sftl_retire(entry, b->summary);
			}
			break;
		/* 12H321's GC holds a victim at 5 while it moves the victim's
		 * pages (s_gc_step 0x80dd2ed0); its boot types it from its pages.
		 */
		case SFTL_GC_VICTIM:
		case SFTL_CLOSED:
		case SFTL_OPEN:
		case 6:
			if (!valid)
				sftl_retire(entry, entry[0] == SFTL_CLOSED ? entry[1] : b->summary);
			else if (entry[0] == SFTL_OPEN && b->summary) {
				entry[0] = SFTL_CLOSED;
				entry[1] = b->summary;
			}
			break;
		case SFTL_CONTEXT:
			/* A former site iOS has refilled (stale_context_role). */
			if (valid) {
				entry[0] = SFTL_CLOSED;
				entry[1] = b->summary;
			}
			break;
		default:
			if (valid)
				return sftl_refuse(save, block, entry[0]);
			break;
		}
	}
	return 0;
}

/* Erasing a retired block adds one to its wear, which the next save keeps;
 * 12H321 accounts nothing else for it (0x80dd650c).
 */
static int sftl_12h321_account_retired(void *priv, u32 block, u16 old_wear, u16 new_wear,
				       enum apple_sftl_retired_phase phase)
{
	if (!block || new_wear != old_wear + 1 || new_wear >= SFTL_WEAR_LIMIT)
		return -EOPNOTSUPP;
	return 0;
}

const struct apple_sftl_checkpoint_ops apple_sftl_12h321_checkpoint_ops = {
	.account_retired = sftl_12h321_account_retired,
	.prepare_save = sftl_12h321_prepare_save,
};
EXPORT_SYMBOL_GPL(apple_sftl_12h321_checkpoint_ops);
