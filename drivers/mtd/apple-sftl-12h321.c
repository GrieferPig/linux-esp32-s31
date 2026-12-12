// SPDX-License-Identifier: GPL-2.0-only
/*
 * The checkpoint policy of SwissPPNFTL in iOS 8.4.1 (12H321), and of iOS
 * 9.3.5 (13G36), which keeps 12H321's format, save and boot. The core
 * writes and verifies the save; this completes its block table the way
 * 12H321's own save leaves it.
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
 * Before a save it reserves sites until the worst-case context fits, at
 * most 32: one on the iPhone 5, two on the 64 GB P105. Only the first is
 * written; once the save is out, the previous sites are erased and the
 * unused one is released without an erase (type 1, one more wear). The
 * table it saved lists both new sites as 7.
 * At boot only a clean entry matters: s_cxt_boot keeps a block clean, and
 * the allocator programs it without an erase, when its saved type is 1 and
 * its first page reads blank. Every other block is typed from its own first
 * and last pages (s_cxt_scan_diff, 0x80dd010c): a blank site the loaded
 * base names but whose pages hold no context comes out 9. s_cxt_load
 * (13G36 0x8108dca0) takes a base that names 1 to 31 sites, its base page
 * in the first. So a programmed block is never saved clean here.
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

/*
 * 12H321's statistics are a cache: s_stats_refresh_cached (0x80dd777c)
 * copies its live counters into stats 9-13, 37 and 38 after every host
 * write and trim, and its save serializes whatever the last refresh left.
 * Linux applies every write and trim to its map as it goes, so after its
 * last host write 12H321 would hold:
 *  - stat 9: the live valid total, which the core's build already wrote;
 *  - stats 10-13: its free (1, 2, 9), data (3-6), context (7) and reserved
 *    (8) block counts (s_sb_alloc, s_sb_subtract_valid_lbas 0x80dd670c,
 *    s_cxt_scan_diff 0x80dd010c keep them), sampled before s_cxt_alloc_sbs
 *    moved the new sites from free to context. Its save of 11-29 shows the
 *    same: one context block while two sites were 7.
 * Stats 37 and 38 come from outside the FTL's block state and stay as
 * loaded. 12H321's boot reads none of these (s_cxt_stats_deserialize
 * 0x80dd7728 only loads them), so counts that do not add up to the
 * superblocks are left as loaded rather than refusing the save.
 */
static int sftl_12h321_refresh_stats(struct apple_sftl_checkpoint *image,
				     const struct apple_sftl_layout *layout, u32 names)
{
	struct apple_sftl_runtime_stats runtime = {};
	u64 valid, stat37, stat38;
	u32 block;
	int ret;

	ret = apple_sftl_account_stat(image, 9, &valid);
	if (!ret)
		ret = apple_sftl_account_stat(image, 37, &stat37);
	if (!ret)
		ret = apple_sftl_account_stat(image, 38, &stat38);
	if (ret)
		return ret == -EOPNOTSUPP ? 0 : ret;
	if (valid > layout->logical_pages || stat37 > U32_MAX || stat38 > U32_MAX >> 6)
		return 0;
	for (block = 0; block < layout->subblocks; block++) {
		switch (sftl_entry(image, layout, block, layout->sb_start, SFTL_SB_ENTRY)[0]) {
		case SFTL_CLEAN:
		case SFTL_DIRTY:
		case SFTL_RETIRED:
			runtime.free++;
			break;
		case SFTL_CLOSED:
		case SFTL_OPEN:
		case SFTL_GC_VICTIM:
		case 6:
			runtime.data++;
			break;
		case SFTL_CONTEXT:
			runtime.context++;
			break;
		case 8:
			runtime.reserved++;
			break;
		}
	}
	if (runtime.context < names ||
	    runtime.free + runtime.data + runtime.context + runtime.reserved != layout->subblocks)
		return 0;
	/* The new sites still counted free when 12H321 last refreshed. */
	runtime.context -= names;
	runtime.free += names;
	runtime.valid = valid;
	runtime.stat37 = stat37;
	runtime.stat38_before_shift = stat38 << 6;
	return apple_sftl_account_refresh(image, &runtime);
}

/* A save's own site: blank, and saved 7 as cxtSave lists the sites it holds. */
static int sftl_save_site(const struct apple_sftl_save *save, u32 block, u8 *entry,
			  u8 *reads, u8 *user)
{
	const struct apple_sftl_save_block *b = &save->blocks[block];

	if (get_unaligned_le16(entry + 2) ||
	    (!b->erased && !b->blank_head && entry[0] != SFTL_CONTEXT))
		return sftl_refuse(save, block, entry[0]);
	entry[0] = SFTL_CONTEXT;
	entry[1] = 0;
	put_unaligned_le32(0, reads);
	memset(user, 0, sizeof(struct apple_sftl_user_seq));
	return 0;
}

static bool sftl_save_block_ok(const struct apple_sftl_save *save, u32 block, u32 subblocks)
{
	return block && block < subblocks && !save->blocks[block].fixed;
}

static int sftl_12h321_prepare_save(void *priv, struct apple_sftl_checkpoint *image,
				    const struct apple_sftl_save *save)
{
	struct apple_sftl_layout layout;
	u32 block, names;
	const u8 *base;
	int ret;

	if (!image || !save || !save->blocks ||
	    !apple_sftl_records_layout(image->records, image->count, &layout) ||
	    save->nr_blocks != layout.subblocks || image->count <= layout.opaque_records ||
	    !sftl_save_block_ok(save, save->site, layout.subblocks) || !save->old_site ||
	    save->old_site >= layout.subblocks || save->site == save->old_site ||
	    get_unaligned_le32(image->records[layout.lpp - 1].data + APPLE_SFTL_CHUNK - 4) !=
	    layout.subblocks)
		return -EOPNOTSUPP;
	/* The new base names the site, then the spare where there is one. */
	base = image->records[0].data;
	names = save->spare ? 2 : 1;
	if (get_unaligned_le32(base) != names || get_unaligned_le32(base + 4) != save->site ||
	    (save->spare && (!sftl_save_block_ok(save, save->spare, layout.subblocks) ||
			     save->spare == save->site || save->spare == save->old_site ||
			     get_unaligned_le32(base + 8) != save->spare)))
		return -EOPNOTSUPP;
	if (save->old_spare &&
	    (save->old_spare >= layout.subblocks || save->old_spare == save->site ||
	     save->old_spare == save->spare || save->old_spare == save->old_site))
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
		if (b->wear >= SFTL_WEAR_LIMIT &&
		    (b->erased || block == save->site || block == save->spare))
			return -EOVERFLOW;
		put_unaligned_le16(b->wear, entry + 6);
		/* An erase clears the read count (0x80dd650c). */
		if (b->erased)
			put_unaligned_le32(0, reads);
		if (block == save->site || block == save->spare) {
			ret = sftl_save_site(save, block, entry, reads, user);
			if (ret)
				return ret;
			continue;
		}
		/*
		 * The site the selected base named and its save left unused:
		 * still blank, s_cxt_scan_diff types it 9 at boot, and a save
		 * after that boot lists it so, with the wear it was loaded with.
		 */
		if (block == save->old_spare && !b->written && !b->erased && b->blank_head &&
		    !valid && entry[0] == SFTL_CONTEXT) {
			entry[0] = SFTL_RETIRED;
			entry[1] = 0;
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
	return sftl_12h321_refresh_stats(image, &layout, names);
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
