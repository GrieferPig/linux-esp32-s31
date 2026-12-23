// SPDX-License-Identifier: GPL-2.0-only
/*
 * SwissPPNFTL accounting on 13G36 64 GB media. cxtSaveSB at 0x8108e7e4
 * serializes the resident valid-LBA count into bytes 2..3 of each entry.
 * Stat 9 counts all valid LBAs, including internal keys past the disk end.
 */
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include "apple-sftl-account.h"
#include "apple-sftl-reclaim.h"

#define SFTL_SB_ENTRY_BYTES	8
#define SFTL_SB_PER_RECORD	(APPLE_SFTL_CHUNK / SFTL_SB_ENTRY_BYTES)
#define SFTL_MAX_WEAR		0xffff

/* Records per native section: every section fills whole pages of lpp records. */
static u32 sftl_section_records(u32 subblocks, u32 per_record, u32 lpp)
{
	return round_up(DIV_ROUND_UP(subblocks, per_record), lpp);
}

bool apple_sftl_layout_for(u32 subblocks, u8 lpp, struct apple_sftl_layout *out)
{
	struct apple_sftl_layout layout = {};
	u32 sb_records, user_records, read_records;

	if (!out)
		return false;
	if (subblocks == APPLE_SFTL_SUBBLOCKS && (!lpp || lpp == 4)) {
		layout.subblocks = subblocks;
		layout.lpp = 4;
		layout.stride = APPLE_SFTL_STRIDE;
		layout.lane_slots = 512;
		layout.logical_pages = APPLE_SFTL_LOGICAL_PAGES;
		layout.unmapped_sentinel = 0x1ffffffU;
		layout.map_batch = APPLE_SFTL_NATIVE_MAP_BATCH;
		layout.map_min = APPLE_SFTL_NATIVE_MAP_BATCH;
		layout.footer_max = 32;
		/* 13G36 keeps 12H321's statistics cache (see the iPhone 5 below). */
		layout.cached_stats = true;
	} else if (subblocks == APPLE_SFTL_64GB_8K_SUBBLOCKS && (!lpp || lpp == 2)) {
		layout.subblocks = subblocks;
		layout.lpp = 2;
		layout.stride = APPLE_SFTL_STRIDE;
		layout.lane_slots = 512;
		layout.logical_pages = APPLE_SFTL_LOGICAL_PAGES;
		layout.unmapped_sentinel = 0x1ffffffU;
		layout.map_batch = APPLE_SFTL_64GB_8K_MAP_BATCH;
		layout.map_min = APPLE_SFTL_64GB_8K_MAP_MIN;
		layout.footer_max = 32;
	} else if (subblocks + 16 >= APPLE_SFTL_N42_SUBBLOCKS &&
		   subblocks < APPLE_SFTL_N42_VFL_FIRST && (!lpp || lpp == 4)) {
		/* The superblock count is the VFL header's, as the loader takes
		 * it (sftl_vfl_load_refs()): within 16 of the profile's and below
		 * the first VFL block. An iPad mini 1 Global's header says 1047.
		 * The sections below are sized from it.
		 */
		/* 12H321 on the iPhone 5: 4096 slots a superblock, unmapped
		 * runs at 0x7fffff, 32 or more range records in batches of 16,
		 * summaries of 4 to 16 chunks (linux#69's measurements).
		 */
		layout.subblocks = subblocks;
		layout.lpp = 4;
		layout.stride = APPLE_SFTL_16GB_STRIDE;
		layout.lane_slots = 1024;
		layout.logical_pages = APPLE_SFTL_16GB_LOGICAL_PAGES;
		layout.unmapped_sentinel = 0x7fffffU;
		layout.map_batch = APPLE_SFTL_16GB_MAP_BATCH;
		layout.map_min = APPLE_SFTL_16GB_MAP_MIN;
		layout.footer_max = 16;
		/* 12H321 copies its live valid total into stat 9 only after a
		 * host write or trim (s_stats_refresh_cached, 0x80dd777c). Its
		 * save (s_cxt_save, 0x80dd10e0) first flushes queued trims and
		 * its callers drain the streams, so the saved stat 9 can lie on
		 * either side of the table's sum. Its boot reads neither.
		 */
		layout.cached_stats = true;
	} else {
		return false;
	}
	sb_records = sftl_section_records(subblocks, SFTL_SB_PER_RECORD, layout.lpp);
	user_records = sftl_section_records(subblocks, APPLE_SFTL_CHUNK / 16, layout.lpp);
	read_records = sftl_section_records(subblocks, APPLE_SFTL_CHUNK / 4, layout.lpp);
	layout.provider_limit = layout.subblocks * layout.stride;
	layout.stats_start = layout.lpp;
	layout.sb_start = 2U * layout.lpp;
	layout.user_seq_start = layout.sb_start + sb_records;
	layout.read_count_start = layout.user_seq_start + user_records;
	layout.opaque_records = layout.read_count_start + read_records;
	*out = layout;
	return true;
}
EXPORT_SYMBOL_GPL(apple_sftl_layout_for);

bool apple_sftl_records_layout(const struct apple_sftl_context_record *records,
			       u32 count, struct apple_sftl_layout *out)
{
	struct apple_sftl_layout layout;
	u32 tail;

	if (!records || !out)
		return false;
	if (count >= 4 && records[3].meta[1] == 1) {
		tail = get_unaligned_le32(records[3].data + APPLE_SFTL_CHUNK - 4);
		if (apple_sftl_layout_for(tail, 4, &layout)) {
			*out = layout;
			return true;
		}
	}
	if (count >= 2 && records[1].meta[1] == 1 && (count < 3 || records[2].meta[1] != 1)) {
		tail = get_unaligned_le32(records[1].data + APPLE_SFTL_CHUNK - 4);
		if (apple_sftl_layout_for(tail, 2, &layout)) {
			*out = layout;
			return true;
		}
	}
	return false;
}
EXPORT_SYMBOL_GPL(apple_sftl_records_layout);

bool apple_sftl_snapshot_layout(const struct apple_sftl_snapshot *snapshot,
				struct apple_sftl_layout *out)
{
	if (!snapshot || !out)
		return false;
	if (snapshot->subblocks || snapshot->lpp) {
		u32 subblocks = snapshot->subblocks ? snapshot->subblocks : APPLE_SFTL_SUBBLOCKS;

		return apple_sftl_layout_for(subblocks, snapshot->lpp, out);
	}
	if (snapshot->opaque && apple_sftl_records_layout(snapshot->opaque,
							  snapshot->nr_opaque, out))
		return true;
	return apple_sftl_layout_for(APPLE_SFTL_SUBBLOCKS, 4, out);
}
EXPORT_SYMBOL_GPL(apple_sftl_snapshot_layout);

/*
 * The fixed native records are, in order: base (one page), statistics (one
 * page), block table, closed-block user sequences and read counts, each sized
 * from the superblock count and rounded to whole pages. Range records follow
 * them. A 16 KiB page holds four records, an 8 KiB page (iPad3,3) two.
 */
bool apple_sftl_native_context_tag_lpp(u32 subblocks, u32 lpp, u32 index, const u8 *meta)
{
	u32 sb_start = 2 * lpp;
	u32 user_start = sb_start + sftl_section_records(subblocks, SFTL_SB_PER_RECORD, lpp);
	u32 read_start = user_start + sftl_section_records(subblocks, APPLE_SFTL_CHUNK / 16, lpp);
	u32 end = read_start + sftl_section_records(subblocks, APPLE_SFTL_CHUNK / 4, lpp);
	u32 start = 0, entries = 0, stride = 0;
	u8 subtype;

	if (index < lpp)
		subtype = 1;
	else if (index < sb_start)
		subtype = 2;
	else if (index < user_start) {
		subtype = 3;
		stride = SFTL_SB_PER_RECORD;
		start = (index - sb_start) * stride;
	} else if (index < read_start) {
		subtype = 5;
		stride = APPLE_SFTL_CHUNK / 16;
		start = (index - user_start) * stride;
	} else if (index < end) {
		subtype = 6;
		stride = APPLE_SFTL_CHUNK / 4;
		start = (index - read_start) * stride;
	} else {
		subtype = 4;
	}
	if (start < subblocks)
		entries = min(stride, subblocks - start);
	return meta && meta[0] == 0x1f && meta[1] == subtype &&
		get_unaligned_le16(meta + 8) == start &&
		get_unaligned_le16(meta + 10) == entries &&
		get_unaligned_le32(meta + 12) == U32_MAX;
}
EXPORT_SYMBOL_GPL(apple_sftl_native_context_tag_lpp);

bool apple_sftl_native_context_tag_for(u32 subblocks, u32 index, const u8 *meta)
{
	return apple_sftl_native_context_tag_lpp(subblocks, 4, index, meta);
}

bool apple_sftl_native_context_tag(u32 index, const u8 *meta)
{
	return apple_sftl_native_context_tag_for(APPLE_SFTL_SUBBLOCKS, index, meta);
}

/* Native close (0x8108bd60) samples the user sequence high word once per
 * footer run. Lengths and skipped U32_MAX values do not enter the mean.
 */
void apple_sftl_summarize_user_seq(struct apple_sftl_user_seq *out, const u8 *runs, u32 count)
{
	u32 i, low = U32_MAX, high = 0, samples = 0;
	u64 sum = 0;

	for (i = 0; i < count; i++, runs += APPLE_SFTL_META) {
		u32 seq = get_unaligned_le32(runs + 4);

		if (seq == U32_MAX)
			continue;
		low = min(low, seq);
		high = max(high, seq);
		sum += seq;
		samples++;
	}
	if (!samples) {
		low = 0;
		samples = 1;
	}
	put_unaligned_le32(low, out->data);
	put_unaligned_le32(high, out->data + 4);
	put_unaligned_le32(div_u64(sum, samples), out->data + 8);
	put_unaligned_le32(samples, out->data + 12);
}
EXPORT_SYMBOL_GPL(apple_sftl_summarize_user_seq);

static bool sftl_native_prefix_layout(const struct apple_sftl_context_record *records,
				      u32 count, struct apple_sftl_layout *out)
{
	struct apple_sftl_layout layout;
	u32 i;

	if (!apple_sftl_records_layout(records, count, &layout) ||
	    count < layout.opaque_records)
		return false;
	for (i = 0; i < layout.opaque_records; i++)
		if (!apple_sftl_native_context_tag_lpp(layout.subblocks, layout.lpp,
						       i, records[i].meta))
			return false;
	*out = layout;
	return true;
}

static u8 *sftl_sb_entry(struct apple_sftl_context_record *records,
			 const struct apple_sftl_layout *layout, u32 block)
{
	u32 record = layout->sb_start + block / SFTL_SB_PER_RECORD;
	u32 offset = block % SFTL_SB_PER_RECORD * SFTL_SB_ENTRY_BYTES;

	return records[record].data + offset;
}

struct sftl_free_block {
	u32 block;
	u32 wear;
};

/* The refill list has six fixed slots, not a sorted wear queue. On equal
 * wear the native scan keeps the first occurrence; refill uses slot order.
 */
static void sftl_add_dirty(struct sftl_free_block pool[], u32 block, u16 wear)
{
	u32 i, replace = 0;

	for (i = 0; i < APPLE_SFTL_CLEAN_POOL; i++) {
		if (pool[i].block == U32_MAX) {
			replace = i;
			break;
		}
		if (pool[i].wear > pool[replace].wear)
			replace = i;
	}
	if (wear < pool[replace].wear)
		pool[replace] = (struct sftl_free_block) { block, wear };
}

/* Healthy 13G36 free-block allocation at 0x810932f8. Firmware first
 * replenishes the clean pool. It prefers a clean block within one wear
 * count of the least worn free block, using the candidates from the scan
 * before replenishment. A selected dirty block may already be in the pool.
 */
int apple_sftl_account_plan_allocation(const struct apple_sftl_snapshot *runtime,
				       struct apple_sftl_allocation *plan)
{
	struct sftl_free_block pool[APPLE_SFTL_CLEAN_POOL];
	struct sftl_free_block clean = { U32_MAX, U32_MAX }, least = clean;
	struct apple_sftl_allocation result = {};
	struct apple_sftl_layout layout;
	u32 i, nr_clean = 0;
	bool erased = false;

	if (!plan || !runtime ||
	    !sftl_native_prefix_layout(runtime->opaque, runtime->nr_opaque, &layout) ||
	    runtime->nr_opaque != layout.opaque_records ||
	    (runtime->subblocks && runtime->subblocks != layout.subblocks) ||
	    (runtime->lpp && runtime->lpp != layout.lpp))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(pool); i++)
		pool[i] = (struct sftl_free_block) { U32_MAX, SFTL_MAX_WEAR };
	for (i = 0; i < layout.subblocks; i++) {
		const u8 *entry = sftl_sb_entry(runtime->opaque, &layout, i);
		u32 wear = get_unaligned_le16(entry + 6);

		if (entry[0] != 1 && entry[0] != 2 && entry[0] != 9)
			continue;
		if (!i || get_unaligned_le16(entry + 2))
			return -EBADMSG;
		if (wear < least.wear)
			least = (struct sftl_free_block) { i, wear };
		if (entry[0] == 1) {
			nr_clean++;
			if (wear < clean.wear)
				clean = (struct sftl_free_block) { i, wear };
		} else {
			sftl_add_dirty(pool, i, wear);
		}
	}
	if (least.block == U32_MAX)
		return -ENOSPC;
	result.landing = least.wear + 1 < clean.wear ? least.block : clean.block;
	for (i = 0; nr_clean < APPLE_SFTL_CLEAN_POOL && i < ARRAY_SIZE(pool); i++) {
		if (pool[i].block == U32_MAX)
			break;
		result.erase[result.nr_erase++] = pool[i].block;
		erased |= pool[i].block == result.landing;
		nr_clean++;
	}
	if (!erased && sftl_sb_entry(runtime->opaque, &layout, result.landing)[0] != 1) {
		/* The native halfword wraps. Leave that policy unqualified. */
		if (least.wear == SFTL_MAX_WEAR)
			return -EOVERFLOW;
		result.erase[result.nr_erase++] = result.landing;
	}
	*plan = result;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_sftl_account_plan_allocation);

static bool sftl_account_context_pair(struct apple_sftl_context_record *records, u32 count,
				      const u32 blocks[2], struct apple_sftl_layout *out)
{
	struct apple_sftl_layout layout;
	u32 i;

	if (!blocks || blocks[0] == blocks[1] ||
	    !sftl_native_prefix_layout(records, count, &layout))
		return false;
	for (i = 0; i < 2; i++) {
		const u8 *entry;

		if (!blocks[i] || blocks[i] >= layout.subblocks)
			return false;
		entry = sftl_sb_entry(records, &layout, blocks[i]);
		/* Recovery assigns class 7 to context (0x1f) at 0x8108d762.
		 * The context allocator independently assigns it at 0x810937a4.
		 */
		if (entry[0] != 7 || get_unaligned_le16(entry + 2))
			return false;
	}
	if (out)
		*out = layout;
	return true;
}

bool apple_sftl_account_context_pair(const struct apple_sftl_snapshot *snapshot,
				    const u32 blocks[2])
{
	struct apple_sftl_layout layout;

	return snapshot &&
		sftl_account_context_pair(snapshot->opaque, snapshot->nr_opaque,
					  blocks, &layout) &&
		snapshot->nr_opaque == layout.opaque_records;
}
EXPORT_SYMBOL_GPL(apple_sftl_account_context_pair);

/* The next generation is saved after verified ordinary copies, before source
 * erase and before the caller's next write. Source footer reads have already
 * established its width. This writer emits the ordinary (stream zero) tags.
 */
bool apple_sftl_account_gc_image(const struct apple_sftl_snapshot *before,
				 const struct apple_sftl_checkpoint *image, const u32 blocks[2],
				 u32 donor, u32 landing, u32 live, u16 footer_chunks)
{
	struct apple_sftl_layout layout, img_layout;
	u32 block, old, i, seen = 0, reads_per_record = APPLE_SFTL_CHUNK / sizeof(u32);
	const u8 *old_source, *source, *destination, *reads;

	if (!sftl_native_prefix_layout(before->opaque, before->nr_opaque, &layout) ||
	    before->nr_opaque != layout.opaque_records ||
	    !sftl_account_context_pair(image->records, image->count, blocks, &img_layout) ||
	    img_layout.subblocks != layout.subblocks || img_layout.lpp != layout.lpp ||
	    image->count <= layout.opaque_records ||
	    !donor || donor >= layout.subblocks || !landing || landing >= layout.subblocks ||
	    !live || footer_chunks < layout.lpp || footer_chunks > layout.footer_max ||
	    footer_chunks % layout.lpp)
		return false;
	/* This bounded path retires one previously occupied context block.
	 * The save names freshly allocated sites and still serializes the old
	 * role/wear before any retirement, including when the old site is full.
	 */
	old = get_unaligned_le32(before->opaque[0].data + 4);
	if (!old || old >= layout.subblocks || old == blocks[0] || old == blocks[1] ||
	    sftl_sb_entry(before->opaque, &layout, old)[0] != 7 ||
	    get_unaligned_le16(sftl_sb_entry(before->opaque, &layout, old) + 6) == SFTL_MAX_WEAR ||
	    memcmp(sftl_sb_entry(before->opaque, &layout, old),
		   sftl_sb_entry(image->records, &layout, old), 8))
		return false;
	for (i = 0; i < 2; i++) {
		const u8 *prior = sftl_sb_entry(before->opaque, &layout, blocks[i]);
		const u8 *next = sftl_sb_entry(image->records, &layout, blocks[i]);

		if (prior[0] != 1 || get_unaligned_le16(prior + 2) ||
		    (i == 1 && get_unaligned_le16(prior + 6) == SFTL_MAX_WEAR) ||
		    get_unaligned_le16(prior + 6) != get_unaligned_le16(next + 6))
			return false;
	}
	old_source = sftl_sb_entry(before->opaque, &layout, donor);
	source = sftl_sb_entry(image->records, &layout, donor);
	destination = sftl_sb_entry(image->records, &layout, landing);
	reads = image->records[layout.read_count_start + donor / reads_per_record].data +
		(donor % reads_per_record) * sizeof(u32);
	if (old_source[0] != 3 || source[0] != 9 || source[1] != old_source[1] ||
	    get_unaligned_le16(source + 6) == SFTL_MAX_WEAR ||
	    source[1] >> 1 != footer_chunks ||
	    get_unaligned_le16(source + 6) != get_unaligned_le16(old_source + 6) ||
	    get_unaligned_le16(source + 2) || get_unaligned_le32(reads) ||
	    destination[0] != 4 || destination[1] || get_unaligned_le16(destination + 2) != live)
		return false;
	for (block = 0; block < layout.subblocks; block++) {
		const u8 *entry = sftl_sb_entry(image->records, &layout, block);

		if (entry[0] != 4)
			continue;
		if (entry[1] > 1 || (seen & (1U << entry[1])))
			return false;
		seen |= 1U << entry[1];
	}
	return true;
}

int apple_sftl_account_user_seq(struct apple_sftl_snapshot *snapshot,
				const struct apple_sftl_user_seq *updates)
{
	struct apple_sftl_layout layout;
	u32 block, per_record = APPLE_SFTL_CHUNK / sizeof(*updates);

	if (!sftl_native_prefix_layout(snapshot->opaque, snapshot->nr_opaque, &layout) ||
	    snapshot->nr_opaque != layout.opaque_records)
		return -EBADMSG;
	for (block = 0; block < layout.subblocks; block++) {
		u32 record = layout.user_seq_start + block / per_record;
		u32 offset = block % per_record * sizeof(*updates);

		/* A native close always has a nonzero sample count. */
		if (get_unaligned_le32(updates[block].data + 12))
			memcpy(snapshot->opaque[record].data + offset,
			       updates[block].data, sizeof(*updates));
	}
	return 0;
}

static int sftl_account_layout(const struct apple_sftl_checkpoint *image,
			       struct apple_sftl_layout *out)
{
	struct apple_sftl_layout layout;
	u32 i;

	if (!sftl_native_prefix_layout(image->records, image->count, &layout) ||
	    image->count <= layout.opaque_records || image->count % layout.lpp)
		return -EOPNOTSUPP;
	for (i = layout.opaque_records; i < image->count; i++)
		if (!apple_sftl_native_context_tag_lpp(layout.subblocks, layout.lpp,
						       i, image->records[i].meta))
			return -EOPNOTSUPP;
	*out = layout;
	return 0;
}

static u8 *sftl_stats(struct apple_sftl_checkpoint *image,
		      const struct apple_sftl_layout *layout, u8 **provider_stats)
{
	u8 *payload = image->records[layout->stats_start].data;
	u32 i, offset = sizeof(u32);

	/* The measured stats payload is a word-counted TLV list. IDs 1..43
	 * carry 64-bit counters, followed by two private variable-size blobs.
	 */
	if (get_unaligned_le32(payload) != 45)
		return NULL;
	for (i = 0; i < 45; i++) {
		u32 id, words;

		if (offset > APPLE_SFTL_CHUNK - 8)
			return NULL;
		id = get_unaligned_le32(payload + offset);
		words = get_unaligned_le32(payload + offset + 4);
		offset += 8;
		if (words > (APPLE_SFTL_CHUNK - offset) / 4 ||
		    (i < 43 && (id != i + 1 || words != 2)) ||
		    (i == 43 && (id != 255 || words != 22)) ||
		    (i == 44 && (id != 254 || words != 116)))
			return NULL;
		if (provider_stats && i >= 43)
			provider_stats[i - 43] = payload + offset;
		offset += words * 4;
	}
	return payload;
}

/* Native cxtSave writes its base page before fetching these two records.
 * The caller owns the pending image and discards it upon a short/error read.
 */
int apple_sftl_account_read_stats(struct apple_sftl_checkpoint *image,
				  const struct apple_sftl_gc_io *io, void *priv)
{
	struct apple_sftl_layout layout;
	u8 *data[2];
	int ret;

	if (!image || !image->records || sftl_account_layout(image, &layout) ||
	    !sftl_stats(image, &layout, data))
		return -EBADMSG;
	ret = io->read_native_stats(priv, 255, data[0], 88);
	if (ret != 88)
		return ret < 0 ? ret : -EIO;
	ret = io->read_native_stats(priv, 254, data[1], 464);
	return ret == 464 ? 0 : (ret < 0 ? ret : -EIO);
}

/* sftl_stats has checked all of the fixed-size leading counters. */
static u8 *sftl_stat(u8 *stats, u32 id)
{
	return stats + sizeof(u32) + (id - 1) * 16 + 8;
}

/* Apply the native post-GC state of a verified, presently unmapped donor.
 * It is dirty/free (9) at this point. Erase success and wear are later events.
 */
int apple_sftl_account_retire(struct apple_sftl_checkpoint *image, u32 block, const u8 *footer_meta)
{
	struct apple_sftl_layout layout;
	u32 reads_per_record = APPLE_SFTL_CHUNK / sizeof(u32);
	u8 *entry, *reads;
	u16 chunks;
	int ret;

	if (!image || !image->records || !footer_meta || !block)
		return -EINVAL;
	ret = sftl_account_layout(image, &layout);
	if (ret)
		return ret;
	if (block >= layout.subblocks)
		return -EINVAL;
	chunks = get_unaligned_le16(footer_meta + 12);
	if (footer_meta[0] != 0x1c || chunks < layout.lpp || chunks > layout.footer_max ||
	    chunks % layout.lpp || footer_meta[1] >> 1 != chunks ||
	    get_unaligned_le16(footer_meta + 14) != 0xffff)
		return -EOPNOTSUPP;
	entry = sftl_sb_entry(image->records, &layout, block);
	if (entry[0] != 3 || entry[1] != footer_meta[1] || get_unaligned_le16(entry + 2))
		return -EOPNOTSUPP;
	reads = image->records[layout.read_count_start + block / reads_per_record].data +
		(block % reads_per_record) * sizeof(u32);
	/* At 0x81090ade final invalidation only updates the entry and runtime
	 * totals. A save can see the previous cached free and data statistics.
	 */
	entry[0] = 9;
	put_unaligned_le32(0, reads);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_sftl_account_retire);

int apple_sftl_account_release(struct apple_sftl_checkpoint *image, u32 block,
			       enum apple_sftl_release event)
{
	struct apple_sftl_layout layout;
	u8 *entry;
	u16 wear;
	int ret;

	if (!image || !image->records || !block ||
	    (event != APPLE_SFTL_ERASED_DONOR && event != APPLE_SFTL_RELEASED_CONTEXT))
		return -EINVAL;
	ret = sftl_account_layout(image, &layout);
	if (ret)
		return ret;
	if (block >= layout.subblocks)
		return -EINVAL;
	entry = sftl_sb_entry(image->records, &layout, block);
	if (entry[0] != (event == APPLE_SFTL_ERASED_DONOR ? 9 : 7) ||
	    get_unaligned_le16(entry + 2))
		return -EOPNOTSUPP;
	wear = get_unaligned_le16(entry + 6);
	if (wear == SFTL_MAX_WEAR)
		return -EOVERFLOW;
	/* 0x81093958 follows completed ordinary erase; 0x81093848 also
	 * counts release of an unused context, which requires no erase.
	 */
	entry[0] = 1;
	put_unaligned_le16(wear + 1, entry + 6);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_sftl_account_release);

/* These seven fields, and only these fields, are sampled by 0x81094bcc.
 * Call only at the observed refresh boundary, with current runtime inputs.
 */
int apple_sftl_account_refresh(struct apple_sftl_checkpoint *image,
			       const struct apple_sftl_runtime_stats *runtime)
{
	struct apple_sftl_layout layout;
	u8 *stats;
	int ret;

	if (!image || !image->records || !runtime)
		return -EINVAL;
	ret = sftl_account_layout(image, &layout);
	if (ret)
		return ret;
	stats = sftl_stats(image, &layout, NULL);
	if (!stats)
		return -EOPNOTSUPP;
	if (runtime->valid > layout.logical_pages ||
	    (u64)runtime->free + runtime->data + runtime->context + runtime->reserved >
			layout.subblocks)
		return -EBADMSG;
	put_unaligned_le64(runtime->valid, sftl_stat(stats, 9));
	put_unaligned_le64(runtime->free, sftl_stat(stats, 10));
	put_unaligned_le64(runtime->data, sftl_stat(stats, 11));
	put_unaligned_le64(runtime->context, sftl_stat(stats, 12));
	put_unaligned_le64(runtime->reserved, sftl_stat(stats, 13));
	put_unaligned_le64(runtime->stat37, sftl_stat(stats, 37));
	put_unaligned_le64(runtime->stat38_before_shift >> 6, sftl_stat(stats, 38));
	return 0;
}
EXPORT_SYMBOL_GPL(apple_sftl_account_refresh);

int apple_sftl_account_stat(struct apple_sftl_checkpoint *image, u32 id, u64 *value)
{
	struct apple_sftl_layout layout;
	u8 *stats;
	int ret;

	if (!image || !image->records || !value || !id || id > 43)
		return -EINVAL;
	ret = sftl_account_layout(image, &layout);
	if (ret)
		return ret;
	stats = sftl_stats(image, &layout, NULL);
	if (!stats)
		return -EOPNOTSUPP;
	*value = get_unaligned_le64(sftl_stat(stats, id));
	return 0;
}
EXPORT_SYMBOL_GPL(apple_sftl_account_stat);

static int sftl_account_runs(const struct apple_sftl_snapshot *map,
			     const struct apple_sftl_layout *layout,
			     u16 *counts, u32 *total)
{
	u32 cursor = 0, i;

	for (i = 0; i < map->nr_runs; i++) {
		const struct apple_sftl_extent *run = &map->runs[i];
		u32 length = run->length, addr = run->provider;

		if (run->logical != cursor || !length || length > layout->logical_pages - cursor)
			return -EBADMSG;
		cursor += length;
		if (addr == APPLE_SFTL_NO_ADDRESS)
			continue;
		if (addr >= layout->provider_limit ||
		    length > layout->provider_limit - addr)
			return -EBADMSG;
		*total += length;
		while (length) {
			u32 block = addr / layout->stride;
			u32 n = min(length, layout->stride - addr % layout->stride);

			if (counts[block] > layout->stride - n)
				return -EBADMSG;
			counts[block] += n;
			addr += n;
			length -= n;
		}
	}
	return cursor == layout->logical_pages ? 0 : -EBADMSG;
}

static int sftl_update_map_counts(struct apple_sftl_checkpoint *image,
				  const struct apple_sftl_snapshot *map, bool preserve_cache)
{
	struct apple_sftl_layout layout;
	u32 old_total = 0, total = 0, block;
	u8 *valid, *stats;
	u16 *counts;
	int ret;

	if (!image || !image->records || !map || !map->runs || !map->nr_runs)
		return -EINVAL;
	ret = sftl_account_layout(image, &layout);
	if (ret)
		return ret;
	if (map->nr_runs > layout.logical_pages)
		return -EINVAL;
	stats = sftl_stats(image, &layout, NULL);
	if (!stats)
		return -EOPNOTSUPP;
	valid = sftl_stat(stats, 9);
	for (block = 0; block < layout.subblocks; block++) {
		u16 n = get_unaligned_le16(sftl_sb_entry(image->records, &layout, block) + 2);

		if (n > layout.stride)
			return -EBADMSG;
		old_total += n;
	}
	if (preserve_cache || layout.cached_stats) {
		u32 id;

		/* A cache holds no more than the counters it copies can. */
		if (get_unaligned_le64(valid) > layout.logical_pages)
			return -EBADMSG;
		/* Kept as they are; a refreshing layout's policy rewrites them. */
		for (id = 10; preserve_cache && id <= 13; id++)
			if (get_unaligned_le64(sftl_stat(stats, id)) > layout.subblocks)
				return -EBADMSG;
	} else if (get_unaligned_le64(valid) != old_total) {
		return -EBADMSG;
	}

	counts = kcalloc(layout.subblocks, sizeof(*counts), GFP_NOIO);
	if (!counts)
		return -ENOMEM;
	ret = sftl_account_runs(map, &layout, counts, &total);
	if (!ret) {
		for (block = 0; block < layout.subblocks; block++)
			put_unaligned_le16(counts[block],
					   sftl_sb_entry(image->records, &layout, block) + 2);
		if (!preserve_cache)
			put_unaligned_le64(total, valid);
	}
	kfree(counts);
	return ret;
}

int apple_sftl_account_map(struct apple_sftl_checkpoint *image,
			   const struct apple_sftl_snapshot *map)
{
	return sftl_update_map_counts(image, map, false);
}
EXPORT_SYMBOL_GPL(apple_sftl_account_map);

int apple_sftl_account_saved_map(struct apple_sftl_checkpoint *image,
				 const struct apple_sftl_snapshot *map)
{
	return sftl_update_map_counts(image, map, true);
}
EXPORT_SYMBOL_GPL(apple_sftl_account_saved_map);
