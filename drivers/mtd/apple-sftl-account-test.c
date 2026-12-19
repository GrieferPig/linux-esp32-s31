// SPDX-License-Identifier: GPL-2.0-only
#include <kunit/test.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include "apple-sftl-account.h"
#include "apple-sftl-test-fixture.h"

#define TEST_ACCOUNT_RECORDS 36
#define TEST_VALID_STAT_OFFSET (4 + 8 * 16 + 8)

static void account_fixture(struct kunit *test, struct apple_sftl_checkpoint *image)
{
	u32 i;

	image->count = TEST_ACCOUNT_RECORDS;
	image->records = kunit_kcalloc(test, image->count, sizeof(*image->records),
				       GFP_KERNEL);
	if (!image->records)
		return;
	apple_sftl_test_native_prefix(image->records);
	for (i = 32; i < image->count; i++) {
		image->records[i].meta[0] = 0x1f;
		image->records[i].meta[1] = 4;
		put_unaligned_le32(U32_MAX, image->records[i].meta + 12);
	}
}

static void account_recompute_valid_lbas(struct kunit *test)
{
	struct apple_sftl_extent runs[] = {
		{ 0, 3, 512 * APPLE_SFTL_STRIDE - 1 },
		{ 3, APPLE_SFTL_LOGICAL_PAGES - 4, APPLE_SFTL_NO_ADDRESS },
		{ APPLE_SFTL_LOGICAL_PAGES - 1, 1, 2085 * APPLE_SFTL_STRIDE + 1 },
	};
	struct apple_sftl_snapshot map = { .runs = runs, .nr_runs = ARRAY_SIZE(runs) };
	struct apple_sftl_checkpoint image = {};
	u8 *stats, *entry;

	account_fixture(test, &image);
	KUNIT_ASSERT_NOT_NULL(test, image.records);
	stats = image.records[4].data;
	entry = image.records[8].data;
	/* A previously referenced donor has a stale count of four. */
	put_unaligned_le16(4, entry + 2);
	put_unaligned_le64(4, stats + TEST_VALID_STAT_OFFSET);
	entry[0] = 3;
	entry[1] = 16;
	put_unaligned_le16(111, entry + 6);
	stats[12] = 0xac;
	image.records[16].data[7] = 0x76;
	KUNIT_ASSERT_EQ(test, apple_sftl_account_map(&image, &map), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(entry + 2), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(entry + 511 * 8 + 2), 1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(image.records[9].data + 2), 2);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(image.records[12].data + 37 * 8 + 2), 1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(stats + TEST_VALID_STAT_OFFSET), 4ULL);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(entry), 0x1003);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(entry + 6), 111);
	KUNIT_EXPECT_EQ(test, stats[12], (u8)0xac);
	KUNIT_EXPECT_EQ(test, image.records[16].data[7], (u8)0x76);
	runs[2].provider = APPLE_SFTL_NO_ADDRESS;
	KUNIT_ASSERT_EQ(test, apple_sftl_account_map(&image, &map), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(stats + TEST_VALID_STAT_OFFSET), 3ULL);
}

static void account_invalid_layout_or_map(struct kunit *test)
{
	struct apple_sftl_extent runs[] = {
		{ 0, 1, APPLE_SFTL_STRIDE }, { 1, APPLE_SFTL_LOGICAL_PAGES - 1, APPLE_SFTL_NO_ADDRESS },
	};
	struct apple_sftl_snapshot map = { .runs = runs, .nr_runs = ARRAY_SIZE(runs) };
	struct apple_sftl_checkpoint image = {};
	u8 *stats;

	account_fixture(test, &image);
	KUNIT_ASSERT_NOT_NULL(test, image.records);
	stats = image.records[4].data;
	put_unaligned_le16(1, image.records[9].meta + 8);
	KUNIT_EXPECT_EQ(test, apple_sftl_account_map(&image, &map), -EOPNOTSUPP);
	put_unaligned_le16(512, image.records[9].meta + 8);
	put_unaligned_le32(U32_MAX, stats + 8);
	KUNIT_EXPECT_EQ(test, apple_sftl_account_map(&image, &map), -EOPNOTSUPP);
	put_unaligned_le32(2, stats + 8);
	/* No valid total reaches past the logical pages: not a cache 13G36 keeps. */
	put_unaligned_le64(APPLE_SFTL_LOGICAL_PAGES + 1, stats + TEST_VALID_STAT_OFFSET);
	KUNIT_EXPECT_EQ(test, apple_sftl_account_map(&image, &map), -EBADMSG);
	put_unaligned_le64(0, stats + TEST_VALID_STAT_OFFSET);
	runs[1].length--;
	KUNIT_EXPECT_EQ(test, apple_sftl_account_map(&image, &map), -EBADMSG);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(stats + TEST_VALID_STAT_OFFSET), 0ULL);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(image.records[8].data + 8 + 2), 0);
}

static void account_footer_user_sequence(struct kunit *test)
{
	struct apple_sftl_user_seq summary = {};
	u8 footer[APPLE_SFTL_META * 4] = {};
	u32 high[] = { U32_MAX - 15, U32_MAX, 10, U32_MAX - 1 };
	u32 i;

	for (i = 0; i < ARRAY_SIZE(high); i++) {
		put_unaligned_le32(high[i], footer + i * APPLE_SFTL_META + 4);
		put_unaligned_le32(i + 1, footer + i * APPLE_SFTL_META + 12);
	}
	apple_sftl_summarize_user_seq(&summary, footer, ARRAY_SIZE(high));
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(summary.data), 10U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(summary.data + 4), U32_MAX - 1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(summary.data + 8), 2863311528U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(summary.data + 12), 3U);
	apple_sftl_summarize_user_seq(&summary, footer + APPLE_SFTL_META, 1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(summary.data + 8), 0U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(summary.data + 12), 1U);
	apple_sftl_summarize_user_seq(&summary, footer, 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(summary.data), 0U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(summary.data + 4), 0U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(summary.data + 12), 1U);
}

static void account_context_and_retired_donor(struct kunit *test)
{
	struct apple_sftl_checkpoint image = {};
	struct apple_sftl_snapshot snapshot = {};
	u32 blocks[] = { 4, 1100 };
	struct apple_sftl_runtime_stats counters = {
		.valid = 300, .free = 11, .data = 11, .context = 2, .reserved = 4,
		.stat37 = 44, .stat38_before_shift = 64063,
	};
	u8 footer[APPLE_SFTL_META] = { 0x1c, 8 };
	u8 *p, *donor, *reads, *free, *data;

	account_fixture(test, &image);
	KUNIT_ASSERT_NOT_NULL(test, image.records);
	snapshot.nr_opaque = APPLE_SFTL_ACCOUNT_RECORDS;
	snapshot.opaque = image.records;
	p = image.records[10].data + 76 * 8;
	image.records[8].data[4 * 8] = 7;
	KUNIT_EXPECT_FALSE(test, apple_sftl_account_context_pair(&snapshot, blocks));
	p[0] = 7;
	KUNIT_EXPECT_TRUE(test, apple_sftl_account_context_pair(&snapshot, blocks));
	put_unaligned_le16(1, p + 2);
	KUNIT_EXPECT_FALSE(test, apple_sftl_account_context_pair(&snapshot, blocks));

	donor = image.records[10].data + 77 * 8; /* Block 1101. */
	reads = image.records[29].data + 77 * 4;
	free = image.records[4].data + TEST_VALID_STAT_OFFSET + 16;
	data = free + 16;
	donor[0] = 3;
	donor[1] = 8;
	put_unaligned_le16(47, donor + 6);
	put_unaligned_le16(4, footer + 12);
	put_unaligned_le16(0xffff, footer + 14);
	put_unaligned_le32(517, reads);
	put_unaligned_le64(10, free);
	put_unaligned_le64(12, data);
	put_unaligned_le16(5, donor + 2);
	KUNIT_EXPECT_EQ(test, apple_sftl_account_retire(&image, 1101, footer), -EOPNOTSUPP);
	put_unaligned_le16(0, donor + 2);
	footer[1] = 9;
	KUNIT_EXPECT_EQ(test, apple_sftl_account_retire(&image, 1101, footer), -EOPNOTSUPP);
	footer[1] = 8;
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(reads), 517U);
	KUNIT_EXPECT_EQ(test, donor[0], (u8)3);
	KUNIT_ASSERT_EQ(test, apple_sftl_account_retire(&image, 1101, footer), 0);
	KUNIT_EXPECT_EQ(test, donor[0], (u8)9);
	KUNIT_EXPECT_EQ(test, donor[1], (u8)8);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(donor + 6), 47);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(reads), 0U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(free), 10ULL);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(data), 12ULL);
	KUNIT_EXPECT_EQ(test, apple_sftl_account_retire(&image, 1101, footer), -EOPNOTSUPP);
	KUNIT_ASSERT_EQ(test, apple_sftl_account_refresh(&image, &counters), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(free), 11ULL);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(data), 11ULL);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(free + 27 * 16), 44ULL);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(free + 28 * 16), 1000ULL);
	KUNIT_ASSERT_EQ(test, apple_sftl_account_release(&image, 1101, APPLE_SFTL_ERASED_DONOR), 0);
	KUNIT_EXPECT_EQ(test, donor[0], (u8)1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(donor + 6), 48);
	KUNIT_EXPECT_EQ(test, apple_sftl_account_release(&image, 1101, APPLE_SFTL_ERASED_DONOR),
			-EOPNOTSUPP);
	put_unaligned_le16(0, p + 2);
	put_unaligned_le16(0xffff, p + 6);
	KUNIT_EXPECT_EQ(test, apple_sftl_account_release(&image, 1100, APPLE_SFTL_RELEASED_CONTEXT),
			-EOVERFLOW);
	KUNIT_EXPECT_EQ(test, p[0], 7);
	put_unaligned_le16(2, p + 6);
	KUNIT_ASSERT_EQ(test, apple_sftl_account_release(&image, 1100, APPLE_SFTL_RELEASED_CONTEXT), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(p + 6), 3);
}

static void account_saved_counts_before_refresh(struct kunit *test)
{
	struct apple_sftl_extent runs[] = {
		{ 0, 7, 2 * APPLE_SFTL_STRIDE },
		{ 7, APPLE_SFTL_LOGICAL_PAGES - 7, APPLE_SFTL_NO_ADDRESS },
	};
	struct apple_sftl_snapshot map = { .runs = runs, .nr_runs = ARRAY_SIZE(runs) };
	struct apple_sftl_checkpoint image = {};
	u8 *valid, *entry;

	account_fixture(test, &image);
	KUNIT_ASSERT_NOT_NULL(test, image.records);
	valid = image.records[4].data + TEST_VALID_STAT_OFFSET;
	entry = image.records[8].data + 16;
	put_unaligned_le64(12, valid);
	put_unaligned_le16(6, entry + 2);
	KUNIT_ASSERT_EQ(test, apple_sftl_account_saved_map(&image, &map), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(entry + 2), 7);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(valid), 12ULL);
	/*
	 * 13G36's stat 9 is a cache it refreshes after host writes and trims,
	 * not at its save: a cached value above or below the table's sum is
	 * taken, and a rebuilt map writes the live total.
	 */
	put_unaligned_le16(6, entry + 2);
	KUNIT_ASSERT_EQ(test, apple_sftl_account_map(&image, &map), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(valid), 7ULL);
	put_unaligned_le64(3, valid);
	KUNIT_ASSERT_EQ(test, apple_sftl_account_map(&image, &map), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(valid), 7ULL);
	put_unaligned_le64(APPLE_SFTL_LOGICAL_PAGES + 1, valid);
	KUNIT_EXPECT_EQ(test, apple_sftl_account_saved_map(&image, &map), -EBADMSG);
	KUNIT_EXPECT_EQ(test, apple_sftl_account_map(&image, &map), -EBADMSG);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(entry + 2), 7);
}

static void account_native_free_allocation(struct kunit *test)
{
	/* The native refill keeps six unsorted slots. Lower wear arriving
	 * later replaces the first maximum, and ties retain their first slot.
	 */
	static const u8 dirty_wear[] = { 10, 12, 9, 9, 11, 15, 6, 7 };
	struct apple_sftl_checkpoint image = {};
	struct apple_sftl_snapshot snapshot = {};
	struct apple_sftl_allocation plan = {};
	u8 *table;
	u32 i;

	account_fixture(test, &image);
	KUNIT_ASSERT_NOT_NULL(test, image.records);
	snapshot.nr_opaque = APPLE_SFTL_ACCOUNT_RECORDS;
	snapshot.opaque = image.records;
	table = image.records[8].data;
	KUNIT_EXPECT_EQ(test, apple_sftl_account_plan_allocation(&snapshot, &plan), -ENOSPC);
	for (i = 0; i < ARRAY_SIZE(dirty_wear); i++) {
		table[(i + 1) * 8] = i % 2 ? 2 : 9;
		put_unaligned_le16(dirty_wear[i], table + (i + 1) * 8 + 6);
	}
	for (i = 20; i < 23; i++) {
		table[i * 8] = 1;
		put_unaligned_le16(7, table + i * 8 + 6);
	}
	KUNIT_ASSERT_EQ(test, apple_sftl_account_plan_allocation(&snapshot, &plan), 0);
	KUNIT_EXPECT_EQ(test, plan.landing, 20);
	KUNIT_EXPECT_EQ(test, plan.nr_erase, 3);
	KUNIT_EXPECT_EQ(test, plan.erase[0], 1);
	KUNIT_EXPECT_EQ(test, plan.erase[1], 8);
	KUNIT_EXPECT_EQ(test, plan.erase[2], 3);

	/* Wear savings greater than one select a dirty landing even when
	 * the clean pool is full. A one-count difference prefers clean.
	 */
	for (i = 20; i < 26; i++) {
		table[i * 8] = 1;
		put_unaligned_le16(8, table + i * 8 + 6);
	}
	KUNIT_ASSERT_EQ(test, apple_sftl_account_plan_allocation(&snapshot, &plan), 0);
	KUNIT_EXPECT_EQ(test, plan.landing, 7);
	KUNIT_EXPECT_EQ(test, plan.nr_erase, 1);
	KUNIT_EXPECT_EQ(test, plan.erase[0], 7);
	put_unaligned_le16(1, table + 7 * 8 + 2);
	KUNIT_EXPECT_EQ(test, apple_sftl_account_plan_allocation(&snapshot, &plan), -EBADMSG);
	KUNIT_EXPECT_EQ(test, plan.landing, 7);
}

static void account_64gb_8k_lpp2(struct kunit *test)
{
	struct apple_sftl_layout layout;
	struct apple_sftl_extent runs[] = {
		{ 0, 2, 100 * APPLE_SFTL_STRIDE },
		{ 2, APPLE_SFTL_LOGICAL_PAGES - 3, APPLE_SFTL_NO_ADDRESS },
		{ APPLE_SFTL_LOGICAL_PAGES - 1, 1, 2056 * APPLE_SFTL_STRIDE + 1 },
	};
	struct apple_sftl_snapshot map = {
		.runs = runs, .nr_runs = ARRAY_SIZE(runs),
		.subblocks = APPLE_SFTL_64GB_8K_SUBBLOCKS, .lpp = 2,
	};
	struct apple_sftl_checkpoint image = {};
	struct apple_sftl_allocation plan = {};
	u8 footer_2[APPLE_SFTL_META] = { 0x1c, 4 };	/* 2 chunks (1 x 8 KiB page) */
	u8 *stats, *sb0, *sb100, *sb2056, *reads;
	u32 blocks[] = { 802, 830 };
	u32 i;

	KUNIT_ASSERT_TRUE(test, apple_sftl_layout_for(APPLE_SFTL_64GB_8K_SUBBLOCKS, 2, &layout));
	KUNIT_EXPECT_EQ(test, layout.lpp, (u8)2);
	KUNIT_EXPECT_EQ(test, layout.stats_start, 2U);
	KUNIT_EXPECT_EQ(test, layout.sb_start, 4U);
	KUNIT_EXPECT_EQ(test, layout.user_seq_start, 10U);
	KUNIT_EXPECT_EQ(test, layout.read_count_start, 20U);
	KUNIT_EXPECT_EQ(test, layout.opaque_records, APPLE_SFTL_64GB_8K_ACCOUNT_RECORDS);

	/* 24 opaque + 32 map = 56 records (matches measured live 64 GB iPad3,3). */
	image.count = APPLE_SFTL_64GB_8K_ACCOUNT_RECORDS + 32;
	image.records = kunit_kcalloc(test, image.count, sizeof(*image.records), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, image.records);
	apple_sftl_test_native_prefix_64gb_8k(image.records);
	for (i = APPLE_SFTL_64GB_8K_ACCOUNT_RECORDS; i < image.count; i++) {
		image.records[i].meta[0] = 0x1f;
		image.records[i].meta[1] = 4;
		put_unaligned_le32(U32_MAX, image.records[i].meta + 12);
	}
	stats = image.records[2].data;
	sb0 = image.records[4].data;
	sb100 = sb0 + 100 * 8;
	sb2056 = image.records[8].data + 8 * 8;	/* 2056 - 2048 = 8 */

	/* Verify valid LBA recomputation across 2057 subblocks. */
	KUNIT_ASSERT_EQ(test, apple_sftl_account_map(&image, &map), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(sb100 + 2), 2);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(sb2056 + 2), 1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(stats + TEST_VALID_STAT_OFFSET), 3ULL);

	/* Verify 2-chunk BTOC footer (lpp=2) retire and release. */
	sb100[0] = 3;
	sb100[1] = 4;	/* chunks=2 << 1 */
	put_unaligned_le16(0, sb100 + 2);
	put_unaligned_le16(71, sb100 + 6);
	reads = image.records[20].data + 100 * 4;
	put_unaligned_le32(42, reads);
	put_unaligned_le16(2, footer_2 + 12);
	put_unaligned_le16(0xffff, footer_2 + 14);
	KUNIT_ASSERT_EQ(test, apple_sftl_account_retire(&image, 100, footer_2), 0);
	KUNIT_EXPECT_EQ(test, sb100[0], (u8)9);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(reads), 0U);
	KUNIT_ASSERT_EQ(test, apple_sftl_account_release(&image, 100, APPLE_SFTL_ERASED_DONOR), 0);
	KUNIT_EXPECT_EQ(test, sb100[0], (u8)1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(sb100 + 6), 72);

	/* Verify context pair and free-block allocation on 24-record prefix. */
	image.records[4 + 802 / 512].data[(802 % 512) * 8] = 7;
	image.records[4 + 830 / 512].data[(830 % 512) * 8] = 7;
	map.opaque = image.records;
	map.nr_opaque = APPLE_SFTL_64GB_8K_ACCOUNT_RECORDS;
	KUNIT_EXPECT_TRUE(test, apple_sftl_account_context_pair(&map, blocks));
	KUNIT_ASSERT_EQ(test, apple_sftl_account_plan_allocation(&map, &plan), 0);
	KUNIT_EXPECT_EQ(test, plan.landing, 100);
}

/* The 16 GB layout follows the VFL header's superblock count, as the loader does. */
static void account_16gb_header_count(struct kunit *test)
{
	struct apple_sftl_layout a = {}, b = {};

	KUNIT_ASSERT_TRUE(test, apple_sftl_layout_for(APPLE_SFTL_N42_SUBBLOCKS, 4, &a));
	KUNIT_ASSERT_TRUE(test, apple_sftl_layout_for(1047, 4, &b));
	KUNIT_EXPECT_EQ(test, b.subblocks, 1047U);
	KUNIT_EXPECT_EQ(test, b.stride, a.stride);
	KUNIT_EXPECT_EQ(test, b.provider_limit, 1047U * a.stride);
	KUNIT_EXPECT_EQ(test, b.opaque_records, a.opaque_records);
	KUNIT_EXPECT_TRUE(test, apple_sftl_layout_for(APPLE_SFTL_N42_SUBBLOCKS - 16, 4, &b));
	KUNIT_EXPECT_FALSE(test, apple_sftl_layout_for(APPLE_SFTL_N42_SUBBLOCKS - 17, 4, &b));
	KUNIT_EXPECT_FALSE(test, apple_sftl_layout_for(APPLE_SFTL_N42_VFL_FIRST, 4, &b));
	KUNIT_EXPECT_FALSE(test, apple_sftl_layout_for(1047, 2, &b));
}

static struct kunit_case account_cases[] = {
	KUNIT_CASE(account_recompute_valid_lbas),
	KUNIT_CASE(account_invalid_layout_or_map),
	KUNIT_CASE(account_footer_user_sequence),
	KUNIT_CASE(account_context_and_retired_donor),
	KUNIT_CASE(account_native_free_allocation),
	KUNIT_CASE(account_saved_counts_before_refresh),
	KUNIT_CASE(account_64gb_8k_lpp2),
	KUNIT_CASE(account_16gb_header_count),
	{}
};

static struct kunit_suite account_suite = {
	.name = "apple-sftl-accounting",
	.test_cases = account_cases,
};
kunit_test_suite(account_suite);
MODULE_LICENSE("GPL");
