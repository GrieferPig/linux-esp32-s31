// SPDX-License-Identifier: GPL-2.0-only
/*
 * Synthetic LwVM headers: contiguous, interleaved and partial partitions,
 * and the view that lists the scattered ones in order.
 */
#include <kunit/test.h>
#include <linux/crc32.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "apple-sftl-lwvm.h"

/* 8 MiB is the smallest LwVM disk: 1024 chunks of 8 KiB. */
#define TEST_MEDIA (8ULL << 20)
#define TEST_CHUNK 8192ULL

static const u8 test_signature[16] = {
	0x6a, 0x90, 0x88, 0xcf, 0x8a, 0xfd, 0x63, 0x0a,
	0xe3, 0x51, 0xe2, 0x48, 0x87, 0xe0, 0xb9, 0x8b,
};

struct lwvm_fixture {
	u8 *header;
	struct apple_sftl_lwvm *lwvm;
	struct apple_sftl_lwvm *again;	/* the view's header, decoded */
	struct apple_sftl_lwvm_view *view;
};

static void header_init(u8 *h, u64 media, u32 count)
{
	unsigned int k;

	memset(h, 0, APPLE_SFTL_LWVM_HEADER_BYTES);
	memcpy(h, test_signature, sizeof(test_signature));
	put_unaligned_le64(media, h + 0x20);
	put_unaligned_le32(count, h + 0x28);
	/* iOS marks the header chunk f000 and free chunks f111. */
	put_unaligned_le16(0xf000, h + 0x800);
	for (k = 1; k < APPLE_SFTL_LWVM_CHUNKS; k++)
		put_unaligned_le16(0xf111, h + 0x800 + 2 * k);
}

static void header_part(u8 *h, unsigned int i, u64 begin, u64 end, const char *name)
{
	u8 *entry = h + 0x200 + 0x80 * i;
	unsigned int c;

	memset(entry + 16, 0x10 + i, 16);
	put_unaligned_le64(begin, entry + 32);
	put_unaligned_le64(end, entry + 40);
	for (c = 0; name[c]; c++)
		put_unaligned_le16(name[c], entry + 56 + 2 * c);
}

static void header_map(u8 *h, unsigned int disk_chunk, unsigned int owner, unsigned int index)
{
	put_unaligned_le16(owner << 12 | index, h + 0x800 + 2 * disk_chunk);
}

static void header_seal(u8 *h)
{
	put_unaligned_le32(0, h + 0x2c);
	put_unaligned_le32(~crc32_le(~0, h, APPLE_SFTL_LWVM_HEADER_BYTES), h + 0x2c);
}

static int lwvm_init(struct kunit *test)
{
	struct lwvm_fixture *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->header = kunit_kzalloc(test, APPLE_SFTL_LWVM_HEADER_BYTES, GFP_KERNEL);
	f->lwvm = kunit_kzalloc(test, sizeof(*f->lwvm), GFP_KERNEL);
	f->again = kunit_kzalloc(test, sizeof(*f->again), GFP_KERNEL);
	f->view = kunit_kzalloc(test, sizeof(*f->view), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, f->header);
	KUNIT_ASSERT_NOT_NULL(test, f->lwvm);
	KUNIT_ASSERT_NOT_NULL(test, f->again);
	KUNIT_ASSERT_NOT_NULL(test, f->view);
	test->priv = f;
	return 0;
}

static u64 map(struct kunit *test, const struct apple_sftl_lwvm_part *part, u64 offset)
{
	u64 disk = U64_MAX;

	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_map(part, offset, &disk), 0);
	return disk;
}

static u64 view_map(struct kunit *test, const struct apple_sftl_lwvm_view *view, u64 offset)
{
	u64 disk = U64_MAX;

	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view_map(view, offset, &disk),
			APPLE_SFTL_LWVM_PAGE_DISK);
	return disk;
}

static void lwvm_chunk_size(struct kunit *test)
{
	struct lwvm_fixture *f = test->priv;

	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_chunk_shift(TEST_MEDIA), 13);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_chunk_shift(TEST_MEDIA - 512), 0);
	/* iPhone 5 16 GB: 3906250 logical pages, 953 whole 16 MiB chunks. */
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_chunk_shift(3906250ULL * 4096), 24);

	header_init(f->header, 3906250ULL * 4096, 1);
	header_part(f->header, 0, 0, 3ULL << 24, "System");
	header_map(f->header, 1, 0, 0);
	header_map(f->header, 2, 0, 1);
	header_map(f->header, 3, 0, 2);
	header_seal(f->header);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(f->header, 3906250ULL * 4096, f->lwvm), 0);
	KUNIT_EXPECT_EQ(test, f->lwvm->chunks, 953);
	KUNIT_EXPECT_EQ(test, f->lwvm->parts[0].nr_chunks, 3);
	KUNIT_EXPECT_FALSE(test, f->lwvm->parts[0].pieced);
}

/* In order and back to back: the partition parser adds these, never pieced. */
static void lwvm_contiguous(struct kunit *test)
{
	struct lwvm_fixture *f = test->priv;
	struct apple_sftl_lwvm_part *data = &f->lwvm->parts[1];

	header_init(f->header, TEST_MEDIA, 2);
	header_part(f->header, 0, 0, 2 * TEST_CHUNK, "System");
	header_part(f->header, 1, 2 * TEST_CHUNK, 5 * TEST_CHUNK, "Data");
	header_map(f->header, 1, 0, 0);
	header_map(f->header, 2, 0, 1);
	header_map(f->header, 3, 1, 0);
	header_map(f->header, 4, 1, 1);
	header_map(f->header, 5, 1, 2);
	header_seal(f->header);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(f->header, TEST_MEDIA, f->lwvm), 0);
	KUNIT_EXPECT_EQ(test, f->lwvm->nr_parts, 2);
	KUNIT_EXPECT_STREQ(test, f->lwvm->parts[0].name, "System");
	KUNIT_EXPECT_STREQ(test, data->name, "Data");
	KUNIT_EXPECT_EQ(test, f->lwvm->parts[0].error, 0);
	KUNIT_EXPECT_EQ(test, data->error, 0);
	KUNIT_EXPECT_FALSE(test, f->lwvm->parts[0].pieced);
	KUNIT_EXPECT_FALSE(test, data->pieced);
	KUNIT_EXPECT_EQ(test, data->nr_chunks, 3);
	KUNIT_EXPECT_EQ(test, map(test, data, 0), 3 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, map(test, data, 3 * TEST_CHUNK - 1), 6 * TEST_CHUNK - 1);
}

/*
 * System in order but with gaps, Data out of order between them. Pages on
 * both sides of a chunk border land in unrelated disk chunks.
 */
static void lwvm_interleaved(struct kunit *test)
{
	struct lwvm_fixture *f = test->priv;
	struct apple_sftl_lwvm_part *system = &f->lwvm->parts[0];
	struct apple_sftl_lwvm_part *data = &f->lwvm->parts[1];

	header_init(f->header, TEST_MEDIA, 2);
	header_part(f->header, 0, 0, 3 * TEST_CHUNK, "System");
	header_part(f->header, 1, 3 * TEST_CHUNK, 6 * TEST_CHUNK, "Data");
	header_map(f->header, 1, 0, 0);
	header_map(f->header, 3, 0, 1);
	header_map(f->header, 5, 0, 2);
	header_map(f->header, 6, 1, 0);
	header_map(f->header, 2, 1, 1);
	header_map(f->header, 4, 1, 2);
	header_seal(f->header);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(f->header, TEST_MEDIA, f->lwvm), 0);
	KUNIT_EXPECT_TRUE(test, system->pieced);
	KUNIT_EXPECT_TRUE(test, data->pieced);
	KUNIT_EXPECT_EQ(test, data->mapped, 3);

	KUNIT_EXPECT_EQ(test, map(test, system, 0), 1 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, map(test, system, TEST_CHUNK - 4096), 2 * TEST_CHUNK - 4096);
	KUNIT_EXPECT_EQ(test, map(test, system, TEST_CHUNK), 3 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, map(test, system, 2 * TEST_CHUNK + 512), 5 * TEST_CHUNK + 512);

	KUNIT_EXPECT_EQ(test, map(test, data, 0), 6 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, map(test, data, TEST_CHUNK - 1), 7 * TEST_CHUNK - 1);
	KUNIT_EXPECT_EQ(test, map(test, data, TEST_CHUNK), 2 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, map(test, data, 2 * TEST_CHUNK - 4096), 3 * TEST_CHUNK - 4096);
	KUNIT_EXPECT_EQ(test, map(test, data, 2 * TEST_CHUNK), 4 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, map(test, data, 3 * TEST_CHUNK - 1), 5 * TEST_CHUNK - 1);
}

/* The last chunk is only half used: the size, not the chunk, ends the map. */
static void lwvm_partial_last_chunk(struct kunit *test)
{
	struct lwvm_fixture *f = test->priv;
	struct apple_sftl_lwvm_part *data = &f->lwvm->parts[0];
	u64 disk = 0;

	header_init(f->header, TEST_MEDIA, 1);
	header_part(f->header, 0, 0x100000, 0x100000 + 2 * TEST_CHUNK + TEST_CHUNK / 2, "Data");
	header_map(f->header, 7, 0, 0);
	header_map(f->header, 1, 0, 1);
	header_map(f->header, 1023, 0, 2);
	header_seal(f->header);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(f->header, TEST_MEDIA, f->lwvm), 0);
	KUNIT_EXPECT_TRUE(test, data->pieced);
	KUNIT_EXPECT_EQ(test, data->nr_chunks, 3);
	KUNIT_EXPECT_EQ(test, map(test, data, TEST_CHUNK + 4096), TEST_CHUNK + 4096);
	KUNIT_EXPECT_EQ(test, map(test, data, 2 * TEST_CHUNK), 1023 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, map(test, data, 2 * TEST_CHUNK + TEST_CHUNK / 2 - 1),
			1023 * TEST_CHUNK + TEST_CHUNK / 2 - 1);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_map(data, 2 * TEST_CHUNK + TEST_CHUNK / 2, &disk),
			-ERANGE);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_map(data, U64_MAX, &disk), -ERANGE);
}

/* A partition the map cannot serve is refused alone; the others stay. */
static void lwvm_broken_partitions(struct kunit *test)
{
	struct lwvm_fixture *f = test->priv;
	struct apple_sftl_lwvm *lwvm = f->lwvm;
	u64 disk = 0;

	header_init(f->header, TEST_MEDIA, 5);
	header_part(f->header, 0, 0, 2 * TEST_CHUNK, "Hole");
	header_part(f->header, 1, 0, 2 * TEST_CHUNK, "Twice");
	header_part(f->header, 2, 0, 1 * TEST_CHUNK, "Beyond");
	header_part(f->header, 3, 4096, 4096, "Empty");
	header_part(f->header, 4, 0, 2 * TEST_CHUNK, "Good");
	header_map(f->header, 10, 0, 1);
	header_map(f->header, 11, 1, 0);
	header_map(f->header, 12, 1, 0);
	header_map(f->header, 13, 1, 1);
	header_map(f->header, 14, 2, 0);
	header_map(f->header, 15, 2, 1);
	header_map(f->header, 21, 4, 0);
	header_map(f->header, 20, 4, 1);
	header_seal(f->header);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(f->header, TEST_MEDIA, lwvm), 0);
	KUNIT_EXPECT_EQ(test, lwvm->parts[0].error, -ENODATA);
	KUNIT_EXPECT_EQ(test, lwvm->parts[1].error, -EEXIST);
	KUNIT_EXPECT_EQ(test, lwvm->parts[2].error, -ERANGE);
	KUNIT_EXPECT_EQ(test, lwvm->parts[3].error, -EINVAL);
	KUNIT_EXPECT_EQ(test, lwvm->parts[4].error, 0);
	KUNIT_EXPECT_FALSE(test, lwvm->parts[0].pieced);
	KUNIT_EXPECT_FALSE(test, lwvm->parts[1].pieced);
	KUNIT_EXPECT_FALSE(test, lwvm->parts[2].pieced);
	KUNIT_EXPECT_FALSE(test, lwvm->parts[3].pieced);
	KUNIT_EXPECT_TRUE(test, lwvm->parts[4].pieced);
	KUNIT_EXPECT_EQ(test, lwvm->parts[1].mapped, 3);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_map(&lwvm->parts[0], TEST_CHUNK, &disk), -ERANGE);
	KUNIT_EXPECT_EQ(test, map(test, &lwvm->parts[4], 0), 21 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, map(test, &lwvm->parts[4], TEST_CHUNK), 20 * TEST_CHUNK);
}

/* Headers and maps that block/partitions/lwvm.c rejects as a whole. */
static void lwvm_bad_tables(struct kunit *test)
{
	struct lwvm_fixture *f = test->priv;
	u8 *h = f->header;

	header_init(h, TEST_MEDIA, 1);
	header_part(h, 0, 0, TEST_CHUNK, "System");
	header_map(h, 1, 0, 0);
	header_seal(h);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA, f->lwvm), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA + TEST_CHUNK, f->lwvm),
			-EBADMSG);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA / 2, f->lwvm), -ENOENT);
	h[100] ^= 1;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA, f->lwvm), -EBADMSG);
	h[0] ^= 1;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA, f->lwvm), -ENOENT);

	header_init(h, TEST_MEDIA, 0);
	header_seal(h);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA, f->lwvm), -EBADMSG);

	/* An owner past the partition count. */
	header_init(h, TEST_MEDIA, 1);
	header_part(h, 0, 0, TEST_CHUNK, "System");
	header_map(h, 1, 0, 0);
	header_map(h, 2, 1, 0);
	header_seal(h);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA, f->lwvm), -EINVAL);

	/* A partition in the header chunk. */
	header_init(h, TEST_MEDIA, 1);
	header_part(h, 0, 0, TEST_CHUNK, "System");
	header_map(h, 0, 0, 0);
	header_seal(h);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA, f->lwvm), -EINVAL);

	/* 16 KiB chunks: only 512 lie on the disk. */
	header_init(h, TEST_MEDIA + 4096, 1);
	header_part(h, 0, 0, 16384, "System");
	header_map(h, 512, 0, 0);
	header_seal(h);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA + 4096, f->lwvm), -EINVAL);
	header_map(h, 512, 0xf, 0x111);
	header_map(h, 511, 0, 0);
	header_seal(h);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA + 4096, f->lwvm), 0);
	KUNIT_EXPECT_EQ(test, f->lwvm->chunks, 512);
	KUNIT_EXPECT_EQ(test, map(test, &f->lwvm->parts[0], 16383), 511 * 16384ULL + 16383);
}

/*
 * Only the scattered partition is listed, from chunk 1 and in order, so the
 * partition parser adds it under its own number, GUID and name; the one it
 * adds to the disk already is cleared. Every view page reads the right
 * disk page.
 */
static void lwvm_view(struct kunit *test)
{
	struct lwvm_fixture *f = test->priv;
	struct apple_sftl_lwvm_view *view = f->view;
	struct apple_sftl_lwvm_part *data = &f->again->parts[1];
	static const u8 empty[0x80];
	u64 disk = 0;

	header_init(f->header, TEST_MEDIA, 2);
	header_part(f->header, 0, 0, 2 * TEST_CHUNK, "System");
	header_part(f->header, 1, 2 * TEST_CHUNK, 5 * TEST_CHUNK + 512, "Data");
	header_map(f->header, 1, 0, 0);
	header_map(f->header, 2, 0, 1);
	header_map(f->header, 9, 1, 0);
	header_map(f->header, 4, 1, 1);
	header_map(f->header, 3, 1, 2);
	header_map(f->header, 700, 1, 3);
	header_seal(f->header);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(f->header, TEST_MEDIA, f->lwvm), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_view(f->header, f->lwvm, view), 1);
	KUNIT_EXPECT_EQ(test, view->media_bytes, TEST_MEDIA);

	/* The partition parser's checks pass, and Data is now in order. */
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(view->header, TEST_MEDIA, f->again), 0);
	KUNIT_EXPECT_EQ(test, f->again->nr_parts, 2);
	KUNIT_EXPECT_EQ(test, f->again->parts[0].error, -EINVAL);
	KUNIT_EXPECT_MEMEQ(test, view->header + 0x200, empty, sizeof(empty));
	KUNIT_EXPECT_EQ(test, data->error, 0);
	KUNIT_EXPECT_FALSE(test, data->pieced);
	KUNIT_EXPECT_STREQ(test, data->name, "Data");
	KUNIT_EXPECT_MEMEQ(test, view->header + 0x280, f->header + 0x280, 0x80);
	KUNIT_EXPECT_EQ(test, data->nr_chunks, 4);
	KUNIT_EXPECT_EQ(test, map(test, data, 0), 1 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, map(test, data, 3 * TEST_CHUNK + 511), 4 * TEST_CHUNK + 511);
	KUNIT_EXPECT_MEMEQ(test, view->header, f->header, 0x2c);

	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view_map(view, 0, &disk),
			APPLE_SFTL_LWVM_PAGE_HEADER);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view_map(view, 4095, &disk),
			APPLE_SFTL_LWVM_PAGE_HEADER);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view_map(view, 4096, &disk),
			APPLE_SFTL_LWVM_PAGE_ZERO);
	KUNIT_EXPECT_EQ(test, view_map(test, view, TEST_CHUNK), 9 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, view_map(test, view, 2 * TEST_CHUNK - 1), 10 * TEST_CHUNK - 1);
	KUNIT_EXPECT_EQ(test, view_map(test, view, 2 * TEST_CHUNK), 4 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, view_map(test, view, 3 * TEST_CHUNK + 4096), 3 * TEST_CHUNK + 4096);
	KUNIT_EXPECT_EQ(test, view_map(test, view, 4 * TEST_CHUNK + 511), 700 * TEST_CHUNK + 511);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view_map(view, 5 * TEST_CHUNK, &disk),
			APPLE_SFTL_LWVM_PAGE_ZERO);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view_map(view, TEST_MEDIA, &disk),
			APPLE_SFTL_LWVM_PAGE_ZERO);
}

/* Nothing scattered, nothing to list; broken partitions are left out too. */
static void lwvm_view_empty(struct kunit *test)
{
	struct lwvm_fixture *f = test->priv;

	header_init(f->header, TEST_MEDIA, 2);
	header_part(f->header, 0, 0, 2 * TEST_CHUNK, "System");
	header_part(f->header, 1, 2 * TEST_CHUNK, 4 * TEST_CHUNK, "Hole");
	header_map(f->header, 1, 0, 0);
	header_map(f->header, 2, 0, 1);
	header_map(f->header, 9, 1, 1);
	header_seal(f->header);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(f->header, TEST_MEDIA, f->lwvm), 0);
	KUNIT_EXPECT_EQ(test, f->lwvm->parts[1].error, -ENODATA);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view(f->header, f->lwvm, f->view), 0);
}

static struct kunit_case lwvm_cases[] = {
	KUNIT_CASE(lwvm_chunk_size),
	KUNIT_CASE(lwvm_contiguous),
	KUNIT_CASE(lwvm_interleaved),
	KUNIT_CASE(lwvm_partial_last_chunk),
	KUNIT_CASE(lwvm_broken_partitions),
	KUNIT_CASE(lwvm_bad_tables),
	KUNIT_CASE(lwvm_view),
	KUNIT_CASE(lwvm_view_empty),
	{}
};

static struct kunit_suite lwvm_suite = {
	.name = "apple-sftl-lwvm",
	.init = lwvm_init,
	.test_cases = lwvm_cases,
};
kunit_test_suite(lwvm_suite);
MODULE_LICENSE("GPL");
