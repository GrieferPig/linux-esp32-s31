// SPDX-License-Identifier: GPL-2.0-only
/*
 * Synthetic LwVM headers: contiguous, interleaved and partial partitions,
 * and the view that lists the scattered ones in order.
 */
#include <kunit/test.h>
#include <linux/bitmap.h>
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

static void header_run(u8 *h, unsigned int owner, unsigned int index,
		       unsigned int disk_chunk, unsigned int count)
{
	while (count--)
		header_map(h, disk_chunk++, owner, index++);
}

/*
 * The 16 GB iPad mini 1 (P105) as iOS 9.3.5 left it after the Linux
 * partition was added: System scattered over six runs, Data in order, and
 * Linux (3) in three runs, partial last chunk included. The view must
 * read the sectors the dm-linear table that booted it named:
 * 0 19529728 @ 8978432, 19529728 163840 @ 30048256, 19693568 532840 @ 30474240.
 */
static void lwvm_p105_16gb(struct kunit *test)
{
	static const u8 linux_guid[16] = {
		0x17, 0x46, 0xa4, 0x6a, 0xff, 0xc1, 0x4a, 0x28,
		0x84, 0x4f, 0x0b, 0x16, 0x8b, 0x79, 0x18, 0x5f,
	};
	const u64 media = 3906250ULL * 4096, chunk = 1ULL << 24;
	struct lwvm_fixture *f = test->priv;
	struct apple_sftl_lwvm_part *linux_part = &f->lwvm->parts[2];
	struct apple_sftl_lwvm_part *in_view = &f->again->parts[2];
	u8 *h = f->header;

	header_init(h, media, 3);
	header_part(h, 0, 0x6000, 0x87bd9000, "System");
	header_part(h, 1, 0x87bd9000, 0x147bd9000, "Data");
	header_part(h, 2, 0x147bd9000, 0x3b1006000, "Linux");
	memcpy(h + 0x200 + 2 * 0x80 + 16, linux_guid, sizeof(linux_guid));
	header_run(h, 0, 0, 1, 81);
	header_run(h, 0, 81, 924, 3);
	header_run(h, 0, 84, 913, 4);
	header_run(h, 0, 88, 870, 43);
	header_run(h, 0, 131, 927, 3);
	header_run(h, 0, 134, 922, 2);
	header_run(h, 1, 0, 82, 192);
	header_run(h, 2, 0, 274, 596);
	header_run(h, 2, 596, 917, 5);
	header_run(h, 2, 601, 930, 17);
	header_seal(h);

	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(h, media, f->lwvm), 0);
	KUNIT_EXPECT_EQ(test, f->lwvm->chunks, 953);
	KUNIT_EXPECT_TRUE(test, f->lwvm->parts[0].pieced);
	KUNIT_EXPECT_EQ(test, f->lwvm->parts[0].nr_chunks, 136);
	KUNIT_EXPECT_FALSE(test, f->lwvm->parts[1].pieced);
	KUNIT_EXPECT_EQ(test, f->lwvm->parts[1].error, 0);
	KUNIT_EXPECT_TRUE(test, linux_part->pieced);
	KUNIT_EXPECT_EQ(test, linux_part->nr_chunks, 618);
	KUNIT_EXPECT_EQ(test, linux_part->end - linux_part->begin, 20226408ULL * 512);
	KUNIT_EXPECT_EQ(test, map(test, linux_part, 0), 8978432ULL * 512);
	KUNIT_EXPECT_EQ(test, map(test, linux_part, 19529728ULL * 512 - 1),
			(8978432ULL + 19529728) * 512 - 1);
	KUNIT_EXPECT_EQ(test, map(test, linux_part, 19529728ULL * 512), 30048256ULL * 512);
	KUNIT_EXPECT_EQ(test, map(test, linux_part, 19693568ULL * 512), 30474240ULL * 512);
	KUNIT_EXPECT_EQ(test, map(test, linux_part, 20226408ULL * 512 - 1),
			(30474240ULL + 532840) * 512 - 1);

	/* System, then Linux from chunk 137: in order, same number and GUID. */
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_view(h, f->lwvm, f->view), 2);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(f->view->header, media, f->again), 0);
	KUNIT_EXPECT_EQ(test, f->again->parts[0].error, 0);
	KUNIT_EXPECT_FALSE(test, f->again->parts[0].pieced);
	KUNIT_EXPECT_EQ(test, f->again->parts[0].chunk[0], 1);
	KUNIT_EXPECT_EQ(test, f->again->parts[1].error, -EINVAL);
	KUNIT_EXPECT_EQ(test, in_view->error, 0);
	KUNIT_EXPECT_FALSE(test, in_view->pieced);
	KUNIT_EXPECT_STREQ(test, in_view->name, "Linux");
	KUNIT_EXPECT_MEMEQ(test, in_view->guid, linux_guid, sizeof(linux_guid));
	KUNIT_EXPECT_EQ(test, in_view->chunk[0], 137);
	KUNIT_EXPECT_EQ(test, view_map(test, f->view, 137 * chunk), 8978432ULL * 512);
	KUNIT_EXPECT_EQ(test, view_map(test, f->view, 137 * chunk + 19529728ULL * 512),
			30048256ULL * 512);
	KUNIT_EXPECT_EQ(test, view_map(test, f->view, 137 * chunk + 19693568ULL * 512 + 4096),
			30474240ULL * 512 + 4096);
	KUNIT_EXPECT_EQ(test, view_map(test, f->view, 137 * chunk + 20226408ULL * 512 - 1),
			(30474240ULL + 532840) * 512 - 1);
	KUNIT_EXPECT_EQ(test, view_map(test, f->view, 89 * chunk), 870 * chunk);
}

static void lwvm_64gb_write_fence(struct kunit *test)
{
	static const u8 type_hfs[16] = {
		0x48, 0x46, 0x53, 0x00, 0x00, 0x00, 0x11, 0xaa,
		0xaa, 0x11, 0x00, 0x30, 0x65, 0x43, 0xec, 0xac,
	};
	static const u8 type_linux[16] = {
		0x0f, 0xc6, 0x3d, 0xaf, 0x84, 0x83, 0x47, 0x72,
		0x8e, 0x79, 0x3d, 0x69, 0xd8, 0x47, 0x7d, 0xe4,
	};
	static const u8 type_xbootldr[16] = {
		0xbc, 0x13, 0xc2, 0xff, 0x59, 0xe6, 0x42, 0x62,
		0xa3, 0x52, 0xb2, 0x75, 0xfd, 0x6f, 0x71, 0x72,
	};
	static const u8 g_sys[16] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
	static const u8 g_dat[16] = { 2, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
	static const u8 g_lin[16] = { 3, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
	static const u8 g_boot[16] = { 4, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
	u64 media = 15625000ULL * 4096ULL;	/* 64 GB iPad3,3 */
	u32 chunks = media >> 26;		/* 953 chunks */
	u8 *primary = kunit_kzalloc(test, APPLE_SFTL_LWVM_HEADER_BYTES, GFP_KERNEL);
	u8 *backup = kunit_kzalloc(test, APPLE_SFTL_LWVM_HEADER_BYTES, GFP_KERNEL);
	struct apple_sftl_lwvm_fence *fence = kunit_kzalloc(test, sizeof(*fence), GFP_KERNEL);
	u32 range_start, range_pages;
	bool writable;
	u32 k;
	int ret;

	KUNIT_ASSERT_NOT_NULL(test, primary);
	KUNIT_ASSERT_NOT_NULL(test, backup);
	KUNIT_ASSERT_NOT_NULL(test, fence);

	/* 1. Stock 64 GB iPad 3 layout: System (chunks 1..44) + pieced Data (chunks 45..946). */
	header_init(primary, media, 2);
	primary[0x10] = 0xa1;	/* non-zero media UUID */
	for (k = 1; k < chunks; k++)
		put_unaligned_le16(0xf111, primary + 0x800 + 2 * k);
	for (k = chunks; k < APPLE_SFTL_LWVM_CHUNKS; k++)
		put_unaligned_le16(0xf3ff, primary + 0x800 + 2 * k);
	header_part(primary, 0, 0x6000, 0x00afdfa000ULL, "System");
	memcpy(primary + 0x200, type_hfs, 16);
	memcpy(primary + 0x210, g_sys, 16);
	header_part(primary, 1, 0x00afdfa000ULL, 0x0ec4006000ULL, "Data");
	memcpy(primary + 0x280, type_hfs, 16);
	memcpy(primary + 0x290, g_dat, 16);
	header_run(primary, 0, 0, 1, 44);
	header_run(primary, 1, 892, 45, 10);
	header_run(primary, 1, 0, 55, 892);
	header_seal(primary);
	memcpy(backup, primary, APPLE_SFTL_LWVM_HEADER_BYTES);

	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_build_fence(primary, backup, media, fence), 0);
	KUNIT_EXPECT_EQ(test, fence->writable_count, 0U);
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(fence, 0));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(fence, 16384));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(fence, 55 * 16384));

	/* 2. Backup mismatch is rejected with -EUCLEAN. */
	backup[0x30] ^= 1;
	ret = apple_sftl_lwvm_build_fence(primary, backup, media, fence);
	KUNIT_EXPECT_EQ(test, ret, -EUCLEAN);
	backup[0x30] ^= 1;

	/* 3. The current P105 split, synthesized from its descriptor and map. */
	header_init(primary, media, 4);
	primary[0x10] = 0xa1;
	for (k = 1; k < chunks; k++)
		put_unaligned_le16(0xf111, primary + 0x800 + 2 * k);
	for (k = chunks; k < APPLE_SFTL_LWVM_CHUNKS; k++)
		put_unaligned_le16(0xf3ff, primary + 0x800 + 2 * k);
	header_part(primary, 0, 24576, 2716184576ULL, "System");
	memcpy(primary + 0x200, type_hfs, 16);
	memcpy(primary + 0x210, g_sys, 16);
	header_part(primary, 1, 2716184576ULL, 45665857536ULL, "Data");
	memcpy(primary + 0x280, type_hfs, 16);
	memcpy(primary + 0x290, g_dat, 16);
	header_part(primary, 2, 45665857536ULL, 62881030144ULL, "Linux");
	memcpy(primary + 0x300, type_linux, 16);
	memcpy(primary + 0x310, g_lin, 16);
	header_part(primary, 3, 62881030144ULL, 63417901056ULL,
		    "Linux Boot");
	memcpy(primary + 0x380, type_xbootldr, 16);
	memcpy(primary + 0x390, g_boot, 16);
	header_run(primary, 0, 0, 1, 41);
	header_run(primary, 1, 0, 42, 640);
	header_run(primary, 2, 0, 682, 257);
	header_run(primary, 3, 0, 939, 8);
	header_seal(primary);
	memcpy(backup, primary, APPLE_SFTL_LWVM_HEADER_BYTES);

	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_build_fence(primary, backup, media, fence), 0);
	KUNIT_EXPECT_EQ(test, fence->writable_count, 265U);
	KUNIT_EXPECT_EQ(test, fence->nr_parts, (u8)2);
	KUNIT_EXPECT_EQ(test, fence->owner[681], (u8)0);
	KUNIT_EXPECT_EQ(test, fence->owner[682], (u8)1);
	KUNIT_EXPECT_EQ(test, fence->owner[938], (u8)1);
	KUNIT_EXPECT_EQ(test, fence->part[0].last_chunk, (u16)938);
	KUNIT_EXPECT_EQ(test, fence->part[0].last_pages, 4202923U - 256U * 16384U);
	KUNIT_EXPECT_EQ(test, fence->owner[939], (u8)2);
	KUNIT_EXPECT_EQ(test, fence->part[1].last_chunk, (u16)946);
	KUNIT_EXPECT_EQ(test, fence->part[1].last_pages, 16384U);
	/* The header, System, Data, and unowned tail stay read-only. */
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(fence, 0));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(fence, 16383));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(fence, 16384));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(fence, 681 * 16384 + 16383));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(fence, 947 * 16384));
	/* The two mapped Linux partitions are writable. */
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_lba_writable(fence, 682 * 16384));
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_lba_writable(fence, 938 * 16384 + 8618));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(fence, 938 * 16384 + 8619));
	writable = apple_sftl_lwvm_range_writable(fence, 682 * 16384, 4202923);
	KUNIT_EXPECT_TRUE(test, writable);
	writable = apple_sftl_lwvm_range_writable(fence, 938 * 16384 + 8618, 1);
	KUNIT_EXPECT_TRUE(test, writable);
	writable = apple_sftl_lwvm_range_writable(fence, 938 * 16384 + 8618, 2);
	KUNIT_EXPECT_FALSE(test, writable);
	range_start = 938 * 16384 + 8618;
	range_pages = 939 * 16384 - range_start + 1;
	writable = apple_sftl_lwvm_range_writable(fence, range_start, range_pages);
	KUNIT_EXPECT_FALSE(test, writable);
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_lba_writable(fence, 939 * 16384));
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_lba_writable(fence, 946 * 16384 + 16383));
	writable = apple_sftl_lwvm_range_writable(fence, 939 * 16384, 131072);
	KUNIT_EXPECT_TRUE(test, writable);
	writable = apple_sftl_lwvm_range_writable(fence, 946 * 16384 + 16383, 2);
	KUNIT_EXPECT_FALSE(test, writable);
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_range_writable(fence, 939 * 16384, 0));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_range_writable(fence, U32_MAX, 2));

	/* 4. A descriptor ending beyond the exported medium is rejected. */
	put_unaligned_le64(media + 4096, primary + 0x380 + 40);
	header_seal(primary);
	memcpy(backup, primary, APPLE_SFTL_LWVM_HEADER_BYTES);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_build_fence(primary, backup, media, fence), -EINVAL);
}

/*
 * What the block frontend needs when an install system writes the table:
 * a header page is taken only if it is a sound header of this medium, the
 * chunks a header gave iOS are remembered, and a later header that gives
 * Linux one of them does not open it.
 */
static void lwvm_fence_table_update(struct kunit *test)
{
	static const u8 type_hfs[16] = {
		0x48, 0x46, 0x53, 0x00, 0x00, 0x00, 0x11, 0xaa,
		0xaa, 0x11, 0x00, 0x30, 0x65, 0x43, 0xec, 0xac,
	};
	static const u8 type_linux[16] = {
		0x0f, 0xc6, 0x3d, 0xaf, 0x84, 0x83, 0x47, 0x72,
		0x8e, 0x79, 0x3d, 0x69, 0xd8, 0x47, 0x7d, 0xe4,
	};
	u64 media = 15625000ULL * 4096ULL;
	u32 chunks = media >> 26, k;
	u8 *h = kunit_kzalloc(test, APPLE_SFTL_LWVM_HEADER_BYTES, GFP_KERNEL);
	unsigned long *foreign = kunit_kzalloc(test,
			BITS_TO_LONGS(APPLE_SFTL_LWVM_CHUNKS) * sizeof(long), GFP_KERNEL);
	struct apple_sftl_lwvm_fence *fence = kunit_kzalloc(test, sizeof(*fence), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, h);
	KUNIT_ASSERT_NOT_NULL(test, foreign);
	KUNIT_ASSERT_NOT_NULL(test, fence);

	/* After iOS shrank itself: System 1..41, Data 42..681, the rest free. */
	header_init(h, media, 2);
	h[0x10] = 0xa1;
	for (k = chunks; k < APPLE_SFTL_LWVM_CHUNKS; k++)
		put_unaligned_le16(0xf3ff, h + 0x800 + 2 * k);
	header_part(h, 0, 24576, 2716184576ULL, "System");
	memcpy(h + 0x200, type_hfs, 16);
	header_part(h, 1, 2716184576ULL, 45665857536ULL, "Data");
	memcpy(h + 0x280, type_hfs, 16);
	header_run(h, 0, 0, 1, 41);
	header_run(h, 1, 0, 42, 640);
	header_seal(h);
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_header_sound(h, media));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_header_sound(h, media + 4096));
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_foreign_chunks(h, media, foreign), 0);
	KUNIT_EXPECT_EQ(test, bitmap_weight(foreign, APPLE_SFTL_LWVM_CHUNKS), 681U);
	KUNIT_EXPECT_FALSE(test, test_bit(0, foreign));
	KUNIT_EXPECT_TRUE(test, test_bit(1, foreign));
	KUNIT_EXPECT_TRUE(test, test_bit(681, foreign));
	KUNIT_EXPECT_FALSE(test, test_bit(682, foreign));
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_build_fence(h, h, media, fence), 0);
	KUNIT_EXPECT_EQ(test, fence->writable_count, 0U);
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_fence_spares(fence, foreign));

	/* The install system adds Linux over the free chunks: it opens. */
	put_unaligned_le32(3, h + 0x28);
	header_part(h, 2, 45665857536ULL, 62881030144ULL, "Linux");
	memcpy(h + 0x300, type_linux, 16);
	header_run(h, 2, 0, 682, 257);
	header_seal(h);
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_header_sound(h, media));
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_build_fence(h, h, media, fence), 0);
	KUNIT_EXPECT_EQ(test, fence->writable_count, 257U);
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_fence_spares(fence, foreign));
	/* Reading the new header marks nothing more: Linux is not foreign. */
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_foreign_chunks(h, media, foreign), 0);
	KUNIT_EXPECT_EQ(test, bitmap_weight(foreign, APPLE_SFTL_LWVM_CHUNKS), 681U);

	/*
	 * A wrong header: Data cut to 600 chunks and Linux moved down over
	 * its last 40. It is a valid table, and it stays closed.
	 */
	header_part(h, 1, 2716184576ULL, 2716184576ULL + (600ULL << 26), "Data");
	memcpy(h + 0x280, type_hfs, 16);
	header_part(h, 2, 2716184576ULL + (600ULL << 26),
		    2716184576ULL + (897ULL << 26), "Linux");
	memcpy(h + 0x300, type_linux, 16);
	header_run(h, 2, 0, 642, 297);
	header_seal(h);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_build_fence(h, h, media, fence), 0);
	KUNIT_EXPECT_EQ(test, fence->writable_count, 297U);
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_fence_spares(fence, foreign));

	/* A damaged page is not a header and marks nothing. */
	h[0x900] ^= 1;
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_header_sound(h, media));
	bitmap_zero(foreign, APPLE_SFTL_LWVM_CHUNKS);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_foreign_chunks(h, media, foreign), -EBADMSG);
	KUNIT_EXPECT_TRUE(test, bitmap_empty(foreign, APPLE_SFTL_LWVM_CHUNKS));
}

/*
 * The 16 GB iPad mini 1 as iOS 9 left it (see lwvm_p105_16gb), with
 * Linux scattered over three runs: every one of Linux's chunks is
 * writable, up to its end and in no other chunk, System's and Data's
 * stay read-only, and a write through the view lands in Linux's chunks in
 * the partition's order, also across two chunks that lie apart.
 */
static void lwvm_scattered_write_fence(struct kunit *test)
{
	static const u8 type_hfs[16] = {
		0x48, 0x46, 0x53, 0x00, 0x00, 0x00, 0x11, 0xaa,
		0xaa, 0x11, 0x00, 0x30, 0x65, 0x43, 0xec, 0xac,
	};
	static const u8 type_linux[16] = {
		0x0f, 0xc6, 0x3d, 0xaf, 0x84, 0x83, 0x47, 0x72,
		0x8e, 0x79, 0x3d, 0x69, 0xd8, 0x47, 0x7d, 0xe4,
	};
	const u64 media = 3906250ULL * 4096;
	const u32 per = 4096;	/* pages per 16 MiB chunk */
	/* Linux in the view: from chunk 137, after System's 136. */
	const u32 base = 137 * per, linux_pages = 20226408 / 8;
	struct lwvm_fixture *f = test->priv;
	struct apple_sftl_lwvm_fence *fence = kunit_kzalloc(test, sizeof(*fence), GFP_KERNEL);
	unsigned long *foreign = kunit_kzalloc(test,
			BITS_TO_LONGS(APPLE_SFTL_LWVM_CHUNKS) * sizeof(long), GFP_KERNEL);
	u32 disk = 0, page, n, k;
	u8 *h = f->header;

	KUNIT_ASSERT_NOT_NULL(test, fence);
	KUNIT_ASSERT_NOT_NULL(test, foreign);
	header_init(h, media, 3);
	h[0x10] = 0xa1;
	for (k = 953; k < APPLE_SFTL_LWVM_CHUNKS; k++)
		put_unaligned_le16(0xf3ff, h + 0x800 + 2 * k);
	header_part(h, 0, 0x6000, 0x87bd9000, "System");
	memcpy(h + 0x200, type_hfs, 16);
	header_part(h, 1, 0x87bd9000, 0x147bd9000, "Data");
	memcpy(h + 0x280, type_hfs, 16);
	header_part(h, 2, 0x147bd9000, 0x3b1006000, "Linux");
	memcpy(h + 0x300, type_linux, 16);
	header_run(h, 0, 0, 1, 81);
	header_run(h, 0, 81, 924, 3);
	header_run(h, 0, 84, 913, 4);
	header_run(h, 0, 88, 870, 43);
	header_run(h, 0, 131, 927, 3);
	header_run(h, 0, 134, 922, 2);
	header_run(h, 1, 0, 82, 192);
	header_run(h, 2, 0, 274, 596);
	header_run(h, 2, 596, 917, 5);
	header_run(h, 2, 601, 930, 17);
	header_seal(h);

	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_build_fence(h, h, media, fence), 0);
	KUNIT_EXPECT_EQ(test, fence->nr_parts, (u8)1);
	KUNIT_EXPECT_EQ(test, fence->writable_count, 618U);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_foreign_chunks(h, media, foreign), 0);
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_fence_spares(fence, foreign));

	/* Each run of Linux is writable to its last page, the gaps are not. */
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(fence, 273 * per + per - 1));
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_range_writable(fence, 274 * per, 596 * per));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_range_writable(fence, 274 * per, 596 * per + 1));
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_range_writable(fence, 917 * per, 5 * per));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(fence, 922 * per));	/* System */
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(fence, 916 * per + per - 1));
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_lba_writable(fence, 930 * per));
	/* The third run, 532840 sectors, ends 1069 pages into its last chunk. */
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_lba_writable(fence, 946 * per + 1068));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(fence, 946 * per + 1069));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_range_writable(fence, 946 * per + 1068, 2));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(fence, 947 * per));
	/* A range over Linux's last chunk and past its end into a free one. */
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_range_writable(fence, 946 * per, per + 1));
	/* Data and the header chunk. */
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(fence, 82 * per));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(fence, 1));

	/* Through the view: in order, run by run. */
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(h, media, f->lwvm), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_view(h, f->lwvm, f->view), 2);
	n = apple_sftl_lwvm_view_run(f->view, base, linux_pages, &disk);
	KUNIT_EXPECT_EQ(test, n, 596 * per);
	KUNIT_EXPECT_EQ(test, disk, 274 * per);
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_range_writable(fence, disk, n));
	/* Two pages over the end of the first run: two runs, chunks apart. */
	page = base + 596 * per - 1;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view_run(f->view, page, 2, &disk), 1U);
	KUNIT_EXPECT_EQ(test, disk, 870 * per - 1);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view_run(f->view, page + 1, 1, &disk), 1U);
	KUNIT_EXPECT_EQ(test, disk, 917 * per);
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_lba_writable(fence, 870 * per - 1));
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_lba_writable(fence, 917 * per));
	/* Every page of Linux maps into one of its own chunks, in order. */
	for (page = base; page < base + linux_pages; page += n) {
		u64 expect;

		n = apple_sftl_lwvm_view_run(f->view, page, base + linux_pages - page, &disk);
		KUNIT_ASSERT_GT(test, n, 0U);
		KUNIT_ASSERT_TRUE(test, apple_sftl_lwvm_range_writable(fence, disk, n));
		KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_map(&f->lwvm->parts[2],
							  (u64)(page - base) << 12, &expect), 0);
		KUNIT_EXPECT_EQ(test, (u64)disk << 12, expect);
	}
	KUNIT_EXPECT_EQ(test, page, base + linux_pages);
	/* The padding of Linux's last chunk maps, and the fence refuses it. */
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view_run(f->view, page, 1, &disk), 1U);
	KUNIT_EXPECT_EQ(test, disk, 946 * per + 1069);
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(fence, disk));
	/* The view's header and what lies past the listed partitions are no data. */
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view_run(f->view, 0, 1, &disk), 0U);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view_run(f->view, 1, 1, &disk), 0U);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view_run(f->view, (137 + 618) * per, 1, &disk), 0U);
	/* System, in the view too, is iOS's: listed, mapped, never writable. */
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view_run(f->view, per, 1, &disk), 1U);
	KUNIT_EXPECT_EQ(test, disk, per);
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(fence, disk));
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
	KUNIT_CASE(lwvm_p105_16gb),
	KUNIT_CASE(lwvm_64gb_write_fence),
	KUNIT_CASE(lwvm_fence_table_update),
	KUNIT_CASE(lwvm_scattered_write_fence),
	{}
};

static struct kunit_suite lwvm_suite = {
	.name = "apple-sftl-lwvm",
	.init = lwvm_init,
	.test_cases = lwvm_cases,
};
kunit_test_suite(lwvm_suite);
MODULE_LICENSE("GPL");
