// SPDX-License-Identifier: GPL-2.0-only
/* Synthetic VFL/SFTL medium. No firmware or captured device bytes. */
#include <kunit/test.h>
#include <linux/blkdev.h>
#include <linux/crc32.h>
#include <linux/errno.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/mtd/apple-ppn.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>

#include "apple-sftl.h"
#include "apple-sftl-lwvm.h"
#include "apple-sftl-provider.h"
#include "apple-sftl-reclaim.h"
#include "apple-sftl-test-fixture.h"
#include "apple-sftl-vfl.h"

#define TEST_LOGICAL_PAGES 15625016U
#define TEST_DISK_PAGES 15625000U
#define TEST_STRIDE 8192U
#define TEST_CHECKPOINT 101ULL
#define TEST_CLOSED_FIRST 102ULL
#define TEST_CLOSED_CHUNKS 1020U
#define TEST_OPEN_FIRST (TEST_CLOSED_FIRST + TEST_CLOSED_CHUNKS)
#define TEST_APPEND_BASE 2000U
#define TEST_NATIVE_ACTIVE 8U
#define TEST_NATIVE_SPARE 9U
#define TEST_NATIVE_SLOT 5U
#define TEST_PAD 0xffff0000U
#define TEST_TRIM 0xffff0001U
#define TEST_LWVM_COPY 16383U
#define TEST_LINUX_LBA 16384U

enum sftl_fault {
	SFTL_NO_FAULT,
	SFTL_CHECKPOINT_COPY,
	SFTL_LANE_COPY,
	SFTL_BOOTSTRAP_DUPLICATE,
	SFTL_INCOMPLETE_CONTEXT,
	SFTL_JOURNAL_GAP,
	SFTL_JOURNAL_DUPLICATE,
	SFTL_BAD_FOOTER,
	SFTL_READ_FAILURE,
	SFTL_REFRESH,
	SFTL_TRIM,
	SFTL_ALLOCATION_FLOOR,
	SFTL_INACTIVE_ADDRESS,
	SFTL_OPEN_HOLE,
	SFTL_UNKNOWN_STATUS,
	SFTL_TORN_FOOTER,
	SFTL_RUNTIME_FAILURE,
	SFTL_CLOSED_TRIM_FLAG0,
	SFTL_CLOSED_TRIM_FLAG1,
};

enum sftl_test_commit {
	SFTL_COMMIT_OK,
	SFTL_COMMIT_IO_ERROR,
	SFTL_COMMIT_BAD_READBACK,
	SFTL_COMMIT_UNPUBLISHED,
};

struct sftl_test_page {
	u8 data[APPLE_PPN_PAGE_SIZE];
	u8 oob[APPLE_PPN_OOB_SIZE];
};

struct sftl_fixture {
	struct kunit *test;
	struct apple_ppn provider;
	struct apple_ppn_ops ops;
	enum sftl_fault fault;
	unsigned int reads;
	bool rotating_vfl, vfl_table_changed, vfl_bad_age, vfl_stale_ref, vfl_age_collision;
	unsigned int vfl_cut, vfl_target;
	bool vfl_mount, slc_erased[8];
	unsigned int slc_mutations, slc_fail;
	struct sftl_test_page *slc[4][18];
	u16 vfl_tail_marker;
	unsigned int programs;
	unsigned int fail_program;
	unsigned int fail_from;		/* every program from this one fails */
	unsigned int tear_program;
	unsigned int program_outside;
	bool uncertain_program;
	unsigned int append_candidates;
	unsigned int erases;
	bool fail_erase;
	unsigned int erase_pages;
	bool checkpoint_slot, show_staged, checkpoint_published;
	bool fail_reserve_once;
	unsigned int corrupt_stage_readback, corrupt_program_readback;
	unsigned int native_erase_cut, native_policy_calls;
	unsigned int stats_calls, fail_stats_id;
	bool short_stats, base_read_back, corrupt_stats_readback, native_group;
	bool lwvm_header;
	char lwvm_second;	/* see sftl_test_lwvm_header_as() */
	struct apple_sftl_provider_stats *event_stats;
	u32 native_reservations[2];
	int native_reserve_error;
	unsigned int finish_calls;
	int finish_error;
	unsigned int retired_prepares, retired_finishes;
	int retired_prepare_error, retired_finish_error;
	u16 erased_context_lanes;
	bool loaded_before_retirement, loaded_after_retirement;
	int native_policy_error;
	bool drop_context_role, keep_donor_role, duplicate_stream, change_old_context;
	unsigned int installs, recovery_reads;
	enum sftl_test_commit commit;
	bool dirty_candidate;
	bool vfl_candidate;
	bool split_live;
	bool full_lanes;
	bool remnant_lanes, unread_remnant, unknown_candidate;
	u16 program_lanes;
	u64 sequence_bias, checkpoint_bias;
	struct sftl_test_page **written[7];
	struct apple_sftl_checkpoint *checkpoint;
};

static void sftl_test_meta(u8 *meta, u8 kind, u8 flags, u64 seq, u32 key)
{
	unsigned int i;

	meta[0] = kind;
	meta[1] = flags;
	for (i = 0; i < 6; i++)
		meta[2 + i] = seq >> (8 * i);
	put_unaligned_le32(key, meta + 8);
	put_unaligned_le32(seq >> 16, meta + 12);
}

/*
 * An LwVM header of the test disk. Linux owns the first linux_pages pages
 * of chunk 1. second adds a one-page partition in chunk 2: 'h' an HFS+ one
 * (iOS's), 'l' a second Linux one, 0 none.
 */
static void sftl_test_lwvm_header_as(u8 *header, u32 linux_pages, char second)
{
	static const u8 signature[16] = {
		0x6a, 0x90, 0x88, 0xcf, 0x8a, 0xfd, 0x63, 0x0a,
		0xe3, 0x51, 0xe2, 0x48, 0x87, 0xe0, 0xb9, 0x8b,
	};
	static const u8 type_linux[16] = {
		0x0f, 0xc6, 0x3d, 0xaf, 0x84, 0x83, 0x47, 0x72,
		0x8e, 0x79, 0x3d, 0x69, 0xd8, 0x47, 0x7d, 0xe4,
	};
	static const u8 type_hfs[16] = {
		0x48, 0x46, 0x53, 0x00, 0x00, 0x00, 0x11, 0xaa,
		0xaa, 0x11, 0x00, 0x30, 0x65, 0x43, 0xec, 0xac,
	};
	u64 media = (u64)TEST_DISK_PAGES * APPLE_SFTL_CHUNK;
	u64 linux_end = (u64)(1 + linux_pages) * APPLE_SFTL_LWVM_HEADER_BYTES;
	u8 *part = header + 0x200;
	u32 chunks = media >> 26;
	u32 k;

	memset(header, 0, APPLE_SFTL_LWVM_HEADER_BYTES);
	memcpy(header, signature, sizeof(signature));
	header[0x10] = 1;
	put_unaligned_le64(media, header + 0x20);
	put_unaligned_le32(second ? 2 : 1, header + 0x28);
	put_unaligned_le16(0xf000, header + 0x800);
	for (k = 1; k < chunks; k++)
		put_unaligned_le16(0xf111, header + 0x800 + 2 * k);
	for (; k < APPLE_SFTL_LWVM_CHUNKS; k++)
		put_unaligned_le16(0xf3ff, header + 0x800 + 2 * k);
	memcpy(part, type_linux, sizeof(type_linux));
	memset(part + 16, 0x42, 16);
	put_unaligned_le64(APPLE_SFTL_LWVM_HEADER_BYTES, part + 32);
	put_unaligned_le64(linux_end, part + 40);
	put_unaligned_le16(0, header + 0x800 + 2);
	if (second) {
		part += 0x80;
		memcpy(part, second == 'h' ? type_hfs : type_linux, 16);
		memset(part + 16, 0x43, 16);
		put_unaligned_le64(linux_end, part + 32);
		put_unaligned_le64(linux_end + APPLE_SFTL_LWVM_HEADER_BYTES, part + 40);
		put_unaligned_le16(0x1000, header + 0x800 + 4);
	}
	put_unaligned_le32(~crc32_le(~0, header, APPLE_SFTL_LWVM_HEADER_BYTES),
			   header + 0x2c);
}

/*
 * Linux scattered: its first chunk stored in disk chunk 3, its second,
 * two pages long, in disk chunk 1, and iOS's one-page HFS+ partition in
 * chunk 2 between them. linux_pages is Linux's size past its first chunk.
 */
static void sftl_test_lwvm_scattered(u8 *header, u32 linux_pages)
{
	sftl_test_lwvm_header_as(header, TEST_LINUX_LBA + linux_pages, 'h');
	put_unaligned_le16(0x0001, header + 0x800 + 2);
	put_unaligned_le16(0x0000, header + 0x800 + 6);
	put_unaligned_le32(0, header + 0x2c);
	put_unaligned_le32(~crc32_le(~0, header, APPLE_SFTL_LWVM_HEADER_BYTES),
			   header + 0x2c);
}

static void sftl_test_lwvm_header(u8 *header, char second)
{
	if (second == 's')
		sftl_test_lwvm_scattered(header, 2);
	else
		sftl_test_lwvm_header_as(header, 1, second);
}

static void sftl_test_members(struct sftl_fixture *f, u8 *data)
{
	unsigned int i;

	for (i = 0; i < 8; i++) {
		put_unaligned_le16(2087, data + 0x100 + i * 4);
		data[0x102 + i * 4] = i;
		data[0x103 + i * 4] = 0;
	}
	if (f->fault == SFTL_BOOTSTRAP_DUPLICATE)
		data[0x106] = 0;
	if (f->vfl_candidate)
		put_unaligned_le16(2056, data + 0x100);
}

static int sftl_test_context(struct sftl_fixture *f, unsigned int lane,
			     unsigned int page, u8 *data, u8 *oob, u8 *status)
{
	unsigned int i, group = lane / 4, step = page * 4 + lane % 4;
	bool target = f->rotating_vfl && group == f->vfl_target;
	u32 origin = f->rotating_vfl ? (target ? 0xfffffe00 : 0xffffff00) :
				      (group ? 0xffffff00 : 0xfffffe00);
	u16 ref_group = target && !page ? 1 - group : group;

	if (target && f->vfl_age_collision)
		origin = 0xffffff00;
	if (lane >= 8 || (target && step >= f->vfl_cut))
		return 0;
	if (f->vfl_mount && f->slc_erased[lane]) {
		struct sftl_test_page *row = lane >= 4 && page < 18 ? f->slc[lane - 4][page] : NULL;

		if (row) {
			memcpy(data, row->data, APPLE_PPN_PAGE_SIZE);
			memcpy(oob, row->oob, APPLE_PPN_OOB_SIZE);
			*status = 0x40;
		}
		return 0;
	}
	if (!page || page == 17 || (f->vfl_mount && !group && page > 17)) {
		memset(data, 0, 16384);
		put_unaligned_le16(16, data + 10);
		put_unaligned_le16(2086, data + 12);
		put_unaligned_le16(2086, data + 14);
		sftl_test_members(f, data);
		for (i = 0; i < 16; i++)
			put_unaligned_le16((ref_group << 15) | (i + 1), data + 0x200 + i * 32);
		memset(oob, 0, 16);
		oob[0] = 0x20;
		oob[1] = 0xff;
		oob[2] = 0xff;
		oob[3] = 0;
		put_unaligned_le32(origin - page, oob + 4);
		if (f->vfl_stale_ref && target && !page)
			put_unaligned_le16((f->vfl_target << 15) | 1, data + 0x200);
		if (f->fault == SFTL_CHECKPOINT_COPY && lane == 1 && page == 17)
			data[0] ^= 1;
		*status = 0x40;
	} else if (page <= 16) {
		/* Lane tables occupy pages 1..16 in each of four replicas. */
		if (page <= 2)
			for (i = 1; i <= 4; i++)
				put_unaligned_le16(0, data + i * 2);
		/* Initially blank append candidates, single-lane by default. */
		if (page == 1)
			for (i = 5; i < 5 + f->append_candidates; i++)
				put_unaligned_le16(0, data + i * 2);
		if (page == 1 && f->checkpoint_slot)
			put_unaligned_le16(0, data + 7 * 2);
		if (page == 1 && f->native_group) {
			put_unaligned_le16(0, data + TEST_NATIVE_ACTIVE * 2);
			put_unaligned_le16(0, data + TEST_NATIVE_SPARE * 2);
		}
		if (page == 2 && f->remnant_lanes)
			put_unaligned_le16(0, data + TEST_NATIVE_SPARE * 2);
		if (page == 1 && f->unknown_candidate) {
			put_unaligned_le16(1, data + 6 * 2);
			put_unaligned_le16(0, data + 2057 * 2);
		}
		if (f->full_lanes)
			put_unaligned_le16(0, data + 5 * 2);
		if (page == 1 && f->vfl_candidate) {
			put_unaligned_le16(0, data + 2056 * 2);
			put_unaligned_le16(0, data + 2057 * 2);
		}
		memset(oob, 0, 16);
		oob[0] = 0x20;
		oob[1] = page - 1;
		put_unaligned_le32(origin - page + (target && f->vfl_bad_age), oob + 4);
		if (target && f->vfl_tail_marker && page == 1)
			put_unaligned_le16(f->vfl_tail_marker, data + 2 * 2086);
		if (target && f->vfl_table_changed && page == 1)
			put_unaligned_le16(0x8000, data + 2);
		oob[2] = 0;
		oob[3] = 0;
		if (f->fault == SFTL_LANE_COPY && lane == 1 && page == 1)
			put_unaligned_le16(0x8000, data + 2);
		*status = 0x40;
	}
	return 0;
}

static void sftl_test_checkpoint(struct sftl_fixture *f, u8 *data, u8 *oob)
{
	u8 *ranges = data + 4096;
	u32 address = 4 * TEST_STRIDE;

	memset(data, 0xff, 16384);
	memset(data, 0, 4096);
	put_unaligned_le32(1, data);
	put_unaligned_le32(1, data + 4);
	if (f->checkpoint_slot) {
		put_unaligned_le32(2, data);
		put_unaligned_le32(7, data + 8);
	}
	sftl_test_meta(oob, 0x1f, 1, 100 + f->sequence_bias + f->checkpoint_bias, 0);
	if (f->fault == SFTL_INCOMPLETE_CONTEXT)
		return;
	if (f->fault == SFTL_INACTIVE_ADDRESS)
		address += 1024;
	put_unaligned_le32(0, ranges);
	put_unaligned_le32(0xfffffff0, ranges + 4);
	put_unaligned_le32(address, ranges + 8);
	put_unaligned_le32(1, ranges + 12);
	if (f->lwvm_header) {
		put_unaligned_le32(0x1ffffff, ranges + 16);
		put_unaligned_le32(TEST_LWVM_COPY - 1, ranges + 20);
		put_unaligned_le32(address + 4, ranges + 24);
		put_unaligned_le32(1, ranges + 28);
		put_unaligned_le32(0x1ffffff, ranges + 32);
		put_unaligned_le32(TEST_LOGICAL_PAGES - TEST_LWVM_COPY - 1, ranges + 36);
	} else if (f->split_live) {
		put_unaligned_le32(0x1ffffff, ranges + 16);
		put_unaligned_le32(TEST_APPEND_BASE - 1, ranges + 20);
		put_unaligned_le32(address + 1, ranges + 24);
		put_unaligned_le32(1, ranges + 28);
		put_unaligned_le32(0x1ffffff, ranges + 32);
		put_unaligned_le32(TEST_LOGICAL_PAGES - TEST_APPEND_BASE - 1, ranges + 36);
	} else {
		put_unaligned_le32(0x1ffffff, ranges + 16);
		put_unaligned_le32(TEST_LOGICAL_PAGES - 1, ranges + 20);
	}
	sftl_test_meta(oob + 16, 0x1f, 4,
		       TEST_CHECKPOINT + f->sequence_bias + f->checkpoint_bias, 0);
}

static void sftl_test_open(struct sftl_fixture *f, u8 *data, u8 *oob)
{
	u64 first = TEST_OPEN_FIRST + f->sequence_bias;
	unsigned int i;

	if (f->fault == SFTL_JOURNAL_GAP)
		first++;
	if (f->fault == SFTL_JOURNAL_DUPLICATE)
		first--;
	for (i = 0; i < 4; i++) {
		memset(data + i * 4096, 'D' + i, 4096);
		sftl_test_meta(oob + i * 16, 1, 0, first + i, 2);
	}
	if (f->fault == SFTL_TRIM) {
		memset(data, 0, 4096);
		put_unaligned_le32(1, data);
		put_unaligned_le32((TEST_CLOSED_FIRST + f->sequence_bias) >> 16, data + 4);
		put_unaligned_le32(1, data + 8);
		sftl_test_meta(oob, 2, 0, first, 0xffff0001);
	}
}

static void sftl_test_closed(struct sftl_fixture *f, unsigned int position,
			     u8 *data, u8 *oob)
{
	unsigned int i;

	if (position < 255) {
		for (i = 0; i < 4; i++) {
			u32 slot = position * 4 + i;

			memset(data + i * 4096, (slot + 1) & 0xff, 4096);
			sftl_test_meta(oob + i * 16, 1, 0,
				       TEST_CLOSED_FIRST + f->sequence_bias + slot, slot + 1);
			if (slot == TEST_CLOSED_CHUNKS - 1 &&
			    (f->fault == SFTL_CLOSED_TRIM_FLAG0 ||
			     f->fault == SFTL_CLOSED_TRIM_FLAG1)) {
				/* The last record is a TRIM of LBA 1 (the summary says so). */
				memset(data + i * 4096, 0, 4096);
				put_unaligned_le32(1, data + i * 4096);
				put_unaligned_le32(TEST_CLOSED_FIRST >> 16, data + i * 4096 + 4);
				put_unaligned_le32(1, data + i * 4096 + 8);
				sftl_test_meta(oob + i * 16, 2,
					       f->fault == SFTL_CLOSED_TRIM_FLAG1,
					       TEST_CLOSED_FIRST + f->sequence_bias + slot,
					       0xffff0001);
			}
		}
	} else {
		u32 span = TEST_CLOSED_CHUNKS;

		memset(data, 0, 16384);
		put_unaligned_le32(0, data);
		put_unaligned_le32((TEST_CLOSED_FIRST + f->sequence_bias) >> 16, data + 4);
		put_unaligned_le32(1, data + 8);
		put_unaligned_le32(TEST_CLOSED_CHUNKS, data + 12);
		if (f->fault == SFTL_CLOSED_TRIM_FLAG0 || f->fault == SFTL_CLOSED_TRIM_FLAG1) {
			put_unaligned_le32(TEST_CLOSED_CHUNKS - 1, data + 12);
			put_unaligned_le32(TEST_CLOSED_CHUNKS - 1, data + 16);
			put_unaligned_le32((TEST_CLOSED_FIRST + f->sequence_bias) >> 16, data + 20);
			put_unaligned_le32(0xffff0001, data + 24);
			put_unaligned_le32(1, data + 28);
		}
		if (f->fault == SFTL_ALLOCATION_FLOOR)
			span += 8;
		sftl_test_meta(oob, 0x1c, 8, TEST_CLOSED_FIRST + f->sequence_bias, span);
		put_unaligned_le16(f->fault == SFTL_BAD_FOOTER ? 2 : 4, oob + 12);
		put_unaligned_le16(0xffff, oob + 14);
		for (i = 1; i < 4; i++)
			memcpy(oob + i * 16, oob, 16);
		if (f->fault == SFTL_TORN_FOOTER)
			oob[63] ^= 1;
	}
}

static int sftl_test_candidate_slot(unsigned int block)
{
	if (block >= 5 && block <= 7)
		return block - 5;
	if (block == 2056 || block == 2057)
		return block - 2053;
	if (block == TEST_NATIVE_ACTIVE || block == TEST_NATIVE_SPARE)
		return TEST_NATIVE_SLOT + block - TEST_NATIVE_ACTIVE;
	return -1;
}

static struct sftl_test_page *sftl_test_written(struct sftl_fixture *f,
						unsigned int slot, unsigned int lane,
						unsigned int page)
{
	if (!f->written[slot])
		return NULL;
	return f->written[slot][lane * 128 + page];
}

static int sftl_test_read_page(void *priv, unsigned int bus, unsigned int cau,
			       unsigned int block, unsigned int page,
			       bool context, u8 *data, u8 *oob, u8 *status)
{
	struct sftl_fixture *f = priv;
	unsigned int lane = cau * 2 + bus;
	unsigned int position = page * 2 + lane;
	int slot = sftl_test_candidate_slot(block);

	f->reads++;
	if (bus >= 2 || cau >= 8 || block >= 2088 || page >= (context ? 64 : 128))
		return -EINVAL;
	memset(data, 0xff, 16384);
	memset(oob, 0xff, 64);
	*status = 0x49;
	if (context && block == 2087 && !lane && !page &&
	    sftl_test_written(f, TEST_NATIVE_SLOT, 0, 23)) {
		if (!f->erased_context_lanes)
			f->loaded_before_retirement = true;
		if (f->erased_context_lanes == 3)
			f->loaded_after_retirement = true;
	}
	if (!context && block == 1 && (f->erased_context_lanes & (1U << lane)))
		return 0;
	if (!context && f->unread_remnant && block == TEST_NATIVE_SPARE && lane == 1 && !page)
		return -EOPNOTSUPP;
	if (context) {
		if (block == 2087 || (f->vfl_candidate && block == 2056 && !lane))
			return sftl_test_context(f, lane, page, data, oob, status);
		return 0;
	}
	if (f->checkpoint_slot && ((block == 1 && f->checkpoint_published) ||
	    (block == 7 && !f->checkpoint_published && !f->show_staged)))
		return 0;
	if (block == 7 && f->checkpoint_published && !page)
		f->recovery_reads++;
	if (block == 3 && (f->fault == SFTL_RUNTIME_FAILURE ||
			   (!position && f->fault == SFTL_READ_FAILURE)))
		return -EIO;
	if (f->dirty_candidate && block == 5 && !lane && page == 127) {
		memset(data, 'D', APPLE_PPN_PAGE_SIZE);
		*status = 0x40;
		return 0;
	}
	if (slot >= 0 && sftl_test_written(f, slot, lane, page)) {
		struct sftl_test_page *written = sftl_test_written(f, slot, lane, page);

		if (block == TEST_NATIVE_ACTIVE && !lane && !page)
			f->base_read_back = true;
		memcpy(data, written->data, APPLE_PPN_PAGE_SIZE);
		memcpy(oob, written->oob, APPLE_PPN_OOB_SIZE);
		if (f->corrupt_program_readback) {
			data[0] ^= 1;
			f->corrupt_program_readback--;
		}
		if (f->corrupt_stats_readback && block == TEST_NATIVE_ACTIVE && !lane && page == 1)
			data[sizeof(u32) + 43 * 16 + 8] ^= 1;
		*status = 0x40;
		return 0;
	}
	if (lane > 1)
		return 0;
	if (block == 1 && f->checkpoint && position < f->checkpoint->count / 4) {
		unsigned int i;

		for (i = 0; i < 4; i++) {
			const struct apple_sftl_context_record *r;

			r = &f->checkpoint->records[position * 4 + i];

			memcpy(data + i * 4096, r->data, 4096);
			memcpy(oob + i * 16, r->meta, 16);
		}
	} else if (block == 1 && !position) {
		sftl_test_checkpoint(f, data, oob);
	} else if (block == 2 && !position) {
		sftl_test_open(f, data, oob);
	} else if (block == 2 && position == 2 && f->fault == SFTL_OPEN_HOLE) {
		unsigned int i;

		for (i = 0; i < 4; i++) {
			memset(data + i * 4096, 'H' + i, 4096);
			sftl_test_meta(oob + i * 16, 1, 0,
				       TEST_OPEN_FIRST + f->sequence_bias + 4 + i, 3);
		}
	} else if (block == 3) {
		sftl_test_closed(f, position, data, oob);
	} else if (block == 4 && (!position || (f->lwvm_header && position == 1))) {
		if (f->lwvm_header)
			sftl_test_lwvm_header(data, f->lwvm_second);
		else
			memset(data, 'C', 4096);
		sftl_test_meta(oob, 1, 0, 10 + f->sequence_bias + position,
			       position ? TEST_LWVM_COPY : 0);
	} else {
		return 0;
	}
	*status = block == 2 && f->fault == SFTL_REFRESH ? 0x42 : 0x40;
	if (block == 2 && f->fault == SFTL_UNKNOWN_STATUS)
		*status = 0x61;
	return 0;
}

static int sftl_test_program_page(void *priv, unsigned int bus, unsigned int cau,
				  unsigned int block, unsigned int page,
				  const u8 *data, const u8 *oob)
{
	struct sftl_fixture *f = priv;
	struct sftl_test_page *written;
	unsigned int lane = cau * 2 + bus;
	int slot = sftl_test_candidate_slot(block);
	bool failure;

	f->programs++;
	if (bus >= 2 || cau >= 8 || slot < 0 || page >= 128 ||
	    (lane && (!f->full_lanes || block != 5))) {
		f->program_outside++;
		return -EPERM;
	}
	if (sftl_test_written(f, slot, lane, page))
		return -EEXIST;
	failure = f->programs == f->fail_program;
	if ((failure && !f->uncertain_program) ||
	    (f->fail_from && f->programs >= f->fail_from))
		return -EIO;
	if (!f->written[slot]) {
		f->written[slot] = kunit_kcalloc(f->test, 16 * 128,
						 sizeof(*f->written[slot]), GFP_KERNEL);
		if (!f->written[slot])
			return -ENOMEM;
	}
	written = kunit_kmalloc(f->test, sizeof(*written), GFP_KERNEL);
	if (!written)
		return -ENOMEM;
	memcpy(written->data, data, APPLE_PPN_PAGE_SIZE);
	memcpy(written->oob, oob, APPLE_PPN_OOB_SIZE);
	f->written[slot][lane * 128 + page] = written;
	f->program_lanes |= 1U << lane;
	if (f->programs == f->tear_program) {
		written->oob[63] ^= 1;
		return -EIO;
	}
	if (!failure && f->event_stats) {
		int ret;

		/* In this synthetic provider each completed program has one native
		 * four-chunk request and one lower row with a successful status.
		 */
		ret = apple_sftl_provider_vfl(f->event_stats, APPLE_SFTL_VFL_PROGRAM, 4);
		if (!ret)
			ret = apple_sftl_provider_submit(f->event_stats, APPLE_SFTL_LOWER_PROGRAM, 1);
		if (!ret)
			ret = apple_sftl_provider_complete(f->event_stats, APPLE_SFTL_LOWER_PROGRAM,
							   0x40, NULL, 1);
		return ret;
	}
	return failure ? -EIO : 0;
}

/* The GC scenarios own one normal lane of block 5. Other blocks hold
 * the saved context, open journal, or mapped data and must survive.
 */
static int sftl_test_erase_block(void *priv, unsigned int bus, unsigned int cau,
				 unsigned int block)
{
	struct sftl_fixture *f = priv;

	f->erases++;
	if (block != 5 || bus || cau || !f->written[0] ||
	    (f->checkpoint_slot && !f->recovery_reads))
		return -EPERM;
	memset(f->written[0] + 128 - f->erase_pages, 0,
	       f->erase_pages * sizeof(*f->written[0]));
	return f->fail_erase ? -EIO : 0;
}

static const struct apple_ppn_ops sftl_test_ops = {
	.read_page = sftl_test_read_page,
	.program_page = sftl_test_program_page,
};

static struct sftl_fixture *sftl_test_fixture(struct kunit *test,
					      enum sftl_fault fault)
{
	struct sftl_fixture *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);

	if (!f)
		return NULL;
	f->test = test;
	f->fault = fault;
	f->ops = sftl_test_ops;
	f->provider.ops = &f->ops;
	f->append_candidates = 3;
	f->erase_pages = 128;
	f->provider.priv = f;
	f->provider.buses = 2;
	f->provider.caus = 8;
	f->provider.blocks = 2088;
	f->provider.pages = 128;
	return f;
}

static void sftl_test_expect_fill(struct kunit *test, const u8 *data, u8 fill)
{
	unsigned int i;

	for (i = 0; i < 4096; i++)
		if (data[i] != fill) {
			KUNIT_FAIL(test, "logical byte %u: expected %02x, got %02x",
				   i, fill, data[i]);
			return;
		}
}

static void sftl_test_complete_medium(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl_info info;
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_ASSERT_NOT_NULL(test, sftl);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.logical_pages, TEST_LOGICAL_PAGES);
	KUNIT_EXPECT_EQ(test, info.checkpoint_sequence, TEST_CHECKPOINT);
	KUNIT_EXPECT_EQ(test, info.sequence, TEST_OPEN_FIRST + 3);
	KUNIT_EXPECT_EQ(test, info.nr_runs, 5U);
	KUNIT_EXPECT_EQ(test, info.disk_pages, 15625000U);
	KUNIT_EXPECT_LT(test, f->reads, 12000U);
	KUNIT_EXPECT_EQ(test, apple_sftl_read(sftl, 0, data), 0);
	sftl_test_expect_fill(test, data, 'C');
	KUNIT_EXPECT_EQ(test, apple_sftl_read(sftl, 2, data), 0);
	sftl_test_expect_fill(test, data, 'G');
	KUNIT_EXPECT_EQ(test, apple_sftl_read(sftl, 6, data), 0);
	sftl_test_expect_fill(test, data, 6);
	KUNIT_EXPECT_EQ(test, apple_sftl_read(sftl, 2000, data), 0);
	sftl_test_expect_fill(test, data, 0);
	KUNIT_EXPECT_LT(test, apple_sftl_read(sftl, TEST_LOGICAL_PAGES, data), 0);
	apple_sftl_free(sftl);
}

static void sftl_test_reject_incomplete_or_ambiguous(struct kunit *test)
{
	static const enum sftl_fault faults[] = {
		SFTL_CHECKPOINT_COPY, SFTL_LANE_COPY, SFTL_BOOTSTRAP_DUPLICATE,
		SFTL_INCOMPLETE_CONTEXT, SFTL_JOURNAL_GAP,
		SFTL_JOURNAL_DUPLICATE, SFTL_BAD_FOOTER,
		SFTL_READ_FAILURE, SFTL_UNKNOWN_STATUS,
		SFTL_TORN_FOOTER,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(faults); i++) {
		struct sftl_fixture *f = sftl_test_fixture(test, faults[i]);
		struct apple_sftl *sftl = NULL;

		KUNIT_ASSERT_NOT_NULL(test, f);
		KUNIT_EXPECT_LT_MSG(test, apple_sftl_load(&f->provider, &sftl), 0,
				    "fault %u", faults[i]);
		KUNIT_EXPECT_PTR_EQ(test, sftl, NULL);
		apple_sftl_free(sftl);
	}
}

/*
 * A page the package wants rewritten (42) holds good data: the load reads
 * it, and a disk with a writer notes its block for a refresh; one without
 * leaves it to iOS.
 */
static void sftl_test_refresh_page(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_REFRESH);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.refresh_due, 1U);
	KUNIT_EXPECT_EQ(test, info.refreshed, 0U);
	apple_sftl_free(sftl);
	sftl = NULL;

	f->ops.program_page = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.refresh_due, 0U);
	apple_sftl_free(sftl);
}

static int sftl_test_slc_erase(void *priv, const struct apple_sftl_vfl_member *m)
{
	struct sftl_fixture *f = priv;

	if (m->block != 2087 || m->lane < 4 || m->lane >= 8 || f->slc_erased[m->lane])
		return -EINVAL;
	f->slc_erased[m->lane] = true;
	return ++f->slc_mutations == f->slc_fail ? -EIO : 0;
}

static int sftl_test_slc_program(void *priv, const struct apple_sftl_vfl_member *m,
				 u8 page, const u8 *data, const u8 *oob)
{
	struct sftl_fixture *f = priv;
	struct sftl_test_page *row;

	if (m->block != 2087 || m->lane < 4 || m->lane >= 8 || page >= 18 ||
	    !f->slc_erased[m->lane] || f->slc[m->lane - 4][page])
		return -EINVAL;
	row = kunit_kmalloc(f->test, sizeof(*row), GFP_KERNEL);
	if (!row)
		return -ENOMEM;
	memcpy(row->data, data, APPLE_PPN_PAGE_SIZE);
	memcpy(row->oob, oob, APPLE_PPN_OOB_SIZE);
	f->slc[m->lane - 4][page] = row;
	return ++f->slc_mutations == f->slc_fail ? -EIO : 0;
}

static void sftl_test_rotate_mounted(struct kunit *test)
{
	const struct apple_sftl_vfl_ops ops = {
		.erase = sftl_test_slc_erase, .program = sftl_test_slc_program,
	};
	unsigned int fault;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, data);
	for (fault = 0; fault < 2; fault++) {
		struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
		struct apple_sftl_vfl_source source;
		struct apple_sftl *sftl = NULL;
		struct apple_sftl_info info;

		KUNIT_ASSERT_NOT_NULL(test, f);
		f->vfl_mount = true;
		f->append_candidates = 1;
		f->slc_fail = fault ? 2 : 0;
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		memset(data, 'N', 4096);
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 8, data, 1), 0);
		if (fault) {
			KUNIT_EXPECT_EQ(test, apple_sftl_rotate_vfl(sftl, &ops, f), -EIO);
			KUNIT_EXPECT_EQ(test, f->slc_mutations, 2U);
			KUNIT_EXPECT_EQ(test, apple_sftl_read(sftl, 8, data), -EIO);
			KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, 9, data, 1), -EIO);
		} else {
			KUNIT_ASSERT_EQ(test, apple_sftl_rotate_vfl(sftl, &ops, f), 0);
			KUNIT_EXPECT_EQ(test, f->slc_mutations, 76U);
			KUNIT_ASSERT_EQ(test, apple_sftl_vfl_source(sftl, &source), 0);
			KUNIT_EXPECT_EQ(test, source.group, (u8)1);
			KUNIT_EXPECT_EQ(test, source.page, (u8)17);
			/* This bank has unprogrammed space. A refused second
			 * rotation must leave the mounted writer usable.
			 */
			KUNIT_EXPECT_EQ(test, apple_sftl_rotate_vfl(sftl, &ops, f), -EOPNOTSUPP);
			KUNIT_EXPECT_EQ(test, f->slc_mutations, 76U);
			KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 8, data), 0);
			KUNIT_EXPECT_EQ(test, data[0], (u8)'N');
			memset(data, 'O', 4096);
			KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 9, data, 1), 0);
		}
		apple_sftl_free(sftl);
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		apple_sftl_get_info(sftl, &info);
		KUNIT_EXPECT_EQ(test, info.read_only, !!fault);
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 8, data), 0);
		KUNIT_EXPECT_EQ(test, data[0], (u8)'N');
		if (!fault) {
			KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 9, data), 0);
			KUNIT_EXPECT_EQ(test, data[0], (u8)'O');
		}
		apple_sftl_free(sftl);
	}
}

/* Each native page has four independently programmed SLC replicas. */
static void sftl_test_vfl_rotation_cuts(struct kunit *test)
{
	/* Initial header, sixteen lane tables and final header, four copies each. */
	const unsigned int programs = 18 * 4;
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);
	unsigned int group, cut;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	f->rotating_vfl = true;
	for (group = 0; group < 2; group++) {
		f->vfl_target = group;
		for (cut = 0; cut <= programs; cut++) {
			struct apple_sftl_vfl_source source;
			struct apple_sftl_info info;
			struct apple_sftl *sftl = NULL;

			f->vfl_cut = cut;
			KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
			apple_sftl_get_info(sftl, &info);
			KUNIT_EXPECT_EQ(test, info.read_only, cut < programs);
			KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 0, data), 0);
			KUNIT_EXPECT_EQ(test, data[0], (u8)'C');
			if (cut < programs) {
				KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, 0, data, 1), -EROFS);
				KUNIT_EXPECT_EQ(test, apple_sftl_vfl_source(sftl, &source), -EROFS);
			} else {
				KUNIT_ASSERT_EQ(test, apple_sftl_vfl_source(sftl, &source), 0);
				KUNIT_EXPECT_EQ(test, source.group, (u8)group);
				KUNIT_EXPECT_EQ(test, source.page, (u8)17);
			}
			apple_sftl_free(sftl);
		}
	}
	KUNIT_EXPECT_EQ(test, f->programs, 0U);
	KUNIT_EXPECT_EQ(test, f->erases, 0U);
}

static void sftl_test_vfl_rejects_ambiguous_tables(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->rotating_vfl = true;
	f->vfl_target = 1;
	f->vfl_cut = 8;
	f->vfl_age_collision = true;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	KUNIT_EXPECT_PTR_EQ(test, sftl, NULL);
	f->vfl_age_collision = false;
	f->vfl_tail_marker = 0x8003;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.read_only, true);
	apple_sftl_free(sftl);
	f->vfl_tail_marker = 3;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	KUNIT_EXPECT_PTR_EQ(test, sftl, NULL);
	f->vfl_tail_marker = 0;
	f->vfl_table_changed = true;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	KUNIT_EXPECT_PTR_EQ(test, sftl, NULL);
	f->vfl_table_changed = false;
	f->vfl_bad_age = true;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	KUNIT_EXPECT_PTR_EQ(test, sftl, NULL);
	/* Four agreeing tables at the right coordinate but from a newer cycle. */
	f->vfl_bad_age = false;
	f->vfl_stale_ref = true;
	f->vfl_cut = 8;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	KUNIT_EXPECT_PTR_EQ(test, sftl, NULL);
	KUNIT_EXPECT_EQ(test, f->programs, 0U);
	KUNIT_EXPECT_EQ(test, f->erases, 0U);
}

static void sftl_test_trim_then_overwrite(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_TRIM);
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_read(sftl, 0, data), 0);
	sftl_test_expect_fill(test, data, 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_read(sftl, 2, data), 0);
	sftl_test_expect_fill(test, data, 'G');
	apple_sftl_free(sftl);
}

static void sftl_test_live_refs_release_after_publish(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, APPLE_SFTL_CHUNK, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_EXPECT_TRUE(test, apple_sftl_block_has_live_mapping(sftl, 4));
	f->fail_from = 1;
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, 0, data, 1), -ENOSPC);
	KUNIT_EXPECT_TRUE(test, apple_sftl_block_has_live_mapping(sftl, 4));
	apple_sftl_free(sftl);

	f->fail_from = 0;
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 0, data, 1), 0);
	KUNIT_EXPECT_FALSE(test, apple_sftl_block_has_live_mapping(sftl, 4));
	KUNIT_EXPECT_TRUE(test, apple_sftl_block_has_live_mapping(sftl, 5));
	apple_sftl_free(sftl);
}

static void sftl_test_live_refs_keep_partially_mapped_block(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, APPLE_SFTL_CHUNK, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	f->split_live = true;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_EXPECT_TRUE(test, apple_sftl_block_has_live_mapping(sftl, 4));
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 0, data, 1), 0);
	KUNIT_EXPECT_TRUE(test, apple_sftl_block_has_live_mapping(sftl, 4));
	KUNIT_EXPECT_TRUE(test, apple_sftl_block_has_live_mapping(sftl, 5));
	apple_sftl_free(sftl);
}

static void sftl_test_live_refs_replay_equivalence(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	bool before[8];
	u8 *data = kunit_kmalloc(test, APPLE_SFTL_CHUNK, GFP_KERNEL);
	u32 block;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 0, data, 1), 0);
	for (block = 0; block < ARRAY_SIZE(before); block++)
		before[block] = apple_sftl_block_has_live_mapping(sftl, block);
	apple_sftl_free(sftl);

	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	for (block = 0; block < ARRAY_SIZE(before); block++)
		KUNIT_EXPECT_EQ(test, apple_sftl_block_has_live_mapping(sftl, block),
				before[block]);
	apple_sftl_free(sftl);
}

static void sftl_test_preserve_footer_allocation_floor(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_ALLOCATION_FLOOR);
	struct apple_sftl_info info;
	struct apple_sftl *sftl = NULL;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.sequence,
			TEST_CLOSED_FIRST + TEST_CLOSED_CHUNKS + 8 - 1);
	apple_sftl_free(sftl);
}

static void sftl_test_reject_other_geometry(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->provider.caus = 2;
	KUNIT_EXPECT_LT(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_EXPECT_PTR_EQ(test, sftl, NULL);
	KUNIT_EXPECT_EQ(test, f->reads, 0U);
}

static void sftl_test_reject_inactive_lane_gap(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_INACTIVE_ADDRESS);
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);
	int ret;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	ret = apple_sftl_load(&f->provider, &sftl);
	if (!ret) {
		KUNIT_EXPECT_LT(test, apple_sftl_read(sftl, 0, data), 0);
		apple_sftl_free(sftl);
	} else {
		KUNIT_EXPECT_PTR_EQ(test, sftl, NULL);
	}
}

static void sftl_test_scan_after_open_lane_hole(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_OPEN_HOLE);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.sequence, TEST_OPEN_FIRST + 7);
	KUNIT_EXPECT_EQ(test, apple_sftl_read(sftl, 3, data), 0);
	sftl_test_expect_fill(test, data, 'K');
	apple_sftl_free(sftl);
}

static void sftl_test_runtime_failure_stops_reads(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);
	unsigned int reads;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	f->fault = SFTL_RUNTIME_FAILURE;
	KUNIT_EXPECT_LT(test, apple_sftl_read(sftl, 6, data), 0);
	reads = f->reads;
	KUNIT_EXPECT_LT(test, apple_sftl_read(sftl, 0, data), 0);
	KUNIT_EXPECT_EQ(test, f->reads, reads);
	apple_sftl_free(sftl);
}

#define TEST_APPEND_FIRST (TEST_OPEN_FIRST + 4)
#define TEST_APPEND_PROGRAMS 120U

static void sftl_test_append_replay_open(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u8 *data = kunit_kmalloc(test, 16384, GFP_KERNEL);
	u8 *readback = kunit_kmalloc(test, 4096, GFP_KERNEL);
	unsigned int chunk;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_NOT_NULL(test, readback);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	memset(data, 'W', 4096);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), 0);
	for (chunk = 0; chunk < 3; chunk++)
		memset(data + chunk * 4096, 'X' + chunk, 4096);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 1, data, 3), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_flush(sftl), 0);
	KUNIT_EXPECT_EQ(test, f->programs, 2U);
	KUNIT_EXPECT_EQ(test, f->program_outside, 0U);
	KUNIT_ASSERT_NOT_NULL(test, sftl_test_written(f, 0, 0, 0));
	for (chunk = 0; chunk < 4; chunk++) {
		const u8 *meta = sftl_test_written(f, 0, 0, 0)->oob + chunk * 16;

		KUNIT_EXPECT_EQ(test, meta[0], (u8)1);
		KUNIT_EXPECT_EQ(test, get_unaligned_le64(meta) >> 16,
				TEST_APPEND_FIRST + chunk);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(meta + 8), TEST_APPEND_BASE);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(meta + 12),
				(u32)((TEST_APPEND_FIRST + chunk) >> 16));
	}
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.sequence, TEST_APPEND_FIRST + 7);
	for (chunk = 0; chunk < 4; chunk++) {
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE + chunk, readback), 0);
		sftl_test_expect_fill(test, readback, 'W' + chunk);
	}
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 0, readback), 0);
	sftl_test_expect_fill(test, readback, 'C');
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 6, readback), 0);
	sftl_test_expect_fill(test, readback, 6);
	apple_sftl_free(sftl);
}

static int sftl_test_fill_append(struct apple_sftl *sftl, u8 *data)
{
	unsigned int program;
	int ret;

	for (program = 0; program < TEST_APPEND_PROGRAMS; program++) {
		memset(data, program + 1, 16384);
		ret = apple_sftl_write(sftl, TEST_APPEND_BASE + program * 4, data, 4);
		if (ret)
			return ret;
	}
	return 0;
}

static void sftl_test_append_replay_closed(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u8 *data = kunit_kmalloc(test, 16384, GFP_KERNEL);
	u8 *readback = kunit_kmalloc(test, 4096, GFP_KERNEL);
	unsigned int page;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_NOT_NULL(test, readback);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_ASSERT_EQ(test, sftl_test_fill_append(sftl, data), 0);
	KUNIT_EXPECT_EQ(test, f->programs, 128U);
	KUNIT_EXPECT_EQ(test, f->program_outside, 0U);
	for (page = 120; page < 128; page++) {
		const u8 *meta;

		KUNIT_ASSERT_NOT_NULL(test, sftl_test_written(f, 0, 0, page));
		meta = sftl_test_written(f, 0, 0, page)->oob;
		KUNIT_EXPECT_EQ(test, meta[0], (u8)0x1c);
		KUNIT_EXPECT_EQ(test, meta[1], (u8)64);
		KUNIT_EXPECT_EQ(test, get_unaligned_le64(meta) >> 16, TEST_APPEND_FIRST);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(meta + 8), 480U);
		KUNIT_EXPECT_EQ(test, get_unaligned_le16(meta + 12), (u16)32);
		KUNIT_EXPECT_EQ(test, get_unaligned_le16(meta + 14), (u16)0xffff);
		KUNIT_EXPECT_MEMEQ(test, meta, meta + 16, 16);
		KUNIT_EXPECT_MEMEQ(test, meta, meta + 32, 16);
		KUNIT_EXPECT_MEMEQ(test, meta, meta + 48, 16);
	}
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(sftl_test_written(f, 0, 0, 120)->data + 8),
			TEST_APPEND_BASE);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(sftl_test_written(f, 0, 0, 120)->data + 12), 480U);
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.sequence, TEST_APPEND_FIRST + 479);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, readback), 0);
	sftl_test_expect_fill(test, readback, 1);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE + 479, readback), 0);
	sftl_test_expect_fill(test, readback, 120);
	apple_sftl_free(sftl);
}

static void sftl_test_seal_partial_block(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl_checkpoint *checkpoint = NULL;
	struct apple_sftl_snapshot *snapshot = NULL;
	struct apple_sftl_info info;
	struct apple_sftl *sftl = NULL;
	struct sftl_test_page *pad, *footer;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);
	u32 block = 7;
	unsigned int chunk, programs;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_seal(NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_sftl_seal(sftl), 0);
	KUNIT_EXPECT_EQ(test, f->programs, 0U);
	memset(data, 0x5a, 4096);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_flush(sftl), 0);
	KUNIT_EXPECT_EQ(test, f->programs, 1U);
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	KUNIT_EXPECT_EQ(test, f->programs, 128U);
	programs = f->programs;
	KUNIT_EXPECT_EQ(test, apple_sftl_seal(sftl), 0);
	KUNIT_EXPECT_EQ(test, f->programs, programs);

	pad = sftl_test_written(f, 0, 0, 1);
	footer = sftl_test_written(f, 0, 0, 120);
	KUNIT_ASSERT_NOT_NULL(test, pad);
	KUNIT_ASSERT_NOT_NULL(test, footer);
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(pad->data, 0xff, APPLE_PPN_PAGE_SIZE), NULL);
	for (chunk = 0; chunk < 4; chunk++) {
		const u8 *meta = pad->oob + chunk * 16;

		KUNIT_EXPECT_EQ(test, meta[0], (u8)1);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(meta + 8), TEST_PAD);
		KUNIT_EXPECT_EQ(test, get_unaligned_le64(meta) >> 16,
				TEST_APPEND_FIRST + 4 + chunk);
	}
	KUNIT_EXPECT_EQ(test, footer->oob[0], (u8)0x1c);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(footer->oob + 8), 480U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(footer->oob + 12), (u16)32);

	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.sequence, TEST_APPEND_FIRST + 479);
	KUNIT_ASSERT_EQ(test, apple_sftl_snapshot(sftl, 8U * 1024 * 1024, &snapshot), 0);
	KUNIT_ASSERT_EQ(test,
			apple_sftl_checkpoint_build(snapshot, &block, 1, TEST_STRIDE,
						    &checkpoint), 0);
	KUNIT_EXPECT_EQ(test, checkpoint->first_sequence, info.sequence + 1);
	KUNIT_EXPECT_GT(test, checkpoint->sequence, checkpoint->first_sequence);
	apple_sftl_checkpoint_free(checkpoint);
	apple_sftl_snapshot_free(snapshot);
	apple_sftl_free(sftl);

	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.sequence, TEST_APPEND_FIRST + 479);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, data), 0);
	sftl_test_expect_fill(test, data, 0x5a);
	apple_sftl_free(sftl);
}

static void sftl_test_seal_program_failures(struct kunit *test)
{
	static const struct {
		unsigned int fail_program, total;
	} cases[] = {
		{ 2, 130 },
		{ 121, 249 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
		struct apple_sftl *sftl = NULL;
		u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);

		KUNIT_ASSERT_NOT_NULL(test, f);
		KUNIT_ASSERT_NOT_NULL(test, data);
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		memset(data, 0x6b + i, 4096);
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), 0);
		f->fail_program = cases[i].fail_program;
		KUNIT_EXPECT_EQ(test, apple_sftl_seal(sftl), 0);
		KUNIT_EXPECT_EQ(test, apple_sftl_flush(sftl), 0);
		KUNIT_EXPECT_EQ(test, f->programs, cases[i].total);
		KUNIT_EXPECT_EQ(test, f->program_outside, 0U);
		apple_sftl_free(sftl);

		sftl = NULL;
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, data), 0);
		sftl_test_expect_fill(test, data, 0x6b + i);
		apple_sftl_free(sftl);
	}
}

static void sftl_test_seal_torn_footer_stops_writer(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), 0);
	f->tear_program = 121;
	KUNIT_EXPECT_EQ(test, apple_sftl_seal(sftl), -EIO);
	KUNIT_EXPECT_EQ(test, apple_sftl_flush(sftl), -EIO);
	KUNIT_EXPECT_EQ(test, apple_sftl_seal(sftl), -EIO);
	KUNIT_EXPECT_EQ(test, f->programs, 121U);
	apple_sftl_free(sftl);
}

static void sftl_test_seal_sequence_limit(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl_info info;
	struct apple_sftl *sftl = NULL;
	const u64 limit = (1ULL << 48) - 1;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	f->sequence_bias = limit - TEST_APPEND_FIRST - 3;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_seal(sftl), -EOVERFLOW);
	KUNIT_EXPECT_EQ(test, f->programs, 1U);
	KUNIT_EXPECT_EQ(test, apple_sftl_flush(sftl), 0);
	apple_sftl_free(sftl);

	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.sequence, limit);
	apple_sftl_free(sftl);
}

static void sftl_test_trim_replay_overwrite_and_pinning(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl_info info;
	struct apple_sftl *sftl = NULL;
	struct sftl_test_page *trim;
	u8 *data = kunit_kmalloc(test, 2 * APPLE_SFTL_CHUNK, GFP_KERNEL);
	unsigned int chunk, programs;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_EXPECT_EQ(test, apple_sftl_trim(NULL, 0, 1), -EINVAL);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_trim(sftl, 0, 0), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_sftl_trim(sftl, TEST_LOGICAL_PAGES, 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_sftl_trim(sftl, TEST_LOGICAL_PAGES - 1, 2), -EINVAL);
	/* An already unmapped extent needs no journal record or provider call. */
	KUNIT_EXPECT_EQ(test, apple_sftl_trim(sftl, TEST_APPEND_BASE, 2), 0);
	KUNIT_EXPECT_EQ(test, f->programs, 0U);

	memset(data, 0x31, APPLE_SFTL_CHUNK);
	memset(data + APPLE_SFTL_CHUNK, 0x42, APPLE_SFTL_CHUNK);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 2), 0);
	KUNIT_EXPECT_TRUE(test, apple_sftl_block_has_live_mapping(sftl, 5));
	KUNIT_ASSERT_EQ(test, apple_sftl_trim(sftl, TEST_APPEND_BASE, 1), 0);
	trim = sftl_test_written(f, 0, 0, 1);
	KUNIT_ASSERT_NOT_NULL(test, trim);
	KUNIT_EXPECT_EQ(test, trim->oob[0], (u8)2);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(trim->oob + 8), TEST_TRIM);
	for (chunk = 1; chunk < 4; chunk++) {
		const u8 *meta = trim->oob + chunk * APPLE_SFTL_META;

		KUNIT_EXPECT_EQ(test, meta[0], (u8)1);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(meta + 8), TEST_PAD);
	}
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, data), 0);
	sftl_test_expect_fill(test, data, 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE + 1, data), 0);
	sftl_test_expect_fill(test, data, 0x42);
	KUNIT_EXPECT_TRUE(test, apple_sftl_block_has_live_mapping(sftl, 5));
	KUNIT_ASSERT_EQ(test, apple_sftl_trim(sftl, TEST_APPEND_BASE + 1, 1), 0);
	KUNIT_EXPECT_FALSE(test, apple_sftl_block_has_live_mapping(sftl, 5));
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.trim_pinned, 1U);
	programs = f->programs;
	KUNIT_EXPECT_EQ(test, apple_sftl_trim(sftl, TEST_APPEND_BASE, 2), 0);
	KUNIT_EXPECT_EQ(test, f->programs, programs);
	/* Close the trim-bearing block so reload covers native BTOC replay. */
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	apple_sftl_free(sftl);

	/* Cold replay applies both trims and retains their block until a newer
	 * checkpoint supersedes the journal records.
	 */
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.trim_pinned, 1U);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, data), 0);
	sftl_test_expect_fill(test, data, 0);
	memset(data, 0x53, APPLE_SFTL_CHUNK);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, data), 0);
	sftl_test_expect_fill(test, data, 0x53);
	apple_sftl_free(sftl);

	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.trim_pinned, 1U);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, data), 0);
	sftl_test_expect_fill(test, data, 0x53);
	apple_sftl_free(sftl);
}

static void sftl_test_trim_program_outcomes(struct kunit *test)
{
	static const struct {
		bool landed, torn, corrupt_readback;
		u32 programs;
	} cases[] = {
		{ false, false, false, 4 },
		{ true, false, false, 2 },
		{ false, true, false, 4 },
		{ false, false, true, 2 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
		struct apple_sftl_info info;
		struct apple_sftl *sftl = NULL;
		u8 *data = kunit_kmalloc(test, APPLE_SFTL_CHUNK, GFP_KERNEL);

		KUNIT_ASSERT_NOT_NULL(test, f);
		KUNIT_ASSERT_NOT_NULL(test, data);
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		memset(data, 0x70 + i, APPLE_SFTL_CHUNK);
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), 0);
		if (cases[i].torn)
			f->tear_program = 2;
		else if (!cases[i].corrupt_readback)
			f->fail_program = 2;
		f->uncertain_program = cases[i].landed;
		/* A landed TRIM is complete after exact readback. Any later program
		 * would fail, proving this path neither retries nor diverges on reload.
		 */
		if (cases[i].landed)
			f->fail_from = 3;
		f->corrupt_program_readback = cases[i].corrupt_readback;
		KUNIT_ASSERT_EQ(test, apple_sftl_trim(sftl, TEST_APPEND_BASE, 1), 0);
		KUNIT_EXPECT_EQ(test, f->programs, cases[i].programs);
		KUNIT_EXPECT_EQ(test, f->program_outside, 0U);
		apple_sftl_get_info(sftl, &info);
		KUNIT_EXPECT_EQ(test, info.trim_pinned, 1U);
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, data), 0);
		sftl_test_expect_fill(test, data, 0);
		apple_sftl_free(sftl);

		sftl = NULL;
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		apple_sftl_get_info(sftl, &info);
		/* A torn TRIM page still reads as a TRIM by type and LBA. */
		KUNIT_EXPECT_EQ(test, info.trim_pinned, 1U + cases[i].torn);
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, data), 0);
		sftl_test_expect_fill(test, data, 0);
		apple_sftl_free(sftl);
	}
}

static void sftl_test_trim_pin_expires_at_checkpoint(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_TRIM);
	struct apple_sftl_info info;
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, APPLE_SFTL_CHUNK, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.trim_pinned, 1U);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 0, data), 0);
	sftl_test_expect_fill(test, data, 0);
	apple_sftl_free(sftl);

	/* Select a checkpoint newer than the same on-media trim. Its saved map
	 * owns LBA 0, so replay neither applies nor pins the older record.
	 */
	f->checkpoint_bias = 2000;
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.trim_pinned, 0U);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 0, data), 0);
	sftl_test_expect_fill(test, data, 'C');
	apple_sftl_free(sftl);
}

/* Repeating one key prevents summary coalescing: all 8160 data records
 * need separate entries, including those spanning each footer page.
 */
static void sftl_test_append_replay_full_lanes(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	const unsigned int programs = 16 * 128 - 8;
	const unsigned int chunks = programs * 4;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);
	unsigned int program, lane, page, entry;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	f->full_lanes = true;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	for (program = 0; program < programs; program++) {
		memset(data, program + 1, 4096);
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), 0);
	}
	KUNIT_EXPECT_EQ(test, apple_sftl_flush(sftl), 0);
	KUNIT_EXPECT_EQ(test, f->programs, 16U * 128);
	KUNIT_EXPECT_EQ(test, f->program_outside, 0U);
	KUNIT_EXPECT_EQ(test, f->program_lanes, (u16)0xffff);
	for (page = 0; page < 128; page++) {
		for (lane = 0; lane < 16; lane++) {
			struct sftl_test_page *written = sftl_test_written(f, 0, lane, page);
			unsigned int position = page * 16 + lane;
			unsigned int chunk;

			KUNIT_ASSERT_NOT_NULL(test, written);
			if (position >= programs) {
				const u8 *meta = written->oob;

				KUNIT_EXPECT_EQ(test, meta[0], (u8)0x1c);
				KUNIT_EXPECT_EQ(test, meta[1], (u8)64);
				KUNIT_EXPECT_EQ(test, get_unaligned_le64(meta) >> 16,
						TEST_APPEND_FIRST);
				KUNIT_EXPECT_EQ(test, get_unaligned_le32(meta + 8), chunks);
				KUNIT_EXPECT_EQ(test, get_unaligned_le16(meta + 12), (u16)32);
				KUNIT_EXPECT_EQ(test, get_unaligned_le16(meta + 14), (u16)0xffff);
				for (chunk = 1; chunk < 4; chunk++)
					KUNIT_EXPECT_MEMEQ(test, meta, meta + chunk * 16, 16);
				continue;
			}
			for (chunk = 0; chunk < 4; chunk++) {
				const u8 *meta = written->oob + chunk * 16;
				u64 sequence = TEST_APPEND_FIRST + position * 4 + chunk;

				KUNIT_EXPECT_EQ(test, meta[0], (u8)1);
				KUNIT_EXPECT_EQ(test, meta[1], (u8)0);
				KUNIT_EXPECT_EQ(test, get_unaligned_le64(meta) >> 16, sequence);
				KUNIT_EXPECT_EQ(test, get_unaligned_le32(meta + 8),
						TEST_APPEND_BASE);
				KUNIT_EXPECT_EQ(test, get_unaligned_le32(meta + 12),
						(u32)(sequence >> 16));
				sftl_test_expect_fill(test, written->data + chunk * 4096,
						      (u8)(position + 1));
			}
		}
	}
	for (entry = 0; entry < chunks; entry++) {
		struct sftl_test_page *footer = sftl_test_written(f, 0, 8 + entry / 1024, 127);
		const u8 *run = footer->data + (entry % 1024) * 16;

		KUNIT_EXPECT_EQ(test, get_unaligned_le32(run), entry);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(run + 4),
				(u32)((TEST_APPEND_FIRST + entry) >> 16));
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(run + 8), TEST_APPEND_BASE);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(run + 12), 1U);
	}
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(sftl_test_written(f, 0, 15, 127)->data +
					      (chunks % 1024) * 16 + 12), 0U);
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.sequence, TEST_APPEND_FIRST + chunks - 1);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, data), 0);
	sftl_test_expect_fill(test, data, (u8)programs);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 0, data), 0);
	sftl_test_expect_fill(test, data, 'C');
	apple_sftl_free(sftl);
}

/* A failed program gives the block up for the session (Cascadia's
 * section 4.9). Nothing reached the page, so its sequences are offered
 * again at a fresh block and the journal stays contiguous.
 */
static void sftl_test_append_failure_gives_up_block(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	f->fail_program = 1;
	memset(data, 'F', 4096);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), 0);
	KUNIT_EXPECT_EQ(test, f->programs, 2U);
	KUNIT_EXPECT_EQ(test, f->program_outside, 0U);
	KUNIT_EXPECT_NULL(test, sftl_test_written(f, 0, 0, 0));
	KUNIT_EXPECT_NOT_NULL(test, sftl_test_written(f, 1, 0, 0));
	KUNIT_EXPECT_EQ(test, apple_sftl_flush(sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.sequence, TEST_APPEND_FIRST + 3);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, data), 0);
	sftl_test_expect_fill(test, data, 'F');
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, TEST_APPEND_FIRST + 3);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, data), 0);
	sftl_test_expect_fill(test, data, 'F');
	apple_sftl_free(sftl);
}

/* Live pages already in the given-up block move ahead of the failed one. */
static void sftl_test_append_failure_moves_live_pages(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u8 *data = kunit_kmalloc(test, 16384, GFP_KERNEL);
	unsigned int program;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	f->fail_program = 4;
	for (program = 0; program < 4; program++) {
		memset(data, 'a' + program, 16384);
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + program * 4,
						       data, 4), 0);
	}
	/* Three moved pages, then the failed one, at the next block. */
	KUNIT_EXPECT_EQ(test, f->programs, 8U);
	KUNIT_EXPECT_NOT_NULL(test, sftl_test_written(f, 1, 0, 3));
	KUNIT_EXPECT_NULL(test, sftl_test_written(f, 1, 0, 4));
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.sequence, TEST_APPEND_FIRST - 1 + 7 * 4);
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	for (program = 0; program < 16; program++) {
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE + program, data), 0);
		sftl_test_expect_fill(test, data, 'a' + program / 4);
	}
	apple_sftl_free(sftl);
}

/* Each block that fails is given up; without blank blocks the request fails,
 * the data already written stays readable and a fresh load sees no gap.
 */
static void sftl_test_append_failures_exhaust_blocks(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	memset(data, 'E', 4096);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), 0);
	f->fail_from = 2;
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 1, data, 1), -ENOSPC);
	KUNIT_EXPECT_EQ(test, f->programs, 4U);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, data), 0);
	sftl_test_expect_fill(test, data, 'E');
	apple_sftl_free(sftl);
	sftl = NULL;
	f->fail_from = 0;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, data), 0);
	sftl_test_expect_fill(test, data, 'E');
	apple_sftl_free(sftl);
}

/* The page landed although completion failed: its records stay valid and
 * their sequences are not offered again.
 */
static void sftl_test_append_uncertain_program_replays(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	f->fail_program = 1;
	f->uncertain_program = true;
	memset(data, 'U', 4096);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_flush(sftl), 0);
	KUNIT_EXPECT_EQ(test, f->programs, 2U);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.sequence, TEST_APPEND_FIRST + 7);
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, TEST_APPEND_FIRST + 7);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, data), 0);
	sftl_test_expect_fill(test, data, 'U');
	apple_sftl_free(sftl);
}

/* Cascadia's device fault script (tools/nand-faults/faults.sh) on synthetic
 * media: a program that fails before reaching the NAND, later one that
 * lands but reports failure, each under a stream of writes. Every write
 * succeeds, and the data survive a fresh load with a writable journal.
 */
static void sftl_test_fault_ladder(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u8 *data = kunit_kmalloc(test, 16384, GFP_KERNEL);
	unsigned int page;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	f->fail_program = 6;
	for (page = 0; page < 24; page++) {
		if (page == 12) {
			f->fail_program = f->programs + 4;
			f->uncertain_program = true;
		}
		memset(data, 'A' + page, 16384);
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + page * 4, data, 4), 0);
	}
	/* Two blocks were given up; the third holds everything. */
	KUNIT_EXPECT_NOT_NULL(test, sftl_test_written(f, 2, 0, 23));
	KUNIT_EXPECT_NULL(test, sftl_test_written(f, 2, 0, 24));
	KUNIT_EXPECT_EQ(test, f->program_outside, 0U);
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, info.sequence);
	for (page = 0; page < 96; page++) {
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE + page, data), 0);
		sftl_test_expect_fill(test, data, 'A' + page / 4);
	}
	apple_sftl_free(sftl);
}

static void sftl_test_append_interrupted_footer_replays(struct kunit *test)
{
	static const struct {
		unsigned int program, total;
		bool uncertain;
	} stop[] = {{121, 249, false}, {122, 250, false}, {128, 256, false}, {128, 256, true}};
	unsigned int index;

	for (index = 0; index < ARRAY_SIZE(stop); index++) {
		struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
		struct apple_sftl *sftl = NULL;
		u8 *data = kunit_kmalloc(test, 16384, GFP_KERNEL);

		KUNIT_ASSERT_NOT_NULL(test, f);
		KUNIT_ASSERT_NOT_NULL(test, data);
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		f->fail_program = stop[index].program;
		f->uncertain_program = stop[index].uncertain;
		/* A failed summary page gives the block up: 480 live pages move
		 * to the next block, which closes with its own summary.
		 */
		KUNIT_EXPECT_EQ(test, sftl_test_fill_append(sftl, data), 0);
		KUNIT_EXPECT_EQ(test, f->programs, stop[index].total);
		KUNIT_EXPECT_EQ(test, apple_sftl_flush(sftl), 0);
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE + 479, data), 0);
		sftl_test_expect_fill(test, data, 120);
		apple_sftl_free(sftl);
		sftl = NULL;
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE + 479, data), 0);
		sftl_test_expect_fill(test, data, 120);
		apple_sftl_free(sftl);
	}
}

/* A torn data page gives its block up and a fresh load skips it. A torn
 * summary page still stops the writer and the medium is rejected.
 */
static void sftl_test_append_torn_metadata(struct kunit *test)
{
	static const unsigned int torn[] = {1, 121};
	unsigned int index;

	for (index = 0; index < ARRAY_SIZE(torn); index++) {
		struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
		struct apple_sftl *sftl = NULL;
		struct apple_sftl_info info;
		u8 *data = kunit_kmalloc(test, 16384, GFP_KERNEL);

		KUNIT_ASSERT_NOT_NULL(test, f);
		KUNIT_ASSERT_NOT_NULL(test, data);
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		f->tear_program = torn[index];
		memset(data, 'T', 16384);
		if (torn[index] == 1)
			KUNIT_EXPECT_EQ(test,
					apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), 0);
		else
			KUNIT_EXPECT_EQ(test, sftl_test_fill_append(sftl, data), -EIO);
		apple_sftl_free(sftl);
		sftl = NULL;
		if (torn[index] != 1) {
			KUNIT_EXPECT_LT(test, apple_sftl_load(&f->provider, &sftl), 0);
			KUNIT_EXPECT_PTR_EQ(test, sftl, NULL);
			continue;
		}
		/* The torn page's sequences are a hole the load accounts. */
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		apple_sftl_get_info(sftl, &info);
		KUNIT_EXPECT_FALSE(test, info.read_only);
		KUNIT_EXPECT_EQ(test, info.journal_sequence, TEST_APPEND_FIRST + 7);
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, data), 0);
		sftl_test_expect_fill(test, data, 'T');
		apple_sftl_free(sftl);
	}
}

static void sftl_test_torn_page(struct sftl_fixture *f, unsigned int page)
{
	struct sftl_test_page *torn = kunit_kmalloc(f->test, sizeof(*torn), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(f->test, torn);
	memset(torn->data, 0x3c, sizeof(torn->data));
	memset(torn->oob, 0x5a, sizeof(torn->oob));
	KUNIT_ASSERT_EQ(f->test, sftl_test_program_page(f, 0, 0, 5, page, torn->data, torn->oob), 0);
}

/* Cascadia's give_up_torn: something else cut a program short (its
 * 2026-11-16 incident). The load keeps the disk read-write. As 13G36 does
 * (torn_in_place), the torn block keeps its pages and takes no more: the
 * next write opens another block, and later loads skip the torn page.
 */
static void sftl_test_torn_page_at_load(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u8 *data = kunit_kmalloc(test, 16384, GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	for (i = 0; i < 2; i++) {
		memset(data, 'p' + i, 16384);
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + i * 4, data, 4), 0);
	}
	apple_sftl_free(sftl);
	sftl = NULL;
	sftl_test_torn_page(f, 2);

	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, TEST_APPEND_FIRST + 11);
	KUNIT_EXPECT_EQ(test, info.sequence, TEST_APPEND_FIRST + 11);
	memset(data, 'q', 16384);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 8, data, 4), 0);
	/* Only the new page lands, in the next block. */
	KUNIT_EXPECT_NOT_NULL(test, sftl_test_written(f, 1, 0, 0));
	KUNIT_EXPECT_NULL(test, sftl_test_written(f, 1, 0, 1));
	KUNIT_EXPECT_NULL(test, sftl_test_written(f, 0, 0, 3));
	apple_sftl_free(sftl);
	sftl = NULL;

	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, TEST_APPEND_FIRST + 15);
	for (i = 0; i < 12; i++) {
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE + i, data), 0);
		sftl_test_expect_fill(test, data, i < 8 ? 'p' + i / 4 : 'q');
	}
	apple_sftl_free(sftl);
}

/* A native open block can contain older subtype-1 copies on adjacent pages. */
static void sftl_test_checkpointed_open_copies(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct sftl_test_page *page = kunit_kzalloc(test, sizeof(*page), GFP_KERNEL);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	unsigned int row, chunk;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, page);
	f->sequence_bias = 1ULL << 16;
	for (row = 0; row < 2; row++) {
		for (chunk = 0; chunk < 4; chunk++) {
			u8 *meta = page->oob + 16 * chunk;
			u32 slot = 4 * row + chunk;

			sftl_test_meta(meta, 1, 1, f->sequence_bias + 10 + slot, 2 + slot);
			put_unaligned_le32(0, meta + 12);
		}
		KUNIT_ASSERT_EQ(test, sftl_test_program_page(f, 0, 0, 5, row,
							    page->data, page->oob), 0);
	}

	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, f->sequence_bias + TEST_OPEN_FIRST + 3);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 2, page->data), 0);
	sftl_test_expect_fill(test, page->data, 'G');
	apple_sftl_free(sftl);
	sftl = NULL;

	page = sftl_test_written(f, 0, 0, 0);
	KUNIT_ASSERT_NOT_NULL(test, page);
	/* 13G36 takes a record by type and LBA (type_lba_records): an epoch
	 * from the future, or a subtype-1 record with a newer sequence, is
	 * taken as it is.
	 */
	put_unaligned_le32(2, page->oob + 12);
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_free(sftl);
	sftl = NULL;

	sftl_test_meta(page->oob, 1, 1, f->sequence_bias + TEST_OPEN_FIRST + 4, 2);
	put_unaligned_le32(0, page->oob + 12);
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_free(sftl);
}

/* Only the last programmed page of an open block may be torn. */
static void sftl_test_torn_page_not_last(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	memset(data, 'n', 4096);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), 0);
	apple_sftl_free(sftl);
	sftl = NULL;
	sftl_test_torn_page(f, 1);
	sftl_test_torn_page(f, 2);
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	KUNIT_EXPECT_PTR_EQ(test, sftl, NULL);
}

/* iOS 9's hidden-tail records (type 2, flag 1) load on 64 GB too: 13G36
 * takes a record by its type and an LBA below the logical page count
 * (type_lba_records), alone and last or before another page.
 */
static void sftl_test_hidden_tail_on_64gb(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct sftl_test_page *page = kunit_kzalloc(test, sizeof(*page), GFP_KERNEL);
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);
	unsigned int i, j;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, page);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	memset(data, 'n', 4096);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), 0);
	apple_sftl_free(sftl);
	sftl = NULL;
	for (i = 1; i < 3; i++) {
		memset(page->data, 'h', sizeof(page->data));
		for (j = 0; j < 4; j++)
			sftl_test_meta(page->oob + j * APPLE_SFTL_META, 2, 1,
				       TEST_APPEND_FIRST + 4 * i + j, 15625000 + 4 * i + j);
		KUNIT_ASSERT_EQ(test, sftl_test_program_page(f, 0, 0, 5, i, page->data,
							     page->oob), 0);
		KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		apple_sftl_free(sftl);
		sftl = NULL;
	}
}

/* A TRIM with flag 1, open or closed, loads on 64 GB as on the iPhone 5. */
static void sftl_test_trim_flag1_on_64gb(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct sftl_test_page *page = kunit_kzalloc(test, sizeof(*page), GFP_KERNEL);
	struct apple_sftl *sftl = NULL;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, page);
	put_unaligned_le32(1, page->data);
	put_unaligned_le32(2, page->data + 8);
	for (i = 0; i < 4; i++)
		sftl_test_meta(page->oob + i * APPLE_SFTL_META, 2, 0,
			       TEST_APPEND_FIRST + i, 0xffff0001);
	KUNIT_ASSERT_EQ(test, sftl_test_program_page(f, 0, 0, 5, 0, page->data, page->oob), 0);
	memset(page->data, 'n', sizeof(page->data));
	for (i = 0; i < 4; i++)
		sftl_test_meta(page->oob + i * APPLE_SFTL_META, 1, 0,
			       TEST_APPEND_FIRST + 4 + i, TEST_APPEND_BASE + i);
	KUNIT_ASSERT_EQ(test, sftl_test_program_page(f, 0, 0, 5, 1, page->data, page->oob), 0);
	/* With flag 0 the same medium, including the later data page, loads. */
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_free(sftl);

	page = sftl_test_written(f, 0, 0, 0);
	KUNIT_ASSERT_NOT_NULL(test, page);
	for (i = 0; i < 4; i++)
		page->oob[i * APPLE_SFTL_META + 1] = 1;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_free(sftl);
}

static void sftl_test_closed_trim_flag1_on_64gb(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_CLOSED_TRIM_FLAG0);
	struct apple_sftl *sftl = NULL;

	KUNIT_ASSERT_NOT_NULL(test, f);
	/* A flag-0 TRIM in the closed block's summary loads. */
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_free(sftl);
	sftl = NULL;
	f->fault = SFTL_CLOSED_TRIM_FLAG1;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_free(sftl);
}

static void sftl_test_append_scans_entire_candidate(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	f->dirty_candidate = true;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	memset(data, 'B', 4096);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), 0);
	KUNIT_EXPECT_PTR_EQ(test, sftl_test_written(f, 0, 0, 0), NULL);
	KUNIT_ASSERT_NOT_NULL(test, sftl_test_written(f, 1, 0, 0));
	KUNIT_EXPECT_EQ(test, f->programs, 1U);
	KUNIT_EXPECT_EQ(test, f->program_outside, 0U);
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, data), 0);
	sftl_test_expect_fill(test, data, 'B');
	apple_sftl_free(sftl);
}

static void sftl_test_append_reserves_vfl_members(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	f->vfl_candidate = true;
	f->append_candidates = 0;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	memset(data, 'V', 4096);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), 0);
	KUNIT_EXPECT_PTR_EQ(test, sftl_test_written(f, 3, 0, 0), NULL);
	KUNIT_ASSERT_NOT_NULL(test, sftl_test_written(f, 4, 0, 0));
	KUNIT_EXPECT_EQ(test, f->programs, 1U);
	KUNIT_EXPECT_EQ(test, f->program_outside, 0U);
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, data), 0);
	sftl_test_expect_fill(test, data, 'V');
	apple_sftl_free(sftl);
}

static void sftl_test_append_closes_at_sequence_limit(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	const u64 limit = (1ULL << 48) - 1;
	u8 *data = kunit_kmalloc(test, 16384, GFP_KERNEL);
	unsigned int programs;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	f->sequence_bias = limit - TEST_APPEND_FIRST - 479;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_ASSERT_EQ(test, sftl_test_fill_append(sftl, data), 0);
	programs = f->programs;
	KUNIT_EXPECT_EQ(test, programs, 128U);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.sequence, limit);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), -EOVERFLOW);
	KUNIT_EXPECT_EQ(test, f->programs, programs);
	KUNIT_EXPECT_EQ(test, apple_sftl_flush(sftl), 0);
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.sequence, limit);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE + 479, data), 0);
	sftl_test_expect_fill(test, data, 120);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), -EOVERFLOW);
	KUNIT_EXPECT_EQ(test, f->programs, programs);
	apple_sftl_free(sftl);
}

static void sftl_test_append_no_space_keeps_reads(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	f->append_candidates = 0;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	memset(data, 'N', 4096);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), -ENOSPC);
	KUNIT_EXPECT_EQ(test, f->programs, 0U);
	KUNIT_EXPECT_EQ(test, apple_sftl_read(sftl, 0, data), 0);
	sftl_test_expect_fill(test, data, 'C');
	apple_sftl_free(sftl);
}

static void sftl_test_append_refuses_sequence_floor_gap(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_ALLOCATION_FLOOR);
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	memset(data, 'S', 4096);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, f->programs, 0U);
	KUNIT_EXPECT_EQ(test, apple_sftl_read(sftl, 0, data), 0);
	sftl_test_expect_fill(test, data, 'C');
	apple_sftl_free(sftl);
}

static void sftl_test_append_rejects_invalid_window(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, 16384, GFP_KERNEL);
	unsigned int reads;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	reads = f->reads;
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 0), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, data, 5), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, 15625000, data, 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, 15624999, data, 2), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE, NULL, 1), -EINVAL);
	KUNIT_EXPECT_EQ(test, f->reads, reads);
	KUNIT_EXPECT_EQ(test, f->programs, 0U);
	apple_sftl_free(sftl);
}

/* Block 7 is the single-lane staging destination in this fixture. */
static int sftl_test_stage_read(void *priv, u32 addr, struct apple_sftl_gc_page *page)
{
	struct sftl_fixture *f = priv;
	u32 chunk = addr - 7 * TEST_STRIDE;
	u8 status;
	int ret;

	if (chunk >= 512 || (chunk & 3))
		return -ERANGE;
	ret = sftl_test_read_page(f, 0, 0, 7, chunk / 4, false, page->data, page->oob, &status);
	if (!ret && status == 0x40 && f->corrupt_stage_readback == chunk / 4 + 1)
		page->data[APPLE_PPN_PAGE_SIZE - 1] ^= 1;
	return ret;
}

static int sftl_test_stage_program(void *priv, u32 addr, const struct apple_sftl_gc_page *page)
{
	u32 chunk = addr - 7 * TEST_STRIDE;

	if (chunk >= 512 || (chunk & 3))
		return -ERANGE;
	return sftl_test_program_page(priv, 0, 0, 7, chunk / 4, page->data, page->oob);
}

static const struct apple_sftl_gc_io sftl_test_stage_io = {
	.read = sftl_test_stage_read,
	.program = sftl_test_stage_program,
};

/* Make the saved map span two physical program units by splitting its
 * unmapped tail. The first three map fragments leave logical space uncovered.
 * Both checkpoint generations are visible to every subsequent cold load.
 */
static int sftl_test_second_generation(struct sftl_fixture *f)
{
	struct apple_sftl_snapshot *snapshot = NULL, map;
	struct apple_sftl_checkpoint *image = NULL, *readback = NULL;
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_extent *runs, *tail;
	const u32 split = 1533, block = 7;
	u32 last, i;
	int ret;

	f->checkpoint_slot = true;
	f->show_staged = true;
	ret = apple_sftl_load(&f->provider, &sftl);
	if (ret)
		return ret;
	ret = apple_sftl_snapshot(sftl, 65536, &snapshot);
	apple_sftl_free(sftl);
	if (ret)
		return ret;
	map = *snapshot;
	last = map.nr_runs - 1;
	tail = &map.runs[last];
	if (tail->provider != APPLE_SFTL_NO_ADDRESS || tail->length <= split) {
		ret = -EINVAL;
		goto out;
	}
	runs = kunit_kcalloc(f->test, map.nr_runs + split, sizeof(*runs), GFP_KERNEL);
	if (!runs) {
		ret = -ENOMEM;
		goto out;
	}
	memcpy(runs, map.runs, last * sizeof(*runs));
	for (i = 0; i <= split; i++)
		runs[last + i] = (struct apple_sftl_extent) {
			.logical = tail->logical + i, .provider = APPLE_SFTL_NO_ADDRESS,
			.length = i == split ? tail->length - split : 1,
		};
	map.runs = runs;
	map.nr_runs += split;
	ret = apple_sftl_checkpoint_build(&map, &block, 1, 8, &image);
	if (ret)
		goto out;
	if (image->count != 8 || image->first_sequence != map.sequence + 1) {
		ret = -EINVAL;
		goto out;
	}
	ret = apple_sftl_checkpoint_stage(image, block, 1, &sftl_test_stage_io, f, &readback);
	if (ret) {
		if (readback)
			ret = -EINVAL;
	} else if (!readback || readback->count != image->count ||
		   memcmp(readback->records, image->records, image->count * sizeof(*image->records))) {
		ret = -EBADMSG;
	}
out:
	apple_sftl_checkpoint_free(readback);
	apple_sftl_checkpoint_free(image);
	apple_sftl_snapshot_free(snapshot);
	return ret;
}

static void sftl_test_context_power_cuts(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct sftl_test_page *saved[2];
	u8 *data = kunit_kmalloc(test, APPLE_SFTL_CHUNK, GFP_KERNEL);
	unsigned int cut;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, sftl_test_second_generation(f), 0);
	memcpy(saved, f->written[2], sizeof(saved));
	for (cut = 0; cut <= 2; cut++) {
		struct apple_sftl_info info;
		struct apple_sftl *sftl = NULL;

		f->written[2][0] = cut ? saved[0] : NULL;
		f->written[2][1] = cut == 2 ? saved[1] : NULL;
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		apple_sftl_get_info(sftl, &info);
		KUNIT_EXPECT_EQ(test, info.checkpoint_sequence,
				cut == 2 ? TEST_APPEND_FIRST + 7 : TEST_CHECKPOINT);
		KUNIT_EXPECT_EQ(test, info.sequence, TEST_APPEND_FIRST - 1 + 4 * cut);
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 0, data), 0);
		sftl_test_expect_fill(test, data, 'C');
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 2, data), 0);
		sftl_test_expect_fill(test, data, 'G');
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 6, data), 0);
		sftl_test_expect_fill(test, data, 6);
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 2000, data), 0);
		sftl_test_expect_fill(test, data, 0);
		KUNIT_EXPECT_EQ(test, f->programs, 2U);
		KUNIT_EXPECT_EQ(test, f->erases, 0U);
		apple_sftl_free(sftl);
	}
}

static void sftl_test_context_stage_failures(struct kunit *test)
{
	enum { BEFORE_PROGRAM, UNCERTAIN_PROGRAM, CORRUPT_READBACK };
	unsigned int page, fault;

	/* Losing power before either page, or losing its completion status,
	 * leaves different bytes on the medium. Reload only what reached NAND.
	 */
	for (page = 1; page <= 2; page++) {
		for (fault = BEFORE_PROGRAM; fault <= CORRUPT_READBACK; fault++) {
			struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
			struct apple_sftl *sftl = NULL;
			struct apple_sftl_info info;
			u8 *data = kunit_kmalloc(test, APPLE_SFTL_CHUNK, GFP_KERNEL);
			unsigned int persisted = fault == BEFORE_PROGRAM ? page - 1 : page;

			KUNIT_ASSERT_NOT_NULL(test, f);
			KUNIT_ASSERT_NOT_NULL(test, data);
			if (fault == CORRUPT_READBACK) {
				f->corrupt_stage_readback = page;
			} else {
				f->fail_program = page;
				f->uncertain_program = fault == UNCERTAIN_PROGRAM;
			}
			KUNIT_EXPECT_LT(test, sftl_test_second_generation(f), 0);
			KUNIT_EXPECT_EQ(test, f->programs, page);
			KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
			apple_sftl_get_info(sftl, &info);
			KUNIT_EXPECT_EQ(test, info.checkpoint_sequence,
					persisted == 2 ? TEST_APPEND_FIRST + 7 : TEST_CHECKPOINT);
			KUNIT_EXPECT_EQ(test, info.sequence, TEST_APPEND_FIRST - 1 + persisted * 4);
			KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 2, data), 0);
			sftl_test_expect_fill(test, data, 'G');
			KUNIT_EXPECT_EQ(test, f->programs, page);
			KUNIT_EXPECT_EQ(test, f->erases, 0U);
			apple_sftl_free(sftl);
		}
	}
}

static void sftl_test_checkpoint_stage_protects_tail(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct sftl_test_page *dirty = kunit_kmalloc(test, sizeof(*dirty), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, dirty);
	memset(dirty, 0xff, sizeof(*dirty));
	dirty->data[sizeof(dirty->data) - 1] = 0;
	KUNIT_ASSERT_EQ(test, sftl_test_program_page(f, 0, 0, 7, 127, dirty->data, dirty->oob), 0);
	KUNIT_EXPECT_EQ(test, sftl_test_second_generation(f), -EBADMSG);
	KUNIT_EXPECT_EQ(test, f->programs, 1U);
	KUNIT_EXPECT_PTR_EQ(test, sftl_test_written(f, 2, 0, 0), NULL);
	KUNIT_ASSERT_NOT_NULL(test, sftl_test_written(f, 2, 0, 127));
	KUNIT_EXPECT_EQ(test, sftl_test_written(f, 2, 0, 127)->data[sizeof(dirty->data) - 1], 0);
	KUNIT_EXPECT_EQ(test, f->erases, 0U);
}

static void sftl_test_context_torn_append_replay(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	struct sftl_test_page *written;
	u8 *data = kunit_kmalloc(test, APPLE_SFTL_CHUNK, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, sftl_test_second_generation(f), 0);
	f->written[2][1] = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	memset(data, 'W', APPLE_SFTL_CHUNK);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 2, data, 1), 0);
	apple_sftl_free(sftl);
	written = sftl_test_written(f, 0, 0, 0);
	KUNIT_ASSERT_NOT_NULL(test, written);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(written->oob) >> 16, TEST_APPEND_FIRST + 4);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.checkpoint_sequence, TEST_CHECKPOINT);
	KUNIT_EXPECT_EQ(test, info.sequence, TEST_APPEND_FIRST + 7);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 2, data), 0);
	sftl_test_expect_fill(test, data, 'W');
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 6, data), 0);
	sftl_test_expect_fill(test, data, 6);
	KUNIT_EXPECT_EQ(test, f->programs, 3U);
	KUNIT_EXPECT_EQ(test, f->erases, 0U);
	apple_sftl_free(sftl);
}

static void sftl_test_reject_corrupt_generation(struct kunit *test)
{
	enum { BAD_CURSOR, DUPLICATE_STAMP, MISSING_STAMP, ORPHAN_PAYLOAD, NO_COMPLETE, DATA_GAP };
	unsigned int fault;

	for (fault = BAD_CURSOR; fault <= DATA_GAP; fault++) {
		struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
		struct apple_sftl *sftl = NULL;
		struct sftl_test_page *page;
		u8 *meta;

		KUNIT_ASSERT_NOT_NULL(test, f);
		KUNIT_ASSERT_EQ(test, sftl_test_second_generation(f), 0);
		f->written[2][1] = NULL;
		page = f->written[2][0];
		meta = page->oob + 3 * APPLE_SFTL_META;
		switch (fault) {
		case BAD_CURSOR:
			put_unaligned_le32(17, page->data + APPLE_SFTL_CHUNK);
			break;
		case DUPLICATE_STAMP:
			memcpy(meta, meta - APPLE_SFTL_META, APPLE_SFTL_META);
			break;
		case MISSING_STAMP:
			put_unaligned_le64((TEST_APPEND_FIRST + 4) << 16 | 0x041f, meta);
			break;
		case ORPHAN_PAYLOAD:
			memset(meta, 0xff, APPLE_SFTL_META);
			break;
		case NO_COMPLETE:
			f->fault = SFTL_INCOMPLETE_CONTEXT;
			break;
		case DATA_GAP:
			f->fault = SFTL_JOURNAL_GAP;
			break;
		}
		KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
		KUNIT_EXPECT_PTR_EQ(test, sftl, NULL);
		KUNIT_EXPECT_EQ(test, f->programs, 2U);
		KUNIT_EXPECT_EQ(test, f->erases, 0U);
		apple_sftl_free(sftl);
	}
}

static void sftl_test_checkpoint_cold_roundtrip(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl_snapshot *before = NULL, *after = NULL;
	struct apple_sftl_checkpoint *checkpoint = NULL;
	struct apple_sftl *sftl = NULL;
	bool mapped[8];
	u32 blocks[] = { 1 };
	u32 block;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_snapshot(sftl, 1, &before), -ENOSPC);
	KUNIT_EXPECT_PTR_EQ(test, before, NULL);
	KUNIT_ASSERT_EQ(test, apple_sftl_snapshot(sftl, 65536, &before), 0);
	for (block = 0; block < ARRAY_SIZE(mapped); block++)
		mapped[block] = apple_sftl_block_has_live_mapping(sftl, block);
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_checkpoint_build(before, blocks, 1, 16, &checkpoint), 0);
	f->checkpoint = checkpoint;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_snapshot(sftl, 65536, &after), 0);
	KUNIT_EXPECT_EQ(test, after->checkpoint_sequence, checkpoint->sequence);
	KUNIT_EXPECT_EQ(test, after->nr_runs, before->nr_runs);
	KUNIT_EXPECT_MEMEQ(test, after->runs, before->runs,
			   before->nr_runs * sizeof(*before->runs));
	KUNIT_EXPECT_MEMEQ(test, after->opaque[0].data, before->opaque[0].data, 4096);
	for (block = 0; block < ARRAY_SIZE(mapped); block++)
		KUNIT_EXPECT_EQ(test, apple_sftl_block_has_live_mapping(sftl, block),
				mapped[block]);
	apple_sftl_free(sftl);
	apple_sftl_snapshot_free(after);
	apple_sftl_snapshot_free(before);
	apple_sftl_checkpoint_free(checkpoint);
}

/* Place the final internal key in the old block. Exported disk reads
 * cannot see this key, but the allocation map still has to protect it.
 */
static int sftl_test_gc_internal_key(struct sftl_fixture *f,
				     struct apple_sftl_snapshot *map)
{
	struct sftl_test_page *page = sftl_test_written(f, 0, 0, 0);
	struct sftl_test_page *footer = sftl_test_written(f, 0, 0, 120);
	struct apple_sftl_extent *runs, *last;

	if (!page || !footer || get_unaligned_le32(footer->data + 12) != 480)
		return -EINVAL;
	put_unaligned_le32(TEST_LOGICAL_PAGES - 1, page->oob + 8);
	memcpy(footer->data + 16, footer->data, 16);
	put_unaligned_le32(TEST_LOGICAL_PAGES - 1, footer->data + 8);
	put_unaligned_le32(1, footer->data + 12);
	put_unaligned_le32(1, footer->data + 16);
	put_unaligned_le32(TEST_APPEND_BASE + 1, footer->data + 24);
	put_unaligned_le32(479, footer->data + 28);

	runs = kunit_kcalloc(f->test, map->nr_runs + 1, sizeof(*runs), GFP_KERNEL);
	if (!runs)
		return -ENOMEM;
	memcpy(runs, map->runs, map->nr_runs * sizeof(*runs));
	last = &runs[map->nr_runs - 1];
	if (last->provider != APPLE_SFTL_NO_ADDRESS || last->length < 2)
		return -EINVAL;
	last->length--;
	runs[map->nr_runs++] = (struct apple_sftl_extent) {
		.logical = TEST_LOGICAL_PAGES - 1, .length = 1, .provider = 5 * TEST_STRIDE,
	};
	map->runs = runs;
	return 0;
}

enum sftl_test_gc_checkpoint {
	GC_NO_CHECKPOINT,
	GC_CHECKPOINT_BEFORE_OVERWRITE,
	GC_CHECKPOINT_AFTER_OVERWRITE,
	GC_CHECKPOINT_WITH_INTERNAL_KEY,
};

static int sftl_test_gc_save(struct sftl_fixture *f, struct apple_sftl *sftl,
			     bool internal_key)
{
	struct apple_sftl_snapshot *snapshot = NULL, map;
	u32 blocks[] = { 1, 7 };
	int ret;

	ret = apple_sftl_snapshot(sftl, 65536, &snapshot);
	if (ret)
		return ret;
	map = *snapshot;
	if (internal_key)
		ret = sftl_test_gc_internal_key(f, &map);
	if (!ret)
		ret = apple_sftl_checkpoint_build(&map, blocks, f->checkpoint_slot ? 2 : 1, 16,
						  &f->checkpoint);
	apple_sftl_snapshot_free(snapshot);
	return ret;
}

/* Write two complete generations onto the only two available blocks.
 * Block 6 supersedes all the user data in block 5. The saved checkpoint is
 * an input to the test; normal writes perform the subsequent erase and reuse.
 */
static int sftl_test_gc_medium(struct sftl_fixture *f, u8 *data,
			       enum sftl_test_gc_checkpoint checkpoint)
{
	struct apple_sftl *sftl = NULL;
	unsigned int i;
	int ret;

	f->append_candidates = 2;
	ret = apple_sftl_load(&f->provider, &sftl);
	if (ret)
		return ret;
	ret = sftl_test_fill_append(sftl, data);
	if (ret)
		goto out;
	if (checkpoint == GC_CHECKPOINT_BEFORE_OVERWRITE) {
		ret = sftl_test_gc_save(f, sftl, false);
		if (ret)
			goto out;
		apple_sftl_free(sftl);
		ret = apple_sftl_load(&f->provider, &sftl);
		if (ret)
			return ret;
	}
	memset(data, 'L', APPLE_PPN_PAGE_SIZE);
	for (i = 0; i < TEST_APPEND_PROGRAMS; i++) {
		ret = apple_sftl_write(sftl, TEST_APPEND_BASE + 4 * i, data, 4);
		if (ret)
			goto out;
	}
	if (checkpoint == GC_CHECKPOINT_AFTER_OVERWRITE || checkpoint == GC_CHECKPOINT_WITH_INTERNAL_KEY)
		ret = sftl_test_gc_save(f, sftl, checkpoint == GC_CHECKPOINT_WITH_INTERNAL_KEY);
out:
	apple_sftl_free(sftl);
	return ret;
}

static void sftl_test_gc_reuses_obsolete_block(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	u32 new_key = TEST_APPEND_BASE + 480;
	unsigned int page;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, sftl_test_gc_medium(f, data, GC_CHECKPOINT_AFTER_OVERWRITE), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	memset(data, 'R', 4096);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, new_key, data, 1), -ENOSPC);
	apple_sftl_free(sftl);
	f->ops.erase_block = sftl_test_erase_block;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, new_key, data, 1), 0);
	KUNIT_EXPECT_EQ(test, f->erases, 1U);
	KUNIT_ASSERT_NOT_NULL(test, sftl_test_written(f, 0, 0, 0));
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(sftl_test_written(f, 0, 0, 0)->oob + 8),
			new_key);
	KUNIT_EXPECT_EQ(test, apple_sftl_flush(sftl), 0);
	apple_sftl_free(sftl);

	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, new_key, data), 0);
	sftl_test_expect_fill(test, data, 'R');
	for (page = 0; page < 480; page++) {
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE + page, data), 0);
		sftl_test_expect_fill(test, data, 'L');
	}
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 0, data), 0);
	sftl_test_expect_fill(test, data, 'C');
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 2, data), 0);
	sftl_test_expect_fill(test, data, 'G');
	apple_sftl_free(sftl);
	apple_sftl_checkpoint_free(f->checkpoint);
}

/* Apple also writes a one-page footer with sparse sequence allocation.
 * Model an older generation, followed later by all the mapped data.
 */
static void sftl_test_gc_short_native_footer(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	struct sftl_test_page *p;
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	unsigned int page, chunk;
	u64 base = 10;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	f->sequence_bias = 2048;
	KUNIT_ASSERT_EQ(test, sftl_test_gc_medium(f, data, GC_CHECKPOINT_AFTER_OVERWRITE), 0);
	for (page = 0; page < 127; page++) {
		p = sftl_test_written(f, 0, 0, page);
		KUNIT_ASSERT_NOT_NULL(test, p);
		for (chunk = 0; chunk < 4; chunk++) {
			u32 slot = page * 4 + chunk;
			u64 sequence = base + slot + (slot >= 480 ? 8 : 0);

			sftl_test_meta(p->oob + 16 * chunk, 1, 0, sequence,
				       TEST_APPEND_BASE + slot % 480);
		}
	}
	p = sftl_test_written(f, 0, 0, 127);
	KUNIT_ASSERT_NOT_NULL(test, p);
	memset(p->data, 0, sizeof(p->data));
	put_unaligned_le32(TEST_APPEND_BASE, p->data + 8);
	put_unaligned_le32(480, p->data + 12);
	put_unaligned_le32(488, p->data + 16);
	put_unaligned_le32(TEST_APPEND_BASE, p->data + 24);
	put_unaligned_le32(28, p->data + 28);
	for (chunk = 0; chunk < 4; chunk++) {
		u8 *meta = p->oob + 16 * chunk;

		sftl_test_meta(meta, 0x1c, 8, base, 516);
		put_unaligned_le16(4, meta + 12);
		put_unaligned_le16(0xffff, meta + 14);
	}
	f->ops.erase_block = sftl_test_erase_block;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	memset(data, 'S', 4096);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 480, data, 1), 0);
	KUNIT_EXPECT_EQ(test, f->erases, 1U);
	apple_sftl_free(sftl);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE + 480, data), 0);
	sftl_test_expect_fill(test, data, 'S');
	apple_sftl_free(sftl);
	apple_sftl_checkpoint_free(f->checkpoint);
}

static void sftl_test_gc_preserves_protected_blocks(struct kunit *test)
{
	static const enum sftl_test_gc_checkpoint cases[] = {
		GC_NO_CHECKPOINT,              /* Needed to replay the journal */
		GC_CHECKPOINT_BEFORE_OVERWRITE, /* Still live in the durable map */
		GC_CHECKPOINT_WITH_INTERNAL_KEY,
		GC_CHECKPOINT_AFTER_OVERWRITE,  /* Closed footer hides a newer record */
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
		struct apple_sftl *sftl = NULL;
		u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
		unsigned int programs;

		KUNIT_ASSERT_NOT_NULL(test, f);
		KUNIT_ASSERT_NOT_NULL(test, data);
		KUNIT_ASSERT_EQ(test, sftl_test_gc_medium(f, data, cases[i]), 0);
		if (cases[i] == GC_CHECKPOINT_AFTER_OVERWRITE) {
			struct sftl_test_page *p = sftl_test_written(f, 0, 0, 64);

			KUNIT_ASSERT_NOT_NULL(test, p);
			sftl_test_meta(p->oob, 2, 0, f->checkpoint->sequence + 1, 0xffff0001);
		}
		f->ops.erase_block = sftl_test_erase_block;
		programs = f->programs;
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		KUNIT_EXPECT_LT(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 480, data, 1), 0);
		KUNIT_EXPECT_EQ(test, f->erases, 0U);
		KUNIT_EXPECT_EQ(test, f->programs, programs);
		apple_sftl_free(sftl);
		apple_sftl_checkpoint_free(f->checkpoint);
	}
}

static void sftl_test_context_pins_fallback_blocks(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl_snapshot *snapshot = NULL;
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	struct sftl_test_page *last;
	unsigned int cut, programs;
	u64 newest;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	f->checkpoint_slot = true;
	KUNIT_ASSERT_EQ(test, sftl_test_gc_medium(f, data, GC_CHECKPOINT_BEFORE_OVERWRITE), 0);
	KUNIT_ASSERT_EQ(test, sftl_test_second_generation(f), 0);
	last = f->written[2][1];
	newest = get_unaligned_le64(last->oob + 3 * APPLE_SFTL_META) >> 16;
	programs = f->programs;
	f->ops.erase_block = sftl_test_erase_block;
	for (cut = 1; cut <= 2; cut++) {
		unsigned int erases = f->erases;

		f->written[2][1] = cut == 2 ? last : NULL;
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		KUNIT_ASSERT_EQ(test, apple_sftl_snapshot(sftl, 65536, &snapshot), 0);
		KUNIT_EXPECT_EQ(test, snapshot->checkpoint_sequence,
				cut == 2 ? newest : f->checkpoint->sequence);
		KUNIT_EXPECT_EQ(test, snapshot->sequence, newest - (2 - cut) * 4);
		apple_sftl_snapshot_free(snapshot);
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, data), 0);
		sftl_test_expect_fill(test, data, 'L');
		/*
		 * The older saved map still refers to block 5, now fully
		 * superseded. A cut generation's site is erased first
		 * (torn_context_loses), which this medium refuses.
		 */
		if (cut == 2)
			KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 480,
							       data, 1), -ENOSPC);
		else
			KUNIT_EXPECT_LT(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 480,
							       data, 1), 0);
		KUNIT_EXPECT_EQ(test, f->programs, programs);
		KUNIT_EXPECT_EQ(test, f->erases - erases, cut == 1 ? 1U : 0U);
		apple_sftl_free(sftl);
	}
	apple_sftl_checkpoint_free(f->checkpoint);
}

static void sftl_test_gc_erase_failure(struct kunit *test)
{
	static const struct {
		unsigned int pages;
		bool fails;
	} outcome[] = {
		{ 0, true }, { 64, true }, { 128, true },
		{ 64, false }, /* A false success cannot bypass blank readback. */
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(outcome); i++) {
		struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
		struct apple_sftl *sftl = NULL;
		u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
		unsigned int programs;

		KUNIT_ASSERT_NOT_NULL(test, f);
		KUNIT_ASSERT_NOT_NULL(test, data);
		KUNIT_ASSERT_EQ(test, sftl_test_gc_medium(f, data, GC_CHECKPOINT_AFTER_OVERWRITE), 0);
		f->ops.erase_block = sftl_test_erase_block;
		f->fail_erase = outcome[i].fails;
		f->erase_pages = outcome[i].pages;
		programs = f->programs;
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		KUNIT_EXPECT_LT(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 480, data, 1), 0);
		KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 480, data, 1), -EIO);
		KUNIT_EXPECT_EQ(test, f->erases, 1U);
		KUNIT_EXPECT_EQ(test, f->programs, programs);
		apple_sftl_free(sftl);
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE + 480, data), 0);
		sftl_test_expect_fill(test, data, 0);
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE, data), 0);
		sftl_test_expect_fill(test, data, 'L');
		if (outcome[i].pages == 64) {
			f->fail_erase = false;
			KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 480,
							       data, 1), -ENOSPC);
			KUNIT_EXPECT_EQ(test, f->erases, 1U);
			KUNIT_EXPECT_EQ(test, f->programs, programs);
		}
		apple_sftl_free(sftl);
		apple_sftl_checkpoint_free(f->checkpoint);
	}
}

/* The saved map still owns five slots at the end of closed block 5.
 * Block 6 is the only remaining blank block.
 */
static int sftl_test_gc_live_medium(struct sftl_fixture *f, u8 *data)
{
	struct apple_sftl *sftl = NULL;
	unsigned int i;
	int ret;

	f->append_candidates = 2;
	f->checkpoint_slot = true;
	ret = apple_sftl_load(&f->provider, &sftl);
	if (ret)
		return ret;
	for (i = 0; i < TEST_APPEND_PROGRAMS - 1; i++) {
		memset(data, i + 1, 4096);
		ret = apple_sftl_write(sftl, TEST_APPEND_BASE, data, 1);
		if (ret)
			goto out;
	}
	for (i = 0; i < 4; i++)
		memset(data + i * 4096, 120 + i, 4096);
	ret = apple_sftl_write(sftl, TEST_APPEND_BASE + 1, data, 4);
	if (!ret)
		ret = sftl_test_gc_save(f, sftl, false);
out:
	apple_sftl_free(sftl);
	return ret;
}

static void sftl_test_gc_preserves_last_blank_capacity(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, sftl_test_gc_live_medium(f, data), 0);
	f->ops.erase_block = sftl_test_erase_block;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	/* Without a checkpoint writer, all 480 foreground pages must fit. */
	memset(data, 'W', APPLE_PPN_PAGE_SIZE);
	for (i = 0; i < TEST_APPEND_PROGRAMS; i++)
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5 + 4 * i,
						       data, 4), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 485, data, 1), -ENOSPC);
	KUNIT_EXPECT_EQ(test, f->programs, 256U);
	KUNIT_EXPECT_EQ(test, f->erases, 0U);
	apple_sftl_free(sftl);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	for (i = 0; i < 5; i++) {
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE + i, data), 0);
		sftl_test_expect_fill(test, data, 119 + i);
	}
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE + 484, data), 0);
	sftl_test_expect_fill(test, data, 'W');
	apple_sftl_free(sftl);
	apple_sftl_checkpoint_free(f->checkpoint);
}

static int sftl_test_gc_reserve(void *priv, u32 *blocks, u32 *nr_blocks)
{
	struct sftl_fixture *f = priv;

	if (f->fail_reserve_once) {
		f->fail_reserve_once = false;
		return -ENOMEM;
	}
	if (!f->checkpoint_slot || f->checkpoint_published || !*nr_blocks)
		return -ENOSPC;
	blocks[0] = 7;
	*nr_blocks = 1;
	return 0;
}

/* This fixture has two context slots with an atomic selection switch. Read
 * the new slot through the NAND provider, independently of the submitted image.
 */
static int sftl_test_gc_install(void *priv, const struct apple_sftl_checkpoint *image,
				struct apple_sftl_checkpoint **out)
{
	struct sftl_fixture *f = priv;
	struct apple_sftl_checkpoint *readback;
	struct sftl_test_page *page;
	unsigned int i;
	u8 status;
	int ret;

	f->installs++;
	*out = NULL;
	if (image->count != 4 || get_unaligned_le32(image->records[0].data + 4) != 7)
		return -EINVAL;
	page = kunit_kmalloc(f->test, sizeof(*page), GFP_KERNEL);
	if (!page)
		return -ENOMEM;
	for (i = 0; i < 4; i++) {
		memcpy(page->data + i * 4096, image->records[i].data, 4096);
		memcpy(page->oob + i * 16, image->records[i].meta, 16);
	}
	ret = sftl_test_program_page(f, 0, 0, 7, 0, page->data, page->oob);
	if (ret || f->commit == SFTL_COMMIT_IO_ERROR)
		return ret ? ret : -EIO;
	f->show_staged = true;
	ret = sftl_test_read_page(f, 0, 0, 7, 0, false, page->data, page->oob, &status);
	f->show_staged = false;
	if (ret || status != 0x40)
		return ret ? ret : -EIO;
	readback = kzalloc(sizeof(*readback), GFP_KERNEL);
	if (!readback)
		return -ENOMEM;
	readback->records = kcalloc(4, sizeof(*readback->records), GFP_KERNEL);
	if (!readback->records) {
		kfree(readback);
		return -ENOMEM;
	}
	readback->count = 4;
	readback->first_sequence = get_unaligned_le64(page->oob) >> 16;
	readback->sequence = get_unaligned_le64(page->oob + 48) >> 16;
	for (i = 0; i < 4; i++) {
		memcpy(readback->records[i].data, page->data + i * 4096, 4096);
		memcpy(readback->records[i].meta, page->oob + i * 16, 16);
	}
	if (f->commit == SFTL_COMMIT_BAD_READBACK)
		readback->records[0].data[64] ^= 1;
	f->checkpoint_published = f->commit == SFTL_COMMIT_OK;
	*out = readback;
	return 0;
}

static const struct apple_sftl_checkpoint_ops sftl_test_gc_ops = {
	.reserve = sftl_test_gc_reserve,
	.install = sftl_test_gc_install,
};

static void sftl_test_gc_relocated_data(struct kunit *test, struct apple_sftl *sftl,
				u8 *data, u8 foreground)
{
	unsigned int i;

	for (i = 0; i < 5; i++) {
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE + i, data), 0);
		sftl_test_expect_fill(test, data, 119 + i);
	}
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_APPEND_BASE + 5, data), 0);
	sftl_test_expect_fill(test, data, foreground);
}

/* Build a 96-record saved context from actual ordinary writes. The native
 * shape has four chunks of base and a full padded batch of 64 map records.
 * The old two-lane context really has records on both lanes.
 */
static int sftl_test_native_context(struct sftl_fixture *f)
{
	struct apple_sftl_snapshot *snapshot = NULL, map;
	struct apple_sftl_checkpoint *image = NULL;
	struct apple_sftl *sftl = NULL;
	const u32 blocks[] = { 1, 7 };
	int ret;

	ret = apple_sftl_load(&f->provider, &sftl);
	if (ret)
		return ret;
	ret = apple_sftl_snapshot(sftl, 65536, &snapshot);
	apple_sftl_free(sftl);
	if (ret)
		return ret;
	map = *snapshot;
	map.nr_opaque = 32;
	map.opaque = kvzalloc(array_size(map.nr_opaque, sizeof(*map.opaque)), GFP_KERNEL);
	if (!map.opaque) {
		ret = -ENOMEM;
		goto out;
	}
	apple_sftl_test_native_prefix(map.opaque);
	map.opaque[8].data[8 * blocks[0]] = 7;
	map.opaque[8].data[8 * blocks[1]] = 7;
	map.opaque[8].data[8 * 5] = 3;
	map.opaque[8].data[8 * 5 + 1] = 64;
	map.opaque[8].data[8 * 6] = 1;
	if (f->native_group) {
		map.opaque[8].data[8 * TEST_NATIVE_ACTIVE] = 1;
		map.opaque[8].data[8 * TEST_NATIVE_SPARE] = 1;
	}
	put_unaligned_le32(9, map.opaque[28].data + 5 * sizeof(u32));
	ret = apple_sftl_checkpoint_build(&map, blocks, 2, 96, &image);
	kvfree(map.opaque);
	if (ret)
		goto out;
	if (image->count != 96) {
		apple_sftl_checkpoint_free(image);
		ret = -EINVAL;
		goto out;
	}
	apple_sftl_checkpoint_free(f->checkpoint);
	f->checkpoint = image;
	f->show_staged = true;
out:
	apple_sftl_snapshot_free(snapshot);
	return ret;
}

static int sftl_test_native_medium(struct sftl_fixture *f, u8 *data)
{
	int ret = sftl_test_gc_live_medium(f, data);

	f->native_group = true;
	f->native_reservations[0] = TEST_NATIVE_ACTIVE;
	f->native_reservations[1] = TEST_NATIVE_SPARE;
	return ret ? ret : sftl_test_native_context(f);
}

static int sftl_test_reserve_native(void *priv, u32 *blocks, u32 *count)
{
	struct sftl_fixture *f = priv;

	if (f->native_reserve_error)
		return f->native_reserve_error;
	if (*count < ARRAY_SIZE(f->native_reservations))
		return -ENOSPC;
	memcpy(blocks, f->native_reservations, sizeof(f->native_reservations));
	*count = ARRAY_SIZE(f->native_reservations);
	return 0;
}

/* Only this synthetic medium authorizes the remaining stream/role state. */
static int sftl_test_prepare_native(void *priv, struct apple_sftl_context_record *records,
				    u32 count, const struct apple_sftl_snapshot *map,
				    u32 victim, u32 landing, const u32 blocks[2])
{
	struct sftl_fixture *f = priv;

	f->native_policy_calls++;
	if (count != 32 || !map->nr_runs || records[0].meta[1] != 1 ||
	    blocks[0] != TEST_NATIVE_ACTIVE || blocks[1] != TEST_NATIVE_SPARE ||
	    victim != 5 || landing != 6)
		return -EINVAL;
	if (records[8].data[8 * victim] != 3 || records[8].data[8 * landing] != 1)
		return -EINVAL;
	if (records[8].data[8 * blocks[0]] != 1 || records[8].data[8 * blocks[1]] != 1)
		return -EINVAL;
	records[8].data[8 * blocks[0]] = 7;
	records[8].data[8 * blocks[1]] = 7;
	if (f->change_old_context)
		records[8].data[8 * 1 + 6]++;
	if (f->drop_context_role)
		records[8].data[8 * blocks[1]] = 9;
	if (!f->keep_donor_role)
		records[8].data[8 * victim] = 9;
	put_unaligned_le32(0, records[28].data + victim * sizeof(u32));
	records[8].data[8 * landing] = 4;
	if (f->duplicate_stream)
		records[8].data[8 * 4] = 4;
	return f->native_policy_error;
}

static int sftl_test_read_native_stats(void *priv, u32 id, u8 *data, size_t bytes)
{
	struct sftl_fixture *f = priv;
	size_t i;

	if (++f->stats_calls > 2 || !f->base_read_back || f->erases ||
	    !sftl_test_written(f, 1, 0, 1) || sftl_test_written(f, TEST_NATIVE_SLOT, 0, 1) ||
	    (f->stats_calls == 1 ? (id != 255 || bytes != 88) : (id != 254 || bytes != 464)))
		return -EINVAL;
	if (f->event_stats)
		return apple_sftl_provider_read_stats(f->event_stats, id, data, bytes);
	for (i = 0; i < bytes; i++)
		data[i] = (u8)(id + i);
	if (id == f->fail_stats_id)
		return f->short_stats ? (int)bytes - 1 : -ENODATA;
	return bytes;
}

static int sftl_test_finish_native(void *priv, const struct apple_sftl_checkpoint *runtime,
				   u32 old_context, u32 unused_context, u32 donor)
{
	struct sftl_fixture *f = priv;
	const u32 released[] = { old_context, unused_context, donor };
	struct sftl_test_page *saved = sftl_test_written(f, TEST_NATIVE_SLOT, 0, 2);
	struct sftl_test_page *stat = sftl_test_written(f, TEST_NATIVE_SLOT, 0, 1);
	unsigned int i;

	f->finish_calls++;
	if (old_context != 1 || unused_context != TEST_NATIVE_SPARE || donor != 5 ||
	    f->erases != 3 || !f->loaded_after_retirement || !saved || !stat ||
	    sftl_test_written(f, 1, 0, 2) || sftl_test_written(f, TEST_NATIVE_SLOT + 1, 0, 0))
		return -EINVAL;
	if (memcmp(runtime->records[4].data + 4 + 8 * 16, stat->data + 4 + 8 * 16, 5 * 16))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(released); i++) {
		const u8 *entry = runtime->records[8].data + released[i] * 8;
		const u8 *durable = saved->data + released[i] * 8;

		if (durable[0] != (released[i] == donor ? 9 : 7) || entry[0] != 1 ||
		    get_unaligned_le16(entry + 2) ||
		    get_unaligned_le16(entry + 6) != get_unaligned_le16(durable + 6) + 1)
			return -EINVAL;
	}
	return f->finish_error;
}

static const struct apple_sftl_checkpoint_ops sftl_test_native_ops = {
	.reserve = sftl_test_reserve_native,
	.prepare_native = sftl_test_prepare_native,
	.read_native_stats = sftl_test_read_native_stats,
	.finish_native = sftl_test_finish_native,
};

static int sftl_test_native_erase(void *priv, unsigned int bus, unsigned int cau, unsigned int block)
{
	struct sftl_fixture *f = priv;

	f->erases++;
	if (f->erases == f->native_erase_cut)
		return -EIO;
	if (cau || bus > 1)
		return -EPERM;
	if (block == 1 && f->loaded_before_retirement && !(f->erased_context_lanes & (1U << bus))) {
		f->erased_context_lanes |= 1U << bus;
		return 0;
	}
	if (block != 5 || bus || f->erased_context_lanes != 3 || !f->loaded_after_retirement)
		return -EPERM;
	memset(f->written[0], 0, 128 * sizeof(*f->written[0]));
	return 0;
}

static void sftl_test_gc_native_publication(struct kunit *test)
{
	struct apple_sftl_info info;
	unsigned int cut;

	for (cut = 0; cut <= 3; cut++) {
		struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
		u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
		struct apple_sftl *sftl = NULL;
		u64 newest;
		int ret;

		KUNIT_ASSERT_NOT_NULL(test, f);
		KUNIT_ASSERT_NOT_NULL(test, data);
		KUNIT_ASSERT_EQ(test, sftl_test_native_medium(f, data), 0);
		newest = f->checkpoint->sequence + 8 + 96;
		f->ops.erase_block = sftl_test_native_erase;
		f->native_erase_cut = cut;
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		apple_sftl_set_checkpoint_ops(sftl, &sftl_test_native_ops, f);
		memset(data, 'W', APPLE_SFTL_CHUNK);
		ret = apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1);
		KUNIT_EXPECT_EQ(test, ret, cut ? -EIO : 0);
		KUNIT_EXPECT_EQ(test, f->native_policy_calls, 1U);
		KUNIT_EXPECT_EQ(test, f->stats_calls, 2U);
		KUNIT_EXPECT_EQ(test, f->finish_calls, cut ? 0U : 1U);
		KUNIT_EXPECT_EQ(test, f->erases, cut ? cut : 3U);
		KUNIT_EXPECT_EQ(test, f->erased_context_lanes, cut == 1 ? 0 : (cut == 2 ? 1 : 3));
		KUNIT_EXPECT_EQ(test, f->loaded_before_retirement, true);
		KUNIT_EXPECT_EQ(test, f->loaded_after_retirement, !cut || cut == 3);
		if (cut)
			KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), -EIO);
		apple_sftl_free(sftl);
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		apple_sftl_get_info(sftl, &info);
		KUNIT_EXPECT_EQ(test, info.checkpoint_sequence, newest);
		KUNIT_EXPECT_EQ(test, info.sequence, cut ? newest : newest + 4);
		sftl_test_gc_relocated_data(test, sftl, data, cut ? 0 : 'W');
		if (cut == 2) {
			KUNIT_EXPECT_EQ(test, info.read_only, true);
			KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1),
					-EROFS);
		}
		if (cut)
			KUNIT_ASSERT_NOT_NULL(test, sftl_test_written(f, 0, 0, 0));
		else
			KUNIT_EXPECT_PTR_EQ(test, sftl_test_written(f, 0, 0, 0), NULL);
		KUNIT_EXPECT_EQ(test, f->erases, cut ? cut : 3U);
		apple_sftl_free(sftl);
		if (!cut) {
			/* Record 4 holds 43 scalar TLVs followed by the two provider blobs. */
			struct sftl_test_page *stats = sftl_test_written(f, TEST_NATIVE_SLOT, 0, 1);
			u32 offset = sizeof(u32) + 43 * 16, id, i;

			KUNIT_ASSERT_NOT_NULL(test, stats);
			for (id = 255; id >= 254; id--) {
				u32 bytes = id == 255 ? 88 : 464;

				KUNIT_EXPECT_EQ(test, get_unaligned_le32(stats->data + offset), id);
				KUNIT_EXPECT_EQ(test, get_unaligned_le32(stats->data + offset + 4), bytes / 4);
				offset += 8;
				for (i = 0; i < bytes; i++)
					KUNIT_EXPECT_EQ(test, stats->data[offset + i], (u8)(id + i));
				offset += bytes;
			}
		}
		if (cut == 2) {
			/* Residual data on the old lane must predate the new generation.
			 * A newer tag among its surviving records cannot be discarded.
			 */
			u8 *meta = f->checkpoint->records[4].meta;

			put_unaligned_le64((newest + 1) << 16 | 0x021f, meta);
			KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
			KUNIT_EXPECT_PTR_EQ(test, sftl, NULL);
			apple_sftl_free(sftl);
		}
		apple_sftl_checkpoint_free(f->checkpoint);
	}
}

static void sftl_test_live_refs_checkpoint_adoption(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	struct apple_sftl *sftl = NULL;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, sftl_test_native_medium(f, data), 0);
	f->ops.erase_block = sftl_test_native_erase;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_EXPECT_TRUE(test, apple_sftl_block_has_live_mapping(sftl, 5));
	KUNIT_EXPECT_FALSE(test, apple_sftl_block_has_live_mapping(sftl, 6));
	apple_sftl_set_checkpoint_ops(sftl, &sftl_test_native_ops, f);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), 0);
	KUNIT_EXPECT_FALSE(test, apple_sftl_block_has_live_mapping(sftl, 5));
	KUNIT_EXPECT_TRUE(test, apple_sftl_block_has_live_mapping(sftl, 6));
	apple_sftl_free(sftl);

	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_EXPECT_FALSE(test, apple_sftl_block_has_live_mapping(sftl, 5));
	KUNIT_EXPECT_TRUE(test, apple_sftl_block_has_live_mapping(sftl, 6));
	apple_sftl_free(sftl);
	apple_sftl_checkpoint_free(f->checkpoint);
}

static void sftl_test_gc_native_finish_failure(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	struct apple_sftl_info info;
	struct apple_sftl *sftl = NULL;
	unsigned int programs;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, sftl_test_native_medium(f, data), 0);
	f->ops.erase_block = sftl_test_native_erase;
	f->finish_error = -ERANGE;
	programs = f->programs;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_set_checkpoint_ops(sftl, &sftl_test_native_ops, f);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), -ERANGE);
	KUNIT_EXPECT_EQ(test, f->finish_calls, 1U);
	KUNIT_EXPECT_EQ(test, f->erases, 3U);
	KUNIT_EXPECT_EQ(test, f->programs, programs + 2 + 24);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), -EIO);
	KUNIT_EXPECT_EQ(test, f->programs, programs + 2 + 24);
	apple_sftl_free(sftl);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.checkpoint_sequence, f->checkpoint->sequence + 8 + 96);
	sftl_test_gc_relocated_data(test, sftl, data, 0);
	apple_sftl_free(sftl);
	apple_sftl_checkpoint_free(f->checkpoint);
}

static void sftl_test_gc_native_spare_reuse(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	struct apple_sftl *sftl = NULL;
	unsigned int i, programs;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, sftl_test_native_medium(f, data), 0);
	f->ops.erase_block = sftl_test_native_erase;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_set_checkpoint_ops(sftl, &sftl_test_native_ops, f);
	memset(data, 'U', APPLE_SFTL_CHUNK);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), 0);
	/* Two copy programs and the first pending write occupy landing pages
	 * 0..2. Fill its tail and the entire one-lane, verified erased donor.
	 */
	for (i = 3; i < 2 * TEST_APPEND_PROGRAMS; i++)
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), 0);
	KUNIT_ASSERT_NOT_NULL(test, sftl_test_written(f, 0, 0, TEST_APPEND_PROGRAMS - 1));
	programs = f->programs;
	for (i = 0; i < 2; i++)
		KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), -ENOSPC);
	KUNIT_EXPECT_EQ(test, f->programs, programs);
	KUNIT_EXPECT_EQ(test, f->program_outside, 0U);
	KUNIT_EXPECT_EQ(test, f->erases, 3U);
	KUNIT_EXPECT_EQ(test, f->finish_calls, 1U);
	KUNIT_EXPECT_PTR_EQ(test, sftl_test_written(f, 2, 0, 0), NULL);
	KUNIT_EXPECT_PTR_EQ(test, sftl_test_written(f, TEST_NATIVE_SLOT + 1, 0, 0), NULL);
	apple_sftl_free(sftl);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	sftl_test_gc_relocated_data(test, sftl, data, 'U');
	apple_sftl_free(sftl);
	apple_sftl_checkpoint_free(f->checkpoint);
}

/* Open only the disk registered by this fixture. */
static struct file *sftl_test_disk_file(struct platform_device *pdev, blk_mode_t mode)
{
	struct device *child = device_find_any_child(&pdev->dev);
	struct file *file;

	if (!child)
		return ERR_PTR(-ENODEV);
	file = bdev_file_open_by_dev(child->devt, mode, NULL, NULL);
	put_device(child);
	return file;
}

static int sftl_test_write_disk_page(struct file *file, u32 key, const u8 *data)
{
	loff_t start = (loff_t)key * APPLE_SFTL_CHUNK;
	loff_t pos = start;
	ssize_t bytes;

	bytes = kernel_write(file, data, APPLE_SFTL_CHUNK, &pos);
	if (bytes != APPLE_SFTL_CHUNK)
		return bytes < 0 ? bytes : -EIO;
	return vfs_fsync_range(file, start, pos - 1, 1);
}

static int sftl_test_read_disk_page(struct file *file, u32 key, u8 *data)
{
	loff_t pos = (loff_t)key * APPLE_SFTL_CHUNK;
	ssize_t bytes;

	bytes = kernel_read(file, data, APPLE_SFTL_CHUNK, &pos);
	return bytes == APPLE_SFTL_CHUNK ? 0 : (bytes < 0 ? bytes : -EIO);
}

static int sftl_test_disk_reuse(struct kunit *test, struct file *file,
				struct sftl_fixture *f, u8 *data)
{
	struct sftl_test_page *row;
	unsigned int i;
	int ret;

	memset(data, 'W', APPLE_SFTL_CHUNK);
	ret = sftl_test_write_disk_page(file, TEST_LINUX_LBA, data);
	if (ret)
		return ret;
	KUNIT_EXPECT_EQ(test, f->native_policy_calls, 1U);
	KUNIT_EXPECT_EQ(test, f->stats_calls, 2U);
	KUNIT_EXPECT_EQ(test, f->finish_calls, 1U);
	KUNIT_EXPECT_EQ(test, f->erased_context_lanes, 3U);
	KUNIT_EXPECT_TRUE(test, f->loaded_before_retirement);
	KUNIT_EXPECT_TRUE(test, f->loaded_after_retirement);
	KUNIT_EXPECT_PTR_EQ(test, sftl_test_written(f, 0, 0, 0), NULL);
	if (f->erases != 3)
		return -ENODATA;

	/* Two relocation programs and the pending write occupy landing pages
	 * 0..2. Fill the tail, then prove the verified donor becomes writable.
	 */
	for (i = 3; i <= TEST_APPEND_PROGRAMS; i++) {
		if (i == TEST_APPEND_PROGRAMS)
			memset(data, 'R', APPLE_SFTL_CHUNK);
		ret = sftl_test_write_disk_page(file, TEST_LINUX_LBA, data);
		if (ret)
			return ret;
	}
	row = sftl_test_written(f, 0, 0, 0);
	if (!row)
		return -ENODATA;
	KUNIT_EXPECT_MEMEQ(test, row->data, data, APPLE_SFTL_CHUNK);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(row->oob + 8), TEST_LINUX_LBA);
	KUNIT_EXPECT_EQ(test, f->erases, 3U);
	KUNIT_EXPECT_EQ(test, f->program_outside, 0U);
	return 0;
}

static int sftl_test_read_rebound_disk(struct kunit *test, struct file *file, u8 *data,
				       u8 foreground)
{
	unsigned int i;
	int ret;

	for (i = 0; i < 5; i++) {
		ret = sftl_test_read_disk_page(file, TEST_APPEND_BASE + i, data);
		if (ret)
			return ret;
		sftl_test_expect_fill(test, data, 119 + i);
	}
	ret = sftl_test_read_disk_page(file, TEST_LINUX_LBA, data);
	if (!ret)
		sftl_test_expect_fill(test, data, foreground);
	return ret;
}

static void sftl_test_gc_through_block_device(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	struct platform_device *pdev;
	struct file *file;
	int ret;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	f->lwvm_header = true;
	KUNIT_ASSERT_EQ(test, sftl_test_native_medium(f, data), 0);
	f->ops.erase_block = sftl_test_native_erase;
	f->provider.checkpoint_ops = &sftl_test_native_ops;
	pdev = platform_device_register_data(NULL, "apple-sftl", PLATFORM_DEVID_AUTO,
					     &f->provider, sizeof(f->provider));
	if (IS_ERR(pdev)) {
		ret = PTR_ERR(pdev);
		goto free_checkpoint;
	}
	file = sftl_test_disk_file(pdev, BLK_OPEN_READ | BLK_OPEN_WRITE);
	if (IS_ERR(file)) {
		ret = PTR_ERR(file);
		goto unregister;
	}
	ret = sftl_test_disk_reuse(test, file, f, data);
	__fput_sync(file);
	if (!ret)
		ret = device_reprobe(&pdev->dev);
	if (!ret) {
		file = sftl_test_disk_file(pdev, BLK_OPEN_READ);
		if (IS_ERR(file)) {
			ret = PTR_ERR(file);
		} else {
			ret = sftl_test_read_rebound_disk(test, file, data, 'R');
			__fput_sync(file);
		}
	}
unregister:
	platform_device_unregister(pdev);
free_checkpoint:
	apple_sftl_checkpoint_free(f->checkpoint);
	KUNIT_EXPECT_EQ(test, ret, 0);
}

static void sftl_test_block_requires_erase_and_policy(struct kunit *test)
{
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, data);
	for (i = 0; i < 2; i++) {
		struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
		struct platform_device *pdev;
		struct sftl_test_page *donor;
		struct file *file;
		int ret;

		KUNIT_ASSERT_NOT_NULL(test, f);
		f->lwvm_header = true;
		KUNIT_ASSERT_EQ(test, sftl_test_native_medium(f, data), 0);
		donor = sftl_test_written(f, 0, 0, 0);
		if (i == 0)
			f->provider.checkpoint_ops = &sftl_test_native_ops;
		else
			f->ops.erase_block = sftl_test_native_erase;
		pdev = platform_device_register_data(NULL, "apple-sftl", PLATFORM_DEVID_AUTO,
						     &f->provider, sizeof(f->provider));
		ret = PTR_ERR_OR_ZERO(pdev);
		if (!ret) {
			file = sftl_test_disk_file(pdev, BLK_OPEN_READ | BLK_OPEN_WRITE);
			ret = PTR_ERR_OR_ZERO(file);
			if (!ret) {
				memset(data, 'W', APPLE_SFTL_CHUNK);
				ret = sftl_test_write_disk_page(file, TEST_LINUX_LBA, data);
				__fput_sync(file);
			}
			platform_device_unregister(pdev);
		}
		apple_sftl_checkpoint_free(f->checkpoint);
		KUNIT_ASSERT_EQ(test, ret, 0);
		KUNIT_EXPECT_EQ(test, f->native_policy_calls, 0U);
		KUNIT_EXPECT_EQ(test, f->erases, 0U);
		KUNIT_EXPECT_PTR_EQ(test, sftl_test_written(f, 0, 0, 0), donor);
	}
}

/* A fenced disk on the native test medium, open for writing. */
static struct file *sftl_test_fenced_disk(struct kunit *test, struct sftl_fixture *f,
					  u8 *data, struct platform_device **pdev)
{
	struct file *file;

	f->lwvm_header = true;
	if (sftl_test_native_medium(f, data))
		return ERR_PTR(-EINVAL);
	*pdev = platform_device_register_data(NULL, "apple-sftl", PLATFORM_DEVID_AUTO,
					      &f->provider, sizeof(f->provider));
	if (IS_ERR(*pdev))
		return ERR_CAST(*pdev);
	file = sftl_test_disk_file(*pdev, BLK_OPEN_READ | BLK_OPEN_WRITE);
	if (IS_ERR(file))
		platform_device_unregister(*pdev);
	return file;
}

/*
 * The install system's part: the two header pages take a sound header and
 * nothing else, the rest of the first chunk and every page outside a Linux
 * partition stay read-only, and a partition the new table adds over free
 * space is writable once both copies agree, without a reprobe.
 */
static void sftl_test_block_fence_table_update(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	u8 *header = kunit_kmalloc(test, APPLE_SFTL_CHUNK, GFP_KERNEL);
	struct platform_device *pdev = NULL;
	unsigned int programs;
	struct file *file;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_NOT_NULL(test, header);
	file = sftl_test_fenced_disk(test, f, data, &pdev);
	KUNIT_ASSERT_FALSE(test, IS_ERR(file));
	/* No discard reaches the journal iOS replays unless asked for. */
	KUNIT_EXPECT_EQ(test, bdev_max_discard_sectors(file_bdev(file)), 0U);

	/* Outside the table's one Linux page nothing is written. */
	programs = f->programs;
	memset(data, 'X', APPLE_SFTL_CHUNK);
	KUNIT_EXPECT_NE(test, sftl_test_write_disk_page(file, 1, data), 0);
	KUNIT_EXPECT_NE(test, sftl_test_write_disk_page(file, TEST_LWVM_COPY - 1, data), 0);
	KUNIT_EXPECT_NE(test, sftl_test_write_disk_page(file, TEST_LINUX_LBA + 1, data), 0);
	KUNIT_EXPECT_NE(test, sftl_test_write_disk_page(file, 2 * TEST_LINUX_LBA, data), 0);
	/* Nor is a header page that is not a header of this medium. */
	KUNIT_EXPECT_NE(test, sftl_test_write_disk_page(file, 0, data), 0);
	sftl_test_lwvm_header_as(header, 2, 0);
	header[0x900] ^= 1;
	KUNIT_EXPECT_NE(test, sftl_test_write_disk_page(file, TEST_LWVM_COPY, header), 0);
	KUNIT_EXPECT_EQ(test, f->programs, programs);
	memset(data, 'W', APPLE_SFTL_CHUNK);
	KUNIT_EXPECT_EQ(test, sftl_test_write_disk_page(file, TEST_LINUX_LBA, data), 0);

	/*
	 * The copy first, as the install system does. With the copies apart
	 * even the old Linux page is closed, and the header pages are not.
	 */
	sftl_test_lwvm_header_as(header, 2, 0);
	KUNIT_ASSERT_EQ(test, sftl_test_write_disk_page(file, TEST_LWVM_COPY, header), 0);
	programs = f->programs;
	KUNIT_EXPECT_NE(test, sftl_test_write_disk_page(file, TEST_LINUX_LBA, data), 0);
	KUNIT_EXPECT_EQ(test, f->programs, programs);
	KUNIT_ASSERT_EQ(test, sftl_test_write_disk_page(file, 0, header), 0);
	memset(data, 'N', APPLE_SFTL_CHUNK);
	KUNIT_EXPECT_EQ(test, sftl_test_write_disk_page(file, TEST_LINUX_LBA + 1, data), 0);
	KUNIT_EXPECT_NE(test, sftl_test_write_disk_page(file, TEST_LINUX_LBA + 2, data), 0);
	__fput_sync(file);

	/* A fresh probe reads the new table and the data from the medium. */
	KUNIT_ASSERT_EQ(test, device_reprobe(&pdev->dev), 0);
	file = sftl_test_disk_file(pdev, BLK_OPEN_READ | BLK_OPEN_WRITE);
	KUNIT_ASSERT_FALSE(test, IS_ERR(file));
	KUNIT_ASSERT_EQ(test, sftl_test_read_disk_page(file, 0, data), 0);
	KUNIT_EXPECT_MEMEQ(test, data, header, APPLE_SFTL_CHUNK);
	KUNIT_ASSERT_EQ(test, sftl_test_read_disk_page(file, TEST_LINUX_LBA + 1, data), 0);
	sftl_test_expect_fill(test, data, 'N');
	KUNIT_EXPECT_EQ(test, sftl_test_write_disk_page(file, TEST_LINUX_LBA + 1, data), 0);
	__fput_sync(file);
	platform_device_unregister(pdev);
	apple_sftl_checkpoint_free(f->checkpoint);
}

/*
 * iOS's partitions stay read-only whatever is written into the table: a
 * header that turns a chunk iOS owned at the probe into a Linux partition
 * is a valid table, and it opens nothing until a reboot reads it.
 */
static void sftl_test_block_fence_keeps_ios(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	u8 *header = kunit_kmalloc(test, APPLE_SFTL_CHUNK, GFP_KERNEL);
	struct platform_device *pdev = NULL;
	unsigned int programs;
	struct file *file;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_NOT_NULL(test, header);
	f->lwvm_second = 'h';
	file = sftl_test_fenced_disk(test, f, data, &pdev);
	KUNIT_ASSERT_FALSE(test, IS_ERR(file));
	memset(data, 'W', APPLE_SFTL_CHUNK);
	KUNIT_EXPECT_EQ(test, sftl_test_write_disk_page(file, TEST_LINUX_LBA, data), 0);
	KUNIT_EXPECT_NE(test, sftl_test_write_disk_page(file, 2 * TEST_LINUX_LBA, data), 0);

	sftl_test_lwvm_header_as(header, 1, 'l');
	KUNIT_ASSERT_EQ(test, sftl_test_write_disk_page(file, TEST_LWVM_COPY, header), 0);
	KUNIT_ASSERT_EQ(test, sftl_test_write_disk_page(file, 0, header), 0);
	programs = f->programs;
	KUNIT_EXPECT_NE(test, sftl_test_write_disk_page(file, 2 * TEST_LINUX_LBA, data), 0);
	KUNIT_EXPECT_NE(test, sftl_test_write_disk_page(file, TEST_LINUX_LBA, data), 0);
	KUNIT_EXPECT_EQ(test, f->programs, programs);

	/* The table can still be put right, and Linux's own page opens again. */
	sftl_test_lwvm_header_as(header, 1, 'h');
	KUNIT_ASSERT_EQ(test, sftl_test_write_disk_page(file, TEST_LWVM_COPY, header), 0);
	KUNIT_ASSERT_EQ(test, sftl_test_write_disk_page(file, 0, header), 0);
	KUNIT_EXPECT_EQ(test, sftl_test_write_disk_page(file, TEST_LINUX_LBA, data), 0);
	KUNIT_EXPECT_NE(test, sftl_test_write_disk_page(file, 2 * TEST_LINUX_LBA, data), 0);
	__fput_sync(file);
	platform_device_unregister(pdev);
	apple_sftl_checkpoint_free(f->checkpoint);
}

static int sftl_test_view_match(struct device *dev, void *data)
{
	return !!strstr(dev_name(dev), "lwvm");
}

/* The view disk of the fixture's medium, applesftlNlwvm. */
static struct file *sftl_test_view_file(struct platform_device *pdev, blk_mode_t mode)
{
	struct device *child = device_find_child(&pdev->dev, NULL, sftl_test_view_match);
	struct file *file;

	if (!child)
		return ERR_PTR(-ENODEV);
	file = bdev_file_open_by_dev(child->devt, mode, NULL, NULL);
	put_device(child);
	return file;
}

static int sftl_test_write_pages(struct file *file, u32 key, const u8 *data, u32 pages)
{
	loff_t start = (loff_t)key * APPLE_SFTL_CHUNK, pos = start;
	ssize_t bytes;

	bytes = kernel_write(file, data, pages * APPLE_SFTL_CHUNK, &pos);
	if (bytes != pages * APPLE_SFTL_CHUNK)
		return bytes < 0 ? bytes : -EIO;
	return vfs_fsync_range(file, start, pos - 1, 1);
}

/*
 * A Linux partition iOS stored in pieces is written through the view
 * disk: each page lands in the disk chunk the partition's map gives it,
 * in the partition's order, also when one write spans two chunks that lie
 * apart; nothing lands past the partition's end, in the view's header or
 * in iOS's chunk between the pieces. A new header shrinks the partition
 * and the view follows it before its next write.
 */
static void sftl_test_block_scattered_view(struct kunit *test)
{
	const u32 per = TEST_LINUX_LBA;	/* pages per chunk */
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	u8 *header = kunit_kmalloc(test, APPLE_SFTL_CHUNK, GFP_KERNEL);
	struct platform_device *pdev = NULL;
	struct file *file, *view;
	unsigned int programs;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_NOT_NULL(test, header);
	f->lwvm_second = 's';
	file = sftl_test_fenced_disk(test, f, data, &pdev);
	KUNIT_ASSERT_FALSE(test, IS_ERR(file));
	view = sftl_test_view_file(pdev, BLK_OPEN_READ | BLK_OPEN_WRITE);
	KUNIT_ASSERT_FALSE(test, IS_ERR(view));
	KUNIT_EXPECT_FALSE(test, bdev_read_only(file_bdev(view)));

	/* View chunk 1 is disk chunk 3, view chunk 2 disk chunk 1. */
	memset(data, 'A', APPLE_SFTL_CHUNK);
	memset(data + APPLE_SFTL_CHUNK, 'B', APPLE_SFTL_CHUNK);
	memset(data + 2 * APPLE_SFTL_CHUNK, 'C', APPLE_SFTL_CHUNK);
	KUNIT_ASSERT_EQ(test, sftl_test_write_pages(view, 2 * per - 2, data, 3), 0);
	KUNIT_ASSERT_EQ(test, sftl_test_read_disk_page(file, 4 * per - 2, data), 0);
	sftl_test_expect_fill(test, data, 'A');
	KUNIT_ASSERT_EQ(test, sftl_test_read_disk_page(file, 4 * per - 1, data), 0);
	sftl_test_expect_fill(test, data, 'B');
	KUNIT_ASSERT_EQ(test, sftl_test_read_disk_page(file, per, data), 0);
	sftl_test_expect_fill(test, data, 'C');

	/* The partition's last page; past it, the header and iOS stay as they are. */
	memset(data, 'D', APPLE_SFTL_CHUNK);
	KUNIT_EXPECT_EQ(test, sftl_test_write_disk_page(view, 2 * per + 1, data), 0);
	KUNIT_ASSERT_EQ(test, sftl_test_read_disk_page(file, per + 1, data), 0);
	sftl_test_expect_fill(test, data, 'D');
	programs = f->programs;
	memset(data, 'X', APPLE_SFTL_CHUNK);
	KUNIT_EXPECT_NE(test, sftl_test_write_disk_page(view, 2 * per + 2, data), 0);
	KUNIT_EXPECT_NE(test, sftl_test_write_disk_page(view, 0, data), 0);
	KUNIT_EXPECT_NE(test, sftl_test_write_disk_page(view, 3 * per, data), 0);
	KUNIT_EXPECT_NE(test, sftl_test_write_disk_page(file, 2 * per, data), 0);
	KUNIT_EXPECT_NE(test, sftl_test_write_disk_page(file, per + 2, data), 0);
	KUNIT_EXPECT_EQ(test, f->programs, programs);

	/* The disk itself takes Linux's pieces too, and the view reads them. */
	memset(data, 'E', APPLE_SFTL_CHUNK);
	KUNIT_EXPECT_EQ(test, sftl_test_write_disk_page(file, 3 * per + 5, data), 0);
	KUNIT_ASSERT_EQ(test, sftl_test_read_disk_page(view, per + 5, data), 0);
	sftl_test_expect_fill(test, data, 'E');

	/* One page shorter, the copy first: the last page closes. */
	sftl_test_lwvm_scattered(header, 1);
	KUNIT_ASSERT_EQ(test, sftl_test_write_disk_page(file, TEST_LWVM_COPY, header), 0);
	KUNIT_ASSERT_EQ(test, sftl_test_write_disk_page(file, 0, header), 0);
	programs = f->programs;
	KUNIT_EXPECT_NE(test, sftl_test_write_disk_page(view, 2 * per + 1, data), 0);
	KUNIT_EXPECT_EQ(test, f->programs, programs);
	/* Each cache reads a page once: the two disks do not share one. */
	memset(data, 'F', APPLE_SFTL_CHUNK);
	KUNIT_EXPECT_EQ(test, sftl_test_write_disk_page(view, per + 7, data), 0);
	KUNIT_ASSERT_EQ(test, sftl_test_read_disk_page(file, 3 * per + 7, data), 0);
	sftl_test_expect_fill(test, data, 'F');

	__fput_sync(view);
	__fput_sync(file);
	platform_device_unregister(pdev);
	apple_sftl_checkpoint_free(f->checkpoint);
}

/*
 * At shutdown the block Linux was appending to is closed: padded to its
 * end and its summary published, once. Nothing is written afterwards, and
 * a cold load finds the data with no open block left to replay.
 */
static void sftl_test_block_session_end(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	struct platform_device *pdev = NULL;
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	unsigned int written, sealed;
	struct file *file;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	file = sftl_test_fenced_disk(test, f, data, &pdev);
	KUNIT_ASSERT_FALSE(test, IS_ERR(file));
	memset(data, 'W', APPLE_SFTL_CHUNK);
	KUNIT_ASSERT_EQ(test, sftl_test_write_disk_page(file, TEST_LINUX_LBA, data), 0);
	/* A flush leaves the block open for the next write. */
	written = f->programs;
	KUNIT_ASSERT_EQ(test, sftl_test_write_disk_page(file, TEST_LINUX_LBA, data), 0);
	KUNIT_EXPECT_EQ(test, f->programs, written + 1);
	written = f->programs;

	pdev->dev.bus->shutdown(&pdev->dev);
	sealed = f->programs;
	KUNIT_EXPECT_GT(test, sealed, written + 1);
	KUNIT_EXPECT_NE(test, sftl_test_write_disk_page(file, TEST_LINUX_LBA, data), 0);
	pdev->dev.bus->shutdown(&pdev->dev);
	KUNIT_EXPECT_EQ(test, f->programs, sealed);
	__fput_sync(file);
	platform_device_unregister(pdev);
	KUNIT_EXPECT_EQ(test, f->programs, sealed);

	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	KUNIT_EXPECT_EQ(test, info.sequence, info.journal_sequence);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, TEST_LINUX_LBA, data), 0);
	sftl_test_expect_fill(test, data, 'W');
	/* Sealed: the first write after it takes a fresh block. */
	KUNIT_EXPECT_EQ(test, apple_sftl_seal(sftl), 0);
	KUNIT_EXPECT_EQ(test, f->programs, sealed);
	apple_sftl_free(sftl);
	apple_sftl_checkpoint_free(f->checkpoint);
}

static void sftl_test_gc_native_event_stats(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	struct apple_sftl *sftl = NULL;
	struct sftl_test_page *saved;
	u8 expected_vfl[88], expected_lower[464], *vfl, *lower;
	size_t i;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, sftl_test_native_medium(f, data), 0);
	f->event_stats = kunit_kmalloc(test, sizeof(*f->event_stats), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, f->event_stats);
	/* 43 scalar TLVs precede the provider records in native record 4. */
	vfl = f->checkpoint->records[4].data + sizeof(u32) + 43 * 16 + 8;
	lower = vfl + sizeof(expected_vfl) + 8;
	for (i = 0; i < sizeof(expected_vfl); i++)
		expected_vfl[i] = vfl[i] = (u8)(0xf5 + i);
	for (i = 0; i < sizeof(expected_lower); i++)
		expected_lower[i] = lower[i] = (u8)(0xfe + i);
	KUNIT_ASSERT_EQ(test, apple_sftl_provider_seed(f->event_stats, vfl, sizeof(expected_vfl),
						      lower, sizeof(expected_lower)), 0);
	f->ops.erase_block = sftl_test_native_erase;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_set_checkpoint_ops(sftl, &sftl_test_native_ops, f);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), 0);
	KUNIT_EXPECT_EQ(test, f->stats_calls, 2U);
	/* The measured getters see two landing programs and the base program.
	 * Later checkpoint pages and the foreground write follow this sample.
	 */
	put_unaligned_le64(get_unaligned_le64(expected_vfl) + 12, expected_vfl);
	put_unaligned_le64(get_unaligned_le64(expected_vfl + 64) + 3, expected_vfl + 64);
	put_unaligned_le64(get_unaligned_le64(expected_lower) + 3, expected_lower);
	saved = sftl_test_written(f, TEST_NATIVE_SLOT, 0, 1);
	KUNIT_ASSERT_NOT_NULL(test, saved);
	vfl = saved->data + sizeof(u32) + 43 * 16 + 8;
	lower = vfl + sizeof(expected_vfl) + 8;
	KUNIT_EXPECT_EQ(test, memcmp(expected_vfl, vfl, sizeof(expected_vfl)), 0);
	KUNIT_EXPECT_EQ(test, memcmp(expected_lower, lower, sizeof(expected_lower)), 0);
	apple_sftl_free(sftl);
	apple_sftl_checkpoint_free(f->checkpoint);
}

static void sftl_test_gc_native_stats_failure(struct kunit *test)
{
	static const struct {
		u32 fail_id;
		bool short_read;
		int error;
	} cases[] = {
		{ 255, false, -ENODATA }, { 254, false, -ENODATA },
		{ 255, true, -EIO }, { 254, true, -EIO },
		{ 0, false, -EBADMSG }, /* Both reads succeed. Flash readback differs. */
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
		u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
		struct apple_sftl_info info;
		struct apple_sftl *sftl = NULL;
		unsigned int programs;

		KUNIT_ASSERT_NOT_NULL(test, f);
		KUNIT_ASSERT_NOT_NULL(test, data);
		KUNIT_ASSERT_EQ(test, sftl_test_native_medium(f, data), 0);
		f->ops.erase_block = sftl_test_native_erase;
		f->fail_stats_id = cases[i].fail_id;
		f->short_stats = cases[i].short_read;
		f->corrupt_stats_readback = !f->fail_stats_id;
		programs = f->programs;
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		apple_sftl_set_checkpoint_ops(sftl, &sftl_test_native_ops, f);
		KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1),
				cases[i].error);
		KUNIT_EXPECT_EQ(test, f->stats_calls, f->fail_stats_id == 255 ? 1U : 2U);
		KUNIT_EXPECT_EQ(test, f->programs, programs + (f->corrupt_stats_readback ? 4 : 3));
		if (!f->corrupt_stats_readback)
			KUNIT_EXPECT_PTR_EQ(test, sftl_test_written(f, TEST_NATIVE_SLOT, 0, 1), NULL);
		KUNIT_EXPECT_EQ(test, f->erases, 0U);
		KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), -EIO);
		apple_sftl_free(sftl);
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		apple_sftl_get_info(sftl, &info);
		KUNIT_EXPECT_EQ(test, info.checkpoint_sequence, f->checkpoint->sequence);
		/* The cut generation loses to the previous one (torn_context_loses). */
		KUNIT_EXPECT_FALSE(test, info.read_only);
		sftl_test_gc_relocated_data(test, sftl, data, 0);
		apple_sftl_free(sftl);
		apple_sftl_checkpoint_free(f->checkpoint);
	}
}

static void sftl_test_gc_native_prefix_cuts(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	struct sftl_test_page *saved[24];
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	unsigned int cut, programs;
	u64 first;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, sftl_test_native_medium(f, data), 0);
	f->ops.erase_block = sftl_test_native_erase;
	f->native_erase_cut = 1;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_set_checkpoint_ops(sftl, &sftl_test_native_ops, f);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), -EIO);
	apple_sftl_free(sftl);
	KUNIT_ASSERT_NOT_NULL(test, sftl_test_written(f, TEST_NATIVE_SLOT, 0, 23));
	memcpy(saved, f->written[TEST_NATIVE_SLOT], sizeof(saved));
	first = f->checkpoint->sequence + 9;
	programs = f->programs;
	for (cut = 0; cut <= ARRAY_SIZE(saved); cut++) {
		memcpy(f->written[TEST_NATIVE_SLOT], saved, cut * sizeof(*saved));
		memset(f->written[TEST_NATIVE_SLOT] + cut, 0, (ARRAY_SIZE(saved) - cut) * sizeof(*saved));
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		apple_sftl_get_info(sftl, &info);
		KUNIT_EXPECT_EQ(test, info.checkpoint_sequence,
				cut == 24 ? first + 95 : f->checkpoint->sequence);
		KUNIT_EXPECT_EQ(test, info.sequence, first - 1 + cut * 4);
		/*
		 * A generation cut before its map starts (its 32 table records
		 * fill eight pages) loses to the previous one, which stays
		 * writable (torn_context_loses); its site is erased before the
		 * next write. One cut inside its map leaves the disk read-only.
		 */
		if (cut && cut <= 8) {
			KUNIT_EXPECT_FALSE(test, info.read_only);
		} else if (cut && cut < 24) {
			KUNIT_EXPECT_EQ(test, info.read_only, true);
			KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), -EROFS);
		}
		sftl_test_gc_relocated_data(test, sftl, data, 0);
		KUNIT_EXPECT_EQ(test, f->programs, programs);
		KUNIT_EXPECT_EQ(test, f->erases, 1U);
		apple_sftl_free(sftl);
	}
	apple_sftl_checkpoint_free(f->checkpoint);
}

static void sftl_test_gc_native_policy_refuses(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	struct apple_sftl *sftl = NULL;
	unsigned int programs;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, sftl_test_native_medium(f, data), 0);
	f->ops.erase_block = sftl_test_native_erase;
	f->native_policy_error = -EAGAIN;
	programs = f->programs;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_set_checkpoint_ops(sftl, &sftl_test_native_ops, f);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), -EAGAIN);
	KUNIT_EXPECT_EQ(test, f->native_policy_calls, 1U);
	f->native_policy_error = 0;
	f->drop_context_role = true;
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), -EBADMSG);
	KUNIT_EXPECT_EQ(test, f->native_policy_calls, 2U);
	f->drop_context_role = false;
	f->keep_donor_role = true;
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), -EBADMSG);
	f->keep_donor_role = false;
	f->duplicate_stream = true;
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), -EBADMSG);
	KUNIT_EXPECT_EQ(test, f->native_policy_calls, 4U);
	f->duplicate_stream = false;
	f->change_old_context = true;
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), -EBADMSG);
	KUNIT_EXPECT_EQ(test, f->native_policy_calls, 5U);
	KUNIT_EXPECT_EQ(test, f->programs, programs);
	KUNIT_EXPECT_EQ(test, f->erases, 0U);
	sftl_test_gc_relocated_data(test, sftl, data, 0);
	apple_sftl_free(sftl);
	apple_sftl_checkpoint_free(f->checkpoint);
}

static void sftl_test_gc_native_reservations(struct kunit *test)
{
	static const struct {
		u32 second;
		u8 role;
		int reserve_error;
		int result;
	} cases[] = {
		{ 7, 1, 0, -EBADMSG }, /* Overlaps the old group. */
		{ TEST_NATIVE_ACTIVE, 1, 0, -EBADMSG },
		{ TEST_NATIVE_SPARE, 8, 0, -EBADMSG },
		{ TEST_NATIVE_SPARE, 1, -ENOMEM, -ENOMEM },
		{ TEST_NATIVE_SPARE, 1, -ENOSPC, 0 },
		{ TEST_NATIVE_SPARE, 1, -EOPNOTSUPP, 0 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
		u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
		struct apple_sftl *sftl = NULL;
		unsigned int programs;

		KUNIT_ASSERT_NOT_NULL(test, f);
		KUNIT_ASSERT_NOT_NULL(test, data);
		KUNIT_ASSERT_EQ(test, sftl_test_native_medium(f, data), 0);
		f->ops.erase_block = sftl_test_native_erase;
		f->native_reservations[1] = cases[i].second;
		f->native_reserve_error = cases[i].reserve_error;
		f->checkpoint->records[8].data[8 * TEST_NATIVE_SPARE] = cases[i].role;
		programs = f->programs;
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		apple_sftl_set_checkpoint_ops(sftl, &sftl_test_native_ops, f);
		KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1),
				cases[i].result);
		KUNIT_EXPECT_EQ(test, f->programs, programs + !cases[i].result);
		KUNIT_EXPECT_EQ(test, f->native_policy_calls, 0U);
		KUNIT_EXPECT_EQ(test, f->stats_calls, 0U);
		KUNIT_EXPECT_EQ(test, f->erases, 0U);
		KUNIT_EXPECT_PTR_EQ(test, sftl_test_written(f, TEST_NATIVE_SLOT, 0, 0), NULL);
		KUNIT_EXPECT_PTR_EQ(test, sftl_test_written(f, TEST_NATIVE_SLOT + 1, 0, 0), NULL);
		apple_sftl_free(sftl);
		apple_sftl_checkpoint_free(f->checkpoint);
	}
}

static void sftl_test_gc_native_wear_limit(struct kunit *test)
{
	const u32 sites[] = { 1, TEST_NATIVE_SPARE, 5 };
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	unsigned int i, programs;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, sftl_test_native_medium(f, data), 0);
	f->ops.erase_block = sftl_test_native_erase;
	programs = f->programs;
	for (i = 0; i < ARRAY_SIZE(sites); i++) {
		struct apple_sftl *sftl = NULL;
		u8 *wear = f->checkpoint->records[8].data + 8 * sites[i] + 6;

		put_unaligned_le16(0xffff, wear);
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		apple_sftl_set_checkpoint_ops(sftl, &sftl_test_native_ops, f);
		KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1),
				-EBADMSG);
		KUNIT_EXPECT_EQ(test, f->programs, programs);
		KUNIT_EXPECT_EQ(test, f->erases, 0U);
		KUNIT_EXPECT_EQ(test, f->finish_calls, 0U);
		apple_sftl_free(sftl);
		put_unaligned_le16(0, wear);
	}
	apple_sftl_checkpoint_free(f->checkpoint);
}

/* An unnamed context or reserved spare has the same erased bytes as a free
 * landing block. Its saved role still owns it, even in append-only mode.
 */
static void sftl_test_native_blank_ownership(struct kunit *test)
{
	static const struct { u8 role; u16 live; } cases[] = {
		{ 7, 0 }, { 8, 0 }, { 0xff, 0 }, { 4, 0 }, { 9, 0 }, { 2, 0 }, { 1, 1 },
	};
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	struct apple_sftl *sftl = NULL;
	unsigned int programs, i;
	u8 *entry;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, sftl_test_native_medium(f, data), 0);
	programs = f->programs;
	/* This fixture varies the only available append candidate. */
	f->native_group = false;
	entry = f->checkpoint->records[8].data + 6 * 8;
	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		entry[0] = cases[i].role;
		put_unaligned_le16(cases[i].live, entry + 2);
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1),
				-ENOSPC);
		KUNIT_EXPECT_EQ(test, f->programs, programs);
		KUNIT_EXPECT_EQ(test, f->erases, 0U);
		apple_sftl_free(sftl);
	}
	entry[0] = 1;
	put_unaligned_le16(0, entry + 2);
	f->unknown_candidate = true;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), -ENOSPC);
	apple_sftl_free(sftl);
	/* A clean ordinary entry in the physical bootstrap range is also ineligible. */
	f->checkpoint->records[8 + 2057 / 512].data[(2057 % 512) * 8] = 1;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), -ENOSPC);
	KUNIT_EXPECT_EQ(test, f->programs, programs);
	apple_sftl_free(sftl);
	f->unknown_candidate = false;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), 0);
	KUNIT_EXPECT_EQ(test, f->programs, programs + 1);
	KUNIT_EXPECT_EQ(test, f->erases, 0U);
	apple_sftl_free(sftl);
	apple_sftl_checkpoint_free(f->checkpoint);
}

static void sftl_test_unlisted_context_fragments(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	struct sftl_test_page *fragment = kunit_kzalloc(test, sizeof(*fragment), GFP_KERNEL);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u8 *entry, *oob, *range;
	u32 original;
	unsigned int j, slot = sftl_test_candidate_slot(TEST_NATIVE_SPARE);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_NOT_NULL(test, fragment);
	KUNIT_ASSERT_EQ(test, sftl_test_native_medium(f, data), 0);
	f->remnant_lanes = true;
	entry = f->checkpoint->records[8].data + TEST_NATIVE_SPARE * 8;
	entry[0] = 7;
	oob = fragment->oob;
	for (j = 0; j < 4; j++) {
		const struct apple_sftl_context_record *r = &f->checkpoint->records[4 + j];

		memcpy(fragment->data + j * APPLE_SFTL_CHUNK, r->data, APPLE_SFTL_CHUNK);
		memcpy(oob + j * APPLE_SFTL_META, r->meta, APPLE_SFTL_META);
		put_unaligned_le64(((u64)(100 + j) << 16) | 0x021f,
				   oob + j * APPLE_SFTL_META);
	}
	f->written[slot] = kunit_kzalloc(test, 256 * sizeof(*f->written[slot]), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, f->written[slot]);
	f->written[slot][128] = fragment; /* Physical lane 1 survived lane 0. */
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_TRUE(test, info.read_only);
	apple_sftl_free(sftl);

	oob[1] = 3;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	KUNIT_EXPECT_PTR_EQ(test, sftl, NULL);
	oob[1] = 2;
	oob[2]--;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	oob[2]++;
	f->unread_remnant = true;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_TRUE(test, info.read_only);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), -EROFS);
	apple_sftl_free(sftl);
	f->unread_remnant = false;
	f->written[slot][128] = NULL;
	f->written[slot][129] = fragment; /* A programmed page after a blank lane head. */
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	f->written[slot][129] = NULL;
	/* A context site saved with valid pages: one 13G36 has refilled. */
	put_unaligned_le16(1, entry + 2);
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_free(sftl);
	sftl = NULL;
	put_unaligned_le16(0, entry + 2);
	/* Even when the saved block count is zero, the saved map must agree. */
	range = f->checkpoint->records[32].data + 8;
	original = get_unaligned_le32(range);
	put_unaligned_le32(TEST_NATIVE_SPARE * APPLE_SFTL_STRIDE, range);
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	put_unaligned_le32(original, range);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	apple_sftl_free(sftl);
	apple_sftl_checkpoint_free(f->checkpoint);
}

static int sftl_test_erase_native_free(void *priv, unsigned int bus, unsigned int cau,
				       unsigned int block)
{
	struct sftl_fixture *f = priv;

	f->erases++;
	if (bus || cau || block != 5 || !f->written[0])
		return -EPERM;
	memset(f->written[0], 0, 128 * sizeof(*f->written[0]));
	return 0;
}

static int sftl_test_account_retired(void *priv, u32 block, u16 old_wear, u16 new_wear,
				     enum apple_sftl_retired_phase phase)
{
	struct sftl_fixture *f = priv;

	if (block != 5 || old_wear != 47 || new_wear != 48)
		return -EINVAL;
	if (phase == APPLE_SFTL_PREPARE_RETIRED) {
		f->retired_prepares++;
		return f->erases ? -EINVAL : f->retired_prepare_error;
	}
	f->retired_finishes++;
	return f->erases == 1 && f->retired_prepares ? f->retired_finish_error : -EINVAL;
}

static const struct apple_sftl_checkpoint_ops sftl_test_retired_ops = {
	.account_retired = sftl_test_account_retired,
};

/* Both recovered maps have released the old ordinary data. Direct erase
 * still requires the native checkpoint to have retired its ownership.
 */
static void sftl_test_native_retired_ownership(struct kunit *test)
{
	static const struct { u8 role, flags; u16 live; } cases[] = {
		{ 3, 64, 0 }, { 3, 64, 1 }, { 7, 64, 0 }, { 8, 64, 0 },
		{ 9, 8, 0 }, { 9, 64, 1 },
	};
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	unsigned int programs, i;
	u8 *entry;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	f->checkpoint_slot = true;
	KUNIT_ASSERT_EQ(test, sftl_test_gc_medium(f, data, GC_CHECKPOINT_AFTER_OVERWRITE), 0);
	KUNIT_ASSERT_EQ(test, sftl_test_native_context(f), 0);
	f->ops.erase_block = sftl_test_erase_native_free;
	programs = f->programs;
	entry = f->checkpoint->records[8].data + 5 * 8;
	put_unaligned_le16(47, entry + 6);
	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		entry[0] = cases[i].role;
		entry[1] = cases[i].flags;
		put_unaligned_le16(cases[i].live, entry + 2);
		/* Saved as context and holding data: a former site 13G36 has
		 * refilled, typed from its pages (stale_context_role).
		 */
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		apple_sftl_set_checkpoint_ops(sftl, &sftl_test_retired_ops, f);
		KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 480, data, 1),
				-ENOSPC);
		KUNIT_EXPECT_EQ(test, f->programs, programs);
		KUNIT_EXPECT_EQ(test, f->erases, 0U);
		apple_sftl_free(sftl);
	}
	entry[0] = 9;
	entry[1] = 64;
	put_unaligned_le16(0, entry + 2);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	/* The retired block shows in the headroom, and why it is not taken. */
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_GE(test, info.free_retired, 1U);
	KUNIT_EXPECT_FALSE(test, info.reclaim);
	KUNIT_EXPECT_FALSE(test, info.can_save);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 480, data, 1), -ENOSPC);
	apple_sftl_set_checkpoint_ops(sftl, &sftl_test_retired_ops, f);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_TRUE(test, info.reclaim);
	KUNIT_EXPECT_FALSE(test, info.can_save);
	put_unaligned_le16(48, entry + 6);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 480, data, 1), -EBADMSG);
	KUNIT_EXPECT_EQ(test, f->retired_prepares, 0U);
	apple_sftl_free(sftl);
	put_unaligned_le16(0xffff, entry + 6);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_set_checkpoint_ops(sftl, &sftl_test_retired_ops, f);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 480, data, 1), -ENOSPC);
	KUNIT_EXPECT_EQ(test, f->retired_prepares, 0U);
	apple_sftl_free(sftl);
	put_unaligned_le16(47, entry + 6);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_set_checkpoint_ops(sftl, &sftl_test_retired_ops, f);
	f->retired_prepare_error = -EAGAIN;
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 480, data, 1), -EAGAIN);
	KUNIT_EXPECT_EQ(test, f->retired_prepares, 1U);
	KUNIT_EXPECT_EQ(test, f->retired_finishes, 0U);
	KUNIT_EXPECT_EQ(test, f->erases, 0U);
	f->retired_prepare_error = 0;
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 480, data, 1), 0);
	KUNIT_EXPECT_EQ(test, f->retired_prepares, 2U);
	KUNIT_EXPECT_EQ(test, f->retired_finishes, 1U);
	KUNIT_EXPECT_EQ(test, f->programs, programs + 1);
	KUNIT_EXPECT_EQ(test, f->erases, 1U);
	apple_sftl_free(sftl);
	apple_sftl_checkpoint_free(f->checkpoint);
}

static void sftl_test_native_retired_finish_failure(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	struct apple_sftl *sftl = NULL;
	u8 *entry;
	u32 programs;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	f->checkpoint_slot = true;
	KUNIT_ASSERT_EQ(test, sftl_test_gc_medium(f, data, GC_CHECKPOINT_AFTER_OVERWRITE), 0);
	KUNIT_ASSERT_EQ(test, sftl_test_native_context(f), 0);
	f->ops.erase_block = sftl_test_erase_native_free;
	programs = f->programs;
	entry = f->checkpoint->records[8].data + 5 * 8;
	entry[0] = 9;
	entry[1] = 64;
	put_unaligned_le16(47, entry + 6);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_set_checkpoint_ops(sftl, &sftl_test_retired_ops, f);
	f->retired_finish_error = -EIO;
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 480, data, 1), -EIO);
	KUNIT_EXPECT_EQ(test, f->retired_prepares, 1U);
	KUNIT_EXPECT_EQ(test, f->retired_finishes, 1U);
	KUNIT_EXPECT_EQ(test, f->erases, 1U);
	f->retired_finish_error = 0;
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 480, data, 1), -EIO);
	KUNIT_EXPECT_EQ(test, f->erases, 1U);
	KUNIT_EXPECT_EQ(test, f->programs, programs);
	apple_sftl_free(sftl);
	apple_sftl_checkpoint_free(f->checkpoint);
}

static void sftl_test_gc_retries_reservation(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	unsigned int programs;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, sftl_test_gc_live_medium(f, data), 0);
	f->ops.erase_block = sftl_test_erase_block;
	f->fail_reserve_once = true;
	programs = f->programs;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_set_checkpoint_ops(sftl, &sftl_test_gc_ops, f);
	memset(data, 'R', 4096);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), -ENOMEM);
	KUNIT_EXPECT_EQ(test, f->programs, programs);
	KUNIT_EXPECT_EQ(test, f->erases, 0U);
	KUNIT_EXPECT_EQ(test, f->installs, 0U);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), 0);
	KUNIT_EXPECT_EQ(test, f->erases, 1U);
	KUNIT_EXPECT_EQ(test, f->installs, 1U);
	apple_sftl_free(sftl);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	sftl_test_gc_relocated_data(test, sftl, data, 'R');
	apple_sftl_free(sftl);
	apple_sftl_checkpoint_free(f->checkpoint);
}

static void sftl_test_gc_relocates_on_write(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL, *cold = NULL;
	struct apple_sftl_snapshot *before, *after;
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	struct sftl_test_page *page, *copy;
	u8 saved[APPLE_PPN_OOB_SIZE];
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	f->sequence_bias = 0x20000ULL - (TEST_APPEND_FIRST + 479 + 4 + 6);
	KUNIT_ASSERT_EQ(test, sftl_test_gc_live_medium(f, data), 0);
	/* The five live donor chunks already came from a previous user epoch. */
	page = sftl_test_written(f, 0, 0, 120);
	KUNIT_ASSERT_NOT_NULL(test, page);
	KUNIT_ASSERT_EQ(test, get_unaligned_le32(page->data + 475 * 16 + 12), 5U);
	put_unaligned_le32(0, page->data + 475 * 16 + 4);
	for (i = 475; i < 480; i++) {
		page = sftl_test_written(f, 0, 0, i / 4);
		KUNIT_ASSERT_NOT_NULL(test, page);
		put_unaligned_le32(0, page->oob + i % 4 * 16 + 12);
	}
	f->ops.erase_block = sftl_test_erase_block;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_set_checkpoint_ops(sftl, &sftl_test_gc_ops, f);
	memset(data, 'W', 4096);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), 0);
	KUNIT_EXPECT_EQ(test, f->installs, 1U);
	KUNIT_EXPECT_EQ(test, f->erases, 1U);
	KUNIT_EXPECT_PTR_EQ(test, sftl_test_written(f, 0, 0, 0), NULL);
	for (i = 0; i < 5; i++) {
		unsigned int slot = 3 + i; /* Head padding repeats the first key. */

		page = sftl_test_written(f, 1, 0, slot / 4);
		KUNIT_ASSERT_NOT_NULL(test, page);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(page->oob + (slot % 4) * 16 + 8),
				TEST_APPEND_BASE + i);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(page->oob + (slot % 4) * 16 + 12), 0U);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(page->oob + (slot % 4) * 16 + 4),
				i < 2 ? 1U : 2U);
		sftl_test_expect_fill(test, page->data + slot % 4 * 4096, 119 + i);
	}
	page = sftl_test_written(f, 1, 0, 2);
	KUNIT_ASSERT_NOT_NULL(test, page);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(page->oob + 8), TEST_APPEND_BASE + 5);
	sftl_test_gc_relocated_data(test, sftl, data, 'W');
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &cold), 0);
	sftl_test_gc_relocated_data(test, cold, data, 'W');
	apple_sftl_free(cold);

	/* Close the same block across the checkpoint's sequence gap. */
	memset(data, 'Z', APPLE_PPN_PAGE_SIZE);
	for (i = 3; i < TEST_APPEND_PROGRAMS; i++)
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 4 * i, data, 4), 0);
	/* All five sequential keys share one historical age across the weave carry. */
	page = sftl_test_written(f, 1, 0, 120);
	KUNIT_ASSERT_NOT_NULL(test, page);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(page->data + 3 * 16), 3U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(page->data + 3 * 16 + 4), 0U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(page->data + 3 * 16 + 8), TEST_APPEND_BASE);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(page->data + 3 * 16 + 12), 5U);
	KUNIT_ASSERT_EQ(test, get_unaligned_le32(page->data + 4 * 16 + 4), 2U);
	put_unaligned_le32(3, page->data + 4 * 16 + 4);
	/* 13G36 takes a record by type and LBA; the epoch is not looked at. */
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &cold), 0);
	apple_sftl_free(cold);
	put_unaligned_le32(2, page->data + 4 * 16 + 4);
	page = sftl_test_written(f, 1, 0, 127);
	KUNIT_ASSERT_NOT_NULL(test, page);
	KUNIT_EXPECT_EQ(test, page->oob[0], (u8)0x1c);
	/* A power cut before the last footer program leaves a recoverable prefix. */
	f->written[1][127] = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &cold), 0);
	sftl_test_gc_relocated_data(test, cold, data, 'W');
	apple_sftl_free(cold);
	/* Move one sequence gap outside the checkpoint, keeping the post-
	 * checkpoint journal and partial footer intact. Recovery must reject it.
	 */
	copy = sftl_test_written(f, 1, 0, 1);
	memcpy(saved, copy->oob, sizeof(saved));
	for (i = 0; i < 4; i++) {
		u8 *meta = copy->oob + i * 16;
		u64 seq = get_unaligned_le64(meta) >> 16;

		sftl_test_meta(meta, 1, 0, seq + 1, get_unaligned_le32(meta + 8));
	}
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &cold), -EBADMSG);
	apple_sftl_free(cold);
	memcpy(copy->oob, saved, sizeof(saved));
	f->written[1][127] = page;
	memset(data, 'Z', APPLE_PPN_PAGE_SIZE);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 480, data, 1), 0);
	KUNIT_ASSERT_NOT_NULL(test, sftl_test_written(f, 0, 0, 0));
	KUNIT_EXPECT_EQ(test, f->erases, 1U);
	KUNIT_ASSERT_EQ(test, apple_sftl_snapshot(sftl, 65536, &before), 0);
	apple_sftl_free(sftl);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &cold), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_snapshot(cold, 65536, &after), 0);
	KUNIT_ASSERT_EQ(test, after->nr_runs, before->nr_runs);
	KUNIT_EXPECT_MEMEQ(test, after->runs, before->runs, before->nr_runs * sizeof(*before->runs));
	apple_sftl_snapshot_free(after);
	apple_sftl_snapshot_free(before);
	sftl_test_gc_relocated_data(test, cold, data, 'W');
	KUNIT_ASSERT_EQ(test, apple_sftl_read(cold, TEST_APPEND_BASE + 480, data), 0);
	sftl_test_expect_fill(test, data, 'Z');
	apple_sftl_free(cold);
	apple_sftl_checkpoint_free(f->checkpoint);
}

static void sftl_test_gc_relocation_stops_before_erase(struct kunit *test)
{
	static const struct {
		enum sftl_test_commit commit;
		bool copy_error;
	} modes[] = {
		{ .copy_error = true },
		{ .commit = SFTL_COMMIT_IO_ERROR },
		{ .commit = SFTL_COMMIT_BAD_READBACK },
		{ .commit = SFTL_COMMIT_UNPUBLISHED },
	};
	unsigned int mode;

	for (mode = 0; mode < ARRAY_SIZE(modes); mode++) {
		struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
		struct apple_sftl *sftl = NULL;
		u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
		unsigned int i, programs;

		KUNIT_ASSERT_NOT_NULL(test, f);
		KUNIT_ASSERT_NOT_NULL(test, data);
		/* Cold recovery must replay historical ages under the old checkpoint. */
		f->sequence_bias = 0x20000ULL - (TEST_APPEND_FIRST + 479 + 4 + 6);
		KUNIT_ASSERT_EQ(test, sftl_test_gc_live_medium(f, data), 0);
		f->ops.erase_block = sftl_test_erase_block;
		f->commit = modes[mode].commit;
		if (modes[mode].copy_error) {
			/* The second copied page lands, but completion reports a failure. */
			f->fail_program = f->programs + 2;
			f->uncertain_program = true;
		}
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		apple_sftl_set_checkpoint_ops(sftl, &sftl_test_gc_ops, f);
		KUNIT_EXPECT_LT(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), 0);
		KUNIT_EXPECT_EQ(test, f->installs, modes[mode].copy_error ? 0U : 1U);
		KUNIT_EXPECT_EQ(test, f->erases, 0U);
		for (i = 0; i < 128; i++)
			KUNIT_ASSERT_NOT_NULL(test, sftl_test_written(f, 0, 0, i));
		KUNIT_EXPECT_PTR_EQ(test, sftl_test_written(f, 1, 0, 2), NULL);
		programs = f->programs;
		KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5, data, 1), -EIO);
		KUNIT_EXPECT_EQ(test, f->programs, programs);
		apple_sftl_free(sftl);
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		sftl_test_gc_relocated_data(test, sftl, data, 0);
		apple_sftl_free(sftl);
		if (modes[mode].copy_error) {
			/* Another user epoch on a page before a valid one: 13G36
			 * takes records by type and LBA (type_lba_records).
			 */
			struct sftl_test_page *page = sftl_test_written(f, 1, 0, 0);

			KUNIT_ASSERT_NOT_NULL(test, page);
			KUNIT_ASSERT_NOT_NULL(test, sftl_test_written(f, 1, 0, 1));
			put_unaligned_le32(3, page->oob + 12);
			KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
			apple_sftl_free(sftl);
		}
		apple_sftl_checkpoint_free(f->checkpoint);
	}
}

static void sftl_test_gc_preserves_last_sequences(struct kunit *test)
{
	struct sftl_fixture *f = sftl_test_fixture(test, SFTL_NO_FAULT);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u8 *data = kunit_kmalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	const u64 limit = (1ULL << 48) - 1;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	/* Copy (8) and checkpoint (4) would exhaust the remaining sequence IDs. */
	f->sequence_bias = limit - (TEST_APPEND_FIRST + 479 + 4) - 12;
	KUNIT_ASSERT_EQ(test, sftl_test_gc_live_medium(f, data), 0);
	f->ops.erase_block = sftl_test_erase_block;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_ASSERT_EQ(test, info.sequence, limit - 12);
	apple_sftl_set_checkpoint_ops(sftl, &sftl_test_gc_ops, f);
	memset(data, 'B', 4096);
	for (i = 0; i < 3; i++)
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 5 + i, data, 1), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, TEST_APPEND_BASE + 8, data, 1), -EOVERFLOW);
	KUNIT_EXPECT_EQ(test, f->erases, 0U);
	KUNIT_EXPECT_EQ(test, f->installs, 0U);
	KUNIT_EXPECT_EQ(test, f->programs, 131U);
	apple_sftl_free(sftl);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.sequence, limit);
	sftl_test_gc_relocated_data(test, sftl, data, 'B');
	apple_sftl_free(sftl);
	apple_sftl_checkpoint_free(f->checkpoint);
}

/*
 * Synthetic 16 GB medium: two CAUs per bus, 1064 blocks of 256 pages, four
 * lanes, 1055 superblocks of 4096 slots. No captured device bytes.
 */
#define T16_LANES		4U
#define T16_PAGES		256U
#define T16_BLOCKS		1064U
#define T16_SUBBLOCKS		1055U
#define T16_STRIDE		(T16_LANES * T16_PAGES * 4)
#define T16_LPAGES		3906266U
#define T16_DISK		3906250U
#define T16_UNMAPPED		0x7fffffU
#define T16_CONTEXT		1U
#define T16_CONTEXT_BASE	1000000ULL
#define T16_OLD			2U	/* closed before the checkpoint */
#define T16_OLD_BASE		100ULL
#define T16_NEW			5U	/* closed after it, lane 2 retired */
#define T16_NEW_LBA		2000U
#define T16_NEW_RUN		10U
#define T16_SUMMARY		4U
#define T16_NEXT		6U	/* first page follows the new block's summary */
#define T16_NEXT_LBA		3000U
#define T16_REMNANT		7U	/* a context block of an older format */
#define T16_OPEN		6U	/* open after the new block, all lanes */
#define T16_OPEN_LBA		3000U
/* The same layout on the iPhone 5: 1056 blocks, 1046 superblocks. */
#define N42_BLOCKS		1056U
#define N42_SUBBLOCKS		1046U

struct t16_fixture {
	struct apple_ppn provider;
	struct apple_ppn_ops ops;
	u16 blocks, subblocks;	/* per CAU; the VFL is in the top two blocks */
	u16 vfl_block;		/* bank holding the VFL; the other is erased */
	bool vfl_both;		/* ... unless set: then it holds an older copy */
	bool vfl_partial;	/* ... or its page 0 on lane 0 only */
	u16 range_records;	/* range records in the context */
	bool summary_own_span;	/* the new block's span counts its summary */
	bool new_block;
	bool legacy;		/* a one-record base: a 12H321 context, not native */
	bool next_block;	/* the next block's first page carries the summary's sequences */
	bool remnant;		/* a context block the checkpoint does not use */
	u64 remnant_sequence;	/* of the remnant's first page; 50 when zero */
	bool remnant_reused;	/* erased and rewritten with the journal's next records */
	bool remnant_mixed;	/* ... but its last record is an old one */
	bool remnant_context;	/* its second chunk is a context record newer than the checkpoint */
	bool remnant_moved;	/* reused for flag-1 moves, whose user epoch is older */
	u32 hidden_key;		/* two pages of type 2, flag 1 records, then data, after the new block */
	u32 hidden_epoch_skew;	/* added to the hidden records' user epoch */
	bool hidden_last;	/* only one such page, every record with hidden_key */
	u32 moved_pre;		/* flag-1 slots the checkpoint covers, before the moves */
	u32 moved_slots;	/* type 1, flag 1 slots at the head of the next block */
	u32 moved_key;		/* first moved key; its source is the old block */
	bool moved_future;	/* the user epoch is one ahead of the sequence's */
	bool moved_last;	/* omit ordinary records after the moved slots */
	u32 trim_pre;		/* type 2, flag 1 TRIM slots the checkpoint covers, at the next block's head */
	u32 trim_slots;		/* the same after the checkpoint, targeting LBAs 0 and 1 */
	int trim_epoch_skew;	/* added to the covered or closed TRIM's user epoch */
	u32 trim_key;		/* key of the covered records when not SFTL_TRIM */
	u8 trim_flag;		/* flags of the covered records when not 1 */
	bool trim_bad_count;	/* the first TRIM above the checkpoint claims too many ranges */
	bool trim_last;		/* omit ordinary records after the TRIM slots */
	bool closed_trim;	/* one TRIM after the data run in the new closed block */
	bool open_repeat;	/* an open block starts on the summary's last sequence */
	bool refresh;		/* pages with data answer 0x42, as a package that wants them refreshed */
	u16 retired_block;	/* when set, every page of it on lane 0 answers 0x45 */
	bool dirty_ring;	/* free blocks keep lane 1 of page 0 programmed until erased */
	u16 base_spare;		/* a blank second site the base names, as 13G36 on the P105 */
	DECLARE_BITMAP(wiped, T16_BLOCKS);	/* erased by the writer */
	u32 erases, last_erased;
	u32 unerased_programs;	/* clean by status: programs into a block not erased first */
	/* Pages the writer programmed, over the synthetic medium, in two blocks. */
	u8 *store[2];
	u16 store_block[2];
	DECLARE_BITMAP(stored0, T16_LANES * T16_PAGES);
	DECLARE_BITMAP(stored1, T16_LANES * T16_PAGES);
	u32 programs;
	/* Writer pages in a sparse store freed on erase, for any number of
	 * blocks: ((block * T16_LANES) + lane) * T16_PAGES + page.
	 */
	u8 **sparse;
	u16 fill_first, fill_count;	/* the only free blocks, one lane each */
	bool stats;		/* the native statistics carry stat 9 = 1024 */
	s64 stat9_skew;		/* ... plus this, which the table does not list */
	bool new_epoch_zero;	/* the new block's records keep user epoch 0 */
	u32 cut_context;	/* context pages programmed before a power cut */
	u32 context_programs;
	/* A power cut after cut_pages data pages whose first record is one of
	 * every four LBAs from cut_lba: nothing programs or erases after it.
	 */
	u32 cut_lba, cut_pages, cut_count;
	bool cut_hit;
	u32 pad_block;		/* the block of the last pad record programmed */
	DECLARE_BITMAP(erased_since, T16_BLOCKS);
	u32 reads;		/* pages the SFTL read through read_page */
	/* A disturb after the stage's readback: the second read of the first
	 * range page programmed since this was set changes one of its runs.
	 */
	bool corrupt_range;
	u32 range_index, range_reads;
	/* read_pages: commands and rows; every fifth row reports 43 (bad_row),
	 * or every command fails (batch_fail). erase_lanes calls.
	 */
	u32 batches, batch_rows, lane_erases;
	bool bad_row, batch_fail;
};

#define T16_RAW		(APPLE_PPN_PAGE_SIZE + APPLE_PPN_OOB_SIZE)

/* Fixed records before the ranges: the native base, statistics and tables. */
static u32 t16_fixed(const struct t16_fixture *f)
{
	return f->legacy ? 1 : 24;
}

static u32 t16_records(const struct t16_fixture *f)
{
	return t16_fixed(f) + f->range_records;
}

static unsigned int t16_lanes(u32 block)
{
	return block == T16_NEW ? 3 : T16_LANES;
}

static u16 t16_usage(const struct t16_fixture *f, unsigned int lane, u32 block)
{
	if (!block)
		return 0xb002;
	if (block == T16_NEW && lane == 2)
		return 0xbffe;
	if (block >= f->blocks - 2U)
		return 0xbff1;
	if (block >= f->subblocks)
		return 0xb003;
	/* A small free pool: every other ordinary block lost all its lanes. */
	if (f->fill_count && block != T16_CONTEXT && block != T16_OLD &&
	    block != T16_NEW && block != T16_NEXT) {
		if (block >= f->fill_first && block < f->fill_first + f->fill_count)
			return lane ? 0xbffe : 0;
		return 0xbffe;
	}
	return 0;
}

static void t16_meta(u8 *meta, u8 kind, u8 flags, u64 sequence, u32 key, u32 high)
{
	put_unaligned_le64(sequence << 16 | (u16)flags << 8 | kind, meta);
	put_unaligned_le32(key, meta + 8);
	put_unaligned_le32(high, meta + 12);
}

/* The VFL bank: header at page 0, lane tables at 1..4, the checkpoint at 5. */
static int t16_vfl(struct t16_fixture *f, unsigned int lane, u32 block,
		   unsigned int page, u8 *data, u8 *oob, u8 *status)
{
	u16 group = block == f->blocks - 1U ? 0 : 1;
	bool older = block != f->vfl_block;
	unsigned int i;

	if (older && f->vfl_partial && (page || lane))
		return 0;
	if ((older && !f->vfl_partial &&
	     (!f->vfl_both || block != f->blocks - 1U - (f->vfl_block == f->blocks - 1U))) ||
	    page > T16_LANES + 1)
		return 0;
	*status = 0x40;
	memset(data, 0, APPLE_PPN_PAGE_SIZE);
	memset(oob, 0, APPLE_PPN_OOB_SIZE);
	oob[0] = 0x20;
	/* Ages count down: the other bank's copy is the older one. */
	put_unaligned_le32((older ? 0xffffffff : 0xfffffff0) - page, oob + 4);
	if (!page || page == T16_LANES + 1) {
		oob[1] = 0xff;
		oob[2] = 0xff;
		put_unaligned_le32(U32_MAX, data);
		put_unaligned_le32(T16_DISK, data + 4);
		put_unaligned_le32(0x100000, data + 8);
		put_unaligned_le16(f->subblocks, data + 12);
		put_unaligned_le16(f->subblocks, data + 14);
		for (i = 0; i < 8; i++) {
			put_unaligned_le16(f->blocks - (i < 4 ? 1 : 2), data + 0x100 + 4 * i);
			data[0x100 + 4 * i + 2] = i % 4;
		}
		for (i = 0; i < T16_LANES; i++)
			put_unaligned_le16(group << 15 | (i + 1), data + 0x200 + 32 * i);
		return 0;
	}
	oob[1] = page - 1;
	for (i = 0; i < f->blocks; i++)
		put_unaligned_le16(t16_usage(f, page - 1, i), data + 2 * i);
	memset(data + 2 * f->blocks, 0xff, APPLE_PPN_PAGE_SIZE - 2 * f->blocks);
	return 0;
}

static void t16_context_record(struct t16_fixture *f, u32 index, u8 *payload, u8 *meta)
{
	static const struct {
		u8 subtype, records;
		u16 entries;
	} groups[] = { { 1, 4, 0 }, { 2, 4, 0 }, { 3, 4, 512 }, { 5, 8, 256 }, { 6, 4, 1024 } };
	u32 i, first = 0, start = 0, entries = 0;
	u8 subtype = 4;

	memset(payload, 0, 4096);
	/* A 12H321 context has a one-record base, then only range records. */
	if (f->legacy)
		subtype = index ? 4 : 1;
	for (i = 0; !f->legacy && i < ARRAY_SIZE(groups); first += groups[i++].records) {
		if (index >= first + groups[i].records)
			continue;
		subtype = groups[i].subtype;
		start = (index - first) * groups[i].entries;
		entries = start >= f->subblocks ? 0 :
			  min_t(u32, groups[i].entries, f->subblocks - start);
		break;
	}
	t16_meta(meta, 0x1f, subtype, T16_CONTEXT_BASE + index, 0, U32_MAX);
	put_unaligned_le16(start, meta + 8);
	put_unaligned_le16(entries, meta + 10);
	if (index == 0) {
		put_unaligned_le32(f->base_spare ? 2 : 1, payload);
		put_unaligned_le32(T16_CONTEXT, payload + 4);
		put_unaligned_le32(f->base_spare, payload + 8);
	} else if (index == 3 && !f->legacy) {
		put_unaligned_le32(f->subblocks, payload + 4096 - 4);
	} else if (index == 4 && f->stats && !f->legacy) {
		u32 pos = 4, k;

		/* 45 counters as 12H321's stats serializer (0x80dd6aec) writes
		 * them; stat 9 counts the valid pages the table lists.
		 */
		put_unaligned_le32(45, payload);
		for (k = 0; k < 45; k++) {
			u32 words = k < 43 ? 2 : (k == 43 ? 22 : 116);

			put_unaligned_le32(k < 43 ? k + 1 : (k == 43 ? 255 : 254), payload + pos);
			put_unaligned_le32(words, payload + pos + 4);
			if (k == 8)
				put_unaligned_le64((u64)(1024 + f->stat9_skew), payload + pos + 8);
			pos += 8 + words * 4;
		}
	} else if (subtype == 3) {
		for (i = 0; i < entries; i++) {
			u32 block = start + i;

			payload[8 * i] = block == T16_CONTEXT ||
					 (f->base_spare && block == f->base_spare) ||
					 (block == T16_REMNANT && f->remnant) ? 7 :
					 block == T16_OLD ? 3 :
					 block == 0 ? 8 : 9;
			if (block == T16_OLD)
				put_unaligned_le16(1024, payload + 8 * i + 2);
		}
	} else if (subtype == 4 && index == t16_fixed(f)) {
		/* LBAs 0..1023 live in the old block; the rest is unmapped. */
		put_unaligned_le32(0, payload);
		put_unaligned_le32(0xfffffff0, payload + 4);
		put_unaligned_le32(T16_OLD * T16_STRIDE, payload + 8);
		put_unaligned_le32(1024, payload + 12);
		put_unaligned_le32(T16_UNMAPPED, payload + 16);
		put_unaligned_le32(T16_LPAGES - 1024, payload + 20);
		put_unaligned_le32(U32_MAX, payload + 24);
	} else if (subtype == 4) {
		memset(payload, 0xff, 8);
	}
}

static u32 t16_new_slots(void)
{
	return 3 * T16_PAGES * 4 - T16_SUMMARY;
}

/* The highest sequence the new block, its summary and the next block reach. */
static u64 t16_last(const struct t16_fixture *f)
{
	return T16_CONTEXT_BASE + t16_records(f) + t16_new_slots() + T16_SUMMARY - 1;
}

/* Address slot -> contents of the old, new and context blocks. */
static void t16_slot(struct t16_fixture *f, u32 block, u32 slot, u8 *payload, u8 *meta)
{
	u32 slots = t16_lanes(block) * T16_PAGES * 4;

	memset(payload, 0xff, 4096);
	memset(meta, 0xff, 16);
	if (block == T16_CONTEXT) {
		if (slot < t16_records(f))
			t16_context_record(f, slot, payload, meta);
		return;
	}
	if (block == T16_OLD) {
		if (slot >= slots - T16_SUMMARY) {
			t16_meta(meta, 0x1c, T16_SUMMARY << 1, T16_OLD_BASE,
				 slots - T16_SUMMARY, 0);
			put_unaligned_le16(T16_SUMMARY, meta + 12);
			put_unaligned_le16(0xffff, meta + 14);
			memset(payload, 0, 4096);
			if (slot == slots - T16_SUMMARY) {
				put_unaligned_le32(0, payload);
				put_unaligned_le32(0, payload + 4);
				put_unaligned_le32(0, payload + 8);
				put_unaligned_le32(slots - T16_SUMMARY, payload + 12);
			}
			return;
		}
		memset(payload, 'o' + slot % 7, 4096);
		put_unaligned_le32(slot, payload);
		t16_meta(meta, 1, 0, T16_OLD_BASE + slot, slot, 0);
		return;
	}
	if (block == T16_NEW && f->new_block) {
		u64 base = T16_CONTEXT_BASE + t16_records(f);
		u32 pad_start = T16_NEW_RUN + f->closed_trim;

		if (slot >= t16_new_slots()) {
			u32 index = slot - t16_new_slots();

			t16_meta(meta, 0x1c, T16_SUMMARY << 1, base,
				 t16_new_slots() + (f->summary_own_span ? T16_SUMMARY : 0), 0);
			put_unaligned_le16(T16_SUMMARY, meta + 12);
			put_unaligned_le16(0xffff, meta + 14);
			memset(payload, 0, 4096);
			if (!index) {
				/* One data run, an optional TRIM, then padding. */
				put_unaligned_le32(0, payload);
				put_unaligned_le32(base >> 16, payload + 4);
				put_unaligned_le32(T16_NEW_LBA, payload + 8);
				put_unaligned_le32(T16_NEW_RUN, payload + 12);
				payload += 16;
				if (f->closed_trim) {
					put_unaligned_le32(T16_NEW_RUN, payload);
					put_unaligned_le32(base >> 16, payload + 4);
					put_unaligned_le32(0xffff0001, payload + 8);
					put_unaligned_le32(1, payload + 12);
					payload += 16;
				}
				put_unaligned_le32(pad_start, payload);
				put_unaligned_le32(base >> 16, payload + 4);
				put_unaligned_le32(0xffff0000, payload + 8);
				put_unaligned_le32(t16_new_slots() - pad_start, payload + 12);
			}
			return;
		}
		if (slot < T16_NEW_RUN) {
			memset(payload, 'n', 4096);
			put_unaligned_le32(T16_NEW_LBA + slot, payload);
			t16_meta(meta, 1, 0, base + slot, T16_NEW_LBA + slot,
				 f->new_epoch_zero ? 0 : (base + slot) >> 16);
		} else if (slot < pad_start) {
			memset(payload, 0, 4096);
			put_unaligned_le32(1, payload);
			put_unaligned_le32(2, payload + 8);
			t16_meta(meta, 2, f->trim_flag ?: 1, base + slot, 0xffff0001,
				 ((base + slot) >> 16) + f->trim_epoch_skew);
		} else {
			memset(payload, 0, 4096);
			t16_meta(meta, 1, 0, base + slot, 0xffff0000, (base + slot) >> 16);
		}
		return;
	}
	if (block == T16_REMNANT && f->remnant && f->remnant_reused &&
	    slot < 4 && !(f->remnant_mixed && slot == 3)) {
		u32 index = slot;
		u64 sequence = T16_CONTEXT_BASE + t16_records(f) + t16_new_slots() + index;

		/* A move keeps its source's user epoch; its higher sequence wins.
		 * The 'x' payload marker is test-only: a real move copies its source.
		 */
		memset(payload, 'x', 4096);
		put_unaligned_le32(T16_NEXT_LBA + index, payload);
		t16_meta(meta, 1, f->remnant_moved, sequence, T16_NEXT_LBA + index,
			 f->remnant_moved ? 0 : sequence >> 16);
		return;
	}
	if (block == T16_REMNANT && f->remnant && f->remnant_context && slot == 1) {
		t16_meta(meta, 0x1f, 2, T16_CONTEXT_BASE + 1000, 0, U32_MAX);
		memset(payload, 0, 4096);
		return;
	}
	if (block == T16_REMNANT && f->remnant && (!slot || (f->remnant_reused && slot == 3))) {
		/* Left by an earlier format: not a context record, no base. */
		t16_meta(meta, 1, 0, f->remnant_sequence ?: 50, 5, 0);
		memset(payload, 'r', 4096);
		return;
	}
	if (block == T16_NEXT && f->hidden_last && slot < 4) {
		u64 sequence = T16_CONTEXT_BASE + t16_records(f) + t16_new_slots() + slot;

		memset(payload, 'h', 4096);
		t16_meta(meta, 2, 1, sequence, f->hidden_key, sequence >> 16);
		return;
	}
	if (block == T16_NEXT && f->hidden_key && !f->hidden_last && slot < 12) {
		u64 sequence = T16_CONTEXT_BASE + t16_records(f) + t16_new_slots() + slot;

		memset(payload, slot < 8 ? 'h' : 'x', 4096);
		if (slot < 8) {
			put_unaligned_le32(f->hidden_key + slot, payload);
			t16_meta(meta, 2, 1, sequence, f->hidden_key + slot,
				 (sequence >> 16) + f->hidden_epoch_skew);
		} else {
			put_unaligned_le32(T16_NEXT_LBA + slot - 8, payload);
			t16_meta(meta, 1, 0, sequence, T16_NEXT_LBA + slot - 8, sequence >> 16);
		}
		return;
	}
	if (block == T16_NEXT && (f->trim_pre || f->trim_slots)) {
		u64 base = T16_CONTEXT_BASE + t16_records(f) + t16_new_slots();
		u32 above = slot - f->trim_pre;

		/* iOS 9 writes a TRIM as type 2, flag 1: the key is the TRIM tag. */
		if (slot < f->trim_pre) {
			u64 sequence = T16_CONTEXT_BASE - f->trim_pre + slot;

			memset(payload, 0, 4096);
			t16_meta(meta, 2, f->trim_flag ?: 1, sequence, f->trim_key ?: 0xffff0001,
				 (sequence >> 16) + f->trim_epoch_skew);
		} else if (above < f->trim_slots) {
			u64 sequence = base + above;

			memset(payload, 0, 4096);
			t16_meta(meta, 2, 1, sequence, 0xffff0001, sequence >> 16);
			if (!above) {
				put_unaligned_le32(f->trim_bad_count ? 4096 : 1, payload);
				put_unaligned_le32(0, payload + 4);
				put_unaligned_le32(2, payload + 8);
			}
		} else if (!f->trim_last && above < f->trim_slots + 4) {
			u64 sequence = base + above;

			memset(payload, 'x', 4096);
			put_unaligned_le32(T16_NEXT_LBA + above - f->trim_slots, payload);
			t16_meta(meta, 1, 0, sequence, T16_NEXT_LBA + above - f->trim_slots,
				 sequence >> 16);
		}
		return;
	}
	if (block == T16_NEXT && f->moved_slots) {
		u64 sequence = T16_CONTEXT_BASE + t16_records(f) + t16_new_slots() +
			       slot - f->moved_pre;
		u32 key;

		if (slot < f->moved_pre) {
			/* Flag-1 data the checkpoint already covers. */
			key = T16_NEXT_LBA + 8 + slot;
			memset(payload, 's', 4096);
			t16_meta(meta, 1, 1, T16_CONTEXT_BASE - f->moved_pre + slot, key, 0);
		} else if (slot < f->moved_pre + f->moved_slots) {
			slot -= f->moved_pre;
			/* A move keeps its source's user epoch; its higher sequence wins.
			 * The 'g' marker is test-only: a real move copies its source.
			 */
			key = f->moved_key + slot;
			memset(payload, 'g', 4096);
			t16_meta(meta, 1, 1, sequence, key,
				 f->moved_future ? (sequence >> 16) + 1 : 0);
		} else if (!f->moved_last && slot < f->moved_pre + f->moved_slots + 4) {
			slot -= f->moved_pre + f->moved_slots;
			key = T16_NEXT_LBA + slot;
			memset(payload, 'x', 4096);
			t16_meta(meta, 1, 0, sequence, key, sequence >> 16);
		} else {
			return;
		}
		put_unaligned_le32(key, payload);
		return;
	}
	if (block == T16_NEXT && f->next_block && slot < T16_SUMMARY) {
		u64 sequence = T16_CONTEXT_BASE + t16_records(f) + t16_new_slots() + slot;

		memset(payload, 'x', 4096);
		put_unaligned_le32(T16_NEXT_LBA + slot, payload);
		t16_meta(meta, 1, 0, sequence, T16_NEXT_LBA + slot, sequence >> 16);
	}
	/*
	 * The open block's first record repeats the last sequence the new
	 * block's summary counted; the next three continue from there.
	 */
	if (block == T16_OPEN && f->open_repeat && slot < 4) {
		u64 sequence = t16_last(f) + slot;

		memset(payload, 'r', 4096);
		put_unaligned_le32(T16_OPEN_LBA + slot, payload);
		t16_meta(meta, 1, 0, sequence, T16_OPEN_LBA + slot, sequence >> 16);
	}
}

static unsigned long *t16_stored_bits(struct t16_fixture *f, unsigned int i)
{
	return i ? f->stored1 : f->stored0;
}

static bool t16_stored(struct t16_fixture *f, unsigned int lane, u32 block,
		       unsigned int page, u8 *data, u8 *oob)
{
	unsigned int i, bit = lane * T16_PAGES + page;

	for (i = 0; i < ARRAY_SIZE(f->store); i++) {
		const u8 *raw;

		if (!f->store[i] || f->store_block[i] != block ||
		    !test_bit(bit, t16_stored_bits(f, i)))
			continue;
		raw = f->store[i] + bit * T16_RAW;
		memcpy(data, raw, APPLE_PPN_PAGE_SIZE);
		memcpy(oob, raw + APPLE_PPN_PAGE_SIZE, APPLE_PPN_OOB_SIZE);
		return true;
	}
	return false;
}

static u32 t16_sparse_index(u32 block, unsigned int lane, unsigned int page)
{
	return (block * T16_LANES + lane) * T16_PAGES + page;
}

static int t16_read_page(void *priv, unsigned int bus, unsigned int cau,
			 unsigned int block, unsigned int page, bool context,
			 u8 *data, u8 *oob, u8 *status)
{
	struct t16_fixture *f = priv;
	unsigned int lane = cau * 2 + bus, width, index, chunk, i;

	if (bus >= 2 || cau >= 2 || block >= f->blocks ||
	    page >= (context ? T16_PAGES / 2 : T16_PAGES))
		return -EINVAL;
	memset(data, 0xff, APPLE_PPN_PAGE_SIZE);
	memset(oob, 0xff, APPLE_PPN_OOB_SIZE);
	*status = 0x49;
	if (f->retired_block && block == f->retired_block && !lane) {
		/* A retired page has no data phase: the provider hands zeros. */
		memset(data, 0, APPLE_PPN_PAGE_SIZE);
		memset(oob, 0, APPLE_PPN_OOB_SIZE);
		*status = 0x45;
		return 0;
	}
	if (context)
		return t16_vfl(f, lane, block, page, data, oob, status);
	if (f->sparse && f->sparse[t16_sparse_index(block, lane, page)]) {
		u8 *raw = f->sparse[t16_sparse_index(block, lane, page)];

		if (f->corrupt_range && t16_sparse_index(block, lane, page) == f->range_index &&
		    ++f->range_reads == 2)
			put_unaligned_le32(get_unaligned_le32(raw + 8) ^ 4, raw + 8);

		memcpy(data, raw, APPLE_PPN_PAGE_SIZE);
		memcpy(oob, raw + APPLE_PPN_PAGE_SIZE, APPLE_PPN_OOB_SIZE);
		*status = 0x40;
		return 0;
	}
	if (t16_stored(f, lane, block, page, data, oob)) {
		*status = 0x40;
		return 0;
	}
	if (block >= f->subblocks || t16_usage(f, lane, block) || test_bit(block, f->wiped))
		return 0;
	width = t16_lanes(block);
	/* Lanes of the superblock in order, the retired lane skipped. */
	for (index = 0, i = 0; i < lane; i++)
		if (!t16_usage(f, i, block))
			index++;
	for (chunk = 0; chunk < 4; chunk++)
		t16_slot(f, block, (page * width + index) * 4 + chunk,
			 data + chunk * 4096, oob + chunk * 16);
	if (memchr_inv(oob, 0xff, APPLE_PPN_OOB_SIZE))
		*status = f->refresh ? 0x42 : 0x40;
	/* A dirty-free block whose head reads blank on lane 0 only. */
	if (f->dirty_ring && !page && lane == 1 && block != T16_NEXT &&
	    !memchr_inv(data, 0xff, APPLE_PPN_PAGE_SIZE) &&
	    !memchr_inv(oob, 0xff, APPLE_PPN_OOB_SIZE)) {
		/* An old record from before the checkpoint. */
		data[0] = 0;
		t16_meta(oob, 1, 0, 50, block, 0);
		*status = 0x40;
	}
	return 0;
}

static int t16_erase_block(void *priv, unsigned int bus, unsigned int cau,
			   unsigned int block)
{
	struct t16_fixture *f = priv;
	unsigned int lane = cau * 2 + bus, i;

	if (bus >= 2 || cau >= 2 || !block || block >= f->subblocks)
		return -EINVAL;
	if (f->cut_hit)
		return -EIO;
	for (i = 0; i < ARRAY_SIZE(f->store); i++)
		if (f->store[i] && f->store_block[i] == block)
			bitmap_clear(t16_stored_bits(f, i), lane * T16_PAGES, T16_PAGES);
	if (f->sparse) {
		for (i = 0; i < T16_PAGES; i++) {
			u32 index = t16_sparse_index(block, lane, i);

			kfree(f->sparse[index]);
			f->sparse[index] = NULL;
		}
	}
	__set_bit(block, f->erased_since);
	__set_bit(block, f->wiped);
	f->erases++;
	f->last_erased = block;
	return 0;
}

static void t16_vfree(void *p)
{
	vfree(p);
}

/* As the controllers do: only a page that reads back erased is programmed. */
static int t16_program_page(void *priv, unsigned int bus, unsigned int cau,
			    unsigned int block, unsigned int page,
			    const u8 *data, const u8 *oob)
{
	struct t16_fixture *f = priv;
	unsigned int lane = cau * 2 + bus, bit = lane * T16_PAGES + page, i;
	u8 *raw, *page_buf, oob_buf[APPLE_PPN_OOB_SIZE], status;
	int ret;

	if (bus >= 2 || cau >= 2 || block >= f->blocks || page >= T16_PAGES)
		return -EINVAL;
	/* A page the package calls clean may hold data: the writer erases first. */
	if (f->provider.clean_by_status && !test_bit(block, f->wiped)) {
		f->unerased_programs++;
		return -EIO;
	}
	page_buf = kmalloc(APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	if (!page_buf)
		return -ENOMEM;
	ret = t16_read_page(f, bus, cau, block, page, false, page_buf, oob_buf, &status);
	if (!ret && (status != 0x49 || memchr_inv(page_buf, 0xff, APPLE_PPN_PAGE_SIZE) ||
		     memchr_inv(oob_buf, 0xff, sizeof(oob_buf))))
		ret = -EEXIST;
	kfree(page_buf);
	if (ret)
		return ret;
	/* A power cut: this and every later context page stays blank. */
	if (oob[0] == 0x1f && f->cut_context && ++f->context_programs > f->cut_context)
		return -EIO;
	if (f->cut_hit)
		return -EIO;
	if (f->cut_pages && oob[0] == 1 && get_unaligned_le32(oob + 8) >= f->cut_lba &&
	    get_unaligned_le32(oob + 8) < 0xffff0000U &&
	    !((get_unaligned_le32(oob + 8) - f->cut_lba) % 4) && ++f->cut_count > f->cut_pages) {
		f->cut_hit = true;
		return -EIO;
	}
	if (get_unaligned_le32(oob + 8) == 0xffff0000)
		f->pad_block = block;
	if (f->sparse) {
		u8 **slot = &f->sparse[t16_sparse_index(block, lane, page)];

		if (f->corrupt_range && f->range_index == U32_MAX && oob[0] == 0x1f && oob[1] == 4)
			f->range_index = t16_sparse_index(block, lane, page);

		*slot = kmalloc(T16_RAW, GFP_KERNEL);
		if (!*slot)
			return -ENOMEM;
		memcpy(*slot, data, APPLE_PPN_PAGE_SIZE);
		memcpy(*slot + APPLE_PPN_PAGE_SIZE, oob, APPLE_PPN_OOB_SIZE);
		f->programs++;
		return 0;
	}
	for (i = 0; i < ARRAY_SIZE(f->store); i++)
		if (f->store[i] && f->store_block[i] == block)
			break;
	if (i == ARRAY_SIZE(f->store)) {
		for (i = 0; i < ARRAY_SIZE(f->store) && f->store[i]; i++)
			;
		if (i == ARRAY_SIZE(f->store))
			return -ENOSPC;
		f->store[i] = vzalloc(T16_LANES * T16_PAGES * T16_RAW);
		if (!f->store[i])
			return -ENOMEM;
		f->store_block[i] = block;
	}
	raw = f->store[i] + bit * T16_RAW;
	memcpy(raw, data, APPLE_PPN_PAGE_SIZE);
	memcpy(raw + APPLE_PPN_PAGE_SIZE, oob, APPLE_PPN_OOB_SIZE);
	set_bit(bit, t16_stored_bits(f, i));
	f->programs++;
	return 0;
}

/* The reads the SFTL itself issues; the program's own blank check is not one. */
static int t16_counted_read(void *priv, unsigned int bus, unsigned int cau,
			    unsigned int block, unsigned int page, bool context,
			    u8 *data, u8 *oob, u8 *status)
{
	struct t16_fixture *f = priv;

	f->reads++;
	return t16_read_page(priv, bus, cau, block, page, context, data, oob, status);
}

/* Rows grouped by bus, as a two-bus provider takes them. */
static int t16_read_pages(void *priv, struct apple_ppn_read *pages, unsigned int n)
{
	struct t16_fixture *f = priv;
	unsigned int i, per_bus[2] = {};

	f->batches++;
	if (f->batch_fail)
		return -EIO;
	for (i = 0; i < n; i++) {
		struct apple_ppn_read *p = &pages[i];

		if (p->bus >= 2 || (i && pages[i - 1].bus > p->bus) ||
		    ++per_bus[p->bus] > APPLE_PPN_READ_MAX_PER_BUS)
			return -EINVAL;
	}
	for (i = 0; i < n; i++) {
		struct apple_ppn_read *p = &pages[i];

		p->ret = t16_read_page(f, p->bus, p->cau, p->block, p->page, false,
				       p->data, p->oob, &p->status);
		if (f->bad_row && !(++f->batch_rows % 5))
			p->status = 0x43;
		else if (!f->bad_row)
			f->batch_rows++;
	}
	return 0;
}

static int t16_erase_block(void *priv, unsigned int bus, unsigned int cau,
			   unsigned int block);

static int t16_erase_lanes(void *priv, unsigned int block, u16 lanes, unsigned long deadline)
{
	struct t16_fixture *f = priv;
	unsigned int lane;
	int ret;

	f->lane_erases++;
	for (lane = 0; lane < T16_LANES; lane++) {
		if (!(lanes & BIT(lane)))
			continue;
		ret = t16_erase_block(priv, lane & 1, lane >> 1, block);
		if (ret)
			return ret;
	}
	return 0;
}

static struct t16_fixture *t16_fixture(struct kunit *test)
{
	struct t16_fixture *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);

	if (!f)
		return NULL;
	f->ops.read_page = t16_counted_read;
	f->provider = (struct apple_ppn) {
		.ops = &f->ops, .priv = f, .buses = 2, .caus = 2,
		.blocks = T16_BLOCKS, .pages = T16_PAGES,
	};
	f->blocks = T16_BLOCKS;
	f->subblocks = T16_SUBBLOCKS;
	f->vfl_block = 1063;
	f->range_records = 32;
	f->new_block = true;
	f->summary_own_span = true;
	return f;
}

static void t16_expect_page(struct kunit *test, struct apple_sftl *sftl, u32 lba,
			    u8 fill, u32 first_word)
{
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, lba, data), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(data), first_word);
	KUNIT_EXPECT_EQ(test, data[4], fill);
	KUNIT_EXPECT_EQ(test, data[4095], fill);
}

/* The reader registers on the 16 GB layout, read-only, through a summary
 * that counts its own chunks and a padded run, and exposes 16 GB.
 */
static void sftl_test_16gb_medium(struct kunit *test)
{
	struct t16_fixture *f = t16_fixture(test);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	f->legacy = true;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_TRUE(test, info.read_only);
	KUNIT_EXPECT_EQ(test, info.disk_pages, T16_DISK);
	KUNIT_EXPECT_EQ(test, info.logical_pages, T16_LPAGES);
	KUNIT_EXPECT_EQ(test, info.checkpoint_sequence, T16_CONTEXT_BASE + t16_records(f) - 1);
	KUNIT_EXPECT_EQ(test, info.journal_sequence,
			t16_last(f));
	t16_expect_page(test, sftl, 0, 'o', 0);
	t16_expect_page(test, sftl, 1023, 'o' + 1023 % 7, 1023);
	t16_expect_page(test, sftl, T16_NEW_LBA + 3, 'n', T16_NEW_LBA + 3);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 1500, data), 0);
	KUNIT_EXPECT_TRUE(test, !memchr_inv(data, 0, 4096));
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, T16_LPAGES - 1, data), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_read(sftl, T16_LPAGES, data), -EINVAL);
	memset(data, 'w', 4096);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, 0, data, 1), -EROFS);
	t16_expect_page(test, sftl, 0, 'o', 0);
	apple_sftl_free(sftl);
}

/* iOS 9.3.5 (13G36) media on a 16 GB unit has a native context. A closing
 * summary that counts its own chunks takes none of those sequences: the next
 * block's first page carries them. Taking them too duplicated each sequence
 * and stopped journal replay. A 12H321 context still takes them.
 */
static void sftl_test_16gb_native_summary(struct kunit *test)
{
	struct t16_fixture *f = t16_fixture(test);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->next_block = true;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, t16_last(f));
	t16_expect_page(test, sftl, T16_NEW_LBA + 3, 'n', T16_NEW_LBA + 3);
	t16_expect_page(test, sftl, T16_NEXT_LBA, 'x', T16_NEXT_LBA);
	t16_expect_page(test, sftl, T16_NEXT_LBA + 3, 'x', T16_NEXT_LBA + 3);
	apple_sftl_free(sftl);

	/* In a 12H321 context the summary takes those sequences itself. */
	f->legacy = true;
	f->next_block = false;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, t16_last(f));
	apple_sftl_free(sftl);
	/* Both together would count every sequence twice. */
	f->next_block = true;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	f->next_block = false;
	/* A native context without it ends at the last padded slot. */
	f->legacy = false;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, t16_last(f) - T16_SUMMARY);
	apple_sftl_free(sftl);
}

/* A block the checkpoint reserves as context but whose first page has no
 * base header does not stop a 16 GB medium from loading: reads need only the
 * checkpoint. Writes stay off, which the reader-only 16 GB layout does anyway.
 * A block with a sequence at or past the checkpoint's is still refused.
 */
static void sftl_test_16gb_context_remnant(struct kunit *test)
{
	struct t16_fixture *f = t16_fixture(test);
	struct apple_sftl *sftl = NULL;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->remnant = true;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	t16_expect_page(test, sftl, 0, 'o', 0);
	t16_expect_page(test, sftl, T16_NEW_LBA + 3, 'n', T16_NEW_LBA + 3);
	apple_sftl_free(sftl);

	/* A block newer than the selected checkpoint may hold a later save. */
	f->remnant_sequence = T16_CONTEXT_BASE;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	f->remnant_sequence = T16_CONTEXT_BASE - 1;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_free(sftl);

	/* Newer context records are refused, wherever the block's head is. */
	f->remnant_sequence = 0;
	f->remnant_context = true;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
}

/* iOS erases a former context block and writes data to it after the
 * checkpoint: the role table is older than the journal. The block is not a
 * remnant; replay maps its records and the medium loads. A page that also
 * holds an old record is not that case and is refused.
 */
static void sftl_test_16gb_reused_context_block(struct kunit *test)
{
	struct t16_fixture *f = t16_fixture(test);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u32 i;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->remnant = true;
	f->remnant_reused = true;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, t16_last(f));
	for (i = 0; i < 4; i++)
		t16_expect_page(test, sftl, T16_NEXT_LBA + i, 'x', T16_NEXT_LBA + i);
	t16_expect_page(test, sftl, T16_NEW_LBA + 3, 'n', T16_NEW_LBA + 3);
	apple_sftl_free(sftl);

	f->remnant_mixed = true;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	KUNIT_EXPECT_PTR_EQ(test, sftl, NULL);
}

static void sftl_test_16gb_moved_context_spare(struct kunit *test)
{
	struct t16_fixture *f = t16_fixture(test);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u32 i;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->remnant = true;
	f->remnant_reused = true;
	f->remnant_moved = true;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, t16_last(f));
	for (i = 0; i < 4; i++)
		t16_expect_page(test, sftl, T16_NEXT_LBA + i, 'x', T16_NEXT_LBA + i);
	apple_sftl_free(sftl);
}

/* One open block holds flag-1 pages the checkpoint covers, then moves above
 * it with older user epochs. The block loads and the moves are replayed.
 */
static void sftl_test_16gb_moved_straddle(struct kunit *test)
{
	struct t16_fixture *f = t16_fixture(test);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u32 i;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->moved_pre = 2;
	f->moved_slots = 4;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, t16_last(f) + 4);
	for (i = 0; i < 4; i++) {
		t16_expect_page(test, sftl, i, 'g', i);
		t16_expect_page(test, sftl, T16_NEXT_LBA + i, 'x', T16_NEXT_LBA + i);
	}
	apple_sftl_free(sftl);
}

static void sftl_test_16gb_moved_after_checkpoint(struct kunit *test)
{
	struct t16_fixture *f = t16_fixture(test);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u32 i;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->moved_slots = 8;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_TRUE(test, info.read_only);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, t16_last(f) + 8);
	/* The newer move wins over the summary even with an older user epoch. */
	for (i = 0; i < 8; i++)
		t16_expect_page(test, sftl, i, 'g', i);
	for (i = 0; i < 4; i++)
		t16_expect_page(test, sftl, T16_NEXT_LBA + i, 'x', T16_NEXT_LBA + i);
	apple_sftl_free(sftl);

	/* Valid moved records still cannot bridge missing sequences. */
	f->new_block = false;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	f->new_block = true;

	/* Future epochs and old-epoch keys outside the disk are not moves. */
	f->moved_future = true;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	f->moved_future = false;
	f->moved_key = T16_DISK;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);

	/* A single bad page at the end is still torn; its data is not mapped. */
	f->moved_key = 0;
	f->moved_future = true;
	f->moved_slots = 4;
	f->moved_last = true;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	t16_expect_page(test, sftl, 0, 'o', 0);
	t16_expect_page(test, sftl, T16_NEW_LBA, 'n', T16_NEW_LBA);
	apple_sftl_free(sftl);
}

/* iOS 9 writes a TRIM as type 2, flag 1, and keeps writing after it in the
 * same open block. Seen on a 16 GB P105: such a record 79 or 95 sequences
 * below the checkpoint, then ordinary records above it. It is not a torn page.
 */
static void sftl_test_16gb_trim_flag1(struct kunit *test)
{
	struct t16_fixture *f = t16_fixture(test);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u64 base;
	u32 i;

	KUNIT_ASSERT_NOT_NULL(test, f);
	base = T16_CONTEXT_BASE + t16_records(f) + t16_new_slots();

	/* Covered TRIM page, then ordinary records: loads, nothing is unmapped. */
	f->trim_pre = 4;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, base + 4 - 1);
	t16_expect_page(test, sftl, 0, 'o', 0);
	for (i = 0; i < 4; i++)
		t16_expect_page(test, sftl, T16_NEXT_LBA + i, 'x', T16_NEXT_LBA + i);
	apple_sftl_free(sftl);

	/* Above the checkpoint the sequence is consumed, preserving both LBAs. */
	f->trim_pre = 0;
	f->trim_slots = 4;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, base + 8 - 1);
	t16_expect_page(test, sftl, 0, 'o', 0);
	t16_expect_page(test, sftl, 1, 'o' + 1, 1);
	t16_expect_page(test, sftl, 2, 'o' + 2, 2);
	for (i = 0; i < 4; i++)
		t16_expect_page(test, sftl, T16_NEXT_LBA + i, 'x', T16_NEXT_LBA + i);
	apple_sftl_free(sftl);

	/* Another tag with a hidden key, or a TRIM with a bad epoch, is a torn
	 * page; valid pages after it make the medium inconsistent.
	 */
	f->trim_slots = 0;
	f->trim_pre = 4;
	f->trim_epoch_skew = 1;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	f->trim_epoch_skew = -1;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	f->trim_epoch_skew = 0;
	f->trim_key = 0xffff0002;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	f->trim_key = 0xffff0000;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	f->trim_key = 0;
	f->trim_flag = 2;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	f->trim_flag = 0;

	/* The same page as the last one of the block is a torn tail. */
	f->trim_last = true;
	f->trim_key = 0xffff0002;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	t16_expect_page(test, sftl, 0, 'o', 0);
	apple_sftl_free(sftl);
	f->trim_key = 0;
	f->trim_epoch_skew = 1;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_free(sftl);

	/* The payload is ignored, even if it cannot be a flag-0 payload. */
	f->trim_epoch_skew = 0;
	f->trim_last = false;
	f->trim_pre = 0;
	f->trim_slots = 4;
	f->trim_bad_count = true;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	t16_expect_page(test, sftl, 0, 'o', 0);
	apple_sftl_free(sftl);
}

static void sftl_test_16gb_closed_trim_flag1(struct kunit *test)
{
	struct t16_fixture *f = t16_fixture(test);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->closed_trim = true;
	f->next_block = true;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, t16_last(f));
	t16_expect_page(test, sftl, 0, 'o', 0);
	t16_expect_page(test, sftl, 1, 'o' + 1, 1);
	t16_expect_page(test, sftl, T16_NEXT_LBA, 'x', T16_NEXT_LBA);
	apple_sftl_free(sftl);

	f->trim_flag = 2;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	f->trim_flag = 0;
	f->trim_epoch_skew = 1;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
}

/* iOS 9 writes the hidden tail, past the exported disk, as type 2 with
 * flag 1. Several such pages before data in an open block are not torn
 * pages: the hidden pages are mapped and the exported disk is unaffected.
 * The same shape with a key inside the disk is still refused.
 */
static void sftl_test_16gb_hidden_tail(struct kunit *test)
{
	struct t16_fixture *f = t16_fixture(test);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u8 *data = kunit_kmalloc(test, 4096, GFP_KERNEL);
	u32 i;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	f->hidden_key = T16_LPAGES - 8;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.disk_pages, T16_DISK);
	KUNIT_EXPECT_EQ(test, info.logical_pages, T16_LPAGES);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, T16_CONTEXT_BASE + t16_records(f) +
			t16_new_slots() + 12 - 1);
	for (i = 0; i < 8; i++) {
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, T16_LPAGES - 8 + i, data), 0);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(data), T16_LPAGES - 8 + i);
		KUNIT_EXPECT_EQ(test, data[4], 'h');
	}
	for (i = 0; i < 4; i++)
		t16_expect_page(test, sftl, T16_NEXT_LBA + i, 'x', T16_NEXT_LBA + i);
	t16_expect_page(test, sftl, 0, 'o', 0);
	t16_expect_page(test, sftl, T16_NEW_LBA + 3, 'n', T16_NEW_LBA + 3);
	KUNIT_EXPECT_EQ(test, apple_sftl_read(sftl, T16_LPAGES, data), -EINVAL);
	apple_sftl_free(sftl);

	/* A key inside the disk is a torn page, and data follows it. */
	f->hidden_key = T16_DISK - 4;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	KUNIT_EXPECT_PTR_EQ(test, sftl, NULL);
	/* So is a key just past the hidden tail: only the last record is. */
	f->hidden_key = T16_LPAGES - 7;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	/* So is a hidden key whose user epoch is not valid yet. */
	f->hidden_key = T16_LPAGES - 8;
	f->hidden_epoch_skew = 1;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	f->hidden_epoch_skew = 0;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_free(sftl);

	/* A key at the end of the hidden tail, in the last programmed page of
	 * the open block, is a torn page that the load survives. Were it taken
	 * for a hidden record, replay would refuse the key.
	 */
	f->hidden_last = true;
	f->hidden_key = T16_LPAGES;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	t16_expect_page(test, sftl, T16_NEW_LBA + 3, 'n', T16_NEW_LBA + 3);
	apple_sftl_free(sftl);
	/* The last hidden key is accepted, and then reads back. */
	f->hidden_key = T16_LPAGES - 1;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, T16_LPAGES - 1, data), 0);
	KUNIT_EXPECT_EQ(test, data[4], 'h');
	apple_sftl_free(sftl);
}

/* When bank 1063 is erased, the member list comes from bank 1062. */
static void sftl_test_16gb_second_bootstrap(struct kunit *test)
{
	struct t16_fixture *f = t16_fixture(test);
	struct apple_sftl *sftl = NULL;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->vfl_block = 1062;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	t16_expect_page(test, sftl, T16_NEW_LBA, 'n', T16_NEW_LBA);
	apple_sftl_free(sftl);
	f->vfl_block = 0;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	KUNIT_EXPECT_PTR_EQ(test, sftl, NULL);
}

/* Native range records come in multiples of 16; a 12H321 summary span that
 * counts its own chunks is accounted only when exactly those chunks are
 * missing.
 */
static void sftl_test_16gb_context_rules(struct kunit *test)
{
	struct t16_fixture *f = t16_fixture(test);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->range_records = 48;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_free(sftl);
	/* A context cut inside its range records leaves no generation. */
	f->range_records = 40;
	KUNIT_EXPECT_LT(test, apple_sftl_load(&f->provider, &sftl), 0);
	f->range_records = 32;
	/* Without the summary's own span the sequence ends at the last pad. */
	f->legacy = true;
	f->summary_own_span = false;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.journal_sequence,
			t16_last(f) - T16_SUMMARY);
	apple_sftl_free(sftl);
}

/* ---- Synthetic 64 GB PPN 1.3 (8 KiB, lpp=2, 2057 subblocks) tests ---- */

#define S8K_PAGE_SIZE		8192U
#define S8K_OOB_SIZE		32U
#define S8K_LPP			2U
#define S8K_STRIDE		(16U * 256U * S8K_LPP)
#define S8K_SUBBLOCKS		2057U
#define S8K_VFL_BLOCK		2061U
#define S8K_CTX_BLOCK		802U
#define S8K_CTX_SPARE		830U
#define S8K_CAND_A		10U
#define S8K_CAND_B		11U
#define S8K_CTX_RECORDS		56U	/* 24 opaque + 32 map_min */
#define S8K_CTX_FIRST_SEQ	1000ULL
#define S8K_CTX_LAST_SEQ	(S8K_CTX_FIRST_SEQ + S8K_CTX_RECORDS - 1)

struct s8k_page {
	u8 data[S8K_PAGE_SIZE];
	u8 oob[S8K_OOB_SIZE];
};

struct s8k_fixture {
	struct kunit *test;
	struct apple_ppn provider;
	struct apple_ppn_ops ops;
	struct apple_sftl_context_record ctx[S8K_CTX_RECORDS];
	struct s8k_page *written[2][256];
	unsigned int programs;
	unsigned int fail_program, fail_from, tear_program, corrupt_program_readback;
	bool uncertain_program;
	unsigned int erases;
	unsigned int last_erased_block;
};

static int s8k_vfl_read(unsigned int lane, unsigned int page,
			u8 *data, u8 *oob, u8 *status)
{
	unsigned int i, group = lane / 4;
	u32 origin = group ? 0xffffff00U : 0xfffffe00U;

	if (lane >= 8)
		return 0;
	if (!page || page == 17) {
		memset(data, 0, S8K_PAGE_SIZE);
		put_unaligned_le16(16, data + 10);
		put_unaligned_le16(S8K_SUBBLOCKS, data + 12);
		put_unaligned_le16(S8K_SUBBLOCKS, data + 14);
		for (i = 0; i < 8; i++) {
			put_unaligned_le16(S8K_VFL_BLOCK, data + 0x100 + i * 4);
			data[0x102 + i * 4] = i;
			data[0x103 + i * 4] = 0;
		}
		for (i = 0; i < 16; i++)
			put_unaligned_le16((group << 15) | (i + 1), data + 0x200 + i * 32);
		memset(oob, 0, S8K_OOB_SIZE);
		oob[0] = 0x20;
		oob[1] = 0xff;
		oob[2] = 0xff;
		put_unaligned_le32(origin - page, oob + 4);
		*status = 0x40;
		return 0;
	}
	if (page <= 16) {
		unsigned int tbl_lane = page - 1;

		memset(data, 0xff, S8K_PAGE_SIZE);
		/* All 16 lanes active on context blocks; lane 0 only on candidate blocks 10 & 11. */
		put_unaligned_le16(0, data + S8K_CTX_BLOCK * 2);
		put_unaligned_le16(0, data + S8K_CTX_SPARE * 2);
		if (!tbl_lane) {
			put_unaligned_le16(0, data + S8K_CAND_A * 2);
			put_unaligned_le16(0, data + S8K_CAND_B * 2);
		}
		memset(oob, 0, S8K_OOB_SIZE);
		oob[0] = 0x20;
		oob[1] = tbl_lane;
		put_unaligned_le32(origin - page, oob + 4);
		*status = 0x40;
	}
	return 0;
}

static int s8k_read_page(void *priv, unsigned int bus, unsigned int cau,
			 unsigned int block, unsigned int page, bool context,
			 u8 *data, u8 *oob, u8 *status)
{
	struct s8k_fixture *f = priv;
	unsigned int lane = cau * 2 + bus;

	memset(data, 0xff, S8K_PAGE_SIZE);
	memset(oob, 0xff, S8K_OOB_SIZE);
	*status = 0x49;
	if (context) {
		if (block == S8K_VFL_BLOCK)
			return s8k_vfl_read(lane, page, data, oob, status);
		return 0;
	}
	if (block == S8K_CTX_BLOCK) {
		u32 pos = page * 16 + lane;
		u32 rec = pos * S8K_LPP;

		if (rec < S8K_CTX_RECORDS) {
			u32 c;

			for (c = 0; c < S8K_LPP; c++) {
				memcpy(data + c * 4096, f->ctx[rec + c].data, 4096);
				memcpy(oob + c * 16, f->ctx[rec + c].meta, 16);
			}
			*status = 0x40;
		}
		return 0;
	}
	if ((block == S8K_CAND_A || block == S8K_CAND_B) && !lane && page < 256) {
		struct s8k_page *p = f->written[block - S8K_CAND_A][page];

		if (p) {
			memcpy(data, p->data, S8K_PAGE_SIZE);
			memcpy(oob, p->oob, S8K_OOB_SIZE);
			if (f->corrupt_program_readback) {
				data[0] ^= 1;
				f->corrupt_program_readback--;
			}
			*status = 0x40;
		}
	}
	return 0;
}

static int s8k_program_page(void *priv, unsigned int bus, unsigned int cau,
			    unsigned int block, unsigned int page,
			    const u8 *data, const u8 *oob)
{
	struct s8k_fixture *f = priv;
	unsigned int lane = cau * 2 + bus;
	struct s8k_page *p;
	bool failure;

	if ((block != S8K_CAND_A && block != S8K_CAND_B) || lane || page >= 256)
		return -EINVAL;
	if (f->written[block - S8K_CAND_A][page])
		return -EEXIST;
	f->programs++;
	failure = f->fail_program && f->programs == f->fail_program;
	if ((failure && !f->uncertain_program) ||
	    (f->fail_from && f->programs >= f->fail_from))
		return -EIO;
	p = kunit_kmalloc(f->test, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	memcpy(p->data, data, S8K_PAGE_SIZE);
	memcpy(p->oob, oob, S8K_OOB_SIZE);
	f->written[block - S8K_CAND_A][page] = p;
	if (f->programs == f->tear_program) {
		p->oob[S8K_OOB_SIZE - 1] ^= 1;
		return -EIO;
	}
	return failure ? -EIO : 0;
}

static int s8k_erase_block(void *priv, unsigned int bus, unsigned int cau,
			   unsigned int block)
{
	struct s8k_fixture *f = priv;
	unsigned int lane = cau * 2 + bus;

	if ((block != S8K_CAND_A && block != S8K_CAND_B) || lane)
		return -EINVAL;
	memset(f->written[block - S8K_CAND_A], 0, sizeof(f->written[0]));
	f->erases++;
	f->last_erased_block = block;
	return 0;
}

static struct s8k_fixture *s8k_fixture_init(struct kunit *test)
{
	struct s8k_fixture *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);
	u32 i;

	if (!f)
		return NULL;
	f->test = test;
	apple_sftl_test_native_prefix_64gb_8k(f->ctx);
	/* Mark context blocks 802, 830 as SFTL_CONTEXT (7), candidates 10 & 11 as CLEAN_FREE (1). */
	f->ctx[4 + S8K_CTX_BLOCK / 512].data[(S8K_CTX_BLOCK % 512) * 8] = 7;
	f->ctx[4 + S8K_CTX_SPARE / 512].data[(S8K_CTX_SPARE % 512) * 8] = 7;
	f->ctx[4].data[S8K_CAND_A * 8] = 1;
	f->ctx[4].data[S8K_CAND_B * 8] = 1;
	for (i = 0; i < 24; i++) {
		u64 seq = S8K_CTX_FIRST_SEQ + i;
		u8 *m = f->ctx[i].meta;

		put_unaligned_le64(seq << 16 | (u16)m[1] << 8 | 0x1f, m);
	}
	for (i = 24; i < S8K_CTX_RECORDS; i++) {
		u64 seq = S8K_CTX_FIRST_SEQ + i;

		memset(f->ctx[i].data, 0xff, 4096);
		apple_sftl_context_meta(f->ctx[i].meta, 4, seq, 0, 0);
	}
	/* Single range covering all 15,625,016 logical pages as unmapped (0x1ffffff). */
	put_unaligned_le32(0, f->ctx[24].data);
	put_unaligned_le32(0xfffffff0U, f->ctx[24].data + 4);
	put_unaligned_le32(0x1ffffffU, f->ctx[24].data + 8);
	put_unaligned_le32(TEST_LOGICAL_PAGES, f->ctx[24].data + 12);

	f->ops.read_page = s8k_read_page;
	f->ops.program_page = s8k_program_page;
	f->provider = (struct apple_ppn) {
		.ops = &f->ops, .priv = f,
		.buses = 2, .caus = 8, .blocks = 2064, .pages = 256,
		.page_size = S8K_PAGE_SIZE, .oob_size = S8K_OOB_SIZE,
	};
	return f;
}

static void sftl_test_64gb_8k_load_and_write(struct kunit *test)
{
	struct s8k_fixture *f = s8k_fixture_init(test);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u8 *wbuf = kunit_kmalloc(test, S8K_PAGE_SIZE, GFP_KERNEL);
	u8 *rbuf = kunit_kmalloc(test, APPLE_SFTL_CHUNK, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, wbuf);
	KUNIT_ASSERT_NOT_NULL(test, rbuf);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.lpp, (u8)2);
	KUNIT_EXPECT_TRUE(test, info.fenced_write);
	KUNIT_EXPECT_EQ(test, info.disk_pages, 15625000U);
	KUNIT_EXPECT_EQ(test, info.sequence, S8K_CTX_LAST_SEQ);
	KUNIT_EXPECT_FALSE(test, info.read_only);

	memset(wbuf, 0x3c, APPLE_SFTL_CHUNK);
	memset(wbuf + APPLE_SFTL_CHUNK, 0x5a, APPLE_SFTL_CHUNK);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, 100, wbuf, 3), -EINVAL);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 100, wbuf, 1), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 101, wbuf, 2), 0);
	KUNIT_EXPECT_EQ(test, f->programs, 2U);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 100, rbuf), 0);
	KUNIT_EXPECT_MEMEQ(test, rbuf, wbuf, APPLE_SFTL_CHUNK);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 102, rbuf), 0);
	KUNIT_EXPECT_MEMEQ(test, rbuf, wbuf + APPLE_SFTL_CHUNK, APPLE_SFTL_CHUNK);
	apple_sftl_free(sftl);

	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.sequence, S8K_CTX_LAST_SEQ + 4);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 100, rbuf), 0);
	KUNIT_EXPECT_MEMEQ(test, rbuf, wbuf, APPLE_SFTL_CHUNK);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 101, rbuf), 0);
	KUNIT_EXPECT_MEMEQ(test, rbuf, wbuf, APPLE_SFTL_CHUNK);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 102, rbuf), 0);
	KUNIT_EXPECT_MEMEQ(test, rbuf, wbuf + APPLE_SFTL_CHUNK, APPLE_SFTL_CHUNK);
	apple_sftl_free(sftl);
}

static void sftl_test_64gb_8k_close_and_reload(struct kunit *test)
{
	struct s8k_fixture *f;
	struct apple_sftl *sftl = NULL;
	u8 *wbuf, *rbuf;
	u32 p;

	f = s8k_fixture_init(test);
	wbuf = kunit_kmalloc(test, S8K_PAGE_SIZE, GFP_KERNEL);
	rbuf = kunit_kmalloc(test, APPLE_SFTL_CHUNK, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, wbuf);
	KUNIT_ASSERT_NOT_NULL(test, rbuf);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);

	/* One active lane holds 240 data pages followed by 16 footer pages. */
	for (p = 0; p < 240; p++) {
		memset(wbuf, p, APPLE_SFTL_CHUNK);
		memset(wbuf + APPLE_SFTL_CHUNK, p ^ 0x55, APPLE_SFTL_CHUNK);
		KUNIT_ASSERT_EQ(test,
				apple_sftl_write(sftl, 200 + p * S8K_LPP,
						 wbuf, S8K_LPP), 0);
	}
	KUNIT_EXPECT_EQ(test, f->programs, 256U);
	KUNIT_ASSERT_NOT_NULL(test, f->written[0][255]);
	KUNIT_EXPECT_EQ(test, f->written[0][255]->oob[0], (u8)0x1c);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(f->written[0][255]->oob + 12), 32);
	apple_sftl_free(sftl);

	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	for (p = 0; p < 240; p += 37) {
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 200 + p * S8K_LPP, rbuf), 0);
		KUNIT_EXPECT_EQ(test, rbuf[0], (u8)p);
		KUNIT_ASSERT_EQ(test,
				apple_sftl_read(sftl, 200 + p * S8K_LPP + 1,
						rbuf), 0);
		KUNIT_EXPECT_EQ(test, rbuf[0], (u8)(p ^ 0x55));
	}
	apple_sftl_free(sftl);
}

static void sftl_test_64gb_8k_seal_partial_block(struct kunit *test)
{
	struct s8k_fixture *f = s8k_fixture_init(test);
	struct apple_sftl_checkpoint *checkpoint = NULL;
	struct apple_sftl_snapshot *snapshot = NULL;
	struct apple_sftl_info info;
	struct apple_sftl *sftl = NULL;
	u8 *wbuf = kunit_kmalloc(test, S8K_PAGE_SIZE, GFP_KERNEL);
	u8 *rbuf = kunit_kmalloc(test, APPLE_SFTL_CHUNK, GFP_KERNEL);
	u32 block = S8K_CTX_SPARE;
	unsigned int chunk, programs;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, wbuf);
	KUNIT_ASSERT_NOT_NULL(test, rbuf);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_seal(sftl), 0);
	KUNIT_EXPECT_EQ(test, f->programs, 0U);
	memset(wbuf, 0x3c, APPLE_SFTL_CHUNK);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 100, wbuf, 1), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_flush(sftl), 0);
	KUNIT_EXPECT_EQ(test, f->programs, 1U);
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	KUNIT_EXPECT_EQ(test, f->programs, 256U);
	programs = f->programs;
	KUNIT_EXPECT_EQ(test, apple_sftl_seal(sftl), 0);
	KUNIT_EXPECT_EQ(test, f->programs, programs);
	KUNIT_ASSERT_NOT_NULL(test, f->written[0][1]);
	KUNIT_EXPECT_PTR_EQ(test,
			    memchr_inv(f->written[0][1]->data, 0xff, S8K_PAGE_SIZE), NULL);
	for (chunk = 0; chunk < S8K_LPP; chunk++) {
		const u8 *meta = f->written[0][1]->oob + chunk * 16;

		KUNIT_EXPECT_EQ(test, meta[0], (u8)1);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(meta + 8), TEST_PAD);
		KUNIT_EXPECT_EQ(test, get_unaligned_le64(meta) >> 16,
				S8K_CTX_LAST_SEQ + 3 + chunk);
	}
	KUNIT_ASSERT_NOT_NULL(test, f->written[0][240]);
	KUNIT_EXPECT_EQ(test, f->written[0][240]->oob[0], (u8)0x1c);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(f->written[0][240]->oob + 8), 480U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(f->written[0][240]->oob + 12), (u16)32);

	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.sequence, S8K_CTX_LAST_SEQ + 480);
	KUNIT_ASSERT_EQ(test, apple_sftl_snapshot(sftl, 8U * 1024 * 1024, &snapshot), 0);
	KUNIT_ASSERT_EQ(test,
			apple_sftl_checkpoint_build(snapshot, &block, 1, S8K_STRIDE,
						    &checkpoint), 0);
	KUNIT_EXPECT_EQ(test, checkpoint->first_sequence, info.sequence + 1);
	KUNIT_EXPECT_GT(test, checkpoint->sequence, checkpoint->first_sequence);
	apple_sftl_checkpoint_free(checkpoint);
	apple_sftl_snapshot_free(snapshot);
	apple_sftl_free(sftl);

	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.sequence, S8K_CTX_LAST_SEQ + 480);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 100, rbuf), 0);
	KUNIT_EXPECT_MEMEQ(test, rbuf, wbuf, APPLE_SFTL_CHUNK);
	apple_sftl_free(sftl);
}

static void sftl_test_64gb_8k_trim_replay(struct kunit *test)
{
	struct s8k_fixture *f = s8k_fixture_init(test);
	struct apple_sftl_info info;
	struct apple_sftl *sftl = NULL;
	u8 *data = kunit_kmalloc(test, S8K_PAGE_SIZE, GFP_KERNEL);
	u8 *readback = kunit_kmalloc(test, APPLE_SFTL_CHUNK, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_NOT_NULL(test, readback);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_trim(sftl, 100, 1), 0);
	KUNIT_EXPECT_EQ(test, f->programs, 0U);
	memset(data, 0x61, APPLE_SFTL_CHUNK);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 100, data, 1), 0);
	KUNIT_EXPECT_TRUE(test, apple_sftl_block_has_live_mapping(sftl, S8K_CAND_A));
	KUNIT_ASSERT_EQ(test, apple_sftl_trim(sftl, 100, 1), 0);
	KUNIT_EXPECT_FALSE(test, apple_sftl_block_has_live_mapping(sftl, S8K_CAND_A));
	KUNIT_ASSERT_NOT_NULL(test, f->written[0][1]);
	KUNIT_EXPECT_EQ(test, f->written[0][1]->oob[0], (u8)2);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(f->written[0][1]->oob + 8), TEST_TRIM);
	KUNIT_EXPECT_EQ(test, f->written[0][1]->oob[APPLE_SFTL_META], (u8)1);
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le32(f->written[0][1]->oob + APPLE_SFTL_META + 8),
			TEST_PAD);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 100, readback), 0);
	sftl_test_expect_fill(test, readback, 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.trim_pinned, 1U);
	/* Close the lpp=2 trim block and recover its record through the BTOC. */
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	apple_sftl_free(sftl);

	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.trim_pinned, 1U);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 100, readback), 0);
	sftl_test_expect_fill(test, readback, 0);
	memset(data, 0x72, APPLE_SFTL_CHUNK);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 100, data, 1), 0);
	apple_sftl_free(sftl);

	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 100, readback), 0);
	KUNIT_EXPECT_MEMEQ(test, readback, data, APPLE_SFTL_CHUNK);
	apple_sftl_free(sftl);
}

static void sftl_test_64gb_8k_trim_program_outcomes(struct kunit *test)
{
	static const struct {
		bool landed, torn, corrupt_readback;
		u32 programs;
	} cases[] = {
		{ false, false, false, 4 },
		{ true, false, false, 2 },
		{ false, true, false, 4 },
		{ false, false, true, 2 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		struct s8k_fixture *f = s8k_fixture_init(test);
		struct apple_sftl_info info;
		struct apple_sftl *sftl = NULL;
		u8 *data = kunit_kmalloc(test, APPLE_SFTL_CHUNK, GFP_KERNEL);

		KUNIT_ASSERT_NOT_NULL(test, f);
		KUNIT_ASSERT_NOT_NULL(test, data);
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		memset(data, 0x30 + i, APPLE_SFTL_CHUNK);
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 100, data, 1), 0);
		if (cases[i].torn)
			f->tear_program = 2;
		else if (!cases[i].corrupt_readback)
			f->fail_program = 2;
		f->uncertain_program = cases[i].landed;
		if (cases[i].landed)
			f->fail_from = 3;
		f->corrupt_program_readback = cases[i].corrupt_readback;
		KUNIT_ASSERT_EQ(test, apple_sftl_trim(sftl, 100, 1), 0);
		KUNIT_EXPECT_EQ(test, f->programs, cases[i].programs);
		apple_sftl_get_info(sftl, &info);
		KUNIT_EXPECT_EQ(test, info.trim_pinned, 1U);
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 100, data), 0);
		sftl_test_expect_fill(test, data, 0);
		apple_sftl_free(sftl);

		sftl = NULL;
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		apple_sftl_get_info(sftl, &info);
		KUNIT_EXPECT_EQ(test, info.trim_pinned, 1U);
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 100, data), 0);
		sftl_test_expect_fill(test, data, 0);
		apple_sftl_free(sftl);
	}
}

static void sftl_test_64gb_8k_program_failure_evacuate(struct kunit *test)
{
	struct s8k_fixture *f;
	struct apple_sftl *sftl = NULL;
	u8 *wbuf, *rbuf;

	f = s8k_fixture_init(test);
	wbuf = kunit_kmalloc(test, S8K_PAGE_SIZE, GFP_KERNEL);
	rbuf = kunit_kmalloc(test, APPLE_SFTL_CHUNK, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, wbuf);
	KUNIT_ASSERT_NOT_NULL(test, rbuf);
	f->fail_program = 2;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);

	memset(wbuf, 0x11, APPLE_SFTL_CHUNK);
	memset(wbuf + APPLE_SFTL_CHUNK, 0x22, APPLE_SFTL_CHUNK);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 500, wbuf, S8K_LPP), 0);
	memset(wbuf, 0x33, APPLE_SFTL_CHUNK);
	memset(wbuf + APPLE_SFTL_CHUNK, 0x44, APPLE_SFTL_CHUNK);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 502, wbuf, S8K_LPP), 0);
	KUNIT_ASSERT_NOT_NULL(test, f->written[1][0]);
	KUNIT_ASSERT_NOT_NULL(test, f->written[1][1]);
	apple_sftl_free(sftl);

	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 500, rbuf), 0);
	KUNIT_EXPECT_EQ(test, rbuf[0], (u8)0x11);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 501, rbuf), 0);
	KUNIT_EXPECT_EQ(test, rbuf[0], (u8)0x22);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 502, rbuf), 0);
	KUNIT_EXPECT_EQ(test, rbuf[0], (u8)0x33);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 503, rbuf), 0);
	KUNIT_EXPECT_EQ(test, rbuf[0], (u8)0x44);
	apple_sftl_free(sftl);
}

static void sftl_test_live_refs_8k_map(struct kunit *test)
{
	struct s8k_fixture *f = s8k_fixture_init(test);
	struct apple_sftl *sftl = NULL;
	u8 *ranges;

	KUNIT_ASSERT_NOT_NULL(test, f);
	ranges = f->ctx[24].data;
	put_unaligned_le32(S8K_CAND_A * S8K_STRIDE, ranges + 8);
	put_unaligned_le32(2, ranges + 12);
	put_unaligned_le32(0x1ffffffU, ranges + 16);
	put_unaligned_le32(TEST_LOGICAL_PAGES - 2, ranges + 20);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_EXPECT_TRUE(test, apple_sftl_block_has_live_mapping(sftl, S8K_CAND_A));
	KUNIT_EXPECT_FALSE(test, apple_sftl_block_has_live_mapping(sftl, S8K_CAND_B));
	apple_sftl_free(sftl);
}

static int t16_no_program(void *priv, unsigned int bus, unsigned int cau,
			  unsigned int block, unsigned int page,
			  const u8 *data, const u8 *oob)
{
	return -EROFS;
}

/*
 * The 1056-block SanDisk package on the iPad mini 1: units carry 1046 or
 * 1047 superblocks in their VFL header (Project Cascadia's reader takes the
 * header's), and its pages may ask to be refreshed or be retired. A disk
 * loads with the header's count, reads such pages and passes over a block
 * whose first page is retired, with a writer as without one (linux#333);
 * a header far from the profile is still refused.
 */
static void sftl_test_n42_sandisk_read_only(struct kunit *test)
{
	struct t16_fixture *f = t16_fixture(test);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	unsigned int writer;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->legacy = true;
	f->provider.blocks = N42_BLOCKS;
	f->blocks = N42_BLOCKS;
	f->vfl_block = N42_BLOCKS - 1;
	for (writer = 0; writer < 2; writer++) {
		f->ops.program_page = writer ? t16_no_program : NULL;
		f->subblocks = N42_SUBBLOCKS + 1;
		f->refresh = false;
		f->retired_block = 0;
		sftl = NULL;
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		t16_expect_page(test, sftl, 0, 'o', 0);
		t16_expect_page(test, sftl, T16_NEW_LBA + 3, 'n', T16_NEW_LBA + 3);
		apple_sftl_get_info(sftl, &info);
		KUNIT_EXPECT_EQ(test, info.refresh_due, 0U);
		apple_sftl_free(sftl);

		/* Refresh pages read; a writer notes their blocks. */
		f->refresh = true;
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		t16_expect_page(test, sftl, T16_NEW_LBA + 3, 'n', T16_NEW_LBA + 3);
		apple_sftl_get_info(sftl, &info);
		if (writer)
			KUNIT_EXPECT_GT(test, info.refresh_due, 0U);
		else
			KUNIT_EXPECT_EQ(test, info.refresh_due, 0U);
		apple_sftl_free(sftl);
		f->refresh = false;

		/* A block the package retired, which the VFL still lists. */
		f->subblocks = N42_SUBBLOCKS;
		f->retired_block = 300;
		KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
		t16_expect_page(test, sftl, 0, 'o', 0);
		t16_expect_page(test, sftl, T16_NEW_LBA + 3, 'n', T16_NEW_LBA + 3);
		apple_sftl_get_info(sftl, &info);
		KUNIT_EXPECT_EQ(test, info.package_retired, 1U);
		apple_sftl_free(sftl);
		f->retired_block = 0;

		sftl = NULL;
		f->subblocks = N42_SUBBLOCKS - 17;
		KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EOPNOTSUPP);
		KUNIT_EXPECT_PTR_EQ(test, sftl, NULL);
	}
}

/*
 * On the iPhone 5 profile a record that repeats the previous sequence is
 * replayed in block order and the journal goes on; the P105 16 GB profile
 * still refuses the same medium.
 */
static void sftl_test_n42_repeated_sequence(struct kunit *test)
{
	struct t16_fixture *f = t16_fixture(test);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u64 last;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->legacy = true;
	last = t16_last(f);
	f->open_repeat = true;
	KUNIT_EXPECT_EQ(test, apple_sftl_load(&f->provider, &sftl), -EBADMSG);
	KUNIT_EXPECT_PTR_EQ(test, sftl, NULL);

	f->provider.blocks = N42_BLOCKS;
	f->blocks = N42_BLOCKS;
	f->subblocks = N42_SUBBLOCKS;
	f->vfl_block = N42_BLOCKS - 1;
	f->open_repeat = false;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, last);
	apple_sftl_free(sftl);

	f->open_repeat = true;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	/* The repeated records are 12H321's own; the blank bank is too. */
	KUNIT_EXPECT_FALSE(test, info.read_only);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, last + 3);
	t16_expect_page(test, sftl, T16_OPEN_LBA, 'r', T16_OPEN_LBA);
	t16_expect_page(test, sftl, T16_OPEN_LBA + 3, 'r', T16_OPEN_LBA + 3);
	t16_expect_page(test, sftl, T16_NEW_LBA + 3, 'n', T16_NEW_LBA + 3);
	t16_expect_page(test, sftl, 0, 'o', 0);
	apple_sftl_free(sftl);
}

/*
 * The iPhone 5 layout is written: a page goes to a blank block, the session
 * closes the block with padding and a 16-chunk summary, the summary's last
 * page carries the 12H321 trailer, and a fresh load finds the page again.
 */
static void sftl_test_n42_write_close_reload(struct kunit *test)
{
	struct t16_fixture *f = t16_fixture(test);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u8 *data, *raw;
	unsigned int i, found = 0;
	u64 last;

	KUNIT_ASSERT_NOT_NULL(test, f);
	data = kunit_kmalloc(test, 4096, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	f->legacy = true;
	f->provider.blocks = N42_BLOCKS;
	f->blocks = N42_BLOCKS;
	f->subblocks = N42_SUBBLOCKS;
	f->vfl_block = N42_BLOCKS - 1;
	f->ops.program_page = t16_program_page;
	last = t16_last(f);

	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	KUNIT_EXPECT_TRUE(test, info.fenced_write);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, last);

	memset(data, 'w', 4096);
	put_unaligned_le32(T16_NEXT_LBA + 500, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, T16_NEXT_LBA + 500, data, 1), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	apple_sftl_free(sftl);
	sftl = NULL;
	for (i = 0; i < ARRAY_SIZE(f->store); i++)
		if (f->store[i])
			KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, t16_vfree, f->store[i]), 0);
	KUNIT_EXPECT_GT(test, f->programs, 4U);

	/* The block's last page, lane 3 page 255, is the summary's trailer. */
	for (i = 0; i < ARRAY_SIZE(f->store); i++) {
		if (!f->store[i] || !test_bit(3 * T16_PAGES + T16_PAGES - 1, t16_stored_bits(f, i)))
			continue;
		raw = f->store[i] + (3 * T16_PAGES + T16_PAGES - 1) * T16_RAW + APPLE_PPN_PAGE_SIZE;
		KUNIT_EXPECT_EQ(test, raw[0], 0x1c);
		KUNIT_EXPECT_EQ(test, raw[1], 16 * 2);
		KUNIT_EXPECT_EQ(test, get_unaligned_le16(raw + 12), 16U);
		KUNIT_EXPECT_EQ(test, get_unaligned_le16(raw + 14), 0xffffU);
		found++;
	}
	KUNIT_EXPECT_EQ(test, found, 1U);

	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	KUNIT_EXPECT_GT(test, info.journal_sequence, last);
	t16_expect_page(test, sftl, T16_NEXT_LBA + 500, 'w', T16_NEXT_LBA + 500);
	t16_expect_page(test, sftl, T16_NEW_LBA + 3, 'n', T16_NEW_LBA + 3);
	apple_sftl_free(sftl);
}

/*
 * 12H321 formats one VFL bank and leaves the other blank until its first
 * wrap. On the iPhone 5 a blank bank is whole; a bank written on some
 * copies only, or a blank bank on another layout, still degrades the VFL.
 */
static void sftl_test_n42_blank_vfl_bank(struct kunit *test)
{
	struct t16_fixture *f = t16_fixture(test);
	struct apple_sftl_vfl_source source;
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_vfl_source(sftl, &source), -EROFS);
	apple_sftl_free(sftl);
	sftl = NULL;

	f->legacy = true;
	f->provider.blocks = N42_BLOCKS;
	f->blocks = N42_BLOCKS;
	f->subblocks = N42_SUBBLOCKS;
	f->vfl_block = N42_BLOCKS - 1;
	f->ops.program_page = t16_program_page;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_vfl_source(sftl, &source), 0);
	KUNIT_EXPECT_EQ(test, source.group, 0);
	KUNIT_EXPECT_EQ(test, source.page, T16_LANES + 1);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	apple_sftl_free(sftl);
	sftl = NULL;

	f->vfl_partial = true;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_vfl_source(sftl, &source), -EROFS);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_TRUE(test, info.read_only);
	apple_sftl_free(sftl);
}

/*
 * 12H321 leaves the iPhone 5 with few or no clean-free blocks. A write
 * there erases a blank dirty-free block and reloads; with only dirty-free
 * blocks whose first page is programmed on one lane, nothing is erased and
 * the write gets -ENOSPC.
 */
static void sftl_test_n42_reuse_blank_dirty(struct kunit *test)
{
	struct t16_fixture *f = t16_fixture(test);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u8 *data;
	unsigned int i;
	u32 block;
	u64 last;

	KUNIT_ASSERT_NOT_NULL(test, f);
	data = kunit_kmalloc(test, 4096, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	/* A context with role records: every free block is dirty-free (9).
	 * The next block's first page carries the summary's sequences.
	 */
	f->next_block = true;
	f->provider.blocks = N42_BLOCKS;
	f->blocks = N42_BLOCKS;
	f->subblocks = N42_SUBBLOCKS;
	f->vfl_block = N42_BLOCKS - 1;
	f->ops.program_page = t16_program_page;
	f->ops.erase_block = t16_erase_block;
	last = t16_last(f);

	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	KUNIT_EXPECT_TRUE(test, info.blank_reuse);
	KUNIT_EXPECT_EQ(test, info.free_clean, 0U);
	KUNIT_EXPECT_GT(test, info.free_dirty, 1000U);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, last);

	memset(data, 'd', 4096);
	put_unaligned_le32(T16_NEXT_LBA + 700, data);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, T16_NEXT_LBA + 700, data, 1), 0);
	KUNIT_EXPECT_EQ(test, f->erases, T16_LANES);
	block = f->last_erased;
	KUNIT_EXPECT_NE(test, block, 0U);
	KUNIT_EXPECT_NE(test, block, T16_CONTEXT);
	KUNIT_EXPECT_NE(test, block, T16_OLD);
	KUNIT_EXPECT_NE(test, block, T16_NEW);
	KUNIT_EXPECT_NE(test, block, T16_NEXT);
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	apple_sftl_free(sftl);
	sftl = NULL;
	for (i = 0; i < ARRAY_SIZE(f->store); i++)
		if (f->store[i])
			KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, t16_vfree, f->store[i]), 0);
	KUNIT_EXPECT_TRUE(test, (f->store[0] && f->store_block[0] == block) ||
				(f->store[1] && f->store_block[1] == block));

	/* The saved role still says 9; the block's own pages carry the data. */
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	KUNIT_EXPECT_GT(test, info.journal_sequence, last);
	t16_expect_page(test, sftl, T16_NEXT_LBA + 700, 'd', T16_NEXT_LBA + 700);
	t16_expect_page(test, sftl, T16_NEW_LBA + 3, 'n', T16_NEW_LBA + 3);
	t16_expect_page(test, sftl, 0, 'o', 0);
	apple_sftl_free(sftl);
}

static void sftl_test_n42_reuse_dirty_not_blank(struct kunit *test)
{
	struct t16_fixture *f = t16_fixture(test);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u8 *data;

	KUNIT_ASSERT_NOT_NULL(test, f);
	data = kunit_kmalloc(test, 4096, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	f->provider.blocks = N42_BLOCKS;
	f->blocks = N42_BLOCKS;
	f->subblocks = N42_SUBBLOCKS;
	f->vfl_block = N42_BLOCKS - 1;
	f->ops.program_page = t16_program_page;
	f->ops.erase_block = t16_erase_block;
	f->next_block = true;
	f->dirty_ring = true;

	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	KUNIT_EXPECT_EQ(test, info.free_clean, 0U);
	/* The load reads lane 0 of each head; the claim reads the whole ring. */
	KUNIT_EXPECT_GT(test, info.free_dirty, 1000U);
	memset(data, 'x', 4096);
	put_unaligned_le32(T16_NEXT_LBA + 700, data);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, T16_NEXT_LBA + 700, data, 1), -ENOSPC);
	KUNIT_EXPECT_EQ(test, f->erases, 0U);
	KUNIT_EXPECT_EQ(test, f->programs, 0U);
	apple_sftl_free(sftl);
}

/*
 * One-site saves on the iPhone 5 (12H321). The writer uses the layout's
 * own checkpoint policy, as apple-sftl-block installs it.
 */
#define N42_FILL_FIRST		100U
#define N42_FILL_BLOCKS		6U	/* one lane each: 1008 data slots */
#define N42_FILL_LBA		100000U
#define N42_FILL_SET		600U	/* LBAs every round rewrites */
#define N42_SITE_RECORDS	56U	/* 24 tables and 32 range records */

static void t16_sparse_free(void *data)
{
	struct t16_fixture *f = data;
	u32 i, n = f->blocks * T16_LANES * T16_PAGES;

	for (i = 0; i < n; i++)
		kfree(f->sparse[i]);
	kvfree(f->sparse);
}

static struct t16_fixture *t16_n42_writer(struct kunit *test, u16 fill_first, u16 fill_count)
{
	struct t16_fixture *f = t16_fixture(test);

	if (!f)
		return NULL;
	f->next_block = true;
	f->stats = true;
	f->provider.blocks = N42_BLOCKS;
	f->blocks = N42_BLOCKS;
	f->subblocks = N42_SUBBLOCKS;
	f->vfl_block = N42_BLOCKS - 1;
	f->ops.program_page = t16_program_page;
	f->ops.erase_block = t16_erase_block;
	f->fill_first = fill_first;
	f->fill_count = fill_count;
	f->sparse = kvcalloc(f->blocks * T16_LANES * T16_PAGES, sizeof(*f->sparse), GFP_KERNEL);
	if (!f->sparse || kunit_add_action_or_reset(test, t16_sparse_free, f))
		return NULL;
	return f;
}

static int t16_load_saving(struct t16_fixture *f, struct apple_sftl **out)
{
	int ret = apple_sftl_load(&f->provider, out);

	if (!ret)
		apple_sftl_set_checkpoint_ops(*out, apple_sftl_layout_checkpoint_ops(*out), NULL);
	return ret;
}

static void t16_round_page(u8 *data, u32 lba, u32 round)
{
	memset(data, 'a' + round % 26, 4096);
	put_unaligned_le32(lba, data);
	put_unaligned_le32(round, data + 8);
}

static int t16_write_round(struct apple_sftl *sftl, u8 *data, u32 round)
{
	u32 lba, i;
	int ret;

	for (lba = 0; lba < N42_FILL_SET; lba += 4) {
		for (i = 0; i < 4; i++)
			t16_round_page(data + i * 4096, N42_FILL_LBA + lba + i, round);
		ret = apple_sftl_write(sftl, N42_FILL_LBA + lba, data, 4);
		if (ret)
			return ret;
	}
	return 0;
}

/* Every page of the set holds the given round; iOS's own data is intact. */
static void t16_expect_round(struct kunit *test, struct apple_sftl *sftl, u8 *data, u32 round,
			     bool new_moved)
{
	u32 lba, bad = 0;

	for (lba = 0; lba < N42_FILL_SET; lba++) {
		if (apple_sftl_read(sftl, N42_FILL_LBA + lba, data) ||
		    get_unaligned_le32(data) != N42_FILL_LBA + lba ||
		    get_unaligned_le32(data + 8) != round || data[4095] != 'a' + round % 26)
			bad++;
	}
	KUNIT_EXPECT_EQ(test, bad, 0U);
	t16_expect_page(test, sftl, 0, 'o', 0);
	t16_expect_page(test, sftl, 1023, 'o' + 1023 % 7, 1023);
	t16_expect_page(test, sftl, T16_NEW_LBA + 3, new_moved ? 'N' : 'n', T16_NEW_LBA + 3);
	t16_expect_page(test, sftl, T16_NEXT_LBA + 2, 'x', T16_NEXT_LBA + 2);
}

static bool t16_page_blank(struct t16_fixture *f, u32 block, unsigned int lane,
			   unsigned int page, u8 *raw)
{
	u8 status;

	f->ops.read_page(f, lane & 1, lane >> 1, block, page, false, raw,
			 raw + APPLE_PPN_PAGE_SIZE, &status);
	return !memchr_inv(raw, 0xff, T16_RAW);
}

/* Blocks whose first page starts a context generation. */
static u32 t16_context_heads(struct t16_fixture *f, u8 *raw, u32 *last)
{
	u32 block, heads = 0;
	u8 status;

	for (block = 1; block < f->subblocks; block++) {
		f->ops.read_page(f, 0, 0, block, 0, false, raw, raw + APPLE_PPN_PAGE_SIZE, &status);
		if (raw[APPLE_PPN_PAGE_SIZE] == 0x1f && raw[APPLE_PPN_PAGE_SIZE + 1] == 1) {
			heads++;
			*last = block;
		}
	}
	return heads;
}

/*
 * What 12H321's boot (s_cxt_boot 0x80dd1dd8, s_cxt_load 0x80dd0814) checks
 * in the selected save: one name, the site itself, the superblock count as
 * the base page's last word, no programmed block saved clean, and one
 * context generation on the media.
 */
static void t16_expect_save(struct kunit *test, struct t16_fixture *f, struct apple_sftl *sftl,
			    u32 *site_out)
{
	struct apple_sftl_snapshot *snap = NULL;
	u8 *raw = kunit_kmalloc(test, T16_RAW, GFP_KERNEL);
	u32 site, block, lane, last = 0, clean_programmed = 0;

	KUNIT_ASSERT_NOT_NULL(test, raw);
	KUNIT_ASSERT_EQ(test, apple_sftl_snapshot(sftl, SZ_16M, &snap), 0);
	KUNIT_ASSERT_GE(test, snap->nr_opaque, 24U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(snap->opaque[0].data), 1U);
	site = get_unaligned_le32(snap->opaque[0].data + 4);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(snap->opaque[3].data + 4096 - 4), N42_SUBBLOCKS);
	for (block = 1; block < N42_SUBBLOCKS; block++) {
		const u8 *entry = snap->opaque[8 + block / 512].data + block % 512 * 8;

		if (block == site)
			KUNIT_EXPECT_EQ(test, entry[0], 7);
		if (entry[0] != 1)
			continue;
		for (lane = 0; lane < T16_LANES; lane++)
			if (!t16_page_blank(f, block, lane, 0, raw))
				clean_programmed++;
	}
	KUNIT_EXPECT_EQ(test, clean_programmed, 0U);
	KUNIT_EXPECT_EQ(test, t16_context_heads(f, raw, &last), 1U);
	KUNIT_EXPECT_EQ(test, last, site);
	apple_sftl_snapshot_free(snap);
	if (site_out)
		*site_out = site;
}

/* No page of the block was programmed by the writer. */
static bool t16_block_unwritten(struct t16_fixture *f, u32 block)
{
	u32 i;

	for (i = 0; i < T16_LANES * T16_PAGES; i++)
		if (f->sparse[block * T16_LANES * T16_PAGES + i])
			return false;
	return true;
}

/*
 * The SanDisk package on an iPad mini 1 (P105) is written as on the iPhone
 * 5, with the provider taking status 49 alone as erased: the writer erases
 * every block before its first program, never touches a block whose first
 * page the package retired, and keeps working through saves and reclaim.
 */
static void sftl_test_n42_sandisk_p105_writer(struct kunit *test)
{
	struct t16_fixture *f = t16_n42_writer(test, N42_FILL_FIRST, N42_FILL_BLOCKS);
	u32 rounds = 2 * (N42_FILL_BLOCKS - 1) * 1008 / N42_FILL_SET + 1, round;
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u8 *data;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->provider.clean_by_status = true;
	f->retired_block = N42_FILL_FIRST;
	data = kunit_kmalloc(test, 4 * 4096, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_ASSERT_FALSE(test, info.read_only);
	KUNIT_EXPECT_EQ(test, info.package_retired, 1U);
	KUNIT_EXPECT_EQ(test, info.free_dirty, N42_FILL_BLOCKS - 1);
	for (round = 0; round < rounds; round++)
		KUNIT_ASSERT_EQ(test, t16_write_round(sftl, data, round), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_GE(test, info.saves, 1U);
	KUNIT_EXPECT_GT(test, info.reclaimed, 0U);
	KUNIT_EXPECT_EQ(test, f->unerased_programs, 0U);
	KUNIT_EXPECT_FALSE(test, test_bit(N42_FILL_FIRST, f->wiped));
	KUNIT_EXPECT_TRUE(test, t16_block_unwritten(f, N42_FILL_FIRST));
	t16_expect_round(test, sftl, data, rounds - 1, false);
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	apple_sftl_free(sftl);
	sftl = NULL;

	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, info.checkpoint_sequence);
	t16_expect_round(test, sftl, data, rounds - 1, false);
	t16_expect_save(test, f, sftl, NULL);
	apple_sftl_free(sftl);
}

/*
 * A unit whose VFL header counts 1047 superblocks, one more than the
 * profile, and whose pages ask to be refreshed: the writer loads it, moves
 * the live pages of a closed block with refresh pages to its open block,
 * and leaves the superblock past the profile's count alone, whose blocks
 * the provider keeps.
 */
static void sftl_test_n42_sandisk_refresh(struct kunit *test)
{
	struct t16_fixture *f = t16_n42_writer(test, 0, 0);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u32 lba;
	u8 *data;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->provider.clean_by_status = true;
	f->subblocks = N42_SUBBLOCKS + 1;
	f->refresh = true;
	data = kunit_kmalloc(test, 4096, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_ASSERT_FALSE(test, info.read_only);
	KUNIT_EXPECT_GT(test, info.refresh_due, 0U);
	KUNIT_EXPECT_TRUE(test, apple_sftl_block_has_live_mapping(sftl, T16_OLD));
	for (lba = 0; lba < 8; lba++) {
		memset(data, 'w', 4096);
		put_unaligned_le32(T16_NEXT_LBA + 500 + lba, data);
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, T16_NEXT_LBA + 500 + lba, data, 1), 0);
	}
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_GE(test, info.refreshed, 1U);
	KUNIT_EXPECT_FALSE(test, apple_sftl_block_has_live_mapping(sftl, T16_OLD));
	KUNIT_EXPECT_EQ(test, f->unerased_programs, 0U);
	KUNIT_EXPECT_FALSE(test, test_bit(N42_SUBBLOCKS, f->wiped));
	KUNIT_EXPECT_TRUE(test, t16_block_unwritten(f, N42_SUBBLOCKS));
	t16_expect_page(test, sftl, 0, 'o', 0);
	t16_expect_page(test, sftl, 1023, 'o' + 1023 % 7, 1023);
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	apple_sftl_free(sftl);
	sftl = NULL;

	f->refresh = false;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_EXPECT_FALSE(test, apple_sftl_block_has_live_mapping(sftl, T16_OLD));
	t16_expect_page(test, sftl, 0, 'o', 0);
	t16_expect_page(test, sftl, 1023, 'o' + 1023 % 7, 1023);
	t16_expect_page(test, sftl, T16_NEW_LBA + 3, 'n', T16_NEW_LBA + 3);
	t16_expect_page(test, sftl, T16_NEXT_LBA + 507, 'w', T16_NEXT_LBA + 507);
	apple_sftl_free(sftl);
}

/*
 * Write four times the free space through six one-lane blocks. Only saves
 * that retire what the map left behind, and the reclaim of those blocks,
 * keep the writer going. Among them is a block iOS closed after its save,
 * with a TRIM, pads and records of an older user epoch than its summary
 * says: once overwritten it retires with its summary's flags and comes
 * back like the writer's own. Seal, reload and read every page; then fill
 * again so the padded block the seal closed is retired and reclaimed too.
 */
static void sftl_test_n42_checkpoint_fill(struct kunit *test)
{
	struct t16_fixture *f = t16_n42_writer(test, N42_FILL_FIRST, N42_FILL_BLOCKS);
	u32 rounds = 4 * N42_FILL_BLOCKS * 1008 / N42_FILL_SET + 1, round, pad, saves;
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u8 *data;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->closed_trim = true;
	f->new_epoch_zero = true;
	data = kunit_kmalloc(test, 4 * 4096, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_ASSERT_FALSE(test, info.read_only);
	KUNIT_EXPECT_EQ(test, info.free_dirty, N42_FILL_BLOCKS);
	for (round = 0; round < T16_NEW_RUN; round++) {
		memset(data, 'N', 4096);
		put_unaligned_le32(T16_NEW_LBA + round, data);
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, T16_NEW_LBA + round, data, 1), 0);
	}
	for (round = 0; round < rounds; round++)
		KUNIT_ASSERT_EQ(test, t16_write_round(sftl, data, round), 0);
	KUNIT_EXPECT_TRUE(test, test_bit(T16_NEW, f->wiped));
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_GE(test, info.saves, 2U);
	KUNIT_EXPECT_GT(test, info.reclaimed, 2 * N42_FILL_BLOCKS);
	t16_expect_round(test, sftl, data, rounds - 1, true);
	saves = info.saves;
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.saves, saves + 1);
	pad = f->pad_block;
	KUNIT_EXPECT_TRUE(test, pad == T16_NEW || pad >= N42_FILL_FIRST);
	apple_sftl_free(sftl);
	sftl = NULL;

	/* The next boot starts at the seal's save: nothing to replay. */
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, info.checkpoint_sequence);
	KUNIT_EXPECT_EQ(test, info.sequence, info.checkpoint_sequence);
	t16_expect_round(test, sftl, data, rounds - 1, true);
	t16_expect_save(test, f, sftl, NULL);

	bitmap_zero(f->erased_since, T16_BLOCKS);
	for (round = rounds; round < 2 * rounds; round++)
		KUNIT_ASSERT_EQ(test, t16_write_round(sftl, data, round), 0);
	/* Pads below the save change nothing: the padded block came back. */
	KUNIT_EXPECT_TRUE(test, test_bit(pad, f->erased_since));
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, info.checkpoint_sequence);
	t16_expect_round(test, sftl, data, 2 * rounds - 1, true);
	t16_expect_save(test, f, sftl, NULL);
	apple_sftl_free(sftl);
}

#define N42_GC_LBA		200000U
#define N42_GC_SET		3024U	/* three one-lane blocks */
#define N42_GC_ROUNDS		6U

/* The set once, as round 0: one LBA in four stays cold from then on. */
static int t16_gc_fill(struct apple_sftl *sftl, u8 *data)
{
	u32 g, i;
	int ret;

	for (g = 0; g < N42_GC_SET; g += 4) {
		for (i = 0; i < 4; i++)
			t16_round_page(data + i * 4096, N42_GC_LBA + g + i, 0);
		ret = apple_sftl_write(sftl, N42_GC_LBA + g, data, 4);
		if (ret)
			return ret;
	}
	return 0;
}

/* Rewrite the three hot LBAs of every group from 'from' on; *at is where it stopped. */
static int t16_gc_hot(struct apple_sftl *sftl, u8 *data, u32 round, u32 from, u32 *at)
{
	u32 g, i;
	int ret;

	for (g = from; g < N42_GC_SET; g += 4) {
		for (i = 1; i < 4; i++)
			t16_round_page(data + (i - 1) * 4096, N42_GC_LBA + g + i, round);
		ret = apple_sftl_write(sftl, N42_GC_LBA + g + 1, data, 3);
		if (ret) {
			*at = g;
			return ret;
		}
	}
	*at = N42_GC_SET;
	return 0;
}

/*
 * Cold LBAs hold round 0. A hot LBA holds round + 1 in the groups before
 * 'upto', round after it, and either in the group of a request cut short.
 * iOS's own data is intact.
 */
static void t16_gc_expect(struct kunit *test, struct apple_sftl *sftl, u8 *data, u32 round,
			  u32 upto, u32 cut)
{
	u32 off, bad = 0;

	for (off = 0; off < N42_GC_SET; off++) {
		u32 group = off & ~3U, want = off % 4 ? (group < upto ? round + 1 : round) : 0, got;

		if (apple_sftl_read(sftl, N42_GC_LBA + off, data) ||
		    get_unaligned_le32(data) != N42_GC_LBA + off) {
			bad++;
			continue;
		}
		got = get_unaligned_le32(data + 8);
		if ((got != want && !(off % 4 && group == cut && got == round + 1)) ||
		    data[4095] != 'a' + got % 26)
			bad++;
	}
	KUNIT_EXPECT_EQ(test, bad, 0U);
	t16_expect_page(test, sftl, 0, 'o', 0);
	t16_expect_page(test, sftl, 1023, 'o' + 1023 % 7, 1023);
	t16_expect_page(test, sftl, T16_NEW_LBA + 3, 'n', T16_NEW_LBA + 3);
	t16_expect_page(test, sftl, T16_NEXT_LBA + 2, 'x', T16_NEXT_LBA + 2);
}

/*
 * Fragmented fill: one LBA in four of the set is written once and never
 * again, so every block written in the first pass keeps live pages for
 * good, and iOS's blocks keep theirs. Rewriting the other three, round
 * after round, through five one-lane blocks fits only if compaction moves
 * the cold pages out (iOS's partly live blocks among them) and a save
 * retires the victims. Seal, reload and read every page.
 */
static void sftl_test_n42_gc_fragmented(struct kunit *test)
{
	struct t16_fixture *f = t16_n42_writer(test, N42_FILL_FIRST, N42_FILL_BLOCKS);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u32 round, at;
	u8 *data;

	KUNIT_ASSERT_NOT_NULL(test, f);
	data = kunit_kmalloc(test, 4 * 4096, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	KUNIT_ASSERT_EQ(test, t16_gc_fill(sftl, data), 0);
	for (round = 1; round <= N42_GC_ROUNDS; round++)
		KUNIT_ASSERT_EQ(test, t16_gc_hot(sftl, data, round, 0, &at), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_GE(test, info.gc_victims, 3U);
	KUNIT_EXPECT_GE(test, info.gc_moved, N42_GC_SET / 4);
	KUNIT_EXPECT_GE(test, info.saves, 2U);
	/* The block iOS closed after its save was compacted and came back. */
	KUNIT_EXPECT_TRUE(test, test_bit(T16_NEW, f->wiped));
	/* The fixture saves iOS's old block with flags its summary does not
	 * have, so its reclaim would refuse it: compaction leaves it alone.
	 */
	KUNIT_EXPECT_FALSE(test, test_bit(T16_OLD, f->wiped));
	KUNIT_EXPECT_FALSE(test, info.read_only);
	t16_gc_expect(test, sftl, data, N42_GC_ROUNDS - 1, N42_GC_SET, U32_MAX);
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, info.checkpoint_sequence);
	t16_gc_expect(test, sftl, data, N42_GC_ROUNDS - 1, N42_GC_SET, U32_MAX);
	t16_expect_save(test, f, sftl, NULL);
	/* The reloaded writer compacts as well. */
	for (round = N42_GC_ROUNDS + 1; round <= N42_GC_ROUNDS + 2; round++)
		KUNIT_ASSERT_EQ(test, t16_gc_hot(sftl, data, round, 0, &at), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_GT(test, info.gc_victims, 0U);
	t16_gc_expect(test, sftl, data, N42_GC_ROUNDS + 1, N42_GC_SET, U32_MAX);
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	apple_sftl_free(sftl);
}

/*
 * Power is cut while compaction copies cold pages: the copies made so far
 * replay over the originals, the victim is still whole, and the medium
 * loads writable with every acknowledged write. The writer then carries
 * on, compacts again, saves and reloads.
 */
static void sftl_test_n42_gc_cut_copy(struct kunit *test)
{
	/* The landing the cut leaves open is not appended to again, so this
	 * medium has the blocks a reserve keeps for that.
	 */
	struct t16_fixture *f = t16_n42_writer(test, N42_FILL_FIRST, N42_FILL_BLOCKS + 3);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u32 round, at = 0;
	int ret = 0;
	u8 *data;

	KUNIT_ASSERT_NOT_NULL(test, f);
	data = kunit_kmalloc(test, 4 * 4096, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	KUNIT_ASSERT_EQ(test, t16_gc_fill(sftl, data), 0);
	/* From here on only compaction programs cold LBAs. */
	f->cut_lba = N42_GC_LBA;
	f->cut_pages = 10;
	for (round = 1; round <= N42_GC_ROUNDS && !ret; round++)
		ret = t16_gc_hot(sftl, data, round, 0, &at);
	KUNIT_ASSERT_TRUE(test, f->cut_hit);
	KUNIT_ASSERT_NE(test, ret, 0);
	round--;
	apple_sftl_free(sftl);
	sftl = NULL;

	f->cut_hit = false;
	f->cut_pages = 0;
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_ASSERT_FALSE(test, info.read_only);
	t16_gc_expect(test, sftl, data, round - 1, at, at);
	/* Finish the round cut short, and two more. */
	KUNIT_ASSERT_EQ(test, t16_gc_hot(sftl, data, round, at, &at), 0);
	for (round++; round <= N42_GC_ROUNDS + 2; round++)
		KUNIT_ASSERT_EQ(test, t16_gc_hot(sftl, data, round, 0, &at), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_GT(test, info.gc_victims, 0U);
	KUNIT_EXPECT_GT(test, info.saves, 0U);
	t16_gc_expect(test, sftl, data, round - 2, N42_GC_SET, U32_MAX);
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	t16_gc_expect(test, sftl, data, round - 2, N42_GC_SET, U32_MAX);
	t16_expect_save(test, f, sftl, NULL);
	apple_sftl_free(sftl);
}

/*
 * Power is cut after a compaction finished and before the save that would
 * retire its victim: nothing was erased, both copies of the moved pages
 * are on the media, and the newer ones win on replay.
 */
static void sftl_test_n42_gc_cut_save(struct kunit *test)
{
	struct t16_fixture *f = t16_n42_writer(test, N42_FILL_FIRST, N42_FILL_BLOCKS);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u32 round = 1, g, i, erases;
	u8 *data;

	KUNIT_ASSERT_NOT_NULL(test, f);
	data = kunit_kmalloc(test, 4 * 4096, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	KUNIT_ASSERT_EQ(test, t16_gc_fill(sftl, data), 0);
	/* Write until the first compaction has moved its victim. */
	for (g = 0; g < N42_GC_SET; g += 4) {
		for (i = 1; i < 4; i++)
			t16_round_page(data + (i - 1) * 4096, N42_GC_LBA + g + i, round);
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, N42_GC_LBA + g + 1, data, 3), 0);
		apple_sftl_get_info(sftl, &info);
		if (info.gc_victims)
			break;
	}
	KUNIT_ASSERT_LT(test, g, N42_GC_SET);
	erases = f->erases;
	/* No seal: power goes now. */
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_EXPECT_EQ(test, f->erases, erases);
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_ASSERT_FALSE(test, info.read_only);
	t16_gc_expect(test, sftl, data, 0, g + 4, U32_MAX);
	/* The next boundary saves, retires the victim and reclaims it. */
	KUNIT_ASSERT_EQ(test, t16_gc_hot(sftl, data, round, g + 4, &g), 0);
	for (round++; round <= 3; round++)
		KUNIT_ASSERT_EQ(test, t16_gc_hot(sftl, data, round, 0, &g), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_GT(test, info.saves, 0U);
	KUNIT_EXPECT_GT(test, info.reclaimed, 0U);
	t16_gc_expect(test, sftl, data, 2, N42_GC_SET, U32_MAX);
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	t16_gc_expect(test, sftl, data, 2, N42_GC_SET, U32_MAX);
	t16_expect_save(test, f, sftl, NULL);
	apple_sftl_free(sftl);
}

/*
 * TRIM, then fill: a discarded set frees its blocks with no page moved.
 * The set fills three of the five one-lane blocks; a TRIM of it lands in
 * the fourth. A second set as large fits only once a save, which covers
 * the TRIM, has retired the trimmed blocks. Replay of the TRIM before any
 * save, and the block it starts, behave like data.
 */
static void sftl_test_n42_trim_fill(struct kunit *test)
{
	struct t16_fixture *f = t16_n42_writer(test, N42_FILL_FIRST, N42_FILL_BLOCKS);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u32 off, bad, at, block, filled = 0, back = 0;
	DECLARE_BITMAP(set_blocks, T16_BLOCKS) = {};
	u8 *data;

	KUNIT_ASSERT_NOT_NULL(test, f);
	data = kunit_kmalloc(test, 4 * 4096, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_TRUE(test, info.native_trim);
	KUNIT_ASSERT_EQ(test, t16_gc_fill(sftl, data), 0);
	/* The blocks the set filled. */
	for (block = N42_FILL_FIRST; block < N42_FILL_FIRST + N42_FILL_BLOCKS; block++)
		if (f->sparse[t16_sparse_index(block, 0, 0)]) {
			__set_bit(block, set_blocks);
			filled++;
		}
	KUNIT_EXPECT_EQ(test, filled, 3U);
	bitmap_zero(f->erased_since, T16_BLOCKS);
	KUNIT_ASSERT_EQ(test, apple_sftl_trim(sftl, N42_GC_LBA, N42_GC_SET), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_read(sftl, N42_GC_LBA + 5, data), 0);
	KUNIT_EXPECT_FALSE(test, memchr_inv(data, 0, 4096));
	/* Power goes before any save: replay applies the TRIM. */
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_ASSERT_FALSE(test, info.read_only);
	for (off = 0, bad = 0; off < N42_GC_SET; off++)
		if (apple_sftl_read(sftl, N42_GC_LBA + off, data) || memchr_inv(data, 0, 4096))
			bad++;
	KUNIT_EXPECT_EQ(test, bad, 0U);
	/* A second set: four LBAs a page, round 1, from the set's end on. */
	for (off = 0; off < N42_GC_SET; off += 4) {
		for (at = 0; at < 4; at++)
			t16_round_page(data + at * 4096, N42_GC_LBA + N42_GC_SET + off + at, 1);
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, N42_GC_LBA + N42_GC_SET + off, data, 4),
				0);
	}
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_GT(test, info.saves, 0U);
	KUNIT_EXPECT_GE(test, info.reclaimed, 3U);
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	/* Every block the trimmed set filled came back with no page moved:
	 * erased and reused, or saved retired (9) with no valid page.
	 */
	{
		struct apple_sftl_snapshot *snap = NULL;

		KUNIT_ASSERT_EQ(test, apple_sftl_snapshot(sftl, SZ_16M, &snap), 0);
		for_each_set_bit(block, set_blocks, T16_BLOCKS) {
			const u8 *entry = snap->opaque[8 + block / 512].data + block % 512 * 8;

			back += test_bit(block, f->erased_since) ||
				(entry[0] == 9 && !get_unaligned_le16(entry + 2));
		}
		apple_sftl_snapshot_free(snap);
	}
	KUNIT_EXPECT_EQ(test, back, filled);
	KUNIT_EXPECT_GE(test, bitmap_weight(f->erased_since, T16_BLOCKS), 2U);
	for (off = 0, bad = 0; off < N42_GC_SET; off++) {
		if (apple_sftl_read(sftl, N42_GC_LBA + off, data) || memchr_inv(data, 0, 4096))
			bad++;
		if (apple_sftl_read(sftl, N42_GC_LBA + N42_GC_SET + off, data) ||
		    get_unaligned_le32(data) != N42_GC_LBA + N42_GC_SET + off ||
		    get_unaligned_le32(data + 8) != 1)
			bad++;
	}
	KUNIT_EXPECT_EQ(test, bad, 0U);
	t16_expect_save(test, f, sftl, NULL);
	apple_sftl_free(sftl);
}

static u64 t16_saved_stat(struct kunit *test, struct apple_sftl *sftl, u32 id)
{
	struct apple_sftl_snapshot *snap = NULL;
	u64 value;

	KUNIT_ASSERT_EQ(test, apple_sftl_snapshot(sftl, SZ_16M, &snap), 0);
	value = get_unaligned_le64(snap->opaque[4].data + 4 + (id - 1) * 16 + 8);
	apple_sftl_snapshot_free(snap);
	return value;
}

/*
 * The save a one-site writer would publish is built once at load, reading
 * only, and nothing is programmed. 12H321's stat 9 is a cache refreshed
 * after host writes and trims, not at its save: a save that flushed queued
 * trims carries a stat 9 above the table's sum, one that drained the write
 * streams first one below it. Both save, with the live total and the block
 * counts as 12H321 would sample them after Linux's last write. A stat 9 no
 * valid total can reach is refused, and the write stays in the journal.
 */
static void sftl_test_n42_check_save(struct kunit *test)
{
	static const s64 skews[] = { 0, 264, -300 };
	struct t16_fixture *f = t16_n42_writer(test, 0, 0);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u32 programs, i;
	u64 live = 0;
	u8 *data;

	KUNIT_ASSERT_NOT_NULL(test, f);
	data = kunit_kmalloc(test, 4096, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	programs = f->programs;
	KUNIT_EXPECT_EQ(test, apple_sftl_check_save(sftl), 0);
	KUNIT_EXPECT_EQ(test, f->programs, programs);
	KUNIT_EXPECT_EQ(test, f->erases, 0U);
	apple_sftl_free(sftl);
	sftl = NULL;

	for (i = 0; i < ARRAY_SIZE(skews); i++) {
		struct t16_fixture *g = t16_n42_writer(test, 0, 0);
		u64 free_blocks, data_blocks, context, reserved;

		KUNIT_ASSERT_NOT_NULL(test, g);
		g->stat9_skew = skews[i];
		KUNIT_ASSERT_EQ(test, t16_load_saving(g, &sftl), 0);
		programs = g->programs;
		KUNIT_EXPECT_EQ(test, apple_sftl_check_save(sftl), 0);
		KUNIT_EXPECT_EQ(test, g->programs, programs);
		memset(data, 'a' + i, 4096);
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 60000, data, 1), 0);
		KUNIT_EXPECT_EQ(test, apple_sftl_seal(sftl), 0);
		apple_sftl_get_info(sftl, &info);
		KUNIT_EXPECT_EQ(test, info.saves, 1U);
		apple_sftl_free(sftl);
		sftl = NULL;
		KUNIT_ASSERT_EQ(test, t16_load_saving(g, &sftl), 0);
		apple_sftl_get_info(sftl, &info);
		KUNIT_EXPECT_EQ(test, info.journal_sequence, info.checkpoint_sequence);
		KUNIT_EXPECT_EQ(test, apple_sftl_read(sftl, 60000, data), 0);
		KUNIT_EXPECT_EQ(test, data[17], 'a' + i);
		t16_expect_page(test, sftl, 0, 'o', 0);
		t16_expect_page(test, sftl, 1023, 'o' + 1023 % 7, 1023);
		/* The live total, whatever the cache said: the same in every run. */
		if (!i)
			live = t16_saved_stat(test, sftl, 9);
		KUNIT_EXPECT_GT(test, live, 1024ULL);
		KUNIT_EXPECT_EQ(test, t16_saved_stat(test, sftl, 9), live);
		free_blocks = t16_saved_stat(test, sftl, 10);
		data_blocks = t16_saved_stat(test, sftl, 11);
		context = t16_saved_stat(test, sftl, 12);
		reserved = t16_saved_stat(test, sftl, 13);
		KUNIT_EXPECT_EQ(test, context, 1ULL);
		KUNIT_EXPECT_GE(test, reserved, 1ULL);
		KUNIT_EXPECT_GE(test, data_blocks, 1ULL);
		KUNIT_EXPECT_EQ(test, free_blocks + data_blocks + context + reserved, (u64)g->subblocks);
		/* The reloaded save checks out in turn. */
		KUNIT_EXPECT_EQ(test, apple_sftl_check_save(sftl), 0);
		apple_sftl_free(sftl);
		sftl = NULL;
	}

	/* No valid total reaches past the logical pages: not a cache 12H321 writes. */
	f->stat9_skew = APPLE_SFTL_16GB_LOGICAL_PAGES;
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	programs = f->programs;
	KUNIT_EXPECT_EQ(test, apple_sftl_check_save(sftl), -EBADMSG);
	KUNIT_EXPECT_EQ(test, f->programs, programs);
	memset(data, 'c', 4096);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 60000, data, 1), 0);
	/* The seal pads and closes, then its save is refused: the journal stays. */
	KUNIT_EXPECT_EQ(test, apple_sftl_seal(sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.saves, 0U);
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_read(sftl, 60000, data), 0);
	KUNIT_EXPECT_EQ(test, data[17], 'c');
	apple_sftl_free(sftl);
}

/*
 * A seal saves into a second site and erases the first, as 12H321's save
 * does. A plain reload takes the new generation with nothing to replay; the
 * table types iOS's own post-save blocks from their pages.
 */
static void sftl_test_n42_checkpoint_reload(struct kunit *test)
{
	struct t16_fixture *f = t16_n42_writer(test, 0, 0);
	struct apple_sftl_snapshot *snap = NULL;
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u64 before;
	u32 site, lba;
	u8 *data, *raw;
	const u8 *entry;

	KUNIT_ASSERT_NOT_NULL(test, f);
	data = kunit_kmalloc(test, 4 * 4096, GFP_KERNEL);
	raw = kunit_kmalloc(test, T16_RAW, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_NOT_NULL(test, raw);
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	before = info.checkpoint_sequence;
	for (lba = 0; lba < 64; lba += 4) {
		u32 i;

		for (i = 0; i < 4; i++)
			t16_round_page(data + i * 4096, 50000 + lba + i, 1);
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 50000 + lba, data, 4), 0);
	}
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.saves, 1U);
	apple_sftl_free(sftl);
	sftl = NULL;
	/* The old site is erased, not left for iOS to erase. */
	KUNIT_EXPECT_TRUE(test, t16_page_blank(f, T16_CONTEXT, 0, 0, raw));

	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	KUNIT_EXPECT_GT(test, info.checkpoint_sequence, before);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, info.checkpoint_sequence);
	KUNIT_EXPECT_EQ(test, info.sequence, info.checkpoint_sequence);
	t16_expect_save(test, f, sftl, &site);
	KUNIT_EXPECT_NE(test, site, T16_CONTEXT);
	for (lba = 0; lba < 64; lba++) {
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 50000 + lba, data), 0);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(data), 50000 + lba);
	}
	t16_expect_page(test, sftl, 0, 'o', 0);
	t16_expect_page(test, sftl, T16_NEW_LBA + 3, 'n', T16_NEW_LBA + 3);
	t16_expect_page(test, sftl, T16_NEXT_LBA + 2, 'x', T16_NEXT_LBA + 2);

	KUNIT_ASSERT_EQ(test, apple_sftl_snapshot(sftl, SZ_16M, &snap), 0);
	/* The previous site stays 7, as 12H321 serializes it mid-save. */
	entry = snap->opaque[8].data + T16_CONTEXT * 8;
	KUNIT_EXPECT_EQ(test, entry[0], 7);
	/* iOS's closed block keeps its role, flags and valid count. */
	entry = snap->opaque[8].data + T16_OLD * 8;
	KUNIT_EXPECT_EQ(test, entry[0], 3);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(entry + 2), 1024);
	/* Closed after iOS's save and listed free: closed now, its summary's flags. */
	entry = snap->opaque[8].data + T16_NEW * 8;
	KUNIT_EXPECT_EQ(test, entry[0], 3);
	KUNIT_EXPECT_EQ(test, entry[1], T16_SUMMARY << 1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(entry + 2), T16_NEW_RUN);
	/* Open, with no summary yet. */
	entry = snap->opaque[8].data + T16_NEXT * 8;
	KUNIT_EXPECT_EQ(test, entry[0], 3);
	KUNIT_EXPECT_EQ(test, entry[1], 0);
	apple_sftl_snapshot_free(snap);
	apple_sftl_free(sftl);
}

/*
 * 13G36 on the P105 names two sites in its base, its base page in the
 * first, and leaves the second blank; its load takes a base naming one or
 * two. A writer whose selected base names such a pair saves, uses the
 * blank second site as its new one, as 13G36 would, and erases the first.
 */
#define N42_BASE_SPARE		20U

static void sftl_test_n42_two_site_base(struct kunit *test)
{
	struct t16_fixture *f = t16_n42_writer(test, 0, 0);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u8 *data, *raw;
	u32 site;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->base_spare = N42_BASE_SPARE;
	data = kunit_kmalloc(test, 4096, GFP_KERNEL);
	raw = kunit_kmalloc(test, T16_RAW, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_NOT_NULL(test, raw);
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	KUNIT_EXPECT_EQ(test, apple_sftl_check_save(sftl), 0);
	memset(data, 'q', 4096);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 60000, data, 1), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_EQ(test, info.saves, 1U);
	apple_sftl_free(sftl);
	sftl = NULL;
	KUNIT_EXPECT_TRUE(test, t16_page_blank(f, T16_CONTEXT, 0, 0, raw));

	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	t16_expect_save(test, f, sftl, &site);
	KUNIT_EXPECT_EQ(test, site, N42_BASE_SPARE);
	KUNIT_EXPECT_EQ(test, apple_sftl_read(sftl, 60000, data), 0);
	KUNIT_EXPECT_EQ(test, data[17], 'q');
	t16_expect_page(test, sftl, 0, 'o', 0);
	t16_expect_page(test, sftl, T16_NEW_LBA + 3, 'n', T16_NEW_LBA + 3);
	KUNIT_EXPECT_EQ(test, apple_sftl_check_save(sftl), 0);
	apple_sftl_free(sftl);
}

static const u8 *t16_image_entry(const struct apple_sftl_checkpoint *image, u32 block)
{
	return image->records[8 + block / 512].data + block % 512 * 8;
}

/*
 * The 12H321 policy, which 13G36 keeps, on two-name bases. Names that do
 * not match the save are refused before the table changes. A new base
 * naming a site and a blank spare lists both as context, and the stats
 * count them free as cxtSave sampled them. The selected base's second
 * site, still blank and now unused, is saved 9 with its wear: 13G36's
 * boot types it so from its pages. An erased block is clean with the
 * wear its erase gave it. A base naming the old second site as its only
 * site saves too.
 */
static void sftl_test_n42_two_site_policy(struct kunit *test)
{
	struct t16_fixture *f = t16_n42_writer(test, 0, 0);
	const struct apple_sftl_checkpoint_ops *ops;
	struct apple_sftl_checkpoint *image = NULL;
	struct apple_sftl_snapshot *snap = NULL;
	struct apple_sftl_save_block *blocks;
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_save save;
	u32 sites[2] = { 30, 31 }, block, refused = 0;
	u16 spare_wear;
	const u8 *entry;
	u8 type = 0;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->base_spare = N42_BASE_SPARE;
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	ops = apple_sftl_layout_checkpoint_ops(sftl);
	KUNIT_ASSERT_TRUE(test, ops && ops->prepare_save);
	blocks = kunit_kcalloc(test, N42_SUBBLOCKS, sizeof(*blocks), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, blocks);
	blocks[0].fixed = true;
	for (block = 1; block < N42_SUBBLOCKS; block++)
		blocks[block].wear = 3;
	blocks[N42_BASE_SPARE].blank_head = true;
	blocks[30].blank_head = true;
	blocks[31].blank_head = true;
	blocks[40].erased = true;
	blocks[40].wear = 4;
	KUNIT_ASSERT_EQ(test, apple_sftl_snapshot(sftl, SZ_16M, &snap), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_checkpoint_build(snap, sites, 2,
							  T16_LANES * T16_PAGES * 4, &image), 0);
	entry = t16_image_entry(image, N42_BASE_SPARE);
	KUNIT_EXPECT_EQ(test, entry[0], 7);
	spare_wear = get_unaligned_le16(entry + 6);
	blocks[N42_BASE_SPARE].wear = spare_wear;
	save = (struct apple_sftl_save) {
		.blocks = blocks, .nr_blocks = N42_SUBBLOCKS,
		.site = 30, .old_site = T16_CONTEXT, .spare = T16_CONTEXT,
		.old_spare = N42_BASE_SPARE,
		.refused_block = &refused, .refused_type = &type,
	};
	KUNIT_EXPECT_EQ(test, ops->prepare_save(NULL, image, &save), -EOPNOTSUPP);
	save.spare = 0;
	KUNIT_EXPECT_EQ(test, ops->prepare_save(NULL, image, &save), -EOPNOTSUPP);
	save.spare = 31;
	save.old_spare = 30;
	KUNIT_EXPECT_EQ(test, ops->prepare_save(NULL, image, &save), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, t16_image_entry(image, 30)[0], 9);
	save.old_spare = N42_BASE_SPARE;
	KUNIT_ASSERT_EQ(test, ops->prepare_save(NULL, image, &save), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(image->records[0].data), 2U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(image->records[0].data + 4), 30U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(image->records[0].data + 8), 31U);
	KUNIT_EXPECT_EQ(test, t16_image_entry(image, 30)[0], 7);
	KUNIT_EXPECT_EQ(test, t16_image_entry(image, 31)[0], 7);
	entry = t16_image_entry(image, N42_BASE_SPARE);
	KUNIT_EXPECT_EQ(test, entry[0], 9);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(entry + 6), spare_wear);
	entry = t16_image_entry(image, 40);
	KUNIT_EXPECT_EQ(test, entry[0], 1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(entry + 6), 4);
	/* Stat 12: the old site alone, the new ones still counted free. */
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(image->records[4].data + 4 + 11 * 16 + 8), 1ULL);
	apple_sftl_checkpoint_free(image);
	image = NULL;

	sites[0] = N42_BASE_SPARE;
	KUNIT_ASSERT_EQ(test, apple_sftl_checkpoint_build(snap, sites, 1,
							  T16_LANES * T16_PAGES * 4, &image), 0);
	save.site = N42_BASE_SPARE;
	save.spare = 0;
	save.old_spare = 0;
	KUNIT_ASSERT_EQ(test, ops->prepare_save(NULL, image, &save), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(image->records[0].data), 1U);
	KUNIT_EXPECT_EQ(test, t16_image_entry(image, N42_BASE_SPARE)[0], 7);
	apple_sftl_checkpoint_free(image);
	apple_sftl_snapshot_free(snap);
	apple_sftl_free(sftl);
}

/*
 * Power is cut three pages into a save. 12H321 fails that generation ("tree
 * not fully loaded"), loads the previous one and erases the cut site; so
 * does this loader, which stays writable. Then a save completes.
 */
static void sftl_test_n42_checkpoint_torn(struct kunit *test)
{
	struct t16_fixture *f = t16_n42_writer(test, 0, 0);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u32 lba, torn = 0, heads;
	u64 before;
	u8 *data, *raw;

	KUNIT_ASSERT_NOT_NULL(test, f);
	data = kunit_kmalloc(test, 4 * 4096, GFP_KERNEL);
	raw = kunit_kmalloc(test, T16_RAW, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_NOT_NULL(test, raw);
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	before = info.checkpoint_sequence;
	for (lba = 0; lba < 64; lba += 4) {
		u32 i;

		for (i = 0; i < 4; i++)
			t16_round_page(data + i * 4096, 60000 + lba + i, 2);
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 60000 + lba, data, 4), 0);
	}
	f->cut_context = 3;
	f->context_programs = 0;
	KUNIT_EXPECT_NE(test, apple_sftl_seal(sftl), 0);
	apple_sftl_free(sftl);
	sftl = NULL;
	f->cut_context = 0;
	heads = t16_context_heads(f, raw, &torn);
	KUNIT_EXPECT_EQ(test, heads, 2U);
	KUNIT_ASSERT_NE(test, torn, T16_CONTEXT);

	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	KUNIT_EXPECT_EQ(test, info.checkpoint_sequence, before);
	for (lba = 0; lba < 64; lba++) {
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 60000 + lba, data), 0);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(data), 60000 + lba);
	}
	t16_expect_page(test, sftl, 0, 'o', 0);
	/* The first write erases the cut site before anything else, and takes
	 * the sequence after the last data, as 12H321 resumes.
	 */
	t16_round_page(data, 60100, 3);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 60100, data, 1), 0);
	KUNIT_EXPECT_TRUE(test, t16_page_blank(f, torn, 0, 0, raw));
	apple_sftl_free(sftl);
	sftl = NULL;
	/* No seal: the journal alone must replay without a gap. */
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, info.sequence);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 60100, data), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(data + 8), 3U);
	t16_round_page(data, 60101, 3);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 60101, data, 1), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	apple_sftl_free(sftl);
	sftl = NULL;

	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	KUNIT_EXPECT_GT(test, info.checkpoint_sequence, before);
	KUNIT_EXPECT_EQ(test, info.journal_sequence, info.checkpoint_sequence);
	t16_expect_save(test, f, sftl, NULL);
	for (lba = 0; lba < 64; lba++) {
		KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 60000 + lba, data), 0);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(data), 60000 + lba);
	}
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 60100, data), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(data + 8), 3U);
	apple_sftl_free(sftl);
}

/* A full load of the media agrees with the writer: map, sequences, context. */
static void t16_expect_full_load(struct kunit *test, struct t16_fixture *f,
				 struct apple_sftl *sftl)
{
	struct apple_sftl_snapshot *live = NULL, *loaded = NULL;
	struct apple_sftl_info a, b;
	struct apple_sftl *full = NULL;
	u32 i, differ = 0;

	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &full), 0);
	apple_sftl_get_info(sftl, &a);
	apple_sftl_get_info(full, &b);
	KUNIT_EXPECT_FALSE(test, b.read_only);
	KUNIT_EXPECT_EQ(test, a.checkpoint_sequence, b.checkpoint_sequence);
	KUNIT_EXPECT_EQ(test, a.sequence, b.sequence);
	KUNIT_EXPECT_EQ(test, a.journal_sequence, b.journal_sequence);
	KUNIT_ASSERT_EQ(test, apple_sftl_snapshot(sftl, SZ_16M, &live), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_snapshot(full, SZ_16M, &loaded), 0);
	KUNIT_EXPECT_TRUE(test, apple_sftl_maps_equal(live, loaded));
	KUNIT_ASSERT_EQ(test, live->nr_opaque, loaded->nr_opaque);
	for (i = 0; i < live->nr_opaque; i++)
		if (memcmp(&live->opaque[i], &loaded->opaque[i], sizeof(live->opaque[i])))
			differ++;
	KUNIT_EXPECT_EQ(test, differ, 0U);
	apple_sftl_snapshot_free(live);
	apple_sftl_snapshot_free(loaded);
	apple_sftl_free(full);
}

/*
 * A save checks the media with a targeted reload: the new generation's pages
 * and the base heads are read again and decoded by the load's own code, but
 * not every block's head or the pages the writer proved blank. A full load
 * agrees with the writer after every save and reclaim, and a seal costs a
 * fraction of one full load (it cost a stage plus two full loads).
 */
static void sftl_test_n42_checkpoint_targeted(struct kunit *test)
{
	struct t16_fixture *f = t16_n42_writer(test, N42_FILL_FIRST, N42_FILL_BLOCKS);
	struct apple_sftl *sftl = NULL;
	struct apple_sftl_info info;
	u32 round, saves = 0, seal_reads, load_reads;
	u8 *data;

	KUNIT_ASSERT_NOT_NULL(test, f);
	data = kunit_kmalloc(test, 4 * 4096, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	for (round = 0; round < 24; round++) {
		KUNIT_ASSERT_EQ(test, t16_write_round(sftl, data, round), 0);
		apple_sftl_get_info(sftl, &info);
		if (info.saves == saves)
			continue;
		saves = info.saves;
		t16_expect_full_load(test, f, sftl);
	}
	KUNIT_EXPECT_GE(test, saves, 2U);
	KUNIT_EXPECT_GT(test, info.reclaimed, 0U);
	f->reads = 0;
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	seal_reads = f->reads;
	t16_expect_full_load(test, f, sftl);
	t16_expect_round(test, sftl, data, 23, false);
	t16_expect_save(test, f, sftl, NULL);
	apple_sftl_free(sftl);
	sftl = NULL;
	f->reads = 0;
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	load_reads = f->reads;
	kunit_info(test, "seal: %u page reads; one full load: %u\n", seal_reads, load_reads);
	KUNIT_EXPECT_LT(test, seal_reads, load_reads);
	t16_expect_round(test, sftl, data, 23, false);
	apple_sftl_free(sftl);
}

/*
 * A page of the new generation changes after the stage read it back. The
 * targeted check and the full load after it both see the media's map, which
 * is not the writer's: the save fails, the writer stops, and the previous
 * site is not erased.
 */
static void sftl_test_n42_checkpoint_disturbed(struct kunit *test)
{
	struct t16_fixture *f = t16_n42_writer(test, 0, 0);
	struct apple_sftl *sftl = NULL;
	u32 lba, last = 0, i;
	u8 *data, *raw;

	KUNIT_ASSERT_NOT_NULL(test, f);
	data = kunit_kmalloc(test, 4 * 4096, GFP_KERNEL);
	raw = kunit_kmalloc(test, T16_RAW, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_NOT_NULL(test, raw);
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	for (lba = 0; lba < 64; lba += 4) {
		for (i = 0; i < 4; i++)
			t16_round_page(data + i * 4096, 60000 + lba + i, 2);
		KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 60000 + lba, data, 4), 0);
	}
	f->corrupt_range = true;
	f->range_index = U32_MAX;
	bitmap_zero(f->erased_since, T16_BLOCKS);
	KUNIT_EXPECT_NE(test, apple_sftl_seal(sftl), 0);
	KUNIT_EXPECT_NE(test, f->range_index, U32_MAX);
	KUNIT_EXPECT_GE(test, f->range_reads, 2U);
	/* Both generations are on the media; the old site was never erased. */
	KUNIT_EXPECT_EQ(test, t16_context_heads(f, raw, &last), 2U);
	KUNIT_EXPECT_FALSE(test, test_bit(T16_CONTEXT, f->erased_since));
	KUNIT_EXPECT_TRUE(test, test_bit(T16_CONTEXT, f->wiped) == false);
	KUNIT_EXPECT_EQ(test, apple_sftl_write(sftl, 60100, data, 1), -EIO);
	apple_sftl_free(sftl);
}

/* Two loads of the same media agree: map, sequences and context. */
static void t16_expect_same(struct kunit *test, struct apple_sftl *a, struct apple_sftl *b)
{
	struct apple_sftl_snapshot *x = NULL, *y = NULL;
	struct apple_sftl_info i, j;
	u32 k, differ = 0;

	apple_sftl_get_info(a, &i);
	apple_sftl_get_info(b, &j);
	KUNIT_EXPECT_EQ(test, i.read_only, j.read_only);
	KUNIT_EXPECT_EQ(test, i.checkpoint_sequence, j.checkpoint_sequence);
	KUNIT_EXPECT_EQ(test, i.sequence, j.sequence);
	KUNIT_EXPECT_EQ(test, i.journal_sequence, j.journal_sequence);
	KUNIT_EXPECT_EQ(test, i.free_clean, j.free_clean);
	KUNIT_EXPECT_EQ(test, i.free_dirty, j.free_dirty);
	KUNIT_ASSERT_EQ(test, apple_sftl_snapshot(a, SZ_16M, &x), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_snapshot(b, SZ_16M, &y), 0);
	KUNIT_EXPECT_TRUE(test, apple_sftl_maps_equal(x, y));
	KUNIT_ASSERT_EQ(test, x->nr_opaque, y->nr_opaque);
	for (k = 0; k < x->nr_opaque; k++)
		if (memcmp(&x->opaque[k], &y->opaque[k], sizeof(x->opaque[k])))
			differ++;
	KUNIT_EXPECT_EQ(test, differ, 0U);
	apple_sftl_snapshot_free(x);
	apple_sftl_snapshot_free(y);
}

/*
 * With read_pages and erase_lanes the writer fills, saves and reclaims as
 * with single pages, and loads read their heads and scans in batches. A
 * load through batches equals a load page by page, also when rows come back
 * bad (read again singly) or whole commands fail (every page read singly).
 */
static void sftl_test_n42_batched_reads(struct kunit *test)
{
	struct t16_fixture *f = t16_n42_writer(test, N42_FILL_FIRST, N42_FILL_BLOCKS);
	struct apple_sftl *sftl = NULL, *single = NULL, *batched = NULL;
	struct apple_sftl_info info;
	u32 round, reads, batched_reads;
	u8 *data;

	KUNIT_ASSERT_NOT_NULL(test, f);
	data = kunit_kmalloc(test, 4 * 4096, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	f->ops.read_pages = t16_read_pages;
	f->ops.erase_lanes = t16_erase_lanes;
	KUNIT_ASSERT_EQ(test, t16_load_saving(f, &sftl), 0);
	KUNIT_EXPECT_GT(test, f->batches, 0U);
	for (round = 0; round < 16; round++)
		KUNIT_ASSERT_EQ(test, t16_write_round(sftl, data, round), 0);
	apple_sftl_get_info(sftl, &info);
	KUNIT_EXPECT_GE(test, info.saves, 1U);
	KUNIT_EXPECT_GT(test, info.reclaimed, 0U);
	KUNIT_EXPECT_GT(test, f->lane_erases, 0U);
	KUNIT_ASSERT_EQ(test, apple_sftl_seal(sftl), 0);
	t16_expect_round(test, sftl, data, 15, false);
	apple_sftl_free(sftl);

	/* The same media page by page, then in batches. */
	f->ops.read_pages = NULL;
	f->reads = 0;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &single), 0);
	reads = f->reads;
	f->ops.read_pages = t16_read_pages;
	f->reads = 0;
	f->batches = 0;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &batched), 0);
	batched_reads = f->reads;
	kunit_info(test, "load: %u single reads; batched: %u single reads and %u commands\n",
		   reads, batched_reads, f->batches);
	/* Only the VFL scan, in the SLC view, still reads page by page. */
	KUNIT_EXPECT_LT(test, batched_reads, reads / 2);
	t16_expect_same(test, single, batched);
	t16_expect_round(test, batched, data, 15, false);
	apple_sftl_free(batched);
	batched = NULL;

	f->bad_row = true;
	f->batch_rows = 0;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &batched), 0);
	t16_expect_same(test, single, batched);
	t16_expect_round(test, batched, data, 15, false);
	apple_sftl_free(batched);
	batched = NULL;

	f->bad_row = false;
	f->batch_fail = true;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &batched), 0);
	t16_expect_same(test, single, batched);
	t16_expect_round(test, batched, data, 15, false);
	apple_sftl_free(batched);
	apple_sftl_free(single);
}

static void sftl_test_64gb_8k_reuse_blank_dirty(struct kunit *test)
{
	struct s8k_fixture *f;
	struct apple_sftl *sftl = NULL;
	u8 *wbuf, *rbuf;

	f = s8k_fixture_init(test);
	wbuf = kunit_kmalloc(test, S8K_PAGE_SIZE, GFP_KERNEL);
	rbuf = kunit_kmalloc(test, 4096, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, wbuf);
	KUNIT_ASSERT_NOT_NULL(test, rbuf);
	/* Keep block 10 CLEAN_FREE (1) and mark block 11 blank DIRTY_FREE (9) with wear 5. */
	f->ctx[4].data[S8K_CAND_B * 8] = 9;
	put_unaligned_le16(5, f->ctx[4].data + S8K_CAND_B * 8 + 6);
	f->ops.erase_block = s8k_erase_block;

	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	memset(wbuf, 0xa5, 4096);
	memset(wbuf + 4096, 0x5a, 4096);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(sftl, 700, wbuf, 2), 0);
	/* Blank DIRTY_FREE block 11 must be erased & used, leaving CLEAN_FREE block 10 untouched. */
	KUNIT_EXPECT_EQ(test, f->erases, 1U);
	KUNIT_EXPECT_EQ(test, f->last_erased_block, S8K_CAND_B);
	KUNIT_EXPECT_NULL(test, f->written[0][0]);
	KUNIT_ASSERT_NOT_NULL(test, f->written[1][0]);
	apple_sftl_free(sftl);

	sftl = NULL;
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->provider, &sftl), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 700, rbuf), 0);
	KUNIT_EXPECT_EQ(test, rbuf[0], (u8)0xa5);
	KUNIT_ASSERT_EQ(test, apple_sftl_read(sftl, 701, rbuf), 0);
	KUNIT_EXPECT_EQ(test, rbuf[0], (u8)0x5a);
	apple_sftl_free(sftl);
}

static struct kunit_case apple_sftl_cases[] = {
	KUNIT_CASE(sftl_test_rotate_mounted),
	KUNIT_CASE(sftl_test_vfl_rotation_cuts),
	KUNIT_CASE(sftl_test_vfl_rejects_ambiguous_tables),
	KUNIT_CASE(sftl_test_native_blank_ownership),
	KUNIT_CASE(sftl_test_native_retired_ownership),
	KUNIT_CASE(sftl_test_native_retired_finish_failure),
	KUNIT_CASE(sftl_test_gc_native_publication),
	KUNIT_CASE(sftl_test_live_refs_checkpoint_adoption),
	KUNIT_CASE(sftl_test_gc_native_finish_failure),
	KUNIT_CASE(sftl_test_gc_native_spare_reuse),
	KUNIT_CASE(sftl_test_gc_through_block_device),
	KUNIT_CASE(sftl_test_block_requires_erase_and_policy),
	KUNIT_CASE(sftl_test_block_fence_table_update),
	KUNIT_CASE(sftl_test_block_scattered_view),
	KUNIT_CASE(sftl_test_block_fence_keeps_ios),
	KUNIT_CASE(sftl_test_block_session_end),
	KUNIT_CASE(sftl_test_gc_native_event_stats),
	KUNIT_CASE(sftl_test_gc_native_stats_failure),
	KUNIT_CASE(sftl_test_gc_native_reservations),
	KUNIT_CASE(sftl_test_gc_native_wear_limit),
	KUNIT_CASE(sftl_test_gc_native_prefix_cuts),
	KUNIT_CASE(sftl_test_gc_native_policy_refuses),
	KUNIT_CASE(sftl_test_gc_retries_reservation),
	KUNIT_CASE(sftl_test_gc_preserves_last_sequences),
	KUNIT_CASE(sftl_test_gc_relocates_on_write),
	KUNIT_CASE(sftl_test_gc_relocation_stops_before_erase),
	KUNIT_CASE(sftl_test_gc_preserves_last_blank_capacity),
	KUNIT_CASE(sftl_test_gc_reuses_obsolete_block),
	KUNIT_CASE(sftl_test_gc_short_native_footer),
	KUNIT_CASE(sftl_test_gc_preserves_protected_blocks),
	KUNIT_CASE(sftl_test_gc_erase_failure),
	KUNIT_CASE(sftl_test_append_replay_open),
	KUNIT_CASE(sftl_test_append_replay_closed),
	KUNIT_CASE(sftl_test_seal_partial_block),
	KUNIT_CASE(sftl_test_seal_program_failures),
	KUNIT_CASE(sftl_test_seal_torn_footer_stops_writer),
	KUNIT_CASE(sftl_test_seal_sequence_limit),
	KUNIT_CASE(sftl_test_trim_replay_overwrite_and_pinning),
	KUNIT_CASE(sftl_test_trim_program_outcomes),
	KUNIT_CASE(sftl_test_trim_pin_expires_at_checkpoint),
	KUNIT_CASE(sftl_test_append_replay_full_lanes),
	KUNIT_CASE(sftl_test_append_failure_gives_up_block),
	KUNIT_CASE(sftl_test_append_failure_moves_live_pages),
	KUNIT_CASE(sftl_test_append_failures_exhaust_blocks),
	KUNIT_CASE(sftl_test_append_uncertain_program_replays),
	KUNIT_CASE(sftl_test_fault_ladder),
	KUNIT_CASE(sftl_test_append_interrupted_footer_replays),
	KUNIT_CASE(sftl_test_append_torn_metadata),
	KUNIT_CASE(sftl_test_torn_page_at_load),
	KUNIT_CASE(sftl_test_checkpointed_open_copies),
	KUNIT_CASE(sftl_test_torn_page_not_last),
	KUNIT_CASE(sftl_test_hidden_tail_on_64gb),
	KUNIT_CASE(sftl_test_trim_flag1_on_64gb),
	KUNIT_CASE(sftl_test_closed_trim_flag1_on_64gb),
	KUNIT_CASE(sftl_test_append_scans_entire_candidate),
	KUNIT_CASE(sftl_test_append_reserves_vfl_members),
	KUNIT_CASE(sftl_test_append_closes_at_sequence_limit),
	KUNIT_CASE(sftl_test_append_no_space_keeps_reads),
	KUNIT_CASE(sftl_test_append_refuses_sequence_floor_gap),
	KUNIT_CASE(sftl_test_append_rejects_invalid_window),
	KUNIT_CASE(sftl_test_complete_medium),
	KUNIT_CASE(sftl_test_checkpoint_cold_roundtrip),
	KUNIT_CASE(sftl_test_context_power_cuts),
	KUNIT_CASE(sftl_test_context_stage_failures),
	KUNIT_CASE(sftl_test_checkpoint_stage_protects_tail),
	KUNIT_CASE(sftl_test_context_pins_fallback_blocks),
	KUNIT_CASE(sftl_test_context_torn_append_replay),
	KUNIT_CASE(sftl_test_reject_corrupt_generation),
	KUNIT_CASE(sftl_test_unlisted_context_fragments),
	KUNIT_CASE(sftl_test_scan_after_open_lane_hole),
	KUNIT_CASE(sftl_test_runtime_failure_stops_reads),
	KUNIT_CASE(sftl_test_reject_incomplete_or_ambiguous),
	KUNIT_CASE(sftl_test_refresh_page),
	KUNIT_CASE(sftl_test_trim_then_overwrite),
	KUNIT_CASE(sftl_test_live_refs_release_after_publish),
	KUNIT_CASE(sftl_test_live_refs_keep_partially_mapped_block),
	KUNIT_CASE(sftl_test_live_refs_replay_equivalence),
	KUNIT_CASE(sftl_test_preserve_footer_allocation_floor),
	KUNIT_CASE(sftl_test_reject_other_geometry),
	KUNIT_CASE(sftl_test_reject_inactive_lane_gap),
	KUNIT_CASE(sftl_test_16gb_medium),
	KUNIT_CASE(sftl_test_16gb_second_bootstrap),
	KUNIT_CASE(sftl_test_16gb_context_rules),
	KUNIT_CASE(sftl_test_16gb_native_summary),
	KUNIT_CASE(sftl_test_16gb_context_remnant),
	KUNIT_CASE(sftl_test_16gb_reused_context_block),
	KUNIT_CASE(sftl_test_16gb_moved_context_spare),
	KUNIT_CASE(sftl_test_16gb_moved_after_checkpoint),
	KUNIT_CASE(sftl_test_16gb_moved_straddle),
	KUNIT_CASE(sftl_test_16gb_trim_flag1),
	KUNIT_CASE(sftl_test_16gb_closed_trim_flag1),
	KUNIT_CASE(sftl_test_16gb_hidden_tail),
	KUNIT_CASE(sftl_test_64gb_8k_load_and_write),
	KUNIT_CASE(sftl_test_64gb_8k_close_and_reload),
	KUNIT_CASE(sftl_test_64gb_8k_seal_partial_block),
	KUNIT_CASE(sftl_test_64gb_8k_trim_replay),
	KUNIT_CASE(sftl_test_64gb_8k_trim_program_outcomes),
	KUNIT_CASE(sftl_test_64gb_8k_program_failure_evacuate),
	KUNIT_CASE(sftl_test_live_refs_8k_map),
	KUNIT_CASE(sftl_test_n42_repeated_sequence),
	KUNIT_CASE(sftl_test_n42_write_close_reload),
	KUNIT_CASE(sftl_test_n42_blank_vfl_bank),
	KUNIT_CASE(sftl_test_n42_reuse_blank_dirty),
	KUNIT_CASE(sftl_test_n42_reuse_dirty_not_blank),
	KUNIT_CASE(sftl_test_n42_check_save),
	KUNIT_CASE(sftl_test_n42_checkpoint_reload),
	KUNIT_CASE(sftl_test_n42_two_site_base),
	KUNIT_CASE(sftl_test_n42_two_site_policy),
	KUNIT_CASE(sftl_test_n42_checkpoint_torn),
	KUNIT_CASE_SLOW(sftl_test_n42_checkpoint_fill),
	KUNIT_CASE_SLOW(sftl_test_n42_checkpoint_targeted),
	KUNIT_CASE(sftl_test_n42_checkpoint_disturbed),
	KUNIT_CASE_SLOW(sftl_test_n42_batched_reads),
	KUNIT_CASE_SLOW(sftl_test_n42_gc_fragmented),
	KUNIT_CASE_SLOW(sftl_test_n42_gc_cut_copy),
	KUNIT_CASE_SLOW(sftl_test_n42_gc_cut_save),
	KUNIT_CASE_SLOW(sftl_test_n42_trim_fill),
	KUNIT_CASE(sftl_test_64gb_8k_reuse_blank_dirty),
	KUNIT_CASE(sftl_test_n42_sandisk_read_only),
	KUNIT_CASE(sftl_test_n42_sandisk_p105_writer),
	KUNIT_CASE(sftl_test_n42_sandisk_refresh),
	{}
};

static struct kunit_suite apple_sftl_suite = {
	.name = "apple-sftl",
	.test_cases = apple_sftl_cases,
};

kunit_test_suite(apple_sftl_suite);

MODULE_LICENSE("GPL");
