// SPDX-License-Identifier: GPL-2.0-only
/*
 * LwVM partitions stored in pieces.
 *
 * block/partitions/lwvm.c adds each LwVM partition whose chunks are stored in
 * order and back to back as an ordinary partition, and skips the others.
 * This decoder reads the same header with the same checks and keeps, for
 * every partition, the map from partition chunk to disk chunk. From it the
 * SFTL block frontend serves a read-only view disk whose header lists only
 * the scattered partitions, each in order and back to back, so that the
 * partition parser adds them as it adds the others.
 *
 * A map entry is the partition index in the top four bits and the partition
 * chunk in the low twelve; owner 0xf is the header chunk or a free chunk.
 */
#include <linux/bitops.h>
#include <linux/crc32.h>
#include <linux/ctype.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/math64.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "apple-sftl-lwvm.h"

#define LWVM_MEDIA_OFFSET	0x20
#define LWVM_COUNT_OFFSET	0x28
#define LWVM_CRC_OFFSET		0x2c
#define LWVM_PARTS_OFFSET	0x200
#define LWVM_PART_BYTES		0x80
#define LWVM_MAP_OFFSET		0x800
#define LWVM_CHUNK_FREE		0xf
#define LWVM_NAME_CHARS		36

/* 6a9088cf-8afd-630a-e351-e24887e0b98b, the CRC-protected variant. */
static const u8 lwvm_signature[16] = {
	0x6a, 0x90, 0x88, 0xcf, 0x8a, 0xfd, 0x63, 0x0a,
	0xe3, 0x51, 0xe2, 0x48, 0x87, 0xe0, 0xb9, 0x8b,
};

/* The chunk is the smallest power of two that splits the disk in 1024. */
unsigned int apple_sftl_lwvm_chunk_shift(u64 media_bytes)
{
	if (media_bytes < 2ULL * APPLE_SFTL_LWVM_HEADER_BYTES * APPLE_SFTL_LWVM_CHUNKS)
		return 0;
	return fls64(DIV_ROUND_UP_ULL(media_bytes, APPLE_SFTL_LWVM_CHUNKS) - 1);
}
EXPORT_SYMBOL_GPL(apple_sftl_lwvm_chunk_shift);

/* The CRC of the header with its CRC field read as zero. */
static u32 lwvm_crc(const u8 *header)
{
	static const u8 zero[4];
	u32 crc;

	crc = crc32_le(~0, header, LWVM_CRC_OFFSET);
	crc = crc32_le(crc, zero, sizeof(zero));
	crc = crc32_le(crc, header + LWVM_CRC_OFFSET + 4,
		       APPLE_SFTL_LWVM_HEADER_BYTES - LWVM_CRC_OFFSET - 4);
	return ~crc;
}

static bool lwvm_crc_ok(const u8 *header)
{
	return lwvm_crc(header) == get_unaligned_le32(header + LWVM_CRC_OFFSET);
}

static void lwvm_part(const u8 *entry, unsigned int shift, struct apple_sftl_lwvm_part *part)
{
	unsigned int i;

	memcpy(part->guid, entry + 16, sizeof(part->guid));
	part->begin = get_unaligned_le64(entry + 32);
	part->end = get_unaligned_le64(entry + 40);
	part->attributes = get_unaligned_le64(entry + 48);
	for (i = 0; i < LWVM_NAME_CHARS; i++) {
		u16 c = get_unaligned_le16(entry + 56 + 2 * i);

		if (!c)
			break;
		part->name[i] = c < 0x80 && isprint(c) ? c : '!';
	}
	part->name[i] = 0;
	part->chunk_shift = shift;
	memset(part->chunk, 0xff, sizeof(part->chunk));
	/* block/partitions/lwvm.c ignores these entries without a word. */
	if (part->end <= part->begin || (part->begin | part->end) & 511) {
		part->error = -EINVAL;
		return;
	}
	if (part->end - part->begin > (u64)APPLE_SFTL_LWVM_CHUNKS << shift) {
		part->error = -EFBIG;
		return;
	}
	part->nr_chunks = DIV_ROUND_UP_ULL(part->end - part->begin, 1ULL << shift);
}

/*
 * Returns -ENOENT without an LwVM signature, -EBADMSG for a header that fails
 * its CRC, size or count check (try the copy), and -EINVAL for a map that
 * block/partitions/lwvm.c rejects as a whole.
 */
int apple_sftl_lwvm_decode(const u8 *header, u64 media_bytes, struct apple_sftl_lwvm *lwvm)
{
	unsigned int shift = apple_sftl_lwvm_chunk_shift(media_bytes);
	unsigned int i, k;
	u32 count;

	if (!shift || memcmp(header, lwvm_signature, sizeof(lwvm_signature)))
		return -ENOENT;
	count = get_unaligned_le32(header + LWVM_COUNT_OFFSET);
	if (!lwvm_crc_ok(header) ||
	    get_unaligned_le64(header + LWVM_MEDIA_OFFSET) != media_bytes ||
	    count < 1 || count > APPLE_SFTL_LWVM_MAX_PARTS)
		return -EBADMSG;

	memset(lwvm, 0, sizeof(*lwvm));
	lwvm->media_bytes = media_bytes;
	lwvm->chunk_shift = shift;
	lwvm->chunks = media_bytes >> shift;
	lwvm->nr_parts = count;
	for (i = 0; i < count; i++)
		lwvm_part(header + LWVM_PARTS_OFFSET + i * LWVM_PART_BYTES, shift,
			  &lwvm->parts[i]);

	for (k = 0; k < APPLE_SFTL_LWVM_CHUNKS; k++) {
		u16 entry = get_unaligned_le16(header + LWVM_MAP_OFFSET + 2 * k);
		unsigned int owner = entry >> 12, index = entry & 0xfff;
		struct apple_sftl_lwvm_part *part;

		if (owner == LWVM_CHUNK_FREE)
			continue;
		if (!k || k >= lwvm->chunks || owner >= count)
			return -EINVAL;
		part = &lwvm->parts[owner];
		part->mapped++;
		if (part->error)
			continue;
		if (index >= part->nr_chunks)
			part->error = -ERANGE;
		else if (part->chunk[index] != APPLE_SFTL_LWVM_NO_CHUNK)
			part->error = -EEXIST;
		else
			part->chunk[index] = k;
	}

	for (i = 0; i < count; i++) {
		struct apple_sftl_lwvm_part *part = &lwvm->parts[i];
		bool in_order = true;

		if (part->error)
			continue;
		for (k = 0; k < part->nr_chunks; k++) {
			if (part->chunk[k] == APPLE_SFTL_LWVM_NO_CHUNK) {
				part->error = -ENODATA;
				break;
			}
			if (part->chunk[k] != part->chunk[0] + k)
				in_order = false;
		}
		part->pieced = !part->error && !in_order;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(apple_sftl_lwvm_decode);

/* Partition byte offset to disk byte offset, through the chunk map. */
int apple_sftl_lwvm_map(const struct apple_sftl_lwvm_part *part, u64 offset, u64 *disk_offset)
{
	u64 mask = (1ULL << part->chunk_shift) - 1;

	if (part->error || offset >= part->end - part->begin)
		return -ERANGE;
	*disk_offset = ((u64)part->chunk[offset >> part->chunk_shift] << part->chunk_shift) |
		       (offset & mask);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_sftl_lwvm_map);

/*
 * Build the view of the pieced partitions from a header that
 * apple_sftl_lwvm_decode() accepted into lwvm. Every other entry is
 * cleared, so the partition parser skips it without a word and no
 * partition is added twice. Returns the number of partitions listed; the
 * view is only needed when that is not zero.
 */
u32 apple_sftl_lwvm_view(const u8 *header, const struct apple_sftl_lwvm *lwvm,
			 struct apple_sftl_lwvm_view *view)
{
	u8 *h = view->header;
	unsigned int i, k, next = 1;

	memcpy(h, header, APPLE_SFTL_LWVM_HEADER_BYTES);
	memset(view->chunk, 0xff, sizeof(view->chunk));
	view->media_bytes = lwvm->media_bytes;
	view->chunk_shift = lwvm->chunk_shift;
	view->nr_parts = 0;
	for (k = 1; k < APPLE_SFTL_LWVM_CHUNKS; k++)
		put_unaligned_le16(LWVM_CHUNK_FREE << 12, h + LWVM_MAP_OFFSET + 2 * k);

	/* Each disk chunk has one owner, so the partitions fit after chunk 0. */
	for (i = 0; i < lwvm->nr_parts; i++) {
		const struct apple_sftl_lwvm_part *part = &lwvm->parts[i];

		if (!part->pieced) {
			memset(h + LWVM_PARTS_OFFSET + i * LWVM_PART_BYTES, 0, LWVM_PART_BYTES);
			continue;
		}
		for (k = 0; k < part->nr_chunks; k++, next++) {
			put_unaligned_le16(i << 12 | k, h + LWVM_MAP_OFFSET + 2 * next);
			view->chunk[next] = part->chunk[k];
		}
		view->nr_parts++;
	}
	put_unaligned_le32(lwvm_crc(h), h + LWVM_CRC_OFFSET);
	return view->nr_parts;
}
EXPORT_SYMBOL_GPL(apple_sftl_lwvm_view);

/* What a view byte offset holds, and where on the disk if it is stored. */
enum apple_sftl_lwvm_page apple_sftl_lwvm_view_map(const struct apple_sftl_lwvm_view *view,
						   u64 offset, u64 *disk_offset)
{
	u64 mask = (1ULL << view->chunk_shift) - 1;
	u16 chunk;

	if (offset < APPLE_SFTL_LWVM_HEADER_BYTES)
		return APPLE_SFTL_LWVM_PAGE_HEADER;
	if (offset >= view->media_bytes)
		return APPLE_SFTL_LWVM_PAGE_ZERO;
	chunk = view->chunk[offset >> view->chunk_shift];
	if (chunk == APPLE_SFTL_LWVM_NO_CHUNK)
		return APPLE_SFTL_LWVM_PAGE_ZERO;
	*disk_offset = ((u64)chunk << view->chunk_shift) | (offset & mask);
	return APPLE_SFTL_LWVM_PAGE_DISK;
}
EXPORT_SYMBOL_GPL(apple_sftl_lwvm_view_map);

/* 0fc63daf-8483-4772-8e79-3d69d8477de4 (Linux filesystem data), LwVM network byte order. */
static const u8 lwvm_type_linux[16] = {
	0x0f, 0xc6, 0x3d, 0xaf, 0x84, 0x83, 0x47, 0x72,
	0x8e, 0x79, 0x3d, 0x69, 0xd8, 0x47, 0x7d, 0xe4,
};

/* bc13c2ff-59e6-4262-a352-b275fd6f7172 (XBOOTLDR), LwVM network byte order. */
static const u8 lwvm_type_xbootldr[16] = {
	0xbc, 0x13, 0xc2, 0xff, 0x59, 0xe6, 0x42, 0x62,
	0xa3, 0x52, 0xb2, 0x75, 0xfd, 0x6f, 0x71, 0x72,
};

#define LWVM_ID_OFFSET		0x10
#define LWVM_SENTINEL_HEAD	0xf000U
#define LWVM_SENTINEL_FREE	0xf111U
#define LWVM_SENTINEL_PAST	0xf3ffU

static bool lwvm_writable_type(const u8 *type_guid)
{
	return !memcmp(type_guid, lwvm_type_linux, sizeof(lwvm_type_linux)) ||
	       !memcmp(type_guid, lwvm_type_xbootldr, sizeof(lwvm_type_xbootldr));
}

int apple_sftl_lwvm_build_fence(const u8 *primary, const u8 *backup,
				u64 media_bytes, struct apple_sftl_lwvm_fence *fence)
{
	struct apple_sftl_lwvm *lwvm;
	u32 i, j, k;
	int ret;

	if (!primary || !backup || !fence)
		return -EINVAL;
	memset(fence, 0, sizeof(*fence));
	if (memcmp(primary, backup, APPLE_SFTL_LWVM_HEADER_BYTES))
		return -EUCLEAN;
	lwvm = kzalloc(sizeof(*lwvm), GFP_KERNEL);
	if (!lwvm)
		return -ENOMEM;
	ret = apple_sftl_lwvm_decode(primary, media_bytes, lwvm);
	if (ret)
		goto out;
	if (!memchr_inv(primary + LWVM_ID_OFFSET, 0, 16)) {
		ret = -EINVAL;
		goto out;
	}
	for (i = 0; i < lwvm->nr_parts; i++) {
		const struct apple_sftl_lwvm_part *p = &lwvm->parts[i];
		const u8 *e = primary + LWVM_PARTS_OFFSET + i * LWVM_PART_BYTES;

		if (p->error || p->mapped != p->nr_chunks ||
		    !memchr_inv(e, 0, 16) || !memchr_inv(p->guid, 0, 16) ||
		    p->begin < APPLE_SFTL_LWVM_HEADER_BYTES ||
		    (p->begin | p->end) & (APPLE_SFTL_LWVM_HEADER_BYTES - 1) ||
		    p->end > media_bytes) {
			ret = -EINVAL;
			goto out;
		}
		for (j = 0; j < i; j++) {
			if (!memcmp(p->guid, lwvm->parts[j].guid, 16) ||
			    (p->begin < lwvm->parts[j].end && p->end > lwvm->parts[j].begin)) {
				ret = -EINVAL;
				goto out;
			}
		}
	}
	for (k = 0; k < APPLE_SFTL_LWVM_CHUNKS; k++) {
		u16 w = get_unaligned_le16(primary + LWVM_MAP_OFFSET + 2 * k);

		if (w >> 12 != LWVM_CHUNK_FREE)
			continue;
		if (!k ? w != LWVM_SENTINEL_HEAD :
		    k < lwvm->chunks ? w != LWVM_SENTINEL_FREE : w != LWVM_SENTINEL_PAST) {
			ret = -EINVAL;
			goto out;
		}
	}
	fence->chunk_shift = lwvm->chunk_shift;
	fence->chunks = lwvm->chunks;
	for (i = 0; i < lwvm->nr_parts; i++) {
		const struct apple_sftl_lwvm_part *p = &lwvm->parts[i];
		const u8 *e = primary + LWVM_PARTS_OFFSET + i * LWVM_PART_BYTES;
		u64 bytes = p->end - p->begin;
		u64 first_page, nr_pages;

		/* Only contiguous Linux/XBOOTLDR partitions are writable on applesftlN. */
		if (p->pieced || !lwvm_writable_type(e))
			continue;
		first_page = (u64)p->chunk[0] << (lwvm->chunk_shift - 12);
		nr_pages = bytes >> 12;
		if (!nr_pages || first_page > U32_MAX || nr_pages > U32_MAX ||
		    nr_pages - 1 > U32_MAX - first_page ||
		    fence->nr_extents == ARRAY_SIZE(fence->extent)) {
			ret = -EOVERFLOW;
			goto out;
		}
		fence->extent[fence->nr_extents].first_page = first_page;
		fence->extent[fence->nr_extents].nr_pages = nr_pages;
		fence->nr_extents++;
		fence->writable_count += p->nr_chunks;
	}
	ret = 0;
out:
	kfree(lwvm);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_lwvm_build_fence);

bool apple_sftl_lwvm_lba_writable(const struct apple_sftl_lwvm_fence *fence,
				  u32 logical_page)
{
	return apple_sftl_lwvm_range_writable(fence, logical_page, 1);
}
EXPORT_SYMBOL_GPL(apple_sftl_lwvm_lba_writable);

bool apple_sftl_lwvm_range_writable(const struct apple_sftl_lwvm_fence *fence,
				    u32 logical_page, u32 pages)
{
	u64 end;
	u32 i;

	if (!fence || !fence->chunk_shift || !pages ||
	    pages - 1 > U32_MAX - logical_page)
		return false;
	end = (u64)logical_page + pages;
	for (i = 0; i < fence->nr_extents; i++) {
		u64 first = fence->extent[i].first_page;
		u64 limit = first + fence->extent[i].nr_pages;

		if (logical_page >= first && end <= limit)
			return true;
	}
	return false;
}
EXPORT_SYMBOL_GPL(apple_sftl_lwvm_range_writable);

bool apple_sftl_lwvm_header_sound(const u8 *header, u64 media_bytes)
{
	u32 count;

	if (!header || !apple_sftl_lwvm_chunk_shift(media_bytes) ||
	    memcmp(header, lwvm_signature, sizeof(lwvm_signature)))
		return false;
	count = get_unaligned_le32(header + LWVM_COUNT_OFFSET);
	return lwvm_crc_ok(header) &&
	       get_unaligned_le64(header + LWVM_MEDIA_OFFSET) == media_bytes &&
	       count >= 1 && count <= APPLE_SFTL_LWVM_MAX_PARTS;
}
EXPORT_SYMBOL_GPL(apple_sftl_lwvm_header_sound);

int apple_sftl_lwvm_foreign_chunks(const u8 *header, u64 media_bytes,
				   unsigned long *foreign)
{
	u32 count, k;

	if (!foreign || !apple_sftl_lwvm_header_sound(header, media_bytes))
		return -EBADMSG;
	count = get_unaligned_le32(header + LWVM_COUNT_OFFSET);
	/* Chunk 0 holds both header pages and belongs to no partition. */
	for (k = 1; k < APPLE_SFTL_LWVM_CHUNKS; k++) {
		u16 w = get_unaligned_le16(header + LWVM_MAP_OFFSET + 2 * k);
		u32 owner = w >> 12;

		if (owner == LWVM_CHUNK_FREE)
			continue;
		/* An owner the table does not list protects its chunk too. */
		if (owner >= count ||
		    !lwvm_writable_type(header + LWVM_PARTS_OFFSET +
					owner * LWVM_PART_BYTES))
			__set_bit(k, foreign);
	}
	return 0;
}
EXPORT_SYMBOL_GPL(apple_sftl_lwvm_foreign_chunks);

bool apple_sftl_lwvm_fence_spares(const struct apple_sftl_lwvm_fence *fence,
				  const unsigned long *foreign)
{
	u32 i;

	if (!fence || !foreign || fence->chunk_shift <= 12)
		return false;
	for (i = 0; i < fence->nr_extents; i++) {
		unsigned int shift = fence->chunk_shift - 12;
		u64 first = fence->extent[i].first_page >> shift;
		u64 last = ((u64)fence->extent[i].first_page +
			    fence->extent[i].nr_pages - 1) >> shift;

		if (last >= APPLE_SFTL_LWVM_CHUNKS ||
		    find_next_bit(foreign, APPLE_SFTL_LWVM_CHUNKS, first) <= last)
			return false;
	}
	return true;
}
EXPORT_SYMBOL_GPL(apple_sftl_lwvm_fence_spares);
