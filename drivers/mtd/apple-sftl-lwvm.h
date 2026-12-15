/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_SFTL_LWVM_H
#define _APPLE_SFTL_LWVM_H

#include <linux/types.h>

#define APPLE_SFTL_LWVM_HEADER_BYTES 4096U
#define APPLE_SFTL_LWVM_CHUNKS 1024U
#define APPLE_SFTL_LWVM_MAX_PARTS 8U
#define APPLE_SFTL_LWVM_NO_CHUNK 0xffffU

/*
 * One LwVM partition. chunk[] maps each partition chunk to the disk chunk
 * that stores it. error is 0 when every chunk is mapped exactly once, else
 * why the map cannot serve the partition. pieced marks a valid partition
 * that block/partitions/lwvm.c skips because it is not stored in order and
 * back to back.
 */
struct apple_sftl_lwvm_part {
	u64 begin;
	u64 end;
	u64 attributes;
	u8 guid[16];
	char name[37];
	u8 chunk_shift;
	bool pieced;
	int error;
	u32 nr_chunks;	/* chunks the size needs, the last one can be partial */
	u32 mapped;	/* map entries that name this partition */
	u16 chunk[APPLE_SFTL_LWVM_CHUNKS];
};

struct apple_sftl_lwvm {
	u64 media_bytes;
	u32 chunks;	/* whole chunks on the disk */
	u32 nr_parts;
	u8 chunk_shift;
	struct apple_sftl_lwvm_part parts[APPLE_SFTL_LWVM_MAX_PARTS];
};

unsigned int apple_sftl_lwvm_chunk_shift(u64 media_bytes);
int apple_sftl_lwvm_decode(const u8 *header, u64 media_bytes, struct apple_sftl_lwvm *lwvm);
int apple_sftl_lwvm_map(const struct apple_sftl_lwvm_part *part, u64 offset, u64 *disk_offset);

/*
 * A disk of the medium's size that lists only the pieced partitions, each
 * stored in order and back to back from chunk 1, so that the partition
 * parser adds them with their LwVM number, PARTUUID and name. header is
 * its first page; chunk[] maps each of its chunks to the disk chunk that
 * stores it, and the rest of it reads as zeroes.
 */
struct apple_sftl_lwvm_view {
	u64 media_bytes;
	u8 chunk_shift;
	u32 nr_parts;	/* pieced partitions it lists */
	u16 chunk[APPLE_SFTL_LWVM_CHUNKS];
	u8 header[APPLE_SFTL_LWVM_HEADER_BYTES];
};

enum apple_sftl_lwvm_page {
	APPLE_SFTL_LWVM_PAGE_DISK,	/* *disk_offset on the disk */
	APPLE_SFTL_LWVM_PAGE_HEADER,	/* the view's own header */
	APPLE_SFTL_LWVM_PAGE_ZERO,	/* no data */
};

u32 apple_sftl_lwvm_view(const u8 *header, const struct apple_sftl_lwvm *lwvm,
			 struct apple_sftl_lwvm_view *view);
enum apple_sftl_lwvm_page apple_sftl_lwvm_view_map(const struct apple_sftl_lwvm_view *view,
						   u64 offset, u64 *disk_offset);

/*
 * Write allowlist derived from a verified primary/backup LwVM header pair:
 * the 4 KiB pages of every Linux or XBOOTLDR partition, in one piece or
 * scattered over the disk. owner[] gives each disk chunk the partition
 * that owns it (1 + its index in part[]), 0 for a chunk that is iOS's,
 * free or the header chunk. Partial-chunk padding past a partition's end,
 * HFS+ partitions and unowned chunks stay read-only. The two header pages
 * are not part of it: the block frontend admits them on their own, so that
 * an install system can write the table, and builds the allowlist again
 * from what it then reads.
 */
struct apple_sftl_lwvm_fence {
	u8 chunk_shift;
	u8 nr_parts;
	u32 chunks;
	u32 writable_count;	/* chunks Linux partitions own */
	struct {
		u16 last_chunk;	/* the disk chunk of its last partition chunk */
		u32 last_pages;	/* the pages of that chunk inside the partition */
	} part[APPLE_SFTL_LWVM_MAX_PARTS];
	u8 owner[APPLE_SFTL_LWVM_CHUNKS];
};

int apple_sftl_lwvm_build_fence(const u8 *primary, const u8 *backup,
				u64 media_bytes, struct apple_sftl_lwvm_fence *fence);
bool apple_sftl_lwvm_lba_writable(const struct apple_sftl_lwvm_fence *fence,
				  u32 logical_page);
bool apple_sftl_lwvm_range_writable(const struct apple_sftl_lwvm_fence *fence,
				    u32 logical_page, u32 pages);

/*
 * A page that may be written as an LwVM header of this medium: the
 * signature, the checksum, the medium's size and a partition count the
 * readers accept.
 */
bool apple_sftl_lwvm_header_sound(const u8 *header, u64 media_bytes);

/*
 * Set in @foreign (APPLE_SFTL_LWVM_CHUNKS bits) every disk chunk that
 * @header's map gives to a partition that is not a Linux or XBOOTLDR one:
 * iOS's partitions. Bits already set stay set. Returns -EBADMSG and marks
 * nothing when the header is not sound.
 */
int apple_sftl_lwvm_foreign_chunks(const u8 *header, u64 media_bytes,
				   unsigned long *foreign);

/*
 * The disk pages behind view pages: from @view_page on, how many of the
 * next @pages lie back to back on the disk, from *@disk_page. 0 when
 * @view_page holds no stored data (the view's header, or nothing): such a
 * page is never written.
 */
u32 apple_sftl_lwvm_view_run(const struct apple_sftl_lwvm_view *view, u32 view_page,
			     u32 pages, u32 *disk_page);

/* True when @fence lets no page of a chunk in @foreign be written. */
bool apple_sftl_lwvm_fence_spares(const struct apple_sftl_lwvm_fence *fence,
				  const unsigned long *foreign);

#endif
