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

#endif
