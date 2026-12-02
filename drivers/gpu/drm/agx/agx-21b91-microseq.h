/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef AGX_21B91_MICROSEQ_H
#define AGX_21B91_MICROSEQ_H

#ifdef AGX_ABI_HOST_TEST
#include <stddef.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#else
#include <linux/types.h>
#endif

#define AGX21_CP_MICROSEQ_NORMAL_SIZE 304
#define AGX21_CP_MICROSEQ_BARRIER_SIZE 344

/* Byte writer for the type-3 WorkCommandCP path of 21B91 0x846c394.
 * Every dynamic value must come from the caller's independently verified
 * native producer. Values named *_va are GPU VAs, not CPU pointers.
 * This does not translate addresses, compute native context state, align
 * the microsequence, set command+496/+504, or submit a command.
 */
struct agx21_cp_microseq_args {
    u64 command_va;             /* vtable +520(a4): P */
    u64 state_va;               /* vtable +520(v10[77]): S */
    u64 token_va;               /* vtable +520(a1[18]): T */
    u64 descriptor_aux_va;      /* vtable +520(*(D+312)): U */
    u64 command_qword_4;       /* *(u64 *)(C+4), unaligned */
    u64 command_qword_640;     /* *(u64 *)(C+640) */
    u64 command_qword_0x2b8;   /* controls type-25 conditional pointer */
    u64 command_qword_0x2c0;   /* controls type-25 conditional pointer */
    u32 command_word_16;
    u32 command_word_656;
    u32 command_word_664;
    u32 command_word_648;
    u32 descriptor_word_1148;
    u32 descriptor_indirect_word_320_8;
    u32 descriptor_has_word_1104; /* exact Boolean (0 or 1) */
    u32 descriptor_vtable_280_result;
    u32 barrier_enabled;       /* exact native predicate result, 0 or 1 */
    u32 barrier_payload;       /* *(u32 *)(D+980), used iff enabled */
};

/* Returns 0 and sets *written to 304 or 344; -1 leaves all outputs intact.
 * Two type-25 trailing u32 slots are deliberately never written. The caller
 * owns their pre-existing bytes, just as the native helper does.
 */
int agx21_write_cp_microseq(u8 *dst, size_t size,
                            const struct agx21_cp_microseq_args *args,
                            size_t *written);

/* Stage a complete, 64-byte-rounded stream and bind WorkCommandCP +0x1f0/0x1f8.
 * The caller must have mapped stream_va into the firmware address space and
 * populated all dynamic args from native producers. No queue is published.
 */
int agx21_stage_cp_microseq(u8 *command, size_t command_size,
                            u8 *stream, size_t stream_size, u64 stream_va,
                            const struct agx21_cp_microseq_args *args,
                            size_t *padded_size);
#endif
