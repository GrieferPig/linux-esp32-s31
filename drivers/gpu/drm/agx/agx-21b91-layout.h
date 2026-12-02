/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/* Partial, offline-tested G11/21B91 adapter; not a complete init builder. */
#ifndef AGX_21B91_LAYOUT_H
#define AGX_21B91_LAYOUT_H
#ifdef AGX_ABI_HOST_TEST
#include <stddef.h>
#include <stdint.h>
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
#else
#include <linux/types.h>
#endif

#define AGX21_INIT_SIZE 0xc0
#define AGX21_MMU_SIZE 0x64
#define AGX21_MEMDESC_SIZE 0x18
#define AGX21_CONTEXT_REGION_MIN 0x80c
#define AGX21_CHANNEL_SIZE 0x20
#define AGX21_INPUT_CHANNEL_BASE 0x18
#define AGX21_RUN_RECORD_SIZE 0x18
#define AGX21_CONTROL_RECORD_SIZE 0x30
#define AGX21_CONTROL_NOOP_TYPE 0x1b
#define AGX21_EVENT_RECORD_SIZE 0x38
/* BadApple-style control kick, but J171 has its own 0x30-byte record ABI.
 * This only tests the firmware control ring; it does not submit work. */
int agx21_write_control_kick(u8 *dst, size_t size, u64 token);
#define AGX21_STAMP_SIZE 0x20
#define AGX21_FINALIZE_COMPUTE_SIZE 0x4c
#define AGX21_REGION_B_SIZE 0x490
#define AGX21_REGION_C_SIZE 0xe28
#define AGX21_STARTUP_SIZE 0x20
#define AGX21_AUX_SIZE 0x65c0
#define AGX21_POWER_REQUESTS_SIZE 0x1e8
#define AGX21_HWDATA_SIZE 0x1858
#define AGX21_MAX_PSTATES 16
#define AGX21_VOLTAGE_COLUMNS 8

/* Native T8020 16 KiB format only; does not allocate page tables. */
int agx21_write_mmu_format(u8 *dst, size_t size);
int agx21_write_init_aux_fields(u8 *dst, size_t size, u64 auxiliary_va,
                               u64 power_requests_va);
/* Before first publication only; not a runtime recovery/reset operation. */
int agx21_patch_aux_scheduler(u8 *dst, size_t size);
/* Flat, state-major voltage arrays, eight u32s per state. Does not select
 * performance states, configure controllers or enable Fender/PMGR rails.
 */
int agx21_patch_hwdata_tables(u8 *dst, size_t size, const u32 *frequency_mhz,
                             const u32 *core, const u32 *sram, u32 count);

struct agx21_compute_finalize {
    u64 stats_va;
    u64 queue_va;
    u64 completion_control_va;
    u64 stamp_target_va;
    u64 abort_flag_va;
    u64 timing_va;
    u32 context;
    u32 command_id;
    u32 stamp_value;
    u32 restart_offset; /* Explicit two's-complement relative offset. */
};
/* Serializes 0x4c bytes, not the legacy 0x44. The caller must prove all
 * pointed-to objects and the relative restart target are valid/live.
 */
int agx21_write_compute_finalize(u8 *dst, size_t size,
                                 const struct agx21_compute_finalize *args);

/* Patch verified fields only: preserve all other caller-owned header bytes. */
int agx21_write_init_fields(u8 *dst, size_t size, u64 region_b, u64 region_c,
                           const u8 *mmu, size_t mmu_size, u64 table_pa,
                           u32 table_count, u64 startup_status);
int agx21_write_memdesc(u8 *dst, size_t size, u64 va, u64 pa,
                      u16 pages, u16 flags);
/* Caller supplies explicit masks; never infer ownership of all 256 contexts. */
int agx21_write_context_fields(u8 *dst, size_t size, u64 generation_va,
                              u64 catalogues_va, const u32 masks[8]);
/* Indices are separate pointers; do not alias the prefetch cursor to consumer. */
int agx21_write_channel(u8 *dst, size_t size, u64 consumer_va,
                       u64 prefetch_cursor_va, u64 producer_va, u64 ring_va);
/* Outbound event descriptor uses state/ring pointers, unlike input channels. */
int agx21_write_outbound_channel(u8 *dst, size_t size, u64 state_va, u64 ring_va);
/* Native 21B91 0x18-byte run record.  Channel 0=TA, 1=3D, 2=CP.
 * This serializes the record only; it does not initialize a queue or submit. */
int agx21_patch_run(u8 *dst, size_t size, u64 queue_va,
                    u16 head, u8 channel, u8 event, u8 flush);
/* Backward-compatible CP wrapper; first eight bytes remain caller-owned. */
int agx21_patch_compute_run(u8 *dst, size_t size, u64 queue_va,
                           u16 head, u8 event, u8 flush);
/* Patch firmware-confirmed type-0 TA or type-1 3D completion fields only.
 * Does not create a command, event-control object, microsequence or queue.
 * Not wired into submission until their ownership and layout are verified. */
int agx21_patch_render_completion(u8 *cmd, size_t size, u8 type,
                                  u32 stamp, u8 event);
/* Native channel writer's command offsets and 64-byte padded sequence length.
 * Caller must allocate/serialize the sequence and own its GPU mapping. */
int agx21_patch_render_microseq(u8 *cmd, size_t size, u8 type,
                                u64 sequence_va, u32 emitted_size);
int agx21_patch_stamp(u8 *dst, size_t size, u64 target_va, u32 value, u32 event);
/* 0: type-1 bitmap decoded; 1: other event type; -1: invalid/short input.
 * A bitmap is a notification, not proof of success: also verify the target stamp.
 */
int agx21_decode_event(const u8 *src, size_t size, u32 *type, u64 bitmap[2]);

#define AGX21_HWDATA_A_SIZE 0x4358
#define AGX21_TA_STATS_SIZE 0x670
#define AGX21_3D_STATS_SIZE 0x730
#define AGX21_COMPUTE_STATS_SIZE 0x6d0
#define AGX21_FAULT_INFO_SIZE 0x60
#define AGX21_COMPUTE_WAIT_OFFSET 0x64
#define AGX21_COMPUTE_FINALIZE_OFFSET 0x68
#define AGX21_COMPUTE_END_OFFSET 0xb4
#define AGX21_COMPUTE_EMITTED_SIZE 0xb8
#define AGX21_COMPUTE_PADDED_SIZE 0xc0
#define AGX21_COMPUTE_COMMAND_MIN_SIZE 0x294

/* Fields written directly by native 21B91 command producer 0x842c4a4.
 * This is a partial command encoder, NOT a publication-ready command: the
 * native producer also fills the dispatch and statistics ranges in between.
 * +632/+640 are translated completion-target VAs from two native
 * allocations. They are not CDM or dispatch input addresses.
 */
struct agx21_compute_command_core {
    u64 command_id;
    u64 event_control_va;
    u64 completion_primary_va; /* command+0x278, first translated stamp allocation */
    u64 completion_retire_va;  /* command+0x280, second translated stamp allocation */
    u64 completion_value;      /* command+0x288, native descriptor vtable+216 value */
    u32 context;
    u32 channel;
};
int agx21_write_compute_command_core(u8 *dst, size_t size,
                                     const struct agx21_compute_command_core *args);
/* J171 G11 channel vtable +336 (0x846c78c), called by 0x842c4a4.
 * The early RGX register image is separate from translated completion
 * targets at command +0x278/+0x280. Firmware StartCompute reads these qwords.
 */
struct agx21_compute_launch_regs {
    u64 descriptor_928_args_va;
    u64 descriptor_840_cdm_va;
    u64 descriptor_992_aux_va;
    u32 descriptor_1000_aux_enabled;
    u32 descriptor_1004_aux_count;
};
int agx21_write_compute_launch_regs(u8 *dst, size_t size,
                                    const struct agx21_compute_launch_regs *args);
/* Native WorkCommandCP 0x842c4a4 descriptor-copy portion only. Descriptor
 * offsets are from its private compute descriptor, not an XS command.
 * Address translations/microsequence are separate producer steps. */
int agx21_copy_compute_descriptor_fields(u8 *dst, size_t size,
                                         const u8 *descriptor,
                                         size_t descriptor_size);

/* 0x842c6d0/704 and 0x842c910/914: the two translated dispatch VAs
 * share the offset returned by the context object's vtable+136 method.
 * base_* are results of the native address translator (vtable+520),
 * not descriptor addresses. This patches only command +632 and +640.
 */
struct agx21_compute_dispatch_vas {
    u64 base_0_va;
    u64 base_1_va;
    u32 shared_offset;
};
int agx21_write_compute_dispatch_vas(u8 *dst, size_t size,
                                     const struct agx21_compute_dispatch_vas *args);

/* Native publisher 0xfffffff0084542f8. Unknown header buffers remain
 * explicitly named by offset; this API does not invent their semantics.
 * The caller must allocate/map each pointee with its actual size/lifetime.
 */
struct agx21_region_b_bindings {
    u64 hardware_b_va;
    u64 header_08_va; /* May be zero: native allocation-size method returns 0. */
    u64 header_10_va;
    u64 header_1f8_va;
    u64 ta_stats_va;
    u64 render_stats_va;
    u64 compute_stats_va;
    u64 fault_info_va;
    u64 firmware_generations_va;
    u64 hardware_a_va;
};
int agx21_write_region_b_bindings(u8 *dst, size_t size,
                                 const struct agx21_region_b_bindings *args);

/* Explicit opaque native words: caller obtains their policy, not this encoder.
 * Register-block offsets +0x1c/+0x70 are verified from native constant data.
 */
struct agx21_compute_start {
    u64 command_va;
    u64 stats_va;
    u64 queue_va;
    u64 gate_counter_va;
    u64 gate_expected;
    u32 context;
    u32 native_word_28;
    u32 mmu_context;
    u32 native_word_30;
    u32 native_word_34;
    u32 native_word_38;
    u32 command_id;
};
/* Legacy firmware-consumer fixture only, including zeroed alignment padding.
 * Not the native 21B91 WorkCommandCP producer: 0x846c394 emits 304 bytes
 * before alignment, including two type-25 records and a type-65 wait.
 * Never publish this shorter 0xb8-byte sequence in the iPad transport.
 */
int agx21_write_compute_sequence(u8 *dst, size_t size,
                                 const struct agx21_compute_start *start,
                                 const struct agx21_compute_finalize *finalize);
/* One private, serialized queue, initially current=completed=0. Refuse reuse
 * until completion and refuse the native rollover/scrub boundary; no resets.
 */
int agx21_next_stamp(u32 current_stamp, u32 completed, u32 *next);
#endif
