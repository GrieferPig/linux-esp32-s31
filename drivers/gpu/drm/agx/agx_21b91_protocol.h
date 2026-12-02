/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef AGX_21B91_PROTOCOL_H
#define AGX_21B91_PROTOCOL_H
#include "agx_21b91_memory.h"
/* One serialized firmware session. A failed send can still have reached the
 * mailbox, so the owner stays pinned on any publication attempt/failure.
 * Callbacks may not re-enter this session. No live reset or queue reuse.
 */
enum agx21_protocol_phase {
 AGX21_PROTOCOL_NEW, AGX21_PROTOCOL_INIT_SENT, AGX21_PROTOCOL_READY,
 AGX21_PROTOCOL_JOB_SENT, AGX21_PROTOCOL_COMPLETE, AGX21_PROTOCOL_VERIFIED,
 AGX21_PROTOCOL_FAILED
};
struct agx21_protocol_io {
 void *cookie;
 int (*send)(void *cookie, u8 endpoint, u64 message);
 u64 (*now_ms)(void *cookie);
 void (*sleep_ms)(void *cookie, u32 milliseconds);
 int (*crashed)(void *cookie);
 void (*release)(void *cookie);
 void (*acquire)(void *cookie);
};
struct agx21_protocol {
 struct agx21_memory *memory;
 struct agx21_protocol_io io;
 enum agx21_protocol_phase phase;
 int error;
 u32 stamp, event_records, jobs;
 u32 max_jobs; /* zero defaults to proven two-job limit; suite opts into three */
 u32 generic_mode; /* Asahi DRM: serial stamp/retirement, output checked by userspace */
 u32 context; /* 0 means the proven context-16 default */
 unsigned int output_object;
 u32 output_words;
 u32 output_prechecked;
 u32 custom_job;
 unsigned int command_object, microseq_object, event_object, scratch_object;
};
/* Select a separately owned, pre-published job after the prior job is
 * verified and retired. Existing fixed-buffer tests leave this unset. */
int agx21_protocol_select_job(struct agx21_protocol *p, unsigned int command,
 unsigned int microseq, unsigned int event, unsigned int scratch);
/* The standalone protocol is host-testable. A live caller must retain
 * DMA/module/PM and explicitly choose its InitData policy. A sparse policy
 * test can diagnose a first job, but cannot claim native HWData equivalence.
 */
int agx21_protocol_open(struct agx21_protocol *p, struct agx21_memory *memory,
 const struct agx21_protocol_io *io);
/* Suite lock held; do not call from an RTKit callback. */
int agx21_protocol_drain_idle(struct agx21_protocol *p);
int agx21_protocol_init(struct agx21_protocol *p, u32 timeout_ms);
/* The caller must build a native command in AGX21_MEM_COMMAND and its matching
 * sequence/dispatch addresses before calling. Private compute channel 2,
 * queue-head 1 only. The expected dispatch VAs come from owned mappings.
 */
/* Record +0..7 is padding in the observed 21B91 firmware run handler.
 * Zero it in our owned ring; do not transplant the XS channel header. */
/* trace_token is the native command+0x288 qword, separate from the
 * completion stamp. queue_metadata is native WorkCommandCP descriptor+256;
 * the enqueue path stores it in the parallel 8-byte queue metadata ring.
 * The caller must obtain both values from its command producer. */
int agx21_protocol_submit(struct agx21_protocol *p, u32 expected_stamp,
 u64 trace_token, u64 queue_metadata, u64 completion_primary_va,
 u64 completion_retire_va);
/* Before publishing the job, prove the literal output still contains the
 * 0xa5 sentinel. A match observed after publication may then be immediate. */
int agx21_protocol_precheck_output(struct agx21_protocol *p,
 unsigned int object, u32 words, const u32 *expected);
int agx21_protocol_wait(struct agx21_protocol *p, u32 timeout_ms);
/* iPad J171 proof: wait for exact shader output, not unproven XS stamps. */
int agx21_protocol_wait_output(struct agx21_protocol *p, unsigned int object,
 u32 words, const u32 *expected, u32 timeout_ms);
/* Exact u32 shader output check, only after both completion stamps. Expected
 * values must be outside the mutable DMA arena. Success -> VERIFIED. */
int agx21_protocol_check_output(struct agx21_protocol *p, unsigned int object,
 u32 words, const u32 *expected);
/* Generic DRM jobs have no kernel-known expected output.  Confirm both
 * firmware stamps, then allow the strict queue-retirement check. */
int agx21_protocol_accept_completion(struct agx21_protocol *p);
/* After a verified job, refuse rearm unless firmware consumed both queues and
 * wrote both stamp words. A failed session is never reusable. */
int agx21_protocol_rearm_next(struct agx21_protocol *p);
/* Read-only retirement proof for the most recently verified job. */
int agx21_protocol_retired(struct agx21_protocol *p);
#endif
