/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef AGX_21B91_QUEUE_H
#define AGX_21B91_QUEUE_H
#include "agx-21b91-layout.h"
struct agx21_memory;
struct agx21_render_staging;
/* Native AGXChannel::initializeSharedState 0x8428730. Constructs queue header,
 * pointer block and empty retirement list using already owned allocations.
 * +18 references the embedded buffer at queue VA+0xb0, not a separate
 * allocation. Context contents are initialized separately below.
 */
int agx21_queue_initialize(struct agx21_memory *memory);
/* Construct two unpublished, separately owned TA/3D queue headers from the
 * same native base layout as CP. Does not select a runtime queue policy,
 * publish a render channel, or submit work. */
int agx21_queue_initialize_render_staging(struct agx21_memory *memory,
 const struct agx21_render_staging *ids);
/* Host-only BadApple scheduling candidate: priority zero, TA units 1,
 * 3D units 0. This is NOT native J171 runtime-policy proof. */
int agx21_queue_stage_render_policy_candidate(struct agx21_memory *memory);
/* Native AGXArmFirmware::setQueuePriority (0x845541c) is called through
 * AGXChannel::setPriority (0x842894c) after the initializer's priority-4
 * sentinel. Only priority 0 is used by the isolated first-job probe.
 */
int agx21_queue_set_test_priority_zero(struct agx21_memory *memory,u32 flags);
/* Native parent context defaults. Caller supplies the client policy byte;
 * do not copy the older Asahi context defaults at offsets 0x1e/0x23. */
int agx21_queue_context_initialize(struct agx21_memory *memory,u8 native_policy);
/* AGXCommandBuffer::init (0x842dd10): first 192-byte event-control slot
 * points at its separate, zeroed u32 event counter. This constructs an
 * unpublished object only; it does not assert native event-list readiness.
 */
int agx21_event_control_initialize(struct agx21_memory *memory);
/* AGXCommandBuffer::nextEventControl (0x842d814): clear one 192-byte slot,
 * reset its counter, then set sequence, explicit native budget and gate=-1.
 * The caller must obtain budget from the iPad policy; do not infer it from
 * XS/A13 or a synthetic host test. No firmware publication occurs here.
 */
int agx21_event_control_arm(struct agx21_memory *memory,u32 sequence,u32 budget);
#endif
