/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef AGX_21B91_INIT_H
#define AGX_21B91_INIT_H
#include "agx-21b91-layout.h"
struct agx21_init_buffer {
 u8 *cpu;
 size_t size;
 u64 firmware_va;
};
struct agx21_output_binding {
 u64 state_va, ring_va;
};
struct agx21_input_binding {
 u64 consumer_va, prefetch_va, producer_va, ring_va;
};
/* Before firmware publication only. These buffers must already have valid
 * mappings and native policy population. Binding does NOT certify their
 * contents, allocate/map memory, or send an Init message.
 */
struct agx21_init_graph {
 /* init is sent by physical address; its firmware_va is unused. */
 struct agx21_init_buffer init, region_b, region_c, startup, auxiliary, power, hardware_a;
 /* Set only by a complete native HWDataA producer. The allocator leaves it 0. */
 u32 hardware_a_policy_ready;
 struct agx21_region_b_bindings region_b_pointers;
 u64 host_generations_va, catalogues_va;
 u32 context_masks[8];
 u64 descriptor_table_pa;
 u32 descriptor_count;
 /* Native init+8, deliberately explicit rather than silently zero-filled. */
 u64 native_boot_buffer_pa;
 struct agx21_input_binding inputs[13];
 u64 event_state_va, event_ring_va;
 u64 mapping_state_va, mapping_ring_va;
 struct agx21_output_binding logging, trace, statistics;
 /* Initialized AGXArmFirmware source snapshot. The graph binder copies its
  * native first-publisher power fields only after the full policy gate is
  * explicitly set. The partial live preflight leaves this pointer NULL. */
 const u8 *power_firmware_source;
 size_t power_firmware_source_size;
};
int agx21_bind_init_graph(const struct agx21_init_graph *graph);
/* Explicit experiment only: bind structural pointers while retaining sparse,
 * zero-initialized policy fields. This does not certify native HWData. */
int agx21_bind_sparse_test_graph(const struct agx21_init_graph *graph);
#endif
