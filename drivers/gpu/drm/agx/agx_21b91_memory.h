/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef AGX_21B91_MEMORY_H
#define AGX_21B91_MEMORY_H
#include "agx_21b91_init.h"
#define AGX21_PAGE 0x4000U
#define AGX21_RENDER_MAX_WIDTH 2048U
#define AGX21_RENDER_MAX_HEIGHT 2160U
#define AGX21_RENDER_TILEMAP_BYTES 0x20000U
#define AGX21_RENDER_TPC_BYTES 0x30000U
#define AGX21_ARENA_BYTES 0xc00000U
#define AGX21_CONTEXTS 64U
#define AGX21_TEST_CONTEXT 16U
/* Host-owned VA choices, not captured Apple addresses. Mapping descriptors
 * establish the firmware view; the GPU uses separate 40-bit page tables.
 */
#define AGX21_FIRMWARE_SHARED_VA 0xffffffffc0000000ULL
#define AGX21_GPU_SHARED_VA 0x8000000000ULL
#define AGX21_MAX_OBJECTS 192U

enum agx21_memory_id {
 AGX21_MEM_B, AGX21_MEM_C, AGX21_MEM_STARTUP, AGX21_MEM_AUX,
 AGX21_MEM_POWER, AGX21_MEM_HWB, AGX21_MEM_HWA, AGX21_MEM_TA_STATS,
 AGX21_MEM_3D_STATS, AGX21_MEM_CP_STATS, AGX21_MEM_FAULT,
 AGX21_MEM_HEADER10, AGX21_MEM_HOST_GEN, AGX21_MEM_FW_GEN,
 AGX21_MEM_CATALOGUES, AGX21_MEM_MAP_STATE, AGX21_MEM_MAP_RING,
 AGX21_MEM_EVENT_STATE, AGX21_MEM_EVENT_RING, AGX21_MEM_COMMAND,
 AGX21_MEM_EVENT_CONTROL, AGX21_MEM_MICROSEQUENCE, AGX21_MEM_SCRATCH,
 AGX21_MEM_QUEUE_INFO, AGX21_MEM_QUEUE_POINTERS, AGX21_MEM_QUEUE_RING,
 AGX21_MEM_JOB_LIST, AGX21_MEM_QUEUE_CONTEXT, AGX21_MEM_QUEUE_GBUF,
 AGX21_MEM_LOG_PAYLOAD, AGX21_MEM_LOG_STATES, AGX21_MEM_LOG_RING,
 AGX21_MEM_TRACE_STATE, AGX21_MEM_TRACE_RING,
 AGX21_MEM_STATS_STATE, AGX21_MEM_STATS_RING,
 AGX21_MEM_INPUT_STATE_BASE,
 AGX21_MEM_INPUT_RING_BASE=AGX21_MEM_INPUT_STATE_BASE+13,
 AGX21_MEM_PC_BASE=AGX21_MEM_INPUT_RING_BASE+13,
 AGX21_MEM_SHARED_PD=AGX21_MEM_PC_BASE+AGX21_CONTEXTS,
 AGX21_MEM_SHARED_PT_BASE,
 AGX21_MEM_DYNAMIC_BASE=AGX21_MEM_SHARED_PT_BASE+6
};
struct agx21_memory_object {
 u32 offset, size, reserved;
};
/* Offline render staging only. These are separate from the proven CP objects;
 * reserving them does not publish a channel or enable DRM render submission.
 */
struct agx21_render_staging {
 unsigned int queue[2][5]; /* info, pointers, ring, list, context */
 unsigned int command[2];  /* TA type 0, 3D type 1 */
};
/* A deliberately bounded 300x200 first-render candidate. The four objects
 * remain disjoint from the CP queue and the two render command pages. */
struct agx21_render_resources {
 unsigned int metadata, tilemap, tpc, parameter_heap;
 unsigned int scene, pre, mtile, mlist, vheap, pm_slots;
};
struct agx21_memory {
 u8 *arena, *init_cpu, *table_cpu, *boot_cpu;
 u64 arena_pa, init_pa, table_pa, boot_pa;
 u64 firmware_va;
 u32 size, used, dynamic_next, published;
 u32 queue_header_initialized, queue_context_initialized;
 u32 event_control_initialized, event_control_armed;
 u32 render_staging_reserved;
 u32 render_queue_headers_initialized;
 u32 render_policy_candidate_ready;
 struct agx21_render_staging render_ids;
 u32 render_resources_reserved;
 struct agx21_render_resources render_resources;
 struct agx21_memory_object objects[AGX21_MAX_OBJECTS];
 struct agx21_init_graph graph;
};
/* CPU buffers: arena 12 MiB, init/table/boot each 16 KiB. All must be disjoint.
 * Addresses are independently checked physical values, NOT arbitrary DMA IOVAs.
 * Output bytes are not changed on framing/range errors. Initializes the known
 * layout and empty GPU mappings; does not invent native hardware policy or
 * populate hardware policy. B+0x1f8 is the native 0x51000-byte log payload
 * allocation. No firmware message is sent.
 */
int agx21_memory_prepare(struct agx21_memory *m, u8 *arena, u64 arena_pa,
 u8 *init_cpu, u64 init_pa, u8 *table_cpu, u64 table_pa,
 u8 *boot_cpu, u64 boot_pa);
u8 *agx21_memory_cpu(struct agx21_memory *m, unsigned int id);
u64 agx21_memory_firmware_va(const struct agx21_memory *m, unsigned int id);
u64 agx21_memory_physical(const struct agx21_memory *m, unsigned int id);
/* Legacy one-job wrapper, pinned to context 16. */
int agx21_memory_map_page(struct agx21_memory *m, u64 gpu_va, u64 pa, int write);
/* Pre-publication context planning for the future J171 DRM VM path. Contexts
 * 16..63 may be enabled explicitly; no live TLB mutation is provided here.
 * Mapping is restricted to owned RAM and cannot replace an existing PTE.
 */
int agx21_memory_enable_context(struct agx21_memory *m, unsigned int ctx);
int agx21_memory_map_page_ctx(struct agx21_memory *m, unsigned int ctx,
 u64 gpu_va, u64 pa, int write);
/* Test-only live remap of an already-present writable PTE. Caller must have
 * retired the preceding job, serialize access, order PTE before generation,
 * and retain both owned pages until reboot. No table allocation or free.
 */
int agx21_memory_replace_owned_page_ctx(struct agx21_memory *m,
 unsigned int ctx,u64 gpu_va,u64 expected_pa,u64 replacement_pa);
/* BadApple-style generation request, relative to the firmware's current
 * generation. Caller orders PTE writes before this and doorbell after it.
 */
int agx21_memory_request_tlb_flush(struct agx21_memory *m,
 unsigned int ctx,u32 *old_fw_generation,u32 *new_host_generation);
int agx21_memory_allocate(struct agx21_memory *m, u32 bytes, unsigned int *id);
int agx21_memory_reserve_render_staging(struct agx21_memory *m,
 struct agx21_render_staging *out);
int agx21_memory_reserve_render_resources(struct agx21_memory *m,
 struct agx21_render_resources *out);
/* 21B91 firmware init copies RegionB+0x2d0 into its PM slot-table global. */
int agx21_render_bind_pm_slots(struct agx21_memory *m);
#endif
