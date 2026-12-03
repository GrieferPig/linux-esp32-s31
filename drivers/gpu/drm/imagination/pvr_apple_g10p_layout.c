// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple A11 (T8015) G10P GPU firmware memory layout.
 *
 * The G10P GFX firmware runs on "gfx-kf", an AppleA7 IOP with its own MMU. It
 * sees two pieces of host memory:
 *
 *  - the window: 1 MiB at IOP address 0, holding the firmware image (load
 *    base 0; PVR_APPLE_G10P_FW_RUNTIME bytes are image + runtime state), the
 *    RTKit buffers carved after the image, the init page at 0x98000 and the
 *    memory descriptors at 0x9c000;
 *  - the heap: 4 MiB of coherent host memory the firmware maps as its
 *    virtual address space, through the 16-byte descriptors pointed at by
 *    the init page. It holds the firmware's contexts, rings and queues,
 *    the scheduling pools, and the per-job command data.
 *
 * pvr_apple_g10p_build() fills both from scratch. It is a pure function of
 * the two buffers and their physical addresses, so the layout can be checked
 * against reference images outside the kernel. The heap must be zeroed
 * before the call.
 *
 * Names follow the firmware's structures as far as they are understood
 * (see A11-GPU-G10P-LAYOUT.md in the GPU bring-up notes):
 *
 *   X  main context (init page +0x18): 13 ring descriptors at X+0x00..0x67,
 *      the trace rings at X+0x68..0x84, per-engine/power pointers at
 *      X+0xe0..0xf4, P at X+0xfc; the embedded power-state struct is at
 *      X+0x69a8 (not a pointer)
 *   P  device context (X+0xfc): fixed GPU address windows, I/O table,
 *      config block copied to fw 0x32000 by the firmware
 *   T  firmware context (init page +0x1c): firmware-private; the driver
 *      only presets four words and polls T+0xb188 for readiness
 *   INIT the 0x98-byte host page the 0x81 message points at; the U/V pages
 *      of the old A10 branch do not exist on G10P
 *
 * Everything below was re-derived for the G10P build; where a value is
 * reverse-engineered but not hardware-verified it is tagged "candidate".
 * Work entries and the command payloads are inherited from the A10/G9P
 * bring-up and tagged "inherited"; they are not verified on G10P.
 */

#include <linux/build_bug.h>
#include <linux/string.h>
#include <linux/types.h>

#include "pvr_apple_g10p_layout.h"

/*
 * Firmware VA of heap descriptor 0. The firmware maps TTBR0 VAs below
 * 0x2000000 and TTBR1 VAs from 0x80000000; it allocates its own memory
 * from 0x200000-0x2000000 and from the TTBR1 classes in its VA table
 * (fw 0x37000), and its page writer replaces existing PTEs without a
 * check. 0xb0000000-0xc0000000 is a gap between those classes (tested:
 * the 0x81 init sets the ready word). The A10's 0x100000 clobbers the
 * page-table self-map at 0x1f0000 and class 0, and hangs the IOP.
 */
#define FW_VA_HEAP		0xb0000000u

/* Firmware-load window offsets (IOP address == window offset) */
#define WIN_INIT		0x98000u
#define WIN_DESC		0x9c000u
#define PVR_APPLE_G10P_INIT_SIZE	0x98u	/* the 0x81 handler copies exactly this */

/* Heap offsets of the firmware contexts and shared structures */
#define HEAP_X			0x00000u	/* X, including the embedded power-state struct at +0x69a8 */
#define HEAP_P			0x07000u	/* P (device context) */
#define HEAP_T			0x09000u	/* T (firmware context) */
#define HEAP_RING_OBJECTS	0x19000u	/* 13 ring objects, 0x100 bytes each */
#define HEAP_MAP_CTRL		0x1a000u	/* mapping-update ring control {index fw va, entries fw va} */
#define HEAP_MAP_INDEX		0x1b000u	/* index page: read idx at +0x0, write idx at +0x10 (mod 256) */
#define HEAP_MAP_ENTRIES	0x1c000u	/* 256 x 16-byte entries */
#define HEAP_EVENT_CONTROL	0x1d000u	/* event ring control (consumer +0x00, producer +0x20) */
#define HEAP_EVENT_ENTRIES	0x1e000u	/* 256 x 0x24-byte records */
#define HEAP_SKU_CONTROL	0x21000u	/* SKU trace control (index at +0x20, mod 512) */
#define HEAP_SKU_RECORDS	0x22000u	/* 512 x 0x24-byte records */
#define HEAP_FW_TRACE_CONTROL	0x27000u	/* fw trace control (consumer +0x00, producer +0x20) */
#define HEAP_FW_TRACE_RECORDS	0x28000u	/* 256 x 0x3c-byte records */
#define HEAP_UNIT_STATE_0	0x2c000u	/* X+0xe0: per-engine unit states, 20-byte records */
#define HEAP_UNIT_STATE_1	0x2d000u	/* X+0xe4: per-engine unit states, 36-byte records, +0x100 bitmap */
#define HEAP_UNIT_STATE_2	0x2e000u	/* X+0xe8: per-engine unit states, 24-byte records */
#define HEAP_POWER_ENGINE	0x2f000u	/* X+0xec: power/engine struct, ~0x4190 bytes */
#define HEAP_SCHEDULER		0x34000u	/* X+0xf0: work-dispatch scheduler control */
#define HEAP_FW_CONFIG		0x35000u	/* X+0xf4: firmware config/parameter block, ~0x84 bytes */
#define HEAP_STATUS_0		0x36000u	/* X+0x100: word array, written by the firmware (candidate) */
#define HEAP_STATUS_1		0x37000u	/* X+0x104: word array, written by the firmware (candidate) */
#define HEAP_STAMP		0x38000u	/* completion stamps: compute +4, TA +0x10, 3D +0x20 */
#define HEAP_WORK_ENTRIES	0x39000u	/* 13 work rings x 256 x 0x20-byte slots */
#define HEAP_JOBS		0x53000u	/* per-job slots, 16 x 0x1000 */
#define HEAP_QUEUE		0x63000u	/* compute queue */
#define HEAP_QUEUE_STATE	0x64000u
#define HEAP_CMD_RING		0x65000u	/* 256 x 4-byte command pointers */
#define HEAP_COMPUTE_CMD	0x66000u	/* compute command, 0x2c8 bytes */
#define HEAP_USEQ		0x67000u	/* compute microsequence, 0x80 bytes */
#define HEAP_CDM_ARGS		0x68000u	/* CDM register arguments, 0x18 bytes */
#define HEAP_CDM_REGS		0x69000u
#define HEAP_CTX_STATE		0x6a000u	/* context store/load state */
#define HEAP_UNIT_SHARED	0x6b000u	/* shared unit states (CDM) */
#define HEAP_TA_QUEUE		0x6c000u
#define HEAP_TA_QUEUE_STATE	0x6d000u
#define HEAP_TA_CMD_RING	0x6e000u	/* 256 x 4-byte command pointers */
#define HEAP_TA_POOL		0x6f000u	/* scheduling entries, 128 x 44 bytes */
#define HEAP_TA_CMD		0x71000u	/* geometry command, 0x600 bytes */
#define HEAP_TA_USEQ		0x72000u	/* geometry microsequence, 0xb0 bytes */
#define HEAP_TA_REGS32		0x73000u
#define HEAP_TA_REGS64		0x74000u
#define HEAP_TA_SCRATCH		0x75000u	/* flags and pointers the steps name */
#define HEAP_TA_FREE_LIST	0x76000u	/* free-list descriptor, 0x74 bytes */
#define HEAP_TA_PM_SLOT		0x77000u	/* parameter-manager slot, 0x100 bytes */
#define HEAP_TA_CONTEXT		0x78000u	/* geometry context, 0x84 bytes */
#define HEAP_TA_PM_STATE	0x79000u
#define HEAP_TA_PM_HEADER	0x7a000u
#define HEAP_3D_CMD		0x7b000u	/* fragment command, 0x908 bytes */
#define HEAP_3D_USEQ		0x7c000u	/* fragment microsequence, 0xc8 bytes */
#define HEAP_3D_SCRATCH		0x7d000u
#define HEAP_3D_CONTEXT		0x7e000u	/* fragment context, 0x84 bytes */
#define HEAP_3D_QUEUE		0x7f000u
#define HEAP_3D_QUEUE_STATE	0x80000u
#define HEAP_3D_CMD_RING	0x81000u	/* 256 x 4-byte command pointers */
#define HEAP_3D_POOL		0x82000u	/* scheduling entries, 128 x 44 bytes */
#define HEAP_CP_POOL		0x84000u	/* compute scheduling entries, 128 x 44 bytes */
#define HEAP_TA_STATUS		0x86000u	/* queue +0x88 target (inherited; unverified on G10P) */
#define HEAP_3D_STATUS		0x87000u	/* queue +0x88 target (inherited; unverified on G10P) */
#define HEAP_IO_RAM		0x320000u	/* RAM behind unused I/O table entries */
#define HEAP_MMU_CTX		0x88000u	/* T+0x914c: per-context GPU page-table root PAs (u64) */
#define HEAP_MMU_GEN		0x88800u	/* T+0x9148: per-context TLB generations (u32) */
#define HEAP_END		0x89000u

/* Region sizes, for the static layout checks below */
#define HEAP_X_SIZE		0x7000u	/* X; the power-state struct alone needs ~0x6b00 */
#define HEAP_P_SIZE		0x2000u	/* P; firmware reads fields up to P+0x1658 */
#define HEAP_T_SIZE		0x10000u	/* T; firmware reads fields up to T+0xc0fc */
#define HEAP_RING_OBJECTS_SIZE	0x1000u
#define HEAP_MAP_CTRL_SIZE	0x1000u	/* 8 bytes used */
#define HEAP_MAP_INDEX_SIZE	0x1000u
#define HEAP_MAP_ENTRIES_SIZE	0x1000u	/* exactly 256 x 16 bytes */
#define HEAP_EVENT_CONTROL_SIZE	0x1000u
#define HEAP_EVENT_ENTRIES_SIZE	0x3000u	/* 0x2400 bytes used */
#define HEAP_SKU_CONTROL_SIZE	0x1000u
#define HEAP_SKU_RECORDS_SIZE	0x5000u	/* 0x4800 bytes used */
#define HEAP_FW_TRACE_CONTROL_SIZE	0x1000u
#define HEAP_FW_TRACE_RECORDS_SIZE	0x4000u	/* 0x3c00 bytes used */
#define HEAP_UNIT_STATE_SIZE	0x1000u
#define HEAP_POWER_ENGINE_SIZE	0x5000u
#define HEAP_SCHEDULER_SIZE	0x1000u
#define HEAP_FW_CONFIG_SIZE	0x1000u
#define HEAP_STATUS_SIZE	0x1000u
#define HEAP_STAMP_SIZE		0x1000u
#define HEAP_CP_POOL_SIZE	0x2000u
#define HEAP_TA_STATUS_SIZE	0x1000u
#define HEAP_3D_STATUS_SIZE	0x1000u
#define HEAP_TA_POOL_SIZE	0x2000u
#define HEAP_3D_POOL_SIZE	0x2000u

/* P: I/O mapping table, 0x18-byte entries {pa lo, pa hi, fw va, size, flags, rw} */
#define P_IO_TABLE		0x640u
#define IO_ENTRY_SIZE		0x18u
#define IO_HOST_RAM		0	/* host RAM: fw 0x15cf2 copies its config to +0x110000 */
#define IO_RGX			3	/* inherited: the 0x81 handler maps entry 3 (candidate) */
#define IO_ENTRIES		7u

/*
 * RGX is at 0x204000000/0x100000 (the ADT's 0x04000000 is relative to the
 * 0x200000000 bus base). The firmware maps the IO table entries into its
 * own address space (fw 0x1b634): device memory when flags != 0, normal
 * memory when 0, size from +0xc.
 */
#define RGX_PA			0x204000000ull
#define RGX_SIZE		0x100000u

#define RING_ENTRIES		256u
#define RING_ENTRY_STRIDE	0x20u	/* fw 0x21458: entries + index << 5 */

/*
 * A work-ring entry, as the scheduler (fw 0x21352..0x216e0, compute leg
 * 0x21752..0x21856) reads it. An entry whose engine is not the ring's is
 * consumed and dropped (fw 0x216c2).
 */
#define WORK_ENGINE		0x00u	/* u32: 0 geometry, 1 fragment, 2 compute */
#define WORK_QUEUE		0x04u	/* fw VA of the queue */
#define WORK_HEAD		0x08u	/* command-ring head after this work: queue +0x18, state +0x30 */
#define WORK_SLOT		0x0cu	/* u8 scheduling slot (bit index, fw 0x147de) */
#define WORK_FLAG		0x10u	/* non-zero: skip the queue +0x20/+0x38 check */

/*
 * The queue's context list: a BSD TAILQ head {first, last}, empty as
 * {NULL, &first}. A job's start (fw 0x6bf4) takes TAILQ_LAST of it and
 * links the job's context state in through its +0x64/+0x68.
 */
#define QUEUE_CTX_LIST		0x08u
#define QUEUE_CTX_HEAD		0x900u	/* in the queue's own page, 8 bytes */

/* The queue's per-run block: fw 0x2157c sets its byte 2 to 4 (A10 g9p: +0x80) */
#define QUEUE_RUN		0x84u
#define QUEUE_RUN_BLOCK		0x800u	/* in the queue's own page, 0x20 bytes */
#define JOB_SLOTS		PVR_APPLE_G10P_JOB_SLOTS
#define JOB_STRIDE		0x1000u
#define JOB_CMD			0x000u		/* compute command, 0x2c0 bytes */
#define JOB_USEQ			0x400u		/* microsequence, 0x80 bytes */

/* Self-consistency of the heap map, checked at build time. */
static_assert(HEAP_X + HEAP_X_SIZE <= HEAP_P,		"X overruns P");
static_assert(HEAP_P + HEAP_P_SIZE <= HEAP_T,		"P overruns T");
static_assert(HEAP_T + HEAP_T_SIZE <= HEAP_RING_OBJECTS,	"T overruns ring objects");
static_assert(HEAP_RING_OBJECTS + HEAP_RING_OBJECTS_SIZE <= HEAP_MAP_CTRL,	"ring objects overrun map ring");
static_assert(HEAP_MAP_CTRL + HEAP_MAP_CTRL_SIZE <= HEAP_MAP_INDEX,	"map control overruns map index");
static_assert(HEAP_MAP_INDEX + HEAP_MAP_INDEX_SIZE <= HEAP_MAP_ENTRIES,	"map index overruns map entries");
static_assert(HEAP_MAP_ENTRIES + HEAP_MAP_ENTRIES_SIZE <= HEAP_EVENT_CONTROL, "map entries overrun event ring");
static_assert(HEAP_EVENT_CONTROL + HEAP_EVENT_CONTROL_SIZE <= HEAP_EVENT_ENTRIES,	"event control overruns event entries");
static_assert(HEAP_EVENT_ENTRIES + HEAP_EVENT_ENTRIES_SIZE <= HEAP_SKU_CONTROL,	"event entries overrun SKU ring");
static_assert(HEAP_SKU_CONTROL + HEAP_SKU_CONTROL_SIZE <= HEAP_SKU_RECORDS,	"SKU control overruns SKU records");
static_assert(HEAP_SKU_RECORDS + HEAP_SKU_RECORDS_SIZE <= HEAP_FW_TRACE_CONTROL, "SKU records overrun fw trace");
static_assert(HEAP_FW_TRACE_CONTROL + HEAP_FW_TRACE_CONTROL_SIZE <= HEAP_FW_TRACE_RECORDS, "fw trace control overruns fw trace records");
static_assert(HEAP_FW_TRACE_RECORDS + HEAP_FW_TRACE_RECORDS_SIZE <= HEAP_UNIT_STATE_0, "fw trace overruns unit states");
static_assert(HEAP_UNIT_STATE_0 + HEAP_UNIT_STATE_SIZE <= HEAP_UNIT_STATE_1,	"unit state 0 overruns unit state 1");
static_assert(HEAP_UNIT_STATE_1 + HEAP_UNIT_STATE_SIZE <= HEAP_UNIT_STATE_2,	"unit state 1 overruns unit state 2");
static_assert(HEAP_UNIT_STATE_2 + HEAP_UNIT_STATE_SIZE <= HEAP_POWER_ENGINE,	"unit state 2 overruns power engine");
static_assert(HEAP_POWER_ENGINE + HEAP_POWER_ENGINE_SIZE <= HEAP_SCHEDULER,	"power engine overruns scheduler");
static_assert(HEAP_SCHEDULER + HEAP_SCHEDULER_SIZE <= HEAP_FW_CONFIG,	"scheduler overruns fw config");
static_assert(HEAP_FW_CONFIG + HEAP_FW_CONFIG_SIZE <= HEAP_STATUS_0,	"fw config overruns status array 0");
static_assert(HEAP_STATUS_0 + HEAP_STATUS_SIZE <= HEAP_STATUS_1,	"status array 0 overruns status array 1");
static_assert(HEAP_STATUS_1 + HEAP_STATUS_SIZE <= HEAP_STAMP,	"status array 1 overruns stamps");
static_assert(HEAP_STAMP + HEAP_STAMP_SIZE <= HEAP_WORK_ENTRIES,	"stamps overrun work entries");
static_assert(HEAP_WORK_ENTRIES + 13 * RING_ENTRY_STRIDE * RING_ENTRIES == HEAP_JOBS, "work entries do not fit their slot");
static_assert(HEAP_JOBS + JOB_SLOTS * JOB_STRIDE <= HEAP_QUEUE,	"job slots overrun the queues");
static_assert(HEAP_QUEUE + 0x1000u <= HEAP_QUEUE_STATE,	"compute queue overruns its state");
static_assert(HEAP_QUEUE_STATE + 0x1000u <= HEAP_CMD_RING,	"compute queue state overruns the command ring");
static_assert(HEAP_CMD_RING + 0x1000u <= HEAP_COMPUTE_CMD,	"command ring overruns the compute command");
static_assert(HEAP_COMPUTE_CMD + 0x1000u <= HEAP_USEQ,	"compute command overruns the microsequence");
static_assert(HEAP_USEQ + 0x1000u <= HEAP_CDM_ARGS,	"microsequence overruns the CDM arguments");
static_assert(HEAP_CDM_ARGS + 0x1000u <= HEAP_CDM_REGS,	"CDM arguments overrun the CDM registers");
static_assert(HEAP_CDM_REGS + 0x1000u <= HEAP_CTX_STATE,	"CDM registers overrun the context state");
static_assert(HEAP_CTX_STATE + 0x1000u <= HEAP_UNIT_SHARED,	"context state overruns the shared unit states");
static_assert(HEAP_UNIT_SHARED + 0x1000u <= HEAP_TA_QUEUE,	"shared unit states overrun the TA queue");
static_assert(HEAP_TA_QUEUE + 0x1000u <= HEAP_TA_QUEUE_STATE,	"TA queue overruns its state");
static_assert(HEAP_TA_QUEUE_STATE + 0x1000u <= HEAP_TA_CMD_RING,	"TA queue state overruns the TA command ring");
static_assert(HEAP_TA_CMD_RING + 0x1000u <= HEAP_TA_POOL,	"TA command ring overruns the TA pool");
static_assert(HEAP_TA_POOL + HEAP_TA_POOL_SIZE <= HEAP_TA_CMD,	"TA pool overruns the TA command");
static_assert(HEAP_TA_CMD + 0x1000u <= HEAP_TA_USEQ,	"TA command overruns the TA microsequence");
static_assert(HEAP_TA_USEQ + 0x1000u <= HEAP_TA_REGS32,	"TA microsequence overruns the TA registers");
static_assert(HEAP_TA_REGS32 + 0x1000u <= HEAP_TA_REGS64,	"TA 32-bit registers overrun the TA 64-bit registers");
static_assert(HEAP_TA_REGS64 + 0x1000u <= HEAP_TA_SCRATCH,	"TA 64-bit registers overrun the TA scratch");
static_assert(HEAP_TA_SCRATCH + 0x1000u <= HEAP_TA_FREE_LIST,	"TA scratch overruns the TA free list");
static_assert(HEAP_TA_FREE_LIST + 0x1000u <= HEAP_TA_PM_SLOT,	"TA free list overruns the PM slot");
static_assert(HEAP_TA_PM_SLOT + 0x1000u <= HEAP_TA_CONTEXT,	"PM slot overruns the TA context");
static_assert(HEAP_TA_CONTEXT + 0x1000u <= HEAP_TA_PM_STATE,	"TA context overruns the PM state");
static_assert(HEAP_TA_PM_STATE + 0x1000u <= HEAP_TA_PM_HEADER,	"PM state overruns the PM header");
static_assert(HEAP_TA_PM_HEADER + 0x1000u <= HEAP_3D_CMD,	"PM header overruns the 3D command");
static_assert(HEAP_3D_CMD + 0x1000u <= HEAP_3D_USEQ,	"3D command overruns the 3D microsequence");
static_assert(HEAP_3D_USEQ + 0x1000u <= HEAP_3D_SCRATCH,	"3D microsequence overruns the 3D scratch");
static_assert(HEAP_3D_SCRATCH + 0x1000u <= HEAP_3D_CONTEXT,	"3D scratch overruns the 3D context");
static_assert(HEAP_3D_CONTEXT + 0x1000u <= HEAP_3D_QUEUE,	"3D context overruns the 3D queue");
static_assert(HEAP_3D_QUEUE + 0x1000u <= HEAP_3D_QUEUE_STATE,	"3D queue overruns its state");
static_assert(HEAP_3D_QUEUE_STATE + 0x1000u <= HEAP_3D_CMD_RING,	"3D queue state overruns the 3D command ring");
static_assert(HEAP_3D_CMD_RING + 0x1000u <= HEAP_3D_POOL,	"3D command ring overruns the 3D pool");
static_assert(HEAP_3D_POOL + HEAP_3D_POOL_SIZE <= HEAP_CP_POOL,	"3D pool overruns the compute pool");
static_assert(HEAP_CP_POOL + HEAP_CP_POOL_SIZE <= HEAP_TA_STATUS,	"compute pool overruns the TA status");
static_assert(HEAP_TA_STATUS + HEAP_TA_STATUS_SIZE <= HEAP_3D_STATUS,	"TA status overruns the 3D status");
static_assert(HEAP_3D_STATUS + HEAP_3D_STATUS_SIZE <= HEAP_END,	"3D status overruns the heap end");
static_assert(HEAP_END <= HEAP_IO_RAM,			"heap end overruns the IO RAM");
static_assert(HEAP_IO_RAM + 7 * 0x20000 <= PVR_APPLE_G10P_HEAP_SIZE,	"IO RAM overruns the heap");
static_assert(PVR_APPLE_G10P_HEAP_SIZE >> 12 <= 0xffff,		"heap needs more than u16 pages");
static_assert(HEAP_X + 0x6aa6 <= HEAP_X + HEAP_X_SIZE,	"embedded power-state struct exceeds X");
static_assert(HEAP_X + 0xfc + 4 <= HEAP_X + HEAP_X_SIZE,	"P pointer exceeds X");
static_assert(PVR_APPLE_G10P_INIT_SIZE == 0x98,		"init page size mismatch");

static inline void wr32(u8 *base, u32 offset, u32 value)
{
	base[offset + 0] = value;
	base[offset + 1] = value >> 8;
	base[offset + 2] = value >> 16;
	base[offset + 3] = value >> 24;
}

static inline void wr16(u8 *base, u32 offset, u16 value)
{
	base[offset + 0] = value;
	base[offset + 1] = value >> 8;
}

static inline void wr64(u8 *base, u32 offset, u64 value)
{
	wr32(base, offset, (u32)value);
	wr32(base, offset + 4, (u32)(value >> 32));
}

static inline u32 rd32(const u8 *base, u32 offset)
{
	return base[offset] | base[offset + 1] << 8 | base[offset + 2] << 16 |
	       (u32)base[offset + 3] << 24;
}

/* Firmware VA of a heap offset */
static inline u32 fw_va(u32 offset)
{
	return FW_VA_HEAP + offset;
}

/* Heap offset of work ring @i's object and entries array */
static inline u32 ring_object(unsigned int i)
{
	return HEAP_RING_OBJECTS + 0x100 * i;
}

static inline u32 ring_entries(unsigned int i)
{
	return HEAP_WORK_ENTRIES + RING_ENTRY_STRIDE * RING_ENTRIES * i;
}

/*
 * Memory descriptor: {fw va, pfn, 0, u16 pages, u16 flags}.
 * flags bit1 selects the cache attribute when the firmware maps the pages:
 * clear -> 0x41b (inner non-cacheable), set -> 0x11b (write-back).
 * flags bit0 marks the entry present in the mapping-update ring; the init
 * descriptors are mapped unconditionally by the 0x81 handler, so bit0 is 0.
 * The heap is mapped inner non-cacheable, as on the A10 (inherited).
 */
static void mem_desc(u8 *win, unsigned int index, u32 va, u64 pa, u32 pages, u16 flags)
{
	u32 entry = WIN_DESC + 16 * index;

	wr32(win, entry + 0x0, va);
	wr32(win, entry + 0x4, (u32)(pa >> 12));
	wr32(win, entry + 0x8, 0);
	wr16(win, entry + 0xc, (u16)pages);
	wr16(win, entry + 0xe, flags);
}

/* I/O mapping table entry: {pa, fw va (firmware writes this), size, size, flags} */
static void io_entry(u8 *heap, unsigned int index, u64 pa, u32 size, u32 flags)
{
	u32 entry = HEAP_P + P_IO_TABLE + IO_ENTRY_SIZE * index;

	wr64(heap, entry + 0x0, pa);
	wr32(heap, entry + 0xc, size);
	wr32(heap, entry + 0x10, size);
	wr32(heap, entry + 0x14, flags);	/* 0 normal memory, else device */
}

static void build_init_page(u8 *win, u64 win_pa, u64 heap_pa)
{
	/* The 0x81 handler copies exactly 0x98 bytes; anything past that is not transferred. */
	memset(win + WIN_INIT, 0, PVR_APPLE_G10P_INIT_SIZE);

	wr32(win, WIN_INIT + 0x18, fw_va(HEAP_X));	/* main context (confirmed) */
	wr32(win, WIN_INIT + 0x1c, fw_va(HEAP_T));	/* firmware context (confirmed) */
	wr32(win, WIN_INIT + 0x20, fw_va(HEAP_MAP_CTRL));	/* mapping-update ring (confirmed) */
	wr64(win, WIN_INIT + 0x8c, win_pa + WIN_DESC);	/* mem-desc page PA (confirmed) */
	wr32(win, WIN_INIT + 0x94, 1);			/* mem-desc count (confirmed) */
	/* the +0x24..+0x84 fields feed the firmware's address translation; contents unproven, zero */

	mem_desc(win, 0, FW_VA_HEAP, heap_pa, PVR_APPLE_G10P_HEAP_SIZE >> 12, 0);
}

static void build_main_context(u8 *heap)
{
	unsigned int i, k;

	/*
	 * 13 work-ring descriptors at X+0x00..0x67: an 8-byte object pointer
	 * and an 8-byte entries pointer each. Ring objects: consumer +0x00,
	 * synchronised index +0x10, producer +0x20 (all mod 256). The AGXG10P
	 * builder initialises consumer = sync = producer; do the same here.
	 * One of the host-created objects additionally carries a six-slot
	 * index block at +0x50..+0x110 mirrored at +0x30..+0xf0; apply the
	 * same to all 16 (candidate: which object is special is not proven).
	 */
	for (i = 0; i < 13; i++) {
		wr32(heap, HEAP_X + 0x08 * i, fw_va(ring_object(i)));
		wr32(heap, HEAP_X + 0x08 * i + 0x04, fw_va(ring_entries(i)));
	}
	wr32(heap, HEAP_X + 0x68, fw_va(HEAP_EVENT_CONTROL));	/* event ring */
	wr32(heap, HEAP_X + 0x6c, fw_va(HEAP_EVENT_ENTRIES));
	wr32(heap, HEAP_X + 0x78, fw_va(HEAP_SKU_CONTROL));		/* SKU trace ring */
	wr32(heap, HEAP_X + 0x7c, fw_va(HEAP_SKU_RECORDS));
	wr32(heap, HEAP_X + 0x80, fw_va(HEAP_FW_TRACE_CONTROL));	/* firmware trace ring */
	wr32(heap, HEAP_X + 0x84, fw_va(HEAP_FW_TRACE_RECORDS));
	wr32(heap, HEAP_X + 0xe0, fw_va(HEAP_UNIT_STATE_0));		/* per-engine unit states */
	wr32(heap, HEAP_X + 0xe4, fw_va(HEAP_UNIT_STATE_1));
	wr32(heap, HEAP_X + 0xe8, fw_va(HEAP_UNIT_STATE_2));
	wr32(heap, HEAP_X + 0xec, fw_va(HEAP_POWER_ENGINE));		/* power/engine state (~0x4190 bytes) */
	wr32(heap, HEAP_X + 0xf0, fw_va(HEAP_SCHEDULER));		/* work-dispatch scheduler */
	wr32(heap, HEAP_X + 0xf4, fw_va(HEAP_FW_CONFIG));		/* firmware config block */
	wr32(heap, HEAP_X + 0xfc, fw_va(HEAP_P));			/* device context */
	wr32(heap, HEAP_X + 0x100, fw_va(HEAP_STATUS_0));		/* fw-written word arrays (candidate) */
	wr32(heap, HEAP_X + 0x104, fw_va(HEAP_STATUS_1));

	for (i = 0; i < 16; i++) {
		u32 obj = i < 13 ? ring_object(i) :
			  i == 13 ? HEAP_EVENT_CONTROL :
			  i == 14 ? HEAP_SKU_CONTROL : HEAP_FW_TRACE_CONTROL;

		wr32(heap, obj + 0x00, 0);
		wr32(heap, obj + 0x10, 0);
		wr32(heap, obj + 0x20, 0);
		for (k = 0; k < 5; k++) {
			wr32(heap, obj + 0x50 + 0x30 * k, 0);
			wr32(heap, obj + 0x30 + 0x30 * k, 0);
		}
	}
}

/*
 * The mapping-update ring hangs directly off INIT+0x20 on G10P (the old
 * A10 V+0x455c container is gone). The firmware drains it from the
 * background work loop; entries are 16-byte descriptors of the same format
 * as the init descriptors, flags bit0 = present (1 map / 0 unmap), bit1 =
 * cache attr (1 -> 0x11b write-back, 0 -> 0x41b inner non-cacheable).
 */
static void build_mapping_ring(u8 *heap)
{
	wr32(heap, HEAP_MAP_CTRL + 0x0, fw_va(HEAP_MAP_INDEX));
	wr32(heap, HEAP_MAP_CTRL + 0x4, fw_va(HEAP_MAP_ENTRIES));
	wr32(heap, HEAP_MAP_INDEX + 0x0, 0);	/* read index */
	wr32(heap, HEAP_MAP_INDEX + 0x10, 0);	/* write index */
	/* the 256-entry array stays zeroed */
}

/*
 * T presets, verified against the AGXG10P init-data builder: it writes
 * T+0xb1bc = 1 and T+0x9170 = 1 unconditionally, T+0x04 = 7 (or 0 when
 * its feature flag 0x40000000 is set; we clear the flag), T+0x44 = 0x78
 * (meaning unconfirmed), and zeroes T+0x08/+0x10/+0x18/+0x1c/+0x50/+0x54.
 * Everything else in T is firmware-private.
 */
static void build_firmware_context(u8 *heap)
{
	wr32(heap, HEAP_T + 0x04, 0x7);
	wr32(heap, HEAP_T + 0x44, 0x78);
	wr32(heap, HEAP_T + 0x9170, 1);
	wr32(heap, HEAP_T + 0xb1bc, 1);
}

static void build_device_context(u8 *heap, u64 win_pa, u64 heap_pa, u64 gpu_root)
{
	unsigned int k;

	/*
	 * GPU address windows, read from the AGXG10P kext (kext stp/str block):
	 * 0x1400000000, 0xffc00000, 0x1100000000, 0x1100000000, 0x18ffff8000.
	 * These are not the A10 values. The two code windows (+0x10, +0x18)
	 * are powervr's USC code heap instead of the kext's 0x1100000000.
	 */
	wr64(heap, HEAP_P + 0x00, 0x1400000000ull);
	wr64(heap, HEAP_P + 0x08, 0xffc00000ull);
	wr64(heap, HEAP_P + 0x10, PVR_APPLE_G10P_CODE_BASE);
	wr64(heap, HEAP_P + 0x18, PVR_APPLE_G10P_CODE_BASE);
	wr64(heap, HEAP_P + 0x20, 0x18ffff8000ull);

	io_entry(heap, IO_HOST_RAM, win_pa, PVR_APPLE_G10P_WINDOW_ALLOC, 0);
	io_entry(heap, IO_RGX, RGX_PA, RGX_SIZE, 1);
	for (k = 1; k < IO_ENTRIES; k++) {
		if (k == IO_RGX)
			continue;
		io_entry(heap, k, heap_pa + HEAP_IO_RAM + 0x20000 * k, 0x20000, 1);
	}

	/* kext-preset */
	wr32(heap, HEAP_P + 0x8b8, 1);
	/* the 0x81 handler maps the RGX region with attr 0x21b */
	wr32(heap, HEAP_P + 0x688, (u32)RGX_PA);
	wr32(heap, HEAP_P + 0x68c, (u32)(RGX_PA >> 32));
	wr32(heap, HEAP_P + 0x694, RGX_SIZE);
	/*
	 * GPU page-table root, consumed by the firmware at fw 0x1c290 and
	 * copied to fw 0x32000+0x7e0/+0x7e4 as two 32-bit words (candidate):
	 * the firmware reads [P+0x162c] and [P+0x1630] with 32-bit loads.
	 * The kext stores an opaque 64-bit handle here directly; the driver's
	 * equivalent is the context-0 root physical address.
	 */
	wr64(heap, HEAP_P + 0x162c, gpu_root);
	/*
	 * Each engine's job slots (kext 0x3088c..0x308c8): (1 << n) - 1 for
	 * the GTP, FRG and CDM slot counts of the kext's GPU configuration
	 * (its +0x38c/+0x390/+0x394, printed as GTPSlots/FRGSlots/CDMSlots).
	 * The firmware (fw 0x197c0, 0xcc80) copies them into its engine table;
	 * with zero, no slot is ever queued for power-on (fw 0x3a80 walks
	 * [0x5d618]) and a queued job never starts. One slot per engine, as on
	 * the A10, until the counts are known. P+0x15f8 (flags) stays 0, as the
	 * kext leaves it.
	 */
	wr32(heap, HEAP_P + 0x1600, 1);
	wr32(heap, HEAP_P + 0x1604, 1);
	wr32(heap, HEAP_P + 0x1608, 1);
	/* kext constants the firmware reads at fw 0x197c0 */
	wr32(heap, HEAP_P + 0x1640, 1);
	wr32(heap, HEAP_P + 0x1644, 1);
	/*
	 * Per-context GPU page-table roots: T+0x914c is the fw VA of a u64 PA
	 * array, T+0x9150.. masks of the contexts besides 0. The scheduler
	 * (fw 0x19abe) writes context 0 and each masked one to RGX +0x17030
	 * (index) and +0x17038 (PFN); the firmware never sets the pointer.
	 */
	wr64(heap, HEAP_MMU_CTX, gpu_root);
	wr32(heap, HEAP_T + 0x914c, fw_va(HEAP_MMU_CTX));
	/*
	 * Per-context TLB generations, u32 each: fw 0x19cd4 compares word n
	 * with its own copy (the array at X+0x100) and, if they differ,
	 * invalidates; a change in bits 22 and up is a full invalidation. The
	 * firmware never sets the pointer.
	 */
	wr32(heap, HEAP_T + 0x9148, fw_va(HEAP_MMU_GEN));
}

static void write_work_entry(u8 *heap, u32 entry, u32 engine, u32 queue, u32 head, u8 slot)
{
	u32 i;

	for (i = 0; i < RING_ENTRY_STRIDE; i++)
		heap[entry + i] = 0;
	wr32(heap, entry + WORK_ENGINE, engine);
	wr32(heap, entry + WORK_QUEUE, fw_va(queue));
	wr32(heap, entry + WORK_HEAD, head);
	heap[entry + WORK_SLOT] = slot;
	wr32(heap, entry + WORK_FLAG, 1);
}

static void init_queue_lists(u8 *heap, u32 queue)
{
	wr32(heap, queue + QUEUE_CTX_LIST, fw_va(queue + QUEUE_CTX_HEAD));
	wr32(heap, queue + QUEUE_CTX_HEAD + 0x0, 0);
	wr32(heap, queue + QUEUE_CTX_HEAD + 0x4, fw_va(queue + QUEUE_CTX_HEAD));
}

static void build_compute_queue(u8 *heap)
{
	/* Compute work ring (ring 2): the reference job's entry, head 1 */
	write_work_entry(heap, ring_entries(2), 2, HEAP_QUEUE, 1, 0);

	wr32(heap, HEAP_QUEUE + 0x00, fw_va(HEAP_QUEUE_STATE));
	wr32(heap, HEAP_QUEUE + 0x04, fw_va(HEAP_CMD_RING));
	wr32(heap, HEAP_QUEUE + 0x0c, fw_va(HEAP_CP_POOL));	/* scheduling entries */
	wr32(heap, HEAP_QUEUE + 0x44, 1);			/* hardware unit mask */
	wr32(heap, HEAP_QUEUE + QUEUE_RUN, fw_va(HEAP_QUEUE + QUEUE_RUN_BLOCK));
	init_queue_lists(heap, HEAP_QUEUE);
	wr32(heap, HEAP_QUEUE_STATE + 0x50, 256);
	wr32(heap, HEAP_CMD_RING, fw_va(HEAP_COMPUTE_CMD));
}

/*
 * The G10P compute command (type 3, 0x2c0 bytes), as the AGXG10P kext fills
 * it (kext +0x15040, +0x43594) and the firmware reads it.
 */
#define CMD_TYPE		0x000u	/* 3: compute */
#define CMD_SEQ			0x004u	/* u64 job counter; must stay below the cancel threshold */
#define CMD_CONTEXT_ID		0x010u	/* RGX +0x10200 bits 8+ */
#define CMD_CTX_STATE		0x014u	/* fw VA of the context state (0x74+ bytes) */
#define CMD_REGS		0x068u	/* u64 RGX +0x14020, u64 +0x14000, u64 per unit +0x118d0 */
#define CMD_USEQ		0x1e8u	/* fw VA of the microsequence */
#define CMD_USEQ_SIZE		0x1ecu	/* its size, 64-byte aligned */
#define CMD_ALT			0x1f0u	/* non-zero: another start path (fw 0x104e0) */
#define CMD_STAMP0		0x26cu	/* per-slot stamp addresses */
#define CMD_STAMP1		0x270u
#define CMD_TOKEN		0x274u	/* bits 8..14: scheduling-pool entry */
#define CMD_SLOT		0x278u	/* u8 scheduling slot */
#define CMD_SKIP		0x2bcu	/* non-zero: the start and finalize skip the job */

/*
 * Context state, as the kext builds it (kext 0x16e78..0x16ef0). A job's
 * retirement (fw 0x65f6) walks the queue's context list and drops a
 * context once *CTX_IDLE_PTR == CTX_IDLE_VALUE (or a count at +0x10..+0x18
 * reaches +0xc); a null CTX_IDLE_PTR crashes the firmware. The kext points
 * it at a per-context buffer and writes 0 to CTX_IDLE_VALUE; here it points
 * at a zero word in the context state's own page.
 */
#define CTX_IDLE_PTR		0x00u	/* fw VA of a word that is 0 when idle */
#define CTX_ID			0x04u	/* kext: a per-context sequence number */
#define CTX_IDLE_VALUE		0x08u
#define CTX_IDLE_WORD		0x100u	/* in the context state's page */
/* the u64 cancel threshold StartCompute compares CMD_SEQ with */
#define CTX_CANCEL		0x6cu

#define SKU_START_COMPUTE	0x29u	/* 0x48 bytes */
#define SKU_WAIT_COMPUTE	0x101u	/* opcode 1, event 1 << 8 */
#define SKU_FINALIZE_COMPUTE	0x2au	/* 0x2c bytes */
#define SKU_END			0x40000018u

#define USEQ_SIZE		0x80u	/* 0x48 + 4 + 0x2c + 4, aligned to 64 */

/*
 * The microsequence ("SKU stream") of a compute job, as the kext's builder
 * (kext +0x432e4) emits it, without its optional timestamps. @cmd is the
 * command in the heap; @units is the unit-state array (X+0xe8) and
 * @channel a block of the channel's own.
 */
static void write_microsequence(u8 *heap, u32 useq, u32 cmd, u64 seq)
{
	u32 c = fw_va(cmd), units = fw_va(HEAP_UNIT_STATE_2), channel = fw_va(HEAP_UNIT_SHARED);
	u32 u = useq;

	wr32(heap, u + 0x00, SKU_START_COMPUTE);
	wr32(heap, u + 0x04, c + 0x18);
	wr32(heap, u + 0x08, c + CMD_REGS);
	wr32(heap, u + 0x0c, units);
	wr32(heap, u + 0x10, channel);
	wr32(heap, u + 0x14, rd32(heap, cmd + CMD_CONTEXT_ID));
	wr32(heap, u + 0x2c, c + CMD_ALT);
	wr32(heap, u + 0x38, c + CMD_SKIP);
	wr64(heap, u + 0x3c, seq);
	wr32(heap, u + 0x44, fw_va(HEAP_CTX_STATE) + CTX_CANCEL);
	u += 0x48;

	wr32(heap, u, SKU_WAIT_COMPUTE);
	u += 4;

	wr32(heap, u + 0x00, SKU_FINALIZE_COMPUTE);
	wr32(heap, u + 0x04, units);
	wr32(heap, u + 0x08, channel);
	wr32(heap, u + 0x0c, rd32(heap, cmd + CMD_CONTEXT_ID));
	wr32(heap, u + 0x10, c + CMD_ALT);
	wr32(heap, u + 0x1c, rd32(heap, cmd + CMD_STAMP1));
	wr32(heap, u + 0x20, rd32(heap, cmd + CMD_TOKEN));
	wr32(heap, u + 0x28, c + CMD_SKIP);
	u += 0x2c;

	wr32(heap, u, SKU_END);
}

/*
 * @stream: GPU VA of the CDM control stream, RGX +0x14000 (the kext's first
 * word of the userspace compute arguments). RGX +0x14020 and the per-unit
 * context buffers stay 0: their meaning is not known yet, and a
 * terminate-only stream needs neither.
 */
static void write_compute_command(u8 *heap, u32 cmd, u32 useq, u32 seq, u64 stream)
{
	wr32(heap, cmd + CMD_TYPE, 3);
	wr64(heap, cmd + CMD_SEQ, seq);
	wr32(heap, cmd + CMD_CTX_STATE, fw_va(HEAP_CTX_STATE));
	wr64(heap, cmd + CMD_REGS + 0x0, 0);
	wr64(heap, cmd + CMD_REGS + 0x8, stream);
	wr32(heap, cmd + CMD_USEQ, fw_va(useq));
	wr32(heap, cmd + CMD_USEQ_SIZE, USEQ_SIZE);
	wr32(heap, cmd + CMD_STAMP0, fw_va(HEAP_STAMP + 4));
	wr32(heap, cmd + CMD_STAMP1, fw_va(HEAP_STAMP));
	wr32(heap, cmd + CMD_TOKEN, seq);
	heap[cmd + CMD_SLOT] = 0;
	write_microsequence(heap, useq, cmd, seq);
}

static void build_compute_command(u8 *heap)
{
	/* Reference job 1 (the bring-up layout); the driver writes per-job slots */
	write_compute_command(heap, HEAP_COMPUTE_CMD, HEAP_USEQ, 1, PVR_APPLE_G10P_GPU_DATA);
	wr32(heap, HEAP_CTX_STATE + CTX_IDLE_PTR, fw_va(HEAP_CTX_STATE + CTX_IDLE_WORD));
	wr32(heap, HEAP_CTX_STATE + CTX_ID, 1);
	wr32(heap, HEAP_CTX_STATE + CTX_IDLE_VALUE, 0);
	wr32(heap, HEAP_CTX_STATE + CTX_IDLE_WORD, 0);
	/* No cancel: every job counter is below it */
	wr64(heap, HEAP_CTX_STATE + CTX_CANCEL, ~0ull);
}

void pvr_apple_g10p_build(u8 *win, u64 win_pa, u8 *heap, u64 heap_pa, u64 gpu_root)
{
	build_init_page(win, win_pa, heap_pa);
	build_main_context(heap);
	build_device_context(heap, win_pa, heap_pa, gpu_root);
	build_firmware_context(heap);
	build_mapping_ring(heap);
	build_compute_queue(heap);
	build_compute_command(heap);
}

/*
 * Queue compute job @seq (1, 2, ...): its slot, command-ring entry @seq - 1 and
 * work-ring descriptor. The caller then sets the producer index to @seq and
 * rings the doorbell; completion shows as @seq in the stamp.
 */
void pvr_apple_g10p_write_compute_job(u8 *heap, u32 seq, u64 stream, u64 ctx_state)
{
	u32 slot = HEAP_JOBS + ((seq - 1) % JOB_SLOTS) * JOB_STRIDE;
	u32 work = ring_entries(2) + ((seq - 1) % RING_ENTRIES) * RING_ENTRY_STRIDE;
	u32 i;

	for (i = 0; i < JOB_STRIDE; i++)
		heap[slot + i] = 0;
	write_compute_command(heap, slot + JOB_CMD, slot + JOB_USEQ, seq, stream);

	wr32(heap, HEAP_CMD_RING + 4 * ((seq - 1) % RING_ENTRIES), fw_va(slot + JOB_CMD));
	write_work_entry(heap, work, 2, HEAP_QUEUE, seq % RING_ENTRIES, 0);
}

/*
 * The geometry (TA) queue: work ring 0, a queue in scheduling slot 1 and its
 * own command ring and scheduling entries. The firmware takes the engine from
 * the ring (0 geometry, 1 fragment, 2 compute; one triple per priority) and
 * dispatches command type 0, whose microsequence is at +0x464.
 */
void pvr_apple_g10p_build_ta(u8 *heap)
{
	wr32(heap, HEAP_TA_QUEUE + 0x00, fw_va(HEAP_TA_QUEUE_STATE));
	wr32(heap, HEAP_TA_QUEUE + 0x04, fw_va(HEAP_TA_CMD_RING));
	wr32(heap, HEAP_TA_QUEUE + 0x0c, fw_va(HEAP_TA_POOL));
	wr32(heap, HEAP_TA_QUEUE + 0x44, 1);		/* hardware unit mask */
	wr32(heap, HEAP_TA_QUEUE + QUEUE_RUN, fw_va(HEAP_TA_STATUS));	/* target unverified on G10P */
	init_queue_lists(heap, HEAP_TA_QUEUE);
	wr32(heap, HEAP_TA_QUEUE_STATE + 0x50, 256);
}

/* Scratch words of the geometry job */
#define TA_SKIP			0x00	/* StartTA w7: non-zero skips the job */
#define TA_RESUME		0x10	/* StartTA w16: 0 = fresh parameter state */
#define TA_RESUME2		0x20
#define TA_CANCEL		0x30	/* StartTA w24: cancel threshold {lo, hi} */
#define TA_CHANNEL		0x40	/* StartTA w6: channel record */
#define TA_STAMP		0x80	/* completion stamp the finalize step writes */
#define TA_SLOT		1	/* scheduling slot; compute uses 0 */

/*
 * Queue geometry job @seq: one parameter-manager slot, StartTA, wait for
 * TA_FINISHED / TA_TERMINATE / PM_OUT_OF_MEMORY, FinalizeTA, End. Finalize
 * writes @seq to the geometry stamp (pvr_apple_g10p_ta_stamp_offset()).
 */
void pvr_apple_g10p_write_ta_job(u8 *heap, u32 seq, const struct pvr_apple_g10p_ta_job *job)
{
	u32 cmd = HEAP_TA_CMD, useq = HEAP_TA_USEQ, sc = HEAP_TA_SCRATCH;
	u32 fl = HEAP_TA_FREE_LIST, slot = HEAP_TA_PM_SLOT;
	u32 work = ring_entries(0) + ((seq - 1) % RING_ENTRIES) * RING_ENTRY_STRIDE;
	u32 i;

	for (i = HEAP_TA_CMD; i < HEAP_TA_PM_HEADER + 0x100; i++)
		heap[i] = 0;
	for (i = 0; i < 8; i++)
		wr32(heap, HEAP_TA_REGS32 + 4 * i, job->regs32[i]);
	for (i = 0; i < 28; i++)
		wr64(heap, HEAP_TA_REGS64 + 8 * i, job->regs64[i]);
	wr32(heap, sc + TA_CANCEL, 0xffffffff);
	wr32(heap, sc + TA_CANCEL + 4, 0xffffffff);

	/*
	 * Free list, pre-filled: the kext starts with an empty stack (top ~0) and
	 * lets the firmware grow it from 128 KiB blocks; a full stack needs no
	 * growing. +0x18 is the stack base, +0x24/+0x40 bottom and top.
	 */
	wr64(heap, fl + 0x18, job->free_list);
	wr32(heap, fl + 0x20, job->free_list_pages * 4);
	wr32(heap, fl + 0x24, 0);
	wr32(heap, fl + 0x28, job->free_list_pages / 32);
	wr32(heap, fl + 0x3c, fw_va(HEAP_TA_PM_STATE));
	wr32(heap, fl + 0x40, job->free_list_pages - 1);
	wr32(heap, fl + 0x50, fw_va(HEAP_TA_PM_STATE + 0x40));

	/* Parameter-manager slot: macrotile list, macrotile array, VHEAP table */
	wr64(heap, slot + 0xa0, job->mlist);
	wr64(heap, slot + 0xa8, job->mtile_array);
	wr64(heap, slot + 0xb0, job->vheap_table);
	wr32(heap, slot + 0xb8, job->skip);
	wr32(heap, slot + 0xc0, fw_va(HEAP_TA_PM_HEADER + 0x40));

	/* Command: type 0, context id 0, free list 0 */
	wr32(heap, cmd + 0x000, 0);
	wr32(heap, cmd + 0x00c, 0);
	wr32(heap, cmd + 0x014, fw_va(HEAP_TA_CONTEXT));
	wr32(heap, cmd + 0x018, 0);
	wr32(heap, cmd + 0x020, fw_va(fl));
	wr32(heap, cmd + 0x024, fw_va(slot));
	wr32(heap, cmd + 0x464, fw_va(useq));
	wr32(heap, cmd + 0x468, 0xb0);
	/*
	 * Scheduling descriptor (compute: +0x26c): +0x558 token, whose bits
	 * 8-14 select the scheduling entry, and +0x55c the scheduling slot, which
	 * must match the work-ring entry's.
	 */
	wr32(heap, cmd + 0x550, fw_va(sc + TA_STAMP));
	wr32(heap, cmd + 0x558, seq & 0xff);
	heap[cmd + 0x55c] = TA_SLOT;
	wr32(heap, cmd + 0x568, seq);

	/* StartTA (26 words) */
	wr32(heap, useq + 0x00, 5);
	wr32(heap, useq + 0x04, fw_va(HEAP_TA_REGS32));
	wr32(heap, useq + 0x08, fw_va(HEAP_TA_REGS64));
	wr32(heap, useq + 0x0c, fw_va(fl));
	wr32(heap, useq + 0x10, fw_va(slot));
	wr32(heap, useq + 0x14, fw_va(HEAP_UNIT_STATE_0) + 4);
	wr32(heap, useq + 0x18, fw_va(sc + TA_CHANNEL));
	wr32(heap, useq + 0x1c, fw_va(sc + TA_SKIP));
	wr32(heap, useq + 0x40, fw_va(sc + TA_RESUME));
	wr32(heap, useq + 0x44, fw_va(sc + TA_RESUME2));
	wr32(heap, useq + 0x50, seq);
	wr32(heap, useq + 0x60, fw_va(sc + TA_CANCEL));
	/* Wait: TA_FINISHED | TA_TERMINATE | PM_OUT_OF_MEMORY (event bits 5-7) */
	wr32(heap, useq + 0x68, 0xe0 << 6);
	/* FinalizeTA (15 words) */
	wr32(heap, useq + 0x6c, 6);
	wr32(heap, useq + 0x70, fw_va(slot));
	wr32(heap, useq + 0x74, fw_va(fl));
	wr32(heap, useq + 0x78, fw_va(HEAP_UNIT_STATE_0) + 4);
	wr32(heap, useq + 0x7c, fw_va(sc + TA_CHANNEL));
	wr32(heap, useq + 0x80, fw_va(sc + TA_SKIP));
	wr32(heap, useq + 0x8c, fw_va(sc + TA_RESUME));
	wr32(heap, useq + 0x94, seq);
	wr32(heap, useq + 0x98, fw_va(HEAP_STAMP + 0x10));	/* stamp address */
	wr32(heap, useq + 0x9c, seq);				/* stamp value */
	wr32(heap, useq + 0xa0, 0x3c);				/* to End on a store */
	wr32(heap, useq + 0xa4, fw_va(HEAP_TA_PM_STATE + 0x80));
	/* End */
	wr32(heap, useq + 0xa8, 2);

	wr32(heap, HEAP_TA_CMD_RING + 4 * ((seq - 1) % RING_ENTRIES), fw_va(cmd));
	write_work_entry(heap, work, 0, HEAP_TA_QUEUE, seq % RING_ENTRIES, TA_SLOT);
}

/* The fragment (3D) queue: work ring 1, scheduling slot 2, command type 1 */
void pvr_apple_g10p_build_3d(u8 *heap)
{
	wr32(heap, HEAP_3D_QUEUE + 0x00, fw_va(HEAP_3D_QUEUE_STATE));
	wr32(heap, HEAP_3D_QUEUE + 0x04, fw_va(HEAP_3D_CMD_RING));
	wr32(heap, HEAP_3D_QUEUE + 0x0c, fw_va(HEAP_3D_POOL));
	wr32(heap, HEAP_3D_QUEUE + 0x44, 1);		/* hardware unit mask */
	wr32(heap, HEAP_3D_QUEUE + QUEUE_RUN, fw_va(HEAP_3D_STATUS));	/* target unverified on G10P */
	init_queue_lists(heap, HEAP_3D_QUEUE);
	wr32(heap, HEAP_3D_QUEUE_STATE + 0x50, 256);
}

/* Scratch words of the fragment job (Start3D/Finalize3D pointer arguments) */
#define F_PARTIAL		0x00	/* Start3D w5, w6: partial render / resume */
#define F_PARTIAL2		0x10
#define F_SKIP			0x20	/* Start3D w7, Finalize3D w8 */
#define F_CHANNEL		0x30
#define F_WAIT			0x40	/* Start3D w18: non-zero defers the kick */
#define F_COUNTER		0x50	/* Finalize3D w5: {count, ..., +0x10, +0x14} */
#define F_CANCEL		0x70	/* Start3D w28: cancel threshold {lo, hi} */
#define F_STAMP			0x80
#define F_SLOT			2

/*
 * Queue fragment job @seq on the geometry job's parameter-manager slot:
 * Start3D, wait for PIXELBE_END_RENDER, Finalize3D, End. Finalize writes @seq
 * to the fragment stamp (pvr_apple_g10p_3d_stamp_offset()). The command
 * holds its register blocks itself, at +0x68 (64-bit) and +0x3b0 (32-bit),
 * as the iPadOS kext lays it out.
 */
void pvr_apple_g10p_write_3d_job(u8 *heap, u32 seq, const struct pvr_apple_g10p_3d_job *job)
{
	u32 cmd = HEAP_3D_CMD, useq = HEAP_3D_USEQ, sc = HEAP_3D_SCRATCH;
	u32 work = ring_entries(1) + ((seq - 1) % RING_ENTRIES) * RING_ENTRY_STRIDE;
	u32 units = fw_va(HEAP_UNIT_STATE_1) + 8, slot = fw_va(HEAP_TA_PM_SLOT);
	u32 i;

	for (i = HEAP_3D_CMD; i < HEAP_3D_CONTEXT + 0x100; i++)
		heap[i] = 0;
	for (i = 0; i < 18; i++)
		wr32(heap, cmd + 0x3b0 + 4 * i, job->regs32[i]);
	for (i = 0; i < 29; i++)
		wr64(heap, cmd + 0x68 + 8 * i, job->regs64[i]);
	wr32(heap, sc + F_CANCEL, 0xffffffff);
	wr32(heap, sc + F_CANCEL + 4, 0xffffffff);

	/*
	 * Command: type 1, microsequence at +0x14, context at +0x1c; free list
	 * and parameter-manager slot at +0x20/+0x24, as geometry's, which the
	 * dispatcher reads when the job retires.
	 */
	wr32(heap, cmd + 0x000, 1);
	wr32(heap, cmd + 0x020, fw_va(HEAP_TA_FREE_LIST));
	wr32(heap, cmd + 0x024, fw_va(HEAP_TA_PM_SLOT));
	wr32(heap, cmd + 0x014, fw_va(useq));
	wr32(heap, cmd + 0x018, 0xc8);
	wr32(heap, cmd + 0x01c, fw_va(HEAP_3D_CONTEXT));
	/* Scheduling descriptor, as geometry's +0x550 block */
	wr32(heap, cmd + 0x89c, fw_va(sc + F_STAMP));
	wr32(heap, cmd + 0x8a4, seq & 0xff);
	heap[cmd + 0x8a8] = F_SLOT;
	wr32(heap, cmd + 0x8b4, seq);

	/* Start3D (29 words) */
	wr32(heap, useq + 0x00, 7);
	wr32(heap, useq + 0x04, fw_va(cmd + 0x3b0));
	wr32(heap, useq + 0x08, fw_va(cmd + 0x68));
	wr32(heap, useq + 0x0c, slot);
	wr32(heap, useq + 0x10, units);
	wr32(heap, useq + 0x14, fw_va(sc + F_PARTIAL));
	wr32(heap, useq + 0x18, fw_va(sc + F_PARTIAL2));
	wr32(heap, useq + 0x1c, fw_va(sc + F_SKIP));
	wr32(heap, useq + 0x20, fw_va(sc + F_CHANNEL));
	wr32(heap, useq + 0x24, fw_va(cmd));
	wr32(heap, useq + 0x48, fw_va(sc + F_WAIT));
	wr32(heap, useq + 0x4c, fw_va(cmd + 0x8c0));
	wr32(heap, useq + 0x64, seq);
	wr32(heap, useq + 0x70, fw_va(sc + F_CANCEL));
	/* Wait: PIXELBE_END_RENDER (event bit 3) */
	wr32(heap, useq + 0x74, 0x8 << 6);
	/* Finalize3D (19 words) */
	wr32(heap, useq + 0x78, 8);
	wr32(heap, useq + 0x7c, seq);
	wr32(heap, useq + 0x80, fw_va(HEAP_STAMP + 0x20));	/* stamp address */
	wr32(heap, useq + 0x84, seq);				/* stamp value */
	wr32(heap, useq + 0x88, slot);
	wr32(heap, useq + 0x8c, fw_va(sc + F_COUNTER));
	wr32(heap, useq + 0x90, 1);
	wr32(heap, useq + 0x94, units);
	wr32(heap, useq + 0x98, fw_va(sc + F_SKIP));
	wr32(heap, useq + 0x9c, fw_va(sc + F_PARTIAL));
	wr32(heap, useq + 0xa0, fw_va(sc + F_CHANNEL));
	wr32(heap, useq + 0xa4, fw_va(cmd));
	wr32(heap, useq + 0xac, fw_va(cmd + 0x8c0));
	wr32(heap, useq + 0xbc, 0x4c);				/* to End */
	wr32(heap, useq + 0xc0, fw_va(cmd + 0x8f0));
	/* End */
	wr32(heap, useq + 0xc4, 2);

	wr32(heap, HEAP_3D_CMD_RING + 4 * ((seq - 1) % RING_ENTRIES), fw_va(cmd));
	write_work_entry(heap, work, 1, HEAP_3D_QUEUE, seq % RING_ENTRIES, F_SLOT);
}

/*
 * The producer index of a work ring after job @seq: ring indices wrap at the
 * ring size (the firmware's own indices do), sequence numbers do not.
 */
u32 pvr_apple_g10p_ring_index(u32 seq)
{
	return seq % RING_ENTRIES;
}

/* Work ring @ring's object: consumer at +0x00, sync at +0x10, producer at +0x20 */
u32 pvr_apple_g10p_ring_indices_offset(unsigned int ring)
{
	return ring_object(ring);
}

/*
 * The firmware's event ring: it posts an event per completion at the
 * producer index (+0x20) and spins while the ring is full, i.e. while its
 * next index equals the host's consumer index (+0x00).
 */
/* Event @i (0-255) of the firmware's event ring: 0x24 bytes */
u32 pvr_apple_g10p_event_entry(unsigned int i)
{
	return HEAP_EVENT_ENTRIES + 0x24 * (i % 256);
}

u32 pvr_apple_g10p_event_consumer(void)
{
	return HEAP_EVENT_CONTROL;
}

u32 pvr_apple_g10p_event_producer(void)
{
	return HEAP_EVENT_CONTROL + 0x20;
}

u32 pvr_apple_g10p_3d_stamp_offset(void)
{
	return HEAP_STAMP + 0x20;
}

u32 pvr_apple_g10p_3d_producer(void)
{
	return ring_object(1) + 0x20;	/* ring 1 producer index */
}

u32 pvr_apple_g10p_ta_producer(void)
{
	return ring_object(0) + 0x20;	/* ring 0 producer index */
}

u32 pvr_apple_g10p_ta_stamp_offset(void)
{
	return HEAP_STAMP + 0x10;
}

/*
 * GPU context 0's page-table root, where the firmware loads it from at
 * power-up (fw 0x19abe: root[0] of T+0x914c into RGX +0x17030/+0x17038)
 * and P+0x162c, which its power manager copies (fw 0x1c290).
 */
void pvr_apple_g10p_set_root(u8 *heap, u64 root)
{
	wr64(heap, HEAP_MMU_CTX, root);
	wr64(heap, HEAP_P + 0x162c, root);
}

u32 pvr_apple_g10p_mmu_root_offset(void)
{
	return HEAP_P + 0x162c;	/* context-0 GPU page-table root; see build_device_context() */
}

u32 pvr_apple_g10p_mmu_gen_offset(void)
{
	return HEAP_MMU_GEN;	/* context 0 */
}

u32 pvr_apple_g10p_ready_offset(void)
{
	/* candidate: written by the post-init task; not hardware-proven */
	return HEAP_T + 0xb188;
}

u32 pvr_apple_g10p_init_offset(void)
{
	return WIN_INIT;
}

u32 pvr_apple_g10p_compute_producer(void)
{
	return ring_object(2) + 0x20;	/* ring 2 producer index */
}

u32 pvr_apple_g10p_stamp_offset(void)
{
	return HEAP_STAMP + 4;
}
