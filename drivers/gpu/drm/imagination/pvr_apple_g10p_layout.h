/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple A11 (T8015) G10P GPU firmware memory layout; see pvr_apple_g10p_layout.c.
 *
 * Hardware: the A11 GPU is G10P, the generation after the A10's G9P; both run
 * Apple's GFX firmware ("gfx-t8015.bin") on an A7 IOP ("gfx-kf") with an
 * RTKit/AGX-ring protocol and power the core through the "Fender" block.
 *
 * The layout is derived from the G10P firmware image and from the AGXG10P
 * kext, not from the A10 build. Values that are reverse-engineered but not
 * hardware-verified are tagged "candidate" in the comments; do not treat
 * them as confirmed.
 */

#ifndef PVR_APPLE_G10P_LAYOUT_H
#define PVR_APPLE_G10P_LAYOUT_H

#include <linux/types.h>

#define PVR_APPLE_G10P_WINDOW_SIZE	0x100000u	/* IOP window: image, RTKit, init, descriptors */
/* window buffer: the window, then host RAM for IO entry 0 (fw writes +0x110000) */
#define PVR_APPLE_G10P_WINDOW_ALLOC	0x200000u
#define PVR_APPLE_G10P_FW_RUNTIME	0x8f000u	/* image + firmware runtime data */
#define PVR_APPLE_G10P_JOB_SLOTS	16u		/* compute jobs in flight: per-job heap slots */
#define PVR_APPLE_G10P_HEAP_SIZE	0x400000u	/* host heap; mapped whole by one descriptor */

/*
 * gpu_root: physical address of the context-0 GPU page-table root.
 * The heap must be zeroed before the call.
 */
void pvr_apple_g10p_build(u8 *win, u64 win_pa, u8 *heap, u64 heap_pa, u64 gpu_root);

/* GPU virtual addresses the compute command and its CDM arguments use */
#define PVR_APPLE_G10P_GPU_DATA	0x200000ull	/* stream at +0, PDS HALT at +0x1000 */
/*
 * The 4 GiB window USC code and ESL programs are addressed in by 32 bits
 * (P+0x10/+0x18, the CDM record's word 1, LoadShader): powervr's USC code
 * heap (PVR_APPLE_USCCODE_HEAP_BASE), so that userspace can place them.
 */
#define PVR_APPLE_G10P_CODE_BASE	0x2c00000000ull
void pvr_apple_g10p_write_compute_job(u8 *heap, u32 seq, u64 stream, u64 ctx_state);
/* A geometry (TA) job; see pvr_apple_g10p_write_ta_job() */
struct pvr_apple_g10p_ta_job {
	u32 regs32[8];		/* cmd +0x3b4: TE_PSG, 0x10130, PPP_CTRL, PPP_SCREEN, TE_SCREEN, MTILE1/2, stride */
	u64 regs64[11];		/* cmd +0x30: r64_0, wclamp, rgn_hdr, tpc, tile_mode, sample_pos, ctx[2], r64_8, call_stack, vdm_base */
	u64 units[3];		/* cmd +0x88: per-unit buffers */
	u64 free_list;		/* GPU address of the free stack (u32 page numbers) */
	u32 free_list_pages;
	u64 fl_buf[2];		/* free list +0x38 / +0x58 scratch buffers */
	u64 mlist, mtile_array, vheap_table;
	bool joint;		/* emit monotonic DAG token for firmware-side 3D wait */
	bool shared_fl;		/* share one per-VM free list across both scene slots */
	u32 fl_id;		/* firmware free-list id */
	u8 scene;		/* scene record slot (0 or 1) */
};

void pvr_apple_g10p_build_ta(u8 *heap);
void pvr_apple_g10p_write_ta_job(u8 *heap, u32 seq, const struct pvr_apple_g10p_ta_job *job);
u32 pvr_apple_g10p_ta_stamp_offset(void);

/* A fragment (3D) job; see pvr_apple_g10p_write_3d_job() */
struct pvr_apple_g10p_3d_job {
	u32 regs32[15];		/* cmd +0x3b0: EOT[2], line[6], mtile_size, tib, bgdepth, bgvals, 0x15358, 0, 0 */
	u64 regs64[19];		/* cmd +0x68: tile_mode, bg[2], sample_pos, scissor, dbias, oclqry, zlsctl, 0x15048, zls, rgn, sls, 0x15328[4], mtile, isp_rgn, 0x10038 */
	u64 units[3];		/* cmd +0x100: per-unit buffers */
	bool joint;		/* prepend type-4 stamp wait on TA and alternate 3D record slots */
	bool shared_fl;		/* share one per-VM free list across both scene slots */
	u32 wait_ta_seq;	/* TA sequence number to wait for when @joint is set */
	u32 fl_id;		/* firmware free-list id */
	u8 scene;		/* TA scene slot (0 or 1) holding this job's PM state */
};

void pvr_apple_g10p_build_3d(u8 *heap);
void pvr_apple_g10p_write_3d_job(u8 *heap, u32 seq, const struct pvr_apple_g10p_3d_job *job);
u32 pvr_apple_g10p_ring_indices_offset(unsigned int ring);
u32 pvr_apple_g10p_3d_stamp_offset(void);
u32 pvr_apple_g10p_3d_retired_offset(void);
/* Heap offset of the context-0 GPU page-table root pair, P+0x162c/+0x1630 */
u32 pvr_apple_g10p_mmu_root_offset(void);
void pvr_apple_g10p_set_root(u8 *heap, u64 root);
u32 pvr_apple_g10p_mmu_gen_offset(void);
u32 pvr_apple_g10p_event_consumer(void);
u32 pvr_apple_g10p_event_producer(void);
u32 pvr_apple_g10p_event_entry(unsigned int i);
u32 pvr_apple_g10p_fault_record(void);
u32 pvr_apple_g10p_init_offset(void);
u32 pvr_apple_g10p_compute_producer(void);
/*
 * Heap offset of the word the firmware sets to 1 once it accepted the init
 * data ("firmware init finished", T+0xb188).
 */
u32 pvr_apple_g10p_ready_offset(void);
u32 pvr_apple_g10p_stamp_offset(void);

#endif /* PVR_APPLE_G10P_LAYOUT_H */
