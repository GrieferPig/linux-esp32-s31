/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Apple VXD (Imagination MSVDX) video decoder driver
 *
 * Driver for the S8000/S8003 "VXD" block: PowerVR MSVDX with the resident
 * DEVA (MTX) firmware, following the iOS 16.7.10 AppleD5500 kext, and for
 * the S5L8950X (A6) "VXD390": the classic MSVDX host map with the "FSA"
 * firmware, following the iOS 8.4.1 AppleVXD390 kext (the MSVDX family
 * below, docs/video/n42-vxd-port-spec-20261203.md):
 *
 *   - core identity and the core's own GART (apple-vxd-core.c, -gart.c)
 *   - DEVA firmware boot on the MTX (apple-vxd-fw.c)
 *   - host<->firmware mailbox: ring geometry, 0x80 init message, push,
 *     IRQ drain, fences (apple-vxd-mbox.c)
 *   - command buffers and their encoders (apple-vxd-cmdbuf.c, -cmd.c)
 *   - the V4L2 stateless node (apple-vxd-v4l2.c) and its codec units:
 *     H.264 (apple-vxd-h264*.c) and HEVC (apple-vxd-hevc*.c)
 *
 * [E] marks facts taken from the kext.
 */
#ifndef __APPLE_VXD_H__
#define __APPLE_VXD_H__

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <media/media-device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-v4l2.h>

#include "apple-vxd-cmd.h"
#include "apple-vxd-hevc-cmd.h"
#include "apple-vxd-regs.h"

#define APPLE_VXD_DRV_NAME		"apple-vxd"
#define APPLE_VXD_FW_NAME		"apple/vxd-deva.bin"
#define APPLE_VXD390_FW_NAME		"apple/vxd390-fsa.bin"
#define APPLE_VXD_FW_MAX_WORDS		0x10000
/* A7 and A8: AppleVXD393's FSA image, text and data laid out as in MTX RAM. */
#define APPLE_VXD_FSA_FW_NAME		"apple/vxd-fsa.bin"

struct firmware;
struct gen_pool;

/*
 * DT advertises h264-playback-level = 42: H.264 level 4.2, 1920x1088 [E].
 * Tile decode exists (H264DecoderSupportsTileDecode = true) and could lift
 * the pixel bound, but that path is not explored yet.
 */
#define APPLE_VXD_MIN_PIC_W		16
#define APPLE_VXD_MIN_PIC_H		16
#define APPLE_VXD_MAX_PIC_W		1920
#define APPLE_VXD_MAX_PIC_H		1088

/* Output image formats: the stream's chroma format and bit depth. */
enum apple_vxd_image_fmt {
	APPLE_VXD_IMG_FMT_ANY = 0,
	APPLE_VXD_IMG_FMT_420_8BIT,
	APPLE_VXD_IMG_FMT_420_10BIT,
	APPLE_VXD_IMG_FMT_422_8BIT,
	APPLE_VXD_IMG_FMT_444_8BIT,
};

/* One per codec unit (H.264, HEVC). */
#define APPLE_VXD_MAX_CODED_FMTS	2

/*
 * Where a core keeps its message rings and host interrupt.  The A9 and
 * later (PVDEC, DEVA firmware) and A7/A8 (MSVDX, FSA firmware) run the
 * same ring protocol through different registers; an MSVDX header counts
 * bytes, not words, and an MSVDX message never wraps the ring.
 */
struct apple_vxd_comms {
	u32 to_host_ring;
	u32 to_host_rd;
	u32 to_host_wr;
	u32 to_mtx_ring;
	u32 to_mtx_rd;
	u32 to_mtx_wr;
	u32 doorbell;
	u32 irq_status;
	u32 irq_clear;
	u32 irq_enable;
	u32 irq_msg;
};

/* SoC variant data (compatible table). */
struct apple_vxd_variant {
	const struct apple_vxd_comms *comms;
	const char *fw_name;
	unsigned int vxd_version;	/* ADT "vxd-version" */
	bool msvdx;			/* A7/A8: AppleVXD393's classic MSVDX */
	/*
	 * A6: AppleVXD390's classic MSVDX. It shares the comms block and the
	 * mailbox rules with the A7/A8 (vxd_classic_mbox()), but boots by a
	 * firmware DMA, has a 32-bit GART with a device-VA window filled by
	 * an allocator, and its own H.264 command stream.
	 */
	bool vxd390;
	/* A6: the device-VA window the allocator hands out, [start, end). */
	u32 va_start;
	u32 va_end;
	bool sg_frames;			/* vb2 SG buffers in a separate GART window */
	u32 num_gart_pts;		/* max page tables (1024 = 4 GiB) */
	bool hevc_supported;
	bool has_integration;		/* second reg range, see VXD_INTEG_CTRL */
	/* Pixel pipes to decode on at once, at most what CORE_ID reports. */
	unsigned int pipes;
	/* HEVC buffer multiplier and command quirks; zero leaves HEVC off. */
	struct apple_vxd_hevc_caps hevc;
};

/*
 * The core's own two-level "GART" (there is no DART on this node): a 1024
 * entry directory of 4 KiB page tables covering 4 GiB of device address
 * space, entries beyond the mapped page tables pointing at a dummy page.
 *
 * GART pages are always 4 KiB, whatever the kernel page size (the device
 * kernel runs 16 KiB pages).  Entries are ((PA >> 8) & 0xfffffff0) | 1,
 * computed on the full 40-bit physical address exactly as
 * AppleD5500::initialize_gart does [E]: DRAM sits at 0x8_0000_0000 here,
 * so truncating to 32 bits first would point every entry below DRAM.
 *
 * The directory is 64 KiB aligned: Apple allocates it that way
 * (withOptions(0x403, 0x1000, alignment 0x10000)) because the decode
 * message carries (MMU_DIR_ADR value & ~0xff) | hwContextID in one word
 * (SubmitCommandBufferInternal, ds-vxd-decode-protocol.md correction).
 *
 * Except for SG frames we map the low 32 bits of each DMA address: VA
 * == dma_addr & 0xffffffff for the 4 GiB VXD VA space on this device, and
 * the mapped page tables (indices 0..num_gart_pts) cover it.
 */
#define VXD_GART_PAGE_SHIFT		12
#define VXD_GART_PAGE_SIZE		BIT(VXD_GART_PAGE_SHIFT)
#define VXD_GART_DIR_ENTRIES		1024
#define VXD_GART_PT_ENTRIES		1024
#define VXD_GART_PT_SIZE		(VXD_GART_PT_ENTRIES * sizeof(u32))
#define VXD_GART_DIR_ALIGN		SZ_64K
#define VXD_GART_PA_BITS		40
#define VXD_GART_PTE_VALID		BIT(0)
#define VXD_GART_PTE(phys)		(((u32)((u64)(phys) >> 8) & 0xfffffff0) | \
					 VXD_GART_PTE_VALID)

struct apple_vxd_mapping {
	struct list_head list;
	dma_addr_t dma;
	size_t size;
	u32 va;				/* address in the VXD GART */
	bool from_sg_pool;
};

/*
 * A coherent DMA buffer whose bus address is aligned beyond PAGE_SIZE.
 * dma_alloc_coherent() makes no alignment promise past the page, so the
 * buffer is over-allocated when the first try is misaligned.
 */
struct apple_vxd_dma_buf {
	void *vaddr;			/* aligned CPU address */
	dma_addr_t dma;			/* aligned bus address */
	size_t size;			/* usable bytes from vaddr */
	void *raw_vaddr;		/* what dma_free_coherent() needs */
	dma_addr_t raw_dma;
	size_t raw_size;
};

/* A zeroed, GART-mapped buffer the core reads or writes (decode context). */
struct apple_vxd_dev_buf {
	struct apple_vxd_dma_buf mem;
	struct apple_vxd_mapping map;
	u32 va;				/* device address of mem.vaddr */
};

struct apple_vxd_gart {
	struct gen_pool *sg_pool;
	struct mutex lock;		/* serializes table updates */
	struct apple_vxd_dma_buf dir_buf; /* directory, 64 KiB aligned */
	u32 *dir;			/* directory table, VXD_GART_DIR_ENTRIES */
	dma_addr_t dir_dma;
	u32 *dummy;			/* unmapped VAs resolve here */
	dma_addr_t dummy_dma;
	u32 *fallback_pt;		/* leaf PT filled with dummy_dma PTEs */
	dma_addr_t fallback_pt_dma;
	u32 **pt_groups;		/* lazily allocated PAGE_SIZE PT chunks */
	dma_addr_t *pt_dmas;
	u32 num_pts;
	u32 num_groups;
	struct list_head mappings;	/* every live apple_vxd_mapping */
	/* MSVDX allocates device addresses inside its 512 MiB window. */
	struct gen_pool *va_pool;
	/*
	 * Set by every map/unmap.  Apple rewrites 0x1008 = 0xf00 before the
	 * next decode submit when its GART changed (AppleD5500+0x27a0 [E]);
	 * the decode submit path consumes and clears it.
	 */
	bool dirty;
};

/*
 * One message ring as published by the firmware after the ready magic:
 * word i lives at VXD_RING_WINDOW + base + 4 * i.  Read once per boot,
 * validated against the MMIO window, never trusted beyond it.
 */
struct apple_vxd_ring {
	u32 window;			/* core_off + VXD_RING_WINDOW */
	u32 base;			/* byte offset from VXD_RING_WINDOW */
	u32 cap;			/* capacity in words */
};

/* Where a pushed message sits in TO_MTX, for the consumption check. */
struct apple_vxd_msg_ticket {
	u32 start;			/* write index before the push */
	u32 nwords;
	u32 end;			/* write index after the push */
};

/*
 * Fence tracking.  The fence is the 16-bit tag in w0[31:16] of every
 * message; the firmware echoes it in the 0xc0 completion.  Apple builds it
 * as (submission << 4) | (packet * 2 & 0xe) | core (0xfffffff00628a8d4
 * [E]), and routes completions to core (fence & 1).  A slot is armed
 * before the push and signalled from the IRQ drain.
 */
#define APPLE_VXD_NUM_FENCES		16

enum apple_vxd_fence_state {
	APPLE_VXD_FENCE_FREE = 0,
	APPLE_VXD_FENCE_ARMED,		/* message pushed, completion pending */
	APPLE_VXD_FENCE_SIGNALLED,	/* 0xc0 seen (or failed by panic/teardown) */
};

struct apple_vxd_fence {
	enum apple_vxd_fence_state state;
	u16 id;				/* w0[31:16] */
	u8 type;			/* message type it tagged */
	bool error;			/* fault bits, panic or teardown */
	u32 status;			/* 0xc0 word 2 */
	struct apple_vxd_cmdbuf *cmdbuf; /* freed by a clean completion */
	bool job;			/* last packet of a decode job */
	struct completion done;
};

/*
 * Command buffers.  Apple allocates eight 0x40000-byte register
 * programs and eight 0x10000-byte packet lists per H.264 decoder
 * (DecodeCreateH264VLD 0xfffffff0062c3d98, ds-vxd-cmdstream.md section
 * 16.5 [E]); a B slice with weight tables takes about 1.5 KiB, so 256 KiB
 * holds APPLE_VXD_JOB_MAX_PACKETS of the largest.  Each one is two things:
 *
 *   - the device-visible register program, GART-mapped, filled with the
 *     ds-vxd-cmdstream.md command words one 64-byte-aligned chunk per
 *     slice, and read by the core's command processor;
 *   - a host-only packet list (one {0x80000007, 0x78, 0xabcdefab} +
 *     payload per slice) that the submit path turns into one mailbox
 *     message each and never hands to the device.
 *
 * Ownership: FREE (pool) -> HOST (CPU writes it) -> DEVICE (submitted,
 * bound to the fence of its last message) -> FREE when that fence
 * completes.  A buffer whose fence was failed by a panic or a teardown
 * stays DEVICE: the core may still be reading it, so only
 * apple_vxd_cmdbufs_reclaim() after the firmware is stopped frees it.
 */
#define APPLE_VXD_NUM_CMDBUFS		8
#define APPLE_VXD_CMDBUF_SIZE		SZ_256K
#define APPLE_VXD_CMDBUF_ALIGN		SZ_64K
#define APPLE_VXD_PKTLIST_SIZE		SZ_32K	/* 128 x (12 + 0x78) bytes */

struct apple_vxd_cmdbuf_pool {
	struct apple_vxd_dma_buf mem;		/* NUM x SIZE, 64 KiB aligned */
	struct apple_vxd_mapping map;
	u8 *pkt_mem;
	struct apple_vxd_cmdbuf bufs[APPLE_VXD_NUM_CMDBUFS];
	bool ready;
};

/*
 * V4L2 buffer with its GART mapping: the 0xa load command takes the
 * bitstream by device address, and the render target / DPB registers take
 * the capture surfaces the same way (ds-vxd-cmdstream.md sections 3.3, 6).
 */
struct apple_vxd_buffer {
	struct v4l2_m2m_buffer base;
	struct apple_vxd_mapping map;
	u32 va;				/* device VA of plane 0's first byte */
	/*
	 * CAPTURE only: the per-picture side buffer the core keeps with the
	 * reconstructed surface (H.264: stored macroblock parameters, BE
	 * register 0x62ec), allocated with the buffer.
	 */
	struct apple_vxd_dev_buf aux;
	struct sg_table colocated_sgt;	/* A7 device-only H.264 side data */
	/* DPB identity when this CAPTURE's H.264 stored motion was written. */
	u64 h264_ref_ts[V4L2_H264_NUM_DPB_ENTRIES];
	u16 h264_ref_valid;
};

/*
 * One picture to decode: one stateless request, one bitstream buffer, one
 * capture surface, taken off their queues by device_run(), and the pixel
 * pipe it goes to.  Completion arrives from the firmware through the
 * TO_HOST ring as a 0xc0 message.
 */
struct apple_vxd_run {
	struct vb2_v4l2_buffer *src;
	struct vb2_v4l2_buffer *dst;
	unsigned int pipe;
};

/*
 * One submission in flight: one picture, one command buffer, one message
 * per packet.  Every message carries a fence of the same submission,
 * (seq << 4) | (packet * 2 & 0xe) as Apple computes it, so the tags repeat
 * after eight packets.  Up to eight packets every fence is armed and a
 * 0xc0 for any of them is recognised (on the device only the 0x4004
 * message answers); past eight only the last packet's is, since
 * the firmware never answers a 0x2000 message.  The job completes on the
 * last packet's fence or on the watchdog.
 */
#define APPLE_VXD_JOB_MAX_FENCES	8
#define APPLE_VXD_JOB_MAX_PACKETS	128
#define APPLE_VXD_JOB_TIMEOUT_MS	1000

/*
 * Pictures in flight, one per pixel pipe: bit 0 of every fence of a
 * picture names its pipe, and the firmware routes the picture and its 0xc0
 * by it.  Any two pictures can be in flight, of one stream or two (the
 * firmware orders a picture after the one it references).
 */
#define APPLE_VXD_MAX_PIPES		2

/*
 * A pixel pipe's job, under job_lock.  device_run() reserves it with the
 * picture's buffers (@active), the submit arms its fences (@submitted),
 * and it ends on the last fence, the watchdog or a build failure.  A
 * stream's pictures end in the order it sent them (@order): one that ends
 * first waits, @done, for the stream's earlier one on the other pipe.
 */
struct apple_vxd_job {
	struct apple_vxd_dev *vxd;
	struct apple_vxd_ctx *ctx;
	struct vb2_v4l2_buffer *src;
	struct vb2_v4l2_buffer *dst;
	struct apple_vxd_fence *fences[APPLE_VXD_JOB_MAX_FENCES];
	unsigned int nfences;		/* armed; the last one is the job's */
	unsigned int npackets;
	unsigned int pipe;
	u16 seq;
	u16 sync_id;			/* dual-core MSVDX w5/w6 sync id */
	u32 order;
	bool active;
	bool submitted;
	bool done;
	bool ok;
	ktime_t submit_time;
	struct delayed_work watchdog;
};

struct apple_vxd_dev {
	struct device *dev;
	const struct apple_vxd_variant *variant;

	const struct apple_vxd_comms *comms;	/* variant->comms */
	void __iomem *regs;
	resource_size_t regs_size;	/* bounds every ring access */
	void __iomem *integ;		/* integration registers, or NULL */
	int irq;

	/* Core state. */
	struct mutex power_lock;	/* boot vs. runtime suspend */
	bool hw_ready;			/* firmware took its init message */
	u32 core_id;
	u32 core_rev;
	u32 num_entropy_pipes;
	u32 num_pixel_pipes;
	u32 mtx_mem_size;		/* KiB, from MTX_MEM_CFG */
	u32 mtx_bank_size;		/* MSVDX: bytes per MTX RAM bank */
	bool mmu_40bit;
	bool mmu_tiling_ctx;
	u32 pipe_status;		/* raw 0x40c0 after power-up */
	u32 pipe_status_cfg;		/* OR of per-pipe 0x40c0 (core discovery) */
	u32 pipe_status_2_max;		/* max per-pipe 0x40c4 & 3 */
	u32 cfg_flags;			/* InitializeCoreConfig core[0x54] */

	/* Firmware image, buffer and boot results. */
	const struct firmware *fw;	/* set before the video node exists */
	const char *fw_name;		/* DT firmware-name, else the variant's */
	bool fw_loaded;			/* MTX up: ready magic seen */
	void *fw_vaddr;
	dma_addr_t fw_dma;
	size_t fw_size;			/* PAGE_ALIGNed allocation */
	size_t fw_blob_size;		/* image bytes (init message pages) */
	u32 fw_dev_va;
	struct apple_vxd_mapping fw_map;	/* GART mapping of fw_dev_va */

	/* MSVDX: per-core rendec ring buffers and NALU buffer named in INIT. */
	struct apple_vxd_dev_buf rendec[APPLE_VXD_MAX_PIPES][2];
	struct apple_vxd_dev_buf nalu[APPLE_VXD_MAX_PIPES];
	bool msvdx_core1_up;
	bool msvdx_stopped;

	struct apple_vxd_gart gart;

	/* MSVDX: clocks (ps gates), init-message work buffers, MTX state. */
	struct clk_bulk_data *clks;
	int num_clks;
	struct apple_vxd_dev_buf vxd390_work[2];
	u32 vxd390_ram_ctl;		/* 0x108, kept across debug access */

	/*
	 * Host<->MTX mailbox.  mbox_lock covers ring MMIO in both
	 * directions and the fence table; it is taken from the
	 * hard IRQ handler.  mbox_ready/hw_ready/irq_armed change only under
	 * power_lock.
	 */
	spinlock_t mbox_lock;
	struct apple_vxd_ring to_mtx[APPLE_VXD_MAX_PIPES];
	struct apple_vxd_ring to_host[APPLE_VXD_MAX_PIPES];
	bool mbox_ready;		/* geometry read and valid */
	bool irq_armed;			/* IRQ line enabled */
	bool irq_storm;			/* disabled by the storm guard */
	u32 irq_empty;			/* consecutive IRQs with nothing to drain */
	bool fw_panicked;		/* 0xc7 seen since boot */
	u16 init_seq;			/* InitMessageBuffers core[0x70] */
	u16 fence_seq;			/* submission counter, fence[15:4] */
	u16 msvdx_sync_id;		/* dual-core MSVDX sequential sync id */
	struct apple_vxd_fence fences[APPLE_VXD_NUM_FENCES];

	/* Command buffers, allocated and mapped before the MTX starts. */
	struct apple_vxd_cmdbuf_pool cmdbufs;

	/* Decode jobs, one per pixel pipe in use. */
	spinlock_t job_lock;
	unsigned int num_pipes;
	u32 job_order;
	struct apple_vxd_job jobs[APPLE_VXD_MAX_PIPES];
	wait_queue_head_t job_wq;	/* a job ended */
	struct work_struct job_done_work;
	/* A pipe came free: the contexts job_ready() held back may run. */
	struct work_struct sched_work;
	/* Dual-core MSVDX panic: stop both cores before failing fences. */
	struct work_struct panic_work;
	struct mutex ctx_lock;		/* the context list */
	struct list_head ctxs;
	u8 next_hw_ctx[2];		/* H.264, HEVC */
	bool fw_restart;		/* a picture hung: start the firmware again */

	/* V4L2 stateless device. */
	struct v4l2_device v4l2_dev;
	struct media_device mdev;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m_dev;
	struct mutex vdev_lock;		/* serializes ioctls */
	/*
	 * Coded formats, one per codec unit, added with
	 * apple_vxd_register_coded_fmt() during probe before any V4L2 node
	 * exists.
	 */
	const struct apple_vxd_coded_fmt_desc *coded_fmts[APPLE_VXD_MAX_CODED_FMTS];
	unsigned int num_coded_fmts;
};

struct apple_vxd_ctx {
	struct v4l2_fh fh;
	struct apple_vxd_dev *vxd;
	struct v4l2_format coded_fmt;
	struct v4l2_format decoded_fmt;
	const struct apple_vxd_coded_fmt_desc *coded_fmt_desc;
	struct v4l2_ctrl_handler ctrl_hdl;
	enum apple_vxd_image_fmt image_fmt;
	void *priv;
	struct list_head node;		/* in vxd->ctxs */
	u8 hw_ctx;			/* the stream's firmware context number */
};

struct apple_vxd_coded_fmt_ops {
	int (*adjust_fmt)(struct apple_vxd_ctx *ctx, struct v4l2_format *f);
	int (*start)(struct apple_vxd_ctx *ctx);
	void (*stop)(struct apple_vxd_ctx *ctx);
	int (*run)(struct apple_vxd_ctx *ctx, struct apple_vxd_run *run);
	int (*try_ctrl)(struct apple_vxd_ctx *ctx, struct v4l2_ctrl *ctrl);
	enum apple_vxd_image_fmt (*get_image_fmt)(struct apple_vxd_ctx *ctx,
						  struct v4l2_ctrl *ctrl);
	/* Bytes of per-CAPTURE side buffer, 0 for none. */
	size_t (*capture_aux_size)(struct apple_vxd_ctx *ctx);
};

struct apple_vxd_decoded_fmt_desc {
	u32 fourcc;
	enum apple_vxd_image_fmt image_fmt;
};

struct apple_vxd_ctrl_desc {
	struct v4l2_ctrl_config cfg;
};

struct apple_vxd_ctrls {
	const struct apple_vxd_ctrl_desc *ctrls;
	unsigned int num_ctrls;
};

struct apple_vxd_coded_fmt_desc {
	u32 fourcc;
	struct v4l2_frmsize_stepwise frmsize;
	const struct apple_vxd_ctrls *ctrls;
	const struct apple_vxd_coded_fmt_ops *ops;
	unsigned int num_decoded_fmts;
	const struct apple_vxd_decoded_fmt_desc *decoded_fmts;
};

static inline bool vxd_is_vxd390(const struct apple_vxd_dev *vxd)
{
	return vxd->variant->vxd390;
}

/* The classic MSVDX mailbox of the A6 to A8: byte-counted headers, no wrap. */
static inline bool vxd_classic_mbox(const struct apple_vxd_dev *vxd)
{
	return vxd->variant->msvdx || vxd->variant->vxd390;
}

/* Dual-core MSVDX (A8X / T7001): two MTX cores at +0x00000 and +0x10000. */
static inline bool vxd_msvdx_dual_core(const struct apple_vxd_dev *vxd)
{
	return vxd->variant->msvdx && vxd->num_pipes > 1;
}

static inline unsigned int vxd_num_mboxes(const struct apple_vxd_dev *vxd)
{
	return vxd_msvdx_dual_core(vxd) ? vxd->num_pipes : 1;
}

static inline unsigned int vxd_pipe_mbox(const struct apple_vxd_dev *vxd,
					 unsigned int pipe)
{
	return vxd_msvdx_dual_core(vxd) ? pipe : 0;
}

static inline u32 vxd_core_off(const struct apple_vxd_dev *vxd,
			       unsigned int core)
{
	return vxd_msvdx_dual_core(vxd) ? core * VXD_MSVDX_CORE_STRIDE : 0;
}

/*
 * Message header word: (fence << 16) | (type << 8) | size, the size in
 * words on the A9 and later and in bytes on the classic MSVDX cores.
 */
static inline u32 apple_vxd_msg_hdr(u16 fence, u8 type, u32 size)
{
	return FIELD_PREP(VXD_MSG_FENCE, fence) |
	       FIELD_PREP(VXD_MSG_TYPE, type) |
	       FIELD_PREP(VXD_MSG_NWORDS, size);
}

/* Words in a message, from its header. */
static inline u32 apple_vxd_msg_words(const struct apple_vxd_dev *vxd, u32 hdr)
{
	u32 n = FIELD_GET(VXD_MSG_NWORDS, hdr);

	/* The A6 kext takes all of the low byte as the size. */
	if (vxd->variant->vxd390)
		return (FIELD_GET(VXD390_MSG_BYTES, hdr) + 3) >> 2;

	/* An MSVDX header counts bytes; bit 7 is a flag (0x8c: 12 bytes). */
	return vxd_classic_mbox(vxd) ? DIV_ROUND_UP(n, 4) : n;
}

/* Register access (CPVDECCore::ReadReg/WriteReg [E], native endian). */
static inline void vxd_write(struct apple_vxd_dev *vxd, u32 off, u32 val)
{
	writel(val, vxd->regs + off);
}

static inline u32 vxd_read(struct apple_vxd_dev *vxd, u32 off)
{
	return readl(vxd->regs + off);
}

/* The DEVA firmware's stored PC, for diagnostics; MSVDX has no such word. */
static inline u32 apple_vxd_fw_pc(struct apple_vxd_dev *vxd)
{
	return vxd_classic_mbox(vxd) ? 0 : vxd_read(vxd, VXD_REG_FW_PC);
}

/* core.c */
irqreturn_t apple_vxd_irq(int irq, void *data);
void apple_vxd_watchdog(struct work_struct *work);
void apple_vxd_job_done(struct work_struct *work);
void apple_vxd_sched(struct work_struct *work);
void apple_vxd_panic_work(struct work_struct *work);
struct apple_vxd_job *apple_vxd_job_reserve(struct apple_vxd_ctx *ctx,
					    struct vb2_v4l2_buffer *src,
					    struct vb2_v4l2_buffer *dst);
void apple_vxd_job_end(struct apple_vxd_dev *vxd, struct apple_vxd_job *job,
		       bool ok);
bool apple_vxd_ctx_busy(struct apple_vxd_ctx *ctx);
void apple_vxd_restart_hung(struct apple_vxd_dev *vxd);
u8 apple_vxd_next_hw_ctx(struct apple_vxd_dev *vxd, bool hevc);
void apple_vxd_run_preamble(struct apple_vxd_ctx *ctx,
			    struct apple_vxd_run *run);
void apple_vxd_run_postamble(struct apple_vxd_ctx *ctx,
			     struct apple_vxd_run *run);

/* gart.c */
int apple_vxd_dma_alloc_aligned(struct apple_vxd_dev *vxd, size_t size,
				size_t align, struct apple_vxd_dma_buf *buf);
void apple_vxd_dma_free_aligned(struct apple_vxd_dev *vxd,
				struct apple_vxd_dma_buf *buf);
int apple_vxd_gart_init(struct apple_vxd_dev *vxd);
void apple_vxd_gart_fini(struct apple_vxd_dev *vxd);
int apple_vxd_gart_map(struct apple_vxd_dev *vxd, dma_addr_t dma, size_t size,
		       struct apple_vxd_mapping *map);
int apple_vxd_gart_map_at(struct apple_vxd_dev *vxd, dma_addr_t dma,
			  size_t size, u32 va_base,
			  struct apple_vxd_mapping *map);
int apple_vxd_gart_map_sg(struct apple_vxd_dev *vxd, struct sg_table *sgt,
			  size_t size, struct apple_vxd_mapping *map);
void apple_vxd_gart_unmap(struct apple_vxd_dev *vxd,
			  struct apple_vxd_mapping *map);
int apple_vxd_dev_buf_alloc(struct apple_vxd_dev *vxd, size_t size,
			    struct apple_vxd_dev_buf *buf);
void apple_vxd_dev_buf_free(struct apple_vxd_dev *vxd,
			    struct apple_vxd_dev_buf *buf);

/* fw.c */
int apple_vxd_fw_request(struct apple_vxd_dev *vxd);
void apple_vxd_fw_request_cancel(struct apple_vxd_dev *vxd);
void apple_vxd_fw_release(struct apple_vxd_dev *vxd);
int apple_vxd_boot_firmware(struct apple_vxd_dev *vxd);
void apple_vxd_fw_cleanup(struct apple_vxd_dev *vxd);
int apple_vxd_msvdx_probe_hw(struct apple_vxd_dev *vxd);
int apple_vxd_msvdx_boot(struct apple_vxd_dev *vxd);
void apple_vxd_msvdx_stop(struct apple_vxd_dev *vxd);
void apple_vxd_msvdx_free(struct apple_vxd_dev *vxd);
void apple_vxd_msvdx_init_msg(struct apple_vxd_dev *vxd, unsigned int core,
			      u32 *msg);

/* mbox.c */
int apple_vxd_mbox_open(struct apple_vxd_dev *vxd);
int apple_vxd_mbox_start(struct apple_vxd_dev *vxd);
void apple_vxd_mbox_quiesce(struct apple_vxd_dev *vxd);
void apple_vxd_mbox_fail_fences(struct apple_vxd_dev *vxd);
void apple_vxd_mbox_stop(struct apple_vxd_dev *vxd);
int apple_vxd_msg_push(struct apple_vxd_dev *vxd, const u32 *msg,
		       struct apple_vxd_msg_ticket *ticket);
int apple_vxd_msg_wait_consumed(struct apple_vxd_dev *vxd,
				const struct apple_vxd_msg_ticket *ticket,
				unsigned int timeout_us, unsigned int *waited_us);
struct apple_vxd_fence *apple_vxd_fence_arm(struct apple_vxd_dev *vxd,
					    unsigned int packet, u8 type);
void apple_vxd_fence_release(struct apple_vxd_dev *vxd,
			     struct apple_vxd_fence *fence);
int apple_vxd_submit(struct apple_vxd_ctx *ctx, struct apple_vxd_cmdbuf *cb,
		     const struct apple_vxd_run *run);

/* cmdbuf.c */
int apple_vxd_cmdbufs_init(struct apple_vxd_dev *vxd);
void apple_vxd_cmdbufs_fini(struct apple_vxd_dev *vxd);
void apple_vxd_cmdbufs_reclaim(struct apple_vxd_dev *vxd);
struct apple_vxd_cmdbuf *apple_vxd_cmdbuf_get(struct apple_vxd_dev *vxd);
void apple_vxd_cmdbuf_put(struct apple_vxd_dev *vxd,
			  struct apple_vxd_cmdbuf *cb);
int apple_vxd_cmdbuf_bind(struct apple_vxd_dev *vxd,
			  struct apple_vxd_cmdbuf *cb,
			  struct apple_vxd_fence *fence);
void apple_vxd_cmdbuf_retire_locked(struct apple_vxd_cmdbuf *cb);
u32 apple_vxd_mmu_ctx_word(struct apple_vxd_dev *vxd, u8 hw_ctx);
int apple_vxd_packet_msg(struct apple_vxd_dev *vxd, u32 *pkt, u16 fence,
			 u8 hw_ctx, bool last,
			 u32 msg[VXD_MAX_DECODE_MSG_WORDS]);

/* v4l2.c */
u32 apple_vxd_buf_va(struct vb2_v4l2_buffer *vbuf);
u32 apple_vxd_buf_aux_va(struct vb2_v4l2_buffer *vbuf);
void *apple_vxd_buf_aux_cpu(struct vb2_v4l2_buffer *vbuf);
size_t apple_vxd_buf_aux_size(struct vb2_v4l2_buffer *vbuf);
int apple_vxd_register_coded_fmt(struct apple_vxd_dev *vxd,
				 const struct apple_vxd_coded_fmt_desc *desc);
int apple_vxd_v4l2_init(struct apple_vxd_dev *vxd);
void apple_vxd_v4l2_cleanup(struct apple_vxd_dev *vxd);
extern const struct v4l2_ctrl_ops apple_vxd_ctrl_ops;

/* h264.c */
int apple_vxd_h264_register(struct apple_vxd_dev *vxd);

/* hevc.c */
int apple_vxd_hevc_register(struct apple_vxd_dev *vxd);

#endif /* __APPLE_VXD_H__ */
