// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * AGX G11P firmware: boot, init block, the compute queue and jobs.
 *
 * The firmware's structures live in one physically contiguous chunk. The
 * firmware maps it at AGX_CHUNK_VA through the mem-desc table. Every MMU
 * context from AGX_FIRST_CTX up gets a page catalogue in the chunk at init
 * and is loaded by the firmware at every power-up; agx_vm.c fills them in.
 *
 * Copyright (c) 2026 kiki <kieran@lavato.net>
 */

#include <linux/delay.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/unaligned.h>
#include <drm/asahi_drm.h>

#include "agx.h"
#include "agx-21b91-layout.h"
#include "agx_21b91_memory.h"

/*
 * Nothing throttles the GPU for heat: the firmware's thermal and PPM limits
 * are pinned below. The top pstate, 1098 MHz, gets the phone hot under a
 * long load, so the default stops at 740 MHz, about half the power.
 */
static unsigned int max_pstate = 4;
module_param(max_pstate, uint, 0444);
MODULE_PARM_DESC(max_pstate, "highest GPU pstate, 1 (316 MHz) to 6 (1098 MHz)");

#define EP_MSGS			0x20
#define EP_INTS			0x21
#define MSG_INIT		(0x81ULL << 48)
#define MSG_DOORBELL		(0x83ULL << 48)
#define MSG_CHECK		(0x42ULL << 48)

#define NR_SLOTS		4	/* job structures, reused in turn */
#define RING_SIZE		0x100

#define CH_TA			0
#define CH_3D			1
#define CH_CP			2
#define CH_DEVCTRL		12
#define CH_EVENT		13
#define CH_KTRACE		15
#define CH_STATS		16
#define NR_CHANNELS		17

#define ASC_CPU_CONTROL		0x44
#define ASC_CPU_CONTROL_RUN	BIT(4)

#define EV			3
#define EV_TA			4
#define EV_3D			7
#define DONE_STAMP		0xcafe0003
/*
 * Render stamps count up by 0x100 per job, as Apple's do: bits 14:8 are the
 * job's slot in the firmware's table for its event, which must come in
 * order (FUN_0001d8d8), and a barrier waits while target - stamp is
 * positive as a signed int.
 */
#define STAMP_STEP		0x100

/* One entry of the ADT's segment-ranges. */
struct asc_segment {
	__le64 phys;
	__le64 iova;
	__le64 remap;
	__le32 size;
	__le32 flags;
} __packed;

static u32 agx_alloc(struct agx_device *agx, u32 n, u32 align)
{
	u32 o = ALIGN(agx->off, align);

	if (WARN_ON(o + n > AGX_CHUNK_SIZE))
		return 0;
	agx->off = o + n;
	return o;
}

static u64 fw_va(u32 o)
{
	return AGX_CHUNK_VA + o;
}

static void put32(struct agx_device *agx, u32 o, u32 v)
{
	put_unaligned_le32(v, agx->buf + o);
}

static void put64(struct agx_device *agx, u32 o, u64 v)
{
	put_unaligned_le64(v, agx->buf + o);
}

static u32 get32(struct agx_device *agx, u32 o)
{
	return get_unaligned_le32(agx->buf + o);
}

static u32 fw_off(u64 va)
{
	return va - AGX_CHUNK_VA;
}

/*
 * Init block per FUN_00025954. Region layout follows m1n1's G13 InitData
 * where the G11 firmware matches it.
 */
static void agx_build(struct agx_device *agx, void *init, void *table, dma_addr_t table_pa)
{
	static const u32 rings[NR_CHANNELS] = {
		[0 ... 11] = 0x30 * 0x100,
		[12] = 0x30 * 0x100, [13] = 0x38 * 0x100, [14] = 6 * 0xd8 * 0x100,
		[15] = 0x70 * 0x200, [16] = 0x60 * 0x100,
	};
	static const struct { u32 off, size; } bufs[] = {
		/* TA/3D/CP stats, hwdata A, fault info, TLB generations, ... */
		{ 0x170, 0x1000 }, { 0x178, 0x1000 }, { 0x180, 0x1000 },
		{ 0x188, 0x20000 }, { 0x190, 0x80 }, { 0x198, 0xc0 },
		{ 0x1b0, 0x4000 }, { 0x1b8, 0x1000 }, { 0x1c0, 0x300 },
		{ 0x1c8, 0x1000 },
	};
	static const u16 scratch_maps[] = {
		0x680, 0x6e0, 0x700, 0x720, 0x740, 0x760, 0x780, 0x7c0, 0x7e0,
		0x800, 0x820, 0x840, 0x880, 0x8a0, 0x8c0, 0x8e0, 0x900,
	};
	const struct agx_soc_data *soc = agx->soc;
	/* hwdata A power limits, then RegionC ones (offsets above 0x2000) */
	static const u16 limits[] = {
		0x6d4, 0x72c, 0x770, 0x938, 0x897c, 0x8980, 0x898c,
	};
	/*
	 * Utilization controller (FUN_000123d8), offset and value. The ADT's
	 * sgx gpu-perf-* values: filter time constants 5 and 50 periods, gains
	 * 0.197 and 6.85 (it only has the second set, so both use it). Its 95%
	 * target ramped too late and Plasma stuttered; 75% felt as smooth as
	 * the fixed clock. 6 catch-up periods after idle, as on M1.
	 */
	static const struct { u16 off; u32 val; } perf[] = {
		{ 0x788, 75 }, { 0x7ec, 75 },		/* target, % */
		{ 0x7a0, 6 },				/* catch-up periods */
		{ 0x7ac, 0x3f4ccccd }, { 0x7b4, 0x3e4ccccd },	/* 0.8, 0.2 */
		{ 0x7b0, 0x3f7ae148 }, { 0x7b8, 0x3ca3d70a },	/* 0.98, 0.02 */
		{ 0x7bc, 0x3e4a2121 }, { 0x7c0, 0x3e4a2121 },	/* ki */
		{ 0x7cc, 0x40db53d0 }, { 0x7d0, 0x40db53d0 },	/* kp */
		{ 0x7c8, 0x42be0000 },			/* output clamp, 95.0 */
		{ 0x7e0, 100 },				/* base, pstate 1 */
	};
	/* Output to pstate * 100 scale, (top - 1) * 100 / 95, per top pstate */
	static const u32 perf_k[] = {
		0, 0, 0x3f86bca2, 0x4006bca2, 0x404a1af3, 0x4086bca2, 0x40a86bca,
	};
	/* page size, PA shift, index shift, entries, table size, valid, PA mask, index mask */
	static const struct { u8 esz, pas, pas2, ish; u16 n; u16 valid; u64 pam, im; } lv[] = {
		{ 4, 4, 12, 30, 0x1000, 1, 0xfffffff0, 0xffc0000000 },
		{ 8, 10, 10, 21, 0x800, 1, 0xfffffffc00, 0x3fe00000 },
		{ 8, 12, 12, 14, 0x200, 1, 0xfffffff000, 0x1fc000 },
	};
	u32 B, C, st, hb, ha, ttbr, top;
	int i, j;

	B = agx->B = agx_alloc(agx, 0x8000, 0x4000);	/* RegionB */
	C = agx->C = agx_alloc(agx, 0x10000, 0x4000);	/* RegionC */
	/* Firmware mem-desc ring: {state, 256 entries of 0x14}. */
	st = agx_alloc(agx, 0x4000, 0x4000);
	put64(agx, st, fw_va(agx_alloc(agx, 0x100, 0x100)));
	put64(agx, st + 8, fw_va(agx_alloc(agx, 0x100 * 0x14, 0x4000)));
	/* 12 run queues, DevCtrl, Event, FWLog, KTrace, Stats */
	for (i = 0; i < NR_CHANNELS; i++) {
		agx->chan_state[i] = agx_alloc(agx, 0x100, 0x100);
		agx->chan_ring[i] = agx_alloc(agx, rings[i], 0x4000);
		put64(agx, B + i * 0x10, fw_va(agx->chan_state[i]));
		put64(agx, B + i * 0x10 + 8, fw_va(agx->chan_ring[i]));
	}
	hb = agx_alloc(agx, 0x4000, 0x4000);
	for (i = 0; i < ARRAY_SIZE(bufs); i++)
		put64(agx, B + bufs[i].off, fw_va(agx_alloc(agx, bufs[i].size, 0x4000)));
	put64(agx, B + 0x1a0, fw_va(hb));
	put64(agx, B + 0x1a8, fw_va(hb));
	ha = fw_off(get_unaligned_le64(agx->buf + B + 0x188));
	agx->fwst = st;
	agx->fault_info = fw_off(get_unaligned_le64(agx->buf + B + 0x190));
	agx->stats_cp = fw_off(get_unaligned_le64(agx->buf + B + 0x180));
	agx->gen_fw = fw_off(get_unaligned_le64(agx->buf + B + 0x1b0));

	/* hwdata B IO maps, 0x20 each: phys, fw va (firmware fills it), size, rw */
	put64(agx, hb + 0x640, agx->fender);
	put64(agx, hb + 0x650, 0x20000);
	put32(agx, hb + 0x658, 1);
	put64(agx, hb + 0x6a0, agx->sgx);
	put64(agx, hb + 0x6b0, 0x20000);
	put32(agx, hb + 0x6b8, 1);
	/*
	 * The firmware maps the others only when the PA is set (FUN_00028ad0)
	 * but uses them anyway, so point them at scratch RAM.
	 */
	for (i = 0; i < ARRAY_SIZE(scratch_maps); i++) {
		put64(agx, hb + scratch_maps[i], agx->pa + agx_alloc(agx, 0x8000, 0x4000));
		put64(agx, hb + scratch_maps[i] + 0x10, 0x8000);
		put32(agx, hb + scratch_maps[i] + 0x18, 1);
	}
	/* Real power mode: the firmware asks Fender for a perf state. */
	put32(agx, hb + 0x958, 1);
	put32(agx, hb + 0x960, 1);
	/*
	 * Sample periods in 24 MHz ticks, 16 ms. At 0 the power thread's
	 * timers fire back to back and starve agx_background.
	 */
	put32(agx, hb + 0x988, 16000 * 24);
	put32(agx, ha + 4, 16000 * 24);
	/*
	 * Power limits in pstate * 100; FUN_00013190 takes the lowest. Below
	 * 100 the firmware duty-cycles the GPU and at 0 parks every job.
	 * +0x770 pins the thermal and PPM limit. +0x820 is not a limit: when
	 * set, the utilization controller uses it as the demand, which held
	 * the GPU at the top pstate even when idle.
	 */
	top = clamp(max_pstate, 1U, (u32)AGX_NUM_PSTATES - 1);
	for (i = 0; i < ARRAY_SIZE(limits); i++)
		put32(agx, (limits[i] > 0x2000 ? C : ha) + limits[i], top * 100);
	for (i = 0; i < ARRAY_SIZE(perf); i++)
		put32(agx, ha + perf[i].off, perf[i].val);
	put32(agx, ha + 0x7d4, perf_k[top]);
	/* Highest pstate; the DVFS loop in FUN_00020b44 walks down from it. */
	put32(agx, hb + 0xa6c, top);
	/* VA bases; power-up loads +0x18 into RGX 0x10000. */
	put64(agx, hb, 0x1400000000);
	put64(agx, hb + 8, 0xffc00000);
	put64(agx, hb + 0x10, AGX_USC_BASE);
	put64(agx, hb + 0x18, AGX_USC_BASE);
	put64(agx, hb + 0x20, 0x18ffff8000);
	/*
	 * Unit masks for TA, 3D and CP, copied by FUN_000157b4. At 0 the
	 * scheduler never finds a free unit.
	 */
	put32(agx, hb + 0x16d0, 3);
	put32(agx, hb + 0x16d4, 7);
	put32(agx, hb + 0x16d8, 1);
	for (i = 0; i < AGX_NUM_PSTATES; i++) {
		put32(agx, hb + 0xa70 + 4 * i, soc->mhz[i]);
		for (j = 0; j < 8; j++) {
			put32(agx, hb + 0xab0 + 0x20 * i + 4 * j, soc->mv[i]);
			put32(agx, hb + 0xcb0 + 0x20 * i + 4 * j, soc->mv_sram[i]);
		}
	}

	/*
	 * Per-context TLB generations, page catalogues, and the contexts
	 * FUN_00026338 loads at every power-up.
	 */
	agx->gen = agx_alloc(agx, 0x100, 0x100);
	put64(agx, C + 0x9150, fw_va(agx->gen));
	ttbr = agx_alloc(agx, 0x4000, 0x4000);
	put64(agx, C + 0x9158, fw_va(ttbr));
	/*
	 * Every context gets an empty page catalogue now and is loaded at every
	 * power-up (32 contexts per mask word), so a new VM only fills one in
	 * and bumps its TLB generation.
	 */
	for (i = 0; i < AGX_NR_CTX; i++) {
		/* 16K aligned: the firmware maps table pages to walk them */
		agx->pc[i] = agx_alloc(agx, 0x1000, AGX_PAGE);
		put64(agx, ttbr + i * 8, agx->pa + agx->pc[i]);
		if (i >= AGX_FIRST_CTX)
			put32(agx, C + 0x9160 + i / 32 * 4,
			      get32(agx, C + 0x9160 + i / 32 * 4) | BIT(i % 32));
	}
	/*
	 * Parameter manager free list descriptors, 16 bytes per buffer manager
	 * slot. Power-up loads the GPU address into RGX 0x14430 (FUN_0000f72c);
	 * the firmware fills entries through its own address.
	 */
	i = agx_alloc(agx, 0x1000, 0x1000);
	put64(agx, B + 0x21c, AGX_CHUNK_GVA + i);
	put64(agx, B + 0x224, fw_va(i));
	/*
	 * Trace job events only (bit 0); the main loop's and power thread's
	 * periodic entries overwrite a hang's trail in seconds. Drained in
	 * agx_drain().
	 */
	put32(agx, C, 0x1);
	/* The first power-up installs the job handlers only when set. */
	put32(agx, C + 0xb1cc, 1);
	/*
	 * While a barrier waits, the scheduler only looks again when a channel
	 * has a new message, unless this is set (FUN_000075fc, FUN_0000e048).
	 */
	put32(agx, C + 0x8970, 1);

	/* Mem-desc table: va, pa >> 12, 0, 16K pages, flags */
	put_unaligned_le64(AGX_CHUNK_VA, table);
	put_unaligned_le32(agx->pa >> 12, table + 8);
	put_unaligned_le16(AGX_CHUNK_SIZE >> 14, table + 0x10);
	put_unaligned_le16(1, table + 0x12);

	put_unaligned_le64(fw_va(B), init + 3 * 8);
	put_unaligned_le64(fw_va(C), init + 4 * 8);
	put_unaligned_le64(fw_va(st), init + 5 * 8);
	/* MMU format for the firmware's own walks (FUN_00026744) */
	put_unaligned_le16(0x4000, init + 0x30);
	*(u8 *)(init + 0x32) = 14;
	*(u8 *)(init + 0x33) = ARRAY_SIZE(lv);
	for (i = 0; i < ARRAY_SIZE(lv); i++) {
		void *p = init + 0x34 + i * 0x20;

		*(u8 *)p = lv[i].esz;
		*(u8 *)(p + 1) = lv[i].pas;
		*(u8 *)(p + 2) = lv[i].pas2;
		*(u8 *)(p + 3) = lv[i].ish;
		put_unaligned_le16(lv[i].n, p + 4);
		put_unaligned_le16(0x4000, p + 6);
		put_unaligned_le64(lv[i].valid, p + 8);
		put_unaligned_le64(lv[i].pam, p + 0x10);
		put_unaligned_le64(lv[i].im, p + 0x18);
	}
	put_unaligned_le64(table_pa, init + 0x13 * 8);
	put_unaligned_le64(1, init + 0x14 * 8);
}

/*
 * Event, KTrace and statistics: mark everything read, so the rings never
 * fill. With the statistics ring full (the firmware adds an entry every
 * 16 ms while the GPU is on) every further entry costs a message to the
 * host, 60 interrupts a second with nothing to do.
 */
static void agx_drain(struct agx_device *agx)
{
	static const struct { int ch; u32 count; } rings[] = {
		{ CH_EVENT, 0x100 }, { CH_KTRACE, 0x200 }, { CH_STATS, 0x100 },
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(rings); i++) {
		u32 st = agx->chan_state[rings[i].ch];
		u32 w = READ_ONCE(*(u32 *)(agx->buf + st + 0x20));

		if (w < rings[i].count)
			WRITE_ONCE(*(u32 *)(agx->buf + st), w);
	}
}

static void agx_doorbell(struct agx_device *agx, u32 ch)
{
	wmb();
	apple_rtkit_send_message(agx->rtk, EP_INTS, MSG_DOORBELL | ch, NULL, false);
}

/*
 * A command queue, CommandQueueInfo as in m1n1 with the context pointer at
 * +0xa4. units is info+0x40: 1 sends 3D jobs to unit 2 only, which never
 * finishes them, 0 to units 0 and 1.
 */
static void agx_queue(struct agx_device *agx, struct agx_fwq *q, u32 units)
{
	u32 ptrs, jl, gbuf, ctx, info;

	ptrs = agx_alloc(agx, 0x100, 0x100);
	q->ring = agx_alloc(agx, RING_SIZE * 8, 0x100);
	jl = agx_alloc(agx, 0x100, 0x100);
	gbuf = agx_alloc(agx, 0x4000, 0x4000);
	ctx = agx_alloc(agx, 0x100, 0x100);
	info = q->info = agx_alloc(agx, 0x100, 0x100);

	put32(agx, ptrs + 0x50, RING_SIZE);
	/* job list, a TAILQ head {first, last = &first} */
	put64(agx, jl + 8, fw_va(jl));
	*(u8 *)(agx->buf + ctx) = 0xff;
	*(u8 *)(agx->buf + ctx + 1) = 0xff;
	*(u8 *)(agx->buf + ctx + 5) = 1;
	*(u8 *)(agx->buf + ctx + 0x1e) = 0xff;
	*(u8 *)(agx->buf + ctx + 0x23) = 2;
	put64(agx, info, fw_va(ptrs));
	put64(agx, info + 8, fw_va(q->ring));
	put64(agx, info + 0x10, fw_va(jl));
	put64(agx, info + 0x18, fw_va(gbuf));
	put32(agx, info + 0x2c, -1);
	put64(agx, info + 0x38, 0xffffffffffff0000);
	put32(agx, info + 0x40, units);
	put32(agx, info + 0x48, 1);
	put32(agx, info + 0x4c, -1);
	put32(agx, info + 0x50, 0x1001);
	put32(agx, info + 0x54, -1);
	put64(agx, info + 0xa4, fw_va(ctx));
}

static void agx_push(struct agx_device *agx, struct agx_fwq *q, u32 cmd)
{
	put64(agx, q->ring + q->n++ % RING_SIZE * 8, fw_va(cmd));
}

/*
 * The run message is {type, info, head, event, flush} on the queue's
 * channel: FUN_000075fc stores head at info+0x28 and FUN_0001fb60 runs the
 * ring up to it. Both rings hold RING_SIZE entries.
 */
static void agx_kick(struct agx_device *agx, struct agx_fwq *q, u32 ch, u32 ev)
{
	u32 st = agx->chan_state[ch], w = get32(agx, st + 0x20);
	u32 msg = agx->chan_ring[ch] + w * 0x30;

	memset(agx->buf + msg, 0, 0x30);
	put32(agx, msg, ch);
	put64(agx, msg + 4, fw_va(q->info));
	put32(agx, msg + 0xc, q->n % RING_SIZE);
	put32(agx, msg + 0x10, ev);
	put32(agx, msg + 0x14, 1);
	put32(agx, st + 0x20, (w + 1) % RING_SIZE);
	agx_doorbell(agx, ch);
}

static const char *agx_fence_name(struct dma_fence *f)
{
	return "agx";
}

static const struct dma_fence_ops agx_fence_ops = {
	.get_driver_name = agx_fence_name,
	.get_timeline_name = agx_fence_name,
};

/*
 * Scheduler credits of a job, of two: a render runs alone, compute jobs in
 * pairs. The 21B91 backend's scheduler has one credit and runs one job at
 * a time.
 */
unsigned int agx_fw_credits(struct agx_device *agx, bool render)
{
	if (agx->ipad_memory)
		return 1;
	return render ? 2 : 1;
}

/* The compute flight record next to record k */
static u32 agx_cp_other(u32 k)
{
	return 2 * AGX_FL_CP + 1 - k;
}

/* The job in flight record i is in the firmware; stamp reaching value ends it. */
static void agx_fly(struct agx_device *agx, u32 i, struct dma_fence *fence, u32 stamp,
		    u32 value)
{
	spin_lock_irq(&agx->fence_lock);
	agx->fl[i].fence = dma_fence_get(fence);
	agx->fl[i].stamp = stamp;
	agx->fl[i].value = value;
	agx->fl[i].ts_end = agx->ts_next;
	agx->fl[i].seq = agx->fence_seqno;
	agx->fl[i].lost = false;
	spin_unlock_irq(&agx->fence_lock);
}

/*
 * Two compute commands in its queue crash the firmware, so the second one
 * waits in the driver and goes in as the first one ends, which saves the
 * way through the scheduler. Called with q_lock held, from agx_fw_run() and
 * after every event.
 */
static void agx_pending(struct agx_device *agx)
{
	if (agx->cp_pend && !READ_ONCE(agx->fl[agx_cp_other(agx->cp_pend_fl)].fence)) {
		agx_push(agx, &agx->cpq, agx->cp_pend);
		agx_kick(agx, &agx->cpq, CH_CP, EV);
		agx->cp_pend = 0;
	}
}

/*
 * A compute command in MMU context ctx that runs the CDM control stream at
 * GPU VA stream. args is a zeroed scratch page mapped in that context, for
 * RGX 0x14020. Microsequence as the kext builds it (FUN_fffffff0084d0f08):
 * StartCompute, wait for the CDM interrupt, finalize, end, which writes
 * DONE_STAMP and raises event EV.
 *
 * Up to AGX_CP_FLIGHTS compute jobs are in flight, see agx_pending().
 * Returns the job's fence, signalled by agx_complete().
 */
struct dma_fence *agx_fw_run(struct agx_device *agx, u32 ctx, u64 args, u64 stream)
{
	struct dma_fence *fence;
	int ret;
	u32 n = agx->nr_cmds;

	if (agx->ipad_memory) {
		if (agx->wedged)
			return ERR_PTR(-EIO);
		fence = kzalloc(sizeof(*fence), GFP_KERNEL);
		if (!fence)
			return ERR_PTR(-ENOMEM);
		dma_fence_init(fence, &agx_fence_ops, &agx->fence_lock,
			       agx->fence_ctx, ++agx->fence_seqno);
		/* The 21B91 backend owns a single, serial command slot.  Run to
		 * exact stamp and queue retirement before letting the scheduler
		 * take another job; a 0x42 notification alone is not completion. */
		ret = agx21_asahi_run(agx->ipad_transport, ctx, args, stream);
		if (ret) {
			agx->wedged = true;
			dma_fence_set_error(fence, ret);
		}
		dma_fence_signal(fence);
		return fence;
	}
	u32 cmd = agx->slot[n % NR_SLOTS].cmd, evc = agx->slot[n % NR_SLOTS].evc;
	u32 useq = agx->slot[n % NR_SLOTS].useq;
	u32 scratch = agx->slot[n % NR_SLOTS].scratch;
	u32 fin = useq + 0x64 + 4, k;

	/* After a timeout the firmware may still own a job slot. */
	if (agx->wedged)
		return ERR_PTR(-EIO);
	/* The scheduler's credits leave a record free, see agx_fw_credits(). */
	for (k = AGX_FL_CP; k < AGX_FLIGHTS; k++)
		if (!READ_ONCE(agx->fl[k].fence))
			break;
	if (WARN_ON(k == AGX_FLIGHTS))
		return ERR_PTR(-EBUSY);
	fence = kzalloc(sizeof(*fence), GFP_KERNEL);
	if (!fence)
		return ERR_PTR(-ENOMEM);

	memset(agx->buf + cmd, 0, 0x300);
	memset(agx->buf + evc, 0, 0x100);
	memset(agx->buf + useq, 0, 0x200);
	memset(agx->buf + scratch, 0, 0x100);
	put64(agx, scratch + 0x20, 1);			/* kick gate */

	/* StartCompute, 0x64 bytes */
	put32(agx, useq, 0x29);
	put64(agx, useq + 4, fw_va(cmd + 0x1c));
	put64(agx, useq + 0xc, fw_va(cmd + 0x70));
	put64(agx, useq + 0x14, fw_va(agx->stats_cp));
	put64(agx, useq + 0x1c, fw_va(agx->cpq.info));
	put32(agx, useq + 0x24, ctx);
	put32(agx, useq + 0x2c, ctx);
	put64(agx, useq + 0x3c, fw_va(cmd + 0x1fc));
	put64(agx, useq + 0x4c, fw_va(cmd + 0x2d8));
	put64(agx, useq + 0x5c, fw_va(scratch + 0x20));
	/* wait for the CDM interrupt */
	put32(agx, useq + 0x64, 0x41);
	/* finalize, 0x44 bytes */
	put32(agx, fin, 0x2a);
	put64(agx, fin + 4, fw_va(agx->stats_cp));
	put64(agx, fin + 0xc, fw_va(agx->cpq.info));
	put32(agx, fin + 0x14, ctx);
	put64(agx, fin + 0x18, fw_va(cmd + 0x1fc));
	put64(agx, fin + 0x28, fw_va(scratch + 8));
	put32(agx, fin + 0x30, 1);
	put32(agx, fin + 0x38, -(0x64 + 4));
	put64(agx, fin + 0x3c, fw_va(cmd + 0x2d8));
	/* end */
	put32(agx, fin + 0x44, 0x18 | 0x40 << 24);

	put32(agx, cmd, 3);
	put32(agx, cmd + 0x10, ctx);
	put64(agx, cmd + 0x14, fw_va(evc));
	/* event control: +0 points at the counter finalize bumps */
	put64(agx, evc, fw_va(scratch + 8));
	put64(agx, cmd + 0x70, args);
	put64(agx, cmd + 0x78, stream);
	put64(agx, cmd + 0x1f0, fw_va(useq));
	put32(agx, cmd + 0x1f8, fin + 0x48 - useq);
	/* completion stamp {target, ?, value, event} */
	put64(agx, cmd + 0x278, fw_va(scratch + 0x10));
	put32(agx, cmd + 0x288, DONE_STAMP);
	put32(agx, cmd + 0x28c, EV);

	dma_fence_init(fence, &agx_fence_ops, &agx->fence_lock, agx->fence_ctx,
		       ++agx->fence_seqno);
	agx->nr_cmds++;
	mutex_lock(&agx->q_lock);
	/* record k is free, so a command that waited for its job can go */
	agx_pending(agx);
	agx_fly(agx, k, fence, scratch + 0x10, DONE_STAMP);
	if (READ_ONCE(agx->fl[agx_cp_other(k)].fence)) {
		WRITE_ONCE(agx->cp_pend, cmd);
		smp_mb();
		if (!READ_ONCE(agx->fl[agx_cp_other(k)].fence))
			agx_pending(agx);
		agx->cp_pend_fl = k;
	} else {
		agx_push(agx, &agx->cpq, cmd);
		agx_kick(agx, &agx->cpq, CH_CP, EV);
	}
	mutex_unlock(&agx->q_lock);
	return fence;
}

/*
 * Render: a TA (tiling) job on the TA queue, then a 3D (fragment) job on the
 * 3D queue, kicked by agx_complete() once the TA stamp lands. Both use one
 * buffer manager (the parameter manager's heap) and one tiling buffer set
 * sized for the largest target, in the chunk, which every context maps at
 * AGX_CHUNK_GVA. Layouts: kext FUN_fffffff0084d22c8 (TA registers),
 * FUN_fffffff0084cd07c (3D registers), firmware FUN_00017018 (microsequence).
 */
#define RN_MAX		8192
/*
 * The tiling buffers fit 8192x4096 worth of macrotiles, in any shape. Twice
 * that (16384x4096, 8192x8192) wedges the firmware, so such jobs fail here.
 */
#define RN_BUDGET_W	8192
#define RN_BUDGET_H	4096
#define RN_BLOCKS	64		/* parameter heap, 128K blocks */
#define RN_MAX_BLOCKS	128

static u64 gva(u32 o)
{
	return AGX_CHUNK_GVA + o;
}

struct rn_tiling {
	u32 tiles_x, tiles_y, tpm_x, tpm_y, tpm, rgn, rgn_pages, tpc_pages;
};

/*
 * G11 tiling parameters, kext AGXRenderTargetMemoryG11 (FUN_fffffff0084d1ce0),
 * 32x32 pixel tiles: rgn is the region headers per layer in dwords (5 per
 * macrotile utile), rgn_pages and tpc_pages the region array and the TPC
 * per layer in 4K pages (0x50 and 0x80 bytes per macrotile utile).
 */
static void rn_tiling(u32 w, u32 h, u32 uw, u32 uh, struct rn_tiling *t)
{
	u32 upt = (32 / uw) * (32 / uh);

	t->tiles_x = DIV_ROUND_UP(w, 32);
	t->tiles_y = DIV_ROUND_UP(h, 32);
	t->tpm_x = ALIGN(DIV_ROUND_UP(t->tiles_x, 4), 4);
	t->tpm_y = ALIGN(DIV_ROUND_UP(t->tiles_y, 4), 4);
	t->tpm = t->tpm_x * t->tpm_y;
	t->rgn = 5 * t->tpm * upt / 4;
	t->rgn_pages = DIV_ROUND_UP(0x50 * t->tpm * upt, SZ_4K);
	t->tpc_pages = DIV_ROUND_UP(0x80 * t->tpm * upt, SZ_4K);
}

static int agx_render_init(struct agx_device *agx)
{
	struct rn_tiling t;
	u32 bmd, bms, plist, blist, bctl, i;
	dma_addr_t pages;

	rn_tiling(RN_BUDGET_W, RN_BUDGET_H, 16, 16, &t);
	agx->rn.ta = agx_alloc(agx, 0x900, 0x100);	/* cmd, evc +0x600, useq +0x700 */
	agx->rn.frag = agx_alloc(agx, 0xd00, 0x100);	/* cmd, evc +0xa00, useq +0xb00 */
	agx->rn.scratch = agx_alloc(agx, 0x100, 0x100);
	agx->rn.init = agx_alloc(agx, 0x40, 0x40);
	agx->rn.barrier = agx_alloc(agx, 0x40, 0x40);
	agx->rn.tilemap = agx_alloc(agx, t.rgn_pages * SZ_4K, AGX_PAGE);
	agx->rn.tpc = agx_alloc(agx, t.tpc_pages * SZ_4K, AGX_PAGE);
	agx->rn.heapmeta = agx_alloc(agx, AGX_PAGE, AGX_PAGE);
	agx->rn.pre = agx_alloc(agx, 3 * AGX_PAGE, AGX_PAGE);
	bmd = agx->rn.bmd = agx_alloc(agx, 0x100, 0x100);
	bms = agx->rn.bms = agx_alloc(agx, 0x100, 0x100);
	plist = agx_alloc(agx, RN_MAX_BLOCKS * 32 * 4, AGX_PAGE);
	blist = agx_alloc(agx, 0x20 * RN_MAX_BLOCKS, 0x100);
	/* the firmware polls +4 for blocks added while a job waits for memory */
	bctl = agx_alloc(agx, 0x40, 0x40);
	agx->rn.blist = blist;
	agx->rn.bctl = bctl;
	agx->rn.blocks = RN_BLOCKS;

	/* 8M of heap is too much for the chunk; 1M ran out at 3000 draws */
	if (!dmam_alloc_coherent(agx->dev, RN_BLOCKS * SZ_128K, &pages, GFP_KERNEL))
		return -ENOMEM;

	/*
	 * The firmware expands the block list into the page list: each 0x20
	 * byte entry is eight 16K chunks of a 128K block, PA >> 12.
	 */
	for (i = 0; i < RN_BLOCKS * 8; i++)
		put32(agx, blist + i * 4, pages / SZ_4K + i * 4);
	put32(agx, bctl, RN_BLOCKS);
	put32(agx, bctl + 4, RN_BLOCKS);

	/* Buffer manager descriptor: Asahi's BufferManagerInfo without unk_1c. */
	put32(agx, bmd + 0xc, -1);
	put64(agx, bmd + 0x1c, gva(plist));
	put32(agx, bmd + 0x24, RN_MAX_BLOCKS * 32 * 4);
	/* the block ring wraps at max_blocks, so it must exceed the count */
	put32(agx, bmd + 0x2c, RN_MAX_BLOCKS);
	put64(agx, bmd + 0x38, gva(blist));
	put64(agx, bmd + 0x40, fw_va(bctl));
	/* G11 kext (FUN_fffffff0084df7dc): +0x48 -1, +0x58 the page size */
	put32(agx, bmd + 0x48, -1);
	put32(agx, bmd + 0x58, SZ_16K);
	put64(agx, bmd + 0x64, fw_va(agx_alloc(agx, 0x40, 0x40)));
	put32(agx, bmd + 0x7c, 1);
	put32(agx, bmd + 0x80, RN_MAX_BLOCKS * 32);
	put32(agx, bmd + 0x84, RN_MAX_BLOCKS * 32);

	/*
	 * Buffer manager slot 0, which is Asahi's Scene too: PM state buffers
	 * at +0xa0..+0xb0, stats at +0xbc (zeroed at every 3D retire).
	 */
	/* MTileArray, MList and VHeap table (kext "Parameter Scene Allocations") */
	put64(agx, bms + 0xa0, gva(agx_alloc(agx, SZ_64K, AGX_PAGE)));
	put64(agx, bms + 0xa8, gva(agx_alloc(agx, SZ_64K, AGX_PAGE)));
	put64(agx, bms + 0xb0, gva(agx_alloc(agx, SZ_64K, AGX_PAGE)));
	put64(agx, bms + 0xbc, fw_va(agx_alloc(agx, 0x100, 0x40)));
	return 0;
}

/* J171/21B91: one-shot 8 MiB PM capacity experiment. The iPad BMD ABI
 * remains native; only capacity changes relative to the prior baseline. */
int agx21_render_init(struct agx_device *agx)
{
	struct agx21_memory *m = agx->ipad_memory;
	const struct agx21_render_resources *r;
	u32 scene, heap, plist, blist, bctl, bmd, bms, i;
	u64 heap_pa, aligned_pa;
	if (!m || !m->render_resources_reserved ||
	    !m->render_queue_headers_initialized ||
	    !m->render_policy_candidate_ready)
		return -EINVAL;
	r = &m->render_resources;
	/* The 21B91 3D callback reads scene+0xc0 as a u64 pointer, then
	 * dereferences control+0x20. Keep the entire zeroed control object
	 * inside this iPad-owned scene allocation. */
	if (m->objects[r->scene].size < 0x9040)
		return -ERANGE;
	if (get_unaligned_le64(agx21_memory_cpu(m, AGX21_MEM_B) + 0x2c8) !=
	    AGX21_GPU_SHARED_VA + m->objects[r->pm_slots].offset ||
	    get_unaligned_le64(agx21_memory_cpu(m, AGX21_MEM_B) + 0x2d0) !=
	    agx21_memory_firmware_va(m, r->pm_slots))
		return -EINVAL;
	scene = m->objects[r->scene].offset;
	heap = m->objects[r->parameter_heap].offset;
	heap_pa = m->arena_pa + heap;
	aligned_pa = ALIGN(heap_pa, SZ_128K);
	if (aligned_pa < heap_pa ||
	    aligned_pa + SZ_8M > heap_pa +
	    m->objects[r->parameter_heap].size)
		return -ERANGE;
	heap = (u32)(aligned_pa - m->arena_pa);
	agx->B = m->objects[AGX21_MEM_B].offset;
	agx->C = m->objects[AGX21_MEM_C].offset;
	agx->taq.info = m->objects[m->render_ids.queue[0][0]].offset;
	agx->taq.ring = m->objects[m->render_ids.queue[0][2]].offset;
	agx->fragq.info = m->objects[m->render_ids.queue[1][0]].offset;
	agx->fragq.ring = m->objects[m->render_ids.queue[1][2]].offset;
	agx->rn.ta = m->objects[m->render_ids.command[0]].offset;
	agx->rn.frag = m->objects[m->render_ids.command[1]].offset;
	agx->rn.scratch = agx->rn.ta + 0x1000;
	agx->rn.init = agx->rn.frag + 0x1000;
	agx->rn.tilemap = m->objects[r->tilemap].offset;
	agx->rn.tpc = m->objects[r->tpc].offset;
	agx->rn.heapmeta = m->objects[r->metadata].offset;
	agx->rn.pre = m->objects[r->pre].offset;
	bmd = agx->rn.bmd = scene;
	bms = agx->rn.bms = scene + 0x100;
	/* Firmware's InitBuffer cache flush maps a single 16 KiB page at a
	 * time. Keep the 16 KiB plist wholly inside one aligned page. */
	plist = scene + 0x4000;
	blist = scene + 0x8000;
	bctl = scene + 0x9000;
	/* 64 physical 128 KiB blocks, 128 descriptor slots. Keep page and
	 * block tables disjoint from the native scene/control structures. */
	for (i = 0; i < 64 * 8; i++)
		put32(agx, blist + i * 4, aligned_pa / SZ_4K + i * 4);
	put32(agx, bctl, 64);
	put32(agx, bctl + 4, 64);
	/* iPad 21B91 AGXG11P writes this layout in
	 * sub_FFFFFFF00847B4CC.  It is not the XS descriptor ABI. */
	put32(agx, bmd + 0xc, -1);
	put64(agx, bmd + 0x18, gva(plist));
	put32(agx, bmd + 0x20, 128 * 32 * 4);
	put32(agx, bmd + 0x28, 128);
	put64(agx, bmd + 0x34, gva(blist));
	put64(agx, bmd + 0x3c, fw_va(bctl));
	put32(agx, bmd + 0x44, -1);
	/* 21B91 InitBuffer divides 128 KiB by this allocation granule,
	 * then multiplies by granule >> 12 to populate the PM page count.
	 * The old value 1 made that count zero despite a registered PM slot.
	 * XS uses 16 KiB at its corresponding BMD +0x58. */
	put32(agx, bmd + 0x48, SZ_16K);
	put64(agx, bmd + 0x54, fw_va(scene + 0xa40));
	put32(agx, bmd + 0x6c, 128 * 32);
	put32(agx, bmd + 0x70, 128 * 32);
	/* Native +0x74 has a separate producer; do not alias +0x54. */
	put64(agx, bms + 0xa0, gva(m->objects[r->mtile].offset));
	put64(agx, bms + 0xa8, gva(m->objects[r->mlist].offset));
	put64(agx, bms + 0xb0, gva(m->objects[r->vheap].offset));
	put64(agx, bms + 0xc0, fw_va(scene + 0xb00));
	return 0;
}

/* Device control 0xe: the answer to a grow request, with its cookie. */
static void agx_grow_ack(struct agx_device *agx, u32 e, bool grown)
{
	u32 st = agx->chan_state[CH_DEVCTRL], w, msg;

	mutex_lock(&agx->q_lock);
	w = get32(agx, st + 0x20);
	msg = agx->chan_ring[CH_DEVCTRL] + w * 0x30;
	memset(agx->buf + msg, 0, 0x30);
	put32(agx, msg, 0xe);
	put32(agx, msg + 4, grown);
	put32(agx, msg + 8, get32(agx, e + 8));
	put32(agx, msg + 0xc, get32(agx, e + 4));
	put32(agx, msg + 0x10, get32(agx, e + 0xc));
	put32(agx, msg + 0x14, get32(agx, e + 0x10));
	put64(agx, msg + 0x18, get_unaligned_le64(agx->buf + e + 0x14));
	put32(agx, st + 0x20, (w + 1) % RING_SIZE);
	agx_doorbell(agx, 0x11);
	mutex_unlock(&agx->q_lock);
}

/* A device control message without arguments. Wait until it has been read. */
int agx_fw_control(struct agx_device *agx, u32 type)
{
	u32 st = agx->chan_state[CH_DEVCTRL], w, next, msg, v;

	mutex_lock(&agx->q_lock);
	w = get32(agx, st + 0x20);
	next = (w + 1) % RING_SIZE;
	msg = agx->chan_ring[CH_DEVCTRL] + w * 0x30;
	memset(agx->buf + msg, 0, 0x30);
	put32(agx, msg, type);
	/* The firmware must not see the new count before the message. */
	wmb();
	put32(agx, st + 0x20, next);
	agx_doorbell(agx, 0x11);
	mutex_unlock(&agx->q_lock);
	return readx_poll_timeout(READ_ONCE, *(u32 *)(agx->buf + st), v, v == next,
				  10000, 1000000);
}

/* No job in the firmware, and none held back for one that is. */
bool agx_fw_idle(struct agx_device *agx)
{
	bool busy;
	int i;

	mutex_lock(&agx->q_lock);
	busy = agx->cp_pend;
	mutex_unlock(&agx->q_lock);
	spin_lock_irq(&agx->fence_lock);
	for (i = 0; i < AGX_FLIGHTS; i++)
		busy |= !!agx->fl[i].fence;
	spin_unlock_irq(&agx->fence_lock);
	return !busy;
}

/*
 * The firmware halted: on an MMU fault or a hung unit it records the
 * culprit in the fault info (+0 2 for a fault, 1 for a hang; +0x34 the
 * stage), sends event 4, counts the halt at status +0x10, sets "halted" at
 * +0x20 and waits for "resume" at +0x30. Then it resets the GPU, drops the
 * jobs in its units, clears the fault info and goes on with the queues. The
 * status block is G13's FwStatus, 0x10 further down.
 *
 * Every job the firmware had in flight gets an error and is marked lost:
 * the reset drops them, and agx_fw_timeout() fails those whose stamp never
 * lands. A compute command the driver still holds back (cp_pend) never
 * reached the firmware: it is neither failed nor lost, and goes in once the
 * reset is through.
 */
static bool agx_recover(struct agx_device *agx, bool event)
{
	u32 st = agx->fwst, fi = agx->fault_info, i, n = 0;

	if (!agx_g11g(agx))
		return false;

	mutex_lock(&agx->rec_lock);
	/* The event comes first, "halted" a moment later. */
	for (i = 0; event && i < 100 && !get32(agx, st + 0x20); i++)
		usleep_range(500, 1000);
	if (!get32(agx, st + 0x20) || agx->wedged) {
		mutex_unlock(&agx->rec_lock);
		return false;
	}
	/*
	 * Nothing may go into the queues until the reset is through: the
	 * dropped job's stamp comes before the firmware clears its unit
	 * tables, and a command pushed in between is lost. Taken before the
	 * jobs are marked, so that every job pushed into the halted firmware
	 * is marked lost.
	 */
	mutex_lock(&agx->q_lock);
	spin_lock_irq(&agx->fence_lock);
	for (i = 0; i < AGX_FLIGHTS; i++) {
		if (agx->cp_pend && agx->cp_pend_fl == i)
			continue;
		if (agx->fl[i].fence) {
			dma_fence_set_error(agx->fl[i].fence, -EIO);
			agx->fl[i].lost = true;
			n++;
		}
	}
	spin_unlock_irq(&agx->fence_lock);
	agx->faults++;
	dev_err_ratelimited(agx->dev,
			    "GPU halt %u (%s, stage flags %u/%u/%u/%u), %u jobs lost; resuming\n",
			    agx->faults, get32(agx, fi) == 2 ? "fault" : "hang",
			    get32(agx, fi + 0x1c), get32(agx, fi + 0x24),
			    get32(agx, fi + 0x2c), get32(agx, fi + 0x34), n);
	put32(agx, st + 0x20, 0);
	wmb();	/* "halted" cleared before "resume" is set */
	put32(agx, st + 0x30, 1);
	wmb();	/* and "resume" out before the polls below */
	for (i = 0; i < 2000 && (get32(agx, st + 0x30) || get32(agx, fi)); i++)
		usleep_range(500, 1000);
	/* then the dropped compute jobs' stamps, and time to settle */
	for (n = 0; n < 100; n++) {
		u32 k, busy = 0;

		for (k = AGX_FL_CP; k < AGX_FLIGHTS; k++)
			if (agx->fl[k].fence && !(agx->cp_pend && agx->cp_pend_fl == k) &&
			    get32(agx, agx->fl[k].stamp) != agx->fl[k].value)
				busy++;
		if (!busy)
			break;
		usleep_range(500, 1000);
	}
	msleep(20);
	mutex_unlock(&agx->q_lock);
	if (i == 2000)
		dev_err(agx->dev, "firmware did not finish the GPU reset\n");
	mutex_unlock(&agx->rec_lock);
	return true;
}

/*
 * Grow requests (event 7: vm slot, buffer slot, counter, TA unit, cookie):
 * a TA job ran out of heap and the firmware stopped its unit. The heap does
 * not grow, so that the GPU takes no more memory than its fixed 8 MiB: the
 * answer "not grown" asks for a partial render, which flushes the heap.
 */
static u32 agx_grow_requests(struct agx_device *agx)
{
	u32 st = agx->chan_state[CH_EVENT], w, e, handled = 0;
	bool fault = false;

	mutex_lock(&agx->grow_lock);
	w = get32(agx, st + 0x20);
	for (; w < 0x100 && agx->ev_seen != w; agx->ev_seen = (agx->ev_seen + 1) % 0x100) {
		e = agx->chan_ring[CH_EVENT] + agx->ev_seen * 0x38;
		/* event 4: the firmware halted on a fault or a hang */
		if (get32(agx, e) == 4)
			fault = true;
		if (get32(agx, e) != 7)
			continue;
		dev_dbg_ratelimited(agx->dev, "parameter heap full, partial render\n");
		agx_grow_ack(agx, e, false);
		handled++;
	}
	mutex_unlock(&agx->grow_lock);
	if (fault)
		agx_recover(agx, true);
	return handled;
}

int agx_fw_render_check(const struct drm_asahi_cmd_render *r)
{
	struct rn_tiling t, b;

	if (r->flags & ~(DRM_ASAHI_RENDER_PROCESS_EMPTY_TILES |
			 DRM_ASAHI_RENDER_NO_VERTEX_CLUSTERING |
			 DRM_ASAHI_RENDER_DBIAS_IS_INT))
		return -EINVAL;
	if (r->vertex_helper.binary || r->fragment_helper.binary || r->layers != 1 ||
	    !r->width_px || r->width_px > RN_MAX || !r->height_px ||
	    r->height_px > RN_MAX || !r->vdm_ctrl_stream_base)
		return -EINVAL;
	if ((r->utile_width_px != 16 && r->utile_width_px != 32) ||
	    (r->utile_height_px != 16 && r->utile_height_px != 32) ||
	    (r->samples != 1 && r->samples != 2 && r->samples != 4))
		return -EINVAL;
	rn_tiling(r->width_px, r->height_px, r->utile_width_px, r->utile_height_px, &t);
	rn_tiling(RN_BUDGET_W, RN_BUDGET_H, 16, 16, &b);
	if (t.rgn_pages > b.rgn_pages || t.tpc_pages > b.tpc_pages)
		return -EINVAL;
	return 0;
}

static u32 rn_stats(struct agx_device *agx, u32 off)
{
	return fw_off(get_unaligned_le64(agx->buf + agx->B + off));
}

/* TA command, 0x5e0, and its microsequence: StartTA, wait, FinalizeTA, end. */
static void rn_ta(struct agx_device *agx, u32 ctx, const struct drm_asahi_cmd_render *r,
		  const struct rn_tiling *t, u64 utile)
{
	u32 cmd = agx->rn.ta, evc = cmd + 0x600, useq = cmd + 0x700;
	u32 sc = agx->rn.scratch, bmd = agx->rn.bmd, bms = agx->rn.bms;
	u32 stats = rn_stats(agx, 0x170) + 4, fin = useq + 0x88, i;
	const u64 r64[] = {
		0x200, 0x1e3ce5081e3ce508, gva(agx->rn.tilemap), gva(agx->rn.tpc), utile,
		r->ppp_multisamplectl, gva(agx->rn.heapmeta),
		gva(agx->rn.pre), gva(agx->rn.pre + AGX_PAGE), 1,
		gva(agx->rn.pre + 2 * AGX_PAGE), r->vdm_ctrl_stream_base, 0,
	};
	const u32 r32[] = {
		t->rgn_pages | 0x20000, 0x88, r->ppp_ctrl | 2,
		(r->width_px - 1) | (r->height_px - 1) << 16,
		(t->tiles_y - 1) << 12 | (t->tiles_x - 1),
		3 * t->tpm_x | 2 * t->tpm_x << 9 | t->tpm_x << 18,
		3 * t->tpm_y | 2 * t->tpm_y << 9 | t->tpm_y << 18,
		t->tpm, t->tpc_pages, 0x100, 0x8000,
	};

	memset(agx->buf + cmd, 0, 0x900);
	for (i = 0; i < ARRAY_SIZE(r64); i++)
		put64(agx, cmd + 0x40 + 8 * i, r64[i]);
	for (i = 0; i < ARRAY_SIZE(r32); i++)
		put32(agx, cmd + 0x3c4 + 4 * i, r32[i]);

	put32(agx, cmd, 0);			/* TA */
	put32(agx, cmd + 0xc, ctx);
	put64(agx, cmd + 0x14, fw_va(evc));
	put32(agx, cmd + 0x1c, 0);		/* buffer manager slot */
	put64(agx, cmd + 0x24, fw_va(bmd));
	put64(agx, cmd + 0x2c, fw_va(bms));
	put64(agx, evc, fw_va(sc + 8));
	/* stamp record {target, ?, value, event}, retired by FUN_0000d704 */
	put64(agx, cmd + 0x560, fw_va(sc));
	put64(agx, cmd + 0x568, fw_va(sc));
	/* the 21B91 path patches its completion itself, agx21_render_rewrite() */
	put32(agx, cmd + 0x570, agx->ipad_memory ? DONE_STAMP : agx->rn.ta_stamp);
	*(u8 *)(agx->buf + cmd + 0x574) = EV_TA;
	put32(agx, cmd + 0x580, EV_TA);

	/* StartTA, 0x84 bytes */
	put32(agx, useq, 0x22);
	put64(agx, useq + 0x4, fw_va(cmd + 0x3c4));
	put64(agx, useq + 0xc, fw_va(cmd + 0x40));
	put64(agx, useq + 0x14, fw_va(bmd));
	put64(agx, useq + 0x1c, fw_va(bms));
	put64(agx, useq + 0x24, fw_va(stats));
	put64(agx, useq + 0x2c, fw_va(agx->taq.info));
	put32(agx, useq + 0x34, ctx);
	put32(agx, useq + 0x3c, ctx);
	put64(agx, useq + 0x54, fw_va(cmd + 0x488));
	put64(agx, useq + 0x5c, fw_va(cmd + 0x58c));
	put32(agx, useq + 0x6c, 4);
	put64(agx, useq + 0x78, fw_va(sc + 0x20));	/* kick gate */
	/* wait for the TA interrupt */
	put32(agx, useq + 0x84, 0x40001);
	/* FinalizeTA, 0x54 bytes */
	put32(agx, fin, 0x23);
	put64(agx, fin + 0x4, fw_va(bms));
	put64(agx, fin + 0xc, fw_va(bmd));
	put64(agx, fin + 0x14, fw_va(stats));
	put64(agx, fin + 0x1c, fw_va(agx->taq.info));
	put32(agx, fin + 0x24, ctx);
	put64(agx, fin + 0x2c, fw_va(cmd + 0x488));
	put32(agx, fin + 0x38, 4);
	/*
	 * The event control counter: FUN_0000d704 unlinks the event control
	 * from the queue's list once it equals evc+0xc (1 after job start)
	 * and only then may the structures be reused.
	 */
	put64(agx, fin + 0x3c, fw_va(sc + 8));
	put32(agx, fin + 0x44, 1);
	put32(agx, fin + 0x4c, -(0x84 + 4));
	/* end */
	put32(agx, fin + 0x54, 0x18 | 0x40 << 24);
	put64(agx, cmd + 0x474, fw_va(useq));
	put32(agx, cmd + 0x47c, fin + 0x58 - useq);
	if (agx->ipad_memory || !agx_g11g(agx))
		return;
	/*
	 * The render's 3D job, by event slot and stamp value (Asahi's
	 * fragment_stamp_slot/value): a TA job that fills the heap marks that
	 * job for a partial render. +0x550: ask the host for more heap (event
	 * 7) before a partial render.
	 */
	put32(agx, cmd + 0x480, EV_3D);
	put32(agx, cmd + 0x484, agx->rn.frag_stamp);
	put32(agx, cmd + 0x550, 1);
}

/* 3D command, 0x940: Start3D, wait, Finalize3D, end. */
static void rn_frag(struct agx_device *agx, u32 ctx, const struct drm_asahi_cmd_render *r,
		    const struct rn_tiling *t, u64 utile)
{
	u32 cmd = agx->rn.frag, evc = cmd + 0xa00, useq = cmd + 0xb00;
	u32 sc = agx->rn.scratch, bms = agx->rn.bms;
	u32 stats = rn_stats(agx, 0x178) + 8, fin = useq + 0xa8, i;
	u32 tib = DIV_ROUND_UP(r->utile_width_px * r->utile_height_px * r->samples *
			       r->sample_size_B, 2048);
	const u64 r64[] = {
		utile, r->bg.rsrc_spec, r->bg.usc, r->ppp_multisamplectl,
		r->isp_scissor_base, r->isp_dbias_base, 0,
		/* G13 AuxFBInfo: isp_ctl, 0, width, height */
		0xc000 | (r->flags & DRM_ASAHI_RENDER_DBIAS_IS_INT),
		(u64)r->height_px << 32 | r->width_px, 0,
		r->isp_zls_pixels, r->isp_oclqry_base & ~0xfULL, r->zls_ctrl,
		r->depth.base, r->depth.base, r->stencil.base, r->stencil.base,
		r->depth.stride, r->depth.stride, r->stencil.stride, r->stencil.stride,
		r->depth.comp_base, r->depth.comp_stride,
		r->depth.comp_base, r->depth.comp_stride,
		r->stencil.comp_base, r->stencil.comp_stride,
		r->stencil.comp_base, r->stencil.comp_stride,
		gva(agx->rn.tilemap), gva(agx->rn.heapmeta),
		/* region headers in dwords, region size in pages */
		t->rgn | (u64)t->rgn_pages << 32,
		0x280 | (r->flags & DRM_ASAHI_RENDER_PROCESS_EMPTY_TILES ? 0x10000 : 0), 0,
	};
	const u32 r32[] = {
		r->eot.rsrc_spec, r->eot.usc, 0, 0, r->isp_merge_upper_x,
		r->isp_merge_upper_y, 0, 0,
		/* BadApple G11: utiles per macrotile (3D register 0x16038). */
		t->tpm_y * 32 / r->utile_height_px |
			t->tpm_x * 32 / r->utile_width_px << 16,
		tib, r->isp_bgobjdepth, r->isp_bgobjvals,
		/* kext constants 0xfffffff0070cd8a0 */
		0x1f, 0, 0, 1, 0,
	};

	memset(agx->buf + cmd, 0, 0xd00);
	for (i = 0; i < ARRAY_SIZE(r64); i++)
		put64(agx, cmd + 0x80 + 8 * i, r64[i]);
	for (i = 0; i < ARRAY_SIZE(r32); i++)
		put32(agx, cmd + 0x3c8 + 4 * i, r32[i]);

	put32(agx, cmd, 1);			/* 3D */
	put32(agx, cmd + 0xc, ctx);
	put64(agx, cmd + 0x20, fw_va(evc));
	put64(agx, cmd + 0x28, fw_va(agx->rn.bmd));
	put64(agx, cmd + 0x30, fw_va(bms));	/* scene, read on retire */
	put64(agx, evc, fw_va(sc + 0x48));
	put64(agx, cmd + 0x8c4, fw_va(sc + 0x40));
	put64(agx, cmd + 0x8cc, fw_va(sc + 0x40));
	put32(agx, cmd + 0x8d4, agx->ipad_memory ? DONE_STAMP : agx->rn.frag_stamp);
	*(u8 *)(agx->buf + cmd + 0x8d8) = EV_3D;
	put32(agx, cmd + 0x8e4, EV_3D);

	/* Start3D, 0xa4 bytes */
	put32(agx, useq, 0x24);
	put64(agx, useq + 0x4, fw_va(cmd + 0x3c8));
	put64(agx, useq + 0xc, fw_va(cmd + 0x80));
	put64(agx, useq + 0x14, fw_va(bms));
	put64(agx, useq + 0x1c, fw_va(stats));
	put64(agx, useq + 0x24, fw_va(cmd + 0x888));
	put64(agx, useq + 0x2c, fw_va(cmd + 0x88c));
	put64(agx, useq + 0x34, fw_va(cmd + 0x8b8));
	put64(agx, useq + 0x3c, fw_va(agx->fragq.info));
	put64(agx, useq + 0x44, fw_va(cmd));
	put32(agx, useq + 0x4c, ctx);
	put32(agx, useq + 0x54, ctx);
	put64(agx, useq + 0x6c, fw_va(cmd + 0x770));
	put64(agx, useq + 0x74, fw_va(cmd + 0x8f0));
	put32(agx, useq + 0x90, EV_3D);
	put64(agx, useq + 0x9c, fw_va(sc + 0x60));	/* kick gate */
	/* wait for the 3D interrupt */
	put32(agx, useq + 0xa4, 0x401);
	/* Finalize3D, 0x7c bytes */
	put32(agx, fin, 0x25);
	put32(agx, fin + 0x4, EV_3D);
	put64(agx, fin + 0xc, fw_va(sc + 0x48));	/* event control counter */
	put32(agx, fin + 0x14, 1);
	put64(agx, fin + 0x1c, fw_va(bms));
	put64(agx, fin + 0x24, fw_va(sc + 0x80));
	put64(agx, fin + 0x2c, 1);
	put64(agx, fin + 0x34, fw_va(stats));
	put64(agx, fin + 0x3c, fw_va(cmd + 0x8b8));
	put64(agx, fin + 0x44, fw_va(cmd + 0x888));
	put64(agx, fin + 0x4c, fw_va(agx->fragq.info));
	put64(agx, fin + 0x54, fw_va(cmd));
	put32(agx, fin + 0x5c, ctx);
	put64(agx, fin + 0x64, fw_va(cmd + 0x770));
	put32(agx, fin + 0x78, -(0xa4 + 4));
	/* end */
	put32(agx, fin + 0x7c, 0x18 | 0x40 << 24);
	put64(agx, cmd + 0x14, fw_va(useq));
	put32(agx, cmd + 0x1c, fin + 0x80 - useq);
}

/* The 21B91 GFX kext writes longer microsequence records than XS. Keep the
 * first experiment separate from the XS writer and refuse any layout that
 * does not fit the two owned command pages. */
static int agx21_render_rewrite(struct agx_device *agx, u32 ctx, u32 stamp)
{
	u32 ta = agx->rn.ta, d3 = agx->rn.frag, sc = agx->rn.scratch;
	u32 ts = ta + 0x700, fs = d3 + 0xb00, tf = ts + 0x98;
	u32 ff = fs + 0xa8;
	u32 bmd = agx->rn.bmd, bms = agx->rn.bms;
	u32 ta_stats = rn_stats(agx, 0x170) + 4;
	u32 d3_stats = rn_stats(agx, 0x178) + 8;
	u8 *buf = agx->buf;

	if (ta + AGX_PAGE > agx->ipad_memory->size ||
	    d3 + AGX_PAGE > agx->ipad_memory->size ||
	    sc + 0x100 > agx->ipad_memory->size)
		return -ERANGE;
	/* Type-0 stamp/event are eight bytes later than XS. */
	put32(agx, ta + 0x570, 0);
	put32(agx, ta + 0x574, 0);
	/* The native TA producer carries a translated scratch/status address
	 * at command +0x570; FinalizeTA copies that address at record +0x44. */
	put64(agx, ta + 0x570, fw_va(sc + 8));
	if (agx21_patch_render_completion(buf + ta, AGX_PAGE, 0,
		stamp, EV_TA) ||
	    agx21_patch_render_completion(buf + d3, AGX_PAGE, 1,
		stamp, EV_3D))
		return -EINVAL;
	/* 21B91 TA cmd+0x580 is an event-control slot, not the RUN event ID.
	 * The first bank has slots 0..3: slot 4 would write its pointer into
	 * evc+0x4c, which the firmware reads as the second-bank pending mask.
	 * Keep EV_TA=4 for completion/doorbell; use an empty first-bank slot. */
	put32(agx, ta + 0x580, 0);
	/* 3D cmd+0x8dc is likewise a slot, in the second bank.  The zeroed
	 * command already selects slot 0; make that choice explicit. */
	put32(agx, d3 + 0x8dc, 0);
	memset(buf + ts, 0, 0x140);
	memset(buf + fs, 0, 0x140);
	/* Native StartTA (0x94): the extra 0x7c/0x84/0x8c tail is not
	 * BadApple padding. The no-auxiliary-record path is selected here. */
	put32(agx, ts, 0x22);
	put64(agx, ts + 0x04, fw_va(ta + 0x3c4));
	put64(agx, ts + 0x0c, fw_va(ta + 0x40));
	put64(agx, ts + 0x14, fw_va(bmd));
	put64(agx, ts + 0x1c, fw_va(bms));
	put64(agx, ts + 0x24, fw_va(ta_stats));
	put64(agx, ts + 0x2c, fw_va(agx->taq.info));
	put64(agx, ts + 0x34, fw_va(ta + 0x550));
	put32(agx, ts + 0x3c, ctx);
	/* 21B91 StartTA takes the low six bits of +0x44 and the upper
	 * context field from +0x3c. Native TA +0x44 and 3D +0x54 have the
	 * same descriptor+0x140->+8 producer; our 3D already uses ctx there.
	 * Leaving TA +0x44 zero writes ctx<<8 to RGX +0x10208 rather than
	 * ctx|(ctx<<8), unlike the working XS active-TA path. */
	put32(agx, ts + 0x44, ctx);
	/* Native 21B91 +0x50 is the descriptor's auxiliary dword (+0xd30),
	 * not the completion event ID.  This bounded render has no auxiliary
	 * descriptor, as in BadApple's corresponding XS +0x48 field. */
	put32(agx, ts + 0x50, 0);
	put64(agx, ts + 0x5c, fw_va(ta + 0x488));
	put64(agx, ts + 0x64, fw_va(ta + 0x594));
	/* XS native/BadApple both mirror cmd+0x580 at StartTA+0x6c.
	 * iPad native instead mirrors cmd+0x588 at StartTA+0x74; do not
	 * transplant XS's literal 4 into the shifted 21B91 record. */
	put32(agx, ts + 0x74, get_unaligned_le32(buf + ta + 0x588));
	/* Native J171 StartTA stores the command's +4 qword as a scalar.
	 * Firmware compares it with *(u64 *)(ts+0x84); publishing its GPU
	 * address instead always trips the scene+0xbc bypass status. */
	put64(agx, ts + 0x7c, get_unaligned_le64(buf + ta + 4));
	put64(agx, ts + 0x84, fw_va(sc + 0x20));
	put32(agx, ts + 0x94, 0x40001);
	/* Native FinalizeTA (0x64) and End. */
	put32(agx, tf, 0x23);
	put64(agx, tf + 0x04, fw_va(bms));
	put64(agx, tf + 0x0c, fw_va(bmd));
	put64(agx, tf + 0x14, fw_va(ta_stats));
	put64(agx, tf + 0x1c, fw_va(agx->taq.info));
	/* iPad AGXG11P sub_FFFFFFF00846D7CC: +0x24 is a pointer,
	 * +0x2c/+0x30 are separate scalars, unlike XS FinalizeTA. */
	put64(agx, tf + 0x24, fw_va(ta + 0x550));
	put32(agx, tf + 0x2c, ctx);
	put32(agx, tf + 0x30, 0);
	put64(agx, tf + 0x34, fw_va(ta + 0x488));
	put32(agx, tf + 0x3c, 0);
	put32(agx, tf + 0x40, 0);
	put64(agx, tf + 0x44, fw_va(sc + 8));
	/* EVC completion count, not the GPU stamp: FW 0x1c20c only
	 * unlinks when this counter equals EVC+0xc (one command). */
	put32(agx, tf + 0x4c, 1);
	put64(agx, tf + 0x50, 0);
	put32(agx, tf + 0x54, -(0x94 + 4));
	put64(agx, tf + 0x5c, fw_va(ta + 0x5d4));
	put32(agx, tf + 0x64, 0x18 | 0x40 << 24);
	/* Native Start3D (0xa4), wait, Finalize3D (0x84), End. */
	put32(agx, fs, 0x24);
	put64(agx, fs + 0x04, fw_va(d3 + 0x3c8));
	put64(agx, fs + 0x0c, fw_va(d3 + 0x80));
	put64(agx, fs + 0x14, fw_va(bms));
	put64(agx, fs + 0x1c, fw_va(d3_stats));
	put64(agx, fs + 0x24, fw_va(d3 + 0x888));
	put64(agx, fs + 0x2c, fw_va(d3 + 0x88c));
	put64(agx, fs + 0x34, fw_va(d3 + 0x8b8));
	put64(agx, fs + 0x3c, fw_va(agx->fragq.info));
	put64(agx, fs + 0x44, fw_va(d3));
	put32(agx, fs + 0x4c, ctx);
	put32(agx, fs + 0x54, ctx);
	put64(agx, fs + 0x6c, fw_va(d3 + 0x770));
	put64(agx, fs + 0x74, fw_va(d3 + 0x8f0));
	put32(agx, fs + 0x90, EV_3D);
	/* Native 21B91 0x8469660/0x84696e0 copies cmd+4's VALUE.
	 * FW 0xfdac compares this scalar against *(fs+0x9c); a pointer
	 * here sets cmd+0x8b8 and skips the hardware 3D kick. */
	put64(agx, fs + 0x94, get_unaligned_le64(buf + d3 + 4));
	put64(agx, fs + 0x9c, fw_va(sc + 0x60));
	put32(agx, fs + 0xa4, 0x401);
	put32(agx, ff, 0x25);
	put32(agx, ff + 0x04, EV_3D);
	put64(agx, ff + 0x0c, fw_va(sc + 0x48));
	put32(agx, ff + 0x14, 1);
	put64(agx, ff + 0x1c, fw_va(bms));
	put64(agx, ff + 0x24, fw_va(sc + 0x80));
	put64(agx, ff + 0x2c, 1);
	put64(agx, ff + 0x34, fw_va(d3_stats));
	put64(agx, ff + 0x3c, fw_va(d3 + 0x8b8));
	put64(agx, ff + 0x44, fw_va(d3 + 0x888));
	put64(agx, ff + 0x4c, fw_va(agx->fragq.info));
	put64(agx, ff + 0x54, fw_va(d3));
	put32(agx, ff + 0x5c, ctx);
	put64(agx, ff + 0x64, fw_va(d3 + 0x770));
	put32(agx, ff + 0x78, -(0xa4 + 4));
	put64(agx, ff + 0x7c, fw_va(d3 + 0x930));
	put32(agx, ff + 0x84, 0x18 | 0x40 << 24);
	if (agx21_patch_render_microseq(buf + ta, AGX_PAGE, 0,
		fw_va(ts), 0x100) ||
	    agx21_patch_render_microseq(buf + d3, AGX_PAGE, 1,
		fw_va(fs), 0x130))
		return -EINVAL;
	return 0;
}

/*
 * Queue the TA job behind an InitBuffer, and the 3D job behind a barrier on
 * the TA's stamp, which the firmware resolves itself.
 */
struct dma_fence *agx_fw_render(struct agx_device *agx, u32 ctx,
				const struct drm_asahi_cmd_render *r)
{
	struct dma_fence *fence;
	struct rn_tiling t;
	u32 sc = agx->rn.scratch, init = agx->rn.init, bar = agx->rn.barrier;
	u32 render_stamp = DONE_STAMP;
	u64 utile = (r->utile_width_px / 16) << 12 | (r->utile_height_px / 16) << 14 |
		    ilog2(r->samples);

	if (agx->wedged)
		return ERR_PTR(-EIO);
	/* The scheduler runs a render alone, see agx_fw_credits(). */
	if (!agx->ipad_memory && WARN_ON(READ_ONCE(agx->fl[AGX_FL_RENDER].fence)))
		return ERR_PTR(-EBUSY);
	if (agx->ipad_memory) {
		int ret = agx21_render_next_stamp(agx->ipad_transport, &render_stamp);

		if (ret)
			return ERR_PTR(ret);
	}
	fence = kzalloc(sizeof(*fence), GFP_KERNEL);
	if (!fence)
		return ERR_PTR(-ENOMEM);

	rn_tiling(r->width_px, r->height_px, r->utile_width_px, r->utile_height_px, &t);
	if (agx->ipad_memory &&
	    (!agx->ipad_memory->render_resources_reserved ||
	     r->width_px > AGX21_RENDER_MAX_WIDTH ||
	     r->height_px > AGX21_RENDER_MAX_HEIGHT ||
	     r->layers != 1 || r->samples != 1 ||
	     t.rgn_pages * SZ_4K > agx->ipad_memory->objects[
		 agx->ipad_memory->render_resources.tilemap].size ||
	     t.tpc_pages * SZ_4K > agx->ipad_memory->objects[
		 agx->ipad_memory->render_resources.tpc].size)) {
		kfree(fence);
		return ERR_PTR(-EOPNOTSUPP);
	}
	if (agx->ipad_memory) {
		/* The 21B91 path rewrites the stamps itself, agx21_render_rewrite() */
		memset(agx->buf + sc, 0, 0x100);
	} else {
		agx->rn.ta_stamp += STAMP_STEP;
		agx->rn.frag_stamp += STAMP_STEP;
		/* everything but the stamps at +0 and +0x40, which only count up */
		memset(agx->buf + sc + 8, 0, 0x38);
		memset(agx->buf + sc + 0x48, 0, 0xb8);
		/*
		 * Buffer manager counters +0 and +0x14: while they differ the
		 * firmware waits for an older scene to free pages instead of
		 * asking for more.
		 */
		if (agx_g11g(agx))
			put32(agx, agx->rn.bmd, get32(agx, agx->rn.bmd + 0x14));
	}
	put64(agx, sc + 0x20, 1);
	put64(agx, sc + 0x60, 1);
	if (agx->ipad_memory)
		dev_dbg(agx->dev,
			 "J171 RENDER INPUT flags=%#x empty_tiles=%u bg=%#llx/%#x eot=%#llx/%#x\n",
			 r->flags,
			 !!(r->flags & DRM_ASAHI_RENDER_PROCESS_EMPTY_TILES),
			 (unsigned long long)r->bg.usc, r->bg.rsrc_spec,
			 (unsigned long long)r->eot.usc, r->eot.rsrc_spec);
	rn_ta(agx, ctx, r, &t, utile);
	rn_frag(agx, ctx, r, &t, utile);
	if (agx->ipad_memory) {
		int ret;
		ret = agx21_render_rewrite(agx, ctx, render_stamp);
		if (!ret)
			ret = agx21_asahi_render(agx->ipad_transport, ctx,
				agx->rn.ta, agx->rn.frag, sc);
		if (ret) {
			kfree(fence);
			return ERR_PTR(ret);
		}
		dma_fence_init(fence, &agx_fence_ops, &agx->fence_lock,
			agx->fence_ctx, ++agx->fence_seqno);
		dma_fence_signal(fence);
		return fence;
	}

	dma_fence_init(fence, &agx_fence_ops, &agx->fence_lock, agx->fence_ctx,
		       ++agx->fence_seqno);
	mutex_lock(&agx->q_lock);
	agx_fly(agx, AGX_FL_RENDER, fence, sc + 0x40, agx->rn.frag_stamp);

	/*
	 * InitBuffer {6, ctx, slot, start, flag, descriptor, stamp} before every
	 * TA job.
	 */
	memset(agx->buf + init, 0, 0x40);
	put32(agx, init, 6);
	put32(agx, init + 4, ctx);
	put64(agx, init + 0x14, fw_va(agx->rn.bmd));
	put32(agx, init + 0x1c, agx->rn.ta_stamp);
	agx_push(agx, &agx->taq, init);
	agx_push(agx, &agx->taq, agx->rn.ta);

	/*
	 * Barrier {4, u64 stamp, target, event slot waited on, this queue's next
	 * stamp, uuid, type}: the stamp's bits 14:8 pick the job slot on each
	 * side (FUN_0001fb60). Type 0 links the jobs in the firmware's DAG,
	 * which never released the 3D job. Other types have the scheduler poll
	 * the stamp before starting the job (FUN_0001def8), see RegionC +0x8970.
	 */
	memset(agx->buf + bar, 0, 0x40);
	put32(agx, bar, 4);
	put64(agx, bar + 0x4, fw_va(sc));
	put32(agx, bar + 0xc, agx->rn.ta_stamp);
	put32(agx, bar + 0x10, EV_TA);
	put32(agx, bar + 0x14, agx->rn.frag_stamp);
	put32(agx, bar + 0x1c, 1);
	agx_push(agx, &agx->fragq, bar);
	agx_push(agx, &agx->fragq, agx->rn.frag);

	agx_kick(agx, &agx->taq, CH_TA, EV_TA);
	agx_kick(agx, &agx->fragq, CH_3D, EV_3D);
	mutex_unlock(&agx->q_lock);
	return fence;
}

/*
 * Signal the fences of the jobs whose stamps have landed, the older compute
 * job first.
 */
static bool agx_complete_drain(struct agx_device *agx, bool do_drain)
{
	struct dma_fence *done[AGX_FLIGHTS];
	unsigned long flags;
	u32 i, k, n = 0, cfirst = 0;

	spin_lock_irqsave(&agx->fence_lock, flags);
	if (do_drain)
		agx_drain(agx);
	if (agx->fl[AGX_FL_CP].fence && agx->fl[AGX_FL_CP + 1].fence &&
	    agx->fl[AGX_FL_CP].seq > agx->fl[AGX_FL_CP + 1].seq)
		cfirst = 1;
	for (k = 0; k < AGX_FLIGHTS; k++) {
		struct agx_flight *f;
		u32 v;

		i = k < AGX_FL_CP ? k : AGX_FL_CP + ((k - AGX_FL_CP) ^ cfirst);
		f = &agx->fl[i];
		if (!f->fence)
			continue;
		v = READ_ONCE(*(u32 *)(agx->buf + f->stamp));
		if (i == AGX_FL_RENDER ? (s32)(v - f->value) < 0 : v != f->value)
			continue;
		dma_rmb();
		if (f->ts_end)
			WRITE_ONCE(*f->ts_end, ktime_get_ns());
		/*
		 * Free the record first: the signal frees scheduler credits,
		 * and agx_fw_run() looks for a free record without this lock.
		 */
		done[n] = f->fence;
		WRITE_ONCE(f->fence, NULL);
		f->ts_end = NULL;
		dma_fence_signal_locked(done[n++]);
	}
	spin_unlock_irqrestore(&agx->fence_lock, flags);
	for (i = 0; i < n; i++)
		dma_fence_put(done[i]);
	return n;
}

static bool agx_complete(struct agx_device *agx)
{
	return agx_complete_drain(agx, false);
}

/*
 * The oldest job timed out. The firmware cannot be reset, so unless a job
 * finished unnoticed this fails every job in flight and every later one.
 */
/*
 * The last firmware trace entries other than the power thread's, which
 * otherwise overwrite a hang's trail in seconds. Entries are {5, u64 ts,
 * 4 x u64 args, code | thread << 24, arg}, 0x38 bytes, 0x200 of them.
 */
static void agx_dump_trace(struct agx_device *agx)
{
	u32 w = get32(agx, agx->chan_state[CH_KTRACE] + 0x20), i, n = 0;

	for (i = 1; i < 0x200 && n < 24; i++) {
		u32 e = agx->chan_ring[CH_KTRACE] + (w + 0x200 - i) % 0x200 * 0x38;
		u32 code = get32(agx, e + 0x2c);

		/* skip the power thread and the main loop's idle entries */
		if (get32(agx, e) != 5 || code >> 24 == 3 ||
		    (code >> 24 == 1 && ((code & 0xfffffe) == 0x100 ||
					 (code & 0xfffffe) == 0x104 ||
					 (code & 0xffffff) == 0x106 ||
					 (code & 0xffffff) == 0x112 ||
					 (code & 0xffffff) == 0x11a)))
			continue;
		dev_err(agx->dev, "trace %#x thr %u: %llx %llx %llx %llx\n",
			code & 0xffffff, code >> 24,
			get_unaligned_le64(agx->buf + e + 0xc),
			get_unaligned_le64(agx->buf + e + 0x14),
			get_unaligned_le64(agx->buf + e + 0x1c),
			get_unaligned_le64(agx->buf + e + 0x24));
		n++;
	}
}

/* Is a job in flight that a firmware reset dropped (agx_recover())? */
static bool agx_any_lost(struct agx_device *agx)
{
	bool lost = false;
	u32 i;

	spin_lock_irq(&agx->fence_lock);
	for (i = 0; i < AGX_FLIGHTS; i++)
		lost |= agx->fl[i].fence && agx->fl[i].lost;
	spin_unlock_irq(&agx->fence_lock);
	return lost;
}

void agx_fw_timeout(struct agx_device *agx)
{
	struct dma_fence *fence;
	u32 i;

	if (agx->ipad_memory) {
		agx->wedged = true;
		dev_err(agx->dev, "J171 firmware job timeout; reboot required\n");
		return;
	}

	if (agx_complete(agx)) {
		dev_warn(agx->dev, "job finished without an event\n");
		return;
	}
	/*
	 * Halted without an event seen, or a job the reset lost without a
	 * stamp: wait for the firmware, then fail the jobs that were in flight
	 * at the halt without giving up the GPU. Jobs started after the reset
	 * are left alone: the firmware may still be running them, and failing
	 * them would hand their memory back while the GPU uses it.
	 */
	if (agx_recover(agx, false) || agx_any_lost(agx)) {
		u32 fi = agx->fault_info, st = agx->fwst, left = 0, k;

		for (i = 0; i < 200 && (get32(agx, st + 0x30) || get32(agx, fi)); i++)
			usleep_range(10000, 11000);
		/* the dropped jobs' stamps, and the commands that waited for them */
		for (k = 0; k < 100; k++) {
			agx_complete(agx);
			mutex_lock(&agx->q_lock);
			agx_pending(agx);
			mutex_unlock(&agx->q_lock);
			if (!agx_any_lost(agx))
				return;
			usleep_range(10000, 11000);
		}
		/*
		 * A lost job's memory goes back only once the firmware is through
		 * its reset: until then the GPU may still touch it.
		 */
		if (get32(agx, st + 0x30) || get32(agx, fi))
			goto wedged;
		for (i = 0; i < AGX_FLIGHTS; i++) {
			spin_lock_irq(&agx->fence_lock);
			fence = agx->fl[i].lost ? agx->fl[i].fence : NULL;
			if (fence) {
				agx->fl[i].fence = NULL;
				agx->fl[i].ts_end = NULL;
				dma_fence_set_error(fence, -EIO);
				dma_fence_signal_locked(fence);
				left++;
			}
			spin_unlock_irq(&agx->fence_lock);
			if (fence)
				dma_fence_put(fence);
		}
		dev_warn(agx->dev, "after a GPU reset: %u jobs without a stamp failed\n", left);
		mutex_lock(&agx->q_lock);
		agx_pending(agx);
		mutex_unlock(&agx->q_lock);
		return;
	}
	/*
	 * A TA job that ran out of heap: the firmware keeps the unit stopped
	 * until the block control names more blocks.
	 */
	if (agx_g11g(agx) && agx->fl[AGX_FL_RENDER].fence &&
	    (s32)(get32(agx, agx->rn.scratch) - agx->rn.ta_stamp) < 0 &&
	    agx_grow_requests(agx)) {
		for (i = 0; i < 30; i++) {
			usleep_range(10000, 11000);
			if ((s32)(get32(agx, agx->rn.scratch) - agx->rn.ta_stamp) >= 0) {
				agx_complete(agx);
				return;
			}
		}
	}
	/*
	 * Only the firmware may touch the RGX registers: reading the MMU fault
	 * status here took an SError on the iPhone XR (the block was off) and
	 * reset the phone. Report what shared memory holds instead.
	 */
wedged:
	dev_err(agx->dev, "job timed out, GPU wedged; reboot required\n");
	if (agx->fl[AGX_FL_RENDER].fence &&
	    READ_ONCE(*(u32 *)(agx->buf + agx->rn.scratch)) != agx->rn.ta_stamp)
		dev_err(agx->dev, "render stuck in its TA job\n");
	dev_err(agx->dev, "stamps: ta %#x of %#x, 3d %#x of %#x\n",
		get32(agx, agx->rn.scratch), agx->rn.ta_stamp,
		get32(agx, agx->rn.scratch + 0x40), agx->rn.frag_stamp);
	agx_dump_trace(agx);
	agx->wedged = true;
	/* a compute command held back for the failed job never goes in */
	mutex_lock(&agx->q_lock);
	agx->cp_pend = 0;
	mutex_unlock(&agx->q_lock);
	for (i = 0; i < AGX_FLIGHTS; i++) {
		spin_lock_irq(&agx->fence_lock);
		fence = agx->fl[i].fence;
		agx->fl[i].fence = NULL;
		agx->fl[i].ts_end = NULL;
		if (fence) {
			dma_fence_set_error(fence, -ETIMEDOUT);
			dma_fence_signal_locked(fence);
		}
		spin_unlock_irq(&agx->fence_lock);
		if (fence)
			dma_fence_put(fence);
	}
}

static int agx_shmem_setup(void *cookie, struct apple_rtkit_shmem *bfr)
{
	struct agx_device *agx = cookie;
	int i;

	/* Address 0 asks the host to pick one. */
	if (!bfr->iova) {
		bfr->buffer = dmam_alloc_coherent(agx->dev, bfr->size, &bfr->iova,
						  GFP_KERNEL);
		return bfr->buffer ? 0 : -ENOMEM;
	}

	for (i = 0; i < agx->nsegs; i++) {
		u64 iova = le64_to_cpu(agx->segs[i].iova);
		u64 phys = le64_to_cpu(agx->segs[i].phys);
		u32 size = le32_to_cpu(agx->segs[i].size);

		/* The G11G firmware names its buffers by physical address. */
		if (agx_g11g(agx) && bfr->iova >= phys && bfr->iova + bfr->size <= phys + size) {
			bfr->buffer = devm_memremap(agx->dev, bfr->iova, bfr->size,
						    MEMREMAP_WB);
			return PTR_ERR_OR_ZERO(bfr->buffer);
		}
		if (bfr->iova < iova || bfr->iova + bfr->size > iova + size)
			continue;

		/* A handover restores this memory uncached: no cached alias then. */
		bfr->buffer = devm_memremap(agx->dev, phys + bfr->iova - iova, bfr->size,
					    agx_kexec_armed() ? MEMREMAP_WC : MEMREMAP_WB);
		return PTR_ERR_OR_ZERO(bfr->buffer);
	}

	dev_warn(agx->dev, "refusing buffer of %#zx bytes at %pad\n", bfr->size,
		 &bfr->iova);
	return -ENOMEM;
}

/*
 * devm frees and unmaps the buffers with the device. Without this rtkit
 * would dma_free_coherent() them itself.
 */
static void agx_shmem_destroy(void *cookie, struct apple_rtkit_shmem *bfr)
{
}

static bool agx_recv_early(void *cookie, u8 ep, u64 msg)
{
	struct agx_device *agx = cookie;

	if (msg != MSG_CHECK || !READ_ONCE(agx->ready) || agx_g11g(agx))
		return false;
	agx_complete_drain(agx, true);
	smp_mb();
	return !READ_ONCE(agx->cp_pend);
}

static void agx_recv(void *cookie, u8 ep, u64 msg)
{
	struct agx_device *agx = cookie;

	/* 0x42 only says "check the channels"; a job's end is one reason. */
	if (msg == MSG_CHECK && READ_ONCE(agx->ready)) {
		if (agx_g11g(agx))
			agx_grow_requests(agx);
		agx_complete_drain(agx, true);
		mutex_lock(&agx->q_lock);
		agx_pending(agx);
		mutex_unlock(&agx->q_lock);
	} else if (msg != MSG_CHECK)
		dev_info(agx->dev, "ep %#x: %#018llx\n", ep, msg);
}

static void agx_crashed(void *cookie, const void *log, size_t size)
{
	struct agx_device *agx = cookie;

	dev_err(agx->dev, "firmware crashed\n");
}

const struct apple_rtkit_ops agx_rtk_ops = {
	.crashed = agx_crashed,
	.recv_message_early = agx_recv_early,
	.recv_message = agx_recv,
	.shmem_setup = agx_shmem_setup,
	.shmem_destroy = agx_shmem_destroy,
};

/*
 * Boot the firmware, hand it the init block and bring the GPU up. The
 * firmware cannot be restarted, so this runs once per boot.
 */
int agx_fw_init(struct agx_device *agx, void __iomem *asc)
{
	struct device *dev = agx->dev;
	dma_addr_t init_pa, table_pa;
	void *init, *table, *buf;
	u32 v;
	int i, ret;

	spin_lock_init(&agx->fence_lock);
	agx->fence_ctx = dma_fence_context_alloc(1);
	agx->rtk = devm_apple_rtkit_init(dev, agx, NULL, 0, &agx_rtk_ops);
	if (IS_ERR(agx->rtk))
		return dev_err_probe(dev, PTR_ERR(agx->rtk), "RTKit init failed\n");
	/* After the last thing that may defer the probe: this works only once. */
	ret = agx_kexec_prepare(agx, asc);
	if (ret)
		return ret;

	writel(ASC_CPU_CONTROL_RUN, asc + ASC_CPU_CONTROL);

	ret = apple_rtkit_boot(agx->rtk);
	if (ret)
		return dev_err_probe(dev, ret, "firmware did not boot\n");
	ret = apple_rtkit_start_ep(agx->rtk, EP_MSGS);
	if (!ret)
		ret = apple_rtkit_start_ep(agx->rtk, EP_INTS);
	if (ret)
		return dev_err_probe(dev, ret, "endpoints did not start\n");
	msleep(500);

	/*
	 * On the G11G not device managed: once its firmware and agx_recv() may
	 * see these, they must outlive a failed probe (the RTKit instance is
	 * torn down after devm memory allocated later, and the firmware keeps
	 * running). They are only freed here, before anyone knows them. The
	 * A12's driver can be unbound and loaded again, so its memory goes
	 * with the device.
	 */
	if (!agx_g11g(agx)) {
		init = dmam_alloc_coherent(dev, SZ_16K, &init_pa, GFP_KERNEL);
		table = dmam_alloc_coherent(dev, SZ_16K, &table_pa, GFP_KERNEL);
		buf = dmam_alloc_coherent(dev, AGX_CHUNK_SIZE, &agx->pa, GFP_KERNEL);
		if (!init || !table || !buf)
			return -ENOMEM;
	} else {
		init = dma_alloc_coherent(dev, SZ_16K, &init_pa, GFP_KERNEL);
		table = dma_alloc_coherent(dev, SZ_16K, &table_pa, GFP_KERNEL);
		buf = dma_alloc_coherent(dev, AGX_CHUNK_SIZE, &agx->pa, GFP_KERNEL);
		if (!init || !table || !buf) {
			if (init)
				dma_free_coherent(dev, SZ_16K, init, init_pa);
			if (table)
				dma_free_coherent(dev, SZ_16K, table, table_pa);
			if (buf)
				dma_free_coherent(dev, AGX_CHUNK_SIZE, buf, agx->pa);
			return -ENOMEM;
		}
		/*
		 * The G11G's firmware keeps running on this memory and cannot
		 * be started again: the module stays loaded from here on.
		 */
		__module_get(THIS_MODULE);
	}
	agx->buf = buf;
	agx_build(agx, init, table, table_pa);
	ret = agx_vm_map_chunk(agx);
	if (ret)
		return ret;
	wmb();
	WRITE_ONCE(agx->ready, true);

	apple_rtkit_send_message(agx->rtk, EP_MSGS, MSG_INIT | init_pa, NULL, false);
	ret = readx_poll_timeout(READ_ONCE, *(u32 *)(buf + agx->C + 0xb198), v, v,
				 10000, 2000000);
	if (ret)
		return dev_err_probe(dev, ret, "firmware did not take the init block\n");

	/*
	 * Device control type 0x1b only stores its argument, but it also
	 * brings the GPU up, which sets up the scheduler state jobs need and
	 * loads every context's page catalogue.
	 */
	put32(agx, agx->chan_ring[CH_DEVCTRL], 0x1b);
	put64(agx, agx->chan_ring[CH_DEVCTRL] + 4, 0x1122334455667788);
	put32(agx, agx->chan_state[CH_DEVCTRL] + 0x20, 1);
	agx_doorbell(agx, 0x11);
	ret = readx_poll_timeout(READ_ONCE, *(u32 *)(buf + agx->chan_state[CH_DEVCTRL]), v,
				 v == 1, 10000, 3000000);
	if (ret)
		return dev_err_probe(dev, ret, "device control message not taken\n");
	msleep(1000);

	agx_queue(agx, &agx->cpq, 1);
	agx_queue(agx, &agx->taq, 1);
	agx_queue(agx, &agx->fragq, 0);
	for (i = 0; i < NR_SLOTS; i++) {
		agx->slot[i].cmd = agx_alloc(agx, 0x300, 0x100);
		agx->slot[i].evc = agx_alloc(agx, 0x100, 0x100);
		agx->slot[i].useq = agx_alloc(agx, 0x200, 0x100);
		agx->slot[i].scratch = agx_alloc(agx, 0x100, 0x100);
	}
	ret = agx_render_init(agx);
	if (ret)
		return ret;
	dev_info(dev, "firmware up, chunk at %pad\n", &agx->pa);
	return 0;
}

/*
 * After a page table change. FUN_00026514 compares each context's
 * generation with its own copy (RegionB+0x1b0) before the context's next
 * job, flushes the TLB if they differ and copies ours over; bits 31:22 ask
 * for the full flush. Starting from its copy keeps them different however
 * many changes come before that job.
 */
void agx_fw_flush_tlb(struct agx_device *agx, u32 ctx)
{
	if (agx->ipad_memory) {
		u32 old_fw, new_host;

		/* J171's generation buffers are owned by the already-published
		 * 21B91 InitData.  Never use XS offsets into that arena. */
		wmb();
		if (agx21_memory_request_tlb_flush(agx->ipad_memory, ctx,
					   &old_fw, &new_host)) {
			agx->wedged = true;
			dev_err(agx->dev, "J171 TLB generation update failed for context %u\n", ctx);
		}
		return;
	}
	wmb();
	WRITE_ONCE(*(u32 *)(agx->buf + agx->gen + ctx * 4),
		   READ_ONCE(*(u32 *)(agx->buf + agx->gen_fw + ctx * 4)) + BIT(22));
}
