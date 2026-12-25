// SPDX-License-Identifier: GPL-2.0
/*
 * Apple VXD - host<->MTX mailbox
 *
 * docs/periph/ds-vxd-decode-protocol.md sections 2, 3 and 6.  The rings
 * are word windows in the register file, not DMA queues: after the ready
 * magic the DEVA firmware publishes each ring as (base << 16) | capacity
 * in 0x2024 (TO_MTX) and 0x2018 (TO_HOST), and word i of a ring is the
 * register at 0x2000 + base + 4 * i.
 *
 *   push (0xfffffff0062990bc):  words, 0x2030 = wr, flush reads of
 *                               0x2028/0x2030/0x201c/0x2020, 0x88 = 1,
 *                               flush read of 0x2000
 *   ISR  (0xfffffff00629a0ac):  read 0x410, 0x414 = 0x100000, then drain
 *                               TO_HOST (0x201c host rd, 0x2020 fw wr)
 *   init (0xfffffff006298d40):  one 0x80 message after the ready magic
 *
 * The firmware answers decode packets with a 0xc0 completion carrying the
 * fence; it answers nothing else.  0x80 and the benign 0x83..0x85 are
 * acknowledged only by TO_MTX_RD (0x2028) moving past them: the DEVA
 * reader publishes the new read index before it dispatches (fw 0x1000a9c).
 * That is what the boot waits for.
 *
 * Every ring access is bounded: indices are checked against the published
 * capacity, the geometry against the MMIO window, message lengths against
 * both sides' limits, and every wait has a timeout.
 */
#include <linux/bitfield.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>

#include "apple-vxd.h"

#define VXD_MSG_CONSUME_TIMEOUT_US	100000	/* init message */
#define VXD_MSG_PUSH_TIMEOUT_US		100000	/* free-slot wait */
#define VXD_DRAIN_MAX_MSGS		0x70	/* the kext's bound */
#define VXD_RING_MAX_CAP		0x4000	/* sanity bound, words */
/*
 * The firmware raises bit 20 only after posting a message, so an interrupt
 * normally drains at least one.  This many in a row with nothing to drain
 * means 0x414 does not clear the level line: stop taking it rather than
 * livelock the CPU.
 */
#define VXD_IRQ_STORM_LIMIT		1000

/* --- ring arithmetic ---------------------------------------------------- */

static u32 vxd_ring_next(u32 idx, u32 cap)
{
	return idx + 1 < cap ? idx + 1 : 0;
}

/* Words from @from forward to @to. */
static u32 vxd_ring_dist(u32 from, u32 to, u32 cap)
{
	return to >= from ? to - from : to + cap - from;
}

/*
 * Free TO_MTX words, AppleD5500's helper (0xfffffff0062996b4 [E]):
 * rd + ~wr, plus the capacity unless wr < rd.  One word always stays free,
 * so rd == wr means empty.
 */
static u32 vxd_ring_free(u32 rd, u32 wr, u32 cap)
{
	if (wr < rd)
		return rd - wr - 1;
	return rd - wr - 1 + cap;
}

/*
 * The reader has taken the @t message once it moved at least nwords past
 * its start without overtaking the writer.  A read index still behind the
 * start (earlier messages pending) is "not yet".
 */
static bool vxd_ring_consumed(const struct apple_vxd_msg_ticket *t, u32 rd,
			      u32 wr, u32 cap)
{
	u32 done = vxd_ring_dist(t->start, rd, cap);

	return done >= t->nwords && done <= vxd_ring_dist(t->start, wr, cap);
}

/*
 * Apple's fence: (submission << 4) | (packet * 2 & 0xe) | pipe.  Bit 0
 * names the pixel pipe the picture goes to, and its 0xc0 comes back with
 * the same fence.
 */
static u16 vxd_fence_id(u16 seq, unsigned int packet, unsigned int pipe)
{
	return (seq << 4) | ((packet * 2) & 0xe) | (pipe & 1);
}

/*
 * InitMessageBuffers [E]: w1 = firmware device address (the 0x6a00 value),
 * w2 = (u8)seq << 16 | image size in 4 KiB pages (the blob, not the
 * page-aligned allocation: 0x17e98 bytes -> 0x17), w3 = 0xffff0000.
 */
static void apple_vxd_build_init_msg(struct apple_vxd_dev *vxd,
				     u32 msg[VXD_INIT_MSG_WORDS], u32 fw_va,
				     size_t fw_bytes, u16 seq)
{
	msg[0] = apple_vxd_msg_hdr(0, VXD_MSG_INIT, VXD_INIT_MSG_WORDS);
	if (vxd_is_vxd390(vxd)) {
		/*
		 * VXD390_loadFirmwareAndInitComms 0x80621fb8 [E]: the two work
		 * buffers, then 0x0100 | the second one's pages << 16; the
		 * kext leaves w4 unwritten.
		 */
		msg[0] = apple_vxd_msg_hdr(0, VXD_MSG_INIT, VXD_INIT_MSG_WORDS * 4);
		msg[1] = vxd->vxd390_work[0].va;
		msg[2] = vxd->vxd390_work[1].va;
		msg[3] = VXD390_INIT_W3 |
			 (u32)(vxd->vxd390_work[1].mem.size >> 12) << 16;
		msg[4] = 0;
		return;
	}
	msg[1] = fw_va;
	msg[2] = FIELD_PREP(VXD_INIT_SEQ, seq & 0xff) |
		 FIELD_PREP(VXD_INIT_PAGES, fw_bytes >> 12);
	msg[3] = VXD_INIT_SENTINEL;
	msg[4] = 0;
}

/* --- geometry ---------------------------------------------------------- */

static int vxd_ring_parse(struct apple_vxd_dev *vxd, const char *name,
			  u32 core_off, u32 raw, struct apple_vxd_ring *ring)
{
	/* The A6's rings only need to hold its largest message, the 0x81. */
	u32 min = vxd_is_vxd390(vxd) ? VXD390_DECODE_MSG_WORDS : VXD_MSG_TO_MTX_MAX_WORDS;

	ring->window = core_off + VXD_RING_WINDOW;
	ring->base = FIELD_GET(VXD_RING_BASE, raw);
	ring->cap = FIELD_GET(VXD_RING_CAP, raw);

	if (ring->cap <= min ||
	    ring->cap > VXD_RING_MAX_CAP || ring->base & 3 ||
	    ring->window + ring->base + 4 * ring->cap > vxd->regs_size) {
		dev_err(vxd->dev,
			"%s ring geometry %#010x (base %#x, %u words) is not usable: needs %u < words <= %u, a 4-byte aligned base and the ring inside the %#llx-byte register window\n",
			name, raw, ring->base, ring->cap,
			min, VXD_RING_MAX_CAP,
			(unsigned long long)vxd->regs_size);
		return -EINVAL;
	}
	return 0;
}

static u32 vxd_ring_reg(const struct apple_vxd_ring *ring, u32 idx)
{
	return ring->window + ring->base + 4 * idx;
}

/*
 * Read the geometry the firmware published with the ready magic, once per
 * boot.  Called by the boot under power_lock.
 */
int apple_vxd_mbox_open(struct apple_vxd_dev *vxd)
{
	struct apple_vxd_ring to_mtx[APPLE_VXD_MAX_PIPES] = { };
	struct apple_vxd_ring to_host[APPLE_VXD_MAX_PIPES] = { };
	unsigned int m, nmboxes = vxd_num_mboxes(vxd);
	unsigned long flags;
	unsigned int i;
	int ret;

	for (m = 0; m < nmboxes; m++) {
		u32 base = vxd_core_off(vxd, m);
		u32 raw_mtx = vxd_read(vxd, base + vxd->comms->to_mtx_ring);
		u32 raw_host = vxd_read(vxd, base + vxd->comms->to_host_ring);

		ret = vxd_ring_parse(vxd, "TO_MTX", base, raw_mtx, &to_mtx[m]);
		if (!ret)
			ret = vxd_ring_parse(vxd, "TO_HOST", base, raw_host,
					     &to_host[m]);
		if (ret)
			return ret;

		if (to_mtx[m].base < to_host[m].base + 4 * to_host[m].cap &&
		    to_host[m].base < to_mtx[m].base + 4 * to_mtx[m].cap) {
			dev_err(vxd->dev,
				"core %u TO_MTX and TO_HOST rings overlap\n", m);
			return -EINVAL;
		}
	}

	spin_lock_irqsave(&vxd->mbox_lock, flags);
	for (m = 0; m < nmboxes; m++) {
		vxd->to_mtx[m] = to_mtx[m];
		vxd->to_host[m] = to_host[m];
	}
	for (i = 0; i < APPLE_VXD_NUM_FENCES; i++)
		WRITE_ONCE(vxd->fences[i].state, APPLE_VXD_FENCE_FREE);
	WRITE_ONCE(vxd->fw_panicked, false);
	vxd->irq_storm = false;
	vxd->irq_empty = 0;
	vxd->msvdx_sync_id = 0;
	vxd->mbox_ready = true;
	spin_unlock_irqrestore(&vxd->mbox_lock, flags);

	for (m = 0; m < nmboxes; m++)
		dev_dbg(vxd->dev,
			"mailbox %u: TO_MTX regs %#x..%#x (%u words), TO_HOST regs %#x..%#x (%u words)\n",
			m, vxd_ring_reg(&to_mtx[m], 0),
			vxd_ring_reg(&to_mtx[m], to_mtx[m].cap) - 1,
			to_mtx[m].cap, vxd_ring_reg(&to_host[m], 0),
			vxd_ring_reg(&to_host[m], to_host[m].cap) - 1,
			to_host[m].cap);
	return 0;
}

/* --- push -------------------------------------------------------------- */

/* Publish TO_MTX_WR, flush APB, and ring the doorbell.  mbox_lock held. */
static void vxd_msg_commit_locked(struct apple_vxd_dev *vxd, unsigned int mbox,
				  u32 wr)
{
	const struct apple_vxd_comms *c = vxd->comms;
	u32 base = vxd_core_off(vxd, mbox);

	vxd_write(vxd, base + c->to_mtx_wr, wr);
	/* APB flush reads, doorbell, final flush: the kext's sequence. */
	vxd_read(vxd, base + c->to_mtx_rd);
	vxd_read(vxd, base + c->to_mtx_wr);
	vxd_read(vxd, base + c->to_host_rd);
	vxd_read(vxd, base + c->to_host_wr);
	vxd_write(vxd, base + c->doorbell, 1);
	if (!vxd_classic_mbox(vxd))
		vxd_read(vxd, VXD_REG_COMMS_STATE);
}

/*
 * Push one message to TO_MTX in AppleD5500's exact order, waiting (bounded)
 * for room.  Process context only.  @ticket records where it went so the
 * caller can wait for the firmware to take it.
 */
static int vxd_msg_push_core(struct apple_vxd_dev *vxd, unsigned int mbox,
			     const u32 *msg, struct apple_vxd_msg_ticket *ticket)
{
	const struct apple_vxd_comms *c = vxd->comms;
	u32 base = vxd_core_off(vxd, mbox);
	u32 nwords = apple_vxd_msg_words(vxd, msg[0]);
	u32 rd, wr, cap, pad, i;
	unsigned long flags;
	ktime_t deadline;

	might_sleep();
	if (!nwords || nwords > VXD_MSG_TO_MTX_MAX_WORDS ||
	    (!vxd_classic_mbox(vxd) && msg[0] & BIT(7)))
		return -EINVAL;

	deadline = ktime_add_us(ktime_get(), VXD_MSG_PUSH_TIMEOUT_US);
	for (;;) {
		spin_lock_irqsave(&vxd->mbox_lock, flags);
		if (!vxd->mbox_ready || vxd->fw_panicked) {
			spin_unlock_irqrestore(&vxd->mbox_lock, flags);
			return -ENODEV;
		}

		cap = vxd->to_mtx[mbox].cap;
		rd = vxd_read(vxd, base + c->to_mtx_rd);
		wr = vxd_read(vxd, base + c->to_mtx_wr);
		if (rd >= cap || wr >= cap) {
			spin_unlock_irqrestore(&vxd->mbox_lock, flags);
			dev_err(vxd->dev,
				"core %u TO_MTX indices out of range: rd %u wr %u (capacity %u)\n",
				mbox, rd, wr, cap);
			return -EIO;
		}
		/*
		 * An MSVDX message never wraps: MTXMsgSend first commits a
		 * standalone type-0 pad message to wrap TO_MTX_WR back to 0.
		 */
		pad = vxd_classic_mbox(vxd) && wr + nwords > cap ? cap - wr : 0;
		if (vxd_ring_free(rd, wr, cap) >= pad + nwords)
			break;
		spin_unlock_irqrestore(&vxd->mbox_lock, flags);

		if (ktime_after(ktime_get(), deadline)) {
			dev_err(vxd->dev,
				"core %u TO_MTX full for 100 ms: rd %u wr %u, %u words free, %u needed\n",
				mbox, rd, wr, vxd_ring_free(rd, wr, cap),
				pad + nwords);
			return -EBUSY;
		}
		usleep_range(100, 200);
	}

	if (pad) {
		vxd_write(vxd, vxd_ring_reg(&vxd->to_mtx[mbox], wr),
			  apple_vxd_msg_hdr(0, 0, pad * 4));
		for (i = 1; i < pad; i++)
			vxd_write(vxd, vxd_ring_reg(&vxd->to_mtx[mbox], wr + i), 0);
		wr = 0;
		/* Match AppleVXD393 MTXMsgSend: commit and kick the pad first. */
		vxd_msg_commit_locked(vxd, mbox, wr);
	}

	ticket->start = wr;
	ticket->nwords = nwords;
	for (i = 0; i < nwords; i++) {
		vxd_write(vxd, vxd_ring_reg(&vxd->to_mtx[mbox], wr), msg[i]);
		wr = vxd_ring_next(wr, cap);
	}
	ticket->end = wr;
	vxd_msg_commit_locked(vxd, mbox, wr);
	spin_unlock_irqrestore(&vxd->mbox_lock, flags);

	return 0;
}

int apple_vxd_msg_push(struct apple_vxd_dev *vxd, const u32 *msg,
		       struct apple_vxd_msg_ticket *ticket)
{
	return vxd_msg_push_core(vxd, 0, msg, ticket);
}

static bool vxd_msg_is_consumed(struct apple_vxd_dev *vxd, unsigned int mbox,
				const struct apple_vxd_msg_ticket *ticket)
{
	u32 base = vxd_core_off(vxd, mbox);
	u32 cap = vxd->to_mtx[mbox].cap;
	u32 rd = vxd_read(vxd, base + vxd->comms->to_mtx_rd);
	u32 wr = vxd_read(vxd, base + vxd->comms->to_mtx_wr);

	if (rd >= cap || wr >= cap)
		return false;
	return vxd_ring_consumed(ticket, rd, wr, cap);
}

/* Poll TO_MTX_RD until the firmware has taken the message (bounded). */
static int vxd_msg_wait_consumed_core(struct apple_vxd_dev *vxd,
				      unsigned int mbox,
				      const struct apple_vxd_msg_ticket *ticket,
				      unsigned int timeout_us,
				      unsigned int *waited_us)
{
	ktime_t start = ktime_get();
	bool done;
	int ret;

	ret = read_poll_timeout(vxd_msg_is_consumed, done, done, 50,
				timeout_us, false, vxd, mbox, ticket);
	if (waited_us)
		*waited_us = ktime_us_delta(ktime_get(), start);
	return ret;
}

int apple_vxd_msg_wait_consumed(struct apple_vxd_dev *vxd,
				const struct apple_vxd_msg_ticket *ticket,
				unsigned int timeout_us, unsigned int *waited_us)
{
	return vxd_msg_wait_consumed_core(vxd, 0, ticket, timeout_us, waited_us);
}

/* --- fences ------------------------------------------------------------ */

/* 12-bit submission counter, never 0: fence 0 is the init message's.  mbox_lock held. */
static u16 vxd_fence_next_seq_locked(struct apple_vxd_dev *vxd)
{
	vxd->fence_seq = (vxd->fence_seq + 1) & 0xfff;
	if (!vxd->fence_seq)
		vxd->fence_seq = 1;
	return vxd->fence_seq;
}

/*
 * Dual-core MSVDX (AppleVXD393 submitCommandInternal 0xfffffff006911da4):
 * sequential non-zero 16-bit sync/fence ID shared across both cores, reset
 * to 0 on each firmware boot.  mbox_lock held.
 */
static u16 vxd_msvdx_next_sync_id_locked(struct apple_vxd_dev *vxd)
{
	vxd->msvdx_sync_id++;
	if (!vxd->msvdx_sync_id)
		vxd->msvdx_sync_id = 1;
	return vxd->msvdx_sync_id;
}

/* mbox_lock held. */
static struct apple_vxd_fence *vxd_fence_arm_locked(struct apple_vxd_dev *vxd,
						    u16 id, u8 type)
{
	unsigned int i;

	for (i = 0; i < APPLE_VXD_NUM_FENCES; i++) {
		struct apple_vxd_fence *fence = &vxd->fences[i];

		if (fence->state != APPLE_VXD_FENCE_FREE)
			continue;
		fence->id = id;
		fence->type = type;
		fence->status = 0;
		fence->error = false;
		fence->job = false;
		fence->cmdbuf = NULL;
		WRITE_ONCE(fence->state, APPLE_VXD_FENCE_ARMED);
		reinit_completion(&fence->done);
		return fence;
	}
	return NULL;
}

struct apple_vxd_fence *apple_vxd_fence_arm(struct apple_vxd_dev *vxd,
					    unsigned int packet, u8 type)
{
	struct apple_vxd_fence *fence;
	unsigned long flags;

	spin_lock_irqsave(&vxd->mbox_lock, flags);
	fence = vxd_fence_arm_locked(vxd,
				     vxd_fence_id(vxd_fence_next_seq_locked(vxd),
						  packet, 0), type);
	spin_unlock_irqrestore(&vxd->mbox_lock, flags);

	return fence;
}

void apple_vxd_fence_release(struct apple_vxd_dev *vxd,
			     struct apple_vxd_fence *fence)
{
	unsigned long flags;

	spin_lock_irqsave(&vxd->mbox_lock, flags);
	/* Never completed: its command buffer stays with the device. */
	if (fence->cmdbuf) {
		fence->cmdbuf->fence = NULL;
		fence->cmdbuf = NULL;
	}
	fence->job = false;
	WRITE_ONCE(fence->state, APPLE_VXD_FENCE_FREE);
	spin_unlock_irqrestore(&vxd->mbox_lock, flags);
}

/*
 * Called with mbox_lock held.  A real 0xc0 (@device_done) means the core
 * is finished with the bound command buffer, whatever the status; a panic
 * or a teardown wakes the waiter but leaves the buffer quarantined until
 * apple_vxd_cmdbufs_reclaim().
 */
static void vxd_fence_complete(struct apple_vxd_dev *vxd,
			       struct apple_vxd_fence *fence, u32 status,
			       bool error, bool device_done)
{
	struct apple_vxd_cmdbuf *cb = fence->cmdbuf;

	if (cb) {
		if (device_done)
			apple_vxd_cmdbuf_retire_locked(cb);
		else
			cb->fence = NULL;
		fence->cmdbuf = NULL;
	}
	fence->status = status;
	fence->error = error;
	WRITE_ONCE(fence->state, APPLE_VXD_FENCE_SIGNALLED);
	complete_all(&fence->done);
	/* The job is finished in process context (v4l2-m2m, runtime PM). */
	if (fence->job)
		queue_work(system_highpri_wq, &vxd->job_done_work);
}

/* Called with mbox_lock held: wake every waiter with an error. */
static void vxd_fences_fail_all(struct apple_vxd_dev *vxd)
{
	unsigned int i;

	for (i = 0; i < APPLE_VXD_NUM_FENCES; i++)
		if (vxd->fences[i].state == APPLE_VXD_FENCE_ARMED)
			vxd_fence_complete(vxd, &vxd->fences[i], 0, true, false);
}

/* --- drain ------------------------------------------------------------- */

/*
 * Pop one TO_HOST message (the kext's 0xfffffff0062997b0, consuming mode).
 * mbox_lock held.  Returns the word count, 0 if the ring is empty, or
 * -EIO if it is corrupt.
 */
static int vxd_msg_pop(struct apple_vxd_dev *vxd, unsigned int mbox, u32 *msg)
{
	u32 base = vxd_core_off(vxd, mbox);
	u32 cap = vxd->to_host[mbox].cap;
	u32 rd = vxd_read(vxd, base + vxd->comms->to_host_rd);
	u32 wr = vxd_read(vxd, base + vxd->comms->to_host_wr);
	u32 n, i;

	if (rd >= cap || wr >= cap) {
		dev_err_ratelimited(vxd->dev,
				    "core %u TO_HOST indices out of range: rd %u wr %u (capacity %u)\n",
				    mbox, rd, wr, cap);
		return -EIO;
	}
	if (rd == wr)
		return 0;

	msg[0] = vxd_read(vxd, vxd_ring_reg(&vxd->to_host[mbox], rd));
	n = apple_vxd_msg_words(vxd, msg[0]);
	if (n > VXD_MSG_TO_HOST_MAX_WORDS || n > vxd_ring_dist(rd, wr, cap)) {
		/*
		 * The kext logs "received oversize fw->host msg" and stops;
		 * resync to the writer so one bad header cannot pin the ring.
		 */
		dev_err_ratelimited(vxd->dev,
				    "core %u TO_HOST message %#010x at %u claims %u words (%u queued); dropping the queue\n",
				    mbox, msg[0], rd, n, vxd_ring_dist(rd, wr, cap));
		vxd_write(vxd, base + vxd->comms->to_host_rd, wr);
		return -EIO;
	}
	if (!n) {
		/* The kext consumes a zero-length header as one word. */
		n = 1;
	}

	rd = vxd_ring_next(rd, cap);
	for (i = 1; i < n; i++) {
		msg[i] = vxd_read(vxd, vxd_ring_reg(&vxd->to_host[mbox], rd));
		rd = vxd_ring_next(rd, cap);
	}
	vxd_write(vxd, base + vxd->comms->to_host_rd, rd);
	return n;
}

static void vxd_msg_completion(struct apple_vxd_dev *vxd, const u32 *msg,
			       u32 n)
{
	u16 id = FIELD_GET(VXD_MSG_FENCE, msg[0]);
	/* The A6 kext reads only the fence (VXD390_drainToHostMessages). */
	u32 status = n > 2 && !vxd_is_vxd390(vxd) ? msg[2] : 0;
	u32 w3 = n > 3 ? msg[3] : 0;
	bool dual_msvdx = vxd_msvdx_dual_core(vxd);
	/*
	 * AppleVXD393 MSVDXISRHandler (0xfffffff00691a9f4) only treats BIT(27)
	 * as a completion fault; dual-core FSA firmware sets BIT(31)/BIT(28)
	 * on normal completions, unlike PVDEC where BIT(28) is AFTER_RESET
	 * and BIT(31) is REATTEMPT.
	 */
	bool fault = status & (dual_msvdx ?
			       VXD_MSVDX_COMPLETION_FAULT :
			       VXD_COMPLETION_FAULT);
	unsigned int i;

	if (fault) {
		if (!dual_msvdx &&
		    (status & VXD_COMPLETION_AFTER_RESET) && !w3)
			dev_warn_ratelimited(vxd->dev,
					     "completion fence %#x after core reset (status %#x)\n",
					     id, status);
		else
			dev_err_ratelimited(vxd->dev,
					    "completion fence %#x with fault: status %#x, word1 %#x, word3 %#x\n",
					    id, status, n > 1 ? msg[1] : 0, w3);
	}
	if (!dual_msvdx && (status & VXD_COMPLETION_REATTEMPT))
		dev_warn_ratelimited(vxd->dev,
				     "completion fence %#x asks for REATTEMPT_SINGLEPIPE (0x200c %#x)\n",
				     id, apple_vxd_fw_pc(vxd));

	for (i = 0; i < APPLE_VXD_NUM_FENCES; i++) {
		struct apple_vxd_fence *fence = &vxd->fences[i];

		if (fence->state == APPLE_VXD_FENCE_ARMED && fence->id == id) {
			vxd_fence_complete(vxd, fence, status, fault, true);
			return;
		}
	}

	dev_warn_ratelimited(vxd->dev,
			     "completion for unknown fence %#x (status %#x)\n",
			     id, status);
}

/* ProcessFWMessages' type switch (0xfffffff006299bb4 [E]).  mbox_lock held. */
static void vxd_msg_dispatch(struct apple_vxd_dev *vxd, unsigned int mbox,
			     const u32 *msg, u32 n)
{
	u8 type = FIELD_GET(VXD_MSG_TYPE, msg[0]);

	if (vxd_is_vxd390(vxd) && (type == VXD390_MSG_FAILED || type == VXD_MSG_PANIC)) {
		/*
		 * 0xc5 (failed) and 0xc7 (panic) make the A6 kext reboot the
		 * core (AppleVXD390_recoverMMUFaultAndReboot): fail what is in
		 * flight, and the next picture starts the firmware again.
		 */
		WRITE_ONCE(vxd->fw_panicked, true);
		dev_err_ratelimited(vxd->dev,
				    "firmware %s: fence %#x, words %#x %#x; the firmware starts again at the next picture\n",
				    type == VXD_MSG_PANIC ? "panic" : "decode failure",
				    (u32)FIELD_GET(VXD_MSG_FENCE, msg[0]),
				    n > 1 ? msg[1] : 0, n > 2 ? msg[2] : 0);
		vxd_fences_fail_all(vxd);
		return;
	}

	switch (type) {
	case VXD_MSG_COMPLETION:
		vxd_msg_completion(vxd, msg, n);
		break;
	case VXD_MSG_CONTIGUITY:
		dev_warn_ratelimited(vxd->dev,
				     "firmware contiguity warning (%#x %#x)\n",
				     n > 1 ? msg[1] : 0, n > 2 ? msg[2] : 0);
		break;
	case VXD_MSG_PANIC:
		if (vxd_classic_mbox(vxd))
			dev_err_ratelimited(vxd->dev,
					    "FW_DEVA_PANIC: core %u, fence %#x, last_mb %#x, fe %#x, be %#x; the firmware starts again at the next picture\n",
					    mbox,
					    (u32)FIELD_GET(VXD_MSG_FENCE, msg[0]),
					    n > 1 ? msg[1] : 0,
					    n > 2 ? msg[2] : 0,
					    n > 3 ? msg[3] : 0);
		else
			dev_err_ratelimited(vxd->dev,
					    "FW_DEVA_PANIC: fence %#x, error int %#x; the firmware starts again at the next picture\n",
					    (u32)FIELD_GET(VXD_MSG_FENCE, msg[0]),
					    n > 1 ? msg[1] : 0);
		if (vxd_msvdx_dual_core(vxd)) {
			unsigned int m, nmboxes = vxd_num_mboxes(vxd);
			bool first = !vxd->fw_panicked;

			WRITE_ONCE(vxd->fw_panicked, true);
			/*
			 * Mask both cores immediately and defer fence failure
			 * until panic_work has reset and MMU-paused both cores.
			 */
			for (m = 0; m < nmboxes; m++) {
				u32 reg = vxd_core_off(vxd, m) +
					  vxd->comms->irq_enable;

				vxd_write(vxd, reg, 0);
				vxd_read(vxd, reg);
			}
			if (first)
				schedule_work(&vxd->panic_work);
		} else {
			WRITE_ONCE(vxd->fw_panicked, true);
			vxd_fences_fail_all(vxd);
		}
		break;
	case 0:
		/* MSVDX: the firmware's pad to the end of the ring. */
		if (vxd_classic_mbox(vxd))
			break;
		fallthrough;
	default:
		/* The kext drops 0xd1..0xd4 and 0xe1..0xe4 without a word. */
		if ((type >= 0xd1 && type <= 0xd4) ||
		    (type >= 0xe1 && type <= 0xe4)) {
			dev_dbg(vxd->dev, "firmware message %#x ignored\n", type);
			break;
		}
		dev_warn_ratelimited(vxd->dev,
				     "unknown message %#010x from the firmware (%u words)\n",
				     msg[0], n);
		break;
	}
}

/* mbox_lock held. */
static unsigned int vxd_mbox_drain_locked(struct apple_vxd_dev *vxd,
					  unsigned int mbox)
{
	u32 msg[VXD_MSG_TO_HOST_MAX_WORDS];
	unsigned int count;
	int n;

	for (count = 0; count < VXD_DRAIN_MAX_MSGS; count++) {
		n = vxd_msg_pop(vxd, mbox, msg);
		if (n <= 0)
			return count;
		vxd_msg_dispatch(vxd, mbox, msg, n);
		if (vxd->fw_panicked && vxd_msvdx_dual_core(vxd))
			return count + 1;
	}

	dev_warn_ratelimited(vxd->dev,
			     "core %u: too many messages in the fw2host queue\n",
			     mbox);
	return count;
}

/*
 * Level interrupt.  Armed only while the firmware runs (the boot holds a
 * runtime PM reference for that whole time, so the block is powered).
 * Apple's order: status, clear, then drain.
 */
irqreturn_t apple_vxd_irq(int irq, void *data)
{
	struct apple_vxd_dev *vxd = data;
	unsigned int m, nmboxes = vxd_num_mboxes(vxd);
	unsigned int drained = 0;
	u32 status = 0;
	bool fired = false;

	spin_lock(&vxd->mbox_lock);
	if (!vxd->mbox_ready) {
		spin_unlock(&vxd->mbox_lock);
		return IRQ_NONE;
	}
	if (READ_ONCE(vxd->fw_panicked) && vxd_msvdx_dual_core(vxd)) {
		for (m = 0; m < nmboxes; m++) {
			u32 base = vxd_core_off(vxd, m);

			vxd_write(vxd, base + vxd->comms->irq_enable, 0);
			vxd_write(vxd, base + vxd->comms->irq_clear,
				  0xffffffff);
			vxd_read(vxd, base + vxd->comms->irq_enable);
		}
		spin_unlock(&vxd->mbox_lock);
		return IRQ_HANDLED;
	}

	for (m = 0; m < nmboxes; m++) {
		u32 base = vxd_core_off(vxd, m);
		u32 st = vxd_read(vxd, base + vxd->comms->irq_status);

		if (!(st & vxd->comms->irq_msg))
			continue;
		fired = true;
		status |= st;
		vxd_write(vxd, base + vxd->comms->irq_clear,
			  vxd->comms->irq_msg);
		drained += vxd_mbox_drain_locked(vxd, m);
		if (vxd->fw_panicked && vxd_msvdx_dual_core(vxd))
			break;
	}
	if (!fired) {
		spin_unlock(&vxd->mbox_lock);
		return IRQ_NONE;
	}

	if (drained) {
		vxd->irq_empty = 0;
	} else if (++vxd->irq_empty == VXD_IRQ_STORM_LIMIT) {
		disable_irq_nosync(irq);
		vxd->irq_storm = true;
		dev_err(vxd->dev,
			"IRQ %d: %u interrupts in a row with nothing to drain (status %#x); IRQ disabled\n",
			irq, VXD_IRQ_STORM_LIMIT, status);
	}
	spin_unlock(&vxd->mbox_lock);

	return IRQ_HANDLED;
}

/* --- start / stop ------------------------------------------------------- */

static void vxd_mbox_log_state(struct apple_vxd_dev *vxd, unsigned int mbox,
			       const char *what)
{
	u32 base = vxd_core_off(vxd, mbox);

	dev_err(vxd->dev,
		"%s (core %u): TO_MTX rd %u wr %u, TO_HOST rd %u wr %u, 0x200c %#x, 0x0 %#x, comms state %#x, irq status %#x\n",
		what, mbox, vxd_read(vxd, base + vxd->comms->to_mtx_rd),
		vxd_read(vxd, base + vxd->comms->to_mtx_wr),
		vxd_read(vxd, base + vxd->comms->to_host_rd),
		vxd_read(vxd, base + vxd->comms->to_host_wr),
		apple_vxd_fw_pc(vxd),
		vxd_classic_mbox(vxd) ? 0 : vxd_read(vxd, VXD_REG_MTX_MSG_CONSUMED),
		vxd_classic_mbox(vxd) ? 0 : vxd_read(vxd, VXD_REG_COMMS_STATE),
		vxd_read(vxd, base + vxd->comms->irq_status));
}

/*
 * The mandatory 0x80 init message, then the IRQ.  Without the init
 * message the firmware has no picture of its own image and never
 * schedules work (ds-vxd-decode-protocol.md section 3.1).  Boot path,
 * power_lock held, mailbox open.
 */
int apple_vxd_mbox_start(struct apple_vxd_dev *vxd)
{
	unsigned int m, nmboxes = vxd_num_mboxes(vxd);
	struct apple_vxd_msg_ticket ticket;
	u32 msg[VXD_INIT_MSG_WORDS];
	unsigned int waited;
	int ret;

	for (m = 0; m < nmboxes; m++) {
		if (vxd->variant->msvdx)
			apple_vxd_msvdx_init_msg(vxd, m, msg);
		else
			apple_vxd_build_init_msg(vxd, msg, vxd->fw_dev_va,
						 vxd->fw_blob_size,
						 vxd->init_seq);
		ret = vxd_msg_push_core(vxd, m, msg, &ticket);
		if (ret) {
			dev_err(vxd->dev,
				"core %u init message push failed: %d\n",
				m, ret);
			return ret;
		}
		vxd->init_seq++;
		/* The A6 enables its message interrupt right after the init (bootCore). */
		if (vxd_is_vxd390(vxd))
			vxd_write(vxd, vxd->comms->irq_enable,
				  vxd->comms->irq_msg);

		ret = vxd_msg_wait_consumed_core(vxd, m, &ticket,
						 VXD_MSG_CONSUME_TIMEOUT_US,
						 &waited);
		if (ret) {
			vxd_mbox_log_state(vxd, m, "init message not consumed");
			/*
			 * The A6 kext never checks that the FSA firmware took
			 * the init message; a dead firmware shows as a decode
			 * timeout instead.
			 */
			if (!vxd_is_vxd390(vxd))
				return ret;
		}
		dev_dbg(vxd->dev, "core %u init message consumed after %u us\n",
			m, waited);
	}

	enable_irq(vxd->irq);
	vxd->irq_armed = true;
	return 0;
}

/* Teardown step 1, power_lock held: no IRQ, no pushes; fences stay armed. */
void apple_vxd_mbox_quiesce(struct apple_vxd_dev *vxd)
{
	unsigned int m, nmboxes = vxd_num_mboxes(vxd);
	unsigned long flags;

	if (vxd->irq_armed) {
		/* The storm guard already disabled it from the handler. */
		if (READ_ONCE(vxd->irq_storm))
			synchronize_irq(vxd->irq);
		else
			disable_irq(vxd->irq);
		vxd->irq_armed = false;
	}

	spin_lock_irqsave(&vxd->mbox_lock, flags);
	if (vxd->mbox_ready) {
		/* Quiesce the line the way known state does. */
		for (m = 0; m < nmboxes; m++) {
			u32 base = vxd_core_off(vxd, m);

			vxd_write(vxd, base + vxd->comms->irq_enable, 0);
			vxd_write(vxd, base + vxd->comms->irq_clear,
				  0xffffffff);
		}
	}
	vxd->mbox_ready = false;
	spin_unlock_irqrestore(&vxd->mbox_lock, flags);
}

/* Teardown step 2, power_lock held (after hardware stops): fail all fences. */
void apple_vxd_mbox_fail_fences(struct apple_vxd_dev *vxd)
{
	unsigned long flags;

	spin_lock_irqsave(&vxd->mbox_lock, flags);
	vxd_fences_fail_all(vxd);
	spin_unlock_irqrestore(&vxd->mbox_lock, flags);
}

/* Teardown, power_lock held: no IRQ, no pushes, every waiter woken. */
void apple_vxd_mbox_stop(struct apple_vxd_dev *vxd)
{
	apple_vxd_mbox_quiesce(vxd);
	apple_vxd_mbox_fail_fences(vxd);
}

/*
 * Decode submission: one picture's command buffer, one mailbox message per
 * packet, in packet-list order (SubmitCommandBufferInternal
 * 0xfffffff00628a8d4 [E]).  The last message carries 0x4004 and its fence
 * completes the job (apple_vxd_job_done(), process context); the buffer
 * is bound to that fence and freed by its 0xc0.  Returns 0 once every
 * message is in TO_MTX; on an error nothing is left armed, and a buffer
 * the firmware may already have been told about stays quarantined.
 *
 * Messages are built twice (checked before anything is armed, rebuilt for
 * the push) so a 128-slice picture needs no per-packet array on the stack.
 */
int apple_vxd_submit(struct apple_vxd_ctx *ctx, struct apple_vxd_cmdbuf *cb,
		     const struct apple_vxd_run *run)
{
	struct apple_vxd_fence *fences[APPLE_VXD_JOB_MAX_FENCES] = { };
	struct apple_vxd_dev *vxd = ctx->vxd;
	struct apple_vxd_job *job = &vxd->jobs[run->pipe];
	struct apple_vxd_msg_ticket ticket;
	bool dual_msvdx = vxd_msvdx_dual_core(vxd);
	bool single_fence = vxd_is_vxd390(vxd) || dual_msvdx;
	unsigned int mbox = vxd_pipe_mbox(vxd, run->pipe);
	u32 msg[VXD_MAX_DECODE_MSG_WORDS];
	unsigned int i, narmed, first_armed, pushed = 0;
	struct apple_vxd_fence *last = NULL;
	unsigned long flags;
	bool gart_dirty;
	u32 sync_w6 = 0;
	int n, ret;
	size_t off;
	u16 seq, fence_id;

	n = apple_vxd_cmdbuf_validate(cb);
	if (n <= 0 || n > APPLE_VXD_JOB_MAX_PACKETS) {
		dev_err(vxd->dev, "decode: %d packets in the command buffer (1..%u)\n",
			n, APPLE_VXD_JOB_MAX_PACKETS);
		return -EINVAL;
	}
	/*
	 * A6 (VXD390) and dual-core A8X (AppleVXD393) take one fence/sync ID
	 * per submission and tag every packet of the picture with it.
	 */
	narmed = n <= APPLE_VXD_JOB_MAX_FENCES && !single_fence ? n : 1;
	first_armed = n - narmed;

	/* Every packet must make a message before anything is armed. */
	for (i = 0, off = 0; i < n; i++) {
		u32 *pkt = (u32 *)(cb->pkt + off);

		ret = apple_vxd_packet_msg(vxd, pkt, 0, ctx->hw_ctx, i == n - 1, msg);
		if (ret < 0)
			return ret;
		off += VXD_PKT_HDR_BYTES + pkt[1];
	}

	mutex_lock(&vxd->power_lock);
	if (!vxd->mbox_ready || !vxd->hw_ready || READ_ONCE(vxd->fw_panicked)) {
		ret = -ENODEV;
		goto out_unlock;
	}

	/* Fences first: the firmware may answer before the last push. */
	spin_lock_irqsave(&vxd->mbox_lock, flags);
	if (!vxd->mbox_ready || vxd->fw_panicked) {
		spin_unlock_irqrestore(&vxd->mbox_lock, flags);
		ret = -ENODEV;
		goto out_unlock;
	}
	if (dual_msvdx) {
		seq = vxd_msvdx_next_sync_id_locked(vxd);
		fence_id = seq;
	} else {
		seq = vxd_fence_next_seq_locked(vxd);
		fence_id = vxd_fence_id(seq, 0, run->pipe);
	}
	for (i = 0; i < narmed; i++) {
		u16 id = single_fence ? fence_id :
			 vxd_fence_id(seq, first_armed + i, run->pipe);

		fences[i] = vxd_fence_arm_locked(vxd, id, VXD_MSG_DECODE);
		if (!fences[i])
			break;
	}
	spin_unlock_irqrestore(&vxd->mbox_lock, flags);
	if (i < narmed) {
		ret = -EBUSY;
		goto out_fences;
	}

	last = fences[narmed - 1];
	last->job = true;
	ret = apple_vxd_cmdbuf_bind(vxd, cb, last);
	if (ret)
		goto out_fences;

	/* device_run() reserved the pipe's job for this picture. */
	spin_lock_irqsave(&vxd->job_lock, flags);
	if (!job->active || job->ctx != ctx || job->submitted) {
		spin_unlock_irqrestore(&vxd->job_lock, flags);
		ret = -EBUSY;
		goto out_unbind;
	}
	job->nfences = narmed;
	job->npackets = n;
	job->seq = seq;
	job->submit_time = ktime_get();
	memcpy(job->fences, fences, sizeof(fences));
	if (dual_msvdx) {
		u32 *first_p = &((u32 *)cb->pkt)[VXD_PKT_HDR_BYTES / 4];
		bool not_ref = !!first_p[VXD_PKT_NOT_REF / 4];
		unsigned int other_pipe = run->pipe ^ 1;
		struct apple_vxd_job *other = &vxd->jobs[other_pipe];
		bool other_in_flight = other->active && other->submitted &&
				       !other->done && other->ctx == ctx &&
				       other->nfences &&
				       READ_ONCE(other->fences[other->nfences - 1]->state) !=
					APPLE_VXD_FENCE_SIGNALLED;
		u32 dep = 0;

		BUILD_BUG_ON(APPLE_VXD_MAX_PIPES != 2);
		/*
		 * AppleVXD393 (0xfffffff006916bd4 / 0xfffffff006916ccc) chains
		 * onto any in-flight same-context picture on the other core
		 * regardless of whether that picture is a reference, so the
		 * host never lets one core overtake and overwrite its inter-
		 * core sync register while the other core is still active.
		 */
		if (other_in_flight) {
			u32 w4 = first_p[VXD_PKT_W4 / 4];
			u32 wait_bit = (w4 & 0xf0000) == 0x10000 ?
				       VXD_MSVDX_SYNC_WAIT_H264 :
				       VXD_MSVDX_SYNC_WAIT_OTHER;

			dep = other->sync_id |
			      (other_pipe << VXD_MSVDX_SYNC_CORE_SHIFT) |
			      wait_bit;
		}
		sync_w6 = dep | (not_ref ? 0 : VXD_MSVDX_SYNC_REF);
		job->sync_id = fence_id;
	}
	job->submitted = true;
	spin_unlock_irqrestore(&vxd->job_lock, flags);

	/*
	 * After a GART change: D5500 writes 0x1008 = 0xf00, dual-core A8X
	 * writes 1 to both cores' 0xb000/0x1b000 MMU-invalidate registers,
	 * and single-core A6..A8 set flag 0x10 on the first decode message.
	 */
	mutex_lock(&vxd->gart.lock);
	gart_dirty = vxd->gart.dirty;
	vxd->gart.dirty = false;
	mutex_unlock(&vxd->gart.lock);
	if (gart_dirty) {
		if (!vxd_classic_mbox(vxd)) {
			vxd_write(vxd, VXD_REG_MMU_CONTROL1,
				  VXD_MMU_INVALDC_ALL);
		} else if (dual_msvdx) {
			unsigned int m;

			for (m = 0; m < vxd_num_mboxes(vxd); m++)
				vxd_write(vxd, vxd_core_off(vxd, m) +
					  VXD_MSVDX_HOST_MMU_INVAL, 1);
		}
	}

	for (i = 0, off = 0; i < n; i++) {
		u32 *pkt = (u32 *)(cb->pkt + off);
		int type;

		off += VXD_PKT_HDR_BYTES + pkt[1];
		type = apple_vxd_packet_msg(vxd, pkt,
					    single_fence ? fence_id :
					    vxd_fence_id(seq, i, run->pipe),
					    ctx->hw_ctx, i == n - 1, msg);
		if (dual_msvdx)
			msg[6] = sync_w6;
		/*
		 * Single-core A6 to A8 have no host MMU-invalidate register
		 * (0x1008 is the A8's operating mode); their firmware
		 * invalidates the MMU for a decode message with flag 0x10.
		 */
		if (!i && gart_dirty && vxd_classic_mbox(vxd) && !dual_msvdx)
			msg[1] |= VXD_MSVDX_FLAG_INVALIDATE_MMU;
		if (i >= first_armed)
			fences[i - first_armed]->type = type;
		ret = vxd_msg_push_core(vxd, mbox, msg, &ticket);
		if (ret)
			break;
		pushed++;
	}
	if (ret) {
		if (dual_msvdx && pushed > 0 && ret == -ENODEV &&
		    READ_ONCE(vxd->fw_panicked)) {
			dev_warn(vxd->dev,
				 "decode: push %u of %d interrupted by firmware panic; leaving job armed for panic recovery\n",
				 pushed + 1, n);
			schedule_delayed_work(&job->watchdog,
					      msecs_to_jiffies(APPLE_VXD_JOB_TIMEOUT_MS));
			mutex_unlock(&vxd->power_lock);
			return 0;
		}
		dev_err(vxd->dev, "decode: push %u of %d failed: %d%s\n", pushed + 1,
			n, ret, pushed ? "; the command buffer stays quarantined" : "");
		if (!pushed && gart_dirty && vxd_classic_mbox(vxd) && !dual_msvdx) {
			/* The A8's invalidate never reached the firmware. */
			mutex_lock(&vxd->gart.lock);
			vxd->gart.dirty = true;
			mutex_unlock(&vxd->gart.lock);
		}
		spin_lock_irqsave(&vxd->job_lock, flags);
		job->submitted = false;
		job->nfences = 0;
		spin_unlock_irqrestore(&vxd->job_lock, flags);
		if (pushed)
			goto out_fences;	/* release leaves the buffer DEVICE */
		goto out_unbind;
	}

	schedule_delayed_work(&job->watchdog,
			      msecs_to_jiffies(APPLE_VXD_JOB_TIMEOUT_MS));
	mutex_unlock(&vxd->power_lock);
	return 0;

out_unbind:
	spin_lock_irqsave(&vxd->mbox_lock, flags);
	if (cb->state == APPLE_VXD_CMDBUF_DEVICE && cb->fence == last) {
		cb->state = APPLE_VXD_CMDBUF_HOST;
		cb->fence = NULL;
		last->cmdbuf = NULL;
	}
	spin_unlock_irqrestore(&vxd->mbox_lock, flags);
out_fences:
	for (i = 0; i < narmed; i++)
		if (fences[i])
			apple_vxd_fence_release(vxd, fences[i]);
out_unlock:
	mutex_unlock(&vxd->power_lock);
	return ret;
}
