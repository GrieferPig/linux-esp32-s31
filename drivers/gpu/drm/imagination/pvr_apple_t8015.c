// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple A11 (T8015): the G10P GFX firmware's coprocessor and memory.
 *
 * The firmware runs on "gfx-kf", an A7IOP coprocessor, and speaks RTKit
 * (version 12) through an ASC mailbox. As on the A10 it is booted by
 * programming its 1 MiB window into Fender and the IOP and setting Fender's
 * run bit, and it powers the Rogue core through Fender's power state. The
 * coprocessor only starts cleanly out of a PMGR reset of the GFX power
 * domain, which stays on by itself (auto-enable): every boot pulses it.
 *
 * The init data (pvr_apple_g10p_layout.c) follow the G10P firmware, not the
 * A10's. It runs compute jobs from any VM; geometry and fragment jobs are
 * not written yet.
 *
 * Messages, AGX endpoints:
 *   0x20  init: 0x81 << 48 | physical address of the init page
 *   0x21  doorbell: 0x83 << 48 | class makes the firmware scan its rings
 */

#include "pvr_apple.h"
#include "pvr_apple_chip.h"
#include "pvr_apple_g10p_layout.h"
#include "pvr_context.h"
#include "pvr_device.h"
#include "pvr_job.h"
#include "pvr_rogue_cr_defs.h"
#include "pvr_vm.h"

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/soc/apple/rtkit.h>

/*
 * MMU registers the firmware drives, also written by the host with the GPU
 * idle and powered:
 *  - +0x17020: invalidation, level | context << 3 (fw 0x19cd4: 4 = all
 *    levels, 2, 1), polled until the level bits clear;
 *  - +0x17030/+0x17038: context index, then that context's root PFN (fw
 *    0x19abe, at power-up).
 */
#define G10P_RGX_MMU_INVAL		0x17020
#define G10P_MMU_INVAL_ALL		BIT(2)
#define G10P_RGX_MMU_CONTEXT		0x17030
#define G10P_RGX_MMU_ROOT		0x17038

/*
 * The MMU's fault status, as the AGXG10P kext decodes it for its "BIF page
 * fault" report (kext 0x41e48): bit 0 valid, bits 1..3 reason (3: PM
 * protected), bit 4 read, bits 5..6 page-table level, bits 8..15 requester,
 * bits 16..20 MMU context, and bits 30..63 the address's bits 6..39: the
 * address is the value shifted right by 24, its low 6 bits cleared. The
 * firmware reads it and +0x11108 (bit 0 fault, bits 2..3 type) in its
 * page-fault handler.
 */
#define G10P_RGX_MMU_FAULT		0x17040
#define G10P_RGX_FAULT_STATUS		0x11108

/*
 * Cache command and status. The GPU holds shader stores until 0x40 writes
 * them out; 0x20 alone wedges the cache unit, so it is never sent.
 */
#define G10P_RGX_CACHE_CMD		0x18030
#define G10P_RGX_CACHE_STATUS		0x18038
#define G10P_CACHE_WRITE_OUT		0x40

#define APPLE_EP_AGX_INIT		0x20
#define APPLE_EP_AGX_DOORBELL		0x21
#define APPLE_MSG_INIT			(0x81ull << 48)
#define APPLE_MSG_KICK			(0x83ull << 48)

/* Fender beyond the power state: the firmware window, the run bit */
#define FENDER_PERF_STATE_MAX		2	/* the ADT's gpu-num-perf-states */
#define FENDER_WINDOW			0x200c
#define FENDER_RUN			0x2048
#define FENDER_RUN_ENABLE		BIT(0)

/*
 * The G10P's ID: its Rogue ID registers read 0 (CORE_REVISION and PBVNC,
 * the designer and changeset fields alike); only CORE_ID holds a value.
 * The driver gives the core an ID of its own, after the A10's 13.10.6.2.
 */
#define T8015_CORE_ID			0x7e1
#define T8015_BVNC_B			14
#define T8015_BVNC_V			10
#define T8015_BVNC_N			6
#define T8015_BVNC_C			2

/* A7IOP: the IOP's copy of the firmware window */
#define IOP_WINDOW			0x0008
#define IOP_WINDOW_ENABLE		0x0038

struct pvr_apple_t8015 {
	void __iomem *iop;
	struct apple_rtkit *rtk;
	struct reset_control *reset;

	void *win;		/* the window, then host RAM for I/O entry 0 */
	dma_addr_t win_dma;
	size_t win_next;	/* RTKit buffers are carved after the image */
	dma_addr_t heap_dma;
	bool rtk_idle;		/* RTKit's mailbox stopped while the GPU is off */
};

static int pvr_apple_t8015_shmem_setup(void *cookie, struct apple_rtkit_shmem *bfr)
{
	struct pvr_apple *apple = cookie;
	struct pvr_apple_t8015 *t = apple->chip_data;
	size_t size = ALIGN(bfr->size, SZ_4K);

	if (bfr->iova) {
		/* Firmware-chosen address: must lie inside the window */
		if (bfr->iova + bfr->size > PVR_APPLE_G10P_WINDOW_SIZE)
			return -EINVAL;
		bfr->buffer = t->win + bfr->iova;
		bfr->is_mapped = true;
		return 0;
	}
	if (t->win_next + size > pvr_apple_g10p_init_offset())
		return -ENOMEM;
	bfr->iova = t->win_next;
	bfr->buffer = t->win + t->win_next;
	t->win_next += size;
	return 0;
}

static void pvr_apple_t8015_shmem_destroy(void *cookie, struct apple_rtkit_shmem *bfr)
{
	/* Carved from the window, which lives as long as the device */
}

static void pvr_apple_t8015_recv_message(void *cookie, u8 endpoint, u64 message)
{
	struct pvr_apple *apple = cookie;

	dev_dbg(apple_dev(apple), "firmware ep %#x: %#016llx\n", endpoint, message);
}

static void pvr_apple_t8015_crashed(void *cookie, const void *crashlog, size_t size)
{
	struct pvr_apple *apple = cookie;

	dev_err(apple_dev(apple), "GFX firmware crashed (%zu byte crashlog)\n", size);
	if (crashlog)
		print_hex_dump(KERN_ERR, "crashlog: ", DUMP_PREFIX_OFFSET, 16, 4, crashlog, size,
			       false);
	pvr_apple_firmware_fault(apple);
}

static const struct apple_rtkit_ops pvr_apple_t8015_rtkit_ops = {
	.crashed = pvr_apple_t8015_crashed,
	.recv_message = pvr_apple_t8015_recv_message,
	.shmem_setup = pvr_apple_t8015_shmem_setup,
	.shmem_destroy = pvr_apple_t8015_shmem_destroy,
};

/* The window is programmed in two copies: Fender (4-byte stride) and IOP (8). */
static void pvr_apple_t8015_set_window(struct pvr_apple *apple)
{
	struct pvr_apple_t8015 *t = apple->chip_data;
	const u32 fields[] = {
		lower_32_bits(t->win_dma), upper_32_bits(t->win_dma),
		0, 0, PVR_APPLE_G10P_WINDOW_SIZE, 0,
	};
	unsigned int i;

	writel(0, t->iop + IOP_WINDOW_ENABLE);
	for (i = 0; i < ARRAY_SIZE(fields); i++) {
		writel(fields[i], apple->fender + FENDER_WINDOW + 4 * i);
		writel(fields[i], t->iop + IOP_WINDOW + 8 * i);
	}
	writel(1, t->iop + IOP_WINDOW_ENABLE);
}

static int pvr_apple_t8015_init(struct pvr_apple *apple)
{
	struct device *dev = apple_dev(apple);
	struct platform_device *pdev = to_platform_device(dev);
	struct pvr_apple_layout *layout = &apple->layout;
	struct pvr_apple_t8015 *t;
	int err;

	t = devm_kzalloc(dev, sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	apple->chip_data = t;

	t->iop = devm_platform_ioremap_resource_byname(pdev, "iop");
	if (IS_ERR(t->iop))
		return PTR_ERR(t->iop);
	t->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(t->reset))
		return dev_err_probe(dev, PTR_ERR(t->reset), "no GFX reset\n");

	/* The firmware addresses host memory physically through its own MMU. */
	err = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(40));
	if (err)
		return err;
	t->win = dmam_alloc_coherent(dev, PVR_APPLE_G10P_WINDOW_ALLOC, &t->win_dma, GFP_KERNEL);
	apple->heap = dmam_alloc_coherent(dev, PVR_APPLE_G10P_HEAP_SIZE, &t->heap_dma,
					  GFP_KERNEL);
	if (!t->win || !apple->heap)
		return -ENOMEM;
	if (!IS_ALIGNED(t->win_dma, SZ_16K))
		return dev_err_probe(dev, -EINVAL, "firmware window %pad not 16 KiB aligned\n",
				     &t->win_dma);
	t->win_next = PVR_APPLE_G10P_FW_RUNTIME;

	BUILD_BUG_ON(PVR_APPLE_G10P_CODE_BASE != PVR_APPLE_USCCODE_HEAP_BASE);

	/* The firmware writes into its image while it runs: the copy is for a reset */
	err = pvr_apple_fw_load(apple, PVR_APPLE_G10P_FW_RUNTIME);
	if (err)
		return err;
	memcpy(t->win, apple->fw_image, apple->fw_size);

	t->rtk = devm_apple_rtkit_init(dev, apple, NULL, 0, &pvr_apple_t8015_rtkit_ops);
	if (IS_ERR(t->rtk))
		return dev_err_probe(dev, PTR_ERR(t->rtk), "RTKit init failed\n");

	/*
	 * Compute only. The geometry and fragment stamps are where the G10P
	 * layout puts them, so that reading them sees 0, not heap word 0.
	 * A new page-table root goes through pvr_apple_t8015_switch_vm().
	 */
	layout->stamp[APPLE_ENGINE_COMPUTE] = pvr_apple_g10p_stamp_offset();
	layout->stamp[APPLE_ENGINE_GEOM] = pvr_apple_g10p_ta_stamp_offset();
	layout->stamp[APPLE_ENGINE_FRAG] = pvr_apple_g10p_3d_stamp_offset();
	layout->producer[APPLE_ENGINE_COMPUTE] = pvr_apple_g10p_compute_producer();
	layout->mmu_root = pvr_apple_g10p_mmu_root_offset();
	layout->mmu_gen = pvr_apple_g10p_mmu_gen_offset();
	/*
	 * The firmware posts an event per completed job and spins while its
	 * 256-entry event ring is full: the common code acknowledges them.
	 */
	layout->event_consumer = pvr_apple_g10p_event_consumer();
	layout->event_producer = pvr_apple_g10p_event_producer();
	layout->events = pvr_apple_g10p_event_entry(0);
	layout->event_size = pvr_apple_g10p_event_entry(1) - layout->events;
	return 0;
}

/*
 * A PMGR reset of the GFX domain: quiesce (DEV_DISABLE), reset, and release
 * in the opposite order. Without it the coprocessor starts but stalls.
 */
static int pvr_apple_t8015_reset(struct pvr_apple *apple)
{
	struct pvr_apple_t8015 *t = apple->chip_data;
	int err;

	err = reset_control_assert(t->reset);
	if (err)
		return err;
	usleep_range(2000, 3000);
	return reset_control_deassert(t->reset);
}

static int pvr_apple_t8015_boot(struct pvr_apple *apple)
{
	struct pvr_apple_t8015 *t = apple->chip_data;
	struct device *dev = apple_dev(apple);
	int err;

	/* The mailbox first: the firmware talks as soon as it runs */
	if (t->rtk_idle) {
		err = apple_rtkit_reinit(t->rtk);
		if (err)
			return err;
		t->rtk_idle = false;
	}
	writel(readl(apple->fender + FENDER_RUN) & ~FENDER_RUN_ENABLE, apple->fender + FENDER_RUN);
	err = pvr_apple_t8015_reset(apple);
	if (err) {
		dev_err(dev, "GFX reset failed: %d\n", err);
		return err;
	}
	pvr_apple_t8015_set_window(apple);
	writel(readl(apple->fender + FENDER_RUN) | FENDER_RUN_ENABLE, apple->fender + FENDER_RUN);

	err = apple_rtkit_boot(t->rtk);
	if (err) {
		dev_err(dev, "GFX firmware boot failed: %d\n", err);
		goto err_stop;
	}
	err = apple_rtkit_start_ep(t->rtk, APPLE_EP_AGX_INIT);
	if (!err)
		err = apple_rtkit_start_ep(t->rtk, APPLE_EP_AGX_DOORBELL);
	if (err)
		goto err_shutdown;

	err = pvr_apple_fender_power_on(apple);
	if (err)
		goto err_shutdown;
	return 0;

err_shutdown:
	apple_rtkit_shutdown(t->rtk);
err_stop:
	writel(readl(apple->fender + FENDER_RUN) & ~FENDER_RUN_ENABLE, apple->fender + FENDER_RUN);
	return err;
}

/* The window and heap layouts: see pvr_apple_g10p_layout.c */
static int pvr_apple_t8015_start(struct pvr_apple *apple)
{
	struct pvr_apple_t8015 *t = apple->chip_data;
	struct device *dev = apple_dev(apple);
	u32 init = pvr_apple_g10p_init_offset();
	u32 ready;
	int err;

	memset(t->win + init, 0, PVR_APPLE_G10P_WINDOW_ALLOC - init);
	memset(apple->heap, 0, PVR_APPLE_G10P_HEAP_SIZE);
	/* No geometry or fragment queues yet: their G10P layout is unverified */
	pvr_apple_g10p_build(t->win, t->win_dma, apple->heap, t->heap_dma, apple->vm_root);
	wmb();

	err = apple_rtkit_send_message(t->rtk, APPLE_EP_AGX_INIT,
				       APPLE_MSG_INIT | (t->win_dma + init), NULL, false);
	if (err)
		return err;
	err = read_poll_timeout(heap_read32, ready, ready == 1, 1000, 3000000, false, apple,
				pvr_apple_g10p_ready_offset());
	if (err) {
		dev_err(dev, "GFX firmware did not accept init data\n");
		return err;
	}
	/* Runtime PM starts the firmware again on every resume: log the first start only */
	if (apple->fw_ready)
		dev_dbg(dev, "GFX firmware restarted\n");
	else
		dev_info(dev, "GFX firmware initialized (window %pad, heap %pad)\n", &t->win_dma,
			 &t->heap_dma);
	return 0;
}

/*
 * Shut the firmware down and power the GPU off through state 0. A wedged or
 * crashed firmware may not answer: go on regardless; the next boot resets
 * the coprocessor.
 */
static void pvr_apple_t8015_stop(struct pvr_apple *apple, bool recover)
{
	struct pvr_apple_t8015 *t = apple->chip_data;

	pvr_apple_request_power_state(apple, 0);
	if (READ_ONCE(apple->stopping))
		apple_rtkit_shutdown_terminal(t->rtk);
	else if (apple_rtkit_shutdown(t->rtk) && recover)
		apple_rtkit_reinit(t->rtk);
	writel(readl(apple->fender + FENDER_RUN) & ~FENDER_RUN_ENABLE,
	       apple->fender + FENDER_RUN);
}

static void pvr_apple_t8015_idle(struct pvr_apple *apple)
{
	struct pvr_apple_t8015 *t = apple->chip_data;

	/* its mailbox would keep the GPU's power domain on */
	if (READ_ONCE(apple->stopping))
		t->rtk_idle = true;
	else
		t->rtk_idle = !apple_rtkit_mbox_stop(t->rtk);
}

static void pvr_apple_t8015_restore_image(struct pvr_apple *apple)
{
	struct pvr_apple_t8015 *t = apple->chip_data;

	/* The window as at probe: the image, zeroes after it, RTKit buffers anew */
	memset(t->win, 0, pvr_apple_g10p_init_offset());
	memcpy(t->win, apple->fw_image, apple->fw_size);
	t->win_next = PVR_APPLE_G10P_FW_RUNTIME;
	/*
	 * And no fault on record: pvr_apple_fw_start() clears &pvr_apple.fault
	 * before start() zeroes the heap, and a check in between must not see
	 * the old firmware's fault.
	 */
	WRITE_ONCE(*(__le32 *)(apple->heap + pvr_apple_g10p_fault_record()), 0);
	wmb();
}

static int pvr_apple_t8015_kick(struct pvr_apple *apple)
{
	struct pvr_apple_t8015 *t = apple->chip_data;

	return apple_rtkit_send_message(t->rtk, APPLE_EP_AGX_DOORBELL, APPLE_MSG_KICK, NULL,
					false);
}

/* With the core powered by boot: check CORE_ID, then report the driver's ID */
static int pvr_apple_t8015_read_gpu_id(struct pvr_apple *apple, struct pvr_gpu_id *gpu_id)
{
	u32 id = pvr_cr_read32(apple->pvr_dev, ROGUE_CR_CORE_ID);

	if (id != T8015_CORE_ID) {
		dev_err(apple_dev(apple), "CORE_ID %#x is not the A11's\n", id);
		return -ENODEV;
	}
	gpu_id->b = T8015_BVNC_B;
	gpu_id->v = T8015_BVNC_V;
	gpu_id->n = T8015_BVNC_N;
	gpu_id->c = T8015_BVNC_C;
	return 0;
}

static void pvr_apple_t8015_write_compute(struct pvr_apple *apple, u32 seq, u64 stream,
					  u64 ctx_state)
{
	pvr_apple_g10p_write_compute_job(apple->heap, seq, stream, ctx_state);
}

/*
 * Log the MMU fault the GPU latched, if any, and the firmware's record of
 * it. A faulting job does not finish; the firmware records the fault in
 * memory (pvr_apple_t8015_fault_recorded()) and posts an event of type 4.
 */
static void pvr_apple_t8015_report_fault(struct pvr_apple *apple)
{
	u64 v = pvr_cr_read64(apple->pvr_dev, G10P_RGX_MMU_FAULT);
	u32 status = pvr_cr_read32(apple->pvr_dev, G10P_RGX_FAULT_STATUS);
	u32 rec = pvr_apple_g10p_fault_record();

	if (!(v & 1)) {
		dev_warn(apple_dev(apple),
			 "no GPU MMU fault latched (status %#x, firmware record %u class %u)\n",
			 status, heap_read32(apple, rec), heap_read32(apple, rec + 4));
		return;
	}
	dev_warn(apple_dev(apple),
		 "GPU MMU fault: %s va=%#llx reason=%llu level=%llu requester=%#llx context=%llu (status %#x, firmware record %u class %u)\n",
		 v & BIT(4) ? "read" : "write", (v >> 24) & 0xffffffffc0ull, (v >> 1) & 7,
		 (v >> 5) & 3, (v >> 8) & 0xff, (v >> 16) & 0x1f, status,
		 heap_read32(apple, rec), heap_read32(apple, rec + 4));
}

/* A job that timed out: its fault, unless the fault was caught and logged */
static void pvr_apple_t8015_report_hang(struct pvr_apple *apple)
{
	if (!READ_ONCE(apple->fault))
		pvr_apple_t8015_report_fault(apple);
}

static bool pvr_apple_t8015_fault_recorded(struct pvr_apple *apple)
{
	return heap_read32(apple, pvr_apple_g10p_fault_record()) != 0;
}

/* Compute jobs only: the G10P geometry and fragment commands are not written yet */
static int pvr_apple_t8015_prepare_job(struct pvr_apple *apple, struct pvr_job *job)
{
	if (job->type != DRM_PVR_JOB_TYPE_COMPUTE)
		return -EOPNOTSUPP;
	return 0;
}

/* Fender in a running perf state, no transition: RGX may be accessed */
static bool pvr_apple_t8015_rgx_up(struct pvr_apple *apple)
{
	u32 ctrl = readl(apple->fender + FENDER_CTRL);
	u32 power = readl(apple->fender + FENDER_POWER_STATE);
	u32 state = power & 0xf;

	return !(ctrl & BIT(29)) && !(power & FENDER_POWER_REQUEST) && state &&
	       state <= FENDER_PERF_STATE_MAX;
}

/*
 * GPU context 0 onto @root. The firmware loads every context's root from
 * T+0x914c at power-up (fw 0x19abe); powered, write what it would then,
 * and invalidate all levels of context 0 as its generation check does
 * (fw 0x19cd4). The generic generation bump follows.
 */
static void pvr_apple_t8015_switch_vm(struct pvr_apple *apple, dma_addr_t root)
{
	struct pvr_device *pvr_dev = apple->pvr_dev;
	u32 inval;

	pvr_apple_g10p_set_root(apple->heap, root);
	wmb();
	if (!pvr_apple_t8015_rgx_up(apple))
		return;
	pvr_cr_write32(pvr_dev, G10P_RGX_MMU_CONTEXT, 0);
	pvr_cr_write32(pvr_dev, G10P_RGX_MMU_ROOT, (u32)(root >> 12));
	pvr_cr_write32(pvr_dev, G10P_RGX_MMU_INVAL, G10P_MMU_INVAL_ALL);
	if (read_poll_timeout_atomic(pvr_cr_read32, inval, !(inval & G10P_MMU_INVAL_ALL), 1,
				     10000, false, pvr_dev, G10P_RGX_MMU_INVAL))
		dev_err(apple_dev(apple), "GPU MMU invalidation did not complete: %#x\n", inval);
}

/*
 * The stores of a finished compute job are not in memory until the host
 * sends cache command 0x40: wait for the status' bit 0, then 2 ms, as the
 * data can land after it.
 */
static int pvr_apple_t8015_write_out(struct pvr_apple *apple)
{
	struct pvr_device *pvr_dev = apple->pvr_dev;
	u64 status;
	int err;

	if (!pvr_apple_t8015_rgx_up(apple))
		return -EAGAIN;
	pvr_cr_write32(pvr_dev, G10P_RGX_CACHE_CMD, G10P_CACHE_WRITE_OUT);
	udelay(10);
	err = read_poll_timeout(pvr_cr_read64, status, status & 1, 10, 10000, false, pvr_dev,
				G10P_RGX_CACHE_STATUS);
	usleep_range(2000, 2500);
	return err;
}

const struct pvr_apple_chip pvr_apple_chip_t8015 = {
	.fw_name = "apple/gfx-t8015.bin",
	.perf_state_max = FENDER_PERF_STATE_MAX,
	.compute_slots = PVR_APPLE_G10P_JOB_SLOTS,
	.read_gpu_id = pvr_apple_t8015_read_gpu_id,
	.init = pvr_apple_t8015_init,
	.boot = pvr_apple_t8015_boot,
	.start = pvr_apple_t8015_start,
	.stop = pvr_apple_t8015_stop,
	.idle = pvr_apple_t8015_idle,
	.restore_image = pvr_apple_t8015_restore_image,
	.kick = pvr_apple_t8015_kick,
	.write_compute = pvr_apple_t8015_write_compute,
	.prepare_job = pvr_apple_t8015_prepare_job,
	.switch_vm = pvr_apple_t8015_switch_vm,
	.write_out = pvr_apple_t8015_write_out,
	.report_hang = pvr_apple_t8015_report_hang,
	.report_fault = pvr_apple_t8015_report_fault,
	.fault_recorded = pvr_apple_t8015_fault_recorded,
};
