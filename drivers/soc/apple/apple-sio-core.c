// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple S8000/T8010/T8015 SmartIO coprocessor driver
 *
 * Copyright (C) 2026 Paul Praschl
 */

#include <clocksource/arm_arch_timer.h>
#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/refcount.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/apple/sio.h>
#include <linux/xarray.h>

/*
 * AppleA7IOP register layout. Version 2 (S8000, T8010) and version 1 (T7000
 * and T7001, the A8 and A8X) differ only in where the registers sit; iOS's
 * AppleA7IOPV1 and AppleA7IOPV2 program them in the same order. The A7
 * (S5L8960X) block has the version 1 layout.
 */
struct apple_sio_regs {
	u32 remap_ap_lo;
	u32 remap_ap_hi;
	u32 remap_iop_lo;
	u32 remap_iop_hi;
	u32 remap_size_lo;
	u32 remap_size_hi;
	u32 remap_enable;
	u32 cpu_control;
	u32 time_lo;
	u32 time_hi;
	u32 mbox;		/* base of the mailbox registers below */
	/* Mailbox registers, relative to mbox */
	u32 mask_set;
	u32 mask_clear;
	u32 tx_status;
	u32 tx_message;
	u32 rx_status;
	u32 rx_message;
	/*
	 * V4 (T8015): the ASC wrapper's mailbox. A message is two 64-bit
	 * words, SmartIO's in the first and zero in the second
	 * (AppleSmartIO::sendMessage), and each FIFO event has its own
	 * interrupt line, which AppleA7IOPV4 never masks in the block.
	 */
	bool wide;
	bool no_mask;
	bool no_irq_status;
	bool mirror;		/* V2: mask writes are mirrored at 0xc00/0xc04 */
	bool legacy_status;	/* V2: an older IRQ status at 0xb84 */
	bool enable_tx;		/* V1: the AP enables the A2I FIFO itself */
	/* A7: neither set nor wait for the A2I enable bit, as measured on a J72 */
	bool tx_no_enable;
	/* A7: the boot loader leaves a remap on; turn it off before replacing it */
	bool remap_off_first;
};

#define APPLE_SIO_CPU_RUN		BIT(4)
#define APPLE_SIO_TIME_CONTROL		0x080c
#define APPLE_SIO_IRQ_STATUS_LEGACY	0x0b84
#define APPLE_SIO_IRQ_STATUS		0x0b88
#define APPLE_SIO_MASK_SET_MIRROR	0x0c00
#define APPLE_SIO_MASK_CLEAR_MIRROR	0x0c04

/* The A7IOP mailbox registers, relative to apple_sio_regs.mbox */
#define APPLE_SIO_A7IOP_MBOX \
	.mask_set = 0x00, .mask_clear = 0x04, .tx_status = 0x08, \
	.tx_message = 0x10, .rx_status = 0x20, .rx_message = 0x38


static const struct apple_sio_regs apple_sio_regs_v2 = {
	.remap_ap_lo = 0x08,
	.remap_ap_hi = 0x10,
	.remap_iop_lo = 0x18,
	.remap_iop_hi = 0x20,
	.remap_size_lo = 0x28,
	.remap_size_hi = 0x30,
	.remap_enable = 0x38,
	.cpu_control = 0x44,
	.time_lo = 0xc030,
	.time_hi = 0xc038,
	.mbox = 0x4000,
	APPLE_SIO_A7IOP_MBOX,
	.mirror = true,
	.legacy_status = true,
};

static const struct apple_sio_regs apple_sio_regs_v1 = {
	.remap_ap_lo = 0x08,
	.remap_ap_hi = 0x0c,
	.remap_iop_lo = 0x10,
	.remap_iop_hi = 0x14,
	.remap_size_lo = 0x18,
	.remap_size_hi = 0x1c,
	.remap_enable = 0x20,
	.cpu_control = 0x28,
	.time_lo = 0x810,
	.time_hi = 0x818,
	.mbox = 0x1000,
	APPLE_SIO_A7IOP_MBOX,
	.enable_tx = true,
};

static const struct apple_sio_regs apple_sio_regs_s5l8960x = {
	.remap_ap_lo = 0x08,
	.remap_ap_hi = 0x0c,
	.remap_iop_lo = 0x10,
	.remap_iop_hi = 0x14,
	.remap_size_lo = 0x18,
	.remap_size_hi = 0x1c,
	.remap_enable = 0x20,
	.cpu_control = 0x28,
	.time_lo = 0x810,
	.time_hi = 0x818,
	.mbox = 0x1000,
	APPLE_SIO_A7IOP_MBOX,
	.tx_no_enable = true,
	.remap_off_first = true,
};

/*
 * AppleA7IOPV4 (the A11's "iop,t8015" wrapper): the remap window and CPU
 * control of V2, the timebase at 0x10030 and the mailbox at 0x8000 with
 * its control words at 0x108 (inbox) and 0x10c (outbox) and its FIFOs at
 * 0x800 and 0x830.
 */
static const struct apple_sio_regs apple_sio_regs_v4 = {
	.remap_ap_lo = 0x08,
	.remap_ap_hi = 0x10,
	.remap_iop_lo = 0x18,
	.remap_iop_hi = 0x20,
	.remap_size_lo = 0x28,
	.remap_size_hi = 0x30,
	.remap_enable = 0x38,
	.cpu_control = 0x44,
	.time_lo = 0x10030,
	.time_hi = 0x10038,
	.mbox = 0x8000,
	.mask_set = 0x100,
	.mask_clear = 0x104,
	.tx_status = 0x108,
	.tx_message = 0x800,
	.rx_status = 0x10c,
	.rx_message = 0x830,
	.wide = true,
	.no_mask = true,
	.no_irq_status = true,
	.tx_no_enable = true,
};

#define APPLE_SIO_MBOX_ENABLE		BIT(0)
#define APPLE_SIO_MBOX_EMPTY		BIT(17)
#define APPLE_SIO_MBOX_ERROR		GENMASK(19, 18)

#define APPLE_SIO_MSG_ENDPOINT		GENMASK_ULL(7, 0)
#define APPLE_SIO_MSG_TAG		GENMASK_ULL(15, 8)
#define APPLE_SIO_MSG_OPCODE		GENMASK_ULL(23, 16)
#define APPLE_SIO_MSG_PARAMETER		GENMASK_ULL(31, 24)
#define APPLE_SIO_MSG_DATA		GENMASK_ULL(63, 32)

#define APPLE_SIO_OP_DMA_ERROR		0x66
#define APPLE_SIO_OP_DMA_COMPLETE	0x68
#define APPLE_SIO_DMA_COMPLETE_TAGGED	BIT(7)
#define APPLE_SIO_OP_ERROR		0x6a
#define APPLE_SIO_OP_READY		0x6d
#define APPLE_SIO_READY_PARAMETER	0x03	/* SMARTIO_PROTOCOL_VERSION */
#define APPLE_SIO_RX_IRQ_INDEX		2
#define APPLE_SIO_READY_TIMEOUT_MS	5000
#define APPLE_SIO_TX_TIMEOUT_US		200000
#define APPLE_SIO_RX_DRAIN_LIMIT	256
#define APPLE_SIO_REQUEST_TIMEOUT_MS	1000
#define APPLE_SIO_DESC0_SIZE		0x7ff8
#define APPLE_SIO_DESC0_COUNT		0x0aaa
#define APPLE_SIO_DESC0_SLOT_SIZE	(3 * sizeof(u32))
#define APPLE_SIO_DESC1_SIZE		0x10400
#define APPLE_SIO_DESC1_COUNT		0x1040
#define APPLE_SIO_SETUP_COMMANDS	10

struct apple_sio_hw {
	const struct apple_sio_regs *regs;
	/* Region setup commands the firmware takes (NULL: all of them) */
	const u8 *setup;
	unsigned int num_setup;
	/* Commands 2-5 (ep0_spi, ep3_aux) may be rejected by older firmware */
	bool optional_regions;
	const struct apple_sio_dma_range *dma_ranges;
	unsigned int num_dma_ranges;
};

struct apple_sio_region {
	void *buffer;
	dma_addr_t dma;
	size_t size;
};

struct apple_sio_async {
	struct apple_sio *sio;
	struct list_head shutdown_node;
	struct completion done;
	refcount_t refs;
	apple_sio_async_callback_t callback;
	void *callback_data;
	unsigned long key;
	u8 endpoint;
	u8 tag;
	u8 expected_opcode;
	int status;
	u64 response;
	bool active;
};

struct apple_sio {
	struct device *dev;
	int irq;
	bool irq_requested;
	bool irq_enabled;
	void __iomem *base;
	void __iomem *mbox;
	const struct apple_sio_regs *regs;
	void *firmware_buffer;
	dma_addr_t firmware_dma;
	size_t firmware_size;
	struct completion ready;
	struct completion setup_done;
	/* Serialize access to the single-entry transmit queue. */
	struct mutex tx_lock;
	/* Protect the final transmit status check and message write. */
	spinlock_t tx_hw_lock;
	/* Protect the per-endpoint tag bitmaps. */
	spinlock_t tag_lock;
	/* Bit n set: tag n is in use on that endpoint (bit 0 is never used). */
	u32 tags[APPLE_SIO_MAX_ENDPOINTS];
	/* Unmatched messages per endpoint; under the pending xarray lock. */
	struct {
		apple_sio_notify_t fn;
		void *data;
	} notify[APPLE_SIO_MAX_ENDPOINTS];
	struct xarray pending;
	struct apple_sio_region ep0_general;
	struct apple_sio_region ep0_spi;
	struct apple_sio_region ep3_aux;
	struct apple_sio_region desc0;
	struct apple_sio_region desc1;
	unsigned long *desc0_bitmap;
	/* Protect contiguous Descriptor-0 slot allocation. */
	spinlock_t desc0_lock;
	struct platform_device *dma_pdev;
	const u8 *setup;
	unsigned int num_setup;
	unsigned int setup_index;
	bool optional_regions;
	unsigned int irq_count;
	unsigned int unmatched_count;
	u32 last_irq_legacy;
	u32 last_irq;
	u32 last_rx_status;
	u32 last_tx_status;
	u64 last_rx_message;
	u64 last_tx_message;
	int setup_status;
	bool running;
	bool stopping;
};

static struct apple_sio_async *
apple_sio_request_async_common(struct apple_sio *sio, u8 endpoint, u8 opcode,
			       u8 parameter, u32 data, u8 expected_opcode,
			       apple_sio_async_callback_t callback,
			       void *callback_data, bool atomic, int fixed_tag);

static void apple_sio_submit_setup(struct apple_sio *sio);

static const u8 apple_sio_setup_all[APPLE_SIO_SETUP_COMMANDS] = {
	0, 1, 2, 3, 4, 5, 6, 7, 8, 9,
};

static unsigned long apple_sio_request_key(u8 endpoint, u8 tag)
{
	return ((unsigned long)endpoint << 8) | tag;
}

/*
 * The firmware keeps 32 response slots per endpoint and indexes them by
 * tag - 1 (AppleSmartIODMAController::responseForEndpointAndTag), so tags
 * are allocated per endpoint in 1..APPLE_SIO_MAX_TAG. A negative @fixed_tag
 * takes the lowest free tag.
 */
static int apple_sio_tag_alloc(struct apple_sio *sio, u8 endpoint,
			       int fixed_tag)
{
	unsigned long flags;
	u32 *map;
	int tag;

	if (endpoint >= APPLE_SIO_MAX_ENDPOINTS ||
	    fixed_tag > APPLE_SIO_MAX_TAG || fixed_tag == 0)
		return -EINVAL;

	map = &sio->tags[endpoint];
	spin_lock_irqsave(&sio->tag_lock, flags);
	if (fixed_tag > 0) {
		tag = (*map & BIT(fixed_tag)) ? -EBUSY : fixed_tag;
	} else {
		tag = ffz(*map | BIT(0));
		if (tag > APPLE_SIO_MAX_TAG)
			tag = -EBUSY;
	}
	if (tag > 0)
		*map |= BIT(tag);
	spin_unlock_irqrestore(&sio->tag_lock, flags);

	return tag;
}

static void apple_sio_tag_free(struct apple_sio *sio, u8 endpoint, u8 tag)
{
	unsigned long flags;

	if (endpoint >= APPLE_SIO_MAX_ENDPOINTS || tag > APPLE_SIO_MAX_TAG)
		return;

	spin_lock_irqsave(&sio->tag_lock, flags);
	sio->tags[endpoint] &= ~BIT(tag);
	spin_unlock_irqrestore(&sio->tag_lock, flags);
}

void apple_sio_set_notify(struct apple_sio *sio, u8 endpoint,
			  apple_sio_notify_t notify, void *data)
{
	unsigned long flags;

	if (endpoint >= APPLE_SIO_MAX_ENDPOINTS)
		return;

	xa_lock_irqsave(&sio->pending, flags);
	sio->notify[endpoint].fn = notify;
	sio->notify[endpoint].data = data;
	xa_unlock_irqrestore(&sio->pending, flags);
}
EXPORT_SYMBOL_GPL(apple_sio_set_notify);

void *apple_sio_desc0_alloc(struct apple_sio *sio, unsigned int slots,
			    u32 *first_slot)
{
	unsigned long flags;
	unsigned long slot;
	void *buffer;

	if (!first_slot || !slots || slots > APPLE_SIO_DESC0_COUNT)
		return NULL;

	spin_lock_irqsave(&sio->desc0_lock, flags);
	slot = bitmap_find_next_zero_area(sio->desc0_bitmap,
					  APPLE_SIO_DESC0_COUNT, 0,
					  slots, 0);
	if (slot < APPLE_SIO_DESC0_COUNT)
		bitmap_set(sio->desc0_bitmap, slot, slots);
	spin_unlock_irqrestore(&sio->desc0_lock, flags);

	if (slot >= APPLE_SIO_DESC0_COUNT)
		return NULL;

	buffer = sio->desc0.buffer + slot * APPLE_SIO_DESC0_SLOT_SIZE;
	memset(buffer, 0, slots * APPLE_SIO_DESC0_SLOT_SIZE);
	*first_slot = slot;
	return buffer;
}
EXPORT_SYMBOL_GPL(apple_sio_desc0_alloc);

void apple_sio_desc0_free(struct apple_sio *sio, u32 first_slot,
			  unsigned int slots)
{
	unsigned long flags;

	if (!slots || first_slot >= APPLE_SIO_DESC0_COUNT ||
	    slots > APPLE_SIO_DESC0_COUNT - first_slot)
		return;

	spin_lock_irqsave(&sio->desc0_lock, flags);
	bitmap_clear(sio->desc0_bitmap, first_slot, slots);
	spin_unlock_irqrestore(&sio->desc0_lock, flags);
}
EXPORT_SYMBOL_GPL(apple_sio_desc0_free);

static bool apple_sio_can_read(struct apple_sio *sio, u32 status)
{
	return (sio->regs->wide || (status & APPLE_SIO_MBOX_ENABLE)) &&
	       !(status & (APPLE_SIO_MBOX_ERROR | APPLE_SIO_MBOX_EMPTY));
}

static u64 apple_sio_read_message(struct apple_sio *sio)
{
	u64 message = readq_relaxed(sio->mbox + sio->regs->rx_message);

	/* The second word takes the message off the FIFO */
	if (sio->regs->wide)
		readq_relaxed(sio->mbox + sio->regs->rx_message + 8);
	return message;
}

static void apple_sio_write_message(struct apple_sio *sio, u64 message)
{
	writeq_relaxed(message, sio->mbox + sio->regs->tx_message);
	if (sio->regs->wide)
		writeq_relaxed(0, sio->mbox + sio->regs->tx_message + 8);
}

static bool apple_sio_can_write(struct apple_sio *sio, u32 status)
{
	return (sio->regs->tx_no_enable || (status & APPLE_SIO_MBOX_ENABLE)) &&
	       !(status & APPLE_SIO_MBOX_ERROR) &&
	       (status & APPLE_SIO_MBOX_EMPTY);
}

static bool apple_sio_is_ready(u64 message)
{
	return FIELD_GET(APPLE_SIO_MSG_ENDPOINT, message) == 0 &&
	       FIELD_GET(APPLE_SIO_MSG_TAG, message) == 0 &&
	       FIELD_GET(APPLE_SIO_MSG_OPCODE, message) == APPLE_SIO_OP_READY &&
	       FIELD_GET(APPLE_SIO_MSG_PARAMETER, message) ==
			APPLE_SIO_READY_PARAMETER;
}

static void apple_sio_dispatch(struct apple_sio *sio, u64 message)
{
	struct apple_sio_async *request = NULL;
	apple_sio_notify_t notify = NULL;
	void *notify_data = NULL;
	unsigned long flags;
	bool matched = false;
	u8 endpoint = FIELD_GET(APPLE_SIO_MSG_ENDPOINT, message);
	u8 tag = FIELD_GET(APPLE_SIO_MSG_TAG, message);
	u8 opcode = FIELD_GET(APPLE_SIO_MSG_OPCODE, message);
	u8 parameter = FIELD_GET(APPLE_SIO_MSG_PARAMETER, message);
	unsigned long key = apple_sio_request_key(endpoint, tag);
	/*
	 * A DMA completion (0x68) refers to a command only with parameter
	 * bit 7 set (AppleSmartIODMA::_asyncAction). Without it, it is the
	 * channel-idle notification and its tag field is meaningless.
	 */
	bool tagged = opcode != APPLE_SIO_OP_DMA_COMPLETE ||
		      (parameter & APPLE_SIO_DMA_COMPLETE_TAGGED);

	if (apple_sio_is_ready(message)) {
		if (!READ_ONCE(sio->running) && !READ_ONCE(sio->stopping)) {
			WRITE_ONCE(sio->running, true);
			apple_sio_submit_setup(sio);
		}
		complete_all(&sio->ready);
		return;
	}

	xa_lock_irqsave(&sio->pending, flags);
	if (tagged)
		request = xa_load(&sio->pending, key);
	if (request && (opcode == request->expected_opcode ||
			opcode == APPLE_SIO_OP_ERROR ||
			opcode == APPLE_SIO_OP_DMA_ERROR)) {
		__xa_erase(&sio->pending, key);
		request->active = false;
		request->response = message;
		request->status = opcode == request->expected_opcode ? 0 : -EIO;
		matched = true;
	} else if (endpoint < APPLE_SIO_MAX_ENDPOINTS) {
		notify = sio->notify[endpoint].fn;
		notify_data = sio->notify[endpoint].data;
	}
	xa_unlock_irqrestore(&sio->pending, flags);

	if (!matched) {
		/* Acks of asynchronous submits, idle notifications, ... */
		sio->unmatched_count++;
		if (notify)
			notify(notify_data, message);
		return;
	}

	apple_sio_tag_free(sio, request->endpoint, request->tag);
	if (request->callback)
		request->callback(request->callback_data, request->status,
				  request->response);
	complete_all(&request->done);
	apple_sio_async_put(request);
}

static irqreturn_t apple_sio_irq(int irq, void *data)
{
	struct apple_sio *sio = data;
	unsigned int count = 0;
	u32 status;

	sio->irq_count++;
	if (sio->regs->legacy_status)
		sio->last_irq_legacy =
			readl_relaxed(sio->base + APPLE_SIO_IRQ_STATUS_LEGACY);
	if (!sio->regs->no_irq_status)
		sio->last_irq = readl_relaxed(sio->base + APPLE_SIO_IRQ_STATUS);
	while (count < APPLE_SIO_RX_DRAIN_LIMIT) {
		status = readl_relaxed(sio->mbox + sio->regs->rx_status);
		sio->last_rx_status = status;
		if (!apple_sio_can_read(sio, status))
			break;

		sio->last_rx_message = apple_sio_read_message(sio);
		apple_sio_dispatch(sio, sio->last_rx_message);
		count++;
	}

	if (count == APPLE_SIO_RX_DRAIN_LIMIT)
		dev_warn_ratelimited(sio->dev, "RX queue drain limit reached\n");

	return IRQ_HANDLED;
}

static int apple_sio_send(struct apple_sio *sio, u64 message)
{
	unsigned long flags;
	u32 status;
	int ret;

	mutex_lock(&sio->tx_lock);
	if (READ_ONCE(sio->stopping)) {
		ret = -ESHUTDOWN;
		goto out_unlock;
	}

	ret = readl_poll_timeout(sio->mbox + sio->regs->tx_status, status,
				 apple_sio_can_write(sio, status), 10,
				 APPLE_SIO_TX_TIMEOUT_US);
	if (ret)
		goto out_unlock;

	spin_lock_irqsave(&sio->tx_hw_lock, flags);
	if (sio->stopping) {
		ret = -ESHUTDOWN;
		goto out_hw_unlock;
	}

	status = readl_relaxed(sio->mbox + sio->regs->tx_status);
	if (!apple_sio_can_write(sio, status)) {
		ret = -EBUSY;
		goto out_hw_unlock;
	}

	dma_wmb();
	sio->last_tx_message = message;
	apple_sio_write_message(sio, message);

out_hw_unlock:
	spin_unlock_irqrestore(&sio->tx_hw_lock, flags);
out_unlock:
	mutex_unlock(&sio->tx_lock);
	return ret;
}

static int apple_sio_send_atomic(struct apple_sio *sio, u64 message)
{
	unsigned long flags;
	u32 status;
	int ret = 0;

	spin_lock_irqsave(&sio->tx_hw_lock, flags);
	if (sio->stopping) {
		ret = -ESHUTDOWN;
		goto out_unlock;
	}

	status = readl_relaxed(sio->mbox + sio->regs->tx_status);
	sio->last_tx_status = status;
	if (!apple_sio_can_write(sio, status)) {
		ret = -EBUSY;
		goto out_unlock;
	}

	dma_wmb();
	sio->last_tx_message = message;
	apple_sio_write_message(sio, message);

out_unlock:
	spin_unlock_irqrestore(&sio->tx_hw_lock, flags);
	return ret;
}

void apple_sio_async_put(struct apple_sio_async *request)
{
	if (refcount_dec_and_test(&request->refs))
		kfree(request);
}
EXPORT_SYMBOL_GPL(apple_sio_async_put);

static void apple_sio_async_finish(struct apple_sio_async *request,
				   int status, u64 response, bool notify)
{
	struct apple_sio *sio = request->sio;

	apple_sio_tag_free(sio, request->endpoint, request->tag);
	request->status = status;
	request->response = response;
	if (notify && request->callback)
		request->callback(request->callback_data, status, response);
	complete_all(&request->done);
	apple_sio_async_put(request);
}

static struct apple_sio_async *
apple_sio_request_async_common(struct apple_sio *sio, u8 endpoint, u8 opcode,
			       u8 parameter, u32 data, u8 expected_opcode,
			       apple_sio_async_callback_t callback,
			       void *callback_data, bool atomic, int fixed_tag)
{
	struct apple_sio_async *request;
	gfp_t gfp = atomic ? GFP_ATOMIC : GFP_KERNEL;
	unsigned long flags;
	u64 message;
	bool finish = false;
	int tag;
	int ret;

	if (!READ_ONCE(sio->running) || READ_ONCE(sio->stopping))
		return ERR_PTR(-ESHUTDOWN);

	request = kzalloc_obj(*request, gfp);
	if (!request)
		return ERR_PTR(-ENOMEM);

	tag = apple_sio_tag_alloc(sio, endpoint, fixed_tag);
	if (tag < 0) {
		kfree(request);
		return ERR_PTR(tag);
	}

	request->sio = sio;
	request->endpoint = endpoint;
	INIT_LIST_HEAD(&request->shutdown_node);
	init_completion(&request->done);
	refcount_set(&request->refs, 2);
	request->callback = callback;
	request->callback_data = callback_data;
	request->key = apple_sio_request_key(endpoint, tag);
	request->tag = tag;
	request->expected_opcode = expected_opcode;
	request->status = -EINPROGRESS;
	request->active = true;

	/* Setup replies submit requests from hard IRQ context. */
	if (atomic) {
		xa_lock_irqsave(&sio->pending, flags);
		ret = __xa_insert(&sio->pending, request->key, request, gfp);
		xa_unlock_irqrestore(&sio->pending, flags);
	} else {
		ret = xa_insert_irq(&sio->pending, request->key, request, gfp);
	}
	if (ret) {
		apple_sio_tag_free(sio, endpoint, tag);
		apple_sio_async_put(request);
		apple_sio_async_put(request);
		return ERR_PTR(ret);
	}

	xa_lock_irqsave(&sio->pending, flags);
	if (sio->stopping &&
	    xa_load(&sio->pending, request->key) == request) {
		__xa_erase(&sio->pending, request->key);
		request->active = false;
		finish = true;
	}
	xa_unlock_irqrestore(&sio->pending, flags);
	if (finish) {
		apple_sio_async_finish(request, -ESHUTDOWN, 0, true);
		return request;
	}

	message = FIELD_PREP(APPLE_SIO_MSG_ENDPOINT, endpoint) |
		  FIELD_PREP(APPLE_SIO_MSG_TAG, tag) |
		  FIELD_PREP(APPLE_SIO_MSG_OPCODE, opcode) |
		  FIELD_PREP(APPLE_SIO_MSG_PARAMETER, parameter) |
		  FIELD_PREP(APPLE_SIO_MSG_DATA, data);

	ret = atomic ? apple_sio_send_atomic(sio, message) :
		       apple_sio_send(sio, message);
	if (ret) {
		xa_lock_irqsave(&sio->pending, flags);
		if (xa_load(&sio->pending, request->key) == request) {
			__xa_erase(&sio->pending, request->key);
			request->active = false;
			finish = true;
		}
		xa_unlock_irqrestore(&sio->pending, flags);
		if (finish)
			apple_sio_async_finish(request, ret, 0, true);
	}

	return request;
}

struct apple_sio_async *
apple_sio_request_async(struct apple_sio *sio, u8 endpoint, u8 opcode,
			u8 parameter, u32 data, u8 expected_opcode,
			apple_sio_async_callback_t callback,
			void *callback_data)
{
	return apple_sio_request_async_common(sio, endpoint, opcode, parameter,
					      data, expected_opcode, callback,
					      callback_data, false, -1);
}
EXPORT_SYMBOL_GPL(apple_sio_request_async);

struct apple_sio_async *
apple_sio_request_async_atomic(struct apple_sio *sio, u8 endpoint, u8 opcode,
			       u8 parameter, u32 data, u8 expected_opcode,
			       apple_sio_async_callback_t callback,
			       void *callback_data)
{
	return apple_sio_request_async_common(sio, endpoint, opcode, parameter,
					      data, expected_opcode, callback,
					      callback_data, true, -1);
}
EXPORT_SYMBOL_GPL(apple_sio_request_async_atomic);

static void apple_sio_setup_done(void *data, int status, u64 response)
{
	struct apple_sio *sio = data;
	u32 cmd = sio->setup_index < sio->num_setup ?
		  sio->setup[sio->setup_index] : APPLE_SIO_SETUP_COMMANDS;

	if (status) {
		if (status == -EIO && sio->optional_regions &&
		    cmd >= 2 && cmd <= 5) {
			dev_dbg(sio->dev,
				"SmartIO optional region cmd %u rejected (%#llx), skipping\n",
				cmd, response);
		} else {
			sio->setup_status = status;
			complete_all(&sio->setup_done);
			return;
		}
	}

	sio->setup_index++;
	if (sio->setup_index == sio->num_setup) {
		sio->setup_status = 0;
		complete_all(&sio->setup_done);
		return;
	}

	apple_sio_submit_setup(sio);
}

static void apple_sio_submit_setup(struct apple_sio *sio)
{
	static const u8 endpoints[APPLE_SIO_SETUP_COMMANDS] = {
		0, 0, 0, 0, 3, 3, 0, 0, 0, 0,
	};
	static const u8 tags[APPLE_SIO_SETUP_COMMANDS] = {
		1, 2, 3, 4, 1, 2, 5, 6, 7, 8,
	};
	static const u8 parameters[APPLE_SIO_SETUP_COMMANDS] = {
		0x0f, 0x10, 0x1a, 0x1b, 0x0d,
		0x0e, 0x01, 0x02, 0x0b, 0x0c,
	};
	struct apple_sio_async *request;
	u32 index;
	u32 value;

	index = sio->setup_index < sio->num_setup ?
		sio->setup[sio->setup_index] : APPLE_SIO_SETUP_COMMANDS;
	switch (index) {
	case 0:
		value = lower_32_bits(sio->ep0_general.dma >> 12);
		break;
	case 1:
		value = SZ_16K;
		break;
	case 2:
		value = lower_32_bits(sio->ep0_spi.dma >> 12);
		break;
	case 3:
		value = SZ_8K;
		break;
	case 4:
		value = lower_32_bits(sio->ep3_aux.dma >> 12);
		break;
	case 5:
		value = SZ_16K;
		break;
	case 6:
		value = lower_32_bits(sio->desc0.dma >> 12);
		break;
	case 7:
		value = APPLE_SIO_DESC0_COUNT;
		break;
	case 8:
		value = lower_32_bits(sio->desc1.dma >> 12);
		break;
	case 9:
		value = APPLE_SIO_DESC1_COUNT;
		break;
	default:
		sio->setup_status = -EINVAL;
		complete_all(&sio->setup_done);
		return;
	}

	request = apple_sio_request_async_common(sio, endpoints[index], 0x03,
						 parameters[index], value, 0x65,
						 apple_sio_setup_done, sio, true,
						 tags[index]);
	if (IS_ERR(request)) {
		sio->setup_status = PTR_ERR(request);
		complete_all(&sio->setup_done);
		return;
	}

	apple_sio_async_put(request);
}

int apple_sio_async_cancel(struct apple_sio_async *request)
{
	struct apple_sio *sio = request->sio;
	unsigned long flags;
	bool cancelled = false;

	xa_lock_irqsave(&sio->pending, flags);
	if (request->active &&
	    xa_load(&sio->pending, request->key) == request) {
		__xa_erase(&sio->pending, request->key);
		request->active = false;
		cancelled = true;
	}
	xa_unlock_irqrestore(&sio->pending, flags);

	if (cancelled) {
		apple_sio_async_finish(request, -ECANCELED, 0, false);
		return 0;
	}

	wait_for_completion(&request->done);
	return -EALREADY;
}
EXPORT_SYMBOL_GPL(apple_sio_async_cancel);

void apple_sio_cancel_endpoint(struct apple_sio *sio, u8 endpoint)
{
	struct apple_sio_async *request;
	LIST_HEAD(cancelled);
	unsigned long index;
	unsigned long flags;

	xa_lock_irqsave(&sio->pending, flags);
	xa_for_each(&sio->pending, index, request) {
		if (request->endpoint != endpoint)
			continue;
		__xa_erase(&sio->pending, index);
		request->active = false;
		list_add_tail(&request->shutdown_node, &cancelled);
	}
	xa_unlock_irqrestore(&sio->pending, flags);

	while (!list_empty(&cancelled)) {
		request = list_first_entry(&cancelled, struct apple_sio_async,
					   shutdown_node);
		list_del_init(&request->shutdown_node);
		apple_sio_async_finish(request, -ECANCELED, 0, true);
	}
}
EXPORT_SYMBOL_GPL(apple_sio_cancel_endpoint);

int apple_sio_request(struct apple_sio *sio, u8 endpoint, u8 opcode,
		      u8 parameter, u32 data, u8 expected_opcode,
		      unsigned long timeout, u64 *response)
{
	struct apple_sio_async *request;
	bool timed_out = false;
	int ret;

	request = apple_sio_request_async(sio, endpoint, opcode, parameter,
					  data, expected_opcode, NULL, NULL);
	if (IS_ERR(request))
		return PTR_ERR(request);

	if (!wait_for_completion_timeout(&request->done, timeout)) {
		if (!apple_sio_async_cancel(request))
			timed_out = true;
	}

	ret = timed_out ? -ETIMEDOUT : request->status;
	if (!ret && response)
		*response = request->response;

	apple_sio_async_put(request);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sio_request);

static void apple_sio_fail_pending(struct apple_sio *sio)
{
	struct apple_sio_async *request;
	LIST_HEAD(shutdown);
	unsigned long index;
	unsigned long flags;

	xa_lock_irqsave(&sio->pending, flags);
	sio->stopping = true;
	xa_for_each(&sio->pending, index, request) {
		__xa_erase(&sio->pending, index);
		request->active = false;
		list_add_tail(&request->shutdown_node, &shutdown);
	}
	xa_unlock_irqrestore(&sio->pending, flags);

	while (!list_empty(&shutdown)) {
		request = list_first_entry(&shutdown, struct apple_sio_async,
					   shutdown_node);
		list_del_init(&request->shutdown_node);
		apple_sio_async_finish(request, -ESHUTDOWN, 0, true);
	}
}

static void apple_sio_stop(struct apple_sio *sio)
{
	u32 control;

	WRITE_ONCE(sio->running, false);
	WRITE_ONCE(sio->stopping, true);

	/* Quiesce the handler before stopping the CPU and freeing its state. */
	if (sio->irq_enabled) {
		disable_irq(sio->irq);
		sio->irq_enabled = false;
	}
	mutex_lock(&sio->tx_lock);
	spin_lock_irq(&sio->tx_hw_lock);
	control = readl(sio->base + sio->regs->cpu_control);
	writel(control & ~APPLE_SIO_CPU_RUN,
	       sio->base + sio->regs->cpu_control);
	readl(sio->base + sio->regs->cpu_control);
	writel(0, sio->base + sio->regs->remap_enable);
	spin_unlock_irq(&sio->tx_hw_lock);
	mutex_unlock(&sio->tx_lock);

	apple_sio_fail_pending(sio);
}

static int apple_sio_start(struct apple_sio *sio, const char *firmware_name)
{
	const struct firmware *firmware;
	dma_addr_t dma;
	void *buffer;
	size_t size;
	u64 counter;
	unsigned long ready_timeout;
	u32 control;
	u32 status;
	int ret;

	control = readl(sio->base + sio->regs->cpu_control);
	if (control & APPLE_SIO_CPU_RUN) {
		/* Left running by the boot chain: reset it through the PMGR. */
		ret = device_reset_optional(sio->dev);
		control = readl(sio->base + sio->regs->cpu_control);
		if (ret || (control & APPLE_SIO_CPU_RUN))
			return dev_err_probe(sio->dev, ret ?: -EBUSY,
					     "SmartIO CPU is already running\n");
	}

	/* No user-helper fallback: a missing image must not stall the boot. */
	ret = request_firmware_direct(&firmware, firmware_name, sio->dev);
	if (ret)
		return dev_err_probe(sio->dev, ret,
				     "failed to load firmware %s\n",
				     firmware_name);

	/* iOS maps the image page-truncated; round up so all of it is mapped. */
	size = ALIGN(firmware->size, SZ_4K);
	buffer = dma_alloc_coherent(sio->dev, size, &dma, GFP_KERNEL);
	if (!buffer) {
		ret = -ENOMEM;
		goto out_release_firmware;
	}

	memset(buffer, 0, size);
	memcpy(buffer, firmware->data, firmware->size);
	dma_wmb();

	sio->firmware_buffer = buffer;
	sio->firmware_dma = dma;
	sio->firmware_size = size;

	if (sio->regs->remap_off_first)
		writel(0, sio->base + sio->regs->remap_enable);
	writel(0, sio->base + sio->regs->remap_iop_lo);
	writel(0, sio->base + sio->regs->remap_iop_hi);
	writel(lower_32_bits(size), sio->base + sio->regs->remap_size_lo);
	writel(upper_32_bits(size), sio->base + sio->regs->remap_size_hi);
	writel(lower_32_bits(dma), sio->base + sio->regs->remap_ap_lo);
	writel(upper_32_bits(dma), sio->base + sio->regs->remap_ap_hi);
	writel(1, sio->base + sio->regs->remap_enable);

	if (!sio->regs->no_mask) {
		/* Mask everything, then unmask inbox-empty and outbox-not-empty. */
		writel(0x1111, sio->mbox + sio->regs->mask_set);
		if (sio->regs->mirror)
			writel(0x1111, sio->base + APPLE_SIO_MASK_SET_MIRROR);
		writel(1, sio->mbox + sio->regs->mask_clear);
		if (sio->regs->mirror)
			writel(1, sio->base + APPLE_SIO_MASK_CLEAR_MIRROR);
		writel(0x1000, sio->mbox + sio->regs->mask_clear);
		if (sio->regs->mirror)
			writel(0x1000, sio->base + APPLE_SIO_MASK_CLEAR_MIRROR);
	}
	status = readl(sio->mbox + sio->regs->rx_status);
	writel(status | APPLE_SIO_MBOX_ENABLE,
	       sio->mbox + sio->regs->rx_status);
	if (sio->regs->enable_tx) {
		status = readl(sio->mbox + sio->regs->tx_status);
		writel(status | APPLE_SIO_MBOX_ENABLE,
		       sio->mbox + sio->regs->tx_status);
	}

	control = readl(sio->base + APPLE_SIO_TIME_CONTROL);
	writel(control & ~BIT(1), sio->base + APPLE_SIO_TIME_CONTROL);
	counter = arch_timer_read_counter();
	writel(lower_32_bits(counter), sio->base + sio->regs->time_lo);
	writel(upper_32_bits(counter), sio->base + sio->regs->time_hi);
	writel(control | BIT(1), sio->base + APPLE_SIO_TIME_CONTROL);

	/* Requested disabled: a stale interrupt must not start region setup. */
	sio->irq_enabled = true;
	enable_irq(sio->irq);
	control = readl(sio->base + sio->regs->cpu_control);
	writel(control | APPLE_SIO_CPU_RUN,
	       sio->base + sio->regs->cpu_control);

	ready_timeout = msecs_to_jiffies(APPLE_SIO_READY_TIMEOUT_MS);
	if (!wait_for_completion_timeout(&sio->ready, ready_timeout)) {
		ret = -ETIMEDOUT;
		goto out_stop;
	}

	WRITE_ONCE(sio->running, true);
	release_firmware(firmware);
	dev_dbg(sio->dev, "SmartIO firmware ready\n");
	return 0;

out_stop:
	apple_sio_stop(sio);
	dma_free_coherent(sio->dev, size, buffer, dma);
	sio->firmware_buffer = NULL;
	dev_err(sio->dev, "SmartIO firmware did not become ready\n");
out_release_firmware:
	release_firmware(firmware);
	return ret;
}

static int apple_sio_alloc_region(struct apple_sio *sio,
				  struct apple_sio_region *region, size_t size)
{
	region->buffer = dmam_alloc_coherent(sio->dev, size, &region->dma,
					     GFP_KERNEL);
	if (!region->buffer)
		return -ENOMEM;

	region->size = size;
	memset(region->buffer, 0, size);
	return 0;
}

static int apple_sio_alloc_shared_regions(struct apple_sio *sio)
{
	int ret;

	ret = apple_sio_alloc_region(sio, &sio->ep0_general, SZ_16K);
	if (ret)
		return ret;

	ret = apple_sio_alloc_region(sio, &sio->ep0_spi, SZ_8K);
	if (ret)
		return ret;

	ret = apple_sio_alloc_region(sio, &sio->ep3_aux, SZ_16K);
	if (ret)
		return ret;

	ret = apple_sio_alloc_region(sio, &sio->desc0,
				     APPLE_SIO_DESC0_SIZE);
	if (ret)
		return ret;

	return apple_sio_alloc_region(sio, &sio->desc1,
				      APPLE_SIO_DESC1_SIZE);
}

static int apple_sio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_sio_dma_pdata dma_pdata = {};
	const struct apple_sio_hw *hw;
	const char *firmware_name;
	unsigned long setup_timeout;
	struct apple_sio *sio;
	int irq;
	int ret;

	hw = device_get_match_data(dev);
	if (!hw)
		return -ENODEV;

	sio = devm_kzalloc(dev, sizeof(*sio), GFP_KERNEL);
	if (!sio)
		return -ENOMEM;

	sio->dev = dev;
	init_completion(&sio->ready);
	init_completion(&sio->setup_done);
	sio->setup_status = -EINPROGRESS;
	mutex_init(&sio->tx_lock);
	spin_lock_init(&sio->tx_hw_lock);
	spin_lock_init(&sio->tag_lock);
	xa_init_flags(&sio->pending, XA_FLAGS_LOCK_IRQ);
	spin_lock_init(&sio->desc0_lock);
	platform_set_drvdata(pdev, sio);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		goto out_destroy_allocators;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0) {
		dev_err_probe(dev, ret, "failed to activate power domain\n");
		goto out_destroy_allocators;
	}

	sio->base = devm_platform_ioremap_resource_byname(pdev, "a7iop");
	if (IS_ERR(sio->base)) {
		ret = PTR_ERR(sio->base);
		goto out_pm_put;
	}
	sio->regs = hw->regs;
	sio->mbox = sio->base + hw->regs->mbox;
	sio->setup = hw->setup ?: apple_sio_setup_all;
	sio->num_setup = hw->setup ? hw->num_setup :
				     ARRAY_SIZE(apple_sio_setup_all);
	sio->optional_regions = hw->optional_regions;

	irq = platform_get_irq(pdev, APPLE_SIO_RX_IRQ_INDEX);
	if (irq < 0) {
		ret = irq;
		goto out_pm_put;
	}

	sio->irq = irq;
	ret = devm_request_irq(dev, irq, apple_sio_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), sio);
	if (ret) {
		ret = dev_err_probe(dev, ret, "failed to request RX interrupt\n");
		goto out_pm_put;
	}
	sio->irq_requested = true;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(64));
	if (ret) {
		ret = dev_err_probe(dev, ret, "failed to set DMA mask\n");
		goto out_pm_put;
	}

	sio->desc0_bitmap = devm_bitmap_zalloc(dev, APPLE_SIO_DESC0_COUNT,
					       GFP_KERNEL);
	if (!sio->desc0_bitmap) {
		ret = -ENOMEM;
		goto out_pm_put;
	}

	ret = apple_sio_alloc_shared_regions(sio);
	if (ret)
		goto out_pm_put;

	ret = of_property_read_string(dev->of_node, "firmware-name",
				      &firmware_name);
	if (ret) {
		ret = dev_err_probe(dev, ret, "missing firmware-name\n");
		goto out_pm_put;
	}

	ret = apple_sio_start(sio, firmware_name);
	if (ret)
		goto out_pm_put;

	setup_timeout = msecs_to_jiffies(APPLE_SIO_REQUEST_TIMEOUT_MS);
	if (!wait_for_completion_timeout(&sio->setup_done, setup_timeout)) {
		ret = -ETIMEDOUT;
		dev_err(dev,
			"SmartIO setup timed out: index=%u irqs=%u unmatched=%u irq=%#x/%#x rx_status=%#x tx_status=%#x rx=%#llx tx=%#llx\n",
			sio->setup_index, sio->irq_count, sio->unmatched_count,
			sio->last_irq_legacy, sio->last_irq,
			sio->last_rx_status, sio->last_tx_status,
			sio->last_rx_message, sio->last_tx_message);
		goto out_stop;
	}
	ret = sio->setup_status;
	if (ret) {
		dev_err_probe(dev, ret, "SmartIO shared-region setup failed\n");
		goto out_stop;
	}

	dma_pdata.sio = sio;
	dma_pdata.ranges = hw->dma_ranges;
	dma_pdata.num_ranges = hw->num_dma_ranges;
	sio->dma_pdev = platform_device_register_data(dev, "apple-sio-dma",
						      PLATFORM_DEVID_AUTO,
						      &dma_pdata,
						      sizeof(dma_pdata));
	if (IS_ERR(sio->dma_pdev)) {
		ret = dev_err_probe(dev, PTR_ERR(sio->dma_pdev),
				    "failed to register DMA child\n");
		sio->dma_pdev = NULL;
		goto out_stop;
	}

	return 0;

out_stop:
	apple_sio_stop(sio);
	dma_free_coherent(dev, sio->firmware_size, sio->firmware_buffer,
			  sio->firmware_dma);
	sio->firmware_buffer = NULL;

out_pm_put:
	if (sio->irq_requested) {
		devm_free_irq(dev, sio->irq, sio);
		sio->irq_requested = false;
	}
	pm_runtime_put_sync(dev);
out_destroy_allocators:
	xa_destroy(&sio->pending);
	return ret;
}

static void apple_sio_remove(struct platform_device *pdev)
{
	struct apple_sio *sio = platform_get_drvdata(pdev);

	platform_device_unregister(sio->dma_pdev);
	apple_sio_stop(sio);
	devm_free_irq(sio->dev, sio->irq, sio);
	sio->irq_requested = false;
	dma_free_coherent(sio->dev, sio->firmware_size,
			  sio->firmware_buffer, sio->firmware_dma);
	pm_runtime_put_sync(sio->dev);
	xa_destroy(&sio->pending);
}

/* SPI0-3, MCA0-4 and UART0-8, transmit and receive (iOS 16.7.10 ADT) */
static const struct apple_sio_dma_range apple_sio_s8000_dma_ranges[] = {
	{ 0x14, 0x1b },
	{ 0x28, 0x31 },
	{ 0x3c, 0x4d },
};

static const struct apple_sio_hw apple_sio_s8000_hw = {
	.regs = &apple_sio_regs_v2,
	.dma_ranges = apple_sio_s8000_dma_ranges,
	.num_dma_ranges = ARRAY_SIZE(apple_sio_s8000_dma_ranges),
};

/*
 * SPI3 touch TX, MCA2 speaker TX, MCA4 headphone TX and RX (the headset
 * microphone) and PDM microphone RX, each described by the J71b ADT, and MCA0
 * TX and RX and MCA1 TX, by the D10's.
 */
static const struct apple_sio_dma_range apple_sio_t8010_dma_ranges[] = {
	{ 0x1a, 0x1a },
	{ 0x28, 0x2a },
	{ 0x2c, 0x2c },
	{ 0x30, 0x31 },
	{ 0x5b, 0x5b },
};

static const struct apple_sio_hw apple_sio_t8010_hw = {
	.regs = &apple_sio_regs_v2,
	.dma_ranges = apple_sio_t8010_dma_ranges,
	.num_dma_ranges = ARRAY_SIZE(apple_sio_t8010_dma_ranges),
};

/*
 * MCA0 (headset codec), MCA1 TX (iPad mini 4 J96/J97 speakers), MCA2
 * (iPhone 6 Plus N56 speaker), and MCA3 (iPad Air 2 J81 speakers), as
 * described by their ADTs.
 */
static const struct apple_sio_dma_range apple_sio_t7000_dma_ranges[] = {
	{ 0x28, 0x2a },
	{ 0x2c, 0x2d },
	{ 0x2e, 0x2f },
};

static const struct apple_sio_hw apple_sio_t7000_hw = {
	.regs = &apple_sio_regs_v1,
	.optional_regions = true,
	.dma_ranges = apple_sio_t7000_dma_ranges,
	.num_dma_ranges = ARRAY_SIZE(apple_sio_t7000_dma_ranges),
};

/*
 * MCA0, the codec's link, as described by the J72 ADT, MCA1 TX, the
 * iPad mini 2's (J85) speaker link, as its ADT describes it, and MCA2 TX,
 * the iPhone 5s's (N51) speaker link
 */
static const struct apple_sio_dma_range apple_sio_s5l8960x_dma_ranges[] = {
	{ 0x28, 0x29 },
	{ 0x2a, 0x2a },
	{ 0x2c, 0x2c },
};

/*
 * The A7 firmware takes the general region and the two descriptor rings
 * only, no SPI or endpoint 3 region (setup commands 0, 1 and 6-9).
 */
static const u8 apple_sio_s5l8960x_setup[] = { 0, 1, 6, 7, 8, 9 };

static const struct apple_sio_hw apple_sio_s5l8960x_hw = {
	.regs = &apple_sio_regs_s5l8960x,
	.setup = apple_sio_s5l8960x_setup,
	.num_setup = ARRAY_SIZE(apple_sio_s5l8960x_setup),
	.dma_ranges = apple_sio_s5l8960x_dma_ranges,
	.num_dma_ranges = ARRAY_SIZE(apple_sio_s5l8960x_dma_ranges),
};

/*
 * The A11's MCA endpoints (ADT dma-channels of the iPhone 8 Plus): clusters
 * 0 to 4, a TX and an RX for each half.
 */
static const struct apple_sio_dma_range apple_sio_t8015_dma_ranges[] = {
	{ 0x28, 0x3b },
};

static const struct apple_sio_hw apple_sio_t8015_hw = {
	.regs = &apple_sio_regs_v4,
	.dma_ranges = apple_sio_t8015_dma_ranges,
	.num_dma_ranges = ARRAY_SIZE(apple_sio_t8015_dma_ranges),
};

/*
 * The A10X's audio endpoints (ADT dma-channels of the iPad Pro 2 boards):
 * MCA2 transmit and receive, MCA4 transmit, PDM receive.
 */
static const struct apple_sio_dma_range apple_sio_t8011_dma_ranges[] = {
	{ 0x2c, 0x2d },
	{ 0x30, 0x30 },
	{ 0x5b, 0x5b },
};

static const struct apple_sio_hw apple_sio_t8011_hw = {
	.regs = &apple_sio_regs_v2,
	.dma_ranges = apple_sio_t8011_dma_ranges,
	.num_dma_ranges = ARRAY_SIZE(apple_sio_t8011_dma_ranges),
};

static const struct of_device_id apple_sio_of_match[] = {
	{ .compatible = "apple,s5l8960x-sio", .data = &apple_sio_s5l8960x_hw },
	{ .compatible = "apple,t7000-sio", .data = &apple_sio_t7000_hw },
	{ .compatible = "apple,s8000-sio", .data = &apple_sio_s8000_hw },
	{ .compatible = "apple,t8010-sio", .data = &apple_sio_t8010_hw },
	{ .compatible = "apple,t8015-sio", .data = &apple_sio_t8015_hw },
	{ .compatible = "apple,t8011-sio", .data = &apple_sio_t8011_hw },
	{}
};
MODULE_DEVICE_TABLE(of, apple_sio_of_match);

static struct platform_driver apple_sio_driver = {
	.driver = {
		.name = "apple-sio",
		.of_match_table = apple_sio_of_match,
		/* Firmware boot waits up to 6 s: never hold up other probes. */
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = apple_sio_probe,
	.remove = apple_sio_remove,
};
module_platform_driver(apple_sio_driver);

MODULE_FIRMWARE("apple/s5l8960x-smartio.bin");
MODULE_FIRMWARE("apple/t7000-smartio.bin");
MODULE_FIRMWARE("apple/s8000-smartio.bin");
MODULE_FIRMWARE("apple/s8001-smartio.bin");
MODULE_FIRMWARE("apple/t8010-smartio.bin");
MODULE_FIRMWARE("apple/t8011-smartio.bin");
MODULE_FIRMWARE("apple/t8015-smartio.bin");
MODULE_DESCRIPTION("Apple S5L8960X/T7000/S8000/T8010/T8011 SmartIO coprocessor driver");
MODULE_LICENSE("Dual MIT/GPL");
