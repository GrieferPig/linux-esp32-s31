// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Driver for SIO coprocessor on t8103 (M1) and other Apple SoCs
 *
 * Copyright (C) The Asahi Linux Contributors
 *
 * This is the SmartIO that runs RTKit in an ASC (A12 and later): the
 * firmware is already resident, the boot loader describes its memory and
 * boot parameters, and DMA requests travel over RTKit endpoint 0x20. The
 * older A7IOP SmartIO of the A7 to A10 is drivers/soc/apple/apple-sio-core.c
 * with drivers/dma/apple-sio-dma.c.
 *
 * T8020 support (firmware mappings, shim power domains, forwarding the
 * client's shim record) based on Project Cascadia's A12 work.
 */

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_dma.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/soc/apple/sio.h>

#include "dmaengine.h"
#include "virt-dma.h"

/*
 * The channel number is the 8-bit endpoint field of the messages. The A12Z's
 * AOP audio channels sit at 0x8c and up (0x8d is AOP_LEAP0_RX, the
 * microphones).
 */
#define NCHANNELS_MAX	0x100

#define REG_CPU_CONTROL	0x44
#define CPU_CONTROL_RUN BIT(4)

#define SIOMSG_DATA	GENMASK_ULL(63, 32)
#define SIOMSG_TYPE	GENMASK_ULL(23, 16)
#define SIOMSG_PARAM	GENMASK_ULL(31, 24)
#define SIOMSG_TAG	GENMASK_ULL(13, 8)
#define SIOMSG_EP	GENMASK_ULL(7, 0)

#define EP_SIO		0x20

#define MSG_START	0x2
#define MSG_SETUP	0x3
#define MSG_CONFIGURE	0x5
#define MSG_ISSUE	0x6
#define MSG_TERMINATE	0x8
#define MSG_ACK		0x65
#define MSG_NACK	0x66
#define MSG_STARTED	0x67
#define MSG_REPORT	0x68

#define SIO_CALL_TIMEOUT_MS	100
#define SIO_START_TIMEOUT_MS	500
#define SIO_TERMINATE_TIMEOUT_MS 500
#define SIO_SHMEM_SIZE		0x1000
#define SIO_NO_DESC_SLOTS	64

/*
 * There are two kinds of 'transaction descriptors' in play here.
 *
 * There's the struct sio_tx, and the struct dma_async_tx_descriptor embedded
 * inside, which jointly represent a transaction to the dmaengine subsystem.
 *
 * Then there are the coprocessor descriptors, which is what the coprocessor
 * knows and understands. These don't seem to have a cyclic regime, so we can't
 * map a cyclic dmaengine transaction on an exact coprocessor counterpart.
 * Instead we continually queue up many coprocessor descriptors to implement
 * a cyclic transaction.
 *
 * The number below is the maximum of how far ahead (how many) coprocessor
 * descriptors we should be queuing up, per channel. Basically it's a made-up
 * number.
 */
#define SIO_MAX_NINFLIGHT	4

struct sio_coproc_desc {
	u32 pad1;
	u32 flag;
	u64 unk;
	u64 iova;
	u64 size;
	u64 pad2;
	u64 pad3;
} __packed;
static_assert(sizeof(struct sio_coproc_desc) == 48);

/*
 * The shim record of a channel: the words of the Apple device tree's
 * "dma-channels" entry after the endpoint number, which iOS forwards
 * unchanged (AppleSmartIODMA::_configureDMA).
 */
struct sio_shmem_chan_config {
	u32 datashape;
	u32 timeout;
	u32 fifo;
	u32 threshold;
	u32 limit;
	u32 reserved;
} __packed;
static_assert(sizeof(struct sio_shmem_chan_config) == 24);

#define SIO_SHMEM_DESC_OFFSET	56
static_assert(SIO_SHMEM_DESC_OFFSET +
	      SIO_NO_DESC_SLOTS * sizeof(struct sio_coproc_desc) <=
	      SIO_SHMEM_SIZE);

struct sio_data;
struct sio_tx;

struct sio_chan {
	unsigned int no;
	struct sio_data *host;
	struct virt_dma_chan vc;
	struct work_struct terminate_wq;

	bool configured;
	struct sio_shmem_chan_config cfg;
	/* The endpoint's record from apple,dma-configs, for clients without one */
	bool has_dt_record;
	struct apple_sio_dma_config dt_record;

	struct sio_tx *current_tx;
};

#define SIO_NTAGS		16

typedef void (*sio_ack_callback)(struct sio_chan *, void *, bool);

struct sio_data {
	void __iomem *base;
	struct dma_device dma;
	struct device *dev;
	struct apple_rtkit *rtk;
	void *shmem;
	struct sio_coproc_desc *shmem_desc_base;
	unsigned long *desc_allocated;
	struct mutex config_lock;	/* serializes the shared config slot */

	struct sio_tagdata {
		DECLARE_BITMAP(allocated, SIO_NTAGS);
		int last_tag;

		struct completion completions[SIO_NTAGS];
		bool atomic[SIO_NTAGS];
		bool acked[SIO_NTAGS];

		sio_ack_callback ack_callback[SIO_NTAGS];
		void *cookie[SIO_NTAGS];
	} tags;

	int nchannels;
	struct sio_chan channels[];
};

struct sio_tx {
	struct virt_dma_desc vd;
	struct completion done;

	bool terminated;
	bool issue_pending;
	bool cyclic;
	size_t period_len;
	size_t total_len;
	int nperiods;
	int ninflight;
	int next;
	int completed;

	struct sio_coproc_desc *siodesc[];
};

static int sio_send_siomsg_atomic(struct sio_data *sio, u64 msg,
				  sio_ack_callback ack_callback,
				  void *cookie);
static int sio_call(struct sio_data *sio, u64 msg);

static struct sio_chan *to_sio_chan(struct dma_chan *chan)
{
	return container_of(chan, struct sio_chan, vc.chan);
}

static struct sio_tx *to_sio_tx(struct dma_async_tx_descriptor *tx)
{
	return container_of(tx, struct sio_tx, vd.tx);
}

static int sio_alloc_tag(struct sio_data *sio)
{
	struct sio_tagdata *tags = &sio->tags;
	int tag, i;

	/*
	 * Because tag number 0 is special, the usable tag range
	 * is 1...(SIO_NTAGS - 1). So, to pick the next usable tag,
	 * we do modulo (SIO_NTAGS - 1) *then* plus one.
	 */

#define SIO_USABLE_TAGS (SIO_NTAGS - 1)
	tag = (READ_ONCE(tags->last_tag) % SIO_USABLE_TAGS) + 1;

	for (i = 0; i < SIO_USABLE_TAGS; i++) {
		if (!test_and_set_bit(tag, tags->allocated))
			break;

		tag = (tag % SIO_USABLE_TAGS) + 1;
	}

	WRITE_ONCE(tags->last_tag, tag);

	if (i < SIO_USABLE_TAGS)
		return tag;
	else
		return -EBUSY;
#undef SIO_USABLE_TAGS
}

static void sio_free_tag(struct sio_data *sio, int tag)
{
	struct sio_tagdata *tags = &sio->tags;

	if (WARN_ON(tag >= SIO_NTAGS))
		return;

	tags->atomic[tag] = false;
	tags->ack_callback[tag] = NULL;

	WARN_ON(!test_and_clear_bit(tag, tags->allocated));
}

static void sio_set_tag_atomic(struct sio_data *sio, int tag,
			       sio_ack_callback ack_callback,
			       void *cookie)
{
	struct sio_tagdata *tags = &sio->tags;

	tags->atomic[tag] = true;
	tags->ack_callback[tag] = ack_callback;
	tags->cookie[tag] = cookie;
}

static struct sio_coproc_desc *sio_alloc_desc(struct sio_data *sio)
{
	int i;

	for (i = 0; i < SIO_NO_DESC_SLOTS; i++)
		if (!test_and_set_bit(i, sio->desc_allocated))
			return sio->shmem_desc_base + i;

	return NULL;
}

static void sio_free_desc(struct sio_data *sio, struct sio_coproc_desc *desc)
{
	clear_bit(desc - sio->shmem_desc_base, sio->desc_allocated);
}

static int sio_coproc_desc_slot(struct sio_data *sio, struct sio_coproc_desc *desc)
{
	return (desc - sio->shmem_desc_base) * 4;
}

static enum dma_transfer_direction sio_chan_direction(int channo)
{
	/* Channel directions are fixed based on channel number */
	return (channo & 1) ? DMA_DEV_TO_MEM : DMA_MEM_TO_DEV;
}

static void sio_tx_free(struct virt_dma_desc *vd)
{
	struct sio_data *sio = to_sio_chan(vd->tx.chan)->host;
	struct sio_tx *siotx = to_sio_tx(&vd->tx);
	int i;

	for (i = 0; i < siotx->nperiods; i++)
		if (siotx->siodesc[i])
			sio_free_desc(sio, siotx->siodesc[i]);
	kfree(siotx);
}

static struct dma_async_tx_descriptor *sio_prep_dma_cyclic(
		struct dma_chan *chan, dma_addr_t buf_addr, size_t buf_len,
		size_t period_len, enum dma_transfer_direction direction,
		unsigned long flags)
{
	struct sio_chan *siochan = to_sio_chan(chan);
	struct sio_tx *siotx = NULL;
	int i, nperiods = buf_len / period_len;

	if (direction != sio_chan_direction(siochan->no) || !nperiods)
		return NULL;

	siotx = kzalloc(struct_size(siotx, siodesc, nperiods), GFP_NOWAIT);
	if (!siotx)
		return NULL;

	init_completion(&siotx->done);
	siotx->period_len = period_len;
	siotx->total_len = buf_len;
	siotx->nperiods = nperiods;
	siotx->cyclic = true;

	for (i = 0; i < nperiods; i++) {
		struct sio_coproc_desc *d;

		d = sio_alloc_desc(siochan->host);
		if (!d) {
			siotx->vd.tx.chan = &siochan->vc.chan;
			sio_tx_free(&siotx->vd);
			return NULL;
		}

		siotx->siodesc[i] = d;
		d->flag = 1; /* not sure what's up with this */
		d->iova = buf_addr + period_len * i;
		d->size = period_len;
	}
	dma_wmb();

	return vchan_tx_prep(&siochan->vc, &siotx->vd, flags);
}

static struct dma_async_tx_descriptor *sio_prep_slave_sg(
		struct dma_chan *chan, struct scatterlist *sgl,
		unsigned int sg_len, enum dma_transfer_direction direction,
		unsigned long flags, void *context)
{
	struct sio_chan *siochan = to_sio_chan(chan);
	struct sio_tx *siotx;
	struct scatterlist *sg;
	unsigned int i;

	if (!sg_len || direction != sio_chan_direction(siochan->no))
		return NULL;

	siotx = kzalloc(struct_size(siotx, siodesc, sg_len), GFP_NOWAIT);
	if (!siotx)
		return NULL;

	init_completion(&siotx->done);
	siotx->nperiods = sg_len;

	for_each_sg(sgl, sg, sg_len, i) {
		struct sio_coproc_desc *d = sio_alloc_desc(siochan->host);

		if (!d) {
			siotx->vd.tx.chan = &siochan->vc.chan;
			sio_tx_free(&siotx->vd);
			return NULL;
		}

		siotx->siodesc[i] = d;
		d->flag = 1;
		d->iova = sg_dma_address(sg);
		d->size = sg_dma_len(sg);
		siotx->total_len += d->size;
	}
	dma_wmb();

	return vchan_tx_prep(&siochan->vc, &siotx->vd, flags);
}

static enum dma_status sio_tx_status(struct dma_chan *chan, dma_cookie_t cookie,
				     struct dma_tx_state *txstate)
{
	struct sio_chan *siochan = to_sio_chan(chan);
	struct virt_dma_desc *vd;
	struct sio_tx *siotx;
	enum dma_status ret;
	unsigned long flags;
	int periods_residue;
	size_t residue = 0;

	ret = dma_cookie_status(chan, cookie, txstate);
	if (ret == DMA_COMPLETE || !txstate)
		return ret;

	spin_lock_irqsave(&siochan->vc.lock, flags);
	siotx = siochan->current_tx;

	if (siotx && siotx->vd.tx.cookie == cookie) {
		if (siotx->cyclic) {
			periods_residue = siotx->next - siotx->ninflight;
			while (periods_residue < 0)
				periods_residue += siotx->nperiods;
			residue = (siotx->nperiods - periods_residue) *
				  siotx->period_len;
		} else {
			residue = siotx->total_len;
		}
	} else {
		vd = vchan_find_desc(&siochan->vc, cookie);
		if (vd)
			residue = to_sio_tx(&vd->tx)->total_len;
	}
	spin_unlock_irqrestore(&siochan->vc.lock, flags);
	dma_set_residue(txstate, residue);

	return DMA_IN_PROGRESS;
}

static bool sio_fill_in_locked(struct sio_chan *siochan);
static void sio_update_current_tx_locked(struct sio_chan *siochan);

static void sio_finish_finite_locked(struct sio_chan *siochan)
{
	struct sio_tx *tx = siochan->current_tx;

	if (!tx || tx->cyclic || tx->issue_pending || tx->ninflight)
		return;
	if (tx->terminated) {
		complete(&tx->done);
		return;
	}
	if (tx->completed < tx->nperiods)
		return;
	tx->vd.tx_result.result = DMA_TRANS_NOERROR;
	tx->vd.tx_result.residue = 0;
	siochan->current_tx = NULL;
	vchan_cookie_complete(&tx->vd);
	sio_update_current_tx_locked(siochan);
}

static void sio_handle_issue_ack(struct sio_chan *siochan, void *cookie, bool ok)
{
	dma_cookie_t tx_cookie = (unsigned long)cookie;
	unsigned long flags;
	struct sio_tx *tx;

	spin_lock_irqsave(&siochan->vc.lock, flags);
	tx = siochan->current_tx;
	if (!tx || tx_cookie != tx->vd.tx.cookie)
		goto out;

	tx->issue_pending = false;
	if (!ok) {
		if (tx->ninflight)
			tx->ninflight--;
		dev_err(siochan->host->dev, "issue rejected on chan %u\n",
			siochan->no);
	} else if (!tx->terminated) {
		sio_fill_in_locked(siochan);
	}
	if (tx->cyclic && tx->terminated && !tx->ninflight)
		complete(&tx->done);
	sio_finish_finite_locked(siochan);

out:
	spin_unlock_irqrestore(&siochan->vc.lock, flags);
}

/*
 * Issue the next coprocessor descriptor. Issues are serialized: the next one
 * goes out only once the firmware acked the previous one.
 */
static bool sio_fill_in_locked(struct sio_chan *siochan)
{
	struct sio_data *sio = siochan->host;
	struct sio_tx *tx = siochan->current_tx;
	struct sio_coproc_desc *d;
	int ret;

	if (tx->issue_pending || tx->ninflight >= SIO_MAX_NINFLIGHT ||
	    tx->terminated || (!tx->cyclic && tx->next >= tx->nperiods))
		return false;

	d = tx->siodesc[tx->next];
	static_assert(sizeof(dma_cookie_t) <= sizeof(void *));
	ret = sio_send_siomsg_atomic(sio, FIELD_PREP(SIOMSG_EP, siochan->no) |
				     FIELD_PREP(SIOMSG_TYPE, MSG_ISSUE) |
				     FIELD_PREP(SIOMSG_DATA, sio_coproc_desc_slot(sio, d)),
				     sio_handle_issue_ack,
				     (void *)(uintptr_t)tx->vd.tx.cookie);
	if (ret < 0) {
		dev_err_ratelimited(sio->dev, "can't issue on chan %d ninflight %d: %d\n",
				    siochan->no, tx->ninflight, ret);
		return false;
	}
	tx->issue_pending = true;
	tx->ninflight++;
	tx->next = tx->cyclic ? (tx->next + 1) % tx->nperiods : tx->next + 1;
	return true;
}

static void sio_update_current_tx_locked(struct sio_chan *siochan)
{
	struct virt_dma_desc *vd = vchan_next_desc(&siochan->vc);

	if (vd && !siochan->current_tx) {
		list_del(&vd->node);
		siochan->current_tx = to_sio_tx(&vd->tx);
		sio_fill_in_locked(siochan);
	}
}

static void sio_issue_pending(struct dma_chan *chan)
{
	struct sio_chan *siochan = to_sio_chan(chan);
	unsigned long flags;

	spin_lock_irqsave(&siochan->vc.lock, flags);
	vchan_issue_pending(&siochan->vc);
	sio_update_current_tx_locked(siochan);
	spin_unlock_irqrestore(&siochan->vc.lock, flags);
}

static int sio_terminate_all(struct dma_chan *chan)
{
	struct sio_chan *siochan = to_sio_chan(chan);
	unsigned long flags;
	LIST_HEAD(to_free);

	spin_lock_irqsave(&siochan->vc.lock, flags);
	if (siochan->current_tx && !siochan->current_tx->terminated) {
		siochan->current_tx->terminated = true;
		if (!siochan->current_tx->ninflight &&
		    !siochan->current_tx->issue_pending)
			complete(&siochan->current_tx->done);
		schedule_work(&siochan->terminate_wq);
	}
	vchan_get_all_descriptors(&siochan->vc, &to_free);
	spin_unlock_irqrestore(&siochan->vc.lock, flags);

	vchan_dma_desc_free_list(&siochan->vc, &to_free);

	return 0;
}

static void sio_terminate_work(struct work_struct *wq)
{
	struct sio_chan *siochan = container_of(wq, struct sio_chan, terminate_wq);
	struct sio_tx *tx;
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&siochan->vc.lock, flags);
	tx = siochan->current_tx;
	spin_unlock_irqrestore(&siochan->vc.lock, flags);

	if (WARN_ON(!tx))
		return;

	ret = sio_call(siochan->host, FIELD_PREP(SIOMSG_EP, siochan->no) |
				      FIELD_PREP(SIOMSG_TYPE, MSG_TERMINATE));
	if (ret < 0)
		dev_err(siochan->host->dev, "terminate call on chan %d failed: %d\n",
			siochan->no, ret);

	/*
	 * The firmware still owns the descriptors (and the buffers they point
	 * to) until it reported them; never free them before that.
	 */
	ret = wait_for_completion_timeout(&tx->done,
					  msecs_to_jiffies(SIO_TERMINATE_TIMEOUT_MS));
	if (!ret) {
		dev_err(siochan->host->dev,
			"terminate on chan %d timed out, leaking its descriptors\n",
			siochan->no);
		return;
	}

	tasklet_kill(&siochan->vc.task);

	spin_lock_irqsave(&siochan->vc.lock, flags);
	WARN_ON(siochan->current_tx != tx);
	dma_cookie_complete(&tx->vd.tx);
	siochan->current_tx = NULL;
	sio_update_current_tx_locked(siochan);
	spin_unlock_irqrestore(&siochan->vc.lock, flags);

	sio_tx_free(&tx->vd);
}

static void sio_synchronize(struct dma_chan *chan)
{
	struct sio_chan *siochan = to_sio_chan(chan);

	flush_work(&siochan->terminate_wq);
}

static void sio_free_chan_resources(struct dma_chan *chan)
{
	struct sio_chan *siochan = to_sio_chan(chan);

	sio_terminate_all(chan);
	sio_synchronize(chan);
	vchan_free_chan_resources(&siochan->vc);
	siochan->configured = false;
}

static struct dma_chan *sio_dma_of_xlate(struct of_phandle_args *dma_spec,
					 struct of_dma *ofdma)
{
	struct sio_data *sio = (struct sio_data *)ofdma->of_dma_data;
	unsigned int index = dma_spec->args[0];

	if (dma_spec->args_count != 1 || index >= sio->nchannels)
		return ERR_PTR(-EINVAL);

	return dma_get_slave_channel(&sio->channels[index].vc.chan);
}

static void sio_rtk_crashed(void *cookie, const void *crashlog, size_t crashlog_size)
{
	struct sio_data *sio = cookie;

	dev_err(sio->dev, "SIO down (crashed)");
}

static void sio_process_report(struct sio_chan *siochan)
{
	unsigned long flags;
	struct sio_tx *tx;

	spin_lock_irqsave(&siochan->vc.lock, flags);
	tx = siochan->current_tx;
	if (!tx || !tx->ninflight)
		goto out;

	tx->ninflight--;
	tx->completed++;
	if (tx->terminated) {
		if (!tx->ninflight && !tx->issue_pending)
			complete(&tx->done);
	} else if (tx->cyclic) {
		vchan_cyclic_callback(&tx->vd);
		sio_fill_in_locked(siochan);
	} else {
		sio_fill_in_locked(siochan);
		sio_finish_finite_locked(siochan);
	}
out:
	spin_unlock_irqrestore(&siochan->vc.lock, flags);
}

static void sio_recv_msg(void *cookie, u8 ep, u64 msg)
{
	struct sio_data *sio = cookie;
	struct sio_tagdata *tags = &sio->tags;
	u32 data;
	u8 type, tag, sioep;

	if (ep != EP_SIO)
		goto unknown;

	data  = FIELD_GET(SIOMSG_DATA, msg);
	type  = FIELD_GET(SIOMSG_TYPE, msg);
	tag   = FIELD_GET(SIOMSG_TAG, msg);
	sioep = FIELD_GET(SIOMSG_EP, msg);

	switch (type) {
	case MSG_STARTED:
		dev_info(sio->dev, "SIO protocol v%u\n", data);
		type = MSG_ACK; /* Pretend this is an ACK */
		fallthrough;
	case MSG_ACK:
	case MSG_NACK:
		if (WARN_ON(tag >= SIO_NTAGS))
			break;

		if (tags->atomic[tag]) {
			sio_ack_callback callback = tags->ack_callback[tag];

			if (callback && !WARN_ON(sioep >= sio->nchannels))
				callback(&sio->channels[sioep],
					 tags->cookie[tag], type == MSG_ACK);
			if (type == MSG_NACK)
				dev_err(sio->dev, "got a NACK on channel %d\n", sioep);
			sio_free_tag(sio, tag);
		} else {
			tags->acked[tag] = (type == MSG_ACK);
			complete(&tags->completions[tag]);
		}
		break;

	case MSG_REPORT:
		if (WARN_ON(sioep >= sio->nchannels))
			break;

		sio_process_report(&sio->channels[sioep]);
		break;

	default:
		goto unknown;
	}
	return;

unknown:
	dev_warn(sio->dev, "received unknown message: ep %x data %016llx\n",
		 ep, msg);
}

static int _sio_send_siomsg(struct sio_data *sio, u64 msg, bool atomic,
			    sio_ack_callback ack_callback, void *cookie)
{
	int tag, ret;

	tag = sio_alloc_tag(sio);
	if (tag < 0)
		return tag;

	if (atomic)
		sio_set_tag_atomic(sio, tag, ack_callback, cookie);
	else
		reinit_completion(&sio->tags.completions[tag]);

	msg &= ~SIOMSG_TAG;
	msg |= FIELD_PREP(SIOMSG_TAG, tag);
	ret = apple_rtkit_send_message(sio->rtk, EP_SIO, msg, NULL,
				       atomic);
	if (ret < 0) {
		sio_free_tag(sio, tag);
		return ret;
	}

	return tag;
}

static int sio_send_siomsg(struct sio_data *sio, u64 msg)
{
	return _sio_send_siomsg(sio, msg, false, NULL, NULL);
}

static int sio_send_siomsg_atomic(struct sio_data *sio, u64 msg,
				  sio_ack_callback ack_callback,
				  void *cookie)
{
	return _sio_send_siomsg(sio, msg, true, ack_callback, cookie);
}

/* Returns 1 on an ACK, 0 on a NACK, or a negative error. */
static int sio_call(struct sio_data *sio, u64 msg)
{
	bool start = FIELD_GET(SIOMSG_TYPE, msg) == MSG_START;
	int tag, ret;

	tag = sio_send_siomsg(sio, msg);
	if (tag < 0)
		return tag;

	ret = wait_for_completion_timeout(&sio->tags.completions[tag],
					  msecs_to_jiffies(start ?
						SIO_START_TIMEOUT_MS :
						SIO_CALL_TIMEOUT_MS));
	if (!ret) {
		dev_warn(sio->dev, "call %8llx timed out\n", msg);
		sio_free_tag(sio, tag);
		return -ETIME;
	}

	ret = sio->tags.acked[tag];
	sio_free_tag(sio, tag);

	return ret;
}

static const struct apple_rtkit_ops sio_rtkit_ops = {
	.crashed = sio_rtk_crashed,
	.recv_message = sio_recv_msg,
};

/* AppleSmartIODMA::validFIFODepth */
static u32 sio_valid_depth(const struct apple_sio_dma_config *cfg, u32 req,
			   enum dma_transfer_direction dir)
{
	u32 lo;

	if (dir == DMA_DEV_TO_MEM)
		return req ? min(req, cfg->trigger) : 1;

	lo = min(cfg->trigger, cfg->fifo - cfg->trigger) + 4;
	return req < lo ? lo : min(req, cfg->fifo);
}

static void sio_device_caps(struct dma_chan *chan, struct dma_slave_caps *caps)
{
	struct sio_chan *ch = to_sio_chan(chan);

	/* This shim sends the first DT record regardless of transfer width. */
	if (sio_chan_direction(ch->no) == DMA_DEV_TO_MEM &&
	    ch->has_dt_record && ch->dt_record.xfer == APPLE_SIO_MCA_16)
		caps->src_addr_widths = BIT(DMA_SLAVE_BUSWIDTH_2_BYTES);
}

static int sio_device_config(struct dma_chan *chan,
			     struct dma_slave_config *config)
{
	struct sio_chan *siochan = to_sio_chan(chan);
	struct sio_data *sio = siochan->host;
	enum dma_transfer_direction dir = sio_chan_direction(siochan->no);
	bool is_tx = dir == DMA_MEM_TO_DEV;
	struct sio_shmem_chan_config *cfg_shmem = sio->shmem;
	struct sio_shmem_chan_config cfg = {};
	const void *record = config->peripheral_config;
	size_t record_size = config->peripheral_size;
	unsigned long flags;
	bool busy;
	int ret;

	if (!record && siochan->has_dt_record) {
		record = &siochan->dt_record;
		record_size = sizeof(siochan->dt_record);
	}

	if (record) {
		/*
		 * The client's shim record, from the endpoint's entry in the
		 * Apple device tree (for example MCA transmit {0x21, 0, 384,
		 * 204}). Forward it whole as iOS does: the transfer word
		 * carries shim bits a bus width alone cannot express.
		 */
		struct apple_sio_dma_config rec;
		u32 burst;

		if (record_size != sizeof(rec))
			return -EINVAL;
		memcpy(&rec, record, sizeof(rec));
		if (rec.fifo <= rec.trigger)
			return -EINVAL;
		if (!rec.limit) {
			burst = is_tx ? config->dst_maxburst * config->dst_addr_width :
					config->src_maxburst * config->src_addr_width;
			rec.limit = burst;
		}

		cfg.datashape = rec.xfer;
		cfg.timeout = rec.timeout;
		cfg.fifo = rec.fifo;
		cfg.threshold = rec.trigger;
		cfg.limit = sio_valid_depth(&rec, rec.limit, dir);
		cfg.reserved = rec.word5;
	} else {
		switch (is_tx ? config->dst_addr_width : config->src_addr_width) {
		case DMA_SLAVE_BUSWIDTH_1_BYTE:
			cfg.datashape = 0;
			break;
		case DMA_SLAVE_BUSWIDTH_2_BYTES:
			cfg.datashape = 1;
			break;
		case DMA_SLAVE_BUSWIDTH_4_BYTES:
			cfg.datashape = 2;
			break;
		default:
			return -EINVAL;
		}

		cfg.timeout = 0;
		cfg.fifo = 0x800;
		cfg.limit = 0x800;
		cfg.threshold = 0x800;
	}

	/*
	 * Dmaengine prescribes we ought to apply the new configuration only
	 * to newly-queued descriptors. These channels are tied to fixed
	 * peripherals whose clients configure them before starting a
	 * transfer, so apply it right away, but refuse to change the
	 * configuration under a running transfer.
	 */
	spin_lock_irqsave(&siochan->vc.lock, flags);
	busy = siochan->current_tx;
	spin_unlock_irqrestore(&siochan->vc.lock, flags);

	if (siochan->configured && !memcmp(&siochan->cfg, &cfg, sizeof(cfg)))
		return 0;
	if (busy)
		return -EBUSY;

	mutex_lock(&sio->config_lock);
	*cfg_shmem = cfg;
	dma_wmb();

	ret = sio_call(sio, FIELD_PREP(SIOMSG_TYPE, MSG_CONFIGURE) |
			    FIELD_PREP(SIOMSG_EP, siochan->no));
	mutex_unlock(&sio->config_lock);

	if (ret == 1)
		ret = 0;
	else if (ret == 0)
		ret = -EINVAL;

	dev_dbg(sio->dev,
		"chan %#x: xfer %#x timeout %u fifo %u trigger %u limit %u: %d\n",
		siochan->no, cfg.datashape, cfg.timeout, cfg.fifo,
		cfg.threshold, cfg.limit, ret);

	if (ret == 0) {
		siochan->configured = true;
		siochan->cfg = cfg;
	}

	return ret;
}

static int sio_alloc_shmem(struct sio_data *sio)
{
	dma_addr_t iova;
	int err;

	sio->shmem = dmam_alloc_coherent(sio->dev, SIO_SHMEM_SIZE,
					 &iova, GFP_KERNEL);
	if (!sio->shmem)
		return -ENOMEM;

	sio->shmem_desc_base = (struct sio_coproc_desc *)
			       (sio->shmem + SIO_SHMEM_DESC_OFFSET);
	sio->desc_allocated = devm_bitmap_zalloc(sio->dev, SIO_NO_DESC_SLOTS,
						 GFP_KERNEL);
	if (!sio->desc_allocated)
		return -ENOMEM;

	err = sio_call(sio, FIELD_PREP(SIOMSG_TYPE, MSG_SETUP) |
			    FIELD_PREP(SIOMSG_PARAM, 1) |
			    FIELD_PREP(SIOMSG_DATA, iova >> 12));
	if (err != 1)
		return err ? err : -EINVAL;

	err = sio_call(sio, FIELD_PREP(SIOMSG_TYPE, MSG_SETUP) |
			    FIELD_PREP(SIOMSG_PARAM, 2) |
			    FIELD_PREP(SIOMSG_DATA, SIO_SHMEM_SIZE));
	if (err != 1)
		return err ? err : -EINVAL;

	return 0;
}

static int sio_send_dt_params(struct sio_data *sio)
{
	struct device_node *np = sio->dev->of_node;
	const char *propname = "apple,sio-firmware-params";
	int nparams, err, i;

	nparams = of_property_count_u32_elems(np, propname);
	if (nparams < 0) {
		err = nparams;
		goto badprop;
	}

	for (i = 0; i < nparams / 2; i++) {
		u32 key, val;

		err = of_property_read_u32_index(np, propname, 2 * i, &key);
		if (err)
			goto badprop;
		err = of_property_read_u32_index(np, propname, 2 * i + 1, &val);
		if (err)
			goto badprop;

		err = sio_call(sio, FIELD_PREP(SIOMSG_TYPE, MSG_SETUP) |
				    FIELD_PREP(SIOMSG_PARAM, key & 0xff) |
				    FIELD_PREP(SIOMSG_EP, key >> 8) |
				    FIELD_PREP(SIOMSG_DATA, val));
		if (err < 1) {
			if (err == 0)
				err = -ENXIO;
			return dev_err_probe(sio->dev, err, "sending SIO parameter %#x value %#x\n",
					     key, val);
		}
	}

	return 0;

badprop:
	return dev_err_probe(sio->dev, err, "failed to read '%s'\n", propname);
}

struct sio_fw_mapping {
	struct iommu_domain *domain;
	unsigned long iova;
	size_t size;
};

static void sio_unmap_firmware(void *data)
{
	struct sio_fw_mapping *m = data;

	iommu_unmap(m->domain, m->iova, m->size);
}

/*
 * The boot loader describes the firmware's own memory (its image and the
 * data blobs behind apple,sio-firmware-params) as memory-region entries with
 * iommu-addresses: <device-phandle, u64 iova, u64 size> per mapping. Linux
 * only reserves non-identity mappings in the IOVA space; map them here, at
 * the addresses the firmware expects, before it starts.
 */
static int sio_map_one_region(struct device *dev, struct iommu_domain *domain,
			      struct device_node *np)
{
	struct sio_fw_mapping *m;
	struct resource phys;
	const __be32 *maps;
	int len, ret, n;

	ret = of_address_to_resource(np, 0, &phys);
	if (ret)
		return ret;

	maps = of_get_property(np, "iommu-addresses", &len);
	if (!maps)
		return 0;

	for (n = len / sizeof(*maps); n >= 5; n -= 5, maps += 5) {
		u64 iova, size;

		if (be32_to_cpup(maps) != dev->of_node->phandle)
			continue;
		iova = of_read_number(maps + 1, 2);
		size = of_read_number(maps + 3, 2);

		if (!size || size != resource_size(&phys) ||
		    !IS_ALIGNED(iova | phys.start | size, SZ_16K) ||
		    iova + size < iova)
			return dev_err_probe(dev, -EINVAL,
					     "bad firmware mapping %pOF\n", np);

		/* An identity mapping is set up by the IOMMU core already. */
		if (iommu_iova_to_phys(domain, iova) == phys.start)
			continue;

		m = devm_kzalloc(dev, sizeof(*m), GFP_KERNEL);
		if (!m)
			return -ENOMEM;
		ret = iommu_map(domain, iova, phys.start, size,
				IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
		if (ret)
			return dev_err_probe(dev, ret,
					     "mapping %pOF at %#llx\n", np, iova);
		*m = (struct sio_fw_mapping){ domain, iova, size };
		ret = devm_add_action_or_reset(dev, sio_unmap_firmware, m);
		if (ret)
			return ret;
		dev_dbg(dev, "firmware map %pa -> %#llx size %#llx\n",
			&phys.start, iova, size);
	}

	return 0;
}

static int sio_map_firmware(struct device *dev)
{
	struct iommu_domain *domain;
	struct of_phandle_iterator it;
	int ret;

	if (!of_property_present(dev->of_node, "memory-region"))
		return 0;

	domain = iommu_get_domain_for_dev(dev);
	if (!domain || !(domain->type & __IOMMU_DOMAIN_PAGING))
		return dev_err_probe(dev, -ENODEV,
				     "firmware mappings need a translating IOMMU\n");

	of_for_each_phandle(&it, ret, dev->of_node, "memory-region", NULL, 0) {
		ret = sio_map_one_region(dev, domain, it.node);
		if (ret) {
			of_node_put(it.node);
			return ret;
		}
	}

	return 0;
}

/*
 * The firmware looks at every mapped DMA shim when it handles an interrupt,
 * not only at the one that raised it, so the shims' power domains (listed
 * after the coprocessor's own) must be up before it starts and stay up
 * while it runs. With more than one domain, attach them all and link them
 * to this device's runtime PM state.
 */
static int sio_attach_power_domains(struct device *dev)
{
	struct dev_pm_domain_attach_data pd_data = {
		.pd_flags = PD_FLAG_DEV_LINK_ON,
	};
	struct dev_pm_domain_list *list;
	int ret;

	if (of_count_phandle_with_args(dev->of_node, "power-domains",
				       "#power-domain-cells") <= 1)
		return 0;

	ret = devm_pm_domain_attach_list(dev, &pd_data, &list);
	if (ret < 0)
		return dev_err_probe(dev, ret, "attaching power domains\n");

	return 0;
}

static void sio_rpm_put(void *data)
{
	pm_runtime_put_noidle(data);
}

/*
 * The endpoints' shim records as the Apple device tree gives them to iOS, one
 * <endpoint xfer timeout fifo trigger word5 word6 word7> entry each (a
 * client's dma-channels): the record a client without its own gets. The
 * first entry for an endpoint counts.
 */
static int sio_parse_dma_configs(struct sio_data *sio)
{
	struct device_node *np = sio->dev->of_node;
	int n, i;

	n = of_property_count_u32_elems(np, "apple,dma-configs");
	if (n == -EINVAL)
		return 0;
	if (n < 0 || n % 8)
		return dev_err_probe(sio->dev, -EINVAL, "bad apple,dma-configs\n");

	for (i = 0; i < n; i += 8) {
		u32 w[8];
		struct sio_chan *ch;

		of_property_read_u32_index(np, "apple,dma-configs", i, &w[0]);
		if (w[0] >= sio->nchannels)
			return dev_err_probe(sio->dev, -EINVAL, "apple,dma-configs: endpoint %#x\n",
					     w[0]);
		ch = &sio->channels[w[0]];
		if (ch->has_dt_record)
			continue;
		for (int k = 1; k < 8; k++)
			of_property_read_u32_index(np, "apple,dma-configs", i + k, &w[k]);
		ch->dt_record = (struct apple_sio_dma_config){
			.xfer = w[1], .timeout = w[2], .fifo = w[3], .trigger = w[4],
			.word5 = w[5], .word7 = w[6],
		};
		ch->has_dt_record = true;
	}
	return 0;
}

static int sio_probe(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct sio_data *sio;
	struct dma_device *dma;
	u32 nchannels;
	int err, i;

	err = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(42));
	if (err)
		return dev_err_probe(&pdev->dev, err, "Failed to set DMA mask\n");

	err = of_property_read_u32(np, "dma-channels", &nchannels);
	if (err || nchannels > NCHANNELS_MAX)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "missing or invalid dma-channels property\n");

	sio = devm_kzalloc(&pdev->dev, struct_size(sio, channels, nchannels), GFP_KERNEL);
	if (!sio)
		return -ENOMEM;

	platform_set_drvdata(pdev, sio);
	sio->dev = &pdev->dev;
	sio->nchannels = nchannels;
	err = devm_mutex_init(&pdev->dev, &sio->config_lock);
	if (err)
		return err;

	sio->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(sio->base))
		return PTR_ERR(sio->base);

	err = sio_attach_power_domains(&pdev->dev);
	if (err)
		return err;

	/*
	 * There is no coprocessor sleep support yet: keep the device (and with
	 * it the power domains the firmware runs in) active while bound.
	 */
	err = devm_pm_runtime_set_active_enabled(&pdev->dev);
	if (err)
		return dev_err_probe(&pdev->dev, err, "enabling runtime PM\n");
	err = pm_runtime_resume_and_get(&pdev->dev);
	if (err < 0)
		return dev_err_probe(&pdev->dev, err, "powering up\n");
	err = devm_add_action_or_reset(&pdev->dev, sio_rpm_put, &pdev->dev);
	if (err)
		return err;

	sio->rtk = devm_apple_rtkit_init(&pdev->dev, sio, NULL, 0, &sio_rtkit_ops);
	if (IS_ERR(sio->rtk))
		return dev_err_probe(&pdev->dev, PTR_ERR(sio->rtk),
				     "couldn't initialize rtkit\n");
	for (i = 1; i < SIO_NTAGS; i++)
		init_completion(&sio->tags.completions[i]);

	dma = &sio->dma;
	dma_cap_set(DMA_PRIVATE, dma->cap_mask);
	dma_cap_set(DMA_CYCLIC, dma->cap_mask);
	dma_cap_set(DMA_SLAVE, dma->cap_mask);

	dma->dev = &pdev->dev;
	dma->device_free_chan_resources = sio_free_chan_resources;
	dma->device_tx_status = sio_tx_status;
	dma->device_issue_pending = sio_issue_pending;
	dma->device_terminate_all = sio_terminate_all;
	dma->device_synchronize = sio_synchronize;
	dma->device_prep_dma_cyclic = sio_prep_dma_cyclic;
	dma->device_prep_slave_sg = sio_prep_slave_sg;
	dma->device_config = sio_device_config;
	dma->device_caps = sio_device_caps;

	dma->directions = BIT(DMA_MEM_TO_DEV) | BIT(DMA_DEV_TO_MEM);
	dma->residue_granularity = DMA_RESIDUE_GRANULARITY_SEGMENT;
	dma->src_addr_widths = BIT(DMA_SLAVE_BUSWIDTH_1_BYTE) |
			       BIT(DMA_SLAVE_BUSWIDTH_2_BYTES) |
			       BIT(DMA_SLAVE_BUSWIDTH_4_BYTES);
	dma->dst_addr_widths = dma->src_addr_widths;

	INIT_LIST_HEAD(&dma->channels);
	for (i = 0; i < nchannels; i++) {
		struct sio_chan *siochan = &sio->channels[i];

		siochan->host = sio;
		siochan->no = i;
		siochan->vc.desc_free = sio_tx_free;
		INIT_WORK(&siochan->terminate_wq, sio_terminate_work);
		vchan_init(&siochan->vc, dma);
	}

	err = sio_parse_dma_configs(sio);
	if (err)
		return err;

	err = sio_map_firmware(&pdev->dev);
	if (err)
		return err;

	writel(CPU_CONTROL_RUN, sio->base + REG_CPU_CONTROL);

	err = apple_rtkit_boot(sio->rtk);
	if (err)
		return dev_err_probe(&pdev->dev, err, "SIO did not boot\n");

	err = apple_rtkit_start_ep(sio->rtk, EP_SIO);
	if (err)
		return dev_err_probe(&pdev->dev, err, "starting SIO endpoint\n");

	err = sio_call(sio, FIELD_PREP(SIOMSG_TYPE, MSG_START));
	if (err < 1) {
		if (err == 0)
			err = -ENXIO;
		return dev_err_probe(&pdev->dev, err, "starting SIO service\n");
	}

	err = sio_send_dt_params(sio);
	if (err < 0)
		return dev_err_probe(&pdev->dev, err, "failed to send boot-up parameters\n");

	err = sio_alloc_shmem(sio);
	if (err < 0)
		return dev_err_probe(&pdev->dev, err, "setting up shared memory\n");

	err = dmaenginem_async_device_register(&sio->dma);
	if (err)
		return dev_err_probe(&pdev->dev, err, "failed to register DMA device\n");

	err = of_dma_controller_register(pdev->dev.of_node, sio_dma_of_xlate, sio);
	if (err)
		return dev_err_probe(&pdev->dev, err, "failed to register with OF\n");

	return 0;
}

static void sio_remove(struct platform_device *pdev)
{
	of_dma_controller_free(pdev->dev.of_node);
}

/*
 * A channel's configuration lives in its shim, and system sleep switches off
 * the power domains the shims sit in (the MCA's audio shim with "audio"),
 * while the firmware stays up and does not program a shim again on its own.
 * Have the next slave config of each channel send MSG_CONFIGURE again;
 * without it a transfer after resume is accepted and never moves data.
 */
static int sio_resume(struct device *dev)
{
	struct sio_data *sio = dev_get_drvdata(dev);
	int i;

	for (i = 0; i < sio->nchannels; i++)
		sio->channels[i].configured = false;

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sio_pm_ops, NULL, sio_resume);

static const struct of_device_id sio_of_match[] = {
	{ .compatible = "apple,sio", },
	{ }
};
MODULE_DEVICE_TABLE(of, sio_of_match);

static struct platform_driver apple_sio_driver = {
	.driver = {
		.name = "apple-sio-rtkit",
		.of_match_table = sio_of_match,
		.pm = pm_sleep_ptr(&sio_pm_ops),
	},
	.probe = sio_probe,
	.remove = sio_remove,
};
module_platform_driver(apple_sio_driver);

MODULE_AUTHOR("Martin Povišer <povik+lin@cutebit.org>");
MODULE_DESCRIPTION("Driver for SIO coprocessor on Apple SoCs");
MODULE_LICENSE("Dual MIT/GPL");
