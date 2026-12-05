// SPDX-License-Identifier: GPL-2.0
/*
 * Apple ANS PCI NVMe glue for H8 and H9 SoCs.
 *
 * Copyright (C) 2020 Corellium LLC
 * Copyright (C) 2026 Paul Praschl <praschlpaul@g-p.at>
 */

#include <linux/apple-ans.h>
#include <linux/bitmap.h>
#include <linux/dma-mapping.h>
#include <linux/gfp.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/mempool.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/pci.h>
#include <linux/pci_regs.h>

#include "pci-internal.h"

#define NVME_CMD_APPLE_ANS_FLATDMA	BIT(5)

#define APPLE_ANS_REG_INIT		0x1800
#define APPLE_ANS_REG_INIT_REGULAR	0
#define APPLE_ANS_REG_HMB_SIZE_REQ	0x1808
#define APPLE_ANS_REG_HMB_ALIGN_REQ	0x180c
#define APPLE_ANS_REG_HMB_BASE_LO	0x1810
#define APPLE_ANS_REG_HMB_BASE_HI	0x1814
#define APPLE_ANS_REG_HMB_SIZE		0x1818
#define APPLE_ANS_REG_CORE_MASK		0x1824
#define APPLE_ANS_REG_LOG_SIZE		0x1828
/*
 * S3E configuration space: the LTR maximum latencies (Apple device tree
 * "pci-max-latency") and the L1 PM substates control 1 ("pci-l1pm-control"
 * with its enable bits cleared), which differs per SoC.
 */
#define APPLE_ANS_LTR_MAX_LATENCY	0x10081008
#define APPLE_ANS_L1SS_CTL1_S8003	0x40440000
#define APPLE_ANS_L1SS_CTL1_T8010	0x40550000
#define APPLE_ANS_NVME_MAX_SECTORS \
	(APPLE_ANS_NVMMU_MAX_PAGES * APPLE_ANS_NVMMU_PAGE_SIZE >> SECTOR_SHIFT)

struct apple_ans_nvme_req {
	u64 pages[APPLE_ANS_NVMMU_MAX_PAGES];
};

/*
 * Per-SoC host data.
 *
 * @l1ss_ctl1: L1 PM substates control 1 of the controller
 * @enable_settle_ms: time between setting CC.EN and the first CSTS read
 * @rdy_timeout_ms: give up on a CSTS.RDY transition after this long, rather
 *                  than after CAP.TO (0: CAP.TO only)
 * @late_bus_master: let the controller master the bus only after the
 *                   preinit has stopped it and reset the NVMMU slots
 * @sleep_stop: the controller's port loses power in system sleep: stop the
 *              controller first, as iOS (AppleEmbeddedNVMeController) does,
 *              and bring it up from reset on resume
 * @l1ss_enable: allow PCIe L1 PM Substates (L1.1/L1.2) on links whose root
 *               port has hardware CLKREQ# pinmux and REFCLK gating
 * @read_only: diagnostic host rejects media changes and optional feature setup
 * @primary_ns_writes: diagnostic exception for namespace 1 Write and Flush
 */
struct apple_ans_host {
	u32 l1ss_ctl1;
	unsigned int enable_settle_ms;
	unsigned int rdy_timeout_ms;
	bool late_bus_master;
	bool sleep_stop;
	bool l1ss_enable;
	bool read_only;
	bool primary_ns_writes;
};

/*
 * S8000/S8001/S8003 keep REFCLK ungated (S8003_RC_PORT_PWR_REFCLK_NOGATE), so
 * leave l1ss_enable false.
 */
static const struct apple_ans_host apple_ans_host_s8003 = {
	.l1ss_ctl1 = APPLE_ANS_L1SS_CTL1_S8003,
	/*
	 * The validated A9 bring-up reads CSTS only 100 ms after CC.EN, and
	 * gives up on RDY after 5 s instead of CAP.TO (minutes).
	 */
	.enable_settle_ms = 100,
	.rdy_timeout_ms = 5000,
	.late_bus_master = true,
	.sleep_stop = true,
};

/* S8001 uses the same S3E L1SS control (0x40440000); keep read-only during bring-up. */
static const struct apple_ans_host apple_ans_host_s8001 = {
	.l1ss_ctl1 = APPLE_ANS_L1SS_CTL1_S8003,
	.enable_settle_ms = 100,
	.rdy_timeout_ms = 5000,
	.late_bus_master = true,
	.sleep_stop = true,
	.read_only = true,
};

/*
 * T8010 keeps port 0 CLKREQ# in software GPIO input mode (clkreq-gpios)
 * rather than hardware PCIe pinmux, so leave l1ss_enable false.
 */
static const struct apple_ans_host apple_ans_host_t8010 = {
	.l1ss_ctl1 = APPLE_ANS_L1SS_CTL1_T8010,
	.sleep_stop = true,
};

/*
 * T8011 pinmuxes port 0 CLKREQ# to the PCIe controller and allows REFCLK
 * gating, so ASPM L1.1/L1.2 work on the ANS link.
 */
static const struct apple_ans_host apple_ans_host_t8011 = {
	.l1ss_ctl1 = APPLE_ANS_L1SS_CTL1_T8010,
	.sleep_stop = true,
	.l1ss_enable = true,
};

/* J120 is a T8011 board with the same hardware CLKREQ# pinmux and L1SS support. */
static const struct apple_ans_host apple_ans_host_j120 = {
	.l1ss_ctl1 = APPLE_ANS_L1SS_CTL1_T8010,
	.sleep_stop = true,
	.l1ss_enable = true,
	/* Namespace writes and their recovery path are not yet qualified. */
	.read_only = true,
	/* Isolated write-qualification candidate; never enable auxiliary writes. */
	.primary_ns_writes = true,
};

struct apple_ans_nvme {
	const struct apple_ans_host *host;
	/* Last CC written through the register hook, and when */
	u32 cc;
	unsigned long cc_jiffies;
	bool cc_written;
	dma_addr_t hmb_dma;
	u32 hmb_size;
	struct apple_ans_nvme_req req[APPLE_ANS_NVMMU_MAX_REQS];
	DECLARE_BITMAP(used_req, APPLE_ANS_NVMMU_MAX_REQS);
	unsigned int last_req;
	/* Protects the FlatDMA request-slot bitmap. */
	spinlock_t req_lock;
};

static struct apple_ans_nvme *nvme_pci_apple_ans(struct nvme_dev *dev)
{
	return dev->dma_data;
}

static const struct of_device_id nvme_pci_apple_ans_hosts[] = {
	{ .compatible = "apple,j120-pcie", .data = &apple_ans_host_j120 },
	{ .compatible = "apple,s8000-pcie", .data = &apple_ans_host_s8003 },
	{ .compatible = "apple,s8001-pcie", .data = &apple_ans_host_s8001 },
	{ .compatible = "apple,s8003-pcie", .data = &apple_ans_host_s8003 },
	{ .compatible = "apple,t8010-pcie", .data = &apple_ans_host_t8010 },
	{ .compatible = "apple,t8011-pcie", .data = &apple_ans_host_t8011 },
	{ }
};

static struct device_node *nvme_pci_apple_ans_host_np(struct pci_dev *pdev)
{
	struct pci_host_bridge *bridge = pci_find_host_bridge(pdev->bus);

	if (!bridge)
		return NULL;
	if (bridge->dev.parent && bridge->dev.parent->of_node)
		return bridge->dev.parent->of_node;
	return bridge->dev.of_node;
}

static const struct of_device_id *
nvme_pci_apple_ans_host_match(struct pci_dev *pdev)
{
	struct device_node *np = nvme_pci_apple_ans_host_np(pdev);

	return np ? of_match_node(nvme_pci_apple_ans_hosts, np) : NULL;
}

/*
 * The ANS storage controller behind an H8P/H9P root complex needs this glue.
 * Select it by the host bridge rather than by the device ID alone.
 */
bool nvme_pci_apple_ans_match(struct pci_dev *pdev)
{
	return pdev->vendor == PCI_VENDOR_ID_APPLE &&
	       nvme_pci_apple_ans_host_match(pdev);
}

unsigned long nvme_pci_apple_ans_quirks(struct pci_dev *pdev)
{
	const struct of_device_id *match = nvme_pci_apple_ans_host_match(pdev);
	const struct apple_ans_host *host = match ? match->data : NULL;

	/* Avoid automatic power-state programming during read-only bring-up. */
	if (!host || !host->read_only)
		return 0;
	return NVME_QUIRK_READ_ONLY | NVME_QUIRK_NO_APST |
		(host->primary_ns_writes ? NVME_QUIRK_PRIMARY_NS_WRITES : 0);
}

static int nvme_pci_apple_ans_init(struct nvme_dev *dev, int node)
{
	struct pci_dev *pdev = to_pci_dev(dev->dev);
	const struct of_device_id *match;
	struct apple_ans_nvme *ans;

	match = nvme_pci_apple_ans_host_match(pdev);
	if (!match)
		return -ENODEV;

	ans = kzalloc_node(sizeof(*ans), GFP_KERNEL, node);
	if (!ans)
		return -ENOMEM;

	ans->host = match->data;
	dev->late_bus_master = ans->host->late_bus_master;
	dev->sleep_stop = ans->host->sleep_stop;
	spin_lock_init(&ans->req_lock);
	dev->dma_data = ans;

	/*
	 * Configure L1 PM Substates once during probe, before reset_work is
	 * queued (avoiding pci_bus_sem recursion under AER recovery) and
	 * before pci_enable_device_mem() applies ASPM policy.
	 */
	if (ans->host->l1ss_enable) {
		pci_set_power_state(pdev, PCI_D0);
		pci_enable_link_state(pdev,
				      PCIE_LINK_STATE_L1 |
				      PCIE_LINK_STATE_L1_1 |
				      PCIE_LINK_STATE_L1_2 |
				      PCIE_LINK_STATE_L1_1_PCIPM |
				      PCIE_LINK_STATE_L1_2_PCIPM);
	} else {
		pci_disable_link_state(pdev,
				       PCIE_LINK_STATE_L1_1 |
				       PCIE_LINK_STATE_L1_2 |
				       PCIE_LINK_STATE_L1_1_PCIPM |
				       PCIE_LINK_STATE_L1_2_PCIPM);
	}
	return 0;
}

static void nvme_pci_apple_ans_exit(struct nvme_dev *dev)
{
	kfree(dev->dma_data);
	dev->dma_data = NULL;
}

static int nvme_pci_apple_ans_find_hmb(struct nvme_dev *dev, u32 size_req,
				       u32 align_req)
{
	struct apple_ans_nvme *ans = nvme_pci_apple_ans(dev);
	struct pci_dev *pdev = to_pci_dev(dev->dev);
	struct device_node *pcie_np;
	struct device_node *mem_np;
	struct resource res;
	resource_size_t size;
	u32 iova;
	int ret;

	pcie_np = nvme_pci_apple_ans_host_np(pdev);
	if (!pcie_np)
		return -ENODEV;

	mem_np = of_parse_phandle(pcie_np, "apple,nvme-hmb", 0);
	if (!mem_np)
		return -ENODEV;

	ret = of_address_to_resource(mem_np, 0, &res);
	if (ret)
		goto out_put_mem;

	ret = of_property_read_u32(pcie_np, "apple,nvmmu-iova", &iova);
	if (ret)
		goto out_put_mem;

	if (!size_req || size_req == U32_MAX) {
		ret = -EINVAL;
		goto out_put_mem;
	}
	if (!align_req || align_req == U32_MAX)
		align_req = 1;

	size = resource_size(&res);
	if (size < size_req || size > U32_MAX) {
		ret = -ENOSPC;
		goto out_put_mem;
	}
	if (!IS_ALIGNED(res.start, align_req) || !IS_ALIGNED(iova, align_req)) {
		ret = -EINVAL;
		goto out_put_mem;
	}

	ans->hmb_dma = iova;
	ans->hmb_size = size;
	dev_dbg(dev->dev, "Apple ANS HMB %#x@%pa as DMA %#llx\n",
		ans->hmb_size, &res.start, (u64)ans->hmb_dma);

out_put_mem:
	of_node_put(mem_np);
	return ret;
}

static int nvme_pci_apple_ans_reset_dma(struct nvme_dev *dev)
{
	struct apple_ans_nvme *ans = nvme_pci_apple_ans(dev);
	unsigned long flags;
	unsigned int tag;
	int ret;

	for (tag = 0; tag < APPLE_ANS_NVMMU_MAX_REQS; tag++) {
		ret = apple_ans_nvmmu_map(dev->dev, tag, NULL, 0, false, NULL);
		if (ret)
			return ret;
	}

	spin_lock_irqsave(&ans->req_lock, flags);
	bitmap_zero(ans->used_req, APPLE_ANS_NVMMU_MAX_REQS);
	ans->last_req = 0;
	spin_unlock_irqrestore(&ans->req_lock, flags);
	return 0;
}

static int nvme_pci_apple_ans_config(struct nvme_dev *dev)
{
	struct apple_ans_nvme *ans = nvme_pci_apple_ans(dev);
	struct pci_dev *pdev = to_pci_dev(dev->dev);
	u16 ltr;

	if (pci_write_config_byte(pdev, PCI_LATENCY_TIMER, 0x40))
		return -EIO;

	ltr = pci_find_ext_capability(pdev, PCI_EXT_CAP_ID_LTR);
	if (ltr && pci_write_config_dword(pdev, ltr + PCI_LTR_MAX_SNOOP_LAT,
					  APPLE_ANS_LTR_MAX_LATENCY))
		return -EIO;

	if (!ans->host->l1ss_enable) {
		u16 l1ss = pci_find_ext_capability(pdev, PCI_EXT_CAP_ID_L1SS);

		if (l1ss &&
		    (pci_write_config_dword(pdev, l1ss + PCI_L1SS_CTL2, 0) ||
		     pci_write_config_dword(pdev, l1ss + PCI_L1SS_CTL1,
					    ans->host->l1ss_ctl1)))
			return -EIO;
	}

	return 0;
}

static int nvme_pci_apple_ans_preinit(struct nvme_dev *dev)
{
	struct apple_ans_nvme *ans = nvme_pci_apple_ans(dev);
	u32 csts, core_mask, log_size;
	u32 hmb_size, hmb_align;
	int ret;

	if (!ans)
		return 0;

	core_mask = readl(dev->bar + APPLE_ANS_REG_CORE_MASK);
	log_size = readl(dev->bar + APPLE_ANS_REG_LOG_SIZE);
	hmb_size = readl(dev->bar + APPLE_ANS_REG_HMB_SIZE_REQ);
	hmb_align = readl(dev->bar + APPLE_ANS_REG_HMB_ALIGN_REQ);

	/*
	 * Check what the controller needs from the boot loader before writing
	 * anything to it: without a usable HMB, leave it as the loader left it.
	 */
	if (!ans->hmb_size) {
		ret = nvme_pci_apple_ans_find_hmb(dev, hmb_size, hmb_align);
		if (ret)
			return dev_err_probe(dev->dev, ret,
					     "no usable ANS host memory buffer\n");
	}

	ret = nvme_pci_apple_ans_config(dev);
	if (ret)
		return ret;

	writel(0, dev->bar + NVME_REG_CC);
	ret = readl_poll_timeout(dev->bar + NVME_REG_CSTS, csts,
				 !(csts & (NVME_CSTS_RDY | NVME_CSTS_CFS)),
				 1000, 2000000);
	if (ret)
		return ret;

	ret = nvme_pci_apple_ans_reset_dma(dev);
	if (ret)
		return dev_err_probe(dev->dev, ret,
				     "failed to reset ANS DMA slots\n");

	dev_dbg(dev->dev,
		"Apple ANS core_mask=%#x log_size=%#x hmb_req=%#x align=%#x\n",
		core_mask, log_size, hmb_size, hmb_align);
	return 0;
}

static int nvme_pci_apple_ans_prepare_enable(struct nvme_dev *dev)
{
	struct apple_ans_nvme *ans = nvme_pci_apple_ans(dev);

	if (!ans)
		return 0;
	if (!ans->hmb_size)
		return -EINVAL;

	writel(APPLE_ANS_REG_INIT_REGULAR, dev->bar + APPLE_ANS_REG_INIT);
	writel(lower_32_bits(ans->hmb_dma),
	       dev->bar + APPLE_ANS_REG_HMB_BASE_LO);
	writel(upper_32_bits(ans->hmb_dma),
	       dev->bar + APPLE_ANS_REG_HMB_BASE_HI);
	writel(ans->hmb_size, dev->bar + APPLE_ANS_REG_HMB_SIZE);
	readl(dev->bar + APPLE_ANS_REG_HMB_SIZE);

	return 0;
}

static int nvme_pci_apple_ans_write_cc(struct nvme_dev *dev, u32 cc)
{
	struct apple_ans_nvme *ans = nvme_pci_apple_ans(dev);

	writel(cc, dev->bar + NVME_REG_CC);
	if (!ans)
		return 0;

	ans->cc = cc;
	ans->cc_jiffies = jiffies;
	ans->cc_written = true;
	if ((cc & NVME_CC_ENABLE) && !(cc & NVME_CC_SHN_MASK) &&
	    ans->host->enable_settle_ms)
		msleep(ans->host->enable_settle_ms);

	return 0;
}

static int nvme_pci_apple_ans_read_csts(struct nvme_dev *dev, u32 *csts)
{
	struct apple_ans_nvme *ans = nvme_pci_apple_ans(dev);
	unsigned long deadline;

	*csts = readl(dev->bar + NVME_REG_CSTS);
	if (!ans || !ans->cc_written || !ans->host->rdy_timeout_ms ||
	    (ans->cc & NVME_CC_SHN_MASK))
		return 0;

	deadline = ans->cc_jiffies +
		   msecs_to_jiffies(ans->host->rdy_timeout_ms);
	if (!!(*csts & NVME_CSTS_RDY) != !!(ans->cc & NVME_CC_ENABLE) &&
	    time_after(jiffies, deadline)) {
		dev_err(dev->dev, "ANS RDY timeout (CC %#x, CSTS %#x)\n",
			ans->cc, *csts);
		return -ETIMEDOUT;
	}

	return 0;
}

static blk_status_t nvme_pci_apple_ans_alloc_req(struct nvme_dev *dev,
						 struct apple_ans_nvme_req **req,
						 unsigned int *tag)
{
	struct apple_ans_nvme *ans = nvme_pci_apple_ans(dev);
	unsigned long flags;
	unsigned int idx;

	spin_lock_irqsave(&ans->req_lock, flags);
	idx = find_next_zero_bit(ans->used_req, APPLE_ANS_NVMMU_MAX_REQS,
				 (ans->last_req + 1) %
				 APPLE_ANS_NVMMU_MAX_REQS);
	if (idx >= APPLE_ANS_NVMMU_MAX_REQS)
		idx = find_first_zero_bit(ans->used_req,
					  APPLE_ANS_NVMMU_MAX_REQS);
	if (idx >= APPLE_ANS_NVMMU_MAX_REQS) {
		spin_unlock_irqrestore(&ans->req_lock, flags);
		dev_dbg_ratelimited(dev->dev,
				    "Apple ANS NVMe FlatDMA slots exhausted\n");
		return BLK_STS_RESOURCE;
	}

	ans->last_req = idx;
	__set_bit(idx, ans->used_req);
	spin_unlock_irqrestore(&ans->req_lock, flags);

	*req = &ans->req[idx];
	*tag = idx;
	memset((*req)->pages, 0, sizeof((*req)->pages));
	return BLK_STS_OK;
}

static int nvme_pci_apple_ans_free_req(struct nvme_dev *dev,
				       struct apple_ans_nvme_req *req)
{
	struct apple_ans_nvme *ans = nvme_pci_apple_ans(dev);
	unsigned long flags;
	unsigned int tag;
	int ret;

	if (!ans || !req)
		return -EINVAL;

	tag = req - ans->req;
	if (tag >= APPLE_ANS_NVMMU_MAX_REQS)
		return -EINVAL;

	ret = apple_ans_nvmmu_map(dev->dev, tag, NULL, 0, false, NULL);
	if (ret) {
		/* The controller may still hold this slot: never reuse it. */
		dev_err_ratelimited(dev->dev,
				    "failed to release ANS DMA slot %u: %d\n",
				    tag, ret);
		return ret;
	}

	spin_lock_irqsave(&ans->req_lock, flags);
	__clear_bit(tag, ans->used_req);
	spin_unlock_irqrestore(&ans->req_lock, flags);
	return 0;
}

static blk_status_t nvme_pci_apple_ans_map_bvec(struct nvme_dev *dev,
						struct request *req,
						struct nvme_iod *iod,
						struct apple_ans_nvme_req *areq,
						const struct bio_vec *bv,
						unsigned int total,
						unsigned int *npages,
						unsigned int *consumed,
						u64 *offs)
{
	dma_addr_t dma_addr;
	u64 phys;
	unsigned int len = bv->bv_len;

	if (!len)
		return BLK_STS_OK;

	if (WARN_ON_ONCE(iod->nr_dma_vecs >= dev->ctrl.max_segments))
		return BLK_STS_IOERR;

	dma_addr = dma_map_bvec(dev->dev, bv, rq_dma_dir(req), 0);
	if (dma_mapping_error(dev->dev, dma_addr))
		return BLK_STS_RESOURCE;

	iod->dma_vecs[iod->nr_dma_vecs].addr = dma_addr;
	iod->dma_vecs[iod->nr_dma_vecs].len = len;
	iod->nr_dma_vecs++;

	phys = page_to_phys(bv->bv_page) + bv->bv_offset;
	if (!*consumed) {
		*offs = phys & (APPLE_ANS_NVMMU_PAGE_SIZE - 1);
		phys -= *offs;
		len += *offs;
	} else if (phys & (APPLE_ANS_NVMMU_PAGE_SIZE - 1)) {
		dev_err_ratelimited(dev->dev,
				    "Apple ANS FlatDMA segment is not page-aligned: phys=%#llx\n",
				    phys);
		return BLK_STS_IOERR;
	}

	if (*consumed + bv->bv_len != total &&
	    (len & (APPLE_ANS_NVMMU_PAGE_SIZE - 1))) {
		dev_err_ratelimited(dev->dev,
				    "Apple ANS FlatDMA segment length is not page-aligned: len=%#x\n",
				    len);
		return BLK_STS_IOERR;
	}

	while (len) {
		if (*npages >= APPLE_ANS_NVMMU_MAX_PAGES)
			return BLK_STS_IOERR;

		areq->pages[(*npages)++] = phys;
		phys += APPLE_ANS_NVMMU_PAGE_SIZE;
		len = len > APPLE_ANS_NVMMU_PAGE_SIZE ?
			len - APPLE_ANS_NVMMU_PAGE_SIZE : 0;
	}

	*consumed += bv->bv_len;
	return BLK_STS_OK;
}

static bool nvme_pci_apple_ans_unmap_data(struct request *req)
{
	struct nvme_iod *iod = blk_mq_rq_to_pdu(req);
	struct nvme_queue *nvmeq = req->mq_hctx->driver_data;
	struct nvme_dev *dev = nvmeq->dev;
	unsigned int i;

	if (!iod->dma_private)
		return false;

	/* Detach the controller from the pages before unmapping them. */
	nvme_pci_apple_ans_free_req(dev, iod->dma_private);
	for (i = 0; i < iod->nr_dma_vecs; i++)
		dma_unmap_page(dev->dev, iod->dma_vecs[i].addr,
			       iod->dma_vecs[i].len, rq_dma_dir(req));
	if (iod->dma_vecs) {
		mempool_free(iod->dma_vecs, dev->dmavec_mempool);
		iod->dma_vecs = NULL;
	}
	iod->nr_dma_vecs = 0;

	iod->dma_private = NULL;
	iod->cmd.common.flags &= ~NVME_CMD_APPLE_ANS_FLATDMA;
	return true;
}

static blk_status_t nvme_pci_apple_ans_map_data(struct request *req)
{
	struct nvme_iod *iod = blk_mq_rq_to_pdu(req);
	struct nvme_queue *nvmeq = req->mq_hctx->driver_data;
	struct nvme_dev *dev = nvmeq->dev;
	struct apple_ans_nvme_req *areq;
	struct req_iterator iter;
	struct bio_vec bv;
	dma_addr_t flatdma;
	u64 offs = 0;
	unsigned int tag, npages = 0, consumed = 0;
	unsigned int total = blk_rq_payload_bytes(req);
	blk_status_t status;
	int ret;

	if (!nvme_pci_apple_ans(dev))
		return BLK_STS_NOTSUPP;
	if (total > APPLE_ANS_NVMMU_MAX_PAGES * APPLE_ANS_NVMMU_PAGE_SIZE)
		return BLK_STS_IOERR;

	status = nvme_pci_apple_ans_alloc_req(dev, &areq, &tag);
	if (status)
		return status;

	iod->dma_private = areq;
	iod->dma_vecs = mempool_alloc(dev->dmavec_mempool, GFP_ATOMIC);
	if (!iod->dma_vecs) {
		status = BLK_STS_RESOURCE;
		goto out_unmap;
	}

	if (req->rq_flags & RQF_SPECIAL_PAYLOAD) {
		bv = req_bvec(req);
		status = nvme_pci_apple_ans_map_bvec(dev, req, iod, areq, &bv,
						     total, &npages, &consumed,
						     &offs);
		if (status)
			goto out_unmap;
	} else {
		rq_for_each_bvec(bv, req, iter) {
			status = nvme_pci_apple_ans_map_bvec(dev, req, iod,
							     areq, &bv, total,
							     &npages, &consumed,
							     &offs);
			if (status)
				goto out_unmap;
		}
	}

	if (consumed != total) {
		dev_err_ratelimited(dev->dev,
				    "Apple ANS FlatDMA payload length mismatch: consumed=%#x total=%#x\n",
				    consumed, total);
		status = BLK_STS_IOERR;
		goto out_unmap;
	}

	ret = apple_ans_nvmmu_map(dev->dev, tag, areq->pages, npages,
				  rq_dma_dir(req) == DMA_FROM_DEVICE, &flatdma);
	if (ret) {
		status = errno_to_blk_status(ret);
		if (status == BLK_STS_NOTSUPP)
			status = BLK_STS_IOERR;
		goto out_unmap;
	}

	iod->total_len = total;
	iod->cmd.common.flags |= NVME_CMD_APPLE_ANS_FLATDMA;
	iod->cmd.common.dptr.prp1 = cpu_to_le64(flatdma + offs);
	iod->cmd.common.dptr.prp2 = 0;
	return BLK_STS_OK;

out_unmap:
	nvme_pci_apple_ans_unmap_data(req);
	return status;
}

static int nvme_pci_apple_ans_drain(struct nvme_dev *dev)
{
	return apple_ans_nvmmu_drain(dev->dev);
}

/* Retire every translation, then let the host power the port off */
static int nvme_pci_apple_ans_stopped(struct nvme_dev *dev)
{
	int ret;

	ret = nvme_pci_apple_ans_reset_dma(dev);
	if (ret)
		return ret;

	return apple_ans_stopped(dev->dev);
}

static u32 nvme_pci_apple_ans_queue_depth(struct nvme_dev *dev, u32 depth)
{
	return min_t(u32, depth, APPLE_ANS_NVMMU_MAX_REQS);
}

static u32 nvme_pci_apple_ans_max_hw_sectors(struct nvme_dev *dev,
					     u32 max_hw_sectors)
{
	return min_t(u32, max_hw_sectors, APPLE_ANS_NVME_MAX_SECTORS);
}

const struct nvme_pci_dma_ops nvme_pci_apple_ans_ops = {
	.init		= nvme_pci_apple_ans_init,
	.exit		= nvme_pci_apple_ans_exit,
	.preinit	= nvme_pci_apple_ans_preinit,
	.prepare_enable = nvme_pci_apple_ans_prepare_enable,
	.write_cc	= nvme_pci_apple_ans_write_cc,
	.read_csts	= nvme_pci_apple_ans_read_csts,
	.drain		= nvme_pci_apple_ans_drain,
	.stopped	= nvme_pci_apple_ans_stopped,
	.map_data	= nvme_pci_apple_ans_map_data,
	.unmap_data	= nvme_pci_apple_ans_unmap_data,
	.queue_depth	= nvme_pci_apple_ans_queue_depth,
	.max_hw_sectors = nvme_pci_apple_ans_max_hw_sectors,
	/*
	 * Admin and I/O commands share one tag space here (shared tags), and
	 * the FlatDMA slots cap both queues together at 36 commands. A
	 * 32-entry admin queue left the I/O queue 3 tags, so every read and
	 * write waited for a slot. Like the M1 driver (apple.c), keep the admin
	 * queue small: 2 tags plus the async event command, and 31 I/O tags.
	 */
	.admin_queue_depth = 4,
};
