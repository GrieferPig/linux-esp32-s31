// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESP32-P4 MIPI CSI-2 / ISP standard V4L2 capture driver.
 *
 * Binds any standard v4l2_subdev camera sensor (such as upstream ovti,ov5647)
 * over OF graph + v4l2_async_notifier, inherits sensor controls, and exposes
 * standard V4L2 VB2 capture (800x640 RGB565, MMAP/READ/DMABUF export).
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/refcount.h>
#include <linux/reset.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/soc/espressif/esp32p4.h>
#include <linux/soc/espressif/esp32p4-mipi.h>
#include <linux/soc/espressif/esp32p4-dw-gdma.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-memops.h>
#include <media/videobuf2-v4l2.h>
#include <asm/esp32p4_mmu.h>

#include "esp32p4-isp.h"

#define WIDTH		640
#define HEIGHT		480
#define BYTES		(WIDTH * HEIGHT * 2)
#define SLOT		0x100000U
#define DISCARD		2
#define CSI_FPS		58

struct p4_cam;

struct p4_mem {
	struct p4_cam *cam;
	unsigned int slot;
	refcount_t refs;
	struct vb2_vmarea_handler handler;
	struct esp32p4_media_buffer storage;
};

struct p4_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct p4_cam {
	struct device *dev;
	struct v4l2_device v4l2;
	struct video_device video;
	struct vb2_queue queue;
	struct v4l2_async_notifier notifier;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_subdev *sensor;

	struct mutex mutex;
	struct mutex pool_lock;
	spinlock_t lock;
	struct list_head pending;
	struct p4_buf *active;
	unsigned long allocated;
	u32 sequence, dropped, errors, frames;
	bool running, disconnected;
	bool can_mmap;
	bool dma_stuck;
	bool video_registered;
	bool sensor_powered;
	bool sensor_streaming;
	unsigned int dma_slot;
	dma_addr_t capture_dma[2];
	struct esp32p4_media_buffer discard;
	int irq;
	void __iomem *host, *bridge, *isp, *clkrst, *dma;
	bool receiver_on;
};

/*
 * TRM ch.43 MIPI CSI - CSI_HOST_PHY_TEST_CTRL*, CSI_HOST_PHY_STOPSTATE.
 * TRM ch.39 ISP - HP_SYS_CLKRST_ISP_CLK_*, CSI_BRIG_DMA_BURST_LEN,
 * ISP_CNTL and ISP_FRAME_CFG. CSI_BRG is the rev1.x register prefix.
 * TRM ch.7 VDMA - DMAC_CHEN write enables and per-channel interrupt status.
 */
#define P4_CSI_FIFO		0x50104000

#define P4_CSI_BUS_CLOCKS	0x18
#define P4_CSI_DPHY_CLOCK	0x3c
#define P4_CSI_RESETS		0xc0
#define P4_CSI_RESET_MASK	(BIT(27) | BIT(28))

#define CSI_N_LANES		0x04
#define CSI_RESETN		0x08
#define CSI_PHY_SHUTDOWNZ	0x40
#define CSI_DPHY_RSTZ		0x44
#define CSI_PHY_TEST_CTRL0	0x50
#define CSI_PHY_TEST_CTRL1	0x54
#define CSI_VC_EXTENSION	0xc8
#define CSI_SCRAMBLING		0x300

#define CSI_BRG_ENABLE		0x04
#define CSI_BRG_DMA_REQ_CFG	0x08
#define CSI_BRG_BUF_FLOW_CTL	0x0c
#define CSI_BRG_DATA_TYPE_CFG	0x10
#define CSI_BRG_FRAME_CFG	0x14
#define CSI_BRG_ENDIAN_MODE	0x18
#define CSI_BRG_INT_CLR		0x20
#define CSI_BRG_INT_ENA		0x28
#define CSI_BRG_HOST_CTRL	0x40

#define ISP_CLK_EN		0x04
#define ISP_CNTL		0x08
#define ISP_FRAME_CFG		0x10
#define ISP_INT_ENA		0x6c
#define ISP_INT_CLR		0x70
/* TRM ch.39 ISP: ISP_CNTL[31:29]=4 (RGB565), [26:25]=1 (RAW10), [24]=0. */
#define ISP_RGB565		(FIELD_PREP(GENMASK(31, 29), 4) | \
				 FIELD_PREP(GENMASK(26, 25), 1) | \
				 BIT(13) | BIT(10) | BIT(6))
#define ISP_MIPI_DATA_EN	BIT(0)
#define ISP_ENABLE		BIT(1)
#define ISP_CSI_CONFIG		(GENMASK(31, 24) | BIT(13) | BIT(10) | BIT(6) | \
				 ISP_ENABLE | ISP_MIPI_DATA_EN)

/* VDMA channel 0 is reserved for display. */
#define CSI_DMA_CH		1
#define CSI_DMA_CH_EN		BIT(CSI_DMA_CH)
#define CSI_DMA_CH_WE		BIT(CSI_DMA_CH + 8)
#define CSI_DMA_DONE		BIT(1)
#define CSI_DMA_ERRORS		GENMASK(13, 5)
#define CSI_DMA_EVENTS		(CSI_DMA_DONE | CSI_DMA_ERRORS)

static void csi_update(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

static void csi_dma_configure(struct p4_cam *cam)
{
	void __iomem *ch = cam->dma + DW_GDMA_CH_BASE(CSI_DMA_CH);
	u32 cfg1 = FIELD_PREP(DW_GDMA_CFG1_TT_FC, 4) |
		   FIELD_PREP(DW_GDMA_CFG1_SRC_PER, 1) |
		   FIELD_PREP(DW_GDMA_CFG1_CH_PRIOR, 1) |
		   FIELD_PREP(DW_GDMA_CFG1_SRC_OSR_LMT, 4) |
		   FIELD_PREP(DW_GDMA_CFG1_DST_OSR_LMT, 4);
	u32 ctl0 = DW_GDMA_CTL0_DMS | DW_GDMA_CTL0_SINC |
		   FIELD_PREP(DW_GDMA_CTL0_SRC_TR_WIDTH, 3) |
		   FIELD_PREP(DW_GDMA_CTL0_DST_TR_WIDTH, 3) |
		   FIELD_PREP(DW_GDMA_CTL0_SRC_MSIZE, 8) |
		   FIELD_PREP(DW_GDMA_CTL0_DST_MSIZE, 8);
	u32 ctl1 = DW_GDMA_CTL1_ARLEN_EN |
		   FIELD_PREP(DW_GDMA_CTL1_ARLEN, 16) |
		   DW_GDMA_CTL1_AWLEN_EN |
		   FIELD_PREP(DW_GDMA_CTL1_AWLEN, 16);

	writel(P4_CSI_FIFO, ch + DW_GDMA_CH_SAR0);
	writel(0, ch + DW_GDMA_CH_SAR1);
	writel(P4_CSI_FIFO, ch + DW_GDMA_CH_SSTATAR0);
	writel(0, ch + DW_GDMA_CH_CFG0);
	writel(cfg1, ch + DW_GDMA_CH_CFG1);
	writel(ctl0, ch + DW_GDMA_CH_CTL0);
	writel(ctl1, ch + DW_GDMA_CH_CTL1);
	esp32p4_dw_gdma_ch_irq_mask(ch, CSI_DMA_EVENTS, 0);
	esp32p4_dw_gdma_ch_irq_clear(ch, U32_MAX);
	writel(CSI_DMA_EVENTS, ch + DW_GDMA_CH_INT_SIG_ENA0);
}

static void csi_dma_arm(struct p4_cam *cam, unsigned int slot)
{
	void __iomem *ch = cam->dma + DW_GDMA_CH_BASE(CSI_DMA_CH);
	dma_addr_t dst = slot == DISCARD ? (dma_addr_t)cam->discard.vaddr :
					   cam->capture_dma[slot];

	cam->dma_slot = slot;
	writel(lower_32_bits(dst), ch + DW_GDMA_CH_DAR0);
	writel(0, ch + DW_GDMA_CH_DAR1);
	writel(WIDTH * HEIGHT / 8 - 1, ch + DW_GDMA_CH_BLOCK_TS0);
	esp32p4_dw_gdma_ch_enable(cam->dma, CSI_DMA_CH);
}

static void csi_receiver_init(struct p4_cam *cam)
{
	void __iomem *host = cam->host;
	void __iomem *bridge = cam->bridge;
	void __iomem *isp = cam->isp;

	csi_update(cam->clkrst + P4_CSI_BUS_CLOCKS, BIT(10) | BIT(11),
		   BIT(10) | BIT(11));
	csi_update(cam->clkrst + P4_CSI_DPHY_CLOCK, GENMASK(4, 2), BIT(4));
	csi_update(cam->clkrst + P4_CSI_RESETS, P4_CSI_RESET_MASK,
		   P4_CSI_RESET_MASK);
	csi_update(cam->clkrst + P4_CSI_RESETS, P4_CSI_RESET_MASK, 0);
	cam->receiver_on = true;

	writel(BIT(0) | BIT(1), bridge + CSI_BRG_HOST_CTRL);
	writel(0, host + CSI_PHY_SHUTDOWNZ);
	writel(0, host + CSI_DPHY_RSTZ);
	writel(0, host + CSI_RESETN);
	/* Match ESP-IDF mipi_csi_hal_init(): clear test addr/val before testclr. */
	writel(0, host + CSI_PHY_TEST_CTRL1);
	writel(BIT(0), host + CSI_PHY_TEST_CTRL0);
	writel(0, host + CSI_PHY_TEST_CTRL0);
	/* D-PHY test register 0x44, range 400-449 Mbps per lane. */
	writel(BIT(16) | 0x44, host + CSI_PHY_TEST_CTRL1);
	writel(BIT(1), host + CSI_PHY_TEST_CTRL0);
	writel(0, host + CSI_PHY_TEST_CTRL0);
	writel(0x4a, host + CSI_PHY_TEST_CTRL1);
	writel(BIT(1), host + CSI_PHY_TEST_CTRL0);
	writel(0, host + CSI_PHY_TEST_CTRL0);
	writel(1, host + CSI_PHY_SHUTDOWNZ);
	writel(1, host + CSI_DPHY_RSTZ);
	writel(1, host + CSI_RESETN);
	writel(1, host + CSI_N_LANES);
	writel(1, host + CSI_VC_EXTENSION);
	writel(0, host + CSI_SCRAMBLING);
	/*
	 * Do not gate start on CSI_PHY_STOPSTATE before sensor stream-on:
	 * ESP-IDF mipi_csi_hal_init() omits this wait, and ov5647 can report
	 * stopstate=0 until s_stream(1) runs.
	 */

	writel(0, bridge + CSI_BRG_ENABLE);
	writel(512, bridge + CSI_BRG_DMA_REQ_CFG);
	csi_update(bridge + CSI_BRG_BUF_FLOW_CTL, GENMASK(13, 0), 960);
	writel((0x2f << 8) | 0x12, bridge + CSI_BRG_DATA_TYPE_CFG);
	writel((WIDTH << 12) | HEIGHT, bridge + CSI_BRG_FRAME_CFG);
	writel(0, bridge + CSI_BRG_ENDIAN_MODE);
	writel(0, bridge + CSI_BRG_INT_ENA);
	writel(U32_MAX, bridge + CSI_BRG_INT_CLR);

	esp32p4_isp_update_bits(isp + ISP_CLK_EN, BIT(0), BIT(0));
	writel(0, isp + ISP_INT_ENA);
	writel(U32_MAX, isp + ISP_INT_CLR);
	/* TRM ch.39 ISP: ISP_FRAME_CFG[28:27]=0 (BG/GR for OV5647 SBGGR10). */
	writel(((WIDTH - 1) << 12) | (HEIGHT - 1), isp + ISP_FRAME_CFG);
	esp32p4_isp_update_bits(isp + ISP_CNTL, ISP_CSI_CONFIG,
				ISP_RGB565 | ISP_MIPI_DATA_EN | ISP_ENABLE);

	csi_dma_configure(cam);
}

static void csi_receiver_stop(struct p4_cam *cam)
{
	void __iomem *ch = cam->dma + DW_GDMA_CH_BASE(CSI_DMA_CH);
	int ret;

	if (!cam->receiver_on)
		return;
	writel(0, ch + DW_GDMA_CH_INT_SIG_ENA0);
	writel(0, cam->bridge + CSI_BRG_ENABLE);
	ret = esp32p4_dw_gdma_ch_stop_poll(cam->dma, CSI_DMA_CH, 1000);
	if (ret) {
		WRITE_ONCE(cam->dma_stuck, true);
		dev_err_ratelimited(cam->dev,
				    "CSI VDMA did not stop; retaining its buffer\n");
	}
	esp32p4_dw_gdma_ch_irq_clear(ch, U32_MAX);
	esp32p4_isp_update_bits(cam->isp + ISP_CNTL,
				ISP_ENABLE | ISP_MIPI_DATA_EN, 0);
	writel(0, cam->host + CSI_RESETN);
	writel(0, cam->host + CSI_DPHY_RSTZ);
	writel(0, cam->host + CSI_PHY_SHUTDOWNZ);
	writel(0, cam->host + CSI_PHY_TEST_CTRL0);
	writel(0, cam->host + CSI_PHY_TEST_CTRL1);
	csi_update(cam->clkrst + P4_CSI_RESETS, P4_CSI_RESET_MASK,
		   P4_CSI_RESET_MASK);
	csi_update(cam->clkrst + P4_CSI_RESETS, P4_CSI_RESET_MASK, 0);
	cam->receiver_on = false;
}

static inline struct p4_buf *to_buf(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct p4_buf, vb);
}

static int buffer_invalidate(struct vb2_buffer *vb)
{
	struct p4_mem *m = vb->planes[0].mem_priv;

	return esp32p4_media_buffer_invalidate(&m->storage);
}

static void mem_put(void *priv)
{
	struct p4_mem *m = priv;

	if (refcount_dec_and_test(&m->refs)) {
		struct p4_cam *cam = m->cam;

		mutex_lock(&cam->pool_lock);
		__clear_bit(m->slot, &cam->allocated);
		cam->capture_dma[m->slot] = 0;
		mutex_unlock(&cam->pool_lock);
		if (!READ_ONCE(cam->dma_stuck) || READ_ONCE(cam->dma_slot) != m->slot)
			esp32p4_media_buffer_free(&m->storage);
		kfree(m);
	}
}

static void *mem_alloc(struct vb2_buffer *vb, struct device *dev,
		       unsigned long size)
{
	struct p4_cam *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct p4_mem *m;
	unsigned int slot;
	int ret;

	if (size != PAGE_ALIGN(BYTES) || size > SLOT)
		return ERR_PTR(-EINVAL);
	m = kzalloc(sizeof(*m), GFP_KERNEL);
	if (!m)
		return ERR_PTR(-ENOMEM);

	mutex_lock(&cam->pool_lock);
	slot = find_first_zero_bit(&cam->allocated, 2);
	if (slot == 2) {
		ret = -ENOMEM;
		goto out_unlock;
	}
	ret = esp32p4_media_buffer_alloc(&m->storage, size, true);
	if (ret)
		goto out_unlock;
	if (vb->memory == VB2_MEMORY_MMAP) {
		ret = esp32p4_media_buffer_zero(&m->storage);
		if (ret) {
			esp32p4_media_buffer_free(&m->storage);
			goto out_unlock;
		}
	}
	cam->capture_dma[slot] = (dma_addr_t)m->storage.vaddr;
	__set_bit(slot, &cam->allocated);
	mutex_unlock(&cam->pool_lock);
	m->cam = cam;
	m->slot = slot;
	refcount_set(&m->refs, 1);
	m->handler.refcount = &m->refs;
	m->handler.put = mem_put;
	m->handler.arg = m;
	return m;

out_unlock:
	mutex_unlock(&cam->pool_lock);
	kfree(m);
	return ERR_PTR(ret);
}

static void *mem_vaddr(struct vb2_buffer *vb, void *priv)
{
	return ((struct p4_mem *)priv)->storage.vaddr;
}

static unsigned int mem_users(void *priv)
{
	return refcount_read(&((struct p4_mem *)priv)->refs);
}

static int mem_mmap(void *priv, struct vm_area_struct *vma)
{
	struct p4_mem *m = priv;
	unsigned long pfn;
	int ret;

	if ((vma->vm_flags & (VM_WRITE | VM_EXEC)) || vma->vm_pgoff ||
	    !(vma->vm_flags & VM_SHARED) ||
	    vma->vm_end - vma->vm_start != PAGE_ALIGN(BYTES))
		return -EINVAL;
	if (!m->storage.first || m->storage.size != PAGE_ALIGN(BYTES))
		return -EINVAL;
	pfn = page_to_pfn(m->storage.first);

	vm_flags_clear(vma, VM_MAYWRITE | VM_MAYEXEC);
	vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);
	ret = remap_pfn_range(vma, vma->vm_start, pfn, PAGE_ALIGN(BYTES),
			      vma->vm_page_prot);
	if (ret)
		return ret;
	vma->vm_ops = &vb2_common_vm_ops;
	vma->vm_private_data = &m->handler;
	vma->vm_ops->open(vma);
	return 0;
}

static struct sg_table *csi_map_dmabuf(struct dma_buf_attachment *attachment,
				       enum dma_data_direction dir)
{
	struct p4_mem *m = attachment->dmabuf->priv;
	struct sg_table *sgt;
	int ret;

	if (dir != DMA_TO_DEVICE)
		return ERR_PTR(-EPERM);
	if (!m->storage.first || m->storage.size != PAGE_ALIGN(BYTES))
		return ERR_PTR(-EINVAL);

	sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt)
		return ERR_PTR(-ENOMEM);
	ret = sg_alloc_table(sgt, 1, GFP_KERNEL);
	if (ret)
		goto free_table;
	sg_set_page(sgt->sgl, m->storage.first, PAGE_ALIGN(BYTES), 0);
	ret = dma_map_sgtable(attachment->dev, sgt, dir, DMA_ATTR_SKIP_CPU_SYNC);
	if (!ret)
		return sgt;
	sg_free_table(sgt);
free_table:
	kfree(sgt);
	return ERR_PTR(ret);
}

static void csi_unmap_dmabuf(struct dma_buf_attachment *attachment,
			     struct sg_table *sgt, enum dma_data_direction dir)
{
	dma_unmap_sgtable(attachment->dev, sgt, dir, DMA_ATTR_SKIP_CPU_SYNC);
	sg_free_table(sgt);
	kfree(sgt);
}

static int csi_mmap_dmabuf(struct dma_buf *dmabuf, struct vm_area_struct *vma)
{
	return mem_mmap(dmabuf->priv, vma);
}

static void csi_release_dmabuf(struct dma_buf *dmabuf)
{
	struct p4_mem *m = dmabuf->priv;
	struct device *video = &m->cam->video.dev;

	mem_put(m);
	put_device(video);
}

static const struct dma_buf_ops csi_dmabuf_ops = {
	.map_dma_buf = csi_map_dmabuf,
	.unmap_dma_buf = csi_unmap_dmabuf,
	.mmap = csi_mmap_dmabuf,
	.release = csi_release_dmabuf,
};

static struct dma_buf *csi_get_dmabuf(struct vb2_buffer *vb, void *priv,
				      unsigned long flags)
{
	struct p4_mem *m = priv;
	DEFINE_DMA_BUF_EXPORT_INFO(exp);
	struct dma_buf *dmabuf;

	if (!m->cam->can_mmap || (flags & O_ACCMODE) != O_RDONLY)
		return ERR_PTR(-EINVAL);

	exp.ops = &csi_dmabuf_ops;
	exp.size = PAGE_ALIGN(BYTES);
	exp.flags = O_RDONLY;
	exp.priv = m;
	get_device(&m->cam->video.dev);
	refcount_inc(&m->refs);
	dmabuf = dma_buf_export(&exp);
	if (IS_ERR(dmabuf)) {
		struct device *video = &m->cam->video.dev;

		mem_put(m);
		put_device(video);
	}
	return dmabuf;
}

static const struct vb2_mem_ops memory_ops = {
	.alloc = mem_alloc,
	.put = mem_put,
	.vaddr = mem_vaddr,
	.num_users = mem_users,
	.get_dmabuf = csi_get_dmabuf,
	.mmap = mem_mmap,
};

static int setup(struct vb2_queue *q, unsigned int *nb, unsigned int *np,
		 unsigned int sizes[], struct device *devs[])
{
	if (*np)
		return *np == 1 && sizes[0] >= BYTES ? 0 : -EINVAL;
	*nb = clamp_t(unsigned int, *nb, 1, 2);
	*np = 1;
	sizes[0] = BYTES;
	return 0;
}

static int prepare(struct vb2_buffer *vb)
{
	int ret;

	if (vb2_plane_size(vb, 0) < BYTES)
		return -EINVAL;
	ret = buffer_invalidate(vb);
	if (ret)
		return ret;
	vb2_set_plane_payload(vb, 0, BYTES);
	return 0;
}

static void finish(struct vb2_buffer *vb)
{
	if (vb->state == VB2_BUF_STATE_ERROR || buffer_invalidate(vb)) {
		vb2_set_plane_payload(vb, 0, 0);
		to_vb2_v4l2_buffer(vb)->flags |= V4L2_BUF_FLAG_ERROR;
	}
}

static void enqueue(struct vb2_buffer *vb)
{
	struct p4_cam *cam = vb2_get_drv_priv(vb->vb2_queue);
	unsigned long flags;

	spin_lock_irqsave(&cam->lock, flags);
	list_add_tail(&to_buf(vb)->list, &cam->pending);
	spin_unlock_irqrestore(&cam->lock, flags);
}

static unsigned int next_slot(struct p4_cam *cam)
{
	struct p4_mem *m;

	cam->active = NULL;
	if (list_empty(&cam->pending))
		return DISCARD;
	cam->active = list_first_entry(&cam->pending, struct p4_buf, list);
	list_del(&cam->active->list);
	m = cam->active->vb.vb2_buf.planes[0].mem_priv;
	return m->slot;
}

static void return_buffers(struct p4_cam *cam, enum vb2_buffer_state state)
{
	struct p4_buf *buf, *tmp;

	if (cam->active) {
		vb2_buffer_done(&cam->active->vb.vb2_buf, state);
		cam->active = NULL;
	}
	list_for_each_entry_safe(buf, tmp, &cam->pending, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
}

static int csi_configure_sensor(struct p4_cam *cam)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.pad = 0,
		.format = {
			.width = WIDTH,
			.height = HEIGHT,
			.code = MEDIA_BUS_FMT_SBGGR10_1X10,
			.field = V4L2_FIELD_NONE,
			.colorspace = V4L2_COLORSPACE_RAW,
		},
	};
	int ret;

	if (!cam->sensor)
		return -ENODEV;

	ret = v4l2_subdev_call(cam->sensor, pad, set_fmt, NULL, &fmt);
	if (ret && ret != -ENOIOCTLCMD)
		return ret;
	return 0;
}

static int start(struct vb2_queue *q, unsigned int count)
{
	struct p4_cam *cam = vb2_get_drv_priv(q);
	unsigned long flags;
	int ret;

	if (cam->disconnected || READ_ONCE(cam->dma_stuck) || !cam->sensor) {
		spin_lock_irqsave(&cam->lock, flags);
		return_buffers(cam, VB2_BUF_STATE_QUEUED);
		spin_unlock_irqrestore(&cam->lock, flags);
		return cam->disconnected ? -ENODEV : -EIO;
	}
	ret = esp32p4_media_buffer_alloc(&cam->discard, BYTES, true);
	if (ret) {
		spin_lock_irqsave(&cam->lock, flags);
		return_buffers(cam, VB2_BUF_STATE_QUEUED);
		spin_unlock_irqrestore(&cam->lock, flags);
		return ret;
	}
	ret = csi_configure_sensor(cam);
	if (ret)
		goto fail;
	/*
	 * Upstream ov5647 powers down after probe via runtime PM; resume it so
	 * ov5647_power_on() enables OE and drives LP-11 before receiver init.
	 */
	ret = pm_runtime_resume_and_get(cam->sensor->dev);
	if (ret < 0)
		goto fail;
	cam->sensor_powered = true;
	csi_receiver_init(cam);
	/*
	 * Upstream ov5647 writes 0x0100=1 inside ov5647_set_mode() and then
	 * updates MIPI_CTRL00/PAD_OUT. Start the sensor before enabling the
	 * CSI bridge so the bridge does not latch a partial reset/mode frame.
	 */
	ret = v4l2_subdev_call(cam->sensor, video, s_stream, 1);
	if (ret)
		goto fail;
	cam->sensor_streaming = true;
	spin_lock_irqsave(&cam->lock, flags);
	cam->sequence = 0;
	cam->running = true;
	writel(U32_MAX, cam->bridge + CSI_BRG_INT_CLR);
	csi_dma_arm(cam, next_slot(cam));
	writel(1, cam->bridge + CSI_BRG_ENABLE);
	spin_unlock_irqrestore(&cam->lock, flags);
	return 0;
fail:
	spin_lock_irqsave(&cam->lock, flags);
	cam->running = false;
	csi_receiver_stop(cam);
	return_buffers(cam, VB2_BUF_STATE_QUEUED);
	spin_unlock_irqrestore(&cam->lock, flags);
	if (cam->sensor_streaming) {
		v4l2_subdev_call(cam->sensor, video, s_stream, 0);
		cam->sensor_streaming = false;
	}
	if (cam->sensor_powered) {
		pm_runtime_put_sync(cam->sensor->dev);
		cam->sensor_powered = false;
	}
	synchronize_irq(cam->irq);
	if (!READ_ONCE(cam->dma_stuck) || READ_ONCE(cam->dma_slot) != DISCARD)
		esp32p4_media_buffer_free(&cam->discard);
	return ret;
}

static void stop(struct vb2_queue *q)
{
	struct p4_cam *cam = vb2_get_drv_priv(q);
	unsigned long flags;
	int ret;

	if (!cam->disconnected && cam->sensor && cam->sensor_streaming) {
		ret = v4l2_subdev_call(cam->sensor, video, s_stream, 0);
		if (ret && ret != -ENOIOCTLCMD)
			dev_warn(cam->dev, "could not stop sensor stream: %d\n", ret);
		cam->sensor_streaming = false;
	}
	spin_lock_irqsave(&cam->lock, flags);
	cam->running = false;
	csi_receiver_stop(cam);
	return_buffers(cam, VB2_BUF_STATE_ERROR);
	spin_unlock_irqrestore(&cam->lock, flags);
	if (!cam->disconnected && cam->sensor && cam->sensor_powered) {
		pm_runtime_put_sync(cam->sensor->dev);
		cam->sensor_powered = false;
	}
	if (!cam->disconnected)
		synchronize_irq(cam->irq);
	if (!READ_ONCE(cam->dma_stuck) || READ_ONCE(cam->dma_slot) != DISCARD)
		esp32p4_media_buffer_free(&cam->discard);
}

static const struct vb2_ops queue_ops = {
	.queue_setup = setup,
	.buf_prepare = prepare,
	.buf_finish = finish,
	.buf_queue = enqueue,
	.start_streaming = start,
	.stop_streaming = stop,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

static irqreturn_t camera_irq(int irq, void *data)
{
	struct p4_cam *cam = data;
	struct p4_buf *done;
	unsigned long flags;
	void __iomem *ch = cam->dma + DW_GDMA_CH_BASE(CSI_DMA_CH);
	u32 status;

	spin_lock_irqsave(&cam->lock, flags);
	if (!cam->running) {
		spin_unlock_irqrestore(&cam->lock, flags);
		return IRQ_NONE;
	}
	status = esp32p4_dw_gdma_ch_irq_status(ch);
	if (!(status & CSI_DMA_EVENTS)) {
		spin_unlock_irqrestore(&cam->lock, flags);
		return IRQ_NONE;
	}
	esp32p4_dw_gdma_ch_irq_clear(ch, status);
	(void)esp32p4_dw_gdma_ch_irq_status(ch);
	done = cam->active;
	cam->active = NULL;
	if (status & CSI_DMA_ERRORS) {
		dev_err_ratelimited(cam->dev, "CSI VDMA failure: %#x\n", status);
		goto error;
	}
	cam->frames++;
	if (!done) {
		cam->dropped++;
	} else {
		done->vb.sequence = cam->sequence;
		done->vb.field = V4L2_FIELD_NONE;
		done->vb.vb2_buf.timestamp = ktime_get_ns();
	}
	cam->sequence++;
	csi_dma_arm(cam, next_slot(cam));
	if (done)
		vb2_buffer_done(&done->vb.vb2_buf, VB2_BUF_STATE_DONE);
	spin_unlock_irqrestore(&cam->lock, flags);
	return IRQ_HANDLED;
error:
	cam->errors++;
	cam->running = false;
	csi_receiver_stop(cam);
	if (done)
		vb2_buffer_done(&done->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	return_buffers(cam, VB2_BUF_STATE_ERROR);
	vb2_queue_error(&cam->queue);
	spin_unlock_irqrestore(&cam->lock, flags);
	return IRQ_HANDLED;
}

static int querycap(struct file *file, void *fh, struct v4l2_capability *c)
{
	struct p4_cam *cam = video_drvdata(file);

	strscpy(c->driver, "espressif-csi", sizeof(c->driver));
	strscpy(c->card, "ESP32-P4 MIPI CSI ISP", sizeof(c->card));
	snprintf(c->bus_info, sizeof(c->bus_info), "platform:%s",
		 dev_name(cam->dev));
	return 0;
}

static int enumfmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_RGB565;
	return 0;
}

static int format(struct file *file, void *fh, struct v4l2_format *f)
{
	f->fmt.pix = (struct v4l2_pix_format) {
		.width = WIDTH,
		.height = HEIGHT,
		.pixelformat = V4L2_PIX_FMT_RGB565,
		.field = V4L2_FIELD_NONE,
		.bytesperline = WIDTH * 2,
		.sizeimage = BYTES,
		.colorspace = V4L2_COLORSPACE_SRGB,
	};
	return 0;
}

static int setfmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct p4_cam *cam = video_drvdata(file);

	return vb2_is_busy(&cam->queue) ? -EBUSY : format(file, fh, f);
}

static int framesize(struct file *file, void *fh, struct v4l2_frmsizeenum *f)
{
	if (f->index || f->pixel_format != V4L2_PIX_FMT_RGB565)
		return -EINVAL;
	f->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	f->discrete.width = WIDTH;
	f->discrete.height = HEIGHT;
	return 0;
}

static int frameintervals(struct file *file, void *fh,
			  struct v4l2_frmivalenum *f)
{
	if (f->index || f->pixel_format != V4L2_PIX_FMT_RGB565 ||
	    f->width != WIDTH || f->height != HEIGHT)
		return -EINVAL;
	f->type = V4L2_FRMIVAL_TYPE_DISCRETE;
	f->discrete.numerator = 1;
	f->discrete.denominator = CSI_FPS;
	return 0;
}

static int g_parm(struct file *file, void *fh, struct v4l2_streamparm *sp)
{
	if (sp->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	sp->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
	sp->parm.capture.timeperframe.numerator = 1;
	sp->parm.capture.timeperframe.denominator = CSI_FPS;
	sp->parm.capture.readbuffers = 2;
	return 0;
}

static int g_selection(struct file *file, void *fh, struct v4l2_selection *s)
{
	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		s->r = (struct v4l2_rect) { 0, 0, WIDTH, HEIGHT };
		return 0;
	default:
		return -EINVAL;
	}
}

static int input_enum(struct file *file, void *fh, struct v4l2_input *in)
{
	struct p4_cam *cam = video_drvdata(file);

	if (in->index)
		return -EINVAL;
	in->type = V4L2_INPUT_TYPE_CAMERA;
	strscpy(in->name, cam->sensor ? cam->sensor->name : "CSI Camera",
		sizeof(in->name));
	return 0;
}

static int input_get(struct file *file, void *fh, unsigned int *i)
{
	*i = 0;
	return 0;
}

static int input_set(struct file *file, void *fh, unsigned int i)
{
	return i ? -EINVAL : 0;
}

static const struct v4l2_ioctl_ops ioctl_ops = {
	.vidioc_querycap = querycap,
	.vidioc_enum_fmt_vid_cap = enumfmt,
	.vidioc_g_fmt_vid_cap = format,
	.vidioc_try_fmt_vid_cap = format,
	.vidioc_s_fmt_vid_cap = setfmt,
	.vidioc_enum_framesizes = framesize,
	.vidioc_enum_frameintervals = frameintervals,
	.vidioc_g_parm = g_parm,
	.vidioc_g_selection = g_selection,
	.vidioc_enum_input = input_enum,
	.vidioc_g_input = input_get,
	.vidioc_s_input = input_set,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static const struct v4l2_file_operations file_ops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.read = vb2_fop_read,
	.poll = vb2_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
};

static void release_video(struct video_device *vdev)
{
	struct p4_cam *cam = container_of(vdev, struct p4_cam, video);

	v4l2_ctrl_handler_free(&cam->ctrl_handler);
	v4l2_device_unregister(&cam->v4l2);
	kfree(cam);
}

static int csi_notify_bound(struct v4l2_async_notifier *notifier,
			    struct v4l2_subdev *sd,
			    struct v4l2_async_connection *asc)
{
	struct p4_cam *cam = container_of(notifier, struct p4_cam, notifier);

	cam->sensor = sd;
	dev_info(cam->dev, "bound V4L2 sensor subdev %s\n", sd->name);
	return 0;
}

static int csi_notify_complete(struct v4l2_async_notifier *notifier)
{
	struct p4_cam *cam = container_of(notifier, struct p4_cam, notifier);
	int ret;

	ret = v4l2_device_register_subdev_nodes(&cam->v4l2);
	if (ret)
		return ret;

	if (cam->sensor && cam->sensor->ctrl_handler) {
		ret = v4l2_ctrl_add_handler(&cam->ctrl_handler,
					    cam->sensor->ctrl_handler,
					    NULL, true);
		if (ret)
			return ret;
	}

	ret = csi_configure_sensor(cam);
	if (ret)
		dev_warn(cam->dev, "initial sensor format setup failed: %d\n", ret);

	ret = video_register_device(&cam->video, VFL_TYPE_VIDEO, -1);
	if (ret)
		return ret;
	cam->video_registered = true;
	dev_info(cam->dev, "registered /dev/%s (%ux%u RGB565, %d fps, IRQ %d)\n",
		 video_device_node_name(&cam->video), WIDTH, HEIGHT, CSI_FPS,
		 cam->irq);
	return 0;
}

static void csi_notify_unbind(struct v4l2_async_notifier *notifier,
			      struct v4l2_subdev *sd,
			      struct v4l2_async_connection *asc)
{
	struct p4_cam *cam = container_of(notifier, struct p4_cam, notifier);

	mutex_lock(&cam->mutex);
	if (cam->running)
		stop(&cam->queue);
	cam->sensor = NULL;
	mutex_unlock(&cam->mutex);
}

static const struct v4l2_async_notifier_operations csi_notify_ops = {
	.bound = csi_notify_bound,
	.complete = csi_notify_complete,
	.unbind = csi_notify_unbind,
};

static int camera_link_display(struct device *dev)
{
	struct device_node *np;
	struct platform_device *supplier;
	struct device_link *link;
	int ret = -EPROBE_DEFER;

	np = of_parse_phandle(dev->of_node, "espressif,mipi-supplier", 0);
	if (!np)
		return -EINVAL;
	supplier = of_find_device_by_node(np);
	of_node_put(np);
	if (!supplier)
		return -EPROBE_DEFER;

	if (!device_trylock(&supplier->dev))
		goto put_supplier;
	if (!device_is_bound(&supplier->dev))
		goto unlock_supplier;

	link = device_link_add(dev, &supplier->dev, DL_FLAG_AUTOREMOVE_CONSUMER);
	if (!link)
		ret = -EINVAL;
	else if (READ_ONCE(link->status) == DL_STATE_CONSUMER_PROBE)
		ret = 0;

unlock_supplier:
	device_unlock(&supplier->dev);
put_supplier:
	put_device(&supplier->dev);
	return ret;
}

static void __iomem *csi_ioremap_shared(struct platform_device *pdev,
					const char *name,
					resource_size_t min_size)
{
	struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	if (!res || resource_size(res) < min_size)
		return NULL;
	/* Non-exclusive mapping: isp/clkrst/vdma are shared across blocks. */
	return devm_ioremap(&pdev->dev, res->start, resource_size(res));
}

static int csi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct fwnode_handle *ep;
	struct v4l2_async_connection *asc;
	struct reset_control *isp_reset;
	struct clk *isp_clk;
	struct p4_cam *cam;
	int ret;

	cam = kzalloc(sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	cam->dev = dev;
	mutex_init(&cam->mutex);
	mutex_init(&cam->pool_lock);
	spin_lock_init(&cam->lock);
	INIT_LIST_HEAD(&cam->pending);
	platform_set_drvdata(pdev, cam);

	ret = devm_esp32p4_mipi_fabric_get(dev);
	if (ret == -ENOENT)
		ret = camera_link_display(dev);
	if (ret)
		goto err_free;

	isp_clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(isp_clk)) {
		ret = PTR_ERR(isp_clk);
		goto err_free;
	}
	isp_reset = devm_reset_control_get_shared(dev, NULL);
	if (IS_ERR(isp_reset)) {
		ret = PTR_ERR(isp_reset);
		goto err_free;
	}
	ret = reset_control_reset(isp_reset);
	if (ret)
		goto err_free;

	cam->host = csi_ioremap_shared(pdev, "host", 0x800);
	cam->bridge = csi_ioremap_shared(pdev, "bridge", 0x800);
	cam->isp = csi_ioremap_shared(pdev, "isp", 0x1000);
	cam->clkrst = csi_ioremap_shared(pdev, "clkrst", 0x1000);
	cam->dma = csi_ioremap_shared(pdev, "vdma", sizeof(*cam->dma));
	if (!cam->host || !cam->bridge || !cam->isp || !cam->clkrst || !cam->dma) {
		ret = -ENODEV;
		goto err_free;
	}

	cam->irq = platform_get_irq(pdev, 0);
	if (cam->irq < 0) {
		ret = cam->irq;
		goto err_free;
	}

	cam->can_mmap = true;
	ret = v4l2_ctrl_handler_init(&cam->ctrl_handler, 8);
	if (ret)
		goto err_free;
	cam->v4l2.ctrl_handler = &cam->ctrl_handler;

	ret = v4l2_device_register(dev, &cam->v4l2);
	if (ret)
		goto err_ctrl;

	cam->queue = (struct vb2_queue) {
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
		.io_modes = VB2_READ | VB2_MMAP,
		.drv_priv = cam,
		.buf_struct_size = sizeof(struct p4_buf),
		.ops = &queue_ops,
		.mem_ops = &memory_ops,
		.lock = &cam->mutex,
		.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC,
		.dev = dev,
		.min_queued_buffers = 1,
	};
	ret = vb2_queue_init(&cam->queue);
	if (ret)
		goto err_v4l2;

	cam->video = (struct video_device) {
		.fops = &file_ops,
		.ioctl_ops = &ioctl_ops,
		.v4l2_dev = &cam->v4l2,
		.ctrl_handler = &cam->ctrl_handler,
		.queue = &cam->queue,
		.lock = &cam->mutex,
		.release = release_video,
		.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_READWRITE |
			       V4L2_CAP_STREAMING,
	};
	strscpy(cam->video.name, "espressif-csi", sizeof(cam->video.name));
	video_set_drvdata(&cam->video, cam);

	ret = devm_request_irq(dev, cam->irq, camera_irq, IRQF_SHARED,
			       "espressif-csi", cam);
	if (ret)
		goto err_v4l2;

	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(dev), 0, 0,
					     FWNODE_GRAPH_ENDPOINT_NEXT);
	if (!ep) {
		ret = dev_err_probe(dev, -ENODEV, "missing CSI sensor endpoint\n");
		goto err_v4l2;
	}

	v4l2_async_nf_init(&cam->notifier, &cam->v4l2);
	asc = v4l2_async_nf_add_fwnode_remote(&cam->notifier, ep,
					      struct v4l2_async_connection);
	fwnode_handle_put(ep);
	if (IS_ERR(asc)) {
		ret = PTR_ERR(asc);
		goto err_nf_cleanup;
	}

	cam->notifier.ops = &csi_notify_ops;
	ret = v4l2_async_nf_register(&cam->notifier);
	if (ret)
		goto err_nf_cleanup;
	return 0;

err_nf_cleanup:
	v4l2_async_nf_cleanup(&cam->notifier);
err_v4l2:
	v4l2_device_unregister(&cam->v4l2);
err_ctrl:
	v4l2_ctrl_handler_free(&cam->ctrl_handler);
err_free:
	kfree(cam);
	return dev_err_probe(dev, ret, "CSI probe failed\n");
}

static void csi_remove(struct platform_device *pdev)
{
	struct p4_cam *cam = platform_get_drvdata(pdev);

	v4l2_async_nf_unregister(&cam->notifier);
	v4l2_async_nf_cleanup(&cam->notifier);
	mutex_lock(&cam->mutex);
	stop(&cam->queue);
	cam->disconnected = true;
	vb2_queue_error(&cam->queue);
	v4l2_device_disconnect(&cam->v4l2);
	mutex_unlock(&cam->mutex);
	if (cam->video_registered)
		video_unregister_device(&cam->video);
	else
		release_video(&cam->video);
}

static const struct of_device_id csi_of_match[] = {
	{ .compatible = "espressif,esp32p4-csi" },
	{ }
};
MODULE_DEVICE_TABLE(of, csi_of_match);

static struct platform_driver csi_driver = {
	.driver = {
		.name = "espressif-csi",
		.of_match_table = csi_of_match,
	},
	.probe = csi_probe,
	.remove = csi_remove,
};
module_platform_driver(csi_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("ESP32-P4 standard V4L2 MIPI CSI-2 / ISP capture driver");
MODULE_IMPORT_NS("DMA_BUF");
