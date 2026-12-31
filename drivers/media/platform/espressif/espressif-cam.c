// SPDX-License-Identifier: GPL-2.0-only
/*
 * Espressif ESP32-P4 / ESP32-S31 LCD_CAM DVP Camera V4L2 Capture Driver.
 *
 * Unified driver for the shared LCD_CAM parallel camera interface (TRM
 * ESP32-P4 rev1.3 ch.37 / ESP32-S31 ch.39) over AXI-GDMA. Parallel RGB LCD
 * output is handled separately by drivers/gpu/drm/espressif/espressif-rgb-drm.c.
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/genalloc.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-memops.h>
#include <media/videobuf2-v4l2.h>
#if IS_ENABLED(CONFIG_ESP32P4_MMU)
#include <linux/highmem.h>
#include <asm/esp32p4_mmu.h>
#endif

/* LCD_CAM DVP registers (shared between ESP32-P4 and ESP32-S31). */
#define LCDCAM_CAM_CTRL		0x04
#define CAM_UPDATE_REG		BIT(4)
#define CAM_VS_EOF_EN		BIT(8)

#define LCDCAM_CAM_CTRL1	0x08
#define CAM_2BYTE_EN		BIT(24)
#define CAM_START		BIT(29)
#define CAM_RESET		BIT(30)
#define CAM_AFIFO_RESET		BIT(31)

#define LCDCAM_CAM_RGB_YUV	0x0c

#define LCDCAM_INT_ENA		0x64
#define LCDCAM_INT_ST		0x6c
#define LCDCAM_INT_CLR		0x70
#define CAM_VSYNC_INT		BIT(2)
#define CAM_HS_INT		BIT(3)
#define CAM_OVERFLOW_INT	BIT(5)
#define CAM_ALL_INTS		(CAM_VSYNC_INT | CAM_HS_INT | CAM_OVERFLOW_INT)

#define CAM_MIN_DIM		16
#define CAM_MAX_DIM		1280

struct espressif_cam_cfg {
	const char *name;
	const char *card;
	const char *clk_name;
	u32 default_w;
	u32 default_h;
	bool has_p4_pool;
	bool reset_on_streamon;
};

struct espressif_cam_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct espressif_cam {
	struct kref ref;
	struct device *dev;
	const struct espressif_cam_cfg *cfg;
	void __iomem *base;
	struct clk *clk;
	struct reset_control *reset;
	struct dma_chan *rx;
	int irq;

	struct v4l2_device v4l2;
	struct video_device video;
	struct vb2_queue queue;
	struct mutex lock;
	spinlock_t slock;

	struct v4l2_pix_format fmt;
	struct list_head buf_list;
	struct espressif_cam_buf *active;
	bool streaming;
	u32 sequence;
	u32 bus_width;
	u32 vsync_count;
	u32 overflow_count;

	struct gen_pool *cam_pool;
	struct resource cam_region;
};

static void espressif_cam_put(void *data);

#if IS_ENABLED(CONFIG_ESP32P4_MMU) && IS_ENABLED(CONFIG_HIGHMEM)
struct espressif_cam_pool_buf {
	struct espressif_cam *cam;
	dma_addr_t dma;
	size_t size;
	struct vb2_vmarea_handler handler;
	refcount_t refs;
};

/*
 * On ESP32-P4, LCD_CAM AXI transfers address the external RAM aperture directly.
 * Claim a dedicated no-map upper PSRAM extent and install identity slots for
 * the lifetime of each buffer.
 */
static int espressif_cam_pool_init(struct espressif_cam *cam)
{
	struct device *dev = cam->dev;
	struct resource res;
	struct gen_pool *pool;
	int ret;

	if (cam->cam_pool)
		return 0;
	ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &res);
	if (ret)
		return dev_err_probe(dev, ret,
				     "LCD_CAM requires an upper PSRAM memory-region\n");
	if (!esp32p4_mmu_media_is_high(res.start, resource_size(&res)) ||
	    resource_size(&res) < PAGE_SIZE)
		return dev_err_probe(dev, -EINVAL,
				     "LCD_CAM pool %pR is not a reserved upper PSRAM range\n",
				     &res);

	pool = gen_pool_create(PAGE_SHIFT, dev_to_node(dev));
	if (!pool)
		return -ENOMEM;
	if (!request_mem_region(res.start, resource_size(&res), dev_name(dev))) {
		ret = -EBUSY;
		goto destroy_pool;
	}
	ret = gen_pool_add(pool, res.start, resource_size(&res), dev_to_node(dev));
	if (ret)
		goto release_region;
	cam->cam_region = res;
	cam->cam_pool = pool;
	return 0;

release_region:
	release_mem_region(res.start, resource_size(&res));
destroy_pool:
	gen_pool_destroy(pool);
	return ret;
}

static int espressif_cam_pool_sync(struct espressif_cam_pool_buf *buf, bool device)
{
	int ret;

	if (!device)
		dma_rmb();
	esp32p4_mmu_flush_dcache_folio(PHYS_PFN(buf->dma),
				       buf->size >> PAGE_SHIFT);
	if (device) {
		ret = esp32p4_vm_cache_wb_inval(buf->dma, buf->size);
		dma_wmb();
	} else {
		ret = esp32p4_vm_cache_invalidate(buf->dma, buf->size);
	}
	return ret;
}

static void espressif_cam_pool_put(void *priv)
{
	struct espressif_cam_pool_buf *buf = priv;
	struct espressif_cam *cam = buf->cam;

	if (!refcount_dec_and_test(&buf->refs))
		return;
	esp32p4_mmu_unmap_media(buf->dma, buf->size);
	gen_pool_free(cam->cam_pool, buf->dma, buf->size);
	kfree(buf);
	espressif_cam_put(cam);
}

static void *espressif_cam_pool_alloc(struct vb2_buffer *vb, struct device *dev,
				      unsigned long size)
{
	struct espressif_cam *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct espressif_cam_pool_buf *buf;
	unsigned long addr;
	int ret;

	if (!size || !PAGE_ALIGNED(size))
		return ERR_PTR(-EINVAL);
	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return ERR_PTR(-ENOMEM);
	addr = gen_pool_alloc(cam->cam_pool, size);
	if (!addr) {
		ret = -ENOMEM;
		goto free_buf;
	}
	ret = esp32p4_mmu_map_media(addr, size);
	if (ret)
		goto free_extent;

	buf->cam = cam;
	buf->dma = addr;
	buf->size = size;
	memset((void *)addr, 0, size);
	ret = espressif_cam_pool_sync(buf, true);
	if (ret)
		goto unmap;
	kref_get(&cam->ref);
	refcount_set(&buf->refs, 1);
	buf->handler = (struct vb2_vmarea_handler) {
		.refcount = &buf->refs,
		.put = espressif_cam_pool_put,
		.arg = buf,
	};
	return buf;

unmap:
	esp32p4_mmu_unmap_media(addr, size);
free_extent:
	gen_pool_free(cam->cam_pool, addr, size);
free_buf:
	kfree(buf);
	return ERR_PTR(ret);
}

static void *espressif_cam_pool_vaddr(struct vb2_buffer *vb, void *priv)
{
	return (void *)(unsigned long)((struct espressif_cam_pool_buf *)priv)->dma;
}

static void *espressif_cam_pool_cookie(struct vb2_buffer *vb, void *priv)
{
	return &((struct espressif_cam_pool_buf *)priv)->dma;
}

static unsigned int espressif_cam_pool_users(void *priv)
{
	return refcount_read(&((struct espressif_cam_pool_buf *)priv)->refs);
}

static struct page *espressif_cam_pool_page(struct espressif_cam_pool_buf *buf,
					    unsigned long offset)
{
	unsigned long pfn = PHYS_PFN(buf->dma + offset);
	struct page *page;

	if (offset >= buf->size || !pfn_valid(pfn))
		return NULL;
	page = pfn_to_page(pfn);
	return PageReserved(page) ? page : NULL;
}

static int espressif_cam_pool_mmap(void *priv, struct vm_area_struct *vma)
{
	struct espressif_cam_pool_buf *buf = priv;
	unsigned long n = vma_pages(vma);
	struct page **pages;
	unsigned long i;
	int ret = -EINVAL;

	if (vma->vm_pgoff || n > buf->size >> PAGE_SHIFT ||
	    !(vma->vm_flags & VM_SHARED) || (vma->vm_flags & VM_EXEC))
		return -EINVAL;
	pages = kcalloc(n, sizeof(*pages), GFP_KERNEL);
	if (!pages)
		return -ENOMEM;
	for (i = 0; i < n; i++) {
		pages[i] = espressif_cam_pool_page(buf, i << PAGE_SHIFT);
		if (!pages[i])
			goto free_pages;
	}
	ret = vm_insert_pages(vma, vma->vm_start, pages, &n);
	if (ret)
		goto free_pages;

	vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);
	vm_flags_clear(vma, VM_MAYEXEC);
	vma->vm_ops = &vb2_common_vm_ops;
	vma->vm_private_data = &buf->handler;
	vma->vm_ops->open(vma);

free_pages:
	kfree(pages);
	return ret;
}

static const struct vb2_mem_ops espressif_cam_pool_ops = {
	.alloc = espressif_cam_pool_alloc,
	.put = espressif_cam_pool_put,
	.vaddr = espressif_cam_pool_vaddr,
	.cookie = espressif_cam_pool_cookie,
	.num_users = espressif_cam_pool_users,
	.mmap = espressif_cam_pool_mmap,
};

static bool espressif_cam_uses_pool(struct espressif_cam *cam)
{
	return cam->queue.mem_ops == &espressif_cam_pool_ops;
}

static int espressif_cam_sync_buf(struct espressif_cam_buf *buf, bool device)
{
	return espressif_cam_pool_sync(buf->vb.vb2_buf.planes[0].mem_priv,
				       device);
}
#else
static inline int espressif_cam_pool_init(struct espressif_cam *cam)
{
	return 0;
}

static inline bool espressif_cam_uses_pool(struct espressif_cam *cam)
{
	return false;
}

static inline int espressif_cam_sync_buf(struct espressif_cam_buf *buf,
					 bool device)
{
	return 0;
}
#endif

static const u32 espressif_cam_fmts[] = {
	V4L2_PIX_FMT_RGB565,
	V4L2_PIX_FMT_YUYV,
	V4L2_PIX_FMT_UYVY,
	V4L2_PIX_FMT_JPEG,
};

static void espressif_cam_fill_fmt(const struct espressif_cam *cam,
				   struct v4l2_pix_format *pix)
{
	bool found = false;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(espressif_cam_fmts); i++) {
		if (pix->pixelformat == espressif_cam_fmts[i]) {
			found = true;
			break;
		}
	}
	if (!found)
		pix->pixelformat = V4L2_PIX_FMT_RGB565;

	pix->width = ALIGN_DOWN(clamp_t(u32, pix->width ?: cam->cfg->default_w,
					CAM_MIN_DIM, CAM_MAX_DIM), 2);
	pix->height = ALIGN_DOWN(clamp_t(u32, pix->height ?: cam->cfg->default_h,
					 CAM_MIN_DIM, CAM_MAX_DIM), 2);
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_SRGB;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	pix->quantization = V4L2_QUANTIZATION_DEFAULT;
	pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;

	if (pix->pixelformat == V4L2_PIX_FMT_JPEG) {
		pix->bytesperline = 0;
		pix->sizeimage = max_t(u32, pix->width * pix->height, SZ_64K);
	} else {
		pix->bytesperline = pix->width * 2;
		pix->sizeimage = pix->bytesperline * pix->height;
	}
}

static void espressif_cam_hw_stop(struct espressif_cam *cam)
{
	u32 ctrl1 = readl(cam->base + LCDCAM_CAM_CTRL1);

	writel(ctrl1 & ~CAM_START, cam->base + LCDCAM_CAM_CTRL1);
	writel(CAM_VS_EOF_EN | CAM_UPDATE_REG, cam->base + LCDCAM_CAM_CTRL);
}

static int espressif_cam_arm_next_locked(struct espressif_cam *cam);

static void espressif_cam_dma_cb(void *data,
				 const struct dmaengine_result *result)
{
	struct espressif_cam *cam = data;
	struct espressif_cam_buf *buf;
	unsigned long flags;
	enum vb2_buffer_state state;
	u32 bytesused;

	spin_lock_irqsave(&cam->slock, flags);
	buf = cam->active;
	cam->active = NULL;
	if (!buf) {
		spin_unlock_irqrestore(&cam->slock, flags);
		return;
	}

	if (result && result->result != DMA_TRANS_NOERROR) {
		state = VB2_BUF_STATE_ERROR;
		bytesused = 0;
	} else {
		state = VB2_BUF_STATE_DONE;
		bytesused = cam->fmt.sizeimage;
		if (result && result->residue && result->residue < bytesused)
			bytesused -= result->residue;
	}

	if (espressif_cam_uses_pool(cam) && espressif_cam_sync_buf(buf, false)) {
		state = VB2_BUF_STATE_ERROR;
		bytesused = 0;
	}

	buf->vb.vb2_buf.timestamp = ktime_get_ns();
	buf->vb.sequence = cam->sequence++;
	buf->vb.field = V4L2_FIELD_NONE;
	vb2_set_plane_payload(&buf->vb.vb2_buf, 0, bytesused);
	vb2_buffer_done(&buf->vb.vb2_buf, state);

	if (cam->streaming && !list_empty(&cam->buf_list)) {
		if (espressif_cam_arm_next_locked(cam)) {
			espressif_cam_hw_stop(cam);
			vb2_queue_error(&cam->queue);
		}
	} else {
		espressif_cam_hw_stop(cam);
	}

	spin_unlock_irqrestore(&cam->slock, flags);
}

static int espressif_cam_arm_next_locked(struct espressif_cam *cam)
{
	struct espressif_cam_buf *buf;
	struct dma_async_tx_descriptor *desc;
	dma_addr_t dma_addr;
	dma_cookie_t cookie;
	u32 ctrl1 = (cam->bus_width == 16) ? CAM_2BYTE_EN : 0;

	lockdep_assert_held(&cam->slock);
	if (cam->active || list_empty(&cam->buf_list))
		return 0;

	buf = list_first_entry(&cam->buf_list, struct espressif_cam_buf, list);
	list_del_init(&buf->list);

	if (espressif_cam_uses_pool(cam) && espressif_cam_sync_buf(buf, true)) {
		list_add(&buf->list, &cam->buf_list);
		return -EIO;
	}

	dma_addr = vb2_dma_contig_plane_dma_addr(&buf->vb.vb2_buf, 0);
	desc = dmaengine_prep_slave_single(cam->rx, dma_addr,
					   cam->fmt.sizeimage, DMA_DEV_TO_MEM,
					   DMA_PREP_INTERRUPT | DMA_CTRL_ACK);
	if (!desc) {
		list_add(&buf->list, &cam->buf_list);
		return -EIO;
	}

	desc->callback_result = espressif_cam_dma_cb;
	desc->callback_param = cam;
	cookie = dmaengine_submit(desc);
	if (dma_submit_error(cookie)) {
		list_add(&buf->list, &cam->buf_list);
		return -EIO;
	}

	cam->active = buf;
	writel(ctrl1 | CAM_RESET | CAM_AFIFO_RESET, cam->base + LCDCAM_CAM_CTRL1);
	writel(0, cam->base + LCDCAM_CAM_RGB_YUV);
	writel(CAM_VS_EOF_EN | CAM_UPDATE_REG, cam->base + LCDCAM_CAM_CTRL);
	dma_async_issue_pending(cam->rx);
	writel(ctrl1 | CAM_START, cam->base + LCDCAM_CAM_CTRL1);
	return 0;
}

static irqreturn_t espressif_cam_irq(int irq, void *data)
{
	struct espressif_cam *cam = data;
	u32 st = readl(cam->base + LCDCAM_INT_ST) & CAM_ALL_INTS;

	if (!st)
		return IRQ_NONE;

	writel(st, cam->base + LCDCAM_INT_CLR);
	if (st & CAM_VSYNC_INT)
		cam->vsync_count++;
	if (st & CAM_OVERFLOW_INT) {
		cam->overflow_count++;
		dev_warn_ratelimited(cam->dev, "CAM RX FIFO overflow\n");
	}
	return IRQ_HANDLED;
}

/* ---------- VB2 Ops ---------- */

static int cam_queue_setup(struct vb2_queue *q, unsigned int *nbuffers,
			   unsigned int *nplanes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct espressif_cam *cam = vb2_get_drv_priv(q);

	if (*nplanes)
		return *nplanes == 1 && sizes[0] >= cam->fmt.sizeimage ? 0 : -EINVAL;
	*nplanes = 1;
	sizes[0] = cam->fmt.sizeimage;
	return 0;
}

static int cam_buf_prepare(struct vb2_buffer *vb)
{
	struct espressif_cam *cam = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < cam->fmt.sizeimage)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, cam->fmt.sizeimage);
	return 0;
}

static void cam_buf_queue(struct vb2_buffer *vb)
{
	struct espressif_cam *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct espressif_cam_buf *buf =
		container_of(to_vb2_v4l2_buffer(vb), struct espressif_cam_buf, vb);
	unsigned long flags;

	spin_lock_irqsave(&cam->slock, flags);
	list_add_tail(&buf->list, &cam->buf_list);
	if (cam->streaming && !cam->active && espressif_cam_arm_next_locked(cam)) {
		espressif_cam_hw_stop(cam);
		vb2_queue_error(&cam->queue);
	}
	spin_unlock_irqrestore(&cam->slock, flags);
}

static void cam_return_all_buffers(struct espressif_cam *cam,
				   enum vb2_buffer_state state)
{
	struct espressif_cam_buf *buf, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&cam->slock, flags);
	if (cam->active) {
		vb2_buffer_done(&cam->active->vb.vb2_buf, state);
		cam->active = NULL;
	}
	list_for_each_entry_safe(buf, tmp, &cam->buf_list, list) {
		list_del_init(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&cam->slock, flags);
}

static int cam_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct espressif_cam *cam = vb2_get_drv_priv(q);
	struct dma_slave_config cfg = {
		.direction = DMA_DEV_TO_MEM,
		.src_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES,
	};
	unsigned long flags;
	u32 ena;
	int ret;

	ret = clk_prepare_enable(cam->clk);
	if (ret)
		goto err_return;

	if (cam->reset && cam->cfg->reset_on_streamon) {
		ret = reset_control_reset(cam->reset);
		if (ret)
			goto err_clk;
	}

	ret = dmaengine_slave_config(cam->rx, &cfg);
	if (ret)
		goto err_clk;

	cam->sequence = 0;
	writel(CAM_ALL_INTS, cam->base + LCDCAM_INT_CLR);
	ena = readl(cam->base + LCDCAM_INT_ENA) | CAM_VSYNC_INT | CAM_OVERFLOW_INT;
	writel(ena, cam->base + LCDCAM_INT_ENA);

	spin_lock_irqsave(&cam->slock, flags);
	cam->streaming = true;
	ret = espressif_cam_arm_next_locked(cam);
	if (ret)
		cam->streaming = false;
	spin_unlock_irqrestore(&cam->slock, flags);

	if (ret)
		goto err_irq;
	return 0;

err_irq:
	writel(readl(cam->base + LCDCAM_INT_ENA) & ~(CAM_VSYNC_INT | CAM_OVERFLOW_INT),
	       cam->base + LCDCAM_INT_ENA);
err_clk:
	clk_disable_unprepare(cam->clk);
err_return:
	cam_return_all_buffers(cam, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void cam_stop_streaming(struct vb2_queue *q)
{
	struct espressif_cam *cam = vb2_get_drv_priv(q);
	unsigned long flags;
	u32 ena;

	spin_lock_irqsave(&cam->slock, flags);
	cam->streaming = false;
	espressif_cam_hw_stop(cam);
	ena = readl(cam->base + LCDCAM_INT_ENA) & ~(CAM_VSYNC_INT | CAM_OVERFLOW_INT);
	writel(ena, cam->base + LCDCAM_INT_ENA);
	spin_unlock_irqrestore(&cam->slock, flags);

	dmaengine_terminate_sync(cam->rx);
	if (cam->active && espressif_cam_uses_pool(cam) &&
	    espressif_cam_sync_buf(cam->active, false))
		dev_err_ratelimited(cam->dev, "DVP stop cache invalidate failed\n");
	cam_return_all_buffers(cam, VB2_BUF_STATE_ERROR);
	clk_disable_unprepare(cam->clk);
}

static const struct vb2_ops espressif_cam_vb2_ops = {
	.queue_setup = cam_queue_setup,
	.buf_prepare = cam_buf_prepare,
	.buf_queue = cam_buf_queue,
	.start_streaming = cam_start_streaming,
	.stop_streaming = cam_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

/* ---------- V4L2 IOCTLs ---------- */

static int cam_querycap(struct file *file, void *fh,
			struct v4l2_capability *cap)
{
	struct espressif_cam *cam = video_drvdata(file);

	strscpy(cap->driver, cam->cfg->name, sizeof(cap->driver));
	strscpy(cap->card, cam->cfg->card, sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 dev_name(cam->dev));
	return 0;
}

static int cam_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(espressif_cam_fmts))
		return -EINVAL;
	f->pixelformat = espressif_cam_fmts[f->index];
	return 0;
}

static int cam_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct espressif_cam *cam = video_drvdata(file);

	f->fmt.pix = cam->fmt;
	return 0;
}

static int cam_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct espressif_cam *cam = video_drvdata(file);

	espressif_cam_fill_fmt(cam, &f->fmt.pix);
	return 0;
}

static int cam_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct espressif_cam *cam = video_drvdata(file);

	if (vb2_is_busy(&cam->queue))
		return -EBUSY;
	espressif_cam_fill_fmt(cam, &f->fmt.pix);
	cam->fmt = f->fmt.pix;
	return 0;
}

static int cam_reqbufs(struct file *file, void *fh,
		       struct v4l2_requestbuffers *req)
{
	if (req->count && req->memory == V4L2_MEMORY_MMAP)
		req->flags |= V4L2_MEMORY_FLAG_NON_COHERENT;
	return vb2_ioctl_reqbufs(file, fh, req);
}

static const struct v4l2_ioctl_ops espressif_cam_ioctl_ops = {
	.vidioc_querycap = cam_querycap,
	.vidioc_enum_fmt_vid_cap = cam_enum_fmt,
	.vidioc_g_fmt_vid_cap = cam_g_fmt,
	.vidioc_try_fmt_vid_cap = cam_try_fmt,
	.vidioc_s_fmt_vid_cap = cam_s_fmt,
	.vidioc_reqbufs = cam_reqbufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations espressif_cam_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.read = vb2_fop_read,
	.poll = vb2_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
#ifndef CONFIG_MMU
	.get_unmapped_area = vb2_fop_get_unmapped_area,
#endif
};

static void espressif_cam_free(struct kref *ref)
{
	struct espressif_cam *cam = container_of(ref, struct espressif_cam, ref);

	if (cam->cam_pool) {
		gen_pool_destroy(cam->cam_pool);
		release_mem_region(cam->cam_region.start,
				   resource_size(&cam->cam_region));
	}
	put_device(cam->dev);
	kfree(cam);
}

static void espressif_cam_put(void *data)
{
	struct espressif_cam *cam = data;

	kref_put(&cam->ref, espressif_cam_free);
}

static void espressif_cam_video_release(struct video_device *video)
{
	espressif_cam_put(container_of(video, struct espressif_cam, video));
}

static const struct espressif_cam_cfg esp32s31_cam_cfg = {
	.name = "esp32s31-cam",
	.card = "ESP32-S31 LCD_CAM DVP",
	.clk_name = NULL,
	.default_w = 64,
	.default_h = 64,
	.reset_on_streamon = true,
};

static const struct espressif_cam_cfg esp32p4_cam_cfg = {
	.name = "esp32p4-cam",
	.card = "ESP32-P4 LCD_CAM DVP",
	.clk_name = "cam",
	.default_w = 320,
	.default_h = 240,
	.has_p4_pool = true,
};

static int espressif_cam_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct espressif_cam *cam;
	int ret;

	cam = kzalloc(sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	kref_init(&cam->ref);
	ret = devm_add_action_or_reset(dev, espressif_cam_put, cam);
	if (ret) {
		kfree(cam);
		return ret;
	}
	cam->dev = get_device(dev);
	cam->cfg = device_get_match_data(dev) ?: &esp32s31_cam_cfg;
	mutex_init(&cam->lock);
	spin_lock_init(&cam->slock);
	INIT_LIST_HEAD(&cam->buf_list);
	platform_set_drvdata(pdev, cam);

	cam->bus_width = 8;
	device_property_read_u32(dev, "bus-width", &cam->bus_width);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	cam->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(cam->base))
		return PTR_ERR(cam->base);

	cam->clk = devm_clk_get(dev, cam->cfg->clk_name);
	if (IS_ERR(cam->clk))
		return dev_err_probe(dev, PTR_ERR(cam->clk), "cannot get clock\n");

	cam->reset = devm_reset_control_get_optional_shared(dev, NULL);
	if (IS_ERR(cam->reset))
		return dev_err_probe(dev, PTR_ERR(cam->reset), "cannot get reset\n");
	if (cam->reset && !cam->cfg->reset_on_streamon) {
		ret = reset_control_deassert(cam->reset);
		if (ret)
			return ret;
	}

	cam->rx = dma_request_chan(dev, "rx");
	if (IS_ERR(cam->rx))
		return dev_err_probe(dev, PTR_ERR(cam->rx), "cannot get RX DMA\n");

	cam->irq = platform_get_irq(pdev, 0);
	if (cam->irq < 0) {
		ret = cam->irq;
		goto release_dma;
	}
	ret = devm_request_irq(dev, cam->irq, espressif_cam_irq, IRQF_SHARED,
			       dev_name(dev), cam);
	if (ret)
		goto release_dma;

	cam->fmt.width = cam->cfg->default_w;
	cam->fmt.height = cam->cfg->default_h;
	cam->fmt.pixelformat = V4L2_PIX_FMT_RGB565;
	espressif_cam_fill_fmt(cam, &cam->fmt);

	ret = v4l2_device_register(dev, &cam->v4l2);
	if (ret)
		goto release_dma;

	cam->queue = (struct vb2_queue) {
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
		.io_modes = VB2_MMAP | VB2_READ,
		.drv_priv = cam,
		.buf_struct_size = sizeof(struct espressif_cam_buf),
		.ops = &espressif_cam_vb2_ops,
		.mem_ops = &vb2_dma_contig_memops,
		.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC,
		.lock = &cam->lock,
		.dev = dev,
		.allow_cache_hints = 1,
	};
#if IS_ENABLED(CONFIG_ESP32P4_MMU) && IS_ENABLED(CONFIG_HIGHMEM)
	if (cam->cfg->has_p4_pool && totalhigh_pages()) {
		ret = espressif_cam_pool_init(cam);
		if (ret)
			goto unreg_v4l2;
		cam->queue.mem_ops = &espressif_cam_pool_ops;
		cam->queue.allow_cache_hints = 0;
	}
#endif
	ret = vb2_queue_init(&cam->queue);
	if (ret)
		goto unreg_v4l2;

	cam->video = (struct video_device) {
		.name = "espressif-cam",
		.vfl_dir = VFL_DIR_RX,
		.fops = &espressif_cam_fops,
		.ioctl_ops = &espressif_cam_ioctl_ops,
		.release = espressif_cam_video_release,
		.v4l2_dev = &cam->v4l2,
		.queue = &cam->queue,
		.lock = &cam->lock,
		.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING |
			       V4L2_CAP_READWRITE,
	};
	video_set_drvdata(&cam->video, cam);
	kref_get(&cam->ref);

	ret = video_register_device(&cam->video, VFL_TYPE_VIDEO, -1);
	if (ret) {
		espressif_cam_put(cam);
		goto unreg_v4l2;
	}

	dev_info(dev, "registered /dev/%s (%u-bit DVP)\n",
		 video_device_node_name(&cam->video), cam->bus_width);
	return 0;

unreg_v4l2:
	v4l2_device_unregister(&cam->v4l2);
release_dma:
	dma_release_channel(cam->rx);
	return ret;
}

static void espressif_cam_remove(struct platform_device *pdev)
{
	struct espressif_cam *cam = platform_get_drvdata(pdev);

	vb2_video_unregister_device(&cam->video);
	v4l2_device_unregister(&cam->v4l2);
	dma_release_channel(cam->rx);
}

static const struct of_device_id espressif_cam_of_match[] = {
	{ .compatible = "espressif,esp32s31-cam", .data = &esp32s31_cam_cfg },
	{ .compatible = "espressif,esp32p4-cam", .data = &esp32p4_cam_cfg },
	{ }
};
MODULE_DEVICE_TABLE(of, espressif_cam_of_match);

static struct platform_driver espressif_cam_driver = {
	.probe = espressif_cam_probe,
	.remove = espressif_cam_remove,
	.driver = {
		.name = "espressif-cam",
		.of_match_table = espressif_cam_of_match,
	},
};
module_platform_driver(espressif_cam_driver);

MODULE_DESCRIPTION("Espressif ESP32-P4 / ESP32-S31 LCD_CAM DVP V4L2 capture driver");
MODULE_LICENSE("GPL");
