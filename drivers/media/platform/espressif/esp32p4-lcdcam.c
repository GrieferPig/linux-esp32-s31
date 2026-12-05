// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESP32-P4 rev1.3 LCD_CAM driver: Parallel RGB LCD (fbdev) and DVP camera
 * capture (V4L2) on 0x500dc000 (IRQ 36, AXI-GDMA LCD0/CAM0 trigger 0).
 *
 * Hardware reference: ESP32-P4 rev1.3 TRM ch.37 LCD_CAM + ESP-IDF
 * esp_hal_lcd/esp32p4/include/hal/lcd_ll.h and
 * esp_hal_cam/esp32p4/include/hal/cam_ll.h.
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/fb.h>
#include <linux/genalloc.h>
#include <linux/highmem.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/espressif/esp32p4.h>
#include <linux/spinlock.h>
#include <video/of_display_timing.h>
#include <video/videomode.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-memops.h>
#include <media/videobuf2-v4l2.h>
#ifdef CONFIG_ESP32P4_MMU
#include <asm/esp32p4_mmu.h>
#endif

/* ESP32-P4 rev1.3 TRM ch.37 LCD_CAM registers. */
#define LCD_CLOCK		0x00
#define LCD_PCLK_DIV		GENMASK(5, 0)
#define LCD_PCLK_NEGATIVE	BIT(8)

#define CAM_CTRL		0x04
#define CAM_UPDATE_REG		BIT(4)
#define CAM_VS_EOF_EN		BIT(8)

#define CAM_CTRL1		0x08
#define CAM_2BYTE_EN		BIT(24)
#define CAM_START		BIT(29)
#define CAM_RESET		BIT(30)
#define CAM_AFIFO_RESET		BIT(31)

#define CAM_RGB_YUV		0x0c

#define LCD_USER		0x14
#define LCD_ALWAYS_OUT		BIT(13)
#define LCD_BYTE_MODE		GENMASK(20, 19)
#define LCD_UPDATE		BIT(21)
#define LCD_DOUT		BIT(24)
#define LCD_START		BIT(27)
#define LCD_RESET		BIT(28)

#define LCD_MISC		0x18
#define LCD_RGB_MODE		BIT(3)
#define LCD_WIRE_MODE		GENMASK(5, 4)
#define LCD_NEXT_FRAME		BIT(25)
#define LCD_BLANK_ENABLE	BIT(26)
#define LCD_FIFO_RESET		BIT(27)

#define LCD_RGB_VERTICAL	0x1c
#define LCD_RGB_HORIZONTAL	0x20
#define LCD_RGB_BLANK		0x24
#define LCD_ACTIVE		GENMASK(15, 0)
#define LCD_TOTAL		GENMASK(31, 16)
#define LCD_HBLANK		GENMASK(15, 0)
#define LCD_VBLANK		GENMASK(31, 16)

#define LCD_RGB_CTRL		0x28
#define LCD_VSYNC_WIDTH		GENMASK(9, 0)
#define LCD_VSYNC_IDLE_HIGH	BIT(10)
#define LCD_DE_IDLE_HIGH	BIT(11)
#define LCD_HSYNC_IN_PORCH	BIT(12)
#define LCD_HSYNC_WIDTH		GENMASK(22, 16)
#define LCD_HSYNC_IDLE_HIGH	BIT(23)

#define LCDCAM_INT_ENA		0x64
#define LCDCAM_INT_ST		0x6c
#define LCDCAM_INT_CLR		0x70
#define LCD_VSYNC_INT		BIT(0)
#define CAM_VSYNC_INT		BIT(2)
#define CAM_OVERFLOW_INT	BIT(5)

#define CAM_MIN_DIM		16
#define CAM_MAX_DIM		1280

struct p4_cam_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct p4_lcdcam {
	struct kref ref;
	struct device *dev;
	void __iomem *base;
	struct clk *lcd_clk;
	struct clk *cam_clk;
	struct reset_control *reset;
	int irq;
	spinlock_t slock;

	/* Parallel RGB LCD (fbdev) */
	bool has_lcd;
	struct fb_info *fb;
	struct dma_chan *tx;
	void *fb_virt;
	dma_addr_t fb_dma;
	size_t fb_size;
	u32 palette[16];
	struct completion lcd_vsync;

	/* DVP Camera Capture (V4L2) */
	bool has_cam;
	struct dma_chan *rx;
	struct v4l2_device v4l2;
	struct video_device video;
	struct vb2_queue queue;
	struct mutex lock;
	struct v4l2_pix_format fmt;
	struct list_head buf_list;
	struct p4_cam_buf *active;
	bool streaming;
	u32 sequence;
	u32 bus_width;
#ifdef CONFIG_ESP32P4_MMU
	struct gen_pool *cam_pool;
	struct resource cam_region;
#endif
};

#ifdef CONFIG_ESP32P4_MMU
struct p4_lcdcam_pool_buf {
	struct p4_lcdcam *lc;
	dma_addr_t dma;
	size_t size;
	struct vb2_vmarea_handler handler;
	refcount_t refs;
};

static void p4_lcdcam_put(void *data);

/*
 * LCD_CAM AXI transfers use the address in the external RAM aperture.
 * A generic highmem page's numerical PA need not be its current hardware
 * translation there. Claim only a dedicated no-map extent, owned by this
 * device, and install its identity slots for the lifetime of each buffer.
 */
static int p4_lcdcam_pool_init(struct p4_lcdcam *lc)
{
	struct device *dev = lc->dev;
	struct resource res;
	struct gen_pool *pool;
	int ret;

	if (lc->cam_pool)
		return 0;
	ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &res);
	if (ret)
		return dev_err_probe(dev, ret, "LCD_CAM requires an upper PSRAM memory-region\n");
	if (!esp32p4_mmu_media_is_high(res.start, resource_size(&res)) ||
	    resource_size(&res) < PAGE_SIZE)
		return dev_err_probe(dev, -EINVAL, "LCD_CAM pool %pR is not a reserved upper PSRAM range\n", &res);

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
	lc->cam_region = res;
	lc->cam_pool = pool;
	return 0;

release_region:
	release_mem_region(res.start, resource_size(&res));
destroy_pool:
	gen_pool_destroy(pool);
	return ret;
}

static int p4_lcdcam_pool_sync(struct p4_lcdcam_pool_buf *buf, bool device)
{
	int ret;

	if (!device)
		dma_rmb();
	/*
	 * On QBUF, writable user aliases are still potentially dirty;
	 * publish them before handing the buffer to the camera. On completion,
	 * the owner has not written them since queueing; drop stale aliases.
	 */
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

static void p4_lcdcam_pool_put(void *priv)
{
	struct p4_lcdcam_pool_buf *buf = priv;
	struct p4_lcdcam *lc = buf->lc;

	if (!refcount_dec_and_test(&buf->refs))
		return;
	esp32p4_mmu_unmap_media(buf->dma, buf->size);
	gen_pool_free(lc->cam_pool, buf->dma, buf->size);
	kfree(buf);
	p4_lcdcam_put(lc);
}

static void *p4_lcdcam_pool_alloc(struct p4_lcdcam *lc, unsigned long size)
{
	struct p4_lcdcam_pool_buf *buf;
	unsigned long addr;
	int ret;

	if (!size || !PAGE_ALIGNED(size))
		return ERR_PTR(-EINVAL);
	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return ERR_PTR(-ENOMEM);
	addr = gen_pool_alloc(lc->cam_pool, size);
	if (!addr) {
		ret = -ENOMEM;
		goto free_buf;
	}
	ret = esp32p4_mmu_map_media(addr, size);
	if (ret)
		goto free_extent;

	buf->lc = lc;
	buf->dma = addr;
	buf->size = size;
	memset((void *)addr, 0, size);
	ret = p4_lcdcam_pool_sync(buf, true);
	if (ret)
		goto unmap;
	kref_get(&lc->ref);
	refcount_set(&buf->refs, 1);
	buf->handler = (struct vb2_vmarea_handler) {
		.refcount = &buf->refs,
		.put = p4_lcdcam_pool_put,
		.arg = buf,
	};
	return buf;

unmap:
	esp32p4_mmu_unmap_media(addr, size);
free_extent:
	gen_pool_free(lc->cam_pool, addr, size);
free_buf:
	kfree(buf);
	return ERR_PTR(ret);
}

static void *p4_cam_pool_alloc(struct vb2_buffer *vb, struct device *dev,
			       unsigned long size)
{
	return p4_lcdcam_pool_alloc(vb2_get_drv_priv(vb->vb2_queue), size);
}

static void *p4_cam_pool_vaddr(struct vb2_buffer *vb, void *priv)
{
	return (void *)(unsigned long)((struct p4_lcdcam_pool_buf *)priv)->dma;
}

static void *p4_cam_pool_cookie(struct vb2_buffer *vb, void *priv)
{
	return &((struct p4_lcdcam_pool_buf *)priv)->dma;
}

static unsigned int p4_cam_pool_users(void *priv)
{
	return refcount_read(&((struct p4_lcdcam_pool_buf *)priv)->refs);
}

static struct page *p4_lcdcam_pool_page(struct p4_lcdcam_pool_buf *buf,
					unsigned long offset)
{
	unsigned long pfn = PHYS_PFN(buf->dma + offset);
	struct page *page;

	if (offset >= buf->size || !pfn_valid(pfn))
		return NULL;
	page = pfn_to_page(pfn);
	return PageReserved(page) ? page : NULL;
}

static int p4_cam_pool_mmap(void *priv, struct vm_area_struct *vma)
{
	struct p4_lcdcam_pool_buf *buf = priv;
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
		pages[i] = p4_lcdcam_pool_page(buf, i << PAGE_SHIFT);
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

static const struct vb2_mem_ops p4_cam_pool_ops = {
	.alloc = p4_cam_pool_alloc,
	.put = p4_lcdcam_pool_put,
	.vaddr = p4_cam_pool_vaddr,
	.cookie = p4_cam_pool_cookie,
	.num_users = p4_cam_pool_users,
	.mmap = p4_cam_pool_mmap,
};
#endif

static const u32 p4_cam_fmts[] = {
	V4L2_PIX_FMT_RGB565,
	V4L2_PIX_FMT_YUYV,
	V4L2_PIX_FMT_UYVY,
	V4L2_PIX_FMT_JPEG,
};

static void p4_cam_fill_fmt(struct v4l2_pix_format *pix)
{
	unsigned int i;
	bool ok = false;

	for (i = 0; i < ARRAY_SIZE(p4_cam_fmts); i++) {
		if (pix->pixelformat == p4_cam_fmts[i]) {
			ok = true;
			break;
		}
	}
	if (!ok)
		pix->pixelformat = V4L2_PIX_FMT_RGB565;

	pix->width = ALIGN_DOWN(clamp_t(u32, pix->width ?: 320,
					CAM_MIN_DIM, CAM_MAX_DIM), 2);
	pix->height = ALIGN_DOWN(clamp_t(u32, pix->height ?: 240,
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

static void p4_cam_hw_stop(struct p4_lcdcam *lc)
{
	u32 c1 = readl(lc->base + CAM_CTRL1);

	writel(c1 & ~CAM_START, lc->base + CAM_CTRL1);
	writel(CAM_VS_EOF_EN | CAM_UPDATE_REG, lc->base + CAM_CTRL);
}

static int p4_cam_arm_next_locked(struct p4_lcdcam *lc);

static void p4_cam_dma_cb(void *data, const struct dmaengine_result *result)
{
	struct p4_lcdcam *lc = data;
	struct p4_cam_buf *buf;
	unsigned long flags;
	enum vb2_buffer_state state;
	u32 bytesused;

	spin_lock_irqsave(&lc->slock, flags);
	buf = lc->active;
	lc->active = NULL;
	if (!buf) {
		spin_unlock_irqrestore(&lc->slock, flags);
		return;
	}

	if (result && result->result != DMA_TRANS_NOERROR) {
		state = VB2_BUF_STATE_ERROR;
		bytesused = 0;
	} else {
		state = VB2_BUF_STATE_DONE;
		bytesused = lc->fmt.sizeimage;
		if (result && result->residue && result->residue < bytesused)
			bytesused -= result->residue;
	}

#ifdef CONFIG_ESP32P4_MMU
	if (lc->queue.mem_ops == &p4_cam_pool_ops &&
	    p4_lcdcam_pool_sync(buf->vb.vb2_buf.planes[0].mem_priv, false)) {
		state = VB2_BUF_STATE_ERROR;
		bytesused = 0;
	}
#endif
	buf->vb.vb2_buf.timestamp = ktime_get_ns();
	buf->vb.sequence = lc->sequence++;
	buf->vb.field = V4L2_FIELD_NONE;
	vb2_set_plane_payload(&buf->vb.vb2_buf, 0, bytesused);
	vb2_buffer_done(&buf->vb.vb2_buf, state);

	if (lc->streaming && !list_empty(&lc->buf_list)) {
		if (p4_cam_arm_next_locked(lc)) {
			p4_cam_hw_stop(lc);
			vb2_queue_error(&lc->queue);
		}
	} else {
		p4_cam_hw_stop(lc);
	}
	spin_unlock_irqrestore(&lc->slock, flags);
}

static int p4_cam_arm_next_locked(struct p4_lcdcam *lc)
{
	struct p4_cam_buf *buf;
	struct dma_async_tx_descriptor *desc;
	dma_addr_t addr;
	dma_cookie_t cookie;
	u32 ctrl1 = (lc->bus_width == 16) ? CAM_2BYTE_EN : 0;

	if (lc->active || list_empty(&lc->buf_list))
		return 0;

	buf = list_first_entry(&lc->buf_list, struct p4_cam_buf, list);
	list_del_init(&buf->list);

#ifdef CONFIG_ESP32P4_MMU
	/* PREPARE_BUF can be called well before QBUF; sync at each DMA arm. */
	if (lc->queue.mem_ops == &p4_cam_pool_ops &&
	    p4_lcdcam_pool_sync(buf->vb.vb2_buf.planes[0].mem_priv, true)) {
		list_add(&buf->list, &lc->buf_list);
		return -EIO;
	}
#endif
	addr = vb2_dma_contig_plane_dma_addr(&buf->vb.vb2_buf, 0);
	desc = dmaengine_prep_slave_single(lc->rx, addr, lc->fmt.sizeimage,
					   DMA_DEV_TO_MEM,
					   DMA_PREP_INTERRUPT | DMA_CTRL_ACK);
	if (!desc) {
		list_add(&buf->list, &lc->buf_list);
		return -EIO;
	}
	desc->callback_result = p4_cam_dma_cb;
	desc->callback_param = lc;
	cookie = dmaengine_submit(desc);
	if (dma_submit_error(cookie)) {
		list_add(&buf->list, &lc->buf_list);
		return -EIO;
	}

	lc->active = buf;
	writel(ctrl1 | CAM_RESET | CAM_AFIFO_RESET, lc->base + CAM_CTRL1);
	writel(0, lc->base + CAM_RGB_YUV);
	writel(CAM_VS_EOF_EN | CAM_UPDATE_REG, lc->base + CAM_CTRL);
	dma_async_issue_pending(lc->rx);
	writel(ctrl1 | CAM_START, lc->base + CAM_CTRL1);
	return 0;
}

static irqreturn_t p4_lcdcam_irq(int irq, void *data)
{
	struct p4_lcdcam *lc = data;
	u32 st = readl(lc->base + LCDCAM_INT_ST);

	if (!st)
		return IRQ_NONE;
	writel(st, lc->base + LCDCAM_INT_CLR);
	if (st & LCD_VSYNC_INT)
		complete(&lc->lcd_vsync);
	if (st & CAM_OVERFLOW_INT)
		dev_warn_ratelimited(lc->dev, "CAM RX FIFO overflow\n");
	return IRQ_HANDLED;
}

/* ---------- VB2 / V4L2 DVP Capture ---------- */

static int cam_queue_setup(struct vb2_queue *q, unsigned int *nbuffers,
			   unsigned int *nplanes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct p4_lcdcam *lc = vb2_get_drv_priv(q);

	if (*nplanes)
		return *nplanes == 1 && sizes[0] >= lc->fmt.sizeimage ? 0 : -EINVAL;
	*nplanes = 1;
	sizes[0] = lc->fmt.sizeimage;
	return 0;
}

static int cam_buf_prepare(struct vb2_buffer *vb)
{
	struct p4_lcdcam *lc = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < lc->fmt.sizeimage)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, lc->fmt.sizeimage);
	return 0;
}

static void cam_buf_queue(struct vb2_buffer *vb)
{
	struct p4_lcdcam *lc = vb2_get_drv_priv(vb->vb2_queue);
	struct p4_cam_buf *buf =
		container_of(to_vb2_v4l2_buffer(vb), struct p4_cam_buf, vb);
	unsigned long flags;

	spin_lock_irqsave(&lc->slock, flags);
	list_add_tail(&buf->list, &lc->buf_list);
	if (lc->streaming && !lc->active && p4_cam_arm_next_locked(lc)) {
		p4_cam_hw_stop(lc);
		vb2_queue_error(&lc->queue);
	}
	spin_unlock_irqrestore(&lc->slock, flags);
}

static void cam_return_all(struct p4_lcdcam *lc, enum vb2_buffer_state state)
{
	struct p4_cam_buf *buf, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&lc->slock, flags);
	if (lc->active) {
		vb2_buffer_done(&lc->active->vb.vb2_buf, state);
		lc->active = NULL;
	}
	list_for_each_entry_safe(buf, tmp, &lc->buf_list, list) {
		list_del_init(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&lc->slock, flags);
}

static int cam_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct p4_lcdcam *lc = vb2_get_drv_priv(q);
	struct dma_slave_config cfg = {
		.direction = DMA_DEV_TO_MEM,
		.src_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES,
	};
	unsigned long flags;
	u32 ena;
	int ret;

	ret = clk_prepare_enable(lc->cam_clk);
	if (ret)
		goto err_ret;
	ret = dmaengine_slave_config(lc->rx, &cfg);
	if (ret)
		goto err_clk;

	lc->sequence = 0;
	writel(CAM_VSYNC_INT | CAM_OVERFLOW_INT, lc->base + LCDCAM_INT_CLR);
	ena = readl(lc->base + LCDCAM_INT_ENA) | CAM_VSYNC_INT | CAM_OVERFLOW_INT;
	writel(ena, lc->base + LCDCAM_INT_ENA);

	spin_lock_irqsave(&lc->slock, flags);
	lc->streaming = true;
	ret = p4_cam_arm_next_locked(lc);
	if (ret)
		lc->streaming = false;
	spin_unlock_irqrestore(&lc->slock, flags);
	if (ret)
		goto err_clk;
	return 0;

err_clk:
	clk_disable_unprepare(lc->cam_clk);
err_ret:
	cam_return_all(lc, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void cam_stop_streaming(struct vb2_queue *q)
{
	struct p4_lcdcam *lc = vb2_get_drv_priv(q);
	unsigned long flags;
	u32 ena;

	spin_lock_irqsave(&lc->slock, flags);
	lc->streaming = false;
	p4_cam_hw_stop(lc);
	ena = readl(lc->base + LCDCAM_INT_ENA) & ~(CAM_VSYNC_INT | CAM_OVERFLOW_INT);
	writel(ena, lc->base + LCDCAM_INT_ENA);
	spin_unlock_irqrestore(&lc->slock, flags);

	dmaengine_terminate_sync(lc->rx);
#ifdef CONFIG_ESP32P4_MMU
	/* A canceled DMA may have partially filled the active buffer. */
	if (lc->active && lc->queue.mem_ops == &p4_cam_pool_ops &&
	    p4_lcdcam_pool_sync(lc->active->vb.vb2_buf.planes[0].mem_priv, false))
		dev_err_ratelimited(lc->dev, "DVP stop cache invalidate failed\n");
#endif
	cam_return_all(lc, VB2_BUF_STATE_ERROR);
	clk_disable_unprepare(lc->cam_clk);
}

static const struct vb2_ops p4_cam_vb2_ops = {
	.queue_setup = cam_queue_setup,
	.buf_prepare = cam_buf_prepare,
	.buf_queue = cam_buf_queue,
	.start_streaming = cam_start_streaming,
	.stop_streaming = cam_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

static int cam_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	struct p4_lcdcam *lc = video_drvdata(file);

	strscpy(cap->driver, "esp32p4-lcdcam", sizeof(cap->driver));
	strscpy(cap->card, "ESP32-P4 LCD_CAM DVP", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s", dev_name(lc->dev));
	return 0;
}

static int cam_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(p4_cam_fmts))
		return -EINVAL;
	f->pixelformat = p4_cam_fmts[f->index];
	return 0;
}

static int cam_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct p4_lcdcam *lc = video_drvdata(file);

	f->fmt.pix = lc->fmt;
	return 0;
}

static int cam_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	p4_cam_fill_fmt(&f->fmt.pix);
	return 0;
}

static int cam_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct p4_lcdcam *lc = video_drvdata(file);

	if (vb2_is_busy(&lc->queue))
		return -EBUSY;
	p4_cam_fill_fmt(&f->fmt.pix);
	lc->fmt = f->fmt.pix;
	return 0;
}

static int cam_reqbufs(struct file *file, void *fh, struct v4l2_requestbuffers *req)
{
	if (req->count && req->memory == V4L2_MEMORY_MMAP)
		req->flags |= V4L2_MEMORY_FLAG_NON_COHERENT;
	return vb2_ioctl_reqbufs(file, fh, req);
}

static const struct v4l2_ioctl_ops p4_cam_ioctl_ops = {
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

static const struct v4l2_file_operations p4_cam_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.read = vb2_fop_read,
	.poll = vb2_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
};

/* ---------- Parallel RGB LCD (fbdev) ---------- */

static int p4_lcd_setcolreg(unsigned int regno, unsigned int red,
			    unsigned int green, unsigned int blue,
			    unsigned int transp, struct fb_info *info)
{
	u32 *palette = info->pseudo_palette;

	if (regno >= 16)
		return -EINVAL;
	palette[regno] = ((red >> 11) << 11) | ((green >> 10) << 5) | (blue >> 11);
	return 0;
}

static const struct fb_ops p4_lcd_fbops = {
	.owner = THIS_MODULE,
	FB_DEFAULT_IOMEM_OPS,
	.fb_setcolreg = p4_lcd_setcolreg,
};

#if defined(CONFIG_ESP32P4_MMU) && defined(CONFIG_HIGHMEM)
struct p4_lcd_high_fb {
	struct p4_lcdcam_pool_buf *payload;
	struct fb_deferred_io defio;
	u32 palette[16];
};

static int p4_lcd_high_damage(struct fb_info *info, unsigned long off,
			       size_t len)
{
	struct p4_lcd_high_fb *fb = info->par;
	struct p4_lcdcam_pool_buf *buf = fb->payload;
	unsigned long first = off >> PAGE_SHIFT;
	unsigned long last;
	int ret;

	if (off >= buf->size || !len)
		return 0;
	len = min(len, buf->size - off);
	last = (off + len - 1) >> PAGE_SHIFT;

	/* fb_defio has write-protected the mmap pages before calling us. */
	esp32p4_mmu_flush_dcache_folio(PHYS_PFN(buf->dma) + first,
				       last - first + 1);
	ret = esp32p4_vm_cache_wb_inval(buf->dma + off, len);
	if (ret)
		dev_err_ratelimited(buf->lc->dev, "LCD payload writeback failed\n");
	dma_wmb();
	return ret;
}

static void p4_lcd_high_damage_area(struct fb_info *info, u32 x, u32 y,
				   u32 width, u32 height)
{
	u32 stride = info->fix.line_length;

	if (!width || !height || x >= info->var.xres || y >= info->var.yres)
		return;
	width = min(width, info->var.xres - x);
	height = min(height, info->var.yres - y);
	p4_lcd_high_damage(info, y * stride + x * 2,
			   (height - 1) * stride + width * 2);
}

static void p4_lcd_high_flush(struct fb_info *info, struct list_head *pages)
{
	struct fb_deferred_io_pageref *ref;

	list_for_each_entry(ref, pages, list)
		p4_lcd_high_damage(info, ref->offset, PAGE_SIZE);
}

static int p4_lcd_high_sync(struct fb_info *info)
{
	struct p4_lcd_high_fb *fb = info->par;

	return p4_lcdcam_pool_sync(fb->payload, true);
}

static void p4_lcd_high_destroy(struct fb_info *info)
{
	struct p4_lcd_high_fb *fb = info->par;

	fb_deferred_io_cleanup(info);
	p4_lcdcam_pool_put(fb->payload);
	framebuffer_release(info);
}

static ssize_t p4_lcd_high_defio_read(struct fb_info *info, char __user *buf,
				    size_t count, loff_t *pos)
{
	return fb_sys_read(info, buf, count, pos);
}

static ssize_t p4_lcd_high_defio_write(struct fb_info *info,
				     const char __user *buf,
				     size_t count, loff_t *pos)
{
	loff_t off = *pos;
	ssize_t written = fb_sys_write(info, buf, count, pos);
	int ret;

	if (written <= 0)
		return written;
	ret = p4_lcd_high_damage(info, off, written);
	return ret ? ret : written;
}

__FB_GEN_DEFAULT_DEFERRED_OPS_DRAW(p4_lcd_high, p4_lcd_high_damage_area, sys)

static int p4_lcd_high_mmap(struct fb_info *info, struct vm_area_struct *vma)
{
	unsigned long max_pages = PAGE_ALIGN(info->fix.smem_len) >> PAGE_SHIFT;

	if ((vma->vm_flags & VM_EXEC) || !(vma->vm_flags & VM_SHARED) ||
	    vma->vm_pgoff >= max_pages || vma_pages(vma) > max_pages - vma->vm_pgoff)
		return -EINVAL;
	vm_flags_clear(vma, VM_MAYEXEC);
	return fb_deferred_io_mmap(info, vma);
}

static const struct fb_ops p4_lcd_high_fbops = {
	.owner = THIS_MODULE,
	__FB_DEFAULT_DEFERRED_OPS_RDWR(p4_lcd_high),
	__FB_DEFAULT_DEFERRED_OPS_DRAW(p4_lcd_high),
	.fb_mmap = p4_lcd_high_mmap,
	.fb_setcolreg = p4_lcd_setcolreg,
	.fb_sync = p4_lcd_high_sync,
	.fb_destroy = p4_lcd_high_destroy,
};

static struct page *p4_lcd_high_page(struct fb_info *info, unsigned long offset)
{
	struct p4_lcd_high_fb *fb = info->par;
	struct page *page = p4_lcdcam_pool_page(fb->payload, offset);

	return page && get_page_unless_zero(page) ? page : NULL;
}

static struct fb_info *p4_lcd_high_alloc(struct p4_lcdcam *lc)
{
	struct p4_lcdcam_pool_buf *payload;
	struct p4_lcd_high_fb *fb;
	struct fb_info *info;
	int ret;

	ret = p4_lcdcam_pool_init(lc);
	if (ret)
		return ERR_PTR(ret);
	payload = p4_lcdcam_pool_alloc(lc, PAGE_ALIGN(lc->fb_size));
	if (IS_ERR(payload))
		return ERR_CAST(payload);
	info = framebuffer_alloc(sizeof(*fb), lc->dev);
	if (!info) {
		p4_lcdcam_pool_put(payload);
		return ERR_PTR(-ENOMEM);
	}
	fb = info->par;
	fb->payload = payload;
	fb->defio.delay = max_t(unsigned long, 1, msecs_to_jiffies(16));
	fb->defio.deferred_io = p4_lcd_high_flush;
	fb->defio.get_page = p4_lcd_high_page;
	info->fbops = &p4_lcd_high_fbops;
	info->flags |= FBINFO_VIRTFB;
	info->screen_buffer = (void *)(unsigned long)payload->dma;
	info->pseudo_palette = fb->palette;
	/* fb_deferred_io_init sizes the pageref array from smem_len. */
	info->fix.smem_len = lc->fb_size;
	info->fbdefio = &fb->defio;
	ret = fb_deferred_io_init(info);
	if (ret) {
		framebuffer_release(info);
		p4_lcdcam_pool_put(payload);
		return ERR_PTR(ret);
	}
	lc->fb_dma = payload->dma;
	return info;
}
#endif

static struct fb_info *p4_lcd_alloc(struct p4_lcdcam *lc)
{
	struct fb_info *info;

#if defined(CONFIG_ESP32P4_MMU) && defined(CONFIG_HIGHMEM)
	if (totalhigh_pages())
		return p4_lcd_high_alloc(lc);
#endif
	lc->fb_virt = dma_alloc_coherent(lc->dev, lc->fb_size, &lc->fb_dma,
					GFP_KERNEL);
	if (!lc->fb_virt)
		return ERR_PTR(-ENOMEM);
	info = framebuffer_alloc(0, lc->dev);
	if (!info) {
		dma_free_coherent(lc->dev, lc->fb_size, lc->fb_virt, lc->fb_dma);
		return ERR_PTR(-ENOMEM);
	}
	info->fbops = &p4_lcd_fbops;
	info->screen_base = lc->fb_virt;
	info->pseudo_palette = lc->palette;
	/* smem_start is a physical CPU address only for ordinary DMA mappings. */
	info->fix.smem_start = lc->fb_dma;
	return info;
}

static void p4_lcd_release_unregistered(struct p4_lcdcam *lc,
					 struct fb_info *info)
{
	if (info->fbops->fb_destroy) {
		info->fbops->fb_destroy(info);
		return;
	}
	framebuffer_release(info);
	dma_free_coherent(lc->dev, lc->fb_size, lc->fb_virt, lc->fb_dma);
}

static int p4_lcd_init(struct p4_lcdcam *lc)
{
	struct display_timing timing;
	struct videomode mode;
	struct dma_slave_config cfg = {
		.direction = DMA_MEM_TO_DEV,
		.dst_addr_width = DMA_SLAVE_BUSWIDTH_2_BYTES,
	};
	struct dma_async_tx_descriptor *desc;
	struct fb_info *info;
	u64 hblank, vblank, htotal, vtotal;
	u32 sync = LCD_HSYNC_IN_PORCH;
	int ret;

	if (of_get_display_timing(lc->dev->of_node, "panel-timing", &timing))
		return 0;
	videomode_from_timing(&timing, &mode);
	if (!mode.hactive || !mode.vactive)
		return -EINVAL;

	lc->tx = dma_request_chan(lc->dev, "tx");
	if (IS_ERR(lc->tx))
		return PTR_ERR(lc->tx);
	ret = dmaengine_slave_config(lc->tx, &cfg);
	if (ret)
		goto err_tx;
	ret = clk_prepare_enable(lc->lcd_clk);
	if (ret)
		goto err_tx;

	if (check_mul_overflow((size_t)mode.hactive * 2, (size_t)mode.vactive,
			       &lc->fb_size) || lc->fb_size > U32_MAX - PAGE_SIZE) {
		ret = -EOVERFLOW;
		goto err_clk;
	}
	info = p4_lcd_alloc(lc);
	if (IS_ERR(info)) {
		ret = PTR_ERR(info);
		goto err_clk;
	}
	info->screen_size = lc->fb_size;
	strscpy(info->fix.id, "esp32p4-lcd", sizeof(info->fix.id));
	info->fix.type = FB_TYPE_PACKED_PIXELS;
	info->fix.visual = FB_VISUAL_TRUECOLOR;
	info->fix.smem_len = lc->fb_size;
	info->fix.line_length = mode.hactive * 2;
	info->var.xres = info->var.xres_virtual = mode.hactive;
	info->var.yres = info->var.yres_virtual = mode.vactive;
	info->var.bits_per_pixel = 16;
	info->var.red = (struct fb_bitfield) { 11, 5, 0 };
	info->var.green = (struct fb_bitfield) { 5, 6, 0 };
	info->var.blue = (struct fb_bitfield) { 0, 5, 0 };

	hblank = (u64)mode.hsync_len + mode.hback_porch;
	vblank = (u64)mode.vsync_len + mode.vback_porch;
	htotal = hblank + mode.hactive + mode.hfront_porch;
	vtotal = vblank + mode.vactive + mode.vfront_porch;
	if (!(mode.flags & DISPLAY_FLAGS_HSYNC_HIGH))
		sync |= LCD_HSYNC_IDLE_HIGH;
	if (!(mode.flags & DISPLAY_FLAGS_VSYNC_HIGH))
		sync |= LCD_VSYNC_IDLE_HIGH;
	if (mode.flags & DISPLAY_FLAGS_DE_LOW)
		sync |= LCD_DE_IDLE_HIGH;

	writel(LCD_RESET, lc->base + LCD_USER);
	writel(LCD_FIFO_RESET, lc->base + LCD_MISC);
	writel(FIELD_PREP(LCD_ACTIVE, mode.hactive - 1) | FIELD_PREP(LCD_TOTAL, htotal - 1),
	       lc->base + LCD_RGB_HORIZONTAL);
	writel(FIELD_PREP(LCD_ACTIVE, mode.vactive - 1) | FIELD_PREP(LCD_TOTAL, vtotal - 1),
	       lc->base + LCD_RGB_VERTICAL);
	writel(FIELD_PREP(LCD_HBLANK, hblank - 1) | FIELD_PREP(LCD_VBLANK, vblank - 1),
	       lc->base + LCD_RGB_BLANK);
	writel(sync | FIELD_PREP(LCD_HSYNC_WIDTH, mode.hsync_len - 1) |
	       FIELD_PREP(LCD_VSYNC_WIDTH, mode.vsync_len - 1), lc->base + LCD_RGB_CTRL);
	writel(LCD_RGB_MODE | FIELD_PREP(LCD_WIRE_MODE, 1) | LCD_NEXT_FRAME | LCD_BLANK_ENABLE,
	       lc->base + LCD_MISC);
	writel(LCD_ALWAYS_OUT | FIELD_PREP(LCD_BYTE_MODE, 1) | LCD_DOUT | LCD_UPDATE,
	       lc->base + LCD_USER);

	desc = dmaengine_prep_dma_cyclic(lc->tx, lc->fb_dma, lc->fb_size, lc->fb_size,
					 DMA_MEM_TO_DEV, DMA_CTRL_ACK);
	if (!desc || dma_submit_error(dmaengine_submit(desc))) {
		ret = -EIO;
		goto err_fb;
	}
	writel(LCD_VSYNC_INT, lc->base + LCDCAM_INT_CLR);
	writel(readl(lc->base + LCDCAM_INT_ENA) | LCD_VSYNC_INT, lc->base + LCDCAM_INT_ENA);
	dma_async_issue_pending(lc->tx);
	writel(LCD_ALWAYS_OUT | FIELD_PREP(LCD_BYTE_MODE, 1) | LCD_DOUT | LCD_UPDATE | LCD_START,
	       lc->base + LCD_USER);

	ret = register_framebuffer(info);
	if (ret)
		goto err_stop;

	lc->fb = info;
	lc->has_lcd = true;
	dev_info(lc->dev, "registered parallel RGB LCD %ux%u as fb%d\n",
		 mode.hactive, mode.vactive, info->node);
	return 0;

err_stop:
	dmaengine_terminate_sync(lc->tx);
err_fb:
	p4_lcd_release_unregistered(lc, info);
err_clk:
	clk_disable_unprepare(lc->lcd_clk);
err_tx:
	dma_release_channel(lc->tx);
	return ret;
}

static void p4_lcdcam_free(struct kref *ref)
{
	struct p4_lcdcam *lc = container_of(ref, struct p4_lcdcam, ref);

#ifdef CONFIG_ESP32P4_MMU
	if (lc->cam_pool) {
		gen_pool_destroy(lc->cam_pool);
		release_mem_region(lc->cam_region.start, resource_size(&lc->cam_region));
	}
#endif
	put_device(lc->dev);
	kfree(lc);
}

static void p4_lcdcam_put(void *data)
{
	struct p4_lcdcam *lc = data;

	kref_put(&lc->ref, p4_lcdcam_free);
}

static void p4_lcdcam_video_release(struct video_device *video)
{
	p4_lcdcam_put(container_of(video, struct p4_lcdcam, video));
}

static int p4_cam_init(struct p4_lcdcam *lc)
{
	int ret;

	lc->rx = dma_request_chan(lc->dev, "rx");
	if (IS_ERR(lc->rx))
		return PTR_ERR(lc->rx);

	lc->fmt.width = 320;
	lc->fmt.height = 240;
	lc->fmt.pixelformat = V4L2_PIX_FMT_RGB565;
	p4_cam_fill_fmt(&lc->fmt);

	ret = v4l2_device_register(lc->dev, &lc->v4l2);
	if (ret)
		goto err_rx;

	lc->queue = (struct vb2_queue) {
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
		.io_modes = VB2_MMAP | VB2_READ,
		.drv_priv = lc,
		.buf_struct_size = sizeof(struct p4_cam_buf),
		.ops = &p4_cam_vb2_ops,
		.mem_ops = &vb2_dma_contig_memops,
		.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC,
		.lock = &lc->lock,
		.dev = lc->dev,
		.allow_cache_hints = 1,
	};
#ifdef CONFIG_ESP32P4_MMU
	if (totalhigh_pages()) {
		ret = p4_lcdcam_pool_init(lc);
		if (ret)
			goto err_v4l2;
		lc->queue.mem_ops = &p4_cam_pool_ops;
		lc->queue.allow_cache_hints = 0;
	}
#endif
	ret = vb2_queue_init(&lc->queue);
	if (ret)
		goto err_v4l2;

	lc->video = (struct video_device) {
		.name = "esp32p4-cam",
		.vfl_dir = VFL_DIR_RX,
		.fops = &p4_cam_fops,
		.ioctl_ops = &p4_cam_ioctl_ops,
		.release = p4_lcdcam_video_release,
		.v4l2_dev = &lc->v4l2,
		.queue = &lc->queue,
		.lock = &lc->lock,
		.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING |
			       V4L2_CAP_READWRITE,
	};
	video_set_drvdata(&lc->video, lc);
	kref_get(&lc->ref);
	ret = video_register_device(&lc->video, VFL_TYPE_VIDEO, -1);
	if (ret) {
		p4_lcdcam_put(lc);
		goto err_v4l2;
	}

	lc->has_cam = true;
	dev_info(lc->dev, "registered DVP camera as /dev/%s\n",
		 video_device_node_name(&lc->video));
	return 0;

err_v4l2:
	v4l2_device_unregister(&lc->v4l2);
err_rx:
	dma_release_channel(lc->rx);
	return ret;
}

static void p4_lcd_stop(struct p4_lcdcam *lc)
{
	bool high = lc->fb->fbops->fb_destroy;

	writel(0, lc->base + LCD_USER);
	dmaengine_terminate_sync(lc->tx);
	unregister_framebuffer(lc->fb);
	if (!high)
		p4_lcd_release_unregistered(lc, lc->fb);
	clk_disable_unprepare(lc->lcd_clk);
	dma_release_channel(lc->tx);
}

static int p4_lcdcam_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct p4_lcdcam *lc;
	int ret;

	lc = kzalloc(sizeof(*lc), GFP_KERNEL);
	if (!lc)
		return -ENOMEM;
	kref_init(&lc->ref);
	ret = devm_add_action_or_reset(dev, p4_lcdcam_put, lc);
	if (ret)
		return ret;
	lc->dev = get_device(dev);
	spin_lock_init(&lc->slock);
	mutex_init(&lc->lock);
	INIT_LIST_HEAD(&lc->buf_list);
	init_completion(&lc->lcd_vsync);
	lc->bus_width = 8;
	device_property_read_u32(dev, "bus-width", &lc->bus_width);
	platform_set_drvdata(pdev, lc);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	lc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(lc->base))
		return PTR_ERR(lc->base);
	lc->lcd_clk = devm_clk_get(dev, "lcd");
	if (IS_ERR(lc->lcd_clk))
		return PTR_ERR(lc->lcd_clk);
	lc->cam_clk = devm_clk_get(dev, "cam");
	if (IS_ERR(lc->cam_clk))
		return PTR_ERR(lc->cam_clk);
	lc->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(lc->reset))
		return PTR_ERR(lc->reset);
	ret = reset_control_reset(lc->reset);
	if (ret)
		return ret;

	lc->irq = platform_get_irq(pdev, 0);
	if (lc->irq < 0)
		return lc->irq;
	ret = devm_request_irq(dev, lc->irq, p4_lcdcam_irq, IRQF_SHARED,
			       dev_name(dev), lc);
	if (ret)
		return ret;

	ret = p4_lcd_init(lc);
	if (ret)
		return ret;

	if (device_property_read_bool(dev, "espressif,enable-cam") || !lc->has_lcd) {
		ret = p4_cam_init(lc);
		if (ret) {
			if (lc->has_lcd)
				p4_lcd_stop(lc);
			return ret;
		}
	}
	return 0;
}

static void p4_lcdcam_remove(struct platform_device *pdev)
{
	struct p4_lcdcam *lc = platform_get_drvdata(pdev);

	if (lc->has_cam) {
		vb2_video_unregister_device(&lc->video);
		v4l2_device_unregister(&lc->v4l2);
		dma_release_channel(lc->rx);
	}
	if (lc->has_lcd)
		p4_lcd_stop(lc);
}

static const struct of_device_id p4_lcdcam_match[] = {
	{ .compatible = "espressif,esp32p4-lcdcam" },
	{ }
};
MODULE_DEVICE_TABLE(of, p4_lcdcam_match);

static struct platform_driver p4_lcdcam_driver = {
	.probe = p4_lcdcam_probe,
	.remove = p4_lcdcam_remove,
	.driver = {
		.name = "esp32p4-lcdcam",
		.of_match_table = p4_lcdcam_match,
	},
};
module_platform_driver(p4_lcdcam_driver);

MODULE_DESCRIPTION("ESP32-P4 LCD_CAM parallel LCD and DVP capture driver");
MODULE_LICENSE("GPL");
