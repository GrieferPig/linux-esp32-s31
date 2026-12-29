// SPDX-License-Identifier: GPL-2.0-only
/*
 * Espressif ESP32-P4 / ESP32-S31 Pixel Processing Accelerator (PPA) V4L2 M2M driver.
 *
 * Supports:
 * - SRM (Scale, Rotate, Mirror) via standard V4L2 M2M (RGB565) with compose rect.
 * - Solid-color ROI Fill via ESP_PPA_IOC_FILL.
 * - Two-plane Alpha Blend via ESP_PPA_IOC_BLEND and color-key/bypass via
 *   ESP_PPA_IOC_BLEND_EX.
 *
 * Hardware reference:
 *   - ESP32-P4 rev1.3 TRM ch.35 PPA (IDF hw_ver1)
 *   - ESP32-S31 TRM ch.34 PPA (IDF esp32s31/ppa_ll.h)
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-direct.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>
#include <uapi/linux/esp-ppa.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#ifdef CONFIG_ESP32P4_MMU
#include <asm/esp32p4_mmu.h>
#endif

#include "../../../dma/espressif-dma2d.h"

#define PPA_INT_CLR		0x1c
#define PPA_SRM_IRQS		(BIT(0) | BIT(2))
#define PPA_BLEND_IRQS		(BIT(1) | BIT(3))

#define PPA_SRM_COLOR		0x20
#define PPA_SRM_RX_RGB565	FIELD_PREP(GENMASK(3, 0), 2)
#define PPA_SRM_TX_RGB565	FIELD_PREP(GENMASK(7, 4), 2)

#define PPA_BLEND_COLOR		0x24
#define PPA_BLEND0_RX_CM	GENMASK(3, 0)
#define PPA_BLEND1_RX_CM	GENMASK(7, 4)
#define PPA_BLEND_TX_CM		GENMASK(11, 8)

#define PPA_SRM_BYTE_ORDER	0x28
#define PPA_SRM_BK_SIZE_16X16	BIT(3)
#define PPA_BLEND_BYTE_ORDER	0x2c

#define PPA_BLEND_TRANS_MODE	0x34
#define PPA_BLEND_EN		BIT(0)
#define PPA_BLEND_BYPASS	BIT(1)
#define PPA_BLEND_FILL_EN	BIT(2)
#define PPA_BLEND_MODE_UPDATE	BIT(3)
#define PPA_BLEND_RST		BIT(4)

#define PPA_BLEND_TX_SIZE	0x3c
#define PPA_BLEND_HB		GENMASK(13, 0)
#define PPA_BLEND_VB		GENMASK(27, 14)

#define PPA_BLEND_FIX_ALPHA	0x40
#define PPA_BLEND0_FIX_ALPHA	GENMASK(7, 0)
#define PPA_BLEND1_FIX_ALPHA	GENMASK(15, 8)
#define PPA_BLEND0_ALPHA_MOD	GENMASK(17, 16)
#define PPA_BLEND1_ALPHA_MOD	GENMASK(19, 18)
#define PPA_BLEND0_ALPHA_INV	BIT(20)
#define PPA_BLEND1_ALPHA_INV	BIT(21)

#define PPA_BLEND_FIX_PIXEL	0x4c
#define PPA_CK_FG_LOW		0x50
#define PPA_CK_FG_HIGH		0x54
#define PPA_CK_BG_LOW		0x58
#define PPA_CK_BG_HIGH		0x5c
#define PPA_CK_DEFAULT		0x60

#define PPA_SRM_CTRL		0x64
#define PPA_SCALE_X_INT		GENMASK(7, 0)
#define PPA_SCALE_X_FRAC	GENMASK(11, 8)
#define PPA_SCALE_Y_INT		GENMASK(19, 12)
#define PPA_SCALE_Y_FRAC	GENMASK(23, 20)
#define PPA_ROTATE		GENMASK(25, 24)
#define PPA_SRM_RESET		BIT(26)
#define PPA_SRM_START		BIT(27)
#define PPA_MIRROR_X		BIT(28)
#define PPA_MIRROR_Y		BIT(29)

#define PPA_REG_CONF		0x6c
#define PPA_REG_CLK		BIT(0)
#define PPA_BLEND_ST		0x74
#define PPA_SRM_ERROR		0x78
#define PPA_SRM_STATUS		0x7c

#define PPA_CM_ARGB8888		0
#define PPA_CM_RGB888		1
#define PPA_CM_RGB565		2
#define PPA_CM_GRAY8		12

#define PPA_MAX_DIMENSION	1280
#define PPA_MIN_DIMENSION	2
#define PPA_MAX_IOCTL_BUF	(2 * 1024 * 1024)
#define PPA_SCALE_FRAC		16
#define PPA_TIMEOUT_MS		500

struct espressif_ppa_cfg {
	const char *name;
	const char *card;
	bool has_srm_bk_size;
	bool has_blend_bypass;
	bool sync_p4_mmu_aliases;
	bool has_dmabuf;
};

static const struct espressif_ppa_cfg esp32p4_ppa_cfg = {
	.name = "esp32p4-ppa",
	.card = "ESP32-P4 PPA",
	.has_srm_bk_size = false,
	.has_blend_bypass = false,
	.sync_p4_mmu_aliases = true,
	.has_dmabuf = true,
};

static const struct espressif_ppa_cfg esp32s31_ppa_cfg = {
	.name = "esp32s31-ppa",
	.card = "ESP32-S31 PPA",
	.has_srm_bk_size = true,
	.has_blend_bypass = true,
	.sync_p4_mmu_aliases = false,
	.has_dmabuf = true,
};

struct ppa_device {
	const struct espressif_ppa_cfg *cfg;
	struct device *dev;
	void __iomem *base;
	struct clk *clk;
	struct reset_control *reset;
	struct v4l2_device v4l2;
	struct video_device video;
	struct v4l2_m2m_dev *m2m;
	struct mutex lock;
	struct mutex hw_lock;
	struct work_struct work;
	struct completion dma_done;
	struct completion fg_done;
	enum dmaengine_tx_result dma_result;
	enum dmaengine_tx_result fg_result;
	struct ppa_context *running;
	bool disconnected;
};

struct ppa_context {
	struct v4l2_fh fh;
	struct ppa_device *ppa;
	struct v4l2_ctrl_handler controls;
	struct v4l2_ctrl *rotate;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
	struct v4l2_pix_format source;
	struct v4l2_pix_format target;
	struct v4l2_rect compose;
};

static struct ppa_context *ppa_context(struct file *file)
{
	return container_of(file->private_data, struct ppa_context, fh);
}

static struct v4l2_pix_format *ppa_format(struct ppa_context *ctx,
					  enum v4l2_buf_type type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ? &ctx->source : &ctx->target;
}

static void ppa_bound_format(struct v4l2_pix_format *pix)
{
	pix->width = ALIGN_DOWN(clamp_t(u32, pix->width, PPA_MIN_DIMENSION,
					PPA_MAX_DIMENSION), 2);
	pix->height = clamp_t(u32, pix->height, PPA_MIN_DIMENSION, PPA_MAX_DIMENSION);
	pix->pixelformat = V4L2_PIX_FMT_RGB565;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = clamp_t(u32, ALIGN_DOWN(pix->bytesperline, 4),
				    pix->width * sizeof(u16), PPA_MAX_DIMENSION * 2);
	pix->sizeimage = pix->bytesperline * pix->height;
	pix->colorspace = V4L2_COLORSPACE_SRGB;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	pix->quantization = V4L2_QUANTIZATION_DEFAULT;
	pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;
}

static int ppa_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	struct ppa_device *ppa = video_drvdata(file);

	strscpy(cap->driver, ppa->cfg->name, sizeof(cap->driver));
	strscpy(cap->card, ppa->cfg->card, sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s", dev_name(ppa->dev));
	return 0;
}

static int ppa_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *fmt)
{
	if (fmt->index)
		return -EINVAL;
	fmt->pixelformat = V4L2_PIX_FMT_RGB565;
	return 0;
}

static int ppa_try_fmt(struct file *file, void *fh, struct v4l2_format *fmt)
{
	ppa_bound_format(&fmt->fmt.pix);
	return 0;
}

static int ppa_get_fmt(struct file *file, void *fh, struct v4l2_format *fmt)
{
	fmt->fmt.pix = *ppa_format(ppa_context(file), fmt->type);
	return 0;
}

static int ppa_set_fmt(struct file *file, void *fh, struct v4l2_format *fmt)
{
	struct ppa_context *ctx = ppa_context(file);
	struct vb2_queue *q = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, fmt->type);

	if (vb2_is_busy(q))
		return -EBUSY;
	ppa_bound_format(&fmt->fmt.pix);
	*ppa_format(ctx, fmt->type) = fmt->fmt.pix;
	if (fmt->type == V4L2_BUF_TYPE_VIDEO_CAPTURE)
		ctx->compose = (struct v4l2_rect) {
			.width = ctx->target.width, .height = ctx->target.height,
		};
	return 0;
}

static int ppa_g_selection(struct file *file, void *fh, struct v4l2_selection *sel)
{
	struct ppa_context *ctx = ppa_context(file);

	if (sel->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	switch (sel->target) {
	case V4L2_SEL_TGT_COMPOSE:
		sel->r = ctx->compose;
		return 0;
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
		sel->r = (struct v4l2_rect) {
			.width = ctx->target.width, .height = ctx->target.height,
		};
		return 0;
	default:
		return -EINVAL;
	}
}

static int ppa_s_selection(struct file *file, void *fh, struct v4l2_selection *sel)
{
	struct ppa_context *ctx = ppa_context(file);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	const struct v4l2_rect *r = &sel->r;

	if (sel->type != V4L2_BUF_TYPE_VIDEO_CAPTURE ||
	    sel->target != V4L2_SEL_TGT_COMPOSE || sel->flags ||
	    r->left < 0 || r->top < 0 || !r->width || !r->height ||
	    ((r->left | r->width) & 1) ||
	    r->width > ctx->target.width || r->height > ctx->target.height ||
	    r->left > ctx->target.width - r->width ||
	    r->top > ctx->target.height - r->height)
		return -EINVAL;
	if (vb2_is_busy(v4l2_m2m_get_src_vq(m2m)) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(m2m)))
		return -EBUSY;

	ctx->compose = *r;
	return 0;
}

static int ppa_reqbufs(struct file *file, void *fh, struct v4l2_requestbuffers *req)
{
	if (req->count && req->memory == V4L2_MEMORY_MMAP)
		req->flags |= V4L2_MEMORY_FLAG_NON_COHERENT;

	return v4l2_m2m_ioctl_reqbufs(file, fh, req);
}

static long ppa_default_ioctl(struct file *file, void *fh, bool valid_prio,
			      unsigned int cmd, void *arg);

static const struct v4l2_ioctl_ops ppa_ioctl_ops = {
	.vidioc_querycap = ppa_querycap,
	.vidioc_enum_fmt_vid_cap = ppa_enum_fmt,
	.vidioc_enum_fmt_vid_out = ppa_enum_fmt,
	.vidioc_try_fmt_vid_cap = ppa_try_fmt,
	.vidioc_try_fmt_vid_out = ppa_try_fmt,
	.vidioc_g_fmt_vid_cap = ppa_get_fmt,
	.vidioc_g_fmt_vid_out = ppa_get_fmt,
	.vidioc_s_fmt_vid_cap = ppa_set_fmt,
	.vidioc_s_fmt_vid_out = ppa_set_fmt,
	.vidioc_g_selection = ppa_g_selection,
	.vidioc_s_selection = ppa_s_selection,
	.vidioc_reqbufs = ppa_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_default = ppa_default_ioctl,
};

static int ppa_queue_setup(struct vb2_queue *q, unsigned int *buffers,
			   unsigned int *planes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct ppa_context *ctx = vb2_get_drv_priv(q);
	unsigned int size = ppa_format(ctx, q->type)->sizeimage;

	if (*planes)
		return *planes == 1 && sizes[0] >= size ? 0 : -EINVAL;
	*planes = 1;
	sizes[0] = size;
	return 0;
}

static int ppa_buffer_prepare(struct vb2_buffer *buf)
{
	struct vb2_queue *q = buf->vb2_queue;
	struct ppa_context *ctx = vb2_get_drv_priv(q);
	const struct v4l2_pix_format *pix = ppa_format(ctx, q->type);

	if (vb2_plane_size(buf, 0) < pix->sizeimage)
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(q->type) && vb2_get_plane_payload(buf, 0) < pix->sizeimage)
		return -EINVAL;
	vb2_set_plane_payload(buf, 0, pix->sizeimage);
	return 0;
}

static void ppa_buffer_queue(struct vb2_buffer *buf)
{
	struct ppa_context *ctx = vb2_get_drv_priv(buf->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(buf));
}

static void ppa_stop_streaming(struct vb2_queue *q)
{
	struct ppa_context *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *buf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(q->type))
			buf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			buf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!buf)
			break;
		v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops ppa_queue_ops = {
	.queue_setup = ppa_queue_setup,
	.buf_prepare = ppa_buffer_prepare,
	.buf_queue = ppa_buffer_queue,
	.stop_streaming = ppa_stop_streaming,
};

static int ppa_queue_init(void *data, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct ppa_context *ctx = data;
	struct ppa_device *ppa = ctx->ppa;
	int ret;

	*src = (struct vb2_queue) {
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT,
		.io_modes = VB2_MMAP | VB2_USERPTR |
			    (ppa->cfg->has_dmabuf ? VB2_DMABUF : 0),
		.drv_priv = ctx,
		.buf_struct_size = sizeof(struct v4l2_m2m_buffer),
		.ops = &ppa_queue_ops,
		.mem_ops = &vb2_dma_contig_memops,
		.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY,
		.lock = &ppa->lock,
		.dev = ppa->dev,
		.allow_cache_hints = 1,
	};
	*dst = *src;
	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;

	ret = vb2_queue_init(src);
	if (ret)
		return ret;
	return vb2_queue_init(dst);
}

static int ppa_open(struct file *file)
{
	struct ppa_device *ppa = video_drvdata(file);
	struct ppa_context *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->ppa = ppa;
	ctx->source.width = 64;
	ctx->source.height = 64;
	ppa_bound_format(&ctx->source);
	ctx->target = ctx->source;
	ctx->compose = (struct v4l2_rect) {
		.width = ctx->target.width, .height = ctx->target.height,
	};
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	file->private_data = &ctx->fh;

	v4l2_ctrl_handler_init(&ctx->controls, 3);
	ctx->rotate = v4l2_ctrl_new_std(&ctx->controls, NULL, V4L2_CID_ROTATE, 0, 270, 90, 0);
	ctx->hflip = v4l2_ctrl_new_std(&ctx->controls, NULL, V4L2_CID_HFLIP, 0, 1, 1, 0);
	ctx->vflip = v4l2_ctrl_new_std(&ctx->controls, NULL, V4L2_CID_VFLIP, 0, 1, 1, 0);
	ret = ctx->controls.error;
	if (ret)
		goto free_ctx;
	ctx->fh.ctrl_handler = &ctx->controls;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(ppa->m2m, ctx, ppa_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto free_ctx;
	}

	v4l2_fh_add(&ctx->fh, file);
	return 0;

free_ctx:
	v4l2_ctrl_handler_free(&ctx->controls);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int ppa_release(struct file *file)
{
	struct ppa_context *ctx = ppa_context(file);

	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_ctrl_handler_free(&ctx->controls);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations ppa_fops = {
	.owner = THIS_MODULE,
	.open = ppa_open,
	.release = ppa_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
#ifndef CONFIG_MMU
	.get_unmapped_area = v4l2_m2m_get_unmapped_area,
#endif
};

static int ppa_scale_ctrl(struct ppa_context *ctx, u32 *config)
{
	unsigned int rotation = v4l2_ctrl_g_ctrl(ctx->rotate) / 90;
	unsigned int width = ctx->compose.width, height = ctx->compose.height;
	unsigned int x, y;

	if (rotation & 1)
		swap(width, height);
	x = DIV_ROUND_UP(width * PPA_SCALE_FRAC, ctx->source.width);
	y = DIV_ROUND_UP(height * PPA_SCALE_FRAC, ctx->source.height);
	if (!FIELD_FIT(PPA_SCALE_X_INT, x / PPA_SCALE_FRAC) ||
	    !FIELD_FIT(PPA_SCALE_Y_INT, y / PPA_SCALE_FRAC) ||
	    x * ctx->source.width / PPA_SCALE_FRAC != width ||
	    y * ctx->source.height / PPA_SCALE_FRAC != height)
		return -ERANGE;

	*config = FIELD_PREP(PPA_SCALE_X_INT, x / PPA_SCALE_FRAC) |
		  FIELD_PREP(PPA_SCALE_X_FRAC, x % PPA_SCALE_FRAC) |
		  FIELD_PREP(PPA_SCALE_Y_INT, y / PPA_SCALE_FRAC) |
		  FIELD_PREP(PPA_SCALE_Y_FRAC, y % PPA_SCALE_FRAC) |
		  FIELD_PREP(PPA_ROTATE, rotation);
	if (v4l2_ctrl_g_ctrl(ctx->hflip))
		*config |= PPA_MIRROR_X;
	if (v4l2_ctrl_g_ctrl(ctx->vflip))
		*config |= PPA_MIRROR_Y;
	return 0;
}

static void ppa_dma_complete(void *data, const struct dmaengine_result *result)
{
	struct ppa_device *ppa = data;

	ppa->dma_result = result->result;
	complete(&ppa->dma_done);
}

static void ppa_fg_complete(void *data, const struct dmaengine_result *result)
{
	struct ppa_device *ppa = data;

	ppa->fg_result = result->result;
	complete(&ppa->fg_done);
}

static int ppa_pixfmt_info(u32 pixfmt, u8 *cm, u8 *pbyte, u8 *bpp)
{
	switch (pixfmt) {
	case V4L2_PIX_FMT_GREY:
		*cm = PPA_CM_GRAY8;
		*pbyte = 1;
		*bpp = 1;
		return 0;
	case V4L2_PIX_FMT_RGB565:
		*cm = PPA_CM_RGB565;
		*pbyte = 3;
		*bpp = 2;
		return 0;
	case V4L2_PIX_FMT_RGB24:
		*cm = PPA_CM_RGB888;
		*pbyte = 4;
		*bpp = 3;
		return 0;
	case V4L2_PIX_FMT_ABGR32:
	case V4L2_PIX_FMT_XBGR32:
		*cm = PPA_CM_ARGB8888;
		*pbyte = 5;
		*bpp = 4;
		return 0;
	default:
		return -EINVAL;
	}
}

static void ppa_blend_start(struct ppa_device *ppa, u32 mode)
{
	/* Latch BLEND_EN and operation bits before strobing MODE_UPDATE. */
	writel(mode | PPA_BLEND_EN, ppa->base + PPA_BLEND_TRANS_MODE);
	writel(mode | PPA_BLEND_EN | PPA_BLEND_MODE_UPDATE,
	       ppa->base + PPA_BLEND_TRANS_MODE);
}

static int ppa_do_fill(struct ppa_device *ppa, const struct esp_ppa_fill_req *req)
{
	struct esp_dma2d_ppa_rect dst_rect;
	struct dma_async_tx_descriptor *desc;
	struct dma_chan *chan;
	dma_cookie_t cookie;
	dma_addr_t dst_dma;
	size_t buf_size;
	void *dst_buf;
	u8 cm, pbyte, bpp;
	int ret;

	if (!req->dst_ptr || !req->width || !req->height ||
	    !req->block_w || !req->block_h ||
	    req->width > PPA_MAX_DIMENSION || req->height > PPA_MAX_DIMENSION ||
	    req->x + req->block_w > req->width ||
	    req->y + req->block_h > req->height)
		return -EINVAL;
	if (ppa_pixfmt_info(req->pixfmt, &cm, &pbyte, &bpp))
		return -EINVAL;

	buf_size = (size_t)req->width * req->height * bpp;
	if (!buf_size || buf_size > PPA_MAX_IOCTL_BUF)
		return -EINVAL;

	dst_buf = kmalloc(ALIGN(buf_size, 64), GFP_KERNEL);
	if (!dst_buf)
		return -ENOMEM;

	if (req->x || req->y || req->block_w != req->width ||
	    req->block_h != req->height) {
		if (copy_from_user(dst_buf, u64_to_user_ptr(req->dst_ptr), buf_size)) {
			ret = -EFAULT;
			goto free_buf;
		}
	}

	dst_dma = dma_map_single(ppa->dev, dst_buf, buf_size, DMA_BIDIRECTIONAL);
	if (dma_mapping_error(ppa->dev, dst_dma)) {
		ret = -ENOMEM;
		goto free_buf;
	}

	mutex_lock(&ppa->hw_lock);
	chan = dma_request_chan(ppa->dev, "srm");
	if (IS_ERR(chan)) {
		ret = PTR_ERR(chan);
		goto unlock_hw;
	}
	ret = clk_prepare_enable(ppa->clk);
	if (ret)
		goto release_chan;
	ret = reset_control_reset(ppa->reset);
	if (ret)
		goto disable_clk;

	writel(PPA_REG_CLK, ppa->base + PPA_REG_CONF);
	writel(PPA_BLEND_RST, ppa->base + PPA_BLEND_TRANS_MODE);
	writel(0, ppa->base + PPA_BLEND_TRANS_MODE);
	writel(PPA_BLEND_IRQS, ppa->base + PPA_INT_CLR);

	dst_rect = (struct esp_dma2d_ppa_rect) {
		.address = dst_dma,
		.pic_w = req->width, .pic_h = req->height,
		.block_w = req->block_w, .block_h = req->block_h,
		.x = req->x, .y = req->y, .pbyte = pbyte,
	};
	desc = esp_dma2d_prep_ppa_fill(chan, &dst_rect,
				       DMA_CTRL_ACK | DMA_PREP_INTERRUPT);
	if (!desc) {
		ret = -EIO;
		goto disable_clk;
	}
	reinit_completion(&ppa->dma_done);
	desc->callback_result = ppa_dma_complete;
	desc->callback_param = ppa;
	cookie = dmaengine_submit(desc);
	ret = dma_submit_error(cookie);
	if (ret)
		goto disable_clk;

	dma_async_issue_pending(chan);
	writel(req->color, ppa->base + PPA_BLEND_FIX_PIXEL);
	writel(FIELD_PREP(PPA_BLEND_TX_CM, cm), ppa->base + PPA_BLEND_COLOR);
	writel(FIELD_PREP(PPA_BLEND_HB, req->block_w) |
	       FIELD_PREP(PPA_BLEND_VB, req->block_h),
	       ppa->base + PPA_BLEND_TX_SIZE);
	ppa_blend_start(ppa, PPA_BLEND_FILL_EN);

	if (!wait_for_completion_timeout(&ppa->dma_done, msecs_to_jiffies(PPA_TIMEOUT_MS)))
		ret = -ETIMEDOUT;
	else if (ppa->dma_result != DMA_TRANS_NOERROR)
		ret = -EIO;

	if (ret) {
		dev_err_ratelimited(ppa->dev, "FILL failed: %d, st=%#x\n",
				    ret, readl(ppa->base + PPA_BLEND_ST));
		writel(PPA_BLEND_RST, ppa->base + PPA_BLEND_TRANS_MODE);
		writel(0, ppa->base + PPA_BLEND_TRANS_MODE);
		dmaengine_terminate_sync(chan);
	}

disable_clk:
	clk_disable_unprepare(ppa->clk);
release_chan:
	dma_release_channel(chan);
unlock_hw:
	mutex_unlock(&ppa->hw_lock);
	dma_unmap_single(ppa->dev, dst_dma, buf_size, DMA_BIDIRECTIONAL);
	if (!ret && copy_to_user(u64_to_user_ptr(req->dst_ptr), dst_buf, buf_size))
		ret = -EFAULT;
free_buf:
	kfree(dst_buf);
	return ret;
}

static u32 ppa_encode_alpha(u8 bg_mode, u8 bg_val, u8 fg_mode, u8 fg_val)
{
	u32 reg = 0;

	if (bg_mode == ESP_PPA_ALPHA_FIX_VALUE)
		reg |= FIELD_PREP(PPA_BLEND0_ALPHA_MOD, 1) | FIELD_PREP(PPA_BLEND0_FIX_ALPHA, bg_val);
	else if (bg_mode == ESP_PPA_ALPHA_SCALE)
		reg |= FIELD_PREP(PPA_BLEND0_ALPHA_MOD, 2) | FIELD_PREP(PPA_BLEND0_FIX_ALPHA, bg_val);
	else if (bg_mode == ESP_PPA_ALPHA_INVERT)
		reg |= PPA_BLEND0_ALPHA_INV;

	if (fg_mode == ESP_PPA_ALPHA_FIX_VALUE)
		reg |= FIELD_PREP(PPA_BLEND1_ALPHA_MOD, 1) | FIELD_PREP(PPA_BLEND1_FIX_ALPHA, fg_val);
	else if (fg_mode == ESP_PPA_ALPHA_SCALE)
		reg |= FIELD_PREP(PPA_BLEND1_ALPHA_MOD, 2) | FIELD_PREP(PPA_BLEND1_FIX_ALPHA, fg_val);
	else if (fg_mode == ESP_PPA_ALPHA_INVERT)
		reg |= PPA_BLEND1_ALPHA_INV;

	return reg;
}

static int ppa_do_blend_ex(struct ppa_device *ppa,
			   const struct esp_ppa_blend_ex_req *ex)
{
	const struct esp_ppa_blend_req *req = &ex->base;
	struct esp_dma2d_ppa_rect bg_rect, fg_rect, dst_rect;
	struct dma_async_tx_descriptor *bg_desc, *fg_desc = NULL;
	struct dma_chan *bg_chan, *fg_chan = NULL;
	dma_cookie_t c1, c2;
	dma_addr_t bg_dma = DMA_MAPPING_ERROR, fg_dma = DMA_MAPPING_ERROR;
	dma_addr_t dst_dma = DMA_MAPPING_ERROR;
	size_t bg_sz, fg_sz = 0, dst_sz;
	void *bg_buf = NULL, *fg_buf = NULL, *dst_buf = NULL;
	u8 bg_cm, bg_pbyte, bg_bpp, fg_cm = PPA_CM_RGB565, fg_pbyte = 0, fg_bpp = 0;
	u8 dst_cm, dst_pbyte, dst_bpp;
	bool bypass = !!(ex->flags & ESP_PPA_BLEND_FLAG_BYPASS);
	u32 mode = 0;
	int ret;

	if (!req->bg_ptr || (!bypass && !req->fg_ptr) || !req->dst_ptr ||
	    !req->width || !req->height ||
	    req->width > PPA_MAX_DIMENSION || req->height > PPA_MAX_DIMENSION ||
	    req->bg_alpha_mode > ESP_PPA_ALPHA_INVERT ||
	    (!bypass && req->fg_alpha_mode > ESP_PPA_ALPHA_INVERT))
		return -EINVAL;
	if ((ex->flags & ESP_PPA_BLEND_FLAG_BYPASS) && !ppa->cfg->has_blend_bypass)
		return -EOPNOTSUPP;
	if (ex->flags & ~(ESP_PPA_BLEND_FLAG_BYPASS |
			  ESP_PPA_BLEND_FLAG_COLORKEY_FG |
			  ESP_PPA_BLEND_FLAG_COLORKEY_BG))
		return -EINVAL;
	if (ppa_pixfmt_info(req->bg_pixfmt, &bg_cm, &bg_pbyte, &bg_bpp) ||
	    ppa_pixfmt_info(req->dst_pixfmt, &dst_cm, &dst_pbyte, &dst_bpp) ||
	    (!bypass && (ppa_pixfmt_info(req->fg_pixfmt, &fg_cm, &fg_pbyte, &fg_bpp) ||
			 fg_cm == PPA_CM_GRAY8)))
		return -EINVAL;

	bg_sz = (size_t)req->width * req->height * bg_bpp;
	dst_sz = (size_t)req->width * req->height * dst_bpp;
	if (!bypass)
		fg_sz = (size_t)req->width * req->height * fg_bpp;
	if (bg_sz > PPA_MAX_IOCTL_BUF || fg_sz > PPA_MAX_IOCTL_BUF ||
	    dst_sz > PPA_MAX_IOCTL_BUF)
		return -EINVAL;

	bg_buf = kmalloc(ALIGN(bg_sz, 64), GFP_KERNEL);
	dst_buf = kmalloc(ALIGN(dst_sz, 64), GFP_KERNEL);
	if (!bypass)
		fg_buf = kmalloc(ALIGN(fg_sz, 64), GFP_KERNEL);
	if (!bg_buf || (!bypass && !fg_buf) || !dst_buf) {
		ret = -ENOMEM;
		goto free_bufs;
	}
	if (copy_from_user(bg_buf, u64_to_user_ptr(req->bg_ptr), bg_sz) ||
	    (!bypass && copy_from_user(fg_buf, u64_to_user_ptr(req->fg_ptr), fg_sz))) {
		ret = -EFAULT;
		goto free_bufs;
	}

	bg_dma = dma_map_single(ppa->dev, bg_buf, bg_sz, DMA_TO_DEVICE);
	if (!bypass)
		fg_dma = dma_map_single(ppa->dev, fg_buf, fg_sz, DMA_TO_DEVICE);
	dst_dma = dma_map_single(ppa->dev, dst_buf, dst_sz, DMA_FROM_DEVICE);
	if (dma_mapping_error(ppa->dev, bg_dma) ||
	    (!bypass && dma_mapping_error(ppa->dev, fg_dma)) ||
	    dma_mapping_error(ppa->dev, dst_dma)) {
		ret = -ENOMEM;
		goto unmap_bufs;
	}

	mutex_lock(&ppa->hw_lock);
	bg_chan = dma_request_chan(ppa->dev, "srm");
	if (IS_ERR(bg_chan)) {
		ret = PTR_ERR(bg_chan);
		goto unlock_hw;
	}
	if (!bypass) {
		fg_chan = dma_request_chan(ppa->dev, "fg");
		if (IS_ERR(fg_chan)) {
			ret = PTR_ERR(fg_chan);
			goto release_bg;
		}
	}
	ret = clk_prepare_enable(ppa->clk);
	if (ret)
		goto release_fg;
	ret = reset_control_reset(ppa->reset);
	if (ret)
		goto disable_clk;

	writel(PPA_REG_CLK, ppa->base + PPA_REG_CONF);
	writel(PPA_BLEND_RST, ppa->base + PPA_BLEND_TRANS_MODE);
	writel(0, ppa->base + PPA_BLEND_TRANS_MODE);
	writel(PPA_BLEND_IRQS, ppa->base + PPA_INT_CLR);

	bg_rect = (struct esp_dma2d_ppa_rect) {
		.address = bg_dma, .pic_w = req->width, .pic_h = req->height,
		.block_w = req->width, .block_h = req->height, .pbyte = bg_pbyte,
	};
	dst_rect = (struct esp_dma2d_ppa_rect) {
		.address = dst_dma, .pic_w = req->width, .pic_h = req->height,
		.block_w = req->width, .block_h = req->height, .pbyte = dst_pbyte,
	};

	bg_desc = esp_dma2d_prep_ppa_blend_bg(bg_chan, &bg_rect, &dst_rect,
					      DMA_CTRL_ACK | DMA_PREP_INTERRUPT);
	if (!bypass) {
		fg_rect = (struct esp_dma2d_ppa_rect) {
			.address = fg_dma, .pic_w = req->width, .pic_h = req->height,
			.block_w = req->width, .block_h = req->height, .pbyte = fg_pbyte,
		};
		fg_desc = esp_dma2d_prep_ppa_blend_fg(fg_chan, &fg_rect,
						      DMA_CTRL_ACK | DMA_PREP_INTERRUPT);
	}
	if (!bg_desc || (!bypass && !fg_desc)) {
		ret = -EIO;
		goto disable_clk;
	}

	reinit_completion(&ppa->dma_done);
	bg_desc->callback_result = ppa_dma_complete;
	bg_desc->callback_param = ppa;
	c1 = dmaengine_submit(bg_desc);
	ret = dma_submit_error(c1);
	if (!bypass && !ret) {
		reinit_completion(&ppa->fg_done);
		fg_desc->callback_result = ppa_fg_complete;
		fg_desc->callback_param = ppa;
		c2 = dmaengine_submit(fg_desc);
		ret = dma_submit_error(c2);
	}
	if (ret)
		goto disable_clk;

	dma_async_issue_pending(bg_chan);
	if (!bypass)
		dma_async_issue_pending(fg_chan);

	writel(FIELD_PREP(PPA_BLEND0_RX_CM, bg_cm) |
	       FIELD_PREP(PPA_BLEND1_RX_CM, fg_cm) |
	       FIELD_PREP(PPA_BLEND_TX_CM, dst_cm),
	       ppa->base + PPA_BLEND_COLOR);
	writel(0, ppa->base + PPA_BLEND_BYTE_ORDER);
	writel(ppa_encode_alpha(req->bg_alpha_mode, req->bg_alpha,
				req->fg_alpha_mode, req->fg_alpha),
	       ppa->base + PPA_BLEND_FIX_ALPHA);
	writel(FIELD_PREP(PPA_BLEND_HB, req->width) |
	       FIELD_PREP(PPA_BLEND_VB, req->height),
	       ppa->base + PPA_BLEND_TX_SIZE);

	if (ex->flags & ESP_PPA_BLEND_FLAG_COLORKEY_BG) {
		writel(ex->bg_ck_low & 0x00ffffff, ppa->base + PPA_CK_BG_LOW);
		writel(ex->bg_ck_high & 0x00ffffff, ppa->base + PPA_CK_BG_HIGH);
	} else {
		writel(0x00ffffff, ppa->base + PPA_CK_BG_LOW);
		writel(0x00000000, ppa->base + PPA_CK_BG_HIGH);
	}
	if (ex->flags & ESP_PPA_BLEND_FLAG_COLORKEY_FG) {
		writel(ex->fg_ck_low & 0x00ffffff, ppa->base + PPA_CK_FG_LOW);
		writel(ex->fg_ck_high & 0x00ffffff, ppa->base + PPA_CK_FG_HIGH);
	} else {
		writel(0x00ffffff, ppa->base + PPA_CK_FG_LOW);
		writel(0x00000000, ppa->base + PPA_CK_FG_HIGH);
	}
	writel(ex->ck_default & 0x00ffffff, ppa->base + PPA_CK_DEFAULT);

	if (bypass) {
		/* BLEND_BYPASS replaces BLEND_EN on S31 to route BG straight to TX. */
		writel(PPA_BLEND_BYPASS, ppa->base + PPA_BLEND_TRANS_MODE);
		writel(PPA_BLEND_BYPASS | PPA_BLEND_MODE_UPDATE,
		       ppa->base + PPA_BLEND_TRANS_MODE);
	} else {
		ppa_blend_start(ppa, mode);
	}

	if (!wait_for_completion_timeout(&ppa->dma_done, msecs_to_jiffies(PPA_TIMEOUT_MS)))
		ret = -ETIMEDOUT;
	else if (ppa->dma_result != DMA_TRANS_NOERROR)
		ret = -EIO;
	if (!bypass && !ret &&
	    !wait_for_completion_timeout(&ppa->fg_done, msecs_to_jiffies(PPA_TIMEOUT_MS)))
		ret = -ETIMEDOUT;

	if (ret) {
		dev_err_ratelimited(ppa->dev, "BLEND failed: %d, st=%#x\n",
				    ret, readl(ppa->base + PPA_BLEND_ST));
		writel(PPA_BLEND_RST, ppa->base + PPA_BLEND_TRANS_MODE);
		writel(0, ppa->base + PPA_BLEND_TRANS_MODE);
		dmaengine_terminate_sync(bg_chan);
		if (fg_chan)
			dmaengine_terminate_sync(fg_chan);
	}

disable_clk:
	clk_disable_unprepare(ppa->clk);
release_fg:
	if (fg_chan)
		dma_release_channel(fg_chan);
release_bg:
	dma_release_channel(bg_chan);
unlock_hw:
	mutex_unlock(&ppa->hw_lock);
unmap_bufs:
	if (!dma_mapping_error(ppa->dev, dst_dma))
		dma_unmap_single(ppa->dev, dst_dma, dst_sz, DMA_FROM_DEVICE);
	if (!dma_mapping_error(ppa->dev, fg_dma))
		dma_unmap_single(ppa->dev, fg_dma, fg_sz, DMA_TO_DEVICE);
	if (!dma_mapping_error(ppa->dev, bg_dma))
		dma_unmap_single(ppa->dev, bg_dma, bg_sz, DMA_TO_DEVICE);
	if (!ret && copy_to_user(u64_to_user_ptr(req->dst_ptr), dst_buf, dst_sz))
		ret = -EFAULT;
free_bufs:
	kfree(dst_buf);
	kfree(fg_buf);
	kfree(bg_buf);
	return ret;
}

static long ppa_default_ioctl(struct file *file, void *fh, bool valid_prio,
			      unsigned int cmd, void *arg)
{
	struct ppa_device *ppa = video_drvdata(file);
	struct esp_ppa_blend_ex_req ex = {};

	switch (cmd) {
	case ESP_PPA_IOC_FILL:
		return ppa_do_fill(ppa, arg);
	case ESP_PPA_IOC_BLEND:
		ex.base = *(const struct esp_ppa_blend_req *)arg;
		return ppa_do_blend_ex(ppa, &ex);
	case ESP_PPA_IOC_BLEND_EX:
		return ppa_do_blend_ex(ppa, arg);
	default:
		return -ENOTTY;
	}
}

static int ppa_sync_mmap(struct ppa_device *ppa, struct vb2_buffer *buf,
			 dma_addr_t addr, size_t bytes, bool for_device)
{
#ifdef CONFIG_ESP32P4_MMU
	if (ppa->cfg->sync_p4_mmu_aliases &&
	    buf->memory == VB2_MEMORY_MMAP &&
	    !(for_device ? buf->skip_cache_sync_on_prepare :
			   buf->skip_cache_sync_on_finish))
		return esp32p4_mmu_sync_dma_aliases(dma_to_phys(ppa->dev, addr),
						    bytes, for_device);
#endif
	return 0;
}

static int ppa_process(struct ppa_context *ctx, struct vb2_v4l2_buffer *src,
		       struct vb2_v4l2_buffer *dst)
{
	struct ppa_device *ppa = ctx->ppa;
	struct esp_dma2d_image source = {
		.address = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0),
		.width = ctx->source.bytesperline / 2,
		.block_width = ctx->source.width,
		.height = ctx->source.height,
	};
	struct esp_dma2d_image target = {
		.address = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0),
		.width = ctx->target.bytesperline / 2,
		.block_width = ctx->compose.width,
		.block_height = ctx->compose.height,
		.x = ctx->compose.left,
		.y = ctx->compose.top,
		.height = ctx->target.height,
	};
	struct dma_async_tx_descriptor *desc;
	struct dma_chan *chan;
	dma_cookie_t cookie;
	u32 config, error;
	int ret;

	if ((u64)source.address < (u64)target.address + ctx->target.sizeimage &&
	    (u64)target.address < (u64)source.address + ctx->source.sizeimage)
		return -EINVAL;
	ret = ppa_scale_ctrl(ctx, &config);
	if (ret)
		return ret;
	mutex_lock(&ppa->hw_lock);
	ret = ppa_sync_mmap(ppa, &src->vb2_buf, source.address,
			    ctx->source.sizeimage, true);
	if (!ret)
		ret = ppa_sync_mmap(ppa, &dst->vb2_buf, target.address,
				    ctx->target.sizeimage, true);
	if (ret)
		goto unlock_hw;
	chan = dma_request_chan(ppa->dev, "srm");
	if (IS_ERR(chan)) {
		ret = PTR_ERR(chan);
		dev_err_ratelimited(ppa->dev, "SRM DMA channel: %d\n", ret);
		goto unlock_hw;
	}
	ret = clk_prepare_enable(ppa->clk);
	if (ret) {
		dev_err_ratelimited(ppa->dev, "SRM clock: %d\n", ret);
		goto release_channel;
	}
	ret = reset_control_reset(ppa->reset);
	if (ret) {
		dev_err_ratelimited(ppa->dev, "SRM reset: %d\n", ret);
		goto release;
	}
	writel(PPA_REG_CLK, ppa->base + PPA_REG_CONF);
	if (ppa->cfg->has_srm_bk_size) {
		writel(PPA_SRM_RESET, ppa->base + PPA_SRM_CTRL);
		writel(0, ppa->base + PPA_SRM_CTRL);
	}

	desc = esp_dma2d_prep_ppa_srm(chan, &source, &target,
				      DMA_CTRL_ACK | DMA_PREP_INTERRUPT);
	if (!desc) {
		ret = -EIO;
		dev_err_ratelimited(ppa->dev, "SRM DMA preparation failed\n");
		goto release;
	}
	reinit_completion(&ppa->dma_done);
	desc->callback_result = ppa_dma_complete;
	desc->callback_param = ppa;
	cookie = dmaengine_submit(desc);
	ret = dma_submit_error(cookie);
	if (ret)
		goto release;

	writel(PPA_SRM_IRQS, ppa->base + PPA_INT_CLR);
	if (ppa->cfg->has_srm_bk_size)
		writel(0, ppa->base + PPA_SRM_BYTE_ORDER);
	dma_async_issue_pending(chan);
	writel(PPA_SRM_RX_RGB565 | PPA_SRM_TX_RGB565, ppa->base + PPA_SRM_COLOR);
	writel(config, ppa->base + PPA_SRM_CTRL);
	writel(config | PPA_SRM_START, ppa->base + PPA_SRM_CTRL);
	if (!wait_for_completion_timeout(&ppa->dma_done, msecs_to_jiffies(PPA_TIMEOUT_MS)))
		ret = -ETIMEDOUT;
	else if (ppa->dma_result != DMA_TRANS_NOERROR)
		ret = -EIO;

	error = readl(ppa->base + PPA_SRM_ERROR);
	if (error)
		ret = -EIO;
	if (ret) {
		dev_err_ratelimited(ppa->dev, "SRM failed: %d, err=%#x, state=%#x\n",
				    ret, error, readl(ppa->base + PPA_SRM_STATUS));
		writel(PPA_SRM_RESET, ppa->base + PPA_SRM_CTRL);
		writel(0, ppa->base + PPA_SRM_CTRL);
		dmaengine_terminate_sync(chan);
	} else {
		ret = ppa_sync_mmap(ppa, &dst->vb2_buf, target.address,
				    ctx->target.sizeimage, false);
	}

release:
	clk_disable_unprepare(ppa->clk);
release_channel:
	dma_release_channel(chan);
unlock_hw:
	mutex_unlock(&ppa->hw_lock);
	return ret;
}

static void ppa_worker(struct work_struct *work)
{
	struct ppa_device *ppa = container_of(work, struct ppa_device, work);
	struct ppa_context *ctx = ppa->running;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);
	int ret = -ENODEV;

	if (!READ_ONCE(ppa->disconnected))
		ret = ppa_process(ctx, src, dst);
	if (!ret)
		v4l2_m2m_buf_copy_metadata(src, dst, true);
	else {
		dev_err_ratelimited(ppa->dev, "m2m job failed: %d\n", ret);
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
	}
	v4l2_m2m_buf_done_and_job_finish(ppa->m2m, m2m,
					 ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

static void ppa_run(void *data)
{
	struct ppa_context *ctx = data;

	ctx->ppa->running = ctx;
	schedule_work(&ctx->ppa->work);
}

static const struct v4l2_m2m_ops ppa_m2m_ops = {
	.device_run = ppa_run,
};

static void ppa_video_release(struct video_device *video)
{
	struct ppa_device *ppa = video_get_drvdata(video);

	v4l2_m2m_release(ppa->m2m);
	v4l2_device_unregister(&ppa->v4l2);
	kfree(ppa);
}

static int ppa_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct espressif_ppa_cfg *cfg;
	struct reset_control *reset;
	struct ppa_device *ppa;
	void __iomem *base;
	struct clk *clk;
	int ret;

	cfg = device_get_match_data(dev);
	if (!cfg)
		return -ENODEV;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);
	clk = devm_clk_get(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "cannot get clock\n");
	reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset), "cannot get reset\n");
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	ret = vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ppa = kzalloc(sizeof(*ppa), GFP_KERNEL);
	if (!ppa)
		return -ENOMEM;
	ppa->cfg = cfg;
	ppa->dev = dev;
	ppa->base = base;
	ppa->clk = clk;
	ppa->reset = reset;
	mutex_init(&ppa->lock);
	mutex_init(&ppa->hw_lock);
	init_completion(&ppa->dma_done);
	init_completion(&ppa->fg_done);
	INIT_WORK(&ppa->work, ppa_worker);

	ret = v4l2_device_register(dev, &ppa->v4l2);
	if (ret)
		goto free_ppa;
	ppa->m2m = v4l2_m2m_init(&ppa_m2m_ops);
	if (IS_ERR(ppa->m2m)) {
		ret = PTR_ERR(ppa->m2m);
		goto unregister;
	}

	ppa->video = (struct video_device) {
		.v4l2_dev = &ppa->v4l2,
		.fops = &ppa_fops,
		.ioctl_ops = &ppa_ioctl_ops,
		.release = ppa_video_release,
		.lock = &ppa->lock,
		.vfl_dir = VFL_DIR_M2M,
		.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING,
	};
	strscpy(ppa->video.name, cfg->name, sizeof(ppa->video.name));
	video_set_drvdata(&ppa->video, ppa);
	ret = video_register_device(&ppa->video, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto release_m2m;
	platform_set_drvdata(pdev, ppa);
	dev_info(dev, "registered /dev/%s (SRM + Fill + Blend)\n",
		 video_device_node_name(&ppa->video));
	return 0;

release_m2m:
	v4l2_m2m_release(ppa->m2m);
unregister:
	v4l2_device_unregister(&ppa->v4l2);
free_ppa:
	kfree(ppa);
	return ret;
}

static void ppa_remove(struct platform_device *pdev)
{
	struct ppa_device *ppa = platform_get_drvdata(pdev);

	mutex_lock(&ppa->lock);
	WRITE_ONCE(ppa->disconnected, true);
	mutex_unlock(&ppa->lock);
	v4l2_m2m_suspend(ppa->m2m);
	flush_work(&ppa->work);
	video_unregister_device(&ppa->video);
}

static const struct of_device_id ppa_match[] = {
	{ .compatible = "espressif,esp32p4-ppa", .data = &esp32p4_ppa_cfg },
	{ .compatible = "espressif,esp32s31-ppa", .data = &esp32s31_ppa_cfg },
	{ }
};
MODULE_DEVICE_TABLE(of, ppa_match);

static struct platform_driver ppa_driver = {
	.probe = ppa_probe,
	.remove = ppa_remove,
	.driver = {
		.name = "espressif-ppa",
		.of_match_table = ppa_match,
	},
};
module_platform_driver(ppa_driver);

MODULE_DESCRIPTION("Espressif ESP32-P4 / ESP32-S31 V4L2 Pixel Processing Accelerator");
MODULE_LICENSE("GPL");
