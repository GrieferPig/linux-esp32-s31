// SPDX-License-Identifier: GPL-2.0-only
/* Stateless, frame-based HEVC decoder for Apple's A11. */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include "avd.h"

static struct avd_ctx *avd_file_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct avd_ctx, fh);
}

static int avd_try_ctrl(struct v4l2_ctrl *ctrl)
{
	const struct v4l2_ctrl_hevc_sps *sps = ctrl->p_new.p_hevc_sps;

	/* Allow the unconfigured control's default value. */
	if (!sps->pic_width_in_luma_samples)
		return 0;
	if (sps->chroma_format_idc != 1 || sps->bit_depth_luma_minus8 ||
	    sps->bit_depth_chroma_minus8 ||
	    sps->pic_width_in_luma_samples > AVD_MAX_WIDTH ||
	    sps->pic_height_in_luma_samples > AVD_MAX_HEIGHT)
		return -EINVAL;
	return 0;
}

static const struct v4l2_ctrl_ops avd_ctrl_ops = {
	.try_ctrl = avd_try_ctrl,
};

static int avd_controls_init(struct avd_ctx *ctx)
{
	struct v4l2_ctrl_handler *hdl = &ctx->ctrls;
	const struct v4l2_ctrl_config sps = {
		.id = V4L2_CID_STATELESS_HEVC_SPS,
		.ops = &avd_ctrl_ops,
	};
	const struct v4l2_ctrl_config pps = {
		.id = V4L2_CID_STATELESS_HEVC_PPS,
	};
	const struct v4l2_ctrl_config decode = {
		.id = V4L2_CID_STATELESS_HEVC_DECODE_PARAMS,
	};
	const struct v4l2_ctrl_config slices = {
		.id = V4L2_CID_STATELESS_HEVC_SLICE_PARAMS,
		.dims = { AVD_MAX_SLICES },
		.flags = V4L2_CTRL_FLAG_DYNAMIC_ARRAY,
	};
	const struct v4l2_ctrl_config entries = {
		.id = V4L2_CID_STATELESS_HEVC_ENTRY_POINT_OFFSETS,
		.dims = { AVD_MAX_TILES },
		.flags = V4L2_CTRL_FLAG_DYNAMIC_ARRAY,
		.max = U32_MAX,
		.step = 1,
	};
	const struct v4l2_ctrl_config scaling = {
		.id = V4L2_CID_STATELESS_HEVC_SCALING_MATRIX,
	};
	const struct v4l2_ctrl_config mode = {
		.id = V4L2_CID_STATELESS_HEVC_DECODE_MODE,
		.min = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
		.max = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
		.def = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
	};
	const struct v4l2_ctrl_config start_code = {
		.id = V4L2_CID_STATELESS_HEVC_START_CODE,
		.min = V4L2_STATELESS_HEVC_START_CODE_ANNEX_B,
		.max = V4L2_STATELESS_HEVC_START_CODE_ANNEX_B,
		.def = V4L2_STATELESS_HEVC_START_CODE_ANNEX_B,
	};

	v4l2_ctrl_handler_init(hdl, 10);
	ctx->sps = v4l2_ctrl_new_custom(hdl, &sps, NULL);
	ctx->pps = v4l2_ctrl_new_custom(hdl, &pps, NULL);
	ctx->decode = v4l2_ctrl_new_custom(hdl, &decode, NULL);
	ctx->slices = v4l2_ctrl_new_custom(hdl, &slices, NULL);
	ctx->entries = v4l2_ctrl_new_custom(hdl, &entries, NULL);
	ctx->scaling = v4l2_ctrl_new_custom(hdl, &scaling, NULL);
	v4l2_ctrl_new_custom(hdl, &mode, NULL);
	v4l2_ctrl_new_custom(hdl, &start_code, NULL);
	v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN, 0,
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN);
	v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_HEVC_LEVEL,
			       V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1, 0,
			       V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1);
	if (hdl->error)
		return hdl->error;

	ctx->fh.ctrl_handler = hdl;
	return v4l2_ctrl_handler_setup(hdl);
}

static int avd_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, AVD_NAME);
	strscpy(cap->card, "Apple AVD HEVC decoder");
	return 0;
}

static int avd_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;

	f->pixelformat = V4L2_TYPE_IS_OUTPUT(f->type) ? V4L2_PIX_FMT_HEVC_SLICE :
						       V4L2_PIX_FMT_NV12;
	return 0;
}

static int avd_enum_framesizes(struct file *file, void *priv,
			       struct v4l2_frmsizeenum *f)
{
	if (f->index || f->pixel_format != V4L2_PIX_FMT_HEVC_SLICE)
		return -EINVAL;

	f->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	f->stepwise.min_width = AVD_MIN_DIM;
	f->stepwise.min_height = AVD_MIN_DIM;
	f->stepwise.max_width = AVD_MAX_WIDTH;
	f->stepwise.max_height = AVD_MAX_HEIGHT;
	f->stepwise.step_width = 8;
	f->stepwise.step_height = 8;
	return 0;
}

static void avd_output_fmt(struct v4l2_pix_format_mplane *pix)
{
	u32 size = pix->plane_fmt[0].sizeimage;

	pix->width = ALIGN(clamp_t(u32, pix->width, AVD_MIN_DIM, AVD_MAX_WIDTH), 8);
	pix->height = ALIGN(clamp_t(u32, pix->height, AVD_MIN_DIM, AVD_MAX_HEIGHT), 8);
	pix->pixelformat = V4L2_PIX_FMT_HEVC_SLICE;
	pix->num_planes = 1;
	pix->field = V4L2_FIELD_NONE;
	pix->flags = 0;
	memset(pix->reserved, 0, sizeof(pix->reserved));
	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));
	size = max(size, pix->width * pix->height);
	pix->plane_fmt[0].sizeimage = clamp_t(u32, size, SZ_256K, AVD_MAX_BITSTREAM);
}

static void avd_capture_fmt(struct avd_ctx *ctx, struct v4l2_pix_format_mplane *pix)
{
	u32 stride = ALIGN(ctx->src_fmt.width, 64);

	*pix = ctx->src_fmt;
	pix->pixelformat = V4L2_PIX_FMT_NV12;
	pix->height = ALIGN(pix->height, 16);
	pix->plane_fmt[0].bytesperline = stride;
	pix->plane_fmt[0].sizeimage = stride * pix->height * 3 / 2;
}

static int avd_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	if (V4L2_TYPE_IS_OUTPUT(f->type))
		avd_output_fmt(&f->fmt.pix_mp);
	else
		avd_capture_fmt(avd_file_to_ctx(file), &f->fmt.pix_mp);
	return 0;
}

static int avd_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct avd_ctx *ctx = avd_file_to_ctx(file);

	f->fmt.pix_mp = V4L2_TYPE_IS_OUTPUT(f->type) ? ctx->src_fmt : ctx->dst_fmt;
	return 0;
}

static int avd_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct avd_ctx *ctx = avd_file_to_ctx(file);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (vb2_is_busy(v4l2_m2m_get_dst_vq(m2m)))
		return -EBUSY;
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		if (vb2_is_busy(v4l2_m2m_get_src_vq(m2m)))
			return -EBUSY;
		avd_output_fmt(&f->fmt.pix_mp);
		ctx->src_fmt = f->fmt.pix_mp;
	} else {
		avd_capture_fmt(ctx, &f->fmt.pix_mp);
	}
	avd_capture_fmt(ctx, &ctx->dst_fmt);
	return 0;
}

static int avd_g_selection(struct file *file, void *priv, struct v4l2_selection *sel)
{
	struct avd_ctx *ctx = avd_file_to_ctx(file);

	if (sel->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	sel->r.left = 0;
	sel->r.top = 0;
	switch (sel->target) {
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
	case V4L2_SEL_TGT_COMPOSE_PADDED:
		sel->r.width = ctx->dst_fmt.width;
		sel->r.height = ctx->dst_fmt.height;
		return 0;
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
		sel->r.width = ctx->src_fmt.width;
		sel->r.height = ctx->src_fmt.height;
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ioctl_ops avd_ioctl_ops = {
	.vidioc_querycap = avd_querycap,
	.vidioc_enum_framesizes = avd_enum_framesizes,
	.vidioc_enum_fmt_vid_out = avd_enum_fmt,
	.vidioc_enum_fmt_vid_cap = avd_enum_fmt,
	.vidioc_try_fmt_vid_out_mplane = avd_try_fmt,
	.vidioc_try_fmt_vid_cap_mplane = avd_try_fmt,
	.vidioc_g_fmt_vid_out_mplane = avd_g_fmt,
	.vidioc_g_fmt_vid_cap_mplane = avd_g_fmt,
	.vidioc_s_fmt_vid_out_mplane = avd_s_fmt,
	.vidioc_s_fmt_vid_cap_mplane = avd_s_fmt,
	.vidioc_g_selection = avd_g_selection,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_decoder_cmd = v4l2_m2m_ioctl_stateless_decoder_cmd,
	.vidioc_try_decoder_cmd = v4l2_m2m_ioctl_stateless_try_decoder_cmd,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static unsigned int avd_sizeimage(struct vb2_queue *q)
{
	struct avd_ctx *ctx = vb2_get_drv_priv(q);

	if (V4L2_TYPE_IS_OUTPUT(q->type))
		return ctx->src_fmt.plane_fmt[0].sizeimage;
	return ctx->dst_fmt.plane_fmt[0].sizeimage;
}

static int avd_queue_setup(struct vb2_queue *q, unsigned int *count,
			   unsigned int *planes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	u32 size = avd_sizeimage(q);

	if (*planes)
		return *planes == 1 && sizes[0] >= size ? 0 : -EINVAL;
	*planes = 1;
	sizes[0] = size;
	return 0;
}

static int avd_buf_out_validate(struct vb2_buffer *vb)
{
	/* The request API needs a valid field before the buffer is queued. */
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

static int avd_buf_prepare(struct vb2_buffer *vb)
{
	u32 size = avd_sizeimage(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(vb->type)) {
		u32 used = vb2_get_plane_payload(vb, 0);

		if (!used || used > size || vb->planes[0].data_offset >= used)
			return -EINVAL;
	} else {
		if (!IS_ALIGNED(vb2_dma_contig_plane_dma_addr(vb, 0), 128))
			return -EINVAL;
		vb2_set_plane_payload(vb, 0, size);
	}
	return 0;
}

static void avd_buf_queue(struct vb2_buffer *vb)
{
	struct avd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void avd_request_complete(struct vb2_buffer *vb)
{
	struct avd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_ctrl_request_complete(vb->req_obj.req, &ctx->ctrls);
}

static int avd_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct avd_ctx *ctx = vb2_get_drv_priv(q);

	if (V4L2_TYPE_IS_OUTPUT(q->type))
		ctx->src_sequence = 0;
	else
		ctx->dst_sequence = 0;
	return 0;
}

static void avd_stop_streaming(struct vb2_queue *q)
{
	struct avd_ctx *ctx = vb2_get_drv_priv(q);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *buf;

	/* Job completion wakes streamoff before the worker has returned. */
	flush_work(&ctx->work);
	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		while ((buf = v4l2_m2m_src_buf_remove(m2m))) {
			avd_request_complete(&buf->vb2_buf);
			v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
		}
	} else {
		while ((buf = v4l2_m2m_dst_buf_remove(m2m)))
			v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
	}

	avd_hevc_stop(ctx);
}

static const struct vb2_ops avd_queue_ops = {
	.queue_setup = avd_queue_setup,
	.buf_out_validate = avd_buf_out_validate,
	.buf_prepare = avd_buf_prepare,
	.buf_queue = avd_buf_queue,
	.buf_request_complete = avd_request_complete,
	.start_streaming = avd_start_streaming,
	.stop_streaming = avd_stop_streaming,
};

static int avd_queue_init_one(struct avd_ctx *ctx, struct vb2_queue *q,
			      enum v4l2_buf_type type)
{
	q->type = type;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = ctx;
	q->ops = &avd_queue_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	q->dma_attrs = DMA_ATTR_ALLOC_SINGLE_PAGES;
	q->lock = &ctx->avd->lock;
	q->dev = ctx->avd->dev;
	if (V4L2_TYPE_IS_OUTPUT(type)) {
		q->supports_requests = true;
		q->requires_requests = true;
	} else {
		q->allow_cache_hints = true;
	}
	return vb2_queue_init(q);
}

static int avd_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	int ret;

	ret = avd_queue_init_one(priv, src, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	if (ret)
		return ret;
	return avd_queue_init_one(priv, dst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
}

static int avd_request_validate(struct media_request *req)
{
	struct media_request_object *obj;
	struct v4l2_ctrl_handler *hdl;
	struct avd_ctx *ctx;
	struct vb2_buffer *vb;
	unsigned int count;
	bool valid;

	count = vb2_request_buffer_cnt(req);
	if (count != 1)
		return count ? -EINVAL : -ENOENT;

	list_for_each_entry(obj, &req->objects, list) {
		if (!vb2_request_object_is_buffer(obj))
			continue;
		vb = container_of(obj, struct vb2_buffer, req_obj);
		ctx = vb2_get_drv_priv(vb->vb2_queue);
		hdl = v4l2_ctrl_request_hdl_find(req, &ctx->ctrls);
		if (!hdl)
			return -ENOENT;
		valid = v4l2_ctrl_request_hdl_ctrl_find(hdl, ctx->slices->id) &&
			v4l2_ctrl_request_hdl_ctrl_find(hdl, ctx->decode->id);
		v4l2_ctrl_request_hdl_put(hdl);
		if (!valid)
			return -ENOENT;
		break;
	}
	return vb2_request_validate(req);
}

static const struct media_device_ops avd_media_ops = {
	.req_validate = avd_request_validate,
	.req_queue = v4l2_m2m_request_queue,
};

static void avd_work(struct work_struct *work)
{
	struct avd_ctx *ctx = container_of(work, struct avd_ctx, work);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);
	struct media_request *req = src->vb2_buf.req_obj.req;
	struct v4l2_ctrl_handler *hdl;
	int ret;

	src->sequence = ctx->src_sequence++;
	dst->sequence = ctx->dst_sequence++;
	v4l2_m2m_buf_copy_metadata(src, dst);
	dst->field = V4L2_FIELD_NONE;

	hdl = v4l2_ctrl_request_hdl_find(req, &ctx->ctrls);
	ctx->has_entries = hdl && v4l2_ctrl_request_hdl_ctrl_find(hdl, ctx->entries->id);
	v4l2_ctrl_request_hdl_put(hdl);
	ret = v4l2_ctrl_request_setup(req, &ctx->ctrls);
	if (!ret)
		ret = avd_hevc_decode(ctx, src, dst);
	v4l2_ctrl_request_complete(req, &ctx->ctrls);
	if (ret) {
		dev_dbg(ctx->avd->dev, "decode %u failed (%d)\n", src->sequence, ret);
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
	}
	v4l2_m2m_buf_done_and_job_finish(ctx->avd->m2m, m2m,
					 ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

static void avd_device_run(void *priv)
{
	struct avd_ctx *ctx = priv;

	schedule_work(&ctx->work);
}

static const struct v4l2_m2m_ops avd_m2m_ops = {
	.device_run = avd_device_run,
};

static int avd_open(struct file *file)
{
	struct avd_dev *avd = video_drvdata(file);
	struct avd_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->avd = avd;
	INIT_WORK(&ctx->work, avd_work);
	v4l2_fh_init(&ctx->fh, &avd->video);
	ctx->src_fmt.width = 1280;
	ctx->src_fmt.height = 720;
	ctx->src_fmt.colorspace = V4L2_COLORSPACE_REC709;
	avd_output_fmt(&ctx->src_fmt);
	avd_capture_fmt(ctx, &ctx->dst_fmt);

	ret = avd_controls_init(ctx);
	if (ret)
		goto err_fh;

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(avd->m2m, ctx, avd_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_fh;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_fh:
	v4l2_ctrl_handler_free(&ctx->ctrls);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int avd_release(struct file *file)
{
	struct avd_ctx *ctx = avd_file_to_ctx(file);

	mutex_lock(&ctx->avd->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	v4l2_fh_exit(&ctx->fh);
	mutex_unlock(&ctx->avd->lock);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations avd_fops = {
	.owner = THIS_MODULE,
	.open = avd_open,
	.release = avd_release,
	.unlocked_ioctl = video_ioctl2,
	.poll = v4l2_m2m_fop_poll,
	.mmap = v4l2_m2m_fop_mmap,
};

static void avd_device_release(struct v4l2_device *v4l2)
{
	struct avd_dev *avd = container_of(v4l2, struct avd_dev, v4l2);

	v4l2_m2m_release(avd->m2m);
	media_device_cleanup(&avd->media);
	v4l2_device_unregister(v4l2);
	mutex_destroy(&avd->lock);
	kfree(avd);
}

static int avd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct video_device *vdev;
	struct avd_dev *avd;
	int ret;

	avd = kzalloc_obj(*avd);
	if (!avd)
		return -ENOMEM;
	avd->dev = dev;
	avd->variant = device_get_match_data(dev);
	platform_set_drvdata(pdev, avd);

	ret = avd_hw_init(avd, pdev);
	if (ret)
		goto err_free;
	ret = vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));
	if (ret)
		goto err_hw;
	ret = v4l2_device_register(dev, &avd->v4l2);
	if (ret)
		goto err_hw;
	avd->m2m = v4l2_m2m_init(&avd_m2m_ops);
	if (IS_ERR(avd->m2m)) {
		ret = PTR_ERR(avd->m2m);
		goto err_v4l2;
	}

	mutex_init(&avd->lock);
	avd->media.dev = dev;
	avd->media.ops = &avd_media_ops;
	strscpy(avd->media.model, AVD_NAME);
	media_device_init(&avd->media);
	avd->v4l2.mdev = &avd->media;
	avd->v4l2.release = avd_device_release;
	vdev = &avd->video;
	vdev->v4l2_dev = &avd->v4l2;
	vdev->lock = &avd->lock;
	vdev->fops = &avd_fops;
	vdev->ioctl_ops = &avd_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	strscpy(vdev->name, AVD_NAME);
	video_set_drvdata(vdev, avd);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_put;
	ret = v4l2_m2m_register_media_controller(avd->m2m, vdev,
						 MEDIA_ENT_F_PROC_VIDEO_DECODER);
	if (ret)
		goto err_video;
	ret = media_device_register(&avd->media);
	if (ret)
		goto err_media;
	return 0;

err_media:
	v4l2_m2m_unregister_media_controller(avd->m2m);
err_video:
	video_unregister_device(vdev);
err_put:
	avd_hw_remove(avd);
	v4l2_device_put(&avd->v4l2);
	return ret;
err_v4l2:
	v4l2_device_unregister(&avd->v4l2);
err_hw:
	avd_hw_remove(avd);
err_free:
	kfree(avd);
	return ret;
}

static void avd_remove(struct platform_device *pdev)
{
	struct avd_dev *avd = platform_get_drvdata(pdev);

	mutex_lock(&avd->lock);
	v4l2_m2m_suspend(avd->m2m);
	mutex_unlock(&avd->lock);
	media_device_unregister(&avd->media);
	v4l2_m2m_unregister_media_controller(avd->m2m);
	video_unregister_device(&avd->video);
	avd_hw_remove(avd);
	/* Open file handles keep the media and queue objects alive. */
	v4l2_device_put(&avd->v4l2);
}

static int avd_suspend(struct device *dev)
{
	struct avd_dev *avd = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&avd->lock);
	v4l2_m2m_suspend(avd->m2m);
	ret = pm_runtime_force_suspend(dev);
	if (ret)
		v4l2_m2m_resume(avd->m2m);
	return ret;
}

static int avd_resume(struct device *dev)
{
	struct avd_dev *avd = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	if (!ret)
		v4l2_m2m_resume(avd->m2m);
	return ret;
}

static const struct dev_pm_ops avd_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(avd_suspend, avd_resume)
	RUNTIME_PM_OPS(avd_hw_suspend, NULL, NULL)
};

static const struct of_device_id avd_of_match[] = {
	{ .compatible = "apple,t8015-avd", .data = &avd_t8015 },
	{}
};
MODULE_DEVICE_TABLE(of, avd_of_match);

static struct platform_driver avd_driver = {
	.probe = avd_probe,
	.remove = avd_remove,
	.driver = {
		.name = AVD_NAME,
		.of_match_table = avd_of_match,
		.pm = pm_ptr(&avd_pm_ops),
	},
};
module_platform_driver(avd_driver);

MODULE_FIRMWARE("apple/avd-t8015.bin");
MODULE_DESCRIPTION("Apple A11 stateless HEVC decoder");
MODULE_IMPORT_NS("DMA_BUF");
MODULE_LICENSE("GPL");
