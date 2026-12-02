// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple T8010 video encoder: the V4L2 stateful encoder interface (mem2mem).
 *
 * OUTPUT takes NV12 frames, CAPTURE gives H.264 or HEVC access units in
 * Annex B form, in coding order: with B pictures a group's last frame (its
 * anchor) is coded before the frames before it, and the capture buffers
 * carry the timestamps of the frames they code. Every source frame gives
 * one access unit. One job finishes one picture; the firmware gets the
 * next one before the one before is done (their buffers stay queued until
 * then). The stream's settings are latched
 * from the formats and controls when its first picture is encoded; the
 * bitrate and key-frame requests also apply while it runs (from the next
 * picture posted). ENC_CMD_STOP drains (the last access unit carries
 * V4L2_BUF_FLAG_LAST), and stopping the CAPTURE queue ends the stream: the
 * next one starts with an IDR picture and its headers.
 */

#include <linux/sizes.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include "ave.h"

static inline struct ave_ctx *file_to_ctx(struct file *file)
{
	return ave_fh_to_ctx(file_to_v4l2_fh(file));
}

static const u32 ave_coded_fmts[] = { V4L2_PIX_FMT_H264, V4L2_PIX_FMT_HEVC };

static bool ave_is_coded(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ave_coded_fmts); i++)
		if (fourcc == ave_coded_fmts[i])
			return true;
	return false;
}

/* the smallest picture of the codec (the firmware's limits) */
static u32 ave_min_w(u32 codec)
{
	return codec == V4L2_PIX_FMT_HEVC ? AVE_MIN_W_HEVC : AVE_MIN_W;
}

static u32 ave_min_h(u32 codec)
{
	return codec == V4L2_PIX_FMT_HEVC ? AVE_MIN_H_HEVC : AVE_MIN_H;
}

/*
 * The source: NV12 in one plane, chroma right after height lines of luma;
 * for HEVC also P010, the same with 16-bit samples (10 bits in the top).
 */
static void ave_fill_raw(struct v4l2_pix_format_mplane *f, u32 codec)
{
	u32 w = ALIGN(clamp(f->width, ave_min_w(codec), AVE_MAX_W), 2);
	u32 h = ALIGN(clamp(f->height, ave_min_h(codec), AVE_MAX_H), 2);
	bool ten = f->pixelformat == V4L2_PIX_FMT_P010 && codec == V4L2_PIX_FMT_HEVC;
	u32 bpl = f->plane_fmt[0].bytesperline, row = ten ? 2 * w : w;

	if (bpl < row || bpl > AVE_MAX_STRIDE || bpl % AVE_STRIDE_ALIGN)
		bpl = ALIGN(row, AVE_STRIDE_ALIGN);
	f->width = w;
	f->height = h;
	f->pixelformat = ten ? V4L2_PIX_FMT_P010 : V4L2_PIX_FMT_NV12;
	f->field = V4L2_FIELD_NONE;
	f->num_planes = 1;
	f->flags = 0;
	f->plane_fmt[0].bytesperline = bpl;
	f->plane_fmt[0].sizeimage = bpl * h * 3 / 2;
	if (f->colorspace == V4L2_COLORSPACE_DEFAULT)
		f->colorspace = V4L2_COLORSPACE_REC709;
	memset(f->plane_fmt[0].reserved, 0, sizeof(f->plane_fmt[0].reserved));
	memset(f->reserved, 0, sizeof(f->reserved));
}

/* an access unit: at least half a source frame, at most 32 MB */
static void ave_fill_coded(const struct ave_ctx *ctx, struct v4l2_pix_format_mplane *f)
{
	const struct v4l2_pix_format_mplane *src = &ctx->src_fmt;
	u32 min = max_t(u32, src->width * src->height * 3 / 4, SZ_512K);

	if (!ave_is_coded(f->pixelformat))
		f->pixelformat = V4L2_PIX_FMT_H264;
	f->width = src->width;
	f->height = src->height;
	f->field = V4L2_FIELD_NONE;
	f->num_planes = 1;
	f->flags = 0;
	f->plane_fmt[0].bytesperline = 0;
	f->plane_fmt[0].sizeimage = clamp_t(u32, f->plane_fmt[0].sizeimage, min, SZ_32M);
	f->colorspace = src->colorspace;
	f->xfer_func = src->xfer_func;
	f->ycbcr_enc = src->ycbcr_enc;
	f->quantization = src->quantization;
	memset(f->plane_fmt[0].reserved, 0, sizeof(f->plane_fmt[0].reserved));
	memset(f->reserved, 0, sizeof(f->reserved));
}

static int ave_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "apple-ave", sizeof(cap->driver));
	strscpy(cap->card, "Apple T8010 video encoder", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:apple-ave", sizeof(cap->bus_info));
	return 0;
}

static int ave_enum_fmt_cap(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(ave_coded_fmts))
		return -EINVAL;
	f->pixelformat = ave_coded_fmts[f->index];
	f->flags = V4L2_FMT_FLAG_COMPRESSED;
	return 0;
}

static int ave_enum_fmt_out(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	bool hevc = file_to_ctx(file)->dst_fmt.pixelformat == V4L2_PIX_FMT_HEVC;

	if (f->index > (hevc ? 1 : 0))
		return -EINVAL;
	f->pixelformat = f->index ? V4L2_PIX_FMT_P010 : V4L2_PIX_FMT_NV12;
	return 0;
}

static int ave_enum_framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *fs)
{
	/* the source's: those of the coded format set */
	u32 codec = ave_is_coded(fs->pixel_format) ? fs->pixel_format :
		    file_to_ctx(file)->dst_fmt.pixelformat;

	if (fs->index ||
	    (!ave_is_coded(fs->pixel_format) && fs->pixel_format != V4L2_PIX_FMT_NV12 &&
	     fs->pixel_format != V4L2_PIX_FMT_P010))
		return -EINVAL;
	fs->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fs->stepwise.min_width = ave_min_w(codec);
	fs->stepwise.max_width = AVE_MAX_W;
	fs->stepwise.step_width = 2;
	fs->stepwise.min_height = ave_min_h(codec);
	fs->stepwise.max_height = AVE_MAX_H;
	fs->stepwise.step_height = 2;
	return 0;
}

static int ave_g_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.pix_mp = file_to_ctx(file)->src_fmt;
	return 0;
}

static int ave_g_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.pix_mp = file_to_ctx(file)->dst_fmt;
	return 0;
}

static int ave_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	ave_fill_raw(&f->fmt.pix_mp, file_to_ctx(file)->dst_fmt.pixelformat);
	return 0;
}

static int ave_try_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	ave_fill_coded(file_to_ctx(file), &f->fmt.pix_mp);
	return 0;
}

static int ave_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct ave_ctx *ctx = file_to_ctx(file);

	/* a running stream keeps its size: stop the CAPTURE queue first */
	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)) || ctx->session)
		return -EBUSY;
	ave_fill_raw(&f->fmt.pix_mp, ctx->dst_fmt.pixelformat);
	ctx->src_fmt = f->fmt.pix_mp;
	ctx->crop = (struct v4l2_rect){ 0, 0, ctx->src_fmt.width, ctx->src_fmt.height };
	/* the coded size follows (while the CAPTURE queue has no buffers) */
	if (!vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		ave_fill_coded(ctx, &ctx->dst_fmt);
	return 0;
}

static int ave_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct ave_ctx *ctx = file_to_ctx(file);

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)))
		return -EBUSY;
	ave_fill_coded(ctx, &f->fmt.pix_mp);
	ctx->dst_fmt = f->fmt.pix_mp;
	/* H.264's smallest picture is larger than HEVC's: the source follows if it can */
	if (!vb2_is_busy(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) &&
	    (ctx->src_fmt.width < ave_min_w(ctx->dst_fmt.pixelformat) ||
	     ctx->src_fmt.height < ave_min_h(ctx->dst_fmt.pixelformat))) {
		ave_fill_raw(&ctx->src_fmt, ctx->dst_fmt.pixelformat);
		ctx->crop = (struct v4l2_rect){ 0, 0, ctx->src_fmt.width, ctx->src_fmt.height };
		ave_fill_coded(ctx, &ctx->dst_fmt);
		f->fmt.pix_mp = ctx->dst_fmt;
	}
	return 0;
}

/* the visible rectangle: OUTPUT crop */
static int ave_g_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct ave_ctx *ctx = file_to_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
		s->r = ctx->crop;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r = (struct v4l2_rect){ 0, 0, ctx->src_fmt.width, ctx->src_fmt.height };
		return 0;
	default:
		return -EINVAL;
	}
}

static int ave_s_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct ave_ctx *ctx = file_to_ctx(file);
	struct v4l2_rect r = s->r;

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT || s->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;
	if (ctx->session)
		return -EBUSY;
	/* the stream's frame cropping starts at the top left; even sizes for 4:2:0 */
	r.left = 0;
	r.top = 0;
	r.width = ALIGN(clamp_t(u32, r.width, ave_min_w(ctx->dst_fmt.pixelformat),
				ctx->src_fmt.width), 2);
	r.height = ALIGN(clamp_t(u32, r.height, ave_min_h(ctx->dst_fmt.pixelformat),
				 ctx->src_fmt.height), 2);
	r.width = min(r.width, ctx->src_fmt.width);
	r.height = min(r.height, ctx->src_fmt.height);
	ctx->crop = r;
	s->r = r;
	return 0;
}

static int ave_g_parm(struct file *file, void *priv, struct v4l2_streamparm *a)
{
	struct ave_ctx *ctx = file_to_ctx(file);
	struct v4l2_fract *tpf;

	if (V4L2_TYPE_IS_OUTPUT(a->type)) {
		a->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
		tpf = &a->parm.output.timeperframe;
	} else {
		a->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
		tpf = &a->parm.capture.timeperframe;
	}
	tpf->numerator = ctx->fps_den;
	tpf->denominator = ctx->fps_num;
	return 0;
}

static int ave_s_parm(struct file *file, void *priv, struct v4l2_streamparm *a)
{
	struct ave_ctx *ctx = file_to_ctx(file);
	struct v4l2_fract *tpf = V4L2_TYPE_IS_OUTPUT(a->type) ? &a->parm.output.timeperframe :
								 &a->parm.capture.timeperframe;

	/* 1 to 240 frames per second */
	if (tpf->numerator && tpf->denominator &&
	    tpf->denominator <= 240ULL * tpf->numerator && tpf->denominator >= tpf->numerator) {
		ctx->fps_num = tpf->denominator;
		ctx->fps_den = tpf->numerator;
	}
	return ave_g_parm(file, priv, a);
}

static int ave_encoder_cmd(struct file *file, void *priv, struct v4l2_encoder_cmd *ec)
{
	struct ave_ctx *ctx = file_to_ctx(file);
	static const struct v4l2_event eos = { .type = V4L2_EVENT_EOS };
	int ret;

	ret = v4l2_m2m_ioctl_try_encoder_cmd(file, priv, ec);
	if (ret)
		return ret;
	if (!vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    !vb2_is_streaming(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return 0;
	ret = v4l2_m2m_ioctl_encoder_cmd(file, priv, ec);
	if (ret)
		return ret;
	if (ec->cmd == V4L2_ENC_CMD_STOP) {
		struct v4l2_m2m_ctx *m = ctx->fh.m2m_ctx;

		spin_lock_irq(&ctx->sched_lock);
		if (m->is_draining && m->last_src_buf)
			ctx->drain_seq = m->last_src_buf->sequence;
		spin_unlock_irq(&ctx->sched_lock);
	}
	if (ec->cmd == V4L2_ENC_CMD_STOP && v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		v4l2_event_queue_fh(&ctx->fh, &eos);
	if (ec->cmd == V4L2_ENC_CMD_START)
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
	v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
	return 0;
}

static int ave_subscribe_event(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	default:
		return v4l2_ctrl_subscribe_event(fh, sub);
	}
}

static const struct v4l2_ioctl_ops ave_ioctl_ops = {
	.vidioc_querycap = ave_querycap,
	.vidioc_enum_fmt_vid_cap = ave_enum_fmt_cap,
	.vidioc_enum_fmt_vid_out = ave_enum_fmt_out,
	.vidioc_enum_framesizes = ave_enum_framesizes,
	.vidioc_g_fmt_vid_cap_mplane = ave_g_fmt_cap,
	.vidioc_g_fmt_vid_out_mplane = ave_g_fmt_out,
	.vidioc_try_fmt_vid_cap_mplane = ave_try_fmt_cap,
	.vidioc_try_fmt_vid_out_mplane = ave_try_fmt_out,
	.vidioc_s_fmt_vid_cap_mplane = ave_s_fmt_cap,
	.vidioc_s_fmt_vid_out_mplane = ave_s_fmt_out,
	.vidioc_g_selection = ave_g_selection,
	.vidioc_s_selection = ave_s_selection,
	.vidioc_g_parm = ave_g_parm,
	.vidioc_s_parm = ave_s_parm,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_encoder_cmd = ave_encoder_cmd,
	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_subscribe_event = ave_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* controls */

static int ave_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ave_ctx *ctx = container_of(ctrl->handler, struct ave_ctx, ctrls);

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		ctx->force_idr = true;
		return 0;
	case V4L2_CID_MPEG_VIDEO_BITRATE:
		/* the rate control takes it at the next picture */
		if (ctx->session)
			return ave_hw_set_bitrate(ctx, ctrl->val);
		return 0;
	case V4L2_CID_MPEG_VIDEO_B_FRAMES:
		/* a group's frames are all queued before its anchor is coded */
		if (ctx->ctrl_min_out)
			__v4l2_ctrl_s_ctrl(ctx->ctrl_min_out, 1 + ctrl->val);
		return 0;
	default:
		return 0;	/* read when the stream starts */
	}
}

static const struct v4l2_ctrl_ops ave_ctrl_ops = {
	.s_ctrl = ave_s_ctrl,
};

static int ave_init_ctrls(struct ave_ctx *ctx)
{
	struct v4l2_ctrl_handler *h = &ctx->ctrls;
	const struct v4l2_ctrl_ops *ops = &ave_ctrl_ops;
	struct v4l2_ctrl *c;

	v4l2_ctrl_handler_init(h, 32);
	v4l2_ctrl_new_std_menu(h, ops, V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
			       V4L2_MPEG_VIDEO_BITRATE_MODE_CQ, 0,
			       V4L2_MPEG_VIDEO_BITRATE_MODE_VBR);
	ctx->ctrl_bitrate = v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_BITRATE,
					      64000, 160000000, 1, 10000000);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_BITRATE_PEAK, 64000, 240000000, 1, 20000000);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 0, 1, 1, 1);
	/*
	 * Adaptive quantization by the blocks' variance, with a bit rate only.
	 * Off by default: on camera pictures it costs bytes for the same PSNR
	 * and SSIM (it moves quality from busy blocks to flat ones).
	 */
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_MB_RC_ENABLE, 0, 1, 1, 0);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_GOP_SIZE, 0, 32767, 1, 60);
	/* (not with H.264 baseline) each one is coded after the next anchor */
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_B_FRAMES, 0, AVE_MAX_B, 1, 0);
	v4l2_ctrl_new_std_menu(h, ops, V4L2_CID_MPEG_VIDEO_HEADER_MODE,
			       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME, 0,
			       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR, 0, 1, 1, 1);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 0, 0, 0, 0);
	/* slices of whole rows (H.264: macroblock rows, HEVC: CTB rows), at most 32 */
	v4l2_ctrl_new_std_menu(h, ops, V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MODE,
			       V4L2_MPEG_VIDEO_MULTI_SLICE_MODE_MAX_MB, 0,
			       V4L2_MPEG_VIDEO_MULTI_SLICE_MODE_SINGLE);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MAX_MB, 1,
			  (AVE_MAX_W / 16) * (AVE_MAX_H / 16), 1, 1);

	/* H.264 */
	v4l2_ctrl_new_std_menu(h, ops, V4L2_CID_MPEG_VIDEO_H264_PROFILE,
			       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
			       ~(BIT(V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE) |
				 BIT(V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE) |
				 BIT(V4L2_MPEG_VIDEO_H264_PROFILE_MAIN) |
				 BIT(V4L2_MPEG_VIDEO_H264_PROFILE_HIGH)),
			       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH);
	v4l2_ctrl_new_std_menu(h, ops, V4L2_CID_MPEG_VIDEO_H264_LEVEL,
			       V4L2_MPEG_VIDEO_H264_LEVEL_5_2, 0, V4L2_MPEG_VIDEO_H264_LEVEL_4_0);
	v4l2_ctrl_new_std_menu(h, ops, V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE,
			       V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC, 0,
			       V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_H264_I_PERIOD, 0, 32767, 1, 0);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP, 0, 51, 1, 26);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP, 0, 51, 1, 28);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_H264_B_FRAME_QP, 0, 51, 1, 30);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_H264_MIN_QP, 0, 51, 1, 10);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_H264_MAX_QP, 0, 51, 1, 51);

	/* HEVC */
	v4l2_ctrl_new_std_menu(h, ops, V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10,
			       ~(BIT(V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN) |
				 BIT(V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10)),
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN);
	v4l2_ctrl_new_std_menu(h, ops, V4L2_CID_MPEG_VIDEO_HEVC_LEVEL,
			       V4L2_MPEG_VIDEO_HEVC_LEVEL_6_2, 0, V4L2_MPEG_VIDEO_HEVC_LEVEL_4);
	v4l2_ctrl_new_std_menu(h, ops, V4L2_CID_MPEG_VIDEO_HEVC_TIER,
			       V4L2_MPEG_VIDEO_HEVC_TIER_HIGH, 0, V4L2_MPEG_VIDEO_HEVC_TIER_MAIN);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP, 0, 51, 1, 28);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP, 0, 51, 1, 30);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_HEVC_B_FRAME_QP, 0, 51, 1, 32);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP, 0, 51, 1, 10);
	v4l2_ctrl_new_std(h, ops, V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP, 0, 51, 1, 51);

	c = v4l2_ctrl_new_std(h, ops, V4L2_CID_MIN_BUFFERS_FOR_OUTPUT, 1, 1 + AVE_MAX_B, 1, 1);
	if (c)
		c->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	ctx->ctrl_min_out = c;
	if (h->error) {
		int ret = h->error;

		v4l2_ctrl_handler_free(h);
		return ret;
	}
	ctx->fh.ctrl_handler = h;
	return v4l2_ctrl_handler_setup(h);
}

static s32 ave_ctrl(struct ave_ctx *ctx, u32 id)
{
	return v4l2_ctrl_g_ctrl(v4l2_ctrl_find(&ctx->ctrls, id));
}

/* the stream's settings, from the formats and controls */
static void ave_latch_params(struct ave_ctx *ctx)
{
	struct ave_params *p = &ctx->params;
	bool h264 = ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_H264;

	memset(p, 0, sizeof(*p));
	p->codec = ctx->dst_fmt.pixelformat;
	p->width = ctx->src_fmt.width;
	p->height = ctx->src_fmt.height;
	p->stride = ctx->src_fmt.plane_fmt[0].bytesperline;
	p->src_ten = ctx->src_fmt.pixelformat == V4L2_PIX_FMT_P010;
	p->crop = ctx->crop;
	p->fps_num = ctx->fps_num;
	p->fps_den = ctx->fps_den;
	p->rc_mode = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE) ?
		     ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_BITRATE_MODE) :
		     V4L2_MPEG_VIDEO_BITRATE_MODE_CQ;
	p->bitrate = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_BITRATE);
	p->bitrate_peak = max_t(u32, p->bitrate, ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_BITRATE_PEAK));
	p->gop = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_GOP_SIZE);
	p->slice_mbs = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MODE) ==
		       V4L2_MPEG_VIDEO_MULTI_SLICE_MODE_MAX_MB ?
		       ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MAX_MB) : 0;
	p->headers_separate = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_HEADER_MODE) ==
			      V4L2_MPEG_VIDEO_HEADER_MODE_SEPARATE;
	p->headers_every_idr = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR);
	if (h264) {
		p->profile = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_H264_PROFILE);
		p->level = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_H264_LEVEL);
		p->cabac = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE) ==
			   V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC &&
			   p->profile != V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE &&
			   p->profile != V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE;
		p->qp_i = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP);
		p->qp_p = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP);
		p->qp_b = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_H264_B_FRAME_QP);
		/* (baseline has no B slices) */
		if (p->profile != V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE &&
		    p->profile != V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE)
			p->bframes = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_B_FRAMES);
		p->qp_min = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_H264_MIN_QP);
		p->qp_max = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_H264_MAX_QP);
	} else {
		p->profile = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_HEVC_PROFILE);
		p->level = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_HEVC_LEVEL);
		p->tier = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_HEVC_TIER);
		p->qp_i = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP);
		p->qp_p = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP);
		p->qp_b = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_HEVC_B_FRAME_QP);
		p->bframes = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_B_FRAMES);
		p->qp_min = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP);
		p->qp_max = ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP);
	}
	if (p->qp_max < p->qp_min)
		p->qp_max = p->qp_min;
	/*
	 * Not with constant QP (as x264): the blocks would move around the
	 * QP asked for, most of them below it.
	 */
	p->aq = p->rc_mode != V4L2_MPEG_VIDEO_BITRATE_MODE_CQ &&
		ave_ctrl(ctx, V4L2_CID_MPEG_VIDEO_MB_RC_ENABLE);
	p->colorspace = ctx->src_fmt.colorspace;
	p->xfer_func = ctx->src_fmt.xfer_func;
	p->ycbcr_enc = ctx->src_fmt.ycbcr_enc;
	p->quantization = ctx->src_fmt.quantization;
}

/* buffers */

static void ave_fail_all(struct ave_dev *ave);

static int ave_queue_setup(struct vb2_queue *vq, unsigned int *nbufs, unsigned int *nplanes,
			   unsigned int sizes[], struct device *alloc_devs[])
{
	struct ave_ctx *ctx = vb2_get_drv_priv(vq);
	const struct v4l2_pix_format_mplane *f =
		V4L2_TYPE_IS_OUTPUT(vq->type) ? &ctx->src_fmt : &ctx->dst_fmt;

	if (*nplanes)
		return *nplanes == 1 && sizes[0] >= f->plane_fmt[0].sizeimage ? 0 : -EINVAL;
	*nplanes = 1;
	sizes[0] = f->plane_fmt[0].sizeimage;
	return 0;
}

static int ave_buf_prepare(struct vb2_buffer *vb)
{
	struct ave_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	const struct v4l2_pix_format_mplane *f =
		V4L2_TYPE_IS_OUTPUT(vb->type) ? &ctx->src_fmt : &ctx->dst_fmt;

	if (vb2_plane_size(vb, 0) < f->plane_fmt[0].sizeimage)
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(vb->type)) {
		if (!vb2_get_plane_payload(vb, 0))
			vb2_set_plane_payload(vb, 0, f->plane_fmt[0].sizeimage);
		if (vb2_get_plane_payload(vb, 0) < f->plane_fmt[0].sizeimage)
			return -EINVAL;
	}
	return 0;
}

static void ave_buf_queue(struct vb2_buffer *vb)
{
	struct ave_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	static const struct v4l2_event eos = { .type = V4L2_EVENT_EOS };

	/* drained with nothing left to encode: this buffer is the empty last one */
	if (V4L2_TYPE_IS_CAPTURE(vb->type) && vb2_is_streaming(vb->vb2_queue) &&
	    v4l2_m2m_dst_buf_is_last(ctx->fh.m2m_ctx)) {
		vb2_set_plane_payload(vb, 0, 0);
		vbuf->field = V4L2_FIELD_NONE;
		vbuf->sequence = ctx->cap_seq++;
		v4l2_m2m_last_buffer_done(ctx->fh.m2m_ctx, vbuf);
		v4l2_event_queue_fh(&ctx->fh, &eos);
		return;
	}
	if (V4L2_TYPE_IS_OUTPUT(vb->type))
		vbuf->sequence = ctx->out_seq++;
	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static int ave_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct ave_ctx *ctx = vb2_get_drv_priv(q);

	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, q);
	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		ctx->out_seq = 0;
	} else {
		ctx->cap_seq = 0;
		ctx->frame_num = 0;
		ctx->headers_sent = false;
		/* a new stream: frames held for B pictures start it again */
		spin_lock_irq(&ctx->sched_lock);
		ctx->n_held = 0;
		ctx->next_held = 0;
		spin_unlock_irq(&ctx->sched_lock);
	}
	return 0;
}

static void ave_stop_streaming(struct vb2_queue *q)
{
	struct ave_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vb;
	static const struct v4l2_event eos = { .type = V4L2_EVENT_EOS };

	/*
	 * The mem2mem core has waited for the job (the oldest picture); the
	 * firmware may still have a later one, writing into its buffer.
	 */
	if (!wait_event_timeout(ctx->idle, !READ_ONCE(ctx->posted),
				msecs_to_jiffies(AVE_TIMEOUT_MS))) {
		ave_hw_timeout(ctx->ave);
		ave_fail_all(ctx->ave);
	}
	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		spin_lock_irq(&ctx->sched_lock);
		ctx->n_held = 0;
		ctx->next_held = 0;
		spin_unlock_irq(&ctx->sched_lock);
		while ((vb = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
		/* the source restarts: the next picture is a key frame */
		ctx->force_idr = true;
	} else {
		if (ctx->session)
			ave_hw_session_stop(ctx);
		while ((vb = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
	}
	v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, q);
	if (V4L2_TYPE_IS_OUTPUT(q->type) && v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		v4l2_event_queue_fh(&ctx->fh, &eos);
}

static const struct vb2_ops ave_qops = {
	.queue_setup = ave_queue_setup,
	.buf_prepare = ave_buf_prepare,
	.buf_queue = ave_buf_queue,
	.start_streaming = ave_start_streaming,
	.stop_streaming = ave_stop_streaming,
};

static int ave_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct ave_ctx *ctx = priv;
	struct ave_dev *ave = ctx->ave;
	struct vb2_queue *q[] = { src, dst };
	int i, ret;

	for (i = 0; i < 2; i++) {
		q[i]->type = i ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE :
				 V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
		q[i]->io_modes = VB2_MMAP | VB2_DMABUF;
		q[i]->drv_priv = ctx;
		q[i]->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
		q[i]->ops = &ave_qops;
		q[i]->mem_ops = &vb2_dma_contig_memops;
		q[i]->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q[i]->lock = &ave->lock;
		q[i]->dev = ave->dev;
		q[i]->min_queued_buffers = 1;
		ret = vb2_queue_init(q[i]);
		if (ret)
			return ret;
	}
	return 0;
}

/* jobs: one picture (or the separate headers) each */

static void ave_job_fail(struct ave_ctx *ctx, bool src_too)
{
	struct vb2_v4l2_buffer *vb;

	if (src_too) {
		vb = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		if (vb)
			v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
	}
	vb = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (vb)
		v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
	v4l2_m2m_job_finish(ctx->ave->m2m, ctx->fh.m2m_ctx);
}

/* the first @max ready buffers of a queue, oldest first */
static unsigned int ave_ready_bufs(struct v4l2_m2m_queue_ctx *q, struct vb2_v4l2_buffer **b,
				   unsigned int max)
{
	struct v4l2_m2m_buffer *mb;
	unsigned long flags;
	unsigned int n = 0;

	spin_lock_irqsave(&q->rdy_spinlock, flags);
	list_for_each_entry(mb, &q->rdy_queue, list) {
		if (n == max)
			break;
		b[n++] = &mb->vb;
	}
	spin_unlock_irqrestore(&q->rdy_spinlock, flags);
	return n;
}

/* the next picture to post, in coding order */
struct ave_next {
	struct vb2_v4l2_buffer *src;
	enum ave_pic_type type;
	u32 disp;			/* its frame's display number from the IDR */
	unsigned int n_held;		/* an anchor: the frames before it, to code as B */
	struct vb2_v4l2_buffer *held[AVE_MAX_B];
};

/*
 * The source frames not in a group yet, display order, at most @max; while
 * draining none queued after ENC_CMD_STOP (*@last: the last one before it
 * is among them). sched_lock held.
 */
static unsigned int ave_new_frames(struct ave_ctx *ctx, struct vb2_v4l2_buffer **b,
				   unsigned int max, bool *last)
{
	struct v4l2_m2m_ctx *m = ctx->fh.m2m_ctx;
	struct v4l2_m2m_queue_ctx *q = &m->out_q_ctx;
	struct v4l2_m2m_buffer *mb;
	unsigned int n = 0, i;
	unsigned long flags;
	bool taken;

	*last = false;
	spin_lock_irqsave(&q->rdy_spinlock, flags);
	list_for_each_entry(mb, &q->rdy_queue, list) {
		taken = false;
		for (i = 0; i < ctx->posted; i++)
			taken |= ctx->flight[i] == &mb->vb;
		for (i = ctx->next_held; i < ctx->n_held; i++)
			taken |= ctx->held[i] == &mb->vb;
		if (taken)
			continue;
		if (m->is_draining && (s32)(mb->vb.sequence - ctx->drain_seq) > 0)
			break;
		if (n == max)
			break;
		b[n++] = &mb->vb;
		if (m->is_draining && mb->vb.sequence == ctx->drain_seq) {
			*last = true;
			break;
		}
	}
	spin_unlock_irqrestore(&q->rdy_spinlock, flags);
	return n;
}

/*
 * What to post next (sched_lock held): a held B picture, or a new group:
 * an IDR picture when one is due, else up to bframes + 1 frames, not past
 * the next IDR, whose last is the anchor (P). Returns false when it has to
 * wait for more source frames.
 */
static bool ave_next_pic(struct ave_ctx *ctx, struct ave_next *nx)
{
	const struct ave_params *p = &ctx->params;
	struct vb2_v4l2_buffer *f[AVE_MAX_B + 1];
	unsigned int n, k, i;
	bool last;

	nx->n_held = 0;
	if (ctx->next_held < ctx->n_held) {
		nx->src = ctx->held[ctx->next_held];
		nx->type = AVE_PIC_B;
		nx->disp = ctx->held_disp + ctx->next_held;
		return true;
	}
	n = ave_new_frames(ctx, f, p->bframes + 1, &last);
	if (!n)
		return false;
	if (!ctx->frame_num || ctx->force_idr || (p->gop && ctx->disp >= p->gop)) {
		nx->src = f[0];
		nx->type = AVE_PIC_IDR;
		nx->disp = 0;
		return true;
	}
	k = p->bframes + 1;
	if (p->gop)
		k = min(k, p->gop - ctx->disp);
	if (n < k) {
		if (!last)
			return false;
		k = n;		/* the stream ends: a shorter group */
	}
	nx->src = f[k - 1];
	nx->type = AVE_PIC_P;
	nx->disp = ctx->disp + k - 1;
	nx->n_held = k - 1;
	for (i = 0; i < k - 1; i++)
		nx->held[i] = f[i];
	return true;
}

/* it is posted (sched_lock held) */
static void ave_take_pic(struct ave_ctx *ctx, const struct ave_next *nx)
{
	unsigned int i;

	switch (nx->type) {
	case AVE_PIC_B:
		ctx->next_held++;
		break;
	case AVE_PIC_IDR:
		ctx->disp = 1;
		ctx->n_held = 0;
		ctx->next_held = 0;
		ctx->force_idr = false;
		break;
	case AVE_PIC_P:
		for (i = 0; i < nx->n_held; i++)
			ctx->held[i] = nx->held[i];
		ctx->held_disp = ctx->disp;
		ctx->n_held = nx->n_held;
		ctx->next_held = 0;
		ctx->disp += nx->n_held + 1;
		break;
	}
	ctx->flight[ctx->posted++] = nx->src;
	ctx->frame_num++;
}

/*
 * Give the firmware the next pictures (run_lock held), up to
 * ave_hw_max_inflight() and the capture buffers ready. Returns false if
 * the oldest picture could not be posted (it is then in flight[0], and
 * the caller fails it).
 */
static bool ave_post_more(struct ave_ctx *ctx, enum ave_pic_type *failed)
{
	struct v4l2_m2m_ctx *m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *dst[AVE_MAX_INFLIGHT];
	unsigned int max = min_t(unsigned int, ave_hw_max_inflight(ctx), ARRAY_SIZE(dst));
	unsigned int nd = ave_ready_bufs(&m->cap_q_ctx, dst, max);
	struct ave_next nx;
	bool more;
	int ret;

	for (;;) {
		spin_lock_irq(&ctx->sched_lock);
		more = ctx->posted < nd && ave_next_pic(ctx, &nx);
		spin_unlock_irq(&ctx->sched_lock);
		if (!more)
			return true;
		ret = ave_hw_encode(ctx, nx.src, dst[ctx->posted], nx.type, nx.disp);
		if (ret) {
			dev_err_ratelimited(ctx->ave->dev, "cannot encode: %d\n", ret);
			if (ctx->posted)
				return true;	/* tried again after the oldest */
			spin_lock_irq(&ctx->sched_lock);
			ave_take_pic(ctx, &nx);
			spin_unlock_irq(&ctx->sched_lock);
			*failed = nx.type;
			return false;
		}
		spin_lock_irq(&ctx->sched_lock);
		ave_take_pic(ctx, &nx);
		spin_unlock_irq(&ctx->sched_lock);
	}
}

/* mem2mem: whether device_run would post a picture */
static int ave_job_ready(void *priv)
{
	struct ave_ctx *ctx = priv;
	struct ave_next nx;
	unsigned long flags;
	bool ready;

	if (!ctx->session)
		return 1;	/* device_run starts the stream */
	spin_lock_irqsave(&ctx->sched_lock, flags);
	ready = ave_next_pic(ctx, &nx);
	spin_unlock_irqrestore(&ctx->sched_lock, flags);
	return ready;
}

static void ave_device_run(void *priv)
{
	struct ave_ctx *ctx = priv;
	struct ave_dev *ave = ctx->ave;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	enum ave_pic_type type = AVE_PIC_P;
	unsigned long flags;
	bool ok;
	u32 bytes;
	int ret;

	if (!ctx->session) {
		ave_latch_params(ctx);
		ret = ave_hw_session_start(ctx);
		if (ret) {
			dev_err_ratelimited(ave->dev, "cannot start the stream: %d%s\n", ret,
					    ret == -EBUSY ? " (too many streams open)" : "");
			ave_job_fail(ctx, true);
			return;
		}
	}

	/* separate header mode: the stream's first buffer holds only its headers */
	if (ctx->params.headers_separate && !ctx->headers_sent && !ctx->posted) {
		ret = ave_hw_headers(ctx, dst, &bytes);
		if (ret) {
			ave_job_fail(ctx, false);
			return;
		}
		ctx->headers_sent = true;
		dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		v4l2_m2m_buf_copy_metadata(src, dst);
		dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
				V4L2_BUF_FLAG_BFRAME);
		dst->sequence = ctx->cap_seq++;
		vb2_set_plane_payload(&dst->vb2_buf, 0, bytes);
		v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
		v4l2_m2m_job_finish(ave->m2m, ctx->fh.m2m_ctx);
		return;
	}

	/*
	 * The job lasts until the oldest picture is done; meanwhile the
	 * firmware may have the next one too (ave_hw_max_inflight()).
	 */
	mutex_lock(&ave->run_lock);
	spin_lock_irqsave(&ave->irq_lock, flags);
	ave->running = ctx;
	spin_unlock_irqrestore(&ave->irq_lock, flags);
	ctx->job_held = true;
	if (!ctx->posted)
		mod_delayed_work(system_percpu_wq, &ave->watchdog,
				 msecs_to_jiffies(AVE_TIMEOUT_MS));
	ok = ave_post_more(ctx, &type);
	if (!ok)		/* the oldest one failed: as if the firmware had */
		ctx->posted = 1;
	if (!ctx->posted) {
		/*
		 * Nothing to post after all (the capture buffer went to a
		 * drain's empty last buffer since the job was queued, or the
		 * rest of a group of B pictures is not queued yet): done for
		 * now, or no picture would ever finish the job (a close then
		 * waited forever in v4l2_m2m_cancel_job()).
		 */
		cancel_delayed_work(&ave->watchdog);
		spin_lock_irqsave(&ave->irq_lock, flags);
		ave->running = NULL;
		spin_unlock_irqrestore(&ave->irq_lock, flags);
		ctx->job_held = false;
		mutex_unlock(&ave->run_lock);
		v4l2_m2m_job_finish(ave->m2m, ctx->fh.m2m_ctx);
		return;
	}
	mutex_unlock(&ave->run_lock);
	if (!ok)
		ave_frame_done(ave, 0, type, false);
}

/* the oldest picture in flight is done (ok false: failed or lost) */
void ave_frame_done(struct ave_dev *ave, u32 bytes, enum ave_pic_type type, bool ok)
{
	static const struct v4l2_event eos = { .type = V4L2_EVENT_EOS };
	struct vb2_v4l2_buffer *src, *dst, *rest;
	struct v4l2_m2m_ctx *m;
	struct ave_ctx *ctx;
	unsigned long flags;
	bool finish = false, last, rest_last;

	mutex_lock(&ave->run_lock);
	spin_lock_irqsave(&ave->irq_lock, flags);
	ctx = ave->running;
	spin_unlock_irqrestore(&ave->irq_lock, flags);
	if (!ctx || !ctx->posted) {
		mutex_unlock(&ave->run_lock);
		return;
	}
	m = ctx->fh.m2m_ctx;
	spin_lock_irqsave(&ctx->sched_lock, flags);
	src = ctx->flight[0];
	ctx->posted--;
	memmove(ctx->flight, ctx->flight + 1, ctx->posted * sizeof(ctx->flight[0]));
	if (!ok)	/* its group's B pictures lost their anchor: group them again */
		ctx->n_held = ctx->next_held;
	if (src)
		v4l2_m2m_src_buf_remove_by_buf(m, src);
	/* drained: nothing in flight, held, or queued before ENC_CMD_STOP is left */
	last = m->is_draining && !ctx->posted && ctx->next_held == ctx->n_held &&
	       !ave_new_frames(ctx, &rest, 1, &rest_last);
	spin_unlock_irqrestore(&ctx->sched_lock, flags);
	dst = v4l2_m2m_dst_buf_remove(m);
	if (WARN_ON(!src || !dst))
		goto out;
	v4l2_m2m_buf_copy_metadata(src, dst);
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME | V4L2_BUF_FLAG_BFRAME);
	dst->flags |= type == AVE_PIC_IDR ? V4L2_BUF_FLAG_KEYFRAME :
		      type == AVE_PIC_B ? V4L2_BUF_FLAG_BFRAME : V4L2_BUF_FLAG_PFRAME;
	dst->sequence = ctx->cap_seq++;
	vb2_set_plane_payload(&dst->vb2_buf, 0, ok ? bytes : 0);
	if (!ok)
		ctx->force_idr = true;	/* the reference may be gone */
	if (last) {
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_event_queue_fh(&ctx->fh, &eos);
		v4l2_m2m_mark_stopped(m);
	}
	v4l2_m2m_buf_done(src, ok ? VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR);
	v4l2_m2m_buf_done(dst, ok ? VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR);
out:
	if (ctx->posted)
		mod_delayed_work(system_percpu_wq, &ave->watchdog,
				 msecs_to_jiffies(AVE_TIMEOUT_MS));
	else
		cancel_delayed_work(&ave->watchdog);
	if (ctx->job_held) {
		ctx->job_held = false;
		finish = true;
	}
	if (!ctx->posted) {
		spin_lock_irqsave(&ave->irq_lock, flags);
		ave->running = NULL;
		spin_unlock_irqrestore(&ave->irq_lock, flags);
		wake_up(&ctx->idle);
	}
	mutex_unlock(&ave->run_lock);
	if (finish)
		v4l2_m2m_job_finish(ave->m2m, ctx->fh.m2m_ctx);
}

/* every picture in flight is lost (the firmware was reset) */
static void ave_fail_all(struct ave_dev *ave)
{
	struct ave_ctx *ctx;
	unsigned long flags;

	for (;;) {
		spin_lock_irqsave(&ave->irq_lock, flags);
		ctx = ave->running;
		spin_unlock_irqrestore(&ave->irq_lock, flags);
		if (!ctx)
			return;
		if (!READ_ONCE(ctx->posted))
			break;
		ave_frame_done(ave, 0, AVE_PIC_P, false);
	}
	/* a job held with nothing in flight: finish it (see ave_device_run()) */
	mutex_lock(&ave->run_lock);
	if (ave->running == ctx && !ctx->posted && ctx->job_held) {
		spin_lock_irqsave(&ave->irq_lock, flags);
		ave->running = NULL;
		spin_unlock_irqrestore(&ave->irq_lock, flags);
		ctx->job_held = false;
		mutex_unlock(&ave->run_lock);
		v4l2_m2m_job_finish(ave->m2m, ctx->fh.m2m_ctx);
		return;
	}
	mutex_unlock(&ave->run_lock);
}

static void ave_watchdog(struct work_struct *work)
{
	struct ave_dev *ave = container_of(to_delayed_work(work), struct ave_dev, watchdog);
	bool busy;

	spin_lock_irq(&ave->irq_lock);
	busy = ave->running;
	spin_unlock_irq(&ave->irq_lock);
	if (!busy)
		return;
	dev_err_ratelimited(ave->dev, "picture timed out\n");
	ave_hw_timeout(ave);
	ave_fail_all(ave);
}

static const struct v4l2_m2m_ops ave_m2m_ops = {
	.device_run = ave_device_run,
	.job_ready = ave_job_ready,
};

/* files */

static int ave_open(struct file *file)
{
	struct ave_dev *ave = video_drvdata(file);
	struct ave_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->ave = ave;
	ctx->src_fmt.width = 1920;
	ctx->src_fmt.height = 1080;
	ave_fill_raw(&ctx->src_fmt, V4L2_PIX_FMT_H264);
	ctx->crop = (struct v4l2_rect){ 0, 0, ctx->src_fmt.width, ctx->src_fmt.height };
	ctx->dst_fmt.pixelformat = V4L2_PIX_FMT_H264;
	ave_fill_coded(ctx, &ctx->dst_fmt);
	ctx->fps_num = 30;
	ctx->fps_den = 1;
	init_waitqueue_head(&ctx->idle);
	spin_lock_init(&ctx->sched_lock);

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ret = ave_init_ctrls(ctx);
	if (ret)
		goto err_free;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(ave->m2m, ctx, ave_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_ctrls;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_ctrls:
	v4l2_ctrl_handler_free(&ctx->ctrls);
err_free:
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int ave_release(struct file *file)
{
	struct ave_ctx *ctx = file_to_ctx(file);
	struct ave_dev *ave = ctx->ave;

	v4l2_fh_del(&ctx->fh, file);
	mutex_lock(&ave->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);	/* stops both queues */
	if (ctx->session)
		ave_hw_session_stop(ctx);
	mutex_unlock(&ave->lock);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations ave_fops = {
	.owner = THIS_MODULE,
	.open = ave_open,
	.release = ave_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

int ave_v4l2_register(struct ave_dev *ave)
{
	struct video_device *vdev = &ave->vdev;
	int ret;

	spin_lock_init(&ave->irq_lock);
	mutex_init(&ave->run_lock);
	INIT_DELAYED_WORK(&ave->watchdog, ave_watchdog);
	ret = v4l2_device_register(ave->dev, &ave->v4l2);
	if (ret)
		return ret;
	ave->m2m = v4l2_m2m_init(&ave_m2m_ops);
	if (IS_ERR(ave->m2m)) {
		ret = PTR_ERR(ave->m2m);
		goto err_v4l2;
	}
	strscpy(vdev->name, "apple-ave", sizeof(vdev->name));
	vdev->fops = &ave_fops;
	vdev->ioctl_ops = &ave_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->lock = &ave->lock;
	vdev->v4l2_dev = &ave->v4l2;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	video_set_drvdata(vdev, ave);
	/* after the decoder and the cameras, whose numbers scripts know */
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, 3);
	if (ret)
		goto err_m2m;
	dev_info(ave->dev, "H.264/HEVC encoder at /dev/video%d\n", vdev->num);
	return 0;

err_m2m:
	v4l2_m2m_release(ave->m2m);
err_v4l2:
	v4l2_device_unregister(&ave->v4l2);
	return ret;
}

void ave_v4l2_unregister(struct ave_dev *ave)
{
	video_unregister_device(&ave->vdev);
	cancel_delayed_work_sync(&ave->watchdog);
	v4l2_m2m_release(ave->m2m);
	v4l2_device_unregister(&ave->v4l2);
}
