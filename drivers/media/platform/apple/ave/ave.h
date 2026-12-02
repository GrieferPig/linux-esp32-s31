/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple T8010 video encoder (AVE2): a V4L2 stateful encoder, H.264 and HEVC
 * from NV12.
 */
#ifndef AVE_H
#define AVE_H

#include <linux/interrupt.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>

#define AVE_MIN_W		192	/* the firmware's H.264 limits */
#define AVE_MIN_H		96
#define AVE_MIN_W_HEVC		160	/* and HEVC's (iOS's checks) */
#define AVE_MIN_H_HEVC		64
#define AVE_MAX_W		4096	/* iOS: H.264 and HEVC 4K30, 1080p60 */
#define AVE_MAX_H		2304
#define AVE_STRIDE_ALIGN	64	/* source lines */
#define AVE_MAX_STRIDE		8192
#define AVE_TIMEOUT_MS		2000	/* one picture */
#define AVE_MAX_B		2	/* B pictures between two anchors */
#define AVE_MAX_INFLIGHT	2	/* pictures the firmware has at once */

/* what a picture is coded as */
enum ave_pic_type {
	AVE_PIC_IDR,
	AVE_PIC_P,
	AVE_PIC_B,			/* not a reference */
};

struct ave_hw;

struct ave_dev {
	struct device *dev;
	struct v4l2_device v4l2;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m;
	struct mutex lock;		/* the video device's ioctls */
	struct ave_hw *hw;		/* ave_hw.c's state */
	spinlock_t irq_lock;		/* running */
	struct ave_ctx *running;	/* the context whose pictures are encoding */
	struct mutex run_lock;		/* posting pictures and completing them */
	struct delayed_work watchdog;
};

/* what a stream is encoded with: latched from the formats and controls when it starts */
struct ave_params {
	u32 codec;			/* V4L2_PIX_FMT_H264 or _HEVC */
	u32 width, height;		/* the source frame */
	u32 stride;			/* its bytes per line (both planes) */
	bool src_ten;			/* P010 (10-bit) rather than NV12; HEVC only */
	struct v4l2_rect crop;		/* what is coded as visible */
	u32 fps_num, fps_den;		/* frames per second: num / den */
	u32 rc_mode;			/* V4L2_MPEG_VIDEO_BITRATE_MODE_* */
	u32 bitrate;			/* bits per second (VBR, CBR) */
	u32 bitrate_peak;		/* VBR peak */
	u32 qp_i, qp_p, qp_b;		/* constant QP (CQ) */
	u32 qp_min, qp_max;
	bool aq;			/* adaptive quantization: a QP per 16x16 (not with CQ) */
	u32 gop;			/* frames from IDR to IDR (0: only the first) */
	u32 bframes;			/* B pictures between anchors (0..AVE_MAX_B) */
	u32 slice_mbs;			/* at most this many macroblocks a slice (0: one slice) */
	u32 profile, level;		/* V4L2 enums of the codec */
	u32 tier;			/* HEVC: V4L2_MPEG_VIDEO_HEVC_TIER_* */
	bool cabac;			/* H.264 entropy coding */
	bool headers_separate;		/* SPS/PPS (VPS) in a buffer of their own */
	bool headers_every_idr;		/* SPS/PPS (VPS) before every IDR picture */
	/* colorimetry for the VUI */
	u8 colorspace, xfer_func, ycbcr_enc, quantization;
};

struct ave_ctx {
	struct v4l2_fh fh;
	struct ave_dev *ave;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *ctrl_bitrate;
	struct v4l2_ctrl *ctrl_min_out;	/* MIN_BUFFERS_FOR_OUTPUT: 1 + B pictures */
	struct v4l2_pix_format_mplane src_fmt;	/* OUTPUT: raw NV12 */
	struct v4l2_pix_format_mplane dst_fmt;	/* CAPTURE: H.264 / HEVC */
	struct v4l2_rect crop;			/* the visible part of the source */
	u32 fps_num, fps_den;			/* S_PARM: frames per second num / den */
	struct ave_params params;
	void *session;			/* ave_hw.c's per-stream state, NULL when stopped */
	u32 out_seq, cap_seq;
	u32 frame_num;			/* pictures posted since the stream started */
	bool force_idr;			/* FORCE_KEY_FRAME, or the source restarted */
	bool headers_sent;		/* the separate header buffer went out */
	bool cur_headers;		/* the job in flight writes only the headers */
	/*
	 * Coding order. Source frames are taken in groups: the group's last
	 * frame (its anchor, I or P) is coded first, then the frames before
	 * it as B pictures, @held in display order. @disp numbers the frames
	 * in display order from the last IDR picture.
	 */
	spinlock_t sched_lock;		/* the fields below: job_ready() reads them */
	struct vb2_v4l2_buffer *held[AVE_MAX_B];
	unsigned int n_held, next_held;
	u32 disp;			/* of the next frame not in a group yet */
	u32 held_disp;			/* of held[0] */
	/*
	 * Pictures in flight: their source frames in @flight, in coding order
	 * (they stay queued until done, so draining works as for one); their
	 * capture buffers are the first @posted of that queue. The mem2mem
	 * job is held until the oldest is done.
	 */
	struct vb2_v4l2_buffer *flight[AVE_MAX_INFLIGHT];
	unsigned int posted;
	u32 drain_seq;			/* the sequence of the last frame before ENC_CMD_STOP */
	bool job_held;
	wait_queue_head_t idle;		/* posted went to 0 */
};

static inline struct ave_ctx *ave_fh_to_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct ave_ctx, fh);
}

/*
 * The hardware side (ave_hw.c). ave_hw_encode() starts one picture into the
 * capture buffer and returns; the firmware may have up to
 * ave_hw_max_inflight() of them, finishes them in order, and each answer
 * ends the oldest with ave_frame_done(). The session calls sleep; they are
 * serialised by the mem2mem core (one job at a time), run_lock and ave->lock.
 */
int ave_hw_init(struct ave_dev *ave, struct platform_device *pdev);
void ave_hw_remove(struct ave_dev *ave);
void ave_hw_suspend(struct ave_dev *ave);
int ave_hw_session_start(struct ave_ctx *ctx);
void ave_hw_session_stop(struct ave_ctx *ctx);
int ave_hw_headers(struct ave_ctx *ctx, struct vb2_v4l2_buffer *dst, u32 *bytes);
int ave_hw_encode(struct ave_ctx *ctx, struct vb2_v4l2_buffer *src,
		  struct vb2_v4l2_buffer *dst, enum ave_pic_type type, u32 disp);
unsigned int ave_hw_max_inflight(const struct ave_ctx *ctx);
int ave_hw_set_bitrate(struct ave_ctx *ctx, u32 bitrate);
void ave_hw_timeout(struct ave_dev *ave);

/* a picture is done: its bytes in the capture buffer (ok false: failed) */
void ave_frame_done(struct ave_dev *ave, u32 bytes, enum ave_pic_type type, bool ok);

int ave_v4l2_register(struct ave_dev *ave);
void ave_v4l2_unregister(struct ave_dev *ave);

#endif
