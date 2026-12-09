// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple M2 scaler and colour space converter ("MSR"): a V4L2 mem2mem scaler
 *
 * The S8000/S8003 (A9) scaler is the block iOS drives with
 * AppleM2ScalerCSCDriver through its AppleM2ScalerCSCHalMSR4 HAL (ADT
 * "scaler,s8000", hardware-version 3, version register 0x50000). It reads a
 * source surface and writes a destination surface through its own DART,
 * scaling with two polyphase filters on the way (9 taps vertically, 15
 * horizontally, 32 phases). There is no firmware: the host programs the two
 * surfaces and the scalers, starts a frame, and one interrupt ends it.
 *
 * This driver scales by up to 4:1 either way in each plane, rotates and
 * flips, and converts between YCbCr (2-plane 4:2:0, 4:2:2 and 4:4:4, packed
 * 4:2:2, 8 and 10 bits), RGB (32-bit in every byte order, 30-bit, 16-bit)
 * and greyscale. The source can be cropped. Each filter is computed for the
 * exact scale ratio and uses all the taps. Between YCbCr and RGB, or between
 * YCbCr encodings and ranges, the colour space converter runs a 3x3 matrix
 * with offsets; it does not change primaries or transfer functions.
 *
 * The pipeline: read and expand every sample to 10 bits; scale, chroma at its
 * own rate; convert; reduce the chroma to the destination's subsampling;
 * round to the destination's depth; write. RGB is scaled like 4:4:4, and
 * with the converter in use the scalers deliver 4:4:4 too.
 *
 * The register names are working names, read from the iOS driver; so are
 * the values written where only iOS's choice is known.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "apple-msr-filters.h"

#define MSR_NAME		"apple-msr"

/* Global control. Writing 1, then 0, to the version register latches it. */
#define MSR_VERSION		0x000
#define MSR_RESET		0x004
#define MSR_IRQ_EN		0x01c
#define  MSR_IRQ_DONE		BIT(0)
#define  MSR_IRQ_DEBUG		BIT(1)
#define  MSR_IRQ_RD_ERR		BIT(3)
#define  MSR_IRQ_WR_ERR		BIT(4)
#define  MSR_IRQ_ERRORS		(MSR_IRQ_DEBUG | MSR_IRQ_RD_ERR | MSR_IRQ_WR_ERR)
#define  MSR_IRQ_ALL		(MSR_IRQ_DONE | MSR_IRQ_ERRORS)
#define MSR_IRQ_STATUS		0x020
#define MSR_START		0x080
#define MSR_ALPHA		0x090		/* written where the source has no alpha */
#define  MSR_ALPHA_VAL		GENMASK(9, 0)
#define MSR_DMA_CFG		0x094
#define  MSR_DMA_CFG_DEFAULT	0xe0		/* iOS's value */
#define MSR_UPDATE_MASK		0x098
#define  MSR_UPDATE_ALL		GENMASK(31, 1)	/* iOS's value before a start */
#define MSR_DEBUG_STATUS	0x09c
/* two registers iOS sets right after a reset, to these values */
#define MSR_INIT_A0		0x0a0
#define  MSR_INIT_A0_VAL	1
#define MSR_INIT_C00		0xc00
#define  MSR_INIT_C00_VAL	0x3ff

/* One window per surface, source at 0x100 and destination at 0x200 */
#define MSR_SRC			0x100
#define MSR_DST			0x200
#define  MSR_PL_FORMAT		0x00
#define  MSR_PL_ADDR_Y		0x04
#define  MSR_PL_ADDR_C		0x08
#define  MSR_PL_PITCH_Y		0x0c
#define  MSR_PL_PITCH_C		0x10
#define  MSR_PL_OFFSET_Y	0x14
#define  MSR_PL_OFFSET_C	0x18
/*
 * Byte k of the swizzle register picks the channel for byte k of a 32-bit
 * pixel in memory, numbered as code 0x04 stores them: 0 B, 1 G, 2 R, 3 A.
 * The source reads the other way round: byte k gives the memory position
 * channel k comes from. Bit 31 alone keeps the code's order.
 */
#define  MSR_PL_SWIZZLE		0x24
#define   MSR_SWIZZLE_NONE	BIT(31)
#define  MSR_PL_SIZE		0x28
#define   MSR_PL_SIZE_W		GENMASK(14, 0)
#define   MSR_PL_SIZE_H		GENMASK(30, 16)

/*
 * The destination is the source turned clockwise by a number of quarter
 * turns, then flipped top to bottom if VFLIP is set. The scalers work after
 * the turn, in the destination's orientation: with an odd number of
 * quarters, the horizontal scaler reads the source's columns and the
 * vertical one its rows.
 */
#define MSR_ROTATION		0x300
#define  MSR_ROT_QUARTERS	GENMASK(1, 0)
#define  MSR_ROT_VFLIP		BIT(2)
/*
 * The colour space converter: out = M (in + pre) + post, on samples
 * normalised to 1.0, offsets in s2.13 and the matrix, row-major, in s3.12.
 * The channels are Y, Cb, Cr or R, G, B. All of it must be written: a reset
 * leaves the offsets non-zero.
 */
#define MSR_CSC_CTRL		0x600
#define  MSR_CSC_ENABLE		BIT(0)
#define MSR_CSC_PRE(i)		(0x604 + 4 * (i))
#define MSR_CSC_COEF(i)		(0x610 + 4 * (i))
#define MSR_CSC_POST(i)		(0x634 + 4 * (i))
#define  MSR_CSC_VAL		GENMASK(15, 0)
/*
 * Chroma reduction after the converter, to 4:2:x: each direction averages
 * pairs of samples with method 0 (methods 1 and 2 take the first and the
 * second sample).
 */
#define MSR_CHROMA_DOWN		0x900
#define  MSR_CHROMA_DOWN_H	BIT(0)
#define  MSR_CHROMA_DOWN_V	BIT(1)
/*
 * Dither when dropping bits: it adds a bias of about half the dropped step,
 * so the driver rounds instead.
 */
#define MSR_DITHER_CTRL		0xa00

/*
 * The vertical scaler at 0x1000, the horizontal one at 0x2000. Each scales
 * luma and chroma with steps and initial phases of their own. Steps are the
 * source/destination ratio in unsigned 3.19, initial phases a signed 1.20
 * fraction of a source pixel. Filter register i * 32 + p holds tap i of
 * phase p, a signed 4.12 coefficient for chroma and one for luma.
 */
#define MSR_SCALE_V		0x1000
#define MSR_SCALE_H		0x2000
#define  MSR_SC_ENABLE		0x00
#define  MSR_SC_INIT_Y		0x04
#define  MSR_SC_INIT_C		0x08
#define   MSR_SC_INIT		GENMASK(20, 0)
#define  MSR_SC_STEP_Y		0x0c
#define  MSR_SC_STEP_C		0x10
#define   MSR_SC_STEP		GENMASK(22, 1)
#define  MSR_SC_FILTER		0x400
#define   MSR_SC_COEF_C		GENMASK(31, 16)
#define   MSR_SC_COEF_Y		GENMASK(15, 0)
#define MSR_TAPS_V		9
#define MSR_TAPS_H		15
#define MSR_FILTER_PHASES	32
#define MSR_COEF_ONE		4096		/* 1.0 in 4.12 */

#define MSR_STEP_FRAC		19
#define MSR_STEP_ONE		BIT(MSR_STEP_FRAC)
#define MSR_INIT_ONE		BIT(20)

#define MSR_MIN_SIZE		16
#define MSR_MAX_SIZE		4096
/* the largest scale factor either way, in every plane */
#define MSR_MAX_RATIO		4
#define MSR_PITCH_ALIGN		64
#define MSR_TIMEOUT_MS		1000
#define MSR_AUTOSUSPEND_MS	200

enum msr_kind {
	MSR_YUV,
	MSR_RGB,
	MSR_GREY,	/* converts to greyscale only */
};

/**
 * struct msr_fmt - a pixel format the block reads and writes
 * @fourcc: the V4L2 pixel format
 * @code: the block's format code
 * @swizzle: the byte order of a 32-bit RGB format, as the destination's
 *	swizzle register takes it; 0 for the code's own order
 * @kind: YCbCr, RGB or greyscale
 * @cpp: bytes per pixel in the first plane
 * @planes: 2 with a plane of interleaved chroma after the luma one, else 1
 * @hsub: horizontal chroma subsampling, 1 without chroma
 * @vsub: vertical chroma subsampling, 1 without chroma
 */
struct msr_fmt {
	u32 fourcc;
	u8 code;
	u32 swizzle;
	enum msr_kind kind;
	u8 cpp, planes, hsub, vsub;
};

#define MSR_YUV_FMT(f, c, b, p, h, v) \
	{ .fourcc = V4L2_PIX_FMT_##f, .code = c, .kind = MSR_YUV, .cpp = b, \
	  .planes = p, .hsub = h, .vsub = v }
#define MSR_RGB_FMT(f, c, s, b) \
	{ .fourcc = V4L2_PIX_FMT_##f, .code = c, .swizzle = s, .kind = MSR_RGB, .cpp = b, \
	  .planes = 1, .hsub = 1, .vsub = 1 }

/* The codes are the A9's; each format works on either side */
static const struct msr_fmt msr_formats[] = {
	MSR_YUV_FMT(NV12, 0x10, 1, 2, 2, 2),
	MSR_YUV_FMT(NV16, 0x11, 1, 2, 2, 1),
	MSR_YUV_FMT(NV24, 0x12, 1, 2, 1, 1),
	MSR_YUV_FMT(YUYV, 0x08, 2, 1, 2, 1),
	MSR_YUV_FMT(P010, 0x14, 2, 2, 2, 2),	/* 10 bits at the top of 16 */
	MSR_YUV_FMT(Y210, 0x0c, 4, 1, 2, 1),
	{ .fourcc = V4L2_PIX_FMT_GREY, .code = 0x0a, .kind = MSR_GREY, .cpp = 1,
	  .planes = 1, .hsub = 1, .vsub = 1 },
	/* memory B, G, R, A is 0x03020100 */
	MSR_RGB_FMT(ABGR32, 0x04, 0x03020100, 4),
	MSR_RGB_FMT(XBGR32, 0x04, 0x03020100, 4),
	MSR_RGB_FMT(RGBA32, 0x04, 0x03000102, 4),
	MSR_RGB_FMT(RGBX32, 0x04, 0x03000102, 4),
	MSR_RGB_FMT(BGRA32, 0x04, 0x02010003, 4),
	MSR_RGB_FMT(BGRX32, 0x04, 0x02010003, 4),
	MSR_RGB_FMT(ARGB32, 0x04, 0x00010203, 4),
	MSR_RGB_FMT(XRGB32, 0x04, 0x00010203, 4),
	MSR_RGB_FMT(ARGB2101010, 0x01, 0, 4),
	MSR_RGB_FMT(RGB565, 0x00, 0, 2),
	MSR_RGB_FMT(ARGB555, 0x02, 0, 2),
	MSR_RGB_FMT(XRGB555, 0x02, 0, 2),
};

/**
 * struct msr_csc - a colour space conversion
 * @pre: the offsets added before the matrix, s2.13
 * @m: the matrix, row-major, s3.12
 * @post: the offsets added after it, s2.13
 */
struct msr_csc {
	s16 pre[3];
	s16 m[9];
	s16 post[3];
};

/*
 * YCbCr to RGB and back for BT.601, BT.709 and BT.2020, limited and full
 * range: the standard matrices for Kr/Kb 0.299/0.114, 0.2126/0.0722 and
 * 0.2627/0.0593, with limited range taken as Y' = 16/255 + 219/255 Y and
 * C' = 128/255 + 224/255 C, full range as C' = 128/255 + C. Computed by
 * rounding to the nearest; RGB is full range.
 */
static const struct msr_csc msr_csc_dec[3][2] = {
	{
		/* BT.601, limited range */
		{ { -514, -4112, -4112 }, { 4769, 0, 6537,
					    4769, -1605, -3330,
					    4769, 8263, 0 }, { 0, 0, 0 } },
		/* BT.601, full range */
		{ { 0, -4112, -4112 }, { 4096, 0, 5743,
					 4096, -1410, -2925,
					 4096, 7258, 0 }, { 0, 0, 0 } },
	}, {
		/* BT.709, limited range */
		{ { -514, -4112, -4112 }, { 4769, 0, 7343,
					    4769, -873, -2183,
					    4769, 8652, 0 }, { 0, 0, 0 } },
		/* BT.709, full range */
		{ { 0, -4112, -4112 }, { 4096, 0, 6450,
					 4096, -767, -1917,
					 4096, 7601, 0 }, { 0, 0, 0 } },
	}, {
		/* BT.2020, limited range */
		{ { -514, -4112, -4112 }, { 4769, 0, 6876,
					    4769, -767, -2664,
					    4769, 8773, 0 }, { 0, 0, 0 } },
		/* BT.2020, full range */
		{ { 0, -4112, -4112 }, { 4096, 0, 6040,
					 4096, -674, -2340,
					 4096, 7706, 0 }, { 0, 0, 0 } },
	},
};

static const struct msr_csc msr_csc_enc[3][2] = {
	{
		/* BT.601, limited range */
		{ { 0, 0, 0 }, { 1052, 2065, 401,
				 -607, -1192, 1799,
				 1799, -1506, -293 }, { 514, 4112, 4112 } },
		/* BT.601, full range */
		{ { 0, 0, 0 }, { 1225, 2404, 467,
				 -691, -1357, 2048,
				 2048, -1715, -333 }, { 0, 4112, 4112 } },
	}, {
		/* BT.709, limited range */
		{ { 0, 0, 0 }, { 748, 2516, 254,
				 -412, -1387, 1799,
				 1799, -1634, -165 }, { 514, 4112, 4112 } },
		/* BT.709, full range */
		{ { 0, 0, 0 }, { 871, 2929, 296,
				 -469, -1579, 2048,
				 2048, -1860, -188 }, { 0, 4112, 4112 } },
	}, {
		/* BT.2020, limited range */
		{ { 0, 0, 0 }, { 924, 2385, 209,
				 -502, -1297, 1799,
				 1799, -1654, -145 }, { 514, 4112, 4112 } },
		/* BT.2020, full range */
		{ { 0, 0, 0 }, { 1076, 2777, 243,
				 -572, -1476, 2048,
				 2048, -1883, -165 }, { 0, 4112, 4112 } },
	},
};

/* What a side's samples are, for the converter: RGB, or an encoding and range */
#define MSR_CSC_RGB		0
#define MSR_CSC_YUV(enc, full)	(1 + 2 * (enc) + (full))

/**
 * struct msr_dev - the scaler
 * @dev: the platform device
 * @regs: the block's registers
 * @irq: its interrupt
 * @v4l2_dev: the V4L2 device
 * @m2m: the mem2mem device
 * @vdev: the video device
 * @lock: serialises the ioctls and the vb2 queues of all contexts
 * @hw_lock: protects @cur, @started and @crop, and each context's crop,
 *	rotation and alpha
 * @cur: the context of the frame the block is running, until the interrupt
 *	handler or the watchdog takes it to end the job
 * @started: when the frame started
 * @crop: the frame's source rectangle
 * @watchdog: ends a frame that does not interrupt
 */
struct msr_dev {
	struct device *dev;
	void __iomem *regs;
	int irq;
	struct v4l2_device v4l2_dev;
	struct v4l2_m2m_dev *m2m;
	struct video_device vdev;
	struct mutex lock;		/* the ioctls and queues */
	spinlock_t hw_lock;		/* the running frame, the crops */
	struct msr_ctx *cur;
	ktime_t started;
	struct v4l2_rect crop;
	struct delayed_work watchdog;
};

/**
 * struct msr_filter - a scaler's filter registers, as computed for its steps
 * @step_y: the luma step they are for, 0 before the first frame
 * @step_c: the chroma step
 * @words: register i * 32 + p, tap i of phase p: chroma << 16 | luma
 */
struct msr_filter {
	u32 step_y, step_c;
	u32 words[MSR_TAPS_H * MSR_FILTER_PHASES];
};

/**
 * struct msr_ctx - one open file
 * @fh: the V4L2 file handle
 * @msr: the scaler
 * @out_fmt: the OUTPUT format, the source
 * @cap_fmt: the CAPTURE format, the destination
 * @src: the source's pixel format
 * @dst: the destination's pixel format
 * @crop: the part of the source that is scaled, under &msr_dev.hw_lock
 * @rotation: the rotation register's value, under &msr_dev.hw_lock
 * @alpha: the alpha register's value, under &msr_dev.hw_lock
 * @turned: the destination is turned by 90 or 270 degrees
 * @filter: the vertical and the horizontal scaler's filters, kept from frame
 *	to frame (a reset clears the block's copy); only the jobs use them
 * @hdl: the controls
 * @rotate: the rotate control
 * @hflip: the horizontal flip control
 * @vflip: the vertical flip control
 * @osequence: the next OUTPUT buffer's sequence number
 * @csequence: the next CAPTURE buffer's sequence number
 */
struct msr_ctx {
	struct v4l2_fh fh;
	struct msr_dev *msr;
	struct v4l2_pix_format_mplane out_fmt;
	struct v4l2_pix_format_mplane cap_fmt;
	const struct msr_fmt *src, *dst;
	struct v4l2_rect crop;
	u32 rotation, alpha;
	bool turned;
	struct msr_filter filter[2];
	struct v4l2_ctrl_handler hdl;
	struct v4l2_ctrl *rotate, *hflip, *vflip;
	u32 osequence, csequence;
};

/**
 * struct msr_pipe - how a source meets a destination
 * @shsub: the horizontal chroma subsampling the scalers read
 * @svsub: the vertical one
 * @dhsub: the horizontal chroma subsampling the scalers deliver
 * @dvsub: the vertical one
 * @from: what the converter takes, MSR_CSC_RGB or MSR_CSC_YUV()
 * @to: what it delivers; the same as @from without conversion
 */
struct msr_pipe {
	u8 shsub, svsub, dhsub, dvsub;
	u8 from, to;
};

/**
 * struct msr_orient - the destination in the source's orientation
 * @w: the destination length along the source's rows
 * @h: the destination length along the source's columns
 * @hsub: the destination's chroma subsampling along the source's rows
 * @vsub: the destination's chroma subsampling along the source's columns
 */
struct msr_orient {
	u32 w, h;
	u8 hsub, vsub;
};

static inline void msr_w(struct msr_dev *msr, u32 reg, u32 val)
{
	writel_relaxed(val, msr->regs + reg);
}

static inline u32 msr_r(struct msr_dev *msr, u32 reg)
{
	return readl_relaxed(msr->regs + reg);
}

static struct msr_ctx *file_to_ctx(struct file *file)
{
	return container_of(file->private_data, struct msr_ctx, fh);
}

static const struct msr_fmt *msr_find_fmt(u32 fourcc)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(msr_formats); i++)
		if (msr_formats[i].fourcc == fourcc)
			return &msr_formats[i];
	return NULL;
}

/* ---- geometry ---- */

/* What a side's samples are, for the converter */
static u8 msr_csc_kind(const struct msr_fmt *f, const struct v4l2_pix_format_mplane *pix)
{
	u32 enc = pix->ycbcr_enc, quant = pix->quantization;

	if (f->kind != MSR_YUV)
		return MSR_CSC_RGB;
	if (enc == V4L2_YCBCR_ENC_DEFAULT)
		enc = V4L2_MAP_YCBCR_ENC_DEFAULT(pix->colorspace);
	if (quant == V4L2_QUANTIZATION_DEFAULT)
		quant = V4L2_MAP_QUANTIZATION_DEFAULT(false, pix->colorspace, enc);
	/* the nearest of the three the driver has */
	switch (enc) {
	case V4L2_YCBCR_ENC_709:
	case V4L2_YCBCR_ENC_XV709:
	case V4L2_YCBCR_ENC_SMPTE240M:
		enc = 1;
		break;
	case V4L2_YCBCR_ENC_BT2020:
	case V4L2_YCBCR_ENC_BT2020_CONST_LUM:
		enc = 2;
		break;
	default:
		enc = 0;
		break;
	}
	return MSR_CSC_YUV(enc, quant == V4L2_QUANTIZATION_FULL_RANGE);
}

/*
 * The scalers read the source's chroma at its rate, RGB like 4:4:4. They
 * deliver the destination's chroma at its rate, except with the converter in
 * use: then 4:4:4, and the chroma is reduced after the conversion.
 */
static struct msr_pipe msr_pipe(const struct msr_fmt *sf, const struct v4l2_pix_format_mplane *spix,
				const struct msr_fmt *df, const struct v4l2_pix_format_mplane *dpix)
{
	struct msr_pipe p = {
		.shsub = sf->hsub, .svsub = sf->vsub,
		.from = msr_csc_kind(sf, spix), .to = msr_csc_kind(df, dpix),
	};

	p.dhsub = p.from == p.to ? df->hsub : 1;
	p.dvsub = p.from == p.to ? df->vsub : 1;
	return p;
}

static struct msr_pipe msr_ctx_pipe(const struct msr_ctx *ctx)
{
	return msr_pipe(ctx->src, &ctx->out_fmt, ctx->dst, &ctx->cap_fmt);
}

static struct msr_orient msr_orient(u32 dw, u32 dh, const struct msr_pipe *p, bool turned)
{
	if (turned)
		return (struct msr_orient){ dh, dw, p->dvsub, p->dhsub };
	return (struct msr_orient){ dw, dh, p->dhsub, p->dvsub };
}

/* Greyscale converts to greyscale only, and back */
static bool msr_compatible(const struct msr_fmt *sf, const struct msr_fmt *df)
{
	return (sf->kind == MSR_GREY) == (df->kind == MSR_GREY);
}

/* The chroma pitch: V4L2 derives it from the luma one */
static u32 msr_pitch_c(const struct msr_fmt *f, u32 bpl)
{
	return f->planes == 2 ? bpl * 2 / f->hsub : 0;
}

/*
 * Whether a source length scales to a destination length within the filters'
 * range, in luma and in chroma: with different subsampling on either side, a
 * 4:1 luma scale is an 8:1 or a 2:1 chroma one.
 */
static bool msr_scale_ok(u32 src, u32 dst, u8 ssub, u8 dsub)
{
	u32 sc = src / ssub, dc = dst / dsub;

	return dst * MSR_MAX_RATIO >= src && dst <= src * MSR_MAX_RATIO &&
	       dc * MSR_MAX_RATIO >= sc && dc <= sc * MSR_MAX_RATIO;
}

/* The even destination lengths a source length scales to */
static void msr_dst_range(u32 src, u8 ssub, u8 dsub, u32 *min, u32 *max)
{
	u32 sc = src / ssub;

	*min = max3(DIV_ROUND_UP(src, MSR_MAX_RATIO), dsub * DIV_ROUND_UP(sc, MSR_MAX_RATIO),
		    (u32)MSR_MIN_SIZE);
	*min = ALIGN(*min, 2);
	*max = min3(src * MSR_MAX_RATIO, dsub * sc * MSR_MAX_RATIO, (u32)MSR_MAX_SIZE) & ~1;
}

/* The even source lengths that scale to a destination length */
static void msr_src_range(u32 dst, u8 ssub, u8 dsub, u32 *min, u32 *max)
{
	u32 dc = dst / dsub;

	*min = ALIGN(max(DIV_ROUND_UP(dst, MSR_MAX_RATIO),
			 ssub * DIV_ROUND_UP(dc, MSR_MAX_RATIO)), 2);
	*max = min(dst * MSR_MAX_RATIO, ssub * dc * MSR_MAX_RATIO) & ~1;
}

/*
 * The source's colorimetry is what the client says it is; only unset or
 * unknown values are filled in. RGB is full range.
 */
static void msr_colorimetry(struct v4l2_pix_format_mplane *pix, const struct msr_fmt *f)
{
	if (pix->colorspace == V4L2_COLORSPACE_DEFAULT ||
	    pix->colorspace > V4L2_COLORSPACE_DCI_P3)
		pix->colorspace = V4L2_COLORSPACE_REC709;
	if (pix->xfer_func > V4L2_XFER_FUNC_SMPTE2084)
		pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;
	if (pix->ycbcr_enc > V4L2_YCBCR_ENC_SMPTE240M)
		pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	if (pix->quantization > V4L2_QUANTIZATION_LIM_RANGE)
		pix->quantization = V4L2_QUANTIZATION_DEFAULT;
	if (f->kind == MSR_RGB)
		pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
}

/*
 * The destination keeps the source's primaries and transfer function. A
 * YCbCr destination takes the encoding and range the client sets with
 * V4L2_PIX_FMT_FLAG_SET_CSC, if the driver has them; otherwise the source's,
 * or, from RGB, the colour space's defaults.
 */
static void msr_cap_colorimetry(struct v4l2_pix_format_mplane *pix, const struct msr_fmt *df,
				const struct v4l2_pix_format_mplane *spix, const struct msr_fmt *sf)
{
	bool set_csc = pix->flags & V4L2_PIX_FMT_FLAG_SET_CSC && df->kind == MSR_YUV;
	u32 enc = pix->ycbcr_enc, quant = pix->quantization;

	pix->colorspace = spix->colorspace;
	pix->xfer_func = spix->xfer_func;
	pix->ycbcr_enc = spix->ycbcr_enc;
	pix->quantization = spix->quantization;
	if (df->kind == MSR_RGB) {
		pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	} else if (df->kind == MSR_YUV && sf->kind == MSR_RGB) {
		pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
		pix->quantization = V4L2_QUANTIZATION_DEFAULT;
	}
	if (!set_csc)
		return;
	if (enc == V4L2_YCBCR_ENC_601 || enc == V4L2_YCBCR_ENC_709 ||
	    enc == V4L2_YCBCR_ENC_BT2020 || enc == V4L2_YCBCR_ENC_DEFAULT)
		pix->ycbcr_enc = enc;
	if (quant <= V4L2_QUANTIZATION_LIM_RANGE)
		pix->quantization = quant;
	pix->flags |= V4L2_PIX_FMT_FLAG_SET_CSC;
}

/*
 * Even sizes, and a pitch aligned for the block; a chroma plane follows the
 * luma one in the same buffer, with the pitch V4L2 gives it. The flags are
 * the caller's.
 */
static void msr_fill(struct v4l2_pix_format_mplane *pix, const struct msr_fmt *f)
{
	u32 w = ALIGN(clamp_t(u32, pix->width, MSR_MIN_SIZE, MSR_MAX_SIZE), 2);
	u32 h = ALIGN(clamp_t(u32, pix->height, MSR_MIN_SIZE, MSR_MAX_SIZE), 2);
	u32 bpl = ALIGN(w * f->cpp, MSR_PITCH_ALIGN);

	memset(pix->reserved, 0, sizeof(pix->reserved));
	memset(pix->plane_fmt[0].reserved, 0, sizeof(pix->plane_fmt[0].reserved));
	pix->width = w;
	pix->height = h;
	pix->pixelformat = f->fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = 1;
	pix->plane_fmt[0].bytesperline = bpl;
	pix->plane_fmt[0].sizeimage = bpl * h + msr_pitch_c(f, bpl) * (h / f->vsub);
}

/* A crop rectangle inside the source, that scales to the destination */
static void msr_adjust_crop(struct msr_ctx *ctx, struct v4l2_rect *r)
{
	struct msr_pipe p = msr_ctx_pipe(ctx);
	struct msr_orient o = msr_orient(ctx->cap_fmt.width, ctx->cap_fmt.height, &p, ctx->turned);
	u32 sw = ctx->out_fmt.width, sh = ctx->out_fmt.height;
	u32 wmin, wmax, hmin, hmax, w, h;

	msr_src_range(o.w, p.shsub, o.hsub, &wmin, &wmax);
	msr_src_range(o.h, p.svsub, o.vsub, &hmin, &hmax);
	w = clamp_t(u32, ALIGN(r->width, 2), MSR_MIN_SIZE, sw);
	h = clamp_t(u32, ALIGN(r->height, 2), MSR_MIN_SIZE, sh);
	w = min(clamp(w, wmin, wmax), sw);
	h = min(clamp(h, hmin, hmax), sh);
	r->left = clamp_t(s32, r->left, 0, sw - w) & ~1;
	r->top = clamp_t(s32, r->top, 0, sh - h) & ~1;
	r->width = w;
	r->height = h;
}

/* ---- filters ---- */

static s32 msr_lerp(const s16 *tab, unsigned int len, u64 pos)
{
	u32 i = pos >> 16, f = pos & 0xffff;

	if (i >= len - 1)
		return tab[len - 1];
	return tab[i] + (((tab[i + 1] - tab[i]) * (s32)f) >> 16);
}

/**
 * msr_filter_phase() - compute one phase of a scaler's filter
 * @step: the source/destination ratio, in 3.19
 * @taps: the number of taps, odd
 * @p: the phase; it puts the output sample ((p + 16) % 32 - 16) / 32 of a
 *	source pixel past the centre tap
 * @out: the coefficients, in 4.12
 *
 * The filter is a sinc cut off at the destination's Nyquist frequency (the
 * source's when upscaling), under a Kaiser window (beta 4) spanning the taps.
 * The coefficients are scaled to sum to 1.0 and rounded, and the rounding
 * remainder goes to the largest, so flat areas come through unchanged. The
 * sum of the products is positive for every phase, step and tap count the
 * driver uses.
 */
static void msr_filter_phase(u32 step, unsigned int taps, unsigned int p, s16 *out)
{
	/* sinc table positions (Q16) per 1/32 pixel of distance */
	u64 sfac = step <= MSR_STEP_ONE ? (MSR_SINC_RES << 16) / 32 :
		   div_u64((u64)MSR_SINC_RES << (16 + MSR_STEP_FRAC), 32 * step);
	s32 off32 = (p + 16) % MSR_FILTER_PHASES - 16;
	s32 c = taps / 2;
	s32 v[MSR_TAPS_H];
	s32 left = MSR_COEF_ONE;
	unsigned int t, big = 0;
	s64 sum = 0;

	for (t = 0; t < taps; t++) {
		u32 ax = abs(32 * ((s32)t - c) - off32);
		s32 w = msr_lerp(msr_window, MSR_WIN_LEN,
				 div_u64((u64)ax * MSR_WIN_RES << 16, 16 * taps));

		v[t] = msr_lerp(msr_sinc, MSR_SINC_LEN, ax * sfac) * w;
		sum += v[t];
	}
	for (t = 0; t < taps; t++) {
		s64 x = (s64)v[t] * MSR_COEF_ONE;

		out[t] = div64_s64(x + (x >= 0 ? sum / 2 : -(sum / 2)), sum);
		left -= out[t];
		if (abs(out[t]) > abs(out[big]))
			big = t;
	}
	out[big] += left;
}

/* ---- the block ---- */

static void msr_reset(struct msr_dev *msr)
{
	msr_w(msr, MSR_RESET, 1);
	msr_w(msr, MSR_RESET, 0);
	msr_w(msr, MSR_INIT_C00, MSR_INIT_C00_VAL);
	msr_w(msr, MSR_INIT_A0, MSR_INIT_A0_VAL);
}

/* The source's swizzle: where each channel of the destination's order comes from */
static u32 msr_src_swizzle(u32 swizzle)
{
	u32 inv = 0;

	for (unsigned int i = 0; i < 4; i++)
		inv |= i << (8 * ((swizzle >> (8 * i)) & 3));
	return inv;
}

static void msr_program_surface(struct msr_dev *msr, u32 base, const struct msr_fmt *f,
				u32 bpl, dma_addr_t addr_y, dma_addr_t addr_c, u32 w, u32 h)
{
	u32 swizzle = MSR_SWIZZLE_NONE;

	if (f->swizzle)
		swizzle = base == MSR_SRC ? msr_src_swizzle(f->swizzle) : f->swizzle;
	msr_w(msr, base + MSR_PL_FORMAT, f->code);
	msr_w(msr, base + MSR_PL_ADDR_Y, lower_32_bits(addr_y));
	msr_w(msr, base + MSR_PL_ADDR_C, f->planes == 2 ? lower_32_bits(addr_c) : 0);
	msr_w(msr, base + MSR_PL_PITCH_Y, bpl);
	msr_w(msr, base + MSR_PL_PITCH_C, msr_pitch_c(f, bpl));
	msr_w(msr, base + MSR_PL_OFFSET_Y, 0);
	msr_w(msr, base + MSR_PL_OFFSET_C, 0);
	msr_w(msr, base + MSR_PL_SWIZZLE, swizzle);
	msr_w(msr, base + MSR_PL_SIZE,
	      FIELD_PREP(MSR_PL_SIZE_W, w) | FIELD_PREP(MSR_PL_SIZE_H, h));
}

/*
 * The converter from @from to @to, or off when they are the same. Between
 * two YCbCr encodings or ranges it decodes and encodes in one matrix.
 */
static void msr_program_csc(struct msr_dev *msr, u8 from, u8 to)
{
	const struct msr_csc *dec = NULL, *enc = NULL;
	struct msr_csc c;
	unsigned int i, j, k;

	if (from == to) {
		msr_w(msr, MSR_CSC_CTRL, 0);
		return;
	}
	if (from != MSR_CSC_RGB)
		dec = &msr_csc_dec[(from - 1) / 2][(from - 1) % 2];
	if (to != MSR_CSC_RGB)
		enc = &msr_csc_enc[(to - 1) / 2][(to - 1) % 2];
	if (dec && enc) {
		memcpy(c.pre, dec->pre, sizeof(c.pre));
		memcpy(c.post, enc->post, sizeof(c.post));
		for (i = 0; i < 3; i++) {
			for (j = 0; j < 3; j++) {
				s32 sum = 0;

				for (k = 0; k < 3; k++)
					sum += enc->m[3 * i + k] * dec->m[3 * k + j];
				c.m[3 * i + j] = DIV_ROUND_CLOSEST(sum, MSR_COEF_ONE);
			}
		}
	} else {
		c = dec ? *dec : *enc;
	}
	for (i = 0; i < 3; i++) {
		msr_w(msr, MSR_CSC_PRE(i), FIELD_PREP(MSR_CSC_VAL, (u16)c.pre[i]));
		msr_w(msr, MSR_CSC_POST(i), FIELD_PREP(MSR_CSC_VAL, (u16)c.post[i]));
	}
	for (i = 0; i < 9; i++)
		msr_w(msr, MSR_CSC_COEF(i), FIELD_PREP(MSR_CSC_VAL, (u16)c.m[i]));
	msr_w(msr, MSR_CSC_CTRL, MSR_CSC_ENABLE);
}

/* source/destination in 3.19 */
static u32 msr_step(u32 src, u32 dst)
{
	return div_u64((u64)src << MSR_STEP_FRAC, dst);
}

/*
 * The phase of the first output sample. With pixel centres aligned, the first
 * output pixel's centre lies (step - 1) / 2 source pixels past the first
 * source pixel's. The register holds less than one pixel, so this is exact up
 * to 3:1; beyond, the output sits up to half a source pixel (an eighth of an
 * output pixel at 4:1) left of centre.
 */
static u32 msr_init_phase(u32 step)
{
	/* (step - 1) / 2 in 3.19 is step - 1 in 1.20 */
	s32 init = clamp_t(s32, (s32)step - MSR_STEP_ONE, -(s32)MSR_INIT_ONE,
			   (s32)MSR_INIT_ONE - 1);

	return FIELD_PREP(MSR_SC_INIT, (u32)init & FIELD_MAX(MSR_SC_INIT));
}

/* A scaler's filters for its steps, computed again only when they change */
static void msr_compute_filter(struct msr_filter *f, unsigned int taps, u32 step_y, u32 step_c)
{
	s16 y[MSR_TAPS_H], c[MSR_TAPS_H];
	unsigned int t, p;

	if (f->step_y == step_y && f->step_c == step_c)
		return;
	for (p = 0; p < MSR_FILTER_PHASES; p++) {
		msr_filter_phase(step_y, taps, p, y);
		if (step_c == step_y)
			memcpy(c, y, sizeof(c));
		else
			msr_filter_phase(step_c, taps, p, c);
		for (t = 0; t < taps; t++)
			f->words[t * MSR_FILTER_PHASES + p] =
				FIELD_PREP(MSR_SC_COEF_C, (u16)c[t]) |
				FIELD_PREP(MSR_SC_COEF_Y, (u16)y[t]);
	}
	f->step_y = step_y;
	f->step_c = step_c;
}

/* One scaler: the filters for its luma and chroma steps, the steps and phases */
static void msr_program_scaler(struct msr_dev *msr, struct msr_filter *f, u32 base,
			       unsigned int taps, u32 src, u32 dst, u8 ssub, u8 dsub)
{
	u32 step_y = msr_step(src, dst), step_c = msr_step(src / ssub, dst / dsub);

	if (step_y == MSR_STEP_ONE && step_c == MSR_STEP_ONE) {
		msr_w(msr, base + MSR_SC_ENABLE, 0);
		return;
	}
	msr_compute_filter(f, taps, step_y, step_c);
	__iowrite32_copy(msr->regs + base + MSR_SC_FILTER, f->words, taps * MSR_FILTER_PHASES);
	msr_w(msr, base + MSR_SC_INIT_Y, msr_init_phase(step_y));
	msr_w(msr, base + MSR_SC_INIT_C, msr_init_phase(step_c));
	msr_w(msr, base + MSR_SC_STEP_Y, FIELD_PREP(MSR_SC_STEP, step_y));
	msr_w(msr, base + MSR_SC_STEP_C, FIELD_PREP(MSR_SC_STEP, step_c));
	msr_w(msr, base + MSR_SC_ENABLE, 1);
}

static void msr_run_frame(struct msr_ctx *ctx, const struct msr_pipe *p,
			  const struct v4l2_rect *crop, u32 rotation, u32 alpha,
			  struct vb2_v4l2_buffer *src, struct vb2_v4l2_buffer *dst)
{
	struct msr_dev *msr = ctx->msr;
	const struct msr_fmt *sf = ctx->src, *df = ctx->dst;
	u32 sbpl = ctx->out_fmt.plane_fmt[0].bytesperline;
	u32 dbpl = ctx->cap_fmt.plane_fmt[0].bytesperline;
	u32 dw = ctx->cap_fmt.width, dh = ctx->cap_fmt.height;
	dma_addr_t s = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
	dma_addr_t d = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	dma_addr_t sc = s + sbpl * ctx->out_fmt.height;
	dma_addr_t dc = d + dbpl * dh;
	bool turned = rotation & 1;
	unsigned long flags;

	u32 down = 0;

	/* the crop moves the plane addresses: left and top are even */
	s += crop->top * sbpl + crop->left * sf->cpp;
	sc += crop->top / sf->vsub * msr_pitch_c(sf, sbpl) + crop->left / sf->hsub * 2 * sf->cpp;

	msr_program_surface(msr, MSR_SRC, sf, sbpl, s, sc, crop->width, crop->height);
	msr_program_surface(msr, MSR_DST, df, dbpl, d, dc, dw, dh);
	msr_w(msr, MSR_ROTATION, rotation);
	msr_program_csc(msr, p->from, p->to);
	if (df->hsub > p->dhsub)
		down |= MSR_CHROMA_DOWN_H;
	if (df->vsub > p->dvsub)
		down |= MSR_CHROMA_DOWN_V;
	msr_w(msr, MSR_CHROMA_DOWN, down);
	msr_w(msr, MSR_DITHER_CTRL, 0);
	msr_w(msr, MSR_ALPHA, alpha);
	msr_w(msr, MSR_DMA_CFG, MSR_DMA_CFG_DEFAULT);
	if (turned) {
		msr_program_scaler(msr, &ctx->filter[0], MSR_SCALE_V, MSR_TAPS_V, crop->width, dh,
				   p->shsub, p->dvsub);
		msr_program_scaler(msr, &ctx->filter[1], MSR_SCALE_H, MSR_TAPS_H, crop->height, dw,
				   p->svsub, p->dhsub);
	} else {
		msr_program_scaler(msr, &ctx->filter[0], MSR_SCALE_V, MSR_TAPS_V, crop->height, dh,
				   p->svsub, p->dvsub);
		msr_program_scaler(msr, &ctx->filter[1], MSR_SCALE_H, MSR_TAPS_H, crop->width, dw,
				   p->shsub, p->dhsub);
	}

	msr_w(msr, MSR_IRQ_STATUS, MSR_IRQ_ALL);
	msr_w(msr, MSR_IRQ_EN, MSR_IRQ_ALL);
	msr_w(msr, MSR_UPDATE_MASK, MSR_UPDATE_ALL);

	spin_lock_irqsave(&msr->hw_lock, flags);
	msr->cur = ctx;
	msr->started = ktime_get();
	msr->crop = *crop;
	spin_unlock_irqrestore(&msr->hw_lock, flags);
	/* the buffers' and the registers' writes before the start */
	writel(1, msr->regs + MSR_START);
}

/* ---- jobs ---- */

static void msr_job_done(struct msr_dev *msr, struct msr_ctx *ctx, enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);

	src->sequence = ctx->osequence++;
	dst->sequence = ctx->csequence++;
	v4l2_m2m_buf_copy_metadata(src, dst);
	vb2_set_plane_payload(&dst->vb2_buf, 0, ctx->cap_fmt.plane_fmt[0].sizeimage);
	v4l2_m2m_buf_done_and_job_finish(msr->m2m, ctx->fh.m2m_ctx, state);
}

/* The end of a frame the block ran: it goes back to reset and may power off */
static void msr_frame_end(struct msr_dev *msr, struct msr_ctx *ctx, enum vb2_buffer_state state)
{
	msr_reset(msr);
	pm_runtime_put_autosuspend(msr->dev);
	msr_job_done(msr, ctx, state);
}

static void msr_device_run(void *priv)
{
	struct msr_ctx *ctx = priv;
	struct msr_dev *msr = ctx->msr;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	struct msr_pipe p = msr_ctx_pipe(ctx);
	struct msr_orient o;
	struct v4l2_rect crop;
	unsigned long flags;
	u32 rotation, alpha;

	spin_lock_irqsave(&msr->hw_lock, flags);
	crop = ctx->crop;
	rotation = ctx->rotation;
	alpha = ctx->alpha;
	spin_unlock_irqrestore(&msr->hw_lock, flags);

	/* a format or crop set while the other queue streamed can be out of range */
	o = msr_orient(ctx->cap_fmt.width, ctx->cap_fmt.height, &p, rotation & 1);
	if (!msr_compatible(ctx->src, ctx->dst) ||
	    !msr_scale_ok(crop.width, o.w, p.shsub, o.hsub) ||
	    !msr_scale_ok(crop.height, o.h, p.svsub, o.vsub)) {
		dev_dbg(msr->dev, "cannot scale %ux%u %p4cc to %ux%u %p4cc\n", crop.width,
			crop.height, &ctx->src->fourcc, ctx->cap_fmt.width, ctx->cap_fmt.height,
			&ctx->dst->fourcc);
		msr_job_done(msr, ctx, VB2_BUF_STATE_ERROR);
		return;
	}
	if (pm_runtime_resume_and_get(msr->dev)) {
		msr_job_done(msr, ctx, VB2_BUF_STATE_ERROR);
		return;
	}
	msr_reset(msr);
	msr_run_frame(ctx, &p, &crop, rotation, alpha, src, dst);
	mod_delayed_work(system_wq, &msr->watchdog, msecs_to_jiffies(MSR_TIMEOUT_MS));
}

/*
 * The interrupt and the watchdog race to end a frame: whichever takes it
 * from @cur under the lock ends the job, the other then finds none. Ending
 * the job is safe here: the reset is MMIO, the power reference goes
 * asynchronously and mem2mem schedules the next job on its workqueue.
 */
static irqreturn_t msr_irq(int irq, void *data)
{
	struct msr_dev *msr = data;
	struct msr_ctx *ctx;
	bool ok;
	u32 st = 0;

	spin_lock(&msr->hw_lock);
	ctx = msr->cur;
	/* the registers are only read while a frame holds the power */
	if (ctx)
		st = msr_r(msr, MSR_IRQ_STATUS);
	if (st) {
		msr_w(msr, MSR_IRQ_EN, 0);
		msr_w(msr, MSR_IRQ_STATUS, st);
		msr->cur = NULL;
	}
	spin_unlock(&msr->hw_lock);
	if (!st)
		return IRQ_NONE;
	cancel_delayed_work(&msr->watchdog);
	ok = (st & MSR_IRQ_DONE) && !(st & MSR_IRQ_ERRORS);
	if (ok)
		dev_dbg(msr->dev, "%ux%u %p4cc -> %ux%u %p4cc: %lld us\n",
			msr->crop.width, msr->crop.height, &ctx->src->fourcc,
			ctx->cap_fmt.width, ctx->cap_fmt.height, &ctx->dst->fourcc,
			ktime_us_delta(ktime_get(), msr->started));
	else
		dev_warn_ratelimited(msr->dev, "frame failed: irq status %#x, debug %#x\n",
				     st, msr_r(msr, MSR_DEBUG_STATUS));
	msr_frame_end(msr, ctx, ok ? VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR);
	return IRQ_HANDLED;
}

/* A frame takes milliseconds; the block has no timeout of its own */
static void msr_watchdog(struct work_struct *work)
{
	struct msr_dev *msr = container_of(work, struct msr_dev, watchdog.work);
	struct msr_ctx *ctx;
	unsigned long flags;

	spin_lock_irqsave(&msr->hw_lock, flags);
	ctx = msr->cur;
	if (ctx && ktime_ms_delta(ktime_get(), msr->started) < MSR_TIMEOUT_MS)
		ctx = NULL;
	if (ctx) {
		msr->cur = NULL;
		/* no interrupt after this: the frame holds the power */
		msr_w(msr, MSR_IRQ_EN, 0);
	}
	spin_unlock_irqrestore(&msr->hw_lock, flags);
	if (!ctx)
		return;
	dev_err(msr->dev, "frame timed out: irq status %#x, debug %#x\n",
		msr_r(msr, MSR_IRQ_STATUS), msr_r(msr, MSR_DEBUG_STATUS));
	msr_frame_end(msr, ctx, VB2_BUF_STATE_ERROR);
}

/* ---- queues ---- */

static int msr_queue_setup(struct vb2_queue *vq, unsigned int *nbufs, unsigned int *nplanes,
			   unsigned int sizes[], struct device *alloc_devs[])
{
	struct msr_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format_mplane *pix = V4L2_TYPE_IS_OUTPUT(vq->type) ?
					     &ctx->out_fmt : &ctx->cap_fmt;

	if (*nplanes)
		return *nplanes == 1 && sizes[0] >= pix->plane_fmt[0].sizeimage ? 0 : -EINVAL;
	*nplanes = 1;
	sizes[0] = pix->plane_fmt[0].sizeimage;
	return 0;
}

static int msr_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (vbuf->field == V4L2_FIELD_ANY)
		vbuf->field = V4L2_FIELD_NONE;
	return vbuf->field == V4L2_FIELD_NONE ? 0 : -EINVAL;
}

static int msr_buf_prepare(struct vb2_buffer *vb)
{
	struct msr_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct v4l2_pix_format_mplane *pix = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) ?
					     &ctx->out_fmt : &ctx->cap_fmt;

	return vb2_plane_size(vb, 0) < pix->plane_fmt[0].sizeimage ? -EINVAL : 0;
}

static void msr_buf_queue(struct vb2_buffer *vb)
{
	struct msr_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static int msr_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct msr_ctx *ctx = vb2_get_drv_priv(q);

	if (V4L2_TYPE_IS_OUTPUT(q->type))
		ctx->osequence = 0;
	else
		ctx->csequence = 0;
	return 0;
}

static void msr_stop_streaming(struct vb2_queue *q)
{
	struct msr_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vb;

	for (;;) {
		vb = V4L2_TYPE_IS_OUTPUT(q->type) ? v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)
						   : v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vb)
			break;
		v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops msr_qops = {
	.queue_setup = msr_queue_setup,
	.buf_out_validate = msr_buf_out_validate,
	.buf_prepare = msr_buf_prepare,
	.buf_queue = msr_buf_queue,
	.start_streaming = msr_start_streaming,
	.stop_streaming = msr_stop_streaming,
};

static int msr_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct msr_ctx *ctx = priv;
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src->io_modes = VB2_MMAP | VB2_DMABUF;
	src->drv_priv = ctx;
	src->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src->ops = &msr_qops;
	src->mem_ops = &vb2_dma_contig_memops;
	/* the block is not coherent: let the client ask for cached buffers */
	src->allow_cache_hints = 1;
	src->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src->lock = &ctx->msr->lock;
	src->dev = ctx->msr->dev;
	ret = vb2_queue_init(src);
	if (ret)
		return ret;
	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst->io_modes = VB2_MMAP | VB2_DMABUF;
	dst->drv_priv = ctx;
	dst->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst->ops = &msr_qops;
	dst->mem_ops = &vb2_dma_contig_memops;
	dst->allow_cache_hints = 1;
	dst->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst->lock = &ctx->msr->lock;
	dst->dev = ctx->msr->dev;
	return vb2_queue_init(dst);
}

/* ---- ioctls ---- */

static int msr_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	struct msr_ctx *ctx = file_to_ctx(file);

	strscpy(cap->driver, MSR_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Apple S8000 M2 scaler", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s", dev_name(ctx->msr->dev));
	return 0;
}

/* The destination formats are those the source converts to */
static int msr_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	struct msr_ctx *ctx = file_to_ctx(file);
	unsigned int i, n = 0;

	for (i = 0; i < ARRAY_SIZE(msr_formats); i++) {
		const struct msr_fmt *fmt = &msr_formats[i];

		if (!V4L2_TYPE_IS_OUTPUT(f->type) && !msr_compatible(ctx->src, fmt))
			continue;
		if (n++ < f->index)
			continue;
		f->pixelformat = fmt->fourcc;
		if (!V4L2_TYPE_IS_OUTPUT(f->type) && fmt->kind == MSR_YUV &&
		    ctx->src->kind != MSR_GREY)
			f->flags = V4L2_FMT_FLAG_CSC_YCBCR_ENC | V4L2_FMT_FLAG_CSC_QUANTIZATION;
		return 0;
	}
	return -EINVAL;
}

static int msr_enum_framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *fs)
{
	if (fs->index || !msr_find_fmt(fs->pixel_format))
		return -EINVAL;
	fs->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fs->stepwise = (struct v4l2_frmsize_stepwise){
		MSR_MIN_SIZE, MSR_MAX_SIZE, 2, MSR_MIN_SIZE, MSR_MAX_SIZE, 2
	};
	return 0;
}

static int msr_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct msr_ctx *ctx = file_to_ctx(file);

	f->fmt.pix_mp = V4L2_TYPE_IS_OUTPUT(f->type) ? ctx->out_fmt : ctx->cap_fmt;
	return 0;
}

static const struct msr_fmt *msr_try(struct msr_ctx *ctx, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	const struct msr_fmt *fmt = msr_find_fmt(pix->pixelformat);
	u32 wmin, wmax, hmin, hmax;
	struct msr_pipe p;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		if (!fmt)
			fmt = &msr_formats[0];
		pix->flags = 0;
		msr_fill(pix, fmt);
		msr_colorimetry(pix, fmt);
		return fmt;
	}
	if (!fmt || !msr_compatible(ctx->src, fmt))
		fmt = ctx->src->kind == MSR_GREY ? ctx->src : &msr_formats[0];
	pix->flags &= V4L2_PIX_FMT_FLAG_SET_CSC;
	msr_cap_colorimetry(pix, fmt, &ctx->out_fmt, ctx->src);
	/* a size the source crop scales to, in luma and chroma */
	p = msr_pipe(ctx->src, &ctx->out_fmt, fmt, pix);
	if (ctx->turned) {
		msr_dst_range(ctx->crop.height, p.svsub, p.dhsub, &wmin, &wmax);
		msr_dst_range(ctx->crop.width, p.shsub, p.dvsub, &hmin, &hmax);
	} else {
		msr_dst_range(ctx->crop.width, p.shsub, p.dhsub, &wmin, &wmax);
		msr_dst_range(ctx->crop.height, p.svsub, p.dvsub, &hmin, &hmax);
	}
	pix->width = clamp(pix->width, wmin, wmax);
	pix->height = clamp(pix->height, hmin, hmax);
	msr_fill(pix, fmt);
	return fmt;
}

static int msr_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	msr_try(file_to_ctx(file), f);
	return 0;
}

static int msr_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct msr_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	struct vb2_queue *cap_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	const struct msr_fmt *fmt;
	unsigned long flags;

	/* with no buffers on this queue, no job of this context runs */
	if (vb2_is_busy(vq))
		return -EBUSY;
	fmt = msr_try(ctx, f);
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		ctx->out_fmt = f->fmt.pix_mp;
		ctx->src = fmt;
		spin_lock_irqsave(&ctx->msr->hw_lock, flags);
		ctx->crop = (struct v4l2_rect){ 0, 0, ctx->out_fmt.width, ctx->out_fmt.height };
		spin_unlock_irqrestore(&ctx->msr->hw_lock, flags);
		/* the destination follows the new source's colorimetry and range */
		if (!vb2_is_busy(cap_vq)) {
			struct v4l2_format cf = {
				.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
				.fmt.pix_mp = ctx->cap_fmt,
			};

			ctx->dst = msr_try(ctx, &cf);
			ctx->cap_fmt = cf.fmt.pix_mp;
		} else {
			msr_cap_colorimetry(&ctx->cap_fmt, ctx->dst, &ctx->out_fmt, ctx->src);
		}
	} else {
		ctx->cap_fmt = f->fmt.pix_mp;
		ctx->dst = fmt;
	}
	return 0;
}

static int msr_g_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct msr_ctx *ctx = file_to_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
		s->r = ctx->crop;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r = (struct v4l2_rect){ 0, 0, ctx->out_fmt.width, ctx->out_fmt.height };
		return 0;
	default:
		return -EINVAL;
	}
}

/* The crop can change while streaming; the next frame takes it */
static int msr_s_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct msr_ctx *ctx = file_to_ctx(file);
	unsigned long flags;

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT || s->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;
	msr_adjust_crop(ctx, &s->r);
	spin_lock_irqsave(&ctx->msr->hw_lock, flags);
	ctx->crop = s->r;
	spin_unlock_irqrestore(&ctx->msr->hw_lock, flags);
	return 0;
}

/* ---- controls ---- */

/*
 * The controls flip the source, then turn it; the block turns, then flips.
 * A horizontal flip is a vertical flip and a half turn, and a turn before a
 * vertical flip is the opposite turn after it.
 */
static u32 msr_rotation(int degrees, bool hflip, bool vflip)
{
	int quarters = degrees / 90;

	if (hflip == vflip)
		return FIELD_PREP(MSR_ROT_QUARTERS, (quarters + (hflip ? 2 : 0)) & 3);
	return FIELD_PREP(MSR_ROT_QUARTERS, ((hflip ? 2 : 0) - quarters) & 3) | MSR_ROT_VFLIP;
}

static int msr_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct msr_ctx *ctx = container_of(ctrl->handler, struct msr_ctx, hdl);
	int degrees = ctrl->id == V4L2_CID_ROTATE ? ctrl->val : ctx->rotate->cur.val;
	bool hflip = ctrl->id == V4L2_CID_HFLIP ? ctrl->val : ctx->hflip->cur.val;
	bool vflip = ctrl->id == V4L2_CID_VFLIP ? ctrl->val : ctx->vflip->cur.val;
	bool turned = degrees == 90 || degrees == 270;
	unsigned long flags;

	if (ctrl->id == V4L2_CID_ALPHA_COMPONENT) {
		spin_lock_irqsave(&ctx->msr->hw_lock, flags);
		/* 8 bits to 10, as the block widens samples */
		ctx->alpha = FIELD_PREP(MSR_ALPHA_VAL, ctrl->val << 2 | ctrl->val >> 6);
		spin_unlock_irqrestore(&ctx->msr->hw_lock, flags);
		return 0;
	}
	if (turned != ctx->turned) {
		struct v4l2_format cf = {
			.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
			.fmt.pix_mp = ctx->cap_fmt,
		};

		/* the destination's size turns with it */
		if (vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
			return -EBUSY;
		ctx->turned = turned;
		swap(cf.fmt.pix_mp.width, cf.fmt.pix_mp.height);
		msr_try(ctx, &cf);
		ctx->cap_fmt = cf.fmt.pix_mp;
	}
	spin_lock_irqsave(&ctx->msr->hw_lock, flags);
	ctx->rotation = msr_rotation(degrees, hflip, vflip);
	spin_unlock_irqrestore(&ctx->msr->hw_lock, flags);
	return 0;
}

static const struct v4l2_ctrl_ops msr_ctrl_ops = {
	.s_ctrl = msr_s_ctrl,
};

static int msr_ctrls_init(struct msr_ctx *ctx)
{
	struct v4l2_ctrl_handler *hdl = &ctx->hdl;

	v4l2_ctrl_handler_init(hdl, 4);
	ctx->rotate = v4l2_ctrl_new_std(hdl, &msr_ctrl_ops, V4L2_CID_ROTATE, 0, 270, 90, 0);
	ctx->hflip = v4l2_ctrl_new_std(hdl, &msr_ctrl_ops, V4L2_CID_HFLIP, 0, 1, 1, 0);
	ctx->vflip = v4l2_ctrl_new_std(hdl, &msr_ctrl_ops, V4L2_CID_VFLIP, 0, 1, 1, 0);
	/* the alpha of a destination with alpha, from a source without */
	v4l2_ctrl_new_std(hdl, &msr_ctrl_ops, V4L2_CID_ALPHA_COMPONENT, 0, 255, 1, 255);
	if (hdl->error) {
		int ret = hdl->error;

		v4l2_ctrl_handler_free(hdl);
		return ret;
	}
	ctx->fh.ctrl_handler = hdl;
	return 0;
}

static const struct v4l2_ioctl_ops msr_ioctl_ops = {
	.vidioc_querycap = msr_querycap,
	.vidioc_enum_fmt_vid_cap = msr_enum_fmt,
	.vidioc_enum_fmt_vid_out = msr_enum_fmt,
	.vidioc_enum_framesizes = msr_enum_framesizes,
	.vidioc_g_fmt_vid_cap_mplane = msr_g_fmt,
	.vidioc_g_fmt_vid_out_mplane = msr_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane = msr_try_fmt,
	.vidioc_try_fmt_vid_out_mplane = msr_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane = msr_s_fmt,
	.vidioc_s_fmt_vid_out_mplane = msr_s_fmt,
	.vidioc_g_selection = msr_g_selection,
	.vidioc_s_selection = msr_s_selection,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_remove_bufs = v4l2_m2m_ioctl_remove_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* ---- files ---- */

static const struct v4l2_m2m_ops msr_m2m_ops = {
	.device_run = msr_device_run,
};

static int msr_open(struct file *file)
{
	struct msr_dev *msr = video_drvdata(file);
	struct msr_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->msr = msr;
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ctx->src = &msr_formats[0];
	ctx->dst = &msr_formats[0];
	ctx->out_fmt.width = 640;
	ctx->out_fmt.height = 480;
	msr_fill(&ctx->out_fmt, ctx->src);
	msr_colorimetry(&ctx->out_fmt, ctx->src);
	ctx->cap_fmt = ctx->out_fmt;
	ctx->crop = (struct v4l2_rect){ 0, 0, ctx->out_fmt.width, ctx->out_fmt.height };
	ctx->alpha = FIELD_MAX(MSR_ALPHA_VAL);
	ret = msr_ctrls_init(ctx);
	if (ret)
		goto err_fh;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(msr->m2m, ctx, msr_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_ctrls;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_ctrls:
	v4l2_ctrl_handler_free(&ctx->hdl);
err_fh:
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int msr_release(struct file *file)
{
	struct msr_ctx *ctx = file_to_ctx(file);
	struct msr_dev *msr = ctx->msr;

	mutex_lock(&msr->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&msr->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_ctrl_handler_free(&ctx->hdl);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations msr_fops = {
	.owner = THIS_MODULE,
	.open = msr_open,
	.release = msr_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

/* ---- device ---- */

static int msr_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct msr_dev *msr;
	u32 version;
	int ret;

	msr = devm_kzalloc(dev, sizeof(*msr), GFP_KERNEL);
	if (!msr)
		return -ENOMEM;
	msr->dev = dev;
	msr->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(msr->regs))
		return PTR_ERR(msr->regs);
	msr->irq = platform_get_irq(pdev, 0);
	if (msr->irq < 0)
		return msr->irq;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "no 32-bit DMA\n");
	ret = devm_mutex_init(dev, &msr->lock);
	if (ret)
		return ret;
	spin_lock_init(&msr->hw_lock);
	INIT_DELAYED_WORK(&msr->watchdog, msr_watchdog);
	platform_set_drvdata(pdev, msr);

	pm_runtime_set_autosuspend_delay(dev, MSR_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return dev_err_probe(dev, ret, "cannot power up\n");
	msr_w(msr, MSR_VERSION, 1);
	msr_w(msr, MSR_VERSION, 0);
	version = msr_r(msr, MSR_VERSION);
	msr_reset(msr);
	msr_w(msr, MSR_IRQ_EN, 0);
	pm_runtime_put_autosuspend(dev);

	ret = devm_request_irq(dev, msr->irq, msr_irq, 0, dev_name(dev), msr);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request the interrupt\n");
	ret = v4l2_device_register(dev, &msr->v4l2_dev);
	if (ret)
		return dev_err_probe(dev, ret, "cannot register the V4L2 device\n");
	msr->m2m = v4l2_m2m_init(&msr_m2m_ops);
	if (IS_ERR(msr->m2m)) {
		ret = dev_err_probe(dev, PTR_ERR(msr->m2m), "cannot set up mem2mem\n");
		goto err_v4l2;
	}

	msr->vdev.fops = &msr_fops;
	msr->vdev.ioctl_ops = &msr_ioctl_ops;
	msr->vdev.release = video_device_release_empty;
	msr->vdev.lock = &msr->lock;
	msr->vdev.v4l2_dev = &msr->v4l2_dev;
	msr->vdev.vfl_dir = VFL_DIR_M2M;
	msr->vdev.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	strscpy(msr->vdev.name, MSR_NAME, sizeof(msr->vdev.name));
	video_set_drvdata(&msr->vdev, msr);
	ret = video_register_device(&msr->vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		dev_err_probe(dev, ret, "cannot register the video device\n");
		goto err_m2m;
	}

	dev_dbg(dev, "version %#x: %s\n", version, video_device_node_name(&msr->vdev));
	return 0;

err_m2m:
	v4l2_m2m_release(msr->m2m);
err_v4l2:
	v4l2_device_unregister(&msr->v4l2_dev);
	return ret;
}

static void msr_remove(struct platform_device *pdev)
{
	struct msr_dev *msr = platform_get_drvdata(pdev);

	video_unregister_device(&msr->vdev);
	/* no new jobs; a frame in flight ends, by its interrupt or the watchdog */
	v4l2_m2m_suspend(msr->m2m);
	cancel_delayed_work_sync(&msr->watchdog);
	v4l2_m2m_release(msr->m2m);
	v4l2_device_unregister(&msr->v4l2_dev);
}

static const struct of_device_id msr_of_match[] = {
	{ .compatible = "apple,s8000-scaler" },
	{}
};
MODULE_DEVICE_TABLE(of, msr_of_match);

static struct platform_driver msr_driver = {
	.probe = msr_probe,
	.remove = msr_remove,
	.driver = {
		.name = MSR_NAME,
		.of_match_table = msr_of_match,
	},
};
module_platform_driver(msr_driver);

MODULE_AUTHOR("Jeroen Trappers <jeroen.trappers@gmail.com>");
MODULE_DESCRIPTION("Apple S8000 M2 scaler V4L2 mem2mem driver");
MODULE_LICENSE("Dual MIT/GPL");
