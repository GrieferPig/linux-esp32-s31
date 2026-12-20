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
 * with offsets; it does not change primaries or transfer functions. The same
 * matrix carries brightness, contrast, saturation, hue and the colour effects
 * (greyscale, sepia, negative, tints, a fixed chroma) for YCbCr and RGB.
 * The picture can go anywhere in the destination (the compose rectangle),
 * and the rest of it can be filled with a colour: the block fills a window
 * around the picture's right and bottom, and the bars above and left of it
 * take extra passes in the same job.
 *
 * The A9's colour manager, between the scalers and the converter, adds a
 * histogram of the destination and a curve on RGB: gamma, solarization and a
 * tone curve. Sharpening and blurring go into the scaling filters.
 *
 * The T7000 (A8) has the second revision (AppleM2ScalerCSCHalMSR2, ADT
 * "scaler,t7000", hardware-version 2): the same surfaces, converter and
 * vertical scaler, the horizontal scaler at 0x2800, luma and chroma filters
 * in separate banks, and no colour manager, alpha register, ARGB1555 or
 * 1-plane 4:2:2 10-bit. So it has no fill, histogram or curves.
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
#include <linux/fixp-arith.h>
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
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/workqueue.h>
#include <uapi/linux/apple-msr.h>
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
#define  MSR_DMA_CFG_S8000	0xe0		/* iOS's values */
#define  MSR_DMA_CFG_T7000	0xe00
#define  MSR_DMA_CFG_T7000_ROT	0xee0
#define MSR_UPDATE_MASK		0x098
#define  MSR_UPDATE_ALL		GENMASK(31, 1)	/* iOS's value before a start */
#define MSR_DEBUG_STATUS	0x09c
/* two registers iOS sets right after a reset, to these values */
#define MSR_INIT_A0		0x0a0
#define  MSR_INIT_A0_VAL	1
#define MSR_INIT_C00		0xc00
#define  MSR_INIT_C00_S8000	0x3ff
#define  MSR_INIT_C00_T7000	0x7f

/* One window per surface, source at 0x100 and destination at 0x200 */
#define MSR_SRC			0x100
#define MSR_DST			0x200
#define  MSR_PL_FORMAT		0x00
#define  MSR_PL_ADDR_Y		0x04
#define  MSR_PL_ADDR_C		0x08
#define  MSR_PL_PITCH_Y		0x0c
#define  MSR_PL_PITCH_C		0x10
/* the window's position in the plane, chroma in chroma samples */
#define  MSR_PL_OFFSET_Y	0x14
#define  MSR_PL_OFFSET_C	0x18
#define   MSR_PL_OFFSET_X	GENMASK(13, 0)
#define   MSR_PL_OFFSET_YPOS	GENMASK(29, 16)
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
 * Border fill: with it on, the destination window (its offset and size) is
 * filled with the colour, except its top-left part up to the origin, where
 * the picture goes. The colour is in the destination's channels, after the
 * converter, 10 bits each. It needs the horizontal scaler's path.
 */
#define MSR_BORDER		0x3034
#define  MSR_BORDER_ENABLE	BIT(31)
#define  MSR_BORDER_ALPHA	BIT(30)
#define  MSR_BORDER_C2		GENMASK(29, 20)
#define  MSR_BORDER_C1		GENMASK(19, 10)
#define  MSR_BORDER_C0		GENMASK(9, 0)
#define MSR_BORDER_ORIGIN_Y	0x3038
#define MSR_BORDER_ORIGIN_C	0x303c

/* the histogram of the destination, from its window in the picture */
#define MSR_HIST_CTRL		0x3000
#define  MSR_HIST_FIXED		1		/* 64 equal bins */
#define  MSR_HIST_EDGES		3		/* 9 bins between 8 edges */
#define MSR_HIST_OFFSET_Y	0x3004
#define MSR_HIST_OFFSET_C	0x3008
#define  MSR_HIST_OFF_Y		GENMASK(13, 0)
#define  MSR_HIST_OFF_X		GENMASK(29, 16)
#define MSR_HIST_SIZE_Y		0x300c
#define MSR_HIST_SIZE_C		0x3010
#define  MSR_HIST_SIZE_H	GENMASK(14, 0)
#define  MSR_HIST_SIZE_W	GENMASK(30, 16)
#define MSR_HIST_EDGE(i)	(0x3014 + 4 * (i))	/* the largest 10-bit value in bin i */
#define MSR_HIST_BINS(c)	(0x3100 + 0x100 * (c))
#define MSR_HIST_NBINS		64
#define MSR_HIST_NEDGES		8
#define MSR_HIST_CHANNELS	3

/*
 * The colour manager, between the scalers and the converter: an input matrix
 * (YCbCr to RGB), a degamma curve, a gamut matrix and a regamma curve, on
 * RGB. Each curve is one table for all three channels, two samples a word
 * with linear interpolation between them and two more in an end register:
 * the sample just past 1.0 and the one at 1.125. The tables only take writes
 * while the colour manager is on, and read back as 0.
 */
#define MSR_CM_CTRL		0x3400
#define  MSR_CM_ENABLE		BIT(0)
#define MSR_CM_DEGAMMA_END	0x3404
#define MSR_CM_GAMUT(i)		(0x3408 + 4 * (i))	/* 4.12 */
#define MSR_CM_REGAMMA_END	0x342c
#define MSR_CM_IN_CTRL		0x3500
#define MSR_CM_IN_PRE(i)	(0x3504 + 4 * (i))	/* 10-bit codes */
#define MSR_CM_IN_COEF(i)	(0x3510 + 4 * (i))	/* 4.12 */
#define MSR_CM_IN_POST(i)	(0x3534 + 4 * (i))	/* 10-bit codes */
#define  MSR_CM_IN_OFFSET	GENMASK(10, 0)
#define MSR_CM_OUT_CTRL		0x3600
#define MSR_CM_DEGAMMA		0x3700		/* 128 + 2 samples, 1.0 is 8191 */
#define MSR_CM_REGAMMA		0x3800		/* 1024 + 2 samples, 1.0 is 1023 */
#define  MSR_CM_LUT_LO		GENMASK(15, 0)
#define  MSR_CM_LUT_HI		GENMASK(31, 16)
#define MSR_CM_DEGAMMA_SAMPLES	128
#define MSR_CM_REGAMMA_SAMPLES	1024
#define MSR_CM_REGAMMA_MAX	1023

/*
 * The vertical scaler at 0x1000, the horizontal one at 0x2000. Each scales
 * luma and chroma with steps and initial phases of their own. Steps are the
 * source/destination ratio in unsigned 3.19, initial phases a signed 1.20
 * fraction of a source pixel. Filter register i * 32 + p holds tap i of
 * phase p, a signed 4.12 coefficient for chroma and one for luma.
 */
#define MSR_SCALE_V		0x1000
#define MSR_SCALE_H_S8000	0x2000
#define MSR_SCALE_H_T7000	0x2800
#define  MSR_SC_ENABLE		0x00
#define  MSR_SC_INIT_Y		0x04
#define  MSR_SC_INIT_C		0x08
#define   MSR_SC_INIT		GENMASK(20, 0)
#define  MSR_SC_STEP_Y		0x0c
#define  MSR_SC_STEP_C		0x10
#define   MSR_SC_STEP		GENMASK(22, 1)
#define  MSR_SC_FILTER		0x400		/* the A8's luma bank */
#define  MSR_SC_FILTER_C	0xc00		/* the A8's chroma bank */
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
/* the picture, and with the fill on the bars above and left of it */
#define MSR_MAX_PASSES		3
#define MSR_MIN_BORDER		4	/* the block's smallest window */
#define MSR_TIMEOUT_MS		1000
#define MSR_AUTOSUSPEND_MS	200

/**
 * struct msr_variant - what differs between the scalers
 * @init_c00: the value of the register at 0xc00 after a reset
 * @scale_h: the horizontal scaler's registers
 * @split_filters: the filters keep luma and chroma in separate banks, one
 *	coefficient a word, rather than both in each word
 * @cm: the colour manager: histogram, border fill and curves
 * @alpha: the alpha register for destinations with alpha
 * @all_formats: the formats only the A9 has: ARGB1555 and 1-plane 4:2:2
 *	10-bit
 * @dma_cfg: the DMA configuration register's value
 * @dma_cfg_rot: its value while rotating
 */
struct msr_variant {
	u32 init_c00, scale_h;
	bool split_filters, cm, alpha, all_formats;
	u32 dma_cfg, dma_cfg_rot;
};

static const struct msr_variant msr_t7000 = {
	.init_c00 = MSR_INIT_C00_T7000,
	.scale_h = MSR_SCALE_H_T7000,
	.split_filters = true,
	.dma_cfg = MSR_DMA_CFG_T7000,
	.dma_cfg_rot = MSR_DMA_CFG_T7000_ROT,
};

static const struct msr_variant msr_s8000 = {
	.init_c00 = MSR_INIT_C00_S8000,
	.scale_h = MSR_SCALE_H_S8000,
	.cm = true,
	.alpha = true,
	.all_formats = true,
	.dma_cfg = MSR_DMA_CFG_S8000,
	.dma_cfg_rot = MSR_DMA_CFG_S8000,
};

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
 * @ten: 10 bits per sample
 * @a9: only the A9 has it
 */
struct msr_fmt {
	u32 fourcc;
	u8 code;
	u32 swizzle;
	enum msr_kind kind;
	u8 cpp, planes, hsub, vsub;
	bool ten, a9;
};

#define MSR_YUV_FMT(f, c, b, p, h, v) \
	.fourcc = V4L2_PIX_FMT_##f, .code = c, .kind = MSR_YUV, .cpp = b, \
	.planes = p, .hsub = h, .vsub = v
#define MSR_RGB_FMT(f, c, s, b) \
	.fourcc = V4L2_PIX_FMT_##f, .code = c, .swizzle = s, .kind = MSR_RGB, .cpp = b, \
	.planes = 1, .hsub = 1, .vsub = 1

/* The codes are the A9's, and the A8's; each format works on either side */
static const struct msr_fmt msr_formats[] = {
	{ MSR_YUV_FMT(NV12, 0x10, 1, 2, 2, 2) },
	{ MSR_YUV_FMT(NV16, 0x11, 1, 2, 2, 1) },
	{ MSR_YUV_FMT(NV24, 0x12, 1, 2, 1, 1) },
	{ MSR_YUV_FMT(YUYV, 0x08, 2, 1, 2, 1) },
	/* 10 bits at the top of 16 */
	{ MSR_YUV_FMT(P010, 0x14, 2, 2, 2, 2), .ten = true },
	{ MSR_YUV_FMT(Y210, 0x0c, 4, 1, 2, 1), .ten = true, .a9 = true },
	{ .fourcc = V4L2_PIX_FMT_GREY, .code = 0x0a, .kind = MSR_GREY, .cpp = 1,
	  .planes = 1, .hsub = 1, .vsub = 1 },
	/* memory B, G, R, A is 0x03020100 */
	{ MSR_RGB_FMT(ABGR32, 0x04, 0x03020100, 4) },
	{ MSR_RGB_FMT(XBGR32, 0x04, 0x03020100, 4) },
	{ MSR_RGB_FMT(RGBA32, 0x04, 0x03000102, 4) },
	{ MSR_RGB_FMT(RGBX32, 0x04, 0x03000102, 4) },
	{ MSR_RGB_FMT(BGRA32, 0x04, 0x02010003, 4) },
	{ MSR_RGB_FMT(BGRX32, 0x04, 0x02010003, 4) },
	{ MSR_RGB_FMT(ARGB32, 0x04, 0x00010203, 4) },
	{ MSR_RGB_FMT(XRGB32, 0x04, 0x00010203, 4) },
	{ MSR_RGB_FMT(ARGB2101010, 0x01, 0, 4) },
	{ MSR_RGB_FMT(RGB565, 0x00, 0, 2) },
	{ MSR_RGB_FMT(ARGB555, 0x02, 0, 2), .a9 = true },
	{ MSR_RGB_FMT(XRGB555, 0x02, 0, 2), .a9 = true },
};

/*
 * Colour is worked out as affine maps, out = M in + o, in Q16 (1.0 = 65536)
 * on samples normalised to 1.0: from the source to full-range YCbCr with
 * centred chroma, the effects there, then to the destination.
 */
#define MSR_Q			16
#define MSR_Q_ONE		((s32)BIT(MSR_Q))
#define MSR_Q_FRAC(a, b)	DIV_ROUND_CLOSEST((a) * MSR_Q_ONE, (b))

/**
 * struct msr_affine - an affine colour map
 * @m: the matrix, row-major, Q16
 * @o: the offsets, Q16
 */
struct msr_affine {
	s32 m[9];
	s32 o[3];
};

/*
 * RGB to full-range YCbCr with centred chroma and back, for BT.601, BT.709
 * and BT.2020: the standard matrices for Kr/Kb 0.299/0.114, 0.2126/0.0722
 * and 0.2627/0.0593, rounded to the nearest. RGB is full range.
 */
static const s32 msr_ycc_from_rgb[3][9] = {
	/* BT.601 */
	{ 19595, 38470, 7471,
	  -11058, -21710, 32768,
	  32768, -27439, -5329 },
	/* BT.709 */
	{ 13933, 46871, 4732,
	  -7509, -25259, 32768,
	  32768, -29763, -3005 },
	/* BT.2020 */
	{ 17216, 44433, 3886,
	  -9151, -23617, 32768,
	  32768, -30133, -2635 },
};

static const s32 msr_rgb_from_ycc[3][9] = {
	/* BT.601 */
	{ 65536, 0, 91881,
	  65536, -22553, -46802,
	  65536, 116130, 0 },
	/* BT.709 */
	{ 65536, 0, 103206,
	  65536, -12276, -30679,
	  65536, 121609, 0 },
	/* BT.2020 */
	{ 65536, 0, 96639,
	  65536, -10784, -37444,
	  65536, 123299, 0 },
};

/*
 * What a side's samples are, for the converter: RGB, or an encoding (0
 * BT.601, 1 BT.709, 2 BT.2020) and a range. The block widens 8-bit samples
 * to 10 bits (x << 2 | x >> 6), so a sample's value is its code over 255 or
 * 1023. Limited range is taken as Y' = 16/255 + 219/255 Y and
 * C' = 128/255 + 224/255 C with 8 bits, Y' = 64/1023 + 876/1023 Y and
 * C' = 512/1023 + 896/1023 C with 10; full range as C' = 128/255 + C, or
 * 512/1023 + C.
 */
#define MSR_CSC_RGB		0
#define MSR_CSC_YUV(enc, full)	(1 + 2 * (enc) + (full))
#define MSR_CSC_ENC(kind)	(((kind) - 1) / 2)
#define MSR_CSC_FULL(kind)	(((kind) - 1) % 2)
#define MSR_CSC_REF_ENC		1	/* where RGB meets RGB: BT.709 */

/**
 * struct msr_fx - the picture adjustments and the colour effect
 * @brightness: added to luma, in 1/255
 * @contrast: luma gain around mid-grey, in 1/128
 * @saturation: chroma gain, in 1/128
 * @hue: chroma rotation, in degrees
 * @colorfx: the V4L2_CID_COLORFX effect
 * @cbcr: the V4L2_CID_COLORFX_CBCR chroma, Cb << 8 | Cr
 * @sharpness: the scalers' sharpening, in 1/50, or blur below 0, in 1/100
 * @curve: the colour manager's regamma curve is not the identity
 */
struct msr_fx {
	s32 brightness, contrast, saturation, hue;
	u32 colorfx, cbcr;
	s32 sharpness;
	bool curve;
};

#define MSR_FX_DEFAULT ((struct msr_fx){ .contrast = 128, .saturation = 128, .cbcr = 0x8080 })

/**
 * struct msr_colorfx - a colour effect: an affine map of luma and chroma
 * @id: the V4L2_COLORFX value
 * @y_neg: luma is inverted
 * @chroma: the chroma gain, in quarters
 * @cb: added to Cb, in 1/255
 * @cr: added to Cr, in 1/255
 */
struct msr_colorfx {
	u8 id;
	bool y_neg;
	s8 chroma, cb, cr;
};

static const struct msr_colorfx msr_colorfx[] = {
	{ V4L2_COLORFX_NONE,		false,	4,	0,	0 },
	{ V4L2_COLORFX_BW,		false,	0,	0,	0 },
	{ V4L2_COLORFX_SEPIA,		false,	0,	-24,	18 },
	{ V4L2_COLORFX_NEGATIVE,	true,	-4,	0,	0 },
	{ V4L2_COLORFX_SKY_BLUE,	false,	2,	28,	-14 },
	{ V4L2_COLORFX_GRASS_GREEN,	false,	2,	-20,	-24 },
	{ V4L2_COLORFX_VIVID,		false,	6,	0,	0 },
	{ V4L2_COLORFX_AQUA,		false,	2,	20,	-28 },
	{ V4L2_COLORFX_ANTIQUE,		false,	1,	-16,	12 },
	{ V4L2_COLORFX_SET_CBCR,	false,	0,	0,	0 },
	/* a curve: tones above mid-grey are inverted */
	{ V4L2_COLORFX_SOLARIZATION,	false,	4,	0,	0 },
};

/**
 * struct msr_pass - one run of the block over part of the destination
 * @win: the window it writes
 * @bw: the width of the window's top-left part that is not filled, the
 *	picture: 0 fills the whole window, the window's width none of it
 * @bh: its height
 */
struct msr_pass {
	struct v4l2_rect win;
	u32 bw, bh;
};

/**
 * struct msr_dev - the scaler
 * @dev: the platform device
 * @var: what this scaler has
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
 * @pass: the frame's passes over the destination; the last one draws the
 *	picture
 * @npass: their number
 * @ipass: the one the block is running
 * @border: the border register's value for the frame's passes
 * @hist: the histogram control register's value for the frame's picture
 * @degamma: the identity degamma table's words and end word
 * @regamma: the frame's regamma table's words and end word
 * @watchdog: ends a frame that does not interrupt
 */
struct msr_dev {
	struct device *dev;
	const struct msr_variant *var;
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
	struct msr_pass pass[MSR_MAX_PASSES];
	unsigned int npass, ipass;
	u32 border, hist;
	u32 degamma[MSR_CM_DEGAMMA_SAMPLES / 2 + 1];
	u32 regamma[MSR_CM_REGAMMA_SAMPLES / 2 + 1];
	struct delayed_work watchdog;
};

/**
 * struct msr_filter - a scaler's filter registers, as computed for its steps
 * @step_y: the luma step they are for, 0 before the first frame
 * @step_c: the chroma step
 * @sharp_y: the luma sharpness they are for
 * @sharp_c: the chroma sharpness
 * @words: register i * 32 + p, tap i of phase p: chroma << 16 | luma
 */
struct msr_filter {
	u32 step_y, step_c;
	s32 sharp_y, sharp_c;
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
 * @fx: the picture adjustments and the colour effect, under &msr_dev.hw_lock
 * @compose: where the picture goes in the destination, under &msr_dev.hw_lock
 * @fill: fill the destination outside @compose, under &msr_dev.hw_lock
 * @bg: the fill colour, 0x00BBGGRR, under &msr_dev.hw_lock
 * @hist_mode: the V4L2_CID_APPLE_MSR_HISTOGRAM_MODE value, under
 *	&msr_dev.hw_lock
 * @hist_edges: the bin edges for 9 bins, under &msr_dev.hw_lock
 * @hist_win: the histogram's window in the picture, under &msr_dev.hw_lock
 * @hist: the last frame's histogram, under &msr_dev.hw_lock
 * @regamma: the regamma table's words for &msr_fx.curve, under
 *	&msr_dev.hw_lock
 * @curve: scratch for the controls to build @regamma in
 * @turned: the destination is turned by 90 or 270 degrees
 * @filter: the vertical and the horizontal scaler's filters, kept from frame
 *	to frame (a reset clears the block's copy); only the jobs use them
 * @hdl: the controls
 * @rotate: the rotate control
 * @hflip: the horizontal flip control
 * @vflip: the vertical flip control
 * @colorfx: the colour effect control
 * @gamma: the gamma control
 * @tone: the tone curve control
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
	struct msr_fx fx;
	struct v4l2_rect compose;
	bool fill;
	u32 bg;
	u32 hist_mode;
	u16 hist_edges[MSR_HIST_NEDGES];
	struct v4l2_rect hist_win;
	u32 hist[MSR_HIST_CHANNELS * MSR_HIST_NBINS];
	u32 regamma[MSR_CM_REGAMMA_SAMPLES / 2 + 1];
	u32 curve[MSR_CM_REGAMMA_SAMPLES / 2 + 1];
	bool turned;
	struct msr_filter filter[2];
	struct v4l2_ctrl_handler hdl;
	struct v4l2_ctrl *rotate, *hflip, *vflip;
	struct v4l2_ctrl *colorfx, *gamma, *tone;
	u32 osequence, csequence;
};

/**
 * struct msr_pipe - how a source meets a destination
 * @shsub: the horizontal chroma subsampling the scalers read
 * @svsub: the vertical one
 * @dhsub: the horizontal chroma subsampling the scalers deliver
 * @dvsub: the vertical one
 * @from: what the converter takes, MSR_CSC_RGB or MSR_CSC_YUV()
 * @to: what it delivers
 * @from10: the source has 10 bits per sample
 * @to10: the destination has
 * @csc: the converter runs: @from and @to differ, an effect is on, or 8-bit
 *	YCbCr becomes 10-bit
 * @cm: the colour manager runs a curve; it takes the source's samples, and
 *	the converter takes RGB from it
 * @cm_from: what the colour manager takes
 */
struct msr_pipe {
	u8 shsub, svsub, dhsub, dvsub;
	u8 from, to;
	bool from10, to10;
	bool csc, cm;
	u8 cm_from;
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

static bool msr_has_fmt(const struct msr_dev *msr, const struct msr_fmt *f)
{
	return msr->var->all_formats || !f->a9;
}

static const struct msr_fmt *msr_find_fmt(const struct msr_dev *msr, u32 fourcc)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(msr_formats); i++)
		if (msr_formats[i].fourcc == fourcc && msr_has_fmt(msr, &msr_formats[i]))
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
static bool msr_fx_on(const struct msr_fx *fx)
{
	return fx->brightness || fx->contrast != 128 || fx->saturation != 128 || fx->hue ||
	       (fx->colorfx != V4L2_COLORFX_NONE && fx->colorfx != V4L2_COLORFX_SOLARIZATION);
}

/* Greyscale has no converter: the effects leave it alone */
static struct msr_pipe msr_pipe(const struct msr_fmt *sf, const struct v4l2_pix_format_mplane *spix,
				const struct msr_fmt *df, const struct v4l2_pix_format_mplane *dpix,
				const struct msr_fx *fx)
{
	struct msr_pipe p = {
		.shsub = sf->hsub, .svsub = sf->vsub,
		.from = msr_csc_kind(sf, spix), .to = msr_csc_kind(df, dpix),
		.from10 = sf->ten, .to10 = df->ten,
	};

	/* the curve works on RGB: the colour manager converts YCbCr to it */
	if (fx->curve) {
		p.cm = true;
		p.cm_from = p.from;
		p.from = MSR_CSC_RGB;
	}

	/*
	 * The block widens 8-bit YCbCr to 10 bits by repeating the top bits:
	 * that misses the 10-bit ranges by up to 3 codes, the converter gets
	 * them. Narrowing drops the low bits, which is exact.
	 */
	p.csc = sf->kind != MSR_GREY &&
		(p.from != p.to || msr_fx_on(fx) || (p.from != MSR_CSC_RGB && !p.from10 && p.to10));
	p.dhsub = p.csc || p.cm ? 1 : df->hsub;
	p.dvsub = p.csc || p.cm ? 1 : df->vsub;
	return p;
}

static struct msr_pipe msr_ctx_pipe(const struct msr_ctx *ctx, const struct msr_fx *fx)
{
	return msr_pipe(ctx->src, &ctx->out_fmt, ctx->dst, &ctx->cap_fmt, fx);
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

/* Packed 4:2:2 destinations have no border fill (iOS's rule), nor the A8 */
static bool msr_can_fill(const struct msr_dev *msr, const struct msr_fmt *f)
{
	return msr->var->cm && (f->planes == 2 || f->hsub == 1);
}

static bool msr_full(const struct v4l2_rect *r, const struct v4l2_pix_format_mplane *pix)
{
	return !r->left && !r->top && r->width == pix->width && r->height == pix->height;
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
	u32 min_bpl = ALIGN(w * f->cpp, MSR_PITCH_ALIGN);
	u32 max_bpl = MSR_MAX_SIZE * f->cpp;
	u32 bpl = pix->plane_fmt[0].bytesperline;

	if (bpl < min_bpl || bpl > max_bpl || !IS_ALIGNED(bpl, MSR_PITCH_ALIGN))
		bpl = min_bpl;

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

/* The even picture sizes the source crop scales to, in luma and chroma */
static void msr_out_range(struct msr_ctx *ctx, const struct msr_pipe *p,
			  u32 *wmin, u32 *wmax, u32 *hmin, u32 *hmax)
{
	if (ctx->turned) {
		msr_dst_range(ctx->crop.height, p->svsub, p->dhsub, wmin, wmax);
		msr_dst_range(ctx->crop.width, p->shsub, p->dvsub, hmin, hmax);
	} else {
		msr_dst_range(ctx->crop.width, p->shsub, p->dhsub, wmin, wmax);
		msr_dst_range(ctx->crop.height, p->svsub, p->dvsub, hmin, hmax);
	}
}

/* A new destination format: the picture fills it again */
static void msr_set_cap_fmt(struct msr_ctx *ctx, const struct v4l2_pix_format_mplane *pix,
			    const struct msr_fmt *fmt)
{
	unsigned long flags;

	ctx->cap_fmt = *pix;
	ctx->dst = fmt;
	spin_lock_irqsave(&ctx->msr->hw_lock, flags);
	ctx->compose = (struct v4l2_rect){ 0, 0, pix->width, pix->height };
	spin_unlock_irqrestore(&ctx->msr->hw_lock, flags);
}

/* A compose rectangle inside the destination, that the source crop scales to */
static void msr_adjust_compose(struct msr_ctx *ctx, struct v4l2_rect *r)
{
	struct msr_pipe p = msr_ctx_pipe(ctx, &ctx->fx);
	u32 bw = ctx->cap_fmt.width, bh = ctx->cap_fmt.height;
	u32 wmin, wmax, hmin, hmax, w, h;

	msr_out_range(ctx, &p, &wmin, &wmax, &hmin, &hmax);
	w = min(clamp_t(u32, ALIGN(r->width, 2), wmin, wmax), bw);
	h = min(clamp_t(u32, ALIGN(r->height, 2), hmin, hmax), bh);
	r->left = clamp_t(s32, r->left, 0, bw - w) & ~1;
	r->top = clamp_t(s32, r->top, 0, bh - h) & ~1;
	r->width = w;
	r->height = h;
}

/* A crop rectangle inside the source, that scales to the destination */
static void msr_adjust_crop(struct msr_ctx *ctx, struct v4l2_rect *r)
{
	struct msr_pipe p = msr_ctx_pipe(ctx, &ctx->fx);
	struct msr_orient o = msr_orient(ctx->compose.width, ctx->compose.height, &p, ctx->turned);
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

/*
 * One phase with the sharpness: unsharp masking, c + k (c - g), where g is
 * the filter for half the bandwidth. Positive @sharp gives k = sharp / 50,
 * up to 2; negative blurs, k = sharp / 100, down to g alone. Flat areas still
 * come through unchanged; the overshoot at edges clamps at black.
 */
static void msr_filter_taps(u32 step, unsigned int taps, unsigned int p, s32 sharp, s16 *out)
{
	s16 g[MSR_TAPS_H];
	s32 k, left = MSR_COEF_ONE;
	unsigned int t, big = 0;

	msr_filter_phase(step, taps, p, out);
	if (!sharp)
		return;
	msr_filter_phase(2 * max_t(u32, step, MSR_STEP_ONE), taps, p, g);
	/* k in 1/100 */
	k = sharp > 0 ? 2 * sharp : sharp;
	for (t = 0; t < taps; t++) {
		out[t] += DIV_ROUND_CLOSEST(k * (out[t] - g[t]), 100);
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
	msr_w(msr, MSR_INIT_C00, msr->var->init_c00);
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

/* A Q16 value as a register's signed fixed point with @frac fraction bits */
static s16 msr_fixed(s32 v, unsigned int frac)
{
	return clamp_t(s32, DIV_ROUND_CLOSEST(v, 1 << (MSR_Q - frac)), S16_MIN, S16_MAX);
}

/* @r = @a after @b */
static void msr_affine_mul(struct msr_affine *r, const struct msr_affine *a,
			   const struct msr_affine *b)
{
	struct msr_affine t;
	unsigned int i, j, k;

	for (i = 0; i < 3; i++) {
		s64 o = (s64)a->o[i] << MSR_Q;

		for (j = 0; j < 3; j++) {
			s64 sum = 0;

			for (k = 0; k < 3; k++)
				sum += (s64)a->m[3 * i + k] * b->m[3 * k + j];
			t.m[3 * i + j] = DIV_S64_ROUND_CLOSEST(sum, MSR_Q_ONE);
			o += (s64)a->m[3 * i + j] * b->o[j];
		}
		t.o[i] = DIV_S64_ROUND_CLOSEST(o, MSR_Q_ONE);
	}
	*r = t;
}

static struct msr_affine msr_affine_matrix(const s32 *m)
{
	struct msr_affine a = { };

	memcpy(a.m, m, sizeof(a.m));
	return a;
}

/* The offsets of limited-range luma and of chroma, in 1/255 or 1/1023 */
static s32 msr_ycc_offset(bool chroma, bool ten)
{
	return ten ? MSR_Q_FRAC(chroma ? 512 : 64, 1023) : MSR_Q_FRAC(chroma ? 128 : 16, 255);
}

/*
 * A side's samples to full-range YCbCr with centred chroma (@to false), or
 * back; @ten for 10 bits per sample
 */
static struct msr_affine msr_affine_range(u8 kind, bool ten, bool to)
{
	bool full = MSR_CSC_FULL(kind);
	s32 max = ten ? 1023 : 255, sh = ten ? 2 : 0;
	s32 ys = full ? MSR_Q_ONE : MSR_Q_FRAC(max, 219 << sh);
	s32 cs = full ? MSR_Q_ONE : MSR_Q_FRAC(max, 224 << sh);
	s32 yo = full ? 0 : msr_ycc_offset(false, ten), co = msr_ycc_offset(true, ten);

	if (to) {
		ys = full ? MSR_Q_ONE : MSR_Q_FRAC(219 << sh, max);
		cs = full ? MSR_Q_ONE : MSR_Q_FRAC(224 << sh, max);
		return (struct msr_affine){ { ys, 0, 0, 0, cs, 0, 0, 0, cs }, { yo, co, co } };
	}
	return (struct msr_affine){
		{ ys, 0, 0, 0, cs, 0, 0, 0, cs },
		{ -(s32)div_s64((s64)ys * yo, MSR_Q_ONE), -(s32)div_s64((s64)cs * co, MSR_Q_ONE),
		  -(s32)div_s64((s64)cs * co, MSR_Q_ONE) },
	};
}

/* The adjustments, then the colour effect, on full-range centred YCbCr */
static struct msr_affine msr_affine_fx(const struct msr_fx *fx)
{
	s32 c = fx->contrast * (MSR_Q_ONE / 128), sat = fx->saturation * (MSR_Q_ONE / 128);
	/* fixp_*32() give Q31 */
	s32 cs = fx->hue ? (s64)sat * fixp_cos32(fx->hue) >> 31 : sat;
	s32 sn = fx->hue ? (s64)sat * fixp_sin32(fx->hue) >> 31 : 0;
	const struct msr_colorfx *e = &msr_colorfx[0];
	struct msr_affine adj = {
		{ c, 0, 0, 0, cs, -sn, 0, sn, cs },
		{ MSR_Q_ONE / 2 - c / 2 + MSR_Q_FRAC(fx->brightness, 255), 0, 0 },
	};
	struct msr_affine eff;
	s32 k, cb, cr;

	for (unsigned int i = 0; i < ARRAY_SIZE(msr_colorfx); i++)
		if (msr_colorfx[i].id == fx->colorfx)
			e = &msr_colorfx[i];
	k = e->chroma * (MSR_Q_ONE / 4);
	cb = MSR_Q_FRAC(e->cb, 255);
	cr = MSR_Q_FRAC(e->cr, 255);
	if (e->id == V4L2_COLORFX_SET_CBCR) {
		cb = MSR_Q_FRAC((s32)(fx->cbcr >> 8 & 0xff) - 128, 255);
		cr = MSR_Q_FRAC((s32)(fx->cbcr & 0xff) - 128, 255);
	}
	eff = (struct msr_affine){
		{ e->y_neg ? -MSR_Q_ONE : MSR_Q_ONE, 0, 0, 0, k, 0, 0, 0, k },
		{ e->y_neg ? MSR_Q_ONE : 0, cb, cr },
	};
	msr_affine_mul(&eff, &eff, &adj);
	return eff;
}

/*
 * The converter: from the source to full-range YCbCr with centred chroma in
 * the source's encoding (the destination's from RGB), the effects, then to
 * the destination. The block adds its pre-offsets before the matrix: they
 * centre the source's samples, as iOS does.
 */
static void msr_program_csc(struct msr_dev *msr, const struct msr_pipe *p,
			    const struct msr_fx *fx)
{
	u8 ref = p->from != MSR_CSC_RGB ? MSR_CSC_ENC(p->from) :
		 p->to != MSR_CSC_RGB ? MSR_CSC_ENC(p->to) : MSR_CSC_REF_ENC;
	struct msr_affine a, b;
	s32 pre[3] = { };
	unsigned int i, j;

	if (!p->csc) {
		msr_w(msr, MSR_CSC_CTRL, 0);
		return;
	}
	if (p->from == MSR_CSC_RGB)
		a = msr_affine_matrix(msr_ycc_from_rgb[ref]);
	else
		a = msr_affine_range(p->from, p->from10, false);
	b = msr_affine_fx(fx);
	msr_affine_mul(&a, &b, &a);
	if (p->to == MSR_CSC_RGB) {
		b = msr_affine_matrix(msr_rgb_from_ycc[ref]);
		msr_affine_mul(&a, &b, &a);
	} else {
		if (MSR_CSC_ENC(p->to) != ref) {
			b = msr_affine_matrix(msr_rgb_from_ycc[ref]);
			msr_affine_mul(&a, &b, &a);
			b = msr_affine_matrix(msr_ycc_from_rgb[MSR_CSC_ENC(p->to)]);
			msr_affine_mul(&a, &b, &a);
		}
		b = msr_affine_range(p->to, p->to10, true);
		msr_affine_mul(&a, &b, &a);
	}
	if (p->from != MSR_CSC_RGB) {
		pre[0] = MSR_CSC_FULL(p->from) ? 0 : -msr_ycc_offset(false, p->from10);
		pre[1] = -msr_ycc_offset(true, p->from10);
		pre[2] = pre[1];
	}
	for (i = 0; i < 3; i++) {
		/* out = M (in + pre) + post */
		s64 post = (s64)a.o[i] << MSR_Q;

		/* with the pre-offsets as the block has them */
		for (j = 0; j < 3; j++)
			post -= (s64)a.m[3 * i + j] * (msr_fixed(pre[j], 13) << (MSR_Q - 13));
		msr_w(msr, MSR_CSC_PRE(i), FIELD_PREP(MSR_CSC_VAL, (u16)msr_fixed(pre[i], 13)));
		post = DIV_S64_ROUND_CLOSEST(post, MSR_Q_ONE);
		msr_w(msr, MSR_CSC_POST(i), FIELD_PREP(MSR_CSC_VAL, (u16)msr_fixed(post, 13)));
	}
	for (i = 0; i < 9; i++)
		msr_w(msr, MSR_CSC_COEF(i), FIELD_PREP(MSR_CSC_VAL, (u16)msr_fixed(a.m[i], 12)));
	msr_w(msr, MSR_CSC_CTRL, MSR_CSC_ENABLE);
}

/* A sample of 8 or 10 bits as the block holds it, a 10-bit code */
static s32 msr_code(s32 v, bool ten)
{
	return ten ? v << 2 : v << 2 | v >> 6;
}

/*
 * The colour manager: the source to RGB in its input matrix, the identity
 * for degamma and gamut, the curve as regamma. Its input matrix's offsets
 * are codes of the block's 10-bit samples, which centre the source exactly.
 */
static void msr_program_cm(struct msr_dev *msr, const struct msr_pipe *p)
{
	bool ten = p->from10, full = MSR_CSC_FULL(p->cm_from);
	s32 pre[3], code[3];
	struct msr_affine a, b;
	unsigned int i, j;

	if (!msr->var->cm)
		return;
	if (!p->cm) {
		msr_w(msr, MSR_CM_CTRL, 0);
		msr_w(msr, MSR_CM_IN_CTRL, 0);
		msr_w(msr, MSR_CM_OUT_CTRL, 0);
		return;
	}
	/* first: the tables take writes only with it on */
	msr_w(msr, MSR_CM_CTRL, MSR_CM_ENABLE);
	__iowrite32_copy(msr->regs + MSR_CM_DEGAMMA, msr->degamma, MSR_CM_DEGAMMA_SAMPLES / 2);
	msr_w(msr, MSR_CM_DEGAMMA_END, msr->degamma[MSR_CM_DEGAMMA_SAMPLES / 2]);
	for (i = 0; i < 9; i++)
		msr_w(msr, MSR_CM_GAMUT(i), i % 4 ? 0 : MSR_COEF_ONE);
	__iowrite32_copy(msr->regs + MSR_CM_REGAMMA, msr->regamma, MSR_CM_REGAMMA_SAMPLES / 2);
	msr_w(msr, MSR_CM_REGAMMA_END, msr->regamma[MSR_CM_REGAMMA_SAMPLES / 2]);
	msr_w(msr, MSR_CM_OUT_CTRL, 0);
	if (p->cm_from == MSR_CSC_RGB) {
		msr_w(msr, MSR_CM_IN_CTRL, 0);
		return;
	}

	b = msr_affine_range(p->cm_from, ten, false);
	a = msr_affine_matrix(msr_rgb_from_ycc[MSR_CSC_ENC(p->cm_from)]);
	msr_affine_mul(&a, &a, &b);
	code[0] = full ? 0 : -msr_code(16, ten);
	code[1] = -msr_code(128, ten);
	code[2] = code[1];
	for (i = 0; i < 3; i++)
		pre[i] = DIV_ROUND_CLOSEST(code[i] * MSR_Q_ONE, 1023);
	for (i = 0; i < 3; i++) {
		/* out = M (in + pre) + post, in codes */
		s64 post = (s64)a.o[i] << MSR_Q;

		for (j = 0; j < 3; j++)
			post -= (s64)a.m[3 * i + j] * pre[j];
		post = DIV_S64_ROUND_CLOSEST(post, MSR_Q_ONE);
		post = DIV_S64_ROUND_CLOSEST(post * 1023, MSR_Q_ONE);
		msr_w(msr, MSR_CM_IN_PRE(i), FIELD_PREP(MSR_CM_IN_OFFSET, (u32)code[i]));
		msr_w(msr, MSR_CM_IN_POST(i),
		      FIELD_PREP(MSR_CM_IN_OFFSET, (u32)clamp_t(s64, post, -1024, 1023)));
	}
	for (i = 0; i < 9; i++)
		msr_w(msr, MSR_CM_IN_COEF(i), FIELD_PREP(MSR_CSC_VAL, (u16)msr_fixed(a.m[i], 12)));
	msr_w(msr, MSR_CM_IN_CTRL, MSR_CSC_ENABLE);
}

/*
 * Where the colour manager's curves take their samples, as iOS places them:
 * degamma sample i at i * 0x100401 / 128 and regamma sample i at
 * i * 0x100040 / 1024, in 12.20, the last of each at 1.125.
 */
static u32 msr_cm_x(unsigned int i, unsigned int n)
{
	if (i > n)
		return n == MSR_CM_DEGAMMA_SAMPLES ? 0x120080 : 0x120008;
	return i * (n == MSR_CM_DEGAMMA_SAMPLES ? 0x100401 : 0x100040) / n;
}

static u32 msr_cm_word(u16 lo, u16 hi)
{
	return FIELD_PREP(MSR_CM_LUT_LO, lo) | FIELD_PREP(MSR_CM_LUT_HI, hi);
}

/* The identity degamma: 1.0 is 8191, the table holds up to 16383 */
static u16 msr_cm_degamma_sample(unsigned int i)
{
	return min_t(u64, ((u64)msr_cm_x(i, MSR_CM_DEGAMMA_SAMPLES) * 8191 + BIT(19)) >> 20, 16383);
}

static void msr_cm_degamma(u32 *words)
{
	for (unsigned int i = 0; i <= MSR_CM_DEGAMMA_SAMPLES / 2; i++)
		words[i] = msr_cm_word(msr_cm_degamma_sample(2 * i),
				       msr_cm_degamma_sample(2 * i + 1));
}

/* log2(x) for x in Q16, 0 < x <= 1.0, in Q16 (not above 0) */
static s32 msr_log2(u32 x)
{
	int k = 16 - __fls(x);
	u64 m = (u64)x << (14 + k);	/* in [1, 2), Q30 */
	s32 r = -(k << 16);

	for (int bit = 15; bit >= 0; bit--) {
		m = (m * m) >> 30;
		if (m >= 2ULL << 30) {
			m >>= 1;
			r += BIT(bit);
		}
	}
	return r;
}

/* 2^(1 / 2^k) in Q30, k from 1 */
static const u32 msr_exp2_tab[16] = {
	1518500250, 1276901417, 1170923762, 1121280436, 1097253708, 1085434106,
	1079572136, 1076653033, 1075196443, 1074468888, 1074105294, 1073923544,
	1073832680, 1073787251, 1073764537, 1073753181,
};

/* 2^y for y in Q16, y <= 0, in Q16 */
static u32 msr_exp2(s32 y)
{
	u32 n = (u32)(-y + 0xffff) >> 16, f = y + (n << 16);	/* y = f - n, 0 <= f < 1 */
	u64 r = BIT(30);

	if (n > 30)
		return 0;
	for (int k = 0; k < 16; k++)
		if (f & BIT(15 - k))
			r = (r * msr_exp2_tab[k]) >> 30;
	return (r >> 14) >> n;
}

/*
 * The regamma table for the curve controls: the gamma, then solarization,
 * then the tone curve. Returns whether it differs from the identity.
 * @tone maps the 1024 10-bit values, interpolated in between.
 */
static u16 msr_cm_curve_sample(unsigned int i, s32 gamma, bool solarize, const u16 *tone)
{
	/* the input, Q16, at most 1.0; the table repeats 1.0 at 1.125 */
	u32 x = min_t(u32, msr_cm_x(i, MSR_CM_REGAMMA_SAMPLES) >> 4, MSR_Q_ONE);
	u32 pos;

	if (gamma != 100 && x)
		x = msr_exp2(div_s64((s64)msr_log2(x) * 100, gamma));
	if (solarize && x > MSR_Q_ONE / 2)
		x = MSR_Q_ONE - x;
	/* the tone curve, interpolated */
	pos = x * MSR_CM_REGAMMA_MAX;
	if (pos >> 16 >= MSR_CM_REGAMMA_MAX)
		return tone[MSR_CM_REGAMMA_MAX];
	return tone[pos >> 16] +
	       (((tone[(pos >> 16) + 1] - tone[pos >> 16]) * (s32)(pos & 0xffff)) >> 16);
}

static bool msr_cm_curve(u32 *words, s32 gamma, bool solarize, const u16 *tone)
{
	bool id = gamma == 100 && !solarize;
	unsigned int i;

	for (i = 0; i <= MSR_CM_REGAMMA_MAX; i++)
		id = id && tone[i] == i;
	if (id)
		return false;
	for (i = 0; i <= MSR_CM_REGAMMA_SAMPLES / 2; i++)
		words[i] = msr_cm_word(msr_cm_curve_sample(2 * i, gamma, solarize, tone),
				       msr_cm_curve_sample(2 * i + 1, gamma, solarize, tone));
	return true;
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

/*
 * A scaler's filters for its steps and sharpness, computed again only when
 * they change
 */
static void msr_compute_filter(struct msr_filter *f, unsigned int taps, u32 step_y, u32 step_c,
			       s32 sharp_y, s32 sharp_c)
{
	s16 y[MSR_TAPS_H], c[MSR_TAPS_H];
	unsigned int t, p;

	if (f->step_y == step_y && f->step_c == step_c && f->sharp_y == sharp_y &&
	    f->sharp_c == sharp_c)
		return;
	for (p = 0; p < MSR_FILTER_PHASES; p++) {
		msr_filter_taps(step_y, taps, p, sharp_y, y);
		if (step_c == step_y && sharp_c == sharp_y)
			memcpy(c, y, sizeof(c));
		else
			msr_filter_taps(step_c, taps, p, sharp_c, c);
		for (t = 0; t < taps; t++)
			f->words[t * MSR_FILTER_PHASES + p] =
				FIELD_PREP(MSR_SC_COEF_C, (u16)c[t]) |
				FIELD_PREP(MSR_SC_COEF_Y, (u16)y[t]);
	}
	f->step_y = step_y;
	f->step_c = step_c;
	f->sharp_y = sharp_y;
	f->sharp_c = sharp_c;
}

/*
 * One scaler: the filters for its luma and chroma steps and the sharpness,
 * the steps and phases. Sharpening needs it on, as does the fill (@on).
 */
static void msr_program_scaler(struct msr_dev *msr, struct msr_filter *f, u32 base,
			       unsigned int taps, u32 src, u32 dst, u8 ssub, u8 dsub,
			       s32 sharp_y, s32 sharp_c, bool on)
{
	u32 step_y = msr_step(src, dst), step_c = msr_step(src / ssub, dst / dsub);

	if (step_y == MSR_STEP_ONE && step_c == MSR_STEP_ONE && !sharp_y && !sharp_c && !on) {
		msr_w(msr, base + MSR_SC_ENABLE, 0);
		return;
	}
	msr_compute_filter(f, taps, step_y, step_c, sharp_y, sharp_c);
	if (msr->var->split_filters) {
		for (unsigned int i = 0; i < taps * MSR_FILTER_PHASES; i++) {
			s16 y = FIELD_GET(MSR_SC_COEF_Y, f->words[i]);
			s16 c = FIELD_GET(MSR_SC_COEF_C, f->words[i]);

			msr_w(msr, base + MSR_SC_FILTER + 4 * i, (s32)y);
			msr_w(msr, base + MSR_SC_FILTER_C + 4 * i, (s32)c);
		}
	} else {
		__iowrite32_copy(msr->regs + base + MSR_SC_FILTER, f->words,
				 taps * MSR_FILTER_PHASES);
	}
	msr_w(msr, base + MSR_SC_INIT_Y, msr_init_phase(step_y));
	msr_w(msr, base + MSR_SC_INIT_C, msr_init_phase(step_c));
	msr_w(msr, base + MSR_SC_STEP_Y, FIELD_PREP(MSR_SC_STEP, step_y));
	msr_w(msr, base + MSR_SC_STEP_C, FIELD_PREP(MSR_SC_STEP, step_c));
	msr_w(msr, base + MSR_SC_ENABLE, 1);
}

/* The fill colour, 0x00BBGGRR, in the destination's channels */
static u32 msr_border_color(const struct msr_fmt *df, const struct v4l2_pix_format_mplane *dpix,
			    u32 bg)
{
	s32 rgb[3] = {
		MSR_Q_FRAC((s32)(bg & 0xff), 255), MSR_Q_FRAC((s32)(bg >> 8 & 0xff), 255),
		MSR_Q_FRAC((s32)(bg >> 16 & 0xff), 255),
	};
	u8 kind = msr_csc_kind(df, dpix);
	s32 c[3];
	unsigned int i, j;

	if (df->kind == MSR_GREY)
		kind = MSR_CSC_YUV(MSR_CSC_REF_ENC, 1);
	if (kind == MSR_CSC_RGB) {
		memcpy(c, rgb, sizeof(c));
	} else {
		struct msr_affine a = msr_affine_matrix(msr_ycc_from_rgb[MSR_CSC_ENC(kind)]);
		struct msr_affine r = msr_affine_range(kind, df->ten, true);

		msr_affine_mul(&a, &r, &a);
		for (i = 0; i < 3; i++) {
			s64 v = (s64)a.o[i] << MSR_Q;

			for (j = 0; j < 3; j++)
				v += (s64)a.m[3 * i + j] * rgb[j];
			c[i] = DIV_S64_ROUND_CLOSEST(v, MSR_Q_ONE);
		}
	}
	/*
	 * 10 bits for a 10-bit destination, else 8, as the colour comes, widened
	 * as the block widens samples
	 */
	for (i = 0; i < 3; i++) {
		if (df->ten) {
			c[i] = clamp(DIV_ROUND_CLOSEST(c[i] * 1023, MSR_Q_ONE), 0, 1023);
			continue;
		}
		c[i] = clamp(DIV_ROUND_CLOSEST(c[i] * 255, MSR_Q_ONE), 0, 255);
		c[i] = c[i] << 2 | c[i] >> 6;
	}
	return MSR_BORDER_ENABLE | MSR_BORDER_ALPHA | FIELD_PREP(MSR_BORDER_C0, c[0]) |
	       FIELD_PREP(MSR_BORDER_C1, c[1]) | FIELD_PREP(MSR_BORDER_C2, c[2]);
}

/*
 * The passes over the destination. Without the fill, one: the picture at the
 * compose rectangle. With it, the bars above and left of the picture first,
 * each at least the block's minimum size (the picture covers any overlap),
 * then the picture in a window to the destination's right and bottom edges,
 * filling the rest.
 */
static unsigned int msr_plan(struct msr_pass *ps, const struct v4l2_rect *c,
			     const struct v4l2_pix_format_mplane *dpix, bool fill)
{
	u32 bw = dpix->width, bh = dpix->height;
	unsigned int n = 0;

	if (fill && c->top)
		ps[n++] = (struct msr_pass){ { 0, 0, bw, max_t(u32, c->top, MSR_MIN_BORDER) } };
	if (fill && c->left)
		ps[n++] = (struct msr_pass){ { 0, c->top, max_t(u32, c->left, MSR_MIN_BORDER),
					       bh - c->top } };
	ps[n] = (struct msr_pass){ *c, c->width, c->height };
	if (fill) {
		ps[n].win.width = bw - c->left;
		ps[n].win.height = bh - c->top;
	}
	return n + 1;
}

/* A pass's window and border; the rest of the frame stays as programmed */
static void msr_program_pass(struct msr_dev *msr, const struct msr_fmt *df,
			     const struct msr_pass *ps)
{
	const struct v4l2_rect *w = &ps->win;
	bool border = ps->bw < w->width || ps->bh < w->height;

	msr_w(msr, MSR_DST + MSR_PL_OFFSET_Y,
	      FIELD_PREP(MSR_PL_OFFSET_X, w->left) | FIELD_PREP(MSR_PL_OFFSET_YPOS, w->top));
	msr_w(msr, MSR_DST + MSR_PL_OFFSET_C,
	      FIELD_PREP(MSR_PL_OFFSET_X, w->left / df->hsub) |
	      FIELD_PREP(MSR_PL_OFFSET_YPOS, w->top / df->vsub));
	msr_w(msr, MSR_DST + MSR_PL_SIZE,
	      FIELD_PREP(MSR_PL_SIZE_W, w->width) | FIELD_PREP(MSR_PL_SIZE_H, w->height));
	/* the A8 has its horizontal chroma filter where these are */
	if (!msr->var->cm)
		return;
	msr_w(msr, MSR_BORDER, border ? msr->border : 0);
	msr_w(msr, MSR_BORDER_ORIGIN_Y,
	      FIELD_PREP(MSR_PL_SIZE_W, ps->bw) | FIELD_PREP(MSR_PL_SIZE_H, ps->bh));
	msr_w(msr, MSR_BORDER_ORIGIN_C,
	      FIELD_PREP(MSR_PL_SIZE_W, ps->bw / df->hsub) |
	      FIELD_PREP(MSR_PL_SIZE_H, ps->bh / df->vsub));
	/* the picture is the last pass; its histogram is the frame's */
	msr_w(msr, MSR_HIST_CTRL, ps == &msr->pass[msr->npass - 1] ? msr->hist : 0);
}

/*
 * The histogram's window, in the picture's top-left corner's coordinates:
 * the part of @win inside the picture. The window registers count from the
 * picture pass's window, which starts there.
 */
static void msr_program_hist(struct msr_dev *msr, const struct msr_fmt *df,
			     const struct v4l2_rect *compose, const struct v4l2_rect *win,
			     const u16 *edges)
{
	u32 l = clamp_t(s32, win->left, 0, compose->width);
	u32 t = clamp_t(s32, win->top, 0, compose->height);
	u32 r = clamp_t(s64, (s64)win->left + win->width, l, compose->width);
	u32 b = clamp_t(s64, (s64)win->top + win->height, t, compose->height);
	unsigned int i;

	if (!msr->hist)
		return;
	if (r - l < df->hsub || b - t < df->vsub) {
		msr->hist = 0;
		return;
	}
	msr_w(msr, MSR_HIST_OFFSET_Y,
	      FIELD_PREP(MSR_HIST_OFF_X, l) | FIELD_PREP(MSR_HIST_OFF_Y, t));
	msr_w(msr, MSR_HIST_OFFSET_C, FIELD_PREP(MSR_HIST_OFF_X, l / df->hsub) |
	      FIELD_PREP(MSR_HIST_OFF_Y, t / df->vsub));
	msr_w(msr, MSR_HIST_SIZE_Y, FIELD_PREP(MSR_HIST_SIZE_W, r - l) |
	      FIELD_PREP(MSR_HIST_SIZE_H, b - t));
	msr_w(msr, MSR_HIST_SIZE_C, FIELD_PREP(MSR_HIST_SIZE_W, (r - l) / df->hsub) |
	      FIELD_PREP(MSR_HIST_SIZE_H, (b - t) / df->vsub));
	for (i = 0; i < MSR_HIST_NEDGES; i++)
		msr_w(msr, MSR_HIST_EDGE(i), edges[i]);
}

/*
 * The bins of a finished frame, before the reset clears them. Greyscale has
 * one channel; the block's other two count nothing useful.
 */
static void msr_read_hist(struct msr_dev *msr, struct msr_ctx *ctx)
{
	unsigned int n = msr->hist == MSR_HIST_FIXED ? MSR_HIST_NBINS : MSR_HIST_NEDGES + 1;
	unsigned int nc = ctx->dst->kind == MSR_GREY ? 1 : MSR_HIST_CHANNELS;

	memset(ctx->hist, 0, sizeof(ctx->hist));
	for (unsigned int c = 0; c < nc; c++)
		__ioread32_copy(&ctx->hist[c * MSR_HIST_NBINS], msr->regs + MSR_HIST_BINS(c), n);
}

static void msr_run_frame(struct msr_ctx *ctx, const struct msr_pipe *p,
			  const struct v4l2_rect *crop, const struct v4l2_rect *compose,
			  u32 rotation, u32 alpha, const struct msr_fx *fx,
			  const struct v4l2_rect *hist_win, const u16 *hist_edges,
			  struct vb2_v4l2_buffer *src, struct vb2_v4l2_buffer *dst)
{
	struct msr_dev *msr = ctx->msr;
	const struct msr_fmt *sf = ctx->src, *df = ctx->dst;
	u32 sbpl = ctx->out_fmt.plane_fmt[0].bytesperline;
	u32 dbpl = ctx->cap_fmt.plane_fmt[0].bytesperline;
	u32 dw = compose->width, dh = compose->height;
	dma_addr_t s = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
	dma_addr_t d = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	dma_addr_t sc = s + sbpl * ctx->out_fmt.height;
	dma_addr_t dc = d + dbpl * ctx->cap_fmt.height;
	bool turned = rotation & 1;
	u32 scale_h = msr->var->scale_h;
	unsigned long flags;
	s32 sharp_c;

	u32 down = 0;

	/* the crop moves the plane addresses: left and top are even */
	s += crop->top * sbpl + crop->left * sf->cpp;
	sc += crop->top / sf->vsub * msr_pitch_c(sf, sbpl) + crop->left / sf->hsub * 2 * sf->cpp;

	msr_program_surface(msr, MSR_SRC, sf, sbpl, s, sc, crop->width, crop->height);
	msr_program_surface(msr, MSR_DST, df, dbpl, d, dc, dw, dh);
	msr_w(msr, MSR_ROTATION, rotation);
	msr_program_cm(msr, p);
	msr_program_csc(msr, p, fx);
	if (df->hsub > p->dhsub)
		down |= MSR_CHROMA_DOWN_H;
	if (df->vsub > p->dvsub)
		down |= MSR_CHROMA_DOWN_V;
	msr_w(msr, MSR_CHROMA_DOWN, down);
	msr_w(msr, MSR_DITHER_CTRL, 0);
	if (msr->var->alpha)
		msr_w(msr, MSR_ALPHA, alpha);
	msr_w(msr, MSR_DMA_CFG, rotation ? msr->var->dma_cfg_rot : msr->var->dma_cfg);
	/* RGB runs its channels through both paths: sharpen them all */
	sharp_c = sf->kind == MSR_RGB ? fx->sharpness : 0;
	if (turned) {
		msr_program_scaler(msr, &ctx->filter[0], MSR_SCALE_V, MSR_TAPS_V, crop->width, dh,
				   p->shsub, p->dvsub, fx->sharpness, sharp_c, false);
		msr_program_scaler(msr, &ctx->filter[1], scale_h, MSR_TAPS_H, crop->height, dw,
				   p->svsub, p->dhsub, fx->sharpness, sharp_c, msr->border);
	} else {
		msr_program_scaler(msr, &ctx->filter[0], MSR_SCALE_V, MSR_TAPS_V, crop->height, dh,
				   p->svsub, p->dvsub, fx->sharpness, sharp_c, false);
		msr_program_scaler(msr, &ctx->filter[1], scale_h, MSR_TAPS_H, crop->width, dw,
				   p->shsub, p->dhsub, fx->sharpness, sharp_c, msr->border);
	}
	msr_program_hist(msr, df, compose, hist_win, hist_edges);
	msr_program_pass(msr, df, &msr->pass[0]);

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
	struct v4l2_rect crop, compose, hist_win;
	u16 hist_edges[MSR_HIST_NEDGES];
	struct msr_orient o;
	struct msr_pipe p;
	struct msr_fx fx;
	unsigned long flags;
	u32 rotation, alpha, bg, hist_mode;
	bool fill;

	spin_lock_irqsave(&msr->hw_lock, flags);
	crop = ctx->crop;
	compose = ctx->compose;
	rotation = ctx->rotation;
	alpha = ctx->alpha;
	fx = ctx->fx;
	fill = ctx->fill;
	bg = ctx->bg;
	hist_mode = ctx->hist_mode;
	hist_win = ctx->hist_win;
	memcpy(hist_edges, ctx->hist_edges, sizeof(hist_edges));
	/* only one job runs: the block's copy is the frame's */
	if (fx.curve)
		memcpy(msr->regamma, ctx->regamma, sizeof(msr->regamma));
	spin_unlock_irqrestore(&msr->hw_lock, flags);
	p = msr_ctx_pipe(ctx, &fx);
	fill = fill && msr_can_fill(msr, ctx->dst) && !msr_full(&compose, &ctx->cap_fmt);

	/* a format or crop set while the other queue streamed can be out of range */
	o = msr_orient(compose.width, compose.height, &p, rotation & 1);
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
	msr->npass = msr_plan(msr->pass, &compose, &ctx->cap_fmt, fill);
	msr->ipass = 0;
	msr->border = fill ? msr_border_color(ctx->dst, &ctx->cap_fmt, bg) : 0;
	msr->hist = hist_mode == V4L2_APPLE_MSR_HISTOGRAM_64_BINS ? MSR_HIST_FIXED :
		    hist_mode == V4L2_APPLE_MSR_HISTOGRAM_9_BINS ? MSR_HIST_EDGES : 0;
	msr_reset(msr);
	msr_run_frame(ctx, &p, &crop, &compose, rotation, alpha, &fx, &hist_win, hist_edges,
		      src, dst);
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
	ok = (st & MSR_IRQ_DONE) && !(st & MSR_IRQ_ERRORS);
	if (st) {
		msr_w(msr, MSR_IRQ_STATUS, st);
		if (ok && msr->ipass + 1 < msr->npass) {
			/* the next pass: only the window changes */
			msr_program_pass(msr, ctx->dst, &msr->pass[++msr->ipass]);
			msr_w(msr, MSR_UPDATE_MASK, MSR_UPDATE_ALL);
			msr->started = ktime_get();
			writel(1, msr->regs + MSR_START);
			spin_unlock(&msr->hw_lock);
			return IRQ_HANDLED;
		}
		if (ok && msr->hist)
			msr_read_hist(msr, ctx);
		msr_w(msr, MSR_IRQ_EN, 0);
		msr->cur = NULL;
	}
	spin_unlock(&msr->hw_lock);
	if (!st)
		return IRQ_NONE;
	cancel_delayed_work(&msr->watchdog);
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

		if (!msr_has_fmt(ctx->msr, fmt))
			continue;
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
	if (fs->index || !msr_find_fmt(file_to_ctx(file)->msr, fs->pixel_format))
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
	const struct msr_fmt *fmt = msr_find_fmt(ctx->msr, pix->pixelformat);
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
	p = msr_pipe(ctx->src, &ctx->out_fmt, fmt, pix, &ctx->fx);
	msr_out_range(ctx, &p, &wmin, &wmax, &hmin, &hmax);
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

			fmt = msr_try(ctx, &cf);
			msr_set_cap_fmt(ctx, &cf.fmt.pix_mp, fmt);
		} else {
			msr_cap_colorimetry(&ctx->cap_fmt, ctx->dst, &ctx->out_fmt, ctx->src);
		}
	} else {
		msr_set_cap_fmt(ctx, &f->fmt.pix_mp, fmt);
	}
	return 0;
}

static int msr_g_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct msr_ctx *ctx = file_to_ctx(file);

	if (s->type == V4L2_BUF_TYPE_VIDEO_CAPTURE) {
		switch (s->target) {
		case V4L2_SEL_TGT_COMPOSE:
			s->r = ctx->compose;
			return 0;
		case V4L2_SEL_TGT_COMPOSE_PADDED:
			/* what a frame writes */
			if (!ctx->fill || !msr_can_fill(ctx->msr, ctx->dst)) {
				s->r = ctx->compose;
				return 0;
			}
			fallthrough;
		case V4L2_SEL_TGT_COMPOSE_DEFAULT:
		case V4L2_SEL_TGT_COMPOSE_BOUNDS:
			s->r = (struct v4l2_rect){ 0, 0, ctx->cap_fmt.width, ctx->cap_fmt.height };
			return 0;
		default:
			return -EINVAL;
		}
	}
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

/* The crop and the compose rectangle can change while streaming; the next frame takes them */
static int msr_s_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct msr_ctx *ctx = file_to_ctx(file);
	unsigned long flags;

	if (s->type == V4L2_BUF_TYPE_VIDEO_CAPTURE && s->target == V4L2_SEL_TGT_COMPOSE) {
		msr_adjust_compose(ctx, &s->r);
		spin_lock_irqsave(&ctx->msr->hw_lock, flags);
		ctx->compose = s->r;
		spin_unlock_irqrestore(&ctx->msr->hw_lock, flags);
		return 0;
	}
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

/*
 * New effects that switch the converter on or off change the scalers' chroma
 * rates: the destination follows if it can, or the change waits. @regamma,
 * if not NULL, is the curve's new table.
 */
static int msr_set_fx(struct msr_ctx *ctx, const struct msr_fx *fx, const u32 *regamma)
{
	struct msr_pipe p = msr_ctx_pipe(ctx, fx);
	struct msr_orient o = msr_orient(ctx->compose.width, ctx->compose.height, &p, ctx->turned);
	unsigned long flags;
	bool fits;

	fits = msr_scale_ok(ctx->crop.width, o.w, p.shsub, o.hsub) &&
	       msr_scale_ok(ctx->crop.height, o.h, p.svsub, o.vsub);
	if (!fits && vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;
	spin_lock_irqsave(&ctx->msr->hw_lock, flags);
	ctx->fx = *fx;
	if (regamma)
		memcpy(ctx->regamma, regamma, sizeof(ctx->regamma));
	spin_unlock_irqrestore(&ctx->msr->hw_lock, flags);
	if (!fits) {
		struct v4l2_format cf = {
			.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
			.fmt.pix_mp = ctx->cap_fmt,
		};

		msr_set_cap_fmt(ctx, &cf.fmt.pix_mp, msr_try(ctx, &cf));
	}
	return 0;
}

static int msr_set_rotation(struct msr_ctx *ctx, struct v4l2_ctrl *ctrl)
{
	int degrees = ctrl->id == V4L2_CID_ROTATE ? ctrl->val : ctx->rotate->cur.val;
	bool hflip = ctrl->id == V4L2_CID_HFLIP ? ctrl->val : ctx->hflip->cur.val;
	bool vflip = ctrl->id == V4L2_CID_VFLIP ? ctrl->val : ctx->vflip->cur.val;
	bool turned = degrees == 90 || degrees == 270;
	unsigned long flags;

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
		msr_set_cap_fmt(ctx, &cf.fmt.pix_mp, msr_try(ctx, &cf));
	}
	spin_lock_irqsave(&ctx->msr->hw_lock, flags);
	ctx->rotation = msr_rotation(degrees, hflip, vflip);
	spin_unlock_irqrestore(&ctx->msr->hw_lock, flags);
	return 0;
}

static int msr_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct msr_ctx *ctx = container_of(ctrl->handler, struct msr_ctx, hdl);
	struct msr_fx fx = ctx->fx;
	unsigned long flags;
	bool curve = false;
	const u16 *tone;
	s32 gamma;

	switch (ctrl->id) {
	case V4L2_CID_ROTATE:
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		return msr_set_rotation(ctx, ctrl);
	case V4L2_CID_ALPHA_COMPONENT:
		spin_lock_irqsave(&ctx->msr->hw_lock, flags);
		/* 8 bits to 10, as the block widens samples */
		ctx->alpha = FIELD_PREP(MSR_ALPHA_VAL, ctrl->val << 2 | ctrl->val >> 6);
		spin_unlock_irqrestore(&ctx->msr->hw_lock, flags);
		return 0;
	case V4L2_CID_BRIGHTNESS:
		fx.brightness = ctrl->val;
		break;
	case V4L2_CID_CONTRAST:
		fx.contrast = ctrl->val;
		break;
	case V4L2_CID_SATURATION:
		fx.saturation = ctrl->val;
		break;
	case V4L2_CID_HUE:
		fx.hue = ctrl->val;
		break;
	case V4L2_CID_COLORFX:
		fx.colorfx = ctrl->val;
		curve = true;
		break;
	case V4L2_CID_GAMMA:
	case V4L2_CID_APPLE_MSR_TONE_CURVE:
		curve = true;
		break;
	case V4L2_CID_COLORFX_CBCR:
		fx.cbcr = ctrl->val;
		break;
	case V4L2_CID_SHARPNESS:
		fx.sharpness = ctrl->val;
		break;
	case V4L2_CID_BG_COLOR:
	case V4L2_CID_APPLE_MSR_FILL:
	case V4L2_CID_APPLE_MSR_HISTOGRAM_MODE:
	case V4L2_CID_APPLE_MSR_HISTOGRAM_EDGES:
	case V4L2_CID_APPLE_MSR_HISTOGRAM_WINDOW:
		spin_lock_irqsave(&ctx->msr->hw_lock, flags);
		if (ctrl->id == V4L2_CID_BG_COLOR)
			ctx->bg = ctrl->val;
		else if (ctrl->id == V4L2_CID_APPLE_MSR_FILL)
			ctx->fill = ctrl->val;
		else if (ctrl->id == V4L2_CID_APPLE_MSR_HISTOGRAM_MODE)
			ctx->hist_mode = ctrl->val;
		else if (ctrl->id == V4L2_CID_APPLE_MSR_HISTOGRAM_EDGES)
			memcpy(ctx->hist_edges, ctrl->p_new.p_u16, sizeof(ctx->hist_edges));
		else
			ctx->hist_win = *ctrl->p_new.p_rect;
		spin_unlock_irqrestore(&ctx->msr->hw_lock, flags);
		return 0;
	default:
		return -EINVAL;
	}
	if (!curve || !ctx->msr->var->cm)
		return msr_set_fx(ctx, &fx, NULL);
	gamma = ctrl->id == V4L2_CID_GAMMA ? ctrl->val : ctx->gamma->cur.val;
	tone = ctrl->id == V4L2_CID_APPLE_MSR_TONE_CURVE ? ctrl->p_new.p_u16 :
	       ctx->tone->p_cur.p_u16;
	fx.curve = msr_cm_curve(ctx->curve, gamma, fx.colorfx == V4L2_COLORFX_SOLARIZATION, tone);
	return msr_set_fx(ctx, &fx, ctx->curve);
}

static int msr_g_volatile_ctrl(struct v4l2_ctrl *ctrl)
{
	struct msr_ctx *ctx = container_of(ctrl->handler, struct msr_ctx, hdl);
	unsigned long flags;

	if (ctrl->id != V4L2_CID_APPLE_MSR_HISTOGRAM)
		return -EINVAL;
	spin_lock_irqsave(&ctx->msr->hw_lock, flags);
	memcpy(ctrl->p_new.p_u32, ctx->hist, sizeof(ctx->hist));
	spin_unlock_irqrestore(&ctx->msr->hw_lock, flags);
	return 0;
}

static const struct v4l2_ctrl_ops msr_ctrl_ops = {
	.s_ctrl = msr_s_ctrl,
	.g_volatile_ctrl = msr_g_volatile_ctrl,
};

static const struct v4l2_ctrl_config msr_ctrl_fill = {
	.ops = &msr_ctrl_ops,
	.id = V4L2_CID_APPLE_MSR_FILL,
	.name = "Fill Outside Compose",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.max = 1,
	.step = 1,
};

/* The default tone curve is the identity */
static void msr_tone_init(const struct v4l2_ctrl *ctrl, u32 from_idx, union v4l2_ctrl_ptr ptr)
{
	for (u32 i = from_idx; i < ctrl->elems; i++)
		ptr.p_u16[i] = i;
}

static const struct v4l2_ctrl_type_ops msr_tone_type_ops = {
	.equal = v4l2_ctrl_type_op_equal,
	.init = msr_tone_init,
	.log = v4l2_ctrl_type_op_log,
	.validate = v4l2_ctrl_type_op_validate,
};

static const struct v4l2_ctrl_config msr_ctrl_tone = {
	.ops = &msr_ctrl_ops,
	.type_ops = &msr_tone_type_ops,
	.id = V4L2_CID_APPLE_MSR_TONE_CURVE,
	.name = "Tone Curve",
	.type = V4L2_CTRL_TYPE_U16,
	.max = MSR_CM_REGAMMA_MAX,
	.step = 1,
	.dims = { MSR_CM_REGAMMA_MAX + 1 },
};

static const char * const msr_hist_modes[] = { "Off", "64 Bins", "9 Bins", NULL };

static const struct v4l2_ctrl_config msr_ctrl_hist_mode = {
	.ops = &msr_ctrl_ops,
	.id = V4L2_CID_APPLE_MSR_HISTOGRAM_MODE,
	.name = "Histogram Mode",
	.type = V4L2_CTRL_TYPE_MENU,
	.max = V4L2_APPLE_MSR_HISTOGRAM_9_BINS,
	.qmenu = msr_hist_modes,
};

/* The default edges split the 10-bit values into 9 nearly equal bins */
static u16 msr_hist_edge(u32 i)
{
	return (i + 1) * 1024 / (MSR_HIST_NEDGES + 1) - 1;
}

static void msr_hist_edges_init(const struct v4l2_ctrl *ctrl, u32 from_idx,
				union v4l2_ctrl_ptr ptr)
{
	for (u32 i = from_idx; i < ctrl->elems; i++)
		ptr.p_u16[i] = msr_hist_edge(i);
}

static const struct v4l2_ctrl_type_ops msr_hist_edges_type_ops = {
	.equal = v4l2_ctrl_type_op_equal,
	.init = msr_hist_edges_init,
	.log = v4l2_ctrl_type_op_log,
	.validate = v4l2_ctrl_type_op_validate,
};

static const struct v4l2_ctrl_config msr_ctrl_hist_edges = {
	.ops = &msr_ctrl_ops,
	.type_ops = &msr_hist_edges_type_ops,
	.id = V4L2_CID_APPLE_MSR_HISTOGRAM_EDGES,
	.name = "Histogram Bin Edges",
	.type = V4L2_CTRL_TYPE_U16,
	.max = 1023,
	.step = 1,
	.dims = { MSR_HIST_NEDGES },
};

static const struct v4l2_rect msr_hist_win_def = { 0, 0, MSR_MAX_SIZE, MSR_MAX_SIZE };

static const struct v4l2_ctrl_config msr_ctrl_hist_window = {
	.ops = &msr_ctrl_ops,
	.id = V4L2_CID_APPLE_MSR_HISTOGRAM_WINDOW,
	.name = "Histogram Window",
	.type = V4L2_CTRL_TYPE_RECT,
	.p_def.p_const = &msr_hist_win_def,
};

static const struct v4l2_ctrl_config msr_ctrl_hist = {
	.ops = &msr_ctrl_ops,
	.id = V4L2_CID_APPLE_MSR_HISTOGRAM,
	.name = "Histogram",
	.type = V4L2_CTRL_TYPE_U32,
	.flags = V4L2_CTRL_FLAG_READ_ONLY | V4L2_CTRL_FLAG_VOLATILE,
	.max = U32_MAX,
	.step = 1,
	.dims = { MSR_HIST_CHANNELS, MSR_HIST_NBINS },
};

static int msr_ctrls_init(struct msr_ctx *ctx)
{
	struct v4l2_ctrl_handler *hdl = &ctx->hdl;
	bool cm = ctx->msr->var->cm;

	u64 fx_skip = ~0ULL;

	for (unsigned int i = 0; i < ARRAY_SIZE(msr_colorfx); i++)
		fx_skip &= ~BIT_ULL(msr_colorfx[i].id);
	/* a curve, in the colour manager */
	if (!cm)
		fx_skip |= BIT_ULL(V4L2_COLORFX_SOLARIZATION);
	v4l2_ctrl_handler_init(hdl, 19);
	ctx->rotate = v4l2_ctrl_new_std(hdl, &msr_ctrl_ops, V4L2_CID_ROTATE, 0, 270, 90, 0);
	ctx->hflip = v4l2_ctrl_new_std(hdl, &msr_ctrl_ops, V4L2_CID_HFLIP, 0, 1, 1, 0);
	ctx->vflip = v4l2_ctrl_new_std(hdl, &msr_ctrl_ops, V4L2_CID_VFLIP, 0, 1, 1, 0);
	/* the alpha of a destination with alpha, from a source without */
	if (ctx->msr->var->alpha)
		v4l2_ctrl_new_std(hdl, &msr_ctrl_ops, V4L2_CID_ALPHA_COMPONENT, 0, 255, 1, 255);
	/* the converter's matrix: adjustments and effects, on YCbCr and RGB */
	v4l2_ctrl_new_std(hdl, &msr_ctrl_ops, V4L2_CID_BRIGHTNESS, -128, 127, 1, 0);
	v4l2_ctrl_new_std(hdl, &msr_ctrl_ops, V4L2_CID_CONTRAST, 0, 255, 1, 128);
	v4l2_ctrl_new_std(hdl, &msr_ctrl_ops, V4L2_CID_SATURATION, 0, 255, 1, 128);
	v4l2_ctrl_new_std(hdl, &msr_ctrl_ops, V4L2_CID_HUE, -180, 180, 1, 0);
	ctx->colorfx = v4l2_ctrl_new_std_menu(hdl, &msr_ctrl_ops, V4L2_CID_COLORFX,
					      V4L2_COLORFX_SET_CBCR, fx_skip, V4L2_COLORFX_NONE);
	v4l2_ctrl_new_std(hdl, &msr_ctrl_ops, V4L2_CID_COLORFX_CBCR, 0, 0xffff, 1, 0x8080);
	/* the colour manager's curve, on RGB: output = input ^ (100 / gamma) */
	if (cm) {
		ctx->gamma = v4l2_ctrl_new_std(hdl, &msr_ctrl_ops, V4L2_CID_GAMMA, 10, 1000, 1,
					       100);
		ctx->tone = v4l2_ctrl_new_custom(hdl, &msr_ctrl_tone, NULL);
	}
	/* the scalers' filters: sharpen, or blur below 0 */
	v4l2_ctrl_new_std(hdl, &msr_ctrl_ops, V4L2_CID_SHARPNESS, -100, 100, 1, 0);
	/* letterboxing: the destination outside the compose rectangle */
	if (cm) {
		v4l2_ctrl_new_custom(hdl, &msr_ctrl_fill, NULL);
		v4l2_ctrl_new_std(hdl, &msr_ctrl_ops, V4L2_CID_BG_COLOR, 0, 0xffffff, 1, 0);
		/* the destination's histogram */
		v4l2_ctrl_new_custom(hdl, &msr_ctrl_hist_mode, NULL);
		v4l2_ctrl_new_custom(hdl, &msr_ctrl_hist_edges, NULL);
		v4l2_ctrl_new_custom(hdl, &msr_ctrl_hist_window, NULL);
		v4l2_ctrl_new_custom(hdl, &msr_ctrl_hist, NULL);
	}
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
	ctx->compose = ctx->crop;
	ctx->alpha = FIELD_MAX(MSR_ALPHA_VAL);
	ctx->fx = MSR_FX_DEFAULT;
	ctx->hist_win = msr_hist_win_def;
	for (unsigned int i = 0; i < MSR_HIST_NEDGES; i++)
		ctx->hist_edges[i] = msr_hist_edge(i);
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
	msr->var = device_get_match_data(dev);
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
	msr_cm_degamma(msr->degamma);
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
	{ .compatible = "apple,t7000-scaler", .data = &msr_t7000 },
	{ .compatible = "apple,s8000-scaler", .data = &msr_s8000 },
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
