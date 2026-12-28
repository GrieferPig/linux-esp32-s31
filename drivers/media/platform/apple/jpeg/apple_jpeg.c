// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple T8010 (A10) JPEG codec: a V4L2 mem2mem JPEG decoder and encoder.
 *
 * The A10 has two identical JPEG cores (iOS: AppleJPEGDriver, "jpeg,t8010",
 * hw-type "a0103"), each behind a DART of its own, both under the PMGR's
 * "jpg" power state. They are the block m1n1's proxyclient documents for the
 * M1 (experiments/jpeg_doc.md): the core parses DQT, DHT, SOF, DRI and SOS
 * of a baseline JPEG itself and writes a whole JPEG when encoding, with the
 * standard Huffman tables and the quantisation tables the driver loads. The
 * driver only parses SOF, for the size and the subsampling.
 *
 * Each core registers a decoder and an encoder video device, which share the
 * core's job queue. A job: the core powered, a soft reset, the registers of
 * the job, a start; one interrupt ends it (its timeout register guarantees
 * that), and a soft reset follows, as iOS does after every job.
 *
 * The core reads past buffer ends (iOS pads every DART mapping by 512 KiB;
 * the encoder reads whole MCU rows below the picture), so the raw buffers
 * this driver allocates have a 16-row margin and a page more.
 */
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-jpeg.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#define AJPEG_NAME		"apple-jpeg"

#define R_KICK			0x000
#define R_04			0x004
#define R_MODE			0x008
#define R_0C			0x00c
#define R_IRQ_ENABLE		0x020
#define R_STATUS		0x024
#define R_CODEC			0x028
#define R_2C			0x02c	/* 1 encode, 0 decode */
#define R_30			0x030
#define R_34			0x034
#define R_38			0x038
#define R_HALVE_H		0x03c
#define R_HALVE_V		0x044
#define R_DOUBLE_H		0x04c
#define R_QUAD_H		0x050
#define R_DOUBLE_V		0x054
#define R_PX_PLANE1		0x058
#define R_PX_TILES_W		0x05c
#define R_PX_TILES_H		0x060
#define R_PX_P0_W		0x064
#define R_PX_P0_H		0x068
#define R_PX_P0_TILE_H		0x06c
#define R_PX_P0_TILE_V		0x070
#define R_PX_P0_STRIDE		0x074
#define R_PX_P1_W		0x078
#define R_PX_P1_H		0x07c
#define R_PX_P1_TILE_H		0x080
#define R_PX_P1_TILE_V		0x084
#define R_PX_P1_STRIDE		0x088
#define R_IN0			0x08c
#define R_IN1			0x090
#define R_94			0x094
#define R_98			0x098
#define R_IN_END		0x09c
#define R_OUT0			0x0a0
#define R_OUT1			0x0a4
#define R_OUT_END		0x0a8
#define R_MATRIX		0x0ac	/* 11 words */
#define R_DITHER		0x0d8	/* 10 words */
#define R_ENC_PIXFMT		0x100
#define R_ENC_POS0		0x104
#define R_ENC_POS1		0x108
#define R_ENC_POS2		0x10c
#define R_ENC_POS3		0x110
#define R_ENC_CSC		0x114
#define R_118			0x118
#define R_11C			0x11c
#define R_DEC_MB_W		0x130
#define R_DEC_MB_H		0x134
#define R_DEC_EDGE_R		0x138
#define R_DEC_EDGE_B		0x13c
#define R_DEC_EDGE_RC		0x140
#define R_DEC_EDGE_BC		0x144
#define R_SCALE			0x148
#define R_DEC_PIXFMT		0x14c
#define R_YUV422_ORDER		0x150
#define R_RGBA_ORDER		0x154
#define R_RGBA_ALPHA		0x158
#define R_PLANAR_HALVING	0x15c
#define R_160			0x160
#define R_TIMEOUT		0x184
#define R_HWREV			0x188
#define R_19C			0x19c
#define R_RST_LOG		0x1a0
#define R_ENC_W			0x20c
#define R_ENC_H			0x210
#define R_IO_FLAGS		0x1000
#define R_GO			0x1004
#define R_QTBL_SEL		0x100c
#define R_HUFF_SEL		0x1010
#define R_RST_INTERVAL		0x1014
#define R_JPEG_H		0x1018
#define R_JPEG_W		0x101c
#define R_COMPRESSED_BYTES	0x1020
#define R_OUT_FLAGS		0x1024
#define R_1028			0x1028
#define R_BITSTREAM		0x102c
#define R_CORRUPTION		0x1030
#define R_QTBL(n)		(0x1100 + 0x40 * (n))

#define ST_DONE			BIT(0)
#define ST_TIMEOUT		BIT(1)
#define ST_RD_OVF		BIT(2)
#define ST_WR_OVF		BIT(3)
#define ST_CODEC_OVF		BIT(4)
#define ST_ERR5			BIT(5)
#define ST_AXI			BIT(6)
#define ST_BITSTREAM		BIT(7)

/* CODEC register values (the JPEG's subsampling) */
enum { C444, C422, C411, C420, C400, NCODEC };
/* image format codes of the pixel side */
enum { F_NV24, F_NV16, F_NV12, F_422P, F_10B, F_8888, F_565 };

struct ajpeg_fmt {
	u32 fourcc;
	u8 hw;		/* image format code */
	u8 sub;		/* component order sub-mode */
};

static const struct ajpeg_fmt ajpeg_raw_fmts[] = {
	{ V4L2_PIX_FMT_NV12, F_NV12, 0 },
	{ V4L2_PIX_FMT_NV16, F_NV16, 0 },
	{ V4L2_PIX_FMT_NV24, F_NV24, 0 },
	{ V4L2_PIX_FMT_YUYV, F_422P, 1 },
	{ V4L2_PIX_FMT_UYVY, F_422P, 0 },
	{ V4L2_PIX_FMT_ABGR32, F_8888, 0 },	/* memory B, G, R, A */
	{ V4L2_PIX_FMT_RGBA32, F_8888, 1 },	/* memory R, G, B, A */
	{ V4L2_PIX_FMT_RGB565, F_565, 0 },
};

/* decode, per JPEG subsampling and output format: tile sizes and chroma flags */
#define FL_H	BIT(0)
#define FL_V	BIT(1)
#define FL_2H	BIT(2)
#define FL_4H	BIT(3)
#define FL_2V	BIT(4)
struct ajpeg_dec_tile {
	u8 ok, div, p0h, p0v, p1h, p1v, flags;
};

static const struct ajpeg_dec_tile ajpeg_dec_tiles[NCODEC][7] = {
	[C444] = {
		[F_NV24] = { 1, 8, 1, 8, 2, 8, 0 },
		[F_NV16] = { 1, 16, 2, 8, 2, 8, FL_H },
		[F_NV12] = { 1, 16, 2, 8, 2, 4, FL_H | FL_V },
		[F_422P] = { 1, 16, 4, 8, 1, 1, FL_H },
		[F_8888] = { 1, 8, 4, 8, 1, 1, 0 },
		[F_565] = { 1, 8, 2, 8, 1, 1, 0 },
	},
	[C422] = {
		[F_NV16] = { 1, 16, 2, 8, 2, 8, 0 },
		[F_NV12] = { 1, 16, 2, 8, 2, 4, FL_V },
		[F_422P] = { 1, 16, 4, 8, 1, 1, 0 },
		[F_8888] = { 1, 16, 8, 8, 1, 1, FL_2H },
		[F_565] = { 1, 16, 4, 8, 1, 1, FL_2H },
	},
	[C411] = {
		[F_NV16] = { 1, 32, 4, 8, 4, 8, FL_2H },
		[F_NV12] = { 1, 32, 4, 8, 4, 4, FL_2H | FL_V },
		[F_422P] = { 1, 32, 8, 8, 0, 0, FL_2H },
		[F_8888] = { 1, 32, 16, 8, 0, 0, FL_4H },
		[F_565] = { 1, 32, 8, 8, 0, 0, FL_4H },
	},
	[C420] = {
		[F_NV16] = { 1, 16, 2, 16, 2, 16, FL_2V },
		[F_NV12] = { 1, 16, 2, 16, 2, 8, 0 },
		[F_422P] = { 1, 16, 4, 16, 0, 0, FL_2V },
		[F_8888] = { 1, 16, 8, 16, 0, 0, FL_2H | FL_2V },
		[F_565] = { 1, 16, 4, 16, 0, 0, FL_2H | FL_2V },
	},
	[C400] = {
		[F_NV24] = { 1, 8, 1, 8, 2, 8, 0 },
		[F_NV16] = { 1, 16, 2, 8, 2, 8, FL_H },
		[F_NV12] = { 1, 16, 2, 8, 2, 4, 0 },
		[F_422P] = { 1, 16, 4, 8, 1, 1, 0 },
		[F_8888] = { 1, 8, 4, 8, 1, 1, 0 },
		[F_565] = { 1, 8, 2, 8, 1, 1, 0 },
	},
};

/* encode, per subsampling and source format: tile sizes (p1 0 = left at 1) */
struct ajpeg_enc_tile {
	u8 ok, p0h, p0v, p1h, p1v;
};

static const struct ajpeg_enc_tile ajpeg_enc_tiles[NCODEC][7] = {
	[C444] = {
		[F_NV24] = { 1, 1, 8, 2, 8 },
		[F_565] = { 1, 2, 8, 0, 0 },
		[F_8888] = { 1, 4, 8, 0, 0 },
	},
	[C422] = {
		[F_NV24] = { 1, 2, 8, 4, 8 },
		[F_NV16] = { 1, 2, 8, 2, 8 },
		[F_422P] = { 1, 4, 8, 0, 0 },
		[F_565] = { 1, 4, 8, 0, 0 },
		[F_8888] = { 1, 8, 8, 0, 0 },
	},
	[C420] = {
		[F_NV24] = { 1, 2, 16, 4, 16 },
		[F_NV16] = { 1, 2, 16, 2, 16 },
		[F_NV12] = { 1, 2, 16, 2, 8 },
		[F_422P] = { 1, 4, 16, 0, 0 },
		[F_565] = { 1, 4, 16, 0, 0 },
		[F_8888] = { 1, 8, 16, 0, 0 },
	},
	[C400] = {
		[F_NV24] = { 1, 1, 8, 0, 0 },
		[F_NV16] = { 1, 1, 8, 0, 0 },
		[F_NV12] = { 1, 1, 8, 0, 0 },
		[F_422P] = { 1, 2, 8, 0, 0 },
		[F_565] = { 1, 2, 8, 0, 0 },
		[F_8888] = { 1, 4, 8, 0, 0 },
	},
};

static const u8 ajpeg_mcu_w[NCODEC] = { 8, 16, 32, 16, 8 };
static const u8 ajpeg_mcu_h[NCODEC] = { 8, 8, 8, 16, 8 };
static const u8 ajpeg_enc_94[NCODEC] = { 0xc, 8, 0, 3, 0xb };
static const u8 ajpeg_enc_98[NCODEC] = { 2, 2, 0, 1, 2 };
static const u8 ajpeg_enc_io[NCODEC] = { 0, 1, 6, 2, 3 };

/* JFIF full-range BT.601, 8.8 fixed point: decode YCbCr to RGB, encode RGB to YCbCr */
static const s32 ajpeg_dec_matrix[11] = { 256, 0, 359, 256, -88, -183, 256, 454, 0, 0, -128 };
static const s32 ajpeg_enc_matrix[11] = { 77, 150, 29, -43, -85, 128, 128, -107, -21, 0, 128 };
static const u32 ajpeg_dither[10] = { 0x20, 0x40, 0x60, 0x80, 0xa0, 0xc0, 0xe0, 0x50, 0xa0, 0xf0 };

/* ITU-T T.81 Annex K tables, natural order */
static const u8 ajpeg_qt_luma[64] = {
	16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55,
	14, 13, 16, 24, 40, 57, 69, 56, 14, 17, 22, 29, 51, 87, 80, 62,
	18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64, 81, 104, 113, 92,
	49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99,
};

static const u8 ajpeg_qt_chroma[64] = {
	17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99,
	24, 26, 56, 99, 99, 99, 99, 99, 47, 66, 99, 99, 99, 99, 99, 99,
	99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
	99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
};

struct ajpeg_dev;

struct ajpeg_ctx {
	struct v4l2_fh fh;
	struct ajpeg_dev *dev;
	bool enc;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *quality, *subsampling, *restart;
	struct v4l2_pix_format_mplane out_fmt;	/* OUTPUT: JPEG (dec) or raw (enc) */
	struct v4l2_pix_format_mplane cap_fmt;	/* CAPTURE: raw (dec) or JPEG (enc) */
	const struct ajpeg_fmt *raw;
	bool hdr_seen;
	u8 codec;			/* decoder: the stream's subsampling (NCODEC: none yet) */
	bool drain_held;		/* a STOP drain, held over a resolution change */
};

/* a decoder OUTPUT buffer's frame header, parsed when queued */
struct ajpeg_buf {
	struct v4l2_m2m_buffer m2m;
	bool parsed;
	u16 width, height;
	u8 codec;
};

struct ajpeg_dev {
	struct device *dev;
	void __iomem *regs;
	int irq;
	u32 hwrev;
	struct v4l2_device v4l2_dev;
	struct v4l2_m2m_dev *m2m;
	struct video_device vdev_dec, vdev_enc;
	struct mutex lock;		/* both nodes' ioctls and vb2 queues */
	struct ajpeg_ctx *cur;		/* the running job's */
	u32 st, bs, r0c, corrupt, bytes;	/* the interrupt's readings */
	bool armed;			/* a job was kicked and has not interrupted yet */
	struct delayed_work watchdog;
};

static inline void ajpeg_w(struct ajpeg_dev *j, u32 reg, u32 val)
{
	writel_relaxed(val, j->regs + reg);
}

static inline u32 ajpeg_r(struct ajpeg_dev *j, u32 reg)
{
	return readl_relaxed(j->regs + reg);
}

static struct ajpeg_ctx *fh_to_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct ajpeg_ctx, fh);
}

static struct ajpeg_ctx *file_to_ctx(struct file *file)
{
	return fh_to_ctx(file->private_data);
}

/* whether the core decodes a JPEG of this subsampling to this format (any, before a JPEG) */
static bool ajpeg_dec_ok(u8 codec, const struct ajpeg_fmt *f)
{
	return codec >= NCODEC || ajpeg_dec_tiles[codec][f->hw].ok;
}

static const struct ajpeg_fmt *ajpeg_find_raw(u32 fourcc)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(ajpeg_raw_fmts); i++)
		if (ajpeg_raw_fmts[i].fourcc == fourcc)
			return &ajpeg_raw_fmts[i];
	return NULL;
}

/* ---- hardware ---- */

/* every register a job may have set, to what iOS (and m1n1's jpeg.py) start from */
static void ajpeg_defaults(struct ajpeg_dev *j)
{
	u32 r;

	for (r = 0x000; r <= 0x004; r += 4)
		ajpeg_w(j, r, 0);
	ajpeg_w(j, R_CODEC, 0);
	ajpeg_w(j, R_2C, 0);
	ajpeg_w(j, R_30, 0);
	ajpeg_w(j, R_34, 1);
	ajpeg_w(j, R_38, 1);
	for (r = 0x03c; r <= 0x054; r += 4)
		ajpeg_w(j, r, 0);
	ajpeg_w(j, R_PLANAR_HALVING, 0);
	ajpeg_w(j, R_PX_PLANE1, 0);
	for (r = 0x05c; r <= 0x088; r += 4)
		ajpeg_w(j, r, 1);
	ajpeg_w(j, R_IN0, 0);
	ajpeg_w(j, R_IN1, 0);
	ajpeg_w(j, R_94, 1);
	ajpeg_w(j, R_98, 1);
	ajpeg_w(j, R_IN_END, 0xffffffff);
	ajpeg_w(j, R_OUT0, 0);
	ajpeg_w(j, R_OUT1, 0);
	ajpeg_w(j, R_OUT_END, 0xffffffff);
	for (r = 0x0ac; r <= 0x0d4; r += 4)
		ajpeg_w(j, r, 0);
	for (r = 0x0d8; r <= 0x0fc; r += 4)
		ajpeg_w(j, r, 0xff);
	for (r = 0x100; r <= 0x134; r += 4)
		ajpeg_w(j, r, 0);
	for (r = 0x148; r <= 0x158; r += 4)
		ajpeg_w(j, r, 0);
	for (r = 0x138; r <= 0x144; r += 4)
		ajpeg_w(j, r, 0);
	ajpeg_w(j, R_160, 0);
	ajpeg_w(j, R_TIMEOUT, 0);
	/*
	 * iOS enables the sources (0xff) here. They stay masked until the job is
	 * kicked: a status left from the last job must not interrupt the setup.
	 */
	ajpeg_w(j, R_IRQ_ENABLE, 0);
}

/* The block's reset, as iOS does it after power-up and after every job */
static int ajpeg_reset(struct ajpeg_dev *j)
{
	static const u16 zero[] = { 0x1a0, 0x1a8, 0x1ac, 0x1b0, 0x1b4, 0x1bc, 0x1c0, 0x1c4,
				    0x1c8, 0x1cc, 0x1d0, 0x1d4 };
	int i;

	ajpeg_w(j, R_MODE, 0x100);
	ajpeg_w(j, R_MODE, 0x13e);
	ajpeg_w(j, R_KICK, 0);
	ajpeg_defaults(j);
	ajpeg_w(j, R_MODE, 0x17f);
	for (i = 0; i < 10000 && ajpeg_r(j, R_GO); i++)
		udelay(1);
	if (ajpeg_r(j, R_GO)) {
		dev_err(j->dev, "soft reset failed: still busy\n");
		return -EIO;
	}
	for (i = 0; i < 10000; i++) {
		ajpeg_w(j, R_RST_INTERVAL, 1);
		if (ajpeg_r(j, R_RST_INTERVAL) == 1)
			break;
	}
	if (i == 10000) {
		dev_err(j->dev, "soft reset failed: registers not writable\n");
		return -EIO;
	}
	ajpeg_w(j, R_RST_INTERVAL, 0);
	if (j->hwrev >= 3)
		for (i = 0; i < ARRAY_SIZE(zero); i++)
			ajpeg_w(j, zero[i], 0);
	ajpeg_w(j, R_MODE, 0x143);
	return 0;
}

/* unmask the sources and start; the interrupt ends the job */
static void ajpeg_kick(struct ajpeg_dev *j)
{
	ajpeg_w(j, R_IRQ_ENABLE, 0xff);
	ajpeg_w(j, R_KICK, 1);
	WRITE_ONCE(j->armed, true);
	writel(1, j->regs + R_GO); /* after all of the above */
}

static void ajpeg_preamble(struct ajpeg_dev *j)
{
	ajpeg_w(j, R_MODE, 0x13e);
	ajpeg_w(j, R_KICK, 0);
	ajpeg_defaults(j);
	ajpeg_w(j, R_MODE, 0x17f);
}

/* row bytes of plane 0 and 1 (0: none) and plane 1's height */
static void ajpeg_plane_dims(u8 hw, u32 w, u32 h, u32 *p0w, u32 *p1w, u32 *p1h)
{
	*p1w = 0;
	*p1h = 0;
	switch (hw) {
	case F_NV24:
		*p0w = w;
		*p1w = 2 * w;
		*p1h = h;
		break;
	case F_NV16:
		*p0w = w;
		*p1w = (w + 1) & ~1;
		*p1h = h;
		break;
	case F_NV12:
		*p0w = w;
		*p1w = (w + 1) & ~1;
		*p1h = (h + 1) >> 1;
		break;
	case F_422P:
		*p0w = (2 * w + 2) & ~3;
		break;
	case F_565:
		*p0w = 2 * w;
		break;
	default:
		*p0w = 4 * w;
		break;
	}
}

static void ajpeg_set_geometry(struct ajpeg_dev *j, u8 hw, u32 w, u32 h)
{
	u32 p0w, p1w, p1h;
	u64 t;

	ajpeg_plane_dims(hw, w, h, &p0w, &p1w, &p1h);
	ajpeg_w(j, R_PX_PLANE1, p1w ? 1 : 0);
	ajpeg_w(j, R_PX_P0_W, p0w - 1);
	ajpeg_w(j, R_PX_P0_H, h - 1);
	ajpeg_w(j, R_PX_P1_W, p1w ? p1w - 1 : 0xffffffff);
	ajpeg_w(j, R_PX_P1_H, p1w ? p1h - 1 : 0xffffffff);
	t = 6ull * ((u64)p0w * h + (u64)p1w * p1h) + 66500000;
	ajpeg_w(j, R_TIMEOUT, (u32)min_t(u64, max_t(u64, t, 266000000), U32_MAX));
}

static void ajpeg_write_words(struct ajpeg_dev *j, u32 reg, const u32 *v, unsigned int n)
{
	for (unsigned int i = 0; i < n; i++)
		ajpeg_w(j, reg + 4 * i, v[i]);
}

static void ajpeg_write_matrix(struct ajpeg_dev *j, const s32 *m)
{
	for (unsigned int i = 0; i < 11; i++)
		ajpeg_w(j, R_MATRIX + 4 * i, (u32)m[i]);
}

/* raw layout in one buffer: plane 1 follows plane 0 */
static u32 ajpeg_stride1(const struct ajpeg_fmt *f, u32 bpl)
{
	return f->hw == F_NV24 ? 2 * bpl : bpl;
}

static u32 ajpeg_plane1_off(const struct ajpeg_fmt *f, u32 bpl, u32 h)
{
	return bpl * h;
}

/* the bytes a raw picture occupies, without this driver's margin */
static u32 ajpeg_raw_size(const struct v4l2_pix_format_mplane *pix, const struct ajpeg_fmt *f)
{
	u32 p0w, p1w, p1h, bpl = pix->plane_fmt[0].bytesperline;

	ajpeg_plane_dims(f->hw, pix->width, pix->height, &p0w, &p1w, &p1h);
	return bpl * pix->height + (p1w ? ajpeg_stride1(f, bpl) * p1h : 0);
}

/*
 * JPEG's YCbCr is full-range BT.601 (JFIF), and the core neither converts
 * other YCbCr nor takes another matrix for RGB: the pixels are JPEG's too.
 * Clients convert to and from it (GStreamer does, from the format).
 */
static void ajpeg_colorimetry(struct v4l2_pix_format_mplane *pix)
{
	pix->colorspace = V4L2_COLORSPACE_JPEG;
	pix->xfer_func = V4L2_XFER_FUNC_SRGB;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_601;
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
}

static void ajpeg_fill_raw(struct v4l2_pix_format_mplane *pix, const struct ajpeg_fmt *f)
{
	u32 w = clamp_t(u32, pix->width, 16, 16384), h = clamp_t(u32, pix->height, 16, 16384);
	u32 p0w, p1w, p1h, bpl, size;

	ajpeg_plane_dims(f->hw, w, h, &p0w, &p1w, &p1h);
	bpl = ALIGN(p0w, 64);
	size = bpl * h;
	if (p1w)
		size += ajpeg_stride1(f, bpl) * p1h;
	memset(pix->reserved, 0, sizeof(pix->reserved));
	pix->width = w;
	pix->height = h;
	pix->pixelformat = f->fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = 1;
	pix->plane_fmt[0].bytesperline = bpl;
	/* a margin of 16 rows and a page: the core reads past the end */
	pix->plane_fmt[0].sizeimage = PAGE_ALIGN(size + 16 * ajpeg_stride1(f, bpl)) + PAGE_SIZE;
	ajpeg_colorimetry(pix);
}

/*
 * A coded buffer: what the client asks for, up to 3 bytes a pixel and 64 KiB
 * of markers (more than any JPEG of that size needs); that much by default.
 * GStreamer asks for half of the largest frame size's pixels, which would be
 * 128 MiB a buffer. A decoder's client that doesn't know the size yet may ask
 * for up to that, and gets 4 MiB by default.
 */
static void ajpeg_fill_jpeg(struct v4l2_pix_format_mplane *pix, u32 w, u32 h, u32 size)
{
	u32 most;

	memset(pix->reserved, 0, sizeof(pix->reserved));
	pix->width = clamp_t(u32, w, 16, 16384);
	pix->height = clamp_t(u32, h, 16, 16384);
	pix->pixelformat = V4L2_PIX_FMT_JPEG;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = 1;
	pix->plane_fmt[0].bytesperline = 0;
	if (w && h)
		most = min_t(u64, (u64)pix->width * pix->height * 3 + SZ_64K, SZ_128M);
	else
		most = SZ_128M;
	size = size ? clamp_t(u32, size, SZ_64K, most) : (w && h ? most : SZ_4M);
	pix->plane_fmt[0].sizeimage = PAGE_ALIGN(size) + PAGE_SIZE;
	ajpeg_colorimetry(pix);
}

static u8 ajpeg_codec_of(enum v4l2_jpeg_chroma_subsampling s)
{
	switch (s) {
	case V4L2_JPEG_CHROMA_SUBSAMPLING_444:
		return C444;
	case V4L2_JPEG_CHROMA_SUBSAMPLING_422:
		return C422;
	case V4L2_JPEG_CHROMA_SUBSAMPLING_411:
		return C411;
	case V4L2_JPEG_CHROMA_SUBSAMPLING_420:
		return C420;
	case V4L2_JPEG_CHROMA_SUBSAMPLING_GRAY:
		return C400;
	default:
		return NCODEC;
	}
}

static int ajpeg_run_decode(struct ajpeg_ctx *ctx, struct vb2_v4l2_buffer *src,
			    struct vb2_v4l2_buffer *dst)
{
	struct ajpeg_dev *j = ctx->dev;
	struct ajpeg_buf *jb = container_of(src, struct ajpeg_buf, m2m.vb);
	const struct ajpeg_fmt *f = ctx->raw;
	const struct ajpeg_dec_tile *t;
	u32 W = jb->width, H = jb->height, c = jb->codec, mw, mh, mbw, mbh, r, b;
	u32 bpl = ctx->cap_fmt.plane_fmt[0].bytesperline;
	dma_addr_t in = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
	dma_addr_t out = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);

	if (!jb->parsed || c >= NCODEC)
		return -EINVAL;
	t = &ajpeg_dec_tiles[c][f->hw];
	if (!t->ok) {
		dev_dbg(j->dev, "no %.4s output from this JPEG's subsampling\n",
			(char *)&f->fourcc);
		return -EINVAL;
	}
	if (W > ctx->cap_fmt.width || H > ctx->cap_fmt.height)
		return -EINVAL;
	if (j->hwrev > 1)
		ajpeg_w(j, R_19C, 1);
	ajpeg_preamble(j);
	ajpeg_w(j, R_34, 1);
	ajpeg_w(j, R_2C, 0);
	ajpeg_w(j, R_38, 0);
	ajpeg_w(j, R_CODEC, c);
	ajpeg_w(j, R_DEC_PIXFMT, f->hw);
	ajpeg_set_geometry(j, f->hw, W, H);
	ajpeg_w(j, R_94, 0x1f);
	ajpeg_w(j, R_98, 1);
	/* the MCU grid of the JPEG and its last column's and row's sizes */
	mw = ajpeg_mcu_w[c];
	mh = ajpeg_mcu_h[c];
	mbw = DIV_ROUND_UP(W, mw);
	mbh = DIV_ROUND_UP(H, mh);
	r = W - mbw * mw + mw;
	b = H - mbh * mh + mh;
	ajpeg_w(j, R_DEC_MB_W, mbw);
	ajpeg_w(j, R_DEC_MB_H, mbh);
	ajpeg_w(j, R_PX_TILES_H, mbh);
	ajpeg_w(j, R_DEC_EDGE_R, r);
	ajpeg_w(j, R_DEC_EDGE_B, b);
	ajpeg_w(j, R_DEC_EDGE_RC,
		(c == C422 || c == C420) ? (r + 1) >> 1 : c == C411 ? (r + 3) >> 2 : r);
	ajpeg_w(j, R_DEC_EDGE_BC, c == C420 ? (b + 1) >> 1 : b);
	ajpeg_w(j, R_HALVE_H, !!(t->flags & FL_H));
	ajpeg_w(j, R_HALVE_V, !!(t->flags & FL_V));
	ajpeg_w(j, R_DOUBLE_H, !!(t->flags & FL_2H));
	ajpeg_w(j, R_QUAD_H, !!(t->flags & FL_4H));
	ajpeg_w(j, R_DOUBLE_V, !!(t->flags & FL_2V));
	ajpeg_w(j, R_PX_TILES_W, DIV_ROUND_UP(W, t->div));
	ajpeg_w(j, R_PX_P0_TILE_H, t->p0h);
	ajpeg_w(j, R_PX_P0_TILE_V, t->p0v);
	ajpeg_w(j, R_PX_P1_TILE_H, t->p1h);
	ajpeg_w(j, R_PX_P1_TILE_V, t->p1v);
	if (f->hw == F_8888 || f->hw == F_565)
		ajpeg_write_matrix(j, ajpeg_dec_matrix);
	if (f->hw == F_422P)
		ajpeg_w(j, R_YUV422_ORDER, f->sub);
	if (f->hw == F_8888) {
		ajpeg_w(j, R_RGBA_ALPHA, 0xff);
		ajpeg_w(j, R_RGBA_ORDER, f->sub);
	}
	if (f->hw == F_565)
		ajpeg_write_words(j, R_DITHER, ajpeg_dither, ARRAY_SIZE(ajpeg_dither));
	ajpeg_w(j, R_SCALE, 0);
	ajpeg_w(j, R_IN0, in);
	ajpeg_w(j, R_IN1, in);
	ajpeg_w(j, R_IN_END, in + vb2_plane_size(&src->vb2_buf, 0));
	ajpeg_w(j, R_OUT0, out);
	ajpeg_w(j, R_OUT1, out + ajpeg_plane1_off(f, bpl, ctx->cap_fmt.height));
	ajpeg_w(j, R_OUT_END, out + vb2_plane_size(&dst->vb2_buf, 0));
	ajpeg_w(j, R_PX_P0_STRIDE, bpl);
	ajpeg_w(j, R_PX_P1_STRIDE, ajpeg_stride1(f, bpl));
	ajpeg_w(j, R_118, 0);
	ajpeg_w(j, R_11C, 1);
	ajpeg_w(j, R_MODE, (f->hw == F_8888 || f->hw == F_565) ? 0x177 : 0x157);
	if (j->hwrev > 1)
		ajpeg_w(j, R_1028, 0x400);
	ajpeg_w(j, R_IO_FLAGS, 0x3f);
	ajpeg_kick(j);
	return 0;
}

/* libjpeg's scaling of the Annex K tables */
static void ajpeg_qtable(struct ajpeg_dev *j, u32 reg, const u8 *base, int quality)
{
	int scale = quality < 50 ? 5000 / quality : 200 - 2 * quality;
	u8 t[64];

	for (unsigned int i = 0; i < 64; i++)
		t[i] = clamp((base[i] * scale + 50) / 100, 1, 255);
	for (unsigned int i = 0; i < 16; i++)
		ajpeg_w(j, reg + 4 * i,
			t[4 * i] << 24 | t[4 * i + 1] << 16 | t[4 * i + 2] << 8 | t[4 * i + 3]);
}

/* the subsampling asked for, or the nearest one this source can give */
static u8 ajpeg_enc_codec(struct ajpeg_ctx *ctx)
{
	static const u8 order[NCODEC][4] = {
		[C444] = { C444, C422, C420, C400 },
		[C422] = { C422, C420, C400, C400 },
		[C420] = { C420, C400, C400, C400 },
		[C400] = { C400, C400, C400, C400 },
	};
	u8 want = ajpeg_codec_of(ctx->subsampling->val);

	if (want >= NCODEC || want == C411)
		want = C420;
	for (unsigned int i = 0; i < 4; i++)
		if (ajpeg_enc_tiles[order[want][i]][ctx->raw->hw].ok)
			return order[want][i];
	return C400;
}

static int ajpeg_run_encode(struct ajpeg_ctx *ctx, struct vb2_v4l2_buffer *src,
			    struct vb2_v4l2_buffer *dst)
{
	struct ajpeg_dev *j = ctx->dev;
	const struct ajpeg_fmt *f = ctx->raw;
	u32 W = ctx->out_fmt.width, H = ctx->out_fmt.height;
	u32 bpl = ctx->out_fmt.plane_fmt[0].bytesperline;
	u8 c = ajpeg_enc_codec(ctx);
	const struct ajpeg_enc_tile *t = &ajpeg_enc_tiles[c][f->hw];
	bool full_chroma = f->hw == F_NV24 || f->hw == F_8888 || f->hw == F_565;
	bool rgb = f->hw == F_8888 || f->hw == F_565;
	dma_addr_t in = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
	dma_addr_t out = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	int q = ctx->quality->val;

	ajpeg_preamble(j);
	ajpeg_w(j, R_38, 1);
	ajpeg_w(j, R_2C, 1);
	ajpeg_w(j, R_34, 0);
	ajpeg_w(j, R_CODEC, c);
	ajpeg_set_geometry(j, f->hw, W, H);
	ajpeg_w(j, R_PX_TILES_W, DIV_ROUND_UP(W, ajpeg_mcu_w[c]));
	ajpeg_w(j, R_PX_TILES_H, DIV_ROUND_UP(H, ajpeg_mcu_h[c]));
	ajpeg_w(j, R_PX_P0_TILE_H, t->p0h);
	ajpeg_w(j, R_PX_P0_TILE_V, t->p0v);
	if (t->p1h) {
		ajpeg_w(j, R_PX_P1_TILE_H, t->p1h);
		ajpeg_w(j, R_PX_P1_TILE_V, t->p1v);
	}
	ajpeg_w(j, R_94, ajpeg_enc_94[c]);
	ajpeg_w(j, R_98, ajpeg_enc_98[c]);
	ajpeg_w(j, R_ENC_W, W);
	ajpeg_w(j, R_ENC_H, H);
	switch (f->hw) {
	case F_NV24:
	case F_NV16:
	case F_NV12:
		ajpeg_w(j, R_ENC_PIXFMT, 4);
		ajpeg_w(j, R_ENC_POS0, 0);
		ajpeg_w(j, R_ENC_POS1, f->sub ? 1 : 0);
		ajpeg_w(j, R_ENC_POS2, f->sub ? 0 : 1);
		break;
	case F_422P:
		ajpeg_w(j, R_ENC_PIXFMT, 5);
		ajpeg_w(j, R_ENC_POS0, f->sub ? 0 : 1);
		ajpeg_w(j, R_ENC_POS1, f->sub ? 1 : 0);
		ajpeg_w(j, R_ENC_POS2, f->sub ? 3 : 2);
		ajpeg_w(j, R_ENC_POS3, f->sub ? 2 : 3);
		break;
	case F_8888:
		ajpeg_w(j, R_ENC_PIXFMT, 2);
		ajpeg_w(j, R_ENC_POS0, f->sub ? 0 : 2);
		ajpeg_w(j, R_ENC_POS1, 1);
		ajpeg_w(j, R_ENC_POS2, f->sub ? 2 : 0);
		break;
	case F_565:
		ajpeg_w(j, R_ENC_PIXFMT, 3);
		ajpeg_w(j, R_ENC_POS0, 2);
		ajpeg_w(j, R_ENC_POS1, 1);
		ajpeg_w(j, R_ENC_POS2, 0);
		break;
	}
	if (rgb) {
		ajpeg_w(j, R_ENC_CSC, 1);
		ajpeg_write_matrix(j, ajpeg_enc_matrix);
	}
	if (c == C420 && full_chroma) {
		ajpeg_w(j, R_HALVE_H, 1);
		ajpeg_w(j, R_HALVE_V, 1);
	} else if (c == C420 && (f->hw == F_NV16 || f->hw == F_422P)) {
		ajpeg_w(j, R_HALVE_V, 1);
	} else if (c == C422 && full_chroma) {
		ajpeg_w(j, R_HALVE_H, 1);
	}
	ajpeg_w(j, R_IN0, in);
	ajpeg_w(j, R_IN1, in + ajpeg_plane1_off(f, bpl, H));
	ajpeg_w(j, R_IN_END, (in + vb2_plane_size(&src->vb2_buf, 0)) | 7);
	ajpeg_w(j, R_OUT0, out);
	ajpeg_w(j, R_OUT1, out);
	ajpeg_w(j, R_OUT_END, out + vb2_plane_size(&dst->vb2_buf, 0));
	ajpeg_w(j, R_PX_P0_STRIDE, bpl);
	ajpeg_w(j, R_PX_P1_STRIDE, ajpeg_stride1(f, bpl));
	ajpeg_w(j, R_118, 1);
	ajpeg_w(j, R_11C, 0);
	if (j->hwrev >= 3)
		ajpeg_w(j, R_RST_LOG, 0);
	ajpeg_w(j, R_MODE, rgb ? 0x16f : 0x14f);
	ajpeg_w(j, R_IO_FLAGS, 0x30 | ajpeg_enc_io[c]);
	ajpeg_w(j, R_JPEG_W, W);
	ajpeg_w(j, R_JPEG_H, H);
	ajpeg_w(j, R_RST_INTERVAL, ctx->restart->val);
	ajpeg_w(j, R_OUT_FLAGS, 0);
	ajpeg_qtable(j, R_QTBL(0), ajpeg_qt_luma, q);
	ajpeg_qtable(j, R_QTBL(1), ajpeg_qt_chroma, q);
	ajpeg_qtable(j, R_QTBL(2), ajpeg_qt_luma, q);
	ajpeg_qtable(j, R_QTBL(3), ajpeg_qt_chroma, q);
	ajpeg_w(j, R_HUFF_SEL, 0x3c);
	ajpeg_w(j, R_QTBL_SEL, 0x14);
	ajpeg_kick(j);
	return 0;
}

/* ---- jobs ---- */

static const struct v4l2_event ajpeg_eos_event = {
	.type = V4L2_EVENT_EOS,
};

static const struct v4l2_event ajpeg_res_event = {
	.type = V4L2_EVENT_SOURCE_CHANGE,
	.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
};

/*
 * A JPEG of another size than the CAPTURE format's (which clamps to
 * 16..16384), or of a subsampling the core cannot decode to that format
 * (4:2:0 to NV24, say).
 */
static bool ajpeg_size_changed(struct ajpeg_ctx *ctx, struct ajpeg_buf *jb)
{
	return clamp_t(u32, jb->width, 16, 16384) != ctx->cap_fmt.width ||
	       clamp_t(u32, jb->height, 16, 16384) != ctx->cap_fmt.height ||
	       !ajpeg_dec_ok(jb->codec, ctx->raw);
}

/* the CAPTURE format for this JPEG: its size, and NV12 if the format it had cannot be */
static void ajpeg_follow_jpeg(struct ajpeg_ctx *ctx, struct ajpeg_buf *jb)
{
	ctx->codec = jb->codec;
	if (!ajpeg_dec_ok(ctx->codec, ctx->raw))
		ctx->raw = &ajpeg_raw_fmts[0];
	ctx->cap_fmt.width = jb->width;
	ctx->cap_fmt.height = jb->height;
	ajpeg_fill_raw(&ctx->cap_fmt, ctx->raw);
}

/*
 * The dynamic resolution change of a stateful decoder: the CAPTURE format
 * takes the new size, the event goes out, and an empty CAPTURE buffer with
 * the LAST flag ends the pictures of the old size (each JPEG is decoded on
 * its own, so all of them are out). Nothing runs until the client restarts
 * CAPTURE; then this JPEG is decoded.
 */
static void ajpeg_resolution_change(struct ajpeg_ctx *ctx, struct ajpeg_buf *jb)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *dst = v4l2_m2m_dst_buf_remove(m2m);

	ajpeg_follow_jpeg(ctx, jb);
	v4l2_event_queue_fh(&ctx->fh, &ajpeg_res_event);
	/* restarting CAPTURE clears the drain state; its last JPEG is still to come */
	ctx->drain_held = m2m->is_draining;
	vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
	v4l2_m2m_last_buffer_done(m2m, dst);
	v4l2_m2m_job_finish(ctx->dev->m2m, m2m);
}

static void ajpeg_job_end(struct ajpeg_dev *j, bool ok, bool powered)
{
	struct ajpeg_ctx *ctx = j->cur;
	struct vb2_v4l2_buffer *src, *dst;

	if (!ctx)
		return;
	j->cur = NULL;
	src = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (src && dst) {
		v4l2_m2m_buf_copy_metadata(src, dst);
		if (ctx->enc) {
			if (ok && j->bytes && j->bytes <= vb2_plane_size(&dst->vb2_buf, 0))
				vb2_set_plane_payload(&dst->vb2_buf, 0, j->bytes);
			else
				ok = false;
		} else {
			vb2_set_plane_payload(&dst->vb2_buf, 0,
					      ajpeg_raw_size(&ctx->cap_fmt, ctx->raw));
		}
		/* the last picture before a STOP command ends the stream */
		if (v4l2_m2m_is_last_draining_src_buf(ctx->fh.m2m_ctx, src)) {
			dst->flags |= V4L2_BUF_FLAG_LAST;
			v4l2_event_queue_fh(&ctx->fh, &ajpeg_eos_event);
			v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
		}
	}
	if (powered) {
		ajpeg_reset(j);
		pm_runtime_mark_last_busy(j->dev);
		pm_runtime_put_autosuspend(j->dev);
	}
	if (src)
		v4l2_m2m_buf_done(src, ok ? VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR);
	if (dst)
		v4l2_m2m_buf_done(dst, ok ? VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR);
	v4l2_m2m_job_finish(j->m2m, ctx->fh.m2m_ctx);
}

static void ajpeg_device_run(void *priv)
{
	struct ajpeg_ctx *ctx = priv;
	struct ajpeg_dev *j = ctx->dev;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	struct ajpeg_buf *jb = container_of(src, struct ajpeg_buf, m2m.vb);
	int ret;

	if (!ctx->enc && jb->parsed && ajpeg_size_changed(ctx, jb)) {
		ajpeg_resolution_change(ctx, jb);
		return;
	}
	if (!ctx->enc && jb->parsed)
		ctx->codec = jb->codec;
	j->cur = ctx;
	j->st = 0;
	j->bs = 0;
	j->r0c = 0;
	j->corrupt = 0;
	j->bytes = 0;
	ret = pm_runtime_resume_and_get(j->dev);
	if (ret) {
		ajpeg_job_end(j, false, false);
		return;
	}
	ret = ajpeg_reset(j);
	if (!ret)
		ret = ctx->enc ? ajpeg_run_encode(ctx, src, dst) : ajpeg_run_decode(ctx, src, dst);
	if (ret) {
		ajpeg_job_end(j, false, true);
		return;
	}
	schedule_delayed_work(&j->watchdog, msecs_to_jiffies(2000));
}

static irqreturn_t ajpeg_irq(int irq, void *data)
{
	struct ajpeg_dev *j = data;

	if (!READ_ONCE(j->armed)) {
		ajpeg_w(j, R_IRQ_ENABLE, 0);
		return IRQ_HANDLED;
	}
	WRITE_ONCE(j->armed, false);
	j->st = ajpeg_r(j, R_STATUS);
	j->bs = ajpeg_r(j, R_BITSTREAM);
	j->r0c = ajpeg_r(j, R_0C);
	j->corrupt = ajpeg_r(j, R_CORRUPTION);
	j->bytes = ajpeg_r(j, R_COMPRESSED_BYTES);
	/* ack: drop the kick and mask the sources */
	ajpeg_w(j, R_BITSTREAM, 0);
	ajpeg_w(j, R_KICK, 0);
	ajpeg_w(j, R_118, 0);
	ajpeg_w(j, R_11C, 0);
	ajpeg_w(j, R_IRQ_ENABLE, 0);
	return IRQ_WAKE_THREAD;
}

static irqreturn_t ajpeg_irq_thread(int irq, void *data)
{
	struct ajpeg_dev *j = data;
	u32 st = j->st;
	bool bitstream = (j->bs != 0x80000000 && j->bs != 0x40000000) || (st & ST_BITSTREAM);
	bool err5 = st & ST_ERR5;
	bool ok;

	cancel_delayed_work(&j->watchdog);
	if (!j->cur)
		return IRQ_HANDLED;
	if (j->cur->enc)
		bitstream = st & ST_BITSTREAM;
	/* the "missing EOI" case iOS lets through */
	if (err5 && !(st & (ST_TIMEOUT | ST_RD_OVF | ST_WR_OVF | ST_CODEC_OVF | ST_AXI)) &&
	    !bitstream && !j->corrupt && (j->r0c & 4))
		err5 = false;
	ok = (st & ST_DONE) && !err5 && !bitstream && !j->corrupt &&
	     !(st & (ST_TIMEOUT | ST_RD_OVF | ST_WR_OVF | ST_CODEC_OVF | ST_AXI));
	if (!ok)
		dev_dbg(j->dev, "%s failed: status %#x bitstream %#x corruption %#x\n",
			j->cur->enc ? "encode" : "decode", st, j->bs, j->corrupt);
	ajpeg_job_end(j, ok, true);
	return IRQ_HANDLED;
}

/* the core's own timeout should always interrupt; this is the backstop */
static void ajpeg_watchdog(struct work_struct *work)
{
	struct ajpeg_dev *j = container_of(work, struct ajpeg_dev, watchdog.work);

	disable_irq(j->irq); /* and wait for a handler that runs */
	WRITE_ONCE(j->armed, false);
	if (j->cur) {
		dev_err(j->dev, "job timed out (status %#x)\n", ajpeg_r(j, R_STATUS));
		ajpeg_job_end(j, false, true);
	}
	enable_irq(j->irq);
}

/* ---- queues ---- */

static int ajpeg_queue_setup(struct vb2_queue *vq, unsigned int *nbufs, unsigned int *nplanes,
			     unsigned int sizes[], struct device *alloc_devs[])
{
	struct ajpeg_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format_mplane *pix = V4L2_TYPE_IS_OUTPUT(vq->type) ?
					     &ctx->out_fmt : &ctx->cap_fmt;

	if (*nplanes)
		return *nplanes == 1 && sizes[0] >= pix->plane_fmt[0].sizeimage ? 0 : -EINVAL;
	*nplanes = 1;
	sizes[0] = pix->plane_fmt[0].sizeimage;
	return 0;
}

static int ajpeg_buf_prepare(struct vb2_buffer *vb)
{
	struct ajpeg_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct ajpeg_buf *jb = container_of(vbuf, struct ajpeg_buf, m2m.vb);
	bool out = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type);
	struct v4l2_pix_format_mplane *pix = out ? &ctx->out_fmt : &ctx->cap_fmt;
	struct v4l2_jpeg_header hdr = {};

	/* imported buffers may lack this driver's margin, not the picture */
	if (pix->pixelformat != V4L2_PIX_FMT_JPEG &&
	    vb2_plane_size(vb, 0) < ajpeg_raw_size(pix, ctx->raw))
		return -EINVAL;
	if (!out || ctx->enc)
		return 0;
	/* a JPEG to decode: its frame header, for the size and the subsampling */
	jb->parsed = false;
	if (vb2_get_plane_payload(vb, 0) < 257)
		return 0;
	if (v4l2_jpeg_parse_header(vb2_plane_vaddr(vb, 0), vb2_get_plane_payload(vb, 0), &hdr) ||
	    hdr.frame.precision != 8 || !hdr.frame.width || !hdr.frame.height)
		return 0; /* the job fails with the buffer */
	jb->width = hdr.frame.width;
	jb->height = hdr.frame.height;
	jb->codec = ajpeg_codec_of(hdr.frame.subsampling);
	jb->parsed = jb->codec < NCODEC && jb->width >= 4 && jb->height >= 2 &&
		     jb->width <= 16384 && jb->height <= 16384;
	return 0;
}

/*
 * A decoder's first JPEG sets the CAPTURE size and sends the initial source
 * change event (the format has V4L2_FMT_FLAG_DYN_RESOLUTION: clients wait
 * for it); later sizes change when the job comes to them.
 */
static void ajpeg_buf_queue(struct vb2_buffer *vb)
{
	struct ajpeg_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct ajpeg_buf *jb = container_of(vbuf, struct ajpeg_buf, m2m.vb);

	/* stopped (drained): a CAPTURE buffer comes straight back, empty and LAST */
	if (V4L2_TYPE_IS_CAPTURE(vb->vb2_queue->type) && vb2_is_streaming(vb->vb2_queue) &&
	    v4l2_m2m_dst_buf_is_last(ctx->fh.m2m_ctx)) {
		vb2_set_plane_payload(vb, 0, 0);
		v4l2_m2m_last_buffer_done(ctx->fh.m2m_ctx, vbuf);
		v4l2_event_queue_fh(&ctx->fh, &ajpeg_eos_event);
		return;
	}
	/*
	 * A first JPEG without a frame header the core decodes sets no size, so
	 * nothing would ever run its job: it comes straight back as an error.
	 */
	if (!ctx->enc && V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) && !jb->parsed &&
	    !ctx->hdr_seen) {
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
		return;
	}
	if (!ctx->enc && V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) && jb->parsed && !ctx->hdr_seen) {
		ctx->hdr_seen = true;
		if (!vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
			ajpeg_follow_jpeg(ctx, jb);
		v4l2_event_queue_fh(&ctx->fh, &ajpeg_res_event);
	}
	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static int ajpeg_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct ajpeg_ctx *ctx = vb2_get_drv_priv(q);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	v4l2_m2m_update_start_streaming_state(m2m, q);
	if (V4L2_TYPE_IS_OUTPUT(q->type))
		ctx->drain_held = false;
	else if (ctx->drain_held && m2m->last_src_buf)
		m2m->is_draining = true; /* after a resolution change */
	return 0;
}

static void ajpeg_stop_streaming(struct vb2_queue *q)
{
	struct ajpeg_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vb;

	for (;;) {
		vb = V4L2_TYPE_IS_OUTPUT(q->type) ? v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)
						   : v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vb)
			break;
		v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
	}
	v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, q);
	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		ctx->hdr_seen = false;
		ctx->codec = NCODEC;
		if (v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
			v4l2_event_queue_fh(&ctx->fh, &ajpeg_eos_event);
	}
}

static const struct vb2_ops ajpeg_qops = {
	.queue_setup = ajpeg_queue_setup,
	.buf_prepare = ajpeg_buf_prepare,
	.buf_queue = ajpeg_buf_queue,
	.start_streaming = ajpeg_start_streaming,
	.stop_streaming = ajpeg_stop_streaming,
};

static int ajpeg_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct ajpeg_ctx *ctx = priv;
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src->io_modes = VB2_MMAP | VB2_DMABUF;
	src->drv_priv = ctx;
	src->buf_struct_size = sizeof(struct ajpeg_buf);
	src->ops = &ajpeg_qops;
	src->mem_ops = &vb2_dma_contig_memops;
	src->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src->lock = &ctx->dev->lock;
	src->dev = ctx->dev->dev;
	ret = vb2_queue_init(src);
	if (ret)
		return ret;
	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst->io_modes = VB2_MMAP | VB2_DMABUF;
	dst->drv_priv = ctx;
	dst->buf_struct_size = sizeof(struct ajpeg_buf);
	dst->ops = &ajpeg_qops;
	dst->mem_ops = &vb2_dma_contig_memops;
	dst->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst->lock = &ctx->dev->lock;
	dst->dev = ctx->dev->dev;
	return vb2_queue_init(dst);
}

/* ---- ioctls ---- */

static int ajpeg_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	struct ajpeg_ctx *ctx = file_to_ctx(file);

	strscpy(cap->driver, AJPEG_NAME, sizeof(cap->driver));
	strscpy(cap->card, ctx->enc ? "Apple T8010 JPEG encoder" : "Apple T8010 JPEG decoder",
		sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s", dev_name(ctx->dev->dev));
	return 0;
}

/* the raw formats; a decoder's, once it has a JPEG, those its subsampling decodes to */
static int ajpeg_enum_raw(struct v4l2_fmtdesc *f, u8 codec)
{
	u32 n = f->index;

	for (unsigned int i = 0; i < ARRAY_SIZE(ajpeg_raw_fmts); i++) {
		if (!ajpeg_dec_ok(codec, &ajpeg_raw_fmts[i]) || n--)
			continue;
		f->pixelformat = ajpeg_raw_fmts[i].fourcc;
		return 0;
	}
	return -EINVAL;
}

static int ajpeg_enum_jpeg(struct v4l2_fmtdesc *f, bool dec)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_JPEG;
	f->flags = V4L2_FMT_FLAG_COMPRESSED;
	if (dec)
		f->flags |= V4L2_FMT_FLAG_DYN_RESOLUTION;
	return 0;
}

static int ajpeg_enum_fmt_cap(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	struct ajpeg_ctx *ctx = file_to_ctx(file);

	return ctx->enc ? ajpeg_enum_jpeg(f, false) : ajpeg_enum_raw(f, ctx->codec);
}

static int ajpeg_enum_fmt_out(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	return file_to_ctx(file)->enc ? ajpeg_enum_raw(f, NCODEC) : ajpeg_enum_jpeg(f, true);
}

static int ajpeg_enum_framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *fs)
{
	if (fs->index ||
	    (fs->pixel_format != V4L2_PIX_FMT_JPEG && !ajpeg_find_raw(fs->pixel_format)))
		return -EINVAL;
	fs->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fs->stepwise = (struct v4l2_frmsize_stepwise){ 16, 16384, 1, 16, 16384, 1 };
	return 0;
}

static int ajpeg_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct ajpeg_ctx *ctx = file_to_ctx(file);

	f->fmt.pix_mp = V4L2_TYPE_IS_OUTPUT(f->type) ? ctx->out_fmt : ctx->cap_fmt;
	return 0;
}

static void ajpeg_try(struct ajpeg_ctx *ctx, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	bool jpeg_side = V4L2_TYPE_IS_OUTPUT(f->type) != ctx->enc;

	if (jpeg_side) {
		ajpeg_fill_jpeg(pix, pix->width, pix->height, pix->plane_fmt[0].sizeimage);
	} else {
		const struct ajpeg_fmt *fmt = ajpeg_find_raw(pix->pixelformat);

		/* a decoder's: one its JPEGs decode to */
		if (!fmt || (!ctx->enc && !ajpeg_dec_ok(ctx->codec, fmt)))
			fmt = &ajpeg_raw_fmts[0];
		ajpeg_fill_raw(pix, fmt);
	}
}

static int ajpeg_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	ajpeg_try(file_to_ctx(file), f);
	return 0;
}

static int ajpeg_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct ajpeg_ctx *ctx = file_to_ctx(file);
	bool output = V4L2_TYPE_IS_OUTPUT(f->type);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);

	if (vb2_is_busy(vq))
		return -EBUSY;
	ajpeg_try(ctx, f);
	if (output) {
		ctx->out_fmt = f->fmt.pix_mp;
		if (ctx->enc) {
			/*
			 * The JPEG side follows the picture's size. Its buffers
			 * do not shrink: a client may have read the CAPTURE
			 * format first (GStreamer does) and checks them against it.
			 */
			u32 had = ctx->cap_fmt.plane_fmt[0].sizeimage;

			ctx->raw = ajpeg_find_raw(ctx->out_fmt.pixelformat);
			ajpeg_fill_jpeg(&ctx->cap_fmt, ctx->out_fmt.width, ctx->out_fmt.height, 0);
			ctx->cap_fmt.plane_fmt[0].sizeimage =
				max(ctx->cap_fmt.plane_fmt[0].sizeimage, had);
		} else if (!vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx))) {
			ctx->cap_fmt.width = ctx->out_fmt.width;
			ctx->cap_fmt.height = ctx->out_fmt.height;
			ajpeg_fill_raw(&ctx->cap_fmt, ctx->raw);
		}
	} else {
		ctx->cap_fmt = f->fmt.pix_mp;
		if (!ctx->enc)
			ctx->raw = ajpeg_find_raw(ctx->cap_fmt.pixelformat);
	}
	return 0;
}

/*
 * STOP drains: the CAPTURE buffer of the last picture queued before it comes
 * back with V4L2_BUF_FLAG_LAST (an empty one if nothing was queued); START
 * resumes after that. The spec lets a driver ignore STOP while either queue
 * is not streaming; GStreamer sends it right after a single JPEG, before it
 * has set CAPTURE up, and waits for the LAST buffer, so only OUTPUT has to be.
 */
static void ajpeg_after_cmd(struct ajpeg_ctx *ctx, bool stop)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (!v4l2_m2m_has_stopped(m2m))
		return;
	if (stop)
		v4l2_event_queue_fh(&ctx->fh, &ajpeg_eos_event);
	else
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(m2m));
}

static bool ajpeg_out_streaming(struct ajpeg_ctx *ctx)
{
	return vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx));
}

static int ajpeg_decoder_cmd(struct file *file, void *priv, struct v4l2_decoder_cmd *dc)
{
	struct ajpeg_ctx *ctx = file_to_ctx(file);
	int ret;

	ret = v4l2_m2m_ioctl_try_decoder_cmd(file, priv, dc);
	if (ret || !ajpeg_out_streaming(ctx))
		return ret;
	ret = v4l2_m2m_ioctl_decoder_cmd(file, priv, dc);
	if (!ret)
		ajpeg_after_cmd(ctx, dc->cmd == V4L2_DEC_CMD_STOP);
	return ret;
}

static int ajpeg_encoder_cmd(struct file *file, void *priv, struct v4l2_encoder_cmd *ec)
{
	struct ajpeg_ctx *ctx = file_to_ctx(file);
	int ret;

	ret = v4l2_m2m_ioctl_try_encoder_cmd(file, priv, ec);
	if (ret || !ajpeg_out_streaming(ctx))
		return ret;
	ret = v4l2_m2m_ioctl_encoder_cmd(file, priv, ec);
	if (!ret)
		ajpeg_after_cmd(ctx, ec->cmd == V4L2_ENC_CMD_STOP);
	return ret;
}

static int ajpeg_subscribe_event(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 2, NULL);
	case V4L2_EVENT_SOURCE_CHANGE:
		if (!fh_to_ctx(fh)->enc)
			return v4l2_src_change_event_subscribe(fh, sub);
		return -EINVAL;
	default:
		return v4l2_ctrl_subscribe_event(fh, sub);
	}
}

static const struct v4l2_ioctl_ops ajpeg_ioctl_ops = {
	.vidioc_querycap = ajpeg_querycap,
	.vidioc_enum_fmt_vid_cap = ajpeg_enum_fmt_cap,
	.vidioc_enum_fmt_vid_out = ajpeg_enum_fmt_out,
	.vidioc_enum_framesizes = ajpeg_enum_framesizes,
	.vidioc_g_fmt_vid_cap_mplane = ajpeg_g_fmt,
	.vidioc_g_fmt_vid_out_mplane = ajpeg_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane = ajpeg_try_fmt,
	.vidioc_try_fmt_vid_out_mplane = ajpeg_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane = ajpeg_s_fmt,
	.vidioc_s_fmt_vid_out_mplane = ajpeg_s_fmt,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_decoder_cmd = ajpeg_decoder_cmd,
	.vidioc_try_decoder_cmd = v4l2_m2m_ioctl_try_decoder_cmd,
	.vidioc_encoder_cmd = ajpeg_encoder_cmd,
	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_subscribe_event = ajpeg_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* ---- files ---- */

static const struct v4l2_m2m_ops ajpeg_m2m_ops = {
	.device_run = ajpeg_device_run,
};

static int ajpeg_open(struct file *file)
{
	struct ajpeg_dev *j = video_drvdata(file);
	struct video_device *vdev = video_devdata(file);
	struct ajpeg_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->dev = j;
	ctx->enc = vdev == &j->vdev_enc;
	ctx->raw = &ajpeg_raw_fmts[0];
	ctx->codec = NCODEC;
	v4l2_fh_init(&ctx->fh, vdev);
	v4l2_ctrl_handler_init(&ctx->ctrls, 3);
	if (ctx->enc) {
		ctx->quality = v4l2_ctrl_new_std(&ctx->ctrls, NULL,
						 V4L2_CID_JPEG_COMPRESSION_QUALITY,
						 1, 100, 1, 85);
		ctx->subsampling = v4l2_ctrl_new_std_menu(&ctx->ctrls, NULL,
							  V4L2_CID_JPEG_CHROMA_SUBSAMPLING,
							  V4L2_JPEG_CHROMA_SUBSAMPLING_GRAY,
							  BIT(V4L2_JPEG_CHROMA_SUBSAMPLING_411) |
							  BIT(V4L2_JPEG_CHROMA_SUBSAMPLING_410),
							  V4L2_JPEG_CHROMA_SUBSAMPLING_420);
		ctx->restart = v4l2_ctrl_new_std(&ctx->ctrls, NULL, V4L2_CID_JPEG_RESTART_INTERVAL,
						 0, 65535, 1, 0);
	}
	if (ctx->ctrls.error) {
		ret = ctx->ctrls.error;
		goto err;
	}
	ctx->fh.ctrl_handler = &ctx->ctrls;
	ctx->cap_fmt.width = 640;
	ctx->out_fmt.width = 640;
	ctx->cap_fmt.height = 480;
	ctx->out_fmt.height = 480;
	if (ctx->enc) {
		ctx->out_fmt.pixelformat = V4L2_PIX_FMT_NV12;
		ajpeg_fill_raw(&ctx->out_fmt, ctx->raw);
		ajpeg_fill_jpeg(&ctx->cap_fmt, 640, 480, 0);
	} else {
		ajpeg_fill_jpeg(&ctx->out_fmt, 640, 480, 0);
		ajpeg_fill_raw(&ctx->cap_fmt, ctx->raw);
	}
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(j->m2m, ctx, ajpeg_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;
err:
	v4l2_ctrl_handler_free(&ctx->ctrls);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int ajpeg_release(struct file *file)
{
	struct ajpeg_ctx *ctx = file_to_ctx(file);
	struct ajpeg_dev *j = ctx->dev;

	mutex_lock(&j->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&j->lock);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations ajpeg_fops = {
	.owner = THIS_MODULE,
	.open = ajpeg_open,
	.release = ajpeg_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static int ajpeg_register_vdev(struct ajpeg_dev *j, struct video_device *vdev, bool enc)
{
	vdev->fops = &ajpeg_fops;
	vdev->ioctl_ops = &ajpeg_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->lock = &j->lock;
	vdev->v4l2_dev = &j->v4l2_dev;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	/* the shared ioctl table has both; each node keeps its own */
	if (enc) {
		v4l2_disable_ioctl(vdev, VIDIOC_DECODER_CMD);
		v4l2_disable_ioctl(vdev, VIDIOC_TRY_DECODER_CMD);
		/*
		 * No dma-buf export of the JPEGs: GStreamer then maps them
		 * (MMAP) for as long as they live. jifmux, which camerabin puts
		 * after the encoder to write EXIF, unmaps a JPEG and then copies
		 * from it; an exported dma-buf is really unmapped by then, and
		 * the app crashed. Raw frames still come in as dma-bufs.
		 */
		v4l2_disable_ioctl(vdev, VIDIOC_EXPBUF);
	} else {
		v4l2_disable_ioctl(vdev, VIDIOC_ENCODER_CMD);
		v4l2_disable_ioctl(vdev, VIDIOC_TRY_ENCODER_CMD);
	}
	snprintf(vdev->name, sizeof(vdev->name), "%s-%s", AJPEG_NAME, enc ? "enc" : "dec");
	video_set_drvdata(vdev, j);
	/* from video10: the decoder, encoder and cameras keep their numbers */
	return video_register_device(vdev, VFL_TYPE_VIDEO, 10);
}

/* ---- device ---- */

static int ajpeg_runtime_resume(struct device *dev)
{
	return 0; /* each job begins with a soft reset */
}

static int ajpeg_runtime_suspend(struct device *dev)
{
	return 0;
}

static const struct dev_pm_ops ajpeg_pm_ops = {
	RUNTIME_PM_OPS(ajpeg_runtime_suspend, ajpeg_runtime_resume, NULL)
};

static int ajpeg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ajpeg_dev *j;
	int ret;

	j = devm_kzalloc(dev, sizeof(*j), GFP_KERNEL);
	if (!j)
		return -ENOMEM;
	j->dev = dev;
	j->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(j->regs))
		return PTR_ERR(j->regs);
	j->irq = platform_get_irq(pdev, 0);
	if (j->irq < 0)
		return j->irq;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	mutex_init(&j->lock);
	INIT_DELAYED_WORK(&j->watchdog, ajpeg_watchdog);
	platform_set_drvdata(pdev, j);

	pm_runtime_set_autosuspend_delay(dev, 200);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;
	ajpeg_w(j, R_MODE, 0x47);
	j->hwrev = ajpeg_r(j, R_HWREV);
	ret = ajpeg_reset(j);
	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, j->irq, ajpeg_irq, ajpeg_irq_thread, IRQF_ONESHOT,
					dev_name(dev), j);
	if (ret)
		return ret;
	ret = v4l2_device_register(dev, &j->v4l2_dev);
	if (ret)
		return ret;
	j->m2m = v4l2_m2m_init(&ajpeg_m2m_ops);
	if (IS_ERR(j->m2m)) {
		ret = PTR_ERR(j->m2m);
		goto err_v4l2;
	}
	ret = ajpeg_register_vdev(j, &j->vdev_dec, false);
	if (ret)
		goto err_m2m;
	ret = ajpeg_register_vdev(j, &j->vdev_enc, true);
	if (ret)
		goto err_dec;
	dev_info(dev, "JPEG codec, hardware revision %#x: %s (decoder), %s (encoder)\n", j->hwrev,
		 video_device_node_name(&j->vdev_dec), video_device_node_name(&j->vdev_enc));
	return 0;

err_dec:
	video_unregister_device(&j->vdev_dec);
err_m2m:
	v4l2_m2m_release(j->m2m);
err_v4l2:
	v4l2_device_unregister(&j->v4l2_dev);
	return ret;
}

static void ajpeg_remove(struct platform_device *pdev)
{
	struct ajpeg_dev *j = platform_get_drvdata(pdev);

	video_unregister_device(&j->vdev_enc);
	video_unregister_device(&j->vdev_dec);
	cancel_delayed_work_sync(&j->watchdog);
	v4l2_m2m_release(j->m2m);
	v4l2_device_unregister(&j->v4l2_dev);
}

static const struct of_device_id ajpeg_of_match[] = {
	{ .compatible = "apple,t7000-jpeg" },
	{ .compatible = "apple,t7001-jpeg" },
	{ .compatible = "apple,t8010-jpeg" },
	{}
};
MODULE_DEVICE_TABLE(of, ajpeg_of_match);

static struct platform_driver ajpeg_driver = {
	.probe = ajpeg_probe,
	.remove = ajpeg_remove,
	.driver = {
		.name = AJPEG_NAME,
		.of_match_table = ajpeg_of_match,
		.pm = pm_ptr(&ajpeg_pm_ops),
	},
};
module_platform_driver(ajpeg_driver);

MODULE_DESCRIPTION("Apple T8010 JPEG decoder and encoder");
MODULE_LICENSE("GPL");
