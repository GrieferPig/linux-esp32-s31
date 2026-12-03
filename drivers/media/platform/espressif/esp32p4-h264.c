// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESP32-P4 rev1.3 H.264 Hardware Baseline Encoder (V4L2 M2M).
 *
 * Encodes NV12 / YUV420 frames into Annex-B H.264 bitstreams using the
 * H.264 core (0x50084000, IRQ 126) and dedicated H.264 2D-DMA (0x500a7000).
 *
 * Hardware reference: ESP32-P4 rev1.3 TRM ch.42 H.264 Encoder + ESP-IDF
 * soc/esp32p4/register/hw_ver1/soc/{h264_reg.h,h264_dma_reg.h}.
 */
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

/* TRM ch.42 H.264 Encoder — SYS_CTRL, stream A and slice header registers. */
#define H264_SYS_CTRL		0x00
#define H264_FRAME_START	BIT(0)
#define H264_DMA_MOVE_START	BIT(1)
#define H264_SYS_RST_PULSE	BIT(3)
#define H264_GOP_CONF		0x04
#define H264_GOP_NUM		GENMASK(8, 1)
#define H264_A_SYS_MB_RES	0x08
#define H264_MB_Y		GENMASK(6, 0)
#define H264_MB_X		GENMASK(13, 7)
#define H264_A_SYS_CONF		0x0c
#define H264_DB_TMP_TRIGGER	GENMASK(6, 0)
#define H264_REC_TRIGGER	GENMASK(13, 7)
#define H264_A_DECI_SCORE	0x10
#define H264_DECI_CHROMA	GENMASK(9, 0)
#define H264_DECI_LUMA		GENMASK(19, 10)
#define H264_A_RC_CONF0		0x18
#define H264_A_QP		GENMASK(5, 0)
#define H264_A_RC_CONF1		0x1c
#define H264_A_QP_MIN		GENMASK(12, 7)
#define H264_A_QP_MAX		GENMASK(18, 13)
#define H264_SLICE_HDR_REMAIN	0xac
#define H264_SLICE_HDR_LEN	0xb0
#define H264_SLICE_HDR_BYTE0	0xb8
#define H264_SLICE_HDR_BYTE1	0xbc
#define H264_INT_RAW		0xc0
#define H264_INT_ST		0xc4
#define H264_INT_ENA		0xc8
#define H264_INT_CLR		0xcc
#define H264_DB_TMP_INT		BIT(0)
#define H264_REC_READY_INT	BIT(1)
#define H264_FRAME_DONE_INT	BIT(2)
#define H264_2MB_LINE_INT	BIT(3)
#define H264_GOP_INTS		GENMASK(3, 0)
#define H264_CONF		0xd0
#define H264_CLOCK_ENABLE	GENMASK(25, 0)
#define H264_FRAME_CODE_LEN	0xe0
#define H264_CODE_LENGTH	GENMASK(23, 0)
#define H264_DEBUG_INFO1	0xe8
#define H264_BS_OVERFLOW	BIT(18)

/* TRM ch.42 H.264 Encoder — H264_DMA_OUT/IN_CONF0 and LINK registers. */
#define H264_DMA_TX(ch)		((ch) * 0x100)
#define H264_DMA_RX(ch)		(0x500 + (ch) * 0x100)
#define H264_DMA_CONF0		0x00
#define H264_DMA_INT_RAW	0x04
#define H264_DMA_INT_CLR	0x10
#define H264_DMA_LINK_CONF	0x1c
#define H264_DMA_LINK_ADDR	0x20
#define H264_DMA_STATE		0x24
#define H264_DMA_EOF_MODE	BIT(1)
#define H264_DMA_BURST		FIELD_PREP(GENMASK(8, 6), 4)
#define H264_DMA_REORDER	BIT(16)
#define H264_DMA_RST		BIT(24)
#define H264_DMA_CMD_DISABLE	BIT(25)
#define H264_DMA_TX_STOP	BIT(20)
#define H264_DMA_TX_START	BIT(21)
#define H264_DMA_RX_STOP	BIT(21)
#define H264_DMA_RX_START	BIT(22)
#define H264_DMA_TX_PARK	BIT(23)
#define H264_DMA_TX_RESET_AVAIL	BIT(24)
#define H264_DMA_RX_RESET_AVAIL	BIT(23)
#define H264_DMA_RX_DONE	BIT(1)
#define H264_DMA_RX_ERROR	(BIT(2) | BIT(3))
#define H264_DMA_REF_ADDR	0xa04
#define H264_DMA_REF_ROW_LENGTH	0xa08
#define H264_DMA_REF_LENGTH	0xa0c
#define H264_DMA_REF_INT_CLR	0xa1c
#define H264_DMA_REF_STATE	0xa28
#define H264_DMA_REF_RESET_AVAIL BIT(3)
#define H264_DMA_INTER_END0	0xb10
#define H264_DMA_INTER_END1	0xb18
#define H264_DMA_EXTER_END0	0xb24
#define H264_DMA_EXTER_END1	0xb2c
#define H264_DMA_COUNTER_RST	0xb50
#define H264_DMA_DB_COUNTERS	GENMASK(1, 0)
#define H264_DMA_DBTMP_COUNTER	BIT(2)
#define H264_DMA_REF_COUNTER	BIT(3)

#define H264_DESC_OWNER		BIT(31)
#define H264_DESC_EOF		BIT(30)
#define H264_DESC_2D		BIT(29)
#define H264_DESC_MODE1		BIT(29)
#define H264_DESC_V		GENMASK(13, 0)
#define H264_DESC_H_BLOCK	GENMASK(27, 14)
#define H264_DESC_H_FRAME	GENMASK(28, 14)

#define H264_MIN_DIM		80
#define H264_MAX_W		1920
#define H264_MAX_H		1088
#define H264_TIMEOUT_MS		500
#define H264_RESET_US		1000
#define H264_DB12_BYTES		256
#define H264_DB4_BYTES		128
#define H264_REF_ROWS		3
#define H264_REF_MB_BYTES	(H264_REF_ROWS * (H264_DB12_BYTES + H264_DB4_BYTES))

/* TRM ch.42 H.264 Encoder — 2D-DMA descriptor format (four words). */
struct h264_dma_desc {
	__le32 control;
	__le32 frame;
	__le32 buffer;
	__le32 next;
};

enum h264_desc_id {
	H264_RAW,
	H264_BITSTREAM,
	H264_REF,
	H264_DB12_TX,
	H264_DB12_RX,
	H264_DB4_TX,
	H264_DB4_RX,
	H264_DBTMP_TX,
	H264_DBTMP_RX,
	H264_NUM_DESCS,
};

struct h264_dma_buffer {
	void *cpu;
	dma_addr_t dma;
	size_t size;
	enum dma_data_direction direction;
};

struct p4_h264 {
	struct device *dev;
	void __iomem *core;
	void __iomem *dma;
	struct clk *clk;
	struct reset_control *reset;
	int irq;

	struct v4l2_device v4l2;
	struct video_device video;
	struct v4l2_m2m_dev *m2m;
	struct mutex lock;
	struct work_struct work;
	struct completion frame_done;
	struct p4_h264_ctx *running;
	bool disconnected;
	bool dma_fault;
	bool idr;
	int irq_error;
	u32 active_stream;
	atomic_t stream_ids;
	unsigned int mb_x;
	unsigned int mb_y;
	unsigned int max_width;
	dma_addr_t ref_dma;
	size_t ref_size;
	dma_addr_t dbtmp_dma;
	struct h264_dma_buffer raw;
	struct h264_dma_buffer bitstream;
	struct h264_dma_buffer workbuf;

	struct h264_dma_desc *descs;
	dma_addr_t descs_dma;
};

struct p4_h264_ctx {
	struct v4l2_fh fh;
	struct p4_h264 *h264;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_pix_format src_fmt;
	struct v4l2_pix_format dst_fmt;
	u32 qp;
	u32 qp_min;
	u32 qp_max;
	u32 gop_size;
	u32 frame_idx;
	u32 stream_id;
	u32 active_gop;
	u32 active_qp;
	unsigned int idr_pic_id;
};

static struct p4_h264_ctx *h264_ctx(struct file *file)
{
	return container_of(file->private_data, struct p4_h264_ctx, fh);
}

static void h264_bound_fmt(struct p4_h264_ctx *ctx, struct v4l2_pix_format *pix,
			   bool output)
{
	pix->width = round_up(clamp_t(u32, pix->width ?: 320,
				      H264_MIN_DIM, ctx->h264->max_width), 16);
	pix->height = round_up(clamp_t(u32, pix->height ?: 240,
				       H264_MIN_DIM, H264_MAX_H), 16);
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_REC709;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	pix->quantization = V4L2_QUANTIZATION_DEFAULT;
	pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;

	if (output) {
		if (pix->pixelformat != V4L2_PIX_FMT_NV12 &&
		    pix->pixelformat != V4L2_PIX_FMT_YUV420)
			pix->pixelformat = V4L2_PIX_FMT_NV12;
		pix->bytesperline = pix->width;
		pix->sizeimage = pix->width * pix->height * 3 / 2;
	} else {
		pix->pixelformat = V4L2_PIX_FMT_H264;
		pix->bytesperline = 0;
		pix->sizeimage = clamp_t(u32, pix->sizeimage ?: pix->width * pix->height,
					 SZ_64K, SZ_2M);
	}
}

struct h264_rbsp {
	u8 data[32];
	unsigned int bits;
};

static void h264_put_bits(struct h264_rbsp *rbsp, u32 value, unsigned int count)
{
	while (count--) {
		unsigned int bit = rbsp->bits++;

		if (value & BIT(count))
			rbsp->data[bit / 8] |= BIT(7 - bit % 8);
	}
}

static void h264_put_ue(struct h264_rbsp *rbsp, unsigned int value)
{
	unsigned int bits = fls(value + 1);

	h264_put_bits(rbsp, 0, bits - 1);
	h264_put_bits(rbsp, value + 1, bits);
}

static void h264_put_se(struct h264_rbsp *rbsp, int value)
{
	h264_put_ue(rbsp, value > 0 ? 2 * value - 1 : -2 * value);
}

static u8 *h264_write_parameter_set(u8 *out, u8 nal, struct h264_rbsp *rbsp)
{
	unsigned int i, zeros = 0;

	put_unaligned_be32(1, out);
	out += 4;
	*out++ = nal;
	h264_put_bits(rbsp, 1, 1); /* rbsp_stop_one_bit */
	for (i = 0; i < DIV_ROUND_UP(rbsp->bits, 8); i++) {
		u8 byte = rbsp->data[i];

		if (zeros == 2 && byte <= 3) {
			*out++ = 3;
			zeros = 0;
		}
		*out++ = byte;
		zeros = byte ? 0 : zeros + 1;
	}

	return out;
}

static u8 *h264_write_sps_pps(u8 *out, unsigned int mb_x, unsigned int mb_y,
			     unsigned int qp)
{
	struct h264_rbsp sps = {}, pps = {};

	h264_put_bits(&sps, 66, 8);	/* profile_idc: Baseline */
	h264_put_bits(&sps, 0xc0, 8);	/* constraint_set0/1_flag */
	h264_put_bits(&sps, 40, 8);	/* level_idc */
	h264_put_ue(&sps, 0);		/* seq_parameter_set_id */
	h264_put_ue(&sps, 4);		/* log2_max_frame_num_minus4 */
	h264_put_ue(&sps, 2);		/* pic_order_cnt_type */
	h264_put_ue(&sps, 1);		/* max_num_ref_frames */
	h264_put_bits(&sps, 0, 1);	/* gaps_in_frame_num_value_allowed_flag */
	h264_put_ue(&sps, mb_x - 1);
	h264_put_ue(&sps, mb_y - 1);
	h264_put_bits(&sps, 1, 1);	/* frame_mbs_only_flag */
	h264_put_bits(&sps, 0, 3);	/* direct_8x8_inference, cropping, VUI */
	out = h264_write_parameter_set(out, 0x67, &sps);

	h264_put_ue(&pps, 0);		/* pic_parameter_set_id */
	h264_put_ue(&pps, 0);		/* seq_parameter_set_id */
	h264_put_bits(&pps, 0, 2);	/* entropy_coding, bottom_field_pic_order */
	h264_put_ue(&pps, 0);		/* num_slice_groups_minus1 */
	h264_put_ue(&pps, 0);		/* num_ref_idx_l0_default_active_minus1 */
	h264_put_ue(&pps, 0);		/* num_ref_idx_l1_default_active_minus1 */
	h264_put_bits(&pps, 0, 3);	/* weighted_pred, weighted_bipred_idc */
	h264_put_se(&pps, (int)qp - 26);	/* pic_init_qp_minus26 */
	h264_put_se(&pps, 0);		/* pic_init_qs_minus26 */
	h264_put_se(&pps, 0);		/* chroma_qp_index_offset */
	h264_put_bits(&pps, 4, 3);	/* deblocking present, no constrained intra/redundant */
	return h264_write_parameter_set(out, 0x68, &pps);
}

static unsigned int h264_write_slice(struct p4_h264_ctx *ctx, u8 *out)
{
	struct h264_rbsp slice = {};
	bool idr = !ctx->frame_idx;

	/* TRM ch.42 — CAVLC inserts emulation prevention; replace this
	 * placeholder with the Annex B start code once RX4 has finished.
	 */
	put_unaligned_be32(U32_MAX, out);
	h264_put_bits(&slice, idr ? 0x65 : 0x41, 8);
	h264_put_ue(&slice, 0);		/* first_mb_in_slice */
	h264_put_ue(&slice, idr ? 7 : 5); /* slice_type */
	h264_put_ue(&slice, 0);		/* pic_parameter_set_id */
	h264_put_bits(&slice, ctx->frame_idx, 8);
	if (idr) {
		h264_put_ue(&slice, ctx->idr_pic_id);
		h264_put_bits(&slice, 0, 2); /* no_output_of_prior_pics, long_term_reference */
	} else {
		h264_put_bits(&slice, 0, 3); /* override, list modification, adaptive marking */
	}
	h264_put_se(&slice, 0);		/* slice_qp_delta */
	h264_put_ue(&slice, 0);		/* disable_deblocking_filter_idc */
	h264_put_se(&slice, 0);		/* slice_alpha_c0_offset_div2 */
	h264_put_se(&slice, 0);		/* slice_beta_offset_div2 */
	memcpy(out + 4, slice.data, DIV_ROUND_UP(slice.bits, 8));

	return 32 + slice.bits;
}

static unsigned int h264_program_slice(struct p4_h264 *h, const u8 *out,
				       unsigned int bits)
{
	unsigned int prefix = round_down(bits / 8, 8);
	unsigned int tail = bits / 8 - prefix;
	unsigned int i;
	u64 bytes = 0;

	/* H264_SLICE_HEADERx: complete bytes are left-aligned, followed by
	 * any partial byte via H264_SLICE_HEADER_REMAIN.
	 */
	for (i = 0; i < tail; i++)
		bytes |= (u64)out[prefix + i] << (56 - 8 * i);

	writel(lower_32_bits(bytes), h->core + H264_SLICE_HDR_BYTE0);
	writel(upper_32_bits(bytes), h->core + H264_SLICE_HDR_BYTE1);
	writel((bits % 8 ? out[prefix + tail] << 3 : 0) | bits % 8,
	       h->core + H264_SLICE_HDR_REMAIN);
	writel(tail, h->core + H264_SLICE_HDR_LEN);
	return prefix;
}

static void h264_pack_yuv(const struct v4l2_pix_format *pix, const u8 *src,
			  u8 *out)
{
	unsigned int w = pix->width, h = pix->height;
	const u8 *uv = src + w * h;
	unsigned int x, y;

	/* TRM ch.42 — single-stream YUV420 packs U/Y/Y on even lines
	 * and V/Y/Y on odd lines. TX0 reorders it into macroblocks.
	 */
	for (y = 0; y < h; y++) {
		const u8 *luma = src + y * w;
		const u8 *chroma;
		unsigned int step;

		if (pix->pixelformat == V4L2_PIX_FMT_NV12) {
			chroma = uv + y / 2 * w + (y & 1);
			step = 2;
		} else {
			chroma = uv + y / 2 * (w / 2) + (y & 1) * (w * h / 4);
			step = 1;
		}

		for (x = 0; x < w; x += 2) {
			*out++ = *chroma;
			*out++ = luma[x];
			*out++ = luma[x + 1];
			chroma += step;
		}
	}
}

static int h264_alloc_dma(struct p4_h264 *h, struct h264_dma_buffer *buf,
			  size_t size, enum dma_data_direction direction)
{
	size = PAGE_ALIGN(size);
	buf->cpu = alloc_pages_exact(size, GFP_KERNEL | __GFP_ZERO);
	if (!buf->cpu)
		return -ENOMEM;
	buf->dma = dma_map_single(h->dev, buf->cpu, size, direction);
	if (dma_mapping_error(h->dev, buf->dma)) {
		free_pages_exact(buf->cpu, size);
		buf->cpu = NULL;
		return -EIO;
	}
	buf->size = size;
	buf->direction = direction;
	return 0;
}

static void h264_free_buffers(struct p4_h264 *h)
{
	struct h264_dma_buffer *buffers[] = { &h->raw, &h->bitstream, &h->workbuf };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(buffers); i++) {
		struct h264_dma_buffer *buf = buffers[i];

		if (!buf->cpu)
			continue;
		dma_unmap_single(h->dev, buf->dma, buf->size, buf->direction);
		free_pages_exact(buf->cpu, buf->size);
		buf->cpu = NULL;
	}
	h->active_stream = 0;
}

static void h264_pulse_core(struct p4_h264 *h, u32 command)
{
	writel(readl(h->core + H264_SYS_CTRL) | command, h->core + H264_SYS_CTRL);
}

static int h264_dma_idle(struct p4_h264 *h)
{
	unsigned int i;
	u32 val;

	/* Stop the encoder first, then stop all peers before waiting for AXI. */
	h264_pulse_core(h, H264_SYS_RST_PULSE);
	for (i = 0; i < 3; i++) {
		void __iomem *conf = h->dma + H264_DMA_TX(i) + H264_DMA_CONF0;

		writel(readl(conf) | H264_DMA_CMD_DISABLE, conf);
	}
	for (i = 0; i < 6; i++) {
		void __iomem *conf = h->dma + H264_DMA_RX(i) + H264_DMA_CONF0;

		writel(readl(conf) | H264_DMA_CMD_DISABLE, conf);
	}
	for (i = 3; i < 5; i++)
		writel(H264_DMA_TX_STOP, h->dma + H264_DMA_TX(i) + H264_DMA_LINK_CONF);

	for (i = 0; i < 3; i++)
		if (readl_poll_timeout(h->dma + H264_DMA_TX(i) + H264_DMA_STATE,
				       val, val & H264_DMA_TX_RESET_AVAIL, 1, H264_RESET_US))
			return -ETIMEDOUT;
	for (i = 0; i < 5; i++)
		if (readl_poll_timeout(h->dma + H264_DMA_RX(i) + H264_DMA_STATE,
				       val, val & H264_DMA_RX_RESET_AVAIL, 1, H264_RESET_US))
			return -ETIMEDOUT;
	for (i = 3; i < 5; i++)
		if (readl_poll_timeout(h->dma + H264_DMA_TX(i) + H264_DMA_LINK_CONF,
				       val, val & H264_DMA_TX_PARK, 1, H264_RESET_US))
			return -ETIMEDOUT;
	return readl_poll_timeout(h->dma + H264_DMA_REF_STATE, val,
				  val & H264_DMA_REF_RESET_AVAIL, 1, H264_RESET_US);
}

static void h264_dma_configure(struct p4_h264 *h)
{
	unsigned int i;

	/* Set the same address windows and burst policy as h264_dma_hal_init(). */
	writel(U32_MAX, h->dma + H264_DMA_INTER_END0);
	writel(U32_MAX, h->dma + H264_DMA_INTER_END1);
	writel(U32_MAX, h->dma + H264_DMA_EXTER_END0);
	writel(U32_MAX, h->dma + H264_DMA_EXTER_END1);
	for (i = 0; i < 5; i++) {
		u32 conf = H264_DMA_BURST | H264_DMA_EOF_MODE;

		if (!i)
			conf |= H264_DMA_REORDER;
		writel(conf, h->dma + H264_DMA_TX(i) + H264_DMA_CONF0);
		writel(H264_DMA_BURST, h->dma + H264_DMA_RX(i) + H264_DMA_CONF0);
	}
	writel(H264_DMA_BURST, h->dma + H264_DMA_RX(5) + H264_DMA_CONF0);
}

static int h264_dma_reset_channel(struct p4_h264 *h, unsigned int ch,
				  bool rx)
{
	void __iomem *chan = h->dma + (rx ? H264_DMA_RX(ch) : H264_DMA_TX(ch));
	u32 avail = rx ? H264_DMA_RX_RESET_AVAIL : H264_DMA_TX_RESET_AVAIL;
	void __iomem *state = chan + H264_DMA_STATE;
	u32 conf = readl(chan + H264_DMA_CONF0) & ~H264_DMA_CMD_DISABLE;
	u32 val;
	int ret;

	if (rx && ch == 5) {
		avail = H264_DMA_REF_RESET_AVAIL;
		state = h->dma + H264_DMA_REF_STATE;
	} else {
		writel(rx ? H264_DMA_RX_STOP : H264_DMA_TX_STOP,
		       chan + H264_DMA_LINK_CONF);
	}

	writel(conf | H264_DMA_CMD_DISABLE, chan + H264_DMA_CONF0);
	ret = readl_poll_timeout_atomic(state, val, val & avail, 1, H264_RESET_US);
	if (ret)
		return ret;

	writel(conf | H264_DMA_CMD_DISABLE | H264_DMA_RST, chan + H264_DMA_CONF0);
	writel(conf | H264_DMA_CMD_DISABLE, chan + H264_DMA_CONF0);
	writel(conf, chan + H264_DMA_CONF0);
	return 0;
}

static int h264_dma_start(struct p4_h264 *h, unsigned int ch, bool rx)
{
	int ret = h264_dma_reset_channel(h, ch, rx);

	if (ret)
		return ret;
	if (rx)
		writel(H264_DMA_RX_START, h->dma + H264_DMA_RX(ch) + H264_DMA_LINK_CONF);
	else
		writel(H264_DMA_TX_START, h->dma + H264_DMA_TX(ch) + H264_DMA_LINK_CONF);
	return 0;
}

static int h264_dma_reconstruct(struct p4_h264 *h)
{
	int ret;

	writel(H264_DMA_TX_STOP, h->dma + H264_DMA_TX(3) + H264_DMA_LINK_CONF);
	writel(H264_DMA_TX_STOP, h->dma + H264_DMA_TX(4) + H264_DMA_LINK_CONF);
	ret = h264_dma_reset_channel(h, 5, true);
	if (ret)
		return ret;

	writel(H264_DMA_TX_START, h->dma + H264_DMA_TX(3) + H264_DMA_LINK_CONF);
	writel(H264_DMA_TX_START, h->dma + H264_DMA_TX(4) + H264_DMA_LINK_CONF);
	h264_pulse_core(h, H264_DMA_MOVE_START);
	return 0;
}

static irqreturn_t p4_h264_irq(int irq, void *data)
{
	struct p4_h264 *h = data;
	u32 st = readl(h->core + H264_INT_ST);
	int ret = 0;

	if (!st)
		return IRQ_NONE;

	writel(st, h->core + H264_INT_CLR);
	if (h->idr && (st & H264_REC_READY_INT))
		ret = h264_dma_reconstruct(h);
	if (!ret && h->idr && (st & H264_2MB_LINE_INT))
		ret = h264_dma_start(h, 1, false);
	if (ret || (st & H264_FRAME_DONE_INT)) {
		writel(0, h->core + H264_INT_ENA);
		h->irq_error = ret;
		complete(&h->frame_done);
	}
	return IRQ_HANDLED;
}

static dma_addr_t h264_desc_addr(struct p4_h264 *h, enum h264_desc_id id)
{
	return h->descs_dma + id * sizeof(*h->descs);
}

static void h264_desc_set(struct p4_h264 *h, enum h264_desc_id id, u32 control,
			  u32 frame, dma_addr_t buffer, dma_addr_t next)
{
	struct h264_dma_desc *desc = &h->descs[id];

	desc->frame = cpu_to_le32(frame);
	desc->buffer = cpu_to_le32(buffer);
	desc->next = cpu_to_le32(next);
	desc->control = cpu_to_le32(H264_DESC_OWNER | control);
}

static void h264_desc_linear(struct p4_h264 *h, enum h264_desc_id id,
			     dma_addr_t buf, size_t len, bool cyclic)
{
	u32 low = FIELD_GET(H264_DESC_V, len);
	u32 high = len >> 14;
	u32 control = H264_DESC_EOF | low;
	u32 frame = high;

	if (cyclic) {
		control |= FIELD_PREP(H264_DESC_H_BLOCK, low);
		frame |= FIELD_PREP(H264_DESC_H_FRAME, high);
	}

	h264_desc_set(h, id, control, frame, buf, cyclic ? h264_desc_addr(h, id) : 0);
}

static void h264_desc_2d(struct p4_h264 *h, enum h264_desc_id id,
			 dma_addr_t buf, unsigned int hb, unsigned int vb,
			 unsigned int ha, unsigned int va)
{
	u32 control = H264_DESC_2D | FIELD_PREP(H264_DESC_H_BLOCK, hb) | vb;
	dma_addr_t next = 0;

	if (id == H264_REF) {
		control |= H264_DESC_EOF;
		next = h264_desc_addr(h, id);
	}

	h264_desc_set(h, id, control, H264_DESC_MODE1 |
		      FIELD_PREP(H264_DESC_H_FRAME, ha) | va, buf, next);
}

static void h264_configure_reference(struct p4_h264 *h)
{
	unsigned int row12 = H264_DB12_BYTES * h->mb_x;
	unsigned int row4 = H264_DB4_BYTES * h->mb_x;
	size_t db12 = row12 * h->mb_y + row4;
	size_t db4 = row4 * (h->mb_y - 1);
	dma_addr_t buf = h->workbuf.dma;

	/* TRM ch.42 — TX1/RX5 share the reference block; TX3/RX0 and
	 * TX4/RX1 share deblock data. TX2/RX2 share the temporary row.
	 * The sequence follows esp_h264_enc_hw_cfg_dma_db_ref/dbtmp().
	 */
	h264_desc_2d(h, H264_REF, h->ref_dma, H264_DB12_BYTES, H264_REF_ROWS,
		      row12, H264_REF_ROWS);
	writel(h264_desc_addr(h, H264_REF), h->dma + H264_DMA_TX(1) + H264_DMA_LINK_ADDR);
	writel(h->ref_dma, h->dma + H264_DMA_REF_ADDR);
	writel(row4 << 16 | row12, h->dma + H264_DMA_REF_ROW_LENGTH);
	writel(H264_DB4_BYTES << 14 | H264_DB12_BYTES, h->dma + H264_DMA_REF_LENGTH);

	h264_desc_linear(h, H264_DB12_TX, buf, db12, true);
	h264_desc_linear(h, H264_DB12_RX, buf, db12, true);
	buf += db12;
	h264_desc_linear(h, H264_DB4_TX, buf, db4, true);
	h264_desc_linear(h, H264_DB4_RX, buf, db4, true);
	h264_desc_linear(h, H264_DBTMP_TX, h->dbtmp_dma, row4, true);
	h264_desc_linear(h, H264_DBTMP_RX, h->dbtmp_dma, row4, true);

	writel(h264_desc_addr(h, H264_DB12_TX), h->dma + H264_DMA_TX(3) + H264_DMA_LINK_ADDR);
	writel(h264_desc_addr(h, H264_DB12_RX), h->dma + H264_DMA_RX(0) + H264_DMA_LINK_ADDR);
	writel(h264_desc_addr(h, H264_DB4_TX), h->dma + H264_DMA_TX(4) + H264_DMA_LINK_ADDR);
	writel(h264_desc_addr(h, H264_DB4_RX), h->dma + H264_DMA_RX(1) + H264_DMA_LINK_ADDR);
	writel(h264_desc_addr(h, H264_DBTMP_TX), h->dma + H264_DMA_TX(2) + H264_DMA_LINK_ADDR);
	writel(h264_desc_addr(h, H264_DBTMP_RX), h->dma + H264_DMA_RX(2) + H264_DMA_LINK_ADDR);
}

static int h264_prepare_buffers(struct p4_h264 *h, const struct v4l2_pix_format *pix,
				unsigned int cap)
{
	unsigned int mb_x = pix->width / 16, mb_y = pix->height / 16;
	size_t db_size;
	int ret;

	if (h->raw.cpu && h->mb_x == mb_x && h->mb_y == mb_y && h->bitstream.size >= cap)
		return 0;

	if (h->raw.cpu) {
		ret = h264_dma_idle(h);
		if (ret) {
			h->dma_fault = true;
			return ret;
		}
		h264_free_buffers(h);
	}

	ret = h264_alloc_dma(h, &h->raw, pix->sizeimage, DMA_TO_DEVICE);
	if (ret)
		return ret;
	ret = h264_alloc_dma(h, &h->bitstream, cap, DMA_BIDIRECTIONAL);
	if (ret)
		goto fail;

	/* Only the 12-line and 4-line deblock buffers are in PSRAM. */
	db_size = mb_x * mb_y * (H264_DB12_BYTES + H264_DB4_BYTES);
	ret = h264_alloc_dma(h, &h->workbuf, db_size, DMA_BIDIRECTIONAL);
	if (ret)
		goto fail;

	h->mb_x = mb_x;
	h->mb_y = mb_y;
	h264_dma_configure(h);
	h264_configure_reference(h);
	return 0;

fail:
	h264_free_buffers(h);
	return ret;
}

static int h264_start_frame(struct p4_h264 *h, bool idr)
{
	static const struct {
		u8 ch;
		bool rx;
	} paths[] = { { 0, false }, { 0, true }, { 1, true }, { 4, true },
		      { 2, false }, { 2, true } };
	u32 counters = H264_DMA_DBTMP_COUNTER;
	unsigned int i;
	int ret;

	for (i = 0; i < 5; i++) {
		writel(U32_MAX, h->dma + H264_DMA_RX(i) + H264_DMA_INT_CLR);
		writel(U32_MAX, h->dma + H264_DMA_TX(i) + H264_DMA_INT_CLR);
	}
	writel(U32_MAX, h->dma + H264_DMA_REF_INT_CLR);
	writel(H264_GOP_INTS, h->core + H264_INT_CLR);

	if (idr)
		counters |= H264_DMA_DB_COUNTERS | H264_DMA_REF_COUNTER;
	writel(counters, h->dma + H264_DMA_COUNTER_RST);
	writel(0, h->dma + H264_DMA_COUNTER_RST);

	for (i = 0; i < ARRAY_SIZE(paths); i++) {
		ret = h264_dma_start(h, paths[i].ch, paths[i].rx);
		if (ret) {
			dev_err(h->dev, "DMA %s%u did not reset\n", paths[i].rx ? "RX" : "TX",
				paths[i].ch);
			return ret;
		}
	}

	if (idr)
		h264_pulse_core(h, H264_SYS_RST_PULSE);

	reinit_completion(&h->frame_done);
	h->idr = idr;
	h->irq_error = 0;
	writel(H264_GOP_INTS, h->core + H264_INT_ENA);
	h264_pulse_core(h, H264_FRAME_START);
	return 0;
}

static int h264_encode_frame(struct p4_h264_ctx *ctx, struct vb2_buffer *src,
			     struct vb2_buffer *dst, u32 *out_bytes)
{
	struct p4_h264 *h = ctx->h264;
	const struct v4l2_pix_format *pix = &ctx->src_fmt;
	void __iomem *rx4 = h->dma + H264_DMA_RX(4);
	u32 cap = ctx->dst_fmt.sizeimage, gop, qp, qp_min, qp_max;
	unsigned int bits, prefix, len;
	u32 status, coded;
	u8 *out, *slice, *dst_cpu;
	dma_addr_t dst_dma;
	bool idr;
	int ret;

	if (h->dma_fault)
		return -EIO;
	dst_cpu = vb2_plane_vaddr(dst, 0);
	if (!dst_cpu || !vb2_plane_vaddr(src, 0))
		return -EFAULT;
	ret = h264_prepare_buffers(h, pix, cap);
	if (ret)
		return ret;

	gop = READ_ONCE(ctx->gop_size);
	qp_min = READ_ONCE(ctx->qp_min);
	qp_max = max(qp_min, READ_ONCE(ctx->qp_max));
	qp = clamp(READ_ONCE(ctx->qp), qp_min, qp_max);
	if (h->active_stream != ctx->stream_id || gop != ctx->active_gop ||
	    qp != ctx->active_qp)
		ctx->frame_idx = 0;
	idr = !ctx->frame_idx;

	writel(FIELD_PREP(H264_GOP_NUM, gop), h->core + H264_GOP_CONF);
	writel(FIELD_PREP(H264_MB_X, h->mb_x) | FIELD_PREP(H264_MB_Y, h->mb_y),
	       h->core + H264_A_SYS_MB_RES);
	writel(FIELD_PREP(H264_DB_TMP_TRIGGER, h->mb_x / 2) | FIELD_PREP(H264_REC_TRIGGER, 4),
	       h->core + H264_A_SYS_CONF);
	writel(FIELD_PREP(H264_DECI_LUMA, 6) | FIELD_PREP(H264_DECI_CHROMA, 7),
	       h->core + H264_A_DECI_SCORE);
	writel(FIELD_PREP(H264_A_QP, qp), h->core + H264_A_RC_CONF0);
	writel(FIELD_PREP(H264_A_QP_MIN, qp_min) | FIELD_PREP(H264_A_QP_MAX, qp_max),
	       h->core + H264_A_RC_CONF1);

	dma_sync_single_for_cpu(h->dev, h->raw.dma, h->raw.size, h->raw.direction);
	h264_pack_yuv(pix, vb2_plane_vaddr(src, 0), h->raw.cpu);
	dma_sync_single_for_device(h->dev, h->raw.dma, h->raw.size, h->raw.direction);

	dma_sync_single_for_cpu(h->dev, h->bitstream.dma, h->bitstream.size,
				h->bitstream.direction);
	out = h->bitstream.cpu;
	slice = idr ? h264_write_sps_pps(out, h->mb_x, h->mb_y, qp) : out;
	bits = (slice - out) * 8 + h264_write_slice(ctx, slice);
	prefix = h264_program_slice(h, out, bits);
	dma_sync_single_for_device(h->dev, h->bitstream.dma, h->bitstream.size,
				   h->bitstream.direction);

	h264_desc_2d(h, H264_RAW, h->raw.dma, 64, 16, pix->width, pix->height);
	h264_desc_linear(h, H264_BITSTREAM, h->bitstream.dma + prefix, cap - prefix, false);
	dma_wmb();
	writel(h264_desc_addr(h, H264_RAW), h->dma + H264_DMA_TX(0) + H264_DMA_LINK_ADDR);
	writel(h264_desc_addr(h, H264_BITSTREAM), rx4 + H264_DMA_LINK_ADDR);

	ret = h264_start_frame(h, idr);
	if (ret)
		goto fail;
	if (!wait_for_completion_timeout(&h->frame_done, msecs_to_jiffies(H264_TIMEOUT_MS))) {
		ret = -ETIMEDOUT;
		goto fail;
	}
	if (h->irq_error) {
		ret = h->irq_error;
		goto fail;
	}

	coded = readl(h->core + H264_FRAME_CODE_LEN);
	len = FIELD_GET(H264_CODE_LENGTH, coded);
	if ((readl(h->core + H264_DEBUG_INFO1) & H264_BS_OVERFLOW) || len > cap - prefix) {
		ret = -ENOSPC;
		goto fail;
	}
	ret = readl_poll_timeout(rx4 + H264_DMA_INT_RAW, status,
				 status & (H264_DMA_RX_DONE | H264_DMA_RX_ERROR),
				 1, H264_RESET_US);
	if (ret || !len || (status & H264_DMA_RX_ERROR)) {
		ret = ret ?: -EIO;
		goto fail;
	}

	dma_sync_single_for_cpu(h->dev, h->bitstream.dma, h->bitstream.size,
				h->bitstream.direction);
	put_unaligned_be32(1, slice);
	*out_bytes = prefix + len;
	/* vb2 uses streaming mappings on no-MMU P4. Publish the CPU copy
	 * before vb2 transfers the capture queue's mapping back to userspace.
	 */
	dst_dma = vb2_dma_contig_plane_dma_addr(dst, 0);
	dma_sync_single_for_cpu(h->dev, dst_dma, *out_bytes, DMA_BIDIRECTIONAL);
	memcpy(dst_cpu, out, *out_bytes);
	dma_sync_single_for_device(h->dev, dst_dma, *out_bytes, DMA_BIDIRECTIONAL);
	if (idr)
		ctx->idr_pic_id ^= 1;
	ctx->frame_idx = (ctx->frame_idx + 1) % gop;
	ctx->active_qp = qp;
	ctx->active_gop = gop;
	h->active_stream = ctx->stream_id;
	return 0;

fail:
	writel(0, h->core + H264_INT_ENA);
	synchronize_irq(h->irq);
	dev_err_ratelimited(h->dev, "encode failed (%d), core %#x TX0 %#x RX4 %#x\n",
			    ret, readl(h->core + H264_INT_RAW),
			    readl(h->dma + H264_DMA_TX(0) + H264_DMA_INT_RAW),
			    readl(rx4 + H264_DMA_INT_RAW));
	h->active_stream = 0;
	if (h264_dma_idle(h)) {
		h->dma_fault = true;
		dev_err(h->dev, "could not drain encoder DMA\n");
	} else {
		h264_dma_configure(h);
	}
	return ret;
}

static void h264_worker(struct work_struct *work)
{
	struct p4_h264 *h = container_of(work, struct p4_h264, work);
	struct p4_h264_ctx *ctx = h->running;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);
	u32 out_bytes = 0;
	int ret = -ENODEV;

	if (!READ_ONCE(h->disconnected))
		ret = h264_encode_frame(ctx, &src->vb2_buf, &dst->vb2_buf, &out_bytes);
	vb2_set_plane_payload(&dst->vb2_buf, 0, ret ? 0 : out_bytes);
	if (!ret) {
		v4l2_m2m_buf_copy_metadata(src, dst, false);
		dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
				V4L2_BUF_FLAG_BFRAME);
		dst->flags |= h->idr ? V4L2_BUF_FLAG_KEYFRAME : V4L2_BUF_FLAG_PFRAME;
	}
	v4l2_m2m_buf_done_and_job_finish(h->m2m, m2m,
					 ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

static void h264_run(void *data)
{
	struct p4_h264_ctx *ctx = data;

	ctx->h264->running = ctx;
	schedule_work(&ctx->h264->work);
}

static const struct v4l2_m2m_ops h264_m2m_ops = {
	.device_run = h264_run,
};

static int h264_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct p4_h264_ctx *ctx = container_of(ctrl->handler, struct p4_h264_ctx, ctrls);

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP:
		WRITE_ONCE(ctx->qp, ctrl->val);
		return 0;
	case V4L2_CID_MPEG_VIDEO_H264_MIN_QP:
		if (ctrl->val > READ_ONCE(ctx->qp_max))
			return -ERANGE;
		WRITE_ONCE(ctx->qp_min, ctrl->val);
		return 0;
	case V4L2_CID_MPEG_VIDEO_H264_MAX_QP:
		if (ctrl->val < READ_ONCE(ctx->qp_min))
			return -ERANGE;
		WRITE_ONCE(ctx->qp_max, ctrl->val);
		return 0;
	case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
		WRITE_ONCE(ctx->gop_size, ctrl->val);
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ctrl_ops h264_ctrl_ops = {
	.s_ctrl = h264_s_ctrl,
};

static int h264_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	struct p4_h264 *h = video_drvdata(file);

	strscpy(cap->driver, "esp32p4-h264", sizeof(cap->driver));
	strscpy(cap->card, "ESP32-P4 H.264 Encoder", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s", dev_name(h->dev));
	return 0;
}

static int h264_enum_fmt_out(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	if (f->index == 0)
		f->pixelformat = V4L2_PIX_FMT_NV12;
	else if (f->index == 1)
		f->pixelformat = V4L2_PIX_FMT_YUV420;
	else
		return -EINVAL;
	return 0;
}

static int h264_enum_fmt_cap(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_H264;
	return 0;
}

static int h264_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct p4_h264_ctx *ctx = h264_ctx(file);

	f->fmt.pix = V4L2_TYPE_IS_OUTPUT(f->type) ? ctx->src_fmt : ctx->dst_fmt;
	return 0;
}

static int h264_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct p4_h264_ctx *ctx = h264_ctx(file);

	if (!V4L2_TYPE_IS_OUTPUT(f->type)) {
		f->fmt.pix.width = ctx->src_fmt.width;
		f->fmt.pix.height = ctx->src_fmt.height;
	}
	h264_bound_fmt(ctx, &f->fmt.pix, V4L2_TYPE_IS_OUTPUT(f->type));
	return 0;
}

static int h264_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct p4_h264_ctx *ctx = h264_ctx(file);

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)))
		return -EBUSY;
	h264_try_fmt(file, fh, f);
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		if (vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)) &&
		    (ctx->dst_fmt.width != f->fmt.pix.width ||
		     ctx->dst_fmt.height != f->fmt.pix.height))
			return -EBUSY;

		ctx->src_fmt = f->fmt.pix;
		ctx->dst_fmt.width = f->fmt.pix.width;
		ctx->dst_fmt.height = f->fmt.pix.height;
	} else {
		ctx->dst_fmt = f->fmt.pix;
	}
	return 0;
}

static int h264_reqbufs(struct file *file, void *fh, struct v4l2_requestbuffers *req)
{
	if (req->count && req->memory == V4L2_MEMORY_MMAP)
		req->flags |= V4L2_MEMORY_FLAG_NON_COHERENT;
	return v4l2_m2m_ioctl_reqbufs(file, fh, req);
}

static const struct v4l2_ioctl_ops h264_ioctl_ops = {
	.vidioc_querycap = h264_querycap,
	.vidioc_enum_fmt_vid_out = h264_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap = h264_enum_fmt_cap,
	.vidioc_g_fmt_vid_out = h264_g_fmt,
	.vidioc_g_fmt_vid_cap = h264_g_fmt,
	.vidioc_try_fmt_vid_out = h264_try_fmt,
	.vidioc_try_fmt_vid_cap = h264_try_fmt,
	.vidioc_s_fmt_vid_out = h264_s_fmt,
	.vidioc_s_fmt_vid_cap = h264_s_fmt,
	.vidioc_reqbufs = h264_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
};

static int h264_queue_setup(struct vb2_queue *q, unsigned int *nbuf,
			    unsigned int *nplanes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	struct p4_h264_ctx *ctx = vb2_get_drv_priv(q);
	u32 sz = V4L2_TYPE_IS_OUTPUT(q->type) ? ctx->src_fmt.sizeimage
					      : ctx->dst_fmt.sizeimage;

	if (*nplanes)
		return *nplanes == 1 && sizes[0] >= sz ? 0 : -EINVAL;
	*nplanes = 1;
	sizes[0] = sz;
	return 0;
}

static int h264_buf_prepare(struct vb2_buffer *vb)
{
	struct p4_h264_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	u32 sz = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) ? ctx->src_fmt.sizeimage
							  : ctx->dst_fmt.sizeimage;

	if (vb2_plane_size(vb, 0) < sz ||
	    (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) && vb2_get_plane_payload(vb, 0) < sz))
		return -EINVAL;
	return 0;
}

static void h264_buf_queue(struct vb2_buffer *vb)
{
	struct p4_h264_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void h264_stop_streaming(struct vb2_queue *q)
{
	struct p4_h264_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *buf;

	ctx->frame_idx = 0;
	for (;;) {
		buf = V4L2_TYPE_IS_OUTPUT(q->type) ?
			v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx) :
			v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!buf)
			break;
		v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops h264_vb2_ops = {
	.queue_setup = h264_queue_setup,
	.buf_prepare = h264_buf_prepare,
	.buf_queue = h264_buf_queue,
	.stop_streaming = h264_stop_streaming,
};

static int h264_queue_init(void *data, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct p4_h264_ctx *ctx = data;
	int ret;

	*src = (struct vb2_queue) {
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT,
		.io_modes = VB2_MMAP,
		.drv_priv = ctx,
		.buf_struct_size = sizeof(struct v4l2_m2m_buffer),
		.ops = &h264_vb2_ops,
		.mem_ops = &vb2_dma_contig_memops,
		.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY,
		.lock = &ctx->h264->lock,
		.dev = ctx->h264->dev,
		.allow_cache_hints = 1,
	};
	*dst = *src;
	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst->bidirectional = 1;
	ret = vb2_queue_init(src);
	if (ret)
		return ret;
	return vb2_queue_init(dst);
}

static int h264_open(struct file *file)
{
	struct p4_h264 *h = video_drvdata(file);
	struct p4_h264_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->h264 = h;
	ctx->stream_id = atomic_inc_return(&h->stream_ids);
	ctx->qp = 26;
	ctx->qp_min = 16;
	ctx->qp_max = 40;
	ctx->gop_size = 30;
	ctx->src_fmt.width = 320;
	ctx->src_fmt.height = 240;
	ctx->src_fmt.pixelformat = V4L2_PIX_FMT_NV12;
	h264_bound_fmt(ctx, &ctx->src_fmt, true);
	ctx->dst_fmt.width = ctx->src_fmt.width;
	ctx->dst_fmt.height = ctx->src_fmt.height;
	h264_bound_fmt(ctx, &ctx->dst_fmt, false);

	v4l2_ctrl_handler_init(&ctx->ctrls, 4);
	v4l2_ctrl_new_std(&ctx->ctrls, &h264_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP, 0, 51, 1, 26);
	v4l2_ctrl_new_std(&ctx->ctrls, &h264_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_MIN_QP, 0, 51, 1, 16);
	v4l2_ctrl_new_std(&ctx->ctrls, &h264_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_MAX_QP, 0, 51, 1, 40);
	v4l2_ctrl_new_std(&ctx->ctrls, &h264_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_GOP_SIZE, 1, 255, 1, 30);
	if (ctx->ctrls.error) {
		ret = ctx->ctrls.error;
		goto err_ctrl;
	}

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ctx->fh.ctrl_handler = &ctx->ctrls;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(h->m2m, ctx, h264_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		v4l2_fh_exit(&ctx->fh);
		goto err_ctrl;
	}
	file->private_data = &ctx->fh;
	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_ctrl:
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);
	return ret;
}

static int h264_release(struct file *file)
{
	struct p4_h264_ctx *ctx = h264_ctx(file);

	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations h264_fops = {
	.owner = THIS_MODULE,
	.open = h264_open,
	.release = h264_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
#ifndef CONFIG_MMU
	.get_unmapped_area = v4l2_m2m_get_unmapped_area,
#endif
};

static void h264_unmap_reference(void *data)
{
	struct p4_h264 *h = data;

	dma_unmap_phys(h->dev, h->ref_dma, h->ref_size, DMA_BIDIRECTIONAL,
		       DMA_ATTR_SKIP_CPU_SYNC);
}

static int h264_init_internal_dma(struct p4_h264 *h)
{
	struct device *dev = h->dev;
	struct resource ref;
	unsigned int max_mb_x;
	int ret;

	/* TRM ch.42 H.264 Encoder — TX1/RX5 and TX2/RX2 issue AXI
	 * transactions on the internal-memory port. A reference ring row
	 * includes 16x16 luma and two 8x8 chroma blocks.
	 */
	ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &ref);
	if (ret)
		return dev_err_probe(dev, ret, "missing internal reference SRAM\n");

	h->ref_size = resource_size(&ref);
	max_mb_x = min_t(unsigned int, H264_MAX_W / 16, h->ref_size / H264_REF_MB_BYTES);
	if (!IS_ALIGNED(ref.start, 16) || max_mb_x < H264_MIN_DIM / 16)
		return dev_err_probe(dev, -EINVAL, "invalid reference SRAM region\n");

	h->max_width = max_mb_x * 16;
	h->ref_dma = dma_map_phys(dev, ref.start, h->ref_size, DMA_BIDIRECTIONAL,
				 DMA_ATTR_SKIP_CPU_SYNC);
	if (dma_mapping_error(dev, h->ref_dma))
		return dev_err_probe(dev, -EIO, "could not map reference SRAM\n");

	ret = devm_add_action_or_reset(dev, h264_unmap_reference, h);
	if (ret)
		return ret;

	if (!dmam_alloc_coherent(dev, H264_DB4_BYTES * max_mb_x, &h->dbtmp_dma, GFP_KERNEL))
		return dev_err_probe(dev, -ENOMEM, "could not allocate deblock SRAM\n");

	return 0;
}

static int p4_h264_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct p4_h264 *h;
	int ret;

	h = devm_kzalloc(dev, sizeof(*h), GFP_KERNEL);
	if (!h)
		return -ENOMEM;
	h->dev = dev;
	mutex_init(&h->lock);
	init_completion(&h->frame_done);
	INIT_WORK(&h->work, h264_worker);
	platform_set_drvdata(pdev, h);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	h->core = devm_platform_ioremap_resource_byname(pdev, "core");
	if (IS_ERR(h->core))
		return PTR_ERR(h->core);
	h->dma = devm_platform_ioremap_resource_byname(pdev, "dma");
	if (IS_ERR(h->dma))
		return PTR_ERR(h->dma);
	h->clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(h->clk))
		return PTR_ERR(h->clk);
	h->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(h->reset))
		return PTR_ERR(h->reset);
	ret = reset_control_reset(h->reset);
	if (ret)
		return ret;

	ret = h264_init_internal_dma(h);
	if (ret)
		return ret;

	h->descs = dmam_alloc_coherent(dev, H264_NUM_DESCS * sizeof(*h->descs),
				       &h->descs_dma, GFP_KERNEL);
	if (!h->descs)
		return -ENOMEM;

	h->irq = platform_get_irq(pdev, 0);
	if (h->irq < 0)
		return h->irq;
	ret = devm_request_irq(dev, h->irq, p4_h264_irq, 0, dev_name(dev), h);
	if (ret)
		return ret;

	writel(H264_CLOCK_ENABLE, h->core + H264_CONF);
	writel(0, h->core + H264_INT_ENA);
	writel(H264_GOP_INTS, h->core + H264_INT_CLR);

	ret = v4l2_device_register(dev, &h->v4l2);
	if (ret)
		return ret;
	h->m2m = v4l2_m2m_init(&h264_m2m_ops);
	if (IS_ERR(h->m2m)) {
		ret = PTR_ERR(h->m2m);
		goto err_v4l2;
	}
	h->video = (struct video_device) {
		.name = "esp32p4-h264",
		.vfl_dir = VFL_DIR_M2M,
		.fops = &h264_fops,
		.ioctl_ops = &h264_ioctl_ops,
		.release = video_device_release_empty,
		.v4l2_dev = &h->v4l2,
		.lock = &h->lock,
		.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING,
	};
	video_set_drvdata(&h->video, h);
	ret = video_register_device(&h->video, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_m2m;

	dev_info(dev, "registered H.264 encoder /dev/%s (max width %u)\n",
		 video_device_node_name(&h->video), h->max_width);
	return 0;

err_m2m:
	v4l2_m2m_release(h->m2m);
err_v4l2:
	v4l2_device_unregister(&h->v4l2);
	return ret;
}

static void p4_h264_remove(struct platform_device *pdev)
{
	struct p4_h264 *h = platform_get_drvdata(pdev);

	WRITE_ONCE(h->disconnected, true);
	v4l2_m2m_suspend(h->m2m);
	flush_work(&h->work);
	if (h->raw.cpu && !h264_dma_idle(h))
		h264_free_buffers(h);
	video_unregister_device(&h->video);
	v4l2_m2m_release(h->m2m);
	v4l2_device_unregister(&h->v4l2);
}

static const struct of_device_id p4_h264_match[] = {
	{ .compatible = "espressif,esp32p4-h264" },
	{ }
};
MODULE_DEVICE_TABLE(of, p4_h264_match);

static struct platform_driver p4_h264_driver = {
	.probe = p4_h264_probe,
	.remove = p4_h264_remove,
	.driver = {
		.name = "esp32p4-h264",
		.of_match_table = p4_h264_match,
	},
};
module_platform_driver(p4_h264_driver);

MODULE_DESCRIPTION("ESP32-P4 V4L2 M2M H.264 encoder driver");
MODULE_LICENSE("GPL");
