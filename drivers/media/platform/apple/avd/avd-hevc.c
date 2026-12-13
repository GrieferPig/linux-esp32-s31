// SPDX-License-Identifier: GPL-2.0-only
/*
 * AVD1 HEVC frame parameters. A picture starts with a fixed parameter
 * block, two scaling lists, then slice records and two banks of entry
 * points. The first word of each record belongs to the DMA engine.
 */

#include <linux/align.h>
#include <linux/bitfield.h>
#include <linux/dma-buf.h>
#include <linux/unaligned.h>

#include <media/videobuf2-dma-contig.h>

#include "avd.h"

#define SPS(s, name)	(!!((s)->flags & V4L2_HEVC_SPS_FLAG_##name))
#define PPS(p, name)	(!!((p)->flags & V4L2_HEVC_PPS_FLAG_##name))
#define SLICE(s, name)	(!!((s)->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_##name))

#define AVD_FIFO_SIZE		SZ_8M
#define AVD_WEIGHT_COUNT	24

static_assert(AVD_SLICE_BASE + AVD_SLICE_SIZE * AVD_MAX_SLICES == AVD_TILE_BASE);
static_assert(AVD_TILE_BASE + 2 * AVD_TILE_BANK_SIZE == AVD_FRAME_SIZE);

/* Compressed reference data, the two metadata planes and collocated motion. */
struct avd_layout {
	u32 y_size;
	u32 uv_size;
	u32 y_meta_size;
	u32 uv_meta_size;
	u32 meta_stride;
	u32 mv_stride;
	u32 mv_offset;
	u32 size;
};

struct avd_picture {
	const struct v4l2_ctrl_hevc_sps *sps;
	const struct v4l2_ctrl_hevc_pps *pps;
	const struct v4l2_ctrl_hevc_decode_params *decode;
	const struct v4l2_ctrl_hevc_slice_params *slices;
	const u32 *entries;
	u32 nslices;
	u32 nentries;
	u32 width;
	u32 height;
	u32 ctb;
	u32 cols;
	u32 rows;
	bool wpp;
	struct avd_layout layout;
	struct avd_surface *refs[AVD_MAX_REFS];
	struct avd_surface *out;
	unsigned long in_use;
	u8 *data;
};

static void avd_mem_free(struct avd_ctx *ctx, struct avd_mem *mem)
{
	if (!mem->cpu)
		return;
	dma_free_coherent(ctx->avd->dev, mem->size, mem->cpu, mem->dma);
	*mem = (struct avd_mem){};
}

static int avd_alloc(struct avd_ctx *ctx, struct avd_mem *mem, size_t size)
{
	if (mem->size >= size)
		return 0;

	avd_mem_free(ctx, mem);
	mem->cpu = dma_alloc_coherent(ctx->avd->dev, size, &mem->dma, GFP_KERNEL);
	if (!mem->cpu)
		return -ENOMEM;
	mem->size = size;
	return 0;
}

void avd_hevc_stop(struct avd_ctx *ctx)
{
	unsigned int i;

	avd_mem_free(ctx, &ctx->params);
	avd_mem_free(ctx, &ctx->scratch);
	for (i = 0; i < ARRAY_SIZE(ctx->dpb); i++) {
		avd_mem_free(ctx, &ctx->dpb[i].mem);
		ctx->dpb[i].valid = false;
	}
}

static int avd_check_picture(struct avd_ctx *ctx, struct avd_picture *pic)
{
	const struct v4l2_ctrl_hevc_sps *sps = pic->sps;
	const struct v4l2_ctrl_hevc_pps *pps = pic->pps;
	u32 min_cb = sps->log2_min_luma_coding_block_size_minus3 + 3;
	u32 max_cb = min_cb + sps->log2_diff_max_min_luma_coding_block_size;
	u32 min_tb = sps->log2_min_luma_transform_block_size_minus2 + 2;
	u32 max_tb = min_tb + sps->log2_diff_max_min_luma_transform_block_size;

	pic->width = sps->pic_width_in_luma_samples;
	pic->height = sps->pic_height_in_luma_samples;
	if (pic->width != ctx->src_fmt.width || pic->height != ctx->src_fmt.height ||
	    max_cb < 4 || max_cb > 6 || min_tb >= min_cb || max_tb > 5 || max_tb > max_cb ||
	    !IS_ALIGNED(pic->width, BIT(min_cb)) || !IS_ALIGNED(pic->height, BIT(min_cb)) ||
	    sps->max_transform_hierarchy_depth_inter > max_cb - min_tb ||
	    sps->max_transform_hierarchy_depth_intra > max_cb - min_tb ||
	    pps->diff_cu_qp_delta_depth > max_cb - min_cb ||
	    pps->log2_parallel_merge_level_minus2 > max_cb - 2 ||
	    !pic->nslices || pic->nslices > AVD_MAX_SLICES)
		return -EINVAL;

	if (sps->chroma_format_idc != 1 || sps->bit_depth_luma_minus8 ||
	    sps->bit_depth_chroma_minus8 || SPS(sps, SEPARATE_COLOUR_PLANE) ||
	    SPS(sps, PCM_ENABLED) || SPS(sps, SCALING_LIST_ENABLED) ||
	    PPS(pps, TILES_ENABLED) || pic->decode->num_active_dpb_entries > AVD_MAX_REFS)
		return -EOPNOTSUPP;

	pic->ctb = BIT(max_cb);
	pic->cols = DIV_ROUND_UP(pic->width, pic->ctb);
	pic->rows = DIV_ROUND_UP(pic->height, pic->ctb);
	pic->wpp = PPS(pps, ENTROPY_CODING_SYNC_ENABLED) && pic->rows > 1;
	return 0;
}

static void avd_layout(struct avd_picture *pic)
{
	struct avd_layout *l = &pic->layout;
	u32 pixels = ALIGN(pic->width, 64) * ALIGN(pic->height, 64);
	u32 blocks = pic->ctb / 16;

	/*
	 * The data channels take a base and an exclusive end. Give each
	 * plane room for two bytes per sample including edge blocks.
	 * Metadata uses 128-byte units, with an extra unit at each edge.
	 */
	l->y_size = pixels * 2;
	l->uv_size = pixels;
	l->meta_stride = pic->width / 64 + 1;
	l->y_meta_size = l->meta_stride * (pic->height / 64 + 1) * 128;
	l->uv_meta_size = l->meta_stride * (pic->height / 128 + 1) * 128;
	l->mv_stride = ALIGN(pic->cols * blocks * blocks * 16, 128);
	l->mv_offset = l->y_size + l->uv_size + l->y_meta_size + l->uv_meta_size;
	l->size = l->mv_offset + l->mv_stride * pic->rows;
}

static int avd_find_references(struct avd_ctx *ctx, struct avd_picture *pic)
{
	const struct v4l2_ctrl_hevc_decode_params *dp = pic->decode;
	unsigned int i, j;

	/*
	 * The exported NV12 buffers contain display pixels. Keep the decoder's
	 * own representation private and match references by the timestamp
	 * from the capture buffer. Retain every entry in the current DPB.
	 */
	for (i = 0; i < dp->num_active_dpb_entries; i++) {
		const struct v4l2_hevc_dpb_entry *entry = &dp->dpb[i];

		if (entry->field_pic)
			return -EOPNOTSUPP;
		for (j = 0; j < ARRAY_SIZE(ctx->dpb); j++) {
			struct avd_surface *ref = &ctx->dpb[j];

			if (ref->valid && ref->timestamp == entry->timestamp &&
			    ref->poc == entry->pic_order_cnt_val && ref->ctb == pic->ctb) {
				pic->refs[i] = ref;
				pic->in_use |= BIT(j);
				break;
			}
		}
		if (!pic->refs[i])
			return -ENOENT;
	}

	/* Leave existing references intact until the whole request is valid. */
	for (j = 0; j < ARRAY_SIZE(ctx->dpb); j++) {
		if (pic->in_use & BIT(j))
			continue;
		pic->out = &ctx->dpb[j];
		if (!pic->out->valid)
			break;
	}
	return 0;
}

static void avd_write(u8 *data, u32 offset, u32 value)
{
	put_unaligned_le32(value, data + offset);
}

static void avd_write_plane(u8 *data, u32 offset, u32 addr, u32 size)
{
	avd_write(data, offset, addr);
	avd_write(data, offset + 4, size);
}

static void avd_write_output(struct avd_picture *pic, u32 display, u32 stride, u32 height)
{
	const struct avd_layout *l = &pic->layout;
	u32 y = pic->out->mem.dma;
	u32 uv = y + l->y_size;
	u32 meta = uv + l->uv_size;
	u8 *d = pic->data;

	avd_write_plane(d, 0x88, y, l->y_size);
	avd_write_plane(d, 0x90, meta, l->y_meta_size);
	avd_write_plane(d, 0x98, uv, l->uv_size);
	avd_write_plane(d, 0xa0, meta + l->y_meta_size, l->uv_meta_size);
	avd_write(d, 0xa8, l->meta_stride | l->meta_stride << 16);

	avd_write_plane(d, 0xac, display, stride * height);
	avd_write_plane(d, 0xb4, display + stride * height, stride * height / 2);
	avd_write_plane(d, 0x1d8, y + l->mv_offset, l->mv_stride);
	avd_write(d, 0xb84, 7);
	avd_write(d, 0xb88, 7);
	avd_write(d, 0xb8c, 7);
	avd_write(d, 0xb90, stride);
	avd_write(d, 0xb94, stride);
}

static void avd_write_refs(struct avd_picture *pic)
{
	const struct v4l2_ctrl_hevc_decode_params *dp = pic->decode;
	const struct avd_layout *l = &pic->layout;
	u8 *d = pic->data;
	unsigned int i;

	if (!dp->num_active_dpb_entries)
		return;

	avd_write(d, 0xbc, dp->num_active_dpb_entries);
	for (i = 0; i < dp->num_active_dpb_entries; i++) {
		const struct v4l2_hevc_dpb_entry *entry = &dp->dpb[i];
		u32 delta = (u32)dp->pic_order_cnt_val - entry->pic_order_cnt_val;
		u32 y = pic->refs[i]->mem.dma;
		u32 uv = y + l->y_size;
		u32 meta = uv + l->uv_size;

		avd_write(d, 0xc0 + 4 * i, (delta & 0xffff) |
			  (entry->flags & V4L2_HEVC_DPB_ENTRY_LONG_TERM_REFERENCE ? BIT(16) : 0));
		avd_write(d, 0xe0 + 4 * i, y);
		avd_write(d, 0x104 + 4 * i, meta);
		avd_write(d, 0x128 + 4 * i, uv);
		avd_write(d, 0x14c + 4 * i, meta + l->y_meta_size);
	}
	avd_write(d, 0x100, l->y_size);
	avd_write(d, 0x124, l->y_meta_size);
	avd_write(d, 0x148, l->uv_size);
	avd_write(d, 0x16c, l->uv_meta_size);
	avd_write(d, 0x170, l->meta_stride | l->meta_stride << 16);
}

static int avd_write_scratch(struct avd_ctx *ctx, struct avd_picture *pic)
{
	u32 cols = DIV_ROUND_UP(pic->width, 16);
	u32 size = 2 * AVD_FIFO_SIZE + ALIGN(20 * cols, 128) + ALIGN(32 * cols, 128) +
		   ALIGN(128 * cols, 128) + ALIGN(36 * cols, 128);
	u8 *d = pic->data;
	u32 base;
	int ret;

	ret = avd_alloc(ctx, &ctx->scratch, size);
	if (ret)
		return ret;

	base = ctx->scratch.dma;
	avd_write(d, 0x174, base);
	avd_write(d, 0x178, base + AVD_FIFO_SIZE);
	avd_write(d, 0x17c, AVD_FIFO_SIZE);
	avd_write(d, 0x180, AVD_FIFO_SIZE);
	base += 2 * AVD_FIFO_SIZE;
	avd_write_plane(d, 0x184, base, 20 * cols);
	base += ALIGN(20 * cols, 128);
	avd_write_plane(d, 0x1e8, base, 32 * cols);
	base += ALIGN(32 * cols, 128);
	avd_write(d, 0x23c, base);
	avd_write(d, 0x28c, 128 * cols);
	base += ALIGN(128 * cols, 128);
	avd_write(d, 0x2dc, base);
	avd_write(d, 0x32c, 36 * cols);
	return 0;
}

static u32 avd_chroma_qp(int cb, int cr)
{
	return (cb & 31) << 5 | (cr & 31);
}

static void avd_write_header(struct avd_picture *pic, u32 frame_id)
{
	const struct v4l2_ctrl_hevc_sps *sps = pic->sps;
	const struct v4l2_ctrl_hevc_pps *pps = pic->pps;
	u32 min_cb = sps->log2_min_luma_coding_block_size_minus3;
	u32 max_cb = min_cb + sps->log2_diff_max_min_luma_coding_block_size;
	u32 min_tb = sps->log2_min_luma_transform_block_size_minus2;
	u32 max_tb = min_tb + sps->log2_diff_max_min_luma_transform_block_size;
	u32 qp_depth = PPS(pps, CU_QP_DELTA_ENABLED) ? pps->diff_cu_qp_delta_depth : 0;
	u8 *d = pic->data;

	avd_write(d, 0x08, 0x10);
	avd_write(d, 0x0c, frame_id);
	avd_write(d, 0x10, frame_id);
	avd_write(d, 0x14, 0xdeadcafe);
	avd_write(d, 0x18, pic->nslices << 16 | 0x101);
	avd_write(d, 0x20, AVD_TILE_BASE);
	avd_write(d, 0x24, AVD_TILE_BASE + AVD_TILE_BANK_SIZE);

	/* Dimensions are expressed in eight-pixel units, minus one. */
	avd_write(d, 0x28, (pic->width / 8 - 1) | (pic->height / 8 - 1) << 16);
	avd_write(d, 0x2c, sps->chroma_format_idc << 24 | min_cb << 13 | max_cb << 11 |
		  min_tb << 9 | max_tb << 7 | sps->max_transform_hierarchy_depth_inter << 4 |
		  sps->max_transform_hierarchy_depth_intra << 1 | SPS(sps, AMP_ENABLED));
	avd_write(d, 0x34, BIT(3) | SPS(sps, STRONG_INTRA_SMOOTHING_ENABLED) << 9);

	avd_write(d, 0x4c, pic->wpp);
	avd_write(d, 0x50, BIT(19));
	avd_write(d, 0x54, SPS(sps, SPS_TEMPORAL_MVP_ENABLED) << 21 |
		  PPS(pps, SIGN_DATA_HIDING_ENABLED) << 20 |
		  PPS(pps, CONSTRAINED_INTRA_PRED) << 19 |
		  PPS(pps, TRANSFORM_SKIP_ENABLED) << 18 |
		  PPS(pps, CU_QP_DELTA_ENABLED) << 17 | (max_cb - qp_depth) << 15 |
		  PPS(pps, TRANSQUANT_BYPASS_ENABLED) << 14 |
		  PPS(pps, ENTROPY_CODING_SYNC_ENABLED) << 12 |
		  pps->log2_parallel_merge_level_minus2 << 9 | max_cb << 3);
	avd_write(d, 0x58, avd_chroma_qp(pps->pps_cb_qp_offset, pps->pps_cr_qp_offset));

	/* One tile, with column and row boundaries in coding tree blocks. */
	avd_write(d, 0xb24, 1 | BIT(16));
	put_unaligned_le16(pic->cols, d + 0xb2a);
	put_unaligned_le16(pic->rows, d + 0xb54);
}

static u32 avd_weight(unsigned int list, unsigned int ref, unsigned int plane,
		      int weight, int offset)
{
	return plane << 30 | list << 29 | ref << 25 |
	       (weight & 0x1ff) << 16 | (offset & 0xffff);
}

static int avd_write_weights(const struct avd_picture *pic,
			     const struct v4l2_ctrl_hevc_slice_params *sl, u8 *d)
{
	const struct v4l2_hevc_pred_weight_table *wp = &sl->pred_weight_table;
	bool pred = PPS(pic->pps, WEIGHTED_PRED);
	bool bipred = PPS(pic->pps, WEIGHTED_BIPRED);
	int y = wp->luma_log2_weight_denom;
	int uv = y + wp->delta_chroma_log2_weight_denom;
	u32 ctrl = pred << 7 | bipred << 6;
	unsigned int n = 0, list, i, j;

	if ((sl->slice_type != V4L2_HEVC_SLICE_TYPE_P || !pred) &&
	    (sl->slice_type != V4L2_HEVC_SLICE_TYPE_B || !bipred)) {
		avd_write(d, 32, ctrl);
		return 0;
	}

	if (y > 7 || uv < 0 || uv > 7)
		return -EINVAL;
	ctrl |= y << 3 | uv;

	for (list = 0; list <= (sl->slice_type == V4L2_HEVC_SLICE_TYPE_B); list++) {
		const s8 *dy = list ? wp->delta_luma_weight_l1 : wp->delta_luma_weight_l0;
		const s8 *oy = list ? wp->luma_offset_l1 : wp->luma_offset_l0;
		const s8 (*duv)[2] = list ? wp->delta_chroma_weight_l1 :
					    wp->delta_chroma_weight_l0;
		const s8 (*ouv)[2] = list ? wp->chroma_offset_l1 : wp->chroma_offset_l0;
		unsigned int last = list ? sl->num_ref_idx_l1_active_minus1 :
					   sl->num_ref_idx_l0_active_minus1;

		for (i = 0; i <= last; i++) {
			if (dy[i] || oy[i]) {
				if (n == AVD_WEIGHT_COUNT)
					return -EINVAL;
				avd_write(d, 36 + n++ * 4,
					  avd_weight(list, i, 1, (1 << y) + dy[i], oy[i]));
			}
			if (!duv[i][0] && !duv[i][1] && !ouv[i][0] && !ouv[i][1])
				continue;
			if (n + 2 > AVD_WEIGHT_COUNT)
				return -EINVAL;
			for (j = 0; j < 2; j++)
				avd_write(d, 36 + n++ * 4,
					  avd_weight(list, i, 2 + j, (1 << uv) + duv[i][j],
						     ouv[i][j]));
		}
	}
	avd_write(d, 32, ctrl | ((1U << n) - 1) << 8);
	avd_write(d, 132, n);
	return 0;
}

static int avd_write_lists(struct avd_picture *pic,
			   const struct v4l2_ctrl_hevc_slice_params *sl,
			   u8 *d, u32 *flags)
{
	bool b = sl->slice_type == V4L2_HEVC_SLICE_TYPE_B;
	bool temporal = SLICE(sl, SLICE_TEMPORAL_MVP_ENABLED);
	bool from_l1 = b && !SLICE(sl, COLLOCATED_FROM_L0);
	unsigned int list, i, collocated;

	if (sl->slice_type == V4L2_HEVC_SLICE_TYPE_I)
		return 0;

	if (sl->five_minus_max_num_merge_cand > 4 ||
	    sl->num_ref_idx_l0_active_minus1 >= 15 ||
	    (b && sl->num_ref_idx_l1_active_minus1 >= 15))
		return -EINVAL;
	*flags |= (5 - sl->five_minus_max_num_merge_cand) << 1 |
		  (temporal && from_l1) << 4 | SLICE(sl, CABAC_INIT) << 5 |
		  (b && !SLICE(sl, MVD_L1_ZERO)) << 6 |
		  sl->num_ref_idx_l0_active_minus1 << 11 | temporal << 15;
	if (b)
		*flags |= sl->num_ref_idx_l1_active_minus1 << 7;

	for (list = 0; list <= b; list++) {
		const u8 *refs = list ? sl->ref_idx_l1 : sl->ref_idx_l0;
		u32 last = list ? sl->num_ref_idx_l1_active_minus1 :
				  sl->num_ref_idx_l0_active_minus1;
		u32 indices[2] = {};

		for (i = 0; i <= last; i++) {
			if (refs[i] >= pic->decode->num_active_dpb_entries)
				return -EINVAL;
			indices[i / 8] |= (u32)refs[i] << (4 * (i % 8));
		}
		avd_write(d, 136 + 8 * list, indices[0]);
		avd_write(d, 140 + 8 * list, indices[1]);
	}
	if (!temporal)
		return 0;
	if (!SPS(pic->sps, SPS_TEMPORAL_MVP_ENABLED) ||
	    sl->collocated_ref_idx > (from_l1 ? sl->num_ref_idx_l1_active_minus1 :
						sl->num_ref_idx_l0_active_minus1))
		return -EINVAL;
	collocated = (from_l1 ? sl->ref_idx_l1 : sl->ref_idx_l0)[sl->collocated_ref_idx];
	*flags |= BIT(18);
	avd_write(d, 152, pic->refs[collocated]->mem.dma + pic->layout.mv_offset);
	return 0;
}

static int avd_write_slice(struct avd_picture *pic, unsigned int index, u32 addr, u32 len)
{
	const struct v4l2_ctrl_hevc_slice_params *sl = &pic->slices[index];
	const struct v4l2_ctrl_hevc_pps *pps = pic->pps;
	u8 *d = pic->data + AVD_SLICE_BASE + index * AVD_SLICE_SIZE;
	int cb = pps->pps_cb_qp_offset + sl->slice_cb_qp_offset;
	int cr = pps->pps_cr_qp_offset + sl->slice_cr_qp_offset;
	int qp = 26 + pps->init_qp_minus26 + sl->slice_qp_delta;
	u32 flags = sl->slice_type << 16;
	int ret;

	if (sl->slice_type > V4L2_HEVC_SLICE_TYPE_I || sl->colour_plane_id ||
	    sl->pic_struct != V4L2_HEVC_SEI_PIC_STRUCT_FRAME ||
	    SLICE(sl, DEPENDENT_SLICE_SEGMENT) || SLICE(sl, USE_INTEGER_MV) ||
	    qp < 0 || qp > 51 || abs(cb) > 12 || abs(cr) > 12)
		return -EINVAL;

	ret = avd_write_lists(pic, sl, d, &flags);
	if (ret)
		return ret;
	ret = avd_write_weights(pic, sl, d);
	if (ret)
		return ret;

	avd_write(d, 4, flags);
	avd_write(d, 8, qp << 10 | avd_chroma_qp(cb, cr));
	avd_write(d, 12, SLICE(sl, SLICE_SAO_CHROMA) << 6 |
		  SLICE(sl, SLICE_SAO_LUMA) << 7 | (sl->slice_tc_offset_div2 & 15) << 8 |
		  (sl->slice_beta_offset_div2 & 15) << 12 |
		  !SLICE(sl, SLICE_DEBLOCKING_FILTER_DISABLED) << 16 |
		  SLICE(sl, SLICE_LOOP_FILTER_ACROSS_SLICES_ENABLED) << 17 | BIT(18));
	avd_write(d, 16, sl->slice_segment_addr % pic->cols |
		  (sl->slice_segment_addr / pic->cols) << 12);
	avd_write_plane(d, 24, addr, len);
	return 0;
}

/*
 * A record describes a CABAC substream. Both the slice number and the
 * entry number within the bank are local to this picture. WPP alternates
 * banks on CTB rows. Each record names the transitions at both its ends.
 */
#define AVD_NEW_SLICE		BIT(1)
#define AVD_NEW_ROW		BIT(3)
#define AVD_BOUNDARY		GENMASK(3, 0)
#define AVD_LAST_SLICE		BIT(17)
#define AVD_LAST_TILE		BIT(18)
#define AVD_LAST_ROW		BIT(19)

struct avd_entries {
	u8 *prev;
	u32 flags;
	u32 index;
	u16 count[2];
};

static int avd_write_entries(struct avd_picture *pic, struct avd_entries *es,
			     unsigned int index, u32 addr, u32 len)
{
	const struct v4l2_ctrl_hevc_slice_params *sl = &pic->slices[index];
	u32 start = sl->slice_segment_addr;
	u32 total = pic->cols * pic->rows;
	bool last = index + 1 == pic->nslices;
	u32 stop = last ? total : pic->slices[index + 1].slice_segment_addr;
	u32 row, expected, i;

	if ((!index && start) || start >= stop || stop > total)
		return -EINVAL;
	row = start / pic->cols;
	expected = pic->wpp ? (stop - 1) / pic->cols - row : 0;
	if (sl->num_entry_point_offsets != expected ||
	    expected > pic->nentries - es->index)
		return -EINVAL;

	for (i = 0; i <= expected; i++, row++) {
		unsigned int bank = pic->wpp ? row & 1 : 0;
		u32 ctb = i ? row * pic->cols : start;
		u32 size = len;
		u32 transition;
		u8 *d;

		if (i < expected) {
			size = pic->entries[es->index++];
			if (!size || size >= len)
				return -EINVAL;
		}
		if (es->count[bank] >= AVD_MAX_TILES)
			return -EINVAL;
		d = pic->data + AVD_TILE_BASE + bank * AVD_TILE_BANK_SIZE +
		    es->count[bank] * AVD_TILE_SIZE;

		transition = i ? 0 : AVD_NEW_SLICE;
		if (pic->wpp && !(ctb % pic->cols))
			transition |= AVD_NEW_ROW;
		if (es->prev)
			avd_write(es->prev, 16, es->flags | transition);
		else
			transition = AVD_BOUNDARY;

		avd_write(d, 4, bank << 16 | es->count[bank]);
		avd_write(d, 8, row << 16 | index);
		avd_write(d, 12, transition << 16);
		avd_write_plane(d, 20, addr, size);
		avd_write(d, 28, ctb);
		avd_write(d, 32, start);
		avd_write(d, 36, total - 1);
		es->prev = d;
		es->flags = AVD_LAST_TILE;
		if (last)
			es->flags |= AVD_LAST_SLICE;
		if (pic->wpp && row + 2 >= pic->rows)
			es->flags |= AVD_LAST_ROW;
		es->count[bank]++;
		addr += size;
		len -= size;
	}
	return 0;
}

static int avd_slice_offset(const u8 *nal, u32 bytes,
			    const struct v4l2_ctrl_hevc_slice_params *sl, u32 header,
			    u32 *offset)
{
	u32 prefix, end = header, zeros = 0, i;

	if (bytes < 7 || nal[0] || nal[1])
		return -EINVAL;
	if (nal[2] == 1)
		prefix = 3;
	else if (!nal[2] && nal[3] == 1)
		prefix = 4;
	else
		return -EINVAL;

	if (sl->nal_unit_type > 31 || nal[prefix] != sl->nal_unit_type << 1 ||
	    !(nal[prefix + 1] & 7) || nal[prefix + 1] & 0xf8)
		return -EINVAL;
	if (end < prefix + 3 || end >= bytes)
		return -EINVAL;

	/* V4L2 gives the RBSP header length. The buffer still contains EPBs. */
	for (i = prefix + 2; i < end; i++) {
		if (zeros >= 2 && nal[i] == 3) {
			if (++end >= bytes)
				return -EINVAL;
			zeros = 0;
		} else {
			zeros = nal[i] ? 0 : zeros + 1;
		}
	}
	*offset = end;
	return 0;
}

static int avd_write_slices(struct avd_picture *pic, const u8 *src, u32 addr, u32 len)
{
	struct avd_entries es = {};
	u32 consumed = 0, total = 0;
	bool payload_only;
	unsigned int i;

	/*
	 * A full slice size includes its start code and header, with the
	 * header length relative to this slice. libva-v4l2-request instead
	 * supplies only the payload size and an absolute data offset.
	 * Select one convention for the entire picture. In either case each
	 * slice must start with its own NAL and consume the buffer exactly.
	 */
	for (i = 0; i < pic->nslices; i++) {
		u32 bits = pic->slices[i].bit_size;

		if (!bits || (bits & 7) || bits / 8 > len - total)
			return -EINVAL;
		total += bits / 8;
	}
	payload_only = total != len;

	for (i = 0; i < pic->nslices; i++) {
		const struct v4l2_ctrl_hevc_slice_params *sl = &pic->slices[i];
		u32 bytes = sl->bit_size / 8;
		u32 header = sl->data_byte_offset;
		u32 offset;
		int ret;

		if (bytes > len)
			return -EINVAL;
		if (payload_only) {
			if (header < consumed || header - consumed > len - bytes)
				return -EINVAL;
			header -= consumed;
			bytes += header;
		}
		ret = avd_slice_offset(src, bytes, sl, header, &offset);
		if (ret)
			return ret;
		ret = avd_write_slice(pic, i, addr + offset, bytes - offset);
		if (ret)
			return ret;
		ret = avd_write_entries(pic, &es, i, addr + offset, bytes - offset);
		if (ret)
			return ret;
		src += bytes;
		addr += bytes;
		consumed += bytes;
		len -= bytes;
	}

	if (len || es.index != pic->nentries)
		return -EINVAL;
	avd_write(es.prev, 16, AVD_LAST_SLICE | AVD_LAST_TILE | AVD_LAST_ROW | AVD_BOUNDARY);
	avd_write(pic->data, 0x1c, es.count[0] | (u32)es.count[1] << 16);
	return 0;
}

static int avd_prepare_bitstream(struct avd_picture *pic, struct vb2_buffer *vb)
{
	struct dma_buf *dbuf = vb->planes[0].dbuf;
	u32 offset = vb->planes[0].data_offset;
	u32 used = vb2_get_plane_payload(vb, 0);
	u32 dma = vb2_dma_contig_plane_dma_addr(vb, 0);
	const u8 *src;
	int ret, err;

	if (offset >= used || used > AVD_MAX_BITSTREAM)
		return -EINVAL;
	if (dbuf) {
		ret = dma_buf_begin_cpu_access(dbuf, DMA_FROM_DEVICE);
		if (ret)
			return ret;
	}

	src = vb2_plane_vaddr(vb, 0);
	if (src)
		ret = avd_write_slices(pic, src + offset, dma + offset, used - offset);
	else
		ret = -EFAULT;

	if (dbuf) {
		err = dma_buf_end_cpu_access(dbuf, DMA_FROM_DEVICE);
		if (!ret)
			ret = err;
	}
	return ret;
}

static int avd_prepare_picture(struct avd_ctx *ctx, struct avd_picture *pic,
			       struct vb2_buffer *src, struct vb2_buffer *dst)
{
	int ret;

	/* Requests can resize dynamic controls. Pin them only while packing. */
	guard(mutex)(ctx->ctrls.lock);
	pic->sps = ctx->sps->p_cur.p_hevc_sps;
	pic->pps = ctx->pps->p_cur.p_hevc_pps;
	pic->decode = ctx->decode->p_cur.p;
	pic->slices = ctx->slices->p_cur.p_hevc_slice_params;
	pic->nslices = ctx->slices->elems;
	if (ctx->has_entries) {
		pic->entries = ctx->entries->p_cur.p_u32;
		pic->nentries = ctx->entries->elems;
	}

	ret = avd_check_picture(ctx, pic);
	if (ret)
		return ret;
	avd_layout(pic);
	ret = avd_find_references(ctx, pic);
	if (ret)
		return ret;

	ret = avd_alloc(ctx, &ctx->params, AVD_FRAME_SIZE);
	if (ret)
		return ret;
	pic->data = ctx->params.cpu;
	memset(pic->data, 0, AVD_FRAME_SIZE);

	avd_write_header(pic, ctx->avd->frame_id + 1);
	avd_write_refs(pic);
	ret = avd_prepare_bitstream(pic, src);
	if (ret)
		return ret;
	ret = avd_write_scratch(ctx, pic);
	if (ret)
		return ret;

	pic->out->valid = false;
	ret = avd_alloc(ctx, &pic->out->mem, pic->layout.size);
	if (ret)
		return ret;
	avd_write_output(pic, vb2_dma_contig_plane_dma_addr(dst, 0),
			 ctx->dst_fmt.plane_fmt[0].bytesperline, ctx->dst_fmt.height);
	pic->out->timestamp = dst->timestamp;
	pic->out->poc = pic->decode->pic_order_cnt_val;
	pic->out->ctb = pic->ctb;
	return 0;
}

int avd_hevc_decode(struct avd_ctx *ctx, struct vb2_v4l2_buffer *src,
		    struct vb2_v4l2_buffer *dst)
{
	struct avd_picture pic = {};
	unsigned int i;
	int ret;

	ret = avd_prepare_picture(ctx, &pic, &src->vb2_buf, &dst->vb2_buf);
	if (ret)
		return ret;

	ret = avd_hw_decode(ctx);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(ctx->dpb); i++)
		if (!(pic.in_use & BIT(i)))
			ctx->dpb[i].valid = false;
	pic.out->valid = true;
	return 0;
}
