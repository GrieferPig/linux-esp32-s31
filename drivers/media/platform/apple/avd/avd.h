/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef APPLE_AVD_H
#define APPLE_AVD_H

#include <linux/dma-mapping.h>
#include <linux/mutex.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include <media/media-device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>

#define AVD_NAME		"apple-avd"
#define AVD_MIN_DIM		64
#define AVD_MAX_WIDTH		1920
#define AVD_MAX_HEIGHT		1088
#define AVD_MAX_BITSTREAM	SZ_8M
#define AVD_MAX_SLICES		600
#define AVD_MAX_TILES		2048
#define AVD_MAX_REFS		8
#define AVD_FRAME_SIZE		0x41940
#define AVD_SLICE_BASE		0x2ba0
#define AVD_SLICE_SIZE		156
#define AVD_TILE_BASE		0x19940
#define AVD_TILE_SIZE		40
#define AVD_TILE_BANK_SIZE	(AVD_TILE_SIZE * AVD_MAX_TILES)

struct platform_device;

struct avd_variant {
	u32 fw_offset;
	u32 fw_size;
	u32 fw_version;
	u8 fw_hash[32];
};

struct avd_mem {
	void *cpu;
	dma_addr_t dma;
	size_t size;
};

struct avd_dev {
	struct device *dev;
	const struct avd_variant *variant;
	const struct firmware *fw;
	void __iomem *control;
	void __iomem *dma;
	void __iomem *cpu;
	void __iomem *decoder;
	void __iomem *reset;
	phys_addr_t dma_base;
	bool running;
	u32 frame_id;

	struct media_device media;
	struct v4l2_device v4l2;
	struct video_device video;
	struct v4l2_m2m_dev *m2m;
	struct mutex lock; /* file operations and vb2 queues */
};

struct avd_surface {
	struct avd_mem mem;
	u64 timestamp;
	u32 ctb;
	s32 poc;
	bool valid;
};

struct avd_ctx {
	struct v4l2_fh fh;
	struct avd_dev *avd;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *sps;
	struct v4l2_ctrl *pps;
	struct v4l2_ctrl *decode;
	struct v4l2_ctrl *slices;
	struct v4l2_ctrl *entries;
	bool has_entries;
	struct v4l2_ctrl *scaling;
	struct v4l2_pix_format_mplane src_fmt;
	struct v4l2_pix_format_mplane dst_fmt;
	struct work_struct work;
	struct avd_mem params;
	struct avd_mem scratch;
	struct avd_surface dpb[AVD_MAX_REFS + 1];
	u32 src_sequence;
	u32 dst_sequence;
};

extern const struct avd_variant avd_t8015;

int avd_hw_init(struct avd_dev *avd, struct platform_device *pdev);
void avd_hw_remove(struct avd_dev *avd);
int avd_hw_suspend(struct device *dev);
int avd_hw_decode(struct avd_ctx *ctx);

int avd_hevc_decode(struct avd_ctx *ctx, struct vb2_v4l2_buffer *src,
		    struct vb2_v4l2_buffer *dst);
void avd_hevc_stop(struct avd_ctx *ctx);

#endif
