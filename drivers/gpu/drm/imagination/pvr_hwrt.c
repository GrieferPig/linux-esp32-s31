// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright (c) 2023 Imagination Technologies Ltd. */

#include "pvr_apple.h"
#include "pvr_free_list.h"
#include "pvr_hwrt.h"
#include "pvr_gem.h"
#include "pvr_rogue_cr_defs_client.h"
#include "pvr_rogue_fwif.h"

#include <drm/drm_gem.h>
#include <linux/bitops.h>
#include <linux/math.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/wait_bit.h>
#include <linux/xarray.h>
#include <uapi/drm/pvr_drm.h>

static_assert(ROGUE_FWIF_NUM_RTDATAS == 2);
static_assert(ROGUE_FWIF_NUM_GEOMDATAS == 1);
static_assert(ROGUE_FWIF_NUM_RTDATA_FREELISTS == 2);

/*
 * struct pvr_rt_mtile_info - Render target macrotile information
 */
struct pvr_rt_mtile_info {
	u32 mtile_x[3];
	u32 mtile_y[3];
	u32 tile_max_x;
	u32 tile_max_y;
	u32 tile_size_x;
	u32 tile_size_y;
	u32 num_tiles_x;
	u32 num_tiles_y;
};

/* Size of Shadow Render Target Cache entry */
#define SRTC_ENTRY_SIZE sizeof(u32)
/* Size of Renders Accumulation Array entry */
#define RAA_ENTRY_SIZE sizeof(u32)

static int
hwrt_init_kernel_structure(struct pvr_file *pvr_file,
			   struct drm_pvr_ioctl_create_hwrt_dataset_args *args,
			   struct pvr_hwrt_dataset *hwrt)
{
	struct pvr_device *pvr_dev = pvr_file->pvr_dev;
	u32 local_pages;
	int err;

	hwrt->pvr_dev = pvr_dev;
	hwrt->max_rts = args->layers;
	hwrt->width = args->width;
	hwrt->height = args->height;
	hwrt->samples = args->samples;

	/* Get pointers to the free lists */
	for (int i = 0; i < ARRAY_SIZE(hwrt->free_lists); i++) {
		hwrt->free_lists[i] = pvr_free_list_lookup(pvr_file,  args->free_list_handles[i]);
		if (!hwrt->free_lists[i]) {
			err = -EINVAL;
			goto err_put_free_lists;
		}
	}

	/*
	 * On a chip that allocates the parameter manager's pages itself, a
	 * free list never holds pages (pvr_apple_free_list_has_pages()); its
	 * initial size is how many a render may take.
	 */
	local_pages = hwrt->free_lists[ROGUE_FW_LOCAL_FREELIST]->current_pages;
	if (pvr_device_is_apple(pvr_dev) && !pvr_apple_free_list_has_pages(pvr_dev))
		local_pages = hwrt->free_lists[ROGUE_FW_LOCAL_FREELIST]->initial_num_pages;

	if (local_pages < pvr_get_free_list_min_pages(pvr_dev)) {
		err = -EINVAL;
		goto err_put_free_lists;
	}

	return 0;

err_put_free_lists:
	for (int i = 0; i < ARRAY_SIZE(hwrt->free_lists); i++) {
		pvr_free_list_put(hwrt->free_lists[i]);
		hwrt->free_lists[i] = NULL;
	}

	return err;
}

static void
hwrt_fini_kernel_structure(struct pvr_hwrt_dataset *hwrt)
{
	for (int i = 0; i < ARRAY_SIZE(hwrt->free_lists); i++) {
		pvr_free_list_put(hwrt->free_lists[i]);
		hwrt->free_lists[i] = NULL;
	}
}

static void
hwrt_fini_common_fw_structure(struct pvr_hwrt_dataset *hwrt)
{
	if (hwrt->common_fw_obj)
		pvr_fw_object_destroy(hwrt->common_fw_obj);
}

static int
get_cr_isp_mtile_size_val(struct pvr_device *pvr_dev, u32 samples,
			  struct pvr_rt_mtile_info *info, u32 *value_out)
{
	u32 x = info->mtile_x[0];
	u32 y = info->mtile_y[0];
	u32 samples_per_pixel;
	int err;

	err = PVR_FEATURE_VALUE(pvr_dev, isp_samples_per_pixel, &samples_per_pixel);
	if (err)
		return err;

	if (samples_per_pixel == 1) {
		if (samples >= 4)
			x <<= 1;
		if (samples >= 2)
			y <<= 1;
	} else if (samples_per_pixel == 2) {
		if (samples >= 8)
			x <<= 1;
		if (samples >= 4)
			y <<= 1;
	} else if (samples_per_pixel == 4) {
		if (samples >= 8)
			y <<= 1;
	} else {
		WARN(true, "Unsupported ISP samples per pixel value");
		return -EINVAL;
	}

	*value_out = ((x << ROGUE_CR_ISP_MTILE_SIZE_X_SHIFT) & ~ROGUE_CR_ISP_MTILE_SIZE_X_CLRMSK) |
		     ((y << ROGUE_CR_ISP_MTILE_SIZE_Y_SHIFT) & ~ROGUE_CR_ISP_MTILE_SIZE_Y_CLRMSK);

	return 0;
}

static int
get_cr_multisamplectl_val(u32 samples, bool y_flip, u64 *value_out)
{
	static const struct {
		u8 x[8];
		u8 y[8];
	} sample_positions[4] = {
		/* 1 sample */
		{
			.x = { 8 },
			.y = { 8 },
		},
		/* 2 samples */
		{
			.x = { 12, 4 },
			.y = { 12, 4 },
		},
		/* 4 samples */
		{
			.x = { 6, 14, 2, 10 },
			.y = { 2, 6, 10, 14 },
		},
		/* 8 samples */
		{
			.x = { 9, 7, 13, 5, 3, 1, 11, 15 },
			.y = { 5, 11, 9, 3, 13, 7, 15, 1 },
		},
	};
	const int idx = fls(samples) - 1;
	u64 value = 0;

	if (idx < 0 || idx > 3)
		return -EINVAL;

	for (u32 i = 0; i < 8; i++) {
		value |= ((u64)sample_positions[idx].x[i]) << (i * 8);
		if (y_flip)
			value |= (((u64)(16 - sample_positions[idx].y[i]) & 0xf)) << (i * 8 + 4);
		else
			value |= ((u64)sample_positions[idx].y[i]) << (i * 8 + 4);
	}

	*value_out = value;

	return 0;
}

static int
get_cr_te_aa_val(struct pvr_device *pvr_dev, u32 samples, u32 *value_out)
{
	u32 samples_per_pixel;
	u32 value = 0;
	int err = 0;

	err = PVR_FEATURE_VALUE(pvr_dev, isp_samples_per_pixel, &samples_per_pixel);
	if (err)
		return err;

	switch (samples_per_pixel) {
	case 1:
		if (samples >= 2)
			value |= ROGUE_CR_TE_AA_Y_EN;
		if (samples >= 4)
			value |= ROGUE_CR_TE_AA_X_EN;
		break;
	case 2:
		if (samples >= 2)
			value |= ROGUE_CR_TE_AA_X2_EN;
		if (samples >= 4)
			value |= ROGUE_CR_TE_AA_Y_EN;
		if (samples >= 8)
			value |= ROGUE_CR_TE_AA_X_EN;
		break;
	case 4:
		if (samples >= 2)
			value |= ROGUE_CR_TE_AA_X2_EN;
		if (samples >= 4)
			value |= ROGUE_CR_TE_AA_Y2_EN;
		if (samples >= 8)
			value |= ROGUE_CR_TE_AA_Y_EN;
		break;
	default:
		WARN(true, "Unsupported ISP samples per pixel value");
		return -EINVAL;
	}

	*value_out = value;

	return 0;
}

static void
hwrtdata_common_init(void *cpu_ptr, void *priv)
{
	struct pvr_hwrt_dataset *hwrt = priv;

	memcpy(cpu_ptr, &hwrt->common, sizeof(hwrt->common));
}

int
pvr_hwrt_compute_tile_regs(struct pvr_device *pvr_dev,
			   u32 width, u32 height, u32 samples,
			   u32 tile_size_x, u32 tile_size_y,
			   struct pvr_hwrt_tile_regs *out)
{
	struct pvr_rt_mtile_info info = {
		.tile_size_x = tile_size_x,
		.tile_size_y = tile_size_y,
		.num_tiles_x = DIV_ROUND_UP(width, tile_size_x),
		.num_tiles_y = DIV_ROUND_UP(height, tile_size_y),
	};
	int err;

	if (PVR_HAS_FEATURE(pvr_dev, simple_parameter_format_version)) {
		u32 parameter_format;

		err = PVR_FEATURE_VALUE(pvr_dev, simple_parameter_format_version,
					&parameter_format);
		if (WARN_ON(err))
			return err;

		WARN_ON(parameter_format != 2);

		/*
		 * Set up 16 macrotiles with a multiple of 2x2 tiles per macrotile, which is
		 * aligned to a tile group.
		 */
		info.mtile_x[0] = DIV_ROUND_UP(info.num_tiles_x, 8) * 2;
		info.mtile_y[0] = DIV_ROUND_UP(info.num_tiles_y, 8) * 2;
		info.mtile_x[1] = 0;
		info.mtile_y[1] = 0;
		info.mtile_x[2] = 0;
		info.mtile_y[2] = 0;
		info.tile_max_x = round_up(info.num_tiles_x, 2) - 1;
		info.tile_max_y = round_up(info.num_tiles_y, 2) - 1;
	} else {
		/* Set up 16 macrotiles with a multiple of 4x4 tiles per macrotile. */
		info.mtile_x[0] = round_up(DIV_ROUND_UP(info.num_tiles_x, 4), 4);
		info.mtile_y[0] = round_up(DIV_ROUND_UP(info.num_tiles_y, 4), 4);
		info.mtile_x[1] = info.mtile_x[0] * 2;
		info.mtile_y[1] = info.mtile_y[0] * 2;
		info.mtile_x[2] = info.mtile_x[0] * 3;
		info.mtile_y[2] = info.mtile_y[0] * 3;
		info.tile_max_x = info.num_tiles_x - 1;
		info.tile_max_y = info.num_tiles_y - 1;
	}

	out->mtile_stride = info.mtile_x[0] * info.mtile_y[0];
	out->te_screen =
		((info.tile_max_x << ROGUE_CR_TE_SCREEN_XMAX_SHIFT) &
		 ~ROGUE_CR_TE_SCREEN_XMAX_CLRMSK) |
		((info.tile_max_y << ROGUE_CR_TE_SCREEN_YMAX_SHIFT) &
		 ~ROGUE_CR_TE_SCREEN_YMAX_CLRMSK);
	out->te_mtile1 =
		((info.mtile_x[0] << ROGUE_CR_TE_MTILE1_X1_SHIFT) & ~ROGUE_CR_TE_MTILE1_X1_CLRMSK) |
		((info.mtile_x[1] << ROGUE_CR_TE_MTILE1_X2_SHIFT) & ~ROGUE_CR_TE_MTILE1_X2_CLRMSK) |
		((info.mtile_x[2] << ROGUE_CR_TE_MTILE1_X3_SHIFT) & ~ROGUE_CR_TE_MTILE1_X3_CLRMSK);
	out->te_mtile2 =
		((info.mtile_y[0] << ROGUE_CR_TE_MTILE2_Y1_SHIFT) & ~ROGUE_CR_TE_MTILE2_Y1_CLRMSK) |
		((info.mtile_y[1] << ROGUE_CR_TE_MTILE2_Y2_SHIFT) & ~ROGUE_CR_TE_MTILE2_Y2_CLRMSK) |
		((info.mtile_y[2] << ROGUE_CR_TE_MTILE2_Y3_SHIFT) & ~ROGUE_CR_TE_MTILE2_Y3_CLRMSK);

	return get_cr_isp_mtile_size_val(pvr_dev, samples, &info,
					 &out->isp_mtile_size);
}

static int
hwrt_init_common_fw_structure(struct pvr_file *pvr_file,
			      struct drm_pvr_ioctl_create_hwrt_dataset_args *args,
			      struct pvr_hwrt_dataset *hwrt)
{
	struct drm_pvr_create_hwrt_geom_data_args *geom_data_args = &args->geom_data_args;
	struct pvr_device *pvr_dev = pvr_file->pvr_dev;
	struct pvr_hwrt_tile_regs tile_regs;
	u32 tile_size_x, tile_size_y;
	int err;

	err = PVR_FEATURE_VALUE(pvr_dev, tile_size_x, &tile_size_x);
	if (WARN_ON(err))
		return err;

	err = PVR_FEATURE_VALUE(pvr_dev, tile_size_y, &tile_size_y);
	if (WARN_ON(err))
		return err;

	err = pvr_hwrt_compute_tile_regs(pvr_dev, args->width, args->height,
					 args->samples, tile_size_x, tile_size_y,
					 &tile_regs);
	if (err)
		return err;

	hwrt->common.geom_caches_need_zeroing = false;

	hwrt->common.isp_merge_lower_x = args->isp_merge_lower_x;
	hwrt->common.isp_merge_lower_y = args->isp_merge_lower_y;
	hwrt->common.isp_merge_upper_x = args->isp_merge_upper_x;
	hwrt->common.isp_merge_upper_y = args->isp_merge_upper_y;
	hwrt->common.isp_merge_scale_x = args->isp_merge_scale_x;
	hwrt->common.isp_merge_scale_y = args->isp_merge_scale_y;

	err = get_cr_multisamplectl_val(args->samples, false,
					&hwrt->common.multi_sample_ctl);
	if (err)
		return err;

	err = get_cr_multisamplectl_val(args->samples, true,
					&hwrt->common.flipped_multi_sample_ctl);
	if (err)
		return err;

	hwrt->common.mtile_stride = tile_regs.mtile_stride;

	err = get_cr_te_aa_val(pvr_dev, args->samples, &hwrt->common.teaa);
	if (err)
		return err;

	hwrt->common.screen_pixel_max =
		(((args->width - 1) << ROGUE_CR_PPP_SCREEN_PIXXMAX_SHIFT) &
		 ~ROGUE_CR_PPP_SCREEN_PIXXMAX_CLRMSK) |
		(((args->height - 1) << ROGUE_CR_PPP_SCREEN_PIXYMAX_SHIFT) &
		 ~ROGUE_CR_PPP_SCREEN_PIXYMAX_CLRMSK);

	hwrt->common.te_screen = tile_regs.te_screen;
	hwrt->common.te_mtile1 = tile_regs.te_mtile1;
	hwrt->common.te_mtile2 = tile_regs.te_mtile2;
	hwrt->common.isp_mtile_size = tile_regs.isp_mtile_size;

	hwrt->common.tpc_stride = geom_data_args->tpc_stride;
	hwrt->common.tpc_size = geom_data_args->tpc_size;

	hwrt->common.rgn_header_size = args->region_header_size;

	/* Apple's firmware takes these values in each job's register block. */
	if (pvr_device_is_apple(pvr_dev))
		return 0;

	err = pvr_fw_object_create(pvr_dev, sizeof(struct rogue_fwif_hwrtdata_common),
				   PVR_BO_FW_FLAGS_DEVICE_UNCACHED, hwrtdata_common_init, hwrt,
				   &hwrt->common_fw_obj);

	return err;
}

static void
hwrt_fw_data_init(void *cpu_ptr, void *priv)
{
	struct pvr_hwrt_data *hwrt_data = priv;

	memcpy(cpu_ptr, &hwrt_data->data, sizeof(hwrt_data->data));
}

static int
hwrt_data_init_fw_structure(struct pvr_file *pvr_file,
			    struct pvr_hwrt_dataset *hwrt,
			    struct drm_pvr_ioctl_create_hwrt_dataset_args *args,
			    struct drm_pvr_create_hwrt_rt_data_args *rt_data_args,
			    struct pvr_hwrt_data *hwrt_data)
{
	struct drm_pvr_create_hwrt_geom_data_args *geom_data_args = &args->geom_data_args;
	struct pvr_device *pvr_dev = pvr_file->pvr_dev;
	struct rogue_fwif_rta_ctl *rta_ctl;
	int err;

	if (pvr_device_is_apple(pvr_dev)) {
		/* Single-layer render targets only, so far */
		if (args->layers > 1)
			return -EOPNOTSUPP;

		hwrt_data->data.tail_ptrs_dev_addr = geom_data_args->tpc_dev_addr;
		hwrt_data->data.vheap_table_dev_addr = geom_data_args->vheap_table_dev_addr;
		hwrt_data->data.rtc_dev_addr = geom_data_args->rtc_dev_addr;
		hwrt_data->data.pm_mlist_dev_addr = rt_data_args->pm_mlist_dev_addr;
		hwrt_data->data.macrotile_array_dev_addr = rt_data_args->macrotile_array_dev_addr;
		hwrt_data->data.rgn_header_dev_addr = rt_data_args->region_header_dev_addr;

		hwrt_data->sync_obj = pvr_gem_object_create(pvr_dev, PAGE_SIZE, 0);
		if (IS_ERR(hwrt_data->sync_obj)) {
			err = PTR_ERR(hwrt_data->sync_obj);
			hwrt_data->sync_obj = NULL;
			return err;
		}
		pvr_free_list_add_hwrt(hwrt->free_lists[0], hwrt_data);
		return 0;
	}

	pvr_fw_object_get_fw_addr(hwrt->common_fw_obj,
				  &hwrt_data->data.hwrt_data_common_fw_addr);

	for (int free_list_i = 0; free_list_i < ARRAY_SIZE(hwrt->free_lists); free_list_i++) {
		pvr_fw_object_get_fw_addr(hwrt->free_lists[free_list_i]->fw_obj,
					  &hwrt_data->data.freelists_fw_addr[free_list_i]);
	}

	hwrt_data->data.tail_ptrs_dev_addr = geom_data_args->tpc_dev_addr;
	hwrt_data->data.vheap_table_dev_addr = geom_data_args->vheap_table_dev_addr;
	hwrt_data->data.rtc_dev_addr = geom_data_args->rtc_dev_addr;

	hwrt_data->data.pm_mlist_dev_addr = rt_data_args->pm_mlist_dev_addr;
	hwrt_data->data.macrotile_array_dev_addr = rt_data_args->macrotile_array_dev_addr;
	hwrt_data->data.rgn_header_dev_addr = rt_data_args->region_header_dev_addr;

	rta_ctl = &hwrt_data->data.rta_ctl;

	rta_ctl->render_target_index = 0;
	rta_ctl->active_render_targets = 0;
	rta_ctl->valid_render_targets_fw_addr = 0;
	rta_ctl->rta_num_partial_renders_fw_addr = 0;
	rta_ctl->max_rts = args->layers;

	if (args->layers > 1) {
		err = pvr_fw_object_create(pvr_dev, args->layers * SRTC_ENTRY_SIZE,
					   PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
					   NULL, NULL, &hwrt_data->srtc_obj);
		if (err)
			return err;
		pvr_fw_object_get_fw_addr(hwrt_data->srtc_obj,
					  &rta_ctl->valid_render_targets_fw_addr);

		err = pvr_fw_object_create(pvr_dev, args->layers * RAA_ENTRY_SIZE,
					   PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
					   NULL, NULL, &hwrt_data->raa_obj);
		if (err)
			goto err_put_shadow_rt_cache;
		pvr_fw_object_get_fw_addr(hwrt_data->raa_obj,
					  &rta_ctl->rta_num_partial_renders_fw_addr);
	}

	err = pvr_fw_object_create(pvr_dev, sizeof(struct rogue_fwif_hwrtdata),
				   PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
				   hwrt_fw_data_init, hwrt_data, &hwrt_data->fw_obj);
	if (err)
		goto err_put_raa_obj;

	pvr_free_list_add_hwrt(hwrt->free_lists[0], hwrt_data);

	return 0;

err_put_raa_obj:
	if (args->layers > 1)
		pvr_fw_object_destroy(hwrt_data->raa_obj);

err_put_shadow_rt_cache:
	if (args->layers > 1)
		pvr_fw_object_destroy(hwrt_data->srtc_obj);

	return err;
}

static void
hwrt_data_fini_fw_structure(struct pvr_hwrt_dataset *hwrt, int hwrt_nr)
{
	struct pvr_hwrt_data *hwrt_data = &hwrt->data[hwrt_nr];

	pvr_free_list_remove_hwrt(hwrt->free_lists[0], hwrt_data);

	if (hwrt_data->sync_obj) {
		pvr_gem_object_put(hwrt_data->sync_obj);
		return;
	}

	if (hwrt->max_rts > 1) {
		pvr_fw_object_destroy(hwrt_data->raa_obj);
		pvr_fw_object_destroy(hwrt_data->srtc_obj);
	}

	pvr_fw_object_destroy(hwrt_data->fw_obj);
}

/**
 * pvr_hwrt_data_resv_obj() - Object whose reservation orders jobs on @hwrt_data
 * @hwrt_data: HWRT data.
 *
 * The geometry job writes the region headers the fragment job reads; both
 * synchronise through this object's reservation.
 */
struct drm_gem_object *pvr_hwrt_data_resv_obj(struct pvr_hwrt_data *hwrt_data)
{
	if (hwrt_data->fw_obj)
		return gem_from_pvr_gem(hwrt_data->fw_obj->gem);
	return gem_from_pvr_gem(hwrt_data->sync_obj);
}

/* PM page catalogue, directory and table entries per 4 KiB PM page */
#define PVR_PM_PC_ENTRIES_PER_PAGE 0x400
#define PVR_PM_PD_ENTRIES_PER_PAGE 0x200
#define PVR_PM_PT_ENTRIES_PER_PAGE 0x200
/* The PM keeps one set of tables for each of its TE and VCE address spaces. */
#define PVR_PM_NUM_ADDRESS_SPACES 2
#define PVR_PM_MLIST_ENTRY_STRIDE 4
#define PVR_PM_FREE_LIST_ENTRY_SIZE sizeof(u32)

/**
 * pvr_hwrt_dataset_bind_vm() - Bind a HWRT data set to the VM context its jobs
 *                              run in
 * @hwrt: HWRT data set a geometry or fragment job runs on.
 * @vm_ctx: VM context of that job.
 *
 * The parameter manager (PM) records in a render target's MList the physical
 * pages it takes from the free list, and returns them to the free list from
 * there; the free list itself holds physical page addresses too. Whoever can
 * write either can make the PM hand any physical page to the tiler. Both must
 * therefore live in buffer objects that only the PM and the firmware can
 * access, and the device-virtual addresses the PM uses for them must keep
 * pointing there for as long as a job may run on the data set.
 *
 * The first call checks, in @vm_ctx, that each MList and free list lies within
 * one PM/FW-protected, non-CPU-mappable mapping of the size the PM uses, and
 * pins those ranges until the data set is released. The MList size covers the
 * page catalogue, directory and table entries for every page the free lists
 * can hold, for both PM address spaces. Later calls only check that the job
 * runs in the same VM context.
 *
 * Return:
 *  * 0 on success, or
 *  * -%EINVAL if a range is not protected, or the data set is bound to
 *    another VM context.
 */
int pvr_hwrt_dataset_bind_vm(struct pvr_hwrt_dataset *hwrt,
			     struct pvr_vm_context *vm_ctx)
{
	u64 pages = 0, pt_pages, pd_pages, pc_pages, mlist_size;
	unsigned int n = 0;
	int err = 0;

	mutex_lock(&hwrt->pin_lock);

	if (hwrt->vm_ctx) {
		if (hwrt->vm_ctx != vm_ctx)
			err = -EINVAL;
		goto out_unlock;
	}

	for (int i = 0; i < ARRAY_SIZE(hwrt->free_lists); i++) {
		struct pvr_free_list *free_list = hwrt->free_lists[i];

		pages += free_list->max_pages;
		hwrt->pins[n].start = free_list->free_list_gpu_addr;
		hwrt->pins[n++].size = (u64)free_list->max_pages *
				       PVR_PM_FREE_LIST_ENTRY_SIZE;
	}

	pt_pages = DIV_ROUND_UP_ULL(pages, PVR_PM_PT_ENTRIES_PER_PAGE);
	pd_pages = DIV_ROUND_UP_ULL(pt_pages, PVR_PM_PD_ENTRIES_PER_PAGE);
	pc_pages = DIV_ROUND_UP_ULL(pd_pages, PVR_PM_PC_ENTRIES_PER_PAGE);
	mlist_size = (pc_pages + pd_pages + pt_pages) *
		     PVR_PM_NUM_ADDRESS_SPACES * PVR_PM_MLIST_ENTRY_STRIDE;

	for (int i = 0; i < ARRAY_SIZE(hwrt->data); i++) {
		hwrt->pins[n].start = hwrt->data[i].data.pm_mlist_dev_addr;
		hwrt->pins[n++].size = mlist_size;
	}

	err = pvr_vm_pin_pm_protected(vm_ctx, hwrt->pins, n);
	if (!err)
		hwrt->vm_ctx = pvr_vm_context_get(vm_ctx);

out_unlock:
	mutex_unlock(&hwrt->pin_lock);

	return err;
}

/**
 * pvr_hwrt_dataset_create() - Create a new HWRT dataset
 * @pvr_file: Pointer to pvr_file structure.
 * @args: Creation arguments from userspace.
 *
 * Return:
 *  * Pointer to new HWRT, or
 *  * ERR_PTR(-%ENOMEM) on out of memory.
 */
struct pvr_hwrt_dataset *
pvr_hwrt_dataset_create(struct pvr_file *pvr_file,
			struct drm_pvr_ioctl_create_hwrt_dataset_args *args)
{
	struct pvr_hwrt_dataset *hwrt;
	int err, i = 0;

	/* Create and fill out the kernel structure */
	hwrt = kzalloc_obj(*hwrt);

	if (!hwrt)
		return ERR_PTR(-ENOMEM);

	err = hwrt_init_kernel_structure(pvr_file, args, hwrt);
	if (err < 0)
		goto err_free;

	err = hwrt_init_common_fw_structure(pvr_file, args, hwrt);
	if (err < 0)
		goto err_fini_kernel_structure;

	for (; i < ARRAY_SIZE(hwrt->data); i++) {
		err = hwrt_data_init_fw_structure(pvr_file, hwrt, args,
						  &args->rt_data_args[i],
						  &hwrt->data[i]);
		if (err < 0)
			goto err_fini_data_structures;

		hwrt->data[i].hwrt_dataset = hwrt;
	}

	mutex_init(&hwrt->pin_lock);
	kref_init(&hwrt->ref_count);
	return hwrt;

err_fini_data_structures:
	while (--i >= 0)
		hwrt_data_fini_fw_structure(hwrt, i);

	hwrt_fini_common_fw_structure(hwrt);

err_fini_kernel_structure:
	hwrt_fini_kernel_structure(hwrt);

err_free:
	kfree(hwrt);

	return ERR_PTR(err);
}

static void
pvr_hwrt_dataset_release(struct kref *ref_count)
{
	struct pvr_hwrt_dataset *hwrt =
		container_of(ref_count, struct pvr_hwrt_dataset, ref_count);

	for (int i = ARRAY_SIZE(hwrt->data) - 1; i >= 0; i--) {
		if (hwrt->data[i].fw_obj)
			WARN_ON(pvr_fw_structure_cleanup(hwrt->pvr_dev,
							 ROGUE_FWIF_CLEANUP_HWRTDATA,
							 hwrt->data[i].fw_obj, 0));
		hwrt_data_fini_fw_structure(hwrt, i);
	}

	if (hwrt->vm_ctx) {
		pvr_vm_unpin(hwrt->vm_ctx, hwrt->pins, ARRAY_SIZE(hwrt->pins));
		pvr_vm_context_put(hwrt->vm_ctx);
	}
	mutex_destroy(&hwrt->pin_lock);

	hwrt_fini_common_fw_structure(hwrt);
	hwrt_fini_kernel_structure(hwrt);

	kfree(hwrt);
}

/**
 * pvr_destroy_hwrt_datasets_for_file: Destroy any HWRT datasets associated
 * with the given file.
 * @pvr_file: Pointer to pvr_file structure.
 *
 * Removes all HWRT datasets associated with @pvr_file from the device
 * hwrt_dataset list and drops initial references. HWRT datasets will then be
 * destroyed once all outstanding references are dropped.
 */
void pvr_destroy_hwrt_datasets_for_file(struct pvr_file *pvr_file)
{
	struct pvr_hwrt_dataset *hwrt;
	unsigned long handle;

	xa_for_each(&pvr_file->hwrt_handles, handle, hwrt) {
		(void)hwrt;
		pvr_hwrt_dataset_put(xa_erase(&pvr_file->hwrt_handles, handle));
	}
}

/**
 * pvr_hwrt_dataset_put() - Release reference on HWRT dataset
 * @hwrt: Pointer to HWRT dataset to release reference on
 */
void
pvr_hwrt_dataset_put(struct pvr_hwrt_dataset *hwrt)
{
	if (hwrt && !kref_put(&hwrt->ref_count, pvr_hwrt_dataset_release))
		wake_up_var(&hwrt->ref_count);
}

/**
 * pvr_hwrt_dataset_destroy() - Drop the handle reference on a HWRT dataset
 * @hwrt: HWRT dataset whose handle userspace destroyed.
 *
 * Jobs hold references on the data set until they are freed, shortly after
 * they complete. Waiting for them here releases the data set, and with it the
 * ranges pvr_hwrt_dataset_bind_vm() pinned, before userspace sees the destroy
 * complete, so that it can unmap the MList and free list buffers right away.
 */
void
pvr_hwrt_dataset_destroy(struct pvr_hwrt_dataset *hwrt)
{
	wait_var_event_killable(&hwrt->ref_count,
				kref_read(&hwrt->ref_count) == 1);
	pvr_hwrt_dataset_put(hwrt);
}
