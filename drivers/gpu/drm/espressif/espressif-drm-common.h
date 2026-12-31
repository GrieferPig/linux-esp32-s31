/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Shared DRM/KMS pipeline setup helpers for Espressif RGB and I80 display drivers.
 */
#ifndef _ESPRESSIF_DRM_COMMON_H
#define _ESPRESSIF_DRM_COMMON_H

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_drv.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_mode_config.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_plane.h>
#include <drm/drm_plane_helper.h>

struct espressif_drm_pipeline_cfg {
	u32 min_width, max_width;
	u32 min_height, max_height;
	const struct drm_mode_config_funcs *mode_funcs;
	const u32 *formats;
	unsigned int num_formats;
	const struct drm_plane_funcs *plane_funcs;
	const struct drm_plane_helper_funcs *plane_helpers;
	bool enable_damage_clips;
	const struct drm_crtc_funcs *crtc_funcs;
	const struct drm_crtc_helper_funcs *crtc_helpers;
	const struct drm_encoder_funcs *encoder_funcs;
	int encoder_type;
};

static inline int espressif_drm_init_pipeline(struct drm_device *drm,
					      struct drm_plane *primary,
					      struct drm_crtc *crtc,
					      struct drm_encoder *encoder,
					      const struct espressif_drm_pipeline_cfg *cfg)
{
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.min_width = cfg->min_width;
	drm->mode_config.max_width = cfg->max_width;
	drm->mode_config.min_height = cfg->min_height;
	drm->mode_config.max_height = cfg->max_height;
	drm->mode_config.preferred_depth = 16;
	drm->mode_config.funcs = cfg->mode_funcs;

	drm_plane_helper_add(primary, cfg->plane_helpers);
	ret = drm_universal_plane_init(drm, primary, 0, cfg->plane_funcs,
				       cfg->formats, cfg->num_formats, NULL,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	if (cfg->enable_damage_clips)
		drm_plane_enable_fb_damage_clips(primary);

	drm_crtc_helper_add(crtc, cfg->crtc_helpers);
	ret = drm_crtc_init_with_planes(drm, crtc, primary, NULL,
					cfg->crtc_funcs, NULL);
	if (ret)
		return ret;

	ret = drm_encoder_init(drm, encoder, cfg->encoder_funcs,
			       cfg->encoder_type, NULL);
	if (ret)
		return ret;
	encoder->possible_crtcs = drm_crtc_mask(crtc);
	return 0;
}

static inline int espressif_drm_register_rgb565(struct drm_device *drm)
{
	int ret;

	drm_mode_config_reset(drm);
	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;
	drm_client_setup_with_fourcc(drm, DRM_FORMAT_RGB565);
	return 0;
}

#endif /* _ESPRESSIF_DRM_COMMON_H */
