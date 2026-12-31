// SPDX-License-Identifier: GPL-2.0-only
/*
 * ESP32-P4 MIPI DSI atomic DRM/KMS driver.
 *
 * Uses standard drm_plane + drm_crtc + drm_encoder + drm_panel_bridge
 * (no drm_simple_display_pipe) with on-demand PSRAM GEM buffers and
 * explicit cache writeback for VDMA scanout.
 */

#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iosys-map.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/soc/espressif/esp32p4.h>

#include <asm/esp32p4_mmu.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_crtc.h>
#include <drm/drm_drv.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fb_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_panel.h>
#include <drm/drm_plane.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include "esp32p4-dsi.h"
#include "espressif-drm-common.h"

#define P4_MIN_W	64
#define P4_MAX_W	1280
#define P4_MIN_H	64
#define P4_MAX_H	1280

struct p4_gem {
	struct drm_gem_dma_object dma;
	struct esp32p4_media_buffer storage;
	struct mutex map_lock;
	unsigned int map_users;
};

struct p4_drm {
	struct drm_device drm;
	struct drm_plane primary;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_bridge *panel_bridge;
	struct esp32p4_dsi *dsi;

	bool registered;
	bool dma_stuck;
	spinlock_t flip_lock;
	struct drm_pending_vblank_event *event;
	bool running;
	bool vblank_active;
};

static inline struct p4_drm *to_p4(struct drm_device *drm)
{
	return container_of(drm, struct p4_drm, drm);
}

static inline struct p4_gem *to_p4_gem(struct drm_gem_object *obj)
{
	return container_of(to_drm_gem_dma_obj(obj), struct p4_gem, dma);
}

static int p4_flush(unsigned long addr, unsigned int size)
{
	unsigned int n;
	int ret;

	while (size) {
		n = min(size, ESP32P4_CACHE_CHUNK);
		ret = esp32p4_display_cache_writeback(addr, n);
		if (ret)
			return ret;
		size -= n;
		addr += n;
	}
	return 0;
}

static void p4_gem_free(struct drm_gem_object *obj)
{
	struct p4_gem *gem = to_p4_gem(obj);

	if (READ_ONCE(to_p4(obj->dev)->dma_stuck))
		esp32p4_media_buffer_vunmap(&gem->storage);
	else
		esp32p4_media_buffer_free(&gem->storage);
	drm_gem_object_release(obj);
	kfree(gem);
}

static int p4_gem_vmap(struct drm_gem_object *obj, struct iosys_map *map)
{
	struct p4_gem *gem = to_p4_gem(obj);
	int ret = 0;

	mutex_lock(&gem->map_lock);
	if (!gem->map_users)
		ret = esp32p4_media_buffer_vmap(&gem->storage);
	if (!ret) {
		gem->map_users++;
		iosys_map_set_vaddr(map, gem->storage.vaddr);
	}
	mutex_unlock(&gem->map_lock);
	return ret;
}

static void p4_gem_vunmap(struct drm_gem_object *obj, struct iosys_map *map)
{
	struct p4_gem *gem = to_p4_gem(obj);

	mutex_lock(&gem->map_lock);
	if (!--gem->map_users)
		esp32p4_media_buffer_vunmap(&gem->storage);
	mutex_unlock(&gem->map_lock);
}

static struct sg_table *p4_gem_sg_table(struct drm_gem_object *obj)
{
	struct drm_gem_dma_object *dma = to_drm_gem_dma_obj(obj);
	struct sg_table *sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	int ret;

	if (!sgt)
		return ERR_PTR(-ENOMEM);
	ret = sg_alloc_table(sgt, 1, GFP_KERNEL);
	if (ret) {
		kfree(sgt);
		return ERR_PTR(ret);
	}
	sg_set_page(sgt->sgl, pfn_to_page(PHYS_PFN(dma->dma_addr)),
		    obj->size, 0);
	return sgt;
}

static const struct drm_gem_object_funcs p4_gem_funcs = {
	.free = p4_gem_free,
	.get_sg_table = p4_gem_sg_table,
	.vmap = p4_gem_vmap,
	.vunmap = p4_gem_vunmap,
};

static int p4_dumb_create(struct drm_file *file, struct drm_device *drm,
			  struct drm_mode_create_dumb *args)
{
	struct p4_gem *gem;
	struct drm_gem_dma_object *dma;
	u32 pitch;
	size_t size;
	int ret;

	if (args->bpp != 16 || args->width < P4_MIN_W || args->width > P4_MAX_W ||
	    args->height < P4_MIN_H || args->height > P4_MAX_H)
		return -EINVAL;

	pitch = ALIGN(args->width * 2, 8);
	size = PAGE_ALIGN((size_t)pitch * args->height);

	gem = kzalloc(sizeof(*gem), GFP_KERNEL);
	if (!gem)
		return -ENOMEM;
	ret = esp32p4_media_buffer_alloc(&gem->storage, size, false);
	if (ret)
		goto free_gem;
	ret = esp32p4_media_buffer_zero(&gem->storage);
	if (ret)
		goto free_storage;

	mutex_init(&gem->map_lock);
	dma = &gem->dma;
	dma->base.funcs = &p4_gem_funcs;
	drm_gem_private_object_init(drm, &dma->base, size);
	dma->dma_addr = gem->storage.phys;
	ret = drm_gem_handle_create(file, &dma->base, &args->handle);
	drm_gem_object_put(&dma->base);
	if (ret)
		return ret;
	args->size = size;
	args->pitch = pitch;
	return 0;

free_storage:
	esp32p4_media_buffer_free(&gem->storage);
free_gem:
	kfree(gem);
	return ret;
}

static int p4_fb_dirty(struct drm_framebuffer *fb, struct drm_file *file,
		       unsigned int flags, unsigned int color,
		       struct drm_clip_rect *clips, unsigned int nclips)
{
	struct p4_gem *gem = to_p4_gem(fb->obj[0]);
	unsigned int y0 = fb->height, y1 = 0, i, start, end;
	int ret = 0;

	if (file)
		return -EOPNOTSUPP;
	for (i = 0; i < nclips; i++) {
		y0 = min_t(unsigned int, y0, clips[i].y1);
		y1 = max_t(unsigned int, y1, clips[i].y2);
	}
	if (!nclips) {
		y0 = 0;
		y1 = fb->height;
	}
	if (y1 <= y0)
		return 0;
	start = round_down(y0 * fb->pitches[0], 64);
	end = ALIGN(y1 * fb->pitches[0], 64);
	mutex_lock(&gem->map_lock);
	if (gem->storage.vaddr)
		ret = p4_flush((unsigned long)gem->storage.vaddr + start,
			       end - start);
	mutex_unlock(&gem->map_lock);
	return ret;
}

static const struct drm_framebuffer_funcs p4_fb_funcs = {
	.create_handle = drm_gem_fb_create_handle,
	.destroy = drm_gem_fb_destroy,
	.dirty = p4_fb_dirty,
};

static struct drm_framebuffer *
p4_fb_create(struct drm_device *drm, struct drm_file *file,
	     const struct drm_format_info *info,
	     const struct drm_mode_fb_cmd2 *cmd)
{
	struct drm_framebuffer *fb;
	int ret;

	if (cmd->pixel_format != DRM_FORMAT_RGB565 || cmd->offsets[0] ||
	    cmd->pitches[0] != ALIGN(cmd->width * 2, 8))
		return ERR_PTR(-EINVAL);
	fb = kzalloc(sizeof(*fb), GFP_KERNEL);
	if (!fb)
		return ERR_PTR(-ENOMEM);
	ret = drm_gem_fb_init_with_funcs(drm, fb, file, info, cmd, &p4_fb_funcs);
	if (ret) {
		kfree(fb);
		return ERR_PTR(ret);
	}
	if (fb->obj[0]->funcs != &p4_gem_funcs) {
		drm_framebuffer_put(fb);
		return ERR_PTR(-EINVAL);
	}
	return fb;
}

static const struct drm_mode_config_funcs p4_mode_config_funcs = {
	.fb_create = p4_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

static void p4_event_done(struct p4_drm *p4)
{
	unsigned long flags;

	if (!p4->event)
		return;
	spin_lock_irqsave(&p4->drm.event_lock, flags);
	drm_crtc_send_vblank_event(&p4->crtc, p4->event);
	p4->event = NULL;
	spin_unlock_irqrestore(&p4->drm.event_lock, flags);
}

static int p4_plane_atomic_check(struct drm_plane *plane,
				 struct drm_atomic_state *state)
{
	struct drm_plane_state *new_plane_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;

	if (!new_plane_state->crtc)
		return 0;

	crtc_state = drm_atomic_get_crtc_state(state, new_plane_state->crtc);
	if (IS_ERR(crtc_state))
		return PTR_ERR(crtc_state);

	return drm_atomic_helper_check_plane_state(new_plane_state, crtc_state,
						   DRM_PLANE_NO_SCALING,
						   DRM_PLANE_NO_SCALING,
						   false, true);
}

static void p4_plane_atomic_update(struct drm_plane *plane,
				   struct drm_atomic_state *state)
{
	struct p4_drm *p4 = to_p4(plane->dev);
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	struct drm_plane_state *new = plane->state;
	unsigned long flags;
	int ret = 0;

	if (!new->fb)
		return;

	spin_lock_irqsave(&p4->flip_lock, flags);
	if (old->fb != new->fb) {
		struct drm_gem_dma_object *dma = drm_fb_dma_get_gem_obj(new->fb, 0);

		ret = esp32p4_dsi_queue_frame(p4->dsi, dma->dma_addr);
	}
	if (ret)
		p4_event_done(p4);
	spin_unlock_irqrestore(&p4->flip_lock, flags);
}

static const struct drm_plane_helper_funcs p4_plane_helper_funcs = {
	.atomic_check = p4_plane_atomic_check,
	.atomic_update = p4_plane_atomic_update,
};

static const struct drm_plane_funcs p4_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static enum drm_mode_status
p4_crtc_mode_valid(struct drm_crtc *crtc, const struct drm_display_mode *mode)
{
	if (mode->hdisplay < P4_MIN_W || mode->hdisplay > P4_MAX_W ||
	    mode->vdisplay < P4_MIN_H || mode->vdisplay > P4_MAX_H)
		return MODE_BAD;
	return MODE_OK;
}

static void p4_crtc_atomic_enable(struct drm_crtc *crtc,
				  struct drm_atomic_state *state)
{
	struct p4_drm *p4 = to_p4(crtc->dev);
	struct drm_plane_state *plane_state = p4->primary.state;
	struct drm_gem_dma_object *dma;
	unsigned long flags;
	int ret;

	if (!plane_state || !plane_state->fb)
		return;

	ret = esp32p4_dsi_configure_mode(p4->dsi, &crtc->state->adjusted_mode);
	if (ret) {
		drm_err(&p4->drm, "DSI mode configure failed: %d\n", ret);
		return;
	}

	dma = drm_fb_dma_get_gem_obj(plane_state->fb, 0);
	{
		struct p4_gem *gem = to_p4_gem(plane_state->fb->obj[0]);

		mutex_lock(&gem->map_lock);
		if (gem->storage.vaddr)
			p4_flush((unsigned long)gem->storage.vaddr,
				 plane_state->fb->pitches[0] * plane_state->fb->height);
		mutex_unlock(&gem->map_lock);
	}
	spin_lock_irqsave(&p4->flip_lock, flags);
	ret = esp32p4_dsi_queue_frame(p4->dsi, dma->dma_addr);
	if (!ret)
		ret = esp32p4_dsi_start(p4->dsi);
	p4->running = !ret;
	spin_unlock_irqrestore(&p4->flip_lock, flags);

	if (ret) {
		drm_err(&p4->drm, "DSI stream start failed: %d\n", ret);
		return;
	}

	drm_crtc_vblank_on(crtc);
	spin_lock_irqsave(&p4->flip_lock, flags);
	p4->vblank_active = true;
	spin_unlock_irqrestore(&p4->flip_lock, flags);
}

static void p4_crtc_atomic_disable(struct drm_crtc *crtc,
				   struct drm_atomic_state *state)
{
	struct p4_drm *p4 = to_p4(crtc->dev);
	unsigned long flags;

	spin_lock_irqsave(&p4->flip_lock, flags);
	p4->vblank_active = false;
	if (esp32p4_dsi_stop(p4->dsi))
		WRITE_ONCE(p4->dma_stuck, true);
	p4->running = false;
	p4_event_done(p4);
	spin_unlock_irqrestore(&p4->flip_lock, flags);
	drm_crtc_vblank_off(crtc);
}

static void p4_crtc_atomic_flush(struct drm_crtc *crtc,
				 struct drm_atomic_state *state)
{
	struct p4_drm *p4 = to_p4(crtc->dev);
	unsigned long flags;

	if (!crtc->state->event)
		return;

	spin_lock_irqsave(&p4->flip_lock, flags);
	if (!drm_WARN_ON(&p4->drm, p4->event)) {
		p4->event = crtc->state->event;
		crtc->state->event = NULL;
	}
	if (!p4->running)
		p4_event_done(p4);
	spin_unlock_irqrestore(&p4->flip_lock, flags);
}

static int p4_crtc_enable_vblank(struct drm_crtc *crtc)
{
	return 0;
}

static void p4_crtc_disable_vblank(struct drm_crtc *crtc)
{
}

static const struct drm_crtc_helper_funcs p4_crtc_helper_funcs = {
	.mode_valid = p4_crtc_mode_valid,
	.atomic_enable = p4_crtc_atomic_enable,
	.atomic_disable = p4_crtc_atomic_disable,
	.atomic_flush = p4_crtc_atomic_flush,
};

static const struct drm_crtc_funcs p4_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = p4_crtc_enable_vblank,
	.disable_vblank = p4_crtc_disable_vblank,
};

static const struct drm_encoder_funcs p4_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static irqreturn_t p4_irq(int irq, void *data)
{
	struct p4_drm *p4 = data;
	int ret;

	spin_lock(&p4->flip_lock);
	ret = p4->running ? esp32p4_dsi_irq(p4->dsi) : 0;
	if (ret > 0 && p4->vblank_active) {
		drm_crtc_handle_vblank(&p4->crtc);
		p4_event_done(p4);
	} else if (ret < 0) {
		if (esp32p4_dsi_stop(p4->dsi))
			WRITE_ONCE(p4->dma_stuck, true);
		p4->running = false;
		p4_event_done(p4);
	}
	spin_unlock(&p4->flip_lock);
	return ret ? IRQ_HANDLED : IRQ_NONE;
}

static int p4_fbdev_helper_dirty(struct drm_fb_helper *helper,
				 struct drm_clip_rect *clip)
{
	if (!(clip->x1 < clip->x2 && clip->y1 < clip->y2))
		return 0;
	if (helper->fb && helper->fb->funcs->dirty)
		return helper->fb->funcs->dirty(helper->fb, NULL, 0, 0, clip, 1);
	return 0;
}

static const struct drm_fb_helper_funcs p4_fbdev_helper_funcs = {
	.fb_dirty = p4_fbdev_helper_dirty,
};

static int p4_fbdev_fb_mmap(struct fb_info *info, struct vm_area_struct *vma)
{
	struct drm_fb_helper *fb_helper = info->par;
	struct drm_gem_dma_object *dma = to_drm_gem_dma_obj(fb_helper->buffer->gem);
	unsigned long pfn = PHYS_PFN(dma->dma_addr) + vma->vm_pgoff;
	unsigned long len = vma->vm_end - vma->vm_start;

	if (!(vma->vm_flags & VM_SHARED))
		return -EINVAL;
	if ((vma->vm_pgoff << PAGE_SHIFT) >= fb_helper->buffer->gem->size ||
	    len > fb_helper->buffer->gem->size - (vma->vm_pgoff << PAGE_SHIFT))
		return -ENXIO;

	return remap_pfn_range(vma, vma->vm_start, pfn, len, vma->vm_page_prot);
}

static void p4_fbdev_fb_destroy(struct fb_info *info)
{
	struct drm_fb_helper *fb_helper = info->par;

	if (!fb_helper->dev)
		return;
	if (info->fbdefio)
		fb_deferred_io_cleanup(info);
	drm_fb_helper_fini(fb_helper);
	drm_client_buffer_vunmap(fb_helper->buffer);
	drm_client_framebuffer_delete(fb_helper->buffer);
	drm_client_release(&fb_helper->client);
	drm_fb_helper_unprepare(fb_helper);
	kfree(fb_helper);
}

static void p4_fbdev_damage_area(struct fb_info *info, u32 x, u32 y, u32 w, u32 h)
{
	drm_fb_helper_damage_area(info, x, y, w, h);
}

static void p4_fbdev_damage_range(struct fb_info *info, off_t off, size_t len)
{
	drm_fb_helper_damage_range(info, off, len);
}

FB_GEN_DEFAULT_DEFERRED_SYSMEM_OPS(p4_fbdev,
				   p4_fbdev_damage_range,
				   p4_fbdev_damage_area);

static const struct fb_ops p4_fbdev_fb_ops = {
	.owner = THIS_MODULE,
	FB_DEFAULT_DEFERRED_OPS(p4_fbdev),
	DRM_FB_HELPER_DEFAULT_OPS,
	.fb_mmap = p4_fbdev_fb_mmap,
	.fb_destroy = p4_fbdev_fb_destroy,
};

/*
 * ESP32-P4 has only ~1.4 MiB of vmalloc space, so avoid drm_fbdev_dma's
 * vzalloc() shadow buffer and bind fb_deferred_io directly to the PSRAM
 * scanout buffer with explicit cache writeback in p4_fb_dirty().
 */
static int p4_fbdev_probe(struct drm_fb_helper *fb_helper,
			  struct drm_fb_helper_surface_size *sizes)
{
	struct drm_client_dev *client = &fb_helper->client;
	struct drm_device *dev = fb_helper->dev;
	struct drm_client_buffer *buffer;
	struct drm_framebuffer *fb;
	struct fb_info *info;
	struct iosys_map map;
	u32 format;
	int ret;

	format = drm_driver_legacy_fb_format(dev, sizes->surface_bpp,
					     sizes->surface_depth);
	buffer = drm_client_framebuffer_create(client, sizes->surface_width,
					       sizes->surface_height, format);
	if (IS_ERR(buffer))
		return PTR_ERR(buffer);

	fb = buffer->fb;
	ret = drm_client_buffer_vmap(buffer, &map);
	if (ret)
		goto err_delete;

	fb_helper->funcs = &p4_fbdev_helper_funcs;
	fb_helper->buffer = buffer;
	fb_helper->fb = fb;

	info = drm_fb_helper_alloc_info(fb_helper);
	if (IS_ERR(info)) {
		ret = PTR_ERR(info);
		goto err_vunmap;
	}

	drm_fb_helper_fill_info(info, fb_helper, sizes);
	info->fbops = &p4_fbdev_fb_ops;
	info->flags |= FBINFO_VIRTFB | FBINFO_READS_FAST;
	info->screen_size = sizes->surface_height * fb->pitches[0];
	info->screen_buffer = map.vaddr;
	info->fix.smem_len = info->screen_size;
	if (!is_vmalloc_addr(info->screen_buffer))
		info->fix.smem_start = page_to_phys(virt_to_page(info->screen_buffer));

	fb_helper->fbdefio.delay = HZ / 20;
	fb_helper->fbdefio.deferred_io = drm_fb_helper_deferred_io;
	info->fbdefio = &fb_helper->fbdefio;
	ret = fb_deferred_io_init(info);
	if (ret)
		goto err_release_info;

	return 0;

err_release_info:
	drm_fb_helper_release_info(fb_helper);
err_vunmap:
	fb_helper->fb = NULL;
	fb_helper->buffer = NULL;
	drm_client_buffer_vunmap(buffer);
err_delete:
	drm_client_framebuffer_delete(buffer);
	return ret;
}

DEFINE_DRM_GEM_DMA_FOPS(p4_drm_fops);

static const struct drm_driver p4_drm_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.name = "esp32p4-dsi",
	.desc = "ESP32-P4 MIPI DSI DRM",
	.major = 1,
	.fops = &p4_drm_fops,
	.dumb_create = p4_dumb_create,
	.fbdev_probe = p4_fbdev_probe,
};

static void p4_panel_attached(void *priv, struct drm_panel *panel)
{
	struct p4_drm *p4 = priv;
	struct drm_device *drm = &p4->drm;
	struct drm_bridge *bridge;
	int ret;

	if (p4->registered)
		return;

	bridge = devm_drm_panel_bridge_add_typed(drm->dev, panel,
						 DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(bridge)) {
		drm_err(drm, "failed to create panel bridge: %ld\n",
			PTR_ERR(bridge));
		return;
	}
	p4->panel_bridge = bridge;

	ret = drm_bridge_attach(&p4->encoder, bridge, NULL, 0);
	if (ret) {
		drm_err(drm, "failed to attach panel bridge: %d\n", ret);
		return;
	}

	drm_mode_config_reset(drm);

	ret = drm_dev_register(drm, 0);
	if (ret) {
		drm_err(drm, "failed to register DRM device: %d\n", ret);
		return;
	}
	p4->registered = true;
	drm_client_setup_with_fourcc(drm, DRM_FORMAT_RGB565);
}

static void p4_panel_detached(void *priv)
{
	struct p4_drm *p4 = priv;

	if (!p4->registered)
		return;
	drm_dev_unplug(&p4->drm);
	drm_atomic_helper_shutdown(&p4->drm);
	p4->registered = false;
}

static const struct esp32p4_dsi_ops p4_dsi_ops = {
	.panel_attached = p4_panel_attached,
	.panel_detached = p4_panel_detached,
};

static void p4_destroy_dsi(void *data)
{
	esp32p4_dsi_destroy(data);
}

static int p4_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	static const u32 formats[] = { DRM_FORMAT_RGB565 };
	struct drm_device *drm;
	struct p4_drm *p4;
	int ret, irq;

	p4 = devm_drm_dev_alloc(dev, &p4_drm_driver, struct p4_drm, drm);
	if (IS_ERR(p4))
		return PTR_ERR(p4);
	drm = &p4->drm;
	spin_lock_init(&p4->flip_lock);

	p4->dsi = esp32p4_dsi_create(dev, &p4_dsi_ops, p4);
	if (IS_ERR(p4->dsi))
		return dev_err_probe(dev, PTR_ERR(p4->dsi), "DSI setup failed\n");
	ret = devm_add_action_or_reset(dev, p4_destroy_dsi, p4->dsi);
	if (ret)
		return ret;

	const struct espressif_drm_pipeline_cfg pipe_cfg = {
		.min_width = P4_MIN_W, .max_width = P4_MAX_W,
		.min_height = P4_MIN_H, .max_height = P4_MAX_H,
		.mode_funcs = &p4_mode_config_funcs,
		.formats = formats, .num_formats = ARRAY_SIZE(formats),
		.plane_funcs = &p4_plane_funcs,
		.plane_helpers = &p4_plane_helper_funcs,
		.crtc_funcs = &p4_crtc_funcs,
		.crtc_helpers = &p4_crtc_helper_funcs,
		.encoder_funcs = &p4_encoder_funcs,
		.encoder_type = DRM_MODE_ENCODER_DSI,
	};

	ret = espressif_drm_init_pipeline(drm, &p4->primary, &p4->crtc,
					  &p4->encoder, &pipe_cfg);
	if (ret)
		return ret;

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;

	irq = esp32p4_dsi_irq_number(p4->dsi);
	if (irq < 0)
		return irq;
	ret = devm_request_irq(dev, irq, p4_irq, IRQF_SHARED, dev_name(dev), p4);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, p4);

	/*
	 * Registering the MIPI DSI host populates and probes DT panel children.
	 * When the panel attaches, p4_panel_attached() connects the panel
	 * bridge and registers the DRM device.
	 */
	ret = esp32p4_dsi_register_host(p4->dsi);
	if (ret)
		return dev_err_probe(dev, ret, "DSI host register failed\n");

	return 0;
}

static void p4_remove(struct platform_device *pdev)
{
	struct p4_drm *p4 = platform_get_drvdata(pdev);

	if (p4->registered) {
		drm_dev_unplug(&p4->drm);
		drm_atomic_helper_shutdown(&p4->drm);
		p4->registered = false;
	}
	esp32p4_dsi_unregister_host(p4->dsi);
}

static void p4_shutdown(struct platform_device *pdev)
{
	struct p4_drm *p4 = platform_get_drvdata(pdev);

	if (p4->registered)
		drm_atomic_helper_shutdown(&p4->drm);
}

static const struct of_device_id p4_match[] = {
	{ .compatible = "espressif,esp32p4-dsi-drm" },
	{ }
};
MODULE_DEVICE_TABLE(of, p4_match);

static struct platform_driver p4_driver = {
	.probe = p4_probe,
	.remove = p4_remove,
	.shutdown = p4_shutdown,
	.driver = {
		.name = "esp32p4-dsi-drm",
		.of_match_table = p4_match,
	},
};

module_platform_driver(p4_driver);
MODULE_DESCRIPTION("ESP32-P4 MIPI DSI atomic DRM/KMS driver");
MODULE_LICENSE("GPL");
