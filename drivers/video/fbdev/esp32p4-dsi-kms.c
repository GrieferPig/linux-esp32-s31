// SPDX-License-Identifier: GPL-2.0-only
/* ESP32-P4 MIPI DSI atomic scanout; scanout frames live in reserved PSRAM. */

#include <linux/dma-mapping.h>
#include <linux/genalloc.h>
#include <linux/interrupt.h>
#include <linux/ioport.h>
#include <linux/iosys-map.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/soc/espressif/esp32p4.h>

#include <asm/esp32p4_mmu.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_drv.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_vblank.h>

#include "esp32p4-dsi.h"

#define P4_DSI_COMPAT "espressif,esp32p4-dsi-kms"
#define P4_WIDTH 720
#define P4_HEIGHT 1280
#define P4_PITCH (P4_WIDTH * 2)
#define P4_FRAME_BYTES (P4_PITCH * P4_HEIGHT)
#define P4_FRAMES 3 /* two page-flip buffers and one DRM fbdev client */

struct p4_kms {
	struct drm_device drm;
	struct drm_connector connector;
	struct drm_simple_display_pipe pipe;
	struct esp32p4_dsi *dsi;
	struct gen_pool *pool;
	phys_addr_t base;
	size_t bytes;
	spinlock_t flip_lock;
	struct drm_pending_vblank_event *event;
	bool running;
	bool vblank_active;
};

static const struct drm_display_mode p4_mode = {
	DRM_MODE("720x1280", DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
		 80000, 720, 830, 832, 937, 0, 1280, 1380, 1382, 1482, 0, 0),
};

static struct p4_kms *to_p4(struct drm_device *drm)
{
	return container_of(drm, struct p4_kms, drm);
}

static int p4_flush(dma_addr_t addr, unsigned int size)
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
	struct drm_gem_dma_object *dma = to_drm_gem_dma_obj(obj);

	gen_pool_free(to_p4(obj->dev)->pool, dma->dma_addr, obj->size);
	drm_gem_object_release(obj);
	kfree(dma);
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
	sg_set_page(sgt->sgl, pfn_to_page(PHYS_PFN(dma->dma_addr)), obj->size, 0);
	return sgt;
}

/*
 * Scanout objects are shared between devices by PRIME, not CPU userspace
 * aliases. fbdev's kernel client has a shadow and writes back only its own
 * dirty pixels; memory imported by PPA is never cache-written by KMS.
 */
static const struct drm_gem_object_funcs p4_gem_funcs = {
	.free = p4_gem_free,
	.get_sg_table = p4_gem_sg_table,
	.vmap = drm_gem_dma_object_vmap,
};

static int p4_dumb_create(struct drm_file *file, struct drm_device *drm,
			 struct drm_mode_create_dumb *args)
{
	struct p4_kms *p4 = to_p4(drm);
	struct drm_gem_dma_object *dma;
	unsigned long addr;
	size_t size = PAGE_ALIGN(P4_FRAME_BYTES);
	int ret;

	if (args->width != P4_WIDTH || args->height != P4_HEIGHT || args->bpp != 16)
		return -EINVAL;
	dma = kzalloc(sizeof(*dma), GFP_KERNEL);
	if (!dma)
		return -ENOMEM;
	addr = gen_pool_alloc(p4->pool, size);
	if (!addr) {
		kfree(dma);
		return -ENOSPC;
	}

	dma->base.funcs = &p4_gem_funcs;
	drm_gem_private_object_init(drm, &dma->base, size);
	dma->dma_addr = addr;
	dma->vaddr = (void *)addr;
	memset(dma->vaddr, 0, size);
	ret = p4_flush(addr, size);
	if (!ret)
		ret = drm_gem_handle_create(file, &dma->base, &args->handle);
	drm_gem_object_put(&dma->base);
	if (ret)
		return ret;
	args->size = size;
	args->pitch = P4_PITCH;
	return 0;
}

static int p4_fb_dirty(struct drm_framebuffer *fb, struct drm_file *file,
		       unsigned int flags, unsigned int color,
		       struct drm_clip_rect *clips, unsigned int nclips)
{
	struct drm_gem_dma_object *dma = drm_fb_dma_get_gem_obj(fb, 0);
	unsigned int y0 = P4_HEIGHT, y1 = 0, i;

	if (file)
		return -EOPNOTSUPP;

	if (!nclips)
		return p4_flush(dma->dma_addr, P4_FRAME_BYTES);

	for (i = 0; i < nclips; i++) {
		y0 = min_t(unsigned int, y0, clips[i].y1);
		y1 = max_t(unsigned int, y1, clips[i].y2);
	}
	y1 = min_t(unsigned int, y1, P4_HEIGHT);
	if (y1 <= y0)
		return 0;
	return p4_flush(dma->dma_addr + round_down(y0 * P4_PITCH, 64),
			ALIGN(y1 * P4_PITCH, 64) - round_down(y0 * P4_PITCH, 64));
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
	    cmd->pitches[0] != P4_PITCH ||
	    cmd->width != P4_WIDTH || cmd->height != P4_HEIGHT)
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

static int p4_get_modes(struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &p4_mode);
	if (!mode)
		return 0;
	drm_mode_probed_add(connector, mode);
	return 1;
}

static const struct drm_connector_helper_funcs p4_connector_helper_funcs = {
	.get_modes = p4_get_modes,
};

static const struct drm_connector_funcs p4_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static enum drm_mode_status
p4_mode_valid(struct drm_simple_display_pipe *pipe,
	      const struct drm_display_mode *mode)
{
	return drm_mode_equal(mode, &p4_mode) ? MODE_OK : MODE_BAD;
}

static void p4_event_done(struct p4_kms *p4)
{
	unsigned long flags;

	if (!p4->event)
		return;
	spin_lock_irqsave(&p4->drm.event_lock, flags);
	drm_crtc_send_vblank_event(&p4->pipe.crtc, p4->event);
	p4->event = NULL;
	spin_unlock_irqrestore(&p4->drm.event_lock, flags);
}

static void p4_pipe_enable(struct drm_simple_display_pipe *pipe,
			  struct drm_crtc_state *crtc,
			  struct drm_plane_state *plane)
{
	struct p4_kms *p4 = to_p4(pipe->crtc.dev);
	struct drm_gem_dma_object *dma = drm_fb_dma_get_gem_obj(plane->fb, 0);
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&p4->flip_lock, flags);
	ret = esp32p4_dsi_queue_frame(p4->dsi, dma->dma_addr);
	if (!ret)
		ret = esp32p4_dsi_start(p4->dsi);
	p4->running = !ret;
	spin_unlock_irqrestore(&p4->flip_lock, flags);
	if (!ret)
		ret = esp32p4_dsi_late_init(p4->dsi);
	if (ret) {
		spin_lock_irqsave(&p4->flip_lock, flags);
		esp32p4_dsi_stop(p4->dsi);
		p4->running = false;
		p4_event_done(p4);
		spin_unlock_irqrestore(&p4->flip_lock, flags);
		drm_err(&p4->drm, "DSI enable failed: %d\n", ret);
		return;
	}
	drm_crtc_vblank_on(&pipe->crtc);
	spin_lock_irqsave(&p4->flip_lock, flags);
	p4->vblank_active = true;
	spin_unlock_irqrestore(&p4->flip_lock, flags);
}

static void p4_pipe_disable(struct drm_simple_display_pipe *pipe)
{
	struct p4_kms *p4 = to_p4(pipe->crtc.dev);
	unsigned long flags;

	spin_lock_irqsave(&p4->flip_lock, flags);
	p4->vblank_active = false;
	esp32p4_dsi_stop(p4->dsi);
	p4->running = false;
	p4_event_done(p4);
	spin_unlock_irqrestore(&p4->flip_lock, flags);
	drm_crtc_vblank_off(&pipe->crtc);
}

static void p4_pipe_update(struct drm_simple_display_pipe *pipe,
			   struct drm_plane_state *old)
{
	struct p4_kms *p4 = to_p4(pipe->crtc.dev);
	struct drm_plane_state *plane = pipe->plane.state;
	struct drm_crtc_state *crtc = pipe->crtc.state;
	unsigned long flags;
	int ret = 0;

	if (!plane->fb)
		return;
	spin_lock_irqsave(&p4->flip_lock, flags);
	if (p4->running && old->fb != plane->fb) {
		struct drm_gem_dma_object *dma = drm_fb_dma_get_gem_obj(plane->fb, 0);

		ret = esp32p4_dsi_queue_frame(p4->dsi, dma->dma_addr);
	}
	if (crtc->event && !drm_WARN_ON(&p4->drm, p4->event)) {
		p4->event = crtc->event;
		crtc->event = NULL;
	}
	if (ret)
		p4_event_done(p4);
	spin_unlock_irqrestore(&p4->flip_lock, flags);
}

static int p4_enable_vblank(struct drm_simple_display_pipe *pipe)
{
	/* Frame done always remains on to re-arm VDMA. */
	return 0;
}

static void p4_disable_vblank(struct drm_simple_display_pipe *pipe)
{
}

static const struct drm_simple_display_pipe_funcs p4_pipe_funcs = {
	.mode_valid = p4_mode_valid,
	.enable = p4_pipe_enable,
	.disable = p4_pipe_disable,
	.update = p4_pipe_update,
	.enable_vblank = p4_enable_vblank,
	.disable_vblank = p4_disable_vblank,
};

static irqreturn_t p4_irq(int irq, void *data)
{
	struct p4_kms *p4 = data;
	int ret;

	spin_lock(&p4->flip_lock);
	ret = p4->running ? esp32p4_dsi_irq(p4->dsi) : 0;
	if (ret > 0 && p4->vblank_active) {
		drm_crtc_handle_vblank(&p4->pipe.crtc);
		p4_event_done(p4);
	} else if (ret < 0) {
		esp32p4_dsi_stop(p4->dsi);
		p4->running = false;
		p4_event_done(p4);
	}
	spin_unlock(&p4->flip_lock);
	return ret ? IRQ_HANDLED : IRQ_NONE;
}

DEFINE_DRM_GEM_DMA_FOPS(p4_drm_fops);

static const struct drm_driver p4_drm_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.name = "esp32p4-dsi",
	.desc = "ESP32-P4 MIPI DSI",
	.major = 1,
	.fops = &p4_drm_fops,
	.dumb_create = p4_dumb_create,
	DRM_FBDEV_DMA_DRIVER_OPS,
};

static void p4_release_pool(struct drm_device *drm, void *data)
{
	struct p4_kms *p4 = data;

	esp32p4_mmu_unmap_media(p4->base, p4->bytes);
	release_mem_region(p4->base, p4->bytes);
}

static int p4_init_pool(struct p4_kms *p4, struct device *dev)
{
	struct device_node *mem;
	struct reserved_mem *rmem;
	size_t size = P4_FRAMES * PAGE_ALIGN(P4_FRAME_BYTES);
	int ret;

	mem = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!mem)
		return -EINVAL;
	rmem = of_reserved_mem_lookup(mem);
	of_node_put(mem);
	if (!rmem || !IS_ALIGNED(rmem->base, PAGE_SIZE) || rmem->size < size)
		return -EINVAL;

	p4->base = rmem->base;
	p4->bytes = size;
	if (!request_mem_region(p4->base, size, dev_name(dev)))
		return -EBUSY;
	ret = esp32p4_mmu_map_media(p4->base, size);
	if (ret) {
		release_mem_region(p4->base, size);
		return ret;
	}
	ret = drmm_add_action_or_reset(&p4->drm, p4_release_pool, p4);
	if (ret)
		return ret;
	p4->pool = gen_pool_create(PAGE_SHIFT, -1);
	if (!p4->pool)
		return -ENOMEM;
	return gen_pool_add(p4->pool, p4->base, size, -1);
}

static void p4_destroy_pool(struct drm_device *drm, void *data)
{
	struct p4_kms *p4 = data;

	if (p4->pool)
		gen_pool_destroy(p4->pool);
}

static void p4_destroy_dsi(void *data)
{
	esp32p4_dsi_destroy(data);
}

static int p4_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const u32 formats[] = { DRM_FORMAT_RGB565 };
	struct esp32p4_dsi_config cfg = {
		.width = P4_WIDTH,
		.height = P4_HEIGHT,
		.frame_flip = true,
	};
	struct drm_device *drm;
	struct p4_kms *p4;
	int ret, irq;

	p4 = devm_drm_dev_alloc(dev, &p4_drm_driver, struct p4_kms, drm);
	if (IS_ERR(p4))
		return PTR_ERR(p4);
	drm = &p4->drm;
	spin_lock_init(&p4->flip_lock);
	ret = drmm_add_action_or_reset(drm, p4_destroy_pool, p4);
	if (ret)
		return ret;
	ret = p4_init_pool(p4, dev);
	if (ret)
		return dev_err_probe(dev, ret, "scanout PSRAM pool unavailable\n");
	cfg.fb_dma = p4->base;
	p4->dsi = esp32p4_dsi_create(dev, &cfg);
	if (IS_ERR(p4->dsi))
		return dev_err_probe(dev, PTR_ERR(p4->dsi), "DSI setup failed\n");
	ret = devm_add_action_or_reset(dev, p4_destroy_dsi, p4->dsi);
	if (ret)
		return ret;
	ret = esp32p4_dsi_probe(p4->dsi);
	if (ret)
		return dev_err_probe(dev, ret, "DSI probe failed\n");

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.min_width = P4_WIDTH;
	drm->mode_config.max_width = P4_WIDTH;
	drm->mode_config.min_height = P4_HEIGHT;
	drm->mode_config.max_height = P4_HEIGHT;
	drm->mode_config.preferred_depth = 16;
	drm->mode_config.funcs = &p4_mode_config_funcs;

	drm_connector_helper_add(&p4->connector, &p4_connector_helper_funcs);
	ret = drm_connector_init(drm, &p4->connector, &p4_connector_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (ret)
		return ret;

	ret = drm_simple_display_pipe_init(drm, &p4->pipe, &p4_pipe_funcs,
					   formats, ARRAY_SIZE(formats), NULL,
					   &p4->connector);
	if (ret)
		return ret;
	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);
	irq = esp32p4_dsi_irq_number(p4->dsi);
	if (irq < 0)
		return irq;
	ret = devm_request_irq(dev, irq, p4_irq, IRQF_SHARED, dev_name(dev), p4);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, drm);
	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;
	drm_client_setup_with_fourcc(drm, DRM_FORMAT_RGB565);
	return 0;
}

static void p4_remove(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);

	drm_dev_unplug(drm);
	drm_atomic_helper_shutdown(drm);
}

static void p4_shutdown(struct platform_device *pdev)
{
	drm_atomic_helper_shutdown(platform_get_drvdata(pdev));
}

static const struct of_device_id p4_match[] = {
	{ .compatible = P4_DSI_COMPAT },
	{ }
};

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
MODULE_DESCRIPTION("ESP32-P4 atomic MIPI DSI scanout");
MODULE_LICENSE("GPL");
