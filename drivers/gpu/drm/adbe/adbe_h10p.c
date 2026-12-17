// SPDX-License-Identifier: GPL-2.0-only
/*
 * DRM/KMS driver for the Apple A11 (T8015) display pipe, disp0.
 *
 * The boot loader leaves the MIPI DSI link, the panel, the timing generator
 * and the first layer pipe running. This driver adopts that mode and never
 * programs timings, clocks or the link. It offers one primary plane in the
 * boot layer's pixel format, whose format word it keeps.
 *
 * The block is iOS's UnifiedPipeline (IOMFB::UPPipe_H10P), not the A8 to A10
 * pipe of adbe_drv.c: there is no parameter FIFO. iOS programs the pipe's
 * blocks through register streams, either directly (its "PIO" run mode) or
 * through a DMA engine and a small M3 core that apply them at frame time.
 * This driver stays in the first mode and never starts the M3.
 *
 * The window shows the registers twice, the second time 2 MiB above the
 * first. In its PIO mode iOS reads and writes everything through the second
 * view and writes no trigger after a frame's registers; only its emergency
 * black frame goes through the first. So the second view is taken to hold
 * writes until the pipe applies them at a frame boundary, and the first to
 * take them at once; status registers read the same in both. A flip writes
 * the stride and then the base of the first layer pipe (GenPipe 0, at
 * 0x50000). Probe confirms the model without anything changing on screen:
 * a copy of the boot picture is written through the second view, and if the
 * first view then reads it back, flips go through the second and complete
 * once the first shows them. Otherwise they go through the first, at the
 * risk of tearing, and complete at the next vblank.
 *
 * The layer reads memory through the display DART, which the boot loader
 * leaves in bypass with DRAM at bus address 0; the layer's base registers
 * hold 32 bits of bus address. Probe confirms the bypass by reading the
 * DART and its SMMU, never writing them, and requires the live layer to show
 * the boot framebuffer; otherwise the display is left to simpledrm.
 * Scanout buffers are ordinary DMA allocations inside that 4 GiB window.
 *
 * Disabling the CRTC scans out the boot framebuffer, which is cleared to
 * black once a client frame has replaced the boot picture.
 */

#include <linux/aperture.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <linux/timer.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_dumb_buffers.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

/* The second view of the registers, which holds writes for a frame boundary. */
#define H10P_BANK		0x200000
#define H10P_BANKS		2

/* Interrupts, first bank. Status is write-one-to-clear. */
#define H10P_INT_STATUS		0x45818
#define H10P_INT_ENABLE		0x4581c
#define INT_UNDERRUN		BIT(3)
#define INT_SF_OVERFLOW		BIT(11)
#define INT_VBI			BIT(20)
#define INT_AXI_RD_ERR		BIT(30)
#define INT_AXI_WR_ERR		BIT(31)
/*
 * Bit 0 is a handshake with the M3 that iOS acknowledges on its own; it is
 * never enabled or cleared here.
 */
#define INT_ERRORS		(INT_UNDERRUN | INT_SF_OVERFLOW | \
				 INT_AXI_RD_ERR | INT_AXI_WR_ERR)

/* iOS refuses any other version of the status registers. */
#define H10P_VERSION		0x46020
#define H10P_VERSION_ID		GENMASK(7, 0)
#define H10P_VERSION_A0		0x41
#define H10P_VERSION_B0		0x42

/*
 * GenPipe 0, the first layer pipe; plane 0 of each pair of registers. iBoot
 * leaves it in a two-plane format (iOS's 'b3a8': x2r10g10b10 in plane 0, an
 * 8-bit alpha plane in plane 1), of which only plane 0 is changed here.
 */
#define H10P_GP0		0x50000
#define GP_ENABLE		0x04
#define GP_ENABLE_ON		BIT(31)
#define GP_FORMAT		0x1c
#define GP_BASE			0x20
#define GP_STRIDE		0x28
#define GP_SRC_SIZE		0x38	/* width << 16 | height */

/* The display DART (T8015) and the SMMU in front of it, read only. */
#define DART_TCR(sid)		(0x100 + 4 * (sid))
#define SMMU_TCR		0x0c	/* a byte per stream */
#define SMMU_TCR_TRANSLATE(sid)	BIT(8 * (sid) + 7)
#define SMMU_BYPASS		0x2c	/* where bus address 0 lands, >> 24 */
#define SMMU_BYPASS_SHIFT	24
#define DART_STREAMS		2	/* the Apple device tree's sids = 3 */

#define H10P_ALIGN		64	/* layer base and stride, as iOS declares them */
#define H10P_ADDR_TAG		(H10P_ALIGN - 1)
#define H10P_MIN_SIZE		32
#define H10P_MAX_SIZE		4096
#define H10P_BUS_LIMIT		BIT_ULL(32)
#define H10P_IRQS		5
#define H10P_FLIP_TIMEOUT_MS	100
#define H10P_FRAME_MS		17	/* one 60 Hz frame, rounded up */
#define H10P_LATCH_WAIT_US	(6 * H10P_FRAME_MS * USEC_PER_MSEC)

static bool takeover = true;
module_param(takeover, bool, 0444);
MODULE_PARM_DESC(takeover,
		 "Take the display over after the checks (default: on; off only reports what probe found)");

static int commit_bank = -1;
module_param(commit_bank, int, 0444);
MODULE_PARM_DESC(commit_bank,
		 "Register bank flips are written to: -1 found at probe (default), 0 or 1 forced");

struct h10p {
	struct drm_device drm;
	struct drm_plane plane;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
	void __iomem *regs;

	/* The panel mode iBoot left running, and its boot framebuffer. */
	struct drm_display_mode mode;
	struct resource boot;
	void *boot_va;
	u32 format;		/* DRM fourcc of the boot layer */
	u32 pitch;		/* boot framebuffer stride */
	u64 bus_offset;		/* CPU address of bus address 0 */
	u32 boot_base[H10P_BANKS];
	u32 boot_stride[H10P_BANKS];
	u32 saved_inten;

	/* The bank flips are written to; latched: the first bank follows. */
	unsigned int bank;
	bool latched;

	/* Staged by the plane update, written by the CRTC flush. */
	u32 next_base;
	u32 next_stride;
	bool next_dirty;
	/* Commit tail only. */
	u32 cur_base;
	bool boot_black;

	u32 inten;
	bool vbl_enabled;

	/* Protected by drm.event_lock. */
	struct drm_pending_vblank_event *event;
	u32 event_base;
	unsigned long event_deadline;
	struct timer_list flip_timer;

	bool kms;
};

static struct h10p *to_h10p(struct drm_device *drm)
{
	return container_of(drm, struct h10p, drm);
}

static void __iomem *h10p_gp0(struct h10p *h10p, unsigned int bank, u32 reg)
{
	return h10p->regs + bank * H10P_BANK + H10P_GP0 + reg;
}

/* Bus address of [cpu, cpu + len); false if not reachable or misaligned. */
static bool h10p_cpu_to_bus(struct h10p *h10p, u64 cpu, u64 len, u32 *bus)
{
	u64 offset = h10p->bus_offset;

	if (!len || cpu < offset || (cpu & H10P_ADDR_TAG) ||
	    cpu - offset >= H10P_BUS_LIMIT ||
	    len > H10P_BUS_LIMIT - (cpu - offset))
		return false;
	*bus = cpu - offset;
	return true;
}

/* Stride first: the base is what a flip is recognised by. */
static void h10p_write_layer(struct h10p *h10p, unsigned int bank, u32 base,
			     u32 stride)
{
	writel(stride, h10p_gp0(h10p, bank, GP_STRIDE));
	writel(base, h10p_gp0(h10p, bank, GP_BASE));
}

static bool h10p_flip_shown(struct h10p *h10p, u32 base)
{
	if (!h10p->latched)
		return true;
	return (readl(h10p_gp0(h10p, 0, GP_BASE)) & ~H10P_ADDR_TAG) == base;
}

static void h10p_set_inten(struct h10p *h10p, u32 inten)
{
	WRITE_ONCE(h10p->inten, inten);
	writel(inten, h10p->regs + H10P_INT_ENABLE);
}

static void h10p_send_event(struct h10p *h10p,
			    struct drm_pending_vblank_event *event)
{
	unsigned long flags;

	if (!event)
		return;
	spin_lock_irqsave(&h10p->drm.event_lock, flags);
	drm_crtc_send_vblank_event(&h10p->crtc, event);
	spin_unlock_irqrestore(&h10p->drm.event_lock, flags);
	drm_crtc_vblank_put(&h10p->crtc);
}

static irqreturn_t h10p_irq(int irq, void *data)
{
	struct h10p *h10p = data;
	struct drm_pending_vblank_event *done = NULL;
	u32 status, errors;

	/*
	 * Read and acknowledge under event_lock, so that a flip armed by the
	 * CRTC flush never completes on a boundary from before its write.
	 */
	spin_lock(&h10p->drm.event_lock);
	status = readl(h10p->regs + H10P_INT_STATUS) & READ_ONCE(h10p->inten);
	if (!status) {
		spin_unlock(&h10p->drm.event_lock);
		return IRQ_NONE;
	}
	writel(status, h10p->regs + H10P_INT_STATUS);
	if ((status & INT_VBI) && h10p->event &&
	    h10p_flip_shown(h10p, h10p->event_base)) {
		done = h10p->event;
		h10p->event = NULL;
	}
	spin_unlock(&h10p->drm.event_lock);

	errors = status & INT_ERRORS;
	if (errors)
		dev_warn_ratelimited(h10p->drm.dev, "pipe error bits %#x\n",
				     errors);
	if ((status & INT_VBI) && READ_ONCE(h10p->vbl_enabled))
		drm_crtc_handle_vblank(&h10p->crtc);
	h10p_send_event(h10p, done);

	return IRQ_HANDLED;
}

/* Safety net: never leave a flip pending if no interrupt completes it. */
static void h10p_flip_timeout(struct timer_list *t)
{
	struct h10p *h10p = timer_container_of(h10p, t, flip_timer);
	struct drm_pending_vblank_event *done;
	unsigned long flags;

	spin_lock_irqsave(&h10p->drm.event_lock, flags);
	done = h10p->event;
	/* An expiry armed for an earlier flip is not this one's. */
	if (done && time_before(jiffies, h10p->event_deadline))
		done = NULL;
	else
		h10p->event = NULL;
	spin_unlock_irqrestore(&h10p->drm.event_lock, flags);
	if (!done)
		return;

	dev_warn_ratelimited(h10p->drm.dev, "flip not shown in %u ms\n",
			     H10P_FLIP_TIMEOUT_MS);
	h10p_send_event(h10p, done);
}

static int h10p_plane_atomic_check(struct drm_plane *plane,
				   struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct h10p *h10p = to_h10p(plane->dev);
	struct drm_crtc_state *crtc_state = NULL;
	struct drm_framebuffer *fb = new_state->fb;
	dma_addr_t addr;
	u32 bus;
	u64 len;
	int ret;

	if (new_state->crtc)
		crtc_state = drm_atomic_get_new_crtc_state(state,
							   new_state->crtc);
	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  false, false);
	if (ret || !new_state->visible)
		return ret;

	if (fb->pitches[0] % H10P_ALIGN ||
	    fb->pitches[0] < fb->format->cpp[0] * h10p->mode.hdisplay ||
	    fb->pitches[0] > SZ_32K) {
		drm_dbg_kms(plane->dev, "pitch %u unsupported\n",
			    fb->pitches[0]);
		return -EINVAL;
	}
	addr = drm_fb_dma_get_gem_addr(fb, new_state, 0);
	len = (u64)fb->pitches[0] * h10p->mode.vdisplay;
	if (!h10p_cpu_to_bus(h10p, addr, len, &bus)) {
		drm_dbg_kms(plane->dev, "buffer %pad not reachable by the pipe\n",
			    &addr);
		return -EINVAL;
	}

	return 0;
}

static void h10p_plane_atomic_update(struct drm_plane *plane,
				     struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct h10p *h10p = to_h10p(plane->dev);
	struct drm_framebuffer *fb = new_state->fb;
	dma_addr_t addr;
	u32 bus;

	if (!new_state->visible)
		return;
	addr = drm_fb_dma_get_gem_addr(fb, new_state, 0);
	/* Checked in atomic_check. */
	if (!h10p_cpu_to_bus(h10p, addr, H10P_ALIGN, &bus))
		return;
	h10p->next_base = bus;
	h10p->next_stride = fb->pitches[0];
	h10p->next_dirty = true;
}

static const struct drm_plane_helper_funcs h10p_plane_helper_funcs = {
	.atomic_check = h10p_plane_atomic_check,
	.atomic_update = h10p_plane_atomic_update,
};

static const struct drm_plane_funcs h10p_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static const u64 h10p_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID
};

static int h10p_crtc_atomic_check(struct drm_crtc *crtc,
				  struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, crtc);
	struct h10p *h10p = to_h10p(crtc->dev);

	if (!crtc_state->enable)
		return 0;
	if (crtc_state->mode.hdisplay != h10p->mode.hdisplay ||
	    crtc_state->mode.vdisplay != h10p->mode.vdisplay)
		return -EINVAL;

	return drm_atomic_helper_check_crtc_primary_plane(crtc_state);
}

static void h10p_crtc_atomic_flush(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, crtc);
	struct h10p *h10p = to_h10p(crtc->dev);
	struct drm_pending_vblank_event *event = crtc_state->event;
	unsigned long flags;

	crtc_state->event = NULL;
	if (h10p->next_dirty) {
		bool armed = event && !drm_crtc_vblank_get(crtc);

		h10p->next_dirty = false;
		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		/* A boundary from before the write must not complete it. */
		writel(INT_VBI, h10p->regs + H10P_INT_STATUS);
		h10p_write_layer(h10p, h10p->bank, h10p->next_base,
				 h10p->next_stride);
		if (armed) {
			h10p->event = event;
			h10p->event_base = h10p->next_base;
			h10p->event_deadline = jiffies +
				msecs_to_jiffies(H10P_FLIP_TIMEOUT_MS);
			event = NULL;
		}
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
		h10p->cur_base = h10p->next_base;
		if (armed) {
			mod_timer(&h10p->flip_timer, h10p->event_deadline);
			return;
		}
	}
	if (!event)
		return;

	/* Nothing written: complete at the next vblank, or now if it is off. */
	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	if (!drm_crtc_vblank_get(crtc))
		drm_crtc_arm_vblank_event(crtc, event);
	else
		drm_crtc_send_vblank_event(crtc, event);
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

static void h10p_crtc_atomic_enable(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	drm_crtc_vblank_on(crtc);
}

/* Show the boot framebuffer, in every bank it was found in. */
static void h10p_park(struct h10p *h10p)
{
	unsigned long flags;
	unsigned int bank;

	spin_lock_irqsave(&h10p->drm.event_lock, flags);
	for (bank = 0; bank < H10P_BANKS; bank++)
		h10p_write_layer(h10p, bank, h10p->boot_base[bank],
				 h10p->boot_stride[bank]);
	spin_unlock_irqrestore(&h10p->drm.event_lock, flags);
	h10p->cur_base = h10p->boot_base[0] & ~H10P_ADDR_TAG;
}

static void h10p_crtc_atomic_disable(struct drm_crtc *crtc,
				     struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, crtc);
	struct h10p *h10p = to_h10p(crtc->dev);
	struct drm_pending_vblank_event *done;
	unsigned long flags;

	timer_delete_sync(&h10p->flip_timer);
	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	done = h10p->event;
	h10p->event = NULL;
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	h10p_send_event(h10p, done);

	drm_crtc_vblank_off(crtc);
	h10p->next_dirty = false;
	h10p_park(h10p);

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	if (crtc_state->event && !crtc_state->active) {
		drm_crtc_send_vblank_event(crtc, crtc_state->event);
		crtc_state->event = NULL;
	}
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

static int h10p_enable_vblank(struct drm_crtc *crtc)
{
	struct h10p *h10p = to_h10p(crtc->dev);

	/* VBI stays latched while masked: a stale one is not this vblank. */
	writel(INT_VBI, h10p->regs + H10P_INT_STATUS);
	WRITE_ONCE(h10p->vbl_enabled, true);
	h10p_set_inten(h10p, INT_ERRORS | INT_VBI);

	return 0;
}

static void h10p_disable_vblank(struct drm_crtc *crtc)
{
	struct h10p *h10p = to_h10p(crtc->dev);

	h10p_set_inten(h10p, INT_ERRORS);
	WRITE_ONCE(h10p->vbl_enabled, false);
}

static const struct drm_crtc_helper_funcs h10p_crtc_helper_funcs = {
	.atomic_check = h10p_crtc_atomic_check,
	.atomic_flush = h10p_crtc_atomic_flush,
	.atomic_enable = h10p_crtc_atomic_enable,
	.atomic_disable = h10p_crtc_atomic_disable,
};

static const struct drm_crtc_funcs h10p_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = h10p_enable_vblank,
	.disable_vblank = h10p_disable_vblank,
};

static int h10p_connector_get_modes(struct drm_connector *connector)
{
	struct h10p *h10p = to_h10p(connector->dev);

	return drm_connector_helper_get_modes_fixed(connector, &h10p->mode);
}

static const struct drm_connector_helper_funcs h10p_connector_helper_funcs = {
	.get_modes = h10p_connector_get_modes,
};

static const struct drm_connector_funcs h10p_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_mode_config_funcs h10p_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/*
 * The CRTC is enabled before the planes, so a flip always has vblank. Once
 * a client frame is shown, the boot picture is cleared, so that disabling
 * the CRTC shows black.
 */
static void h10p_commit_tail(struct drm_atomic_commit *state)
{
	struct drm_device *drm = state->dev;
	struct h10p *h10p = to_h10p(drm);

	drm_atomic_helper_commit_modeset_disables(drm, state);
	drm_atomic_helper_commit_modeset_enables(drm, state);
	drm_atomic_helper_commit_planes(drm, state,
					DRM_PLANE_COMMIT_ACTIVE_ONLY);
	drm_atomic_helper_fake_vblank(state);
	drm_atomic_helper_wait_for_flip_done(drm, state);
	if (!h10p->boot_black &&
	    h10p->cur_base != (h10p->boot_base[0] & ~H10P_ADDR_TAG)) {
		memset(h10p->boot_va, 0, resource_size(&h10p->boot));
		h10p->boot_black = true;
	}
	drm_atomic_helper_commit_hw_done(state);
	drm_atomic_helper_cleanup_planes(drm, state);
}

static const struct drm_mode_config_helper_funcs h10p_mode_config_helpers = {
	.atomic_commit_tail = h10p_commit_tail,
};

static int h10p_dumb_create(struct drm_file *file, struct drm_device *drm,
			    struct drm_mode_create_dumb *args)
{
	int ret;

	ret = drm_mode_size_dumb(drm, args, H10P_ALIGN, 0);
	if (ret)
		return ret;

	return drm_gem_dma_dumb_create_internal(file, drm, args);
}

DEFINE_DRM_GEM_DMA_FOPS(h10p_fops);

static const struct drm_driver h10p_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &h10p_fops,
	DRM_GEM_DMA_DRIVER_OPS_WITH_DUMB_CREATE(h10p_dumb_create),
	DRM_FBDEV_DMA_DRIVER_OPS,
	.name = "adbe-h10p",
	.desc = "Apple A11 display pipe",
	.major = 1,
	.minor = 0,
};

/*
 * The simple-framebuffer the bootloader describes for the running scanout.
 * Returns it with a reference held, or an ERR_PTR.
 */
static struct device_node *h10p_find_boot_fb(struct h10p *h10p)
{
	struct device_node *np;
	const char *format = "";
	u32 width = 0, height = 0, stride = 0;
	int ret;

	for_each_child_of_node(of_chosen, np) {
		if (!of_device_is_compatible(np, "simple-framebuffer") ||
		    !of_device_is_available(np))
			continue;

		ret = of_reserved_mem_region_to_resource(np, 0, &h10p->boot);
		if (ret)
			ret = of_address_to_resource(np, 0, &h10p->boot);
		if (!ret)
			ret = of_property_read_u32(np, "width", &width) ?:
			      of_property_read_u32(np, "height", &height) ?:
			      of_property_read_u32(np, "stride", &stride) ?:
			      of_property_read_string(np, "format", &format);
		if (!ret && !strcmp(format, "x2r10g10b10"))
			h10p->format = DRM_FORMAT_XRGB2101010;
		else if (!ret && !strcmp(format, "x8r8g8b8"))
			h10p->format = DRM_FORMAT_XRGB8888;
		if (ret || !h10p->format ||
		    width < H10P_MIN_SIZE || width > H10P_MAX_SIZE ||
		    height < H10P_MIN_SIZE || height > H10P_MAX_SIZE ||
		    stride < width * 4 || stride > SZ_32K ||
		    stride % H10P_ALIGN ||
		    resource_size(&h10p->boot) < (u64)stride * height) {
			dev_err(h10p->drm.dev,
				"boot framebuffer %ux%u, stride %u, %s not supported\n",
				width, height, stride, format);
			of_node_put(np);
			return ERR_PTR(-EINVAL);
		}
		/* The fixed mode of the panel, at simpledrm's nominal size. */
		h10p->mode = (struct drm_display_mode) {
			DRM_MODE_INIT(60, width, height,
				      DRM_MODE_RES_MM(width, 96ul),
				      DRM_MODE_RES_MM(height, 96ul))
		};
		h10p->pitch = stride;
		return np;
	}

	return ERR_PTR(-ENODEV);
}

/*
 * Retire the firmware framebuffer. The aperture helpers unplug simpledrm if
 * it is bound; a simple-framebuffer device it has not bound yet is
 * destroyed, so it cannot take the boot framebuffer back later.
 */
static int h10p_take_boot_fb(struct h10p *h10p, struct device_node *fb_np)
{
	struct platform_device *fb;
	int ret;

	ret = aperture_remove_conflicting_devices(h10p->boot.start,
						  resource_size(&h10p->boot),
						  h10p_drm_driver.name);
	if (ret)
		return ret;

	fb = of_find_device_by_node(fb_np);
	if (fb) {
		of_platform_device_destroy(&fb->dev, NULL);
		put_device(&fb->dev);
	}

	return 0;
}

/* The pipe must be scanning out the boot framebuffer as iBoot left it. */
static int h10p_adopt(struct h10p *h10p)
{
	struct device *dev = h10p->drm.dev;
	u32 version, live, size, expect, enable, format[H10P_BANKS];
	unsigned int bank;

	version = FIELD_GET(H10P_VERSION_ID,
			    readl(h10p->regs + H10P_VERSION));
	if (version != H10P_VERSION_A0 && version != H10P_VERSION_B0)
		return dev_err_probe(dev, -ENODEV,
				     "unknown pipe version %#x\n", version);

	for (bank = 0; bank < H10P_BANKS; bank++) {
		h10p->boot_base[bank] = readl(h10p_gp0(h10p, bank, GP_BASE));
		h10p->boot_stride[bank] = readl(h10p_gp0(h10p, bank,
							 GP_STRIDE));
		format[bank] = readl(h10p_gp0(h10p, bank, GP_FORMAT));
	}
	enable = readl(h10p_gp0(h10p, 0, GP_ENABLE));
	size = readl(h10p_gp0(h10p, 0, GP_SRC_SIZE));
	expect = h10p->mode.hdisplay << 16 | h10p->mode.vdisplay;
	dev_info(dev,
		 "pipe version %#x; layer enable %#x, base %#x %#x, stride %u %u, format %#x %#x, size %#x\n",
		 version, enable, h10p->boot_base[0], h10p->boot_base[1],
		 h10p->boot_stride[0], h10p->boot_stride[1],
		 format[0], format[1], size);

	if (!(enable & GP_ENABLE_ON))
		return dev_err_probe(dev, -ENODEV, "first layer is off\n");

	live = h10p->boot_base[0] & ~H10P_ADDR_TAG;
	if (!live || h10p->boot.start < live ||
	    lower_32_bits(h10p->boot.start - live))
		return dev_err_probe(dev, -ENODEV,
				     "layer base %#x is not the boot framebuffer at %pa\n",
				     live, &h10p->boot.start);
	if (h10p->boot_stride[0] != h10p->pitch)
		return dev_err_probe(dev, -ENODEV,
				     "layer stride %u is not the boot framebuffer's %u\n",
				     h10p->boot_stride[0], h10p->pitch);
	if (size != expect)
		dev_warn(dev, "layer size %#x, expected %#x\n", size, expect);

	h10p->bus_offset = h10p->boot.start - live;
	h10p->cur_base = live;
	h10p->saved_inten = readl(h10p->regs + H10P_INT_ENABLE);

	return 0;
}

static void __iomem *h10p_map_dart(struct platform_device *pdev,
				   const char *name)
{
	struct resource *res;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!res)
		return NULL;
	/* Not requested: the DART is not this device's to own. */
	if (res->flags & IORESOURCE_MEM_NONPOSTED)
		return ioremap_np(res->start, resource_size(res));
	return ioremap(res->start, resource_size(res));
}

/*
 * Confirm that the scanout's streams reach memory untranslated, at the bus
 * offset the live layer implies: buffers are plain DMA allocations, which the
 * pipe can only reach through bypass. The SMMU in front of the DART decides
 * (a stream it does not translate is not translated, as iOS's AppleT8015DART
 * enables a stream in the DART first and the SMMU second). iBoot leaves the
 * DART's first stream marked as translating, with no page tables.
 */
static int h10p_check_bypass(struct h10p *h10p, struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	void __iomem *dart, *smmu;
	u32 tcr[DART_STREAMS];
	unsigned int sid;
	u32 smmu_tcr;
	u64 bypass;
	int ret = 0;

	dart = h10p_map_dart(pdev, "dart");
	smmu = h10p_map_dart(pdev, "smmu");
	if (!dart || !smmu) {
		ret = dev_err_probe(dev, -ENODEV,
				    "cannot check the display DART\n");
		goto unmap;
	}

	smmu_tcr = readl(smmu + SMMU_TCR);
	bypass = (u64)readl(smmu + SMMU_BYPASS) << SMMU_BYPASS_SHIFT;
	for (sid = 0; sid < DART_STREAMS; sid++)
		tcr[sid] = readl(dart + DART_TCR(sid));
	dev_info(dev, "display DART TCR %#x %#x, SMMU TCR %#x, bypass at %#llx\n",
		 tcr[0], tcr[1], smmu_tcr, bypass);

	for (sid = 0; sid < DART_STREAMS; sid++) {
		if (smmu_tcr & SMMU_TCR_TRANSLATE(sid)) {
			ret = dev_err_probe(dev, -ENODEV,
					    "display SMMU translates stream %u\n",
					    sid);
			goto unmap;
		}
	}
	if (bypass != h10p->bus_offset)
		ret = dev_err_probe(dev, -ENODEV,
				    "bypass at %#llx, but the layer implies %#llx\n",
				    bypass, h10p->bus_offset);

unmap:
	if (smmu)
		iounmap(smmu);
	if (dart)
		iounmap(dart);
	return ret;
}

/*
 * Find the bank that reaches the pipe, with a copy of the boot picture so
 * that nothing changes on screen: written to the second bank, it must show
 * up in the first. The second bank is tried only if its layer is set up as
 * the first's; the boot picture is restored either way.
 */
static int h10p_calibrate(struct h10p *h10p)
{
	struct device *dev = h10p->drm.dev;
	size_t size = (size_t)h10p->pitch * h10p->mode.vdisplay;
	u32 base = h10p->boot_base[0] & ~H10P_ADDR_TAG;
	dma_addr_t dma;
	void *copy;
	u32 bus, val;
	int ret;

	if (commit_bank == 0 || commit_bank == 1) {
		h10p->bank = commit_bank;
		dev_info(dev, "flips go to bank %u (commit_bank)\n",
			 h10p->bank);
		return 0;
	}

	h10p->bank = 0;
	if ((h10p->boot_base[1] & ~H10P_ADDR_TAG) != base ||
	    h10p->boot_stride[1] != h10p->boot_stride[0] ||
	    readl(h10p_gp0(h10p, 1, GP_FORMAT)) !=
	    readl(h10p_gp0(h10p, 0, GP_FORMAT))) {
		dev_warn(dev, "second bank differs: flips go to the live bank and may tear\n");
		return 0;
	}

	copy = dma_alloc_wc(dev, size, &dma, GFP_KERNEL);
	if (!copy)
		return -ENOMEM;
	if (!h10p_cpu_to_bus(h10p, dma, size, &bus)) {
		ret = -ENODEV;
		goto free;
	}
	memcpy(copy, h10p->boot_va, size);
	wmb();	/* the picture is in memory before the pipe reads it */

	writel(bus, h10p_gp0(h10p, 1, GP_BASE));
	ret = readl_poll_timeout(h10p_gp0(h10p, 0, GP_BASE), val,
				 (val & ~H10P_ADDR_TAG) == bus, 1000,
				 H10P_LATCH_WAIT_US);
	writel(h10p->boot_base[1], h10p_gp0(h10p, 1, GP_BASE));
	if (!ret) {
		h10p->bank = 1;
		h10p->latched = true;
		ret = readl_poll_timeout(h10p_gp0(h10p, 0, GP_BASE), val,
					 (val & ~H10P_ADDR_TAG) == base, 1000,
					 H10P_LATCH_WAIT_US);
		if (ret)
			writel(h10p->boot_base[0], h10p_gp0(h10p, 0, GP_BASE));
		dev_info(dev, "flips go to the second bank, which the pipe latches\n");
	} else {
		dev_warn(dev, "second bank not latched: flips go to the live bank and may tear\n");
	}
	ret = 0;

	/* The pipe may still be reading the copy for the frame in flight. */
	msleep(2 * H10P_FRAME_MS);
free:
	dma_free_wc(dev, size, copy, dma);
	return ret;
}

static int h10p_modeset_init(struct h10p *h10p)
{
	struct drm_device *drm = &h10p->drm;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.min_width = H10P_MIN_SIZE;
	drm->mode_config.min_height = H10P_MIN_SIZE;
	drm->mode_config.max_width = H10P_MAX_SIZE;
	drm->mode_config.max_height = H10P_MAX_SIZE;
	drm->mode_config.preferred_depth =
		h10p->format == DRM_FORMAT_XRGB2101010 ? 30 : 24;
	drm->mode_config.funcs = &h10p_mode_config_funcs;
	drm->mode_config.helper_private = &h10p_mode_config_helpers;

	ret = drm_universal_plane_init(drm, &h10p->plane, BIT(0),
				       &h10p_plane_funcs, &h10p->format, 1,
				       h10p_modifiers, DRM_PLANE_TYPE_PRIMARY,
				       NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&h10p->plane, &h10p_plane_helper_funcs);

	ret = drm_crtc_init_with_planes(drm, &h10p->crtc, &h10p->plane, NULL,
					&h10p_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&h10p->crtc, &h10p_crtc_helper_funcs);

	ret = drmm_encoder_init(drm, &h10p->encoder, NULL,
				DRM_MODE_ENCODER_DSI, NULL);
	if (ret)
		return ret;
	h10p->encoder.possible_crtcs = drm_crtc_mask(&h10p->crtc);

	ret = drm_connector_init(drm, &h10p->connector, &h10p_connector_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (ret)
		return ret;
	drm_connector_helper_add(&h10p->connector,
				 &h10p_connector_helper_funcs);
	ret = drm_connector_attach_encoder(&h10p->connector, &h10p->encoder);
	if (ret)
		return ret;

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;
	drm_mode_config_reset(drm);

	return 0;
}

static int h10p_request_irqs(struct h10p *h10p, struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int count, i, irq, ret;

	/* Every line carries the same status; which one fires is unknown. */
	count = platform_irq_count(pdev);
	if (count < 0)
		return count;
	if (!count)
		return -ENODEV;
	for (i = 0; i < min(count, H10P_IRQS); i++) {
		irq = platform_get_irq(pdev, i);
		if (irq < 0)
			return irq;
		ret = devm_request_irq(dev, irq, h10p_irq, 0, dev_name(dev),
				       h10p);
		if (ret)
			return ret;
	}

	return 0;
}

static int h10p_kms_init(struct h10p *h10p, struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *fb_np;
	int ret;

	fb_np = h10p_find_boot_fb(h10p);
	if (IS_ERR(fb_np))
		return PTR_ERR(fb_np);

	ret = h10p_adopt(h10p);
	if (ret)
		goto put_fb;
	ret = h10p_check_bypass(h10p, pdev);
	if (ret)
		goto put_fb;
	if (!takeover) {
		dev_info(dev, "%ux%u %p4cc adoptable; left to simpledrm (takeover=0)\n",
			 h10p->mode.hdisplay, h10p->mode.vdisplay,
			 &h10p->format);
		ret = -ECANCELED;
		goto put_fb;
	}

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(36));
	if (ret)
		goto put_fb;
	h10p->boot_va = devm_memremap(dev, h10p->boot.start,
				      resource_size(&h10p->boot),
				      MEMREMAP_WC);
	if (IS_ERR(h10p->boot_va)) {
		ret = PTR_ERR(h10p->boot_va);
		goto put_fb;
	}

	ret = h10p_calibrate(h10p);
	if (ret)
		goto put_fb;

	ret = h10p_modeset_init(h10p);
	if (ret)
		goto put_fb;

	/* Mask everything iBoot may have left on, then drop stale status. */
	h10p_set_inten(h10p, 0);
	writel(INT_ERRORS | INT_VBI, h10p->regs + H10P_INT_STATUS);
	ret = h10p_request_irqs(h10p, pdev);
	if (ret)
		goto restore_inten;
	h10p_set_inten(h10p, INT_ERRORS);

	/* From here on simpledrm is gone; the pipe still shows its buffer. */
	ret = h10p_take_boot_fb(h10p, fb_np);
	if (ret) {
		dev_err_probe(dev, ret, "cannot take over the boot framebuffer\n");
		goto restore_inten;
	}
	of_node_put(fb_np);

	return 0;

restore_inten:
	h10p_set_inten(h10p, h10p->saved_inten);
put_fb:
	of_node_put(fb_np);
	return ret;
}

static void h10p_put_runtime(void *dev)
{
	pm_runtime_put_noidle(dev);
}

static int h10p_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dev_pm_domain_list *pd_list;
	struct h10p *h10p;
	int ret;

	h10p = devm_drm_dev_alloc(dev, &h10p_drm_driver, struct h10p, drm);
	if (IS_ERR(h10p))
		return PTR_ERR(h10p);
	timer_setup(&h10p->flip_timer, h10p_flip_timeout, 0);

	h10p->regs = devm_platform_ioremap_resource_byname(pdev, "disp");
	if (IS_ERR(h10p->regs))
		return PTR_ERR(h10p->regs);

	/* Keep the display's domains on while awake, whoever else uses them. */
	if (!dev->pm_domain) {
		ret = devm_pm_domain_attach_list(dev, NULL, &pd_list);
		if (ret < 0)
			return dev_err_probe(dev, ret, "no power domains\n");
	}
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, h10p_put_runtime, dev);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, h10p);

	ret = h10p_kms_init(h10p, pdev);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (ret) {
		if (ret != -ECANCELED)
			dev_warn(dev, "display left to the boot framebuffer (%d)\n",
				 ret);
		return 0;
	}

	/* simpledrm is gone by now: nothing else drives the display. */
	ret = drm_dev_register(&h10p->drm, 0);
	if (ret) {
		dev_err(dev, "cannot register the display (%d)\n", ret);
		h10p_set_inten(h10p, h10p->saved_inten);
		return 0;
	}
	h10p->kms = true;

	drm_client_setup(&h10p->drm, NULL);

	return 0;
}

/* Back to iBoot's layer and interrupt mask, as the next owner expects. */
static void h10p_release(struct h10p *h10p)
{
	if (!h10p->kms)
		return;
	drm_atomic_helper_shutdown(&h10p->drm);
	timer_delete_sync(&h10p->flip_timer);
	h10p_park(h10p);
	h10p_set_inten(h10p, h10p->saved_inten);
}

static void h10p_remove(struct platform_device *pdev)
{
	struct h10p *h10p = platform_get_drvdata(pdev);

	if (h10p->kms)
		drm_dev_unplug(&h10p->drm);
	h10p_release(h10p);
}

static void h10p_shutdown(struct platform_device *pdev)
{
	h10p_release(platform_get_drvdata(pdev));
}

static const struct of_device_id h10p_of_match[] = {
	{ .compatible = "apple,t8015-display-pipe" },
	{ }
};
MODULE_DEVICE_TABLE(of, h10p_of_match);

static struct platform_driver h10p_platform_driver = {
	.probe = h10p_probe,
	.remove = h10p_remove,
	.shutdown = h10p_shutdown,
	.driver = {
		.name = "apple-adbe-h10p",
		.of_match_table = h10p_of_match,
	},
};
module_platform_driver(h10p_platform_driver);

MODULE_DESCRIPTION("DRM driver for the Apple A11 display pipe");
MODULE_LICENSE("GPL");
