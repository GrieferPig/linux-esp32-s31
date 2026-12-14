// SPDX-License-Identifier: GPL-2.0-only
/*
 * DRM/KMS driver for the Apple A7 (S5L8960X) display pipe, disp0.
 *
 * The boot loader leaves the panel link, the panel and the timing generator
 * running. This driver adopts that mode and never programs timings, clocks
 * or the link. It offers one XRGB8888 primary plane.
 *
 * The block is iOS's AppleH4DisplayPipe in front of the ADBE back end
 * (AppleMobileADBE0, ADBE0H6Driver). Its control page and parameter FIFO sit
 * where the later pipe's do (drivers/gpu/drm/adbe/adbe_drv.c); the packet
 * words, the layer registers and the completion differ.
 *
 * The A7 has no display DART. Each layer has its own one-level MMU instead:
 * up to 64 tables of 1024 entries, one entry for each 4 KiB page, so a layer
 * reads up to 256 MiB of pages anywhere in DRAM. Framebuffers are therefore
 * ordinary shmem objects or another device's dma-buf, and every one gets its
 * tables once, when it is first shown. A flip is one FIFO packet with the
 * tables' addresses, which the pipe applies at the next frame boundary; it
 * then raises the "packet applied" status bit and shows the packet's token,
 * which completes the page flip.
 *
 * Disabling the CRTC points the layer at tables whose every entry is one
 * black page.
 *
 * The boot framebuffer is reserved memory that the page allocator never
 * gets, so the console (fbdev emulation) draws into it in place and needs no
 * memory of its own.
 *
 * The back end's pixel backlight block corrects gamma with a table of 257
 * points of 10 bits for each channel, which the boot loader fills with the
 * panel's calibration. That is the CRTC's GAMMA_LUT, applied in front of
 * the calibration. The block keeps two copies of the tables: a load goes to
 * the one not in use, which the commit then switches to, and the registers
 * read back the one not in use. So the tables are never saved by reading
 * them; the driver keeps what it last loaded.
 *
 * Where the device tree gives the eDP transmitter, the display's power
 * domains (DISP0, and DP below it) go off in system sleep: about 0.4 W on an
 * iPad mini 2. Powering DISP0 off resets the pipe, the back end and the
 * transmitter (an Analogix DP core), so their registers are saved before
 * sleep and written back on wake, in iOS's order
 * (AppleMobileADBE0::powerUpHardware_gated): the pipe first, with its
 * parameter FIFO flushed, then the back end with timings stopped, then the
 * start bit on its own, then the transmitter. Three things cannot be taken
 * from the saved values:
 *
 * - The flush is a strobe that reads back 0.
 * - Bit 15 of the back end's mode register reads 1 after reset and clears
 *   itself once timings run, so the saved value has it 0. Written as 0
 *   before the start, the timing generator stalls on its first frame and
 *   cannot be stopped again. iOS sets it before every start.
 * - The colour manager keeps two banks of tables and after a power loss
 *   runs from the one that was never loaded, which shows as wrong colours.
 *   The table area reads the idle bank, so nothing there tells. The banks
 *   are switched once the timings run; the gamma tables are loaded again
 *   then too, as iOS does, from the driver's copy of what it last loaded.
 *
 * The pipe's layer must be enabled (ADP_ENABLE bit 8) before the start, or
 * the pipe never fetches. The transmitter gets no link training: the panel's
 * supply is off during system sleep and the panel locks to the running link
 * when it powers up. The registers are saved and restored in the late and
 * early phases, so the panel is already off when timings stop and still off
 * when they start again.
 *
 * If the pipe is not found as the boot loader leaves it, the driver keeps
 * only the sleep handling and the display stays with simpledrm.
 */

#include <linux/aperture.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fb.h>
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
#include <linux/regulator/consumer.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/timer.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_client.h>
#include <drm/drm_drv.h>
#include <drm/drm_dumb_buffers.h>
#include <drm/drm_fb_helper.h>
#include <drm/drm_fbdev_shmem.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

/* Display pipe ("adp"). Page 0 and everything from 0x7000 hang the bus when read. */
#define ADP_FIRST		0x1000
#define ADP_LAST		0x7000
#define ADP_PARMST		0x101c	/* parameter FIFO state */
#define  ADP_PARMST_STATE	GENMASK(7, 4)
#define ADP_INTEN		0x1028
#define ADP_STATUS		0x102c	/* write 1 to clear */
#define  ADP_ST_VBI		BIT(0)
#define  ADP_ST_MISSED		BIT(3)	/* a packet's frame passed */
#define  ADP_ST_APPLIED		BIT(8)
#define  ADP_ST_ERRORS		0xa42	/* OutUnder, PFAlign, PFOver, MstErr */
#define  ADP_ST_MMU		GENMASK(16, 12)	/* UI0, UI1, VP1 to VP3 */
#define ADP_SIZE		0x1030	/* width << 16 | height; 0x00010001 after reset */
#define ADP_FRAME		0x1034	/* [15:0] frame counter */
#define ADP_ENABLE		0x1038
#define  ADP_ENABLE_PIPE	BIT(0)
#define  ADP_ENABLE_UI0		BIT(8)
#define ADP_FIFO_PTR		0x1040
#define ADP_FIFO_LEVEL		0x1044	/* packets waiting */
#define ADP_TOKEN		0x1048	/* [15:0] token of the packet last applied */
#define ADP_FIFO_AUTO		0x104c
#define ADP_FIFO_FLUSH		0x1050	/* write 1; reads 0 */
#define ADP_PKT			0x10c0	/* parameter FIFO push port */
#define UI0_FORMAT		0x4040
#define  UI0_FORMAT_PIXEL	GENMASK(10, 8)	/* 0: 8888, blue in the low byte */
#define UI0_BASE		0x4044	/* MMU off: bus address; on: offset in its space */
#define UI0_STRIDE		0x4048	/* bytes, a multiple of 64; low bits a tag */
#define  UI0_STRIDE_TAG		GENMASK(5, 0)
#define UI0_SRC_SIZE		0x4050	/* width << 16 | height */
#define UI0_MMU			0x4090	/* bit 0: on */
#define UI0_FETCH		0x4094	/* fetch pointer */
#define UI0_TABLE(i)		(0x4098 + 4 * (i))	/* table address >> 4 */
#define ADP_IDX(off)		(((off) - ADP_FIRST) / 4)

/*
 * A packet: the preamble, then for each register an entry word and its
 * value. The pipe applies it at the frame boundary at which the frame
 * counter reaches the token.
 */
#define ADP_PKT_PREAMBLE	BIT(31)
#define ADP_PKT_SWAP		BIT(29)
#define ADP_PKT_COUNT		GENMASK(26, 16)
#define ADP_PKT_TOKEN		GENMASK(15, 0)
#define ADP_PKT_ENTRY_COUNT	GENMASK(24, 16)
#define ADP_PKT_ENTRY_REG	GENMASK(15, 0)

/* The layer's MMU */
#define H4_PAGE			SZ_4K
#define H4_PTES			1024
#define H4_TABLES		64
#define H4_PTE_VALID		BIT(0)
#define H4_PTE(addr)		(((addr) >> 12) << 8 | H4_PTE_VALID)
#define H4_ADDR_BITS		36

#define H4_PKT_MAX_WORDS	(2 * (H4_TABLES + 3))
#define H4_ALIGN		64
#define H4_MIN_SIZE		32
#define H4_MAX_SIZE		4095
#define H4_KICK_WAIT_US		40000
#define H4_FLIP_TIMEOUT_MS	200

/*
 * Back end ("be"): the timing generator and the colour manager, then at
 * 0x80000 the pixel backlight block, which holds the panel's gamma
 * correction, and at 0xc0000 the dither block. The colour manager's tables
 * (0x400-0xfff, 0x1200-0x3fff) are not saved: what they read is the bank
 * that is not in use.
 */
#define BE_MODE			0x04
#define  BE_MODE_START		BIT(31)
#define  BE_MODE_ARM		BIT(15)
#define  BE_MODE_STATUS		GENMASK(7, 0)	/* bit 0: timings running */
#define  BE_MODE_RUNNING	BIT(0)
#define BE_IRQ			0x30	/* write 1 to clear */
#define CM_BANK			0x103c	/* a nibble for each of the six tables */
#define  CM_BANK_OPEN		0x222222
#define  CM_BANK_SWAP		0xcccccc
#define  CM_BANK_BUSY		0x888888
#define DPB_CTRL		0x80000
#define  DPB_CTRL_GAMMA		BIT(5)	/* gamma correction on */
#define DPB_COMMIT		0x8001c	/* reads 0 once applied */
#define  DPB_COMMIT_GAMMA	0x3c00	/* the control word and the three tables */
#define  DPB_COMMIT_BUSY	0x3c7f
#define DPB_IRQ			0x80068	/* write back to clear */
#define DPB_GAMMA(c)		(0x83000 + 0x400 * (c))	/* red, green, blue */
#define  DPB_GAMMA_WORDS	129	/* two points a word: even in 9:0, odd in 25:16 */
#define  DPB_GAMMA_POINT	GENMASK(9, 0)
#define H4_LUT_SIZE		257

/* eDP transmitter ("dp"), Analogix register names where they are known. */
#define DP_PLL_LOCK		0x6c0
#define  DP_PLL_LOCKED		BIT(4)

struct h4_range {
	u32 start, end;
};

static const struct h4_range be_ranges[] = {
	{ 0x00000, 0x00400 },	/* timing generator */
	{ 0x01000, 0x01200 },	/* colour manager matrices */
	{ 0x80000, 0x80078 },	/* pixel backlight; 0x80078 hangs the bus when read */
	{ 0xc0000, 0xc0100 },	/* dither */
};

/* The order in which the transmitter's PLL locks; 0 marks the wait before the function enables. */
static const u16 dp_regs[] = {
	0x1d4, 0x370, 0x374, 0x37c, 0x390, 0x788, 0x720, 0x71c, 0x680, 0x684,
	0x68c, 0x690, 0x694, 0x698, 0, 0x1c, 0x18, 0x604, 0x640, 0x3ec, 0x688,
	0x20,
};

/* What the layer reads: tables, and where the picture starts in their space. */
struct h4_scanout {
	dma_addr_t tables;
	unsigned int count;
	bool repeat;		/* every table register gets the first table */
	u32 base;
	u32 stride;
	struct drm_framebuffer *fb;	/* NULL: the black table */
};

/* An object's pages as the layer's tables, built when it is first shown. */
struct h4_map {
	u32 *tables;
	dma_addr_t dma;
	unsigned int count;
};

struct h4_bo {
	struct drm_gem_shmem_object base;
	struct h4_map map;
};

/* The boot framebuffer, which is not system memory, as the console's object. */
struct h4_boot_bo {
	struct drm_gem_object base;
	struct h4_map map;
};

struct h4 {
	struct drm_device drm;
	struct drm_plane plane;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
	void __iomem *adp, *be, *dp;
	struct regulator *lcd;	/* set once this driver holds the panel's supply */
	bool lcd_on;
	bool kms;		/* false: sleep handling only */

	/* The panel mode the boot loader left running, and its framebuffer. */
	struct drm_display_mode mode;
	struct resource boot;
	void __iomem *boot_map;
	u32 pitch;
	u32 stride_tag;
	u32 saved_inten;
	bool vbl_enabled;

	/* One black page behind a table of its own. */
	u32 *black;
	dma_addr_t black_dma;

	/* Staged by the plane update, pushed by the CRTC flush. */
	struct h4_scanout next;
	bool next_dirty;
	u32 pkt[H4_PKT_MAX_WORDS];

	/*
	 * Held for the pipe, which reads a framebuffer until it applies a
	 * packet that names another: the one shown and, while @pushed, the one
	 * the last packet names.
	 */
	struct drm_framebuffer *fb_shown, *fb_pushed;
	bool pushed;

	/* Protected by drm.event_lock. */
	struct drm_pending_vblank_event *event;
	bool event_applied;
	u64 kick_seq;
	u16 token;
	unsigned long event_deadline;
	struct timer_list flip_timer;

	/* System sleep, if there is a transmitter window */
	u32 *adp_saved;				/* ADP_FIRST..ADP_LAST */
	u32 *be_saved[ARRAY_SIZE(be_ranges)];
	u32 dp_saved[ARRAY_SIZE(dp_regs)];
	bool saved;

	/*
	 * Gamma correction: the boot loader's (factory) curve and the tables
	 * last loaded, which a wake loads again.
	 */
	u32 dpb_ctrl;
	u16 gamma_base[3][H4_LUT_SIZE];
	u32 gamma[3][DPB_GAMMA_WORDS];
};

static struct h4 *to_h4(struct drm_device *drm)
{
	return container_of(drm, struct h4, drm);
}

static struct h4_bo *to_h4_bo(struct drm_gem_object *obj)
{
	return container_of(to_drm_gem_shmem_obj(obj), struct h4_bo, base);
}

/*
 * Framebuffer memory
 */

static void h4_map_free(struct drm_gem_object *obj, struct h4_map *map)
{
	if (map->tables)
		dma_free_coherent(obj->dev->dev, map->count * H4_PAGE,
				  map->tables, map->dma);
}

static void h4_gem_free(struct drm_gem_object *obj)
{
	struct h4_bo *bo = to_h4_bo(obj);

	h4_map_free(obj, &bo->map);
	drm_gem_shmem_free(&bo->base);
}

static const struct drm_gem_object_funcs h4_gem_funcs = {
	.free = h4_gem_free,
	.print_info = drm_gem_shmem_object_print_info,
	.pin = drm_gem_shmem_object_pin,
	.unpin = drm_gem_shmem_object_unpin,
	.get_sg_table = drm_gem_shmem_object_get_sg_table,
	.vmap = drm_gem_shmem_object_vmap,
	.vunmap = drm_gem_shmem_object_vunmap,
	.mmap = drm_gem_shmem_object_mmap,
	.vm_ops = &drm_gem_shmem_vm_ops,
};

static struct drm_gem_object *h4_gem_create_object(struct drm_device *drm, size_t size)
{
	struct h4_bo *bo;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return ERR_PTR(-ENOMEM);
	bo->base.base.funcs = &h4_gem_funcs;
	/* The pipe reads DRAM, not the CPU's caches. */
	bo->base.map_wc = true;

	return &bo->base.base;
}

static void h4_boot_gem_free(struct drm_gem_object *obj)
{
	struct h4_boot_bo *bo = container_of(obj, struct h4_boot_bo, base);

	h4_map_free(obj, &bo->map);
	drm_gem_object_release(obj);
	kfree(bo);
}

static const struct drm_gem_object_funcs h4_boot_gem_funcs = {
	.free = h4_boot_gem_free,
};

static bool h4_obj_is_boot(struct drm_gem_object *obj)
{
	return obj->funcs == &h4_boot_gem_funcs;
}

static struct h4_map *h4_obj_map(struct drm_gem_object *obj)
{
	if (h4_obj_is_boot(obj))
		return &container_of(obj, struct h4_boot_bo, base)->map;
	return &to_h4_bo(obj)->map;
}

/*
 * Build the object's tables. Its pages stay where they are from here on: the
 * shmem helper keeps a native object's pages for as long as its sg table
 * lives, and an imported one is mapped until it is freed.
 */
static int h4_obj_prepare(struct h4 *h4, struct drm_gem_object *obj)
{
	struct h4_map *map = h4_obj_map(obj);
	struct device *dev = h4->drm.dev;
	struct sg_dma_page_iter iter;
	struct sg_table *sgt = NULL;
	unsigned int count, i = 0, k;
	dma_addr_t addr, dma;
	u32 *tables;

	if (map->tables)
		return 0;

	if (!h4_obj_is_boot(obj)) {
		sgt = drm_gem_shmem_get_pages_sgt(to_drm_gem_shmem_obj(obj));
		if (IS_ERR(sgt))
			return PTR_ERR(sgt);
	}

	count = DIV_ROUND_UP(obj->size, H4_PAGE * H4_PTES);
	if (!count || count > H4_TABLES)
		return -EINVAL;
	tables = dma_alloc_coherent(dev, count * H4_PAGE, &dma, GFP_KERNEL);
	if (!tables)
		return -ENOMEM;

	if (sgt) {
		for_each_sgtable_dma_page(sgt, &iter, 0) {
			addr = sg_page_iter_dma_address(&iter);
			for (k = 0; k < PAGE_SIZE && i < count * H4_PTES; k += H4_PAGE)
				tables[i++] = H4_PTE(addr + k);
		}
	} else {
		for (i = 0; i < obj->size / H4_PAGE; i++)
			tables[i] = H4_PTE(h4->boot.start + (u64)i * H4_PAGE);
	}
	map->tables = tables;
	map->dma = dma;
	map->count = count;

	return 0;
}

/*
 * The parameter FIFO
 */

/* Ready when no packet waits and ParmSt is not 2, as iOS checks before a push. */
static bool h4_fifo_ready(struct h4 *h4)
{
	return !readl(h4->adp + ADP_FIFO_LEVEL) &&
	       FIELD_GET(ADP_PARMST_STATE, readl(h4->adp + ADP_PARMST)) != 2;
}

static unsigned int h4_pkt_add(u32 *words, unsigned int count, u32 reg, u32 value)
{
	words[count++] = FIELD_PREP(ADP_PKT_ENTRY_COUNT, 1) |
			 FIELD_PREP(ADP_PKT_ENTRY_REG, reg);
	words[count++] = value;
	return count;
}

/*
 * Caller holds event_lock; the port has no per-word handshake. The token is
 * iOS's: nine frames ahead, and the frame counter set to one before it.
 */
static void h4_pkt_push(struct h4 *h4, const u32 *words, unsigned int count)
{
	u16 token = readl(h4->adp + ADP_FRAME) + 9;
	unsigned int i;

	writel(ADP_PKT_PREAMBLE | ADP_PKT_SWAP | FIELD_PREP(ADP_PKT_COUNT, count) |
	       FIELD_PREP(ADP_PKT_TOKEN, token), h4->adp + ADP_PKT);
	for (i = 0; i < count; i++)
		writel(words[i], h4->adp + ADP_PKT);
	writel((u16)(token - 1), h4->adp + ADP_FRAME);
	h4->token = token;
}

static void h4_send_event(struct h4 *h4, struct drm_pending_vblank_event *event)
{
	unsigned long flags;

	if (!event)
		return;
	spin_lock_irqsave(&h4->drm.event_lock, flags);
	drm_crtc_send_vblank_event(&h4->crtc, event);
	spin_unlock_irqrestore(&h4->drm.event_lock, flags);
	drm_crtc_vblank_put(&h4->crtc);
}

static irqreturn_t h4_irq(int irq, void *data)
{
	struct h4 *h4 = data;
	struct drm_pending_vblank_event *done = NULL;
	u32 status, errors;

	/*
	 * Read and acknowledge under event_lock, so that a flip armed by
	 * h4_kick() never completes on a status read from before its push.
	 */
	spin_lock(&h4->drm.event_lock);
	status = readl(h4->adp + ADP_STATUS);
	if (!status) {
		spin_unlock(&h4->drm.event_lock);
		return IRQ_NONE;
	}
	writel(status, h4->adp + ADP_STATUS);
	if (h4->event) {
		if ((status & ADP_ST_APPLIED) &&
		    (u16)readl(h4->adp + ADP_TOKEN) == h4->token)
			h4->event_applied = true;
		/*
		 * Complete once the boundary's vblank has been counted (VBI in
		 * this read, or already handled), so the event carries that
		 * frame's sequence and timestamp.
		 */
		if (h4->event_applied &&
		    ((status & ADP_ST_VBI) ||
		     drm_crtc_vblank_count(&h4->crtc) != h4->kick_seq)) {
			done = h4->event;
			h4->event = NULL;
		}
	}
	spin_unlock(&h4->drm.event_lock);

	errors = status & (ADP_ST_ERRORS | ADP_ST_MMU | ADP_ST_MISSED);
	if (errors)
		dev_warn_ratelimited(h4->drm.dev, "pipe error bits %#x\n", errors);
	/* VBI is sticky: only count it while vblank is enabled. */
	if ((status & ADP_ST_VBI) && READ_ONCE(h4->vbl_enabled))
		drm_crtc_handle_vblank(&h4->crtc);
	h4_send_event(h4, done);

	return IRQ_HANDLED;
}

/* Safety net: never leave a flip pending if no interrupt completes it. */
static void h4_flip_timeout(struct timer_list *t)
{
	struct h4 *h4 = timer_container_of(h4, t, flip_timer);
	struct drm_pending_vblank_event *done;
	unsigned long flags;

	spin_lock_irqsave(&h4->drm.event_lock, flags);
	done = h4->event;
	/* An expiry armed for an earlier flip is not this one's. */
	if (done && time_before(jiffies, h4->event_deadline))
		done = NULL;
	else
		h4->event = NULL;
	spin_unlock_irqrestore(&h4->drm.event_lock, flags);
	if (!done)
		return;

	dev_warn_ratelimited(h4->drm.dev, "flip not acknowledged in %u ms\n",
			     H4_FLIP_TIMEOUT_MS);
	h4_send_event(h4, done);
}

/*
 * Settle what is held for the pipe: when the packet last pushed is applied,
 * its framebuffer is the one shown and the one before it can go. A packet
 * that left the FIFO unapplied never showed its framebuffer. While it still
 * waits, both stay held and nothing more is pushed.
 */
static void h4_settle(struct h4 *h4)
{
	u32 token;

	if (!h4->pushed)
		return;
	if (!read_poll_timeout(readl, token, (u16)token == h4->token, 1000, 100000,
			       false, h4->adp + ADP_TOKEN)) {
		swap(h4->fb_shown, h4->fb_pushed);
	} else {
		dev_warn_ratelimited(h4->drm.dev, "update not applied\n");
		if (!h4_fifo_ready(h4))
			return;
	}
	if (h4->fb_pushed)
		drm_framebuffer_put(h4->fb_pushed);
	h4->fb_pushed = NULL;
	h4->pushed = false;
}

/*
 * Point the layer at @s. Sleeps for at most H4_KICK_WAIT_US on the FIFO; a
 * busy FIFO skips the update. If @event is given and vblank is available, it
 * completes when the pipe applies the packet and *@event is cleared.
 */
static int h4_kick(struct h4 *h4, const struct h4_scanout *s,
		   struct drm_pending_vblank_event **event)
{
	u32 *words = h4->pkt;
	unsigned int count = 0, i;
	unsigned long flags, deadline = 0;
	bool armed = false, ready;

	for (i = 0; i < s->count; i++)
		count = h4_pkt_add(words, count, UI0_TABLE(i),
				   (s->tables + (s->repeat ? 0 : i * H4_PAGE)) >> 4);
	count = h4_pkt_add(words, count, UI0_MMU, 1);
	count = h4_pkt_add(words, count, UI0_BASE, s->base);
	count = h4_pkt_add(words, count, UI0_STRIDE, s->stride);

	h4_settle(h4);
	if (h4->pushed ||
	    read_poll_timeout(h4_fifo_ready, ready, ready, 1000, H4_KICK_WAIT_US,
			      false, h4)) {
		dev_warn_ratelimited(h4->drm.dev,
				     "parameter FIFO busy, update skipped\n");
		return -EBUSY;
	}

	if (event && *event && !drm_crtc_vblank_get(&h4->crtc))
		armed = true;

	spin_lock_irqsave(&h4->drm.event_lock, flags);
	/* A completion latched before this push belongs to an earlier packet. */
	writel(ADP_ST_APPLIED, h4->adp + ADP_STATUS);
	h4_pkt_push(h4, words, count);
	if (armed) {
		h4->event = *event;
		h4->event_applied = false;
		h4->kick_seq = drm_crtc_vblank_count(&h4->crtc);
		deadline = jiffies + msecs_to_jiffies(H4_FLIP_TIMEOUT_MS);
		h4->event_deadline = deadline;
		*event = NULL;
	}
	spin_unlock_irqrestore(&h4->drm.event_lock, flags);
	if (armed)
		mod_timer(&h4->flip_timer, deadline);

	if (s->fb)
		drm_framebuffer_get(s->fb);
	h4->fb_pushed = s->fb;
	h4->pushed = true;

	return 0;
}

/* Every table register names the one table, whose every entry is the black page. */
static void h4_black(struct h4 *h4, struct h4_scanout *s)
{
	*s = (struct h4_scanout) {
		.tables = h4->black_dma + H4_PAGE,
		.count = DIV_ROUND_UP((u64)h4->pitch * h4->mode.vdisplay,
				      H4_PAGE * H4_PTES),
		.repeat = true,
		.stride = h4->pitch | h4->stride_tag,
	};
}

/* Show black, and wait until the pipe no longer reads the last framebuffer. */
static void h4_park(struct h4 *h4)
{
	struct h4_scanout black;

	h4_black(h4, &black);
	if (!h4_kick(h4, &black, NULL))
		h4_settle(h4);
}

/*
 * Gamma correction
 */

/*
 * Once, before anything is loaded: both copies still hold the boot loader's
 * curve then.
 */
static void h4_gamma_read(struct h4 *h4)
{
	unsigned int c, i;

	h4->dpb_ctrl = readl(h4->be + DPB_CTRL);
	for (c = 0; c < 3; c++) {
		for (i = 0; i < DPB_GAMMA_WORDS; i++) {
			u32 v = readl(h4->be + DPB_GAMMA(c) + 4 * i);

			h4->gamma[c][i] = v;
			h4->gamma_base[c][2 * i] = FIELD_GET(DPB_GAMMA_POINT, v);
			if (2 * i + 1 < H4_LUT_SIZE)
				h4->gamma_base[c][2 * i + 1] =
					FIELD_GET(DPB_GAMMA_POINT, v >> 16);
		}
	}
}

/*
 * The tables are written whole; one commit takes them and the control word
 * at the next frame. Nothing waits for that, so a flip in the same update is
 * not held up, but the tables must not change under a commit still pending.
 */
static void h4_gamma_commit(struct h4 *h4)
{
	unsigned int c, i;
	u32 v;

	if (readl_poll_timeout(h4->be + DPB_COMMIT, v, !(v & DPB_COMMIT_BUSY), 1000, 100000))
		dev_warn(h4->drm.dev, "gamma correction not applied\n");
	for (c = 0; c < 3; c++)
		for (i = 0; i < DPB_GAMMA_WORDS; i++)
			writel(h4->gamma[c][i], h4->be + DPB_GAMMA(c) + 4 * i);
	writel(h4->dpb_ctrl, h4->be + DPB_CTRL);
	writel(DPB_COMMIT_GAMMA, h4->be + DPB_COMMIT);
}

/* @u (0xffff = 1.0) through the factory curve @base, linear between its points */
static u32 h4_gamma_eval(const u16 *base, u16 u)
{
	u32 x = (u32)u * (H4_LUT_SIZE - 1);
	unsigned int i = x / 0xffff;
	s32 frac = x % 0xffff;

	if (i >= H4_LUT_SIZE - 1)
		return base[H4_LUT_SIZE - 1];
	return base[i] + ((s32)base[i + 1] - base[i]) * frac / 0xffff;
}

/*
 * The factory curve, after the user's GAMMA_LUT if there is one, so that a
 * night light or the like keeps the panel's calibration.
 */
static void h4_gamma_load(struct h4 *h4, const struct drm_property_blob *blob)
{
	const struct drm_color_lut *lut = blob ? blob->data : NULL;
	unsigned int c, i;

	for (c = 0; c < 3; c++) {
		memset(h4->gamma[c], 0, sizeof(h4->gamma[c]));
		for (i = 0; i < H4_LUT_SIZE; i++) {
			u32 v = h4->gamma_base[c][i];

			if (lut)
				v = h4_gamma_eval(h4->gamma_base[c],
						  c == 0 ? lut[i].red :
						  c == 1 ? lut[i].green : lut[i].blue);
			h4->gamma[c][i / 2] |= v << (i & 1 ? 16 : 0);
		}
	}
	h4_gamma_commit(h4);
}

/*
 * KMS
 */

static int h4_plane_prepare_fb(struct drm_plane *plane,
			       struct drm_plane_state *new_state)
{
	struct h4 *h4 = to_h4(plane->dev);
	int ret;

	if (!new_state->fb)
		return 0;
	ret = h4_obj_prepare(h4, new_state->fb->obj[0]);
	if (ret)
		return ret;

	return drm_gem_plane_helper_prepare_fb(plane, new_state);
}

/* Where the visible picture starts in the framebuffer's object. */
static u64 h4_plane_base(const struct drm_plane_state *state)
{
	const struct drm_framebuffer *fb = state->fb;

	return fb->offsets[0] + (u64)(state->src.y1 >> 16) * fb->pitches[0] +
	       (state->src.x1 >> 16) * 4;
}

static int h4_plane_atomic_check(struct drm_plane *plane,
				 struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct h4 *h4 = to_h4(plane->dev);
	struct drm_crtc_state *crtc_state = NULL;
	struct drm_framebuffer *fb = new_state->fb;
	u64 base, len;
	int ret;

	if (new_state->crtc)
		crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);
	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  false, false);
	if (ret || !new_state->visible)
		return ret;

	if (fb->pitches[0] % H4_ALIGN || fb->pitches[0] < h4->pitch ||
	    fb->pitches[0] > SZ_32K) {
		drm_dbg_kms(plane->dev, "pitch %u unsupported\n", fb->pitches[0]);
		return -EINVAL;
	}
	/* The fetch starts on the alignment the stride has. */
	base = h4_plane_base(new_state);
	if (base % H4_ALIGN) {
		drm_dbg_kms(plane->dev, "picture at byte %llu unsupported\n", base);
		return -EINVAL;
	}
	len = base + (u64)fb->pitches[0] * (h4->mode.vdisplay - 1) + h4->pitch;
	if (len > fb->obj[0]->size ||
	    fb->obj[0]->size > (u64)H4_TABLES * H4_PTES * H4_PAGE) {
		drm_dbg_kms(plane->dev, "buffer of %zu bytes unsupported\n",
			    fb->obj[0]->size);
		return -EINVAL;
	}

	return 0;
}

static void h4_plane_atomic_update(struct drm_plane *plane,
				   struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct h4 *h4 = to_h4(plane->dev);
	struct drm_framebuffer *fb = new_state->fb;
	struct h4_map *map;

	h4->next_dirty = true;
	if (!new_state->visible) {
		h4_black(h4, &h4->next);
		return;
	}
	map = h4_obj_map(fb->obj[0]);
	h4->next = (struct h4_scanout) {
		.tables = map->dma,
		.count = map->count,
		.base = h4_plane_base(new_state),
		.stride = fb->pitches[0] | h4->stride_tag,
		.fb = fb,
	};
}

static const struct drm_plane_helper_funcs h4_plane_helper_funcs = {
	.prepare_fb = h4_plane_prepare_fb,
	.atomic_check = h4_plane_atomic_check,
	.atomic_update = h4_plane_atomic_update,
};

static const struct drm_plane_funcs h4_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static const u32 h4_formats[] = {
	DRM_FORMAT_XRGB8888,
};

static const u64 h4_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

static int h4_crtc_atomic_check(struct drm_crtc *crtc,
				struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, crtc);
	struct h4 *h4 = to_h4(crtc->dev);

	if (!crtc_state->enable)
		return 0;
	if (crtc_state->mode.hdisplay != h4->mode.hdisplay ||
	    crtc_state->mode.vdisplay != h4->mode.vdisplay)
		return -EINVAL;
	if (crtc_state->gamma_lut &&
	    drm_color_lut_size(crtc_state->gamma_lut) != H4_LUT_SIZE)
		return -EINVAL;

	return drm_atomic_helper_check_crtc_primary_plane(crtc_state);
}

static void h4_crtc_atomic_flush(struct drm_crtc *crtc,
				 struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, crtc);
	struct h4 *h4 = to_h4(crtc->dev);
	struct drm_pending_vblank_event *event = crtc_state->event;
	unsigned long flags;

	crtc_state->event = NULL;
	/* A table set while the CRTC was off is loaded when it comes on. */
	if ((crtc_state->color_mgmt_changed ||
	     drm_atomic_crtc_needs_modeset(crtc_state)) &&
	    (h4->dpb_ctrl & DPB_CTRL_GAMMA))
		h4_gamma_load(h4, crtc_state->gamma_lut);
	/* An update the FIFO had no room for stays due for the next commit. */
	if (h4->next_dirty && !h4_kick(h4, &h4->next, &event))
		h4->next_dirty = false;
	if (!event)
		return;

	/* Nothing pushed: complete at the next vblank, or now if it is off. */
	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	if (!drm_crtc_vblank_get(crtc))
		drm_crtc_arm_vblank_event(crtc, event);
	else
		drm_crtc_send_vblank_event(crtc, event);
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

static void h4_crtc_atomic_enable(struct drm_crtc *crtc,
				  struct drm_atomic_commit *state)
{
	drm_crtc_vblank_on(crtc);
}

static void h4_crtc_atomic_disable(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, crtc);
	struct h4 *h4 = to_h4(crtc->dev);
	struct drm_pending_vblank_event *done;
	unsigned long flags;

	timer_delete_sync(&h4->flip_timer);
	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	done = h4->event;
	h4->event = NULL;
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	h4_send_event(h4, done);

	drm_crtc_vblank_off(crtc);
	h4->next_dirty = false;
	h4_park(h4);

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	if (crtc_state->event && !crtc_state->active) {
		drm_crtc_send_vblank_event(crtc, crtc_state->event);
		crtc_state->event = NULL;
	}
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

static int h4_enable_vblank(struct drm_crtc *crtc)
{
	struct h4 *h4 = to_h4(crtc->dev);

	/*
	 * VBI stays latched while vblank is off; unmasking it would report a
	 * stale boundary as a vblank now.
	 */
	writel(ADP_ST_VBI, h4->adp + ADP_STATUS);
	WRITE_ONCE(h4->vbl_enabled, true);
	writel(h4->saved_inten | ADP_ST_VBI, h4->adp + ADP_INTEN);

	return 0;
}

static void h4_disable_vblank(struct drm_crtc *crtc)
{
	struct h4 *h4 = to_h4(crtc->dev);

	writel(h4->saved_inten, h4->adp + ADP_INTEN);
	WRITE_ONCE(h4->vbl_enabled, false);
}

static const struct drm_crtc_helper_funcs h4_crtc_helper_funcs = {
	.atomic_check = h4_crtc_atomic_check,
	.atomic_flush = h4_crtc_atomic_flush,
	.atomic_enable = h4_crtc_atomic_enable,
	.atomic_disable = h4_crtc_atomic_disable,
};

static const struct drm_crtc_funcs h4_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = h4_enable_vblank,
	.disable_vblank = h4_disable_vblank,
};

static int h4_connector_get_modes(struct drm_connector *connector)
{
	struct h4 *h4 = to_h4(connector->dev);

	return drm_connector_helper_get_modes_fixed(connector, &h4->mode);
}

static const struct drm_connector_helper_funcs h4_connector_helper_funcs = {
	.get_modes = h4_connector_get_modes,
};

static const struct drm_connector_funcs h4_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_mode_config_funcs h4_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/*
 * The CRTC is enabled before the planes, so a flip always has vblank. The
 * flip completes when the pipe has applied the packet that names the new
 * framebuffer; what is held for the pipe is settled then, before the next
 * commit can push.
 */
static void h4_commit_tail(struct drm_atomic_commit *state)
{
	struct drm_device *drm = state->dev;

	drm_atomic_helper_commit_modeset_disables(drm, state);
	drm_atomic_helper_commit_modeset_enables(drm, state);
	drm_atomic_helper_commit_planes(drm, state, DRM_PLANE_COMMIT_ACTIVE_ONLY);
	drm_atomic_helper_fake_vblank(state);
	drm_atomic_helper_wait_for_flip_done(drm, state);
	h4_settle(to_h4(drm));
	drm_atomic_helper_commit_hw_done(state);
	drm_atomic_helper_cleanup_planes(drm, state);
}

static const struct drm_mode_config_helper_funcs h4_mode_config_helpers = {
	.atomic_commit_tail = h4_commit_tail,
};

static int h4_dumb_create(struct drm_file *file, struct drm_device *drm,
			  struct drm_mode_create_dumb *args)
{
	int ret;

	ret = drm_mode_size_dumb(drm, args, H4_ALIGN, 0);
	if (ret)
		return ret;

	return drm_gem_shmem_create_with_handle(file, drm, args->size, &args->handle);
}

/*
 * The console draws straight into the boot framebuffer, which is of no other
 * use: it is reserved memory outside the page allocator, and the pipe goes
 * back to it whenever the console is shown.
 */
#ifdef CONFIG_DRM_FBDEV_EMULATION
static void h4_fbdev_destroy(struct fb_info *info)
{
	struct drm_fb_helper *helper = info->par;

	drm_fb_helper_fini(helper);
	drm_client_buffer_delete(helper->buffer);
	drm_client_release(&helper->client);
}

static const struct fb_ops h4_fbdev_ops = {
	.owner = THIS_MODULE,
	__FB_DEFAULT_IOMEM_OPS_RDWR,
	DRM_FB_HELPER_DEFAULT_OPS,
	__FB_DEFAULT_IOMEM_OPS_DRAW,
	__FB_DEFAULT_IOMEM_OPS_MMAP,
	.fb_destroy = h4_fbdev_destroy,
};

static const struct drm_fb_helper_funcs h4_fbdev_helper_funcs = {
};

static int h4_fbdev_probe(struct drm_fb_helper *helper,
			  struct drm_fb_helper_surface_size *sizes)
{
	struct drm_client_dev *client = &helper->client;
	struct h4 *h4 = to_h4(helper->dev);
	struct fb_info *info = helper->info;
	size_t size = PAGE_ALIGN((size_t)h4->pitch * h4->mode.vdisplay);
	struct drm_client_buffer *buffer;
	struct h4_boot_bo *bo;
	u32 handle;
	int ret;

	/* Any other surface gets memory of its own. */
	if (sizes->surface_width != h4->mode.hdisplay ||
	    sizes->surface_height != h4->mode.vdisplay ||
	    sizes->surface_bpp != 32 || sizes->surface_depth != 24 ||
	    size > resource_size(&h4->boot))
		return drm_fbdev_shmem_driver_fbdev_probe(helper, sizes);

	if (!h4->boot_map) {
		h4->boot_map = devm_ioremap_wc(h4->drm.dev, h4->boot.start, size);
		if (!h4->boot_map)
			return -ENOMEM;
	}

	bo = kzalloc_obj(*bo);
	if (!bo)
		return -ENOMEM;
	bo->base.funcs = &h4_boot_gem_funcs;
	drm_gem_private_object_init(&h4->drm, &bo->base, size);

	ret = drm_gem_handle_create(client->file, &bo->base, &handle);
	if (ret)
		goto put;
	buffer = drm_client_buffer_create(client, sizes->surface_width,
					  sizes->surface_height,
					  DRM_FORMAT_XRGB8888, handle, h4->pitch);
	drm_gem_handle_delete(client->file, handle);
	if (IS_ERR(buffer)) {
		ret = PTR_ERR(buffer);
		goto put;
	}

	helper->funcs = &h4_fbdev_helper_funcs;
	helper->buffer = buffer;
	helper->fb = buffer->fb;

	info->fbops = &h4_fbdev_ops;
	drm_fb_helper_fill_info(info, helper, sizes);
	info->screen_base = h4->boot_map;
	info->screen_size = (size_t)h4->pitch * h4->mode.vdisplay;
	info->fix.smem_start = h4->boot.start;
	info->fix.smem_len = size;

put:
	/* The framebuffer holds the object from here on. */
	drm_gem_object_put(&bo->base);
	return ret;
}
#else
#define h4_fbdev_probe NULL
#endif

DEFINE_DRM_GEM_FOPS(h4_fops);

static const struct drm_driver h4_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &h4_fops,
	.gem_create_object = h4_gem_create_object,
	/* An imported buffer's pages go into the layer's tables too. */
	.gem_prime_import_sg_table = drm_gem_shmem_prime_import_sg_table,
	.dumb_create = h4_dumb_create,
	.fbdev_probe = h4_fbdev_probe,
	.name = "adbe-h4",
	.desc = "Apple A7 display pipe",
	.major = 1,
	.minor = 0,
};

/*
 * The simple-framebuffer the bootloader describes for the running scanout.
 * Returns it with a reference held, or an ERR_PTR.
 */
static struct device_node *h4_find_boot_fb(struct h4 *h4)
{
	struct device_node *np;
	const char *format = "";
	u32 width = 0, height = 0, stride = 0;
	int ret;

	for_each_child_of_node(of_chosen, np) {
		if (!of_device_is_compatible(np, "simple-framebuffer") ||
		    !of_device_is_available(np))
			continue;

		ret = of_reserved_mem_region_to_resource(np, 0, &h4->boot);
		if (ret)
			ret = of_address_to_resource(np, 0, &h4->boot);
		if (!ret)
			ret = of_property_read_u32(np, "width", &width) ?:
			      of_property_read_u32(np, "height", &height) ?:
			      of_property_read_u32(np, "stride", &stride) ?:
			      of_property_read_string(np, "format", &format);
		if (ret || width < H4_MIN_SIZE || width > H4_MAX_SIZE ||
		    height < H4_MIN_SIZE || height > H4_MAX_SIZE ||
		    stride < width * 4 || stride > SZ_32K || stride % H4_ALIGN ||
		    strcmp(format, "x8r8g8b8") ||
		    resource_size(&h4->boot) < (u64)stride * height) {
			dev_err(h4->drm.dev,
				"boot framebuffer %ux%u, stride %u, %s not supported\n",
				width, height, stride, format);
			of_node_put(np);
			return ERR_PTR(-EINVAL);
		}
		/* The fixed mode of the panel, at simpledrm's nominal size. */
		h4->mode = (struct drm_display_mode) {
			DRM_MODE_INIT(60, width, height,
				      DRM_MODE_RES_MM(width, 96ul),
				      DRM_MODE_RES_MM(height, 96ul))
		};
		h4->pitch = stride;
		return np;
	}

	return ERR_PTR(-ENODEV);
}

/*
 * Retire the firmware framebuffer. The aperture helpers unplug simpledrm if
 * it is bound; a simple-framebuffer device it has not bound yet is
 * destroyed, so it cannot take the boot framebuffer back later.
 */
static int h4_take_boot_fb(struct h4 *h4, struct device_node *fb_np)
{
	struct platform_device *fb;
	int ret;

	ret = aperture_remove_conflicting_devices(h4->boot.start,
						  resource_size(&h4->boot),
						  h4_drm_driver.name);
	if (ret)
		return ret;

	fb = of_find_device_by_node(fb_np);
	if (fb) {
		of_platform_device_destroy(&fb->dev, NULL);
		put_device(&fb->dev);
	}

	return 0;
}

static int h4_adopt(struct h4 *h4)
{
	struct device *dev = h4->drm.dev;
	u32 size, enable, format, stride, status;
	u16 frame;

	size = readl(h4->adp + ADP_SIZE);
	enable = readl(h4->adp + ADP_ENABLE);
	format = readl(h4->adp + UI0_FORMAT);
	stride = readl(h4->adp + UI0_STRIDE);
	if (!(readl(h4->be + BE_MODE) & BE_MODE_RUNNING) ||
	    size != (h4->mode.hdisplay << 16 | h4->mode.vdisplay) ||
	    readl(h4->adp + UI0_SRC_SIZE) != size ||
	    (enable & (ADP_ENABLE_PIPE | ADP_ENABLE_UI0)) !=
	    (ADP_ENABLE_PIPE | ADP_ENABLE_UI0) ||
	    FIELD_GET(UI0_FORMAT_PIXEL, format) ||
	    (stride & ~UI0_STRIDE_TAG) != h4->pitch)
		return dev_err_probe(dev, -ENODEV,
				     "pipe is not running as the boot loader leaves it (size %#x enable %#x format %#x stride %#x)\n",
				     size, enable, format, stride);

	/* Error bits stay latched from whenever: only one that comes back counts. */
	writel(ADP_ST_ERRORS | ADP_ST_MMU, h4->adp + ADP_STATUS);
	frame = readl(h4->adp + ADP_FRAME);
	msleep(50);
	if ((u16)readl(h4->adp + ADP_FRAME) == frame)
		return dev_err_probe(dev, -ENODEV,
				     "frame counter is not advancing\n");
	status = readl(h4->adp + ADP_STATUS) & (ADP_ST_ERRORS | ADP_ST_MMU);
	if (status)
		return dev_err_probe(dev, -ENODEV,
				     "pipe reports errors (status %#x)\n", status);

	h4->stride_tag = stride & UI0_STRIDE_TAG;
	h4->saved_inten = readl(h4->adp + ADP_INTEN);

	return 0;
}

static int h4_modeset_init(struct h4 *h4)
{
	struct drm_device *drm = &h4->drm;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.min_width = H4_MIN_SIZE;
	drm->mode_config.min_height = H4_MIN_SIZE;
	drm->mode_config.max_width = H4_MAX_SIZE;
	drm->mode_config.max_height = H4_MAX_SIZE;
	drm->mode_config.preferred_depth = 24;
	drm->mode_config.funcs = &h4_mode_config_funcs;
	drm->mode_config.helper_private = &h4_mode_config_helpers;

	ret = drm_universal_plane_init(drm, &h4->plane, BIT(0), &h4_plane_funcs,
				       h4_formats, ARRAY_SIZE(h4_formats),
				       h4_modifiers, DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&h4->plane, &h4_plane_helper_funcs);

	ret = drmm_crtc_init_with_planes(drm, &h4->crtc, &h4->plane, NULL,
					 &h4_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&h4->crtc, &h4_crtc_helper_funcs);
	if (h4->dpb_ctrl & DPB_CTRL_GAMMA) {
		ret = drm_mode_crtc_set_gamma_size(&h4->crtc, H4_LUT_SIZE);
		if (ret)
			return ret;
		drm_crtc_enable_color_mgmt(&h4->crtc, 0, false, H4_LUT_SIZE);
	}

	ret = drmm_encoder_init(drm, &h4->encoder, NULL, DRM_MODE_ENCODER_NONE,
				NULL);
	if (ret)
		return ret;
	h4->encoder.possible_crtcs = drm_crtc_mask(&h4->crtc);

	ret = drmm_connector_init(drm, &h4->connector, &h4_connector_funcs,
				  h4->dp ? DRM_MODE_CONNECTOR_eDP :
				  DRM_MODE_CONNECTOR_DSI, NULL);
	if (ret)
		return ret;
	drm_connector_helper_add(&h4->connector, &h4_connector_helper_funcs);
	ret = drm_connector_attach_encoder(&h4->connector, &h4->encoder);
	if (ret)
		return ret;

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;
	drm_mode_config_reset(drm);

	return 0;
}

static int h4_kms_init(struct h4 *h4, struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *fb_np;
	struct regulator *lcd;
	unsigned int i;
	int irq, ret;

	fb_np = h4_find_boot_fb(h4);
	if (IS_ERR(fb_np))
		return PTR_ERR(fb_np);

	ret = h4_adopt(h4);
	if (ret)
		goto put_fb;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(H4_ADDR_BITS));
	if (ret)
		goto put_fb;

	h4->black = dmam_alloc_coherent(dev, 2 * H4_PAGE, &h4->black_dma,
					GFP_KERNEL);
	if (!h4->black) {
		ret = -ENOMEM;
		goto put_fb;
	}
	for (i = 0; i < H4_PTES; i++)
		h4->black[H4_PTES + i] = H4_PTE(h4->black_dma);

	lcd = devm_regulator_get_optional(dev, "lcd");
	if (IS_ERR(lcd)) {
		ret = PTR_ERR(lcd);
		lcd = NULL;
		if (ret != -ENODEV)
			goto put_fb;
	}

	ret = h4_modeset_init(h4);
	if (ret)
		goto put_fb;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0) {
		ret = irq;
		goto put_fb;
	}
	/* No packet of ours yet: a latched completion is not ours. */
	writel(ADP_ST_APPLIED, h4->adp + ADP_STATUS);
	ret = devm_request_irq(dev, irq, h4_irq, 0, dev_name(dev), h4);
	if (ret)
		goto put_fb;

	/*
	 * The panel's supply, which simpledrm holds until it goes. From here
	 * on it is this driver's, over system sleep too, whatever fails below.
	 */
	if (lcd) {
		ret = regulator_enable(lcd);
		if (ret)
			goto put_fb;
		h4->lcd = lcd;
		h4->lcd_on = true;
	}

	/* From here on simpledrm is gone; the pipe still shows its buffer. */
	ret = h4_take_boot_fb(h4, fb_np);
	of_node_put(fb_np);
	if (ret)
		return dev_err_probe(dev, ret,
				     "cannot take over the boot framebuffer\n");

	return 0;

put_fb:
	of_node_put(fb_np);
	return ret;
}

/*
 * System sleep
 */

/* Status, counters, strobes and the words the wake sequence writes itself. */
static bool adp_plain(u32 off)
{
	switch (off) {
	case ADP_PARMST:
	case ADP_INTEN:
	case ADP_STATUS:
	case ADP_FRAME:
	case ADP_ENABLE:
	case ADP_FIFO_PTR:
	case ADP_FIFO_LEVEL:
	case ADP_TOKEN:
	case ADP_FIFO_AUTO:
	case ADP_FIFO_FLUSH:
	case ADP_PKT:
	case UI0_FETCH:
		return false;
	}
	return true;
}

static bool be_plain(u32 off)
{
	return off != BE_MODE && off != BE_IRQ && off != DPB_CTRL &&
	       off != DPB_COMMIT && off != DPB_IRQ;
}

/* Write back the words that the power loss changed. */
static void h4_restore_range(void __iomem *base, const u32 *saved,
			     u32 start, u32 end, bool (*plain)(u32))
{
	u32 off;

	for (off = start; off < end; off += 4, saved++)
		if (plain(off) && readl(base + off) != *saved)
			writel(*saved, base + off);
}

static int h4_timings(struct h4 *h4, bool on)
{
	u32 v = readl(h4->be + BE_MODE) & ~BE_MODE_STATUS;

	writel(on ? v | BE_MODE_START : v & ~BE_MODE_START, h4->be + BE_MODE);
	return readl_poll_timeout(h4->be + BE_MODE, v, !(v & BE_MODE_RUNNING) == !on,
				  1000, 100000);
}

static int h4_suspend_late(struct device *dev)
{
	struct h4 *h4 = dev_get_drvdata(dev);
	u32 off, *p;
	int i, ret;

	h4->saved = false;
	if (!h4->dp)
		return 0;
	if (!(readl(h4->be + BE_MODE) & BE_MODE_RUNNING)) {
		dev_warn(dev, "timings not running; display left as it is\n");
		return 0;
	}

	for (off = ADP_FIRST, p = h4->adp_saved; off < ADP_LAST; off += 4)
		*p++ = readl(h4->adp + off);
	for (i = 0; i < ARRAY_SIZE(be_ranges); i++) {
		p = h4->be_saved[i];
		for (off = be_ranges[i].start; off < be_ranges[i].end; off += 4)
			*p++ = readl(h4->be + off);
	}
	for (i = 0; i < ARRAY_SIZE(dp_regs); i++)
		h4->dp_saved[i] = readl(h4->dp + dp_regs[i]);

	/* The panel is off by now. Stopped timings also start cleanly if power stays on. */
	ret = h4_timings(h4, false);
	if (ret) {
		dev_err(dev, "timings did not stop\n");
		return ret;
	}
	h4->saved = true;
	return 0;
}

static void h4_restore_pipe(struct h4 *h4)
{
	const u32 *adp = h4->adp_saved;
	u32 mode;
	int i;

	/* The layers and the blend unit first, then the control page. */
	h4_restore_range(h4->adp, &adp[ADP_IDX(0x2000)], 0x2000, ADP_LAST, adp_plain);
	h4_restore_range(h4->adp, adp, ADP_FIRST, 0x2000, adp_plain);
	writel(adp[ADP_IDX(ADP_ENABLE)], h4->adp + ADP_ENABLE);
	writel(1, h4->adp + ADP_FIFO_FLUSH);
	writel(adp[ADP_IDX(ADP_FIFO_AUTO)], h4->adp + ADP_FIFO_AUTO);
	writel(~0, h4->adp + ADP_STATUS);
	writel(adp[ADP_IDX(ADP_INTEN)], h4->adp + ADP_INTEN);

	for (i = 0; i < ARRAY_SIZE(be_ranges); i++)
		h4_restore_range(h4->be, h4->be_saved[i], be_ranges[i].start,
				 be_ranges[i].end, be_plain);
	mode = h4->be_saved[0][BE_MODE / 4] & ~(BE_MODE_START | BE_MODE_STATUS);
	writel(mode | BE_MODE_ARM, h4->be + BE_MODE);
}

/* Colour state that is loaded with a strobe; the timings must be running. */
static void h4_restore_colour(struct h4 *h4)
{
	u32 v;

	/*
	 * The colour manager has two banks of tables. After a power loss it
	 * runs from one that was never loaded, while the other holds the reset
	 * curves: switch to those, which is what the boot loader runs with.
	 */
	writel(CM_BANK_OPEN, h4->be + CM_BANK);
	writel(CM_BANK_OPEN | CM_BANK_SWAP, h4->be + CM_BANK);
	if (readl_poll_timeout(h4->be + CM_BANK, v, !(v & CM_BANK_BUSY), 1000, 100000))
		dev_warn(h4->drm.dev, "colour tables not switched\n");
	writel(0, h4->be + CM_BANK);

	h4_gamma_commit(h4);
}

static void h4_restore_dp(struct h4 *h4)
{
	u32 v;
	int i;

	for (i = 0; i < ARRAY_SIZE(dp_regs); i++) {
		if (dp_regs[i])
			writel(h4->dp_saved[i], h4->dp + dp_regs[i]);
		else
			msleep(50);
	}
	if (readl_poll_timeout(h4->dp + DP_PLL_LOCK, v, v & DP_PLL_LOCKED, 1000, 100000))
		dev_err(h4->drm.dev, "transmitter PLL did not lock\n");
}

static int h4_resume_early(struct device *dev)
{
	struct h4 *h4 = dev_get_drvdata(dev);
	bool lost;
	int i, ret;

	if (!h4->saved)
		return 0;

	/* Reset leaves a 1x1 pipe; if the size survived, so did everything else. */
	lost = readl(h4->adp + ADP_SIZE) != h4->adp_saved[ADP_IDX(ADP_SIZE)];
	if (lost)
		h4_restore_pipe(h4);
	ret = h4_timings(h4, true);
	if (ret)
		dev_err(dev, "timings did not start\n");
	else if (lost)
		h4_restore_colour(h4);

	/* DP can lose power only together with DISP0, its parent. */
	for (i = 0; lost && i < ARRAY_SIZE(dp_regs); i++) {
		if (dp_regs[i] && readl(h4->dp + dp_regs[i]) != h4->dp_saved[i]) {
			h4_restore_dp(h4);
			break;
		}
	}
	dev_dbg(dev, "display %s over sleep\n", lost ? "restored" : "kept");
	return ret;
}

/* The CRTC goes off, which leaves the black frame, then the panel's supply. */
static int h4_suspend(struct device *dev)
{
	struct h4 *h4 = dev_get_drvdata(dev);
	int ret;

	if (h4->kms) {
		ret = drm_mode_config_helper_suspend(&h4->drm);
		if (ret)
			return ret;
	}
	if (h4->lcd_on) {
		regulator_disable(h4->lcd);
		h4->lcd_on = false;
	}

	return 0;
}

static int h4_resume(struct device *dev)
{
	struct h4 *h4 = dev_get_drvdata(dev);
	int ret;

	if (h4->lcd) {
		ret = regulator_enable(h4->lcd);
		if (ret)
			dev_err(dev, "panel supply did not come on: %d\n", ret);
		else
			h4->lcd_on = true;
	}

	return h4->kms ? drm_mode_config_helper_resume(&h4->drm) : 0;
}

static const struct dev_pm_ops h4_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(h4_suspend, h4_resume)
	LATE_SYSTEM_SLEEP_PM_OPS(h4_suspend_late, h4_resume_early)
};

static int h4_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dev_pm_domain_list *pd_list;
	struct h4 *h4;
	int i, ret;

	h4 = devm_drm_dev_alloc(dev, &h4_drm_driver, struct h4, drm);
	if (IS_ERR(h4))
		return PTR_ERR(h4);
	timer_setup(&h4->flip_timer, h4_flip_timeout, 0);

	h4->adp = devm_platform_ioremap_resource_byname(pdev, "adp");
	if (IS_ERR(h4->adp))
		return PTR_ERR(h4->adp);
	h4->be = devm_platform_ioremap_resource_byname(pdev, "be");
	if (IS_ERR(h4->be))
		return PTR_ERR(h4->be);
	if (of_property_match_string(dev->of_node, "reg-names", "dp") >= 0) {
		h4->dp = devm_platform_ioremap_resource_byname(pdev, "dp");
		if (IS_ERR(h4->dp))
			return PTR_ERR(h4->dp);
	}

	h4->adp_saved = devm_kcalloc(dev, (ADP_LAST - ADP_FIRST) / 4, sizeof(u32), GFP_KERNEL);
	if (!h4->adp_saved)
		return -ENOMEM;
	for (i = 0; i < ARRAY_SIZE(be_ranges); i++) {
		h4->be_saved[i] = devm_kcalloc(dev, (be_ranges[i].end - be_ranges[i].start) / 4,
					       sizeof(u32), GFP_KERNEL);
		if (!h4->be_saved[i])
			return -ENOMEM;
	}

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

	platform_set_drvdata(pdev, h4);
	h4_gamma_read(h4);

	ret = h4_kms_init(h4, pdev);
	if (ret == -EPROBE_DEFER) {
		if (h4->lcd_on)
			regulator_disable(h4->lcd);
		pm_runtime_put_noidle(dev);
		return ret;
	}
	if (ret) {
		dev_warn(dev, "display left to the boot framebuffer (%d)\n", ret);
		return 0;
	}

	/* simpledrm is gone by now: nothing else drives the display. */
	ret = drm_dev_register(&h4->drm, 0);
	if (ret) {
		dev_err(dev, "cannot register the display (%d)\n", ret);
		return 0;
	}
	h4->kms = true;

	drm_client_setup(&h4->drm, NULL);

	return 0;
}

/* Leave the black frame: its pages stay ours, the last framebuffer's do not. */
static void h4_shutdown(struct platform_device *pdev)
{
	struct h4 *h4 = platform_get_drvdata(pdev);

	if (h4->kms)
		drm_atomic_helper_shutdown(&h4->drm);
}

static const struct of_device_id h4_of_match[] = {
	{ .compatible = "apple,s5l8960x-display-pipe" },
	{ }
};
MODULE_DEVICE_TABLE(of, h4_of_match);

static struct platform_driver h4_platform_driver = {
	.probe = h4_probe,
	.shutdown = h4_shutdown,
	.driver = {
		.name = "apple-adbe-h4",
		/* Unbinding would let the next sleep reset a display nobody restores. */
		.suppress_bind_attrs = true,
		.of_match_table = h4_of_match,
		.pm = pm_sleep_ptr(&h4_pm_ops),
	},
};

/* No exit: the pipe reads this driver's tables for as long as it runs. */
static int __init h4_init(void)
{
	return platform_driver_register(&h4_platform_driver);
}
module_init(h4_init);

MODULE_DESCRIPTION("DRM driver for the Apple A7 display pipe");
MODULE_LICENSE("GPL");
