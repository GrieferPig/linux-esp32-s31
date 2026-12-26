// SPDX-License-Identifier: GPL-2.0-or-later
/* drivers/gpu/drm/exynos/exynos7_drm_decon.c
 *
 * Copyright (C) 2014 Samsung Electronics Co.Ltd
 * Authors:
 *	Akshu Agarwal <akshua@gmail.com>
 *	Ajay Kumar <ajaykumar.rs@samsung.com>
 */

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include <video/of_display_timing.h>
#include <video/of_videomode.h>

#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_print.h>
#include <drm/drm_vblank.h>
#include <drm/exynos_drm.h>

#include "exynos_drm_crtc.h"
#include "exynos_drm_drv.h"
#include "exynos_drm_fb.h"
#include "exynos_drm_plane.h"
#include "regs-decon7.h"

/*
 * DECON stands for Display and Enhancement controller.
 */

#define MIN_FB_WIDTH_FOR_16WORD_BURST 128

#define WINDOWS_NR	2

/* A command mode frame must be sent within this. */
#define DECON_FRAME_TIMEOUT_MS	50

struct decon_data {
	unsigned int vidw_buf_start_base;
	unsigned int shadowcon_win_protect_shift;
	unsigned int wincon_burstlen_shift;
};

static const struct decon_data exynos7_decon_data = {
	.vidw_buf_start_base = 0x80,
	.shadowcon_win_protect_shift = 10,
	.wincon_burstlen_shift = 11,
};

static const struct decon_data exynos7870_decon_data = {
	.vidw_buf_start_base = 0x880,
	.shadowcon_win_protect_shift = 8,
	.wincon_burstlen_shift = 10,
};

struct decon_context {
	struct device			*dev;
	struct drm_device		*drm_dev;
	void				*dma_priv;
	struct exynos_drm_crtc		*crtc;
	struct exynos_drm_plane		planes[WINDOWS_NR];
	struct exynos_drm_plane_config	configs[WINDOWS_NR];
	struct clk			*pclk;
	struct clk			*aclk;
	struct clk			*eclk;
	struct clk			*vclk;
	void __iomem			*regs;
	unsigned long			irq_flags;
	bool				i80_if;
	u32				mic_ratio;
	int				irq;
	int				te_irq;
	/* Protects the command mode state below */
	spinlock_t			te_lock;
	bool				te_irq_enabled;
	bool				frame_pending;
	bool				xfer_retried;
	/* Start of the frame being sent, 0 if none */
	ktime_t				xfer_start;
	/* Flip event of the pending frame, under the DRM event lock */
	struct drm_pending_vblank_event	*event;
	wait_queue_head_t		wait_vsync_queue;
	atomic_t			wait_vsync_event;

	const struct decon_data *data;
	struct drm_encoder *encoder;
};

static const struct of_device_id decon_driver_dt_match[] = {
	{
		.compatible = "samsung,exynos7-decon",
		.data = &exynos7_decon_data,
	},
	{
		.compatible = "samsung,exynos7870-decon",
		.data = &exynos7870_decon_data,
	},
	{},
};
MODULE_DEVICE_TABLE(of, decon_driver_dt_match);

static const uint32_t decon_formats[] = {
	DRM_FORMAT_RGB565,
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_RGBX8888,
	DRM_FORMAT_BGRX8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_RGBA8888,
	DRM_FORMAT_BGRA8888,
};

static const enum drm_plane_type decon_win_types[WINDOWS_NR] = {
	DRM_PLANE_TYPE_PRIMARY,
	DRM_PLANE_TYPE_CURSOR,
};

/**
 * decon_shadow_protect_win() - disable updating values from shadow registers at vsync
 *
 * @ctx: display and enhancement controller context
 * @win: window to protect registers for
 * @protect: 1 to protect (disable updates)
 */
static void decon_shadow_protect_win(struct decon_context *ctx,
				     unsigned int win, bool protect)
{
	u32 bits, val;
	unsigned int shift = ctx->data->shadowcon_win_protect_shift;

	bits = SHADOWCON_WINx_PROTECT(shift, win);

	val = readl(ctx->regs + SHADOWCON);
	if (protect)
		val |= bits;
	else
		val &= ~bits;
	writel(val, ctx->regs + SHADOWCON);
}

static void decon_wait_for_vblank(struct decon_context *ctx)
{
	atomic_set(&ctx->wait_vsync_event, 1);

	/*
	 * wait for DECON to signal VSYNC interrupt or return after
	 * timeout which is set to 50ms (refresh rate of 20).
	 */
	if (!wait_event_timeout(ctx->wait_vsync_queue,
				!atomic_read(&ctx->wait_vsync_event),
				HZ/20))
		DRM_DEV_DEBUG_KMS(ctx->dev, "vblank wait timed out.\n");
}

static void decon_clear_channels(struct decon_context *ctx)
{
	unsigned int win, ch_enabled = 0;
	u32 val;

	/* Check if any channel is enabled. */
	for (win = 0; win < WINDOWS_NR; win++) {
		val = readl(ctx->regs + WINCON(win));

		if (val & WINCONx_ENWIN) {
			decon_shadow_protect_win(ctx, win, true);

			val &= ~WINCONx_ENWIN;
			writel(val, ctx->regs + WINCON(win));
			ch_enabled = 1;

			decon_shadow_protect_win(ctx, win, false);
		}
	}

	val = readl(ctx->regs + DECON_UPDATE);
	val |= DECON_UPDATE_STANDALONE_F;
	writel(val, ctx->regs + DECON_UPDATE);

	/* Wait for vsync, as disable channel takes effect at next vsync */
	if (ch_enabled)
		decon_wait_for_vblank(ctx);
}

static int decon_ctx_initialize(struct decon_context *ctx,
			struct drm_device *drm_dev)
{
	ctx->drm_dev = drm_dev;

	/* In command mode decon_i80_init() stops and resets DECON instead. */
	if (!ctx->i80_if)
		decon_clear_channels(ctx);

	return exynos_drm_register_dma(drm_dev, ctx->dev, &ctx->dma_priv);
}

static void decon_ctx_remove(struct decon_context *ctx)
{
	/* detach this sub driver from iommu mapping if supported. */
	exynos_drm_unregister_dma(ctx->drm_dev, ctx->dev, &ctx->dma_priv);
}

static u32 decon_calc_clkdiv(struct decon_context *ctx,
		const struct drm_display_mode *mode)
{
	unsigned long ideal_clk = mode->clock * 1000;
	u32 clkdiv;

	/* Find the clock divider value that gets us closest to ideal_clk */
	clkdiv = DIV_ROUND_UP(clk_get_rate(ctx->vclk), ideal_clk);

	return (clkdiv < 0x100) ? clkdiv : 0xff;
}

/* The panel takes a compressed stream, at 1/2 or 1/3 of the width. */
static void decon_commit_mic(struct decon_context *ctx,
			     const struct drm_display_mode *mode)
{
	u32 val;

	if (ctx->mic_ratio == 2) {
		writel(VIDTCON5_LINEVAL(mode->vdisplay - 1) |
		       VIDTCON5_HOZVAL(mode->hdisplay / 2 - 1),
		       ctx->regs + VIDTCON5);
		writel(VIDTCON6_LINEVAL(mode->vdisplay - 1) |
		       VIDTCON6_HOZVAL(mode->hdisplay / 2 - 1),
		       ctx->regs + VIDTCON6);
		val = DECON_MIC_CON0_WIDTH_C(mode->hdisplay * 3 / 2);
	} else {
		writel(VIDTCON5_LINEVAL(mode->vdisplay / 2 - 1) |
		       VIDTCON5_HOZVAL(mode->hdisplay * 2 / 3 - 1),
		       ctx->regs + VIDTCON5);
		writel(VIDTCON6_LINEVAL(mode->vdisplay - 1) |
		       VIDTCON6_HOZVAL(mode->hdisplay / 3 - 1),
		       ctx->regs + VIDTCON6);
		val = DECON_MIC_CON0_WIDTH_C(mode->hdisplay * 2) |
		      DECON_MIC_CON0_MIC_PIXEL_ORDER_F |
		      DECON_MIC_CON0_MIC_PARA_CR_CTRL_F;
	}
	writel(val, ctx->regs + DECON_MIC_CON0);

	val = readl(ctx->regs + ENHANCER_MIC_CTRL);
	writel(val | ENHANCER_MIC_CTRL_MIC_ON_F, ctx->regs + ENHANCER_MIC_CTRL);
}

static void decon_commit(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	struct drm_display_mode *mode = &crtc->base.state->adjusted_mode;
	u32 val, clkdiv;

	/* nothing to do if we haven't set the mode yet */
	if (mode->htotal == 0 || mode->vtotal == 0)
		return;

	if (!ctx->i80_if) {
		int vsync_len, vbpd, vfpd, hsync_len, hbpd, hfpd;
	      /* setup vertical timing values. */
		vsync_len = mode->crtc_vsync_end - mode->crtc_vsync_start;
		vbpd = mode->crtc_vtotal - mode->crtc_vsync_end;
		vfpd = mode->crtc_vsync_start - mode->crtc_vdisplay;

		val = VIDTCON0_VBPD(vbpd - 1) | VIDTCON0_VFPD(vfpd - 1);
		writel(val, ctx->regs + VIDTCON0);

		val = VIDTCON1_VSPW(vsync_len - 1);
		writel(val, ctx->regs + VIDTCON1);

		/* setup horizontal timing values.  */
		hsync_len = mode->crtc_hsync_end - mode->crtc_hsync_start;
		hbpd = mode->crtc_htotal - mode->crtc_hsync_end;
		hfpd = mode->crtc_hsync_start - mode->crtc_hdisplay;

		/* setup horizontal timing values.  */
		val = VIDTCON2_HBPD(hbpd - 1) | VIDTCON2_HFPD(hfpd - 1);
		writel(val, ctx->regs + VIDTCON2);

		val = VIDTCON3_HSPW(hsync_len - 1);
		writel(val, ctx->regs + VIDTCON3);
	}

	/* setup horizontal and vertical display size. */
	val = VIDTCON4_LINEVAL(mode->vdisplay - 1) |
	       VIDTCON4_HOZVAL(mode->hdisplay - 1);
	writel(val, ctx->regs + VIDTCON4);

	writel(mode->vdisplay - 1, ctx->regs + LINECNT_OP_THRESHOLD);

	if (ctx->mic_ratio)
		decon_commit_mic(ctx, mode);

	/*
	 * fields of register with prefix '_F' would be updated
	 * at vsync(same as dma start)
	 */
	val = VIDCON0_ENVID | VIDCON0_ENVID_F;
	writel(val, ctx->regs + VIDCON0);

	/* Command mode sends each frame as fast as the clock allows. */
	clkdiv = ctx->i80_if ? 1 : decon_calc_clkdiv(ctx, mode);
	if (clkdiv > 1) {
		val = VCLKCON1_CLKVAL_NUM_VCLK(clkdiv - 1);
		writel(val, ctx->regs + VCLKCON1);
		writel(val, ctx->regs + VCLKCON2);
	}

	val = readl(ctx->regs + DECON_UPDATE);
	val |= DECON_UPDATE_STANDALONE_F;
	writel(val, ctx->regs + DECON_UPDATE);
}

static void decon_enable_te_irq(struct decon_context *ctx)
{
	lockdep_assert_held(&ctx->te_lock);

	if (!ctx->te_irq_enabled) {
		ctx->te_irq_enabled = true;
		enable_irq(ctx->te_irq);
	}
}

static int decon_enable_vblank(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	unsigned long flags;
	u32 val;

	/* The panel's tearing effect signal is the vblank of command mode. */
	if (ctx->i80_if) {
		spin_lock_irqsave(&ctx->te_lock, flags);
		set_bit(0, &ctx->irq_flags);
		decon_enable_te_irq(ctx);
		spin_unlock_irqrestore(&ctx->te_lock, flags);
		return 0;
	}

	if (!test_and_set_bit(0, &ctx->irq_flags)) {
		val = readl(ctx->regs + VIDINTCON0);

		val |= VIDINTCON0_INT_ENABLE;
		val |= VIDINTCON0_INT_FRAME;
		val &= ~VIDINTCON0_FRAMESEL0_MASK;
		val |= VIDINTCON0_FRAMESEL0_VSYNC;

		writel(val, ctx->regs + VIDINTCON0);
	}

	return 0;
}

static void decon_disable_vblank(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	u32 val;

	/* The TE handler turns its interrupt off once nothing needs it. */
	if (test_and_clear_bit(0, &ctx->irq_flags) && !ctx->i80_if) {
		val = readl(ctx->regs + VIDINTCON0);

		val &= ~VIDINTCON0_INT_ENABLE;
		val &= ~VIDINTCON0_INT_FRAME;

		writel(val, ctx->regs + VIDINTCON0);
	}
}

static void decon_win_set_pixfmt(struct decon_context *ctx, unsigned int win,
				 struct drm_framebuffer *fb)
{
	unsigned long val;
	int padding;
	unsigned int shift = ctx->data->wincon_burstlen_shift;

	val = readl(ctx->regs + WINCON(win));
	val &= ~WINCONx_BPPMODE_MASK;

	switch (fb->format->format) {
	case DRM_FORMAT_RGB565:
		val |= WINCONx_BPPMODE_16BPP_565;
		val |= WINCONx_BURSTLEN_16WORD(shift);
		break;
	case DRM_FORMAT_XRGB8888:
		val |= WINCONx_BPPMODE_24BPP_xRGB;
		val |= WINCONx_BURSTLEN_16WORD(shift);
		break;
	case DRM_FORMAT_XBGR8888:
		val |= WINCONx_BPPMODE_24BPP_xBGR;
		val |= WINCONx_BURSTLEN_16WORD(shift);
		break;
	case DRM_FORMAT_RGBX8888:
		val |= WINCONx_BPPMODE_24BPP_RGBx;
		val |= WINCONx_BURSTLEN_16WORD(shift);
		break;
	case DRM_FORMAT_BGRX8888:
		val |= WINCONx_BPPMODE_24BPP_BGRx;
		val |= WINCONx_BURSTLEN_16WORD(shift);
		break;
	case DRM_FORMAT_ARGB8888:
		val |= WINCONx_BPPMODE_32BPP_ARGB | WINCONx_BLD_PIX |
			WINCONx_ALPHA_SEL;
		val |= WINCONx_BURSTLEN_16WORD(shift);
		break;
	case DRM_FORMAT_ABGR8888:
		val |= WINCONx_BPPMODE_32BPP_ABGR | WINCONx_BLD_PIX |
			WINCONx_ALPHA_SEL;
		val |= WINCONx_BURSTLEN_16WORD(shift);
		break;
	case DRM_FORMAT_RGBA8888:
		val |= WINCONx_BPPMODE_32BPP_RGBA | WINCONx_BLD_PIX |
			WINCONx_ALPHA_SEL;
		val |= WINCONx_BURSTLEN_16WORD(shift);
		break;
	case DRM_FORMAT_BGRA8888:
	default:
		val |= WINCONx_BPPMODE_32BPP_BGRA | WINCONx_BLD_PIX |
			WINCONx_ALPHA_SEL;
		val |= WINCONx_BURSTLEN_16WORD(shift);
		break;
	}

	DRM_DEV_DEBUG_KMS(ctx->dev, "cpp = %d\n", fb->format->cpp[0]);

	/*
	 * In case of exynos, setting dma-burst to 16Word causes permanent
	 * tearing for very small buffers, e.g. cursor buffer. Burst Mode
	 * switching which is based on plane size is not recommended as
	 * plane size varies a lot towards the end of the screen and rapid
	 * movement causes unstable DMA which results into iommu crash/tear.
	 */

	padding = (fb->pitches[0] / fb->format->cpp[0]) - fb->width;
	if (fb->width + padding < MIN_FB_WIDTH_FOR_16WORD_BURST) {
		val &= ~WINCONx_BURSTLEN_MASK(shift);
		val |= WINCONx_BURSTLEN_8WORD(shift);
	}

	writel(val, ctx->regs + WINCON(win));
}

static void decon_win_set_colkey(struct decon_context *ctx, unsigned int win)
{
	unsigned int keycon0 = 0, keycon1 = 0;

	keycon0 = ~(WxKEYCON0_KEYBL_EN | WxKEYCON0_KEYEN_F |
			WxKEYCON0_DIRCON) | WxKEYCON0_COMPKEY(0);

	keycon1 = WxKEYCON1_COLVAL(0xffffffff);

	writel(keycon0, ctx->regs + WKEYCON0_BASE(win));
	writel(keycon1, ctx->regs + WKEYCON1_BASE(win));
}

static void decon_atomic_begin(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	int i;

	for (i = 0; i < WINDOWS_NR; i++)
		decon_shadow_protect_win(ctx, i, true);
}

static void decon_update_plane(struct exynos_drm_crtc *crtc,
			       struct exynos_drm_plane *plane)
{
	struct exynos_drm_plane_state *state =
				to_exynos_plane_state(plane->base.state);
	struct decon_context *ctx = crtc->ctx;
	struct drm_framebuffer *fb = state->base.fb;
	int padding;
	unsigned long val, alpha;
	unsigned int last_x;
	unsigned int last_y;
	unsigned int win = plane->index;
	unsigned int cpp = fb->format->cpp[0];
	unsigned int pitch = fb->pitches[0];
	unsigned int vidw_addr0_base = ctx->data->vidw_buf_start_base;

	/*
	 * SHADOWCON/PRTCON register is used for enabling timing.
	 *
	 * for example, once only width value of a register is set,
	 * if the dma is started then decon hardware could malfunction so
	 * with protect window setting, the register fields with prefix '_F'
	 * wouldn't be updated at vsync also but updated once unprotect window
	 * is set.
	 */

	/* buffer start address */
	val = (unsigned long)exynos_drm_fb_dma_addr(fb, 0);
	writel(val, ctx->regs + VIDW_BUF_START(vidw_addr0_base, win));
	if (ctx->i80_if) {
		/* Triple buffer mode rotates through all three addresses. */
		writel(val, ctx->regs + VIDW_BUF_START1(vidw_addr0_base, win));
		writel(val, ctx->regs + VIDW_BUF_START2(vidw_addr0_base, win));
	}

	padding = (pitch / cpp) - fb->width;

	/* buffer size */
	writel(fb->width + padding, ctx->regs + VIDW_WHOLE_X(win));
	writel(fb->height, ctx->regs + VIDW_WHOLE_Y(win));

	/* offset from the start of the buffer to read */
	writel(state->src.x, ctx->regs + VIDW_OFFSET_X(win));
	writel(state->src.y, ctx->regs + VIDW_OFFSET_Y(win));

	DRM_DEV_DEBUG_KMS(ctx->dev, "start addr = 0x%lx\n",
			(unsigned long)val);
	DRM_DEV_DEBUG_KMS(ctx->dev, "ovl_width = %d, ovl_height = %d\n",
			state->crtc.w, state->crtc.h);

	val = VIDOSDxA_TOPLEFT_X(state->crtc.x) |
		VIDOSDxA_TOPLEFT_Y(state->crtc.y);
	writel(val, ctx->regs + VIDOSD_A(win));

	last_x = state->crtc.x + state->crtc.w;
	if (last_x)
		last_x--;
	last_y = state->crtc.y + state->crtc.h;
	if (last_y)
		last_y--;

	val = VIDOSDxB_BOTRIGHT_X(last_x) | VIDOSDxB_BOTRIGHT_Y(last_y);

	writel(val, ctx->regs + VIDOSD_B(win));

	DRM_DEV_DEBUG_KMS(ctx->dev, "osd pos: tx = %d, ty = %d, bx = %d, by = %d\n",
			state->crtc.x, state->crtc.y, last_x, last_y);

	/* OSD alpha */
	alpha = VIDOSDxC_ALPHA0_R_F(0x0) |
			VIDOSDxC_ALPHA0_G_F(0x0) |
			VIDOSDxC_ALPHA0_B_F(0x0);

	writel(alpha, ctx->regs + VIDOSD_C(win));

	alpha = VIDOSDxD_ALPHA1_R_F(0xff) |
			VIDOSDxD_ALPHA1_G_F(0xff) |
			VIDOSDxD_ALPHA1_B_F(0xff);

	writel(alpha, ctx->regs + VIDOSD_D(win));

	decon_win_set_pixfmt(ctx, win, fb);

	/* hardware window 0 doesn't support color key. */
	if (win != 0)
		decon_win_set_colkey(ctx, win);

	/* The planes' alpha is premultiplied. */
	if (win != 0 && ctx->i80_if) {
		u32 coef = fb->format->has_alpha ?
			   BLENDE_COEF_ONE_MINUS_ALPHA_A : BLENDE_COEF_ZERO;

		writel(BLENDE_A_FUNC(BLENDE_COEF_ONE) | BLENDE_B_FUNC(coef) |
		       BLENDE_P_FUNC(BLENDE_COEF_ZERO) |
		       BLENDE_Q_FUNC(BLENDE_COEF_ZERO),
		       ctx->regs + BLENDE(win - 1));
	}

	/* wincon */
	val = readl(ctx->regs + WINCON(win));
	val |= WINCONx_TRIPLE_BUF_MODE;
	val |= WINCONx_ENWIN;
	writel(val, ctx->regs + WINCON(win));

	/* Enable DMA channel and unprotect windows */
	decon_shadow_protect_win(ctx, win, false);

	val = readl(ctx->regs + DECON_UPDATE);
	val |= DECON_UPDATE_STANDALONE_F;
	writel(val, ctx->regs + DECON_UPDATE);
}

static void decon_disable_plane(struct exynos_drm_crtc *crtc,
				struct exynos_drm_plane *plane)
{
	struct decon_context *ctx = crtc->ctx;
	unsigned int win = plane->index;
	u32 val;

	/* protect windows */
	decon_shadow_protect_win(ctx, win, true);

	/* wincon */
	val = readl(ctx->regs + WINCON(win));
	val &= ~WINCONx_ENWIN;
	writel(val, ctx->regs + WINCON(win));

	val = readl(ctx->regs + DECON_UPDATE);
	val |= DECON_UPDATE_STANDALONE_F;
	writel(val, ctx->regs + DECON_UPDATE);
}

static void decon_update(struct decon_context *ctx)
{
	writel(readl(ctx->regs + DECON_UPDATE) | DECON_UPDATE_STANDALONE_F,
	       ctx->regs + DECON_UPDATE);
}

/*
 * Send one frame. HWTRIGMASK gates every trigger, so it is set too. The
 * hardware's own trigger stays off: it would send the same frame again on
 * every TE.
 */
static void decon_i80_trigger(struct decon_context *ctx)
{
	u32 val = readl(ctx->regs + TRIGCON);

	val &= ~(TRIGCON_HWTRIG_INV_I80_RGB | TRIGCON_HWTRIGEN_I80_RGB |
		 TRIGCON_TRIG_SAVE_DISABLE_SYNCMGR);
	val |= TRIGCON_SWTRIGEN_I80_RGB | TRIGCON_HWTRIGMASK_DISPIF0 |
	       TRIGCON_HWTRIGMASK_DISPIF1;
	writel(val, ctx->regs + TRIGCON);
	writel(val | TRIGCON_SWTRIGCMD_I80_RGB, ctx->regs + TRIGCON);
}

static void decon_i80_send_event(struct decon_context *ctx)
{
	struct drm_crtc *crtc = &ctx->crtc->base;
	struct drm_pending_vblank_event *event;
	unsigned long flags;

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	event = ctx->event;
	ctx->event = NULL;
	if (event)
		drm_crtc_send_vblank_event(crtc, event);
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);

	if (event)
		drm_crtc_vblank_put(crtc);
}

static bool decon_i80_idle(u32 vidcon1)
{
	return !VIDCON1_LINECNT_GET(vidcon1) &&
	       (vidcon1 & VIDCON1_VSTATUS_MASK) == VIDCON1_VSTATUS_IDLE;
}

/*
 * Whether the last frame is still being sent. Its interrupt may still be
 * pending when the next TE arrives; an idle DECON without one lost the
 * trigger. Such a frame, or one that takes too long, is sent once more.
 */
static bool decon_i80_busy(struct decon_context *ctx)
{
	s64 ms;
	u32 val;

	lockdep_assert_held(&ctx->te_lock);

	if (!ctx->xfer_start)
		return false;

	ms = ktime_ms_delta(ktime_get(), ctx->xfer_start);
	val = readl(ctx->regs + VIDCON1(0));
	if (decon_i80_idle(val)) {
		if (readl(ctx->regs + VIDINTCON1) & VIDINTCON1_INT_I80) {
			ctx->xfer_start = 0;
			ctx->xfer_retried = false;
			return false;
		}
	} else if (ms < DECON_FRAME_TIMEOUT_MS) {
		return true;
	}

	dev_warn_ratelimited(ctx->dev,
			     "frame not sent after %lld ms (VIDCON1 %#x)%s\n",
			     ms, val, ctx->xfer_retried ? "" : ", again");
	ctx->xfer_start = 0;
	if (!ctx->xfer_retried) {
		ctx->xfer_retried = true;
		ctx->frame_pending = true;
	}

	return false;
}

static irqreturn_t decon_te_irq_handler(int irq, void *dev_id)
{
	struct decon_context *ctx = dev_id;
	bool sent = false;

	if (test_bit(0, &ctx->irq_flags))
		drm_crtc_handle_vblank(&ctx->crtc->base);

	spin_lock(&ctx->te_lock);

	/* A trigger during a transfer is lost: wait for the next TE then. */
	if (!decon_i80_busy(ctx) && ctx->frame_pending) {
		ctx->frame_pending = false;
		decon_update(ctx);
		decon_i80_trigger(ctx);
		ctx->xfer_start = ktime_get();
		sent = true;
	}

	/* A still picture needs no interrupts. */
	if (ctx->te_irq_enabled && !test_bit(0, &ctx->irq_flags) &&
	    !ctx->frame_pending && !ctx->xfer_start) {
		ctx->te_irq_enabled = false;
		disable_irq_nosync(ctx->te_irq);
	}

	spin_unlock(&ctx->te_lock);

	if (sent)
		decon_i80_send_event(ctx);

	return IRQ_HANDLED;
}

/* Send the new picture at the next TE, and its flip event with it. */
static void decon_i80_flush(struct decon_context *ctx)
{
	struct drm_crtc *crtc = &ctx->crtc->base;
	struct drm_pending_vblank_event *event = crtc->state->event;
	unsigned long flags;

	if (event) {
		crtc->state->event = NULL;
		WARN_ON(drm_crtc_vblank_get(crtc));

		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		WARN_ON(ctx->event);
		ctx->event = event;
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	}

	spin_lock_irqsave(&ctx->te_lock, flags);
	ctx->frame_pending = true;
	decon_enable_te_irq(ctx);
	spin_unlock_irqrestore(&ctx->te_lock, flags);
}

static void decon_atomic_flush(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	int i;

	for (i = 0; i < WINDOWS_NR; i++)
		decon_shadow_protect_win(ctx, i, false);

	if (ctx->i80_if)
		decon_i80_flush(ctx);
	else
		exynos_crtc_handle_event(crtc);
}

/*
 * Stop only once the frame in flight is sent: a frame cut off by its clocks
 * goes on from its old, by then freed framebuffer when they return.
 */
static void decon_i80_stop(struct decon_context *ctx)
{
	u32 val;

	val = readl(ctx->regs + TRIGCON);
	val &= ~(TRIGCON_HWTRIGEN_I80_RGB | TRIGCON_HWTRIGMASK_DISPIF0 |
		 TRIGCON_HWTRIGMASK_DISPIF1 | TRIGCON_SWTRIGCMD_I80_RGB);
	writel(val, ctx->regs + TRIGCON);

	if (!(readl(ctx->regs + VIDCON0) & VIDCON0_DECON_STOP_STATUS))
		return;

	if (readl_poll_timeout(ctx->regs + VIDCON1(0), val, decon_i80_idle(val),
			       10, DECON_FRAME_TIMEOUT_MS * USEC_PER_MSEC))
		dev_warn(ctx->dev, "frame still being sent (VIDCON1 %#x)\n",
			 val);

	val = readl(ctx->regs + VIDCON0);
	val &= ~(VIDCON0_ENVID | VIDCON0_ENVID_F);
	writel(val, ctx->regs + VIDCON0);
	decon_update(ctx);

	if (readl_poll_timeout(ctx->regs + VIDCON0, val,
			       !(val & VIDCON0_DECON_STOP_STATUS),
			       10, 20 * USEC_PER_MSEC))
		dev_warn(ctx->dev, "did not stop (VIDCON0 %#x)\n", val);
}

static void decon_i80_init(struct decon_context *ctx)
{
	u32 val;

	/* The bootloader leaves DECON running from its framebuffer. */
	decon_i80_stop(ctx);

	writel(VIDCON0_SWRESET, ctx->regs + VIDCON0);
	if (readl_poll_timeout(ctx->regs + VIDCON0, val,
			       !(val & VIDCON0_SWRESET),
			       10, 20 * USEC_PER_MSEC))
		dev_warn(ctx->dev, "reset not finished (VIDCON0 %#x)\n", val);

	val = readl(ctx->regs + DECON_CMU);
	writel(val & ~DECON_CMU_ALL_CLKGATE_ENABLE, ctx->regs + DECON_CMU);
	writel(BLENDCON_NEW_8BIT_ALPHA_VALUE, ctx->regs + BLENDCON);

	val = readl(ctx->regs + VIDOUTCON0) & ~VIDOUTCON0_IF_MASK;
	val |= VIDOUTCON0_I80IF | VIDOUTCON0_DISP_IF_0_ON;
	writel(val, ctx->regs + VIDOUTCON0);

	val = readl(ctx->regs + VIDCON1(0));
	val &= ~(VIDCON1_VCLK_MASK | VIDCON1_RGB_ORDER_O_MASK);
	val |= VIDCON1_VCLK_RUN_VDEN_DISABLE | VIDCON1_RGB_ORDER_O_RGB;
	writel(val, ctx->regs + VIDCON1(0));

	/* The clocks only run while a frame is sent. */
	val = readl(ctx->regs + VCLKCON0) & ~VCLKCON0_VCLKFREE;
	val |= VCLKCON0_ECLK_IDLE_GATE_EN | VCLKCON0_CLKVALUP;
	writel(val, ctx->regs + VCLKCON0);

	val = readl(ctx->regs + VIDINTCON0);
	val |= VIDINTCON0_INT_ENABLE | VIDINTCON0_INT_I80_EN;
	writel(val, ctx->regs + VIDINTCON0);
}

static void decon_init(struct decon_context *ctx)
{
	if (ctx->i80_if) {
		decon_i80_init(ctx);
		return;
	}

	writel(VIDCON0_SWRESET, ctx->regs + VIDCON0);

	writel(VIDOUTCON0_DISP_IF_0_ON | VIDOUTCON0_RGBIF,
	       ctx->regs + VIDOUTCON0);

	writel(VCLKCON0_CLKVALUP | VCLKCON0_VCLKFREE, ctx->regs + VCLKCON0);

	writel(VIDCON1_VCLK_HOLD, ctx->regs + VIDCON1(0));
}

static void decon_atomic_enable(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	int ret;

	ret = pm_runtime_resume_and_get(ctx->dev);
	if (ret < 0) {
		DRM_DEV_ERROR(ctx->dev, "failed to enable DECON device.\n");
		return;
	}

	decon_init(ctx);
	enable_irq(ctx->irq);

	/* if vblank was enabled status, enable it again. */
	if (test_and_clear_bit(0, &ctx->irq_flags))
		decon_enable_vblank(ctx->crtc);

	decon_commit(ctx->crtc);
}

static void decon_i80_disable(struct decon_context *ctx)
{
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&ctx->te_lock, flags);
	ctx->frame_pending = false;
	if (ctx->te_irq_enabled) {
		ctx->te_irq_enabled = false;
		disable_irq_nosync(ctx->te_irq);
	}
	spin_unlock_irqrestore(&ctx->te_lock, flags);
	synchronize_irq(ctx->te_irq);

	decon_i80_stop(ctx);

	val = readl(ctx->regs + VIDINTCON0);
	val &= ~(VIDINTCON0_INT_ENABLE | VIDINTCON0_INT_I80_EN);
	writel(val, ctx->regs + VIDINTCON0);

	ctx->xfer_start = 0;
	ctx->xfer_retried = false;
	decon_i80_send_event(ctx);
}

static void decon_atomic_disable(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	int i;

	/*
	 * We need to make sure that all windows are disabled before we
	 * suspend that connector. Otherwise we might try to scan from
	 * a destroyed buffer later.
	 */
	for (i = 0; i < WINDOWS_NR; i++)
		decon_disable_plane(crtc, &ctx->planes[i]);

	if (ctx->i80_if)
		decon_i80_disable(ctx);

	disable_irq(ctx->irq);
	pm_runtime_put_sync(ctx->dev);
}

static const struct exynos_drm_crtc_ops decon_crtc_ops = {
	.atomic_enable = decon_atomic_enable,
	.atomic_disable = decon_atomic_disable,
	.enable_vblank = decon_enable_vblank,
	.disable_vblank = decon_disable_vblank,
	.atomic_begin = decon_atomic_begin,
	.update_plane = decon_update_plane,
	.disable_plane = decon_disable_plane,
	.atomic_flush = decon_atomic_flush,
};


static irqreturn_t decon_irq_handler(int irq, void *dev_id)
{
	struct decon_context *ctx = (struct decon_context *)dev_id;
	u32 val, clear_bit;

	/* The frame ends as it is acknowledged, see decon_i80_busy(). */
	spin_lock(&ctx->te_lock);
	val = readl(ctx->regs + VIDINTCON1);

	clear_bit = ctx->i80_if ? VIDINTCON1_INT_I80 : VIDINTCON1_INT_FRAME;
	if (val & clear_bit) {
		writel(clear_bit, ctx->regs + VIDINTCON1);
		ctx->xfer_start = 0;
		ctx->xfer_retried = false;
	}
	spin_unlock(&ctx->te_lock);

	/* check the crtc is detached already from encoder */
	if (!ctx->drm_dev)
		goto out;

	/* check if crtc and vblank have been initialized properly */
	if (!drm_dev_has_vblank(ctx->drm_dev))
		goto out;

	if (!ctx->i80_if) {
		drm_crtc_handle_vblank(&ctx->crtc->base);

		/* set wait vsync event to zero and wake up queue. */
		if (atomic_read(&ctx->wait_vsync_event)) {
			atomic_set(&ctx->wait_vsync_event, 0);
			wake_up(&ctx->wait_vsync_queue);
		}
	}
out:
	return IRQ_HANDLED;
}

static int decon_bind(struct device *dev, struct device *master, void *data)
{
	struct decon_context *ctx = dev_get_drvdata(dev);
	struct drm_device *drm_dev = data;
	struct exynos_drm_plane *exynos_plane;
	unsigned int i;
	int ret;

	ret = decon_ctx_initialize(ctx, drm_dev);
	if (ret) {
		DRM_DEV_ERROR(dev, "decon_ctx_initialize failed.\n");
		return ret;
	}

	for (i = 0; i < WINDOWS_NR; i++) {
		ctx->configs[i].pixel_formats = decon_formats;
		ctx->configs[i].num_pixel_formats = ARRAY_SIZE(decon_formats);
		ctx->configs[i].zpos = i;
		ctx->configs[i].type = decon_win_types[i];

		ret = exynos_plane_init(drm_dev, &ctx->planes[i], i,
					&ctx->configs[i]);
		if (ret)
			return ret;
	}

	exynos_plane = &ctx->planes[DEFAULT_WIN];
	ctx->crtc = exynos_drm_crtc_create(drm_dev, &exynos_plane->base,
			EXYNOS_DISPLAY_TYPE_LCD, &decon_crtc_ops, ctx);
	if (IS_ERR(ctx->crtc)) {
		decon_ctx_remove(ctx);
		return PTR_ERR(ctx->crtc);
	}

	if (ctx->encoder)
		exynos_dpi_bind(drm_dev, ctx->encoder);

	return 0;

}

static void decon_unbind(struct device *dev, struct device *master,
			void *data)
{
	struct decon_context *ctx = dev_get_drvdata(dev);

	decon_atomic_disable(ctx->crtc);

	if (ctx->encoder)
		exynos_dpi_remove(ctx->encoder);

	decon_ctx_remove(ctx);
}

static const struct component_ops decon_component_ops = {
	.bind	= decon_bind,
	.unbind = decon_unbind,
};

/* The panel's tearing effect signal paces command mode. */
static int decon_te_init(struct decon_context *ctx)
{
	struct device *dev = ctx->dev;
	struct gpio_desc *te;
	int ret;

	te = devm_gpiod_get(dev, "te", GPIOD_IN);
	if (IS_ERR(te))
		return dev_err_probe(dev, PTR_ERR(te), "failed to get TE\n");

	ctx->te_irq = gpiod_to_irq(te);
	if (ctx->te_irq < 0)
		return dev_err_probe(dev, ctx->te_irq, "TE has no interrupt\n");

	ret = devm_request_irq(dev, ctx->te_irq, decon_te_irq_handler,
			       IRQF_TRIGGER_RISING | IRQF_NO_AUTOEN,
			       "drm_decon_te", ctx);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request TE\n");

	return 0;
}

static int decon_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct decon_context *ctx;
	struct device_node *i80_if_timings;
	int ret;

	if (!dev->of_node)
		return -ENODEV;

	ctx = devm_kzalloc_obj(dev, *ctx);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = dev;
	ctx->data = of_device_get_match_data(dev);

	i80_if_timings = of_get_child_by_name(dev->of_node, "i80-if-timings");
	if (i80_if_timings)
		ctx->i80_if = true;
	of_node_put(i80_if_timings);

	spin_lock_init(&ctx->te_lock);

	of_property_read_u32(dev->of_node, "samsung,mic-ratio",
			     &ctx->mic_ratio);
	if (ctx->mic_ratio && ctx->mic_ratio != 2 && ctx->mic_ratio != 3)
		return dev_err_probe(dev, -EINVAL, "invalid MIC ratio %u\n",
				     ctx->mic_ratio);

	ctx->regs = of_iomap(dev->of_node, 0);
	if (!ctx->regs)
		return -ENOMEM;

	ctx->pclk = devm_clk_get(dev, "pclk_decon0");
	if (IS_ERR(ctx->pclk)) {
		dev_err(dev, "failed to get bus clock pclk\n");
		ret = PTR_ERR(ctx->pclk);
		goto err_iounmap;
	}

	ctx->aclk = devm_clk_get(dev, "aclk_decon0");
	if (IS_ERR(ctx->aclk)) {
		dev_err(dev, "failed to get bus clock aclk\n");
		ret = PTR_ERR(ctx->aclk);
		goto err_iounmap;
	}

	ctx->eclk = devm_clk_get(dev, "decon0_eclk");
	if (IS_ERR(ctx->eclk)) {
		dev_err(dev, "failed to get eclock\n");
		ret = PTR_ERR(ctx->eclk);
		goto err_iounmap;
	}

	ctx->vclk = devm_clk_get(dev, "decon0_vclk");
	if (IS_ERR(ctx->vclk)) {
		dev_err(dev, "failed to get vclock\n");
		ret = PTR_ERR(ctx->vclk);
		goto err_iounmap;
	}

	ret =  platform_get_irq_byname(pdev, ctx->i80_if ? "lcd_sys" : "vsync");
	if (ret < 0)
		goto err_iounmap;

	/* The handler reads registers that only answer while enabled. */
	ctx->irq = ret;
	ret = devm_request_irq(dev, ctx->irq, decon_irq_handler,
			       IRQF_NO_AUTOEN, "drm_decon", ctx);
	if (ret) {
		dev_err(dev, "irq request failed.\n");
		goto err_iounmap;
	}

	if (ctx->i80_if) {
		ret = decon_te_init(ctx);
		if (ret)
			goto err_iounmap;
	}

	init_waitqueue_head(&ctx->wait_vsync_queue);
	atomic_set(&ctx->wait_vsync_event, 0);

	platform_set_drvdata(pdev, ctx);

	ctx->encoder = exynos_dpi_probe(dev);
	if (IS_ERR(ctx->encoder)) {
		ret = PTR_ERR(ctx->encoder);
		goto err_iounmap;
	}

	pm_runtime_enable(dev);

	ret = component_add(dev, &decon_component_ops);
	if (ret)
		goto err_disable_pm_runtime;

	return ret;

err_disable_pm_runtime:
	pm_runtime_disable(dev);

err_iounmap:
	iounmap(ctx->regs);

	return ret;
}

static void decon_remove(struct platform_device *pdev)
{
	struct decon_context *ctx = dev_get_drvdata(&pdev->dev);

	pm_runtime_disable(&pdev->dev);

	iounmap(ctx->regs);

	component_del(&pdev->dev, &decon_component_ops);
}

static int exynos7_decon_suspend(struct device *dev)
{
	struct decon_context *ctx = dev_get_drvdata(dev);

	clk_disable_unprepare(ctx->vclk);
	clk_disable_unprepare(ctx->eclk);
	clk_disable_unprepare(ctx->aclk);
	clk_disable_unprepare(ctx->pclk);

	return 0;
}

static int exynos7_decon_resume(struct device *dev)
{
	struct decon_context *ctx = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(ctx->pclk);
	if (ret < 0) {
		DRM_DEV_ERROR(dev, "Failed to prepare_enable the pclk [%d]\n",
			      ret);
		goto err_pclk_enable;
	}

	ret = clk_prepare_enable(ctx->aclk);
	if (ret < 0) {
		DRM_DEV_ERROR(dev, "Failed to prepare_enable the aclk [%d]\n",
			      ret);
		goto err_aclk_enable;
	}

	ret = clk_prepare_enable(ctx->eclk);
	if  (ret < 0) {
		DRM_DEV_ERROR(dev, "Failed to prepare_enable the eclk [%d]\n",
			      ret);
		goto err_eclk_enable;
	}

	ret = clk_prepare_enable(ctx->vclk);
	if  (ret < 0) {
		DRM_DEV_ERROR(dev, "Failed to prepare_enable the vclk [%d]\n",
			      ret);
		goto err_vclk_enable;
	}

	return 0;

err_vclk_enable:
	clk_disable_unprepare(ctx->eclk);
err_eclk_enable:
	clk_disable_unprepare(ctx->aclk);
err_aclk_enable:
	clk_disable_unprepare(ctx->pclk);
err_pclk_enable:
	return ret;
}

static DEFINE_RUNTIME_DEV_PM_OPS(exynos7_decon_pm_ops, exynos7_decon_suspend,
				 exynos7_decon_resume, NULL);

struct platform_driver decon_driver = {
	.probe		= decon_probe,
	.remove		= decon_remove,
	.driver		= {
		.name	= "exynos-decon",
		.pm	= pm_ptr(&exynos7_decon_pm_ops),
		.of_match_table = decon_driver_dt_match,
	},
};
