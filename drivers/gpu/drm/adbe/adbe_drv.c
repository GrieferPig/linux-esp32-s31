// SPDX-License-Identifier: GPL-2.0-only
/*
 * DRM/KMS driver for the Apple A8, A9 and A10 display pipe, disp0.
 *
 * iBoot leaves the panel link (eDP on the iPads, MIPI DSI on the A8 iPod
 * touch and iPhone), the panel and the timing generator running.
 * This driver adopts that mode and never programs timings or clocks; it
 * trains the link only after a sleep with the panel off (see below), with the
 * boot loader's link settings. It offers one XRGB8888 primary plane. A new
 * framebuffer reaches the pipe through the ADP parameter FIFO, which holds
 * the packet until the next frame boundary and applies it there; the pipe
 * then raises the "packet applied" status bit, which completes the page flip.
 * A flip event therefore never arrives before the new buffer is being
 * scanned out.
 *
 * The block is the ADBE back end of iOS's AppleH8ADBE0 kext
 * (AppleMobileADBE0, AppleH7DisplayPipe). Its FIFO port and layer registers
 * (0x10c0, 0x402c, 0x4030, 0x4038, 0x4068) sit at the same offsets as in the
 * H7 pipe driven by drivers/gpu/drm/adp.
 *
 * Disabling the CRTC scans out the boot framebuffer instead of clearing
 * the layer enable or touching the link: neither has been verified on
 * hardware. It is cleared to black once a client frame has replaced the
 * boot picture; before that, the picture iBoot or m1n1 left stays.
 *
 * The pipe's bus is 32 bits wide with DRAM at bus address 0. iBoot leaves
 * the display DART in bypass, so the plane base register holds the low 32
 * bits of the boot framebuffer's physical address; the bus offset is taken
 * from that live scanout. Probe confirms the bypass by reading the DART,
 * never writing it, and leaves the display to simpledrm otherwise.
 * Scanout buffers are ordinary DMA allocations that must fall inside the
 * same 4 GiB window.
 *
 * By default the pipe keeps reading the boot framebuffer exactly as iBoot or
 * m1n1 left it: probe neither switches its path nor shows anything else
 * until a client's first frame.
 *
 * With dart_scanout=1 the pipe reads through dart-disp0 instead, as on iOS,
 * where IOMobileFramebuffer maps every swap surface through the display's
 * IOMapper as one DART segment. Any buffer, including another device's
 * scattered dma-buf, can then be scanned out. Probe maps the live boot
 * framebuffer at its bypass bus address before translation starts, keeps
 * every buffer it handed to the pipe mapped until the pipe is seen reading a
 * newer one, and returns the DART to bypass, on the boot framebuffer, at
 * shutdown.
 *
 * Where the device tree gives the panel supply, it goes off in system sleep,
 * as on iOS, where AppleDPDisplayPowerController switches the panel's
 * lcd_ldo and the DisplayPort transmitter (an Analogix DP core) trains the
 * link again on every wake. The transmitter's AUX channel is a drm_dp_aux,
 * so DPCD access goes through the shared DP helpers. The pipe and the transmitter keep running as iBoot set them
 * up: only the sink loses power. Before the supply is cut, the link must
 * read back as trained over AUX and the supply must read on; otherwise the
 * panel stays on for that sleep. On wake the link gets the boot loader's
 * configuration and a no-handshake (fast) training, as iOS does, and the
 * backlight comes on only after the link reads back trained.
 *
 * The A10's pipe blends a second layer, layer 1, over layer 0 and a black
 * background. There it is an overlay plane: ARGB8888 (premultiplied or
 * straight alpha) or NV12 (BT.601 or BT.709, limited or full range),
 * anywhere on the screen and scaled from 1/4 to 4 times on each axis by the
 * layer's 9-tap polyphase scaler. While it is on, every packet carries its
 * whole state and the blender's, and layer 0 blends premultiplied, which
 * shows its colours whatever its X byte holds. No blend mode ignores the
 * alpha byte of a blended layer, so the overlay takes no XRGB. The overlay
 * needs scanout in bypass.
 */

#include <linux/aperture.h>
#include <linux/apple-dart.h>
#include <linux/backlight.h>
#include <linux/console.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>
#include <linux/timer.h>
#include <linux/workqueue.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/display/drm_dp_helper.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_drv.h>
#include <drm/drm_dumb_buffers.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_panel.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

/* Offsets in the ADP window, reg[0]. */
#define ADP_SPDS		0x1014	/* [15:0] SPDS version */
#define ADP_SPDS_VERSION	0x13
#define ADP_PARMST		0x101c	/* parameter FIFO state */
#define ADP_PARMST_STATE	GENMASK(7, 4)
#define ADP_INTEN		0x1028
#define ADP_STATUS		0x102c	/* W1C; reads are unmasked */
#define ADP_CRC			0x2030	/* blend CRC, read only */
#define ADP_CRC_CTL		0x1074	/* iOS: 1 enables blend CRC, 0 disables */
#define ADP_CRC_CTL_EN		BIT(0)
#define ADP_BLEND_BYPASS	0x2020	/* bit 0: one full-screen layer, alpha ignored */
#define ADP_FRAME		0x1034	/* [15:0] frame counter */
#define ADP_VALID		0x1038	/* bit 0: pipe state usable */
#define ADP_FIFO_PTR		0x1040
#define ADP_FIFO_PTR_BUSY	GENMASK(12, 0)	/* != 0: packet in flight */
#define ADP_PKT			0x10c0	/* parameter FIFO push port */

/* Pipe 0, layer 0. */
#define ADP_FORMAT		0x402c
#define ADP_FORMAT_FLAGS	(BIT(0) | BIT(21) | BIT(22) | GENMASK(27, 24))
#define ADP_BASE		0x4030
#define ADP_STRIDE		0x4038
/*
 * One-plane layer format words, as the A10 pipe takes them through the FIFO.
 * The iPhone 7's boot layer is two-plane 10-bit (0x036e4001), with the low
 * bits in a second plane at ADP_BASE + 4 and ADP_STRIDE + 4.
 */
#define ADP_FORMAT_XRGB8888	0x053e4001
#define ADP_FORMAT_XRGB2101010	0x013e4001
#define ADP_FORMAT_SPLIT_10BIT	0x036e4001
#define ADP_LAYERS		0x4068

/*
 * The overlay, layer 1, and the blender (A10). ADP_VALID holds a layer
 * enable per layer, bit 4 * n. Layer n's registers are at ADP_LAYER(n) +
 * offset; plane 1 of a layer is the chroma plane (programmed like plane 0
 * for RGB). Rectangles are x << 16 | y and w << 16 | h. Layer 1's registers
 * are only written, never read.
 */
#define ADP_LAYER_EN(n)		BIT(4 * (n))
#define ADP_BACKGROUND		0x2024	/* bit 31 enable, 10:10:10 RGB */
#define  ADP_BACKGROUND_BLACK	BIT(31)
#define ADP_BLEND(n)		(0x2028 + 4 * (n))	/* stage n: layer n, mode */
#define ADP_LAYER(n)		(0x4000 + 0x2000 * (n))
#define L_PIPE_CTL		0x020	/* scaler mode */
#define L_QOS			0x024	/* and 0x028 */
#define L_FORMAT		0x02c	/* then bases and strides */
#define L_SRC_ORIGIN		0x040	/* per plane, then the sizes */
#define L_DST_ORIGIN		0x050	/* then the size */
#define L_REGION_CTL		0x068	/* RGB: region 0 = the source */
#define L_REGION0_ORIGIN	0x06c
#define L_REGION0_SIZE		0x07c
#define L_SCALE_POS_X		0x094	/* per plane: 16.16, buffer coordinates */
#define L_SCALE_STEP_X		0x09c	/* src / dst, 12.20 */
#define L_SCALE_POS_Y		0x0a4
#define L_SCALE_STEP_Y		0x0ac
#define L_CSC_CTL		0x0b4	/* YCbCr to RGB */
#define L_CSC			0x0b8	/* pre-offsets[3], s3.12 matrix, post-offsets[3] */
#define L_CM_CTL		0x0f4	/* the layer's colour manager; 1: bypass */
#define L_SCALE_INV_X		0x12c	/* per plane: dst / src, 12.20 */
#define L_COEF(axis)		(0x1000 + 0x800 * (axis))	/* taps: H, V */
#define ADBE_COEF_WORDS		(9 * 32)
#define ADBE_COEF_NONE		0xff
/*
 * Mode words: a value bit and a write-enable bit per setting, the enables
 * always set (0xaaaaaaaa).
 */
#define PIPE_CTL_BYPASS		0xaaaaaaab	/* unscaled RGB: no scaler */
#define PIPE_CTL_SCALE		0xaaaaaaaa	/* scaler, with taps */
#define PIPE_CTL_YUV_1TO1	0xaaaabaaa	/* unscaled 4:2:0: chroma upsampled */
#define REGION_CTL_NONE		0xaaaaaba0
#define REGION_CTL_0		0xaaaaaba1
#define CSC_CTL_BYPASS		0xaaaaaaab
#define CSC_CTL_ON		0xaaaaaaaa
#define CSC_OFFSET(v)		(0xaaaaa800 | ((v) & 0x7ff))	/* 10-bit units */
#define CSC_COEF(v)		(0xaaaa0000 | (u16)(v))
#define CM_CTL_BYPASS		1
#define BLEND_OFF		0xaaaffe8a	/* | layer */
#define BLEND_ALPHA		0xaaaffe9a	/* src a + dst (1 - a); alone: src */
#define BLEND_PREMULT		0xaaaffeaa	/* src + dst (1 - a) */
#define ADBE_QOS(boot)		(0x30000 | ((boot) & 0xfff3))
#define ADP_FORMAT_NV12		0x085e4001	/* linear 4:2:0, Y then CbCr */
#define ADBE_SCALE_MIN		0x4000		/* src / dst, 16.16: 4x up */
#define ADBE_SCALE_MAX		0x40000		/* 4x down */
#define ADBE_OV_WORDS		96		/* layer 1 without its taps */

#define ADP_ST_VBI		BIT(0)
/*
 * Packet completion. Every parameter packet raises bit 10 at the frame
 * boundary where it is applied: the FIFO holds it (ParmSt 3, 0x1040 = 1)
 * until that boundary, then ParmSt returns to 1, 0x1040 to 0 and bit 10
 * sets together with VBI. iOS waits on 0x408; bit 3 ("packet synced") was
 * never seen on this pipe, but is accepted as well.
 */
#define ADP_ST_SYNCED		BIT(3)
#define ADP_ST_APPLIED		BIT(10)
#define ADP_ST_DONE		(ADP_ST_SYNCED | ADP_ST_APPLIED)
#define ADP_ST_ERRORS		0xa42	/* OutUnder, PFAlign, PFOver, RdErr */

/*
 * Parameter FIFO packets: a preamble (bit 31, armed bit 30, word count in
 * [28:16], token in [15:0]) followed by register entries, each a header
 * (bit 29, one data word in [28:16], register in [15:0]) and the value.
 * The pipe loads the token into its frame counter when it takes the packet,
 * so the driver sends the next frame number to keep the counter continuous.
 */
#define ADP_PKT_PREAMBLE	BIT(31)
#define ADP_PKT_ARMED		BIT(30)
#define ADP_PKT_COUNT		GENMASK(28, 16)
#define ADP_PKT_TOKEN		GENMASK(15, 0)
#define ADP_PKT_ENTRY		BIT(29)
#define ADP_PKT_REG		GENMASK(15, 0)
/* layer state, then the colour matrix (CTRL, then 9 coefficients) */
#define ADP_PKT_MAX_WORDS	(20 + ADBE_OV_WORDS + 2 * (1 + ADBE_COEF_WORDS) + 20)

/*
 * A10 colour, as iBoot leaves it calibrated for the panel: a gamut matrix
 * after blending (ADP_CM_*), and in the back end the "panel response
 * correction" (PRC), a 257-point curve per channel. The PRC curve is plain
 * MMIO, committed by writing 2 to PRC_COMMIT, and PRC_SIZE is nonzero while
 * it is on. Its entries 0..255 are u0.14 and entry 256 has 15 bits. Never
 * read PRC_COMMIT or PRC + 0x04. The matrix goes with each parameter packet.
 */
#define ADP_CM_CTRL		0x2074	/* bit 0: bypass */
#define  ADP_CM_CTRL_BYPASS	BIT(0)
#define ADP_CM_MATRIX		0x207c	/* 3x3, s4.12, a row per output channel */
#define BE_BLOCK_EN		0x04
#define  BE_BLOCK_EN_PRC	BIT(27)
#define PRC_COMMIT		0x00
#define PRC_SIZE		0x08
#define PRC_LUT(c, i)		(0x1000 + 0x400 * (c) + 4 * (i))
#define PRC_LUT_LAST(c)		(0x1c00 + 4 * (c))
#define PRC_LUT_SIZE		257
#define PRC_ENTRY_MAX		0x3fff
#define PRC_LAST_MAX		0x7fff

/*
 * Display DART (dart-disp0, "dart,s5l8960x" family), read only: TCR at 0xc
 * (one byte per stream, bit 7 = translate), TTBRs at 0x40 (valid bit 31,
 * PA >> 12). Page tables: 4 KiB granule, TTBR index = bus[31:30],
 * L1 = bus[29:21], L2 = bus[20:12], PTE valid bit 0, address bits [35:12].
 */
#define DART_WINDOWS		2
#define DART_STREAMS		4
#define DART_TTBRS		4
#define DART_TCR		0x0c
#define DART_TCR_TRANSLATE	BIT(7)
#define DART_TTBR(sid, idx)	(0x40 + 4 * ((sid) * DART_TTBRS + (idx)))
#define DART_TTBR_VALID		BIT(31)
#define DART_TTBR_ADDR		GENMASK(23, 0)
#define DART_PTE_VALID		BIT_ULL(0)
#define DART_PTE_ADDR		GENMASK_ULL(35, 12)

/*
 * DisplayPort transmitter ("displayport,s8003", AppleANXDPTX), the "dp"
 * window: an Analogix DP core, but AUX takes the request nibble next to
 * address bits 19:16 and keeps its data at 0xc00, as iOS's readDPCDGated and
 * writeDPCDGated use it. Status 0x3dc: bit 1 reply received, bit 0 AUX
 * error (cause in 0x780[3:0]); iOS unmasks both in 0x3f8 for a transaction.
 */
#define DPTX_INT_STA		0x3dc
#define DPTX_INT_STA_MASK	0x3f8
#define DPTX_INT_AUX_ERR	BIT(0)
#define DPTX_INT_RPLY		BIT(1)
#define DPTX_SYS_CTL_3		0x608
#define DPTX_SYS_CTL_3_HPD	BIT(6)
#define DPTX_ASSR		0x614	/* bit 0: alternate scrambler seed (setASSREnabledGated) */
#define DPTX_ASSR_EN		BIT(0)
#define DPTX_TRAINING_PTN	0x688	/* [1:0] pattern, bit 5 scrambling off */
#define DPTX_TRAINING_PTN_MASK	GENMASK(1, 0)
#define DPTX_TRAINING_NO_SCRAMBLE BIT(5)
#define DPTX_AUX_CH_STA		0x780
#define DPTX_AUX_STATUS		GENMASK(3, 0)
#define DPTX_AUX_STATUS_NACK	1
#define DPTX_AUX_STATUS_TIMEOUT	2
#define DPTX_AUX_STATUS_NACK_M	7
#define DPTX_AUX_RX_COMM	0x78c
#define DPTX_AUX_BUF_CTL	0x790
#define DPTX_AUX_BUF_CLR	BIT(9)
#define DPTX_AUX_BUF_COUNT	GENMASK(8, 0)
#define DPTX_AUX_LEN		0x794	/* length - 1 */
#define DPTX_AUX_ADDR_7_0	0x798
#define DPTX_AUX_ADDR_15_8	0x79c
#define DPTX_AUX_ADDR_19_16	0x7a0	/* [7:4] request, [3:0] address 19:16 */
#define DPTX_AUX_REQUEST	GENMASK(7, 4)
#define DPTX_AUX_CTL_2		0x7a4
#define DPTX_AUX_EN		BIT(0)
#define DPTX_AUX_ADDR_ONLY	BIT(1)
#define DPTX_AUX_DATA(i)	(0xc00 + 4 * (i))
#define DPTX_AUX_WAIT_US	20000

/*
 * Panel power timing, AppleDPDisplayPowerController's defaults (no ADT
 * override on J71t): the supply stays off at least 125 ms, hot-plug detect
 * is expected 67 ms after it comes on, and the backlight waits 193 ms.
 */
#define ADBE_PANEL_OFF_MIN_MS	125
#define ADBE_PANEL_HPD_MS	67
#define ADBE_PANEL_BL_MS	193
#define ADBE_PANEL_HPD_WAIT_US	(500 * USEC_PER_MSEC)
#define ADBE_PANEL_AUX_WAIT_US	(500 * USEC_PER_MSEC)
/* Some panels (iPad 6) need several power cycles to wake, as on iPadOS. */
#define ADBE_PANEL_TRIES	10
/* Fast training: each pattern for at least 500 us. */
#define ADBE_TPS_US		1000
/* DPCD 0x100..0x10a: the link the boot loader trained, replayed on wake. */
#define ADBE_LINK_CFG_LEN	(DP_EDP_CONFIGURATION_SET - DP_LINK_BW_SET + 1)

#define ADBE_ALIGN		64	/* plane base and stride */
#define ADBE_MIN_SIZE		32	/* panel width and height */
#define ADBE_MAX_SIZE		4096
#define ADBE_ADDR_TAG		(ADBE_ALIGN - 1)	/* low bits of base/stride */
#define ADBE_BUS_LIMIT		BIT_ULL(32)
#define ADBE_KICK_WAIT_US	(20 * USEC_PER_MSEC)	/* iOS allows 1 s */
#define ADBE_PARK_WAIT_US	(100 * USEC_PER_MSEC)
/* Translated scanout: buffers held for the pipe, and when they are released. */
#define ADBE_HOLD_MAX		8
#define ADBE_HOLD_FRAMES	1	/* boundaries after a newer entry is seen live */
#define ADBE_HOLD_POLL_MS	8
#define ADBE_FRAME_MS		17	/* one 60 Hz frame, rounded up */
/* Smallest IOVA window left below the boot framebuffer for allocations. */
#define ADBE_DART_MIN_WINDOW	SZ_256M
#define ADBE_VERIFY_PAGE	SZ_16K
#define ADBE_VERIFY_IOVA_START	SZ_16M

/*
 * Requested translated scanout: -1 follows the device tree (the scanout
 * child's apple,dart-scanout-default), 0 forces bypass, 1 forces it on.
 * Reading the parameter reports whether translated scanout is active.
 */
static int dart_scanout_req = -1;
static bool dart_scanout;

static int adbe_dart_scanout_set(const char *val, const struct kernel_param *kp)
{
	bool on = true;
	int ret = val ? kstrtobool(val, &on) : 0;

	if (!ret)
		dart_scanout_req = on;
	return ret;
}

static int adbe_dart_scanout_get(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%c\n", dart_scanout ? 'Y' : 'N');
}

static const struct kernel_param_ops adbe_dart_scanout_ops = {
	.flags = KERNEL_PARAM_OPS_FL_NOARG,
	.set = adbe_dart_scanout_set,
	.get = adbe_dart_scanout_get,
};
module_param_cb(dart_scanout, &adbe_dart_scanout_ops, NULL, 0444);
/* A bare "apple_adbe_drm.dart_scanout" means on, as with the old bool. */
MODULE_PARM_DESC(dart_scanout,
		 "Scan out through the display DART so any dma-buf can be shown (default: device tree; reads Y when active)");

/* The visible CRC pattern check, for bring-up of a new SoC or board. */
static bool dart_scanout_verify;
module_param(dart_scanout_verify, bool, 0444);
MODULE_PARM_DESC(dart_scanout_verify,
		 "Prove translated scanout with a full-screen test pattern at probe (default: off; the check is invisible)");

#define ADBE_FLIP_VBLANKS	3	/* complete on VBI if bit 10 never comes */
#define ADBE_FLIP_TIMEOUT_MS	100	/* complete anyway without an interrupt */
#define ADBE_INTEN_VBLANK	(ADP_ST_VBI | ADP_ST_APPLIED)

/*
 * Physical size of the known panels of a SoC, matched by the boot
 * framebuffer. Any other panel is adopted with its size unknown.
 */
struct adbe_panel {
	u16 width, height;	/* pixels */
	u16 width_mm, height_mm;
};

static const struct adbe_panel adbe_panels_s8000[] = {
	{ 640, 1136, 50, 89 },		/* 4-inch iPhone SE, 326 ppi */
	{ 750, 1334, 58, 104 },		/* 4.7-inch iPhone 6s and 7, 326 ppi */
	{ 1080, 1920, 68, 122 },	/* 5.5-inch iPhone 6s Plus and 7 Plus, 401 ppi */
	{ 1536, 2048, 148, 197 },	/* 9.7-inch iPad 5 and iPad 6 */
	{ 1620, 2160, 155, 207 },	/* 10.2-inch iPad 7 */
	{ }
};

static const struct adbe_panel adbe_panels_s8001[] = {
	{ 1536, 2048, 148, 197 },	/* 9.7-inch iPad Pro (J127/J128) */
	{ 2732, 2048, 263, 197 },	/* 12.9-inch iPad Pro (J98a/J99a) */
	{ }
};

/* The iPad mini 4 has the 9.7-inch iPad's resolution on a 7.9-inch panel. */
static const struct adbe_panel adbe_panels_t7000[] = {
	{ 640, 1136, 50, 89 },		/* 4-inch iPod touch 6, 326 ppi */
	{ 750, 1334, 58, 104 },		/* 4.7-inch iPhone 6, 326 ppi */
	{ 1080, 1920, 68, 122 },	/* 5.5-inch iPhone 6 Plus, 401 ppi */
	{ 1536, 2048, 120, 160 },	/* 7.9-inch iPad mini 4, 326 ppi */
	{ }
};

/* What differs between the SoCs whose pipe this driver adopts. */
struct adbe_hw {
	/* SPDS version at ADP_SPDS that iOS requires; 0: iOS never reads it */
	u16 spds_version;
	/*
	 * The panel link iBoot left running, unless the pipe has a "dp"
	 * window: then the link is eDP.
	 */
	int connector_type;
	/* Its known panels, ending with an empty entry */
	const struct adbe_panel *panels;
	/* Layer 1 is offered as an overlay plane */
	bool overlay;
};

/* A9 and A10: iOS's AppleH8ADBE0 panics unless ADP_SPDS reads 0x13. */
static const struct adbe_hw adbe_hw_s8000 = {
	.spds_version = ADP_SPDS_VERSION,
	.connector_type = DRM_MODE_CONNECTOR_eDP,
	.panels = adbe_panels_s8000,
};

/*
 * A9X (S8001): same ADP control, parameter FIFO, layer and Analogix eDP
 * transmitter registers as A9/A10, with ADP_SPDS reading 0x0e on silicon.
 */
static const struct adbe_hw adbe_hw_s8001 = {
	.spds_version = 0x0e,
	.connector_type = DRM_MODE_CONNECTOR_eDP,
	.panels = adbe_panels_s8001,
};

/* A10: the A9's, and layer 1 as an overlay plane */
static const struct adbe_hw adbe_hw_t8010 = {
	.spds_version = ADP_SPDS_VERSION,
	.connector_type = DRM_MODE_CONNECTOR_eDP,
	.panels = adbe_panels_s8000,
	.overlay = true,
};

/*
 * A8 (T7000): iOS 12's AppleH7ADBE0 has the same ADP control, parameter
 * FIFO, layer and blend CRC registers, builds the same format words and
 * masks the same errors at start, but has no SPDS check: it reads the
 * display_spdsversion_mismatch_is_panic boot argument and never ADP_SPDS.
 * Neither does this driver there. The iPod touch 6 and the iPhone 6 drive
 * a MIPI DSI panel; the iPad mini 4 drives eDP, and its pipe has the
 * DisplayPort transmitter's "dp" window.
 */
static const struct adbe_hw adbe_hw_t7000 = {
	.spds_version = 0,
	.connector_type = DRM_MODE_CONNECTOR_DSI,
	.panels = adbe_panels_t7000,
};

struct adbe {
	struct drm_device drm;
	const struct adbe_hw *hw;
	struct drm_plane plane;
	struct drm_plane overlay;	/* layer 1, if hw->overlay */
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
	void __iomem *regs;
	void __iomem *boot_va;
	struct resource boot;
	u64 bus_offset;
	/* The panel mode iBoot left running, and its boot framebuffer. */
	struct drm_display_mode mode;
	u32 pitch;
	size_t fb_size;
	u32 boot_base;
	u32 boot_stride;
	/*
	 * Set when the boot layer is not one-plane XRGB8888 (the iPhone 7's).
	 * The pipe keeps what a packet leaves out, so then every packet carries
	 * the layer's format word and both planes.
	 */
	bool full_layer;
	u32 boot_format;
	u32 boot_base1;
	u32 boot_stride1;
	u32 saved_inten;
	bool vbl_enabled;

	/* Staged by the plane update, pushed by the CRTC flush. */
	u32 next_base;
	u32 next_stride;
	u32 next_format;
	bool next_dirty;
	/* Commit tail only: the layer the last packet put on screen. */
	u32 cur_base;
	u32 cur_stride;
	u32 cur_format;
	bool boot_black;

	/*
	 * The overlay: staged by its plane update, sent with every packet
	 * while it is on. Commit tail only.
	 */
	bool ov_on;			/* staged: layer 1 shown */
	bool ov_dirty;
	bool ov_premult;		/* staged blend: premultiplied */
	unsigned int ov_count;
	u32 ov_words[ADBE_OV_WORDS];	/* layer 1's registers, as packet entries */
	u8 ov_coef[2];			/* staged taps per axis: luma | chroma << 4 */
	bool ov_hw_on;			/* the last packet's layer 1 */
	u8 coef_sent[2];		/* taps in the pipe, ADBE_COEF_NONE: unknown */
	u32 boot_valid;			/* iBoot's ADP_VALID */
	u32 qos;			/* both layers' L_QOS, from layer 0's */
	u32 pkt[ADP_PKT_MAX_WORDS];

	/* Protected by drm.event_lock. */
	struct drm_pending_vblank_event *event;
	unsigned int event_vbls;
	bool event_applied;
	u64 kick_seq;
	struct timer_list flip_timer;

	/* Translated scanout only (dart_scanout); scanout is NULL otherwise. */
	struct device_node *scanout_np;
	struct platform_device *scanout;
	struct platform_device *dart;
	void __iomem *dart_regs[DART_WINDOWS];
	struct iommu_domain *domain;
	u32 boot_iova_len;
	/*
	 * Framebuffers handed to the pipe, oldest first. One is released only
	 * after the pipe has shown a newer one and ADBE_HOLD_FRAMES frame
	 * boundaries have passed, so no buffer is unmapped while it is still
	 * fetched.
	 */
	spinlock_t hold_lock;
	struct {
		struct drm_framebuffer *fb;
		u32 base;
		bool seen;	/* live base has shown this entry */
		u16 seen_frame;	/* ADP_FRAME when it was first seen */
	} hold[ADBE_HOLD_MAX];
	unsigned int nhold;
	struct delayed_work hold_work;

	/*
	 * Panel power over system sleep. The supply and the backlight are
	 * looked up before the first sleep, not at probe, so that probe does
	 * not wait for the PMU or the backlight.
	 */
	void __iomem *dp;

	/* A10 colour, if iBoot left it calibrated */
	void __iomem *prc;		/* NULL: no GAMMA_LUT */
	u16 prc_base[3][PRC_LUT_SIZE];	/* iBoot's (factory) curve */
	bool has_cm;			/* iBoot's matrix is set: CTM */
	s16 cm_cal[9];			/* that matrix, the panel's calibration */
	u32 cm_words[9];		/* what the next packet carries */

	/* The iPhones' DSI panel sleep control (apple,panel), found on first use */
	struct device_node *dsi_panel_node;
	struct drm_panel *dsi_panel;
	struct drm_dp_aux aux;
	struct notifier_block pm_nb;
	struct gpio_desc *lcd_ldo;
	struct backlight_device *backlight;
	struct device_link *ldo_link, *bl_link;
	bool panel_ready;	/* supply and ordering in place */
	bool panel_off;		/* the supply is off for this sleep */
	bool fetch_off;		/* layer 0 disabled for this sleep */
	bool panel_lost;	/* a wake did not bring the panel back */
	bool bl_held;		/* backlight held off after a failed wake */
	ktime_t panel_off_at;
	u8 dpcd_caps[DP_RECEIVER_CAP_SIZE];
	u8 link_cfg[ADBE_LINK_CFG_LEN];
	struct mutex panel_lock;
	struct delayed_work panel_work;
	unsigned int panel_attach_tries;
};

static struct adbe *to_adbe(struct drm_device *drm)
{
	return container_of(drm, struct adbe, drm);
}

/* The fixed mode of the panel iBoot left running, at its boot size. */
static void adbe_init_mode(struct adbe *adbe, u32 width, u32 height)
{
	const struct drm_display_mode mode = {
		DRM_MODE_INIT(60, width, height, 0, 0),
	};
	const struct adbe_panel *panel;

	adbe->mode = mode;
	for (panel = adbe->hw->panels; panel->width; panel++) {
		if (panel->width == width && panel->height == height) {
			adbe->mode.width_mm = panel->width_mm;
			adbe->mode.height_mm = panel->height_mm;
			break;
		}
	}
}

static u32 adbe_tag_word(u32 value, u32 tag)
{
	return (value & ~ADBE_ADDR_TAG) | (tag & ADBE_ADDR_TAG);
}

/* Bus address of [cpu, cpu + len); false if not reachable or misaligned. */
static bool adbe_cpu_to_bus(struct adbe *adbe, u64 cpu, u64 len, u32 *bus)
{
	u64 offset = adbe->bus_offset;

	if (!len || cpu < offset || (cpu & ADBE_ADDR_TAG) ||
	    cpu - offset >= ADBE_BUS_LIMIT ||
	    len > ADBE_BUS_LIMIT - (cpu - offset))
		return false;
	*bus = cpu - offset;
	return true;
}

/*
 * readCurrentParamFIFOState() in iOS: ready when no packet is in flight
 * and ParmSt is not 2; ParmSt above 5 is undefined.
 */
static int adbe_fifo_state(struct adbe *adbe)
{
	u32 state = FIELD_GET(ADP_PARMST_STATE, readl(adbe->regs + ADP_PARMST));

	if (readl(adbe->regs + ADP_FIFO_PTR) & ADP_FIFO_PTR_BUSY)
		return 0;
	if (state > 5)
		return -EIO;
	return state != 2;
}

static int adbe_fifo_wait_ready(struct adbe *adbe)
{
	int state, ret;

	ret = read_poll_timeout(adbe_fifo_state, state, state, 1000,
				ADBE_KICK_WAIT_US, false, adbe);
	if (ret)
		return ret;
	return state < 0 ? state : 0;
}

/* Caller holds event_lock; the port has no per-word handshake. */
static void adbe_pkt_push(struct adbe *adbe, const u32 *words,
			  unsigned int count)
{
	u16 token = readl(adbe->regs + ADP_FRAME) + 1;
	unsigned int i;

	writel(ADP_PKT_PREAMBLE | ADP_PKT_ARMED |
	       FIELD_PREP(ADP_PKT_COUNT, count) |
	       FIELD_PREP(ADP_PKT_TOKEN, token), adbe->regs + ADP_PKT);
	for (i = 0; i < count; i++)
		writel(words[i], adbe->regs + ADP_PKT);
}

/* Consecutive registers from @reg */
static unsigned int adbe_pkt_add_n(u32 *words, unsigned int count, u32 reg,
				   const u32 *values, unsigned int n)
{
	unsigned int i;

	words[count++] = ADP_PKT_ENTRY | FIELD_PREP(ADP_PKT_COUNT, n) |
			 FIELD_PREP(ADP_PKT_REG, reg);
	for (i = 0; i < n; i++)
		words[count++] = values[i];
	return count;
}

static unsigned int adbe_pkt_add(u32 *words, unsigned int count, u32 reg,
				 u32 value)
{
	words[count++] = ADP_PKT_ENTRY | FIELD_PREP(ADP_PKT_COUNT, 1) |
			 FIELD_PREP(ADP_PKT_REG, reg);
	words[count++] = value;
	return count;
}

#include "adbe_scaler.h"

/*
 * YCbCr to RGB, s3.12, rows R, G, B and columns Y, Cb, Cr, on 10-bit samples
 * after the pre-offsets (-64 on limited-range luma, -512 on chroma):
 *   R = ys Y + 2 (1 - kr) cs Cr
 *   G = ys Y - 2 kb (1 - kb) / kg cs Cb - 2 kr (1 - kr) / kg cs Cr
 *   B = ys Y + 2 (1 - kb) cs Cb
 * with ys = 255/219 and cs = 255/224 for limited range, 1 for full range.
 * Indexed [BT.709][full range].
 */
static const u16 adbe_csc[2][2][9] = {
	{
		{ 0x12a1, 0x0000, 0x1989, 0x12a1, 0xf9bb, 0xf2fe, 0x12a1, 0x2047, 0x0000 },
		{ 0x1000, 0x0000, 0x166f, 0x1000, 0xfa7e, 0xf493, 0x1000, 0x1c5a, 0x0000 },
	},
	{
		{ 0x12a1, 0x0000, 0x1caf, 0x12a1, 0xfc97, 0xf779, 0x12a1, 0x21cc, 0x0000 },
		{ 0x1000, 0x0000, 0x1932, 0x1000, 0xfd01, 0xf883, 0x1000, 0x1db1, 0x0000 },
	},
};

/* The overlay's source rectangle in each plane and its destination, in pixels */
struct adbe_rect {
	u32 x[2], y[2], w[2], h[2];
	u32 dx, dy, dw, dh;
};

static void adbe_layer_rect(const struct drm_plane_state *ps, struct adbe_rect *r)
{
	bool yuv = ps->fb->format->is_yuv;
	u32 x = ps->src.x1 >> 16, y = ps->src.y1 >> 16;
	u32 w = (ps->src.x2 >> 16) - x, h = (ps->src.y2 >> 16) - y;
	unsigned int p;

	if (yuv) {		/* 4:2:0: whole chroma samples */
		x &= ~1;
		y &= ~1;
		w &= ~1;
		h &= ~1;
	}
	for (p = 0; p < 2; p++) {
		unsigned int sub = yuv && p ? 2 : 1;

		r->x[p] = x / sub;
		r->y[p] = y / sub;
		r->w[p] = w / sub;
		r->h[p] = h / sub;
	}
	r->dx = ps->dst.x1;
	r->dy = ps->dst.y1;
	r->dw = drm_rect_width(&ps->dst);
	r->dh = drm_rect_height(&ps->dst);
}

static dma_addr_t adbe_fb_addr(struct drm_framebuffer *fb, unsigned int p)
{
	return drm_fb_dma_get_gem_obj(fb, p)->dma_addr + fb->offsets[p];
}

/* The taps for @src -> @dst pixels along an axis, by bands of dst/src */
static unsigned int adbe_coef_table(u32 src, u32 dst)
{
	static const u32 band[] = { 0x70000, 0x6f4de, 0x60000, 0x50000, 0x40000, 0x30000 };
	u32 r = div_u64(1ULL << 38, div_u64((u64)src << 19, dst));	/* u13.19 */
	unsigned int i;

	if (r > 0x80000)
		return 0;	/* upscaling */
	if (r == 0x80000)
		return 1;	/* 1:1 */
	for (i = 0; i < ARRAY_SIZE(band); i++)
		if (r >= band[i])
			return i + 2;
	return 8;
}

/*
 * Layer 1's whole state as packet entries, for every packet while it is on:
 * the pipe keeps whatever a packet does not overwrite. The taps go in only
 * when their selection changes (adbe_overlay_add()).
 */
static void adbe_overlay_stage(struct adbe *adbe, const struct drm_plane_state *ps)
{
	struct drm_framebuffer *fb = ps->fb;
	bool yuv = fb->format->is_yuv, scaled;
	u32 L = ADP_LAYER(1), v[15], pipe, bus = 0;
	u32 *w = adbe->ov_words;
	struct adbe_rect r;
	unsigned int n = 0, p;

	adbe_layer_rect(ps, &r);
	scaled = r.w[0] != r.dw || r.h[0] != r.dh;
	if (!yuv)
		pipe = scaled ? PIPE_CTL_SCALE : PIPE_CTL_BYPASS;
	else if (!scaled && r.w[1] >= ADBE_MIN_SIZE && r.h[1] >= ADBE_MIN_SIZE)
		pipe = PIPE_CTL_YUV_1TO1;
	else
		pipe = PIPE_CTL_SCALE;
	n = adbe_pkt_add(w, n, L + L_PIPE_CTL, pipe);

	v[0] = yuv ? ADP_FORMAT_NV12 : ADP_FORMAT_XRGB8888;
	for (p = 0; p < 2; p++) {	/* one plane: the second like the first */
		unsigned int fp = min(p, fb->format->num_planes - 1U);

		/* Checked in atomic_check. */
		adbe_cpu_to_bus(adbe, adbe_fb_addr(fb, fp), ADBE_ALIGN, &bus);
		v[1 + p] = bus;
		v[3 + p] = fb->pitches[fp];
	}
	n = adbe_pkt_add_n(w, n, L + L_FORMAT, v, 5);

	/* Fetch: the source rectangles, then the destination */
	for (p = 0; p < 2; p++) {
		v[p] = r.x[p] << 16 | r.y[p];
		v[2 + p] = r.w[p] << 16 | r.h[p];
	}
	n = adbe_pkt_add_n(w, n, L + L_SRC_ORIGIN, v, 4);
	v[0] = r.dx << 16 | r.dy;
	v[1] = r.dw << 16 | r.dh;
	n = adbe_pkt_add_n(w, n, L + L_DST_ORIGIN, v, 2);
	if (!yuv) {
		n = adbe_pkt_add(w, n, L + L_REGION0_ORIGIN, r.x[0] << 16 | r.y[0]);
		n = adbe_pkt_add(w, n, L + L_REGION0_SIZE, r.w[0] << 16 | r.h[0]);
	}
	n = adbe_pkt_add(w, n, L + L_REGION_CTL, yuv ? REGION_CTL_NONE : REGION_CTL_0);

	/* Scaler: start positions, steps and inverse steps per plane */
	for (p = 0; p < 2; p++) {
		u32 hstep = div_u64((u64)r.w[p] << 20, r.dw);

		v[p] = r.x[p] << 16;
		v[2 + p] = hstep;
		v[4 + p] = r.y[p] << 16;
		v[6 + p] = div_u64((u64)r.h[p] << 20, r.dh);
		v[8 + p] = div_u64(1ULL << 40, hstep);
	}
	n = adbe_pkt_add_n(w, n, L + L_SCALE_POS_X, v, 8);
	n = adbe_pkt_add_n(w, n, L + L_SCALE_INV_X, &v[8], 2);
	if (pipe == PIPE_CTL_BYPASS) {
		adbe->ov_coef[0] = ADBE_COEF_NONE;
		adbe->ov_coef[1] = ADBE_COEF_NONE;
	} else {
		adbe->ov_coef[0] = adbe_coef_table(r.w[0], r.dw) |
				   adbe_coef_table(r.w[1], r.dw) << 4;
		adbe->ov_coef[1] = adbe_coef_table(r.h[0], r.dh) |
				   adbe_coef_table(r.h[1], r.dh) << 4;
	}

	/* Colour: YCbCr to RGB; the layer's own colour manager is bypassed */
	if (yuv) {
		bool full = ps->color_range == DRM_COLOR_YCBCR_FULL_RANGE;
		const u16 *m = adbe_csc[ps->color_encoding == DRM_COLOR_YCBCR_BT709][full];
		unsigned int i;

		v[0] = CSC_OFFSET(full ? 0 : -64);
		v[1] = CSC_OFFSET(-512);
		v[2] = CSC_OFFSET(-512);
		for (i = 0; i < 9; i++)
			v[3 + i] = CSC_COEF(m[i]);
		v[12] = CSC_OFFSET(0);
		v[13] = CSC_OFFSET(0);
		v[14] = CSC_OFFSET(0);
		n = adbe_pkt_add_n(w, n, L + L_CSC, v, 15);
	}
	n = adbe_pkt_add(w, n, L + L_CSC_CTL, yuv ? CSC_CTL_ON : CSC_CTL_BYPASS);
	n = adbe_pkt_add(w, n, L + L_CM_CTL, CM_CTL_BYPASS);

	adbe->ov_count = n;
	adbe->ov_premult = !yuv && ps->pixel_blend_mode != DRM_MODE_BLEND_COVERAGE;
}

/*
 * Layer 1 and the blender, after layer 0's entries. With the overlay on,
 * layer 0 blends premultiplied over the black background and layer 1 over
 * that; with it off, layer 0 is again shown alone, as iBoot leaves it.
 * @sent: the taps in the pipe once this packet is applied.
 */
static unsigned int adbe_overlay_add(struct adbe *adbe, u32 *words,
				     unsigned int count, u8 sent[2])
{
	u32 blend[2], qos[2] = { adbe->qos, adbe->qos };
	unsigned int axis, t, ph;

	sent[0] = adbe->coef_sent[0];
	sent[1] = adbe->coef_sent[1];
	if (!adbe->ov_on) {
		if (!adbe->ov_hw_on)
			return count;
		count = adbe_pkt_add(words, count, ADP_VALID, adbe->boot_valid);
		count = adbe_pkt_add(words, count, ADP_BLEND_BYPASS, 1);
		blend[0] = BLEND_ALPHA | 0;
		blend[1] = BLEND_OFF | 1;
		return adbe_pkt_add_n(words, count, ADP_BLEND(0), blend, 2);
	}

	memcpy(words + count, adbe->ov_words, adbe->ov_count * sizeof(u32));
	count += adbe->ov_count;
	for (axis = 0; axis < 2; axis++) {
		u8 sel = adbe->ov_coef[axis];

		if (sel == ADBE_COEF_NONE || sel == sent[axis])
			continue;
		words[count++] = ADP_PKT_ENTRY |
				 FIELD_PREP(ADP_PKT_COUNT, ADBE_COEF_WORDS) |
				 FIELD_PREP(ADP_PKT_REG, ADP_LAYER(1) + L_COEF(axis));
		/* A word per tap and phase: luma (or RGB) low, chroma high */
		for (t = 0; t < 9; t++)
			for (ph = 0; ph < 32; ph++)
				words[count++] =
					(u16)adbe_scaler_coef[sel >> 4][t][ph] << 16 |
					(u16)adbe_scaler_coef[sel & 0xf][t][ph];
		sent[axis] = sel;
	}
	count = adbe_pkt_add(words, count, ADP_BACKGROUND, ADP_BACKGROUND_BLACK);
	count = adbe_pkt_add(words, count, ADP_VALID,
			     adbe->boot_valid | ADP_LAYER_EN(1));
	count = adbe_pkt_add(words, count, ADP_BLEND_BYPASS, 0);
	blend[0] = BLEND_PREMULT | 0;
	blend[1] = (adbe->ov_premult ? BLEND_PREMULT : BLEND_ALPHA) | 1;
	count = adbe_pkt_add_n(words, count, ADP_BLEND(0), blend, 2);
	count = adbe_pkt_add_n(words, count, ADP_LAYER(0) + L_QOS, qos, 2);
	return adbe_pkt_add_n(words, count, ADP_LAYER(1) + L_QOS, qos, 2);
}

static void adbe_send_event(struct adbe *adbe,
			    struct drm_pending_vblank_event *event)
{
	unsigned long flags;

	if (!event)
		return;
	spin_lock_irqsave(&adbe->drm.event_lock, flags);
	drm_crtc_send_vblank_event(&adbe->crtc, event);
	spin_unlock_irqrestore(&adbe->drm.event_lock, flags);
	drm_crtc_vblank_put(&adbe->crtc);
}

static irqreturn_t adbe_irq(int irq, void *data)
{
	struct adbe *adbe = data;
	struct drm_pending_vblank_event *done = NULL;
	u32 status;

	/*
	 * Read and acknowledge under event_lock, so that a flip armed by
	 * adbe_kick() never completes on a status read from before its push.
	 */
	spin_lock(&adbe->drm.event_lock);
	status = readl(adbe->regs + ADP_STATUS);
	if (!status) {
		spin_unlock(&adbe->drm.event_lock);
		return IRQ_NONE;
	}
	writel(status, adbe->regs + ADP_STATUS);
	if (adbe->event) {
		if (status & ADP_ST_DONE)
			adbe->event_applied = true;
		/*
		 * Complete once the boundary's vblank has been counted (VBI in
		 * this read, or already handled), so the event carries that
		 * frame's sequence and timestamp even if bit 10 arrives just
		 * before VBI.
		 */
		if (adbe->event_applied &&
		    ((status & ADP_ST_VBI) ||
		     drm_crtc_vblank_count(&adbe->crtc) != adbe->kick_seq)) {
			done = adbe->event;
			adbe->event = NULL;
		} else if (!adbe->event_applied && (status & ADP_ST_VBI) &&
			   ++adbe->event_vbls >= ADBE_FLIP_VBLANKS) {
			done = adbe->event;
			adbe->event = NULL;
		}
	}
	spin_unlock(&adbe->drm.event_lock);

	if (status & ADP_ST_ERRORS)
		dev_warn_ratelimited(adbe->drm.dev, "pipe error bits %#x\n",
				     status & ADP_ST_ERRORS);
	/* VBI is sticky: only count it while vblank is enabled. */
	if ((status & ADP_ST_VBI) && READ_ONCE(adbe->vbl_enabled))
		drm_crtc_handle_vblank(&adbe->crtc);
	adbe_send_event(adbe, done);

	return IRQ_HANDLED;
}

/* Safety net: never leave a flip pending if no interrupt completes it. */
static void adbe_flip_timeout(struct timer_list *t)
{
	struct adbe *adbe = timer_container_of(adbe, t, flip_timer);
	struct drm_pending_vblank_event *done;
	unsigned long flags;

	spin_lock_irqsave(&adbe->drm.event_lock, flags);
	done = adbe->event;
	adbe->event = NULL;
	spin_unlock_irqrestore(&adbe->drm.event_lock, flags);
	if (!done)
		return;

	dev_warn_ratelimited(adbe->drm.dev, "flip not acknowledged in %u ms\n",
			     ADBE_FLIP_TIMEOUT_MS);
	adbe_send_event(adbe, done);
}

/*
 * Push one plane update: base and, if it changed, stride. Sleeps for at most
 * ADBE_KICK_WAIT_US on the FIFO; a busy FIFO skips the update. If @event is
 * given and vblank is available, it completes when the pipe applies the
 * packet and *@event is cleared.
 */
static int adbe_kick(struct adbe *adbe, u32 format, u32 base, u32 stride,
		     struct drm_pending_vblank_event **event)
{
	u32 *words = adbe->pkt;
	unsigned int count = 0;
	unsigned long flags;
	bool armed = false;
	u8 sent[2];
	u32 status;
	int ret;

	if (adbe->full_layer) {
		/* Format, both bases, both strides. One plane: the second like the first. */
		u32 layer[5] = { format, base, base, stride, stride };

		/*
		 * The CRC test redirects only the first plane. Keep reading
		 * the low bits of a split image at their original address.
		 */
		if (format == adbe->boot_format &&
		    (base == adbe->boot_base || format == ADP_FORMAT_SPLIT_10BIT)) {
			layer[2] = adbe->boot_base1;
			layer[4] = adbe->boot_stride1;
		}
		count = adbe_pkt_add_n(words, count, ADP_FORMAT, layer, ARRAY_SIZE(layer));
	} else {
		if (readl(adbe->regs + ADP_STRIDE) != stride)
			count = adbe_pkt_add(words, count, ADP_STRIDE, stride);
		count = adbe_pkt_add(words, count, ADP_BASE, base);
	}

	if (adbe->has_cm) {
		count = adbe_pkt_add(words, count, ADP_CM_CTRL, 0);
		count = adbe_pkt_add_n(words, count, ADP_CM_MATRIX, adbe->cm_words,
				       ARRAY_SIZE(adbe->cm_words));
	}
	if (adbe->hw->overlay)
		count = adbe_overlay_add(adbe, words, count, sent);

	ret = adbe_fifo_wait_ready(adbe);
	if (ret) {
		dev_warn_ratelimited(adbe->drm.dev,
				     "parameter FIFO busy, update skipped\n");
		return ret;
	}

	if (event && *event && !drm_crtc_vblank_get(&adbe->crtc))
		armed = true;

	spin_lock_irqsave(&adbe->drm.event_lock, flags);
	/* A completion latched before this push belongs to an earlier packet. */
	status = readl(adbe->regs + ADP_STATUS) & ADP_ST_DONE;
	if (status)
		writel(status, adbe->regs + ADP_STATUS);
	adbe_pkt_push(adbe, words, count);
	if (armed) {
		adbe->event = *event;
		adbe->event_vbls = 0;
		adbe->event_applied = false;
		adbe->kick_seq = drm_crtc_vblank_count(&adbe->crtc);
		*event = NULL;
	}
	spin_unlock_irqrestore(&adbe->drm.event_lock, flags);
	if (armed)
		mod_timer(&adbe->flip_timer,
			  jiffies + msecs_to_jiffies(ADBE_FLIP_TIMEOUT_MS));

	adbe->cur_base = base;
	adbe->cur_stride = stride;
	adbe->cur_format = format;
	if (adbe->hw->overlay) {
		adbe->ov_hw_on = adbe->ov_on;
		memcpy(adbe->coef_sent, sent, sizeof(sent));
	}
	return 0;
}

/*
 * Scan out the boot framebuffer, cleared to black once a client frame has
 * been shown. If the packet is not
 * applied in time, store the base directly and push an empty packet, as the
 * H7 pipe driver does.
 */
static void adbe_park_pipe(struct adbe *adbe)
{
	unsigned long flags;
	u32 base;

	/* The boot framebuffer is shown alone. */
	adbe->ov_on = false;
	adbe->ov_dirty = false;

	/* Until a client frame replaces it, the boot picture stays as it is. */
	if (!adbe->boot_black && adbe->cur_base != adbe->boot_base) {
		memset_io(adbe->boot_va, 0, adbe->fb_size);
		wmb();	/* publish the write-combined stores before the flip */
		adbe->boot_black = true;
	}
	if (adbe->cur_base == adbe->boot_base && !adbe->ov_hw_on &&
	    readl(adbe->regs + ADP_BASE) == adbe->boot_base)
		return;

	if (!adbe_kick(adbe, adbe->boot_format, adbe->boot_base, adbe->boot_stride, NULL) &&
	    !readl_poll_timeout(adbe->regs + ADP_BASE, base,
				base == adbe->boot_base, 1000,
				ADBE_PARK_WAIT_US))
		return;

	dev_warn(adbe->drm.dev, "park packet not applied, storing the boot base\n");
	if (adbe->full_layer) {
		writel(adbe->boot_format, adbe->regs + ADP_FORMAT);
		writel(adbe->boot_base1, adbe->regs + ADP_BASE + 4);
		writel(adbe->boot_stride1, adbe->regs + ADP_STRIDE + 4);
	}
	writel(adbe->boot_stride, adbe->regs + ADP_STRIDE);
	writel(adbe->boot_base, adbe->regs + ADP_BASE);
	if (adbe->ov_hw_on) {
		writel(1, adbe->regs + ADP_BLEND_BYPASS);
		writel(adbe->boot_valid, adbe->regs + ADP_VALID);
		adbe->ov_hw_on = false;
	}
	if (!adbe_fifo_wait_ready(adbe)) {
		spin_lock_irqsave(&adbe->drm.event_lock, flags);
		adbe_pkt_push(adbe, NULL, 0);
		spin_unlock_irqrestore(&adbe->drm.event_lock, flags);
	}
	adbe->cur_base = adbe->boot_base;
	adbe->cur_stride = adbe->boot_stride;
	adbe->cur_format = adbe->boot_format;
}

/*
 * Translated scanout: drop the held framebuffers that the pipe can no
 * longer read. The parameter FIFO applies packets in order, one at a frame
 * boundary, and a new packet is only pushed once the previous one is out of
 * the FIFO. Once the live base has shown an entry and ADBE_HOLD_FRAMES
 * further boundaries have passed, every older entry is therefore finished,
 * including ones whose update was skipped. A park is recorded as an entry
 * without a framebuffer, so it orders against later updates like any
 * buffer. A base that matches nothing releases nothing. @all drops every
 * entry; callers use it only once the DART is back in bypass.
 */
static void adbe_hold_release(struct adbe *adbe, bool all)
{
	struct drm_framebuffer *drop[ADBE_HOLD_MAX];
	unsigned int ndrop = 0, keep, i;
	unsigned long flags;
	u16 frame;
	u32 hw;

	hw = readl(adbe->regs + ADP_BASE) & ~ADBE_ADDR_TAG;
	frame = readl(adbe->regs + ADP_FRAME);

	spin_lock_irqsave(&adbe->hold_lock, flags);
	if (all) {
		ndrop = adbe->nhold;
	} else {
		/* The newest entry with the live base is the one on screen. */
		for (i = adbe->nhold; i-- > 0;) {
			if (adbe->hold[i].base == hw) {
				if (!adbe->hold[i].seen) {
					adbe->hold[i].seen = true;
					adbe->hold[i].seen_frame = frame;
				}
				break;
			}
		}
		/* Everything older than the newest entry seen long enough. */
		for (i = adbe->nhold; i-- > 0;) {
			if (adbe->hold[i].seen &&
			    (u16)(frame - adbe->hold[i].seen_frame) >=
			    ADBE_HOLD_FRAMES) {
				ndrop = i;
				break;
			}
		}
	}
	keep = adbe->nhold - ndrop;
	for (i = 0; i < ndrop; i++)
		drop[i] = adbe->hold[i].fb;
	for (i = 0; i < keep; i++)
		adbe->hold[i] = adbe->hold[ndrop + i];
	adbe->nhold = keep;
	spin_unlock_irqrestore(&adbe->hold_lock, flags);

	for (i = 0; i < ndrop; i++)
		if (drop[i])
			drm_framebuffer_put(drop[i]);
}

static void adbe_hold_work(struct work_struct *work)
{
	struct adbe *adbe = container_of(to_delayed_work(work), struct adbe,
					 hold_work);

	adbe_hold_release(adbe, false);
	/* The newest entry is the one on screen: it stays until replaced. */
	if (READ_ONCE(adbe->nhold) > 1)
		queue_delayed_work(system_dfl_wq, &adbe->hold_work,
				   msecs_to_jiffies(ADBE_HOLD_POLL_MS));
}

/*
 * Hold @fb, at bus address @bus, until the pipe has moved past it. A NULL
 * @fb records a park on the boot framebuffer.
 */
static void adbe_hold_push(struct adbe *adbe, struct drm_framebuffer *fb,
			   u32 bus)
{
	struct drm_framebuffer *old = NULL;
	unsigned long flags;
	int tries;

	/* Full only if the pipe ignores updates; give it a few frames. */
	for (tries = 0; tries < 8 && READ_ONCE(adbe->nhold) == ADBE_HOLD_MAX;
	     tries++) {
		msleep(ADBE_HOLD_POLL_MS);
		adbe_hold_release(adbe, false);
	}

	if (fb)
		drm_framebuffer_get(fb);
	spin_lock_irqsave(&adbe->hold_lock, flags);
	if (!fb && adbe->nhold && !adbe->hold[adbe->nhold - 1].fb) {
		/* Already parked. */
		spin_unlock_irqrestore(&adbe->hold_lock, flags);
		return;
	}
	if (adbe->nhold == ADBE_HOLD_MAX) {
		old = adbe->hold[0].fb;
		memmove(&adbe->hold[0], &adbe->hold[1],
			sizeof(adbe->hold[0]) * (ADBE_HOLD_MAX - 1));
		adbe->nhold--;
	}
	adbe->hold[adbe->nhold].fb = fb;
	adbe->hold[adbe->nhold].base = bus;
	adbe->hold[adbe->nhold].seen = false;
	adbe->nhold++;
	spin_unlock_irqrestore(&adbe->hold_lock, flags);

	if (old) {
		dev_warn_ratelimited(adbe->drm.dev,
				     "pipe not following updates, releasing the oldest held buffer\n");
		drm_framebuffer_put(old);
	}
	mod_delayed_work(system_dfl_wq, &adbe->hold_work,
			 msecs_to_jiffies(ADBE_HOLD_POLL_MS));
}

static void adbe_park(struct adbe *adbe)
{
	adbe_park_pipe(adbe);
	if (adbe->scanout)
		adbe_hold_push(adbe, NULL, adbe->boot_base & ~ADBE_ADDR_TAG);
}

static int adbe_plane_atomic_check(struct drm_plane *plane,
				   struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct adbe *adbe = to_adbe(plane->dev);
	struct drm_crtc_state *crtc_state = NULL;
	struct drm_framebuffer *fb = new_state->fb;
	dma_addr_t addr;
	u32 bus;
	u64 len;
	int ret;

	if (new_state->crtc)
		crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);
	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  false, false);
	if (ret || !new_state->visible)
		return ret;

	if (fb->pitches[0] % ADBE_ALIGN || fb->pitches[0] < adbe->pitch ||
	    fb->pitches[0] > SZ_32K) {
		drm_dbg_kms(plane->dev, "pitch %u unsupported\n", fb->pitches[0]);
		return -EINVAL;
	}
	addr = drm_fb_dma_get_gem_addr(fb, new_state, 0);
	len = (u64)fb->pitches[0] * (adbe->mode.vdisplay - 1) + adbe->pitch;
	if (!adbe_cpu_to_bus(adbe, addr, len, &bus)) {
		drm_dbg_kms(plane->dev, "buffer %pad not reachable by the pipe\n",
			    &addr);
		return -EINVAL;
	}

	return 0;
}

static void adbe_plane_atomic_update(struct drm_plane *plane,
				     struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct adbe *adbe = to_adbe(plane->dev);
	struct drm_framebuffer *fb = new_state->fb;
	dma_addr_t addr;
	u32 bus;

	if (!new_state->visible)
		return;
	addr = drm_fb_dma_get_gem_addr(fb, new_state, 0);
	/* Checked in atomic_check. */
	if (!adbe_cpu_to_bus(adbe, addr, ADBE_ALIGN, &bus))
		return;
	/* Keep the tag bits iBoot left in the low bits of both words. */
	adbe->next_base = adbe_tag_word(bus, adbe->boot_base);
	adbe->next_stride = adbe_tag_word(fb->pitches[0], adbe->boot_stride);
	adbe->next_format = fb->format->format == DRM_FORMAT_XRGB2101010 ?
			    ADP_FORMAT_XRGB2101010 : ADP_FORMAT_XRGB8888;
	adbe->next_dirty = true;
	/* DRM drops its reference at flip completion, which may precede the
	 * boundary the pipe applies the base at; keep it mapped until then.
	 */
	if (adbe->scanout)
		adbe_hold_push(adbe, fb, bus);
}

static const struct drm_plane_helper_funcs adbe_plane_helper_funcs = {
	.atomic_check = adbe_plane_atomic_check,
	.atomic_update = adbe_plane_atomic_update,
};

static int adbe_overlay_atomic_check(struct drm_plane *plane,
				     struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct adbe *adbe = to_adbe(plane->dev);
	struct drm_crtc_state *crtc_state = NULL;
	struct drm_framebuffer *fb = new_state->fb;
	struct adbe_rect r;
	unsigned int p;
	u32 bus;
	int ret;

	if (new_state->crtc)
		crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);
	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
						  ADBE_SCALE_MIN, ADBE_SCALE_MAX,
						  true, true);
	if (ret || !new_state->visible)
		return ret;

	adbe_layer_rect(new_state, &r);
	if (r.w[0] < ADBE_MIN_SIZE || r.h[0] < ADBE_MIN_SIZE ||
	    r.w[0] > ADBE_MAX_SIZE || r.h[0] > ADBE_MAX_SIZE ||
	    4 * r.dw < r.w[0] || r.dw > 4 * r.w[0] ||
	    4 * r.dh < r.h[0] || r.dh > 4 * r.h[0]) {
		drm_dbg_kms(plane->dev, "cannot show %ux%u as %ux%u\n",
			    r.w[0], r.h[0], r.dw, r.dh);
		return -EINVAL;
	}
	/* 64-byte aligned planes and lines, inside the pipe's bus window */
	for (p = 0; p < fb->format->num_planes; p++) {
		dma_addr_t addr = adbe_fb_addr(fb, p);
		u64 len = (u64)fb->pitches[p] *
			  drm_format_info_plane_height(fb->format, fb->height, p);

		if (addr % ADBE_ALIGN || fb->pitches[p] % ADBE_ALIGN ||
		    fb->pitches[p] > SZ_32K ||
		    !adbe_cpu_to_bus(adbe, addr, len, &bus)) {
			drm_dbg_kms(plane->dev, "cannot scan out %pad, pitch %u\n",
				    &addr, fb->pitches[p]);
			return -EINVAL;
		}
	}

	return 0;
}

/* Staged here, sent by the CRTC flush with layer 0 */
static void adbe_overlay_atomic_update(struct drm_plane *plane,
				       struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct adbe *adbe = to_adbe(plane->dev);

	adbe->ov_on = new_state->visible && new_state->fb;
	adbe->ov_dirty = true;
	if (adbe->ov_on)
		adbe_overlay_stage(adbe, new_state);
}

static void adbe_overlay_atomic_disable(struct drm_plane *plane,
					struct drm_atomic_commit *state)
{
	struct adbe *adbe = to_adbe(plane->dev);

	adbe->ov_on = false;
	adbe->ov_dirty = true;
}

static const struct drm_plane_helper_funcs adbe_overlay_helper_funcs = {
	.atomic_check = adbe_overlay_atomic_check,
	.atomic_update = adbe_overlay_atomic_update,
	.atomic_disable = adbe_overlay_atomic_disable,
};

static const struct drm_plane_funcs adbe_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.atomic_create_state = drm_atomic_helper_plane_create_state,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static const u32 adbe_formats[] = {
	DRM_FORMAT_XRGB8888,
	/* Only with full_layer: the others never switch the layer's format. */
	DRM_FORMAT_XRGB2101010,
};

/* Blended, its alpha always counts: no XRGB */
static const u32 adbe_overlay_formats[] = {
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_NV12,
};

static const u64 adbe_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

/* @u (0xffff = 1.0) through the factory curve @base, linear between its points */
static u32 adbe_prc_eval(const u16 *base, u16 u)
{
	u64 x = div_u64((u64)u << 24, 0xffff);		/* position, 16.16, 0..256 */
	unsigned int i = x >> 16;
	s64 frac = x & 0xffff;

	if (i >= PRC_LUT_SIZE - 1)
		return base[PRC_LUT_SIZE - 1];
	return base[i] + (((s64)base[i + 1] - base[i]) * frac >> 16);
}

/*
 * The factory curve, after the user's GAMMA_LUT if there is one, so that a
 * night light or the like keeps the panel's calibration.
 */
static void adbe_prc_load(struct adbe *adbe, const struct drm_property_blob *blob)
{
	const struct drm_color_lut *lut = blob ? blob->data : NULL;
	unsigned int c, i;

	for (c = 0; c < 3; c++) {
		for (i = 0; i < PRC_LUT_SIZE; i++) {
			u32 v = adbe->prc_base[c][i];

			if (lut)
				v = adbe_prc_eval(adbe->prc_base[c],
						  c == 0 ? lut[i].red :
						  c == 1 ? lut[i].green : lut[i].blue);
			if (i < PRC_LUT_SIZE - 1)
				writel(min(v, PRC_ENTRY_MAX), adbe->prc + PRC_LUT(c, i));
			else
				writel(min(v, PRC_LAST_MAX), adbe->prc + PRC_LUT_LAST(c));
		}
	}
	writel(2, adbe->prc + PRC_COMMIT);
}

/*
 * The calibration times the CTM (S31.32 sign-magnitude), for the next
 * packets. The CTM acts on linear values, between the colour manager's
 * fixed curves.
 */
static void adbe_cm_set(struct adbe *adbe, const struct drm_property_blob *blob)
{
	const struct drm_color_ctm *ctm = blob ? blob->data : NULL;
	int r, c, k;

	for (r = 0; r < 3; r++) {
		for (c = 0; c < 3; c++) {
			s64 v = 0;

			if (!ctm) {
				adbe->cm_words[3 * r + c] = (u16)adbe->cm_cal[3 * r + c];
				continue;
			}
			for (k = 0; k < 3; k++) {
				u64 x = ctm->matrix[3 * k + c];
				s64 q = min_t(u64, x & ~BIT_ULL(63), 16ULL << 32);

				v += adbe->cm_cal[3 * r + k] * (x & BIT_ULL(63) ? -q : q);
			}
			v = (v + BIT_ULL(31)) >> 32;
			adbe->cm_words[3 * r + c] = (u16)clamp_t(s64, v, S16_MIN, S16_MAX);
		}
	}
}

static int adbe_crtc_atomic_check(struct drm_crtc *crtc,
				  struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, crtc);
	struct adbe *adbe = to_adbe(crtc->dev);

	if (!crtc_state->enable)
		return 0;
	if (crtc_state->mode.hdisplay != adbe->mode.hdisplay ||
	    crtc_state->mode.vdisplay != adbe->mode.vdisplay)
		return -EINVAL;
	if (crtc_state->gamma_lut &&
	    drm_color_lut_size(crtc_state->gamma_lut) != PRC_LUT_SIZE)
		return -EINVAL;

	return drm_atomic_helper_check_crtc_primary_plane(crtc_state);
}

static void adbe_crtc_atomic_flush(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	struct adbe *adbe = to_adbe(crtc->dev);
	struct drm_pending_vblank_event *event = crtc->state->event;
	bool cm_changed = false;
	unsigned long flags;

	crtc->state->event = NULL;
	if (crtc->state->color_mgmt_changed) {
		if (adbe->prc)
			adbe_prc_load(adbe, crtc->state->gamma_lut);
		if (adbe->has_cm) {
			adbe_cm_set(adbe, crtc->state->ctm);
			cm_changed = true;
		}
	}
	if (adbe->next_dirty) {
		adbe->next_dirty = false;
		adbe->ov_dirty = false;
		adbe_kick(adbe, adbe->next_format, adbe->next_base, adbe->next_stride, &event);
	} else if (cm_changed || adbe->ov_dirty) {
		/*
		 * The matrix and the overlay go in a packet, which also carries
		 * layer 0. Without a primary update in this commit, repeat the
		 * layer on screen: the boot framebuffer before the first frame.
		 */
		adbe->ov_dirty = false;
		adbe_kick(adbe, adbe->cur_format, adbe->cur_base, adbe->cur_stride, &event);
	}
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

/*
 * The panel sleeps while the CRTC is off (the display blanked) and wakes when
 * it comes back on. iBoot leaves it on, so it starts out enabled.
 */
static void adbe_dsi_panel_set(struct adbe *adbe, bool on)
{
	if (!adbe->dsi_panel) {
		struct drm_panel *panel;

		if (!adbe->dsi_panel_node)
			return;
		panel = of_drm_find_panel(adbe->dsi_panel_node);
		if (IS_ERR(panel))
			return;
		adbe->dsi_panel = panel;
		drm_panel_prepare(panel);
		drm_panel_enable(panel);
		if (on)
			return;
	}
	if (on) {
		drm_panel_prepare(adbe->dsi_panel);
		drm_panel_enable(adbe->dsi_panel);
	} else {
		drm_panel_disable(adbe->dsi_panel);
		drm_panel_unprepare(adbe->dsi_panel);
	}
}

static void adbe_panel_attach(struct adbe *adbe);
static bool adbe_backlight_find(struct adbe *adbe);

/*
 * The backlight follows the pipe: off when the CRTC goes off (a compositor's
 * DPMS off, a power-down fbdev blank: this kernel has no FB_BACKLIGHT), on
 * when it comes back. A backlight held off after a failed panel wake stays
 * off. Never under panel_lock: suspend and resume take it around, not
 * inside, the CRTC's disable and enable.
 */
static void adbe_backlight_set(struct adbe *adbe, bool on)
{
	mutex_lock(&adbe->panel_lock);
	adbe_panel_attach(adbe);
	adbe_backlight_find(adbe);
	if (adbe->backlight && !adbe->bl_held) {
		if (on)
			backlight_enable(adbe->backlight);
		else
			backlight_disable(adbe->backlight);
	}
	mutex_unlock(&adbe->panel_lock);
}

static void adbe_crtc_atomic_enable(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	struct adbe *adbe = to_adbe(crtc->dev);

	/* Load the overlay's taps again with its next packet. */
	memset(adbe->coef_sent, ADBE_COEF_NONE, sizeof(adbe->coef_sent));
	drm_crtc_vblank_on(crtc);
	adbe_dsi_panel_set(to_adbe(crtc->dev), true);
	adbe_backlight_set(to_adbe(crtc->dev), true);
}

static void adbe_crtc_atomic_disable(struct drm_crtc *crtc,
				     struct drm_atomic_commit *state)
{
	struct adbe *adbe = to_adbe(crtc->dev);
	struct drm_pending_vblank_event *done;
	unsigned long flags;

	adbe_backlight_set(adbe, false);
	timer_delete_sync(&adbe->flip_timer);
	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	done = adbe->event;
	adbe->event = NULL;
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	adbe_send_event(adbe, done);

	drm_crtc_vblank_off(crtc);
	adbe->next_dirty = false;
	adbe_park(adbe);
	adbe_dsi_panel_set(adbe, false);

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	if (crtc->state->event && !crtc->state->active) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

static int adbe_enable_vblank(struct drm_crtc *crtc)
{
	struct adbe *adbe = to_adbe(crtc->dev);

	/*
	 * VBI stays latched while vblank is off; unmasking it would report a
	 * stale boundary as a vblank now.
	 */
	writel(ADP_ST_VBI, adbe->regs + ADP_STATUS);
	WRITE_ONCE(adbe->vbl_enabled, true);
	writel(adbe->saved_inten | ADBE_INTEN_VBLANK, adbe->regs + ADP_INTEN);

	return 0;
}

static void adbe_disable_vblank(struct drm_crtc *crtc)
{
	struct adbe *adbe = to_adbe(crtc->dev);

	/* Restore the exact mask iBoot left (OutUnder only). */
	writel(adbe->saved_inten, adbe->regs + ADP_INTEN);
	WRITE_ONCE(adbe->vbl_enabled, false);
}

static const struct drm_crtc_helper_funcs adbe_crtc_helper_funcs = {
	.atomic_check = adbe_crtc_atomic_check,
	.atomic_flush = adbe_crtc_atomic_flush,
	.atomic_enable = adbe_crtc_atomic_enable,
	.atomic_disable = adbe_crtc_atomic_disable,
};

static const struct drm_crtc_funcs adbe_crtc_funcs = {
	.atomic_create_state = drm_atomic_helper_crtc_create_state,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = adbe_enable_vblank,
	.disable_vblank = adbe_disable_vblank,
};

static int adbe_connector_get_modes(struct drm_connector *connector)
{
	struct adbe *adbe = to_adbe(connector->dev);

	return drm_connector_helper_get_modes_fixed(connector, &adbe->mode);
}

static const struct drm_connector_helper_funcs adbe_connector_helper_funcs = {
	.get_modes = adbe_connector_get_modes,
};

static const struct drm_connector_funcs adbe_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_mode_config_funcs adbe_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/* Enable the CRTC before the planes, so a flip always has vblank. */
static const struct drm_mode_config_helper_funcs adbe_mode_config_helpers = {
	.atomic_commit_tail = drm_atomic_helper_commit_tail_rpm,
};

static int adbe_dumb_create(struct drm_file *file, struct drm_device *drm,
			    struct drm_mode_create_dumb *args)
{
	int ret;

	ret = drm_mode_size_dumb(drm, args, ADBE_ALIGN, 0);
	if (ret)
		return ret;

	return drm_gem_dma_dumb_create_internal(file, drm, args);
}

DEFINE_DRM_GEM_DMA_FOPS(adbe_fops);

static const struct drm_driver adbe_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &adbe_fops,
	DRM_GEM_DMA_DRIVER_OPS_WITH_DUMB_CREATE(adbe_dumb_create),
	DRM_FBDEV_DMA_DRIVER_OPS,
	.name = "adbe",
	.desc = "Apple A9 display pipe",
	.major = 1,
	.minor = 0,
};

/*
 * The simple-framebuffer the bootloader describes for the running scanout.
 * Returns it with a reference held, or an ERR_PTR.
 */
static struct device_node *adbe_find_boot_fb(struct adbe *adbe)
{
	struct device_node *np;
	const char *format = "";
	u32 width = 0, height = 0, stride = 0;
	int ret;

	for_each_child_of_node(of_chosen, np) {
		if (!of_device_is_compatible(np, "simple-framebuffer") ||
		    !of_device_is_available(np))
			continue;

		ret = of_reserved_mem_region_to_resource(np, 0, &adbe->boot);
		if (ret)
			ret = of_address_to_resource(np, 0, &adbe->boot);
		if (!ret)
			ret = of_property_read_u32(np, "width", &width) ?:
			      of_property_read_u32(np, "height", &height) ?:
			      of_property_read_u32(np, "stride", &stride) ?:
			      of_property_read_string(np, "format", &format);
		/*
		 * The driver never programs timings: it adopts whatever panel
		 * iBoot left running. iBoot may pad rows, e.g. a 1620-pixel
		 * row to 6528 bytes.
		 */
		if (ret || width < ADBE_MIN_SIZE || width > ADBE_MAX_SIZE ||
		    height < ADBE_MIN_SIZE || height > ADBE_MAX_SIZE ||
		    stride < width * 4 || stride > SZ_32K ||
		    stride % ADBE_ALIGN ||
		    (strcmp(format, "x8r8g8b8") && strcmp(format, "x2r10g10b10")) ||
		    resource_size(&adbe->boot) < (u64)stride * height) {
			dev_err(adbe->drm.dev,
				"boot framebuffer %ux%u, stride %u, %s not supported\n",
				width, height, stride, format);
			of_node_put(np);
			return ERR_PTR(-EINVAL);
		}
		adbe_init_mode(adbe, width, height);
		adbe->full_layer = !strcmp(format, "x2r10g10b10");
		adbe->pitch = stride;
		adbe->fb_size = (size_t)stride * height;
		return np;
	}

	return ERR_PTR(-ENODEV);
}

/*
 * Retire the firmware framebuffer. The aperture helpers unplug simpledrm if
 * it is bound; a simple-framebuffer device it has not bound yet (probe
 * order, or simpledrm built as a module) is destroyed, so it cannot take
 * the boot framebuffer back later.
 */
static int adbe_take_boot_fb(struct adbe *adbe, struct device_node *fb_np)
{
	struct platform_device *fb;
	int ret;

	ret = aperture_remove_conflicting_devices(adbe->boot.start,
						  resource_size(&adbe->boot),
						  adbe_drm_driver.name);
	if (ret)
		return ret;

	fb = of_find_device_by_node(fb_np);
	if (fb) {
		of_platform_device_destroy(&fb->dev, NULL);
		put_device(&fb->dev);
	}

	return 0;
}

/* Table pages are only read if they lie inside a /memory range. */
static bool adbe_pa_is_dram(phys_addr_t pa)
{
	struct device_node *np;
	struct resource res;
	bool found = false;
	int i;

	for_each_node_by_type(np, "memory") {
		for (i = 0; !found && !of_address_to_resource(np, i, &res); i++)
			found = pa >= res.start && pa + SZ_4K - 1 <= res.end;
		if (found) {
			of_node_put(np);
			break;
		}
	}

	return found;
}

static int adbe_dart_pte(phys_addr_t table, unsigned int index, u64 *pte)
{
	u64 *page;

	if (!adbe_pa_is_dram(table))
		return -EFAULT;
	page = memremap(table, SZ_4K, MEMREMAP_WB);
	if (!page)
		return -ENOMEM;
	*pte = READ_ONCE(page[index]);
	memunmap(page);

	return 0;
}

/*
 * Whether one translating stream maps the live scanout page: 1 if it does,
 * 0 if it leaves that page unmapped or maps it elsewhere (so it is not the
 * stream the pipe reads through), <0 if its tables cannot be read.
 */
static int adbe_dart_maps_scanout(void __iomem *dart, unsigned int sid,
				  u32 bus, phys_addr_t pa)
{
	u32 ttbr = readl(dart + DART_TTBR(sid, bus >> 30));
	u64 pte;
	int ret;

	if (!(ttbr & DART_TTBR_VALID))
		return 0;
	ret = adbe_dart_pte((phys_addr_t)FIELD_GET(DART_TTBR_ADDR, ttbr) << 12,
			    (bus >> 21) & 0x1ff, &pte);
	if (ret || !(pte & DART_PTE_VALID))
		return ret;
	ret = adbe_dart_pte(pte & DART_PTE_ADDR, (bus >> 12) & 0x1ff, &pte);
	if (ret || !(pte & DART_PTE_VALID))
		return ret;

	return (pte & DART_PTE_ADDR) == (pa & ~(phys_addr_t)(SZ_4K - 1));
}

/*
 * Confirm that no display DART stream translates the live scanout (bus
 * address @bus, physical @pa). Buffers are plain DMA allocations, which
 * the pipe can only reach through bypass. An unreadable page table counts
 * as translating: an unknown state is never taken for bypass.
 */
static int adbe_check_dart_bypass(struct adbe *adbe, u32 bus, phys_addr_t pa)
{
	struct platform_device *pdev = to_platform_device(adbe->drm.dev);
	static const char * const names[DART_WINDOWS] = { "dart0", "dart1" };
	struct device *dev = adbe->drm.dev;
	struct device_node *scanout_np = of_get_child_by_name(dev->of_node, "scanout");
	bool has_scanout = !!scanout_np;
	unsigned int win, sid;

	of_node_put(scanout_np);

	for (win = 0; win < DART_WINDOWS; win++) {
		struct resource *res;
		void __iomem *dart;
		u32 tcr;
		int ret = 0;

		res = platform_get_resource_byname(pdev, IORESOURCE_MEM,
						   names[win]);
		if (!res)
			return dev_err_probe(dev, -ENODEV,
					     "no %s window: cannot check the display DART\n",
					     names[win]);
		/* Not requested: the DART is not this device's to own. */
		if (res->flags & IORESOURCE_MEM_NONPOSTED)
			dart = ioremap_np(res->start, resource_size(res));
		else
			dart = ioremap(res->start, resource_size(res));
		if (!dart)
			return -ENOMEM;

		tcr = readl(dart + DART_TCR);
		for (sid = 0; sid < DART_STREAMS && !ret; sid++) {
			if (!((tcr >> (8 * sid)) & DART_TCR_TRANSLATE))
				continue;
			/* A scanout DMA child identifies dart1 as an SMMU. */
			if (has_scanout && win == 1) {
				dev_err(dev, "display SMMU stream %u translates: unknown scanout state\n", sid);
				ret = -ENODEV;
				break;
			}
			ret = adbe_dart_maps_scanout(dart, sid, bus, pa);
			if (ret)
				dev_err(dev, "display DART %s stream %u %s the scanout\n",
					names[win], sid,
					ret < 0 ? "may translate" : "translates");
		}
		iounmap(dart);
		if (ret)
			return ret < 0 ? ret : -ENODEV;
	}

	return 0;
}

#ifdef CONFIG_IOMMU_API
/* Non-requesting views. Only an owned, blocked rollback may force-clear
 * residual translate bits, after the IOMMU driver has attempted the detach.
 */
static void adbe_panel_unlink(void *link)
{
	device_link_del(link);
}

static void adbe_put_node(void *np)
{
	of_node_put(np);
}

/*
 * A10 colour. The PRC curve is used only if iBoot left it on (switching the
 * block on would need the timing generator stopped), and it is read back as
 * the panel's calibration. The matrix is used only if iBoot set it up: to
 * iOS too, bypassed or all zero means "not set up".
 */
static int adbe_color_probe(struct adbe *adbe, struct platform_device *pdev)
{
	void __iomem *be, *prc;
	unsigned int c, i;

	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "prc") &&
	    platform_get_resource_byname(pdev, IORESOURCE_MEM, "be")) {
		be = devm_platform_ioremap_resource_byname(pdev, "be");
		if (IS_ERR(be))
			return PTR_ERR(be);
		prc = devm_platform_ioremap_resource_byname(pdev, "prc");
		if (IS_ERR(prc))
			return PTR_ERR(prc);
		if ((readl(be + BE_BLOCK_EN) & BE_BLOCK_EN_PRC) && readl(prc + PRC_SIZE)) {
			for (c = 0; c < 3; c++) {
				for (i = 0; i < PRC_LUT_SIZE - 1; i++)
					adbe->prc_base[c][i] = readl(prc + PRC_LUT(c, i)) &
							       PRC_ENTRY_MAX;
				adbe->prc_base[c][i] = readl(prc + PRC_LUT_LAST(c)) &
						       PRC_LAST_MAX;
			}
			adbe->prc = prc;
		} else {
			dev_info(&pdev->dev, "panel response correction off: no gamma\n");
		}

		if (!(readl(adbe->regs + ADP_CM_CTRL) & ADP_CM_CTRL_BYPASS)) {
			for (i = 0; i < ARRAY_SIZE(adbe->cm_cal); i++) {
				adbe->cm_cal[i] = (s16)readl(adbe->regs + ADP_CM_MATRIX + 4 * i);
				adbe->has_cm |= adbe->cm_cal[i] != 0;
			}
			adbe_cm_set(adbe, NULL);
		}
	}
	return 0;
}

static void adbe_dart_iounmap(void *map)
{
	iounmap(map);
}

static int adbe_dart_map_windows(struct adbe *adbe)
{
	struct platform_device *pdev = to_platform_device(adbe->drm.dev);
	static const char * const names[] = { "dart0", "dart1" };
	unsigned int win;

	for (win = 0; win < ARRAY_SIZE(names); win++) {
		struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, names[win]);
		int ret;

		if (!res)
			return -ENODEV;
		if (res->flags & IORESOURCE_MEM_NONPOSTED)
			adbe->dart_regs[win] = ioremap_np(res->start, resource_size(res));
		else
			adbe->dart_regs[win] = ioremap(res->start, resource_size(res));
		if (!adbe->dart_regs[win])
			return -ENOMEM;
		ret = devm_add_action_or_reset(adbe->drm.dev, adbe_dart_iounmap, adbe->dart_regs[win]);
		if (ret)
			return ret;
	}
	return 0;
}

static void adbe_dart_capture(struct adbe *adbe, const char *phase)
{
	void __iomem *d = adbe->dart_regs[0], *s = adbe->dart_regs[1];

	dev_info(adbe->drm.dev,
		 "display DART %s: 0c=%08x 10=%08x 1c=%08x 20=%08x 24=%08x 2c=%08x 30=%08x\n",
		 phase, readl(d + 0x0c), readl(d + 0x10), readl(d + 0x1c),
		 readl(d + 0x20), readl(d + 0x24), readl(d + 0x2c), readl(d + 0x30));
	dev_info(adbe->drm.dev,
		 "display SMMU %s: 0c=%08x 10=%08x 14=%08x 1c=%08x 20=%08x 24=%08x 2c=%08x 1000=%08x\n",
		 phase, readl(s + 0x0c), readl(s + 0x10), readl(s + 0x14),
		 readl(s + 0x1c), readl(s + 0x20), readl(s + 0x24), readl(s + 0x2c), readl(s + 0x1000));
}

/* Only the primary DART has TTBRs; both front ends must translate. */
static int adbe_check_dart_translates(struct adbe *adbe, u32 bus, phys_addr_t pa)
{
	void __iomem *dart = adbe->dart_regs[0], *smmu = adbe->dart_regs[1];
	u32 tcr = readl(dart + DART_TCR), smmu_tcr = readl(smmu + DART_TCR);
	unsigned int sid;
	int ret;

	for (sid = 0; sid < DART_STREAMS; sid++) {
		if (!((tcr >> (8 * sid)) & DART_TCR_TRANSLATE) ||
		    !((smmu_tcr >> (8 * sid)) & DART_TCR_TRANSLATE))
			ret = -EIO;
		else
			ret = adbe_dart_maps_scanout(dart, sid, bus, pa);
		if (ret != 1) {
			dev_err(adbe->drm.dev, "display DART/SMMU stream %u does not map %#x to %pa\n",
				sid, bus, &pa);
			return ret < 0 ? ret : -EIO;
		}
	}
	return 0;
}

static bool adbe_dart_is_bypass(struct adbe *adbe)
{
	u32 d = readl(adbe->dart_regs[0] + DART_TCR);
	u32 s = readl(adbe->dart_regs[1] + DART_TCR);

	if (d || s) {
		dev_err(adbe->drm.dev, "display DART/SMMU still translating (%08x/%08x)\n", d, s);
		return false;
	}
	return true;
}

/* Return right after a frame boundary, so a DART mode change lands in blanking. */
static int adbe_wait_frame_start(struct adbe *adbe)
{
	u16 f = readl(adbe->regs + ADP_FRAME);
	u32 v;

	return readl_poll_timeout(adbe->regs + ADP_FRAME, v, (u16)v != f,
				  0, 3 * ADBE_FRAME_MS * USEC_PER_MSEC);
}

/* Claiming the blocking domain must precede any fallback TCR write. No
 * scanout allocations exist yet, and the pipe is back on its identity image.
 */
static int adbe_dart_rollback(struct adbe *adbe, struct device *sdev)
{
	u32 mask = 0x80808080, d, s;
	int ret;

	if (adbe_wait_frame_start(adbe)) {
		dev_err(adbe->drm.dev, "no frame boundary for display DART rollback\n");
		return -EIO;
	}
	ret = iommu_device_claim_dma_owner(sdev, adbe);
	d = readl(adbe->dart_regs[0] + DART_TCR);
	s = readl(adbe->dart_regs[1] + DART_TCR);
	if (ret) {
		dev_err(adbe->drm.dev, "cannot return the display DART to bypass (%d)\n", ret);
	} else if ((d | s) & mask) {
		dev_err(adbe->drm.dev,
			"display DART rollback left translate bits set (%08x/%08x); clearing DART then SMMU\n",
			d, s);
		writel(d & ~mask, adbe->dart_regs[0] + DART_TCR);
		readl(adbe->dart_regs[0] + DART_TCR);
		writel(s & ~mask, adbe->dart_regs[1] + DART_TCR);
		readl(adbe->dart_regs[1] + DART_TCR);
		d = readl(adbe->dart_regs[0] + DART_TCR);
		s = readl(adbe->dart_regs[1] + DART_TCR);
	}
	dev_info(adbe->drm.dev, "display DART after-rollback dart0c=%08x smmu0c=%08x\n", d, s);
	return ret || !adbe_dart_is_bypass(adbe) ? -EIO : 0;
}

static u32 adbe_verify_errors(struct adbe *adbe)
{
	u32 errors = readl(adbe->regs + ADP_STATUS) & ADP_ST_ERRORS;

	if (errors)
		writel(errors, adbe->regs + ADP_STATUS);
	return errors;
}

struct adbe_dart_attach_status {
	u64 us;
	u32 errors;
	u32 first_errors;
};

static int adbe_dart_attach_synced(struct adbe *adbe, struct device *sdev,
				  struct iommu_domain *domain,
				  struct adbe_dart_attach_status *attach)
{
	ktime_t start;
	int ret, frame_ret;

	adbe_verify_errors(adbe);
	ret = adbe_wait_frame_start(adbe);
	if (ret)
		return ret;

	start = ktime_get();
	ret = iommu_deferred_attach(sdev, domain);
	attach->us = ktime_us_delta(ktime_get(), start);
	attach->errors = adbe_verify_errors(adbe);
	frame_ret = adbe_wait_frame_start(adbe);
	attach->first_errors = adbe_verify_errors(adbe);

	return ret ?: frame_ret;
}

/* Take two CRC samples on successive VBIs after one settling frame. */
static int adbe_verify_sample(struct adbe *adbe, u32 *crc, u32 *errors)
{
	u32 frame, previous, samples[2];
	unsigned int i;
	int ret;

	for (i = 0; i < 3; i++) {
		previous = (u16)readl(adbe->regs + ADP_FRAME);
		ret = readl_poll_timeout(adbe->regs + ADP_FRAME, frame,
					 (u16)frame != previous, 1000,
					 3 * ADBE_FRAME_MS * USEC_PER_MSEC);
		if (ret)
			goto out;
		if (i)
			samples[i - 1] = readl(adbe->regs + ADP_CRC);
	}
	*crc = samples[1];
	if (samples[0] != samples[1])
		ret = -EAGAIN;
out:
	*errors |= adbe_verify_errors(adbe);
	return ret;
}

static bool adbe_boot_plane1_live(struct adbe *adbe)
{
	return adbe->boot_format != ADP_FORMAT_SPLIT_10BIT ||
	       (readl(adbe->regs + ADP_BASE + 4) == adbe->boot_base1 &&
		readl(adbe->regs + ADP_STRIDE + 4) == adbe->boot_stride1);
}

/* No IRQ is requested yet. Require this packet's applied bit before sampling. */
static int adbe_verify_show(struct adbe *adbe, u32 base, u32 stride,
			    u32 *crc, u32 *errors)
{
	u32 status;
	int ret;

	ret = adbe_kick(adbe, adbe->boot_format, base, stride, NULL);
	if (ret)
		goto out;
	ret = readl_poll_timeout(adbe->regs + ADP_STATUS, status,
				 status & ADP_ST_APPLIED, 1000, ADBE_PARK_WAIT_US);
	if (ret)
		goto out;
	writel(status & ADP_ST_DONE, adbe->regs + ADP_STATUS);
	ret = adbe_verify_sample(adbe, crc, errors);
	if ((!ret || ret == -EAGAIN) &&
	    (readl(adbe->regs + ADP_BASE) != base ||
	     readl(adbe->regs + ADP_STRIDE) != stride ||
	     !adbe_boot_plane1_live(adbe)))
		return -EIO;
	return ret;
out:
	*errors |= adbe_verify_errors(adbe);
	return ret;
}

static bool adbe_verify_overlap(u64 a, size_t len, u64 b, size_t blen)
{
	return a < b + blen && b < a + len;
}

/* All manual mappings are made before the DMA allocator sees this domain.
 * Exclude both the boot mapping and scratch's bypass/identity mapping.
 */
static int adbe_verify_aliases(u32 boot, u32 scratch, size_t len, u32 alias[2])
{
	u64 at;
	unsigned int n = 0;

	for (at = ADBE_VERIFY_IOVA_START; at + len <= boot; at += ALIGN(len, SZ_16M)) {
		if (adbe_verify_overlap(at, len, boot, len) ||
		    adbe_verify_overlap(at, len, scratch, len))
			continue;
		alias[n++] = at;
		if (n == 2)
			return 0;
	}
	return -ENOSPC;
}

/* Same allocator as adbe_dumb_create(), before drm_dev_set_dma_dev(): the
 * parent is still in direct-DMA mode. Verify physical contiguity from its
 * exported sg table instead of treating an opaque DMA handle as a PA.
 */
static struct drm_gem_dma_object *adbe_verify_pattern(struct adbe *adbe,
						    size_t len, phys_addr_t *pa, u32 *bus)
{
	struct drm_gem_dma_object *obj;
	struct sg_table *sgt;
	struct scatterlist *sg;
	phys_addr_t next;
	size_t bytes = 0, off;
	unsigned int i;
	__le32 *pixels;
	int ret = -ERANGE;

	obj = drm_gem_dma_create(&adbe->drm, len);
	if (IS_ERR(obj))
		return obj;
	sgt = drm_gem_dma_get_sg_table(obj);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		goto put;
	}
	*pa = sg_phys(sgt->sgl);
	next = *pa;
	for_each_sg(sgt->sgl, sg, sgt->orig_nents, i) {
		if (sg_phys(sg) != next)
			break;
		next += sg->length;
		bytes += sg->length;
	}
	sg_free_table(sgt);
	kfree(sgt);
	if (bytes < len || !IS_ALIGNED(*pa, ADBE_VERIFY_PAGE) ||
	    !adbe_cpu_to_bus(adbe, *pa, len, bus))
		goto put;
	pixels = obj->vaddr;
	for (off = 0; off < len; off += sizeof(*pixels)) {
		u32 x = (off % adbe->pitch) / sizeof(*pixels);
		u32 y = off / adbe->pitch;
		u32 value = (x * 0x9e3779b1U) ^ (y * 0x85ebca77U);

		/* A distinct opaque marker at every 16 KiB page's first pixel
		 * guarantees that no two test pages contain the same bytes.
		 */
		if (!(off % ADBE_VERIFY_PAGE))
			value = off / ADBE_VERIFY_PAGE + 1;
		pixels[off / sizeof(*pixels)] = cpu_to_le32(0xff000000 | (value & 0xffffff));
	}
	wmb(); /* publish the allocator's write-combined stores */
	dma_sync_single_for_device(drm_dev_dma_dev(&adbe->drm), obj->dma_addr,
				   len, DMA_TO_DEVICE);
	return obj;
put:
	drm_gem_object_put(&obj->base);
	return ERR_PTR(ret);
}

/* A is a real bypass reference, before deferred attach; B/C cannot validate
 * each other if both fetch unrelated RAM. Every exit restores the old frame
 * before releasing scratch pages or IOVAs, and verdict dumps follow rollback.
 */
static int adbe_dart_verify(struct adbe *adbe, struct device *sdev,
			    struct iommu_domain *domain, u32 iova, size_t len, int f0)
{
	struct drm_gem_dma_object *pattern = NULL;
	struct adbe_dart_attach_status attach = {};
	const char *result = "INCONCLUSIVE", *reason = "fault count unavailable";
	u32 crc[3] = {}, errors[4] = {}, alias[2], bus = 0, ignored_crc;
	u32 crcctl[4] = {}; /* before write, after write, after A, after restore */
	u32 blend_bypass = 0;
	bool crcctl_written = false;
	u32 previous_base = readl(adbe->regs + ADP_BASE);
	u32 previous_stride = readl(adbe->regs + ADP_STRIDE);
	u32 stride = adbe_tag_word(adbe->pitch, previous_stride);
	size_t mapped_p = 0;
	phys_addr_t pa;
	bool mapped_id = false, mapped_a = false, restore_failed = false;
	int f1, delta = 0, ret;

	if (f0 < 0)
		goto verdict;
	if (!adbe_dart_is_bypass(adbe)) {
		result = "FAIL";
		reason = "reference is not bypass";
		goto verdict;
	}
	reason = "pattern allocation failed";
	pattern = adbe_verify_pattern(adbe, len, &pa, &bus);
	if (IS_ERR(pattern)) {
		pattern = NULL;
		goto verdict;
	}
	reason = "no alias IOVA window";
	if (adbe_verify_overlap(bus, len, iova, adbe->boot_iova_len) ||
	    adbe_verify_aliases(iova, bus, len, alias))
		goto cleanup;
	reason = "alias mapping failed";
	ret = iommu_map(domain, bus, pa, len, IOMMU_READ, GFP_KERNEL);
	if (ret)
		goto cleanup;
	mapped_id = true;
	ret = iommu_map(domain, alias[0], pa, len, IOMMU_READ, GFP_KERNEL);
	if (ret)
		goto cleanup;
	mapped_a = true;
	/* Swap exactly the first two 16 KiB pages, not the image halves. */
	ret = iommu_map(domain, alias[1], pa + ADBE_VERIFY_PAGE,
			ADBE_VERIFY_PAGE, IOMMU_READ, GFP_KERNEL);
	if (ret)
		goto cleanup;
	mapped_p = ADBE_VERIFY_PAGE;
	ret = iommu_map(domain, alias[1] + ADBE_VERIFY_PAGE, pa,
			ADBE_VERIFY_PAGE, IOMMU_READ, GFP_KERNEL);
	if (ret)
		goto cleanup;
	mapped_p += ADBE_VERIFY_PAGE;
	ret = iommu_map(domain, alias[1] + mapped_p, pa + mapped_p,
			len - mapped_p, IOMMU_READ, GFP_KERNEL);
	if (ret)
		goto cleanup;
	mapped_p = len;

	console_lock();
	/* Discard inherited errors, especially a warm boot's output underrun. */
	adbe_verify_errors(adbe);
	/* iOS setBlendCRCEnable (ExportCRCAtVBI path): direct write of 1. */
	crcctl[0] = readl(adbe->regs + ADP_CRC_CTL);
	blend_bypass = readl(adbe->regs + ADP_BLEND_BYPASS);
	writel(ADP_CRC_CTL_EN, adbe->regs + ADP_CRC_CTL);
	crcctl_written = true;
	crcctl[1] = readl(adbe->regs + ADP_CRC_CTL);
	if (!(crcctl[1] & ADP_CRC_CTL_EN)) {
		reason = "pipe CRC enable not live";
		goto restore_crc;
	}
	ret = adbe_verify_show(adbe, adbe_tag_word(bus, previous_base), stride,
			       &crc[0], &errors[0]);
	crcctl[2] = readl(adbe->regs + ADP_CRC_CTL);
	if (ret || !crc[0]) {
		reason = "pipe CRC not live";
		goto restore;
	}
	ret = adbe_dart_attach_synced(adbe, sdev, domain, &attach);
	errors[1] |= attach.errors | attach.first_errors;
	if (ret) {
		result = "FAIL";
		reason = "translation attach failed";
		goto restore;
	}
	if (adbe_check_dart_translates(adbe, bus, pa) ||
	    adbe_check_dart_translates(adbe, alias[0], pa) ||
	    adbe_check_dart_translates(adbe, alias[1], pa + ADBE_VERIFY_PAGE)) {
		result = "FAIL";
		reason = "translation read-back changed";
		goto restore;
	}
	ret = adbe_verify_show(adbe, adbe_tag_word(alias[0], previous_base), stride,
			       &crc[1], &errors[1]);
	if (ret == -EAGAIN) {
		reason = "translated pattern CRC unstable";
		goto restore;
	}
	if (ret || crc[1] != crc[0]) {
		result = "FAIL";
		reason = ret ? "pipe update failed" : "wrong pixels through translation";
		goto restore;
	}
	ret = adbe_verify_show(adbe, adbe_tag_word(alias[1], previous_base), stride,
			       &crc[2], &errors[2]);
	if (ret) {
		reason = ret == -EAGAIN ? "permuted pattern CRC unstable" : "pipe update failed";
		if (ret != -EAGAIN)
			result = "FAIL";
	} else if (crc[2] == crc[0]) {
		reason = "pipe CRC not live";
	} else {
		reason = NULL;
	}
restore:
	/* R: previous image, including its exact base/stride tag bits. Its CRC
	 * need not be live: applied/base/stride and the frame waits qualify it.
	 */
	ret = adbe_verify_show(adbe, previous_base, previous_stride,
			       &ignored_crc, &errors[3]);
	restore_failed = ret && ret != -EAGAIN;
restore_crc:
	if (crcctl_written) {
		writel(crcctl[0], adbe->regs + ADP_CRC_CTL);
		crcctl[3] = readl(adbe->regs + ADP_CRC_CTL);
	}
	console_unlock();
	if (restore_failed) {
		result = "FAIL";
		reason = "previous framebuffer restore failed";
		dev_err(adbe->drm.dev,
			"display DART cannot restore previous scanout; retaining scratch and IOVAs\n");
	}
cleanup:
	/* Never free or unmap anything the pipe might still be fetching. */
	if (!restore_failed) {
		bool failed = false;

		if (mapped_p && iommu_unmap(domain, alias[1], mapped_p) != mapped_p)
			failed = true;
		if (mapped_a && iommu_unmap(domain, alias[0], len) != len)
			failed = true;
		if (mapped_id && iommu_unmap(domain, bus, len) != len)
			failed = true;
		if (failed) {
			result = "FAIL";
			reason = "alias unmap failed";
		}
	}
verdict:
	/* Both IRQ sources and their sticky/masked errors feed this counter. */
	f1 = apple_dart_fault_count(&adbe->dart->dev);
	if (f0 >= 0 && f1 >= f0)
		delta = f1 - f0;
	if (delta) {
		result = "FAIL";
		reason = "DART/SMMU fault";
	} else if (f0 < 0 || f1 < f0) {
		if (result[0] != 'F') {
			result = "INCONCLUSIVE";
			reason = "fault count unavailable";
		}
	}
	/* Bit 1 is OutUnder (reported only); bits 6/9/11 are PFAlign/PFOver/RdErr. */
	if ((errors[1] | errors[2]) & (ADP_ST_ERRORS & ~BIT(1))) {
		result = "FAIL";
		reason = "translated pipe error";
	}
	if (!reason &&
	    (adbe_check_dart_translates(adbe, iova, adbe->boot.start) ||
	     adbe_check_dart_translates(adbe, iova + len - SZ_4K,
				 adbe->boot.start + len - SZ_4K))) {
		result = "FAIL";
		reason = "translation read-back changed";
	}
	ret = 0;
	if (reason) {
		if (restore_failed || adbe_dart_rollback(adbe, sdev))
			ret = -EIO;
		else
			ret = -ENODEV;
	}
	if (pattern && !restore_failed && ret != -EIO)
		drm_gem_object_put(&pattern->base);
	/* This capture is AFTER rollback and any forced clear, never before. */
	adbe_dart_capture(adbe, "after-verdict");
	if (!reason) {
		dev_info(adbe->drm.dev,
			 "display DART self-check passed: pattern crc %08x translated %08x permuted %08x faults +%d step=A errbits=%#x step=B errbits=%#x step=C errbits=%#x step=R errbits=%#x crcctl %08x>%08x>%08x restored %08x blendbypass %08x attach %lluus underrun attach=%d first=%d\n",
			 crc[0], crc[1], crc[2], delta, errors[0], errors[1], errors[2], errors[3],
			 crcctl[0], crcctl[1], crcctl[2], crcctl[3], blend_bypass,
			 attach.us, !!(attach.errors & BIT(1)), !!(attach.first_errors & BIT(1)));
	} else {
		dev_info(adbe->drm.dev,
			 "display DART self-check %s (%s: pattern crc %08x translated %08x permuted %08x faults +%d step=A errbits=%#x step=B errbits=%#x step=C errbits=%#x step=R errbits=%#x crcctl %08x>%08x>%08x restored %08x blendbypass %08x attach %lluus underrun attach=%d first=%d); %s\n",
			result, reason, crc[0], crc[1], crc[2], delta,
			errors[0], errors[1], errors[2], errors[3],
			crcctl[0], crcctl[1], crcctl[2], crcctl[3], blend_bypass,
			attach.us, !!(attach.errors & BIT(1)), !!(attach.first_errors & BIT(1)),
			ret == -EIO ? "rollback unconfirmed; leaving scanout unmanaged" : "back to bypass");
	}
	return ret;
}

static bool adbe_boot_image_uniform(struct adbe *adbe)
{
	size_t half = adbe->fb_size / 2;
	size_t len = min(64 * (size_t)adbe->pitch, half);
	u8 top[256], bottom[256];
	size_t offset;

	for (offset = 0; offset < len; offset += sizeof(top)) {
		size_t count = min(sizeof(top), len - offset);

		memcpy_fromio(top, adbe->boot_va + offset, count);
		memcpy_fromio(bottom, adbe->boot_va + half + offset, count);
		if (memcmp(top, bottom, count))
			return false;
	}
	return true;
}

/* Compare the live boot image through bypass and a non-identity IOVA. */
static int adbe_dart_verify_quiet(struct adbe *adbe, struct device *sdev,
				  struct iommu_domain *domain, u32 iova, size_t len, int f0)
{
	struct adbe_dart_attach_status attach = {};
	const char *reason = "fault count unavailable";
	u32 previous_base = readl(adbe->regs + ADP_BASE);
	u32 previous_stride = readl(adbe->regs + ADP_STRIDE);
	u32 alias[2], crcctl = 0, crc_ref = 0, crc_alias = 0, ignored_crc;
	u32 err_q1 = 0, err_q2 = 0, err_r = 0, pipe_errors;
	bool uniform = false, fail = false, restore_failed = false;
	int f1, delta = 0, ret;

	if (f0 < 0)
		goto verdict;
	uniform = adbe_boot_image_uniform(adbe);
	if (!adbe_dart_is_bypass(adbe)) {
		fail = true;
		reason = "reference is not bypass";
		goto verdict;
	}
	reason = "no alias IOVA window";
	if (adbe_verify_aliases(iova, iova, len, alias))
		goto verdict;
	reason = "alias mapping failed";
	ret = iommu_map(domain, alias[0], adbe->boot.start, len, IOMMU_READ, GFP_KERNEL);
	if (ret)
		goto verdict;

	console_lock();
	if (!uniform) {
		crcctl = readl(adbe->regs + ADP_CRC_CTL);
		writel(ADP_CRC_CTL_EN, adbe->regs + ADP_CRC_CTL);
		reason = "pipe CRC not live";
		if (!(readl(adbe->regs + ADP_CRC_CTL) & ADP_CRC_CTL_EN))
			goto cleanup;
		ret = adbe_verify_sample(adbe, &crc_ref, &err_q1);
		if (ret || !crc_ref)
			goto cleanup;
	}

	ret = adbe_dart_attach_synced(adbe, sdev, domain, &attach);
	if (ret) {
		fail = true;
		reason = "translation attach failed";
		goto cleanup;
	}
	if (adbe_check_dart_translates(adbe, iova, adbe->boot.start) ||
	    adbe_check_dart_translates(adbe, alias[0], adbe->boot.start)) {
		fail = true;
		reason = "translation read-back changed";
		goto cleanup;
	}
	reason = NULL;
	if (uniform)
		goto cleanup;

	ret = adbe_verify_show(adbe, adbe_tag_word(alias[0], previous_base),
			       previous_stride, &crc_alias, &err_q2);
	if (ret == -EAGAIN) {
		reason = "translated boot CRC unstable";
	} else if (ret || crc_alias != crc_ref) {
		fail = true;
		reason = ret ? "pipe update failed" : "wrong pixels through translation";
	}
	ret = adbe_verify_show(adbe, previous_base, previous_stride, &ignored_crc, &err_r);
	restore_failed = ret && ret != -EAGAIN;

cleanup:
	if (!uniform) {
		writel(crcctl, adbe->regs + ADP_CRC_CTL);
		readl(adbe->regs + ADP_CRC_CTL);
	}
	console_unlock();
	/* Keep the alias mapped if the pipe might still be reading it. */
	if (!restore_failed && iommu_unmap(domain, alias[0], len) != len) {
		fail = true;
		reason = "alias unmap failed";
	}
verdict:
	f1 = apple_dart_fault_count(&adbe->dart->dev);
	if (f0 >= 0 && f1 >= f0)
		delta = f1 - f0;
	if (delta) {
		fail = true;
		reason = "DART/SMMU fault";
	} else if ((f0 < 0 || f1 < f0) && !fail) {
		reason = "fault count unavailable";
	}
	pipe_errors = err_q2 | err_r;
	if (uniform)
		pipe_errors |= attach.errors | attach.first_errors;
	if (pipe_errors & (ADP_ST_ERRORS & ~BIT(1))) {
		fail = true;
		reason = "translated pipe error";
	}
	if (restore_failed) {
		fail = true;
		reason = "previous framebuffer restore failed; retaining alias";
	}
	if (reason) {
		ret = restore_failed || adbe_dart_rollback(adbe, sdev) ? -EIO : -ENODEV;
		dev_info(adbe->drm.dev,
			 "display DART quiet check %s (%s: crc %08x alias %08x faults +%d attach %lluus underrun attach=%d first=%d q2=%#x r=%#x); %s\n",
			 fail ? "FAIL" : "INCONCLUSIVE", reason, crc_ref, crc_alias, delta,
			 attach.us, !!(attach.errors & BIT(1)), !!(attach.first_errors & BIT(1)),
			 err_q2, err_r,
			 ret == -EIO ? "rollback unconfirmed; leaving scanout unmanaged" : "back to bypass");
		return ret;
	}
	if (uniform)
		dev_info(adbe->drm.dev,
			 "display DART quiet check passed (boot image uniform: read-back only): faults +%d attach %lluus underrun attach=%d first=%d\n",
			 delta, attach.us, !!(attach.errors & BIT(1)), !!(attach.first_errors & BIT(1)));
	else
		dev_info(adbe->drm.dev,
			 "display DART quiet check passed: crc %08x alias %08x faults +%d attach %lluus underrun attach=%d first=%d q2=%#x r=%#x\n",
			 crc_ref, crc_alias, delta, attach.us, !!(attach.errors & BIT(1)),
			 !!(attach.first_errors & BIT(1)), err_q2, err_r);
	return 0;
}

/*
 * Enable the display DART node, bind its driver, and order this device
 * after it for system sleep: the DART's resume resets and restores its
 * streams, which must happen before the pipe is given an IOVA again.
 */
static int adbe_dart_bind(struct adbe *adbe)
{
	struct device *dev = adbe->drm.dev;
	struct platform_device *pdev = NULL;
	struct of_phandle_args args;
	int ret = 0;

	if (!IS_ENABLED(CONFIG_OF_DYNAMIC))
		return -EOPNOTSUPP;

	if (of_parse_phandle_with_args(adbe->scanout_np, "iommus",
				       "#iommu-cells", 0, &args))
		return -ENODEV;

#ifdef CONFIG_OF_DYNAMIC
	if (!of_device_is_available(args.np)) {
		struct of_changeset cs;

		of_changeset_init(&cs);
		ret = of_changeset_update_prop_string(&cs, args.np, "status",
						      "okay") ?:
		      of_changeset_apply(&cs);
		of_changeset_destroy(&cs);
	}
#endif

	if (!ret) {
		pdev = of_find_device_by_node(args.np);
		if (!pdev) {
			pdev = of_platform_device_create(args.np, NULL, NULL);
			if (pdev)
				get_device(&pdev->dev);
		}
		if (!pdev) {
			ret = -ENODEV;
		} else if (!pdev->dev.driver) {
			dev_err(dev, "%pOF: no DART driver bound\n", args.np);
			ret = -ENODEV;
		} else if (!device_link_add(dev, &pdev->dev,
					    DL_FLAG_STATELESS)) {
			ret = -EINVAL;
		}
		if (ret && pdev) {
			put_device(&pdev->dev);
			pdev = NULL;
		}
	}
	adbe->dart = pdev;
	of_node_put(args.np);

	return ret;
}

/*
 * The simple-framebuffer format alone does not distinguish a packed
 * 10-bit layer from a split layer. The latter must keep its second plane
 * mapped even when the first is temporarily read through a CRC alias.
 * Only map pages owned by the boot framebuffer. Never infer ownership of
 * adjacent RAM from the display registers.
 */
static int adbe_boot_mapping_size(struct adbe *adbe, u32 iova, size_t *len)
{
	u32 base = adbe->boot_base1 & ~ADBE_ADDR_TAG;
	u32 pitch = adbe->boot_stride1 & ~ADBE_ADDR_TAG;
	u64 end;

	*len = PAGE_ALIGN(adbe->fb_size);
	if (!adbe->full_layer)
		return adbe->boot_format == ADP_FORMAT_SPLIT_10BIT ? -EINVAL : 0;

	if (adbe->boot_format == ADP_FORMAT_XRGB2101010 ||
	    adbe->boot_format == ADP_FORMAT_XRGB8888)
		return 0;
	if (adbe->boot_format != ADP_FORMAT_SPLIT_10BIT)
		return -EOPNOTSUPP;
	if (base != (u64)iova + adbe->fb_size ||
	    pitch < adbe->mode.hdisplay || pitch > adbe->pitch)
		return -ERANGE;

	end = adbe->fb_size + (u64)pitch * adbe->mode.vdisplay;
	end = PAGE_ALIGN(end);
	if (end > resource_size(&adbe->boot))
		return -ERANGE;
	*len = end;
	return 0;
}

/*
 * Switch the pipe from bypass to translated scanout. The boot framebuffer
 * stays where the pipe reads it: its bypass bus address is mapped to its
 * physical address in the scanout device's default domain while that
 * domain is not yet attached (apple,dart-deferred-attach), and only then
 * is it attached. New allocations stay below the boot framebuffer.
 *
 * Returns 0 in translated mode, -EIO if the DART state is unknown (the
 * caller must leave the display alone), or another error with the pipe
 * still reading through bypass.
 */
static int adbe_dart_init(struct adbe *adbe)
{
	struct device *dev = adbe->drm.dev;
	u32 iova = adbe->boot_base & ~ADBE_ADDR_TAG;
	size_t len, boot_len;
	struct platform_device *spdev;
	struct iommu_domain *domain;
	struct device *sdev;
	int ret, f0;

	ret = adbe_boot_mapping_size(adbe, iova, &boot_len);
	if (ret)
		return ret;
	/* Scratch images and aliases carry only the first plane. */
	len = PAGE_ALIGN(adbe->fb_size);
	if (iova < ADBE_DART_MIN_WINDOW || (u64)iova + boot_len > ADBE_BUS_LIMIT ||
	    !IS_ALIGNED(adbe->boot.start, PAGE_SIZE) ||
	    !IS_ALIGNED(iova, PAGE_SIZE)) {
		dev_warn(dev, "boot framebuffer at bus %#x leaves no IOVA window\n",
			 iova);
		return -ERANGE;
	}

	adbe->scanout_np = of_get_child_by_name(dev->of_node, "scanout");
	if (!adbe->scanout_np)
		return -ENODEV;

	ret = adbe_dart_map_windows(adbe);
	if (ret)
		return ret;
	adbe_dart_capture(adbe, "before-attach");

	ret = adbe_dart_bind(adbe);
	if (ret)
		return ret;

	spdev = of_platform_device_create(adbe->scanout_np, NULL, dev);
	if (!spdev)
		return -ENODEV;
	sdev = &spdev->dev;
	if (!device_iommu_mapped(sdev))
		of_dma_configure(sdev, adbe->scanout_np, true);
	if (!device_iommu_mapped(sdev)) {
		dev_err(dev, "scanout device has no display DART\n");
		return -ENODEV;
	}
	if (!sdev->iommu->attach_deferred)
		dev_err(dev, "display DART attached before the boot framebuffer was mapped\n");

	ret = dma_set_mask_and_coherent(sdev, DMA_BIT_MASK(32));
	if (ret)
		goto bypass;
	/* Allocations come from below the boot framebuffer. */
	sdev->bus_dma_limit = iova - 1;

	domain = iommu_get_domain_for_dev(sdev);
	if (!domain || (domain->type != IOMMU_DOMAIN_DMA &&
			domain->type != IOMMU_DOMAIN_DMA_FQ)) {
		ret = -ENODEV;
		goto bypass;
	}
	ret = iommu_map(domain, iova, adbe->boot.start, boot_len, IOMMU_READ,
			GFP_KERNEL);
	if (ret)
		goto bypass;
	if (adbe->boot_format == ADP_FORMAT_SPLIT_10BIT) {
		u32 second = adbe->boot_base1 & ~ADBE_ADDR_TAG;

		if (iommu_iova_to_phys(domain, second) !=
		    adbe->boot.start + (second - iova)) {
			ret = -EIO;
			goto bypass;
		}
	}
	if (iommu_iova_to_phys(domain, iova) != adbe->boot.start ||
	    iommu_iova_to_phys(domain, iova + boot_len - 1) !=
	    adbe->boot.start + boot_len - 1 || !adbe_boot_plane1_live(adbe)) {
		ret = -EIO;
		goto bypass;
	}

	adbe->boot_iova_len = boot_len;
	f0 = apple_dart_fault_count(&adbe->dart->dev);
	ret = dart_scanout_verify ?
	      adbe_dart_verify(adbe, sdev, domain, iova, len, f0) :
	      adbe_dart_verify_quiet(adbe, sdev, domain, iova, len, f0);
	if (ret)
		return ret;

	adbe->scanout = spdev;
	adbe->domain = domain;
	adbe->bus_offset = 0;
	drm_dev_set_dma_dev(&adbe->drm, sdev);
	dev_info(dev, "scanout through the display DART, boot framebuffer at %#x\n",
		 iova);

	return 0;

bypass:
	/* An unconfirmed boot base must retain its alias mappings and domain. */
	if ((readl(adbe->regs + ADP_BASE) & ~ADBE_ADDR_TAG) != iova ||
	    !adbe_boot_plane1_live(adbe)) {
		dev_err(dev, "display DART cannot restore boot scanout; leaving mappings alive\n");
		return -EIO;
	}
	/* The blocking domain of this DART is bypass, as iBoot left it. */
	if (adbe_dart_rollback(adbe, sdev))
		return -EIO;
	adbe_dart_capture(adbe, "after-verdict");
	return ret == -EIO ? -ENODEV : ret;
}

/*
 * Return the display DART to bypass with the pipe on the boot framebuffer,
 * the state iBoot leaves and the next kernel's probe checks for.
 */
static void adbe_dart_exit(struct adbe *adbe)
{
	u32 base;

	if (!adbe->scanout)
		return;

	cancel_delayed_work_sync(&adbe->hold_work);
	base = readl(adbe->regs + ADP_BASE);
	if (base != adbe->boot_base || !adbe_boot_plane1_live(adbe)) {
		dev_err(adbe->drm.dev,
			"pipe reads %#x, not the boot framebuffer: display DART left translating\n",
			base);
		return;
	}
	/* Let the frame in flight finish on the boot framebuffer. */
	msleep(2 * ADBE_FRAME_MS);
	if (adbe_dart_rollback(adbe, &adbe->scanout->dev))
		return;
	adbe_hold_release(adbe, true);
	adbe->scanout = NULL;
	dev_info(adbe->drm.dev, "display DART back in bypass\n");
}
#else
static int adbe_dart_init(struct adbe *adbe)
{
	return -EOPNOTSUPP;
}

static void adbe_dart_exit(struct adbe *adbe)
{
}
#endif

/* Check that the pipe runs as iBoot leaves it; reads only. */
static int adbe_adopt(struct adbe *adbe)
{
	struct device *dev = adbe->drm.dev;
	u32 base, stride, format, spds = 0, valid, layers, status;
	u16 frame;
	int ret;

	/* Only read where iOS reads it: an absent register may not answer. */
	if (adbe->hw->spds_version)
		spds = readl(adbe->regs + ADP_SPDS);
	format = readl(adbe->regs + ADP_FORMAT) & ~ADP_FORMAT_FLAGS;
	valid = readl(adbe->regs + ADP_VALID);
	layers = readl(adbe->regs + ADP_LAYERS);
	status = readl(adbe->regs + ADP_STATUS);
	if ((adbe->hw->spds_version &&
	     (spds & 0xffff) != adbe->hw->spds_version) ||
	    (format != 0xc6000 && format != 0xe4000) ||
	    !(valid & BIT(0)) || (layers & 0xf) != 1 ||
	    (status & ADP_ST_ERRORS))
		return dev_err_probe(dev, -ENODEV,
				     "pipe is not running as iBoot leaves it (spds %#x format %#x valid %#x layers %#x status %#x)\n",
				     spds, format, valid, layers, status);

	frame = readl(adbe->regs + ADP_FRAME);
	msleep(50);
	if ((u16)readl(adbe->regs + ADP_FRAME) == frame)
		return dev_err_probe(dev, -ENODEV,
				     "frame counter is not advancing\n");

	base = readl(adbe->regs + ADP_BASE);
	stride = readl(adbe->regs + ADP_STRIDE);
	/*
	 * With the display DART in bypass the plane base is the low half of
	 * the boot framebuffer's physical address. Anything else means the
	 * pipe reads through a translation this driver does not manage.
	 */
	if ((stride & ~ADBE_ADDR_TAG) != adbe->pitch ||
	    (base & ~ADBE_ADDR_TAG) != lower_32_bits(adbe->boot.start))
		return dev_err_probe(dev, -ENODEV,
				     "plane %#x/%#x is not the boot framebuffer %pa\n",
				     base, stride, &adbe->boot.start);

	ret = adbe_check_dart_bypass(adbe, base & ~ADBE_ADDR_TAG,
				     adbe->boot.start);
	if (ret)
		return ret;

	adbe->boot_base = base;
	adbe->boot_stride = stride;
	adbe->boot_format = readl(adbe->regs + ADP_FORMAT);
	adbe->boot_base1 = readl(adbe->regs + ADP_BASE + 4);
	adbe->boot_stride1 = readl(adbe->regs + ADP_STRIDE + 4);
	adbe->cur_base = base;
	adbe->cur_stride = stride;
	adbe->cur_format = adbe->boot_format;
	adbe->bus_offset = adbe->boot.start - (base & ~ADBE_ADDR_TAG);
	adbe->saved_inten = readl(adbe->regs + ADP_INTEN);
	if (adbe->hw->overlay) {
		adbe->boot_valid = valid & ~ADP_LAYER_EN(1);
		adbe->qos = ADBE_QOS(readl(adbe->regs + ADP_LAYER(0) + L_QOS));
		memset(adbe->coef_sent, ADBE_COEF_NONE, sizeof(adbe->coef_sent));
	}

	return 0;
}

static int adbe_modeset_init(struct adbe *adbe)
{
	struct drm_device *drm = &adbe->drm;
	int connector_type, ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.min_width = 32;
	drm->mode_config.min_height = 32;
	drm->mode_config.max_width = 4096;
	drm->mode_config.max_height = 4096;
	drm->mode_config.preferred_depth = 24;
	/* Write-combined buffers: CPU readback is slow. */
	drm->mode_config.prefer_shadow = 1;
	drm->mode_config.funcs = &adbe_mode_config_funcs;
	drm->mode_config.helper_private = &adbe_mode_config_helpers;

	ret = drm_universal_plane_init(drm, &adbe->plane, BIT(0),
				       &adbe_plane_funcs, adbe_formats,
				       adbe->full_layer ? ARRAY_SIZE(adbe_formats) : 1,
				       adbe_modifiers,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&adbe->plane, &adbe_plane_helper_funcs);

	/* Translated scanout tracks one layer's buffers only. */
	if (adbe->hw->overlay && !adbe->scanout) {
		ret = drm_universal_plane_init(drm, &adbe->overlay, BIT(0),
					       &adbe_plane_funcs, adbe_overlay_formats,
					       ARRAY_SIZE(adbe_overlay_formats),
					       adbe_modifiers,
					       DRM_PLANE_TYPE_OVERLAY, NULL);
		if (ret)
			return ret;
		drm_plane_helper_add(&adbe->overlay, &adbe_overlay_helper_funcs);
		ret = drm_plane_create_zpos_immutable_property(&adbe->plane, 0);
		if (!ret)
			ret = drm_plane_create_zpos_immutable_property(&adbe->overlay, 1);
		if (!ret)
			ret = drm_plane_create_blend_mode_property(&adbe->overlay,
								   BIT(DRM_MODE_BLEND_PREMULTI) |
								   BIT(DRM_MODE_BLEND_COVERAGE));
		if (!ret)
			ret = drm_plane_create_color_properties(&adbe->overlay,
								BIT(DRM_COLOR_YCBCR_BT601) |
								BIT(DRM_COLOR_YCBCR_BT709),
								BIT(DRM_COLOR_YCBCR_LIMITED_RANGE) |
								BIT(DRM_COLOR_YCBCR_FULL_RANGE),
								DRM_COLOR_YCBCR_BT601,
								DRM_COLOR_YCBCR_LIMITED_RANGE);
		if (ret)
			return ret;
	}

	ret = drmm_crtc_init_with_planes(drm, &adbe->crtc, &adbe->plane, NULL,
					 &adbe_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&adbe->crtc, &adbe_crtc_helper_funcs);
	if (adbe->prc) {
		ret = drm_mode_crtc_set_gamma_size(&adbe->crtc, PRC_LUT_SIZE);
		if (ret)
			return ret;
	}
	if (adbe->prc || adbe->has_cm)
		drm_crtc_enable_color_mgmt(&adbe->crtc, 0, adbe->has_cm,
					   adbe->prc ? PRC_LUT_SIZE : 0);

	ret = drmm_encoder_init(drm, &adbe->encoder, NULL,
				DRM_MODE_ENCODER_NONE, NULL);
	if (ret)
		return ret;
	adbe->encoder.possible_crtcs = drm_crtc_mask(&adbe->crtc);

	connector_type = adbe->hw->connector_type;
	if (of_property_match_string(drm->dev->of_node, "reg-names", "dp") >= 0)
		connector_type = DRM_MODE_CONNECTOR_eDP;
	ret = drmm_connector_init(drm, &adbe->connector, &adbe_connector_funcs,
				  connector_type, NULL);
	if (ret)
		return ret;
	drm_connector_helper_add(&adbe->connector, &adbe_connector_helper_funcs);
	ret = drm_connector_attach_encoder(&adbe->connector, &adbe->encoder);
	if (ret)
		return ret;

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;
	drm_mode_config_reset(drm);

	return 0;
}

static struct adbe *aux_to_adbe(struct drm_dp_aux *aux)
{
	return container_of(aux, struct adbe, aux);
}

/*
 * One native AUX transaction, the transfer hook of the shared DP helpers,
 * which do the retries. The request nibble is the DisplayPort request code.
 */
static ssize_t adbe_aux_transfer(struct drm_dp_aux *aux,
				 struct drm_dp_aux_msg *msg)
{
	struct adbe *adbe = aux_to_adbe(aux);
	void __iomem *dp = adbe->dp;
	size_t i, len = msg->size;
	u8 *buf = msg->buffer;
	u32 ctl, mask, st, status;
	int ret;

	if (msg->request != DP_AUX_NATIVE_READ &&
	    msg->request != DP_AUX_NATIVE_WRITE)
		return -EOPNOTSUPP;
	if (!len || len > DP_AUX_MAX_PAYLOAD_BYTES)
		return -EINVAL;

	writel(len - 1, dp + DPTX_AUX_LEN);
	writel(msg->address & 0xff, dp + DPTX_AUX_ADDR_7_0);
	writel((msg->address >> 8) & 0xff, dp + DPTX_AUX_ADDR_15_8);
	writel(FIELD_PREP(DPTX_AUX_REQUEST, msg->request) |
	       ((msg->address >> 16) & 0xf), dp + DPTX_AUX_ADDR_19_16);
	ctl = readl(dp + DPTX_AUX_CTL_2) & ~(DPTX_AUX_ADDR_ONLY | DPTX_AUX_EN);
	writel(ctl, dp + DPTX_AUX_CTL_2);
	writel(DPTX_AUX_BUF_CLR, dp + DPTX_AUX_BUF_CTL);
	if (msg->request == DP_AUX_NATIVE_WRITE)
		for (i = 0; i < len; i++)
			writel(buf[i], dp + DPTX_AUX_DATA(i));

	writel(DPTX_INT_RPLY | DPTX_INT_AUX_ERR, dp + DPTX_INT_STA);
	mask = readl(dp + DPTX_INT_STA_MASK);
	writel(mask | DPTX_INT_RPLY | DPTX_INT_AUX_ERR, dp + DPTX_INT_STA_MASK);
	writel(ctl | DPTX_AUX_EN, dp + DPTX_AUX_CTL_2);
	ret = readl_poll_timeout(dp + DPTX_INT_STA, st,
				 st & (DPTX_INT_RPLY | DPTX_INT_AUX_ERR), 20,
				 DPTX_AUX_WAIT_US);
	writel(st & (DPTX_INT_RPLY | DPTX_INT_AUX_ERR), dp + DPTX_INT_STA);
	writel(mask, dp + DPTX_INT_STA_MASK);

	if (ret || (st & DPTX_INT_AUX_ERR)) {
		/* iOS drops AUX_EN itself after a failed transaction. */
		writel(readl(dp + DPTX_AUX_CTL_2) & ~DPTX_AUX_EN,
		       dp + DPTX_AUX_CTL_2);
		status = readl(dp + DPTX_AUX_CH_STA) & DPTX_AUX_STATUS;
		dev_dbg(adbe->drm.dev,
			"AUX %#x at %#x: %s, AUX_CH_STA %#x AUX_RX_COMM %#x\n",
			msg->request, msg->address, ret ? "no reply" : "error",
			status, readl(dp + DPTX_AUX_RX_COMM));
		if (ret || status == DPTX_AUX_STATUS_TIMEOUT)
			return -ETIMEDOUT;
		if (status == DPTX_AUX_STATUS_NACK ||
		    status == DPTX_AUX_STATUS_NACK_M) {
			msg->reply = DP_AUX_NATIVE_REPLY_NACK;
			return 0;
		}
		return -EIO;
	}

	if (msg->request == DP_AUX_NATIVE_READ) {
		len = min_t(size_t, len, FIELD_GET(DPTX_AUX_BUF_COUNT,
						   readl(dp + DPTX_AUX_BUF_CTL)));
		for (i = 0; i < len; i++)
			buf[i] = readl(dp + DPTX_AUX_DATA(i));
	}
	msg->reply = DP_AUX_NATIVE_REPLY_ACK;

	return len;
}

/*
 * The transmitter's scrambler seed mode. The sink must match it: a mismatch
 * still trains and locks, but every scrambled pixel is noise.
 */
static u8 adbe_source_assr(struct adbe *adbe)
{
	return readl(adbe->dp + DPTX_ASSR) & DPTX_ASSR_EN ?
	       DP_ALTERNATE_SCRAMBLER_RESET_ENABLE : 0;
}

static unsigned int adbe_link_lanes(struct adbe *adbe)
{
	return adbe->link_cfg[DP_LANE_COUNT_SET - DP_LINK_BW_SET] &
	       DP_LANE_COUNT_MASK;
}

/* The sink reports clock recovery, equalisation, symbol lock and alignment. */
static int adbe_link_trained(struct adbe *adbe)
{
	unsigned int lanes = adbe_link_lanes(adbe);
	u8 status[DP_LINK_STATUS_SIZE];
	int ret;

	ret = drm_dp_dpcd_read_link_status(&adbe->aux, status);
	if (ret)
		return ret;
	if (!drm_dp_clock_recovery_ok(status, lanes) ||
	    !drm_dp_channel_eq_ok(status, lanes)) {
		dev_dbg(adbe->drm.dev, "eDP lane status %*ph\n",
			DP_LINK_STATUS_SIZE, status);
		return -EIO;
	}

	return 0;
}

/*
 * Train the link again with the configuration the boot loader left, as iOS
 * does on every wake (its event log: TrainLink, 4 lanes, RBR, enhanced
 * framing, Fast, no downspread, swing 0 / pre-emphasis 0; ASSR on). The
 * sink advertises NO_AUX_HANDSHAKE_LINK_TRAINING, so the source sends TPS1
 * then TPS2 for a fixed time and the sink locks without AUX handshakes; the
 * shared DP helpers have no sequence for that, so it is done here. The
 * transmitter's own link rate, lane count and drive levels are as the boot
 * loader set them and are not touched.
 */
static int adbe_link_train(struct adbe *adbe)
{
	struct drm_dp_aux *aux = &adbe->aux;
	unsigned int lanes = adbe_link_lanes(adbe);
	const u8 *cfg = adbe->link_cfg;
	u8 tps[1 + 4] = { 0 };
	u32 ptn;
	int ret;

	ptn = readl(adbe->dp + DPTX_TRAINING_PTN);
	if (ptn & DPTX_TRAINING_PTN_MASK) {
		dev_warn(adbe->drm.dev,
			 "eDP transmitter left in training pattern %#x\n", ptn);
		ptn &= ~(DPTX_TRAINING_PTN_MASK | DPTX_TRAINING_NO_SCRAMBLE);
	}

	ret = drm_dp_link_power_up(aux, adbe->dpcd_caps[DP_DPCD_REV]);
	if (!ret)
		ret = drm_dp_dpcd_write_byte(aux, DP_EDP_CONFIGURATION_SET,
				(cfg[DP_EDP_CONFIGURATION_SET - DP_LINK_BW_SET] &
				 ~DP_ALTERNATE_SCRAMBLER_RESET_ENABLE) |
				adbe_source_assr(adbe));
	if (!ret)
		ret = drm_dp_dpcd_write_byte(aux, DP_DOWNSPREAD_CTRL,
				cfg[DP_DOWNSPREAD_CTRL - DP_LINK_BW_SET]);
	if (!ret)
		ret = drm_dp_dpcd_write_byte(aux, DP_LINK_BW_SET, cfg[0]);
	if (!ret)
		ret = drm_dp_dpcd_write_byte(aux, DP_LANE_COUNT_SET,
				cfg[DP_LANE_COUNT_SET - DP_LINK_BW_SET]);
	if (ret) {
		dev_err(adbe->drm.dev, "eDP link configuration failed: %d\n", ret);
		return ret;
	}

	writel(ptn | DPTX_TRAINING_NO_SCRAMBLE | DP_TRAINING_PATTERN_1,
	       adbe->dp + DPTX_TRAINING_PTN);
	tps[0] = DP_TRAINING_PATTERN_1 | DP_LINK_SCRAMBLING_DISABLE;
	ret = drm_dp_dpcd_write_data(aux, DP_TRAINING_PATTERN_SET, tps,
				     1 + lanes);
	usleep_range(ADBE_TPS_US, 2 * ADBE_TPS_US);
	if (!ret) {
		writel(ptn | DPTX_TRAINING_NO_SCRAMBLE | DP_TRAINING_PATTERN_2,
		       adbe->dp + DPTX_TRAINING_PTN);
		tps[0] = DP_TRAINING_PATTERN_2 | DP_LINK_SCRAMBLING_DISABLE;
		ret = drm_dp_dpcd_write_data(aux, DP_TRAINING_PATTERN_SET, tps,
					     1 + lanes);
		usleep_range(ADBE_TPS_US, 2 * ADBE_TPS_US);
	}
	/* Back to the normal (scrambled) stream whatever happened. */
	writel(ptn, adbe->dp + DPTX_TRAINING_PTN);
	if (!ret)
		ret = drm_dp_dpcd_write_byte(aux, DP_TRAINING_PATTERN_SET,
					     DP_TRAINING_PATTERN_DISABLE);
	if (!ret)
		ret = adbe_link_trained(adbe);
	if (ret)
		dev_err(adbe->drm.dev, "eDP link training failed: %d\n", ret);

	return ret;
}

/*
 * Under panel_lock: the backlight the "backlight" phandle names. False while
 * it has not registered yet. Boards without a panel supply (the MIPI DSI
 * panels) have one too, so this does not depend on the DisplayPort window.
 */
static bool adbe_backlight_find(struct adbe *adbe)
{
	struct device *dev = adbe->drm.dev;
	struct device_node *np;

	if (adbe->bl_link)
		return true;
	np = of_parse_phandle(dev->of_node, "backlight", 0);
	if (!np)
		return true;
	adbe->backlight = of_find_backlight_by_node(np);
	of_node_put(np);
	if (!adbe->backlight)
		return false;
	adbe->bl_link = device_link_add(&adbe->backlight->dev, dev,
					DL_FLAG_STATELESS);
	if (!adbe->bl_link) {
		dev_warn(dev, "cannot order the backlight after the panel\n");
		put_device(&adbe->backlight->dev);
		adbe->backlight = NULL;
		return false;
	}
	return true;
}

/*
 * Look up the panel supply and the backlight once, before the first sleep,
 * and order system sleep: the display pipe suspends before the PMU GPIO
 * (behind I2C) and resumes after it, and the backlight resumes only after
 * the pipe has brought the panel back.
 */
static void adbe_panel_attach(struct adbe *adbe)
{
	struct device *dev = adbe->drm.dev;
	struct gpio_desc *ldo;

	if (adbe->panel_ready || !adbe->dp)
		return;

	if (!adbe->lcd_ldo) {
		ldo = devm_gpiod_get(dev, "apple,lcd-ldo", GPIOD_ASIS);
		if (IS_ERR(ldo)) {
			if (PTR_ERR(ldo) == -EPROBE_DEFER)
				return;	/* the PMU is not there yet: next sleep */
			dev_warn(dev, "no panel supply (%pe): panel stays on in sleep\n",
				 ldo);
			adbe->dp = NULL;
			return;
		}
		adbe->lcd_ldo = ldo;
	}
	if (!adbe->ldo_link) {
		adbe->ldo_link = device_link_add(dev,
			gpio_device_to_device(gpiod_to_gpio_device(adbe->lcd_ldo)),
			DL_FLAG_STATELESS);
		if (!adbe->ldo_link) {
			dev_warn(dev, "cannot order sleep against the panel supply\n");
			return;
		}
	}

	if (!adbe_backlight_find(adbe))
		return;	/* not registered yet: next sleep */
	adbe->panel_ready = true;
}

static void adbe_panel_detach(void *data)
{
	struct adbe *adbe = data;

	if (adbe->bl_link)
		device_link_del(adbe->bl_link);
	if (adbe->backlight)
		put_device(&adbe->backlight->dev);
	if (adbe->ldo_link)
		device_link_del(adbe->ldo_link);
}

static int adbe_pm_notify(struct notifier_block *nb, unsigned long action,
			  void *data)
{
	struct adbe *adbe = container_of(nb, struct adbe, pm_nb);

	if (action == PM_SUSPEND_PREPARE) {
		mutex_lock(&adbe->panel_lock);
		adbe_panel_attach(adbe);
		mutex_unlock(&adbe->panel_lock);
	}

	return NOTIFY_DONE;
}

static void adbe_pm_notify_remove(void *data)
{
	struct adbe *adbe = data;

	unregister_pm_notifier(&adbe->pm_nb);
}

/*
 * Before the supply goes off, everything the wake needs must already work
 * on the live link: AUX, the sink's capabilities and its trained link
 * configuration, the lane status check, and a supply that reads on. Any
 * miss keeps the panel on for this sleep.
 */
static const char *adbe_panel_gate(struct adbe *adbe)
{
	u8 caps[DP_RECEIVER_CAP_SIZE], cfg[ADBE_LINK_CFG_LEN];
	unsigned int lanes;

	if (adbe->panel_lost)
		return "a wake did not bring it back earlier";
	if (gpiod_get_direction(adbe->lcd_ldo) != GPIO_LINE_DIRECTION_OUT)
		return "lcd_ldo is not an output";
	if (gpiod_get_value_cansleep(adbe->lcd_ldo) != 1)
		return "lcd_ldo does not read on";
	if (readl(adbe->dp + DPTX_TRAINING_PTN) & DPTX_TRAINING_PTN_MASK)
		return "the transmitter is sending a training pattern";
	if (drm_dp_read_dpcd_caps(&adbe->aux, caps))
		return "AUX read of the receiver capabilities failed";
	if (!(caps[DP_MAX_LANE_COUNT] & DP_MAX_LANE_COUNT_MASK))
		return "the receiver capabilities read back empty";
	if (!(caps[DP_MAX_DOWNSPREAD] & DP_NO_AUX_HANDSHAKE_LINK_TRAINING))
		return "the sink needs handshake link training";
	if (adbe->dpcd_caps[DP_DPCD_REV] &&
	    memcmp(caps, adbe->dpcd_caps, sizeof(caps)))
		return "the receiver capabilities changed";
	if (drm_dp_dpcd_read_data(&adbe->aux, DP_LINK_BW_SET, cfg, sizeof(cfg)))
		return "AUX read of the link configuration failed";
	lanes = cfg[DP_LANE_COUNT_SET - DP_LINK_BW_SET] & DP_LANE_COUNT_MASK;
	if (!cfg[0] || !lanes || lanes > 4)
		return "the sink reports no trained link";
	if ((cfg[DP_EDP_CONFIGURATION_SET - DP_LINK_BW_SET] &
	     DP_ALTERNATE_SCRAMBLER_RESET_ENABLE) != adbe_source_assr(adbe))
		return "the transmitter and the sink disagree on ASSR";

	memcpy(adbe->dpcd_caps, caps, sizeof(caps));
	memcpy(adbe->link_cfg, cfg, sizeof(cfg));
	if (adbe_link_trained(adbe))
		return "the live link does not read back as trained";

	return NULL;
}

static void adbe_panel_off(struct adbe *adbe)
{
	struct device *dev = adbe->drm.dev;
	const char *why;

	if (!adbe->dp || pm_suspend_target_state == PM_SUSPEND_ON)
		return;

	mutex_lock(&adbe->panel_lock);
	why = adbe->panel_ready ? adbe_panel_gate(adbe) :
				  "supply or backlight not found yet";
	if (why) {
		dev_dbg(dev, "panel stays on in sleep: %s\n", why);
		mutex_unlock(&adbe->panel_lock);
		return;
	}

	gpiod_set_value_cansleep(adbe->lcd_ldo, 0);
	if (gpiod_get_value_cansleep(adbe->lcd_ldo) != 0) {
		gpiod_set_value_cansleep(adbe->lcd_ldo, 1);
		dev_warn(dev, "lcd_ldo did not switch off: panel stays on in sleep\n");
		mutex_unlock(&adbe->panel_lock);
		return;
	}
	drm_dp_dpcd_set_powered(&adbe->aux, false);
	adbe->panel_off = true;
	adbe->panel_off_at = ktime_get_boottime();
	mutex_unlock(&adbe->panel_lock);
}

/* Supply on, wait for the sink, train. Returns 0 once the link reads trained. */
static int adbe_panel_power_up(struct adbe *adbe, ktime_t *on_at)
{
	struct device *dev = adbe->drm.dev;
	u8 caps[DP_RECEIVER_CAP_SIZE];
	s64 off_ms;
	u32 v;
	int ret, err;

	off_ms = ktime_ms_delta(ktime_get_boottime(), adbe->panel_off_at);
	if (off_ms < ADBE_PANEL_OFF_MIN_MS)
		msleep(ADBE_PANEL_OFF_MIN_MS - off_ms);

	gpiod_set_value_cansleep(adbe->lcd_ldo, 1);
	*on_at = ktime_get();
	if (gpiod_get_value_cansleep(adbe->lcd_ldo) != 1) {
		dev_err(dev, "lcd_ldo does not read on\n");
		return -EIO;
	}
	drm_dp_dpcd_set_powered(&adbe->aux, true);

	msleep(ADBE_PANEL_HPD_MS);
	ret = readl_poll_timeout(adbe->dp + DPTX_SYS_CTL_3, v,
				 v & DPTX_SYS_CTL_3_HPD, 1000,
				 ADBE_PANEL_HPD_WAIT_US);
	if (ret)
		dev_dbg(dev, "no eDP hot-plug detect (SYS_CTL_3 %#x), trying AUX\n",
			v);

	/* The TCON answers AUX once it is up; iOS reads the caps first too. */
	ret = read_poll_timeout(drm_dp_read_dpcd_caps, err, !err,
				10 * USEC_PER_MSEC, ADBE_PANEL_AUX_WAIT_US,
				false, &adbe->aux, caps);
	if (ret) {
		dev_err(dev, "eDP sink does not answer AUX: %d\n", err);
		return err;
	}
	if (!adbe->dpcd_caps[DP_DPCD_REV]) {
		u8 lanes = caps[DP_MAX_LANE_COUNT] & DP_LANE_COUNT_MASK;
		u8 rate = caps[DP_MAX_LINK_RATE];

		if (!lanes || lanes > 4 || !rate) {
			dev_err(dev, "eDP receiver capabilities invalid: %*ph\n",
				(int)sizeof(caps), caps);
			return -EIO;
		}
		memcpy(adbe->dpcd_caps, caps, sizeof(caps));
		memset(adbe->link_cfg, 0, sizeof(adbe->link_cfg));
		adbe->link_cfg[0] = min_t(u8, rate, DP_LINK_BW_1_62);
		adbe->link_cfg[DP_LANE_COUNT_SET - DP_LINK_BW_SET] = lanes |
			(caps[DP_MAX_LANE_COUNT] & DP_ENHANCED_FRAME_CAP ?
			 DP_LANE_COUNT_ENHANCED_FRAME_EN : 0);
		adbe->link_cfg[DP_EDP_CONFIGURATION_SET - DP_LINK_BW_SET] =
			adbe_source_assr(adbe);
		dev_info(dev, "eDP cold recovery: caps %*ph rate=%#x lanes=%u assr=%#x\n",
			 (int)sizeof(caps), caps, adbe->link_cfg[0], lanes,
			 adbe->link_cfg[DP_EDP_CONFIGURATION_SET - DP_LINK_BW_SET]);
	} else if (memcmp(caps, adbe->dpcd_caps, sizeof(caps))) {
		dev_err(dev, "eDP receiver capabilities %*ph differ from before sleep\n",
			(int)sizeof(caps), caps);
		return -EIO;
	}

	ret = adbe_link_train(adbe);
	if (ret && adbe->dpcd_caps[DP_MAX_LINK_RATE] >= DP_LINK_BW_2_7 &&
	    adbe->link_cfg[0] == DP_LINK_BW_1_62) {
		adbe->link_cfg[0] = DP_LINK_BW_2_7;
		ret = adbe_link_train(adbe);
		if (ret)
			adbe->link_cfg[0] = DP_LINK_BW_1_62;
	}
	if (ret)
		ret = adbe_link_train(adbe);

	return ret;
}

/*
 * Bring the panel back before the CRTC is restored: the pipe still shows the
 * black boot framebuffer while the link trains. A failed attempt switches
 * the supply off again and retries; after the last one the backlight is held
 * off, so the panel is never lit without a trained link.
 */
static void adbe_panel_on_locked(struct adbe *adbe)
{
	struct device *dev = adbe->drm.dev;
	ktime_t on_at = ktime_get();
	s64 lit_ms;
	unsigned int max_tries = ADBE_PANEL_TRIES;
	unsigned int tries;
	int ret = -EIO;

	if (!adbe->panel_off && !adbe->panel_lost)
		return;

	for (tries = 0; tries < max_tries; tries++) {
		if (tries || (!adbe->panel_off && adbe->panel_lost)) {
			gpiod_set_value_cansleep(adbe->lcd_ldo, 0);
			drm_dp_dpcd_set_powered(&adbe->aux, false);
			adbe->panel_off_at = ktime_get_boottime();
		}
		ret = adbe_panel_power_up(adbe, &on_at);
		if (!ret) {
			if (tries)
				dev_info(dev, "eDP panel woke on attempt %u/%u\n",
					 tries + 1, max_tries);
			break;
		}
		dev_warn(dev, "eDP panel wake attempt %u/%u failed (%d)\n",
			 tries + 1, max_tries, ret);
	}
	adbe->panel_off = false;

	if (ret) {
		/* Leave the supply on: a later wake or a reboot may still recover. */
		gpiod_set_value_cansleep(adbe->lcd_ldo, 1);
		drm_dp_dpcd_set_powered(&adbe->aux, true);
		adbe->panel_lost = true;
		if (adbe->backlight && !adbe->bl_held) {
			backlight_disable(adbe->backlight);
			adbe->bl_held = true;
		}
		dev_err(dev, "eDP panel did not come back after %u attempts: backlight held off\n",
			max_tries);
		return;
	}

	/* iOS lets the backlight on no earlier than 193 ms after the supply. */
	lit_ms = ktime_ms_delta(ktime_get(), on_at);
	if (lit_ms < ADBE_PANEL_BL_MS)
		msleep(ADBE_PANEL_BL_MS - lit_ms);
	if (adbe->bl_held) {
		backlight_enable(adbe->backlight);
		adbe->bl_held = false;
	} else if (adbe->backlight) {
		backlight_update_status(adbe->backlight);
	}
	adbe->panel_lost = false;
}

static void adbe_panel_on(struct adbe *adbe)
{
	mutex_lock(&adbe->panel_lock);
	adbe_panel_on_locked(adbe);
	mutex_unlock(&adbe->panel_lock);
}

/*
 * Whether the panel is dark at boot: its supply is off, or the sink reports
 * no trained link. A lit panel that only fails the sleep gate (a sink that
 * needs handshake training, an ASSR mismatch) is left alone, as before.
 */
static bool adbe_panel_dark(struct adbe *adbe)
{
	u8 cfg[ADBE_LINK_CFG_LEN], status[DP_LINK_STATUS_SIZE];
	unsigned int lanes;

	if (gpiod_get_value_cansleep(adbe->lcd_ldo) != 1)
		return true;
	if (drm_dp_dpcd_read_data(&adbe->aux, DP_LINK_BW_SET, cfg, sizeof(cfg)))
		return true;
	lanes = cfg[DP_LANE_COUNT_SET - DP_LINK_BW_SET] & DP_LANE_COUNT_MASK;
	if (!cfg[0] || !lanes || lanes > 4)
		return true;
	if (drm_dp_dpcd_read_link_status(&adbe->aux, status))
		return true;
	return !drm_dp_clock_recovery_ok(status, lanes) ||
	       !drm_dp_channel_eq_ok(status, lanes);
}

static void adbe_panel_boot_work(struct work_struct *work)
{
	struct adbe *adbe = container_of(to_delayed_work(work), struct adbe,
					 panel_work);
	struct device *dev = adbe->drm.dev;
	const char *why;

	mutex_lock(&adbe->panel_lock);
	adbe_panel_attach(adbe);
	if (!adbe->panel_ready) {
		if (adbe->dp && ++adbe->panel_attach_tries < 20)
			schedule_delayed_work(&adbe->panel_work,
					      msecs_to_jiffies(500));
		mutex_unlock(&adbe->panel_lock);
		return;
	}

	why = adbe_panel_gate(adbe);
	if (!why) {
		dev_info(dev, "eDP panel live at boot (rate=%#x lanes=%u)\n",
			 adbe->link_cfg[0], adbe_link_lanes(adbe));
		mutex_unlock(&adbe->panel_lock);
		return;
	}

	if (!adbe_panel_dark(adbe)) {
		dev_dbg(dev, "eDP panel lit at boot, panel stays on in sleep: %s\n",
			why);
		mutex_unlock(&adbe->panel_lock);
		return;
	}

	dev_warn(dev, "eDP panel not trained at boot (%s): retrying power-up\n",
		 why);
	adbe->panel_lost = true;
	adbe_panel_on_locked(adbe);
	mutex_unlock(&adbe->panel_lock);
}

/*
 * Powering disp0 or dp off resets the pipe and the eDP link, which this
 * driver cannot bring back. Hold every listed domain while bound.
 */
static int adbe_power_init(struct device *dev)
{
	struct dev_pm_domain_list *pd_list;
	int ret;

	/* The driver core attaches a single domain itself. */
	if (!dev->pm_domain) {
		ret = devm_pm_domain_attach_list(dev, NULL, &pd_list);
		if (ret < 0)
			return ret;
	}
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	return pm_runtime_resume_and_get(dev);
}

static void adbe_power_put(void *data)
{
	pm_runtime_put_noidle(data);
}

static int adbe_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *fb_np, *scanout;
	struct adbe *adbe;
	bool want;
	int irq, ret;

	adbe = devm_drm_dev_alloc(dev, &adbe_drm_driver, struct adbe, drm);
	if (IS_ERR(adbe))
		return PTR_ERR(adbe);
	platform_set_drvdata(pdev, adbe);
	adbe->hw = of_device_get_match_data(dev);
	if (!adbe->hw)
		return -ENODEV;
	timer_setup(&adbe->flip_timer, adbe_flip_timeout, 0);
	spin_lock_init(&adbe->hold_lock);
	INIT_DELAYED_WORK(&adbe->hold_work, adbe_hold_work);
	mutex_init(&adbe->panel_lock);
	INIT_DELAYED_WORK(&adbe->panel_work, adbe_panel_boot_work);

	adbe->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(adbe->regs))
		return PTR_ERR(adbe->regs);
	ret = adbe_color_probe(adbe, pdev);
	if (ret)
		return ret;
	adbe->dsi_panel_node = of_parse_phandle(dev->of_node, "apple,panel", 0);
	if (adbe->dsi_panel_node) {
		struct platform_device *panel;
		struct device_link *link;

		ret = devm_add_action_or_reset(dev, adbe_put_node, adbe->dsi_panel_node);
		if (ret)
			return ret;

		/*
		 * ADBE calls the panel during modeset suspend and resume.
		 * Order it against the panel, whose regulator consumer link
		 * in turn orders it against Chestnut and its I2C controller.
		 * This also puts the panel's kexec handoff after ours.
		 */
		panel = of_find_device_by_node(adbe->dsi_panel_node);
		if (!panel)
			return -EPROBE_DEFER;
		link = device_link_add(dev, &panel->dev, DL_FLAG_STATELESS);
		put_device(&panel->dev);
		if (!link)
			return dev_err_probe(dev, -EINVAL, "cannot order panel sleep\n");
		ret = devm_add_action_or_reset(dev, adbe_panel_unlink, link);
		if (ret)
			return ret;
	}

	/*
	 * With a panel supply, the panel goes off in system sleep and the
	 * DisplayPort transmitter's AUX channel brings it back on wake.
	 */
	if (of_property_present(dev->of_node, "apple,lcd-ldo-gpios")) {
		adbe->dp = devm_platform_ioremap_resource_byname(pdev, "dp");
		if (IS_ERR(adbe->dp)) {
			dev_warn(dev, "no DisplayPort transmitter window (%pe): panel stays on in sleep\n",
				 adbe->dp);
			adbe->dp = NULL;
		} else {
			adbe->aux.name = "adbe eDP";
			adbe->aux.dev = dev;
			adbe->aux.drm_dev = &adbe->drm;
			adbe->aux.transfer = adbe_aux_transfer;
			drm_dp_aux_init(&adbe->aux);
		}
	}

	ret = adbe_power_init(dev);
	if (ret)
		return dev_err_probe(dev, ret, "cannot hold the power domains\n");
	ret = devm_add_action_or_reset(dev, adbe_power_put, dev);
	if (ret)
		return ret;

	fb_np = adbe_find_boot_fb(adbe);
	if (IS_ERR(fb_np))
		return dev_err_probe(dev, PTR_ERR(fb_np),
				     "no supported boot framebuffer\n");

	ret = adbe_adopt(adbe);
	if (ret)
		goto put_fb;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(36));
	if (ret)
		goto put_fb;

	adbe->boot_va = devm_ioremap_wc(dev, adbe->boot.start, adbe->fb_size);
	if (!adbe->boot_va) {
		ret = -ENOMEM;
		goto put_fb;
	}

	/* Before any allocation: buffers then come from the DART's domain. */
	scanout = of_get_child_by_name(dev->of_node, "scanout");
	want = dart_scanout_req >= 0 ? dart_scanout_req :
	       of_property_read_bool(scanout, "apple,dart-scanout-default");
	of_node_put(scanout);

	dart_scanout = false;
	if (scanout && want) {
		ret = adbe_dart_init(adbe);
		if (ret == -EIO)
			goto put_fb;	/* unknown DART state: leave it to simpledrm */
		if (ret)
			dev_warn(dev, "translated scanout unavailable (%d), using bypass\n", ret);
		dart_scanout = !ret;
	}

	ret = adbe_modeset_init(adbe);
	if (ret)
		goto put_fb;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0) {
		ret = irq;
		goto put_fb;
	}
	/* No packet of ours yet: a latched completion is not ours. */
	writel(ADP_ST_DONE, adbe->regs + ADP_STATUS);
	ret = devm_request_irq(dev, irq, adbe_irq, 0, dev_name(dev), adbe);
	if (ret)
		goto put_fb;

	/* From here on simpledrm is gone; the pipe still shows its buffer. */
	ret = adbe_take_boot_fb(adbe, fb_np);
	of_node_put(fb_np);
	if (ret) {
		adbe_dart_exit(adbe);
		return dev_err_probe(dev, ret,
				     "cannot take over the boot framebuffer\n");
	}

	ret = drm_dev_register(&adbe->drm, 0);
	if (ret) {
		adbe_dart_exit(adbe);
		return ret;
	}

	if (adbe->dp) {
		ret = devm_add_action(dev, adbe_panel_detach, adbe);
		if (!ret) {
			adbe->pm_nb.notifier_call = adbe_pm_notify;
			ret = register_pm_notifier(&adbe->pm_nb);
			if (!ret)
				ret = devm_add_action_or_reset(dev,
							       adbe_pm_notify_remove,
							       adbe);
		}
		if (ret) {
			dev_warn(dev, "panel stays on in sleep: %d\n", ret);
			adbe->dp = NULL;
		} else {
			schedule_delayed_work(&adbe->panel_work,
					      msecs_to_jiffies(1500));
		}
	}

	drm_client_setup(&adbe->drm, NULL);

	return 0;

put_fb:
	/* Nothing was flipped yet: the pipe is still on the boot framebuffer. */
	adbe_dart_exit(adbe);
	of_node_put(fb_np);
	return ret;
}

static void adbe_remove(struct platform_device *pdev)
{
	struct adbe *adbe = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&adbe->panel_work);
	drm_dev_unplug(&adbe->drm);
	drm_atomic_helper_shutdown(&adbe->drm);
	timer_delete_sync(&adbe->flip_timer);
	if (adbe->scanout)
		adbe_park(adbe);
	adbe_dart_exit(adbe);
	writel(adbe->saved_inten, adbe->regs + ADP_INTEN);
}

static void adbe_shutdown(struct platform_device *pdev)
{
	struct adbe *adbe = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&adbe->panel_work);
	drm_atomic_helper_shutdown(&adbe->drm);
	if (adbe->scanout) {
		timer_delete_sync(&adbe->flip_timer);
		adbe_park(adbe);
	}
	/* A kexec'd kernel then finds the pipe as iBoot leaves it. */
	adbe_dart_exit(adbe);
	writel(adbe->saved_inten, adbe->regs + ADP_INTEN);
}

/*
 * With the panel off, the pipe would still read the black boot framebuffer
 * from DRAM on every frame, about 750 MB/s at 1536x2048 and 60 Hz. Clearing
 * layer 0's enable in ADP_VALID stops the fetch while the timing generator
 * runs on, and the enable comes back on wake before the panel's supply.
 * The change goes through the parameter FIFO, so it lands on a frame
 * boundary: written directly, re-enabling the layer mid-frame sets
 * OutUnder. On an iPad Air 2 (J82), awake with the backlight off, the
 * layer disabled this way drew about 44 mA less from the battery.
 */
static void adbe_fetch_set(struct adbe *adbe, bool on)
{
	u32 valid = readl(adbe->regs + ADP_VALID), want, v, words[2];
	unsigned long flags;

	want = on ? valid | ADP_LAYER_EN(0) : valid & ~ADP_LAYER_EN(0);
	if (want != valid && !adbe_fifo_wait_ready(adbe)) {
		adbe_pkt_add(words, 0, ADP_VALID, want);
		spin_lock_irqsave(&adbe->drm.event_lock, flags);
		adbe_pkt_push(adbe, words, ARRAY_SIZE(words));
		spin_unlock_irqrestore(&adbe->drm.event_lock, flags);
		if (readl_poll_timeout(adbe->regs + ADP_VALID, v, v == want,
				       1000, ADBE_PARK_WAIT_US)) {
			dev_dbg(adbe->drm.dev,
				"layer enable packet not applied, writing ADP_VALID\n");
			writel(want, adbe->regs + ADP_VALID);
		}
	} else if (want != valid) {
		writel(want, adbe->regs + ADP_VALID);
	}
	adbe->fetch_off = !on;
}

static int adbe_suspend(struct device *dev)
{
	struct adbe *adbe = dev_get_drvdata(dev);
	int ret;

	ret = drm_mode_config_helper_suspend(&adbe->drm);
	if (ret)
		return ret;
	/* The pipe now shows the black boot framebuffer. */
	adbe_panel_off(adbe);
	if (adbe->panel_off)
		adbe_fetch_set(adbe, false);

	return 0;
}

static int adbe_resume(struct device *dev)
{
	struct adbe *adbe = dev_get_drvdata(dev);

	if (adbe->fetch_off)
		adbe_fetch_set(adbe, true);
	adbe_panel_on(adbe);

	return drm_mode_config_helper_resume(&adbe->drm);
}

static DEFINE_SIMPLE_DEV_PM_OPS(adbe_pm_ops, adbe_suspend, adbe_resume);

static const struct of_device_id adbe_of_match[] = {
	{ .compatible = "apple,t7000-display-pipe", .data = &adbe_hw_t7000 },
	{ .compatible = "apple,t8010-display-pipe", .data = &adbe_hw_t8010 },
	{ .compatible = "apple,s8000-display-pipe", .data = &adbe_hw_s8000 },
	{ .compatible = "apple,s8001-display-pipe", .data = &adbe_hw_s8001 },
	{ }
};
MODULE_DEVICE_TABLE(of, adbe_of_match);

static struct platform_driver adbe_platform_driver = {
	.probe = adbe_probe,
	.remove = adbe_remove,
	.shutdown = adbe_shutdown,
	.driver = {
		.name = "apple-adbe",
		.of_match_table = adbe_of_match,
		.pm = pm_sleep_ptr(&adbe_pm_ops),
	},
};
module_platform_driver(adbe_platform_driver);

MODULE_DESCRIPTION("DRM driver for the Apple A8, A9 and A10 display pipe");
MODULE_AUTHOR("Berkay Kösebay <brkosebay@users.noreply.github.com>");
MODULE_LICENSE("GPL");
