// SPDX-License-Identifier: GPL-2.0-only
/*
 * DRM/KMS driver for the Apple A11 (T8015) display pipe, disp0.
 *
 * The boot loader leaves the MIPI DSI link, the panel, the timing generator
 * and the first layer pipe running. This driver adopts that mode and never
 * programs timings, clocks or the link. It offers one primary plane.
 *
 * iBoot's layer holds linear light in Apple's extended range, and the pipe
 * behind it encodes for the panel. The layer pipe has its own colour stage
 * (a matrix, a lookup table per channel, another matrix) that iBoot leaves
 * bypassed; iOS fills the table with the sRGB curve and decodes ordinary
 * sRGB layers with it. So does this driver: the plane takes XRGB8888, shown
 * through the sRGB table, and the boot layer's format and colour stage come
 * back whenever the boot framebuffer is shown again. With srgb=0 the plane
 * takes the boot layer's own format instead, unconverted.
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
/* RGB, plane count, pixel size, layout and two options for YCbCr. */
#define GP_FORMAT_PIXEL		GENMASK(29, 21)
/* iOS sets both for every RGB layer; iBoot's layer has only bit 22. */
#define GP_FORMAT_RGB		GENMASK(22, 21)
#define GP_FORMAT_SIZE		GENMASK(25, 24)
#define GP_FORMAT_SIZE_32	1
#define GP_FORMAT_LAYOUT	GENMASK(27, 26)
#define GP_FORMAT_LAYOUT_8888	1
#define GP_BASE			0x20
#define GP_STRIDE		0x28
#define GP_SRC_SIZE		0x38	/* width << 16 | height */
/* The colour stage: a set bit bypasses that step, bit 0 all of them. */
#define GP_COLOR		0xb0
#define GP_COLOR_BYPASS		BIT(0)
#define GP_COLOR_CSC_IN_OFF	BIT(4)
#define GP_COLOR_LUT_OFF	BIT(8)
#define GP_COLOR_CSC_OUT_OFF	BIT(12)
#define GP_COLOR_SRGB		(GP_COLOR_CSC_IN_OFF | GP_COLOR_CSC_OUT_OFF)
#define GP_LUT(ch)		(0x4000 + 0x808 * (ch))
#define GP_LUT_CHANNELS		3
#define GP_LUT_ENTRIES		514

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

static bool srgb = true;
module_param(srgb, bool, 0444);
MODULE_PARM_DESC(srgb,
		 "Offer XRGB8888 shown through the pipe's sRGB table (default: on; off offers the boot layer's format)");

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
	u32 boot_format[H10P_BANKS];
	u32 boot_color[H10P_BANKS];

	/* The plane's format; with srgb, its layer format word. */
	u32 plane_format;
	bool srgb;
	u32 srgb_format;
	/* Under drm.event_lock: the layer is in the plane's format. */
	bool layer_srgb;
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

/*
 * The sRGB transfer function, from code value to linear light, as iOS
 * computes it for a layer's table: entry i for code value i / 512, the last
 * one for 1.125, as unsigned fractions of 2^24 - 1. Generated with
 * min(round(eotf(x) * 0xffffff), 0x7fffffff), where eotf(x) is x / 12.92 up
 * to 0.04045 and ((x + 0.055) / 1.055)^2.4 above.
 */
static const u32 h10p_srgb_lut[GP_LUT_ENTRIES] = {
	0x0000000, 0x00009e8, 0x00013d0, 0x0001db9, 0x00027a1, 0x0003189,
	0x0003b71, 0x000455a, 0x0004f42, 0x000592a, 0x0006312, 0x0006cfa,
	0x00076e3, 0x00080cb, 0x0008ab3, 0x000949b, 0x0009e84, 0x000a86c,
	0x000b254, 0x000bc3c, 0x000c624, 0x000d01c, 0x000da6a, 0x000e503,
	0x000efe7, 0x000fb17, 0x0010693, 0x001125d, 0x0011e74, 0x0012ad9,
	0x001378c, 0x001448f, 0x00151e2, 0x0015f85, 0x0016d78, 0x0017bbe,
	0x0018a55, 0x001993e, 0x001a87a, 0x001b80a, 0x001c7ee, 0x001d826,
	0x001e8b3, 0x001f995, 0x0020acd, 0x0021c5c, 0x0022e42, 0x002407e,
	0x0025313, 0x0026600, 0x0027945, 0x0028ce4, 0x002a0dc, 0x002b52e,
	0x002c9db, 0x002dee3, 0x002f446, 0x0030a06, 0x0032021, 0x0033699,
	0x0034d6e, 0x00364a1, 0x0037c32, 0x0039421, 0x003ac6f, 0x003c51c,
	0x003de29, 0x003f796, 0x0041163, 0x0042b92, 0x0044621, 0x0046113,
	0x0047c66, 0x004981c, 0x004b434, 0x004d0b0, 0x004ed90, 0x0050ad3,
	0x005287b, 0x0054688, 0x00564fa, 0x00583d1, 0x005a30f, 0x005c2b2,
	0x005e2bd, 0x006032e, 0x0062407, 0x0064547, 0x00666f0, 0x0068901,
	0x006ab7b, 0x006ce5e, 0x006f1aa, 0x0071561, 0x0073982, 0x0075e0d,
	0x0078303, 0x007a865, 0x007ce32, 0x007f46c, 0x0081b11, 0x0084223,
	0x00869a3, 0x008918f, 0x008b9ea, 0x008e2b2, 0x0090be9, 0x009358e,
	0x0095fa2, 0x0098a26, 0x009b519, 0x009e07d, 0x00a0c50, 0x00a3895,
	0x00a654a, 0x00a9270, 0x00ac008, 0x00aee12, 0x00b1c8e, 0x00b4b7d,
	0x00b7adf, 0x00baab4, 0x00bdafc, 0x00c0bb8, 0x00c3ce8, 0x00c6e8c,
	0x00ca0a5, 0x00cd334, 0x00d0637, 0x00d39b0, 0x00d6d9f, 0x00da204,
	0x00dd6e0, 0x00e0c33, 0x00e41fc, 0x00e783d, 0x00eaef6, 0x00ee626,
	0x00f1dcf, 0x00f55f1, 0x00f8e8b, 0x00fc79f, 0x010012c, 0x0103b32,
	0x01075b3, 0x010b0ae, 0x010ec23, 0x0112814, 0x011647f, 0x011a166,
	0x011dec9, 0x0121ca7, 0x0125b02, 0x01299d9, 0x012d92e, 0x01318ff,
	0x013594d, 0x0139a1a, 0x013db64, 0x0141d2c, 0x0145f73, 0x014a238,
	0x014e57d, 0x0152940, 0x0156d83, 0x015b246, 0x015f789, 0x0163d4d,
	0x0168391, 0x016ca55, 0x017119b, 0x0175962, 0x017a1ab, 0x017ea76,
	0x01833c3, 0x0187d92, 0x018c7e4, 0x01912b9, 0x0195e11, 0x019a9ec,
	0x019f64b, 0x01a432e, 0x01a9096, 0x01ade81, 0x01b2cf2, 0x01b7be7,
	0x01bcb62, 0x01c1b61, 0x01c6be7, 0x01cbcf3, 0x01d0e85, 0x01d609d,
	0x01db33c, 0x01e0661, 0x01e5a0e, 0x01eae43, 0x01f02ff, 0x01f5843,
	0x01fae0f, 0x0200464, 0x0205b41, 0x020b2a7, 0x0210a96, 0x021630e,
	0x021bc10, 0x022159c, 0x0226fb2, 0x022ca52, 0x023257d, 0x0238133,
	0x023dd73, 0x0243a3f, 0x0249796, 0x024f579, 0x02553e8, 0x025b2e3,
	0x026126a, 0x026727f, 0x026d31f, 0x027344d, 0x0279609, 0x027f852,
	0x0285b28, 0x028be8d, 0x0292280, 0x0298701, 0x029ec11, 0x02a51b0,
	0x02ab7de, 0x02b1e9c, 0x02b85e9, 0x02bedc5, 0x02c5632, 0x02cbf2f,
	0x02d28bd, 0x02d92db, 0x02dfd8a, 0x02e68ca, 0x02ed49c, 0x02f40ff,
	0x02fadf4, 0x0301b7b, 0x0308994, 0x030f840, 0x031677e, 0x031d74f,
	0x03247b3, 0x032b8ab, 0x0332a36, 0x0339c55, 0x0340f07, 0x034824e,
	0x034f629, 0x0356a99, 0x035df9e, 0x0365537, 0x036cb66, 0x037422a,
	0x037b984, 0x0383174, 0x038a9fa, 0x0392316, 0x0399cc9, 0x03a1712,
	0x03a91f2, 0x03b0d69, 0x03b8978, 0x03c061e, 0x03c835b, 0x03d0131,
	0x03d7f9f, 0x03dfea5, 0x03e7e44, 0x03efe7b, 0x03f7f4b, 0x04000b5,
	0x04082b8, 0x0410554, 0x041888a, 0x0420c5a, 0x04290c4, 0x04315c9,
	0x0439b68, 0x04421a2, 0x044a877, 0x0452fe7, 0x045b7f2, 0x0464099,
	0x046c9dc, 0x04753ba, 0x047de35, 0x048694c, 0x048f4ff, 0x0498150,
	0x04a0e3d, 0x04a9bc7, 0x04b29ef, 0x04bb8b4, 0x04c4817, 0x04cd818,
	0x04d68b7, 0x04df9f4, 0x04e8bd0, 0x04f1e4a, 0x04fb163, 0x050451b,
	0x050d973, 0x0516e6a, 0x0520400, 0x0529a37, 0x053310d, 0x053c883,
	0x054609a, 0x054f952, 0x05592aa, 0x0562ca3, 0x056c73e, 0x057627a,
	0x057fe57, 0x0589ad6, 0x05937f6, 0x059d5b9, 0x05a741f, 0x05b1326,
	0x05bb2d0, 0x05c531d, 0x05cf40d, 0x05d95a1, 0x05e37d7, 0x05edab1,
	0x05f7e2f, 0x0602251, 0x060c717, 0x0616c81, 0x0621290, 0x062b943,
	0x063609b, 0x0640899, 0x064b13b, 0x0655a83, 0x0660470, 0x066af03,
	0x0675a3c, 0x068061b, 0x068b2a0, 0x0695fcc, 0x06a0d9f, 0x06abc18,
	0x06b6b38, 0x06c1b00, 0x06ccb6e, 0x06d7c85, 0x06e2e42, 0x06ee0a8,
	0x06f93b6, 0x070476c, 0x070fbcb, 0x071b0d2, 0x0726682, 0x0731cdb,
	0x073d3dd, 0x0748b88, 0x07543dc, 0x075fcdb, 0x076b683, 0x07770d5,
	0x0782bd1, 0x078e778, 0x079a3c9, 0x07a60c4, 0x07b1e6b, 0x07bdcbc,
	0x07c9bb9, 0x07d5b61, 0x07e1bb5, 0x07edcb4, 0x07f9e5f, 0x08060b7,
	0x08123ba, 0x081e76a, 0x082abc6, 0x08370cf, 0x0843685, 0x084fce8,
	0x085c3f8, 0x0868bb6, 0x0875421, 0x0881d3a, 0x088e701, 0x089b176,
	0x08a7c99, 0x08b486b, 0x08c14eb, 0x08ce219, 0x08daff7, 0x08e7e84,
	0x08f4dc0, 0x0901dab, 0x090ee46, 0x091bf91, 0x092918c, 0x0936436,
	0x0943791, 0x0950b9c, 0x095e058, 0x096b5c5, 0x0978be2, 0x09862b0,
	0x0993a30, 0x09a1261, 0x09aeb43, 0x09bc4d8, 0x09c9f1e, 0x09d7a16,
	0x09e55c0, 0x09f321c, 0x0a00f2b, 0x0a0eced, 0x0a1cb62, 0x0a2aa89,
	0x0a38a64, 0x0a46af2, 0x0a54c33, 0x0a62e28, 0x0a710d1, 0x0a7f42e,
	0x0a8d83f, 0x0a9bd04, 0x0aaa27d, 0x0ab88ab, 0x0ac6f8e, 0x0ad5726,
	0x0ae3f72, 0x0af2874, 0x0b0122c, 0x0b0fc99, 0x0b1e7bb, 0x0b2d393,
	0x0b3c022, 0x0b4ad66, 0x0b59b61, 0x0b68a12, 0x0b7797a, 0x0b86999,
	0x0b95a6e, 0x0ba4bfb, 0x0bb3e3f, 0x0bc313a, 0x0bd24ed, 0x0be1957,
	0x0bf0e7a, 0x0c00454, 0x0c0fae6, 0x0c1f231, 0x0c2ea34, 0x0c3e2f0,
	0x0c4dc65, 0x0c5d693, 0x0c6d179, 0x0c7cd19, 0x0c8c973, 0x0c9c685,
	0x0cac452, 0x0cbc2d8, 0x0ccc219, 0x0cdc213, 0x0cec2c8, 0x0cfc437,
	0x0d0c661, 0x0d1c946, 0x0d2cce5, 0x0d3d140, 0x0d4d656, 0x0d5dc27,
	0x0d6e2b3, 0x0d7e9fb, 0x0d8f200, 0x0d9fabf, 0x0db043c, 0x0dc0e74,
	0x0dd1969, 0x0de251a, 0x0df3188, 0x0e03eb3, 0x0e14c9a, 0x0e25b3f,
	0x0e36aa1, 0x0e47ac1, 0x0e58b9e, 0x0e69d39, 0x0e7af92, 0x0e8c2a9,
	0x0e9d67e, 0x0eaeb11, 0x0ec0063, 0x0ed1673, 0x0ee2d42, 0x0ef44d0,
	0x0f05d1d, 0x0f17629, 0x0f28ff5, 0x0f3aa80, 0x0f4c5ca, 0x0f5e1d4,
	0x0f6fe9f, 0x0f81c29, 0x0f93a74, 0x0fa597e, 0x0fb794a, 0x0fc99d6,
	0x0fdbb23, 0x0fedd30, 0x0ffffff, 0x14eed73,
};

/* Into both banks while the stage is bypassed, so nothing shows it yet. */
static void h10p_load_lut(struct h10p *h10p)
{
	unsigned int bank, ch, i;

	for (bank = 0; bank < H10P_BANKS; bank++)
		for (ch = 0; ch < GP_LUT_CHANNELS; ch++)
			for (i = 0; i < GP_LUT_ENTRIES; i++)
				writel(h10p_srgb_lut[i],
				       h10p_gp0(h10p, bank, GP_LUT(ch) + 4 * i));
}

/* Ahead of the plane's first frame: the format and the sRGB table. */
static void h10p_write_srgb(struct h10p *h10p, unsigned int bank)
{
	writel(GP_COLOR_SRGB, h10p_gp0(h10p, bank, GP_COLOR));
	writel(h10p->srgb_format, h10p_gp0(h10p, bank, GP_FORMAT));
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
	.atomic_create_state = drm_atomic_helper_plane_create_state,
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
		if (h10p->srgb && !h10p->layer_srgb) {
			h10p_write_srgb(h10p, h10p->bank);
			h10p->layer_srgb = true;
		}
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
	for (bank = 0; bank < H10P_BANKS; bank++) {
		if (h10p->srgb) {
			writel(h10p->boot_color[bank],
			       h10p_gp0(h10p, bank, GP_COLOR));
			writel(h10p->boot_format[bank],
			       h10p_gp0(h10p, bank, GP_FORMAT));
		}
		h10p_write_layer(h10p, bank, h10p->boot_base[bank],
				 h10p->boot_stride[bank]);
	}
	h10p->layer_srgb = false;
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
	.atomic_create_state = drm_atomic_helper_crtc_create_state,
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
	u32 version, live, size, expect, enable;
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
		h10p->boot_format[bank] = readl(h10p_gp0(h10p, bank,
							 GP_FORMAT));
		h10p->boot_color[bank] = readl(h10p_gp0(h10p, bank, GP_COLOR));
	}
	enable = readl(h10p_gp0(h10p, 0, GP_ENABLE));
	size = readl(h10p_gp0(h10p, 0, GP_SRC_SIZE));
	expect = h10p->mode.hdisplay << 16 | h10p->mode.vdisplay;
	dev_info(dev,
		 "pipe version %#x; layer enable %#x, base %#x %#x, stride %u %u, format %#x %#x, colour %#x %#x, size %#x\n",
		 version, enable, h10p->boot_base[0], h10p->boot_base[1],
		 h10p->boot_stride[0], h10p->boot_stride[1],
		 h10p->boot_format[0], h10p->boot_format[1],
		 h10p->boot_color[0], h10p->boot_color[1], size);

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

	/*
	 * Only iBoot's 30-bit layer is known to hold linear light; any other
	 * boot format is offered as it is.
	 */
	h10p->plane_format = h10p->format;
	if (srgb && h10p->format == DRM_FORMAT_XRGB2101010) {
		h10p->srgb = true;
		h10p->plane_format = DRM_FORMAT_XRGB8888;
		h10p->srgb_format = (h10p->boot_format[0] & ~GP_FORMAT_PIXEL) |
				    GP_FORMAT_RGB |
				    FIELD_PREP(GP_FORMAT_SIZE, GP_FORMAT_SIZE_32) |
				    FIELD_PREP(GP_FORMAT_LAYOUT,
					       GP_FORMAT_LAYOUT_8888);
	}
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
		h10p->plane_format == DRM_FORMAT_XRGB2101010 ? 30 : 24;
	drm->mode_config.funcs = &h10p_mode_config_funcs;
	drm->mode_config.helper_private = &h10p_mode_config_helpers;

	ret = drm_universal_plane_init(drm, &h10p->plane, BIT(0),
				       &h10p_plane_funcs, &h10p->plane_format, 1,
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
		dev_info(dev, "%ux%u %p4cc adoptable as %p4cc, layer format %#x; left to simpledrm (takeover=0)\n",
			 h10p->mode.hdisplay, h10p->mode.vdisplay,
			 &h10p->format, &h10p->plane_format,
			 h10p->srgb ? h10p->srgb_format : h10p->boot_format[0]);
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
	if (h10p->srgb)
		h10p_load_lut(h10p);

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
