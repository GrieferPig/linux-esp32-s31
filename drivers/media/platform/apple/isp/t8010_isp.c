// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Bring-up driver for the camera ISP of the Apple A10 (T8010, "H9" ISP), the
 * iPhone 7's camera processor.
 *
 * The ISP is an ARM64 CPU of its own that runs Apple's firmware from DRAM.
 * Unlike the RTKit coprocessors it boots through a handshake on eight scratch
 * registers, then talks over rings of 64-byte slots in shared memory
 * (TERMINAL, IO, DEBUG, BUF_H2T, BUF_T2H, SHAREDMALLOC, IO_T2H) with a
 * doorbell register and one interrupt: the ancestor of the M1's ISP protocol.
 * Every address the ISP sees is relative to the firmware's base and must lie
 * within 256 MB above it, so this driver maps one window through the ISP's
 * DART with the firmware at its start and allocates everything else (IPC
 * memory, the firmware's heap and shared allocations, frames) inside it.
 *
 * Power: the PMU's four camera rails (enables only), the ISP's PMGR domains,
 * the sensors' reference clocks (PMGR, then the pads' peripheral function),
 * the rear camera's strobe supply and the sensors' shutdown lines; the
 * firmware drives the sensors over its own I2C masters.
 *
 * Each camera is a V4L2 capture device (NV12 at sizes the ISP scales from a
 * sensor mode of the same aspect). Buffers live in the window: the firmware
 * boots when a queue first allocates buffers and powers down when the last
 * buffer is gone. One camera streams at a time. For bring-up the firmware can
 * also be driven from debugfs (t8010-isp/): "power", "boot", "cmd" (raw
 * commands on the IO ring), "queue", "frame", "setfile", "regs", "pins".
 *
 * The A9 (S8000/S8003, "H8" ISP, version 5) and A9X (S8001, version 5) run a
 * 32-bit firmware of the A8's generation through the same handshake, rings and
 * commands. Its DART sits lower in the window, its PMU gates are the A8's, it
 * has two reference clocks and three rails, and it needs three writes before
 * its CPU starts. Its buffer pools follow the A8's numbering, per channel, and
 * it streams with the A8's setup. Its cameras (rear channel 0, front
 * channel 1) are V4L2 devices too, NV12 at the firmware's rate, with the
 * rear's torch as the only controls; debugfs is s8000-isp/ or s8001-isp/.
 *
 * The A7 (S5L8960X, version 3) runs a firmware of the same generation and
 * protocol. It has the A8's CPU window and control register, two PMU gate
 * pairs, no camera rails of its own in the ADT and no flash; debugfs is
 * s5l8960x-isp/.
 *
 * The A8X (T7001, version 4) runs the A7's firmware with the A7's CPU
 * window and the A8's PMU gates, with no pre-boot writes; debugfs is
 * t7001-isp/. The A8 (T7000) has the same ISP, with the phones' camera
 * supply; debugfs is t7000-isp/.
 *
 * The A11 (T8015, "H10" ISP) has the A10's handshake, rings and register
 * blocks at other offsets in a larger window, a CPU that is reset through
 * its debug block, and a firmware that comes as a Mach-O image (iBoot loads
 * it under iOS; here its segments are copied into the window). Its sensors'
 * rails belong to a camera PMU the firmware programs: the AP only releases
 * that PMU's reset, and the firmware drives the sensors' reset lines through
 * the ISP's own pads. Debugfs is t8015-isp/.
 *
 * The A12 (T8020, ISP version 9) runs the A11's protocol from a Mach-O image
 * too, with the register blocks lower in its window, the M1's CPU block (a
 * reset vector register instead of a base and mask) and three fabric
 * registers in place of the A11's PMU gates. A new firmware boot needs
 * a power cycle of the ISP, including the ISP_SYS domain shared with its DARTs.
 * The front camera needs its own signed boot sequence. Debugfs is t8020-isp/.
 */

#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/bitmap.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/io-64-nonatomic-lo-hi.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/refcount.h>
#include <linux/regulator/consumer.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#include <media/media-device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-v4l2.h>

/*
 * ISP registers (offsets in the 0x140000 window; the DART and SMMU, at
 * 0x28000-0x2ffff on the A10, are not ours). The PMU gates and their busy
 * registers (outstanding transactions) are per SoC, see struct isp_soc.
 */
/* written 1 once the clocks are on */
#define ISP_CLOCKS_ON(isp)	((isp)->soc->clocks_on)
#define ISP_IRQ_PENDING(isp)	((isp)->soc->irq)	/* bit n: ring "src" n */
#define ISP_IRQ_ENABLE(isp)	((isp)->soc->irq + 0x4)
/* scratch registers for the handshake */
#define ISP_GPIO(isp, n)	((isp)->soc->misc + 0x100 + 4 * (n))
#define ISP_SENSOR_RESET(n)	(0x204 + 0x20 * (n))	/* in the misc block */
#define ISP_REFCLK_EN(n)	(0x214 + 0x20 * (n))
/* the A12 moved the doorbell and the interrupt clear to misc + 0xa00 */
#define ISP_DOORBELL(isp)	((isp)->soc->misc + ((isp)->soc->doorbell ?: 0x500))
#define ISP_IRQ_CLEAR(isp)	(ISP_DOORBELL(isp) + 0xc)
#define ISP_CPU(isp, off)	((isp)->soc->cpu->base + (off))
#define ISP_CPU_BASE(isp)	ISP_CPU(isp, 0x8)	/* then the window and control, see isp_cpu */
#define ISP_CPU_IRQMASK(isp, n)	ISP_CPU(isp, 0xa00 + 4 * (n))
#define ISP_CPU_RESET_REQ	BIT(1)			/* in soc->cpu_reset */

#define MAGIC_WAKE		0x8042006
#define MAGIC_ARGS		0xf7fbdff9
#define MAGIC_WARM		0xfeedbabe

#define IPC_SIZE		0x18000
#define FW_WINDOW		0x10000000	/* what the firmware can address */
#define WIN_MB			192	/* the window's size in MB, unless a mode needs more */
#define SLOT_SIZE		0x40
#define MAX_CHANS		32
#define MAX_SMALLOC		256	/* the A12 firmware holds over 64 (AMDP: 4 KB each) */
#define MAX_SETFILE		0x20000
#define CMD_STOP		0x1
#define CMD_POWER_DOWN		0x10
#define CMD_CH_START		0x100
#define CMD_CH_STOP		0x101
#define CMD_CH_BUFFER_RETURN	0x104
#define CMD_CH_CONFIG_SELECT	0x107
#define CMD_CH_RECYCLE_MODE	0x10e	/* CH_BUFFER_RECYCLE_MODE_SET */
#define CMD_CH_RECYCLE_START	0x10f	/* CH_BUFFER_RECYCLE_START */
#define CMD_CH_CROP		0x801	/* CH_CROP_SET: x, y, width, height */
#define CMD_CH_SIF_PIXEL_FORMAT	0x115	/* u8 format, u8: {1, 0} = raw buffers 10-bit packed */
#define CMD_CH_INFO_GET		0x10d
#define CMD_CH_POOL_CONFIG_GET	0x116	/* CH_BUFFER_POOL_CONFIG_GET */
#define POOL_CONFIG_LEN		0x110	/* the A8's: up to 15 records of 0x10 bytes from +0x10 */
#define POOL_RECORDS		15
#define CMD_CH_AE_FPS_MAX	0x208	/* +0xc: fps * 256 */
#define CMD_CH_AE_FPS_MIN	0x20a	/* +0xc: fps * 256 */
/* 3A and the torch (+8 channel; payloads from +0xc) */
#define CMD_CH_AE_BIAS		0x204	/* u16 target multiplier, 8.8; u32 tag */
#define CMD_CH_AE_TIME		0x20f	/* u32 exposure time, us (shutter priority) */
#define CMD_CH_AE_LOCK		0x226
#define CMD_CH_AE_UNLOCK	0x227
#define CMD_CH_AE_MANUAL_MODE	0x22b	/* u8: 1 shutter priority, 0 auto */
/* the payload: us, u16 again, u16 isp gain, u16 sensor gain, tag, rate */
#define CMD_CH_AE_MANUAL	0x23c
#define CMD_CH_AWB_CCT		0x305	/* u32 kelvin (applies while locked); u32 tag */
#define CMD_CH_AWB_LOCK		0x30f
#define CMD_CH_AWB_UNLOCK	0x310
#define CMD_CH_AF_ONE_SHOT	0x407
#define CMD_CH_TORCH_OFF	0x602
#define CMD_CH_TORCH_ON		0x603	/* u32 level 1-255 of 50 mA per driver */
#define CMD_CH_FOCUS_POSITION	0x702	/* u8 0-255; u32 tag */
#define CMD_CH_AF_CONTINUOUS	0x840f	/* u8 enable, u8 mode */
#define CMD_CH_SET_FILE_LOAD	0x111
#define CMD_CH_DATA_FILE_LOAD	0x118
#define DATA_FILE_BOOT_SEQ	5
#define BOOT_SEQ_HEADER_SIZE	0x20
#define CMD_CH_OUTPUT_CONFIG	0xb01
#define CMD_CH_PREVIEW_STREAM	0xb0d
#define META_BUFS		4
#define SPARE_BUFS		2	/* frame buffers for when the application holds all */
#define META_SIZE		0x3100
#define META_MAGIC	0x506
#define MAX_BUFS		48	/* both cameras' frames and metadata buffers */
/* the firmware's frame pool: 20 buffers queued stalled the stream after 64 frames */
#define MAX_FRAMES		16
/*
 * A new stream's first frames are dark and off colour while AE and AWB start
 * from their defaults: keep the first SKIP_MIN, and more until AE says it is
 * stable, up to SKIP_MAX (they go straight back to the firmware).
 */
#define SKIP_MIN		4
#define SKIP_MAX		15
/*
 * A buffer message: a type and a count, then the buffers. A buffer is its
 * planes' addresses, on the A11 their flags too, then the number of planes,
 * the pool and a tag that comes back with it. iOS's lengths: 0x180 with the
 * 0x28 byte entries up to the A10, 0x1c0 with the A11's 0x30 byte ones.
 */
#define BUF_MSG_SIZE		0x1c0	/* room for either */
#define BUF_ENTRY_SIZE		0x28
#define BUF_ENTRY_MAX		0x30
#define BUF_MSG_MAX		9
#define BUF_PLANE_FLAG		0x40000000	/* A11: a plane's flags */
#define BUF_CMD			0x30000000
#define POOLS_PER_CHAN		22	/* H9: global pool id = channel * 22 + type */
#define POOL_META		0
#define POOL_PREVIEW		1
#define BUF_ACK			0x80000000

/* PMGR: the sensors' reference clocks (option 0 on D10: source 1, divider 22) */
#define REFCLK_CFG		0x81000016
#define REFCLK_KEEP		0x7cffffc0
#define REFCLK_BUSY		BIT(30)
#define REFCLK_EN		BIT(31)

#define MAX_CAM_CHANS		8	/* channels asked for CH_INFO_GET */

enum { RING_H2T = 0, RING_T2H = 1, RING_REPORT = 2 };

struct isp_mode;

/*
 * A camera: its firmware channel, its shutdown line (the index into the
 * shutdown GPIOs: rear, tele, front) and its sensor modes. An optional
 * camera exists on the boards that wire its shutdown line only: the
 * telephoto, which the iPhone 7 Plus has and the iPhone 7 has not.
 */
struct isp_cam {
	const char *name;		/* in the node, media and subdevice names */
	const char *label;		/* the video device's name */
	const char *boot_file;		/* required for a provisioned sensor */
	unsigned int ch;
	unsigned int shutdown;
	bool optional;
	bool front;			/* faces the user */
	bool af;			/* autofocus */
	bool torch;			/* the flash and the high frame rates */
	const struct isp_mode *modes;
	unsigned int n_modes;
};

/*
 * The ISP CPU's wrapper (base) and its registers after ISP_CPU_BASE: written
 * 0 (zero), the window's address mask (mask, 0xfffff000) and the control
 * register (ctrl: run to start, 0 to stop; it reads 0 while stopped).
 */
struct isp_cpu {
	u32 base;
	u32 zero[6];
	unsigned int n_zero;
	u32 mask, ctrl, run;
	/*
	 * The A12's (and M1's) CPU block: no base/mask registers after
	 * ISP_CPU_BASE, but a 64-bit reset vector register (RVBAR) that takes
	 * the firmware's address, bit 0 and the attribute bits RVBAR_ATTR.
	 */
	u32 rvbar;
};
#define RVBAR_ATTR		0x0081000000000001ULL

/* a board whose cameras differ from its SoC's phones: by the platform id */
struct isp_board {
	u32 platform_id;
	const struct isp_cam *cams;
	unsigned int n_cams;
	u32 refclk[3];			/* per clock, zero uses the SoC's */
	/* written once the clocks are on, instead of the SoC's */
	const struct isp_reg_val *power_on;
	unsigned int n_power_on;
	u32 pad_off;			/* written 0 before power-off; 0: none */
	const char * const *rails;	/* the sensors' supplies, instead of the SoC's */
	unsigned int n_rails;
	/* the A12's power-down: drain the fabric ports before ISP_SYS goes off */
	bool fabric_drain;
};

struct isp_reg_val {
	u32 off, val;
};

/* what differs between the ISPs this driver runs */
struct isp_soc {
	const char *name;		/* the debugfs directory */
	const char *fw_name;		/* without "firmware-name" */
	u32 fw_size;			/* the firmware buffer: image + its BSS (Mach-O: at most) */
	u32 ipc_size;			/* the IPC memory after it; 0: IPC_SIZE */
	u32 lo_end, hi_start;		/* the register windows below and above the DART */
	/*
	 * The register blocks: "clocks on", the interrupt status, the block of
	 * the handshake's scratch registers, the pads and the doorbell
	 */
	u32 clocks_on, irq, misc;
	u32 version_reg;		/* >> 16: the ISP's version; 0: not known */
	u32 cpu_reset;			/* the CPU's reset request register, if it has one */
	/*
	 * The firmware's clock, 64 bits in two registers (low, then high), and
	 * the register whose upper half names the ISP that has it there
	 */
	u32 clock, clock_id;
	u16 clock_version;
	u32 args_version;		/* the boot arguments' layout (+0x3c) */
	/*
	 * The firmware's boot configuration, words at +0x40 of the boot
	 * arguments (iOS copies 20 there); unset words are 0
	 */
	const u32 *boot_cfg;
	unsigned int n_boot_cfg;
	/*
	 * The width of the addresses the ISP's DART maps, if not 32 bits: the
	 * A11's is 0x70000000 long (ADT dart-isp, vm-size).
	 */
	u8 dma_bits;
	/*
	 * The firmware's addresses are the DART's: the ISP's DMA takes them
	 * as they are, without the base its CPU adds. The window then has to
	 * sit at IOVA 0, where iOS has it (ADT dart-isp, vm-base 0).
	 */
	bool base0;
	u16 meta_magic;			/* a metadata buffer's first word, if not META_MAGIC */
	const u32 *pmu_gates;		/* written 0xffff to stop the CPU, 0 when parked */
	u32 pmu_stop;			/* the gates' stop value if not 0xffff; then never 0 */
	u16 doorbell;			/* in misc, if not 0x500; the IRQ clear is 0xc after */
	unsigned int n_pmu_gates;
	u16 pmu_busy[2];		/* separate outstanding transaction registers */
	u32 pmu_busy_mask;		/* outstanding transaction bits in each gate */
	const struct isp_cpu *cpu;
	unsigned int n_refclk;		/* the sensors' reference clocks (PMGR) */
	const struct isp_reg_val *power_on;	/* written once the clocks are on */
	unsigned int n_power_on;
	const char * const *rails;
	unsigned int n_rails;
	u32 version;			/* version_reg >> 16, checked if set */
	const struct isp_reg_val *pre_boot;	/* written before the CPU starts */
	unsigned int n_pre_boot;
	u32 stop_drain;			/* read 8 times after the CPU stops */
	const char *model;		/* in the media devices' model */
	const struct isp_cam *cams;	/* in video node order */
	unsigned int n_cams;
	u16 win_pad_mb;			/* extra window (MB) for larger firmware heap */
	const struct isp_board *boards;	/* other cameras, by platform id */
	unsigned int n_boards;
	/*
	 * What is known on the A10 only: 3A and frame-rate controls,
	 * set-files, the metadata's layout, YUYV output
	 */
	bool controls;
	/*
	 * The A7, A8 and A8X run the same H6ISP firmware
	 * (apple/isp-s5l8960x.bin): the A10's 3A commands (AE, AWB, focus) are
	 * accepted while streaming, with their own set-files and metadata
	 */
	bool has_3a;
	/* the torch's top level (the rear's flash controls, the torch LED); 0: none */
	u32 torch_max;
	/* the firmware's level for each step 1..torch_max; NULL: the step itself */
	const u32 *torch_levels;
	/* every board has the flash, and its enable is not a GPIO of ours (A11) */
	bool torch_no_gpio;
	/*
	 * The A8's stream setup (A9): buffer recycling and the crop, output
	 * range 1, SIF format {3, 1}, the buffers queued before CH_START
	 */
	bool a8_stream;
	u32 refclk_cfg;			/* the sensors' reference clock setting (PMGR) */
	u32 refclk_override[3];		/* per clock, zero uses refclk_cfg */
	/*
	 * The A8's pool numbering (A9), if chan_pools is set: each channel's
	 * pools as its CH_BUFFER_POOL_CONFIG_GET reports them. Until it has,
	 * meta_pool and preview_pool plus chan_pools per channel, with
	 * meta_size bytes of metadata. Unset: the A10's numbering.
	 */
	u32 chan_pools, meta_pool, preview_pool, meta_size;
	u32 pool_records;		/* CH_BUFFER_POOL_CONFIG_GET's records; 0: POOL_RECORDS */
	u32 buf_entry;			/* a buffer message's entry; 0: BUF_ENTRY_SIZE */
	bool needs_power_cycle;		/* one firmware boot per power cycle (A12) */
	bool start_gpio7;		/* the CPU starts with GPIO7 = 1 (A12) */
	u16 fw_mem_off;			/* the image's own main memory size, at this VA */
	/*
	 * CH_AE_FRAME_RATE_MIN/MAX_SET work without the rest of the controls
	 * (A12: the rear camera goes from the firmware's 120 fps to 30)
	 */
	bool rate_cmds;
	/* the frame metadata's layout is known, without the controls (A12) */
	bool meta_known;
};

/* first-fit allocator over part of the window, units of 1 << order bytes */
struct isp_heap {
	unsigned long *map;
	unsigned int order, nbits;
	u32 base;			/* fw-relative */
};

struct isp_chan {
	char name[32];
	u32 type, src, num, rel;
	u32 *ring;
	u32 cursor;
};

/*
 * A frame size, the sensor mode (CH_CAMERA_CONFIG_GET preset) it comes from,
 * its top rate, the window it needs (MB) and how much of it to leave for the
 * firmware's raw buffers.
 */
struct isp_mode {
	u16 width, height;
	u8 preset, max_fps;
	u16 win_mb, raw_mb;
	bool unlisted;		/* taken when asked for (a size or a rate), not enumerated */
	bool uhd;		/* 3840x2160: only with the "UHD Video" control */
	u16 crop_w, crop_h;	/* the preset's size, the crop of the A8's stream setup */
};

/* a frame's metadata (H9ISPServices' layout), for the controls */
struct isp_meta {
	bool valid;
	u32 frame;
	u64 ts;			/* the firmware's capture time stamp */
	u32 exp_us, lux, cct;	/* exposure, scene brightness, AWB's estimate (K) */
	u16 again, isp_gain, sensor_gain;	/* x256 */
	u16 focus;		/* lens position 0-255 */
	u16 wb[3];		/* AWB's R, G, B gains, 4.12 */
	bool ae_stable, af_moving, af_settled;
	u64 ap_ns;		/* CLOCK_MONOTONIC when it came back */
	u64 age_ns;		/* since the capture, by the firmware's clock; 0: not read */
};

struct isp_video {
	struct t8010_isp *isp;
	struct video_device vdev;
	struct vb2_queue queue;
	struct mutex lock;		/* the video device's ioctls and queue */
	struct v4l2_ctrl_handler ctrls;
	const struct isp_cam *cam;
	unsigned int ch;		/* firmware channel */
	const struct isp_mode *modes, *mode;
	unsigned int n_modes;
	struct v4l2_pix_format fmt;
	unsigned int fps;		/* AE's frame-rate cap */
	unsigned int want_fps;		/* the rate asked for (it picks the sensor mode) */
	bool hfr;			/* "High Frame Rate": rates above 60 fps offered */
	bool uhd;			/* "UHD Video": 3840x2160 offered */
	struct list_head pending;	/* queued before the stream started; isp->lock */
	bool has_ref;			/* holds the firmware: buffers allocated */
	bool af_on;			/* continuous AF running (isp->lock) */
	struct {			/* the controls as set (isp->lock): what is applied */
		s32 exp_auto, exp_us, again, ev, awb, wb_temp, lock, focus_auto, focus;
	} set;
	struct v4l2_ctrl *af_status, *exp_us;
	struct isp_meta md;		/* the newest frame's, kept after the stream (isp->lock) */
	/* capture times: the firmware's clock mapped onto CLOCK_MONOTONIC (isp->lock) */
	bool ts_valid;
	s8 clock_ok;			/* the firmware's clock can be read: 1, cannot: -1 */
	s64 ts_off;			/* CLOCK_MONOTONIC - firmware clock, ns: the least seen */
	u64 cap_ns, last_ns;		/* the newest metadata's capture time; the last stamp */
	unsigned int skipped;		/* this stream's held back frames */
	/*
	 * A media device per camera: programs that look for "the" video node
	 * of a sensor's media device (libmegapixels) find the right one.
	 */
	struct media_device mdev;
	struct v4l2_device v4l2;
	struct media_pad pad;		/* the video node's sink */
	struct v4l2_subdev sensor;	/* the camera as a sensor, for media-controller programs */
	struct media_pad sensor_pad;
	struct v4l2_ctrl *exp_auto, *exp_abs, *again, *ev_bias, *awb, *wb_temp, *lock3a;
	struct v4l2_ctrl *focus_auto, *focus_abs, *led_mode, *torch;
	bool starting;			/* in start_streaming (isp->lock) */
	bool stopping;
	u32 sequence;
	int meta[META_BUFS];		/* metadata buffer tags while streaming */
	int spare[SPARE_BUFS];		/* the spare frame buffers' tags (isp_spare_check()) */
	unsigned int dropped;		/* frames that went into it */
};

/* a vb2 buffer: its tag in isp->bufs */
struct isp_vb {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	int tag;
};

/* vb2 memory: a piece of the window */
/*
 * A frame buffer, a piece of the window. Mappings and dma-buf exports hold
 * references. If someone still holds it when the queue lets it go, it moves
 * out of the window (when nothing maps it) so that the firmware can stop.
 */
struct isp_vbuf {
	struct t8010_isp *isp;
	void *vaddr;
	u32 rel;
	unsigned long size;
	refcount_t refcount;
	unsigned int pins;	/* CPU mappings, vmaps, attachments; isp->lock */
	bool released;		/* the queue let it go */
	bool own;		/* out of the window: vmalloc'ed, cached */
};

struct isp_boot_seq {
	const void *data;
	u32 size;
	int status;			/* upload result for this firmware boot */
};

struct t8010_isp {
	struct device *dev;
	const struct isp_soc *soc;
	void __iomem *lo, *hi, *refclk;
	struct regulator_bulk_data rails[6];
	unsigned int n_rails;
	struct gpio_desc *shutdown[3];		/* rear, tele, front */
	struct gpio_desc *strobe;
	struct gpio_desc *pmu_reset;		/* the camera PMU's reset line (A11) */
	struct pinctrl *pinctrl;
	struct pinctrl_state *pins[3];		/* GPIO, function 1, function 2 */
	unsigned int pin_func;
	struct dev_pm_domain_list *pds;
	struct device *bus_pd;
	struct notifier_block bus_nb;
	struct completion bus_off;
	u32 platform_id;
	const struct isp_board *board;	/* by the platform id, or none */
	const char *fw_default;
	struct isp_boot_seq boot_seq[MAX_CAM_CHANS];
	u32 pool_id[MAX_CAM_CHANS][2];	/* A9: each channel's metadata and frame pools */
	u32 meta_size[MAX_CAM_CHANS];	/* A9: each channel's metadata size */

	struct mutex lock;		/* the firmware: power, rings, buffers, streams */
	bool powered, booted;
	bool fw_started;		/* the CPU has run since the last power-off */

	/* the window: firmware at offset 0, then the IPC memory, then the rest */
	void *win;
	dma_addr_t win_iova;
	bool win_at0;			/* the window is mapped at IOVA 0 too */
	size_t win_size;
	u32 fw_size, ipc_size;		/* this boot's */
	struct isp_heap ipc_heap, heap;

	struct isp_chan chans[MAX_CHANS];
	unsigned int n_chan;
	struct isp_chan *terminal, *io, *buf_h2t, *buf_t2h, *smalloc, *io_t2h;
	bool wedged;			/* the last stop left buffers in the firmware */
	struct { u32 rel, size; } smallocs[MAX_SMALLOC];	/* the firmware's, rel 0 = free */

	/*
	 * Buffers we give the firmware: tag = index. V4L2 frames have vb set;
	 * other preview frames (debugfs) are kept for "frame".
	 */
	struct isp_buf {
		u32 rel, size, plane1, pool;	/* plane1: offset of plane 1, 0 = one plane */
		bool used, queued;
		u32 seq;
		struct isp_vb *vb;
	} bufs[MAX_BUFS];
	unsigned int n_bufs;
	void *buf_msgs;			/* a message area per BUF_H2T slot */
	u32 buf_msgs_rel;
	int latest;			/* newest returned preview buffer, -1: none */
	u32 frames;
	bool hold;			/* don't requeue: keep the latest frame */
	u32 last_reply[64];
	u32 last_reply_len;
	struct delayed_work poll;
	struct dentry *dbg;
	int irq;

	struct isp_video video[3];	/* the cameras the board has, in cams order */
	unsigned int n_video;		/* slots to clean up, including a disconnected camera */
	struct isp_video *streaming;
	unsigned int users;		/* queues holding the firmware */
	unsigned int vbufs;		/* vb2 buffers alive (maybe still mmapped) */
	struct delayed_work off_work;
	unsigned int boot_mb;		/* the window of the next boot */
	struct mutex torch_lock;	/* taken before isp->lock */
	u32 torch_level;		/* 0 off; while on it holds the firmware */
	struct led_classdev torch_led;
};

static void __iomem *isp_reg(struct t8010_isp *isp, u32 off)
{
	if (off < isp->soc->lo_end)
		return isp->lo + off;
	return isp->hi + off - isp->soc->hi_start;
}

static u32 isp_rd(struct t8010_isp *isp, u32 off)
{
	return readl(isp_reg(isp, off));
}

static void isp_wr(struct t8010_isp *isp, u32 off, u32 val)
{
	writel(val, isp_reg(isp, off));
}

/* memory in the window */

static int isp_heap_init(struct isp_heap *h, u32 base, size_t size, unsigned int order)
{
	h->base = base;
	h->order = order;
	h->nbits = size >> order;
	h->map = bitmap_zalloc(h->nbits, GFP_KERNEL);
	return h->map ? 0 : -ENOMEM;
}

static void isp_heap_destroy(struct isp_heap *h)
{
	bitmap_free(h->map);
	h->map = NULL;
}

static void *isp_alloc(struct t8010_isp *isp, struct isp_heap *h, size_t size, u32 *rel)
{
	unsigned int n = DIV_ROUND_UP(size, 1UL << h->order);
	unsigned long start;

	if (!h->map || !n)
		return NULL;
	start = bitmap_find_next_zero_area(h->map, h->nbits, 0, n, 0);
	if (start >= h->nbits)
		return NULL;
	bitmap_set(h->map, start, n);
	*rel = h->base + (start << h->order);
	memset(isp->win + *rel, 0, (size_t)n << h->order);
	return isp->win + *rel;
}

static void isp_free(struct t8010_isp *isp, struct isp_heap *h, void *va, size_t size)
{
	u32 rel = va - isp->win;

	if (h->map && rel >= h->base)
		bitmap_clear(h->map, (rel - h->base) >> h->order,
			     DIV_ROUND_UP(size, 1UL << h->order));
}

static unsigned int isp_heap_free_kb(struct isp_heap *h)
{
	return h->map ? (h->nbits - bitmap_weight(h->map, h->nbits)) << h->order >> 10 : 0;
}

static void *isp_ptr(struct t8010_isp *isp, u32 rel, size_t len)
{
	if (rel >= isp->win_size || len > isp->win_size - rel)
		return NULL;
	return isp->win + rel;
}

/* buffer tags */

static int isp_tag_alloc(struct t8010_isp *isp)
{
	unsigned int i;

	for (i = 0; i < MAX_BUFS; i++) {
		if (isp->bufs[i].used)
			continue;
		memset(&isp->bufs[i], 0, sizeof(isp->bufs[i]));
		isp->bufs[i].used = true;
		isp->n_bufs = max(isp->n_bufs, i + 1);
		return i;
	}
	return -ENOSPC;
}

static void isp_video_buf_done(struct t8010_isp *isp, struct isp_buf *b);

/* rings */

static u32 *isp_slot(struct isp_chan *c, u32 i)
{
	return c->ring + i * (SLOT_SIZE / 4);
}

static void isp_doorbell(struct t8010_isp *isp, struct isp_chan *c)
{
	/* pairs with the firmware's read of the slot after the doorbell */
	wmb();
	isp_wr(isp, ISP_DOORBELL(isp), BIT(c->src));
}

/* a slot the firmware posted to us: owner bit clear */
static bool isp_t2h_pending(struct isp_chan *c, u32 **slot)
{
	u32 *s = isp_slot(c, c->cursor);

	if (READ_ONCE(s[0]) & 1)
		return false;
	dma_rmb();
	if (!s[0] && !s[1] && !s[2])	/* never written: nothing there */
		return false;
	*slot = s;
	return true;
}

static void isp_t2h_done(struct isp_chan *c)
{
	c->cursor = (c->cursor + 1) % c->num;
}

static void isp_service_terminal(struct t8010_isp *isp)
{
	struct isp_chan *c = isp->terminal;
	u32 *s;
	int n = 0;

	while (c && n++ < c->num && isp_t2h_pending(c, &s)) {
		u32 rel = s[0] & ~3, level = s[2];
		const char *line = isp_ptr(isp, rel, 0x80);
		char buf[0x81];

		if (line && rel) {
			memcpy(buf, line, 0x80);
			buf[0x80] = 0;
			strim(buf);
			dev_dbg(isp->dev, "fw[%u]: %s\n", level, buf);
		}
		WRITE_ONCE(s[0], 1);
		isp_t2h_done(c);
	}
}

static void isp_service_smalloc(struct t8010_isp *isp)
{
	struct isp_chan *c = isp->smalloc;
	u32 *s;
	int n = 0;

	while (c && n++ < c->num && isp_t2h_pending(c, &s)) {
		u32 req = s[0] & ~3, size = s[1], tag = s[2], rel = 0;

		unsigned int i;

		if (!req) {
			size_t len = ALIGN(max_t(u32, size, 0x1000), PAGE_SIZE);

			for (i = 0; i < MAX_SMALLOC && isp->smallocs[i].rel; i++)
				;
			if (i == MAX_SMALLOC || !isp_alloc(isp, &isp->heap, len, &rel)) {
				dev_err(isp->dev, "shared malloc %#x ('%.4s') failed (%u KB free)\n",
					size, (char *)&tag, isp_heap_free_kb(&isp->heap));
			} else {
				isp->smallocs[i].rel = rel;
				isp->smallocs[i].size = len;
				dev_dbg(isp->dev, "shared malloc %#x '%.4s' at %#x (%u KB free)\n",
					size, (char *)&tag, rel, isp_heap_free_kb(&isp->heap));
			}
		} else {
			for (i = 0; i < MAX_SMALLOC && isp->smallocs[i].rel != req; i++)
				;
			dev_dbg(isp->dev, "shared free %#x%s\n", req,
				i == MAX_SMALLOC ? " (unknown)" : "");
			if (i < MAX_SMALLOC) {
				isp_free(isp, &isp->heap, isp->win + req, isp->smallocs[i].size);
				isp->smallocs[i].rel = 0;
			}
		}
		WRITE_ONCE(s[1], 0);
		WRITE_ONCE(s[2], 0);
		dma_wmb();
		WRITE_ONCE(s[0], rel | 1);
		isp_t2h_done(c);
		isp_doorbell(isp, c);
	}
}

/*
 * The firmware's performance request (CH_POWER_CONTROL, +0xc bit 0: the
 * fast ISP and memory clocks, e.g. at 12 MP) needs nothing from the AP:
 * apple-pmgr-misc keeps the A10's fabric and DRAM fast while it runs.
 */
#define FW_REQ_CH_POWER_CONTROL	0xe03

static void isp_service_io_t2h(struct t8010_isp *isp)
{
	struct isp_chan *c = isp->io_t2h;
	u32 *s;
	int n = 0;

	while (c && n++ < c->num && isp_t2h_pending(c, &s)) {
		u32 w0 = s[0], w1 = s[1], w2 = s[2];
		u32 *pkt = isp_ptr(isp, w0 & ~3, 16);

		/* The performance request needs only its slot back (see above). */
		if (!pkt || (pkt[1] & 0xffff) != FW_REQ_CH_POWER_CONTROL)
			dev_dbg(isp->dev, "fw request %#x len %#x arg %#x: %*ph\n",
				pkt ? pkt[1] & 0xffff : 0, w1, w2, pkt ? 16 : 0, pkt);
		WRITE_ONCE(s[1], w1);
		WRITE_ONCE(s[2], w2);
		dma_wmb();
		WRITE_ONCE(s[0], w0 | 1);
		isp_t2h_done(c);
		isp_doorbell(isp, c);
	}
}

static unsigned int isp_buf_entry(struct t8010_isp *isp)
{
	return isp->soc->buf_entry ? isp->soc->buf_entry : BUF_ENTRY_SIZE;
}

/* a buffer message's length, as iOS sends it */
static u32 isp_buf_msg_size(struct t8010_isp *isp)
{
	return isp_buf_entry(isp) == BUF_ENTRY_MAX ? 0x1c0 : 0x180;
}

/* where an entry of a buffer message has the planes, the pool and the tag */
static u32 *isp_buf_entry_tail(struct t8010_isp *isp, u32 *e)
{
	return e + (isp_buf_entry(isp) == BUF_ENTRY_MAX ? 8 : 6);
}

/*
 * Hand buffers @idx[0..n) to the firmware in one message on BUF_H2T, without
 * waiting: the slot comes back when the firmware has read the message.
 */
static int isp_queue_bufs(struct t8010_isp *isp, const unsigned int *idx, unsigned int n)
{
	struct isp_chan *c = isp->buf_h2t;
	u32 *s, *msg, rel;
	unsigned int i;

	if (!c || !isp->buf_msgs || !n || n > BUF_MSG_MAX)
		return -EINVAL;
	s = isp_slot(c, c->cursor);
	if (!(READ_ONCE(s[0]) & 1))
		return -EBUSY;
	msg = isp->buf_msgs + c->cursor * BUF_MSG_SIZE;
	rel = isp->buf_msgs_rel + c->cursor * BUF_MSG_SIZE;
	memset(msg, 0, BUF_MSG_SIZE);
	msg[0] = 1;
	msg[1] = n;
	for (i = 0; i < n; i++) {
		struct isp_buf *b = &isp->bufs[idx[i]];
		u32 *e = msg + 2 + i * (isp_buf_entry(isp) / 4);
		u32 *t = isp_buf_entry_tail(isp, e);

		e[0] = b->rel;
		e[1] = b->plane1 ? b->rel + b->plane1 : 0;
		if (isp_buf_entry(isp) == BUF_ENTRY_MAX) {
			e[4] = BUF_PLANE_FLAG;
			e[5] = b->plane1 ? BUF_PLANE_FLAG : 0;
		}
		t[0] = b->plane1 ? 2 : 1;
		t[1] = b->pool;
		t[2] = idx[i];			/* the tag, u64 */
		t[3] = 0;
		b->queued = true;
	}
	WRITE_ONCE(s[1], isp_buf_msg_size(isp));
	WRITE_ONCE(s[2], BUF_CMD);
	dma_wmb();
	WRITE_ONCE(s[0], rel);
	c->cursor = (c->cursor + 1) % c->num;
	isp_doorbell(isp, c);
	return 0;
}

/*
 * The firmware's clock and CLOCK_MONOTONIC at one moment. The clock's two
 * halves are read apart, so the high one is read again: until it has not moved.
 */
static bool isp_clock_now(struct t8010_isp *isp, u64 *fw, u64 *ap_ns)
{
	u32 reg = isp->soc->clock, lo, hi = isp_rd(isp, reg + 4), again;
	int i;

	for (i = 0; i < 100; i++) {
		*ap_ns = ktime_get_ns();
		lo = isp_rd(isp, reg);
		again = isp_rd(isp, reg + 4);
		if (again == hi) {
			*fw = (u64)hi << 32 | lo;
			return true;
		}
		hi = again;
	}
	return false;
}

/*
 * The frame's capture time on CLOCK_MONOTONIC. The metadata carries it on the
 * firmware's clock (6 MHz, counting since the firmware booted). Where that
 * clock can be read, the time since the capture is taken off the present, as
 * iOS does it. Elsewhere the offset to CLOCK_MONOTONIC is the least seen
 * between the two (the metadata comes back after the capture, never before),
 * creeping up slowly should the clocks drift apart: late by however long the
 * quickest metadata took.
 */
static void isp_capture_time(struct t8010_isp *isp, struct isp_video *v, struct isp_meta *md)
{
	s64 fw_ns = div_u64(md->ts * 1000, 6), off = (s64)md->ap_ns - fw_ns;
	u64 fw, ap_ns;

	if (!v->clock_ok && isp->soc->clock) {
		u32 id = isp_rd(isp, isp->soc->clock_id);

		v->clock_ok = id >> 16 == isp->soc->clock_version ? 1 : -1;
		if (v->clock_ok < 0)
			dev_info(isp->dev, "ISP %#x: its clock is not known\n", id);
	}
	/* a capture within the last second, or the clock is not what it seems */
	if (v->clock_ok > 0 && isp_clock_now(isp, &fw, &ap_ns) &&
	    fw >= md->ts && fw - md->ts < 6000000) {
		md->age_ns = div_u64((fw - md->ts) * 1000, 6);
		v->ts_valid = true;
		v->cap_ns = ap_ns - md->age_ns;
		return;
	}
	md->age_ns = 0;
	if (!v->ts_valid || off < v->ts_off)
		v->ts_off = off;
	else
		v->ts_off += (off - v->ts_off) >> 10;
	v->ts_valid = true;
	v->cap_ns = fw_ns + v->ts_off;
}

/*
 * Whether @len bytes at @off lie in a metadata buffer of @size bytes, after
 * its header. The firmware writes the offsets, so the check must not wrap
 * around.
 */
static inline bool isp_meta_has(u32 off, u32 len, u32 size)
{
	return off >= 0x14 && off <= size && len <= size - off;
}

static u32 isp_meta_size(struct t8010_isp *isp, u32 ch);

/* the AE, AF and AWB results of a returned metadata buffer */
static void isp_parse_meta(struct t8010_isp *isp, struct isp_buf *b)
{
	const u8 *m = isp->win + b->rel;
	struct isp_meta *md;
	u32 n, off[5] = { 0 }, i, size;

	if (!isp->soc->controls && !isp->soc->meta_known && !isp->soc->has_3a)
		return;	/* the A9's layout is not known */
	if (!isp->streaming)
		return;
	/*
	 * The A12's buffers are larger (0x43c0 bytes) and its white balance
	 * section lies past META_SIZE: take the size the firmware reports
	 */
	size = isp->soc->meta_known ? isp_meta_size(isp, isp->streaming->ch) : META_SIZE;
	/* the header and the first five section offsets, in the buffer and the window */
	if (size < 0x14 + sizeof(off) || size > b->size || b->rel > isp->win_size ||
	    size > isp->win_size - b->rel ||
	    get_unaligned_le16(m) != (isp->soc->meta_magic ?: META_MAGIC))
		return;
	md = &isp->streaming->md;
	n = get_unaligned_le32(m + 0x10);
	for (i = 0; i < ARRAY_SIZE(off) && i < n; i++)
		off[i] = get_unaligned_le32(m + 0x14 + 4 * i);
	md->ap_ns = ktime_get_ns();
	md->ts = get_unaligned_le64(m + 0x04);
	md->frame = get_unaligned_le32(m + 0x0c);
	isp_capture_time(isp, isp->streaming, md);
	if (isp_meta_has(off[2], 0x28, size)) {	/* auto exposure */
		md->exp_us = get_unaligned_le32(m + off[2]);
		md->again = get_unaligned_le16(m + off[2] + 0x04);
		md->isp_gain = get_unaligned_le16(m + off[2] + 0x06);
		md->sensor_gain = get_unaligned_le16(m + off[2] + 0x08);
		md->lux = get_unaligned_le32(m + off[2] + 0x24);
		md->ae_stable = get_unaligned_le32(m + off[2] + 0x10);
	}
	if (isp_meta_has(off[3], 0x1aa, size)) {	/* autofocus */
		md->af_settled = get_unaligned_le16(m + off[3] + 0x18);
		md->focus = get_unaligned_le16(m + off[3] + 0x1a);
		md->af_moving = get_unaligned_le16(m + off[3] + 0x1a8);
	}
	if (isp_meta_has(off[4], 0x12, size)) {	/* white balance */
		md->cct = get_unaligned_le32(m + off[4] + 0x08);
		md->wb[0] = get_unaligned_le16(m + off[4] + 0x0c);
		md->wb[1] = get_unaligned_le16(m + off[4] + 0x0e);
		md->wb[2] = get_unaligned_le16(m + off[4] + 0x10);
	}
	md->valid = true;
	dev_dbg(isp->dev, "frame %u: %u us, gains %u %u %u, AE %s, %u K, wb %u %u %u\n",
		md->frame, md->exp_us, md->again, md->isp_gain, md->sensor_gain,
		md->ae_stable ? "stable" : "moving", md->cct, md->wb[0], md->wb[1], md->wb[2]);
}

/*
 * The firmware's frame pool must not run dry: at high rates (240 fps) the
 * firmware stops for good when an application holds every frame buffer for
 * a moment (its back end keeps the raw frames, and capture runs out of
 * them: "Raw output buffer unavailable"). So with one frame buffer or none
 * left in the pool (and none on the way), a spare goes in; a frame that
 * lands there is dropped, and the spare goes back in only while the pool is
 * still that low, so it takes no frames from an application that keeps up.
 * Under isp->lock; @requeue[0..*nr) is what this message will queue.
 */
static void isp_spare_check(struct t8010_isp *isp, unsigned int *requeue, unsigned int *nr)
{
	struct isp_video *v = isp->streaming;
	unsigned int i, k, frames = 0;

	if (!v || v->stopping || isp->hold)
		return;
	for (i = 0; i < *nr; i++)
		if (isp->bufs[requeue[i]].vb)
			frames++;
	for (i = 0; i < isp->n_bufs; i++)
		if (isp->bufs[i].used && isp->bufs[i].vb && isp->bufs[i].queued)
			frames++;
	if (frames > 1)
		return;
	for (k = 0; k < SPARE_BUFS && *nr < BUF_MSG_MAX; k++) {
		int t = v->spare[k];
		bool pending = false;

		if (t < 0 || isp->bufs[t].queued)
			continue;
		for (i = 0; i < *nr; i++)
			pending |= requeue[i] == t;
		if (!pending)
			requeue[(*nr)++] = t;
	}
}

static bool isp_is_spare(struct isp_video *v, unsigned int tag)
{
	unsigned int k;

	for (k = 0; v && k < SPARE_BUFS; k++)
		if (v->spare[k] == (int)tag)
			return true;
	return false;
}

/*
 * Channel @ch's pool of @type (POOL_META, POOL_PREVIEW). The A10 numbers its
 * pools channel * 22 + type; the A9's firmware, like the A8's, numbers them
 * in the order CH_BUFFER_POOL_CONFIG_GET reports them.
 */
static u32 isp_pool(struct t8010_isp *isp, u32 ch, u32 type)
{
	if (!isp->soc->chan_pools)
		return ch * POOLS_PER_CHAN + type;
	return ch < MAX_CAM_CHANS ? isp->pool_id[ch][type] : U32_MAX;
}

/* the A9's metadata buffers' size on channel @ch */
static u32 isp_meta_size(struct t8010_isp *isp, u32 ch)
{
	return ch < MAX_CAM_CHANS ? isp->meta_size[ch] : 0;
}

/* until the firmware reports them */
static void isp_pool_defaults(struct t8010_isp *isp)
{
	unsigned int ch;

	for (ch = 0; ch < MAX_CAM_CHANS; ch++) {
		isp->pool_id[ch][POOL_META] = isp->soc->meta_pool + ch * isp->soc->chan_pools;
		isp->pool_id[ch][POOL_PREVIEW] = isp->soc->preview_pool + ch * isp->soc->chan_pools;
		isp->meta_size[ch] = isp->soc->meta_size;
	}
}

/* a pool's kind (POOL_META, POOL_PREVIEW, else neither) and its channel */
static u32 isp_pool_kind(struct t8010_isp *isp, u32 pool, u32 *chan)
{
	u32 ch;

	if (!isp->soc->chan_pools) {
		if (chan)
			*chan = pool / POOLS_PER_CHAN;
		return pool % POOLS_PER_CHAN;
	}
	for (ch = 0; ch < MAX_CAM_CHANS; ch++) {
		if (chan)
			*chan = ch;
		if (pool == isp_pool(isp, ch, POOL_META))
			return POOL_META;
		if (pool == isp_pool(isp, ch, POOL_PREVIEW))
			return POOL_PREVIEW;
	}
	return POOLS_PER_CHAN;
}

static void isp_service_buf_t2h(struct t8010_isp *isp)
{
	struct isp_chan *c = isp->buf_t2h;
	u32 *s;
	int n = 0;

	while (c && n++ < c->num && isp_t2h_pending(c, &s)) {
		u32 w0 = s[0] & ~3, w1 = s[1], w2 = s[2];
		u32 *msg = isp_ptr(isp, w0, BUF_MSG_SIZE);
		unsigned int requeue[BUF_MSG_MAX], nr = 0, i, cnt = 0;

		if (msg && (msg[0] == 1 || msg[0] == 2))	/* 4: a message, not buffers */
			cnt = min(msg[1], 8U);
		else
			dev_dbg(isp->dev, "BUF_T2H slot %#x %#x %#x message: %*ph\n",
				s[0], s[1], s[2], msg ? 64 : 0, msg);

		for (i = 0; i < cnt; i++) {
			u32 *e = msg + 2 + i * (isp_buf_entry(isp) / 4);
			u32 *t = isp_buf_entry_tail(isp, e);
			u32 tag = t[2], pool = t[1];
			struct isp_buf *b;

			if (tag >= MAX_BUFS || !isp->bufs[tag].used) {
				dev_warn(isp->dev, "buffer back: type %u tag %#x? %*ph\n", msg[0],
					 tag, isp_buf_entry(isp), e);
				continue;
			}
			b = &isp->bufs[tag];
			if (!b->queued) {	/* not ours to complete (again) */
				dev_warn_ratelimited(isp->dev, "buffer %u (pool %u) back, not queued\n",
						     tag, pool);
				continue;
			}
			if (pool != b->pool)
				dev_warn_ratelimited(isp->dev, "buffer %u back from pool %u, not %u\n",
						     tag, pool, b->pool);
			b->queued = false;
			b->seq = ++isp->frames;
			if (isp->frames <= 4)
				dev_dbg(isp->dev, "buffer %u (pool %u) back, #%u: %*ph\n", tag,
					b->pool, isp->frames, isp_buf_entry(isp), e);
			if (b->vb) {
				struct isp_video *v = isp->streaming;

				if (v && !v->stopping && v->skipped < SKIP_MAX &&
				    (v->skipped < SKIP_MIN || !v->md.ae_stable) &&
				    nr < BUF_MSG_MAX) {
					v->skipped++;
					requeue[nr++] = tag;
					continue;
				}
				isp_video_buf_done(isp, b);
				isp_spare_check(isp, requeue, &nr);
				continue;
			}
			if (isp_is_spare(isp->streaming, tag)) {
				isp->streaming->dropped++;
				isp_spare_check(isp, requeue, &nr);
				continue;
			}
			if (isp_pool_kind(isp, b->pool, NULL) == POOL_META)
				isp_parse_meta(isp, b);
			/* a stopping stream takes its metadata buffers back for good */
			if (isp->hold || (isp->streaming && isp->streaming->stopping))
				continue;
			if (isp_pool_kind(isp, b->pool, NULL) == POOL_PREVIEW) {
				/* keep the newest frame, requeue the one before */
				if (isp->latest >= 0 && nr < BUF_MSG_MAX)
					requeue[nr++] = isp->latest;
				isp->latest = tag;
			} else if (nr < BUF_MSG_MAX) {
				requeue[nr++] = tag;
			}
		}
		WRITE_ONCE(s[1], 0);
		WRITE_ONCE(s[2], BUF_ACK);
		dma_wmb();
		WRITE_ONCE(s[0], (w2 & BIT(28) ? w0 : 0) | 1);
		isp_t2h_done(c);
		isp_doorbell(isp, c);
		if (nr && isp_queue_bufs(isp, requeue, nr))
			dev_warn_ratelimited(isp->dev, "cannot requeue %u buffers\n", nr);
		(void)w1;
	}
}

static void isp_service(struct t8010_isp *isp)
{
	if (!isp->booted && !isp->terminal)
		return;
	isp_service_terminal(isp);
	isp_service_smalloc(isp);
	isp_service_io_t2h(isp);
	isp_service_buf_t2h(isp);
}

static void isp_poll_work(struct work_struct *work)
{
	struct t8010_isp *isp = container_of(work, struct t8010_isp, poll.work);

	if (mutex_trylock(&isp->lock)) {
		if (isp->booted) {
			u32 p = isp_rd(isp, ISP_IRQ_PENDING(isp));

			if (p)
				isp_wr(isp, ISP_IRQ_CLEAR(isp), p);
			isp_service(isp);
		}
		mutex_unlock(&isp->lock);
	}
	if (READ_ONCE(isp->booted))	/* a safety net: the interrupt does the work */
		schedule_delayed_work(&isp->poll, msecs_to_jiffies(200));
}

static irqreturn_t isp_irq_thread(int irq, void *data)
{
	struct t8010_isp *isp = data;
	u32 p;

	mutex_lock(&isp->lock);
	if (!isp->powered) {	/* ISP_SYS may be off: don't touch it */
		mutex_unlock(&isp->lock);
		return IRQ_NONE;
	}
	p = isp_rd(isp, ISP_IRQ_PENDING(isp));
	if (p)
		isp_wr(isp, ISP_IRQ_CLEAR(isp), p);
	if (isp->booted)
		isp_service(isp);
	else
		isp_wr(isp, ISP_IRQ_ENABLE(isp), 0);
	mutex_unlock(&isp->lock);
	return IRQ_HANDLED;
}

/*
 * A command on an AP->ISP ring: copied into IPC memory, posted, and waited
 * for (the firmware hands the slot back). @buf holds the command and gets the
 * reply; its header is {u32 0, u16 opcode, u16 status}.
 */
static int isp_cmd(struct t8010_isp *isp, struct isp_chan *c, void *buf, u32 len,
		   u32 resp_len, unsigned int timeout_ms)
{
	size_t size = ALIGN(max(len, resp_len), 64);
	unsigned long end = jiffies + msecs_to_jiffies(timeout_ms);
	u32 rel, *s = isp_slot(c, c->cursor);
	void *p;
	int ret = 0;

	if (!(READ_ONCE(s[0]) & 1)) {
		dev_err(isp->dev, "%s: slot %u busy\n", c->name, c->cursor);
		return -EBUSY;
	}
	p = isp_alloc(isp, &isp->ipc_heap, size, &rel);
	if (!p)
		return -ENOMEM;
	memcpy(p, buf, len);
	WRITE_ONCE(s[1], len);
	WRITE_ONCE(s[2], resp_len);
	dma_wmb();
	WRITE_ONCE(s[0], rel);
	isp_doorbell(isp, c);

	while (!(READ_ONCE(s[0]) & 1)) {
		isp_service(isp);
		if (time_after(jiffies, end)) {
			dev_err(isp->dev, "%s: command %#x timed out\n", c->name,
				((u32 *)buf)[1] & 0xffff);
			ret = -ETIMEDOUT;
			break;
		}
		usleep_range(500, 1000);
	}
	isp_service(isp);
	c->cursor = (c->cursor + 1) % c->num;
	if (!ret) {
		dma_rmb();
		memcpy(buf, p, resp_len);
		if (((u32 *)buf)[1] >> 16)
			ret = -EIO;
	}
	if (ret != -ETIMEDOUT)	/* a late reply would land in freed memory */
		isp_free(isp, &isp->ipc_heap, p, size);
	return ret;
}

/* opcode @op, @len bytes (header included), u32 words from +8 in @args */
static int isp_cmd_simple(struct t8010_isp *isp, u16 op, u32 len, const u32 *args,
			  unsigned int nargs, u32 *reply)
{
	u32 buf[64] = { 0 };
	int ret;

	if (len > sizeof(buf) || 8 + 4 * nargs > len)
		return -EINVAL;
	buf[1] = op;
	memcpy(&buf[2], args, 4 * nargs);
	ret = isp_cmd(isp, isp->io, buf, len, len, 5000);
	if (reply)
		memcpy(reply, buf, len);
	memcpy(isp->last_reply, buf, len);
	isp->last_reply_len = len;
	dev_dbg(isp->dev, "cmd %#x: %d, status %#x\n", op, ret, buf[1] >> 16);
	return ret;
}

/*
 * A provisioned IMX414 needs its own signed YonkersPatch.DAT from iOS
 * Preboot. Check the two section lengths before handing it to the ISP.
 * The sensor authenticates the sequence.
 */
static int isp_request_boot_seq(struct t8010_isp *isp, const struct isp_cam *cam)
{
	struct isp_boot_seq *seq = &isp->boot_seq[cam->ch];
	const struct firmware *fw;
	u32 first, second;
	int ret;

	ret = request_firmware_direct(&fw, cam->boot_file, isp->dev);
	if (ret)
		return ret;

	ret = -EINVAL;
	if (fw->size <= BOOT_SEQ_HEADER_SIZE || fw->size > SZ_64K)
		goto out;
	first = get_unaligned_le32(fw->data + 4);
	second = get_unaligned_le32(fw->data + 8);
	if (!first || !second || (u64)first + second != fw->size - BOOT_SEQ_HEADER_SIZE)
		goto out;

	seq->data = devm_kmemdup(isp->dev, fw->data, fw->size, GFP_KERNEL);
	if (!seq->data) {
		ret = -ENOMEM;
		goto out;
	}
	seq->size = fw->size;
	ret = 0;
out:
	release_firmware(fw);
	return ret;
}

/*
 * The ISP accepts the sequence once per firmware boot, before START.
 * Keep the copy in the ISP window until shutdown, like the set-files.
 */
static void isp_upload_boot_seqs(struct t8010_isp *isp)
{
	unsigned int ch;

	for (ch = 0; ch < ARRAY_SIZE(isp->boot_seq); ch++) {
		struct isp_boot_seq *seq = &isp->boot_seq[ch];
		u32 args[] = { ch, DATA_FILE_BOOT_SEQ, 0, seq->size };
		void *p;

		if (!seq->data)
			continue;
		p = isp_alloc(isp, &isp->heap, seq->size, &args[2]);
		if (p) {
			memcpy(p, seq->data, seq->size);
			/* Publish the sequence before the firmware reads its address. */
			wmb();
			seq->status = isp_cmd_simple(isp, CMD_CH_DATA_FILE_LOAD, 0x18,
						     args, ARRAY_SIZE(args), NULL);
		} else {
			seq->status = -ENOMEM;
		}
		if (seq->status)
			dev_warn(isp->dev, "channel %u: boot sequence upload failed: %d\n",
				 ch, seq->status);
	}
}

/*
 * A set-file (iOS's per-module tuning: lens shading, colour, noise) for channel
 * @ch: its records are tuning commands, which the firmware replays itself.
 * Kept in the window as long as the firmware runs, as iOS keeps it.
 */
static int isp_load_setfile(struct t8010_isp *isp, u32 ch, const char *name)
{
	const struct firmware *fw;
	u32 args[3], rel;
	void *p;
	int ret;

	ret = firmware_request_nowarn(&fw, name, isp->dev);
	if (ret)
		return ret;
	ret = -EINVAL;
	if (fw->size < 0x14 || fw->size > MAX_SETFILE)
		goto out;
	ret = -ENOMEM;
	p = isp_alloc(isp, &isp->heap, fw->size, &rel);
	if (!p)
		goto out;
	memcpy(p, fw->data, fw->size);
	/* pairs with the firmware's read of the set-file once it has the command */
	wmb();
	args[0] = ch;
	args[1] = rel;
	args[2] = fw->size;
	ret = isp_cmd_simple(isp, CMD_CH_SET_FILE_LOAD, 0x14, args, 3, NULL);
	dev_dbg(isp->dev, "channel %u: set-file %s (%zu bytes): %d\n", ch, name, fw->size, ret);
out:
	release_firmware(fw);
	return ret;
}

/*
 * The set-files of the A7, A8, A8X and A9 cameras, as iPadOS 15.8.8 picks them
 * (H6ISP::H6ISPSetfileSelector in H6ISP.mediacapture): by the sensor, CH_INFO_GET's
 * u32 at +0x20, and the module, its u16 at +0x18. Most sensors take the module's
 * upper bits (>> 4), some the whole u16; @alt is the rear camera's second design,
 * the u32 at +0xc0, for the A9's 0x247. The first entry of a sensor whose
 * condition holds wins; one with no condition is the sensor's default.
 */
struct isp_h6_setfile {
	u16 sensor;
	u8 shift;	/* 4: the module's upper bits, 0: the whole u16 */
	u8 module;	/* 0: any */
	u8 alt;		/* 0: any */
	const char *name;
};

static const struct isp_h6_setfile isp_h6_setfiles[] = {
	{ 0x0149, 0, 3, 0, "8723_01" },	{ 0x0149, 0, 0, 0, "8721_01" },
	{ 0x0164, 4, 2, 0, "8122_01" },	{ 0x0164, 4, 0, 0, "8121_01" },
	{ 0x0190, 4, 2, 0, "1422_01" },	{ 0x0190, 4, 0, 0, "1421_01" },
	{ 0x0229, 4, 2, 0, "8522_01" },	{ 0x0229, 4, 0, 0, "8521_01" },
	{ 0x0237, 4, 3, 0, "8423_01" },	{ 0x0237, 4, 2, 0, "8422_01" },
	{ 0x0237, 4, 0, 0, "8421_01" },
	{ 0x0247, 4, 3, 2, "9613_03" },	{ 0x0247, 4, 0, 2, "9611_03" },
	{ 0x0247, 4, 3, 0, "9613_01" },	{ 0x0247, 4, 2, 0, "9612_01" },
	{ 0x0247, 4, 0, 0, "9611_01" },
	{ 0x0248, 4, 5, 0, "1875_01" },	{ 0x0248, 4, 0, 0, "1871_01" },
	{ 0x0314, 4, 0, 0, "9151_01" },
	{ 0x5690, 0, 1, 0, "6221_01" },	{ 0x5690, 0, 0, 0, "6222_01" },
	{ 0x9760, 0, 3, 0, "4413_02" },	{ 0x9760, 0, 0, 0, "4441_02" },
	{ 0x9762, 4, 3, 0, "7153_01" },	{ 0x9762, 4, 2, 0, "7152_01" },
	{ 0x9762, 4, 0, 0, "7151_01" },
};

static const char *isp_h6_setfile(u32 sensor, u16 module, u32 alt)
{
	const struct isp_h6_setfile *e;

	for (e = isp_h6_setfiles; e < isp_h6_setfiles + ARRAY_SIZE(isp_h6_setfiles); e++) {
		if (e->sensor != sensor)
			continue;
		if (e->alt && e->alt != alt)
			continue;
		if (e->module && module >> e->shift != e->module)
			continue;
		return e->name;
	}

	return NULL;
}

/* the set-file iOS picks for a sensor (by CH_INFO_GET), if installed */
static void isp_auto_setfile(struct t8010_isp *isp, u32 ch, const u32 *info)
{
	const char *name = NULL;

	if (!isp->soc->controls) {
		/*
		 * The H6ISP firmwares (the A7's, A8's and A8X's adc-athena and
		 * the A9's adc-poseidon) take the same set-files: one per
		 * camera module, whichever chip it sits on. They keep the A9's
		 * names, the first chip that loaded them.
		 */
		u16 m = info[0x18 / 4] & 0xffff;
		u32 alt = info[0xc0 / 4];
		char buf[48];

		name = isp_h6_setfile(info[0x20 / 4], m, alt);
		if (!name) {
			dev_info(isp->dev, "channel %u: sensor %#x has no known set-file\n", ch,
				 info[0x20 / 4]);
			return;
		}
		snprintf(buf, sizeof(buf), "apple/isp-s8000-set-%s.bin", name);
		dev_info(isp->dev, "channel %u: sensor %#x, module %#x, design %u: %s\n", ch,
			 info[0x20 / 4], m, alt, buf);
		if (isp_load_setfile(isp, ch, buf) == -ENOENT)
			dev_info(isp->dev, "no %s, default tuning\n", buf);
		return;
	}
	switch (info[0x20 / 4]) {
	case 0x303:	/* rear */
		name = info[0x14 / 4] == 2 ? "apple/isp-t8010-set-5121.bin" :
					     "apple/isp-t8010-set-5111.bin";
		break;
	case 0x314:	/* front */
		name = "apple/isp-t8010-set-9151.bin";
		break;
	/*
	 * The A11's (H10ISP in iOS 16): platform 0xa2 (not the 8 Plus, 0xa1) has its
	 * own tuning of the same three modules.
	 */
	case 0x343:	/* rear */
		name = isp->platform_id == 0xa2 ? "apple/isp-t8015-set-5221_01.bin" :
						  "apple/isp-t8015-set-5221_02.bin";
		break;
	case 0x353:	/* telephoto */
		name = isp->platform_id == 0xa2 ? "apple/isp-t8015-set-4221_01.bin" :
						  "apple/isp-t8015-set-4221_02.bin";
		break;
	case 0x354:	/* front */
		name = isp->platform_id == 0xa2 ? "apple/isp-t8015-set-9251_01.bin" :
						  "apple/isp-t8015-set-9251_02.bin";
		break;
	}
	if (name && isp_load_setfile(isp, ch, name) == -ENOENT)
		dev_info_once(isp->dev, "no %s, default tuning\n", name);
}

/* post a command without waiting for it (POWER_DOWN: the firmware parks) */
static void isp_post(struct t8010_isp *isp, struct isp_chan *c, u16 op, u32 len)
{
	u32 rel, *s = isp_slot(c, c->cursor), *p;

	if (!(READ_ONCE(s[0]) & 1))
		return;
	p = isp_alloc(isp, &isp->ipc_heap, 64, &rel);
	if (!p)
		return;
	p[1] = op;
	WRITE_ONCE(s[1], len);
	WRITE_ONCE(s[2], len);
	dma_wmb();
	WRITE_ONCE(s[0], rel);
	c->cursor = (c->cursor + 1) % c->num;
	isp_doorbell(isp, c);
}

static void isp_drain_pmu(struct t8010_isp *isp)
{
	const struct isp_soc *soc = isp->soc;
	unsigned int i;
	u32 v;

	for (i = 0; i < soc->n_pmu_gates; i++)
		isp_wr(isp, soc->pmu_gates[i], 0);
	if (soc->pmu_busy_mask) {
		for (i = 0; i < soc->n_pmu_gates; i++) {
			u32 gate = soc->pmu_gates[i];

			if (readl_poll_timeout(isp_reg(isp, gate), v, !(v & soc->pmu_busy_mask),
					       1000, 10000))
				dev_warn(isp->dev, "ISP transactions still pending at %#x (%#x)\n",
					 gate, v);
		}
	} else if (readl_poll_timeout(isp_reg(isp, soc->pmu_busy[0]), v, !v, 1000, 100000) ||
		   readl_poll_timeout(isp_reg(isp, soc->pmu_busy[1]), v, !v, 1000, 100000)) {
		dev_warn(isp->dev, "ISP transactions still pending\n");
	}
}

/*
 * iOS's deinit: STOP, then POWER_DOWN with the scratch handshake: the firmware
 * stops its tasks, cleans its caches and parks in wfi. Then nothing in the
 * window changes any more and it may be freed. Returns false if it did not
 * answer (the CPU is then stopped by force).
 */
static bool isp_power_down_fw(struct t8010_isp *isp)
{
	u32 v;

	isp_cmd_simple(isp, CMD_STOP, 8, NULL, 0, NULL);
	isp_wr(isp, ISP_GPIO(isp, 0), MAGIC_ARGS);
	isp_post(isp, isp->io, CMD_POWER_DOWN, 8);
	if (readx_poll_timeout(readl, isp_reg(isp, ISP_GPIO(isp, 0)), v,
			       v == MAGIC_WAKE, 1000, 1000000)) {
		dev_warn(isp->dev, "no answer to POWER_DOWN (GPIO0 %#x)\n", v);
		return false;
	}
	usleep_range(10000, 11000);
	if (!isp->soc->pmu_stop) {
		isp_drain_pmu(isp);
	} else if (isp->board && isp->board->fabric_drain) {
		/*
		 * iOS's power-down on the A12 (AppleH10CamIn, ISP version 9,
		 * 08bec000..08bec42c): 100 ms after the firmware's answer, bit
		 * 12 set at misc + 0x300 and, 100 us later, what it then reads
		 * written back (iOS clears nothing there), then the gates of the
		 * three fabric ports to 0 with bits 19-20 at 0x600 cleared, and
		 * a wait for each port's outstanding count (gate + 4) to drain.
		 */
		unsigned int i;

		msleep(100);
		isp_wr(isp, 0x1aa4300, isp_rd(isp, 0x1aa4300) | 0x1000);
		udelay(100);
		isp_wr(isp, 0x1aa4300, isp_rd(isp, 0x1aa4300));
		isp_wr(isp, 0x600, isp_rd(isp, 0x600) & ~0x180000);
		for (i = 0; i < isp->soc->n_pmu_gates; i++)
			isp_wr(isp, isp->soc->pmu_gates[i], 0);
		for (i = 0; i < isp->soc->n_pmu_gates; i++) {
			u32 port = isp->soc->pmu_gates[i] + 4;

			if (readl_poll_timeout(isp_reg(isp, port), v, !v, 1000, 100000))
				dev_warn(isp->dev, "%#x transactions still outstanding at %#x\n",
					 v, port);
		}
	}
	isp_wr(isp, ISP_IRQ_ENABLE(isp), 0);
	isp_wr(isp, ISP_GPIO(isp, 1), MAGIC_WARM);	/* the next boot halts the CPU first */
	dev_dbg(isp->dev, "firmware powered down\n");
	return true;
}

/* power */

static void isp_unmap(void *addr)
{
	iounmap((void __iomem __force *)addr);
}

/* a reference clock's register, 0 for one the SoC does not have */
static u32 isp_refclk_rd(struct t8010_isp *isp, unsigned int n)
{
	return n < isp->soc->n_refclk ? readl(isp->refclk + 4 * n) : 0;
}

static void isp_refclk(struct t8010_isp *isp, unsigned int n, bool on)
{
	void __iomem *r = isp->refclk + 4 * n;
	u32 v = readl(r);

	if (on) {
		u32 cfg = isp->soc->refclk_cfg;

		if (n < ARRAY_SIZE(isp->soc->refclk_override) &&
		    isp->soc->refclk_override[n])
			cfg = isp->soc->refclk_override[n];
		if (isp->board && n < ARRAY_SIZE(isp->board->refclk) &&
		    isp->board->refclk[n])
			cfg = isp->board->refclk[n];
		v = (v & REFCLK_KEEP) | cfg;
	} else {
		v &= ~REFCLK_EN;
	}
	writel(v, r);
	if (readl_poll_timeout(r, v, !(v & REFCLK_BUSY), 100, 200000))
		dev_warn(isp->dev, "reference clock %u busy (%#x)\n", n, v);
}

static void isp_pins(struct t8010_isp *isp, unsigned int func)
{
	if (func < ARRAY_SIZE(isp->pins) && !IS_ERR_OR_NULL(isp->pins[func]) &&
	    !pinctrl_select_state(isp->pinctrl, isp->pins[func]))
		isp->pin_func = func;
}

static u32 isp_version(struct t8010_isp *isp)
{
	return isp->soc->version_reg ? isp_rd(isp, isp->soc->version_reg) : 0;
}

static int isp_bus_notify(struct notifier_block *nb, unsigned long event, void *data)
{
	struct t8010_isp *isp = container_of(nb, struct t8010_isp, bus_nb);

	if (event == GENPD_NOTIFY_OFF)
		complete(&isp->bus_off);
	return NOTIFY_OK;
}

static void isp_unwatch_bus(void *data)
{
	dev_pm_genpd_remove_notifier(data);
}

static int isp_watch_bus(struct t8010_isp *isp)
{
	struct device *dev = isp->dev;
	int idx, ret;

	if (!isp->soc->needs_power_cycle)
		return 0;

	idx = of_property_match_string(dev->of_node, "power-domain-names", "bus");
	if (idx == -ENODATA || idx == -EINVAL)
		return 0;	/* older device trees lack the shared bus domain */
	if (idx < 0 || idx >= isp->pds->num_pds)
		return -EINVAL;

	isp->bus_pd = isp->pds->pd_devs[idx];
	init_completion(&isp->bus_off);
	isp->bus_nb.notifier_call = isp_bus_notify;
	ret = dev_pm_genpd_add_notifier(isp->bus_pd, &isp->bus_nb);
	if (ret)
		return ret;
	return devm_add_action_or_reset(dev, isp_unwatch_bus, isp->bus_pd);
}

static int isp_power_on(struct t8010_isp *isp)
{
	unsigned int i;
	int ret;

	/*
	 * The ISP can be suspended while its DARTs still hold ISP_SYS.
	 * Wait before resuming the suppliers, or we might cancel their
	 * pending suspend and try to restart the A12 CPU without a reset.
	 */
	if (isp->bus_pd && isp->fw_started) {
		if (!wait_for_completion_timeout(&isp->bus_off, msecs_to_jiffies(300))) {
			dev_err_ratelimited(isp->dev, "ISP_SYS still powered\n");
			return -EBUSY;
		}
		isp->fw_started = false;
	}

	/* dart-isp (and with it ISP_SYS) comes up with us: a device link */
	ret = pm_runtime_resume_and_get(isp->dev);
	if (ret < 0)
		return ret;
	for (i = 0; i < isp->n_rails; i++) {
		ret = regulator_enable(isp->rails[i].consumer);
		if (ret) {
			while (i--)
				regulator_disable(isp->rails[i].consumer);
			pm_runtime_put_sync(isp->dev);
			return ret;
		}
	}
	usleep_range(2000, 3000);
	for (i = 0; i < isp->pds->num_pds; i++) {
		ret = pm_runtime_resume_and_get(isp->pds->pd_devs[i]);
		if (ret < 0) {
			dev_err(isp->dev, "power domain %u: %d\n", i, ret);
			while (i--)
				pm_runtime_put_sync(isp->pds->pd_devs[i]);
			for (i = isp->n_rails; i--; )
				regulator_disable(isp->rails[i].consumer);
			pm_runtime_put_sync(isp->dev);
			return ret;
		}
	}
	/* We now hold the bus on. Discard any earlier off notifications. */
	if (isp->bus_pd)
		reinit_completion(&isp->bus_off);
	isp_wr(isp, ISP_CLOCKS_ON(isp), 1);
	/* the interrupt only while the ISP is powered: unpowered, its line reads high */
	isp_wr(isp, ISP_IRQ_ENABLE(isp), 0);
	isp_wr(isp, ISP_IRQ_CLEAR(isp), isp_rd(isp, ISP_IRQ_PENDING(isp)));
	enable_irq(isp->irq);
	dev_dbg(isp->dev, "on: version %#x, CPU control %#x, refclk %#x %#x %#x\n",
		isp_version(isp), isp_rd(isp, isp->soc->cpu->ctrl), isp_refclk_rd(isp, 0),
		isp_refclk_rd(isp, 1), isp_refclk_rd(isp, 2));
	if (isp->soc->version && isp_version(isp) >> 16 != isp->soc->version)
		dev_warn(isp->dev, "ISP version %#x, expected %u\n", isp_version(isp),
			 isp->soc->version);

	/* the sensors: reference clocks, strobe supply, out of shutdown */
	for (i = 0; i < isp->soc->n_refclk; i++)
		isp_refclk(isp, i, true);
	if (isp->board && isp->board->power_on) {
		for (i = 0; i < isp->board->n_power_on; i++)
			isp_wr(isp, isp->board->power_on[i].off, isp->board->power_on[i].val);
	} else {
		for (i = 0; i < isp->soc->n_power_on; i++)
			isp_wr(isp, isp->soc->power_on[i].off, isp->soc->power_on[i].val);
	}
	isp_pins(isp, isp->pin_func ? isp->pin_func : 1);
	dev_dbg(isp->dev, "reference clocks %#x %#x, pads function %u\n",
		isp_refclk_rd(isp, 0), isp_refclk_rd(isp, 1), isp->pin_func);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(isp->strobe, 1);
	for (i = 0; i < 3; i++) {
		gpiod_set_value_cansleep(isp->shutdown[i], 1);
		usleep_range(5000, 6000);
	}
	if (isp->pmu_reset) {
		gpiod_set_value_cansleep(isp->pmu_reset, 1);
		usleep_range(5000, 6000);
	}
	isp->powered = true;
	return 0;
}

static void isp_stop_cpu(struct t8010_isp *isp)
{
	unsigned int i;

	u32 v;

	isp_wr(isp, ISP_IRQ_ENABLE(isp), 0);
	if (isp->soc->cpu_reset) {
		/* iOS's way on the A11: a reset request, which clears itself */
		isp_wr(isp, isp->soc->cpu_reset, ISP_CPU_RESET_REQ);
		if (readl_poll_timeout(isp_reg(isp, isp->soc->cpu_reset), v,
				       !(v & ISP_CPU_RESET_REQ), 1000, 100000))
			dev_warn(isp->dev, "the CPU's reset request stays (%#x)\n", v);
	} else {
		isp_wr(isp, isp->soc->cpu->ctrl, 0);
	}
	msleep(50);
	for (i = 0; i < isp->soc->n_pmu_gates; i++)
		isp_wr(isp, isp->soc->pmu_gates[i], isp->soc->pmu_stop ?: 0xffff);
	for (i = 0; i < 3; i++)
		isp_wr(isp, ISP_CPU_IRQMASK(isp, i), 0xffffffff);
	if (isp->soc->stop_drain)
		for (i = 0; i < 8; i++)
			isp_rd(isp, isp->soc->stop_drain);
	msleep(50);
}

static void isp_unboot(struct t8010_isp *isp)
{
	bool parked = false;

	if (isp->booted && isp->powered)
		parked = isp_power_down_fw(isp);
	WRITE_ONCE(isp->booted, false);
	cancel_delayed_work_sync(&isp->poll);
	if (isp->powered && !parked)
		isp_stop_cpu(isp);
	isp->terminal = NULL;
	isp->io = NULL;
	isp->buf_h2t = NULL;
	isp->buf_t2h = NULL;
	isp->smalloc = NULL;
	isp->io_t2h = NULL;
	isp->n_chan = 0;
	isp->n_bufs = 0;
	memset(isp->bufs, 0, sizeof(isp->bufs));
	isp->hold = false;
	isp->buf_msgs = NULL;
	isp->latest = -1;
	isp->frames = 0;
	memset(isp->smallocs, 0, sizeof(isp->smallocs));
	isp_heap_destroy(&isp->heap);
	isp_heap_destroy(&isp->ipc_heap);
	if (isp->win && isp->win_at0) {
		iommu_unmap(iommu_get_domain_for_dev(isp->dev), 0, isp->win_size);
		isp->win_at0 = false;
	}
	if (isp->win)
		dma_free_coherent(isp->dev, isp->win_size, isp->win, isp->win_iova);
	isp->win = NULL;
}

static void isp_power_down_hw(struct t8010_isp *isp)
{
	int i;

	disable_irq_nosync(isp->irq);
	/* iOS clears the sensor pad first, before the clocks and the camera PMU */
	if (isp->board && isp->board->pad_off)
		isp_wr(isp, isp->board->pad_off, 0);
	gpiod_set_value_cansleep(isp->pmu_reset, 0);
	for (i = 2; i >= 0; i--)
		gpiod_set_value_cansleep(isp->shutdown[i], 0);
	gpiod_set_value_cansleep(isp->strobe, 0);
	isp_pins(isp, 0);
	for (i = 0; i < isp->soc->n_refclk; i++)
		isp_refclk(isp, i, false);
	for (i = isp->pds->num_pds - 1; i >= 0; i--)
		pm_runtime_put_sync(isp->pds->pd_devs[i]);
	for (i = isp->n_rails - 1; i >= 0; i--)
		regulator_disable(isp->rails[i].consumer);
	isp->powered = false;
	/* Drop the DART references so ISP_SYS can turn off. */
	pm_runtime_put_sync(isp->dev);
	dev_dbg(isp->dev, "off\n");
}

static void isp_power_off(struct t8010_isp *isp)
{
	isp_unboot(isp);
	isp->wedged = false;
	if (!isp->powered)
		return;
	isp_power_down_hw(isp);
}

/* boot */

static int isp_wait_gpio(struct t8010_isp *isp, unsigned int n, u32 want, const char *what)
{
	unsigned long end = jiffies + msecs_to_jiffies(10000);
	u32 v;

	while ((v = isp_rd(isp, ISP_GPIO(isp, n))) != want) {
		isp_service(isp);
		if (time_after(jiffies, end)) {
			dev_err(isp->dev, "%s: GPIO%u = %#x\n", what, n, v);
			return -ETIMEDOUT;
		}
		usleep_range(10000, 20000);
	}
	return 0;
}

/* the scratch registers at each step of the handshake */
static void isp_log_gpios(struct t8010_isp *isp, const char *step)
{
	dev_dbg(isp->dev, "%s: GPIO %#x %#x %#x %#x %#x %#x %#x %#x\n", step,
		isp_rd(isp, ISP_GPIO(isp, 0)), isp_rd(isp, ISP_GPIO(isp, 1)),
		isp_rd(isp, ISP_GPIO(isp, 2)), isp_rd(isp, ISP_GPIO(isp, 3)),
		isp_rd(isp, ISP_GPIO(isp, 4)), isp_rd(isp, ISP_GPIO(isp, 5)),
		isp_rd(isp, ISP_GPIO(isp, 6)), isp_rd(isp, ISP_GPIO(isp, 7)));
}

/*
 * A9: a channel's buffer pools, logged; its metadata and frame pool
 * ids (types 0 and 1) and metadata size are kept. The firmware reports as
 * many records as +0xc asks for ("Not all the supported pools are
 * reported!" with 0).
 */
static void isp_pool_config(struct t8010_isp *isp, u32 ch)
{
	unsigned int i, records = isp->soc->pool_records ? isp->soc->pool_records : POOL_RECORDS;
	u32 *buf, len = 0x10 + 0x10 * records;	/* POOL_CONFIG_LEN; the A11's 0x1f0 */
	int ret;

	buf = kzalloc(len, GFP_KERNEL);
	if (!buf)
		return;
	buf[1] = CMD_CH_POOL_CONFIG_GET;
	buf[2] = ch;
	buf[3] = records;
	ret = isp_cmd(isp, isp->io, buf, len, len, 5000);
	dev_dbg(isp->dev, "channel %u: CH_BUFFER_POOL_CONFIG_GET %d, status %#x\n", ch, ret,
		buf[1] >> 16);
	for (i = 0; !ret && i < records; i++) {
		const u8 *r = (u8 *)buf + 0x10 + 0x10 * i;
		u16 type = get_unaligned_le16(r), id = get_unaligned_le16(r + 2);
		u32 size = get_unaligned_le32(r + 8);

		if (!memchr_inv(r, 0, 0x10))
			continue;
		dev_dbg(isp->dev, "channel %u pool %u: type %u id %u count %u size %#x: %*ph\n",
			ch, i, type, id, get_unaligned_le16(r + 6), size, 0x10, r);
		if (ch >= MAX_CAM_CHANS || type > POOL_PREVIEW)
			continue;
		isp->pool_id[ch][type] = id;
		if (type == POOL_META && size && size <= SZ_1M)
			isp->meta_size[ch] = size;
	}
	kfree(buf);
	if (ch < MAX_CAM_CHANS)
		dev_dbg(isp->dev, "channel %u: metadata pool %u (%#x bytes), frames pool %u\n", ch,
			isp_pool(isp, ch, POOL_META), isp_meta_size(isp, ch),
			isp_pool(isp, ch, POOL_PREVIEW));
}

static struct isp_chan *isp_find_chan(struct t8010_isp *isp, const char *name)
{
	unsigned int i;

	for (i = 0; i < isp->n_chan; i++)
		if (!strcmp(isp->chans[i].name, name))
			return &isp->chans[i];
	dev_err(isp->dev, "no channel %s\n", name);
	return NULL;
}

/*
 * The A11's firmware is a Mach-O image linked at 0, the base of the window:
 * copy what each segment has in the file to its address (the caller zeroed
 * the window). Returns the end of the image, its BSS included.
 */

#define MACHO_MAGIC_64		0xfeedfacf
#define MACHO_LC_SEGMENT_64	0x19

static bool isp_fw_is_macho(const struct firmware *fw)
{
	return fw->size >= 32 && get_unaligned_le32(fw->data) == MACHO_MAGIC_64;
}

static int isp_load_macho(struct t8010_isp *isp, const struct firmware *fw, u32 max)
{
	u32 ncmds = get_unaligned_le32(fw->data + 16);
	size_t off = 32;
	u64 end = 0;

	while (ncmds--) {
		const u8 *lc = fw->data + off;
		u64 vmaddr, vmsize, fileoff, filesize;
		u32 cmd, size;

		if (off + 8 > fw->size)
			return -EINVAL;
		cmd = get_unaligned_le32(lc);
		size = get_unaligned_le32(lc + 4);
		if (size < 8 || size > fw->size - off)
			return -EINVAL;
		off += size;
		if (cmd != MACHO_LC_SEGMENT_64)
			continue;
		if (size < 72)
			return -EINVAL;
		vmaddr = get_unaligned_le64(lc + 24);
		vmsize = get_unaligned_le64(lc + 32);
		fileoff = get_unaligned_le64(lc + 40);
		filesize = get_unaligned_le64(lc + 48);
		if (vmaddr > max || vmsize > max - vmaddr || filesize > vmsize ||
		    fileoff > fw->size || filesize > fw->size - fileoff)
			return -EINVAL;
		memcpy(isp->win + vmaddr, fw->data + fileoff, filesize);
		end = max(end, vmaddr + vmsize);
		dev_dbg(isp->dev, "segment %.16s: %#llx + %#llx (%#llx in the file)\n", lc + 8,
			vmaddr, vmsize, filesize);
	}
	return end ? PAGE_ALIGN(end) : -EINVAL;
}


/* the base the ISP's CPU adds to the firmware's addresses */
static u32 isp_fw_base(struct t8010_isp *isp)
{
	return isp->win_at0 ? 0 : lower_32_bits(isp->win_iova);
}

/*
 * Map the window at IOVA 0 as well. The DMA API hands out addresses from
 * the top of the DART's range and the window is this device's only
 * allocation, so nothing else comes to lie there.
 */
static int isp_map_at0(struct t8010_isp *isp)
{
	struct iommu_domain *dom = iommu_get_domain_for_dev(isp->dev);
	size_t off;
	int ret;

	if (!dom || isp->win_iova < isp->win_size)
		return -ENODEV;
	for (off = 0; off < isp->win_size; off += PAGE_SIZE) {
		void *va = isp->win + off;
		phys_addr_t pa = is_vmalloc_addr(va) ? page_to_phys(vmalloc_to_page(va)) :
						       virt_to_phys(va);

		ret = iommu_map(dom, off, pa, PAGE_SIZE, IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
		if (ret) {
			if (off)
				iommu_unmap(dom, 0, off);
			return ret;
		}
	}
	isp->win_at0 = true;
	return 0;
}

static int isp_boot(struct t8010_isp *isp, const char *fw_name)
{
	const struct isp_cpu *cpu = isp->soc->cpu;
	u32 fw_size = isp->soc->fw_size;
	u32 ipc_max = isp->soc->ipc_size ? isp->soc->ipc_size : IPC_SIZE;
	const struct firmware *fw;
	u32 n_chan, ipc_size, heap_size, rel, heap_rel = 0, table_rel, *args, args_rel;
	u32 mem;
	void *heap = NULL;
	unsigned int i;
	int ret;

	if (!isp->powered)
		return -EIO;
	if (isp->soc->needs_power_cycle && isp->fw_started) {
		dev_err(isp->dev, "power cycle the ISP before restarting the firmware\n");
		return -EIO;
	}
	isp_unboot(isp);

	ret = request_firmware(&fw, fw_name, isp->dev);
	if (ret)
		return ret;
	if (fw->size > fw_size && !isp_fw_is_macho(fw)) {
		release_firmware(fw);
		return -EFBIG;
	}

	isp->win_size = (size_t)(isp->boot_mb ? isp->boot_mb :
				 WIN_MB + isp->soc->win_pad_mb) << 20;
	isp->boot_mb = 0;
	isp->win = dma_alloc_coherent(isp->dev, isp->win_size, &isp->win_iova, GFP_KERNEL);
	if (!isp->win) {
		release_firmware(fw);
		return -ENOMEM;
	}
	if (isp->soc->base0) {
		ret = isp_map_at0(isp);
		if (ret) {
			release_firmware(fw);
			goto fail;
		}
	}
	memset(isp->win, 0, fw_size + ipc_max);
	if (isp_fw_is_macho(fw)) {
		ret = isp_load_macho(isp, fw, fw_size);
		if (ret < 0) {
			dev_err(isp->dev, "%s: not a firmware image this driver loads\n", fw_name);
			release_firmware(fw);
			goto fail;
		}
		/*
		 * What follows the image up to fw_size is the firmware's own:
		 * it keeps its page tables and its first heap there.
		 */
		if (ret > fw_size) {
			release_firmware(fw);
			ret = -EFBIG;
			goto fail;
		}
		/* the main memory the firmware assumes is its own (A12 images) */
		mem = isp->soc->fw_mem_off ?
		      get_unaligned_le32(isp->win + isp->soc->fw_mem_off) : 0;
		if (mem > fw_size) {
			dev_err(isp->dev, "%s wants %#x bytes of its own, the driver gives %#x\n",
				fw_name, mem, fw_size);
			release_firmware(fw);
			ret = -EFBIG;
			goto fail;
		}
	} else {
		memcpy(isp->win, fw->data, fw->size);
	}
	release_firmware(fw);
	isp->fw_size = fw_size;
	isp->ipc_size = ipc_max;
	dev_dbg(isp->dev, "%s: %zu MB window at %pad\n", fw_name, isp->win_size >> 20,
		&isp->win_iova);
	/*
	 * A bypassed access must not hit RAM. The A11's DART cannot map that
	 * high: there both DARTs and the SMMU of dart-isp have to translate.
	 */
	if (!isp->soc->dma_bits && isp->win_iova < SZ_2G) {
		ret = -ERANGE;
		goto fail;
	}

	ret = isp_heap_init(&isp->ipc_heap, fw_size, ipc_max, 6);
	if (!ret)
		ret = isp_heap_init(&isp->heap, fw_size + ipc_max,
				    isp->win_size - fw_size - ipc_max, PAGE_SHIFT);
	if (ret)
		goto fail;
	ret = -ENOMEM;

	/* the ISP may still run a previous firmware: stop it */
	if (isp_rd(isp, cpu->ctrl) || isp_rd(isp, ISP_GPIO(isp, 1)) == MAGIC_WARM)
		isp_stop_cpu(isp);
	for (i = 0; i < 8; i++)
		isp_wr(isp, ISP_GPIO(isp, i), 0);
	/* iOS (ISP_ResumeFirmware) starts the A12's CPU with GPIO7 = 1 */
	if (isp->soc->start_gpio7)
		isp_wr(isp, ISP_GPIO(isp, 7), 1);
	for (i = 0; i < isp->soc->n_pre_boot; i++)
		isp_wr(isp, isp->soc->pre_boot[i].off, isp->soc->pre_boot[i].val);

	/* The DART driver sets the SMMU in front of dart-isp to translate. */

	if (cpu->rvbar) {
		/* iOS (AppleH10CamIn, ISP version 9): RVBAR, then run */
		void __iomem *r = isp_reg(isp, cpu->rvbar);

		/*
		 * Clear CONTROL in ISP_SYS first so that writing 0x10
		 * always produces a rising edge.
		 */
		isp_wr(isp, cpu->ctrl, 0);
		/*
		 * The fabric gates are left alone: writing them 0 here (iOS's
		 * ISP_Suspend value) kept a cold firmware from waking
		 */
		isp->fw_started = true;
		writeq((isp_fw_base(isp) & 0xfffff800) | RVBAR_ATTR, r);
		dev_dbg(isp->dev, "RVBAR %#llx\n", readq(r));
	} else {
		isp->fw_started = true;
		isp_wr(isp, ISP_CPU_BASE(isp), isp_fw_base(isp));
		for (i = 0; i < cpu->n_zero; i++)
			isp_wr(isp, cpu->zero[i], 0);
		isp_wr(isp, cpu->mask, 0xfffff000);
	}
	isp_wr(isp, cpu->ctrl, cpu->run);

	ret = isp_wait_gpio(isp, 7, MAGIC_WAKE, "wake");
	if (ret)
		goto fail;
	isp_log_gpios(isp, "wake");
	n_chan = isp_rd(isp, ISP_GPIO(isp, 0));
	ipc_size = isp_rd(isp, ISP_GPIO(isp, 1)) + 1;
	heap_size = isp_rd(isp, ISP_GPIO(isp, 3));
	dev_dbg(isp->dev, "awake: %u channels, IPC %#x, heap %#x (GPIO2 %#x, GPIO4 %#x)\n",
		n_chan, ipc_size, heap_size, isp_rd(isp, ISP_GPIO(isp, 2)),
		isp_rd(isp, ISP_GPIO(isp, 4)));
	if (!n_chan || n_chan > MAX_CHANS || ipc_size > ipc_max - 0x1000) {
		ret = -EINVAL;
		goto fail;
	}
	if (!isp_alloc(isp, &isp->ipc_heap, ALIGN(ipc_size, 64), &rel)) {
		ret = -ENOMEM;
		goto fail;
	}
	if (heap_size) {
		heap = isp_alloc(isp, &isp->heap, ALIGN(max_t(u32, heap_size, 0x1000), PAGE_SIZE),
				 &heap_rel);
		if (!heap) {
			ret = -ENOMEM;
			goto fail;
		}
	}
	args = isp_alloc(isp, &isp->ipc_heap, 0xc0, &args_rel);
	if (!args) {
		ret = -ENOMEM;
		goto fail;
	}
	args[0] = isp_fw_base(isp);
	args[1] = rel;
	args[2] = fw_size;
	args[3] = max_t(size_t, isp->win_size, FW_WINDOW) - fw_size;	/* shared memory */
	args[4] = heap_rel;
	args[5] = heap ? ALIGN(max_t(u32, heap_size, 0x1000), PAGE_SIZE) : 0;
	args[6] = isp->platform_id;
	if (isp->soc->args_version >= 0x14)
		args[0xa] = ipc_size;
	args[0xf] = isp->soc->args_version;
	if (isp->soc->n_boot_cfg)
		memcpy(&args[0x10], isp->soc->boot_cfg, isp->soc->n_boot_cfg * sizeof(u32));
	/* pairs with the firmware's read of the arguments after MAGIC_ARGS */
	wmb();
	isp_wr(isp, ISP_GPIO(isp, 0), args_rel);
	isp_wr(isp, ISP_GPIO(isp, 7), MAGIC_ARGS);

	ret = isp_wait_gpio(isp, 7, MAGIC_WAKE, "channel table");
	if (ret)
		goto fail;
	isp_log_gpios(isp, "channel table");
	table_rel = isp_rd(isp, ISP_GPIO(isp, 0));
	for (i = 0; i < n_chan; i++) {
		u8 *e = isp_ptr(isp, table_rel + 0x100 * i, 0x100);
		struct isp_chan *c = &isp->chans[i];

		if (!e) {
			ret = -EINVAL;
			goto fail;
		}
		strscpy(c->name, e, sizeof(c->name));
		c->type = *(u32 *)(e + 0x40);
		c->src = *(u32 *)(e + 0x44);
		c->num = *(u32 *)(e + 0x48);
		c->rel = *(u32 *)(e + 0x4c);
		c->ring = isp_ptr(isp, c->rel, c->num * SLOT_SIZE);
		c->cursor = 0;
		dev_dbg(isp->dev, "channel %-12s type %u src %u slots %u at %#x, slot 0: %*ph\n",
			c->name, c->type, c->src, c->num, c->rel, 12, c->ring);
		if (!c->ring || !c->num || c->src > 31) {
			ret = -EINVAL;
			goto fail;
		}
	}
	isp->n_chan = n_chan;
	for (i = 0; i < n_chan; i++) {
		struct isp_chan *c = &isp->chans[i];
		unsigned int j;

		if (c->type == RING_H2T)
			for (j = 0; j < c->num; j++) {
				u32 *s = isp_slot(c, j);

				s[1] = 0;
				s[2] = 0;
				s[0] = 1;
			}
	}
	/* pairs with the firmware's read of the rings after MAGIC_WAKE */
	wmb();
	isp_wr(isp, ISP_GPIO(isp, 3), MAGIC_WAKE);
	ret = readx_poll_timeout(readl, isp_reg(isp, ISP_GPIO(isp, 3)), i, !i,
				 10000, 10000000);
	if (ret) {
		dev_err(isp->dev, "no ack of the channel table (GPIO3 %#x)\n", i);
		goto fail;
	}
	isp_log_gpios(isp, "table acked");

	isp->terminal = isp_find_chan(isp, "TERMINAL");
	isp->io = isp_find_chan(isp, "IO");
	isp->buf_h2t = isp_find_chan(isp, "BUF_H2T");
	isp->buf_t2h = isp_find_chan(isp, "BUF_T2H");
	isp->smalloc = isp_find_chan(isp, "SHAREDMALLOC");
	isp->io_t2h = isp_find_chan(isp, "IO_T2H");
	if (!isp->terminal || !isp->io || !isp->buf_h2t || !isp->buf_t2h || !isp->smalloc ||
	    !isp->io_t2h) {
		ret = -ENODEV;
		goto fail;
	}
	isp->buf_msgs = isp_alloc(isp, &isp->heap, isp->buf_h2t->num * BUF_MSG_SIZE,
				  &isp->buf_msgs_rel);
	if (!isp->buf_msgs) {
		ret = -ENOMEM;
		goto fail;
	}
	isp_wr(isp, ISP_IRQ_ENABLE(isp), 0xf);
	WRITE_ONCE(isp->booted, true);
	schedule_delayed_work(&isp->poll, msecs_to_jiffies(200));
	dev_dbg(isp->dev, "booted\n");
	if (isp->soc->chan_pools)
		isp_pool_defaults(isp);

	/* logging on, start, what is there */
	{
		u32 one = 1, reply[64], chans, ch;
		unsigned int o;

		isp_cmd_simple(isp, 0x4, 0xc, &one, 1, NULL);		/* PRINT_ENABLE */
		isp_upload_boot_seqs(isp);
		isp_cmd_simple(isp, 0x0, 0x8, NULL, 0, NULL);		/* START */
		if (!isp_cmd_simple(isp, 0x3, 0x1c, NULL, 0, reply)) {	/* CONFIG_GET */
			dev_dbg(isp->dev, "config: %*ph\n", 0x1c, reply);
			chans = min_t(u32, reply[3], MAX_CAM_CHANS);
			for (ch = 0; ch < chans; ch++) {
				if (isp_cmd_simple(isp, CMD_CH_INFO_GET, 200, &ch, 1, reply))
					continue;
				dev_dbg(isp->dev, "channel %u: present %#x, sensor %#x\n", ch,
					reply[0x60 / 4], reply[0x20 / 4]);
				/* not at info level: it holds the camera module's serial number */
				if (isp->soc->chan_pools)
					for (o = 0; o < 200; o += 32)
						dev_dbg(isp->dev, "channel %u info +%#04x: %*ph\n",
							ch, o, min(32U, 200 - o), (u8 *)reply + o);
				if (reply[0x60 / 4])
					isp_auto_setfile(isp, ch, reply);
				if (reply[0x60 / 4] && isp->soc->chan_pools)
					isp_pool_config(isp, ch);
			}
		}
	}
	return 0;

fail:
	dev_err(isp->dev, "boot failed: %d (GPIO %#x %#x %#x %#x %#x %#x %#x %#x)\n", ret,
		isp_rd(isp, ISP_GPIO(isp, 0)), isp_rd(isp, ISP_GPIO(isp, 1)),
		isp_rd(isp, ISP_GPIO(isp, 2)), isp_rd(isp, ISP_GPIO(isp, 3)),
		isp_rd(isp, ISP_GPIO(isp, 4)), isp_rd(isp, ISP_GPIO(isp, 5)),
		isp_rd(isp, ISP_GPIO(isp, 6)), isp_rd(isp, ISP_GPIO(isp, 7)));
	isp_service_terminal(isp);
	isp_unboot(isp);
	return ret;
}

/* the firmware for V4L2: up while a queue holds it or a buffer lives */

/*
 * Nobody uses the firmware: power it down in a moment. Programs often free
 * their buffers and allocate them again right away (PipeWire does, while it
 * negotiates), which would otherwise cost a firmware boot each time.
 */
static void isp_off_later(struct t8010_isp *isp)
{
	mod_delayed_work(system_percpu_wq, &isp->off_work, 2 * HZ);
}

/* the firmware, with a window of at least @mb MB (12 MP raw buffers need more) */
static int isp_get(struct t8010_isp *isp, unsigned int mb)
{
	unsigned int need_mb = max(mb, WIN_MB) + isp->soc->win_pad_mb;
	size_t need = (size_t)need_mb << 20;
	bool restart = false;
	int ret = 0;

	mutex_lock(&isp->lock);
	if (isp->booted && isp->win_size < need && !isp->users && !isp->vbufs) {
		isp_power_off(isp);	/* nobody holds it: boot again, bigger */
		restart = true;
	}
	if (isp->booted && isp->wedged && !isp->users && !isp->vbufs) {
		/* it kept buffers at the last stop: it no longer runs streams */
		dev_warn(isp->dev, "restarting the firmware: it kept buffers at the last stop\n");
		isp_power_off(isp);
		restart = true;
	}
	if (!isp->booted) {
		/*
		 * Switched off just now, its power domains are still on their
		 * way down: the A11's ISP only boots after they went off.
		 */
		if (!isp->powered && restart)
			msleep(300);
		if (!isp->powered)
			ret = isp_power_on(isp);
		isp->boot_mb = need_mb;
		if (!ret)
			ret = isp_boot(isp, isp->fw_default);
		if (ret && !isp->users && !isp->vbufs)
			isp_power_off(isp);
	}
	if (!ret && isp->win_size < need)
		ret = -EBUSY;	/* the other camera holds a smaller window */
	if (!ret)
		isp->users++;
	mutex_unlock(&isp->lock);
	return ret;
}

static void isp_put(struct t8010_isp *isp)
{
	mutex_lock(&isp->lock);
	if (!--isp->users && !isp->vbufs)
		isp_off_later(isp);
	mutex_unlock(&isp->lock);
}

static void isp_off_work(struct work_struct *work)
{
	struct t8010_isp *isp = container_of(work, struct t8010_isp, off_work.work);

	/* Without an ISP_SYS notifier we cannot tell when it is safe to restart. */
	if (isp->soc->needs_power_cycle && !isp->bus_pd)
		return;
	mutex_lock(&isp->lock);
	if (!isp->users && !isp->vbufs && isp->powered)
		isp_power_off(isp);
	mutex_unlock(&isp->lock);
}

/* V4L2 */

/*
 * Rear: 16:9 from the 2x2-binned 2048x1152 mode 5 (up to 120 fps, down to
 * 2.9 fps for long exposures), and above 120 fps from mode 3 (the same size
 * up to 240 fps, 5.5 fps at least; iOS's 240 fps slow motion), 4:3 from the
 * binned 2048x1536 mode 8, 4K (3840x2160) from the 4096x2304 mode 2 at 30 fps
 * as iOS records it (the mode reaches 60). Front: 3840x2160 (mode 2) and
 * 3120x2336 (mode 1), both up to 30 fps.
 */
/*
 * The rear's binned 2048x1152 is not enumerated, only taken when asked for:
 * camerabin records from the viewfinder's stream (one V4L2 stream, where
 * Android's camera source has two). A camera app that sizes its viewfinder
 * to the largest size of the video's aspect ratio, but records only
 * well-known sizes (1920x1080), would then ask that one stream for two
 * sizes, and recording would fail to negotiate.
 *
 * The window: about 85 MB for the firmware (its image, a 31 MB heap, 45 MB it
 * asks for at boot), then the raw buffers of the sensor mode (six, 10-bit
 * packed: rear binned 2.8 MB, 12 MP 14.6 MB; front 3840x2160 10.4 MB,
 * 3120x2336 and 3088x2320 9.1 MB), then the frames.
 */
static const struct isp_mode isp_rear_modes[] = {
	{ 1920, 1080, 5, 120, 192, 24 }, { 1280, 720, 5, 120, 192, 24 },
	{ 640, 360, 5, 120, 192, 24 }, { 2048, 1152, 5, 120, 192, 24, true },
	{ 1600, 1200, 8, 60, 192, 24 }, { 1024, 768, 8, 60, 192, 24 },
	{ 640, 480, 8, 60, 192, 24 }, { 2048, 1536, 8, 60, 192, 24 },
	/* 4K (six 11.8 MB raw buffers) */
	{ 3840, 2160, 2, 30, 288, 80, .uhd = true },
	/* full resolution, 12 MP */
	{ 4032, 3024, 1, 30, 288, 96 },
	/* above 120 fps: mode 3 (eight raw buffers at these rates) */
	{ 1280, 720, 3, 240, 192, 24, true }, { 640, 360, 3, 240, 192, 24, true },
};

static const struct isp_mode isp_front_modes[] = {
	{ 1920, 1080, 2, 30, 192, 72 }, { 1280, 720, 2, 30, 192, 72 },
	{ 640, 360, 2, 30, 192, 72 }, { 1600, 1200, 1, 30, 192, 64 },
	{ 1024, 768, 1, 30, 192, 64 }, { 640, 480, 1, 30, 192, 64 },
	/* 4K, the whole of mode 2 */
	{ 3840, 2160, 2, 30, 288, 72, .uhd = true },
	/* full resolution, 7 MP */
	{ 3088, 2320, 3, 30, 224, 64 },
};

/*
 * The A9 (6s): its presets by CH_CAMERA_CONFIG_GET, rear 4 (2048x1152, about
 * 60 fps) and 1 (4032x3024, 12 MP), front 0 (1376x968), 4 (1376x776) and 3
 * (2592x1936, 5 MP). The firmware sets the rate itself (no rate commands
 * without a set-file): rear preset 4 ran at about 60 fps, the others are
 * taken as 30. The raw buffers' room is a guess for 16 bits per pixel.
 */
#define S8000_REAR_169(w, h, ...)	\
	{ w, h, 4, 60, 192, 48, ##__VA_ARGS__, .crop_w = 2048, .crop_h = 1152 }
#define S8000_REAR_43(w, h)		\
	{ w, h, 1, 30, 320, 160, .crop_w = 4032, .crop_h = 3024 }
#define S8000_FRONT(w, h, preset, pw, ph, win, raw, ...)	\
	{ w, h, preset, 30, win, raw, ##__VA_ARGS__, .crop_w = pw, .crop_h = ph }

static const struct isp_mode isp_s8000_rear_modes[] = {
	S8000_REAR_169(1920, 1080), S8000_REAR_169(1280, 720), S8000_REAR_169(1024, 576),
	S8000_REAR_169(640, 360), S8000_REAR_169(2048, 1152, .unlisted = true),
	S8000_REAR_43(1600, 1200), S8000_REAR_43(1024, 768), S8000_REAR_43(640, 480),
	S8000_REAR_43(4032, 3024),
};

static const struct isp_mode isp_s8000_front_modes[] = {
	S8000_FRONT(1024, 720, 0, 1376, 968, 192, 32),
	S8000_FRONT(1376, 968, 0, 1376, 968, 192, 32),
	S8000_FRONT(1280, 720, 4, 1376, 776, 192, 32),
	S8000_FRONT(640, 360, 4, 1376, 776, 192, 32),
	S8000_FRONT(1376, 776, 4, 1376, 776, 192, 32, .unlisted = true),
	S8000_FRONT(1600, 1200, 3, 2592, 1936, 224, 96),
	S8000_FRONT(1024, 768, 3, 2592, 1936, 224, 96),
	S8000_FRONT(640, 480, 3, 2592, 1936, 224, 96),
	S8000_FRONT(2592, 1936, 3, 2592, 1936, 224, 96),
};

/*
 * The iPhone SE (N69/N69u, platform 0x84): the 6s's 12 MP rear camera
 * and a 1.2 MP front camera (OV9762, presets 1 1376x776 and 0 1280x960
 * at 30 fps).
 */
static const struct isp_mode isp_s8000_se_front_modes[] = {
	S8000_FRONT(1280, 720, 1, 1376, 776, 192, 32),
	S8000_FRONT(640, 360, 1, 1376, 776, 192, 32),
	S8000_FRONT(1376, 776, 1, 1376, 776, 192, 32, .unlisted = true),
	S8000_FRONT(1280, 960, 0, 1280, 960, 192, 32),
	S8000_FRONT(1024, 768, 0, 1280, 960, 192, 32),
	S8000_FRONT(640, 480, 0, 1280, 960, 192, 32),
};

/*
 * The iPad 6 (J71b, platform 0x26; J72b, 0x27) and iPad 7 (J171, 0x28;
 * J172, 0x29): an 8 MP rear and a 1.2 MP front camera.
 * The presets are the firmware's sensor mode tables for the sensors the
 * iPad's capabilities fit (1080p at 30 fps, 720p slow motion at 120 fps):
 * rear (sensor 0x229) 0 3272x2456 and 1 3272x1844 at 30 fps, 2 1636x924
 * binned at 120 and 3 1636x1228 binned at 60; front (OV9762) 0 1280x960
 * and 1 1376x776 at 30. The raw buffers are 10-bit packed as on the phones.
 */
static const struct isp_mode isp_j171_rear_modes[] = {
	{ 1920, 1080, 1, 30, 192, 48 }, { 1280, 720, 2, 120, 192, 24 },
	{ 640, 360, 2, 120, 192, 24 }, { 1600, 1200, 3, 60, 192, 24 },
	{ 1024, 768, 3, 60, 192, 24 }, { 640, 480, 3, 60, 192, 24 },
	/* full resolution, 8 MP */
	{ 3264, 2448, 0, 30, 288, 72 },
};

static const struct isp_mode isp_j171_front_modes[] = {
	{ 1280, 720, 1, 30, 192, 24 }, { 640, 360, 1, 30, 192, 24 },
	{ 1280, 960, 0, 30, 192, 24 }, { 1024, 768, 0, 30, 192, 24 },
	{ 640, 480, 0, 30, 192, 24 },
};

static const unsigned int isp_rates[] = { 240, 120, 60, 30, 24, 15 };

/* whether AE's rate can be set (otherwise the firmware's rate is used) */
static bool isp_has_rates(const struct t8010_isp *isp)
{
	return isp->soc->controls || isp->soc->rate_cmds;
}

static unsigned int isp_pick_rate(struct isp_video *v, const struct isp_mode *m,
				  unsigned int fps)
{
	unsigned int i;

	if (!isp_has_rates(v->isp))	/* the firmware's rate */
		return m->max_fps;
	for (i = 0; i < ARRAY_SIZE(isp_rates); i++)
		if (isp_rates[i] <= m->max_fps && isp_rates[i] <= max(fps, 15U))
			return isp_rates[i];
	return 15;
}

/* under isp->lock */
/*
 * AE's rate: fixed at @v->fps (CH_AE_FRAME_RATE_MAX_SET and _MIN_SET), as
 * iOS records video; AE makes up for a dim scene with gain. Slow motion ran
 * at half its rate in a dim scene without the floor, and 30 fps at about 20
 * with a floor at half. The floor goes down first, so that it never stands
 * above the cap.
 */
static int isp_set_rate(struct t8010_isp *isp, struct isp_video *v)
{
	u32 max[2] = { v->ch, v->fps * 256 }, low[2] = { v->ch, v->fps * 128 };
	u32 fixed[2] = { v->ch, v->fps * 256 };

	if (!isp_has_rates(isp))
		return 0;
	return isp_cmd_simple(isp, CMD_CH_AE_FPS_MIN, 0x10, low, 2, NULL) ?:
	       isp_cmd_simple(isp, CMD_CH_AE_FPS_MAX, 0x10, max, 2, NULL) ?:
	       isp_cmd_simple(isp, CMD_CH_AE_FPS_MIN, 0x10, fixed, 2, NULL);
}

/* NV12 (output format 0) or YUYV (format 1: one plane, packed 4:2:2) */
static bool isp_yuyv(u32 pixfmt)
{
	return pixfmt == V4L2_PIX_FMT_YUYV;
}

static void isp_fill_fmt(const struct isp_mode *m, u32 pixfmt, struct v4l2_pix_format *f)
{
	memset(f, 0, sizeof(*f));
	f->width = m->width;
	f->height = m->height;
	f->pixelformat = isp_yuyv(pixfmt) ? V4L2_PIX_FMT_YUYV : V4L2_PIX_FMT_NV12;
	f->field = V4L2_FIELD_NONE;
	if (isp_yuyv(pixfmt)) {
		f->bytesperline = ALIGN(2 * m->width, 64);
		f->sizeimage = f->bytesperline * m->height;
	} else {
		f->bytesperline = ALIGN(m->width, 64);
		f->sizeimage = f->bytesperline * m->height * 3 / 2;
	}
	/* full-range BT.601 (range 0 in the output config), as iOS's '420f' */
	f->colorspace = V4L2_COLORSPACE_SRGB;
	f->ycbcr_enc = V4L2_YCBCR_ENC_601;
	f->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	f->xfer_func = V4L2_XFER_FUNC_SRGB;
}

/*
 * @v's format for @m: on the A9 NV12 only, at output range 1, which reads as
 * video range (black at 16 in a dark room)
 */
static void isp_video_fmt(struct isp_video *v, const struct isp_mode *m, u32 pixfmt,
			  struct v4l2_pix_format *f)
{
	isp_fill_fmt(m, v->isp->soc->controls ? pixfmt : V4L2_PIX_FMT_NV12, f);
	if (v->isp->soc->a8_stream)
		f->quantization = V4L2_QUANTIZATION_LIM_RANGE;
}

/*
 * 3840x2160 only with the "UHD Video" control: a camera app that sizes its
 * video viewfinder to the largest size of the recording's aspect ratio
 * can't record 1080p from a 4K viewfinder (as with 2048x1152, see
 * isp_rear_modes), and an application that picks the largest size should
 * not get 4K by default.
 */
static bool isp_mode_visible(struct isp_video *v, const struct isp_mode *m)
{
	return !m->uhd || READ_ONCE(v->uhd);
}

static const struct isp_mode *isp_find_mode(struct isp_video *v, u32 w, u32 h)
{
	const struct isp_mode *best = &v->modes[0];
	unsigned int i, d, bd = UINT_MAX;

	for (i = 0; i < v->n_modes; i++) {
		if (!isp_mode_visible(v, &v->modes[i]))
			continue;
		d = abs((int)v->modes[i].width - (int)w) + abs((int)v->modes[i].height - (int)h);
		if (d < bd) {
			bd = d;
			best = &v->modes[i];
		}
	}
	return best;
}

/*
 * Of the modes of @m's size, the one for @fps: the one with the lowest top
 * rate that reaches @fps (slower sensor modes allow longer exposures), else
 * the fastest.
 */
static const struct isp_mode *isp_mode_for_rate(struct isp_video *v, const struct isp_mode *m,
						unsigned int fps)
{
	const struct isp_mode *best = m;
	unsigned int i;

	for (i = 0; i < v->n_modes; i++) {
		const struct isp_mode *c = &v->modes[i];

		if (c->width != m->width || c->height != m->height || !isp_mode_visible(v, c))
			continue;
		if (best->max_fps >= fps ? c->max_fps >= fps && c->max_fps < best->max_fps :
					   c->max_fps > best->max_fps)
			best = c;
	}
	return best;
}

/*
 * Rates above 60 fps (slow motion) only with the "High Frame Rate" control:
 * an application that asks for no rate gets the highest offered (GStreamer's
 * v4l2src does), and it should not get 120 or 240 fps by default.
 */
static unsigned int isp_rate_cap(struct isp_video *v)
{
	return READ_ONCE(v->hfr) ? 240 : 60;
}

/* the top rate of @m's size, over its sensor modes */
static unsigned int isp_size_max_fps(struct isp_video *v, const struct isp_mode *m)
{
	unsigned int i, max = m->max_fps;

	for (i = 0; i < v->n_modes; i++)
		if (v->modes[i].width == m->width && v->modes[i].height == m->height)
			max = max_t(unsigned int, max, v->modes[i].max_fps);
	return min(max, isp_rate_cap(v));
}

/* whether @rate is offered for @m's size */
static bool isp_rate_offered(struct isp_video *v, const struct isp_mode *m, unsigned int rate)
{
	if (!isp_has_rates(v->isp))	/* the firmware's rate only */
		return rate == m->max_fps;
	return rate <= isp_size_max_fps(v, m);
}

/*
 * A frame that did not make it: an error, or back to the queue while the
 * stream starts (it failed with frames in the firmware, on the A9)
 */
static enum vb2_buffer_state isp_vb_fail_state(struct isp_video *v)
{
	return v && v->starting ? VB2_BUF_STATE_QUEUED : VB2_BUF_STATE_ERROR;
}

/* the firmware returned a V4L2 frame */
static void isp_video_buf_done(struct t8010_isp *isp, struct isp_buf *b)
{
	struct isp_video *v = isp->streaming;
	struct vb2_v4l2_buffer *vb = &b->vb->vb;
	u64 now = ktime_get_ns(), t = now;

	/* the newest capture time, if fresh (< 250 ms) and later than the last stamp */
	if (v && v->ts_valid && v->cap_ns > v->last_ns &&
	    v->cap_ns <= now && now - v->cap_ns < 250 * NSEC_PER_MSEC)
		t = v->cap_ns;
	if (v)
		v->last_ns = t;
	vb->vb2_buf.timestamp = t;
	vb->field = V4L2_FIELD_NONE;
	vb->sequence = v ? v->sequence++ : 0;
	vb2_set_plane_payload(&vb->vb2_buf, 0, v ? v->fmt.sizeimage : 0);
	vb2_buffer_done(&vb->vb2_buf, v && !v->stopping ? VB2_BUF_STATE_DONE :
				      isp_vb_fail_state(v));
}

/* a command on @ch with payload words from +0xc; under isp->lock */
static int isp_ch_cmd(struct t8010_isp *isp, u32 ch, u16 op, u32 len, const u32 *args,
		      unsigned int n)
{
	u32 a[8] = { ch };

	if (n > ARRAY_SIZE(a) - 1)
		return -EINVAL;
	if (n)
		memcpy(&a[1], args, 4 * n);
	return isp_cmd_simple(isp, op, len, a, n + 1, NULL);
}

/* EV bias in thirds of a stop, -2..+2 EV: round(256 * 2^(k/3)) */
static const s64 isp_ev_mev[] = { -2000, -1667, -1333, -1000, -667, -333, 0,
				  333, 667, 1000, 1333, 1667, 2000 };
static const u16 isp_ev_mult[] = { 64, 81, 102, 128, 161, 203, 256, 323, 406, 512, 645, 813, 1024 };

/* exposure: auto, manual (AE locked, time and gain fixed) or shutter priority */
static int isp_apply_exposure(struct t8010_isp *isp, struct isp_video *v)
{
	/* analogue gain up to 8x (what AE uses before it adds ISP gain), the ISP the rest */
	u32 again = min(v->set.again, 0x800);
	u32 dgain = DIV_ROUND_CLOSEST(v->set.again * 0x100, again);
	u32 ch = v->ch, time = v->set.exp_us, zero = 0, one = 1;
	u32 man[5] = { time, again | dgain << 16, 0x100, 0, 0 };
	int ret;

	switch (v->set.exp_auto) {
	case V4L2_EXPOSURE_MANUAL:
		ret = isp_ch_cmd(isp, ch, CMD_CH_AE_MANUAL_MODE, 0x10, &zero, 1);
		if (!ret)
			ret = isp_ch_cmd(isp, ch, CMD_CH_AE_LOCK, 0xc, NULL, 0);
		if (!ret)
			ret = isp_ch_cmd(isp, ch, CMD_CH_AE_MANUAL, 0x20, man, 5);
		return ret;
	case V4L2_EXPOSURE_SHUTTER_PRIORITY:
		ret = isp_ch_cmd(isp, ch, CMD_CH_AE_MANUAL_MODE, 0x10, &one, 1);
		if (!ret)
			ret = isp_ch_cmd(isp, ch, CMD_CH_AE_UNLOCK, 0xc, NULL, 0);
		if (!ret)
			ret = isp_ch_cmd(isp, ch, CMD_CH_AE_TIME, 0x10, &time, 1);
		return ret;
	default:
		ret = isp_ch_cmd(isp, ch, CMD_CH_AE_MANUAL_MODE, 0x10, &zero, 1);
		if (!ret)
			ret = isp_ch_cmd(isp, ch, v->set.lock & V4L2_LOCK_EXPOSURE ?
					 CMD_CH_AE_LOCK : CMD_CH_AE_UNLOCK, 0xc, NULL, 0);
		return ret;
	}
}

static int isp_apply_bias(struct t8010_isp *isp, struct isp_video *v)
{
	u32 args[2] = { isp_ev_mult[v->set.ev], 0 };

	return isp_ch_cmd(isp, v->ch, CMD_CH_AE_BIAS, 0x14, args, 2);
}

/* white balance: auto (unless locked) or a colour temperature (AWB locked) */
static int isp_apply_wb(struct t8010_isp *isp, struct isp_video *v)
{
	u32 cct[2] = { v->set.wb_temp, 0 };
	int ret;

	if (v->set.awb)
		return isp_ch_cmd(isp, v->ch, v->set.lock & V4L2_LOCK_WHITE_BALANCE ?
				  CMD_CH_AWB_LOCK : CMD_CH_AWB_UNLOCK, 0xc, NULL, 0);
	ret = isp_ch_cmd(isp, v->ch, CMD_CH_AWB_LOCK, 0xc, NULL, 0);
	if (!ret)
		ret = isp_ch_cmd(isp, v->ch, CMD_CH_AWB_CCT, 0x14, cct, 2);
	return ret;
}

/*
 * Focus (rear): continuous AF (stopped while locked) or a lens position (0 far
 * ... 255 near). Continuous AF does not scan by itself while the scene stays
 * the same, so it starts with a one-shot scan.
 */
static int isp_apply_focus(struct t8010_isp *isp, struct isp_video *v)
{
	u32 af = v->set.focus_auto && !(v->set.lock & V4L2_LOCK_FOCUS);
	u32 pos[2] = { v->set.focus, 0 };
	int ret;

	if (!v->set.focus_auto) {
		v->af_on = false;
		return isp_ch_cmd(isp, v->ch, CMD_CH_FOCUS_POSITION, 0x14, pos, 2);
	}
	ret = isp_ch_cmd(isp, v->ch, CMD_CH_AF_CONTINUOUS, 0x10, &af, 1);
	if (!ret && af && !v->af_on)
		ret = isp_ch_cmd(isp, v->ch, CMD_CH_AF_ONE_SHOT, 0xc, NULL, 0);
	if (!ret)
		v->af_on = af;
	return ret;
}

static int isp_apply_controls(struct t8010_isp *isp, struct isp_video *v)
{
	int ret;

	/*
	 * The H6ISP firmware (has_3a) drops a manual exposure when the AE bias
	 * update arrives after it: bias first there.
	 */
	if (isp->soc->has_3a && v->set.exp_auto == V4L2_EXPOSURE_MANUAL)
		ret = isp_apply_bias(isp, v) ?: isp_apply_exposure(isp, v);
	else
		ret = isp_apply_exposure(isp, v) ?: isp_apply_bias(isp, v);
	if (!ret)
		ret = isp_apply_wb(isp, v);
	v->af_on = false;
	if (!ret && v->focus_auto)
		ret = isp_apply_focus(isp, v);
	return ret;
}

/*
 * The metadata buffers, queued, and the spare frame buffers of a stream that
 * starts; under isp->lock
 */
static int isp_stream_bufs(struct t8010_isp *isp, struct isp_video *v)
{
	u32 ch = v->ch;
	unsigned int idx[META_BUFS], i;

	/* metadata buffers: ours, requeued as they come back */
	for (i = 0; i < META_BUFS; i++) {
		int tag = isp_tag_alloc(isp);
		struct isp_buf *b;

		v->meta[i] = tag;
		if (tag < 0)
			return tag;
		b = &isp->bufs[tag];
		b->size = ALIGN(isp->soc->chan_pools ? isp_meta_size(isp, ch) : META_SIZE, PAGE_SIZE);
		b->pool = isp_pool(isp, ch, POOL_META);
		if (!isp_alloc(isp, &isp->heap, b->size, &b->rel)) {
			b->used = false;
			v->meta[i] = -1;
			return -ENOMEM;
		}
		idx[i] = tag;
	}
	/* the spare frame buffers, queued when needed (isp_spare_check()) */
	v->dropped = 0;
	for (i = 0; i < SPARE_BUFS; i++) {
		int tag = isp_tag_alloc(isp);
		struct isp_buf *b;

		v->spare[i] = tag;
		if (tag < 0)
			break;
		b = &isp->bufs[tag];
		b->size = PAGE_ALIGN(v->fmt.sizeimage);
		b->plane1 = isp_yuyv(v->fmt.pixelformat) ? 0 : v->fmt.bytesperline * v->fmt.height;
		b->pool = isp_pool(isp, ch, POOL_PREVIEW);
		if (!isp_alloc(isp, &isp->heap, b->size, &b->rel)) {
			b->used = false;
			v->spare[i] = -1;
			dev_warn(isp->dev, "%s: no room for spare frame buffer %u\n",
				 v->vdev.name, i);
			break;
		}
	}
	return isp_queue_bufs(isp, idx, META_BUFS);
}

/* under isp->lock */
static int isp_stream_start(struct t8010_isp *isp, struct isp_video *v)
{
	const struct isp_mode *m = v->mode;
	u32 stride = v->fmt.bytesperline, ch = v->ch;
	u32 sel[2] = { ch, m->preset }, on[2] = { ch, 1 };
	bool yuyv = isp_yuyv(v->fmt.pixelformat);
	/*
	 * +0x14 range: 0 full (iOS '420f', what the format says), 1/2 video range;
	 * +0x18 format: 0 two planes 4:2:0, 1 one plane packed 4:2:2 (Y U Y V)
	 */
	u32 out[12] = { ch, m->width, m->height, 0, yuyv, stride, yuyv ? 0 : stride, 0, 0,
			m->height, 0, m->width };
	int ret;

	ret = isp_cmd_simple(isp, CMD_CH_CONFIG_SELECT, 0x10, sel, 2, NULL);
	if (!ret)
		ret = isp_cmd_simple(isp, CMD_CH_OUTPUT_CONFIG, 0x38, out, 12, NULL);
	if (!ret)
		ret = isp_cmd_simple(isp, CMD_CH_PREVIEW_STREAM, 0x10, on, 2, NULL);
	/*
	 * CH_START allocates the raw buffers: six, two more if AE may go to
	 * 120 fps, each 10 bits per pixel packed instead of 16 with {1, 0}.
	 */
	if (!ret)
		ret = isp_cmd_simple(isp, CMD_CH_SIF_PIXEL_FORMAT, 0x10, (u32[]){ ch, 1 }, 2, NULL);
	if (!ret)
		ret = isp_set_rate(isp, v);
	if (!ret)
		ret = isp_cmd_simple(isp, CMD_CH_START, 0xc, &ch, 1, NULL);
	if (!ret)
		ret = isp_set_rate(isp, v);
	if (!ret)
		ret = isp_apply_controls(isp, v);
	if (ret)
		return ret;
	return isp_stream_bufs(isp, v);
}

/* the camera's largest size: what a photo takes */
static bool isp_mode_largest(const struct isp_cam *cam, const struct isp_mode *m)
{
	unsigned int i;

	for (i = 0; i < cam->n_modes; i++)
		if (cam->modes[i].width * cam->modes[i].height > m->width * m->height)
			return false;
	return true;
}

/*
 * The A8's stream setup, which the A9's firmware streams with: buffer
 * recycling, the crop (the whole preset), the output at range 1, SIF format
 * {3, 1}, and the metadata and frame buffers queued before CH_START. No rate
 * or 3A commands: there is no set-file for it yet. Under isp->lock; @v
 * streams from here on, the caller undoes that if this fails.
 */
static int isp_stream_start_a8(struct t8010_isp *isp, struct isp_video *v)
{
	const struct isp_mode *m = v->mode;
	u32 stride = v->fmt.bytesperline, ch = v->ch;
	u32 sel[2] = { ch, m->preset }, on[2] = { ch, 1 };
	u32 crop[5] = { ch, 0, 0, m->crop_w, m->crop_h };
	/* +0x14 range 1, +0x18 format 0 (two planes 4:2:0), the strides */
	u32 out[7] = { ch, m->width, m->height, 1, 0, stride, stride };
	struct isp_vb *ivb, *batch[BUF_MSG_MAX];
	unsigned int idx[BUF_MSG_MAX], i, n;
	int ret;

	ret = isp_cmd_simple(isp, CMD_CH_CONFIG_SELECT, 0x10, sel, 2, NULL);
	if (!ret)	/* CH_BUFFER_RECYCLE_MODE_SET 1 */
		ret = isp_cmd_simple(isp, CMD_CH_RECYCLE_MODE, 0x10, on, 2, NULL);
	if (!ret)
		ret = isp_cmd_simple(isp, CMD_CH_RECYCLE_START, 0xc, &ch, 1, NULL);
	if (!ret)
		ret = isp_cmd_simple(isp, CMD_CH_CROP, 0x1c, crop, 5, NULL);
	if (!ret)
		ret = isp_cmd_simple(isp, CMD_CH_OUTPUT_CONFIG, 0x38, out, 7, NULL);
	if (!ret)
		ret = isp_cmd_simple(isp, CMD_CH_PREVIEW_STREAM, 0x10, on, 2, NULL);
	if (!ret)
		ret = isp_cmd_simple(isp, CMD_CH_SIF_PIXEL_FORMAT, 0x10, (u32[]){ ch, 0x103 }, 2,
				     NULL);
	if (ret)
		return ret;
	/* frames may come back during CH_START: they are @v's */
	isp->streaming = v;
	ret = isp_stream_bufs(isp, v);
	while (!ret && !list_empty(&v->pending)) {
		n = 0;
		list_for_each_entry(ivb, &v->pending, list) {
			batch[n] = ivb;
			idx[n] = ivb->tag;
			if (++n == BUF_MSG_MAX)
				break;
		}
		ret = isp_queue_bufs(isp, idx, n);
		for (i = 0; !ret && i < n; i++)
			list_del_init(&batch[i]->list);
	}
	if (!ret)
		ret = isp_cmd_simple(isp, CMD_CH_START, 0xc, &ch, 1, NULL);
	if (!ret) {
		/*
		 * AE's rate: from the preset's down to half of it, so that a dim
		 * scene gets a longer exposure, as iOS's camera preview does. With
		 * the firmware's default, the front camera's morning-light frames
		 * stayed at a mean of 42 of 255; with the floor lowered, AE took
		 * longer exposures and they rose. The floor goes down first, so it
		 * never stands above the cap.
		 *
		 * The largest size, which a photo takes, keeps the preset's rate:
		 * at half, an evening room's light gave 1/12 s exposures from a
		 * 24 fps preset, too long to hold a tablet still, and the photos
		 * were blurred. AE makes up with gain instead.
		 */
		bool photo = isp_mode_largest(v->cam, m);
		u32 low[2] = { ch, m->max_fps * (photo ? 256 : 128) };
		u32 cap[2] = { ch, m->max_fps * 256 };

		if (isp_cmd_simple(isp, CMD_CH_AE_FPS_MIN, 0x10, low, 2, NULL) ||
		    isp_cmd_simple(isp, CMD_CH_AE_FPS_MAX, 0x10, cap, 2, NULL))
			dev_warn(isp->dev, "channel %u: AE rate %u..%u fps not taken\n", ch,
				 photo ? m->max_fps : m->max_fps / 2, m->max_fps);
	}
	if (!ret && isp->soc->has_3a)
		ret = isp_apply_controls(isp, v);
	if (!ret && v->cam->af && !isp->soc->has_3a) {
		u32 af_en[2] = { ch, 1 };

		if (isp_cmd_simple(isp, CMD_CH_AF_CONTINUOUS, 0x10, af_en, 2, NULL) ||
		    isp_cmd_simple(isp, CMD_CH_AF_ONE_SHOT, 0xc, &ch, 1, NULL))
			dev_warn(isp->dev, "channel %u: continuous AF not taken\n", ch);
	}
	return ret;
}

/* the firmware still holds frames or @v's metadata buffers */
static bool isp_video_busy(struct t8010_isp *isp, struct isp_video *v)
{
	unsigned int i;

	for (i = 0; i < MAX_BUFS; i++)
		if (isp->bufs[i].used && isp->bufs[i].vb && isp->bufs[i].queued)
			return true;
	for (i = 0; i < META_BUFS; i++)
		if (v->meta[i] >= 0 && isp->bufs[v->meta[i]].queued)
			return true;
	for (i = 0; i < SPARE_BUFS; i++)
		if (v->spare[i] >= 0 && isp->bufs[v->spare[i]].queued)
			return true;
	return false;
}

/* under isp->lock: stop the channel and get every buffer back */
static void isp_stream_stop(struct t8010_isp *isp, struct isp_video *v)
{
	unsigned long end = jiffies + HZ;
	u32 ch = v->ch;
	unsigned int i;

	isp_cmd_simple(isp, CMD_CH_STOP, 0xc, &ch, 1, NULL);
	isp_cmd_simple(isp, CMD_CH_BUFFER_RETURN, 0xc, &ch, 1, NULL);
	while (isp_video_busy(isp, v) && time_before(jiffies, end)) {
		isp_service(isp);
		usleep_range(1000, 2000);
	}
	for (i = 0; i < MAX_BUFS; i++) {
		struct isp_buf *b = &isp->bufs[i];

		if (b->used && b->vb && b->queued) {
			dev_warn(isp->dev, "buffer %u not returned\n", i);
			isp->wedged = true;
			b->queued = false;
			vb2_buffer_done(&b->vb->vb.vb2_buf, isp_vb_fail_state(v));
		}
	}
	for (i = 0; i < META_BUFS; i++) {
		struct isp_buf *b;

		if (v->meta[i] < 0)
			continue;
		b = &isp->bufs[v->meta[i]];
		v->meta[i] = -1;
		if (b->queued) {	/* the firmware may still write it: keep it */
			dev_warn(isp->dev, "metadata buffer not returned\n");
			isp->wedged = true;
			continue;
		}
		isp_free(isp, &isp->heap, isp->win + b->rel, b->size);
		b->used = false;
	}
	for (i = 0; i < SPARE_BUFS; i++) {
		struct isp_buf *b;

		if (v->spare[i] < 0)
			continue;
		b = &isp->bufs[v->spare[i]];
		v->spare[i] = -1;
		if (b->queued) {
			dev_warn(isp->dev, "spare frame buffer not returned\n");
			isp->wedged = true;
		} else {
			isp_free(isp, &isp->heap, isp->win + b->rel, b->size);
			b->used = false;
		}
	}
	if (v->dropped)
		dev_dbg(isp->dev, "%s: %u frames dropped (the application held every buffer)\n",
			v->vdev.name, v->dropped);
}

/* vb2 memory: pieces of the window, mapped to user space page by page */

static void isp_vb2_put(void *priv)
{
	struct isp_vbuf *buf = priv;
	struct t8010_isp *isp = buf->isp;

	if (!refcount_dec_and_test(&buf->refcount))
		return;
	if (buf->own) {
		vfree(buf->vaddr);
		kfree(buf);
		return;
	}
	mutex_lock(&isp->lock);
	isp_free(isp, &isp->heap, buf->vaddr, buf->size);
	if (!--isp->vbufs && !isp->users)
		isp_off_later(isp);
	mutex_unlock(&isp->lock);
	kfree(buf);
}

/*
 * The queue has let @buf go but a dma-buf (PipeWire keeps one) still holds
 * it: copy it out of the window so that the window and the firmware can go.
 * Only while nothing maps it; else again when the last mapping goes.
 */
static void isp_vbuf_leave_window(struct isp_vbuf *buf)
{
	struct t8010_isp *isp = buf->isp;
	void *copy;

	if (!READ_ONCE(buf->released) || READ_ONCE(buf->own) ||
	    refcount_read(&buf->refcount) < 2)
		return;
	copy = vmalloc(buf->size);
	if (!copy)
		return;
	mutex_lock(&isp->lock);
	if (!buf->pins && !buf->own && refcount_read(&buf->refcount) > 1) {
		memcpy(copy, buf->vaddr, buf->size);
		isp_free(isp, &isp->heap, buf->vaddr, buf->size);
		buf->vaddr = copy;
		buf->own = true;
		copy = NULL;
		if (!--isp->vbufs && !isp->users)
			isp_off_later(isp);
	}
	mutex_unlock(&isp->lock);
	vfree(copy);
}

static void isp_vbuf_unpin(struct isp_vbuf *buf)
{
	mutex_lock(&buf->isp->lock);
	buf->pins--;
	mutex_unlock(&buf->isp->lock);
	isp_vbuf_leave_window(buf);
}

/* the vb2 queue's reference */
static void isp_vb2_release(void *priv)
{
	struct isp_vbuf *buf = priv;

	WRITE_ONCE(buf->released, true);
	isp_vbuf_leave_window(buf);
	isp_vb2_put(buf);
}

/* the buffer's pages, pinned (a mapping) until isp_vbuf_unpin() */
static struct page **isp_vbuf_pin_pages(struct isp_vbuf *buf)
{
	unsigned long i, n = buf->size >> PAGE_SHIFT;
	struct page **pages;

	pages = kvmalloc_array(n, sizeof(*pages), GFP_KERNEL);
	if (!pages)
		return NULL;
	mutex_lock(&buf->isp->lock);
	for (i = 0; i < n; i++)
		pages[i] = vmalloc_to_page(buf->vaddr + i * PAGE_SIZE);
	buf->pins++;
	mutex_unlock(&buf->isp->lock);
	return pages;
}

static void *isp_vb2_alloc(struct vb2_buffer *vb, struct device *dev, unsigned long size)
{
	struct isp_video *v = vb2_get_drv_priv(vb->vb2_queue);
	struct t8010_isp *isp = v->isp;
	struct isp_vbuf *buf;

	buf = kzalloc_obj(*buf);
	if (!buf)
		return ERR_PTR(-ENOMEM);
	size = PAGE_ALIGN(size);
	mutex_lock(&isp->lock);
	buf->vaddr = isp->booted ? isp_alloc(isp, &isp->heap, size, &buf->rel) : NULL;
	if (buf->vaddr)
		isp->vbufs++;
	mutex_unlock(&isp->lock);
	if (!buf->vaddr) {
		kfree(buf);
		return ERR_PTR(-ENOMEM);
	}
	buf->isp = isp;
	buf->size = size;
	refcount_set(&buf->refcount, 1);
	return buf;
}

static void isp_vm_open(struct vm_area_struct *vma)
{
	struct isp_vbuf *buf = vma->vm_private_data;

	mutex_lock(&buf->isp->lock);
	buf->pins++;
	mutex_unlock(&buf->isp->lock);
	refcount_inc(&buf->refcount);
}

static void isp_vm_close(struct vm_area_struct *vma)
{
	struct isp_vbuf *buf = vma->vm_private_data;

	isp_vbuf_unpin(buf);
	isp_vb2_put(buf);
}

static const struct vm_operations_struct isp_vm_ops = {
	.open = isp_vm_open,
	.close = isp_vm_close,
};

static int isp_vb2_mmap(void *priv, struct vm_area_struct *vma)
{
	struct isp_vbuf *buf = priv;
	struct page **pages;
	int ret;

	if (vma->vm_end - vma->vm_start > buf->size)
		return -EINVAL;
	pages = isp_vbuf_pin_pages(buf);
	if (!pages)
		return -ENOMEM;
	vma->vm_pgoff = 0;
	/* the window is mapped uncached (the ISP is not coherent): the same here */
	if (!buf->own)
		vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
	ret = vm_map_pages(vma, pages, buf->size >> PAGE_SHIFT);
	kvfree(pages);
	if (ret) {
		isp_vbuf_unpin(buf);
		return ret;
	}
	vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);
	vma->vm_private_data = buf;
	vma->vm_ops = &isp_vm_ops;
	refcount_inc(&buf->refcount);	/* pinned above */
	return 0;
}

/*
 * dma-buf export: the buffer's pages, mapped for each importer (display,
 * GPU) through its own IOMMU. The CPU only ever sees them uncached, so no
 * cache maintenance. The dma-buf holds a buffer reference.
 */
struct isp_dmabuf_attach {
	struct sg_table sgt;
	enum dma_data_direction dir;
	unsigned long attrs;	/* no cache maintenance for the uncached window */
};

static int isp_dmabuf_attach(struct dma_buf *dbuf, struct dma_buf_attachment *at)
{
	struct isp_vbuf *buf = dbuf->priv;
	struct isp_dmabuf_attach *a;
	struct page **pages;
	int ret;

	a = kzalloc_obj(*a);
	if (!a)
		return -ENOMEM;
	pages = isp_vbuf_pin_pages(buf);
	if (!pages) {
		kfree(a);
		return -ENOMEM;
	}
	a->attrs = buf->own ? 0 : DMA_ATTR_SKIP_CPU_SYNC;
	ret = sg_alloc_table_from_pages(&a->sgt, pages, buf->size >> PAGE_SHIFT, 0, buf->size,
					GFP_KERNEL);
	kvfree(pages);
	if (ret) {
		isp_vbuf_unpin(buf);
		kfree(a);
		return ret;
	}
	a->dir = DMA_NONE;
	at->priv = a;
	return 0;
}

static void isp_dmabuf_detach(struct dma_buf *dbuf, struct dma_buf_attachment *at)
{
	struct isp_dmabuf_attach *a = at->priv;

	if (a->dir != DMA_NONE)
		dma_unmap_sgtable(at->dev, &a->sgt, a->dir, a->attrs);
	sg_free_table(&a->sgt);
	kfree(a);
	isp_vbuf_unpin(dbuf->priv);
}

static struct sg_table *isp_dmabuf_map(struct dma_buf_attachment *at,
				       enum dma_data_direction dir)
{
	struct isp_dmabuf_attach *a = at->priv;

	if (a->dir == dir)
		return &a->sgt;
	if (a->dir != DMA_NONE)
		dma_unmap_sgtable(at->dev, &a->sgt, a->dir, a->attrs);
	a->dir = DMA_NONE;
	if (dma_map_sgtable(at->dev, &a->sgt, dir, a->attrs))
		return ERR_PTR(-EIO);
	a->dir = dir;
	return &a->sgt;
}

static void isp_dmabuf_unmap(struct dma_buf_attachment *at, struct sg_table *sgt,
			     enum dma_data_direction dir)
{
	/* stays mapped until detach */
}

static int isp_vb2_mmap(void *priv, struct vm_area_struct *vma);

static int isp_dmabuf_mmap(struct dma_buf *dbuf, struct vm_area_struct *vma)
{
	return isp_vb2_mmap(dbuf->priv, vma);
}

static int isp_dmabuf_vmap(struct dma_buf *dbuf, struct iosys_map *map)
{
	struct isp_vbuf *buf = dbuf->priv;

	mutex_lock(&buf->isp->lock);
	buf->pins++;
	iosys_map_set_vaddr(map, buf->vaddr);
	mutex_unlock(&buf->isp->lock);
	return 0;
}

static void isp_dmabuf_vunmap(struct dma_buf *dbuf, struct iosys_map *map)
{
	isp_vbuf_unpin(dbuf->priv);
}

static void isp_dmabuf_release(struct dma_buf *dbuf)
{
	isp_vb2_put(dbuf->priv);
}

static const struct dma_buf_ops isp_dmabuf_ops = {
	.attach = isp_dmabuf_attach,
	.detach = isp_dmabuf_detach,
	.map_dma_buf = isp_dmabuf_map,
	.unmap_dma_buf = isp_dmabuf_unmap,
	.mmap = isp_dmabuf_mmap,
	.vmap = isp_dmabuf_vmap,
	.vunmap = isp_dmabuf_vunmap,
	.release = isp_dmabuf_release,
};

static struct dma_buf *isp_vb2_get_dmabuf(struct vb2_buffer *vb, void *priv, unsigned long flags)
{
	struct isp_vbuf *buf = priv;
	DEFINE_DMA_BUF_EXPORT_INFO(exp);
	struct dma_buf *dbuf;

	exp.ops = &isp_dmabuf_ops;
	exp.size = buf->size;
	exp.flags = flags;
	exp.priv = buf;
	dbuf = dma_buf_export(&exp);
	if (!IS_ERR(dbuf))
		refcount_inc(&buf->refcount);
	return dbuf;
}

static void *isp_vb2_vaddr(struct vb2_buffer *vb, void *priv)
{
	return ((struct isp_vbuf *)priv)->vaddr;
}

static unsigned int isp_vb2_num_users(void *priv)
{
	return refcount_read(&((struct isp_vbuf *)priv)->refcount);
}

static const struct vb2_mem_ops isp_vb2_memops = {
	.alloc = isp_vb2_alloc,
	.put = isp_vb2_release,
	.get_dmabuf = isp_vb2_get_dmabuf,
	.mmap = isp_vb2_mmap,
	.vaddr = isp_vb2_vaddr,
	.num_users = isp_vb2_num_users,
};

/* vb2 queue */

static int isp_queue_setup(struct vb2_queue *q, unsigned int *nbuffers, unsigned int *nplanes,
			   unsigned int sizes[], struct device *alloc_devs[])
{
	struct isp_video *v = vb2_get_drv_priv(q);
	struct t8010_isp *isp = v->isp;
	unsigned long fmt_size = PAGE_ALIGN(v->fmt.sizeimage);
	unsigned long buf_size, avail, max, reserve;
	unsigned int existing = vb2_get_num_buffers(q);
	unsigned int min_req = max(2U, q->min_reqbufs_allocation);
	int ret;

	if (*nplanes && sizes[0] < v->fmt.sizeimage)
		return -EINVAL;
	buf_size = PAGE_ALIGN((unsigned long)(*nplanes ? sizes[0] : v->fmt.sizeimage));
	if (!v->has_ref) {
		unsigned int win_mb = v->mode->win_mb;

		if (isp_yuyv(v->fmt.pixelformat) && win_mb > WIN_MB) {
			unsigned long nv12 = PAGE_ALIGN((unsigned long)v->fmt.width *
							v->fmt.height * 3 / 2);

			if (fmt_size > nv12)
				win_mb += ALIGN(DIV_ROUND_UP((SPARE_BUFS + min_req) *
							     (fmt_size - nv12), SZ_1M), 16);
		}
		ret = isp_get(isp, win_mb);
		if (ret)
			return ret;
		v->has_ref = true;
	}
	mutex_lock(&isp->lock);
	avail = (unsigned long)isp_heap_free_kb(&isp->heap) << 10;
	mutex_unlock(&isp->lock);
	/*
	 * leave room for the raw buffers the firmware asks for at the start (a
	 * failed allocation hangs it) and for the spare frame buffer
	 */
	reserve = ((unsigned long)v->mode->raw_mb << 20) + SPARE_BUFS * fmt_size;
	max = avail > reserve ? (avail - reserve) / buf_size : 0;
	max = min_t(unsigned long, max, MAX_FRAMES - min(existing, MAX_FRAMES));
	if (*nplanes) {
		if (max < 1)
			return -ENOMEM;
		*nbuffers = min_t(unsigned long, *nbuffers, max);
	} else if (existing) {
		/* vb2_core_reqbufs() re-checking a partial allocation */
		if (existing < min_req || avail < reserve)
			return -ENOMEM;
		*nbuffers = min(*nbuffers, existing);
		*nplanes = 1;
		sizes[0] = v->fmt.sizeimage;
	} else {
		if (max < min_req)
			return -ENOMEM;
		*nbuffers = min_t(unsigned long, *nbuffers, max);
		*nplanes = 1;
		sizes[0] = v->fmt.sizeimage;
	}
	return 0;
}

static int isp_buf_init(struct vb2_buffer *vb)
{
	struct isp_video *v = vb2_get_drv_priv(vb->vb2_queue);
	struct isp_vb *ivb = container_of(to_vb2_v4l2_buffer(vb), struct isp_vb, vb);
	struct isp_vbuf *buf = vb->planes[0].mem_priv;
	struct t8010_isp *isp = v->isp;
	struct isp_buf *b;
	int tag;

	mutex_lock(&isp->lock);
	tag = isp_tag_alloc(isp);
	if (tag >= 0) {
		b = &isp->bufs[tag];
		b->rel = buf->rel;
		b->size = buf->size;
		b->plane1 = isp_yuyv(v->fmt.pixelformat) ? 0 : v->fmt.bytesperline * v->fmt.height;
		b->pool = isp_pool(isp, v->ch, POOL_PREVIEW);
		b->vb = ivb;
	}
	mutex_unlock(&isp->lock);
	ivb->tag = tag;
	INIT_LIST_HEAD(&ivb->list);
	return tag < 0 ? tag : 0;
}

static void isp_buf_cleanup(struct vb2_buffer *vb)
{
	struct isp_video *v = vb2_get_drv_priv(vb->vb2_queue);
	struct isp_vb *ivb = container_of(to_vb2_v4l2_buffer(vb), struct isp_vb, vb);

	if (ivb->tag < 0)
		return;
	mutex_lock(&v->isp->lock);
	v->isp->bufs[ivb->tag].used = false;
	v->isp->bufs[ivb->tag].vb = NULL;
	mutex_unlock(&v->isp->lock);
	ivb->tag = -1;
}

static int isp_buf_prepare(struct vb2_buffer *vb)
{
	struct isp_video *v = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < v->fmt.sizeimage)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, v->fmt.sizeimage);
	return 0;
}

static void isp_buf_queue(struct vb2_buffer *vb)
{
	struct isp_video *v = vb2_get_drv_priv(vb->vb2_queue);
	struct isp_vb *ivb = container_of(to_vb2_v4l2_buffer(vb), struct isp_vb, vb);
	struct t8010_isp *isp = v->isp;
	unsigned int tag = ivb->tag;

	mutex_lock(&isp->lock);
	if (isp->streaming != v)
		list_add_tail(&ivb->list, &v->pending);
	else if (isp_queue_bufs(isp, &tag, 1))
		vb2_buffer_done(vb, VB2_BUF_STATE_ERROR);
	mutex_unlock(&isp->lock);
}

static void isp_return_pending(struct isp_video *v, enum vb2_buffer_state state)
{
	struct isp_vb *ivb, *tmp;

	list_for_each_entry_safe(ivb, tmp, &v->pending, list) {
		list_del_init(&ivb->list);
		vb2_buffer_done(&ivb->vb.vb2_buf, state);
	}
}

static int isp_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct isp_video *v = vb2_get_drv_priv(q);
	struct t8010_isp *isp = v->isp;
	struct isp_vb *ivb, *tmp;
	int ret;

	mutex_lock(&isp->lock);
	ret = isp->streaming ? -EBUSY : isp->booted ? 0 : -EIO;
	if (!ret && v->cam->boot_file)
		ret = isp->boot_seq[v->ch].status;
	if (!ret) {
		v->stopping = false;
		v->sequence = 0;
		v->skipped = 0;
		v->ts_valid = false;
		v->cap_ns = 0;
		v->last_ns = 0;
		v->md.ae_stable = false;
		v->starting = true;
		ret = isp->soc->a8_stream ? isp_stream_start_a8(isp, v) :
					    isp_stream_start(isp, v);
		if (ret && isp->streaming == v) {
			/* the A9 queued its frames: they go back to the queue */
			v->stopping = true;
			isp_stream_stop(isp, v);
			isp->streaming = NULL;
		} else if (ret) {
			isp_stream_stop(isp, v);
		}
		v->starting = false;
	}
	if (ret) {
		isp_return_pending(v, VB2_BUF_STATE_QUEUED);
		mutex_unlock(&isp->lock);
		return ret;
	}
	isp->streaming = v;
	list_for_each_entry_safe(ivb, tmp, &v->pending, list) {
		unsigned int tag = ivb->tag;

		list_del_init(&ivb->list);
		if (isp_queue_bufs(isp, &tag, 1))
			vb2_buffer_done(&ivb->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
	mutex_unlock(&isp->lock);
	dev_dbg(isp->dev, "%s: streaming %ux%u at %u fps (sensor mode %u)\n", v->vdev.name,
		v->mode->width, v->mode->height, v->fps, v->mode->preset);
	return 0;
}

static void isp_stop_streaming(struct vb2_queue *q)
{
	struct isp_video *v = vb2_get_drv_priv(q);
	struct t8010_isp *isp = v->isp;

	mutex_lock(&isp->lock);
	v->stopping = true;
	if (isp->streaming == v && isp->booted)
		isp_stream_stop(isp, v);
	isp_return_pending(v, VB2_BUF_STATE_ERROR);
	if (isp->streaming == v)
		isp->streaming = NULL;
	mutex_unlock(&isp->lock);
}

static const struct vb2_ops isp_vb2_ops = {
	.queue_setup = isp_queue_setup,
	.buf_init = isp_buf_init,
	.buf_cleanup = isp_buf_cleanup,
	.buf_prepare = isp_buf_prepare,
	.buf_queue = isp_buf_queue,
	.start_streaming = isp_start_streaming,
	.stop_streaming = isp_stop_streaming,
};

/* the queue's last buffer is gone: let go of the firmware */
static void isp_video_maybe_put(struct isp_video *v)
{
	if (v->has_ref && !vb2_get_num_buffers(&v->queue)) {
		v->has_ref = false;
		isp_put(v->isp);
	}
}

/* ioctls */

static int isp_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	struct isp_video *v = video_drvdata(file);

	strscpy(cap->driver, "t8010-isp", sizeof(cap->driver));
	strscpy(cap->card, v->vdev.name, sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s", dev_name(v->isp->dev));
	return 0;
}

static int isp_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	struct isp_video *v = video_drvdata(file);

	if (f->index > (v->isp->soc->controls ? 1 : 0))
		return -EINVAL;
	f->pixelformat = f->index ? V4L2_PIX_FMT_YUYV : V4L2_PIX_FMT_NV12;
	return 0;
}

static int isp_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	f->fmt.pix = ((struct isp_video *)video_drvdata(file))->fmt;
	return 0;
}

static int isp_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct isp_video *v = video_drvdata(file);

	isp_video_fmt(v, isp_find_mode(v, f->fmt.pix.width, f->fmt.pix.height),
		      f->fmt.pix.pixelformat, &f->fmt.pix);
	return 0;
}

static int isp_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct isp_video *v = video_drvdata(file);

	if (vb2_is_busy(&v->queue))
		return -EBUSY;
	v->mode = isp_mode_for_rate(v, isp_find_mode(v, f->fmt.pix.width, f->fmt.pix.height),
				    min(v->want_fps, isp_rate_cap(v)));
	isp_video_fmt(v, v->mode, f->fmt.pix.pixelformat, &v->fmt);
	v->fps = isp_pick_rate(v, v->mode, min(v->want_fps, isp_rate_cap(v)));
	f->fmt.pix = v->fmt;
	return 0;
}

/* the index-th mode that is enumerated */
static const struct isp_mode *isp_listed_mode(struct isp_video *v, u32 index)
{
	for (unsigned int i = 0; i < v->n_modes; i++)
		if (!v->modes[i].unlisted && isp_mode_visible(v, &v->modes[i]) && !index--)
			return &v->modes[i];
	return NULL;
}

static int isp_enum_framesizes(struct file *file, void *fh, struct v4l2_frmsizeenum *fs)
{
	struct isp_video *v = video_drvdata(file);
	const struct isp_mode *m = isp_listed_mode(v, fs->index);

	if ((fs->pixel_format != V4L2_PIX_FMT_NV12 &&
	     (!isp_yuyv(fs->pixel_format) || !v->isp->soc->controls)) || !m)
		return -EINVAL;
	fs->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	fs->discrete.width = m->width;
	fs->discrete.height = m->height;
	return 0;
}

static int isp_enum_frameintervals(struct file *file, void *fh, struct v4l2_frmivalenum *fi)
{
	struct isp_video *v = video_drvdata(file);
	const struct isp_mode *m = isp_find_mode(v, fi->width, fi->height);
	unsigned int i, n = 0;

	if ((fi->pixel_format != V4L2_PIX_FMT_NV12 &&
	     (!isp_yuyv(fi->pixel_format) || !v->isp->soc->controls)) ||
	    m->width != fi->width ||
	    m->height != fi->height)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(isp_rates); i++) {
		if (!isp_rate_offered(v, m, isp_rates[i]))
			continue;
		if (n++ == fi->index) {
			fi->type = V4L2_FRMIVAL_TYPE_DISCRETE;
			fi->discrete.numerator = 1;
			fi->discrete.denominator = isp_rates[i];
			return 0;
		}
	}
	return -EINVAL;
}

static int isp_g_parm(struct file *file, void *fh, struct v4l2_streamparm *a)
{
	struct isp_video *v = video_drvdata(file);

	if (a->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	memset(&a->parm.capture, 0, sizeof(a->parm.capture));
	a->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
	a->parm.capture.timeperframe.numerator = 1;
	a->parm.capture.timeperframe.denominator = v->fps;
	return 0;
}

/* the rate is AE's cap: the firmware lengthens frames when it needs the light */
static int isp_s_parm(struct file *file, void *fh, struct v4l2_streamparm *a)
{
	struct isp_video *v = video_drvdata(file);
	struct v4l2_fract *t = &a->parm.capture.timeperframe;
	struct t8010_isp *isp = v->isp;

	if (a->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	v->want_fps = t->numerator ? t->denominator / t->numerator : 30;
	if (!vb2_is_busy(&v->queue))
		v->mode = isp_mode_for_rate(v, v->mode, min(v->want_fps, isp_rate_cap(v)));
	v->fps = isp_pick_rate(v, v->mode, min(v->want_fps, isp_rate_cap(v)));
	mutex_lock(&isp->lock);
	if (isp->streaming == v)
		isp_set_rate(isp, v);
	mutex_unlock(&isp->lock);
	return isp_g_parm(file, fh, a);
}

static int isp_enum_input(struct file *file, void *fh, struct v4l2_input *inp)
{
	if (inp->index)
		return -EINVAL;
	strscpy(inp->name, "Camera", sizeof(inp->name));
	inp->type = V4L2_INPUT_TYPE_CAMERA;
	return 0;
}

static int isp_g_input(struct file *file, void *fh, unsigned int *i)
{
	*i = 0;
	return 0;
}

static int isp_s_input(struct file *file, void *fh, unsigned int i)
{
	return i ? -EINVAL : 0;
}

static int isp_reqbufs(struct file *file, void *fh, struct v4l2_requestbuffers *p)
{
	struct isp_video *v = video_drvdata(file);
	int ret = vb2_ioctl_reqbufs(file, fh, p);

	isp_video_maybe_put(v);
	return ret;
}

static const struct v4l2_ioctl_ops isp_ioctl_ops = {
	.vidioc_querycap = isp_querycap,
	.vidioc_enum_fmt_vid_cap = isp_enum_fmt,
	.vidioc_g_fmt_vid_cap = isp_g_fmt,
	.vidioc_try_fmt_vid_cap = isp_try_fmt,
	.vidioc_s_fmt_vid_cap = isp_s_fmt,
	.vidioc_enum_framesizes = isp_enum_framesizes,
	.vidioc_enum_frameintervals = isp_enum_frameintervals,
	.vidioc_g_parm = isp_g_parm,
	.vidioc_s_parm = isp_s_parm,
	.vidioc_enum_input = isp_enum_input,
	.vidioc_g_input = isp_g_input,
	.vidioc_s_input = isp_s_input,
	.vidioc_reqbufs = isp_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int isp_video_release(struct file *file)
{
	struct isp_video *v = video_drvdata(file);
	int ret;

	mutex_lock(&v->lock);
	ret = _vb2_fop_release(file, NULL);
	isp_video_maybe_put(v);
	mutex_unlock(&v->lock);
	return ret;
}

static const struct v4l2_file_operations isp_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = isp_video_release,
	.unlocked_ioctl = video_ioctl2,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
};

/*
 * The torch (the rear flash's white LEDs): the firmware drives their two
 * LM3566 drivers over its own I2C, so it runs while the torch is on, streaming
 * or not. @level 1-255 of the firmware's 50 mA per driver (255: 98 mA in all,
 * by CH_LED_TORCH_CURRENTS_GET), 0 off. From the rear camera's flash controls
 * and the "white:flash" LED. The A9's firmware takes the same commands, the
 * level at +0xc too, but in sixths of the module's calibrated torch current:
 * levels 1-5 scale it, 6 and above give all of it. Its flash driver's enable
 * is the strobe GPIO.
 */

/*
 * The A9's torch steps: the drivers' current only changes at levels 1, 3, 5
 * and 6 (22, 46, 68 and 94 mA in all, by CH_LED_TORCH_CURRENTS_GET on an N66);
 * 2 and 4 give the same current as the level below them.
 */
static const u32 isp_s8000_torch_levels[] = { 1, 3, 5, 6 };

/*
 * Only a board with a flash has the torch: its DT wires the flash's enable
 * (strobe-gpios). The iPads with these ISPs have no flash and no torch.
 * The A11 and A12 iPhones have no function-torch_enable in Apple's device
 * tree: the firmware's commands alone light it, so torch_no_gpio enables it
 * whenever the board's camera table marks a camera with .torch = true.
 */
static bool isp_has_torch(struct t8010_isp *isp)
{
	const struct isp_cam *cams = isp->board ? isp->board->cams : isp->soc->cams;
	unsigned int n_cams = isp->board ? isp->board->n_cams : isp->soc->n_cams;
	unsigned int i;

	if (!isp->soc->torch_max || (!isp->strobe && !isp->soc->torch_no_gpio))
		return false;
	for (i = 0; i < n_cams; i++)
		if (cams[i].torch)
			return true;
	return false;
}

static int isp_set_torch(struct t8010_isp *isp, u32 level)
{
	u32 was;
	int ret = 0;

	mutex_lock(&isp->torch_lock);
	was = isp->torch_level;
	if (!level && !was)
		goto out;
	if (level && !was) {
		ret = isp_get(isp, 0);
		if (ret)
			goto out;
	}
	mutex_lock(&isp->lock);
	if (level) {
		u32 fw = isp->soc->torch_levels ? isp->soc->torch_levels[level - 1] : level;

		ret = isp_ch_cmd(isp, 0, CMD_CH_TORCH_ON, 0x10, &fw, 1);
	} else {
		isp_ch_cmd(isp, 0, CMD_CH_TORCH_OFF, 0xc, NULL, 0);
	}
	mutex_unlock(&isp->lock);
	if (ret) {
		if (!was)
			isp_put(isp);
		goto out;
	}
	isp->torch_level = level;
	if (was && !level)
		isp_put(isp);
out:
	mutex_unlock(&isp->torch_lock);
	return ret;
}

static int isp_torch_led_set(struct led_classdev *led, enum led_brightness b)
{
	return isp_set_torch(container_of(led, struct t8010_isp, torch_led), b);
}

/* applied now while streaming, else when the stream starts */
#define ISP_CID_HIGH_FRAME_RATE	(V4L2_CID_USER_BASE | 0x1f00)
#define ISP_CID_UHD_VIDEO	(V4L2_CID_USER_BASE | 0x1f01)

static int isp_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct isp_video *v = container_of(ctrl->handler, struct isp_video, ctrls);
	struct t8010_isp *isp = v->isp;
	int ret = 0;

	switch (ctrl->id) {
	case ISP_CID_HIGH_FRAME_RATE:
		/* the next format or rate set picks the sensor mode for it */
		WRITE_ONCE(v->hfr, ctrl->val);
		return 0;
	case ISP_CID_UHD_VIDEO:
		WRITE_ONCE(v->uhd, ctrl->val);
		return 0;
	case V4L2_CID_FLASH_LED_MODE:
		return isp_set_torch(isp, ctrl->val == V4L2_FLASH_LED_MODE_TORCH ?
					  v->torch->val : 0);
	case V4L2_CID_FLASH_TORCH_INTENSITY:
		return v->led_mode->val == V4L2_FLASH_LED_MODE_TORCH ?
		       isp_set_torch(isp, ctrl->val) : 0;
	}

	mutex_lock(&isp->lock);
	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE_AUTO:
		v->set.exp_auto = ctrl->val;
		break;
	case V4L2_CID_EXPOSURE_ABSOLUTE:
		v->set.exp_us = ctrl->val * 100;
		break;
	case V4L2_CID_EXPOSURE:
		v->set.exp_us = ctrl->val;
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		v->set.again = ctrl->val;
		break;
	case V4L2_CID_AUTO_EXPOSURE_BIAS:
		v->set.ev = ctrl->val;
		break;
	case V4L2_CID_AUTO_WHITE_BALANCE:
		v->set.awb = ctrl->val;
		break;
	case V4L2_CID_WHITE_BALANCE_TEMPERATURE:
		v->set.wb_temp = ctrl->val;
		break;
	case V4L2_CID_3A_LOCK:
		v->set.lock = ctrl->val;
		break;
	case V4L2_CID_FOCUS_AUTO:
		v->set.focus_auto = ctrl->val;
		break;
	case V4L2_CID_FOCUS_ABSOLUTE:
		v->set.focus = ctrl->val;
		break;
	}
	if (isp->streaming == v && isp->booted) {
		switch (ctrl->id) {
		case V4L2_CID_EXPOSURE_AUTO:
		case V4L2_CID_EXPOSURE_ABSOLUTE:
		case V4L2_CID_EXPOSURE:
		case V4L2_CID_ANALOGUE_GAIN:
			if (isp->soc->has_3a && v->set.exp_auto == V4L2_EXPOSURE_MANUAL)
				ret = isp_apply_bias(isp, v) ?: isp_apply_exposure(isp, v);
			else
				ret = isp_apply_exposure(isp, v);
			break;
		case V4L2_CID_AUTO_EXPOSURE_BIAS:
			ret = isp_apply_bias(isp, v);
			/* the H6ISP firmware resets manual exposure on a bias update */
			if (!ret && isp->soc->has_3a &&
			    v->set.exp_auto == V4L2_EXPOSURE_MANUAL)
				ret = isp_apply_exposure(isp, v);
			break;
		case V4L2_CID_AUTO_WHITE_BALANCE:
		case V4L2_CID_WHITE_BALANCE_TEMPERATURE:
			ret = isp_apply_wb(isp, v);
			break;
		case V4L2_CID_3A_LOCK:
			ret = isp_apply_exposure(isp, v);
			if (!ret)
				ret = isp_apply_wb(isp, v);
			if (!ret && v->focus_auto)
				ret = isp_apply_focus(isp, v);
			break;
		case V4L2_CID_FOCUS_AUTO:
		case V4L2_CID_FOCUS_ABSOLUTE:
			ret = isp_apply_focus(isp, v);
			break;
		case V4L2_CID_AUTO_FOCUS_START:
			ret = isp_ch_cmd(isp, v->ch, CMD_CH_AF_ONE_SHOT, 0xc, NULL, 0);
			break;
		}
	}
	mutex_unlock(&isp->lock);
	return ret;
}

/*
 * What auto exposure, autofocus and auto white balance chose for the newest
 * frame, from its metadata; the value as set while the control is manual or
 * nothing streams.
 */
static int isp_g_volatile_ctrl(struct v4l2_ctrl *ctrl)
{
	struct isp_video *v = container_of(ctrl->handler, struct isp_video, ctrls);
	struct t8010_isp *isp = v->isp;
	struct isp_meta *md = &v->md;
	bool live;
	u32 total;

	mutex_lock(&isp->lock);
	live = md->valid;	/* the newest frame, also between streams */
	/* all the gain AE used: analogue x ISP x sensor digital, x256 */
	total = (u32)(((u64)md->again * md->isp_gain * md->sensor_gain) >> 16);
	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE_ABSOLUTE:
		ctrl->val = live && v->set.exp_auto == V4L2_EXPOSURE_AUTO ?
			    clamp_t(s32, DIV_ROUND_CLOSEST(md->exp_us, 100), ctrl->minimum,
				    ctrl->maximum) : DIV_ROUND_CLOSEST(v->set.exp_us, 100);
		break;
	case V4L2_CID_EXPOSURE:
		ctrl->val = live && v->set.exp_auto == V4L2_EXPOSURE_AUTO ?
			    clamp_t(s32, md->exp_us, ctrl->minimum, ctrl->maximum) : v->set.exp_us;
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ctrl->val = live && v->set.exp_auto != V4L2_EXPOSURE_MANUAL ?
			    clamp_t(s32, total, ctrl->minimum, ctrl->maximum) : v->set.again;
		break;
	case V4L2_CID_WHITE_BALANCE_TEMPERATURE:
		ctrl->val = live && v->set.awb && md->cct ?
			    clamp_t(s32, rounddown(md->cct, ctrl->step), ctrl->minimum,
				    ctrl->maximum) : v->set.wb_temp;
		break;
	case V4L2_CID_FOCUS_ABSOLUTE:
		ctrl->val = live && v->set.focus_auto ? md->focus : v->set.focus;
		break;
	case V4L2_CID_AUTO_FOCUS_STATUS:
		ctrl->val = isp->streaming != v || !live || !v->set.focus_auto ?
			    V4L2_AUTO_FOCUS_STATUS_IDLE :
			    md->af_moving ? V4L2_AUTO_FOCUS_STATUS_BUSY :
			    V4L2_AUTO_FOCUS_STATUS_REACHED;
		break;
	}
	mutex_unlock(&isp->lock);
	return 0;
}

static const struct v4l2_ctrl_ops isp_ctrl_ops = {
	.s_ctrl = isp_s_ctrl,
	.g_volatile_ctrl = isp_g_volatile_ctrl,
};

/* both cameras: 3840x2160 (see isp_mode_visible()) */
static const struct v4l2_ctrl_config isp_uhd_ctrl = {
	.ops = &isp_ctrl_ops,
	.id = ISP_CID_UHD_VIDEO,
	.name = "UHD Video",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.min = 0, .max = 1, .step = 1, .def = 0,
};

/* rear camera: rates above 60 fps (slow motion, see isp_rate_cap()) */
static const struct v4l2_ctrl_config isp_hfr_ctrl = {
	.ops = &isp_ctrl_ops,
	.id = ISP_CID_HIGH_FRAME_RATE,
	.name = "High Frame Rate",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.min = 0, .max = 1, .step = 1, .def = 0,
};

/* the rear camera's torch: TORCH turns it on, at the intensity (1 to the SoC's top) */
static void isp_torch_ctrls(struct isp_video *v)
{
	u32 max = v->isp->soc->torch_max;

	v->led_mode = v4l2_ctrl_new_std_menu(&v->ctrls, &isp_ctrl_ops, V4L2_CID_FLASH_LED_MODE,
					     V4L2_FLASH_LED_MODE_TORCH,
					     BIT(V4L2_FLASH_LED_MODE_FLASH),
					     V4L2_FLASH_LED_MODE_NONE);
	v->torch = v4l2_ctrl_new_std(&v->ctrls, &isp_ctrl_ops, V4L2_CID_FLASH_TORCH_INTENSITY,
				     1, max, 1, DIV_ROUND_UP(max, 2));
}

/* the 3A controls: the A10's and the A7/A8/A8X's (has_3a) run the same commands */
static int isp_3a_ctrls(struct isp_video *v)
{
	const struct isp_cam *cam = v->cam;
	/* the H6ISP firmware ignores the integration time command: auto or manual */
	u32 exp_max = v->isp->soc->has_3a ? V4L2_EXPOSURE_MANUAL :
					     V4L2_EXPOSURE_SHUTTER_PRIORITY;
	u32 exp_mask = v->isp->soc->has_3a ? 0 : BIT(V4L2_EXPOSURE_APERTURE_PRIORITY);

	v->exp_auto = v4l2_ctrl_new_std_menu(&v->ctrls, &isp_ctrl_ops, V4L2_CID_EXPOSURE_AUTO,
					     exp_max, exp_mask, V4L2_EXPOSURE_AUTO);
	/* 100 us units, up to the longest frame (2.9 fps) */
	v->exp_abs = v4l2_ctrl_new_std(&v->ctrls, &isp_ctrl_ops, V4L2_CID_EXPOSURE_ABSOLUTE,
				       1, 3400, 1, 333);
	/* the same in microseconds, for programs that look for "Exposure" (libmegapixels) */
	v->exp_us = v4l2_ctrl_new_std(&v->ctrls, &isp_ctrl_ops, V4L2_CID_EXPOSURE,
				      100, 340000, 1, 33300);
	/* the total gain, x256: up to 8x analogue, then ISP digital gain */
	v->again = v4l2_ctrl_new_std(&v->ctrls, &isp_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
				     0x100, 0x2000, 1, 0x100);
	v->ev_bias = v4l2_ctrl_new_int_menu(&v->ctrls, &isp_ctrl_ops, V4L2_CID_AUTO_EXPOSURE_BIAS,
					    ARRAY_SIZE(isp_ev_mev) - 1, 6, isp_ev_mev);
	v->awb = v4l2_ctrl_new_std(&v->ctrls, &isp_ctrl_ops, V4L2_CID_AUTO_WHITE_BALANCE,
				   0, 1, 1, 1);
	/* the set-files' range (CH_AWB_MANUAL_CCT_RANGE_GET), both cameras */
	v->wb_temp = v4l2_ctrl_new_std(&v->ctrls, &isp_ctrl_ops,
				       V4L2_CID_WHITE_BALANCE_TEMPERATURE, 2500, 6500, 50, 5000);
	v->lock3a = v4l2_ctrl_new_std(&v->ctrls, &isp_ctrl_ops, V4L2_CID_3A_LOCK, 0,
				      V4L2_LOCK_EXPOSURE | V4L2_LOCK_WHITE_BALANCE |
				      (cam->af ? V4L2_LOCK_FOCUS : 0), 0, 0);
	if (cam->af) {	/* rear and telephoto; the front camera is fixed-focus */
		v->focus_auto = v4l2_ctrl_new_std(&v->ctrls, &isp_ctrl_ops, V4L2_CID_FOCUS_AUTO,
						  0, 1, 1, 1);
		v->focus_abs = v4l2_ctrl_new_std(&v->ctrls, &isp_ctrl_ops,
						 V4L2_CID_FOCUS_ABSOLUTE, 0, 255, 1, 128);
		v4l2_ctrl_new_std(&v->ctrls, &isp_ctrl_ops, V4L2_CID_AUTO_FOCUS_START, 0, 0, 0, 0);
		v->af_status = v4l2_ctrl_new_std(&v->ctrls, &isp_ctrl_ops,
						 V4L2_CID_AUTO_FOCUS_STATUS, 0,
						 V4L2_AUTO_FOCUS_STATUS_BUSY |
						 V4L2_AUTO_FOCUS_STATUS_REACHED |
						 V4L2_AUTO_FOCUS_STATUS_FAILED, 0, 0);
	}
	return v->ctrls.error;
}

static void isp_3a_ctrls_setup(struct isp_video *v)
{
	/* reads give what the auto modes chose; writes still reach s_ctrl */
	v->exp_abs->flags |= V4L2_CTRL_FLAG_VOLATILE | V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;
	v->exp_us->flags |= V4L2_CTRL_FLAG_VOLATILE | V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;
	v->again->flags |= V4L2_CTRL_FLAG_VOLATILE | V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;
	v->wb_temp->flags |= V4L2_CTRL_FLAG_VOLATILE | V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;
	if (v->focus_abs)
		v->focus_abs->flags |= V4L2_CTRL_FLAG_VOLATILE | V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;
	if (v->af_status)	/* read-only, but not volatile by default */
		v->af_status->flags |= V4L2_CTRL_FLAG_VOLATILE;
	v->set.exp_auto = v->exp_auto->default_value;
	v->set.exp_us = v->exp_abs->default_value * 100;
	v->set.again = v->again->default_value;
	v->set.ev = v->ev_bias->default_value;
	v->set.awb = v->awb->default_value;
	v->set.wb_temp = v->wb_temp->default_value;
	v->set.lock = 0;
	v->set.focus_auto = v->focus_auto ? v->focus_auto->default_value : 0;
	v->set.focus = v->focus_abs ? v->focus_abs->default_value : 0;
}

/* the A10's controls: 3A, the rear's focus and torch, sizes and rates */
static int isp_video_ctrls(struct isp_video *v)
{
	int ret = isp_3a_ctrls(v);

	if (ret)
		return ret;
	if (v->cam->torch) {	/* the rear camera: the flash, high frame rates */
		if (isp_has_torch(v->isp))
			isp_torch_ctrls(v);
		v4l2_ctrl_new_custom(&v->ctrls, &isp_hfr_ctrl, NULL);
	}
	v4l2_ctrl_new_custom(&v->ctrls, &isp_uhd_ctrl, NULL);
	if (v->ctrls.error)
		return v->ctrls.error;
	isp_3a_ctrls_setup(v);
	return 0;
}

static bool isp_cam_has_uhd(const struct isp_cam *cam)
{
	unsigned int i;

	for (i = 0; i < cam->n_modes; i++)
		if (cam->modes[i].uhd)
			return true;
	return false;
}

static int isp_video_register(struct t8010_isp *isp, unsigned int i,
			      const struct isp_cam *cam)
{
	struct isp_video *v = &isp->video[i];
	struct video_device *vdev = &v->vdev;
	struct vb2_queue *q = &v->queue;
	int ret;

	v->isp = isp;
	v->cam = cam;
	v->mdev.dev = isp->dev;
	snprintf(v->mdev.model, sizeof(v->mdev.model), "Apple %s ISP, %s camera",
		 isp->soc->model, cam->name);
	snprintf(v->mdev.bus_info, sizeof(v->mdev.bus_info), "platform:%s-%s",
		 dev_name(isp->dev), cam->name);
	media_device_init(&v->mdev);
	v->v4l2.mdev = &v->mdev;
	snprintf(v->v4l2.name, sizeof(v->v4l2.name), "%s-%s", dev_name(isp->dev),
		 cam->name);
	ret = v4l2_device_register(isp->dev, &v->v4l2);
	if (ret)
		return ret;
	v->ch = cam->ch;
	v->modes = cam->modes;
	v->n_modes = cam->n_modes;
	v->mode = &v->modes[0];
	v->fps = isp_pick_rate(v, v->mode, 30);
	v->want_fps = 30;
	isp_video_fmt(v, v->mode, V4L2_PIX_FMT_NV12, &v->fmt);
	memset(v->meta, -1, sizeof(v->meta));
	memset(v->spare, -1, sizeof(v->spare));
	INIT_LIST_HEAD(&v->pending);
	mutex_init(&v->lock);

	v4l2_ctrl_handler_init(&v->ctrls, 16);
	v4l2_ctrl_new_std_menu(&v->ctrls, NULL, V4L2_CID_CAMERA_ORIENTATION,
			       V4L2_CAMERA_ORIENTATION_EXTERNAL, 0,
			       cam->front ? V4L2_CAMERA_ORIENTATION_FRONT :
					    V4L2_CAMERA_ORIENTATION_BACK);
	/*
	 * Every camera of every SoC here reads out landscape, as iOS's capture
	 * buffers are landscape-right on every iPhone and iPad, front and back:
	 * upright after 270 degrees (front unmirrored). Not only where the 3A
	 * controls are known: userspace needs it to turn the picture.
	 */
	v4l2_ctrl_new_std(&v->ctrls, NULL, V4L2_CID_CAMERA_SENSOR_ROTATION, 270, 270, 1, 270);
	if (isp->soc->controls) {
		ret = isp_video_ctrls(v);
	} else if (isp->soc->has_3a) {
		ret = isp_3a_ctrls(v);
		if (!ret)
			isp_3a_ctrls_setup(v);
	} else {
		if (cam->torch && isp_has_torch(isp))	/* the A9: the torch only */
			isp_torch_ctrls(v);
		if (isp_cam_has_uhd(cam))	/* the XR's rear camera has 4K */
			v4l2_ctrl_new_custom(&v->ctrls, &isp_uhd_ctrl, NULL);
		ret = v->ctrls.error;
		/*
		 * the stream start still applies 3A: auto exposure at no bias
		 * (index 0 is -2 EV) and auto white balance (else locked at 0 K)
		 */
		v->set.exp_auto = V4L2_EXPOSURE_AUTO;
		v->set.again = 0x100;	/* 1x, the divisor isp_apply_exposure() needs */
		v->set.ev = 6;
		v->set.awb = true;
	}
	if (ret)
		return ret;

	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP;
	q->drv_priv = v;
	q->buf_struct_size = sizeof(struct isp_vb);
	q->ops = &isp_vb2_ops;
	q->mem_ops = &isp_vb2_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &v->lock;
	q->dev = isp->dev;
	q->min_queued_buffers = 2;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	strscpy(vdev->name, cam->label, sizeof(vdev->name));
	vdev->fops = &isp_fops;
	vdev->ioctl_ops = &isp_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->v4l2_dev = &v->v4l2;
	vdev->queue = q;
	vdev->lock = &v->lock;
	vdev->ctrl_handler = &v->ctrls;
	vdev->vfl_dir = VFL_DIR_RX;
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
	video_set_drvdata(vdev, v);
	v->pad.flags = MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&vdev->entity, 1, &v->pad);
	if (ret)
		return ret;
	return video_register_device(vdev, VFL_TYPE_VIDEO, -1);
}

/*
 * The media graph, for media-controller programs (libmegapixels): each camera
 * is a sensor subdevice ("isp-rear", "isp-tele", "isp-front") linked to its
 * video node.
 * The firmware drives the real sensors; the subdevice offers the video node's
 * sizes as YUYV and its rates (AE's cap), and the camera's controls.
 */
static void isp_sensor_fill(const struct isp_mode *m, struct v4l2_mbus_framefmt *f)
{
	memset(f, 0, sizeof(*f));
	f->width = m->width;
	f->height = m->height;
	f->code = MEDIA_BUS_FMT_YUYV8_1X16;
	f->field = V4L2_FIELD_NONE;
	f->colorspace = V4L2_COLORSPACE_SRGB;
	f->ycbcr_enc = V4L2_YCBCR_ENC_601;
	f->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	f->xfer_func = V4L2_XFER_FUNC_SRGB;
}

static int isp_sensor_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *st)
{
	struct isp_video *v = container_of(sd, struct isp_video, sensor);

	isp_sensor_fill(&v->modes[0], v4l2_subdev_state_get_format(st, 0));
	*v4l2_subdev_state_get_interval(st, 0) = (struct v4l2_fract){ 1, 30 };
	return 0;
}

static int isp_sensor_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *st,
				     struct v4l2_subdev_mbus_code_enum *c)
{
	if (c->pad || c->index)
		return -EINVAL;
	c->code = MEDIA_BUS_FMT_YUYV8_1X16;
	return 0;
}

static int isp_sensor_enum_frame_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *st,
				      struct v4l2_subdev_frame_size_enum *fse)
{
	struct isp_video *v = container_of(sd, struct isp_video, sensor);
	const struct isp_mode *m = isp_listed_mode(v, fse->index);

	if (fse->pad || fse->code != MEDIA_BUS_FMT_YUYV8_1X16 || !m)
		return -EINVAL;
	fse->max_width = m->width;
	fse->min_width = fse->max_width;
	fse->max_height = m->height;
	fse->min_height = fse->max_height;
	return 0;
}

static int isp_sensor_enum_frame_interval(struct v4l2_subdev *sd, struct v4l2_subdev_state *st,
					  struct v4l2_subdev_frame_interval_enum *fie)
{
	struct isp_video *v = container_of(sd, struct isp_video, sensor);
	const struct isp_mode *m = isp_find_mode(v, fie->width, fie->height);
	unsigned int i, n = 0;

	if (fie->pad || fie->code != MEDIA_BUS_FMT_YUYV8_1X16 || m->width != fie->width ||
	    m->height != fie->height)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(isp_rates); i++) {
		if (!isp_rate_offered(v, m, isp_rates[i]))
			continue;
		if (n++ == fie->index) {
			fie->interval = (struct v4l2_fract){ 1, isp_rates[i] };
			return 0;
		}
	}
	return -EINVAL;
}

static int isp_sensor_set_fmt(struct v4l2_subdev *sd,
			      const struct v4l2_subdev_client_info *ci,
			      struct v4l2_subdev_state *st,
			      struct v4l2_subdev_format *fmt)
{
	struct isp_video *v = container_of(sd, struct isp_video, sensor);

	if (fmt->pad)
		return -EINVAL;
	isp_sensor_fill(isp_find_mode(v, fmt->format.width, fmt->format.height), &fmt->format);
	*v4l2_subdev_state_get_format(st, 0) = fmt->format;
	return 0;
}

/* the rate is AE's cap, the same as the video node's */
static int isp_sensor_set_frame_interval(struct v4l2_subdev *sd, struct v4l2_subdev_state *st,
					 struct v4l2_subdev_frame_interval *fi)
{
	struct isp_video *v = container_of(sd, struct isp_video, sensor);
	struct v4l2_mbus_framefmt *f = v4l2_subdev_state_get_format(st, 0);
	struct v4l2_fract *t = &fi->interval;
	unsigned int fps;

	if (fi->pad)
		return -EINVAL;
	fps = min(t->numerator ? t->denominator / t->numerator : 30, isp_rate_cap(v));
	fps = isp_pick_rate(v, isp_mode_for_rate(v, isp_find_mode(v, f->width, f->height), fps),
			    fps);
	*t = (struct v4l2_fract){ 1, fps };
	*v4l2_subdev_state_get_interval(st, 0) = *t;
	if (fi->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		mutex_lock(&v->lock);
		v->want_fps = fps;
		if (!vb2_is_busy(&v->queue))
			v->mode = isp_mode_for_rate(v, v->mode, fps);
		v->fps = isp_pick_rate(v, v->mode, fps);
		mutex_lock(&v->isp->lock);
		if (v->isp->streaming == v)
			isp_set_rate(v->isp, v);
		mutex_unlock(&v->isp->lock);
		mutex_unlock(&v->lock);
	}
	return 0;
}

static const struct v4l2_subdev_pad_ops isp_sensor_pad_ops = {
	.enum_mbus_code = isp_sensor_enum_mbus_code,
	.enum_frame_size = isp_sensor_enum_frame_size,
	.enum_frame_interval = isp_sensor_enum_frame_interval,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = isp_sensor_set_fmt,
	.get_frame_interval = v4l2_subdev_get_frame_interval,
	.set_frame_interval = isp_sensor_set_frame_interval,
};

static const struct v4l2_subdev_ops isp_sensor_ops = {
	.pad = &isp_sensor_pad_ops,
};

static const struct v4l2_subdev_internal_ops isp_sensor_internal_ops = {
	.init_state = isp_sensor_init_state,
};

static int isp_sensor_register(struct t8010_isp *isp, unsigned int i)
{
	struct isp_video *v = &isp->video[i];
	struct v4l2_subdev *sd = &v->sensor;
	int ret;

	v4l2_subdev_init(sd, &isp_sensor_ops);
	sd->internal_ops = &isp_sensor_internal_ops;
	sd->owner = THIS_MODULE;
	sd->dev = isp->dev;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sd->ctrl_handler = &v->ctrls;
	snprintf(sd->name, sizeof(sd->name), "isp-%s", v->cam->name);
	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	v->sensor_pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sd->entity, 1, &v->sensor_pad);
	if (ret)
		return ret;
	ret = v4l2_subdev_init_finalize(sd);
	if (ret)
		return ret;
	ret = v4l2_device_register_subdev(&v->v4l2, sd);
	if (ret)
		return ret;
	ret = media_create_pad_link(&sd->entity, 0, &v->vdev.entity, 0,
				    MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
	if (!ret)
		ret = v4l2_device_register_subdev_nodes(&v->v4l2);
	if (!ret)
		ret = media_device_register(&v->mdev);
	return ret;
}

static void isp_camera_disconnect(struct isp_video *v)
{
	struct v4l2_subdev *sd = &v->sensor;

	if (media_devnode_is_registered(v->mdev.devnode))
		media_device_unregister(&v->mdev);
	if (sd->v4l2_dev)
		v4l2_device_unregister_subdev(sd);
	if (video_is_registered(&v->vdev))
		video_unregister_device(&v->vdev);
}

/* undo isp_video_register() and isp_sensor_register(), however far they got */
static void isp_camera_unregister(struct isp_video *v)
{
	isp_camera_disconnect(v);
	v4l2_subdev_cleanup(&v->sensor);
	media_entity_cleanup(&v->sensor.entity);
	v4l2_ctrl_handler_free(&v->ctrls);
	if (v->v4l2.dev)
		v4l2_device_unregister(&v->v4l2);
	if (v->mdev.dev)
		media_device_cleanup(&v->mdev);
}

/* debugfs */

static ssize_t isp_power_write(struct file *f, const char __user *ubuf, size_t len, loff_t *pos)
{
	struct t8010_isp *isp = file_inode(f)->i_private;
	bool on;
	int ret;

	ret = kstrtobool_from_user(ubuf, len, &on);
	if (ret)
		return ret;
	mutex_lock(&isp->lock);
	if (isp->users || isp->vbufs)
		ret = -EBUSY;	/* the cameras are in use */
	else if (on && !isp->powered)
		ret = isp_power_on(isp);
	else if (!on)
		isp_power_off(isp);
	mutex_unlock(&isp->lock);
	return ret ? ret : len;
}

static const struct file_operations isp_power_fops = {
	.write = isp_power_write,
	.open = simple_open,
};

static ssize_t isp_boot_write(struct file *f, const char __user *ubuf, size_t len, loff_t *pos)
{
	struct t8010_isp *isp = file_inode(f)->i_private;
	char name[96];
	int ret;

	if (len >= sizeof(name))
		return -EINVAL;
	if (copy_from_user(name, ubuf, len))
		return -EFAULT;
	name[len] = 0;
	strim(name);
	mutex_lock(&isp->lock);
	if (isp->users || isp->vbufs) {
		ret = -EBUSY;
	} else if (!strcmp(name, "0") || !strcmp(name, "stop")) {
		isp_unboot(isp);
		ret = 0;
	} else {
		ret = isp_boot(isp, !strcmp(name, "1") ? isp->fw_default : name);
	}
	mutex_unlock(&isp->lock);
	return ret ? ret : len;
}

static const struct file_operations isp_boot_fops = {
	.write = isp_boot_write,
	.open = simple_open,
};

/* "OPCODE LEN [WORD...]": a command on the IO ring, words from +8; reply in the log */
static ssize_t isp_cmd_write(struct file *f, const char __user *ubuf, size_t len, loff_t *pos)
{
	struct t8010_isp *isp = file_inode(f)->i_private;
	char buf[512], *p, *tok;
	u32 op, size, args[62], reply[64];
	unsigned int n = 0;
	int ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;
	p = buf;
	tok = strsep(&p, " \n");
	if (!tok || kstrtou32(tok, 0, &op))
		return -EINVAL;
	tok = strsep(&p, " \n");
	if (!tok || kstrtou32(tok, 0, &size) || size < 8 || size > sizeof(reply))
		return -EINVAL;
	while ((tok = strsep(&p, " \n")) && n < ARRAY_SIZE(args))
		if (*tok && !kstrtou32(tok, 0, &args[n]))
			n++;
	mutex_lock(&isp->lock);
	ret = isp->booted ? isp_cmd_simple(isp, op, size, args, min(n, (size - 8) / 4), reply) :
			    -EIO;
	mutex_unlock(&isp->lock);
	if (ret >= 0 || ret == -EIO) {
		unsigned int o;

		for (o = 0; o < size; o += 32)
			dev_info(isp->dev, "reply +%#04x: %*ph\n", o, min(32U, size - o),
				 (u8 *)reply + o);
	}
	return ret < 0 && ret != -EIO ? ret : len;
}

static const struct file_operations isp_cmd_fops = {
	.write = isp_cmd_write,
	.open = simple_open,
};

static int isp_regs_show(struct seq_file *m, void *unused)
{
	struct t8010_isp *isp = m->private;
	unsigned int i;

	mutex_lock(&isp->lock);
	seq_printf(m, "powered %d booted %d window %pad + %zu MB, pins function %u\n",
		   isp->powered, isp->booted, &isp->win_iova, isp->win_size >> 20, isp->pin_func);
	seq_puts(m, "refclk");
	for (i = 0; i < isp->soc->n_refclk; i++)
		seq_printf(m, " %08x", isp_refclk_rd(isp, i));
	seq_putc(m, '\n');
	if (isp->powered) {
		seq_printf(m, "version %08x cpu %08x base %08x irq pending %08x enable %08x\n",
			   isp_version(isp), isp_rd(isp, isp->soc->cpu->ctrl),
			   isp_rd(isp, isp->soc->cpu->rvbar ?: ISP_CPU_BASE(isp)),
			   isp_rd(isp, ISP_IRQ_PENDING(isp)), isp_rd(isp, ISP_IRQ_ENABLE(isp)));
		seq_puts(m, "gpio");
		for (i = 0; i < 8; i++)
			seq_printf(m, " %08x", isp_rd(isp, ISP_GPIO(isp, i)));
		seq_putc(m, '\n');
	}
	seq_printf(m, "frames %u, latest %d, hold %d; buffers:", isp->frames, isp->latest,
		   isp->hold);
	for (i = 0; i < isp->n_bufs; i++)
		seq_printf(m, " %u:p%u%s#%u", i, isp->bufs[i].pool, isp->bufs[i].queued ? "q" : "",
			   isp->bufs[i].seq);
	seq_puts(m, "\n");
	for (i = 0; i < isp->n_chan; i++)
		seq_printf(m, "%-12s type %u src %u slots %u at %#x cursor %u\n",
			   isp->chans[i].name, isp->chans[i].type, isp->chans[i].src,
			   isp->chans[i].num, isp->chans[i].rel, isp->chans[i].cursor);
	mutex_unlock(&isp->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(isp_regs);

static int isp_meta_show(struct seq_file *sf, void *unused)
{
	struct t8010_isp *isp = sf->private;
	struct isp_meta md;

	mutex_lock(&isp->lock);
	md = (isp->streaming ? isp->streaming : &isp->video[0])->md;
	mutex_unlock(&isp->lock);
	seq_printf(sf, "valid %d frame %u ts %llu at %llu ns, %llu ns old\n",
		   md.valid, md.frame, md.ts, md.ap_ns, md.age_ns);
	seq_printf(sf, "exposure %u us, gains %u %u %u /256, lux %u, cct %u K\n", md.exp_us,
		   md.again, md.isp_gain, md.sensor_gain, md.lux, md.cct);
	seq_printf(sf, "focus %u, moving %d, settled %d; wb gains %u %u %u /4096\n", md.focus,
		   md.af_moving, md.af_settled, md.wb[0], md.wb[1], md.wb[2]);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(isp_meta);

static ssize_t isp_pins_write(struct file *f, const char __user *ubuf, size_t len, loff_t *pos)
{
	struct t8010_isp *isp = file_inode(f)->i_private;
	unsigned int func;
	int ret = kstrtouint_from_user(ubuf, len, 0, &func);

	if (ret)
		return ret;
	mutex_lock(&isp->lock);
	isp_pins(isp, func);
	mutex_unlock(&isp->lock);
	return len;
}

static const struct file_operations isp_pins_fops = {
	.write = isp_pins_write,
	.open = simple_open,
};

/* "CHAN NAME": load a set-file for a channel */
static ssize_t isp_setfile_write(struct file *f, const char __user *ubuf, size_t len, loff_t *pos)
{
	struct t8010_isp *isp = file_inode(f)->i_private;
	char buf[128], name[100];
	u32 ch;
	int ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;
	if (sscanf(buf, "%u %99s", &ch, name) != 2)
		return -EINVAL;
	mutex_lock(&isp->lock);
	ret = isp->booted ? isp_load_setfile(isp, ch, name) : -EIO;
	mutex_unlock(&isp->lock);
	return ret ? ret : len;
}

static const struct file_operations isp_setfile_fops = {
	.write = isp_setfile_write,
	.open = simple_open,
};

/*
 * "POOL COUNT PLANE0 [PLANE1]": allocate COUNT buffers of PLANE0 (+ PLANE1)
 * bytes for pool POOL and queue them (on the A9 PLANE0 0 for the metadata
 * pool is the firmware's metadata size); "hold 1" stops requeueing returned
 * buffers (the newest preview frame stays readable), "hold 0" resumes.
 */
static ssize_t isp_queue_write(struct file *f, const char __user *ubuf, size_t len, loff_t *pos)
{
	struct t8010_isp *isp = file_inode(f)->i_private;
	unsigned int pool, count, p0, p1 = 0, idx[BUF_MSG_MAX], i, n = 0;
	u32 ch;
	char buf[64];
	int ret = 0;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;
	mutex_lock(&isp->lock);
	if (sscanf(buf, "hold %u", &i) == 1) {
		isp->hold = i;
		goto out;
	}
	if (sscanf(buf, "%u %u %u %u", &pool, &count, &p0, &p1) < 3) {
		ret = -EINVAL;
		goto out;
	}
	/* A9: a metadata buffer of size 0 is the firmware's size */
	if (!p0 && isp->soc->chan_pools && isp_pool_kind(isp, pool, &ch) == POOL_META)
		p0 = isp_meta_size(isp, ch);
	if (!count || count > BUF_MSG_MAX || !p0) {
		ret = -EINVAL;
		goto out;
	}
	if (!isp->booted || isp->users) {
		ret = isp->users ? -EBUSY : -EIO;
		goto out;
	}
	for (i = 0; i < count; i++) {
		u32 size = ALIGN(ALIGN(p0, 64) + p1, PAGE_SIZE);
		int tag = isp_tag_alloc(isp);
		struct isp_buf *b;

		if (tag < 0) {
			ret = tag;
			break;
		}
		b = &isp->bufs[tag];
		if (!isp_alloc(isp, &isp->heap, size, &b->rel)) {
			b->used = false;
			ret = -ENOMEM;
			break;
		}
		b->size = size;
		b->plane1 = p1 ? ALIGN(p0, 64) : 0;
		b->pool = pool;
		idx[n++] = tag;
	}
	if (n)
		ret = isp_queue_bufs(isp, idx, n) ?: ret;
	dev_dbg(isp->dev, "queued %u buffers for pool %u: %d (%u KB free)\n", n, pool, ret,
		isp_heap_free_kb(&isp->heap));
out:
	mutex_unlock(&isp->lock);
	return ret ? ret : len;
}

static const struct file_operations isp_queue_fops = {
	.write = isp_queue_write,
	.open = simple_open,
};

/* the newest preview frame, both planes as they are in memory */
static ssize_t isp_frame_read(struct file *f, char __user *ubuf, size_t len, loff_t *pos)
{
	struct t8010_isp *isp = file_inode(f)->i_private;
	ssize_t ret = -ENODATA;

	mutex_lock(&isp->lock);
	if (isp->win && isp->latest >= 0) {
		struct isp_buf *b = &isp->bufs[isp->latest];

		ret = simple_read_from_buffer(ubuf, len, pos, isp->win + b->rel, b->size);
	}
	mutex_unlock(&isp->lock);
	return ret;
}

static const struct file_operations isp_frame_fops = {
	.read = isp_frame_read,
	.open = simple_open,
	.llseek = default_llseek,
};

static int isp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	static const char * const pin_states[] = { "default", "func1", "func2" };
	static const char * const gpios[] = { "rear-shutdown", "tele-shutdown", "front-shutdown" };
	struct dev_pm_domain_attach_data pd_data = { .pd_flags = PD_FLAG_NO_DEV_LINK };
	const struct isp_cam *cams;
	const char * const *rails;
	struct t8010_isp *isp;
	struct resource *res;
	unsigned int i, n_cams;
	int ret;

	isp = devm_kzalloc(dev, sizeof(*isp), GFP_KERNEL);
	if (!isp)
		return -ENOMEM;
	isp->dev = dev;
	isp->soc = of_device_get_match_data(dev);
	isp->latest = -1;
	mutex_init(&isp->lock);
	mutex_init(&isp->torch_lock);
	INIT_DELAYED_WORK(&isp->poll, isp_poll_work);
	INIT_DELAYED_WORK(&isp->off_work, isp_off_work);
	platform_set_drvdata(pdev, isp);

	isp->lo = devm_platform_ioremap_resource_byname(pdev, "isp");
	if (IS_ERR(isp->lo))
		return PTR_ERR(isp->lo);
	isp->hi = devm_platform_ioremap_resource_byname(pdev, "isp-hi");
	if (IS_ERR(isp->hi))
		return PTR_ERR(isp->hi);
	/* in the PMGR's range, which the power-state driver shares */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "pmgr-refclk");
	if (!res)
		return -EINVAL;
	/* not requested, so map it as the bus asks (nonposted-mmio) ourselves */
	if (res->flags & IORESOURCE_MEM_NONPOSTED) {
		isp->refclk = ioremap_np(res->start, resource_size(res));
		if (!isp->refclk)
			return -ENOMEM;
		ret = devm_add_action_or_reset(dev, isp_unmap, (void __force *)isp->refclk);
		if (ret)
			return ret;
	} else {
		isp->refclk = devm_ioremap(dev, res->start, resource_size(res));
		if (!isp->refclk)
			return -ENOMEM;
	}

	/* the board, by its camera platform */
	of_property_read_u32(dev->of_node, "apple,platform-id", &isp->platform_id);
	for (i = 0; i < isp->soc->n_boards; i++)
		if (isp->soc->boards[i].platform_id == isp->platform_id)
			isp->board = &isp->soc->boards[i];
	rails = isp->soc->rails;
	isp->n_rails = isp->soc->n_rails;
	if (isp->board && isp->board->rails) {
		rails = isp->board->rails;
		isp->n_rails = isp->board->n_rails;
	}
	if (WARN_ON(isp->n_rails > ARRAY_SIZE(isp->rails)))
		return -EINVAL;
	for (i = 0; i < isp->n_rails; i++)
		isp->rails[i].supply = rails[i];
	ret = devm_regulator_bulk_get(dev, isp->n_rails, isp->rails);
	if (ret)
		return dev_err_probe(dev, ret, "no camera rails\n");
	for (i = 0; i < ARRAY_SIZE(gpios); i++) {
		isp->shutdown[i] = devm_gpiod_get_optional(dev, gpios[i], GPIOD_OUT_LOW);
		if (IS_ERR(isp->shutdown[i]))
			return PTR_ERR(isp->shutdown[i]);
	}
	isp->strobe = devm_gpiod_get_optional(dev, "strobe", GPIOD_OUT_LOW);
	if (IS_ERR(isp->strobe))
		return PTR_ERR(isp->strobe);
	isp->pmu_reset = devm_gpiod_get_optional(dev, "pmu-reset", GPIOD_OUT_LOW);
	if (IS_ERR(isp->pmu_reset))
		return PTR_ERR(isp->pmu_reset);
	isp->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(isp->pinctrl))
		return PTR_ERR(isp->pinctrl);
	for (i = 0; i < ARRAY_SIZE(pin_states); i++)
		isp->pins[i] = pinctrl_lookup_state(isp->pinctrl, pin_states[i]);

	ret = devm_pm_domain_attach_list(dev, &pd_data, &isp->pds);
	if (ret <= 0)
		return dev_err_probe(dev, ret ? ret : -ENODEV, "no power domains\n");
	ret = isp_watch_bus(isp);
	if (ret)
		return dev_err_probe(dev, ret, "cannot monitor the ISP bus domain\n");
	if (of_property_read_string(dev->of_node, "firmware-name", &isp->fw_default))
		isp->fw_default = isp->soc->fw_name;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(isp->soc->dma_bits ?: 32));
	if (ret)
		return ret;
	ret = devm_pm_runtime_enable(dev);	/* suspended: ISP_SYS off until used */
	if (ret)
		return ret;

	isp->irq = platform_get_irq(pdev, 0);
	if (isp->irq < 0)
		return isp->irq;

	cams = isp->board ? isp->board->cams : isp->soc->cams;
	n_cams = isp->board ? isp->board->n_cams : isp->soc->n_cams;
	/* Even a rear-only client can boot the ISP as soon as its node exists. */
	for (i = 0; i < n_cams; i++) {
		const struct isp_cam *cam = &cams[i];

		if (!cam->boot_file)
			continue;
		if (WARN_ON(cam->ch >= ARRAY_SIZE(isp->boot_seq)))
			return -EINVAL;
		ret = isp_request_boot_seq(isp, cam);
		if (ret)
			dev_info(dev, "%s unavailable: %s: %pe\n",
				 cam->label, cam->boot_file, ERR_PTR(ret));
	}

	isp->dbg = debugfs_create_dir(isp->soc->name, NULL);
	debugfs_create_file("power", 0200, isp->dbg, isp, &isp_power_fops);
	debugfs_create_file("boot", 0200, isp->dbg, isp, &isp_boot_fops);
	debugfs_create_file("cmd", 0200, isp->dbg, isp, &isp_cmd_fops);
	debugfs_create_file("regs", 0400, isp->dbg, isp, &isp_regs_fops);
	debugfs_create_file("meta", 0400, isp->dbg, isp, &isp_meta_fops);
	debugfs_create_file("pins", 0200, isp->dbg, isp, &isp_pins_fops);
	debugfs_create_file("queue", 0200, isp->dbg, isp, &isp_queue_fops);
	debugfs_create_file("frame", 0400, isp->dbg, isp, &isp_frame_fops);
	debugfs_create_file("setfile", 0200, isp->dbg, isp, &isp_setfile_fops);

	ret = devm_request_threaded_irq(dev, isp->irq, NULL, isp_irq_thread,
					IRQF_ONESHOT | IRQF_NO_AUTOEN, dev_name(dev), isp);
	if (ret)
		goto err_debugfs;

	if (isp->soc->chan_pools)
		isp_pool_defaults(isp);
	for (i = 0; i < n_cams; i++) {
		const struct isp_cam *cam = &cams[i];

		if (cam->boot_file && !isp->boot_seq[cam->ch].data)
			continue;
		if (cam->optional && !isp->shutdown[cam->shutdown] &&
		    !of_property_read_bool(dev->of_node, "apple,telephoto"))
			continue;	/* not on this board */
		if (WARN_ON(isp->n_video == ARRAY_SIZE(isp->video)))
			break;
		ret = isp_video_register(isp, isp->n_video++, cam);
		if (!ret)
			ret = isp_sensor_register(isp, isp->n_video - 1);
		if (!ret)
			continue;
		if (!cam->boot_file || isp->n_video == 1)
			goto err_cameras;

		/*
		 * The rear camera may already be streaming. Withdraw only the
		 * provisioned camera, keeping its state until remove in case
		 * someone opened its video node before sensor registration failed.
		 */
		isp_camera_disconnect(&isp->video[isp->n_video - 1]);
		mutex_lock(&isp->lock);
		isp->boot_seq[cam->ch] = (struct isp_boot_seq){ .status = ret };
		mutex_unlock(&isp->lock);
		dev_warn(dev, "%s unavailable: registration failed: %pe\n",
			 cam->label, ERR_PTR(ret));
	}
	/* desktop torch toggles look for a "*:flash" LED */
	isp->torch_led.name = "white:flash";
	isp->torch_led.max_brightness = isp->soc->torch_max;
	isp->torch_led.brightness_set_blocking = isp_torch_led_set;
	isp->torch_led.flags = LED_CORE_SUSPENDRESUME;
	ret = isp_has_torch(isp) ? led_classdev_register(dev, &isp->torch_led) : 0;
	if (ret)
		goto err_cameras;
	dev_info(dev, "%u power domains, platform %#x; debugfs %s/\n",
		 isp->pds->num_pds, isp->platform_id, isp->soc->name);
	for (i = 0; i < isp->n_video; i++)
		if (video_is_registered(&isp->video[i].vdev))
			dev_info(dev, "%s camera: %s\n", isp->video[i].cam->name,
				 video_device_node_name(&isp->video[i].vdev));
	return 0;

err_cameras:
	for (i = 0; i < isp->n_video; i++)
		isp_camera_unregister(&isp->video[i]);
err_debugfs:
	debugfs_remove_recursive(isp->dbg);
	return ret;
}

static void isp_remove(struct platform_device *pdev)
{
	struct t8010_isp *isp = platform_get_drvdata(pdev);
	unsigned int i;

	if (isp_has_torch(isp)) {
		led_classdev_unregister(&isp->torch_led);	/* turns the torch off */
		isp_set_torch(isp, 0);
	}
	for (i = 0; i < isp->n_video; i++)
		isp_camera_unregister(&isp->video[i]);
	debugfs_remove_recursive(isp->dbg);
	cancel_delayed_work_sync(&isp->off_work);
	mutex_lock(&isp->lock);
	isp_power_off(isp);
	mutex_unlock(&isp->lock);
}

static void isp_shutdown(struct platform_device *pdev)
{
	struct t8010_isp *isp = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&isp->off_work);
	mutex_lock(&isp->lock);
	if (!isp->powered) {
		mutex_unlock(&isp->lock);
		return;
	}
	if (!isp->users && !isp->vbufs && !isp->streaming) {
		isp_power_off(isp);
	} else {
		bool parked = false;

		/*
		 * Keep isp->win and heaps intact while V4L2 users or exported
		 * buffers are still alive; only halt the coprocessor and power
		 * down the hardware so nothing DMAs across kexec.
		 */
		if (isp->booted)
			parked = isp_power_down_fw(isp);
		WRITE_ONCE(isp->booted, false);
		cancel_delayed_work_sync(&isp->poll);
		if (!parked)
			isp_stop_cpu(isp);
		isp_power_down_hw(isp);
	}
	mutex_unlock(&isp->lock);
}

/*
 * System sleep. The delayed power-off (2 s after the cameras close) must not
 * run while the system sleeps: by then the power domains are off and its
 * register writes would hang the bus (the video encoder's did). Power off now.
 * While a camera is open its firmware, window and frames are in use: refuse
 * the suspend (the PM core aborts it and resumes everything) rather than let
 * the power go under them.
 */
static int isp_suspend(struct device *dev)
{
	struct t8010_isp *isp = dev_get_drvdata(dev);
	int ret = 0;

	cancel_delayed_work_sync(&isp->off_work);
	mutex_lock(&isp->lock);
	if (isp->users || isp->vbufs || isp->streaming)
		ret = -EBUSY;
	else if (isp->powered)
		isp_power_off(isp);
	mutex_unlock(&isp->lock);
	if (ret)
		dev_info(dev, "a camera is open: not suspending\n");
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(isp_pm_ops, isp_suspend, NULL);

/* the A9's and A10's CPU window */
static const struct isp_cpu isp_cpu_a9 = {
	.zero = { 0x100010, 0x100018, 0x100020, 0x100030, 0x10003c }, .n_zero = 5,
	.base = 0x100000, .mask = 0x100028, .ctrl = 0x100044, .run = 0x30,
};

/* the A7's (and the A8's), iOS's version 3 and 4 path */
static const struct isp_cpu isp_cpu_a7 = {
	.zero = { 0x10000c, 0x100010, 0x100014, 0x10001c }, .n_zero = 4,
	.base = 0x100000, .mask = 0x100018, .ctrl = 0x100028, .run = 0x10,
};

/* the A11's: the A10's registers in a wrapper of its own */
static const struct isp_cpu isp_cpu_a11 = {
	.zero = { 0x2000010, 0x2000018, 0x2000020, 0x2000030, 0x200003c }, .n_zero = 5,
	.base = 0x2000000, .mask = 0x2000028, .ctrl = 0x2000044, .run = 0x10,
};

static const u32 isp_t8010_pmu_gates[] = { 0x14, 0x18, 0x20, 0x24 };
static const char * const isp_t8010_rails[] = {
	"cam-avdd", "cam-avdd2", "cam-avdd3", "cam0", "focus",
};
/*
 * The A11 (8, 8 Plus, X). Rear and telephoto (IMX343, IMX353) have the same
 * presets: 16:9 from the 2x2-binned 2112x1188 preset 3 (up to 240 fps), 4:3
 * from the binned 2112x1512 preset 8 (60 fps), 4K from the 4224x2376 preset 2
 * (60 fps), 12 MP from preset 1. The front (IMX354) has the A10's presets.
 *
 * The full resolutions (12 MP, the front's 7 MP) and the rear's binned 4:3
 * frame (2016x1512) are the sizes of a photo and of its preview: taken when
 * asked for, not enumerated, so that an application that streams the largest
 * size it finds gets video (1080p, as on iOS) and not 30 photos a second.
 *
 * The window: about 94 MB for the firmware (16 MB for itself, a 52 MB heap,
 * 25 MB it asks for at boot), then the raw buffers (six or eight, 10-bit
 * packed: binned 3.1 MB, 4224x2376 12.6 MB, 12 MP 15.3 MB) and 11 to 13 MB
 * more with the unbinned presets, then the frames.
 */
static const struct isp_mode isp_t8015_rear_modes[] = {
	{ 1920, 1080, 3, 240, 192, 32 }, { 1280, 720, 3, 240, 192, 32 },
	{ 640, 360, 3, 240, 192, 32 }, { 2112, 1188, 3, 240, 192, 32, true },
	{ 1600, 1200, 8, 60, 192, 48 }, { 1024, 768, 8, 60, 192, 48 },
	{ 640, 480, 8, 60, 192, 48 }, { 2016, 1512, 8, 60, 192, 48, true },
	{ 3840, 2160, 2, 60, 288, 96, .uhd = true },
	{ 4032, 3024, 1, 30, 336, 112, true },
};

static const struct isp_mode isp_t8015_front_modes[] = {
	{ 1920, 1080, 2, 30, 224, 80 }, { 1280, 720, 2, 30, 224, 80 },
	{ 640, 360, 2, 30, 224, 80 }, { 1600, 1200, 1, 30, 224, 72 },
	{ 1024, 768, 1, 30, 224, 72 }, { 640, 480, 1, 30, 224, 72 },
	{ 3840, 2160, 2, 30, 288, 80, .uhd = true },
	{ 3088, 2320, 3, 30, 256, 72, true },
};

static const struct isp_reg_val isp_t8010_power_on[] = {
	{ 0xc0000 + ISP_REFCLK_EN(0), 0 }, { 0xc0000 + ISP_REFCLK_EN(2), 0 },
};

/* the telephoto shares the rear camera's modes */
static const struct isp_cam isp_t8010_cams[] = {
	{ .name = "rear", .label = "Rear camera", .ch = 0, .shutdown = 0,
	  .af = true, .torch = true,
	  .modes = isp_rear_modes, .n_modes = ARRAY_SIZE(isp_rear_modes) },
	{ .name = "tele", .label = "Telephoto camera", .ch = 1, .shutdown = 1,
	  .optional = true, .af = true,
	  .modes = isp_rear_modes, .n_modes = ARRAY_SIZE(isp_rear_modes) },
	{ .name = "front", .label = "Front camera", .ch = 2, .shutdown = 2,
	  .front = true,
	  .modes = isp_front_modes, .n_modes = ARRAY_SIZE(isp_front_modes) },
};

/*
 * The iPad 6 and iPad 7: the front camera is wired where the 7 Plus has its
 * telephoto (the ADT's second shutdown line and clock pad), so it is
 * channel 1.
 */
static const struct isp_cam isp_j171_cams[] = {
	{ .name = "rear", .label = "Rear camera", .ch = 0, .shutdown = 0,
	  .af = true, .torch = true,
	  .modes = isp_j171_rear_modes, .n_modes = ARRAY_SIZE(isp_j171_rear_modes) },
	{ .name = "front", .label = "Front camera", .ch = 1, .shutdown = 2,
	  .front = true,
	  .modes = isp_j171_front_modes, .n_modes = ARRAY_SIZE(isp_j171_front_modes) },
};

/* the boards whose cameras differ from their SoC's phones */
static const struct isp_board isp_t8010_boards[] = {
	{ 0x26, isp_j171_cams, ARRAY_SIZE(isp_j171_cams) },	/* J71b, iPad 6 */
	{ 0x27, isp_j171_cams, ARRAY_SIZE(isp_j171_cams) },	/* J72b, iPad 6 cellular */
	{ 0x28, isp_j171_cams, ARRAY_SIZE(isp_j171_cams) },
	{ 0x29, isp_j171_cams, ARRAY_SIZE(isp_j171_cams) },	/* J172, cellular */
};

static const struct isp_soc isp_t8010 = {
	.name = "t8010-isp",
	.fw_name = "apple/isp-t8010.bin",
	.fw_size = 0x600000,
	.lo_end = 0x28000,		/* first window: 0..0x28000 */
	.hi_start = 0x30000,		/* second window: 0x30000..0x140000 */
	.pmu_gates = isp_t8010_pmu_gates,
	.n_pmu_gates = ARRAY_SIZE(isp_t8010_pmu_gates),
	.pmu_busy = { 0x1c, 0x28 },
	.cpu = &isp_cpu_a9,
	.clocks_on = 0x20080,
	.irq = 0x40100,
	.misc = 0xc0000,
	.version_reg = 0xa0000,
	.args_version = 0xc,
	.n_refclk = 3,
	.power_on = isp_t8010_power_on,
	.n_power_on = ARRAY_SIZE(isp_t8010_power_on),
	.refclk_cfg = REFCLK_CFG,
	.rails = isp_t8010_rails,
	.n_rails = ARRAY_SIZE(isp_t8010_rails),
	.model = "T8010",
	.cams = isp_t8010_cams,
	.n_cams = ARRAY_SIZE(isp_t8010_cams),
	.boards = isp_t8010_boards,
	.n_boards = ARRAY_SIZE(isp_t8010_boards),
	.controls = true,
	.torch_max = 255,
};

static const char * const isp_t8011_rails[] = {
	"cam-avdd", "cam-avdd2", "cam0", "cam1", "focus", "sphere-svdd",
};

static const struct isp_soc isp_t8011 = {
	.name = "t8011-isp",
	.fw_name = "apple/isp-t8011.bin",
	.fw_size = 0x600000,
	.lo_end = 0x28000,		/* first window: 0..0x28000 */
	.hi_start = 0x30000,		/* second window: 0x30000..0x140000 */
	.pmu_gates = isp_t8010_pmu_gates,
	.n_pmu_gates = ARRAY_SIZE(isp_t8010_pmu_gates),
	.pmu_busy = { 0x1c, 0x28 },
	.cpu = &isp_cpu_a9,
	.clocks_on = 0x20080,
	.irq = 0x40100,
	.misc = 0xc0000,
	.version_reg = 0xa0000,
	.args_version = 0xc,
	.n_refclk = 3,
	.power_on = isp_t8010_power_on,
	.n_power_on = ARRAY_SIZE(isp_t8010_power_on),
	.refclk_cfg = REFCLK_CFG,
	.rails = isp_t8011_rails,
	.n_rails = ARRAY_SIZE(isp_t8011_rails),
	.version = 7,
	.model = "T8011",
	.cams = isp_t8010_cams,
	.n_cams = ARRAY_SIZE(isp_t8010_cams),
	/* Thaos allocates a 68 MB extra heap (111 MB total at boot). */
	.win_pad_mb = 32,
	.controls = true,
	.torch_max = 255,
};

/* the A8's layout: 0x24-0x40 and 0x48-0x64, busy at 0x44 and 0x68 */
static const u32 isp_s8000_pmu_gates[] = {
	0x24, 0x28, 0x2c, 0x30, 0x34, 0x38, 0x3c, 0x40,
	0x48, 0x4c, 0x50, 0x54, 0x58, 0x5c, 0x60, 0x64,
};
static const char * const isp_s8000_rails[] = { "cam-avdd", "cam-avdd2", "cam0" };
/*
 * The 6s Plus adds the lens actuator's enable (ADT function-focus_subdev),
 * which iOS raises before the sensor and drops after it. The firmware
 * probes the actuator at boot: with the enable low it never moves the lens.
 */
static const char * const isp_n66_rails[] = {
	"cam-avdd", "cam-avdd2", "cam0", "focus",
};
/* iOS's version 5 path (AppleH6CamIn) */
static const struct isp_reg_val isp_s8000_pre_boot[] = {
	{ 0x20, 0x80550034 }, { 0x10080c, 0x60000001 }, { 0x100040, 0x000f0401 },
};

/* the A9: no telephoto, the front camera on channel 1 */
static const struct isp_cam isp_s8000_cams[] = {
	{ .name = "rear", .label = "Rear camera", .ch = 0, .shutdown = 0,
	  .af = true, .torch = true,
	  .modes = isp_s8000_rear_modes, .n_modes = ARRAY_SIZE(isp_s8000_rear_modes) },
	{ .name = "front", .label = "Front camera", .ch = 1, .shutdown = 2,
	  .front = true,
	  .modes = isp_s8000_front_modes, .n_modes = ARRAY_SIZE(isp_s8000_front_modes) },
};

static const struct isp_cam isp_s8000_se_cams[] = {
	{ .name = "rear", .label = "Rear camera", .ch = 0, .shutdown = 0,
	  .af = true, .torch = true,
	  .modes = isp_s8000_rear_modes, .n_modes = ARRAY_SIZE(isp_s8000_rear_modes) },
	{ .name = "front", .label = "Front camera", .ch = 1, .shutdown = 2,
	  .front = true,
	  .modes = isp_s8000_se_front_modes,
	  .n_modes = ARRAY_SIZE(isp_s8000_se_front_modes) },
};

static const struct isp_board isp_s8000_boards[] = {
	{ 0x82, isp_s8000_cams, ARRAY_SIZE(isp_s8000_cams),	/* N66, 6s Plus */
	  .rails = isp_n66_rails, .n_rails = ARRAY_SIZE(isp_n66_rails) },
	{ 0x84, isp_s8000_se_cams, ARRAY_SIZE(isp_s8000_se_cams) },
};

static const struct isp_soc isp_s8000 = {
	.name = "s8000-isp",
	.fw_name = "apple/isp-s8000.bin",
	.fw_size = 0x400000,
	.lo_end = 0x22000,		/* first window: 0..0x22000 */
	.hi_start = 0x28000,		/* second window: 0x28000..0x140000 */
	.pmu_gates = isp_s8000_pmu_gates,
	.n_pmu_gates = ARRAY_SIZE(isp_s8000_pmu_gates),
	.pmu_busy = { 0x44, 0x68 },
	.cpu = &isp_cpu_a9,
	.clocks_on = 0x20080,
	.irq = 0x40100,
	.misc = 0xc0000,
	.version_reg = 0xa0000,
	.args_version = 0xc,
	.n_refclk = 2,
	.refclk_cfg = 0x81000018,	/* ADT byte 0x58: source 1, divider 24 */
	.rails = isp_s8000_rails,
	.n_rails = ARRAY_SIZE(isp_s8000_rails),
	.version = 5,
	.pre_boot = isp_s8000_pre_boot,
	.n_pre_boot = ARRAY_SIZE(isp_s8000_pre_boot),
	.stop_drain = 0x10081c,
	.model = "S8000",
	.cams = isp_s8000_cams,
	.n_cams = ARRAY_SIZE(isp_s8000_cams),
	.boards = isp_s8000_boards,
	.n_boards = ARRAY_SIZE(isp_s8000_boards),
	.a8_stream = true,
	.torch_max = ARRAY_SIZE(isp_s8000_torch_levels),
	.torch_levels = isp_s8000_torch_levels,
	/* the 6s: pools 1 and 2 on channel 0, 16 and 17 on channel 1 */
	.chan_pools = 15,
	.meta_pool = 1,
	.preview_pool = 2,
	.meta_size = 0x2c40,
};

/*
 * The A9X (S8001, iPad Pro 1st gen): AppleH6CamIn's version 5 ISP, sharing
 * the A9's register layout, pre-boot writes, PMU gates, CPU window, stop
 * drain and PMGR reference clock setup (0x20e040210, ADT ISPC byte 0x58:
 * source 1, divider 24; verified in iPadOS 16.7.16 20H392 AppleH6CamIn and
 * AppleS8001PMGR). Its camera rails differ from the A9 phones' (ADT
 * cam_avdd_ldo, cam0_ldo, cam1_ldo).
 */
static const char * const isp_s8001_rails[] = { "cam-avdd", "cam0", "cam1" };

/*
 * The A9X's front camera (IMX190, sensor 0x190) on iPadOS 16.7.16: its
 * presets are 0 (1376x968), 4 (1376x776) and 3 (1296x968, the 2x2-binned
 * 4:3 mode). The A9's 5 MP preset 3 (2592x1936) is not here: the firmware
 * rejects that crop ("within [0,0][1296,968]") and its channel then stops
 * answering (ChannelStop timed out).
 */
static const struct isp_mode isp_s8001_front_modes[] = {
	S8000_FRONT(1024, 720, 0, 1376, 968, 192, 32),
	S8000_FRONT(1376, 968, 0, 1376, 968, 192, 32),
	S8000_FRONT(1280, 720, 4, 1376, 776, 192, 32),
	S8000_FRONT(640, 360, 4, 1376, 776, 192, 32),
	S8000_FRONT(1376, 776, 4, 1376, 776, 192, 32, .unlisted = true),
	S8000_FRONT(1024, 768, 3, 1296, 968, 192, 32),
	S8000_FRONT(640, 480, 3, 1296, 968, 192, 32),
};

static const struct isp_cam isp_s8001_cams[] = {
	{ .name = "rear", .label = "Rear camera", .ch = 0, .shutdown = 0,
	  .af = true, .torch = true,
	  .modes = isp_s8000_rear_modes, .n_modes = ARRAY_SIZE(isp_s8000_rear_modes) },
	{ .name = "front", .label = "Front camera", .ch = 1, .shutdown = 2,
	  .front = true,
	  .modes = isp_s8001_front_modes, .n_modes = ARRAY_SIZE(isp_s8001_front_modes) },
};

static const struct isp_soc isp_s8001 = {
	.name = "s8001-isp",
	.fw_name = "apple/isp-s8000.bin",
	.fw_size = 0x400000,
	.lo_end = 0x22000,		/* first window: 0..0x22000 */
	.hi_start = 0x28000,		/* second window: 0x28000..0x140000 */
	.pmu_gates = isp_s8000_pmu_gates,
	.n_pmu_gates = ARRAY_SIZE(isp_s8000_pmu_gates),
	.pmu_busy = { 0x44, 0x68 },
	.cpu = &isp_cpu_a9,
	.clocks_on = 0x20080,
	.irq = 0x40100,
	.misc = 0xc0000,
	.version_reg = 0xa0000,
	.args_version = 0xc,
	.n_refclk = 2,
	.refclk_cfg = 0x81000018,	/* ADT byte 0x58: source 1, divider 24 */
	.rails = isp_s8001_rails,
	.n_rails = ARRAY_SIZE(isp_s8001_rails),
	.version = 5,
	.pre_boot = isp_s8000_pre_boot,
	.n_pre_boot = ARRAY_SIZE(isp_s8000_pre_boot),
	.stop_drain = 0x10081c,
	.model = "S8001",
	.cams = isp_s8001_cams,
	.n_cams = ARRAY_SIZE(isp_s8001_cams),
	.a8_stream = true,
	.torch_max = ARRAY_SIZE(isp_s8000_torch_levels),
	.torch_levels = isp_s8000_torch_levels,
	.chan_pools = 15,
	.meta_pool = 1,
	.preview_pool = 2,
	.meta_size = 0x2c40,
};

/*
 * The A7 (S5L8960X, version 3): AppleH6CamIn's other path, the A8's CPU
 * window, two PMU gate pairs with a busy count in each gate's top byte, the
 * reference clocks lower in the PMGR, no rails in the ADT and a 3 MB firmware
 * buffer.
 *
 * Its presets by CH_CAMERA_CONFIG_GET (iPad mini 2): rear 0 2592x1944
 * (5 MP), 1 2592x1460, 2 and 6 1296x972 (binned), 3 1296x728, 4 and 5
 * 640x360; front 0 and 6 1280x960, 1 and 7 1376x776, 2 and 3 640x360, 4
 * 1376x960, 5 640x480. Each preset's top rate is in that reply (+0x1c,
 * fps * 256): rear 0 24 fps (it streamed at about 23), 3 60 fps, the others
 * 29.97; 60 fps is not offered yet. The raw buffers' room is a guess for 16
 * bits per pixel, as on the A9.
 */
static const u32 isp_s5l8960x_pmu_gates[] = { 0x1c, 0x20, 0x1001c, 0x10020 };
static const struct isp_reg_val isp_s5l8960x_pre_boot[] = {
	{ 0x21004, 0x404 }, { 0x18, 0x240010 }, { 0x1c, 0x3030 }, { 0x20, 0x4040 },
};

#define S5L8960X_MODE(w, h, preset, fps, pw, ph, raw, ...)	\
	{ w, h, preset, fps, 192, raw, ##__VA_ARGS__, .crop_w = pw, .crop_h = ph }

static const struct isp_mode isp_s5l8960x_rear_modes[] = {
	S5L8960X_MODE(1920, 1080, 1, 30, 2592, 1460, 64),
	S5L8960X_MODE(1280, 720, 3, 30, 1296, 728, 32),
	S5L8960X_MODE(640, 360, 3, 30, 1296, 728, 32),
	S5L8960X_MODE(2592, 1460, 1, 30, 2592, 1460, 64, .unlisted = true),
	S5L8960X_MODE(1296, 972, 2, 30, 1296, 972, 32),
	S5L8960X_MODE(1024, 768, 2, 30, 1296, 972, 32),
	S5L8960X_MODE(640, 480, 2, 30, 1296, 972, 32),
	S5L8960X_MODE(1600, 1200, 0, 24, 2592, 1944, 80),
	S5L8960X_MODE(2592, 1944, 0, 24, 2592, 1944, 80),
};

static const struct isp_mode isp_s5l8960x_front_modes[] = {
	S5L8960X_MODE(1280, 720, 1, 30, 1376, 776, 32),
	S5L8960X_MODE(640, 360, 1, 30, 1376, 776, 32),
	S5L8960X_MODE(1376, 776, 1, 30, 1376, 776, 32, .unlisted = true),
	S5L8960X_MODE(1280, 960, 0, 30, 1280, 960, 32),
	S5L8960X_MODE(640, 480, 0, 30, 1280, 960, 32),
};

static const struct isp_cam isp_s5l8960x_cams[] = {
	{ .name = "rear", .label = "Rear camera", .ch = 0, .shutdown = 0, .af = true,
	  .modes = isp_s5l8960x_rear_modes, .n_modes = ARRAY_SIZE(isp_s5l8960x_rear_modes) },
	{ .name = "front", .label = "Front camera", .ch = 1, .shutdown = 2, .front = true,
	  .modes = isp_s5l8960x_front_modes, .n_modes = ARRAY_SIZE(isp_s5l8960x_front_modes) },
};

static const struct isp_soc isp_s5l8960x = {
	.name = "s5l8960x-isp",
	.fw_name = "apple/isp-s5l8960x.bin",
	.fw_size = 0x300000,
	.lo_end = 0x22000,		/* first window: 0..0x22000 */
	.hi_start = 0x28000,		/* second window: 0x28000..0x140000 */
	.pmu_gates = isp_s5l8960x_pmu_gates,
	.n_pmu_gates = ARRAY_SIZE(isp_s5l8960x_pmu_gates),
	.pmu_busy_mask = 0xff000000,
	.cpu = &isp_cpu_a7,
	.clocks_on = 0x20080,
	.irq = 0x40100,
	.misc = 0xc0000,
	.version_reg = 0xa0000,
	.args_version = 0xc,
	.n_refclk = 2,
	.refclk_cfg = 0x80000028,	/* ADT byte 0x28: source 0, divider 40 */
	.version = 3,
	.pre_boot = isp_s5l8960x_pre_boot,
	.n_pre_boot = ARRAY_SIZE(isp_s5l8960x_pre_boot),
	.stop_drain = 0x10081c,
	.model = "S5L8960X",
	.cams = isp_s5l8960x_cams,
	.n_cams = ARRAY_SIZE(isp_s5l8960x_cams),
	.a8_stream = true,
	/* the A7's H6ISP firmware takes the 3A commands once the stream starts */
	.has_3a = true,
	/* its metadata: same firmware as the A8, magic 0x32c, the A10's sections */
	.meta_magic = 0x32c,
	.meta_known = true,
	/* CH_BUFFER_POOL_CONFIG_GET: the A9's numbering */
	.chan_pools = 15,
	.meta_pool = 1,
	.preview_pool = 2,
	.meta_size = 0x2c40,
};

/*
 * The A8 (T7000): the A8X's version 4 ISP and the A7's firmware (adc-athena,
 * byte-identical in the iPhone 6's iOS 12.5.1). Tom Ballard's iPhone 6
 * driver (linux#231) booted it the A8X's way: the A7's CPU window, the A8's
 * PMU gates, no pre-boot writes and a 3 MB firmware buffer. The reference
 * clock registers are the kext's version 4 ones, as on the A8X; their
 * setting is ADT ISPC byte 0x28, the A7's. The iPhones' sensors have supplies
 * of their own (ADT cam_avdd_ldo and focus_ldo); the 6 Plus (0x1a) uses its
 * IMX237 / IMX190 mode tables, the iPad mini 4 (0x38, 0x39) the iPad Air 2's,
 * while the other A8 boards fall back to the A7's.
 */
static const char * const isp_t7000_rails[] = { "cam-avdd", "cam-focus" };

#define T7000_MODE(w, h, preset, fps, pw, ph, win, raw, ...)	\
	{ w, h, preset, fps, win, raw, ##__VA_ARGS__, .crop_w = pw, .crop_h = ph }

/*
 * iPhone 6 Plus (N56, platform 0x1a):
 * Rear IMX237 (0x237, 8 MP) presets from Athena firmware:
 *   0: 3264x2448 @ 30 fps (full 8 MP 4:3)
 *   4: 1632x916  @ 120 fps (2x2 binned 16:9)
 *  10: 3264x1836 @ 30 fps (full 16:9)
 *  11: 1632x1224 @ 60 fps (2x2 binned 4:3)
 * Front IMX190 (0x190) presets from Athena firmware:
 *   0: 1376x968  @ 60 fps (4:3)
 *   4: 1376x776  @ 30 fps (16:9)
 */
static const struct isp_mode isp_t7000_n56_rear_modes[] = {
	T7000_MODE(1920, 1080, 10, 30, 3264, 1836, 192, 80),
	T7000_MODE(1280, 720, 4, 30, 1632, 916, 192, 32),
	T7000_MODE(640, 360, 4, 30, 1632, 916, 192, 32),
	T7000_MODE(1632, 916, 4, 30, 1632, 916, 192, 32, .unlisted = true),
	T7000_MODE(1600, 1200, 11, 30, 1632, 1224, 192, 32),
	T7000_MODE(1296, 972, 11, 30, 1632, 1224, 192, 32),
	T7000_MODE(1024, 768, 11, 30, 1632, 1224, 192, 32),
	T7000_MODE(640, 480, 11, 30, 1632, 1224, 192, 32),
	T7000_MODE(1632, 1224, 11, 30, 1632, 1224, 192, 32, .unlisted = true),
	T7000_MODE(3264, 2448, 0, 30, 3264, 2448, 224, 112),
};

static const struct isp_mode isp_t7000_n56_front_modes[] = {
	T7000_MODE(1280, 720, 4, 30, 1376, 776, 192, 32),
	T7000_MODE(640, 360, 4, 30, 1376, 776, 192, 32),
	T7000_MODE(1376, 776, 4, 30, 1376, 776, 192, 32, .unlisted = true),
	T7000_MODE(1280, 960, 0, 30, 1376, 968, 192, 32),
	T7000_MODE(1024, 768, 0, 30, 1376, 968, 192, 32),
	T7000_MODE(640, 480, 0, 30, 1376, 968, 192, 32),
};

static const struct isp_cam isp_t7000_n56_cams[] = {
	{ .name = "rear", .label = "Rear camera", .ch = 0, .shutdown = 0, .af = true,
	  .modes = isp_t7000_n56_rear_modes,
	  .n_modes = ARRAY_SIZE(isp_t7000_n56_rear_modes) },
	{ .name = "front", .label = "Front camera", .ch = 1, .shutdown = 2, .front = true,
	  .modes = isp_t7000_n56_front_modes,
	  .n_modes = ARRAY_SIZE(isp_t7000_n56_front_modes) },
};

/*
 * The iPad Air 2 (J81 platform 0x3b, J82 0x3c; T7001, t7001-air2.dtsi) and
 * the iPad mini 4 (J96 0x38, J97 0x39; T7000) share the cameras: rear 0x229
 * (8 MP) and front 0x190 (the iPhone 6 Plus's IMX190).
 * Rear presets by CH_CAMERA_CONFIG_GET (J82, Athena firmware):
 *   0: 3272x2456 @ 30 fps (full 4:3)
 *   1: 3272x1844 @ 30 fps (full 16:9)
 *   2: 1636x924  @ 120 fps (2x2 binned 16:9)
 *   3: 1636x1228 @ 30 fps (2x2 binned 4:3)
 *   4: 1288x728  @ 30 fps
 * The front's presets are the 6 Plus's (0: 1376x968, 4: 1376x776; also 3:
 * 2592x1936). With the A7's table the rear's 720p came from a 1296x728
 * window at the top left of preset 3 and photos from 2592x1944 of preset 0:
 * the picture was zoomed into its top left corner.
 * On the iPad mini 4 (J97) preset 0 streams at 30 fps steady (120 frames,
 * 60-frame delta 2.012 s = 29.8 fps), presets 1..3 stream too, and the
 * 3272x2456 window reads live pixels to its right edge; J96 is the same
 * board family, untested.
 */
static const struct isp_mode isp_air2_rear_modes[] = {
	T7000_MODE(1920, 1080, 1, 30, 3272, 1844, 192, 80),
	T7000_MODE(1280, 720, 2, 30, 1636, 924, 192, 32),
	T7000_MODE(640, 360, 2, 30, 1636, 924, 192, 32),
	T7000_MODE(1636, 924, 2, 30, 1636, 924, 192, 32, .unlisted = true),
	T7000_MODE(1600, 1200, 3, 30, 1636, 1228, 192, 32),
	T7000_MODE(1296, 972, 3, 30, 1636, 1228, 192, 32),
	T7000_MODE(1024, 768, 3, 30, 1636, 1228, 192, 32),
	T7000_MODE(640, 480, 3, 30, 1636, 1228, 192, 32),
	T7000_MODE(1636, 1228, 3, 30, 1636, 1228, 192, 32, .unlisted = true),
	T7000_MODE(3272, 2456, 0, 30, 3272, 2456, 224, 112),
};

static const struct isp_cam isp_air2_cams[] = {
	{ .name = "rear", .label = "Rear camera", .ch = 0, .shutdown = 0, .af = true,
	  .modes = isp_air2_rear_modes,
	  .n_modes = ARRAY_SIZE(isp_air2_rear_modes) },
	{ .name = "front", .label = "Front camera", .ch = 1, .shutdown = 2, .front = true,
	  .modes = isp_t7000_n56_front_modes,
	  .n_modes = ARRAY_SIZE(isp_t7000_n56_front_modes) },
};

/*
 * The tables are chosen by the ADT isp sensor-type. The iPhone 6 (N61)
 * reports 0x2a, not the 6 Plus's 0x1a (t7000-n61.dts, t7000-n56.dts), and
 * which sensor that is, with which presets, is not known: it keeps the A7's
 * table, which streams on it, until its sensor's presets are read.
 */
static const struct isp_board isp_t7000_boards[] = {
	{ 0x1a, isp_t7000_n56_cams, ARRAY_SIZE(isp_t7000_n56_cams) },
	{ 0x38, isp_air2_cams, ARRAY_SIZE(isp_air2_cams) },
	{ 0x39, isp_air2_cams, ARRAY_SIZE(isp_air2_cams) },
};

static const struct isp_soc isp_t7000 = {
	.name = "t7000-isp",
	.fw_name = "apple/isp-s5l8960x.bin",
	.fw_size = 0x300000,
	.lo_end = 0x22000,		/* first window: 0..0x22000 */
	.hi_start = 0x28000,		/* second window: 0x28000..0x140000 */
	.pmu_gates = isp_s8000_pmu_gates,
	.n_pmu_gates = ARRAY_SIZE(isp_s8000_pmu_gates),
	.pmu_busy = { 0x44, 0x68 },
	.cpu = &isp_cpu_a7,
	.clocks_on = 0x20080,
	.irq = 0x40100,
	.misc = 0xc0000,
	.version_reg = 0xa0000,
	.args_version = 0xc,
	.n_refclk = 2,
	.refclk_cfg = 0x80000028,	/* ADT byte 0x28: source 0, divider 40 */
	.rails = isp_t7000_rails,
	.n_rails = ARRAY_SIZE(isp_t7000_rails),
	.version = 4,
	.stop_drain = 0x10081c,
	.model = "T7000",
	.cams = isp_s5l8960x_cams,
	.n_cams = ARRAY_SIZE(isp_s5l8960x_cams),
	.boards = isp_t7000_boards,
	.n_boards = ARRAY_SIZE(isp_t7000_boards),
	.a8_stream = true,
	/* the A7's firmware takes the 3A commands once the stream starts */
	.has_3a = true,
	/* its metadata: magic 0x32c, the A10's sections, the reported size */
	.meta_magic = 0x32c,
	.meta_known = true,
	/* CH_BUFFER_POOL_CONFIG_GET: the A9's numbering, as on the A7 */
	.chan_pools = 15,
	.meta_pool = 1,
	.preview_pool = 2,
	.meta_size = 0x2c40,
};

static const struct isp_board isp_t7001_boards[] = {
	{ 0x3b, isp_air2_cams, ARRAY_SIZE(isp_air2_cams) },
	{ 0x3c, isp_air2_cams, ARRAY_SIZE(isp_air2_cams) },
};

/*
 * The A8X (T7001): AppleH6CamIn's version 4 ISP, with the A7's firmware
 * (adc-athena, byte-identical in iOS 12.5.8 and iPadOS 15.8). The kext's
 * version 4 path (ISP_Init, the stop and power-down routines of the iOS 12
 * and iPadOS 15 kernelcaches) has the A7's CPU window and the A9's PMU
 * gates, busy at 0x44 and 0x68, and no pre-boot writes. Its reference
 * clock registers (0x20e010218, the version table) are in the DT; their
 * setting is the A7's: the J81's ADT has no ISPC function. The iPad Air 2's
 * cameras have tables of their own (isp_t7001_boards); another board keeps
 * the A7's, whose larger presets are cropped at their top left.
 */
static const struct isp_soc isp_t7001 = {
	.name = "t7001-isp",
	.fw_name = "apple/isp-s5l8960x.bin",
	.fw_size = 0x300000,
	.lo_end = 0x22000,		/* first window: 0..0x22000 */
	.hi_start = 0x28000,		/* second window: 0x28000..0x140000 */
	.pmu_gates = isp_s8000_pmu_gates,
	.n_pmu_gates = ARRAY_SIZE(isp_s8000_pmu_gates),
	.pmu_busy = { 0x44, 0x68 },
	.cpu = &isp_cpu_a7,
	.clocks_on = 0x20080,
	.irq = 0x40100,
	.misc = 0xc0000,
	.version_reg = 0xa0000,
	.args_version = 0xc,
	.n_refclk = 2,
	.refclk_cfg = 0x80000028,	/* the A7's: source 0, divider 40 */
	.version = 4,
	.stop_drain = 0x10081c,
	.model = "T7001",
	.cams = isp_s5l8960x_cams,
	.n_cams = ARRAY_SIZE(isp_s5l8960x_cams),
	.boards = isp_t7001_boards,
	.n_boards = ARRAY_SIZE(isp_t7001_boards),
	.a8_stream = true,
	/* the A8X's H6ISP firmware takes the 3A commands once the stream starts */
	.has_3a = true,
	/* its metadata: same firmware as the A8, magic 0x32c, the A10's sections */
	.meta_magic = 0x32c,
	.meta_known = true,
	/* CH_BUFFER_POOL_CONFIG_GET: the A9's numbering, as on the A7 */
	.chan_pools = 15,
	.meta_pool = 1,
	.preview_pool = 2,
	.meta_size = 0x2c40,
};

/*
 * The A11 (iOS's AppleH10CamIn, ISP version 8): the A10's blocks moved, the
 * DART at 0x3288000. The four gates below stop the CPU's bus masters as the
 * A10's do; their busy registers are assumed to follow them as on the A10.
 * iOS takes the reference clocks' setting from the ADT (isp,
 * function-conf_isp_ref*_clk_freq, option 0: source 2, divider 30) and, at
 * power-on, clears the sensors' reset pads' registers and sets the reference
 * clocks' before it hands the pads to the ISP.
 */
static const u32 isp_t8015_pmu_gates[] = { 0x1c, 0x20, 0x28, 0x2c };
static const struct isp_reg_val isp_t8015_power_on[] = {
	{ 0x32a8000 + ISP_SENSOR_RESET(0), 0 }, { 0x32a8000 + ISP_SENSOR_RESET(1), 0 },
	{ 0x32a8000 + ISP_SENSOR_RESET(2), 0 }, { 0x32a8000 + ISP_SENSOR_RESET(3), 0 },
	{ 0x32a8248, 0 },
	{ 0x32a8000 + ISP_REFCLK_EN(0), 1 }, { 0x32a8000 + ISP_REFCLK_EN(1), 1 },
	{ 0x32a8000 + ISP_REFCLK_EN(2), 1 },
};

/* the A10's channels: rear, telephoto (iPhone 8 Plus and X), front */
static const struct isp_cam isp_t8015_cams[] = {
	{ .name = "rear", .label = "Rear camera", .ch = 0, .shutdown = 0,
	  .af = true, .torch = true,
	  .modes = isp_t8015_rear_modes, .n_modes = ARRAY_SIZE(isp_t8015_rear_modes) },
	{ .name = "tele", .label = "Telephoto camera", .ch = 1, .shutdown = 1,
	  .optional = true, .af = true,
	  .modes = isp_t8015_rear_modes, .n_modes = ARRAY_SIZE(isp_t8015_rear_modes) },
	{ .name = "front", .label = "Front camera", .ch = 2, .shutdown = 2,
	  .front = true,
	  .modes = isp_t8015_front_modes, .n_modes = ARRAY_SIZE(isp_t8015_front_modes) },
};

static const struct isp_soc isp_t8015 = {
	.name = "t8015-isp",
	.fw_name = "apple/isp-t8015.bin",
	.fw_size = 0x1000000,
	.ipc_size = 0x20000,
	.lo_end = 0x3288000,		/* first window: 0..0x3288000 */
	.hi_start = 0x3294000,		/* second window: 0x3294000..0x3681000 */
	.pmu_gates = isp_t8015_pmu_gates,
	.n_pmu_gates = ARRAY_SIZE(isp_t8015_pmu_gates),
	.pmu_busy = { 0x24, 0x30 },
	.clocks_on = 0x3280080,
	.irq = 0x3298100,
	.misc = 0x32a8000,
	.cpu = &isp_cpu_a11,
	.cpu_reset = 0x1010310,
	.clock = 0x3000074,
	.clock_id = 0x3000000,
	.clock_version = 8,
	.args_version = 0x14,
	.dma_bits = 30,
	.base0 = true,
	.meta_magic = 0xd20,
	.n_refclk = 3,
	.power_on = isp_t8015_power_on,
	.n_power_on = ARRAY_SIZE(isp_t8015_power_on),
	.refclk_cfg = 0x8200001e,
	.stop_drain = 0x200081c,
	.model = "T8015",
	.chan_pools = 30,		/* until the firmware reports its pools */
	.meta_pool = 0,
	.preview_pool = 1,
	.meta_size = META_SIZE,
	.pool_records = 30,
	.buf_entry = BUF_ENTRY_MAX,
	.cams = isp_t8015_cams,
	.n_cams = ARRAY_SIZE(isp_t8015_cams),
	.controls = true,
	.torch_max = 255,
	.torch_no_gpio = true,
};

/*
 * The A12 (XR, XS; iOS's AppleH10CamIn, ISP version 9): the A11's ISP and
 * handshake, the A11's register blocks lower in a 0x1e8d000 window, and the
 * M1's CPU block at 0x1400000 (RVBAR at 0x1050000). Offsets from iOS 17.7's
 * per-version tables (AppleH10CameraInterface). Stopping the CPU by force
 * writes 0xff00ff to three fabric registers instead of the A11's gates; a
 * firmware that powered down has them written 0 and drained instead.
 */
static const struct isp_cpu isp_cpu_a12 = {
	.base = 0x1400000, .ctrl = 0x1400044, .run = 0x10, .rvbar = 0x1050000,
};

static const u32 isp_t8020_fabric[] = { 0x71c, 0x758, 0x794 };
/*
 * The boot configuration iOS (AppleH10CamIn::start, 08a3e66c) gives the
 * XR (platform 0xc4): 20 words, all 0 but word 14, "no AHFD" (1 unless
 * the ADT isp node has cam-ahfd-available; n841's has not). The firmware
 * reads it at 0x1d9a98: with 0 it treats the AHFD block (ISP+0x1870000,
 * its power domain pmgr+0x84048 off) as present and takes a data abort
 * saving its registers when the front camera powers up. Words 12/13
 * (rcam0-ansel-ldo20, -svdd-enable) and 15 (SOC_SPMI, platforms with
 * byte 0x34e of their table entry set; 0xc4's is 0) stay 0 here.
 */
static const u32 isp_t8020_boot_cfg[20] = { [14] = 1 };
/*
 * iOS's ISP power-on (08a42688..08a428b8) after CLOCKS_ON, before the
 * firmware starts: EnableSensorRefClockForChannel for each camera of the
 * platform (0xc4: rear clock 0, front 1, infrared 2) writes 1 to the
 * clock's enable in misc (v9: +0x200, +0x220, +0x240) and switches its AP
 * pin to the peripheral function (the "func1" pin state); then
 * EnableCamPMU raises the camera PMU's reset line (pmu-reset-gpios). Its
 * other power-on (08a530c4), version 9 on a platform whose entry has byte
 * 0x34d set (0xc4 has), also sets the sensor pad at 0x1aa8018 to 0x41 (0x40
 * when off; the A11's is misc+0x204 = 1).
 */
static const struct isp_reg_val isp_t8020_power_on[] = {
	{ 0x1aa4200, 1 }, { 0x1aa4220, 1 }, { 0x1aa4240, 1 },
	{ 0x1aa8018, 0x41 },
};

/*
 * The XR's cameras by CH_CAMERA_CONFIG_GET: channel 0 is the
 * rear wide (sensor 0x403; presets 0 4224x3176 60 fps, 1 4224x6336 (two
 * 4224x3168 exposures) 30, 2 4224x2376 60, 3 4224x3176 60, 4 2112x1188
 * binned 240, 5 4224x2376 120, 6 2112x1588 binned 60, 7 4224x6048 (2 x
 * 4224x3024) 30, 8 4032x3024 60); channel 2 the front colour camera
 * (sensor 0x414, provisioned); channel 3 the infrared camera (1104x1312).
 * Rates are the reply's u16 at +0x1c / 256. The rear runs its binned presets and 4K
 * from preset 2 (4224x2376), AE capped at 30 fps (the firmware's own rate
 * on preset 4 is 120; 4K runs at about 23); raw_mb is what CH_START
 * allocates (preset 6: 160 MB, preset 8: 224 MB). win_mb stays at WIN_MB:
 * win_pad_mb covers the largest preset so switching modes doesn't require
 * a power cycle. With less, preset 8's start asserts when its 12 MB 'TATS'
 * buffer does not fit.
 */
static const struct isp_mode isp_t8020_rear_modes[] = {
	{ 1920, 1080, 4, 30, 192, 160 }, { 1280, 720, 4, 30, 192, 160 },
	{ 640, 360, 4, 30, 192, 160 }, { 2112, 1188, 4, 30, 192, 160, true },
	{ 1600, 1200, 6, 30, 192, 160 }, { 1024, 768, 6, 30, 192, 160 },
	{ 640, 480, 6, 30, 192, 160 }, { 2112, 1588, 6, 30, 192, 160, true },
	{ 3840, 2160, 2, 30, 192, 176, .uhd = true },
	{ 4032, 3024, 8, 30, 192, 232, true },
};

/*
 * IMX414: binned 1696x956 (preset 2) and 1776x1220 (7), 3392x1908
 * (1) for 1080p, and 3392x2324 (0) for full resolution. Use preset 7
 * at its own size only: scaling it to 4:3 would need a crop.
 */
static const struct isp_mode isp_t8020_front_modes[] = {
	{ 1280, 720, 2, 30, 192, 160 }, { 640, 360, 2, 30, 192, 160 },
	{ 1696, 956, 2, 30, 192, 160, true },
	{ 1776, 1220, 7, 30, 192, 160, true },
	{ 1920, 1080, 1, 30, 192, 176 },
	{ 3392, 2324, 0, 30, 192, 232, true },
};

static const struct isp_cam isp_t8020_cams[] = {
	{ .name = "rear", .label = "Rear camera", .ch = 0, .shutdown = 0, .torch = true,
	  .modes = isp_t8020_rear_modes, .n_modes = ARRAY_SIZE(isp_t8020_rear_modes) },
	{ .name = "front", .label = "Front camera", .ch = 2, .shutdown = 2, .front = true,
	  .boot_file = "apple/isp-t8020-yonkers.dat",
	  .modes = isp_t8020_front_modes, .n_modes = ARRAY_SIZE(isp_t8020_front_modes) },
};

/*
 * The iPad 8 (platform 0x2c) has no camera PMU: its sensors' rails are
 * switched by the SMC (ADT isp function-cam_avdd_ldo, -cam_avdd_ldo2,
 * -cam0_ldo and -cam1_ldo) and it has AP shutdown lines, as the A10 has.
 * On the XR the camera PMU supplies the sensors.
 */
static const char * const isp_j171a_rails[] = {
	"cam-avdd", "cam-avdd2", "cam0", "cam1",
};

/*
 * The iPad 8 (platform 0x2c): the iPad 7's sensors, the rear 8 MP sensor
 * 0x229 on channel 0 and the front OV9762 on channel 2 (1 and 3 are
 * empty), with the iPad 7's presets by CH_CAMERA_CONFIG_GET: rear
 * 0 3264x2448 and 1 3264x1844 at 30 fps, 2 1632x924 binned at 120,
 * 3 1632x1228 binned at 60, 4 1280x720 at 30; front 0 1280x960,
 * 1 1376x776, 2 and 3 640x360 and 4 1376x960, all at 30. AE is capped at
 * 30 fps as on the XR. The raw buffers CH_START takes are the A12's,
 * larger than the A10's: raw_mb as on the XR, which covers them.
 */
static const struct isp_mode isp_j171a_rear_modes[] = {
	{ 1920, 1080, 1, 30, 192, 160 }, { 1280, 720, 2, 30, 192, 160 },
	{ 640, 360, 2, 30, 192, 160 }, { 1600, 1200, 3, 30, 192, 160 },
	{ 1024, 768, 3, 30, 192, 160 }, { 640, 480, 3, 30, 192, 160 },
	{ 3264, 2448, 0, 30, 192, 176, true },
};

static const struct isp_mode isp_j171a_front_modes[] = {
	{ 1280, 720, 1, 30, 192, 160 }, { 640, 360, 1, 30, 192, 160 },
	{ 1280, 960, 0, 30, 192, 160 }, { 1024, 768, 0, 30, 192, 160 },
	{ 640, 480, 0, 30, 192, 160 },
};

/*
 * No telephoto, TrueDepth or infrared camera; the front needs no boot file.
 * The clocks are iOS's (AppleH10CamIn's platform table): the rear sensor
 * runs on clock 0 and the front on clock 1, both PLL1 / 5 with divider 30
 * (selector 0), and the rear channel also takes clock 2, the camera PMU's
 * (J17x_CLK_SOC_TO_MINION in the firmware), from the 24 MHz crystal
 * (selector 2). With clock 2 on the PLL as on the XR the rear streamed at
 * 15 fps with a SIF error each frame.
 */
static const struct isp_cam isp_j171a_cams[] = {
	{ .name = "rear", .label = "Rear camera", .ch = 0, .shutdown = 0,
	  .modes = isp_j171a_rear_modes, .n_modes = ARRAY_SIZE(isp_j171a_rear_modes) },
	{ .name = "front", .label = "Front camera", .ch = 2, .shutdown = 2, .front = true,
	  .modes = isp_j171a_front_modes, .n_modes = ARRAY_SIZE(isp_j171a_front_modes) },
};

/*
 * iOS's power-on with the iPad 8's sensor pad: 0x1aa8004, as on every
 * platform whose table entry has byte 0x34d clear (the XR's has it set and
 * uses 0x1aa8018). iOS writes it 0 again before power-off.
 */
static const struct isp_reg_val isp_j171a_power_on[] = {
	{ 0x1aa4200, 1 }, { 0x1aa4220, 1 }, { 0x1aa4240, 1 },
	{ 0x1aa8004, 0x41 },
};

/*
 * iPad Air 3 (J217, platform 0xb4):
 * - Rear (ch 0, sensor 0x229): 0 3264x2456@30, 1 3264x1844@30,
 *   2 1632x924@120 (binned), 3 1632x1228@60 (binned), 4 1280x720@30.
 * - Front (ch 2, IMX314 ES2, no boot_file): 0 3856x2340@30, 1 3120x2336@30,
 *   2 3840x2160@30, 3 3088x2320@30, 4 3088x1170@60.
 */
static const struct isp_mode isp_j217_rear_modes[] = {
	{ 1280, 720, 4, 30, 192, 160, true },
	{ 640, 360, 4, 30, 192, 160 },
	{ 1632, 924, 2, 30, 192, 160, true },
	{ 1632, 1228, 3, 30, 192, 160, true },
	{ 1600, 1200, 3, 30, 192, 160 },
	{ 1024, 768, 3, 30, 192, 160 },
	{ 640, 480, 3, 30, 192, 160 },
	{ 1920, 1080, 1, 30, 192, 176 },
	{ 3264, 1844, 1, 30, 192, 176, true },
	{ 3264, 2456, 0, 30, 192, 200, true },
};

static const struct isp_mode isp_j217_front_modes[] = {
	{ 1280, 720, 2, 30, 192, 160 },
	{ 640, 360, 2, 30, 192, 160 },
	{ 1920, 1080, 2, 30, 192, 160 },
	{ 1600, 1200, 1, 30, 192, 160 },
	{ 1024, 768, 1, 30, 192, 160 },
	{ 640, 480, 1, 30, 192, 160 },
	{ 3088, 2320, 3, 30, 192, 200, true },
	{ 3856, 2340, 0, 30, 192, 200, true },
};

static const struct isp_cam isp_j217_cams[] = {
	{ .name = "rear", .label = "Rear camera", .ch = 0, .shutdown = 0,
	  .modes = isp_j217_rear_modes, .n_modes = ARRAY_SIZE(isp_j217_rear_modes) },
	{ .name = "front", .label = "Front camera", .ch = 2, .shutdown = 2, .front = true,
	  .modes = isp_j217_front_modes, .n_modes = ARRAY_SIZE(isp_j217_front_modes) },
};

static const struct isp_board isp_t8020_boards[] = {
	{ 0x2c, isp_j171a_cams, ARRAY_SIZE(isp_j171a_cams),	/* J171a, iPad 8 */
	  .refclk = { 0x8200001e, 0x8200001e, 0x83000001 },
	  .power_on = isp_j171a_power_on, .n_power_on = ARRAY_SIZE(isp_j171a_power_on),
	  .pad_off = 0x1aa8004,
	  .rails = isp_j171a_rails, .n_rails = ARRAY_SIZE(isp_j171a_rails),
	  .fabric_drain = true },
	{ 0xb4, isp_j217_cams, ARRAY_SIZE(isp_j217_cams),	/* J217, iPad Air 3 */
	  .refclk = { 0x8200001e, 0x8200001e, 0x83000001 },
	  .power_on = isp_j171a_power_on, .n_power_on = ARRAY_SIZE(isp_j171a_power_on),
	  .pad_off = 0x1aa8004,
	  .rails = isp_j171a_rails, .n_rails = ARRAY_SIZE(isp_j171a_rails),
	  .fabric_drain = true },
};

static const struct isp_soc isp_t8020 = {
	.name = "t8020-isp",
	.fw_name = "apple/isp-t8020.bin",
	/*
	 * The image's header (VA 0x4014) gives its main memory as 17 MB: the
	 * firmware's first heap runs from its BSS up to there. With 16 MB here
	 * our IPC memory and the extra heap sat inside that heap's last 1 MB and
	 * the two overwrote each other (firmware 36.500: malloc failed).
	 */
	.fw_size = 0x1100000,
	.ipc_size = 0x20000,
	.lo_end = 0x1a88000,		/* first window: 0..0x1a88000 */
	.hi_start = 0x1a9c000,		/* second window: 0x1a9c000..0x1e8d000 */
	.pmu_gates = isp_t8020_fabric,
	.n_pmu_gates = ARRAY_SIZE(isp_t8020_fabric),
	.pmu_stop = 0xff00ff,
	.doorbell = 0xa00,
	.clocks_on = 0x1a80080,
	.irq = 0x1aa0100,
	.misc = 0x1aa4000,
	.version_reg = 0x1800000,
	.version = 9,
	.cpu = &isp_cpu_a12,
	.cpu_reset = 0x1010310,
	.clock = 0x18000d0,
	.clock_id = 0x1800000,
	.clock_version = 9,
	.args_version = 0x14,		/* iOS v9 writes 0x14 too (08a6ebf4) */
	.boot_cfg = isp_t8020_boot_cfg,
	.n_boot_cfg = ARRAY_SIZE(isp_t8020_boot_cfg),
	.power_on = isp_t8020_power_on,
	.n_power_on = ARRAY_SIZE(isp_t8020_power_on),
	/*
	 * PMGR ISP_REF0..2_CLK_CFG (pmgr + 0x40210, AppleT8020PMGR). iOS's
	 * conf_isp_refN_clk_freq writes source 3 (the 24 MHz crystal, divider
	 * unused) for the rear camera's clock 0; iBoot leaves 0 and 1 on
	 * source 0 (PLL0 / 5), which no sensor answers on, and 2 (infrared,
	 * the one sensor found) on source 3. iOS gives clocks 1 and 2 (the
	 * iPhone XR's front and infrared sensors) source 2 (PLL1 / 5),
	 * divider 30; on the crystal the front camera's LPDP link does not
	 * train and the infrared sensor does not boot.
	 */
	.n_refclk = 3,
	.refclk_cfg = 0x83000001,
	.refclk_override = { [1] = 0x8200001e, [2] = 0x8200001e },
	.dma_bits = 31,
	.base0 = true,
	/*
	 * 0x43c0-byte buffers, 64 section offsets from +0x14; sections 2-4
	 * (AE, AF, AWB) as on the A11: 24999 us at 30 fps, 8172 us at 120,
	 * AE stable, AWB 2500 K
	 */
	.meta_magic = 0xd41,
	.meta_known = true,
	.stop_drain = 0x140081c,
	.model = "T8020",
	.chan_pools = 30,
	.meta_pool = 0,
	.preview_pool = 1,
	.meta_size = 0x43c0,		/* until CH_BUFFER_POOL_CONFIG_GET says */
	.pool_records = 30,
	.buf_entry = BUF_ENTRY_MAX,
	/*
	 * 98 MB at boot; CH_START (rear preset 4) then takes 125 MB
	 * more, sized for the largest preset (4224x3176): five 'YRYP' 4.3 MB,
	 * five 'URYP' 8.6 MB, twelve 3 MB raw buffers and a 22 MB 'CPF' (fails
	 * in 224 MB: ASSERT CImageFlowH11.cpp:5445 icFPCBufferMem != 0).
	 * Preset 8 (12 MP) takes 224 MB: a 448 MB window leaves 64 MB for its
	 * 18 MB frames.
	 */
	.win_pad_mb = 256,
	/*
	 * Restarting the CPU while ISP_SYS stays on times out at GPIO7.
	 * The three DARTs use runtime PM and can now suspend with the ISP.
	 */
	.needs_power_cycle = true,
	.start_gpio7 = true,
	.fw_mem_off = 0x4014,
	/* the rear camera: 120 -> 30.01 fps, the same scene twice as bright */
	.rate_cmds = true,
	.torch_max = 255,
	.torch_no_gpio = true,
	.cams = isp_t8020_cams,
	.n_cams = ARRAY_SIZE(isp_t8020_cams),
	.boards = isp_t8020_boards,
	.n_boards = ARRAY_SIZE(isp_t8020_boards),
};

static const struct of_device_id isp_of_match[] = {
	{ .compatible = "apple,t8020-isp", .data = &isp_t8020 },
	{ .compatible = "apple,t8015-isp", .data = &isp_t8015 },
	{ .compatible = "apple,t8010-isp", .data = &isp_t8010 },
	{ .compatible = "apple,t8011-isp", .data = &isp_t8011 },
	{ .compatible = "apple,s8000-isp", .data = &isp_s8000 },
	{ .compatible = "apple,s8001-isp", .data = &isp_s8001 },
	{ .compatible = "apple,s5l8960x-isp", .data = &isp_s5l8960x },
	{ .compatible = "apple,t7000-isp", .data = &isp_t7000 },
	{ .compatible = "apple,t7001-isp", .data = &isp_t7001 },
	{}
};
MODULE_DEVICE_TABLE(of, isp_of_match);

static struct platform_driver isp_driver = {
	.driver = {
		.name = "t8010-isp",
		.of_match_table = isp_of_match,
		.pm = pm_sleep_ptr(&isp_pm_ops),
	},
	.probe = isp_probe,
	.remove = isp_remove,
	.shutdown = isp_shutdown,
};
module_platform_driver(isp_driver);

MODULE_DESCRIPTION("Apple A7 (S5L8960X), A8 (T7000), A8X (T7001), A9 (S8000), A9X (S8001), A10 (T8010), A11 (T8015) and A12 (T8020) camera ISP");
MODULE_LICENSE("Dual MIT/GPL");
MODULE_IMPORT_NS("DMA_BUF");
