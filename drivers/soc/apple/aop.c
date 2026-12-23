// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple S8000 to T8020 Always-On Processor (AOP)
 *
 * The AOP runs RTKit firmware that the operating system loads: a main image
 * into the AOP's SRAM and an external segment into system memory, with boot
 * arguments filled in. On the S8000 (A9) the AOP sees its SRAM through a window
 * that has to be set up first, and its firmware takes more boot arguments.
 * The A12's AOP is a 64-bit core whose firmware is a single Mach-O image,
 * which the driver lays out in the SRAM the way iBoot does on iOS. The A12X
 * and A12Z firmware runs its external text and data from DRAM instead,
 * through the AOP's DART.
 * Its services talk AFK/EPIC over shared ring buffers on the RTKit
 * application endpoints, as on later SoCs (see the Asahi Linux AOP
 * driver). Each service with a device tree child node of the same name gets a
 * child platform device; its driver receives the service's reports through
 * apple_aop_listen() and sends requests with apple_aop_call().
 *
 * The firmware cannot be restarted once stopped, so the AOP starts once per
 * boot and the driver cannot be unbound or unloaded after that.
 */

#include <linux/clk.h>
#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/io-64-nonatomic-lo-hi.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/random.h>
#include <linux/regulator/consumer.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/apple/aop.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/string_helpers.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#ifdef CONFIG_ARM_ARCH_TIMER
#include <asm/arch_timer.h>
#endif

#define APPLE_AOP_CPU_CONTROL		0x44
#define APPLE_AOP_CPU_CONTROL_RUN	BIT(4)
/* Coprocessor-side interrupt mask, set up like the mailbox's (as for SmartIO) */
#define APPLE_AOP_IRQ_MASK_SET		0xc00
#define APPLE_AOP_IRQ_MASK_CLEAR	0xc04
#define APPLE_AOP_IRQ_MASK_ALL		0x1111
#define APPLE_AOP_IRQ_INBOX		BIT(0)
#define APPLE_AOP_IRQ_OUTBOX		BIT(12)
/* S8000: the window through which the AOP sees its SRAM */
#define APPLE_AOP_REMAP_PA_LO		0x08
#define APPLE_AOP_REMAP_PA_HI		0x10
#define APPLE_AOP_REMAP_IOVA_LO		0x18
#define APPLE_AOP_REMAP_IOVA_HI		0x20
#define APPLE_AOP_REMAP_SIZE		0x28
#define APPLE_AOP_REMAP_RESERVED	0x30
#define APPLE_AOP_REMAP_ENABLE		0x38

#define APPLE_AOP_CONTROL_AUTO_BOOT	0x0

/*
 * Main image: an RTKit header ("uuid", then its version) that gives the
 * offset and size of the boot argument key/value block. Version 5 (iPadOS 16)
 * has two more words before them than version 4 (iOS 15). The 32-bit
 * firmware has it at 0x20, the A12's 64-bit firmware at 0x204, after its
 * reset vector page.
 */
#define APPLE_AOP_IMAGE_MAGIC_UUID	0x64697575	/* "uuid" */
#define APPLE_AOP_IMAGE_VERSION		0x04
#define APPLE_AOP_IMAGE_BOOTARGS_V4	0x20
#define APPLE_AOP_IMAGE_BOOTARGS_V5	0x28
#define APPLE_AOP_IMAGE_HEADER_SIZE	0x30

/* T8020: the 64-bit firmware is a Mach-O whose segments iBoot lays out */
#define MACHO_MAGIC_64			0xfeedfacf
#define MACHO_CPU_TYPE_ARM64		0x0100000c
#define MACHO_HEADER_SIZE		0x20
#define MACHO_LC_SEGMENT_64		0x19
#define MACHO_LC_UNIXTHREAD		0x05
#define MACHO_SEGMENT_SIZE		0x48
#define MACHO_ARM64_THREAD_PC		(0x10 + 32 * 8)

/* T8020: a power state of the AOP's own domains: target in 3:0, actual in 7:4 */
#define APPLE_AOP_PS_TARGET		GENMASK(3, 0)
#define APPLE_AOP_PS_ACTUAL		GENMASK(7, 4)
#define APPLE_AOP_PS_ON			0xf
#define APPLE_AOP_PS_TIMEOUT_US		10000

/*
 * T8020: the event register of the AOP's own interrupt controller (KIC); reading it
 * takes the next pending event off its queue.
 */
#define APPLE_AOP_KIC_EVENT		0x81c
#define APPLE_AOP_KIC_MAX_EVENTS	1024

/* T8020: the reset vector base, as for the PMP (iOS's ASCWrapV2) */
#define APPLE_AOP_RVBAR			0x0
#define APPLE_AOP_RVBAR_ENABLE		BIT(0)

#define APPLE_AOP_FOURCC(a, b, c, d)                                     \
	(((u32)(a) << 24) | ((u32)(b) << 16) | ((u32)(c) << 8) | (u32)(d))
#define APPLE_AOP_BOOTARG_PRNG		APPLE_AOP_FOURCC('P', 'R', 'N', 'G')
#define APPLE_AOP_BOOTARG_ECID		APPLE_AOP_FOURCC('E', 'C', 'I', 'D')
#define APPLE_AOP_BOOTARG_NONC		APPLE_AOP_FOURCC('N', 'O', 'N', 'C')
#define APPLE_AOP_BOOTARG_EC0P		APPLE_AOP_FOURCC('E', 'C', '0', 'p')
#define APPLE_AOP_BOOTARG_ED0P		APPLE_AOP_FOURCC('E', 'D', '0', 'p')
#define APPLE_AOP_BOOTARG_PXEN		APPLE_AOP_FOURCC('p', 'x', 'e', 'n')
#define APPLE_AOP_BOOTARG_AOPT		APPLE_AOP_FOURCC('A', 'O', 'P', 't')
#define APPLE_AOP_BOOTARG_NCAL		APPLE_AOP_FOURCC('n', 'C', 'a', 'l')
#define APPLE_AOP_BOOTARG_WRAD		APPLE_AOP_FOURCC('W', 'r', 'A', 'd')
#define APPLE_AOP_BOOTARG_SOC		APPLE_AOP_FOURCC('S', 'O', 'C', '_')
#define APPLE_AOP_BOOTARG_SOCR		APPLE_AOP_FOURCC('S', 'O', 'C', 'R')
#define APPLE_AOP_BOOTARG_STKG		APPLE_AOP_FOURCC('S', 'T', 'K', 'G')
#define APPLE_AOP_BOOTARG_V8FQ		APPLE_AOP_FOURCC('v', '8', 'F', 'q')
#define APPLE_AOP_BOOTARG_BBON		APPLE_AOP_FOURCC('b', 'b', 'O', 'n')
#define APPLE_AOP_BOOTARG_PARC		APPLE_AOP_FOURCC('p', 'A', 'R', 'C')
#define APPLE_AOP_BOOTARG_ALIG		APPLE_AOP_FOURCC('a', 'l', 'i', 'g')
#define APPLE_AOP_BOOTARG_CPAD		APPLE_AOP_FOURCC('C', 'p', 'A', 'd')

/* ASCWrapV2: the reset vector base, in the coprocessor's own register block */
#define APPLE_AOP_ASCV2_RVBAR_OFFSET	0x50000
#define APPLE_AOP_MAX_BOOTARGS		20

/*
 * T8027: the firmware's static map puts __ETEXT and __EDATA at physical
 * address 0 and takes their real addresses from EC0p and ED0p. They run from
 * DRAM through dart-aop (16 KiB pages), at these IOVAs. The registers the
 * firmware lists in __MISC ({u64 address, u64 size} pairs) it reaches through
 * the same DART with the address cut to 32 bits, so each is mapped 1:1 at
 * that IOVA. All of it lies below 1 GiB, which the device tree keeps out of
 * the DMA allocator's way (iommu-addresses).
 */
#define APPLE_AOP_ETEXT_IOVA		0x0
#define APPLE_AOP_EDATA_IOVA		0x20000
#define APPLE_AOP_IOVA_PAGE		SZ_16K
#define APPLE_AOP_IOVA_LIMIT		SZ_1G

#define APPLE_AOP_HALT_TIMEOUT_US	10000
#define APPLE_AOP_EP_ACK_TIMEOUT_MS	500

/* The AP's power state as RTKit's management endpoint carries it */
#define APPLE_AOP_AP_POWER_ON		0x20
#define APPLE_AOP_AP_POWER_IDLE		0x201
#define APPLE_AOP_HELLO_DELAY_MS	20

#define AFK_ENDPOINT_START		0x20
#define AFK_ENDPOINT_COUNT		0xe0

#define AFK_MSG_OPCODE			GENMASK_ULL(55, 48)
#define AFK_MSG_BUF_SIZE		GENMASK_ULL(31, 16)
#define AFK_MSG_RING_OFFSET		GENMASK_ULL(47, 32)
#define AFK_MSG_RING_SIZE		GENMASK_ULL(31, 16)
#define AFK_MSG_ADDR			GENMASK_ULL(47, 0)
#define AFK_MSG_WPTR			GENMASK_ULL(31, 0)

#define AFK_OPC_INIT			0x80
#define AFK_OPC_RECV			0x85
#define AFK_OPC_START_ACK		0x86
#define AFK_OPC_STOP_ACK		0x87
#define AFK_OPC_GET_BUF			0x89
#define AFK_OPC_INIT_TX			0x8a
#define AFK_OPC_INIT_RX			0x8b
#define AFK_OPC_INIT_UNK		0x8c
#define AFK_OPC_INIT_ACK		0xa0
#define AFK_OPC_GET_BUF_ACK		0xa1
#define AFK_OPC_SEND			0xa2
#define AFK_OPC_START			0xa3
#define AFK_OPC_STOP			0xa4
#define AFK_OPC_SHUTDOWN_ACK		0xc1

#define AFK_BLOCK_STEP			0x40
#define AFK_MAX_BUFFER			SZ_1M

#define AFK_QE_MAGIC_IOP		0x20504f49 /* " POI" */
#define AFK_QE_MAGIC_AOP		0x20504f41 /* " POA" */

#define EPIC_TYPE_NOTIFY		0
#define EPIC_CATEGORY_REPORT		0x00
#define EPIC_CATEGORY_NOTIFY		0x10
#define EPIC_CATEGORY_REPLY		0x20
/*
 * A reply's subtype is its request's with bit 7 set: 0x84 for set-property
 * (4), 0x8a for get-property (0xa), 0xa4 for a service's command 0x24.
 */
#define EPIC_SUBTYPE_REPLY		0x80
#define EPIC_SUBTYPE_STD_SERVICE	0xc0
#define EPIC_SUBTYPE_REPORT_FIRST	0xc1	/* service reports: samples, fake HID */
#define EPIC_SUBTYPE_REPORT_LAST	0xcf

#define APPLE_AOP_MAX_CALLS		8
/* iOS's AppleSPU waits 10 s for a service's reply */
#define APPLE_AOP_CALL_TIMEOUT		msecs_to_jiffies(10000)

/* Service properties */
#define APPLE_AOP_PROPERTY_MAX		128
#define APPLE_AOP_PROP_REPORT_INTERVAL	0x00
#define APPLE_AOP_PROP_BATCH_INTERVAL	0x16
#define APPLE_AOP_PROP_CALIBRATION	0x3d
#define APPLE_AOP_PROP_RAW_INTERVAL	0x5c
#define APPLE_AOP_CALIBRATION_PARTIAL	1
#define APPLE_AOP_CALIBRATION_COMPLETE	2

#define APPLE_AOP_STREAM_WAIT_MIN_MS	500U
#define APPLE_AOP_STREAM_IDLE_MIN_MS	2000U

struct afk_qe_header {
	__le32 magic;
	__le32 size;
	__le32 channel;
	__le32 type;
} __packed;

struct epic_header {
	u8 version;
	__le16 seq;
	u8 pad0;
	__le32 unk0;
	__le64 timestamp;
	/* sub-header */
	__le32 length;
	u8 sub_version;
	u8 category;
	__le16 subtype;
	__le16 tag;
	__le16 unk1;
	__le64 pad1;
	__le32 inline_len;
} __packed;

struct epic_service_announce {
	char name[20];
	__le32 unk0;
	__le32 retcode;
	__le32 unk1;
	__le32 channel;
	__le32 unk2;
	__le32 unk3;
} __packed;

struct afk_ring {
	size_t offset;
	size_t block;
	size_t size;
	bool valid;
};

struct apple_aop_call {
	struct completion done;
	u16 subtype;
	u32 retcode;
	void *reply;
	size_t reply_len;
};

struct apple_aop_ep {
	struct apple_aop *aop;
	u8 index;

	void *buf;
	dma_addr_t buf_dma;
	size_t buf_size;
	struct afk_ring tx, rx;
	void *rx_msg;

	struct mutex lock; /* tx ring, seq and calls */
	u16 seq;
	struct apple_aop_call *calls[APPLE_AOP_MAX_CALLS];

	/* System sleep: the firmware's answer to a stop or start */
	struct completion ack;
	bool stopped;
};

struct apple_aop_listener {
	struct list_head list;
	u8 endpoint;
	u32 channel;
	apple_aop_report_fn report;
	void *cookie;
};

struct apple_aop_child {
	struct list_head list;
	struct platform_device *pdev;
};

struct apple_aop_register_work {
	struct work_struct work;
	struct apple_aop *aop;
	struct apple_aop_service service;
};

struct apple_aop_hw {
	/* Set up the AOP's window onto its SRAM before starting it */
	bool sram_window;
	/* Write the SRAM 32 bits at a time, as Apple's loader does */
	bool sram_32bit;
	/* A fresh NONC boot argument */
	bool nonce;
	/* AOPt, SOC_, SOCR, WrAd, STKG and nCal boot arguments */
	bool soc_bootargs;
	/* Only the AOPt boot argument, from "apple,aop-target" */
	bool target_bootarg;
	/* A 64-bit Mach-O image, without an external segment */
	bool macho;
	/* Its __ETEXT and __EDATA run from DRAM; its __MISC registers are mapped */
	bool dram_segments;
	/* The "control" registers hold the reset vector base, not a boot flag */
	bool rvbar;
	/* SOC_ and SOCR boot arguments, which select the chip's tunables */
	bool chip_bootargs;
	/* v8Fq: the timebase frequency, which the firmware's timer needs */
	bool timebase_bootarg;
	/* alig, bbOn, pARC: from the AOP nub, as iBoot passes them */
	bool board_bootargs;
	/* Only the bbOn boot argument, from "apple,has-baseband" */
	bool baseband_bootarg;
	/* CpAd, WrAd and nCal, as iBoot passes them to an ASCWrapV2 coprocessor */
	bool ascv2_bootargs;
	/* Offset of the image header's "uuid" magic */
	u32 header;
	/* Seconds to wait for the firmware's hello */
	int boot_wait_s;
	/* System sleep: stop the endpoints and tell the firmware the AP is idle */
	bool ap_sleep;
};

struct apple_aop {
	struct device *dev;
	const struct apple_aop_hw *hw;
	void __iomem *akf;
	void __iomem *control;
	void __iomem *ps;
	void __iomem *sram;
	resource_size_t akf_base;
	resource_size_t control_base;
	resource_size_t sram_base;
	resource_size_t sram_size;
	u32 target, chip_id, chip_revision;
	struct apple_rtkit *rtk;

	void *ext;
	dma_addr_t ext_dma;
	size_t ext_size;

	/* T8027: DRAM copies of __ETEXT and __EDATA, mapped by hand */
	struct iommu_domain *domain;
	struct page *seg_pages[2];
	size_t seg_size[2];

	struct apple_aop_ep *eps;

	struct mutex listeners_lock; /* listeners */
	struct list_head listeners;

	struct mutex children_lock; /* children, removing */
	struct list_head children;
	bool removing;

	bool ap_idle;
};

static bool apple_aop_is_started(struct apple_aop *aop)
{
	if (readl(aop->akf + APPLE_AOP_CPU_CONTROL) & APPLE_AOP_CPU_CONTROL_RUN)
		return true;
	return !aop->hw->rvbar && readl(aop->control + APPLE_AOP_CONTROL_AUTO_BOOT);
}

/*
 * T8020: the firmware's chip tunables, applied first thing, write into AOP
 * blocks whose power state the boot loader leaves on; in a boot without
 * iBoot it is still clock gated and the accesses hang. Turn it on as iBoot
 * does; the firmware hands it to automatic power management later itself.
 */
/*
 * T8020: the AOP's interrupt controller sits in the always-on domain and holds events
 * from before the firmware runs (type 4, which the firmware has no handler for and never
 * acknowledges: it would take the interrupt over and over). On iOS its queue is empty
 * when the firmware starts. Take everything off it first.
 */
static void apple_aop_kic_drain(struct apple_aop *aop)
{
	unsigned int i;
	u32 event;

	for (i = 0; i < APPLE_AOP_KIC_MAX_EVENTS; i++) {
		event = readl(aop->akf + APPLE_AOP_KIC_EVENT);
		if (!event)
			break;
		dev_dbg(aop->dev, "dropped pending event %#x\n", event);
	}
	if (i)
		dev_info(aop->dev, "dropped %u pending interrupt events\n", i);
}

static int apple_aop_power_on(struct apple_aop *aop)
{
	u32 val;
	int ret;

	if (!aop->ps)
		return 0;

	val = readl(aop->ps);
	writel((val & ~APPLE_AOP_PS_TARGET) | APPLE_AOP_PS_ON, aop->ps);
	ret = readl_poll_timeout(aop->ps, val,
				 FIELD_GET(APPLE_AOP_PS_ACTUAL, val) == APPLE_AOP_PS_ON,
				 10, APPLE_AOP_PS_TIMEOUT_US);
	if (ret)
		dev_err(aop->dev, "power state stuck at %#x\n", val);
	return ret;
}

static bool apple_aop_halt(struct apple_aop *aop)
{
	u32 val;

	if (!aop->hw->rvbar)
		writel(0, aop->control + APPLE_AOP_CONTROL_AUTO_BOOT);
	writel(readl(aop->akf + APPLE_AOP_CPU_CONTROL) & ~APPLE_AOP_CPU_CONTROL_RUN,
	       aop->akf + APPLE_AOP_CPU_CONTROL);

	return !readl_poll_timeout(aop->akf + APPLE_AOP_CPU_CONTROL, val,
				   !(val & APPLE_AOP_CPU_CONTROL_RUN), 10,
				   APPLE_AOP_HALT_TIMEOUT_US);
}

/* Firmware loading */

struct apple_aop_bootarg {
	u32 key;
	const void *value;
	u32 size;
	bool found;
};

static void apple_aop_add_bootarg(struct apple_aop_bootarg *args, unsigned int *count,
				  u32 key, const void *value, u32 size)
{
	if (WARN_ON(*count >= APPLE_AOP_MAX_BOOTARGS))
		return;
	args[(*count)++] = (struct apple_aop_bootarg){ .key = key, .value = value, .size = size };
}

static int apple_aop_patch_bootargs(struct apple_aop *aop, u8 *image, size_t size,
				    struct apple_aop_bootarg *args, unsigned int count)
{
	size_t offset, end, pos, location, header = aop->hw->header;
	unsigned int i;

	if (size < header + APPLE_AOP_IMAGE_HEADER_SIZE)
		return -EINVAL;

	if (get_unaligned_le32(image + header) == APPLE_AOP_IMAGE_MAGIC_UUID &&
	    get_unaligned_le32(image + header + APPLE_AOP_IMAGE_VERSION) == 4)
		location = header + APPLE_AOP_IMAGE_BOOTARGS_V4;
	else
		location = header + APPLE_AOP_IMAGE_BOOTARGS_V5;

	offset = get_unaligned_le32(image + location);
	end = get_unaligned_le32(image + location + 4);
	if (offset >= size || end > size - offset)
		return -EINVAL;
	end += offset;

	for (pos = offset; pos + 8 <= end;) {
		u32 key = get_unaligned_le32(image + pos);
		u32 len = get_unaligned_le32(image + pos + 4);

		pos += 8;
		if (len > end - pos)
			return -EINVAL;

		for (i = 0; i < count; i++) {
			if (args[i].key != key)
				continue;
			if (args[i].size != len || args[i].found)
				return -EINVAL;
			memcpy(image + pos, args[i].value, len);
			args[i].found = true;
		}
		pos += len;
	}

	for (i = 0; i < count; i++)
		if (!args[i].found)
			return -ENOENT;
	return 0;
}

/* Copy the main image into the SRAM and clear the rest of it. */
static void apple_aop_write_sram(struct apple_aop *aop, const u8 *image, size_t size)
{
	size_t offset;

	if (!aop->hw->sram_32bit) {
		memcpy_toio(aop->sram, image, size);
		memset_io(aop->sram + size, 0, aop->sram_size - size);
		return;
	}

	/* The image size is a multiple of 4, checked by the caller. */
	__iowrite32_copy(aop->sram, image, size / 4);
	for (offset = size; offset + 4 <= aop->sram_size; offset += 4)
		writel_relaxed(0, aop->sram + offset);
	for (; offset < aop->sram_size; offset++)
		writeb_relaxed(0, aop->sram + offset);
}

/* S8000: point the AOP's window at its SRAM; the firmware runs from there. */
static void apple_aop_map_sram(struct apple_aop *aop)
{
	writel(0, aop->akf + APPLE_AOP_REMAP_IOVA_LO);
	writel(0, aop->akf + APPLE_AOP_REMAP_IOVA_HI);
	writel(aop->sram_size & ~0xfffULL, aop->akf + APPLE_AOP_REMAP_SIZE);
	writel(0, aop->akf + APPLE_AOP_REMAP_RESERVED);
	writel(lower_32_bits(aop->sram_base), aop->akf + APPLE_AOP_REMAP_PA_LO);
	writel(upper_32_bits(aop->sram_base), aop->akf + APPLE_AOP_REMAP_PA_HI);
	writel(1, aop->akf + APPLE_AOP_REMAP_ENABLE);
}

/*
 * T8020: lay out the Mach-O's segments in the SRAM, as iBoot does. The
 * segment that holds the entry point starts at the SRAM's base; segments
 * that are not in the SRAM's range (log strings) are not loaded. The
 * firmware maps its external text (__ETEXT) at the physical address its
 * EC0p boot argument gives, so the offset that segment lands at is returned.
 */
static int apple_aop_macho_cmd(const u8 *data, size_t end, size_t *pos, u32 *cmd)
{
	u32 cmdsize;

	if (*pos + 8 > end)
		return -EINVAL;
	*cmd = get_unaligned_le32(data + *pos);
	cmdsize = get_unaligned_le32(data + *pos + 4);
	if (cmdsize < 8 || cmdsize > end - *pos)
		return -EINVAL;
	return cmdsize;
}

static u8 *apple_aop_macho_image(struct apple_aop *aop, const u8 *data, size_t size,
				 size_t *image_size, u64 *ext_addr)
{
	u64 entry = U64_MAX, base = U64_MAX, top = 0;
	size_t pos, end;
	u32 i, ncmds, cmd;
	int cmdsize;
	u8 *image;
	int pass;

	if (size < MACHO_HEADER_SIZE || get_unaligned_le32(data) != MACHO_MAGIC_64 ||
	    get_unaligned_le32(data + 4) != MACHO_CPU_TYPE_ARM64)
		return ERR_PTR(-EINVAL);
	ncmds = get_unaligned_le32(data + 0x10);
	end = get_unaligned_le32(data + 0x14);
	if (end > size - MACHO_HEADER_SIZE)
		return ERR_PTR(-EINVAL);
	end += MACHO_HEADER_SIZE;

	image = kvzalloc(aop->sram_size, GFP_KERNEL);
	if (!image)
		return ERR_PTR(-ENOMEM);
	*ext_addr = U64_MAX;

	/* The entry point, its segment, then that segment and those after it */
	for (pass = 0; pass < 3; pass++) {
		pos = MACHO_HEADER_SIZE;
		for (i = 0; i < ncmds; i++, pos += cmdsize) {
			u64 vmaddr, vmsize, fileoff, filesize;
			const u8 *seg = data + pos + 0x18;
			bool is_etext;

			cmdsize = apple_aop_macho_cmd(data, end, &pos, &cmd);
			if (cmdsize < 0)
				goto err;

			if (pass == 0 && cmd == MACHO_LC_UNIXTHREAD &&
			    cmdsize >= MACHO_ARM64_THREAD_PC + 8)
				entry = get_unaligned_le64(data + pos + MACHO_ARM64_THREAD_PC);
			if (pass == 0 || cmd != MACHO_LC_SEGMENT_64)
				continue;
			if (cmdsize < MACHO_SEGMENT_SIZE)
				goto err;

			vmaddr = get_unaligned_le64(seg);
			vmsize = get_unaligned_le64(seg + 8);
			fileoff = get_unaligned_le64(seg + 16);
			filesize = get_unaligned_le64(seg + 24);

			if (pass == 1) {
				if (entry >= vmaddr && entry - vmaddr < vmsize)
					base = vmaddr;
				continue;
			}

			if (!filesize || vmaddr < base)
				continue;
			if (aop->hw->dram_segments &&
			    (!strncmp((const char *)data + pos + 8, "__ETEXT", 16) ||
			     !strncmp((const char *)data + pos + 8, "__EDATA", 16)))
				continue;
			is_etext = !strncmp((const char *)data + pos + 8, "__ETEXT", 16);
			if (vmaddr - base >= aop->sram_size)
				continue;
			if (filesize > aop->sram_size - (vmaddr - base))
				goto err;
			if (fileoff > size || filesize > size - fileoff)
				goto err;
			memcpy(image + (vmaddr - base), data + fileoff, filesize);
			top = max(top, vmaddr - base + filesize);
			if (is_etext)
				*ext_addr = aop->sram_base + (vmaddr - base);
		}
		if (pass == 1 && base == U64_MAX)
			goto err;
	}

	if (!top)
		goto err;
	*image_size = min_t(size_t, ALIGN(top, 4), aop->sram_size);
	return image;

err:
	kvfree(image);
	return ERR_PTR(-EINVAL);
}

/* T8027: find a Mach-O segment by name; its file contents, or NULL */
static const u8 *apple_aop_macho_segment(const u8 *data, size_t size, const char *name,
					 u64 *filesize)
{
	size_t pos = MACHO_HEADER_SIZE, end;
	u32 i, ncmds, cmd;
	int cmdsize;

	ncmds = get_unaligned_le32(data + 0x10);
	end = MACHO_HEADER_SIZE + get_unaligned_le32(data + 0x14);
	for (i = 0; i < ncmds; i++, pos += cmdsize) {
		const u8 *seg = data + pos + 0x18;
		u64 fileoff;

		cmdsize = apple_aop_macho_cmd(data, end, &pos, &cmd);
		if (cmdsize < 0)
			return NULL;
		if (cmd != MACHO_LC_SEGMENT_64 || cmdsize < MACHO_SEGMENT_SIZE ||
		    strncmp((const char *)data + pos + 8, name, 16))
			continue;

		fileoff = get_unaligned_le64(seg + 16);
		*filesize = get_unaligned_le64(seg + 24);
		if (fileoff > size || *filesize > size - fileoff)
			return NULL;
		return data + fileoff;
	}
	return NULL;
}

/* T8027: copy a segment into fresh pages and map them at @iova for the AOP */
static int apple_aop_map_segment(struct apple_aop *aop, unsigned int index, u64 iova,
				 const u8 *src, size_t len, const char *name)
{
	size_t size = ALIGN(len, APPLE_AOP_IOVA_PAGE);
	struct page *pages;
	dma_addr_t dma;
	int ret;

	if (iommu_iova_to_phys(aop->domain, iova) ||
	    iommu_iova_to_phys(aop->domain, iova + size - 1)) {
		dev_err(aop->dev, "%s: IOVA %#llx in use\n", name, iova);
		return -EBUSY;
	}

	pages = alloc_pages(GFP_KERNEL | __GFP_ZERO, get_order(size));
	if (!pages)
		return -ENOMEM;
	memcpy(page_address(pages), src, len);

	/* Clean the copy to the point of coherency */
	dma = dma_map_page(aop->dev, pages, 0, size, DMA_TO_DEVICE);
	if (dma_mapping_error(aop->dev, dma)) {
		__free_pages(pages, get_order(size));
		return -ENOMEM;
	}
	dma_unmap_page(aop->dev, dma, size, DMA_TO_DEVICE);

	ret = iommu_map(aop->domain, iova, page_to_phys(pages), size,
			IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
	if (ret) {
		__free_pages(pages, get_order(size));
		dev_err(aop->dev, "%s: mapping at %#llx failed: %d\n", name, iova, ret);
		return ret;
	}
	aop->seg_pages[index] = pages;
	aop->seg_size[index] = size;
	return 0;
}

static int apple_aop_map_registers(struct apple_aop *aop, const u8 *misc, u64 len)
{
	for (; len >= 16 && get_unaligned_le64(misc); misc += 16, len -= 16) {
		u64 start = get_unaligned_le64(misc), size = get_unaligned_le64(misc + 8);
		u64 addr;
		int ret;

		/* Page by page: ranges may share pages with earlier ones */
		for (addr = ALIGN_DOWN(start, APPLE_AOP_IOVA_PAGE); addr < start + size;
		     addr += APPLE_AOP_IOVA_PAGE) {
			u32 iova = lower_32_bits(addr);
			phys_addr_t old = iommu_iova_to_phys(aop->domain, iova);

			if (old == addr)
				continue;
			if (old || iova >= APPLE_AOP_IOVA_LIMIT ||
			    iova < APPLE_AOP_EDATA_IOVA + APPLE_AOP_IOVA_PAGE) {
				dev_err(aop->dev, "register %#llx: IOVA %#x in use or not reserved\n",
					addr, iova);
				return -EBUSY;
			}
			ret = iommu_map(aop->domain, iova, addr, APPLE_AOP_IOVA_PAGE,
					IOMMU_READ | IOMMU_WRITE | IOMMU_MMIO, GFP_KERNEL);
			if (ret)
				return ret;
		}
	}
	return 0;
}

/* T8027: undo the hand-made mappings, before the AOP has run */
static void apple_aop_unmap_dram(struct apple_aop *aop)
{
	unsigned long iova;
	int i;

	if (!aop->domain)
		return;
	for (iova = 0; iova < APPLE_AOP_IOVA_LIMIT; iova += APPLE_AOP_IOVA_PAGE)
		if (iommu_iova_to_phys(aop->domain, iova))
			iommu_unmap(aop->domain, iova, APPLE_AOP_IOVA_PAGE);
	for (i = 0; i < ARRAY_SIZE(aop->seg_pages); i++) {
		if (aop->seg_pages[i])
			__free_pages(aop->seg_pages[i], get_order(aop->seg_size[i]));
		aop->seg_pages[i] = NULL;
	}
}

/* The IOVAs below 1 GiB must be kept from the DMA allocator */
static bool apple_aop_iova_reserved(struct device *dev)
{
	struct iommu_resv_region *region;
	bool reserved = false;
	LIST_HEAD(regions);

	iommu_get_resv_regions(dev, &regions);
	list_for_each_entry(region, &regions, list)
		if (region->start == 0 && region->length >= APPLE_AOP_IOVA_LIMIT)
			reserved = true;
	iommu_put_resv_regions(dev, &regions);
	return reserved;
}

static int apple_aop_map_dram(struct apple_aop *aop, const u8 *data, size_t size)
{
	const u8 *seg;
	u64 len;
	int ret;

	aop->domain = iommu_get_domain_for_dev(aop->dev);
	if (!aop->domain || !(aop->domain->type & __IOMMU_DOMAIN_PAGING)) {
		aop->domain = NULL;
		dev_err(aop->dev, "no translating dart-aop domain\n");
		return -ENODEV;
	}
	if (!apple_aop_iova_reserved(aop->dev)) {
		aop->domain = NULL;
		dev_err(aop->dev, "IOVAs below 1 GiB not reserved (iommu-addresses)\n");
		return -EINVAL;
	}

	seg = apple_aop_macho_segment(data, size, "__ETEXT", &len);
	if (!seg || !len || len > APPLE_AOP_EDATA_IOVA - APPLE_AOP_ETEXT_IOVA) {
		dev_err(aop->dev, "no usable external text\n");
		return -EINVAL;
	}
	ret = apple_aop_map_segment(aop, 0, APPLE_AOP_ETEXT_IOVA, seg, len, "__ETEXT");
	if (ret)
		goto err;

	seg = apple_aop_macho_segment(data, size, "__EDATA", &len);
	if (seg && len) {
		ret = apple_aop_map_segment(aop, 1, APPLE_AOP_EDATA_IOVA, seg, len,
					    "__EDATA");
		if (ret)
			goto err;
	}

	seg = apple_aop_macho_segment(data, size, "__MISC", &len);
	if (seg) {
		ret = apple_aop_map_registers(aop, seg, len);
		if (ret)
			goto err;
	}
	return 0;

err:
	apple_aop_unmap_dram(aop);
	return ret;
}

static int apple_aop_load(struct apple_aop *aop, u64 ecid)
{
	struct apple_aop_bootarg args[APPLE_AOP_MAX_BOOTARGS];
	const struct firmware *main_fw, *ext_fw = NULL;
	const char *main_name, *ext_name;
	struct device_node *np = aop->dev->of_node;
	u8 prng[32], nonce[8], guard[4], ncal = 0;
	__le64 ecid_le = cpu_to_le64(ecid), ext_le, wrapper_le, coproc_le, edata_le;
	__le32 target_le = 0, chip_le, revision_le, timebase_le, align_le, baseband_le;
	__le32 doppler_le;
	u8 arc;
	unsigned int count = 0;
	bool has_target = aop->hw->target_bootarg &&
			  of_property_present(np, "apple,aop-target");
	size_t size;
	u64 etext;
	u32 target;
	u8 *image;
	int ret;

	if (has_target) {
		ret = of_property_read_u32(np, "apple,aop-target", &target);
		if (ret)
			return dev_err_probe(aop->dev, ret, "invalid AOP target\n");
		target_le = cpu_to_le32(target);
	}

	ret = of_property_read_string_index(np, "firmware-name", 0, &main_name);
	if (!ret && !aop->hw->macho)
		ret = of_property_read_string_index(np, "firmware-name", 1, &ext_name);
	if (ret)
		return dev_err_probe(aop->dev, ret, "no firmware-name\n");

	ret = request_firmware(&main_fw, main_name, aop->dev);
	if (ret)
		return ret;

	if (aop->hw->macho) {
		image = apple_aop_macho_image(aop, main_fw->data, main_fw->size, &size,
					      &etext);
		if (IS_ERR(image)) {
			dev_err(aop->dev, "invalid firmware image %s\n", main_name);
			ret = PTR_ERR(image);
			goto out_main;
		}
		if (aop->hw->dram_segments) {
			ret = apple_aop_map_dram(aop, main_fw->data, main_fw->size);
			if (ret) {
				kvfree(image);
				goto out_main;
			}
			ext_le = cpu_to_le64(APPLE_AOP_ETEXT_IOVA);
		} else if (etext == U64_MAX) {
			dev_err(aop->dev, "no external text in %s\n", main_name);
			kvfree(image);
			ret = -EINVAL;
			goto out_main;
		} else {
			ext_le = cpu_to_le64(etext);
		}
	} else {
		ret = request_firmware(&ext_fw, ext_name, aop->dev);
		if (ret)
			goto out_main;

		size = main_fw->size;
		if (size > aop->sram_size || size % 4 || !ext_fw->size) {
			dev_err(aop->dev, "invalid firmware sizes %zu/%zu\n",
				size, ext_fw->size);
			ret = -EINVAL;
			goto out_ext;
		}

		aop->ext_size = ext_fw->size;
		aop->ext = dma_alloc_coherent(aop->dev, aop->ext_size, &aop->ext_dma,
					      GFP_KERNEL);
		if (!aop->ext) {
			ret = -ENOMEM;
			goto out_ext;
		}
		memcpy(aop->ext, ext_fw->data, ext_fw->size);
		ext_le = cpu_to_le64(aop->ext_dma);

		image = kvmemdup(main_fw->data, size, GFP_KERNEL);
		if (!image) {
			ret = -ENOMEM;
			goto out_ext;
		}
	}

	get_random_bytes(prng, sizeof(prng));
	apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_PRNG, prng, sizeof(prng));
	apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_ECID, &ecid_le, sizeof(ecid_le));
	apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_EC0P, &ext_le, sizeof(ext_le));
	if (aop->hw->dram_segments) {
		/* Without ED0p the firmware would place __EDATA on top of __ETEXT */
		edata_le = cpu_to_le64(APPLE_AOP_EDATA_IOVA);
		apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_ED0P,
				      &edata_le, sizeof(edata_le));
	}
	if (of_property_read_bool(np, "apple,enable-doppler")) {
		/* The AOP nub's enable-doppler, as iBoot passes it */
		doppler_le = cpu_to_le32(1);
		apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_PXEN,
				      &doppler_le, sizeof(doppler_le));
	}
	if (aop->hw->nonce) {
		get_random_bytes(nonce, sizeof(nonce));
		apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_NONC, nonce, sizeof(nonce));
	}
	if (aop->hw->soc_bootargs || aop->hw->chip_bootargs) {
		chip_le = cpu_to_le32(aop->chip_id);
		revision_le = cpu_to_le32(aop->chip_revision);
		apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_SOC,
				      &chip_le, sizeof(chip_le));
		apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_SOCR,
				      &revision_le, sizeof(revision_le));
	}
	if (aop->hw->timebase_bootarg) {
		u32 timebase = 0;

#ifdef CONFIG_ARM_ARCH_TIMER
		/* The AOP runs off the SoC's timebase, as the CPUs do */
		timebase = arch_timer_get_cntfrq();
#endif
		if (!timebase) {
			dev_err(aop->dev, "no timebase frequency\n");
			ret = -EINVAL;
			goto out_image;
		}
		timebase_le = cpu_to_le32(timebase);
		apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_V8FQ,
				      &timebase_le, sizeof(timebase_le));
	}
	if (aop->hw->board_bootargs) {
		/* As iBoot fills them in, from the AOP nub's properties in the ADT */
		u32 align = 0;

		of_property_read_u32(np, "apple,aop-memory-alignment", &align);
		align_le = cpu_to_le32(align);
		baseband_le = cpu_to_le32(of_property_read_bool(np, "apple,has-baseband"));
		arc = of_property_read_bool(np, "apple,pmu-arc-reset");
		apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_ALIG,
				      &align_le, sizeof(align_le));
		apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_BBON,
				      &baseband_le, sizeof(baseband_le));
		apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_PARC, &arc, sizeof(arc));
	}
	if (aop->hw->baseband_bootarg) {
		baseband_le = cpu_to_le32(of_property_read_bool(np, "apple,has-baseband"));
		apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_BBON,
				      &baseband_le, sizeof(baseband_le));
	}
	if (aop->hw->ascv2_bootargs) {
		coproc_le = cpu_to_le64(aop->control_base - APPLE_AOP_ASCV2_RVBAR_OFFSET);
		wrapper_le = cpu_to_le64(aop->akf_base);
		apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_CPAD,
				      &coproc_le, sizeof(coproc_le));
		apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_WRAD,
				      &wrapper_le, sizeof(wrapper_le));
		apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_NCAL, &ncal, sizeof(ncal));
	}
	if (aop->hw->soc_bootargs) {
		/* A random stack guard with one zero byte */
		get_random_bytes(guard, sizeof(guard));
		guard[get_random_u32_below(sizeof(guard))] = 0;
		target_le = cpu_to_le32(aop->target);
		wrapper_le = cpu_to_le64(aop->akf_base);
		apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_AOPT,
				      &target_le, sizeof(target_le));
		apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_NCAL, &ncal, sizeof(ncal));
		apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_WRAD,
				      &wrapper_le, sizeof(wrapper_le));
		apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_STKG, guard, sizeof(guard));
	}

	if (has_target)
		apple_aop_add_bootarg(args, &count, APPLE_AOP_BOOTARG_AOPT,
				      &target_le, sizeof(target_le));

	ret = apple_aop_patch_bootargs(aop, image, size, args, count);
	if (ret)
		dev_err(aop->dev, "unexpected boot arguments in %s: %d\n", main_name, ret);
	else
		apple_aop_write_sram(aop, image, size);

out_image:
	kvfree_sensitive(image, aop->hw->macho ? aop->sram_size : size);
	memzero_explicit(prng, sizeof(prng));
	memzero_explicit(nonce, sizeof(nonce));
	memzero_explicit(guard, sizeof(guard));
	memzero_explicit(&ecid_le, sizeof(ecid_le));
out_ext:
	release_firmware(ext_fw);
out_main:
	release_firmware(main_fw);
	return ret;
}

/* AFK rings and EPIC messages */

static struct apple_aop_ep *apple_aop_ep(struct apple_aop *aop, u8 endpoint)
{
	if (endpoint < AFK_ENDPOINT_START)
		return NULL;
	return &aop->eps[endpoint - AFK_ENDPOINT_START];
}

static int apple_aop_send(struct apple_aop_ep *ep, u8 opcode, u64 payload)
{
	return apple_rtkit_send_message(ep->aop->rtk, ep->index,
					FIELD_PREP(AFK_MSG_OPCODE, opcode) | payload,
					NULL, false);
}

static int apple_aop_parse_ring(struct apple_aop_ep *ep, u64 msg, struct afk_ring *ring)
{
	size_t offset = FIELD_GET(AFK_MSG_RING_OFFSET, msg) * AFK_BLOCK_STEP;
	size_t extent = FIELD_GET(AFK_MSG_RING_SIZE, msg) * AFK_BLOCK_STEP;
	size_t size;

	if (!ep->buf || ring->valid || offset > ep->buf_size || extent < 4 * AFK_BLOCK_STEP ||
	    extent > ep->buf_size - offset)
		return -EINVAL;

	size = get_unaligned_le32(ep->buf + offset);
	if (!size || size >= extent || (extent - size) % 3)
		return -EINVAL;

	ring->offset = offset;
	ring->block = (extent - size) / 3;
	ring->size = size;
	if (ring->block < AFK_BLOCK_STEP || ring->block % AFK_BLOCK_STEP || size % ring->block)
		return -EINVAL;
	ring->valid = true;
	return 0;
}

static u32 apple_aop_ring_read(struct apple_aop_ep *ep, struct afk_ring *ring, int index)
{
	return le32_to_cpu(READ_ONCE(*(__le32 *)(ep->buf + ring->offset + index * ring->block)));
}

static void apple_aop_ring_write(struct apple_aop_ep *ep, struct afk_ring *ring, int index,
				 u32 val)
{
	WRITE_ONCE(*(__le32 *)(ep->buf + ring->offset + index * ring->block), cpu_to_le32(val));
}

static void apple_aop_register_service(struct work_struct *work)
{
	struct apple_aop_register_work *rw =
		container_of(work, struct apple_aop_register_work, work);
	struct apple_aop *aop = rw->aop;
	struct platform_device_info info = {
		.parent = aop->dev,
		.id = PLATFORM_DEVID_AUTO,
		.data = &rw->service,
		.size_data = sizeof(rw->service),
	};
	struct apple_aop_child *child;
	struct device_node *np;
	char name[32];

	np = of_get_child_by_name(aop->dev->of_node, rw->service.name);
	/*
	 * Device tree node names are lowercase and use '-' where a firmware
	 * may use capitals or '_' (the iPhone 7's "SPUApp" is node "spuapp").
	 */
	if (!np) {
		string_lower(name, rw->service.name);
		strreplace(name, '_', '-');
		if (strcmp(name, rw->service.name))
			np = of_get_child_by_name(aop->dev->of_node, name);
	}
	if (!np || !of_device_is_available(np))
		goto out;

	child = kzalloc_obj(*child);
	if (!child)
		goto out;

	snprintf(name, sizeof(name), "apple-aop-%s", rw->service.name);
	info.name = name;
	info.fwnode = of_fwnode_handle(np);

	mutex_lock(&aop->children_lock);
	if (aop->removing) {
		mutex_unlock(&aop->children_lock);
		kfree(child);
		goto out;
	}
	child->pdev = platform_device_register_full(&info);
	if (IS_ERR(child->pdev)) {
		dev_err(aop->dev, "service %s: %pe\n", rw->service.name, child->pdev);
		kfree(child);
	} else {
		list_add(&child->list, &aop->children);
	}
	mutex_unlock(&aop->children_lock);
out:
	of_node_put(np);
	kfree(rw);
}

static void apple_aop_announce(struct apple_aop_ep *ep, u32 channel, const void *data,
			       size_t len)
{
	const struct epic_service_announce *announce = data;
	struct apple_aop_register_work *rw;

	/* Only the name and channel are used; the S8000's announcements are shorter. */
	if (len < offsetofend(struct epic_service_announce, channel))
		return;

	rw = kzalloc_obj(*rw);
	if (!rw)
		return;
	rw->aop = ep->aop;
	rw->service.aop = ep->aop;
	rw->service.endpoint = ep->index;
	/* The firmware routes requests by the queue entry's channel. */
	rw->service.channel = channel;
	dev_dbg(ep->aop->dev, "service %.20s: channel %u, announced %#x\n",
		announce->name, channel, le32_to_cpu(announce->channel));
	memcpy(rw->service.name, announce->name, sizeof(announce->name));

	dev_dbg(ep->aop->dev, "endpoint 0x%02x channel %u: service %s\n", ep->index,
		rw->service.channel, rw->service.name);

	/* A child's probe may call into the AOP, so register outside this work. */
	INIT_WORK(&rw->work, apple_aop_register_service);
	schedule_work(&rw->work);
}

static void apple_aop_report(struct apple_aop_ep *ep, u32 channel, u16 subtype,
			     const void *data, size_t len)
{
	struct apple_aop *aop = ep->aop;
	struct apple_aop_listener *listener;
	bool handled = false;

	mutex_lock(&aop->listeners_lock);
	list_for_each_entry(listener, &aop->listeners, list) {
		if (listener->endpoint == ep->index && listener->channel == channel) {
			listener->report(listener->cookie, subtype, data, len);
			handled = true;
			break;
		}
	}
	mutex_unlock(&aop->listeners_lock);

	if (!handled) {
		dev_dbg(aop->dev, "endpoint 0x%02x channel %u: report 0x%x\n", ep->index, channel,
			subtype);
		print_hex_dump_debug("apple-aop report: ", DUMP_PREFIX_OFFSET, 16, 1,
				     data, len, false);
	}
}

static void apple_aop_reply(struct apple_aop_ep *ep, u16 subtype, u16 tag, const void *data,
			    size_t len)
{
	struct apple_aop_call *call;

	if (len < sizeof(u32))
		return;

	mutex_lock(&ep->lock);
	if (!tag || tag > APPLE_AOP_MAX_CALLS || !ep->calls[tag - 1]) {
		mutex_unlock(&ep->lock);
		dev_err(ep->aop->dev, "endpoint 0x%02x: reply with unknown tag %u\n",
			ep->index, tag);
		return;
	}
	call = ep->calls[tag - 1];
	if (subtype != (call->subtype | EPIC_SUBTYPE_REPLY))
		dev_warn(ep->aop->dev, "endpoint 0x%02x: reply 0x%x to request 0x%x (tag %u)\n",
			 ep->index, subtype, call->subtype, tag);
	ep->calls[tag - 1] = NULL;
	call->retcode = get_unaligned_le32(data);
	call->reply_len = min(call->reply_len, len - sizeof(u32));
	if (call->reply)
		memcpy(call->reply, data + sizeof(u32), call->reply_len);
	complete(&call->done);
	mutex_unlock(&ep->lock);
}

static void apple_aop_handle(struct apple_aop_ep *ep, u32 channel, const void *msg,
			     size_t len)
{
	const struct epic_header *hdr = msg;
	const void *data = msg + sizeof(*hdr);
	u16 subtype;

	if (len < sizeof(*hdr))
		return;
	len -= sizeof(*hdr);
	subtype = le16_to_cpu(hdr->subtype);

	switch (hdr->category) {
	case EPIC_CATEGORY_REPORT:
		if (subtype == EPIC_SUBTYPE_STD_SERVICE)
			apple_aop_announce(ep, channel, data, len);
		else if (subtype >= EPIC_SUBTYPE_REPORT_FIRST &&
			 subtype <= EPIC_SUBTYPE_REPORT_LAST)
			apple_aop_report(ep, channel, subtype, data, len);
		else
			dev_dbg(ep->aop->dev, "endpoint 0x%02x: report subtype 0x%x\n",
				ep->index, subtype);
		break;
	case EPIC_CATEGORY_REPLY:
		if (subtype & EPIC_SUBTYPE_REPLY)
			apple_aop_reply(ep, subtype, le16_to_cpu(hdr->tag), data, len);
		else
			dev_warn(ep->aop->dev, "endpoint 0x%02x: reply subtype 0x%x tag %u, %zu bytes\n",
				 ep->index, subtype, le16_to_cpu(hdr->tag), len);
		break;
	default:
		dev_dbg(ep->aop->dev, "endpoint 0x%02x: category 0x%x subtype 0x%x\n",
			ep->index, hdr->category, subtype);
	}
}

static void apple_aop_recv(struct apple_aop_ep *ep)
{
	struct afk_ring *ring = &ep->rx;
	size_t base, rptr, wptr;
	unsigned int budget;

	if (!ring->valid || !ep->rx_msg)
		return;
	base = ring->offset + 3 * ring->block;

	for (budget = 0; budget < 256; budget++) {
		struct afk_qe_header qe;
		size_t len;

		rptr = apple_aop_ring_read(ep, ring, 1);
		wptr = apple_aop_ring_read(ep, ring, 2);
		dma_rmb();
		if (rptr == wptr)
			return;
		if (rptr >= ring->size || wptr >= ring->size || rptr % ring->block)
			goto bad;

		memcpy(&qe, ep->buf + base + rptr, sizeof(qe));
		len = le32_to_cpu(qe.size);
		if (len > ring->size - rptr - sizeof(qe)) {
			/* The message did not fit at the end: it starts over at 0. */
			rptr = 0;
			memcpy(&qe, ep->buf + base, sizeof(qe));
			len = le32_to_cpu(qe.size);
		}
		if ((le32_to_cpu(qe.magic) != AFK_QE_MAGIC_IOP &&
		     le32_to_cpu(qe.magic) != AFK_QE_MAGIC_AOP) ||
		    len > ring->size - rptr - sizeof(qe))
			goto bad;

		memcpy(ep->rx_msg, ep->buf + base + rptr + sizeof(qe), len);
		rptr = ALIGN(rptr + sizeof(qe) + len, ring->block) % ring->size;
		dma_mb();
		apple_aop_ring_write(ep, ring, 1, rptr);

		apple_aop_handle(ep, le32_to_cpu(qe.channel), ep->rx_msg, len);
	}
	return;
bad:
	dev_err(ep->aop->dev, "endpoint 0x%02x: invalid receive ring\n", ep->index);
	ring->valid = false;
}

static void apple_aop_get_buf(struct apple_aop_ep *ep, u64 msg)
{
	size_t size = FIELD_GET(AFK_MSG_BUF_SIZE, msg) * AFK_BLOCK_STEP;

	if (ep->buf || !size || size > AFK_MAX_BUFFER) {
		dev_err(ep->aop->dev, "endpoint 0x%02x: invalid buffer request\n", ep->index);
		return;
	}

	ep->buf = dma_alloc_coherent(ep->aop->dev, size, &ep->buf_dma, GFP_KERNEL);
	if (!ep->buf)
		return;
	ep->buf_size = size;
	ep->rx_msg = devm_kzalloc(ep->aop->dev, size, GFP_KERNEL);

	if (ep->buf_dma & ~AFK_MSG_ADDR)
		dev_err(ep->aop->dev, "endpoint 0x%02x: buffer out of reach\n", ep->index);
	else
		apple_aop_send(ep, AFK_OPC_GET_BUF_ACK, ep->buf_dma);
}

static void apple_aop_recv_message(void *cookie, u8 endpoint, u64 msg)
{
	struct apple_aop *aop = cookie;
	struct apple_aop_ep *ep = apple_aop_ep(aop, endpoint);
	struct afk_ring *ring;

	if (!ep)
		return;

	switch (FIELD_GET(AFK_MSG_OPCODE, msg)) {
	case AFK_OPC_INIT:
		apple_aop_send(ep, AFK_OPC_INIT_ACK, 0);
		break;
	case AFK_OPC_GET_BUF:
		apple_aop_get_buf(ep, msg);
		break;
	case AFK_OPC_INIT_TX:
	case AFK_OPC_INIT_RX:
		ring = FIELD_GET(AFK_MSG_OPCODE, msg) == AFK_OPC_INIT_TX ? &ep->tx : &ep->rx;
		mutex_lock(&ep->lock);
		if (apple_aop_parse_ring(ep, msg, ring))
			dev_err(aop->dev, "endpoint 0x%02x: invalid ring\n", ep->index);
		else if (ep->tx.valid && ep->rx.valid)
			apple_aop_send(ep, AFK_OPC_START, 0);
		mutex_unlock(&ep->lock);
		break;
	case AFK_OPC_RECV:
		apple_aop_recv(ep);
		break;
	case AFK_OPC_START_ACK:
	case AFK_OPC_STOP_ACK:
		complete(&ep->ack);
		break;
	case AFK_OPC_INIT_UNK:
	case AFK_OPC_SHUTDOWN_ACK:
		break;
	default:
		dev_dbg(aop->dev, "endpoint 0x%02x: message 0x%llx\n", endpoint, msg);
	}
}

static void apple_aop_crashed(void *cookie, const void *crashlog, size_t crashlog_size)
{
	struct apple_aop *aop = cookie;

	dev_err(aop->dev, "firmware crashed\n");
}

static const struct apple_rtkit_ops apple_aop_rtkit_ops = {
	.crashed = apple_aop_crashed,
	.recv_message = apple_aop_recv_message,
};

/* Service API */

int apple_aop_listen(const struct apple_aop_service *service, apple_aop_report_fn report,
		     void *cookie)
{
	struct apple_aop *aop = service->aop;
	struct apple_aop_listener *listener;

	listener = kzalloc_obj(*listener);
	if (!listener)
		return -ENOMEM;
	listener->endpoint = service->endpoint;
	listener->channel = service->channel;
	listener->report = report;
	listener->cookie = cookie;

	mutex_lock(&aop->listeners_lock);
	list_add(&listener->list, &aop->listeners);
	mutex_unlock(&aop->listeners_lock);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_aop_listen);

void apple_aop_unlisten(const struct apple_aop_service *service)
{
	struct apple_aop *aop = service->aop;
	struct apple_aop_listener *listener, *tmp;

	mutex_lock(&aop->listeners_lock);
	list_for_each_entry_safe(listener, tmp, &aop->listeners, list) {
		if (listener->endpoint == service->endpoint &&
		    listener->channel == service->channel) {
			list_del(&listener->list);
			kfree(listener);
		}
	}
	mutex_unlock(&aop->listeners_lock);
}
EXPORT_SYMBOL_GPL(apple_aop_unlisten);

static int apple_aop_send_epic(struct apple_aop_ep *ep, u32 channel, u16 subtype, u16 tag,
			       const void *data, size_t len, size_t reply_len)
{
	struct afk_ring *ring = &ep->tx;
	struct afk_qe_header qe;
	struct epic_header hdr = {
		.version = 2,
		.seq = cpu_to_le16(ep->seq),
		.length = cpu_to_le32(len),
		.sub_version = 2,
		.category = EPIC_CATEGORY_NOTIFY,
		.subtype = cpu_to_le16(subtype),
		.tag = cpu_to_le16(tag),
		/* As iOS: the room the caller has for reply data */
		.inline_len = cpu_to_le32(reply_len),
	};
	size_t base, rptr, wptr, total = sizeof(hdr) + len, used;

	if (!ring->valid)
		return -ENODEV;
	base = ring->offset + 3 * ring->block;

	rptr = apple_aop_ring_read(ep, ring, 1);
	wptr = apple_aop_ring_read(ep, ring, 2);
	dma_rmb();
	used = ALIGN(sizeof(qe) + total, ring->block);
	if (rptr >= ring->size || wptr >= ring->size || wptr % ring->block ||
	    used >= ring->size)
		return -EINVAL;

	qe.magic = cpu_to_le32(AFK_QE_MAGIC_IOP);
	qe.size = cpu_to_le32(total);
	qe.channel = cpu_to_le32(channel);
	qe.type = cpu_to_le32(EPIC_TYPE_NOTIFY);

	if (wptr + used > ring->size) {
		/*
		 * The entry does not fit before the end: it goes to offset 0,
		 * and the reader must learn that from a header left at the old
		 * position, whose size it finds too large for the space there
		 * (the AOP firmware's reader, 0x0101a2e8, asserts on a header
		 * of size 0, iop_ringbuffer.h:778). Only possible once the
		 * reader is not ahead, and the entry must end before it.
		 */
		if (rptr > wptr || used >= rptr)
			return -EBUSY;
		if (ring->size - wptr >= sizeof(qe))
			memcpy(ep->buf + base + wptr, &qe, sizeof(qe));
		dev_dbg(ep->aop->dev, "endpoint 0x%02x: request wraps at 0x%zx of 0x%zx\n",
			ep->index, wptr, ring->size);
		wptr = 0;
	} else if (rptr > wptr ? wptr + used >= rptr :
		   wptr + used == ring->size && rptr == 0) {
		/* An entry that reached the reader would look like an empty ring */
		return -EBUSY;
	}

	memcpy(ep->buf + base + wptr, &qe, sizeof(qe));
	memcpy(ep->buf + base + wptr + sizeof(qe), &hdr, sizeof(hdr));
	memcpy(ep->buf + base + wptr + sizeof(qe) + sizeof(hdr), data, len);

	wptr = (wptr + used) % ring->size;
	dma_wmb();
	apple_aop_ring_write(ep, ring, 2, wptr);
	ep->seq++;

	return apple_aop_send(ep, AFK_OPC_SEND, FIELD_PREP(AFK_MSG_WPTR, wptr));
}

int apple_aop_call_status(const struct apple_aop_service *service, u16 subtype,
			  const void *data, size_t len, void *reply, size_t reply_len,
			  u32 *status)
{
	struct apple_aop_ep *ep = apple_aop_ep(service->aop, service->endpoint);
	struct apple_aop_call call = {
		.subtype = subtype, .reply = reply, .reply_len = reply_len,
	};
	int tag, ret;

	if (!ep)
		return -EINVAL;
	init_completion(&call.done);

	mutex_lock(&ep->lock);
	for (tag = 0; tag < APPLE_AOP_MAX_CALLS && ep->calls[tag]; tag++)
		;
	if (tag == APPLE_AOP_MAX_CALLS) {
		mutex_unlock(&ep->lock);
		return -EBUSY;
	}
	ret = apple_aop_send_epic(ep, service->channel, subtype, tag + 1, data, len,
				  reply ? reply_len : 0);
	if (!ret)
		ep->calls[tag] = &call;
	mutex_unlock(&ep->lock);
	if (ret)
		return ret;

	if (!wait_for_completion_timeout(&call.done, APPLE_AOP_CALL_TIMEOUT)) {
		mutex_lock(&ep->lock);
		if (ep->calls[tag] == &call) {
			ep->calls[tag] = NULL;
			mutex_unlock(&ep->lock);
			return -ETIMEDOUT;
		}
		mutex_unlock(&ep->lock);
	}

	*status = call.retcode;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_aop_call_status);

int apple_aop_call(const struct apple_aop_service *service, u16 subtype, const void *data,
		   size_t len, void *reply, size_t reply_len)
{
	u32 status;
	int ret;

	ret = apple_aop_call_status(service, subtype, data, len, reply, reply_len, &status);
	if (ret)
		return ret;
	return status > INT_MAX ? -EIO : status;
}
EXPORT_SYMBOL_GPL(apple_aop_call);

int apple_aop_set_property(const struct apple_aop_service *service, u32 key,
			   const void *value, size_t len)
{
	u8 buf[8 + APPLE_AOP_PROPERTY_MAX];
	int ret;

	if (len > APPLE_AOP_PROPERTY_MAX)
		return -EINVAL;
	put_unaligned_le32(0, buf);
	put_unaligned_le32(key, buf + 4);
	memcpy(buf + 8, value, len);

	ret = apple_aop_call(service, APPLE_AOP_SET_PROPERTY, buf, 8 + len, NULL, 0);
	return ret > 0 ? -EIO : ret;
}
EXPORT_SYMBOL_GPL(apple_aop_set_property);

int apple_aop_calibrate(const struct apple_aop_service *service, struct device *dev,
			const struct apple_aop_calibration *cal, unsigned int count)
{
	unsigned long needed = 0, applied = 0;
	__le32 state;
	unsigned int i;
	int len, ret;

	for (i = 0; i < count; i++) {
		const void *blob;

		if (cal[i].group)
			needed |= BIT(cal[i].group);
		blob = of_get_property(dev->of_node, cal[i].property, &len);
		if (!blob)
			continue;
		ret = apple_aop_set_property(service, cal[i].key, blob, len);
		if (ret) {
			dev_warn(dev, "%s not applied: %d\n", cal[i].property, ret);
			continue;
		}
		if (cal[i].group)
			applied |= BIT(cal[i].group);
	}

	if (needed && applied == needed) {
		state = cpu_to_le32(APPLE_AOP_CALIBRATION_COMPLETE);
	} else {
		dev_warn(dev, "factory calibration incomplete\n");
		state = cpu_to_le32(APPLE_AOP_CALIBRATION_PARTIAL);
	}
	return apple_aop_set_property(service, APPLE_AOP_PROP_CALIBRATION, &state, sizeof(state));
}
EXPORT_SYMBOL_GPL(apple_aop_calibrate);

static int apple_aop_stream_set_u32(struct apple_aop_stream *stream, u32 key, u32 value)
{
	__le32 le = cpu_to_le32(value);

	return apple_aop_set_property(stream->service, key, &le, sizeof(le));
}

static unsigned int apple_aop_stream_wait_ms(u32 interval_us)
{
	return max(APPLE_AOP_STREAM_WAIT_MIN_MS, 2 * (interval_us / USEC_PER_MSEC));
}

static unsigned int apple_aop_stream_idle_ms(u32 interval_us)
{
	/* Leave a full second past two sample periods so 1 Hz reads do not race. */
	return max(APPLE_AOP_STREAM_IDLE_MIN_MS,
		   2 * (interval_us / USEC_PER_MSEC) + 1000U);
}

static void apple_aop_stream_arm_idle_locked(struct apple_aop_stream *stream)
{
	unsigned long delay = msecs_to_jiffies(apple_aop_stream_idle_ms(stream->interval_us));

	stream->idle_deadline = jiffies + delay;
	mod_delayed_work(system_dfl_wq, &stream->idle_work, delay);
}

static int apple_aop_stream_start_locked(struct apple_aop_stream *stream, u32 interval_us)
{
	u32 prev_interval = stream->interval_us;
	bool was_streaming = stream->streaming;
	int ret;

	ret = apple_aop_stream_set_u32(stream, APPLE_AOP_PROP_BATCH_INTERVAL, interval_us);
	if (ret)
		return ret;

	ret = apple_aop_stream_set_u32(stream, APPLE_AOP_PROP_RAW_INTERVAL,
				       stream->raw_stream ? interval_us : 0);
	if (ret)
		goto restore_batch;

	ret = apple_aop_stream_set_u32(stream, APPLE_AOP_PROP_REPORT_INTERVAL, interval_us);
	if (ret)
		goto restore_raw;

	stream->interval_us = interval_us;
	stream->streaming = true;
	return 0;

restore_raw:
	if (was_streaming)
		apple_aop_stream_set_u32(stream, APPLE_AOP_PROP_RAW_INTERVAL,
					 stream->raw_stream ? prev_interval : 0);
restore_batch:
	if (was_streaming)
		apple_aop_stream_set_u32(stream, APPLE_AOP_PROP_BATCH_INTERVAL, prev_interval);
	return ret;
}

static int apple_aop_stream_stop_locked(struct apple_aop_stream *stream)
{
	unsigned long flags;
	int ret;

	ret = apple_aop_stream_set_u32(stream, APPLE_AOP_PROP_REPORT_INTERVAL, 0);
	if (ret)
		return ret;

	stream->streaming = false;
	spin_lock_irqsave(&stream->sample_lock, flags);
	stream->have_sample = false;
	reinit_completion(&stream->sample_ready);
	spin_unlock_irqrestore(&stream->sample_lock, flags);
	return 0;
}

static void apple_aop_stream_idle_work(struct work_struct *work)
{
	struct apple_aop_stream *stream = container_of(work, struct apple_aop_stream,
						       idle_work.work);

	mutex_lock(&stream->lock);
	if (!stream->buffer_active && !stream->waiters && stream->streaming &&
	    time_after_eq(jiffies, stream->idle_deadline))
		apple_aop_stream_stop_locked(stream);
	mutex_unlock(&stream->lock);
}

void apple_aop_stream_init(struct apple_aop_stream *stream,
			   const struct apple_aop_service *service,
			   u32 default_interval_us, bool raw_stream)
{
	stream->service = service;
	stream->raw_stream = raw_stream;
	stream->interval_us = default_interval_us;
	stream->streaming = false;
	stream->buffer_active = false;
	stream->push_enabled = false;
	stream->waiters = 0;
	stream->idle_deadline = 0;
	stream->have_sample = false;
	mutex_init(&stream->lock);
	mutex_init(&stream->push_lock);
	spin_lock_init(&stream->sample_lock);
	init_completion(&stream->sample_ready);
	INIT_DELAYED_WORK(&stream->idle_work, apple_aop_stream_idle_work);
}
EXPORT_SYMBOL_GPL(apple_aop_stream_init);

void apple_aop_stream_stop(struct apple_aop_stream *stream)
{
	cancel_delayed_work_sync(&stream->idle_work);
	mutex_lock(&stream->lock);
	mutex_lock(&stream->push_lock);
	stream->push_enabled = false;
	mutex_unlock(&stream->push_lock);
	stream->buffer_active = false;
	if (stream->streaming)
		apple_aop_stream_stop_locked(stream);
	mutex_unlock(&stream->lock);
}
EXPORT_SYMBOL_GPL(apple_aop_stream_stop);

void apple_aop_stream_suspend(struct apple_aop_stream *stream)
{
	int ret;

	cancel_delayed_work_sync(&stream->idle_work);
	mutex_lock(&stream->lock);
	mutex_lock(&stream->push_lock);
	stream->push_enabled = false;
	mutex_unlock(&stream->push_lock);

	if (stream->streaming) {
		ret = apple_aop_stream_stop_locked(stream);
		if (ret)
			dev_warn(stream->service->aop->dev,
				 "service %s: failed to stop stream on suspend: %d\n",
				 stream->service->name, ret);
	}
	mutex_unlock(&stream->lock);
}
EXPORT_SYMBOL_GPL(apple_aop_stream_suspend);

void apple_aop_stream_resume(struct apple_aop_stream *stream)
{
	int ret = 0;

	mutex_lock(&stream->lock);
	if (stream->buffer_active) {
		if (!stream->streaming)
			ret = apple_aop_stream_start_locked(stream, stream->interval_us);
		if (ret)
			dev_warn(stream->service->aop->dev,
				 "service %s: failed to restart stream on resume: %d\n",
				 stream->service->name, ret);
		mutex_lock(&stream->push_lock);
		stream->push_enabled = true;
		mutex_unlock(&stream->push_lock);
	} else if (stream->streaming && !stream->waiters) {
		apple_aop_stream_arm_idle_locked(stream);
	}
	mutex_unlock(&stream->lock);
}
EXPORT_SYMBOL_GPL(apple_aop_stream_resume);

int apple_aop_stream_sample_get(struct apple_aop_stream *stream)
{
	unsigned long flags;
	unsigned long start;
	bool need_wait = false;
	unsigned int wait_ms;
	int ret = 0;

	mutex_lock(&stream->lock);
	stream->waiters++;
	cancel_delayed_work(&stream->idle_work);
	wait_ms = apple_aop_stream_wait_ms(stream->interval_us);
	if (!stream->streaming) {
		spin_lock_irqsave(&stream->sample_lock, flags);
		stream->have_sample = false;
		reinit_completion(&stream->sample_ready);
		spin_unlock_irqrestore(&stream->sample_lock, flags);

		ret = apple_aop_stream_start_locked(stream, stream->interval_us);
		if (ret)
			goto out_err;
		need_wait = true;
	} else {
		spin_lock_irqsave(&stream->sample_lock, flags);
		need_wait = !stream->have_sample;
		spin_unlock_irqrestore(&stream->sample_lock, flags);
	}
	start = jiffies;
	mutex_unlock(&stream->lock);

	if (need_wait) {
		for (;;) {
			unsigned long deadline = start + msecs_to_jiffies(wait_ms);
			unsigned long timeout = time_before(jiffies, deadline) ?
						deadline - jiffies : 0;
			long rem;

			if (!timeout) {
				ret = -EAGAIN;
				break;
			}
			rem = wait_for_completion_interruptible_timeout(&stream->sample_ready,
									timeout);
			if (rem > 0 || completion_done(&stream->sample_ready))
				break;
			if (rem < 0) {
				ret = rem;
				break;
			}
			mutex_lock(&stream->lock);
			wait_ms = apple_aop_stream_wait_ms(stream->interval_us);
			mutex_unlock(&stream->lock);
		}
	}

	if (!ret)
		return 0;

	mutex_lock(&stream->lock);
out_err:
	stream->waiters--;
	if (!stream->buffer_active && !stream->waiters && stream->streaming)
		apple_aop_stream_arm_idle_locked(stream);
	mutex_unlock(&stream->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_aop_stream_sample_get);

void apple_aop_stream_sample_put(struct apple_aop_stream *stream)
{
	mutex_lock(&stream->lock);
	stream->waiters--;
	if (!stream->buffer_active && !stream->waiters && stream->streaming)
		apple_aop_stream_arm_idle_locked(stream);
	mutex_unlock(&stream->lock);
}
EXPORT_SYMBOL_GPL(apple_aop_stream_sample_put);

int apple_aop_stream_buffer_enable(struct apple_aop_stream *stream)
{
	int ret = 0;

	mutex_lock(&stream->lock);
	if (!stream->streaming)
		ret = apple_aop_stream_start_locked(stream, stream->interval_us);
	if (!ret) {
		cancel_delayed_work(&stream->idle_work);
		stream->buffer_active = true;
		mutex_lock(&stream->push_lock);
		stream->push_enabled = true;
		mutex_unlock(&stream->push_lock);
	}
	mutex_unlock(&stream->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_aop_stream_buffer_enable);

void apple_aop_stream_buffer_disable(struct apple_aop_stream *stream)
{
	mutex_lock(&stream->lock);
	mutex_lock(&stream->push_lock);
	stream->push_enabled = false;
	mutex_unlock(&stream->push_lock);
	stream->buffer_active = false;
	if (stream->streaming && !stream->waiters) {
		if (apple_aop_stream_stop_locked(stream))
			apple_aop_stream_arm_idle_locked(stream);
	}
	mutex_unlock(&stream->lock);
}
EXPORT_SYMBOL_GPL(apple_aop_stream_buffer_disable);

u32 apple_aop_stream_get_interval(struct apple_aop_stream *stream)
{
	u32 interval_us;

	mutex_lock(&stream->lock);
	interval_us = stream->interval_us;
	mutex_unlock(&stream->lock);
	return interval_us;
}
EXPORT_SYMBOL_GPL(apple_aop_stream_get_interval);

int apple_aop_stream_set_interval(struct apple_aop_stream *stream, u32 interval_us)
{
	int ret = 0;

	mutex_lock(&stream->lock);
	if (stream->streaming) {
		ret = apple_aop_stream_start_locked(stream, interval_us);
		if (!ret && !stream->buffer_active && !stream->waiters)
			apple_aop_stream_arm_idle_locked(stream);
	} else {
		stream->interval_us = interval_us;
	}
	mutex_unlock(&stream->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_aop_stream_set_interval);

/* Driver */

static void apple_aop_free_buffers(struct apple_aop *aop)
{
	int i;

	for (i = 0; i < AFK_ENDPOINT_COUNT; i++)
		if (aop->eps[i].buf)
			dma_free_coherent(aop->dev, aop->eps[i].buf_size, aop->eps[i].buf,
					  aop->eps[i].buf_dma);
	if (aop->ext)
		dma_free_coherent(aop->dev, aop->ext_size, aop->ext, aop->ext_dma);
	apple_aop_unmap_dram(aop);
}

static int apple_aop_probe(struct platform_device *pdev)
{
	struct clk_bulk_data *clks;
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct property *prop;
	struct apple_aop *aop;
	struct resource *res;
	u64 ecid;
	int ret, i;

	aop = devm_kzalloc(dev, sizeof(*aop), GFP_KERNEL);
	if (!aop)
		return -ENOMEM;
	aop->dev = dev;
	aop->hw = of_device_get_match_data(dev);
	mutex_init(&aop->listeners_lock);
	INIT_LIST_HEAD(&aop->listeners);
	mutex_init(&aop->children_lock);
	INIT_LIST_HEAD(&aop->children);

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "akf");
	aop->akf = devm_ioremap_resource(dev, res);
	if (IS_ERR(aop->akf))
		return PTR_ERR(aop->akf);
	aop->akf_base = res->start;
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "control");
	aop->control = devm_ioremap_resource(dev, res);
	if (IS_ERR(aop->control))
		return PTR_ERR(aop->control);
	aop->control_base = res->start;
	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "ps")) {
		aop->ps = devm_platform_ioremap_resource_byname(pdev, "ps");
		if (IS_ERR(aop->ps))
			return PTR_ERR(aop->ps);
	}
	aop->sram = devm_platform_get_and_ioremap_resource(pdev, 2, &res);
	if (IS_ERR(aop->sram))
		return PTR_ERR(aop->sram);
	aop->sram_base = res->start;
	aop->sram_size = resource_size(res);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(44));
	if (ret)
		return ret;

	/*
	 * Clocks the firmware's own peripherals need from its start on: the
	 * iPhone XR's AOP sets up the bottom speaker amplifier's PLL once, at
	 * boot, from the MCLK on the MCA's switch pin 2.
	 */
	ret = devm_clk_bulk_get_all_enabled(dev, &clks);
	if (ret < 0)
		return dev_err_probe(dev, ret, "clocks\n");

	/*
	 * The AOP looks for the Home button's force sensor only at startup.
	 * It shares the Touch ID sensor's supplies. Follow the delays of
	 * the Apple device tree's mesa power sequence.
	 */
	ret = devm_regulator_get_enable_optional(dev, "mesa-1v8");
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "mesa-1v8 supply\n");
	if (!ret) {
		usleep_range(3000, 4000);
		ret = devm_regulator_get_enable_optional(dev, "mesa-3v0");
		if (ret)
			return dev_err_probe(dev, ret, "mesa-3v0 supply\n");
		msleep(20);
	}

	if (apple_aop_is_started(aop))
		return dev_err_probe(dev, -EBUSY,
				     "already started; the AOP starts once per boot\n");

	ret = of_property_read_u64(np, "apple,ecid", &ecid);
	if (ret)
		return dev_err_probe(dev, ret, "no apple,ecid from the bootloader\n");

	if (aop->hw->soc_bootargs) {
		ret = of_property_read_u32(np, "apple,aop-target", &aop->target);
		if (ret)
			return dev_err_probe(dev, ret, "no AOP target from the bootloader\n");
	}

	if (aop->hw->soc_bootargs || aop->hw->chip_bootargs) {
		ret = of_property_read_u32(np, "apple,chip-id", &aop->chip_id);
		if (!ret)
			ret = of_property_read_u32(np, "apple,chip-revision", &aop->chip_revision);
		if (ret)
			return dev_err_probe(dev, ret, "no chip ID from the bootloader\n");
	}

	aop->eps = devm_kcalloc(dev, AFK_ENDPOINT_COUNT, sizeof(*aop->eps), GFP_KERNEL);
	if (!aop->eps)
		return -ENOMEM;
	for (i = 0; i < AFK_ENDPOINT_COUNT; i++) {
		aop->eps[i].aop = aop;
		aop->eps[i].index = AFK_ENDPOINT_START + i;
		mutex_init(&aop->eps[i].lock);
		init_completion(&aop->eps[i].ack);
	}

	ret = apple_aop_power_on(aop);
	if (!ret)
		ret = apple_aop_load(aop, ecid);
	memzero_explicit(&ecid, sizeof(ecid));
	if (ret)
		goto err_free;

	if (aop->hw->sram_window)
		apple_aop_map_sram(aop);

	aop->rtk = apple_rtkit_init(dev, aop, "mbox", 0, &apple_aop_rtkit_ops);
	if (IS_ERR(aop->rtk)) {
		ret = dev_err_probe(dev, PTR_ERR(aop->rtk), "failed to init RTKit\n");
		goto err_free;
	}

	/*
	 * Hold HELLO_REPLY briefly so the AOP's early task handoff finishes
	 * before the handshake continues. On iOS, iBoot starts the AOP long
	 * before XNU opens the mailbox, so the low-priority main task reaps
	 * the exited boot init task (whose stack phase1 has already unmapped
	 * and remapped for main) uncontested while rtk_ep_work waits for
	 * HELLO_REPLY. Answering HELLO immediately lets rtk_ep_work and power
	 * preempt main before init is removed from the task table; IOReport's
	 * stack-usage walk on the initial power transition then faults on
	 * init's unmapped stack.
	 */
	apple_rtkit_set_hello_delay(aop->rtk, APPLE_AOP_HELLO_DELAY_MS);

	if (aop->hw->rvbar) {
		/* Nothing to set up here; the KIC was put in iOS's state before the load */
	} else {
		writel(APPLE_AOP_IRQ_MASK_ALL, aop->akf + APPLE_AOP_IRQ_MASK_SET);
		writel(APPLE_AOP_IRQ_INBOX | APPLE_AOP_IRQ_OUTBOX,
		       aop->akf + APPLE_AOP_IRQ_MASK_CLEAR);
	}

	/*
	 * From here on, the firmware is consumed until the next boot. The
	 * bootloader passes the ECID only for it: take it out of the tree.
	 */
	__module_get(THIS_MODULE);
	prop = of_find_property(np, "apple,ecid", NULL);
	if (prop)
		of_remove_property(np, prop);
	if (aop->hw->rvbar) {
		apple_aop_kic_drain(aop);
		writeq(aop->sram_base | APPLE_AOP_RVBAR_ENABLE, aop->control + APPLE_AOP_RVBAR);
	}
	writel(readl(aop->akf + APPLE_AOP_CPU_CONTROL) | APPLE_AOP_CPU_CONTROL_RUN,
	       aop->akf + APPLE_AOP_CPU_CONTROL);
	if (!aop->hw->rvbar)
		writel(1, aop->control + APPLE_AOP_CONTROL_AUTO_BOOT);

	/*
	 * The firmware was just loaded and starts from scratch: wait for its
	 * hello and its own power state report, as for any freshly started
	 * coprocessor. Asking for a power state first (apple_rtkit_wake(), for
	 * firmware that is already running) reaches it before its mailbox is
	 * up.
	 */
	ret = apple_rtkit_boot(aop->rtk);
	/*
	 * The A12's firmware sets up its devices before its RTKit answers;
	 * keep waiting, past its own 60 s link timeout, after which it would
	 * report a crash instead.
	 */
	for (i = 1; ret == -ETIME && i < aop->hw->boot_wait_s; i++) {
		if (i == 1)
			dev_info(dev, "waiting for the firmware to boot\n");
		ret = apple_rtkit_boot(aop->rtk);
	}
	if (ret) {
		dev_err(dev, "firmware did not boot: %d\n", ret);
		goto err_halt;
	}
	if (i > 1)
		dev_info(dev, "firmware booted after %d s\n", i);

	for (i = AFK_ENDPOINT_START; i < AFK_ENDPOINT_START + AFK_ENDPOINT_COUNT; i++) {
		ret = apple_rtkit_start_ep(aop->rtk, i);
		if (ret && ret != -EINVAL)
			dev_warn(dev, "failed to start endpoint 0x%02x: %d\n", i, ret);
	}

	platform_set_drvdata(pdev, aop);
	return 0;

err_halt:
	/* Keep the buffers if the AOP may still be using them. */
	if (apple_aop_halt(aop)) {
		apple_rtkit_free(aop->rtk);
		apple_aop_free_buffers(aop);
	} else {
		/* RTKit still refers to the devm state: retain the bound device too. */
		aop->removing = true;
		platform_set_drvdata(pdev, aop);
		dev_crit(dev, "failed to halt; retaining bound device until reboot\n");
		return 0;
	}
	return ret;

err_free:
	apple_aop_free_buffers(aop);
	return ret;
}

static int apple_aop_ep_command(struct apple_aop_ep *ep, u8 opcode)
{
	int ret;

	reinit_completion(&ep->ack);
	ret = apple_aop_send(ep, opcode, 0);
	if (ret)
		return ret;
	if (!wait_for_completion_timeout(&ep->ack,
					 msecs_to_jiffies(APPLE_AOP_EP_ACK_TIMEOUT_MS)))
		return -ETIMEDOUT;
	return 0;
}

/*
 * The AOP keeps running while the system sleeps, as on iOS. Stop the
 * application endpoints, then tell the firmware that the AP is idle: only
 * then does it drop its DRAM request and, on the A12X and A12Z, stop using
 * the code it runs from DRAM. Sending it its own power state is not part of
 * this, as iOS does not either. Nothing here holds up system sleep.
 */
static int apple_aop_suspend(struct device *dev)
{
	struct apple_aop *aop = dev_get_drvdata(dev);
	int i, ret;

	if (!aop || !aop->hw->ap_sleep || aop->removing ||
	    apple_rtkit_is_crashed(aop->rtk))
		return 0;

	for (i = 0; i < AFK_ENDPOINT_COUNT; i++) {
		struct apple_aop_ep *ep = &aop->eps[i];

		if (!ep->tx.valid || !ep->rx.valid)
			continue;
		ret = apple_aop_ep_command(ep, AFK_OPC_STOP);
		if (ret) {
			dev_warn(dev, "endpoint 0x%02x did not stop: %d\n", ep->index, ret);
			continue;
		}
		ep->stopped = true;
	}

	ret = apple_rtkit_set_ap_power(aop->rtk, APPLE_AOP_AP_POWER_IDLE);
	if (ret)
		dev_warn(dev, "AP idle not acknowledged: %d\n", ret);
	/*
	 * Without the acknowledgement the firmware is idle all the same: it
	 * has to hear that the AP is on again, or the next sleep tells it a
	 * state it is in, which it answers with a panic.
	 */
	if (!ret || ret == -ETIME)
		aop->ap_idle = true;
	return 0;
}

static int apple_aop_resume(struct device *dev)
{
	struct apple_aop *aop = dev_get_drvdata(dev);
	int i, ret;

	if (!aop || !aop->hw->ap_sleep || aop->removing ||
	    apple_rtkit_is_crashed(aop->rtk))
		return 0;

	if (aop->ap_idle) {
		ret = apple_rtkit_set_ap_power(aop->rtk, APPLE_AOP_AP_POWER_ON);
		if (ret)
			dev_warn(dev, "AP on not acknowledged: %d\n", ret);
		aop->ap_idle = false;
	}

	for (i = 0; i < AFK_ENDPOINT_COUNT; i++) {
		struct apple_aop_ep *ep = &aop->eps[i];

		if (!ep->stopped)
			continue;
		ep->stopped = false;
		ret = apple_aop_ep_command(ep, AFK_OPC_START);
		if (ret)
			dev_warn(dev, "endpoint 0x%02x did not start again: %d\n",
				 ep->index, ret);
	}
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(apple_aop_pm_ops, apple_aop_suspend, apple_aop_resume);

static void apple_aop_shutdown(struct platform_device *pdev)
{
	struct apple_aop *aop = platform_get_drvdata(pdev);
	struct apple_aop_child *child, *tmp;

	if (!aop)
		return;

	mutex_lock(&aop->children_lock);
	aop->removing = true;
	list_for_each_entry_safe(child, tmp, &aop->children, list) {
		platform_device_unregister(child->pdev);
		list_del(&child->list);
		kfree(child);
	}
	mutex_unlock(&aop->children_lock);

	if (!apple_aop_halt(aop))
		dev_err(aop->dev, "failed to halt\n");
}

static const struct apple_aop_hw apple_aop_s8000_hw = {
	.header = 0x20,
	.sram_window = true,
	.sram_32bit = true,
	.soc_bootargs = true,
};

static const struct apple_aop_hw apple_aop_t8010_hw = {
	.header = 0x20,
	.nonce = true,
};

/*
 * The A10X runs the A10's loader; its firmware (ipad7aop) also takes the
 * AOP target from the ADT's iop-aop-nub (1 on the iPad Pro 2).
 */
static const struct apple_aop_hw apple_aop_t8011_hw = {
	.header = 0x20,
	.nonce = true,
	.target_bootarg = true,
};

/*
 * The iPhone 7 and 7 Plus share one firmware (t8010aop), which tells the
 * boards apart by the AOP target, as iOS passes it (4 on the D101). It
 * serves the loudspeaker amplifiers only when bbOn says there is a baseband.
 */
static const struct apple_aop_hw apple_aop_d10_hw = {
	.header = 0x20,
	.nonce = true,
	.target_bootarg = true,
	.baseband_bootarg = true,
};

/* The A11 firmware uses bbOn to start the baseband UART service. */
static const struct apple_aop_hw apple_aop_t8015_hw = {
	.header = 0x20,
	.nonce = true,
	.baseband_bootarg = true,
};

/*
 * The A12's AOP is a 64-bit core. Its firmware is a Mach-O that runs from the
 * SRAM, which its reset vector base points at, as iOS's ASCWrapV2 and the
 * A12's PMP do. Its external text runs from the SRAM too, at the address
 * EC0p gives. The chip ID and revision select the firmware's tunables for
 * the chip; the other boot arguments keep the firmware's defaults.
 */
static const struct apple_aop_hw apple_aop_t8020_hw = {
	.header = 0x204,
	.boot_wait_s = 70,
	.nonce = true,
	.timebase_bootarg = true,
	.board_bootargs = true,
	.ascv2_bootargs = true,
	.macho = true,
	.rvbar = true,
	.chip_bootargs = true,
};

/*
 * The A12X and A12Z run the A12's loader, but their firmware (ipad8baop)
 * runs __ETEXT and the newer firmware's __EDATA from DRAM through dart-aop
 * and reaches the registers listed in __MISC through it as well. Its SRAM
 * holds only __TEXT and __DATA, written 32 bits at a time.
 */
static const struct apple_aop_hw apple_aop_t8027_hw = {
	.header = 0x204,
	.boot_wait_s = 70,
	.nonce = true,
	.timebase_bootarg = true,
	.board_bootargs = true,
	.target_bootarg = true,
	.ascv2_bootargs = true,
	.macho = true,
	.dram_segments = true,
	.sram_32bit = true,
	.rvbar = true,
	.chip_bootargs = true,
	.ap_sleep = true,
};

static const struct of_device_id apple_aop_of_match[] = {
	{ .compatible = "apple,s8000-aop", .data = &apple_aop_s8000_hw },
	{ .compatible = "apple,d10-aop", .data = &apple_aop_d10_hw },
	{ .compatible = "apple,t8010-aop", .data = &apple_aop_t8010_hw },
	{ .compatible = "apple,t8011-aop", .data = &apple_aop_t8011_hw },
	{ .compatible = "apple,t8015-aop", .data = &apple_aop_t8015_hw },
	{ .compatible = "apple,t8020-aop", .data = &apple_aop_t8020_hw },
	{ .compatible = "apple,t8027-aop", .data = &apple_aop_t8027_hw },
	{}
};
MODULE_DEVICE_TABLE(of, apple_aop_of_match);

static struct platform_driver apple_aop_driver = {
	.driver = {
		.name = "apple-aop",
		.of_match_table = apple_aop_of_match,
		.suppress_bind_attrs = true,
		.pm = pm_sleep_ptr(&apple_aop_pm_ops),
	},
	.probe = apple_aop_probe,
	.shutdown = apple_aop_shutdown,
};
module_platform_driver(apple_aop_driver);

MODULE_AUTHOR("Dalton Alexandre <alley.nightly_0b@icloud.com>");
MODULE_DESCRIPTION("Apple S8000 and T8010 Always-On Processor driver");
MODULE_LICENSE("Dual MIT/GPL");
