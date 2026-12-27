// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple A9 (S8003): the GFX firmware on the Rogue core's own META processor.
 *
 * The A9 has no coprocessor for its GPU firmware: Apple's firmware is a META
 * LDR image, as Imagination's is, and runs on the META inside the GT7600. The
 * host does what Apple's kext does:
 *
 *  - unpack the image into one block of GPU memory, with the bootloader's
 *    configuration (the segment MMU and the image's own register writes) at
 *    its fixed place in it;
 *  - map that block, the memory shared with the firmware ("root" and
 *    "shared": its init data, rings and control words) and the registers the
 *    firmware uses (Fender, the interrupt controller) at the firmware's
 *    addresses, in the kernel VM context: the firmware's page tables are the
 *    kernel VM's, and the image and the shared memory lie where powervr puts
 *    IMG's firmware heap;
 *  - store the Rogue registers of a META boot (reset, boot mode, page-table
 *    root, cache setup, reset release) in Fender's boot stream: Fender
 *    replays it into the core when the core is powered up;
 *  - power the core up and wait until the firmware posts its first event.
 *
 * The META slave port is not used: the firmware boots itself from the memory
 * mapped for it.
 *
 * Jobs are written as this firmware takes them, which is not the A10's way:
 * see "Jobs" below. The firmware raises its interrupt to the host through
 * the interrupt controller's software-set register, which that controller's
 * driver never clears: the host clears it itself before it reads the rings,
 * as Apple's kext does. It is taken while jobs are pending; otherwise the
 * rings are read on a timer.
 *
 * The boot sequence, the layout of the shared memory, the job records and
 * every value in them are from Berkay Kösebay's G5P driver, which runs the
 * GPU on the iPad 5 (J71t); the names of the firmware's objects are his
 * readings of Apple's kext and firmware.
 */

#include <linux/math64.h>

#include "pvr_apple.h"
#include "pvr_apple_chip.h"
#include "pvr_context.h"
#include "pvr_device.h"
#include "pvr_free_list.h"
#include "pvr_fw_meta.h"
#include "pvr_gem.h"
#include "pvr_hwrt.h"
#include "pvr_job.h"
#include "pvr_mmu.h"
#include "pvr_rogue_cr_defs.h"
#include "pvr_rogue_defs.h"
#include "pvr_rogue_meta.h"
#include "pvr_stream_defs.h"
#include "pvr_vm.h"

#include <clocksource/arm_arch_timer.h>
#include <asm/arch_timer.h>
#include <dt-bindings/interrupt-controller/apple-aic.h>
#include <crypto/sha2.h>
#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/units.h>
#include <linux/workqueue.h>
#include <linux/xarray.h>

/*
 * Fender beyond the power state. The boot stream is a list of Rogue register
 * writes, two words each; Fender runs it when the core's power state leaves 0.
 */
#define FENDER_CTRL_BOOT		0x40000000	/* as iOS sets it before a boot */
#define FENDER_STREAM_STATE		0x0010		/* cleared before the stream is stored */
#define FENDER_WAKE			0x0014
#define FENDER_WAKE_ALL			0x7		/* before every doorbell */
#define FENDER_BOOT_2010		0x2010		/* iOS's values before a boot; */
#define FENDER_BOOT_2014		0x2014		/* their meaning is not known */
#define FENDER_STREAM			0x10000
#define FENDER_STREAM_SIZE		0x200
#define FENDER_STREAM_END		0xffff0000
#define FENDER_CORE			0x20000
#define FENDER_CORE_HOLD		BIT(5)		/* keep the core in reset */

#define S8003_PERF_STATE_MAX		4
#define S8001_PERF_STATE_MAX		5

/* Rogue registers of the boot stream that powervr has no name for */
#define S8003_CR_E160			0xe160	/* takes the address of a spare page */

/* SOFT_RESET's first two values, as iOS sequences them */
#define S8003_SOFT_RESET_ALL		0x00e7fffffffffc1dull
#define S8003_SOFT_RESET_CORE		0x00e7fe071ffffc1dull
#define S8003_SLC3_SCRAMBLE		0xb42dd24b4bd22db4ull

/* The interrupt controller's registers the firmware uses, from its base */
#define AIC_TIME			0x1020
#define AIC_SW_SET			0x4000
#define AIC_SW_CLR			0x4080	/* the host clears the firmware's interrupt here */

/*
 * The firmware's GPU addresses: all in the GiB powervr's kernel VM keeps for
 * a firmware (IMG's bootloader is at the same address,
 * ROGUE_FW_BOOTLDR_DEVV_ADDR).
 */
#define S8003_IMAGE_VA			0xe1c0000000ull
#define S8003_SHARED_VA			0xe1c0200000ull
#define S8003_ROOT_VA			0xe1c3200000ull
#define S8003_PIO_VA			0xe1c4200000ull

#define S8003_IMAGE_SIZE		0x30000
/*
 * The root memory: its objects, then, in the Apple layout, the job channels
 * (pvr_apple_s8003_init()), at the same offsets from one another as in the shared
 * memory.
 */
#define S8003_ROOT_SIZE			0x14000
#define S8003_ROOT_OBJECTS_END		0x8000
#define S8003_ROOT_TA_CHANNEL		S8003_ROOT_OBJECTS_END
#define S8003_SHARED_SIZE		0x60000
#define S8003_PIO_FENDER		0x0000	/* offsets from S8003_PIO_VA */
#define S8003_PIO_AIC			0x8000
#define S8003_PIO_SIZE			0x8000	/* of each */

/* The engines' channels: pages of the shared memory, past its objects */
#define S8003_TA_CHANNEL		0x54000
#define S8003_3D_CHANNEL		0x58000
#define S8003_CU_CHANNEL		0x5b000

/*
 * The parameter manager's sets, behind the shared memory: three pages each
 * (control words with the scene's record at S8003_PM_RECORD, block list, free
 * list). As many as fit below the 3 MiB the firmware is told at
 * platform+0x77c; his driver had eight there.
 */
#define S8003_PM_SETS			12
#define S8003_PM_SET_SIZE		(3 * PVR_DEVICE_PAGE_SIZE)
#define S8003_PM_SETS_VA		(S8003_SHARED_VA + S8003_SHARED_SIZE)
/* The PM sets in the Apple layout (pvr_apple_s8003_init()): in META's uncached window */
#define S8003_PM_SETS_ROOT_VA		(S8003_ROOT_VA + SZ_1M)
#define S8003_PM_RECORD			0x80
#define S8003_PM_BLOCK_SIZE		SZ_128K	/* eight pages of the pool */
#define S8003_PM_BLOCKS_MAX		128u	/* what one page of free list holds */
/*
 * The PM's own tables for a set (macrotile array 0x80 bytes, MList 0x10000,
 * VHEAP 0x600), in the VM that uses the set, below the userspace heaps.
 */
#define S8003_PM_AUX_VA			0x101000000ull
#define S8003_PM_AUX_STRIDE		0x20000
#define S8003_PM_AUX_SIZE		(5 * PVR_DEVICE_PAGE_SIZE)

/* The firmware's slots for VMs: 0 is its own, the first ones Apple's kext keeps */
#define S8003_SLOTS			256
#define S8003_SLOT_FIRST		7
/* A slot's tag: the field whose change drops the slot's translations from the catalogue down */
#define S8003_TAG_CATALOGUE		0x00400000
#define S8003_TAG_FIRST			0x00400000
#define S8003_TAG_PARK			0x00500000

/* The unpacked image: the bootloader's configuration and what it hands over */
#define S8003_IMAGE_CONF		0x200
#define S8003_IMAGE_HANDOVER		0x3ff8	/* META addresses of INIT and CONTROL */
#define S8003_IMAGE_COREMEM		0x24000	/* core memory's contents */
#define S8003_IMAGE_COREMEM_SIZE	0x55dc
#define S8001_IMAGE_COREMEM		0x28000	/* core memory's contents (A9X) */
#define S8001_IMAGE_COREMEM_SIZE	0x5a20
#define S8003_LDR_CONF_MAX		27	/* register writes in Apple's image */

/*
 * The objects of the root and shared memory, by the number Apple's kext
 * gives each (it numbers every object twice, for its CPU and its GPU address;
 * these are the CPU-side numbers). Those without a name here are placed and
 * announced to the firmware, and left zero.
 */
enum {
	S8003_INIT		= 0x44,	/* what the firmware reads first */
	S8003_CHANNEL		= 0x47,	/* three: 0x47, 0x48, 0x49 */
	S8003_POLICY		= 0x4a,	/* the power governor's record */
	S8003_PLATFORM		= 0x4d,	/* registers, clocks, interrupt, thread */
	S8003_CONTROL		= 0x5e,
	S8003_WORK_CTL		= 0x60,	/* work rings: indices 0x60, 0x64, 0x68, */
	S8003_WORK_RING		= 0x61,	/* entries 0x61, 0x65, 0x69 */
	S8003_DC_CTL		= 0x6c,	/* device-control ring */
	S8003_DC_RING		= 0x6d,
	S8003_EVENT_CTL		= 0x70,
	S8003_LOG_CTL		= 0x71,	/* four lanes */
	S8003_STATS_CTL		= 0x72,
	S8003_TRACE_CTL		= 0x73,
	S8003_EVENTS		= 0x74,
	S8003_LOGS		= 0x75,
	S8003_STATS		= 0x76,
	S8003_TRACE		= 0x77,
	S8003_TAG_HOST		= 0x84,	/* per slot: the host's tag, */
	S8003_TAG_SEEN		= 0x85,	/* the one the firmware saw last, */
	S8003_MMU_ROOT		= 0x86,	/* the address of the page catalogue */
	S8003_OBJECTS		= 0x90,
};

/* A ring's indices: the consumer's, 16 bytes on the producer's */
#define S8003_RING_CONSUMER		0x00
#define S8003_RING_PRODUCER		0x10
#define S8003_RING_CTL_SIZE		0x20	/* one lane's */
#define S8003_EVENT_SIZE		44
#define S8003_DC_SIZE			20

/* Events: the first word */
#define S8003_EVENT_ALIVE		0
#define S8003_EVENT_STAMP		1

/* The device-control command that carries nothing, and the ring's doorbell */
#define S8003_DC_NONE			8
#define S8003_MTS_DEVICE_CONTROL	(ROGUE_CR_MTS_SCHEDULE_TASK_COUNTED | ROGUE_CR_MTS_SCHEDULE_DM_DM0)

#define S8003_ALIVE_TIMEOUT_US		3000000
#define S8003_DC_TIMEOUT_US		3000000
/*
 * The firmware posts an "alive" event each time its scheduler runs, about 290
 * a second, idle or not (measured on the iPad 5): read the rings well before
 * their 256 entries are used.
 */
#define S8003_DRAIN_MS			100

/* An image segment: META address (bit 31 clear), size, offset in the image */
struct t7000_seg {
	u32 base, size, offset;
};

struct s8003_layout {
	u32 offset[S8003_OBJECTS];
	u8 shared[S8003_OBJECTS];	/* in the shared memory, not the root */
};

/* An object of the root or shared memory and its size, in the order Apple's kext packs them */
struct s8003_object_size {
	u8 object;
	bool shared;
	u32 size;
};

struct pvr_apple_s8003;
struct s8003_vm;

/*
 * What differs between the chips that run this firmware: sizes, counts, and
 * the steps whose structure differs. The A9's values are the constants above;
 * a chip's start, jobs and VMs go through the same functions otherwise.
 */
/*
 * What differs on the A8's boot path between the A8 and the A7 (S5L8960X,
 * G6430, Apple's G3). The A7's AGXG3 runs the A8's AGXG4P code nearly
 * unchanged (16H88 kernelcaches compared function by function: object sizes,
 * image layout, init builders, boot stream, start, stop and kicks); these
 * are the differences, and the A7's power manager's.
 */
/* One PMGR store of the A8X's pre-power sequence: the word must read @old, then @val (under @mask) */
struct t7001_pmgr_store {
	u32 off, old, val, mask;
};

struct t7000_soc {
	const char *border_fw;		/* BorderColorTable: Apple's 0x800 bytes */
	u32 ps_gfx;			/* the GPU's power-state word in the PMGR */
	bool ps_domain;			/* that word is a Linux power domain's (A7) */
	u32 pll, pll_lock;		/* the GPU PLL's lock bit in the PMGR */
	bool a8_globals;		/* perf records, voltage manager, SOC_TVM (A8) */
	/*
	 * A8X: the PMGR stores that come before the GPU's power domain is
	 * switched on (in the order the bring-up module proved on the J81) and
	 * the checks around them. The driver then owns the power state (no
	 * power-domains in the node): t7000_ps_set() sets AUTO_PM_EN, bit 28.
	 */
	const struct t7001_pmgr_store *pmgr_prep;
	unsigned int nr_pmgr_prep;
	u32 pmgr_dwi;			/* the DWI domain's power state word: 0xff before the stores */
	u32 tvm_status;			/* SOC_TVM's status word: bit 0 once the enable took */

	u32 bridge_reg, bridge_val;	/* the first bridge's one store */
	bool bridges_from_dt;		/* the bridge stores are the node's apple,bridge-settings rows (A8X) */
	const u32 *platform_38;		/* PLATFORM +0x38: the CSC block, 30 words */
	const u32 *mhz, *mv;		/* the ADT's perf-states, @nr_mhz rows; @mv may be NULL */
	unsigned int nr_mhz;
	u32 perf_states;		/* the full-clock states: PLATFORM perf_hi */
	u32 perf_count;			/* PLATFORM perf_count */
	bool fence;			/* a FenceBuffer named to the firmware */
	bool slc;			/* SLC_CTRL_MISC and 0x3808 in the boot stream */
	/*
	 * The A8X's compute record (t7001_submit_compute): the A9's with the
	 * cluster mask (+0x18) and the terminate descriptor (+0x244) the 19H394
	 * firmware ran with, and the module's microsequence quirk: @cu_pad
	 * copies of the start timestamp op (more firmware path time between the
	 * CDM kick and the finish op: the unpadded sequence cut long kernels
	 * off) and a poll of RGX CLK_STATUS under @cu_wait before the finish.
	 */
	u32 cu_desc, cu_cmask, cu_wait;
	u16 cu_pad;
	/*
	 * The render channels and records in the A9's form (the A8X's firmware
	 * runs the A9's TA and 3D records and PM control words): the host
	 * watermark at S8003_CH_CTL, no +12 word in the work-ring entry, the
	 * PM pool in physically contiguous 16 KiB chunks (t7001_pool_alloc()).
	 */
	bool a9_channels;
	u64 slc_misc;			/* SLC_CTRL_MISC's boot stream value: the A8's 0x200001, the A8X's 64-bit word */
	u32 rev_major;			/* CORE_REVISION[23:16] */
	u32 chip_info[3];		/* without an ID read */
	/*
	 * The render records' chip words, from the kexts' own fillers (iOS
	 * 12.5.8: AGXG4P 0x847b858 and 0x84760fc, AGXG3 0x8770408 and
	 * 0x876aef0; the rest of both records and both microsequences is
	 * shared code, identical in the two kexts).
	 */
	u32 te_psg;			/* the TA record's +0x3c8 */
	u32 pbe_3d;			/* the 3D record's PBE register words, 16 bytes a target */
	u32 word_3d4;			/* the 3D record's +0x3d4; AGXG3 writes none */
	/*
	 * A new VM's PM pool at least, in blocks (0: a8_pm_blocks alone). Neither
	 * the A8 nor the A8X driver has a partial render or a grow inside a scene,
	 * so a scene larger than the pool stops the TA for good (a GPU hang).
	 */
	u32 pm_blocks;
};

/*
 * Where the A8-path firmware finds its boot objects. The offsets of the INIT,
 * PLATFORM and CONTROL objects change between firmware builds (the A8's AGXG4P
 * 133.6 from iOS 12.4 and the A8X's AGXG4G from iPadOS 15.8 differ), while
 * the ring layout, the events, the slots and the MMU do not. One entry per
 * known build: t7000_fw_g4p_b0 is the A8's, the only one the driver had
 * before this table.
 */
struct t7000_fw_layout {
	const char *build;		/* a short build label, for messages only */
	const u8 (*sha256)[SHA256_DIGEST_SIZE]; /* the LDR files known to have this layout */
	unsigned int nr_sha256;
	bool fallback;			/* an LDR file nobody listed gets this layout */
	/*
	 * PLATFORM's single words (flags, small constants), {offset, value};
	 * names per offset in the entry.
	 */
	const u32 (*plat_flags)[2];
	unsigned int nr_plat_flags;
	/* INIT */
	u32 init_objects;		/* the object list: CHANNEL x3, POLICY, 0x4b */
	u32 init_tail;			/* the tail: 0x4e, 0x4c, PLATFORM, TAG_SEEN, 0x4f */
	u32 init_coremem;		/* the core memory: a u32 META address, then a u64 VA */
	/* PLATFORM */
	u32 plat_border;		/* the BorderColorTable pointer */
	u32 plat_pio;			/* the PIO window table, 4 x {phys, META address, size} */
	u32 plat_chip_info;		/* three words: major class, minor class, cores; 0: none */
	u32 plat_perf_hi;		/* the highest performance state */
	u32 plat_perf_count;		/* the number of performance states */
	u32 plat_mhz;			/* the MHz table */
	u32 plat_mv;			/* the mV table; 0: none */
	u32 plat_irq;			/* the host interrupt: AIC word, bit, time offset */
	u32 plat_thread;		/* the second thread's entry: pc, then sp */
	u32 plat_fence;			/* the FenceBuffer pointer */
	u32 plat_image_va;		/* the image's VA */
	u32 plat_vm_ptr;		/* a heap VA word (DAT 0x712fab8 on the A8) */
	/* CONTROL */
	u32 ctl_temp;			/* gpu_temperature_limit */
	u32 ctl_power;			/* the power target */
	u32 ctl_floor, ctl_ceiling;	/* the floor and ceiling performance states */
	u32 ctl_tag_host, ctl_mmu_root;	/* the TAG_HOST and MMU_ROOT pointers */
};

/*
 * The A7's firmware writes at GPU VA 0xff_ffff_fff0 at boot, as context 0
 * (an MMU fault on the J71 without a page there: bank 1, tag 3); a scratch
 * page at the top of the 40-bit GPU VA space takes the write.
 */
#define A7_SCRATCH_VA			0xfffffff000ull

/* The A7's power and boot steps, at debug level */
#define a7_dbg(s, fmt, ...)							\
	do {									\
		if ((s)->v->soc && (s)->v->soc->ps_domain)			\
			dev_dbg(apple_dev((s)->apple), "A7: " fmt, ##__VA_ARGS__);	\
	} while (0)

struct s8003_variant {
	const char *name;
	const struct t7000_soc *soc;	/* the A8 path's SoC: A8 or A7 */
	const struct t7000_fw_layout *const *fws; /* the A8 path's firmware layouts, one per known LDR file */
	unsigned int nr_fws;
	u32 page_size;			/* the GPU page size the firmware's tables have */
	u32 image_size;			/* the unpacked firmware image */
	u32 root_size, shared_size;	/* the root and shared memory as mapped */
	u32 root_objects_end;		/* where the root's objects must end */
	u32 shared_objects_end;		/* where the shared memory's objects must end */
	const struct s8003_object_size *objects;
	unsigned int nr_objects;
	u32 ring_ctl_size;		/* one lane's ring indices */
	u32 log_lanes;			/* LOG lanes the host reads and discards (lane n at n * ring_ctl_size) */
	u32 slots;			/* the firmware's slots for VMs */
	u32 slot_first;			/* the first slot the host may use */
	unsigned int vm_slots;		/* a VM's slots: 2 (geometry and compute, fragment) or 1 */
	u32 channel[3];			/* the engines' channels: TA, 3D, CU offsets */
	bool channels_root;		/* the channels are in the root memory, not the shared */
	u32 root_channel[3];		/* if set, the channels' offsets in the root (the Apple layout) */
	u32 ldr_conf_count;		/* the image's register writes, if a fixed number */
	bool touch;			/* the firmware needs s8003_touch() */
	bool slc_weaved;		/* SLC3_CTRL_MISC = WEAVED_HASH, no SLC3_SCRAMBLE (A9X) */
	bool g5g;			/* 12-cluster / 3-phantom / 3-pipe 3D record (A9X) */
	const struct pvr_meta_ldr_target *ldr;

	int (*init)(struct pvr_apple *apple);
	void (*image_configure)(struct pvr_apple_s8003 *s);
	int (*prepare)(struct pvr_apple *apple);	/* last step of the probe, after every refusal: the GPU is still off */
	void (*dc_report)(struct pvr_apple *apple, u32 slot);	/* a device-control command was not taken: log the state */
	u32 jobs;			/* BIT(DRM_PVR_JOB_TYPE_*) the variant takes: 0 = every type */
	int (*map)(struct pvr_apple *apple);
	void (*unmap)(struct pvr_apple *apple);
	void (*init_build)(struct pvr_apple *apple, u32 q);
	/* s8003_init_build(): the words the chip's firmware has its own layout for (PLATFORM) */
	void (*init_chip)(struct pvr_apple *apple);
	u32 coremem, coremem_size;	/* core memory's contents in the image (s8003_init_build()) */
	/* optional: the image layout from the LDR's records instead of the A8 table (t7000_ldr_layout()) */
	int (*image_layout)(struct pvr_apple_s8003 *s, const u8 *fw, size_t fw_size);
	u32 perf_states;		/* the governor's states above 0 (s8003_init_pins()) */
	void (*channels_init)(struct pvr_apple_s8003 *s);
	int (*boot)(struct pvr_apple *apple);
	int (*release)(struct pvr_apple *apple, u32 q);
	int (*core_off)(struct pvr_apple *apple);
	void (*idle)(struct pvr_apple *apple);
	int (*doorbell)(struct pvr_apple *apple, u32 dm);
	int (*first_command)(struct pvr_apple *apple);
	void (*no_alive)(struct pvr_apple *apple);	/* instead of the stop after a boot without alive */
	int (*vm_map)(struct pvr_apple *apple, struct pvr_vm_context *vm_ctx);
	void (*vm_put)(struct pvr_apple *apple, struct s8003_vm *vm);
	void (*vm_unmap)(struct pvr_apple *apple, struct pvr_vm_context *vm_ctx);
	u32 (*engine_done)(struct pvr_apple *apple, enum pvr_apple_engine engine);
	int (*prepare_job)(struct pvr_apple *apple, struct pvr_job *job);
	int (*submit_geom)(struct pvr_apple *apple, struct s8003_vm *vm, struct pvr_job *job);
	int (*submit_frag)(struct pvr_apple *apple, struct s8003_vm *vm, struct pvr_job *job);
	int (*submit_compute)(struct pvr_apple *apple, struct s8003_vm *vm, struct pvr_job *job);
	void (*report_hang)(struct pvr_apple *apple);
	/* A fault event @e (S8003_EVENT_SIZE bytes) was posted: say what it is; optional */
	void (*event_fault)(struct pvr_apple *apple, const u8 *e);
};

static const struct t7000_fw_layout *t7000_fw_select(const struct s8003_variant *v,
						     const void *image, size_t size,
						     struct device *dev);

struct s8003_mem {
	struct pvr_gem_object *obj;
	u8 *map;
	u64 device_addr;
	size_t size;
	bool mapped;
};

/*
 * What pvr_apple.c reads from the memory shared with the firmware: the
 * engines' stamps and ring indices, GPU context 0's MMU words, the event
 * ring's indices. Where the A9's firmware keeps them is settled with its
 * commands; until then they are here, zero: nothing submitted, nothing done.
 */
struct s8003_idle {
	__le32 stamp[APPLE_ENGINES];
	__le32 producer[APPLE_ENGINES];
	__le32 frag_ring;
	__le32 frag_retired;
	__le64 mmu_root;
	__le32 mmu_gen;
	__le32 event_consumer;
	__le32 event_producer;
};

/* A PM set a VM took, and the scene in it */
struct s8003_pm {
	int set;			/* of the firmware's sets; -1: none */
	u32 blocks;			/* of the pool */
	u32 built;			/* the firmware start it was built for */
	u32 rec_seq;			/* last geometry job carrying its PM record */
	struct pvr_gem_object *pool;
	struct pvr_gem_object *aux;	/* the PM's tables, mapped in the VM */
	void *pool_map, *aux_map;
	struct pvr_gem_object *next_pool;
	void *next_pool_map;
	u32 next_blocks;
	u32 fb_high, fb_margin, fb_request;	/* last firmware feedback, in pages */
	bool shared;
	bool ready;			/* published under submit_lock and set_lock */
	const struct pvr_hwrt_data *hwrt;	/* the scene's target */
	u32 scene;			/* the firmware start the scene belongs to; 0: none */
	u32 ta_seq;			/* its geometry job */
	u32 td_seq;			/* its fragment job; 0: not submitted */
	bool clean;			/* both of its jobs were handed to the firmware */
};

/*
 * Why a job was refused (s8003_submit_error(), t7000_prepare_job()), for the
 * counters in debugfs apple_jobs. Names as printed there.
 */
enum s8003_refusal {
	S8003_REFUSED_NOT_PREPARED,	/* geometry: no region ring or PM objects */
	S8003_REFUSED_NO_GEOM,		/* fragment: its geometry job failed or was not submitted */
	S8003_REFUSED_RT,		/* the target's geometry */
	S8003_REFUSED_PM,		/* no PM set, or its pool or set not built */
	S8003_REFUSED_SLOT_WAIT,	/* the engine's record slot stayed busy */
	S8003_REFUSED_PUBLISH,		/* the firmware's ring was not ours to publish to */
	S8003_REFUSED_FILL,		/* the 3D record */
	S8003_REFUSED_PREPARE_RT,	/* at the ioctl: the target */
	S8003_REFUSED_PREPARE_SAMPLES,	/* at the ioctl: more than one sample */
	S8003_REFUSED_PREPARE_RING,	/* at the ioctl: region headers not a mirrored ring */
	S8003_REFUSED_FW_DEP,		/* firmware-held render dependency lost */
	S8003_REFUSALS
};

static const char *const s8003_refusal_name[S8003_REFUSALS] = {
	[S8003_REFUSED_NOT_PREPARED] = "not_prepared",
	[S8003_REFUSED_NO_GEOM] = "frag_no_geom",
	[S8003_REFUSED_RT] = "rt_derive",
	[S8003_REFUSED_PM] = "pm",
	[S8003_REFUSED_SLOT_WAIT] = "slot_wait",
	[S8003_REFUSED_PUBLISH] = "publish",
	[S8003_REFUSED_FILL] = "fill",
	[S8003_REFUSED_PREPARE_RT] = "prepare_rt",
	[S8003_REFUSED_PREPARE_SAMPLES] = "prepare_samples",
	[S8003_REFUSED_PREPARE_RING] = "prepare_ring",
	[S8003_REFUSED_FW_DEP] = "fw_dep",
};

struct s8003_vm;

/*
 * The A8 path's PM pool, one for every VM: the GPU holds one scene at a time
 * (a geometry job waits for the last fragment job of any VM,
 * pvr_apple_job_add_deps()) and each VM's free list names the pool's pages
 * itself, so the VMs' sets can list the same pages, as the A9's do
 * (s8003_pm_shared_get()). Counted, under submit_lock: a VM keeps the pool
 * it took, and a larger one (the stall floor, a8_pm_grow) is made for the
 * VMs that ask after it.
 */
struct t7000_pool {
	unsigned int users;
	u32 blocks;			/* 128 KiB each (32 pages) */
	u32 zeroed;			/* the firmware start it was last cleared for */
	struct s8003_vm *user;		/* the last scene's VM */
	struct pvr_gem_object *obj;	/* A7, A8 */
	u8 *map;
	struct page **chunk;		/* A8X: 16 KiB chunks (blocks x 8), physically contiguous */
	dma_addr_t *chunk_dma;
	u32 nchunks;
};

struct s8003_vm {
	struct pvr_vm_context *vm_ctx;
	/* Only ioctl preparers take this lock; the job worker never waits on it. */
	struct mutex prepare_lock;
	u32 slot[2];			/* geometry and compute, fragment; 0: none */
	u32 attached;			/* the firmware start the slots were loaded for */
	u64 used;			/* &pvr_apple_s8003.use_clock at its last job */
	struct s8003_pm pm[2];
	u32 fb_blocks;			/* pool size the firmware's feedback asked for */
	ktime_t fb_at;			/* when that feedback was last taken */

	/* The A8's: its PM set (submit_lock), its scene (rings: &pvr_hwrt_dataset.apple_rgn) */
	struct {
		struct pvr_gem_object *aux, *stack;
		u8 *aux_map, *stack_map;
		struct t7000_pool *pool;
		u32 blocks;			/* the pool's 128 KiB blocks (32 pages each) */
		u32 want;			/* blocks the feedback or a stall asked for */
		struct t7000_pool *next_pool;	/* @want blocks, taken at a geometry job */
		u32 built;			/* the firmware start the set was built for */
		bool open;			/* a geometry job waits for its fragment job */
		const struct pvr_hwrt_data *hwrt;
		u32 ta_seq;
		u64 rgn_addr;			/* the scene's region-header slice */
	} t7000;
};

/*
 * An A8 engine's jobs, phase by phase, in us (debugfs apple_jobs "a8 <engine>
 * phases"), over the jobs whose firmware timestamps were usable, so that
 * host + wait + run + tail = total for each job: from the chip's submit to
 * the fence's signal. Inside host: the PM pool's feedback and build
 * (geometry), the wait for the engine's record slot, the wait for the work
 * ring's slot. Inside wait (doorbell to the firmware's start of the work):
 * the doorbells that found the GPU awake and those that found Fender in
 * state 0 (powered down, woken by the doorbell); a fragment job kicked
 * before its geometry job's end instead: its wait for that end and the
 * firmware's hand-off from there to the 3D's start. Inside tail (the
 * firmware's end to the signal): ended by a check that the firmware's
 * interrupt led to (end to interrupt, interrupt to signal), or by a check
 * without one (the backup poll or a re-check).
 */
struct t7000_phases {
	struct pvr_apple_stat total, host, wait, run, tail;
	struct pvr_apple_stat pm, slot, ring;
	struct pvr_apple_stat wait_awake, wait_woke, ta_wait, ta_to_3d;
	struct pvr_apple_stat end_to_irq, irq_to_signal, end_to_check;
	/* the firmware's stamped start (+8): none, or more than 2 us from end - result */
	u64 start_stamp_none, start_stamp_off;
};

struct pvr_apple_s8003 {
	struct pvr_apple *apple;
	const struct s8003_variant *v;
	bool ch_root;			/* the channels are in the root memory: META's uncached window */
	u64 pm_sets_va;			/* where the PM sets are mapped, in every VM */
	const struct t7000_fw_layout *fwlay;	/* the A8 path's layout for the LDR file loaded (t7000_fw_select()) */
	struct delayed_work drain_work;	/* reads the rings while the firmware runs */
	struct mutex event_lock;	/* the rings the firmware posts to */
	ktime_t touched;		/* s8003_touch() */
	bool failed;			/* its rings' indices are not ours any more */
	bool stamped;			/* it posted a job's stamp since events() last looked */

	/*
	 * Per VM (struct s8003_vm, by its VM context) and per start of the
	 * firmware: @gen counts the starts, and what the firmware was told
	 * for an earlier one is told again.
	 */
	struct xarray vms;
	u32 gen;
	spinlock_t tag_lock;		/* @tag and the host's tags in the shared memory */
	u32 tag[S8003_SLOTS];		/* 0: slot not loaded */
	u64 tag_steps_past;		/* cached or zero tags skipped, under tag_lock */
	DECLARE_BITMAP(loading, S8003_SLOTS);	/* tag held until DC_SLOT completes */
	DECLARE_BITMAP(bump_pending, S8003_SLOTS); /* flush deferred while loading */
	DECLARE_BITMAP(slots, S8003_SLOTS);
	DECLARE_BITMAP(parked, S8003_SLOTS);	/* left on @park_vm's tables */
	u32 next_slot;
	u64 use_clock;			/* one tick per job submitted; submit_lock */
	spinlock_t set_lock;		/* @sets, @next_set, @pm_scene2, &s8003_pm.set */
	DECLARE_BITMAP(sets, S8003_PM_SETS);
	u32 next_set;
	unsigned int pm_scene2;		/* VMs holding a second set */
	atomic64_t pm_pool_bytes;	/* bytes in live PM pool objects */
	struct mutex pm_shared_lock;	/* creating pm_shared[], @t7000_pool */
	struct {
		struct pvr_gem_object *obj;
		void *map;
		u32 zeroed;		/* the firmware start it was last zeroed for */
		const struct s8003_pm *user;	/* last scene's set; submit_lock */
	} pm_shared[2];
	u32 pm_shared_count;
	struct t7000_pool *t7000_pool;	/* the pool a VM takes now; submit_lock */
	atomic64_t pm_guard_waits;
	/*
	 * Which sets the firmware may be writing, for s8003_touch(): per set
	 * the last geometry and fragment job on it (0: none this start), and
	 * the sets of the VMs that submitted the last two scenes. Written
	 * under submit_lock, read without it.
	 */
	u32 set_geom[S8003_PM_SETS];
	u32 set_frag[S8003_PM_SETS];
	unsigned long wb_sets;
	struct s8003_vm *pm_last, *pm_prev; /* last two scenes for cache-line reads */
	u64 gpu_ticks[2], gpu_jobs[2], gpu_zero[2]; /* retired TA/3D phase times */
	u64 fw_dep_geom, fw_dep_frag, fw_dep_frag_ring, fw_dep_cpu, pm_records;
	struct pvr_apple_fw_deps fw_deps; /* resolved under submit_lock for current submit */
	/*
	 * A9 per-phase firmware timestamps (debugfs apple_jobs), shared memory
	 * only: @a9_kick, @a9_ta_dep and @a9_frag_ta are written at submit
	 * under submit_lock (indexed by seq parity, before publishing the ring
	 * producer index) and read in s8003_job_retired() under fence_lock.
	 * The phase stats and end caches below are under fence_lock.
	 */
	u64 a9_kick[2][2];		/* [frag][seq & 1], arch counter ticks */
	u32 a9_ta_dep[2];		/* [seq & 1], geometry job's df (0 if none) */
	u32 a9_frag_ta[2];		/* [seq & 1], fragment job's wait_seq */
	u64 a9_ta_end[4];		/* [seq & 3], retired TA end ticks */
	u32 a9_ta_end_seq[4];
	u64 a9_frag_end[4];		/* [seq & 3], retired 3D end ticks */
	u32 a9_frag_end_seq[4];
	struct t7000_phases a9_ph[2];	/* [0] geometry, [1] fragment */
	struct pvr_apple_stat a9_dep_to_start;	/* geometry h2: dep 3D end -> TA start */
	u64 a9_end_w0[2], a9_end_w1[2];
	u64 a9_raw_bad[2], a9_skipped[2];
	u8 a9_raw_logged[2], a9_bad_logged[2];
	struct pvr_vm_context *park_vm;	/* maps what every VM maps, nothing else */

	/* Bus addresses the firmware is told: its registers' and ours */
	phys_addr_t fender_phys;
	phys_addr_t rgx_phys;
	phys_addr_t aic_phys;
	u32 irq;			/* the firmware's interrupt to the host, as the AIC numbers it */
	void __iomem *aic_sw_clr;	/* its word of the AIC's software-clear registers */

	struct s8003_layout layout;
	u8 *image;			/* the unpacked image, as the bootloader finds it */
	u32 image_size;			/* v->image_size, or the LDR's (t7000_ldr_layout()) */
	u32 coremem, coremem_size;	/* v->coremem/_size, or the LDR's */
	const struct t7000_seg *segs;	/* the A8 path's segments: t7000_segments[] or @ldr_segs */
	struct t7000_seg ldr_segs[4];
	u32 conf[S8003_LDR_CONF_MAX][2];
	u32 conf_count;
	u32 thread_sp;
	u32 thread_pc;

	struct s8003_mem fw;		/* the image the firmware runs in */
	struct s8003_mem root;
	struct s8003_mem shared;
	struct s8003_mem pmsets;
	struct s8003_mem zero;		/* at GPU address 0 */
	struct pvr_gem_object *spare;
	bool pio_mapped;

	/* The A8's (T7000_*) */
	void __iomem *pmgr;		/* the power manager: GPU power state, PLL5 */
	void __iomem *bridges;		/* the GPU's two bus bridges */
	u32 (*bridge_set)[2];		/* A8X: the node's {offset, value} bridge stores */
	unsigned int nr_bridge_set;
	u8 *border;			/* BorderColorTable's contents (firmware file) */
	u32 chip_info[3];		/* PLATFORM +0x300..+0x308, from the core's ID */
	u32 mhz[7], mv[7];		/* PLATFORM +0x314, +0x354: the performance rows */
	struct s8003_mem hwobj[4];	/* the hardware objects at 0x8_00000000 */
	struct s8003_mem a7_scratch;	/* the A7's: GPU VA 0xff_ffff_f000 */
	bool t7000_pio_mapped;
	bool stuck;			/* Fender stayed busy: the GPU is left alone */
	u32 t7000_trace;		/* the records' trace ID, one per job */

	struct s8003_idle idle;

	/* The A8: the smallest PM pool a stall taught; the VM of the last geometry job */
	u32 t7000_pm_floor;
	struct s8003_vm *t7000_geom_vm;
	struct s8003_vm *t7000_frag_vm;	/* the last fragment record's VM (submit_lock) */
	u32 t7000_named[2][2];		/* [frag]: the slot its last record names, the one before */
	bool t7000_mmu_arm;		/* a lockup event came from the MMU-fault arm */
	/*
	 * The A8's job timeline (debugfs apple_jobs), per engine: the system
	 * counter at the doorbell; the firmware's own timestamps of the job
	 * (start, end), read once when the job retires; under fence_lock.
	 */
	u64 t7000_kick[APPLE_ENGINES];
	struct pvr_apple_stat t7000_fw_wait_us[APPLE_ENGINES], t7000_fw_run_us[APPLE_ENGINES];
	struct pvr_apple_stat t7000_fw_tail_us[APPLE_ENGINES];
	u64 t7000_fw_bad[APPLE_ENGINES], t7000_pm_builds;
	/*
	 * Where each job's time goes (t7000_phases()), in system counter ticks:
	 * set at submit under submit_lock (the A8 has one job per engine with
	 * the firmware, and an engine's next job is submitted only after this
	 * one retired), read when it retires under fence_lock. The geometry
	 * job's firmware end, for the hand-off to its fragment job.
	 */
	u64 t7000_submit_at[APPLE_ENGINES];
	u32 t7000_pm_ticks[APPLE_ENGINES], t7000_slot_ticks[APPLE_ENGINES];
	u32 t7000_ring_ticks[APPLE_ENGINES];
	bool t7000_kick_woke[APPLE_ENGINES];
	u32 t7000_geom_end;
	struct t7000_phases t7000_ph[APPLE_ENGINES];
	/* The 3D record the last fragment job was written to (T7000_RCH_W or T7000_RCH1_W) */
	u32 t7000_frag_w;
	/*
	 * The compute record a job of each parity was written to (S8003_CH_W or
	 * T7000_CU_W1); how often the job before a compute job showed its
	 * finish stamp but not yet its mirror stamp when the new job's submit
	 * saw it done (the firmware still retiring it: one record would have
	 * been rewritten under it), and the longest wait for a mirror stamp.
	 */
	u32 t7000_cu_w[2];
	u64 t7000_cu_mirror_behind, t7000_cu_mirror_wait_max_us;
	/*
	 * The A8's firmware interrupts by what the check that took each one
	 * found (t7000_irq_checked()): its job, or nothing after a poll had
	 * retired a job since the previous interrupt, or nothing with a stamp
	 * event posted, or with only log/statistics/trace entries, or with
	 * nothing new at all; under fence_lock.
	 */
	u64 t7000_irq_found, t7000_irq_polled, t7000_irq_stamp_event, t7000_irq_rings, t7000_irq_none;
	/* stamp events posted and jobs retired (statistics), their difference (kept) */
	u64 t7000_stamp_events, t7000_jobs_retired;
	s64 t7000_ev_lead;
	u32 t7000_ev_cursor, t7000_ev_gen;	/* the next event to count, for start @t7000_ev_gen */

	/* Statistics (debugfs apple_jobs): live per-VM states and A8 PM objects, doorbells */
	atomic_t vms_live, pm_objs_live;
	atomic64_t doorbells, doorbell_wakes, doorbell_pll_unlocked, doorbell_refused;
	atomic64_t refused[S8003_REFUSALS];	/* jobs refused, by reason */
	bool bif_read;			/* t7000_report_fault() read the fault registers */
};

static void put32(u8 *p, u32 value)
{
	put_unaligned_le32(value, p);
}

static void put64(u8 *p, u64 value)
{
	put_unaligned_le64(value, p);
}

/*
 * The firmware's 32-bit address of a GPU address in its GiB. The root memory
 * is reached through META's uncached range, the rest through its cached one.
 */
static u32 s8003_meta_addr(u64 va)
{
	u32 range = va >= S8003_ROOT_VA && va < S8003_ROOT_VA + SZ_16M ? 0x40000000 : 0xc0000000;

	return (lower_32_bits(va) + 0x40000000) | range;
}

/* The A9's objects, as Apple's kext packs them */
static const struct s8003_object_size s8003_objects_a9[] = {
	{ S8003_INIT, false, 0x1490 },
	{ S8003_CHANNEL, false, 0x990 },
	{ S8003_CHANNEL + 1, false, 0x8e0 },
	{ S8003_CHANNEL + 2, false, 0x8c0 },
	{ S8003_POLICY, false, 0x938 },
	{ 0x4b, false, 0x28 },
	{ 0x4c, false, 8 },
	{ S8003_PLATFORM, false, 0x78c },
	{ 0x4e, false, 0x84 },
	{ S8003_CONTROL, true, 0x2058 },
	{ S8003_EVENT_CTL, true, S8003_RING_CTL_SIZE },
	{ S8003_LOG_CTL, true, 4 * S8003_RING_CTL_SIZE },
	{ S8003_STATS_CTL, true, S8003_RING_CTL_SIZE },
	{ S8003_TRACE_CTL, true, S8003_RING_CTL_SIZE },
	{ S8003_EVENTS, true, 0x2c00 },
	{ S8003_LOGS, true, 0xb000 },
	{ 0x4f, true, 0x36000 },
	{ S8003_STATS, true, 0x2c00 },
	{ S8003_TRACE, true, 0x2400 },
	{ S8003_DC_CTL, true, S8003_RING_CTL_SIZE },
	{ S8003_DC_RING, true, 0x1400 },
	{ S8003_WORK_CTL, true, S8003_RING_CTL_SIZE },
	{ S8003_WORK_CTL + 4, true, S8003_RING_CTL_SIZE },
	{ S8003_WORK_CTL + 8, true, S8003_RING_CTL_SIZE },
	{ S8003_WORK_RING, true, 0x1400 },
	{ S8003_WORK_RING + 4, true, 0x1400 },
	{ S8003_WORK_RING + 8, true, 0x1400 },
	{ 0x5c, true, 8 },
	{ 0x85, true, 0x400 },
	{ 0x84, true, 0x400 },
	{ S8003_MMU_ROOT, true, 0x800 },
};

/* Apple's kext packs each group in the variant's order, every object on 64 bytes. */
static int s8003_layout_plan(const struct s8003_variant *v, struct s8003_layout *layout)
{
	const struct s8003_object_size *objects = v->objects;
	u32 used[2] = {};
	unsigned int i;

	for (i = 0; i < v->nr_objects; i++) {
		u32 offset = ALIGN(used[objects[i].shared], 64);

		layout->offset[objects[i].object] = offset;
		layout->shared[objects[i].object] = objects[i].shared;
		used[objects[i].shared] = offset + objects[i].size;
	}
	return used[0] <= v->root_objects_end && used[1] <= v->shared_objects_end ? 0 : -EINVAL;
}

static u64 s8003_object_va(const struct s8003_layout *layout, u32 object)
{
	return (layout->shared[object] ? S8003_SHARED_VA : S8003_ROOT_VA) + layout->offset[object];
}

static u32 s8003_object_addr(const struct s8003_layout *layout, u32 object)
{
	return s8003_meta_addr(s8003_object_va(layout, object));
}

static u8 *s8003_object(struct pvr_apple_s8003 *s, u32 object)
{
	return (s->layout.shared[object] ? s->shared.map : s->root.map) + s->layout.offset[object];
}

/*
 * Where the image's sections go in the unpacked image, as Apple's kext lays
 * them out. The local and core memory ranges are not zeroed here: the
 * bootloader does that.
 */
static int s8003_ldr_mem_sections(struct pvr_apple_s8003 *s, u32 addr, u32 size, bool zero,
				  void **write_addr, const struct t7000_seg *sections,
				  unsigned int nr_sections)
{
	unsigned int i;

	if (zero && addr >= 0x80000000 && addr < 0x88000000) {
		*write_addr = NULL;
		return 0;
	}
	for (i = 0; i < nr_sections; i++) {
		if (addr >= sections[i].base && size <= sections[i].size &&
		    addr - sections[i].base <= sections[i].size - size) {
			*write_addr = s->image + sections[i].offset + addr - sections[i].base;
			return 0;
		}
	}
	return -EINVAL;
}

static int s8003_ldr_mem(void *data, u32 addr, u32 size, bool zero, void **write_addr)
{
	static const struct t7000_seg sections[] = {
		{ 0x10000000, 0x18000, 0x04000 },
		{ 0x20000000, 0x04000, 0x1c000 },
		{ 0xc0000000, 0x04000, 0x00000 },
		{ 0xe0001000, 0x04000, 0x20000 },
		{ 0x80000080, S8003_IMAGE_COREMEM_SIZE, S8003_IMAGE_COREMEM },
	};

	return s8003_ldr_mem_sections(data, addr, size, zero, write_addr,
				      sections, ARRAY_SIZE(sections));
}

/* A9X (G5G): segment 0 needs 0x1c000 bytes (7x16 KiB pages), shifting later slots by +0x4000. */
static int s8001_ldr_mem(void *data, u32 addr, u32 size, bool zero, void **write_addr)
{
	static const struct t7000_seg sections[] = {
		{ 0x10000000, 0x1c000, 0x04000 },
		{ 0x20000000, 0x04000, 0x20000 },
		{ 0xc0000000, 0x04000, 0x00000 },
		{ 0xe0001000, 0x04000, 0x24000 },
		{ 0x80000080, S8001_IMAGE_COREMEM_SIZE, S8001_IMAGE_COREMEM },
	};

	return s8003_ldr_mem_sections(data, addr, size, zero, write_addr,
				      sections, ARRAY_SIZE(sections));
}

static int s8003_ldr_config(void *data, u32 reg, u32 value)
{
	struct pvr_apple_s8003 *s = data;

	if (s->conf_count == S8003_LDR_CONF_MAX)
		return -EINVAL;
	s->conf[s->conf_count][0] = reg;
	s->conf[s->conf_count][1] = value;
	s->conf_count++;
	return 0;
}

/* The one thread the image starts: its number, stack pointer and entry */
static int s8003_ldr_start_threads(void *data, const u32 *words, u32 count)
{
	struct pvr_apple_s8003 *s = data;

	if (count < 3 || s->thread_pc)
		return -EINVAL;
	s->thread_sp = words[1];
	s->thread_pc = words[2];
	return 0;
}

/*
 * The bootloader's configuration: the segment MMU's view of the image (code,
 * data, the bootloader itself, one more data range), the image's own register
 * writes, and where the bootloader finds the addresses of INIT and CONTROL.
 */
static void s8003_image_configure_segs(struct pvr_apple_s8003 *s,
				       const struct t7000_seg segments[4])
{
	u8 *conf = s->image + S8003_IMAGE_CONF;
	unsigned int i;

	for (i = 0; i < 4; i++) {
		u64 out = S8003_IMAGE_VA + segments[i].offset;

		/* The bootloader runs in segment 2: only its cache policy is set */
		if (i == 2) {
			out |= ROGUE_FW_SEGMMU_OUTADDR_TOP_VIVT_SLC_UNCACHED(0);
			put32(conf, META_CR_MMCU_SEGMENT_N_OUTA1(i));
			put32(conf + 4, upper_32_bits(out));
			conf += 8;
			continue;
		}
		out |= ROGUE_FW_SEGMMU_OUTADDR_TOP_VIVT_SLC_CACHED(0);
		put32(conf, META_CR_MMCU_SEGMENT_N_BASE(i));
		put32(conf + 4, segments[i].base | ROGUE_FW_SEGMMU_ALLTHRS_WRITEABLE);
		put32(conf + 8, META_CR_MMCU_SEGMENT_N_LIMIT(i));
		put32(conf + 12, segments[i].size - 1);
		put32(conf + 16, META_CR_MMCU_SEGMENT_N_OUTA0(i));
		put32(conf + 20, lower_32_bits(out));
		put32(conf + 24, META_CR_MMCU_SEGMENT_N_OUTA1(i));
		put32(conf + 28, upper_32_bits(out));
		conf += 32;
	}
	for (i = 0; i < s->conf_count; i++, conf += 8) {
		put32(conf, s->conf[i][0]);
		put32(conf + 4, s->conf[i][1]);
	}
	put64(conf, 0);
	put32(conf + 8, s8003_meta_addr(S8003_IMAGE_VA + S8003_IMAGE_HANDOVER));
	put32(s->image + S8003_IMAGE_HANDOVER, s8003_object_addr(&s->layout, S8003_INIT));
	put32(s->image + S8003_IMAGE_HANDOVER + 4, s8003_object_addr(&s->layout, S8003_CONTROL));
}

static void s8003_image_configure(struct pvr_apple_s8003 *s)
{
	static const struct t7000_seg segments[4] = {
		{ 0x10000000, 0x18000, 0x04000 },
		{ 0x20000000, 0x04000, 0x1c000 },
		{ 0x40000000, 0x04000, 0x00000 },
		{ 0x60001000, 0x04000, 0x20000 },
	};

	s8003_image_configure_segs(s, segments);
}

static void s8001_image_configure(struct pvr_apple_s8003 *s)
{
	static const struct t7000_seg segments[4] = {
		{ 0x10000000, 0x1c000, 0x04000 },
		{ 0x20000000, 0x04000, 0x20000 },
		{ 0x40000000, 0x04000, 0x00000 },
		{ 0x60001000, 0x04000, 0x24000 },
	};

	s8003_image_configure_segs(s, segments);
}

/*
 * The GPU's performance states for the firmware's governor: its clock table
 * (MHz per Fender power state, iOS's on the iPad 5) and limits that pin the
 * governor to state @q, the state the core is powered up in. Pinned, it never
 * changes the state and never powers the core off while idle: the host does
 * that (runtime PM).
 */
static const u32 s8003_mhz[] = { 0, 340, 474, 550, 723 };
static const u32 s8001_mhz[] = { 0, 360, 520, 650, 723, 804 };

static void s8003_init_pins(struct pvr_apple_s8003 *s, u32 q)
{
	u8 *control = s8003_object(s, S8003_CONTROL);
	u8 *policy = s8003_object(s, S8003_POLICY);
	u32 top = 100 * s->v->perf_states, pin = 100 * q;

	put32(control + 0x1028, 3348);		/* power envelope, mW */
	put32(control + 0x102c, pin);		/* floor */
	put32(control + 0x1030, top);
	put32(control + 0x1038, top);		/* overrides of the governor's limits */
	put32(control + 0x1040, pin);
	put32(policy + 0x688, top);
	put32(policy + 0x68c, top);
	put32(policy + 0x6f0, pin);
	put32(policy + 0x6f4, pin);
	/*
	 * Above state 1 the governor's record starts as it would leave it for
	 * this target: the firmware's first sample then finds the core in the
	 * state it wants.
	 */
	if (q > 1) {
		put64(policy + 0x28, (u64)q << 32 | q);
		put32(policy + 0x30, 0);
		put32(policy + 8, 0);
	}
}

/* Common A9/A9X PLATFORM setup, clock table and CONTROL +0x104c */
static void s8003_init_platform(struct pvr_apple *apple, u32 major, u32 minor,
				u32 clusters, const u32 *mhz, unsigned int nr_mhz)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	const struct {
		u64 phys;
		u32 addr;
		u32 size;
	} pio[] = {
		{ s->fender_phys, s8003_meta_addr(S8003_PIO_VA + S8003_PIO_FENDER), 0x5000 },
		{ s->aic_phys, s8003_meta_addr(S8003_PIO_VA + S8003_PIO_AIC), 0x4000 },
		{ s->aic_phys + AIC_SW_SET,
		  s8003_meta_addr(S8003_PIO_VA + S8003_PIO_AIC + AIC_SW_SET), 0x4000 },
		{ s->rgx_phys, 0, 0x20000 },
	};
	u8 *platform = s8003_object(s, S8003_PLATFORM);
	unsigned int i;

	put64(platform, 0x600000000ull);
	put64(platform + 8, 0xffc00000);
	/* What PDS and USC code addresses are relative to: powervr's code heaps */
	put64(platform + 0x10, PVR_APPLE_PDSCODEDATA_HEAP_BASE);
	put64(platform + 0x18, PVR_APPLE_USCCODE_HEAP_BASE);
	for (i = 0; i < ARRAY_SIZE(pio); i++) {
		u8 *entry = platform + 0x630 + 16 * i;

		put64(entry, pio[i].phys);
		put32(entry + 8, pio[i].addr);
		put32(entry + 12, pio[i].size);
	}
	put32(platform + 0x6c0, 1);
	put32(platform + 0x6c8, 1);
	put64(platform + 0x6d8, 0x100000000ull);
	put32(platform + 0x6e0, 1);
	put32(platform + 0x6e4, 1);
	put32(platform + 0x704, major);
	put32(platform + 0x708, minor);
	put32(platform + 0x70c, clusters);
	/* The interrupt to the host: its word and bit among the AIC's software sets */
	put32(platform + 0x758, 4 * (s->irq / 32));
	put32(platform + 0x75c, BIT(s->irq % 32));
	put32(platform + 0x760, AIC_TIME);
	put32(platform + 0x764, s->thread_pc);
	put32(platform + 0x768, s->thread_sp);
	put64(platform + 0x774, S8003_IMAGE_VA);
	put64(platform + 0x77c, 0x300000);
	/* +0x784: what the firmware adds to the AIC's time; Linux counts from it */
	put32(platform + 0x710, nr_mhz - 1);
	put32(platform + 0x714, nr_mhz);
	for (i = 0; i < nr_mhz; i++)
		put32(platform + 0x718 + 4 * i, mhz[i]);

	put32(s8003_object(s, S8003_CONTROL) + 0x104c, 1);
}

/* The A9's PLATFORM: revision (15) -> 1, 5, and its 6 clusters */
static void s8003_init_chip(struct pvr_apple *apple)
{
	s8003_init_platform(apple, 1, 5, 6, s8003_mhz, ARRAY_SIZE(s8003_mhz));
}

/* The A9X's PLATFORM: G5G B0 (revision 13) -> 2, 3, and its 12 clusters */
static void s8001_init_chip(struct pvr_apple *apple)
{
	struct device *dev = apple_dev(apple);
	u32 mhz[ARRAY_SIZE(s8001_mhz)];
	unsigned int level;

	memcpy(mhz, s8001_mhz, sizeof(mhz));
	if (dev_pm_opp_get_opp_count(dev) > 0) {
		for (level = 1; level < ARRAY_SIZE(mhz); level++) {
			struct dev_pm_opp *opp = dev_pm_opp_find_level_exact(dev, level);

			if (!IS_ERR(opp)) {
				mhz[level] = dev_pm_opp_get_freq(opp) / HZ_PER_MHZ;
				dev_pm_opp_put(opp);
			}
		}
	}
	s8003_init_platform(apple, 2, 3, 12, mhz, ARRAY_SIZE(mhz));
}

/*
 * The root and shared memory as the firmware finds it when it starts: where
 * its objects are, the registers it may use, the interrupt it raises, its
 * thread, and empty rings. What Apple's kext fills from the platform's power
 * policy beyond s8003_init_pins() stays zero.
 */
static void s8003_init_build(struct pvr_apple *apple, u32 q)
{
	static const u8 rings[] = {
		S8003_WORK_CTL, S8003_WORK_RING, S8003_WORK_CTL + 4, S8003_WORK_RING + 4,
		S8003_WORK_CTL + 8, S8003_WORK_RING + 8, S8003_DC_CTL, S8003_DC_RING,
		S8003_EVENT_CTL, S8003_EVENTS, S8003_LOG_CTL, S8003_LOGS,
		S8003_STATS_CTL, S8003_STATS, S8003_TRACE_CTL, S8003_TRACE,
	};
	static const u8 objects[] = {
		S8003_CHANNEL, S8003_CHANNEL + 1, S8003_CHANNEL + 2, S8003_POLICY, 0x4b,
	};
	static const u8 tail[] = { 0x4e, 0x4c, S8003_PLATFORM, 0x85, 0x4f };
	struct pvr_apple_s8003 *s = apple->chip_data;
	const struct s8003_variant *v = s->v;
	const struct s8003_layout *layout = &s->layout;
	u8 *init, *policy, *control;
	u64 now = arch_timer_read_counter();
	unsigned int i;

	memset(s->root.map, 0, v->root_size);
	memset(s->shared.map, 0, v->shared_size);
	init = s8003_object(s, S8003_INIT);
	policy = s8003_object(s, S8003_POLICY);
	control = s8003_object(s, S8003_CONTROL);

	for (i = 0; i < ARRAY_SIZE(rings); i++)
		put32(init + 4 * i, s8003_object_addr(layout, rings[i]));
	for (i = 0; i < ARRAY_SIZE(objects); i++)
		put32(init + 0x64 + 4 * i, s8003_object_addr(layout, objects[i]));
	for (i = 0; i < ARRAY_SIZE(tail); i++)
		put32(init + 0x44c + 4 * i, s8003_object_addr(layout, tail[i]));
	for (i = 0; i < 3; i++) {
		u8 *channel = s8003_object(s, S8003_CHANNEL + i);
		u32 addr = s8003_object_addr(layout, S8003_CHANNEL + i);

		put32(channel + 4, addr);
		put32(channel + 12, addr + 8);
	}
	put32(s8003_object(s, S8003_CHANNEL + 1) + 0x778, 0xffffffff);
	/* Core memory's contents: uncached address, GPU address, size */
	put32(init + 0x480,
	      (lower_32_bits(S8003_IMAGE_VA + s->coremem) + 0x40000000) | 0x40000000);
	put64(init + 0x484, S8003_IMAGE_VA + s->coremem);
	put32(init + 0x48c, s->coremem_size);

	put64(policy + 8, 0x400000000ull);
	put64(policy + 0x10, 0x3f800000);
	put64(policy + 0x28, 0x100000001ull);
	put32(policy + 0x38, 100);
	put64(policy + 0x8f8, now);		/* the governor's last sample */

	put32(control + 0x24, 0x78);
	put32(control + 0x30, 1);
	put32(control + 0x1044, s8003_object_addr(layout, 0x84));
	put32(control + 0x1048, s8003_object_addr(layout, S8003_MMU_ROOT));
	put64(s8003_object(s, S8003_MMU_ROOT),
	      pvr_vm_get_page_table_root_addr(apple->pvr_dev->kernel_vm_ctx));

	s8003_init_pins(s, q);
	v->init_chip(apple);
}

static void s8003_mem_fini(struct pvr_apple *apple, struct s8003_mem *mem)
{
	if (!mem->obj)
		return;
	if (mem->mapped)
		pvr_vm_unmap_obj(apple->pvr_dev->kernel_vm_ctx, mem->obj, mem->device_addr,
				 mem->size);
	if (mem->map)
		pvr_gem_object_vunmap(mem->obj);
	pvr_gem_object_put(mem->obj);
	memset(mem, 0, sizeof(*mem));
}

static int s8003_mem_init(struct pvr_apple *apple, struct s8003_mem *mem, u64 device_addr,
			  size_t size, u64 flags)
{
	int err;

	mem->obj = pvr_gem_object_create(apple->pvr_dev, size, flags);
	if (IS_ERR(mem->obj)) {
		err = PTR_ERR(mem->obj);
		mem->obj = NULL;
		return err;
	}
	mem->size = size;
	mem->map = pvr_gem_object_vmap(mem->obj);
	if (IS_ERR(mem->map)) {
		err = PTR_ERR(mem->map);
		mem->map = NULL;
		goto err_fini;
	}
	err = pvr_vm_map(apple->pvr_dev->kernel_vm_ctx, mem->obj, 0, device_addr, size);
	if (err)
		goto err_fini;
	mem->device_addr = device_addr;
	mem->mapped = true;
	return 0;

err_fini:
	s8003_mem_fini(apple, mem);
	return err;
}

/* The registers' windows in the kernel VM */
static void s8003_unmap(struct pvr_apple *apple)
{
	struct pvr_vm_context *vm_ctx = apple->pvr_dev->kernel_vm_ctx;
	struct pvr_apple_s8003 *s = apple->chip_data;

	if (s->pio_mapped) {
		pvr_vm_unmap_io(vm_ctx, S8003_PIO_VA + S8003_PIO_FENDER, S8003_PIO_SIZE);
		pvr_vm_unmap_io(vm_ctx, S8003_PIO_VA + S8003_PIO_AIC, S8003_PIO_SIZE);
		s->pio_mapped = false;
	}
}

static void pvr_apple_s8003_fini(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	unsigned int i;

	/* A firmware left running keeps its memory (t7000_stuck()) */
	if (s->stuck)
		return;
	s->v->unmap(apple);
	if (s->park_vm) {
		pvr_vm_context_put(s->park_vm);
		s->park_vm = NULL;
	}
	s8003_mem_fini(apple, &s->zero);
	for (i = 0; i < ARRAY_SIZE(s->pm_shared); i++) {
		struct pvr_gem_object *obj = s->pm_shared[i].obj;

		if (!obj)
			continue;
		atomic64_sub(pvr_gem_object_size(obj), &s->pm_pool_bytes);
		pvr_gem_object_vunmap(obj);
		pvr_gem_object_put(obj);
		s->pm_shared[i].obj = NULL;
	}
	WRITE_ONCE(s->pm_shared_count, 0);
	s8003_mem_fini(apple, &s->pmsets);
	s8003_mem_fini(apple, &s->shared);
	s8003_mem_fini(apple, &s->root);
	s8003_mem_fini(apple, &s->fw);
	if (s->spare) {
		pvr_gem_object_put(s->spare);
		s->spare = NULL;
	}
}

/*
 * The firmware's memory and registers in the kernel VM. Everything is for the
 * firmware only (PM/firmware protect): the image, the root and shared memory
 * cache coherent as Apple's kext maps them, the registers past the cache.
 * One plain zeroed page lies at address 0, which nothing else maps there: an
 * access the firmware's context makes at 0 while it starts lands in it
 * instead of faulting (iOS can map a dummy page for every unmapped address).
 */
static int s8003_map(struct pvr_apple *apple)
{
	struct pvr_vm_context *vm_ctx = apple->pvr_dev->kernel_vm_ctx;
	struct pvr_apple_s8003 *s = apple->chip_data;
	int err;

	err = s8003_mem_init(apple, &s->fw, S8003_IMAGE_VA, S8003_IMAGE_SIZE,
			     DRM_PVR_BO_PM_FW_PROTECT);
	if (!err)
		err = s8003_mem_init(apple, &s->root, S8003_ROOT_VA, S8003_ROOT_SIZE,
				     DRM_PVR_BO_PM_FW_PROTECT | PVR_BO_DEVICE_CACHE_COHERENT);
	if (!err)
		err = s8003_mem_init(apple, &s->shared, S8003_SHARED_VA, S8003_SHARED_SIZE,
				     DRM_PVR_BO_PM_FW_PROTECT | PVR_BO_DEVICE_CACHE_COHERENT);
	if (!err)
		err = s8003_mem_init(apple, &s->pmsets, s->pm_sets_va,
				     S8003_PM_SETS * S8003_PM_SET_SIZE,
				     DRM_PVR_BO_PM_FW_PROTECT | PVR_BO_DEVICE_CACHE_COHERENT);
	if (!err)
		err = s8003_mem_init(apple, &s->zero, 0, PVR_DEVICE_PAGE_SIZE,
				     PVR_BO_FW_FLAGS_DEVICE_CACHED);
	if (!err) {
		s->spare = pvr_gem_object_create(apple->pvr_dev, PVR_DEVICE_PAGE_SIZE,
						 PVR_BO_FW_FLAGS_DEVICE_CACHED);
		if (IS_ERR(s->spare)) {
			err = PTR_ERR(s->spare);
			s->spare = NULL;
		}
	}
	if (!err)
		err = pvr_vm_map_io(vm_ctx, s->fender_phys, S8003_PIO_VA + S8003_PIO_FENDER,
				    S8003_PIO_SIZE);
	if (!err) {
		err = pvr_vm_map_io(vm_ctx, s->aic_phys, S8003_PIO_VA + S8003_PIO_AIC,
				    S8003_PIO_SIZE);
		if (err)
			pvr_vm_unmap_io(vm_ctx, S8003_PIO_VA + S8003_PIO_FENDER, S8003_PIO_SIZE);
		else
			s->pio_mapped = true;
	}
	if (err)
		pvr_apple_s8003_fini(apple);
	return err;
}

static void fender_write(struct pvr_apple *apple, u32 reg, u32 value)
{
	writel(value, apple->fender + reg);
	readl(apple->fender + reg);	/* each write lands before the next */
}

static int fender_wait(struct pvr_apple *apple, u32 reg, u32 mask, u32 value)
{
	u32 val;
	int err;

	err = readl_poll_timeout(apple->fender + reg, val, (val & mask) == value, 10, 100000);
	if (err)
		dev_err(apple_dev(apple), "Fender %#x is %#x, not %#x of %#x\n", reg, val, value,
			mask);
	return err;
}

/* Take the core's reset request back and power it off (Fender state 0) */
static int s8003_core_off(struct pvr_apple *apple)
{
	int err;

	fender_write(apple, FENDER_CORE, 0);
	err = fender_wait(apple, FENDER_POWER_STATE, FENDER_POWER_REQUEST, 0);
	if (!err) {
		/* as t7000_core_off(): not across a devfreq or thermal clock change */
		mutex_lock(&apple->perf_lock);
		err = pvr_apple_request_power_state(apple, 0);
		mutex_unlock(&apple->perf_lock);
	}
	return err;
}

struct s8003_stream {
	struct pvr_apple *apple;
	u32 offset;
	int err;
};

static void stream_word(struct s8003_stream *stream, u32 word)
{
	void __iomem *reg = stream->apple->fender + FENDER_STREAM + stream->offset;

	if (stream->err)
		return;
	if (stream->offset >= FENDER_STREAM_SIZE) {
		stream->err = -ENOSPC;
		return;
	}
	writel(word, reg);
	if (readl(reg) != word)
		stream->err = -EIO;
	stream->offset += 4;
}

/*
 * One 32-bit write. iOS's stream has 0xff above the register's offset in the
 * last (or only) half of a register, and 0 in the upper half before it.
 */
static void stream_write32(struct s8003_stream *stream, u32 reg, u32 value, bool last)
{
	stream_word(stream, reg | (last ? 0xff << 16 : 0));
	stream_word(stream, value);
}

static void stream_write64(struct s8003_stream *stream, u32 reg, u64 value)
{
	stream_write32(stream, reg + 4, upper_32_bits(value), false);
	stream_write32(stream, reg, lower_32_bits(value), true);
}

/*
 * Boot the META: with the core off and held in reset, store the boot stream,
 * then let go and power the core up in state @q. Fender replays the stream,
 * whose last write releases the reset; the bootloader in the image runs from
 * the kernel VM's page tables.
 */
static int s8003_release(struct pvr_apple *apple, u32 q)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	struct s8003_stream stream = { .apple = apple };
	dma_addr_t spare;
	int err;

	err = pvr_gem_get_dma_addr(s->spare, 0, &spare);
	if (err)
		return err;

	err = s8003_core_off(apple);
	if (err)
		return err;
	fender_write(apple, FENDER_CORE, FENDER_CORE_HOLD);
	err = fender_wait(apple, FENDER_CORE, FENDER_CORE_HOLD, FENDER_CORE_HOLD);
	if (!err)
		err = fender_wait(apple, FENDER_POWER_STATE, FENDER_POWER_STATE_MASK, 0);
	if (err)
		return err;

	fender_write(apple, FENDER_STREAM_STATE, 0);
	fender_write(apple, FENDER_CTRL, FENDER_CTRL_BOOT);
	stream_write64(&stream, ROGUE_CR_SOFT_RESET, S8003_SOFT_RESET_ALL);
	stream_write64(&stream, ROGUE_CR_SOFT_RESET, S8003_SOFT_RESET_CORE);
	stream_write64(&stream, ROGUE_CR_SOFT_RESET, ROGUE_CR_SOFT_RESET_GARTEN_EN);
	stream_write32(&stream, ROGUE_CR_META_BOOT, ROGUE_CR_META_BOOT_MODE_EN, true);
	stream_write32(&stream, ROGUE_CR_MMU_CBASE_MAPPING_CONTEXT, 0, true);
	stream_write64(&stream, ROGUE_CR_MMU_CBASE_MAPPING,
		       pvr_vm_get_page_table_root_addr(apple->pvr_dev->kernel_vm_ctx) >> 12);
	if (s->v->slc_weaved) {
		stream_write64(&stream, ROGUE_CR_SLC3_CTRL_MISC,
			       ROGUE_CR_SLC3_CTRL_MISC_ADDR_DECODE_MODE_WEAVED_HASH);
	} else {
		stream_write64(&stream, ROGUE_CR_SLC3_CTRL_MISC,
			       ROGUE_CR_SLC3_CTRL_MISC_ADDR_DECODE_MODE_SCRAMBLE_PVR_HASH);
		stream_write64(&stream, ROGUE_CR_SLC3_SCRAMBLE, S8003_SLC3_SCRAMBLE);
		stream_write64(&stream, ROGUE_CR_SLC3_SCRAMBLE2, S8003_SLC3_SCRAMBLE);
	}
	fender_write(apple, FENDER_BOOT_2010, 0xbf);
	fender_write(apple, FENDER_BOOT_2014, 0x233);
	stream_write64(&stream, S8003_CR_E160, spare);
	stream_write64(&stream, ROGUE_CR_GARTEN_SLC, 0);
	stream_write64(&stream, ROGUE_CR_SOFT_RESET, 0);
	stream_word(&stream, FENDER_STREAM_END);
	if (stream.err) {
		dev_err(apple_dev(apple), "Fender did not keep the boot stream: %d\n", stream.err);
		return stream.err;
	}
	wmb();	/* the image and init data are in memory before the META runs */

	fender_write(apple, FENDER_CORE, 0);
	err = fender_wait(apple, FENDER_POWER_STATE, FENDER_POWER_STATE_MASK, 0);
	if (err)
		return err;
	mutex_lock(&apple->perf_lock);
	err = pvr_apple_request_power_state(apple, q);
	mutex_unlock(&apple->perf_lock);
	return err;
}

static u32 ring_read(u8 *ctl, u32 index)
{
	return le32_to_cpu(READ_ONCE(*(__le32 *)(ctl + index)));
}

static void ring_consume(u8 *ctl, u32 consumer)
{
	/* what was read from the entries, before the firmware may reuse them */
	mb();
	WRITE_ONCE(*(__le32 *)(ctl + S8003_RING_CONSUMER), cpu_to_le32(consumer));
}

/* Give a ring's entries back unread: the firmware's logs, statistics and trace */
static int s8003_ring_discard(u8 *ctl)
{
	u32 consumer = ring_read(ctl, S8003_RING_CONSUMER);
	u32 producer = ring_read(ctl, S8003_RING_PRODUCER);

	if (consumer >= APPLE_RING_ENTRIES || producer >= APPLE_RING_ENTRIES)
		return -EPROTO;
	if (consumer != producer)
		ring_consume(ctl, producer);
	return 0;
}

/*
 * Read what the firmware posted, in the order Apple's kext does: the log
 * lanes, the events, statistics, trace. A full ring stalls the firmware.
 * Events other than "alive" and a job's stamp are a fault or a recovery
 * request: they are logged, and end a wait for a job the firmware gave up. An
 * error is a ring whose indices are not the host's and the firmware's any
 * more.
 */
static int s8003_drain(struct pvr_apple *apple, bool *alive)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	u8 *ctl = s8003_object(s, S8003_EVENT_CTL);
	u8 *events = s8003_object(s, S8003_EVENTS);
	u32 consumer, producer;
	unsigned int lane;
	int err = 0;

	guard(mutex)(&s->event_lock);
	for (lane = 0; lane < s->v->log_lanes && !err; lane++)
		err = s8003_ring_discard(s8003_object(s, S8003_LOG_CTL) +
					 lane * s->v->ring_ctl_size);
	if (err)
		return err;
	if (s->v->log_lanes < 4) {	/* the stride is unknown: the first post beyond lane 0 reveals it */
		const u8 *log = s8003_object(s, S8003_LOG_CTL);
		unsigned int off;

		for (off = 0x20; off < 4 * s->v->ring_ctl_size; off += 4)
			if (get_unaligned_le32(log + off)) {
				dev_warn_once(apple_dev(apple),
					      "LOG control word %#x is %#x: lanes 1-3 are in use, set the ring-control lane stride (T7001_RING_CTL_SIZE: +0x30 would be 0x20, +0x40 would be 0x30)\n",
					      off, get_unaligned_le32(log + off));
				break;
			}
	}

	consumer = ring_read(ctl, S8003_RING_CONSUMER);
	producer = ring_read(ctl, S8003_RING_PRODUCER);
	if (consumer >= APPLE_RING_ENTRIES || producer >= APPLE_RING_ENTRIES)
		return -EPROTO;
	rmb();	/* the index before the entries it covers */
	while (consumer != producer) {
		const u8 *e = events + consumer * S8003_EVENT_SIZE;
		u32 type = get_unaligned_le32(e);

		if (type == S8003_EVENT_ALIVE) {
			*alive = true;
		} else if (type == S8003_EVENT_STAMP) {
			WRITE_ONCE(s->stamped, true);
		} else {
			dev_warn_ratelimited(apple_dev(apple), "firmware fault event type=%u slot=%u: %*ph\n",
					     type, get_unaligned_le32(e + 0x0c),
					     S8003_EVENT_SIZE - 4, e + 4);
			if (s->v->event_fault)
				s->v->event_fault(apple, e);
			pvr_apple_firmware_fault(apple);
		}
		consumer = (consumer + 1) % APPLE_RING_ENTRIES;
		ring_consume(ctl, consumer);
	}

	err = s8003_ring_discard(s8003_object(s, S8003_STATS_CTL));
	if (!err)
		err = s8003_ring_discard(s8003_object(s, S8003_TRACE_CTL));
	return err;
}

/* While the firmware runs and until its interrupt is taken */
static void s8003_drain_work(struct work_struct *work)
{
	struct pvr_apple_s8003 *s = container_of(to_delayed_work(work), struct pvr_apple_s8003,
						 drain_work);
	bool alive = false;
	int err;

	if (READ_ONCE(s->apple->stopping))
		return;
	err = s8003_drain(s->apple, &alive);
	if (err) {
		dev_err(apple_dev(s->apple), "GFX firmware's rings are no longer read: %d\n", err);
		return;
	}
	if (!READ_ONCE(s->apple->stopping))
		schedule_delayed_work(&s->drain_work, msecs_to_jiffies(S8003_DRAIN_MS));
}

static int s8003_wait_alive(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	bool alive = false;
	int err, drained = 0;

	err = read_poll_timeout(s8003_drain, drained, drained || alive, 1000,
				S8003_ALIVE_TIMEOUT_US, false, apple, &alive);
	if (!err)
		err = drained;
	if (err && s->v->no_alive)	/* no Rogue or Fender access after a failed boot */
		dev_err(apple_dev(apple), "GFX firmware did not come up: %d\n", err);
	else if (err)
		dev_err(apple_dev(apple), "GFX firmware did not come up: %d (Fender state %#x)\n",
			err, readl(apple->fender + FENDER_POWER_STATE));
	return err;
}

/*
 * The core is powered and no power state request is in flight. The firmware
 * makes requests of its own, so one in flight is waited for, as Apple's kext
 * does before it touches the core.
 */
static bool s8003_core_ready(struct pvr_apple *apple)
{
	u32 state;

	if (readl_poll_timeout(apple->fender + FENDER_POWER_STATE, state,
			       !(state & FENDER_POWER_REQUEST), 10, 5000))
		return false;
	return state & FENDER_POWER_STATE_MASK;
}

/*
 * Jobs.
 *
 * Each engine has one channel, a page of the shared memory: a ring of 16
 * pointers with five watermarks (the host's own among them), two stamps, a
 * timestamp queue and a dependency object. A job is a work record ("W") the
 * firmware loads the engine's registers from, plus a microsequence the
 * firmware runs for it: start, wait for the engine, finish, each step naming
 * the addresses it reads and the stamp it writes. A render job also has a
 * small command ahead of its record: for a geometry job the parameter
 * manager's record to start from, for a fragment job the geometry job's stamp
 * to wait for. The pointer ring names command and record, an entry of the
 * engine's 256-entry work ring names the channel and how far the pointer ring
 * is filled, and the doorbell is the META's scheduler register.
 *
 * A job is done when both stamps of its channel reached its number and all
 * five watermarks its end of the pointer ring.
 *
 * A VM is known to the firmware as a pair of "slots", one for geometry and
 * compute jobs, one for fragment jobs: two device-control commands make the
 * firmware load the VM's page-table root for them. The firmware compares a
 * tag per slot with the one it saw last whenever a job starts and drops the
 * slot's translations if the host changed it.
 *
 * The parameter manager's state for one scene is a "PM set": three pages in
 * the firmware's GiB (control words and the scene's record, the list of the
 * pool's blocks, the free list), a pool of pages and the pages the PM keeps
 * its own tables in. Every VM maps all sets' three pages where the firmware
 * has them, protected as the firmware's are, because the PM reaches them
 * through the job's slot. A VM takes up to two sets, one per scene in the
 * firmware, with its first render.
 */

/* A channel page */
#define S8003_CH_CTL			0x100	/* watermarks, 16 bytes apart */
#define S8003_CH_CTL_HOST		0x40	/* the host's: how far the ring is filled */
#define S8003_CH_CTL_ENTRIES		0x50
#define S8003_CH_RING			0x200
#define S8003_CH_ENTRIES		16
#define S8003_CH_CMD			0x300
#define S8003_CH_W			0x400
#define S8003_CH_TA_USEQ		0xa00
#define S8003_CH_3D_USEQ		0xd00
#define S8003_CH_TQ			0x1800
#define S8003_CH_STAMP			0x1840	/* two words */
#define S8003_CH_DEP			0x1900
#define S8003_CH_SLOT1			0x1c00	/* every second job: command, W, microsequence */
#define S8003_CH_TIMES			0x2800	/* a job's two timestamps, 16 bytes per slot */

#define S8003_CMD_SIZE			0x40
#define S8003_TA_W_SIZE			0x560
#define S8003_3D_W_SIZE			0x8c0
#define S8003_TA_USEQ_SIZE		0xc0
#define S8003_3D_USEQ_SIZE		0x180

/* The compute channel: a quarter page, one job at a time */
#define S8003_CU_W_SIZE			0x290
#define S8003_CU_USEQ			0x800
#define S8003_CU_USEQ_SIZE		0xc0
#define S8003_CU_TQ			0x900
#define S8003_CU_STAMP			0x940	/* two words */
#define S8003_CU_DEP			0x980

/* Commands ahead of a render job's record */
#define S8003_CMD_WAIT			4	/* for a stamp to reach a number */
#define S8003_CMD_PM			6	/* the PM record a geometry job starts from */

#define S8003_DC_SLOT			3	/* (re)load a slot's page-table root */

#define S8003_JOB_TIMEOUT_US		5000000
#define S8003_RING_TIMEOUT_US		1000000

static u32 get32(const u8 *p)
{
	return get_unaligned_le32(p);
}

/* The firmware numbers the engines: geometry, fragment, compute */
static u32 s8003_engine(enum pvr_apple_engine engine)
{
	return engine == APPLE_ENGINE_GEOM ? 0 : engine == APPLE_ENGINE_FRAG ? 1 : 2;
}

static u32 s8003_channel_offset(const struct pvr_apple_s8003 *s, enum pvr_apple_engine engine)
{
	u32 e = s8003_engine(engine);

	return s->ch_root && !s->v->channels_root ? s->v->root_channel[e] : s->v->channel[e];
}

static u8 *s8003_channel(struct pvr_apple_s8003 *s, enum pvr_apple_engine engine)
{
	return (s->ch_root ? s->root.map : s->shared.map) + s8003_channel_offset(s, engine);
}

static u32 s8003_channel_addr(const struct pvr_apple_s8003 *s, enum pvr_apple_engine engine)
{
	return s8003_meta_addr((s->ch_root ? S8003_ROOT_VA : S8003_SHARED_VA) +
			       s8003_channel_offset(s, engine));
}

/* A channel before its first job: where its parts are, an empty ring */
static void s8003_channel_init(u8 *p, u32 addr, u32 tq, u32 dep)
{
	u32 off;

	put32(p, addr + S8003_CH_CTL);
	put32(p + 4, addr + S8003_CH_RING);
	put32(p + 8, addr + tq);
	put32(p + 0xc, 4);
	put32(p + 0x18, ~0u);
	put32(p + S8003_CH_CTL + S8003_CH_CTL_ENTRIES, S8003_CH_ENTRIES);
	put32(p + tq + 4, addr + tq);
	put64(p + dep + 0x30, 1);
	put64(p + dep + 0x48, ~0ull);
	put32(p + dep + 0x50, ~0u);
	for (off = 0x70; off < 0x270; off += 0x10)
		put32(p + dep + off + 8, 0xf);
}

static void s8003_channels_init(struct pvr_apple_s8003 *s)
{
	s8003_channel_init(s8003_channel(s, APPLE_ENGINE_GEOM),
			   s8003_channel_addr(s, APPLE_ENGINE_GEOM), S8003_CH_TQ, S8003_CH_DEP);
	s8003_channel_init(s8003_channel(s, APPLE_ENGINE_FRAG),
			   s8003_channel_addr(s, APPLE_ENGINE_FRAG), S8003_CH_TQ, S8003_CH_DEP);
	s8003_channel_init(s8003_channel(s, APPLE_ENGINE_COMPUTE),
			   s8003_channel_addr(s, APPLE_ENGINE_COMPUTE), S8003_CU_TQ, S8003_CU_DEP);
}

/* How often s8003_touch() runs while the firmware works for the host */
#define S8003_TOUCH_US			1000

static u32 pvr_apple_s8003_engine_done(struct pvr_apple *apple, enum pvr_apple_engine engine);

/*
 * The PM sets the firmware may be writing: those with a geometry or fragment
 * job not done yet, and those of the VMs whose scenes it handled last and
 * the one before, whose free lists the PM writes back when a later job runs.
 */
static unsigned long s8003_live_sets(struct pvr_apple_s8003 *s)
{
	u32 geom = pvr_apple_s8003_engine_done(s->apple, APPLE_ENGINE_GEOM);
	u32 frag = pvr_apple_s8003_engine_done(s->apple, APPLE_ENGINE_FRAG);
	unsigned long live = READ_ONCE(s->wb_sets);
	unsigned int set;

	BUILD_BUG_ON(S8003_PM_SETS > BITS_PER_LONG);
	for (set = 0; set < S8003_PM_SETS; set++) {
		u32 g = READ_ONCE(s->set_geom[set]), f = READ_ONCE(s->set_frag[set]);

		if ((g && (s32)(geom - g) < 0) || (f && (s32)(frag - f) < 0))
			live |= BIT(set);
	}
	return live & READ_ONCE(s->sets[0]);
}

/*
 * While a job runs the firmware does not see its own progress in the root and
 * shared memory until the host read those cache lines: without the reads a
 * phase waited for the firmware's next tick, seconds in all (measured on the
 * iPad 5: 7.9 s from input to frame, 0.27 s with them every 1 to 2 ms). One
 * load per 64-byte line, the PM sets the firmware may be writing included;
 * reading only those cut the time of the reads by a quarter to a third on
 * the G5P driver, with no slower phase.
 */
static u32 s8003_touch(struct pvr_apple_s8003 *s)
{
	unsigned long set, live = s8003_live_sets(s);
	u32 at;

	for (at = 0; at < S8003_ROOT_SIZE; at += 64)
		(void)READ_ONCE(*(const u32 *)(s->root.map + at));
	for (at = 0; at < S8003_SHARED_SIZE; at += 64)
		(void)READ_ONCE(*(const u32 *)(s->shared.map + at));
	for_each_set_bit(set, &live, S8003_PM_SETS)
		for (at = 0; at < S8003_PM_SET_SIZE; at += 64)
			(void)READ_ONCE(*(const u32 *)(s->pmsets.map + set * S8003_PM_SET_SIZE + at));
	return (S8003_ROOT_SIZE + S8003_SHARED_SIZE + hweight_long(live) * S8003_PM_SET_SIZE) / 64;
}

static unsigned long s8003_vm_sets(const struct s8003_vm *vm)
{
	unsigned long mask = 0;
	unsigned int i;

	for (i = 0; vm && i < ARRAY_SIZE(vm->pm); i++)
		if (vm->pm[i].set >= 0)
			mask |= BIT(vm->pm[i].set);
	return mask;
}

/* After @pm_last or @pm_prev changed; submit_lock held */
static void s8003_wb_sets_update(struct pvr_apple_s8003 *s)
{
	WRITE_ONCE(s->wb_sets, s8003_vm_sets(s->pm_last) | s8003_vm_sets(s->pm_prev));
}

/* What the firmware posted since the last look; wherever a job is waited for */
static void pvr_apple_s8003_events(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	ktime_t now = ktime_get();
	bool alive = false;

	if (!READ_ONCE(apple->booted) || !s->shared.map)
		return;
	/* An eighth early, so that a check every S8003_TOUCH_US always touches */
	if (s->v->touch &&
	    ktime_us_delta(now, READ_ONCE(s->touched)) + S8003_TOUCH_US / 8 >= S8003_TOUCH_US) {
		WRITE_ONCE(s->touched, now);
		s8003_touch(s);
	}
	if (!READ_ONCE(s->failed) && s8003_drain(apple, &alive)) {
		WRITE_ONCE(s->failed, true);
		dev_err(apple_dev(apple), "GFX firmware's rings are no longer read\n");
	}
	/* A job's stamp: its watermarks follow; look again soon */
	if (xchg(&s->stamped, false))
		pvr_apple_firmware_progress(apple);
}

static u32 s8003_submitted(struct pvr_apple *apple, enum pvr_apple_engine engine)
{
	return READ_ONCE(*(engine == APPLE_ENGINE_GEOM ? &apple->ta_seq :
			   engine == APPLE_ENGINE_FRAG ? &apple->frag_seq : &apple->last_seq));
}

/*
 * The last job of @engine that is done: both stamps at its number or past it
 * (the firmware only moves a stamp forward), and every watermark between its
 * end of the pointer ring and that of the last job submitted. With the
 * firmware off nothing is in flight.
 */
static u32 s8003_engine_done(struct pvr_apple *apple, enum pvr_apple_engine engine)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	u32 latest = s8003_submitted(apple, engine);
	u32 per_job = engine == APPLE_ENGINE_COMPUTE ? 1 : 2;
	u32 stamp = engine == APPLE_ENGINE_COMPUTE ? S8003_CU_STAMP : S8003_CH_STAMP;
	u32 done, end, span, off;
	const u8 *p;
	s32 behind;

	if (!READ_ONCE(apple->booted) || !s->shared.map)
		return latest;
	p = s8003_channel(s, engine);
	behind = min_t(s32, get32(p + stamp) - latest, get32(p + stamp + 4) - latest);
	done = latest + min(behind, 0);
	end = (per_job * done) % S8003_CH_ENTRIES;
	span = (per_job * (latest - done)) % S8003_CH_ENTRIES;
	for (off = 0; off <= S8003_CH_CTL_HOST; off += 0x10) {
		u32 mark = get32(p + S8003_CH_CTL + off);

		if (mark >= S8003_CH_ENTRIES ||
		    (mark + S8003_CH_ENTRIES - end) % S8003_CH_ENTRIES > span)
			return done - 1;
	}
	return done;
}

static u32 pvr_apple_s8003_engine_done(struct pvr_apple *apple, enum pvr_apple_engine engine)
{
	struct pvr_apple_s8003 *s = apple->chip_data;

	return s->v->engine_done(apple, engine);
}

static u32 s8003_done_poll(struct pvr_apple *apple, enum pvr_apple_engine engine)
{
	pvr_apple_s8003_events(apple);
	return pvr_apple_s8003_engine_done(apple, engine);
}

static int s8003_wait_done(struct pvr_apple *apple, enum pvr_apple_engine engine, u32 seq)
{
	u32 done;
	int err;

	err = read_poll_timeout(s8003_done_poll, done,
				(s32)(done - seq) >= 0 || READ_ONCE(apple->fault), 20,
				S8003_JOB_TIMEOUT_US, false, apple, engine);
	if (!err && (s32)(done - seq) < 0) {
		pvr_apple_report_mmu_fault(apple);
		return -EIO;
	}
	return err;
}

/*
 * Wake the firmware's scheduler for @engine, as Apple's kext does after every
 * ring entry: Fender's wake, then the META's scheduler register. A core whose
 * power state is changing is not rung: the firmware looks at its rings when
 * it is done with that.
 */
static int s8003_doorbell(struct pvr_apple *apple, u32 dm)
{
	writel(FENDER_WAKE_ALL, apple->fender + FENDER_WAKE);
	if (readl(apple->fender + FENDER_WAKE) & ~FENDER_WAKE_ALL)
		return -EPROTO;
	if (!s8003_core_ready(apple))
		return 0;
	wmb();	/* what the firmware is rung for is in memory */
	pvr_cr_write32(apple->pvr_dev, ROGUE_CR_MTS_SCHEDULE,
		       ROGUE_CR_MTS_SCHEDULE_TASK_COUNTED | dm);
	return 0;
}

static u32 s8003_ring_consumer(struct pvr_apple *apple, u8 *ctl)
{
	pvr_apple_s8003_events(apple);
	return ring_read(ctl, S8003_RING_CONSUMER);
}

/*
 * Give the firmware @n device-control commands of two words and wait until
 * it took them.
 */
static int s8003_device_control(struct pvr_apple *apple, const u32 (*cmd)[2], unsigned int n)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	u8 *ctl = s8003_object(s, S8003_DC_CTL);
	u8 *ring = s8003_object(s, S8003_DC_RING);
	u32 producer = ring_read(ctl, S8003_RING_PRODUCER);
	u32 consumer, target;
	unsigned int i;
	int err;

	if (producer >= APPLE_RING_ENTRIES || ring_read(ctl, S8003_RING_CONSUMER) != producer)
		return -EPROTO;
	for (i = 0; i < n; i++) {
		u8 *entry = ring + ((producer + i) % APPLE_RING_ENTRIES) * S8003_DC_SIZE;

		memset(entry, 0, S8003_DC_SIZE);
		put32(entry, cmd[i][0]);
		put32(entry + 4, cmd[i][1]);
	}
	target = (producer + n) % APPLE_RING_ENTRIES;
	wmb();
	WRITE_ONCE(*(__le32 *)(ctl + S8003_RING_PRODUCER), cpu_to_le32(target));
	mb();	/* the index is in memory before the firmware is told */

	err = s->v->doorbell(apple, ROGUE_CR_MTS_SCHEDULE_DM_DM0);
	if (err)
		return err;
	return read_poll_timeout(s8003_ring_consumer, consumer, consumer == target, 100,
				 S8003_DC_TIMEOUT_US, false, apple, ctl);
}

/* Bump a loaded slot's tag with tag_lock held; leave empty slots at zero. */
static u64 s8003_slot_tag_bump(struct pvr_apple_s8003 *s, u32 slot)
{
	u32 tag = s->tag[slot], cached, next;

	lockdep_assert_held(&s->tag_lock);
	if (!tag)
		return 0;
	cached = get32(s8003_object(s, S8003_TAG_SEEN) + 4 * slot);
	next = pvr_apple_tag_bump(tag, S8003_TAG_CATALOGUE, cached);
	s->tag[slot] = next;
	put32(s8003_object(s, S8003_TAG_HOST) + 4 * slot, next);
	return (u32)(next - (tag + S8003_TAG_CATALOGUE)) / S8003_TAG_CATALOGUE;
}

/* Point a VM's slots (a pair, or one) at a page-table root (0: at none) under @tag */
static int s8003_slots_load(struct pvr_apple *apple, const u32 *slot, u64 root, u32 tag)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	unsigned int e, n = s->v->vm_slots;
	const u32 cmd[2][2] = { { S8003_DC_SLOT, slot[n - 1] }, { S8003_DC_SLOT, slot[0] } };
	unsigned long flags;
	u64 steps = 0, total;
	int err;

	spin_lock_irqsave(&s->tag_lock, flags);
	for (e = 0; e < n; e++) {
		__set_bit(slot[e], s->loading);
		put64(s8003_object(s, S8003_MMU_ROOT) + 8 * slot[e], root);
		put32(s8003_object(s, S8003_TAG_HOST) + 4 * slot[e], tag);
		s->tag[slot[e]] = tag;
	}
	spin_unlock_irqrestore(&s->tag_lock, flags);

	err = s8003_device_control(apple, cmd, n);
	if (err)
		dev_err(apple_dev(apple), "GFX firmware slot load failed: %d\n", err);
	if (err && s->v->dc_report)
		s->v->dc_report(apple, slot[0]);
	/* The firmware must copy the tag we held stable while loading the root. */
	for (e = 0; e < n && !err; e++) {
		u32 seen = get32(s8003_object(s, S8003_TAG_SEEN) + 4 * slot[e]);

		if (seen != tag) {
			dev_err(apple_dev(apple),
				"GFX firmware did not load slot %u: loaded tag %#x, firmware saw %#x, now %#x\n",
				slot[e], tag, seen, READ_ONCE(s->tag[slot[e]]));
			err = -EIO;
		}
	}
	/* The attach holds submit_lock: deferred flushes precede the VM's job. */
	spin_lock_irqsave(&s->tag_lock, flags);
	for (e = 0; e < n; e++) {
		__clear_bit(slot[e], s->loading);
		if (test_bit(slot[e], s->bump_pending)) {
			steps += s8003_slot_tag_bump(s, slot[e]);
			__clear_bit(slot[e], s->bump_pending);
		}
	}
	s->tag_steps_past += steps;
	total = s->tag_steps_past;
	spin_unlock_irqrestore(&s->tag_lock, flags);
	wmb();
	if (steps)
		dev_dbg_ratelimited(apple_dev(apple),
				    "MMU tag steps-past=%llu total=%llu\n", steps, total);
	return err;
}

/* A slot the last two geometry or fragment records name */
static bool t7000_slot_named(const struct pvr_apple_s8003 *s, u32 slot)
{
	return slot == s->t7000_named[0][0] || slot == s->t7000_named[0][1] ||
	       slot == s->t7000_named[1][0] || slot == s->t7000_named[1][1];
}

/* A record of @vm goes to the firmware */
static void t7000_slot_name(struct pvr_apple_s8003 *s, const struct s8003_vm *vm, bool frag)
{
	u32 *named = s->t7000_named[frag];

	if (named[0] == vm->slot[0])
		return;
	named[1] = named[0];
	named[0] = vm->slot[0];
}

/*
 * A slot for a VM of the A7, A8 or A8X, which have seven. With none free, the
 * VM that has gone longest without a job gives up its slot, as in Apple's
 * kext; it gets another with its next job. The slot comes with a PM set and
 * a PM id here, so these keep theirs:
 *
 *  - a VM with an open scene, whose fragment job needs the PM set;
 *  - the slots the last two geometry and fragment records name: the PM may
 *    still have their ids loaded, and would not load a new set under the same
 *    id; it may still write their free lists (pvr_apple_s8003_vm_fini()); and
 *    a partial render may replay the last fragment record.
 *
 * Of the free slots too, those are taken last. 0: no slot.
 */
static u32 t7000_slot_take(struct pvr_apple_s8003 *s)
{
	const struct s8003_variant *v = s->v;
	struct s8003_vm *vm, *victim = NULL;
	u32 i, slot = s->next_slot, named = 0;
	unsigned long index;

	for (i = v->slot_first; i < v->slots; i++) {
		if (slot < v->slot_first || slot >= v->slots)
			slot = v->slot_first;
		if (!test_bit(slot, s->slots)) {
			if (!t7000_slot_named(s, slot))
				return slot;
			if (!named)
				named = slot;
		}
		slot++;
	}

	xa_for_each(&s->vms, index, vm) {
		if (!vm->slot[0])
			continue;
		if (vm->attached == s->gen &&
		    (vm->t7000.open || t7000_slot_named(s, vm->slot[0])))
			continue;
		if (!victim || vm->used < victim->used)
			victim = vm;
	}
	if (!victim)
		return named;

	slot = victim->slot[0];
	/* Emptied before the next VM's tables go in, as after pvr_apple_s8003_vm_fini() */
	if (victim->attached == s->gen)
		__set_bit(slot, s->parked);
	victim->slot[0] = 0;
	victim->attached = 0;
	victim->t7000.built = 0;
	return slot;
}

/*
 * The slots of a VM for this start of the firmware. Slots are handed out
 * in turn, so that one a VM gave back is used again as late as possible; if
 * it was left on the park tables (pvr_apple_s8003_vm_fini()) it is emptied
 * first, as Apple's kext does when an address space goes.
 */
static int s8003_vm_attach(struct pvr_apple *apple, struct s8003_vm *vm)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	const struct s8003_variant *v = s->v;
	bool parked = false;
	unsigned int e;
	int err = 0;

	lockdep_assert_held(&apple->submit_lock);
	vm->used = ++s->use_clock;
	if (vm->attached == s->gen)
		return 0;
	for (e = v->vm_slots; e-- > 0 && !vm->slot[e];) {
		u32 slot;

		if (v->vm_slots == 1) {
			slot = t7000_slot_take(s) ?: v->slots;
		} else {
			slot = find_next_zero_bit(s->slots, v->slots, s->next_slot);
			if (slot >= v->slots)
				slot = find_next_zero_bit(s->slots, v->slots, v->slot_first);
		}
		if (slot >= v->slots) {
			if (vm->slot[1])
				__clear_bit(vm->slot[1], s->slots);
			vm->slot[1] = 0;
			return -EBUSY;
		}
		__set_bit(slot, s->slots);
		s->next_slot = slot + 1 < v->slots ? slot + 1 : v->slot_first;
		vm->slot[e] = slot;
	}
	/* No job runs while a slot changes */
	err = pvr_apple_wait_idle(apple, S8003_JOB_TIMEOUT_US);
	for (e = 0; e < v->vm_slots; e++)
		parked |= test_bit(vm->slot[e], s->parked);
	if (!err && parked) {
		err = s8003_slots_load(apple, vm->slot, 0, 0);
		for (e = 0; e < v->vm_slots; e++)
			__clear_bit(vm->slot[e], s->parked);
	}
	if (!err)
		err = s8003_slots_load(apple, vm->slot,
				       pvr_vm_get_page_table_root_addr(vm->vm_ctx), S8003_TAG_FIRST);
	if (!err)
		vm->attached = s->gen;
	return err;
}

/*
 * Page tables changed: move the tag of every slot in use, in the field that
 * makes the firmware drop the slot's translations down from the catalogue
 * when its next job starts. Never to 0, the tag of an empty slot.
 */
static void pvr_apple_s8003_mmu_flush(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	unsigned long flags;
	u64 steps = 0, total;
	u32 slot;

	if (!s->shared.map)
		return;
	spin_lock_irqsave(&s->tag_lock, flags);
	for (slot = s->v->slot_first; slot < s->v->slots; slot++) {
		if (test_bit(slot, s->loading))
			__set_bit(slot, s->bump_pending);
		else
			steps += s8003_slot_tag_bump(s, slot);
	}
	s->tag_steps_past += steps;
	total = s->tag_steps_past;
	spin_unlock_irqrestore(&s->tag_lock, flags);
	wmb();
	if (steps)
		dev_dbg_ratelimited(apple_dev(apple),
				    "MMU tag steps-past=%llu total=%llu\n", steps, total);
}

/* The PM reaches its sets through the job's slot, at the firmware's addresses */
static int s8003_vm_map(struct pvr_apple *apple, struct pvr_vm_context *vm_ctx)
{
	struct pvr_apple_s8003 *s = apple->chip_data;

	if (!s->pmsets.obj)
		return -ENODEV;
	return pvr_vm_map_reserved(vm_ctx, s->pmsets.obj, s->pm_sets_va, s->pmsets.size);
}

static int pvr_apple_s8003_vm_init(struct pvr_apple *apple, struct pvr_vm_context *vm_ctx)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	struct s8003_vm *vm;
	int err;

	vm = kzalloc(sizeof(*vm), GFP_KERNEL);
	if (!vm)
		return -ENOMEM;
	vm->vm_ctx = vm_ctx;
	mutex_init(&vm->prepare_lock);
	vm->pm[0].set = -1;
	vm->pm[1].set = -1;
	err = s->v->vm_map(apple, vm_ctx);
	if (!err)
		err = xa_err(xa_store(&s->vms, (unsigned long)vm_ctx, vm, GFP_KERNEL));
	if (err)
		kfree(vm);
	else
		atomic_inc(&s->vms_live);
	return err;
}

/*
 * A VM's second PM set gives it a second scene: its next geometry job no
 * longer waits for its last fragment job to finish. Apple keeps many
 * scenes per work queue (one PM pool per queue, a 256-entry TA ring). The
 * pools are shared, so a set costs no pool memory: a VM takes its second
 * set when it has a scene in flight at its next geometry job.
 *
 * A VM keeps its sets until it goes, so at most S8003_PM_SCENE2_MAX VMs
 * hold a second set at a time. Every other set stays free for a new VM's
 * first scene: at least S8003_PM_SETS - S8003_PM_SCENE2_MAX (9) VMs can
 * draw at once, as many as when a second set went only while fewer than
 * half of the sets were taken.
 */
#define S8003_PM_SCENE2_MAX	(S8003_PM_SETS / 4)

static bool s8003_pm_idle(struct pvr_apple *apple, const struct s8003_pm *pm);

/*
 * How many scenes of a VM the firmware may hold: as many as the VM has PM
 * sets. Reserve the first here, and the second on demand (S8003_PM_SCENE2_MAX).
 * IOCTL context: arming counts only sets whose resources are fully ready.
 */
static unsigned int s8003_vm_reserve_sets(struct pvr_apple *apple,
					      struct pvr_vm_context *vm_ctx)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	struct s8003_vm *vm = xa_load(&s->vms, (unsigned long)vm_ctx);
	unsigned int i, n = 0;
	unsigned long flags;

	if (!vm)
		return 1;
	spin_lock_irqsave(&s->set_lock, flags);
	for (i = 0; i < 2; i++) {
		unsigned long set;

		if (vm->pm[i].set >= 0) {
			n++;
			continue;
		}
		if (i) {
			if (s->pm_scene2 >= S8003_PM_SCENE2_MAX)
				break;
			/* On demand: only while the first scene is still in flight */
			if (vm->pm[0].set < 0 || !vm->pm[0].ready ||
			    s8003_pm_idle(apple, &vm->pm[0]))
				break;
		}
		/* In turn: the PM may still write a set a VM gave back */
		set = find_next_zero_bit(s->sets, S8003_PM_SETS, s->next_set);
		if (set >= S8003_PM_SETS)
			set = find_first_zero_bit(s->sets, S8003_PM_SETS);
		if (set >= S8003_PM_SETS)
			break;
		__set_bit(set, s->sets);
		s->next_set = (set + 1) % S8003_PM_SETS;
		vm->pm[i].set = set;
		if (i)
			s->pm_scene2++;
		n++;
	}
	spin_unlock_irqrestore(&s->set_lock, flags);
	return max(n, 1u);
}

static unsigned int pvr_apple_s8003_vm_scenes(struct pvr_apple *apple,
					      struct pvr_vm_context *vm_ctx)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	struct s8003_vm *vm = xa_load(&s->vms, (unsigned long)vm_ctx);
	unsigned long flags;
	unsigned int n = 0, i;

	if (!vm)
		return 1;
	spin_lock_irqsave(&s->set_lock, flags);
	for (i = 0; i < ARRAY_SIZE(vm->pm); i++)
		if (vm->pm[i].set >= 0 && vm->pm[i].ready)
			n++;
	spin_unlock_irqrestore(&s->set_lock, flags);
	return max(n, 1U);
}

static void s8003_pm_put(struct pvr_apple_s8003 *s, struct s8003_pm *pm, unsigned int idx)
{
	unsigned long flags;

	spin_lock_irqsave(&s->set_lock, flags);
	if (pm->set >= 0) {
		__clear_bit(pm->set, s->sets);
		if (idx)
			s->pm_scene2--;
	}
	spin_unlock_irqrestore(&s->set_lock, flags);
	if (pm->pool) {
		if (pm->shared) {
			if (s->pm_shared[idx].user == pm)
				s->pm_shared[idx].user = NULL;
		} else {
			atomic64_sub(pvr_gem_object_size(pm->pool), &s->pm_pool_bytes);
			pvr_gem_object_vunmap(pm->pool);
		}
		pvr_gem_object_put(pm->pool);
	}
	if (pm->next_pool) {
		atomic64_sub(pvr_gem_object_size(pm->next_pool), &s->pm_pool_bytes);
		pvr_gem_object_vunmap(pm->next_pool);
		pvr_gem_object_put(pm->next_pool);
	}
	if (pm->aux) {
		pvr_gem_object_vunmap(pm->aux);
		pvr_gem_object_put(pm->aux);
	}
}

/*
 * A VM goes; its jobs are done. The PM still writes the free list of the VM
 * whose scene it handled last, or the one before, through that VM's geometry
 * slot when a later job runs (seen on the iPad 5 as page faults in a closed
 * context's slot). So the slots are not emptied but put on the park VM's
 * tables, which map the PM sets and nothing else, and the sets are taken
 * again as late as possible.
 */
static void pvr_apple_s8003_vm_fini(struct pvr_apple *apple, struct pvr_vm_context *vm_ctx)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	struct s8003_vm *vm = xa_erase(&s->vms, (unsigned long)vm_ctx);
	unsigned int e;

	if (!vm)
		return;
	mutex_lock(&apple->submit_lock);
	if (apple->booted && vm->attached == s->gen && s->park_vm && vm_ctx != s->park_vm &&
	    !pvr_apple_wait_idle(apple, S8003_JOB_TIMEOUT_US) &&
	    !s8003_slots_load(apple, vm->slot, pvr_vm_get_page_table_root_addr(s->park_vm),
			      S8003_TAG_PARK)) {
		for (e = 0; e < s->v->vm_slots; e++)
			__set_bit(vm->slot[e], s->parked);
	}
	if (s->pm_last == vm)
		s->pm_last = NULL;
	if (s->t7000_geom_vm == vm)
		s->t7000_geom_vm = NULL;
	if (s->t7000_frag_vm == vm)
		s->t7000_frag_vm = NULL;
	if (s->pm_prev == vm)
		s->pm_prev = NULL;
	s8003_wb_sets_update(s);
	for (e = 0; e < 2; e++) {
		if (vm->slot[e])
			__clear_bit(vm->slot[e], s->slots);
	}
	s->v->vm_put(apple, vm);
	mutex_unlock(&apple->submit_lock);
	if (s->v->vm_unmap)
		s->v->vm_unmap(apple, vm_ctx);
	atomic_dec(&s->vms_live);
	kfree(vm);
}

/* A VM's PM sets go with it */
static void s8003_vm_put(struct pvr_apple *apple, struct s8003_vm *vm)
{
	unsigned int e;

	for (e = 0; e < 2; e++)
		s8003_pm_put(apple->chip_data, &vm->pm[e], e);
}

static u64 s8003_pm_set_va(const struct pvr_apple_s8003 *s, const struct s8003_pm *pm, u32 page)
{
	return s->pm_sets_va + pm->set * S8003_PM_SET_SIZE + page * PVR_DEVICE_PAGE_SIZE;
}

static u64 s8003_pm_aux_va(const struct s8003_pm *pm)
{
	return S8003_PM_AUX_VA + (u64)pm->set * S8003_PM_AUX_STRIDE;
}

/*
 * A PM set for @vm with a pool of @blocks blocks, built anew for this start
 * of the firmware: the pool's pages are 16 KiB pages of ours, listed per
 * block (eight pages each, the blocks linked by their META addresses) and
 * once more as the free list, four 4 KiB page numbers a page; the scene's
 * record names the PM's own tables (their GPU addresses in the VM) and is
 * otherwise empty. The pool is not rewritten between jobs: each geometry
 * job's command has the firmware rebuild the free list from the block list.
 */
static int s8003_pm_build(struct pvr_apple *apple, struct s8003_vm *vm, struct s8003_pm *pm,
			  u32 blocks)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	unsigned int idx = pm - vm->pm;
	u8 *control, *list, *free, *record;
	u32 previous = 0, i, j, k;
	u64 list_va, aux_va;
	int err;

	if (!pm->aux || !pm->aux_map)
		return -ENOMEM;
	if (pm->built == s->gen && pm->blocks >= blocks)
		return 0;
	if (pm->blocks < blocks) {
		if (WARN_ON_ONCE(pm->shared))
			return -EINVAL;
		if (!pm->next_pool || pm->next_blocks < blocks)
			return -ENOMEM;
		/* This set is idle. Its previous pool can now be retired. */
		if (pm->pool) {
			atomic64_sub(pvr_gem_object_size(pm->pool), &s->pm_pool_bytes);
			pvr_gem_object_vunmap(pm->pool);
			pvr_gem_object_put(pm->pool);
		}
		pm->pool = pm->next_pool;
		pm->pool_map = pm->next_pool_map;
		pm->blocks = pm->next_blocks;
		pm->next_pool = NULL;
		pm->next_pool_map = NULL;
		pm->next_blocks = 0;
	}
	pm->built = 0;
	pm->rec_seq = 0;
	if (!pm->shared || s->pm_shared[idx].zeroed != s->gen) {
		memset(pm->pool_map, 0, pvr_gem_object_size(pm->pool));
		dma_sync_sgtable_for_device(apple_dev(apple), pm->pool->base.sgt,
					    DMA_BIDIRECTIONAL);
		if (pm->shared)
			s->pm_shared[idx].zeroed = s->gen;
	}
	memset(pm->aux_map, 0, S8003_PM_AUX_SIZE);
	dma_sync_sgtable_for_device(apple_dev(apple), pm->aux->base.sgt, DMA_BIDIRECTIONAL);

	control = s->pmsets.map + pm->set * S8003_PM_SET_SIZE;
	list = control + PVR_DEVICE_PAGE_SIZE;
	free = list + PVR_DEVICE_PAGE_SIZE;
	list_va = s8003_pm_set_va(s, pm, 1);
	aux_va = s8003_pm_aux_va(pm);
	memset(control, 0, S8003_PM_SET_SIZE);
	for (j = 0; j < pm->blocks; j++) {
		u32 at = 0x80 + j * 0x24;

		put32(list + at, previous);
		for (k = 0; k < 8; k++) {
			dma_addr_t page;
			u32 ppn;

			err = pvr_gem_get_dma_addr(pm->pool, (j * 8 + k) * PVR_DEVICE_PAGE_SIZE,
						   &page);
			if (err)
				return err;
			ppn = page >> 12;
			put32(list + at + 4 + k * 4, ppn);
			for (i = 0; i < 4; i++)
				put32(free + ((j * 8 + k) * 4 + i) * 4, ppn + i);
		}
		previous = s8003_meta_addr(list_va + at);
	}
	put32(list + 0x60, 1);
	put32(control + 0x10, previous);
	put64(control + 0x14, s8003_pm_set_va(s, pm, 2));
	put32(control + 0x1c, pm->blocks * 32 * 4);
	put32(control + 0x20, pm->blocks * 32);
	put32(control + 0x24, pm->blocks * 32 - 1);
	put32(control + 0x34, PVR_DEVICE_PAGE_SIZE);
	put32(control + 0x40, s8003_meta_addr(list_va));
	put32(control + 0x54, pm->blocks * 32);
	put32(control + 0x58, pm->blocks * 32);
	/* The PM's tables: macrotile array, MList, VHEAP */
	record = control + S8003_PM_RECORD;
	put64(record + 0xa8, aux_va);
	put64(record + 0xa0, aux_va + 0x80);
	put64(record + 0xb0, aux_va + 0x80 + 0x10000);
	put32(record + 0xb8, s8003_meta_addr(list_va + 0x40));
	wmb();
	pm->built = s->gen;
	return 0;
}

/*
 * A render target's geometry as the firmware takes it with each job: Apple's
 * kext computes it from the size and the samples (AGXRenderTargetMemoryG5),
 * in the Rogue parameter format with 32x32 tiles, 4x4 macrotiles, five-byte
 * region headers per padded tile and a tail pointer cache of
 * next_pow2(padded tiles)^2 entries of eight bytes. Integer arithmetic for
 * the kext's three pairs of single-precision scale values.
 */
struct s8003_rt {
	u32 header;		/* bytes of region headers */
	u32 region;
	u64 positions;		/* the standard sample positions */
	u32 state, padded;
	u64 scale[3];
	u64 ta_state;
	u64 ta_tiling[2];
	u32 ta_tiling_word, tiles;
	u64 tpc;		/* bytes of the tail pointer cache */
};

#define S8003_RT_MAX_DIM	8192
#define S8003_RT_SCALE_A	0x3e89309cu
#define S8003_RT_SCALE_B	0x3fddb3d9u
#define S8003_POSITIONS_1X	0x88ull
#define S8003_POSITIONS_4X	0xeaa26e26ull

/* The single-precision float of 1 <= n < 2^24 */
static u32 s8003_f32(u32 n)
{
	u32 bits = fls(n);

	return ((126 + bits) << 23) | ((n << (24 - bits)) & 0x7fffff);
}

/* A normal positive single divided by 1 <= n < 2^24, rounded to nearest even */
static u32 s8003_fdiv(u32 a, u32 n)
{
	u32 shift = fls(n) + 3;
	u64 num = (u64)((a & 0x7fffff) | 0x800000) << shift;
	u32 q = div_u64(num, n), sticky = (u64)q * n != num;
	u32 s = fls(q) - 24, m = q >> s, low = q & ((1u << s) - 1);

	if (low > 1u << (s - 1) || (low == 1u << (s - 1) && (sticky || (m & 1))))
		m++;
	if (m >> 24) {
		m >>= 1;
		s++;
	}
	return ((((a >> 23) & 0xff) - shift + s) << 23) | (m & 0x7fffff);
}

static int s8003_rt_derive(const struct pvr_hwrt_dataset *hwrt, struct s8003_rt *rt)
{
	u32 width = hwrt->width, height = hwrt->height;
	u32 tx = (width + 31) / 32, ty = (height + 31) / 32;
	u32 mx = ALIGN((tx + 3) >> 2, 4), my = ALIGN((ty + 3) >> 2, 4);
	u32 s = hwrt->samples == 4 ? 2 : 1;
	u32 px = mx * s * 4, py = my * s * 4, tpc;

	if (!width || !height || width > S8003_RT_MAX_DIM || height > S8003_RT_MAX_DIM ||
	    (hwrt->samples != 1 && hwrt->samples != 4))
		return -EINVAL;
	tpc = roundup_pow_of_two(max(px, py));
	*rt = (struct s8003_rt) {
		.header = px * py * 5,
		.region = mx * my * s * s * 5,
		.positions = s == 2 ? S8003_POSITIONS_4X : S8003_POSITIONS_1X,
		.state = s == 2 ? 2 : 0,
		.padded = (mx & 0x3ff) << 16 | ((my * s) & 0x3ff),
		.scale = {
			s8003_fdiv(S8003_RT_SCALE_A, width) |
				(u64)s8003_fdiv(S8003_RT_SCALE_A, height) << 32,
			s8003_fdiv(S8003_RT_SCALE_B, width) |
				(u64)s8003_fdiv(S8003_RT_SCALE_B, height) << 32,
			(s8003_f32(width) + (4u << 23)) |
				(u64)(s8003_f32(height) + (4u << 23)) << 32,
		},
		.ta_state = s == 2 ? 5 : 0,
		.ta_tiling = {
			(u64)((ty - 1) << 12 | (tx - 1)) << 32 | ((height - 1) << 16 | (width - 1)),
			(u64)(my << 18 | my << 10 | 3 * my) << 32 | (mx << 18 | mx << 10 | 3 * mx),
		},
		.ta_tiling_word = mx * my,
		.tiles = tx * ty,
		.tpc = (u64)tpc * tpc * 8,
	};
	/*
	 * What userspace sized its buffers for: the dataset's region header
	 * size is the ISP region size in dwords (pvr_drm.h), the region
	 * headers of one of the 16 macrotiles; its tail pointer cache size is
	 * in bytes.
	 */
	if (hwrt->common.rgn_header_size < rt->region / 4 || hwrt->common.tpc_size < rt->tpc)
		return -EINVAL;
	return 0;
}

/*
 * A geometry job's work record: the words Apple's kext sets the same for
 * every render, then userspace's (stream extension), then the target's.
 */
static void s8003_fill_ta(u8 *w, const struct pvr_apple_g5p_cmd_geom *cmd,
			  const struct pvr_hwrt_data *hwrt, const struct s8003_rt *rt)
{
	static const u32 fixed[][2] = {
		{ 0x020, 0x1e3ce508 }, { 0x024, 0x1e3ce508 }, { 0x3a4, 0x00000088 },
		{ 0x3a8, 0x00000002 }, { 0x3c0, 0x00020000 }, { 0x514, 0x08002358 },
		{ 0x528, 0x00000001 },
	};
	const struct pvr_apple_g5p_geom_regs *g = &cmd->g5p;
	u64 tpc = hwrt->data.tail_ptrs_dev_addr;
	unsigned int i;

	memset(w, 0, S8003_TA_W_SIZE);
	for (i = 0; i < ARRAY_SIZE(fixed); i++)
		put32(w + fixed[i][0], fixed[i][1]);
	put64(w + 0x48, g->scratch_ptr[4]);
	put64(w + 0x50, g->scratch_ptr[5]);
	for (i = 0; i < 6; i++) {
		put32(w + 0x58 + i * 4, g->context_pds[0][i]);
		put32(w + 0x70 + i * 4, g->context_pds[1][i]);
	}
	put64(w + 0x88, g->ta_program);
	put64(w + 0x90, g->scratch_base & ~7ull);
	put64(w + 0x98, cmd->cmd.regs.vdm_ctrl_stream_base & ~3ull);
	for (i = 0; i < 4; i++) {
		put32(w + 0xa0 + i * 4, g->resume_pds[0][i]);
		put32(w + 0xb0 + i * 4, g->resume_pds[1][i]);
	}
	for (i = 0; i < 3; i++)
		put32(w + 0xc0 + i * 4, g->ta_pds[i]);
	for (i = 0; i < 4; i++)
		put64(w + 0x468 + i * 8, g->scratch_ptr[i]);
	put64(w + 0x488, g->scratch_ptr[4]);

	put64(w + 0x28, hwrt->data.rgn_header_dev_addr);
	put64(w + 0x30, tpc);
	put64(w + 0x38, rt->ta_state);
	put64(w + 0x40, g->sample_positions ?: rt->positions);
	put64(w + 0x444, tpc);
	put32(w + 0x44c, rt->tpc);
	put64(w + 0x3ac, rt->ta_tiling[0]);
	put64(w + 0x3b4, rt->ta_tiling[1]);
	put32(w + 0x3bc, rt->ta_tiling_word);
}

/* The pixel output's partition words for @width registers and @shift (10, 11 with 4 samples) */
static u32 s8003_fill_output(u8 *w, u32 width, u32 shift, bool g5g)
{
	/* Apple's code per width: 2, 4, 8 */
	u32 code = width == 4 ? 0x10 : width == 8 ? 0x20 : 0;
	u32 count = 0x4000 / (width << shift);
	unsigned int clusters = g5g ? 12 : 6;
	u32 base = g5g ? 0x140 : 0x108;
	unsigned int i;

	put32(w + 0x3c8, count & 0x1f);
	for (i = 0; i < clusters; i++)
		put64(w + base + i * 8, code | (count - 1) << 7 | 0x43);
	return count;
}

static int s8003_fill_3d(u8 *w, const struct pvr_apple_g5p_cmd_frag *cmd,
			 const struct pvr_hwrt_data *hwrt, const struct s8003_rt *rt,
			 bool g5g)
{
	static const u32 fixed[][2] = {
		{ 0x3a4, 0x3f800000 }, { 0x3a8, 0x00000300 }, { 0x3b0, 0x0000001f },
		{ 0x3c0, 0x0023000f }, { 0x3c4, 0x00000408 }, { 0x3c8, 0x00000008 },
		{ 0x3cc, 0x000000f8 }, { 0x6a8, 0x3f800000 }, { 0x6ac, 0x00000300 },
		{ 0x6b0, 0x00000002 }, { 0x868, 0x08002358 },
	};
	/* The record's two places for each ZLS register image (A9X shifts by +0x8/+0x68) */
	static const u16 zls_a9[6][2] = {
		{ 0x80, 0x618 }, { 0x88, 0x628 }, { 0x90, 0x630 },
		{ 0x98, 0x648 }, { 0xa0, 0x650 }, { 0x138, 0x6d0 },
	};
	static const u16 zls_a9x[6][2] = {
		{ 0x88, 0x618 }, { 0x90, 0x628 }, { 0x98, 0x630 },
		{ 0xa0, 0x648 }, { 0xa8, 0x650 }, { 0x1a0, 0x6d0 },
	};
	const u16 (*zls)[2] = g5g ? zls_a9x : zls_a9;
	u32 pshift = g5g ? 8 : 0;	/* 3 phantoms vs 2 */
	const struct rogue_fwif_frag_regs *regs = &cmd->cmd.regs;
	const struct pvr_apple_g5p_frag_regs *g = &cmd->g5p;
	bool resolve = g->flags & PVR_APPLE_G5P_FRAG_MSAA_RESOLVE;
	bool msaa = hwrt->hwrt_dataset->samples == 4;
	u64 positions = g->sample_positions ?: rt->positions;
	u32 width = g->pixel_output_width ?: 2;
	u32 ctl = regs->isp_ctl;
	bool skip = false;
	u32 count;
	unsigned int i;

	if ((width != 2 && width != 4 && width != 8) ||
	    (g->flags & ~PVR_APPLE_G5P_FRAG_MSAA_RESOLVE) || (resolve && !msaa))
		return -EINVAL;
	if (ctl) {
		if ((ctl & ~BIT(17)) != 0x0021000f)
			return -EINVAL;
		skip = !(ctl & BIT(17)) && !resolve;
	}

	memset(w, 0, S8003_3D_W_SIZE);
	for (i = 0; i < ARRAY_SIZE(fixed); i++)
		put32(w + fixed[i][0], fixed[i][1]);
	for (i = 0; i < 8; i++)
		put32(w + 0x5b8 + i * 4, g->background[i]);
	put32(w + 0xb0 + pshift, g->background[0]);
	put32(w + 0xb4 + pshift, g->background[1]);
	for (i = 4; i < 8; i++)
		put32(w + 0xc0 + pshift + (i - 4) * 4, g->background[i]);
	/* The kext's upload has the halves of the first end-of-tile pair swapped */
	put32(w + 0x3b4, g->eot[1]);
	put32(w + 0x3b8, g->eot[0]);
	put32(w + 0x3bc, g->eot[2]);
	for (i = 0; i < 3; i++) {
		put32(w + 0x680 + i * 4, g->eot[i]);
		put32(w + 0x694 + i * 4, g->eot_resume[i]);
	}
	put32(w + 0x600, g->restore[0]);
	put32(w + 0x604, g->restore[1]);
	put32(w + 0x610, g->restore[2]);
	put32(w + 0x614, g->restore[3]);

	put64(w + 0x60, regs->isp_scissor_base & ~3ull);
	put64(w + 0x4a0, regs->isp_scissor_base);
	put64(w + 0x68, regs->isp_dbias_base & ~3ull);
	put64(w + 0x490, regs->isp_dbias_base);
	put64(w + 0x70, regs->isp_oclqry_base);
	put64(w + 0x78, regs->isp_oclqry_base);
	if (g5g)
		put64(w + 0x80, regs->isp_oclqry_base);
	put64(w + 0xb8 + pshift, g->background_texture);
	put64(w + 0x5f0, g->background_texture);
	put32(w + 0x3a4, regs->isp_bgobjdepth);
	put32(w + 0x6a8, regs->isp_bgobjdepth);
	put32(w + 0x3a8, regs->isp_bgobjvals);
	put32(w + 0x6ac, regs->isp_bgobjvals);
	for (i = 0; i < 6; i++) {
		put64(w + zls[i][0], g->zls[i]);
		put64(w + zls[i][1], g->zls[i]);
	}
	put32(w + 0x3cc, (width == 4 ? 1 : width == 8 ? 2 : 0) | 0xf8);
	put32(w + 0x6b0, width);
	count = s8003_fill_output(w, width, 10, g5g);
	if (g5g)
		put32(w + 0x3c4, min(count, 2u) * 0x00040404);

	put64(w + 0x20, hwrt->data.rgn_header_dev_addr);
	put64(w + 0x28, rt->positions);
	put32(w + 0x30, rt->state);
	put32(w + 0x34, rt->padded);
	put32(w + 0x38, rt->region);
	put64(w + 0x3c, rt->scale[0]);
	put64(w + 0x44, rt->scale[1]);
	put64(w + 0x4c, rt->scale[2]);
	put64(w + 0x58, positions);
	put32(w + 0xa8 + pshift, rt->region >> 2);
	put32(w + 0x3a0, rt->padded);
	put64(w + 0x3d0, rt->scale[0]);
	put64(w + 0x3d8, rt->scale[1]);
	put32(w + 0x3e0, lower_32_bits(rt->scale[2]));
	put32(w + 0x3e4, lower_32_bits(rt->scale[0]));

	/*
	 * Four samples: the AA mode, ISP_CTL without the last pass (and with
	 * the resolve), and half the output partitions for the width.
	 */
	if (msaa) {
		u32 mode;

		count = s8003_fill_output(w, width, 11, g5g);
		mode = min(count, 2u);
		put32(w + 0x3c0, (0x0023000f & ~(0xfu | BIT(21))) | 0x7 |
				 (resolve ? BIT(17) : 0) | (mode - 1) << 21);
		put32(w + 0x3c4, mode * (g5g ? 0x00040404 : 0x204));
		put64(w + 0xd0 + pshift, rt->state);
		put32(w + 0x86c, resolve);
	}
	if (skip)
		put32(w + 0x3c0, get_unaligned_le32(w + 0x3c0) & ~BIT(17));
	return 0;
}

/* Where job @seq of a render channel has its command, record and microsequence */
struct s8003_job_slot {
	u32 cmd, w, useq, times;
};

static struct s8003_job_slot s8003_slot_of(u32 seq, bool frag)
{
	if (seq & 1)
		return (struct s8003_job_slot) {
			S8003_CH_CMD, S8003_CH_W, frag ? S8003_CH_3D_USEQ : S8003_CH_TA_USEQ,
			S8003_CH_TIMES,
		};
	return (struct s8003_job_slot) {
		S8003_CH_SLOT1, S8003_CH_SLOT1 + S8003_CMD_SIZE,
		S8003_CH_SLOT1 + S8003_CMD_SIZE + S8003_3D_W_SIZE, S8003_CH_TIMES + 16,
	};
}

/*
 * Submissions wait for last_seq - 1 before reusing either of the two records:
 * the prior occupant of s8003_slot_of(last_seq + 1) is last_seq - 1. Preserve
 * its result before fill_ta/fill_3d clears W. Failed fills do not count it.
 */
static u64 s8003_job_ticks(u8 *p, u32 seq, bool frag)
{
	struct s8003_job_slot at = s8003_slot_of(seq, frag);

	dma_rmb();
	return get_unaligned_le64(p + at.w + (frag ? 0x8ac : 0x550));
}

/* What the 3D engine is waited for between a fragment job's start and finish */
static const u32 s8003_3d_wait[] = {
	0x201,	    0x138204,  0x10,   0x8388204, 0,	  0x104000a, 0x1f,
	0x1f,	    0x8388204, 1,      0x104000a, 0x1f,	  0x1f,	     0xf48008,
	0x10000015, 4,	       0,      0x14,	  0x109f, 0x13000a,  0x4000,
	0x4000,	    0x138204,  0x4000, 0x8388204, 0,	  0x104000a, 8,
	8,	    0x8388204, 1,      0x104000a, 8,	  8,
};

static u8 *useq_put(u8 *out, const u32 *words, unsigned int n)
{
	for (; n--; out += 4)
		put32(out, *words++);
	return out;
}

/*
 * The parts of render job @seq that are the kernel's, around the record's
 * image at the job's slot of the channel page @p: the record's links (slot,
 * dependency object, PM set and its scene record, microsequence, stamps), the
 * microsequence, the command and both pointer-ring entries. @pm is the PM
 * set's META address, @pm_id its number. Without @pm_record a geometry job
 * waits for its set's last record-carrying TA, already complete. This is
 * AGXTACommandDescriptor_preparePMAndWork (0xfffffff006cb9afc): a steady TA
 * takes the PM stamp set at +0x40; a rebuild takes the full set. Backing is
 * rebuilt only on a generation change (0xfffffff006cb1940). A fragment job
 * waits at @wait_stamp for @wait_seq, its geometry job's stamp.
 */
static void s8003_job_write(struct pvr_apple_s8003 *s, u8 *p, u32 addr, u32 global, u32 pm,
			    u32 pm_id, u32 slot, bool frag, u32 seq, u32 wait_stamp, u32 wait_seq,
			    bool pm_record, u64 gpu_ticks, bool op_f)
{
	struct s8003_job_slot at = s8003_slot_of(seq, frag);
	u32 w = addr + at.w, record = pm + S8003_PM_RECORD;
	u32 stamp = addr + S8003_CH_STAMP, times = addr + at.times;
	/* In the record: the microsequence's result, and where its timestamps go */
	u32 result = w + (frag ? 0x8ac : 0x550), time = w + (frag ? 0x8b4 : 0x558);
	u32 ring = (2 * (seq - 1)) % S8003_CH_ENTRIES;
	u8 *work = p + at.w, *cmd = p + at.cmd, *useq = p + at.useq;
	const u32 time_start[] = { 0x80000018, result, time, time, seq };
	const u32 time_end[] = { 0x18, result, time, time + 4, seq };
	const u32 wait_ta = 0x801, end = 0x40000017;

	if (gpu_ticks) {
		s->gpu_ticks[frag] += gpu_ticks;
		s->gpu_jobs[frag]++;
	} else {
		s->gpu_zero[frag]++;
	}

	put32(work + (frag ? 0x8ac : 0x550), 0);
	put32(work + (frag ? 0x8b0 : 0x554), 0);
	put32(work + (frag ? 0x8b4 : 0x558), times);
	put32(work + (frag ? 0x8b8 : 0x55c), times + 8);
	memset(p + at.times, 0, 16);
	memset(useq, 0, frag ? S8003_3D_USEQ_SIZE : S8003_TA_USEQ_SIZE);
	put32(work, frag);
	put32(work + 4, slot);
	put32(work + (frag ? 0x14 : 0xc), addr + S8003_CH_DEP);
	put32(work + (frag ? 0x18 : 0x14), pm);
	if (!frag)
		put32(work + 0x10, pm_id);
	put32(work + (frag ? 0x1c : 0x18), record);
	put32(work + (frag ? 0xc : 0x454), addr + at.useq);
	put32(work + (frag ? 0x10 : 0x458), frag ? S8003_3D_USEQ_SIZE : S8003_TA_USEQ_SIZE);
	put32(work + (frag ? 0x888 : 0x52c), stamp);
	put32(work + (frag ? 0x88c : 0x530), stamp + 4);
	put32(work + (frag ? 0x890 : 0x534), seq);
	put32(work + (frag ? 0x894 : 0x538), frag);
	put32(work + (frag ? 0x898 : 0x53c), frag);
	put32(work + (frag ? 0x8a0 : 0x544), seq);

	if (frag) {
		/*
		 * The A8X's 19H394 firmware retires the 3D through the stamp block at
		 * record +0x878: the A9 form's block sits at +0x888, so its
		 * store went to a zero address. Apple's start/finish words point 0x10
		 * lower too (W+0x868), at a word that must stay 0 (op 0x26 branches on it).
		 */
		const u32 w87c = get32(work + 0x87c), w884 = get32(work + 0x884);
		const u32 stamp_at = op_f ? w + 0x868 : w + 0x878;
		const u32 start[] = {
			0x25, w + 0x3a0, w + 0x58, record, global + 0x724, w + 0x7f0, w + 0x7f4,
			stamp_at, addr, w, slot, 0, pm_id, get32(work + 0x800), 0, 1, w + 0x6d8,
			w87c, w884, 0, seq,
		};
		const u32 op_f_words[] = { 0xf, global + 0x724, 0x14 };
		const u32 finish[] = {
			0x26, seq, stamp + 4, seq, record, pm, 1, global + 0x724, stamp_at,
			w + 0x7f0, addr, w, slot, w + 0x6d8, 0, w87c,
			w884, (u32)-(0x104 + (op_f ? 4 * ARRAY_SIZE(op_f_words) : 0)),
		};

		if (op_f) {
			put32(work + 0x868, 0);
			put32(work + 0x878, stamp);
			put32(work + 0x87c, stamp + 4);
			put32(work + 0x880, seq);
		}
		useq = useq_put(useq, start, ARRAY_SIZE(start));
		useq = useq_put(useq, time_start, ARRAY_SIZE(time_start));
		if (op_f) {	/* the A8X: Apple's 19H394 list has {0xf, the 3D object + 0x724, 0x14} right after {0x201, 0x138204, 0x10} (the A9's list lacks them) */
			useq = useq_put(useq, s8003_3d_wait, 3);
			useq = useq_put(useq, op_f_words, ARRAY_SIZE(op_f_words));
			useq = useq_put(useq, s8003_3d_wait + 3, ARRAY_SIZE(s8003_3d_wait) - 3);
		} else {
			useq = useq_put(useq, s8003_3d_wait, ARRAY_SIZE(s8003_3d_wait));
		}
		useq = useq_put(useq, time_end, ARRAY_SIZE(time_end));
		useq = useq_put(useq, finish, ARRAY_SIZE(finish));
	} else {
		const u32 start[] = {
			0x23, w + 0x3a4, w + 0x20, record, global + 0x724, addr, slot, 0, pm_id,
			0, 0, 0, w + 0x464, get32(work + 0x51c), get32(work + 0x520), 0, seq,
		};
		const u32 finish[] = {
			0x24, record, pm, global + 0x724, addr, slot, 0, w + 0x464,
			get32(work + 0x51c), get32(work + 0x520), seq, stamp + 4, seq,
			(u32)-0x70,
		};

		useq = useq_put(useq, start, ARRAY_SIZE(start));
		useq = useq_put(useq, time_start, ARRAY_SIZE(time_start));
		useq = useq_put(useq, &wait_ta, 1);
		useq = useq_put(useq, time_end, ARRAY_SIZE(time_end));
		useq = useq_put(useq, finish, ARRAY_SIZE(finish));
	}
	useq_put(useq, &end, 1);

	memset(cmd, 0, S8003_CMD_SIZE);
	if (frag) {
		put32(cmd, S8003_CMD_WAIT);
		put32(cmd + 4, wait_stamp);
		put32(cmd + 8, wait_seq);
		put32(cmd + 12, wait_seq & 0x7fffffff);
	} else if (pm_record) {
		put32(cmd, S8003_CMD_PM);
		put32(cmd + 4, slot);
		put32(cmd + 8, pm_id);
		put32(cmd + 12, pm);
	} else {
		put32(cmd, S8003_CMD_WAIT);
		put32(cmd + 4, wait_stamp);
		put32(cmd + 8, wait_seq);
		put32(cmd + 12, wait_seq & 0x7fffffff);
	}
	put32(p + S8003_CH_RING + ring * 4, addr + at.cmd);
	put32(p + S8003_CH_RING + ((ring + 1) % S8003_CH_ENTRIES) * 4, w);
}

/*
 * Tell the firmware that @engine's pointer ring is filled up to @end: an
 * entry of the engine's work ring, the host's watermark, the work ring's
 * producer index, the doorbell. The doorbell is rung unless the job's own
 * stamps show it done: ringing for an entry the firmware took already adds
 * no work, and a job that was not rung for waited until something else woke
 * the firmware (a second of silence with two jobs in flight, then a lost
 * job, on the iPad 5).
 */
static int s8003_publish(struct pvr_apple *apple, enum pvr_apple_engine engine, u32 seq, u32 end)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	u32 fw_engine = s8003_engine(engine);
	u8 *ctl = s8003_object(s, S8003_WORK_CTL + 4 * fw_engine);
	u8 *ring = s8003_object(s, S8003_WORK_RING + 4 * fw_engine);
	u32 stamp = engine == APPLE_ENGINE_COMPUTE ? S8003_CU_STAMP : S8003_CH_STAMP;
	u8 *p = s8003_channel(s, engine), *entry;
	u32 start = ring_read(ctl, S8003_RING_PRODUCER), consumer;
	int err;

	if (start >= APPLE_RING_ENTRIES)
		return -EPROTO;
	/* The firmware takes a work-ring entry at once; the ring never holds two */
	err = read_poll_timeout(s8003_ring_consumer, consumer, consumer == start, 20,
				S8003_RING_TIMEOUT_US, false, apple, ctl);
	if (err)
		return err;
	entry = ring + start * S8003_DC_SIZE;
	memset(entry, 0, S8003_DC_SIZE);
	put32(entry, fw_engine);
	put32(entry + 4, s8003_channel_addr(s, engine));
	put32(entry + 8, end);
	wmb();
	put32(p + S8003_CH_CTL + S8003_CH_CTL_HOST, end);
	wmb();
	if (engine == APPLE_ENGINE_GEOM || engine == APPLE_ENGINE_FRAG)
		WRITE_ONCE(s->a9_kick[engine == APPLE_ENGINE_FRAG][seq & 1],
			   arch_timer_read_counter());
	WRITE_ONCE(*(__le32 *)(ctl + S8003_RING_PRODUCER),
		   cpu_to_le32((start + 1) % APPLE_RING_ENTRIES));
	mb();
	if ((s32)(get32(p + stamp) - seq) >= 0 && (s32)(get32(p + stamp + 4) - seq) >= 0)
		return 0;
	/* Compute has no doorbell of its own in Apple's kext: the geometry engine's wakes the scheduler */
	return s8003_doorbell(apple, engine == APPLE_ENGINE_FRAG ? ROGUE_CR_MTS_SCHEDULE_DM_DM1 :
								    ROGUE_CR_MTS_SCHEDULE_DM_DM0);
}

/* Whether a PM set holds no scene the firmware still works on */
static bool s8003_pm_idle(struct pvr_apple *apple, const struct s8003_pm *pm)
{
	struct pvr_apple_s8003 *s = apple->chip_data;

	if (pm->scene != s->gen)
		return true;
	if (pm->td_seq)
		return (s32)(pvr_apple_s8003_engine_done(apple, APPLE_ENGINE_FRAG) - pm->td_seq) >= 0;
	return false;
}

/*
 * Whether a geometry job on @pm, which needs @blocks, may go without the PM
 * record, which has the firmware rebuild the set's free list from its block
 * list: the set is not built anew for the job, and its last scene ran to its
 * end in this start of the firmware (both jobs handed over, the fragment job
 * done, no fault). A scene without a fragment job gave no pages back.
 */
static bool s8003_pm_clean(struct pvr_apple *apple, const struct s8003_pm *pm, u32 blocks)
{
	struct pvr_apple_s8003 *s = apple->chip_data;

	return pm->rec_seq && pm->clean && pm->built == s->gen && pm->blocks >= blocks &&
	       pm->scene == s->gen && pm->td_seq && !READ_ONCE(apple->fault) &&
	       (s32)(pvr_apple_s8003_engine_done(apple, APPLE_ENGINE_FRAG) - pm->td_seq) >= 0;
}

/*
 * The firmware reports, at 0x40 of a set's list page, the most pages of the
 * pool a scene used and a margin (4 KiB pages) and a request for more
 * blocks; 0x60 is 1 once the host took them. Apple's kext grows the pool
 * from them between scenes (AGXParameterManagementMeta::
 * growPoolFromFirmwareFeedback): to three times the high-water mark or the
 * margin plus a block, else by the request, at most every 0x3d0901 ticks
 * of 24 MHz.
 */
#define S8003_PM_FEEDBACK		0x40
#define S8003_PM_FEEDBACK_TAKEN		0x60
#define S8003_PM_FEEDBACK_MS		167
#define S8003_PM_GROW_MAX		8	/* blocks per request */

/* Take a VM's idle sets' feedback; submit_lock held */
static void s8003_pm_feedback(struct pvr_apple *apple, struct s8003_vm *vm)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	ktime_t now = ktime_get();
	unsigned int i;

	lockdep_assert_held(&apple->submit_lock);
	if (!apple->booted || (vm->fb_at && ktime_ms_delta(now, vm->fb_at) < S8003_PM_FEEDBACK_MS))
		return;
	for (i = 0; i < ARRAY_SIZE(vm->pm); i++) {
		struct s8003_pm *pm = &vm->pm[i];
		u32 high, margin, request, target;
		u8 *list;

		if (pm->set < 0 || pm->built != s->gen || !s8003_pm_idle(apple, pm))
			continue;
		list = s->pmsets.map + pm->set * S8003_PM_SET_SIZE + PVR_DEVICE_PAGE_SIZE;
		if (get32(list + S8003_PM_FEEDBACK_TAKEN) == 1)
			continue;
		rmb();	/* the flag before the words it covers */
		high = get32(list + S8003_PM_FEEDBACK);
		margin = get32(list + S8003_PM_FEEDBACK + 4);
		request = min(get32(list + S8003_PM_FEEDBACK + 12), (u32)S8003_PM_GROW_MAX);
		WRITE_ONCE(pm->fb_high, high);
		WRITE_ONCE(pm->fb_margin, margin);
		WRITE_ONCE(pm->fb_request, request);
		put32(list + S8003_PM_FEEDBACK_TAKEN, 1);
		wmb();
		vm->fb_at = now;
		/* Not from this pool: ignored */
		if (high > pm->blocks * 32 || margin > S8003_PM_BLOCKS_MAX * 32)
			continue;
		target = DIV_ROUND_UP(max(3 * high, 32 + margin), 32);
		if (target <= pm->blocks && request)
			target = pm->blocks + request;
		target = min(target, S8003_PM_BLOCKS_MAX);
		if (target <= max(vm->fb_blocks, pm->blocks))
			continue;
		vm->fb_blocks = target;
		dev_dbg(apple_dev(apple),
			"PM pool VM=%p grows to %u blocks from feedback: high-water %u pages, margin %u, request %u\n",
			vm->vm_ctx, target, high, margin, request);
	}
}

/*
 * A VM with a scene the firmware still works on keeps everything: it can hold
 * two, and pvr_vm_job_ran() knows the newer one only. The PM may still write
 * the sets of the last two scenes' VMs, which are not user memory: from those
 * only what no job of the VM's last scene named goes.
 */
static enum pvr_apple_evict pvr_apple_s8003_vm_evictable(struct pvr_apple *apple,
							 struct pvr_vm_context *vm_ctx)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	struct s8003_vm *vm = xa_load(&s->vms, (unsigned long)vm_ctx);
	unsigned int i;

	lockdep_assert_held(&apple->submit_lock);
	if (!vm || READ_ONCE(apple->fault))
		return PVR_APPLE_EVICT_NONE;
	if (vm->attached != s->gen)
		return PVR_APPLE_EVICT_ALL;
	if (!apple->booted)
		return PVR_APPLE_EVICT_NONE;
	for (i = 0; i < ARRAY_SIZE(vm->pm); i++)
		if (!s8003_pm_idle(apple, &vm->pm[i]))
			return PVR_APPLE_EVICT_NONE;
	if (s->pm_last == vm || s->pm_prev == vm)
		return PVR_APPLE_EVICT_UNNAMED;
	return PVR_APPLE_EVICT_ALL;
}

/*
 * The A7's and A8's veto. Their jobs go through t7000_submit_geom() and
 * t7000_submit_frag(), which keep no PM sets in vm->pm[]: S8003's check
 * would find every VM idle. A stopped firmware reads no VM, and its next
 * start knows none (s8003_jobs_reset()). A running one may read three:
 * a VM with an open scene (its geometry job submitted, its fragment job
 * not), the last geometry job's, and the last fragment record's, which a
 * partial render in any later geometry job replays until that job's own
 * fragment job is written. It reads them through those jobs' records, so
 * from such a VM only what no job of its last scene named goes. Everything
 * else this check leaves to pvr_vm_evict_bo(): the jobs done and a quiet
 * period.
 */
static enum pvr_apple_evict t7000_vm_evictable(struct pvr_apple *apple,
					       struct pvr_vm_context *vm_ctx)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	struct s8003_vm *vm = xa_load(&s->vms, (unsigned long)vm_ctx);

	lockdep_assert_held(&apple->submit_lock);
	if (!vm || READ_ONCE(apple->fault))
		return PVR_APPLE_EVICT_NONE;
	if (!apple->booted || vm->attached != s->gen)
		return PVR_APPLE_EVICT_ALL;
	if (vm->t7000.open || s->t7000_geom_vm == vm || s->t7000_frag_vm == vm)
		return PVR_APPLE_EVICT_UNNAMED;
	return PVR_APPLE_EVICT_ALL;
}

#define S8003_FW_TICKS_PER_US		24

static bool s8003_pick_end(u64 w0, u64 w1, u64 kick, u64 now, u64 run_ticks,
			   u64 *end_out, bool *picked_w1)
{
	if (!kick || now < kick)
		return false;
	if (w1 >= kick && w1 <= now && w1 - kick >= run_ticks) {
		*end_out = w1;
		*picked_w1 = true;
		return true;
	}
	if (w0 >= kick && w0 <= now && w0 - kick >= run_ticks) {
		*end_out = w0;
		*picked_w1 = false;
		return true;
	}
	return false;
}

/*
 * A9 per-phase firmware timestamps, called under fence_lock with interrupts
 * off when a job retires. Reads shared channel memory only -- never GPU MMIO.
 */
static void s8003_job_retired(struct pvr_apple *apple, enum pvr_apple_engine engine, u32 seq)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	bool frag = engine == APPLE_ENGINE_FRAG;
	struct s8003_job_slot at;
	const u8 *p;
	ktime_t now_kt, irq_at;
	u64 now, kick, w0, w1, run, run_ticks, end, start, tail_us;
	u32 freq;
	bool ok, picked_w1 = false, log_raw;
	struct t7000_phases *ph;
	s64 irq_us;

	if (engine == APPLE_ENGINE_COMPUTE)
		return;

	p = s8003_channel(s, engine);
	at = s8003_slot_of(seq, frag);
	dma_rmb();
	if (get32(p + at.w + (frag ? 0x890 : 0x534)) != seq) {
		s->a9_skipped[frag]++;
		return;
	}

	now_kt = ktime_get();
	now = arch_timer_read_counter();
	freq = arch_timer_get_cntfrq() / 1000000;
	if (!freq)
		return;

	w0 = get_unaligned_le64(p + at.times);
	w1 = get_unaligned_le64(p + at.times + 8);
	run = get_unaligned_le64(p + at.w + (frag ? 0x8ac : 0x550));
	kick = READ_ONCE(s->a9_kick[frag][seq & 1]);
	run_ticks = mul_u64_u32_div(run, freq, S8003_FW_TICKS_PER_US);

	ok = s8003_pick_end(w0, w1, kick, now, run_ticks, &end, &picked_w1);
	log_raw = s->a9_raw_logged[frag] < 4;
	if (log_raw)
		s->a9_raw_logged[frag]++;
	if (!ok) {
		s->a9_raw_bad[frag]++;
		if (s->a9_bad_logged[frag] < 4) {
			s->a9_bad_logged[frag]++;
			log_raw = true;
		}
	}
	if (log_raw)
		dev_dbg(apple_dev(apple),
			 "A9 timeline raw: engine %d seq %u kick %#llx now %#llx w0 %#llx w1 %#llx result %#llx\n",
			 engine, seq, kick, now, w0, w1, run);
	if (!ok)
		return;

	if (picked_w1)
		s->a9_end_w1[frag]++;
	else
		s->a9_end_w0[frag]++;

	start = end - run_ticks;
	tail_us = (now - end) / freq;
	ph = &s->a9_ph[frag];
	pvr_apple_stat_add(&ph->wait, (start - kick) / freq);
	pvr_apple_stat_add(&ph->run, (end - start) / freq);
	pvr_apple_stat_add(&ph->tail, tail_us);

	irq_at = READ_ONCE(apple->irq_at);
	irq_us = irq_at && !ktime_after(irq_at, now_kt) ? ktime_us_delta(now_kt, irq_at) : -1;
	if (irq_us >= 0 && irq_us <= tail_us) {
		pvr_apple_stat_add(&ph->end_to_irq, tail_us - irq_us);
		pvr_apple_stat_add(&ph->irq_to_signal, irq_us);
	} else {
		pvr_apple_stat_add(&ph->end_to_check, tail_us);
	}

	if (!frag) {
		u32 dep = READ_ONCE(s->a9_ta_dep[seq & 1]);

		s->a9_ta_end[seq & 3] = end;
		s->a9_ta_end_seq[seq & 3] = seq;
		if (dep) {
			u64 dep_end = 0;
			bool have_dep = false;

			if (s->a9_frag_end_seq[dep & 3] == dep) {
				dep_end = s->a9_frag_end[dep & 3];
				have_dep = true;
			} else {
				const u8 *fp = s8003_channel(s, APPLE_ENGINE_FRAG);
				struct s8003_job_slot fat = s8003_slot_of(dep, true);

				if (get32(fp + fat.w + 0x890) == dep) {
					u64 fw0 = get_unaligned_le64(fp + fat.times);
					u64 fw1 = get_unaligned_le64(fp + fat.times + 8);
					u64 frun = get_unaligned_le64(fp + fat.w + 0x8ac);
					u64 fkick = READ_ONCE(s->a9_kick[1][dep & 1]);
					u64 frun_ticks = mul_u64_u32_div(frun, freq,
									 S8003_FW_TICKS_PER_US);
					bool dummy;

					have_dep = s8003_pick_end(fw0, fw1, fkick, now,
								  frun_ticks, &dep_end, &dummy);
				}
			}
			if (have_dep && start >= dep_end && (start - dep_end) / freq <= USEC_PER_SEC)
				pvr_apple_stat_add(&s->a9_dep_to_start, (start - dep_end) / freq);
		}
	} else {
		u32 ta_seq = READ_ONCE(s->a9_frag_ta[seq & 1]);

		s->a9_frag_end[seq & 3] = end;
		s->a9_frag_end_seq[seq & 3] = seq;
		if (ta_seq && s->a9_ta_end_seq[ta_seq & 3] == ta_seq) {
			u64 ta_end = s->a9_ta_end[ta_seq & 3];

			if (start >= ta_end && (start - ta_end) / freq <= USEC_PER_SEC)
				pvr_apple_stat_add(&ph->ta_to_3d, (start - ta_end) / freq);
		}
	}
}

static void s8003_debugfs_reset(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	unsigned int i;

	if (!s)
		return;
	memset(s->a9_ph, 0, sizeof(s->a9_ph));
	memset(&s->a9_dep_to_start, 0, sizeof(s->a9_dep_to_start));
	memset(s->a9_end_w0, 0, sizeof(s->a9_end_w0));
	memset(s->a9_end_w1, 0, sizeof(s->a9_end_w1));
	memset(s->a9_raw_bad, 0, sizeof(s->a9_raw_bad));
	memset(s->a9_skipped, 0, sizeof(s->a9_skipped));
	memset(s->a9_ta_end_seq, 0, sizeof(s->a9_ta_end_seq));
	memset(s->a9_frag_end_seq, 0, sizeof(s->a9_frag_end_seq));
	WRITE_ONCE(s->fw_dep_geom, 0);
	WRITE_ONCE(s->fw_dep_frag, 0);
	WRITE_ONCE(s->fw_dep_frag_ring, 0);
	WRITE_ONCE(s->fw_dep_cpu, 0);
	WRITE_ONCE(s->pm_records, 0);
	for (i = 0; i < S8003_REFUSALS; i++)
		atomic64_set(&s->refused[i], 0);
}

static void s8003_phase_stat_show(struct seq_file *m, const char *label,
				  const struct pvr_apple_stat *st)
{
	seq_printf(m, " %s %llu/%llu/%llu/%llu", label, st->last,
		   st->n ? div64_u64(st->sum, st->n) : 0, st->max, st->n);
}

static void s8003_debugfs_show(struct pvr_apple *apple, struct seq_file *m)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	struct s8003_vm *vm;
	unsigned long index, flags;
	unsigned int i;

	if (!s)
		return;

	seq_printf(m, "gpu_ns geometry %llu fragment %llu jobs %llu %llu zero %llu %llu\n",
		   mul_u64_u32_div(READ_ONCE(s->gpu_ticks[0]), 125, 3),
		   mul_u64_u32_div(READ_ONCE(s->gpu_ticks[1]), 125, 3),
		   READ_ONCE(s->gpu_jobs[0]), READ_ONCE(s->gpu_jobs[1]),
		   READ_ONCE(s->gpu_zero[0]), READ_ONCE(s->gpu_zero[1]));
	seq_printf(m, "fw_deps geom %llu frag %llu (ta %llu ring %llu) cpu_fallback %llu pm_records %llu\n",
		   READ_ONCE(s->fw_dep_geom),
		   READ_ONCE(s->fw_dep_frag) + READ_ONCE(s->fw_dep_frag_ring),
		   READ_ONCE(s->fw_dep_frag), READ_ONCE(s->fw_dep_frag_ring),
		   READ_ONCE(s->fw_dep_cpu), READ_ONCE(s->pm_records));
	seq_puts(m, "a9 refused");
	for (i = 0; i < S8003_REFUSALS; i++)
		seq_printf(m, " %s %lld", s8003_refusal_name[i],
			   (long long)atomic64_read(&s->refused[i]));
	seq_putc(m, '\n');

	for (i = 0; i < 2; i++) {
		struct pvr_apple_stat wait, run, tail, end_to_irq, irq_to_signal;
		struct pvr_apple_stat end_to_check, handoff;
		u64 w0, w1, bad, skipped;

		spin_lock_irqsave(&apple->fence_lock, flags);
		wait = s->a9_ph[i].wait;
		run = s->a9_ph[i].run;
		tail = s->a9_ph[i].tail;
		end_to_irq = s->a9_ph[i].end_to_irq;
		irq_to_signal = s->a9_ph[i].irq_to_signal;
		end_to_check = s->a9_ph[i].end_to_check;
		handoff = i ? s->a9_ph[i].ta_to_3d : s->a9_dep_to_start;
		w0 = s->a9_end_w0[i];
		w1 = s->a9_end_w1[i];
		bad = s->a9_raw_bad[i];
		skipped = s->a9_skipped[i];
		spin_unlock_irqrestore(&apple->fence_lock, flags);

		seq_printf(m, "a9 %s phases_us", i ? "fragment" : "geometry");
		s8003_phase_stat_show(m, "kick_to_start", &wait);
		s8003_phase_stat_show(m, "run", &run);
		s8003_phase_stat_show(m, "end_to_signal", &tail);
		s8003_phase_stat_show(m, "end_to_irq", &end_to_irq);
		s8003_phase_stat_show(m, "irq_to_signal", &irq_to_signal);
		s8003_phase_stat_show(m, "end_to_check", &end_to_check);
		s8003_phase_stat_show(m, i ? "ta_end_to_start" : "dep_end_to_start", &handoff);
		seq_printf(m, "; end_w0 %llu end_w1 %llu bad %llu skipped %llu\n",
			   w0, w1, bad, skipped);
	}
	mutex_lock(&apple->submit_lock);
	seq_printf(m, "a9 pm pools bytes %lld (shared pools %u x %u blocks) guard_waits %lld\n",
		   atomic64_read(&s->pm_pool_bytes), READ_ONCE(s->pm_shared_count),
		   S8003_PM_BLOCKS_MAX,
		   atomic64_read(&s->pm_guard_waits));
	xa_for_each(&s->vms, index, vm) {
		for (i = 0; i < ARRAY_SIZE(vm->pm); i++) {
			struct s8003_pm *pm = &vm->pm[i];
			const u8 *control;
			const char *pool;

			if (pm->set < 0)
				continue;
			control = s->pmsets.map + pm->set * S8003_PM_SET_SIZE;
			pool = pm->shared ? "shared" : (pm->pool ? "own" : "none");
			seq_printf(m, "a9 pm vm %p set %d blocks %u %s ready %d idle %d "
				   "fb_high %u margin %u request %u fb_blocks %u "
				   "ctl20 %u ctl24 %u ctl3c %#x ctl40 %#x ctl54 %u ctl58 %u\n",
				   vm->vm_ctx, pm->set, pm->blocks, pool, pm->ready,
				   s8003_pm_idle(apple, pm), READ_ONCE(pm->fb_high),
				   READ_ONCE(pm->fb_margin), READ_ONCE(pm->fb_request),
				   vm->fb_blocks, get32(control + 0x20), get32(control + 0x24),
				   get32(control + 0x3c), get32(control + 0x40),
				   get32(control + 0x54), get32(control + 0x58));
		}
	}
	mutex_unlock(&apple->submit_lock);
}

/* Publish capacity only once its pages, CPU maps and aux VA are ready.
 * Worker readers hold submit_lock; the atomic arming callback holds set_lock.
 */
static void s8003_pm_mark_ready(struct pvr_apple_s8003 *s, struct s8003_pm *pm)
{
	unsigned long flags;

	lockdep_assert_held(&s->apple->submit_lock);
	spin_lock_irqsave(&s->set_lock, flags);
	pm->ready = true;
	spin_unlock_irqrestore(&s->set_lock, flags);
}

static int s8003_pm_shared_get(struct pvr_apple *apple, unsigned int i)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	struct pvr_gem_object *obj;
	void *map;
	int err = 0;

	mutex_lock(&s->pm_shared_lock);
	if (s->pm_shared[i].obj)
		goto out;
	obj = pvr_gem_object_create(apple->pvr_dev,
				    S8003_PM_BLOCKS_MAX * S8003_PM_BLOCK_SIZE,
				    PVR_BO_FW_FLAGS_DEVICE_CACHED);
	if (IS_ERR(obj)) {
		err = PTR_ERR(obj);
		goto out;
	}
	map = pvr_gem_object_vmap(obj);
	if (IS_ERR(map)) {
		err = PTR_ERR(map);
		pvr_gem_object_put(obj);
		goto out;
	}
	s->pm_shared[i].obj = obj;
	s->pm_shared[i].map = map;
	s->pm_shared[i].zeroed = 0;
	WRITE_ONCE(s->pm_shared_count, s->pm_shared_count + 1);
	atomic64_add(pvr_gem_object_size(obj), &s->pm_pool_bytes);
out:
	mutex_unlock(&s->pm_shared_lock);
	return err;
}

static int s8003_prepare_job(struct pvr_apple *apple, struct pvr_job *job)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	struct s8003_vm *vm = xa_load(&s->vms, (unsigned long)job->ctx->vm_ctx);
	struct s8003_rt rt;
	u32 blocks;
	unsigned int i;
	int err;

	if (job->type != DRM_PVR_JOB_TYPE_GEOMETRY)
		return 0;
	if (!vm)
		return -EINVAL;
	err = s8003_rt_derive(job->hwrt->hwrt_dataset, &rt);
	if (err)
		return err;
	blocks = min_t(u32, max(DIV_ROUND_UP(job->hwrt->hwrt_dataset->free_lists[0]->initial_num_pages, 32),
			       DIV_ROUND_UP(50 + rt.tiles, 32)), S8003_PM_BLOCKS_MAX);
	mutex_lock(&vm->prepare_lock);
	mutex_lock(&apple->submit_lock);
	s8003_vm_reserve_sets(apple, vm->vm_ctx);
	/* The firmware's feedback (s8003_pm_feedback()) is a floor for the next pool. */
	blocks = max(blocks, min(vm->fb_blocks, S8003_PM_BLOCKS_MAX));
	mutex_unlock(&apple->submit_lock);
	if (vm->pm[0].set < 0) {
		err = -ENOMEM;
		goto out;
	}
	for (i = 0; i < ARRAY_SIZE(vm->pm); i++) {
		struct s8003_pm *pm = &vm->pm[i];
		struct pvr_gem_object *obj;
		void *map;
		bool need_pool;

		if (pm->set < 0)
			continue;
		if (!pm->aux) {
			obj = pvr_gem_object_create(apple->pvr_dev, S8003_PM_AUX_SIZE,
						   DRM_PVR_BO_PM_FW_PROTECT);
			if (IS_ERR(obj)) {
				err = PTR_ERR(obj);
				goto out;
			}
			map = pvr_gem_object_vmap(obj);
			if (IS_ERR(map)) {
				err = PTR_ERR(map);
				pvr_gem_object_put(obj);
				goto out;
			}
			err = pvr_vm_map_reserved(vm->vm_ctx, obj, s8003_pm_aux_va(pm), S8003_PM_AUX_SIZE);
			if (err) {
				pvr_gem_object_vunmap(obj);
				pvr_gem_object_put(obj);
				goto out;
			}
			mutex_lock(&apple->submit_lock);
			pm->aux = obj;
			pm->aux_map = map;
			mutex_unlock(&apple->submit_lock);
		}
		mutex_lock(&apple->submit_lock);
		if (!pm->pool && !pm->next_pool) {
			mutex_unlock(&apple->submit_lock);
			err = s8003_pm_shared_get(apple, i);
			if (err)
				goto out;
			mutex_lock(&apple->submit_lock);
			if (!pm->pool) {
				pvr_gem_object_get(s->pm_shared[i].obj);
				pm->pool = s->pm_shared[i].obj;
				pm->pool_map = s->pm_shared[i].map;
				pm->blocks = S8003_PM_BLOCKS_MAX;
				pm->shared = true;
				pm->built = 0;
			}
			s8003_pm_mark_ready(s, pm);
			mutex_unlock(&apple->submit_lock);
			continue;
		}
		if (pm->shared) {
			s8003_pm_mark_ready(s, pm);
			mutex_unlock(&apple->submit_lock);
			continue;
		}
		need_pool = max(pm->blocks, pm->next_blocks) < blocks;
		if (!need_pool)
			s8003_pm_mark_ready(s, pm);
		mutex_unlock(&apple->submit_lock);
		if (!need_pool)
			continue;
		obj = pvr_gem_object_create(apple->pvr_dev, (size_t)blocks * S8003_PM_BLOCK_SIZE,
					   PVR_BO_FW_FLAGS_DEVICE_CACHED);
		if (IS_ERR(obj)) {
			err = PTR_ERR(obj);
			goto out;
		}
		atomic64_add(pvr_gem_object_size(obj), &s->pm_pool_bytes);
		map = pvr_gem_object_vmap(obj);
		if (IS_ERR(map)) {
			err = PTR_ERR(map);
			atomic64_sub(pvr_gem_object_size(obj), &s->pm_pool_bytes);
			pvr_gem_object_put(obj);
			goto out;
		}
		mutex_lock(&apple->submit_lock);
		if (pm->next_pool) {
			atomic64_sub(pvr_gem_object_size(pm->next_pool), &s->pm_pool_bytes);
			pvr_gem_object_vunmap(pm->next_pool);
			pvr_gem_object_put(pm->next_pool);
		}
		pm->next_pool = obj;
		pm->next_pool_map = map;
		pm->next_blocks = blocks;
		s8003_pm_mark_ready(s, pm);
		mutex_unlock(&apple->submit_lock);
	}
	err = 0;
out:
	mutex_unlock(&vm->prepare_lock);
	return err;
}

static int s8003_submit_error(struct pvr_apple *apple, struct s8003_vm *vm,
			      const char *engine, int err, enum s8003_refusal why,
			      const char *reason)
{
	struct pvr_apple_s8003 *s = apple->chip_data;

	atomic64_inc(&s->refused[why]);
	dev_warn_ratelimited(apple_dev(apple),
			     "%s job not submitted: error=%d VM=%p: %s\n",
			     engine, err, vm->vm_ctx, reason);
	return err;
}

static int s8003_submit_geom(struct pvr_apple *apple, struct s8003_vm *vm, struct pvr_job *job)
{
	const struct pvr_hwrt_dataset *hwrt = job->hwrt->hwrt_dataset;
	struct pvr_apple_s8003 *s = apple->chip_data;
	u8 *p = s8003_channel(s, APPLE_ENGINE_GEOM);
	struct s8003_pm *pm = NULL;
	struct s8003_rt rt;
	u64 gpu_ticks;
	u32 seq, blocks, df, wait_stamp, wait_seq;
	bool pm_record, hf;
	unsigned int i;
	int err;

	err = s8003_rt_derive(hwrt, &rt);
	if (err)
		return s8003_submit_error(apple, vm, "geometry", err, S8003_REFUSED_RT,
					  "rt derive");
	df = s->fw_deps.frag;
	hf = s->fw_deps.has_frag;
	/* The VM's sets were taken when the job was ordered (pvr_apple_s8003_vm_scenes()) */
	for (i = 0; i < 2 && !pm; i++)
		if (vm->pm[i].set >= 0 && vm->pm[i].ready &&
		    s8003_pm_idle(apple, &vm->pm[i]))
			pm = &vm->pm[i];
	/*
	 * Each holds a scene still: one whose fragment job never came (a
	 * geometry job alone) is given up once its geometry job is done.
	 */
	for (i = 0; i < 2 && !pm; i++)
		if (vm->pm[i].set >= 0 && vm->pm[i].ready && !vm->pm[i].td_seq &&
		    !s8003_wait_done(apple, APPLE_ENGINE_GEOM, vm->pm[i].ta_seq))
			pm = &vm->pm[i];
	if (!pm)
		return s8003_submit_error(apple, vm, "geometry", -EBUSY, S8003_REFUSED_PM,
					  "no PM set");

	/*
	 * The VMs' sets of one index share a pool: wait until the scene of the
	 * pool's previous user is done. This relies on a scene's geometry and
	 * fragment jobs being armed in one submission: the job dependencies then
	 * order this geometry job after the previous VM's fragment job, so a
	 * scene with td_seq still 0 has no fragment job that could come later.
	 */
	if (pm->shared) {
		unsigned int idx = pm - vm->pm;
		const struct s8003_pm *user = s->pm_shared[idx].user;

		if (user && user != pm && user->scene == s->gen) {
			enum pvr_apple_engine engine = user->td_seq ? APPLE_ENGINE_FRAG :
								     APPLE_ENGINE_GEOM;
			u32 last_seq = user->td_seq ? user->td_seq : user->ta_seq;

			if ((s32)(pvr_apple_s8003_engine_done(apple, engine) - last_seq) < 0) {
				atomic64_inc(&s->pm_guard_waits);
				err = s8003_wait_done(apple, engine, last_seq);
				if (err)
					return s8003_submit_error(apple, vm, "geometry", err,
								  S8003_REFUSED_PM,
								  "shared PM pool busy");
			}
		}
		s->pm_shared[idx].user = pm;
	}

	/*
	 * Take the firmware's feedback. The worker does not allocate: a larger
	 * pool is prepared for a later job (s8003_prepare_job()) and switched to
	 * here, between scenes, once it is ready.
	 */
	s8003_pm_feedback(apple, vm);
	/* As many 128 KiB blocks as the free list has 4 KiB pages, and enough for the target */
	blocks = max(DIV_ROUND_UP(hwrt->free_lists[0]->initial_num_pages, 32),
		     DIV_ROUND_UP(50 + rt.tiles, 32));
	blocks = max(blocks, min(vm->fb_blocks, max(pm->blocks, pm->next_blocks)));
	/* Before the build, which may make the set anew */
	pm_record = !s8003_pm_clean(apple, pm, min(blocks, S8003_PM_BLOCKS_MAX));
	pm->clean = false;
	err = s8003_pm_build(apple, vm, pm, min(blocks, S8003_PM_BLOCKS_MAX));
	if (err)
		return s8003_submit_error(apple, vm, "geometry", err, S8003_REFUSED_PM,
					  "PM pool build failed");
	/* The record slot of the job before the last one is free again */
	if (apple->ta_seq)
		err = s8003_wait_done(apple, APPLE_ENGINE_GEOM, apple->ta_seq - 1);
	if (err)
		return s8003_submit_error(apple, vm, "geometry", err, S8003_REFUSED_SLOT_WAIT,
					  "record slot wait");

	seq = apple->ta_seq + 1;
	if (!pm_record) {
		u32 done = pvr_apple_s8003_engine_done(apple, APPLE_ENGINE_GEOM);

		/* The last rebuild must be visible; a newer ordinary TA need not be. */
		if ((s32)(done - pm->rec_seq) < 0)
			pm_record = true;
	}
	if (hf && (s32)(pvr_apple_s8003_engine_done(apple, APPLE_ENGINE_FRAG) - df) >= 0)
		hf = false;
	wait_stamp = s8003_channel_addr(s, APPLE_ENGINE_GEOM) + S8003_CH_STAMP + 4;
	wait_seq = pm_record ? 0 : pm->rec_seq;
	if (pm_record) {
		s->pm_records++;
		if (hf) {
			s->fw_dep_cpu++;
			err = s8003_wait_done(apple, APPLE_ENGINE_FRAG, df);
			if (err)
				return s8003_submit_error(apple, vm, "geometry", err,
							  S8003_REFUSED_SLOT_WAIT,
							  "render dependency wait");
		}
	} else if (hf) {
		wait_stamp = s8003_channel_addr(s, APPLE_ENGINE_FRAG) + S8003_CH_STAMP + 4;
		wait_seq = df;
		s->fw_dep_geom++;
	}
	gpu_ticks = s8003_job_ticks(p, seq, false);
	s8003_fill_ta(p + s8003_slot_of(seq, false).w, job->cmd, job->hwrt, &rt);
	s8003_job_write(s, p, s8003_channel_addr(s, APPLE_ENGINE_GEOM),
			s8003_object_addr(&s->layout, S8003_CHANNEL),
			s8003_meta_addr(s8003_pm_set_va(s, pm, 0)), pm->set + 1, vm->slot[0], false,
			seq, wait_stamp, wait_seq, pm_record, gpu_ticks, false);
	if (pm_record)
		pm->rec_seq = seq;
	pm->hwrt = job->hwrt;
	if (s->pm_last != vm) {
		s->pm_prev = s->pm_last;
		s->pm_last = vm;
	}
	s8003_wb_sets_update(s);
	pm->scene = s->gen;
	pm->ta_seq = seq;
	pm->td_seq = 0;
	WRITE_ONCE(s->set_frag[pm->set], 0);
	WRITE_ONCE(s->set_geom[pm->set], seq);
	WRITE_ONCE(s->a9_ta_dep[seq & 1], !pm_record && hf ? df : 0);
	apple->ta_seq = seq;
	err = s8003_publish(apple, APPLE_ENGINE_GEOM, seq, (2 * seq) % S8003_CH_ENTRIES);
	if (err)
		return s8003_submit_error(apple, vm, "geometry", err, S8003_REFUSED_PUBLISH,
					  "publish");
	return seq;
}

static int s8003_submit_frag(struct pvr_apple *apple, struct s8003_vm *vm, struct pvr_job *job)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	u8 *p = s8003_channel(s, APPLE_ENGINE_FRAG);
	struct s8003_pm *pm = NULL;
	struct s8003_rt rt;
	unsigned int i;
	u64 gpu_ticks;
	u32 seq, dg, wait_seq;
	bool hg, hf;
	int err;

	/* The scene of this job's geometry job, which was submitted before it */
	for (i = 0; i < 2; i++)
		if (vm->pm[i].scene == s->gen && vm->pm[i].hwrt == job->hwrt && !vm->pm[i].td_seq)
			pm = &vm->pm[i];
	if (!pm)
		return s8003_submit_error(apple, vm, "fragment", -ECANCELED, S8003_REFUSED_NO_GEOM,
					   "its geometry job failed or was not submitted");
	err = s8003_rt_derive(job->hwrt->hwrt_dataset, &rt);
	if (err)
		return s8003_submit_error(apple, vm, "fragment", err, S8003_REFUSED_RT,
					  "rt derive");
	if (apple->frag_seq)
		err = s8003_wait_done(apple, APPLE_ENGINE_FRAG, apple->frag_seq - 1);
	if (err)
		return s8003_submit_error(apple, vm, "fragment", err, S8003_REFUSED_SLOT_WAIT,
					  "record slot wait");

	seq = apple->frag_seq + 1;
	dg = s->fw_deps.geom;
	hg = s->fw_deps.has_geom;
	hf = s->fw_deps.has_frag;
	if (hg && (s32)(pvr_apple_s8003_engine_done(apple, APPLE_ENGINE_GEOM) - dg) >= 0)
		hg = false;
	wait_seq = pm->ta_seq;
	if (hg && (s32)(dg - wait_seq) > 0) {
		wait_seq = dg;
		s->fw_dep_frag++;
	}
	if (hf)
		s->fw_dep_frag_ring++;
	gpu_ticks = s8003_job_ticks(p, seq, true);
	err = s8003_fill_3d(p + s8003_slot_of(seq, true).w, job->cmd, job->hwrt, &rt, s->v->g5g);
	if (err)
		return s8003_submit_error(apple, vm, "fragment", err, S8003_REFUSED_FILL,
					  "3D record fill");
	s8003_job_write(s, p, s8003_channel_addr(s, APPLE_ENGINE_FRAG),
			s8003_object_addr(&s->layout, S8003_CHANNEL + 1),
			s8003_meta_addr(s8003_pm_set_va(s, pm, 0)), pm->set + 1, vm->slot[1], true, seq,
			s8003_channel_addr(s, APPLE_ENGINE_GEOM) + S8003_CH_STAMP + 4, wait_seq, true,
			gpu_ticks, false);
	pm->td_seq = seq;
	WRITE_ONCE(s->set_frag[pm->set], seq);
	WRITE_ONCE(s->a9_frag_ta[seq & 1], wait_seq);
	apple->frag_seq = seq;
	err = s8003_publish(apple, APPLE_ENGINE_FRAG, seq, (2 * seq) % S8003_CH_ENTRIES);
	if (err)
		return s8003_submit_error(apple, vm, "fragment", err, S8003_REFUSED_PUBLISH,
					  "publish");
	pm->clean = true;
	return seq;
}

/*
 * A compute job runs on its VM's geometry slot. One record: the job before
 * it is done first. The microsequence: start, wait for the engine's
 * "finished" event and its status, finish.
 */
static int s8003_submit_compute(struct pvr_apple *apple, struct s8003_vm *vm, struct pvr_job *job)
{
	const struct pvr_apple_g5p_cmd_compute *cmd = job->cmd;
	const struct pvr_apple_g5p_compute_regs *g = &cmd->g5p;
	struct pvr_apple_s8003 *s = apple->chip_data;
	u32 addr = s8003_channel_addr(s, APPLE_ENGINE_COMPUTE);
	u32 global = s8003_object_addr(&s->layout, S8003_CHANNEL + 2);
	u32 w = addr + S8003_CH_W, slot = vm->slot[0], seq;
	u8 *p = s8003_channel(s, APPLE_ENGINE_COMPUTE);
	u8 *work = p + S8003_CH_W;
	unsigned int i;
	int err;

	err = s8003_wait_done(apple, APPLE_ENGINE_COMPUTE, apple->last_seq);
	if (err)
		return s8003_submit_error(apple, vm, "compute", err, S8003_REFUSED_SLOT_WAIT,
					  "record slot wait");
	seq = apple->last_seq + 1;
	{
		const u32 useq[] = {
			0x32, w + 0x10, w + 0x60, global + 0x720, addr, slot, 0, 0, 0, w + 0x1e8,
			0, 0, seq,
			0x80000018, w + 0x278, w + 0x280, w + 0x280, seq,
			0x101, 0x004a000a, 1, 1,
			0x18, w + 0x278, w + 0x280, w + 0x284, seq,
			0x33, global + 0x720, addr, slot, w + 0x1e8, 0, 0, seq,
			addr + S8003_CU_STAMP + 4, seq, (u32)-0x6c,
			0x40000017,
		};

		BUILD_BUG_ON(sizeof(useq) > S8003_CU_USEQ_SIZE);
		memset(p + S8003_CU_USEQ, 0, S8003_CU_USEQ_SIZE);
		useq_put(p + S8003_CU_USEQ, useq, ARRAY_SIZE(useq));
	}
	memset(work, 0, S8003_CU_W_SIZE);
	put32(work, 3);
	put32(work + 8, slot);
	put32(work + 0xc, addr + S8003_CU_DEP);
	put32(work + 0x10, g->config[0]);
	put32(work + 0x14, g->config[1]);
	put64(work + 0x60, g->tail);
	put64(work + 0x68, g->pds_terminate);
	put64(work + 0x70, cmd->cmd.regs.cdm_ctrl_stream_base);
	put32(work + 0x1e0, addr + S8003_CU_USEQ);
	put32(work + 0x1e4, S8003_CU_USEQ_SIZE);
	for (i = 0; i < 4; i++)
		put64(work + 0x1ec + i * 8, g->state[i]);
	put64(work + 0x20c, g->tail);
	put64(work + 0x214, g->terminate);
	put64(work + 0x21c, g->pds_store);
	put32(work + 0x224, g->pds_store1);
	put64(work + 0x22c, g->pds_resume);
	put32(work + 0x234, g->pds_resume1);
	put64(work + 0x23c, g->terminate);
	put32(work + 0x244, 0x00a00004);
	put32(work + 0x258, addr + S8003_CU_STAMP);
	put32(work + 0x25c, addr + S8003_CU_STAMP + 4);
	put32(work + 0x260, seq);
	put32(work + 0x270, seq);
	put32(p + S8003_CH_RING + ((seq - 1) % S8003_CH_ENTRIES) * 4, w);
	apple->last_seq = seq;
	err = s8003_publish(apple, APPLE_ENGINE_COMPUTE, seq, seq % S8003_CH_ENTRIES);
	if (err)
		return s8003_submit_error(apple, vm, "compute", err, S8003_REFUSED_PUBLISH,
					  "publish");
	return seq;
}

static int pvr_apple_s8003_submit(struct pvr_apple *apple, struct pvr_job *job)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	struct s8003_vm *vm;
	int err;

	for (;;) {
		struct dma_fence *wait_fence = NULL;

		mutex_lock(&apple->submit_lock);
		vm = xa_load(&s->vms, (unsigned long)job->ctx->vm_ctx);
		if (!apple->booted || !vm) {
			err = -ENODEV;
			goto err_attach;
		}
		if (apple->chip->fw_render_deps &&
		    (job->type == DRM_PVR_JOB_TYPE_GEOMETRY ||
		     job->type == DRM_PVR_JOB_TYPE_FRAGMENT)) {
			err = pvr_apple_job_fw_deps(job, &s->fw_deps, &wait_fence);
			if (err == -EAGAIN) {
				s->fw_dep_cpu++;
				mutex_unlock(&apple->submit_lock);
				dma_fence_wait(wait_fence, false);
				dma_fence_put(wait_fence);
				continue;
			}
			if (err) {
				err = s8003_submit_error(apple, vm,
							 job->type == DRM_PVR_JOB_TYPE_GEOMETRY ?
								 "geometry" : "fragment",
							 err, S8003_REFUSED_FW_DEP,
							 "firmware fault");
				goto out_unlock;
			}
		} else {
			memset(&s->fw_deps, 0, sizeof(s->fw_deps));
		}
		err = s8003_vm_attach(apple, vm);
		if (err) {
err_attach:
			/* the chip's own refusals say why below; these said nothing */
			if (apple->chip->wait_deadline)
				dev_warn_ratelimited(apple_dev(apple), "job not submitted: %s (%d)\n",
						     !apple->booted ? "the firmware is not running" :
						     !vm ? "its VM is not known to the chip" :
						     err == -EBUSY ? "every VM slot is taken" :
						     "its VM did not attach", err);
			goto out_unlock;
		}
		if (job->type == DRM_PVR_JOB_TYPE_GEOMETRY)
			err = s->v->submit_geom(apple, vm, job);
		else if (job->type == DRM_PVR_JOB_TYPE_FRAGMENT)
			err = s->v->submit_frag(apple, vm, job);
		else
			err = s->v->submit_compute(apple, vm, job);
out_unlock:
		mutex_unlock(&apple->submit_lock);
		return err;
	}
}

static void s8003_report_hang(struct pvr_apple *apple)
{
	static const char *const names[] = { "compute", "geometry", "fragment" };
	struct pvr_apple_s8003 *s = apple->chip_data;
	u8 *dc = s8003_object(s, S8003_DC_CTL);
	int engine;

	for (engine = 0; engine < APPLE_ENGINES; engine++) {
		const u8 *p = s8003_channel(s, engine);
		const u8 *ctl = s8003_object(s, S8003_WORK_CTL + 4 * s8003_engine(engine));
		u32 stamp = engine == APPLE_ENGINE_COMPUTE ? S8003_CU_STAMP : S8003_CH_STAMP;

		dev_err(apple_dev(apple),
			"hang: %s: submitted %u, stamps %u %u, watermarks %u %u %u %u %u, work ring %u/%u\n",
			names[engine], s8003_submitted(apple, engine), get32(p + stamp),
			get32(p + stamp + 4), get32(p + S8003_CH_CTL),
			get32(p + S8003_CH_CTL + 0x10), get32(p + S8003_CH_CTL + 0x20),
			get32(p + S8003_CH_CTL + 0x30), get32(p + S8003_CH_CTL + 0x40),
			get32(ctl + S8003_RING_CONSUMER), get32(ctl + S8003_RING_PRODUCER));
	}
	dev_err(apple_dev(apple),
		"hang: firmware %s, device control %u/%u, Fender state %#x\n",
		s->failed ? "rings unreadable" : READ_ONCE(apple->fault) ? "posted a fault" : "posted no fault",
		get32(dc + S8003_RING_CONSUMER),
		get32(dc + S8003_RING_PRODUCER), readl(apple->fender + FENDER_POWER_STATE));
}

/*
 * The first command: an empty device-control command. The firmware takes it
 * from the ring once its scheduler runs, which is when it takes commands at
 * all.
 */
static int s8003_first_command(struct pvr_apple *apple)
{
	static const u32 cmd[1][2] = { { S8003_DC_NONE, 0 } };
	struct pvr_apple_s8003 *s = apple->chip_data;
	int err;

	put32(s8003_object(s, S8003_CONTROL) + 0x1020, 0);	/* no payload */
	err = s8003_device_control(apple, cmd, 1);
	if (err)
		dev_err(apple_dev(apple), "GFX firmware did not take its first command: %d\n",
			err);
	return err;
}

/* A start of the firmware: it knows no VM, and its channels are empty */
static void s8003_jobs_reset(struct pvr_apple_s8003 *s)
{
	struct s8003_vm *vm;
	unsigned long index, flags;
	unsigned int i;

	spin_lock_irqsave(&s->tag_lock, flags);
	memset(s->tag, 0, sizeof(s->tag));
	spin_unlock_irqrestore(&s->tag_lock, flags);
	memset(s->a9_kick, 0, sizeof(s->a9_kick));
	memset(s->a9_ta_dep, 0, sizeof(s->a9_ta_dep));
	memset(s->a9_frag_ta, 0, sizeof(s->a9_frag_ta));
	spin_lock_irqsave(&s->apple->fence_lock, flags);
	memset(s->a9_ta_end_seq, 0, sizeof(s->a9_ta_end_seq));
	memset(s->a9_frag_end_seq, 0, sizeof(s->a9_frag_end_seq));
	spin_unlock_irqrestore(&s->apple->fence_lock, flags);
	bitmap_zero(s->parked, S8003_SLOTS);
	if (!++s->gen)
		s->gen = 1;
	xa_for_each(&s->vms, index, vm)
		for (i = 0; i < ARRAY_SIZE(vm->pm); i++)
			vm->pm[i].rec_seq = 0;
	WRITE_ONCE(s->failed, false);
	WRITE_ONCE(s->apple->fault, false);
	memset(s->set_geom, 0, sizeof(s->set_geom));
	memset(s->set_frag, 0, sizeof(s->set_frag));
	/* No fragment record yet: the second one (T7000_RCH_SLOT1) is not zeroed */
	s->t7000_frag_w = 0;
	memset(s->t7000_named, 0, sizeof(s->t7000_named));
	if (s->pmsets.map)
		memset(s->pmsets.map, 0, s->pmsets.size);
	s->v->channels_init(s);
}

/*
 * The registers the firmware is told about, as bus addresses: Fender and the
 * Rogue core from this node, the interrupt controller and the number of the
 * firmware's interrupt from the node's last interrupt.
 */
static int s8003_parse_dt(struct pvr_apple *apple)
{
	struct device *dev = apple_dev(apple);
	struct platform_device *pdev = to_platform_device(dev);
	struct pvr_apple_s8003 *s = apple->chip_data;
	struct of_phandle_args irq;
	struct resource *res, aic;
	int err;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "fender");
	if (!res)
		return -EINVAL;
	s->fender_phys = res->start;
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "rgx");
	if (!res)
		return -EINVAL;
	s->rgx_phys = res->start;

	err = of_irq_parse_one(dev->of_node, 4, &irq);
	if (err)
		return dev_err_probe(dev, err, "no firmware interrupt\n");
	if (irq.args_count < 2 || irq.args[0] != AIC_IRQ)
		err = -EINVAL;
	else
		err = of_address_to_resource(irq.np, 0, &aic);
	of_node_put(irq.np);
	if (err)
		return dev_err_probe(dev, err, "firmware interrupt not on an AIC\n");
	s->irq = irq.args[1];
	s->aic_phys = aic.start;

	if ((s->fender_phys | s->aic_phys) & ~PVR_DEVICE_PAGE_MASK)
		return -EINVAL;
	return 0;
}

static void s8003_free_image(void *data)
{
	kvfree(data);
}

/* Hard IRQ context: clear the software-set source, before the rings are read */
static void pvr_apple_s8003_irq_ack(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;

	writel(BIT(s->irq % 32), s->aic_sw_clr);
}

/*
 * The firmware's interrupt, the node's fifth. Without it (or its register)
 * the jobs are polled for, as before.
 */
static void s8003_irq_init(struct pvr_apple *apple)
{
	struct device *dev = apple_dev(apple);
	struct pvr_apple_s8003 *s = apple->chip_data;
	int irq, err;

	s->aic_sw_clr = devm_ioremap(dev, s->aic_phys + AIC_SW_CLR + 4 * (s->irq / 32), 4);
	irq = platform_get_irq_optional(to_platform_device(dev), 4);
	if (!s->aic_sw_clr)
		err = -ENOMEM;
	else if (irq < 0)
		err = irq;
	else
		err = pvr_apple_firmware_irq_init(apple, irq);
	if (err)
		dev_warn(dev, "firmware interrupt not taken (%d): jobs are polled for\n", err);
}

static const struct s8003_variant *s8003_variant_of(const struct pvr_apple_chip *chip);

static int pvr_apple_s8003_init(struct pvr_apple *apple)
{
	const struct s8003_variant *v = s8003_variant_of(apple->chip);
	struct device *dev = apple_dev(apple);
	struct pvr_apple_layout *layout = &apple->layout;
	struct pvr_apple_s8003 *s;
	unsigned int i;
	int err;

	/* The firmware's page tables have the chip's page size, as the kernel's must */
	if (PVR_DEVICE_PAGE_SIZE != v->page_size)
		return dev_err_probe(dev, -ENODEV, "the %s GPU needs a %u KiB page kernel\n",
				     v->name, v->page_size / SZ_1K);

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	apple->chip_data = s;
	s->apple = apple;
	s->v = v;
	/*
	 * Where the firmware reaches the A9's job records and PM sets. Apple's
	 * kext gives the firmware every per-job object through META's uncached
	 * window: on the iPad 5 under iOS, the channel states are at 0x43200000,
	 * a TA's W at 0x43230e80, its PM record at 0x43469880, the stamps at
	 * 0x43438000. The A8 and A7 keep their channels there too. Through the
	 * cached window a job's finish that comes within ~300 us of a doorbell
	 * waits for the firmware ~200 us longer than iOS's does.
	 */
	s->ch_root = v->channels_root || v->root_channel[0];
	s->pm_sets_va = v->root_channel[0] ? S8003_PM_SETS_ROOT_VA : S8003_PM_SETS_VA;
	INIT_DELAYED_WORK(&s->drain_work, s8003_drain_work);
	spin_lock_init(&s->tag_lock);
	spin_lock_init(&s->set_lock);
	mutex_init(&s->pm_shared_lock);
	xa_init(&s->vms);
	s->next_slot = v->slot_first;
	err = devm_mutex_init(dev, &s->event_lock);
	if (err)
		return err;

	err = s8003_parse_dt(apple);
	if (err)
		return err;
	if (v->init) {
		err = v->init(apple);
		if (err)
			return err;
	}
	s8003_irq_init(apple);
	err = s8003_layout_plan(v, &s->layout);
	if (err)
		return err;

	err = pvr_apple_fw_load(apple, SZ_1M);
	if (err)
		return err;
	if (v->nr_fws) {
		s->fwlay = t7000_fw_select(v, apple->fw_image, apple->fw_size, dev);
		if (!s->fwlay)
			return -ENODEV;
	}
	s->image_size = v->image_size;
	s->coremem = v->coremem;
	s->coremem_size = v->coremem_size;
	if (v->image_layout) {
		err = v->image_layout(s, apple->fw_image, apple->fw_size);
		if (err)
			return dev_err_probe(dev, err, "no %s image layout in the GFX firmware\n",
					     v->name);
	}
	s->image = kvzalloc(s->image_size, GFP_KERNEL);
	if (!s->image)
		return -ENOMEM;
	err = devm_add_action_or_reset(dev, s8003_free_image, s->image);
	if (err)
		return err;
	err = pvr_meta_ldr_process(from_pvr_device(apple->pvr_dev), apple->fw_image,
				   apple->fw_size, v->ldr, s, NULL);
	if (!err && (!s->thread_pc || (v->ldr_conf_count && s->conf_count != v->ldr_conf_count)))
		err = -EINVAL;
	if (err)
		return dev_err_probe(dev, err, "not the %s's GFX firmware image\n", v->name);
	v->image_configure(s);

	apple->heap = &s->idle;
	for (i = 0; i < APPLE_ENGINES; i++) {
		layout->stamp[i] = offsetof(struct s8003_idle, stamp[i]);
		layout->producer[i] = offsetof(struct s8003_idle, producer[i]);
	}
	layout->frag_ring = offsetof(struct s8003_idle, frag_ring);
	layout->frag_retired = offsetof(struct s8003_idle, frag_retired);
	layout->mmu_root = offsetof(struct s8003_idle, mmu_root);
	layout->mmu_gen = offsetof(struct s8003_idle, mmu_gen);
	layout->event_consumer = offsetof(struct s8003_idle, event_consumer);
	layout->event_producer = offsetof(struct s8003_idle, event_producer);
	return v->prepare ? v->prepare(apple) : 0;
}

/*
 * Wake Fender and power the core in state 1, the META held in reset: the
 * Rogue registers answer (the core's ID is read next), no firmware runs.
 */
static int s8003_boot(struct pvr_apple *apple)
{
	int err;

	writel(FENDER_STREAM_END, apple->fender + FENDER_STREAM);
	writel(FENDER_CTRL_BOOT, apple->fender + FENDER_CTRL);
	err = pvr_apple_request_power_state(apple, 1);
	if (err)
		return err;
	usleep_range(10, 20);
	return 0;
}

static int pvr_apple_s8003_boot(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;

	return s->v->boot(apple);
}

static int pvr_apple_s8003_start(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	const struct s8003_variant *v = s->v;
	u32 q = pvr_apple_start_power_state(apple);
	int err;

	if (!s->shared.obj) {
		err = v->map(apple);
		if (err)
			return err;
	}
	/* The firmware writes into its image while it runs: start from the copy */
	memcpy(s->fw.map, s->image, s->image_size);
	v->init_build(apple, q);
	s8003_jobs_reset(s);

	a7_dbg(s, "booting the firmware (power state %u)\n", q);
	err = v->release(apple, q);
	if (!err) {
		err = s8003_wait_alive(apple);
		if (err && v->no_alive) {
			v->no_alive(apple);
			return err;
		}
	}
	if (!err) {
		dev_dbg(apple_dev(apple), "GFX firmware is up (power state %u)\n", q);
		if (v->first_command)
			err = v->first_command(apple);
	}
	if (err) {
		/* It must not run on once the kernel VM, its page tables, may go */
		v->core_off(apple);
		return err;
	}
	dev_dbg(apple_dev(apple), "GFX firmware takes commands\n");
	/* Once: the tables a VM's slots are left on when the VM goes */
	if (!s->park_vm) {
		s->park_vm = pvr_vm_create_context(apple->pvr_dev, true);
		if (IS_ERR(s->park_vm)) {
			dev_warn(apple_dev(apple), "no park VM: %pe\n", s->park_vm);
			s->park_vm = NULL;
		}
	}
	schedule_delayed_work(&s->drain_work, msecs_to_jiffies(S8003_DRAIN_MS));
	return 0;
}

/*
 * Power the core off through Fender state 0, which stops the META with it;
 * the firmware has no part in it, so a hung one stops the same way. Not with
 * the GPU's power domain off already (a probe that failed after boot()):
 * Fender is not to be touched then, and nothing is left running.
 */
static void pvr_apple_s8003_stop(struct pvr_apple *apple, bool recover)
{
	struct pvr_apple_s8003 *s = apple->chip_data;

	if (READ_ONCE(apple->stopping))
		cancel_delayed_work(&s->drain_work);
	else
		cancel_delayed_work_sync(&s->drain_work);
	if (pm_runtime_status_suspended(apple_dev(apple)))
		return;
	s->v->core_off(apple);
}

static void s8003_idle(struct pvr_apple *apple)
{
	/* nothing of the firmware's keeps the GPU's power domain on */
}

static void pvr_apple_s8003_idle(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;

	s->v->idle(apple);
}

static void pvr_apple_s8003_restore_image(struct pvr_apple *apple)
{
	/* start() copies the image and builds the init data anew each time */
}

static u32 pvr_apple_s8003_max_power_state(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;

	return get32(s8003_object(s, S8003_PLATFORM) + 0x710);
}

static void pvr_apple_s8003_report_hang(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;

	s->v->report_hang(apple);
}

static int pvr_apple_s8003_prepare_job(struct pvr_apple *apple, struct pvr_job *job)
{
	struct pvr_apple_s8003 *s = apple->chip_data;

	if (s->v->jobs && !(s->v->jobs & BIT(job->type))) {
		dev_warn_once(apple_dev(apple), "%s: no jobs of type %u until the firmware's own records\n",
			      s->v->name, job->type);
		return -EOPNOTSUPP;
	}
	return s->v->prepare_job(apple, job);
}

/*
 * The A8 (T7000): the GX6450 (Apple's G4P) runs the same family of firmware
 * on its META (AGXFirmwareKextG4P, "METAFW_G4P g4p_b0"), booted the same way.
 * What differs is ported from the standalone bring-up module that boots it
 * on the iPod touch 6, stage by stage (an out-of-tree module that is not
 * part of this series): power-on and ID, firmware boot to the alive event, slot
 * load, compute, and the first TA + 3D render. Addresses in the comments
 * are Apple's iOS 12.4 (16G77) iPod7,1 kernelcache (AGXG4P, unslid) and the
 * firmware's; "P4"/"P5" are the live iOS objects dumped on that device.
 */

/* The core this driver boots: CORE_REVISION major 3, minor 10 (readChipInfo 0x8479d14) */
#define T7000_CORE_REVISION		0x00030a00
#define T7001_CORE_REVISION		0x00070500	/* the A8X's (19H394), as the module reads it */

/* The power manager's registers, from its base (ApplePMGR) */
#define T7000_PMGR_PLL5			0x5004	/* the GPU's PLL: bit 30 locked */
#define T7000_PLL_LOCKED		BIT(30)
#define T7000_PMGR_GPU_TABLE		0x1c000	/* GPU performance records 1-3 at +0x10 each */
#define T7000_GPU_TABLE_VALID		BIT(21)
#define T7000_PMGR_VM_CTL		0x23000	/* the voltage manager: on with [11:8] clear */
#define T7000_PMGR_PS_GFX		0x20320	/* the GPU's power state */
#define T7000_PMGR_SOC_TVM		0x2d000	/* SoC voltage manager enable (0x849d340) */
#define T7000_PMGR_MISC_ACG		0x32000	/* clock gating enable (0x849d1bc) */
#define T7000_PS_TARGET			GENMASK(3, 0)
#define T7000_PS_ACTUAL			GENMASK(7, 4)
#define T7000_PS_HIST			GENMASK(9, 8)
#define T7000_PS_DEV_DISABLE		BIT(10)
#define T7000_PS_MIN			GENMASK(19, 16)
#define T7000_PS_AUTO_PM		BIT(28)
#define T7000_PS_BIT30			BIT(30)
#define T7000_PS_ON			0xf
#define T7000_PS_POLL_US		200000

#define T7000_FENDER_POLL_US		100000

/*
 * The bring-up module paused this long before each group of new accesses
 * (its log crumbs): before the GPU's power state goes on (after SOC_TVM),
 * before Fender's wake, before the first Rogue register read, before Fender
 * state 0 after it, before the boot stream and before the release. Apple's
 * driver waits for the hardware there instead, with no fixed delay above
 * 10 us, and so does this one: t7000_wait_rail() after SOC_TVM,
 * t7000_wait_pll() after Fender's wake, and 10 us at each step. Each wait
 * gives up after the module's 100 ms and goes on, as the module did.
 */
#define T7000_SETTLE_US			10
#define T7000_SIGNAL_POLL_US		10
#define T7000_SIGNAL_TIMEOUT_US		100000
static unsigned int t7000_settle_ms;
module_param_named(apple_settle_ms, t7000_settle_ms, uint, 0644);
MODULE_PARM_DESC(apple_settle_ms,
		 "A8/A7: the pause before each step of the GPU's power-up and firmware boot, in ms, on top of the waits for the hardware (0, the default: 10 us)");

static void t7000_settle(void)
{
	unsigned int ms = READ_ONCE(t7000_settle_ms);

	if (ms)
		msleep(ms);
	else
		fsleep(T7000_SETTLE_US);
}
#define T7000_FENDER_SNOOP		0x0014	/* FENDER_WAKE: bit 1 snoop armed */
#define T7000_FENDER_CTRL_SNOOP		BIT(29)

/* Rogue registers of the boot stream that powervr has no name for */
#define T7000_CR_SLC_3808		0x3808

/*
 * The unpacked image as 0x84727c8 lays it out with iOS's 4 KiB pages: the
 * bootloader's segment (2) first, then code, data and one more data range;
 * no core memory. The handover is at the end of segment 2.
 */
#define T7000_IMAGE_SIZE		0x24000
#define T7000_IMAGE_HANDOVER		0xff8
#define T7000_SEGMMU_ALLTHRS_WRITEABLE	0xf02	/* 0x8471b0c: BASE | 0xf02 */
#define T7000_SEGMMU_OUTA1_BIFDM	(7u << 8) /* (PLATFORM +0x4bc = 7) << 8 */

/* The firmware's register windows (PLATFORM +0x190, P4): Fender, AIC + 0x1000, AIC + 0x4000 */
#define T7000_PIO_FENDER		0x0000
#define T7000_PIO_FENDER_SIZE		0x5000
#define T7000_PIO_AIC_TIME		0x8000
#define T7000_PIO_AIC_SET		0xc000
#define T7000_PIO_AIC_SIZE		0x1000

/*
 * Root memory: the objects, then the channels and the PM sets' control
 * blocks, all in META's uncached window as Apple's (P5: channel 0x43318200,
 * PM control 0x4331c000). Shared memory: the objects, then the PM sets'
 * lists in the cached window as Apple's (P5b: 0xc0284000).
 */
#define T7000_ROOT_OBJECTS_END		0x18000
#define T7000_CU_CHANNEL		0x18000	/* 0x1000 */
#define T7000_TA_CHANNEL		0x20000	/* 0x3000 each */
#define T7000_3D_CHANNEL		0x24000
#define T7000_PM_CONTROL		0x28000	/* 0x2000 per set */
#define T7000_SHARED_OBJECTS_END	0x60000
#define T7000_PM_LIST			0x60000	/* 0x2000 per set */
#define T7000_PM_SETS			7	/* one per user slot */
#define T7000_PM_SET_SIZE		0x2000
#define T7000_ROOT_SIZE			(T7000_PM_CONTROL + T7000_PM_SETS * T7000_PM_SET_SIZE)
#define T7000_SHARED_SIZE		(T7000_PM_LIST + T7000_PM_SETS * T7000_PM_SET_SIZE)

/* Slots: 8, the host's from 1, one per VM (vt+0x888/0x890/0x898) */
#define T7000_SLOTS			8
#define T7000_SLOT_FIRST		1

/*
 * The hardware-specific objects Apple's kext maps at firmware init
 * (0x847950c) at 0x8_00000000 and names to the firmware (PLATFORM +0x30,
 * +0x188, +0x4a8; object 0x4c +0/+8): the YUV CSC buffer, BRN44455Object
 * (0x8475964), BorderColorTable (0x847586c: 0x800 bytes of the kext's data)
 * and FenceBuffer (0x8475a40). Each GART reserves 0x8_00000000 + 4 MiB
 * (0x8463138), so every VM sees them at these addresses: the firmware loads
 * the FenceBuffer into MCU_FENCE and the MCU writes it through the running
 * job's context. Plain flags: with PM/META protect the firmware never
 * posts its alive event.
 */
#define T7000_HWOBJ_VA			0x800000000ull
#define T7000_HWOBJ_SIZE		0x4000
#define T7000_HWOBJ_WINDOW		SZ_4M
#define T7000_BORDER_SIZE		0x800
#define T7000_BORDER_FW			"apple/gfx-t7000-border.bin"
enum { T7000_HW_YUV, T7000_HW_BRN44455, T7000_HW_BORDER, T7000_HW_FENCE, T7000_HW_OBJS };
static const u32 t7000_hwobj_offset[T7000_HW_OBJS] = { 0x0, 0x4000, 0x8000, 0x10000 };

/* GPU memory of the firmware's: past the device cache, PM/firmware protected */
#define T7000_FW_FLAGS			(DRM_PVR_BO_BYPASS_DEVICE_CACHE | DRM_PVR_BO_PM_FW_PROTECT)
/* What a VM's jobs reach: past the device cache, nothing else */
#define T7000_VM_FLAGS			DRM_PVR_BO_BYPASS_DEVICE_CACHE

/*
 * Objects, as the A8's kext sizes them (allocateSharedRingGroups 0x84653e8,
 * packed-group table 0x712fa38..fab0) and packs them, checked against
 * every live P4 object. A ring lane's indices take 0x30 bytes (A9 0x20).
 */
#define T7000_RING_CTL_SIZE		0x30

static const struct s8003_object_size s8003_objects_a8[] = {
	{ S8003_INIT, false, 0x1118 },
	{ S8003_CHANNEL, false, 0x990 },
	{ S8003_CHANNEL + 1, false, 0x8e0 },
	{ S8003_CHANNEL + 2, false, 0x8c0 },
	{ S8003_POLICY, false, 0x1058 },
	{ 0x4b, false, 0x28 },
	{ 0x4c, false, 0x10 },
	{ S8003_PLATFORM, false, 0x4dc },
	{ 0x4e, false, 0x84 },
	{ S8003_TAG_SEEN, false, 0x20 },
	{ S8003_CONTROL, true, 0x1528 },
	{ S8003_EVENT_CTL, true, T7000_RING_CTL_SIZE },
	{ S8003_LOG_CTL, true, 4 * T7000_RING_CTL_SIZE },
	{ S8003_STATS_CTL, true, T7000_RING_CTL_SIZE },
	{ S8003_TRACE_CTL, true, T7000_RING_CTL_SIZE },
	{ S8003_EVENTS, true, 0x2c00 },
	{ S8003_LOGS, true, 0xb000 },
	{ 0x4f, true, 0x36000 },
	{ S8003_STATS, true, 0x2c00 },
	{ S8003_TRACE, true, 0x2400 },
	{ S8003_WORK_CTL, true, T7000_RING_CTL_SIZE },
	{ S8003_WORK_CTL + 4, true, T7000_RING_CTL_SIZE },
	{ S8003_WORK_CTL + 8, true, T7000_RING_CTL_SIZE },
	{ S8003_DC_CTL, true, T7000_RING_CTL_SIZE },
	{ S8003_WORK_RING, true, 0x1400 },
	{ S8003_WORK_RING + 4, true, 0x1400 },
	{ S8003_WORK_RING + 8, true, 0x1400 },
	{ S8003_DC_RING, true, 0x1400 },
	{ S8003_TAG_HOST, true, 0x20 },
	{ S8003_MMU_ROOT, true, 0x40 },
};

/*
 * The A8X's (19H394) objects: INIT, POLICY and CONTROL have the A9's sizes,
 * 0x4c and the 8-slot tables the A8's, PLATFORM its own. Its image and ring
 * lanes: see T7001_*.
 */
/*
 * The A8X's ring-control lane stride is unknown: 0x20 (the A9's) or 0x30 (the
 * A8's), the stride at which the firmware reads LOG lanes 1-3 (firmware code,
 * not in the LDR). The objects are sized with the larger value, so either
 * stride fits (LOG_CTL is 4 x 0x30 = 0xc0 bytes), and the host reads and
 * discards LOG lane 0 only (log_lanes = 1), which sits at the same place in
 * both: a read of the J81's LOG control after rendering showed lane 0's
 * indices at +0x00 and +0x10 and nothing at +0x30 or +0x40, i.e. lanes 1-3
 * never posted. Set log_lanes = 4 once the stride is measured.
 */
#define T7001_RING_CTL_SIZE		0x30

static const struct s8003_object_size s8003_objects_a8x[] = {
	{ S8003_INIT, false, 0x1490 },
	{ S8003_CHANNEL, false, 0x990 },
	{ S8003_CHANNEL + 1, false, 0x8e0 },
	{ S8003_CHANNEL + 2, false, 0x8c0 },
	{ S8003_POLICY, false, 0x938 },
	{ 0x4b, false, 0x28 },
	{ 0x4c, false, 0x10 },
	{ S8003_PLATFORM, false, 0x318 },
	{ 0x4e, false, 0x84 },
	{ S8003_TAG_SEEN, false, 0x20 },
	{ S8003_CONTROL, true, 0x2058 },
	{ S8003_EVENT_CTL, true, T7001_RING_CTL_SIZE },
	{ S8003_LOG_CTL, true, 4 * T7001_RING_CTL_SIZE },
	{ S8003_STATS_CTL, true, T7001_RING_CTL_SIZE },
	{ S8003_TRACE_CTL, true, T7001_RING_CTL_SIZE },
	{ S8003_EVENTS, true, 0x2c00 },
	{ S8003_LOGS, true, 0xb000 },
	{ 0x4f, true, 0x36000 },
	{ S8003_STATS, true, 0x2c00 },
	{ S8003_TRACE, true, 0x2400 },
	{ S8003_WORK_CTL, true, T7001_RING_CTL_SIZE },
	{ S8003_WORK_CTL + 4, true, T7001_RING_CTL_SIZE },
	{ S8003_WORK_CTL + 8, true, T7001_RING_CTL_SIZE },
	{ S8003_DC_CTL, true, T7001_RING_CTL_SIZE },
	{ S8003_WORK_RING, true, 0x1400 },
	{ S8003_WORK_RING + 4, true, 0x1400 },
	{ S8003_WORK_RING + 8, true, 0x1400 },
	{ S8003_DC_RING, true, 0x1400 },
	{ S8003_TAG_HOST, true, 0x20 },
	{ S8003_MMU_ROOT, true, 0x40 },
};

/* The A8's image segments (iOS 12.4 g4p_b0, 0x84727c8) */
static const struct t7000_seg t7000_segments[4] = {
	{ 0x10000000, 0x1e000, 0x01000 },
	{ 0x20000000, 0x03000, 0x1f000 },
	{ 0x40000000, 0x01000, 0x00000 },	/* the bootloader's: not configured (0x8471b0c) */
	{ 0x60000000, 0x02000, 0x22000 },
};

#define T7000_COREMEM_BASE		0x80000080	/* the 19H394 loader's constant */

/*
 * The image layout as the A8X's kext derives it from the LDR (19H394
 * 0x668fc0c..0x668fe24): per segment (address bits 29-30) the extent of the
 * LOADMEM and ZEROMEM records, each rounded up to a GPU page; segments 2, 0,
 * 1, 3 in that order; then core memory's LOADMEM extent from
 * T7000_COREMEM_BASE. Core memory's ZEROMEM records (the stacks) are skipped.
 */
static int t7000_ldr_layout(struct pvr_apple_s8003 *s, const u8 *fw, size_t fw_size)
{
	static const u8 order[] = { 2, 0, 1, 3 };
	u32 lo[4] = { U32_MAX, U32_MAX, U32_MAX, U32_MAX }, hi[4] = {}, core_end = 0;
	u32 off, pos = 0, n = 0;
	unsigned int i;

	if (fw_size < sizeof(struct rogue_meta_ldr_l1_data_blk))
		return -EINVAL;
	off = get_unaligned_le32(fw + offsetof(struct rogue_meta_ldr_block_hdr, sl_data));
	while (off != U32_MAX) {
		u16 cmd;
		u32 addr, size;

		if (off > fw_size - sizeof(struct rogue_meta_ldr_l1_data_blk) ||
		    ++n > fw_size / sizeof(struct rogue_meta_ldr_l1_data_blk))
			return -EINVAL;
		cmd = get_unaligned_le16(fw + off);
		addr = get_unaligned_le32(fw + off + 8);	/* cmd_data[0] */
		size = get_unaligned_le32(fw + off + 12);	/* cmd_data[1] */
		off = get_unaligned_le32(fw + off + 4);		/* next */
		if (ROGUE_META_LDR_BLK_IS_COMMENT(cmd))
			continue;
		cmd &= ROGUE_META_LDR_CMD_MASK;
		if (cmd == ROGUE_META_LDR_CMD_LOADMEM) {
			/* cmd_data[1] is the L2 block: tag, length (data + 6), data */
			u32 l2 = size, len;

			if (l2 > fw_size - sizeof(struct rogue_meta_ldr_l2_data_blk))
				return -EINVAL;
			len = get_unaligned_le16(fw + l2 + 2);
			if (len < 6 || len - 6 > fw_size - l2 - 4)
				return -EINVAL;
			size = len - 6;
		} else if (cmd != ROGUE_META_LDR_CMD_ZEROMEM) {
			continue;
		}
		if (!size || !(addr >> 27))
			continue;
		if ((addr & BIT(31)) && addr < 0x87ffffff) {
			u32 c = addr - T7000_COREMEM_BASE;

			if (cmd != ROGUE_META_LDR_CMD_LOADMEM || c >> 7 >= 0x17f)
				continue;
			if (size > (0x17f << 7) - c)	/* past the core-memory window */
				return -EINVAL;
			core_end = max(core_end, c + size);
			continue;
		}
		i = (addr >> 29) & 3;
		addr &= 0x7fffffff;
		if (size > U32_MAX - addr)
			return -EINVAL;
		lo[i] = min(lo[i], addr);
		hi[i] = max(hi[i], addr + size);
	}
	for (i = 0; i < ARRAY_SIZE(order); i++) {
		struct t7000_seg *sg = &s->ldr_segs[order[i]];

		sg->base = hi[order[i]] ? lo[order[i]] : 0;
		sg->size = hi[order[i]] ? ALIGN(hi[order[i]] - lo[order[i]], PVR_DEVICE_PAGE_SIZE) : 0;
		sg->offset = pos;
		pos += sg->size;
	}
	/*
	 * The bootloader's configuration (+0x200) and the handover (+0xff8) must
	 * be where t7000_image_configure() puts them, behind seg2's own bytes, and
	 * segments 0, 1 and 3 must exist: their MMU words are always written.
	 */
	if (s->ldr_segs[2].size != PVR_DEVICE_PAGE_SIZE || s->ldr_segs[2].base != 0x40000000 ||
	    hi[2] - lo[2] > S8003_IMAGE_CONF || !hi[0] || !hi[1] || !hi[3])
		return -EINVAL;
	/* The image ends below the shared memory's VA */
	if (ALIGN(pos + core_end, PVR_DEVICE_PAGE_SIZE) > S8003_SHARED_VA - S8003_IMAGE_VA)
		return -EINVAL;
	s->segs = s->ldr_segs;
	s->coremem = pos;
	s->coremem_size = core_end;
	s->image_size = ALIGN(pos + core_end, PVR_DEVICE_PAGE_SIZE);
	return 0;
}

/* Where a section of the LDR image goes, as 0x8472a00 reads it */
static int t7000_ldr_mem(void *data, u32 addr, u32 size, bool zero, void **write_addr)
{
	struct pvr_apple_s8003 *s = data;
	const struct t7000_seg *sg = &s->segs[(addr >> 29) & 3];
	u32 a = addr & 0x7fffffff;

	/* core memory (0x80000080..): the A8's image has none; the A8X's copy is in the image */
	if ((u32)(addr + 0x7fffff80) >> 7 < 0x17f) {
		u32 c = addr - T7000_COREMEM_BASE;

		if (!s->coremem_size)
			return -EINVAL;
		if (zero) {		/* stacks: not part of the copy (the kext skips them) */
			*write_addr = NULL;
			return 0;
		}
		if (size > s->coremem_size || c > s->coremem_size - size)
			return -EINVAL;
		*write_addr = s->image + s->coremem + c;
		return 0;
	}
	if (!((addr >> 27) & 0xf))
		return -EINVAL;
	if (a < sg->base || size > sg->size || a - sg->base > sg->size - size)
		return -EINVAL;
	*write_addr = s->image + sg->offset + a - sg->base;
	return 0;
}

/* Thread 1's stack pointer and entry (0x8472a00 case 3), from entries {thread, sp, pc, catch} */
static int t7000_ldr_start_threads(void *data, const u32 *words, u32 count)
{
	struct pvr_apple_s8003 *s = data;
	u32 i;

	for (i = 0; i + 4 <= count; i += 4) {
		if (words[i] != 1)
			continue;
		if (s->thread_pc)
			return -EINVAL;
		s->thread_sp = words[i + 1];
		s->thread_pc = words[i + 2];
	}
	return 0;
}

static const struct pvr_meta_ldr_target t7000_ldr_target = {
	.mem = t7000_ldr_mem,
	.config = s8003_ldr_config,
	.start_threads = t7000_ldr_start_threads,
};

/*
 * The bootloader's configuration (0x84724c4 + 0x8471b0c): segments 0, 1 and
 * 3 with the BIF data master in OUTA1, the image's 27 writes, a zero u64 and
 * the META address of the handover, which holds INIT's and CONTROL's.
 */
static void t7000_image_configure(struct pvr_apple_s8003 *s)
{
	u8 *conf = s->image + S8003_IMAGE_CONF;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(t7000_segments); i++) {
		u64 out = S8003_IMAGE_VA + s->segs[i].offset;
		u32 limit = max(s->segs[i].size - 1, 0xfffu);

		if (i == 2)
			continue;
		put32(conf, META_CR_MMCU_SEGMENT_N_BASE(i));
		put32(conf + 4, s->segs[i].base | T7000_SEGMMU_ALLTHRS_WRITEABLE);
		put32(conf + 8, META_CR_MMCU_SEGMENT_N_LIMIT(i));
		put32(conf + 12, limit);
		put32(conf + 16, META_CR_MMCU_SEGMENT_N_OUTA0(i));
		put32(conf + 20, lower_32_bits(out));
		put32(conf + 24, META_CR_MMCU_SEGMENT_N_OUTA1(i));
		put32(conf + 28, T7000_SEGMMU_OUTA1_BIFDM | upper_32_bits(out));
		conf += 32;
	}
	for (i = 0; i < s->conf_count; i++, conf += 8) {
		put32(conf, s->conf[i][0]);
		put32(conf + 4, s->conf[i][1]);
	}
	put64(conf, 0);
	put32(conf + 8, s8003_meta_addr(S8003_IMAGE_VA + T7000_IMAGE_HANDOVER));
	put32(s->image + T7000_IMAGE_HANDOVER, s8003_object_addr(&s->layout, S8003_INIT));
	put32(s->image + T7000_IMAGE_HANDOVER + 4, s8003_object_addr(&s->layout, S8003_CONTROL));
}

/* The registers' windows and the hardware objects in the kernel VM */
static void t7000_unmap(struct pvr_apple *apple)
{
	struct pvr_vm_context *vm_ctx = apple->pvr_dev->kernel_vm_ctx;
	struct pvr_apple_s8003 *s = apple->chip_data;
	unsigned int i;

	if (s->t7000_pio_mapped) {
		pvr_vm_unmap_io(vm_ctx, S8003_PIO_VA + T7000_PIO_FENDER, T7000_PIO_FENDER_SIZE);
		pvr_vm_unmap_io(vm_ctx, S8003_PIO_VA + T7000_PIO_AIC_TIME, T7000_PIO_AIC_SIZE);
		pvr_vm_unmap_io(vm_ctx, S8003_PIO_VA + T7000_PIO_AIC_SET, T7000_PIO_AIC_SIZE);
		s->t7000_pio_mapped = false;
	}
	for (i = 0; i < T7000_HW_OBJS; i++)
		s8003_mem_fini(apple, &s->hwobj[i]);
	if (s->a7_scratch.obj)
		s8003_mem_fini(apple, &s->a7_scratch);
}

/*
 * The firmware's memory and registers in the kernel VM, as the bring-up
 * module maps them: the image, root and shared memory and a zeroed page at
 * address 0 for the firmware only and past the device cache (the CPU writes
 * them uncached), the register windows as pvr_vm_map_io() maps registers,
 * and the hardware objects.
 */
static int t7000_map(struct pvr_apple *apple)
{
	struct pvr_vm_context *vm_ctx = apple->pvr_dev->kernel_vm_ctx;
	struct pvr_apple_s8003 *s = apple->chip_data;
	unsigned int i;
	int err;

	err = s8003_mem_init(apple, &s->fw, S8003_IMAGE_VA, s->image_size, T7000_FW_FLAGS);
	if (!err)
		err = s8003_mem_init(apple, &s->root, S8003_ROOT_VA, T7000_ROOT_SIZE, T7000_FW_FLAGS);
	if (!err)
		err = s8003_mem_init(apple, &s->shared, S8003_SHARED_VA, T7000_SHARED_SIZE,
				     T7000_FW_FLAGS);
	if (!err)
		err = s8003_mem_init(apple, &s->zero, 0, PVR_DEVICE_PAGE_SIZE, T7000_FW_FLAGS);
	for (i = 0; !err && i < T7000_HW_OBJS; i++)
		err = s8003_mem_init(apple, &s->hwobj[i], T7000_HWOBJ_VA + t7000_hwobj_offset[i],
				     T7000_HWOBJ_SIZE, T7000_VM_FLAGS);
	if (!err) {
		err = pvr_vm_map_io(vm_ctx, s->fender_phys, S8003_PIO_VA + T7000_PIO_FENDER,
				    T7000_PIO_FENDER_SIZE);
		if (!err) {
			err = pvr_vm_map_io(vm_ctx, s->aic_phys + 0x1000,
					    S8003_PIO_VA + T7000_PIO_AIC_TIME, T7000_PIO_AIC_SIZE);
			if (err)
				pvr_vm_unmap_io(vm_ctx, S8003_PIO_VA + T7000_PIO_FENDER,
						T7000_PIO_FENDER_SIZE);
		}
		if (!err) {
			err = pvr_vm_map_io(vm_ctx, s->aic_phys + AIC_SW_SET,
					    S8003_PIO_VA + T7000_PIO_AIC_SET, T7000_PIO_AIC_SIZE);
			if (err) {
				pvr_vm_unmap_io(vm_ctx, S8003_PIO_VA + T7000_PIO_FENDER,
						T7000_PIO_FENDER_SIZE);
				pvr_vm_unmap_io(vm_ctx, S8003_PIO_VA + T7000_PIO_AIC_TIME,
						T7000_PIO_AIC_SIZE);
			}
		}
		if (!err)
			s->t7000_pio_mapped = true;
	}
	/*
	 * The A7's firmware writes at GPU VA 0xff_ffff_fff0 at boot (an MMU
	 * fault on the J71, bank 1, tag 3, context 0). A scratch page there
	 * takes the write; what lands is logged after the alive event.
	 */
	if (!err && s->v->soc->ps_domain &&
	    s8003_mem_init(apple, &s->a7_scratch, A7_SCRATCH_VA, PVR_DEVICE_PAGE_SIZE, T7000_VM_FLAGS))
		dev_warn(apple_dev(apple), "no scratch page at %#llx\n", A7_SCRATCH_VA);
	if (err)
		pvr_apple_s8003_fini(apple);
	return err;
}

/* PLATFORM +0x38..+0xaf: the first of the two 0xa8-byte blocks 0x8466578 copies from acc+0x1798 (P4) */
static const u32 t7000_platform_38[] = {
	0x00000000, 0x00002000, 0x00002000, 0x00000000, 0x20000000, 0x00000000,
	0x00002543, 0xe4233312, 0xf3772543, 0x10f2e5fd, 0x408d2543, 0xdd650000,
	0x00002543, 0xe0fd395e, 0xf92d2543, 0x099ceef2, 0x43962543, 0xdbe10000,
	0x00002000, 0xe9912cdd, 0xf4fd2000, 0x10eee926, 0x38b42000, 0xe3a60000,
	0x00002000, 0xe73b3189, 0xfa022000, 0x0a7df105, 0x3b5e2000, 0xe2510000,
};

/* POLICY +0x40: the 0x160 bytes 0x8467770 copies from fwctl +0x3f0 (P4: the nonzero words) */
static const u32 t7000_policy_40[][2] = {
	{ 0x40, 0x4294fc36 }, { 0x44, 0x40041a37 }, { 0x48, 0x4219ba44 }, { 0xe0, 0x42849d8b },
	{ 0x164, 0x3f800000 }, { 0x168, 0x3faab021 }, { 0x16c, 0x3fc820c5 }, { 0x170, 0x3fe9d495 },
};

/*
 * The governor's words 0x8467770 computes from fwctl +0x598..+0x63c (P4), with
 * the result it stores; where iOS's firmware changed a word later (+0x678,
 * +0x67c, +0x774, +0x78c), Apple's initial value.
 */
static const u32 t7000_policy_gov[][2] = {
	{ 0x634, 0x271 }, { 0x640, 0x3f7f2e9f }, { 0x648, 0x3b516154 }, { 0x650, 0x3ca59586 },
	{ 0x65c, 0x452ba000 }, { 0x660, 0x40a90fdb }, { 0x668, 0xbddfbe5e }, { 0x66c, 0xfffffefc },
	{ 0x674, 0x12c }, { 0x67c, 0xaba }, { 0x694, 0x12c }, { 0x72c, 0x5f }, { 0x730, 0x6 },
	{ 0x734, 0x1 }, { 0x73c, 0x3f4ccccd }, { 0x744, 0x3e4ccccd }, { 0x740, 0x3f7ae148 },
	{ 0x748, 0x3ca3d70a }, { 0x74c, 0x40fca970 }, { 0x750, 0x3e4a2121 }, { 0x758, 0x42be0000 },
	{ 0x75c, 0x416b53d1 }, { 0x760, 0x40db53d0 }, { 0x764, 0x4006bca2 }, { 0x76c, 0xc8 },
	{ 0x770, 0x64 }, { 0x778, 0x5f }, { 0x790, 0x64 }, { 0x7a8, 0x42c80000 }, { 0x7ac, 300 },
	{ 0x7b4, 0x3f4ccccd }, { 0x7b8, 0x3e4ccccd }, { 0x904, 300 },
};

/* MHz and mV per row (kext arrays acc+0x19d4, P4): states 1-3 are 365, 450 and 500 MHz */
static const u32 t7000_mhz[7] = { 0, 365, 450, 500, 182, 225, 250 };
static const u32 t7000_mv[7] = { 600, 871, 896, 912, 871, 896, 912 };

/* AGXG3's CSC block (0xfffffff00876e48c, data 0xfffffff00717ac00), 16H88 J71 */
static const u32 s5l8960x_platform_38[] = {
	0x00000000, 0x00000200, 0x00000200, 0x00000000, 0x02000000, 0x00000000,
	0x00000254, 0x1e420331, 0x0f370254, 0x010f0e60, 0x04090254, 0x1dd60000,
	0x00000254, 0x1e100396, 0x0f930254, 0x009a0eef, 0x04390254, 0x1dbe0000,
	0x00000200, 0x1e9902ce, 0x0f500200, 0x010f0e92, 0x038b0200, 0x1e3a0000,
	0x00000200, 0x1e740319, 0x0fa00200, 0x00a80f10, 0x03b60200, 0x1e250000,
};

/*
 * The J71's live ADT sgx perf-states (7 rows of {Hz, mV}; iBoot fills them
 * per chip): the S5L8965X's rows when the bootloader left its OPP table
 * empty (t7000_perf_rows())
 */
static const u32 s5l8960x_mhz[7] = { 0, 330, 390, 450, 165, 195, 225 };
static const u32 s5l8960x_mv[7] = { 600, 871, 937, 1000, 871, 937, 1000 };

/*
 * The LDR files Orchard's firmware recipes produce for the A8 and the A7: they
 * differ per device and restore image, and run with the one layout below.
 */
static const u8 t7000_fw_g4p_b0_sha256[][SHA256_DIGEST_SIZE] = {
	/* A8: n102 and n56 (Orchard recipes) */
	{ 0x5f, 0x99, 0xa8, 0xab, 0x88, 0xdd, 0xd3, 0x4f, 0x8f, 0x32, 0xc1, 0x1a, 0xdb, 0x21, 0xf6, 0xb2, 0x41, 0x0b, 0xec, 0xe3, 0xd2, 0x3a, 0x9a, 0xee, 0x56, 0x0c, 0xa8, 0x0f, 0xe8, 0xe4, 0x5f, 0x55 },
	/* A8: n61 */
	{ 0x36, 0xbf, 0xc9, 0x05, 0xaa, 0xf4, 0x1b, 0xaa, 0xc1, 0x74, 0x88, 0x49, 0x94, 0x2c, 0x4b, 0x5f, 0x79, 0x6b, 0x1d, 0x29, 0x3e, 0x81, 0x71, 0x04, 0x5e, 0xe4, 0x5c, 0xf2, 0x53, 0x15, 0x0c, 0x68 },
	/* A8: j96 and j97 */
	{ 0x0b, 0x60, 0xde, 0xf6, 0x72, 0x90, 0x39, 0x1b, 0x4c, 0x6a, 0xa9, 0x13, 0xd9, 0xa7, 0x8a, 0x81, 0x05, 0xd6, 0xd9, 0xb0, 0x37, 0x38, 0x17, 0x5b, 0x8e, 0x57, 0x32, 0x68, 0x9d, 0xb1, 0xe5, 0xba },
	/* A7: j71 (the 16H88 kernelcache) */
	{ 0x44, 0x81, 0x67, 0x30, 0x09, 0x8c, 0x99, 0x12, 0x41, 0x90, 0xc8, 0xe4, 0x93, 0x3d, 0xdb, 0xac, 0x6b, 0x1b, 0x50, 0xeb, 0x86, 0x55, 0x5e, 0x88, 0x6d, 0xa5, 0x67, 0xa2, 0x4d, 0xc0, 0xeb, 0x88 },
};

/* g4p_b0's PLATFORM words, names from the A8's kext (P4) */
static const u32 t7000_plat_flags_g4p_b0[][2] = {
	{ 0x250, 1 },		/* Fender boot */
	{ 0x254, 1 },		/* gpu_lockup_detection */
	{ 0x258, 1 },		/* PIO supported */
	{ 0x274, 1 },		/* agf_timeslice */
	{ 0x278, 1 },
	{ 0x27c, 1 },		/* agf_timer */
	{ 0x280, 1000 * 0x18 },	/* agf_timer_period, 24 MHz ticks */
	{ 0x284, 0x10 },
	{ 0x290, 1 },		/* agf_dwb */
	{ 0x294, 1 },		/* agf_itr_cache */
	{ 0x29c, 1 },		/* agf_deferred_opaque */
	{ 0x2b4, 0x1f },	/* agf_max_tiles_per_pipe */
	{ 0x2dc, 1 },		/* agf_frg_vce_inval */
	{ 0x4c8, 0xffff },	/* agf_gtp_ks */
	{ 0x4cc, 7 },		/* agf_frg_ks */
	{ 0x4d0, 7 },		/* agf_compute_ks */
};

/* The A8's firmware: AGXG4P 133.6 from iOS 12.4 (g4p_b0), the layout the driver always had */
static const struct t7000_fw_layout t7000_fw_g4p_b0 = {
	.build = "g4p_b0",
	.sha256 = t7000_fw_g4p_b0_sha256,
	.nr_sha256 = ARRAY_SIZE(t7000_fw_g4p_b0_sha256),
	.fallback = true,
	.plat_flags = t7000_plat_flags_g4p_b0,
	.nr_plat_flags = ARRAY_SIZE(t7000_plat_flags_g4p_b0),
	.init_objects = 0x88,
	.init_tail = 0x470,
	.init_coremem = 0x4a4,
	.plat_border = 0x188,
	.plat_pio = 0x190,
	.plat_chip_info = 0x300,
	.plat_perf_hi = 0x30c,
	.plat_perf_count = 0x310,
	.plat_mhz = 0x314,
	.plat_mv = 0x354,
	.plat_irq = 0x494,
	.plat_thread = 0x4a0,
	.plat_fence = 0x4a8,
	.plat_image_va = 0x4b0,
	.plat_vm_ptr = 0x4b8,
	.ctl_temp = 0x34,
	.ctl_power = 0xc66,
	.ctl_floor = 0xc6a,
	.ctl_ceiling = 0xc6e,
	.ctl_tag_host = 0xd0e,
	.ctl_mmu_root = 0xd12,
};

/*
 * The A8X's firmware: AGXG4G from iPadOS 15.8.5 (19H394). Its INIT, CONTROL
 * and POLICY are the A9's (s8003_init_build()); PLATFORM keeps the A8's
 * fields in a shorter object (0x318 bytes): no mV table and no chip info
 * (+0x300 is the image's VA). The words without a name have none yet for
 * this build: the values are the ones the A8X's firmware ran with.
 */
static const u32 t7000_plat_flags_g4g_19h394[][2] = {
	{ 0x250, 1 },		/* Fender boot (the A8's +0x250) */
	{ 0x258, 1 },		/* PIO supported (the A8's +0x258) */
	{ 0x26c, 1 },		/* agf_timeslice? (the A8's +0x274 - 8; inferred) */
	{ 0x270, 1 },
	{ 0x274, 1 },		/* agf_timer? (the A8's +0x27c - 8; inferred) */
	{ 0x288, 1 },
};

/*
 * The A8X's LDR: AGXG4G of iPadOS 15.8.5 (19H394) and 15.8.8 (19H422). The two images have the
 * same layout; they differ in the build-date string and one 2-byte field. No fallback: any other
 * file is refused.
 */
static const u8 t7000_fw_g4g_19h394_sha256[][SHA256_DIGEST_SIZE] = {
	{ 0x55, 0x01, 0x8c, 0x7e, 0xac, 0xef, 0x95, 0x0f, 0xf4, 0x38, 0x46, 0x1f, 0x79, 0xac, 0x65, 0x13, 0xe5, 0x0b, 0x0c, 0x85, 0x28, 0xb1, 0x91, 0xe8, 0xe0, 0x64, 0xdf, 0xae, 0x40, 0x09, 0x2c, 0x2f },
	{ 0xf6, 0x96, 0x7e, 0x92, 0x9e, 0x5e, 0xc1, 0xd0, 0x1c, 0x2e, 0xcc, 0x3e, 0x90, 0xd8, 0x03, 0x79, 0x2e, 0x89, 0x78, 0xfa, 0x47, 0xa7, 0xf8, 0xa5, 0xf3, 0x76, 0xc9, 0x2a, 0xc1, 0x47, 0xe5, 0xa4 },
};

static const struct t7000_fw_layout t7000_fw_g4g_19h394 = {
	.build = "g4g 19H394",
	.sha256 = t7000_fw_g4g_19h394_sha256,
	.nr_sha256 = ARRAY_SIZE(t7000_fw_g4g_19h394_sha256),
	.plat_flags = t7000_plat_flags_g4g_19h394,
	.nr_plat_flags = ARRAY_SIZE(t7000_plat_flags_g4g_19h394),
	/* INIT and CONTROL: written by s8003_init_build(), at the A9's offsets */
	.plat_border = 0x1b8,
	.plat_pio = 0x1c0,
	.plat_chip_info = 0,	/* unknown in this build */
	.plat_perf_hi = 0x29c,
	.plat_perf_count = 0x2a0,
	.plat_mhz = 0x2a4,
	.plat_mv = 0,		/* none */
	.plat_irq = 0x2e4,
	.plat_thread = 0x2f0,
	.plat_fence = 0x2f8,
	.plat_image_va = 0x300,
	.plat_vm_ptr = 0x308,
};

static const struct t7000_fw_layout *const t7000_fw_layouts[] = {
	&t7000_fw_g4p_b0,
};

static const struct t7000_fw_layout *const t7001_fw_layouts[] = {
	&t7000_fw_g4g_19h394,
};

/*
 * The layout of the LDR file the user supplied, by its SHA-256. A file nobody
 * listed gets the A8's layout, as every file did before the table, unless the
 * variant has no such default.
 */
static const struct t7000_fw_layout *t7000_fw_select(const struct s8003_variant *v,
						     const void *image, size_t size,
						     struct device *dev)
{
	u8 digest[SHA256_DIGEST_SIZE];
	unsigned int i, j;

	sha256(image, size, digest);
	for (i = 0; i < v->nr_fws; i++)
		for (j = 0; j < v->fws[i]->nr_sha256; j++)
			if (!memcmp(v->fws[i]->sha256[j], digest, sizeof(digest)))
				return v->fws[i];
	for (i = 0; i < v->nr_fws; i++) {
		if (!v->fws[i]->fallback)
			continue;
		dev_warn(dev, "unknown GFX firmware sha256 %*phN: assuming the %s layout\n",
			 (int)sizeof(digest), digest, v->fws[i]->build);
		return v->fws[i];
	}
	dev_err(dev, "unknown GFX firmware sha256 %*phN\n", (int)sizeof(digest), digest);
	return NULL;
}

static const struct t7000_soc t7000_soc_a8 = {
	.border_fw = T7000_BORDER_FW,
	.ps_gfx = T7000_PMGR_PS_GFX,
	.tvm_status = 0x2d100,
	.pll = T7000_PMGR_PLL5,
	.pll_lock = T7000_PLL_LOCKED,
	.a8_globals = true,
	.bridge_reg = 0x18,
	.bridge_val = 0x80010004,
	.platform_38 = t7000_platform_38,
	.mhz = t7000_mhz,
	.mv = t7000_mv,
	.nr_mhz = ARRAY_SIZE(t7000_mhz),
	.perf_states = 3,
	.perf_count = 16,
	.fence = true,
	.slc = true,
	.slc_misc = 0x200001,
	.rev_major = 3,
	.chip_info = { 2, 4, 4 },
	.te_psg = 0x00022000,
	.pbe_3d = 0x118,
	.word_3d4 = 0x00001200,
};

/*
 * The A7. Its GPU power state (PMGR +0x20218) is the ps_gfx power domain,
 * behind dwi; MISC_ACG is the A8's word, but there is no SOC_TVM, and the
 * A8's perf records and voltage manager word are not known on it. Its GPU
 * PLL: page 5 +0x0 bit 30 rose with Fender's wake on the J71 (one run;
 * +0x4 did not change). Bridges 11 and 12 from the J71's live ADT: bridge
 * 11 +0x14 = 0x80010004, bridge 12 the A8's 32 words. The border table is
 * AGXG3's clamp_to_zero_border_color_table_noastc; there is no FenceBuffer
 * (AGXG3 vt+0xa28 returns 0) and no SLC setup (its populateInitSequence is
 * empty). CORE_REVISION major 1, minor 0x32, 0x41 (chip info 3) or 0x46
 * (4); the J71's reads 0x00014600, CORE_ID 0x011b0403. PLATFORM +0x310 is
 * the ADT's perf-state-count, 7.
 */
static const struct t7000_soc t7000_soc_a7 = {
	.border_fw = "apple/gfx-s5l8960x-border.bin",
	.ps_gfx = 0x20218,
	.ps_domain = true,
	.pll = 0x5000,
	.pll_lock = BIT(30),
	.bridge_reg = 0x14,
	.bridge_val = 0x80010004,
	.platform_38 = s5l8960x_platform_38,
	.mhz = s5l8960x_mhz,
	.mv = s5l8960x_mv,
	.nr_mhz = ARRAY_SIZE(s5l8960x_mhz),
	.perf_states = 3,
	.perf_count = 7,
	/* The TA stalled at 32 blocks. The driver cannot grow the pool mid-scene. */
	.pm_blocks = 61,		/* T7000_PM_BLOCKS_MAX */
	.rev_major = 1,
	.chip_info = { 1, 4, 4 },
	/* J71: geometry jobs and a clear-only render ran with these (28 Nov) */
	.te_psg = 0x00020000,
	.pbe_3d = 0xd8,
};

/*
 * The A8X (T7001, iPad Air 2): the A8's power state, PLL and boot steps; its
 * core is revision 7.5 (CORE_REVISION 0x00070500) and its firmware (AGXG4G)
 * has four full-clock performance states (365, 450, 500 and 550 MHz) and the
 * same four at half clock. The mV are fused per device and left to the DT
 * (@mv NULL); the CSC block is not written (nothing uses the YUV path yet).
 * Provisional: the bridge store, the chip info (Orchard's kernelcache values,
 * unproven) and the 3D record words are completed with the SoC's own patches.
 */
/*
 * The A8X's PMGR stores before its power domain goes on, in the order the
 * bring-up module ran them on the J81 (the old values are what iBoot leaves):
 * the two PLL words, the five memory-controller bank enables, the clock
 * gating enable and the SoC voltage manager enable. Whether each is needed
 * was never ablated.
 */
#define T7001_MCC_BANK			BIT(31)
#define T7001_MCC_CMP			0xbfffffffu	/* bit 30 may change by itself */
static const struct t7001_pmgr_store t7001_pmgr_prep[] = {
	{ 0x1008, 0x80480348, 0x40480348, ~0u },
	{ 0x4008, 0x88480348, 0x48480348, ~0u },
	{ 0x22000, 0x00000000, 0x00000000 | T7001_MCC_BANK, T7001_MCC_CMP },
	{ 0x22090, 0x09070300, 0x09070300 | T7001_MCC_BANK, T7001_MCC_CMP },
	{ 0x220a0, 0x09040300, 0x09040300 | T7001_MCC_BANK, T7001_MCC_CMP },
	{ 0x220b0, 0x09060300, 0x09060300 | T7001_MCC_BANK, T7001_MCC_CMP },
	{ 0x22130, 0x09040300, 0x09040300 | T7001_MCC_BANK, T7001_MCC_CMP },
	{ 0x32000, 0, 1, ~0u },		/* T7000_PMGR_MISC_ACG */
	{ 0x2d000, 0, 1, ~0u },		/* T7000_PMGR_SOC_TVM */
};

static const u32 t7001_mhz[9] = { 0, 365, 450, 500, 550, 182, 225, 250, 275 };

static const struct t7000_soc t7000_soc_a8x = {
	.border_fw = "apple/gfx-t7001-border.bin",	/* AGXG4G's own 0x800-byte table */
	.ps_gfx = T7000_PMGR_PS_GFX,
	/*
	 * The driver owns the power state, as on the A8 (no power-domains in the
	 * node): genpd would switch the domain on when the device attaches, before
	 * the probe and before t7001_pmgr_prepare(), which the J81 never ran.
	 */
	.ps_domain = false,
	.pll = T7000_PMGR_PLL5,
	.pll_lock = T7000_PLL_LOCKED,
	.a8_globals = false,		/* no A8 perf records at 0x1c000 known on the A8X */
	.bridges_from_dt = true,
	.pmgr_prep = t7001_pmgr_prep,
	.nr_pmgr_prep = ARRAY_SIZE(t7001_pmgr_prep),
	.pmgr_dwi = 0x20120,
	.tvm_status = 0x2d100,
	.mhz = t7001_mhz,
	.nr_mhz = ARRAY_SIZE(t7001_mhz),
	.perf_states = 4,
	.perf_count = 16,
	.fence = true,
	.slc = true,
	.slc_misc = 0x0003550000300001ull,	/* the J81's firmware list (19H394); the A8's value is not accepted by its firmware */
	.cu_desc = 0x00900004,
	.cu_cmask = 0xff,			/* 8 clusters */
	.cu_pad = 50,
	.cu_wait = 0x400,			/* USC_RUNNING (CLK_STATUS bit 10) must be 0 */
	.a9_channels = true,
	/*
	 * On the J81 at 1536x2048, glmark2's refract and terrain scenes peak at
	 * 1079 and 714 PM pages (the firmware's high-water feedback on a 61-block
	 * pool). On the default 32 blocks (1024 pages) both stopped the TA on
	 * their first run after every boot, with 834 pages in use, until the
	 * stall floor raised the pool to the most one set holds. The A8X starts
	 * there (7.6 MiB a VM; the J81 has 2 GB).
	 */
	.pm_blocks = 61,		/* T7000_PM_BLOCKS_MAX */
	.rev_major = 7,
	.chip_info = { 3, 2, 8 },
	.te_psg = 0x00020000,
	.pbe_3d = 0x158,
};

/*
 * Performance state floor/ceiling for the A8 firmware governor
 * (1 = 365 MHz, 2 = 450 MHz, 3 = 500 MHz). Both default to 1 (Apple's
 * proven start state) until states 2-3 are qualified across boards;
 * takes effect on firmware boot.
 */
static unsigned int a8_perf_min = 1;
module_param(a8_perf_min, uint, 0644);
MODULE_PARM_DESC(a8_perf_min, "A8: lowest GPU performance state for firmware DVFS (1=365 MHz, 2=450 MHz, 3=500 MHz; default 1)");

static unsigned int a8_perf_max = 1;
module_param(a8_perf_max, uint, 0644);
MODULE_PARM_DESC(a8_perf_max, "A8: highest GPU performance state for firmware DVFS (1=365 MHz, 2=450 MHz, 3=500 MHz; default 1)");

static unsigned int a7_util_target = 40;
module_param(a7_util_target, uint, 0644);
MODULE_PARM_DESC(a7_util_target, "A7: GPU utilisation in percent the firmware's governor aims for (1..100; Apple's is 95; default 40); takes effect on firmware boot");

/*
 * The floor and ceiling the firmware's governor gets, from the start state
 * @q up. Only where the SoC data has the A8's perf records (a8_globals): the
 * A7 shares this host interface, but its records are not known, so it stays
 * pinned to @q.
 */
static void t7000_perf_range(const struct t7000_soc *soc, u32 q, u32 *pmin, u32 *pmax)
{
	q = clamp(q, 1u, 3u);
	if (!soc->a8_globals) {
		*pmin = q;
		*pmax = q;
		return;
	}
	*pmin = clamp(READ_ONCE(a8_perf_min), q, 3u);
	*pmax = max(*pmin, clamp(READ_ONCE(a8_perf_max), 1u, 3u));
}

/*
 * The root and shared memory as the A8's firmware finds it when it starts
 * (0x8466578, 0x8467770; values from P4): where its objects are, the heaps'
 * bases, the registers it may use, the interrupt it raises, its thread, the
 * performance states and the hardware objects. @q is the power state the
 * core starts in, to which the power interface's two clock targets are
 * pinned (Apple: state 1, 0x846eb10). CONTROL +0xcd0..+0xcd8, the
 * performance controller's inputs, stay zero as in Apple's live CONTROL.
 */
static void t7000_platform_build(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	const struct {
		u64 phys;
		u32 addr;
		u32 size;
	} pio[] = {
		{ s->fender_phys, s8003_meta_addr(S8003_PIO_VA + T7000_PIO_FENDER),
		  T7000_PIO_FENDER_SIZE },
		{ s->aic_phys + 0x1000, s8003_meta_addr(S8003_PIO_VA + T7000_PIO_AIC_TIME),
		  T7000_PIO_AIC_SIZE },
		{ s->aic_phys + AIC_SW_SET, s8003_meta_addr(S8003_PIO_VA + T7000_PIO_AIC_SET),
		  T7000_PIO_AIC_SIZE },
		{ s->rgx_phys, 0, 0x20000 },
	};
	const struct t7000_soc *soc = s->v->soc;
	const struct t7000_fw_layout *fw = s->fwlay;
	u8 *platform = s8003_object(s, S8003_PLATFORM);
	u8 *o4c = s8003_object(s, 0x4c);
	unsigned int i;

	/* The heaps' bases (DAT 0x712f910): +0x20/+0x28 is the PDS and USC execution base */
	put64(platform + 0x00, 0x500000000ull);
	put64(platform + 0x08, 0x600000000ull);
	put64(platform + 0x10, 0x100000000ull);
	put64(platform + 0x18, 0x100000000ull);
	put64(platform + 0x20, 0x300000000ull);
	put64(platform + 0x28, 0x300000000ull);
	if (soc->platform_38)
		for (i = 0; i < ARRAY_SIZE(t7000_platform_38); i++)
			put32(platform + 0x38 + 4 * i, soc->platform_38[i]);
	for (i = 0; i < ARRAY_SIZE(pio); i++) {
		u8 *entry = platform + fw->plat_pio + 16 * i;

		put64(entry, pio[i].phys);
		put32(entry + 8, pio[i].addr);
		put32(entry + 12, pio[i].size);
	}
	for (i = 0; i < fw->nr_plat_flags; i++)
		put32(platform + fw->plat_flags[i][0], fw->plat_flags[i][1]);
	/* chip info {major class, minor class, cores}: the A8's {2, 4, 4} */
	if (fw->plat_chip_info)
		for (i = 0; i < 3; i++)
			put32(platform + fw->plat_chip_info + 4 * i,
			      s->chip_info[0] ? s->chip_info[i] : soc->chip_info[i]);
	put32(platform + fw->plat_perf_hi, soc->perf_states);	/* the highest performance state */
	put32(platform + fw->plat_perf_count, soc->perf_count);
	for (i = 0; i < soc->nr_mhz; i++) {
		put32(platform + fw->plat_mhz + 4 * i, s->mhz[i]);
		if (fw->plat_mv)
			put32(platform + fw->plat_mv + 4 * i, s->mv[i]);
	}
	/* The interrupt to the host: its word and bit among the AIC's software sets (P4 0x10, 0x400) */
	put32(platform + fw->plat_irq, 4 * (s->irq / 32));
	put32(platform + fw->plat_irq + 4, BIT(s->irq % 32));
	put32(platform + fw->plat_irq + 8, AIC_TIME & 0xfff);	/* in the time window */
	put32(platform + fw->plat_thread, s->thread_pc);
	put32(platform + fw->plat_thread + 4, s->thread_sp);
	put64(platform + fw->plat_image_va, S8003_IMAGE_VA);
	put64(platform + fw->plat_vm_ptr, 0x700000000ull);	/* DAT 0x712fab8 */

	/* The hardware objects, fresh, and their names */
	for (i = 0; i < T7000_HW_OBJS; i++)
		memset(s->hwobj[i].map, 0, T7000_HWOBJ_SIZE);
	memcpy(s->hwobj[T7000_HW_BORDER].map, s->border, T7000_BORDER_SIZE);
	if (s->a7_scratch.map)
		memset(s->a7_scratch.map, 0, PVR_DEVICE_PAGE_SIZE);
	put64(platform + 0x30, T7000_HWOBJ_VA + t7000_hwobj_offset[T7000_HW_YUV]);
	put64(platform + fw->plat_border, T7000_HWOBJ_VA + t7000_hwobj_offset[T7000_HW_BORDER]);
	put64(o4c, T7000_HWOBJ_VA + t7000_hwobj_offset[T7000_HW_BRN44455]);
	if (soc->fence) {
		put64(platform + fw->plat_fence, T7000_HWOBJ_VA + t7000_hwobj_offset[T7000_HW_FENCE]);
		put64(o4c + 8, T7000_HWOBJ_VA + t7000_hwobj_offset[T7000_HW_FENCE]);
	}
}

/*
 * The A8X: s8003_init_build() writes INIT, CONTROL and POLICY at the A9's
 * offsets, then this the A8-shaped PLATFORM and POLICY's two words the A9
 * has none of (19H394's boot path: the state count x 100).
 */
static void t7001_init_chip(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	u8 *policy = s8003_object(s, S8003_POLICY);

	t7000_platform_build(apple);
	put32(policy + 0x6fc, 100 * s->v->perf_states);
	put32(policy + 0x7cc, 100 * s->v->perf_states);
}

static void t7000_init_build(struct pvr_apple *apple, u32 q)
{
	static const u8 rings[] = {
		S8003_WORK_CTL, S8003_WORK_RING, S8003_WORK_CTL + 4, S8003_WORK_RING + 4,
		S8003_WORK_CTL + 8, S8003_WORK_RING + 8, S8003_DC_CTL, S8003_DC_RING,
		S8003_EVENT_CTL, S8003_EVENTS, S8003_LOG_CTL, S8003_LOGS,
		S8003_STATS_CTL, S8003_STATS, S8003_TRACE_CTL, S8003_TRACE,
	};
	static const u8 objects[] = {
		S8003_CHANNEL, S8003_CHANNEL + 1, S8003_CHANNEL + 2, S8003_POLICY, 0x4b,
	};
	static const u8 tail[] = { 0x4e, 0x4c, S8003_PLATFORM, S8003_TAG_SEEN, 0x4f };
	struct pvr_apple_s8003 *s = apple->chip_data;
	const struct s8003_layout *layout = &s->layout;
	const struct t7000_soc *soc = s->v->soc;
	const struct t7000_fw_layout *fw = s->fwlay;
	u8 *init, *policy, *control;
	u32 pmin, pmax;
	unsigned int i;

	memset(s->root.map, 0, T7000_ROOT_SIZE);
	memset(s->shared.map, 0, T7000_SHARED_SIZE);
	init = s8003_object(s, S8003_INIT);
	policy = s8003_object(s, S8003_POLICY);
	control = s8003_object(s, S8003_CONTROL);

	for (i = 0; i < ARRAY_SIZE(rings); i++)
		put32(init + 4 * i, s8003_object_addr(layout, rings[i]));
	for (i = 0; i < ARRAY_SIZE(objects); i++)
		put32(init + fw->init_objects + 4 * i, s8003_object_addr(layout, objects[i]));
	for (i = 0; i < ARRAY_SIZE(tail); i++)
		put32(init + fw->init_tail + 4 * i, s8003_object_addr(layout, tail[i]));
	/* No core memory: the image's end, size 0 (0x84724c4; P4 0x40024000, 0xe1c0024000, 0) */
	put32(init + fw->init_coremem, (lower_32_bits(S8003_IMAGE_VA + T7000_IMAGE_SIZE) + 0x40000000) |
			    0x40000000);
	put64(init + fw->init_coremem + 4, S8003_IMAGE_VA + T7000_IMAGE_SIZE);
	/* Channel headers {0, self, 0, self + 8}; no channel 1 +0x778 on the A8 */
	for (i = 0; i < 3; i++) {
		u8 *channel = s8003_object(s, S8003_CHANNEL + i);
		u32 addr = s8003_object_addr(layout, S8003_CHANNEL + i);

		put32(channel + 4, addr);
		put32(channel + 12, addr + 8);
	}

	put32(policy + 0x04, 0x10);
	put64(policy + 0x10, 0x3f800000);
	put64(policy + 0x28, 0x100000001ull);
	put32(policy + 0x3c, 100);
	for (i = 0; i < ARRAY_SIZE(t7000_policy_40); i++)
		put32(policy + t7000_policy_40[i][0], t7000_policy_40[i][1]);
	for (i = 0; i < ARRAY_SIZE(t7000_policy_gov); i++)
		put32(policy + t7000_policy_gov[i][0], t7000_policy_gov[i][1]);
	if (!soc->a8_globals)
		put32(policy + 0x72c, clamp(READ_ONCE(a7_util_target), 1u, 100u));
	put64(policy + 0x1008, arch_timer_read_counter());	/* the governor's last sample */

	put32(control + 0x28, 1);
	put32(control + fw->ctl_temp, 0x78);	/* gpu_temperature_limit */
	put32(control + 0x4a, 1);
	put32(control + fw->ctl_power, 1867);	/* power target */
	t7000_perf_range(soc, q, &pmin, &pmax);
	put32(control + fw->ctl_floor, 100 * pmin);	/* floor performance state */
	put32(control + fw->ctl_ceiling, 100 * pmax);	/* ceiling performance state */
	put32(control + fw->ctl_tag_host, s8003_object_addr(layout, S8003_TAG_HOST));
	put32(control + fw->ctl_mmu_root, s8003_object_addr(layout, S8003_MMU_ROOT));
	put32(control + 0xd16, 1);
	/* GPU context 0 runs on the kernel VM, whose catalogue the boot stream gives the BIF */
	put64(s8003_object(s, S8003_MMU_ROOT),
	      pvr_vm_get_page_table_root_addr(apple->pvr_dev->kernel_vm_ctx));

	t7000_platform_build(apple);
}

/*
 * A channel page. The compute channel has the A9's layout (s8003_channel_init()),
 * which the A8's firmware takes. The TA and 3D channels have Apple's header
 * and ring control (P5b chfw_ta/chfw_3d, chring: five watermarks 0x10 apart,
 * 0x144 entries, the ring right behind at +0x60); their dependency objects,
 * stamps and records are where the A9's layout has them.
 */
#define T7000_RCH_CMD			0x300	/* the 3D job's barrier command */
#define T7000_RCH_W			0x400
#define T7000_RCH_TA_USEQ		0xa00
#define T7000_RCH_3D_USEQ		0xd00
#define T7000_RCH_TIMES			0x2800	/* the record's times: end, -, start, - */
#define T7000_RCH_SIZE			0x3000
/*
 * The 3D channel's second record (a8_joint): its barrier command, record,
 * microsequence and times behind the first's, in the 0x1000 the 3D channel
 * has before the PM control blocks (T7000_PM_CONTROL).
 */
#define T7000_RCH_SLOT1			0x3000
#define T7000_RCH1_CMD			(T7000_RCH_SLOT1 + 0x000)
#define T7000_RCH1_W			(T7000_RCH_SLOT1 + 0x100)
#define T7000_RCH1_3D_USEQ		(T7000_RCH_SLOT1 + 0xa00)
#define T7000_RCH1_TIMES		(T7000_RCH_SLOT1 + 0xc00)
#define T7000_RCH_CTL			0x2000	/* Apple's ring control: 0x60 + 0x144 entries */
#define T7000_RCH_RING			(T7000_RCH_CTL + 0x60)
#define T7000_RCH_ENTRIES		0x144
#define T7000_CU_SIZE			0x1000

static void t7000_channel_init(u8 *p, u32 size, u32 addr, u32 tq, u32 dep)
{
	memset(p, 0, size);
	s8003_channel_init(p, addr, tq, dep);
}

/* Apple's TA/3D channel header: @control_knob is CONTROL + 0xc, @object the engine's channel object */
static void t7000_render_channel_init(u8 *p, u32 addr, u32 control_knob, u32 object)
{
	t7000_channel_init(p, T7000_RCH_SIZE, addr, S8003_CH_TQ, S8003_CH_DEP);
	memset(p, 0, 0x80);
	put32(p + 0x00, addr + T7000_RCH_CTL);
	put32(p + 0x04, addr + T7000_RCH_RING);
	put32(p + 0x08, control_knob);
	put32(p + 0x0c, 2);
	put32(p + 0x10, 0xff000000);
	put32(p + 0x18, 0xffffffff);
	put32(p + 0x2c, object);
	put32(p + 0x34, object + 8);
	put32(p + 0x4c, 0x21);
	put32(p + 0x54, 0x640);
	memset(p + S8003_CH_CTL, 0, 0x60);
	put32(p + T7000_RCH_CTL + S8003_CH_CTL_ENTRIES, T7000_RCH_ENTRIES);
}

static void t7000_channels_init(struct pvr_apple_s8003 *s)
{
	u32 knob = s8003_object_addr(&s->layout, S8003_CONTROL) + 0xc;

	t7000_channel_init(s8003_channel(s, APPLE_ENGINE_COMPUTE), T7000_CU_SIZE,
			   s8003_channel_addr(s, APPLE_ENGINE_COMPUTE), S8003_CU_TQ, S8003_CU_DEP);
	t7000_render_channel_init(s8003_channel(s, APPLE_ENGINE_GEOM),
				  s8003_channel_addr(s, APPLE_ENGINE_GEOM), knob,
				  s8003_object_addr(&s->layout, S8003_CHANNEL));
	t7000_render_channel_init(s8003_channel(s, APPLE_ENGINE_FRAG),
				  s8003_channel_addr(s, APPLE_ENGINE_FRAG), knob,
				  s8003_object_addr(&s->layout, S8003_CHANNEL + 1));
}

static u32 pmgr_read(struct pvr_apple_s8003 *s, u32 reg)
{
	return readl(s->pmgr + reg);
}

/*
 * Every access to the Rogue registers waits for this: Fender in state 1, no
 * request in flight, the GPU's PLL locked, all read right before. An access
 * with the PLL unlocked hung the whole SoC in bring-up.
 */
static bool t7000_ps_on(struct pvr_apple_s8003 *s);

static bool t7000_r0_gate(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	u32 state, pll;

	/* The A7's domain may be off (runtime PM): then Fender is not to be read */
	if (s->v->soc->ps_domain && !t7000_ps_on(s)) {
		dev_err_ratelimited(apple_dev(apple),
				    "GPU registers not accessed: the GPU's power domain is off (%#x)\n",
				    pmgr_read(s, s->v->soc->ps_gfx));
		return false;
	}
	state = readl(apple->fender + FENDER_POWER_STATE);
	pll = pmgr_read(s, s->v->soc->pll);
	if ((state & FENDER_POWER_STATE_MASK) == 1 && (pll & s->v->soc->pll_lock))
		return true;
	dev_err_ratelimited(apple_dev(apple),
			    "GPU registers not accessed: Fender state %#x, GPU PLL %#x\n", state, pll);
	return false;
}

/*
 * Where Apple panics (a GPC state transition stuck, no alive event): leave
 * the GPU as it is, as the bring-up module does. No Fender, PMGR or Rogue
 * register is touched again, and the firmware's memory and page tables are
 * kept until a reboot (pvr_apple_s8003_fini()): the META may still run in
 * them.
 */
static void t7000_stuck(struct pvr_apple *apple, const char *why)
{
	struct pvr_apple_s8003 *s = apple->chip_data;

	if (s->stuck)
		return;
	s->stuck = true;
	if (apple->pvr_dev->kernel_vm_ctx)
		pvr_vm_context_get(apple->pvr_dev->kernel_vm_ctx);
	dev_err(apple_dev(apple), "%s: the GPU is left as it is, with its memory, until a reboot\n",
		why);
}

/* Ask Fender for power state @state and wait until no request is in flight */
static int t7000_fender_state(struct pvr_apple *apple, u32 state)
{
	u32 val;
	int err;

	writel(FENDER_POWER_REQUEST | state, apple->fender + FENDER_POWER_STATE);
	err = readl_poll_timeout(apple->fender + FENDER_POWER_STATE, val,
				 !(val & FENDER_POWER_REQUEST), 5, T7000_FENDER_POLL_US);
	if (err) {
		dev_err(apple_dev(apple), "Fender stayed busy going to state %u (%#x)\n", state, val);
		return err;
	}
	apple->perf_state = state;
	return 0;
}

/* Apple's GPU power state writer (0x8497520): on (auto power management) or off */
static int t7000_ps_set(struct pvr_apple *apple, u32 target)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	void __iomem *ps = s->pmgr + s->v->soc->ps_gfx;
	u32 r = readl(ps), val;
	int err;

	if (FIELD_GET(T7000_PS_TARGET, r) == target && !(r & (T7000_PS_BIT30 | T7000_PS_DEV_DISABLE)) &&
	    !!(r & T7000_PS_AUTO_PM) == (target == T7000_PS_ON))
		return 0;
	if (r & T7000_PS_AUTO_PM) {
		r &= 0xeffffcff;
		writel(r, ps);
	} else {
		r &= 0xfffffcff;
	}
	r = (r & 0xfffffcf0) | target;
	if (target < T7000_PS_ON)
		r |= T7000_PS_HIST;
	writel(r, ps);
	err = readl_poll_timeout(ps, val, FIELD_GET(T7000_PS_ACTUAL, val) == target, 5,
				 T7000_PS_POLL_US);
	if (err) {
		dev_err(apple_dev(apple), "GPU power state %#x not reached: %#x\n", target, val);
		return err;
	}
	if (target != T7000_PS_ON)
		return 0;
	r = (r & ~T7000_PS_HIST) | T7000_PS_AUTO_PM;
	writel(r, ps);
	if (r & T7000_PS_BIT30) {
		r &= ~T7000_PS_BIT30;
		writel(r, ps);
	}
	if (r & T7000_PS_DEV_DISABLE)
		writel(r & ~T7000_PS_DEV_DISABLE, ps);
	return 0;
}

static bool t7000_ps_on(struct pvr_apple_s8003 *s)
{
	return FIELD_GET(T7000_PS_ACTUAL, pmgr_read(s, s->v->soc->ps_gfx)) == T7000_PS_ON;
}

/*
 * Apple's bridge settings for the GPU (0x84a0098, from the ADT): one store to
 * bridge 10, 32 to bridge 11, after the GPU powers on.
 */
#define T7001_BRIDGES_SIZE		0xc1000	/* the "bridges" region the node maps: the second bridge's table is at +0xc0000 */
#define T7001_BRIDGE_ROWS_MAX		128u

static const u32 t7000_bridge11[32] = {
	0x007c7c01, 0x007c7c01, 0x007c7c01, 0x007c7901, 0x007c7901, 0x007c7c01, 0x007c7c01,
	0x007c7c01, 0x007c7c01, 0x007c7c01, 0x007c7c01, 0x007c7c01, 0x006c6901, 0x007c7901,
	0x007c7c01, 0x007c7c01, 0x00747201, 0x00747201, 0x00747201, 0x00747201, 0x007c7c01,
	0x007c7c01, 0x007c7c01, 0x006c6901, 0x007c7c01, 0x00797901, 0x00797901, 0x007c7c01,
	0x006c6901, 0x00797901, 0x00797901, 0x00797901,
};

static void t7000_bridges(struct pvr_apple_s8003 *s)
{
	unsigned int i;

	if (s->v->soc->bridges_from_dt) {
		for (i = 0; i < s->nr_bridge_set; i++)
			writel(s->bridge_set[i][1], s->bridges + s->bridge_set[i][0]);
		return;
	}
	writel(s->v->soc->bridge_val, s->bridges + s->v->soc->bridge_reg);
	for (i = 0; i < ARRAY_SIZE(t7000_bridge11); i++)
		writel(t7000_bridge11[i], s->bridges + 0x80000 + 4 * i);
}

/*
 * The A8X's pre-power sequence (see t7001_pmgr_prep): run at the end of the
 * probe, once the firmware's hash and layout are accepted, while the GPU's
 * power domain is still off. A word that is neither the expected old value
 * nor the new one refuses the probe before anything is written. A second run
 * (probe deferred and repeated) finds the new values and writes nothing.
 */
static int t7001_pmgr_prepare(struct pvr_apple *apple)
{
	struct device *dev = apple_dev(apple);
	struct pvr_apple_s8003 *s = apple->chip_data;
	const struct t7000_soc *soc = s->v->soc;
	unsigned int i, t;
	u32 cur;

	if (pmgr_read(s, soc->pmgr_dwi) != 0xff)
		return dev_err_probe(dev, -ENODEV, "the DWI power domain is not on: %#x\n",
				     pmgr_read(s, soc->pmgr_dwi));
	if (FIELD_GET(T7000_PS_ACTUAL, pmgr_read(s, soc->ps_gfx)))
		return dev_err_probe(dev, -EBUSY, "the GPU is powered already: %#x\n",
				     pmgr_read(s, soc->ps_gfx));
	for (i = 0; i < soc->nr_pmgr_prep; i++) {
		const struct t7001_pmgr_store *st = &soc->pmgr_prep[i];

		cur = pmgr_read(s, st->off);
		if ((cur & st->mask) == (st->val & st->mask))
			continue;
		if (cur != st->old)
			return dev_err_probe(dev, -EBUSY, "PMGR %#x reads %#x, expected %#x\n",
					     st->off, cur, st->old);
	}
	for (i = 0; i < soc->nr_pmgr_prep; i++) {
		const struct t7001_pmgr_store *st = &soc->pmgr_prep[i];

		if ((pmgr_read(s, st->off) & st->mask) == (st->val & st->mask))
			continue;
		writel(st->val, s->pmgr + st->off);
		mb();
		usleep_range(500, 1500);
		cur = pmgr_read(s, st->off);
		if ((cur & st->mask) != (st->val & st->mask))
			return dev_err_probe(dev, -EIO, "PMGR %#x: wrote %#x, reads %#x\n", st->off,
					     st->val, cur);
	}
	for (t = 0; t < 100 && pmgr_read(s, soc->tvm_status) != 1; t++)
		udelay(10);
	if (pmgr_read(s, soc->tvm_status) != 1)
		return dev_err_probe(dev, -EIO, "SoC voltage manager status %#x\n",
				     pmgr_read(s, soc->tvm_status));
	if (pmgr_read(s, soc->pmgr_dwi) != 0xff)
		return dev_err_probe(dev, -ENODEV, "the DWI power domain was lost\n");
	dev_dbg(dev, "%s: PMGR prepared for the power domain\n", s->v->name);
	return 0;
}

/* After SOC_TVM's enable: until its status has bit 0. The A8X reads 1, the A8 0x4b4b01 */
static void t7000_wait_rail(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	ktime_t start = ktime_get();
	u32 val;

	if (!s->v->soc->tvm_status)
		return;
	if (readl_poll_timeout(s->pmgr + s->v->soc->tvm_status, val, val & 1,
			       T7000_SIGNAL_POLL_US, T7000_SIGNAL_TIMEOUT_US))
		dev_warn_once(apple_dev(apple), "SoC voltage manager status %#x after 100 ms\n",
			      val);
	dev_dbg(apple_dev(apple), "SoC voltage manager status %#x after %lld us\n", val,
		ktime_us_delta(ktime_get(), start));
}

/* After Fender's wake: until the GPU's PLL has locked (see t7000_r0_gate()) */
static void t7000_wait_pll(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	ktime_t start = ktime_get();
	u32 val;

	if (readl_poll_timeout(s->pmgr + s->v->soc->pll, val, val & s->v->soc->pll_lock,
			       T7000_SIGNAL_POLL_US, T7000_SIGNAL_TIMEOUT_US))
		dev_warn_once(apple_dev(apple), "GPU PLL not locked after 100 ms: %#x\n", val);
	dev_dbg(apple_dev(apple), "GPU PLL %#x after %lld us\n", val,
		ktime_us_delta(ktime_get(), start));
}

static int t7000_wake_fender(struct pvr_apple *apple);

/*
 * The A7: its power domain (ps_gfx, behind dwi) is on when this runs.
 * MISC_ACG is set first if it is not yet (iOS's power manager sets it at its
 * start; a boot that wants Apple's order sets it before the domain goes on),
 * then the bridge settings, then Fender's wake into state 1 behind an empty
 * boot stream, with the A8's pauses.
 */
static int t7000_boot_domain(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	u32 val;
	int err;

	if (!t7000_ps_on(s)) {
		dev_err(apple_dev(apple), "the GPU's power domain is off: %#x\n",
			pmgr_read(s, s->v->soc->ps_gfx));
		return -EIO;
	}
	val = pmgr_read(s, T7000_PMGR_MISC_ACG);
	if (!(val & 1)) {
		dev_warn(apple_dev(apple), "MISC_ACG was clear: set after the GPU's power\n");
		writel(val | 1, s->pmgr + T7000_PMGR_MISC_ACG);
	}
	a7_dbg(s, "power-up: power state %#x, MISC_ACG %#x; bridges, then Fender's wake\n",
		pmgr_read(s, s->v->soc->ps_gfx), pmgr_read(s, T7000_PMGR_MISC_ACG));
	t7000_bridges(s);
	t7000_settle();
	err = t7000_wake_fender(apple);
	a7_dbg(s, "power-up done (%d): Fender %#x, GPU PLL %#x\n", err,
		readl(apple->fender + FENDER_POWER_STATE), pmgr_read(s, s->v->soc->pll));
	return err == -EAGAIN ? -ETIMEDOUT : err;
}

/*
 * Power the GPU on as the bring-up module does, in Apple's order: the
 * power manager's clock gating (0x849d1bc) and SoC voltage manager
 * (0x849d340) enables, then the GPU's power state with automatic power
 * management (K3-K5), the bridge settings (K6), and Fender's wake into
 * state 1 with the META held back by an empty boot stream (K7). The core's
 * ID can be read then. A GPU already on (a restart without power-off) is
 * only woken.
 */
static int t7000_boot(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	void __iomem *ps = s->pmgr + s->v->soc->ps_gfx;
	unsigned int n;
	u32 val;
	int err;

	if (s->stuck)
		return -EIO;
	if (s->v->soc->ps_domain)
		return t7000_boot_domain(apple);
	/*
	 * Every stop powers the GPU off (t7000_core_off()): one that is on was
	 * left on by something else. The module refuses such a GPU, and so
	 * does this.
	 */
	if (FIELD_GET(T7000_PS_ACTUAL, pmgr_read(s, T7000_PMGR_PS_GFX))) {
		dev_err(apple_dev(apple), "the GPU is powered already: not touched\n");
		return -EBUSY;
	}
	for (n = 1; s->v->soc->a8_globals && n <= 3; n++) {
		if (!(pmgr_read(s, T7000_PMGR_GPU_TABLE + 0x10 * n) & T7000_GPU_TABLE_VALID)) {
			dev_err(apple_dev(apple), "GPU performance record %u not valid\n", n);
			return -EIO;
		}
	}
	val = pmgr_read(s, T7000_PMGR_MISC_ACG);
	if (!(val & 1))
		writel(val | 1, s->pmgr + T7000_PMGR_MISC_ACG);
	if (pmgr_read(s, T7000_PMGR_VM_CTL) & 0xf00) {
		dev_err(apple_dev(apple), "the voltage manager is off: GPU not powered\n");
		return -EIO;
	}
	val = pmgr_read(s, T7000_PMGR_SOC_TVM);
	if (!(val & 1)) {
		writel(val | 1, s->pmgr + T7000_PMGR_SOC_TVM);
		udelay(100);
	}
	t7000_wait_rail(apple);	/* the SRAM rail SOC_TVM raises, before the GPU powers */
	t7000_settle();
	/* K3 (0x84973ac): minimum state 0, history cleared */
	val = readl(ps);
	writel((val & 0xfff00000) | (val & 0xfcff), ps);
	err = t7000_ps_set(apple, T7000_PS_ON);
	if (err)
		goto ps_off;
	t7000_bridges(s);

	t7000_settle();
	err = t7000_wake_fender(apple);
	if (err != -EAGAIN)
		return err;
	err = -ETIMEDOUT;
ps_off:
	t7000_ps_set(apple, 0);
	return err;
}

/* Fender's wake into state 1; -EAGAIN after a failed wake that went back to state 0 */
static int t7000_wake_fender(struct pvr_apple *apple)
{
	int err;

	writel(FENDER_STREAM_END, apple->fender + FENDER_STREAM);
	writel(FENDER_CTRL_BOOT, apple->fender + FENDER_CTRL);
	mutex_lock(&apple->perf_lock);
	err = t7000_fender_state(apple, 1);
	mutex_unlock(&apple->perf_lock);
	if (!err) {
		t7000_wait_pll(apple);
		t7000_settle();
		return 0;
	}
	if (t7000_fender_state(apple, 0)) {
		/* Apple panics here ("GPC state transition is stuck") */
		t7000_stuck(apple, "Fender stuck at the wake");
		return err;
	}
	return -EAGAIN;
}

static int t7000_core_off(struct pvr_apple *apple);

/* The cores AGXG4P (A8) and AGXG3 (A7, 0xfffffff00876e7cc) accept */
static bool t7000_rev_ok(struct pvr_apple_s8003 *s, u32 rev)
{
	u32 minor = FIELD_GET(GENMASK(15, 8), rev);

	if (s->v->soc->rev_major == 3)
		return rev == T7000_CORE_REVISION;
	if (s->v->soc->rev_major == 7)
		return rev == T7001_CORE_REVISION;
	return FIELD_GET(GENMASK(23, 16), rev) == 1 && !(rev & 0xff0000ff) &&
	       (minor == 0x32 || minor == 0x41 || minor == 0x46);
}

/* The core's ID, as the bring-up module reads it: two gated 32-bit reads */
static int pvr_apple_t7000_read_gpu_id(struct pvr_apple *apple, struct pvr_gpu_id *gpu_id)
{
	struct pvr_device *pvr_dev = apple->pvr_dev;
	struct pvr_apple_s8003 *s = apple->chip_data;
	u32 rev = 0, id = 0;
	int err = -EIO;

	if (t7000_r0_gate(apple)) {
		rev = pvr_cr_read32(pvr_dev, ROGUE_CR_CORE_REVISION);
		if (t7000_r0_gate(apple)) {
			id = pvr_cr_read32(pvr_dev, ROGUE_CR_CORE_ID);
			err = 0;
		}
	}
	/*
	 * As the module: the core goes back to Fender state 0 at once, and
	 * the GPU off if the ID was not read. The release starts from state 0.
	 */
	if (err) {
		t7000_core_off(apple);
		return err;
	}
	t7000_settle();
	mutex_lock(&apple->perf_lock);
	err = t7000_fender_state(apple, 0);
	mutex_unlock(&apple->perf_lock);
	if (err) {
		t7000_stuck(apple, "Fender stuck after the ID read");
		return err;
	}
	if (!t7000_rev_ok(s, rev)) {
		dev_err(apple_dev(apple), "CORE_REVISION %#x is not the %s's\n", rev, s->v->name);
		return -ENODEV;
	}
	/* readChipInfo: {2, 4} on the A8; {1, 3} or {1, 4} (minor 0x46) on the A7; the cores */
	s->chip_info[0] = s->v->soc->rev_major == 3 ? 2 : s->v->soc->rev_major == 7 ? s->v->soc->chip_info[0] : 1;
	s->chip_info[1] = s->v->soc->rev_major == 3 ? 4 : s->v->soc->rev_major == 7 ? s->v->soc->chip_info[1] :
			  FIELD_GET(GENMASK(15, 8), rev) == 0x46 ? 4 : 3;
	s->chip_info[2] = FIELD_GET(GENMASK(15, 8), id);
	dev_info(apple_dev(apple), "%s GPU: CORE_REVISION %#010x CORE_ID %#010x\n", s->v->name,
		 rev, id);
	gpu_id->b = FIELD_GET(GENMASK(23, 16), rev);
	gpu_id->v = FIELD_GET(GENMASK(15, 8), rev);
	gpu_id->n = FIELD_GET(GENMASK(15, 8), id);
	gpu_id->c = FIELD_GET(GENMASK(7, 0), id);
	return 0;
}

/*
 * One 32- or 64-bit write of the boot stream, as Apple's Fender writers
 * (0x847a858, 0x847a8b4) store them: no read-back.
 */
static void t7000_stream_word(struct s8003_stream *stream, u32 word)
{
	if (stream->offset >= FENDER_STREAM_SIZE) {
		stream->err = -ENOSPC;
		return;
	}
	writel(word, stream->apple->fender + FENDER_STREAM + stream->offset);
	stream->offset += 4;
}

static void t7000_stream_write32(struct s8003_stream *stream, u32 reg, u32 value)
{
	t7000_stream_word(stream, reg | 0xff << 16);
	t7000_stream_word(stream, value);
}

static void t7000_stream_write64(struct s8003_stream *stream, u32 reg, u64 value)
{
	t7000_stream_word(stream, reg + 4);
	t7000_stream_word(stream, upper_32_bits(value));
	t7000_stream_word(stream, reg | 0xff << 16);
	t7000_stream_word(stream, lower_32_bits(value));
}

/*
 * Apple's stop (0x846ebf8): Fender's core word 0, then state 0, waiting for
 * each; then the stored boot stream is cut back to its end marker, so that
 * no later power-up replays it, and the GPU's power state goes off: every
 * boot starts from a GPU that is off, in the full power-on order. A Fender that stays busy (Apple panics) is
 * left alone, and so is everything after it.
 */
static int t7000_core_off(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	u32 val;
	int err;

	if (s->stuck || !t7000_ps_on(s)) {
		a7_dbg(s, "stop: nothing to do (%s, power state %#x)\n", s->stuck ? "stuck" : "off",
			pmgr_read(s, s->v->soc->ps_gfx));
		return s->stuck ? -EIO : 0;
	}
	a7_dbg(s, "stop: Fender %#x sleep %#x kick %#x int %#x, power state %#x\n",
		readl(apple->fender + FENDER_POWER_STATE), readl(apple->fender + FENDER_CTRL),
		readl(apple->fender + 0x8), readl(apple->fender + 0x14),
		pmgr_read(s, s->v->soc->ps_gfx));
	writel(0, apple->fender + FENDER_CORE);
	err = readl_poll_timeout(apple->fender + FENDER_POWER_STATE, val,
				 !(val & FENDER_POWER_REQUEST), 5, T7000_FENDER_POLL_US);
	if (!err) {
		mutex_lock(&apple->perf_lock);
		err = t7000_fender_state(apple, 0);
		mutex_unlock(&apple->perf_lock);
	}
	if (err) {
		t7000_stuck(apple, "Fender stuck at the stop");
		return err;
	}
	writel(FENDER_STREAM_END, apple->fender + FENDER_STREAM);
	/*
	 * Apple checks before it gates the GPU (setGFXPower(0), isOff): state 0
	 * and no kick, with TIMER_SLEEP_CONTROL bits 29 and 30 (full off) or
	 * bit 30 alone. Logged on the A7, whose domain goes off next.
	 */
	a7_dbg(s, "stopped: Fender %#x sleep %#x kick %#x int %#x; the power domain goes off next\n",
		readl(apple->fender + FENDER_POWER_STATE), readl(apple->fender + FENDER_CTRL),
		readl(apple->fender + 0x8), readl(apple->fender + 0x14));
	/* and the GPU's power state off, as the module ends every run (the A7's domain: at suspend) */
	return s->v->soc->ps_domain ? 0 : t7000_ps_set(apple, 0);
}

/*
 * Boot the META (Apple's prepareBoot 0x846f044 and start 0x846eb10): with
 * the core in state 0, store the boot stream (reset, boot mode, the page
 * catalogue of GPU context 0 in the first BIF_CAT_BASE register as configureMMUForBoot
 * 0x8477e8c does, the SLC setup of populateInitSequence 0x8477eb0; no spare
 * page), then release the core word and power the core up in state @q.
 * Fender replays the stream, whose last write releases the reset.
 */
static int t7000_release(struct pvr_apple *apple, u32 q)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	struct s8003_stream stream = { .apple = apple };
	u32 val;
	int err;

	if (s->stuck)
		return -EIO;
	mutex_lock(&apple->perf_lock);
	err = t7000_fender_state(apple, 0);
	mutex_unlock(&apple->perf_lock);
	if (err) {
		t7000_stuck(apple, "Fender stuck before the boot");
		return err;
	}
	t7000_settle();
	(void)readl(apple->fender + FENDER_STREAM_STATE);
	writel(0, apple->fender + FENDER_STREAM_STATE);
	(void)readl(apple->fender + FENDER_STREAM_STATE);
	writel(FENDER_CTRL_BOOT, apple->fender + FENDER_CTRL);
	t7000_stream_write64(&stream, ROGUE_CR_SOFT_RESET, S8003_SOFT_RESET_ALL);
	t7000_stream_write64(&stream, ROGUE_CR_SOFT_RESET, S8003_SOFT_RESET_CORE);
	t7000_stream_write64(&stream, ROGUE_CR_SOFT_RESET, ROGUE_CR_SOFT_RESET_GARTEN_EN);
	t7000_stream_write32(&stream, ROGUE_CR_META_BOOT, ROGUE_CR_META_BOOT_MODE_EN);
	t7000_stream_write64(&stream, PVR_CR_REPEAT_X(ROGUE_CR_BIF_CAT_BASE, 0),
			     pvr_vm_get_page_table_root_addr(apple->pvr_dev->kernel_vm_ctx));
	if (s->v->soc->slc) {
		t7000_stream_write64(&stream, ROGUE_CR_SLC_CTRL_MISC, s->v->soc->slc_misc);
		t7000_stream_write64(&stream, T7000_CR_SLC_3808, 1);
	}
	t7000_stream_write64(&stream, ROGUE_CR_SOFT_RESET, 0);
	t7000_stream_word(&stream, FENDER_STREAM_END);
	if (stream.err) {
		dev_err(apple_dev(apple), "Fender did not take the boot stream: %d\n", stream.err);
		return stream.err;
	}
	wmb();	/* the image and init data are in memory before the META runs */

	t7000_settle();
	writel(0, apple->fender + FENDER_CORE);
	err = readl_poll_timeout(apple->fender + FENDER_POWER_STATE, val,
				 !(val & FENDER_POWER_REQUEST), 5, T7000_FENDER_POLL_US);
	if (err) {
		t7000_stuck(apple, "Fender busy before the release");
		return err;
	}
	/* As Apple's start: the request, then the alive event is waited for in memory */
	mutex_lock(&apple->perf_lock);
	writel(FENDER_POWER_REQUEST | q, apple->fender + FENDER_POWER_STATE);
	apple->perf_state = q;
	mutex_unlock(&apple->perf_lock);
	return 0;
}

/* Apple panics in every caller of its alive wait (0x8471040, 0x846dc1c, 0x846f9a0) */
static void t7000_no_alive(struct pvr_apple *apple)
{
	t7000_stuck(apple, "no alive event from the firmware");
}

/* After the stop, for runtime suspend: the GPU's power state goes off */
static void t7000_idle(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;

	if (!s->stuck && !s->v->soc->ps_domain && t7000_ps_on(s))
		t7000_ps_set(apple, 0);
	if (!s->v->soc->ps_domain)
		return;
	/*
	 * The A7: its power domain goes off after this. Fender's state 0
	 * hands the GPU's rail down to the DVFS sequencer, which talks to the
	 * PMIC over DWI: give it time before the power gate (Apple's host idle
	 * timer waits too).
	 */
	a7_dbg(s, "idle: power state %#x, dwi %#x\n", pmgr_read(s, s->v->soc->ps_gfx),
	       pmgr_read(s, 0x20038));
	msleep(20);
}


/*
 * Apple's kick, the same in all five of its MTS_SCHEDULE writers (TA
 * 0x846f220, 3D 0x846f408, CL 0x846f5f0, device control 0x846f9a0; COUNTED
 * and the data master): Fender's wake (+0x14 = 7, 0x847a640), the power
 * state read (+0x1000 & 0xf, 0x8477020), then the META's scheduler
 * register, written in every case. Only in state 0 (the firmware idled the
 * core) does Apple look further: with Fender's control 0 it restarts the
 * firmware (0x846dc1c), with the snoop not armed it warns; with the wake
 * write Fender wakes the core (on the iPod: state 1 and the PLL locked
 * within 1 ms). In state 1 Apple reads no PLL: the firmware's own power
 * and clock changes (its idle gating, DVFS) can leave PLL5 relocking while
 * the state reads 1 (iOS shows that in 30 of 200 draw rounds), and Apple
 * rings then too. So does this driver; such doorbells are counted. It
 * still does not write the register with Fender's control 0 or the snoop
 * not armed in state 0 (never seen here; Apple's restart is not
 * implemented): the job is then in the ring and its wait ends in the reset.
 *
 * Nothing here fails: a job's publish checks first (t7000_publish_check()).
 *
 * Return: whether the doorbell found Fender in state 0 (statistics).
 */
static bool t7000_ring(struct pvr_apple *apple, u32 dm)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	u32 state, pll = 0, ctrl = 0, snoop;

	if (s->stuck) {
		atomic64_inc(&s->doorbell_refused);
		dev_err_ratelimited(apple_dev(apple),
				    "doorbell not rung: the GPU is stuck; the job waits for the reset\n");
		return false;
	}
	if (s->v->soc->ps_domain && !t7000_ps_on(s)) {
		atomic64_inc(&s->doorbell_refused);
		dev_err_ratelimited(apple_dev(apple),
				    "doorbell not rung: the GPU's power domain is off\n");
		return false;
	}
	mb();	/* what the firmware is rung for is in memory */
	writel(FENDER_WAKE_ALL, apple->fender + FENDER_WAKE);
	state = readl(apple->fender + FENDER_POWER_STATE);
	atomic64_inc(&s->doorbells);
	if (!(state & 0xf)) {
		atomic64_inc(&s->doorbell_wakes);
		ctrl = readl(apple->fender + FENDER_CTRL);
		snoop = readl(apple->fender + T7000_FENDER_SNOOP);
		if (!ctrl || (!(ctrl & T7000_FENDER_CTRL_SNOOP) && !(snoop & BIT(1)))) {
			atomic64_inc(&s->doorbell_refused);
			dev_err_ratelimited(apple_dev(apple),
					    "doorbell not rung: Fender state %#x, control %#x, snoop %#x; the job waits for the reset\n",
					    state, ctrl, snoop);
			return true;
		}
	} else {
		/* statistics: Apple reads no PLL here */
		pll = pmgr_read(s, s->v->soc->pll);
		if (!(pll & s->v->soc->pll_lock)) {
			atomic64_inc(&s->doorbell_pll_unlocked);
			dev_info_ratelimited(apple_dev(apple),
					     "doorbell rung with PLL5 relocking, as Apple's kext rings: Fender state %#x, PLL5 %#x\n",
					     state, pll);
		}
	}
	pvr_cr_write32(apple->pvr_dev, ROGUE_CR_MTS_SCHEDULE, ROGUE_CR_MTS_SCHEDULE_TASK_COUNTED | dm);
	return !(state & 0xf);
}

/* The variant's doorbell, for device-control commands */
static int t7000_doorbell(struct pvr_apple *apple, u32 dm)
{
	struct pvr_apple_s8003 *s = apple->chip_data;

	if (s->stuck)
		return -EIO;
	t7000_ring(apple, dm);
	return 0;
}

/* The hardware objects at their addresses in a VM */
static int t7000_vm_map(struct pvr_apple *apple, struct pvr_vm_context *vm_ctx)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	unsigned int i;
	int err = 0;

	for (i = 0; !err && i < T7000_HW_OBJS; i++) {
		if (!s->hwobj[i].obj)
			return -ENODEV;
		err = pvr_vm_map_reserved(vm_ctx, s->hwobj[i].obj,
					  T7000_HWOBJ_VA + t7000_hwobj_offset[i], T7000_HWOBJ_SIZE);
	}
	return err;
}

static void t7000_vm_unmap(struct pvr_apple *apple, struct pvr_vm_context *vm_ctx)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	unsigned int i;

	for (i = 0; i < T7000_HW_OBJS; i++)
		if (s->hwobj[i].obj)
			pvr_vm_unmap_obj(vm_ctx, s->hwobj[i].obj,
					 T7000_HWOBJ_VA + t7000_hwobj_offset[i], T7000_HWOBJ_SIZE);
}

/*
 * The last job of @engine that is done: its finish stamp at its number or
 * past it. The finish stamp is the last word a job's microsequence writes
 * (TA 0x24, 3D 0x26, CU 0x33), and what the bring-up module waits for; the
 * mirror stamp and the stamp event follow it.
 */
static u32 t7000_engine_done(struct pvr_apple *apple, enum pvr_apple_engine engine)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	u32 latest = s8003_submitted(apple, engine);
	u32 stamp = engine == APPLE_ENGINE_COMPUTE ? S8003_CU_STAMP : S8003_CH_STAMP;
	s32 behind;

	if (!READ_ONCE(apple->booted) || !s->root.map)
		return latest;
	behind = get32(s8003_channel(s, engine) + stamp + 4) - latest;
	return latest + min(behind, 0);
}

/*
 * Everything that can refuse a job's publish, checked before the job's
 * record, numbers or VM state move: a refused job leaves nothing the
 * firmware could run. Once, a publish refused after the producer index was
 * written (the doorbell's PLL check) left the 3D job in the work ring; the
 * firmware took it un-rung while its fence had already failed, and the 3D
 * engine faulted in the job's context. The work ring's slot is free once
 * the firmware took the previous entry (it takes one at once); submit_lock
 * keeps it so until t7000_publish().
 */
static int t7000_publish_check(struct pvr_apple *apple, enum pvr_apple_engine engine)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	u8 *ctl = s8003_object(s, S8003_WORK_CTL + 4 * s8003_engine(engine));
	u32 start = ring_read(ctl, S8003_RING_PRODUCER), consumer;

	lockdep_assert_held(&apple->submit_lock);
	if (s->stuck)
		return -EIO;
	if (start >= APPLE_RING_ENTRIES)
		return -EPROTO;
	return read_poll_timeout(s8003_ring_consumer, consumer, consumer == start, 20,
				 S8003_RING_TIMEOUT_US, false, apple, ctl);
}

/*
 * Tell the firmware that @engine's pointer ring is filled up to @end: an
 * entry of the engine's work ring {engine, channel, end}, with Apple's 1 in
 * its fourth word on a render channel (P5b), the host's watermark, the work
 * ring's producer index, and Apple's kick with the engine's data master (TA
 * DM0, 3D DM1, CL DM2: 0x846f220, 0x846f408, 0x846f5f0). After
 * t7000_publish_check() under the same hold of submit_lock; it does not
 * fail: once the producer index is written the job is the firmware's, and
 * its fence follows the firmware's progress, a fault or the reset.
 */
static void t7000_publish(struct pvr_apple *apple, enum pvr_apple_engine engine, u32 end)
{
	static const u32 dm[] = {
		ROGUE_CR_MTS_SCHEDULE_DM_DM0, ROGUE_CR_MTS_SCHEDULE_DM_DM1, ROGUE_CR_MTS_SCHEDULE_DM_DM2,
	};
	struct pvr_apple_s8003 *s = apple->chip_data;
	u32 fw_engine = s8003_engine(engine);
	u8 *ctl = s8003_object(s, S8003_WORK_CTL + 4 * fw_engine);
	u8 *ring = s8003_object(s, S8003_WORK_RING + 4 * fw_engine);
	bool a9 = engine == APPLE_ENGINE_COMPUTE || s->v->soc->a9_channels;
	u32 host = a9 ? S8003_CH_CTL : T7000_RCH_CTL;
	u32 start = ring_read(ctl, S8003_RING_PRODUCER);
	u8 *p = s8003_channel(s, engine), *entry;

	entry = ring + start * S8003_DC_SIZE;
	memset(entry, 0, S8003_DC_SIZE);
	put32(entry, fw_engine);
	put32(entry + 4, s8003_channel_addr(s, engine));
	put32(entry + 8, end);
	if (!a9)
		put32(entry + 12, 1);
	wmb();
	put32(p + host + S8003_CH_CTL_HOST, end);
	wmb();
	WRITE_ONCE(*(__le32 *)(ctl + S8003_RING_PRODUCER),
		   cpu_to_le32((start + 1) % APPLE_RING_ENTRIES));
	s->t7000_kick[engine] = arch_timer_read_counter();
	s->t7000_kick_woke[engine] = t7000_ring(apple, dm[fw_engine]);
}

/* The A8's compute record: the A9's with every offset from 0x10 on 8 further */
#define T7000_CU_W_SIZE			0x298
/*
 * The second compute record and microsequence, in the root page behind the
 * compute channel's (T7000_CU_CHANNEL + 0x1000, unused before), at offsets
 * from the channel's address.
 */
#define T7000_CU_SLOT1			0x1000
#define T7000_CU_W1			(T7000_CU_SLOT1 + 0x000)
#define T7000_CU_USEQ1			(T7000_CU_SLOT1 + 0x400)

/*
 * The firmware retires a job after its finish stamp: it reads the record
 * for the mirror stamp (address and value at W+0x260..0x268), writes it,
 * and runs the microsequence to its end op (0x40000017). On the A7 a
 * compute job every few thousand, written into the one record right after
 * the job before it showed its finish stamp, was never taken: the job
 * before it showed its finish stamp but never its mirror stamp ("stamps
 * N-2 N-1"), so the firmware never finished retiring it, and doorbells did
 * not help. Two records alternate, and a record is rewritten only once the
 * job that last used it shows its mirror stamp too, as the A9's completion
 * check waits for both stamps and Apple's kext reuses a record only after
 * its stamps retire.
 */

/*
 * Wait until compute job @seq shows its mirror stamp (the channel's first
 * stamp word), the end of its retirement as the host can see it.
 * submit_lock held.
 */
static int t7000_cu_mirror_wait(struct pvr_apple *apple, u32 seq)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	const u8 *p = s8003_channel(s, APPLE_ENGINE_COMPUTE);
	u64 t0 = ktime_get_ns(), us;
	u32 mirror;
	int err;

	if ((s32)(get32(p + S8003_CU_STAMP) - seq) >= 0)
		return 0;
	err = read_poll_timeout(get32, mirror,
				(s32)(mirror - seq) >= 0 || READ_ONCE(apple->fault), 5,
				S8003_RING_TIMEOUT_US, false, p + S8003_CU_STAMP);
	us = (ktime_get_ns() - t0) / NSEC_PER_USEC;
	s->t7000_cu_mirror_wait_max_us = max(s->t7000_cu_mirror_wait_max_us, us);
	if (err || (s32)(mirror - seq) < 0) {
		dev_err(apple_dev(apple),
			"compute: job %u shows its finish stamp but no mirror stamp %llu us on (stamps %u %u): the firmware stalled retiring it before the next job was written\n",
			seq, us, get32(p + S8003_CU_STAMP), get32(p + S8003_CU_STAMP + 4));
		return err ?: -EIO;
	}
	return 0;
}
#define T7000_CU_TERMINATE1		0x00900004	/* the terminate program's descriptor (A9 0x00a00004) */

/*
 * A compute job on its VM's slot, one at a time: the record and the
 * microsequence word for word as Apple's in P5's CL slots (start 0x32 with
 * the stamp's previous value k twice, the timestamps around the wait for
 * the engine's finished event, finish 0x33), userspace's registers placed
 * as the bring-up module ran Mesa's records: the context store, resume
 * and terminate programs and their descriptors, the configuration word,
 * the context state and the control stream with its terminate word.
 */
static int t7000_submit_compute(struct pvr_apple *apple, struct s8003_vm *vm, struct pvr_job *job)
{
	const struct pvr_apple_g5p_cmd_compute *cmd = job->cmd;
	const struct pvr_apple_g5p_compute_regs *g = &cmd->g5p;
	struct pvr_apple_s8003 *s = apple->chip_data;
	u32 addr = s8003_channel_addr(s, APPLE_ENGINE_COMPUTE);
	u32 global = s8003_object_addr(&s->layout, S8003_CHANNEL + 2);
	u32 stamp = addr + S8003_CU_STAMP, slot = vm->slot[0], seq, k, w_off, useq_off, w, reuse;
	u8 *p = s8003_channel(s, APPLE_ENGINE_COMPUTE);
	u8 *work;
	unsigned int i;
	int err;

	BUILD_BUG_ON(T7000_CU_W1 + T7000_CU_W_SIZE > T7000_CU_USEQ1);
	BUILD_BUG_ON(T7000_CU_CHANNEL + T7000_CU_USEQ1 + S8003_CU_USEQ_SIZE > T7000_TA_CHANNEL);
	err = s8003_wait_done(apple, APPLE_ENGINE_COMPUTE, apple->last_seq);
	if (err)
		return s8003_submit_error(apple, vm, "compute", err, S8003_REFUSED_SLOT_WAIT,
					  "record slot wait");
	seq = apple->last_seq + 1;
	k = seq - 1;
	/* the record this job takes, and the job that used it last */
	w_off = seq & 1 ? T7000_CU_W1 : S8003_CH_W;
	useq_off = seq & 1 ? T7000_CU_USEQ1 : S8003_CU_USEQ;
	/* seq - 2, or seq - 1 for the first job after a reset left the record before in use */
	reuse = s->t7000_cu_w[(seq - 1) & 1] == w_off ? seq - 1 : seq - 2;
	/* statistics: the job before this one still retiring when its finish stamp was seen */
	if ((s32)(get32(p + S8003_CU_STAMP) - apple->last_seq) < 0)
		s->t7000_cu_mirror_behind++;
	err = t7000_cu_mirror_wait(apple, reuse);
	if (err)
		return s8003_submit_error(apple, vm, "compute", err, S8003_REFUSED_SLOT_WAIT,
					  "record slot wait (mirror stamp)");
	err = t7000_publish_check(apple, APPLE_ENGINE_COMPUTE);
	if (err)
		return s8003_submit_error(apple, vm, "compute", err, S8003_REFUSED_PUBLISH,
					  "publish");
	w = addr + w_off;
	work = p + w_off;
	{
		const u32 useq[] = {
			0x32, w + 0x18, w + 0x68, global + 0x720, addr, slot, k, k, 0, w + 0x1f0,
			1, 0, seq,
			0x80000018, w + 0x280, w + 0x288, w + 0x288, seq,
			0x101, 0x004a000a, 1, 1,
			0x18, w + 0x280, w + 0x288, w + 0x28c, seq,
			0x33, global + 0x720, addr, slot, w + 0x1f0, 1, 0, seq,
			stamp + 4, seq, (u32)-0x6c,
			0x40000017,
		};

		BUILD_BUG_ON(sizeof(useq) > S8003_CU_USEQ_SIZE);
		memset(p + useq_off, 0, S8003_CU_USEQ_SIZE);
		useq_put(p + useq_off, useq, ARRAY_SIZE(useq));
	}
	memset(work, 0, T7000_CU_W_SIZE);
	put32(work, 3);
	put32(work + 8, slot);
	put32(work + 0xc, addr + S8003_CU_DEP);
	put32(work + 0x18, g->config[0]);
	put32(work + 0x1c, g->config[1]);
	put64(work + 0x68, g->tail);
	put64(work + 0x70, g->pds_resume);
	put64(work + 0x78, cmd->cmd.regs.cdm_ctrl_stream_base);
	put32(work + 0x1e8, addr + useq_off);
	put32(work + 0x1ec, S8003_CU_USEQ_SIZE);
	for (i = 0; i < 4; i++)
		put64(work + 0x1f4 + i * 8, g->state[i]);
	put64(work + 0x214, g->tail);
	put64(work + 0x21c, g->terminate);
	put64(work + 0x224, g->pds_store);
	put32(work + 0x22c, g->pds_store1);
	put64(work + 0x234, g->pds_resume);
	put32(work + 0x23c, g->pds_resume1);
	put64(work + 0x244, g->pds_terminate);
	put32(work + 0x24c, T7000_CU_TERMINATE1);
	put32(work + 0x260, stamp);
	put32(work + 0x264, stamp + 4);
	put32(work + 0x268, seq);
	put32(work + 0x278, seq);
	put32(work + 0x27c, k);
	put32(p + S8003_CH_RING + ((seq - 1) % S8003_CH_ENTRIES) * 4, w);
	s->t7000_cu_w[seq & 1] = w_off;
	apple->last_seq = seq;
	t7000_publish(apple, APPLE_ENGINE_COMPUTE, seq % S8003_CH_ENTRIES);
	return seq;
}

/*
 * The A8X's compute job: the A9's record and microsequence (s8003_submit_compute)
 * with the A8X's words (t7000_soc::cu_*), one record, and the A8's doorbell
 * (t7000_publish). The padded sequence does not fit the A9's 0xc0 bytes: it
 * lives in the page behind the channel's, where the A8's second record is. The
 * finish op's last operand is a byte offset back to the start op, which
 * grows with every inserted word.
 */
#define T7001_CU_PAD_MAX		64
#define T7001_CU_USEQ_WORDS_MAX		(39 + 5 * T7001_CU_PAD_MAX + 3)

static int t7001_submit_compute(struct pvr_apple *apple, struct s8003_vm *vm, struct pvr_job *job)
{
	const struct pvr_apple_g5p_cmd_compute *cmd = job->cmd;
	const struct pvr_apple_g5p_compute_regs *g = &cmd->g5p;
	struct pvr_apple_s8003 *s = apple->chip_data;
	const struct t7000_soc *soc = s->v->soc;
	u32 addr = s8003_channel_addr(s, APPLE_ENGINE_COMPUTE);
	u32 global = s8003_object_addr(&s->layout, S8003_CHANNEL + 2);
	u32 w = addr + S8003_CH_W, slot = vm->slot[0], seq;
	u32 pad = soc->cu_pad, useq_off = pad ? T7000_CU_SLOT1 : S8003_CU_USEQ;
	u8 *p = s8003_channel(s, APPLE_ENGINE_COMPUTE);
	u8 *work = p + S8003_CH_W;
	u8 *useq = p + useq_off, *out = useq;	/* written straight into the channel's second page */
	unsigned int i, nw;
	int err;

	BUILD_BUG_ON(T7000_CU_CHANNEL + T7000_CU_SLOT1 + 4 * T7001_CU_USEQ_WORDS_MAX > T7000_TA_CHANNEL);
	if (pad > T7001_CU_PAD_MAX)
		return -EINVAL;
	err = s8003_wait_done(apple, APPLE_ENGINE_COMPUTE, apple->last_seq);
	if (err)
		return s8003_submit_error(apple, vm, "compute", err, S8003_REFUSED_SLOT_WAIT,
					  "record slot wait");
	err = t7000_publish_check(apple, APPLE_ENGINE_COMPUTE);
	if (err)
		return s8003_submit_error(apple, vm, "compute", err, S8003_REFUSED_PUBLISH,
					  "publish");
	seq = apple->last_seq + 1;
	{
		const u32 head[] = {
			0x32, w + 0x10, w + 0x60, global + 0x720, addr, slot, 0, 0, 0, w + 0x1e8,
			0, 0, seq,
		};
		const u32 start[] = { 0x80000018, w + 0x278, w + 0x280, w + 0x280, seq };
		const u32 mid[] = { 0x101, 0x004a000a, 1, 1 };
		const u32 tail[] = {
			0x18, w + 0x278, w + 0x280, w + 0x284, seq,
			0x33, global + 0x720, addr, slot, w + 0x1e8, 0, 0, seq,
			addr + S8003_CU_STAMP + 4, seq, 0 /* back to the start op: set below */,
			0x40000017,
		};

		const u32 wait[] = { 0x0008u << 12 | 0xa, soc->cu_wait, 0 };	/* op 0xa: (RGX[0x0008] & mask) == 0 */

		memset(useq, 0, 4 * T7001_CU_USEQ_WORDS_MAX);
		out = useq_put(out, head, ARRAY_SIZE(head));
		for (i = 0; i <= pad; i++)	/* the start op, and @pad more copies of it */
			out = useq_put(out, start, ARRAY_SIZE(start));
		out = useq_put(out, mid, ARRAY_SIZE(mid));
		if (soc->cu_wait)
			out = useq_put(out, wait, ARRAY_SIZE(wait));
		out = useq_put(out, tail, ARRAY_SIZE(tail));
		nw = (out - useq) / 4;
		/* the finish op's operand, 3 words before the end op: back to the start op's first copy */
		put32(useq + 4 * (nw - 2), -(4 * (27 + 5 * pad + (soc->cu_wait ? 3 : 0))));
	}
	memset(work, 0, S8003_CU_W_SIZE);
	put32(work, 3);
	put32(work + 8, slot);
	put32(work + 0xc, addr + S8003_CU_DEP);
	put32(work + 0x10, g->config[0]);
	put32(work + 0x14, g->config[1]);
	put32(work + 0x18, soc->cu_cmask);
	put64(work + 0x60, g->tail);
	put64(work + 0x68, g->pds_terminate);
	put64(work + 0x70, cmd->cmd.regs.cdm_ctrl_stream_base);
	put32(work + 0x1e0, addr + useq_off);
	put32(work + 0x1e4, 4 * nw);
	for (i = 0; i < 4; i++)
		put64(work + 0x1ec + i * 8, g->state[i]);
	put64(work + 0x20c, g->tail);
	put64(work + 0x214, g->terminate);
	put64(work + 0x21c, g->pds_store);
	put32(work + 0x224, g->pds_store1);
	put64(work + 0x22c, g->pds_resume);
	put32(work + 0x234, g->pds_resume1);
	put64(work + 0x23c, g->terminate);
	put32(work + 0x244, soc->cu_desc);
	put32(work + 0x258, addr + S8003_CU_STAMP);
	put32(work + 0x25c, addr + S8003_CU_STAMP + 4);
	put32(work + 0x260, seq);
	put32(work + 0x270, seq);
	put32(p + S8003_CH_RING + ((seq - 1) % S8003_CH_ENTRIES) * 4, w);
	apple->last_seq = seq;
	t7000_publish(apple, APPLE_ENGINE_COMPUTE, seq % S8003_CH_ENTRIES);
	return seq;
}

/*
 * Render jobs. The A8's parameter manager keeps one set per VM: a control
 * block with 36 state records "S" of 0xc0 bytes behind its first 0x80 (root
 * memory), a list of the pool's pages in slices of 32 with a link to the
 * previous slice (shared memory), and in the VM the PM's own tables (a
 * macrotile array, an MList and the vheap for the one record every job
 * names, T7000_PM_SCENE_S; Apple's set has them for all 36) and the
 * free-list page stack: a u32 page number array the host fills on the CPU,
 * which the firmware loads
 * into the PM at every TA start (0x1001a418 -> 0x10025a28). Without the
 * stack the TA faulted at VA 0x180 in the PM's context. P5b shows Apple's
 * fresh queue built this way (kext 0x847f58c, 0x8480a28, 0x847fef0); its
 * first frame uses S[1] for the TA and the 3D job. The pool's pages are
 * never mapped: the PM writes their numbers to the hardware.
 */
#define T7000_PM_S_SIZE			0xc0
#define T7000_PM_SLICE			0x84
#define T7000_PM_SLICE_PAGES		32
/*
 * The pool, in 128 KiB blocks (a slice of 32 pages each). Apple's fresh
 * queue starts at 2 and its steady PMs held 8 (0x100 pages), as dumped:
 * iOS grows the pool, from the firmware's feedback between scenes and with
 * tag-5 grow records ("Synchronous PB Grow" in the kext's firmware
 * state dump), and this driver has no grow inside a scene and no partial
 * render. So it starts larger (a8_pm_blocks; on the iPod, 2 blocks held a
 * 256x256 mesh of 8192 small triangles but not 16384, some 20-32 bytes a
 * triangle, so 32 blocks hold about 128k), grows from the feedback
 * between scenes as the A9 does, and doubles after a stall for
 * pages. The most is what one set's list page holds: 61 slices of 0x84
 * after its 0x80 header (Apple sizes its list for 0x300 blocks).
 */
#define T7000_PM_BLOCKS_MAX		((T7000_PM_SET_SIZE - 0x80) / T7000_PM_SLICE)
#define T7000_PM_FEEDBACK		0x40	/* list: high-water pages, margin, -, request */
#define T7000_PM_FEEDBACK_TAKEN		0x60	/* list: 1 once the host took them */
static unsigned int a8_pm_blocks = 32;
module_param(a8_pm_blocks, uint, 0644);
MODULE_PARM_DESC(a8_pm_blocks, "A8: a new VM's PM pool in 128 KiB blocks (2..61, default 32 = 4 MiB; A7 and A8X always use 61)");

/* A new VM's pool: a8_pm_blocks, raised to the SoC's start and the stall floor */
static u32 t7000_new_pool_blocks(const struct pvr_apple_s8003 *s)
{
	u32 blocks = max(READ_ONCE(a8_pm_blocks), READ_ONCE(s->t7000_pm_floor));

	if (s->v->soc)
		blocks = max(blocks, s->v->soc->pm_blocks);
	return clamp(blocks, 2u, (u32)T7000_PM_BLOCKS_MAX);
}

/*
 * Growing a live VM's pool rebuilds its set under the same PM id while the
 * firmware may hold that id loaded; whether a TA start reloads the stack
 * then is not read yet (10007eec, 10007fd8), and the A8's usage words are
 * the A9's by analogy. Until a test shows both, the feedback is only
 * logged, and a stall raises the pool of later VMs only.
 */
static bool a8_pm_grow;
module_param(a8_pm_grow, bool, 0644);
MODULE_PARM_DESC(a8_pm_grow, "A8: grow a live VM's PM pool from the firmware's feedback (default 0: log the feedback only)");
/* The PM's tables: macrotile array, MList, vheap, in the A9's 80 KiB (S8003_PM_AUX_SIZE) */
#define T7000_PM_MACROTILE		0x80
#define T7000_PM_MLIST			0x10000
#define T7000_PM_AUX_SIZE		(T7000_PM_MLIST + SZ_16K)
#define T7000_PM_STACK_SIZE		0x18000	/* 0x300 blocks x 32 pages (PM object +0x28) */
#define T7000_PM_SCENE_S		1
/* In every VM, behind the general heap (t7000_heaps) */
#define T7000_PM_AUX_VA			0x1f0000000ull
#define T7000_PM_STACK_VA		0x1f0400000ull

/* The VM's set at its slot's place in the root and shared memory */
static u32 t7000_pm_control_va(const struct s8003_vm *vm)
{
	return T7000_PM_CONTROL + (vm->slot[0] - T7000_SLOT_FIRST) * T7000_PM_SET_SIZE;
}

static u32 t7000_pm_list_va(const struct s8003_vm *vm)
{
	return T7000_PM_LIST + (vm->slot[0] - T7000_SLOT_FIRST) * T7000_PM_SET_SIZE;
}

/*
 * The VM's PM id: one per set, so one per live VM. The firmware loads a
 * set's free list into the PM only when a job names an id other than the
 * one that PM side last loaded, after saving the running set back to its
 * control block (0x10007fd8). Apple's kext gives each live PM its own id,
 * out of the firmware table's 127 (assignPMId, 0xfffffff008486614).
 */
static u32 t7000_pm_id(const struct s8003_vm *vm)
{
	return vm->slot[0] - T7000_SLOT_FIRST;
}

static u32 t7000_pm_s(const struct s8003_vm *vm)
{
	return s8003_meta_addr(S8003_ROOT_VA + t7000_pm_control_va(vm)) + 0x80 +
	       T7000_PM_SCENE_S * T7000_PM_S_SIZE;
}

/*
 * Build the VM's PM set for this start of the firmware (a8_pm_fill(): P5b's
 * fresh queue, its control fields, the slices, S records with the VM's
 * tables, the stack from index 0, slice 0 first). The usage word's flag
 * (list +0x60) is 1: the host took the firmware's feedback.
 */
static int t7000_pm_build(struct pvr_apple *apple, struct s8003_vm *vm)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	u8 *control = s->root.map + t7000_pm_control_va(vm);
	u8 *list = s->shared.map + t7000_pm_list_va(vm);
	u32 list_meta = s8003_meta_addr(S8003_SHARED_VA + t7000_pm_list_va(vm));
	u32 blocks = vm->t7000.blocks, pages = blocks * T7000_PM_SLICE_PAGES;
	struct t7000_pool *pool = vm->t7000.pool;
	u8 *stack = vm->t7000.stack_map, *rec;
	struct drm_gem_shmem_object *pool_shmem;
	struct scatterlist *sgl;
	unsigned int i, j, k, sgt_idx;

	if (!blocks || blocks > T7000_PM_BLOCKS_MAX)
		return -EINVAL;
	pool_shmem = shmem_gem_from_pvr_gem(pool->obj);
	if (!pool_shmem->sgt ||
	    (size_t)pages * SZ_4K > pvr_gem_object_size(pool->obj))
		return -EINVAL;
	vm->t7000.built = 0;
	s->t7000_pm_builds++;
	memset(stack, 0, T7000_PM_STACK_SIZE);
	/* The stack first: the pool's 4 KiB page numbers from index 0 (0x847fef0) */
	i = 0;
	for_each_sgtable_dma_sg(pool_shmem->sgt, sgl, sgt_idx) {
		dma_addr_t addr = sg_dma_address(sgl);
		u32 len = sg_dma_len(sgl);
		u32 off;

		for (off = 0; off < len && i < pages; off += SZ_4K) {
			put32(stack + 4 * i, (addr + off) >> 12);
			i++;
		}
		if (i >= pages)
			break;
	}
	if (i < pages)
		return -EINVAL;
	if (pool->zeroed != s->gen) {
		memset(pool->map, 0, (size_t)pages * SZ_4K);
		pool->zeroed = s->gen;
	}
	memset(vm->t7000.aux_map, 0, T7000_PM_AUX_SIZE);
	memset(control, 0, T7000_PM_SET_SIZE);
	memset(list, 0, T7000_PM_SET_SIZE);
	for (j = 0; j < blocks; j++) {
		u8 *slice = list + 0x80 + j * T7000_PM_SLICE;

		put32(slice, j ? list_meta + 0x80 + (j - 1) * T7000_PM_SLICE : 0);
		for (k = 0; k < T7000_PM_SLICE_PAGES; k++)
			put32(slice + 4 + 4 * k, get32(stack + 4 * (j * T7000_PM_SLICE_PAGES + k)));
	}
	put32(control + 0xc, 0x7f);
	put32(control + 0x14, list_meta + 0x80 + (blocks - 1) * T7000_PM_SLICE);
	put64(control + 0x18, T7000_PM_STACK_VA);
	put32(control + 0x20, T7000_PM_STACK_SIZE);
	put32(list + T7000_PM_FEEDBACK_TAKEN, 1);
	put32(control + 0x24, pages);
	put32(control + 0x28, pages - 1);
	put32(control + 0x38, SZ_4K);
	put32(control + 0x44, list_meta);
	put32(control + 0x58, 1);
	put32(control + 0x5c, 0x6000);
	put32(control + 0x60, 0x2000);
	rec = control + 0x80 + T7000_PM_SCENE_S * T7000_PM_S_SIZE;
	put64(rec + 0xa8, T7000_PM_AUX_VA);
	put64(rec + 0xa0, T7000_PM_AUX_VA + T7000_PM_MACROTILE);
	put64(rec + 0xb0, T7000_PM_AUX_VA + T7000_PM_MACROTILE + T7000_PM_MLIST);
	put32(rec + 0xb8, list_meta + 0x40);
	wmb();
	vm->t7000.built = s->gen;
	return 0;
}

static void t7000_pm_obj_put(struct pvr_apple *apple, struct pvr_gem_object **obj, u8 **map)
{
	struct pvr_apple_s8003 *s = apple->chip_data;

	if (!*obj)
		return;
	atomic_dec(&s->pm_objs_live);
	if (*map)
		pvr_gem_object_vunmap(*obj);
	pvr_gem_object_put(*obj);
	*obj = NULL;
	*map = NULL;
}

static void t7001_pool_free(struct pvr_apple *apple, struct t7000_pool *pool);
static int t7001_pool_alloc(struct pvr_apple *apple, struct t7000_pool *pool);

/* @vm's reference to a pool; the last one frees it */
static void t7000_pool_put(struct pvr_apple *apple, const struct s8003_vm *vm,
			   struct t7000_pool **ref)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	struct t7000_pool *pool = *ref;

	lockdep_assert_held(&apple->submit_lock);
	*ref = NULL;
	if (!pool)
		return;
	if (pool->user == vm)
		pool->user = NULL;
	if (--pool->users)
		return;
	if (s->t7000_pool == pool)
		s->t7000_pool = NULL;
	t7000_pm_obj_put(apple, &pool->obj, &pool->map);
	t7001_pool_free(apple, pool);
	kfree(pool);
}

/* A VM's PM objects go with it; their VM mappings with the VM */
static void t7000_vm_put(struct pvr_apple *apple, struct s8003_vm *vm)
{
	t7000_pm_obj_put(apple, &vm->t7000.aux, &vm->t7000.aux_map);
	t7000_pm_obj_put(apple, &vm->t7000.stack, &vm->t7000.stack_map);
	t7000_pool_put(apple, vm, &vm->t7000.pool);
	t7000_pool_put(apple, vm, &vm->t7000.next_pool);
}

static int t7000_pm_obj(struct pvr_apple *apple, size_t size, struct pvr_gem_object **obj, u8 **map)
{
	struct pvr_apple_s8003 *s = apple->chip_data;

	*obj = pvr_gem_object_create(apple->pvr_dev, size, T7000_VM_FLAGS);
	if (IS_ERR(*obj)) {
		int err = PTR_ERR(*obj);

		*obj = NULL;
		return err;
	}
	atomic_inc(&s->pm_objs_live);
	*map = pvr_gem_object_vmap(*obj);
	if (IS_ERR(*map)) {
		int err = PTR_ERR(*map);

		*map = NULL;
		t7000_pm_obj_put(apple, obj, map);
		return err;
	}
	return 0;
}

/*
 * A reference to the pool a VM takes now, made if there is none of @blocks
 * blocks. It allocates: for the submitting process, not the job worker.
 */
static struct t7000_pool *t7000_pool_get(struct pvr_apple *apple, u32 blocks)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	struct t7000_pool *pool;
	int err;

	mutex_lock(&s->pm_shared_lock);
	mutex_lock(&apple->submit_lock);
	pool = s->t7000_pool;
	if (pool && pool->blocks >= blocks)
		pool->users++;
	else
		pool = NULL;
	mutex_unlock(&apple->submit_lock);
	if (pool)
		goto out;
	pool = kzalloc_obj(*pool);
	if (!pool) {
		pool = ERR_PTR(-ENOMEM);
		goto out;
	}
	pool->users = 1;
	pool->blocks = blocks;
	if (s->v->soc->a9_channels)
		err = t7001_pool_alloc(apple, pool);
	else
		err = t7000_pm_obj(apple, (size_t)blocks * T7000_PM_SLICE_PAGES * SZ_4K,
				   &pool->obj, &pool->map);
	if (err) {
		kfree(pool);
		pool = ERR_PTR(err);
		goto out;
	}
	mutex_lock(&apple->submit_lock);
	s->t7000_pool = pool;
	mutex_unlock(&apple->submit_lock);
out:
	mutex_unlock(&s->pm_shared_lock);
	return pool;
}

/*
 * Before a scene of @vm goes on its pool, the scene of the pool's last user
 * is done. The job dependencies see to that, unless the other VM's geometry
 * job came without its fragment job: that scene is given up, as the A9's
 * (s8003_submit_geom()), and its fragment job refused if it comes.
 */
static int t7000_pool_take(struct pvr_apple *apple, struct s8003_vm *vm)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	struct t7000_pool *pool = vm->t7000.pool;
	struct s8003_vm *user = pool->user;
	u32 frag = apple->frag_seq;
	int err;

	if (user && user != vm && user->t7000.built == s->gen) {
		if ((s32)(pvr_apple_s8003_engine_done(apple, APPLE_ENGINE_FRAG) - frag) < 0)
			atomic64_inc(&s->pm_guard_waits);
		err = s8003_wait_done(apple, APPLE_ENGINE_FRAG, frag);
		if (!err && user->t7000.open)
			err = s8003_wait_done(apple, APPLE_ENGINE_GEOM, user->t7000.ta_seq);
		if (err)
			return err;
		if (user->t7000.open) {
			user->t7000.open = false;
			user->t7000.built = 0;
		}
	}
	pool->user = vm;
	return 0;
}

/*
 * Region headers as a mirrored ring (Apple's resource with flag 0x200000,
 * mapped page by page at VA and VA + its length, 0x847d738): a buffer of
 * R bytes mapped twice back to back, of 16 slices of the target's region
 * headers rounded up to 4 KiB at least. Each frame takes the next slice;
 * slices are never cleared. A dataset's ring: where it starts, R, the
 * slice, and the dataset's cursor (Apple's RTM +0x19c), kept in the data set
 * itself (&pvr_hwrt_dataset.apple_rgn) for as long as it exists.
 */

static int t7000_rgn_ring(struct pvr_vm_context *vm_ctx, u64 base, u32 slice, u64 *size)
{
	struct pvr_gem_object *obj, *mirror;
	u64 offset, range, mirror_offset, mirror_range;
	int err = -EINVAL;

	obj = pvr_vm_find_gem_object(vm_ctx, base, &offset, &range);
	if (!obj)
		return -EINVAL;
	mirror = pvr_vm_find_gem_object(vm_ctx, base + range, &mirror_offset, &mirror_range);
	if (mirror == obj && !offset && !mirror_offset && mirror_range == range &&
	    range == pvr_gem_object_size(obj) && is_power_of_2(range) &&
	    range >= roundup_pow_of_two(16 * slice)) {
		*size = range;
		err = 0;
	}
	if (mirror)
		pvr_gem_object_put(mirror);
	pvr_gem_object_put(obj);
	return err;
}

/*
 * Before a geometry job, in the submitting process: the target (one sample
 * so far), its region-header ring, and the VM's PM objects, mapped in the VM
 * once (the stack, the PM's tables) or kept unmapped (the pool).
 */
static int t7000_prepare_job(struct pvr_apple *apple, struct pvr_job *job)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	struct s8003_vm *vm;
	struct pvr_hwrt_dataset *dataset;
	struct s8003_rt rt;
	u64 ring = 0;
	u32 slice, blocks;
	bool a9 = s->v->soc->a9_channels;
	int err;

	if (job->type != DRM_PVR_JOB_TYPE_GEOMETRY)
		return 0;
	vm = xa_load(&s->vms, (unsigned long)job->ctx->vm_ctx);
	if (!vm)
		return -EINVAL;
	dataset = job->hwrt->hwrt_dataset;
	err = s8003_rt_derive(dataset, &rt);
	if (err) {
		atomic64_inc(&s->refused[S8003_REFUSED_PREPARE_RT]);
		return err;
	}
	if (dataset->samples != 1) {
		atomic64_inc(&s->refused[S8003_REFUSED_PREPARE_SAMPLES]);
		return -EOPNOTSUPP;
	}
	slice = ALIGN(rt.header, SZ_4K);
	if (!a9) {	/* the A8X takes the region headers at rgn_header_dev_addr, as the A9 */
		err = t7000_rgn_ring(vm->vm_ctx, job->hwrt->data.rgn_header_dev_addr, slice, &ring);
		if (err) {
			atomic64_inc(&s->refused[S8003_REFUSED_PREPARE_RING]);
			dev_warn_ratelimited(apple_dev(apple),
					     "geometry job refused: region headers at %#llx are not a mirrored ring of 16 slices of %#x\n",
					     job->hwrt->data.rgn_header_dev_addr, slice);
			return err;
		}
	}

	/*
	 * The submitting client's own context: a holder may wait on the GPU
	 * (up to the job timeout under submit_lock), so a killed client
	 * leaves instead of sleeping uninterruptibly behind it.
	 */
	err = mutex_lock_killable(&vm->prepare_lock);
	if (err)
		return err;
	if (!vm->t7000.stack) {
		struct pvr_gem_object *aux = NULL, *stack = NULL;
		u8 *aux_map = NULL, *stack_map = NULL;
		struct t7000_pool *pool = NULL;

		err = t7000_pm_obj(apple, T7000_PM_AUX_SIZE, &aux, &aux_map);
		if (!err)
			err = t7000_pm_obj(apple, T7000_PM_STACK_SIZE, &stack, &stack_map);
		if (!err) {
			pool = t7000_pool_get(apple, t7000_new_pool_blocks(s));
			if (IS_ERR(pool)) {
				err = PTR_ERR(pool);
				pool = NULL;
			}
		}
		if (!err)
			err = pvr_vm_map_reserved(vm->vm_ctx, aux, T7000_PM_AUX_VA, T7000_PM_AUX_SIZE);
		if (!err) {
			err = pvr_vm_map_reserved(vm->vm_ctx, stack, T7000_PM_STACK_VA,
						  T7000_PM_STACK_SIZE);
			if (err)
				pvr_vm_unmap_obj(vm->vm_ctx, aux, T7000_PM_AUX_VA, T7000_PM_AUX_SIZE);
		}
		mutex_lock(&apple->submit_lock);
		if (err) {
			t7000_pm_obj_put(apple, &aux, &aux_map);
			t7000_pm_obj_put(apple, &stack, &stack_map);
			t7000_pool_put(apple, vm, &pool);
			mutex_unlock(&apple->submit_lock);
			goto out;
		}
		vm->t7000.aux = aux;
		vm->t7000.aux_map = aux_map;
		vm->t7000.stack = stack;
		vm->t7000.stack_map = stack_map;
		vm->t7000.pool = pool;
		vm->t7000.blocks = pool->blocks;
		vm->t7000.want = pool->blocks;
		mutex_unlock(&apple->submit_lock);
	}
	/*
	 * A larger pool the feedback or a stall asked for: allocated here, in
	 * the submitting process, and taken by a geometry job once the scenes
	 * on the old one are done (t7000_submit_geom()).
	 */
	mutex_lock(&apple->submit_lock);
	blocks = max(vm->t7000.want, READ_ONCE(s->t7000_pm_floor));
	blocks = a9 || !READ_ONCE(a8_pm_grow) || vm->t7000.next_pool || blocks <= vm->t7000.blocks ? 0 :
		 min_t(u32, blocks, T7000_PM_BLOCKS_MAX);
	mutex_unlock(&apple->submit_lock);
	if (blocks) {
		struct t7000_pool *pool = t7000_pool_get(apple, blocks);

		if (!IS_ERR(pool)) {
			mutex_lock(&apple->submit_lock);
			if (!vm->t7000.next_pool)
				swap(vm->t7000.next_pool, pool);
			t7000_pool_put(apple, vm, &pool);
			mutex_unlock(&apple->submit_lock);
		}
	}
	/*
	 * The ring lives with the data set, which this job holds until it is
	 * freed: no other target's job can take it before this one is
	 * submitted. Its cursor starts at 0 with the data set.
	 */
	if (!a9) {
		mutex_lock(&apple->submit_lock);
		dataset->apple_rgn.ring = ring;
		dataset->apple_rgn.slice = slice;
		mutex_unlock(&apple->submit_lock);
	}
out:
	mutex_unlock(&vm->prepare_lock);
	return err;
}

/*
 * The A8X's PM: the A9's control words and scene record at the A8's per-VM
 * place (t7000_pm_control_va(), t7000_pm_list_va()), a list of slices {link to
 * the previous slice, 8 page numbers} (0x24 bytes) and the free list in the
 * VM's stack object: for each 16 KiB PM page its four 4 KiB frame numbers.
 * The pool is blocks x 8 chunks of 16 KiB, each physically contiguous (the
 * kernel's pages may be 4 KiB, a GEM object's pages need not be adjacent),
 * never mapped in a GPU VA: the PM writes their numbers to the hardware.
 */
#define T7001_PM_PAGE			SZ_16K
#define T7001_PM_BLOCK_CHUNKS		8
#define T7001_PM_SLICE			0x24

static void t7001_pool_free(struct pvr_apple *apple, struct t7000_pool *pool)
{
	u32 i;

	for (i = 0; i < pool->nchunks; i++) {
		if (!pool->chunk || !pool->chunk[i])
			continue;
		dma_unmap_page(apple_dev(apple), pool->chunk_dma[i], T7001_PM_PAGE,
			       DMA_BIDIRECTIONAL);
		__free_pages(pool->chunk[i], get_order(T7001_PM_PAGE));
	}
	kvfree(pool->chunk);
	kvfree(pool->chunk_dma);
	pool->chunk = NULL;
	pool->chunk_dma = NULL;
	pool->nchunks = 0;
}

static int t7001_pool_alloc(struct pvr_apple *apple, struct t7000_pool *pool)
{
	u32 i, n = pool->blocks * T7001_PM_BLOCK_CHUNKS;

	pool->chunk = kvcalloc(n, sizeof(*pool->chunk), GFP_KERNEL);
	pool->chunk_dma = kvcalloc(n, sizeof(*pool->chunk_dma), GFP_KERNEL);
	if (!pool->chunk || !pool->chunk_dma) {
		kvfree(pool->chunk);
		kvfree(pool->chunk_dma);
		pool->chunk = NULL;
		pool->chunk_dma = NULL;
		return -ENOMEM;
	}
	pool->nchunks = n;
	for (i = 0; i < n; i++) {
		pool->chunk[i] = alloc_pages(GFP_KERNEL | __GFP_ZERO | __GFP_NOWARN,
					     get_order(T7001_PM_PAGE));
		if (!pool->chunk[i])
			goto err;
		pool->chunk_dma[i] = dma_map_page(apple_dev(apple), pool->chunk[i], 0,
						  T7001_PM_PAGE, DMA_BIDIRECTIONAL);
		if (dma_mapping_error(apple_dev(apple), pool->chunk_dma[i])) {
			__free_pages(pool->chunk[i], get_order(T7001_PM_PAGE));
			pool->chunk[i] = NULL;
			goto err;
		}
	}
	return 0;
err:
	t7001_pool_free(apple, pool);
	return -ENOMEM;
}

static int t7001_pm_build(struct pvr_apple *apple, struct s8003_vm *vm)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	u8 *control = s->root.map + t7000_pm_control_va(vm);
	u8 *list = s->shared.map + t7000_pm_list_va(vm);
	u32 list_meta = s8003_meta_addr(S8003_SHARED_VA + t7000_pm_list_va(vm)), previous = 0;
	u32 blocks = vm->t7000.blocks, pages = blocks * T7000_PM_SLICE_PAGES;
	const struct t7000_pool *pool = vm->t7000.pool;
	u8 *record = control + S8003_PM_RECORD;
	u8 *free = vm->t7000.stack_map;
	unsigned int i, j, k;

	BUILD_BUG_ON(0x80 + T7000_PM_BLOCKS_MAX * T7001_PM_SLICE > T7000_PM_SET_SIZE);
	BUILD_BUG_ON(4 * T7000_PM_BLOCKS_MAX * T7000_PM_SLICE_PAGES > T7000_PM_STACK_SIZE);
	if (!blocks || blocks > T7000_PM_BLOCKS_MAX ||
	    pool->nchunks != blocks * T7001_PM_BLOCK_CHUNKS)
		return -EINVAL;
	vm->t7000.built = 0;
	s->t7000_pm_builds++;
	memset(free, 0, T7000_PM_STACK_SIZE);
	memset(vm->t7000.aux_map, 0, T7000_PM_AUX_SIZE);
	memset(control, 0, T7000_PM_SET_SIZE);
	memset(list, 0, T7000_PM_SET_SIZE);
	for (j = 0; j < blocks; j++) {
		u32 at = 0x80 + j * T7001_PM_SLICE;

		put32(list + at, previous);
		for (k = 0; k < T7001_PM_BLOCK_CHUNKS; k++) {
			u32 ppn = (u32)(pool->chunk_dma[j * T7001_PM_BLOCK_CHUNKS + k] >> 12);

			put32(list + at + 4 + 4 * k, ppn);
			for (i = 0; i < T7001_PM_PAGE / SZ_4K; i++)
				put32(free + 4 * ((j * T7001_PM_BLOCK_CHUNKS + k) * 4 + i), ppn + i);
		}
		previous = list_meta + at;
	}
	put32(list + T7000_PM_FEEDBACK_TAKEN, 1);
	put32(control + 0x10, previous);
	put64(control + 0x14, T7000_PM_STACK_VA);
	put32(control + 0x1c, pages * 4);
	put32(control + 0x20, pages);
	put32(control + 0x24, pages - 1);
	put32(control + 0x34, T7001_PM_PAGE);
	put32(control + 0x40, list_meta);
	put32(control + 0x54, pages);
	put32(control + 0x58, pages);
	put64(record + 0xa8, T7000_PM_AUX_VA);
	put64(record + 0xa0, T7000_PM_AUX_VA + T7000_PM_MACROTILE);
	put64(record + 0xb0, T7000_PM_AUX_VA + T7000_PM_MACROTILE + T7000_PM_MLIST);
	put32(record + 0xb8, list_meta + 0x40);
	wmb();
	vm->t7000.built = s->gen;
	return 0;
}

static void t7000_pm_feedback(struct pvr_apple *apple, struct s8003_vm *vm);
static void t7000_submit_times(struct pvr_apple_s8003 *s, enum pvr_apple_engine engine,
			       u64 t0, u64 t1, u64 t2);

/*
 * The A8X's geometry job: the A9's TA record and microsequence (s8003_fill_ta,
 * s8003_job_write) on the A8's job bookkeeping (the feedback, the PM set per
 * VM built anew for each start of the firmware, the record slot wait). The
 * region headers are at rgn_header_dev_addr, as on the A9. The PM control is
 * named by every TA (CMD_PM), the PM id is the VM's slot.
 */
static int t7001_submit_geom(struct pvr_apple *apple, struct s8003_vm *vm, struct pvr_job *job)
{
	struct pvr_hwrt_dataset *dataset = job->hwrt->hwrt_dataset;
	struct pvr_apple_s8003 *s = apple->chip_data;
	u32 addr = s8003_channel_addr(s, APPLE_ENGINE_GEOM);
	u8 *p = s8003_channel(s, APPLE_ENGINE_GEOM);
	u64 t0 = arch_timer_read_counter(), t1, t2;
	struct s8003_rt rt;
	u32 seq;
	int err;

	if (!vm->t7000.stack)
		return s8003_submit_error(apple, vm, "geometry", -EINVAL, S8003_REFUSED_NOT_PREPARED,
					  "not prepared");
	err = s8003_rt_derive(dataset, &rt);
	if (err)
		return s8003_submit_error(apple, vm, "geometry", err, S8003_REFUSED_RT,
					  "rt derive");
	/* Every earlier scene is done here (a geometry job waits for the last fragment job): take the last scene's feedback */
	if (vm->t7000.built == s->gen && !vm->t7000.open)
		t7000_pm_feedback(apple, vm);
	err = t7000_pool_take(apple, vm);
	if (err)
		return s8003_submit_error(apple, vm, "geometry", err, S8003_REFUSED_PM,
					  "shared PM pool busy");
	s->t7000_geom_vm = vm;
	if (vm->t7000.built != s->gen || vm->t7000.open) {
		err = t7001_pm_build(apple, vm);
		if (err)
			return s8003_submit_error(apple, vm, "geometry", err, S8003_REFUSED_PM,
						  "PM set build");
	}
	t1 = arch_timer_read_counter();
	/* The record slot of the job before the last one is free again (two alternating records) */
	if (apple->ta_seq)
		err = s8003_wait_done(apple, APPLE_ENGINE_GEOM, apple->ta_seq - 1);
	if (err)
		return s8003_submit_error(apple, vm, "geometry", err, S8003_REFUSED_SLOT_WAIT,
					  "record slot wait");
	t2 = arch_timer_read_counter();
	err = t7000_publish_check(apple, APPLE_ENGINE_GEOM);
	if (err)
		return s8003_submit_error(apple, vm, "geometry", err, S8003_REFUSED_PUBLISH,
					  "publish");
	t7000_submit_times(s, APPLE_ENGINE_GEOM, t0, t1, t2);

	seq = apple->ta_seq + 1;
	s8003_fill_ta(p + s8003_slot_of(seq, false).w, job->cmd, job->hwrt, &rt);
	s8003_job_write(s, p, addr, s8003_object_addr(&s->layout, S8003_CHANNEL),
			s8003_meta_addr(S8003_ROOT_VA + t7000_pm_control_va(vm)), vm->slot[0],
			vm->slot[0], false, seq, addr + S8003_CH_STAMP + 4, 0, true, 0, false);
	vm->t7000.open = true;
	vm->t7000.hwrt = job->hwrt;
	vm->t7000.ta_seq = seq;
	vm->t7000.rgn_addr = job->hwrt->data.rgn_header_dev_addr;
	t7000_slot_name(s, vm, false);
	apple->ta_seq = seq;
	t7000_publish(apple, APPLE_ENGINE_GEOM, (2 * seq) % S8003_CH_ENTRIES);
	return seq;
}

/*
 * The A8X's 3D record: the A9's fill (s8003_fill_3d) with what the 19H394
 * firmware's 3D needs on the J81:
 *  - the render targets' PBE register words from the Rogue command, two
 *    qwords per target at +0x158 (soc->pbe_3d; the A9's record has none: the
 *    A8's copies at +0x4c0 and +0x540 are not in this form);
 *  - EVENT_PIXEL_PDS_INFO (+0x3bc, RGX 0x628) with usc_sr_size (bits 9-14)
 *    doubled: the core counts it at twice the unit Mesa's A8 word has (0x202
 *    stalls even a clear, 0x402 renders; it is Apple's A9-family rule);
 *  - RGX 0xfd8 (+0x3c8) is half the A9's count: 4 at width 2 (1-5 render,
 *    0 and 8 stall; the widths 4 and 8 are inferred);
 *  - the output partition words (+0x108..+0x150) are zero: the A9's six
 *    partition slots land in other registers of the A8X's loader;
 *  - ISP_ZLS_PIXELS (+0x1d8, RGX 0xfd0) carries zls[5], which the A9 puts at
 *    +0x138 inside the zeroed partition words; the firmware reads it here;
 *  - ISP_CTL (+0x3c0, RGX 0xf38) is 0x0003700f, both ISP pipes enabled
 *    (PIPE_ENABLE 7): the A9's 0x0023000f leaves ISP1 idle on this 8-USC core;
 *    bit 17 (PROCESS_EMPTY_TILES) is off if user space's A9-form word has it off;
 *  - RGX 0x4070 (+0x3c4) follows the pixel output width as AGXG4G writes it:
 *    0x1fc at width 2, 0x3d at 4, 0x3e at 8 (the A9's word there is 0x408).
 */
static int t7001_fill_3d(u8 *w, const struct t7000_soc *soc, const struct pvr_apple_g5p_cmd_frag *cmd,
			 const struct pvr_hwrt_data *hwrt, const struct s8003_rt *rt)
{
	const struct pvr_apple_g5p_frag_regs *g = &cmd->g5p;
	u32 ctl = cmd->cmd.regs.isp_ctl;
	bool skip = ctl && !(ctl & BIT(17)) && !(g->flags & PVR_APPLE_G5P_FRAG_MSAA_RESOLVE);
	unsigned int i;
	int err;

	err = s8003_fill_3d(w, cmd, hwrt, rt, false);
	if (err)
		return err;
	for (i = 0; i < 8; i++) {
		put64(w + soc->pbe_3d + i * 16, cmd->cmd.regs.pbe_word[i][0]);
		put64(w + soc->pbe_3d + 8 + i * 16, cmd->cmd.regs.pbe_word[i][1]);
	}
	/* the A9's partition words (+0x108..+0x130) and zls[5] (+0x138) land in the A8X loader's 0xe020[6..7] / 0xe080[0..4]: Apple's kext form is 0 outside partition mode */
	memset(w + 0x108, 0, 0x50);
	put64(w + 0x1d8, g->zls[5]);
	/* usc_sr_size (bits 9-14) counted at twice the unit: 0x202 -> 0x402; the other fields, as the undocumented bits 15 and up, stay */
	put32(w + 0x3bc, (g->eot[2] & ~(0x3fu << 9)) | (((((g->eot[2] >> 9) & 0x3f) * 2) & 0x3f) << 9));
	put32(w + 0x3c0, 0x0001700f | (skip ? 0 : BIT(17)));
	put32(w + 0x3c4, g->pixel_output_width == 8 ? 0x3e :
			 g->pixel_output_width == 4 ? 0x3d : 0x1fc);
	put32(w + 0x3c8, max(1u, 0x2000u / ((g->pixel_output_width ?: 2) << 10)));	/* half the A9's count: 4 at width 2 */
	return 0;
}

/*
 * The A8X's fragment job: its scene's geometry job was submitted before it
 * (the A8's pairing: vm->t7000.open and the data set). The A9's 3D record,
 * microsequence and barrier (s8003_job_write, frag = true: CMD_WAIT on the
 * TA's finish stamp) on the A8's bookkeeping.
 */
static int t7001_submit_frag(struct pvr_apple *apple, struct s8003_vm *vm, struct pvr_job *job)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	u32 addr = s8003_channel_addr(s, APPLE_ENGINE_FRAG);
	u32 ta_addr = s8003_channel_addr(s, APPLE_ENGINE_GEOM);
	u8 *p = s8003_channel(s, APPLE_ENGINE_FRAG);
	u64 t0 = arch_timer_read_counter(), t2;
	struct s8003_rt rt;
	u32 seq;
	int err;

	if (!vm->t7000.open || vm->t7000.hwrt != job->hwrt || vm->t7000.built != s->gen)
		return s8003_submit_error(apple, vm, "fragment", -ECANCELED, S8003_REFUSED_NO_GEOM,
					   "its geometry job failed or was not submitted");
	err = s8003_rt_derive(job->hwrt->hwrt_dataset, &rt);
	if (err)
		return s8003_submit_error(apple, vm, "fragment", err, S8003_REFUSED_RT,
					  "rt derive");
	if (apple->frag_seq)
		err = s8003_wait_done(apple, APPLE_ENGINE_FRAG, apple->frag_seq - 1);
	if (err)
		return s8003_submit_error(apple, vm, "fragment", err, S8003_REFUSED_SLOT_WAIT,
					  "record slot wait");
	t2 = arch_timer_read_counter();
	err = t7000_publish_check(apple, APPLE_ENGINE_FRAG);
	if (err)
		return s8003_submit_error(apple, vm, "fragment", err, S8003_REFUSED_PUBLISH,
					  "publish");
	t7000_submit_times(s, APPLE_ENGINE_FRAG, t0, t0, t2);

	seq = apple->frag_seq + 1;
	err = t7001_fill_3d(p + s8003_slot_of(seq, true).w, s->v->soc, job->cmd, job->hwrt, &rt);
	if (err)
		return s8003_submit_error(apple, vm, "fragment", err, S8003_REFUSED_FILL,
					  "3D record fill");
	s8003_job_write(s, p, addr, s8003_object_addr(&s->layout, S8003_CHANNEL + 1),
			s8003_meta_addr(S8003_ROOT_VA + t7000_pm_control_va(vm)), vm->slot[0],
			vm->slot[0], true, seq, ta_addr + S8003_CH_STAMP + 4, vm->t7000.ta_seq, true, 0, true);
	s->t7000_frag_vm = vm;
	vm->t7000.open = false;
	t7000_slot_name(s, vm, true);
	apple->frag_seq = seq;
	t7000_publish(apple, APPLE_ENGINE_FRAG, (2 * seq) % S8003_CH_ENTRIES);
	return seq;
}

/* The A8's records */
#define T7000_TA_W_SIZE			0x568
#define T7000_3D_W_SIZE			0x8b0
#define T7000_TA_USEQ_SIZE		0xc0
#define T7000_3D_USEQ_SIZE		0x140

/*
 * A geometry job's record: the A9's fill moved to the A8's offsets (+8 from
 * 0x20 and from 0x3a4), with Apple's A8 values where they differ from the
 * A9's (the TA scratch base, the resume and TA PDS words and three scratch
 * pointers are zero, +0x3c8 is 0x22000, +0x530 is 0), and the region
 * headers' slice of this frame. The values are those of the record the
 * first triangle drew with (Mesa's twiddled-triangle job, recorded on
 * the iPod touch 6).
 */
static void t7000_fill_ta(u8 *w, const struct t7000_soc *soc, const struct pvr_apple_g5p_cmd_geom *cmd,
			  const struct pvr_hwrt_data *hwrt, const struct s8003_rt *rt, u64 rgn)
{
	const struct pvr_apple_g5p_geom_regs *g = &cmd->g5p;
	u64 tpc = hwrt->data.tail_ptrs_dev_addr;
	unsigned int i;

	memset(w, 0, T7000_TA_W_SIZE);
	put32(w + 0x28, 0x1e3ce508);
	put32(w + 0x2c, 0x1e3ce508);
	put64(w + 0x30, rgn);
	put64(w + 0x38, tpc);
	put64(w + 0x40, rt->ta_state);
	put64(w + 0x48, g->sample_positions ?: rt->positions);
	put64(w + 0x50, g->scratch_ptr[4]);
	put64(w + 0x58, g->scratch_ptr[5]);
	for (i = 0; i < 6; i++) {
		put32(w + 0x60 + i * 4, g->context_pds[0][i]);
		put32(w + 0x78 + i * 4, g->context_pds[1][i]);
	}
	put64(w + 0x90, g->ta_program);
	put64(w + 0xa0, cmd->cmd.regs.vdm_ctrl_stream_base & ~3ull);
	put32(w + 0x3ac, 0x00000088);
	put32(w + 0x3b0, 0x00000002);
	put64(w + 0x3b4, rt->ta_tiling[0]);
	put64(w + 0x3bc, rt->ta_tiling[1]);
	put32(w + 0x3c4, rt->ta_tiling_word);
	put32(w + 0x3c8, soc->te_psg);
	put64(w + 0x44c, tpc);
	put32(w + 0x454, rt->tpc);
	put64(w + 0x470, g->scratch_ptr[0]);
	put64(w + 0x490, g->scratch_ptr[4]);
}

/*
 * A fragment job's record, the same way: the A9's fill at the A8's offsets,
 * without the scale words (zero in Apple's records), Apple's ISP and output
 * words for one sample and an output width of 2 (+0x3c8..+0x3d4), and the
 * render targets' PBE register words from the Rogue command (set A at
 * +0x118 and +0x4c0, set B at +0x540, two qwords per target, as Apple's
 * fillers 0x8475dbc and 0x844aeb0 write them).
 */
static int t7000_fill_3d(u8 *w, const struct t7000_soc *soc, const struct pvr_apple_g5p_cmd_frag *cmd,
			 const struct s8003_rt *rt, u64 rgn)
{
	/* The register block's ZLS images and their copies further on (as recorded from the first triangle) */
	static const u16 zls[5][2] = {
		{ 0x80, 0x618 }, { 0x88, 0x628 }, { 0x90, 0x630 }, { 0x98, 0x648 }, { 0xa0, 0x650 },
	};
	const struct rogue_fwif_frag_regs *regs = &cmd->cmd.regs;
	const struct pvr_apple_g5p_frag_regs *g = &cmd->g5p;
	u64 positions = g->sample_positions ?: rt->positions;
	u32 ctl = regs->isp_ctl;
	bool skip = false;
	unsigned int i;

	if ((g->pixel_output_width && g->pixel_output_width != 2) || g->flags)
		return -EINVAL;
	if (ctl) {
		if ((ctl & ~BIT(17)) != 0x0001700f)
			return -EINVAL;
		skip = !(ctl & BIT(17));
	}

	memset(w, 0, T7000_3D_W_SIZE);
	put64(w + 0x20, rgn);
	put64(w + 0x28, rt->positions);
	put32(w + 0x30, rt->state);
	put32(w + 0x34, rt->padded);
	put32(w + 0x38, rt->region);
	put64(w + 0x60, positions);
	put64(w + 0x68, regs->isp_scissor_base & ~3ull);
	put64(w + 0x70, regs->isp_dbias_base & ~3ull);
	put64(w + 0x78, regs->isp_oclqry_base);
	for (i = 0; i < ARRAY_SIZE(zls); i++) {
		put64(w + zls[i][0], g->zls[i]);
		put64(w + zls[i][1], g->zls[i]);
	}
	put32(w + 0xa8, rt->region >> 2);
	put32(w + 0xb0, g->background[0]);
	put32(w + 0xb4, g->background[1]);
	put64(w + 0xb8, g->background_texture);
	for (i = 4; i < 8; i++)
		put32(w + 0xc0 + (i - 4) * 4, g->background[i]);
	for (i = 0; i < 8; i++) {
		put64(w + soc->pbe_3d + i * 16, regs->pbe_word[i][0]);
		put64(w + soc->pbe_3d + 8 + i * 16, regs->pbe_word[i][1]);
		put64(w + 0x4c0 + i * 16, regs->pbe_word[i][0]);
		put64(w + 0x4c8 + i * 16, regs->pbe_word[i][1]);
		put64(w + 0x540 + i * 16, regs->pbe_word[i][0]);
		put64(w + 0x548 + i * 16, regs->pbe_word[i][1]);
	}
	put32(w + 0x3a8, rt->padded);
	put32(w + 0x3ac, regs->isp_bgobjdepth);
	put32(w + 0x3b0, regs->isp_bgobjvals);
	put32(w + 0x3b8, 0x0000001f);
	/* The kext's upload has the halves of the first end-of-tile pair swapped */
	put32(w + 0x3bc, g->eot[1]);
	put32(w + 0x3c0, g->eot[0]);
	put32(w + 0x3c4, g->eot[2]);
	put32(w + 0x3c8, 0x0001700f | (skip ? 0 : BIT(17)));	/* ISP_CTL; PROCESS_EMPTY_TILES unless skipped */
	put32(w + 0x3cc, 0x000001fc);
	put32(w + 0x3d4, soc->word_3d4);
	put64(w + 0x498, regs->isp_dbias_base);
	put64(w + 0x4a8, regs->isp_scissor_base);
	for (i = 0; i < 8; i++)
		put32(w + 0x5c0 + i * 4, g->background[i]);
	put64(w + 0x5e0, g->background_texture);
	put32(w + 0x608, g->restore[0]);
	put32(w + 0x60c, g->restore[1]);
	for (i = 0; i < 3; i++) {
		put32(w + 0x670 + i * 4, g->eot[i]);
		put32(w + 0x684 + i * 4, g->eot_resume[i]);
	}
	put32(w + 0x698, regs->isp_bgobjdepth);
	put32(w + 0x69c, regs->isp_bgobjvals);
	put32(w + 0x6a0, 2);
	put32(w + 0x858, 1);
	return 0;
}

/* What the 3D engine is waited for between a fragment job's start and finish (P5 ms_3d) */
static const u32 t7000_3d_wait[24] = {
	0x201, 0x138204, 0x10, 0xf, 0 /* the channel object + 0x724 */, 0x14, 0x109f, 0x104000a,
	0x1f, 0x1f, 0xf48008, 0x10000015, 4, 0, 0x14, 0x109f, 0x13000a, 0x4000, 0x4000, 0x138204,
	0x4000, 0x104000a, 8, 8,
};

/*
 * The kernel's part of a render job (a8_ta_write()/a8_3d_write(), Apple's
 * P5 form): the record's links (tag, slot, dependency object, PM set and
 * state record, microsequence, stamps, the trace ID Metal passes per job)
 * and the microsequence: start (TA 0x23, 3D 0x25 with 23 arguments), the
 * timestamps around the wait, finish (0x24, 0x26). @k is the stamp's value
 * before this job; the job's finish writes k + 1.
 *
 * The timestamps are Apple's op 0x18 pair with Apple's operands (TA
 * FUN_fffffff00848d3e0: {W+0x558, W+0x560, W+0x560} after 0x23, {W+0x558,
 * W+0x560, W+0x564} after the wait; 3D {W+0x8a0, W+0x8a8, W+0x8ac}): the
 * result word gets the work's duration, and the firmware stores the
 * absolute start and end where the two pointer words point. Both engines
 * point them at their channel's @times, the start at +8 and the end at +0,
 * as the A9's s8003_job_write() points its own pair at two times per job.
 */
struct t7000_rjob {
	u32 ch, w, useq, object, slot, pm_id, control, s, dep, seq, k, trace, times;
	u32 pr_ch, pr_index;
};

static void t7000_ta_write(u8 *work, u8 *useq, const struct t7000_rjob *j)
{
	const u32 w = j->w, g = j->object + 0x724;
	const u32 mirror = j->ch + S8003_CH_STAMP, finish = mirror + 4;
	const u32 words[] = {
		0x23, w + 0x3ac, w + 0x28, j->s, g, j->ch, j->slot, j->k, j->pm_id, 0, j->k, 0,
		w + 0x46c, 0, 0, 0, j->seq,
		0x80000018, w + 0x558, w + 0x560, w + 0x560, j->seq,
		0x801,
		0x18, w + 0x558, w + 0x560, w + 0x564, j->seq,
		0x24, j->s, j->control, g, j->ch, j->slot, 0, w + 0x46c, 0, 0, j->seq, finish,
		j->k + 1, (u32)-0x70,
		0x40000017,
	};

	BUILD_BUG_ON(sizeof(words) > T7000_TA_USEQ_SIZE);
	put32(work + 0x4, j->slot);
	put32(work + 0xc, j->dep);
	put32(work + 0x10, j->pm_id);
	put32(work + 0x14, j->control);
	put32(work + 0x18, j->s);
	put32(work + 0x45c, j->useq);
	put32(work + 0x460, T7000_TA_USEQ_SIZE);
	put32(work + 0x464, j->pr_ch);
	put32(work + 0x468, j->pr_index);
	put32(work + 0x51c, j->trace);
	put32(work + 0x534, mirror);
	put32(work + 0x538, finish);
	put32(work + 0x53c, j->k + 1);
	put32(work + 0x54c, j->seq);
	put32(work + 0x550, j->k);
	put32(work + 0x560, j->times + 8);
	put32(work + 0x564, j->times);
	memset(useq, 0, T7000_TA_USEQ_SIZE);
	useq_put(useq, words, ARRAY_SIZE(words));
}

static void t7000_3d_write(u8 *work, u8 *useq, const struct t7000_rjob *j)
{
	const u32 w = j->w, g = j->object + 0x724;
	const u32 mirror = j->ch + S8003_CH_STAMP, finish = mirror + 4;
	const u32 start[] = {
		0x25, w + 0x3a8, w + 0x60, j->s, g, w + 0x7d8, w + 0x7dc, w + 0x860, j->ch, w, j->slot,
		j->k, j->pm_id, 0, j->k, 0, w + 0x6c0, w + 0x894, 0, 0, 0, 0, 0, j->seq,
		0x80000018, w + 0x8a0, w + 0x8a8, w + 0x8a8, j->seq,
	};
	const u32 finish_words[] = {
		0x18, w + 0x8a0, w + 0x8a8, w + 0x8ac, j->seq,
		0x26, j->seq, finish, j->k + 1, j->s, j->control, 1, g, w + 0x860, w + 0x7d8, j->ch, w,
		j->slot, w + 0x6c0, 0, 0, 0, (u32)-0xe8,
		0x40000017,
	};
	u32 wait[ARRAY_SIZE(t7000_3d_wait)];
	unsigned int i;
	u8 *out;

	BUILD_BUG_ON(sizeof(start) + sizeof(wait) + sizeof(finish_words) > T7000_3D_USEQ_SIZE);
	for (i = 0; i < ARRAY_SIZE(wait); i++)
		wait[i] = i == 4 ? g : t7000_3d_wait[i];
	put32(work + 0x0, 1);
	put32(work + 0x4, j->slot);
	put32(work + 0xc, j->useq);
	put32(work + 0x10, T7000_3D_USEQ_SIZE);
	put32(work + 0x14, j->dep);
	put32(work + 0x18, j->control);
	put32(work + 0x1c, j->s);
	put32(work + 0x850, j->trace);
	put32(work + 0x870, mirror);
	put32(work + 0x874, finish);
	put32(work + 0x878, j->k + 1);
	put32(work + 0x888, j->seq);
	put32(work + 0x88c, j->k);
	put32(work + 0x8a8, j->times + 8);
	put32(work + 0x8ac, j->times);
	memset(useq, 0, T7000_3D_USEQ_SIZE);
	out = useq_put(useq, start, ARRAY_SIZE(start));
	out = useq_put(out, wait, ARRAY_SIZE(wait));
	useq_put(out, finish_words, ARRAY_SIZE(finish_words));
}

/*
 * A geometry job: one record at a time on the TA channel (one pointer-ring
 * entry, its record; no PM command on the A8), on the VM's PM set, built
 * for this start of the firmware or again after a scene whose fragment
 * job never came, and S[1] for its scene as Apple's first frame. Its
 * partial-render index names the 3D ring entry of the frame's fragment
 * record.
 */
/*
 * The firmware's usage report at list +0x40 after a scene (high-water
 * pages, margin, -, request in blocks; +0x60 is 1 once taken, and the
 * firmware clears both when it starts a scene, 10008150), read as the A9
 * does (s8003_pm_feedback(): Apple's growPoolFromFirmwareFeedback): the
 * pool should hold three times the high-water mark or the margin plus a
 * block, else grow by the request. Memory only; submit_lock held.
 */
static void t7000_pm_feedback(struct pvr_apple *apple, struct s8003_vm *vm)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	u8 *list = s->shared.map + t7000_pm_list_va(vm);
	u32 high, margin, request, target, blocks = vm->t7000.blocks;

	lockdep_assert_held(&apple->submit_lock);
	if (get32(list + T7000_PM_FEEDBACK_TAKEN) == 1)
		return;
	rmb();	/* the flag before the words it covers */
	high = get32(list + T7000_PM_FEEDBACK);
	margin = get32(list + T7000_PM_FEEDBACK + 4);
	request = min(get32(list + T7000_PM_FEEDBACK + 12), (u32)S8003_PM_GROW_MAX);
	if (!READ_ONCE(a8_pm_grow)) {
		/* read only, at most once a second a VM: what the A8 reports */
		if (!vm->fb_at || ktime_ms_delta(ktime_get(), vm->fb_at) >= 1000) {
			vm->fb_at = ktime_get();
			dev_dbg(apple_dev(apple),
				"A8 PM usage (pool %u blocks): %u %u %u %u\n", blocks, high,
				margin, get32(list + T7000_PM_FEEDBACK + 8),
				get32(list + T7000_PM_FEEDBACK + 12));
		}
		return;
	}
	/* as the A9: at most every S8003_PM_FEEDBACK_MS */
	if (vm->fb_at && ktime_ms_delta(ktime_get(), vm->fb_at) < S8003_PM_FEEDBACK_MS)
		return;
	vm->fb_at = ktime_get();
	put32(list + T7000_PM_FEEDBACK_TAKEN, 1);
	wmb();
	/* Not from this pool: ignored */
	if (high > blocks * T7000_PM_SLICE_PAGES ||
	    margin > T7000_PM_BLOCKS_MAX * T7000_PM_SLICE_PAGES)
		return;
	target = DIV_ROUND_UP(max(3 * high, T7000_PM_SLICE_PAGES + margin), T7000_PM_SLICE_PAGES);
	if (target <= blocks && request)
		target = blocks + request;
	target = min_t(u32, target, T7000_PM_BLOCKS_MAX);
	if (target > vm->t7000.want) {
		dev_dbg(apple_dev(apple),
			"A8 PM pool feedback: high-water %u pages, margin %u, request %u: %u -> %u blocks\n",
			high, margin, request, blocks, target);
		vm->t7000.want = target;
	}
}

/*
 * A job's submit phases for t7000_phases(), in system counter ticks: from
 * the chip's submit (@t0) to the PM step's end (@t1), to the record slot
 * wait's end (@t2), to now, after the work ring's slot wait. Statistics
 * only; submit_lock held, right before the job's publish.
 */
static void t7000_submit_times(struct pvr_apple_s8003 *s, enum pvr_apple_engine engine,
			       u64 t0, u64 t1, u64 t2)
{
	s->t7000_submit_at[engine] = t0;
	s->t7000_pm_ticks[engine] = t1 - t0;
	s->t7000_slot_ticks[engine] = t2 - t1;
	s->t7000_ring_ticks[engine] = arch_timer_read_counter() - t2;
}

/*
 * A fragment job is submitted once its geometry job is (pvr_apple_job_armed()),
 * not once it finished: the firmware holds the 3D itself. Each 3D record
 * goes behind the barrier command {4, the TA's finish stamp, the value it
 * reaches, the job's number} (t7000_submit_frag()), Apple's form, so
 * the 3D starts when its TA is done without the host's interrupt, check,
 * signal and the fragment job's run_job in between. That barrier is what
 * Apple's A8 kext puts in front of each 3D record (seen in an iOS capture), so iOS
 * needs no host wait there; the A9's kext kicks a command buffer's TA and 3D
 * back to back (submitTAWorkAndKickMTS 0xfffffff006ca00a0 and its 3D twin
 * 0xfffffff006ca01f8), as the A9 here does (pvr_apple_chip_s8003.scenes).
 * A partial render then finds the 3D record its TA names (pr_index) in the
 * ring, as on iOS. 0 waits for the geometry job's fence as before.
 */
static bool a8_joint;
module_param(a8_joint, bool, 0644);
MODULE_PARM_DESC(a8_joint, "A8: submit a fragment job right after its geometry job, the firmware holds the 3D until the TA is done; change it only with the GPU idle (default 0)");

static bool t7000_joint(struct pvr_apple *apple)
{
	return READ_ONCE(a8_joint);
}

/*
 * The 3D record of fragment job @seq: with a8_joint the two alternate. A
 * fragment job is then written as soon as its geometry job is submitted,
 * some tens of microseconds after the job before it was seen done, while
 * the firmware may still retire that job: its interrupt came 80 us after
 * its stamp was visible on average, when measured, and the firmware reads the
 * record for the retirement (the mirror stamp's address and value at
 * W+0x870..0x878) and runs its microsequence to the end op (0x40000017).
 * Apple's kext writes each command buffer's records apart and reclaims
 * them on the firmware's completion event; the A9 here alternates two
 * (s8003_slot_of()). Without a8_joint the next fragment job came a geometry
 * job later (over 600 us), and the one record is kept as it was.
 */
static bool t7000_frag_slot1(struct pvr_apple_s8003 *s)
{
	return READ_ONCE(a8_joint) && s->t7000_frag_w != T7000_RCH1_W;
}

static int t7000_submit_geom(struct pvr_apple *apple, struct s8003_vm *vm, struct pvr_job *job)
{
	struct pvr_hwrt_dataset *dataset = job->hwrt->hwrt_dataset;
	struct pvr_apple_s8003 *s = apple->chip_data;
	u32 addr = s8003_channel_addr(s, APPLE_ENGINE_GEOM);
	u8 *p = s8003_channel(s, APPLE_ENGINE_GEOM);
	u64 t0 = arch_timer_read_counter(), t1, t2;
	struct t7000_rjob j;
	struct s8003_rt rt;
	u64 slice_addr;
	u32 seq;
	int err;

	if (!dataset->apple_rgn.ring || !vm->t7000.stack)
		return s8003_submit_error(apple, vm, "geometry", -EINVAL, S8003_REFUSED_NOT_PREPARED,
					  "not prepared");
	err = s8003_rt_derive(dataset, &rt);
	if (err)
		return s8003_submit_error(apple, vm, "geometry", err, S8003_REFUSED_RT,
					  "rt derive");
	/*
	 * Every earlier scene is done here (a geometry job waits for the last
	 * fragment job, pvr_apple_job_add_deps()): the pool is the firmware's
	 * no more. Take the last scene's feedback, then a larger pool if one
	 * is ready; the set is built anew on it.
	 */
	if (vm->t7000.built == s->gen && !vm->t7000.open)
		t7000_pm_feedback(apple, vm);
	if (vm->t7000.next_pool && !vm->t7000.open) {
		dev_info(apple_dev(apple), "A8 PM pool: %u -> %u blocks (%u KiB)\n", vm->t7000.blocks,
			 vm->t7000.next_pool->blocks, vm->t7000.next_pool->blocks * 128);
		t7000_pool_put(apple, vm, &vm->t7000.pool);
		swap(vm->t7000.pool, vm->t7000.next_pool);
		vm->t7000.blocks = vm->t7000.pool->blocks;
		vm->t7000.built = 0;
	}
	err = t7000_pool_take(apple, vm);
	if (err)
		return s8003_submit_error(apple, vm, "geometry", err, S8003_REFUSED_PM,
					  "shared PM pool busy");
	s->t7000_geom_vm = vm;
	if (vm->t7000.built != s->gen || vm->t7000.open) {
		err = t7000_pm_build(apple, vm);
		if (err)
			return s8003_submit_error(apple, vm, "geometry", err, S8003_REFUSED_PM,
						  "PM set build");
	}
	t1 = arch_timer_read_counter();
	err = s8003_wait_done(apple, APPLE_ENGINE_GEOM, apple->ta_seq);
	if (err)
		return s8003_submit_error(apple, vm, "geometry", err, S8003_REFUSED_SLOT_WAIT,
					  "record slot wait");
	t2 = arch_timer_read_counter();
	err = t7000_publish_check(apple, APPLE_ENGINE_GEOM);
	if (err)
		return s8003_submit_error(apple, vm, "geometry", err, S8003_REFUSED_PUBLISH,
					  "publish");
	t7000_submit_times(s, APPLE_ENGINE_GEOM, t0, t1, t2);

	seq = apple->ta_seq + 1;
	slice_addr = job->hwrt->data.rgn_header_dev_addr +
		     (dataset->apple_rgn.cursor & (dataset->apple_rgn.ring - 1));
	t7000_fill_ta(p + T7000_RCH_W, s->v->soc, job->cmd, job->hwrt, &rt, slice_addr);
	memset(p + T7000_RCH_TIMES, 0, 16);
	j = (struct t7000_rjob) {
		.ch = addr, .w = addr + T7000_RCH_W, .useq = addr + T7000_RCH_TA_USEQ,
		.object = s8003_object_addr(&s->layout, S8003_CHANNEL), .slot = vm->slot[0],
		.pm_id = t7000_pm_id(vm),
		.control = s8003_meta_addr(S8003_ROOT_VA + t7000_pm_control_va(vm)),
		.s = t7000_pm_s(vm), .dep = addr + S8003_CH_DEP, .seq = seq, .k = seq - 1,
		.trace = ++s->t7000_trace, .pr_ch = s8003_channel_addr(s, APPLE_ENGINE_FRAG),
		.pr_index = (2 * (apple->frag_seq + 1) - 1) % T7000_RCH_ENTRIES,
		.times = addr + T7000_RCH_TIMES,
	};
	t7000_ta_write(p + T7000_RCH_W, p + T7000_RCH_TA_USEQ, &j);
	put32(p + T7000_RCH_RING + ((seq - 1) % T7000_RCH_ENTRIES) * 4, j.w);
	/*
	 * The 3D ring entry this TA names for a partial render (pr_index) is
	 * written by its fragment job, which with a8_joint is written while
	 * this TA runs. Until then it names the last fragment job's record,
	 * complete and not rewritten (t7000_frag_slot1()), as it did before
	 * a8_joint; never a record being written.
	 */
	if (READ_ONCE(a8_joint) && s->t7000_frag_w)
		put32(s8003_channel(s, APPLE_ENGINE_FRAG) + T7000_RCH_RING + j.pr_index * 4,
		      j.pr_ch + s->t7000_frag_w);

	dataset->apple_rgn.cursor += dataset->apple_rgn.slice;
	vm->t7000.open = true;
	vm->t7000.hwrt = job->hwrt;
	vm->t7000.ta_seq = seq;
	vm->t7000.rgn_addr = slice_addr;
	t7000_slot_name(s, vm, false);
	apple->ta_seq = seq;
	t7000_publish(apple, APPLE_ENGINE_GEOM, seq % T7000_RCH_ENTRIES);
	return seq;
}

/*
 * A fragment job: its scene's geometry job was submitted before it. Two
 * pointer-ring entries, the barrier command {4, the TA's finish stamp, the
 * value it reaches, this job's number} and the record (P5b), the scene's
 * region-header slice, S[1] of the set.
 */
static int t7000_submit_frag(struct pvr_apple *apple, struct s8003_vm *vm, struct pvr_job *job)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	u32 addr = s8003_channel_addr(s, APPLE_ENGINE_FRAG);
	u32 ta_addr = s8003_channel_addr(s, APPLE_ENGINE_GEOM);
	u8 *p = s8003_channel(s, APPLE_ENGINE_FRAG), *cmd;
	u64 t0 = arch_timer_read_counter(), t2;
	u32 cmd_off, w_off, useq_off, times_off;
	struct t7000_rjob j;
	struct s8003_rt rt;
	u32 seq, ring;
	int err;

	BUILD_BUG_ON(T7000_RCH1_W - T7000_RCH1_CMD < S8003_CMD_SIZE);
	BUILD_BUG_ON(T7000_RCH1_3D_USEQ - T7000_RCH1_W < T7000_3D_W_SIZE);
	BUILD_BUG_ON(T7000_RCH1_TIMES - T7000_RCH1_3D_USEQ < T7000_3D_USEQ_SIZE);
	BUILD_BUG_ON(T7000_3D_CHANNEL + T7000_RCH1_TIMES + 16 > T7000_PM_CONTROL);

	if (!vm->t7000.open || vm->t7000.hwrt != job->hwrt || vm->t7000.built != s->gen)
		return s8003_submit_error(apple, vm, "fragment", -ECANCELED, S8003_REFUSED_NO_GEOM,
					   "its geometry job failed or was not submitted");
	err = s8003_rt_derive(job->hwrt->hwrt_dataset, &rt);
	if (err)
		return s8003_submit_error(apple, vm, "fragment", err, S8003_REFUSED_RT,
					  "rt derive");
	err = s8003_wait_done(apple, APPLE_ENGINE_FRAG, apple->frag_seq);
	if (err)
		return s8003_submit_error(apple, vm, "fragment", err, S8003_REFUSED_SLOT_WAIT,
					  "record slot wait");
	t2 = arch_timer_read_counter();
	err = t7000_publish_check(apple, APPLE_ENGINE_FRAG);
	if (err)
		return s8003_submit_error(apple, vm, "fragment", err, S8003_REFUSED_PUBLISH,
					  "publish");
	t7000_submit_times(s, APPLE_ENGINE_FRAG, t0, t0, t2);

	seq = apple->frag_seq + 1;
	/*
	 * Which record (t7000_frag_slot1()): with a8_joint the two alternate, so
	 * this job never rewrites the record of the job before it, which the
	 * firmware may still be retiring.
	 */
	if (t7000_frag_slot1(s)) {
		cmd_off = T7000_RCH1_CMD;
		w_off = T7000_RCH1_W;
		useq_off = T7000_RCH1_3D_USEQ;
		times_off = T7000_RCH1_TIMES;
	} else {
		cmd_off = T7000_RCH_CMD;
		w_off = T7000_RCH_W;
		useq_off = T7000_RCH_3D_USEQ;
		times_off = T7000_RCH_TIMES;
	}
	cmd = p + cmd_off;
	err = t7000_fill_3d(p + w_off, s->v->soc, job->cmd, &rt, vm->t7000.rgn_addr);
	if (err)
		return s8003_submit_error(apple, vm, "fragment", err, S8003_REFUSED_FILL,
					  "3D record fill");
	memset(p + times_off, 0, 16);
	j = (struct t7000_rjob) {
		.ch = addr, .w = addr + w_off, .useq = addr + useq_off,
		.object = s8003_object_addr(&s->layout, S8003_CHANNEL + 1), .slot = vm->slot[0],
		.pm_id = t7000_pm_id(vm),
		.control = s8003_meta_addr(S8003_ROOT_VA + t7000_pm_control_va(vm)),
		.s = t7000_pm_s(vm), .dep = ta_addr + S8003_CH_DEP, .seq = seq, .k = seq - 1,
		.trace = ++s->t7000_trace, .times = addr + times_off,
	};
	t7000_3d_write(p + w_off, p + useq_off, &j);
	memset(cmd, 0, S8003_CMD_SIZE);
	put32(cmd, S8003_CMD_WAIT);
	put32(cmd + 4, ta_addr + S8003_CH_STAMP + 4);
	put32(cmd + 8, vm->t7000.ta_seq);
	put32(cmd + 12, seq);
	/* the whole record before the ring entries that name it (a partial render reads them) */
	wmb();
	ring = (2 * (seq - 1)) % T7000_RCH_ENTRIES;
	put32(p + T7000_RCH_RING + ring * 4, addr + cmd_off);
	put32(p + T7000_RCH_RING + ((ring + 1) % T7000_RCH_ENTRIES) * 4, j.w);
	s->t7000_frag_w = w_off;
	s->t7000_frag_vm = vm;

	vm->t7000.open = false;
	t7000_slot_name(s, vm, true);
	apple->frag_seq = seq;
	t7000_publish(apple, APPLE_ENGINE_FRAG, (2 * seq) % T7000_RCH_ENTRIES);
	return seq;
}

/*
 * A fault in a job's context can leave the A8's firmware silent with
 * EVENT_STATUS bit 9 (MMU page fault) latched: no event and no watchdog. So
 * after the firmware's state, read EVENT_STATUS once, gated as every access
 * to the Rogue registers, and only with bit 9 set the BIF's two fault banks
 * once each: the faulting address, read or write, the requester's tag and
 * sideband, and the context (CAT_BASE: 0 the firmware's, a slot's, or a
 * PM's). The firmware's fault arm reads the same banks (0x10022c98). Never
 * in a loop: a tight poll of these registers during a job froze the whole
 * SoC. @why prefixes the lines.
 *
 * Return: whether EVENT_STATUS was read (the gate let it).
 */
static bool t7000_report_bif(struct pvr_apple *apple, const char *why)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	struct pvr_device *pvr_dev = apple->pvr_dev;
	u32 status, bank;
	bool fw_fault;

	if (s->stuck || !t7000_r0_gate(apple))
		return false;
	status = pvr_cr_read32(pvr_dev, ROGUE_CR_EVENT_STATUS);
	/*
	 * A lockup event from the firmware's MMU-fault arm (+8 = 0): the
	 * firmware took bit 9 off already (10005138), so the banks are read
	 * on its word, once, as the bit would have had them read.
	 */
	fw_fault = xchg(&s->t7000_mmu_arm, false);
	dev_err(apple_dev(apple), "%s: EVENT_STATUS %#x%s\n", why, status,
		status & ROGUE_CR_EVENT_STATUS_MMU_PAGE_FAULT_EN ? " (MMU page fault)" :
		fw_fault ? " (bit 9 taken by the firmware's MMU-fault arm)" :
		" (no MMU page fault: BIF banks not read)");
	if (!(status & ROGUE_CR_EVENT_STATUS_MMU_PAGE_FAULT_EN || fw_fault) ||
	    !t7000_r0_gate(apple))
		return true;
	for (bank = 0; bank < 2; bank++) {
		u32 reg = bank ? ROGUE_CR_BIF_FAULT_BANK1_MMU_STATUS : ROGUE_CR_BIF_FAULT_BANK0_MMU_STATUS;
		u32 req_reg = bank ? ROGUE_CR_BIF_FAULT_BANK1_REQ_STATUS :
				     ROGUE_CR_BIF_FAULT_BANK0_REQ_STATUS;
		u64 mmu = pvr_cr_read32(pvr_dev, reg) | (u64)pvr_cr_read32(pvr_dev, reg + 4) << 32;
		u64 req = pvr_cr_read32(pvr_dev, req_reg) |
			  (u64)pvr_cr_read32(pvr_dev, req_reg + 4) << 32;

		dev_err(apple_dev(apple),
			"GPU MMU fault bank %u: %s, context %llu, VA %#llx %s, tag %llu, sideband %#llx (mmu %#llx req %#llx)\n",
			bank, mmu & ROGUE_CR_BIF_FAULT_BANK0_MMU_STATUS_FAULT_EN ? "fault" : "no fault",
			(mmu >> ROGUE_CR_BIF_FAULT_BANK0_MMU_STATUS_CAT_BASE_SHIFT) & 0xf,
			req & ~ROGUE_CR_BIF_FAULT_BANK0_REQ_STATUS_ADDRESS_CLRMSK,
			req & ROGUE_CR_BIF_FAULT_BANK0_REQ_STATUS_RNW_EN ? "read" : "write",
			(req >> ROGUE_CR_BIF_FAULT_BANK0_REQ_STATUS_TAG_ID_SHIFT) & 0xf,
			(req >> ROGUE_CR_BIF_FAULT_BANK0_REQ_STATUS_TAG_SB_SHIFT) & 0x3f, mmu, req);
	}
	return true;
}

/*
 * The firmware stopped on a fault (a fault event, or a job's stamp that will
 * not come): the gated registers once, at the event, as iOS reads the banks
 * before it resets the firmware. The A10's licence check (the epoch's power
 * states) has no A8 counterpart; Fender state 1 and the PLL lock are the
 * A8's gate. pvr_apple_report_mmu_fault() calls this once per firmware start.
 */
static void t7000_report_fault(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;

	WRITE_ONCE(s->bif_read, t7000_report_bif(apple, "fault"));
}

/*
 * A type-4 event: the firmware's lockup recovery. The lockup checker
 * 1000f538 recovers once every active engine has its lockup flag; 100290a4
 * builds the event on its stack with 1000f800:
 * +0 type 4, +0xc and +0x18 from 10002ed0, +0x10 and +0x14 zero, +0x1c the
 * checker's argument, and +0x20/+0x24 from 10017c54. +0x28 is not written by
 * the builder: what the stack held (0x1001b5a8 and 0x1001afd8 were seen;
 * neither follows a call, the first is mid-instruction). +8 (written by
 * the undecoded 1000f820) is 0 when the lockup state was set to 2 by the
 * DM handler's MMU-fault arm (10005138: the firmware's status word had bit
 * 0x200, EVENT_STATUS bit 9, which it clears after reading the BIF banks
 * itself, 10022c98) and 1 from the watchdog count in 1000f538 (TA +0x830
 * flags); these are the only two writers of state 2. So arm 0 is an MMU
 * page fault the firmware took, not a stall for pages: a stall has no event.
 *
 * 10017c54 fills +0x24 one byte per group of the object at [GbP+260], each
 * byte the same four fields: bit 0 the group's +0, bit 1 its +4, bit 2 its
 * +0xc non-zero, bits 3-7 its +0x10 (groups at +0x318, +0x30, +0x600 and
 * +0x8e8 for bytes 0-3). The byte with bit 2 set moved with the locked
 * engine: 05 81 81 81 for a TA lockup (one run), 81 05 81 81 for a 3D one
 * (another), so bytes 0-2 are named TA, 3D and CL here [inferred from those
 * two]. The lockup state the firmware keeps in host memory, object 0x4b
 * (INIT +0x98: +0 state 0/1/2, +8/+0xc/+0x10 per-engine lockup counts, +0x14
 * the total, +0x18 the first locked engine; not yet seen on Linux), is
 * printed raw beside it, and each engine whose submitted and done counts
 * differ. Memory only: no register is read here.
 */
static void t7000_event_fault(struct pvr_apple *apple, const u8 *e)
{
	static const char *const groups[4] = { "TA", "3D", "CL", "group3" };
	static const char *const names[APPLE_ENGINES] = {
		[APPLE_ENGINE_GEOM] = "geometry",
		[APPLE_ENGINE_FRAG] = "fragment",
		[APPLE_ENGINE_COMPUTE] = "compute",
	};
	struct pvr_apple_s8003 *s = apple->chip_data;
	u32 arm = get_unaligned_le32(e + 8), w = get_unaligned_le32(e + 0x24);
	const u8 *lk = s8003_object(s, 0x4b);
	char locked[32] = "";
	int i, engine;

	if (get_unaligned_le32(e) != 4)
		return;
	/* the fault registers read next (t7000_report_fault()) take the banks */
	if (arm == 0)
		WRITE_ONCE(s->t7000_mmu_arm, true);
	for (i = 0; i < 4; i++) {
		u8 b = w >> (8 * i);

		if (b & BIT(2)) {
			strlcat(locked, groups[i], sizeof(locked));
			strlcat(locked, " ", sizeof(locked));
		}
	}
	dev_err(apple_dev(apple),
		"firmware lockup recovery: arm %u (%s), locked %s(+0x24 %#x: %s %u/%u/%u/%u %s %u/%u/%u/%u %s %u/%u/%u/%u %s %u/%u/%u/%u as +0/+4/+0xc set/+0x10), +0x1c %#x +0x20 %#x\n",
		arm, arm == 0 ? "the DM handler's MMU-fault arm" : arm == 1 ? "the TA/3D watchdog" : "?",
		locked[0] ? locked : "none ", w,
		groups[0], w & 1, (w >> 1) & 1, (w >> 2) & 1, (w >> 3) & 0x1f,
		groups[1], (w >> 8) & 1, (w >> 9) & 1, (w >> 10) & 1, (w >> 11) & 0x1f,
		groups[2], (w >> 16) & 1, (w >> 17) & 1, (w >> 18) & 1, (w >> 19) & 0x1f,
		groups[3], (w >> 24) & 1, (w >> 25) & 1, (w >> 26) & 1, (w >> 27) & 0x1f,
		get_unaligned_le32(e + 0x1c), get_unaligned_le32(e + 0x20));
	dev_err(apple_dev(apple),
		"firmware lockup recovery: object 0x4b %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x\n",
		get32(lk), get32(lk + 4), get32(lk + 8), get32(lk + 0xc), get32(lk + 0x10),
		get32(lk + 0x14), get32(lk + 0x18), get32(lk + 0x1c), get32(lk + 0x20),
		get32(lk + 0x24));
	for (engine = 0; engine < APPLE_ENGINES; engine++) {
		u32 submitted = s8003_submitted(apple, engine);
		u32 done = t7000_engine_done(apple, engine);

		if (submitted != done)
			dev_err(apple_dev(apple), "firmware lockup recovery: %s submitted %u done %u\n",
				names[engine], submitted, done);
	}
}

/*
 * At a hang: the parameter manager's state, for a TA that ran out of pages:
 * the TA object (INIT +0x88; +0x728 1 while the TA is active, +0x72c 2 after the out-of-memory handler 10012b24, the
 * watchdog's words +0x828..+0x840), the last geometry VM's PM control
 * (+0x24 pages, +0x28 top index, +0x3c/+0x40 the saved hardware words),
 * its list's usage report (+0x40..+0x4c, taken flag +0x60) and the stack
 * at the top index; all memory. Then R0+0x348, the PM's live top index,
 * read once through the gate. A stall for pages doubles the pool of the
 * next VM (t7000_pm_floor) and of this one, if it lives on.
 */
static void t7000_report_pm(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	const u8 *ta = s8003_object(s, S8003_CHANNEL);
	struct s8003_vm *vm = s->t7000_geom_vm;
	u32 oom = get32(ta + 0x72c);

	dev_err(apple_dev(apple),
		"hang: TA object +0x728 %#x +0x72c %#x%s; watchdog +0x828.. %08x %08x %08x %08x %08x %08x %08x\n",
		get32(ta + 0x728), oom, oom == 2 || oom == 3 ? " (out of parameter memory)" : "",
		get32(ta + 0x828), get32(ta + 0x82c), get32(ta + 0x830), get32(ta + 0x834),
		get32(ta + 0x838), get32(ta + 0x83c), get32(ta + 0x840));
	if (vm && vm->slot[0] && vm->t7000.stack_map) {
		const u8 *control = s->root.map + t7000_pm_control_va(vm);
		const u8 *list = s->shared.map + t7000_pm_list_va(vm);
		u32 top = get32(control + 0x28);

		dev_err(apple_dev(apple),
			"hang: PM pool %u blocks: control pages %u top %u saved %#x %#x; usage %u %u %u %u taken %u; stack[top] %#x\n",
			vm->t7000.blocks, get32(control + 0x24), top, get32(control + 0x3c),
			get32(control + 0x40), get32(list + T7000_PM_FEEDBACK),
			get32(list + T7000_PM_FEEDBACK + 4), get32(list + T7000_PM_FEEDBACK + 8),
			get32(list + T7000_PM_FEEDBACK + 12), get32(list + T7000_PM_FEEDBACK_TAKEN),
			top < T7000_PM_STACK_SIZE / 4 ? get32(vm->t7000.stack_map + 4 * top) : 0);
		if (oom == 2 || (oom == 3 && !top)) {
			u32 blocks = min_t(u32, 2 * vm->t7000.blocks, T7000_PM_BLOCKS_MAX);

			WRITE_ONCE(s->t7000_pm_floor, max(s->t7000_pm_floor, blocks));
			if (READ_ONCE(a8_pm_grow))
				vm->t7000.want = max(vm->t7000.want, blocks);
			dev_err(apple_dev(apple), "hang: new VMs' PM pools from now on at least %u blocks\n",
				s->t7000_pm_floor);
		}
	}
	if (s->stuck || !t7000_r0_gate(apple))
		return;
	dev_err(apple_dev(apple), "hang: R0+0x348 (PM top index) %#x\n",
		pvr_cr_read32(apple->pvr_dev, 0x348));
}

/*
 * A job timed out: the firmware's state from memory, then the fault
 * registers (t7000_report_bif()) unless the fault event read them already.
 */
static void t7000_report_hang(struct pvr_apple *apple)
{
	static const char *const names[] = { "compute", "geometry", "fragment" };
	struct pvr_apple_s8003 *s = apple->chip_data;
	int engine;

	for (engine = 0; engine < APPLE_ENGINES; engine++) {
		const u8 *p = s8003_channel(s, engine);
		const u8 *ctl = s8003_object(s, S8003_WORK_CTL + 4 * s8003_engine(engine));
		u32 stamp = engine == APPLE_ENGINE_COMPUTE ? S8003_CU_STAMP : S8003_CH_STAMP;

		dev_err(apple_dev(apple), "hang: %s: submitted %u, stamps %u %u, work ring %u/%u\n",
			names[engine], s8003_submitted(apple, engine), get32(p + stamp),
			get32(p + stamp + 4), get32(ctl + S8003_RING_CONSUMER),
			get32(ctl + S8003_RING_PRODUCER));
		if (engine == APPLE_ENGINE_COMPUTE)
			dev_err(apple_dev(apple),
				"hang: compute: watermarks %u %u %u %u host %u; records seq %u %u; previous job still retiring at submit %llu, longest mirror wait %llu us\n",
				get32(p + S8003_CH_CTL), get32(p + S8003_CH_CTL + 0x10),
				get32(p + S8003_CH_CTL + 0x20), get32(p + S8003_CH_CTL + 0x30),
				get32(p + S8003_CH_CTL + S8003_CH_CTL_HOST),
				get32(p + S8003_CH_W + 0x278), get32(p + T7000_CU_W1 + 0x278),
				s->t7000_cu_mirror_behind, s->t7000_cu_mirror_wait_max_us);
	}
	dev_err(apple_dev(apple), "hang: firmware %s, Fender state %#x\n",
		s->failed ? "rings unreadable" : READ_ONCE(apple->fault) ? "posted a fault" :
		"posted no fault",
		s->stuck || (s->v->soc->ps_domain && !t7000_ps_on(s)) ? 0 :
		readl(apple->fender + FENDER_POWER_STATE));
	t7000_report_pm(apple);
	/* once: the fault event's read, if the gate let it, else here */
	if (READ_ONCE(apple->fault_reported) && xchg(&s->bif_read, false)) {
		dev_err(apple_dev(apple), "hang: fault registers were read at the fault (above)\n");
		return;
	}
	t7000_report_bif(apple, "hang");
}

/*
 * A retired job's timeline from its record, which a later job of the
 * engine overwrites only once this one is done (s8003_wait_done()); the
 * record's sequence word tells. Its microsequence times the engine's work:
 * op 0x80000018 {result, start pointer, start pointer, seq} after the start
 * packet, op 0x18 {result, start pointer, end pointer, seq} after the wait,
 * with Apple's operands (TA W+0x558, W+0x560, W+0x564; 3D W+0x8a0, W+0x8a8,
 * W+0x8ac; CL W+0x280, W+0x288, W+0x28c). The result word is the work's
 * duration in the firmware's 24 MHz time (the firmware converts the Rogue
 * timer through its correlation and compares such times against 0x5dbf,
 * 1 ms; PLATFORM +0x280 = 24000; the A9's same op measured 24 ticks/us)
 * [I]: measured raw words were 0x25e..0x2e5 (TA) and 0x35a..0x424 (3D), 25..44
 * us. The pointer words say where the firmware stores the absolute start
 * and end (t7000_ta_write(), t7000_3d_write(): T7000_RCH_TIMES +8 and +0,
 * zeroed per job); measurements showed the 3D's end there in the system counter's
 * clock. Both render engines: start_to_end from the result, kick_to_start
 * and end_to_signal from the end, the phases of the job (t7000_phases()),
 * and the first four whose end is missing or off by more than a second are
 * logged raw. Memory only, under fence_lock.
 */
#define T7000_FW_TICKS_PER_US		24

/* The phases of a job whose timeline is usable (struct t7000_phases), in counter ticks */
static void t7000_phases(struct pvr_apple *apple, enum pvr_apple_engine engine, u32 kick,
			 u32 start, u32 end, u32 now, u32 stamped_start, ktime_t now_kt, u32 freq)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	struct t7000_phases *ph = &s->t7000_ph[engine];
	u32 submit = (u32)s->t7000_submit_at[engine], host = kick - submit;
	u32 tail_us = (now - end) / freq;
	ktime_t irq_at = READ_ONCE(apple->irq_at);
	s64 irq_us;

	if (!stamped_start)
		ph->start_stamp_none++;
	else if (abs((s32)(stamped_start - start)) > 2 * (s32)freq)
		ph->start_stamp_off++;
	if (!s->t7000_submit_at[engine] || host / freq > USEC_PER_SEC)
		return;
	pvr_apple_stat_add(&ph->total, (now - submit) / freq);
	pvr_apple_stat_add(&ph->host, host / freq);
	pvr_apple_stat_add(&ph->wait, (start - kick) / freq);
	pvr_apple_stat_add(&ph->run, (end - start) / freq);
	pvr_apple_stat_add(&ph->tail, tail_us);
	if (engine == APPLE_ENGINE_GEOM)
		pvr_apple_stat_add(&ph->pm, s->t7000_pm_ticks[engine] / freq);
	pvr_apple_stat_add(&ph->slot, s->t7000_slot_ticks[engine] / freq);
	pvr_apple_stat_add(&ph->ring, s->t7000_ring_ticks[engine] / freq);
	/* a fragment job the firmware held for its TA (a8_joint): that wait, then the hand-off */
	if (engine == APPLE_ENGINE_FRAG && s->t7000_geom_end &&
	    (s32)(s->t7000_geom_end - kick) > 0 && (s32)(start - s->t7000_geom_end) >= 0) {
		pvr_apple_stat_add(&ph->ta_wait, (s->t7000_geom_end - kick) / freq);
		pvr_apple_stat_add(&ph->ta_to_3d, (start - s->t7000_geom_end) / freq);
	} else {
		pvr_apple_stat_add(s->t7000_kick_woke[engine] ? &ph->wait_woke : &ph->wait_awake,
				   (start - kick) / freq);
	}
	/* the check that retires this job: one an interrupt after the end led to, or not */
	irq_us = irq_at && !ktime_after(irq_at, now_kt) ? ktime_us_delta(now_kt, irq_at) : -1;
	if (irq_us >= 0 && irq_us <= tail_us) {
		pvr_apple_stat_add(&ph->end_to_irq, tail_us - irq_us);
		pvr_apple_stat_add(&ph->irq_to_signal, irq_us);
	} else {
		pvr_apple_stat_add(&ph->end_to_check, tail_us);
	}
}

static void t7000_job_retired(struct pvr_apple *apple, enum pvr_apple_engine engine, u32 seq)
{
	static const struct { u32 w, seq, result; } at[APPLE_ENGINES] = {
		[APPLE_ENGINE_GEOM] = { T7000_RCH_W, 0x54c, 0x558 },
		[APPLE_ENGINE_FRAG] = { T7000_RCH_W, 0x888, 0x8a0 },
		[APPLE_ENGINE_COMPUTE] = { S8003_CH_W, 0x278, 0x280 },
	};
	struct pvr_apple_s8003 *s = apple->chip_data;
	const u8 *p = s8003_channel(s, engine), *w = p + at[engine].w;
	u32 times = T7000_RCH_TIMES;
	ktime_t now_kt = ktime_get();
	u32 freq = arch_timer_get_cntfrq() / 1000000, now = (u32)arch_timer_read_counter();
	u32 kick = (u32)s->t7000_kick[engine], end, start;
	u64 run = get_unaligned_le64(w + at[engine].result);
	s32 wait, tail;

	s->t7000_jobs_retired++;
	s->t7000_ev_lead--;
	if (engine == APPLE_ENGINE_GEOM)
		s->t7000_geom_end = 0;
	/* the record this fragment job was written to: no later one is written before it retires */
	if (engine == APPLE_ENGINE_FRAG && s->t7000_frag_w == T7000_RCH1_W) {
		w = p + T7000_RCH1_W;
		times = T7000_RCH1_TIMES;
	}
	if (engine == APPLE_ENGINE_COMPUTE && s->t7000_cu_w[seq & 1])
		w = p + s->t7000_cu_w[seq & 1];
	if (get32(w + at[engine].seq) != seq)
		return;
	if (run / T7000_FW_TICKS_PER_US <= USEC_PER_SEC)
		pvr_apple_stat_add(&s->t7000_fw_run_us[engine], run / T7000_FW_TICKS_PER_US);
	if (engine == APPLE_ENGINE_COMPUTE || !freq)
		return;
	end = get32(p + times);
	start = end - (u32)run * (freq / T7000_FW_TICKS_PER_US ?: 1);
	wait = start - kick;
	tail = now - end;
	if (!end || wait < 0 || tail < 0 || wait / freq > USEC_PER_SEC ||
	    tail / freq > USEC_PER_SEC) {
		/* the first few raw, to tell what the firmware stored and in which clock */
		if (s->t7000_fw_bad[engine]++ < 4)
			dev_info(apple_dev(apple),
				 "A8 timeline raw: engine %d seq %u kick %#x now %#x (counter %u MHz); result %#llx; times %08x %08x %08x %08x\n",
				 engine, seq, kick, now, freq, run, get32(p + times),
				 get32(p + times + 4), get32(p + times + 8),
				 get32(p + times + 12));
		return;
	}
	pvr_apple_stat_add(&s->t7000_fw_wait_us[engine], wait / freq);
	pvr_apple_stat_add(&s->t7000_fw_tail_us[engine], tail / freq);
	if (engine == APPLE_ENGINE_GEOM)
		s->t7000_geom_end = end;
	t7000_phases(apple, engine, kick, start, end, now, get32(p + times + 8),
		     now_kt, freq);
}

static void t7000_debugfs_reset(struct pvr_apple *apple)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	unsigned int i;

	if (!s)
		return;
	memset(s->t7000_fw_wait_us, 0, sizeof(s->t7000_fw_wait_us));
	memset(s->t7000_fw_run_us, 0, sizeof(s->t7000_fw_run_us));
	memset(s->t7000_fw_tail_us, 0, sizeof(s->t7000_fw_tail_us));
	memset(s->t7000_fw_bad, 0, sizeof(s->t7000_fw_bad));
	memset(s->t7000_ph, 0, sizeof(s->t7000_ph));
	s->t7000_pm_builds = 0;
	s->t7000_irq_found = 0;
	s->t7000_irq_polled = 0;
	s->t7000_irq_stamp_event = 0;
	s->t7000_irq_rings = 0;
	s->t7000_irq_none = 0;
	s->t7000_stamp_events = 0;
	s->t7000_jobs_retired = 0;
	atomic64_set(&s->doorbells, 0);
	atomic64_set(&s->doorbell_wakes, 0);
	atomic64_set(&s->doorbell_pll_unlocked, 0);
	atomic64_set(&s->doorbell_refused, 0);
	s->t7000_cu_mirror_behind = 0;
	s->t7000_cu_mirror_wait_max_us = 0;
	for (i = 0; i < S8003_REFUSALS; i++)
		atomic64_set(&s->refused[i], 0);
}

/*
 * Which A8 interrupts find their job (&pvr_apple_chip.irq_checked), from
 * memory only, before the rings are drained. A private cursor over the
 * event ring counts every stamp event the firmware posts; t7000_job_retired()
 * counts every retired job. Their running difference (never reset) tells,
 * at an interrupt whose check found nothing, whether the firmware had posted
 * more stamp events than jobs retired (stamp_event_ahead: the event came
 * before the stamp it reports; the first four are logged with the event and
 * the stamps) or not (for_retired_job: the interrupt of a job a check
 * without an interrupt had retired first, when one had since the previous
 * interrupt; else one with only log/statistics/trace entries, or with
 * nothing new). Meaningful while the firmware posts one stamp event per job:
 * stamp_events against jobs_retired shows it. Under fence_lock.
 */
static void t7000_irq_checked(struct pvr_apple *apple, unsigned int retired, bool polled)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	u8 *ctl = s8003_object(s, S8003_EVENT_CTL);
	const u8 *events = s8003_object(s, S8003_EVENTS), *stamp_event = NULL;
	u32 producer = ring_read(ctl, S8003_RING_PRODUCER), cursor = s->t7000_ev_cursor;
	unsigned int lane;
	bool rings = false;

	if (producer >= APPLE_RING_ENTRIES)
		return;
	/* a new start of the firmware: its rings begin anew; count from here */
	if (s->t7000_ev_gen != s->gen || cursor >= APPLE_RING_ENTRIES) {
		s->t7000_ev_gen = s->gen;
		s->t7000_ev_lead = 0;
		cursor = producer;
	}
	rmb();	/* the index before the entries it covers */
	for (; cursor != producer; cursor = (cursor + 1) % APPLE_RING_ENTRIES) {
		const u8 *e = events + cursor * S8003_EVENT_SIZE;

		if (get_unaligned_le32(e) == S8003_EVENT_STAMP) {
			s->t7000_stamp_events++;
			s->t7000_ev_lead++;
			stamp_event = e;
		}
	}
	s->t7000_ev_cursor = cursor;
	for (lane = 0; lane < s->v->log_lanes && !rings; lane++) {
		u8 *log = s8003_object(s, S8003_LOG_CTL) + lane * s->v->ring_ctl_size;

		rings = ring_read(log, S8003_RING_CONSUMER) != ring_read(log, S8003_RING_PRODUCER);
	}
	rings |= ring_read(s8003_object(s, S8003_STATS_CTL), S8003_RING_CONSUMER) !=
		 ring_read(s8003_object(s, S8003_STATS_CTL), S8003_RING_PRODUCER);
	rings |= ring_read(s8003_object(s, S8003_TRACE_CTL), S8003_RING_CONSUMER) !=
		 ring_read(s8003_object(s, S8003_TRACE_CTL), S8003_RING_PRODUCER);

	if (retired) {
		s->t7000_irq_found++;
	} else if (s->t7000_ev_lead > 0) {
		if (s->t7000_irq_stamp_event++ < 4) {
			const u8 *ta = s8003_channel(s, APPLE_ENGINE_GEOM);
			const u8 *td = s8003_channel(s, APPLE_ENGINE_FRAG);

			dev_info(apple_dev(apple),
				 "A8 interrupt before its stamp: events ahead of retirements by %lld, last new stamp event %*ph; TA submitted %u stamps %u %u; 3D submitted %u stamps %u %u\n",
				 s->t7000_ev_lead, S8003_EVENT_SIZE - 4,
				 stamp_event ? stamp_event + 4 : events, s8003_submitted(apple, APPLE_ENGINE_GEOM),
				 get32(ta + S8003_CH_STAMP), get32(ta + S8003_CH_STAMP + 4),
				 s8003_submitted(apple, APPLE_ENGINE_FRAG), get32(td + S8003_CH_STAMP),
				 get32(td + S8003_CH_STAMP + 4));
		}
	} else if (polled) {
		s->t7000_irq_polled++;
	} else if (rings) {
		s->t7000_irq_rings++;
	} else {
		s->t7000_irq_none++;
	}
}

/*
 * The backup completion check's period while jobs are pending (with the
 * interrupt taken): the firmware raises its interrupt some time after it
 * writes a job's stamp, and in one measurement the 250 us check found 71% of
 * the jobs first. A tunable, to measure the trade against CPU wake-ups.
 */
static unsigned int a8_poll_us = 250;
module_param(a8_poll_us, uint, 0644);
MODULE_PARM_DESC(a8_poll_us, "A8: backup completion check period in us while jobs are pending (20..1000, default 250)");

static unsigned int t7000_poll_us(struct pvr_apple *apple)
{
	return clamp(READ_ONCE(a8_poll_us), 20u, 1000u);
}

/*
 * An interrupt whose check finds its job not done in memory yet: measurements show
 * that is most of them (interrupts that found nothing ~5200 against ~1950
 * that found their job), and the 100 us fast period then found the job.
 * The first re-check comes sooner; the fast period follows.
 */
static unsigned int a8_recheck_us = 20;
module_param(a8_recheck_us, uint, 0644);
MODULE_PARM_DESC(a8_recheck_us, "A8: first re-check after an interrupt that found nothing, in us (5..250, default 20)");

static unsigned int t7000_recheck_us(struct pvr_apple *apple)
{
	return clamp(READ_ONCE(a8_recheck_us), 5u, 250u);
}

static u64 t7000_avg(const struct pvr_apple_stat *st)
{
	return st->n ? div64_u64(st->sum, st->n) : 0;
}

/*
 * debugfs apple_jobs: an engine's phases (struct t7000_phases), averages in
 * us over the same jobs, so the first line adds up to its total; the second
 * splits its parts, each with its own count.
 */
static void t7000_phases_show(struct seq_file *m, const char *name, const struct t7000_phases *ph)
{
	seq_printf(m, "a8 %s phases_us n %llu total %llu = submit_to_doorbell %llu + doorbell_to_start %llu + start_to_end %llu + end_to_signal %llu\n",
		   name, ph->total.n, t7000_avg(&ph->total), t7000_avg(&ph->host),
		   t7000_avg(&ph->wait), t7000_avg(&ph->run), t7000_avg(&ph->tail));
	seq_printf(m, "a8 %s phases_detail_us submit: pm %llu slot_wait %llu ring_wait %llu; doorbell_to_start: awake %llu (n %llu) after_fender_wake %llu (n %llu) behind_ta %llu + ta_end_to_3d_start %llu (n %llu); end_to_signal: irq %llu + irq_to_signal %llu (n %llu) by_check %llu (n %llu); max total %llu host %llu wait %llu run %llu tail %llu; start_stamp none %llu off %llu\n",
		   name, t7000_avg(&ph->pm), t7000_avg(&ph->slot), t7000_avg(&ph->ring),
		   t7000_avg(&ph->wait_awake), ph->wait_awake.n,
		   t7000_avg(&ph->wait_woke), ph->wait_woke.n,
		   t7000_avg(&ph->ta_wait), t7000_avg(&ph->ta_to_3d), ph->ta_wait.n,
		   t7000_avg(&ph->end_to_irq), t7000_avg(&ph->irq_to_signal), ph->end_to_irq.n,
		   t7000_avg(&ph->end_to_check), ph->end_to_check.n,
		   ph->total.max, ph->host.max, ph->wait.max, ph->run.max, ph->tail.max,
		   ph->start_stamp_none, ph->start_stamp_off);
}

/* debugfs apple_jobs: per-VM state alive and the doorbells, statistics only */
static void t7000_debugfs_show(struct pvr_apple *apple, struct seq_file *m)
{
	static const char *const names[APPLE_ENGINES] = {
		[APPLE_ENGINE_GEOM] = "geometry",
		[APPLE_ENGINE_FRAG] = "fragment",
		[APPLE_ENGINE_COMPUTE] = "compute",
	};
	struct pvr_apple_s8003 *s = apple->chip_data;
	u32 pmin, pmax;
	unsigned int r;
	int engine;

	if (!s)
		return;
	/* the park VM is a VM context with a VM state of its own: the idle baseline */
	seq_printf(m, "a8 live vm_states %d pm_objs %d (park VM %d)\n", atomic_read(&s->vms_live),
		   atomic_read(&s->pm_objs_live), s->park_vm ? 1 : 0);
	seq_printf(m, "a8 pm_blocks new VMs %u (a8_pm_blocks %u, SoC start %u, stall floor %u, max %u)\n",
		   t7000_new_pool_blocks(s), READ_ONCE(a8_pm_blocks),
		   s->v->soc ? s->v->soc->pm_blocks : 0, READ_ONCE(s->t7000_pm_floor),
		   (u32)T7000_PM_BLOCKS_MAX);
	mutex_lock(&apple->submit_lock);
	seq_printf(m, "a8 pm pool %u blocks, VMs on it %u, guard_waits %lld\n",
		   s->t7000_pool ? s->t7000_pool->blocks : 0,
		   s->t7000_pool ? s->t7000_pool->users : 0,
		   (long long)atomic64_read(&s->pm_guard_waits));
	mutex_unlock(&apple->submit_lock);
	seq_printf(m, "a8 compute prev_still_retiring %llu longest_mirror_wait_us %llu\n",
		   s->t7000_cu_mirror_behind, s->t7000_cu_mirror_wait_max_us);
	seq_printf(m, "a8 doorbells %lld in_fender_state_0 %lld pll5_relocking %lld not_rung %lld\n",
		   (long long)atomic64_read(&s->doorbells),
		   (long long)atomic64_read(&s->doorbell_wakes),
		   (long long)atomic64_read(&s->doorbell_pll_unlocked),
		   (long long)atomic64_read(&s->doorbell_refused));
	/* jobs refused, by reason: all 0 when every job reached the firmware */
	seq_puts(m, "a8 refused");
	for (r = 0; r < S8003_REFUSALS; r++)
		seq_printf(m, " %s %lld", s8003_refusal_name[r],
			   (long long)atomic64_read(&s->refused[r]));
	seq_putc(m, '\n');
	seq_printf(m, "a8 irqs found_job %llu; found nothing: stamp_event_ahead %llu for_retired_job %llu other_rings_only %llu nothing_new %llu; stamp_events %llu jobs_retired %llu lead %lld\n",
		   s->t7000_irq_found, s->t7000_irq_stamp_event, s->t7000_irq_polled,
		   s->t7000_irq_rings, s->t7000_irq_none, s->t7000_stamp_events,
		   s->t7000_jobs_retired, s->t7000_ev_lead);
	seq_printf(m, "a8 pm_builds %llu poll_us %u\n", s->t7000_pm_builds, t7000_poll_us(apple));
	for (engine = 0; engine < APPLE_ENGINES; engine++) {
		const struct pvr_apple_stat *st[3] = {
			&s->t7000_fw_wait_us[engine], &s->t7000_fw_run_us[engine],
			&s->t7000_fw_tail_us[engine],
		};
		static const char *const what[3] = { "kick_to_start", "start_to_end", "end_to_signal" };
		int i;

		for (i = 0; i < 3; i++)
			seq_printf(m, "a8 %s fw %s_us last %llu max %llu avg %llu n %llu\n",
				   names[engine], what[i], st[i]->last, st[i]->max,
				   st[i]->n ? div64_u64(st[i]->sum, st[i]->n) : 0, st[i]->n);
		seq_printf(m, "a8 %s fw timestamps unusable %llu\n", names[engine],
			   s->t7000_fw_bad[engine]);
		if (engine != APPLE_ENGINE_COMPUTE)
			t7000_phases_show(m, names[engine], &s->t7000_ph[engine]);
	}
	seq_printf(m, "a8 joint %d (fragment job submitted after its geometry job's submit)\n",
		   READ_ONCE(a8_joint));
	t7000_perf_range(s->v->soc, pvr_apple_start_power_state(apple), &pmin, &pmax);
	seq_printf(m, "a8 perf floor %u ceil %u fender_ps %#x pll %#x\n", pmin, pmax,
		   t7000_ps_on(s) ? readl(apple->fender + FENDER_POWER_STATE) : 0,
		   t7000_ps_on(s) ? pmgr_read(s, s->v->soc->pll) : 0);
}

static void t7000_iounmap(void *addr)
{
	iounmap((void __iomem *)addr);
}

/*
 * Registers another driver owns as well (the power manager's): mapped, not
 * requested, and non-posted as every Apple device's.
 */
static void __iomem *t7000_ioremap(struct device *dev, const char *name)
{
	struct resource *res = platform_get_resource_byname(to_platform_device(dev),
							    IORESOURCE_MEM, name);
	void __iomem *addr;

	if (!res)
		return NULL;
	addr = ioremap_np(res->start, resource_size(res));
	if (!addr || devm_add_action_or_reset(dev, t7000_iounmap, (void __force *)addr))
		return NULL;
	return addr;
}

/*
 * The performance rows the firmware is told (PLATFORM +0x314, +0x354): MHz
 * and mV of states 1-6, state 0 being off. iBoot sets them per chip: four
 * iPad mini 2 (J85) units gave four sets, up to 66 mV apart. With an OPP
 * table in the device tree, m1n1 fills it at each boot from the Apple
 * device tree's sgx perf-states, and the rows come from it. An empty table
 * (an older m1n1) stops the GPU rather than guess a unit's voltages, except
 * on the S5L8965X (iPad Air), which ran the J71's rows before it had a
 * table and keeps them. Without a table, the SoC's rows (A8).
 */
static int t7000_perf_rows(struct pvr_apple_s8003 *s)
{
	struct device *dev = apple_dev(s->apple);
	const struct t7000_soc *soc = s->v->soc;
	unsigned int level;

	/* the SoC's rows (A8: 7, A8X: fewer, and no mV table); the A7's come from the OPP table below */
	memcpy(s->mhz, soc->mhz, min_t(size_t, soc->nr_mhz, ARRAY_SIZE(s->mhz)) * sizeof(*s->mhz));
	if (soc->mv)
		memcpy(s->mv, soc->mv, min_t(size_t, soc->nr_mhz, ARRAY_SIZE(s->mv)) * sizeof(*s->mv));
	if (!of_property_present(dev->of_node, "operating-points-v2"))
		return 0;

	if (dev_pm_opp_get_opp_count(dev) <= 0) {
		if (of_device_is_compatible(dev->of_node, "apple,s5l8965x-gpu")) {
			dev_warn(dev, "GPU performance table empty (m1n1 too old): the J71's rows\n");
			return 0;
		}
		return dev_err_probe(dev, -ENODEV,
				     "GPU performance table empty: m1n1 too old to fill it, GPU not started\n");
	}

	for (level = 1; level < ARRAY_SIZE(s->mhz); level++) {
		struct dev_pm_opp *opp = dev_pm_opp_find_level_exact(dev, level);
		unsigned long hz, uv;

		if (IS_ERR(opp))
			return dev_err_probe(dev, PTR_ERR(opp),
					     "GPU performance table: no state %u\n", level);
		hz = dev_pm_opp_get_freq(opp);
		uv = dev_pm_opp_get_voltage(opp);
		dev_pm_opp_put(opp);
		if (hz < 100 * HZ_PER_MHZ || hz > 600 * HZ_PER_MHZ || hz % HZ_PER_MHZ ||
		    uv < 500000 || uv > 1200000 || uv % 1000)
			return dev_err_probe(dev, -EINVAL,
					     "GPU performance state %u: %lu Hz, %lu uV out of range\n",
					     level, hz, uv);
		s->mhz[level] = hz / HZ_PER_MHZ;
		s->mv[level] = uv / 1000;
	}
	dev_info(dev, "GPU performance rows from this boot's OPP table\n");
	return 0;
}

/*
 * The power manager's and the bridges' registers, and BorderColorTable's
 * contents: 0x800 bytes of the kext's data (0xfffffff0088f1460), shipped
 * beside the firmware. Without them the GPU is not started: the firmware
 * runs only as the bring-up module ran it.
 */
static int t7000_init(struct pvr_apple *apple)
{
	struct device *dev = apple_dev(apple);
	struct pvr_apple_s8003 *s = apple->chip_data;
	const struct firmware *border;
	int err;

	err = t7000_perf_rows(s);
	if (err)
		return err;

	s->segs = t7000_segments;	/* until a variant's image_layout replaces them */
	s->pmgr = t7000_ioremap(dev, "pmgr");
	s->bridges = t7000_ioremap(dev, "bridges");
	if (!s->pmgr || !s->bridges)
		return dev_err_probe(dev, -EINVAL, "no power manager or bridge registers\n");

	if (s->v->soc->bridges_from_dt) {
		struct resource *res = platform_get_resource_byname(to_platform_device(dev),
								    IORESOURCE_MEM, "bridges");
		struct device_node *np = dev->of_node;
		int n = of_property_count_u32_elems(np, "apple,bridge-settings");
		u32 bsize = res ? min_t(resource_size_t, resource_size(res), T7001_BRIDGES_SIZE) : 0;
		unsigned int i;

		if (n <= 0 || n % 2 || n / 2 > T7001_BRIDGE_ROWS_MAX)
			return dev_err_probe(dev, -EINVAL, "bad or missing apple,bridge-settings\n");
		s->nr_bridge_set = n / 2;
		s->bridge_set = devm_kcalloc(dev, s->nr_bridge_set, sizeof(*s->bridge_set), GFP_KERNEL);
		if (!s->bridge_set)
			return -ENOMEM;
		err = of_property_read_u32_array(np, "apple,bridge-settings", &s->bridge_set[0][0], n);
		if (err)
			return dev_err_probe(dev, err, "apple,bridge-settings\n");
		for (i = 0; i < s->nr_bridge_set; i++)
			if (s->bridge_set[i][0] % 4 || bsize < 4 || s->bridge_set[i][0] > bsize - 4)
				return dev_err_probe(dev, -EINVAL, "apple,bridge-settings row %u: offset %#x\n",
						     i, s->bridge_set[i][0]);
	}

	err = request_firmware(&border, s->v->soc->border_fw, dev);
	if (err)
		return dev_err_probe(dev, err, "no %s\n", s->v->soc->border_fw);
	if (border->size != T7000_BORDER_SIZE) {
		dev_err(dev, "%s has %zu bytes, not %u\n", s->v->soc->border_fw, border->size,
			T7000_BORDER_SIZE);
		err = -EINVAL;
	} else {
		s->border = devm_kmemdup(dev, border->data, T7000_BORDER_SIZE, GFP_KERNEL);
		if (!s->border)
			err = -ENOMEM;
	}
	release_firmware(border);
	return err;
}

static const struct pvr_meta_ldr_target s8003_ldr_target = {
	.mem = s8003_ldr_mem,
	.config = s8003_ldr_config,
	.start_threads = s8003_ldr_start_threads,
};

static const struct pvr_meta_ldr_target s8001_ldr_target = {
	.mem = s8001_ldr_mem,
	.config = s8003_ldr_config,
	.start_threads = s8003_ldr_start_threads,
};

/* The A9: its values are the S8003_* constants, its steps the s8003_* functions */
static const struct s8003_variant s8003_variant_a9 = {
	.name = "A9",
	.page_size = SZ_16K,
	.image_size = S8003_IMAGE_SIZE,
	.root_size = S8003_ROOT_SIZE,
	.shared_size = S8003_SHARED_SIZE,
	.root_objects_end = S8003_ROOT_OBJECTS_END,
	.shared_objects_end = S8003_TA_CHANNEL,
	.objects = s8003_objects_a9,
	.nr_objects = ARRAY_SIZE(s8003_objects_a9),
	.ring_ctl_size = S8003_RING_CTL_SIZE,
	.log_lanes = 4,
	.slots = S8003_SLOTS,
	.slot_first = S8003_SLOT_FIRST,
	.vm_slots = 2,
	.channel = { S8003_TA_CHANNEL, S8003_3D_CHANNEL, S8003_CU_CHANNEL },
	.root_channel = { S8003_ROOT_TA_CHANNEL,
			  S8003_ROOT_TA_CHANNEL + S8003_3D_CHANNEL - S8003_TA_CHANNEL,
			  S8003_ROOT_TA_CHANNEL + S8003_CU_CHANNEL - S8003_TA_CHANNEL },
	.touch = true,
	.ldr = &s8003_ldr_target,
	.image_configure = s8003_image_configure,
	.map = s8003_map,
	.unmap = s8003_unmap,
	.init_build = s8003_init_build,
	.init_chip = s8003_init_chip,
	.coremem = S8003_IMAGE_COREMEM,
	.coremem_size = S8003_IMAGE_COREMEM_SIZE,
	.perf_states = ARRAY_SIZE(s8003_mhz) - 1,
	.channels_init = s8003_channels_init,
	.boot = s8003_boot,
	.release = s8003_release,
	.core_off = s8003_core_off,
	.idle = s8003_idle,
	.doorbell = s8003_doorbell,
	.first_command = s8003_first_command,
	.vm_map = s8003_vm_map,
	.vm_put = s8003_vm_put,
	.engine_done = s8003_engine_done,
	.prepare_job = s8003_prepare_job,
	.submit_geom = s8003_submit_geom,
	.submit_frag = s8003_submit_frag,
	.submit_compute = s8003_submit_compute,
	.report_hang = s8003_report_hang,
};

/* The A9X (S8001 / G5G): the A9's layout with 12 clusters, weaved SLC hash and larger seg 0 */
static const struct s8003_variant s8003_variant_a9x = {
	.name = "A9X",
	.page_size = SZ_16K,
	.image_size = S8003_IMAGE_SIZE,
	.root_size = S8003_ROOT_SIZE,
	.shared_size = S8003_SHARED_SIZE,
	.root_objects_end = S8003_ROOT_OBJECTS_END,
	.shared_objects_end = S8003_TA_CHANNEL,
	.objects = s8003_objects_a9,
	.nr_objects = ARRAY_SIZE(s8003_objects_a9),
	.ring_ctl_size = S8003_RING_CTL_SIZE,
	.log_lanes = 4,
	.slots = S8003_SLOTS,
	.slot_first = S8003_SLOT_FIRST,
	.vm_slots = 2,
	.channel = { S8003_TA_CHANNEL, S8003_3D_CHANNEL, S8003_CU_CHANNEL },
	.root_channel = { S8003_ROOT_TA_CHANNEL,
			  S8003_ROOT_TA_CHANNEL + S8003_3D_CHANNEL - S8003_TA_CHANNEL,
			  S8003_ROOT_TA_CHANNEL + S8003_CU_CHANNEL - S8003_TA_CHANNEL },
	.touch = true,
	.slc_weaved = true,
	.g5g = true,
	.ldr = &s8001_ldr_target,
	.image_configure = s8001_image_configure,
	.map = s8003_map,
	.unmap = s8003_unmap,
	.init_build = s8003_init_build,
	.init_chip = s8001_init_chip,
	.coremem = S8001_IMAGE_COREMEM,
	.coremem_size = S8001_IMAGE_COREMEM_SIZE,
	.perf_states = S8001_PERF_STATE_MAX,
	.channels_init = s8003_channels_init,
	.boot = s8003_boot,
	.release = s8003_release,
	.core_off = s8003_core_off,
	.idle = s8003_idle,
	.doorbell = s8003_doorbell,
	.first_command = s8003_first_command,
	.vm_map = s8003_vm_map,
	.vm_put = s8003_vm_put,
	.engine_done = s8003_engine_done,
	.prepare_job = s8003_prepare_job,
	.submit_geom = s8003_submit_geom,
	.submit_frag = s8003_submit_frag,
	.submit_compute = s8003_submit_compute,
	.report_hang = s8003_report_hang,
};

/* The A8: its own sizes and boot; its jobs as the A9's where the firmware takes them the same way */
static const struct s8003_variant s8003_variant_a8 = {
	.name = "A8",
	.soc = &t7000_soc_a8,
	.fws = t7000_fw_layouts,
	.nr_fws = ARRAY_SIZE(t7000_fw_layouts),
	.page_size = SZ_4K,
	.image_size = T7000_IMAGE_SIZE,
	.root_size = T7000_ROOT_SIZE,
	.shared_size = T7000_SHARED_SIZE,
	.root_objects_end = T7000_ROOT_OBJECTS_END,
	.shared_objects_end = T7000_SHARED_OBJECTS_END,
	.objects = s8003_objects_a8,
	.nr_objects = ARRAY_SIZE(s8003_objects_a8),
	.ring_ctl_size = T7000_RING_CTL_SIZE,
	.log_lanes = 4,
	.slots = T7000_SLOTS,
	.slot_first = T7000_SLOT_FIRST,
	.vm_slots = 1,
	.channel = { T7000_TA_CHANNEL, T7000_3D_CHANNEL, T7000_CU_CHANNEL },
	.channels_root = true,
	.ldr_conf_count = S8003_LDR_CONF_MAX,
	.ldr = &t7000_ldr_target,
	.init = t7000_init,
	.image_configure = t7000_image_configure,
	.map = t7000_map,
	.unmap = t7000_unmap,
	.init_build = t7000_init_build,
	.channels_init = t7000_channels_init,
	.boot = t7000_boot,
	.release = t7000_release,
	.core_off = t7000_core_off,
	.idle = t7000_idle,
	.doorbell = t7000_doorbell,
	.no_alive = t7000_no_alive,
	.vm_map = t7000_vm_map,
	.vm_put = t7000_vm_put,
	.vm_unmap = t7000_vm_unmap,
	.engine_done = t7000_engine_done,
	.prepare_job = t7000_prepare_job,
	.submit_geom = t7000_submit_geom,
	.submit_frag = t7000_submit_frag,
	.submit_compute = t7000_submit_compute,
	.report_hang = t7000_report_hang,
	.event_fault = t7000_event_fault,
};

/* The A7: the A8's variant with the A7's SoC differences (struct t7000_soc) */
static const struct s8003_variant s8003_variant_a7 = {
	.name = "A7",
	.soc = &t7000_soc_a7,
	.fws = t7000_fw_layouts,
	.nr_fws = ARRAY_SIZE(t7000_fw_layouts),
	.page_size = SZ_4K,
	.image_size = T7000_IMAGE_SIZE,
	.root_size = T7000_ROOT_SIZE,
	.shared_size = T7000_SHARED_SIZE,
	.root_objects_end = T7000_ROOT_OBJECTS_END,
	.shared_objects_end = T7000_SHARED_OBJECTS_END,
	.objects = s8003_objects_a8,
	.nr_objects = ARRAY_SIZE(s8003_objects_a8),
	.ring_ctl_size = T7000_RING_CTL_SIZE,
	.log_lanes = 4,
	.slots = T7000_SLOTS,
	.slot_first = T7000_SLOT_FIRST,
	.vm_slots = 1,
	.channel = { T7000_TA_CHANNEL, T7000_3D_CHANNEL, T7000_CU_CHANNEL },
	.channels_root = true,
	.ldr_conf_count = S8003_LDR_CONF_MAX,
	.ldr = &t7000_ldr_target,
	.init = t7000_init,
	.image_configure = t7000_image_configure,
	.map = t7000_map,
	.unmap = t7000_unmap,
	.init_build = t7000_init_build,
	.channels_init = t7000_channels_init,
	.boot = t7000_boot,
	.release = t7000_release,
	.core_off = t7000_core_off,
	.idle = t7000_idle,
	.doorbell = t7000_doorbell,
	.first_command = s8003_first_command,	/* the A7 took it on every boot (J71) */
	.no_alive = t7000_no_alive,
	.vm_map = t7000_vm_map,
	.vm_put = t7000_vm_put,
	.vm_unmap = t7000_vm_unmap,
	.engine_done = t7000_engine_done,
	.prepare_job = t7000_prepare_job,
	.submit_geom = t7000_submit_geom,
	.submit_frag = t7000_submit_frag,
	.submit_compute = t7000_submit_compute,
	.report_hang = t7000_report_hang,
	.event_fault = t7000_event_fault,
};

/*
 * A device-control command was not taken (the firmware stopped serving its
 * rings): the DC ring and the slot's tags, the engines'
 * objects (+0x724 the 3D engine busy/idle words, +0x734 busy, +0x77c flag,
 * +0x830 the TA's), CONTROL's counters, then the hang report. Read-only.
 */
static void t7001_dc_report(struct pvr_apple *apple, u32 slot)
{
	struct pvr_apple_s8003 *s = apple->chip_data;
	u8 *dc = s8003_object(s, S8003_DC_CTL), *ring = s8003_object(s, S8003_DC_RING);
	u8 *control = s8003_object(s, S8003_CONTROL);
	u32 producer = ring_read(dc, S8003_RING_PRODUCER);
	u32 prev = (producer + APPLE_RING_ENTRIES - 1) % APPLE_RING_ENTRIES;
	unsigned int e;

	dev_err(apple_dev(apple), "DC: consumer %u producer %u, entry %u %*ph, entry %u %*ph\n",
		ring_read(dc, S8003_RING_CONSUMER), producer, prev, 16, ring + prev * S8003_DC_SIZE,
		(prev + APPLE_RING_ENTRIES - 1) % APPLE_RING_ENTRIES, 16,
		ring + ((prev + APPLE_RING_ENTRIES - 1) % APPLE_RING_ENTRIES) * S8003_DC_SIZE);
	dev_err(apple_dev(apple), "DC: slot %u tag host %#x seen %#x, root %#llx; CONTROL +0x20 %#x +0x1020 %#x +0x1024 %#x\n",
		slot, get32(s8003_object(s, S8003_TAG_HOST) + 4 * slot),
		get32(s8003_object(s, S8003_TAG_SEEN) + 4 * slot),
		le64_to_cpu(*(__le64 *)(s8003_object(s, S8003_MMU_ROOT) + 8 * slot)),
		get32(control + 0x20), get32(control + 0x1020), get32(control + 0x1024));
	for (e = 0; e < 3; e++) {
		u8 *obj = s8003_object(s, S8003_CHANNEL + e);

		dev_err(apple_dev(apple), "DC: object %#x +0x724 %#x +0x728 %#x +0x72c %#x +0x734 %#x +0x75c %#x +0x77c %#x +0x830 %#x\n",
			S8003_CHANNEL + e, get32(obj + 0x724), get32(obj + 0x728), get32(obj + 0x72c),
			get32(obj + 0x734), get32(obj + 0x75c), get32(obj + 0x77c), get32(obj + 0x830));
	}
	{	/* the DM0 gate inputs and the last 3D record's tail */
		u8 *pol = s8003_object(s, S8003_POLICY), *o4b = s8003_object(s, 0x4b);
		u8 *w = s8003_channel(s, APPLE_ENGINE_FRAG) + T7000_RCH_W;

		dev_err(apple_dev(apple), "DC: POLICY +8 %#x +0xc %#x +0x34 %#x; CONTROL +0x1c %#x; obj4b %*ph\n",
			get32(pol + 8), get32(pol + 0xc), get32(pol + 0x34), get32(control + 0x1c),
			40, o4b);
		dev_err(apple_dev(apple), "DC: 3D tail +0x868 %*ph\n", 0x58, w + 0x868);
	}
	t7000_report_hang(apple);
}

/*
 * The A8X: the A8's SoC steps, boot and objects in the kernel VM, the A9's
 * INIT, CONTROL, POLICY and channels, its own PLATFORM (t7001_init_chip()).
 * Its jobs take the A9's record and PM control forms.
 */
static const struct s8003_variant s8003_variant_a8x = {
	.name = "A8X",
	.soc = &t7000_soc_a8x,
	.fws = t7001_fw_layouts,
	.nr_fws = ARRAY_SIZE(t7001_fw_layouts),
	.prepare = t7001_pmgr_prepare,
	.dc_report = t7001_dc_report,
	.jobs = BIT(DRM_PVR_JOB_TYPE_COMPUTE) | BIT(DRM_PVR_JOB_TYPE_GEOMETRY) | BIT(DRM_PVR_JOB_TYPE_FRAGMENT),	/* the A9-form compute, TA and 3D records (the A8's forms would reach a 19H394 firmware) */
	.page_size = SZ_4K,
	.image_layout = t7000_ldr_layout,	/* image size, segments, core memory */
	.root_size = T7000_ROOT_SIZE,
	.shared_size = T7000_SHARED_SIZE,
	.root_objects_end = T7000_ROOT_OBJECTS_END,
	.shared_objects_end = T7000_SHARED_OBJECTS_END,
	.objects = s8003_objects_a8x,
	.nr_objects = ARRAY_SIZE(s8003_objects_a8x),
	.ring_ctl_size = T7001_RING_CTL_SIZE,
	.log_lanes = 1,
	.slots = T7000_SLOTS,
	.slot_first = T7000_SLOT_FIRST,
	.vm_slots = 1,
	.channel = { T7000_TA_CHANNEL, T7000_3D_CHANNEL, T7000_CU_CHANNEL },
	.channels_root = true,
	.ldr_conf_count = S8003_LDR_CONF_MAX,
	.ldr = &t7000_ldr_target,
	.init = t7000_init,
	.image_configure = t7000_image_configure,
	.map = t7000_map,
	.unmap = t7000_unmap,
	.init_build = s8003_init_build,
	.init_chip = t7001_init_chip,
	.perf_states = 4,
	.channels_init = s8003_channels_init,
	.boot = t7000_boot,
	.release = t7000_release,
	.core_off = t7000_core_off,
	.idle = t7000_idle,
	.doorbell = t7000_doorbell,
	.no_alive = t7000_no_alive,
	.vm_map = t7000_vm_map,
	.vm_put = t7000_vm_put,
	.vm_unmap = t7000_vm_unmap,
	.engine_done = t7000_engine_done,
	.prepare_job = t7000_prepare_job,
	.submit_geom = t7001_submit_geom,
	.submit_frag = t7001_submit_frag,
	.submit_compute = t7001_submit_compute,
	.report_hang = t7000_report_hang,
	.event_fault = t7000_event_fault,
};

static const struct s8003_variant *s8003_variant_of(const struct pvr_apple_chip *chip)
{
	if (chip == &pvr_apple_chip_s8001)
		return &s8003_variant_a9x;
	if (chip == &pvr_apple_chip_t7000)
		return &s8003_variant_a8;
	if (chip == &pvr_apple_chip_t7001)
		return &s8003_variant_a8x;
	if (chip == &pvr_apple_chip_s5l8960x)
		return &s8003_variant_a7;
	return &s8003_variant_a9;
}

#define PVR_APPLE_CHIP_S8003_COMMON \
	.geom_stream = &pvr_apple_g5p_cmd_geom_stream, \
	.frag_stream = &pvr_apple_g5p_cmd_frag_stream, \
	.geom_ext_type = PVR_STREAM_EXTHDR_TYPE_GEOM_G5P, \
	.geom_ext_mask = PVR_STREAM_EXTHDR_GEOM_G5P_REGS, \
	.frag_ext_type = PVR_STREAM_EXTHDR_TYPE_FRAG_G5P, \
	.frag_ext_mask = PVR_STREAM_EXTHDR_FRAG_G5P_REGS, \
	.compute_stream = &pvr_apple_g5p_cmd_compute_stream, \
	.scenes = 2, \
	.fw_render_deps = true, \
	.own_pm_pages = true, \
	.gate_off_ms = 10, \
	/* As often as s8003_touch() runs: the firmware needs those reads to go on */ \
	.irq_poll_us = 1000, \
	.init = pvr_apple_s8003_init, \
	.boot = pvr_apple_s8003_boot, \
	.start = pvr_apple_s8003_start, \
	.stop = pvr_apple_s8003_stop, \
	.idle = pvr_apple_s8003_idle, \
	.fini = pvr_apple_s8003_fini, \
	.restore_image = pvr_apple_s8003_restore_image, \
	.report_hang = pvr_apple_s8003_report_hang, \
	.prepare_job = pvr_apple_s8003_prepare_job, \
	.submit = pvr_apple_s8003_submit, \
	.engine_done = pvr_apple_s8003_engine_done, \
	.max_power_state = pvr_apple_s8003_max_power_state, \
	.events = pvr_apple_s8003_events, \
	.vm_init = pvr_apple_s8003_vm_init, \
	.vm_fini = pvr_apple_s8003_vm_fini, \
	.vm_scenes = pvr_apple_s8003_vm_scenes, \
	.vm_evictable = pvr_apple_s8003_vm_evictable, \
	.debugfs_show = s8003_debugfs_show, \
	.debugfs_reset = s8003_debugfs_reset, \
	.job_retired = s8003_job_retired, \
	.mmu_flush = pvr_apple_s8003_mmu_flush, \
	.irq_ack = pvr_apple_s8003_irq_ack

const struct pvr_apple_chip pvr_apple_chip_s8003 = {
	.fw_name = "apple/gfx-s8003.bin",
	.perf_state_max = S8003_PERF_STATE_MAX,
	PVR_APPLE_CHIP_S8003_COMMON,
};

const struct pvr_apple_chip pvr_apple_chip_s8001 = {
	.fw_name = "apple/gfx-s8001.bin",
	.perf_state_max = S8001_PERF_STATE_MAX,
	PVR_APPLE_CHIP_S8003_COMMON,
};

/*
 * The A8's heaps, as its firmware lays out a VM (heap setup 0x847efb8; the
 * bases PLATFORM tells the firmware): the general heap at 0x1_00000000, the
 * PDS heap at the PDS and USC execution base 0x3_00000000, USC code behind
 * it at 0x3_80000000, then region headers, visibility test and transfer
 * fragments. The general heap ends at 0x1_f0000000: the 256 MiB behind it
 * hold the driver's PM tables in every VM (T7000_PM_*_VA). The hardware
 * objects' 4 MiB at 0x8_00000000, reserved in every GART by Apple's kext,
 * are outside every heap, so userspace cannot map there.
 */
static const struct drm_pvr_heap t7000_heaps[] = {
	[DRM_PVR_HEAP_GENERAL] = {
		.base = 0x100000000ull,
		.size = 0xf0000000ull,
		.page_size_log2 = PVR_DEVICE_PAGE_SHIFT,
	},
	[DRM_PVR_HEAP_PDS_CODE_DATA] = {
		.base = 0x300000000ull,
		.size = 0x10000000ull,
		.page_size_log2 = PVR_DEVICE_PAGE_SHIFT,
	},
	[DRM_PVR_HEAP_USC_CODE] = {
		.base = 0x380000000ull,
		.size = 0x10000000ull,
		.page_size_log2 = PVR_DEVICE_PAGE_SHIFT,
	},
	[DRM_PVR_HEAP_RGNHDR] = {
		.base = 0x500000000ull,
		.size = 0x10000000ull,
		.page_size_log2 = PVR_DEVICE_PAGE_SHIFT,
	},
	[DRM_PVR_HEAP_VIS_TEST] = {
		.base = 0x580000000ull,
		.size = 0x10000000ull,
		.page_size_log2 = PVR_DEVICE_PAGE_SHIFT,
	},
	[DRM_PVR_HEAP_TRANSFER_FRAG] = {
		.base = 0x600000000ull,
		.size = 0x10000000ull,
		.page_size_log2 = PVR_DEVICE_PAGE_SHIFT,
	},
};

/*
 * The A8 (T7000). Its firmware is booted and runs as the A9's is, with the
 * variant above. It starts in power state 1, Apple's start state and the
 * only one whose PLL lock is proven on Linux; the firmware is told all three
 * of its states, and the host pins it there (PLATFORM, CONTROL). Jobs take
 * the A9's command streams: the A8's records hold the same registers.
 */
#define T7000_CHIP_COMMON \
	.perf_state_max = 1, \
	.geom_stream = &pvr_apple_g5p_cmd_geom_stream, \
	.frag_stream = &pvr_apple_g5p_cmd_frag_stream, \
	.geom_ext_type = PVR_STREAM_EXTHDR_TYPE_GEOM_G5P, \
	.geom_ext_mask = PVR_STREAM_EXTHDR_GEOM_G5P_REGS, \
	.frag_ext_type = PVR_STREAM_EXTHDR_TYPE_FRAG_G5P, \
	.frag_ext_mask = PVR_STREAM_EXTHDR_FRAG_G5P_REGS, \
	.compute_stream = &pvr_apple_g5p_cmd_compute_stream, \
	.own_pm_pages = true, \
	/* Keep the core awake across consecutive 60 Hz (16.7 ms) frames. */ \
	.gate_off_ms = 40, \
	/* \
	 * A firmware boot takes ~500 ms on the A8: stay on across reading \
	 * pauses rather than stall the next touch. \
	 */ \
	.autosuspend_ms = 10000, \
	.wait_deadline = true, \
	.fault_skips_done = true, \
	.irq_thread = true, \
	/* \
	 * Between the firmware's interrupts the completion check runs every \
	 * 250 us while jobs are pending: the A9's 1 ms was a sixth of an A8 \
	 * compute job's wall clock. Memory only: the stamps and the rings. \
	 */ \
	.irq_poll_us = 250, \
	.heaps = t7000_heaps, \
	.read_gpu_id = pvr_apple_t7000_read_gpu_id, \
	.report_fault = t7000_report_fault, \
	.debugfs_show = t7000_debugfs_show, \
	.debugfs_reset = t7000_debugfs_reset, \
	.job_retired = t7000_job_retired, \
	.poll_us = t7000_poll_us, \
	.recheck_us = t7000_recheck_us, \
	.irq_checked = t7000_irq_checked, \
	.joint = t7000_joint, \
	.init = pvr_apple_s8003_init, \
	.boot = pvr_apple_s8003_boot, \
	.start = pvr_apple_s8003_start, \
	.stop = pvr_apple_s8003_stop, \
	.idle = pvr_apple_s8003_idle, \
	.fini = pvr_apple_s8003_fini, \
	.restore_image = pvr_apple_s8003_restore_image, \
	.report_hang = pvr_apple_s8003_report_hang, \
	.prepare_job = pvr_apple_s8003_prepare_job, \
	.submit = pvr_apple_s8003_submit, \
	.engine_done = pvr_apple_s8003_engine_done, \
	.events = pvr_apple_s8003_events, \
	.vm_init = pvr_apple_s8003_vm_init, \
	.vm_fini = pvr_apple_s8003_vm_fini, \
	.mmu_flush = pvr_apple_s8003_mmu_flush, \
	.irq_ack = pvr_apple_s8003_irq_ack,

const struct pvr_apple_chip pvr_apple_chip_t7000 = {
	.fw_name = "apple/gfx-t7000.bin",
	T7000_CHIP_COMMON
	.vm_evictable = t7000_vm_evictable,
};

/* The A8X: the A8's chip with its own firmware file (variant: s8003_variant_a8x) */
const struct pvr_apple_chip pvr_apple_chip_t7001 = {
	.fw_name = "apple/gfx-t7001.bin",
	T7000_CHIP_COMMON
	.vm_evictable = t7000_vm_evictable,
};

/*
 * The A7 (S5L8960X): the A8's chip with the A7's firmware. Its firmware
 * runs the A8's host interface; jobs are wired as the A8's but untested on
 * the A7 (the A7's shader encodings are not the A8's).
 */
const struct pvr_apple_chip pvr_apple_chip_s5l8960x = {
	.fw_name = "apple/gfx-s5l8960x.bin",
	.perf_state_max = 1,
	/*
	 * No devfreq: on the J85 (iPad mini 2) its state changes time out
	 * ("Fender power state 3 not reached", "dvfs failed (-110)", 33 in
	 * 18 minutes of desktop use, one GPU hang), while fixed states ran
	 * without one: state 1, and state 3 for 10 hours of desktop load.
	 */
	.fixed_perf_state = true,
	/*
	 * t7000_perf_range() sets equal A7 firmware floor and ceiling
	 * values for states 1 through 3. The A7 starts in state 3.
	 */
	.fixed_perf_state_limit = 3,
	.geom_stream = &pvr_apple_g5p_cmd_geom_stream,
	.frag_stream = &pvr_apple_g5p_cmd_frag_stream,
	.geom_ext_type = PVR_STREAM_EXTHDR_TYPE_GEOM_G5P,
	.geom_ext_mask = PVR_STREAM_EXTHDR_GEOM_G5P_REGS,
	.frag_ext_type = PVR_STREAM_EXTHDR_TYPE_FRAG_G5P,
	.frag_ext_mask = PVR_STREAM_EXTHDR_FRAG_G5P_REGS,
	.compute_stream = &pvr_apple_g5p_cmd_compute_stream,
	.own_pm_pages = true,
	.gate_off_ms = 10,
	.autosuspend_ms = 10000,
	.wait_deadline = true,
	.fault_skips_done = true,
	.irq_thread = true,
	/*
	 * Between the firmware's interrupts the completion check runs every
	 * 250 us while jobs are pending: the A9's 1 ms was a sixth of an A8
	 * compute job's wall clock. Memory only: the stamps and the rings.
	 */
	.irq_poll_us = 250,
	.heaps = t7000_heaps,
	.read_gpu_id = pvr_apple_t7000_read_gpu_id,
	.report_fault = t7000_report_fault,
	.debugfs_show = t7000_debugfs_show,
	.debugfs_reset = t7000_debugfs_reset,
	.job_retired = t7000_job_retired,
	.poll_us = t7000_poll_us,
	.recheck_us = t7000_recheck_us,
	.irq_checked = t7000_irq_checked,
	.joint = t7000_joint,
	.init = pvr_apple_s8003_init,
	.boot = pvr_apple_s8003_boot,
	.start = pvr_apple_s8003_start,
	.stop = pvr_apple_s8003_stop,
	.idle = pvr_apple_s8003_idle,
	.fini = pvr_apple_s8003_fini,
	.restore_image = pvr_apple_s8003_restore_image,
	.report_hang = pvr_apple_s8003_report_hang,
	.prepare_job = pvr_apple_s8003_prepare_job,
	.submit = pvr_apple_s8003_submit,
	.engine_done = pvr_apple_s8003_engine_done,
	.events = pvr_apple_s8003_events,
	.vm_init = pvr_apple_s8003_vm_init,
	.vm_fini = pvr_apple_s8003_vm_fini,
	.vm_evictable = t7000_vm_evictable,
	.mmu_flush = pvr_apple_s8003_mmu_flush,
	.irq_ack = pvr_apple_s8003_irq_ack,
};
