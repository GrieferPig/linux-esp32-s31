// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple S5L8940X (A5) PowerVR SGX543MP2 -- the hardware side: power-on,
 * register access, the GPU's MMU, the microkernel, its queues, the 2D
 * engine and the debugfs tools.  The render node (apple_sgx_drm.c) sits on
 * top of it.
 *
 * At probe this switches the SGX on, runs the initialisation iOS runs,
 * checks that the master and every core answer, registers the render node,
 * and starts the microkernel (autoboot): page tables and buffers, iOS's
 * microkernel loaded the way iOS does it, kicked, and waited for.  From then
 * on it takes commands through the kernel CCB, the DDK's command queue:
 * power and perf counters (debugfs apple-sgx/cmd), transfers -- the 2D
 * engine, which can also draw fbcon's fills and copies -- and renders, the
 * TA and 3D pass, from debugfs ("rkick") or from the render node.
 *
 * Power is two PMGR power states, GFX_SYS (0x3f101024) then GFX
 * (0x3f101028), taken as clocks from the gate driver in the order the DT
 * lists them.  Nothing else: the GFX clocks already run off PLL@0x18 (the
 * core at 256.5 MHz, measured: SGX_CLOCK_KHZ), and HPERF-NRT is not needed.
 *
 * The register window is six 16 KiB banks (the DDK's sgx_mkif_km.h, and iOS
 * addresses the cores the same way):
 *
 *   bank 0       broadcast.  Written to reach every core at once; it has no
 *                read path, and a read HANGS THE BUS.
 *   bank 1       the master.
 *   bank 2 + n   core n.  Reads hang until MASTER_CLKGATECTL gives the core
 *                a clock.
 *
 * Every access goes through sgx_read()/sgx_write(), which refuse bank 0
 * reads and any core bank this SGX does not have, so neither mistake can be
 * made by accident.  Each freeze during bring-up was one or the other.
 *
 * Everything here is iOS 8.4.1's IMGSGX543.kext, class SGXDriver543:
 * initSGX (kernelcache 0x80bf3918) with its clock helpers (0x80bf3700,
 * 0x80bf3754), the microkernel loader and setup (0x80bf9754, 0x80bfa080) and
 * the state it fills in (0x80bfa884).  Buffers are named after the offset in
 * SGXDriver543 that iOS keeps them at, so each line can be checked against
 * the disassembly.  Register names come from TI's MIT/GPLv2 DDK (sgxmpdefs.h,
 * sgx544defs.h, sgxmmu.h) and, where the DDK has none, from iOS's register
 * dump (0x80bf9230).  docs/research/p105-gpu.md is the notebook,
 * docs/research/p105-mesa.md the plan this is a part of.
 *
 * The microkernel is Apple's and Imagination's.  It is not in this tree: the
 * build takes it out of the user's own IPSW (scripts/extract-sgx-firmware.py)
 * into /lib/firmware/apple/sgx543.fw, and the offsets below are for that
 * exact 12H321 build, which the script checks by hash.
 *
 * The A6 (S5L8950X, an SGX543MP3) has the same register banks and the
 * same initialisation, but its kext is another build (SGXDriver543RC2) with
 * a microkernel of its own, apple/sgx543-s5l8950x.fw: what differs between
 * the two builds is in struct sgx_variant.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/console.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fb.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/vt_kern.h>
#include <linux/workqueue.h>

#include "apple_sgx.h"

/* Per-core registers, at SGX_CORE(n) or, for writes, SGX_BCAST. */
#define SGX_CLKGATECTL			0x000
#define SGX_CLKGATECTL2			0x004
#define SGX_CLKGATESTATUS		0x008
#define SGX_POWER			0x01c
#define SGX_CORE_ID			0x020
#define SGX_CORE_REVISION		0x024
#define SGX_SOFT_RESET			0x080
#define SGX_EVENT_HOST_ENABLE2		0x110
#define SGX_EVENT_HOST_CLEAR2		0x114
#define SGX_EVENT_STATUS2		0x118
#define SGX_EVENT_STATUS		0x12c
#define SGX_EVENT_HOST_ENABLE		0x130
#define SGX_EVENT_HOST_CLEAR		0x134
#define SGX_REG_13C			0x13c
#define SGX_REG_140			0x140
#define SGX_REG_310			0x310	/* iOS writes 1; not in the DDK */
#define SGX_USE_CODE_BASE(i)		(0xa0c + 4 * (i))
#define SGX_EVENT_PDS_EXEC		0xa68	/* names guessed: exec, data, info */
#define SGX_EVENT_PDS_DATA		0xa6c
#define SGX_EVENT_PDS_INFO		0xa70
#define SGX_EVENT_KICKER		0xac4
#define SGX_EVENT_KICK			0xac8
#define SGX_EVENT_TIMER			0xacc
#define SGX_BOOT_ENTRY			0xba0	/* entry into the boot program / 8 */
#define SGX_BIF_CTRL			0xc00
#define SGX_BIF_INT_STAT		0xc04
#define SGX_BIF_FAULT			0xc08
#define SGX_BIF_TILE1			0xc10
#define SGX_BIF_TILE2			0xc14
#define SGX_BIF_CTRL_INVAL		0xc34
#define SGX_BIF_DIR_LIST_BASE(i)	((i) ? 0xc34 + 4 * (i) : 0xc84)
#define SGX_BIF_BANK_SET		0xc74
#define SGX_BIF_BANK0			0xc78
#define SGX_BIF_BANK1			0xc7c
#define SGX_BIF_MEM_REQ_STAT		0xca8
#define SGX_BIF_MMU_CTRL		0xcd0

/* Master registers, offsets into the whole window. */
#define SGX_MASTER_CORE			0x4000	/* enabled cores - 1 */
#define SGX_MASTER_CLKGATECTL		0x4004	/* 2 bits per core */
#define SGX_MASTER_CLKGATESTATUS	0x4008
#define SGX_MASTER_CORE_ID		0x4010
#define SGX_MASTER_CORE_REVISION	0x4014
#define SGX_MASTER_CLKGATECTL2		0x4020
#define SGX_MASTER_CLKGATESTATUS2	0x4024
#define SGX_MASTER_SOFT_RESET		0x4080
#define SGX_MASTER_EVENT_STATUS2	0x4118
#define SGX_MASTER_EVENT_STATUS		0x412c
#define SGX_MASTER_EVENT_HOST_CLEAR	0x4134	/* (as the cores' banks have it) */
#define SGX_EVENT_SW_EVENT		0x4000	/* the microkernel's signal to the host */
#define SGX_MASTER_REG_4144		0x4144
#define SGX_MASTER_REG_414C		0x414c
#define SGX_MASTER_REG_4808		0x4808
#define SGX_MASTER_REG_4A58		0x4a58
#define SGX_MASTER_BIF_CTRL		0x4c00
#define SGX_MASTER_BIF_INT_STAT		0x4c04
#define SGX_MASTER_BIF_FAULT		0x4c08
#define SGX_MASTER_BIF_MEM_REQ_STAT	0x4ca8
#define SGX_MASTER_BIF_MMU_CTRL		0x4cd0
#define SGX_MASTER_SLC_CTRL		0x4d00
#define SGX_MASTER_SLC_CTRL_BYPASS	0x4d04

#define SGX_CORE_ID_ID(v)		((v) >> 16)
#define SGX_CORE_ID_CORES(v)		(((v) >> 8) & 0xf)
#define SGX_ID_543			0x0119

/* MASTER_SOFT_RESET: IPF, DPM, VDM, SLC, PTLA (0x4f0), BIF (0x100), and one
 * bit per core. */
#define SGX_MASTER_RESET_ALL		0x5f0

/* iOS's values.  The bypass word is BYP_CC (0x4000000) plus, on parts with
 * erratum 31195, the USE0-3 and TA requestors (0x1e40) -- the DDK's
 * FIX_HW_BRN_31195. */
#define SGX_SLC_CTRL_VAL		0x0044c000
#define SGX_SLC_BYPASS_VAL		0x04000000
#define SGX_SLC_BYPASS_BRN_31195	0x00001e40

/* ---- the GPU's MMU (sgxmmu.h; iOS's PTE writer is 0x80bf4dc4) ---------- */

/* The page flags iOS gives each buffer.  Its allocator (0x80bf9658) takes
 * explicit flags, or else by heap: heap 1 -> cache-consistent and
 * EDM-protected, heap 0 -> read-only; the PTE writer (0x80bf4dc4) turns them
 * into these bits.  CACHECONSISTENT is not optional: without it the
 * microkernel keeps the kernel CCB's write offset in its data cache from
 * the first read on and never sees a command. */
#define PTE_RO				SGX_PTE_READONLY
#define PTE_SHARED			(SGX_PTE_CACHECONSISTENT | SGX_PTE_EDMPROTECT)
#define PTE_CC				SGX_PTE_CACHECONSISTENT

/* ---- the firmware file (scripts/extract-sgx-firmware.py) --------------- */

struct sgx_fw_header {
	char magic[8];			/* "SGX543FW" */
	__le32 version;			/* 1 */
	__le32 data_off, data_size;
	__le32 const_off, const_size;
	__le32 data_va, const_va;
	char build[16];			/* "12H321" */
};

/* In the A5's __data, after the boot program: its tables. */
#define UK_TAB_BASE			0x15d90

/* The code buffer: the boot program at 0, the microkernel at 0x1000 (iOS's
 * this+0x6d0), and core 0's entry into the boot program (0x80bfa068). */
#define UK_START			0x1000
#define UK_ENTRY_CORE0			0x40

/* ---- commands: the DDK's kernel CCB (sgx_mkif_km.h), as iOS uses it ---- */

/* The 0x750 buffer is the kernel CCB, 256 SGXMKIF_COMMANDs; the 0x758
 * buffer is PVRSRV_SGX_CCB_CTL, the write offset and the read offset the
 * microkernel advances as it takes each command.  iOS's
 * SGXScheduleCCBCommand (0x80bfb104) fills the slot at the write offset,
 * bumps the offset and the kicker count, and kicks core 0. */
#define SGX_CCB_SIZE			256

struct sgx_ccb_cmd {
	u32 service;		/* the handler: USE code address / 8 */
	u32 cache_control;	/* SGXMKIF_CC_INVAL_* */
	u32 data[6];
};

/* The handlers iOS hands the microkernel (this+0x72c..0x73c, computed at
 * 0x80bfa448), as offsets into the microkernel (struct sgx_variant).
 * Which is which follows from where iOS sends them: TA and TRANSFER from
 * the submit of the render and the transfer queue (slot 38 of the vtables
 * at 0x80c02798 and 0x80c02898), POWER from deinitSGX (0x80bf4048) exactly
 * as the DDK's SGXPrePowerState does it, HWPERF with the perf-counter
 * selectors it copies into the host control block (0x80bfb1f0), and 0x738
 * for each context after a hardware recovery (0x80bf3f42), with cache
 * control 6. */
enum sgx_cmd_type {
	SGX_CMD_TA,
	SGX_CMD_POWER,
	SGX_CMD_TRANSFER,
	SGX_CMD_RECOVER,
	SGX_CMD_HWPERF,
	SGX_CMD_NUM
};

static const char *const uk_handler_names[SGX_CMD_NUM] = {
	[SGX_CMD_TA]		= "TA",
	[SGX_CMD_POWER]		= "POWER",
	[SGX_CMD_TRANSFER]	= "TRANSFER",
	[SGX_CMD_RECOVER]	= "RECOVER",
	[SGX_CMD_HWPERF]	= "HWPERF",
};

/* The small PDS programs the loader copies out of __const. */
enum { T_6D8, T_6E0, T_6E8, T_6F0, T_6F8, T_704, T_NUM };

/*
 * What one kext build has where.  Every number here is an offset into one
 * exact build -- into __data, __const, the microkernel or its boot program
 * -- so each is checked against that build's disassembly, not derived.
 *
 * The A5's (S5L8940X/8942X, class SGXDriver543, the P105's and the K93's
 * 12H321 kernelcache) is the one the comments in this file quote addresses
 * from.  The A6's (S5L8950X, class SGXDriver543RC2, the N42's 12H321
 * kernelcache) is another build of the microkernel: its code is 0xdf0
 * bytes shorter, its templates smaller, and the A5's tables and four
 * extra buffers are gone -- its loader (0x80ad5fb8) and setup (0x80ad66a0)
 * allocate none of them, and initSGX (0x80ad0048) leaves USE_CODE_BASE_1
 * alone.  Its initSGX writes the same registers in the same order but
 * for BIF_MMU_CTRL (3 where the A5 has 2) and the SLC bypass (no erratum
 * 31195 bits).  The iOS addresses each value comes from are with it.
 */
struct sgx_variant {
	const char *fw_name;
	const char *kext;		/* for messages */
	u32 data_size, const_size;	/* kext __DATA,__data and __TEXT,__const */
	u32 code_off, code_size;	/* the microkernel, in __data */
	u32 code2_off, code2_size;	/* more USSE code, a buffer of its own */
	u32 boot_off, boot_size;	/* the boot program, in __data */
	u32 entry_others;		/* the other cores' entry into the boot program */
	u32 boot_core0, boot_core0_to;	/* the boot program's word that sends core 0
					 * on, and where in the microkernel */
	u32 handlers[SGX_CMD_NUM];
	struct { u16 off, size; } tmpl[T_NUM];	/* in __const */
	u32 pds_6e8;			/* the 6e8 program's USE code */
	u32 pds_6f0[5];			/* the 6f0 program's, words 2, 3, 6, 7, 10 */
	u32 pds_6f8[4];			/* the 6f8 program's, words 4, 8, 12, 16 */
	u32 limm_6f0;			/* the LIMM with the 6f0 program's address */
	u32 limm_n, limm_n_val;		/* a LIMM with a small constant */
	u32 limm_pair[2];		/* LIMMs with 0x02800900, each followed at
					 * +0x18 by one with the 6f8 program's
					 * address >> 4 */
	u32 bif_mmu_ctrl;		/* (MASTER_)BIF_MMU_CTRL; 0: not written */
	bool tables;			/* the A5's tables and buffers 794-7a0 */
	u32 clock_khz;			/* the core's, measured (apple_sgx.h) */
	u32 details_entry;		/* the render details' entry 0; entry 1 is
					 * 0x84 bytes on */
	bool irq_completion;		/* its SW_EVENT marks renders done: take
					 * the interrupt by default and check
					 * renders from it */

	/* initSGX's values, where the GPUs differ */
	const char *gpu;		/* for messages */
	u16 core_id;			/* MASTER_CORE_ID[31:16]; 0: not known */
	bool cores_less_one;		/* MASTER_CORE_ID[11:8] is the count - 1 */
	bool master_core_both;		/* MASTER_CORE: count - 1 in bits 3:0 and 7:4 */
	bool clocks_per_core;		/* module clocks into each core's bank, not bank 0 */
	u32 core_reset;			/* the cores' SOFT_RESET under the master's, on
					 * a second initialisation (0: none) */
	u32 slc_ctrl;
	u32 reg_804, reg_a74;
	bool reg_ab8;			/* 0xab8 written 0 */
	/* No microkernel, nothing iOS's: the GPU is identified at probe and
	 * initialised only when asked (a6x_init, debugfs a6x) */
	bool bringup;
};

/* SGXDriver543: loader 0x80bf9754, setup 0x80bfa080, fill 0x80bfa884. */
static const struct sgx_variant sgx_a5 = {
	.fw_name	= "apple/sgx543.fw",
	.kext		= "SGXDriver543 (S5L8940X) 12H321",
	.data_size	= 0x16094,
	.const_size	= 0x730,
	.code_off	= 0x60,
	.code_size	= 0x11f88,
	.code2_off	= 0x11fe8,
	.code2_size	= 0x3b58,
	.boot_off	= 0x15b40,
	.boot_size	= 0x248,
	.entry_others	= 0x240,	/* 0x80bfa06c */
	.boot_core0	= 0x70,
	.boot_core0_to	= 0x9d40,
	.handlers	= { 0x1fa8, 0x1bf0, 0x1e80, 0x21d0, 0x21d8 },
	.tmpl		= { { 0x084, 0x18 }, { 0x09c, 0x38 }, { 0x0d4, 0x18 },
			    { 0x0ec, 0x350 }, { 0x43c, 0x9c }, { 0x4d8, 0x258 } },
	.pds_6e8	= 0xc0,
	.pds_6f0	= { 0x10d20, 0xd0d0, 0x4340, 0xac50, 0x1470 },
	.pds_6f8	= { 0xd3f0, 0x4510, 0x11190, 0xad20 },
	.limm_6f0	= 0xe0,
	.limm_n		= 0xf0,
	.limm_n_val	= 7,
	.limm_pair	= { 0x7f98, 0x86c8 },
	.bif_mmu_ctrl	= 2,
	.tables		= true,
	.clock_khz	= 256500,
	.details_entry	= 0x20,		/* 0x80bf74f4; the TA command's +0x58 */
	.gpu		= "SGX543",
	.core_id	= SGX_ID_543,
	.slc_ctrl	= SGX_SLC_CTRL_VAL,
	.reg_804	= 0x5e0,
	.reg_a74	= 0x0da08200,
};

/* SGXDriver543RC2: initSGX 0x80ad0048 (clock helpers 0x80acfdd4 and
 * 0x80acfe2c, the same as the A5's), loader 0x80ad5fb8, setup 0x80ad66a0
 * (handlers from the table at 0x80ad6bd0), fill 0x80ad6cb0, entries
 * 0x80ad6688 / 0x80ad668c. */
static const struct sgx_variant sgx_a6 = {
	.fw_name	= "apple/sgx543-s5l8950x.fw",
	.kext		= "SGXDriver543RC2 (S5L8950X) 12H321",
	.data_size	= 0x14eb4,
	.const_size	= 0x300,
	.code_off	= 0x60,
	.code_size	= 0x11198,
	.code2_off	= 0x111f8,
	.code2_size	= 0x3a88,
	.boot_off	= 0x14c80,
	.boot_size	= 0x188,
	.entry_others	= 0x180,
	.boot_core0	= 0x60,
	.boot_core0_to	= 0x9690,
	.handlers	= { 0x19e8, 0x1630, 0x18c0, 0x1c10, 0x1c18 },
	.tmpl		= { { 0x084, 0x18 }, { 0x09c, 0x38 }, { 0x0d4, 0x18 },
			    { 0x0ec, 0x134 }, { 0x220, 0x9c }, { 0x2bc, 0x44 } },
	.pds_6e8	= 0xa0,
	.pds_6f0	= { 0x10080, 0xc5f0, 0x3d80, 0xa5a0, 0xf00 },
	.pds_6f8	= { 0xc910, 0x3f50, 0x103d0, 0xa670 },
	.limm_6f0	= 0xc0,
	.limm_n		= 0xd0,
	.limm_n_val	= 6,
	.limm_pair	= { 0x7998, 0x80c8 },
	.bif_mmu_ctrl	= 3,
	.tables		= false,
	.irq_completion	= true,
	/* Told 256500, the timer ticked 6461 times in 5.02 s (flight
	 * sgx2d0, 2026-11-29): 1287 a second x 256500 clocks = 330.1 MHz. */
	.clock_khz	= 330000,
	/* the details' header is 8 bytes shorter: the A6's microkernel reads
	 * it at 0x14 and 0x18 where the A5's reads 0x1c and 0x20 (A5 uk
	 * 0x32d8, A6 0x2d18), the 3D block builder (0x80ad2798) puts
	 * details + 0x18 in the TA command, and the RT init leaves entry 1's
	 * constants at +0x9c + 8 */
	.details_entry	= 0x18,
	.gpu		= "SGX543",
	.core_id	= SGX_ID_543,
	.slc_ctrl	= SGX_SLC_CTRL_VAL,
	.reg_804	= 0x5e0,
	.reg_a74	= 0x0da08200,
};

/*
 * The A6X (S5L8955X): an SGX554MP4, run by iOS 10.2.1's SGXDriver554 on the
 * iPad 4 (P103).  Its initSGX (0x80e5503c, mode 1 at the first start from
 * 0x80e55012, 2 or 3 on the way back from a power state from 0x80e55ec4)
 * writes what the A5's does, in the same order, but for:
 *
 *  - the core count: MASTER_CORE_ID[11:8] + 1 (0x80e52c84), and three
 *    "other" cores' boot entries written in a fixed loop (0x80e5535e):
 *    four cores, the field reading 3;
 *  - MASTER_CORE: count - 1 in both nibbles (0x80e551c2);
 *  - the module clocks (0x80e54e28): the A5's values, into each core's
 *    bank rather than through bank 0;
 *  - on modes 2 and 3 only, the cores' SOFT_RESET 0xfefff through bank 0
 *    while the master's is held, cleared after it (0x80e55214);
 *  - SLC_CTRL 0x0044ce00 (literal at 0x80e553c8), bypass 0x04000000;
 *  - 0x804 = 0xc00, 0xa74 = 0x11a08200 (0x80e55684), and 0xab8 = 0;
 *  - no BIF_MMU_CTRL, in the master's bank or the cores'.
 *
 * Its CORE_ID is not known, and there is no microkernel for it here: this
 * variant names what initSGX writes, and the driver goes no further than
 * initialising the GPU and reading every core back when asked.
 */
static const struct sgx_variant sgx_a6x = {
	.kext		= "SGXDriver554 (S5L8955X), iOS 10.2.1",
	.bif_mmu_ctrl	= 0,
	.gpu		= "SGX554",
	.cores_less_one	= true,
	.master_core_both = true,
	.clocks_per_core = true,
	.core_reset	= 0x000fefff,
	.slc_ctrl	= 0x0044ce00,
	.reg_804	= 0xc00,
	.reg_a74	= 0x11a08200,
	.reg_ab8	= true,
	.bringup	= true,
};

/* POWER's Data[1], and what the microkernel sets in the power status when
 * it is done. */
#define SGX_POWERCMD_POWEROFF		1
#define SGX_POWERCMD_IDLE		2
#define SGX_POWERCMD_RESUME		3
#define SGX_POWMAN_IDLE_COMPLETE	BIT(2)
#define SGX_POWMAN_POWEROFF_COMPLETE	BIT(3)
#define SGX_POWMAN_NO_WORK		BIT(5)

/* The host control block (0x748 buffer) is the DDK's SGXMKIF_HOST_CTL as
 * built with SUPPORT_HW_RECOVERY, without FIX_HW_BRN_28889: iOS reads and
 * writes these words at exactly these offsets.  Word indices. */
#define HOST_INIT_STATUS		0	/* bit 0: the microkernel is up */
#define HOST_POWER_STATUS		1	/* SGX_POWMAN_* */
#define HOST_CLEANUP_STATUS		2
#define HOST_UK_LOCKUPS			3
#define HOST_HWR_SAMPLE_RATE		5
#define HOST_UK_TIMER_CLOCK		6
#define HOST_APM_SAMPLE_RATE		7
#define HOST_INTERRUPT_FLAGS		8
#define HOST_INTERRUPT_CLEAR		9
#define HOST_TIME_WRAPS			12
#define HOST_HOST_CLOCK			13
#define HOST_ASSERT_FAIL		14

enum { SRC_ZERO, SRC_DATA, SRC_CONST };

static const struct sgx_buf_desc {
	const char *name;
	u32 size, align;
	u8 src;
	u8 pte;			/* PTE_RO, PTE_SHARED or 0 */
	u32 off;		/* into __data or __const */
} sgx_buf_descs[B_NUM] = {
	/* 0x80bf9754, the loader; sizes and offsets of the code and the
	 * templates are the variant's (sgx_buf_desc()) */
	[B_CODE]	= { "code 6d4",	0,	0x1000, SRC_ZERO, PTE_RO },
	[B_PDS_6D8]	= { "pds 6d8",	0,	0x1000, SRC_CONST, PTE_SHARED },
	[B_PDS_6E0]	= { "pds 6e0",	0,	0x1000, SRC_CONST, PTE_SHARED },
	[B_PDS_6E8]	= { "pds 6e8",	0,	0x1000, SRC_CONST, PTE_SHARED },
	[B_PDS_6F0]	= { "pds 6f0",	0,	0x1000, SRC_CONST, PTE_SHARED },
	[B_PDS_6F8]	= { "pds 6f8",	0,	0x1000, SRC_CONST, PTE_SHARED },
	[B_CODE2]	= { "code 700",	0,	0x1000, SRC_DATA, PTE_RO },
	[B_PDS_704]	= { "pds 704",	0,	0x1000, SRC_CONST, PTE_SHARED },
	/* the A5's only, from here to 7a0 */
	[B_TAB_784]	= { "tab 784",	0xf0,	0x1000, SRC_DATA, PTE_RO, UK_TAB_BASE + 0x28 },
	[B_TAB_78C]	= { "tab 78c",	0x140,	0x1000, SRC_DATA, PTE_RO, UK_TAB_BASE + 0x118 },
	/* 0x80bfa080, the setup */
	[B_740]		= { "ctl 740",	0x1a4,	0x1000, SRC_ZERO, PTE_SHARED },
	[B_HOST]	= { "host 748",	0xec,	0x1000, SRC_ZERO, PTE_SHARED },
	[B_750]		= { "750",	0x2000,	0x1000, SRC_ZERO, PTE_SHARED },
	[B_758]		= { "758",	8,	0x1000, SRC_ZERO, PTE_SHARED },
	[B_KICKER]	= { "kicker 760", 0x1000, 0x1000, SRC_ZERO, PTE_SHARED },
	[B_768]		= { "768",	0x1500c, 0x1000, SRC_ZERO, PTE_SHARED },
	[B_TAB_774]	= { "tab 774",	0x28,	0x1000, SRC_DATA, PTE_RO, UK_TAB_BASE },
	[B_IDX_77C]	= { "idx 77c",	0x60,	0x1000, SRC_ZERO, PTE_RO },
	[B_794]		= { "794",	0x14000, 0x100000, SRC_ZERO },
	[B_798]		= { "798",	0x1000,	0x1000, SRC_ZERO },
	[B_79C]		= { "79c",	0x8000,	0x1000, SRC_ZERO },
	[B_7A0]		= { "7a0",	0x28000, 0x1000, SRC_ZERO },
	/* IMGSGXTQChannel (allocations at 0x80bfcf06-0x80bfcfa0, heap 1) */
	[B_TQ_CTX]	= { "tq ctx",	0x24,	0x1000, SRC_ZERO, PTE_SHARED },
	[B_TQ_CCB]	= { "tq ccb",	0x10000, 0x1000, SRC_ZERO, PTE_SHARED },
	[B_TQ_CTL]	= { "tq ctl",	8,	0x1000, SRC_ZERO, PTE_SHARED },
	/* the render queue (0x80bfc860: a 0x40-byte context, 64 KiB CCB) */
	[B_R_CTX]	= { "r ctx",	0x40,	0x1000, SRC_ZERO, PTE_SHARED },
	[B_R_CCB]	= { "r ccb",	0x10000, 0x1000, SRC_ZERO, PTE_SHARED },
	[B_R_CTL]	= { "r ctl",	8,	0x1000, SRC_ZERO, PTE_SHARED },
	[B_SCRATCH]	= { "scratch",	0x1000,	0x1000, SRC_ZERO, PTE_SHARED },
	[B_BLT_BLOCK]	= { "blt pds",	0x1000,	0x1000, SRC_ZERO, PTE_CC },
	[B_BLT_PARAM]	= { "blt param", 0x8000, SZ_1M, SRC_ZERO, PTE_CC },
};

/* A buffer as this kext build has it; size 0: it has none. */
static struct sgx_buf_desc sgx_buf_desc(struct apple_sgx *sgx, enum sgx_buf_id id)
{
	const struct sgx_variant *v = sgx->var;
	struct sgx_buf_desc d = sgx_buf_descs[id];

	switch (id) {
	case B_CODE:
		d.size = UK_START + v->code_size;
		break;
	case B_CODE2:
		d.size = v->code2_size;
		d.off = v->code2_off;
		break;
	case B_PDS_6D8 ... B_PDS_6F8:
		d.size = v->tmpl[T_6D8 + id - B_PDS_6D8].size;
		d.off = v->tmpl[T_6D8 + id - B_PDS_6D8].off;
		break;
	case B_PDS_704:
		d.size = v->tmpl[T_704].size;
		d.off = v->tmpl[T_704].off;
		break;
	case B_TAB_784 ... B_TAB_78C:
	case B_TAB_774 ... B_IDX_77C:
	case B_794 ... B_7A0:
		if (!v->tables)
			d.size = 0;
		break;
	default:
		break;
	}
	return d;
}

/* A clock-gating mode, as iOS writes it into every 2-bit field: 1 keeps the
 * clock on, 2 lets the hardware gate it.  iOS uses 2 when auto clock gating
 * is enabled; bring-up wants 1. */
static unsigned int clock_mode = 1;
module_param(clock_mode, uint, 0444);
MODULE_PARM_DESC(clock_mode, "SGX clock gating: 1 = always on (default), 2 = automatic");

/* Default to interrupt completion on A6. An explicit setting applies at
 * the next microkernel boot, including on A5 where polling is the default.
 */
static int use_irq = -1;
module_param_named(irq, use_irq, bint, 0644);
MODULE_PARM_DESC(irq, "take the SGX interrupt from the next microkernel boot (default on A6)");

/* Start the microkernel at probe and put fbcon's copies and fills on the
 * GPU (the 2D engine); off leaves both to debugfs. */
static bool autoboot = true;
module_param(autoboot, bool, 0444);
MODULE_PARM_DESC(autoboot, "start the microkernel at boot and accelerate fbcon (default on)");

/* fbcon's fills and copies on the GPU.  Off by default: a scroll is a copy of
 * the whole screen per line (~1 ms), no faster than fbcon redrawing the text
 * with the CPU (0.2-1.3 ms a line, measured); debugfs "fbcon" turns it on. */
static bool fbcon_gpu;
module_param(fbcon_gpu, bool, 0644);
MODULE_PARM_DESC(fbcon_gpu, "accelerate fbcon with the 2D engine at microkernel start (default off)");

/* A copy up the screen over itself (a scroll) in one job: measured exact
 * (the GPU reads each region before rows below are written); off cuts it
 * into bands like the other directions. */
static bool fast_scroll = true;
module_param(fast_scroll, bool, 0644);
MODULE_PARM_DESC(fast_scroll, "scroll up in one GPU job (default on)");

/* What a kick asks the microkernel to invalidate when page tables changed
 * since the last one, the DDK's way: the cache-control word of the kernel
 * CCB command.  The DDK's mmu.c asks for the page table and directory
 * caches and, on multi-core parts (SGX_FEATURE_MP), the system level cache
 * with them, which holds PDEs and PTEs there.  Before the first kick the
 * boot has done it. */
static unsigned int mmu_inval_cc = SGX_CC_INVAL_BIF_PT | SGX_CC_INVAL_BIF_PD |
				   SGX_CC_INVAL_BIF_SL;
module_param(mmu_inval_cc, uint, 0644);
MODULE_PARM_DESC(mmu_inval_cc, "SGXMKIF_CC_* sent with a render after the page tables changed (default 7)");

/* Unhandled interrupts in a row before the line is switched off. */
#define SGX_IRQ_STORM			16

static int sgx_blt_init(struct apple_sgx *sgx);

/* The only way to a register.  A read of bank 0 or of a core bank this SGX
 * does not have would hang the bus, so it is refused -- with a warning,
 * since it can only be a bug. */
static bool sgx_readable(struct apple_sgx *sgx, u32 off)
{
	if (off >= SGX_MASTER && off < SGX_CORE(0))
		return true;
	return off >= SGX_CORE(0) && off < SGX_CORE(sgx->ncores);
}

static u32 sgx_read(struct apple_sgx *sgx, u32 off)
{
	if (WARN_ONCE(!sgx_readable(sgx, off),
		      "apple-sgx: refused read at +0x%05x\n", off))
		return ~0u;
	return readl(sgx->regs + off);
}

static void sgx_write(struct apple_sgx *sgx, u32 off, u32 val)
{
	/* Bank 0 is write-only, which is what it is for. */
	if (WARN_ONCE(off >= SGX_CORE(sgx->ncores),
		      "apple-sgx: refused write at +0x%05x\n", off))
		return;
	writel(val, sgx->regs + off);
}

/* The same mode in every 2-bit field listed by shift. */
static u32 sgx_modes(unsigned int m, const u8 *shifts, int n)
{
	u32 v = 0;

	while (n--)
		v |= m << shifts[n];
	return v;
}

/* again: the GPU was initialised before (iOS's path back from a power
 * state), which on the SGX554 resets the cores as well. */
static void sgx_init(struct apple_sgx *sgx, bool again)
{
	/* CLKGATECTL: ISP, ISP2, TSP, TE, MTE, DPM, VDM, PDS, IDXFIFO, TA,
	 * BIF_CORE.  CLKGATECTL2: PBE, TCU_L2, UCACHEL2, USE0, ITR0, TEX0,
	 * USE1, ITR1, TEX1, DCU_L2, DCU1_L0L1, DCU0_L0L1 (sgx544defs.h). */
	static const u8 ctl[] = { 0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20 };
	static const u8 ctl2[] = { 0, 2, 4, 6, 8, 10, 14, 16, 18, 22, 24, 26 };
	static const u8 master2[] = { 2, 4, 6, 8 };
	const struct sgx_variant *v = sgx->var;
	unsigned int m = clock_mode, i;
	u32 cores = 0, bypass = SGX_SLC_BYPASS_VAL, core = sgx->ncores - 1;
	u32 c1, c2;

	for (i = 0; i < sgx->ncores; i++)
		cores |= m << (2 * i);
	if (sgx->brn_31195)
		bypass |= SGX_SLC_BYPASS_BRN_31195;
	if (v->master_core_both)
		core |= core << 4;

	/* Which cores exist, and the master's and each core's clocks.  The
	 * cores have no clock until MASTER_CLKGATECTL gives them one. */
	sgx_write(sgx, SGX_MASTER_CORE, core);
	sgx_write(sgx, SGX_MASTER_CLKGATECTL2,
		  sgx_modes(m, master2, ARRAY_SIZE(master2)) | 1);
	sgx_write(sgx, SGX_MASTER_CLKGATECTL, cores);

	/* Reset, with the system-level cache set up while it is held. */
	sgx_write(sgx, SGX_MASTER_SOFT_RESET,
		  SGX_MASTER_RESET_ALL | GENMASK(sgx->ncores - 1, 0));
	if (again && v->core_reset)
		sgx_write(sgx, SGX_BCAST + SGX_SOFT_RESET, v->core_reset);
	sgx_write(sgx, SGX_MASTER_SLC_CTRL, v->slc_ctrl);
	sgx_write(sgx, SGX_MASTER_SLC_CTRL_BYPASS, bypass);
	sgx_write(sgx, SGX_MASTER_SOFT_RESET, 0);
	if (again && v->core_reset)
		sgx_write(sgx, SGX_BCAST + SGX_SOFT_RESET, 0);
	/* The DDK waits 100 SGX clocks here: 1 us at ~100 MHz. */
	udelay(10);

	/* Every core's module clocks, through the broadcast bank or (the
	 * SGX554) each core's own.  Bit 28 (SYSTEM_CLKG) goes with mode 1
	 * only, as iOS has it. */
	c1 = sgx_modes(m, ctl, ARRAY_SIZE(ctl)) | (m == 1 ? BIT(28) : 0);
	c2 = sgx_modes(m, ctl2, ARRAY_SIZE(ctl2));
	if (v->clocks_per_core) {
		for (i = 0; i < sgx->ncores; i++) {
			sgx_write(sgx, SGX_CORE(i) + SGX_CLKGATECTL, c1);
			sgx_write(sgx, SGX_CORE(i) + SGX_CLKGATECTL2, c2);
		}
	} else {
		sgx_write(sgx, SGX_BCAST + SGX_CLKGATECTL, c1);
		sgx_write(sgx, SGX_BCAST + SGX_CLKGATECTL2, c2);
	}
	sgx_write(sgx, SGX_BCAST + SGX_REG_310, 1);
}

/*
 * The power gates.  They are on from the probe, and stay on once a microkernel
 * may be running.  A GPU whose microkernel never got as far as its buffers (no
 * firmware) has nothing to run: it is switched off, until the next try finds
 * the firmware.  Under sgx->lock, but for the probe and devm.
 */
static int sgx_power_on(struct apple_sgx *sgx)
{
	int ret;

	if (sgx->powered)
		return 0;
	/* GFX_SYS, then GFX: clk_bulk enables in DT order. */
	ret = clk_bulk_prepare_enable(sgx->num_clks, sgx->clks);
	if (!ret)
		sgx->powered = true;
	return ret;
}

static void sgx_power_off(void *data)
{
	struct apple_sgx *sgx = data;

	if (!sgx->powered)
		return;
	sgx->powered = false;
	clk_bulk_disable_unprepare(sgx->num_clks, sgx->clks);
}

/* ---- the MMU ------------------------------------------------------------ */

/* Page tables are allocated as needed and kept.  A change to a live mapping
 * only reaches the GPU once its MMU caches are invalidated: before the
 * microkernel boots that is the boot, afterwards the next kick asks the
 * microkernel for it (mmu_dirty, SGX_CC_INVAL_BIF_*). */
int apple_sgx_mmu_map(struct apple_sgx *sgx, u32 va, dma_addr_t pa, size_t size,
		      u32 flags)
{
	size_t done;
	int ret = 0;

	mutex_lock(&sgx->mmu_lock);
	for (done = 0; done < size; done += SGX_PAGE_SIZE) {
		u32 v = va + done, pde = v >> 22, pte = (v >> 12) & 0x3ff;

		if (!sgx->pt[pde]) {
			sgx->pt[pde] = dmam_alloc_coherent(sgx->dev, SGX_PAGE_SIZE,
							   &sgx->pt_dma[pde], GFP_KERNEL);
			if (!sgx->pt[pde]) {
				ret = -ENOMEM;
				break;
			}
			sgx->pd[pde] = lower_32_bits(sgx->pt_dma[pde]) | SGX_PDE_VALID;
		}
		sgx->pt[pde][pte] = lower_32_bits(pa + done) | flags | SGX_PTE_VALID;
	}
	atomic_set(&sgx->mmu_dirty, 1);
	mutex_unlock(&sgx->mmu_lock);
	return ret;
}

void apple_sgx_mmu_unmap(struct apple_sgx *sgx, u32 va, size_t size)
{
	size_t done;

	mutex_lock(&sgx->mmu_lock);
	for (done = 0; done < size; done += SGX_PAGE_SIZE) {
		u32 v = va + done, pde = v >> 22, pte = (v >> 12) & 0x3ff;

		if (sgx->pt[pde])
			sgx->pt[pde][pte] = 0;
	}
	atomic_set(&sgx->mmu_dirty, 1);
	mutex_unlock(&sgx->mmu_lock);
}

static int sgx_buf_alloc(struct apple_sgx *sgx, enum sgx_buf_id id)
{
	const struct sgx_buf_desc desc = sgx_buf_desc(sgx, id), *d = &desc;
	struct sgx_buf *b = &sgx->buf[id];
	int ret;

	if (!d->size)
		return 0;	/* not in this kext build */
	b->size = ALIGN(d->size, SGX_PAGE_SIZE);
	b->cpu = dmam_alloc_coherent(sgx->dev, b->size, &b->dma, GFP_KERNEL);
	if (!b->cpu)
		return -ENOMEM;
	b->va = ALIGN(sgx->va_next, d->align);
	sgx->va_next = b->va + b->size;
	ret = apple_sgx_mmu_map(sgx, b->va, b->dma, b->size, d->pte);
	if (ret)
		return ret;
	dev_dbg(sgx->dev, "%-10s va 0x%08x pa %pad size 0x%zx\n",
		d->name, b->va, &b->dma, b->size);
	return 0;
}

static int sgx_bufs_alloc(struct apple_sgx *sgx)
{
	int i, ret;

	if (sgx->bufs_ready)
		return 0;
	sgx->va_next = SGX_VA_BASE;
	for (i = 0; i < B_NUM; i++) {
		ret = sgx_buf_alloc(sgx, i);
		if (ret)
			return ret;
	}
	if (sgx->va_next - SGX_VA_BASE > SZ_8M)
		return -E2BIG;
	sgx->bufs_ready = true;
	return 0;
}

/* ---- the microkernel -------------------------------------------------- */

/* A LIMM's 32-bit immediate lives in three fields: bits 20:0 of the low
 * word, and imm[31:26] / imm[25:21] at bits 17:12 / 8:4 of the high word
 * (iOS: 0x80bfa4e0 and on). */
static void uk_set_limm(u32 *insn, u32 imm)
{
	insn[0] = (insn[0] & ~GENMASK(20, 0)) | (imm & GENMASK(20, 0));
	insn[1] = (insn[1] & 0xfffc0e0f) | ((imm >> 14) & 0x3f000) |
		  ((imm >> 17) & 0x1f0);
}

/* A USE code address as the PDS programs take it: relative to the code
 * buffer, in 8-byte units, shifted (0x80bfaa82). */
static u32 uk_use(struct apple_sgx *sgx, u32 va)
{
	return ((va - sgx->buf[B_CODE].va) << 1) & 0xfffff0;
}

static u32 uk_at(struct apple_sgx *sgx, u32 off)
{
	return sgx->buf[B_CODE].va + UK_START + off;
}

static void sgx_uk_fill(struct apple_sgx *sgx, const u8 *data, const u8 *cnst)
{
	const struct sgx_variant *v = sgx->var;
	struct sgx_buf *b = sgx->buf;
	u32 *code = b[B_CODE].cpu, *uk = code + UK_START / 4;
	u32 *pds, *t, i;
	const struct { u32 off; u32 imm; } consts[] = {
		{ 0x0000, 0x01001000 }, { 0x0058, 0x00800900 },
		{ v->limm_n, v->limm_n_val },
		{ v->limm_pair[0], 0x02800900 }, { v->limm_pair[1], 0x02800900 },
	};

	/* Contents, as the loader and setup leave them. */
	for (i = 0; i < B_NUM; i++) {
		const struct sgx_buf_desc d = sgx_buf_desc(sgx, i);

		if (!b[i].cpu)
			continue;
		memset(b[i].cpu, 0, b[i].size);
		if (d.src == SRC_DATA)
			memcpy(b[i].cpu, data + d.off, d.size);
		else if (d.src == SRC_CONST)
			memcpy(b[i].cpu, cnst + d.off, d.size);
	}
	memcpy(code, data + v->boot_off, v->boot_size);
	memcpy(uk, data + v->code_off, v->code_size);
	if (v->tables)
		for (i = 0; i < 24; i++)
			b[B_IDX_77C].cpu[i] = i;

	/* The microkernel's LIMMs that carry addresses and constants
	 * (0x80bfa4e0-0x80bfa72c, 0x80bfac20-0x80bfad1c, 0x80bfae48-; the A6:
	 * 0x80ad6934-0x80ad6b70, 0x80ad6ffa-0x80ad711e). */
	for (i = 0; i < ARRAY_SIZE(consts); i++)
		uk_set_limm(uk + consts[i].off / 4, consts[i].imm);
	uk_set_limm(uk + 0x010 / 4, b[B_PDS_6E0].va >> 4);
	uk_set_limm(uk + 0x018 / 4, b[B_740].va);
	uk_set_limm(uk + 0x060 / 4, b[B_PDS_6E8].va >> 4);
	uk_set_limm(uk + v->limm_6f0 / 4, b[B_PDS_6F0].va & ~0xfu);
	if (v->tables) {
		uk_set_limm(uk + 0x2b0 / 4, b[B_7A0].va);
		uk_set_limm(uk + 0x340 / 4, b[B_79C].va);
		uk_set_limm(uk + 0x390 / 4, b[B_794].va);
		uk_set_limm(uk + 0x3b0 / 4, b[B_798].va);
		uk_set_limm(uk + 0x588 / 4, b[B_TAB_774].va);
	}
	for (i = 0; i < ARRAY_SIZE(v->limm_pair); i++)
		uk_set_limm(uk + (v->limm_pair[i] + 0x18) / 4, b[B_PDS_6F8].va >> 4);

	/* The boot program: where core 0 continues in the microkernel, and
	 * where the others go into the second code buffer. */
	code[v->boot_core0 / 4] |= ((UK_START + v->boot_core0_to) >> 3) & 0xfffff;
	code[v->entry_others / 4] |=
		((b[B_CODE2].va + 0x70 - b[B_CODE].va) >> 3) & 0xfffff;

	/* The PDS programs, pointed at microkernel entry points (0x80bfaa6a-;
	 * the A6: 0x80ad6e92-0x80ad7172). */
	pds = b[B_PDS_6D8].cpu;
	pds[0] = uk_use(sgx, uk_at(sgx, 0));
	pds[1] = 1;
	pds[2] = 0;
	pds = b[B_PDS_6E0].cpu;
	pds[0] = b[B_740].va;
	pds[1] = 0x3f;
	pds[2] = 0;
	pds[4] = uk_use(sgx, uk_at(sgx, 0x90));
	pds[5] = 1;
	pds = b[B_PDS_6E8].cpu;
	pds[0] = uk_use(sgx, uk_at(sgx, v->pds_6e8));
	pds[1] = 1;
	pds[2] = 0;
	pds = b[B_PDS_6F0].cpu;
	pds[0] = 0;
	pds[1] = 0x100;
	pds[2] = uk_use(sgx, uk_at(sgx, v->pds_6f0[0]));
	pds[3] = uk_use(sgx, uk_at(sgx, v->pds_6f0[1]));
	pds[4] = 0x200;
	pds[6] = uk_use(sgx, uk_at(sgx, v->pds_6f0[2]));
	pds[7] = uk_use(sgx, uk_at(sgx, v->pds_6f0[3]));
	pds[8] = 1;
	pds[9] = 0;
	pds[10] = uk_use(sgx, uk_at(sgx, v->pds_6f0[4]));
	pds = b[B_PDS_6F8].cpu;
	pds[0] = 0;
	pds[1] = 0x200;
	pds[2] = 0;
	pds[3] = 0x8000f;
	pds[4] = uk_use(sgx, uk_at(sgx, v->pds_6f8[0]));
	pds[5] = 1;
	pds[6] = 0x240100;
	pds[7] = 0x420000;
	pds[8] = uk_use(sgx, uk_at(sgx, v->pds_6f8[1]));
	pds[9] = 1;
	pds[12] = uk_use(sgx, uk_at(sgx, v->pds_6f8[2]));
	pds[13] = 1;
	pds[16] = uk_use(sgx, uk_at(sgx, v->pds_6f8[3]));
	pds[17] = 1;
	pds = b[B_PDS_704].cpu;
	pds[0] = 0;
	pds[1] = 0x100;
	pds[2] = 0;
	pds[4] = b[B_740].va;
	pds[5] = 0x200;
	pds[8] = uk_use(sgx, b[B_CODE2].va + 0x30) | 0x8000000;
	pds[9] = 1;

	/* The blob's tables, linked up (0x80bfadde-0x80bfae20). */
	if (v->tables) {
		t = b[B_TAB_774].cpu;
		t[0] |= b[B_TAB_784].va >> 4;
		t[5] |= (b[B_TAB_784].va + 0x50) >> 4;
		t[7] |= (b[B_TAB_784].va + 0xa0) >> 4;
		t[3] |= b[B_IDX_77C].va;
		t = b[B_TAB_784].cpu;
		t[0x20 / 4] = 0x1000001;
		t[0x70 / 4] = 0x1000101;
		t[0xc0 / 4] = 0x1000231;
	}

	/* The block the microkernel finds through the LIMM at +0x18: the other
	 * buffers and the page directory (0x80bfa898-).  The timing and duty
	 * cycle parameters iOS puts at +0xb0..+0xd8 come from ADT properties;
	 * they stay zero here, but for the 0.8 iOS always writes. */
	t = b[B_740].cpu;
	t[0] = b[B_740].va;
	t[1] = b[B_HOST].va;
	t[2] = b[B_758].va;
	t[0x14 / 4] = 2;
	/* iOS's defaults when the ADT has no sgx-duty-* / sgx-*-scale /
	 * sgx-ticks-per-timer properties, which this one has not
	 * (SGXDriver543::start 0x80bf1e32-, copied here at 0x80bfa908-). */
	t[0xb0 / 4] = 0x3aba40d9;	/* this+0x84c */
	t[0xb4 / 4] = 0x44af0000;	/* this+0x850, 1400.0 */
	t[0xb8 / 4] = 0x3f628c7a;	/* this+0x854 */
	t[0xbc / 4] = 0x42451141;	/* this+0x844 */
	t[0xc0 / 4] = 0x41c2f9f9;	/* this+0x840 */
	t[0xc4 / 4] = 0x428c79f8;	/* this+0x83c */
	t[0xc8 / 4] = 0x3a3b3ee7;	/* 1 / 1400.0 */
	t[0xcc / 4] = 0x3f4ccccd;
	t[0xd0 / 4] = 0x3f7f9724;	/* this+0x858 */
	t[0xd4 / 4] = 0x3ad1b717;	/* this+0x85c */
	t[0xe0 / 4] = 0x10;
	t[0xf4 / 4] = b[B_750].va;
	t[0xf8 / 4] = lower_32_bits(sgx->pd_dma);
	t[0x154 / 4] = b[B_768].va;

	/* The transfer queue's hardware context (0x80bfd074): valid, the
	 * channel's number (this+0x34, set by the base class; 0 here), the
	 * page directory, its CCB and the CCB's control words. */
	t = b[B_TQ_CTX].cpu;
	t[0] = 1;
	t[1] = 0;
	t[2] = lower_32_bits(sgx->pd_dma);
	t[3] = b[B_TQ_CCB].va;
	t[4] = b[B_TQ_CTL].va;

	/* The render queue's context: the same, plus word 6 = the parameter
	 * buffer descriptor ("rkick" sets it). */
	t = b[B_R_CTX].cpu;
	t[0] = 1;
	t[1] = 0;
	t[2] = lower_32_bits(sgx->pd_dma);
	t[3] = b[B_R_CCB].va;
	t[4] = b[B_R_CTL].va;

	/* Host control parameters (0x80bfa96c-0x80bfaa12).  The microkernel's
	 * timer period is "hclk" / 1000 -- ticks per millisecond -- and the
	 * lockup check runs every 16 periods; active power management and duty
	 * management stay off (sample rate 0, enable byte 0). */
	t = b[B_HOST].cpu;
	t[HOST_HWR_SAMPLE_RATE] = 0x10;
	t[HOST_UK_TIMER_CLOCK] = sgx->clock_khz;
	t[0x98 / 4] = 0x44af2000;	/* this+0x848, 1401.0 */
	t[0x9c / 4] = 0x44af2000;

	/* Everything above is in write-combined memory; it has to be out
	 * before the GPU is told to look. */
	wmb();
}

static void sgx_uk_regs(struct apple_sgx *sgx)
{
	struct sgx_buf *b = sgx->buf;
	unsigned int n;
	int i;

	/* The BIF: one page directory for every requestor, then the MMU on
	 * (initSGX 0x80bf3ac6-0x80bf3b7a). */
	sgx_write(sgx, SGX_BCAST + SGX_BIF_CTRL, 0);
	udelay(10);
	sgx_write(sgx, SGX_BCAST + SGX_BIF_BANK0, 0x77077);
	sgx_write(sgx, SGX_BCAST + SGX_BIF_BANK1, 0);
	sgx_write(sgx, SGX_BCAST + SGX_BIF_BANK_SET, 0);
	for (i = 0; i < 8; i++)
		sgx_write(sgx, SGX_BCAST + SGX_BIF_DIR_LIST_BASE(i),
			  lower_32_bits(sgx->pd_dma));
	/* Tiled windows, as the DDK lays the register out (sgx543defs.h):
	 * first MiB in 11:0, last in 23:12, configuration in 27:24.  0xb is
	 * stride 4096 -- measured on 2026-10-04: within each 64 KiB, address
	 * bits 11:8 and 15:12 trade places, 256-byte x 16-line tiles -- and
	 * 0xc presumably 8192.  The render node keeps its buffers out of
	 * them (apple_sgx.h). */
	sgx_write(sgx, SGX_BCAST + SGX_BIF_TILE1, 0xbeffe00);	/* 0xe0000000-0xefffffff */
	sgx_write(sgx, SGX_BCAST + SGX_BIF_TILE2, 0xcffff00);	/* 0xf0000000-0xffffffff */
	sgx_write(sgx, SGX_BCAST + SGX_BIF_CTRL_INVAL, 8);
	/* 2 on the A5; the A6 adds bit 0 (the DDK's PREFETCHING_ON); the
	 * SGX554's initSGX writes none */
	if (sgx->var->bif_mmu_ctrl) {
		sgx_write(sgx, SGX_MASTER_BIF_MMU_CTRL, sgx->var->bif_mmu_ctrl);
		for (n = 0; n < sgx->ncores; n++)
			sgx_write(sgx, SGX_CORE(n) + SGX_BIF_MMU_CTRL,
				  sgx->var->bif_mmu_ctrl);
	}
	sgx_write(sgx, SGX_MASTER_BIF_CTRL, 0);
	udelay(10);

	/* The rest, in iOS's order (0x80bf3b7e-0x80bf3c6a); names unknown
	 * for most. */
	sgx_write(sgx, SGX_BCAST + 0xa58, 0);
	sgx_write(sgx, SGX_BCAST + SGX_EVENT_TIMER, 0);
	sgx_write(sgx, SGX_BCAST + SGX_POWER, 0);
	sgx_write(sgx, SGX_BCAST + 0xa7c, 0);
	sgx_write(sgx, SGX_BCAST + 0xa80, 0);
	sgx_write(sgx, SGX_BCAST + 0xa00, 0x7c000);
	sgx_write(sgx, SGX_BCAST + 0xabc, 0x4c);
	sgx_write(sgx, SGX_BCAST + 0xaa0, 0x7fffffff);
	sgx_write(sgx, SGX_BCAST + 0x818, 0);
	sgx_write(sgx, SGX_BCAST + 0x804, sgx->var->reg_804);
	sgx_write(sgx, SGX_BCAST + 0x814, 0xffff);
	sgx_write(sgx, SGX_BCAST + 0xa74, sgx->var->reg_a74);
	if (sgx->var->reg_ab8)
		sgx_write(sgx, SGX_BCAST + 0xab8, 0);
	sgx_write(sgx, SGX_BCAST + 0xb30, 0x100);
	sgx_write(sgx, SGX_MASTER_REG_4808, 4);
	sgx_write(sgx, SGX_MASTER_REG_4144, 1000);
	sgx_write(sgx, SGX_MASTER_REG_414C, 0);
	for (n = 0; n < sgx->ncores; n++) {
		sgx_write(sgx, SGX_CORE(n) + SGX_BOOT_ENTRY,
			  (n ? sgx->var->entry_others : UK_ENTRY_CORE0) >> 3);
		sgx_write(sgx, SGX_CORE(n) + SGX_BOOT_ENTRY + 0x14, 0);
	}

	/* Events, code bases, the event PDS programs (0x80bf3d98-0x80bf3eac). */
	sgx_write(sgx, SGX_BCAST + SGX_EVENT_HOST_CLEAR, ~0u);
	sgx_write(sgx, SGX_BCAST + SGX_EVENT_HOST_CLEAR2, ~0u);
	sgx_write(sgx, SGX_BCAST + SGX_REG_140, ~0u);
	sgx_write(sgx, SGX_BCAST + SGX_EVENT_HOST_ENABLE, SGX_EVENT_SW_EVENT);
	sgx_write(sgx, SGX_BCAST + SGX_EVENT_HOST_ENABLE2, 0);
	sgx_write(sgx, SGX_BCAST + SGX_REG_13C, 0);
	for (i = 2; i <= 14; i++)
		sgx_write(sgx, SGX_BCAST + SGX_USE_CODE_BASE(i), 0);
	sgx_write(sgx, SGX_BCAST + SGX_USE_CODE_BASE(0),
		  0x0c000000 | (b[B_CODE].va >> 6));
	sgx_write(sgx, SGX_BCAST + SGX_EVENT_PDS_EXEC, b[B_PDS_704].va & ~0xfu);
	sgx_write(sgx, SGX_BCAST + SGX_EVENT_PDS_DATA, 3);
	sgx_write(sgx, SGX_BCAST + SGX_EVENT_PDS_INFO, 0x12001);
	sgx_write(sgx, SGX_CORE(0) + SGX_EVENT_PDS_EXEC, b[B_PDS_6D8].va & ~0xfu);
	sgx_write(sgx, SGX_CORE(0) + SGX_EVENT_PDS_DATA, 1);
	sgx_write(sgx, SGX_CORE(0) + SGX_EVENT_PDS_INFO, 0x12001);
	/* the A6's initSGX leaves this one alone: it has no 78c table */
	if (sgx->var->tables)
		sgx_write(sgx, SGX_BCAST + SGX_USE_CODE_BASE(1), b[B_TAB_78C].va >> 6);
	sgx_write(sgx, SGX_BCAST + SGX_EVENT_KICKER, b[B_KICKER].va);
	sgx_write(sgx, SGX_BCAST + 0x630, 2);
	sgx_write(sgx, SGX_CORE(0) + 0xa58, 0x2200c000);
	sgx_write(sgx, SGX_MASTER_REG_4A58, 0x0804300f);
}

static int sgx_boot_ukernel(struct apple_sgx *sgx)
{
	const struct sgx_variant *v = sgx->var;
	const struct firmware *fw;
	const struct sgx_fw_header *h;
	u32 *host, val;
	unsigned int n;
	int ret;

	ret = request_firmware(&fw, v->fw_name, sgx->dev);
	if (ret) {
		dev_err(sgx->dev, "no %s (from the IPSW's kernelcache): %d\n",
			v->fw_name, ret);
		return ret;
	}
	/* Both kexts are 12H321's; the sizes tell them apart. */
	h = (const void *)fw->data;
	if (fw->size < sizeof(*h) || memcmp(h->magic, "SGX543FW", 8) ||
	    le32_to_cpu(h->version) != 1 ||
	    le32_to_cpu(h->data_size) != v->data_size ||
	    le32_to_cpu(h->const_size) != v->const_size ||
	    le32_to_cpu(h->data_off) + v->data_size > fw->size ||
	    le32_to_cpu(h->const_off) + v->const_size > fw->size ||
	    strncmp(h->build, "12H321", sizeof(h->build))) {
		dev_err(sgx->dev, "%s is not %s's microkernel\n", v->fw_name, v->kext);
		ret = -EINVAL;
		goto out;
	}

	if (!sgx->powered) {
		ret = sgx_power_on(sgx);
		if (ret) {
			dev_err(sgx->dev, "cannot power the GPU on: %d\n", ret);
			goto out;
		}
		sgx_init(sgx, false);	/* as the probe left it */
	}

	ret = sgx_bufs_alloc(sgx);
	if (ret) {
		dev_err(sgx->dev, "GPU buffers: %d\n", ret);
		goto out;
	}
	ret = sgx_blt_init(sgx);
	if (ret) {
		dev_err(sgx->dev, "2D engine: %d\n", ret);
		goto out;
	}

	/* Quiet while the GPU is reset under it; back on once it is up. */
	if (sgx->irq_on) {
		disable_irq(sgx->irq);
		WRITE_ONCE(sgx->irq_on, false);
	}

	/* From a clean GPU: clocks and master reset again, then load. */
	sgx_init(sgx, true);
	sgx_uk_fill(sgx, fw->data + le32_to_cpu(h->data_off),
		    fw->data + le32_to_cpu(h->const_off));
	/* sgx_uk_regs() invalidates the MMU's caches (BIF_CTRL_INVAL): what
	 * was mapped until now needs nothing more from the first kick */
	atomic_set(&sgx->mmu_dirty, 0);
	sgx_uk_regs(sgx);

	/* The buffers sit at GPU addresses from 0x80000000, which is also where
	 * this machine's RAM is: a requestor left in MMU bypass (the reset value
	 * of MASTER_BIF_CTRL has VDM, IPF and DPM in bypass, bits 17-19) would
	 * write straight into the kernel.  So nothing is kicked unless the MMU
	 * is on for everyone. */
	for (n = 0; n <= sgx->ncores; n++) {
		u32 off = n ? SGX_CORE(n - 1) + SGX_BIF_CTRL : SGX_MASTER_BIF_CTRL;

		val = sgx_read(sgx, off);
		if (val & GENMASK(31, 16)) {
			dev_err(sgx->dev, "MMU bypass still on (+0x%05x = 0x%08x), not starting\n",
				off, val);
			ret = -EIO;
			goto out;
		}
	}
	dev_info(sgx->dev, "starting the microkernel: code at GPU 0x%08x, page directory %pad\n",
		 sgx->buf[B_CODE].va, &sgx->pd_dma);

	/* The handshake: host-control word 0 cleared, the kick count bumped,
	 * core 0 kicked; the microkernel sets bit 0 when it is up
	 * (0x80bf3eae-0x80bf3f08). */
	host = sgx->buf[B_HOST].cpu;
	WRITE_ONCE(host[0], 0);
	WRITE_ONCE(sgx->buf[B_KICKER].cpu[0], 1);
	wmb();
	sgx_write(sgx, SGX_CORE(0) + SGX_EVENT_KICK, 1);

	ret = read_poll_timeout(READ_ONCE, val, val & 1, 100, 500000, false,
				host[0]);
	if (ret) {
		dev_err(sgx->dev, "microkernel did not answer: host[0] 0x%08x, "
			"core0 EVENT_STATUS 0x%08x BIF_INT_STAT 0x%08x BIF_FAULT 0x%08x, "
			"master BIF_INT_STAT 0x%08x BIF_FAULT 0x%08x\n",
			READ_ONCE(host[0]),
			sgx_read(sgx, SGX_CORE(0) + SGX_EVENT_STATUS),
			sgx_read(sgx, SGX_CORE(0) + SGX_BIF_INT_STAT),
			sgx_read(sgx, SGX_CORE(0) + SGX_BIF_FAULT),
			sgx_read(sgx, SGX_MASTER_BIF_INT_STAT),
			sgx_read(sgx, SGX_MASTER_BIF_FAULT));
		ret = -ETIMEDOUT;
	} else {
		dev_info(sgx->dev, "microkernel is up: host[0] 0x%08x\n",
			 READ_ONCE(host[0]));
		/* The code base the render node's programs are relative to:
		 * the two iOS's GL driver uses (its are 0, code at 0x1000).
		 * Set once the microkernel runs, as sgx2d's packs did. */
		sgx_write(sgx, SGX_BCAST + SGX_USE_CODE_BASE(3), SGX_CODE_BASE >> 6);
		sgx_write(sgx, SGX_BCAST + SGX_USE_CODE_BASE(5), SGX_CODE_BASE >> 6);
		if (use_irq && sgx->irq > 0) {
			sgx->irq_run = 0;
			WRITE_ONCE(sgx->irq_on, true);
			enable_irq(sgx->irq);
			dev_info(sgx->dev, "interrupt %d on\n", sgx->irq);
		}
	}
out:
	release_firmware(fw);
	return ret;
}

/* The microkernel signals the host with SW_EVENT (EVENT_HOST_ENABLE is
 * 0x4000, as initSGX sets it).  iOS's handler (0x80bf2168) reads
 * EVENT_STATUS in the broadcast bank and clears through EVENT_HOST_CLEAR
 * with MASTER_INTERRUPT (bit 31) added, as the DDK's SGX_ISRHandler does.
 * Bank 0 reads hung the bus during bring-up (before the cores had clocks),
 * so this reads the master's bank, where the event shows, and each core's
 * own.  If the source is somewhere else, the line would never drop: after
 * SGX_IRQ_STORM unhandled interrupts in a row it is switched off. */
static irqreturn_t sgx_irq_handler(int irq, void *data)
{
	struct apple_sgx *sgx = data;
	bool handled = false, cleared = true;
	unsigned int n;
	u32 ms;

	/* The microkernel's SW_EVENT shows in the master's bank, not in the
	 * cores' own (MASTER_EVENT_STATUS 0xa0004000 after renders, the line
	 * up and every core bank empty, 2026-11-12): cleared through the
	 * broadcast bank as iOS's handler does, else the master's own. */
	ms = sgx_read(sgx, SGX_MASTER_EVENT_STATUS) & SGX_EVENT_SW_EVENT;
	if (ms) {
		sgx_write(sgx, SGX_BCAST + SGX_EVENT_HOST_CLEAR, ms | BIT(31));
		if (sgx_read(sgx, SGX_MASTER_EVENT_STATUS) & ms) {
			sgx_write(sgx, SGX_MASTER_EVENT_HOST_CLEAR, ms | BIT(31));
			if (sgx_read(sgx, SGX_MASTER_EVENT_STATUS) & ms)
				cleared = false;
		}
		sgx->irq_events_master |= ms;
		handled = true;
	}
	/* the cores' banks only when the master's has nothing: they have
	 * never held the event, and each is two reads more per interrupt */
	for (n = 0; !handled && n < sgx->ncores; n++) {
		u32 base = SGX_CORE(n), st;

		st = sgx_read(sgx, base + SGX_EVENT_STATUS) &
		     sgx_read(sgx, base + SGX_EVENT_HOST_ENABLE);
		if (!st)
			continue;
		sgx_write(sgx, base + SGX_EVENT_HOST_CLEAR, st | BIT(31));
		sgx->irq_events[n] |= st;
		handled = true;
		if (sgx_read(sgx, base + SGX_EVENT_STATUS) & st)
			cleared = false;
	}
	if (!handled)
		sgx->irq_unhandled++;
	/* No event found, or one that does not clear: either way the line
	 * would stay up forever. */
	if (!handled || !cleared) {
		if (++sgx->irq_run >= SGX_IRQ_STORM) {
			disable_irq_nosync(irq);
			WRITE_ONCE(sgx->irq_on, false);
			dev_err(sgx->dev, "interrupt: %u in a row %s, switched off\n",
				sgx->irq_run, handled ? "with an event that does not clear" :
				"with no core event");
		}
		if (!handled)
			return IRQ_NONE;
	} else {
		sgx->irq_run = 0;
	}
	sgx->irq_count++;
	if (sgx->bufs_ready)
		sgx->irq_host_flags =
			READ_ONCE(sgx->buf[B_HOST].cpu[HOST_INTERRUPT_FLAGS]);
	/* a render may be done: the render node looks now, not at its next
	 * poll */
	apple_sgx_drm_irq(sgx);
	return IRQ_HANDLED;
}

/* One command through the kernel CCB, the way 0x80bfb104 (N42 0x80ad732c)
 * does it.  WAIT: then wait for the microkernel to take it (its read offset
 * reaches ours), for the commands whose answer is read right after; iOS
 * does not wait for any.  Without it, a full CCB is waited on before the
 * command goes in, as iOS does (it sleeps 1 ms at a time; this may run in
 * atomic context, fbcon, so it spins). */
static int sgx_send_cmd_wait(struct apple_sgx *sgx, enum sgx_cmd_type type,
			     u32 cache_control, u32 data0, u32 data1, bool wait)
{
	u32 *ctl = sgx->buf[B_758].cpu, *kicker = sgx->buf[B_KICKER].cpu;
	struct sgx_ccb_cmd *cmd;
	u32 wo, ro, val;
	ktime_t start;
	int ret = 0;

	unsigned long flags;

	if (sgx->boot_result != 1)
		return -ENODEV;
	spin_lock_irqsave(&sgx->ccb_lock, flags);
	wo = READ_ONCE(ctl[0]);
	ro = READ_ONCE(ctl[1]);
	if (wo >= SGX_CCB_SIZE || ro >= SGX_CCB_SIZE) {
		spin_unlock_irqrestore(&sgx->ccb_lock, flags);
		dev_err(sgx->dev, "CCB offsets out of range: write %u read %u\n",
			wo, ro);
		return -EIO;
	}
	if (((wo + 1) & (SGX_CCB_SIZE - 1)) == ro) {
		if (wait) {
			spin_unlock_irqrestore(&sgx->ccb_lock, flags);
			return -EBUSY;
		}
		start = ktime_get();
		ret = read_poll_timeout_atomic(READ_ONCE, ro,
					       ((wo + 1) & (SGX_CCB_SIZE - 1)) != ro,
					       1, 500000, false, ctl[1]);
		if (ret) {
			spin_unlock_irqrestore(&sgx->ccb_lock, flags);
			dev_err(sgx->dev, "command %s: the kernel CCB stays full (write %u read %u)\n",
				uk_handler_names[type], wo, ro);
			return -EBUSY;
		}
	}

	cmd = (struct sgx_ccb_cmd *)sgx->buf[B_750].cpu + wo;
	memset(cmd, 0, sizeof(*cmd));
	cmd->service = (UK_START + sgx->var->handlers[type]) >> 3;
	cmd->cache_control = cache_control;
	cmd->data[0] = data0;
	cmd->data[1] = data1;
	wmb();

	wo = (wo + 1) & (SGX_CCB_SIZE - 1);
	WRITE_ONCE(ctl[0], wo);
	WRITE_ONCE(kicker[0], (READ_ONCE(kicker[0]) + 1) & 0xff);
	wmb();
	start = ktime_get();
	sgx_write(sgx, SGX_CORE(0) + SGX_EVENT_KICK, 1);

	/* taken in tens of microseconds; never sleeps (fbcon) */
	if (wait)
		ret = read_poll_timeout_atomic(READ_ONCE, val, val == wo, 1, 500000, false,
					       ctl[1]);
	spin_unlock_irqrestore(&sgx->ccb_lock, flags);
	if (!sgx->quiet || ret)
	dev_info(sgx->dev,
		 "command %s (cc 0x%x, data 0x%x 0x%x): %s after %lld us, CCB write %u read %u, "
		 "core0 EVENT_STATUS 0x%08x\n",
		 uk_handler_names[type], cache_control, data0, data1,
		 ret ? "NOT TAKEN" : wait ? "taken" : "sent",
		 ktime_us_delta(ktime_get(), start), wo, READ_ONCE(ctl[1]),
		 sgx_read(sgx, SGX_CORE(0) + SGX_EVENT_STATUS));
	return ret;
}

static int sgx_send_cmd(struct apple_sgx *sgx, enum sgx_cmd_type type,
			u32 cache_control, u32 data0, u32 data1)
{
	return sgx_send_cmd_wait(sgx, type, cache_control, data0, data1, true);
}

/* POWER, and for power-off and idle the answer in the power status
 * (deinitSGX 0x80bf4048, the DDK's SGXPrePowerState).  After a power-off
 * the microkernel has stopped; only a new boot starts it again. */
static int sgx_power_cmd(struct apple_sgx *sgx, u32 powercmd)
{
	u32 *host = sgx->buf[B_HOST].cpu, done = 0, val;
	int ret;

	if (powercmd == SGX_POWERCMD_POWEROFF)
		done = SGX_POWMAN_POWEROFF_COMPLETE;
	else if (powercmd == SGX_POWERCMD_IDLE)
		done = SGX_POWMAN_IDLE_COMPLETE;
	else if (powercmd != SGX_POWERCMD_RESUME)
		return -EINVAL;

	ret = sgx_send_cmd(sgx, SGX_CMD_POWER, 0, 0, powercmd);
	if (ret || !done)
		return ret;
	ret = read_poll_timeout(READ_ONCE, val, val & done, 10, 500000, false,
				host[HOST_POWER_STATUS]);
	dev_info(sgx->dev, "power status 0x%08x: %s\n", val,
		 ret ? "no answer" : powercmd == SGX_POWERCMD_POWEROFF ?
		 "powered off" : "idle");
	if (ret)
		return ret;
	/* iOS keeps NO_WORK and clears the status for the next request. */
	WRITE_ONCE(host[HOST_POWER_STATUS], 0);
	wmb();
	if (powercmd == SGX_POWERCMD_POWEROFF)
		sgx->boot_result = 0;
	return 0;
}

/* A transfer command, as IMGSGXTQChannel builds it (0x80bfd19c): 0x140
 * bytes in the channel's CCB, whose write offset counts bytes.  From the
 * GL payload (type 2, 0x7c bytes) come the register words at +0x00..+0x43
 * and +0x78..+0x9f; the kernel adds +0xa0 the size, +0xa4 a word the payload
 * must leave 0 (validateTransferCommand, 0x80bf6508) -- by elimination the
 * DDK's SGXMKIF_TQFLAGS_* --, +0xa8 from the command descriptor, and:
 *
 *   +0xac/+0xb0   {address, value}: written by the microkernel when the
 *                 command is done
 *   +0xb4         number of dependencies, then from +0xb8 {address, value}
 *                 pairs: the command waits until (s32)(*address - value) >= 0
 *   +0x108        0x1800000
 *
 * (Both measured: a dependency that is not met stalls the queue until the
 * word changes AND the microkernel is kicked again; it does not poll.)
 * Then TRANSFER goes through the kernel CCB with Data[1] = the hardware
 * context, whose word 0 the microkernel clears when the queue is empty.
 *
 * "tq FLAGS VAL" sends one with no register words and no dependencies, its
 * completion written to the scratch buffer, and waits for VAL there.  With
 * FLAGS = 0x20 (DUMMYTRANSFER in the DDK: "uKernel only updates syncobjects
 * / status values") that is all the microkernel does. */
#define SGX_TQ_CMD_SIZE			0x140
#define SGX_TQ_CCB_SIZE			0x10000

/* A TA command: 0x120 bytes for this SGX (rgen.py's CMD_SIZE); the render
 * node takes up to SGX_R_CMD_MAX (apple_sgx_drm.h's APPLE_SGX_TA_CMD_*). */
#define SGX_R_CMD_MIN			0x11c
#define SGX_R_CMD_MAX			0x200

static int sgx_tq_cmd(struct apple_sgx *sgx, u32 flags, u32 val)
{
	u32 *ctl = sgx->buf[B_TQ_CTL].cpu, *scratch = sgx->buf[B_SCRATCH].cpu;
	u32 sva = sgx->buf[B_SCRATCH].va, *ctx = sgx->buf[B_TQ_CTX].cpu;
	u32 wo, *cmd, got;
	int ret;

	if (sgx->boot_result != 1)
		return -ENODEV;
	wo = READ_ONCE(ctl[0]);
	if (wo + SGX_TQ_CMD_SIZE > SGX_TQ_CCB_SIZE)
		return -ENOSPC;		/* no wrap-around; boot again */

	cmd = sgx->buf[B_TQ_CCB].cpu + wo / 4;
	memset(cmd, 0, SGX_TQ_CMD_SIZE);
	cmd[0xa0 / 4] = SGX_TQ_CMD_SIZE;
	cmd[0xa4 / 4] = flags;
	cmd[0xac / 4] = sva;
	cmd[0xb0 / 4] = val;
	cmd[0x108 / 4] = 0x01800000;
	WRITE_ONCE(scratch[0], 0);
	wmb();
	WRITE_ONCE(ctl[0], wo + SGX_TQ_CMD_SIZE);
	WRITE_ONCE(ctx[0], 1);
	wmb();

	ret = sgx_send_cmd(sgx, SGX_CMD_TRANSFER, 0, 0, sgx->buf[B_TQ_CTX].va);
	if (ret)
		return ret;
	ret = read_poll_timeout(READ_ONCE, got, got == val, 10, 500000, false,
				scratch[0]);
	dev_info(sgx->dev,
		 "transfer (flags 0x%x): scratch 0x%08x 0x%08x (%s), tq write 0x%x read 0x%x ctx 0x%x, "
		 "BIF_FAULT core0 0x%08x master 0x%08x, host lockups %u assert 0x%08x\n",
		 flags, READ_ONCE(scratch[0]), READ_ONCE(scratch[1]),
		 ret ? "NOT WRITTEN" : "written", READ_ONCE(ctl[0]), READ_ONCE(ctl[1]),
		 READ_ONCE(ctx[0]),
		 sgx_read(sgx, SGX_CORE(0) + SGX_BIF_FAULT),
		 sgx_read(sgx, SGX_MASTER_BIF_FAULT),
		 READ_ONCE(sgx->buf[B_HOST].cpu[HOST_UK_LOCKUPS]),
		 READ_ONCE(sgx->buf[B_HOST].cpu[HOST_ASSERT_FAIL]));
	return ret;
}

/* ---- replay tools: memory at chosen GPU addresses ------------------------ */

static void sgx_extra_free(void *data)
{
	struct sgx_buf *b = data;
	unsigned int i, n = b->size >> PAGE_SHIFT;

	if (b->cpu)
		vunmap(b->cpu);
	for (i = 0; i < n && b->pages[i]; i++) {
		if (b->page_dma[i])
			dma_unmap_page(b->dev, b->page_dma[i], PAGE_SIZE, DMA_BIDIRECTIONAL);
		__free_page(b->pages[i]);
	}
	kvfree(b->pages);
	kvfree(b->page_dma);
}

/* "map VA SIZE": fresh zeroed memory at GPU address VA, cache-consistent
 * like the shared buffers but without EDMPROTECT: on an EDM-protected page
 * only the microkernel may write, and the pixel back end's write of a
 * render target faults (BIF_INT_STAT 0x000b0020).  Mappings stay until
 * reboot; the next microkernel boot invalidates the MMU's caches, so map
 * first and boot after.
 *
 * The memory comes page by page: the GPU's MMU maps every page on its own,
 * so nothing here needs to be contiguous (the CMA pool is only 64 MiB, and
 * textures and the parameter buffer want more).  The CPU sees the pages
 * through one write-combining mapping, as it does dma_alloc_coherent
 * memory; the pages are cleaned out of the cache when they are mapped for
 * the device and never touched cached again. */
static int sgx_map_extra(struct apple_sgx *sgx, u32 va, u32 size)
{
	struct sgx_buf *b;
	unsigned int i, n;
	int i2, ret;

	if (!sgx->bufs_ready)
		return -ENODEV;
	size = ALIGN(size, SGX_PAGE_SIZE);
	if ((va & (SGX_PAGE_SIZE - 1)) || !size || va + size < va ||
	    (va < sgx->va_next && va + size > SGX_VA_BASE))
		return -EINVAL;
	for (i2 = 0; i2 < sgx->nextra; i2++)
		if (va < sgx->extra[i2].va + sgx->extra[i2].size &&
		    va + size > sgx->extra[i2].va)
			return -EEXIST;
	if (sgx->nextra == ARRAY_SIZE(sgx->extra))
		return -ENOSPC;
	/* the render node's buffers live in the same address space */
	ret = apple_sgx_drm_reserve(sgx, sgx->nextra, va, size);
	if (ret)
		return ret;
	b = &sgx->extra[sgx->nextra];
	memset(b, 0, sizeof(*b));
	b->size = size;
	b->dev = sgx->dev;
	n = size >> PAGE_SHIFT;
	b->pages = kvcalloc(n, sizeof(*b->pages), GFP_KERNEL);
	b->page_dma = kvcalloc(n, sizeof(*b->page_dma), GFP_KERNEL);
	if (!b->pages || !b->page_dma) {
		kvfree(b->pages);
		kvfree(b->page_dma);
		apple_sgx_drm_unreserve(sgx, sgx->nextra);
		return -ENOMEM;
	}
	ret = devm_add_action_or_reset(sgx->dev, sgx_extra_free, b);
	if (ret) {
		apple_sgx_drm_unreserve(sgx, sgx->nextra);
		return ret;
	}
	for (i = 0; i < n; i++) {
		dma_addr_t dma;

		ret = -ENOMEM;
		b->pages[i] = alloc_page(GFP_KERNEL | __GFP_ZERO);
		if (!b->pages[i])
			goto fail;
		dma = dma_map_page(sgx->dev, b->pages[i], 0, PAGE_SIZE, DMA_BIDIRECTIONAL);
		if (dma_mapping_error(sgx->dev, dma))
			goto fail;
		b->page_dma[i] = dma;
		ret = apple_sgx_mmu_map(sgx, va + i * PAGE_SIZE, dma, PAGE_SIZE,
				  SGX_PTE_CACHECONSISTENT);
		if (ret)
			goto fail;
	}
	ret = -ENOMEM;
	b->cpu = vmap(b->pages, n, VM_MAP, pgprot_writecombine(PAGE_KERNEL));
	if (!b->cpu)
		goto fail;
	b->va = va;
	b->dma = b->page_dma[0];
	sgx->nextra++;
	dev_info(sgx->dev, "mapped GPU 0x%08x-0x%08x (%u pages)\n", va, va + size, n);
	return 0;

fail:	/* the PTEs written so far point at pages freed here */
	apple_sgx_mmu_unmap(sgx, va, size);
	devm_release_action(sgx->dev, sgx_extra_free, b);
	apple_sgx_drm_unreserve(sgx, sgx->nextra);
	return ret;
}

/* The CPU side of GPU address va, and how many bytes follow it there. */
static u8 *sgx_va_cpu(struct apple_sgx *sgx, u32 va, size_t *avail)
{
	int i;

	for (i = 0; sgx->bufs_ready && i < B_NUM + sgx->nextra; i++) {
		struct sgx_buf *b = i < B_NUM ? &sgx->buf[i] : &sgx->extra[i - B_NUM];

		if (va >= b->va && va - b->va < b->size) {
			*avail = b->size - (va - b->va);
			return (u8 *)b->cpu + (va - b->va);
		}
	}
	return NULL;
}

/* apple-sgx/mem: the file offset is the GPU address. */
static ssize_t sgx_mem_rw(struct file *file, char __user *ubuf, const char __user *wbuf,
			  size_t len, loff_t *ppos)
{
	struct apple_sgx *sgx = file->private_data;
	size_t done = 0, avail, n;
	u8 *p;

	if (*ppos < 0 || *ppos > U32_MAX)
		return -EINVAL;
	mutex_lock(&sgx->lock);
	while (done < len) {
		p = sgx_va_cpu(sgx, *ppos + done, &avail);
		if (!p)
			break;
		n = min(len - done, avail);
		if (ubuf ? copy_to_user(ubuf + done, p, n) :
			   copy_from_user(p, wbuf + done, n)) {
			mutex_unlock(&sgx->lock);
			return -EFAULT;
		}
		done += n;
	}
	wmb();
	mutex_unlock(&sgx->lock);
	if (!done && len)
		return -EFAULT;		/* nothing mapped there */
	*ppos += done;
	return done;
}

static ssize_t sgx_mem_read(struct file *file, char __user *ubuf, size_t len, loff_t *ppos)
{
	return sgx_mem_rw(file, ubuf, NULL, len, ppos);
}

static ssize_t sgx_mem_write(struct file *file, const char __user *ubuf, size_t len,
			     loff_t *ppos)
{
	return sgx_mem_rw(file, NULL, ubuf, len, ppos);
}

static const struct file_operations sgx_mem_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = sgx_mem_read,
	.write = sgx_mem_write,
	.llseek = default_llseek,
};

/* "tqkick": the 0x140-byte command at the transfer CCB's write offset has
 * been put there through apple-sgx/mem; queue it and send TRANSFER.  Waits
 * for scratch word 0 to change (point the completion write there). */
static int sgx_tq_kick(struct apple_sgx *sgx)
{
	u32 *ctl = sgx->buf[B_TQ_CTL].cpu, *ctx = sgx->buf[B_TQ_CTX].cpu;
	u32 *scratch = sgx->buf[B_SCRATCH].cpu, wo, got;
	unsigned int n;
	int ret;

	if (sgx->boot_result != 1)
		return -ENODEV;
	wo = READ_ONCE(ctl[0]);
	if (wo + SGX_TQ_CMD_SIZE > SGX_TQ_CCB_SIZE)
		return -ENOSPC;
	WRITE_ONCE(scratch[0], 0);
	wmb();
	WRITE_ONCE(ctl[0], wo + SGX_TQ_CMD_SIZE);
	WRITE_ONCE(ctx[0], 1);
	wmb();
	ret = sgx_send_cmd(sgx, SGX_CMD_TRANSFER, 0, 0, sgx->buf[B_TQ_CTX].va);
	if (ret)
		return ret;
	ret = read_poll_timeout(READ_ONCE, got, got, 10, 500000, false, scratch[0]);
	dev_info(sgx->dev, "tqkick at 0x%x: scratch 0x%08x (%s), tq read 0x%x ctx 0x%x; "
		 "master BIF_INT_STAT 0x%08x BIF_FAULT 0x%08x\n",
		 wo, READ_ONCE(scratch[0]), ret ? "not done" : "done",
		 READ_ONCE(ctl[1]), READ_ONCE(ctx[0]),
		 sgx_read(sgx, SGX_MASTER_BIF_INT_STAT), sgx_read(sgx, SGX_MASTER_BIF_FAULT));
	for (n = 0; n < sgx->ncores; n++)
		dev_info(sgx->dev, "  core%u EVENT_STATUS 0x%08x BIF_INT_STAT 0x%08x BIF_FAULT 0x%08x\n",
			 n, sgx_read(sgx, SGX_CORE(n) + SGX_EVENT_STATUS),
			 sgx_read(sgx, SGX_CORE(n) + SGX_BIF_INT_STAT),
			 sgx_read(sgx, SGX_CORE(n) + SGX_BIF_FAULT));
	return ret;
}

/* One render into the render queue: the TA command (LEN bytes, word 0 its
 * size) copied into the render CCB, the parameter buffer descriptor PB
 * into the render context (word 6), the context into the render target's
 * "render details" (DETAILS, +0x20 and +0xa4, as 0x80bf7d2a does), the
 * command's completion (+0x64 flag, +0x68 address, +0x6c value) pointed
 * at DONE_VA/SEQ -- written when the TA is done -- and TA sent through the
 * kernel CCB with Data1 = the context.  sgx->lock held.
 *
 * The CCB wraps the way iOS's does: offsets are 16-bit, and a command after
 * which a command as large as any (SGX_R_CMD_MAX) would not fit is
 * stretched to the end, so the next one starts at 0. */
int apple_sgx_render_queue(struct apple_sgx *sgx, const u32 *src, u32 len, u32 pb,
			   u32 *details, u32 done_va, u32 seq, u32 cache_control, u32 *at)
{
	u32 *ctl = sgx->buf[B_R_CTL].cpu, *ctx = sgx->buf[B_R_CTX].cpu;
	u32 cva = sgx->buf[B_R_CTX].va, *cmd, wo, size;
	int ret;

	if (sgx->boot_result != 1)
		return -ENODEV;
	if (len < SGX_R_CMD_MIN || len > SGX_R_CMD_MAX || (len & 7))
		return -EINVAL;
	wo = READ_ONCE(ctl[0]);
	if (wo + len > SGX_TQ_CCB_SIZE)
		return -EIO;		/* the last command did not wrap */
	size = len;
	if (SGX_TQ_CCB_SIZE - wo - len < SGX_R_CMD_MAX)
		size = SGX_TQ_CCB_SIZE - wo;
	if (((READ_ONCE(ctl[1]) + 0xffff - wo) & 0xffff) <= size)
		return -EBUSY;

	if (at)
		*at = wo;
	cmd = sgx->buf[B_R_CCB].cpu + wo / 4;
	memcpy(cmd, src, len);
	memset(cmd + len / 4, 0, size - len);
	cmd[0] = size;
	cmd[0x64 / 4] |= 1;
	cmd[0x68 / 4] = done_va;
	cmd[0x6c / 4] = seq;
	details[sgx->det_ctx0 / 4] = cva;
	details[sgx->det_ctx1 / 4] = cva;
	ctx[6] = pb;
	wmb();
	WRITE_ONCE(ctl[0], (wo + size) & (SGX_TQ_CCB_SIZE - 1));
	WRITE_ONCE(ctx[0], 1);
	wmb();
	if (atomic_xchg(&sgx->mmu_dirty, 0))
		cache_control |= mmu_inval_cc;
	sgx->quiet = true;
	/* kicked and left, as iOS does (0x80ad732c) */
	ret = sgx_send_cmd_wait(sgx, SGX_CMD_TA, cache_control, 0, cva, false);
	sgx->quiet = false;
	return ret;
}

/* Whether the render queued at AT is still where it was put: the
 * microkernel has not read it (its read offset is AT) and has not started
 * it (the render details' +0x24, set when the TA starts, is 0). */
bool apple_sgx_render_waiting(struct apple_sgx *sgx, u32 at, const u32 *details)
{
	return READ_ONCE(sgx->buf[B_R_CTL].cpu[1]) == at &&
	       !READ_ONCE(details[sgx->det_busy / 4]);
}

/* TA again for the render queue.  Now and then the microkernel takes the
 * TA command from the kernel CCB and leaves the render it names in the
 * queue -- seen on the first render after a start, about one in three --
 * and nothing makes it look again; iOS too kicks pending work again
 * (0x80bfafe8, after a power-up).  The context is marked as having work,
 * as for the first kick. */
int apple_sgx_render_rekick(struct apple_sgx *sgx)
{
	u32 *ctx = sgx->buf[B_R_CTX].cpu;
	int ret;

	if (sgx->boot_result != 1)
		return -ENODEV;
	WRITE_ONCE(ctx[0], 1);
	wmb();
	sgx->quiet = true;
	ret = sgx_send_cmd(sgx, SGX_CMD_TA, 0, 0, sgx->buf[B_R_CTX].va);
	sgx->quiet = false;
	return ret;
}

/* What the GPU was doing, for a render that did not finish. */
void apple_sgx_report(struct apple_sgx *sgx, const char *why)
{
	unsigned int n;

	if (!sgx->bufs_ready)
		return;
	dev_err(sgx->dev, "%s: r CCB write 0x%x read 0x%x, ctx0 0x%x, lockups %u, "
		"master BIF_INT_STAT 0x%08x BIF_FAULT 0x%08x\n", why,
		READ_ONCE(sgx->buf[B_R_CTL].cpu[0]), READ_ONCE(sgx->buf[B_R_CTL].cpu[1]),
		READ_ONCE(sgx->buf[B_R_CTX].cpu[0]),
		READ_ONCE(sgx->buf[B_HOST].cpu[HOST_UK_LOCKUPS]),
		sgx_read(sgx, SGX_MASTER_BIF_INT_STAT), sgx_read(sgx, SGX_MASTER_BIF_FAULT));
	for (n = 0; n < sgx->ncores; n++)
		dev_err(sgx->dev, "  core%u EVENT_STATUS 0x%08x STATUS2 0x%08x BIF_INT_STAT 0x%08x "
			"BIF_FAULT 0x%08x\n", n,
			sgx_read(sgx, SGX_CORE(n) + SGX_EVENT_STATUS),
			sgx_read(sgx, SGX_CORE(n) + SGX_EVENT_STATUS2),
			sgx_read(sgx, SGX_CORE(n) + SGX_BIF_INT_STAT),
			sgx_read(sgx, SGX_CORE(n) + SGX_BIF_FAULT));
}

/* "rkick PB DET CMD [CC]": one render (TA, then 3D) from memory put in place
 * through apple-sgx/mem.  PB = the parameter buffer descriptor (context word
 * 6), DET = the render target's "render details" (its two entries get the
 * context's address at +0x20 and +0xa4, as 0x80bf7d2a does), CMD = a TA
 * command (word 0 = its size) to copy into the render CCB.  Its completion
 * (+0x68/+0x6c, written when the TA is done) goes to scratch word 0 and is
 * waited for.  Quiet unless something fails. */
static int sgx_r_kick(struct apple_sgx *sgx, u32 pb, u32 det, u32 cmdva, u32 cc)
{
	u32 *scratch = sgx->buf[B_SCRATCH].cpu, *src, *d, got, seq;
	size_t avail;
	int ret;

	if (sgx->boot_result != 1)
		return -ENODEV;
	src = (u32 *)sgx_va_cpu(sgx, cmdva, &avail);
	if (!src || avail < SGX_R_CMD_MIN || src[0] > avail)
		return -EFAULT;
	d = (u32 *)sgx_va_cpu(sgx, det, &avail);
	if (!d || avail < 0xa8 || !sgx_va_cpu(sgx, pb, &avail))
		return -EFAULT;
	seq = ++sgx->r_seq ? sgx->r_seq : ++sgx->r_seq;
	WRITE_ONCE(scratch[0], 0);
	ret = apple_sgx_render_queue(sgx, src, src[0], pb, d, sgx->buf[B_SCRATCH].va,
				     seq, cc, NULL);
	if (ret)
		return ret;
	ret = read_poll_timeout(READ_ONCE, got, got == seq, 10, 500000, false, scratch[0]);
	if (ret)
		apple_sgx_report(sgx, "render not done");
	return ret;
}

/* ---- the 2D engine: blits and fills through the transfer queue ---------- */

/*
 * A transfer is the GPU's blit: the 3D pipe draws one quad whose texture is
 * the source, and the pixel back end writes the result.  Everything it needs
 * is built here; tools/sgx/tqgen.py is the same in Python and
 * docs/research/p105-gpu.md how each word was found.
 *
 *   code    GPU 0x1000    five tiny USSE programs; USE code base 10 is 0
 *   block   B_BLT_BLOCK   the end-of-tile PDS program, and per object a PDS
 *                         program with its data: pixel program + texture
 *   param   B_BLT_PARAM   at BIF_3D_REQ_BASE (1 MiB aligned): the background
 *                         object, the quad (and the overlay's), one region
 *                         header for the box
 *   command               0x140 bytes in the transfer CCB
 *
 * Surfaces are linear BGRA8888.  One job at a time: each is waited for.
 */
#define SGX_BLT_CODE_VA		0x00001000u
#define SGX_BLT_PROG_COPY	0x1400u		/* o0 = the sampled texel */
#define SGX_BLT_PROG_FILL	0x1500u		/* o0 = a constant */
#define SGX_BLT_PROG_BLEND	0x1600u		/* o0 = the texel over o0, by its alpha */
#define SGX_BLT_PROG_EOT0	0x1c00u
#define SGX_BLT_PROG_EOT1	0x1c40u
#define SGX_BLT_PROG_EMIT	0x1d40u		/* loads the six PBE words, emits */
#define SGX_BLT_BG_OFF		0x6000u		/* in the parameter page */
#define SGX_BLT_QUAD_OFF	0x6100u
#define SGX_BLT_QUAD2_OFF	0x6180u		/* the overlay's quad */
#define SGX_BLT_RGN_OFF		0x6200u
#define USSE_PHAS		0xfa44070000000000ull

/* The end-of-tile PDS program and its constants, and the per-object one
 * (DOUTU the pixel program, DOUTT the texture state), from the GL driver. */
static const u32 blt_pds_main[] = {
	0x9380000c, 0xcf800630, 0xcf800870, 0xf7700070, 0xcf086070, 0xc7606030,
	0xcf800a70, 0xf7700070, 0xcf0a6070, 0xc7606030, 0x07600b05, 0xaf000000,
	0x94800014, 0xcf0c8270, 0x8700c100, 0xcf800c70, 0xc70e6070, 0x100010e0,
	0x07018185, 0xaf000000, 0x07041185, 0xaf000000,
};
static const u32 blt_pds_const[] = {
	0xffff0000, 0x000000ff, 0x0000ff00, 0x000000ff, 0x0000ff00,
	0x00000100, 0x00020000, 0xfffeffff, 0x00000000, 0x00030000,
};
static const u32 blt_pds_tex[] = { 0x07000185, 0x07000c02, 0x07041004, 0xaf000000 };

/* LIMM: bank 0 temporaries, 1 outputs, 2 primary attributes */
static u64 usse_limm(unsigned int bank, unsigned int reg, u32 imm, bool end)
{
	u64 w = 0xfca0000000000000ull | (u64)(bank & 3) << 32 | (u64)(reg & 0x7f) << 21;

	w |= (u64)((imm >> 26) & 0x3f) << 44 | (u64)((imm >> 21) & 0x1f) << 36;
	w |= imm & 0x1fffff;
	return end ? w | 1ull << 50 : w;
}

static u32 blt_doutu(u32 va)	{ return (va / 8) << 4 | 0xa; }
static u32 blt_pds_ptr(u32 va, u32 flag) { return flag << 28 | (va - SGX_VA_BASE) >> 4; }
/* vertex coordinates: 16-bit fixed point, 4 fraction bits, 1024-px guard band */
static u32 blt_xy(u32 x, u32 y) { return (0x4000 + x * 16) << 16 | (0x4000 + y * 16); }

struct sgx_surf {		/* a rectangle of a linear BGRA8888 surface */
	u32 va;			/* its first pixel */
	u32 w, h, stride;	/* pixels */
};

/* the overlay's quad's ISP word: every transfer's, 0x01d80000, and bit 25,
 * blending, as sgx2d's translucent quads have it.  Without it the ISP keeps
 * only the front object at each pixel (it is a deferred renderer): the
 * overlay was shaded and the copy under it dropped. */
static unsigned int overlay_isp = 0x03d80000;
module_param(overlay_isp, uint, 0644);
MODULE_PARM_DESC(overlay_isp, "ISP word of the screen overlay's quad (0x03d80000)");

/* what a job with the overlay asks the microkernel to invalidate first
 * (SGX_CC_*).  Its buffer is written by the CPU between jobs; none was
 * needed so far -- the blends read back exact, presses showed at once */
static unsigned int overlay_cc;
module_param(overlay_cc, uint, 0644);
MODULE_PARM_DESC(overlay_cc, "cache control with each overlay job (8: data caches)");

/* A quad over the w x h box at x, y, its PDS program at pds; its vertices'
 * order is the texture's corners' (top-left, bottom-left, bottom-right,
 * top-right): a quarter turn anticlockwise puts the source's top-left at
 * the box's bottom-left, and so on round. */
static void blt_quad(u32 *q, u32 pds, u32 x, u32 y, u32 w, u32 h, unsigned int rot,
		     u32 isp)
{
	const u32 corner[4] = { blt_xy(x, y), blt_xy(x, y + h), blt_xy(x + w, y + h),
				blt_xy(x + w, y) };
	int i;

	q[0] = blt_pds_ptr(pds, 0);
	q[1] = 0x0801e000;
	q[2] = blt_pds_ptr(pds + 0x20, 1);
	q[6] = q[7] = q[8] = q[9] = 0x3f800000;
	q[11] = isp;
	q[12] = 0x4e504a30;
	q[13] = 2;
	for (i = 0; i < 4; i++) {
		q[15 + 2 * i] = corner[(i + rot) % 4];
		q[16 + 2 * i] = 0x3f800000;
	}
}

/* texture state for a linear BGRA source (from iOS sampling an IOSurface) */
static void blt_tex(u32 *t, const struct sgx_surf *s)
{
	t[0] = (s->stride / 4 - 2) << 16 | 0x0e90;
	t[1] = 0xcc000000 | (s->w - 1) << 12 | (s->h - 1);
	t[2] = s->va;
	t[3] = 0x10000000;
}

static void blt_put_prog(struct apple_sgx *sgx, u32 va, const u64 *p, int n)
{
	memcpy(sgx->blt_code + (va - SGX_BLT_CODE_VA) / 8, p, n * sizeof(*p));
}

/* The framebuffer simpledrm drives, from the device tree. */
int apple_sgx_fb_find(struct apple_sgx *sgx, struct resource *res)
{
	struct device_node *np, *mem;
	int ret;

	np = of_find_compatible_node(NULL, NULL, "simple-framebuffer");
	if (!np)
		return -ENODEV;
	mem = of_parse_phandle(np, "memory-region", 0);
	ret = of_address_to_resource(mem ? mem : np, 0, res);
	of_node_put(mem);
	if (!ret && (of_property_read_u32(np, "width", &sgx->fb_w) ||
		     of_property_read_u32(np, "height", &sgx->fb_h) ||
		     of_property_read_u32(np, "stride", &sgx->fb_stride)))
		ret = -EINVAL;
	of_node_put(np);
	sgx->fb_stride /= 4;
	return ret;
}

/* Once the buffers exist and before the microkernel starts (the MMU caches
 * are clean from its boot): the code page, the fixed programs, and the
 * framebuffer at GPU 0x90000000. */
static int sgx_blt_init(struct apple_sgx *sgx)
{
	u64 eot0[] = { USSE_PHAS, 0xf834800000000000ull };
	u64 eot1[] = { USSE_PHAS, usse_limm(0, 0, 0, false), usse_limm(0, 1, 0, false),
		       0xfb26000081200000ull, 0, 0, 0, 0,
		       USSE_PHAS, usse_limm(2, 1, 0, false), usse_limm(2, 2, 1, false),
		       usse_limm(2, 4, 2, false), usse_limm(2, 8, 3, true) };
	u64 copy[] = { USSE_PHAS, 0x50850009a0000000ull };
	/* SOP2, as sgx2d's pixel_blend: o0 = pa0 * a + o0 * (1 - a), a the
	 * texel's alpha (tools/sgx/programs.py) -- o0 being what the quad under
	 * it drew */
	u64 blend[] = { USSE_PHAS, 0x809482dd90000000ull };
	struct resource fb;
	size_t avail;
	int ret;

	if (sgx->blt_ready)
		return 0;
	ret = sgx_map_extra(sgx, SGX_BLT_CODE_VA, SGX_PAGE_SIZE);
	if (ret && ret != -EEXIST)
		return ret;
	sgx->blt_code = (u64 *)sgx_va_cpu(sgx, SGX_BLT_CODE_VA, &avail);
	if (!sgx->blt_code || avail < SGX_PAGE_SIZE)
		return -ENOMEM;
	memset(sgx->blt_code, 0, SGX_PAGE_SIZE);
	blt_put_prog(sgx, SGX_BLT_PROG_COPY, copy, ARRAY_SIZE(copy));
	blt_put_prog(sgx, SGX_BLT_PROG_BLEND, blend, ARRAY_SIZE(blend));
	blt_put_prog(sgx, SGX_BLT_PROG_EOT0, eot0, ARRAY_SIZE(eot0));
	blt_put_prog(sgx, SGX_BLT_PROG_EOT1, eot1, ARRAY_SIZE(eot1));

	ret = apple_sgx_fb_find(sgx, &fb);
	if (ret)
		dev_warn(sgx->dev, "no framebuffer for the 2D engine: %d\n", ret);
	else
		ret = apple_sgx_mmu_map(sgx, SGX_FB_VA, fb.start, resource_size(&fb), 0);
	sgx->fb_pa = fb.start;
	if (ret)
		sgx->fb_w = 0;
	else
		dev_info(sgx->dev, "2D engine: framebuffer %ux%u, %u px lines, at GPU 0x%08x\n",
			 sgx->fb_w, sgx->fb_h, sgx->fb_stride, SGX_FB_VA);
	sgx->blt_ready = true;
	return 0;
}

/* One job: src (or a fill colour, ABGR as the pixel program writes it)
 * onto dst, scaled -- turned rot quarter turns anticlockwise (DRM's sense);
 * over: the overlay blended over that, by its alpha, at its place in the
 * box, in the same job.  Builds the pieces and queues the command: *seq
 * is the job's, written to the scratch word when it is done (sgx_blt_run
 * waits).  Under blt_lock, with no job of the engine's still running.
 *
 * (The overlay is not blended over what the screen already has: the
 * background object, the one thing that reads dst, does not read it pixel
 * for pixel -- its triangle takes the texture's corners as the quad does,
 * a squeezed, sheared copy.  A copy or a fill covers it whole, so it never
 * showed.) */
static int __sgx_blt_submit(struct apple_sgx *sgx, const struct sgx_surf *src, u32 fill,
			    const struct sgx_surf *dst, unsigned int rot,
			    const struct apple_sgx_over *over, u32 *seqp)
{
	u32 *blk = sgx->buf[B_BLT_BLOCK].cpu, *par = sgx->buf[B_BLT_PARAM].cpu;
	u32 bva = sgx->buf[B_BLT_BLOCK].va, pva = sgx->buf[B_BLT_PARAM].va;
	u32 *ctl = sgx->buf[B_TQ_CTL].cpu, *ctx = sgx->buf[B_TQ_CTX].cpu;
	u32 *scratch = sgx->buf[B_SCRATCH].cpu, *bg, *q, *r, *c, wo, seq, size;
	u64 emit[11], fillp[2];
	int i, ret;

	if (sgx->boot_result != 1 || !sgx->blt_ready)
		return -ENODEV;
	if (!dst->w || !dst->h || dst->w > 2048 || dst->h > 2048)
		return -EINVAL;

	/* the pixel back end: linear BGRA, stride, size */
	emit[0] = USSE_PHAS;
	emit[1] = 0x488b0281a00c0000ull;
	emit[2] = 0xe9a30084a0000000ull;
	emit[3] = 0xf920000000000000ull;
	emit[4] = usse_limm(0, 0, 0x00110000, false);
	emit[5] = usse_limm(0, 1, dst->va, false);
	emit[6] = usse_limm(0, 2, dst->stride / 2 - 1, false);
	emit[7] = usse_limm(0, 3, 0, false);
	emit[8] = usse_limm(0, 4, 0, false);
	emit[9] = usse_limm(0, 5, (dst->h - 1) << 12 | (dst->w - 1), false);
	emit[10] = 0xfb24000003200082ull;
	blt_put_prog(sgx, SGX_BLT_PROG_EMIT, emit, ARRAY_SIZE(emit));
	if (!src) {
		fillp[0] = USSE_PHAS;
		fillp[1] = usse_limm(1, 0, fill, true);
		blt_put_prog(sgx, SGX_BLT_PROG_FILL, fillp, ARRAY_SIZE(fillp));
	}

	/* the PDS block */
	memset(blk, 0, 0x220);
	blk[0x00 / 4] = blt_doutu(SGX_BLT_PROG_EOT1);
	blk[0x08 / 4] = blt_doutu(SGX_BLT_PROG_EMIT);
	blk[0x10 / 4] = blt_doutu(SGX_BLT_PROG_EOT0);
	memcpy(&blk[0x1c / 4], blt_pds_const, sizeof(blt_pds_const));
	memcpy(&blk[0x50 / 4], blt_pds_main, sizeof(blt_pds_main));
	/* 0: the background (reads dst), 1: the quad, 2: the overlay */
	for (i = 0; i < (over ? 3 : 2); i++) {
		u32 *o = &blk[(0x100 + 0x60 * i) / 4];
		struct sgx_surf ov;

		o[0] = 0xaf000000;
		o[8] = blt_doutu(i == 0 ? SGX_BLT_PROG_COPY : i == 2 ? SGX_BLT_PROG_BLEND :
				 !src ? SGX_BLT_PROG_FILL : SGX_BLT_PROG_COPY);
		o[9] = 0xa;
		o[11] = 0xf800;
		if (i == 2) {
			ov = (struct sgx_surf){ .va = over->va, .w = over->w, .h = over->h,
						.stride = over->stride };
			blt_tex(&o[12], &ov);
		} else {
			blt_tex(&o[12], i && src ? src : dst);
		}
		memcpy(&o[16], blt_pds_tex, sizeof(blt_pds_tex));
	}

	/* the parameter page: background triangle over the box, the quad (or
	 * two), one region header */
	bg = &par[SGX_BLT_BG_OFF / 4];
	q = &par[SGX_BLT_QUAD_OFF / 4];
	r = &par[SGX_BLT_RGN_OFF / 4];
	memset(bg, 0, 0x220);
	bg[0] = blt_pds_ptr(bva + 0x100, 0);
	bg[1] = 0x0801e000;
	bg[2] = blt_pds_ptr(bva + 0x120, 1);
	bg[5] = bg[8] = bg[12] = bg[14] = bg[16] = 0x3f800000;
	bg[9] = 2;
	bg[11] = blt_xy(0, 0);
	bg[13] = blt_xy(0, 2 * dst->h);
	bg[15] = blt_xy(2 * dst->w, 0);
	blt_quad(q, bva + 0x160, 0, 0, dst->w, dst->h, rot, 0x01d80000);
	r[0] = 0x80000000;		/* last region */
	r[1] = 0x46400f03;		/* both triangles of the quad */
	r[2] = 0x0c000000 | SGX_BLT_QUAD_OFF >> 2 | 0xb;
	if (over) {			/* and the overlay's */
		blt_quad(&par[SGX_BLT_QUAD2_OFF / 4], bva + 0x1c0, over->x, over->y, over->dw,
			 over->dh, rot, overlay_isp);
		r[3] = 0x46400f03;
		r[4] = 0x0c000000 | SGX_BLT_QUAD2_OFF >> 2 | 0xb;
		r[5] = 0xc0000000;	/* end of the stream */
	} else {
		r[3] = 0xc0000000;
	}

	/* the command, as iOS places it (0x80bfd364): 16-bit offsets, and the
	 * last command before the end is stretched to reach it, so the next
	 * one starts at 0 */
	wo = READ_ONCE(ctl[0]);
	size = SGX_TQ_CMD_SIZE;
	if (SGX_TQ_CCB_SIZE - SGX_TQ_CMD_SIZE - wo < SGX_TQ_CMD_SIZE)
		size = SGX_TQ_CCB_SIZE - wo;
	if (((READ_ONCE(ctl[1]) + 0xffff - wo) & 0xffff) <= size)
		return -EBUSY;
	seq = ++sgx->blt_seq ? sgx->blt_seq : ++sgx->blt_seq;
	c = sgx->buf[B_TQ_CCB].cpu + wo / 4;
	memset(c, 0, size);
	c[0x00 / 4] = 0x02000000 | SGX_BLT_BG_OFF >> 4;	/* background object */
	c[0x04 / 4] = 0x300;
	c[0x08 / 4] = 0x3f800000;
	c[0x0c / 4] = 2;
	c[0x10 / 4] = SGX_BLT_RGN_OFF;			/* ISP_RGN_BASE */
	c[0x14 / 4] = 0x100;
	c[0x18 / 4] = pva;				/* BIF_3D_REQ_BASE */
	c[0x20 / 4] = 0x88;
	c[0x24 / 4] = bva;				/* end-of-tile PDS */
	c[0x28 / 4] = 5;
	c[0x2c / 4] = 0x4000;
	c[0x34 / 4] = ((dst->w - 1) / 32) << 16 | (dst->h - 1) / 32;	/* region box */
	c[0x38 / 4] = 0x80;
	c[0xa0 / 4] = size;
	c[0xac / 4] = sgx->buf[B_SCRATCH].va;		/* completion */
	c[0xb0 / 4] = seq;
	c[0x108 / 4] = 0x01800000;
	WRITE_ONCE(scratch[0], 0);
	wmb();
	WRITE_ONCE(ctl[0], (wo + size) & (SGX_TQ_CCB_SIZE - 1));
	WRITE_ONCE(ctx[0], 1);
	wmb();
	sgx->quiet = true;
	ret = sgx_send_cmd(sgx, SGX_CMD_TRANSFER, over ? overlay_cc : 0, 0,
			   sgx->buf[B_TQ_CTX].va);
	sgx->quiet = false;
	if (ret)
		return ret;
	sgx->blt_pending = seq;
	sgx->blt_since = jiffies;
	*seqp = seq;
	return 0;
}

/* How long a job may take: the microkernel runs it after the 3D render it
 * is busy with, and a render may take render_timeout_ms (2 s) before the
 * render node restarts it all.  fbcon, which cannot sleep, gives up after
 * 200 ms and draws on the CPU. */
static unsigned int blt_timeout_ms = 3000;
module_param(blt_timeout_ms, uint, 0644);
MODULE_PARM_DESC(blt_timeout_ms, "a 2D job (a copy onto the screen) not done after this puts the engine out of service until it is done");

/* The job queued last, if it is done now -- even one that ran out of time:
 * the engine is back then; one past its time takes the engine out of
 * service until it is done after all, or the microkernel is started again.
 * Under blt_lock. */
static void sgx_blt_reap(struct apple_sgx *sgx)
{
	u32 *scratch = sgx->buf[B_SCRATCH].cpu;

	if (!sgx->blt_pending)
		return;
	if (READ_ONCE(scratch[0]) == sgx->blt_pending) {
		if (sgx->blt_broken)
			dev_info(sgx->dev, "2D job %u done after all: the engine is back\n",
				 sgx->blt_pending);
		sgx->blt_pending = 0;
		sgx->blt_broken = false;
	} else if (!sgx->blt_broken &&
		   time_after(jiffies, sgx->blt_since + msecs_to_jiffies(blt_timeout_ms))) {
		sgx->blt_broken = true;
		dev_err(sgx->dev, "2D job %u not done after %u ms: completion 0x%08x, tq read "
			"0x%x, BIF_FAULT core0 0x%08x master 0x%08x, lockups %u\n",
			sgx->blt_pending, blt_timeout_ms, READ_ONCE(scratch[0]),
			READ_ONCE(sgx->buf[B_TQ_CTL].cpu[1]),
			sgx_read(sgx, SGX_CORE(0) + SGX_BIF_FAULT),
			sgx_read(sgx, SGX_MASTER_BIF_FAULT),
			READ_ONCE(sgx->buf[B_HOST].cpu[HOST_UK_LOCKUPS]));
	}
}

/* Until the engine has no job running, sleeping: 0, or -EIO when it is out
 * of service.  What a caller does before memory a job may read goes (the
 * render node's screen: a framebuffer or the overlay let go). */
int apple_sgx_blt_sync(struct apple_sgx *sgx)
{
	unsigned long flags;
	int ret;

	for (;;) {
		spin_lock_irqsave(&sgx->blt_lock, flags);
		sgx_blt_reap(sgx);
		ret = sgx->blt_broken ? -EIO : sgx->blt_pending ? -EAGAIN : 0;
		spin_unlock_irqrestore(&sgx->blt_lock, flags);
		if (ret != -EAGAIN)
			return ret;
		usleep_range(100, 300);
	}
}

/* One job at a time, from any context, the job before waited for -- by a
 * caller that may sleep, sleeping, interrupts on.  It used to spin with them
 * off for as long as the job took, 200 ms at most: a copy queued behind a
 * long render of dEQP's took longer, and that put the engine out of service
 * for good, the screen frozen.  BLT_ASYNC (the render node's copies onto
 * the screen) returns once the job is queued: the X server goes on drawing
 * while the GPU copies.  BLT_SYNC waits for it, sleeping (debugfs);
 * BLT_ATOMIC (fbcon) spins for it, 200 ms at most, and does not wait for
 * another's: -EBUSY, and fbcon draws on the CPU. */
enum sgx_blt_wait { BLT_ATOMIC, BLT_SYNC, BLT_ASYNC };

static int sgx_blt_run(struct apple_sgx *sgx, const struct sgx_surf *src, u32 fill,
		       const struct sgx_surf *dst, unsigned int rot,
		       const struct apple_sgx_over *over, enum sgx_blt_wait wait)
{
	u32 *scratch = sgx->buf[B_SCRATCH].cpu;
	unsigned long flags;
	u32 seq = 0, got;
	bool raced;
	int ret;

	do {
		if (wait != BLT_ATOMIC) {
			ret = apple_sgx_blt_sync(sgx);
			if (ret)
				return ret;
		}
		spin_lock_irqsave(&sgx->blt_lock, flags);
		sgx_blt_reap(sgx);
		raced = !sgx->blt_broken && sgx->blt_pending;
		ret = (sgx->blt_broken || sgx->suspended) ? -EIO : raced ? -EBUSY :
		      __sgx_blt_submit(sgx, src, fill, dst, rot, over, &seq);
		spin_unlock_irqrestore(&sgx->blt_lock, flags);
		/* (another's job got in between: wait for it too) */
	} while (raced && wait != BLT_ATOMIC);
	if (ret || wait == BLT_ASYNC)
		return ret;
	if (wait == BLT_SYNC)
		return apple_sgx_blt_sync(sgx);
	ret = read_poll_timeout_atomic(READ_ONCE, got, got == seq, 1, 200000, false, scratch[0]);
	spin_lock_irqsave(&sgx->blt_lock, flags);
	sgx_blt_reap(sgx);
	if (ret && sgx->blt_pending == seq && !sgx->blt_broken) {
		sgx->blt_broken = true;
		dev_err(sgx->dev, "2D job %u (fbcon's) not done after 200 ms: completion 0x%08x\n",
			seq, got);
	}
	spin_unlock_irqrestore(&sgx->blt_lock, flags);
	return ret;
}

static bool sgx_fb_rect_ok(struct apple_sgx *sgx, u32 x, u32 y, u32 w, u32 h)
{
	return sgx->fb_w && w && h && x < sgx->fb_w && y < sgx->fb_h &&
	       w <= sgx->fb_w - x && h <= sgx->fb_h - y;
}

static void sgx_fb_surf(struct apple_sgx *sgx, struct sgx_surf *s, u32 x, u32 y,
			u32 w, u32 h)
{
	s->va = SGX_FB_VA + (y * sgx->fb_stride + x) * 4;
	s->w = w;
	s->h = h;
	s->stride = sgx->fb_stride;
}

/* "fill X Y W H ARGB" on the framebuffer */
static int sgx_fb_fill(struct apple_sgx *sgx, u32 x, u32 y, u32 w, u32 h, u32 argb,
		       enum sgx_blt_wait wait)
{
	struct sgx_surf d;

	if (!sgx_fb_rect_ok(sgx, x, y, w, h))
		return -EINVAL;
	sgx_fb_surf(sgx, &d, x, y, w, h);
	/* the pixel program's output is ABGR */
	return sgx_blt_run(sgx, NULL, (argb & 0xff00ff00) | (argb & 0xff) << 16 |
			   (argb >> 16 & 0xff), &d, 0, NULL, wait);
}

/* "copy SX SY DX DY W H" within the framebuffer */
static int sgx_fb_copy(struct apple_sgx *sgx, u32 sx, u32 sy, u32 dx, u32 dy, u32 w, u32 h,
		       enum sgx_blt_wait wait)
{
	struct sgx_surf s, d;

	if (!sgx_fb_rect_ok(sgx, sx, sy, w, h) || !sgx_fb_rect_ok(sgx, dx, dy, w, h))
		return -EINVAL;
	sgx_fb_surf(sgx, &s, sx, sy, w, h);
	sgx_fb_surf(sgx, &d, dx, dy, w, h);
	return sgx_blt_run(sgx, &s, 0, &d, 0, NULL, wait);
}

/* The render node's screen (apple_sgx_kms.c): a w x h rectangle of a
 * linear BGRA surface -- va its first pixel, stride in pixels -- onto the
 * screen at x, y, turned rot quarter turns anticlockwise (h x w on the
 * screen for an odd number).  Queued, once the copy before is done: the
 * surface must stay until apple_sgx_blt_sync() says so. */
int apple_sgx_fb_show(struct apple_sgx *sgx, u32 va, u32 stride, u32 w, u32 h, u32 x, u32 y,
		      unsigned int rot, const struct apple_sgx_over *over)
{
	struct sgx_surf s = { .va = va, .w = w, .h = h, .stride = stride }, d;

	if (rot & 1)
		swap(w, h);
	if (!sgx_fb_rect_ok(sgx, x, y, w, h))
		return -EINVAL;
	if (over && (!over->dw || !over->dh || over->x + over->dw > w || over->y + over->dh > h))
		return -EINVAL;
	sgx_fb_surf(sgx, &d, x, y, w, h);
	return sgx_blt_run(sgx, &s, 0, &d, rot & 3, over, BLT_ASYNC);
}

/* fbcon moves rectangles over themselves.  Up the screen is one job (see
 * fast_scroll); otherwise the move goes in bands no taller -- or wider --
 * than the distance, in the order that never reads a written band. */
static int sgx_fb_copy_safe(struct apple_sgx *sgx, u32 sx, u32 sy, u32 dx, u32 dy,
			    u32 w, u32 h)
{
	bool overlap = sx < dx + w && dx < sx + w && sy < dy + h && dy < sy + h;
	u32 d, i, n;
	int ret = 0;

	if (!overlap || (fast_scroll && dx == sx && dy < sy))
		return sgx_fb_copy(sgx, sx, sy, dx, dy, w, h, BLT_ATOMIC);
	if (dy != sy) {
		d = dy > sy ? dy - sy : sy - dy;
		n = DIV_ROUND_UP(h, d);
		for (i = 0; i < n && !ret; i++) {
			u32 k = dy > sy ? n - 1 - i : i;	/* down: last band first */
			u32 y = k * d, bh = min(d, h - y);

			ret = sgx_fb_copy(sgx, sx, sy + y, dx, dy + y, w, bh, BLT_ATOMIC);
		}
		return ret;
	}
	d = dx > sx ? dx - sx : sx - dx;
	n = DIV_ROUND_UP(w, d);
	for (i = 0; i < n && !ret; i++) {
		u32 k = dx > sx ? n - 1 - i : i;		/* right: last band first */
		u32 x = k * d, bw = min(d, w - x);

		ret = sgx_fb_copy(sgx, sx + x, sy, dx + x, dy, bw, h, BLT_ATOMIC);
	}
	return ret;
}

/* fbcon on the GPU: the framebuffer driver's operations, with fills and
 * copies replaced; whatever the engine cannot do goes back to its (CPU)
 * versions.  Only a driver that draws straight into the boot framebuffer
 * qualifies (simplefb did).  simpledrm's fbdev draws into a shadow in system
 * memory (smem_start 0) that it copies out itself, so with it fbcon stays on
 * the CPU and this hook is not set. */
#if IS_BUILTIN(CONFIG_DRM_APPLE_SGX)
extern struct fb_info *registered_fb[FB_MAX];	/* fbmem.c, not exported */
#endif
static struct apple_sgx *sgx_fbcon;
static struct fb_ops sgx_fbcon_ops;
static const struct fb_ops *sgx_fbcon_cpu;

static void sgx_fbcon_fillrect(struct fb_info *info, const struct fb_fillrect *r)
{
	u32 c = r->color;

	if (info->fix.visual == FB_VISUAL_TRUECOLOR || info->fix.visual == FB_VISUAL_DIRECTCOLOR)
		c = ((u32 *)info->pseudo_palette)[r->color];
	if (r->rop != ROP_COPY ||
	    sgx_fb_fill(sgx_fbcon, r->dx, r->dy, r->width, r->height, c, BLT_ATOMIC))
		sgx_fbcon_cpu->fb_fillrect(info, r);
}

static void sgx_fbcon_copyarea(struct fb_info *info, const struct fb_copyarea *a)
{
	/* glyphs the CPU drew must be in memory before the GPU reads them */
	wmb();
	if (sgx_fb_copy_safe(sgx_fbcon, a->sx, a->sy, a->dx, a->dy, a->width, a->height))
		sgx_fbcon_cpu->fb_copyarea(info, a);
}

static void sgx_fbcon_hook(struct apple_sgx *sgx)
{
#if IS_BUILTIN(CONFIG_DRM_APPLE_SGX)
	struct fb_info *info = registered_fb[0];
#else
	/* (fbmem.c's table is not exported: a module leaves fbcon on the CPU) */
	struct fb_info *info = NULL;
#endif

	if (sgx->fb_hooked || !sgx->fb_w || !info)
		return;
	if (info->fix.smem_start != sgx->fb_pa) {
		dev_info(sgx->dev, "fbcon: %s does not draw into the boot framebuffer; fills and copies stay on the CPU\n",
			 info->fix.id);
		return;
	}
	sgx_fbcon_cpu = info->fbops;
	sgx_fbcon_ops = *info->fbops;
	sgx_fbcon_ops.fb_fillrect = sgx_fbcon_fillrect;
	sgx_fbcon_ops.fb_copyarea = sgx_fbcon_copyarea;
	sgx_fbcon = sgx;
	console_lock();
	info->fbops = &sgx_fbcon_ops;
	info->flags |= FBINFO_HWACCEL_COPYAREA | FBINFO_HWACCEL_FILLRECT;
	/* fbcon picks its scroll mode on a switch: copies instead of redraws */
	if (vc_cons[fg_console].d)
		redraw_screen(vc_cons[fg_console].d, 0);
	console_unlock();
	sgx->fb_hooked = true;
	dev_info(sgx->dev, "fbcon: fills and copies on the GPU\n");
}

/* "bench N": N fills of 64x64 in the top-left corner, timed */
static int sgx_fb_bench(struct apple_sgx *sgx, u32 n)
{
	ktime_t t0 = ktime_get();
	s64 us;
	u32 i;
	int ret = 0;

	for (i = 0; i < n && !ret; i++)
		ret = sgx_fb_fill(sgx, 0, 0, 64, 64, 0xff000000 | (i * 0x0a1f3d), BLT_SYNC);
	us = ktime_us_delta(ktime_get(), t0);
	dev_info(sgx->dev, "bench: %u of %u fills done in %lld us (%lld us each)%s\n",
		 ret ? i - 1 : i, n, us, i ? div_s64(us, i) : 0, ret ? ", stopped on an error" : "");
	return ret;
}

/* ---- debugfs -------------------------------------------------------------- */

static const struct {
	u32 off;
	const char *name;
} sgx_master_regs[] = {
	{ SGX_MASTER_CORE,		"MASTER_CORE" },
	{ SGX_MASTER_CLKGATECTL,	"MASTER_CLKGATECTL" },
	{ SGX_MASTER_CLKGATESTATUS,	"MASTER_CLKGATESTATUS" },
	{ SGX_MASTER_CORE_ID,		"MASTER_CORE_ID" },
	{ SGX_MASTER_CORE_REVISION,	"MASTER_CORE_REVISION" },
	{ SGX_MASTER_CLKGATECTL2,	"MASTER_CLKGATECTL2" },
	{ SGX_MASTER_CLKGATESTATUS2,	"MASTER_CLKGATESTATUS2" },
	{ SGX_MASTER_SOFT_RESET,	"MASTER_SOFT_RESET" },
	{ SGX_MASTER_EVENT_STATUS,	"MASTER_EVENT_STATUS" },
	{ SGX_MASTER_EVENT_STATUS2,	"MASTER_EVENT_STATUS2" },
	{ SGX_MASTER_BIF_CTRL,		"MASTER_BIF_CTRL" },
	{ SGX_MASTER_BIF_INT_STAT,	"MASTER_BIF_INT_STAT" },
	{ SGX_MASTER_BIF_FAULT,		"MASTER_BIF_FAULT" },
	{ SGX_MASTER_BIF_MEM_REQ_STAT,	"MASTER_BIF_MEM_REQ_STAT" },
	{ SGX_MASTER_SLC_CTRL,		"MASTER_SLC_CTRL" },
	{ SGX_MASTER_SLC_CTRL_BYPASS,	"MASTER_SLC_CTRL_BYPASS" },
}, sgx_core_regs[] = {
	{ SGX_CLKGATECTL,		"CLKGATECTL" },
	{ SGX_CLKGATECTL2,		"CLKGATECTL2" },
	{ SGX_CLKGATESTATUS,		"CLKGATESTATUS" },
	{ SGX_CORE_ID,			"CORE_ID" },
	{ SGX_CORE_REVISION,		"CORE_REVISION" },
	{ SGX_SOFT_RESET,		"SOFT_RESET" },
	{ SGX_EVENT_STATUS,		"EVENT_STATUS" },
	{ SGX_EVENT_STATUS2,		"EVENT_STATUS2" },
	{ SGX_BIF_CTRL,			"BIF_CTRL" },
	{ SGX_BIF_INT_STAT,		"BIF_INT_STAT" },
	{ SGX_BIF_FAULT,		"BIF_FAULT" },
	{ SGX_BIF_MEM_REQ_STAT,		"BIF_MEM_REQ_STAT" },
};

static int sgx_regs_show(struct seq_file *s, void *unused)
{
	struct apple_sgx *sgx = s->private;
	unsigned int i, n;

	mutex_lock(&sgx->lock);
	if (!sgx->powered) {
		seq_printf(s, "switched off: the microkernel did not start (%d)\n",
			   sgx->boot_result);
		mutex_unlock(&sgx->lock);
		return 0;
	}
	for (i = 0; i < ARRAY_SIZE(sgx_master_regs); i++)
		seq_printf(s, "+0x%05x  %-24s 0x%08x\n", sgx_master_regs[i].off,
			   sgx_master_regs[i].name,
			   sgx_read(sgx, sgx_master_regs[i].off));
	for (n = 0; n < sgx->ncores; n++)
		for (i = 0; i < ARRAY_SIZE(sgx_core_regs); i++) {
			u32 off = SGX_CORE(n) + sgx_core_regs[i].off;

			seq_printf(s, "+0x%05x  core%u %-18s 0x%08x\n", off, n,
				   sgx_core_regs[i].name, sgx_read(sgx, off));
		}
	if (sgx->bufs_ready) {
		static const struct { u8 w; const char *name; } hw[] = {
			{ HOST_INIT_STATUS, "init status" },
			{ HOST_POWER_STATUS, "power status" },
			{ HOST_CLEANUP_STATUS, "cleanup status" },
			{ HOST_UK_LOCKUPS, "ukernel lockups" },
			{ HOST_UK_TIMER_CLOCK, "ukernel timer clock" },
			{ HOST_INTERRUPT_FLAGS, "interrupt flags" },
			{ HOST_INTERRUPT_CLEAR, "interrupt clear" },
			{ HOST_TIME_WRAPS, "time wraps" },
			{ HOST_ASSERT_FAIL, "assert fail" },
		};
		u32 *host = sgx->buf[B_HOST].cpu, *ctl = sgx->buf[B_758].cpu;

		seq_printf(s, "page directory pa %pad\n", &sgx->pd_dma);
		for (i = 0; i < ARRAY_SIZE(hw); i++)
			seq_printf(s, "host +0x%02x %-20s 0x%08x\n", hw[i].w * 4,
				   hw[i].name, READ_ONCE(host[hw[i].w]));
		seq_printf(s, "CCB write %u read %u, kicker %u\n",
			   READ_ONCE(ctl[0]), READ_ONCE(ctl[1]),
			   READ_ONCE(sgx->buf[B_KICKER].cpu[0]));
		seq_printf(s, "tq CCB write 0x%x read 0x%x; scratch 0x%08x 0x%08x\n",
			   READ_ONCE(sgx->buf[B_TQ_CTL].cpu[0]),
			   READ_ONCE(sgx->buf[B_TQ_CTL].cpu[1]),
			   READ_ONCE(sgx->buf[B_SCRATCH].cpu[0]),
			   READ_ONCE(sgx->buf[B_SCRATCH].cpu[1]));
		seq_printf(s, "r CCB write 0x%x read 0x%x; r ctx 0x%08x word0 0x%x; renders %u\n",
			   READ_ONCE(sgx->buf[B_R_CTL].cpu[0]),
			   READ_ONCE(sgx->buf[B_R_CTL].cpu[1]),
			   sgx->buf[B_R_CTX].va, READ_ONCE(sgx->buf[B_R_CTX].cpu[0]),
			   sgx->r_seq);
		for (i = 0; i < B_NUM; i++)
			seq_printf(s, "buffer %-10s va 0x%08x pa %pad size 0x%zx\n",
				   sgx_buf_descs[i].name, sgx->buf[i].va,
				   &sgx->buf[i].dma, sgx->buf[i].size);
		for (i = 0; i < sgx->nextra; i++)
			seq_printf(s, "mapped            va 0x%08x pa %pad size 0x%zx\n",
				   sgx->extra[i].va, &sgx->extra[i].dma, sgx->extra[i].size);
	}
	seq_printf(s, "interrupt %d: %s, %u handled, %u unhandled; events master 0x%08x core0 0x%08x core1 0x%08x; host interrupt flags 0x%08x\n",
		   sgx->irq, sgx->irq_on ? "on" : "off", sgx->irq_count,
		   sgx->irq_unhandled, sgx->irq_events_master, sgx->irq_events[0],
		   sgx->irq_events[1], sgx->irq_host_flags);
	seq_printf(s, "microkernel: %s (%d)\n",
		   sgx->boot_result == 1 ? "up" :
		   sgx->boot_result ? "failed" : "not started", sgx->boot_result);
	mutex_unlock(&sgx->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sgx_regs);

/* Any write starts the microkernel, from a reset GPU each time. */
/* Start (or restart) the microkernel; sgx->lock held.  The 2D engine is out
 * of service meanwhile -- fbcon draws with the CPU. */
static int sgx_boot(struct apple_sgx *sgx)
{
	unsigned long flags;
	int ret;

	/* Every way to a microkernel start comes here (autoboot, the render
	 * node's first open, a restart after a hang, debugfs): a GPU without
	 * one stays as it is, its 2D engine and renders refused. */
	if (sgx->var->bringup) {
		spin_lock_irqsave(&sgx->blt_lock, flags);
		sgx->boot_result = -ENODEV;
		spin_unlock_irqrestore(&sgx->blt_lock, flags);
		dev_info(sgx->dev, "no microkernel for the %s: not started\n", sgx->var->gpu);
		return -ENODEV;
	}

	spin_lock_irqsave(&sgx->blt_lock, flags);
	sgx->boot_result = 0;
	spin_unlock_irqrestore(&sgx->blt_lock, flags);
	ret = sgx_boot_ukernel(sgx);
	spin_lock_irqsave(&sgx->blt_lock, flags);
	sgx->boot_result = ret ? ret : 1;
	if (!ret)
		sgx->suspended = false;
	sgx->boots++;
	sgx->blt_broken = false;
	sgx->blt_pending = 0;
	spin_unlock_irqrestore(&sgx->blt_lock, flags);
	if (ret && !sgx->bufs_ready)
		sgx_power_off(sgx);	/* never started: nothing is using it */
	if (!ret && fbcon_gpu)
		sgx_fbcon_hook(sgx);
	return ret;
}

static void sgx_boot_work(struct work_struct *work)
{
	struct apple_sgx *sgx = container_of(work, struct apple_sgx, boot_work);
	int ret;

	mutex_lock(&sgx->lock);
	ret = sgx_boot(sgx);
	mutex_unlock(&sgx->lock);
	if (ret)
		dev_err(sgx->dev, "microkernel did not start: %d\n", ret);
}

bool apple_sgx_up(struct apple_sgx *sgx)
{
	return READ_ONCE(sgx->boot_result) == 1;
}

/* A new start of the microkernel, from a reset GPU: every queue empty, every
 * mapping kept.  For the render node, after a render that never ended. */
int apple_sgx_restart(struct apple_sgx *sgx)
{
	int ret;

	mutex_lock(&sgx->lock);
	ret = sgx_boot(sgx);
	mutex_unlock(&sgx->lock);
	return ret;
}

/*
 * The first client's start of the microkernel.  With autoboot off, the first
 * client starts it.  So does the first client after an autoboot that found no
 * firmware: a built-in driver probes before the root filesystem, where the
 * firmware is, is mounted.  (Not under other clients: a boot rebuilds the
 * queues.)
 *
 * The check and the start are one step under sgx->lock: two clients opening
 * at once would otherwise both see the microkernel down and both start it,
 * and the second start would reset the GPU under the first.
 */
void apple_sgx_start(struct apple_sgx *sgx)
{
	mutex_lock(&sgx->lock);
	if (sgx->boot_result == 0 ||
	    (sgx->boot_result == -ENOENT && !apple_sgx_drm_busy(sgx)))
		sgx_boot(sgx);
	mutex_unlock(&sgx->lock);
}

/* A boot from debugfs would pull the queues out from under the render
 * node's clients. */
static ssize_t sgx_boot_write(struct file *file, const char __user *ubuf,
			      size_t len, loff_t *ppos)
{
	struct apple_sgx *sgx = file->private_data;
	int ret;

	mutex_lock(&sgx->lock);
	ret = apple_sgx_drm_busy(sgx) ? -EBUSY : sgx_boot(sgx);
	mutex_unlock(&sgx->lock);
	return ret ? ret : len;
}

static const struct file_operations sgx_boot_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = sgx_boot_write,
	.llseek = noop_llseek,
};

/* Commands that need nothing but the microkernel itself (those that touch
 * the queues or the address map are refused while the render node is open):
 *   "hwperf N"   SETHWPERFSTATUS with status N (0 = counters off)
 *   "power N"    POWER: 1 power off, 2 idle, 3 resume (after idle)
 *   "tq F [V]"   a transfer with flags F and no work but two writes of V
 *   "map VA SZ"  memory at GPU address VA (see apple-sgx/mem)
 *   "tqkick"     send the transfer command placed at the transfer CCB
 *   "rkick PB DET CMD [CC]"  one render (see sgx_r_kick)
 * and the 2D engine, on the framebuffer:
 *   "fill X Y W H ARGB", "copy SX SY DX DY W H", "bench N" (N timed fills),
 *   "fbcon" (put fbcon's fills and copies on the GPU from now on) */
static ssize_t sgx_cmd_write(struct file *file, const char __user *ubuf,
			     size_t len, loff_t *ppos)
{
	struct apple_sgx *sgx = file->private_data;
	char buf[96], word[8];
	u32 arg = 0, arg2 = 0x1234, a[4] = { 0 };
	int ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;
	if (sscanf(buf, "%7s %i %i %i %i %i %i", word, &arg, &arg2,
		   &a[0], &a[1], &a[2], &a[3]) < 1)
		return -EINVAL;

	mutex_lock(&sgx->lock);
	if (apple_sgx_drm_busy(sgx) &&
	    (!strcmp(word, "power") || !strcmp(word, "tq") || !strcmp(word, "tqkick") ||
	     !strcmp(word, "rkick") || !strcmp(word, "map")))
		ret = -EBUSY;	/* the render node has clients */
	else if (!strcmp(word, "hwperf"))
		ret = sgx_send_cmd(sgx, SGX_CMD_HWPERF, 0, arg, 0);
	else if (!strcmp(word, "power"))
		ret = sgx_power_cmd(sgx, arg);
	else if ((!strcmp(word, "tq") || !strcmp(word, "tqkick")) && sgx->fb_hooked)
		ret = -EBUSY;	/* the transfer queue belongs to fbcon now */
	else if (!strcmp(word, "tq"))
		ret = sgx_tq_cmd(sgx, arg, arg2);
	else if (!strcmp(word, "map"))
		ret = sgx_map_extra(sgx, arg, arg2);
	else if (!strcmp(word, "tqkick"))
		ret = sgx_tq_kick(sgx);
	else if (!strcmp(word, "rkick"))
		ret = sgx_r_kick(sgx, arg, arg2, a[0], a[1]);
	else if (!strcmp(word, "fill"))
		ret = sgx_fb_fill(sgx, arg, arg2, a[0], a[1], a[2], BLT_SYNC);
	else if (!strcmp(word, "copy"))
		ret = sgx_fb_copy(sgx, arg, arg2, a[0], a[1], a[2], a[3], BLT_SYNC);
	else if (!strcmp(word, "bench"))
		ret = sgx_fb_bench(sgx, arg);
	else if (!strcmp(word, "fbcon")) {
		ret = sgx->boot_result == 1 ? 0 : -ENODEV;
		if (!ret)
			sgx_fbcon_hook(sgx);
	}
	else
		ret = -EINVAL;
	mutex_unlock(&sgx->lock);
	return ret ? ret : len;
}

static const struct file_operations sgx_cmd_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = sgx_cmd_write,
	.llseek = noop_llseek,
};

/* ---- the A6X's SGX554MP4: identified, initialised on request ------------- */

/*
 * The S5L8955X's GPU is not one this driver can run: no microkernel, and
 * its CORE_ID never seen.  At probe it is powered and identified from the
 * master's bank alone -- the one bank that answers before anything is
 * written -- and the driver stays bound with no core bank open, debugfs
 * apple-sgx/regs showing the master.  Going further is asked for, a step
 * at a time, so that each step's log can be read before the next is
 * tried (a read of a bank that does not answer hangs the bus):
 *
 *   echo init > apple-sgx/a6x        initSGX's clocks, reset and system-
 *                                    level cache (iOS's first start), then
 *                                    each core's ID and revision
 *   echo init-again > apple-sgx/a6x  the same as iOS's way back from a
 *                                    power state: the cores reset too
 *   echo screen > apple-sgx/a6x      the render node and KMS (no 2D
 *                                    engine: a screen only where the
 *                                    display controller can be pointed)
 *
 * a6x_init=1 runs "init" then "screen" at probe.
 */
static bool a6x_init;
module_param(a6x_init, bool, 0444);
MODULE_PARM_DESC(a6x_init,
		 "S5L8955X (A6X): at probe, after identifying the SGX554, initialise it, read every core and register the screen (default off: identify only; debugfs apple-sgx/a6x by steps)");

static unsigned int a6x_cores;
module_param(a6x_cores, uint, 0444);
MODULE_PARM_DESC(a6x_cores,
		 "S5L8955X: cores to initialise and read (default 0: MASTER_CORE_ID's count, used only if it is 4)");

/* (no console line is sure to get out over USB if the next read hangs
 * the bus: a moment for it) */
static void sgx_a6x_say(void)
{
	msleep(50);
}

/* The master's bank, as found: no write before.  -ENODEV: no answer. */
static int sgx_a6x_identify(struct apple_sgx *sgx, struct resource *res)
{
	struct device *dev = sgx->dev;
	u32 id, rev, field;

	dev_dbg(dev, "%s: powered (GFX_SYS, GFX); reading MASTER_CORE_ID at %pa + 0x%x\n",
		sgx->var->gpu, &res->start, SGX_MASTER_CORE_ID);
	id = sgx_read(sgx, SGX_MASTER_CORE_ID);
	if (!id || id == ~0u) {
		dev_err(dev, "MASTER_CORE_ID 0x%08x: the master does not answer -- not powered?\n",
			id);
		return -ENODEV;
	}
	rev = sgx_read(sgx, SGX_MASTER_CORE_REVISION);
	field = SGX_CORE_ID_CORES(id);
	sgx->core_id = id;
	sgx->core_rev = rev;
	dev_info(dev, "MASTER_CORE_ID 0x%08x: ID 0x%04x, cores field %u (%u core(s) as SGXDriver554 counts, %u as SGXDriver543 does); MASTER_CORE_REVISION 0x%08x (%u.%u.%u)\n",
		 id, SGX_CORE_ID_ID(id), field, field + 1, field, rev,
		 (rev >> 16) & 0xff, (rev >> 8) & 0xff, rev & 0xff);
	dev_info(dev, "as left: MASTER_CORE 0x%08x CLKGATECTL 0x%08x CLKGATESTATUS 0x%08x CLKGATECTL2 0x%08x CLKGATESTATUS2 0x%08x SOFT_RESET 0x%08x\n",
		 sgx_read(sgx, SGX_MASTER_CORE), sgx_read(sgx, SGX_MASTER_CLKGATECTL),
		 sgx_read(sgx, SGX_MASTER_CLKGATESTATUS), sgx_read(sgx, SGX_MASTER_CLKGATECTL2),
		 sgx_read(sgx, SGX_MASTER_CLKGATESTATUS2), sgx_read(sgx, SGX_MASTER_SOFT_RESET));
	if (SGX_CORE_ID_ID(id) == SGX_ID_543)
		dev_warn(dev, "an SGX543's ID: not the SGX554 iOS 10 runs here\n");
	return 0;
}

/* initSGX's register part (sgx_a6x), then every core read back.  Under
 * sgx->lock. */
static int sgx_a6x_init(struct apple_sgx *sgx, bool again)
{
	struct device *dev = sgx->dev;
	u32 id = sgx->core_id, rev = sgx->core_rev, cid, crev, cst;
	unsigned int n;
	unsigned int cores = SGX_CORE_ID_CORES(id) + (sgx->var->cores_less_one ? 1 : 0);

	if (clock_mode != 1) {
		dev_err(dev, "the %s is brought up with clock_mode=1 only\n", sgx->var->gpu);
		return -EINVAL;
	}
	if (a6x_cores) {
		cores = a6x_cores;
	} else if (cores != 4) {
		dev_err(dev, "MASTER_CORE_ID 0x%08x counts %u core(s), not the four SGXDriver554 sets up: not initialised (a6x_cores=N to go on)\n",
			id, cores);
		return -ENODEV;
	}
	if (cores > SGX_MAX_CORES || SGX_CORE(cores) > sgx->size) {
		dev_err(dev, "%u cores do not fit the register window (0x%llx)\n",
			cores, (unsigned long long)sgx->size);
		return -EINVAL;
	}

	sgx->ncores = cores;
	dev_info(dev, "initialising the %s as SGXDriver554's initSGX does%s: %u cores, MASTER_CORE 0x%02x, SLC_CTRL 0x%08x\n",
		 sgx->var->gpu, again ? " on its way back from a power state (cores reset)" : "",
		 cores, (cores - 1) | (cores - 1) << 4, sgx->var->slc_ctrl);
	sgx_a6x_say();
	sgx_init(sgx, again);
	dev_info(dev, "master: CORE 0x%08x CLKGATECTL 0x%08x CLKGATESTATUS 0x%08x CLKGATECTL2 0x%08x CLKGATESTATUS2 0x%08x SOFT_RESET 0x%08x SLC_CTRL 0x%08x BYPASS 0x%08x\n",
		 sgx_read(sgx, SGX_MASTER_CORE), sgx_read(sgx, SGX_MASTER_CLKGATECTL),
		 sgx_read(sgx, SGX_MASTER_CLKGATESTATUS), sgx_read(sgx, SGX_MASTER_CLKGATECTL2),
		 sgx_read(sgx, SGX_MASTER_CLKGATESTATUS2), sgx_read(sgx, SGX_MASTER_SOFT_RESET),
		 sgx_read(sgx, SGX_MASTER_SLC_CTRL), sgx_read(sgx, SGX_MASTER_SLC_CTRL_BYPASS));

	/* The cores' banks, one at a time, each announced first.  One that
	 * does not answer as the master does stops it there: the banks after
	 * it are not read, and only those before it stay open (regs). */
	for (n = 0; n < cores; n++) {
		dev_info(dev, "core %u: reading its bank at +0x%05x\n", n, SGX_CORE(n));
		sgx_a6x_say();
		cid = sgx_read(sgx, SGX_CORE(n) + SGX_CORE_ID);
		crev = sgx_read(sgx, SGX_CORE(n) + SGX_CORE_REVISION);
		cst = sgx_read(sgx, SGX_CORE(n) + SGX_CLKGATESTATUS);
		dev_info(dev, "core %u: CORE_ID 0x%08x CORE_REVISION 0x%08x CLKGATESTATUS 0x%08x%s\n",
			 n, cid, crev, cst, cid == id && crev == rev ? "" : " -- not the master's");
		if (cid != id || crev != rev) {
			dev_err(dev, "core %u does not answer as the master does: stopped there, %u core bank(s) open\n",
				n, n);
			sgx->ncores = n;
			return -EIO;
		}
	}
	dev_info(dev, "%sMP%u rev %u.%u.%u: %u cores up, clocks on; no microkernel\n",
		 sgx->var->gpu, cores, (rev >> 16) & 0xff, (rev >> 8) & 0xff, rev & 0xff, cores);
	return 0;
}

/* The render node and KMS, once the cores answer.  Under sgx->lock. */
static int sgx_a6x_screen(struct apple_sgx *sgx)
{
	int ret;

	if (!sgx->ncores)
		return -EAGAIN;		/* "init" first */
	if (sgx->drm)
		return 0;
	ret = apple_sgx_drm_init(sgx);
	if (ret)
		dev_err(sgx->dev, "render node and screen: %d\n", ret);
	return ret;
}

static int sgx_a6x_show(struct seq_file *s, void *unused)
{
	struct apple_sgx *sgx = s->private;
	u32 id = sgx->core_id;

	mutex_lock(&sgx->lock);
	seq_printf(s, "gpu %s\nMASTER_CORE_ID 0x%08x (ID 0x%04x, cores field %u)\nMASTER_CORE_REVISION 0x%08x\n",
		   sgx->var->gpu, id, SGX_CORE_ID_ID(id), SGX_CORE_ID_CORES(id), sgx->core_rev);
	seq_printf(s, "cores initialised %u\nscreen %s\n", sgx->ncores,
		   sgx->drm ? (sgx->kms ? "registered" : "render node only") : "no");
	mutex_unlock(&sgx->lock);
	return 0;
}

static int sgx_a6x_open(struct inode *inode, struct file *file)
{
	return single_open(file, sgx_a6x_show, inode->i_private);
}

static ssize_t sgx_a6x_write(struct file *file, const char __user *ubuf,
			     size_t len, loff_t *ppos)
{
	struct apple_sgx *sgx = ((struct seq_file *)file->private_data)->private;
	char buf[16], *cmd;
	int ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;
	cmd = strim(buf);

	mutex_lock(&sgx->lock);
	if (!strcmp(cmd, "init"))
		ret = sgx->drm ? -EBUSY : sgx_a6x_init(sgx, false);
	else if (!strcmp(cmd, "init-again"))
		ret = sgx->drm ? -EBUSY : sgx_a6x_init(sgx, true);
	else if (!strcmp(cmd, "screen"))
		ret = sgx_a6x_screen(sgx);
	else
		ret = -EINVAL;
	mutex_unlock(&sgx->lock);
	return ret ? ret : len;
}

static const struct file_operations sgx_a6x_fops = {
	.owner = THIS_MODULE,
	.open = sgx_a6x_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
	.write = sgx_a6x_write,
};

/* The rest of the probe for the S5L8955X: identified, then bound with only
 * the master's bank open, unless a6x_init asks for more. */
static int sgx_a6x_probe(struct apple_sgx *sgx, struct resource *res)
{
	int ret;

	ret = sgx_a6x_identify(sgx, res);
	if (ret)
		return ret;

	sgx->debugfs = debugfs_create_dir("apple-sgx", NULL);
	debugfs_create_file("regs", 0400, sgx->debugfs, sgx, &sgx_regs_fops);
	debugfs_create_file("a6x", 0600, sgx->debugfs, sgx, &sgx_a6x_fops);
	platform_set_drvdata(to_platform_device(sgx->dev), sgx);

	if (!a6x_init) {
		dev_info(sgx->dev, "identified only; a6x_init=1 or debugfs apple-sgx/a6x to go further\n");
		return 0;
	}
	mutex_lock(&sgx->lock);
	ret = sgx_a6x_init(sgx, false);
	if (!ret)
		ret = sgx_a6x_screen(sgx);
	mutex_unlock(&sgx->lock);
	/* (bound all the same: regs and a6x say what happened) */
	if (ret)
		dev_err(sgx->dev, "a6x_init stopped: %d\n", ret);
	return 0;
}

/* ---- the device ----------------------------------------------------------- */

static int apple_sgx_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_sgx *sgx;
	struct resource *res;
	u32 id, rev, cid, crev;
	unsigned int n, cores;
	int ret;

	if (clock_mode != 1 && clock_mode != 2)
		return dev_err_probe(dev, -EINVAL, "clock_mode must be 1 or 2\n");

	sgx = devm_kzalloc(dev, sizeof(*sgx), GFP_KERNEL);
	if (!sgx)
		return -ENOMEM;
	sgx->dev = dev;
	mutex_init(&sgx->lock);
	mutex_init(&sgx->mmu_lock);
	spin_lock_init(&sgx->ccb_lock);
	spin_lock_init(&sgx->blt_lock);
	INIT_WORK(&sgx->boot_work, sgx_boot_work);
	sgx->var = device_get_match_data(dev);
	sgx->irq_completion = sgx->var->irq_completion;
	if (use_irq < 0)
		use_irq = sgx->irq_completion;
	sgx->clock_khz = sgx->var->clock_khz;
	sgx->det_ctx0 = sgx->var->details_entry;
	sgx->det_busy = sgx->det_ctx0 + 4;
	sgx->det_ctx1 = sgx->det_ctx0 + 0x84;
	sgx->det_size = sgx->det_ctx1 + 4;
	sgx->brn_31195 = of_property_read_bool(dev->of_node, "apple,brn-31195");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	/* one page directory for everything, from the start: the render node
	 * maps buffers before the microkernel's first boot too */
	sgx->pd = dmam_alloc_coherent(dev, SGX_PAGE_SIZE, &sgx->pd_dma, GFP_KERNEL);
	if (!sgx->pd)
		return -ENOMEM;

	sgx->regs = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(sgx->regs))
		return PTR_ERR(sgx->regs);
	sgx->size = resource_size(res);
	if (sgx->size < SGX_CORE(1))
		return dev_err_probe(dev, -EINVAL, "register window too small\n");

	sgx->num_clks = devm_clk_bulk_get_all(dev, &sgx->clks);
	if (sgx->num_clks < 0)
		return dev_err_probe(dev, sgx->num_clks, "no power-state clocks\n");
	ret = sgx_power_on(sgx);
	if (ret)
		return dev_err_probe(dev, ret, "cannot power the GPU on\n");
	ret = devm_add_action_or_reset(dev, sgx_power_off, sgx);
	if (ret)
		return ret;

	/* (the A6X: identified only, unless asked) */
	if (sgx->var->bringup)
		return sgx_a6x_probe(sgx, res);

	/* The master answers as soon as it has power.  ncores is still 0, so
	 * only master reads get through. */
	id = sgx_read(sgx, SGX_MASTER_CORE_ID);
	rev = sgx_read(sgx, SGX_MASTER_CORE_REVISION);
	cores = SGX_CORE_ID_CORES(id);
	if (SGX_CORE_ID_ID(id) != sgx->var->core_id)
		return dev_err_probe(dev, -ENODEV,
				     "CORE_ID 0x%08x is not an %s -- powered?\n", id,
				     sgx->var->gpu);
	if (!cores || cores > SGX_MAX_CORES || SGX_CORE(cores) > sgx->size)
		return dev_err_probe(dev, -ENODEV,
				     "CORE_ID 0x%08x says %u cores\n", id, cores);
	sgx->ncores = cores;
	sgx->core_id = id;
	sgx->core_rev = rev;

	sgx_init(sgx, false);

	/* Now the cores have clocks and can be read.  Each reports the same
	 * ID and revision as the master, or something is wrong. */
	for (n = 0; n < sgx->ncores; n++) {
		cid = sgx_read(sgx, SGX_CORE(n) + SGX_CORE_ID);
		crev = sgx_read(sgx, SGX_CORE(n) + SGX_CORE_REVISION);
		if (cid != id || crev != rev)
			return dev_err_probe(dev, -EIO,
				"core %u: CORE_ID 0x%08x rev 0x%08x, master 0x%08x 0x%08x\n",
				n, cid, crev, id, rev);
	}

	/* Requested now, switched on only by a microkernel boot with irq=1. */
	sgx->irq = platform_get_irq_optional(pdev, 0);
	if (sgx->irq > 0) {
		ret = devm_request_irq(dev, sgx->irq, sgx_irq_handler,
				       IRQF_NO_AUTOEN, dev_name(dev), sgx);
		if (ret)
			return dev_err_probe(dev, ret, "interrupt %d\n", sgx->irq);
	}

	dev_info(dev, "%sMP%u rev %u.%u.%u, %u core(s) up, clocks %s\n",
		 sgx->var->gpu, sgx->ncores, (rev >> 16) & 0xff, (rev >> 8) & 0xff, rev & 0xff,
		 sgx->ncores, clock_mode == 1 ? "on" : "auto");

	sgx->debugfs = debugfs_create_dir("apple-sgx", NULL);
	debugfs_create_file("regs", 0400, sgx->debugfs, sgx, &sgx_regs_fops);
	debugfs_create_file("boot", 0200, sgx->debugfs, sgx, &sgx_boot_fops);
	debugfs_create_file("cmd", 0200, sgx->debugfs, sgx, &sgx_cmd_fops);
	debugfs_create_file("mem", 0600, sgx->debugfs, sgx, &sgx_mem_fops);
	platform_set_drvdata(pdev, sgx);

	ret = apple_sgx_drm_init(sgx);
	if (ret) {
		debugfs_remove_recursive(sgx->debugfs);
		return dev_err_probe(dev, ret, "render node\n");
	}
	if (autoboot)
		schedule_work(&sgx->boot_work);
	return 0;
}

static void apple_sgx_remove(struct platform_device *pdev)
{
	struct apple_sgx *sgx = platform_get_drvdata(pdev);

	cancel_work_sync(&sgx->boot_work);
	apple_sgx_drm_fini(sgx);
	debugfs_remove_recursive(sgx->debugfs);
}

static int apple_sgx_suspend(struct device *dev)
{
	struct apple_sgx *sgx = dev_get_drvdata(dev);
	unsigned long flags;
	int ret;

	cancel_work_sync(&sgx->boot_work);
	ret = apple_sgx_drm_suspend(sgx);
	if (ret)
		return ret;

	spin_lock_irqsave(&sgx->blt_lock, flags);
	sgx->suspended = true;
	spin_unlock_irqrestore(&sgx->blt_lock, flags);
	apple_sgx_blt_sync(sgx);

	ret = apple_sgx_kms_display_suspend(sgx);
	if (ret) {
		spin_lock_irqsave(&sgx->blt_lock, flags);
		sgx->suspended = false;
		spin_unlock_irqrestore(&sgx->blt_lock, flags);
		apple_sgx_drm_resume(sgx);
		return ret;
	}

	mutex_lock(&sgx->lock);
	if (sgx->boot_result == 1)
		ret = sgx_power_cmd(sgx, SGX_POWERCMD_IDLE);
	mutex_unlock(&sgx->lock);
	if (ret) {
		spin_lock_irqsave(&sgx->blt_lock, flags);
		sgx->suspended = false;
		spin_unlock_irqrestore(&sgx->blt_lock, flags);
		apple_sgx_kms_display_resume(sgx);
		apple_sgx_drm_resume(sgx);
	}
	return ret;
}

static int apple_sgx_resume(struct device *dev)
{
	struct apple_sgx *sgx = dev_get_drvdata(dev);
	unsigned long flags;
	int display_ret;
	int ret = 0;

	mutex_lock(&sgx->lock);
	if (sgx->suspended && sgx->boot_result == 1) {
		ret = sgx_power_cmd(sgx, SGX_POWERCMD_RESUME);
		if (ret) {
			dev_warn(dev, "SGX resume failed (%d), restarting microkernel\n", ret);
			ret = sgx_boot(sgx);
		}
	}
	mutex_unlock(&sgx->lock);
	if (!ret) {
		spin_lock_irqsave(&sgx->blt_lock, flags);
		sgx->suspended = false;
		spin_unlock_irqrestore(&sgx->blt_lock, flags);
	}
	display_ret = apple_sgx_kms_display_resume(sgx);
	if (display_ret)
		dev_warn(dev, "display resume failed: %d\n", display_ret);
	apple_sgx_drm_resume(sgx);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(apple_sgx_pm_ops, apple_sgx_suspend, apple_sgx_resume);

static const struct of_device_id apple_sgx_of_match[] = {
	{ .compatible = "apple,s5l8940x-sgx", .data = &sgx_a5 },
	{ .compatible = "apple,s5l8950x-sgx", .data = &sgx_a6 },
	/* its own compatible alone: no A6 fallback, which would run the A6's
	 * microkernel on it */
	{ .compatible = "apple,s5l8955x-sgx", .data = &sgx_a6x },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_sgx_of_match);

static struct platform_driver apple_sgx_driver = {
	.probe = apple_sgx_probe,
	.remove = apple_sgx_remove,
	.driver = {
		.name = "apple-sgx",
		.of_match_table = apple_sgx_of_match,
		.pm = pm_sleep_ptr(&apple_sgx_pm_ops),
		/* the render node's buffers outlive an unbind */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(apple_sgx_driver);

MODULE_DESCRIPTION("Apple S5L8940X SGX543MP2 and S5L8950X SGX543MP3: microkernel, queues, render node; S5L8955X SGX554MP4: identification");
MODULE_FIRMWARE("apple/sgx543.fw");
MODULE_FIRMWARE("apple/sgx543-s5l8950x.fw");
MODULE_LICENSE("GPL");
