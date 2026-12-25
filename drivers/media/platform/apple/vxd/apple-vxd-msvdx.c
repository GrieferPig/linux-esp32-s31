// SPDX-License-Identifier: GPL-2.0
/*
 * Apple VXD - the A7 and A8 cores: classic MSVDX running AppleVXD393's
 * FSA firmware (REL_1667.0_4__FSA).
 *
 * The firmware is not fetched from DRAM as on the A9: the host writes it
 * into the 56 KiB MTX RAM through the register interface, checks it, sets
 * the MTX program counter and starts the thread.  The order follows
 * AppleVXD393 3.28.7 (iOS 12.4): MSVDXPreInitialise's core reset
 * (0xfffffff00860f980), MSVDXStart (0xfffffff008610cc8) and the INIT
 * message it sends; AppleVXD393 uploads the same linear image by DMA
 * instead.  The comms block sits at 0x2fd0-0x2ffc, the layout of Intel's
 * Merrifield MSVDX (psb_msvdx_reg.h), with the rings at 0x2000 + offset.
 */
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/iopoll.h>

#include "apple-vxd.h"

#define MSVDX_MTX_ENABLE		0x0000
#define  MSVDX_MTX_ENABLE_RUN		BIT(0)
#define MSVDX_MTX_RW_DATA		0x00f8
#define MSVDX_MTX_RW_REQUEST		0x00fc
#define  MSVDX_MTX_RW_DREADY		BIT(31)
#define  MSVDX_MTX_RW_PC		5	/* register PC, unit 5, write */
#define MSVDX_MTX_RAM_DATA		0x0104
#define MSVDX_MTX_RAM_CONTROL		0x0108
#define  MSVDX_MTX_RAM_ID		GENMASK(27, 20)
#define  MSVDX_MTX_RAM_ADDR		GENMASK(19, 2)
#define  MSVDX_MTX_RAM_INCR		BIT(1)
#define  MSVDX_MTX_RAM_READ		BIT(0)
#define MSVDX_MTX_RAM_STATUS		0x010c
#define MSVDX_MTX_SOFT_RESET		0x0200
#define MSVDX_MTX_SYSC_TIMERDIV		0x0208
#define MSVDX_CONTROL			0x0600
#define  MSVDX_CONTROL_SUB_RESETS	0x11310000
#define  MSVDX_CONTROL_CORE_RESET	BIT(8)
#define MSVDX_MAN_CLK_ENABLE		0x0620
#define  MSVDX_MAN_CLK_CORE		0x01
#define  MSVDX_MAN_CLK_ALL		0x7f
#define MSVDX_CORE1_658			0x0658
#define MSVDX_MMU_CONTROL0		0x0680
#define  MSVDX_MMU_PAUSE		BIT(1)
#define MSVDX_MMU_BANK_INDEX		0x0688
#define MSVDX_MMU_CONTROL2		0x0690
#define  MSVDX_MMU_CONTROL2_40BIT	4	/* AppleVXD393, "v2 (64 bit)" */
#define MSVDX_MMU_DIR_LIST_BASE		0x0694
#define MSVDX_MMU_MEM_REQ		0x06d0
#define MSVDX_MMU_6D4			0x06d4
#define MSVDX_MTX_DEBUG			0x06f0
#define  MSVDX_MTX_DEBUG_RELEASE	0x4	/* IS_SLAVE */
#define  MSVDX_MTX_DEBUG_TAKE		0x6	/* IS_SLAVE | GPIO_IN 2 */
#define  MSVDX_MTX_DEBUG_BUSY		GENMASK(4, 3)
#define  MSVDX_MTX_RAM_BANKS		GENMASK(11, 8)
#define  MSVDX_MTX_RAM_BANK_SIZE	GENMASK(19, 16)
#define  MSVDX_MTX_RAM_LAST_SIZE	GENMASK(27, 24)
#define MSVDX_RENDEC_CONTROL1		0x086c
#define  MSVDX_RENDEC_DISCONNECT	BIT(27)

#define MSVDX_COMMS_2FDC		0x2fdc
#define MSVDX_COMMS_FLAGS_INIT		0x50
#define MSVDX_COMMS_FLAGS_DUAL_CORE	BIT(16)
#define MSVDX_TIMERDIV			199

#define MSVDX_PC_START			0x80900000
#define MSVDX_RAM_CODE_ID		0x10

/* AppleVXD393 MSVDXDevInit (0xfffffff00860fc4c): the INIT buffers. */
#define MSVDX_RENDEC_A_SIZE		SZ_1M
#define MSVDX_RENDEC_B_SIZE		SZ_256K
#define MSVDX_NALU_SIZE			SZ_1K

static int msvdx_poll(struct apple_vxd_dev *vxd, u32 off, u32 mask, u32 match,
		      unsigned long timeout_us)
{
	u32 val;

	return readl_poll_timeout(vxd->regs + off, val, (val & mask) == match,
				  10, timeout_us);
}

/*
 * Core geometry: CORE_ID and CORE_REV sit where the A9 has them; the MTX
 * RAM geometry is in the upper bits of MTX_DEBUG.
 */
int apple_vxd_msvdx_probe_hw(struct apple_vxd_dev *vxd)
{
	u32 dbg = vxd_read(vxd, MSVDX_MTX_DEBUG);
	u32 banks = FIELD_GET(MSVDX_MTX_RAM_BANKS, dbg);
	u32 bank = 1U << (FIELD_GET(MSVDX_MTX_RAM_BANK_SIZE, dbg) + 2);
	u32 last = 1U << (FIELD_GET(MSVDX_MTX_RAM_LAST_SIZE, dbg) + 2);

	if (!banks || bank < SZ_1K) {
		dev_err(vxd->dev, "MTX RAM geometry %#x is not usable\n", dbg);
		return -ENODEV;
	}
	vxd->mtx_bank_size = bank;
	vxd->mtx_mem_size = ((banks - 1) * bank + last) / SZ_1K;
	if (vxd->variant->vxd_version == 4 &&
	    (vxd->mtx_mem_size != 56 || bank != SZ_16K)) {
		dev_err(vxd->dev, "unexpected A7 MTX RAM layout: %u KiB, %u-byte banks\n",
			vxd->mtx_mem_size, bank);
		return -ENODEV;
	}
	vxd->num_pipes = 1;
	if (vxd->variant->pipes > 1 && vxd->integ &&
	    vxd->regs_size >= 2 * VXD_MSVDX_CORE_STRIDE)
		vxd->num_pipes = min_t(unsigned int, vxd->variant->pipes,
				       APPLE_VXD_MAX_PIPES);
	vxd->num_entropy_pipes = vxd->num_pipes;
	vxd->num_pixel_pipes = vxd->num_pipes;
	return 0;
}

/* AppleVXD393 SetClocks (0xfffffff00691a69c): core clock first on dual-core. */
static void msvdx_set_clocks(struct apple_vxd_dev *vxd, unsigned int core,
			     u32 mask)
{
	u32 reg = vxd_core_off(vxd, core) + MSVDX_MAN_CLK_ENABLE;

	if (vxd_msvdx_dual_core(vxd)) {
		vxd_write(vxd, reg, MSVDX_MAN_CLK_CORE);
		vxd_read(vxd, reg);
	}
	vxd_write(vxd, reg, mask);
}

/*
 * AppleVXD393's core reset: clocks on, MTX stopped, MMU paused until its
 * memory requests drain, the rendec disconnected, the sub-block and core
 * resets, interrupts off.  The core reset sets MAN_CLK back to the core
 * clock only, so the clocks come back on after it.
 */
static int msvdx_core_reset(struct apple_vxd_dev *vxd, unsigned int core)
{
	u32 base = vxd_core_off(vxd, core);
	int ret;

	msvdx_set_clocks(vxd, core, MSVDX_MAN_CLK_ALL);
	vxd_write(vxd, base + MSVDX_MTX_ENABLE, 0);
	msvdx_poll(vxd, base + MSVDX_MTX_ENABLE, MSVDX_MTX_ENABLE_RUN, 0,
		   100000);
	vxd_write(vxd, base + MSVDX_MMU_CONTROL0, MSVDX_MMU_PAUSE);
	if (msvdx_poll(vxd, base + MSVDX_MMU_MEM_REQ, 0xff, 0, 100000))
		dev_warn(vxd->dev,
			 "core %u reset with memory requests pending: %#x\n",
			 core, vxd_read(vxd, base + MSVDX_MMU_MEM_REQ));
	vxd_write(vxd, base + MSVDX_RENDEC_CONTROL1,
		  vxd_read(vxd, base + MSVDX_RENDEC_CONTROL1) |
		  MSVDX_RENDEC_DISCONNECT);
	vxd_write(vxd, base + MSVDX_CONTROL, MSVDX_CONTROL_SUB_RESETS);
	vxd_read(vxd, base + MSVDX_CONTROL);
	vxd_write(vxd, base + MSVDX_CONTROL, 0);
	msvdx_poll(vxd, base + MSVDX_MMU_MEM_REQ, 0xff, 0, 100000);
	vxd_write(vxd, base + MSVDX_CONTROL, MSVDX_CONTROL_CORE_RESET);
	ret = msvdx_poll(vxd, base + MSVDX_CONTROL, MSVDX_CONTROL_CORE_RESET,
			 0, 1000000);
	if (ret)
		dev_warn(vxd->dev, "core %u reset did not clear: %#x\n",
			 core, vxd_read(vxd, base + MSVDX_CONTROL));
	vxd_write(vxd, base + MSVDX_CONTROL, 0);
	vxd_write(vxd, base + VXD_MSVDX_IRQ_ENABLE, 0);
	vxd_write(vxd, base + VXD_MSVDX_IRQ_CLEAR, ~0U);
	return ret;
}

static u32 msvdx_ram_ctl(struct apple_vxd_dev *vxd, u32 addr, u32 flags)
{
	return FIELD_PREP(MSVDX_MTX_RAM_ID,
			  MSVDX_RAM_CODE_ID + addr / vxd->mtx_bank_size) |
	       (addr & MSVDX_MTX_RAM_ADDR) | flags;
}

/*
 * Write (or check) the linear image word by word, with auto-increment
 * inside a bank.  The host has to own the MTX memory bus for this
 * (MTX_DEBUG, Intel's Merrifield handshake).
 */
static int msvdx_ram_xfer(struct apple_vxd_dev *vxd, unsigned int core,
			  const __le32 *words, size_t n, bool check)
{
	u32 base = vxd_core_off(vxd, core);
	u32 bank = ~0U, addr, val;
	size_t i;

	for (i = 0, addr = 0; i < n; i++, addr += 4) {
		if (addr / vxd->mtx_bank_size != bank) {
			bank = addr / vxd->mtx_bank_size;
			vxd_write(vxd, base + MSVDX_MTX_RAM_CONTROL,
				  msvdx_ram_ctl(vxd, addr, MSVDX_MTX_RAM_INCR |
						(check ? MSVDX_MTX_RAM_READ : 0)));
		}
		if (!check)
			vxd_write(vxd, base + MSVDX_MTX_RAM_DATA,
				  le32_to_cpu(words[i]));
		if (msvdx_poll(vxd, base + MSVDX_MTX_RAM_STATUS, ~0U, 1,
			       200000)) {
			dev_err(vxd->dev,
				"core %u MTX RAM access timed out at %#x\n",
				core, addr);
			return -ETIMEDOUT;
		}
		if (check) {
			val = vxd_read(vxd, base + MSVDX_MTX_RAM_DATA);
			if (val != le32_to_cpu(words[i])) {
				dev_err(vxd->dev,
					"core %u MTX RAM %#x reads %#010x, wrote %#010x\n",
					core, addr, val, le32_to_cpu(words[i]));
				return -EIO;
			}
		}
	}
	return 0;
}

static int msvdx_upload(struct apple_vxd_dev *vxd, unsigned int core)
{
	const __le32 *words = (const __le32 *)vxd->fw->data;
	size_t n = vxd->fw->size / sizeof(u32);
	u32 base = vxd_core_off(vxd, core);
	u32 saved;
	int ret;

	vxd_write(vxd, base + MSVDX_MTX_DEBUG, MSVDX_MTX_DEBUG_TAKE);
	ret = msvdx_poll(vxd, base + MSVDX_MTX_DEBUG, MSVDX_MTX_DEBUG_BUSY,
			 0, 10000);
	if (ret) {
		dev_err(vxd->dev, "core %u MTX memory bus not granted: %#x\n",
			core, vxd_read(vxd, base + MSVDX_MTX_DEBUG));
		goto out;
	}
	saved = vxd_read(vxd, base + MSVDX_MTX_RAM_CONTROL);
	ret = msvdx_ram_xfer(vxd, core, words, n, false);
	if (!ret)
		ret = msvdx_ram_xfer(vxd, core, words, n, true);
	vxd_write(vxd, base + MSVDX_MTX_RAM_CONTROL, saved);
out:
	vxd_write(vxd, base + MSVDX_MTX_DEBUG, MSVDX_MTX_DEBUG_RELEASE);
	return ret;
}

static int msvdx_alloc_or_zero_buf(struct apple_vxd_dev *vxd, size_t size,
				   struct apple_vxd_dev_buf *buf)
{
	if (buf->mem.raw_vaddr) {
		memset(buf->mem.vaddr, 0, buf->mem.size);
		return 0;
	}
	return apple_vxd_dev_buf_alloc(vxd, size, buf);
}

/* The rendec and NALU buffers the INIT message hands the firmware. */
static int msvdx_alloc_init_bufs(struct apple_vxd_dev *vxd)
{
	unsigned int core, ncores = vxd_num_mboxes(vxd);
	int ret;

	for (core = 0; core < ncores; core++) {
		ret = msvdx_alloc_or_zero_buf(vxd, MSVDX_RENDEC_A_SIZE,
					      &vxd->rendec[core][0]);
		if (ret)
			return ret;
		ret = msvdx_alloc_or_zero_buf(vxd, MSVDX_RENDEC_B_SIZE,
					      &vxd->rendec[core][1]);
		if (ret)
			return ret;
		ret = msvdx_alloc_or_zero_buf(vxd, MSVDX_NALU_SIZE,
					      &vxd->nalu[core]);
		if (ret)
			return ret;
	}
	return 0;
}

void apple_vxd_msvdx_free(struct apple_vxd_dev *vxd)
{
	unsigned int core;

	for (core = 0; core < APPLE_VXD_MAX_PIPES; core++) {
		apple_vxd_dev_buf_free(vxd, &vxd->nalu[core]);
		apple_vxd_dev_buf_free(vxd, &vxd->rendec[core][1]);
		apple_vxd_dev_buf_free(vxd, &vxd->rendec[core][0]);
	}
}

/*
 * INIT, five words: header (size in bytes, core index in fence), rendec A
 * and B device addresses, their sizes in 4 KiB pages (A low, B high) and
 * the NALU buffer.  The firmware takes it without a reply.
 */
void apple_vxd_msvdx_init_msg(struct apple_vxd_dev *vxd, unsigned int core,
			      u32 *msg)
{
	msg[0] = apple_vxd_msg_hdr(core, VXD_MSG_INIT, VXD_INIT_MSG_WORDS * 4);
	msg[1] = vxd->rendec[core][0].va;
	msg[2] = vxd->rendec[core][1].va;
	msg[3] = (MSVDX_RENDEC_A_SIZE >> 12) | (MSVDX_RENDEC_B_SIZE >> 12) << 16;
	msg[4] = vxd->nalu[core].va;
}

/*
 * A8X (T7001) Core 1 bring-up (AppleVXD393 0xfffffff006913dd8 [E]): assert
 * BIT(16) in VDEC0_Integration+0x04 after Core 0 is up, clear Core 1's
 * +0x658 gate, and pulse Core 1's MAN_CLK_ENABLE before running MSVDXStart.
 */
static void msvdx_enable_core1(struct apple_vxd_dev *vxd)
{
	u32 base = VXD_MSVDX_CORE_STRIDE;

	writel(readl(vxd->integ + VXD_INTEG_CTRL) | VXD_INTEG_CTRL_T7001_CORE1,
	       vxd->integ + VXD_INTEG_CTRL);
	readl(vxd->integ + VXD_INTEG_CTRL);
	vxd_write(vxd, base + MSVDX_CORE1_658, 0);
	vxd_write(vxd, base + MSVDX_MAN_CLK_ENABLE, MSVDX_MAN_CLK_CORE);
	udelay(VXD_INTEG_ENABLE_DELAY_US);
	vxd_write(vxd, base + MSVDX_MAN_CLK_ENABLE, 0);
	vxd_write(vxd, base + MSVDX_MAN_CLK_ENABLE, MSVDX_MAN_CLK_CORE);
	udelay(VXD_INTEG_ENABLE_DELAY_US);
}

static int msvdx_boot_core(struct apple_vxd_dev *vxd, unsigned int core)
{
	u32 base = vxd_core_off(vxd, core);
	u32 comms_flags = MSVDX_COMMS_FLAGS_INIT;
	int ret;

	if (vxd_msvdx_dual_core(vxd))
		comms_flags |= MSVDX_COMMS_FLAGS_DUAL_CORE;

	ret = msvdx_core_reset(vxd, core);
	if (ret)
		return ret;

	msvdx_set_clocks(vxd, core, MSVDX_MAN_CLK_ALL);
	vxd_write(vxd, base + VXD_MSVDX_IRQ_CLEAR, VXD_MSVDX_IRQ_MTX);

	/* The MMU translates through the GART from here on. */
	vxd_write(vxd, base + MSVDX_MMU_BANK_INDEX, 0);
	vxd_write(vxd, base + MSVDX_MMU_DIR_LIST_BASE,
		  (u32)(vxd->gart.dir_dma >> 8));
	vxd_write(vxd, base + MSVDX_MMU_6D4, MSVDX_MMU_CONTROL2_40BIT);
	vxd_write(vxd, base + MSVDX_MMU_CONTROL2, MSVDX_MMU_CONTROL2_40BIT);
	vxd_write(vxd, base + MSVDX_MMU_CONTROL0, 0);
	vxd_write(vxd, base + MSVDX_COMMS_2FDC, 0);

	/* MSVDXStart: MTX reset, comms cleared, flags, timer. */
	vxd_write(vxd, base + MSVDX_MTX_SOFT_RESET, 1);
	vxd_write(vxd, base + VXD_MSVDX_FW_READY_MAGIC, 0);
	vxd_write(vxd, base + VXD_MSVDX_TO_HOST_RD, 0);
	vxd_write(vxd, base + VXD_MSVDX_TO_HOST_WR, 0);
	vxd_write(vxd, base + VXD_MSVDX_TO_MTX_RD, 0);
	vxd_write(vxd, base + VXD_MSVDX_TO_MTX_WR, 0);
	vxd_write(vxd, base + VXD_MSVDX_COMMS_FLAGS, comms_flags);
	vxd_write(vxd, base + MSVDX_MTX_SYSC_TIMERDIV, MSVDX_TIMERDIV);

	ret = msvdx_upload(vxd, core);
	if (ret)
		return ret;

	vxd_write(vxd, base + MSVDX_MTX_RW_DATA, MSVDX_PC_START);
	vxd_write(vxd, base + MSVDX_MTX_RW_REQUEST, MSVDX_MTX_RW_PC);
	ret = msvdx_poll(vxd, base + MSVDX_MTX_RW_REQUEST, MSVDX_MTX_RW_DREADY,
			 MSVDX_MTX_RW_DREADY, 100000);
	if (ret) {
		dev_err(vxd->dev,
			"core %u MTX program counter write timed out\n", core);
		return ret;
	}
	vxd_write(vxd, base + MSVDX_MTX_ENABLE, MSVDX_MTX_ENABLE_RUN);

	ret = msvdx_poll(vxd, base + VXD_MSVDX_FW_READY_MAGIC, ~0U,
			 VXD_FW_READY_MAGIC, 1000000);
	if (ret) {
		dev_err(vxd->dev, "core %u firmware did not come up: status %#x\n",
			core, vxd_read(vxd, base + VXD_MSVDX_FW_STATUS));
		return ret;
	}
	/* Firmware messages raise the MTX interrupt (AppleVXD393 after boot). */
	vxd_write(vxd, base + VXD_MSVDX_IRQ_ENABLE, VXD_MSVDX_IRQ_MTX);
	return 0;
}

/*
 * Bring the core(s) up to the point where the firmware published its rings.
 * Caller holds power_lock and a runtime PM reference; the GART and the
 * command buffers exist.
 */
int apple_vxd_msvdx_boot(struct apple_vxd_dev *vxd)
{
	int ret;

	ret = msvdx_alloc_init_bufs(vxd);
	if (ret)
		goto err_stop;
	ret = msvdx_boot_core(vxd, 0);
	if (ret)
		goto err_stop;
	if (vxd_msvdx_dual_core(vxd)) {
		msvdx_enable_core1(vxd);
		vxd->msvdx_core1_up = true;
		ret = msvdx_boot_core(vxd, 1);
		if (ret)
			goto err_stop;
	}
	return 0;

err_stop:
	apple_vxd_msvdx_stop(vxd);
	return ret;
}

/* Stop the core(s) before their buffers go; the domain may stay on. */
void apple_vxd_msvdx_stop(struct apple_vxd_dev *vxd)
{
	int ret0, ret1 = 0;

	if (vxd->msvdx_core1_up) {
		ret1 = msvdx_core_reset(vxd, 1);
		vxd_write(vxd, VXD_MSVDX_CORE_STRIDE + MSVDX_MMU_CONTROL0,
			  MSVDX_MMU_PAUSE);
		if (!ret1)
			vxd->msvdx_core1_up = false;
	}
	ret0 = msvdx_core_reset(vxd, 0);
	vxd_write(vxd, MSVDX_MMU_CONTROL0, MSVDX_MMU_PAUSE);
	if (ret0 || ret1) {
		dev_err(vxd->dev,
			"MSVDX core reset failed (core0=%d, core1=%d); keeping INIT DMA buffers mapped\n",
			ret0, ret1);
		return;
	}
	apple_vxd_msvdx_free(vxd);
}
