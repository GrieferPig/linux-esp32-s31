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
#define  MSVDX_MAN_CLK_ALL		0x7f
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
	vxd->num_entropy_pipes = 1;
	vxd->num_pixel_pipes = 1;
	vxd->num_pipes = 1;
	return 0;
}

/*
 * AppleVXD393's core reset: clocks on, MTX stopped, MMU paused until its
 * memory requests drain, the rendec disconnected, the sub-block and core
 * resets, interrupts off.  The core reset sets MAN_CLK back to the core
 * clock only, so the clocks come back on after it.
 */
static int msvdx_core_reset(struct apple_vxd_dev *vxd)
{
	int ret;

	vxd_write(vxd, MSVDX_MAN_CLK_ENABLE, MSVDX_MAN_CLK_ALL);
	vxd_write(vxd, MSVDX_MTX_ENABLE, 0);
	msvdx_poll(vxd, MSVDX_MTX_ENABLE, MSVDX_MTX_ENABLE_RUN, 0, 100000);
	vxd_write(vxd, MSVDX_MMU_CONTROL0, MSVDX_MMU_PAUSE);
	if (msvdx_poll(vxd, MSVDX_MMU_MEM_REQ, 0xff, 0, 100000))
		dev_warn(vxd->dev, "reset with memory requests pending: %#x\n",
			 vxd_read(vxd, MSVDX_MMU_MEM_REQ));
	vxd_write(vxd, MSVDX_RENDEC_CONTROL1,
		  vxd_read(vxd, MSVDX_RENDEC_CONTROL1) | MSVDX_RENDEC_DISCONNECT);
	vxd_write(vxd, MSVDX_CONTROL, MSVDX_CONTROL_SUB_RESETS);
	vxd_read(vxd, MSVDX_CONTROL);
	vxd_write(vxd, MSVDX_CONTROL, 0);
	msvdx_poll(vxd, MSVDX_MMU_MEM_REQ, 0xff, 0, 100000);
	vxd_write(vxd, MSVDX_CONTROL, MSVDX_CONTROL_CORE_RESET);
	ret = msvdx_poll(vxd, MSVDX_CONTROL, MSVDX_CONTROL_CORE_RESET, 0,
			 1000000);
	if (ret)
		dev_warn(vxd->dev, "core reset did not clear: %#x\n",
			 vxd_read(vxd, MSVDX_CONTROL));
	vxd_write(vxd, MSVDX_CONTROL, 0);
	vxd_write(vxd, VXD_MSVDX_IRQ_ENABLE, 0);
	vxd_write(vxd, VXD_MSVDX_IRQ_CLEAR, ~0U);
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
static int msvdx_ram_xfer(struct apple_vxd_dev *vxd, const __le32 *words,
			  size_t n, bool check)
{
	u32 bank = ~0U, addr, val;
	size_t i;

	for (i = 0, addr = 0; i < n; i++, addr += 4) {
		if (addr / vxd->mtx_bank_size != bank) {
			bank = addr / vxd->mtx_bank_size;
			vxd_write(vxd, MSVDX_MTX_RAM_CONTROL,
				  msvdx_ram_ctl(vxd, addr, MSVDX_MTX_RAM_INCR |
						(check ? MSVDX_MTX_RAM_READ : 0)));
		}
		if (!check)
			vxd_write(vxd, MSVDX_MTX_RAM_DATA, le32_to_cpu(words[i]));
		if (msvdx_poll(vxd, MSVDX_MTX_RAM_STATUS, ~0U, 1, 200000)) {
			dev_err(vxd->dev, "MTX RAM access timed out at %#x\n", addr);
			return -ETIMEDOUT;
		}
		if (check) {
			val = vxd_read(vxd, MSVDX_MTX_RAM_DATA);
			if (val != le32_to_cpu(words[i])) {
				dev_err(vxd->dev,
					"MTX RAM %#x reads %#010x, wrote %#010x\n",
					addr, val, le32_to_cpu(words[i]));
				return -EIO;
			}
		}
	}
	return 0;
}

static int msvdx_upload(struct apple_vxd_dev *vxd)
{
	const __le32 *words = (const __le32 *)vxd->fw->data;
	size_t n = vxd->fw->size / sizeof(u32);
	u32 saved;
	int ret;

	vxd_write(vxd, MSVDX_MTX_DEBUG, MSVDX_MTX_DEBUG_TAKE);
	ret = msvdx_poll(vxd, MSVDX_MTX_DEBUG, MSVDX_MTX_DEBUG_BUSY, 0, 10000);
	if (ret) {
		dev_err(vxd->dev, "MTX memory bus not granted: %#x\n",
			vxd_read(vxd, MSVDX_MTX_DEBUG));
		goto out;
	}
	saved = vxd_read(vxd, MSVDX_MTX_RAM_CONTROL);
	ret = msvdx_ram_xfer(vxd, words, n, false);
	if (!ret)
		ret = msvdx_ram_xfer(vxd, words, n, true);
	vxd_write(vxd, MSVDX_MTX_RAM_CONTROL, saved);
out:
	vxd_write(vxd, MSVDX_MTX_DEBUG, MSVDX_MTX_DEBUG_RELEASE);
	return ret;
}

/* The rendec and NALU buffers the INIT message hands the firmware. */
static int msvdx_alloc_init_bufs(struct apple_vxd_dev *vxd)
{
	int ret;

	ret = apple_vxd_dev_buf_alloc(vxd, MSVDX_RENDEC_A_SIZE, &vxd->rendec[0]);
	if (!ret)
		ret = apple_vxd_dev_buf_alloc(vxd, MSVDX_RENDEC_B_SIZE,
					      &vxd->rendec[1]);
	if (!ret)
		ret = apple_vxd_dev_buf_alloc(vxd, MSVDX_NALU_SIZE, &vxd->nalu);
	return ret;
}

static void apple_vxd_msvdx_free(struct apple_vxd_dev *vxd)
{
	apple_vxd_dev_buf_free(vxd, &vxd->nalu);
	apple_vxd_dev_buf_free(vxd, &vxd->rendec[1]);
	apple_vxd_dev_buf_free(vxd, &vxd->rendec[0]);
}

/*
 * INIT, five words: header (size in bytes), rendec A and B device
 * addresses, their sizes in 4 KiB pages (A low, B high) and the NALU
 * buffer.  The firmware takes it without a reply.
 */
void apple_vxd_msvdx_init_msg(struct apple_vxd_dev *vxd, u32 *msg)
{
	msg[0] = apple_vxd_msg_hdr(0, VXD_MSG_INIT, VXD_INIT_MSG_WORDS * 4);
	msg[1] = vxd->rendec[0].va;
	msg[2] = vxd->rendec[1].va;
	msg[3] = (MSVDX_RENDEC_A_SIZE >> 12) | (MSVDX_RENDEC_B_SIZE >> 12) << 16;
	msg[4] = vxd->nalu.va;
}

/*
 * Bring the core up to the point where the firmware published its rings.
 * Caller holds power_lock and a runtime PM reference; the GART and the
 * command buffers exist.
 */
int apple_vxd_msvdx_boot(struct apple_vxd_dev *vxd)
{
	int ret;

	ret = msvdx_alloc_init_bufs(vxd);
	if (ret)
		goto err_stop;
	ret = msvdx_core_reset(vxd);
	if (ret)
		goto err_stop;

	vxd_write(vxd, MSVDX_MAN_CLK_ENABLE, MSVDX_MAN_CLK_ALL);
	vxd_write(vxd, VXD_MSVDX_IRQ_CLEAR, VXD_MSVDX_IRQ_MTX);

	/* The MMU translates through the GART from here on. */
	vxd_write(vxd, MSVDX_MMU_BANK_INDEX, 0);
	vxd_write(vxd, MSVDX_MMU_DIR_LIST_BASE, (u32)(vxd->gart.dir_dma >> 8));
	vxd_write(vxd, MSVDX_MMU_6D4, MSVDX_MMU_CONTROL2_40BIT);
	vxd_write(vxd, MSVDX_MMU_CONTROL2, MSVDX_MMU_CONTROL2_40BIT);
	vxd_write(vxd, MSVDX_MMU_CONTROL0, 0);
	vxd_write(vxd, MSVDX_COMMS_2FDC, 0);

	/* MSVDXStart: MTX reset, comms cleared, flags, timer. */
	vxd_write(vxd, MSVDX_MTX_SOFT_RESET, 1);
	vxd_write(vxd, VXD_MSVDX_FW_READY_MAGIC, 0);
	vxd_write(vxd, VXD_MSVDX_TO_HOST_RD, 0);
	vxd_write(vxd, VXD_MSVDX_TO_HOST_WR, 0);
	vxd_write(vxd, VXD_MSVDX_TO_MTX_RD, 0);
	vxd_write(vxd, VXD_MSVDX_TO_MTX_WR, 0);
	vxd_write(vxd, VXD_MSVDX_COMMS_FLAGS, MSVDX_COMMS_FLAGS_INIT);
	vxd_write(vxd, MSVDX_MTX_SYSC_TIMERDIV, MSVDX_TIMERDIV);

	ret = msvdx_upload(vxd);
	if (ret)
		goto err_stop;

	vxd_write(vxd, MSVDX_MTX_RW_DATA, MSVDX_PC_START);
	vxd_write(vxd, MSVDX_MTX_RW_REQUEST, MSVDX_MTX_RW_PC);
	ret = msvdx_poll(vxd, MSVDX_MTX_RW_REQUEST, MSVDX_MTX_RW_DREADY,
			 MSVDX_MTX_RW_DREADY, 100000);
	if (ret) {
		dev_err(vxd->dev, "MTX program counter write timed out\n");
		goto err_stop;
	}
	vxd_write(vxd, MSVDX_MTX_ENABLE, MSVDX_MTX_ENABLE_RUN);

	ret = msvdx_poll(vxd, VXD_MSVDX_FW_READY_MAGIC, ~0U, VXD_FW_READY_MAGIC,
			 1000000);
	if (ret) {
		dev_err(vxd->dev, "firmware did not come up: status %#x\n",
			vxd_read(vxd, VXD_MSVDX_FW_STATUS));
		goto err_stop;
	}
	/* Firmware messages raise the MTX interrupt (AppleVXD393 after boot). */
	vxd_write(vxd, VXD_MSVDX_IRQ_ENABLE, VXD_MSVDX_IRQ_MTX);
	return 0;

err_stop:
	apple_vxd_msvdx_stop(vxd);
	return ret;
}

/* Stop the core before its buffers go; the domain may stay on. */
void apple_vxd_msvdx_stop(struct apple_vxd_dev *vxd)
{
	msvdx_core_reset(vxd);
	vxd_write(vxd, MSVDX_MMU_CONTROL0, MSVDX_MMU_PAUSE);
	apple_vxd_msvdx_free(vxd);
}
