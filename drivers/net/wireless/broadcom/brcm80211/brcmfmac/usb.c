// SPDX-License-Identifier: ISC
/*
 * Copyright (c) 2011 Broadcom Corporation
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/of.h>
#include <linux/crc32.h>
#include <linux/jiffies.h>
#include <linux/usb.h>
#include <linux/vmalloc.h>

#include <brcmu_utils.h>
#include <brcm_hw_ids.h>
#include <brcmu_wifi.h>
#include "bus.h"
#include "debug.h"
#include "firmware.h"
#include "usb.h"
#include "core.h"
#include "common.h"
#include "bcdc.h"

/* The Apple A7 HSIC adaptation (iPad Air, iPad mini 2 and 3) adapts the P105 USB/HSIC work from
 * Project Cascadia, pin c20b85e. The apple-a7-wlan transport owner retains
 * the exclusive HOST_READY GPIO descriptor; it is looked up at run time so
 * that brcmfmac does not depend on it on other machines.
 */
int apple_a7_wlan_host_ready(struct usb_device *udev, bool cycle);
static bool hsic_bind;
module_param(hsic_bind, bool, 0600);
MODULE_PARM_DESC(hsic_bind, "Opt in to the Apple A7 HSIC USB firmware probe after vendor-helper readiness");


#define IOCTL_RESP_TIMEOUT		msecs_to_jiffies(2000)

#define BRCMF_USB_RESET_GETVER_SPINWAIT	100	/* in unit of ms */
#define BRCMF_USB_RESET_GETVER_LOOP_CNT	10

#define BRCMF_POSTBOOT_ID		0xA123  /* ID to detect if dongle
						   has boot up */
#define BRCMF_USB_NRXQ			50
#define BRCMF_USB_NTXQ			50
#define BRCMF_USB_RX_RETRY_MS		100

#define BRCMF_USB_CBCTL_WRITE		0
#define BRCMF_USB_CBCTL_READ		1
#define BRCMF_USB_MAX_PKT_SIZE		1600

BRCMF_FW_DEF(43143, "brcmfmac43143");
BRCMF_FW_DEF(43236B, "brcmfmac43236b");
BRCMF_FW_DEF(43242A, "brcmfmac43242a");
BRCMF_FW_DEF(43569, "brcmfmac43569");
BRCMF_FW_DEF(4373, "brcmfmac4373");
/* Cascadia: BCM4334 on the iPad mini 1's HSIC port -- a USB device to the
 * host.  Apple's firmware for it is a TRX image (wifi/4334b1/borg.trx in the
 * iOS root filesystem), the format this driver downloads over USB. */
BRCMF_FW_DEF(4334, "brcmfmac4334");
/* J1: the iPad 3's BCM4330 B2 on HSIC, Apple's wifi/4330b2/mike.trx with
 * its NVRAM (mike.txt) appended. */
BRCMF_FW_DEF(4330, "brcmfmac4330");

static const struct brcmf_firmware_mapping brcmf_usb_fwnames[] = {
	BRCMF_FW_ENTRY(BRCM_CC_43143_CHIP_ID, 0xFFFFFFFF, 43143),
	BRCMF_FW_ENTRY(BRCM_CC_43235_CHIP_ID, 0x00000008, 43236B),
	BRCMF_FW_ENTRY(BRCM_CC_43236_CHIP_ID, 0x00000008, 43236B),
	BRCMF_FW_ENTRY(BRCM_CC_43238_CHIP_ID, 0x00000008, 43236B),
	BRCMF_FW_ENTRY(BRCM_CC_43242_CHIP_ID, 0xFFFFFFFF, 43242A),
	BRCMF_FW_ENTRY(BRCM_CC_43566_CHIP_ID, 0xFFFFFFFF, 43569),
	BRCMF_FW_ENTRY(BRCM_CC_43569_CHIP_ID, 0xFFFFFFFF, 43569),
	BRCMF_FW_ENTRY(CY_CC_4373_CHIP_ID, 0xFFFFFFFF, 4373),
	BRCMF_FW_ENTRY(BRCM_CC_4334_CHIP_ID, 0xFFFFFFFF, 4334),
	BRCMF_FW_ENTRY(BRCM_CC_4330_CHIP_ID, 0xFFFFFFFF, 4330)
};

/* The HSIC radio's firmware is per board, because Apple's TRX for it carries
 * the module NVRAM of that board: brcm/brcmfmac<chip>-<board>-usb.bin, where
 * <board> is the machine's first compatible without its "apple," prefix
 * (brcmfmac43241-j72-usb.bin on the J72, brcmfmac43342-n51-usb.bin on the
 * iPhone 5s).
 */
#define BRCMF_USB_HSIC_FW_FMT	BRCMF_FW_DEFAULT_PATH "brcmfmac%s-%s-usb"

/* The HSIC radios: the boot ROM's chip ID, the firmware's chip name and the
 * largest RAM the ROM may report. The A7 iPads' BCM43241 reports 0x4324
 * (J72 measured: rev 6, 0x90000 bytes at 0x60000000).
 */
static const struct brcmf_usb_hsic_chip {
	u32 chip;
	const char *name;
	u32 max_ramsize;
} brcmf_usb_hsic_chips[] = {
	{ BRCM_CC_43241_CHIP_ID, "43241", 0x90000 },
	{ BRCM_CC_43342_CHIP_ID, "43342", 0x90000 },	/* iPhone 5s */
};

/* Measured on J72; the reference on every board. */
#define BRCMF_USB_HSIC_ROM_REV		6
#define BRCMF_USB_HSIC_ROM_RAMSIZE	0x90000
#define BRCMF_USB_HSIC_ROM_REMAP	0x60000000

/* Cascadia: the iPad mini 1's BCM4334 on HSIC, as both its boot ROM and
 * Apple's firmware enumerate ("M=HEIN m=2.6 V=t", bcdDevice 0.01). */
#define BRCM_USB_APPLE_HSIC_DEVICE_ID	0xbd1c
/* The iPad mini 1's BCM4334 on HSIC, as both its boot ROM and Apple's
 * firmware enumerate ("M=HEIN m=2.6 V=t", bcdDevice 0.01). */
#define BRCM_USB_4334_HSIC_DEVICE_ID	0xbd1a
/* J1: the iPad 3's BCM4330 B2 boot ROM on HSIC */
#define BRCM_USB_4330_HSIC_DEVICE_ID	0xbd19
/* The iPhone 5s BCM43342 boot ROM. */
#define BRCM_USB_APPLE_HSIC_43342_DEVICE_ID	0xbd21
/* Cascadia: how long that firmware gets to start before its bus is reset */
#define BRCMF_USB_HSIC_BOOT_WAIT	500	/* in unit of ms */

#define TRX_MAGIC		0x30524448	/* "HDR0" */
#define TRX_MAX_OFFSET		3		/* Max number of file offsets */
#define TRX_UNCOMP_IMAGE	0x20		/* Trx holds uncompressed img */
#define TRX_RDL_CHUNK		1500		/* size of each dl transfer */
#define TRX_OFFSETS_DLFWLEN_IDX	0
/* Cascadia: NVRAM appended after the firmware, its length here -- the
 * layout of Broadcom's own USB host driver (bcmdhd's dbus).  The iPad's
 * BCM4334 does not start without its module NVRAM, and over USB the image
 * is the only thing sent (scripts/trx-add-nvram.py builds it). */
#define TRX_OFFSETS_NVM_LEN_IDX	2

/* Control messages: bRequest values */
#define DL_GETSTATE	0	/* returns the rdl_state_t struct */
#define DL_CHECK_CRC	1	/* currently unused */
#define DL_GO		2	/* execute downloaded image */
#define DL_START	3	/* initialize dl state */
#define DL_REBOOT	4	/* reboot the device in 2 seconds */
#define DL_GETVER	5	/* returns the bootrom_id_t struct */
#define DL_GO_PROTECTED	6	/* execute the downloaded code and set reset
				 * event to occur in 2 seconds.  It is the
				 * responsibility of the downloaded code to
				 * clear this event
				 */
#define DL_EXEC		7	/* jump to a supplied address */
#define DL_RESETCFG	8	/* To support single enum on dongle
				 * - Not used by bootloader
				 */
#define DL_DEFER_RESP_OK 9	/* Potentially defer the response to setup
				 * if resp unavailable
				 */

/* states */
#define DL_WAITING	0	/* waiting to rx first pkt */
#define DL_READY	1	/* hdr was good, waiting for more of the
				 * compressed image
				 */
#define DL_BAD_HDR	2	/* hdr was corrupted */
#define DL_BAD_CRC	3	/* compressed image was corrupted */
#define DL_RUNNABLE	4	/* download was successful,waiting for go cmd */
#define DL_START_FAIL	5	/* failed to initialize correctly */
#define DL_NVRAM_TOOBIG	6	/* host specified nvram data exceeds DL_NVRAM
				 * value
				 */
#define DL_IMAGE_TOOBIG	7	/* firmware image too big */


struct trx_header_le {
	__le32 magic;		/* "HDR0" */
	__le32 len;		/* Length of file including header */
	__le32 crc32;		/* CRC from flag_version to end of file */
	__le32 flag_version;	/* 0:15 flags, 16:31 version */
	__le32 offsets[TRX_MAX_OFFSET];	/* Offsets of partitions from start of
					 * header
					 */
};

struct rdl_state_le {
	__le32 state;
	__le32 bytes;
};

struct bootrom_id_le {
	__le32 chip;		/* Chip id */
	__le32 chiprev;		/* Chip rev */
	__le32 ramsize;		/* Size of  RAM */
	__le32 remapbase;	/* Current remap base address */
	__le32 boardtype;	/* Type of board */
	__le32 boardrev;	/* Board revision */
};

struct brcmf_usbdev_info {
	struct brcmf_usbdev bus_pub; /* MUST BE FIRST */
	spinlock_t qlock;
	struct list_head rx_freeq;
	struct list_head rx_postq;
	struct delayed_work rx_refill_work;
	struct list_head tx_freeq;
	struct list_head tx_postq;
	uint rx_pipe, tx_pipe;
	/* Cascadia: the interrupt IN endpoint, kept drained */
	uint intr_pipe;
	int intr_interval;
	struct urb *intr_urb;
	u8 *intr_buf;
	unsigned int intr_count;

	int rx_low_watermark;
	int tx_low_watermark;
	int tx_high_watermark;
	int tx_freecount;
	bool tx_flowblock;
	spinlock_t tx_flowblock_lock;

	struct brcmf_usbreq *tx_reqs;
	struct brcmf_usbreq *rx_reqs;

	char fw_name[BRCMF_FW_NAME_LEN];
	const u8 *image;	/* buffer for combine fw and nvram */
	int image_len;

	struct usb_device *usbdev;
	bool hsic_reenum;	/* Cascadia: firmware started, reset the bus */
	u32 hsic_ramsize;	/* ROM-reported RAM, bounds the HSIC image */
	const struct brcmf_usb_hsic_chip *hsic_chip;
	struct device *dev;
	struct completion dev_init_done;

	int ctl_in_pipe, ctl_out_pipe;
	struct urb *ctl_urb; /* URB for control endpoint */
	struct usb_ctrlrequest ctl_write;
	struct usb_ctrlrequest ctl_read;
	u32 ctl_urb_actual_length;
	int ctl_urb_status;
	int ctl_completed;
	wait_queue_head_t ioctl_resp_wait;
	ulong ctl_op;
	u8 ifnum;

	struct urb *bulk_urb; /* used for FW download */

	struct brcmf_mp_device *settings;
};

static int brcmf_usb_rx_refill(struct brcmf_usbdev_info *devinfo,
			       struct brcmf_usbreq  *req);

static struct brcmf_usbdev *brcmf_usb_get_buspub(struct device *dev)
{
	struct brcmf_bus *bus_if = dev_get_drvdata(dev);
	return bus_if->bus_priv.usb;
}

static struct brcmf_usbdev_info *brcmf_usb_get_businfo(struct device *dev)
{
	return brcmf_usb_get_buspub(dev)->devinfo;
}

/* The bus device is a usb_device, not a usb_interface container. */
static struct usb_interface *
brcmf_usb_get_interface(struct brcmf_usbdev_info *devinfo)
{
	if (!devinfo || !devinfo->usbdev)
		return NULL;
	return usb_ifnum_to_if(devinfo->usbdev, devinfo->ifnum);
}

static int brcmf_usb_ioctl_resp_wait(struct brcmf_usbdev_info *devinfo)
{
	return wait_event_timeout(devinfo->ioctl_resp_wait,
				  devinfo->ctl_completed, IOCTL_RESP_TIMEOUT);
}

static void brcmf_usb_ioctl_resp_wake(struct brcmf_usbdev_info *devinfo)
{
	wake_up(&devinfo->ioctl_resp_wait);
}

static void
brcmf_usb_ctl_complete(struct brcmf_usbdev_info *devinfo, int type, int status)
{
	brcmf_dbg(USB, "Enter, status=%d\n", status);

	if (unlikely(devinfo == NULL))
		return;

	if (type == BRCMF_USB_CBCTL_READ) {
		if (status == 0)
			devinfo->bus_pub.stats.rx_ctlpkts++;
		else
			devinfo->bus_pub.stats.rx_ctlerrs++;
	} else if (type == BRCMF_USB_CBCTL_WRITE) {
		if (status == 0)
			devinfo->bus_pub.stats.tx_ctlpkts++;
		else
			devinfo->bus_pub.stats.tx_ctlerrs++;
	}

	devinfo->ctl_urb_status = status;
	devinfo->ctl_completed = true;
	brcmf_usb_ioctl_resp_wake(devinfo);
}

static void
brcmf_usb_ctlread_complete(struct urb *urb)
{
	struct brcmf_usbdev_info *devinfo =
		(struct brcmf_usbdev_info *)urb->context;

	brcmf_dbg(USB, "Enter\n");
	devinfo->ctl_urb_actual_length = urb->actual_length;
	brcmf_usb_ctl_complete(devinfo, BRCMF_USB_CBCTL_READ,
		urb->status);
}

static void
brcmf_usb_ctlwrite_complete(struct urb *urb)
{
	struct brcmf_usbdev_info *devinfo =
		(struct brcmf_usbdev_info *)urb->context;

	brcmf_dbg(USB, "Enter\n");
	brcmf_usb_ctl_complete(devinfo, BRCMF_USB_CBCTL_WRITE,
		urb->status);
}

static int
brcmf_usb_send_ctl(struct brcmf_usbdev_info *devinfo, u8 *buf, int len)
{
	int ret;
	u16 size;

	brcmf_dbg(USB, "Enter\n");
	if (devinfo == NULL || buf == NULL ||
	    len == 0 || devinfo->ctl_urb == NULL)
		return -EINVAL;

	size = len;
	devinfo->ctl_write.wLength = cpu_to_le16p(&size);
	devinfo->ctl_urb->transfer_buffer_length = size;
	devinfo->ctl_urb_status = 0;
	devinfo->ctl_urb_actual_length = 0;

	usb_fill_control_urb(devinfo->ctl_urb,
		devinfo->usbdev,
		devinfo->ctl_out_pipe,
		(unsigned char *) &devinfo->ctl_write,
		buf, size,
		(usb_complete_t)brcmf_usb_ctlwrite_complete,
		devinfo);

	ret = usb_submit_urb(devinfo->ctl_urb, GFP_ATOMIC);
	if (ret < 0)
		brcmf_err("usb_submit_urb failed %d\n", ret);

	return ret;
}

static int
brcmf_usb_recv_ctl(struct brcmf_usbdev_info *devinfo, u8 *buf, int len)
{
	int ret;
	u16 size;

	brcmf_dbg(USB, "Enter\n");
	if ((devinfo == NULL) || (buf == NULL) || (len == 0)
		|| (devinfo->ctl_urb == NULL))
		return -EINVAL;

	size = len;
	devinfo->ctl_read.wLength = cpu_to_le16p(&size);
	devinfo->ctl_urb->transfer_buffer_length = size;

	devinfo->ctl_read.bRequestType = USB_DIR_IN
		| USB_TYPE_CLASS | USB_RECIP_INTERFACE;
	devinfo->ctl_read.bRequest = 1;

	usb_fill_control_urb(devinfo->ctl_urb,
		devinfo->usbdev,
		devinfo->ctl_in_pipe,
		(unsigned char *) &devinfo->ctl_read,
		buf, size,
		(usb_complete_t)brcmf_usb_ctlread_complete,
		devinfo);

	ret = usb_submit_urb(devinfo->ctl_urb, GFP_ATOMIC);
	if (ret < 0)
		brcmf_err("usb_submit_urb failed %d\n", ret);

	return ret;
}

static int brcmf_usb_tx_ctlpkt(struct device *dev, u8 *buf, u32 len)
{
	int err = 0;
	int timeout = 0;
	struct brcmf_usbdev_info *devinfo = brcmf_usb_get_businfo(dev);
	struct usb_interface *intf = brcmf_usb_get_interface(devinfo);

	brcmf_dbg(USB, "Enter\n");

	if (!intf)
		return -ENODEV;
	err = usb_autopm_get_interface(intf);
	if (err)
		goto out;

	if (devinfo->bus_pub.state != BRCMFMAC_USB_STATE_UP) {
		err = -EIO;
		goto fail;
	}

	if (test_and_set_bit(0, &devinfo->ctl_op)) {
		err = -EIO;
		goto fail;
	}

	devinfo->ctl_completed = false;
	err = brcmf_usb_send_ctl(devinfo, buf, len);
	if (err) {
		brcmf_err("fail %d bytes: %d\n", err, len);
		clear_bit(0, &devinfo->ctl_op);
		goto fail;
	}
	timeout = brcmf_usb_ioctl_resp_wait(devinfo);
	if (!timeout) {
		brcmf_err("Txctl wait timed out\n");
		usb_kill_urb(devinfo->ctl_urb);
		err = -EIO;
		goto fail;
	}
	clear_bit(0, &devinfo->ctl_op);

fail:
	usb_autopm_put_interface(intf);
out:
	return err;
}

static int brcmf_usb_rx_ctlpkt(struct device *dev, u8 *buf, u32 len)
{
	int err = 0;
	int timeout = 0;
	struct brcmf_usbdev_info *devinfo = brcmf_usb_get_businfo(dev);
	struct usb_interface *intf = brcmf_usb_get_interface(devinfo);

	brcmf_dbg(USB, "Enter\n");

	if (!intf)
		return -ENODEV;
	err = usb_autopm_get_interface(intf);
	if (err)
		goto out;

	if (devinfo->bus_pub.state != BRCMFMAC_USB_STATE_UP) {
		err = -EIO;
		goto fail;
	}

	if (test_and_set_bit(0, &devinfo->ctl_op)) {
		err = -EIO;
		goto fail;
	}

	devinfo->ctl_completed = false;
	err = brcmf_usb_recv_ctl(devinfo, buf, len);
	if (err) {
		brcmf_err("fail %d bytes: %d\n", err, len);
		clear_bit(0, &devinfo->ctl_op);
		goto fail;
	}
	timeout = brcmf_usb_ioctl_resp_wait(devinfo);
	err = devinfo->ctl_urb_status;
	if (!timeout) {
		brcmf_err("rxctl wait timed out\n");
		usb_kill_urb(devinfo->ctl_urb);
		err = -EIO;
		goto fail;
	}
	clear_bit(0, &devinfo->ctl_op);
fail:
	usb_autopm_put_interface(intf);
	if (!err)
		return devinfo->ctl_urb_actual_length;
out:
	return err;
}

static struct brcmf_usbreq *brcmf_usb_deq(struct brcmf_usbdev_info *devinfo,
					  struct list_head *q, int *counter)
{
	unsigned long flags;
	struct brcmf_usbreq  *req;
	spin_lock_irqsave(&devinfo->qlock, flags);
	if (list_empty(q)) {
		spin_unlock_irqrestore(&devinfo->qlock, flags);
		return NULL;
	}
	req = list_entry(q->next, struct brcmf_usbreq, list);
	list_del_init(q->next);
	if (counter)
		(*counter)--;
	spin_unlock_irqrestore(&devinfo->qlock, flags);
	return req;

}

static void brcmf_usb_enq(struct brcmf_usbdev_info *devinfo,
			  struct list_head *q, struct brcmf_usbreq *req,
			  int *counter)
{
	unsigned long flags;
	spin_lock_irqsave(&devinfo->qlock, flags);
	list_add_tail(&req->list, q);
	if (counter)
		(*counter)++;
	spin_unlock_irqrestore(&devinfo->qlock, flags);
}

static struct brcmf_usbreq *
brcmf_usbdev_qinit(struct list_head *q, int qsize)
{
	int i;
	struct brcmf_usbreq *req, *reqs;

	reqs = kzalloc_objs(struct brcmf_usbreq, qsize, GFP_ATOMIC);
	if (reqs == NULL)
		return NULL;

	req = reqs;

	for (i = 0; i < qsize; i++) {
		req->urb = usb_alloc_urb(0, GFP_ATOMIC);
		if (!req->urb)
			goto fail;

		INIT_LIST_HEAD(&req->list);
		list_add_tail(&req->list, q);
		req++;
	}
	return reqs;
fail:
	brcmf_err("fail!\n");
	while (!list_empty(q)) {
		req = list_entry(q->next, struct brcmf_usbreq, list);
		if (req)
			usb_free_urb(req->urb);
		list_del(q->next);
	}
	kfree(reqs);
	return NULL;

}

static void brcmf_usb_free_q(struct list_head *q)
{
	struct brcmf_usbreq *req, *next;

	list_for_each_entry_safe(req, next, q, list) {
		if (!req->urb) {
			brcmf_err("bad req\n");
			break;
		}
		usb_free_urb(req->urb);
		list_del_init(&req->list);
	}
}

static void brcmf_usb_del_fromq(struct brcmf_usbdev_info *devinfo,
				struct brcmf_usbreq *req)
{
	unsigned long flags;

	spin_lock_irqsave(&devinfo->qlock, flags);
	list_del_init(&req->list);
	spin_unlock_irqrestore(&devinfo->qlock, flags);
}


static void brcmf_usb_tx_complete(struct urb *urb)
{
	struct brcmf_usbreq *req = (struct brcmf_usbreq *)urb->context;
	struct brcmf_usbdev_info *devinfo = req->devinfo;
	unsigned long flags;

	brcmf_dbg(USB, "Enter, urb->status=%d, skb=%p\n", urb->status,
		  req->skb);
	brcmf_usb_del_fromq(devinfo, req);

	brcmf_proto_bcdc_txcomplete(devinfo->dev, req->skb, urb->status == 0);
	req->skb = NULL;
	brcmf_usb_enq(devinfo, &devinfo->tx_freeq, req, &devinfo->tx_freecount);
	spin_lock_irqsave(&devinfo->tx_flowblock_lock, flags);
	if (devinfo->tx_freecount > devinfo->tx_high_watermark &&
		devinfo->tx_flowblock) {
		brcmf_proto_bcdc_txflowblock(devinfo->dev, false);
		devinfo->tx_flowblock = false;
	}
	spin_unlock_irqrestore(&devinfo->tx_flowblock_lock, flags);
}

static void brcmf_usb_rx_complete(struct urb *urb)
{
	struct brcmf_usbreq  *req = (struct brcmf_usbreq *)urb->context;
	struct brcmf_usbdev_info *devinfo = req->devinfo;
	struct sk_buff *skb;

	brcmf_dbg(USB, "Enter, urb->status=%d\n", urb->status);
	brcmf_usb_del_fromq(devinfo, req);
	skb = req->skb;
	req->skb = NULL;

	/* zero length packets indicate usb "failure". Do not refill */
	if (urb->status != 0 || !urb->actual_length) {
		brcmu_pkt_buf_free_skb(skb);
		brcmf_usb_enq(devinfo, &devinfo->rx_freeq, req, NULL);
		return;
	}

	if (devinfo->bus_pub.state == BRCMFMAC_USB_STATE_UP ||
	    devinfo->bus_pub.state == BRCMFMAC_USB_STATE_SLEEP) {
		skb_put(skb, urb->actual_length);
		brcmf_rx_frame(devinfo->dev, skb, true, true);
		brcmf_usb_rx_refill(devinfo, req);
		usb_mark_last_busy(urb->dev);
	} else {
		brcmu_pkt_buf_free_skb(skb);
		brcmf_usb_enq(devinfo, &devinfo->rx_freeq, req, NULL);
	}
	return;

}

static int brcmf_usb_rx_refill(struct brcmf_usbdev_info *devinfo,
			       struct brcmf_usbreq  *req)
{
	struct sk_buff *skb;
	int ret;

	if (!req || !devinfo)
		return -EINVAL;

	skb = dev_alloc_skb(devinfo->bus_pub.bus_mtu);
	if (!skb) {
		ret = -ENOMEM;
		goto park;
	}
	req->skb = skb;

	usb_fill_bulk_urb(req->urb, devinfo->usbdev, devinfo->rx_pipe,
			  skb->data, skb_tailroom(skb), brcmf_usb_rx_complete,
			  req);
	req->devinfo = devinfo;
	brcmf_usb_enq(devinfo, &devinfo->rx_postq, req, NULL);

	ret = usb_submit_urb(req->urb, GFP_ATOMIC);
	if (!ret)
		return 0;

	brcmf_usb_del_fromq(devinfo, req);
	brcmu_pkt_buf_free_skb(req->skb);
	req->skb = NULL;
park:
	brcmf_usb_enq(devinfo, &devinfo->rx_freeq, req, NULL);
	/* Nothing else posts a parked request while the bus stays up. */
	if (ret == -ENOMEM && devinfo->bus_pub.state == BRCMFMAC_USB_STATE_UP)
		schedule_delayed_work(&devinfo->rx_refill_work,
				      msecs_to_jiffies(BRCMF_USB_RX_RETRY_MS));
	return ret;
}

static void brcmf_usb_rx_fill_all(struct brcmf_usbdev_info *devinfo)
{
	struct brcmf_usbreq *req;

	if (devinfo->bus_pub.state != BRCMFMAC_USB_STATE_UP) {
		brcmf_err("bus is not up=%d\n", devinfo->bus_pub.state);
		return;
	}
	/* A failed refill puts its request back on rx_freeq: stop there. */
	while ((req = brcmf_usb_deq(devinfo, &devinfo->rx_freeq, NULL)) != NULL)
		if (brcmf_usb_rx_refill(devinfo, req))
			break;
}

static void brcmf_usb_rx_refill_work(struct work_struct *work)
{
	struct brcmf_usbdev_info *devinfo =
		container_of(to_delayed_work(work), struct brcmf_usbdev_info,
			     rx_refill_work);

	if (devinfo->bus_pub.state == BRCMFMAC_USB_STATE_UP)
		brcmf_usb_rx_fill_all(devinfo);
}

static void
brcmf_usb_state_change(struct brcmf_usbdev_info *devinfo, int state)
{
	struct brcmf_bus *bcmf_bus = devinfo->bus_pub.bus;

	brcmf_dbg(USB, "Enter, current state=%d, new state=%d\n",
		  devinfo->bus_pub.state, state);

	if (devinfo->bus_pub.state == state)
		return;

	devinfo->bus_pub.state = state;

	/* update state of upper layer */
	if (state == BRCMFMAC_USB_STATE_DOWN) {
		brcmf_dbg(USB, "DBUS is down\n");
		brcmf_bus_change_state(bcmf_bus, BRCMF_BUS_DOWN);
	} else if (state == BRCMFMAC_USB_STATE_UP) {
		brcmf_dbg(USB, "DBUS is up\n");
		brcmf_bus_change_state(bcmf_bus, BRCMF_BUS_UP);
	} else {
		brcmf_dbg(USB, "DBUS current state=%d\n", state);
	}
}

static int brcmf_usb_tx(struct device *dev, struct sk_buff *skb)
{
	struct brcmf_usbdev_info *devinfo = brcmf_usb_get_businfo(dev);
	struct brcmf_usbreq  *req;
	int ret;
	unsigned long flags;
	struct usb_interface *intf = brcmf_usb_get_interface(devinfo);

	if (!intf)
		return -ENODEV;
	ret = usb_autopm_get_interface(intf);
	if (ret)
		goto out;

	brcmf_dbg(USB, "Enter, skb=%p\n", skb);
	if (devinfo->bus_pub.state != BRCMFMAC_USB_STATE_UP) {
		ret = -EIO;
		goto fail;
	}

	req = brcmf_usb_deq(devinfo, &devinfo->tx_freeq,
					&devinfo->tx_freecount);
	if (!req) {
		brcmf_err("no req to send\n");
		ret = -ENOMEM;
		goto fail;
	}

	req->skb = skb;
	req->devinfo = devinfo;
	usb_fill_bulk_urb(req->urb, devinfo->usbdev, devinfo->tx_pipe,
			  skb->data, skb->len, brcmf_usb_tx_complete, req);
	req->urb->transfer_flags |= URB_ZERO_PACKET;
	brcmf_usb_enq(devinfo, &devinfo->tx_postq, req, NULL);
	ret = usb_submit_urb(req->urb, GFP_ATOMIC);
	if (ret) {
		brcmf_err("brcmf_usb_tx usb_submit_urb FAILED\n");
		brcmf_usb_del_fromq(devinfo, req);
		req->skb = NULL;
		brcmf_usb_enq(devinfo, &devinfo->tx_freeq, req,
			      &devinfo->tx_freecount);
		goto fail;
	}

	spin_lock_irqsave(&devinfo->tx_flowblock_lock, flags);
	if (devinfo->tx_freecount < devinfo->tx_low_watermark &&
	    !devinfo->tx_flowblock) {
		brcmf_proto_bcdc_txflowblock(dev, true);
		devinfo->tx_flowblock = true;
	}
	spin_unlock_irqrestore(&devinfo->tx_flowblock_lock, flags);

fail:
	usb_autopm_put_interface(intf);
out:
	return ret;
}


/*
 * Cascadia: Apple's BCM4334 firmware posts a notification on the interrupt
 * IN endpoint for every control response.  Nothing here ever read it, so the
 * first one stayed pending, the firmware logged "Intr pkt in use" for each
 * one after, and its 1 KB console held nothing else.  Keep an URB posted and
 * throw the notifications away -- the control path polls anyway.
 */
#define BRCMF_USB_INTR_LEN	64

static void brcmf_usb_intr_complete(struct urb *urb)
{
	struct brcmf_usbdev_info *devinfo = urb->context;

	if (urb->status == -ENOENT || urb->status == -ECONNRESET ||
	    urb->status == -ESHUTDOWN || urb->status == -ENODEV ||
	    urb->status == -EPROTO)
		return;
	if (!urb->status && devinfo->intr_count++ < 4)
		brcmf_dbg(USB, "intr %d bytes: %*ph\n", urb->actual_length,
			  min_t(int, urb->actual_length, 16), devinfo->intr_buf);
	usb_submit_urb(urb, GFP_ATOMIC);
}

static void brcmf_usb_intr_start(struct brcmf_usbdev_info *devinfo)
{
	int ret;

	if (!devinfo->intr_pipe)
		return;
	if (!devinfo->intr_urb) {
		devinfo->intr_buf = kmalloc(BRCMF_USB_INTR_LEN, GFP_KERNEL);
		devinfo->intr_urb = usb_alloc_urb(0, GFP_KERNEL);
		if (!devinfo->intr_buf || !devinfo->intr_urb) {
			usb_free_urb(devinfo->intr_urb);
			kfree(devinfo->intr_buf);
			devinfo->intr_urb = NULL;
			devinfo->intr_buf = NULL;
			return;
		}
	}
	usb_fill_int_urb(devinfo->intr_urb, devinfo->usbdev, devinfo->intr_pipe,
			 devinfo->intr_buf, BRCMF_USB_INTR_LEN,
			 brcmf_usb_intr_complete, devinfo, devinfo->intr_interval);
	ret = usb_submit_urb(devinfo->intr_urb, GFP_KERNEL);
	if (ret)
		brcmf_err("interrupt endpoint: submit failed, %d\n", ret);
}

static int brcmf_usb_up(struct device *dev)
{
	struct brcmf_usbdev_info *devinfo = brcmf_usb_get_businfo(dev);

	brcmf_dbg(USB, "Enter\n");
	if (devinfo->bus_pub.state == BRCMFMAC_USB_STATE_UP)
		return 0;

	/* Success, indicate devinfo is fully up */
	brcmf_usb_state_change(devinfo, BRCMFMAC_USB_STATE_UP);

	if (devinfo->ctl_urb) {
		devinfo->ctl_in_pipe = usb_rcvctrlpipe(devinfo->usbdev, 0);
		devinfo->ctl_out_pipe = usb_sndctrlpipe(devinfo->usbdev, 0);

		/* CTL Write */
		devinfo->ctl_write.bRequestType =
			USB_DIR_OUT | USB_TYPE_CLASS | USB_RECIP_INTERFACE;
		devinfo->ctl_write.bRequest = 0;
		devinfo->ctl_write.wValue = cpu_to_le16(0);
		devinfo->ctl_write.wIndex = cpu_to_le16(devinfo->ifnum);

		/* CTL Read */
		devinfo->ctl_read.bRequestType =
			USB_DIR_IN | USB_TYPE_CLASS | USB_RECIP_INTERFACE;
		devinfo->ctl_read.bRequest = 1;
		devinfo->ctl_read.wValue = cpu_to_le16(0);
		devinfo->ctl_read.wIndex = cpu_to_le16(devinfo->ifnum);
	}
	brcmf_usb_intr_start(devinfo);
	brcmf_usb_rx_fill_all(devinfo);
	return 0;
}

/* The caller has moved the bus out of BRCMFMAC_USB_STATE_UP. */
static void brcmf_cancel_all_urbs(struct brcmf_usbdev_info *devinfo)
{
	int i;

	cancel_delayed_work_sync(&devinfo->rx_refill_work);
	if (devinfo->ctl_urb)
		usb_kill_urb(devinfo->ctl_urb);
	if (devinfo->bulk_urb)
		usb_kill_urb(devinfo->bulk_urb);
	if (devinfo->intr_urb)
		usb_kill_urb(devinfo->intr_urb);
	if (devinfo->tx_reqs)
		for (i = 0; i < devinfo->bus_pub.ntxq; i++)
			usb_kill_urb(devinfo->tx_reqs[i].urb);
	if (devinfo->rx_reqs)
		for (i = 0; i < devinfo->bus_pub.nrxq; i++)
			usb_kill_urb(devinfo->rx_reqs[i].urb);
	/* A completion that still saw the bus up may have queued it again. */
	cancel_delayed_work_sync(&devinfo->rx_refill_work);
}

static void brcmf_usb_down(struct device *dev)
{
	struct brcmf_usbdev_info *devinfo = brcmf_usb_get_businfo(dev);

	brcmf_dbg(USB, "Enter\n");
	if (devinfo == NULL)
		return;

	if (devinfo->bus_pub.state == BRCMFMAC_USB_STATE_DOWN)
		return;

	brcmf_usb_state_change(devinfo, BRCMFMAC_USB_STATE_DOWN);

	brcmf_cancel_all_urbs(devinfo);
}

static void
brcmf_usb_sync_complete(struct urb *urb)
{
	struct brcmf_usbdev_info *devinfo =
			(struct brcmf_usbdev_info *)urb->context;

	devinfo->ctl_completed = true;
	brcmf_usb_ioctl_resp_wake(devinfo);
}

/* The BCM43241 boot ROM on the HSIC port of a machine that describes one. */
static bool brcmf_usb_hsic_radio(struct usb_device *udev)
{
	struct device_node *np;
	bool described;

	if (le16_to_cpu(udev->descriptor.idVendor) != BRCM_USB_VENDOR_ID_BROADCOM ||
	    (le16_to_cpu(udev->descriptor.idProduct) != BRCM_USB_APPLE_HSIC_DEVICE_ID &&
	     le16_to_cpu(udev->descriptor.idProduct) != BRCM_USB_APPLE_HSIC_43342_DEVICE_ID))
		return false;
	np = of_find_compatible_node(NULL, NULL, "apple,s5l8960x-hsic-wlan");
	described = np && of_device_is_available(np);
	of_node_put(np);
	return described;
}

/*
 * The radios of the A5 and A5X iPads (iPad mini 1, iPad 3) on their HSIC
 * port. They are known by their product ID alone, take the default firmware
 * name with the board's NVRAM appended to the image, and their HOST_READY
 * line is a GPIO of the port's device tree node.
 */
static bool brcmf_usb_s5l_hsic_radio(struct usb_device *udev)
{
	u16 pid = le16_to_cpu(udev->descriptor.idProduct);

	return le16_to_cpu(udev->descriptor.idVendor) == BRCM_USB_VENDOR_ID_BROADCOM &&
	       (pid == BRCM_USB_4334_HSIC_DEVICE_ID ||
		pid == BRCM_USB_4330_HSIC_DEVICE_ID);
}

/* An A7 radio: per-board firmware, boot ROM check, HOST_READY by its owner. */
static bool brcmf_usb_is_a7_hsic(struct brcmf_usbdev_info *devinfo)
{
	return devinfo && brcmf_usb_hsic_radio(devinfo->usbdev);
}

/* Any radio on an HSIC port: it cannot drop off the bus and come back. */
static bool brcmf_usb_is_hsic(struct brcmf_usbdev_info *devinfo)
{
	return devinfo && (brcmf_usb_hsic_radio(devinfo->usbdev) ||
			   brcmf_usb_s5l_hsic_radio(devinfo->usbdev));
}

static int brcmf_usb_dl_cmd(struct brcmf_usbdev_info *devinfo, u8 cmd,
			    void *buffer, int buflen)
{
	int ret;
	char *tmpbuf = NULL;
	u16 size;

	if (!devinfo || !devinfo->ctl_urb) {
		ret = -EINVAL;
		goto err;
	}

	tmpbuf = kmalloc(buflen, GFP_ATOMIC);
	if (!tmpbuf) {
		ret = -ENOMEM;
		goto err;
	}

	size = buflen;
	devinfo->ctl_urb->transfer_buffer_length = size;

	devinfo->ctl_read.wLength = cpu_to_le16p(&size);
	devinfo->ctl_read.bRequestType = USB_DIR_IN | USB_TYPE_VENDOR |
		USB_RECIP_INTERFACE;
	devinfo->ctl_read.bRequest = cmd;
	/* Cascadia: iOS sends every boot-loader command, DL_GO included,
	 * with wValue 1 to the iPad's BCM4334 */
	devinfo->ctl_read.wValue = cpu_to_le16(brcmf_usb_is_hsic(devinfo));

	usb_fill_control_urb(devinfo->ctl_urb,
		devinfo->usbdev,
		usb_rcvctrlpipe(devinfo->usbdev, 0),
		(unsigned char *) &devinfo->ctl_read,
		(void *) tmpbuf, size,
		(usb_complete_t)brcmf_usb_sync_complete, devinfo);

	devinfo->ctl_completed = false;
	ret = usb_submit_urb(devinfo->ctl_urb, GFP_ATOMIC);
	if (ret < 0) {
		brcmf_err("usb_submit_urb failed %d\n", ret);
		goto err;
	}

	if (!brcmf_usb_ioctl_resp_wait(devinfo)) {
		usb_kill_urb(devinfo->ctl_urb);
		ret = -ETIMEDOUT;
		goto err;
	}
 if (devinfo->ctl_urb->status) {
  ret = devinfo->ctl_urb->status;
  goto err;
 }
 /* The boot ROMs of the A5 and A5X radios may answer with less than was
  * asked for; what they leave out stays as the caller set it. */
 if (devinfo->ctl_urb->actual_length != buflen &&
     (!brcmf_usb_s5l_hsic_radio(devinfo->usbdev) ||
      !devinfo->ctl_urb->actual_length)) {
  ret = -EREMOTEIO;
  goto err;
 }
 if (devinfo->ctl_urb->actual_length != buflen)
  brcmf_dbg(USB, "dl cmd %u: %u of %d bytes\n", cmd,
	    devinfo->ctl_urb->actual_length, buflen);
 memcpy(buffer, tmpbuf, devinfo->ctl_urb->actual_length);
 devinfo->ctl_read.wValue = cpu_to_le16(0);
 kfree(tmpbuf);
 return 0;

err:
 if (devinfo) devinfo->ctl_read.wValue = cpu_to_le16(0);
 kfree(tmpbuf);
 brcmf_err("dl cmd %u failed: err=%d\n", cmd, ret);
	return ret;
}

/* Cascadia: HOST_READY high -- the host awake -- and with cycle, low for a
 * moment first: the host asleep, and awake again.  The firmware has to
 * start with the host awake, and see it wake once after, to talk.  The line
 * is the port's DT child node's apple,host-ready-gpios. */
static int brcmf_usb_s5l_host_ready(struct usb_device *udev, bool cycle)
{
	struct gpio_desc *hr;

	hr = gpiod_get_optional(&udev->dev, "apple,host-ready", GPIOD_ASIS);
	if (IS_ERR_OR_NULL(hr)) {
		brcmf_err("no HOST_READY line: %ld\n", PTR_ERR(hr));
		return 0;
	}
	if (cycle) {
		gpiod_direction_output(hr, 0);
		msleep(20);
	}
	gpiod_direction_output(hr, 1);
	msleep(20);
	gpiod_put(hr);
	return 0;
}

static int brcmf_usb_hsic_host_ready(struct usb_device *udev, bool cycle)
{
	int (*host_ready)(struct usb_device *udev, bool cycle);
	int ret;

	if (brcmf_usb_s5l_hsic_radio(udev))
		return brcmf_usb_s5l_host_ready(udev, cycle);

	host_ready = symbol_get(apple_a7_wlan_host_ready);
	if (!host_ready) {
		brcmf_err("HSIC: apple-a7-wlan transport is not loaded\n");
		return -ENODEV;
	}
	ret = host_ready(udev, cycle);
	symbol_put(apple_a7_wlan_host_ready);
	return ret;
}

/* Check the boot ROM identity of the HSIC radio. */
static int brcmf_usb_hsic_rom(struct brcmf_usbdev_info *devinfo,
			      const struct bootrom_id_le *id)
{
	u32 chipid = le32_to_cpu(id->chip), chiprev = le32_to_cpu(id->chiprev);
	u32 ramsize = le32_to_cpu(id->ramsize), remap = le32_to_cpu(id->remapbase);
	unsigned int i;
	bool j72 = chiprev == BRCMF_USB_HSIC_ROM_REV &&
		   ramsize == BRCMF_USB_HSIC_ROM_RAMSIZE &&
		   remap == BRCMF_USB_HSIC_ROM_REMAP;

	if (chipid == BRCMF_POSTBOOT_ID)
		return 0;
	for (i = 0; i < ARRAY_SIZE(brcmf_usb_hsic_chips); i++)
		if (brcmf_usb_hsic_chips[i].chip == chipid)
			devinfo->hsic_chip = &brcmf_usb_hsic_chips[i];
	if (!devinfo->hsic_chip) {
		brcmf_err("HSIC ROM chip %#x rev %u ram %#x remap %#x is not known\n",
			  chipid, chiprev, ramsize, remap);
		return -ENODEV;
	}
	if (!j72)
		brcmf_info("HSIC ROM rev %u ram %#x remap %#x, J72 measured rev %u ram %#x remap %#x\n",
			   chiprev, ramsize, remap, BRCMF_USB_HSIC_ROM_REV,
			   BRCMF_USB_HSIC_ROM_RAMSIZE, BRCMF_USB_HSIC_ROM_REMAP);
	/* chiprev selects the firmware by BIT(chiprev) */
	if (chiprev >= 32 || !ramsize || ramsize > devinfo->hsic_chip->max_ramsize)
		return -ENODEV;
	devinfo->hsic_ramsize = ramsize;
	return 0;
}

static int brcmf_usb_dlneeded(struct brcmf_usbdev_info *devinfo)
{
 struct bootrom_id_le id = {};
 u32 chipid, chiprev;
 int ret;
 if (!devinfo) return -EINVAL;
 ret = brcmf_usb_dl_cmd(devinfo, DL_GETVER, &id, sizeof(id));
 if (ret) return ret;
 chipid = le32_to_cpu(id.chip);
 chiprev = le32_to_cpu(id.chiprev);
 if (brcmf_usb_is_a7_hsic(devinfo)) {
  ret = brcmf_usb_hsic_rom(devinfo, &id);
  if (ret) return ret;
  devinfo->bus_pub.devid = devinfo->hsic_chip ? devinfo->hsic_chip->chip :
				 BRCM_CC_43241_CHIP_ID;
  devinfo->bus_pub.chiprev = chiprev;
 }
 if (chipid == BRCMF_POSTBOOT_ID) {
  if (!brcmf_usb_is_hsic(devinfo)) {
   ret = brcmf_usb_dl_cmd(devinfo, DL_RESETCFG, &id, sizeof(id));
   if (ret) return ret;
  }
  return 0;
 }
 devinfo->bus_pub.devid = chipid;
 devinfo->bus_pub.chiprev = chiprev;
 return 1;
}

static int
brcmf_usb_resetcfg(struct brcmf_usbdev_info *devinfo)
{
	struct bootrom_id_le id;
	u32 loop_cnt;
	int err;

	brcmf_dbg(USB, "Enter\n");

	loop_cnt = 0;
	do {
		mdelay(BRCMF_USB_RESET_GETVER_SPINWAIT);
		loop_cnt++;
		id.chip = cpu_to_le32(0xDEAD);       /* Get the ID */
		err = brcmf_usb_dl_cmd(devinfo, DL_GETVER, &id, sizeof(id));
		if ((err) && (err != -ETIMEDOUT))
			return err;
		if (id.chip == cpu_to_le32(BRCMF_POSTBOOT_ID))
			break;
	} while (loop_cnt < BRCMF_USB_RESET_GETVER_LOOP_CNT);

	if (id.chip == cpu_to_le32(BRCMF_POSTBOOT_ID)) {
		brcmf_dbg(USB, "postboot chip 0x%x/rev 0x%x\n",
			  le32_to_cpu(id.chip), le32_to_cpu(id.chiprev));

		brcmf_usb_dl_cmd(devinfo, DL_RESETCFG, &id, sizeof(id));
		return 0;
	} else {
		brcmf_err("Cannot talk to Dongle. Firmware is not UP, %d ms\n",
			  BRCMF_USB_RESET_GETVER_SPINWAIT * loop_cnt);
		return -EINVAL;
	}
}


static int
brcmf_usb_dl_send_bulk(struct brcmf_usbdev_info *devinfo, void *buffer, int len)
{
	int ret;

	if ((devinfo == NULL) || (devinfo->bulk_urb == NULL))
		return -EINVAL;

	/* Prepare the URB */
	usb_fill_bulk_urb(devinfo->bulk_urb, devinfo->usbdev,
			  devinfo->tx_pipe, buffer, len,
			  (usb_complete_t)brcmf_usb_sync_complete, devinfo);

	devinfo->bulk_urb->transfer_flags |= URB_ZERO_PACKET;

	devinfo->ctl_completed = false;
	ret = usb_submit_urb(devinfo->bulk_urb, GFP_ATOMIC);
	if (ret) {
		brcmf_err("usb_submit_urb failed %d\n", ret);
		return ret;
	}
 ret = brcmf_usb_ioctl_resp_wait(devinfo);
 if (!ret) {
  usb_kill_urb(devinfo->bulk_urb);
  return -ETIMEDOUT;
 }
 if (devinfo->bulk_urb->status) return devinfo->bulk_urb->status;
 if (devinfo->bulk_urb->actual_length != len) return -EREMOTEIO;
 return 0;
}

static int
brcmf_usb_dl_writeimage(struct brcmf_usbdev_info *devinfo, u8 *fw, int fwlen)
{
	unsigned int sendlen, sent, dllen;
	char *bulkchunk = NULL, *dlpos;
	struct rdl_state_le state;
	u32 rdlstate, rdlbytes;
	int err = 0;
 unsigned long deadline = jiffies + msecs_to_jiffies(30000);

	brcmf_dbg(USB, "Enter, fw %p, len %d\n", fw, fwlen);

	bulkchunk = kmalloc(TRX_RDL_CHUNK, GFP_ATOMIC);
	if (bulkchunk == NULL) {
		err = -ENOMEM;
		goto fail;
	}

	/* 1) Prepare USB boot loader for runtime image */
	err = brcmf_usb_dl_cmd(devinfo, DL_START, &state, sizeof(state));
	if (err)
		goto fail;

	rdlstate = le32_to_cpu(state.state);
	rdlbytes = le32_to_cpu(state.bytes);

	/* 2) Check we are in the Waiting state */
	if (rdlstate != DL_WAITING) {
		brcmf_err("Invalid DL state: %u\n", rdlstate);
		err = -EINVAL;
		goto fail;
	}
	sent = 0;
	dlpos = fw;
	dllen = fwlen;

	/* Get chip id and rev */
 while (rdlbytes != dllen) {
  if (time_after(jiffies, deadline)) { err = -ETIMEDOUT; goto fail; }
  if (rdlbytes > sent || rdlbytes > dllen) { err = -EPROTO; goto fail; }
		/* Wait until the usb device reports it received all
		 * the bytes we sent */
		if ((rdlbytes == sent) && (rdlbytes != dllen)) {
			sendlen = min(dllen - sent, TRX_RDL_CHUNK);

			/* simply avoid having to send a ZLP by ensuring we
			 * never have an even
			 * multiple of 64
			 */
			if (!(sendlen % 64))
				sendlen -= 4;

			/* send data */
			memcpy(bulkchunk, dlpos, sendlen);
			if (brcmf_usb_dl_send_bulk(devinfo, bulkchunk,
						   sendlen)) {
				brcmf_err("send_bulk failed\n");
				err = -EINVAL;
				goto fail;
			}

			dlpos += sendlen;
			sent += sendlen;
		}
		err = brcmf_usb_dl_cmd(devinfo, DL_GETSTATE, &state,
				       sizeof(state));
		if (err) {
			brcmf_err("DL_GETSTATE Failed\n");
			goto fail;
		}

		rdlstate = le32_to_cpu(state.state);
		rdlbytes = le32_to_cpu(state.bytes);
  if (rdlbytes > sent || rdlbytes > dllen) { err = -EPROTO; goto fail; }

		/* restart if an error is reported */
  if (rdlstate > DL_RUNNABLE || rdlstate == DL_BAD_HDR || rdlstate == DL_BAD_CRC) {
			brcmf_err("Bad Hdr or Bad CRC state %d\n",
				  rdlstate);
			err = -EINVAL;
			goto fail;
		}
	}

fail:
	kfree(bulkchunk);
	brcmf_dbg(USB, "Exit, err=%d\n", err);
	return err;
}

static int brcmf_usb_dlstart(struct brcmf_usbdev_info *devinfo, u8 *fw, int len)
{
	int err;

	brcmf_dbg(USB, "Enter\n");

	if (devinfo == NULL)
		return -EINVAL;

	if (devinfo->bus_pub.devid == 0xDEAD)
		return -EINVAL;

	err = brcmf_usb_dl_writeimage(devinfo, fw, len);
	if (err == 0)
		devinfo->bus_pub.state = BRCMFMAC_USB_STATE_DL_DONE;
	else
		devinfo->bus_pub.state = BRCMFMAC_USB_STATE_DL_FAIL;
	brcmf_dbg(USB, "Exit, err=%d\n", err);

	return err;
}

static int brcmf_usb_dlrun(struct brcmf_usbdev_info *devinfo)
{
	struct rdl_state_le state;

	brcmf_dbg(USB, "Enter\n");
	if (!devinfo)
		return -EINVAL;

	if (devinfo->bus_pub.devid == 0xDEAD)
		return -EINVAL;

	/* Check we are runnable */
	state.state = 0;
 if (brcmf_usb_dl_cmd(devinfo, DL_GETSTATE, &state, sizeof(state)))
  return -EIO;

 /* Start the image */
	if (state.state == cpu_to_le32(DL_RUNNABLE)) {
		/* The s5l radios may leave the boot ROM before they have
		 * finished answering this; whether the firmware came up is
		 * checked below, or by the probe after the bus reset. */
		if (brcmf_usb_dl_cmd(devinfo, DL_GO, &state, sizeof(state)) &&
		    !brcmf_usb_s5l_hsic_radio(devinfo->usbdev))
			return -ENODEV;
		/* J1: the BCM4330's firmware stays on the boot ROM's
		 * connection and answers there; a bus reset only loses
		 * it.  Wait up to 2 s for it, without DL_RESETCFG (iOS
		 * never sends it). */
		if (le16_to_cpu(devinfo->usbdev->descriptor.idProduct) ==
		    BRCM_USB_4330_HSIC_DEVICE_ID) {
			unsigned long end = jiffies + msecs_to_jiffies(2000);
			struct bootrom_id_le id;
			int err;

			do {
				msleep(50);
				id.chip = cpu_to_le32(0xDEAD);
				err = brcmf_usb_dl_cmd(devinfo, DL_GETVER, &id,
						       sizeof(id));
				/* until it is up, a request may fail in any
				 * way; only a device that is gone ends this */
				if (err == -ENODEV || err == -ESHUTDOWN)
					return err;
				if (!err && id.chip == cpu_to_le32(BRCMF_POSTBOOT_ID))
					return 0;
			} while (time_before(jiffies, end));
			brcmf_err("BCM4330 firmware did not come up\n");
			return -ENODEV;
		}
		/* Cascadia: on HSIC the firmware answers nothing on the boot
		 * ROM's connection; let it start, give up this device, and
		 * reset the bus (brcmf_usb_probe_phase2).  It enumerates
		 * again as the firmware, and probes with it running. */
		if (brcmf_usb_is_hsic(devinfo)) {
			msleep(BRCMF_USB_HSIC_BOOT_WAIT);
			devinfo->hsic_reenum = true;
			return -EAGAIN;
		}
		if (brcmf_usb_resetcfg(devinfo))
			return -ENODEV;
		/* The Dongle may go for re-enumeration. */
	} else {
		brcmf_err("Dongle not runnable\n");
		return -EINVAL;
	}
	brcmf_dbg(USB, "Exit\n");
	return 0;
}

static int
brcmf_usb_fw_download(struct brcmf_usbdev_info *devinfo)
{
	int err;
	struct usb_interface *intf;

	brcmf_dbg(USB, "Enter\n");
	if (!devinfo) {
		err = -ENODEV;
		goto out;
	}

	if (!devinfo->image) {
		brcmf_err("No firmware!\n");
		err = -ENOENT;
		goto out;
	}

	intf = brcmf_usb_get_interface(devinfo);
	if (!intf) {
		err = -ENODEV;
		goto out;
	}
	err = usb_autopm_get_interface(intf);
	if (err)
		goto out;

	err = brcmf_usb_dlstart(devinfo,
		(u8 *)devinfo->image, devinfo->image_len);
	if (err == 0)
		err = brcmf_usb_dlrun(devinfo);

	usb_autopm_put_interface(intf);
out:
	return err;
}


static void brcmf_usb_detach(struct brcmf_usbdev_info *devinfo)
{
	brcmf_dbg(USB, "Enter, devinfo %p\n", devinfo);

	/* free the URBS */
	brcmf_usb_free_q(&devinfo->rx_freeq);
	brcmf_usb_free_q(&devinfo->tx_freeq);

	usb_free_urb(devinfo->ctl_urb);
	usb_free_urb(devinfo->bulk_urb);
	usb_free_urb(devinfo->intr_urb);
	kfree(devinfo->intr_buf);

	kfree(devinfo->tx_reqs);
	kfree(devinfo->rx_reqs);

	if (devinfo->settings)
		brcmf_release_module_param(devinfo->settings);
}


/* nvram: the image has its NVRAM appended, the length in the TRX header --
 * the layout of Broadcom's own USB host driver (bcmdhd's dbus). */
static int check_file(const u8 *headers, bool nvram)
{
	struct trx_header_le *trx;
	int actual_len = -1;

	brcmf_dbg(USB, "Enter\n");
	/* Extract trx header */
	trx = (struct trx_header_le *) headers;
	if (trx->magic != cpu_to_le32(TRX_MAGIC))
		return -1;

	headers += sizeof(struct trx_header_le);

	if (le32_to_cpu(trx->flag_version) & TRX_UNCOMP_IMAGE) {
		actual_len = le32_to_cpu(trx->offsets[TRX_OFFSETS_DLFWLEN_IDX]);
		if (nvram)
			actual_len += le32_to_cpu(trx->offsets[TRX_OFFSETS_NVM_LEN_IDX]);
		return actual_len + sizeof(struct trx_header_le);
	}
	return -1;
}

/* HSIC: the whole file is downloaded, firmware plus appended NVRAM. */
static int check_hsic_file(const u8 *headers, size_t size, u32 ramsize)
{
 const struct trx_header_le *trx;
 u32 fwlen, nvlen;
 if (size < sizeof(*trx) || size > ramsize) return -EINVAL;
 trx = (const struct trx_header_le *)headers;
 if (le32_to_cpu(trx->magic) != TRX_MAGIC ||
     le32_to_cpu(trx->len) != size ||
     !(le32_to_cpu(trx->flag_version) & TRX_UNCOMP_IMAGE)) return -EINVAL;
 fwlen = le32_to_cpu(trx->offsets[TRX_OFFSETS_DLFWLEN_IDX]);
 nvlen = le32_to_cpu(trx->offsets[TRX_OFFSETS_NVM_LEN_IDX]);
 if (!fwlen || !nvlen || fwlen > size - sizeof(*trx) ||
     nvlen != size - sizeof(*trx) - fwlen) return -EINVAL;
 if (crc32_le(~0U, headers + 12, size - 12) != le32_to_cpu(trx->crc32))
  return -EBADMSG;
 return size;
}


static
struct brcmf_usbdev *brcmf_usb_attach(struct brcmf_usbdev_info *devinfo,
				      int nrxq, int ntxq)
{
	brcmf_dbg(USB, "Enter\n");

	devinfo->bus_pub.nrxq = nrxq;
	devinfo->rx_low_watermark = nrxq / 2;
	devinfo->bus_pub.devinfo = devinfo;
	devinfo->bus_pub.ntxq = ntxq;
	devinfo->bus_pub.state = BRCMFMAC_USB_STATE_DOWN;

	/* flow control when too many tx urbs posted */
	devinfo->tx_low_watermark = ntxq / 4;
	devinfo->tx_high_watermark = devinfo->tx_low_watermark * 3;
	devinfo->bus_pub.bus_mtu = BRCMF_USB_MAX_PKT_SIZE;

	/* Initialize other structure content */
	init_waitqueue_head(&devinfo->ioctl_resp_wait);

	/* Initialize the spinlocks */
	spin_lock_init(&devinfo->qlock);
	spin_lock_init(&devinfo->tx_flowblock_lock);

	INIT_DELAYED_WORK(&devinfo->rx_refill_work, brcmf_usb_rx_refill_work);
	INIT_LIST_HEAD(&devinfo->rx_freeq);
	INIT_LIST_HEAD(&devinfo->rx_postq);

	INIT_LIST_HEAD(&devinfo->tx_freeq);
	INIT_LIST_HEAD(&devinfo->tx_postq);

	devinfo->tx_flowblock = false;

	devinfo->rx_reqs = brcmf_usbdev_qinit(&devinfo->rx_freeq, nrxq);
	if (!devinfo->rx_reqs)
		goto error;

	devinfo->tx_reqs = brcmf_usbdev_qinit(&devinfo->tx_freeq, ntxq);
	if (!devinfo->tx_reqs)
		goto error;
	devinfo->tx_freecount = ntxq;

	devinfo->ctl_urb = usb_alloc_urb(0, GFP_ATOMIC);
	if (!devinfo->ctl_urb)
		goto error;
	devinfo->bulk_urb = usb_alloc_urb(0, GFP_ATOMIC);
	if (!devinfo->bulk_urb)
		goto error;

	return &devinfo->bus_pub;

error:
	brcmf_err("failed!\n");
	brcmf_usb_detach(devinfo);
	return NULL;
}

static int brcmf_usb_get_blob(struct device *dev, const struct firmware **fw,
			      enum brcmf_blob_type type)
{
	/* No blobs for USB devices... */
	return -ENOENT;
}

static const struct brcmf_bus_ops brcmf_usb_bus_ops = {
	.preinit = brcmf_usb_up,
	.stop = brcmf_usb_down,
	.txdata = brcmf_usb_tx,
	.txctl = brcmf_usb_tx_ctlpkt,
	.rxctl = brcmf_usb_rx_ctlpkt,
	.get_blob = brcmf_usb_get_blob,
};

#define BRCMF_USB_FW_CODE	0

static void brcmf_usb_probe_phase2(struct device *dev, int ret,
				   struct brcmf_fw_request *fwreq)
{
	struct brcmf_bus *bus = dev_get_drvdata(dev);
	struct brcmf_usbdev_info *devinfo = bus->bus_priv.usb->devinfo;
 struct usb_device *udev = devinfo->usbdev;
 struct usb_interface *intf = usb_ifnum_to_if(udev, devinfo->ifnum);
 const struct firmware *fw;

	if (ret)
		goto error;

	brcmf_dbg(USB, "Start fw downloading\n");

	fw = fwreq->items[BRCMF_USB_FW_CODE].binary;
	kfree(fwreq);

	if (brcmf_usb_is_a7_hsic(devinfo))
		ret = check_hsic_file(fw->data, fw->size, devinfo->hsic_ramsize);
	else
		ret = check_file(fw->data,
				 brcmf_usb_s5l_hsic_radio(devinfo->usbdev));
	if (ret < 0) {
		brcmf_err("invalid firmware\n");
		release_firmware(fw);
		goto error;
	}

	devinfo->image = fw->data;
	devinfo->image_len = fw->size;

	ret = brcmf_usb_fw_download(devinfo);
	release_firmware(fw);
	if (ret)
		goto error;

	ret = brcmf_alloc(devinfo->dev, devinfo->settings);
	if (ret)
		goto error;

	/* Attach to the common driver interface */
	ret = brcmf_attach(devinfo->dev);
	if (ret)
		goto error;

	complete(&devinfo->dev_init_done);
	return;
error:
	brcmf_dbg(TRACE, "failed: dev=%s, err=%d\n", dev_name(dev), ret);
	if (devinfo->hsic_reenum) {
		/* Cascadia: devinfo goes with the driver; the device stays */
		usb_get_dev(udev);
		complete(&devinfo->dev_init_done);
		device_release_driver(&intf->dev);
		brcmf_info("firmware started, resetting the HSIC bus\n");
  ret = brcmf_usb_hsic_host_ready(udev, true);
  if (ret) { usb_put_dev(udev); return; }
  ret = usb_lock_device_for_reset(udev, NULL);
		if (!ret) {
			/* -ENODEV: new descriptors, re-enumerating */
			ret = usb_reset_device(udev);
			usb_unlock_device(udev);
		}
		brcmf_dbg(USB, "bus reset: %d\n", ret);
		usb_put_dev(udev);
		return;
	}
	complete(&devinfo->dev_init_done);
	device_release_driver(&intf->dev);
}

static struct brcmf_fw_request *
brcmf_usb_prepare_fw_request(struct brcmf_usbdev_info *devinfo)
{
	struct brcmf_fw_request *fwreq;
	struct brcmf_fw_name fwnames[] = {
		{ ".bin", devinfo->fw_name },
	};
	char hsic_base[BRCMF_FW_NAME_LEN];
	struct brcmf_firmware_mapping hsic_fwnames[] = {
		{ devinfo->bus_pub.devid, 0xFFFFFFFF, hsic_base },
	};
	bool hsic = brcmf_usb_is_a7_hsic(devinfo);

	if (hsic) {
		const char *board;

		if (of_property_read_string_index(of_root, "compatible", 0, &board))
			return NULL;
		if (strstarts(board, "apple,"))
			board += strlen("apple,");
		snprintf(hsic_base, sizeof(hsic_base), BRCMF_USB_HSIC_FW_FMT,
			 devinfo->hsic_chip ? devinfo->hsic_chip->name : "43241", board);
	}
	fwreq = brcmf_fw_alloc_request(devinfo->bus_pub.devid,
				       devinfo->bus_pub.chiprev,
				       hsic ? hsic_fwnames : brcmf_usb_fwnames,
				       hsic ? 1 : ARRAY_SIZE(brcmf_usb_fwnames),
				       fwnames, ARRAY_SIZE(fwnames));
	if (!fwreq)
		return NULL;

	fwreq->items[BRCMF_USB_FW_CODE].type = BRCMF_FW_TYPE_BINARY;

	return fwreq;
}

static int brcmf_usb_probe_cb(struct brcmf_usbdev_info *devinfo,
			      enum brcmf_fwvendor fwvid)
{
	struct brcmf_bus *bus;
	struct brcmf_usbdev *bus_pub;
	struct device *dev = devinfo->dev;
	struct brcmf_fw_request *fwreq;
	int ret;

	brcmf_dbg(USB, "Enter\n");
	bus_pub = brcmf_usb_attach(devinfo, BRCMF_USB_NRXQ, BRCMF_USB_NTXQ);
	if (!bus_pub)
		return -ENODEV;

	bus = kzalloc_obj(*bus, GFP_ATOMIC);
	if (!bus) {
		ret = -ENOMEM;
		goto fail;
	}
	mutex_init(&bus->bus_reset_lock);

	bus->dev = dev;
	bus_pub->bus = bus;
	bus->bus_priv.usb = bus_pub;
	dev_set_drvdata(dev, bus);
	bus->ops = &brcmf_usb_bus_ops;
	bus->proto_type = BRCMF_PROTO_BCDC;
	bus->fwvid = fwvid;
	bus->always_use_fws_queue = true;
#ifdef CONFIG_PM
	bus->wowl_supported = true;
#endif

	devinfo->settings = brcmf_get_module_param(bus->dev, BRCMF_BUSTYPE_USB,
						   bus_pub->devid,
						   bus_pub->chiprev);
	if (!devinfo->settings) {
		ret = -ENOMEM;
		goto fail;
	}
	ret = PTR_ERR_OR_ZERO(devinfo->settings);
	if (ret < 0)
		goto fail;

 ret = brcmf_usb_dlneeded(devinfo);
 if (ret < 0) goto fail;
 bus->chip = bus_pub->devid;
 bus->chiprev = bus_pub->chiprev;
 if (!ret) {
		ret = brcmf_alloc(devinfo->dev, devinfo->settings);
		if (ret)
			goto fail;
		ret = brcmf_attach(devinfo->dev);
		if (ret)
			goto fail;
		/* we are done */
		complete(&devinfo->dev_init_done);
		return 0;
	}
	bus->chip = bus_pub->devid;
	bus->chiprev = bus_pub->chiprev;

 if (brcmf_usb_is_hsic(devinfo)) {
  ret = brcmf_usb_hsic_host_ready(devinfo->usbdev, false);
  if (ret) goto fail;
 }

	fwreq = brcmf_usb_prepare_fw_request(devinfo);
	if (!fwreq) {
		ret = -ENOMEM;
		goto fail;
	}

	/* request firmware here */
	ret = brcmf_fw_get_firmwares(dev, fwreq, brcmf_usb_probe_phase2);
	if (ret) {
		brcmf_err("firmware request failed: %d\n", ret);
		kfree(fwreq);
		goto fail;
	}

	return 0;

fail:
	/* Release resources in reverse order */
	brcmf_free(devinfo->dev);
	kfree(bus);
	brcmf_usb_detach(devinfo);
	return ret;
}

static void
brcmf_usb_disconnect_cb(struct brcmf_usbdev_info *devinfo)
{
	if (!devinfo)
		return;
	brcmf_dbg(USB, "Enter, bus_pub %p\n", devinfo);

	brcmf_bus_cancel_reset_work(devinfo->bus_pub.bus);

	brcmf_detach(devinfo->dev);
	brcmf_free(devinfo->dev);
	kfree(devinfo->bus_pub.bus);
	brcmf_usb_detach(devinfo);
}

/* Forward declaration for usb_match_id() call */
static const struct usb_device_id brcmf_usb_devid_table[];

static int
brcmf_usb_probe(struct usb_interface *intf, const struct usb_device_id *id)
{
	struct usb_device *usb = interface_to_usbdev(intf);
	struct brcmf_usbdev_info *devinfo;
	struct usb_interface_descriptor	*desc;
	struct usb_endpoint_descriptor *endpoint;
	int ret = 0;
	u32 num_of_eps;
	u8 endpoint_num, ep;

 if (le16_to_cpu(usb->descriptor.idVendor) == BRCM_USB_VENDOR_ID_BROADCOM &&
     (le16_to_cpu(usb->descriptor.idProduct) == BRCM_USB_APPLE_HSIC_DEVICE_ID ||
      le16_to_cpu(usb->descriptor.idProduct) == BRCM_USB_APPLE_HSIC_43342_DEVICE_ID) &&
     (!brcmf_usb_hsic_radio(usb) || !hsic_bind)) return -ENODEV;

	if (!id) {
		id = usb_match_id(intf, brcmf_usb_devid_table);
		if (!id) {
			dev_err(&intf->dev, "Error could not find matching usb_device_id\n");
			return -ENODEV;
		}
	}

	brcmf_dbg(USB, "Enter 0x%04x:0x%04x\n", id->idVendor, id->idProduct);

	devinfo = kzalloc_obj(*devinfo, GFP_ATOMIC);
	if (devinfo == NULL)
		return -ENOMEM;

	devinfo->usbdev = usb;
	devinfo->dev = &usb->dev;
	/* Init completion, to protect for disconnect while still loading.
	 * Necessary because of the asynchronous firmware load construction
	 */
	init_completion(&devinfo->dev_init_done);

	usb_set_intfdata(intf, devinfo);

	intf->needs_remote_wakeup = 1;

	/* Check that the device supports only one configuration */
	if (usb->descriptor.bNumConfigurations != 1) {
		brcmf_err("Number of configurations: %d not supported\n",
			  usb->descriptor.bNumConfigurations);
		ret = -ENODEV;
		goto fail;
	}

	if ((usb->descriptor.bDeviceClass != USB_CLASS_VENDOR_SPEC) &&
	    (usb->descriptor.bDeviceClass != USB_CLASS_MISC) &&
	    (usb->descriptor.bDeviceClass != USB_CLASS_WIRELESS_CONTROLLER)) {
		brcmf_err("Device class: 0x%x not supported\n",
			  usb->descriptor.bDeviceClass);
		ret = -ENODEV;
		goto fail;
	}

	desc = &intf->cur_altsetting->desc;
	if ((desc->bInterfaceClass != USB_CLASS_VENDOR_SPEC) ||
	    (desc->bInterfaceSubClass != 2) ||
	    (desc->bInterfaceProtocol != 0xff)) {
		brcmf_err("non WLAN interface %d: 0x%x:0x%x:0x%x\n",
			  desc->bInterfaceNumber, desc->bInterfaceClass,
			  desc->bInterfaceSubClass, desc->bInterfaceProtocol);
		ret = -ENODEV;
		goto fail;
	}

	num_of_eps = desc->bNumEndpoints;
	for (ep = 0; ep < num_of_eps; ep++) {
		endpoint = &intf->cur_altsetting->endpoint[ep].desc;
		endpoint_num = usb_endpoint_num(endpoint);
		if (usb_endpoint_is_int_in(endpoint) && !devinfo->intr_pipe) {
			devinfo->intr_pipe = usb_rcvintpipe(usb, endpoint_num);
			devinfo->intr_interval = endpoint->bInterval;
		}
		if (!usb_endpoint_xfer_bulk(endpoint))
			continue;
		if (usb_endpoint_dir_in(endpoint)) {
			if (!devinfo->rx_pipe)
				devinfo->rx_pipe =
					usb_rcvbulkpipe(usb, endpoint_num);
		} else {
			if (!devinfo->tx_pipe)
				devinfo->tx_pipe =
					usb_sndbulkpipe(usb, endpoint_num);
		}
	}
	if (devinfo->rx_pipe == 0) {
		brcmf_err("No RX (in) Bulk EP found\n");
		ret = -ENODEV;
		goto fail;
	}
	if (devinfo->tx_pipe == 0) {
		brcmf_err("No TX (out) Bulk EP found\n");
		ret = -ENODEV;
		goto fail;
	}

	devinfo->ifnum = desc->bInterfaceNumber;

	if (usb->speed == USB_SPEED_SUPER_PLUS)
		brcmf_dbg(USB, "Broadcom super speed plus USB WLAN interface detected\n");
	else if (usb->speed == USB_SPEED_SUPER)
		brcmf_dbg(USB, "Broadcom super speed USB WLAN interface detected\n");
	else if (usb->speed == USB_SPEED_HIGH)
		brcmf_dbg(USB, "Broadcom high speed USB WLAN interface detected\n");
	else
		brcmf_dbg(USB, "Broadcom full speed USB WLAN interface detected\n");

	ret = brcmf_usb_probe_cb(devinfo, id->driver_info);
	if (ret)
		goto fail;

	/* Success */
	return 0;

fail:
	complete(&devinfo->dev_init_done);
	kfree(devinfo);
	usb_set_intfdata(intf, NULL);
	return ret;
}

static void
brcmf_usb_disconnect(struct usb_interface *intf)
{
	struct brcmf_usbdev_info *devinfo;

	brcmf_dbg(USB, "Enter\n");
	devinfo = (struct brcmf_usbdev_info *)usb_get_intfdata(intf);

	if (devinfo) {
		wait_for_completion(&devinfo->dev_init_done);
		/* Make sure that devinfo still exists. Firmware probe routines
		 * may have released the device and cleared the intfdata.
		 */
		if (!usb_get_intfdata(intf))
			goto done;

		brcmf_usb_disconnect_cb(devinfo);
		kfree(devinfo);
	}
done:
	brcmf_dbg(USB, "Exit\n");
}

/*
 * only need to signal the bus being down and update the state.
 */
static int brcmf_usb_suspend(struct usb_interface *intf, pm_message_t state)
{
	struct usb_device *usb = interface_to_usbdev(intf);
	struct brcmf_usbdev_info *devinfo = brcmf_usb_get_businfo(&usb->dev);

	brcmf_dbg(USB, "Enter\n");
	devinfo->bus_pub.state = BRCMFMAC_USB_STATE_SLEEP;
	brcmf_cancel_all_urbs(devinfo);
	device_set_wakeup_enable(devinfo->dev, true);
	return 0;
}

/*
 * (re-) start the bus.
 */
static int brcmf_usb_resume(struct usb_interface *intf)
{
	struct usb_device *usb = interface_to_usbdev(intf);
	struct brcmf_usbdev_info *devinfo = brcmf_usb_get_businfo(&usb->dev);

	brcmf_dbg(USB, "Enter\n");

	devinfo->bus_pub.state = BRCMFMAC_USB_STATE_UP;
	brcmf_usb_rx_fill_all(devinfo);
	device_set_wakeup_enable(devinfo->dev, false);
	return 0;
}

static int brcmf_usb_reset_resume(struct usb_interface *intf)
{
	struct usb_device *usb = interface_to_usbdev(intf);
	struct brcmf_usbdev_info *devinfo = brcmf_usb_get_businfo(&usb->dev);
	struct brcmf_fw_request *fwreq;
	int ret;

	brcmf_dbg(USB, "Enter\n");

	/* The firmware load of the probe (or of the last reset) comes first;
	 * brcmf_usb_probe_phase2() completes this again after the new one.
	 */
	wait_for_completion(&devinfo->dev_init_done);

	/* The device lost its firmware and brcmf_usb_probe_phase2() attaches
	 * from scratch: remove the old wiphy and its interfaces first.
	 */
	brcmf_bus_cancel_reset_work(devinfo->bus_pub.bus);
	brcmf_detach(devinfo->dev);
	brcmf_free(devinfo->dev);
	brcmf_bus_allow_reset_work(devinfo->bus_pub.bus);

	fwreq = brcmf_usb_prepare_fw_request(devinfo);
	if (!fwreq) {
		ret = -ENOMEM;
		goto fail;
	}

	ret = brcmf_fw_get_firmwares(&usb->dev, fwreq, brcmf_usb_probe_phase2);
	if (ret < 0) {
		kfree(fwreq);
		goto fail;
	}

	return 0;

fail:
	complete(&devinfo->dev_init_done);
	return ret;
}

#define BRCMF_USB_DEVICE(dev_id) \
	{ \
		USB_DEVICE(BRCM_USB_VENDOR_ID_BROADCOM, dev_id), \
		.driver_info = BRCMF_FWVENDOR_WCC \
	}

#define LINKSYS_USB_DEVICE(dev_id) \
	{ \
		USB_DEVICE(BRCM_USB_VENDOR_ID_LINKSYS, dev_id), \
		.driver_info = BRCMF_FWVENDOR_WCC \
	}

#define CYPRESS_USB_DEVICE(dev_id) \
	{ \
		USB_DEVICE(CY_USB_VENDOR_ID_CYPRESS, dev_id), \
		.driver_info = BRCMF_FWVENDOR_WCC \
	}

static const struct usb_device_id brcmf_usb_devid_table[] = {
	BRCMF_USB_DEVICE(BRCM_USB_43143_DEVICE_ID),
	BRCMF_USB_DEVICE(BRCM_USB_43236_DEVICE_ID),
	BRCMF_USB_DEVICE(BRCM_USB_43242_DEVICE_ID),
	BRCMF_USB_DEVICE(BRCM_USB_43569_DEVICE_ID),
	BRCMF_USB_DEVICE(BRCM_USB_APPLE_HSIC_DEVICE_ID),	/* Cascadia */
	BRCMF_USB_DEVICE(BRCM_USB_APPLE_HSIC_43342_DEVICE_ID),	/* iPhone 5s */
	BRCMF_USB_DEVICE(BRCM_USB_4334_HSIC_DEVICE_ID),	/* iPad mini 1 */
	BRCMF_USB_DEVICE(BRCM_USB_4330_HSIC_DEVICE_ID),	/* iPad 3 */
	LINKSYS_USB_DEVICE(BRCM_USB_43235_LINKSYS_DEVICE_ID),
	CYPRESS_USB_DEVICE(CY_USB_4373_DEVICE_ID),
	{ USB_DEVICE(BRCM_USB_VENDOR_ID_LG, BRCM_USB_43242_LG_DEVICE_ID) },
	/* special entry for device with firmware loaded and running */
	BRCMF_USB_DEVICE(BRCM_USB_BCMFW_DEVICE_ID),
	CYPRESS_USB_DEVICE(BRCM_USB_BCMFW_DEVICE_ID),
	{ /* end: all zeroes */ }
};

MODULE_DEVICE_TABLE(usb, brcmf_usb_devid_table);

static struct usb_driver brcmf_usbdrvr = {
	.name = KBUILD_MODNAME,
	.probe = brcmf_usb_probe,
	.disconnect = brcmf_usb_disconnect,
	.id_table = brcmf_usb_devid_table,
	.suspend = brcmf_usb_suspend,
	.resume = brcmf_usb_resume,
	.reset_resume = brcmf_usb_reset_resume,
	.supports_autosuspend = true,
	.disable_hub_initiated_lpm = 1,
};

static int brcmf_usb_reset_device(struct device *dev, void *notused)
{
	/* device past is the usb interface so we
	 * need to use parent here.
	 */
	brcmf_dev_reset(dev->parent);
	return 0;
}

void brcmf_usb_exit(void)
{
	struct device_driver *drv = &brcmf_usbdrvr.driver;
	int ret;

	brcmf_dbg(USB, "Enter\n");
	ret = driver_for_each_device(drv, NULL, NULL,
				     brcmf_usb_reset_device);
	if (ret)
		brcmf_err("failed to reset all usb devices %d\n", ret);

	usb_deregister(&brcmf_usbdrvr);
}

int brcmf_usb_register(void)
{
	brcmf_dbg(USB, "Enter\n");
	return usb_register(&brcmf_usbdrvr);
}
