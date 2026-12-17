// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2020-2021 Intel Corporation.
 */
#include <linux/capability.h>
#include <linux/sizes.h>
#include <linux/vmalloc.h>
#include <linux/wwan.h>

#include "iosm_ipc_chnl_cfg.h"
#include "iosm_ipc_coredump.h"
#include "iosm_ipc_devlink.h"
#include "iosm_ipc_flash.h"
#include "iosm_ipc_mmio.h"

/* Coredump list */
static struct iosm_coredump_file_info list[IOSM_NOF_CD_REGION] = {
	{"report.json", REPORT_JSON_SIZE,},
	{"coredump.fcd", COREDUMP_FCD_SIZE,},
	{"cdd.log", CDD_LOG_SIZE,},
	{"eeprom.bin", EEPROM_BIN_SIZE,},
	{"bootcore_trace.bin", BOOTCORE_TRC_BIN_SIZE,},
	{"bootcore_prev_trace.bin", BOOTCORE_PREV_TRC_BIN_SIZE,},
};

/* Get the param values for the specific param ID's */
static int ipc_devlink_get_param(struct devlink *dl, u32 id,
				 struct devlink_param_gset_ctx *ctx,
				 struct netlink_ext_ack *extack)
{
	struct iosm_devlink *ipc_devlink = devlink_priv(dl);

	if (id == IOSM_DEVLINK_PARAM_ID_ERASE_FULL_FLASH)
		ctx->val.vu8 = ipc_devlink->param.erase_full_flash;

	return 0;
}

/* Set the param values for the specific param ID's */
static int ipc_devlink_set_param(struct devlink *dl, u32 id,
				 struct devlink_param_gset_ctx *ctx,
				 struct netlink_ext_ack *extack)
{
	struct iosm_devlink *ipc_devlink = devlink_priv(dl);

	if (id == IOSM_DEVLINK_PARAM_ID_ERASE_FULL_FLASH)
		ipc_devlink->param.erase_full_flash = ctx->val.vu8;

	return 0;
}

/* Devlink param structure array */
static const struct devlink_param iosm_devlink_params[] = {
	DEVLINK_PARAM_DRIVER(IOSM_DEVLINK_PARAM_ID_ERASE_FULL_FLASH,
			     "erase_full_flash", DEVLINK_PARAM_TYPE_BOOL,
			     BIT(DEVLINK_PARAM_CMODE_RUNTIME),
			     ipc_devlink_get_param, ipc_devlink_set_param,
			     NULL),
};

/* Get devlink flash component type */
static enum iosm_flash_comp_type
ipc_devlink_get_flash_comp_type(const char comp_str[], u32 len)
{
	enum iosm_flash_comp_type fls_type;

	if (!strncmp("PSI", comp_str, len))
		fls_type = FLASH_COMP_TYPE_PSI;
	else if (!strncmp("EBL", comp_str, len))
		fls_type = FLASH_COMP_TYPE_EBL;
	else if (!strncmp("FLS", comp_str, len))
		fls_type = FLASH_COMP_TYPE_FLS;
	else
		fls_type = FLASH_COMP_TYPE_INVAL;

	return fls_type;
}

static int ipc_devlink_boot_check(struct iosm_devlink *ipc_devlink)
{
	struct iosm_imem *imem = ipc_devlink->pcie->imem;
	enum ipc_mem_exec_stage stage;

	if (!ipc_devlink->devlink_sio.channel)
		return -ENODEV;

	stage = ipc_mmio_get_exec_stage(imem->mmio);
	if (imem->phase == IPC_P_ROM ||
	    (stage != IPC_MEM_EXEC_STAGE_PSI &&
	     stage != IPC_MEM_EXEC_STAGE_EBL))
		return -EPERM;

	return 0;
}

static int ipc_devlink_boot_start(struct wwan_port *port)
{
	struct iosm_devlink *ipc_devlink = wwan_port_get_drvdata(port);

	return ipc_devlink_boot_check(ipc_devlink);
}

static void ipc_devlink_boot_stop(struct wwan_port *port)
{
}

static int ipc_devlink_boot_tx(struct wwan_port *port, struct sk_buff *skb)
{
	struct iosm_devlink *ipc_devlink = wwan_port_get_drvdata(port);
	int ret;

	if (skb_is_nonlinear(skb) || skb->len > SZ_1M)
		return -EMSGSIZE;

	ret = ipc_devlink_boot_check(ipc_devlink);
	if (ret)
		return ret;

	ret = ipc_imem_sys_devlink_write(ipc_devlink, skb->data, skb->len);
	if (ret)
		return ret;

	consume_skb(skb);
	return 0;
}

static const struct wwan_port_ops ipc_wwan_boot_ops = {
	.start = ipc_devlink_boot_start,
	.stop = ipc_devlink_boot_stop,
	.tx = ipc_devlink_boot_tx,
};

static int ipc_devlink_create_boot_port(struct iosm_devlink *ipc_devlink)
{
	struct wwan_port_caps caps = { .frag_len = SZ_1M };
	struct wwan_port *port;
	struct sk_buff *skb;
	unsigned long flags;

	if (READ_ONCE(ipc_devlink->boot_port))
		return 0;

	port = wwan_create_port(ipc_devlink->dev, WWAN_PORT_XMMBOOT,
				&ipc_wwan_boot_ops, &caps, ipc_devlink);
	if (IS_ERR(port))
		return PTR_ERR(port);

	spin_lock_irqsave(&ipc_devlink->boot_port_lock, flags);
	ipc_devlink->boot_port = port;
	while ((skb = skb_dequeue(&ipc_devlink->devlink_sio.rx_list)))
		wwan_port_rx(port, skb);
	spin_unlock_irqrestore(&ipc_devlink->boot_port_lock, flags);

	return 0;
}

static void ipc_devlink_destroy_boot_port(struct iosm_devlink *ipc_devlink)
{
	struct wwan_port *port;
	unsigned long flags;

	spin_lock_irqsave(&ipc_devlink->boot_port_lock, flags);
	port = ipc_devlink->boot_port;
	ipc_devlink->boot_port = NULL;
	spin_unlock_irqrestore(&ipc_devlink->boot_port_lock, flags);

	if (port)
		wwan_remove_port(port);
}

/* Function triggered on devlink flash command
 * Flash update function which calls multiple functions based on
 * component type specified in the flash command
 */
static int ipc_devlink_flash_update(struct devlink *devlink,
				    struct devlink_flash_update_params *params,
				    struct netlink_ext_ack *extack)
{
	struct iosm_devlink *ipc_devlink = devlink_priv(devlink);
	enum iosm_flash_comp_type fls_type;
	struct iosm_devlink_image *header;
	int rc = -EINVAL;
	u8 *mdm_rsp;

	header = (struct iosm_devlink_image *)params->fw->data;

	if (!header || params->fw->size <= IOSM_DEVLINK_HDR_SIZE ||
	    (memcmp(header->magic_header, IOSM_DEVLINK_MAGIC_HEADER,
	     IOSM_DEVLINK_MAGIC_HEADER_LEN) != 0))
		return -EINVAL;

	mdm_rsp = kzalloc(IOSM_EBL_DW_PACK_SIZE, GFP_KERNEL);
	if (!mdm_rsp)
		return -ENOMEM;

	fls_type = ipc_devlink_get_flash_comp_type(header->image_type,
						   IOSM_DEVLINK_MAX_IMG_LEN);

	switch (fls_type) {
	case FLASH_COMP_TYPE_PSI:
		rc = ipc_flash_boot_psi(ipc_devlink, params->fw);
		if (!rc && ipc_devlink->pcie->is_apple_ice18)
			rc = ipc_devlink_create_boot_port(ipc_devlink);
		break;
	case FLASH_COMP_TYPE_EBL:
		rc = ipc_flash_boot_ebl(ipc_devlink, params->fw);
		if (rc)
			break;
		rc = ipc_flash_boot_set_capabilities(ipc_devlink, mdm_rsp);
		if (rc)
			break;
		rc = ipc_flash_read_swid(ipc_devlink, mdm_rsp);
		break;
	case FLASH_COMP_TYPE_FLS:
		if (ipc_devlink->pcie->is_apple_ice18) {
			rc = -EOPNOTSUPP;
			break;
		}
		rc = ipc_flash_send_fls(ipc_devlink, params->fw, mdm_rsp);
		break;
	default:
		devlink_flash_update_status_notify(devlink, "Invalid component",
						   NULL, 0, 0);
		break;
	}

	if (!rc)
		devlink_flash_update_status_notify(devlink, "Flashing success",
						   header->image_type, 0, 0);
	else
		devlink_flash_update_status_notify(devlink, "Flashing failed",
						   header->image_type, 0, 0);

	kfree(mdm_rsp);
	return rc;
}

/* Call back function for devlink ops */
static const struct devlink_ops devlink_flash_ops = {
	.flash_update = ipc_devlink_flash_update,
};

/**
 * ipc_devlink_send_cmd - Send command to Modem
 * @ipc_devlink: Pointer to struct iosm_devlink
 * @cmd:         Command to be sent to modem
 * @entry:       Command entry number
 *
 * Returns:      0 on success and failure value on error
 */
int ipc_devlink_send_cmd(struct iosm_devlink *ipc_devlink, u16 cmd, u32 entry)
{
	struct iosm_rpsi_cmd rpsi_cmd;

	rpsi_cmd.param.dword = cpu_to_le32(entry);
	rpsi_cmd.cmd = cpu_to_le16(cmd);
	rpsi_cmd.crc = rpsi_cmd.param.word[0] ^ rpsi_cmd.param.word[1] ^
		       rpsi_cmd.cmd;

	return ipc_imem_sys_devlink_write(ipc_devlink, (u8 *)&rpsi_cmd,
					  sizeof(rpsi_cmd));
}

/* Function to create snapshot */
static int ipc_devlink_coredump_snapshot(struct devlink *dl,
					 const struct devlink_region_ops *ops,
					 struct netlink_ext_ack *extack,
					 u8 **data)
{
	struct iosm_devlink *ipc_devlink = devlink_priv(dl);
	struct iosm_coredump_file_info *cd_list = ops->priv;
	u32 region_size;
	int rc;

	dev_dbg(ipc_devlink->dev, "Region:%s, ID:%d", ops->name,
		cd_list->entry);
	region_size = cd_list->default_size;
	rc = ipc_coredump_collect(ipc_devlink, data, cd_list->entry,
				  region_size);
	if (rc) {
		dev_err(ipc_devlink->dev, "Fail to create snapshot,err %d", rc);
		goto coredump_collect_err;
	}

	/* Send coredump end cmd indicating end of coredump collection */
	if (cd_list->entry == (IOSM_NOF_CD_REGION - 1))
		ipc_coredump_get_list(ipc_devlink, rpsi_cmd_coredump_end);

	return 0;

coredump_collect_err:
	ipc_coredump_get_list(ipc_devlink, rpsi_cmd_coredump_end);
	return rc;
}

/* To create regions for coredump files */
static int ipc_devlink_create_region(struct iosm_devlink *devlink)
{
	struct devlink_region_ops *mdm_coredump;
	int rc = 0;
	int i;

	mdm_coredump = devlink->iosm_devlink_mdm_coredump;
	for (i = 0; i < IOSM_NOF_CD_REGION; i++) {
		mdm_coredump[i].name = list[i].filename;
		mdm_coredump[i].snapshot = ipc_devlink_coredump_snapshot;
		mdm_coredump[i].destructor = vfree;
		devlink->cd_regions[i] =
			devlink_region_create(devlink->devlink_ctx,
					      &mdm_coredump[i], MAX_SNAPSHOTS,
					      list[i].default_size);

		if (IS_ERR(devlink->cd_regions[i])) {
			rc = PTR_ERR(devlink->cd_regions[i]);
			dev_err(devlink->dev, "Devlink region fail,err %d", rc);
			/* Delete previously created regions */
			for (i--; i >= 0; i--)
				devlink_region_destroy(devlink->cd_regions[i]);
			goto region_create_fail;
		}
		list[i].entry = i;
		mdm_coredump[i].priv = list + i;
	}
region_create_fail:
	return rc;
}

/* To Destroy devlink regions */
static void ipc_devlink_destroy_region(struct iosm_devlink *ipc_devlink)
{
	u8 i;

	for (i = 0; i < IOSM_NOF_CD_REGION; i++)
		devlink_region_destroy(ipc_devlink->cd_regions[i]);
}

/* The XMM7480 boots signed images into RAM through a request/reply
 * protocol. The ROM accepts one PSI, then the boot loader requests
 * the remaining images. It has no devlink flash update operation.
 */
static int ipc_xmmboot_start(struct wwan_port *port)
{
	struct iosm_devlink *link = wwan_port_get_drvdata(port);

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;

	if (rcu_access_pointer(link->imem->rom_port) != port)
		return -EAGAIN;

	return link->boot_failed ? -EIO : 0;
}

static void ipc_xmmboot_stop(struct wwan_port *port)
{
	/* The transport belongs to the boot phase, not an open file. */
}

static int ipc_xmmboot_tx(struct wwan_port *port, struct sk_buff *skb)
{
	/* A write is complete only when the modem acknowledges it. */
	return -EOPNOTSUPP;
}

static int ipc_xmmboot_tx_blocking(struct wwan_port *port, struct sk_buff *skb)
{
	struct iosm_devlink *link = wwan_port_get_drvdata(port);
	int ret;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;

	if (!skb->len || skb->len > SZ_1M || skb_is_nonlinear(skb))
		return -EMSGSIZE;

	if (link->boot_failed)
		return -EIO;

	switch (READ_ONCE(link->imem->phase)) {
	case IPC_P_ROM:
	case IPC_P_PSI:
	case IPC_P_EBL:
		break;
	default:
		return -ENODEV;
	}

	ret = ipc_imem_sys_devlink_write(link, skb->data, skb->len);
	if (ret) {
		/* A late completion must never acknowledge another write. */
		link->boot_failed = true;
		return ret < 0 ? ret : -EIO;
	}

	consume_skb(skb);
	return 0;
}

static const struct wwan_port_ops ipc_xmmboot_ops = {
	.start = ipc_xmmboot_start,
	.stop = ipc_xmmboot_stop,
	.tx = ipc_xmmboot_tx,
	.tx_blocking = ipc_xmmboot_tx_blocking,
};

int ipc_xmmboot_register(struct iosm_imem *imem)
{
	struct wwan_port *port;

	port = wwan_create_port(imem->dev, WWAN_PORT_XMMBOOT, &ipc_xmmboot_ops,
				NULL, imem->ipc_devlink);
	if (IS_ERR(port))
		return PTR_ERR(port);

	rcu_assign_pointer(imem->rom_port, port);
	return 0;
}

static void ipc_xmmboot_unregister(struct iosm_imem *imem)
{
	struct wwan_port *port;

	port = rcu_replace_pointer(imem->rom_port, NULL, true);
	if (port) {
		synchronize_rcu();
		wwan_remove_port(port);
	}
}

/**
 * ipc_devlink_init - Initialize/register devlink to IOSM driver
 * @ipc_imem:   Pointer to struct iosm_imem
 *
 * Returns:     Pointer to iosm_devlink on success and NULL on failure
 */
struct iosm_devlink *ipc_devlink_init(struct iosm_imem *ipc_imem)
{
	struct ipc_chnl_cfg chnl_cfg_flash = { 0 };
	struct iosm_devlink *ipc_devlink;
	struct devlink *devlink_ctx;
	int rc;

	if (ipc_chnl_cfg_get(&chnl_cfg_flash, IPC_MEM_CTRL_CHL_ID_7) < 0)
		return NULL;

	if (ipc_pcie_uses_xmmboot(ipc_imem->pcie)) {
		ipc_devlink = kzalloc_obj(*ipc_devlink);
		if (!ipc_devlink)
			return NULL;

		goto init_channel;
	}

	devlink_ctx = devlink_alloc(&devlink_flash_ops,
				    sizeof(struct iosm_devlink),
				    ipc_imem->dev);
	if (!devlink_ctx) {
		dev_err(ipc_imem->dev, "devlink_alloc failed");
		goto devlink_alloc_fail;
	}

	ipc_devlink = devlink_priv(devlink_ctx);
	ipc_devlink->devlink_ctx = devlink_ctx;
	ipc_devlink->dev = ipc_imem->dev;

	rc = devlink_params_register(devlink_ctx, iosm_devlink_params,
				     ARRAY_SIZE(iosm_devlink_params));
	if (rc) {
		dev_err(ipc_devlink->dev,
			"devlink_params_register failed. rc %d", rc);
		goto param_reg_fail;
	}

	ipc_devlink->cd_file_info = list;

	rc = ipc_devlink_create_region(ipc_devlink);
	if (rc) {
		dev_err(ipc_devlink->dev, "Devlink Region create failed, rc %d",
			rc);
		goto region_create_fail;
	}

init_channel:
	ipc_devlink->imem = ipc_imem;
	ipc_devlink->pcie = ipc_imem->pcie;
	ipc_devlink->dev = ipc_imem->dev;
	ipc_imem_channel_init(ipc_imem, IPC_CTYPE_CTRL,
			      chnl_cfg_flash, IRQ_MOD_OFF);

	spin_lock_init(&ipc_devlink->boot_port_lock);
	init_completion(&ipc_devlink->devlink_sio.read_sem);
	skb_queue_head_init(&ipc_devlink->devlink_sio.rx_list);

	if (ipc_devlink->devlink_ctx)
		devlink_register(ipc_devlink->devlink_ctx);

	return ipc_devlink;

region_create_fail:
	devlink_params_unregister(devlink_ctx, iosm_devlink_params,
				  ARRAY_SIZE(iosm_devlink_params));
param_reg_fail:
	devlink_free(devlink_ctx);
devlink_alloc_fail:
	return NULL;
}

/**
 * ipc_devlink_deinit - To unintialize the devlink from IOSM driver.
 * @ipc_devlink:        Devlink instance
 */
void ipc_devlink_deinit(struct iosm_devlink *ipc_devlink)
{
	struct devlink *devlink_ctx = ipc_devlink->devlink_ctx;

	if (!devlink_ctx) {
		ipc_xmmboot_unregister(ipc_devlink->imem);
		ipc_imem_sys_devlink_close(ipc_devlink);
		skb_queue_purge(&ipc_devlink->devlink_sio.rx_list);
		kfree(ipc_devlink);
		return;
	}

	devlink_unregister(devlink_ctx);
	ipc_devlink_destroy_region(ipc_devlink);
	devlink_params_unregister(devlink_ctx, iosm_devlink_params,
				  ARRAY_SIZE(iosm_devlink_params));
	if (ipc_devlink->devlink_sio.devlink_read_pend) {
		complete(&ipc_devlink->devlink_sio.read_sem);
		complete(&ipc_devlink->devlink_sio.channel->ul_sem);
	}
	if (!ipc_devlink->devlink_sio.devlink_read_pend)
		skb_queue_purge(&ipc_devlink->devlink_sio.rx_list);

	ipc_devlink_destroy_boot_port(ipc_devlink);
	ipc_imem_sys_devlink_close(ipc_devlink);
	devlink_free(devlink_ctx);
}
