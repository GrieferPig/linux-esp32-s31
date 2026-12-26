/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple RTKit IPC library
 * Copyright (C) The Asahi Linux Contributors
 */

#ifndef _APPLE_RTKIT_INTERAL_H
#define _APPLE_RTKIT_INTERAL_H

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include "mailbox.h"

#define APPLE_RTKIT_APP_ENDPOINT_START_V10_0 0x5
#define APPLE_RTKIT_APP_ENDPOINT_START_V10_2 0x6
#define APPLE_RTKIT_APP_ENDPOINT_START_V11 0x20
#define APPLE_RTKIT_MAX_ENDPOINTS 0x100
#define APPLE_RTKIT_SYSLOG_MAX_PENDING 256

struct apple_rtkit {
	void *cookie;
	const struct apple_rtkit_ops *ops;
	struct device *dev;

	struct apple_mbox *mbox;

	struct completion epmap_completion;
	struct completion iop_pwr_ack_completion;
	struct completion ap_pwr_ack_completion;

	int boot_result;
	u16 major_ver;
	u16 minor_ver;
	u8 app_ep_start;
	unsigned int hello_delay_ms;

	unsigned int iop_power_state;
	unsigned int ap_power_state;
	bool crashed;

	DECLARE_BITMAP(endpoints, APPLE_RTKIT_MAX_ENDPOINTS);

	struct apple_rtkit_shmem ioreport_buffer;
	struct apple_rtkit_shmem crashlog_buffer;
	struct apple_rtkit_shmem oslog_buffer;

	struct apple_rtkit_shmem syslog_buffer;
	char *syslog_msg_buffer;
	size_t syslog_n_entries;
	size_t syslog_msg_size;
	u32 syslog_last_hash;		/* the last message printed, to fold repeats */
	unsigned int syslog_repeats;
	spinlock_t syslog_lock;
	bool syslog_suspended;
	u16 syslog_pending_head;
	u16 syslog_pending_count;
	u64 syslog_pending_acks[APPLE_RTKIT_SYSLOG_MAX_PENDING];

	struct workqueue_struct *wq;
};

void apple_rtkit_crashlog_dump(struct apple_rtkit *rtk, u8 *bfr, size_t size);

#endif
