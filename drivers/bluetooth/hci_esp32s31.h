/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _HCI_ESP32S31_H
#define _HCI_ESP32S31_H

#include <linux/atomic.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/skbuff.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include "../platform/esp32s31-radio-hci-frame.h"

struct device;
struct hci_dev;

struct s31_hci {
	struct hci_dev *hdev;
	struct device *dev;
	struct delayed_work register_work;
	struct miscdevice direct_miscdev;
	wait_queue_head_t direct_waitq;
	struct mutex direct_read_lock;
	struct mutex direct_write_lock;
	atomic_t direct_open;
	bool direct_hci;
	bool direct_detached;
	bool radio_registered;
	bool suspended;
	bool reset_pending;
	u32 suspend_generation;
	struct sk_buff_head tx_queue;
	bool tx_stopped;
	u8 direct_write_buf[1 + 8 * (2 + ESP32S31_RADIO_HCI_FRAME_MAX)];
};

void s31_hci_native_tx_ready(void *context);
void s31_hci_native_tx_purge(struct s31_hci *radio, bool stop);
void s31_hci_native_tx_start(struct s31_hci *radio);
int s31_hci_native_tx_submit(struct hci_dev *hdev, struct sk_buff *skb);

#endif
