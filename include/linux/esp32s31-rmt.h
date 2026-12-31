/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_ESP32S31_RMT_H
#define _LINUX_ESP32S31_RMT_H

#include <linux/completion.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/types.h>

struct espressif_rmt_data;
struct rc_dev;

struct esp32s31_rmt {
	void __iomem *base;
	struct rc_dev *rc;
	struct completion tx_done;
	struct mutex tx_lock;
	spinlock_t lock;
	unsigned long clk_rate;
	unsigned int clock_div;
	u32 carrier;
	u32 duty_cycle;
	u32 rx_timeout;
	bool rx_enabled;
	bool rx_active_low;
	int tx_result;
	int irq;
	const struct espressif_rmt_data *data;
	unsigned int tx_blocks;
};

#endif
