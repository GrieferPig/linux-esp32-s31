/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Tristar (CBTL1610/THS7383) mux sampling shared by the Apple chargers:
 * route D+/D- to the PMU's USB data-monitor ADC, optionally excite the pair
 * for BC1.2 detection, convert, and always restore the mux.
 *
 * Copyright The Orchard Linux contributors
 */
#ifndef _APPLE_TRISTAR_MUX_H
#define _APPLE_TRISTAR_MUX_H

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/types.h>

#define APPLE_TRISTAR_MUX_ROUTE		0x01
/* Also the BC1.2 excitation register: 9/10 for D-/D+ on bank 0, +2 on bank 1 */
#define APPLE_TRISTAR_MUX_STATE		0x03
#define APPLE_TRISTAR_BC12_DM_MIN	326
#define APPLE_TRISTAR_BC12_DM_MAX	899
#define APPLE_TRISTAR_SETTLE_US		5000
#define APPLE_TRISTAR_BC12_MS		40

/* Mux routes per bank: D- and D+ through the USB-selected bank. */
static const u8 apple_tristar_dminus[2][2] = {
	{ 0x11, 0x1d }, { 0x10, 0xd0 },
};
static const u8 apple_tristar_dplus[2][2] = {
	{ 0x11, 0x1c }, { 0x10, 0xc0 },
};

struct apple_tristar_mux_ops {
	struct device *dev;
	void *ctx;
	int (*route)(void *ctx, u8 route);
	int (*write_state)(void *ctx, u8 state);
	int (*read_state)(void *ctx, u8 *state);
	int (*adc_mv)(void *ctx, unsigned int *mv);
};

static inline int apple_tristar_mux_sample(const struct apple_tristar_mux_ops *ops,
					   const u8 *routes, unsigned int count,
					   u8 excite, unsigned int *mv)
{
	unsigned int i;
	int ret = 0, restore = 0;
	u8 state;

	for (i = 0; i < count && !ret; i++)
		ret = ops->route(ops->ctx, routes[i]);
	if (!ret) {
		usleep_range(APPLE_TRISTAR_SETTLE_US, APPLE_TRISTAR_SETTLE_US + 1000);
		if (excite) {
			ret = ops->write_state(ops->ctx, excite);
			if (!ret)
				msleep(APPLE_TRISTAR_BC12_MS);
		}
		if (!ret)
			ret = ops->adc_mv(ops->ctx, mv);
	}
	if (excite)
		restore = ops->write_state(ops->ctx, 0);
	if (!restore)
		restore = ops->route(ops->ctx, 0);
	if (!restore)
		restore = ops->read_state(ops->ctx, &state);
	if (!restore && state)
		restore = -EIO;
	if (restore) {
		dev_warn_ratelimited(ops->dev, "Tristar mux restore failed: %d\n", restore);
		return -EUCLEAN;
	}
	return ret;
}

#endif /* _APPLE_TRISTAR_MUX_H */
