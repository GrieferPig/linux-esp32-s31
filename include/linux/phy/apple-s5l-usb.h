/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_PHY_APPLE_S5L_USB_H
#define _LINUX_PHY_APPLE_S5L_USB_H

#include <linux/errno.h>

struct phy;

enum apple_s5l_usbphy_dmon_mode {
	APPLE_S5L_USBPHY_DMON_OFF = 0,
	APPLE_S5L_USBPHY_DMON_DP,
	APPLE_S5L_USBPHY_DMON_DM,
	APPLE_S5L_USBPHY_DMON_BC12_DCD,
	APPLE_S5L_USBPHY_DMON_BC12_PRIMARY,
};

#if IS_ENABLED(CONFIG_PHY_APPLE_S5L_USB)
int apple_s5l_usbphy_set_dmon(struct phy *phy,
			      enum apple_s5l_usbphy_dmon_mode mode);
#else
static inline int apple_s5l_usbphy_set_dmon(struct phy *phy,
					    enum apple_s5l_usbphy_dmon_mode mode)
{
	return -EOPNOTSUPP;
}
#endif

#endif /* _LINUX_PHY_APPLE_S5L_USB_H */
