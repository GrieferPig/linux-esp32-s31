/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple AOP "aop-button" service of the iPhone 7: its haptics
 */
#ifndef _LINUX_SOC_APPLE_AOP_HAPTICS_H_
#define _LINUX_SOC_APPLE_AOP_HAPTICS_H_

#include <linux/types.h>

struct device;
struct apple_aop_haptics;

/*
 * The service of the "apple,aop-button" phandle of @dev, for as long as @dev
 * is bound, or NULL without that property
 */
struct apple_aop_haptics *devm_apple_aop_haptics_get(struct device *dev);

/*
 * Tell the AOP that the Maggie FPGA runs, before the Taptic Engine's
 * amplifier ("arc", see aop-spuapp.h) is switched on, and drop its votes for
 * the line to Maggie after the amplifier is off. May sleep.
 */
int apple_aop_haptics_set(struct apple_aop_haptics *haptics, bool on);

#endif /* _LINUX_SOC_APPLE_AOP_HAPTICS_H_ */
