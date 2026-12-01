/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple AOP "SPUApp" service of the iPhone 7: the amplifiers the AOP drives
 */
#ifndef _LINUX_SOC_APPLE_AOP_SPUAPP_H_
#define _LINUX_SOC_APPLE_AOP_SPUAPP_H_

#include <linux/types.h>

struct device;
struct apple_spuapp;

/* The clocks of the service's node (#clock-cells = <1>) */
#define APPLE_SPUAPP_CLK_MCLK		0	/* 12 MHz to the top amplifier and Maggie */
#define APPLE_SPUAPP_CLK_MAGGIE		1	/* the Maggie FPGA's enable */

/* Power states of an amplifier the AOP drives */
#define APPLE_SPUAPP_AMP_OFF		0
#define APPLE_SPUAPP_AMP_STANDBY	1
#define APPLE_SPUAPP_AMP_PLAY		2
#define APPLE_SPUAPP_AMP_PLAY_SENSE	3	/* with voltage and current sense */

/* The service of the "apple,spuapp" phandle of @dev, for as long as @dev is bound */
struct apple_spuapp *devm_apple_spuapp_get(struct device *dev);

/*
 * Take amplifier @amp ("btmspk", "arc") to APPLE_SPUAPP_AMP_* @state, after
 * its configuration if it has not had it yet. Returns once the amplifier
 * ramped.
 */
int apple_spuapp_amp_state(struct apple_spuapp *sp, const char *amp, u8 state);

#endif /* _LINUX_SOC_APPLE_AOP_SPUAPP_H_ */
