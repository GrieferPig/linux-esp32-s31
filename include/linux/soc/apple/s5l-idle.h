/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_APPLE_S5L_IDLE_H
#define __LINUX_SOC_APPLE_S5L_IDLE_H

#include <linux/errno.h>
#include <linux/init.h>
#include <linux/types.h>

#if defined(CONFIG_ARCH_APPLE_S5L) && defined(CONFIG_SMP)
int apple_s5l_idle_powerdown(void);
bool __init apple_s5l_idle_ready(void);
void apple_s5l_cpus_stop(void);
#else
static inline void apple_s5l_cpus_stop(void)
{
}


static inline int apple_s5l_idle_powerdown(void)
{
	return -ENODEV;
}

static inline bool apple_s5l_idle_ready(void)
{
	return false;
}
#endif

#endif
