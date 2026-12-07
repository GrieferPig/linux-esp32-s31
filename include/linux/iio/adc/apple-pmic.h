/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_IIO_ADC_APPLE_PMIC_H
#define _LINUX_IIO_ADC_APPLE_PMIC_H

#include <linux/errno.h>
#include <linux/kconfig.h>

struct iio_channel;
struct notifier_block;

/* Unsolicited conversions on the PMIC supplying this brick-ID channel. */
#if IS_REACHABLE(CONFIG_APPLE_D2333_ADC)
int apple_pmic_adc_register_notifier(struct iio_channel *channel, struct notifier_block *nb);
void apple_pmic_adc_unregister_notifier(struct iio_channel *channel, struct notifier_block *nb);
#else
static inline int apple_pmic_adc_register_notifier(struct iio_channel *channel,
						   struct notifier_block *nb)
{
	return -EOPNOTSUPP;
}

static inline void apple_pmic_adc_unregister_notifier(struct iio_channel *channel,
						      struct notifier_block *nb)
{
}
#endif

#endif
