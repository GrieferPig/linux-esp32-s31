// SPDX-License-Identifier: GPL-2.0-only
/* Espressif ESP32-S31 (OpenSBI) and ESP32-P4 (native WFI) CPU idle driver. */

#include <linux/cpuidle.h>
#include <linux/init.h>
#include <linux/module.h>
#include <asm/barrier.h>

#ifdef CONFIG_ESP32S31_CPUIDLE
#include <linux/soc/espressif/esp32s31-pm.h>

static __cpuidle int esp32s31_cpuidle_enter(struct cpuidle_device *dev,
					    struct cpuidle_driver *drv,
					    int index)
{
	esp32s31_sbi_wfi();
	return index;
}

static struct cpuidle_driver esp32s31_cpuidle_driver = {
	.name = "esp32s31_cpuidle",
	.owner = THIS_MODULE,
	.states = {
		{
			.enter = esp32s31_cpuidle_enter,
			.exit_latency = 5,
			.target_residency = 50,
			.power_usage = UINT_MAX,
			.name = "SMP-WFI",
			.desc = "S31 bounded per-hart OpenSBI WFI",
		},
	},
	.safe_state_index = 0,
	.state_count = 1,
};

static int __init esp32s31_cpuidle_init(void)
{
	int ret;

	ret = esp32s31_sbi_idle_activate();
	if (ret)
		return ret;

	ret = cpuidle_register(&esp32s31_cpuidle_driver, NULL);
	if (ret)
		esp32s31_sbi_idle_deactivate();
	return ret;
}
device_initcall(esp32s31_cpuidle_init);
#endif

#ifdef CONFIG_ESP32P4_CPUIDLE
static __cpuidle int esp32p4_cpuidle_enter(struct cpuidle_device *dev,
					   struct cpuidle_driver *drv,
					   int index)
{
	asm volatile("wfi" ::: "memory");
	return index;
}

static __cpuidle int esp32p4_cpuidle_enter_s2idle(struct cpuidle_device *dev,
						  struct cpuidle_driver *drv,
						  int index)
{
	asm volatile("wfi" ::: "memory");
	return index;
}

static struct cpuidle_driver esp32p4_cpuidle_driver = {
	.name = "espressif_cpuidle",
	.owner = THIS_MODULE,
	.states = {
		{
			.enter = esp32p4_cpuidle_enter,
			.enter_s2idle = esp32p4_cpuidle_enter_s2idle,
			.exit_latency = 2,
			.target_residency = 20,
			.power_usage = UINT_MAX,
			.name = "WFI",
			.desc = "ESP32-P4 wait-for-interrupt",
		},
	},
	.safe_state_index = 0,
	.state_count = 1,
};

static int __init esp32p4_cpuidle_init(void)
{
	return cpuidle_register(&esp32p4_cpuidle_driver, NULL);
}
device_initcall(esp32p4_cpuidle_init);
#endif
