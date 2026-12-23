/*
 * Driver for I2C-based PMUs found on mobile devices with S5L8940X (Apple A5) SoCs.
 *
 * Copyright (C) 2020 Corellium LLC
 */

#ifndef _LINUX_INCLUDE_HX_PMU_I2C_H_
#define _LINUX_INCLUDE_HX_PMU_I2C_H_

#include <linux/device.h>
#include <linux/mutex.h>
#include <linux/regmap.h>

struct apple_pmu_i2c_info;

struct apple_pmu_i2c {
    struct device *dev;
    struct regmap *regmap;
    struct mutex adc_lock; /* complete conversions vs. shutdown event drain */
    bool powering_off;
    struct regmap_config config;
    const struct apple_pmu_i2c_info *info;
};

#endif
