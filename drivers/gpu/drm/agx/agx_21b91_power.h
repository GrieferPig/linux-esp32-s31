/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef AGX_21B91_POWER_H
#define AGX_21B91_POWER_H
#include "agx-21b91-layout.h"
struct device;
struct platform_device;
int agx21_transport_probe(struct platform_device *pdev);
/* Native raw property words: float coefficients remain IEEE-754 bits.
 * A clear presence bit is absence, not a request to overwrite native defaults.
 */
#define AGX21_POLICY_WORDS 58
struct agx21_power_tables {
 u32 states, tables;
 u64 policy_present;
 u32 policy[AGX21_POLICY_WORDS];
 u32 mhz[AGX21_MAX_PSTATES];
 u32 core[AGX21_MAX_PSTATES * AGX21_VOLTAGE_COLUMNS];
 u32 sram[AGX21_MAX_PSTATES * AGX21_VOLTAGE_COLUMNS];
};
/* Read-only calibration import. Bounded temporary allocation; no firmware startup or rail writes. */
int agx21_read_power_tables(struct device *dev, struct agx21_power_tables *out);
#endif
