/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_S5L8950X_THERMAL_H
#define _APPLE_S5L8950X_THERMAL_H

struct device;
struct of_phandle_args;
struct apple_die_bank;

struct apple_die_bank *apple_die_bank_get(struct device *consumer,
					  const struct of_phandle_args *spec);
int apple_die_bank_read(struct apple_die_bank *bank, int *mc);

#endif
