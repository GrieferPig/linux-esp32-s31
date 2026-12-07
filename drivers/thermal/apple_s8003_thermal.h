/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Apple S8000/S8003 (A9) and T8010 (A10) on-die temperature sensors:
 * readings for the die temperature controller.
 */

#ifndef _APPLE_S8003_THERMAL_H
#define _APPLE_S8003_THERMAL_H

struct device;
struct of_phandle_args;
struct s8003_sensor;

struct s8003_sensor *apple_s8003_thermal_get(struct device *consumer,
					     const struct of_phandle_args *spec);
int apple_s8003_thermal_read(struct s8003_sensor *s, int *temp);

#endif /* _APPLE_S8003_THERMAL_H */
