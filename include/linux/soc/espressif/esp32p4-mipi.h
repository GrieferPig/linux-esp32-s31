/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SOC_ESPRESSIF_ESP32P4_MIPI_H
#define _LINUX_SOC_ESPRESSIF_ESP32P4_MIPI_H

struct device;

/* -ENOENT denotes an old DT with no standalone MIPI fabric supplier. */
int devm_esp32p4_mipi_fabric_get(struct device *consumer);

#endif
