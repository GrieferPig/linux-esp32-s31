/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * ESP32-P4 MIPI DSI host, bridge and VDMA scanout backend.
 *
 * Exposes a standard struct mipi_dsi_host for upstream/standalone drm_panel
 * drivers. Panel reset, init sequences and backlight control live in the
 * panel drivers, not here.
 */
#ifndef _DRM_ESPRESSIF_ESP32P4_DSI_H
#define _DRM_ESPRESSIF_ESP32P4_DSI_H

#include <linux/device.h>
#include <linux/types.h>

struct drm_display_mode;
struct drm_panel;
struct esp32p4_dsi;

struct esp32p4_dsi_ops {
	void (*panel_attached)(void *priv, struct drm_panel *panel);
	void (*panel_detached)(void *priv);
};

struct esp32p4_dsi *esp32p4_dsi_create(struct device *dev,
				       const struct esp32p4_dsi_ops *ops,
				       void *priv);
int esp32p4_dsi_register_host(struct esp32p4_dsi *dsi);
void esp32p4_dsi_unregister_host(struct esp32p4_dsi *dsi);

/* Power PHY/LDO, bring up host in LP command mode before panel->prepare(). */
int esp32p4_dsi_host_power_on(struct esp32p4_dsi *dsi);
/* Configure DPI timing and VDMA for the active mode (call after attach). */
int esp32p4_dsi_configure_mode(struct esp32p4_dsi *dsi,
			       const struct drm_display_mode *mode);
int esp32p4_dsi_start(struct esp32p4_dsi *dsi);
int esp32p4_dsi_queue_frame(struct esp32p4_dsi *dsi, dma_addr_t dma);
int esp32p4_dsi_stop(struct esp32p4_dsi *dsi);
void esp32p4_dsi_power_off(struct esp32p4_dsi *dsi);
int esp32p4_dsi_irq(struct esp32p4_dsi *dsi);
unsigned int esp32p4_dsi_irq_number(struct esp32p4_dsi *dsi);
int esp32p4_dsi_destroy(struct esp32p4_dsi *dsi);

struct drm_panel *esp32p4_dsi_get_panel(struct esp32p4_dsi *dsi);
unsigned int esp32p4_dsi_get_lanes(struct esp32p4_dsi *dsi);
unsigned int esp32p4_dsi_get_lane_mbps(struct esp32p4_dsi *dsi);
void esp32p4_dsi_report_link(struct esp32p4_dsi *dsi);

#endif /* _DRM_ESPRESSIF_ESP32P4_DSI_H */
