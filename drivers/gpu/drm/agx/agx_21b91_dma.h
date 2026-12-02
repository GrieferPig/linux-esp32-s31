/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef AGX_21B91_DMA_H
#define AGX_21B91_DMA_H
#include "agx_21b91_memory.h"
struct device;
struct agx21_dma_owner {
 struct device *dev;
 void *resource_group;
 int live;
 struct agx21_memory memory;
};
/* Before RUN only. Requires direct/identity DMA; returns ERR_PTR on error. */
struct agx21_dma_owner *agx21_dma_owner_create(struct device *dev);
/* Caller must already pin module/PM/device lifetimes, before the RUN write.
 * Afterwards no teardown/reset or user unbind is permitted until reboot.
 */
void agx21_dma_owner_retain_live(struct agx21_dma_owner *owner);
int agx21_dma_owner_release_unstarted(struct agx21_dma_owner *owner);
#endif
