/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#include <linux/device.h>
#include <linux/dma-direct.h>
#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/slab.h>
#include "agx_21b91_dma.h"

static int direct_identity_dma(struct device *dev)
{
 const struct bus_dma_region *range;
 unsigned int n=0;
 if (device_iommu_mapped(dev) || get_dma_ops(dev)) return 0;
 if (!dev->dma_range_map) return 1;
 for (range=dev->dma_range_map;range->size;range++) {
  if (++n>256 || range->cpu_start!=range->dma_start ||
      range->size>U64_MAX-range->cpu_start) return 0;
 }
 return 1;
}
static int checked_allocation(struct device *dev, size_t bytes, u8 **cpu, u64 *pa)
{
 dma_addr_t dma;
 u8 *p=dmam_alloc_coherent(dev,bytes,&dma,GFP_KERNEL|__GFP_NOWARN);
 phys_addr_t physical;
 if (!p) return -ENOMEM;
 physical=dma_to_phys(dev,dma);
 /* The firmware init envelope/table contain PAs, and GPU table entries also
  * contain PAs. Refuse non-identity DMA instead of treating an IOVA as a PA.
  */
 if ((u64)physical!=(u64)dma || ((u64)physical&(AGX21_PAGE-1)) ||
     !physical || physical>=(1ULL<<40) || bytes>(1ULL<<40)-physical ||
     (u64)dma_to_phys(dev,dma+bytes-1)!=(u64)physical+bytes-1)
  return -ERANGE;
 *cpu=p;*pa=physical;
 return 0;
}
struct agx21_dma_owner *agx21_dma_owner_create(struct device *dev)
{
 struct agx21_dma_owner *owner;
 void *group;
 u8 *arena,*init,*table,*boot;
 u64 arena_pa,init_pa,table_pa,boot_pa;
 int ret;
 if (!dev || !direct_identity_dma(dev)) return ERR_PTR(-EOPNOTSUPP);
 group=devres_open_group(dev,NULL,GFP_KERNEL);
 if (!group) return ERR_PTR(-ENOMEM);
 owner=devm_kzalloc(dev,sizeof(*owner),GFP_KERNEL);
 if (!owner) {ret=-ENOMEM;goto fail;}
 owner->dev=dev;owner->resource_group=group;
 ret=checked_allocation(dev,AGX21_ARENA_BYTES,&arena,&arena_pa);
 if (ret) goto fail;
 ret=checked_allocation(dev,AGX21_PAGE,&init,&init_pa);
 if (ret) goto fail;
 ret=checked_allocation(dev,AGX21_PAGE,&table,&table_pa);
 if (ret) goto fail;
 ret=checked_allocation(dev,AGX21_PAGE,&boot,&boot_pa);
 if (ret) goto fail;
 ret=agx21_memory_prepare(&owner->memory,arena,arena_pa,init,init_pa,
                         table,table_pa,boot,boot_pa);
 if (ret) {ret=-EINVAL;goto fail;}
 devres_close_group(dev,group);
 dev_info(dev,"GFX owned RAM: PA=%#llx FWVA=%#llx bytes=%#x used=%#x; not published\n",
  arena_pa,owner->memory.firmware_va,owner->memory.size,owner->memory.used);
 return owner;
fail:
 devres_release_group(dev,group);
 return ERR_PTR(ret);
}
void agx21_dma_owner_retain_live(struct agx21_dma_owner *owner)
{
 if (!owner || owner->live) return;
 /* Only metadata markers are removed; all allocations stay devm-owned. */
 devres_remove_group(owner->dev,owner->resource_group);
 owner->resource_group=NULL;
 owner->live=1;
}
int agx21_dma_owner_release_unstarted(struct agx21_dma_owner *owner)
{
 struct device *dev;
 void *group;
 if (!owner) return -EINVAL;
 if (owner->live) return -EBUSY;
 dev=owner->dev;group=owner->resource_group;
 /* This releases owner itself. Do not access it after this point. */
 devres_release_group(dev,group);
 return 0;
}
