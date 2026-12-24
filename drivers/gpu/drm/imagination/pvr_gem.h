/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/* Copyright (c) 2023 Imagination Technologies Ltd. */

#ifndef PVR_GEM_H
#define PVR_GEM_H

#include "pvr_rogue_heap_config.h"
#include "pvr_rogue_meta.h"

#include <uapi/drm/pvr_drm.h>

#include <drm/drm_gem.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_mm.h>

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/const.h>
#include <linux/compiler_attributes.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/refcount.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/types.h>

/* Forward declaration from "pvr_device.h". */
struct pvr_device;
struct pvr_file;

/**
 * DOC: Flags for DRM_IOCTL_PVR_CREATE_BO (kernel-only)
 *
 * Kernel-only values allowed in &pvr_gem_object->flags. The majority of options
 * for this field are specified in the UAPI header "pvr_drm.h" with a
 * DRM_PVR_BO_ prefix. To distinguish these internal options (which must exist
 * in ranges marked as "reserved" in the UAPI header), we drop the DRM prefix.
 * The public options should be used directly, DRM prefix and all.
 *
 * To avoid potentially confusing gaps in the UAPI options, these kernel-only
 * options are specified "in reverse", starting at bit 63.
 *
 * We use "reserved" to refer to bits defined here and not exposed in the UAPI.
 * Bits not defined anywhere are "undefined".
 *
 * CPU mapping options
 *    :PVR_BO_CPU_CACHED: By default, all GEM objects are mapped write-combined on the CPU. Set
 *       this flag to override this behaviour and map the object cached. If the dma_coherent
 *       property is present in devicetree, all allocations will be mapped as if this flag was set.
 *       This does not require any additional consideration at allocation time.
 *
 * Firmware options
 *    :PVR_BO_FW_NO_CLEAR_ON_RESET: By default, all FW objects are cleared and reinitialised on hard
 *       reset. Set this flag to override this behaviour and preserve buffer contents on reset.
 *
 * Device mapping options
 *    :PVR_BO_DEVICE_CACHE_COHERENT: Map the object's pages as cache coherent on the device (the
 *       CC bit of their page table entries). By default it is clear.
 */
#define PVR_BO_CPU_CACHED BIT_ULL(63)

#define PVR_BO_FW_NO_CLEAR_ON_RESET BIT_ULL(62)

#define PVR_BO_DEVICE_CACHE_COHERENT BIT_ULL(61)

#define PVR_BO_KERNEL_PINNED BIT_ULL(60)

#define PVR_BO_KERNEL_FLAGS_MASK (PVR_BO_CPU_CACHED | PVR_BO_FW_NO_CLEAR_ON_RESET | \
				  PVR_BO_DEVICE_CACHE_COHERENT | PVR_BO_KERNEL_PINNED)

/* Bits 59..3 are undefined. */
/* Bits 2..0 are defined in the UAPI. */

/* Other utilities. */
#define PVR_BO_UNDEFINED_MASK ~(PVR_BO_KERNEL_FLAGS_MASK | DRM_PVR_BO_FLAGS_MASK)

/*
 * All firmware-mapped memory uses (mostly) the same flags. Specifically,
 * firmware-mapped memory should be:
 *  * Read/write on the device,
 *  * Read/write on the CPU, and
 *  * Write-combined on the CPU.
 *
 * The only variation is in caching on the device.
 */
#define PVR_BO_FW_FLAGS_DEVICE_CACHED (ULL(0))
#define PVR_BO_FW_FLAGS_DEVICE_UNCACHED DRM_PVR_BO_BYPASS_DEVICE_CACHE

/**
 * struct pvr_gem_range - Per-page backing of a range-backed user object
 *
 * A range-backed object (powervr.range_backing=1 at creation, user object, not
 * PM/FW-protected) gets no pages at creation and none for its whole size at
 * VM_MAP. Each GPU mapping pins exactly the shmem pages it covers, and each CPU
 * fault pins exactly one page, so the unbound and untouched parts of a big
 * suballocator block (wgpu's gpu-allocator, Zink slabs) are never allocated.
 *
 * Every pinned page holds one folio reference and one DMA mapping. @pin counts
 * the GPU mappings (struct pvr_vm_gpuva with @pinned set) covering the page plus
 * one if the CPU has it mapped (bit set in @cpu). The page and its DMA mapping
 * go when @pin drops to zero.
 *
 * A whole-object backing (&drm_gem_shmem_object.sgt, from vmap, dma-buf pin or
 * export) can exist at the same time: it holds its own references to the same
 * shmem pages, so both views see the same memory.
 *
 * All fields are protected by the object's reservation.
 */
struct pvr_gem_range {
	/** @pages: Pinned page per object page, or %NULL. */
	struct page **pages;
	/** @dma: DMA address of each pinned page. */
	dma_addr_t *dma;
	/** @cpu: Pages that hold a CPU-fault pin (dropped after the CPU PTEs are zapped). */
	unsigned long *cpu;
	/**
	 * @held_map: Pages we paged in since the mapping was last made evictable.
	 * The mapping stays unevictable while any page is pinned, so an unpinned
	 * page of a still-pinned object stays in RAM: these are what we hold.
	 */
	unsigned long *held_map;
	/** @pin: Pin count of each page. */
	u32 *pin;
	/** @npages: Object size in pages. */
	unsigned long npages;
	/** @pinned: Number of pages with a non-zero @pin. */
	unsigned long pinned;
	/** @held: Number of bits set in @held_map (>= @pinned). */
	unsigned long held;
};

/**
 * struct pvr_idle - How long a VM context or a buffer object has gone unused
 *
 * Eviction waits for the fences of the owner's reservation and then for a
 * quiet time after the last of them (pvr_idle_quiet()).
 */
struct pvr_idle {
	/** @last_retired: Latest use seen: a job's submission or its fence's end. */
	ktime_t last_retired;
	/** @evicted_at: Latest eviction. */
	ktime_t evicted_at;
	/** @quiet_ms: Quiet time earned by an eviction that was undone too soon. */
	unsigned int quiet_ms;
};

/**
 * struct pvr_gem_object - powervr-specific wrapper for &struct drm_gem_object
 */
struct pvr_gem_object {
	/**
	 * @base: The underlying &struct drm_gem_shmem_object.
	 *
	 * .. note::
	 *
	 *    This member should not be accessed directly, but instead by
	 *    calling shmem_gem_from_pvr_gem().
	 */
	struct drm_gem_shmem_object base;

	/**
	 * @flags: Options set at creation-time. Some of these options apply to
	 * the creation operation itself (which are stored here for reference)
	 * with the remainder used for mapping options to both the device and
	 * CPU. These are used every time this object is mapped, but may be
	 * changed after creation.
	 *
	 * Must be a combination of DRM_PVR_BO_* and/or PVR_BO_* flags.
	 */
	u64 flags;

	/** @lru: Entry in &pvr_device.gem_reclaim.evictable; moved with the reservation held. */
	struct list_head lru;

	/** @scan: Entry in the list of a scan over every memcg, under gem_reclaim.scan_lock. */
	struct list_head scan;

	/** @young_until: Reclaim skips the object until these jiffies: its VM was not quiet. */
	unsigned long young_until;

	/** @pages_evicted: Backing pages released; protected by the reservation. */
	bool pages_evicted;

	/** @range: Per-page backing, or %NULL for a whole-object backing (see &struct pvr_gem_range). */
	struct pvr_gem_range *range;

	/**
	 * @pinned_bytes: This object's share of &pvr_device.gem_reclaim.pinned_bytes:
	 * its size while the whole object is backed, else the pages its range
	 * backing holds unevictable (&pvr_gem_range.held). Protected by the reservation.
	 */
	u64 pinned_bytes;

	/** @evicted_bytes: Bytes added to &pvr_device.gem_reclaim.evicted_bytes at eviction. */
	u64 evicted_bytes;

	/**
	 * @idle: Use by the jobs that named this object (&drm_pvr_job.bos).
	 * Protected by the reservation.
	 */
	struct pvr_idle idle;
};

static_assert(offsetof(struct pvr_gem_object, base) == 0,
	      "offsetof(struct pvr_gem_object, base) not zero");

#define shmem_gem_from_pvr_gem(pvr_obj) (&(pvr_obj)->base)

#define shmem_gem_to_pvr_gem(shmem_obj) container_of_const(shmem_obj, struct pvr_gem_object, base)

#define gem_from_pvr_gem(pvr_obj) (&(pvr_obj)->base.base)

#define gem_to_pvr_gem(gem_obj) container_of_const(gem_obj, struct pvr_gem_object, base.base)

/* Functions defined in pvr_gem.c */

struct drm_gem_object *pvr_gem_create_object(struct drm_device *drm_dev, size_t size);

struct pvr_gem_object *pvr_gem_object_create(struct pvr_device *pvr_dev,
					     size_t size, u64 flags);

struct pvr_gem_object *pvr_gem_object_create_user(struct pvr_device *pvr_dev,
						 size_t size, u64 flags);
void pvr_gem_lru_update_locked(struct pvr_gem_object *bo);
void pvr_gem_lru_remove(struct pvr_gem_object *bo);
void pvr_gem_shrinker_debugfs_init(struct pvr_device *pvr_dev, struct dentry *root);
int pvr_gem_shrinker_init(struct pvr_device *pvr_dev);
void pvr_gem_shrinker_fini(struct pvr_device *pvr_dev);
void pvr_gem_release_pages_locked(struct pvr_gem_object *bo, u64 resident_bytes);

struct sg_table *pvr_gem_get_pages_sgt_locked(struct pvr_gem_object *pvr_obj);

bool pvr_gem_is_resident(struct pvr_gem_object *bo);
int pvr_gem_range_pin_locked(struct pvr_gem_object *bo, u64 offset, u64 size);
void pvr_gem_range_unpin_locked(struct pvr_gem_object *bo, u64 offset, u64 size);
struct sg_table *pvr_gem_range_sgt(struct pvr_gem_object *bo, u64 offset, u64 size);
void pvr_gem_range_sgt_free(struct sg_table *sgt);
bool pvr_gem_range_backing_enabled(void);

int pvr_gem_object_into_handle(struct pvr_gem_object *pvr_obj,
			       struct pvr_file *pvr_file, u32 *handle);
struct pvr_gem_object *pvr_gem_object_from_handle(struct pvr_file *pvr_file,
						  u32 handle);

struct sg_table *pvr_gem_object_get_pages_sgt(struct pvr_gem_object *pvr_obj);

void *pvr_gem_object_vmap(struct pvr_gem_object *pvr_obj);
void pvr_gem_object_vunmap(struct pvr_gem_object *pvr_obj);

int pvr_gem_get_dma_addr(struct pvr_gem_object *pvr_obj, u32 offset,
			 dma_addr_t *dma_addr_out);

/**
 * pvr_gem_object_get() - Acquire reference on pvr_gem_object
 * @pvr_obj: Pointer to object to acquire reference on.
 */
static __always_inline void
pvr_gem_object_get(struct pvr_gem_object *pvr_obj)
{
	drm_gem_object_get(gem_from_pvr_gem(pvr_obj));
}

/**
 * pvr_gem_object_put() - Release reference on pvr_gem_object
 * @pvr_obj: Pointer to object to release reference on.
 */
static __always_inline void
pvr_gem_object_put(struct pvr_gem_object *pvr_obj)
{
	drm_gem_object_put(gem_from_pvr_gem(pvr_obj));
}

static __always_inline size_t
pvr_gem_object_size(struct pvr_gem_object *pvr_obj)
{
	return gem_from_pvr_gem(pvr_obj)->size;
}

#endif /* PVR_GEM_H */
