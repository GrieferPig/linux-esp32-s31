// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright (c) 2023 Imagination Technologies Ltd. */

#include "pvr_device.h"
#include "pvr_gem.h"
#include "pvr_vm.h"

#include <drm/drm_gem.h>
#include <drm/drm_prime.h>

#include <linux/compiler.h>
#include <linux/compiler_attributes.h>
#include <linux/dma-buf.h>
#include <linux/dma-direction.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/gfp.h>
#include <linux/iosys-map.h>
#include <linux/log2.h>
#include <linux/mutex.h>
#include <linux/mm.h>
#include <linux/pagemap.h>
#include <linux/property.h>
#include <linux/refcount.h>
#include <linux/scatterlist.h>
#include <linux/folio_batch.h>
#include <linux/shmem_fs.h>
#include <linux/slab.h>
#include <linux/swap.h>

static bool range_backing = true;
module_param(range_backing, bool, 0644);
MODULE_PARM_DESC(range_backing,
		 "Back user BOs only where GPU-mapped or CPU-touched, per page (latched per BO at creation; 0 = whole BO at first VM_MAP/fault, default 1)");

bool pvr_gem_range_backing_enabled(void)
{
	return READ_ONCE(range_backing);
}

static void pvr_gem_range_put_page(struct pvr_gem_object *bo, pgoff_t i);
static void pvr_gem_range_drop_cpu_locked(struct pvr_gem_object *bo, bool rescue);
static void pvr_gem_range_forget_held(struct pvr_gem_object *bo);

/* Keep gem_reclaim.pinned_bytes equal to the sum of every object's backing. */
static void pvr_gem_account_locked(struct pvr_gem_object *bo)
{
	struct drm_gem_object *obj = gem_from_pvr_gem(bo);
	u64 now = 0;

	if (drm_gem_is_imported(obj))
		return;
	if (bo->base.sgt)
		now = obj->size;
	else if (bo->range)
		now = (u64)bo->range->held << PAGE_SHIFT;
	if (now != bo->pinned_bytes) {
		atomic64_add((s64)(now - bo->pinned_bytes),
			     &to_pvr_device(obj->dev)->gem_reclaim.pinned_bytes);
		bo->pinned_bytes = now;
	}
}

static void pvr_gem_clear_evicted_locked(struct pvr_gem_object *bo)
{
	struct drm_gem_object *obj = gem_from_pvr_gem(bo);

	if (!bo->pages_evicted)
		return;
	bo->pages_evicted = false;
	atomic64_sub(bo->evicted_bytes, &to_pvr_device(obj->dev)->gem_reclaim.evicted_bytes);
	bo->evicted_bytes = 0;
}

static void pvr_gem_object_free(struct drm_gem_object *obj)
{
	struct drm_gem_shmem_object *shmem_obj = to_drm_gem_shmem_obj(obj);

	struct pvr_gem_object *bo = gem_to_pvr_gem(obj);
	struct pvr_device *pvr_dev = to_pvr_device(obj->dev);

	pvr_gem_lru_remove(bo);
	atomic_dec(&pvr_dev->live.gem_objs);
	atomic64_sub(obj->size, &pvr_dev->live.gem_bytes);
	if (bo->pages_evicted)
		atomic64_sub(bo->evicted_bytes, &pvr_dev->gem_reclaim.evicted_bytes);
	if (bo->range) {
		struct pvr_gem_range *r = bo->range;
		pgoff_t i;

		/* No GPU mapping is left (each VA holds a reference), and no CPU mapping. */
		pvr_gem_range_drop_cpu_locked(bo, false);
		for (i = 0; i < r->npages; i++) {
			if (!r->pin[i])
				continue;
			atomic64_inc(&pvr_dev->gem_reclaim.range_unpin_leak);
			r->pin[i] = 0;
			pvr_gem_range_put_page(bo, i);
		}
		pvr_gem_range_forget_held(bo);
		atomic_dec(&pvr_dev->gem_reclaim.range_bos);
		atomic64_sub(obj->size, &pvr_dev->gem_reclaim.range_bo_bytes);
		kvfree(r);
		bo->range = NULL;
	}
	atomic64_sub(bo->pinned_bytes, &pvr_dev->gem_reclaim.pinned_bytes);
	bo->pinned_bytes = 0;
	shmem_obj->pages_mark_dirty_on_put = true;
	drm_gem_shmem_free(shmem_obj);
}

static struct dma_buf *pvr_gem_export(struct drm_gem_object *obj, int flags)
{
	struct pvr_gem_object *pvr_obj = gem_to_pvr_gem(obj);

	if (pvr_obj->flags & DRM_PVR_BO_PM_FW_PROTECT)
		return ERR_PTR(-EPERM);

	return drm_gem_prime_export(obj, flags);
}

static int pvr_gem_mmap(struct drm_gem_object *gem_obj, struct vm_area_struct *vma)
{
	struct pvr_gem_object *pvr_obj = gem_to_pvr_gem(gem_obj);
	struct drm_gem_shmem_object *shmem_obj = shmem_gem_from_pvr_gem(pvr_obj);

	if (drm_gem_is_imported(gem_obj))
		return drm_gem_shmem_mmap(shmem_obj, vma);

	if (!(pvr_obj->flags & DRM_PVR_BO_ALLOW_CPU_USERSPACE_ACCESS))
		return -EINVAL;
	if (vma_is_cow_mapping(vma))
		return -EINVAL;

	vm_flags_set(vma, VM_PFNMAP | VM_DONTEXPAND | VM_DONTDUMP);
	vma->vm_page_prot = vma_get_page_prot(vma);
	if (shmem_obj->map_wc)
		vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
	return 0;
}

static enum drm_gem_object_status pvr_gem_object_status(struct drm_gem_object *obj)
{
	struct drm_gem_shmem_object *shmem_obj = to_drm_gem_shmem_obj(obj);
	struct pvr_gem_object *bo = gem_to_pvr_gem(obj);

	if (drm_gem_is_imported(obj) || shmem_obj->pages ||
	    (bo->range && READ_ONCE(bo->range->pinned)))
		return DRM_GEM_OBJECT_RESIDENT;

	return 0;
}

static int pvr_gem_range_cpu_pin_locked(struct pvr_gem_object *bo, pgoff_t i);

static vm_fault_t pvr_gem_fault(struct vm_fault *vmf)
{
	struct drm_gem_object *obj = vmf->vma->vm_private_data;
	struct pvr_gem_object *bo = gem_to_pvr_gem(obj);
	pgoff_t offset = vmf->pgoff - vmf->vma->vm_pgoff;
	vm_fault_t ret;
	struct sg_table *sgt;

	if (offset >= obj->size >> PAGE_SHIFT)
		return VM_FAULT_SIGBUS;
	dma_resv_lock(obj->resv, NULL);
	if (bo->range && !bo->base.sgt) {
		/* Range backing: page in and pin only the faulting page. */
		int err = pvr_gem_range_cpu_pin_locked(bo, offset);

		if (err)
			ret = err == -ENOMEM ? VM_FAULT_OOM : VM_FAULT_SIGBUS;
		else
			ret = vmf_insert_pfn(vmf->vma, vmf->address,
					     page_to_pfn(bo->range->pages[offset]));
		dma_resv_unlock(obj->resv);
		return ret;
	}
	sgt = pvr_gem_get_pages_sgt_locked(bo);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt) == -ENOMEM ? VM_FAULT_OOM : VM_FAULT_SIGBUS;
	} else {
		bo->base.pages_mark_dirty_on_put = true;
		ret = vmf_insert_pfn(vmf->vma, vmf->address,
				     page_to_pfn(bo->base.pages[offset]));
	}
	dma_resv_unlock(obj->resv);
	return ret;
}

static const struct vm_operations_struct pvr_gem_vm_ops = {
	.fault = pvr_gem_fault,
	.open = drm_gem_vm_open,
	.close = drm_gem_vm_close,
};

static int pvr_gem_pin(struct drm_gem_object *obj)
{
	struct pvr_gem_object *bo = gem_to_pvr_gem(obj);
	int err = PTR_ERR_OR_ZERO(pvr_gem_get_pages_sgt_locked(bo));

	if (!err)
		err = drm_gem_shmem_pin_locked(&bo->base);
	pvr_gem_lru_update_locked(bo);
	return err;
}

static void pvr_gem_unpin(struct drm_gem_object *obj)
{
	struct pvr_gem_object *bo = gem_to_pvr_gem(obj);

	drm_gem_shmem_unpin_locked(&bo->base);
	pvr_gem_lru_update_locked(bo);
}

static int pvr_gem_vmap(struct drm_gem_object *obj, struct iosys_map *map)
{
	struct pvr_gem_object *bo = gem_to_pvr_gem(obj);
	int err = PTR_ERR_OR_ZERO(pvr_gem_get_pages_sgt_locked(bo));

	if (!err)
		err = drm_gem_shmem_vmap_locked(&bo->base, map);
	pvr_gem_lru_update_locked(bo);
	return err;
}

static void pvr_gem_vunmap(struct drm_gem_object *obj, struct iosys_map *map)
{
	struct pvr_gem_object *bo = gem_to_pvr_gem(obj);

	drm_gem_shmem_vunmap_locked(&bo->base, map);
	pvr_gem_lru_update_locked(bo);
}

static const struct drm_gem_object_funcs pvr_gem_object_funcs = {
	.free = pvr_gem_object_free,
	.status = pvr_gem_object_status,
	.print_info = drm_gem_shmem_object_print_info,
	.export = pvr_gem_export,
	.pin = pvr_gem_pin,
	.unpin = pvr_gem_unpin,
	.get_sg_table = drm_gem_shmem_object_get_sg_table,
	.vmap = pvr_gem_vmap,
	.vunmap = pvr_gem_vunmap,
	.mmap = pvr_gem_mmap,
	.vm_ops = &pvr_gem_vm_ops,
};

/**
 * pvr_gem_object_flags_validate() - Verify that a collection of PowerVR GEM
 * mapping and/or creation flags form a valid combination.
 * @flags: PowerVR GEM mapping/creation flags to validate.
 *
 * This function explicitly allows kernel-only flags. All ioctl entrypoints
 * should do their own validation as well as relying on this function.
 *
 * Return:
 *  * %true if @flags contains valid mapping and/or creation flags, or
 *  * %false otherwise.
 */
static bool
pvr_gem_object_flags_validate(u64 flags)
{
	static const u64 invalid_combinations[] = {
		/*
		 * Memory flagged as PM/FW-protected cannot be mapped to
		 * userspace. To make this explicit, we require that the two
		 * flags allowing each of these respective features are never
		 * specified together.
		 */
		(DRM_PVR_BO_PM_FW_PROTECT |
		 DRM_PVR_BO_ALLOW_CPU_USERSPACE_ACCESS),
	};

	/*
	 * Check for bits set in undefined regions. Reserved regions refer to
	 * options that can only be set by the kernel. These are explicitly
	 * allowed in most cases, and must be checked specifically in IOCTL
	 * callback code.
	 */
	if ((flags & PVR_BO_UNDEFINED_MASK) != 0)
		return false;

	/*
	 * Check for all combinations of flags marked as invalid in the array
	 * above.
	 */
	for (int i = 0; i < ARRAY_SIZE(invalid_combinations); ++i) {
		u64 combo = invalid_combinations[i];

		if ((flags & combo) == combo)
			return false;
	}

	return true;
}

/**
 * pvr_gem_object_into_handle() - Convert a reference to an object into a
 * userspace-accessible handle.
 * @pvr_obj: [IN] Target PowerVR-specific object.
 * @pvr_file: [IN] File to associate the handle with.
 * @handle: [OUT] Pointer to store the created handle in. Remains unmodified if
 * an error is encountered.
 *
 * If an error is encountered, ownership of @pvr_obj will not have been
 * transferred. If this function succeeds, however, further use of @pvr_obj is
 * considered undefined behaviour unless another reference to it is explicitly
 * held.
 *
 * Return:
 *  * 0 on success, or
 *  * Any error encountered while attempting to allocate a handle on @pvr_file.
 */
int
pvr_gem_object_into_handle(struct pvr_gem_object *pvr_obj,
			   struct pvr_file *pvr_file, u32 *handle)
{
	struct drm_gem_object *gem_obj = gem_from_pvr_gem(pvr_obj);
	struct drm_file *file = from_pvr_file(pvr_file);

	u32 new_handle;
	int err;

	err = drm_gem_handle_create(file, gem_obj, &new_handle);
	if (err)
		return err;

	/*
	 * Release our reference to @pvr_obj, effectively transferring
	 * ownership to the handle.
	 */
	pvr_gem_object_put(pvr_obj);

	/*
	 * Do not store the new handle in @handle until no more errors can
	 * occur.
	 */
	*handle = new_handle;

	return 0;
}

/**
 * pvr_gem_object_from_handle() - Obtain a reference to an object from a
 * userspace handle.
 * @pvr_file: PowerVR-specific file to which @handle is associated.
 * @handle: Userspace handle referencing the target object.
 *
 * On return, @handle always maintains its reference to the requested object
 * (if it had one in the first place). If this function succeeds, the returned
 * object will hold an additional reference. When the caller is finished with
 * the returned object, they should call pvr_gem_object_put() on it to release
 * this reference.
 *
 * Return:
 *  * A pointer to the requested PowerVR-specific object on success, or
 *  * %NULL otherwise.
 */
struct pvr_gem_object *
pvr_gem_object_from_handle(struct pvr_file *pvr_file, u32 handle)
{
	struct drm_file *file = from_pvr_file(pvr_file);
	struct drm_gem_object *gem_obj;

	gem_obj = drm_gem_object_lookup(file, handle);
	if (!gem_obj)
		return NULL;

	return gem_to_pvr_gem(gem_obj);
}

/**
 * pvr_gem_object_vmap() - Map a PowerVR GEM object into CPU virtual address
 * space.
 * @pvr_obj: Target PowerVR GEM object.
 *
 * Once the caller is finished with the CPU mapping, they must call
 * pvr_gem_object_vunmap() on @pvr_obj.
 *
 * If @pvr_obj is CPU-cached, dma_sync_sgtable_for_cpu() is called to make
 * sure the CPU mapping is consistent.
 *
 * Return:
 *  * A pointer to the CPU mapping on success,
 *  * -%ENOMEM if the mapping fails, or
 *  * Any error encountered while attempting to acquire a reference to the
 *    backing pages for @pvr_obj.
 */
void *
pvr_gem_object_vmap(struct pvr_gem_object *pvr_obj)
{
	struct drm_gem_shmem_object *shmem_obj = shmem_gem_from_pvr_gem(pvr_obj);
	struct drm_gem_object *obj = gem_from_pvr_gem(pvr_obj);
	struct iosys_map map;
	int err;

	dma_resv_lock(obj->resv, NULL);

	err = PTR_ERR_OR_ZERO(pvr_gem_get_pages_sgt_locked(pvr_obj));
	if (err)
		goto err_unlock;

	err = pvr_gem_vmap(obj, &map);
	if (err)
		goto err_unlock;

	if (pvr_obj->flags & PVR_BO_CPU_CACHED) {
		struct device *dev = shmem_obj->base.dev->dev;

		/* If shmem_obj->sgt is NULL, that means the buffer hasn't been mapped
		 * in GPU space yet.
		 */
		if (shmem_obj->sgt)
			dma_sync_sgtable_for_cpu(dev, shmem_obj->sgt, DMA_BIDIRECTIONAL);
	}

	dma_resv_unlock(obj->resv);

	return map.vaddr;

err_unlock:
	dma_resv_unlock(obj->resv);

	return ERR_PTR(err);
}

/**
 * pvr_gem_object_vunmap() - Unmap a PowerVR memory object from CPU virtual
 * address space.
 * @pvr_obj: Target PowerVR GEM object.
 *
 * If @pvr_obj is CPU-cached, dma_sync_sgtable_for_device() is called to make
 * sure the GPU mapping is consistent.
 */
void
pvr_gem_object_vunmap(struct pvr_gem_object *pvr_obj)
{
	struct drm_gem_shmem_object *shmem_obj = shmem_gem_from_pvr_gem(pvr_obj);
	struct iosys_map map = IOSYS_MAP_INIT_VADDR(shmem_obj->vaddr);
	struct drm_gem_object *obj = gem_from_pvr_gem(pvr_obj);

	if (WARN_ON(!map.vaddr))
		return;

	dma_resv_lock(obj->resv, NULL);

	if (pvr_obj->flags & PVR_BO_CPU_CACHED) {
		struct device *dev = shmem_obj->base.dev->dev;

		/* If shmem_obj->sgt is NULL, that means the buffer hasn't been mapped
		 * in GPU space yet.
		 */
		if (shmem_obj->sgt)
			dma_sync_sgtable_for_device(dev, shmem_obj->sgt, DMA_BIDIRECTIONAL);
	}

	pvr_gem_vunmap(obj, &map);

	dma_resv_unlock(obj->resv);
}

/**
 * pvr_gem_object_zero() - Zeroes the physical memory behind an object.
 * @pvr_obj: Target PowerVR GEM object.
 *
 * Return:
 *  * 0 on success, or
 *  * Any error encountered while attempting to map @pvr_obj to the CPU (see
 *    pvr_gem_object_vmap()).
 */
static int
pvr_gem_object_zero(struct pvr_gem_object *pvr_obj)
{
	void *cpu_ptr;

	cpu_ptr = pvr_gem_object_vmap(pvr_obj);
	if (IS_ERR(cpu_ptr))
		return PTR_ERR(cpu_ptr);

	memset(cpu_ptr, 0, pvr_gem_object_size(pvr_obj));

	/* Make sure the zero-ing is done before vumap-ing the object. */
	wmb();

	pvr_gem_object_vunmap(pvr_obj);

	return 0;
}

/**
 * pvr_gem_create_object() - Allocate and pre-initializes a pvr_gem_object
 * @drm_dev: DRM device creating this object.
 * @size: Size of the object to allocate in bytes.
 *
 * Return:
 *  * The new pre-initialized GEM object on success,
 *  * -ENOMEM if the allocation failed.
 */
struct drm_gem_object *pvr_gem_create_object(struct drm_device *drm_dev, size_t size)
{
	struct pvr_device *pvr_dev = to_pvr_device(drm_dev);
	struct drm_gem_object *gem_obj;
	struct pvr_gem_object *pvr_obj;

	pvr_obj = kmem_cache_alloc_lru(pvr_dev->gem_reclaim.bo_cache,
				       &pvr_dev->gem_reclaim.evictable,
				       GFP_KERNEL | __GFP_ZERO);
	if (!pvr_obj)
		return ERR_PTR(-ENOMEM);
	INIT_LIST_HEAD(&pvr_obj->lru);
	INIT_LIST_HEAD(&pvr_obj->scan);
	pvr_obj->young_until = jiffies;

	gem_obj = gem_from_pvr_gem(pvr_obj);
	gem_obj->funcs = &pvr_gem_object_funcs;
	/* Counted here and in pvr_gem_object_free(): created and imported alike */
	atomic_inc(&pvr_dev->live.gem_objs);
	atomic64_add(size, &pvr_dev->live.gem_bytes);

	return gem_obj;
}

/**
 * pvr_gem_object_create() - Creates a PowerVR-specific buffer object.
 * @pvr_dev: Target PowerVR device.
 * @size: Size of the object to allocate in bytes. Must be greater than zero.
 * Any value which is not an exact multiple of the system page size will be
 * rounded up to satisfy this condition.
 * @flags: Options which affect both this operation and future mapping
 * operations performed on the returned object. Must be a combination of
 * DRM_PVR_BO_* and/or PVR_BO_* flags.
 *
 * The created object may be larger than @size, but can never be smaller. To
 * get the exact size, call pvr_gem_object_size() on the returned pointer.
 *
 * Return:
 *  * The newly-minted PowerVR-specific buffer object on success,
 *  * -%EINVAL if @size is zero or @flags is not valid,
 *  * -%ENOMEM if sufficient physical memory cannot be allocated, or
 *  * Any other error returned by drm_gem_create_mmap_offset().
 */
static struct pvr_gem_object *
pvr_gem_object_create_common(struct pvr_device *pvr_dev, size_t size, u64 flags)
{
	struct drm_device *drm_dev = from_pvr_device(pvr_dev);
	struct drm_gem_shmem_object *shmem_obj;
	struct pvr_gem_object *pvr_obj;
	struct sg_table *sgt;
	int err;

	/* Verify @size and @flags before continuing. */
	if (size == 0 || !pvr_gem_object_flags_validate(flags))
		return ERR_PTR(-EINVAL);

	if (device_get_dma_attr(drm_dev->dev) == DEV_DMA_COHERENT)
		flags |= PVR_BO_CPU_CACHED;

	shmem_obj = drm_gem_shmem_create(drm_dev, size);
	if (IS_ERR(shmem_obj))
		return ERR_CAST(shmem_obj);

	shmem_obj->map_wc = !(flags & PVR_BO_CPU_CACHED);
	pvr_obj = shmem_gem_to_pvr_gem(shmem_obj);
	pvr_obj->flags = flags;

	/*
	 * User objects may be backed per page (see struct pvr_gem_range). Kernel
	 * objects and PM/FW-protected ones (free lists, which the kernel walks
	 * through the whole sg table) stay whole.
	 */
	if (!(flags & (PVR_BO_KERNEL_PINNED | DRM_PVR_BO_PM_FW_PROTECT)) &&
	    READ_ONCE(range_backing)) {
		size_t npages = shmem_obj->base.size >> PAGE_SHIFT;
		size_t longs = BITS_TO_LONGS(npages);
		struct pvr_gem_range *r;

		r = kvzalloc(sizeof(*r) + npages * (sizeof(*r->pages) + sizeof(*r->dma) +
						    sizeof(*r->pin)) + 2 * longs * sizeof(long),
			     GFP_KERNEL);
		if (!r) {
			pvr_gem_object_put(pvr_obj);
			return ERR_PTR(-ENOMEM);
		}
		/* 8-byte members first, the u32 counts last. */
		r->pages = (struct page **)(r + 1);
		r->dma = (dma_addr_t *)(r->pages + npages);
		r->cpu = (unsigned long *)(r->dma + npages);
		r->held_map = r->cpu + longs;
		r->pin = (u32 *)(r->held_map + longs);
		r->npages = npages;
		pvr_obj->range = r;
		atomic_inc(&pvr_dev->gem_reclaim.range_bos);
		atomic64_add(shmem_obj->base.size, &pvr_dev->gem_reclaim.range_bo_bytes);
	}

	if (!(flags & PVR_BO_KERNEL_PINNED))
		return pvr_obj;

	sgt = pvr_gem_object_get_pages_sgt(pvr_obj);
	if (IS_ERR(sgt)) {
		err = PTR_ERR(sgt);
		goto err_shmem_object_free;
	}

	dma_sync_sgtable_for_device(drm_dev->dev, sgt, DMA_BIDIRECTIONAL);

	/*
	 * Do this last because pvr_gem_object_zero() requires a fully
	 * configured instance of struct pvr_gem_object.
	 */
	pvr_gem_object_zero(pvr_obj);

	return pvr_obj;

err_shmem_object_free:
	drm_gem_shmem_free(shmem_obj);

	return ERR_PTR(err);
}

/**
 * pvr_gem_get_dma_addr() - Get DMA address for given offset in object
 * @pvr_obj: Pointer to object to lookup address in.
 * @offset: Offset within object to lookup address at.
 * @dma_addr_out: Pointer to location to store DMA address.
 *
 * Returns:
 *  * 0 on success, or
 *  * -%EINVAL if object is not currently backed, or if @offset is out of valid
 *    range for this object.
 */
int
pvr_gem_get_dma_addr(struct pvr_gem_object *pvr_obj, u32 offset,
		     dma_addr_t *dma_addr_out)
{
	struct drm_gem_shmem_object *shmem_obj = shmem_gem_from_pvr_gem(pvr_obj);
	u32 accumulated_offset = 0;
	struct scatterlist *sgl;
	unsigned int sgt_idx;

	if (!shmem_obj->sgt || offset >= pvr_gem_object_size(pvr_obj))
		return -EINVAL;
	for_each_sgtable_dma_sg(shmem_obj->sgt, sgl, sgt_idx) {
		u32 new_offset = accumulated_offset + sg_dma_len(sgl);

		if (offset >= accumulated_offset && offset < new_offset) {
			*dma_addr_out = sg_dma_address(sgl) +
					(offset - accumulated_offset);
			return 0;
		}

		accumulated_offset = new_offset;
	}

	return -EINVAL;
}

struct pvr_gem_object *pvr_gem_object_create(struct pvr_device *pvr_dev,
					  size_t size, u64 flags)
{
	return pvr_gem_object_create_common(pvr_dev, size, flags | PVR_BO_KERNEL_PINNED);
}

struct pvr_gem_object *pvr_gem_object_create_user(struct pvr_device *pvr_dev,
					       size_t size, u64 flags)
{
	return pvr_gem_object_create_common(pvr_dev, size, flags);
}

/* The shmem helper's locked page-in entry points are private to that helper. */
struct sg_table *pvr_gem_get_pages_sgt_locked(struct pvr_gem_object *pvr_obj)
{
	struct drm_gem_shmem_object *shmem = &pvr_obj->base;
	struct drm_gem_object *obj = &shmem->base;
	struct sg_table *sgt;
	int err;

	dma_resv_assert_held(obj->resv);
	if (shmem->sgt)
		return shmem->sgt;
	if (drm_gem_is_imported(obj))
		return ERR_PTR(-EINVAL);

	/* pin_locked gets pages without recursively acquiring the reservation. */
	err = drm_gem_shmem_pin_locked(shmem);
	if (err)
		return ERR_PTR(err);
	sgt = drm_gem_shmem_get_sg_table(shmem);
	if (IS_ERR(sgt)) {
		err = PTR_ERR(sgt);
		goto unpin;
	}
	err = dma_map_sgtable(obj->dev->dev, sgt, DMA_BIDIRECTIONAL, 0);
	if (err) {
		sg_free_table(sgt);
		kfree(sgt);
		goto unpin;
	}
	/* Transfer the temporary pin's page reference to the sgt. */
	refcount_inc(&shmem->pages_use_count);
	shmem->sgt = sgt;
	pvr_gem_clear_evicted_locked(pvr_obj);
	pvr_gem_account_locked(pvr_obj);
unpin:
	drm_gem_shmem_unpin_locked(shmem);
	if (!err)
		pvr_gem_lru_update_locked(pvr_obj);
	return err ? ERR_PTR(err) : sgt;
}

struct sg_table *pvr_gem_object_get_pages_sgt(struct pvr_gem_object *pvr_obj)
{
	struct drm_gem_object *obj = gem_from_pvr_gem(pvr_obj);
	struct sg_table *sgt;
	int err;

	err = dma_resv_lock_interruptible(obj->resv, NULL);
	if (err)
		return ERR_PTR(err);
	sgt = pvr_gem_get_pages_sgt_locked(pvr_obj);
	dma_resv_unlock(obj->resv);
	return sgt;
}

/**
 * pvr_gem_release_pages_locked() - Release an idle object's backing (eviction)
 * @bo: Target object. Every GPU mapping of it must already be cleared and
 *      flushed (pvr_vm_evict_bo()), and for a range-backed object the GPU
 *      mappings' page pins already dropped.
 * @resident_bytes: The object's pinned bytes before eviction began.
 *
 * Zaps the CPU mappings first, then drops the whole-object backing and the
 * range backing's CPU-fault pins.
 */
void pvr_gem_release_pages_locked(struct pvr_gem_object *bo, u64 resident_bytes)
{
	struct drm_gem_object *obj = gem_from_pvr_gem(bo);
	struct pvr_device *pvr_dev = to_pvr_device(obj->dev);

	dma_resv_assert_held(obj->resv);
	drm_vma_node_unmap(&obj->vma_node, obj->dev->anon_inode->i_mapping);
	if (bo->base.sgt) {
		bo->base.pages_mark_dirty_on_put = true;
		__drm_gem_shmem_free_sgt_locked(&bo->base);
		drm_gem_shmem_put_pages_locked(&bo->base);
	}
	if (bo->range) {
		pvr_gem_range_drop_cpu_locked(bo, true);
		/* drm_gem_put_pages() cleared it; pages still pinned stay off swap. */
		if (bo->range->pinned)
			mapping_set_unevictable(obj->filp->f_mapping);
	}
	pvr_gem_clear_evicted_locked(bo);
	bo->pages_evicted = true;
	bo->evicted_bytes = resident_bytes;
	atomic64_add(resident_bytes, &pvr_dev->gem_reclaim.evicted_bytes);
	pvr_gem_account_locked(bo);
	pvr_gem_lru_remove(bo);
}

/**
 * pvr_gem_is_resident() - Whether an object holds any backing pages of ours
 * @bo: Target object; reservation held.
 */
bool pvr_gem_is_resident(struct pvr_gem_object *bo)
{
	return bo->base.sgt || (bo->range && bo->range->pinned);
}

/* Page in object page @i, pin it and map it for the device. */
static int pvr_gem_range_get_page(struct pvr_gem_object *bo, pgoff_t i)
{
	struct drm_gem_object *obj = gem_from_pvr_gem(bo);
	struct address_space *mapping = obj->filp->f_mapping;
	struct pvr_gem_range *r = bo->range;
	struct device *dev = obj->dev->dev;
	struct folio *folio;
	struct page *page;
	dma_addr_t dma;

	/*
	 * As drm_gem_get_pages(): a pinned page must never be written to swap
	 * (zram would hold a second copy, and later GPU writes would be lost).
	 */
	mapping_set_unevictable(mapping);
	folio = shmem_read_folio_gfp(mapping, i, mapping_gfp_mask(mapping));
	if (IS_ERR(folio))
		return PTR_ERR(folio);
	page = folio_file_page(folio, i);
	/* Also cleans the CPU cache lines of shmem's zeroing before any WC or GPU access. */
	dma = dma_map_page(dev, page, 0, PAGE_SIZE, DMA_BIDIRECTIONAL);
	if (dma_mapping_error(dev, dma)) {
		folio_put(folio);
		return -ENOMEM;
	}
	r->pages[i] = page;
	r->dma[i] = dma;
	r->pinned++;
	atomic64_add(PAGE_SIZE, &to_pvr_device(obj->dev)->gem_reclaim.range_pinned_bytes);
	if (!__test_and_set_bit(i, r->held_map)) {
		r->held++;
		atomic64_add(PAGE_SIZE, &to_pvr_device(obj->dev)->gem_reclaim.range_held_bytes);
	}
	return 0;
}

/* Drop page @i whose pin count just reached zero. */
static void pvr_gem_range_put_page(struct pvr_gem_object *bo, pgoff_t i)
{
	struct drm_gem_object *obj = gem_from_pvr_gem(bo);
	struct pvr_gem_range *r = bo->range;
	struct folio *folio = page_folio(r->pages[i]);

	dma_unmap_page(obj->dev->dev, r->dma[i], PAGE_SIZE, DMA_BIDIRECTIONAL);
	/* The GPU or the CPU may have written it: keep the data when it is reclaimed. */
	folio_mark_dirty(folio);
	folio_mark_accessed(folio);
	folio_put(folio);
	r->pages[i] = NULL;
	r->dma[i] = 0;
	r->pinned--;
	atomic64_sub(PAGE_SIZE, &to_pvr_device(obj->dev)->gem_reclaim.range_pinned_bytes);
}

/*
 * Folios added while the mapping was unevictable sit on the unevictable LRU,
 * which reclaim never scans; clearing the flag alone leaves them there. Move
 * them back as drm_gem_put_pages() (drm_gem_check_release_batch()) and
 * shmem_unlock_mapping() do.
 */
static void pvr_gem_mapping_make_evictable(struct address_space *mapping)
{
	struct folio_batch fbatch;
	pgoff_t index = 0;

	mapping_clear_unevictable(mapping);
	folio_batch_init(&fbatch);
	while (filemap_get_folios(mapping, &index, ~0UL, &fbatch)) {
		check_move_unevictable_folios(&fbatch);
		folio_batch_release(&fbatch);
		cond_resched();
	}
}

static void pvr_gem_range_forget_held(struct pvr_gem_object *bo)
{
	struct pvr_gem_range *r = bo->range;

	if (!r->held)
		return;
	atomic64_sub((u64)r->held << PAGE_SHIFT,
		     &to_pvr_device(gem_from_pvr_gem(bo)->dev)->gem_reclaim.range_held_bytes);
	bitmap_zero(r->held_map, r->npages);
	r->held = 0;
}

/*
 * After the last range pin is gone: the pages we paged in may swap again
 * (unless a whole-object backing still holds them). @rescue is false on
 * free, where the file is about to be truncated anyway.
 */
static void pvr_gem_range_idle_locked(struct pvr_gem_object *bo, bool rescue)
{
	struct drm_gem_object *obj = gem_from_pvr_gem(bo);

	if (bo->range->pinned)
		return;
	if (!bo->base.pages) {
		if (rescue && bo->range->held)
			pvr_gem_mapping_make_evictable(obj->filp->f_mapping);
		else
			mapping_clear_unevictable(obj->filp->f_mapping);
		pvr_gem_range_forget_held(bo);
	}
	if (!bo->base.sgt)
		pvr_gem_lru_remove(bo);
}

static bool pvr_gem_range_valid(struct pvr_gem_object *bo, u64 offset, u64 size)
{
	return bo->range && size && !((offset | size) & ~PAGE_MASK) &&
	       offset < ((u64)bo->range->npages << PAGE_SHIFT) &&
	       size <= ((u64)bo->range->npages << PAGE_SHIFT) - offset;
}

/**
 * pvr_gem_range_unpin_locked() - Drop one pin from each page of a range
 * @bo: Range-backed object; reservation held.
 * @offset: Byte offset of the range, page aligned.
 * @size: Byte size of the range, page aligned.
 *
 * The caller must have removed (and flushed) whatever used the pin.
 */
void pvr_gem_range_unpin_locked(struct pvr_gem_object *bo, u64 offset, u64 size)
{
	struct pvr_gem_range *r = bo->range;
	pgoff_t i, first, last;

	dma_resv_assert_held(gem_from_pvr_gem(bo)->resv);
	if (!pvr_gem_range_valid(bo, offset, size))
		return;
	first = offset >> PAGE_SHIFT;
	last = (offset + size) >> PAGE_SHIFT;
	for (i = first; i < last; i++) {
		if (!r->pin[i])
			continue;
		if (!--r->pin[i])
			pvr_gem_range_put_page(bo, i);
	}
	pvr_gem_range_idle_locked(bo, true);
	pvr_gem_account_locked(bo);
}

/**
 * pvr_gem_range_pin_locked() - Page in and pin each page of a range
 * @bo: Range-backed object; reservation held.
 * @offset: Byte offset of the range, page aligned.
 * @size: Byte size of the range, page aligned.
 *
 * Return: 0, or -%ENOMEM (or a shmem error) with nothing pinned.
 */
int pvr_gem_range_pin_locked(struct pvr_gem_object *bo, u64 offset, u64 size)
{
	struct drm_gem_object *obj = gem_from_pvr_gem(bo);
	struct pvr_gem_range *r = bo->range;
	pgoff_t i, first, last;
	int err = 0;

	dma_resv_assert_held(obj->resv);
	if (!pvr_gem_range_valid(bo, offset, size))
		return -EINVAL;
	first = offset >> PAGE_SHIFT;
	last = (offset + size) >> PAGE_SHIFT;
	for (i = first; i < last; i++) {
		if (!r->pin[i]) {
			err = pvr_gem_range_get_page(bo, i);
			if (err)
				break;
		}
		r->pin[i]++;
	}
	if (err) {
		atomic64_inc(&to_pvr_device(obj->dev)->gem_reclaim.range_pin_fail);
		if (i > first)
			pvr_gem_range_unpin_locked(bo, offset, (u64)(i - first) << PAGE_SHIFT);
		else
			pvr_gem_range_idle_locked(bo, true);
		return err;
	}
	pvr_gem_clear_evicted_locked(bo);
	pvr_gem_account_locked(bo);
	pvr_gem_lru_update_locked(bo);
	return 0;
}

/* CPU fault: pin page @i until the CPU mappings are zapped (eviction or free). */
static int pvr_gem_range_cpu_pin_locked(struct pvr_gem_object *bo, pgoff_t i)
{
	struct pvr_device *pvr_dev = to_pvr_device(gem_from_pvr_gem(bo)->dev);
	struct pvr_gem_range *r = bo->range;
	int err;

	if (i >= r->npages)
		return -EINVAL;
	if (test_bit(i, r->cpu))
		return 0;
	if (!r->pin[i]) {
		err = pvr_gem_range_get_page(bo, i);
		if (err) {
			atomic64_inc(&pvr_dev->gem_reclaim.range_pin_fail);
			pvr_gem_range_idle_locked(bo, true);
			return err;
		}
	}
	r->pin[i]++;
	__set_bit(i, r->cpu);
	atomic64_add(PAGE_SIZE, &pvr_dev->gem_reclaim.range_cpu_pinned_bytes);
	pvr_gem_clear_evicted_locked(bo);
	pvr_gem_account_locked(bo);
	pvr_gem_lru_update_locked(bo);
	return 0;
}

/* Drop every CPU-fault pin. The CPU PTEs must be gone (drm_vma_node_unmap() or no VMA). */
static void pvr_gem_range_drop_cpu_locked(struct pvr_gem_object *bo, bool rescue)
{
	struct pvr_device *pvr_dev = to_pvr_device(gem_from_pvr_gem(bo)->dev);
	struct pvr_gem_range *r = bo->range;
	unsigned long i;

	for_each_set_bit(i, r->cpu, r->npages) {
		__clear_bit(i, r->cpu);
		atomic64_sub(PAGE_SIZE, &pvr_dev->gem_reclaim.range_cpu_pinned_bytes);
		if (r->pin[i] && !--r->pin[i])
			pvr_gem_range_put_page(bo, i);
	}
	pvr_gem_range_idle_locked(bo, rescue);
	pvr_gem_account_locked(bo);
}

/**
 * pvr_gem_range_sgt() - DMA-only sg table of a fully pinned range, for the MMU
 * @bo: Range-backed object; reservation held; every page of the range pinned.
 * @offset: Byte offset of the range, page aligned.
 * @size: Byte size of the range, page aligned.
 *
 * Map it with an sgt offset of 0 and free it with pvr_gem_range_sgt_free()
 * once the MMU op context is destroyed.
 */
struct sg_table *pvr_gem_range_sgt(struct pvr_gem_object *bo, u64 offset, u64 size)
{
	struct pvr_gem_range *r = bo->range;
	struct scatterlist *sg = NULL;
	unsigned int runs = 0;
	struct sg_table *sgt;
	pgoff_t i, first, last;
	int err;

	if (!pvr_gem_range_valid(bo, offset, size))
		return ERR_PTR(-EINVAL);
	first = offset >> PAGE_SHIFT;
	last = (offset + size) >> PAGE_SHIFT;
	for (i = first; i < last; i++) {
		if (!r->pages[i])
			return ERR_PTR(-EINVAL);
		if (i == first || r->dma[i] != r->dma[i - 1] + PAGE_SIZE)
			runs++;
	}
	sgt = kzalloc_obj(*sgt);
	if (!sgt)
		return ERR_PTR(-ENOMEM);
	err = sg_alloc_table(sgt, runs, GFP_KERNEL);
	if (err) {
		kfree(sgt);
		return ERR_PTR(err);
	}
	for (i = first; i < last; i++) {
		if (sg && r->dma[i] == r->dma[i - 1] + PAGE_SIZE) {
			sg_dma_len(sg) += PAGE_SIZE;
			continue;
		}
		sg = sg ? sg_next(sg) : sgt->sgl;
		sg_dma_address(sg) = r->dma[i];
		sg_dma_len(sg) = PAGE_SIZE;
	}
	return sgt;
}

void pvr_gem_range_sgt_free(struct sg_table *sgt)
{
	if (IS_ERR_OR_NULL(sgt))
		return;
	sg_free_table(sgt);
	kfree(sgt);
}
