// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright (c) 2023 Imagination Technologies Ltd. */

#include "pvr_apple.h"
#include "pvr_vm.h"

#include "pvr_device.h"
#include "pvr_drv.h"
#include "pvr_gem.h"
#include "pvr_mmu.h"
#include "pvr_rogue_fwif.h"
#include "pvr_rogue_heap_config.h"

#include <drm/drm_exec.h>
#include <drm/drm_gem.h>
#include <drm/drm_gpuvm.h>
#include <drm/drm_print.h>

#include <linux/bug.h>
#include <linux/container_of.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/gfp_types.h>
#include <linux/jiffies.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/lockdep.h>
#include <linux/mutex.h>
#include <linux/overflow.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/stddef.h>

/* LRU order is reclaim policy only; refresh at most this often per VM. */
#define PVR_VM_LRU_REFRESH_JIFFIES msecs_to_jiffies(250)
/* Longest quiet time a VM can earn; an eviction that lasts under half of it was a loss. */
#define PVR_VM_QUIET_MAX_MS 32000

/**
 * DOC: Memory context
 *
 * This is the "top level" datatype in the VM code. It's exposed in the public
 * API as an opaque handle.
 */

/**
 * struct pvr_vm_context - Context type used to represent a single VM.
 */
struct pvr_vm_context {
	/**
	 * @pvr_dev: The PowerVR device to which this context is bound.
	 * This binding is immutable for the life of the context.
	 */
	struct pvr_device *pvr_dev;

	/** @mmu_ctx: The context for binding to physical memory. */
	struct pvr_mmu_context *mmu_ctx;

	/** @gpuvm_mgr: GPUVM object associated with this context. */
	struct drm_gpuvm gpuvm_mgr;

	/** @lock: Global lock on this VM. */
	struct mutex lock;

	/* Latest published job retirement, updated under lock when checking idle. */
	ktime_t last_retired;

	/* Latest eviction, and the quiet time the VM has earned before the next. */
	ktime_t evicted_at;
	unsigned int quiet_ms;

	/* jiffies after which a submit refreshes LRU recency of all VM BOs. */
	unsigned long lru_next;
	/* Latched by pvr_vm_submit_lock(): what this submit prepares and validates. */
	bool submit_lru_refresh;
	bool submit_restore;

	/**
	 * @pins: Ranges that map and unmap requests must leave alone, as
	 * &struct pvr_vm_pin. Protected by @lock.
	 */
	struct list_head pins;

	/** @is_userspace_context: Mappings must lie within the userspace heaps. */
	bool is_userspace_context;

	/**
	 * @fw_mem_ctx_obj: Firmware object representing firmware memory
	 * context.
	 */
	struct pvr_fw_object *fw_mem_ctx_obj;

	/** @ref_count: Reference count of object. */
	struct kref ref_count;

	/**
	 * @dummy_gem: GEM object to enable VM reservation. All private BOs
	 * should use the @dummy_gem.resv and not their own _resv field.
	 */
	struct drm_gem_object dummy_gem;
};

static inline
struct pvr_vm_context *to_pvr_vm_context(struct drm_gpuvm *gpuvm)
{
	return container_of(gpuvm, struct pvr_vm_context, gpuvm_mgr);
}

struct pvr_vm_context *pvr_vm_context_get(struct pvr_vm_context *vm_ctx)
{
	if (vm_ctx)
		kref_get(&vm_ctx->ref_count);

	return vm_ctx;
}

/**
 * pvr_vm_get_page_table_root_addr() - Get the DMA address of the root of the
 *                                     page table structure behind a VM context.
 * @vm_ctx: Target VM context.
 */
dma_addr_t pvr_vm_get_page_table_root_addr(struct pvr_vm_context *vm_ctx)
{
	return pvr_mmu_get_root_table_dma_addr(vm_ctx->mmu_ctx);
}

/**
 * pvr_vm_get_dma_resv() - Expose the dma_resv owned by the VM context.
 * @vm_ctx: Target VM context.
 *
 * This is used to allow private BOs to share a dma_resv for faster fence
 * updates.
 *
 * Returns: The dma_resv pointer.
 */
struct dma_resv *pvr_vm_get_dma_resv(struct pvr_vm_context *vm_ctx)
{
	return vm_ctx->dummy_gem.resv;
}

/**
 * DOC: Memory mappings
 */

/**
 * struct pvr_vm_gpuva - Wrapper type representing a single VM mapping.
 */
struct pvr_vm_gpuva {
	/** @base: The wrapped drm_gpuva object. */
	struct drm_gpuva base;

	/** @evicted: PTEs absent, even if another VA of this BO is resident. */
	bool evicted;

	/**
	 * @pinned: Range-backed BO only: this VA holds one pin on each page of
	 * its object range (struct pvr_gem_range). Set while mapped; cleared when
	 * an eviction drops it; @evicted && @pinned after a partial eviction.
	 */
	bool pinned;
};

/**
 * struct pvr_vm_unpin - Range pin of a removed VA, dropped once its PTE clears
 * are flushed (pvr_vm_bind_op_release_unpins()).
 */
struct pvr_vm_unpin {
	struct list_head node;
	struct pvr_gem_object *bo;
	u64 offset;
	/** @size: Zero once released. */
	u64 size;
};

#define to_pvr_vm_gpuva(va) container_of_const(va, struct pvr_vm_gpuva, base)

enum pvr_vm_bind_type {
	PVR_VM_BIND_TYPE_MAP,
	PVR_VM_BIND_TYPE_UNMAP,
};

/**
 * struct pvr_vm_bind_op - Context of a map/unmap operation.
 */
struct pvr_vm_bind_op {
	/** @type: Map or unmap. */
	enum pvr_vm_bind_type type;

	/** @pvr_obj: Object associated with mapping (map only). */
	struct pvr_gem_object *pvr_obj;

	/**
	 * @vm_ctx: VM context where the mapping will be created or destroyed.
	 */
	struct pvr_vm_context *vm_ctx;

	/** @mmu_op_ctx: MMU op context. */
	struct pvr_mmu_op_context *mmu_op_ctx;

	/** @gpuvm_bo: Prealloced wrapped BO for attaching to the gpuvm. */
	struct drm_gpuvm_bo *gpuvm_bo;

	/**
	 * @new_va: Prealloced VA mapping object (init in callback).
	 * Used when creating a mapping.
	 */
	struct pvr_vm_gpuva *new_va;

	/**
	 * @prev_va: Prealloced VA mapping object (init in callback).
	 * Used when a mapping or unmapping operation overlaps an existing
	 * mapping and splits away the beginning into a new mapping.
	 */
	struct pvr_vm_gpuva *prev_va;

	/**
	 * @next_va: Prealloced VA mapping object (init in callback).
	 * Used when a mapping or unmapping operation overlaps an existing
	 * mapping and splits away the end into a new mapping.
	 */
	struct pvr_vm_gpuva *next_va;

	/** @offset: Offset into @pvr_obj to begin mapping from. */
	u64 offset;

	/** @device_addr: Device-virtual address at the start of the mapping. */
	u64 device_addr;

	/** @size: Size of the desired mapping. */
	u64 size;

	/** @unpins: struct pvr_vm_unpin of VAs this op removed (range-backed BOs). */
	struct list_head unpins;

	/** @unpins_need_flush: An unpinned VA was evicted, so destroy may not have flushed. */
	bool unpins_need_flush;
};

/* Called from the unmap/remap callbacks: the PTEs are not flushed yet. */
static void pvr_vm_defer_unpin(struct pvr_vm_bind_op *ctx, struct drm_gem_object *obj,
			       u64 offset, u64 size)
{
	struct pvr_vm_unpin *u = kmalloc_obj(*u, GFP_KERNEL | __GFP_NOWARN);

	if (!u) {
		/* Keeps the pages until the BO is freed: costs RAM, never correctness. */
		atomic64_inc(&to_pvr_device(obj->dev)->gem_reclaim.range_unpin_leak);
		return;
	}
	drm_gem_object_get(obj);
	u->bo = gem_to_pvr_gem(obj);
	u->offset = offset;
	u->size = size;
	list_add_tail(&u->node, &ctx->unpins);
}

/*
 * After pvr_mmu_op_context_destroy(), still under the VM lock and the BO
 * reservations. An unmap op context flushes (and waits) in destroy; a map op
 * context defers its flush, so flush here before any page can be freed.
 */
static void pvr_vm_bind_op_release_unpins(struct pvr_vm_bind_op *bind_op)
{
	struct pvr_device *pvr_dev = bind_op->vm_ctx->pvr_dev;
	struct pvr_vm_unpin *u;

	if (list_empty(&bind_op->unpins))
		return;
	if (bind_op->type == PVR_VM_BIND_TYPE_MAP || bind_op->unpins_need_flush) {
		pvr_mmu_flush_request_all(pvr_dev);
		if (pvr_mmu_flush_exec(pvr_dev, true))
			return; /* counted as leaks in pvr_vm_bind_op_fini() */
	}
	list_for_each_entry(u, &bind_op->unpins, node) {
		struct dma_resv *resv = gem_from_pvr_gem(u->bo)->resv;
		/*
		 * The op's own BO is locked by drm_gpuvm_exec_lock(). A map that
		 * overlapped another BO's VA did not lock that one: take it if free,
		 * else keep the pin (a leak to BO free, counted in fini).
		 */
		bool own = u->bo == bind_op->pvr_obj ||
			   resv == pvr_vm_get_dma_resv(bind_op->vm_ctx);

		if (!own && !dma_resv_trylock(resv))
			continue;
		pvr_gem_range_unpin_locked(u->bo, u->offset, u->size);
		u->size = 0;
		if (!own)
			dma_resv_unlock(resv);
	}
}

/**
 * pvr_vm_bind_op_exec() - Execute a single bind op.
 * @bind_op: Bind op context.
 *
 * Returns:
 *  * 0 on success,
 *  * Any error code returned by drm_gpuva_sm_map(), drm_gpuva_sm_unmap(), or
 *    a callback function.
 */
static int pvr_vm_bind_op_exec(struct pvr_vm_bind_op *bind_op)
{
	switch (bind_op->type) {
	case PVR_VM_BIND_TYPE_MAP: {
		const struct drm_gpuvm_map_req map_req = {
			.map.va.addr = bind_op->device_addr,
			.map.va.range = bind_op->size,
			.map.gem.obj = gem_from_pvr_gem(bind_op->pvr_obj),
			.map.gem.offset = bind_op->offset,
		};

		return drm_gpuvm_sm_map(&bind_op->vm_ctx->gpuvm_mgr,
					bind_op, &map_req);
	}

	case PVR_VM_BIND_TYPE_UNMAP:
		return drm_gpuvm_sm_unmap(&bind_op->vm_ctx->gpuvm_mgr,
					  bind_op, bind_op->device_addr,
					  bind_op->size);
	}

	/*
	 * This shouldn't happen unless something went wrong
	 * in drm_sched.
	 */
	WARN_ON(1);
	return -EINVAL;
}

static void pvr_vm_bind_op_fini(struct pvr_vm_bind_op *bind_op)
{
	struct pvr_vm_unpin *u, *tmp;

	/* After every reservation is dropped: a put here may free the BO. */
	list_for_each_entry_safe(u, tmp, &bind_op->unpins, node) {
		if (u->size)
			atomic64_inc(&to_pvr_device(gem_from_pvr_gem(u->bo)->dev)->gem_reclaim.range_unpin_leak);
		list_del(&u->node);
		pvr_gem_object_put(u->bo);
		kfree(u);
	}

	if (bind_op->gpuvm_bo) {
		struct drm_gem_object *obj = bind_op->gpuvm_bo->obj;

		/* Last put removes vm_bo from the BO's GPUVA list. */
		drm_gem_object_get(obj);
		dma_resv_lock(obj->resv, NULL);
		drm_gpuvm_bo_put(bind_op->gpuvm_bo);
		dma_resv_unlock(obj->resv);
		drm_gem_object_put(obj);
	}

	kfree(bind_op->new_va);
	kfree(bind_op->prev_va);
	kfree(bind_op->next_va);

	if (bind_op->pvr_obj)
		pvr_gem_object_put(bind_op->pvr_obj);

	if (bind_op->mmu_op_ctx)
		pvr_mmu_op_context_destroy(bind_op->mmu_op_ctx);
}

static int
pvr_vm_bind_op_map_init(struct pvr_vm_bind_op *bind_op,
			struct pvr_vm_context *vm_ctx,
			struct pvr_gem_object *pvr_obj, u64 offset,
			u64 device_addr, u64 size, bool reserved)
{
	struct drm_gem_object *obj = gem_from_pvr_gem(pvr_obj);
	const bool is_user = vm_ctx->is_userspace_context;
	const u64 pvr_obj_size = pvr_gem_object_size(pvr_obj);
	u64 offset_plus_size;
	int err;

	INIT_LIST_HEAD(&bind_op->unpins);
	if (check_add_overflow(offset, size, &offset_plus_size))
		return -EINVAL;

	if (is_user && !reserved &&
	    !pvr_find_heap_containing(vm_ctx->pvr_dev, device_addr, size)) {
		return -EINVAL;
	}

	if (!pvr_device_addr_and_size_are_valid(vm_ctx, device_addr, size) ||
	    offset & ~PAGE_MASK || size & ~PAGE_MASK ||
	    offset >= pvr_obj_size || offset_plus_size > pvr_obj_size)
		return -EINVAL;

	bind_op->type = PVR_VM_BIND_TYPE_MAP;

	dma_resv_lock(obj->resv, NULL);
	bind_op->gpuvm_bo = drm_gpuvm_bo_obtain_locked(&vm_ctx->gpuvm_mgr, obj);
	dma_resv_unlock(obj->resv);
	if (IS_ERR(bind_op->gpuvm_bo))
		return PTR_ERR(bind_op->gpuvm_bo);

	bind_op->new_va = kzalloc_obj(*bind_op->new_va);
	bind_op->prev_va = kzalloc_obj(*bind_op->prev_va);
	bind_op->next_va = kzalloc_obj(*bind_op->next_va);
	if (!bind_op->new_va || !bind_op->prev_va || !bind_op->next_va) {
		err = -ENOMEM;
		goto err_bind_op_fini;
	}

	bind_op->pvr_obj = pvr_obj;
	bind_op->vm_ctx = vm_ctx;
	bind_op->device_addr = device_addr;
	bind_op->size = size;
	bind_op->offset = offset;

	return 0;

err_bind_op_fini:
	pvr_vm_bind_op_fini(bind_op);

	return err;
}

static int
pvr_vm_bind_op_unmap_init(struct pvr_vm_bind_op *bind_op,
			  struct pvr_vm_context *vm_ctx,
			  struct pvr_gem_object *pvr_obj,
			  u64 device_addr, u64 size)
{
	int err;

	INIT_LIST_HEAD(&bind_op->unpins);
	if (!pvr_device_addr_and_size_are_valid(vm_ctx, device_addr, size))
		return -EINVAL;

	bind_op->type = PVR_VM_BIND_TYPE_UNMAP;

	bind_op->prev_va = kzalloc_obj(*bind_op->prev_va);
	bind_op->next_va = kzalloc_obj(*bind_op->next_va);
	if (!bind_op->prev_va || !bind_op->next_va) {
		err = -ENOMEM;
		goto err_bind_op_fini;
	}

	bind_op->mmu_op_ctx =
		pvr_mmu_op_context_create(vm_ctx->mmu_ctx, NULL, device_addr, 0, 0);
	err = PTR_ERR_OR_ZERO(bind_op->mmu_op_ctx);
	if (err) {
		bind_op->mmu_op_ctx = NULL;
		goto err_bind_op_fini;
	}

	bind_op->pvr_obj = pvr_obj;
	bind_op->vm_ctx = vm_ctx;
	bind_op->device_addr = device_addr;
	bind_op->size = size;

	return 0;

err_bind_op_fini:
	pvr_vm_bind_op_fini(bind_op);

	return err;
}

static void pvr_vm_gpuva_unlink(struct drm_gpuva *va)
{
	struct drm_gpuvm_bo *vm_bo = va->vm_bo;

	/* prepare_range() only locks objects with a live VA. */
	if (vm_bo->evicted && list_is_singular(&vm_bo->list.gpuva))
		drm_gpuvm_bo_evict(vm_bo, false);
	drm_gpuva_unlink(va);
}

/**
 * pvr_vm_gpuva_map() - Insert a mapping into a memory context.
 * @op: gpuva op containing the remap details.
 * @op_ctx: Operation context.
 *
 * Context: Called by drm_gpuvm_sm_map following a successful mapping while
 * @op_ctx.vm_ctx mutex is held.
 *
 * Return:
 *  * 0 on success, or
 *  * Any error returned by pvr_mmu_map().
 */
static int
pvr_vm_gpuva_map(struct drm_gpuva_op *op, void *op_ctx)
{
	struct pvr_gem_object *pvr_gem = gem_to_pvr_gem(op->map.gem.obj);
	struct pvr_vm_bind_op *ctx = op_ctx;
	int err;

	if ((op->map.gem.offset | op->map.va.range) & ~PVR_DEVICE_PAGE_MASK)
		return -EINVAL;

	err = pvr_mmu_map(ctx->mmu_op_ctx, op->map.va.range, pvr_gem->flags,
			  op->map.va.addr);
	if (err)
		return err;

	/* __pvr_vm_map() pinned the range; the VA owns that pin from here. */
	ctx->new_va->pinned = !!pvr_gem->range;
	drm_gpuva_map(&ctx->vm_ctx->gpuvm_mgr, &ctx->new_va->base, &op->map);
	drm_gpuva_link(&ctx->new_va->base, ctx->gpuvm_bo);
	ctx->new_va = NULL;

	return 0;
}

/**
 * pvr_vm_gpuva_unmap() - Remove a mapping from a memory context.
 * @op: gpuva op containing the unmap details.
 * @op_ctx: Operation context.
 *
 * Context: Called by drm_gpuvm_sm_unmap following a successful unmapping while
 * @op_ctx.vm_ctx mutex is held.
 *
 * Return:
 *  * 0 on success, or
 *  * Any error returned by pvr_mmu_unmap().
 */
static int
pvr_vm_gpuva_unmap(struct drm_gpuva_op *op, void *op_ctx)
{
	struct pvr_vm_bind_op *ctx = op_ctx;

	int err = 0;

	if (!to_pvr_vm_gpuva(op->unmap.va)->evicted)
		err = pvr_mmu_unmap(ctx->mmu_op_ctx, op->unmap.va->va.addr,
				    op->unmap.va->va.range);

	if (err)
		return err;

	if (to_pvr_vm_gpuva(op->unmap.va)->pinned) {
		/* Evicted and still pinned: a failed eviction flush left stale TLB entries. */
		if (to_pvr_vm_gpuva(op->unmap.va)->evicted)
			ctx->unpins_need_flush = true;
		pvr_vm_defer_unpin(ctx, op->unmap.va->gem.obj, op->unmap.va->gem.offset,
				   op->unmap.va->va.range);
	}
	drm_gpuva_unmap(&op->unmap);
	pvr_vm_gpuva_unlink(op->unmap.va);
	kfree(to_pvr_vm_gpuva(op->unmap.va));

	return 0;
}

/**
 * pvr_vm_gpuva_remap() - Remap a mapping within a memory context.
 * @op: gpuva op containing the remap details.
 * @op_ctx: Operation context.
 *
 * Context: Called by either drm_gpuvm_sm_map or drm_gpuvm_sm_unmap when a
 * mapping or unmapping operation causes a region to be split. The
 * @op_ctx.vm_ctx mutex is held.
 *
 * Return:
 *  * 0 on success, or
 *  * Any error returned by pvr_vm_gpuva_unmap() or pvr_vm_gpuva_unmap().
 */
static int
pvr_vm_gpuva_remap(struct drm_gpuva_op *op, void *op_ctx)
{
	struct pvr_vm_bind_op *ctx = op_ctx;
	struct pvr_vm_gpuva *old_va;
	u64 va_start = 0, va_range = 0;
	int err;

	drm_gpuva_op_remap_to_unmap_range(&op->remap, &va_start, &va_range);
	if (!to_pvr_vm_gpuva(op->remap.unmap->va)->evicted) {
		err = pvr_mmu_unmap(ctx->mmu_op_ctx, va_start, va_range);
		if (err)
			return err;
	}
	/*
	 * The parts kept take the old mapping's state. Only those parts have their
	 * preallocated gpuva: one unmap that cuts the end of one mapping and the
	 * start of the next remaps twice, and the first remap took prev_va.
	 */
	old_va = to_pvr_vm_gpuva(op->remap.unmap->va);
	if (op->remap.prev) {
		ctx->prev_va->evicted = old_va->evicted;
		ctx->prev_va->pinned = old_va->pinned;
	}
	if (op->remap.next) {
		ctx->next_va->evicted = old_va->evicted;
		ctx->next_va->pinned = old_va->pinned;
	}
	/* prev and next keep their part of the pin; only the removed middle is dropped. */
	if (old_va->pinned) {
		struct drm_gpuva *old = op->remap.unmap->va;

		if (old_va->evicted)
			ctx->unpins_need_flush = true;
		pvr_vm_defer_unpin(ctx, old->gem.obj,
				   old->gem.offset + (va_start - old->va.addr), va_range);
	}

	/* No actual remap required: the page table tree depth is fixed to 3,
	 * and we use 4k page table entries only for now.
	 */
	drm_gpuva_remap(&ctx->prev_va->base, &ctx->next_va->base, &op->remap);

	/*
	 * The kept parts belong to the split mapping's BO, which is not the op's
	 * own BO when a map overlaps another BO's mapping (an imported dma-buf
	 * mapped over, say): link them to that mapping's vm_bo.
	 */
	if (op->remap.prev) {
		pvr_gem_object_get(gem_to_pvr_gem(ctx->prev_va->base.gem.obj));
		drm_gpuva_link(&ctx->prev_va->base, op->remap.unmap->va->vm_bo);
		ctx->prev_va = NULL;
	}

	if (op->remap.next) {
		pvr_gem_object_get(gem_to_pvr_gem(ctx->next_va->base.gem.obj));
		drm_gpuva_link(&ctx->next_va->base, op->remap.unmap->va->vm_bo);
		ctx->next_va = NULL;
	}

	pvr_vm_gpuva_unlink(op->remap.unmap->va);
	kfree(to_pvr_vm_gpuva(op->remap.unmap->va));

	return 0;
}

/*
 * Public API
 *
 * For an overview of these functions, see *DOC: Public API* in "pvr_vm.h".
 */

/**
 * pvr_device_addr_is_valid() - Tests whether a device-virtual address
 *                              is valid.
 * @device_addr: Virtual device address to test.
 *
 * Return:
 *  * %true if @device_addr is within the valid range for a device page
 *    table and is aligned to the device page size, or
 *  * %false otherwise.
 */
bool
pvr_device_addr_is_valid(u64 device_addr)
{
	return (device_addr & ~PVR_PAGE_TABLE_ADDR_MASK) == 0 &&
	       (device_addr & ~PVR_DEVICE_PAGE_MASK) == 0;
}

/**
 * pvr_device_addr_and_size_are_valid() - Tests whether a device-virtual
 * address and associated size are both valid.
 * @vm_ctx: Target VM context.
 * @device_addr: Virtual device address to test.
 * @size: Size of the range based at @device_addr to test.
 *
 * Calling pvr_device_addr_is_valid() twice (once on @size, and again on
 * @device_addr + @size) to verify a device-virtual address range initially
 * seems intuitive, but it produces a false-negative when the address range
 * is right at the end of device-virtual address space.
 *
 * This function catches that corner case, as well as checking that
 * @size is non-zero.
 *
 * Return:
 *  * %true if @device_addr is device page aligned; @size is device page
 *    aligned; the range specified by @device_addr and @size is within the
 *    bounds of the device-virtual address space, and @size is non-zero, or
 *  * %false otherwise.
 */
bool
pvr_device_addr_and_size_are_valid(struct pvr_vm_context *vm_ctx,
				   u64 device_addr, u64 size)
{
	return pvr_device_addr_is_valid(device_addr) &&
	       drm_gpuvm_range_valid(&vm_ctx->gpuvm_mgr, device_addr, size) &&
	       size != 0 && (size & ~PVR_DEVICE_PAGE_MASK) == 0 &&
	       (device_addr + size <= PVR_PAGE_TABLE_ADDR_SPACE_SIZE);
}

static void pvr_gpuvm_free(struct drm_gpuvm *gpuvm)
{
	kfree(to_pvr_vm_context(gpuvm));
}

static int pvr_vm_bo_validate(struct drm_gpuvm_bo *vm_bo, struct drm_exec *exec);

static const struct drm_gpuvm_ops pvr_vm_gpuva_ops = {
	.vm_bo_validate = pvr_vm_bo_validate,
	.vm_free = pvr_gpuvm_free,
	.sm_step_map = pvr_vm_gpuva_map,
	.sm_step_remap = pvr_vm_gpuva_remap,
	.sm_step_unmap = pvr_vm_gpuva_unmap,
};

static void
fw_mem_context_init(void *cpu_ptr, void *priv)
{
	struct rogue_fwif_fwmemcontext *fw_mem_ctx = cpu_ptr;
	struct pvr_vm_context *vm_ctx = priv;

	fw_mem_ctx->pc_dev_paddr = pvr_vm_get_page_table_root_addr(vm_ctx);
	fw_mem_ctx->page_cat_base_reg_set = ROGUE_FW_BIF_INVALID_PCSET;
}

/**
 * pvr_vm_create_context() - Create a new VM context.
 * @pvr_dev: Target PowerVR device.
 * @is_userspace_context: %true if this context is for userspace. This will
 *                        create a firmware memory context for the VM context
 *                        and disable warnings when tearing down mappings.
 *
 * Return:
 *  * A handle to the newly-minted VM context on success,
 *  * -%EINVAL if the feature "virtual address space bits" on @pvr_dev is
 *    missing or has an unsupported value,
 *  * -%ENOMEM if allocation of the structure behind the opaque handle fails,
 *    or
 *  * Any error encountered while setting up internal structures.
 */
struct pvr_vm_context *
pvr_vm_create_context(struct pvr_device *pvr_dev, bool is_userspace_context)
{
	struct drm_device *drm_dev = from_pvr_device(pvr_dev);

	struct pvr_vm_context *vm_ctx;
	u16 device_addr_bits;

	int err;

	err = PVR_FEATURE_VALUE(pvr_dev, virtual_address_space_bits,
				&device_addr_bits);
	if (err) {
		drm_err(drm_dev,
			"Failed to get device virtual address space bits\n");
		return ERR_PTR(err);
	}

	if (device_addr_bits != PVR_PAGE_TABLE_ADDR_BITS) {
		drm_err(drm_dev,
			"Device has unsupported virtual address space size\n");
		return ERR_PTR(-EINVAL);
	}

	vm_ctx = kzalloc_obj(*vm_ctx);
	if (!vm_ctx)
		return ERR_PTR(-ENOMEM);

	vm_ctx->pvr_dev = pvr_dev;
	vm_ctx->is_userspace_context = is_userspace_context;

	vm_ctx->mmu_ctx = pvr_mmu_context_create(pvr_dev);
	err = PTR_ERR_OR_ZERO(vm_ctx->mmu_ctx);
	if (err)
		goto err_free;

	/* Apple's firmware has no IMG memory-context object (see pvr_apple.c). */
	if (is_userspace_context && !pvr_device_is_apple(pvr_dev)) {
		err = pvr_fw_object_create(pvr_dev, sizeof(struct rogue_fwif_fwmemcontext),
					   PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
					   fw_mem_context_init, vm_ctx, &vm_ctx->fw_mem_ctx_obj);

		if (err)
			goto err_page_table_destroy;
	}

	drm_gem_private_object_init(&pvr_dev->base, &vm_ctx->dummy_gem, 0);
	drm_gpuvm_init(&vm_ctx->gpuvm_mgr,
		       is_userspace_context ? "PowerVR-user-VM" : "PowerVR-FW-VM",
		       0, &pvr_dev->base, &vm_ctx->dummy_gem,
		       0, 1ULL << device_addr_bits, 0, 0, &pvr_vm_gpuva_ops);

	mutex_init(&vm_ctx->lock);
	vm_ctx->last_retired = ktime_get();
	vm_ctx->lru_next = jiffies;
	INIT_LIST_HEAD(&vm_ctx->pins);
	kref_init(&vm_ctx->ref_count);
	atomic_inc(&pvr_dev->live.vm_ctxs);	/* until pvr_vm_context_release() */

	if (is_userspace_context && pvr_device_is_apple(pvr_dev)) {
		err = pvr_apple_vm_init(pvr_dev, vm_ctx);
		if (err) {
			pvr_vm_context_put(vm_ctx);
			return ERR_PTR(err);
		}
	}

	return vm_ctx;

err_page_table_destroy:
	pvr_mmu_context_destroy(vm_ctx->mmu_ctx);

err_free:
	kfree(vm_ctx);

	return ERR_PTR(err);
}

/**
 * pvr_vm_context_release() - Teardown a VM context.
 * @ref_count: Pointer to reference counter of the VM context.
 *
 * This function also ensures that no mappings are left dangling by calling
 * pvr_vm_unmap_all.
 */
static void
pvr_vm_context_release(struct kref *ref_count)
{
	struct pvr_vm_context *vm_ctx =
		container_of(ref_count, struct pvr_vm_context, ref_count);

	atomic_dec(&vm_ctx->pvr_dev->live.vm_ctxs);
	/* Apple: GPU context 0 must not keep running on these page tables. */
	if (pvr_device_is_apple(vm_ctx->pvr_dev))
		pvr_apple_vm_fini(vm_ctx->pvr_dev, vm_ctx);

	if (vm_ctx->fw_mem_ctx_obj)
		pvr_fw_object_destroy(vm_ctx->fw_mem_ctx_obj);

	pvr_vm_unmap_all(vm_ctx);
	WARN_ON(!list_empty(&vm_ctx->pins));

	pvr_mmu_context_destroy(vm_ctx->mmu_ctx);
	drm_gem_private_object_fini(&vm_ctx->dummy_gem);
	mutex_destroy(&vm_ctx->lock);

	drm_gpuvm_put(&vm_ctx->gpuvm_mgr);
}

/**
 * pvr_vm_context_lookup() - Look up VM context from handle
 * @pvr_file: Pointer to pvr_file structure.
 * @handle: Object handle.
 *
 * Takes reference on VM context object. Call pvr_vm_context_put() to release.
 *
 * Returns:
 *  * The requested object on success, or
 *  * %NULL on failure (object does not exist in list, or is not a VM context)
 */
struct pvr_vm_context *
pvr_vm_context_lookup(struct pvr_file *pvr_file, u32 handle)
{
	struct pvr_vm_context *vm_ctx;

	xa_lock(&pvr_file->vm_ctx_handles);
	vm_ctx = xa_load(&pvr_file->vm_ctx_handles, handle);
	pvr_vm_context_get(vm_ctx);
	xa_unlock(&pvr_file->vm_ctx_handles);

	return vm_ctx;
}

/**
 * pvr_vm_context_put() - Release a reference on a VM context
 * @vm_ctx: Target VM context.
 *
 * Returns:
 *  * %true if the VM context was destroyed, or
 *  * %false if there are any references still remaining.
 */
bool
pvr_vm_context_put(struct pvr_vm_context *vm_ctx)
{
	if (vm_ctx)
		return kref_put(&vm_ctx->ref_count, pvr_vm_context_release);

	return true;
}

/**
 * pvr_destroy_vm_contexts_for_file: Destroy any VM contexts associated with the
 * given file.
 * @pvr_file: Pointer to pvr_file structure.
 *
 * Removes all vm_contexts associated with @pvr_file from the device VM context
 * list and drops initial references. vm_contexts will then be destroyed once
 * all outstanding references are dropped.
 */
void pvr_destroy_vm_contexts_for_file(struct pvr_file *pvr_file)
{
	struct pvr_vm_context *vm_ctx;
	unsigned long handle;

	xa_for_each(&pvr_file->vm_ctx_handles, handle, vm_ctx) {
		/* vm_ctx is not used here because that would create a race with xa_erase */
		pvr_vm_context_put(xa_erase(&pvr_file->vm_ctx_handles, handle));
	}
}

/**
 * pvr_vm_range_is_pinned_locked() - Check whether a range overlaps a pin
 * @vm_ctx: Target VM context.
 * @device_addr: Start of the range.
 * @size: Size of the range in bytes.
 *
 * The vm_ctx->lock must be held when calling this function.
 *
 * Return: %true if any part of the range is pinned.
 */
static bool
pvr_vm_range_is_pinned_locked(struct pvr_vm_context *vm_ctx, u64 device_addr,
			      u64 size)
{
	struct pvr_vm_pin *pin;

	lockdep_assert_held(&vm_ctx->lock);

	list_for_each_entry(pin, &vm_ctx->pins, node) {
		if (device_addr < pin->start + pin->size &&
		    pin->start < device_addr + size)
			return true;
	}

	return false;
}

static int
pvr_vm_lock_extra(struct drm_gpuvm_exec *vm_exec)
{
	struct pvr_vm_bind_op *bind_op = vm_exec->extra.priv;
	struct pvr_gem_object *pvr_obj = bind_op->pvr_obj;

	/* Acquire lock on the GEM object being mapped/unmapped. */
	return drm_exec_lock_obj(&vm_exec->exec, gem_from_pvr_gem(pvr_obj));
}

/**
 * pvr_vm_map() - Map a section of physical memory into a section of
 * device-virtual memory.
 * @vm_ctx: Target VM context.
 * @pvr_obj: Target PowerVR memory object.
 * @pvr_obj_offset: Offset into @pvr_obj to map from.
 * @device_addr: Virtual device address at the start of the requested mapping.
 * @size: Size of the requested mapping.
 *
 * No handle is returned to represent the mapping. Instead, callers should
 * remember @device_addr and use that as a handle.
 *
 * Return:
 *  * 0 on success,
 *  * -%EINVAL if @device_addr is not a valid page-aligned device-virtual
 *    address; the region specified by @pvr_obj_offset and @size does not fall
 *    entirely within @pvr_obj, or any part of the specified region of @pvr_obj
 *    is not device-virtual page-aligned,
 *  * -%EBUSY if the requested mapping overlaps a pinned range,
 *  * Any error encountered while performing internal operations required to
 *    destroy the mapping (returned from pvr_vm_gpuva_map or
 *    pvr_vm_gpuva_remap).
 */
static int
__pvr_vm_map(struct pvr_vm_context *vm_ctx, struct pvr_gem_object *pvr_obj,
	     u64 pvr_obj_offset, u64 device_addr, u64 size, bool reserved)
{
	struct pvr_vm_bind_op bind_op = {0};
	struct drm_gpuvm_exec vm_exec = {
		.vm = &vm_ctx->gpuvm_mgr,
		.flags = DRM_EXEC_INTERRUPTIBLE_WAIT |
			 DRM_EXEC_IGNORE_DUPLICATES,
		.extra = {
			.fn = pvr_vm_lock_extra,
			.priv = &bind_op,
		},
	};
	struct sg_table *sgt, *range_sgt = NULL;
	bool range_pinned = false;
	u64 sgt_offset;

	int err = pvr_vm_bind_op_map_init(&bind_op, vm_ctx, pvr_obj,
					  pvr_obj_offset, device_addr,
					  size, reserved);

	if (err)
		return err;

	pvr_gem_object_get(pvr_obj);

	/*
	 * Killable: a process blocked here behind a stuck lock holder can still be
	 * killed, which closes its files and frees its memory, instead of staying in
	 * D state with its GPU memory pinned until a reboot.
	 */
	err = mutex_lock_killable(&vm_ctx->lock);
	if (err) {
		pvr_vm_bind_op_fini(&bind_op);
		return err;
	}

	if (pvr_vm_range_is_pinned_locked(vm_ctx, device_addr, size)) {
		err = -EBUSY;
		goto err_cleanup;
	}

	err = drm_gpuvm_exec_lock(&vm_exec);
	if (err)
		goto err_cleanup;

	if (pvr_obj->range) {
		/*
		 * K-R1: page in and pin only [offset, offset + size). The new VA owns
		 * the pin once pvr_vm_gpuva_map() links it. A temporary sg table
		 * covers exactly the range, so it is mapped from sgt offset 0.
		 */
		err = pvr_gem_range_pin_locked(pvr_obj, pvr_obj_offset, size);
		if (!err) {
			range_pinned = true;
			range_sgt = pvr_gem_range_sgt(pvr_obj, pvr_obj_offset, size);
			err = PTR_ERR_OR_ZERO(range_sgt);
			if (err)
				range_sgt = NULL;
		}
		sgt = range_sgt;
		sgt_offset = 0;
	} else {
		sgt = pvr_gem_get_pages_sgt_locked(pvr_obj);
		err = PTR_ERR_OR_ZERO(sgt);
		sgt_offset = pvr_obj_offset;
	}
	if (!err) {
		bind_op.mmu_op_ctx = pvr_mmu_op_context_create(vm_ctx->mmu_ctx, sgt,
							   device_addr, sgt_offset, size);
		err = PTR_ERR_OR_ZERO(bind_op.mmu_op_ctx);
		if (err)
			bind_op.mmu_op_ctx = NULL;
	}
	if (!err)
		err = pvr_vm_bind_op_exec(&bind_op);

	/* Publish table edits while both VM and BO reservations still exclude reclaim. */
	if (bind_op.mmu_op_ctx) {
		pvr_mmu_op_context_destroy(bind_op.mmu_op_ctx);
		bind_op.mmu_op_ctx = NULL;
	}
	pvr_gem_range_sgt_free(range_sgt);
	/* Pins of VAs this map replaced (overlap): flushed first. */
	pvr_vm_bind_op_release_unpins(&bind_op);
	if (range_pinned && bind_op.new_va) {
		/* No VA took the pin. A failed pvr_mmu_map() may have written then cleared PTEs. */
		pvr_mmu_flush_request_all(vm_ctx->pvr_dev);
		if (!pvr_mmu_flush_exec(vm_ctx->pvr_dev, true))
			pvr_gem_range_unpin_locked(pvr_obj, pvr_obj_offset, size);
		else
			atomic64_inc(&vm_ctx->pvr_dev->gem_reclaim.range_unpin_leak);
	}
	drm_gpuvm_exec_unlock(&vm_exec);

err_cleanup:
	mutex_unlock(&vm_ctx->lock);
	pvr_vm_bind_op_fini(&bind_op);

	return err;
}

int
pvr_vm_map(struct pvr_vm_context *vm_ctx, struct pvr_gem_object *pvr_obj,
	   u64 pvr_obj_offset, u64 device_addr, u64 size)
{
	return __pvr_vm_map(vm_ctx, pvr_obj, pvr_obj_offset, device_addr, size, false);
}

/**
 * pvr_vm_map_reserved() - Map a driver-owned object outside the userspace heaps
 * @vm_ctx: Target VM context.
 * @pvr_obj: Target PowerVR memory object.
 * @device_addr: Virtual device address at the start of the mapping.
 * @size: Size of the mapping.
 *
 * Like pvr_vm_map() at object offset 0, without requiring a userspace
 * context's mapping to lie within a heap. For addresses the firmware or the
 * driver's own GPU programs use in every VM.
 */
int
pvr_vm_map_reserved(struct pvr_vm_context *vm_ctx, struct pvr_gem_object *pvr_obj,
		    u64 device_addr, u64 size)
{
	return __pvr_vm_map(vm_ctx, pvr_obj, 0, device_addr, size, true);
}

/**
 * pvr_vm_unmap_obj_locked() - Unmap an already mapped section of device-virtual
 * memory.
 * @vm_ctx: Target VM context.
 * @pvr_obj: Target PowerVR memory object.
 * @device_addr: Virtual device address at the start of the target mapping.
 * @size: Size of the target mapping.
 *
 * Return:
 *  * 0 on success,
 *  * -%EINVAL if @device_addr is not a valid page-aligned device-virtual
 *    address,
 *  * Any error encountered while performing internal operations required to
 *    destroy the mapping (returned from pvr_vm_gpuva_unmap or
 *    pvr_vm_gpuva_remap).
 *
 * The vm_ctx->lock must be held when calling this function.
 */
static int
pvr_vm_unmap_obj_locked(struct pvr_vm_context *vm_ctx,
			struct pvr_gem_object *pvr_obj,
			u64 device_addr, u64 size)
{
	struct pvr_vm_bind_op bind_op = {0};
	struct drm_gpuvm_exec vm_exec = {
		.vm = &vm_ctx->gpuvm_mgr,
		/*
		 * Not interruptible: teardown must succeed, and a killed
		 * task still has its signal pending when it gets here.
		 */
		.flags = DRM_EXEC_IGNORE_DUPLICATES,
		.extra = {
			.fn = pvr_vm_lock_extra,
			.priv = &bind_op,
		},
	};

	int err = pvr_vm_bind_op_unmap_init(&bind_op, vm_ctx, pvr_obj,
					    device_addr, size);
	if (err)
		return err;

	pvr_gem_object_get(pvr_obj);

	err = drm_gpuvm_exec_lock(&vm_exec);
	if (err)
		goto err_cleanup;

	err = pvr_vm_bind_op_exec(&bind_op);

	/* Publish table edits while both VM and BO reservations still exclude reclaim. */
	if (bind_op.mmu_op_ctx) {
		pvr_mmu_op_context_destroy(bind_op.mmu_op_ctx);
		bind_op.mmu_op_ctx = NULL;
	}
	/* The unmap op context's destroy flushed and waited: free the removed VAs' pages. */
	pvr_vm_bind_op_release_unpins(&bind_op);
	drm_gpuvm_exec_unlock(&vm_exec);

err_cleanup:
	pvr_vm_bind_op_fini(&bind_op);

	return err;
}

/**
 * pvr_vm_unmap_obj() - Unmap an already mapped section of device-virtual
 * memory.
 * @vm_ctx: Target VM context.
 * @pvr_obj: Target PowerVR memory object.
 * @device_addr: Virtual device address at the start of the target mapping.
 * @size: Size of the target mapping.
 *
 * Return:
 *  * 0 on success,
 *  * Any error encountered by pvr_vm_unmap_obj_locked.
 */
int
pvr_vm_unmap_obj(struct pvr_vm_context *vm_ctx, struct pvr_gem_object *pvr_obj,
		 u64 device_addr, u64 size)
{
	int err;

	mutex_lock(&vm_ctx->lock);
	err = pvr_vm_unmap_obj_locked(vm_ctx, pvr_obj, device_addr, size);
	mutex_unlock(&vm_ctx->lock);

	return err;
}

/**
 * pvr_vm_map_io() - Map device registers into the kernel VM context
 * @vm_ctx: The kernel VM context.
 * @io_addr: Bus address of the registers.
 * @device_addr: Virtual device address at the start of the mapping.
 * @size: Size of the mapping.
 *
 * For a firmware that reaches registers outside the GPU through its own page
 * tables. The pages are mapped for the firmware only and bypass the device
 * cache. No memory object stands behind the mapping, so it is not tracked:
 * the caller keeps the range free of other mappings and removes it with
 * pvr_vm_unmap_io() before the context goes.
 *
 * Return:
 *  * 0 on success,
 *  * -%EINVAL for a userspace context or an address or size that is not
 *    device page-aligned, or
 *  * Any error encountered while building the page tables.
 */
int
pvr_vm_map_io(struct pvr_vm_context *vm_ctx, phys_addr_t io_addr, u64 device_addr, u64 size)
{
	struct pvr_mmu_op_context *op_ctx;
	struct sg_table sgt;
	int err;

	if (vm_ctx->is_userspace_context || !size ||
	    ((io_addr | device_addr | size) & ~PVR_DEVICE_PAGE_MASK))
		return -EINVAL;

	err = sg_alloc_table(&sgt, 1, GFP_KERNEL);
	if (err)
		return err;

	sg_dma_address(sgt.sgl) = io_addr;
	sg_dma_len(sgt.sgl) = size;

	op_ctx = pvr_mmu_op_context_create(vm_ctx->mmu_ctx, &sgt, device_addr, 0, size);
	if (IS_ERR(op_ctx)) {
		err = PTR_ERR(op_ctx);
		goto err_free_table;
	}

	mutex_lock(&vm_ctx->lock);
	err = pvr_mmu_map(op_ctx, size,
			  DRM_PVR_BO_BYPASS_DEVICE_CACHE | DRM_PVR_BO_PM_FW_PROTECT,
			  device_addr);
	mutex_unlock(&vm_ctx->lock);

	pvr_mmu_op_context_destroy(op_ctx);

err_free_table:
	sg_free_table(&sgt);

	return err;
}

/**
 * pvr_vm_unmap_io() - Remove a mapping made with pvr_vm_map_io()
 * @vm_ctx: The kernel VM context.
 * @device_addr: Virtual device address at the start of the mapping.
 * @size: Size of the mapping.
 */
void
pvr_vm_unmap_io(struct pvr_vm_context *vm_ctx, u64 device_addr, u64 size)
{
	struct pvr_mmu_op_context *op_ctx;

	op_ctx = pvr_mmu_op_context_create(vm_ctx->mmu_ctx, NULL, device_addr, 0, 0);
	if (WARN_ON(IS_ERR(op_ctx)))
		return;

	mutex_lock(&vm_ctx->lock);
	WARN_ON(pvr_mmu_unmap(op_ctx, device_addr, size));
	mutex_unlock(&vm_ctx->lock);

	pvr_mmu_op_context_destroy(op_ctx);
}

/**
 * pvr_vm_unmap() - Unmap an already mapped section of device-virtual memory.
 * @vm_ctx: Target VM context.
 * @device_addr: Virtual device address at the start of the target mapping.
 * @size: Size of the target mapping.
 *
 * Return:
 *  * 0 on success,
 *  * -%EBUSY if the mapping overlaps a pinned range,
 *  * Any error encountered by drm_gpuva_find,
 *  * Any error encountered by pvr_vm_unmap_obj_locked.
 */
int
pvr_vm_unmap(struct pvr_vm_context *vm_ctx, u64 device_addr, u64 size)
{
	struct pvr_gem_object *pvr_obj;
	struct drm_gpuva *va;
	int err;

	mutex_lock(&vm_ctx->lock);

	va = drm_gpuva_find(&vm_ctx->gpuvm_mgr, device_addr, size);
	if (va && pvr_vm_range_is_pinned_locked(vm_ctx, va->va.addr, va->va.range)) {
		err = -EBUSY;
	} else if (va) {
		pvr_obj = gem_to_pvr_gem(va->gem.obj);
		err = pvr_vm_unmap_obj_locked(vm_ctx, pvr_obj,
					      va->va.addr, va->va.range);
	} else {
		err = -ENOENT;
	}

	mutex_unlock(&vm_ctx->lock);

	return err;
}

/**
 * pvr_vm_unmap_all() - Unmap all mappings associated with a VM context.
 * @vm_ctx: Target VM context.
 *
 * This function ensures that no mappings are left dangling by unmapping them
 * all in order of ascending device-virtual address.
 */
void
pvr_vm_unmap_all(struct pvr_vm_context *vm_ctx)
{
	mutex_lock(&vm_ctx->lock);

	for (;;) {
		struct pvr_gem_object *pvr_obj;
		struct drm_gpuva *va;

		va = drm_gpuva_find_first(&vm_ctx->gpuvm_mgr,
					  vm_ctx->gpuvm_mgr.mm_start,
					  vm_ctx->gpuvm_mgr.mm_range);
		if (!va)
			break;

		pvr_obj = gem_to_pvr_gem(va->gem.obj);

		WARN_ON(pvr_vm_unmap_obj_locked(vm_ctx, pvr_obj,
						va->va.addr, va->va.range));
	}

	mutex_unlock(&vm_ctx->lock);
}

/* Apple: the same heaps below the GPU's 38-bit data address limit */
static const struct drm_pvr_heap pvr_apple_heaps[] = {
	[DRM_PVR_HEAP_GENERAL] = {
		.base = PVR_APPLE_GENERAL_HEAP_BASE,
		.size = ROGUE_GENERAL_HEAP_SIZE,
		.page_size_log2 = PVR_DEVICE_PAGE_SHIFT,
	},
	[DRM_PVR_HEAP_PDS_CODE_DATA] = {
		.base = PVR_APPLE_PDSCODEDATA_HEAP_BASE,
		.size = ROGUE_PDSCODEDATA_HEAP_SIZE,
		.page_size_log2 = PVR_DEVICE_PAGE_SHIFT,
	},
	[DRM_PVR_HEAP_USC_CODE] = {
		.base = PVR_APPLE_USCCODE_HEAP_BASE,
		.size = ROGUE_USCCODE_HEAP_SIZE,
		.page_size_log2 = PVR_DEVICE_PAGE_SHIFT,
	},
	[DRM_PVR_HEAP_RGNHDR] = {
		.base = PVR_APPLE_RGNHDR_HEAP_BASE,
		.size = ROGUE_RGNHDR_HEAP_SIZE,
		.page_size_log2 = PVR_DEVICE_PAGE_SHIFT,
	},
	[DRM_PVR_HEAP_VIS_TEST] = {
		.base = PVR_APPLE_VISTEST_HEAP_BASE,
		.size = ROGUE_VISTEST_HEAP_SIZE,
		.page_size_log2 = PVR_DEVICE_PAGE_SHIFT,
	},
	[DRM_PVR_HEAP_TRANSFER_FRAG] = {
		.base = PVR_APPLE_TRANSFER_FRAG_HEAP_BASE,
		.size = ROGUE_TRANSFER_FRAG_HEAP_SIZE,
		.page_size_log2 = PVR_DEVICE_PAGE_SHIFT,
	},
};

/* Static data areas are determined by firmware. */
static const struct drm_pvr_static_data_area static_data_areas[] = {
	{
		.area_usage = DRM_PVR_STATIC_DATA_AREA_FENCE,
		.location_heap_id = DRM_PVR_HEAP_GENERAL,
		.offset = 0,
		.size = 128,
	},
	{
		.area_usage = DRM_PVR_STATIC_DATA_AREA_YUV_CSC,
		.location_heap_id = DRM_PVR_HEAP_GENERAL,
		.offset = 128,
		.size = 1024,
	},
	{
		.area_usage = DRM_PVR_STATIC_DATA_AREA_VDM_SYNC,
		.location_heap_id = DRM_PVR_HEAP_PDS_CODE_DATA,
		.offset = 0,
		.size = 128,
	},
	{
		.area_usage = DRM_PVR_STATIC_DATA_AREA_EOT,
		.location_heap_id = DRM_PVR_HEAP_PDS_CODE_DATA,
		.offset = 128,
		.size = 128,
	},
	{
		.area_usage = DRM_PVR_STATIC_DATA_AREA_VDM_SYNC,
		.location_heap_id = DRM_PVR_HEAP_USC_CODE,
		.offset = 0,
		.size = 128,
	},
};

#define GET_RESERVED_SIZE(last_offset, last_size) round_up((last_offset) + (last_size), PAGE_SIZE)

/*
 * The values given to GET_RESERVED_SIZE() are taken from the last entry in the corresponding
 * static data area for each heap.
 */
static const struct drm_pvr_heap pvr_heaps[] = {
	[DRM_PVR_HEAP_GENERAL] = {
		.base = ROGUE_GENERAL_HEAP_BASE,
		.size = ROGUE_GENERAL_HEAP_SIZE,
		.flags = 0,
		.page_size_log2 = PVR_DEVICE_PAGE_SHIFT,
	},
	[DRM_PVR_HEAP_PDS_CODE_DATA] = {
		.base = ROGUE_PDSCODEDATA_HEAP_BASE,
		.size = ROGUE_PDSCODEDATA_HEAP_SIZE,
		.flags = 0,
		.page_size_log2 = PVR_DEVICE_PAGE_SHIFT,
	},
	[DRM_PVR_HEAP_USC_CODE] = {
		.base = ROGUE_USCCODE_HEAP_BASE,
		.size = ROGUE_USCCODE_HEAP_SIZE,
		.flags = 0,
		.page_size_log2 = PVR_DEVICE_PAGE_SHIFT,
	},
	[DRM_PVR_HEAP_RGNHDR] = {
		.base = ROGUE_RGNHDR_HEAP_BASE,
		.size = ROGUE_RGNHDR_HEAP_SIZE,
		.flags = 0,
		.page_size_log2 = PVR_DEVICE_PAGE_SHIFT,
	},
	[DRM_PVR_HEAP_VIS_TEST] = {
		.base = ROGUE_VISTEST_HEAP_BASE,
		.size = ROGUE_VISTEST_HEAP_SIZE,
		.flags = 0,
		.page_size_log2 = PVR_DEVICE_PAGE_SHIFT,
	},
	[DRM_PVR_HEAP_TRANSFER_FRAG] = {
		.base = ROGUE_TRANSFER_FRAG_HEAP_BASE,
		.size = ROGUE_TRANSFER_FRAG_HEAP_SIZE,
		.flags = 0,
		.page_size_log2 = PVR_DEVICE_PAGE_SHIFT,
	},
};

static_assert(ARRAY_SIZE(pvr_apple_heaps) == ARRAY_SIZE(pvr_heaps));

static const struct drm_pvr_heap *pvr_device_heaps(const struct pvr_device *pvr_dev)
{
	const struct drm_pvr_heap *heaps;

	if (!pvr_device_is_apple(pvr_dev))
		return pvr_heaps;
	/* A chip may lay its heaps out as its firmware does */
	heaps = pvr_apple_chip_heaps(pvr_dev);
	return heaps ?: pvr_apple_heaps;
}

int
pvr_static_data_areas_get(const struct pvr_device *pvr_dev,
			  struct drm_pvr_ioctl_dev_query_args *args)
{
	struct drm_pvr_dev_query_static_data_areas query = {0};
	int err;

	if (!args->pointer) {
		args->size = sizeof(struct drm_pvr_dev_query_static_data_areas);
		return 0;
	}

	err = PVR_UOBJ_GET(query, args->size, args->pointer);
	if (err < 0)
		return err;

	if (!query.static_data_areas.array) {
		query.static_data_areas.count = ARRAY_SIZE(static_data_areas);
		query.static_data_areas.stride = sizeof(struct drm_pvr_static_data_area);
		goto copy_out;
	}

	if (query.static_data_areas.count > ARRAY_SIZE(static_data_areas))
		query.static_data_areas.count = ARRAY_SIZE(static_data_areas);

	err = PVR_UOBJ_SET_ARRAY(&query.static_data_areas, static_data_areas);
	if (err < 0)
		return err;

copy_out:
	err = PVR_UOBJ_SET(args->pointer, args->size, query);
	if (err < 0)
		return err;

	if (args->size > sizeof(query))
		args->size = sizeof(query);
	return 0;
}

int
pvr_heap_info_get(const struct pvr_device *pvr_dev,
		  struct drm_pvr_ioctl_dev_query_args *args)
{
	struct drm_pvr_dev_query_heap_info query = {0};
	u64 dest;
	int err;

	if (!args->pointer) {
		args->size = sizeof(struct drm_pvr_dev_query_heap_info);
		return 0;
	}

	err = PVR_UOBJ_GET(query, args->size, args->pointer);
	if (err < 0)
		return err;

	if (!query.heaps.array) {
		query.heaps.count = ARRAY_SIZE(pvr_heaps);
		query.heaps.stride = sizeof(struct drm_pvr_heap);
		goto copy_out;
	}

	if (query.heaps.count > ARRAY_SIZE(pvr_heaps))
		query.heaps.count = ARRAY_SIZE(pvr_heaps);

	/* Region header heap is only present if BRN63142 is present. */
	dest = query.heaps.array;
	for (size_t i = 0; i < query.heaps.count; i++) {
		struct drm_pvr_heap heap = pvr_device_heaps(pvr_dev)[i];

		if (i == DRM_PVR_HEAP_RGNHDR && !PVR_HAS_QUIRK(pvr_dev, 63142))
			heap.size = 0;

		err = PVR_UOBJ_SET(dest, query.heaps.stride, heap);
		if (err < 0)
			return err;

		dest += query.heaps.stride;
	}

copy_out:
	err = PVR_UOBJ_SET(args->pointer, args->size, query);
	if (err < 0)
		return err;

	if (args->size > sizeof(query))
		args->size = sizeof(query);
	return 0;
}

/**
 * pvr_heap_contains_range() - Determine if a given heap contains the specified
 *                             device-virtual address range.
 * @pvr_heap: Target heap.
 * @start: Inclusive start of the target range.
 * @end: Inclusive end of the target range.
 *
 * It is an error to call this function with values of @start and @end that do
 * not satisfy the condition @start <= @end.
 */
static __always_inline bool
pvr_heap_contains_range(const struct drm_pvr_heap *pvr_heap, u64 start, u64 end)
{
	return pvr_heap->base <= start && end < pvr_heap->base + pvr_heap->size;
}

/**
 * pvr_find_heap_containing() - Find a heap which contains the specified
 *                              device-virtual address range.
 * @pvr_dev: Target PowerVR device.
 * @start: Start of the target range.
 * @size: Size of the target range.
 *
 * Return:
 *  * A pointer to a constant instance of struct drm_pvr_heap representing the
 *    heap containing the entire range specified by @start and @size on
 *    success, or
 *  * %NULL if no such heap exists.
 */
const struct drm_pvr_heap *
pvr_find_heap_containing(struct pvr_device *pvr_dev, u64 start, u64 size)
{
	u64 end;

	if (check_add_overflow(start, size - 1, &end))
		return NULL;

	/*
	 * There are no guarantees about the order of address ranges in
	 * &pvr_heaps, so iterate over the entire array for a heap whose
	 * range completely encompasses the given range.
	 */
	for (u32 heap_id = 0; heap_id < ARRAY_SIZE(pvr_heaps); heap_id++) {
		/* Filter heaps that present only with an associated quirk */
		if (heap_id == DRM_PVR_HEAP_RGNHDR &&
		    !PVR_HAS_QUIRK(pvr_dev, 63142)) {
			continue;
		}

		if (pvr_heap_contains_range(&pvr_device_heaps(pvr_dev)[heap_id], start, end))
			return &pvr_device_heaps(pvr_dev)[heap_id];
	}

	return NULL;
}

/**
 * pvr_vm_find_gem_object() - Look up a buffer object from a given
 *                            device-virtual address.
 * @vm_ctx: [IN] Target VM context.
 * @device_addr: [IN] Virtual device address at the start of the required
 *               object.
 * @mapped_offset_out: [OUT] Pointer to location to write offset of the start
 *                     of the mapped region within the buffer object. May be
 *                     %NULL if this information is not required.
 * @mapped_size_out: [OUT] Pointer to location to write size of the mapped
 *                   region. May be %NULL if this information is not required.
 *
 * If successful, a reference will be taken on the buffer object. The caller
 * must drop the reference with pvr_gem_object_put().
 *
 * Return:
 *  * The PowerVR buffer object mapped at @device_addr if one exists, or
 *  * %NULL otherwise.
 */
struct pvr_gem_object *
pvr_vm_find_gem_object(struct pvr_vm_context *vm_ctx, u64 device_addr,
		       u64 *mapped_offset_out, u64 *mapped_size_out)
{
	struct pvr_gem_object *pvr_obj;
	struct drm_gpuva *va;

	mutex_lock(&vm_ctx->lock);

	va = drm_gpuva_find_first(&vm_ctx->gpuvm_mgr, device_addr, 1);
	if (!va)
		goto err_unlock;

	pvr_obj = gem_to_pvr_gem(va->gem.obj);
	pvr_gem_object_get(pvr_obj);

	if (mapped_offset_out)
		*mapped_offset_out = va->gem.offset;
	if (mapped_size_out)
		*mapped_size_out = va->va.range;

	mutex_unlock(&vm_ctx->lock);

	return pvr_obj;

err_unlock:
	mutex_unlock(&vm_ctx->lock);

	return NULL;
}

/**
 * pvr_vm_range_is_pm_protected_locked() - Check that only the PM and firmware
 *                                         can access a device-virtual range
 * @vm_ctx: Target VM context.
 * @device_addr: Start of the range.
 * @size: Size of the range in bytes.
 *
 * The vm_ctx->lock must be held when calling this function.
 *
 * Return: %true if one mapping of a buffer object created with
 * %DRM_PVR_BO_PM_FW_PROTECT, and without
 * %DRM_PVR_BO_ALLOW_CPU_USERSPACE_ACCESS, covers the whole range.
 */
static bool
pvr_vm_range_is_pm_protected_locked(struct pvr_vm_context *vm_ctx,
				    u64 device_addr, u64 size)
{
	struct pvr_gem_object *pvr_obj;
	struct drm_gpuva *va;
	u64 end;

	lockdep_assert_held(&vm_ctx->lock);

	if (!size || check_add_overflow(device_addr, size, &end))
		return false;

	va = drm_gpuva_find_first(&vm_ctx->gpuvm_mgr, device_addr, 1);
	if (!va || !va->gem.obj || end > va->va.addr + va->va.range)
		return false;

	pvr_obj = gem_to_pvr_gem(va->gem.obj);

	return (pvr_obj->flags & DRM_PVR_BO_PM_FW_PROTECT) &&
	       !(pvr_obj->flags & DRM_PVR_BO_ALLOW_CPU_USERSPACE_ACCESS);
}

/**
 * pvr_vm_pin_pm_protected() - Pin device-virtual ranges that only the PM and
 *                             firmware can access
 * @vm_ctx: Target VM context.
 * @pins: Ranges to pin, with &pvr_vm_pin.start and &pvr_vm_pin.size set.
 * @count: Number of entries in @pins.
 *
 * Checks that each range lies within one mapping of a buffer object created
 * with %DRM_PVR_BO_PM_FW_PROTECT and without
 * %DRM_PVR_BO_ALLOW_CPU_USERSPACE_ACCESS, and then pins all of them: until
 * pvr_vm_unpin(), pvr_vm_map() and pvr_vm_unmap() refuse to change any mapping
 * that overlaps one. The check and the pin are atomic with respect to both.
 *
 * Return:
 *  * 0 on success, or
 *  * -%EINVAL if any range is not covered by such a mapping; nothing is
 *    pinned then.
 */
int
pvr_vm_pin_pm_protected(struct pvr_vm_context *vm_ctx, struct pvr_vm_pin *pins,
			unsigned int count)
{
	unsigned int i;
	int err = 0;

	mutex_lock(&vm_ctx->lock);

	for (i = 0; i < count; i++) {
		if (!pvr_vm_range_is_pm_protected_locked(vm_ctx, pins[i].start,
							 pins[i].size)) {
			err = -EINVAL;
			goto out_unlock;
		}
	}

	for (i = 0; i < count; i++)
		list_add_tail(&pins[i].node, &vm_ctx->pins);

out_unlock:
	mutex_unlock(&vm_ctx->lock);

	return err;
}

/**
 * pvr_vm_unpin() - Release ranges pinned by pvr_vm_pin_pm_protected()
 * @vm_ctx: VM context the ranges were pinned in.
 * @pins: The array passed to pvr_vm_pin_pm_protected().
 * @count: Number of entries in @pins.
 */
void
pvr_vm_unpin(struct pvr_vm_context *vm_ctx, struct pvr_vm_pin *pins,
	     unsigned int count)
{
	mutex_lock(&vm_ctx->lock);

	for (unsigned int i = 0; i < count; i++)
		list_del(&pins[i].node);

	mutex_unlock(&vm_ctx->lock);
}

/**
 * pvr_vm_get_fw_mem_context: Get object representing firmware memory context
 * @vm_ctx: Target VM context.
 *
 * Returns:
 *  * FW object representing firmware memory context, or
 *  * %NULL if this VM context does not have a firmware memory context.
 */
struct pvr_fw_object *
pvr_vm_get_fw_mem_context(struct pvr_vm_context *vm_ctx)
{
	return vm_ctx->fw_mem_ctx_obj;
}

struct drm_gem_object *pvr_vm_resv_obj(struct pvr_vm_context *vm_ctx)
{
	return drm_gpuvm_resv_obj(&vm_ctx->gpuvm_mgr);
}

static bool pvr_vm_quiet(struct pvr_vm_context *vm, unsigned int idle_ms)
{
	struct dma_resv_iter cursor;
	struct dma_fence *fence;
	bool idle = true;

	lockdep_assert_held(&vm->lock);
	dma_resv_iter_begin(&cursor, pvr_vm_get_dma_resv(vm), DMA_RESV_USAGE_BOOKKEEP);
	dma_resv_for_each_fence_unlocked(&cursor, fence) {
		/* The signalled bit can be set before the timestamp is published.
		 * Do not spin or touch a job's lifetime from reclaim.
		 */
		if (!dma_fence_is_signaled(fence) ||
		    !test_bit(DMA_FENCE_FLAG_TIMESTAMP_BIT, &fence->flags)) {
			idle = false;
			break;
		}
		vm->last_retired = max(vm->last_retired, dma_fence_timestamp(fence));
	}
	dma_resv_iter_end(&cursor);
	return idle && ktime_ms_delta(ktime_get(), vm->last_retired) >=
	       max(idle_ms, vm->quiet_ms);
}

/* BO resv stabilizes its vm_bo list; all VM locks are trylocked before edits. */
bool pvr_vm_evict_bo(struct drm_gem_object *obj, unsigned int idle_ms,
		     unsigned int *reason)
{
	struct drm_gpuvm_bo *vm_bo, *last = NULL;
	bool success = false;

	drm_gem_for_each_gpuvm_bo(vm_bo, obj) {
		struct pvr_vm_context *vm = to_pvr_vm_context(vm_bo->vm);

		if (!mutex_trylock(&vm->lock)) {
			*reason = 6;
			goto unlock;
		}
		last = vm_bo;
		if (!vm->is_userspace_context ||
		    !dma_resv_test_signaled(pvr_vm_get_dma_resv(vm), DMA_RESV_USAGE_BOOKKEEP)) {
			*reason = 7;
			goto unlock;
		}
		if (!pvr_vm_quiet(vm, idle_ms)) {
			*reason = 8;
			goto unlock;
		}
		if (pvr_device_is_apple(vm->pvr_dev) &&
		    !pvr_apple_vm_evictable(vm->pvr_dev, vm)) {
			*reason = 9;
			goto unlock;
		}
	}

	drm_gem_for_each_gpuvm_bo(vm_bo, obj) {
		struct pvr_vm_context *vm = to_pvr_vm_context(vm_bo->vm);
		struct pvr_mmu_op_context *op;
		struct drm_gpuva *va;
		int err = 0, flush_err;

		if (list_empty(&vm_bo->list.gpuva))
			continue;
		op = pvr_mmu_unmap_context_create(vm->mmu_ctx);
		if (IS_ERR(op)) {
			*reason = 10;
			goto unlock;
		}
		/* Submit's fast path relies on evict-list adds happening only
		 * under vm->lock (pvr_vm_has_evicted()).
		 */
		lockdep_assert_held(&vm->lock);
		/* On any partial failure keep pages and validate all cleared VAs. */
		if (!vm_bo->evicted)
			drm_gpuvm_bo_evict(vm_bo, true);
		vm->evicted_at = ktime_get();
		drm_gpuvm_bo_for_each_va(va, vm_bo) {
			struct pvr_vm_gpuva *pva = to_pvr_vm_gpuva(va);

			if (pva->evicted)
				continue;
			/* Failed unmaps may have cleared a prefix. Restore the full VA. */
			pva->evicted = true;
			err = pvr_mmu_unmap(op, va->va.addr, va->va.range);
			if (err)
				break;
		}
		flush_err = pvr_mmu_unmap_flush(op);
		pvr_mmu_op_context_destroy(op);
		if (err || flush_err) {
			*reason = 11;
			goto unlock;
		}
		/*
		 * Range backing: this VM's PTEs are cleared and the flush waited for,
		 * so its VAs' page pins can go now. pvr_vm_bo_validate() re-pins
		 * exactly these ranges. On a later failure the rest stay pinned.
		 */
		if (gem_to_pvr_gem(obj)->range) {
			drm_gpuvm_bo_for_each_va(va, vm_bo) {
				struct pvr_vm_gpuva *pva = to_pvr_vm_gpuva(va);

				if (!pva->pinned || !pva->evicted)
					continue;
				pvr_gem_range_unpin_locked(gem_to_pvr_gem(obj), va->gem.offset,
							   va->va.range);
				pva->pinned = false;
			}
		}
	}
	success = true;
unlock:
	if (last) {
		drm_gem_for_each_gpuvm_bo(vm_bo, obj) {
			mutex_unlock(&to_pvr_vm_context(vm_bo->vm)->lock);
			if (vm_bo == last)
				break;
		}
	}
	return success;
}

/* Adds happen only in pvr_vm_evict_bo() with @lock held, so an empty list
 * stays empty while the caller holds @lock.
 */
static bool pvr_vm_has_evicted(struct pvr_vm_context *vm)
{
	bool ret;

	lockdep_assert_held(&vm->lock);
	spin_lock(&vm->gpuvm_mgr.evict.lock);
	ret = !list_empty(&vm->gpuvm_mgr.evict.list);
	spin_unlock(&vm->gpuvm_mgr.evict.lock);
	return ret;
}

int pvr_vm_submit_lock(struct pvr_vm_context *vm, struct mutex *nest)
{
	mutex_lock_nest_lock(&vm->lock, nest);
	vm->submit_lru_refresh = time_after_eq(jiffies, vm->lru_next);
	vm->submit_restore = pvr_vm_has_evicted(vm);
	return 0;
}

void pvr_vm_submit_unlock(struct pvr_vm_context *vm)
{
	/* Fence reservation may prune completed fences even on a failed submit.
	 * Keep a conservative quiet-period floor before releasing the VM lock.
	 */
	vm->last_retired = max(vm->last_retired, ktime_get());
	mutex_unlock(&vm->lock);
}

static int pvr_vm_prepare_evicted(struct pvr_vm_context *vm,
				  struct drm_exec *exec)
{
	struct drm_gpuvm *gpuvm = &vm->gpuvm_mgr;
	struct drm_gem_object **objs;
	struct drm_gpuvm_bo *vm_bo;
	unsigned int cap = 0, count = 0;
	int err = 0;

	lockdep_assert_held(&vm->lock);

	spin_lock(&gpuvm->evict.lock);
	list_for_each_entry(vm_bo, &gpuvm->evict.list, list.entry.evict)
		cap++;
	spin_unlock(&gpuvm->evict.lock);

	if (!cap)
		return 0;

	objs = kvmalloc_array(cap, sizeof(*objs), GFP_KERNEL);
	if (!objs)
		return -ENOMEM;

	spin_lock(&gpuvm->evict.lock);
	list_for_each_entry(vm_bo, &gpuvm->evict.list, list.entry.evict) {
		if (WARN_ON_ONCE(count >= cap)) {
			err = -ENOMEM;
			break;
		}
		if (!kref_read(&vm_bo->kref))
			continue;
		drm_gem_object_get(vm_bo->obj);
		objs[count++] = vm_bo->obj;
	}
	spin_unlock(&gpuvm->evict.lock);

	for (unsigned int i = 0; !err && i < count; i++)
		err = drm_exec_lock_obj(exec, objs[i]);

	for (unsigned int i = 0; i < count; i++)
		drm_gem_object_put(objs[i]);
	kvfree(objs);
	return err;
}

static int pvr_vm_prepare_shared(struct pvr_vm_context *vm, struct drm_exec *exec)
{
	struct drm_gpuva *va;

	lockdep_assert_held(&vm->lock);
	drm_gpuvm_for_each_va(va, &vm->gpuvm_mgr) {
		struct drm_gem_object *obj = va->gem.obj;
		int err;

		if (!obj || (!obj->dma_buf && !drm_gem_is_imported(obj)))
			continue;
		err = drm_exec_lock_obj(exec, obj);
		if (err)
			return err;
	}
	return 0;
}

int pvr_vm_prepare_objects(struct pvr_vm_context *vm, struct drm_exec *exec)
{
	int err = 0;

	lockdep_assert_held(&vm->lock);
	if (vm->submit_lru_refresh)
		/* LRU refresh needs every mapped BO locked (no extobjs). */
		return drm_gpuvm_prepare_range(&vm->gpuvm_mgr, exec, 0,
					       vm->gpuvm_mgr.mm_range, 0);
	if (vm->submit_restore)
		err = pvr_vm_prepare_evicted(vm, exec);
	if (!err && pvr_device_is_apple(vm->pvr_dev))
		err = pvr_vm_prepare_shared(vm, exec);
	return err;
}

/*
 * Restore a range-backed BO: re-pin and re-map only its evicted VAs' ranges,
 * not the whole object. A failure leaves the VA evicted (and pinned if the
 * pin succeeded); the submit fails with -ENOMEM and a retry resumes here.
 */
static int pvr_vm_bo_validate_range(struct pvr_vm_context *vm, struct pvr_gem_object *bo,
				    struct drm_gpuvm_bo *vm_bo)
{
	struct drm_gpuva *va;

	drm_gpuvm_bo_for_each_va(va, vm_bo) {
		struct pvr_vm_gpuva *pva = to_pvr_vm_gpuva(va);
		struct pvr_mmu_op_context *op;
		struct sg_table *sgt;
		int err;

		if (!pva->evicted)
			continue;
		if (!pva->pinned) {
			if (pvr_gem_range_pin_locked(bo, va->gem.offset, va->va.range))
				return -ENOMEM;
			pva->pinned = true;
		}
		sgt = pvr_gem_range_sgt(bo, va->gem.offset, va->va.range);
		if (IS_ERR(sgt))
			return -ENOMEM;
		op = pvr_mmu_op_context_create(vm->mmu_ctx, sgt, va->va.addr, 0, va->va.range);
		if (IS_ERR(op)) {
			pvr_gem_range_sgt_free(sgt);
			return -ENOMEM;
		}
		/* Also repair an eviction that stopped after clearing only a prefix. */
		err = pvr_mmu_unmap(op, va->va.addr, va->va.range);
		if (!err)
			err = pvr_mmu_map(op, va->va.range, bo->flags, va->va.addr);
		pvr_mmu_op_context_destroy(op);
		pvr_gem_range_sgt_free(sgt);
		if (err)
			return -ENOMEM;
		pva->evicted = false;
	}
	return 0;
}

static int pvr_vm_bo_validate(struct drm_gpuvm_bo *vm_bo, struct drm_exec *exec)
{
	struct pvr_vm_context *vm = to_pvr_vm_context(vm_bo->vm);
	struct pvr_gem_object *bo = gem_to_pvr_gem(vm_bo->obj);
	struct drm_gpuva *va;
	struct sg_table *sgt;

	lockdep_assert_held(&vm->lock);
	dma_resv_assert_held(vm_bo->obj->resv);
	if (bo->range)
		return pvr_vm_bo_validate_range(vm, bo, vm_bo);
	sgt = pvr_gem_get_pages_sgt_locked(bo);
	if (IS_ERR(sgt))
		return -ENOMEM;
	drm_gpuvm_bo_for_each_va(va, vm_bo) {
		struct pvr_vm_gpuva *pva = to_pvr_vm_gpuva(va);
		struct pvr_mmu_op_context *op;
		int err;

		if (!pva->evicted)
			continue;
		op = pvr_mmu_op_context_create(vm->mmu_ctx, sgt, va->va.addr,
					       va->gem.offset, va->va.range);
		if (IS_ERR(op))
			return -ENOMEM;
		/* Also repair an eviction that stopped after clearing only a prefix. */
		err = pvr_mmu_unmap(op, va->va.addr, va->va.range);
		if (!err)
			err = pvr_mmu_map(op, va->va.range, bo->flags, va->va.addr);
		pvr_mmu_op_context_destroy(op);
		if (err)
			return -ENOMEM;
		pva->evicted = false;
	}
	return 0;
}

static void pvr_vm_finish_validate(struct pvr_vm_context *vm, bool update_lru)
{
	struct drm_gpuvm *gpuvm = &vm->gpuvm_mgr;

	lockdep_assert_held(&vm->lock);

	for (;;) {
		struct drm_gpuvm_bo *vm_bo = NULL;

		spin_lock(&gpuvm->evict.lock);
		while (!list_empty(&gpuvm->evict.list)) {
			vm_bo = list_first_entry(&gpuvm->evict.list,
						 struct drm_gpuvm_bo,
						 list.entry.evict);
			if (kref_get_unless_zero(&vm_bo->kref))
				break;
			list_del_init(&vm_bo->list.entry.evict);
			vm_bo = NULL;
		}
		spin_unlock(&gpuvm->evict.lock);
		if (!vm_bo)
			break;

		drm_gpuvm_bo_evict(vm_bo, false);
		if (update_lru)
			pvr_gem_lru_update_locked(gem_to_pvr_gem(vm_bo->obj));
		atomic64_inc(&vm->pvr_dev->gem_reclaim.restores);
		drm_gpuvm_bo_put(vm_bo);
	}
}

int pvr_vm_validate(struct pvr_vm_context *vm, struct drm_exec *exec)
{
	struct drm_gpuva *va;
	int err;

	lockdep_assert_held(&vm->lock);
	if (vm->submit_restore) {
		ktime_t now = ktime_get();

		/* Wanted back this soon, the eviction was a loss: outwait twice this gap next time. */
		if (2 * ktime_ms_delta(now, vm->evicted_at) < PVR_VM_QUIET_MAX_MS)
			vm->quiet_ms = min(2 * ktime_ms_delta(now, vm->last_retired),
					   PVR_VM_QUIET_MAX_MS);
		else
			vm->quiet_ms = 0;
		err = drm_gpuvm_validate(&vm->gpuvm_mgr, exec);
		if (err) {
			atomic64_inc(&vm->pvr_dev->gem_reclaim.restore_fail);
			return -ENOMEM;
		}
		if (pvr_vm_has_evicted(vm)) {
			/* A failed flush leaves vm_bos evicted, so a retry must flush again. */
			pvr_mmu_flush_request_all(vm->pvr_dev);
			if (pvr_mmu_flush_exec(vm->pvr_dev, false)) {
				atomic64_inc(&vm->pvr_dev->gem_reclaim.restore_fail);
				return -ENOMEM;
			}
			pvr_vm_finish_validate(vm, !vm->submit_lru_refresh);
		}
		vm->submit_restore = false;
	} else if (WARN_ON_ONCE(pvr_vm_has_evicted(vm))) {
		/* Invariant: nothing was evicted, and nothing can be while we hold @lock. */
		return -ENOMEM;
	}

	if (vm->submit_lru_refresh) {
		drm_gpuvm_for_each_va(va, &vm->gpuvm_mgr)
			if (va->gem.obj)
				pvr_gem_lru_update_locked(gem_to_pvr_gem(va->gem.obj));
		vm->lru_next = jiffies + PVR_VM_LRU_REFRESH_JIFFIES;
		/* Nothing after validation needs BO reservations (only VM, ctx, hwrt). */
		vm->submit_lru_refresh = false;
	}
	return 0;
}
