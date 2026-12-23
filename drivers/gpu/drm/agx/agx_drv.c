// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * DRM driver for the Apple A12, A12X and A12Z GPUs (AGX G11P and G11G). It
 * speaks the Asahi uAPI (include/uapi/drm/asahi_drm.h) where the hardware
 * allows:
 *
 *  - USC addresses are relative to AGX_USC_BASE, which the firmware loads
 *    for every context, so queues must use it as usc_exec_base.
 *  - No helper programs, layered or very large renders, or single-page
 *    binds yet.
 *    Sampler heaps are accepted and ignored. Timestamps are the CPU's
 *    ktime in ns as the job starts and as its fence signals.
 *  - Each compute or render command is one scheduler job. Every queue is an entity
 *    on the one scheduler. A render runs alone, two compute jobs may be
 *    in the firmware at once; the commands of a submit run in order.
 *    In-syncs gate the first, out-syncs get the last one's fence.
 *
 * Copyright (c) 2026 kiki <kieran@lavato.net>
 */

#include <drm/asahi_drm.h>
#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_syncobj.h>
#include <drm/gpu_scheduler.h>
#include <linux/dma-fence-chain.h>
#include <linux/dma-mapping.h>
#include <linux/dmapool.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/xarray.h>

#include "agx.h"
#include "agx_21b91_memory.h"
#include "agx_21b91_power.h"

#define MAX_COMMANDS	64
#define MAX_SYNCS	64
#define JOB_TIMEOUT_MS	5000

struct agx_queue {
	struct agx_vm *vm;
	struct drm_sched_entity entity;
};

/* A timestamp target, mapped from submit until the job is freed. */
struct agx_ts {
	struct drm_gem_object *obj;
	struct iosys_map map;
	u32 offset;
};

struct agx_job {
	struct drm_sched_job base;
	struct agx_vm *vm;
	u64 stream;
	struct drm_asahi_cmd_render *render;	/* or a compute stream */
	struct agx_bo_capture *bo_capture;
	struct agx_ts ts[2];			/* start, end */
};

#define to_job(j) container_of(j, struct agx_job, base)

struct agx_file {
	struct xarray vms;
	struct xarray queues;
	struct xarray objects;	/* GEM objects bound for timestamps */
	struct mutex lock;	/* VMs against the queues that use them */
};

/* Waits up to the timeout for the queue's jobs, then drops the rest. */
static void agx_queue_free(struct agx_queue *q)
{
	drm_sched_entity_destroy(&q->entity);
	agx_vm_put(q->vm);
	kfree(q);
}

static int agx_open(struct drm_device *drm, struct drm_file *file)
{
	struct agx_file *af = kzalloc(sizeof(*af), GFP_KERNEL);

	if (!af)
		return -ENOMEM;
	xa_init_flags(&af->vms, XA_FLAGS_ALLOC1);
	xa_init_flags(&af->queues, XA_FLAGS_ALLOC1);
	xa_init_flags(&af->objects, XA_FLAGS_ALLOC1);
	mutex_init(&af->lock);
	file->driver_priv = af;
	return 0;
}

static void agx_postclose(struct drm_device *drm, struct drm_file *file)
{
	struct agx_file *af = file->driver_priv;
	struct drm_gem_object *obj;
	struct agx_queue *q;
	struct agx_vm *vm;
	unsigned long id;

	xa_for_each(&af->objects, id, obj)
		drm_gem_object_put(obj);
	xa_for_each(&af->queues, id, q)
		agx_queue_free(q);
	xa_for_each(&af->vms, id, vm)
		agx_vm_put(vm);
	xa_destroy(&af->objects);
	xa_destroy(&af->queues);
	xa_destroy(&af->vms);
	kfree(af);
}

static const struct agx_soc_data agx_t8020_data = {
	.gpu_variant = 'P',
	.gpu_revision = 0x11,
	.chip_id = 0x8020,
	.num_cores_per_cluster = 4,
	.core_mask = 0xf,
	/* ADT sgx/perf-states (T8020 G11P) */
	.mhz = { 0, 316, 456, 612, 740, 900, 1098 },
	.mv = { 400, 609, 675, 734, 790, 859, 965 },
	.mv_sram = { 400, 728, 737, 787, 850, 925, 1046 },
};

static const struct agx_soc_data agx_t8027_data = {
	.gpu_variant = 'G',
	.gpu_revision = 0x00,
	.chip_id = 0x8027,
	.num_cores_per_cluster = 8,
	.core_mask = 0x7f,
	/* Live J320 ADT voltage-states9 (T8027 G11G) */
	.mhz = { 0, 316, 456, 612, 740, 900, 1098 },
	.mv = { 400, 612, 684, 740, 800, 865, 956 },
	.mv_sram = { 400, 725, 746, 793, 831, 912, 1046 },
};

static int agx_get_params(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct agx_device *agx = to_agx(drm);
	const struct agx_soc_data *soc = agx->soc;
	struct drm_asahi_get_params *args = data;
	u32 core_mask;
	struct drm_asahi_params_global p = {
		.gpu_generation = 11,
		.gpu_variant = soc->gpu_variant,
		.gpu_revision = soc->gpu_revision,
		.chip_id = soc->chip_id,
		.num_dies = 1,
		.num_clusters_total = 1,
		.num_cores_per_cluster = soc->num_cores_per_cluster,
		.max_frequency_khz = soc->mhz[AGX_NUM_PSTATES - 1] * 1000,
		.core_masks = { soc->core_mask },
		.vm_start = AGX_VM_START,
		.vm_end = AGX_VM_END,
		.vm_kernel_min_size = AGX_PAGE,
		.max_commands_per_submission = MAX_COMMANDS,
		.command_timestamp_frequency_hz = 1000000000,
	};
	if (agx->ipad_memory) {
		p.command_timestamp_frequency_hz = 24000000;
		p.gpu_revision = 0x10; /* J171 G11P_B0, not XS's B1 */
	}

	/*
	 * The A12X enables seven of the G11G's eight cores, the A12Z all
	 * eight; the board says which where it differs from the SoC's data.
	 */
	if (!device_property_read_u32(drm->dev, "apple,gpu-core-mask", &core_mask))
		p.core_masks[0] = core_mask;

	if (args->param_group || args->pad)
		return -EINVAL;
	if (copy_to_user(u64_to_user_ptr(args->pointer), &p, min_t(u64, args->size, sizeof(p))))
		return -EFAULT;
	return 0;
}

static int agx_get_time(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_get_time *args = data;

	if (args->flags)
		return -EINVAL;
	args->gpu_timestamp = ktime_get_ns();
	return 0;
}

static int agx_vm_create_ioctl(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_vm_create *args = data;
	struct agx_file *af = file->driver_priv;
	struct agx_vm *vm;
	int ret;

	if (args->pad)
		return -EINVAL;
	vm = agx_vm_create(to_agx(drm), args->kernel_start, args->kernel_end);
	if (IS_ERR(vm))
		return PTR_ERR(vm);
	ret = xa_alloc(&af->vms, &args->vm_id, vm, xa_limit_32b, GFP_KERNEL);
	if (ret)
		agx_vm_put(vm);
	return ret;
}

/* Queues and jobs keep their own references. */
static int agx_vm_destroy_ioctl(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_vm_destroy *args = data;
	struct agx_file *af = file->driver_priv;
	struct agx_vm *vm;

	if (args->pad)
		return -EINVAL;
	mutex_lock(&af->lock);
	vm = xa_erase(&af->vms, args->vm_id);
	mutex_unlock(&af->lock);
	if (!vm)
		return -ENOENT;
	agx_vm_put(vm);
	return 0;
}

static int agx_vm_bind_ioctl(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_vm_bind *args = data;
	struct agx_file *af = file->driver_priv;
	struct agx_vm *vm;
	u32 i;
	int ret = 0;

	if (args->pad || args->stride < sizeof(struct drm_asahi_gem_bind_op) ||
	    args->num_binds > 256)
		return -EINVAL;

	mutex_lock(&af->lock);
	vm = xa_load(&af->vms, args->vm_id);
	if (!vm) {
		ret = -ENOENT;
		goto out;
	}
	for (i = 0; i < args->num_binds && !ret; i++) {
		struct drm_asahi_gem_bind_op op;
		struct drm_gem_object *obj;

		if (copy_from_user(&op, u64_to_user_ptr(args->userptr + (u64)i * args->stride),
				   sizeof(op))) {
			ret = -EFAULT;
			break;
		}
		if (op.flags & ~(DRM_ASAHI_BIND_UNBIND | DRM_ASAHI_BIND_READ |
				 DRM_ASAHI_BIND_WRITE | DRM_ASAHI_BIND_SINGLE_PAGE)) {
			ret = -EINVAL;
			break;
		}
		if (op.flags & DRM_ASAHI_BIND_UNBIND) {
			ret = agx_vm_unbind(vm, op.addr, op.range);
			continue;
		}
		if (!(op.flags & DRM_ASAHI_BIND_READ)) {
			ret = -EINVAL;
			break;
		}
		obj = drm_gem_object_lookup(file, op.handle);
		if (!obj) {
			ret = -ENOENT;
			break;
		}
		ret = agx_vm_bind(vm, obj, op.offset, op.range, op.addr,
				  op.flags & DRM_ASAHI_BIND_WRITE,
				  op.flags & DRM_ASAHI_BIND_SINGLE_PAGE);
		drm_gem_object_put(obj);
	}
out:
	mutex_unlock(&af->lock);
	return ret;
}

static int agx_gem_bind_object(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_gem_bind_object *args = data;
	struct agx_file *af = file->driver_priv;
	struct drm_gem_object *obj;
	int ret;

	if (args->vm_id || args->pad)
		return -EINVAL;
	switch (args->op) {
	case DRM_ASAHI_BIND_OBJECT_OP_BIND:
		if (args->flags != DRM_ASAHI_BIND_OBJECT_USAGE_TIMESTAMPS)
			return -EINVAL;
		obj = drm_gem_object_lookup(file, args->handle);
		if (!obj)
			return -ENOENT;
		if (args->offset >= obj->size || args->range > obj->size - args->offset) {
			drm_gem_object_put(obj);
			return -EINVAL;
		}
		ret = xa_alloc(&af->objects, &args->object_handle, obj, xa_limit_32b, GFP_KERNEL);
		if (ret)
			drm_gem_object_put(obj);
		return ret;
	case DRM_ASAHI_BIND_OBJECT_OP_UNBIND:
		obj = xa_erase(&af->objects, args->object_handle);
		if (!obj)
			return -ENOENT;
		drm_gem_object_put(obj);
		return 0;
	default:
		return -EINVAL;
	}
}

static void agx_gem_close(struct drm_gem_object *obj, struct drm_file *file)
{
	struct agx_file *af = file->driver_priv;
	struct agx_vm *vm;
	unsigned long id;

	mutex_lock(&af->lock);
	xa_for_each(&af->vms, id, vm)
		agx_vm_unmap_object(vm, obj);
	mutex_unlock(&af->lock);
}

static const struct drm_gem_object_funcs agx_gem_funcs = {
	.free = drm_gem_shmem_object_free,
	.close = agx_gem_close,
	.print_info = drm_gem_shmem_object_print_info,
	.pin = drm_gem_shmem_object_pin,
	.unpin = drm_gem_shmem_object_unpin,
	.get_sg_table = drm_gem_shmem_object_get_sg_table,
	.vmap = drm_gem_shmem_object_vmap,
	.vunmap = drm_gem_shmem_object_vunmap,
	.mmap = drm_gem_shmem_object_mmap,
	.vm_ops = &drm_gem_shmem_vm_ops,
};

/* The GPU does not snoop, so CPU mappings are always write-combined. */
static struct drm_gem_object *agx_gem_create_object(struct drm_device *drm, size_t size)
{
	struct drm_gem_shmem_object *shmem = kzalloc(sizeof(*shmem), GFP_KERNEL);

	if (!shmem)
		return ERR_PTR(-ENOMEM);
	shmem->base.funcs = &agx_gem_funcs;
	shmem->map_wc = true;
	return &shmem->base;
}

static int agx_gem_create(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_gem_create *args = data;
	struct drm_gem_shmem_object *shmem;
	int ret;

	if (args->pad || !args->size ||
	    (args->flags & ~(DRM_ASAHI_GEM_WRITEBACK | DRM_ASAHI_GEM_VM_PRIVATE)))
		return -EINVAL;

	shmem = drm_gem_shmem_create(drm, round_up(args->size, AGX_PAGE));
	if (IS_ERR(shmem))
		return PTR_ERR(shmem);
	/*
	 * WRITEBACK is only a performance hint. Pin and map the pages now: that
	 * cleans the cache lines left by zeroing them, which would otherwise
	 * land on top of whatever userspace writes before the first bind.
	 */
	ret = PTR_ERR_OR_ZERO(drm_gem_shmem_get_pages_sgt(shmem));
	if (!ret)
		ret = drm_gem_handle_create(file, &shmem->base, &args->handle);
	drm_gem_object_put(&shmem->base);
	return ret;
}

static int agx_gem_mmap_offset(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_gem_mmap_offset *args = data;
	struct drm_gem_object *obj;
	int ret;

	if (args->flags)
		return -EINVAL;
	obj = drm_gem_object_lookup(file, args->handle);
	if (!obj)
		return -ENOENT;
	ret = drm_gem_create_mmap_offset(obj);
	if (!ret)
		args->offset = drm_vma_node_offset_addr(&obj->vma_node);
	drm_gem_object_put(obj);
	return ret;
}

static int agx_queue_create(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_queue_create *args = data;
	struct agx_file *af = file->driver_priv;
	struct drm_gpu_scheduler *sched = &to_agx(drm)->sched;
	struct agx_queue *q;
	int ret;

	if (args->flags || args->priority > DRM_ASAHI_PRIORITY_MEDIUM ||
	    args->usc_exec_base != AGX_USC_BASE)
		return -EINVAL;

	q = kzalloc(sizeof(*q), GFP_KERNEL);
	if (!q)
		return -ENOMEM;
	ret = drm_sched_entity_init(&q->entity, DRM_SCHED_PRIORITY_NORMAL, &sched, 1, NULL);
	if (ret) {
		kfree(q);
		return ret;
	}
	mutex_lock(&af->lock);
	q->vm = xa_load(&af->vms, args->vm_id);
	if (q->vm)
		agx_vm_get(q->vm);
	ret = q->vm ? xa_alloc(&af->queues, &args->queue_id, q, xa_limit_32b, GFP_KERNEL) : -ENOENT;
	mutex_unlock(&af->lock);
	if (ret) {
		drm_sched_entity_destroy(&q->entity);
		if (q->vm)
			agx_vm_put(q->vm);
		kfree(q);
	}
	return ret;
}

static int agx_queue_destroy(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_queue_destroy *args = data;
	struct agx_file *af = file->driver_priv;
	struct agx_queue *q;

	if (args->pad)
		return -EINVAL;
	mutex_lock(&af->lock);
	q = xa_erase(&af->queues, args->queue_id);
	mutex_unlock(&af->lock);
	if (!q)
		return -ENOENT;
	agx_queue_free(q);
	return 0;
}

/*
 * Check the command buffer and collect its commands: compute streams, or
 * render commands, which point into cmdbuf. Attachment commands are only
 * hints and are skipped. Returns the number of commands.
 */
static int agx_walk(const u8 *cmdbuf, u32 size, u64 *streams,
		    const struct drm_asahi_cmd_render **renders,
		    struct drm_asahi_timestamps *ts)
{
	u32 o = 0, n = 0;

	while (o < size) {
		struct drm_asahi_cmd_header h;
		struct drm_asahi_cmd_compute c = {};

		if (size - o < sizeof(h))
			return -EINVAL;
		memcpy(&h, cmdbuf + o, sizeof(h));
		o += sizeof(h);
		if (h.size > size - o)
			return -EINVAL;

		switch (h.cmd_type) {
		case DRM_ASAHI_CMD_COMPUTE:
			memcpy(&c, cmdbuf + o, min_t(u32, h.size, sizeof(c)));
			if (c.flags || c.helper.binary || !c.cdm_ctrl_stream_base)
				return -EINVAL;
			if (n == MAX_COMMANDS)
				return -EINVAL;
			ts[n] = c.ts;
			streams[n++] = c.cdm_ctrl_stream_base;
			break;
		case DRM_ASAHI_CMD_RENDER:
			/* J171 currently has a proven compute command only.  The
			 * XS render producer must never reach 21B91 firmware. */
			if (h.size != sizeof(**renders) || n == MAX_COMMANDS ||
			    agx_fw_render_check((const void *)(cmdbuf + o)))
				return -EINVAL;
			renders[n] = (const void *)(cmdbuf + o);
			ts[n].start = renders[n]->ts_vtx.start.handle ?
				      renders[n]->ts_vtx.start : renders[n]->ts_frag.start;
			ts[n].end = renders[n]->ts_frag.end.handle ?
				    renders[n]->ts_frag.end : renders[n]->ts_vtx.end;
			n++;
			break;
		case DRM_ASAHI_SET_VERTEX_ATTACHMENTS:
		case DRM_ASAHI_SET_FRAGMENT_ATTACHMENTS:
		case DRM_ASAHI_SET_COMPUTE_ATTACHMENTS:
			break;
		default:
			return -EINVAL;
		}
		o += h.size;
	}
	return n ?: -EINVAL;
}

/* An out-sync, looked up before anything is queued so that nothing fails after. */
struct agx_out {
	struct drm_syncobj *syncobj;
	struct dma_fence_chain *chain;
	u64 point;
};

static int agx_get_outs(struct drm_file *file, const struct drm_asahi_sync *syncs, u32 n,
			struct agx_out *outs)
{
	u32 i;

	for (i = 0; i < n; i++) {
		if (syncs[i].sync_type > DRM_ASAHI_SYNC_TIMELINE_SYNCOBJ)
			return -EINVAL;
		outs[i].syncobj = drm_syncobj_find(file, syncs[i].handle);
		if (!outs[i].syncobj)
			return -ENOENT;
		if (syncs[i].sync_type == DRM_ASAHI_SYNC_TIMELINE_SYNCOBJ) {
			outs[i].chain = dma_fence_chain_alloc();
			if (!outs[i].chain)
				return -ENOMEM;
			outs[i].point = syncs[i].timeline_value;
		}
	}
	return 0;
}

static void agx_put_outs(struct agx_out *outs, u32 n)
{
	u32 i;

	for (i = 0; i < n; i++) {
		dma_fence_chain_free(outs[i].chain);
		if (outs[i].syncobj)
			drm_syncobj_put(outs[i].syncobj);
	}
}

static int agx_ts_get(struct agx_file *af, const struct drm_asahi_timestamp *t,
		      struct agx_ts *ts)
{
	struct drm_gem_object *obj;
	int ret;

	if (!t->handle)
		return 0;
	xa_lock(&af->objects);
	obj = xa_load(&af->objects, t->handle);
	if (obj)
		drm_gem_object_get(obj);
	xa_unlock(&af->objects);
	if (!obj)
		return -ENOENT;
	if (t->offset % 8 || t->offset >= obj->size) {
		drm_gem_object_put(obj);
		return -EINVAL;
	}
	ret = drm_gem_vmap(obj, &ts->map);
	if (ret) {
		drm_gem_object_put(obj);
		return ret;
	}
	ts->obj = obj;
	ts->offset = t->offset;
	return 0;
}

static u64 *agx_ts_ptr(struct agx_ts *ts)
{
	return ts->obj ? ts->map.vaddr + ts->offset : NULL;
}

static void agx_job_free(struct agx_job *job)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(job->ts); i++) {
		if (job->ts[i].obj) {
			drm_gem_vunmap(job->ts[i].obj, &job->ts[i].map);
			drm_gem_object_put(job->ts[i].obj);
		}
	}
	agx_vm_capture_end(job->bo_capture);
	drm_sched_job_cleanup(&job->base);
	agx_vm_job_end(job->vm);
	kfree(job->render);
	kfree(job);
}

static int agx_submit(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_submit *args = data;
	struct agx_file *af = file->driver_priv;
	struct agx_device *agx = to_agx(drm);
	struct drm_asahi_sync *syncs = NULL;
	struct agx_job *jobs[MAX_COMMANDS] = {};
	struct agx_out *outs = NULL;
	struct dma_fence *done;
	const struct drm_asahi_cmd_render **renders = NULL;
	struct drm_asahi_timestamps *ts = NULL;
	struct agx_queue *q;
	u64 *streams;
	u8 *cmdbuf;
	int i, n, ret;

	if (args->flags || args->pad || !args->cmdbuf_size || args->cmdbuf_size > SZ_64K ||
	    args->in_sync_count > MAX_SYNCS || args->out_sync_count > MAX_SYNCS)
		return -EINVAL;

	cmdbuf = memdup_user(u64_to_user_ptr(args->cmdbuf), args->cmdbuf_size);
	if (IS_ERR(cmdbuf))
		return PTR_ERR(cmdbuf);
	streams = kcalloc(MAX_COMMANDS, sizeof(*streams), GFP_KERNEL);
	renders = kcalloc(MAX_COMMANDS, sizeof(*renders), GFP_KERNEL);
	ts = kcalloc(MAX_COMMANDS, sizeof(*ts), GFP_KERNEL);
	outs = kcalloc(args->out_sync_count, sizeof(*outs), GFP_KERNEL);
	if (!streams || !renders || !ts || (args->out_sync_count && !outs)) {
		ret = -ENOMEM;
		goto out_free;
	}
	if (args->in_sync_count + args->out_sync_count) {
		syncs = memdup_array_user(u64_to_user_ptr(args->syncs),
					  args->in_sync_count + args->out_sync_count, sizeof(*syncs));
		if (IS_ERR(syncs)) {
			ret = PTR_ERR(syncs);
			syncs = NULL;
			goto out_free;
		}
	}
	n = ret = agx_walk(cmdbuf, args->cmdbuf_size, streams, renders, ts);
	if (ret < 0)
		goto out_free;
	if (to_agx(drm)->ipad_memory &&
	    !to_agx(drm)->ipad_memory->render_resources_reserved) {
		for (i = 0; i < n; i++)
			if (renders[i]) {
				ret = -EOPNOTSUPP;
				goto out_free;
			}
	}
	ret = agx_get_outs(file, syncs + args->in_sync_count, args->out_sync_count, outs);
	if (ret)
		goto out_outs;

	/* The file lock keeps the queue alive until its jobs are pushed. */
	mutex_lock(&af->lock);
	q = xa_load(&af->queues, args->queue_id);
	if (!q) {
		ret = -ENOENT;
		goto out_unlock;
	}
	for (i = 0; i < n; i++) {
		jobs[i] = kzalloc(sizeof(*jobs[i]), GFP_KERNEL);
		if (!jobs[i]) {
			ret = -ENOMEM;
			goto out_jobs;
		}
		ret = drm_sched_job_init(&jobs[i]->base, &q->entity,
					 agx_fw_credits(agx, !!renders[i]), q, file->client_id);
		if (ret) {
			kfree(jobs[i]);
			jobs[i] = NULL;
			goto out_jobs;
		}
		jobs[i]->vm = agx_vm_job_start(q->vm);
		jobs[i]->stream = streams[i];
		ret = agx_ts_get(af, &ts[i].start, &jobs[i]->ts[0]);
		if (!ret)
			ret = agx_ts_get(af, &ts[i].end, &jobs[i]->ts[1]);
		if (ret)
			goto out_jobs;
		if (renders[i]) {
			jobs[i]->render = kmemdup(renders[i], sizeof(*renders[i]), GFP_KERNEL);
			if (!jobs[i]->render) {
				ret = -ENOMEM;
				goto out_jobs;
			}
		}
	}
	for (i = 0; i < args->in_sync_count; i++) {
		if (syncs[i].sync_type > DRM_ASAHI_SYNC_TIMELINE_SYNCOBJ) {
			ret = -EINVAL;
			goto out_jobs;
		}
		ret = drm_sched_job_add_syncobj_dependency(&jobs[0]->base, file, syncs[i].handle,
							   syncs[i].timeline_value);
		if (ret)
			goto out_jobs;
	}

	/*
	 * Nothing fails from here on. Each job waits for the last job of the
	 * other kind: a render and a compute job never overlap in the firmware,
	 * which runs their queues side by side, and neither kind starves the
	 * other.
	 */
	mutex_lock(&agx->dep_lock);
	for (i = 0; i < n; i++) {
		bool kind = jobs[i]->render;

		if (agx->last[!kind] && !dma_fence_is_signaled(agx->last[!kind]) &&
		    drm_sched_job_add_dependency(&jobs[i]->base, dma_fence_get(agx->last[!kind])))
			dev_warn_once(drm->dev, "job without its order dependency\n");
		drm_sched_job_arm(&jobs[i]->base);
		dma_fence_put(agx->last[kind]);
		agx->last[kind] = dma_fence_get(&jobs[i]->base.s_fence->finished);
		if (i == n - 1)
			done = dma_fence_get(&jobs[i]->base.s_fence->finished);
		drm_sched_entity_push_job(&jobs[i]->base);
	}
	mutex_unlock(&agx->dep_lock);
	mutex_unlock(&af->lock);

	for (i = 0; i < args->out_sync_count; i++) {
		if (outs[i].chain) {
			drm_syncobj_add_point(outs[i].syncobj, outs[i].chain, done, outs[i].point);
			outs[i].chain = NULL;
		} else {
			drm_syncobj_replace_fence(outs[i].syncobj, done);
		}
	}
	dma_fence_put(done);
	ret = 0;
	goto out_outs;

out_jobs:
	for (i = 0; i < n && jobs[i]; i++)
		agx_job_free(jobs[i]);
out_unlock:
	mutex_unlock(&af->lock);
out_outs:
	agx_put_outs(outs, args->out_sync_count);
out_free:
	kfree(syncs);
	kfree(outs);
	kfree(ts);
	kfree(renders);
	kfree(streams);
	kfree(cmdbuf);
	return ret;
}

static struct dma_fence *agx_run_job(struct drm_sched_job *sj)
{
	struct agx_device *agx = container_of(sj->sched, struct agx_device, sched);
	struct agx_job *job = to_job(sj);
	u64 *start = agx_ts_ptr(&job->ts[0]);
	struct dma_fence *fence;
	int idx;

	/* A job queued just as a handover stopped the scheduler still gets here. */
	if (!drm_dev_enter(&agx->drm, &idx))
		return ERR_PTR(-ENODEV);
	if (job->render)
		job->bo_capture = agx_vm_capture_begin(job->vm);
	/*
	 * The 21B91 backend reports a 24 MHz timestamp clock and runs each job
	 * to its end before returning; it writes no timestamps.
	 */
	if (agx->ipad_memory) {
		fence = agx_vm_run(job->vm, job->stream, job->render);
		goto out;
	}
	if (start)
		WRITE_ONCE(*start, ktime_get_ns());
	/* The job's flight record takes this over, see agx_fly(). */
	agx->ts_next = agx_ts_ptr(&job->ts[1]);
	fence = agx_vm_run(job->vm, job->stream, job->render);
	agx->ts_next = NULL;
out:
	drm_dev_exit(idx);
	return fence;
}

/*
 * The GPU cannot be reset: agx_fw_timeout() either finds the job done or
 * fails it and wedges the GPU. Either way its fence is signalled, and
 * NO_HANG puts it back on the pending list to be freed.
 */
static enum drm_gpu_sched_stat agx_timedout_job(struct drm_sched_job *sj)
{
	struct agx_device *agx = container_of(sj->sched, struct agx_device, sched);
	int idx;

	if (drm_dev_enter(&agx->drm, &idx)) {
		agx_fw_timeout(agx);
		drm_dev_exit(idx);
	}
	return DRM_GPU_SCHED_STAT_NO_HANG;
}

static void agx_free_job(struct drm_sched_job *sj)
{
	agx_job_free(to_job(sj));
}

static const struct drm_sched_backend_ops agx_sched_ops = {
	.run_job = agx_run_job,
	.timedout_job = agx_timedout_job,
	.free_job = agx_free_job,
};

static const struct drm_ioctl_desc agx_ioctls[] = {
	DRM_IOCTL_DEF_DRV(ASAHI_GET_PARAMS, agx_get_params, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_GET_TIME, agx_get_time, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_VM_CREATE, agx_vm_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_VM_DESTROY, agx_vm_destroy_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_VM_BIND, agx_vm_bind_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_GEM_CREATE, agx_gem_create, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_GEM_BIND_OBJECT, agx_gem_bind_object, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_GEM_MMAP_OFFSET, agx_gem_mmap_offset, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_QUEUE_CREATE, agx_queue_create, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_QUEUE_DESTROY, agx_queue_destroy, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_SUBMIT, agx_submit, DRM_RENDER_ALLOW),
};

DEFINE_DRM_GEM_FOPS(agx_fops);

static const struct drm_driver agx_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER | DRIVER_SYNCOBJ |
			   DRIVER_SYNCOBJ_TIMELINE,
	.open = agx_open,
	.postclose = agx_postclose,
	.ioctls = agx_ioctls,
	.num_ioctls = ARRAY_SIZE(agx_ioctls),
	.fops = &agx_fops,
	.gem_create_object = agx_gem_create_object,
	/* GPU binds require an already DMA-mapped imported SG table. */
	.gem_prime_import_sg_table = drm_gem_shmem_prime_import_sg_table,
	.dumb_create = drm_gem_shmem_dumb_create,
	/* Mesa picks its driver by this name; this is the Asahi uAPI. */
	.name = "asahi",
	.desc = "Apple A12/A12X/A12Z GPU",
	.major = 0,
	.minor = 1,
};

static void agx_wq_fini(void *wq)
{
	destroy_workqueue(wq);
}

static void agx_sched_fini(void *sched)
{
	drm_sched_fini(sched);
}

/* Register BadApple's Asahi uAPI only after the J171 transport has started
 * its own 21B91 firmware and published its iPad-specific InitData.  None of
 * the XS InitData, queue or power startup code is called on this path. */
struct agx_device *agx21_asahi_register(struct platform_device *pdev,
	void *transport, struct agx21_memory *m)
{
	struct device *dev = &pdev->dev;
	struct agx_device *agx;
	unsigned int i;
	int ret;

	if (!transport || !m || !m->published || m->size != AGX21_ARENA_BYTES)
		return ERR_PTR(-EINVAL);
	agx = devm_drm_dev_alloc(dev, &agx_drm_driver, struct agx_device, drm);
	if (IS_ERR(agx))
		return agx;
	agx->dev = dev;
	agx->soc = of_device_get_match_data(dev) ?: &agx_t8020_data;
	mutex_init(&agx->q_lock);
	mutex_init(&agx->dep_lock);
	agx->ipad_memory = m;
	agx->ipad_transport = transport;
	agx->buf = m->arena;
	agx->pa = m->arena_pa;
	if (m->render_resources_reserved) {
		ret = agx21_render_init(agx);
		if (ret)
			return ERR_PTR(ret);
	}
	mutex_init(&agx->ctx_lock);
	spin_lock_init(&agx->fence_lock);
	agx->fence_ctx = dma_fence_context_alloc(1);
	for (i = 0; i < AGX_NR_CTX; i++)
		agx->pc[i] = m->objects[AGX21_MEM_PC_BASE + i].offset;
	agx->pd_pool = dmam_pool_create("j171-agx-pd", dev, 0x1000, AGX_PAGE, 0);
	agx->pt_pool = dmam_pool_create("j171-agx-pt", dev, 0x400, AGX_PAGE, 0);
	if (!agx->pd_pool || !agx->pt_pool)
		return ERR_PTR(-ENOMEM);
	ret = agx_vm_map_chunk(agx); /* verify, never replace, J171 shared map */
	if (ret)
		return ERR_PTR(ret);
	ret = drm_sched_init(&agx->sched, &(struct drm_sched_init_args){
		.ops = &agx_sched_ops,
		.num_rqs = DRM_SCHED_PRIORITY_COUNT,
		.credit_limit = 1,
		.timeout = msecs_to_jiffies(JOB_TIMEOUT_MS),
		.name = "j171-agx",
		.dev = dev,
	});
	if (ret)
		return ERR_PTR(ret);
	ret = devm_add_action_or_reset(dev, agx_sched_fini, &agx->sched);
	if (ret)
		return ERR_PTR(ret);
	ret = drm_dev_register(&agx->drm, 0);
	if (ret)
		return ERR_PTR(ret);
	return agx;
}

static char *agx_firmware = "";
module_param_named(firmware, agx_firmware, charp, 0400);
MODULE_PARM_DESC(firmware, "GPU firmware build iBoot loaded: 20g81 (16.6.1) or 21b91 (17.1.1); default: recognised from the firmware");

/*
 * The firmware builds this driver drives, recognised by the RTKit version
 * string in the __TEXT segment (0x44000 bytes) iBoot loaded. iBoot does not
 * load __TEXT byte for byte as the IPSW has it (a hash of the loaded copy
 * differs from the file's), but its strings are unchanged. Each build is the
 * same file on every A12 board that has it (20G81: the iPhone XS, XS Max and
 * XR; 21B91: the XR and iPad 8).
 */
#define AGX_FW_TEXT_SIZE	0x44000
static const struct {
	const char *build;
	const char *rtkit;
} agx_known_firmware[] = {
	{ "20g81", "RTKit-2062.142.1.release" },
	{ "21b91", "RTKit-2413.42.1.release" },
};

/* Whether the loaded __TEXT holds the string @v */
static bool agx_text_has(const void *text, const char *v)
{
	size_t n = strlen(v), i;

	for (i = 0; i + n <= AGX_FW_TEXT_SIZE; i++)
		if (!memcmp(text + i, v, n))
			return true;
	return false;
}

/* One entry of apple,segment-ranges: {phys, iova, remap, size, flags}. */
struct agx_segment_range {
	__le64 phys;
	__le64 iova;
	__le64 remap;
	__le32 size;
	__le32 flags;
} __packed;

/*
 * The build of the firmware iBoot loaded: from the module parameter, else
 * recognised by its __TEXT segment, else the board's apple,firmware-build,
 * else 20g81, the build badapple runs on the XS Max.
 */
static const char *agx_firmware_build(struct device *dev)
{
	const struct agx_segment_range *seg;
	const char *build;
	int len, i, j;

	if (agx_firmware[0])
		return agx_firmware;
	seg = of_get_property(dev->of_node, "apple,segment-ranges", &len);
	for (i = 0; seg && i < len / (int)sizeof(*seg); i++) {
		void *text;

		if (le32_to_cpu(seg[i].size) != AGX_FW_TEXT_SIZE ||
		    le64_to_cpu(seg[i].iova))
			continue;
		/* iBoot loaded it and m1n1 reserved it; nothing runs it yet */
		text = memremap(le64_to_cpu(seg[i].phys), AGX_FW_TEXT_SIZE, MEMREMAP_WB);
		if (!text)
			continue;
		for (j = 0; j < ARRAY_SIZE(agx_known_firmware); j++) {
			const char *v = agx_known_firmware[j].rtkit;

			if (agx_text_has(text, v)) {
				memunmap(text);
				dev_info(dev, "GPU firmware %s (%s)\n",
					 agx_known_firmware[j].build, v);
				return agx_known_firmware[j].build;
			}
		}
		memunmap(text);
		dev_warn(dev, "GPU firmware has no RTKit version this driver knows\n");
	}
	if (!of_property_read_string(dev->of_node, "apple,firmware-build", &build))
		return build;
	return "20g81";
}

static int agx_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct agx_device *agx;
	struct resource *res;
	void __iomem *asc;
	const char *build;
	int len, ret;

	build = agx_firmware_build(dev);
	/*
	 * The firmware build iBoot loaded decides the ABI: badapple's 16.6.1
	 * (20G81) layout below, or dr1408's 17.1.1 (21B91) backend.
	 */
	if (!strcmp(build, "21b91"))
		return agx21_transport_probe(pdev);
	if (strcmp(build, "20g81"))
		return dev_err_probe(dev, -EINVAL, "unknown firmware build %s\n", build);

	agx = devm_drm_dev_alloc(dev, &agx_drm_driver, struct agx_device, drm);
	if (IS_ERR(agx))
		return PTR_ERR(agx);
	agx->dev = dev;
	agx->soc = of_device_get_match_data(dev) ?: &agx_t8020_data;
	mutex_init(&agx->ctx_lock);
	mutex_init(&agx->q_lock);
	mutex_init(&agx->dep_lock);
	mutex_init(&agx->grow_lock);
	mutex_init(&agx->rec_lock);

	agx->segs = of_get_property(dev->of_node, "apple,segment-ranges", &len);
	agx->nsegs = agx->segs ? len / 32 : 0;
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sgx");
	if (!res)
		return dev_err_probe(dev, -EINVAL, "no sgx registers\n");
	agx->sgx = res->start;
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "fender");
	if (!res)
		return dev_err_probe(dev, -EINVAL, "no fender registers\n");
	agx->fender = res->start;

	/* DRAM starts at 0x800000000, past the default 32 bit mask. */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(64));
	if (ret)
		return ret;
	asc = devm_platform_ioremap_resource_byname(pdev, "asc");
	if (IS_ERR(asc))
		return PTR_ERR(asc);

	/* Page directories hold 512 u64s, page tables 128. */
	/*
	 * 16K aligned, as the firmware maps each table page into its own MMU
	 * when it walks a context (FUN_00026744).
	 */
	agx->pd_pool = dmam_pool_create("agx-pd", dev, 0x1000, AGX_PAGE, 0);
	agx->pt_pool = dmam_pool_create("agx-pt", dev, 0x400, AGX_PAGE, 0);
	if (!agx->pd_pool || !agx->pt_pool)
		return -ENOMEM;

	/*
	 * platform_probe() already attached and powered on ps_gfx via genpd,
	 * and ps_gfx stays powered on because 20G81 firmware cannot be
	 * restarted. Leave runtime PM disabled so sysfs reports "unsupported"
	 * rather than permanently "active" with no suspend path.
	 */
	ret = agx_fw_init(agx, asc);
	if (ret)
		return ret;
	agx->submit_wq = alloc_ordered_workqueue("agx-submit", WQ_HIGHPRI | WQ_MEM_RECLAIM);
	if (!agx->submit_wq)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, agx_wq_fini, agx->submit_wq);
	if (ret)
		return ret;
	ret = drm_sched_init(&agx->sched, &(struct drm_sched_init_args){
		.ops = &agx_sched_ops,
		.submit_wq = agx->submit_wq,
		.num_rqs = DRM_SCHED_PRIORITY_COUNT,
		/* a render takes both credits, a compute job one */
		.credit_limit = 2,
		.timeout = msecs_to_jiffies(JOB_TIMEOUT_MS),
		.name = "agx",
		.dev = dev,
	});
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, agx_sched_fini, &agx->sched);
	if (ret)
		return ret;
	ret = drm_dev_register(&agx->drm, 0);
	if (ret)
		return ret;
	agx_kexec_ready(agx);
	return 0;
}

static void agx_shutdown(struct platform_device *pdev)
{
	agx_kexec_shutdown();
}

static const struct of_device_id agx_of_match[] = {
	{ .compatible = "apple,t8020-agx", .data = &agx_t8020_data },
	{ .compatible = "apple,t8027-agx", .data = &agx_t8027_data },
	{ }
};
MODULE_DEVICE_TABLE(of, agx_of_match);

static struct platform_driver agx_driver = {
	.driver = {
		.name = "agx",
		.of_match_table = agx_of_match,
		/* The firmware cannot be restarted. */
		.suppress_bind_attrs = true,
		.dev_groups = agx_kexec_groups,
	},
	.probe = agx_probe,
	.shutdown = agx_shutdown,
};

module_platform_driver(agx_driver);

MODULE_AUTHOR("kiki <kieran@lavato.net>");
MODULE_DESCRIPTION("DRM driver for the Apple A12/A12X GPU (AGX G11P/G11G)");
MODULE_LICENSE("Dual MIT/GPL");
